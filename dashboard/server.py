#!/usr/bin/env python3
"""
Local server + Built-in MQTT 3.1.1 Broker for Line Follower Fire-Fighter Dashboard.
- Serves static dashboard files at http://localhost:8080 (secure context for webcam access)
- Runs a lightweight pure-Python MQTT 3.1.1 Broker on 0.0.0.0:1883 (TCP)
- Broadcasts UDP discovery beacon on port 18830 so ESP32 auto-finds this laptop's IP
- Bridges /mqtt/* HTTP calls from the browser to MQTT topics (lf/*)
- Keeps /esp/* HTTP proxy as fallback
"""

import http.server
import json
import os
import socket
import socketserver
import sys
import threading
import time
import urllib.error
import urllib.parse
import urllib.request
import webbrowser

PORT = int(os.environ.get("PORT", "8080"))
MQTT_PORT = int(os.environ.get("MQTT_PORT", "1883"))
UDP_DISCOVERY_PORT = 18830
DEFAULT_ESP_IP = os.environ.get("ESP_IP", "192.168.4.1")
STATIC_DIR = os.path.dirname(os.path.abspath(__file__))
NO_PROXY_OPENER = urllib.request.build_opener(urllib.request.ProxyHandler({}))


def get_lan_ip():
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(("8.8.8.8", 80))
        ip = s.getsockname()[0]
        s.close()
        return ip
    except Exception:
        return "127.0.0.1"


# ============================================================================
# Pure-Python MQTT 3.1.1 Broker (QoS 0/1, zero external dependencies)
# ============================================================================
class MiniMqttBroker:
    def __init__(self, host="0.0.0.0", port=1883):
        self.host = host
        self.port = port
        self.lock = threading.Lock()
        self.clients = {}       # conn -> {"id": str, "subs": set[str]}
        self.retained = {}      # topic -> bytes
        self.last_rx_ts = {}    # topic -> float
        self.sock = None
        self.running = False

    def start(self):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind((self.host, self.port))
        self.sock.listen(16)
        self.running = True
        threading.Thread(target=self._accept_loop, daemon=True).start()
        threading.Thread(target=self._udp_beacon_loop, daemon=True).start()

    def stop(self):
        self.running = False
        try:
            if self.sock:
                self.sock.close()
        except Exception:
            pass

    def _udp_beacon_loop(self):
        udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        udp.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
        msg = f"LF_BROKER:{self.port}".encode("utf-8")
        while self.running:
            try:
                udp.sendto(msg, ("255.255.255.255", UDP_DISCOVERY_PORT))
            except Exception:
                pass
            time.sleep(2.0)

    def _accept_loop(self):
        while self.running:
            try:
                conn, addr = self.sock.accept()
                conn.settimeout(60.0)
                threading.Thread(target=self._client_loop, args=(conn, addr), daemon=True).start()
            except Exception:
                if not self.running:
                    break

    @staticmethod
    def _encode_rem_len(length: int) -> bytes:
        out = bytearray()
        while True:
            b = length % 128
            length //= 128
            if length > 0:
                b |= 0x80
            out.append(b)
            if length == 0:
                break
        return bytes(out)

    @staticmethod
    def _recv_exact(conn, n: int) -> bytes:
        buf = bytearray()
        while len(buf) < n:
            chunk = conn.recv(n - len(buf))
            if not chunk:
                raise EOFError("Client disconnected")
            buf.extend(chunk)
        return bytes(buf)

    def _read_packet(self, conn):
        first = conn.recv(1)
        if not first:
            raise EOFError("Client disconnected")
        pkt_type = first[0]
        mult = 1
        rem_len = 0
        for _ in range(4):
            b = self._recv_exact(conn, 1)[0]
            rem_len += (b & 0x7F) * mult
            if (b & 0x80) == 0:
                break
            mult *= 128
        body = self._recv_exact(conn, rem_len) if rem_len > 0 else b""
        return pkt_type, body

    @staticmethod
    def _topic_matches(sub: str, topic: str) -> bool:
        if sub == "#" or sub == topic:
            return True
        sub_parts = sub.split("/")
        top_parts = topic.split("/")
        for i, sp in enumerate(sub_parts):
            if sp == "#":
                return True
            if i >= len(top_parts):
                return False
            if sp != "+" and sp != top_parts[i]:
                return False
        return len(sub_parts) == len(top_parts)

    def publish(self, topic: str, payload_bytes: bytes, retain: bool = False):
        t_bytes = topic.encode("utf-8")
        var_hdr = len(t_bytes).to_bytes(2, "big") + t_bytes
        rem = self._encode_rem_len(len(var_hdr) + len(payload_bytes))
        pkt = bytes([0x31 if retain else 0x30]) + rem + var_hdr + payload_bytes

        with self.lock:
            self.retained[topic] = payload_bytes
            self.last_rx_ts[topic] = time.time()
            targets = [c for c, info in self.clients.items() if any(self._topic_matches(s, topic) for s in info["subs"])]

        for c in targets:
            try:
                c.sendall(pkt)
            except Exception:
                pass

    def get_latest(self, topic: str):
        with self.lock:
            data = self.retained.get(topic)
            ts = self.last_rx_ts.get(topic, 0.0)
            client_ids = [info["id"] for info in self.clients.values()]
        return data, ts, client_ids

    def _client_loop(self, conn, addr):
        with self.lock:
            self.clients[conn] = {"id": f"{addr[0]}:{addr[1]}", "subs": set()}
        try:
            while self.running:
                pkt_type, body = self._read_packet(conn)
                cmd = pkt_type & 0xF0

                if cmd == 0x10:  # CONNECT
                    try:
                        proto_len = int.from_bytes(body[0:2], "big")
                        idx = 2 + proto_len + 4  # level(1) + flags(1) + keepalive(2)
                        if idx + 2 <= len(body):
                            cid_len = int.from_bytes(body[idx:idx + 2], "big")
                            cid = body[idx + 2:idx + 2 + cid_len].decode("utf-8", errors="replace")
                            with self.lock:
                                if conn in self.clients and cid:
                                    self.clients[conn]["id"] = cid
                    except Exception:
                        pass
                    conn.sendall(b"\x20\x02\x00\x00")  # CONNACK

                elif cmd == 0x30:  # PUBLISH
                    t_len = int.from_bytes(body[0:2], "big")
                    topic = body[2:2 + t_len].decode("utf-8", errors="replace")
                    offset = 2 + t_len
                    qos = (pkt_type >> 1) & 0x03
                    if qos > 0 and offset + 2 <= len(body):
                        pid = body[offset:offset + 2]
                        offset += 2
                        if qos == 1:
                            conn.sendall(b"\x40\x02" + pid)  # PUBACK
                    payload = body[offset:]
                    self.publish(topic, payload, retain=bool(pkt_type & 0x01))

                elif cmd == 0x80:  # SUBSCRIBE
                    pid = body[0:2]
                    idx = 2
                    grants = bytearray()
                    new_subs = []
                    while idx + 2 <= len(body):
                        t_len = int.from_bytes(body[idx:idx + 2], "big")
                        idx += 2
                        sub_topic = body[idx:idx + t_len].decode("utf-8", errors="replace")
                        idx += t_len + 1  # skip requested QoS
                        new_subs.append(sub_topic)
                        grants.append(0x00)
                    with self.lock:
                        if conn in self.clients:
                            self.clients[conn]["subs"].update(new_subs)
                    conn.sendall(b"\x90" + self._encode_rem_len(2 + len(grants)) + pid + bytes(grants))

                elif cmd == 0xA0:  # UNSUBSCRIBE
                    pid = body[0:2]
                    conn.sendall(b"\xB0\x02" + pid)

                elif cmd == 0xC0:  # PINGREQ
                    conn.sendall(b"\xD0\x00")

                elif cmd == 0xE0:  # DISCONNECT
                    break
        except Exception:
            pass
        finally:
            with self.lock:
                self.clients.pop(conn, None)
            try:
                conn.close()
            except Exception:
                pass


MQTT_BROKER = MiniMqttBroker(port=MQTT_PORT)


# ============================================================================
# HTTP Server + MQTT Bridge + Fallback ESP Proxy
# ============================================================================
class DashboardHandler(http.server.SimpleHTTPRequestHandler):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, directory=STATIC_DIR, **kwargs)

    def log_message(self, format, *args):
        if args and ("/esp/api/status" in str(args[0]) or "/mqtt/status" in str(args[0])):
            return
        super().log_message(format, *args)

    def _send_json(self, code: int, obj):
        raw = json.dumps(obj).encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(raw)

    def _proxy_esp(self, method: str):
        parsed = urllib.parse.urlsplit(self.path)
        esp_path = parsed.path[len("/esp"):]
        if not esp_path.startswith("/"):
            esp_path = "/" + esp_path

        qs = urllib.parse.parse_qs(parsed.query, keep_blank_values=True)
        esp_ip = qs.pop("ip", [DEFAULT_ESP_IP])[0].strip() or DEFAULT_ESP_IP
        clean_query = urllib.parse.urlencode(qs, doseq=True)
        target_url = f"http://{esp_ip}{esp_path}"
        if clean_query:
            target_url += f"?{clean_query}"

        body = None
        if method == "POST":
            length = int(self.headers.get("Content-Length", "0"))
            body = self.rfile.read(length) if length > 0 else b""

        req = urllib.request.Request(target_url, data=body, method=method)
        req.add_header("Content-Type", self.headers.get("Content-Type", "application/json"))

        try:
            with NO_PROXY_OPENER.open(req, timeout=2.0) as resp:
                resp_body = resp.read()
                self.send_response(resp.status)
                self.send_header("Content-Type", resp.headers.get("Content-Type", "application/json"))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(resp_body)
        except (urllib.error.URLError, TimeoutError, OSError) as exc:
            self._send_json(502, {"error": "esp_unreachable", "detail": str(exc), "target": target_url})

    def end_headers(self):
        self.send_header("Cache-Control", "no-store")
        super().end_headers()

    def do_GET(self):
        if self.path == "/favicon.ico":
            self.send_response(204)
            self.end_headers()
            return
        if self.path.startswith("/mqtt/status"):
            data, ts, client_ids = MQTT_BROKER.get_latest("lf/status")
            age_ms = int((time.time() - ts) * 1000) if ts > 0 else -1
            esp_online = (len(client_ids) > 0) and (0 <= age_ms < 2500)
            parsed_status = None
            if data:
                try:
                    parsed_status = json.loads(data.decode("utf-8"))
                except Exception:
                    parsed_status = None
            self._send_json(200, {
                "mqttBrokerUp": True,
                "brokerIp": get_lan_ip(),
                "mqttPort": MQTT_PORT,
                "espOnline": esp_online,
                "ageMs": age_ms,
                "clients": client_ids,
                "status": parsed_status,
            })
            return

        if self.path.startswith("/mqtt/config"):
            data, ts, _ = MQTT_BROKER.get_latest("lf/config")
            if not data:
                self._send_json(404, {"error": "config_not_cached_yet"})
                return
            try:
                self._send_json(200, json.loads(data.decode("utf-8")))
            except Exception:
                self._send_json(500, {"error": "invalid_config_json"})
            return

        if self.path.startswith("/esp/"):
            self._proxy_esp("GET")
            return
        super().do_GET()

    def do_POST(self):
        if self.path.startswith("/mqtt/publish"):
            length = int(self.headers.get("Content-Length", "0"))
            raw = self.rfile.read(length) if length > 0 else b"{}"
            try:
                req = json.loads(raw.decode("utf-8"))
                topic = req.get("topic", "")
                payload = req.get("payload", {})
                if not topic:
                    self._send_json(400, {"error": "missing topic"})
                    return
                payload_str = payload if isinstance(payload, str) else json.dumps(payload)
                MQTT_BROKER.publish(topic, payload_str.encode("utf-8"), retain=False)
                self._send_json(200, {"ok": True, "topic": topic})
            except Exception as exc:
                self._send_json(400, {"error": str(exc)})
            return

        if self.path.startswith("/esp/"):
            self._proxy_esp("POST")
            return
        self.send_error(404, "Not Found")

    def do_OPTIONS(self):
        self.send_response(204)
        self.send_header("Access-Control-Allow-Origin", "*")
        self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
        self.send_header("Access-Control-Allow-Headers", "Content-Type")
        self.end_headers()


class ReusableThreadingHTTPServer(socketserver.ThreadingMixIn, http.server.HTTPServer):
    allow_reuse_address = True
    daemon_threads = True


def main():
    if hasattr(sys.stdout, "reconfigure"):
        sys.stdout.reconfigure(line_buffering=True)
    no_open = "--no-browser" in sys.argv
    MQTT_BROKER.start()
    server_addr = ("0.0.0.0", PORT)
    httpd = ReusableThreadingHTTPServer(server_addr, DashboardHandler)
    lan_ip = get_lan_ip()
    url = f"http://localhost:{PORT}"
    print("=" * 64)
    print(f"  Line Follower Fire-Fighter Dashboard + MQTT Broker")
    print(f"  Dashboard : {url}  (kamera laptop aktif)")
    print(f"  HP (LAN)  : http://{lan_ip}:{PORT}")
    print(f"  MQTT      : {lan_ip}:{MQTT_PORT} (Auto-Discovery UDP:{UDP_DISCOVERY_PORT})")
    print(f"  WiFi ESP  : BACKBURNER / BandungBondowoso (AP fallback: LineFollower-AP)")
    print("  Tekan Ctrl+C untuk menutup server.")
    print("=" * 64)
    if not no_open:
        try:
            webbrowser.open(url)
        except Exception:
            pass
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        print("\nServer dihentikan.")
    finally:
        MQTT_BROKER.stop()
        httpd.server_close()


if __name__ == "__main__":
    main()
