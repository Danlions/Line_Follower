#pragma once
#include <Arduino.h>
#include <WiFiClient.h>

typedef void (*MqttMessageCallback)(const String& topic, const String& payload);

/**
 * Lightweight, zero-dependency MQTT 3.1.1 client over WiFiClient.
 * Supports CONNECT, PUBLISH (QoS 0), SUBSCRIBE (QoS 0), PINGREQ, and incoming PUBLISH.
 */
class SimpleMqttClient {
public:
  SimpleMqttClient() : _port(1883), _cb(nullptr), _lastPingMs(0), _lastRxMs(0) {}

  void setServer(const String& host, uint16_t port) {
    _host = host;
    _port = port;
  }

  void setCallback(MqttMessageCallback cb) {
    _cb = cb;
  }

  bool connected() {
    return _client.connected();
  }

  void disconnect() {
    if (_client.connected()) {
      uint8_t pkt[2] = {0xE0, 0x00};
      _client.write(pkt, 2);
      _client.stop();
    }
  }

  bool connect(const String& clientId) {
    disconnect();
    if (_host.length() == 0) return false;
    _client.setTimeout(200);
    if (!_client.connect(_host.c_str(), _port, 150)) {
      return false;
    }

    // Build MQTT 3.1.1 CONNECT packet
    uint16_t cidLen = clientId.length();
    uint32_t remLen = 10 + 2 + cidLen;
    uint8_t header[16];
    int h = 0;
    header[h++] = 0x10; // CONNECT
    h += encodeRemainingLength(remLen, header + h);

    // Protocol Name "MQTT", Level 4 (3.1.1), Flags 0x02 (Clean Session), KeepAlive 30s
    header[h++] = 0x00; header[h++] = 0x04;
    header[h++] = 'M';  header[h++] = 'Q'; header[h++] = 'T'; header[h++] = 'T';
    header[h++] = 0x04;
    header[h++] = 0x02;
    header[h++] = 0x00; header[h++] = 30;
    header[h++] = (cidLen >> 8) & 0xFF;
    header[h++] = cidLen & 0xFF;

    _client.write(header, h);
    _client.write((const uint8_t*)clientId.c_str(), cidLen);

    // Wait for CONNACK (up to 1500ms)
    unsigned long t0 = millis();
    while (_client.available() < 4 && millis() - t0 < 1500) {
      delay(5);
    }
    if (_client.available() < 4) {
      _client.stop();
      return false;
    }
    uint8_t ack[4];
    _client.readBytes(ack, 4);
    if (ack[0] != 0x20 || ack[1] != 0x02 || ack[3] != 0x00) {
      _client.stop();
      return false;
    }

    _lastPingMs = millis();
    _lastRxMs = millis();
    return true;
  }

  bool subscribe(const String& topic) {
    if (!_client.connected()) return false;
    uint16_t tLen = topic.length();
    uint32_t remLen = 2 + 2 + tLen + 1; // PacketID + Topic + QoS
    uint8_t buf[8];
    int h = 0;
    buf[h++] = 0x82; // SUBSCRIBE (QoS 1)
    h += encodeRemainingLength(remLen, buf + h);
    uint16_t pid = ++_packetId;
    buf[h++] = (pid >> 8) & 0xFF;
    buf[h++] = pid & 0xFF;
    buf[h++] = (tLen >> 8) & 0xFF;
    buf[h++] = tLen & 0xFF;

    _client.write(buf, h);
    _client.write((const uint8_t*)topic.c_str(), tLen);
    uint8_t qos = 0x00;
    _client.write(&qos, 1);
    return true;
  }

  bool publish(const String& topic, const String& payload, bool retained = false) {
    if (!_client.connected()) return false;
    uint16_t tLen = topic.length();
    uint32_t pLen = payload.length();
    uint32_t remLen = 2 + tLen + pLen;

    uint8_t hdr[8];
    int h = 0;
    hdr[h++] = retained ? 0x31 : 0x30; // PUBLISH QoS 0
    h += encodeRemainingLength(remLen, hdr + h);
    hdr[h++] = (tLen >> 8) & 0xFF;
    hdr[h++] = tLen & 0xFF;

    _client.write(hdr, h);
    _client.write((const uint8_t*)topic.c_str(), tLen);
    if (pLen > 0) {
      _client.write((const uint8_t*)payload.c_str(), pLen);
    }
    return true;
  }

  void loop() {
    if (!_client.connected()) return;
    unsigned long now = millis();

    // Keep-alive PINGREQ every 12s
    if (now - _lastPingMs >= 12000) {
      uint8_t ping[2] = {0xC0, 0x00};
      _client.write(ping, 2);
      _lastPingMs = now;
    }

    // Read incoming packets (non-blocking if none available)
    while (_client.available() >= 2) {
      uint8_t type = _client.read();
      uint32_t remLen = 0;
      if (!readRemainingLength(remLen)) {
        _client.stop();
        return;
      }

      if (remLen > 4096) {
        // Guard against oversized packets
        _client.stop();
        return;
      }

      // Wait briefly for full body
      unsigned long t0 = millis();
      while ((uint32_t)_client.available() < remLen && millis() - t0 < 200) {
        delay(1);
      }
      if ((uint32_t)_client.available() < remLen) {
        _client.stop();
        return;
      }

      uint8_t* body = nullptr;
      if (remLen > 0) {
        body = new uint8_t[remLen + 1];
        _client.readBytes(body, remLen);
        body[remLen] = '\0';
      }

      _lastRxMs = now;
      uint8_t pktType = type & 0xF0;

      if (pktType == 0x30 && body && remLen >= 2) { // PUBLISH
        uint16_t tLen = ((uint16_t)body[0] << 8) | body[1];
        uint32_t offset = 2 + tLen;
        if (offset <= remLen) {
          String topic;
          topic.reserve(tLen);
          for (uint16_t i = 0; i < tLen; i++) topic += (char)body[2 + i];

          // If QoS > 0, skip 2-byte Packet Identifier and send PUBACK
          uint8_t qos = (type >> 1) & 0x03;
          if (qos > 0 && offset + 2 <= remLen) {
            uint8_t ack[4] = {0x40, 0x02, body[offset], body[offset + 1]};
            _client.write(ack, 4);
            offset += 2;
          }

          String payload;
          if (offset < remLen) {
            payload.reserve(remLen - offset);
            for (uint32_t i = offset; i < remLen; i++) payload += (char)body[i];
          }

          if (_cb) _cb(topic, payload);
        }
      }

      if (body) delete[] body;
    }
  }

private:
  String _host;
  uint16_t _port;
  WiFiClient _client;
  MqttMessageCallback _cb;
  unsigned long _lastPingMs;
  unsigned long _lastRxMs;
  uint16_t _packetId = 0;

  int encodeRemainingLength(uint32_t len, uint8_t* out) {
    int i = 0;
    do {
      uint8_t byte = len % 128;
      len /= 128;
      if (len > 0) byte |= 0x80;
      out[i++] = byte;
    } while (len > 0 && i < 4);
    return i;
  }

  bool readRemainingLength(uint32_t& out) {
    out = 0;
    uint32_t mult = 1;
    for (int i = 0; i < 4; i++) {
      unsigned long t0 = millis();
      while (!_client.available() && millis() - t0 < 50) delay(1);
      if (!_client.available()) return false;
      uint8_t b = _client.read();
      out += (b & 0x7F) * mult;
      if ((b & 0x80) == 0) return true;
      mult *= 128;
    }
    return false;
  }
};
