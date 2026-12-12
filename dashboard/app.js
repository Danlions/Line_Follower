(() => {
  'use strict';

  // ===== STATE =====
  const state = {
    transport: localStorage.getItem('lf_transport') || 'mqtt',
    espIp: localStorage.getItem('lf_esp_ip') || 'linefollower.local',
    connected: false,
    latencyMs: 0,
    status: null,
    configLoaded: false,

    // Camera & Vision
    camStream: null,
    camRunning: false,
    autoMission: false,
    mirrorRobot: true,
    showMask: true,

    // Vision calibration
    vCfg: {
      split1: 33,
      split2: 67,
      roiTop: 10,
      roiBottom: 95,
      bright: 215,
      warmth: 55,
      minArea: 0.35,
      debounceMs: 600,
      clearMs: 1500,
    },

    // Live raw & debounced 3-zone fire state (screen POV: L, C, R)
    rawPct: { L: 0, C: 0, R: 0 },
    simFire: { L: false, C: false, R: false },
    zoneFire: { L: false, C: false, R: false },
    fireSinceMs: 0,
    clearSinceMs: 0,
    confirmedAnyFire: false,
    lastVisionPushMs: 0,

    // Manual RC state
    activeDir: null,
    manualHeartbeat: null,
    fanOn: false,
    lightsOn: false,
    blueOn: false,
  };

  // Load saved vision settings
  try {
    const saved = JSON.parse(localStorage.getItem('lf_vision_cfg') || 'null');
    if (saved) Object.assign(state.vCfg, saved);
  } catch (_) {}

  // ===== DOM SHORTCUTS =====
  const $ = (id) => document.getElementById(id);

  const videoEl = $('videoEl');
  const canvas = $('visionCanvas');
  const ctx = canvas.getContext('2d', { willReadFrequently: true });

  // Offscreen small canvas for fast pixel analysis (160x90)
  const procCanvas = document.createElement('canvas');
  procCanvas.width = 160;
  procCanvas.height = 90;
  const procCtx = procCanvas.getContext('2d', { willReadFrequently: true });

  // ===== LOGGING & BUTTON FEEDBACK =====
  let audioCtx = null;
  function playClickBeep(freq = 720, dur = 0.04) {
    try {
      const AC = window.AudioContext || window.webkitAudioContext;
      if (!AC) return;
      if (!audioCtx) audioCtx = new AC();
      if (audioCtx.state === 'suspended') audioCtx.resume();
      const osc = audioCtx.createOscillator();
      const gain = audioCtx.createGain();
      osc.type = 'sine';
      osc.frequency.value = freq;
      gain.gain.setValueAtTime(0.05, audioCtx.currentTime);
      gain.gain.exponentialRampToValueAtTime(0.001, audioCtx.currentTime + dur);
      osc.connect(gain);
      gain.connect(audioCtx.destination);
      osc.start();
      osc.stop(audioCtx.currentTime + dur);
    } catch (_) {}
  }

  function showToast(msg, level = 'info') {
    const stack = $('toastStack');
    if (!stack) return;
    const el = document.createElement('div');
    el.className = `toast ${level}`;
    el.textContent = msg;
    stack.appendChild(el);
    while (stack.children.length > 4) stack.removeChild(stack.firstChild);
    setTimeout(() => {
      el.style.opacity = '0';
      el.style.transition = 'opacity 0.2s';
      setTimeout(() => el.remove(), 220);
    }, 2400);
  }

  function feedbackAction(msg, level = 'ok') {
    playClickBeep(level === 'err' ? 320 : level === 'warn' ? 540 : 780, 0.045);
    showToast(msg, level);
    addLog(msg, level);
  }

  function addLog(msg, level = 'info') {
    const box = $('logBox');
    const ts = new Date().toLocaleTimeString('id-ID', { hour12: false });
    const div = document.createElement('div');
    div.className = `log-entry ${level}`;
    div.textContent = `[${ts}] ${msg}`;
    box.appendChild(div);
    while (box.children.length > 200) box.removeChild(box.firstChild);
    box.scrollTop = box.scrollHeight;
  }

  // ===== TRANSPORT CLIENT (MQTT via /mqtt/* atau HTTP fallback via /esp/*) =====
  async function espFetch(path, method = 'GET', bodyObj = null) {
    const t0 = performance.now();
    if (state.transport === 'mqtt') {
      if (path === '/api/status') {
        const res = await fetch('/mqtt/status');
        state.latencyMs = Math.round(performance.now() - t0);
        if (!res.ok) throw new Error(`HTTP ${res.status}`);
        const wrap = await res.json();
        $('mqttBrokerBadge').textContent = `MQTT: ${wrap.brokerIp}:${wrap.mqttPort}`;
        if (wrap.status && wrap.status.staIp) {
          state.espIp = wrap.status.staIp;
          $('espIpInput').value = state.espIp;
        }
        if (!wrap.espOnline || !wrap.status) {
          throw new Error('ESP32 belum terhubung ke MQTT broker');
        }
        return wrap.status;
      }
      if (path === '/api/config' && method === 'GET') {
        const res = await fetch('/mqtt/config');
        state.latencyMs = Math.round(performance.now() - t0);
        if (!res.ok) throw new Error('Config MQTT belum tersedia');
        return res.json();
      }
      let topic = '';
      let payload = bodyObj || {};
      if (path.startsWith('/api/vision')) topic = 'lf/cmd/vision';
      else if (path.startsWith('/api/manual')) topic = 'lf/cmd/manual';
      else if (path.startsWith('/api/mode')) topic = 'lf/cmd/mode';
      else if (path.startsWith('/api/config/reset')) { topic = 'lf/cmd/config'; payload = { reset: true }; }
      else if (path.startsWith('/api/config')) topic = 'lf/cmd/config';

      const res = await fetch('/mqtt/publish', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ topic, payload }),
      });
      state.latencyMs = Math.round(performance.now() - t0);
      if (!res.ok) throw new Error(`MQTT publish HTTP ${res.status}`);
      return payload;
    }

    const sep = path.includes('?') ? '&' : '?';
    const url = `/esp${path}${sep}ip=${encodeURIComponent(state.espIp)}`;
    const opts = { method, headers: {} };
    if (bodyObj !== null) {
      opts.headers['Content-Type'] = 'application/json';
      opts.body = JSON.stringify(bodyObj);
    }
    const res = await fetch(url, opts);
    state.latencyMs = Math.round(performance.now() - t0);
    if (!res.ok) throw new Error(`HTTP ${res.status}`);
    return res.json();
  }

  function setConnected(ok) {
    if (state.connected !== ok) {
      state.connected = ok;
      $('connDot').className = `dot ${ok ? 'online' : 'offline'}`;
      const via = state.transport === 'mqtt' ? 'MQTT' : state.espIp;
      $('connText').textContent = ok ? `Terhubung (${via})` : 'Terputus';
      addLog(ok ? `Terhubung ke ESP32 via ${via}` : `Koneksi ke ESP32 terputus (${via})`, ok ? 'ok' : 'err');
      if (ok && !state.configLoaded) {
        loadEspConfig();
      }
    }
  }

  // ===== TELEMETRY POLLING =====
  let prevMode = '';
  async function pollStatus() {
    try {
      const data = await espFetch('/api/status');
      setConnected(true);
      state.status = data;
      renderTelemetry(data);
      if (data.mode !== prevMode) {
        if (prevMode) addLog(`Mode robot berubah: ${prevMode} → ${data.mode}`, 'warn');
        prevMode = data.mode;
      }
    } catch (_) {
      setConnected(false);
    }
  }

  function renderTelemetry(d) {
    // Mode badge
    const badge = $('robotModeBadge');
    badge.textContent = d.mode;
    badge.className = `mode-badge mode-${d.mode}`;

    // Mission stepper
    document.querySelectorAll('.mission-bar .step').forEach((el) => {
      el.classList.toggle('active', el.dataset.step === d.mode);
    });
    if (d.lastMissionMs > 0) {
      $('missionTimerText').textContent = `Misi terakhir: ${(d.lastMissionMs / 1000).toFixed(1)} dtk` + (d.missionCompleted ? ' ✓' : '');
    }

    // Uptime & latency
    const sec = Math.floor((d.uptimeMs || 0) / 1000);
    $('telemetryMeta').textContent = `Uptime: ${sec}s • Latency: ${state.latencyMs}ms`;

    // 5 Line sensors
    for (let i = 0; i < 5; i++) {
      const el = $(`ls${i}`);
      if (el) el.classList.toggle('on', Boolean(d.line && d.line[i]));
    }
    const err = Number(d.error || 0);
    $('pidErrVal').textContent = err.toFixed(2);
    $('lastDirVal').textContent = d.lastDir;
    const pct = Math.max(0, Math.min(100, ((err + 4) / 8) * 100));
    $('pidDot').style.left = `${pct}%`;

    // 3 Onboard flame sensors (tampilkan status aktif + RAW 0/1)
    const fLabels = ['L', 'C', 'R'];
    for (let i = 0; i < 3; i++) {
      const el = $(`fl${i}`);
      if (el) {
        el.classList.toggle('on', Boolean(d.flame && d.flame[i]));
        const rawStr = (d.rawFlame && d.rawFlame[i] !== undefined) ? ` (${d.rawFlame[i]})` : '';
        el.textContent = `FLAME ${fLabels[i]}${rawStr}`;
      }
    }

    // Actuators
    $('actMotorL').textContent = `ML: ${d.motorL}`;
    $('actMotorL').classList.toggle('on', d.motorL !== 0);
    $('actMotorR').textContent = `MR: ${d.motorR}`;
    $('actMotorR').classList.toggle('on', d.motorR !== 0);

    state.fanOn = Boolean(d.fan);
    state.lightsOn = Boolean(d.lights);
    state.blueOn = Boolean(d.blueLed);

    $('actFan').textContent = `KIPAS: ${state.fanOn ? 'ON' : 'OFF'}`;
    $('actFan').classList.toggle('on', state.fanOn);
    $('actLights').textContent = `LAMPU: ${state.lightsOn ? 'ON' : 'OFF'}`;
    $('actLights').classList.toggle('on', state.lightsOn);

    $('btnToggleFan').textContent = `🌀 Kipas: ${state.fanOn ? 'ON' : 'OFF'}`;
    $('btnToggleFan').classList.toggle('active', state.fanOn);
    $('btnToggleLights').textContent = `💡 Lampu: ${state.lightsOn ? 'ON' : 'OFF'}`;
    $('btnToggleLights').classList.toggle('active', state.lightsOn);
    $('btnToggleBlue').textContent = `🔵 LED Biru: ${state.blueOn ? 'ON' : 'OFF'}`;
    $('btnToggleBlue').classList.toggle('active', state.blueOn);
  }

  // ===== CAMERA & 3-ZONE FIRE DETECTION =====
  async function populateCameras() {
    if (!navigator.mediaDevices || !navigator.mediaDevices.enumerateDevices) return;
    try {
      const devices = await navigator.mediaDevices.enumerateDevices();
      const cams = devices.filter((d) => d.kind === 'videoinput');
      const sel = $('cameraSelect');
      const cur = sel.value;
      sel.innerHTML = '';
      cams.forEach((c, idx) => {
        const opt = document.createElement('option');
        opt.value = c.deviceId;
        opt.textContent = c.label || `Kamera ${idx + 1}`;
        sel.appendChild(opt);
      });
      if (cur) sel.value = cur;
    } catch (_) {}
  }

  async function startCamera() {
    if (!navigator.mediaDevices || !navigator.mediaDevices.getUserMedia) {
      addLog('Browser tidak mendukung getUserMedia. Pastikan buka lewat http://localhost:8080', 'err');
      return;
    }
    try {
      stopCamera();
      const deviceId = $('cameraSelect').value;
      const constraints = {
        video: deviceId ? { deviceId: { exact: deviceId }, width: 640, height: 360 } : { width: 640, height: 360 },
        audio: false,
      };
      const stream = await navigator.mediaDevices.getUserMedia(constraints);
      state.camStream = stream;
      videoEl.srcObject = stream;
      await videoEl.play();
      state.camRunning = true;
      $('camPlaceholder').style.display = 'none';
      $('btnToggleCam').textContent = '⏹ Stop Kamera';
      $('btnToggleCam').classList.remove('btn-primary');
      $('btnToggleCam').classList.add('btn-danger');
      addLog('Kamera aktif — deteksi api 3 sisi berjalan', 'ok');
      await populateCameras();
    } catch (err) {
      addLog(`Gagal membuka kamera: ${err.message}`, 'err');
    }
  }

  function stopCamera() {
    if (state.camStream) {
      state.camStream.getTracks().forEach((t) => t.stop());
      state.camStream = null;
    }
    state.camRunning = false;
    $('camPlaceholder').style.display = 'flex';
    $('btnToggleCam').textContent = '▶ Mulai Kamera';
    $('btnToggleCam').classList.remove('btn-danger');
    $('btnToggleCam').classList.add('btn-primary');
  }

  function mapZonesForRobot(z) {
    // Jika laptop menghadap robot di depan lilin, kiri layar = kanan robot
    if (state.mirrorRobot) {
      return { l: z.R, c: z.C, r: z.L };
    }
    return { l: z.L, c: z.C, r: z.R };
  }

  function updateZoneMapLabels() {
    $('zoneMapL').textContent = state.mirrorRobot ? '(Robot: Kanan)' : '(Robot: Kiri)';
    $('zoneMapR').textContent = state.mirrorRobot ? '(Robot: Kiri)' : '(Robot: Kanan)';
  }

  function processVisionFrame() {
    const W = canvas.width;
    const H = canvas.height;
    const pw = procCanvas.width;
    const ph = procCanvas.height;

    const split1Px = Math.round((state.vCfg.split1 / 100) * pw);
    const split2Px = Math.round((state.vCfg.split2 / 100) * pw);
    const topPx = Math.round((state.vCfg.roiTop / 100) * ph);
    const botPx = Math.round((state.vCfg.roiBottom / 100) * ph);

    let firePxL = 0, firePxC = 0, firePxR = 0;
    let totalL = 1, totalC = 1, totalR = 1;

    if (state.camRunning && videoEl.readyState >= 2) {
      // Draw full frame to main canvas
      ctx.drawImage(videoEl, 0, 0, W, H);
      // Draw scaled frame to processing canvas
      procCtx.drawImage(videoEl, 0, 0, pw, ph);
      const img = procCtx.getImageData(0, 0, pw, ph);
      const data = img.data;

      const roiH = Math.max(1, botPx - topPx);
      totalL = Math.max(1, split1Px * roiH);
      totalC = Math.max(1, (split2Px - split1Px) * roiH);
      totalR = Math.max(1, (pw - split2Px) * roiH);

      const minBright = state.vCfg.bright;
      const minWarmth = state.vCfg.warmth;

      // Optional flame pixel mask overlay
      const scaleX = W / pw;
      const scaleY = H / ph;
      if (state.showMask) ctx.fillStyle = 'rgba(255, 60, 0, 0.55)';

      for (let y = topPx; y < botPx; y++) {
        for (let x = 0; x < pw; x++) {
          const i = (y * pw + x) * 4;
          const r = data[i];
          const g = data[i + 1];
          const b = data[i + 2];

          // Flame heuristic: very bright core OR bright warm yellow-orange flame
          const lum = 0.299 * r + 0.587 * g + 0.114 * b;
          const isWarmFire = r >= minBright && g >= minBright * 0.52 && (r - b) >= minWarmth && r >= g;
          const isHotCore = lum >= Math.min(253, minBright + 28) && r >= 245 && g >= 225 && (r - b) >= Math.max(10, minWarmth * 0.35);

          if (isWarmFire || isHotCore) {
            if (x < split1Px) firePxL++;
            else if (x < split2Px) firePxC++;
            else firePxR++;

            if (state.showMask) {
              ctx.fillRect(x * scaleX, y * scaleY, Math.ceil(scaleX), Math.ceil(scaleY));
            }
          }
        }
      }

      state.rawPct.L = (firePxL / totalL) * 100;
      state.rawPct.C = (firePxC / totalC) * 100;
      state.rawPct.R = (firePxR / totalR) * 100;
    } else {
      ctx.fillStyle = '#060911';
      ctx.fillRect(0, 0, W, H);
      state.rawPct.L = state.simFire.L ? 5.0 : 0;
      state.rawPct.C = state.simFire.C ? 5.0 : 0;
      state.rawPct.R = state.simFire.R ? 5.0 : 0;
    }

    // Combine camera detection + simulation buttons
    const detL = state.simFire.L || state.rawPct.L >= state.vCfg.minArea;
    const detC = state.simFire.C || state.rawPct.C >= state.vCfg.minArea;
    const detR = state.simFire.R || state.rawPct.R >= state.vCfg.minArea;

    state.zoneFire.L = detL;
    state.zoneFire.C = detC;
    state.zoneFire.R = detR;

    const anyNow = detL || detC || detR;
    const now = performance.now();

    // Debounce fire trigger & clear confirmation
    if (anyNow) {
      state.clearSinceMs = 0;
      if (state.fireSinceMs === 0) state.fireSinceMs = now;
      if (!state.confirmedAnyFire && (now - state.fireSinceMs) >= state.vCfg.debounceMs) {
        state.confirmedAnyFire = true;
        addLog(`🔥 Api terkonfirmasi kamera! [L:${detL ? 1 : 0} C:${detC ? 1 : 0} R:${detR ? 1 : 0}]`, 'warn');
        if (state.autoMission && state.connected && state.status && state.status.mode === 'IDLE') {
          pushVisionToEsp('start_mission');
          addLog('🚀 Auto-Mission: mengirim perintah jalan menuju zona api!', 'ok');
        }
      }
    } else {
      state.fireSinceMs = 0;
      if (state.confirmedAnyFire) {
        if (state.clearSinceMs === 0) state.clearSinceMs = now;
        if ((now - state.clearSinceMs) >= state.vCfg.clearMs) {
          state.confirmedAnyFire = false;
          state.clearSinceMs = 0;
          addLog('✅ Seluruh 3 zona kamera terkonfirmasi PADAM!', 'ok');
          if (state.autoMission && state.connected && state.status &&
              (state.status.mode === 'EXTINGUISH' || state.status.mode === 'AUTO_GO')) {
            pushVisionToEsp('return_start');
            addLog('↩ Auto-Mission: mengirim perintah putar balik & kembali ke start!', 'ok');
          }
        }
      }
    }

    // Draw 3-zone grid & ROI overlay on canvas
    const x1 = (state.vCfg.split1 / 100) * W;
    const x2 = (state.vCfg.split2 / 100) * W;
    const yTop = (state.vCfg.roiTop / 100) * H;
    const yBot = (state.vCfg.roiBottom / 100) * H;

    // Dim outside ROI
    ctx.fillStyle = 'rgba(0, 0, 0, 0.45)';
    if (yTop > 0) ctx.fillRect(0, 0, W, yTop);
    if (yBot < H) ctx.fillRect(0, yBot, W, H - yBot);

    // Highlight active fire zones
    const zones = [
      { key: 'L', label: 'KIRI', x: 0, w: x1, on: detL },
      { key: 'C', label: 'TENGAH', x: x1, w: x2 - x1, on: detC },
      { key: 'R', label: 'KANAN', x: x2, w: W - x2, on: detR },
    ];
    zones.forEach((z) => {
      if (z.on) {
        ctx.fillStyle = 'rgba(255, 87, 34, 0.14)';
        ctx.fillRect(z.x, yTop, z.w, yBot - yTop);
      }
      ctx.font = 'bold 14px Segoe UI, sans-serif';
      ctx.fillStyle = z.on ? '#ff7043' : '#94a3b8';
      ctx.fillText(`${z.label} ${z.on ? '🔥 API' : '• AMAN'}`, z.x + 10, Math.max(20, yTop + 22));
    });

    // Divider lines
    ctx.strokeStyle = 'rgba(148, 163, 184, 0.75)';
    ctx.lineWidth = 2;
    ctx.setLineDash([6, 4]);
    ctx.beginPath();
    ctx.moveTo(x1, yTop); ctx.lineTo(x1, yBot);
    ctx.moveTo(x2, yTop); ctx.lineTo(x2, yBot);
    ctx.stroke();

    // ROI border
    ctx.setLineDash([]);
    ctx.strokeStyle = 'rgba(59, 130, 246, 0.75)';
    ctx.strokeRect(1, yTop, W - 2, yBot - yTop);

    // Update 3-zone DOM cards
    updateZoneCard('L', detL, state.rawPct.L);
    updateZoneCard('C', detC, state.rawPct.C);
    updateZoneCard('R', detR, state.rawPct.R);

    // Stream vision state to ESP32 every 250ms
    if (state.connected && (now - state.lastVisionPushMs >= 250)) {
      state.lastVisionPushMs = now;
      pushVisionToEsp();
    }

    requestAnimationFrame(processVisionFrame);
  }

  function updateZoneCard(key, on, pct) {
    $(`zoneCard${key}`).classList.toggle('fire', on);
    $(`zoneState${key}`).textContent = on ? '🔥 API' : 'PADAM';
    $(`zonePct${key}`).textContent = `${pct.toFixed(2)}%`;
    const barW = Math.min(100, (pct / Math.max(0.5, state.vCfg.minArea * 4)) * 100);
    $(`zoneBar${key}`).style.width = `${barW}%`;
  }

  async function pushVisionToEsp(cmd = null) {
    if (!state.connected) return;
    const mapped = mapZonesForRobot(state.zoneFire);
    const payload = {
      l: mapped.l,
      c: mapped.c,
      r: mapped.r,
      auto: state.autoMission,
    };
    if (cmd) payload.cmd = cmd;
    try {
      await espFetch('/api/vision', 'POST', payload);
    } catch (_) {}
  }

  // ===== MANUAL RC CONTROL =====
  function calcMotorForDir(dir) {
    const spd = Number($('manualSpeed').value);
    const trn = Number($('manualTurn').value);
    switch (dir) {
      case 'fwd':   return [spd, spd];
      case 'back':  return [-spd, -spd];
      case 'left':  return [-trn, trn];
      case 'right': return [trn, -trn];
      case 'fl':    return [Math.round(spd * 0.35), spd];
      case 'fr':    return [spd, Math.round(spd * 0.35)];
      case 'bl':    return [-Math.round(spd * 0.35), -spd];
      case 'br':    return [-spd, -Math.round(spd * 0.35)];
      default:      return [0, 0];
    }
  }

  async function sendManualMotor(l, r) {
    try {
      await espFetch('/api/manual', 'POST', { left: l, right: r });
    } catch (_) {}
  }

  function startDrive(dir) {
    if (dir === 'stop') {
      stopDrive(true);
      return;
    }
    if (state.activeDir === dir) return;
    state.activeDir = dir;
    highlightDpad(dir);
    const [l, r] = calcMotorForDir(dir);
    sendManualMotor(l, r);

    clearInterval(state.manualHeartbeat);
    state.manualHeartbeat = setInterval(() => {
      if (state.activeDir) {
        const [ml, mr] = calcMotorForDir(state.activeDir);
        sendManualMotor(ml, mr);
      }
    }, 250);
  }

  function stopDrive(fullIdle = false) {
    state.activeDir = null;
    clearInterval(state.manualHeartbeat);
    state.manualHeartbeat = null;
    highlightDpad(null);
    if (fullIdle) {
      espFetch('/api/manual', 'POST', { stop: true }).catch(() => {});
    } else {
      sendManualMotor(0, 0);
    }
  }

  function highlightDpad(dir) {
    document.querySelectorAll('.dpad-btn').forEach((b) => {
      b.classList.toggle('pressed', b.dataset.dir === dir);
    });
  }

  // ===== CALIBRATION CONFIG =====
  const cfgFields = [
    ['cfgLeftGain', 'leftGain', 'float'],
    ['cfgRightGain', 'rightGain', 'float'],
    ['cfgBaseSpeed', 'baseSpeed', 'int'],
    ['cfgMidSpeed', 'midSpeed', 'int'],
    ['cfgSharpSpeed', 'sharpSpeed', 'int'],
    ['cfgSearchSpeed', 'searchSpeed', 'int'],
    ['cfgSweepSpeed', 'sweepSpeed', 'int'],
    ['cfgKp', 'Kp', 'float'],
    ['cfgKpMid', 'KpMid', 'float'],
    ['cfgKpSharp', 'KpSharp', 'float'],
    ['cfgKd', 'Kd', 'float'],
    ['cfgUturnSpeed', 'uturnSpeed', 'int'],
    ['cfgUturnMinMs', 'uturnMinMs', 'int'],
    ['cfgUturnMaxMs', 'uturnMaxMs', 'int'],
    ['cfgUturnDir', 'uturnDir', 'int'],
    ['cfgFanSpeed', 'fanSpeed', 'int'],
    ['cfgFanAfterMs', 'fanAfterMs', 'int'],
    ['cfgFlameBrakeMs', 'flameBrakeMs', 'int'],
    ['cfgFlameBrakePower', 'flameBrakePower', 'int'],
    ['cfgFlameStopMs', 'flameStopMs', 'int'],
    ['cfgFlameApproachMs', 'flameApproachMs', 'int'],
    ['cfgFlameApproachSpeed', 'flameApproachSpeed', 'int'],
    ['cfgFlameCenterHoldMs', 'flameCenterHoldMs', 'int'],
    ['cfgAllBlackStopMs', 'allBlackStopMs', 'int'],
    ['cfgLostStraightMs', 'lostStraightMs', 'int'],
    ['cfgLostTurnMs', 'lostTurnMs', 'int'],
    ['cfgBlackIsHigh', 'blackIsHigh', 'bool'],
    ['cfgFlameActiveLow', 'flameActiveLow', 'bool'],
  ];

  function populateConfigForm(cfg) {
    cfgFields.forEach(([id, key, type]) => {
      const el = $(id);
      if (!el || cfg[key] === undefined) return;
      if (type === 'bool') el.value = cfg[key] ? 'true' : 'false';
      else if (type === 'float') el.value = Number(cfg[key]).toFixed(key.includes('Gain') ? 2 : 0);
      else el.value = String(cfg[key]);
    });
  }

  function readConfigForm() {
    const out = {};
    cfgFields.forEach(([id, key, type]) => {
      const el = $(id);
      if (!el) return;
      if (type === 'bool') out[key] = el.value === 'true';
      else if (type === 'float') out[key] = parseFloat(el.value);
      else out[key] = parseInt(el.value, 10);
    });
    return out;
  }

  async function loadEspConfig() {
    try {
      const cfg = await espFetch('/api/config');
      populateConfigForm(cfg);
      state.configLoaded = true;
      addLog('Konfigurasi kalibrasi berhasil dimuat dari ESP32', 'ok');
      showToast('↻ Kalibrasi dimuat dari ESP32', 'ok');
    } catch (err) {
      feedbackAction(`Gagal memuat konfigurasi: ${err.message}`, 'err');
    }
  }

  async function saveEspConfig(persistFlash) {
    const payload = readConfigForm();
    payload.save = persistFlash;
    try {
      const res = await espFetch(`/api/config${persistFlash ? '?save=1' : ''}`, 'POST', payload);
      populateConfigForm(res);
      feedbackAction(persistFlash ? '💾 Kalibrasi disimpan permanen ke Flash ESP32!' : '✓ Kalibrasi diterapkan ke RAM ESP32', 'ok');
    } catch (err) {
      feedbackAction(`Gagal menyimpan kalibrasi: ${err.message}`, 'err');
    }
  }

  // ===== WIRE UI EVENTS =====
  function bindEvents() {
    // Global button click visual feedback
    document.querySelectorAll('.btn').forEach((btn) => {
      btn.addEventListener('click', () => {
        btn.classList.remove('btn-clicked');
        void btn.offsetWidth;
        btn.classList.add('btn-clicked');
        setTimeout(() => btn.classList.remove('btn-clicked'), 240);
      });
    });

    // Transport & IP & reconnect
    const updateTransportUI = () => {
      const isMqtt = state.transport === 'mqtt';
      $('espIpInput').style.display = isMqtt ? 'none' : 'inline-block';
      $('mqttBrokerBadge').style.display = isMqtt ? 'inline-block' : 'none';
    };
    $('transportSelect').value = state.transport;
    updateTransportUI();
    $('transportSelect').addEventListener('change', (e) => {
      state.transport = e.target.value;
      localStorage.setItem('lf_transport', state.transport);
      state.connected = false;
      state.configLoaded = false;
      updateTransportUI();
      addLog(`Protokol koneksi diganti ke ${state.transport.toUpperCase()}`, 'info');
      pollStatus();
    });

    $('espIpInput').value = state.espIp;
    $('btnReconnect').addEventListener('click', () => {
      state.espIp = $('espIpInput').value.trim() || 'linefollower.local';
      localStorage.setItem('lf_esp_ip', state.espIp);
      state.configLoaded = false;
      addLog(`Sinkronisasi ulang (${state.transport.toUpperCase()})...`, 'info');
      pollStatus();
    });

    // Emergency stop
    $('btnEmergencyStop').addEventListener('click', () => {
      stopDrive(true);
      state.autoMission = false;
      $('chkAutoMission').checked = false;
      feedbackAction('⛔ EMERGENCY STOP! Robot berhenti & Auto-Mission nonaktif.', 'err');
    });

    // Tabs
    document.querySelectorAll('.tab-btn').forEach((btn) => {
      btn.addEventListener('click', () => {
        document.querySelectorAll('.tab-btn').forEach((b) => b.classList.remove('active'));
        document.querySelectorAll('.tab-pane').forEach((p) => p.classList.remove('active'));
        btn.classList.add('active');
        $(`tab-${btn.dataset.tab}`).classList.add('active');
      });
    });

    // Camera toggle
    $('btnToggleCam').addEventListener('click', () => {
      if (state.camRunning) stopCamera();
      else startCamera();
    });
    $('cameraSelect').addEventListener('change', () => {
      if (state.camRunning) startCamera();
    });

    // Vision toggles
    $('chkAutoMission').addEventListener('change', (e) => {
      state.autoMission = e.target.checked;
      addLog(`Auto-Mission Kamera: ${state.autoMission ? 'AKTIF' : 'NONAKTIF'}`, state.autoMission ? 'ok' : 'warn');
      pushVisionToEsp();
    });
    $('chkMirrorRobot').addEventListener('change', (e) => {
      state.mirrorRobot = e.target.checked;
      updateZoneMapLabels();
    });
    $('chkShowMask').addEventListener('change', (e) => {
      state.showMask = e.target.checked;
    });

    // Vision calibration sliders
    const syncVCfg = () => {
      state.vCfg.split1 = Number($('vSplit1').value);
      state.vCfg.split2 = Number($('vSplit2').value);
      state.vCfg.roiTop = Number($('vRoiTop').value);
      state.vCfg.roiBottom = Number($('vRoiBottom').value);
      state.vCfg.bright = Number($('vBright').value);
      state.vCfg.warmth = Number($('vWarmth').value);
      state.vCfg.minArea = Number($('vMinArea').value);
      state.vCfg.debounceMs = Number($('vDebounce').value);
      state.vCfg.clearMs = Number($('vClearMs').value);

      $('valSplit1').textContent = state.vCfg.split1;
      $('valSplit2').textContent = state.vCfg.split2;
      $('valRoiTop').textContent = state.vCfg.roiTop;
      $('valRoiBottom').textContent = state.vCfg.roiBottom;
      $('valBright').textContent = state.vCfg.bright;
      $('valWarmth').textContent = state.vCfg.warmth;
      $('valMinArea').textContent = state.vCfg.minArea.toFixed(2);
      $('valDebounce').textContent = state.vCfg.debounceMs;
      $('valClearMs').textContent = state.vCfg.clearMs;

      localStorage.setItem('lf_vision_cfg', JSON.stringify(state.vCfg));
    };

    // Init vision slider DOM values
    $('vSplit1').value = state.vCfg.split1;
    $('vSplit2').value = state.vCfg.split2;
    $('vRoiTop').value = state.vCfg.roiTop;
    $('vRoiBottom').value = state.vCfg.roiBottom;
    $('vBright').value = state.vCfg.bright;
    $('vWarmth').value = state.vCfg.warmth;
    $('vMinArea').value = state.vCfg.minArea;
    $('vDebounce').value = state.vCfg.debounceMs;
    $('vClearMs').value = state.vCfg.clearMs;
    syncVCfg();

    ['vSplit1', 'vSplit2', 'vRoiTop', 'vRoiBottom', 'vBright', 'vWarmth', 'vMinArea', 'vDebounce', 'vClearMs'].forEach((id) => {
      $(id).addEventListener('input', syncVCfg);
    });

    // Simulation buttons
    document.querySelectorAll('.sim-btn').forEach((btn) => {
      btn.addEventListener('click', () => {
        const z = btn.dataset.sim;
        state.simFire[z] = !state.simFire[z];
        btn.classList.toggle('fire-on', state.simFire[z]);
        addLog(`Simulasi Api Sisi ${z}: ${state.simFire[z] ? 'NYALA' : 'PADAM'}`, 'info');
      });
    });
    $('btnSimClear').addEventListener('click', () => {
      state.simFire.L = state.simFire.C = state.simFire.R = false;
      document.querySelectorAll('.sim-btn').forEach((b) => b.classList.remove('fire-on'));
      addLog('Simulasi Api: semua dipadamkan', 'ok');
    });

    // Mission override buttons
    $('btnForceStartMission').addEventListener('click', () => {
      espFetch('/api/mode', 'POST', { mode: 'AUTO_GO' })
        .then(() => addLog('🚀 Perintah Mulai Misi Auto dikirim ke ESP32', 'ok'))
        .catch((e) => addLog(`Gagal: ${e.message}`, 'err'));
    });
    $('btnForceReturn').addEventListener('click', () => {
      espFetch('/api/vision', 'POST', { l: false, c: false, r: false, auto: state.autoMission, cmd: 'return_start' })
        .then(() => addLog('↩ Perintah Putar Balik & Kembali ke Start dikirim', 'warn'))
        .catch((e) => addLog(`Gagal: ${e.message}`, 'err'));
    });

    // D-Pad pointer events
    document.querySelectorAll('.dpad-btn').forEach((btn) => {
      const dir = btn.dataset.dir;
      btn.addEventListener('pointerdown', (e) => {
        e.preventDefault();
        startDrive(dir);
      });
      const release = () => { if (dir !== 'stop') stopDrive(false); };
      btn.addEventListener('pointerup', release);
      btn.addEventListener('pointerleave', release);
      btn.addEventListener('pointercancel', release);
    });

    // Manual speed labels
    $('manualSpeed').addEventListener('input', (e) => { $('valManualSpd').textContent = e.target.value; });
    $('manualTurn').addEventListener('input', (e) => { $('valManualTurn').textContent = e.target.value; });

    // Actuator & quick test buttons
    $('btnToggleFan').addEventListener('click', () => {
      const next = !state.fanOn;
      espFetch('/api/manual', 'POST', { fan: next })
        .then(() => feedbackAction(`🌀 Kipas ${next ? 'DINYALAKAN' : 'DIMATIKAN'}`, 'ok'))
        .catch((e) => feedbackAction(`Gagal kontrol kipas: ${e.message}`, 'err'));
    });
    $('btnToggleLights').addEventListener('click', () => {
      const next = !state.lightsOn;
      espFetch('/api/manual', 'POST', { lights: next })
        .then(() => feedbackAction(`💡 Lampu ${next ? 'DINYALAKAN' : 'DIMATIKAN'}`, 'ok'))
        .catch((e) => feedbackAction(`Gagal kontrol lampu: ${e.message}`, 'err'));
    });
    $('btnToggleBlue').addEventListener('click', () => {
      const next = !state.blueOn;
      espFetch('/api/manual', 'POST', { blueLed: next })
        .then(() => feedbackAction(`🔵 LED Biru ${next ? 'DINYALAKAN' : 'DIMATIKAN'}`, 'ok'))
        .catch((e) => feedbackAction(`Gagal kontrol LED Biru: ${e.message}`, 'err'));
    });
    $('btnBeep').addEventListener('click', () => {
      espFetch('/api/manual', 'POST', { beep: true })
        .then(() => feedbackAction('🔔 Buzzer dibunyikan', 'ok'))
        .catch((e) => feedbackAction(`Gagal tes buzzer: ${e.message}`, 'err'));
    });
    $('btnManualLine').addEventListener('click', () => {
      espFetch('/api/mode', 'POST', { mode: 'MANUAL_LINE' })
        .then(() => feedbackAction('▶ Mode Line Follower Manual diaktifkan', 'ok'))
        .catch((e) => feedbackAction(`Gagal: ${e.message}`, 'err'));
    });
    $('btnTestStraight').addEventListener('click', () => {
      espFetch('/api/manual', 'POST', { testStraight: true })
        .then(() => feedbackAction('📏 Tes Jalan Lurus 2 detik dimulai', 'info'))
        .catch((e) => feedbackAction(`Gagal: ${e.message}`, 'err'));
    });
    $('btnTestUTurn').addEventListener('click', () => {
      espFetch('/api/manual', 'POST', { testUTurn: true })
        .then(() => feedbackAction('🔄 Tes Putar Balik 240° dimulai', 'info'))
        .catch((e) => feedbackAction(`Gagal: ${e.message}`, 'err'));
    });
    $('btnTestExtinguish').addEventListener('click', () => {
      espFetch('/api/mode', 'POST', { mode: 'EXTINGUISH' })
        .then(() => feedbackAction('🧯 Tes Pemadaman Penuh dimulai', 'warn'))
        .catch((e) => feedbackAction(`Gagal: ${e.message}`, 'err'));
    });
    const startFlameCal = () => {
      espFetch('/api/mode', 'POST', { mode: 'FLAME_CAL' })
        .then(() => feedbackAction('🛑 Mode Kalibrasi Api (FLAME_CAL) aktif: berhenti saat ada api!', 'warn'))
        .catch((e) => feedbackAction(`Gagal: ${e.message}`, 'err'));
    };
    $('btnTestFlameCal').addEventListener('click', startFlameCal);
    $('btnCalFlameStop').addEventListener('click', startFlameCal);

    // Keyboard controls
    const keyMap = {
      KeyW: 'fwd', ArrowUp: 'fwd',
      KeyS: 'back', ArrowDown: 'back',
      KeyA: 'left', ArrowLeft: 'left',
      KeyD: 'right', ArrowRight: 'right',
    };
    window.addEventListener('keydown', (e) => {
      if (e.target.tagName === 'INPUT' || e.target.tagName === 'SELECT') return;
      if (e.code === 'Space') {
        e.preventDefault();
        $('btnEmergencyStop').click();
        return;
      }
      if (!$('chkKeyboard').checked) return;
      if (e.code === 'KeyF') {
        e.preventDefault();
        $('btnToggleFan').click();
        return;
      }
      const dir = keyMap[e.code];
      if (dir) {
        e.preventDefault();
        startDrive(dir);
      }
    });
    window.addEventListener('keyup', (e) => {
      if (!$('chkKeyboard').checked) return;
      if (keyMap[e.code] && state.activeDir === keyMap[e.code]) {
        stopDrive(false);
      }
    });

    // Calibration buttons & gain nudgers
    document.querySelectorAll('[data-nudge]').forEach((btn) => {
      btn.addEventListener('click', () => {
        const input = $(btn.dataset.nudge);
        const delta = parseFloat(btn.dataset.delta);
        const next = Math.max(0.5, Math.min(1.5, parseFloat(input.value || '1') + delta));
        input.value = next.toFixed(2);
        if (state.connected) saveEspConfig(false);
      });
    });

    $('btnLoadCfg').addEventListener('click', loadEspConfig);
    $('btnApplyCfg').addEventListener('click', () => saveEspConfig(false));
    $('btnSaveCfg').addEventListener('click', () => saveEspConfig(true));
    $('btnResetCfg').addEventListener('click', async () => {
      if (!confirm('Reset semua kalibrasi ESP32 ke nilai default?')) return;
      try {
        const cfg = await espFetch('/api/config/reset', 'POST', {});
        populateConfigForm(cfg);
        addLog('↺ Kalibrasi ESP32 direset ke default', 'warn');
      } catch (err) {
        addLog(`Gagal reset kalibrasi: ${err.message}`, 'err');
      }
    });

    $('btnClearLog').addEventListener('click', () => { $('logBox').innerHTML = ''; });
  }

  // ===== INIT =====
  bindEvents();
  updateZoneMapLabels();
  populateCameras();
  addLog('Dashboard + MQTT Broker siap. ESP32 akan auto-connect lewat WiFi "BACKBURNER".', 'info');

  pollStatus();
  setInterval(pollStatus, 220);
  requestAnimationFrame(processVisionFrame);
})();
