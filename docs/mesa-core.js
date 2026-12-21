// =====================================================================
//  Mesa Niveladora - núcleo partilhado pelas páginas (Bluetooth + sensores)
//  Usado por index.html (app simples) e debug.html (app de diagnóstico).
// =====================================================================
(function () {
  const SVC = '0000ffe0-0000-1000-8000-00805f9b34fb';   // UUID completo (Bluefy)
  const CHR = '0000ffe1-0000-1000-8000-00805f9b34fb';
  const SEND_MS = 66;                                    // ~15 Hz para o "f"
  const MODES = ['OFF', 'MANUAL', 'AUTO', 'SEGUIR'];
  const enc = new TextEncoder(), dec = new TextDecoder();

  // ---------------- opções guardadas no telemóvel ----------------
  const OPT_KEY = 'mesa-opts-v2';                  // v2: limite por defeito 45°
  const defaults = { invR: false, invP: false, swap: false, scale: 1.0, lim: 45, zr: 0, zp: 0 };
  function loadOpts() {
    try { return Object.assign({}, defaults, JSON.parse(localStorage.getItem(OPT_KEY) || '{}')); }
    catch (e) { return Object.assign({}, defaults); }
  }
  function saveOpts() {
    try { localStorage.setItem(OPT_KEY, JSON.stringify(M.opts)); } catch (e) {}
  }

  const M = {
    MODES,
    MAX_ANGLE: 45,                   // escala da mira e limite máximo do envio
    opts: loadOpts(),
    connected: false,
    sensorsOn: false,
    wantFollow: false,
    mode: null,                      // 0..3 conforme a telemetria
    plat: { r: null, p: null, ur: null, up: null },
    phone: { r: 0, p: 0 },
    deviceName: '',
    onLog: () => {},                 // (texto)
    onChange: () => {},              // chamado quando muda ligação/modo/sensores
    saveOpts,
  };

  let device = null, chr = null, rxBuf = '';
  let writing = false, pendingF = null;
  const queue = [];
  let raw = { r: 0, p: 0 };

  const errTxt = e => (e && (e.name || e.message)) ? `${e.name || ''} ${e.message || ''}`.trim() : String(e);
  const log = t => M.onLog(t);
  const changed = () => M.onChange();

  // ---------------- Bluetooth ----------------
  M.hasBluetooth = () => !!navigator.bluetooth;

  M.connect = async function (byService = false) {
    if (!navigator.bluetooth) {
      alert('Este browser não tem Bluetooth. Abre a página na app Bluefy.');
      return false;
    }
    try {
      // tem de ser a 1.ª coisa após o toque (o iOS exige "gesto do utilizador")
      device = await navigator.bluetooth.requestDevice(byService
        ? { filters: [{ services: [SVC] }], optionalServices: [SVC] }
        : { acceptAllDevices: true, optionalServices: [SVC] });
      device.addEventListener('gattserverdisconnected', onDisconnect);
      const server = await device.gatt.connect();
      const svc = await server.getPrimaryService(SVC);
      chr = await svc.getCharacteristic(CHR);
      await chr.startNotifications();
      chr.addEventListener('characteristicvaluechanged', onRx);
      M.connected = true;
      M.deviceName = device.name || 'módulo';
      log('Ligado a ' + M.deviceName);
      changed();
      M.send('?');
      return true;
    } catch (e) {
      log('Erro BLE: ' + errTxt(e));
      if (!/cancel/i.test(errTxt(e))) alert('Bluetooth: ' + errTxt(e));
      M.connected = false; changed();
      return false;
    }
  };

  M.disconnect = function () {
    if (device && device.gatt.connected) device.gatt.disconnect();
  };

  function onDisconnect() {
    chr = null; M.connected = false; M.wantFollow = false;
    log('Bluetooth desligado'); changed();
  }

  M.send = function (text) {
    if (!chr) return false;
    queue.push(text); pump();
    return true;
  };
  function sendFollow(text) { if (chr) { pendingF = text; pump(); } }

  async function pump() {
    if (writing || !chr) return;
    let next;
    if (queue.length) next = queue.shift();
    else if (pendingF) { next = pendingF; pendingF = null; }
    else return;
    writing = true;
    try {
      const data = enc.encode(next + '\n');
      if (chr.properties && chr.properties.writeWithoutResponse && chr.writeValueWithoutResponse)
        await chr.writeValueWithoutResponse(data);
      else await chr.writeValue(data);
    } catch (e) { log('Erro a enviar: ' + errTxt(e)); }
    writing = false;
    if (queue.length || pendingF) pump();
  }

  // Telemetria: "M3 R:1.2 P:-0.8 uR:0.0 uP:0.0"
  const TEL = /^M(\d)\s+R:(-?[\d.]+)\s+P:(-?[\d.]+)\s+uR:(-?[\d.]+)\s+uP:(-?[\d.]+)/;
  function onRx(ev) {
    rxBuf += dec.decode(ev.target.value);
    let i;
    while ((i = rxBuf.indexOf('\n')) >= 0) {
      const line = rxBuf.slice(0, i).replace('\r', '').trim();
      rxBuf = rxBuf.slice(i + 1);
      if (line) handleLine(line);
    }
    if (rxBuf.length > 300) rxBuf = '';
  }
  function setMode(k) { if (M.mode !== k) { M.mode = k; changed(); } }
  function handleLine(line) {
    const m = TEL.exec(line);
    if (m) {
      M.plat = { r: +m[2], p: +m[3], ur: +m[4], up: +m[5] };
      setMode(+m[1]);
      return;
    }
    if (/modo OFF|recusado/.test(line)) { M.wantFollow = false; }
    const mm = /modo (\w+)/.exec(line);
    if (mm) { const k = MODES.indexOf(mm[1]); if (k >= 0) setMode(k); }
    log(line);
  }

  // ---------------- sensores do telemóvel ----------------
  M.enableSensors = async function () {
    try {
      if (typeof DeviceOrientationEvent !== 'undefined' &&
          typeof DeviceOrientationEvent.requestPermission === 'function') {
        const res = await DeviceOrientationEvent.requestPermission();
        if (res !== 'granted') { log('Permissão de movimento recusada'); return false; }
      }
      window.addEventListener('deviceorientation', e => {
        if (e.beta === null || e.gamma === null) return;
        raw = { r: e.gamma, p: e.beta };      // gamma: esq/dir, beta: frente/trás
      });
      M.sensorsOn = true; changed();
      return true;
    } catch (e) { log('Erro sensores: ' + errTxt(e)); return false; }
  };

  M.zeroPhone = function () {
    M.opts.zr = raw.r; M.opts.zp = raw.p; saveOpts();
    log('Zero do telemóvel definido');
  };

  function computePhone() {
    const o = M.opts;
    let r = raw.r - o.zr, p = raw.p - o.zp;
    if (o.swap) [r, p] = [p, r];
    if (o.invR) r = -r;
    if (o.invP) p = -p;
    const lim = Math.min(o.lim, M.MAX_ANGLE);
    r = Math.max(-lim, Math.min(lim, r * o.scale));
    p = Math.max(-lim, Math.min(lim, p * o.scale));
    M.phone = { r, p };
  }

  // ---------------- comandos de alto nível ----------------
  M.follow = function () {
    if (!M.connected) return 'ble';
    if (!M.sensorsOn) return 'sensors';
    M.wantFollow = true; M.send('m 3'); log('> m 3 (Seguir)');
    return 'ok';
  };
  M.level = function () {
    if (!M.connected) return 'ble';
    M.wantFollow = false; M.send('sp 0 0'); M.send('m 2'); log('> m 2 (Nivelar)');
    return 'ok';
  };
  M.goTo = function (r, p) {           // posição fixa em AUTO
    if (!M.connected) return 'ble';
    M.wantFollow = false;
    M.send(`sp ${r} ${p}`); M.send('m 2'); log(`> sp ${r} ${p}, m 2`);
    return 'ok';
  };
  M.stop = function () {
    if (!M.connected) return 'ble';
    M.wantFollow = false; M.send('m 0'); log('> m 0 (Parar)');
    return 'ok';
  };
  M.zeroPlatform = function () {      // plataforma tem de estar nivelada à mão
    if (!M.connected) return 'ble';
    M.wantFollow = false; M.send('m 0'); M.send('z'); log('> m 0, z (Zero plataforma)');
    return 'ok';
  };
  M.calibrate = function () {         // giroscópio + zero da plataforma
    if (!M.connected) return 'ble';
    M.wantFollow = false; M.send('m 0'); M.send('c'); M.send('z'); log('> m 0, c, z (Calibrar)');
    return 'ok';
  };

  // ---------------- ciclo de envio ----------------
  setInterval(() => {
    computePhone();
    if (chr && M.sensorsOn && (M.wantFollow || M.mode === 3) && !document.hidden) {
      sendFollow(`f ${M.phone.r.toFixed(1)} ${M.phone.p.toFixed(1)}`);
    }
  }, SEND_MS);

  // sinal de vida: linha vazia 1x/s (a mesa usa-o para o LED azul de "à espera do telemóvel")
  setInterval(() => { if (chr && !queue.length && !pendingF && !writing) M.send(''); }, 1000);

  // ---------------- desenho da mira (partilhado) ----------------
  // cores: objeto {line, text, phone, plat}
  M.drawSight = function (canvas, colors) {
    const ctx = canvas.getContext('2d');
    const W = canvas.width, c = W / 2, R = W * 0.44, lim = M.MAX_ANGLE;
    ctx.clearRect(0, 0, W, W);
    ctx.strokeStyle = colors.line; ctx.lineWidth = 2;
    [45, 30, 15].forEach(a => { ctx.beginPath(); ctx.arc(c, c, R * a / lim, 0, Math.PI * 2); ctx.stroke(); });
    ctx.beginPath(); ctx.moveTo(c - R, c); ctx.lineTo(c + R, c);
    ctx.moveTo(c, c - R); ctx.lineTo(c, c + R); ctx.stroke();
    ctx.fillStyle = colors.text; ctx.font = `${Math.round(W / 30)}px sans-serif`; ctx.textAlign = 'left';
    [45, 30, 15].forEach(a => ctx.fillText(a + '°', c + 6, c - R * a / lim + W / 28));
    const pos = (r, p) => [c + (Math.max(-lim, Math.min(lim, r)) / lim) * R,
                           c + (Math.max(-lim, Math.min(lim, p)) / lim) * R];
    if (M.plat.r !== null) {
      const [x, y] = pos(M.plat.r, M.plat.p);
      ctx.strokeStyle = colors.plat; ctx.lineWidth = W / 90;
      ctx.beginPath(); ctx.arc(x, y, W / 20, 0, Math.PI * 2); ctx.stroke();
    }
    if (M.sensorsOn) {
      const [x, y] = pos(M.phone.r, M.phone.p);
      ctx.fillStyle = colors.phone;
      ctx.beginPath(); ctx.arc(x, y, W / 40, 0, Math.PI * 2); ctx.fill();
    }
  };

  window.Mesa = M;
})();
