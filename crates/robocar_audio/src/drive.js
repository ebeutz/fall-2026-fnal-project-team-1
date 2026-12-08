// The robocar's drive page (/drive): hold to drive.
//
// While a finger, the mouse button, a key or a plugged-in controller's LB is held, a
// command goes to the car 10 times a second (POST /drive/command); letting go sends
// {"release": true} once. The car stops by itself when the commands stop coming for
// [teleop] web_timeout (0.4 s): a hidden tab, a closed page, a lost network or a locked
// phone stop it even if the release never arrives. The page also lets go at once when it
// is hidden or loses the focus.
//
// The headlight's button, the L key and a plugged-in controller's Start step the
// headlight through Auto, On and Off (POST /api/headlight {"mode": "next"}); without
// JavaScript the button is a plain form that goes back to the car's page.
//
// The only script of the website; served from the car (CSP script-src 'self').
'use strict';

(function () {
  const PERIOD_MS = 100;
  const STATUS_MS = 400;
  const $ = (id) => document.getElementById(id);
  const pad = $('pad');
  const knob = $('knob');
  const turbo = $('turbo');

  // What is held.
  let pointer = null; // { id, x, y }: the joystick, -1..1, y up
  const keys = new Set();
  let held = false; // commands are being sent
  let refused = false; // the car said no (another browser drives): wait for a let go
  let inFlight = 0;

  function setText(id, text) {
    const el = $(id);
    if (el.textContent !== text) el.textContent = text;
  }

  function post(url, body, keepalive) {
    return fetch(url, {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify(body),
      credentials: 'same-origin',
      cache: 'no-store',
      keepalive: !!keepalive,
    });
  }

  // ---- inputs ----

  function deadzone(v) {
    return Math.abs(v) < 0.08 ? 0 : v;
  }

  function keyStick() {
    let x = 0;
    let y = 0;
    if (keys.has('up')) y += 1;
    if (keys.has('down')) y -= 1;
    if (keys.has('left')) x -= 1;
    if (keys.has('right')) x += 1;
    return { x, y, turbo: false };
  }

  // A controller plugged into this computer: LB (button 4) held to drive, as on the car;
  // left stick up/down throttle, right stick left/right steering, RB turbo, B the stop,
  // Start (button 9) the headlight.
  let padB = false;
  let padStart = false;
  function gamepadStick() {
    const pads = navigator.getGamepads ? navigator.getGamepads() : [];
    for (const g of pads) {
      if (!g || !g.connected || g.mapping !== 'standard') continue;
      const b = g.buttons[1] && g.buttons[1].pressed;
      if (b && !padB) emergencyStop();
      padB = b;
      const start = g.buttons[9] && g.buttons[9].pressed;
      if (start && !padStart) headlight();
      padStart = start;
      if (!(g.buttons[4] && g.buttons[4].pressed)) continue;
      return { x: deadzone(g.axes[2] || 0), y: -deadzone(g.axes[1] || 0), turbo: !!(g.buttons[5] && g.buttons[5].pressed) };
    }
    return null;
  }

  // The stick held now, or null when nothing is held.
  function current() {
    if (pointer) return { x: pointer.x, y: pointer.y, turbo: false };
    if (keys.size) return keyStick();
    return gamepadStick();
  }

  function drawKnob(c) {
    const x = c ? c.x : 0;
    const y = c ? c.y : 0;
    knob.style.transform = 'translate(' + (x * 115).toFixed(0) + '%,' + (-y * 115).toFixed(0) + '%)';
    pad.classList.toggle('held', !!c && !refused);
    pad.classList.toggle('refused', !!c && refused);
  }

  // ---- sending ----

  function send(c) {
    // A command that cannot get through in time is no use: do not queue them up.
    if (inFlight >= 2) return;
    inFlight++;
    post('/drive/command', { throttle: c.y, steer: c.x, turbo: !!(c.turbo || (turbo && turbo.checked)) })
      .then((r) => r.json().then((j) => ({ ok: r.ok, j })))
      .then(({ ok, j }) => {
        if (!ok) {
          refused = true;
          setText('net', 'Not driving: ' + (j.error || 'the car refused the command') + '. Let go, and try again later.');
        } else {
          setText('net', '');
        }
        show(j);
      })
      .catch(() => setText('net', 'No answer from the car: it stops by itself.'))
      .finally(() => inFlight--);
  }

  function letGo() {
    if (!held) return;
    held = false;
    post('/drive/command', { release: true }, true).catch(() => {});
  }

  function tick() {
    if (document.hidden) {
      releaseAll();
      return;
    }
    const c = current();
    drawKnob(c);
    if (c) {
      if (refused) return; // let go first
      held = true;
      send(c);
    } else {
      refused = false;
      letGo();
    }
  }

  function releaseAll() {
    pointer = null;
    keys.clear();
    drawKnob(null);
    letGo();
  }

  // ---- the joystick ----

  function fromEvent(e) {
    const r = pad.getBoundingClientRect();
    let x = (e.clientX - (r.left + r.width / 2)) / (r.width / 2 * 0.8);
    let y = -(e.clientY - (r.top + r.height / 2)) / (r.height / 2 * 0.8);
    const len = Math.hypot(x, y);
    if (len > 1) {
      x /= len;
      y /= len;
    }
    return { x: deadzone(x), y: deadzone(y) };
  }

  pad.addEventListener('pointerdown', (e) => {
    e.preventDefault();
    try { pad.setPointerCapture(e.pointerId); } catch (_) { /* not capturable */ }
    pointer = Object.assign({ id: e.pointerId }, fromEvent(e));
    tick();
  });
  pad.addEventListener('pointermove', (e) => {
    if (pointer && e.pointerId === pointer.id) Object.assign(pointer, fromEvent(e));
  });
  for (const type of ['pointerup', 'pointercancel', 'lostpointercapture']) {
    pad.addEventListener(type, (e) => {
      if (pointer && e.pointerId === pointer.id) {
        pointer = null;
        tick();
      }
    });
  }
  pad.addEventListener('contextmenu', (e) => e.preventDefault());

  // ---- the keyboard ----

  const KEYS = { ArrowUp: 'up', KeyW: 'up', ArrowDown: 'down', KeyS: 'down', ArrowLeft: 'left', KeyA: 'left', ArrowRight: 'right', KeyD: 'right' };
  document.addEventListener('keydown', (e) => {
    if (e.code === 'Escape') {
      emergencyStop();
      return;
    }
    if (e.code === 'Space') {
      e.preventDefault();
      releaseAll();
      return;
    }
    if (e.code === 'KeyL' && !e.repeat && !e.ctrlKey && !e.metaKey && !e.altKey) {
      e.preventDefault();
      headlight();
      return;
    }
    const k = KEYS[e.code];
    if (!k || e.ctrlKey || e.metaKey || e.altKey) return;
    e.preventDefault();
    if (!keys.has(k)) {
      keys.add(k);
      tick();
    }
  });
  document.addEventListener('keyup', (e) => {
    const k = KEYS[e.code];
    if (k && keys.delete(k)) tick();
  });

  // Hidden, closed or out of focus: let go now (the car's timeout is the backstop).
  window.addEventListener('blur', releaseAll);
  window.addEventListener('pagehide', releaseAll);
  document.addEventListener('visibilitychange', () => {
    if (document.hidden) releaseAll();
  });

  // ---- the emergency stop: always sent, whoever drives ----

  const estopForm = $('estop');
  function emergencyStop() {
    releaseAll();
    post('/api/drive', { action: 'estop' })
      .then((r) => {
        if (!r.ok) throw new Error('refused');
        setText('estop-state', 'EMERGENCY STOP ENGAGED: release it on the car\'s page');
        $('estop-state').className = 'estop-on';
      })
      .catch(() => estopForm.submit()); // the plain form, as without JavaScript
  }
  estopForm.addEventListener('submit', (e) => {
    e.preventDefault();
    emergencyStop();
  });

  // ---- the headlight: Auto, On, Off, one step a press; never moves the car ----

  const headlightForm = $('headlight');
  const headlightButton = $('headlight-button');
  let headlightBusy = false;
  function showHeadlight(h) {
    if (!h || typeof h.label !== 'string') return;
    setText('headlight-button', h.label);
    headlightButton.classList.toggle('lit', !!h.lit);
    headlightForm.hidden = false;
  }
  function headlight() {
    if (headlightBusy || headlightForm.hidden) return;
    headlightBusy = true;
    post('/api/headlight', { mode: 'next' })
      .then((r) => r.json().then((j) => ({ ok: r.ok, j })))
      .then(({ ok, j }) => {
        if (ok) showHeadlight(j.headlight);
        else setText('net', 'Headlight: ' + (j.error || 'the car refused'));
      })
      .catch(() => setText('net', 'Headlight: no answer from the car.'))
      .finally(() => { headlightBusy = false; });
  }
  headlightForm.addEventListener('submit', (e) => {
    e.preventDefault();
    headlight();
  });

  // ---- the car's state ----

  function show(s) {
    if (s && s.headlight) showHeadlight(s.headlight);
    if (!s || typeof s !== 'object') return;
    if (typeof s.line === 'string') setText('line', s.line);
    if (typeof s.who === 'string') setText('who', s.who);
    if (typeof s.slot === 'string') setText('slot', s.slot);
    if (typeof s.estop === 'boolean') {
      setText('estop-state', s.estop ? 'EMERGENCY STOP ENGAGED: release it on the car\'s page' : '');
      $('estop-state').className = s.estop ? 'estop-on' : '';
    }
    if (typeof s.turbo_allowed === 'boolean') {
      $('turbo-box').hidden = !s.turbo_allowed;
      if (!s.turbo_allowed && turbo) turbo.checked = false;
    }
  }

  function poll() {
    fetch('/drive/status', { credentials: 'same-origin', cache: 'no-store' })
      .then((r) => r.json())
      .then((j) => {
        if (!held) setText('net', '');
        show(j);
      })
      .catch(() => setText('net', 'No answer from the car.'))
      .finally(() => setTimeout(poll, STATUS_MS));
  }

  setInterval(tick, PERIOD_MS);
  poll();
})();
