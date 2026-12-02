// Quiet sound cues (v7), made in the browser: no sound files. Browsers only allow sound after a click, so the
// first click anywhere unlocks it. On by default; the Sound button in the top bar turns it off (remembered).
let ctx = null;
let on = true;
try { on = localStorage.getItem('twin-sound') !== 'off'; } catch { /* storage blocked: default on */ }

function audio() {
  if (!ctx) {
    const AC = window.AudioContext || window.webkitAudioContext;
    if (!AC) return null;
    ctx = new AC();
  }
  if (ctx.state === 'suspended') ctx.resume();
  return ctx;
}
window.addEventListener('pointerdown', () => { if (on) audio(); }, { once: true });

function tone(freq, start, dur, { type = 'sine', vol = 0.12, to = null } = {}) {
  const a = audio();
  if (!a) return;
  const t = a.currentTime + start;
  const o = a.createOscillator(), g = a.createGain();
  o.type = type;
  o.frequency.setValueAtTime(freq, t);
  if (to) o.frequency.exponentialRampToValueAtTime(to, t + dur);
  g.gain.setValueAtTime(0.0001, t);
  g.gain.exponentialRampToValueAtTime(vol, t + 0.012);
  g.gain.exponentialRampToValueAtTime(0.0001, t + dur);
  o.connect(g).connect(a.destination);
  o.start(t);
  o.stop(t + dur + 0.02);
}

const CUES = {
  grasp: () => { tone(660, 0, 0.09, { vol: 0.1 }); tone(990, 0.07, 0.14, { vol: 0.09 }); },
  release: () => { tone(560, 0, 0.18, { vol: 0.08, to: 330 }); },
  limit: () => { tone(196, 0, 0.12, { type: 'triangle', vol: 0.14 }); tone(165, 0.14, 0.16, { type: 'triangle', vol: 0.12 }); },
  home: () => { [523.25, 659.25, 783.99].forEach((f, i) => tone(f, i * 0.09, 0.32, { vol: 0.07 })); },
  aligned: () => { tone(880, 0, 0.08, { vol: 0.06 }); tone(1320, 0.06, 0.12, { vol: 0.05 }); },
  tick: () => { tone(1200, 0, 0.05, { vol: 0.07, type: 'square' }); },
  start: () => { tone(392, 0, 0.25, { vol: 0.06 }); tone(587.33, 0.1, 0.35, { vol: 0.06 }); },
  record: () => { tone(740, 0, 0.12, { vol: 0.08 }); },
};

export function play(name) { if (on && CUES[name]) CUES[name](); }
export function soundOn() { return on; }
export function setSound(v) {
  on = v;
  try { localStorage.setItem('twin-sound', v ? 'on' : 'off'); } catch { /* ignore */ }
  if (v) { audio(); play('tick'); }
}
