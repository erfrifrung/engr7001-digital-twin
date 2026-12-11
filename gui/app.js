// Merged xArm Digital Twin GUI (v8.2): built-in Origin-checked /ws/ros (or ?rosbridge=1),
// binary WP3C point-cloud WebSocket (:9091 or /ws/pointcloud), Keyboard (Move/Angle/Joint) & Etee modes,
// MJPEG cameras + 3D wireframes, alignment aid, gripper's-eye PiP, WebXR, health graphs, and dual recorders.
import { play, soundOn, setSound } from './sounds.js?v=16';
import { decodeWP3C } from './scene3d.js?v=16';

const $ = (id) => document.getElementById(id);
const HOST = location.hostname || 'localhost';
const RATE_MS = 50;
const STALE_MS = 600;
const SCENE_POLL_MS = 1000;
const SCENE_STALE_MS = 3 * SCENE_POLL_MS;

let view = null, motion = null, fx = null, cams = null;
let replaying = false;
let entered = false;
let runContext = {};
let rcStateLoading = false;

import('./etee3d.js?v=16').then(({ EteeMotion }) => {
  const MODES = {
    orientation: ['m6', 'Live: orientation + movement'],
    tilt: ['mt', 'Tilt + movement (no orientation from the sensor)'],
    none: ['', 'No motion data'],
  };
  motion = new EteeMotion($('etee-motion'), (m) => {
    const [cls, text] = MODES[m] || MODES.none;
    const el = $('motion-mode'); el.className = cls; el.innerHTML = `<i></i>${text}`;
    if (m !== 'none') log(`Etee motion: <b>${text}</b>`);
  });
  $('recentre').addEventListener('click', () => motion.recentre());
}).catch((e) => console.error('Etee motion view:', e));

import('./scene3d.js?v=16').then(async ({ TwinScene }) => {
  view = new TwinScene($('view'), (msg) => { $('view-msg').textContent = msg; });
  try {
    const { installExtras } = await import('./extras.js?v=16');
    fx = installExtras(view, { onAlign: showAlign, onVR: (on) => { $('vr').textContent = on ? 'Exit VR' : 'VR'; } });
    fx.showcase(!entered);
    initVR();
  } catch (e) { console.error('extras:', e); }
  async function loadRobot() {
    try {
      await view.loadRobot('/robot.urdf');
    } catch {
      $('view-msg').textContent = 'Waiting for the robot model…';
      setTimeout(loadRobot, 3000);
    }
  }
  await loadRobot();
}).catch((e) => {
  $('view-msg').textContent = '3D view failed to load.';
  console.error(e);
});

import('./cameras.js?v=16').then(({ CameraPanel }) => { cams = new CameraPanel($('cams'), { onLog: log }); })
  .catch((e) => console.error('cameras:', e));

// ------------------------------------------------------------------ Binary WP3C Point-Cloud WS
let pcCount = 0, pcLastHzT = performance.now(), pcHz = 0, lastPtsCount = 0;
let pcLastSeq = null, pcSeqGaps = 0, pcAgeMs = null, wp3EpochTag = null, tableEpoch = null;

function connectPointCloudWS() {
  const urls = [`ws://${HOST}:9091`, `ws://${location.host}/ws/pointcloud`];
  let idx = 0;
  function tryNext() {
    const ws = new WebSocket(urls[idx % urls.length]);
    ws.binaryType = 'arraybuffer';
    ws.onmessage = (ev) => {
      if (!(ev.data instanceof ArrayBuffer)) return;
      const pkt = decodeWP3C(ev.data);
      if (pkt && view) {
        if (pkt.seq != null) {
          if (pcLastSeq != null && pkt.seq > pcLastSeq + 1) pcSeqGaps += pkt.seq - pcLastSeq - 1;
          pcLastSeq = pkt.seq;
          if (pkt.stampMs) pcAgeMs = Date.now() - pkt.stampMs;
        }
        if (wp3EpochTag != null && pkt.calibEpoch != null && pkt.calibEpoch >= 0 && pkt.calibEpoch !== wp3EpochTag) return;
        view.updatePointCloud(pkt);
        last.pc = Date.now();
        lastPtsCount = pkt.n;
        pcCount++;
      }
    };
    ws.onclose = () => { idx++; setTimeout(tryNext, 1500); };
    ws.onerror = () => ws.close();
  }
  tryNext();
}
connectPointCloudWS();

// ------------------------------------------------------------------ ROS WebSocket (/ws/ros default, ?rosbridge=1 opt-in)
let ros = null, fallbackWs = null, topics = {};
const fallbackHandlers = new Map();

function rosConnected() {
  return !!((ros && ros.isConnected) || (fallbackWs && fallbackWs.readyState === 1));
}

function makeTopic(name, type) {
  if (ros && ros.isConnected) {
    return new ROSLIB.Topic({ ros, name, messageType: type, queue_length: 1 });
  }
  return {
    publish: (msg) => {
      if (fallbackWs && fallbackWs.readyState === 1) {
        fallbackWs.send(JSON.stringify({ op: 'publish', topic: name, msg }));
      }
    },
    subscribe: (cb) => { fallbackHandlers.set(name, cb); },
  };
}

const USE_ROSBRIDGE = new URLSearchParams(location.search).get('rosbridge') === '1' && typeof ROSLIB !== 'undefined';
function connectROS() {
  if (!USE_ROSBRIDGE) { connectBuiltInWS(); return; }
  let usedFallback = false;
  ros = new ROSLIB.Ros({ url: `ws://${HOST}:9090` });
  ros.on('connection', () => { setPill('pill-ros', 'ok'); log('Connected to rosbridge (:9090)'); subscribeAll(); });
  ros.on('error', () => { if (!usedFallback) { usedFallback = true; connectBuiltInWS(); } });
  ros.on('close', () => { setPill('pill-ros', 'bad'); if (!usedFallback) setTimeout(connectROS, 2500); });
}

function connectBuiltInWS() {
  fallbackWs = new WebSocket(`ws://${location.host}/ws/ros`);
  fallbackWs.onopen = () => { setPill('pill-ros', 'ok'); log('Connected to ROS (/ws/ros)'); subscribeAll(); };
  fallbackWs.onmessage = (ev) => {
    try {
      const d = JSON.parse(ev.data);
      const cb = fallbackHandlers.get(d.topic);
      if (cb) cb(d.msg);
    } catch { /* ignore */ }
  };
  fallbackWs.onclose = () => { setPill('pill-ros', 'bad'); setTimeout(connectBuiltInWS, 2500); };
}

const last = { state: 0, joy: 0, scene: 0, sceneWs: 0, frustumsWs: 0, pc: 0, health: 0, intent: 0 };
let twin = null, joy = null, lastRefusal = '', ghostReady = false, ghostPreviewId = null, wp6Recording = false;

function requestMotion(kind, extra = {}) {
  if (topics.motionReq) topics.motionReq.publish({ data: JSON.stringify({ kind, approval: 'YES', ...extra }) });
}

function subscribeAll() {
  topics.cmdVel = makeTopic('/twin/cmd_vel', 'geometry_msgs/msg/TwistStamped');
  topics.grip = makeTopic('/twin/gripper_cmd', 'std_msgs/msg/String');
  topics.home = makeTopic('/twin/home', 'std_msgs/msg/String');
  topics.calib = makeTopic('/twin/calib', 'std_msgs/msg/String');
  topics.jog = makeTopic('/twin/joint_jog', 'std_msgs/msg/Float32MultiArray');
  topics.calibCmd = makeTopic('/twin/calib_cmd', 'std_msgs/msg/String');
  topics.envCmd = makeTopic('/twin/envelope_cmd', 'std_msgs/msg/String');
  topics.ftTare = makeTopic('/twin/ft_tare', 'std_msgs/msg/String');
  topics.ghostCmd = makeTopic('/twin/ghost_cmd', 'std_msgs/msg/String');
  topics.motionReq = makeTopic('/twin/motion_request', 'std_msgs/msg/String');
  topics.recordCmd = makeTopic('/twin/record_cmd', 'std_msgs/msg/String');

  makeTopic('/twin/calib_prompt', 'std_msgs/msg/String').subscribe((m) => showCalib(JSON.parse(m.data)));
  makeTopic('/twin/calib_session', 'std_msgs/msg/String').subscribe((m) => renderSession(JSON.parse(m.data)));
  makeTopic('/twin/state', 'std_msgs/msg/String').subscribe((m) => {
    last.state = Date.now();
    if (replaying) return;
    twin = JSON.parse(m.data); showTwin();
  });
  makeTopic('/etee/joy', 'sensor_msgs/msg/Joy').subscribe((m) => { joy = m; last.joy = Date.now(); showEtee(); });
  makeTopic('/etee/accel', 'std_msgs/msg/Float32MultiArray').subscribe((m) => { if (motion) motion.setAccel(m.data); });
  makeTopic('/etee/orientation', 'std_msgs/msg/Float32MultiArray').subscribe((m) => { if (motion) motion.setOrientation(m.data); });
  makeTopic('/twin/object_events', 'std_msgs/msg/String').subscribe((m) => {
    const e = JSON.parse(m.data);
    const name = e.id ? niceName(e.id) : '';
    if (e.event === 'grasped') { toast(`Picked up ${name}`, 'good'); log(`<b>Grasped</b> ${name}`); play('grasp'); }
    if (e.event === 'released') { toast(`Released ${name}`, 'good'); log(`<b>Released</b> ${name}`); play('release'); }
  });
  makeTopic('/twin/events', 'std_msgs/msg/String').subscribe((m) => {
    const e = JSON.parse(m.data);
    if (e.event === 'ft_tare') {
      if (e.ok) {
        toast(`Zero F/T latched (offset ${e.offset_n} N)`, 'good');
        log(`<b>Zero F/T</b> latched (${e.offset_n} N)`);
      } else {
        toast(`Zero F/T refused: ${e.reason}`, 'warn');
        log(`<b>Zero F/T</b> refused: ${e.reason}`);
      }
    } else if (e.event === 'CALIB_CLEARANCE_RESTORED') {
      toast('Calibration touch-off clearance restored', 'good');
      log(`<b>Calibration</b> normal table clearance restored (${e.reason || 'done'})`);
    } else if (typeof e.event === 'string' && e.event.startsWith('RECALIB_')) {
      onRecalibEvent(e);
    }
  });
  makeTopic('/twin/motion_result', 'std_msgs/msg/String').subscribe((m) => {
    const r = JSON.parse(m.data);
    const txt = `${r.kind || 'motion'}: ${r.status}${r.reason ? ' (' + r.reason + ')' : ''}`;
    $('gate-stat').textContent = `gate: ${txt}`;
    log(`Gate <b>${txt}</b>`);
    const good = r.status === 'received' || r.status === 'accepted' || r.status === 'completed' || r.status === 'succeeded';
    toast(txt, good ? 'good' : 'warn');
    if (r.kind === 'go_home' && (r.status === 'completed' || r.status === 'succeeded')) play('home');
  });
  makeTopic('/twin/intent_preview', 'std_msgs/msg/String').subscribe((m) => {
    last.intent = Date.now();
    if (view && !replaying) view.setIntentPreview(JSON.parse(m.data));
  });
  makeTopic('/twin/record_status', 'std_msgs/msg/String').subscribe((m) => {
    const s = JSON.parse(m.data);
    wp6Recording = !!s.recording;
    $('btn-record').textContent = wp6Recording ? '■ Stop WP6' : '● WP6 Episode';
    $('btn-record').classList.toggle('accent', wp6Recording);
    if (wp6Recording) {
      const c = s.counts || {}, dr = s.dropped || {};
      const drops = Object.values(dr).reduce((a, b) => a + b, 0);
      $('rec-stat').textContent = `REC · js ${c.joint_states || 0} · img ${(c.image_wrist || 0) + (c.image_tripod || 0) + (c.image_third || 0)} · dropped ${drops}`;
    } else if (s.last_episode) {
      $('rec-stat').textContent = `saved · readback ${s.readback && s.readback.ok ? 'OK' : 'PROBLEMS'}`;
      log(`WP6 Episode saved: <b>${s.last_episode}</b>`);
    }
  });
  makeTopic('/twin/table_calibration', 'std_msgs/msg/String').subscribe((m) => {
    const t = JSON.parse(m.data);
    tableEpoch = t.calibration_epoch;
    renderTableStatus();
  });
  makeTopic('/twin/gui_scene', 'std_msgs/msg/String').subscribe((m) => {
    const s = JSON.parse(m.data);
    if (s.ok && !replaying) { last.scene = Date.now(); last.sceneWs = last.scene; if (view) view.setObjects(s.objects); }
  });
  makeTopic('/twin/gui_frustums', 'std_msgs/msg/String').subscribe((m) => {
    const f = JSON.parse(m.data);
    if (f.ok) { last.frustumsWs = Date.now(); if (view) view.setFrustums(f.frames); }
  });
  makeTopic('/joint_states', 'sensor_msgs/msg/JointState').subscribe((m) => {
    if (view && !replaying) view.setJoints(m.name, m.position);
  });
  let lastHandToast = 0;
  makeTopic('/wp3_live/gpu_detections', 'std_msgs/msg/String').subscribe((m) => {
    const d = JSON.parse(m.data);
    if (view) view.setDetections(d);
    const semTag = (d.learned && d.learned.available) ? ' +YOLOE' : '';
    if (d.backend) $('gpu-badge').textContent = `${d.backend}${semTag} · ${d.latency_ms} ms`;
    if (d.workspace_intrusion && d.workspace_intrusion.human_hand && (Date.now() - lastHandToast) > 4000) {
      lastHandToast = Date.now();
      toast('Human hand in workspace — speed capped to 35%', 'warn');
    }
  });
  makeTopic('/wp3_live/object_boundaries', 'std_msgs/msg/String').subscribe((m) => {
    if (view) view.setBoundaries(JSON.parse(m.data));
  });
  makeTopic('/wp3_live/health', 'std_msgs/msg/String').subscribe((m) => {
    const h = JSON.parse(m.data);
    last.health = Date.now();
    const gt = h.gpu_telemetry || {};
    wp3EpochTag = gt.calibration_epoch_tag ?? null;
    const gpu = gt.gpu || {};
    if (gt.stitcher_backend) {
      $('gpu-badge').textContent = `${gt.stitcher_backend}${gpu.fallback ? ' (fallback)' : ''} · ${gt.stitcher_ms || 0} ms`;
      $('gpu-badge').title = gpu.reason || '';
    }
  });
  makeTopic('/twin/calibration_status', 'std_msgs/msg/String').subscribe((m) => {
    const c = JSON.parse(m.data);
    const fit = c.fit_rms_mm != null ? ` · fit ${c.fit_rms_mm} mm` : '';
    const dr = c.drift_mm != null ? ` · drift ${c.drift_mm} mm` : '';
    $('calib-stat').textContent = `${c.samples} samples${fit}${dr} · ep ${c.active_epoch ?? '–'}`;
    if (c.drift_mm != null && c.drift_mm >= 3.0) setPill('pill-calib', 'warn');
  });
  makeTopic('/twin/ft_wrench', 'std_msgs/msg/String').subscribe((m) => {
    const ft = JSON.parse(m.data);
    if (view) view.setFTWrench(ft);
    $('m-ft').textContent = `${ft.force_norm_n} N (${ft.contact_state}${ft.tared === false ? ' · untared' : ''})`;
    $('pill-ft').querySelector('span').textContent = `F/T ${ft.force_norm_n} N`;
    setPill('pill-ft', ft.contact_state === 'overlimit' ? 'bad' : (ft.contact_state === 'contact' ? 'warn' : 'ok'));
  });
  makeTopic('/twin/ghost_trajectory', 'std_msgs/msg/String').subscribe((m) => {
    const g = JSON.parse(m.data);
    ghostReady = !!g.ok && !!g.preview_id;
    ghostPreviewId = g.preview_id || null;
    $('btn-ghost-exec').disabled = !ghostReady;
    if (ghostReady) setTimeout(() => { if (ghostPreviewId === g.preview_id) $('btn-ghost-exec').disabled = true; }, 5000);
    if (g.ok && view) { view.playGhostTrajectory(g); toast(`Ghost path ready (${g.points.length} pts)`, 'good'); }
    else toast('Ghost plan failed or blocked', 'warn');
  });
}
connectROS();

// ------------------------------------------------------------------ scene & frustum HTTP fallback
let scenePollPending = false;
async function pollScene() {
  if (scenePollPending) return;
  scenePollPending = true;
  const now = Date.now();
  try {
    if (now - last.sceneWs > 1500) {
      try {
        const response = await fetch('/scene.json', { cache: 'no-store', signal: AbortSignal.timeout(2000) });
        const s = response.ok ? await response.json() : null;
        if (s?.ok) {
          last.scene = Date.now();
          if (view && !replaying) view.setObjects(s.objects);
        }
      } catch { /* wait for the next poll */ }
    }
    if (now - last.frustumsWs > 1500) {
      try {
        const response = await fetch('/calib_frustums.json', { cache: 'no-store', signal: AbortSignal.timeout(2000) });
        const f = response.ok ? await response.json() : null;
        if (f?.ok && view) view.setFrustums(f.frames);
      } catch { /* wait for the next poll */ }
    }
  } finally {
    scenePollPending = false;
  }
}
pollScene();
setInterval(pollScene, SCENE_POLL_MS);

// ------------------------------------------------------------------ Layers drawer & pooled pills
document.querySelectorAll('[data-layer]').forEach((cb) => {
  cb.addEventListener('change', () => {
    const id = Number(cb.dataset.layer);
    if (view) view.setLayerEnabled(id, cb.checked);
    if (id === 7 && topics.envCmd) topics.envCmd.publish({ data: JSON.stringify({ enabled: cb.checked }) });
    if (id === 2 && !cb.checked) pillPool.forEach((el) => { el.style.display = 'none'; });
  });
});
document.querySelectorAll('#env-mode-seg button').forEach((b) => {
  b.addEventListener('click', () => {
    document.querySelectorAll('#env-mode-seg button').forEach(x => x.classList.remove('active'));
    b.classList.add('active');
    if (view) view.setEnvRenderParams(b.dataset.envmode, null, null);
  });
});
$('pt-size').addEventListener('input', (e) => { if (view) view.setEnvRenderParams(null, e.target.value, null); });
$('pt-alpha').addEventListener('input', (e) => { if (view) view.setEnvRenderParams(null, null, e.target.value); });
$('cam-preset').addEventListener('change', (e) => { if (view) view.setCameraPreset(e.target.value); });
$('btn-stereo').addEventListener('click', (e) => {
  const on = !e.target.classList.contains('accent');
  e.target.classList.toggle('accent', on);
  if (view) view.setStereoSplit(on);
});
$('btn-layers').addEventListener('click', () => {
  const p = $('panel-layers');
  p.classList.toggle('hidden');
  $('btn-layers').classList.toggle('on', !p.classList.contains('hidden'));
});
$('btn-calib-cap').addEventListener('click', () => topics.calibCmd && topics.calibCmd.publish({ data: JSON.stringify({ cmd: 'capture' }) }));
$('btn-calib-solve').addEventListener('click', () => topics.calibCmd && topics.calibCmd.publish({ data: JSON.stringify({ cmd: 'solve' }) }));
$('btn-ft-tare').addEventListener('click', () => {
  if (topics.ftTare) topics.ftTare.publish({ data: JSON.stringify({ action: 'tare' }) });
  else if (topics.envCmd) topics.envCmd.publish({ data: JSON.stringify({ tare_ft: true }) });
});
$('btn-calib-auto').addEventListener('click', () => {
  const ans = prompt('Active calibration requests the reviewed 8-pose set through MotionGate (--auto-calibrate).\nType YES to confirm:');
  if (ans === 'YES' && topics.calibCmd) {
    topics.calibCmd.publish({ data: JSON.stringify({ cmd: 'auto_calibrate', yes_token: 'YES' }) });
    toast('Active calibration requested', 'good');
  }
});
$('btn-record').addEventListener('click', () => {
  if (!topics.recordCmd) return;
  if (wp6Recording) { topics.recordCmd.publish({ data: JSON.stringify({ cmd: 'stop' }) }); return; }
  const task = prompt('Record WP6 multi-modal episode locally.\nTask description:');
  if (task !== null) topics.recordCmd.publish({ data: JSON.stringify({ cmd: 'start', task }) });
});
$('btn-ghost-home').addEventListener('click', () => topics.ghostCmd && topics.ghostCmd.publish({ data: JSON.stringify({ action: 'preview_home' }) }));
$('btn-ghost-slot').addEventListener('click', () => topics.ghostCmd && topics.ghostCmd.publish({ data: JSON.stringify({ action: 'preview_slot', slot_id: 0 }) }));
$('btn-ghost-exec').addEventListener('click', () => {
  if (prompt('Execute previewed trajectory through MotionGate?\nType YES:') === 'YES' && ghostPreviewId) {
    requestMotion('execute_preview', { preview_id: ghostPreviewId });
    $('btn-ghost-exec').disabled = true;
  }
});

const pillPool = [];
function _getPillEl(idx, container) {
  while (pillPool.length <= idx) {
    const el = document.createElement('div');
    el.className = 'det-pill';
    const b = document.createElement('b'), sm = document.createElement('small');
    el.append(b, sm);
    el._b = b; el._sm = sm; el._cls = ''; el._l = ''; el._s = '';
    container.appendChild(el);
    pillPool.push(el);
  }
  return pillPool[idx];
}

function renderOverlayAndMetrics() {
  requestAnimationFrame(renderOverlayAndMetrics);
  if (!view) return;
  const dets = view.getProjectedDetections();
  const box = $('labels-overlay');
  for (let i = 0; i < dets.length; i++) {
    const d = dets[i], el = _getPillEl(i, box);
    const cls = d.corroborated ? 'det-pill ok' : 'det-pill';
    if (el._cls !== cls) { el.className = cls; el._cls = cls; }
    if (el._l !== d.label) { el._b.textContent = d.label; el._l = d.label; }
    if (el._s !== d.sub) { el._sm.textContent = d.sub; el._s = d.sub; }
    el.style.display = '';
    el.style.transform = `translate3d(${d.x.toFixed(0)}px,${d.y.toFixed(0)}px,0) translate(-50%,-100%)`;
  }
  for (let i = dets.length; i < pillPool.length; i++) {
    if (pillPool[i].style.display !== 'none') pillPool[i].style.display = 'none';
  }
  const now = performance.now();
  if (now - pcLastHzT >= 1000) {
    pcHz = Math.round((pcCount * 1000) / (now - pcLastHzT));
    pcCount = 0; pcLastHzT = now;
    $('pill-fps').querySelector('span').textContent = `${view.fps} FPS · ${view.renderMs.toFixed(1)}ms`;
    setPill('pill-fps', view.fps >= 28 ? 'ok' : 'warn');
    const stalePc = last.pc && Date.now() - last.pc > 1500;
    $('pill-pc').querySelector('span').textContent = stalePc ? `PC STALE ${((Date.now() - last.pc) / 1000).toFixed(0)} s`
      : `PC ${(lastPtsCount / 1000).toFixed(1)}k @ ${pcHz}Hz`;
    setPill('pill-pc', stalePc ? 'bad' : (pcHz >= 10 ? 'ok' : (pcHz > 0 ? 'warn' : 'bad')));
  }
}
renderOverlayAndMetrics();

// ------------------------------------------------------------------ modes & keyboard
let mode = 'keyboard';
document.querySelectorAll('.mode').forEach((b) => b.addEventListener('click', () => setMode(b.dataset.mode)));
function setMode(m) {
  mode = m; held.clear(); showKeys();
  document.querySelectorAll('.mode').forEach((b) => b.classList.toggle('active', b.dataset.mode === m));
  $('panel-keyboard').classList.toggle('hidden', m !== 'keyboard');
  $('panel-etee').classList.toggle('hidden', m !== 'etee');
  $('stop').classList.toggle('hidden', m !== 'keyboard');
  log(`Mode: <b>${m === 'keyboard' ? 'Keyboard' : 'Etee controllers'}</b>`);
}

const KEYMAP = {
  w: 'w', arrowup: 'w', s: 's', arrowdown: 's', a: 'a', arrowleft: 'a', d: 'd', arrowright: 'd',
  r: 'r', pageup: 'r', f: 'f', pagedown: 'f', c: 'c', o: 'o',
  q: 'q', e: 'e', i: 'i', k: 'k', j: 'j', l: 'l', u: 'u', z: 'z', x: 'x',
};
const held = new Set();
let focused = document.hasFocus();
let precise = false;
window.addEventListener('keydown', (e) => { if (e.key === 'Shift') { precise = true; $('precise').classList.add('on'); } });
window.addEventListener('keyup', (e) => { if (e.key === 'Shift') { precise = false; $('precise').classList.remove('on'); } });

const KEYTAB = { q: 'angle', e: 'angle', i: 'angle', k: 'angle', j: 'angle', l: 'angle', u: 'angle', z: 'joint', x: 'joint' };
function showTab(t) {
  document.querySelectorAll('#ktabs button').forEach((b) => b.classList.toggle('on', b.dataset.tab === t));
  document.querySelectorAll('.ktab').forEach((d) => d.classList.toggle('hidden', d.dataset.tab !== t));
}
document.querySelectorAll('#ktabs button').forEach((b) => b.addEventListener('click', () => showTab(b.dataset.tab)));
function press(k) {
  if (mode !== 'keyboard') return;
  if ((k === 'c' || k === 'o') && !held.has(k) && topics.grip) {
    topics.grip.publish({ data: k === 'c' ? 'close' : 'open' });
    log(`<b>${k === 'c' ? 'Close' : 'Open'}</b> gripper`);
  }
  held.add(k); showKeys(); showTab(KEYTAB[k] || 'move');
}
function release(k) { held.delete(k); showKeys(); }
function showKeys() { document.querySelectorAll('.key').forEach((el) => el.classList.toggle('on', held.has(el.dataset.key))); }

let speedTouched = false;
function setSpeed(v) {
  const sl = $('speed');
  sl.value = Math.max(1, Math.min(Number(sl.max), Math.round(v)));
  speedTouched = true;
  $('speed-out').textContent = sl.value;
}
window.addEventListener('keydown', (e) => {
  if (e.target && (e.target.tagName === 'INPUT' || e.target.tagName === 'SELECT' || e.target.tagName === 'TEXTAREA' || e.target.isContentEditable)) return;
  if (mode === 'keyboard' && /^[1-5]$/.test(e.key)) {
    setSpeed(Number($('speed').max) * [0.1, 0.25, 0.5, 0.75, 1][Number(e.key) - 1]);
    toast(`Speed ${$('speed').value} mm/s`); return;
  }
  const low = e.key.toLowerCase();
  const VIEWKEYS = { v: 'default', t: 'top', b: 'side', m: 'front', g: 'gripper' };
  if (VIEWKEYS[low] && fx && !e.repeat) { flyTo(VIEWKEYS[low]); return; }
  if (low === 'v' && view) { view.resetView(); $('cam-preset').value = 'free'; return; }
  if (low === 'y' && fx && !e.repeat) { togglePip(); return; }
  if (e.key === ' ' && replaying) { rpToggle(); e.preventDefault(); return; }
  if (e.key === ' ') { stopAll(); e.preventDefault(); return; }
  if (low === 'h' && !e.repeat) { goHome(); return; }
  if (low === 'p' && !e.repeat && calib) { captureCalib(); return; }
  if (mode === 'keyboard' && low === 'n' && !e.repeat) { selectJoint(joint % 6 + 1); return; }
  if (low === 'l' && e.shiftKey && entered) { $('btn-layers').click(); return; }
  const k = KEYMAP[low];
  if (!k) return;
  e.preventDefault();
  if (!e.repeat) press(k);
});
window.addEventListener('keyup', (e) => { const k = KEYMAP[e.key.toLowerCase()]; if (k) release(k); });
window.addEventListener('blur', () => { focused = false; precise = false; $('precise').classList.remove('on'); held.clear(); showKeys(); });
window.addEventListener('focus', () => { focused = true; });
document.querySelectorAll('.key').forEach((el) => {
  el.addEventListener('pointerdown', (e) => { el.setPointerCapture(e.pointerId); press(el.dataset.key); });
  el.addEventListener('pointerup', () => release(el.dataset.key));
  el.addEventListener('pointercancel', () => release(el.dataset.key));
});
$('speed').addEventListener('input', () => { speedTouched = true; $('speed-out').textContent = $('speed').value; });

// Calibration card
let calib = null;
function showCalib(c) {
  calib = c && c.title ? c : null;
  $('calib').classList.toggle('hidden', !calib);
  if (!calib) return;
  if (!entered) enter('keyboard');
  $('calib-title').textContent = c.title;
  $('calib-text').textContent = c.text || '';
  $('calib-btn').textContent = (c.button || 'Continue') + (c.capture ? '  (P)' : '');
  const ans = $('calib-answer');
  ans.value = '';
  ans.placeholder = c.ask_text || '';
  ans.classList.toggle('hidden', !c.ask_text);
  $('calib-cancel').classList.toggle('hidden', !recalibRunning);
  showCalibTip();
  log(`<b>Calibration</b> ${c.title}`);
}
function showCalibTip() {
  if (!calib || !calib.capture || !twin || !twin.fingertips_m) { $('calib-tip').textContent = ''; return; }
  const [x, y, z] = twin.fingertips_m;
  $('calib-tip').textContent = `Fingertip now: x ${mm(x)}  y ${mm(y)}  z ${mm(z)} mm`;
}
// RC 4 Dec: server-side calibration session (/twin/calib_session, latched) is the only source of truth for wizard
// progress, mode and fit state; this page only renders it, so a refresh rebuilds everything from the server.
let calibSession = null;
function sendSession(action, extra) {
  if (!topics.calibCmd) { toast('Not connected to the twin yet', 'warn'); return; }
  const s = calibSession || {};
  topics.calibCmd.publish({ data: JSON.stringify(Object.assign({ cmd: 'calib_session', action, run_id: s.run_id || null, step: s.step || null }, extra || {})) });
}
const ACK_TEXT = { applied: 'applied by receiver', saved_on_disk: 'saved on disk — NOT yet acknowledged', unavailable: 'receiver acknowledgement unavailable' };
function fitLine(kind, f) {
  if (!f || (!f.name && !f.file && f.epoch === undefined)) return `${kind}: none known`;
  const when = f.saved_wall ? new Date(f.saved_wall * 1000).toLocaleString() : (f.epoch !== undefined && f.epoch !== null ? `epoch ${f.epoch}` : '');
  return `${kind}: ${f.name || f.file || ''} ${when ? '(' + when + ')' : ''} → ${ACK_TEXT[f.ack] || 'receiver acknowledgement unavailable'}` +
    (f.consumer_epoch ? ` [receiver epoch ${f.consumer_epoch}]` : '');
}
function renderTableStatus() {
  const label = $('pill-calib').querySelector('span');
  if (runContext.simulation_only) {
    label.textContent = 'Table SIM';
    setPill('pill-calib', 'ok');
  } else if (tableEpoch != null) {
    label.textContent = tableEpoch > 0 ? `Table ep ${tableEpoch}` : 'Table MANUAL';
    setPill('pill-calib', tableEpoch > 0 ? 'ok' : 'warn');
  }
}

function renderSession(s) {
  calibSession = s;
  const el = $('rc-session');
  if (!el || runContext.simulation_only === undefined) return;
  if (!s) { el.innerHTML = '<b>Calibration session unavailable</b> (calib_launcher not running)'; return; }
  const na = s.next_action;
  const fits = s.fits || {};
  const simulation = runContext.simulation_only;
  const idle = s.state === 'idle';
  const manual = !simulation && fits.table && fits.table.manual;
  const title = simulation ? 'Simulation calibration' : 'Calibration';
  const actionLabel = simulation && na?.cmd === 'start' ? 'Rehearse calibration' : na?.label;
  const fitDetails = simulation
    ? `<div class="rc-row">Table: simulated fixture</div><div class="rc-row">Cameras: ${runContext.fake_cameras ? 'simulated feeds' : 'disabled'}</div>`
    : `<div class="rc-row">${fitLine('Camera fit', fits.camera)}</div><div class="rc-row">${fitLine('Table fit', fits.table)}</div>`;
  el.className = 'rc-session st-' + s.state;
  el.innerHTML =
    `<div class="rc-row"><b>${title}: ${s.state.replace('_', ' ').toUpperCase()}</b>` +
    (s.run_id ? ` · run ${s.run_id} · step ${s.step} of ${s.n_steps} (${s.step_name})` : '') + '</div>' +
    (simulation && idle ? '' : `<div class="rc-row">Waiting for: <b>${s.waiting_for || '-'}</b></div>`) +
    (s.notice ? `<div class="rc-row rc-notice">${s.notice}</div>` : '') +
    fitDetails +
    (manual ? '<div class="rc-row rc-manual">MANUAL TABLE active (≈1.3 cm / 2.4° off the measured table): do not trust positions for grasp or scoring</div>' : '') +
    `<div class="rc-row rc-actions">` +
    (na ? `<button id="rc-next">${actionLabel}</button>` : '<span class="rc-wait">no operator action: equipment/processing</span>') +
    (s.run_id && ['waiting_operator', 'waiting_equipment', 'processing', 'failed'].includes(s.state) ? ' <button id="rc-cancel" class="ghost">Cancel</button>' : '') +
    `<span class="rc-ts"> updated ${s.updated ? new Date(s.updated * 1000).toLocaleTimeString() : '-'}</span></div>`;
  const nb = $('rc-next');
  if (nb) nb.onclick = () => {
    if (na.cmd === 'start') {
      const t = prompt(simulation
        ? 'Rehearse with the simulated arm. Type YES for cameras and table, or TABLE for table only.'
        : 'Type YES for cameras + table, or TABLE for the table only (the ARM MOVES TO HOME in step 1):');
      if (t === null) return;
      sendSession('start', { yes_token: t.trim().toUpperCase() });
    } else sendSession(na.cmd);
  };
  const cb = $('rc-cancel');
  if (cb) cb.onclick = () => { if (confirm('Cancel calibration? Previous fits stay active.')) sendSession('cancel'); };
}
async function loadRcState() {
  if (rcStateLoading) return;
  rcStateLoading = true;
  try {
    const response = await fetch('/rc_state.json', { cache: 'no-store', signal: AbortSignal.timeout(5000) });
    if (!response.ok) throw new Error(`Run status returned ${response.status}`);
    const r = await response.json();
    const contextChanged = r.simulation_only !== runContext.simulation_only || r.fake_cameras !== runContext.fake_cameras;
    runContext = r;
    if (contextChanged) {
      renderTableStatus();
      setRecalibRunning(recalibRunning);
      $('splash-context').textContent = r.simulation_only
        ? 'Simulated xArm and table. No physical hardware is used in this mode.'
        : 'Robot controls, camera views and calibration.';
    }
    const b = $('mode-banner');
    if (b) { b.textContent = `MODE: ${r.mode}`; b.className = 'mode-banner mode-' + String(r.mode).toLowerCase(); }
    if (!calibSession || (r.calib_session && r.calib_session.updated >= (calibSession.updated || 0))) renderSession(r.calib_session);
    else if (contextChanged) renderSession(calibSession);
  } catch {
    const b = $('mode-banner');
    b.textContent = 'MODE: backend unreachable';
    b.className = 'mode-banner mode-unknown';
  } finally {
    rcStateLoading = false;
  }
}
loadRcState();
setInterval(loadRcState, 2000);
// Export run summary: the server composes it from telemetry it already has; download both formats
$('btn-run-summary').addEventListener('click', async () => {
  try {
    const j = await (await fetch('/run_summary.json', { cache: 'no-store' })).json();
    const md = await (await fetch('/run_summary.md', { cache: 'no-store' })).text();
    const stamp = new Date().toISOString().replace(/[:.]/g, '-');
    for (const [name, body, type] of [[`run_summary_${stamp}.json`, JSON.stringify(j, null, 1), 'application/json'],
                                      [`run_summary_${stamp}.md`, md, 'text/markdown']]) {
      const a = document.createElement('a');
      a.href = URL.createObjectURL(new Blob([body], { type }));
      a.download = name; a.click();
    }
    toast('Run summary exported (JSON + Markdown)', 'good');
  } catch (e) { toast('Run summary export failed: ' + e, 'bad'); }
});

function captureCalib() {
  if (!topics.calib || !calib) return;
  // Session-tracked prompts (no typed answer, no fingertip capture): send an idempotent request carrying run + step
  if (calibSession && calibSession.run_id && !calib.ask_text && !calib.capture && calibSession.next_action &&
      ['continue', 'retry'].includes(calibSession.next_action.cmd)) {
    sendSession(calibSession.next_action.cmd);
    play('tick');
    return;
  }
  const typed = calib.ask_text ? $('calib-answer').value.trim().toLowerCase() : '';
  topics.calib.publish({ data: typed ? `answer:${typed}` : 'capture' });
  play('tick');
  toast(typed ? `Sent: ${typed}` : (calib.capture ? 'Point captured' : 'OK'), 'good');
}
$('calib-btn').addEventListener('click', captureCalib);
$('calib-answer').addEventListener('keydown', (e) => { if (e.key === 'Enter') { e.preventDefault(); captureCalib(); } });

// Recalibrate button (ros/calib_launcher.py runs calib_wizard.py while the twin keeps running)
let recalibRunning = false;
function setRecalibRunning(on) {
  recalibRunning = on;
  const b = $('btn-recalib');
  b.textContent = on ? 'Recalibrating…' : (runContext.simulation_only ? 'Rehearse calibration' : 'Recalibrate');
  b.classList.toggle('busy', on);
  b.title = on ? 'Guided recalibration running: click to cancel it'
    : (runContext.simulation_only ? 'Rehearse the calibration workflow with the simulated arm'
      : 'Guided recalibration: cameras + table (or table only), without restarting the twin');
  $('calib-cancel').classList.toggle('hidden', !on);
}
function cancelRecalib() {
  if (!topics.calibCmd) return;
  if (!confirm('Cancel the guided recalibration? Nothing from this run is saved; the current calibration stays active.')) return;
  topics.calibCmd.publish({ data: JSON.stringify({ cmd: 'recalibrate_cancel' }) });
}
$('btn-recalib').addEventListener('click', () => {
  if (!topics.calibCmd) { toast('Not connected to the twin yet', 'warn'); return; }
  if (recalibRunning) { cancelRecalib(); return; }
  const ans = runContext.simulation_only
    ? prompt('Rehearse with the simulated arm. Type YES for cameras and table, or TABLE for table only.')
    : prompt(
    'Guided recalibration (the twin keeps running):\n\n'
    + '  1. Cameras: lay the 8x6 checkerboard flat on the table. The ARM MOVES TO HOME, then all three cameras measure the board.\n'
    + '  2. Table: you jog the fingertip onto 4 board corners (touch-off limited to 5 mm/s, 2.5 N stop) and press Capture.\n\n'
    + 'Supervisor present, E-stop in reach, workspace clear.\n'
    + 'Type YES for cameras + table, or TABLE for the table only:');
  if (ans === null) return;
  const token = ans.trim().toUpperCase();
  if (token !== 'YES' && token !== 'TABLE') { toast('Recalibration not started (type YES or TABLE)', 'warn'); return; }
  topics.calibCmd.publish({ data: JSON.stringify({ cmd: 'recalibrate', yes_token: token }) });
  toast('Recalibration requested…');
});
$('calib-cancel').addEventListener('click', cancelRecalib);
function onRecalibEvent(e) {
  const short = (p) => (p ? String(p).split('/').pop() : '');
  switch (e.event) {
    case 'RECALIB_STARTED':
      setRecalibRunning(true);
      toast(e.mode === 'table' ? 'Table recalibration started' : 'Recalibration started: cameras, then table', 'good');
      log(`<b>Recalibration</b> started (${e.mode}; reference ${short(e.reference)})`);
      break;
    case 'RECALIB_DONE':
      setRecalibRunning(false);
      toast('Recalibration done: new calibration active', 'good');
      log(`<b>Recalibration</b> done in ${e.seconds} s (cameras: ${short(e.camera_cal)})`);
      break;
    case 'RECALIB_CANCELLING':
      toast('Cancelling recalibration…');
      break;
    case 'RECALIB_CANCELLED':
      setRecalibRunning(false);
      toast('Recalibration cancelled: previous calibration kept', 'warn');
      log('<b>Recalibration</b> cancelled');
      break;
    case 'RECALIB_FAILED':
      setRecalibRunning(false);
      toast(`Recalibration failed (exit ${e.exit_code}); see ${short(e.log)}`, 'bad');
      log(`<b>Recalibration</b> failed: ${e.log}`);
      break;
    case 'RECALIB_REFUSED':
      toast(`Recalibration refused: ${e.reason}`, 'warn');
      log(`<b>Recalibration</b> refused: ${e.reason}`);
      break;
    default:
      break;
  }
}

function goHome() {
  if (!topics.motionReq) { toast('Not connected to the twin yet', 'warn'); return; }
  held.clear(); showKeys();
  requestMotion('go_home');
  log('<b>Home</b> requested via MotionGate');
}
$('home').addEventListener('click', goHome);

function stopAll() {
  held.clear(); showKeys();
  if (topics.cmdVel) sendVel(0, 0, 0);
  if (topics.home) topics.home.publish({ data: 'stop' });
  toast('Stopped', 'warn'); log('<b>STOP</b> pressed');
}
$('stop').addEventListener('click', stopAll);

function sendVel(x, y, z, ax = 0, ay = 0, az = 0, frame = 'world') {
  topics.cmdVel.publish({ header: { frame_id: frame }, twist: { linear: { x, y, z }, angular: { x: ax, y: ay, z: az } } });
}

let joint = 1;
function selectJoint(n) {
  joint = n;
  document.querySelectorAll('#jointsel button').forEach((b) => b.classList.toggle('on', Number(b.dataset.joint) === n));
  toast(`Joint ${n} selected`);
}
document.querySelectorAll('#jointsel button').forEach((b) => b.addEventListener('click', () => selectJoint(Number(b.dataset.joint))));

setInterval(() => {
  if (!entered || mode !== 'keyboard' || !focused || !topics.cmdVel || !rosConnected()) return;
  if (replaying) { sendVel(0, 0, 0); return; }
  const v = Number($('speed').value) / 1000 * (precise ? 0.2 : 1);
  const frac = Number($('speed').value) / Math.max(1, Number($('speed').max)) * (precise ? 0.2 : 1);
  const w = frac * ((twin && twin.ang_cap_rad_s) || 0.3);
  const h = (k) => (held.has(k) ? 1 : 0);
  const lin = [(h('w') - h('s')) * v, (h('a') - h('d')) * v, (h('r') - h('f')) * v];
  let ang = [0, 0, 0];
  if (h('q') || h('e')) ang = [0, 0, (h('q') - h('e')) * w];
  else if (h('i') || h('k')) ang = [0, (h('k') - h('i')) * w, 0];
  else if (h('j') || h('l')) ang = [(h('j') - h('l')) * w, 0, 0];
  sendVel(...lin, ...ang, h('u') ? 'level' : 'world');
  if (topics.jog) topics.jog.publish({ data: [joint, (h('x') - h('z')) * w] });
}, RATE_MS);

function showEtee() {
  const a = joy.axes, b = joy.buttons;
  const side = (id, x, y, touch, grip) => {
    const el = $(id);
    el.classList.toggle('touch', !!touch); el.classList.toggle('grip', !!grip); el.classList.remove('off');
    const t = el.querySelector('.thumb');
    t.setAttribute('cx', 60 + 30 * x); t.setAttribute('cy', 60 - 30 * y);
  };
  side('etee-left', a[0] || 0, a[1] || 0, b[0], b[3]);
  side('etee-right', a[2] || 0, a[3] || 0, b[1], b[2]);
  if (motion) ['left', 'right'].forEach((h) => $(`etee-${h}`).classList.toggle('moving', motion.moving(h)));
}

const SOURCE = { home: 'Going home', 'gate:go_home': 'Going home (gated)', operator: 'Operator (Etee / keys)', '/twin/cmd_vel': 'GUI / velocity interface', none: 'Idle' };
function niceName(id) {
  const s = String(id);
  if (s.startsWith('obj_')) return `object ${s.slice(4)}`;
  return s.replace(/^(wp3_)+/, '').replace(/^blocks?_/, 'block ').replace(/_/g, ' ');
}
function mm(v) { return (v * 1000).toFixed(1); }
let lastSlotAligned = '';

function showTwin() {
  const t = twin;
  if (t.speed_cap_m_s) {
    const cap = Math.round(t.speed_cap_m_s * 1000), sl = $('speed');
    if (Number(sl.max) !== cap) {
      sl.max = cap;
      if (!speedTouched) sl.value = Math.min(cap, 25);
      if (Number(sl.value) > cap) sl.value = cap;
      $('speed-out').textContent = sl.value; $('speed-cap').textContent = cap;
    }
  }
  if (view && !replaying) {
    view.setFingertip(t.fingertips_m, t.envelope);
    if (t.slots) view.setTargetSlots(t.slots);
    if (t.ft) view.setFTWrench(t.ft);
  }
  if (fx) { fx.setLimits(t.limits); vrHud(t); }
  if (t.fingertips_m) {
    const [x, y, z] = t.fingertips_m;
    $('m-x').textContent = mm(x); $('m-y').textContent = mm(y); $('m-z').textContent = mm(z);
    const h = (z + 0.008) * 1000;
    $('m-h').textContent = `${h.toFixed(1)} mm`;
    const bar = $('m-hbar');
    bar.style.width = `${Math.max(2, Math.min(100, h / 4))}%`;
    bar.style.background = h < 10 ? 'var(--warn)' : 'var(--accent)';
  }
  if (t.envelope && t.envelope.min_clearance_mm != null) {
    const ec = t.envelope.min_clearance_mm;
    $('m-env').textContent = `${ec.toFixed(1)} mm (${Math.round((t.envelope.speed_scale || 1) * 100)}%)`;
    const eb = $('m-envbar');
    eb.style.width = `${Math.max(3, Math.min(100, ec * 2))}%`;
    eb.style.background = ec < 10 ? 'var(--bad)' : (ec < 45 ? 'var(--warn)' : 'var(--good)');
  }
  if (t.slots && t.slots.length) {
    const al = t.slots.find(s => s.aligned);
    if (al) {
      $('m-slot').textContent = `${al.name} ALIGNED`;
      if (lastSlotAligned !== al.name) { toast(`Aligned: ${al.name} (±3mm, ±2°)`, 'good'); lastSlotAligned = al.name; }
    } else {
      const nearest = t.slots.reduce((a, b) => (a.dist_mm != null && a.dist_mm < (b.dist_mm ?? 1e9)) ? a : b);
      $('m-slot').textContent = nearest.dist_mm != null ? `${nearest.name}: ${nearest.dist_mm} mm` : '–';
      lastSlotAligned = '';
    }
  }
  $('m-speed').textContent = t.moving ? `${(t.speed_m_s * 1000).toFixed(1)} mm/s` : '0';
  $('home').classList.toggle('busy', !!t.homing);
  $('tilt-deg').textContent = t.tilt_deg == null ? '–' : t.tilt_deg.toFixed(0);
  showCalibTip();
  $('m-source').textContent = SOURCE[t.source] || t.source;
  $('m-held').textContent = t.held_object ? niceName(t.held_object) : 'nothing';
  $('m-refusal').textContent = t.last_refusal || '–';
  if (t.last_refusal && t.last_refusal !== lastRefusal) { toast(`Stopped: ${t.last_refusal}`, 'warn'); log(`<b>Limit</b> ${t.last_refusal}`); play('limit'); }
  lastRefusal = t.last_refusal;
  const banner = $('banner');
  if (!t.armed) { banner.textContent = 'Waiting: release all inputs to arm'; banner.className = 'state-banner limit'; }
  else if (t.homing) { banner.textContent = 'Going home… (any input cancels)'; banner.className = 'state-banner moving'; }
  else if (t.moving && t.special) { banner.textContent = t.special[0].toUpperCase() + t.special.slice(1); banner.className = 'state-banner moving'; }
  else if (t.moving) { banner.textContent = `Moving ${describe(t.direction)}`; banner.className = 'state-banner moving'; }
  else { banner.textContent = t.held_object ? 'Holding object, ready' : 'Ready'; banner.className = 'state-banner idle'; }
}

function describe(d) {
  if (!d) return '';
  const names = [['forward', 'back'], ['left', 'right'], ['up', 'down']];
  return d.map((v, i) => Math.abs(v) > 0.3 ? names[i][v > 0 ? 0 : 1] : null).filter(Boolean).join(' + ');
}

setInterval(() => {
  const now = Date.now();
  setPill('pill-twin', now - last.state < STALE_MS ? 'ok' : 'bad');
  setPill('pill-scene', now - last.scene < SCENE_STALE_MS ? 'ok' : 'bad');
  const joyOk = now - last.joy < STALE_MS;
  const input = $('pill-input');
  if (mode === 'keyboard') { input.querySelector('span').textContent = 'Keyboard'; setPill('pill-input', focused ? 'ok' : 'warn'); }
  else { input.querySelector('span').textContent = 'Etee'; setPill('pill-input', joyOk ? 'ok' : 'bad'); }
  $('etee-hint').textContent = joyOk ? 'Controllers connected. Touch a pad to move.' : 'No controller data.';
  if (!joyOk) document.querySelectorAll('.etee').forEach((el) => el.classList.add('off'));
  if (mode === 'etee' && twin) $('etee-cmd').textContent = twin.moving ? describe(twin.direction) : 'nothing';
  if (now - last.state > STALE_MS) { const b = $('banner'); b.textContent = 'Twin not running (start etee_hold.py)'; b.className = 'state-banner down'; }
}, 1000);

function setPill(id, cls) { const p = $(id); p.classList.remove('ok', 'warn', 'bad'); p.classList.add(cls); }
function toast(text, cls = '') {
  const el = document.createElement('div');
  el.className = `toast ${cls}`; el.textContent = text;
  $('toasts').appendChild(el);
  setTimeout(() => el.remove(), 4000);
}
function log(html) {
  const li = document.createElement('li');
  li.innerHTML = `<span>${html}</span><time>${new Date().toLocaleTimeString()}</time>`;
  $('log').prepend(li);
  while ($('log').children.length > 40) $('log').lastChild.remove();
}
setMode('keyboard');

// Splash screen
const splash = $('splash');
const bootItems = [...document.querySelectorAll('#boot li')];
bootItems.forEach((li, i) => setTimeout(() => li.classList.add('shown'), 350 + i * 220));
const CHECKS = {
  ros: () => rosConnected(),
  twin: () => Date.now() - last.state < STALE_MS,
  scene: () => Date.now() - last.scene < SCENE_STALE_MS,
  model: () => !!(view && view.robot && view.meshesLoaded),
};
setInterval(() => {
  let ok = 0;
  bootItems.forEach((li) => {
    const good = CHECKS[li.dataset.check]();
    li.classList.toggle('ok', good);
    li.querySelector('em').textContent = good ? 'online' : 'waiting';
    ok += good ? 1 : 0;
  });
  $('splash-modes').classList.add('ready');
  $('splash-foot').textContent = ok === bootItems.length
    ? 'All systems online. Choose a mode, or press Enter for Keyboard.'
    : `${ok} of ${bootItems.length} systems online. You can start anyway.`;
}, 300);

function enter(m) {
  setMode(m); entered = true;
  splash.classList.add('gone');
  document.body.classList.remove('splash-on');
  if (view) { view.resize(); setTimeout(() => view.resize(), 60); }
  if (fx) fx.showcase(false);
  play('start');
  held.clear(); showKeys();
  log(`Session started in <b>${m === 'keyboard' ? 'Keyboard' : 'Etee'}</b> mode`);
}
document.querySelectorAll('.mode-card').forEach((b) => b.addEventListener('click', () => enter(b.dataset.start)));
window.addEventListener('keydown', (e) => { if (!entered && e.key === 'Enter') enter('keyboard'); }, true);
$('brand').addEventListener('click', () => {
  entered = false; held.clear(); showKeys();
  splash.classList.remove('gone');
  document.body.classList.add('splash-on');
  if (view) { view.resize(); setTimeout(() => view.resize(), 60); }
  if (fx) fx.showcase(true);
});

// Views, PiP, limits box
function flyTo(name) {
  if (!fx) return;
  fx.flyTo(name);
  document.querySelectorAll('#viewbar [data-view]').forEach((b) => b.classList.toggle('on', b.dataset.view === name));
}
document.querySelectorAll('#viewbar [data-view]').forEach((b) => b.addEventListener('click', () => flyTo(b.dataset.view)));
let pipOn = false;
function togglePip() { pipOn = !pipOn; if (fx) fx.setPip(pipOn); $('pip-toggle').classList.toggle('on', pipOn); }
$('pip-toggle').addEventListener('click', togglePip);
let boxOn = true;
$('box-toggle').addEventListener('click', () => { boxOn = !boxOn; if (fx) fx.showBox(boxOn); $('box-toggle').classList.toggle('on', boxOn); });

// Jenga alignment readout
let wasAligned = false;
function showAlign(a) {
  const el = $('align-hud');
  el.classList.toggle('hidden', !a);
  if (!a) { wasAligned = false; return; }
  if (!a.fits) {
    el.className = 'align-hud no';
    el.innerHTML = `${niceName(a.id)} is ${Math.round(a.width * 1000)} mm wide: too wide for the gripper`;
  } else if (a.ok) {
    el.className = 'align-hud ok';
    el.innerHTML = `✓ Lined up with ${niceName(a.id)} <small>lower (F) and close (C)</small>`;
    if (!wasAligned) play('aligned');
  } else {
    const hints = [];
    if (Math.abs(a.angle) >= 6) hints.push(`twist ${Math.abs(Math.round(a.angle))}° ${a.angle > 0 ? '(Q)' : '(E)'}`);
    if (Math.abs(a.across) >= 0.006) hints.push(`off centre ${Math.round(Math.abs(a.across) * 1000)} mm`);
    if (Math.abs(a.along) >= 0.015) hints.push(`${Math.round(Math.abs(a.along) * 1000)} mm from the middle`);
    el.className = 'align-hud no';
    el.innerHTML = `${niceName(a.id)}: <small>${hints.join(' · ') || 'almost there'}</small>`;
  }
  wasAligned = a.ok;
}

// VR
async function initVR() {
  const ok = fx && await fx.vrSupported();
  const b = $('vr');
  b.disabled = !ok;
  b.title = ok ? 'View the twin in your VR headset' : 'No VR headset found (needs SteamVR + WebXR).';
}
$('vr').addEventListener('click', async () => {
  try { await fx.enterVR(); } catch (e) { toast(`VR could not start: ${e.message}`, 'warn'); }
});
let hudAt = 0;
function vrHud(t) {
  if (!fx || Date.now() - hudAt < 250) return;
  hudAt = Date.now();
  const lines = [];
  lines.push({ t: t.moving ? (t.special || `Moving ${describe(t.direction)}`) : (t.armed ? 'Ready' : 'Release inputs to arm'),
               c: t.moving ? '#2997ff' : '#30d158' });
  if (t.fingertips_m) lines.push({ t: `Height ${((t.fingertips_m[2] + 0.008) * 1000).toFixed(0)} mm` });
  lines.push({ t: `Holding: ${t.held_object ? niceName(t.held_object) : 'nothing'}` });
  const al = $('align-hud');
  if (!al.classList.contains('hidden')) lines.push({ t: al.textContent.slice(0, 34), c: al.classList.contains('ok') ? '#30d158' : '#ff9f0a' });
  fx.setHud(lines);
}

// Sound
function showSound() { $('sound').classList.toggle('off', !soundOn()); }
$('sound').addEventListener('click', () => { setSound(!soundOn()); showSound(); });
showSound();

// Hazem instant GUI session recording (twin_media.py)
let recording = false;
$('rec').addEventListener('click', async () => {
  try {
    const r = await (await fetch(recording ? '/record/stop' : '/record/start', { cache: 'no-store' })).json();
    recording = r.recording;
    $('rec').classList.toggle('on', recording);
    $('rec').querySelector('span').textContent = recording ? 'Recording' : 'Rec';
    play('record');
    if (recording) { toast('Session recording started', 'good'); log('<b>Rec</b> started (twin_media)'); }
    else if (r.saved) {
      toast(`Saved ${r.saved.seconds} s: ~/twin_recordings`, 'good');
      log(`<b>Rec</b> saved ${r.saved.jsonl.split('/').pop()}`);
    }
  } catch { toast('Session recording unavailable', 'warn'); }
});

// Replay
const rp = { samples: [], i: 0, t: 0, playing: false, dur: 0 };
$('replay-open').addEventListener('click', async () => {
  $('replay').classList.remove('hidden');
  try {
    const r = await (await fetch('/recordings.json', { cache: 'no-store' })).json();
    $('rp-list').innerHTML = r.recordings.length ? '' : '<li><em>No recordings yet: press Rec first.</em></li>';
    for (const f of r.recordings) {
      const li = document.createElement('li');
      li.innerHTML = `<span>${f.name.replace('session_', '').replace('.jsonl', '').replace('_', ' ')}</span><em>${f.kb} KB</em>`;
      li.addEventListener('click', () => loadRecording(f.name, li));
      $('rp-list').appendChild(li);
    }
  } catch { $('rp-list').innerHTML = '<li><em>Could not list recordings.</em></li>'; }
});
async function loadRecording(name, li) {
  document.querySelectorAll('#rp-list li').forEach((x) => x.classList.toggle('on', x === li));
  const text = await (await fetch(`/recordings/${name}`, { cache: 'no-store' })).text();
  rp.samples = text.split('\n').filter(Boolean).map((l) => JSON.parse(l)).filter((r) => r.type === 'sample' || r.type === 'event');
  rp.dur = rp.samples.length ? rp.samples[rp.samples.length - 1].t : 0;
  rp.t = 0; rp.i = 0;
  $('rp-name').textContent = `${name} · ${fmtT(rp.dur)}`;
  replaying = true;
  $('replay-badge').classList.remove('hidden');
  held.clear(); showKeys();
  rpApply(true); rpPlay(true);
}
function fmtT(t) { return `${Math.floor(t / 60)}:${String(Math.floor(t % 60)).padStart(2, '0')}`; }
function rpApply(seek) {
  let i = seek ? 0 : rp.i;
  while (i + 1 < rp.samples.length && rp.samples[i + 1].t <= rp.t) i++;
  rp.i = i;
  const s = rp.samples[i];
  if (!s || !view) return;
  let k = i, sceneRec = null;
  while (k >= 0 && !sceneRec) { if (rp.samples[k].scene) sceneRec = rp.samples[k]; k--; }
  if (s.joints) view.setJoints(Object.keys(s.joints), Object.values(s.joints));
  if (sceneRec) view.setObjects(sceneRec.scene);
  if (s.state) { view.setFingertip(s.state.fingertips_m); twin = s.state; showTwin(); }
  $('rp-seek').value = rp.dur ? Math.round((rp.t / rp.dur) * 1000) : 0;
  $('rp-time').textContent = `${fmtT(rp.t)} / ${fmtT(rp.dur)}`;
}
function rpPlay(on) { rp.playing = on; $('rp-play').textContent = on ? '❚❚' : '▶'; }
function rpToggle() { if (rp.t >= rp.dur) { rp.t = 0; rpApply(true); } rpPlay(!rp.playing); }
$('rp-play').addEventListener('click', rpToggle);
$('rp-seek').addEventListener('input', () => { rp.t = (Number($('rp-seek').value) / 1000) * rp.dur; rpApply(true); });
let rpLast = performance.now();
setInterval(() => {
  const now = performance.now(), dt = (now - rpLast) / 1000;
  rpLast = now;
  if (!replaying || !rp.playing || !rp.samples.length) return;
  rp.t = Math.min(rp.dur, rp.t + dt * Number($('rp-speed').value));
  rpApply(false);
  if (rp.t >= rp.dur) rpPlay(false);
}, 50);
$('replay-close').addEventListener('click', () => {
  replaying = false; rpPlay(false);
  $('replay').classList.add('hidden');
  $('replay-badge').classList.add('hidden');
  log('<b>Replay</b> closed: back to live');
});

// Health panel
const hist = { js: [], resp: [], track: [], age: [] };
let healthOpen = false;
$('health-open').addEventListener('click', () => { healthOpen = !healthOpen; $('health').classList.toggle('hidden', !healthOpen); $('health-open').classList.toggle('on', healthOpen); });
$('health-close').addEventListener('click', () => $('health-open').click());
setInterval(async () => {
  if (!healthOpen) return;
  let h;
  try { h = await (await fetch('/health.json', { cache: 'no-store' })).json(); } catch { return; }
  const put = (k, v) => { hist[k].push(v == null ? null : Number(v)); if (hist[k].length > 120) hist[k].shift(); };
  put('js', h.js_rate_hz); put('resp', h.response_ms); put('track', h.track_err_mm); put('age', h.state_age_ms);
  const show = (id, v, digits = 0) => { $(id).textContent = v == null ? '–' : Number(v).toFixed(digits); };
  show('h-js', h.js_rate_hz); show('h-resp', h.response_ms); show('h-track', h.track_err_mm, 1); show('h-age', h.state_age_ms);
  spark('hc-js', hist.js, '#30d158'); spark('hc-resp', hist.resp, '#2997ff'); spark('hc-track', hist.track, '#ff9f0a'); spark('hc-age', hist.age, '#a78bfa');
}, 500);
function spark(id, data, col) {
  const c = $(id), dpr = window.devicePixelRatio || 1;
  const w = c.clientWidth, h = c.clientHeight;
  c.width = w * dpr; c.height = h * dpr;
  const g = c.getContext('2d');
  g.setTransform(dpr, 0, 0, dpr, 0, 0);
  const vals = data.filter((v) => v != null);
  if (vals.length < 2) return;
  const lo = Math.min(...vals), hi = Math.max(...vals), span = hi - lo || 1;
  const grad = g.createLinearGradient(0, 0, 0, h);
  grad.addColorStop(0, col + '55'); grad.addColorStop(1, col + '00');
  g.beginPath();
  let started = false, lastX = 0;
  data.forEach((v, i) => {
    if (v == null) return;
    const x = (i / 119) * w, y = h - 3 - ((v - lo) / span) * (h - 6);
    if (!started) { g.moveTo(x, y); started = true; } else g.lineTo(x, y);
    lastX = x;
  });
  g.strokeStyle = col; g.lineWidth = 1.5; g.stroke();
  g.lineTo(lastX, h); g.lineTo(0, h); g.closePath(); g.fillStyle = grad; g.fill();
}
