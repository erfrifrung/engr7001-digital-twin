// v7 extras for the 3D view: VR, Jenga alignment aid, gripper's-eye view, smooth view presets, workspace box,
// nicer materials. installExtras(view, callbacks) adds them to a TwinScene and returns a small API for app.js.
import * as THREE from 'three';
import { RoomEnvironment } from 'three/examples/jsm/environments/RoomEnvironment.js';

const MAX_OPENING = 0.084;          // m, the xArm gripper's largest finger gap (a block wider than this cannot be taken)
const ALIGN_DEG = 6;                // fingers count as lined up within this angle of the block's short side
const ALIGN_CENTRE = 0.006;         // m, fingertip within this of the block's centre line (across the fingers)
const ALIGN_ALONG = 0.015;          // m, and within this along the block

export function installExtras(view, cb = {}) {
  const onAlign = cb.onAlign || (() => {});
  const api = {};
  const ros = view.ros;

  // ------------------------------------------------------------ look: reflections, metal, wood
  try {
    const pmrem = new THREE.PMREMGenerator(view.renderer);
    view.scene.environment = pmrem.fromScene(new RoomEnvironment(), 0.04).texture;
  } catch (e) {
    console.warn('RoomEnvironment fallback (software/headless WebGL):', e);
  }
  const wood = woodTexture();
  const metal = new THREE.MeshPhysicalMaterial({ color: 0xe9edf1, metalness: 0.55, roughness: 0.3, clearcoat: 0.5,
                                                 clearcoatRoughness: 0.25, envMapIntensity: 0.9 });
  const darkMetal = new THREE.MeshPhysicalMaterial({ color: 0x2c3138, metalness: 0.5, roughness: 0.45, clearcoat: 0.3 });
  let styled = false;
  view.hooks.push(() => {
    if (!styled && view.robot && view.meshesLoaded) {
      view.robot.traverse((o) => {
        if (!o.isMesh) return;
        const n = (o.parent && o.parent.name || '').toLowerCase() + (o.name || '').toLowerCase();
        o.material = /finger|knuckle|gripper/.test(n) ? darkMetal : metal;
      });
      styled = true;
    }
    const table = view.objects.get('table');
    if (table && table.material.map !== wood) {
      table.material.map = wood;
      table.material.color.setHex(0xffffff);
      table.material.roughness = 0.62;
      table.material.polygonOffset = true;            // things lying on the table always draw on top of it
      table.material.polygonOffsetFactor = 1;
      table.material.polygonOffsetUnits = 1;
      table.material.needsUpdate = true;
      table.userData.textured = true;
    }
  });

  // ------------------------------------------------------------ smooth view changes (presets)
  let glide = null;
  const PRESETS = {
    default: { pos: [1.25, 0.75, 0.95], target: [0.35, 0.05, 0] },
    top: { pos: [0.42, 1.35, 0.001], target: [0.42, 0, 0] },
    side: { pos: [0.45, 0.42, -1.25], target: [0.38, 0.06, 0] },        // from the robot's left (three z = -ros y)
    front: { pos: [1.55, 0.45, 0.0], target: [0.3, 0.12, 0] },
  };
  api.flyTo = (name) => {
    let to;
    if (name === 'gripper') {
      const p = view.tip.visible ? view.tip.getWorldPosition(new THREE.Vector3()) : new THREE.Vector3(0.4, 0.05, 0);
      to = { pos: [p.x + 0.26, p.y + 0.2, p.z + 0.26], target: [p.x, p.y - 0.01, p.z] };
    } else to = PRESETS[name] || PRESETS.default;
    glide = { t: 0, p0: view.camera.position.clone(), t0: view.controls.target.clone(),
              p1: new THREE.Vector3(...to.pos), t1: new THREE.Vector3(...to.target) };
  };
  view.hooks.push((dt) => {
    if (!glide) return;
    glide.t = Math.min(1, glide.t + dt / 0.85);
    const e = glide.t < 0.5 ? 4 * glide.t ** 3 : 1 - (-2 * glide.t + 2) ** 3 / 2;     // ease in-out
    view.camera.position.lerpVectors(glide.p0, glide.p1, e);
    view.controls.target.lerpVectors(glide.t0, glide.t1, e);
    if (glide.t >= 1) glide = null;
  });
  view.controls.addEventListener('start', () => { glide = null; });          // the user grabs the view: stop gliding

  // title screen: the robot turns slowly behind it
  api.showcase = (on) => {
    view.controls.autoRotate = on;
    view.controls.autoRotateSpeed = 0.7;
    if (on) { view.camera.position.set(1.61, 0.76, 1.46); view.controls.target.set(0.2, 0.34, 0); }   // robot ~40 % of the screen, between title and buttons
    else api.flyTo('default');
  };

  // ------------------------------------------------------------ workspace box (glows as the fingertip nears a limit)
  const box = new THREE.LineSegments(new THREE.EdgesGeometry(new THREE.BoxGeometry(1, 1, 1)),
    new THREE.LineBasicMaterial({ color: 0x2997ff, transparent: true, opacity: 0.18 }));
  box.visible = false;
  ros.add(box);
  const wall = new THREE.Mesh(new THREE.PlaneGeometry(1, 1),
    new THREE.MeshBasicMaterial({ color: 0xff453a, transparent: true, opacity: 0, side: THREE.DoubleSide, depthWrite: false }));
  ros.add(wall);
  let limits = null;
  api.setLimits = (lim) => {
    if (!lim || JSON.stringify(lim) === JSON.stringify(limits)) return;
    limits = lim;
    const [x0, x1] = lim.x, [y0, y1] = lim.y, [z0, z1] = lim.z;
    box.scale.set(x1 - x0, y1 - y0, z1 - z0);
    box.position.set((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2);
    box.visible = true;
  };
  api.showBox = (on) => { box.visible = on && !!limits; wall.visible = on; };
  view.hooks.push(() => {
    if (!limits || !view.tip.visible || !box.visible) { wall.material.opacity = 0; return; }
    const p = view.tip.position;
    const faces = [['x', 0, -1], ['x', 1, 1], ['y', 0, -1], ['y', 1, 1], ['z', 1, 1]];   // the table (z min) has its own ring
    let best = null;
    for (const [ax, i, sgn] of faces) {
      const d = Math.abs(limits[ax][i] - p[ax]);
      if (!best || d < best.d) best = { ax, i, d, sgn };
    }
    const near = Math.max(0, 1 - best.d / 0.04);                   // 0 at 4 cm, 1 at the limit
    box.material.color.setRGB(0.16 + 0.84 * near, 0.59 - 0.32 * near, 1 - 0.77 * near);
    box.material.opacity = 0.18 + 0.5 * near;
    wall.material.opacity = 0.28 * near;
    if (near > 0) {                                                // a red patch on the wall it is close to
      wall.position.copy(p);
      wall.position[best.ax] = limits[best.ax][best.i];
      wall.rotation.set(0, 0, 0);
      if (best.ax === 'x') wall.rotation.y = Math.PI / 2;
      if (best.ax === 'y') wall.rotation.x = Math.PI / 2;
      wall.scale.set(0.12, 0.12, 1);
    }
  });

  // ------------------------------------------------------------ Jenga alignment aid
  let lastAlign = '';
  const tmp = new THREE.Vector3();
  const fingerPos = (name) => {
    const l = view.robot && view.robot.links && view.robot.links[name];
    if (!l) return null;
    return ros.worldToLocal(l.getWorldPosition(new THREE.Vector3()));
  };
  view.hooks.push(() => {
    for (const m of view.objects.values()) {                       // clear last frame's highlight
      if (m.userData.glow && m.material.emissive) { m.material.emissive.setHex(0x000000); m.userData.glow = false; }
    }
    if (!view.tip.visible || !view.robot) return report(null);
    const tip = view.tip.position;
    // the block under the fingertip (not one we are holding)
    let found = null;
    for (const [id, m] of view.objects) {
      if (!(id.startsWith('wp3') || id.includes('block') || id.startsWith('obj_')) || m.parent !== ros) continue;
      if (Math.min(m.scale.x, m.scale.y) > 0.12) continue;          // boards and other big things: not for gripping
      const inv = new THREE.Matrix4().copy(m.matrix).invert();
      const l = tmp.copy(tip).applyMatrix4(inv);                  // block's own unit cube coordinates
      const sx = m.scale.x, sy = m.scale.y;
      if (Math.abs(l.x) <= 0.5 + 0.012 / sx && Math.abs(l.y) <= 0.5 + 0.012 / sy && tip.z > m.position.z) {
        found = { id, m, lx: l.x * sx, ly: l.y * sy, sx, sy };
        break;
      }
    }
    if (!found) return report(null);
    const L = fingerPos('left_finger'), R = fingerPos('right_finger');
    if (!L || !R) return report(null);
    const close = new THREE.Vector2(L.x - R.x, L.y - R.y).normalize();                 // finger closing direction
    const shortLocal = found.sx <= found.sy ? new THREE.Vector3(1, 0, 0) : new THREE.Vector3(0, 1, 0);
    const shortDir = shortLocal.applyQuaternion(found.m.quaternion);
    const s2 = new THREE.Vector2(shortDir.x, shortDir.y).normalize();
    let ang = THREE.MathUtils.radToDeg(Math.atan2(close.x * s2.y - close.y * s2.x, close.dot(s2)));
    if (ang > 90) ang -= 180;
    if (ang < -90) ang += 180;
    const width = Math.min(found.sx, found.sy);
    const across = found.sx <= found.sy ? found.lx : found.ly;      // off-centre across the fingers
    const along = found.sx <= found.sy ? found.ly : found.lx;
    const fits = width < MAX_OPENING;
    const ok = fits && Math.abs(ang) < ALIGN_DEG && Math.abs(across) < ALIGN_CENTRE && Math.abs(along) < ALIGN_ALONG;
    found.m.material.emissive && found.m.material.emissive.setHex(ok ? 0x1f7a35 : 0x6b3a00);
    found.m.userData.glow = true;
    view.ring.material.color.setHex(ok ? 0x30d158 : 0xff9f0a);
    view.ring.position.z = found.m.position.z + found.m.scale.z / 2 + 0.0008;        // the ring sits on the block
    report({ id: found.id, ok, fits, angle: ang, across, along, width });
  });
  function report(a) {
    const key = a ? `${a.id}|${a.ok}|${Math.round(a.angle)}|${Math.round(a.across * 1000)}` : '';
    if (!a) view.ring.material.color.setHex(0x3ea6ff);
    if (key !== lastAlign) { lastAlign = key; onAlign(a); }
  }

  // ------------------------------------------------------------ gripper's-eye view (picture in picture)
  const gcam = new THREE.PerspectiveCamera(70, 1.5, 0.004, 5);
  const flip = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(1, 0, 0), Math.PI);
  view.pip = { enabled: false, camera: gcam,
               rect: (size) => {
                 const el = document.getElementById('pip-frame');
                 if (!el || el.classList.contains('hidden')) return { x: 0, y: 0, w: 0, h: 0 };
                 const r = el.getBoundingClientRect(), c = view.renderer.domElement.getBoundingClientRect();
                 return { x: r.left - c.left, y: c.bottom - r.bottom, w: r.width, h: r.height };
               } };
  view.hooks.push(() => {
    if (!view.pip.enabled || !view.robot || !view.robot.links) return;
    const flange = view.robot.links.link_eef || view.robot.links.link6;
    if (!flange) return;
    flange.updateWorldMatrix(true, false);
    const q = flange.getWorldQuaternion(new THREE.Quaternion());
    const toolZ = new THREE.Vector3(0, 0, 1).applyQuaternion(q);                     // flange -> fingertips
    gcam.position.copy(flange.getWorldPosition(new THREE.Vector3())).addScaledVector(toolZ, 0.165);
    gcam.quaternion.copy(q).multiply(flip);                                          // look along the tool
  });
  api.setPip = (on) => {
    view.pip.enabled = on;
    document.getElementById('pip-frame').classList.toggle('hidden', !on);
  };

  // ------------------------------------------------------------ VR (WebXR, e.g. SteamVR + Chrome/Edge on Windows)
  api.vrSupported = async () => {
    try { return !!(navigator.xr && await navigator.xr.isSessionSupported('immersive-vr')); } catch { return false; }
  };
  let session = null;
  const hud = makeHud();
  hud.mesh.visible = false;
  view.world.add(hud.mesh);
  const screen = makeScreen();
  screen.mesh.visible = false;
  view.world.add(screen.mesh);
  api.enterVR = async () => {
    if (session) { session.end(); return; }
    session = await navigator.xr.requestSession('immersive-vr', { optionalFeatures: ['local-floor', 'bounded-floor'] });
    view.renderer.xr.setReferenceSpaceType('local-floor');
    await view.renderer.xr.setSession(session);
    // stand the robot in the room: table top at 0.78 m, the work area about 0.8 m in front of you
    view.world.rotation.y = -Math.PI / 2;
    view.world.position.set(0, 0.78, -1.25);
    hud.mesh.visible = screen.mesh.visible = true;
    addControllers();
    session.addEventListener('end', () => {
      session = null;
      view.world.rotation.set(0, 0, 0);
      view.world.position.set(0, 0, 0);
      hud.mesh.visible = screen.mesh.visible = false;
      cb.onVR && cb.onVR(false);
    });
    cb.onVR && cb.onVR(true);
  };
  api.setHud = (lines) => hud.draw(lines);
  view.hooks.push(() => { if (session) screen.update(document.getElementById('cam-img')); });
  let controllersAdded = false;
  async function addControllers() {
    if (controllersAdded) return;
    controllersAdded = true;
    let factory = null;
    try {
      const { XRControllerModelFactory } = await import('three/examples/jsm/webxr/XRControllerModelFactory.js');
      factory = new XRControllerModelFactory();
    } catch { /* plain rays only */ }
    for (let i = 0; i < 2; i++) {
      const ray = view.renderer.xr.getController(i);
      ray.add(new THREE.Line(new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(), new THREE.Vector3(0, 0, -0.4)]),
        new THREE.LineBasicMaterial({ color: i ? 0xf0883e : 0x3ea6ff, transparent: true, opacity: 0.6 })));
      view.scene.add(ray);
      const grip = view.renderer.xr.getControllerGrip(i);
      if (factory) grip.add(factory.createControllerModel(grip));
      view.scene.add(grip);
    }
  }
  return api;
}

// a dark walnut table top, drawn (no image files needed)
function woodTexture() {
  const c = document.createElement('canvas');
  c.width = 1024; c.height = 1024;
  const g = c.getContext('2d');
  g.fillStyle = '#4a3324'; g.fillRect(0, 0, 1024, 1024);
  let seed = 7;
  const rnd = () => ((seed = (seed * 16807) % 2147483647) / 2147483647);
  for (let plank = 0; plank < 6; plank++) {
    const y0 = plank * 171;
    g.fillStyle = `hsl(${22 + rnd() * 6}, ${34 + rnd() * 8}%, ${20 + rnd() * 6}%)`;
    g.fillRect(0, y0, 1024, 171);
    for (let k = 0; k < 70; k++) {
      const y = y0 + rnd() * 171, amp = 2 + rnd() * 6, f = 0.004 + rnd() * 0.01;
      g.strokeStyle = `rgba(${rnd() < 0.5 ? '20,10,5' : '120,80,50'},${0.05 + rnd() * 0.12})`;
      g.lineWidth = 0.6 + rnd() * 1.6;
      g.beginPath();
      for (let x = 0; x <= 1024; x += 16) g.lineTo(x, y + Math.sin(x * f + k) * amp);
      g.stroke();
    }
    g.fillStyle = 'rgba(0,0,0,0.35)'; g.fillRect(0, y0, 1024, 2);
  }
  const t = new THREE.CanvasTexture(c);
  t.colorSpace = THREE.SRGBColorSpace;
  t.anisotropy = 8;
  return t;
}

// a small status board that floats beside the table in VR
function makeHud() {
  const c = document.createElement('canvas');
  c.width = 512; c.height = 256;
  const tex = new THREE.CanvasTexture(c);
  tex.colorSpace = THREE.SRGBColorSpace;
  const mesh = new THREE.Mesh(new THREE.PlaneGeometry(0.4, 0.2), new THREE.MeshBasicMaterial({ map: tex, transparent: true }));
  // three.js world coordinates (x = robot forward, y up, z = robot's right). In VR you stand at about
  // (1.25, -0.78, 0) in these coordinates: this puts the board front-right of the work area, turned to face you.
  mesh.position.set(0.6, 0.35, -0.45);
  mesh.rotation.set(0, Math.atan2(0.65, 0.45), 0);
  const draw = (lines) => {
    const g = c.getContext('2d');
    g.clearRect(0, 0, 512, 256);
    g.fillStyle = 'rgba(22,22,23,0.88)';
    g.beginPath(); g.roundRect(4, 4, 504, 248, 28); g.fill();
    g.fillStyle = '#86868b'; g.font = '600 22px Inter, system-ui, sans-serif';
    g.fillText('xArm Digital Twin', 28, 46);
    g.font = '600 30px Inter, system-ui, sans-serif';
    (lines || []).slice(0, 4).forEach((l, i) => { g.fillStyle = l.c || '#f5f5f7'; g.fillText(l.t, 28, 96 + i * 44); });
    tex.needsUpdate = true;
  };
  draw([{ t: 'Waiting for the twin…' }]);
  return { mesh, draw };
}

// a big screen in VR showing the selected live camera
function makeScreen() {
  const c = document.createElement('canvas');
  c.width = 960; c.height = 540;
  const tex = new THREE.CanvasTexture(c);
  tex.colorSpace = THREE.SRGBColorSpace;
  const mesh = new THREE.Mesh(new THREE.PlaneGeometry(0.96, 0.54), new THREE.MeshBasicMaterial({ map: tex }));
  mesh.position.set(0.35, 0.55, 0.75);      // on your left, at eye height, turned to face you
  mesh.rotation.set(0, Math.atan2(0.9, -0.75), 0);
  let last = 0;
  const update = (img) => {
    const now = performance.now();
    if (!img || !img.naturalWidth || now - last < 80) return;
    last = now;
    try { c.getContext('2d').drawImage(img, 0, 0, 960, 540); tex.needsUpdate = true; } catch { /* not loaded yet */ }
  };
  return { mesh, update };
}
