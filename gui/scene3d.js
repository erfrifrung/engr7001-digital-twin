// Merged 3D view (v8.2): URDF robot with smooth joint interpolation, attached-block parenting & gravity bounce,
// WebXR + gripper's-eye PiP + hooks for extras.js, GPU 120k-vertex DynamicDraw WP3C point clouds,
// on-demand shadow maps, camera frustums, 3D F/T wrench arrow, Airbus envelope ring, target slots, and ghosts.
import * as THREE from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import URDFLoader from 'urdf-loader';

const COLOURS = {
  table: 0x2b3440, base_plate: 0x8a96a6, power_box: 0x555b66, estop_box: 0xeab308,
  fence: 0xf85149, block: 0xf0883e, held: 0x3fb950, unseen: 0x8b98a8, other: 0x6e7781,
};

const TIER_COLOURS = {
  geometry_proven: 0x3fb950,
  gpu_detected: 0x2997ff,
  ambiguous_cluster: 0xd29922,
};

const SPLAT_VERT = `
  attribute float aConf;
  varying vec3 vColor;
  varying vec3 vNormal;
  varying float vConf;
  uniform float uPointSize;
  uniform float uPixelRatio;
  void main() {
    vColor = color;
    vNormal = normalize(normalMatrix * normal);
    vConf = aConf;
    vec4 mvPos = modelViewMatrix * vec4(position, 1.0);
    gl_Position = projectionMatrix * mvPos;
    float dist = max(0.25, -mvPos.z);
    gl_PointSize = clamp((uPointSize * uPixelRatio) / dist, 1.5, 22.0);
  }
`;

const SPLAT_FRAG = `
  varying vec3 vColor;
  varying vec3 vNormal;
  varying float vConf;
  uniform float uOpacity;
  void main() {
    vec2 c = gl_PointCoord * 2.0 - 1.0;
    float r2 = dot(c, c);
    if (r2 > 1.0) discard;
    float rim = 1.0 - smoothstep(0.65, 1.0, r2);
    float light = 0.72 + 0.28 * abs(vNormal.z);
    gl_FragColor = vec4(vColor * light, uOpacity * rim * max(0.35, vConf));
  }
`;

export function decodeWP3C(buffer) {
  if (!buffer || buffer.byteLength < 40) return null;
  const dv = new DataView(buffer);
  const magic = String.fromCharCode(dv.getUint8(0), dv.getUint8(1), dv.getUint8(2), dv.getUint8(3));
  if (magic !== 'WP3C') return null;
  const ver = dv.getUint8(4);
  const modeId = dv.getUint8(5);
  const flags = dv.getUint16(6, true);
  const n = dv.getUint32(8, true);
  const x0 = dv.getFloat32(12, true), y0 = dv.getFloat32(16, true), z0 = dv.getFloat32(20, true);
  const x1 = dv.getFloat32(24, true), y1 = dv.getFloat32(28, true), z1 = dv.getFloat32(32, true);
  const nTris = dv.getUint32(36, true);
  const hdrBytes = ver >= 2 ? 60 : 40;
  if (buffer.byteLength < hdrBytes + n * 12) return null;
  const meta = ver >= 2 ? {
    seq: dv.getUint32(40, true),
    stampMs: (dv.getUint32(48, true) * 4294967296 + dv.getUint32(44, true)) / 1e6,
    calibEpoch: dv.getInt32(52, true),
    droppedViews: dv.getUint8(56),
    activeViews: ['wrist', 'tripod', 'third'].filter((_, i) => dv.getUint8(57) & (1 << i)),
  } : { seq: null, stampMs: null, calibEpoch: null, droppedViews: null, activeViews: null };

  const pos = new Float32Array(n * 3);
  const col = new Float32Array(n * 3);
  const nrm = new Float32Array(n * 3);
  const conf = new Float32Array(n);
  const sx = (x1 - x0) / 65535.0, sy = (y1 - y0) / 65535.0, sz = (z1 - z0) / 65535.0;

  let off = hdrBytes;
  for (let i = 0; i < n; i++) {
    const qx = dv.getUint16(off, true);
    const qy = dv.getUint16(off + 2, true);
    const qz = dv.getUint16(off + 4, true);
    const r = dv.getUint8(off + 6);
    const g = dv.getUint8(off + 7);
    const b = dv.getUint8(off + 8);
    const nx = dv.getInt8(off + 9) / 127.0;
    const ny = dv.getInt8(off + 10) / 127.0;
    const cnz = dv.getUint8(off + 11);
    off += 12;

    const k = i * 3;
    pos[k] = x0 + qx * sx;
    pos[k + 1] = y0 + qy * sy;
    pos[k + 2] = z0 + qz * sz;
    col[k] = r / 255.0;
    col[k + 1] = g / 255.0;
    col[k + 2] = b / 255.0;
    const nzMag = Math.sqrt(Math.max(0.0, 1.0 - nx * nx - ny * ny));
    nrm[k] = nx;
    nrm[k + 1] = ny;
    nrm[k + 2] = (cnz & 0x80) ? -nzMag : nzMag;
    conf[i] = (cnz & 0x7F) / 127.0;
  }

  let indices = null;
  if (modeId === 1 && nTris > 0 && buffer.byteLength >= off + nTris * 12) {
    indices = new Uint32Array(buffer, off, nTris * 3);
  }
  return {
    version: ver, ...meta,
    mode: modeId === 1 ? 'mesh' : 'splats',
    frameWorld: (flags & 0x01) !== 0,
    n, nTris, pos, col, nrm, conf, indices,
  };
}

function makeWireFrustum(colorHex, fovDeg = 58, near = 0.03, far = 0.16) {
  const aspect = 16 / 9;
  const h = Math.tan((fovDeg * Math.PI) / 360.0);
  const w = h * aspect;
  const n = [[-w * near, -h * near, near], [w * near, -h * near, near], [w * near, h * near, near], [-w * near, h * near, near]];
  const f = [[-w * far, -h * far, far], [w * far, -h * far, far], [w * far, h * far, far], [-w * far, h * far, far]];
  const pts = [];
  for (let i = 0; i < 4; i++) {
    const j = (i + 1) % 4;
    pts.push(new THREE.Vector3(...n[i]), new THREE.Vector3(...n[j]));
    pts.push(new THREE.Vector3(...f[i]), new THREE.Vector3(...f[j]));
    pts.push(new THREE.Vector3(...n[i]), new THREE.Vector3(...f[i]));
  }
  const g = new THREE.BufferGeometry().setFromPoints(pts);
  const lines = new THREE.LineSegments(g, new THREE.LineBasicMaterial({ color: colorHex, transparent: true, opacity: 0.85 }));
  lines.add(new THREE.AxesHelper(0.06));
  return lines;
}

export class TwinScene {
  constructor(container, onStatus) {
    this.container = container;
    this.onStatus = onStatus || (() => {});
    this.objects = new Map();          // scene object id -> mesh
    this.robot = null;
    this.ghostRobot = null;
    this.intentRobot = null;
    this.pendingJoints = null;
    this.jointTarget = {};             // single smooth joint interpolation target
    this.clock = new THREE.Clock();
    this.stereoSplit = false;
    this.cameraPreset = 'free';
    this.tableTop = -0.008;
    this.tableMatrix = new THREE.Matrix4();
    this._shadowDirty = true;

    this.layers = { 1: true, 2: true, 3: true, 4: true, 5: true, 6: true, 7: true, 8: true, 9: true };
    this.intentTarget = null;
    this.intentAge = 0;
    this.envRenderMode = 'splats';

    this.renderer = new THREE.WebGLRenderer({ antialias: true, powerPreference: 'high-performance' });
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    this.renderer.shadowMap.enabled = true;
    this.renderer.shadowMap.type = THREE.PCFSoftShadowMap;
    this.renderer.shadowMap.autoUpdate = false;
    this.renderer.shadowMap.needsUpdate = true;
    this.renderer.outputColorSpace = THREE.SRGBColorSpace;
    this.renderer.toneMapping = THREE.ACESFilmicToneMapping;
    this.renderer.toneMappingExposure = 1.05;
    this.renderer.xr.enabled = true;
    container.appendChild(this.renderer.domElement);
    this.hooks = [];
    this.pip = null;

    this.scene = new THREE.Scene();
    this.scene.background = new THREE.Color(0x050607);
    this.scene.fog = new THREE.Fog(0x050607, 4, 10);
    this.world = new THREE.Group();
    this.scene.add(this.world);

    this.camera = new THREE.PerspectiveCamera(45, 1, 0.03, 25);
    this.stereoRightCam = new THREE.PerspectiveCamera(45, 1, 0.03, 25);
    this.controls = new OrbitControls(this.camera, this.renderer.domElement);
    this.controls.enableDamping = true;
    this.resetView();

    this.scene.add(new THREE.HemisphereLight(0xdde8ff, 0x1a1f26, 0.9));
    const sun = new THREE.DirectionalLight(0xffffff, 1.6);
    sun.position.set(1.5, 3, 2);
    sun.castShadow = true;
    sun.shadow.mapSize.set(2048, 2048);
    Object.assign(sun.shadow.camera, { left: -1.5, right: 1.5, top: 1.5, bottom: -1.5, near: 0.5, far: 8 });
    sun.shadow.bias = -0.0004;
    sun.shadow.normalBias = 0.02;
    this.scene.add(sun);

    const grid = new THREE.Mesh(new THREE.PlaneGeometry(10, 10), new THREE.MeshBasicMaterial({
      map: floorTexture(this.renderer), transparent: true, depthWrite: false, fog: true }));
    grid.rotation.x = -Math.PI / 2;
    grid.position.y = -0.808;
    grid.renderOrder = -1;
    this.world.add(grid);

    // Everything in ROS coordinates lives inside this.ros (child of this.world for WebXR compatibility)
    this.ros = new THREE.Group();
    this.ros.rotation.x = -Math.PI / 2;
    this.world.add(this.ros);

    this.envGroup = new THREE.Group();
    this.boundaryGroup = new THREE.Group();
    this.calibGroup = new THREE.Group();
    this.ftGroup = new THREE.Group();
    this.slotGroup = new THREE.Group();
    this.ros.add(this.envGroup, this.boundaryGroup, this.calibGroup, this.ftGroup, this.slotGroup);

    // Layer 1: Pre-allocated 120k DynamicDraw GPU VBOs
    const MAX_CLOUD_PTS = 120000;
    const MAX_MESH_IDX = MAX_CLOUD_PTS * 6;
    this._maxCloudPts = MAX_CLOUD_PTS;
    this._maxMeshIdx = MAX_MESH_IDX;
    this._pcPos = new Float32Array(MAX_CLOUD_PTS * 3);
    this._pcCol = new Float32Array(MAX_CLOUD_PTS * 3);
    this._pcNrm = new Float32Array(MAX_CLOUD_PTS * 3);
    this._pcConf = new Float32Array(MAX_CLOUD_PTS);
    this._meshIdx = new Uint32Array(MAX_MESH_IDX);

    this._attrPos = new THREE.BufferAttribute(this._pcPos, 3).setUsage(THREE.DynamicDrawUsage);
    this._attrCol = new THREE.BufferAttribute(this._pcCol, 3).setUsage(THREE.DynamicDrawUsage);
    this._attrNrm = new THREE.BufferAttribute(this._pcNrm, 3).setUsage(THREE.DynamicDrawUsage);
    this._attrConf = new THREE.BufferAttribute(this._pcConf, 1).setUsage(THREE.DynamicDrawUsage);
    this._attrIdx = new THREE.BufferAttribute(this._meshIdx, 1).setUsage(THREE.DynamicDrawUsage);

    this.splatGeo = new THREE.BufferGeometry();
    this.splatGeo.setAttribute('position', this._attrPos);
    this.splatGeo.setAttribute('color', this._attrCol);
    this.splatGeo.setAttribute('normal', this._attrNrm);
    this.splatGeo.setAttribute('aConf', this._attrConf);
    this.splatGeo.setDrawRange(0, 0);

    this.splatMat = new THREE.ShaderMaterial({
      vertexShader: SPLAT_VERT,
      fragmentShader: SPLAT_FRAG,
      vertexColors: true,
      transparent: true,
      depthWrite: true,
      uniforms: {
        uPointSize: { value: 3.6 },
        uOpacity: { value: 0.92 },
        uPixelRatio: { value: Math.min(window.devicePixelRatio, 2) },
      },
    });
    this.splatPoints = new THREE.Points(this.splatGeo, this.splatMat);
    this.splatPoints.frustumCulled = false;
    this.envGroup.add(this.splatPoints);

    const meshGeo = new THREE.BufferGeometry();
    meshGeo.setAttribute('position', this._attrPos);
    meshGeo.setAttribute('color', this._attrCol);
    meshGeo.setAttribute('normal', this._attrNrm);
    meshGeo.setIndex(this._attrIdx);
    meshGeo.setDrawRange(0, 0);
    this.envMeshMat = new THREE.MeshStandardMaterial({
      vertexColors: true, roughness: 0.72, metalness: 0.05, side: THREE.DoubleSide, transparent: true, opacity: 0.92,
    });
    this.envMesh = new THREE.Mesh(meshGeo, this.envMeshMat);
    this.envMesh.visible = false;
    this.envMesh.frustumCulled = false;
    this.envGroup.add(this.envMesh);

    // Fingertip marker + drop line + alignment ring + Airbus envelope heat ring
    this.tip = new THREE.Mesh(new THREE.SphereGeometry(0.008, 24, 16), new THREE.MeshBasicMaterial({ color: 0x3ea6ff }));
    this.tip.visible = false;
    this.ros.add(this.tip);
    const lineGeo = new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(), new THREE.Vector3()]);
    this.drop = new THREE.Line(lineGeo, new THREE.LineDashedMaterial({ color: 0x3ea6ff, dashSize: 0.01, gapSize: 0.008 }));
    this.drop.visible = false;
    this.ros.add(this.drop);
    this.ring = new THREE.Mesh(
      new THREE.RingGeometry(0.012, 0.016, 32),
      new THREE.MeshBasicMaterial({ color: 0x3ea6ff, transparent: true, opacity: 0.8, side: THREE.DoubleSide })
    );
    this.ring.visible = false;
    this.ros.add(this.ring);
    this.envHeatRing = new THREE.Mesh(
      new THREE.RingGeometry(0.028, 0.036, 48),
      new THREE.MeshBasicMaterial({ color: 0x2997ff, transparent: true, opacity: 0.55, side: THREE.DoubleSide })
    );
    this.envHeatRing.visible = false;
    this.ros.add(this.envHeatRing);

    // Layer 5: Camera frustums + table/fiducial frames
    this.frustumNodes = {
      wrist_link: makeWireFrustum(0x3fb950),
      tripod_link: makeWireFrustum(0x2997ff),
      third_link: makeWireFrustum(0xa78bfa),
      jenga_table: new THREE.AxesHelper(0.11),
      gripper_fiducial_link: new THREE.AxesHelper(0.055),
    };
    this.frustumNodes.jenga_table.add(new THREE.LineLoop(
      new THREE.BufferGeometry().setFromPoints([
        new THREE.Vector3(-0.08, -0.06, 0), new THREE.Vector3(0.08, -0.06, 0),
        new THREE.Vector3(0.08, 0.06, 0), new THREE.Vector3(-0.08, 0.06, 0),
      ]),
      new THREE.LineBasicMaterial({ color: 0xffffff, transparent: true, opacity: 0.55 })
    ));
    for (const obj of Object.values(this.frustumNodes)) {
      obj.visible = false;
      this.calibGroup.add(obj);
    }

    // Layer 6: Force/Torque 3D arrow
    this.ftArrow = new THREE.ArrowHelper(new THREE.Vector3(0, 0, 1), new THREE.Vector3(), 0.08, 0x3fb950, 0.018, 0.010);
    this.ftArrow.visible = false;
    this.ftGroup.add(this.ftArrow);

    this.latestDetections = [];
    this.latestFrustums = {};
    this.ghostTimer = null;
    this.lastTipWorld = null;
    this.fps = 0;
    this.renderMs = 0;
    this._fpsFrames = 0;
    this._fpsLast = performance.now();

    window.addEventListener('resize', () => this.resize());
    this.resize();
    this.renderer.setAnimationLoop(() => this._renderFrame());
  }

  _renderFrame() {
    const t0 = performance.now();
    const dt = Math.min(this.clock.getDelta(), 0.1);
    this.stepJoints(dt);
    this.stepObjects(dt);
    for (const h of this.hooks) { try { h(dt); } catch (e) { console.error(e); } }
    this._tickIntentGhost(t0);
    if (this.cameraPreset !== 'free') this._applyCameraPresetTick();

    if (this._shadowDirty) {
      this.renderer.shadowMap.needsUpdate = true;
      this._shadowDirty = false;
    }

    const r = this.renderer;
    if (r.xr.isPresenting) { r.render(this.scene, this.camera); return; }
    this.controls.update();
    const size = r.getSize(new THREE.Vector2());
    const w = size.x, h = size.y;

    if (this.stereoSplit && w > 0 && h > 0) {
      r.setScissorTest(true);
      const half = Math.floor(w / 2);
      const right = new THREE.Vector3(1, 0, 0).applyQuaternion(this.camera.quaternion);
      this.stereoRightCam.copy(this.camera);
      this.stereoRightCam.aspect = half / Math.max(h, 1);
      this.stereoRightCam.updateProjectionMatrix();
      this.camera.aspect = half / Math.max(h, 1);
      this.camera.updateProjectionMatrix();
      r.setViewport(0, 0, half, h); r.setScissor(0, 0, half, h); r.render(this.scene, this.camera);
      this.stereoRightCam.position.addScaledVector(right, 0.032);
      r.setViewport(half, 0, w - half, h); r.setScissor(half, 0, w - half, h); r.render(this.scene, this.stereoRightCam);
      r.setScissorTest(false);
    } else {
      r.setScissorTest(false);
      r.setViewport(0, 0, w, h);
      r.render(this.scene, this.camera);
      if (this.pip && this.pip.enabled) {
        const pr = this.pip.rect(size);
        if (pr.w > 10 && pr.h > 10) {
          r.setScissorTest(true);
          r.setScissor(pr.x, pr.y, pr.w, pr.h);
          r.setViewport(pr.x, pr.y, pr.w, pr.h);
          this.pip.camera.aspect = pr.w / pr.h;
          this.pip.camera.updateProjectionMatrix();
          r.render(this.scene, this.pip.camera);
          r.setScissorTest(false);
          r.setViewport(0, 0, w, h);
        }
      }
    }

    const dtMs = performance.now() - t0;
    this.renderMs = this.renderMs * 0.85 + dtMs * 0.15;
    this._fpsFrames++;
    const now = performance.now();
    if (now - this._fpsLast >= 500) {
      this.fps = Math.round((this._fpsFrames * 1000) / (now - this._fpsLast));
      this._fpsFrames = 0;
      this._fpsLast = now;
    }
  }

  resetView() {
    this.cameraPreset = 'free';
    this.camera.position.set(1.25, 0.75, 0.95);
    this.controls.target.set(0.35, 0.05, 0);
    this.controls.update();
  }

  setCameraPreset(preset) {
    this.cameraPreset = preset;
    if (preset === 'free') { this.resetView(); return; }
    if (preset === 'vr_pov') {
      this.camera.position.set(-0.28, 0.62, 0.0);
      this.controls.target.set(0.35, 0.02, 0.0);
      this.controls.update();
    } else this._applyCameraPresetTick();
  }

  _applyCameraPresetTick() {
    const map = { wrist: 'wrist_link', tripod: 'tripod_link', third: 'third_link' };
    const key = map[this.cameraPreset];
    if (!key || !this.latestFrustums[key]) return;
    const f = this.latestFrustums[key];
    const pRos = new THREE.Vector3(...f.pos);
    const qRos = new THREE.Quaternion(...f.quat);
    const rosRot = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(1, 0, 0), -Math.PI / 2);
    const pThree = pRos.clone().applyQuaternion(rosRot);
    const lookDir = new THREE.Vector3(0, 0, 1).applyQuaternion(qRos).applyQuaternion(rosRot);
    this.camera.position.copy(pThree);
    this.controls.target.copy(pThree).addScaledVector(lookDir, 0.45);
    this.controls.update();
  }

  setStereoSplit(on) { this.stereoSplit = !!on; this.resize(); }

  setLayerEnabled(layerIdx, on) {
    this.layers[layerIdx] = !!on;
    if (layerIdx === 1) this.envGroup.visible = !!on && this.envRenderMode !== 'off';
    if (layerIdx === 3) this.boundaryGroup.visible = !!on;
    if (layerIdx === 4) {
      for (const m of this.objects.values()) m.visible = !!on;
    }
    if (layerIdx === 5) this.calibGroup.visible = !!on;
    if (layerIdx === 6) this.ftGroup.visible = !!on;
    if (layerIdx === 7) this.envHeatRing.visible = !!on && !!this.lastTipWorld;
    if (layerIdx === 8) this.slotGroup.visible = !!on;
    if (layerIdx === 9 && !on) {
      if (this.intentRobot) this.intentRobot.visible = false;
      if (this.intentLine) this.intentLine.visible = false;
    }
  }

  setIntentPreview(d) {
    this.intentAge = performance.now();
    if (!this.layers[9] || !d || d.kind === 'idle') {
      this.intentTarget = null;
      if (this.intentRobot) this.intentRobot.visible = false;
      if (this.intentLine) this.intentLine.visible = false;
      return;
    }
    if (!this.intentLine) {
      const g = new THREE.BufferGeometry();
      g.setAttribute('position', new THREE.BufferAttribute(new Float32Array(32 * 3), 3));
      this.intentLine = new THREE.Line(g, new THREE.LineBasicMaterial({ color: 0xf5a524, transparent: true, opacity: 0.9 }));
      this.intentLine.frustumCulled = false;
      this.ros.add(this.intentLine);
    }
    const path = d.tip_path || [];
    const arr = this.intentLine.geometry.attributes.position.array;
    const n = Math.min(path.length, 32);
    for (let i = 0; i < n; i++) { arr[3 * i] = path[i][0]; arr[3 * i + 1] = path[i][1]; arr[3 * i + 2] = path[i][2]; }
    this.intentLine.geometry.setDrawRange(0, n);
    this.intentLine.geometry.attributes.position.needsUpdate = true;
    this.intentLine.visible = n > 1;
    if (d.kind === 'trajectory' && d.arm_q && d.arm_q.length) {
      this.intentTarget = { names: ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6'], q: d.arm_q[d.arm_q.length - 1] };
    } else {
      this.intentTarget = null;
      if (this.intentRobot) this.intentRobot.visible = false;
    }
  }

  _tickIntentGhost(now) {
    if (!this.intentRobot) return;
    if (!this.intentTarget || !this.layers[9] || now - this.intentAge > 600) {
      this.intentRobot.visible = false;
      if (this.intentLine && now - this.intentAge > 600) this.intentLine.visible = false;
      return;
    }
    this.intentRobot.visible = true;
    const { names, q } = this.intentTarget;
    for (let i = 0; i < names.length; i++) {
      const j = this.intentRobot.joints[names[i]];
      if (!j) continue;
      const cur = Number(j.angle || 0);
      j.setJointValue(cur + (q[i] - cur) * 0.25);
    }
  }

  setEnvRenderParams(mode, pointSize, opacity) {
    if (mode) {
      this.envRenderMode = mode;
      this.envGroup.visible = this.layers[1] && mode !== 'off';
      this.splatPoints.visible = mode === 'splats';
      this.envMesh.visible = mode === 'mesh';
    }
    if (pointSize != null) this.splatMat.uniforms.uPointSize.value = Number(pointSize);
    if (opacity != null) {
      this.splatMat.uniforms.uOpacity.value = Number(opacity);
      this.envMeshMat.opacity = Number(opacity);
    }
  }

  _cleanCloud(pkt, n, cell = 0.012, minConf = 0.2, minNeighbours = 4) {
    const pos = pkt.pos, conf = pkt.conf;
    const key = (x, y, z) => ((x + 1024) * 2048 + (y + 1024)) * 2048 + (z + 1024);
    const ix = new Int32Array(n), iy = new Int32Array(n), iz = new Int32Array(n);
    const counts = new Map();
    for (let i = 0; i < n; i++) {
      if (conf[i] < minConf) { ix[i] = 0x7fffffff; continue; }
      ix[i] = Math.floor(pos[3 * i] / cell); iy[i] = Math.floor(pos[3 * i + 1] / cell); iz[i] = Math.floor(pos[3 * i + 2] / cell);
      const k = key(ix[i], iy[i], iz[i]);
      counts.set(k, (counts.get(k) || 0) + 1);
    }
    let m = 0;
    for (let i = 0; i < n; i++) {
      if (ix[i] === 0x7fffffff) continue;
      let s = 0;
      for (let dx = -1; dx <= 1 && s <= minNeighbours; dx++)
        for (let dy = -1; dy <= 1 && s <= minNeighbours; dy++)
          for (let dz = -1; dz <= 1; dz++) s += counts.get(key(ix[i] + dx, iy[i] + dy, iz[i] + dz)) || 0;
      if (s <= minNeighbours) continue;            // s includes the point itself
      for (let j = 0; j < 3; j++) {
        this._pcPos[3 * m + j] = pos[3 * i + j];
        this._pcCol[3 * m + j] = pkt.col[3 * i + j];
        this._pcNrm[3 * m + j] = pkt.nrm[3 * i + j];
      }
      this._pcConf[m] = conf[i];
      m++;
    }
    this.pcCleanStats = { in: n, out: m };
    return m;
  }

  updatePointCloud(pkt) {
    if (!pkt) return;
    if (!pkt.frameWorld) {
      this.envGroup.matrixAutoUpdate = false;
      this.envGroup.matrix.copy(this.tableMatrix);
    } else {
      this.envGroup.matrixAutoUpdate = true;
      this.envGroup.position.set(0, 0, 0);
      this.envGroup.quaternion.identity();
    }
    let nPts = Math.min(pkt.n | 0, this._maxCloudPts);
    const isMesh = pkt.mode === 'mesh' && pkt.indices && pkt.indices.length > 0 && this.envRenderMode === 'mesh';
    if (nPts > 0 && !isMesh && this.pcCleanup !== false) {
      // Splats only (mesh indices must keep every vertex): drop flying pixels and speckle. A point stays when its
      // fused confidence is not tiny AND enough other points lie within ~1.5 cm (3x3x3 cells of 12 mm).
      nPts = this._cleanCloud(pkt, nPts);
    } else if (nPts > 0) {
      const f3 = nPts * 3;
      this._pcPos.set(pkt.pos.subarray(0, f3), 0);
      this._pcCol.set(pkt.col.subarray(0, f3), 0);
      this._pcNrm.set(pkt.nrm.subarray(0, f3), 0);
      this._pcConf.set(pkt.conf.subarray(0, nPts), 0);
    }
    if (nPts > 0) {
      this._attrPos.needsUpdate = true;
      this._attrCol.needsUpdate = true;
      this._attrNrm.needsUpdate = true;
      this._attrConf.needsUpdate = true;
    }
    if (pkt.mode === 'mesh' && pkt.indices && pkt.indices.length > 0 && this.envRenderMode === 'mesh') {
      const nIdx = Math.min(pkt.indices.length, this._maxMeshIdx);
      this._meshIdx.set(pkt.indices.subarray(0, nIdx), 0);
      this._attrIdx.needsUpdate = true;
      this.envMesh.geometry.setDrawRange(0, nIdx);
      this.envMesh.visible = true;
      this.splatPoints.visible = false;
    } else {
      this.splatGeo.setDrawRange(0, nPts);
      this.splatPoints.visible = this.envRenderMode !== 'off';
      this.envMesh.visible = false;
    }
  }

  setFrustums(frames) {
    this.latestFrustums = frames || {};
    for (const [name, obj] of Object.entries(this.frustumNodes)) {
      const f = this.latestFrustums[name];
      obj.visible = this.layers[5] && !!f;
      if (!f) continue;
      obj.position.set(f.pos[0], f.pos[1], f.pos[2]);
      obj.quaternion.set(f.quat[0], f.quat[1], f.quat[2], f.quat[3]);
      if (name === 'jenga_table') this.tableMatrix.compose(obj.position, obj.quaternion, new THREE.Vector3(1, 1, 1));
    }
  }

  setFTWrench(ft) {
    if (!ft || !this.lastTipWorld || !this.layers[6]) { this.ftArrow.visible = false; return; }
    const f = new THREE.Vector3(ft.fx || 0, ft.fy || 0, ft.fz || 0);
    const mag = f.length();
    if (mag < 0.15) { this.ftArrow.visible = false; return; }
    this.ftArrow.visible = true;
    this.ftArrow.position.set(...this.lastTipWorld);
    this.ftArrow.setDirection(f.clone().normalize());
    this.ftArrow.setLength(Math.min(0.28, 0.03 + mag * 0.025), 0.018, 0.010);
    this.ftArrow.setColor(mag > 8.0 ? 0xf85149 : (mag > 2.0 ? 0xff9f0a : 0x3fb950));
  }

  setBoundaries(bndPayload) {
    while (this.boundaryGroup.children.length) {
      const ch = this.boundaryGroup.children.pop();
      if (ch.geometry) ch.geometry.dispose();
      if (ch.material) ch.material.dispose();
    }
    if (!bndPayload || !bndPayload.objects) return;
    this.boundaryGroup.matrixAutoUpdate = false;
    this.boundaryGroup.matrix.copy(this.tableMatrix);
    for (const obj of bndPayload.objects) {
      const hex = TIER_COLOURS[obj.tier] || 0x2997ff;
      if (obj.footprint_xyz && obj.footprint_xyz.length >= 3) {
        const pts = obj.footprint_xyz.map(p => new THREE.Vector3(p[0], p[1], p[2] + 0.001));
        this.boundaryGroup.add(new THREE.LineLoop(new THREE.BufferGeometry().setFromPoints(pts), new THREE.LineBasicMaterial({ color: hex })));
      }
      if (obj.obb) {
        const o = obj.obb;
        const wire = new THREE.LineSegments(
          new THREE.EdgesGeometry(new THREE.BoxGeometry(o.extent_xyz_m[0], o.extent_xyz_m[1], o.extent_xyz_m[2])),
          new THREE.LineBasicMaterial({ color: hex, transparent: true, opacity: 0.78 })
        );
        wire.position.set(...o.center_xyz_m);
        wire.quaternion.set(...o.quat_xyzw);
        this.boundaryGroup.add(wire);
      }
      if (obj.safety_shells && obj.safety_shells.shell_15mm_xyz) {
        const spts = obj.safety_shells.shell_15mm_xyz.map(p => new THREE.Vector3(p[0], p[1], p[2]));
        this.boundaryGroup.add(new THREE.LineLoop(new THREE.BufferGeometry().setFromPoints(spts), new THREE.LineBasicMaterial({ color: hex, transparent: true, opacity: 0.35 })));
      }
    }
  }

  setDetections(detPayload) {
    this.latestDetections = (detPayload && detPayload.detections) ? detPayload.detections : [];
  }

  getProjectedDetections() {
    if (!this.layers[2] || !this.latestDetections.length) return [];
    const w = this.container.clientWidth, h = this.container.clientHeight;
    const out = [];
    const v = new THREE.Vector3();
    for (const d of this.latestDetections) {
      if (d.class_name === 'robot_gripper') continue;
      v.set(d.xyz_m[0], d.xyz_m[1], d.xyz_m[2] + d.dims_m[2] * 0.65);
      v.applyMatrix4(this.tableMatrix);
      v.applyMatrix4(this.ros.matrixWorld);
      v.project(this.camera);
      if (v.z > 1.0 || v.z < -1.0) continue;
      const semTag = (d.method && d.method.includes('yoloe')) ? ' · YOLOE' : '';
      out.push({
        id: d.det_id,
        label: `${d.class_name} ${(d.confidence * 100).toFixed(0)}%`,
        sub: `${d.material}${semTag} · ${Math.round(d.dims_m[0] * 1000)}×${Math.round(d.dims_m[1] * 1000)} mm`,
        corroborated: !!d.corroborated,
        isHand: d.class_name === 'human_hand',
        x: (v.x * 0.5 + 0.5) * w,
        y: (-v.y * 0.5 + 0.5) * h,
      });
    }
    return out;
  }

  setTargetSlots(slots) {
    while (this.slotGroup.children.length) {
      const ch = this.slotGroup.children.pop();
      if (ch.geometry) ch.geometry.dispose();
      if (ch.material) ch.material.dispose();
    }
    if (!slots || !slots.length) return;
    for (const s of slots) {
      const col = s.aligned ? 0x30d158 : 0x2997ff;
      const [L, W, H] = s.size || [0.075, 0.025, 0.015];
      const m = new THREE.LineSegments(
        new THREE.EdgesGeometry(new THREE.BoxGeometry(L, W, H)),
        new THREE.LineBasicMaterial({ color: col, transparent: true, opacity: s.aligned ? 0.95 : 0.65 })
      );
      m.position.set(s.xyz[0], s.xyz[1], s.xyz[2] + H / 2);
      m.rotation.z = ((s.yaw_deg || 0) * Math.PI) / 180.0;
      this.slotGroup.add(m);
    }
  }

  playGhostTrajectory(traj) {
    if (!this.ghostRobot || !traj || !traj.points || !traj.points.length) return;
    if (this.ghostTimer) clearInterval(this.ghostTimer);
    this.ghostRobot.visible = true;
    let idx = 0;
    const names = traj.joint_names || [], pts = traj.points;
    this.ghostTimer = setInterval(() => {
      if (idx >= pts.length) {
        setTimeout(() => { if (this.ghostRobot) this.ghostRobot.visible = false; }, 1200);
        clearInterval(this.ghostTimer);
        this.ghostTimer = null;
        return;
      }
      const q = pts[idx++];
      for (let i = 0; i < names.length; i++) {
        const j = this.ghostRobot.joints[names[i]];
        if (j) j.setJointValue(q[i]);
      }
    }, 60);
  }

  resize() {
    const w = this.container.clientWidth, h = this.container.clientHeight;
    this.renderer.setSize(w, h);
    this.camera.aspect = (this.stereoSplit ? w / 2 : w) / Math.max(h, 1);
    this.camera.updateProjectionMatrix();
  }

  async loadRobot(url) {
    this.onStatus('loading robot model…');
    const text = await (await fetch(url, { cache: 'no-store' })).text();
    if (!text.trim().startsWith('<')) throw new Error(text);
    const manager = new THREE.LoadingManager();
    const loader = new URDFLoader(manager);
    loader.packages = (pkg) => `${location.origin}/pkg/${pkg}`;
    const robot = loader.parse(text);
    const ghost = loader.parse(text);
    const intent = loader.parse(text);
    manager.onLoad = () => {
      this.meshesLoaded = true;
      const metal = new THREE.MeshStandardMaterial({ color: 0xd7dde5, metalness: 0.35, roughness: 0.45 });
      const dark = new THREE.MeshStandardMaterial({ color: 0x30363d, metalness: 0.2, roughness: 0.6 });
      const ghostMat = new THREE.MeshBasicMaterial({ color: 0x2997ff, transparent: true, opacity: 0.26 });
      const intentMat = new THREE.MeshBasicMaterial({ color: 0xf5a524, transparent: true, opacity: 0.22, depthWrite: false });
      robot.traverse(o => {
        if (o.isMesh) {
          const n = (o.parent && o.parent.name || '').toLowerCase() + (o.name || '').toLowerCase();
          o.material = /finger|knuckle|gripper|ft_sensor|bracket/.test(n) ? dark : metal;
          o.castShadow = true;
          o.receiveShadow = true;
        }
      });
      ghost.traverse(o => { if (o.isMesh) o.material = ghostMat; });
      ghost.visible = false;
      intent.traverse(o => { if (o.isMesh) o.material = intentMat; });
      intent.visible = false;
      this._shadowDirty = true;
      this.onStatus('');
    };
    this.robot = robot;
    this.ghostRobot = ghost;
    this.intentRobot = intent;
    this.ros.add(robot, ghost, intent);
    if (this.pendingJoints) this.setJoints(...this.pendingJoints);
    return robot;
  }

  setJoints(names, positions) {
    if (!this.robot) { this.pendingJoints = [names, positions]; return; }
    for (let i = 0; i < names.length; i++) {
      const j = this.robot.joints[names[i]];
      if (!j) continue;
      if (!(names[i] in this.jointTarget)) { j.setJointValue(positions[i]); this._shadowDirty = true; }
      this.jointTarget[names[i]] = positions[i];
    }
  }

  stepJoints(dt) {
    if (!this.robot) return;
    const k = 1 - Math.exp(-dt / 0.07);
    let moved = false;
    for (const [name, target] of Object.entries(this.jointTarget)) {
      const j = this.robot.joints[name];
      if (!j) continue;
      const now = j.angle !== undefined ? Number(j.angle) : target;
      const diff = Math.abs(target - now);
      if (diff > 1e-4) moved = true;
      const next = diff < 1e-5 ? target : now + (target - now) * k;
      j.setJointValue(next);
    }
    if (moved) this._shadowDirty = true;
  }

  stepObjects(dt) {
    const now = performance.now() / 1000;
    for (const m of this.objects.values()) {
      const a = m.userData.anim;
      if (!a) continue;
      const t = Math.min(1, (now - a.t0) / a.dur);
      let e;
      if (a.fall) {
        const tf = 0.82;
        e = t < tf ? (t / tf) ** 2 : 1 + 0.06 * Math.sin(((t - tf) / (1 - tf)) * Math.PI) * -1;
      } else e = 1 - (1 - t) ** 3;
      m.position.lerpVectors(a.p0, a.p1, e);
      m.quaternion.slerpQuaternions(a.q0, a.q1, Math.min(1, t * 1.4));
      this._shadowDirty = true;
      if (t >= 1) { m.position.copy(a.p1); m.quaternion.copy(a.q1); m.userData.anim = null; }
    }
  }

  animateTo(m, pos, quat, fall) {
    const p1 = new THREE.Vector3(...pos), q1 = new THREE.Quaternion(...quat);
    const a = m.userData.anim;
    if (a && a.p1.distanceTo(p1) < 0.0005) return;
    if (!a && m.position.distanceTo(p1) < 0.0005 && m.quaternion.angleTo(q1) < 0.002) return;
    const h = Math.max(0, m.position.z - p1.z);
    const dur = fall ? Math.max(0.28, Math.sqrt((2 * h) / 9.81) * 1.6 + 0.12) : 0.22;
    m.userData.anim = { p0: m.position.clone(), p1, q0: m.quaternion.clone(), q1, t0: performance.now() / 1000, dur, fall };
  }

  setFingertip(p, envelopeInfo = null) {
    const show = Array.isArray(p);
    this.lastTipWorld = show ? p : null;
    this.tip.visible = this.drop.visible = this.ring.visible = show;
    if (!show) { this.envHeatRing.visible = false; return; }
    this.tip.position.set(p[0], p[1], p[2]);
    const pos = this.drop.geometry.attributes.position;
    pos.setXYZ(0, p[0], p[1], p[2]);
    pos.setXYZ(1, p[0], p[1], this.tableTop + 0.0005);
    pos.needsUpdate = true;
    this.drop.computeLineDistances();
    this.ring.position.set(p[0], p[1], this.tableTop + 0.0008);

    this.envHeatRing.visible = this.layers[7];
    this.envHeatRing.position.set(p[0], p[1], Math.max(this.tableTop + 0.0012, p[2] - 0.005));
    if (envelopeInfo && envelopeInfo.min_clearance_mm != null) {
      const c = envelopeInfo.min_clearance_mm;
      this.envHeatRing.material.color.setHex(c < 10 ? 0xf85149 : (c < 45 ? 0xff9f0a : 0x2997ff));
      const s = c < 45 ? 1.25 : 0.9;
      this.envHeatRing.scale.set(s, s, 1);
    }
  }

  colourFor(o) {
    if (o.held) return { c: COLOURS.held, a: 0.95 };
    const id = o.id;
    if (id === 'table') return { c: COLOURS.table, a: 1 };
    if (id.startsWith('fence')) return { c: COLOURS.fence, a: 0.16 };
    if (id === 'base_plate') return { c: COLOURS.base_plate, a: 1 };
    if (id === 'power_box') return { c: COLOURS.power_box, a: 1 };
    if (id === 'estop_box') return { c: COLOURS.estop_box, a: 1 };
    if (o.colour && o.colour[0] < 0.7 && Math.abs(o.colour[0] - o.colour[1]) < 0.05) return { c: COLOURS.unseen, a: 0.5 };
    if (id.startsWith('wp3') || id.includes('block')) return { c: COLOURS.block, a: 0.95 };
    if (id.startsWith('obj_')) {
      const flat = o.size[2] < 0.03 && Math.min(o.size[0], o.size[1]) > 0.12;
      return flat ? { c: 0x9c7a55, a: 0.92 } : { c: 0x5ac8fa, a: 0.9 };
    }
    return { c: COLOURS.other, a: 1 };
  }

  setObjects(list) {
    const seen = new Set();
    let changed = false;
    for (const o of list) {
      if (o.id === 'safety_floor') continue;
      const key = o.id;
      seen.add(key);
      let m = this.objects.get(key);
      const { c, a } = this.colourFor(o);
      const fresh = !m;
      if (!m) {
        changed = true;
        m = new THREE.Mesh(new THREE.BoxGeometry(1, 1, 1),
          new THREE.MeshStandardMaterial({ roughness: 0.7, metalness: 0.05, transparent: a < 1 }));
        m.castShadow = !o.id.startsWith('fence');
        m.receiveShadow = true;
        if (o.id === 'table') {
          m.add(new THREE.LineSegments(new THREE.EdgesGeometry(m.geometry),
            new THREE.LineBasicMaterial({ color: 0x3ea6ff, transparent: true, opacity: 0.25 })));
        }
        this.ros.add(m);
        this.objects.set(key, m);
      }
      m.visible = !!this.layers[4];
      m.material.color.setHex(c);
      m.material.opacity = a;
      m.material.transparent = a < 1;
      m.material.depthWrite = a >= 0.5;
      m.scale.set(o.size[0], o.size[1], o.size[2]);
      if (o.id === 'table') this.tableTop = o.pos[2] + o.size[2] / 2;

      const link = o.held && o.link && this.robot && this.robot.links ? this.robot.links[o.link] : null;
      if (link) {
        if (m.parent !== link) {
          link.attach(m);
          m.userData.anim = null;
          m.scale.set(o.size[0], o.size[1], o.size[2]);
          changed = true;
        }
        this.animateTo(m, o.local_pos, o.local_quat, false);
        continue;
      }
      if (m.parent !== this.ros) {
        this.ros.attach(m);
        m.userData.releasedAt = performance.now();
        m.userData.anim = null;
        m.scale.set(o.size[0], o.size[1], o.size[2]);
        changed = true;
      }
      if (fresh) {
        m.position.set(o.pos[0], o.pos[1], o.pos[2]);
        m.quaternion.set(o.quat[0], o.quat[1], o.quat[2], o.quat[3]);
      } else {
        const recent = m.userData.releasedAt && performance.now() - m.userData.releasedAt < 2000;
        this.animateTo(m, o.pos, o.quat, recent && m.position.z - o.pos[2] > 0.0005);
      }
    }
    for (const [key, m] of this.objects) {
      if (!seen.has(key)) {
        if (m.parent) m.parent.remove(m);
        m.geometry.dispose(); m.material.dispose(); this.objects.delete(key);
        changed = true;
      }
    }
    if (changed) this._shadowDirty = true;
  }
}

function floorTexture(renderer) {
  const N = 2048, c = document.createElement('canvas');
  c.width = c.height = N;
  const g = c.getContext('2d');
  const cells = 40;
  for (let i = 0; i <= cells; i++) {
    const p = (i / cells) * N;
    const major = i % 4 === 0;
    g.strokeStyle = major ? 'rgba(92,124,160,0.85)' : 'rgba(64,82,104,0.6)';
    g.lineWidth = major ? 5 : 3;
    g.beginPath(); g.moveTo(p, 0); g.lineTo(p, N); g.moveTo(0, p); g.lineTo(N, p); g.stroke();
  }
  g.globalCompositeOperation = 'destination-in';
  const fade = g.createRadialGradient(N / 2, N / 2, N * 0.08, N / 2, N / 2, N * 0.5);
  fade.addColorStop(0, 'rgba(0,0,0,1)');
  fade.addColorStop(1, 'rgba(0,0,0,0)');
  g.fillStyle = fade;
  g.fillRect(0, 0, N, N);
  const t = new THREE.CanvasTexture(c);
  t.colorSpace = THREE.SRGBColorSpace;
  t.anisotropy = renderer.capabilities.getMaxAnisotropy();
  t.generateMipmaps = true;
  t.minFilter = THREE.LinearMipmapLinearFilter;
  return t;
}
