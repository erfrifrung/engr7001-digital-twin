// Live camera views (v7). The GUI server finds the cameras by itself and streams them as MJPEG; the twin's blocks
// are projected into each image (server side, with the camera's calibration and TF) and drawn here as wireframes,
// so you can see at a glance whether the twin matches the real table.
// v8.4: WP3's YOLOE masks arrive as light 16-vertex outlines in the same overlay and are drawn translucent, by class.
const EDGES = [[0, 1], [1, 3], [3, 2], [2, 0], [4, 5], [5, 7], [7, 6], [6, 4], [0, 4], [1, 5], [2, 6], [3, 7]];
const MASK_COLOURS = {
  jenga_block: '#ffb340', wooden_cube: '#d4a373', jenga_tower: '#ff9f0a', checkerboard: '#ffd60a',
  human_hand: '#ff453a', robot_gripper: '#64d2ff', tool: '#bf5af2', box: '#30d158', unknown_obstacle: '#98989d',
};
const MASK_NAMES = {
  jenga_block: 'Jenga block', wooden_cube: 'Wooden cube', jenga_tower: 'Tower', checkerboard: 'Calib board',
  human_hand: 'Hand', robot_gripper: 'Gripper', tool: 'Tool', box: 'Box', unknown_obstacle: 'Unknown',
};

export class CameraPanel {
  constructor(root, { onLog } = {}) {
    this.root = root;
    this.onLog = onLog || (() => {});
    this.cams = [];
    this.current = null;
    this.boxes = true;
    this.masks = true;
    this.open = true;
    this.img = root.querySelector('#cam-img');
    this.canvas = root.querySelector('#cam-ov');
    this.thumbs = root.querySelector('#cam-thumbs');
    this.label = root.querySelector('#cam-label');
    this.empty = root.querySelector('#cam-empty');
    this.overlay = null;
    root.querySelector('#cam-boxes').addEventListener('click', () => this.toggleBoxes());
    root.querySelector('#cam-masks').addEventListener('click', () => this.toggleMasks());
    root.querySelector('#cam-expand').addEventListener('click', () => this.toggleExpand());
    root.querySelector('#cam-close').addEventListener('click', () => { this.userClosed = true; this.setOpen(false); });
    document.getElementById('cam-pill').addEventListener('click', () => this.setOpen(true));
    this.img.addEventListener('load', () => this.draw());
    window.addEventListener('resize', () => this.draw());
    this.refresh();
    setInterval(() => this.refresh(), 3000);
    setInterval(() => this.pollOverlay(), 160);
  }

  async refresh() {
    let data;
    try { data = await (await fetch('/cameras.json', { cache: 'no-store' })).json(); } catch { return; }
    const ids = data.cameras.map((c) => c.id).join(',');
    const changed = ids !== this.cams.map((c) => c.id).join(',');
    this.cams = data.cameras;
    this.encoderMissing = !data.encoder;
    this.empty.classList.toggle('hidden', this.cams.length > 0 && !this.encoderMissing);
    // v7.1: with no cameras, start folded away as a small "Cameras" button; open by itself when they appear
    if (!this.decided) {
      this.decided = true;
      if (!this.cams.length) this.setOpen(false);
    } else if (this.cams.length && !this.wasAny && !this.open && !this.userClosed) this.setOpen(true);
    this.wasAny = this.cams.length > 0;
    if (this.encoderMissing) this.empty.innerHTML = 'Camera views need a JPEG encoder on the PC:<br><code>sudo apt install -y python3-opencv</code>';
    if (changed) {
      this.buildThumbs();
      if (!this.current || !this.cams.some((c) => c.id === this.current)) this.select(this.cams[0] && this.cams[0].id);
      if (this.cams.length) this.onLog(`<b>Cameras</b> ${this.cams.map((c) => c.id).join(', ')}`);
    }
    for (const c of this.cams) {
      const t = this.thumbs.querySelector(`[data-cam="${c.id}"]`);
      if (t) {
        t.classList.toggle('dead', !c.live);
        t.querySelector('em').textContent = c.live ? `${c.fps} fps` : 'no signal';
      }
    }
    const cur = this.cams.find((c) => c.id === this.current);
    if (cur) this.label.textContent = `${pretty(cur.id)} · ${cur.live ? `${cur.fps} fps` : 'no signal'}${cur.calibrated ? '' : ' · not calibrated'}`;
  }

  buildThumbs() {
    this.thumbs.innerHTML = '';
    for (const c of this.cams) {
      const b = document.createElement('button');
      b.dataset.cam = c.id;
      b.innerHTML = `<img alt=""><span>${pretty(c.id)}</span><em></em>`;
      b.addEventListener('click', () => this.select(c.id));
      this.thumbs.appendChild(b);
    }
    this.setStreams();
  }

  select(id) {
    this.current = id || null;
    this.overlay = null;
    this.thumbs.querySelectorAll('button').forEach((b) => b.classList.toggle('on', b.dataset.cam === id));
    this.setStreams();
    this.draw();
  }

  setStreams() {
    // streams only while the window is open: the server stops listening to cameras nobody watches
    const big = this.root.classList.contains('expanded');
    this.img.src = this.open && this.current ? `/stream/${this.current}.mjpg?fps=15&w=${big ? 1280 : 800}&t=${Date.now()}` : '';
    this.thumbs.querySelectorAll('button').forEach((b) => {
      b.querySelector('img').src = this.open ? `/stream/${b.dataset.cam}.mjpg?fps=2&w=220&t=${Date.now()}` : '';
    });
  }

  setOpen(open) {
    this.open = open;
    this.root.classList.toggle('hidden', !open);
    document.getElementById('cam-pill').classList.toggle('hidden', open);
    this.setStreams();
  }

  toggleExpand() {
    this.root.classList.toggle('expanded');
    this.setStreams();
    setTimeout(() => this.draw(), 350);
  }

  toggleBoxes() {
    this.boxes = !this.boxes;
    this.root.querySelector('#cam-boxes').classList.toggle('on', this.boxes);
    this.draw();
  }

  toggleMasks() {
    this.masks = !this.masks;
    this.root.querySelector('#cam-masks').classList.toggle('on', this.masks);
    this.draw();
  }

  async pollOverlay() {
    if (!this.open || !(this.boxes || this.masks) || !this.current || this.busy) return;
    this.busy = true;
    try {
      this.overlay = await (await fetch(`/overlay/${this.current}.json`, { cache: 'no-store' })).json();
    } catch { this.overlay = null; }
    this.busy = false;
    this.draw();
  }

  draw() {
    const cv = this.canvas, img = this.img;
    const r = img.getBoundingClientRect();
    const dpr = window.devicePixelRatio || 1;
    cv.width = Math.round(r.width * dpr);
    cv.height = Math.round(r.height * dpr);
    const g = cv.getContext('2d');
    g.setTransform(dpr, 0, 0, dpr, 0, 0);
    g.clearRect(0, 0, r.width, r.height);
    const o = this.overlay;
    const note = this.root.querySelector('#cam-note');
    note.textContent = this.boxes && o && o.error ? o.error : '';
    if (!o || !img.naturalWidth) return;
    // the image is letterboxed (object-fit: contain): work out where it really is
    const s = Math.min(r.width / img.naturalWidth, r.height / img.naturalHeight);
    const iw = img.naturalWidth * s, ih = img.naturalHeight * s;
    const ox = (r.width - iw) / 2, oy = (r.height - ih) / 2;
    const k = iw / (o.w || img.naturalWidth);             // camera pixels -> screen pixels
    const P = (p) => [ox + p[0] * k, oy + p[1] * k];
    // masks are pure pixel outlines: they need no calibration, so draw them even when the boxes cannot be
    if (this.masks && Array.isArray(o.masks)) drawMasks(g, o.masks, P);
    if (!this.boxes || o.error || !Array.isArray(o.boxes)) return;
    for (const b of o.boxes) {
      const col = b.held ? '#30d158' : '#ff9f0a';
      g.strokeStyle = col;
      g.lineWidth = 1.6;
      g.shadowColor = col;
      g.shadowBlur = 6;
      g.beginPath();
      for (const [a, c] of EDGES) {
        if (!b.pts[a] || !b.pts[c]) continue;
        const [x1, y1] = P(b.pts[a]), [x2, y2] = P(b.pts[c]);
        g.moveTo(x1, y1); g.lineTo(x2, y2);
      }
      g.stroke();
      g.shadowBlur = 0;
      const top = b.pts.filter(Boolean).map(P).reduce((m, p) => (p[1] < m[1] ? p : m), [0, 1e9]);
      if (top[1] < 1e9) {
        const text = niceBlock(b.id) + (b.held ? ' · held' : '');
        g.font = '600 11px Inter Variable, Inter, system-ui, sans-serif';
        const w = g.measureText(text).width + 10;
        g.fillStyle = 'rgba(0,0,0,0.65)';
        g.beginPath(); g.roundRect(top[0] - w / 2, top[1] - 22, w, 17, 6); g.fill();
        g.fillStyle = col;
        g.fillText(text, top[0] - w / 2 + 5, top[1] - 10);
      }
    }
    if (o.tip) {                                          // the fingertip: a blue crosshair
      const [x, y] = P(o.tip);
      g.strokeStyle = '#2997ff'; g.lineWidth = 1.5;
      g.beginPath(); g.arc(x, y, 7, 0, Math.PI * 2);
      g.moveTo(x - 12, y); g.lineTo(x - 4, y); g.moveTo(x + 4, y); g.lineTo(x + 12, y);
      g.moveTo(x, y - 12); g.lineTo(x, y - 4); g.moveTo(x, y + 4); g.lineTo(x, y + 12);
      g.stroke();
    }
  }
}

function drawMasks(g, masks, P) {
  g.save();
  g.lineJoin = 'round';
  g.font = '600 10.5px Inter Variable, Inter, system-ui, sans-serif';
  for (const m of masks) {
    if (!Array.isArray(m.pts) || m.pts.length < 3) continue;
    const col = MASK_COLOURS[m.cls] || MASK_COLOURS.unknown_obstacle;
    const pts = m.pts.map(P);
    g.beginPath();
    g.moveTo(pts[0][0], pts[0][1]);
    for (let i = 1; i < pts.length; i++) g.lineTo(pts[i][0], pts[i][1]);
    g.closePath();
    g.globalAlpha = 0.18; g.fillStyle = col; g.fill();
    g.globalAlpha = 0.9; g.strokeStyle = col; g.lineWidth = 1.4; g.setLineDash([5, 3]); g.stroke();
    g.setLineDash([]);
    // small class tag at the outline's lowest point, so it does not collide with the box labels above
    const low = pts.reduce((a, p) => (p[1] > a[1] ? p : a), pts[0]);
    const text = `${MASK_NAMES[m.cls] || m.cls} ${Math.round((m.conf || 0) * 100)}%`;
    const w = g.measureText(text).width + 8;
    g.globalAlpha = 0.75; g.fillStyle = '#000';
    g.beginPath(); g.roundRect(low[0] - w / 2, low[1] + 4, w, 15, 5); g.fill();
    g.globalAlpha = 1; g.fillStyle = col;
    g.fillText(text, low[0] - w / 2 + 4, low[1] + 15);
  }
  g.restore();
}

function pretty(id) {
  const names = { wrist: 'Wrist', tripod: 'Tripod', third: 'Third', top: 'Top' };
  return names[id] || id.charAt(0).toUpperCase() + id.slice(1);
}
function niceBlock(id) {
  const m = id.match(/(\d+)$/);
  if (id.startsWith('obj_')) return m ? `Object ${m[1]}` : id;
  return m ? `Block ${m[1]}` : id;
}
