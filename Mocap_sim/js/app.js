/* Mocap_sim · 应用逻辑
 * 状态、相机参数卡、共视统计、导入导出与交互。
 */
(function () {
  'use strict';

  const G = window.MocapSim.Geom;
  const R = window.MocapSim.Render;
  const DEG = Math.PI / 180;

  const CAM_COLORS = ['#4f8cff', '#c084fc', '#f59e0b', '#34d399'];
  const LS_KEY = 'mocap_sim_layout_v1';
  const DEFAULT_DISPLAY = {
    frustums: true,
    frustumFill: true,
    common: true,
    heatmap: false,
    workspace: true,
    grid: true,
    labels: true,
    focus: false,
    planHeat: false,
  };

  // ---------------- 小工具 ----------------
  const $ = (sel, root) => (root || document).querySelector(sel);
  const $$ = (sel, root) => Array.from((root || document).querySelectorAll(sel));
  const clamp = (v, lo, hi) => Math.min(hi, Math.max(lo, v));
  const num = (v, def) => (Number.isFinite(Number(v)) ? Number(v) : def);
  const clone = (v) => JSON.parse(JSON.stringify(v));
  const norm360 = (v) => ((v % 360) + 360) % 360;
  const norm180 = (v) => ((v + 180) % 360 + 360) % 360 - 180;

  function comb(n, k) {
    if (k < 0 || k > n) return 0;
    let r = 1;
    for (let i = 1; i <= k; i++) r = r * (n - k + i) / i;
    return r;
  }
  function popcount(mask) {
    let c = 0;
    while (mask) { c += mask & 1; mask >>>= 1; }
    return c;
  }

  function fmtVol(v) {
    if (!Number.isFinite(v)) return '—';
    if (v >= 0.1) return v.toFixed(3) + ' m³';
    return (v * 1000).toFixed(v >= 0.01 ? 1 : 2) + ' L';
  }
  function fmtPct(v) {
    if (!Number.isFinite(v)) return '—';
    return (v * 100).toFixed(v >= 0.1 ? 1 : 2) + '%';
  }
  function fmtM(v) {
    return Number.isFinite(v) ? v.toFixed(2) + ' m' : '—';
  }
  function fmtInput(v, field) {
    if (!Number.isFinite(v)) return '';
    if (/^(fx|fy|cx|cy|W|H|near|far)$/.test(field)) return Math.round(v * 100) / 100;
    if (/^(yaw|pitch|roll|fov)/.test(field)) return Math.round(v * 10) / 10;
    return Math.round(v * 1000) / 1000;
  }
  function stamp() {
    const d = new Date();
    const p = (n) => String(n).padStart(2, '0');
    return `${d.getFullYear()}${p(d.getMonth() + 1)}${p(d.getDate())}_${p(d.getHours())}${p(d.getMinutes())}`;
  }

  // ---------------- 状态 ----------------
  const state = {
    cameras: [],
    workspace: { center: [0, 0, 0.7], size: [3, 3, 1.4] },
    display: Object.assign({}, DEFAULT_DISPLAY),
    planSliceZ: 0.7,
    autoFitted: false,
    selected: 0,
    common: null,
    coverage: null,
    exactCoverage: null,
    perCam: [],
    baselines: [],
    minBaseline: null,
    pairOverlap: [],
    pairAngles: [],
    minAngle: null,
    currentMaxPairDist: 0,
    bestSubset: null,
    warnings: [],
    dirty: true,
    viewDirty: true,
  };

  const orbit = R.createOrbit();
  const plan = { cx: 0, cy: 0, scale: 100 };
  let lastView = null;
  let lastPlanTf = null;

  function aimPose(pos, target, fallbackYaw) {
    const dx = target[0] - pos[0];
    const dy = target[1] - pos[1];
    const dz = target[2] - pos[2];
    const horiz = Math.hypot(dx, dy);
    // 正上方/正下方时 atan2(dy,dx) 对毫米级移动极不稳定：保留当前 yaw
    const yaw = horiz < 0.02
      ? norm360(Number.isFinite(fallbackYaw) ? fallbackYaw : 0)
      : norm360(Math.atan2(dy, dx) / DEG);
    const pitch = clamp(Math.atan2(-dz, horiz) / DEG, -90, 90);
    return { yaw, pitch, roll: 0 };
  }

  function makeCamera(id, pos, target, fx) {
    const p = aimPose(pos, target);
    const f = Number.isFinite(fx) && fx > 0 ? fx : 647;
    return {
      id,
      color: CAM_COLORS[id],
      enabled: true,
      pos: pos.map(Number),
      yaw: p.yaw,
      pitch: p.pitch,
      roll: 0,
      fx: f,
      fy: f,
      cx: 640,
      cy: 360,
      W: 1280,
      H: 720,
      near: 0.1,
      far: 8,
    };
  }

  // 让远平面刚好覆盖工作空间最远角点，避免视锥线框延伸到场景外
  function autoFar(cam) {
    const b = G.workspaceBounds(state.workspace);
    let maxD = 0;
    for (const x of [b.min[0], b.max[0]]) {
      for (const y of [b.min[1], b.max[1]]) {
        for (const z of [b.min[2], b.max[2]]) {
          maxD = Math.max(maxD, G.vDist(cam.pos, [x, y, z]));
        }
      }
    }
    return clamp(maxD * 1.08, 2, 30);
  }

  // 工作空间变大时只增大远平面，避免共视体积被凭空截断
  function growFarToWorkspace() {
    state.cameras.forEach((cam) => { cam.far = Math.max(cam.far, autoFar(cam)); });
    syncAllCards();
  }

  // 四台实机内参并不相同：0/1 fx≈647，2/3 fx≈809（2026-11-26 标定）。
  // 预设直接使用这组内参，避免把 2/3 的视锥画宽约 25%，也保留主点偏移。
  const REAL_INTR = [
    { fx: 646.9086, fy: 647.2427, cx: 674.9121, cy: 373.1725 },
    { fx: 649.7860, fy: 650.3010, cx: 630.4064, cy: 411.0603 },
    { fx: 808.7383, fy: 808.2924, cx: 640.6501, cy: 372.0433 },
    { fx: 808.6426, fy: 809.3130, cx: 644.7867, cy: 380.2570 },
  ];
  const REAL_FX = REAL_INTR.map((k) => k.fx);

  const PRESETS = {
    room: {
      workspace: { center: [0, 0, 0.6], size: [1.6, 1.6, 1.2] },
      cams: [[-1.2, -1.2, 1.8], [1.2, -1.2, 1.8], [1.2, 1.2, 1.8], [-1.2, 1.2, 1.8]],
      fx: REAL_FX,
    },
    table: {
      workspace: { center: [0, 0, 0.3], size: [0.6, 0.6, 0.5] },
      cams: [[-0.55, -0.55, 0.8], [0.55, -0.55, 0.8], [0.55, 0.55, 0.8], [-0.55, 0.55, 0.8]],
      fx: REAL_FX,
    },
    opposite: {
      workspace: { center: [0, 0, 0.7], size: [3, 2, 1.2] },
      cams: [[-2.2, -1.0, 2.0], [-2.2, 1.0, 2.0], [2.2, -1.0, 2.0], [2.2, 1.0, 2.0]],
      fx: REAL_FX,
    },
    wide: {
      workspace: { center: [0, 0, 0.9], size: [4, 4, 1.8] },
      cams: [[-3.3, -3.3, 2.8], [3.3, -3.3, 2.8], [3.3, 3.3, 2.8], [-3.3, 3.3, 2.8]],
      fx: REAL_FX,
    },
  };

  // ---------------- DOM ----------------
  const scene3d = $('#scene3d');
  const planCanvas = $('#plan');
  const cameraList = $('#camera-list');
  const statsBadge = $('#stats-badge');
  const statsBody = $('#stats-body');
  const presetSelect = $('#preset-select');
  const fileInput = $('#file-input');
  const helpDialog = $('#help-dialog');

  // ---------------- 相机卡 ----------------
  function cameraCardHtml(cam) {
    return `
      <div class="cam-card" data-cam="${cam.id}">
        <div class="cam-head" data-role="select">
          <span class="cam-dot" style="background:${cam.color};color:${cam.color}"></span>
          <span class="cam-name">CAM ${cam.id + 1}</span>
          <span class="cam-badge" data-role="badge">参与共视</span>
          <span class="spacer"></span>
          <label class="chk" title="是否参与共视计算"><input type="checkbox" data-role="enabled" checked>参与</label>
        </div>
        <div class="cam-body">
          <div class="field-grid pos-grid">
            <label>X m<input type="number" data-field="px" step="0.01"></label>
            <label>Y m<input type="number" data-field="py" step="0.01"></label>
            <label>Z m<input type="number" data-field="pz" step="0.01"></label>
          </div>
          <div class="slider-row">
            <span class="slabel">高度 Z</span>
            <input type="range" data-field="pzRange" min="0" max="12" step="0.01">
            <input type="number" data-field="pz" step="0.01">
          </div>
          <div class="slider-row">
            <span class="slabel">Yaw</span>
            <input type="range" data-field="yawRange" min="0" max="360" step="0.1">
            <input type="number" data-field="yaw" step="0.1">
          </div>
          <div class="slider-row">
            <span class="slabel">Pitch</span>
            <input type="range" data-field="pitchRange" min="-90" max="90" step="0.1">
            <input type="number" data-field="pitch" step="0.1">
          </div>
          <div class="slider-row">
            <span class="slabel">Roll</span>
            <input type="range" data-field="rollRange" min="-180" max="180" step="0.1">
            <input type="number" data-field="roll" step="0.1">
          </div>
          <div class="slider-row">
            <span class="slabel">水平 FOV</span>
            <input type="range" data-field="fovRange" min="5" max="179" step="0.1">
            <input type="number" data-field="fov" step="0.1">
          </div>
          <div class="cam-actions">
            <button class="btn small ghost" data-role="aim">瞄准中心</button>
            <button class="btn small ghost" data-role="focus">聚焦</button>
          </div>
          <details class="adv">
            <summary>高级：内参 / 裁剪</summary>
            <div class="field-grid">
              <label>fx px<input type="number" data-field="fx" step="1"></label>
              <label>fy px<input type="number" data-field="fy" step="1"></label>
              <label>cx px<input type="number" data-field="cx" step="1"></label>
              <label>cy px<input type="number" data-field="cy" step="1"></label>
              <label>宽 px<input type="number" data-field="W" step="1"></label>
              <label>高 px<input type="number" data-field="H" step="1"></label>
              <label>近平面 m<input type="number" data-field="near" step="0.01"></label>
              <label>远平面 m<input type="number" data-field="far" step="0.1"></label>
            </div>
            <div class="cam-actions">
              <button class="btn small ghost" data-role="center-pp">主点居中</button>
            </div>
          </details>
        </div>
      </div>`;
  }

  function buildCameraCards() {
    cameraList.innerHTML = state.cameras.map(cameraCardHtml).join('');
    state.cameras.forEach((c) => syncCard(c.id));
  }

  function syncCard(id) {
    const cam = state.cameras[id];
    const card = cameraList.querySelector(`.cam-card[data-cam="${id}"]`);
    if (!cam || !card) return;
    card.classList.toggle('selected', state.selected === id);
    card.classList.toggle('disabled', !cam.enabled);
    const badge = card.querySelector('[data-role="badge"]');
    if (badge) badge.textContent = cam.enabled ? '参与共视' : '未参与';
    const chk = card.querySelector('[data-role="enabled"]');
    if (chk) chk.checked = cam.enabled;

    const fov = G.imageBounds(cam).hFov;
    const vals = {
      px: cam.pos[0], py: cam.pos[1], pz: cam.pos[2], pzRange: cam.pos[2],
      yaw: cam.yaw, yawRange: cam.yaw,
      pitch: cam.pitch, pitchRange: cam.pitch,
      roll: cam.roll, rollRange: cam.roll,
      fov, fovRange: fov,
      fx: cam.fx, fy: cam.fy, cx: cam.cx, cy: cam.cy,
      W: cam.W, H: cam.H, near: cam.near, far: cam.far,
    };
    card.querySelectorAll('[data-field]').forEach((inp) => {
      const key = inp.dataset.field;
      if (!(key in vals)) return;
      if (document.activeElement === inp) return;
      inp.value = fmtInput(vals[key], key);
    });
  }

  function syncAllCards() {
    state.cameras.forEach((c) => syncCard(c.id));
  }

  function selectCamera(id, scroll) {
    if (!(id >= 0 && id < state.cameras.length)) return;
    state.selected = id;
    syncAllCards();
    if (scroll && window.innerWidth > 920) {
      const card = cameraList.querySelector(`.cam-card[data-cam="${id}"]`);
      if (card) card.scrollIntoView({ block: 'nearest', behavior: 'smooth' });
    }
    state.viewDirty = true;
    requestDraw();
    saveDebounced();
  }

  // 给定非对称主点，数值反解“真实水平总视场”对应的 fx
  function fxForHFov(cam, hFovDeg) {
    const target = clamp(hFovDeg, 5, 179) * DEG;
    const W = cam.W, cx = cam.cx;
    if (!(W > 0) || !(cx > 0 && cx < W)) {
      return (W / 2) / Math.tan(target / 2);
    }
    let lo = 0.1, hi = 1e7;
    for (let i = 0; i < 60; i++) {
      const mid = (lo + hi) / 2;
      const fov = Math.atan(cx / mid) + Math.atan((W - cx) / mid);
      if (fov > target) lo = mid; else hi = mid;
    }
    return (lo + hi) / 2;
  }

  function setFov(cam, hFovDeg) {
    const h = clamp(hFovDeg, 5, 179);
    const ratio = cam.fx > 0 && cam.fy > 0 ? clamp(cam.fy / cam.fx, 0.2, 5) : 1;
    cam.fx = fxForHFov(cam, h);
    cam.fy = cam.fx * ratio;
  }

  function aimCamera(id) {
    const cam = state.cameras[id];
    const p = aimPose(cam.pos, state.workspace.center, cam.yaw);
    cam.yaw = p.yaw;
    cam.pitch = p.pitch;
    cam.roll = 0;
    state.autoFitted = false;
    syncCard(id);
    state.dirty = true;
    saveDebounced();
    requestDraw();
  }

  function aimAll() {
    state.cameras.forEach((cam) => {
      const p = aimPose(cam.pos, state.workspace.center, cam.yaw);
      cam.yaw = p.yaw;
      cam.pitch = p.pitch;
      cam.roll = 0;
    });
    state.autoFitted = false;
    syncAllCards();
    state.dirty = true;
    saveDebounced();
    requestDraw();
  }

  function onCameraInput(e) {
    const input = e.target;
    const card = input.closest('.cam-card');
    if (!card) return;
    const id = Number(card.dataset.cam);
    const cam = state.cameras[id];
    if (!cam) return;

    if (input.dataset.role === 'enabled') {
      cam.enabled = input.checked;
      state.autoFitted = false;
      state.dirty = true;
      syncCard(id);
      saveDebounced();
      requestDraw();
      return;
    }

    const field = input.dataset.field;
    if (!field) return;
    const v = parseFloat(input.value);
    if (!Number.isFinite(v)) return;
    state.autoFitted = false;

    switch (field) {
      case 'px': cam.pos[0] = clamp(v, -50, 50); break;
      case 'py': cam.pos[1] = clamp(v, -50, 50); break;
      case 'pz': case 'pzRange': cam.pos[2] = clamp(v, 0, 30); break;
      case 'yaw': cam.yaw = norm360(v); break;
      case 'yawRange': cam.yaw = clamp(v, 0, 360); break;
      case 'pitch': cam.pitch = clamp(v, -90, 90); break;
      case 'pitchRange': cam.pitch = clamp(v, -90, 90); break;
      case 'roll': cam.roll = norm180(v); break;
      case 'rollRange': cam.roll = clamp(v, -180, 180); break;
      case 'fov': case 'fovRange': setFov(cam, v); break;
      case 'fx': cam.fx = clamp(v, 1, 20000); break;
      case 'fy': cam.fy = clamp(v, 1, 20000); break;
      case 'cx': cam.cx = v; break;
      case 'cy': cam.cy = v; break;
      case 'W': cam.W = clamp(Math.round(v), 2, 10000); break;
      case 'H': cam.H = clamp(Math.round(v), 2, 10000); break;
      case 'near': cam.near = clamp(v, 0.001, Math.max(0.001, cam.far - 0.001)); break;
      case 'far': cam.far = clamp(v, cam.near + 0.001, 1000); break;
      default: return;
    }

    syncCard(id);
    state.dirty = true;
    saveDebounced();
    requestDraw();
  }

  cameraList.addEventListener('input', onCameraInput);
  cameraList.addEventListener('change', (e) => {
    if (e.target && e.target.dataset && e.target.dataset.role === 'enabled') onCameraInput(e);
  });
  // 数字输入被 clamp 后，失焦时把输入框同步为真实状态值
  cameraList.addEventListener('focusout', (e) => {
    const card = e.target.closest('.cam-card');
    if (!card) return;
    const id = Number(card.dataset.cam);
    setTimeout(() => syncCard(id), 0);
  });
  // input 事件已覆盖复选框；change 仅作为旧浏览器兜底，重复赋值是幂等的。

  cameraList.addEventListener('click', (e) => {
    const card = e.target.closest('.cam-card');
    if (!card) return;
    const id = Number(card.dataset.cam);
    if (e.target.closest('[data-role="aim"]')) { aimCamera(id); return; }
    if (e.target.closest('[data-role="focus"]')) {
      state.display.focus = true;
      syncDisplayInputs();
      selectCamera(id);
      state.viewDirty = true;
      requestDraw();
      saveDebounced();
      return;
    }
    if (e.target.closest('[data-role="center-pp"]')) {
      const cam = state.cameras[id];
      cam.cx = cam.W / 2;
      cam.cy = cam.H / 2;
      syncCard(id);
      state.dirty = true;
      saveDebounced();
      requestDraw();
      return;
    }
    if (e.target.closest('.cam-head') && !e.target.closest('input,label,button')) {
      selectCamera(id);
    }
  });

  // ---------------- 工作空间 ----------------
  function syncSliceInput() {
    const b = G.workspaceBounds(state.workspace);
    const el = $('#plan-slice');
    const lab = $('#slice-val');
    if (!el) return;
    const lo = b.min[2], hi = b.max[2];
    state.planSliceZ = clamp(state.planSliceZ, lo, hi);
    el.min = lo.toFixed(2);
    el.max = hi.toFixed(2);
    el.step = Math.max(0.01, (hi - lo) / 200).toFixed(3);
    if (document.activeElement !== el) el.value = state.planSliceZ.toFixed(3);
    if (lab) lab.textContent = state.planSliceZ.toFixed(2) + ' m';
  }

  function syncWorkspaceInputs() {
    const c = state.workspace.center;
    const s = state.workspace.size;
    const set = (id, v) => { const el = $('#' + id); if (el && document.activeElement !== el) el.value = fmtInput(v, id); };
    set('ws-cx', c[0]); set('ws-cy', c[1]); set('ws-cz', c[2]);
    set('ws-sx', s[0]); set('ws-sy', s[1]); set('ws-sz', s[2]);
    syncSliceInput();
  }

  function bindWorkspaceInputs() {
    const centerMap = { 'ws-cx': 0, 'ws-cy': 1, 'ws-cz': 2 };
    const sizeMap = { 'ws-sx': 0, 'ws-sy': 1, 'ws-sz': 2 };
    Object.keys(centerMap).forEach((id) => {
      $('#' + id).addEventListener('input', (e) => {
        const v = parseFloat(e.target.value);
        if (!Number.isFinite(v)) return;
        const idx = centerMap[id];
        state.workspace.center[idx] = v;
        if (idx === 2) {
          const minZ = state.workspace.size[2] / 2;
          if (state.workspace.center[2] < minZ) state.workspace.center[2] = minZ;
        }
        state.autoFitted = false;
        growFarToWorkspace();
        syncWorkspaceInputs();
        state.dirty = true;
        saveDebounced();
        requestDraw();
      });
    });
    Object.keys(sizeMap).forEach((id) => {
      $('#' + id).addEventListener('input', (e) => {
        const v = parseFloat(e.target.value);
        if (!Number.isFinite(v)) return;
        const idx = sizeMap[id];
        state.workspace.size[idx] = clamp(v, 0.05, 100);
        if (idx === 2 && state.workspace.center[2] - state.workspace.size[2] / 2 < 0) {
          state.workspace.center[2] = state.workspace.size[2] / 2;
        }
        state.autoFitted = false;
        growFarToWorkspace();
        syncWorkspaceInputs();
        state.dirty = true;
        saveDebounced();
        requestDraw();
      });
    });
    ['ws-cx', 'ws-cy', 'ws-cz', 'ws-sx', 'ws-sy', 'ws-sz'].forEach((id) => {
      $('#' + id).addEventListener('focusout', () => setTimeout(syncWorkspaceInputs, 0));
    });
  }

  function setWorkspaceFromBounds(b, quiet) {
    const pad = 0.10;
    const center = [
      (b.min[0] + b.max[0]) / 2,
      (b.min[1] + b.max[1]) / 2,
      (b.min[2] + b.max[2]) / 2,
    ];
    const size = [
      clamp((b.max[0] - b.min[0]) * (1 + pad), 0.2, 20),
      clamp((b.max[1] - b.min[1]) * (1 + pad), 0.2, 20),
      clamp((b.max[2] - b.min[2]) * (1 + pad), 0.2, 20),
    ];
    // 地面固定 z=0，工作空间不向下越过地面
    if (center[2] - size[2] / 2 < 0) center[2] = size[2] / 2;
    state.workspace = { center, size };
    state.autoFitted = true;
    growFarToWorkspace();
    syncWorkspaceInputs();
    state.dirty = true;
    state.viewDirty = true;
    fitViews();
    requestDraw();
    if (!quiet) toast('工作空间已适配到当前共视区域包围盒');
    saveDebounced();
  }

  function bigWorkspaceBox() {
    let min = [Infinity, Infinity, Infinity];
    let max = [-Infinity, -Infinity, -Infinity];
    const add = (p) => {
      for (let i = 0; i < 3; i++) { min[i] = Math.min(min[i], p[i]); max[i] = Math.max(max[i], p[i]); }
    };
    const wb = G.workspaceBounds(state.workspace);
    add(wb.min); add(wb.max);
    state.cameras.forEach((c) => add(c.pos));
    const span = Math.max(4, max[0] - min[0], max[1] - min[1], max[2] - min[2]) + 4;
    const cx = (min[0] + max[0]) / 2;
    const cy = (min[1] + max[1]) / 2;
    const zMax = Math.max(4, max[2] + 3);
    return {
      center: [cx, cy, zMax / 2],
      size: [span, span, zMax],
    };
  }

  function fitWorkspaceToCommon(quiet) {
    const enabled = state.cameras.filter((c) => c.enabled);
    if (!enabled.length) { toast('没有参与共视的相机', true); return; }
    // 用大探针盒求真实共视包围盒；当前工作空间只作兜底，避免每次点击都膨胀 10%
    let c = G.intersectFrustums(enabled, bigWorkspaceBox());
    if (c.empty) c = G.intersectFrustums(enabled, state.workspace);
    if (c.empty || !c.bounds) { toast('当前布局没有可用的共视区域', true); return; }
    setWorkspaceFromBounds(c.bounds, quiet);
  }

  // ---------------- 显示开关 ----------------
  const DISPLAY_IDS = {
    frustums: 'disp-frustums',
    frustumFill: 'disp-frustumFill',
    common: 'disp-common',
    heatmap: 'disp-heatmap',
    workspace: 'disp-workspace',
    grid: 'disp-grid',
    labels: 'disp-labels',
    focus: 'disp-focus',
    planHeat: 'disp-planHeat',
  };

  function syncDisplayInputs() {
    Object.entries(DISPLAY_IDS).forEach(([key, id]) => {
      const el = $('#' + id);
      if (el) el.checked = !!state.display[key];
    });
  }

  function bindDisplayInputs() {
    Object.entries(DISPLAY_IDS).forEach(([key, id]) => {
      $('#' + id).addEventListener('change', (e) => {
        state.display[key] = e.target.checked;
        state.viewDirty = true;
        saveDebounced();
        requestDraw();
      });
    });
  }

  // ---------------- 计算 ----------------
  function recompute() {
    const enabled = state.cameras.filter((c) => c.enabled);
    const common = enabled.length
      ? G.intersectFrustums(enabled, state.workspace)
      : { faces: [], volume: 0, bounds: null, centroid: [0, 0, 0], verts: [], faceInfo: [], empty: true };
    // 体素只用于 3D 热力/俯视切片；精确覆盖由 15 子集容斥给出。
    // 6000 个体素在保持可读性的同时，把 3D 热力绘制控制在 ~8 ms。
    const coverage = G.voxelCoverage(enabled, state.workspace, 6000);

    const perCam = state.cameras.map((cam) => {
      const fv = G.frustumVolumeInWorkspace(cam, state.workspace);
      const q = G.projectToCamera(cam, state.workspace.center);
      const centerVisible = G.pointInFrustum(cam, state.workspace.center);
      let depthMin = null, depthMax = null;
      if (!common.empty) {
        for (const v of common.verts) {
          const p = G.projectToCamera(cam, v);
          if (!p) continue;
          depthMin = depthMin === null ? p.z : Math.min(depthMin, p.z);
          depthMax = depthMax === null ? p.z : Math.max(depthMax, p.z);
        }
      }
      return {
        volume: fv.volume,
        centerVisible,
        centerDepth: q ? q.z : null,
        dist: G.vDist(cam.pos, state.workspace.center),
        depthMin,
        depthMax,
      };
    });

    // 边际贡献：去掉该相机后共视体积损失多少
    perCam.forEach((s, i) => {
      const cam = state.cameras[i];
      if (!cam.enabled) { s.marginal = null; return; }
      const without = enabled.filter((c) => c.id !== cam.id);
      const w = without.length ? G.intersectFrustums(without, state.workspace) : { volume: 0 };
      s.marginal = Math.max(0, common.volume - w.volume);
    });

    const baselines = [];
    const pairOverlap = [];
    for (let i = 0; i < state.cameras.length; i++) {
      for (let j = i + 1; j < state.cameras.length; j++) {
        baselines.push({ i, j, d: G.vDist(state.cameras[i].pos, state.cameras[j].pos) });
        const inter = G.intersectFrustums([state.cameras[i], state.cameras[j]], state.workspace);
        pairOverlap.push({ i, j, volume: inter.volume });
      }
    }
    const enabledBaselines = baselines.filter((b) => state.cameras[b.i].enabled && state.cameras[b.j].enabled);
    const minBaseline = enabledBaselines.length ? Math.min(...enabledBaselines.map((b) => b.d)) : null;
    const wsVol = Math.abs(state.workspace.size[0] * state.workspace.size[1] * state.workspace.size[2]);

    // 当前参与相机的最大间距：用于判断“导入的是标定簇”是否仍然成立
    let currentMaxPairDist = 0;
    for (let i = 0; i < enabled.length; i++) {
      for (let j = i + 1; j < enabled.length; j++) {
        currentMaxPairDist = Math.max(currentMaxPairDist, G.vDist(enabled[i].pos, enabled[j].pos));
      }
    }

    // 交会角：两台相机到工作空间中心的视线夹角，直接决定深度精度
    const pairAngles = [];
    for (let i = 0; i < enabled.length; i++) {
      for (let j = i + 1; j < enabled.length; j++) {
        const vi = G.vSub(state.workspace.center, enabled[i].pos);
        const vj = G.vSub(state.workspace.center, enabled[j].pos);
        const denom = G.vLen(vi) * G.vLen(vj);
        if (!(denom > 1e-9)) continue;
        const angle = Math.acos(clamp(G.vDot(vi, vj) / denom, -1, 1)) * 180 / Math.PI;
        pairAngles.push({ i: enabled[i].id, j: enabled[j].id, angle });
      }
    }
    const minAngle = pairAngles.length ? Math.min(...pairAngles.map((p) => p.angle)) : null;

    // 精确 ≥k 覆盖：对 15 个非空子集求交集体积，再用二项反演
    const n = enabled.length;
    const subsetVolumes = new Array(1 << n).fill(0);
    const B = new Array(n + 1).fill(0);
    for (let mask = 1; mask < (1 << n); mask++) {
      const subset = enabled.filter((_, k) => mask & (1 << k));
      const inter = G.intersectFrustums(subset, state.workspace);
      const vol = inter.empty ? 0 : inter.volume;
      subsetVolumes[mask] = vol;
      B[subset.length] += vol;
    }
    const U = new Array(n + 1).fill(0);
    for (let k = 1; k <= n; k++) {
      let s = 0;
      for (let j = k; j <= n; j++) {
        s += ((j - k) % 2 === 0 ? 1 : -1) * comb(j - 1, k - 1) * B[j];
      }
      U[k] = s;
    }
    let prevU = wsVol;
    for (let k = 1; k <= n; k++) {
      U[k] = clamp(U[k], 0, prevU);
      prevU = U[k];
    }
    // 每台相机的“独占体积”：只被它看到的体积（容斥）
    const unique = new Array(state.cameras.length).fill(null);
    enabled.forEach((cam, idx) => {
      let s = 0;
      for (let mask = 1; mask < (1 << n); mask++) {
        if (!(mask & (1 << idx))) continue;
        s += (popcount(mask) % 2 === 1 ? 1 : -1) * subsetVolumes[mask];
      }
      unique[cam.id] = clamp(s, 0, perCam[cam.id].volume || 0);
    });
    perCam.forEach((s, i) => { s.unique = unique[i]; });

    let bestSubset = null;
    if (common.empty && n) {
      for (let mask = 1; mask < (1 << n); mask++) {
        if (!(subsetVolumes[mask] > 1e-9)) continue;
        const bits = popcount(mask);
        if (!bestSubset || bits > bestSubset.ids.length
          || (bits === bestSubset.ids.length && subsetVolumes[mask] > bestSubset.volume)) {
          const ids = enabled.filter((_, k) => mask & (1 << k)).map((c) => c.id);
          bestSubset = { ids, volume: subsetVolumes[mask] };
        }
      }
    }
    const exactCoverage = {
      U, B, unique, subsetVolumes,
      atLeastPct: U.map((v) => (wsVol > 0 ? v / wsVol : 0)),
    };

    state.common = common;
    state.coverage = coverage;
    state.exactCoverage = exactCoverage;
    state.perCam = perCam;
    state.baselines = baselines;
    state.pairOverlap = pairOverlap;
    state.pairAngles = pairAngles;
    state.minAngle = minAngle;
    state.currentMaxPairDist = currentMaxPairDist;
    state.bestSubset = bestSubset;
    state.minBaseline = minBaseline;
    state.warnings = buildWarnings(enabled, common, wsVol, perCam, enabledBaselines);
    state.wsVol = wsVol;
  }

  function buildWarnings(enabled, common, wsVol, perCam, baselines) {
    const out = [];
    const wb = G.workspaceBounds(state.workspace);
    if (!enabled.length) {
      out.push({ level: 'bad', text: '没有相机参与共视：至少启用一台相机。' });
      return out;
    }
    if (common.empty) {
      out.push({ level: 'bad', text: '共视区域为空：检查相机朝向、视场角或工作空间位置。' });
      if (state.bestSubset) {
        out.push({
          level: 'warn',
          text: `最大非空共视子集：CAM ${state.bestSubset.ids.map((i) => i + 1).join(' / ')}，体积 ${fmtVol(state.bestSubset.volume)}（${fmtPct(wsVol > 0 ? state.bestSubset.volume / wsVol : 0)}）。`,
        });
      }
    } else if (wsVol > 0 && common.volume / wsVol < 0.01) {
      out.push({ level: 'warn', text: `共视区域仅占工作空间 ${fmtPct(common.volume / wsVol)}，小于 1%。` });
    } else {
      // 共视区域是否被工作空间边界截断
      const wb2 = G.workspaceBounds(state.workspace);
      const eps = 1e-3;
      const touchXY = [0, 1].some((k) => Math.abs(common.bounds.min[k] - wb2.min[k]) < eps
        || Math.abs(common.bounds.max[k] - wb2.max[k]) < eps);
      const touchTop = Math.abs(common.bounds.max[2] - wb2.max[2]) < eps;
      if (!state.autoFitted && (touchXY || touchTop) && common.volume / wsVol < 0.8) {
        out.push({ level: 'warn', text: '共视区域被工作空间边界明显截断，实际共视可能更大；扩大工作空间可查看完整范围。' });
      }
      // 限制最大的相机
      let maxM = { i: -1, m: 0 };
      perCam.forEach((s, i) => {
        if (s.marginal !== null && s.marginal > maxM.m) maxM = { i, m: s.marginal };
      });
      if (maxM.i >= 0 && maxM.m > Math.max(1e-4, common.volume * 0.15)) {
        out.push({ level: 'warn', text: `CAM ${maxM.i + 1} 是主要限制：移除后共视体积可增加 ${fmtVol(maxM.m)}。` });
      }
    }

    if (state.importInfo) {
      if (state.importInfo.source === 'calibration' && state.currentMaxPairDist > 0
        && state.currentMaxPairDist < 0.5) {
        out.push({
          level: 'warn',
          text: `当前仍是标定簇：相机最大间距仅 ${state.currentMaxPairDist.toFixed(2)} m，不是部署布局；请调整机位或套用预设。`,
        });
      }
      if (state.importInfo.orientationConfirmed === false) {
        out.push({ level: 'bad', text: '导入外参方向未确认（orientation_confirmed=false），布局可能整体或逐台旋转 180°。' });
      }
    }

    state.cameras.forEach((cam, i) => {
      if (!cam.enabled) return;
      const s = perCam[i];
      if (!(cam.far > cam.near)) {
        out.push({ level: 'bad', text: `CAM ${i + 1} 的远平面不大于近平面。` });
      }
      if (s.centerDepth === null) {
        out.push({ level: 'warn', text: `CAM ${i + 1} 的光轴背向工作空间中心。` });
      } else if (s.centerDepth < cam.near) {
        out.push({ level: 'warn', text: `CAM ${i + 1} 到工作空间中心比近平面更近（${s.centerDepth.toFixed(2)} m）。` });
      } else if (s.centerDepth > cam.far) {
        out.push({ level: 'warn', text: `CAM ${i + 1} 到工作空间中心超出远平面（${s.centerDepth.toFixed(2)} m）。` });
      } else if (!s.centerVisible) {
        out.push({ level: 'warn', text: `CAM ${i + 1} 看不到工作空间中心：检查 yaw / pitch 或 FOV。` });
      }
      const inside = cam.pos[0] >= wb.min[0] && cam.pos[0] <= wb.max[0]
        && cam.pos[1] >= wb.min[1] && cam.pos[1] <= wb.max[1]
        && cam.pos[2] >= wb.min[2] && cam.pos[2] <= wb.max[2];
      if (inside) out.push({ level: 'warn', text: `CAM ${i + 1} 位于工作空间内部，可能遮挡视线。` });
      if (cam.pos[2] < 0.2) out.push({ level: 'warn', text: `CAM ${i + 1} 高度仅 ${cam.pos[2].toFixed(2)} m。` });
      if (!(cam.fx > 0) || !(cam.fy > 0)) {
        out.push({ level: 'bad', text: `CAM ${i + 1} 的焦距无效。` });
      } else {
        const hf = G.imageBounds(cam).hFov;
        if (hf > 150 || hf < 8) out.push({ level: 'warn', text: `CAM ${i + 1} 水平视场 ${hf.toFixed(0)}° 异常，检查焦距。` });
      }
      if (Math.abs(cam.pitch) > 89) {
        out.push({ level: 'warn', text: `CAM ${i + 1} 接近垂直俯视（pitch ${cam.pitch.toFixed(1)}°），yaw/roll 耦合，建议轻微倾斜。` });
      }
    });

    const minB = baselines.length ? Math.min(...baselines.map((b) => b.d)) : null;
    if (minB !== null && minB < 0.3) {
      out.push({ level: 'warn', text: `最小基线仅 ${(minB * 100).toFixed(0)} cm，三角化深度精度会明显下降。` });
    }
    if (minB !== null && minB < 0.05) {
      out.push({ level: 'bad', text: '存在几乎重合的相机，基线接近 0。' });
    }
    if (state.minAngle !== null && state.minAngle < 10 && state.pairAngles.length) {
      const worst = state.pairAngles.reduce((a, b) => (b.angle < a.angle ? b : a));
      out.push({
        level: 'warn',
        text: `最小交会角仅 ${worst.angle.toFixed(1)}°（CAM ${worst.i + 1}–${worst.j + 1}），三角化深度精度会明显下降。`,
      });
    }
    return out;
  }

  function metricRow(k, v) {
    return `<div class="metric-row"><span class="k">${k}</span><span class="v">${v}</span></div>`;
  }

  function updateStats() {
    const enabled = state.cameras.filter((c) => c.enabled);
    const common = state.common;
    const cov = state.coverage;
    const wsVol = state.wsVol || 1;
    const ratio = wsVol > 0 ? common.volume / wsVol : 0;
    const badge = statsBadge;
    const hasBad = state.warnings.some((w) => w.level === 'bad');
    const hasWarn = state.warnings.some((w) => w.level === 'warn');
    let badgeClass = 'ok', badgeText = '正常';
    if (!enabled.length) { badgeClass = 'bad'; badgeText = '无相机'; }
    else if (common.empty) { badgeClass = 'bad'; badgeText = '无共视'; }
    else if (hasBad) { badgeClass = 'bad'; badgeText = '异常'; }
    else if (ratio < 0.01) { badgeClass = 'warn'; badgeText = '过小'; }
    else if (hasWarn) { badgeClass = 'warn'; badgeText = '注意'; }
    badge.className = 'badge ' + badgeClass;
    badge.textContent = badgeText;

    let h = '';
    h += `<div class="metric-big">${fmtVol(common.volume)}</div>`;
    h += `<div class="metric-sub">共视区域 · 占工作空间 ${fmtPct(ratio)} · ${enabled.length} 台参与</div>`;
    if (state.importInfo && state.importInfo.source === 'calibration'
      && state.currentMaxPairDist > 0 && state.currentMaxPairDist < 0.5) {
      h += `<div class="import-banner">当前仍是<strong>标定簇</strong>（相机最大间距 ${state.currentMaxPairDist.toFixed(2)} m），不是部署布局。请调整机位或套用预设。</div>`;
    }
    if (state.importInfo && state.importInfo.orientationConfirmed === false) {
      h += '<div class="import-banner bad">导入外参方向未确认（orientation_confirmed=false），布局可能旋转 180°。</div>';
    }

    h += '<div class="stats-section">';
    if (common.bounds) {
      const d = [
        common.bounds.max[0] - common.bounds.min[0],
        common.bounds.max[1] - common.bounds.min[1],
        common.bounds.max[2] - common.bounds.min[2],
      ];
      h += metricRow('共视包围盒', `${d[0].toFixed(2)} × ${d[1].toFixed(2)} × ${d[2].toFixed(2)} m`);
    } else {
      h += metricRow('共视包围盒', '—');
    }
    h += metricRow('工作空间', `${state.workspace.size.map((v) => v.toFixed(2)).join(' × ')} m`);
    h += metricRow('工作空间体积', fmtVol(wsVol));
    h += metricRow('最小基线（参与）', state.minBaseline === null ? '—' : `${state.minBaseline.toFixed(2)} m`);
    h += metricRow('最小交会角（参与）', state.minAngle === null ? '—' : `${state.minAngle.toFixed(1)}°`);
    h += '</div>';

    if (enabled.length) {
      const ex = state.exactCoverage;
      h += '<div class="stats-section"><h3>工作空间覆盖率（精确体积）</h3><div class="cover-bars">';
      for (let k = 1; k <= enabled.length; k++) {
        const pct = ex ? (ex.atLeastPct[k] || 0) : (cov ? (cov.atLeastPct[k] || 0) : 0);
        const label = k === enabled.length ? `全部 ${k} 台` : `≥${k} 台`;
        h += `<div class="cover-bar"><span class="lab">${label}</span><div class="track"><div class="fill" style="width:${(pct * 100).toFixed(1)}%"></div></div><span class="pct">${fmtPct(pct)}</span></div>`;
      }
      h += '</div></div>';
    }

    h += '<div class="stats-section"><h3>各相机</h3>';
    state.cameras.forEach((cam, i) => {
      const s = state.perCam[i] || {};
      const depth = s.depthMin !== null && s.depthMin !== undefined
        ? `${s.depthMin.toFixed(2)}–${s.depthMax.toFixed(2)} m` : '—';
      const marginal = cam.enabled && s.marginal !== null && s.marginal !== undefined
        ? ` · 边际 <b>+${fmtVol(s.marginal)}</b>` : '';
      const unique = cam.enabled && s.unique !== null && s.unique !== undefined
        ? ` · 独占 <b>${fmtVol(s.unique)}</b>` : '';
      h += `<div class="cam-stat"><span class="dot" style="background:${cam.color}"></span><span class="name">CAM ${i + 1}</span><span class="detail">距中心 <b>${(s.dist || 0).toFixed(2)} m</b> · 共视深度 <b>${depth}</b><br>视锥内 <b>${fmtVol(s.volume || 0)}</b>${unique} · 中心 <b>${s.centerVisible ? '可见' : '不可见'}</b>${marginal}${cam.enabled ? '' : ' · 未参与'}</span></div>`;
    });
    h += '</div>';

    h += '<div class="stats-section"><h3>部署提示</h3><div class="warn-list">';
    if (!state.warnings.length) {
      h += '<div class="warn-item ok"><span class="ico">✓</span><span>未发现明显问题。</span></div>';
    } else {
      state.warnings.forEach((w) => {
        h += `<div class="warn-item ${w.level}"><span class="ico">${w.level === 'bad' ? '!' : '·'}</span><span>${w.text}</span></div>`;
      });
    }
    h += '</div></div>';

    h += '<details class="adv"><summary>相机基线矩阵（m，全部相机）</summary><table class="baseline-table"><tr><th></th>';
    for (let j = 0; j < state.cameras.length; j++) h += `<th>CAM ${j + 1}</th>`;
    h += '</tr>';
    for (let i = 0; i < state.cameras.length; i++) {
      h += `<tr><th>CAM ${i + 1}</th>`;
      for (let j = 0; j < state.cameras.length; j++) {
        if (i === j) h += '<td>—</td>';
        else {
          const b = state.baselines.find((x) => (x.i === i && x.j === j) || (x.i === j && x.j === i));
          h += `<td>${b ? b.d.toFixed(2) : '—'}</td>`;
        }
      }
      h += '</tr>';
    }
    h += '</table></details>';

    h += '<details class="adv"><summary>相机对共视 / 基线 / 交会角（参与）</summary><table class="baseline-table"><tr><th>相机对</th><th>共视体积</th><th>基线</th><th>交会角</th></tr>';
    let pairRows = 0;
    state.pairOverlap.forEach((p) => {
      if (!state.cameras[p.i].enabled || !state.cameras[p.j].enabled) return;
      const b = state.baselines.find((x) => x.i === p.i && x.j === p.j);
      const a = state.pairAngles.find((x) => (x.i === p.i && x.j === p.j) || (x.i === p.j && x.j === p.i));
      h += `<tr><th>CAM ${p.i + 1} – ${p.j + 1}</th><td>${fmtVol(p.volume)}</td><td>${b ? b.d.toFixed(2) + ' m' : '—'}</td><td>${a ? a.angle.toFixed(1) + '°' : '—'}</td></tr>`;
      pairRows++;
    });
    if (!pairRows) h += '<tr><td colspan="4">没有两台以上参与共视的相机</td></tr>';
    h += '</table></details>';

    // 重建统计面板时保留 <details> 展开状态和滚动位置，避免拖滑杆时表格被关闭/跳顶
    const statsEl = $('#stats');
    const openMap = {};
    statsBody.querySelectorAll('details').forEach((d) => {
      const s = d.querySelector('summary');
      const key = s ? s.textContent : '';
      if (key) openMap[key] = d.open;
    });
    const scrollTop = statsEl ? statsEl.scrollTop : 0;
    statsBody.innerHTML = h;
    statsBody.querySelectorAll('details').forEach((d) => {
      const s = d.querySelector('summary');
      const key = s ? s.textContent : '';
      if (key && openMap[key]) d.open = true;
    });
    if (statsEl) statsEl.scrollTop = scrollTop;
  }

  // ---------------- 画布 ----------------
  const canvasSizes = new WeakMap();

  function measureCanvas(canvas) {
    const rect = canvas.getBoundingClientRect();
    const size = { w: rect.width, h: rect.height };
    canvasSizes.set(canvas, size);
    return size;
  }

  function canvasSize(canvas) {
    return canvasSizes.get(canvas) || measureCanvas(canvas);
  }

  function measureAllCanvases() {
    measureCanvas(scene3d);
    measureCanvas(planCanvas);
  }

  function fitCanvas(canvas) {
    const size = canvasSize(canvas);
    if (size.w < 2 || size.h < 2) return null;
    // 限制 backing store 像素数，4K/高 DPR 下避免填充率骤降
    const maxPixels = 3.2e6;
    const dpr = Math.min(
      window.devicePixelRatio || 1,
      2,
      Math.sqrt(maxPixels / Math.max(1, size.w * size.h)),
    );
    const w = Math.round(size.w * dpr);
    const h = Math.round(size.h * dpr);
    if (canvas.width !== w || canvas.height !== h) {
      canvas.width = w;
      canvas.height = h;
    }
    const ctx = canvas.getContext('2d');
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    return { ctx, W: size.w, H: size.h, dpr };
  }

  function gridParams() {
    const wb = G.workspaceBounds(state.workspace);
    const c = state.workspace.center;
    let r = Math.hypot(
      (wb.max[0] - wb.min[0]) / 2,
      (wb.max[1] - wb.min[1]) / 2,
      (wb.max[2] - wb.min[2]) / 2,
    );
    const cams = state.cameras.filter((c) => c.enabled);
    (cams.length ? cams : state.cameras).forEach((cam) => {
      r = Math.max(r, Math.hypot(cam.pos[0] - c[0], cam.pos[1] - c[1], cam.pos[2] - c[2]));
    });
    r = clamp(r * 1.35, 2, 24);
    return { extent: r, step: r <= 3 ? 0.25 : r <= 8 ? 0.5 : 1 };
  }

  function drawAll() {
    const a = fitCanvas(scene3d);
    if (a) {
      const gp = gridParams();
      lastView = R.drawScene3D(a.ctx, a.W, a.H, orbit, {
        cameras: state.cameras,
        workspace: state.workspace,
        common: state.common,
        coverage: state.coverage,
        selected: state.selected,
        display: state.display,
        gridExtent: gp.extent,
        gridStep: gp.step,
      });
    }
    const b = fitCanvas(planCanvas);
    if (b) {
      lastPlanTf = R.drawPlanView(b.ctx, b.W, b.H, plan, {
        cameras: state.cameras,
        workspace: state.workspace,
        common: state.common,
        coverage: state.coverage,
        planSliceZ: state.planSliceZ,
        selected: state.selected,
        display: state.display,
      });
    }
  }

  let rafPending = false;
  function requestDraw() {
    if (rafPending) return;
    rafPending = true;
    requestAnimationFrame(() => {
      rafPending = false;
      if (state.dirty) {
        recompute();
        updateStats();
        state.dirty = false;
      }
      drawAll();
      state.viewDirty = false;
    });
  }

  function scenePlanPoints() {
    const wb = G.workspaceBounds(state.workspace);
    const pts = [];
    for (const x of [wb.min[0], wb.max[0]]) {
      for (const y of [wb.min[1], wb.max[1]]) pts.push([x, y]);
    }
    const cams = state.cameras.filter((c) => c.enabled);
    (cams.length ? cams : state.cameras).forEach((cam) => pts.push([cam.pos[0], cam.pos[1]]));
    return pts;
  }

  function fitPlanToScene() {
    const size = canvasSize(planCanvas);
    R.fitPlan(plan, size.w || 320, size.h || 280, scenePlanPoints());
    state.viewDirty = true;
  }

  function fitViews() {
    const wb = G.workspaceBounds(state.workspace);
    const pts = [];
    for (const x of [wb.min[0], wb.max[0]]) {
      for (const y of [wb.min[1], wb.max[1]]) {
        for (const z of [wb.min[2], wb.max[2]]) pts.push([x, y, z]);
      }
    }
    const cams = state.cameras.filter((c) => c.enabled);
    (cams.length ? cams : state.cameras).forEach((cam) => pts.push(cam.pos));
    R.fitOrbit(orbit, pts, state.workspace.center);
    fitPlanToScene();
    state.viewDirty = true;
    requestDraw();
  }

  // ---------------- 3D 交互 ----------------
  let drag3 = null;
  scene3d.addEventListener('pointerdown', (e) => {
    scene3d.setPointerCapture(e.pointerId);
    drag3 = { mode: e.button === 2 ? 'pan' : 'orbit', x: e.clientX, y: e.clientY, moved: 0 };
    scene3d.classList.add('dragging');
  });
  scene3d.addEventListener('pointermove', (e) => {
    if (!drag3) return;
    const dx = e.clientX - drag3.x;
    const dy = e.clientY - drag3.y;
    drag3.moved += Math.abs(dx) + Math.abs(dy);
    if (drag3.mode === 'orbit') R.orbitBy(orbit, dx, dy);
    else if (lastView) R.panBy(orbit, lastView, dx, dy);
    drag3.x = e.clientX;
    drag3.y = e.clientY;
    state.viewDirty = true;
    requestDraw();
  });
  function end3(e) {
    if (!drag3) return;
    const moved = drag3.moved;
    drag3 = null;
    scene3d.classList.remove('dragging');
    if (moved < 5 && e.button === 0) pickCamera3D(e);
  }
  scene3d.addEventListener('pointerup', end3);
  scene3d.addEventListener('pointercancel', () => { drag3 = null; scene3d.classList.remove('dragging'); });
  scene3d.addEventListener('contextmenu', (e) => e.preventDefault());
  scene3d.addEventListener('wheel', (e) => {
    e.preventDefault();
    R.zoomBy(orbit, e.deltaY);
    state.viewDirty = true;
    requestDraw();
  }, { passive: false });

  function pickCamera3D(e) {
    if (!lastView) return;
    const rect = scene3d.getBoundingClientRect();
    const mx = e.clientX - rect.left;
    const my = e.clientY - rect.top;
    let best = null, bd = 22;
    state.cameras.forEach((cam) => {
      const q = lastView.project(cam.pos);
      if (!q) return;
      const d = Math.hypot(q.x - mx, q.y - my);
      if (d < bd) { bd = d; best = cam.id; }
    });
    if (best !== null) selectCamera(best, true);
  }

  // ---------------- 俯视图交互 ----------------
  let dragPlan = null;
  planCanvas.addEventListener('pointerdown', (e) => {
    if (!lastPlanTf) return;
    const rect = planCanvas.getBoundingClientRect();
    const mx = e.clientX - rect.left;
    const my = e.clientY - rect.top;
    let hit = null, bd = 18;
    state.cameras.forEach((cam) => {
      const p = lastPlanTf.toScreen(cam.pos[0], cam.pos[1]);
      const d = Math.hypot(p.x - mx, p.y - my);
      if (d < bd) { bd = d; hit = cam.id; }
    });
    planCanvas.setPointerCapture(e.pointerId);
    if (hit !== null && e.button === 0) {
      selectCamera(hit, true);
      dragPlan = { mode: 'cam', id: hit, x: e.clientX, y: e.clientY, moved: 0 };
    } else {
      plan.userAdjusted = true;
      dragPlan = { mode: 'pan', x: e.clientX, y: e.clientY };
    }
  });
  planCanvas.addEventListener('pointermove', (e) => {
    if (!dragPlan) return;
    if (dragPlan.mode === 'cam') {
      if (!lastPlanTf) return;
      dragPlan.moved += Math.abs(e.clientX - dragPlan.x) + Math.abs(e.clientY - dragPlan.y);
      dragPlan.x = e.clientX;
      dragPlan.y = e.clientY;
      if (dragPlan.moved < 4) return; // 单击/手抖不改位置
      const rect = planCanvas.getBoundingClientRect();
      const mx = e.clientX - rect.left;
      const my = e.clientY - rect.top;
      const w = lastPlanTf.toWorld(mx, my);
      const cam = state.cameras[dragPlan.id];
      cam.pos[0] = clamp(w.x, -50, 50);
      cam.pos[1] = clamp(w.y, -50, 50);
      state.autoFitted = false;
      syncCard(dragPlan.id);
      state.dirty = true;
      saveDebounced();
      requestDraw();
    } else {
      const dx = e.clientX - dragPlan.x;
      const dy = e.clientY - dragPlan.y;
      plan.cx -= dx / plan.scale;
      plan.cy += dy / plan.scale;
      dragPlan.x = e.clientX;
      dragPlan.y = e.clientY;
      state.viewDirty = true;
      requestDraw();
    }
  });
  function endPlan() { dragPlan = null; }
  planCanvas.addEventListener('pointerup', endPlan);
  planCanvas.addEventListener('pointercancel', endPlan);
  planCanvas.addEventListener('contextmenu', (e) => e.preventDefault());
  planCanvas.addEventListener('wheel', (e) => {
    e.preventDefault();
    if (!lastPlanTf) return;
    const rect = planCanvas.getBoundingClientRect();
    const mx = e.clientX - rect.left;
    const my = e.clientY - rect.top;
    const before = lastPlanTf.toWorld(mx, my);
    plan.userAdjusted = true;
    plan.scale = clamp(plan.scale * Math.exp(-e.deltaY * 0.0012), 1, 800);
    const tf2 = R.planTransform(plan, rect.width, rect.height);
    const after = tf2.toWorld(mx, my);
    plan.cx += before.x - after.x;
    plan.cy += before.y - after.y;
    state.viewDirty = true;
    requestDraw();
  }, { passive: false });

  // ---------------- 导入 / 导出 / 持久化 ----------------
  function exportData() {
    return {
      schema: 'mocap-sim/layout',
      version: 1,
      app: 'Mocap_sim',
      created: new Date().toISOString(),
      workspace: { center: state.workspace.center.slice(), size: state.workspace.size.slice() },
      display: Object.assign({}, state.display),
      planSliceZ: state.planSliceZ,
      autoFitted: state.autoFitted,
      importInfo: state.importInfo,
      selected: state.selected,
      cameras: state.cameras.map((c) => ({
        id: c.id,
        enabled: c.enabled,
        pos: c.pos.slice(),
        yaw: c.yaw,
        pitch: c.pitch,
        roll: c.roll,
        fx: c.fx,
        fy: c.fy,
        cx: c.cx,
        cy: c.cy,
        W: c.W,
        H: c.H,
        near: c.near,
        far: c.far,
      })),
    };
  }

  let saveTimer = null;
  function saveDebounced() {
    clearTimeout(saveTimer);
    saveTimer = setTimeout(() => {
      try { localStorage.setItem(LS_KEY, JSON.stringify(exportData())); } catch (err) { /* 忽略隐私模式失败 */ }
    }, 350);
  }

  function saveNow() {
    try { localStorage.setItem(LS_KEY, JSON.stringify(exportData())); } catch (err) { /* ignore */ }
  }

  function loadSaved() {
    try {
      const raw = localStorage.getItem(LS_KEY);
      return raw ? JSON.parse(raw) : null;
    } catch (err) { return null; }
  }

  function sanitizeCamera(c, i) {
    const base = makeCamera(i, [0, 0, 1], [0, 0, 0], 647);
    if (!c || typeof c !== 'object') { base.enabled = false; return base; }
    if (!Array.isArray(c.pos) || c.pos.length !== 3) { base.enabled = false; return base; }
    const pos = c.pos.map((v) => clamp(Number(v), -100, 100));
    if (!pos.every(Number.isFinite)) { base.enabled = false; return base; }
    return {
      id: i,
      color: CAM_COLORS[i],
      enabled: c.enabled !== false,
      pos,
      yaw: norm360(num(c.yaw, base.yaw)),
      pitch: clamp(num(c.pitch, base.pitch), -90, 90),
      roll: norm180(num(c.roll, 0)),
      fx: clamp(num(c.fx, base.fx), 1, 20000),
      fy: clamp(num(c.fy, base.fy), 1, 20000),
      cx: clamp(num(c.cx, base.cx), -10000, 10000),
      cy: clamp(num(c.cy, base.cy), -10000, 10000),
      W: clamp(Math.round(num(c.W, base.W)), 2, 10000),
      H: clamp(Math.round(num(c.H, base.H)), 2, 10000),
      near: clamp(num(c.near, base.near), 0.001, 100),
      far: clamp(num(c.far, base.far), 0.002, 1000),
    };
  }

  function applyLayout(obj, opts) {
    if (!obj || typeof obj !== 'object') return;
    opts = opts || {};
    if (obj.workspace && Array.isArray(obj.workspace.center) && obj.workspace.center.length === 3
      && Array.isArray(obj.workspace.size) && obj.workspace.size.length === 3) {
      const c = obj.workspace.center.map(Number);
      const s = obj.workspace.size.map(Number);
      if (c.every(Number.isFinite) && s.every(Number.isFinite)) {
        const size = s.map((v) => clamp(Math.abs(v), 0.05, 100));
        if (c[2] - size[2] / 2 < 0) c[2] = size[2] / 2;
        state.workspace = { center: c, size };
      }
    }
    if (Array.isArray(obj.cameras) && obj.cameras.length) {
      const cams = obj.cameras.slice(0, 4).map((c, i) => sanitizeCamera(c, i));
      while (cams.length < 4) {
        // 布局里未提供的槽位默认不参与，避免凭空多出相机
        const spare = makeCamera(cams.length, [0, 0, 1], state.workspace.center, 647);
        spare.enabled = false;
        cams.push(spare);
      }
      state.cameras = cams;
    }
    if (obj.display && typeof obj.display === 'object') {
      Object.keys(DEFAULT_DISPLAY).forEach((k) => {
        if (typeof obj.display[k] === 'boolean') state.display[k] = obj.display[k];
      });
    }
    if (Number.isFinite(Number(obj.planSliceZ))) state.planSliceZ = Number(obj.planSliceZ);
    state.importInfo = obj.importInfo && typeof obj.importInfo === 'object' ? obj.importInfo : null;
    state.selected = Number.isInteger(obj.selected) && obj.selected >= 0 && obj.selected < state.cameras.length
      ? obj.selected : 0;
    state.autoFitted = obj.autoFitted === true;
    buildCameraCards();
    syncWorkspaceInputs();
    syncDisplayInputs();
    fitViews();
    state.dirty = true;
    state.viewDirty = true;
    requestDraw();
    if (opts.save !== false) saveDebounced();
    if (opts.preset && presetSelect) presetSelect.value = opts.preset;
    if (!opts.preset && presetSelect) presetSelect.value = 'custom';
  }

  function applyPreset(key, opts) {
    opts = opts || {};
    const p = PRESETS[key];
    if (!p) return;
    state.workspace = clone(p.workspace);
    state.cameras = p.cams.map((pos, i) => makeCamera(
      i, pos, p.workspace.center,
      Array.isArray(p.fx) ? p.fx[i] : p.fx,
    ));
    state.cameras.forEach((cam, i) => {
      const k = REAL_INTR[i];
      cam.fx = k.fx;
      cam.fy = k.fy;
      cam.cx = k.cx;
      cam.cy = k.cy;
      cam.W = 1280;
      cam.H = 720;
      cam.far = autoFar(cam);
    });
    state.selected = 0;
    state.planSliceZ = p.workspace.center[2];
    state.importInfo = null;
    state.autoFitted = false;
    buildCameraCards();
    syncWorkspaceInputs();
    syncDisplayInputs();
    fitViews();
    state.dirty = true;
    state.viewDirty = true;
    requestDraw();
    if (presetSelect) presetSelect.value = key;
    if (opts.save !== false) saveDebounced();
  }

  function applyIntrinsics(intr) {
    let n = 0;
    Object.entries(intr).forEach(([k, v]) => {
      const id = Number(k);
      if (!(id >= 0 && id < state.cameras.length)) return;
      const cam = state.cameras[id];
      cam.fx = clamp(num(v.fx, cam.fx), 1, 20000);
      cam.fy = clamp(num(v.fy, cam.fy), 1, 20000);
      cam.cx = num(v.cx, cam.cx);
      cam.cy = num(v.cy, cam.cy);
      cam.W = clamp(Math.round(num(v.W, cam.W)), 2, 10000);
      cam.H = clamp(Math.round(num(v.H, cam.H)), 2, 10000);
      n++;
    });
    return n;
  }

  function applyExtrinsics(extr) {
    let n = 0;
    const importedIds = [];
    Object.entries(extr.cameras).forEach(([k, v]) => {
      const id = Number(k);
      if (!(id >= 0 && id < state.cameras.length)) return;
      const cam = state.cameras[id];
      if (Array.isArray(v.pos) && v.pos.length === 3 && v.pos.every(Number.isFinite)) {
        cam.pos = v.pos.slice();
      }
      cam.yaw = norm360(num(v.yaw, cam.yaw));
      cam.pitch = clamp(num(v.pitch, cam.pitch), -90, 90);
      cam.roll = norm180(num(v.roll, cam.roll));
      cam.far = autoFar(cam);
      cam.enabled = true;
      importedIds.push(id);
      n++;
    });

    // 导入的是一套 rig：未出现在文件里的相机不参与共视，避免预设机位混入
    if (importedIds.length) {
      state.cameras.forEach((cam) => { cam.enabled = importedIds.includes(cam.id); });
      if (!importedIds.includes(state.selected)) state.selected = importedIds[0];
    }
    const imported = importedIds.map((id) => state.cameras[id]);
    let maxPairDist = 0;
    for (let i = 0; i < imported.length; i++) {
      for (let j = i + 1; j < imported.length; j++) {
        maxPairDist = Math.max(maxPairDist, G.vDist(imported[i].pos, imported[j].pos));
      }
    }
    state.importInfo = {
      source: 'calibration',
      files: [],
      method: extr.method || '',
      orientationConfirmed: extr.orientationConfirmed,
      floorZ: extr.floorZ,
      flip180: extr.flip180,
      flipCam: extr.flipCam,
      maxPairDist,
      cluster: imported.length >= 2 && maxPairDist < 0.5,
      importedIds,
    };
    return n;
  }

  async function importFiles(files) {
    let intr = null, extr = null, layout = null;
    const errors = [];
    for (const file of files) {
      try {
        const text = await file.text();
        const obj = JSON.parse(text);
        if (obj && obj.schema === 'mocap-sim/layout') {
          if (Number(obj.version) !== 1) {
            errors.push(`${file.name}: 不支持的布局版本 ${obj.version}`);
            continue;
          }
          if (Array.isArray(obj.cameras) && obj.cameras.some((c) => !c || typeof c !== 'object')) {
            errors.push(`${file.name}: cameras 数组包含无效元素`);
            continue;
          }
          layout = obj;
          continue;
        }
        if (obj && obj.workspace && Array.isArray(obj.cameras)) {
          if (obj.cameras.some((c) => !c || typeof c !== 'object')) {
            errors.push(`${file.name}: cameras 数组包含无效元素`);
            continue;
          }
          errors.push(`${file.name}: 缺少 mocap-sim/layout schema，按兼容布局导入`);
          layout = obj;
          continue;
        }
        const i = G.parseIntrinsicsJson(obj);
        const e = G.parseExtrinsicsJson(obj);
        if (i) intr = i;
        if (e) extr = e;
        if (!i && !e) errors.push(`${file.name}: 不是可识别的内参 / 外参 / 部署 JSON`);
      } catch (err) {
        errors.push(`${file.name}: ${err.message}`);
      }
    }

    if (!layout && !intr && !extr) {
      toast(errors.length ? errors.join('；') : '没有可导入的数据', true);
      return;
    }

    // 导入是“全有或全无”：先快照，任何异常都恢复，避免 workspace 已改、相机没改的半状态
    const snapshot = {
      workspace: clone(state.workspace),
      cameras: clone(state.cameras),
      display: Object.assign({}, state.display),
      selected: state.selected,
      importInfo: state.importInfo ? clone(state.importInfo) : null,
      autoFitted: state.autoFitted,
      planSliceZ: state.planSliceZ,
    };
    let ni = 0, ne = 0, workspaceFitted = false;
    try {
      if (layout) {
        applyLayout(layout, { save: false });
        // 布局文件里的相机已经是最终位姿；若同时选了标定文件，继续覆盖
      }
      if (intr) ni = applyIntrinsics(intr);
      if (extr) ne = applyExtrinsics(extr);
      if (state.importInfo) state.importInfo.files = files.map((f) => f.name);

    buildCameraCards();
    syncWorkspaceInputs();
    syncDisplayInputs();
    state.dirty = true;
    state.viewDirty = true;

    // 导入外参后把工作空间一次性适配到“大范围共视区域”，
    // 让用户先看到标定场景的真实共视范围，而不是默认部署盒。
    if (ne) {
      const enabled = state.cameras.filter((c) => c.enabled);
      const c1 = G.intersectFrustums(enabled, bigWorkspaceBox());
      if (!c1.empty && c1.bounds) {
        setWorkspaceFromBounds(c1.bounds, true);
        state.cameras.forEach((cam) => { cam.far = autoFar(cam); });
        workspaceFitted = true;
      }
    }

    fitViews();
    requestDraw();
    saveNow();
    if (presetSelect) presetSelect.value = 'custom';
    } catch (err) {
      state.workspace = snapshot.workspace;
      state.cameras = snapshot.cameras;
      state.display = snapshot.display;
      state.selected = snapshot.selected;
      state.importInfo = snapshot.importInfo;
      state.autoFitted = snapshot.autoFitted;
      state.planSliceZ = snapshot.planSliceZ;
      buildCameraCards();
      syncWorkspaceInputs();
      syncDisplayInputs();
      state.dirty = true;
      state.viewDirty = true;
      requestDraw();
      toast('导入失败：' + (err && err.message ? err.message : String(err)), true);
      console.error('[Mocap_sim] 导入失败:', err);
      return;
    }

    const bits = [];
    if (ni) bits.push(`内参 ${ni} 台`);
    if (ne) bits.push(`外参 ${ne} 台`);
    if (ne && !ni) bits.push('未导入内参，沿用当前内参');
    if (ne && ne < state.cameras.length) bits.push(`未导入的 ${state.cameras.length - ne} 台已设为不参与`);
    if (layout) bits.push('部署布局');
    if (workspaceFitted) bits.push('工作空间已按共视区域适配');
    const warn = extr && extr.warnings && extr.warnings.length ? `（${extr.warnings.join('；')}）` : '';
    const errNote = errors.length
      ? `；${errors.slice(0, 2).join('；')}${errors.length > 2 ? '…' : ''}`
      : '';
    toast(`已导入：${bits.join(' · ')}${warn}${errNote}`, errors.length > 0);
    if (errors.length) console.warn('[Mocap_sim] 导入提示:', errors);
  }

  function exportLayout() {
    const data = exportData();
    const blob = new Blob([JSON.stringify(data, null, 2)], { type: 'application/json' });
    const a = document.createElement('a');
    a.href = URL.createObjectURL(blob);
    a.download = `mocap_sim_layout_${stamp()}.json`;
    document.body.appendChild(a);
    a.click();
    a.remove();
    setTimeout(() => URL.revokeObjectURL(a.href), 1500);
    toast('部署 JSON 已导出');
  }

  // ---------------- 提示 ----------------
  let toastTimer = null;
  function toast(msg, bad) {
    const el = $('#toast');
    if (!el) return;
    el.textContent = msg;
    el.classList.toggle('bad', !!bad);
    el.classList.add('show');
    clearTimeout(toastTimer);
    toastTimer = setTimeout(() => el.classList.remove('show'), bad ? 6000 : 3600);
  }

  // ---------------- 绑定 ----------------
  function bindStatic() {
    bindWorkspaceInputs();
    bindDisplayInputs();
    const slice = $('#plan-slice');
    if (slice) {
      slice.addEventListener('input', (e) => {
        const v = parseFloat(e.target.value);
        if (!Number.isFinite(v)) return;
        state.planSliceZ = v;
        const lab = $('#slice-val');
        if (lab) lab.textContent = v.toFixed(2) + ' m';
        state.viewDirty = true;
        saveDebounced();
        requestDraw();
      });
    }

    $('#btn-aim-all').addEventListener('click', aimAll);
    $('#btn-fit-workspace').addEventListener('click', () => fitWorkspaceToCommon(false));
    $('#btn-fit-plan').addEventListener('click', () => {
      fitPlanToScene();
      requestDraw();
    });

    presetSelect.addEventListener('change', () => applyPreset(presetSelect.value));
    $('#btn-import').addEventListener('click', () => fileInput.click());
    fileInput.addEventListener('change', async () => {
      const files = Array.from(fileInput.files || []);
      fileInput.value = '';
      if (files.length) await importFiles(files);
    });
    $('#btn-export').addEventListener('click', exportLayout);
    $('#btn-reset').addEventListener('click', () => {
      try { localStorage.removeItem(LS_KEY); } catch (err) { /* ignore */ }
      state.display = Object.assign({}, DEFAULT_DISPLAY);
      state.planSliceZ = 0.7;
      applyPreset('room', { save: false });
      toast('已恢复默认布局与显示设置');
    });
    $('#btn-help').addEventListener('click', () => helpDialog.showModal());
    $('#btn-help-close').addEventListener('click', () => helpDialog.close());
    helpDialog.addEventListener('click', (e) => {
      if (e.target === helpDialog) helpDialog.close();
    });

    window.addEventListener('keydown', (e) => {
      if (helpDialog.open) return;
      if (e.target && /^(INPUT|SELECT|TEXTAREA)$/.test(e.target.tagName)) return;
      if (e.key >= '1' && e.key <= '4') selectCamera(Number(e.key) - 1, true);
      else if (e.key === 'r' || e.key === 'R') fitViews();
    });

    const onResize = () => {
      measureAllCanvases();
      if (!plan.userAdjusted) fitPlanToScene();
      state.viewDirty = true;
      requestDraw();
    };
    const ro = new ResizeObserver(onResize);
    ro.observe($('#viewport'));
    ro.observe(planCanvas);
    window.addEventListener('resize', onResize);
    window.addEventListener('beforeunload', saveNow);
  }

  // ---------------- 启动 ----------------
  function init() {
    bindStatic();
    measureAllCanvases();
    const saved = loadSaved();
    if (saved && saved.schema === 'mocap-sim/layout' && Number(saved.version) === 1) {
      applyLayout(saved, { save: false });
      if (presetSelect) presetSelect.value = 'custom';
    } else {
      applyPreset('room', { save: false });
    }
    // 首次布局完成后按实际画布尺寸再适配一次
    requestAnimationFrame(() => {
      fitViews();
      state.dirty = true;
      requestDraw();
    });
  }

  init();

  // 调试/自动化入口：不参与 UI，但便于控制台检查与无头测试
  window.MocapSimApp = {
    state, orbit, plan,
    fitViews, requestDraw, recompute, drawAll,
    applyPreset, applyLayout, exportData,
  };
})();
