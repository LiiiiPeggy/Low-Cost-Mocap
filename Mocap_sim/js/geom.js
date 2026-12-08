/* Mocap_sim · 几何核心
 *
 * 世界系约定（与仓库标定一致）：
 *   X 向右、Y 向前、Z 向上，右手系，单位米，地面 z = 0。
 * 相机系约定（OpenCV）：
 *   x 向右、y 向下、z 沿光轴向前；世界点 X_world = R_wc @ X_cam + C。
 *
 * 本文件不依赖浏览器或第三方库，浏览器下挂到 MocapSim.Geom，
 * Node 下通过 module.exports 导出，便于 selftest.js 直接测试。
 */
(function (root, factory) {
  if (typeof module === 'object' && module.exports) module.exports = factory();
  else {
    root.MocapSim = root.MocapSim || {};
    root.MocapSim.Geom = factory();
  }
})(typeof globalThis !== 'undefined' ? globalThis : this, function () {
  'use strict';

  const EPS = 1e-9;
  const RAD = Math.PI / 180;
  const DEG = 180 / Math.PI;

  // ---------- 向量 ----------
  const vAdd = (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
  const vSub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
  const vMul = (a, s) => [a[0] * s, a[1] * s, a[2] * s];
  const vDot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
  const vCross = (a, b) => [
    a[1] * b[2] - a[2] * b[1],
    a[2] * b[0] - a[0] * b[2],
    a[0] * b[1] - a[1] * b[0],
  ];
  const vLen = (a) => Math.hypot(a[0], a[1], a[2]);
  const vNorm = (a) => {
    const n = vLen(a);
    return n > EPS ? [a[0] / n, a[1] / n, a[2] / n] : [0, 0, 0];
  };
  const vDist = (a, b) => vLen(vSub(a, b));
  const clamp = (v, lo, hi) => Math.min(hi, Math.max(lo, v));

  // ---------- 相机位姿 ----------
  // yaw：绕世界 Z 轴，0 = 朝 +X，正值向 +Y（俯视逆时针）
  // pitch：正值向下低头，0 = 水平，90 = 垂直向下
  // roll：绕光轴滚转
  function cameraBasis(cam) {
    const yaw = (cam.yaw || 0) * RAD;
    const pitch = (cam.pitch || 0) * RAD;
    const roll = (cam.roll || 0) * RAD;
    const cy = Math.cos(yaw), sy = Math.sin(yaw);
    const cp = Math.cos(pitch), sp = Math.sin(pitch);
    // 无滚转时的相机轴：forward 光轴，right 画面向右，down 画面向下
    const f = [cp * cy, cp * sy, -sp];
    const r0 = [sy, -cy, 0];
    const d0 = vCross(f, r0); // (-sp*cy, -sp*sy, -cp)
    const cr = Math.cos(roll), sr = Math.sin(roll);
    const r = vAdd(vMul(r0, cr), vMul(d0, sr));
    const d = vSub(vMul(d0, cr), vMul(r0, sr));
    return { f, r, d };
  }

  // 相机内参 → 归一化像平面边界（x/z 与 y/z 的范围）
  function imageBounds(cam) {
    const fx = cam.fx > EPS ? cam.fx : 1;
    const fy = cam.fy > EPS ? cam.fy : 1;
    const W = cam.W > 0 ? cam.W : 1280;
    const H = cam.H > 0 ? cam.H : 720;
    const cx = Number.isFinite(cam.cx) ? cam.cx : W / 2;
    const cy = Number.isFinite(cam.cy) ? cam.cy : H / 2;
    return {
      xL: -cx / fx,
      xR: (W - cx) / fx,
      yT: -cy / fy,
      yB: (H - cy) / fy,
      // 非对称主点的真实总视场：左右/上下半角分别用 cx/cy 计算
      hFov: (Math.atan(cx / fx) + Math.atan((W - cx) / fx)) * DEG,
      vFov: (Math.atan(cy / fy) + Math.atan((H - cy) / fy)) * DEG,
    };
  }

  function cameraPlane(cam, sx, sy, depth) {
    const b = cameraBasis(cam);
    const p = cam.pos || [0, 0, 0];
    return vAdd(p, vAdd(vAdd(vMul(b.f, depth), vMul(b.r, sx * depth)), vMul(b.d, sy * depth)));
  }

  // 视锥 8 角点（近平面 / 远平面各四个，顺序：左上、右上、右下、左下）
  function frustumCorners(cam) {
    const ib = imageBounds(cam);
    const near = Number.isFinite(cam.near) ? cam.near : 0.1;
    const far = Number.isFinite(cam.far) ? cam.far : 8;
    const quad = (depth) => [
      cameraPlane(cam, ib.xL, ib.yT, depth),
      cameraPlane(cam, ib.xR, ib.yT, depth),
      cameraPlane(cam, ib.xR, ib.yB, depth),
      cameraPlane(cam, ib.xL, ib.yB, depth),
    ];
    return { near: quad(near), far: quad(far), nearDist: near, farDist: far, bounds: ib };
  }

  // 六个半空间平面，内部满足 n·p >= b
  function frustumPlanes(cam) {
    const ib = imageBounds(cam);
    const b = cameraBasis(cam);
    const C = cam.pos || [0, 0, 0];
    const near = Number.isFinite(cam.near) ? cam.near : 0.1;
    const far = Number.isFinite(cam.far) ? cam.far : 8;
    const mk = (n) => {
      const nn = vNorm(n);
      return { n: nn, b: vDot(nn, C) };
    };
    return [
      { n: b.f, b: vDot(b.f, C) + near },                       // 近平面
      { n: vMul(b.f, -1), b: -vDot(b.f, C) - far },             // 远平面
      mk(vAdd(b.r, vMul(b.f, -ib.xL))),                          // 左
      mk(vAdd(vMul(b.r, -1), vMul(b.f, ib.xR))),                 // 右
      mk(vAdd(b.d, vMul(b.f, -ib.yT))),                          // 上（图像 v=0）
      mk(vAdd(vMul(b.d, -1), vMul(b.f, ib.yB))),                 // 下（图像 v=H）
    ];
  }

  function pointInFrustum(cam, p, planes) {
    const ps = planes || frustumPlanes(cam);
    for (let i = 0; i < ps.length; i++) {
      if (vDot(ps[i].n, p) < ps[i].b - 1e-7) return false;
    }
    return true;
  }

  // 世界点 → 相机归一化坐标；z <= 0 返回 null
  function projectToCamera(cam, p) {
    const b = cameraBasis(cam);
    const q = vSub(p, cam.pos || [0, 0, 0]);
    const z = vDot(q, b.f);
    if (z <= EPS) return null;
    return { x: vDot(q, b.r) / z, y: vDot(q, b.d) / z, z };
  }

  // ---------- 工作空间 ----------
  function workspaceBounds(ws) {
    const c = ws.center || [0, 0, 0];
    const s = ws.size || [1, 1, 1];
    const h = [Math.abs(s[0]) / 2, Math.abs(s[1]) / 2, Math.abs(s[2]) / 2];
    return {
      min: [c[0] - h[0], c[1] - h[1], c[2] - h[2]],
      max: [c[0] + h[0], c[1] + h[1], c[2] + h[2]],
    };
  }

  // 轴对齐盒的 6 个面，顶点顺序保证面片为简单多边形（体积算法不依赖朝向）
  function boxFaces(bounds) {
    const [x0, y0, z0] = bounds.min;
    const [x1, y1, z1] = bounds.max;
    return [
      [[x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1]], // z = z1
      [[x0, y0, z0], [x0, y1, z0], [x1, y1, z0], [x1, y0, z0]], // z = z0
      [[x0, y0, z0], [x1, y0, z0], [x1, y0, z1], [x0, y0, z1]], // y = y0
      [[x0, y1, z0], [x0, y1, z1], [x1, y1, z1], [x1, y1, z0]], // y = y1
      [[x0, y0, z0], [x0, y0, z1], [x0, y1, z1], [x0, y1, z0]], // x = x0
      [[x1, y0, z0], [x1, y1, z0], [x1, y1, z1], [x1, y0, z1]], // x = x1
    ];
  }

  function boxPolyhedron(boundsOrWorkspace) {
    const bounds = boundsOrWorkspace && boundsOrWorkspace.min
      ? boundsOrWorkspace
      : workspaceBounds(boundsOrWorkspace || { center: [0, 0, 0], size: [1, 1, 1] });
    const faces = boxFaces(bounds);
    return { faces, ...polyhedronInfo(faces) };
  }

  // ---------- 凸多面体裁剪 ----------
  function cleanPolygon(poly) {
    if (!poly || poly.length < 3) return null;
    const out = [];
    for (let i = 0; i < poly.length; i++) {
      const p = poly[i];
      if (!out.length || vDist(p, out[out.length - 1]) > 1e-8) out.push(p);
    }
    if (out.length > 2 && vDist(out[0], out[out.length - 1]) <= 1e-8) out.pop();
    return out.length >= 3 ? out : null;
  }

  function planeCutPolygon(poly, n, b, eps, cutPts) {
    const out = [];
    let anyInside = false;
    for (let i = 0; i < poly.length; i++) {
      const a = poly[i];
      const c = poly[(i + 1) % poly.length];
      const da = vDot(n, a) - b;
      const dc = vDot(n, c) - b;
      const ain = da >= -eps;
      const cin = dc >= -eps;
      if (ain) {
        out.push(a);
        anyInside = true;
      }
      if (ain !== cin) {
        const denom = da - dc;
        const t = Math.abs(denom) > EPS ? da / denom : 0;
        const p = vAdd(a, vMul(vSub(c, a), clamp(t, 0, 1)));
        out.push(p);
        if (cutPts) cutPts.push(p);
      }
    }
    return anyInside ? cleanPolygon(out) : null;
  }

  function capFace(points, n) {
    if (!points || points.length < 3) return null;
    // 去重
    const uniq = [];
    for (const p of points) {
      let dup = false;
      for (const q of uniq) {
        if (vDist(p, q) < 1e-7) { dup = true; break; }
      }
      if (!dup) uniq.push(p);
    }
    if (uniq.length < 3) return null;
    let c = [0, 0, 0];
    uniq.forEach((p) => { c = vAdd(c, p); });
    c = vMul(c, 1 / uniq.length);
    // 构造平面内基：u × v = n，按 atan2 排序得到简单多边形
    let u = vCross(n, [0, 0, 1]);
    if (vLen(u) < 1e-6) u = vCross(n, [1, 0, 0]);
    u = vNorm(u);
    const v = vCross(n, u);
    const sorted = uniq.slice().sort((a, b) => {
      const da = vSub(a, c), db = vSub(b, c);
      return Math.atan2(vDot(da, v), vDot(da, u)) - Math.atan2(vDot(db, v), vDot(db, u));
    });
    return cleanPolygon(sorted);
  }

  /**
   * 用半空间 n·p >= b 裁剪凸多面体。
   * faces 只要求是简单多边形，不要求统一绕向。
   */
  function clipPolyhedron(faces, n, b, eps) {
    eps = Number.isFinite(eps) ? eps : 1e-8;
    let anyOut = false;
    let anyIn = false;
    for (const f of faces) {
      for (const p of f) {
        const d = vDot(n, p) - b;
        if (d < -eps) anyOut = true;
        if (d > eps) anyIn = true;
      }
    }
    if (!anyOut) return faces;
    if (!anyIn) return [];

    const out = [];
    const cutPts = [];
    for (const f of faces) {
      const poly = planeCutPolygon(f, n, b, eps, cutPts);
      if (poly) out.push(poly);
    }
    const cap = capFace(cutPts, n);
    if (cap) out.push(cap);
    return out;
  }

  function faceNormalArea(poly) {
    // Newell 法向量，长度为 2×面积
    let nx = 0, ny = 0, nz = 0;
    let c = [0, 0, 0];
    for (let i = 0; i < poly.length; i++) {
      const a = poly[i];
      const b = poly[(i + 1) % poly.length];
      nx += (a[1] - b[1]) * (a[2] + b[2]);
      ny += (a[2] - b[2]) * (a[0] + b[0]);
      nz += (a[0] - b[0]) * (a[1] + b[1]);
      c = vAdd(c, a);
    }
    const len = Math.hypot(nx, ny, nz);
    return {
      normal: len > EPS ? [nx / len, ny / len, nz / len] : [0, 0, 1],
      area: len / 2,
      centroid: vMul(c, 1 / poly.length),
    };
  }

  function polyhedronInfo(faces) {
    const verts = [];
    for (const f of faces) {
      for (const p of f) {
        let dup = false;
        for (const q of verts) {
          if (vDist(p, q) < 1e-9) { dup = true; break; }
        }
        if (!dup) verts.push(p);
      }
    }
    if (!verts.length) {
      return { volume: 0, bounds: null, centroid: [0, 0, 0], verts: [], faceInfo: [] };
    }
    let c = [0, 0, 0];
    verts.forEach((p) => { c = vAdd(c, p); });
    c = vMul(c, 1 / verts.length);
    const faceInfo = [];
    let volume = 0;
    let min = verts[0].slice();
    let max = verts[0].slice();
    for (const v of verts) {
      for (let k = 0; k < 3; k++) {
        if (v[k] < min[k]) min[k] = v[k];
        if (v[k] > max[k]) max[k] = v[k];
      }
    }
    for (const f of faces) {
      const poly = cleanPolygon(f);
      if (!poly) continue;
      const fa = faceNormalArea(poly);
      if (!(fa.area > 1e-12)) continue;
      let n = fa.normal;
      // 统一朝外：凸多面体内部点到面的方向应与法向相反
      if (vDot(n, vSub(fa.centroid, c)) < 0) n = vMul(n, -1);
      const h = Math.abs(vDot(n, vSub(fa.centroid, c)));
      volume += fa.area * h / 3;
      faceInfo.push({ points: poly, normal: n, centroid: fa.centroid, area: fa.area });
    }
    return { volume, bounds: { min, max }, centroid: c, verts, faceInfo };
  }

  /**
   * 求一组相机视锥在 workbox 内的交集（凸多面体）。
   * 返回 { faces, volume, bounds, centroid, verts, faceInfo, empty }
   */
  function intersectFrustums(cameras, workspace) {
    const bounds = workspaceBounds(workspace);
    let faces = boxFaces(bounds);
    for (const cam of cameras) {
      for (const plane of frustumPlanes(cam)) {
        faces = clipPolyhedron(faces, plane.n, plane.b);
        if (!faces.length) {
          return { faces: [], volume: 0, bounds: null, centroid: [0, 0, 0], verts: [], faceInfo: [], empty: true };
        }
      }
    }
    const info = polyhedronInfo(faces);
    return { faces, ...info, empty: !(info.volume > 1e-10) };
  }

  function frustumVolumeInWorkspace(cam, workspace) {
    return intersectFrustums([cam], workspace);
  }

  // ---------- 体素覆盖率 ----------
  /**
   * 在工作空间内做规则体素采样，统计每个体素被多少台相机看到。
   * targetSamples 控制分辨率；返回 counts[k] = 恰好被 k 台相机覆盖的体素数。
   */
  function voxelCoverage(cameras, workspace, targetSamples) {
    const bounds = workspaceBounds(workspace);
    const size = [
      bounds.max[0] - bounds.min[0],
      bounds.max[1] - bounds.min[1],
      bounds.max[2] - bounds.min[2],
    ];
    const target = Math.max(1000, Math.floor(targetSamples || 20000));
    let h = Math.cbrt(Math.max(1e-9, size[0] * size[1] * size[2]) / target);
    let nx = 1, ny = 1, nz = 1;
    for (let iter = 0; iter < 40; iter++) {
      nx = Math.max(1, Math.min(96, Math.round(size[0] / h)));
      ny = Math.max(1, Math.min(96, Math.round(size[1] / h)));
      nz = Math.max(1, Math.min(96, Math.round(size[2] / h)));
      if (nx * ny * nz <= target * 1.15) break;
      h *= 1.12;
    }
    const dx = size[0] / nx, dy = size[1] / ny, dz = size[2] / nz;
    const planes = cameras.map((c) => frustumPlanes(c));
    const counts = new Array(cameras.length + 1).fill(0);
    const points = [];
    const cellVol = dx * dy * dz;
    for (let ix = 0; ix < nx; ix++) {
      const x = bounds.min[0] + (ix + 0.5) * dx;
      for (let iy = 0; iy < ny; iy++) {
        const y = bounds.min[1] + (iy + 0.5) * dy;
        for (let iz = 0; iz < nz; iz++) {
          const z = bounds.min[2] + (iz + 0.5) * dz;
          let k = 0;
          for (let ci = 0; ci < cameras.length; ci++) {
            if (pointInFrustum(cameras[ci], [x, y, z], planes[ci])) k++;
          }
          counts[k]++;
          if (k > 0) points.push({ p: [x, y, z], k });
        }
      }
    }
    const total = nx * ny * nz;
    const pct = counts.map((n) => (total ? n / total : 0));
    return {
      nx, ny, nz, dx, dy, dz, cellVol, total, counts, pct, points,
      atLeast: counts.map((_, k) => counts.slice(k).reduce((a, b) => a + b, 0)),
      atLeastPct: counts.map((_, k) => {
        const s = counts.slice(k).reduce((a, b) => a + b, 0);
        return total ? s / total : 0;
      }),
    };
  }

  // ---------- 标定 JSON ----------
  function transpose3(m) {
    return [
      [m[0][0], m[1][0], m[2][0]],
      [m[0][1], m[1][1], m[2][1]],
      [m[0][2], m[1][2], m[2][2]],
    ];
  }
  function matVec3(m, v) {
    return [
      m[0][0] * v[0] + m[0][1] * v[1] + m[0][2] * v[2],
      m[1][0] * v[0] + m[1][1] * v[1] + m[1][2] * v[2],
      m[2][0] * v[0] + m[2][1] * v[1] + m[2][2] * v[2],
    ];
  }
  function col3(m, j) { return [m[0][j], m[1][j], m[2][j]]; }

  function parsePoseFromRwc(R, C) {
    let r = vNorm(col3(R, 0));
    let d = vNorm(col3(R, 1));
    let f = vNorm(col3(R, 2));
    // 列向量可能因数值误差不完全正交，这里以 f 为主做一次正交化
    r = vNorm(vSub(r, vMul(f, vDot(r, f))));
    d = vNorm(vCross(f, r));
    const cp = Math.hypot(f[0], f[1]);
    const pitch = Math.atan2(-f[2], cp) * DEG;
    let yaw;
    if (cp > 1e-6) yaw = Math.atan2(f[1], f[0]) * DEG;
    else yaw = Math.atan2(r[0], -r[1]) * DEG; // 俯视时用画面右向恢复 yaw
    const r0 = [Math.sin(yaw * RAD), -Math.cos(yaw * RAD), 0];
    const d0 = vCross(f, r0);
    const roll = Math.atan2(vDot(r, d0), vDot(r, r0)) * DEG;
    // 列 = 相机轴 r/d/f，行 = 世界 X/Y/Z；不能直接写 [r,d,f]
    const Rwc = [
      [r[0], d[0], f[0]],
      [r[1], d[1], f[1]],
      [r[2], d[2], f[2]],
    ];
    return { yaw, pitch, roll, R_wc: Rwc, C: C.slice() };
  }

  function parseIntrinsicsJson(obj) {
    if (!obj || typeof obj !== 'object') return null;
    // 兼容独立 intrinsics.json（cameras 下是 K）和 world_extrinsics.json 内嵌的 intrinsics 块
    const maps = [];
    if (obj.intrinsics && typeof obj.intrinsics === 'object') {
      maps.push(obj.intrinsics.cameras || obj.intrinsics);
    }
    if (obj.cameras && typeof obj.cameras === 'object') maps.push(obj.cameras);
    for (const map of maps) {
      const out = {};
      for (const [k, v] of Object.entries(map)) {
        if (!v || typeof v !== 'object') continue;
        let fx, fy, cx, cy;
        const K = v.K;
        if (Array.isArray(K) && K.length === 3 && Array.isArray(K[0])) {
          fx = Number(K[0][0]); fy = Number(K[1][1]);
          cx = Number(K[0][2]); cy = Number(K[1][2]);
        } else if (Array.isArray(v.focal_px) && Array.isArray(v.principal_point_px)) {
          fx = Number(v.focal_px[0]); fy = Number(v.focal_px[1]);
          cx = Number(v.principal_point_px[0]); cy = Number(v.principal_point_px[1]);
        }
        if (![fx, fy].every((n) => Number.isFinite(n) && n > 0)) continue;
        if (![cx, cy].every((n) => Number.isFinite(n))) continue;
        const isz = Array.isArray(v.image_size) ? v.image_size : [1280, 720];
        out[k] = {
          fx, fy, cx, cy,
          W: Number(isz[0]) || 1280,
          H: Number(isz[1]) || 720,
          rms: v.rms_px,
          source: v.source_session || v.source || '',
        };
      }
      if (Object.keys(out).length) return out;
    }
    return null;
  }

  function parseExtrinsicsJson(obj) {
    if (!obj || typeof obj !== 'object' || !obj.cameras) return null;
    const out = {};
    const warnings = [];
    const isMat3 = (m) => Array.isArray(m) && m.length === 3
      && m.every((row) => Array.isArray(row) && row.length === 3 && row.every(Number.isFinite));
    const isVec3 = (p) => Array.isArray(p) && p.length === 3 && p.every(Number.isFinite);
    for (const [k, v] of Object.entries(obj.cameras)) {
      if (!v || typeof v !== 'object') continue;
      let R = null, C = null;
      const cw = v.cam_to_world;
      if (cw && isMat3(cw.R_wc) && isVec3(cw.t_wc)) {
        R = cw.R_wc; C = cw.t_wc;
      }
      // R_cam_to_world 只有在同时能拿到相机中心时才采用；否则继续尝试 R/t
      if ((!isMat3(R) || !isVec3(C)) && isMat3(v.R_cam_to_world)) {
        const Cc = isVec3(v.camera_centre_world) ? v.camera_centre_world
          : isVec3(v.camera_centre_world_m) ? v.camera_centre_world_m
            : isVec3(v.centre_m) ? v.centre_m : null;
        if (isVec3(Cc)) { R = v.R_cam_to_world; C = Cc; }
      }
      if ((!isMat3(R) || !isVec3(C)) && isMat3(v.R) && isVec3(v.t)) {
        R = transpose3(v.R);
        C = vMul(matVec3(R, v.t), -1);
        warnings.push(`相机 ${k} 只有 R/t（X_cam = R X_world + t），已换算为 cam_to_world`);
      }
      if (!isMat3(R) || !isVec3(C)) continue;
      // cam_to_world 与 raw R/t 同时存在时做交叉校验（R/t 是 world→camera）
      if (cw && isMat3(cw.R_wc) && isVec3(cw.t_wc) && isMat3(v.R) && isVec3(v.t)) {
        const R2 = transpose3(v.R);
        const C2 = vMul(matVec3(R2, v.t), -1);
        let dR = 0;
        for (let a = 0; a < 3; a++) {
          for (let b = 0; b < 3; b++) dR = Math.max(dR, Math.abs(cw.R_wc[a][b] - R2[a][b]));
        }
        const dC = vDist(cw.t_wc, C2);
        if (dR > 1e-4 || dC > 1e-4) {
          warnings.push(`相机 ${k} 的 cam_to_world 与 R/t 不一致（dR=${dR.toExponential(2)}, dC=${dC.toExponential(2)} m），已优先使用 cam_to_world`);
        }
      }
      const pose = parsePoseFromRwc(R, C);
      const det =
        R[0][0] * (R[1][1] * R[2][2] - R[1][2] * R[2][1]) -
        R[0][1] * (R[1][0] * R[2][2] - R[1][2] * R[2][0]) +
        R[0][2] * (R[1][0] * R[2][1] - R[1][1] * R[2][0]);
      if (det < 0) warnings.push(`相机 ${k} 的旋转矩阵行列式为负（${det.toFixed(3)}），位姿可能镜像`);
      out[k] = {
        pos: pose.C, yaw: pose.yaw, pitch: pose.pitch, roll: pose.roll,
        R_wc: pose.R_wc, det,
      };
    }
    if (!Object.keys(out).length) return null;
    const wf = (obj.board && obj.board.world_frame) || obj.world_frame || {};
    const floorZ = Number.isFinite(Number(wf.floor_z_m))
      ? Number(wf.floor_z_m)
      : (Number.isFinite(Number(wf.surface_height_m)) ? -Number(wf.surface_height_m) : null);
    return {
      cameras: out,
      warnings,
      flip180: !!obj.flip180,
      flipCam: obj.flip_cam || null,
      orientationConfirmed: typeof obj.orientation_confirmed === 'boolean' ? obj.orientation_confirmed : null,
      floorZ,
      method: obj.method || '',
      target: obj.target_type || obj.schema || '',
    };
  }

  // 由位姿生成 cam->world 旋转矩阵（列 = r,d,f）
  function camToWorldFromPose(cam) {
    const b = cameraBasis(cam);
    return [
      [b.r[0], b.d[0], b.f[0]],
      [b.r[1], b.d[1], b.f[1]],
      [b.r[2], b.d[2], b.f[2]],
    ];
  }

  // ---------- 其它 ----------
  function convexHull2D(points) {
    const pts = points.map((p) => [p[0], p[1]]).sort((a, b) => a[0] - b[0] || a[1] - b[1]);
    if (pts.length < 3) return pts;
    const cross = (o, a, b) => (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0]);
    const lower = [];
    for (const p of pts) {
      while (lower.length >= 2 && cross(lower[lower.length - 2], lower[lower.length - 1], p) <= 1e-12) lower.pop();
      lower.push(p);
    }
    const upper = [];
    for (let i = pts.length - 1; i >= 0; i--) {
      const p = pts[i];
      while (upper.length >= 2 && cross(upper[upper.length - 2], upper[upper.length - 1], p) <= 1e-12) upper.pop();
      upper.push(p);
    }
    lower.pop(); upper.pop();
    return lower.concat(upper);
  }

  function formatMeters(v) {
    if (!Number.isFinite(v)) return '—';
    if (Math.abs(v) >= 1) return v.toFixed(2) + ' m';
    return (v * 100).toFixed(1) + ' cm';
  }

  return {
    EPS, RAD, DEG,
    vAdd, vSub, vMul, vDot, vCross, vLen, vNorm, vDist, clamp,
    cameraBasis, imageBounds, cameraPlane, frustumCorners, frustumPlanes,
    pointInFrustum, projectToCamera,
    workspaceBounds, boxFaces, boxPolyhedron,
    clipPolyhedron, polyhedronInfo, intersectFrustums, frustumVolumeInWorkspace,
    voxelCoverage,
    transpose3, matVec3, parsePoseFromRwc, parseIntrinsicsJson, parseExtrinsicsJson,
    camToWorldFromPose, convexHull2D, formatMeters,
  };
});
