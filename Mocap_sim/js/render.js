/* Mocap_sim · Canvas 2D 渲染
 *
 * 不使用 Three.js：世界系 Z 向上，自己维护轨道相机与透视投影。
 * 视锥/共视多面体都是凸体，透明面片按视深从远到近绘制。
 */
(function (root, factory) {
  if (typeof module === 'object' && module.exports) module.exports = factory(require('./geom.js'));
  else {
    root.MocapSim = root.MocapSim || {};
    root.MocapSim.Render = factory(root.MocapSim.Geom);
  }
})(typeof globalThis !== 'undefined' ? globalThis : this, function (G) {
  'use strict';

  const { vAdd, vSub, vMul, vDot, vCross, vLen, vNorm, clamp } = G;
  const NEAR_Z = 0.02;
  const VFOV = 45 * Math.PI / 180;

  // ---------------- 轨道相机 ----------------
  function createOrbit() {
    return { az: -2.25, el: 0.55, dist: 6, target: [0, 0, 0.7] };
  }

  function buildView(orbit, W, H) {
    const cp = Math.cos(orbit.el), sp = Math.sin(orbit.el);
    const eye = [
      orbit.target[0] + orbit.dist * cp * Math.cos(orbit.az),
      orbit.target[1] + orbit.dist * cp * Math.sin(orbit.az),
      orbit.target[2] + orbit.dist * sp,
    ];
    const forward = vNorm(vSub(orbit.target, eye));
    let right, up;
    if (Math.abs(forward[2]) > 0.999) {
      // 近垂直：right × up 必须等于 −forward
      if (forward[2] > 0) { right = [-1, 0, 0]; up = [0, 1, 0]; }
      else { right = [1, 0, 0]; up = [0, 1, 0]; }
    } else {
      right = vNorm(vCross(forward, [0, 0, 1]));
      up = vCross(right, forward);
    }
    const focal = (H / 2) / Math.tan(VFOV / 2);

    function project(p) {
      const d = vSub(p, eye);
      const z = vDot(d, forward);
      if (z <= 1e-6) return null;
      const sx = W / 2 + focal * vDot(d, right) / z;
      const sy = H / 2 - focal * vDot(d, up) / z;
      if (!Number.isFinite(sx) || !Number.isFinite(sy)) return null;
      return {
        x: clamp(sx, -1e5, 1e5),
        y: clamp(sy, -1e5, 1e5),
        z,
      };
    }

    function projectSegment(a, b) {
      let za = vDot(vSub(a, eye), forward);
      let zb = vDot(vSub(b, eye), forward);
      if (za <= NEAR_Z && zb <= NEAR_Z) return null;
      let aa = a, bb = b;
      if (za <= NEAR_Z) {
        const t = (NEAR_Z - za) / (zb - za);
        aa = vAdd(a, vMul(vSub(b, a), t));
      } else if (zb <= NEAR_Z) {
        const t = (NEAR_Z - zb) / (za - zb);
        bb = vAdd(b, vMul(vSub(a, b), t));
      }
      const pa = project(aa);
      const pb = project(bb);
      if (!pa || !pb) return null;
      return [pa, pb];
    }

    function projectPolygon(points) {
      if (!points || points.length < 3) return null;
      const out = [];
      for (let i = 0; i < points.length; i++) {
        const a = points[i];
        const b = points[(i + 1) % points.length];
        const za = vDot(vSub(a, eye), forward);
        const zb = vDot(vSub(b, eye), forward);
        if (za >= NEAR_Z) out.push(a);
        if ((za >= NEAR_Z) !== (zb >= NEAR_Z)) {
          const t = (NEAR_Z - za) / (zb - za);
          out.push(vAdd(a, vMul(vSub(b, a), t)));
        }
      }
      const pts = [];
      for (const p of out) {
        const q = project(p);
        if (q) {
          if (!pts.length || Math.hypot(q.x - pts[pts.length - 1].x, q.y - pts[pts.length - 1].y) > 0.2) {
            pts.push(q);
          }
        }
      }
      return pts.length >= 3 ? pts : null;
    }

    return { eye, forward, right, up, focal, W, H, project, projectSegment, projectPolygon };
  }

  function orbitBy(orbit, dx, dy) {
    orbit.az -= dx * 0.006;
    orbit.el = clamp(orbit.el + dy * 0.005, -1.47, 1.47);
  }

  function panBy(orbit, view, dx, dy) {
    const s = orbit.dist / view.focal;
    orbit.target = vAdd(orbit.target, vAdd(vMul(view.right, -dx * s), vMul(view.up, dy * s)));
  }

  function zoomBy(orbit, delta) {
    orbit.dist = clamp(orbit.dist * Math.exp(delta * 0.0011), 0.25, 200);
  }

  function fitOrbit(orbit, points, target) {
    let c = target ? target.slice() : [0, 0, 0];
    if (!target) {
      for (const p of points) c = vAdd(c, p);
      c = points.length ? vMul(c, 1 / points.length) : [0, 0, 0.7];
    }
    let r = 0.5;
    for (const p of points) r = Math.max(r, vLen(vSub(p, c)));
    orbit.target = c;
    orbit.dist = clamp(r / Math.sin(VFOV / 2) * 1.22, 0.6, 80);
    orbit.az = -2.25;
    orbit.el = 0.55;
  }

  // ---------------- 颜色 ----------------
  function hexToRgb(hex) {
    const h = hex.replace('#', '');
    return [parseInt(h.slice(0, 2), 16), parseInt(h.slice(2, 4), 16), parseInt(h.slice(4, 6), 16)];
  }
  function rgba(hex, a) {
    const [r, g, b] = hexToRgb(hex);
    return `rgba(${r},${g},${b},${a})`;
  }

  // ---------------- 面片 ----------------
  function orientFace(points, center) {
    const info = faceInfo(points);
    if (!info) return null;
    let n = info.normal;
    if (vDot(n, vSub(info.centroid, center)) < 0) n = vMul(n, -1);
    return { points, normal: n, centroid: info.centroid, area: info.area };
  }

  // 凸多面体内部判定：所有面法向朝外，内部点满足 n·(p−centroid) <= 0
  function isInsideFaces(faces, p) {
    for (const f of faces) {
      if (vDot(f.normal, vSub(p, f.centroid)) > 1e-6) return false;
    }
    return true;
  }

  function faceInfo(points) {
    let nx = 0, ny = 0, nz = 0, cx = 0, cy = 0, cz = 0;
    for (let i = 0; i < points.length; i++) {
      const a = points[i], b = points[(i + 1) % points.length];
      nx += (a[1] - b[1]) * (a[2] + b[2]);
      ny += (a[2] - b[2]) * (a[0] + b[0]);
      nz += (a[0] - b[0]) * (a[1] + b[1]);
      cx += a[0]; cy += a[1]; cz += a[2];
    }
    const len = Math.hypot(nx, ny, nz);
    if (len < 1e-10) return null;
    return {
      normal: [nx / len, ny / len, nz / len],
      area: len / 2,
      centroid: [cx / points.length, cy / points.length, cz / points.length],
    };
  }

  function frustumFaces(cam) {
    const fc = G.frustumCorners(cam);
    const n = fc.near, f = fc.far;
    const raw = [
      [n[0], n[1], n[2], n[3]],              // near
      [f[0], f[1], f[2], f[3]],              // far
      [n[0], n[1], f[1], f[0]],              // 上
      [n[1], n[2], f[2], f[1]],              // 右
      [n[2], n[3], f[3], f[2]],              // 下
      [n[3], n[0], f[0], f[3]],              // 左
    ];
    let center = [0, 0, 0];
    raw.forEach((face) => face.forEach((p) => { center = vAdd(center, p); }));
    center = vMul(center, 1 / 24);
    const out = [];
    for (const pts of raw) {
      const fi = orientFace(pts, center);
      if (fi) out.push(fi);
    }
    return out;
  }

  // ---------------- 3D 绘制 ----------------
  function drawBackground(ctx, W, H) {
    const g = ctx.createLinearGradient(0, 0, 0, H);
    g.addColorStop(0, '#0b1220');
    g.addColorStop(0.55, '#0a0f18');
    g.addColorStop(1, '#070b12');
    ctx.fillStyle = g;
    ctx.fillRect(0, 0, W, H);
    // 顶部轻微辉光
    const rg = ctx.createRadialGradient(W * 0.5, H * 0.1, 10, W * 0.5, H * 0.1, H * 0.9);
    rg.addColorStop(0, 'rgba(34,211,238,0.045)');
    rg.addColorStop(1, 'rgba(34,211,238,0)');
    ctx.fillStyle = rg;
    ctx.fillRect(0, 0, W, H);
  }

  function line3(ctx, view, a, b, color, width, dash) {
    const seg = view.projectSegment(a, b);
    if (!seg) return;
    ctx.save();
    ctx.strokeStyle = color;
    ctx.lineWidth = width || 1;
    if (dash) ctx.setLineDash(dash);
    ctx.beginPath();
    ctx.moveTo(seg[0].x, seg[0].y);
    ctx.lineTo(seg[1].x, seg[1].y);
    ctx.stroke();
    ctx.restore();
  }

  function poly3(ctx, view, pts, fill, stroke, width) {
    const ps = view.projectPolygon(pts);
    if (!ps) return;
    ctx.beginPath();
    ctx.moveTo(ps[0].x, ps[0].y);
    for (let i = 1; i < ps.length; i++) ctx.lineTo(ps[i].x, ps[i].y);
    ctx.closePath();
    if (fill) { ctx.fillStyle = fill; ctx.fill(); }
    if (stroke) { ctx.strokeStyle = stroke; ctx.lineWidth = width || 1; ctx.stroke(); }
  }

  function drawGround(ctx, view, extent, step) {
    const E = extent;
    const minor = 'rgba(148,163,184,0.10)';
    const major = 'rgba(148,163,184,0.20)';
    for (let v = -E; v <= E + 1e-9; v += step) {
      const isMajor = Math.abs(v) < 1e-9 || Math.abs(Math.round(v) - v) < 1e-6;
      line3(ctx, view, [-E, v, 0], [E, v, 0], isMajor ? major : minor, 1);
      line3(ctx, view, [v, -E, 0], [v, E, 0], isMajor ? major : minor, 1);
    }
    // 世界轴
    line3(ctx, view, [0, 0, 0], [Math.min(E, 1.2), 0, 0], '#ef4444', 2.2);
    line3(ctx, view, [0, 0, 0], [0, Math.min(E, 1.2), 0], '#22c55e', 2.2);
    line3(ctx, view, [0, 0, 0], [0, 0, Math.min(E, 1.2)], '#3b82f6', 2.2);
    drawLabelAt3(ctx, view, [Math.min(E, 1.2) + 0.08, 0, 0], 'X', '#ef4444');
    drawLabelAt3(ctx, view, [0, Math.min(E, 1.2) + 0.08, 0], 'Y', '#22c55e');
    drawLabelAt3(ctx, view, [0, 0, Math.min(E, 1.2) + 0.08], 'Z', '#3b82f6');
  }

  function drawLabelAt3(ctx, view, p, text, color) {
    const q = view.project(p);
    if (!q) return;
    ctx.save();
    ctx.font = '600 11px ui-monospace, Consolas, monospace';
    ctx.fillStyle = color;
    ctx.fillText(text, q.x + 4, q.y - 4);
    ctx.restore();
  }

  function drawWorkspace(ctx, view, ws, show) {
    if (!show) return;
    const b = G.workspaceBounds(ws);
    const [x0, y0, z0] = b.min, [x1, y1, z1] = b.max;
    const c = [
      [x0, y0, z0], [x1, y0, z0], [x1, y1, z0], [x0, y1, z0],
      [x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1],
    ];
    const edges = [
      [0, 1], [1, 2], [2, 3], [3, 0],
      [4, 5], [5, 6], [6, 7], [7, 4],
      [0, 4], [1, 5], [2, 6], [3, 7],
    ];
    // 地面投影
    poly3(ctx, view, [c[0], c[1], c[2], c[3]], 'rgba(148,163,184,0.05)', null);
    edges.forEach(([i, j]) => line3(ctx, view, c[i], c[j], 'rgba(148,163,184,0.42)', 1.1));
    // 顶面稍亮，帮助看清体积
    poly3(ctx, view, [c[4], c[5], c[6], c[7]], 'rgba(148,163,184,0.035)', 'rgba(148,163,184,0.30)', 1);
  }

  function drawTag(ctx, view, p, lines, color, offset) {
    const q = view.project(p);
    if (!q) return;
    ctx.save();
    ctx.font = '10px ui-monospace, Consolas, monospace';
    let w = 0;
    lines.forEach((l) => { w = Math.max(w, ctx.measureText(l).width); });
    const pad = 4, lh = 13;
    const ox = offset ? offset.x || 0 : 0;
    const oy = offset ? offset.y || 0 : 0;
    const x = clamp(q.x + 6 + ox, 4, view.W - w - 12);
    const y = clamp(q.y - 8 + oy, 4, view.H - lines.length * lh - 10);
    ctx.fillStyle = 'rgba(7,11,18,0.78)';
    ctx.strokeStyle = rgba(color, 0.35);
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.rect(x, y, w + pad * 2, lines.length * lh + pad);
    ctx.fill();
    ctx.stroke();
    ctx.fillStyle = color;
    lines.forEach((l, i) => ctx.fillText(l, x + pad, y + 11 + i * lh));
    ctx.restore();
  }

  /**
   * 绘制整个 3D 场景。
   * scene: {
   *   cameras, workspace, common, coverage, selected,
   *   display: {frustums, frustumFill, common, heatmap, workspace, grid, labels, focus}
   * }
   */
  function drawScene3D(ctx, W, H, orbit, scene) {
    drawBackground(ctx, W, H);
    const view = buildView(orbit, W, H);
    const disp = scene.display;
    const cams = scene.cameras;
    const selected = scene.selected;

    const extent = scene.gridExtent || 6;
    if (disp.grid) drawGround(ctx, view, extent, scene.gridStep || 0.5);
    drawWorkspace(ctx, view, scene.workspace, disp.workspace);

    const enabled = cams.filter((c) => c.enabled);

    // 视锥填充（先画远的）
    if (disp.frustumFill) {
      const polys = [];
      for (const cam of cams) {
        const alphaBase = !cam.enabled ? 0 : (selected === cam.id ? 0.11 : 0.022);
        if (alphaBase <= 0) continue;
        const alpha = disp.focus && selected !== cam.id ? alphaBase * 0.35 : alphaBase;
        for (const face of frustumFaces(cam)) {
          // 背面剔除
          if (vDot(face.normal, vSub(view.eye, face.centroid)) <= 0) continue;
          polys.push({
            face,
            fill: rgba(cam.color, alpha),
            stroke: null,
            depth: vDot(vSub(face.centroid, view.eye), view.forward),
          });
        }
      }
      polys.sort((a, b) => b.depth - a.depth);
      for (const p of polys) poly3(ctx, view, p.face.points, p.fill, p.stroke, 1);
    }

    // 视锥线框
    if (disp.frustums) {
      for (const cam of cams) {
        const fc = G.frustumCorners(cam);
        const isSel = selected === cam.id;
        let alpha = cam.enabled ? (isSel ? 0.95 : 0.38) : 0.16;
        if (disp.focus && selected !== cam.id) alpha *= 0.35;
        const color = rgba(cam.color, alpha);
        const width = isSel ? 2.0 : 1.15;
        const dash = cam.enabled ? null : [4, 4];
        for (let i = 0; i < 4; i++) {
          line3(ctx, view, fc.near[i], fc.near[(i + 1) % 4], color, width, dash);
          line3(ctx, view, fc.far[i], fc.far[(i + 1) % 4], color, width, dash);
          line3(ctx, view, fc.near[i], fc.far[i], color, width, dash);
        }
        // 光轴
        const center = vMul(fc.near.reduce((a, p) => vAdd(a, p), [0, 0, 0]), 0.25);
        line3(ctx, view, cam.pos, center, rgba(cam.color, alpha * 0.8), 1, [2, 3]);
      }
    }

    // 共视多面体（最后画，保证可见）
    if (disp.common && scene.common && !scene.common.empty) {
      const faces = scene.common.faceInfo;
      const eye = view.eye;
      const inside = isInsideFaces(faces, eye);
      const polys = [];
      for (const f of faces) {
        if (!inside && vDot(f.normal, vSub(eye, f.centroid)) <= 0) continue;
        polys.push({
          f,
          depth: vDot(vSub(f.centroid, eye), view.forward),
        });
      }
      polys.sort((a, b) => b.depth - a.depth);
      const fill = inside ? 'rgba(250,204,21,0.10)' : 'rgba(250,204,21,0.19)';
      for (const p of polys) {
        poly3(ctx, view, p.f.points, fill, 'rgba(250,204,21,0.55)', 1.1);
      }
    }

    // 覆盖热力
    if (disp.heatmap && scene.coverage) {
      drawHeatmap(ctx, view, scene.coverage, enabled.length);
    }

    // 相机本体与标签
    for (const cam of cams) {
      drawCameraBody(ctx, view, cam, selected === cam.id, disp.labels);
    }

    // 场景信息（固定在左上角，避免和相机标签/俯视图重叠）
    ctx.save();
    ctx.font = '11px "Microsoft YaHei", ui-sans-serif, sans-serif';
    ctx.fillStyle = 'rgba(148,163,184,0.8)';
    ctx.fillText(`工作空间 ${scene.workspace.size.map((v) => v.toFixed(2)).join(' × ')} m`, 14, 22);
    ctx.fillStyle = 'rgba(127,144,168,0.75)';
    ctx.font = '10px "Microsoft YaHei", ui-sans-serif, sans-serif';
    ctx.fillText('世界系 Z 向上 · 单位 m', 14, 38);
    ctx.restore();

    return view;
  }

  function drawCameraBody(ctx, view, cam, isSel, showLabel) {
    const b = G.cameraBasis(cam);
    const C = cam.pos;
    const s = 0.045;
    const p1 = vAdd(C, vAdd(vMul(b.r, s), vMul(b.d, -s * 0.65)));
    const p2 = vAdd(C, vAdd(vMul(b.r, -s), vMul(b.d, -s * 0.65)));
    const p3 = vAdd(C, vAdd(vMul(b.r, -s), vMul(b.d, s * 0.65)));
    const p4 = vAdd(C, vAdd(vMul(b.r, s), vMul(b.d, s * 0.65)));
    const alpha = cam.enabled ? 1 : 0.35;
    poly3(ctx, view, [p1, p2, p3, p4], rgba(cam.color, 0.9 * alpha), rgba('#0b1220', 0.9), 1);
    line3(ctx, view, C, vAdd(C, vMul(b.f, 0.13)), rgba(cam.color, 0.9 * alpha), isSel ? 2.4 : 1.6);
    if (isSel) {
      const q = view.project(C);
      if (q) {
        ctx.save();
        ctx.strokeStyle = '#f8fafc';
        ctx.lineWidth = 1.5;
        ctx.setLineDash([3, 3]);
        ctx.beginPath();
        ctx.arc(q.x, q.y, 12, 0, Math.PI * 2);
        ctx.stroke();
        ctx.restore();
      }
    }
    if (showLabel) {
      const lines = [`CAM ${cam.id + 1}`, `z ${cam.pos[2].toFixed(2)} m`];
      if (!cam.enabled) lines.push('未参与');
      // 按相机编号做轻微纵向错开，降低近距标定簇时的标签重叠
      drawTag(ctx, view, C, lines, cam.color, { x: 0, y: (cam.id - 1.5) * 11 });
    }
  }

  function drawHeatmap(ctx, view, cov, enabledCount) {
    const colors = [
      null,
      'rgba(56,189,248,0.30)',
      'rgba(52,211,153,0.32)',
      'rgba(251,146,60,0.36)',
      'rgba(250,204,21,0.46)',
    ];
    const groups = [[], [], [], [], []];
    const stride = cov.points.length > 26000 ? 2 : 1;
    for (let i = 0; i < cov.points.length; i += stride) {
      const pt = cov.points[i];
      const q = view.project(pt.p);
      if (!q || q.x < -4 || q.y < -4 || q.x > view.W + 4 || q.y > view.H + 4) continue;
      const k = Math.min(4, pt.k);
      groups[k].push(q);
    }
    for (let k = 1; k <= 4; k++) {
      const arr = groups[k];
      if (!arr.length) continue;
      ctx.fillStyle = colors[k] || colors[4];
      const size = k >= Math.min(4, enabledCount) ? 2.4 : 1.8;
      // 同一颜色合并成一条 path，只 fill 一次，避免逐点 fillRect 的状态开销
      ctx.beginPath();
      for (const q of arr) ctx.rect(q.x - size / 2, q.y - size / 2, size, size);
      ctx.fill();
    }
  }

  // ---------------- 俯视平面图 ----------------
  function fitPlan(plan, W, H, points) {
    let minX = Infinity, maxX = -Infinity, minY = Infinity, maxY = -Infinity;
    for (const p of points) {
      minX = Math.min(minX, p[0]); maxX = Math.max(maxX, p[0]);
      minY = Math.min(minY, p[1]); maxY = Math.max(maxY, p[1]);
    }
    if (!Number.isFinite(minX)) { minX = -2; maxX = 2; minY = -2; maxY = 2; }
    const w = Math.max(0.4, maxX - minX), h = Math.max(0.4, maxY - minY);
    const pad = 26;
    const scale = Math.min((W - pad * 2) / w, (H - pad * 2) / h);
    plan.cx = (minX + maxX) / 2;
    plan.cy = (minY + maxY) / 2;
    plan.scale = clamp(scale, 1, 600);
    plan.userAdjusted = false;
  }

  function planTransform(plan, W, H) {
    const s = plan.scale;
    return {
      toScreen: (x, y) => ({ x: W / 2 + (x - plan.cx) * s, y: H / 2 - (y - plan.cy) * s }),
      toWorld: (sx, sy) => ({ x: plan.cx + (sx - W / 2) / s, y: plan.cy - (sy - H / 2) / s }),
      scale: s,
    };
  }

  function niceStep(scale, targetPx) {
    const candidates = [0.05, 0.1, 0.2, 0.25, 0.5, 1, 2, 5, 10, 20];
    for (const c of candidates) {
      if (c * scale >= targetPx) return c;
    }
    return 50;
  }

  function drawPlanView(ctx, W, H, plan, scene) {
    ctx.clearRect(0, 0, W, H);
    ctx.fillStyle = '#0a1019';
    ctx.fillRect(0, 0, W, H);
    const tf = planTransform(plan, W, H);
    const { toScreen } = tf;
    const step = niceStep(plan.scale, 34);

    // 网格
    const tl = tf.toWorld(0, 0);
    const br = tf.toWorld(W, H);
    const minX = Math.min(tl.x, br.x), maxX = Math.max(tl.x, br.x);
    const minY = Math.min(tl.y, br.y), maxY = Math.max(tl.y, br.y);
    ctx.save();
    ctx.font = '9px ui-monospace, Consolas, monospace';
    for (let x = Math.floor(minX / step) * step; x <= maxX; x += step) {
      const q0 = toScreen(x, minY), q1 = toScreen(x, maxY);
      const major = Math.abs(x - Math.round(x)) < 1e-6;
      ctx.strokeStyle = major ? 'rgba(148,163,184,0.16)' : 'rgba(148,163,184,0.08)';
      ctx.beginPath(); ctx.moveTo(q0.x, 0); ctx.lineTo(q1.x, H); ctx.stroke();
      if (Math.abs(x) < 1e-9) {
        ctx.strokeStyle = 'rgba(239,68,68,0.55)';
        ctx.beginPath(); ctx.moveTo(q0.x, 0); ctx.lineTo(q1.x, H); ctx.stroke();
      }
    }
    for (let y = Math.floor(minY / step) * step; y <= maxY; y += step) {
      const q0 = toScreen(minX, y), q1 = toScreen(maxX, y);
      const major = Math.abs(y - Math.round(y)) < 1e-6;
      ctx.strokeStyle = major ? 'rgba(148,163,184,0.16)' : 'rgba(148,163,184,0.08)';
      ctx.beginPath(); ctx.moveTo(0, q0.y); ctx.lineTo(W, q1.y); ctx.stroke();
      if (Math.abs(y) < 1e-9) {
        ctx.strokeStyle = 'rgba(34,197,94,0.55)';
        ctx.beginPath(); ctx.moveTo(0, q0.y); ctx.lineTo(W, q1.y); ctx.stroke();
      }
    }
    // 原点
    const o = toScreen(0, 0);
    ctx.fillStyle = '#facc15';
    ctx.beginPath(); ctx.arc(o.x, o.y, 2.5, 0, Math.PI * 2); ctx.fill();
    ctx.restore();

    // 工作空间
    if (scene.display.workspace) {
      const b = G.workspaceBounds(scene.workspace);
      const p0 = toScreen(b.min[0], b.max[1]);
      const p1 = toScreen(b.max[0], b.min[1]);
      ctx.fillStyle = 'rgba(148,163,184,0.06)';
      ctx.strokeStyle = 'rgba(148,163,184,0.55)';
      ctx.lineWidth = 1.2;
      ctx.setLineDash([5, 4]);
      ctx.beginPath();
      ctx.rect(p0.x, p0.y, p1.x - p0.x, p1.y - p0.y);
      ctx.fill(); ctx.stroke();
      ctx.setLineDash([]);
      // 工作空间中心十字
      const wc = scene.workspace.center;
      const wq = toScreen(wc[0], wc[1]);
      ctx.strokeStyle = 'rgba(226,232,240,0.55)';
      ctx.lineWidth = 1;
      ctx.beginPath();
      ctx.moveTo(wq.x - 5, wq.y); ctx.lineTo(wq.x + 5, wq.y);
      ctx.moveTo(wq.x, wq.y - 5); ctx.lineTo(wq.x, wq.y + 5);
      ctx.stroke();
    }

    // 各相机视锥的地面投影（8 角点的 XY 凸包）
    for (const cam of scene.cameras) {
      if (!cam.enabled) continue;
      const fc = G.frustumCorners(cam);
      const pts = fc.near.concat(fc.far).map((p) => [p[0], p[1]]);
      const hull = G.convexHull2D(pts);
      if (hull.length >= 3) {
        ctx.beginPath();
        const h0 = toScreen(hull[0][0], hull[0][1]);
        ctx.moveTo(h0.x, h0.y);
        for (let i = 1; i < hull.length; i++) {
          const q = toScreen(hull[i][0], hull[i][1]);
          ctx.lineTo(q.x, q.y);
        }
        ctx.closePath();
        const alpha = scene.selected === cam.id ? 0.10 : 0.035;
        ctx.fillStyle = rgba(cam.color, alpha);
        ctx.fill();
        ctx.strokeStyle = rgba(cam.color, scene.selected === cam.id ? 0.65 : 0.25);
        ctx.lineWidth = scene.selected === cam.id ? 1.5 : 1;
        ctx.stroke();
      }
    }

    // 共视区域地面投影
    if (scene.display.common && scene.common && !scene.common.empty) {
      const hull = G.convexHull2D(scene.common.verts.map((p) => [p[0], p[1]]));
      if (hull.length >= 3) {
        ctx.beginPath();
        const h0 = toScreen(hull[0][0], hull[0][1]);
        ctx.moveTo(h0.x, h0.y);
        for (let i = 1; i < hull.length; i++) {
          const q = toScreen(hull[i][0], hull[i][1]);
          ctx.lineTo(q.x, q.y);
        }
        ctx.closePath();
        ctx.fillStyle = 'rgba(250,204,21,0.16)';
        ctx.fill();
        ctx.strokeStyle = 'rgba(250,204,21,0.85)';
        ctx.lineWidth = 1.4;
        ctx.stroke();
      }
    }

    // 俯视切片热力：只画接近指定高度的体素，直接回答“这一层被几台看到”
    if (scene.display.planHeat && scene.coverage) {
      const z = Number.isFinite(scene.planSliceZ) ? scene.planSliceZ : scene.workspace.center[2];
      const dz = scene.coverage.dz || 0.05;
      const groups = [[], [], [], [], []];
      for (const pt of scene.coverage.points) {
        if (Math.abs(pt.p[2] - z) > dz * 0.55) continue;
        groups[Math.min(4, pt.k)].push(toScreen(pt.p[0], pt.p[1]));
      }
      const palette = [
        null,
        'rgba(56,189,248,0.55)',
        'rgba(52,211,153,0.60)',
        'rgba(251,146,60,0.68)',
        'rgba(250,204,21,0.82)',
      ];
      for (let k = 1; k <= 4; k++) {
        if (!groups[k].length) continue;
        ctx.fillStyle = palette[k];
        ctx.beginPath();
        for (const q of groups[k]) ctx.rect(q.x - 1.5, q.y - 1.5, 3, 3);
        ctx.fill();
      }
      ctx.save();
      ctx.font = '9.5px ui-monospace, Consolas, monospace';
      ctx.textAlign = 'right';
      ctx.fillStyle = 'rgba(203,213,225,0.82)';
      ctx.fillText(`切片 z = ${z.toFixed(2)} m`, W - 8, H - 8);
      // 颜色图例：1–4 台
      const legendColors = ['#38bdf8', '#34d399', '#fb923c', '#facc15'];
      let lx = W - 112;
      const ly = 12;
      ctx.textAlign = 'left';
      ctx.textBaseline = 'middle';
      for (let k = 1; k <= 4; k++) {
        ctx.fillStyle = legendColors[k - 1];
        ctx.fillRect(lx, ly - 4, 8, 8);
        ctx.fillStyle = 'rgba(203,213,225,0.85)';
        ctx.fillText(String(k), lx + 11, ly);
        lx += 24;
      }
      ctx.fillStyle = 'rgba(127,144,168,0.85)';
      ctx.fillText('台', lx - 3, ly);
      ctx.restore();

      // 热力点会盖住共视轮廓，补画一次轮廓
      if (scene.display.common && scene.common && !scene.common.empty) {
        const hull = G.convexHull2D(scene.common.verts.map((p) => [p[0], p[1]]));
        if (hull.length >= 3) {
          ctx.beginPath();
          const h0 = toScreen(hull[0][0], hull[0][1]);
          ctx.moveTo(h0.x, h0.y);
          for (let i = 1; i < hull.length; i++) {
            const q = toScreen(hull[i][0], hull[i][1]);
            ctx.lineTo(q.x, q.y);
          }
          ctx.closePath();
          ctx.strokeStyle = 'rgba(250,204,21,0.9)';
          ctx.lineWidth = 1.4;
          ctx.stroke();
        }
      }
    }

    // 相机标记与朝向
    for (const cam of scene.cameras) {
      const p = toScreen(cam.pos[0], cam.pos[1]);
      const sel = scene.selected === cam.id;
      const r = sel ? 9 : 7.5;
      ctx.beginPath();
      ctx.arc(p.x, p.y, r, 0, Math.PI * 2);
      ctx.fillStyle = cam.enabled ? cam.color : 'rgba(100,116,139,0.5)';
      ctx.fill();
      ctx.lineWidth = sel ? 2.2 : 1;
      ctx.strokeStyle = sel ? '#f8fafc' : 'rgba(7,11,18,0.9)';
      ctx.stroke();
      ctx.fillStyle = cam.enabled ? '#081018' : '#cbd5e1';
      ctx.font = '600 10px ui-monospace, Consolas, monospace';
      ctx.textAlign = 'center';
      ctx.textBaseline = 'middle';
      ctx.fillText(String(cam.id + 1), p.x, p.y + 0.5);
      ctx.textAlign = 'start';
      ctx.textBaseline = 'alphabetic';
      // yaw 箭头
      const yaw = (cam.yaw || 0) * Math.PI / 180;
      const len = Math.max(18, Math.min(46, 0.45 * plan.scale));
      const ex = p.x + Math.cos(yaw) * len;
      const ey = p.y - Math.sin(yaw) * len;
      ctx.strokeStyle = rgba(cam.color, cam.enabled ? 0.95 : 0.4);
      ctx.lineWidth = sel ? 2.2 : 1.5;
      ctx.beginPath(); ctx.moveTo(p.x, p.y); ctx.lineTo(ex, ey); ctx.stroke();
      // 箭头
      const ang = Math.atan2(ey - p.y, ex - p.x);
      ctx.beginPath();
      ctx.moveTo(ex, ey);
      ctx.lineTo(ex - Math.cos(ang - 0.45) * 7, ey - Math.sin(ang - 0.45) * 7);
      ctx.lineTo(ex - Math.cos(ang + 0.45) * 7, ey - Math.sin(ang + 0.45) * 7);
      ctx.closePath();
      ctx.fillStyle = rgba(cam.color, cam.enabled ? 0.95 : 0.4);
      ctx.fill();
    }

    // 比例尺
    const targetPx = 80;
    let unit = niceStep(plan.scale, targetPx);
    const barPx = unit * plan.scale;
    const bx = 12, by = H - 16;
    ctx.strokeStyle = 'rgba(203,213,225,0.8)';
    ctx.lineWidth = 1.4;
    ctx.beginPath();
    ctx.moveTo(bx, by); ctx.lineTo(bx + barPx, by);
    ctx.moveTo(bx, by - 4); ctx.lineTo(bx, by + 4);
    ctx.moveTo(bx + barPx, by - 4); ctx.lineTo(bx + barPx, by + 4);
    ctx.stroke();
    ctx.fillStyle = 'rgba(203,213,225,0.85)';
    ctx.font = '10px ui-monospace, Consolas, monospace';
    ctx.fillText(`${unit} m`, bx + barPx + 6, by + 4);

    return tf;
  }

  return {
    NEAR_Z, VFOV,
    createOrbit, buildView, orbitBy, panBy, zoomBy, fitOrbit,
    drawScene3D, drawPlanView, fitPlan, planTransform,
    frustumFaces, rgba, isInsideFaces,
  };
});
