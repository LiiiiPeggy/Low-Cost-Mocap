#!/usr/bin/env node
/* Mocap_sim · 几何核心自检（无浏览器）
 * 运行：node Mocap_sim/selftest.js
 */
'use strict';

const G = require('./js/geom.js');

let pass = 0, fail = 0;
const failures = [];

function check(name, cond, detail) {
  if (cond) {
    pass++;
  } else {
    fail++;
    failures.push(name + (detail ? '  [' + detail + ']' : ''));
    console.error('FAIL  ' + name + (detail ? '  [' + detail + ']' : ''));
  }
}

function near(a, b, tol) {
  return Math.abs(a - b) <= (tol === undefined ? 1e-6 : tol);
}

function nearVec(a, b, tol) {
  return a.length === b.length && a.every((v, i) => near(v, b[i], tol));
}

function section(title) {
  console.log('\n== ' + title + ' ==');
}

// ---------------------------------------------------------------- 基向量
section('相机基向量');
{
  const b = G.cameraBasis({ yaw: 0, pitch: 0, roll: 0 });
  check('yaw=0 pitch=0 forward=+X', nearVec(b.f, [1, 0, 0]));
  check('yaw=0 pitch=0 right=-Y', nearVec(b.r, [0, -1, 0]));
  check('yaw=0 pitch=0 down=-Z', nearVec(b.d, [0, 0, -1]));

  const b2 = G.cameraBasis({ yaw: 90, pitch: 0, roll: 0 });
  check('yaw=90 forward=+Y', nearVec(b2.f, [0, 1, 0]));
  check('yaw=90 right=+X', nearVec(b2.r, [1, 0, 0]));
  check('yaw=90 down=-Z', nearVec(b2.d, [0, 0, -1]));

  const b3 = G.cameraBasis({ yaw: 0, pitch: 90, roll: 0 });
  check('pitch=90 forward=-Z', nearVec(b3.f, [0, 0, -1]));
  check('pitch=90 right=-Y', nearVec(b3.r, [0, -1, 0]));
  check('pitch=90 down=-X', nearVec(b3.d, [-1, 0, 0]));

  // 正交右手系：r × d = f
  const rd = G.vCross(b3.r, b3.d);
  check('基向量满足 r × d = f', nearVec(rd, b3.f));

  // roll=90 时 right 转向 down
  const b4 = G.cameraBasis({ yaw: 0, pitch: 0, roll: 90 });
  check('roll=90 right=down', nearVec(b4.r, [0, 0, -1]));
  check('roll=90 down=-right', nearVec(b4.d, [0, 1, 0]));
}

// ---------------------------------------------------------------- 内参边界
section('内参 → 像平面边界');
{
  const ib = G.imageBounds({ fx: 800, fy: 700, cx: 700, cy: 300, W: 1280, H: 720 });
  check('非对称主点 xL', near(ib.xL, -700 / 800));
  check('非对称主点 xR', near(ib.xR, 580 / 800));
  check('非对称主点 yT', near(ib.yT, -300 / 700));
  check('非对称主点 yB', near(ib.yB, 420 / 700));
  check('水平视场（非对称主点）',
    near(ib.hFov, (Math.atan(700 / 800) + Math.atan(580 / 800)) * 180 / Math.PI));
  check('垂直视场（非对称主点）',
    near(ib.vFov, (Math.atan(300 / 700) + Math.atan(420 / 700)) * 180 / Math.PI));
  const ib2 = G.imageBounds({ fx: 500, fy: 500, cx: 1000, cy: 360, W: 1280, H: 720 });
  check('极端主点 hFov 使用左右半角之和',
    near(ib2.hFov, (Math.atan(1000 / 500) + Math.atan(280 / 500)) * 180 / Math.PI));
}

// ---------------------------------------------------------------- 视锥
section('视锥角点与半空间');
{
  const cam = {
    pos: [0, 0, 1], yaw: 0, pitch: 90, roll: 0,
    fx: 1, fy: 1, W: 2, H: 2, cx: 1, cy: 1, near: 0.1, far: 10,
  };
  const fc = G.frustumCorners(cam);
  const nearCorner = fc.near[0];
  const pc = G.projectToCamera(cam, nearCorner);
  check('近平面角点深度 = near', near(pc.z, 0.1));
  check('近平面左上角 x/z = xL', near(pc.x, -1));
  check('近平面左上角 y/z = yT', near(pc.y, -1));
  const farPc = G.projectToCamera(cam, fc.far[2]);
  check('远平面右下角深度 = far', near(farPc.z, 10));
  check('远平面右下角 x/z = xR', near(farPc.x, 1));
  check('远平面右下角 y/z = yB', near(farPc.y, 1));

  const planes = G.frustumPlanes(cam);
  check('光轴 1 m 处点在视锥内', G.pointInFrustum(cam, [0, 0, 0], planes));
  check('近平面后方点不在视锥内', !G.pointInFrustum(cam, [0, 0, 1.05], planes));
  check('远处超 far 点不在视锥内', !G.pointInFrustum(cam, [0, 0, -20], planes));

  // 每个角点都应在六个半空间内
  let allInside = true;
  for (const p of fc.near.concat(fc.far)) {
    if (!G.pointInFrustum(cam, p, planes)) allInside = false;
  }
  check('8 个角点均满足半空间约束', allInside);
}

// ---------------------------------------------------------------- 盒裁剪
section('盒体裁剪与体积');
{
  const unit = G.boxPolyhedron({ center: [0.5, 0.5, 0.5], size: [1, 1, 1] });
  check('单位盒体积 = 1', near(unit.volume, 1, 1e-9));

  let faces = G.boxFaces({ min: [0, 0, 0], max: [1, 1, 1] });
  faces = G.clipPolyhedron(faces, [1, 0, 0], 0.25);
  const half = G.polyhedronInfo(faces);
  check('x >= 0.25 裁剪后体积 = 0.75', near(half.volume, 0.75, 1e-9));
  check('裁剪后 AABB min.x = 0.25', near(half.bounds.min[0], 0.25, 1e-9));

  // 对角平面 x+y+z = 1.5 恰好过单位立方体中心，两半体积均为 0.5
  let f2 = G.boxFaces({ min: [0, 0, 0], max: [1, 1, 1] });
  f2 = G.clipPolyhedron(f2, [1, 1, 1], 1.5);
  const diag = G.polyhedronInfo(f2);
  check('对角裁剪体积 = 0.5', near(diag.volume, 0.5, 1e-9), 'got ' + diag.volume);

  // 完全保留 / 完全剔除
  const keep = G.clipPolyhedron(G.boxFaces({ min: [0, 0, 0], max: [1, 1, 1] }), [1, 0, 0], -5);
  check('平面不切割时保留 6 个面', keep.length === 6);
  const drop = G.clipPolyhedron(G.boxFaces({ min: [0, 0, 0], max: [1, 1, 1] }), [1, 0, 0], 5);
  check('平面完全在外侧时结果为空', drop.length === 0);
}

// ---------------------------------------------------------------- 共视体积解析解
section('共视体积（解析可验证）');
{
  // 相机在 z=1 垂直向下，90° 视锥，工作空间 [-1,1]^2 × [0,2]
  // 近平面 0.1 时，可见区域 z ∈ [0,0.9]，半宽 = 1-z
  // V = ∫0^0.9 4(1-z)^2 dz = 4/3 · (1 - 0.1^3) = 1.332
  const cam = {
    pos: [0, 0, 1], yaw: 0, pitch: 90, roll: 0,
    fx: 1, fy: 1, W: 2, H: 2, cx: 1, cy: 1, near: 0.1, far: 10,
  };
  const ws = { center: [0, 0, 1], size: [2, 2, 2] };
  const common = G.intersectFrustums([cam], ws);
  check('单相机共视体积 = 1.332', near(common.volume, 4 / 3 * (1 - 0.001), 2e-3),
    'got ' + common.volume.toFixed(6));
  check('单相机共视 AABB z 下限 = 0', near(common.bounds.min[2], 0, 1e-6));
  check('单相机共视 AABB z 上限 = 0.9', near(common.bounds.max[2], 0.9, 1e-6));

  // 两台相机从左右对看，共视区域应小于单台
  const camL = {
    pos: [-1, 0, 1], yaw: 0, pitch: 0, roll: 0,
    fx: 1, fy: 1, W: 2, H: 2, cx: 1, cy: 1, near: 0.1, far: 10,
  };
  const camR = {
    pos: [1, 0, 1], yaw: 180, pitch: 0, roll: 0,
    fx: 1, fy: 1, W: 2, H: 2, cx: 1, cy: 1, near: 0.1, far: 10,
  };
  const both = G.intersectFrustums([camL, camR], { center: [0, 0, 1], size: [2, 2, 2] });
  check('对置双相机共视非空', !both.empty);
  check('对置双相机共视体积小于单台', both.volume < G.intersectFrustums([camL], { center: [0, 0, 1], size: [2, 2, 2] }).volume);

  // 无交集：相机在 x=2 朝 +X，近平面已越过工作空间 x <= 0.5
  const away = {
    pos: [2, 0, 1], yaw: 0, pitch: 0, roll: 0,
    fx: 1, fy: 1, W: 2, H: 2, cx: 1, cy: 1, near: 0.1, far: 0.5,
  };
  const empty = G.intersectFrustums([away], { center: [0, 0, 0.5], size: [1, 1, 1] });
  check('视锥完全离开工作空间时为空', empty.empty && empty.volume === 0);
}

// ---------------------------------------------------------------- 体素覆盖
section('体素覆盖');
{
  const cam = {
    pos: [0, 0, 1], yaw: 0, pitch: 90, roll: 0,
    fx: 1, fy: 1, W: 2, H: 2, cx: 1, cy: 1, near: 0.1, far: 10,
  };
  const ws = { center: [0, 0, 0.5], size: [0.4, 0.4, 0.4] };
  const cov = G.voxelCoverage([cam], ws, 5000);
  check('单相机全覆盖：counts[1] = total', cov.counts[1] === cov.total,
    'counts=' + JSON.stringify(cov.counts));
  check('覆盖率 ≥1 台 = 100%', near(cov.atLeastPct[1], 1));
  check('体素体积 × 总数 = 工作空间体积', near(cov.cellVol * cov.total, 0.4 * 0.4 * 0.4, 1e-9));

  // 相机只覆盖一半：用半空间近似检验计数范围
  const off = Object.assign({}, cam, { pos: [0.5, 0, 1] });
  const cov2 = G.voxelCoverage([off], ws, 5000);
  check('偏移相机覆盖率介于 0 与 100% 之间', cov2.atLeastPct[1] > 0 && cov2.atLeastPct[1] < 1,
    'pct=' + cov2.atLeastPct[1]);
}

// ---------------------------------------------------------------- 标定解析
section('标定 JSON 解析');
{
  const cam = {
    pos: [1.2, -0.7, 2.1], yaw: 37, pitch: 24, roll: -11,
    fx: 700, fy: 710, cx: 650, cy: 370, W: 1280, H: 720,
  };
  const Rwc = G.camToWorldFromPose(cam);
  const R = G.transpose3(Rwc);
  const t = G.vMul(G.matVec3(R, cam.pos), -1);

  const parsed = G.parseExtrinsicsJson({ cameras: { '0': { R, t } } });
  check('外参解析：相机数 = 1', parsed && Object.keys(parsed.cameras).length === 1);
  const p = parsed.cameras['0'];
  check('外参解析：位置一致', nearVec(p.pos, cam.pos, 1e-9));
  check('外参解析：yaw 一致', near(p.yaw, cam.yaw, 1e-7), 'got ' + p.yaw);
  check('外参解析：pitch 一致', near(p.pitch, cam.pitch, 1e-7), 'got ' + p.pitch);
  check('外参解析：roll 一致', near(p.roll, cam.roll, 1e-7), 'got ' + p.roll);

  const parsed2 = G.parseExtrinsicsJson({
    cameras: { '0': { cam_to_world: { R_wc: Rwc, t_wc: cam.pos } } },
  });
  check('cam_to_world 解析：yaw 一致', near(parsed2.cameras['0'].yaw, cam.yaw, 1e-7));
  check('cam_to_world 解析：R_wc 与输入一致',
    parsed2.cameras['0'].R_wc.every((row, i) => row.every((v, j) => near(v, Rwc[i][j], 1e-9))));
  check('R/t 解析：R_wc 与输入一致',
    p.R_wc.every((row, i) => row.every((v, j) => near(v, Rwc[i][j], 1e-9))));
  const rebuilt = G.camToWorldFromPose(p);
  check('camToWorldFromPose 与解析 R_wc 一致',
    rebuilt.every((row, i) => row.every((v, j) => near(v, Rwc[i][j], 1e-9))));

  const parsed3 = G.parseExtrinsicsJson({
    cameras: { '0': { R_cam_to_world: Rwc, R, t } },
  });
  check('R_cam_to_world 缺 centre 时回退 R/t',
    parsed3 && nearVec(parsed3.cameras['0'].pos, cam.pos, 1e-9));

  const intr = G.parseIntrinsicsJson({
    schema: 'lowcost-mocap/intrinsics',
    cameras: {
      '0': { K: [[700, 0, 650], [0, 710, 370], [0, 0, 1]], image_size: [1280, 720] },
      '1': { focal_px: [800, 801], principal_point_px: [640, 360], image_size: [1280, 720] },
    },
  });
  check('内参解析：相机数 = 2', intr && Object.keys(intr).length === 2);
  check('内参解析：fx = 700', near(intr['0'].fx, 700));
  check('内参解析：cx = 650', near(intr['0'].cx, 650));
  check('内参解析：focal_px 兼容路径', near(intr['1'].fy, 801));
  check('内参解析拒绝负焦距',
    G.parseIntrinsicsJson({ cameras: { '0': { K: [[-700, 0, 640], [0, 700, 360], [0, 0, 1]] } } }) === null);

  const embedded = G.parseIntrinsicsJson({
    intrinsics: { '0': { K: [[700, 0, 650], [0, 710, 370], [0, 0, 1]], image_size: [1280, 720] } },
    cameras: { '0': { R: [[1, 0, 0], [0, 1, 0], [0, 0, 1]], t: [0, 0, 0] } },
  });
  check('内嵌 intrinsics 解析：fx = 700', embedded && near(embedded['0'].fx, 700));
  check('内嵌 intrinsics 解析：cx = 650', embedded && near(embedded['0'].cx, 650));

  const topDown = { pos: [0, 0, 2], yaw: 85.3, pitch: 78.4, roll: 0 };
  const Rtop = G.camToWorldFromPose(topDown);
  const back = G.parsePoseFromRwc(Rtop, topDown.pos);
  check('俯视相机位姿往返', near(back.yaw, topDown.yaw, 1e-6) && near(back.pitch, topDown.pitch, 1e-6));
}

// ---------------------------------------------------------------- 其它
section('二维凸包与格式化');
{
  const hull = G.convexHull2D([[0, 0], [1, 0], [1, 1], [0, 1], [0.5, 0.5]]);
  check('正方形点集凸包 = 4 点', hull.length === 4);
  check('formatMeters 1.2 → 1.20 m', G.formatMeters(1.2) === '1.20 m');
  check('formatMeters 0.25 → 25.0 cm', G.formatMeters(0.25) === '25.0 cm');
}

// ---------------------------------------------------------------- 渲染视图基
section('渲染视图基与内部判定');
{
  const RR = require('./js/render.js');
  for (const el of [-Math.PI / 2, -0.55, Math.PI / 2]) {
    const view = RR.buildView({ az: -2.25, el, dist: 5, target: [0, 0, 0] }, 800, 600);
    const cr = G.vCross(view.right, view.up);
    check(`视图基 right × up = -forward（el=${el.toFixed(2)}）`,
      nearVec(cr, G.vMul(view.forward, -1)));
  }
  const box = G.boxPolyhedron({ center: [0, 0, 0], size: [2, 2, 2] });
  check('盒内点判定为内部', RR.isInsideFaces(box.faceInfo, [0, 0, 0]));
  check('盒外点判定为外部', !RR.isInsideFaces(box.faceInfo, [2, 0, 0]));
}

console.log('\n----------------------------------------');
console.log(`Mocap_sim geom selftest: ${pass}/${pass + fail} passed`);
if (fail) {
  console.log('Failures:');
  failures.forEach((f) => console.log('  - ' + f));
  process.exit(1);
}
