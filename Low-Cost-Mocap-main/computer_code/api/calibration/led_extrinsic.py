"""LED 板多相机世界系外参：单 LED 相对位姿 + 三点板米制 BA。

标定物：90/90/150 mm 等腰三角形 IR LED 板（钝角构型，底边比腰长）。
- L0：两条 90 mm 腰的公共顶点，即 150 mm 底边的对顶点。
- L1/L2：150 mm 底边两端，物理身份不可区分。
- 世界系：基准摆位的 L0 为原点，X 沿 L1→L2，Z 为板面法向（朝相机/向上），
  Y = Z × X；单位米。

三阶段：
1. 单 LED 多位置：每台相机每个摆位只看到一个点，按摆位天然对应；
   相机对 ``findEssentialMat`` + ``recoverPose`` 得到相对旋转和单位平移，
   组成参考相机连通图。
2. 三点 LED 板：用极线约束完成跨相机点对应，三角化后按三维边长识别
   150 mm 底边（L0 是底边对顶点，即两条 90 mm 腰的公共顶点），
   由已知边长恢复每个相机对的米制尺度，再联合 BA（参考相机固定，板尺寸固定）。
3. 基准摆位的板坐标系直接作为世界系；支持全局 180° 和人工方向确认。

坐标约定统一为 ``X_cam = R @ X_world + t``，投影使用原始像素、K、D；
DLT 使用 ``undistortPoints(..., P=K)`` 得到的理想像素，原始点只去畸变一次。
"""
from __future__ import annotations

import itertools
import math
from dataclasses import dataclass

import cv2
import numpy as np

# 等腰三角形灯板：底边 150 mm，两条腰各 90 mm（钝角构型，顶角约 112.9°）。
# 唯一可辨边是「底边」（150 mm），两条腰等长不可区分。
TRIANGLE_BASE_M = 0.150
TRIANGLE_LEG_M = 0.090
_BASE_HALF = TRIANGLE_BASE_M / 2.0
_APEX_H = math.sqrt(TRIANGLE_LEG_M ** 2 - _BASE_HALF ** 2)   # ≈ 0.049749 m

# 世界/板坐标系下的三点：L0 原点，X 沿 L1→L2，Y 从底边中点指向 L0，Z=法向
BOARD_POINTS = np.array([
    [0.0, 0.0, 0.0],                       # L0（两条腰的公共顶点）
    [-_BASE_HALF, -_APEX_H, 0.0],          # L1（底边端点）
    [_BASE_HALF, -_APEX_H, 0.0],           # L2（底边端点）
], np.float64)
# 必须升序：_shape_residual 用 argsort 后的 observed 与之对齐
EXPECTED_EDGES_M = np.array([TRIANGLE_LEG_M, TRIANGLE_LEG_M, TRIANGLE_BASE_M])


class LedExtrinsicError(RuntimeError):
    pass


# ---------------------------------------------------------------------------
# 基础几何
# ---------------------------------------------------------------------------
def _as_K_D(entry) -> tuple[np.ndarray, np.ndarray]:
    if isinstance(entry, dict):
        K = np.asarray(entry["K"], np.float64)
        D = np.asarray(entry.get("D", np.zeros(5)), np.float64).reshape(-1)
    elif isinstance(entry, np.ndarray) and entry.shape == (3, 3):
        K = np.asarray(entry, np.float64)
        D = np.zeros(5, np.float64)
    else:
        K, D = entry
        K = np.asarray(K, np.float64)
        D = np.asarray(D, np.float64).reshape(-1)
    if K.shape != (3, 3):
        raise LedExtrinsicError("内参 K 不是 3x3")
    return K, D


def _normalized(points, K, D) -> np.ndarray:
    p = np.asarray(points, np.float64).reshape(-1, 1, 2)
    return cv2.undistortPoints(p, K, D).reshape(-1, 2)


def _ideal(points, K, D) -> np.ndarray:
    """原始像素 → 去畸变理想像素；只在这里做一次。"""
    p = np.asarray(points, np.float64).reshape(-1, 1, 2)
    return cv2.undistortPoints(p, K, D, None, K).reshape(-1, 2)


def _project(K, D, R, t, X) -> np.ndarray:
    proj, _ = cv2.projectPoints(
        np.asarray(X, np.float64).reshape(-1, 1, 3),
        cv2.Rodrigues(np.asarray(R, np.float64))[0],
        np.asarray(t, np.float64).reshape(3, 1), K, D)
    return proj.reshape(-1, 2)


def _skew(v):
    x, y, z = [float(v) for v in np.asarray(v).reshape(3)]
    return np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]], np.float64)


def fundamental(R, t, K0, K1) -> np.ndarray:
    """X1 = R X0 + t 下的像素基础矩阵。"""
    E = _skew(t) @ R
    return np.linalg.inv(K1).T @ E @ np.linalg.inv(K0)


def _sampson(F, p0, p1) -> np.ndarray:
    """逐点 Sampson 距离（像素），输入原始像素。"""
    a = np.asarray(p0, np.float64).reshape(-1, 2)
    b = np.asarray(p1, np.float64).reshape(-1, 2)
    h0 = np.c_[a, np.ones(len(a))]
    h1 = np.c_[b, np.ones(len(b))]
    Fa = (F @ h0.T).T
    Ftb = (F.T @ h1.T).T
    num = np.sum(h1 * Fa, axis=1) ** 2
    den = Fa[:, 0] ** 2 + Fa[:, 1] ** 2 + Ftb[:, 0] ** 2 + Ftb[:, 1] ** 2
    return np.sqrt(num / np.maximum(den, 1e-12))


def _compose(Ra, ta, Rb, tb):
    """X_b = Rb X_a + tb; X_c = Ra X_b + ta。"""
    return Ra @ Rb, Ra @ tb + ta


def _umeyama(src, dst, with_scale=True):
    """最小二乘相似变换：dst ≈ s R src + t，R 为合法旋转。"""
    src = np.asarray(src, np.float64)
    dst = np.asarray(dst, np.float64)
    mu_s, mu_d = src.mean(0), dst.mean(0)
    S, D = src - mu_s, dst - mu_d
    cov = D.T @ S / max(len(src), 1)
    U, sv, Vt = np.linalg.svd(cov)
    fix = np.eye(3)
    if np.linalg.det(U) * np.linalg.det(Vt) < 0:
        fix[2, 2] = -1.0
    R = U @ fix @ Vt
    s = float(np.trace(np.diag(sv) @ fix)
              / max(np.mean(np.sum(S ** 2, 1)), 1e-12))
    if not with_scale:
        s = 1.0
    t = mu_d - s * (R @ mu_s)
    return s, R, t


def _triangulate_pair(P0, P1, x0, x1):
    A = np.vstack([
        x0[0] * P0[2] - P0[0], x0[1] * P0[2] - P0[1],
        x1[0] * P1[2] - P1[0], x1[1] * P1[2] - P1[1],
    ])
    _, _, Vt = np.linalg.svd(A)
    X = Vt[-1]
    if abs(X[3]) < 1e-12:
        raise LedExtrinsicError("三角化失败（齐次坐标接近 0）")
    return X[:3] / X[3]


def _triangulate_many(observations, poses, intr):
    """多相机 DLT。observations: {cam: [(x,y),...]}，poses: {cam:(R,t)}。"""
    rows = []
    n = None
    for cam, pts in observations.items():
        pts = np.asarray(pts, np.float64).reshape(-1, 2)
        n = len(pts) if n is None else n
        K, D = intr[cam]
        R, t = poses[cam]
        P = K @ np.c_[R, t]
        ideal = _ideal(pts, K, D)
        for (x, y) in ideal:
            rows.append(x * P[2] - P[0])
            rows.append(y * P[2] - P[1])
    if n is None or len(observations) < 2 or len(rows) < 4:
        raise LedExtrinsicError("三角化观测不足")
    _, _, Vt = np.linalg.svd(np.asarray(rows, np.float64))
    X = Vt[-1]
    if abs(X[3]) < 1e-12:
        raise LedExtrinsicError("三角化失败")
    return X[:3] / X[3]


def _triangle_edges(X) -> np.ndarray:
    X = np.asarray(X, np.float64).reshape(3, 3)
    return np.array([np.linalg.norm(X[0] - X[1]),
                     np.linalg.norm(X[1] - X[2]),
                     np.linalg.norm(X[2] - X[0])])


def _shape_residual(X) -> tuple[float, float, int]:
    """返回 (归一化形状残差, 尺度, 底边索引)。底边索引为边 (i,j) 的编号。"""
    d = _triangle_edges(X)
    order = np.argsort(d)
    observed = d[order]
    expected = EXPECTED_EDGES_M
    s = float(np.dot(observed, expected) / max(np.dot(observed, observed), 1e-18))
    resid = float(np.linalg.norm(s * observed - expected)
                  / max(np.linalg.norm(expected), 1e-12))
    # 底边(150 mm)是 triangle_edges 里的最大边；两条腰等长，只有底边可唯一识别
    edge_index = int(np.argmax(d))
    return resid, s, edge_index


def _reorder_by_base_edge(pts, edge_index):
    """把三点重排为 [底边对顶点(L0), 底边端点 a, 底边端点 b]；支持 2D/3D。"""
    i, j, k = ((0, 1, 2), (1, 2, 0), (2, 0, 1))[edge_index]
    p = np.asarray(pts, np.float64)
    return p[[k, i, j]]


def _fit_board_pose(X, board_points=BOARD_POINTS, *, scale=True):
    """拟合 X ≈ s R BOARD + t；返回 s,R,t 和残差。"""
    s, R, t = _umeyama(board_points, X, with_scale=scale)
    rep = s * (R @ board_points.T).T + t
    rms = float(np.sqrt(np.mean(np.sum((rep - X) ** 2, axis=1))))
    return s, R, t, rms


# ---------------------------------------------------------------------------
# 阶段 1：单 LED 相对位姿
# ---------------------------------------------------------------------------
@dataclass
class RelativeEdge:
    a: int
    b: int
    R: np.ndarray       # X_b = R X_a + t
    t: np.ndarray
    inliers: int
    sampson: float
    points: int


def _pair_relative(p_a, p_b, K_a, D_a, K_b, D_b) -> RelativeEdge | None:
    na = _normalized(p_a, K_a, D_a)
    nb = _normalized(p_b, K_b, D_b)
    if len(na) < 5:
        return None
    f = 0.5 * (float(K_a[0, 0]) + float(K_b[0, 0]))
    E, mask = cv2.findEssentialMat(
        na, nb, np.eye(3), method=cv2.RANSAC, prob=0.999,
        threshold=1.0 / max(f, 1e-6))
    if E is None or np.asarray(E).shape != (3, 3):
        return None
    m = (mask.ravel() > 0) if mask is not None else np.ones(len(na), bool)
    if m.sum() < 5:
        return None
    _, R, t, m2 = cv2.recoverPose(E, na, nb, np.eye(3),
                                  mask=m.astype(np.uint8))
    good = m & (m2.ravel() > 0)
    if good.sum() < 5:
        return None
    F = fundamental(R, t.ravel(), K_a, K_b)
    samp = _sampson(F, np.asarray(p_a)[good], np.asarray(p_b)[good])
    return RelativeEdge(int(-1), int(-1), R, t.ravel(), int(good.sum()),
                        float(samp.mean()), int(len(na)))


def relative_poses_from_single(single_obs: dict, intrinsics: dict, *,
                               ref_camera: int | None = None) -> dict:
    """单 LED 多位置 → 参考相机系下的旋转和单位平移。

    single_obs: {placement_id: {camera: (x,y)}}；每台相机每个摆位最多一个点。
    返回 {"poses": {cam:(R,t)}, "edges": {...}, "reference_camera": ref}
    平移尺度是任意的，只保证方向；米制尺度由三点板阶段恢复。
    """
    cams = sorted({int(c) for dets in single_obs.values() for c in dets
                   if dets[c] is not None})
    if len(cams) < 2:
        raise LedExtrinsicError("单 LED 观测至少需要 2 台相机")
    ref = int(ref_camera if ref_camera is not None else cams[0])
    if ref not in cams:
        raise LedExtrinsicError("参考相机 %d 没有单 LED 观测" % ref)
    intr = {c: _as_K_D(intrinsics[c]) for c in cams}

    edges: dict[tuple[int, int], RelativeEdge] = {}
    for a, b in itertools.combinations(cams, 2):
        pa, pb = [], []
        for dets in single_obs.values():
            if dets.get(a) is None or dets.get(b) is None:
                continue
            pa.append(dets[a])
            pb.append(dets[b])
        if len(pa) < 5:
            continue
        e = _pair_relative(np.asarray(pa), np.asarray(pb),
                           *intr[a], *intr[b])
        if e is not None:
            e.a, e.b = a, b
            edges[(a, b)] = e

    # 以“最大内点数”为权重的 BFS；直接边会被优先使用。
    adj: dict[int, list[tuple[int, bool, RelativeEdge]]] = {c: [] for c in cams}
    for (a, b), e in edges.items():
        adj[a].append((b, False, e))       # X_b = R X_a + t
        Rinv = e.R.T
        tinv = -Rinv @ e.t
        adj[b].append((a, True, RelativeEdge(b, a, Rinv, tinv,
                                             e.inliers, e.sampson, e.points)))

    poses = {ref: (np.eye(3), np.zeros(3))}
    parent: dict[int, int] = {}
    while True:
        candidates = []
        for src, (_R, _t) in poses.items():
            for dst, _inv, e in adj[src]:
                if dst in poses:
                    continue
                # 直接连参考相机优先，其次内点多
                direct = 0 if src == ref else 1
                candidates.append(((direct, -e.inliers, e.sampson), src, dst, e))
        if not candidates:
            break
        _, src, dst, e = min(candidates, key=lambda x: x[0])
        Rs, ts = poses[src]
        poses[dst] = _compose(e.R, e.t, Rs, ts)
        parent[dst] = src
    missing = [c for c in cams if c not in poses]
    if missing:
        raise LedExtrinsicError("单 LED 相对位姿图不连通：%s" % missing)

    out_edges = {}
    for (a, b), e in edges.items():
        out_edges["%d->%d" % (a, b)] = {
            "R": e.R.tolist(), "t_unit": e.t.tolist(),
            "inliers": e.inliers, "points": e.points,
            "sampson_px": round(e.sampson, 4),
        }
    return {"poses": poses, "edges": out_edges, "reference_camera": ref,
            "parents": parent}


# ---------------------------------------------------------------------------
# 阶段 2：三点板对应、米制尺度
# ---------------------------------------------------------------------------
def _permutations():
    return list(itertools.permutations(range(3)))


_PERMS = _permutations()


def _pair_board_match(pts_a, pts_b, R, t, K_a, D_a, K_b, D_b):
    """两相机三点对应：返回 (best_perm_b, X3_unit, shape_residual, epi_px)。"""
    pa = np.asarray(pts_a, np.float64).reshape(3, 2)
    pb = np.asarray(pts_b, np.float64).reshape(3, 2)
    F = fundamental(R, t, K_a, K_b)
    best = None
    for perm in _PERMS:
        qb = pb[list(perm)]
        epi = _sampson(F, pa, qb)
        if epi.max() > 12.0:            # 明显不符合极线，直接跳过
            continue
        X = []
        try:
            for k in range(3):
                X.append(_triangulate_pair(
                    K_a @ np.c_[np.eye(3), np.zeros(3)],
                    K_b @ np.c_[R, t],
                    _ideal(pa[k:k + 1], K_a, D_a)[0],
                    _ideal(qb[k:k + 1], K_b, D_b)[0]))
        except LedExtrinsicError:
            continue
        X = np.asarray(X)
        shape, scale, _base = _shape_residual(X)
        score = shape + 0.01 * float(epi.mean())
        if best is None or score < best[0]:
            best = (score, perm, X, shape, float(epi.mean()), scale)
    return None if best is None else best[1:]


def _estimate_edge_scales(board_obs, poses, intr, ref: int):
    """对每个相机对，用三点板恢复 t_unit 的米制比例。"""
    scales: dict[tuple[int, int], list[float]] = {}
    methods: dict[tuple[int, int], dict] = {}
    cams = sorted(poses)
    for a, b in itertools.combinations(cams, 2):
        # 使用 a 为父、b 为子；a→b 的相对位姿由 poses 组合
        Ra, ta = poses[a]
        Rb, tb = poses[b]
        R_ba = Rb @ Ra.T
        t_ba = tb - R_ba @ ta          # X_b = R_ba X_a + t_ba
        vals = []
        for dets in board_obs.values():
            if a not in dets or b not in dets:
                continue
            if len(dets[a]) < 3 or len(dets[b]) < 3:
                continue
            res = _pair_board_match(dets[a], dets[b], R_ba, t_ba,
                                    *intr[a], *intr[b])
            if res is None:
                continue
            _perm, X, shape, epi, s = res
            if shape > 0.25 or epi > 5.0:
                continue
            vals.append(float(s))
        if vals:
            arr = np.asarray(vals, np.float64)
            med = float(np.median(arr))
            if med > 0:
                scales[(a, b)] = [med]
                methods["%d->%d" % (a, b)] = {
                    "scale_m_per_unit": med, "samples": len(vals),
                    "spread": float(np.median(np.abs(arr - med)))}
    return scales, methods


def _metric_poses(unit: dict, scales: dict, parents: dict, ref: int):
    """用每条边恢复的米制比例组合相机平移。"""
    cams = sorted(unit)
    default = float(np.median([v[0] for v in scales.values()])) \
        if scales else 1.0
    poses = {ref: (np.eye(3), np.zeros(3))}
    order = [ref]
    while len(order) < len(cams):
        progressed = False
        for c in cams:
            if c in poses or c not in parents:
                continue
            p = parents[c]
            if p not in poses:
                continue
            Rp, tp = poses[p]
            Rc, tc = unit[c]
            # unit[c] 是相对参考相机；换算成相对父相机的增量
            R_pc = Rc @ Rp.T
            t_pc_unit = tc - R_pc @ tp
            # 更稳妥：直接用父子边比例；没有则全局中位数
            s = scales.get((p, c), scales.get((c, p), [default]))[0]
            poses[c] = _compose(R_pc, s * t_pc_unit, Rp, tp)
            order.append(c)
            progressed = True
        if not progressed:
            break
    if len(poses) != len(cams):
        # 无树关系时退回参考系单位平移（BA 仍可修正）
        for c in cams:
            if c not in poses:
                Rc, tc = unit[c]
                poses[c] = (Rc, default * tc)
    return poses


def _assign_board_placement(dets, poses, intr, *, anchor=None):
    """为一个摆位确定跨相机三点对应；返回 {cam:[p0,p1,p2]} 或 None。"""
    cams = [c for c in sorted(dets) if len(dets[c]) == 3]
    if len(cams) < 2:
        return None
    anchor = anchor if anchor in cams else cams[0]
    Ra, ta = poses[anchor]
    best = None
    for perm_a in _PERMS:
        pa = np.asarray(dets[anchor], np.float64)[list(perm_a)]
        assigned = {anchor: pa}
        epi_sum = 0.0
        for c in cams:
            if c == anchor:
                continue
            Rc, tc = poses[c]
            # X_c = R X_anchor + t
            R = Rc @ Ra.T
            t = tc - R @ ta
            F = fundamental(R, t, intr[anchor][0], intr[c][0])
            pc = np.asarray(dets[c], np.float64)
            best_c = None
            for perm_c in _PERMS:
                q = pc[list(perm_c)]
                epi = float(_sampson(F, pa, q).mean())
                if best_c is None or epi < best_c[0]:
                    best_c = (epi, perm_c, q)
            assigned[c] = best_c[2]
            epi_sum += best_c[0]
        try:
            X = np.array([_triangulate_many(
                {c: assigned[c][k] for c in assigned}, poses, intr)
                for k in range(3)])
        except LedExtrinsicError:
            continue
        # 用三角化点反投影修正每台相机的点序；极线在近简并时可能选错。
        for _ in range(2):
            changed = False
            for c in cams:
                if c == anchor:
                    continue
                R, t = poses[c]
                K, D = intr[c]
                best_c = None
                for perm in _PERMS:
                    q = np.asarray(dets[c], np.float64)[list(perm)]
                    err = float(np.mean(np.sum(
                        (_project(K, D, R, t, X) - q) ** 2, axis=1)))
                    if best_c is None or err < best_c[0]:
                        best_c = (err, q)
                if not np.array_equal(best_c[1], assigned[c]):
                    changed = True
                assigned[c] = best_c[1]
            if not changed:
                break
            try:
                X = np.array([_triangulate_many(
                    {c: assigned[c][k] for c in assigned}, poses, intr)
                    for k in range(3)])
            except LedExtrinsicError:
                break
        shape, scale, base = _shape_residual(X)
        reproj = float(np.mean([
            np.mean(np.sum((_project(*intr[c], *poses[c], X)
                            - assigned[c]) ** 2, axis=1))
            for c in assigned]))
        # 用三维底边确定 L0，并统一重排
        assigned = {c: _reorder_by_base_edge(p, base)
                    for c, p in assigned.items()}
        X = _reorder_by_base_edge(X, base)
        shape2, _s2, _base2 = _shape_residual(X)
        score = (shape2
                 + 0.01 * (epi_sum / max(1, len(cams) - 1) + reproj))
        if best is None or score < best[0]:
            best = (score, assigned, X, shape2, epi_sum, _base2)
    if best is None:
        return None
    return {"assignment": best[1], "X_unit": best[2],
            "shape": best[3], "epipolar_px": best[4],
            "base_edge": best[5], "cams": cams}


def _board_pose_from_X(X, board_points=BOARD_POINTS):
    """在相机系里拟合 X ≈ R BOARD + t，并自动选择 L1/L2 顺序。"""
    best = None
    for order in ((0, 1, 2), (0, 2, 1)):
        pts = np.asarray(X, np.float64)[list(order)]
        R, t, rms = _fit_board_pose(pts, board_points, scale=False)[1:]
        if best is None or rms < best[0]:
            best = (rms, order, R, t)
    rms, order, R, t = best
    return R, t, rms, order


# ---------------------------------------------------------------------------
# 阶段 3：BA
# ---------------------------------------------------------------------------
def _pack(cam_poses, board_poses, cams, ref, pids):
    vals = []
    for c in cams:
        if c == ref:
            continue
        R, t = cam_poses[c]
        vals.extend(cv2.Rodrigues(R)[0].ravel())
        vals.extend(np.asarray(t).reshape(3))
    for pid in pids:
        R, t = board_poses[pid]
        vals.extend(cv2.Rodrigues(R)[0].ravel())
        vals.extend(np.asarray(t).reshape(3))
    return np.asarray(vals, np.float64)


def _unpack(v, cams, ref, pids):
    poses = {ref: (np.eye(3), np.zeros(3))}
    k = 0
    for c in cams:
        if c == ref:
            continue
        R = cv2.Rodrigues(np.asarray(v[k:k + 3], np.float64))[0]
        t = np.asarray(v[k + 3:k + 6], np.float64)
        poses[c] = (R, t)
        k += 6
    boards = {}
    for pid in pids:
        R = cv2.Rodrigues(np.asarray(v[k:k + 3], np.float64))[0]
        t = np.asarray(v[k + 3:k + 6], np.float64)
        boards[pid] = (R, t)
        k += 6
    return poses, boards


def residual_vector(cam_poses, board_poses, board_obs, intrinsics, *,
                    ref_camera: int, board_points=BOARD_POINTS) -> np.ndarray:
    """直接计算重投影残差，供 T1/T2 自检和 BA 使用。"""
    intr = {c: _as_K_D(intrinsics[c]) for c in cam_poses}
    out = []
    for pid in sorted(board_obs):
        Rb, tb = board_poses[pid]
        X = (Rb @ np.asarray(board_points, np.float64).T).T + tb
        for c, pts in sorted(board_obs[pid].items()):
            R, t = cam_poses[c]
            proj = _project(*intr[c], R, t, X)
            out.extend((proj - np.asarray(pts, np.float64)).ravel())
    return np.asarray(out, np.float64)


def bundle_adjust(cam_poses, board_poses, board_obs, intrinsics, *,
                  ref_camera: int, robust: bool = False,
                  max_nfev: int = 300, board_points=BOARD_POINTS):
    """固定参考相机和板尺寸，联合优化其它相机与各摆位板位姿。"""
    from scipy.optimize import least_squares
    cams = sorted(cam_poses)
    pids = sorted(board_obs)

    def fun(v):
        cp, bp = _unpack(v, cams, ref_camera, pids)
        return residual_vector(cp, bp, board_obs, intrinsics,
                               ref_camera=ref_camera,
                               board_points=board_points)

    x0 = _pack(cam_poses, board_poses, cams, ref_camera, pids)
    kw = dict(max_nfev=max_nfev)
    if robust:
        # 鲁棒损失只用于外点；先用线性最小二乘验证数学（T2）。
        kw.update(loss="soft_l1", f_scale=1.0)
    res = least_squares(fun, x0, **kw)
    cp, bp = _unpack(res.x, cams, ref_camera, pids)
    return cp, bp, float(np.sqrt(np.mean(res.fun ** 2))), res


def validate_board_observations(board_obs, cam_poses, intrinsics, *,
                                board_points=BOARD_POINTS) -> dict:
    """独立三点板摆位验证：用已求解相机位姿三角化并检查三边/重投影。"""
    intr = {c: _as_K_D(intrinsics[c]) for c in cam_poses}
    rows = {}
    errs = []
    for pid in sorted(board_obs):
        dets = {int(c): np.asarray(p, np.float64).reshape(-1, 2)
                for c, p in board_obs[pid].items()
                if p is not None and len(np.asarray(p)) == 3}
        if len(dets) < 2:
            continue
        res = _assign_board_placement(dets, cam_poses, intr,
                                      anchor=min(dets))
        if res is None:
            rows[str(pid)] = {"ok": False, "reason": "三点对应失败"}
            continue
        obs = {c: np.asarray(p, np.float64) for c, p in res["assignment"].items()}
        try:
            X = np.array([_triangulate_many(
                {c: obs[c][k] for c in obs}, cam_poses, intr)
                for k in range(3)])
        except LedExtrinsicError:
            rows[str(pid)] = {"ok": False, "reason": "三角化失败"}
            continue
        rep = []
        for c, pts in obs.items():
            rep.extend((_project(*intr[c], *cam_poses[c], X) - pts).ravel())
        rms = float(np.sqrt(np.mean(np.square(rep))))
        edges = np.sort(_triangle_edges(X))
        expected = np.sort(EXPECTED_EDGES_M)
        edge_mm = (edges - expected) * 1000.0
        ok = rms <= 2.0 and float(np.max(np.abs(edge_mm))) <= 10.0
        rows[str(pid)] = {
            "ok": bool(ok),
            "reprojection_rms_px": round(rms, 3),
            "edges_m": [round(float(v), 6) for v in edges],
            "edge_error_mm": [round(float(v), 2) for v in edge_mm],
            "cameras": sorted(obs),
        }
        errs.extend(rep)
    vals = [v for v in rows.values() if "reprojection_rms_px" in v]
    return {
        "ok": bool(vals) and all(v["ok"] for v in vals),
        "placements": rows,
        "count": len(vals),
        "reprojection_rms_px": round(float(np.sqrt(np.mean(np.square(errs))))
                                     if errs else None, 3),
        "max_edge_error_mm": round(max([max([abs(x) for x in v["edge_error_mm"]])
                                        for v in vals] or [0.0]), 2),
    }


# ---------------------------------------------------------------------------
# 完整求解
# ---------------------------------------------------------------------------
def solve(single_obs: dict, board_obs: dict, intrinsics: dict, *,
          ref_camera: int | None = None, base_placement=None,
          flip180: bool = False, robust: bool = True,
          orientation_confirmed: bool = False) -> dict:
    """完整三阶段求解。

    single_obs: {placement: {camera: (2,)}} 单 LED 摆位。
    board_obs:  {placement: {camera: (3,2)}} 三点板摆位（点序任意）。
    intrinsics: {camera: {"K","D"}}。
    base_placement: 用于定义世界系的三点板摆位；默认第一个三点板摆位。
    """
    cams = sorted({int(c) for dets in single_obs.values() for c in dets}
                  | {int(c) for dets in board_obs.values() for c in dets})
    if len(cams) < 2:
        raise LedExtrinsicError("至少需要 2 台相机的观测")
    missing_intr = [c for c in cams if c not in intrinsics]
    if missing_intr:
        raise LedExtrinsicError("缺少相机 %s 的内参" % missing_intr)
    ref = int(ref_camera if ref_camera is not None else cams[0])
    if ref not in cams:
        raise LedExtrinsicError("参考相机 %d 没有观测" % ref)

    # 阶段 1
    rel = relative_poses_from_single(single_obs, intrinsics,
                                     ref_camera=ref)
    unit_poses = rel["poses"]
    intr = {c: _as_K_D(intrinsics[c]) for c in cams}

    # 阶段 2：先恢复相机对尺度，再建立全局米制初值
    scales, scale_info = _estimate_edge_scales(board_obs, unit_poses,
                                               intr, ref)
    poses = _metric_poses(unit_poses, scales, rel["parents"], ref)

    # 三点板对应：用当前（可能略偏）的米制位姿
    clean_board = {}
    for pid, dets in board_obs.items():
        d = {int(c): np.asarray(p, np.float64).reshape(-1, 2)
             for c, p in dets.items() if p is not None}
        if len(d) >= 2 and sum(len(v) == 3 for v in d.values()) >= 2:
            clean_board[pid] = d
    if len(clean_board) < 2:
        raise LedExtrinsicError("有效三点板摆位不足（至少 2 次）")

    assigned = {}
    for pid, dets in clean_board.items():
        res = _assign_board_placement(dets, poses, intr, anchor=ref)
        if res is None:
            continue
        assigned[pid] = res
    if len(assigned) < 2:
        raise LedExtrinsicError("三点板跨相机对应失败")

    # 用三角化结果重新拟合相机尺度（只对直接/树边做一次精化）
    board_poses = {}
    metric_cams = dict(poses)
    for pid, res in assigned.items():
        X = np.asarray(res["X_unit"], np.float64)
        # 用当前相机位姿三角化得到米制 3D（X_unit 是单位尺度，仅用于对应）
        obs = {c: res["assignment"][c] for c in res["cams"]}
        try:
            Xm = np.array([_triangulate_many(
                {c: obs[c][k] for c in obs}, metric_cams, intr)
                for k in range(3)])
        except LedExtrinsicError:
            continue
        R, t, rms, order = _board_pose_from_X(Xm)
        # 若选择了 L1/L2 交换，统一观测顺序，并写回赋值表
        # （否则 BA 用的 2D 对应与拟合出的板位姿互为镜像，残差会被放大）
        if order != (0, 1, 2):
            obs = {c: np.asarray(p)[[0, 2, 1]] for c, p in obs.items()}
            res["assignment"] = obs
        board_poses[pid] = (R, t)

    pids = [p for p in sorted(board_poses)]
    if len(pids) < 2:
        raise LedExtrinsicError("三点板位姿拟合失败")
    obs_ba = {p: {c: np.asarray(v) for c, v in assigned[p]["assignment"].items()}
              for p in pids}

    # 阶段 3：BA。先用普通最小二乘，生产默认再跑一次鲁棒损失。
    cp, bp, rms, res = bundle_adjust(metric_cams, board_poses, obs_ba,
                                     intrinsics, ref_camera=ref,
                                     robust=False)
    if robust:
        cp, bp, rms, res = bundle_adjust(cp, bp, obs_ba, intrinsics,
                                         ref_camera=ref, robust=True)

    if base_placement is None:
        base_placement = pids[0]
    if base_placement not in bp:
        raise LedExtrinsicError("基准摆位 %s 没有有效的三点板位姿"
                                % base_placement)

    # 世界系 = 基准摆位的板坐标系；必要时翻 Z 使相机在板面上方
    Rb, tb = bp[base_placement]
    world = {}
    for c in cams:
        Rc, tc = cp[c]
        world[c] = (Rc @ Rb, Rc @ tb + tc)
    centres = {c: -R.T @ t for c, (R, t) in world.items()}
    if float(np.mean([C[2] for C in centres.values()])) < 0:
        Rx = np.array([[1.0, 0, 0], [0, -1.0, 0], [0, 0, -1.0]])
        world = {c: (R @ Rx.T, t) for c, (R, t) in world.items()}
    if flip180:
        Rz = np.array([[-1.0, 0, 0], [0, -1.0, 0], [0, 0, 1.0]])
        world = {c: (R @ Rz.T, t) for c, (R, t) in world.items()}

    cameras = {}
    for c in cams:
        R, t = world[c]
        C = -R.T @ t
        cameras[str(c)] = {
            "R": R.tolist(), "t": t.tolist(),
            "R_world_to_cam": R.tolist(), "t_world_to_cam_m": t.tolist(),
            "R_cam_to_world": R.T.tolist(),
            "cam_to_world": {
                "R_wc": R.T.tolist(), "t_wc": (-R.T @ t).tolist(),
                "convention": "X_world = R_wc @ X_cam + t_wc"},
            "camera_centre_world": C.tolist(),
            "camera_centre_world_m": C.tolist(),
            "centre_m": C.tolist(),
            "optical_axis_world": R[2].tolist(),
            "height_above_floor_m": float(C[2]),
            "reprojection": {"rms_px": round(rms, 3)},
            "reprojection_rms_px": round(rms, 3),
            "device_key": None,
            "warnings": [],
        }

    # 每个摆位的重投影/几何误差
    placement_stats = {}
    for pid in pids:
        Rb2, tb2 = bp[pid]
        X = (Rb2 @ BOARD_POINTS.T).T + tb2
        errs = []
        for c, pts in obs_ba[pid].items():
            R, t = cp[c]
            errs.extend((_project(*intr[c], R, t, X) - pts).ravel())
        edges = _triangle_edges(X)
        expected = EXPECTED_EDGES_M
        placement_stats[str(pid)] = {
            "reprojection_rms_px": round(float(np.sqrt(np.mean(np.square(errs)))), 3),
            "edges_m": [round(float(v), 6) for v in sorted(edges)],
            "edge_error_mm": [round(float(v * 1000 - e * 1000), 2)
                              for v, e in zip(sorted(edges), expected)],
            "cameras": sorted(obs_ba[pid]),
        }

    return {
        "ok": True,
        "method": "LED single-point SfM + metric triangle BA",
        "target_type": "led_triangle",
        "schema_target": "led-triangle-90-90-150",
        "triangle_mm": [TRIANGLE_BASE_M * 1000, TRIANGLE_LEG_M * 1000,
                        TRIANGLE_LEG_M * 1000],
        "reference_camera": ref,
        "base_placement": base_placement,
        "flip180": bool(flip180),
        "orientation_confirmed": bool(orientation_confirmed),
        "cameras_used": cams,
        "cameras": cameras,
        "reprojection_rms_px": round(rms, 3),
        "placements": placement_stats,
        "relative_edges": rel["edges"],
        "edge_scales": scale_info,
        "convention": "X_cam = R @ X_world + t",
        "world_frame": {
            "origin": "LED L0 of the base placement",
            "x_axis": "L1 -> L2 (150 mm base)",
            "y_axis": "from base midpoint toward L0",
            "z_axis": "board normal, up (toward cameras)",
            "handedness": "right-handed",
            "unit": "m",
            "base_placement": base_placement,
        },
        "observations": int(sum(len(v) for v in obs_ba.values())),
        "single_placements": len(single_obs),
        "board_placements": len(pids),
        "warnings": [],
    }
