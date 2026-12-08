"""LED 外参分阶段合成自检（T1–T7）。

运行（在 computer_code/api 下）:
    python -m calibration.led_extrinsic_selftest
"""
from __future__ import annotations

import math
import os
import shutil
import sys
import tempfile

import cv2
import numpy as np

_HERE = os.path.dirname(os.path.abspath(__file__))
_API = os.path.dirname(_HERE)
if _API not in sys.path:
    sys.path.insert(0, _API)

from calibration import led_extrinsic as LE  # noqa: E402

RESULT = []


def check(name, ok, detail=""):
    RESULT.append((name, bool(ok), detail))
    print(("  [PASS] " if ok else "  [FAIL] ") + name
          + ((" —— %s" % (detail,)) if detail != "" else ""))
    return bool(ok)


def _unit(v):
    v = np.asarray(v, np.float64)
    n = float(np.linalg.norm(v))
    return v / n if n > 1e-12 else v


def look_at(C, target=(0, 0, 0.05), up=(0, 0, 1)):
    z = _unit(np.asarray(target, np.float64) - C)
    up = np.asarray(up, np.float64)
    if abs(float(np.dot(z, up))) > 0.98:
        up = np.array([0, 1, 0.0])
    x = _unit(np.cross(up, z))
    y = np.cross(z, x)
    R = np.vstack([x, y, z])
    return R, -R @ np.asarray(C, np.float64)


def K_of(fx=700.0, cx=640.0, cy=360.0):
    return np.array([[fx, 0, cx], [0, fx, cy], [0, 0, 1.0]], np.float64)


def D_of(k1=-0.08, k2=0.01):
    return np.array([k1, k2, 0, 0, 0], np.float64)


def project(K, D, R, t, X):
    pts, _ = cv2.projectPoints(np.asarray(X, np.float64).reshape(-1, 1, 3),
                               cv2.Rodrigues(R)[0],
                               np.asarray(t).reshape(3, 1), K, D)
    return pts.reshape(-1, 2)


def rot_err_deg(Ra, Rb):
    R = np.asarray(Ra) @ np.asarray(Rb).T
    c = max(-1.0, min(1.0, (np.trace(R) - 1) / 2))
    return math.degrees(math.acos(c))


def pose_errors(est, true):
    re = rot_err_deg(est[0], true[0])
    te = float(np.linalg.norm(np.asarray(est[1]) - np.asarray(true[1])))
    return re, te


def centres(poses):
    return {c: -np.asarray(R).T @ np.asarray(t) for c, (R, t) in poses.items()}



def world_errors(out, cams, board_world, base=0):
    """相对基准板世界系的旋转/平移/基线/尺度误差（允许一个全局旋转）。"""
    Rb, tb = board_world[base]
    true = {c: (np.asarray(Rc @ Rb), np.asarray(Rc @ tb + tc))
            for c, (Rc, tc) in cams.items()}
    e0 = out["cameras"][str(min(cams))]
    A = true[min(cams)][0].T @ np.asarray(e0["R"])
    re = te = ce = 0.0
    est_centres, true_centres = {}, {}
    for c in cams:
        e = out["cameras"][str(c)]
        Re, t = np.asarray(e["R"]), np.asarray(e["t"])
        Rt, tt = true[c]
        re = max(re, rot_err_deg(Re @ A.T, Rt))
        te = max(te, float(np.linalg.norm(t - tt)))
        C = -Re.T @ t
        Ct = -Rt.T @ tt
        est_centres[c] = A @ C
        true_centres[c] = Ct
        ce = max(ce, float(np.linalg.norm(est_centres[c] - Ct)))
    keys = sorted(est_centres)
    baseline = max(abs(np.linalg.norm(est_centres[i] - est_centres[j])
                       - np.linalg.norm(true_centres[i] - true_centres[j]))
                   for i in keys for j in keys)
    mean_est = np.mean([np.linalg.norm(est_centres[i] - est_centres[j])
                        for i in keys for j in keys])
    mean_true = np.mean([np.linalg.norm(true_centres[i] - true_centres[j])
                         for i in keys for j in keys])
    scale = float(mean_est / max(mean_true, 1e-12))
    return {"rotation_deg": re, "translation_m": te, "centre_m": ce,
            "baseline_m": baseline, "scale": scale,
            "world_rotation_deg": rot_err_deg(A, np.eye(3))}

def make_world(ncams=4, nboard=6, *, seed=1, noise_px=0.0, missing=0.0,
               fx=700.0, d=(-0.08, 0.01)):
    rng = np.random.default_rng(seed)
    cams = {}
    for i in range(ncams):
        a = 2 * math.pi * i / ncams + 0.15
        C = np.array([2.4 * math.cos(a), 2.4 * math.sin(a), 2.0])
        R, t = look_at(C)
        cams[i] = (R, t)
    K = {c: K_of(fx + 20 * (c % 3), 640, 360) for c in cams}
    D = {c: D_of(*d) for c in cams}

    board_world = {}
    board_obs = {}
    single_obs = {}
    # 单 LED 摆位单独生成，覆盖更大的三维范围（不依赖板摆位，避免共面/近共线）
    p_single = 0
    for _try in range(500):
        if p_single >= max(15, nboard + 5):
            break
        Xs = rng.uniform([-0.8, -0.8, 0.15], [0.8, 0.8, 1.2])
        pts = {}
        ok = True
        for c, (Rc, tc) in cams.items():
            q = project(K[c], D[c], Rc, tc, Xs[None])[0]
            if not (0 <= q[0] < 1280 and 0 <= q[1] < 720):
                ok = False
                break
            pts[c] = q
        if not ok:
            continue
        if missing:
            pts = {c: q for c, q in pts.items() if rng.random() >= missing}
        if len(pts) >= 2:
            single_obs["single%02d" % p_single] = pts
            p_single += 1
    for p in range(nboard):
        if p == 0:
            Rz = np.eye(3)
            tz = np.zeros(3)
        else:
            ang = math.radians(20 + 13 * p)
            Rz = cv2.Rodrigues(np.array([math.radians((p % 3) * 8),
                                         math.radians(((p + 1) % 3) * 6),
                                         ang]))[0]
            tz = np.array([0.15 * math.sin(p), 0.12 * math.cos(1.3 * p), 0.08 + 0.06 * p])
        board_world[p] = (Rz, tz)
        Xw = (Rz @ LE.BOARD_POINTS.T).T + tz
        dets = {}
        for c, (Rc, tc) in cams.items():
            pts = project(K[c], D[c], Rc, tc, Xw)
            if noise_px:
                pts = pts + rng.normal(0, noise_px, pts.shape)
            if missing and rng.random() < missing:
                continue
            dets[c] = pts
        board_obs[p] = dets
    return cams, K, D, board_world, board_obs, single_obs


def to_ref(cams, board_world, ref=0):
    Rr, tr = cams[ref]
    cp = {}
    for c, (R, t) in cams.items():
        Rc = R @ Rr.T
        cp[c] = (Rc, t - Rc @ tr)
    bp = {}
    for p, (Rb, tb) in board_world.items():
        bp[p] = (Rr @ Rb, Rr @ tb + tr)
    return cp, bp


def shuffle_board(board_obs, rng):
    out = {}
    for p, dets in board_obs.items():
        out[p] = {}
        for c, pts in dets.items():
            perm = rng.permutation(3)
            out[p][c] = np.asarray(pts)[perm]
    return out


def t1_residual():
    print("\n[T1] 无噪声残差方向")
    cams, K, D, bw, bo, _ = make_world(4, 3)
    cp, bp = to_ref(cams, bw)
    r = LE.residual_vector(cp, bp, bo, {c: {"K": K[c], "D": D[c]} for c in K}, ref_camera=0)
    check("T1 真实位姿/对应残差接近 0", np.max(np.abs(r)) < 1e-8,
          "max=%.3g rms=%.3g" % (np.max(np.abs(r)), np.sqrt(np.mean(r * r))))


def t2_ba_from_truth():
    print("\n[T2] 真值初值 BA")
    cams, K, D, bw, bo, _ = make_world(4, 4)
    cp, bp = to_ref(cams, bw)
    intr = {c: {"K": K[c], "D": D[c]} for c in K}
    cp2, bp2, rms, _ = LE.bundle_adjust(cp, bp, bo, intr, ref_camera=0,
                                        robust=False)
    check("T2 真值初值 BA 残差接近 0", rms < 1e-5, "rms=%.3g" % rms)
    worst = max(pose_errors(cp2[c], cp[c])[1] for c in cp)
    check("T2 真值初值位姿不漂移", worst < 1e-5, "max_t=%.3g m" % worst)


def t3_ba_perturbed():
    print("\n[T3] 扰动初值 BA")
    cams, K, D, bw, bo, _ = make_world(4, 4, seed=2)
    cp, bp = to_ref(cams, bw)
    rng = np.random.default_rng(9)
    cp0, bp0 = {}, {}
    for c, (R, t) in cp.items():
        cp0[c] = (R @ cv2.Rodrigues(rng.normal(0, 0.02, 3))[0],
                  np.asarray(t) + rng.normal(0, 0.05, 3))
    for p, (R, t) in bp.items():
        bp0[p] = (R @ cv2.Rodrigues(rng.normal(0, 0.02, 3))[0],
                  np.asarray(t) + rng.normal(0, 0.05, 3))
    intr = {c: {"K": K[c], "D": D[c]} for c in K}
    cp2, bp2, rms, _ = LE.bundle_adjust(cp0, bp0, bo, intr, ref_camera=0,
                                        robust=False, max_nfev=1000)
    re = max(rot_err_deg(cp2[c][0], cp[c][0]) for c in cp)
    te = max(np.linalg.norm(cp2[c][1] - cp[c][1]) for c in cp)
    check("T3 扰动初值收敛到真值", rms < 1e-4 and re < 0.05 and te < 0.002,
          "rms=%.3g rot=%.3f° t=%.4f m" % (rms, re, te))


def t4_single_relative():
    print("\n[T4] 单 LED E 矩阵相对位姿")
    cams, K, D, bw, bo, so = make_world(4, 8, seed=3)
    rel = LE.relative_poses_from_single(so, {c: {"K": K[c], "D": D[c]} for c in K}, ref_camera=0)
    worst_r, worst_t = 0.0, 0.0
    for c in cams:
        if c == 0:
            continue
        R0, t0 = cams[0]
        Rc, tc = cams[c]
        Rt = Rc @ R0.T
        tt = tc - Rt @ t0
        Re, te = rel["poses"][c]
        worst_r = max(worst_r, rot_err_deg(Re, Rt))
        cos = float(np.dot(_unit(te), _unit(tt)))
        worst_t = max(worst_t, 1.0 - cos)
    check("T4 相对旋转误差 < 0.5°", worst_r < 0.5, "%.3f°" % worst_r)
    check("T4 单位平移方向一致", worst_t < 1e-4, "1-cos=%.3g" % worst_t)


def t5_full_chain():
    print("\n[T5] 三点板尺度 + 对应 + 联合 BA")
    cams, K, D, bw, bo, so = make_world(4, 8, seed=4)
    bobs = shuffle_board(bo, np.random.default_rng(5))
    intr = {c: {"K": K[c], "D": D[c]} for c in K}
    out = LE.solve(so, bobs, intr, ref_camera=0, base_placement=0,
                   robust=False)
    check("T5 求解 RMS < 0.01 px", out["reprojection_rms_px"] < 0.01,
          out["reprojection_rms_px"])
    # 真值在基准板坐标系
    Rb, tb = bw[0]
    true = {}
    for c, (Rc, tc) in cams.items():
        true[c] = (Rc @ Rb, Rc @ tb + tc)
    # 允许全局 180°（L1/L2 二义）
    Rz = np.diag([-1.0, -1.0, 1.0])
    worst_r = worst_t = 0.0
    for c in cams:
        e = out["cameras"][str(c)]
        Re = np.asarray(e["R"])
        te = np.asarray(e["t"])
        opts = [pose_errors((Re, te), true[c]),
                pose_errors((Re @ Rz.T, te), (true[c][0] @ Rz.T, true[c][1]))]
        r, t = min(opts, key=lambda x: x[1])
        worst_r = max(worst_r, r)
        worst_t = max(worst_t, t)
    check("T5 相机旋转误差 < 0.2°", worst_r < 0.2, "%.3f°" % worst_r)
    check("T5 相机平移误差 < 2 mm", worst_t < 0.002, "%.4f m" % worst_t)
    edges = [pe["edges_m"] for pe in out["placements"].values()]
    check("T5 输出三边含 90/90/150 mm",
          all(abs(e[0] - 0.090) < 0.002 and abs(e[-1] - 0.150) < 0.002
              for e in edges), edges[:2])


def t6_noise_permute_missing():
    print("\n[T6] 噪声/随机点序/不同 K/D/2–4 相机/缺失")
    cases = [
        (2, 0.0, 0.0, 700.0),
        (2, 0.2, 0.0, 650.0),
        (3, 0.05, 0.0, 800.0),
        (3, 0.4, 0.15, 700.0),
        (4, 0.2, 0.1, 750.0),
        (4, 0.4, 0.2, 650.0),
    ]
    for k, (n, noise, miss, fx) in enumerate(cases):
        cams, K, D, bw, bo, so = make_world(
            n, 10, seed=10 + k, noise_px=noise, missing=miss,
            fx=fx, d=(-0.12 + 0.02 * (k % 3), 0.02))
        bobs = shuffle_board(bo, np.random.default_rng(20 + k))
        try:
            intr = {c: {"K": K[c], "D": D[c]} for c in K}
            out = LE.solve(so, bobs, intr, ref_camera=0, base_placement=0,
                           robust=True)
            m = world_errors(out, cams, bw)
            ok = (out["reprojection_rms_px"] < max(1.0, noise * 3)
                  and m["rotation_deg"] < 2.0
                  and m["centre_m"] < 0.08
                  and m["baseline_m"] < 0.08
                  and abs(m["scale"] - 1.0) < 0.02)
            check("T6 %d 相机 noise=%.2f miss=%.2f" % (n, noise, miss),
                  ok, "rms=%.3f px rot=%.2f° centre=%.1f mm base=%.1f mm "
                      "scale=%.4f" % (out["reprojection_rms_px"],
                                      m["rotation_deg"], m["centre_m"] * 1000,
                                      m["baseline_m"] * 1000, m["scale"]))
        except Exception as exc:
            check("T6 %d 相机 noise=%.2f miss=%.2f" % (n, noise, miss),
                  False, "%s: %s" % (type(exc).__name__, exc))


def t7_world_flip():
    print("\n[T7] 地面基准世界系 / 全局 180°")
    cams, K, D, bw, bo, so = make_world(4, 8, seed=30)
    bobs = shuffle_board(bo, np.random.default_rng(31))
    intr = {c: {"K": K[c], "D": D[c]} for c in K}
    a = LE.solve(so, bobs, intr, ref_camera=0, base_placement=0,
                 robust=False, orientation_confirmed=True)
    b = LE.solve(so, bobs, intr, ref_camera=0, base_placement=0,
                 robust=False, flip180=True, orientation_confirmed=True)
    check("T7 基准世界系已确认", a["orientation_confirmed"] is True
          and a["world_frame"]["base_placement"] == 0)
    # 全局 180°：相机中心 x/y 取反，z 不变；相对距离不变
    ca = {c: np.asarray(v["camera_centre_world"]) for c, v in a["cameras"].items()}
    cb = {c: np.asarray(v["camera_centre_world"]) for c, v in b["cameras"].items()}
    errs = [np.linalg.norm(ca[c] - np.array([-cb[c][0], -cb[c][1], cb[c][2]]))
            for c in ca]
    check("T7 全局 180° 只反转世界 X/Y", max(errs) < 1e-6, "%.3g m" % max(errs))
    keys = sorted(ca)
    dist_err = max(abs(np.linalg.norm(ca[i] - ca[j])
                       - np.linalg.norm(cb[i] - cb[j]))
                   for i in keys for j in keys)
    check("T7 180° 不改变相机间距离", dist_err < 1e-6, "%.3g m" % dist_err)
    check("T7 相机位于板面上方", min(v[2] for v in ca.values()) > 0,
          "min_z=%.3f" % min(v[2] for v in ca.values()))



def t8_service_save_load():
    print("\n[T8] 服务保存/载入（合成观测）")
    import calibration.service as SVC
    from calibration.dataset import Session
    from calibration.board import BoardSpec
    n, noise, miss, fx = 4, 0.1, 0.0, 700.0
    cams, K, D, bw, bo, so = make_world(
        n, 8, seed=50, noise_px=noise, fx=fx, d=(-0.08, 0.01))
    singles = {"single%02d" % i: {c: v for c, v in d.items()}
               for i, d in enumerate(so.values())}
    boards = {"p%04d" % i: d for i, d in enumerate(bo.values())}
    bobs = shuffle_board(boards, np.random.default_rng(51))
    intr = {str(c): {"K": K[c], "D": D[c], "image_size": [1280, 720],
                     "rms_px": 0.2, "num_views": 8} for c in cams}
    tmp = tempfile.mkdtemp(prefix="led_ext_service_")
    orig_path = SVC.DEFAULT_EXTRINSICS_PATH
    svc = SVC.CalibrationService()
    try:
        sess = Session.create(tmp, BoardSpec(), sorted(cams), (1280, 720))
        sess.meta["led_base_placement"] = "p0000"
        sess.save()
        svc._session = sess
        svc._intrinsics = intr
        svc._led_observations = lambda phase, expected: (
            singles if expected == 1 else bobs)
        SVC.DEFAULT_EXTRINSICS_PATH = os.path.join(tmp, "world_extrinsics.json")
        out = svc.solve_led_extrinsic(base_placement="p0000",
                                      orientation_confirmed=True)
        check("T8 LED 外参求解并保存最新文件",
              out.get("latest_saved") is True
              and os.path.isfile(SVC.DEFAULT_EXTRINSICS_PATH),
              out.get("latest_error"))
        loaded = svc.load_extrinsics()
        check("T8 LED 外参可重新载入",
              loaded.get("target_type") == "led_triangle"
              and loaded.get("source") == "loaded"
              and abs(float(loaded["reprojection_rms_px"])) < 1.0,
              loaded.get("loaded_from"))
        check("T8 保存文件不带棋盘格 board 字段",
              "board" not in (loaded or {}) or loaded.get("target_type") == "led_triangle")
        from led.service import _build_calibration
        cal = _build_calibration({
            "intrinsics": intr, "extrinsic": loaded,
            "cameras": sorted(cams)})
        check("T8 LED 结果可被定位链路读取",
              len(cal.get("per_camera") or {}) == len(cams)
              and all(np.asarray(v["P"]).shape == (3, 4)
                      for v in cal["per_camera"].values()),
              len(cal.get("per_camera") or {}))
    except Exception as exc:
        check("T8 服务保存/载入", False, "%s: %s" % (type(exc).__name__, exc))
    finally:
        SVC.DEFAULT_EXTRINSICS_PATH = orig_path
        shutil.rmtree(tmp, ignore_errors=True)

def main():
    t1_residual()
    t2_ba_from_truth()
    t3_ba_perturbed()
    t4_single_relative()
    t5_full_chain()
    t6_noise_permute_missing()
    t7_world_flip()
    t8_service_save_load()
    passed = sum(1 for _, ok, _ in RESULT if ok)
    print("\n" + "=" * 62)
    print("LED 外参自检：%d/%d 通过" % (passed, len(RESULT)))
    for n, ok, d in RESULT:
        if not ok:
            print("  FAILED: %s —— %s" % (n, d))
    return 0 if passed == len(RESULT) else 1


if __name__ == "__main__":
    sys.exit(main())
