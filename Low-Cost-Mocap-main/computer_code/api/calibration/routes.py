"""Flask 蓝图：标定采集、求解、保存与查看（挂载在 /api/calib 下）。

与 ``camera_preview`` 蓝图并存，互不依赖：标定页可以只开标定接口，预览页照常工作。
所有接口都返回 JSON（图片接口除外），错误统一是 ``{"error": "..."}`` + 4xx/5xx。
"""

from __future__ import annotations

import os

import cv2
import numpy as np
from flask import Blueprint, Response, jsonify, request, send_file

from calibration import board as board_mod
from calibration.service import load_calibration, service, stereo_matrices

bp = Blueprint("calibration", __name__)


def _body() -> dict:
    return request.get_json(silent=True) or {}


def _fail(exc: Exception, code: int = 400):
    msg = str(exc).strip().splitlines()
    return jsonify({"error": msg[-1] if msg else type(exc).__name__,
                    "type": type(exc).__name__}), code


def _default_cameras() -> list[int]:
    """当前配置里的全部逻辑相机；配置不可用时退回 0/1。"""
    try:
        import camera_config
        return camera_config.logical_indices()
    except Exception:
        return [0, 1]


def _session_options(body: dict) -> dict:
    return {
        "cols": int(body.get("cols", board_mod.DEFAULT_COLS)),
        "rows": int(body.get("rows", board_mod.DEFAULT_ROWS)),
        "square_mm": float(body.get("square_mm", board_mod.DEFAULT_SQUARE_MM)),
        "cameras": body.get("cameras") or _default_cameras(),
        "pixel_format": str(body.get("format", "")),
        "surface_height_m": float(body.get("surface_height_mm", 3.0)) / 1000.0,
    }


# ---------------------------------------------------------------------------
# 状态 / 会话
# ---------------------------------------------------------------------------
@bp.get("/api/calib/status")
def calib_status():
    try:
        return jsonify(service().status())
    except Exception as exc:
        return _fail(exc, 500)


@bp.post("/api/calib/session")
def calib_session_create():
    b = _body()
    try:
        return jsonify(service().open_session(
            **_session_options(b),
            session_id=b.get("session_id"),
            note=str(b.get("note", "")),
            root=b.get("root") or None,
        ))
    except Exception as exc:
        return _fail(exc)


@bp.post("/api/calib/session/ensure")
def calib_session_ensure():
    """页面初始化用：已有会话复用，没有才创建；多标签页幂等。"""
    b = _body()
    try:
        return jsonify(service().ensure_session(**_session_options(b)))
    except Exception as exc:
        return _fail(exc)


@bp.post("/api/calib/session/load")
def calib_session_load():
    """离线重算：把已采集的会话目录重新载入（不需要相机在线）。"""
    b = _body()
    root = b.get("root")
    if not root:
        return jsonify({"error": "缺少 root（会话目录）"}), 400
    try:
        return jsonify(service().reload_session(root))
    except FileNotFoundError as exc:
        return _fail(exc, 404)
    except Exception as exc:
        return _fail(exc)


@bp.post("/api/calib/session/close")
def calib_session_close():
    try:
        return jsonify(service().close_session())
    except Exception as exc:
        return _fail(exc, 500)


@bp.get("/api/calib/samples")
def calib_samples():
    try:
        sess = service().session
        if sess is None:
            return jsonify({"samples": [], "stats": None})
        return jsonify({
            "root": sess.root,
            "board": sess.spec.to_dict(),
            "image_size": list(sess.image_size),
            "image_sizes": {str(c): list(v) for c, v in sess.image_sizes.items()},
            "stats": sess.stats(),
            "samples": [{
                "id": s.id, "kind": s.kind, "status": s.status, "reason": s.reason,
                "created": s.created, "dt_ms": s.dt_ms, "flip_b": s.flip_b,
                "cams": list(s.detections.keys()),
                "quality": {k: (v.get("quality") or {}) for k, v in s.detections.items()},
                "method": {k: v.get("method") for k, v in s.detections.items()},
            } for s in sess.samples],
        })
    except Exception as exc:
        return _fail(exc, 500)


@bp.post("/api/calib/sample/<sample_id>/delete")
def calib_sample_delete(sample_id: str):
    try:
        sess = service().session
        if sess is None:
            return jsonify({"error": "没有打开的会话"}), 400
        ok = sess.remove(sample_id)
        return (jsonify({"deleted": sample_id, "stats": sess.stats()}) if ok
                else (jsonify({"error": "没有样本 %s" % sample_id}), 404))
    except Exception as exc:
        return _fail(exc)


@bp.post("/api/calib/samples/clear")
def calib_samples_clear():
    try:
        sess = service().session
        if sess is None:
            return jsonify({"error": "没有打开的会话"}), 400
        n = sess.clear()
        return jsonify({"cleared": n, "stats": sess.stats()})
    except Exception as exc:
        return _fail(exc)


@bp.get("/api/calib/sample/<sample_id>/image")
def calib_sample_image(sample_id: str):
    """取样本原图或角点叠加图：?cam=0&overlay=1&scale=1.0"""
    try:
        sess = service().session
        if sess is None:
            return jsonify({"error": "没有打开的会话"}), 400
        sample = next((s for s in sess.samples if s.id == sample_id), None)
        if sample is None:
            return jsonify({"error": "没有样本 %s" % sample_id}), 404
        cam = str(request.args.get("cam", next(iter(sample.images or {"0": {}}))))
        meta = (sample.images or {}).get(cam)
        if not meta or not meta.get("file"):
            return jsonify({"error": "该样本没有相机 %s 的图像" % cam}), 404

        want_overlay = request.args.get("overlay") in ("1", "true")
        raw_path = os.path.join(sess.img_dir, meta["file"])
        if not want_overlay:
            if not os.path.isfile(raw_path):
                return jsonify({"error": "文件不存在：%s" % raw_path}), 404
            return send_file(raw_path, mimetype="image/png", max_age=0)

        over_path = os.path.join(sess.overlay_dir, meta["file"])
        if os.path.isfile(over_path):
            return send_file(over_path, mimetype="image/png", max_age=0)

        # 叠加图没落盘（旧样本或手工导入）时，用保存的角点现场生成，不臆造结果
        if not os.path.isfile(raw_path):
            return jsonify({"error": "原图不存在：%s" % raw_path}), 404
        img = cv2.imread(raw_path, cv2.IMREAD_UNCHANGED)
        d = sample.detections.get(cam) or {}
        det = board_mod.Detection(ok=bool(d.get("ok")),
                                  corners=_corners(d.get("corners")),
                                  method=d.get("method", ""),
                                  quality=d.get("quality") or {})
        scale = float(request.args.get("scale", 1.0))
        canvas = board_mod.draw_overlay(img, det, sess.spec, scale=scale, label_step=3)
        ok, buf = cv2.imencode(".png", canvas)
        if not ok:
            return jsonify({"error": "PNG 编码失败"}), 500
        return Response(buf.tobytes(), mimetype="image/png",
                        headers={"Cache-Control": "no-store"})
    except Exception as exc:
        return _fail(exc, 500)


# ---------------------------------------------------------------------------
# 采集
# ---------------------------------------------------------------------------
@bp.post("/api/calib/capture/single")
def calib_capture_single():
    b = _body()
    try:
        return jsonify(service().capture_single(
            int(b.get("camera", 0)), force=bool(b.get("force", False))))
    except Exception as exc:
        return _fail(exc, 409)


@bp.post("/api/calib/capture/stereo")
def calib_capture_stereo():
    b = _body()
    try:
        return jsonify(service().capture_stereo(force=bool(b.get("force", False))))
    except Exception as exc:
        return _fail(exc, 409)


# ---------------------------------------------------------------------------
# 世界系外参（固定棋盘格 + solvePnP）
# ---------------------------------------------------------------------------
@bp.post("/api/calib/capture/extrinsic")
def calib_capture_extrinsic():
    """外参阶段单相机采集（预留/兼容）；网页使用下面的双相机同帧接口。"""
    b = _body()
    try:
        return jsonify(service().capture_extrinsic(int(b.get("camera", 0))))
    except Exception as exc:
        return _fail(exc, 409)


@bp.post("/api/calib/capture/extrinsic-pair")
def calib_capture_extrinsic_pair():
    """一次采一对同步帧，分别记入相机 0/1 的 extrinsic 阶段。"""
    b = _body()
    try:
        return jsonify(service().capture_extrinsic_pair(force=bool(b.get("force", False))))
    except Exception as exc:
        return _fail(exc, 409)


@bp.post("/api/calib/led/single/capture")
def calib_led_single_capture():
    b = _body()
    try:
        return jsonify(service().capture_led_single(
            force=bool(b.get("force", False))))
    except Exception as exc:
        return _fail(exc)


@bp.post("/api/calib/led/board/capture")
def calib_led_board_capture():
    b = _body()
    try:
        return jsonify(service().capture_led_board(
            force=bool(b.get("force", False))))
    except Exception as exc:
        return _fail(exc)


@bp.post("/api/calib/led/validation/capture")
def calib_led_validation_capture():
    b = _body()
    try:
        return jsonify(service().capture_led_validation(
            force=bool(b.get("force", False))))
    except Exception as exc:
        return _fail(exc)


@bp.post("/api/calib/led/base/capture")
def calib_led_base_capture():
    b = _body()
    try:
        return jsonify(service().capture_led_base(
            force=bool(b.get("force", False))))
    except Exception as exc:
        return _fail(exc)


@bp.post("/api/calib/led/base")
def calib_led_base():
    b = _body()
    try:
        return jsonify(service().set_led_base_placement(
            str(b.get("sample") or "")))
    except Exception as exc:
        return _fail(exc)


@bp.post("/api/calib/solve/led")
def calib_solve_led():
    b = _body()
    try:
        return jsonify(service().solve_led_extrinsic(
            ref_camera=(int(b["ref_camera"]) if b.get("ref_camera") is not None
                        else None),
            base_placement=b.get("base_placement"),
            flip180=bool(b.get("flip180", False)),
            orientation_confirmed=bool(b.get("orientation_confirmed", False))))
    except Exception as exc:
        return _fail(exc)


@bp.post("/api/calib/led/confirm")
def calib_led_confirm():
    b = _body()
    try:
        return jsonify(service().confirm_led_orientation(
            bool(b.get("confirmed", True))))
    except Exception as exc:
        return _fail(exc)


@bp.post("/api/calib/led/validate")
def calib_led_validate():
    try:
        return jsonify(service().validate_led_extrinsic())
    except Exception as exc:
        return _fail(exc)


@bp.post("/api/calib/solve/extrinsic")
def calib_solve_extrinsic():
    b = _body()
    try:
        return jsonify(service().solve_extrinsic(
            flip180=bool(b.get("flip180", False)),
            flip_cam=b.get("flip_cam") or None,
            orientation_confirmed=bool(b.get("orientation_confirmed", False)),
            exclude=b.get("exclude") or ()))
    except Exception as exc:
        return _fail(exc)


@bp.post("/api/calib/extrinsic/load")
def calib_load_extrinsic():
    """载入跨会话 world_extrinsics.json，不重新采集/求解。"""
    b = _body()
    try:
        return jsonify(service().load_extrinsics(b.get("path")))
    except FileNotFoundError as exc:
        return _fail(exc, 404)
    except Exception as exc:
        return _fail(exc, 400)


@bp.post("/api/calib/extrinsic/invalidate")
def calib_invalidate_extrinsic():
    """180° 设置改变后作废旧外参与方向确认。"""
    b = _body()
    try:
        return jsonify(service().invalidate_extrinsic(
            reason=str(b.get("reason") or "180° 方向设置已修改")))
    except Exception as exc:
        return _fail(exc, 500)


@bp.get("/api/calib/extrinsic/overlay")
def calib_extrinsic_overlay():
    """世界原点 + X/Y/Z 轴 + 角点编号叠加到当前画面（JPEG），用于人工确认。"""
    try:
        cam = int(request.args.get("camera", 0))
        flip = request.args.get("flip180") in ("1", "true", "yes")
        scale = float(request.args.get("scale", 0.6))
        data, info = service().extrinsic_overlay(cam, flip180=flip, scale=scale)
        resp = Response(data, mimetype="image/jpeg")
        resp.headers["Cache-Control"] = "no-store"
        resp.headers["X-Calib-Correspondence"] = info["correspondence"]
        resp.headers["X-Calib-Flip"] = "1" if info["flip180"] else "0"
        return resp
    except Exception as exc:
        return _fail(exc, 409)


@bp.post("/api/calib/validate/rig")
def calib_validate_rig():
    """重新计算：复用已保存的 validation 帧对，不重新采集图像。"""
    b = _body()
    try:
        return jsonify(service().validate_rig(holdout=bool(b.get("holdout", False))))
    except Exception as exc:
        return _fail(exc)


@bp.post("/api/calib/validate/capture")
def calib_capture_and_validate():
    """采集并验证三维精度：取一对新同步帧入库，然后立即用已有内外参验证。"""
    b = _body()
    try:
        return jsonify(service().capture_and_validate(force=bool(b.get("force", False))))
    except Exception as exc:
        return _fail(exc, 409)


@bp.get("/api/calib/live")
def calib_live():
    """实况检测预览：返回叠加了角点的 JPEG（只画图，不入库）。"""
    try:
        cam = int(request.args.get("camera", 0))
        scale = float(request.args.get("scale", 0.6))
        data, info = service().detect_live(cam, scale=scale)
        resp = Response(data, mimetype="image/jpeg")
        resp.headers["Cache-Control"] = "no-store"
        resp.headers["X-Calib-Ok"] = "1" if info["ok"] else "0"
        resp.headers["X-Calib-Detect-Ms"] = str(info["detect_ms"])
        return resp
    except Exception as exc:
        return _fail(exc, 409)


@bp.get("/api/calib/live/info")
def calib_live_info():
    """与 /live 配合：只返回检测结论（JSON），供前端显示文字。"""
    try:
        cam = int(request.args.get("camera", 0))
        # 与 /api/calib/live 共用同一帧的检测缓存；info 不需要画图/编码。
        _, info = service().detect_live(cam, render=False)
        return jsonify(info)
    except Exception as exc:
        return _fail(exc, 409)


@bp.get("/api/calib/coverage")
def calib_coverage():
    try:
        sess = service().session
        if sess is None:
            return jsonify({"error": "没有打开的会话"}), 400
        cam = int(request.args.get("camera", 0))
        # 覆盖率只看内参阶段，不能混入外参/验证图像
        dets = []
        for s in sess.single_samples(cam, phase="intrinsic"):
            d = s.detections.get(str(cam)) or {}
            dets.append(board_mod.Detection(
                ok=True, corners=_corners(d.get("corners")),
                method=d.get("method", ""), quality=d.get("quality") or {}))
        return jsonify(board_mod.coverage_map(
            dets, tuple(sess.image_size_for(cam)), sess.spec))
    except Exception as exc:
        return _fail(exc, 500)


def _corners(raw):
    if not raw:
        return None
    return np.asarray(raw, dtype=np.float32).reshape(-1, 1, 2)


# ---------------------------------------------------------------------------
# 求解 / 验证 / 保存
# ---------------------------------------------------------------------------
@bp.post("/api/calib/intrinsic")
def calib_intrinsic():
    b = _body()
    try:
        cams = b.get("cameras", b.get("camera"))
        if cams == "both":
            cams = None
        return jsonify(service().run_intrinsic(cams, exclude=b.get("exclude") or ()))
    except Exception as exc:
        return _fail(exc)


@bp.post("/api/calib/intrinsic/load")
def calib_load_intrinsic():
    """载入跨会话 intrinsics.json，不重新采集/计算。"""
    b = _body()
    try:
        return jsonify(service().load_intrinsics(b.get("path")))
    except FileNotFoundError as exc:
        return _fail(exc, 404)
    except Exception as exc:
        return _fail(exc, 400)


@bp.post("/api/calib/stereo")
def calib_stereo():
    b = _body()
    try:
        return jsonify(service().run_stereo(
            exclude=b.get("exclude") or (),
            auto_flip=bool(b.get("auto_flip", True)),
            flip_b=b.get("flip_b")))
    except Exception as exc:
        return _fail(exc)


@bp.post("/api/calib/save")
def calib_save():
    b = _body()
    try:
        return jsonify(service().save_result(b.get("path")))
    except Exception as exc:
        return _fail(exc)


@bp.get("/api/calib/result")
def calib_result():
    """查看当前标定结果（内存优先，其次是当前会话保存的 calibration.json）。"""
    try:
        svc = service()
        st = svc.status()
        if st.get("intrinsics") or st.get("stereo"):
            return jsonify(svc.build_result())
        path = svc.result_path_abs
        if not path:
            raise FileNotFoundError("没有可用的标定结果（请先完成标定并保存）")
        return jsonify(load_calibration(path))
    except FileNotFoundError as exc:
        return _fail(exc, 404)
    except Exception as exc:
        return _fail(exc)


@bp.get("/api/calib/matrices")
def calib_matrices():
    """给下游三维定位用：直接给出 (K0,D0,K1,D1,R,T)，可选按新分辨率缩放。"""
    try:
        svc = service()
        path = request.args.get("path") or svc.result_path_abs
        if not path:
            raise FileNotFoundError("没有可用的标定结果（请先完成标定并保存）")
        data = load_calibration(path)
        want = request.args.get("size")
        size = tuple(int(v) for v in want.lower().split("x")) if want else None
        K0, D0, K1, D1, R, T = stereo_matrices(data, scaled_size=size)
        import numpy as np
        return jsonify({
            "K0": K0.tolist(), "D0": D0.tolist(),
            "K1": K1.tolist(), "D1": D1.tolist(),
            "R": R.tolist(), "T": T.tolist(),
            "baseline_m": float(np.linalg.norm(T)),
            "convention": "X_cam1 = R @ X_cam0 + T",
            "scaled_to": list(size) if size else None,
        })
    except Exception as exc:
        return _fail(exc)


@bp.get("/calibration")
def calibration_page():
    """标定界面集成在 /preview 里（#calib 区块），这里只做跳转，避免维护两套 UI。"""
    from flask import redirect
    return redirect("/preview#calib")


def register(app) -> None:
    app.register_blueprint(bp)
