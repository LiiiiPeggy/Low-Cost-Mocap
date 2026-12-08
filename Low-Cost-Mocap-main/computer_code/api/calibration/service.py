"""标定流程编排：从已有采集链路取帧 → 检测 → 落盘 → 求解 → 保存/校验。

与采集链路的边界
--------------------------------------------------------------------------
* **不打开、不关闭任何相机**。所有帧都从 ``camera_manager.manager()`` 已有的
  Media Foundation worker 的 latest-frame / 历史缓存里读，COM STA 线程模型
  完全不动。因此标定全程不会出现 "第二次打开同一设备 → 0xC00D3704"。
* 双相机帧对直接复用 ``sync.SyncService`` 的配对结果（主机单调时钟最近邻），
  不再自己写一套配对逻辑。
* 采集是"点一次取一帧"的同步调用，检测耗时（1280x720 上 SB 约 100–300ms）
  会占用当前 Flask 请求线程，但**不阻塞**采集线程与推流。

坐标一致性
--------------------------------------------------------------------------
存盘的 PNG 就是 ``frame.gray`` 原样（未旋转、未缩放、未去畸变、未补边），
角点坐标是在这张 PNG 上检测出来的像素坐标，一一对应。任何显示层的缩放只
发生在 ``draw_overlay`` 的输出图上，不回流到计算。
"""

from __future__ import annotations

import copy
import itertools
import json
import os
import threading
import time
from collections import OrderedDict
from datetime import datetime

import cv2
import numpy as np

from camera_manager import manager
from sync import sync_service
from calibration import board as board_mod
from calibration import extrinsic as ext_mod
from calibration import intrinsic as intr_mod
from calibration import led_extrinsic as led_ext_mod
from calibration import stereo as stereo_mod
from calibration.board import BoardSpec, to_jsonable
from calibration.dataset import Session, atomic_json_write

# 超过这个"年龄"的帧视为过期：用户点了采集，但相机可能已经停流/断线
MAX_FRAME_AGE_S = 1.5
MAX_PAIR_AGE_S = 2.0

MIN_SHARPNESS = 8.0        # Laplacian 方差，低于此基本可以断定是糊的
MIN_COVERAGE = 0.008       # 内参图门限：角点凸包占画面比例
# 固定板外参/验证的板通常放在地面、离相机更远，不能用内参的 0.8% 门限。
# 按现场要求放宽到 0.1%（仅要求能检出 88 个角点并做 PnP）；低于内参门限
# 0.8% 时仍会写覆盖率偏低的告警，提示位姿/深度精度会下降。
MIN_COVERAGE_EXTRINSIC = 0.001

# LED 世界系外参的三类采集样本
LED_SINGLE_PHASE = "led_single"
LED_BOARD_PHASE = "led_board"
LED_VALIDATION_PHASE = "led_validation"


def coverage_limit_for(phase: str) -> float:
    """该阶段允许的最低角点覆盖率（凸包面积 / 画面面积）。"""
    return MIN_COVERAGE if phase == "intrinsic" else MIN_COVERAGE_EXTRINSIC


def low_coverage_warning(coverage: float) -> str:
    """覆盖率低于内参门限、但达到固定板下限时的告警文本。"""
    return ("角点覆盖率 %.2f%% 偏低（内参建议 ≥%.1f%%）；单张固定板仍可求解，"
            "但位姿/深度精度会下降" % (100 * coverage, 100 * MIN_COVERAGE))

CALIB_DIR = os.path.dirname(os.path.abspath(__file__))
# computer_code 是项目数据基准目录：api/calibration/service.py 往上两级。
PROJECT_DIR = os.path.dirname(os.path.dirname(CALIB_DIR))


def resolve_path(path: str) -> str:
    """把项目内相对路径解析成绝对路径。

    **不依赖进程当前工作目录**：相对路径一律以 ``computer_code/`` 为基准。
    绝对路径原样返回。这样从任何目录启动 preview_server / CLI 都指向同一份数据。
    """
    p = os.path.expanduser(str(path))
    if os.path.isabs(p):
        return os.path.normpath(p)
    return os.path.normpath(os.path.join(PROJECT_DIR, p))


def project_relative(path: str) -> str:
    """绝对路径 → 项目内相对路径（统一用 ``/``）；项目外路径保持绝对。"""
    try:
        rel = os.path.relpath(os.path.abspath(path), PROJECT_DIR)
    except ValueError:                      # Windows 不同盘符
        return os.path.abspath(path)
    if rel == ".." or rel.startswith(".." + os.sep):
        return os.path.abspath(path)
    return rel.replace(os.sep, "/")


_calib_env = os.environ.get("MOCAP_CALIB_DIR")
_capture_env = os.environ.get("MOCAP_CAPTURE_DIR")
if _calib_env:
    DEFAULT_SESSION_ROOT = resolve_path(_calib_env)
elif _capture_env:
    DEFAULT_SESSION_ROOT = resolve_path(os.path.join(_capture_env, "calibration"))
else:
    DEFAULT_SESSION_ROOT = os.path.join(PROJECT_DIR, "captures", "calibration")

# 跨会话复用的“最新有效”结果文件
DEFAULT_INTRINSICS_PATH = os.path.join(DEFAULT_SESSION_ROOT, "intrinsics.json")
DEFAULT_EXTRINSICS_PATH = os.path.join(DEFAULT_SESSION_ROOT, "world_extrinsics.json")

INTRINSICS_SCHEMA = "lowcost-mocap/intrinsics"
EXTRINSICS_SCHEMA = "lowcost-mocap/world-extrinsics"


def _led_params(camera: int) -> dict:
    """复用 LED 服务已保存的参数；未加载 LED 模块时退回默认值。"""
    try:
        from led.service import service as led_service
        return led_service().effective_params(int(camera))
    except Exception:
        from led.detector import default_params
        return default_params()


def _draw_led_points(gray, points) -> np.ndarray:
    """LED 标定样本的简单叠加图：绿圈 + 序号，不参与计算。"""
    img = cv2.cvtColor(np.ascontiguousarray(gray), cv2.COLOR_GRAY2BGR)
    for i, (x, y) in enumerate(np.asarray(points, np.float64).reshape(-1, 2)):
        p = (int(round(float(x))), int(round(float(y))))
        cv2.circle(img, p, 6, (0, 255, 0), 1, cv2.LINE_AA)
        cv2.putText(img, str(i), (p[0] + 7, p[1] - 4),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 255, 0), 1,
                    cv2.LINE_AA)
    return img


def _device_key(camera: int) -> str | None:
    """该逻辑相机当前绑定的设备实例 key（优先运行中的 worker）。"""
    try:
        from camera_manager import manager
        w = manager().worker(int(camera))
        if w is not None and w.device_key:
            return w.device_key
    except Exception:
        pass
    try:
        import camera_config
        item = camera_config.entry(int(camera))
        return item["device_key"] if item else None
    except Exception:
        return None


def _now_iso() -> str:
    return datetime.now().isoformat(timespec="seconds")


def _normalize_validation_units(val: dict | None) -> dict | None:
    """旧验证结果里的汇总间距误差单位是米，读回时换算成毫米一次。

    逐位置字段（``spacing_mean_abs_error_mm`` 等）一直是正确的毫米值；只有
    ``aggregate.spacing_abs_error_mm`` 在旧版本里漏乘了 1000。新版结果带
    ``unit: "mm"`` 标记，所以不会重复换算。
    """
    if not isinstance(val, dict):
        return val
    agg = val.get("aggregate") or {}
    sp = agg.get("spacing_abs_error_mm")
    if isinstance(sp, dict) and sp.get("unit") != "mm":
        for key in ("mean", "p95", "max"):
            v = sp.get(key)
            if isinstance(v, (int, float)):
                sp[key] = round(float(v) * 1000.0, 4)
        sp["unit"] = "mm"
        val["units_migrated_from_m"] = True
    return val


def _detections_for(samples, camera: int) -> list:
    """把已落盘样本还原成 ``board.Detection``，供 coverage_map 复用。"""
    key = str(int(camera))
    out = []
    for s in samples:
        d = (s.detections or {}).get(key) or {}
        raw = d.get("corners") or []
        if not d.get("ok") or not raw:
            continue
        corners = np.asarray(raw, dtype=np.float32).reshape(-1, 1, 2)
        out.append(board_mod.Detection(
            ok=True, corners=corners, method=d.get("method", ""),
            polarity=d.get("polarity", "normal"), reason="",
            quality=d.get("quality") or {}))
    return out


def _read_json_file(path: str) -> dict:
    with open(path, encoding="utf-8") as fh:
        data = json.load(fh)
    if not isinstance(data, dict):
        raise ValueError("文件内容不是 JSON 对象")
    return data


def _intrinsic_entry(camera: int, res: dict, *, device=None,
                     source: str = "computed", session_root: str | None = None) -> dict:
    """从内参结果生成跨会话文件的单相机条目。"""
    cov = res.get("coverage") or {}
    entry = {
        "index": int(camera),
        "camera": int(camera),
        "device": device,
        "device_key": res.get("device_key"),
        "K": res.get("K"),
        "D": res.get("D"),
        "rms_px": res.get("rms_px"),
        "image_size": res.get("image_size"),
        "num_views": res.get("num_views"),
        "focal_px": res.get("focal_px"),
        "principal_point_px": res.get("principal_point_px"),
        "coverage_ratio": cov.get("covered_ratio"),
        "coverage": cov or None,
        "created": res.get("created"),
        "source": source,
    }
    if session_root:
        entry["source_session"] = project_relative(session_root)
    if res.get("loaded_from"):
        entry["loaded_from"] = res["loaded_from"]
    return entry


def _validate_intrinsic_entry(entry: dict, camera: int,
                              image_size) -> list[str]:
    problems = []
    if not isinstance(entry, dict):
        return ["条目不是对象"]
    idx = entry.get("index", entry.get("camera"))
    if idx is None or int(idx) != int(camera):
        problems.append("相机编号不匹配（期望 %d，实际 %s）" % (camera, idx))
    ok, why = intr_mod.validate_result(entry)
    if not ok:
        problems.extend(why)
    try:
        size = [int(v) for v in (entry.get("image_size") or [])]
    except (TypeError, ValueError):
        size = []
    if size != [int(image_size[0]), int(image_size[1])]:
        problems.append("图像尺寸不兼容（文件 %s，当前 %s）"
                        % (size or "缺失", list(image_size)))
    return problems


def _board_mismatch(board: dict, spec: BoardSpec) -> list[str]:
    problems = []
    if not isinstance(board, dict):
        return ["文件缺少棋盘格参数"]
    for key, cast in (("cols", int), ("rows", int), ("square_mm", float),
                      ("surface_height_m", float)):
        if key not in board:
            problems.append("棋盘格缺少 %s" % key)
            continue
        try:
            same = abs(float(board[key]) - float(getattr(spec, key))) < 1e-6
        except (TypeError, ValueError):
            same = False
        if not same:
            problems.append("棋盘格 %s 不兼容（文件 %s，当前 %s）"
                            % (key, board[key], getattr(spec, key)))
    return problems


def _world_frame_mismatch(wf: dict, spec: BoardSpec) -> list[str]:
    expected = spec.world_frame()
    if not isinstance(wf, dict):
        return ["文件缺少世界坐标系定义"]
    problems = []
    for key in ("origin", "x_axis", "y_axis", "z_axis", "handedness", "unit"):
        if wf.get(key) != expected.get(key):
            problems.append("世界系 %s 不兼容" % key)
    for key in ("board_extent_x_m", "board_extent_y_m", "surface_height_m"):
        try:
            if abs(float(wf.get(key)) - float(expected.get(key))) > 1e-6:
                problems.append("世界系 %s 不兼容" % key)
        except (TypeError, ValueError):
            problems.append("世界系 %s 缺失" % key)
    return problems


def _intrinsics_snapshot(intrinsics: dict, cameras) -> dict:
    return {
        str(int(c)): {
            "K": intrinsics[str(int(c))].get("K"),
            "D": intrinsics[str(int(c))].get("D"),
            "image_size": intrinsics[str(int(c))].get("image_size"),
            "rms_px": intrinsics[str(int(c))].get("rms_px"),
        }
        for c in cameras if str(int(c)) in intrinsics
    }


def _intrinsics_mismatch(saved: dict, current: dict, cameras) -> list[str]:
    problems = []
    for c in cameras:
        key = str(int(c))
        s, cur = (saved or {}).get(key), (current or {}).get(key)
        if s is None:
            problems.append("外参文件缺少相机 %s 的内参快照" % key)
            continue
        if cur is None:
            problems.append("当前还没有相机 %s 的内参，请先载入内参" % key)
            continue
        try:
            K_ok = np.allclose(np.asarray(s["K"], float),
                               np.asarray(cur["K"], float),
                               rtol=1e-6, atol=1e-6)
            D_ok = np.allclose(np.asarray(s["D"], float).reshape(-1),
                               np.asarray(cur["D"], float).reshape(-1),
                               rtol=1e-6, atol=1e-6)
            size_ok = ([int(v) for v in s["image_size"]]
                       == [int(v) for v in cur["image_size"]])
        except (KeyError, TypeError, ValueError):
            K_ok = D_ok = size_ok = False
        if not (K_ok and D_ok and size_ok):
            problems.append("相机 %s 的内参与外参文件不兼容（K/D/图像尺寸不一致）"
                            % key)
    return problems


class CalibrationService:
    """进程级单例：持有当前会话与最近一次标定结果。"""

    def __init__(self) -> None:
        self._lock = threading.RLock()
        self._session: Session | None = None
        self._intrinsics: dict[str, dict] = {}
        self._stereo: dict | None = None
        self._extrinsic: dict | None = None
        self._validation: dict | None = None
        self._result_path: str | None = None
        # 实况预览检测缓存：只给 /api/calib/live(|/info) 和
        # /api/calib/extrinsic/overlay 复用，**不进入正式标定样本**。
        # 键含相机身份/流会话/帧序号/板规格/检测精度；只缓存实际请求过的结果。
        self._live_lock = threading.Lock()
        self._live_cache: OrderedDict = OrderedDict()
        self._live_pending: dict[tuple, threading.Event] = {}
        self._live_cache_size = 8
        self._live_hits = 0
        self._live_misses = 0

    # ------------------------------------------------------------------
    # 会话
    # ------------------------------------------------------------------
    @property
    def session(self) -> Session | None:
        return self._session

    @property
    def result_path(self) -> str | None:
        """最近一次保存的路径（项目相对）；没有可用结果时返回 None。"""
        path = self.result_path_abs
        return project_relative(path) if path else None

    @property
    def result_path_abs(self) -> str | None:
        """最近一次保存的绝对路径；优先显式导出，其次当前会话副本。"""
        if self._result_path:
            return self._result_path
        sess = self._session
        if sess is not None:
            path = os.path.join(sess.root, "calibration.json")
            if os.path.isfile(path):
                return path
        return None

    def open_session(self, *, cols: int, rows: int, square_mm: float,
                     cameras=None, session_id: str | None = None,
                     pixel_format: str = "", note: str = "",
                     surface_height_m: float = 0.003,
                     root: str | None = None) -> dict:
        spec = BoardSpec(cols=cols, rows=rows, square_mm=square_mm,
                         surface_height_m=surface_height_m)
        cams = [int(c) for c in (cameras or [0, 1])]

        size = self._probe_image_sizes(cams)
        sid = session_id or datetime.now().strftime("%Y%m%d_%H%M%S")
        path = resolve_path(root) if root else os.path.join(DEFAULT_SESSION_ROOT, sid)

        with self._lock:
            sess = Session.create_or_load(path, spec, cams, size, pixel_format)
            self._session = sess
            # 切换会话时清掉上一轮求解结果，避免张冠李戴
            self._reset_results()
        # 如果这个目录里已有求解结果（再次打开旧会话），直接恢复
        self._restore_results(sess)
        return self.status()

    def ensure_session(self, *, cols: int, rows: int, square_mm: float,
                       cameras=None, pixel_format: str = "",
                       surface_height_m: float = 0.003) -> dict:
        """幂等打开：已有会话直接复用；没有才创建。

        多个浏览器标签页同时初始化时，RLock 把“检查 + 创建”串行化，避免
        重复创建会话或清空已有内外参结果。
        """
        with self._lock:
            if self._session is not None:
                return self.status()
            return self.open_session(
                cols=cols, rows=rows, square_mm=square_mm,
                cameras=cameras, pixel_format=pixel_format,
                surface_height_m=surface_height_m)

    def reload_session(self, root: str) -> dict:
        """载入会话目录，并恢复该目录里已保存的求解结果（如果有）。"""
        sess = Session.load(resolve_path(root))
        with self._lock:
            self._session = sess
            self._reset_results()
        self._restore_results(sess)
        return self.status()

    def _restore_results(self, sess: Session) -> None:
        """把会话目录里的 result_*.json 读回内存，避免"重载后结果丢失"。"""
        def _load(name):
            path = os.path.join(sess.root, name)
            if not os.path.isfile(path):
                return None
            try:
                with open(path, encoding="utf-8") as fh:
                    return json.load(fh)
            except (OSError, ValueError):
                return None

        data = _load("result_intrinsic.json")
        if data:
            with self._lock:
                self._intrinsics = dict(data.get("intrinsics") or {})
        ext = _load("result_extrinsic.json")
        if ext:
            with self._lock:
                self._extrinsic = ext
        val = _normalize_validation_units(_load("result_validation.json"))
        if val:
            with self._lock:
                self._validation = val
        stereo = _load("result_stereo.json")
        if stereo:
            with self._lock:
                self._stereo = stereo

    def _reset_results(self) -> None:
        """清空当前会话的求解结果（调用方已持锁或处于初始化阶段）。"""
        self._intrinsics = {}
        self._stereo = None
        self._validation = None
        self._extrinsic = None

    def _invalidate(self, phase: str) -> None:
        """新增样本后，作废依赖它的求解结果，避免把旧结果当新结果保存。"""
        with self._lock:
            if phase == "intrinsic":
                self._intrinsics = {}
            if phase in ("intrinsic", "extrinsic", LED_SINGLE_PHASE,
                         LED_BOARD_PHASE):
                self._extrinsic = None
            self._validation = None

    @staticmethod
    def _classify_detection(det, phase: str, *, duplicate=None, force=False,
                            coverage_label: str = "该阶段"):
        """把检测/清晰度/覆盖率/判重结果统一映射为样本状态。"""
        status, reason, warning = "valid", "", ""
        if not det.ok:
            status, reason = "invalid", "角点检测失败：%s" % det.reason
            return status, reason, warning
        q = det.quality
        limit = coverage_limit_for(phase)
        if q["sharpness"] < MIN_SHARPNESS:
            status, reason = "invalid", ("图像偏模糊（Laplacian 方差 %.0f < %.0f）"
                                         % (q["sharpness"], MIN_SHARPNESS))
        elif q["coverage"] < limit:
            status, reason = "invalid", ("标定板在画面中太小（占画面 %.1f%%，"
                                         "%s最低 %.1f%%）"
                                         % (100 * q["coverage"],
                                            coverage_label, 100 * limit))
        elif duplicate and not force:
            status, reason = "invalid", ("与已有样本 %s 姿态几乎相同（位移 %.3f/"
                                         "尺度 %.2f/转角 %.1f°），换一个角度再采"
                                         % (duplicate["sample"], duplicate["dpos"],
                                            duplicate["dscale"], duplicate["dangle"]))
        elif q["coverage"] < MIN_COVERAGE:
            warning = low_coverage_warning(q["coverage"])
        return status, reason, warning

    def close_session(self) -> dict:
        with self._lock:
            self._session = None
            self._reset_results()
        return {"session": None}

    def _probe_image_sizes(self, cameras) -> dict[int, tuple[int, int]]:
        """每台相机各自读一帧确定图像尺寸；读不到就用请求参数兜底。

        不同相机可以有不同分辨率，不能再用一个共用尺寸。
        """
        out = {}
        for c in cameras:
            c = int(c)
            w = manager().worker(c)
            size = (1280, 720)
            if w is not None:
                f = w.latest()
                if f is not None:
                    size = (int(f.gray.shape[1]), int(f.gray.shape[0]))
                elif w.requested:
                    size = (int(w.requested["width"]),
                            int(w.requested["height"]))
            out[c] = size
        return out

    # ------------------------------------------------------------------
    # 采集
    # ------------------------------------------------------------------
    def _require_session(self) -> Session:
        if self._session is None:
            raise RuntimeError("还没有打开标定会话，请先 POST /api/calib/session")
        return self._session

    def _fresh_frame(self, camera: int, after_seq: int | None = None,
                     timeout: float = 3.0):
        """取一帧新的原始灰度图。

        给了 ``after_seq`` 就等 **seq 更新** 的帧；并且只接受采集时刻晚于
        ``worker.control_changed_mono`` 的帧——修改曝光/增益后，缓存里可能还有
        旧设置的帧，标定样本不能使用它们。
        """
        worker = manager().worker(camera)
        if worker is None:
            raise RuntimeError("相机 %d 未启动，无法采集（本模块不会自己打开设备）" % camera)
        if worker.state != "streaming":
            raise RuntimeError("相机 %d 当前状态是 %s，不是 streaming" % (camera, worker.state))
        min_mono = getattr(worker, "control_changed_mono", 0.0) or 0.0

        if after_seq is None:
            frame = worker.latest()
            if frame is None:
                frame = worker.wait_frame_since(-1, min_mono, timeout=timeout)
            elif frame.mono_ts < min_mono:
                # 曝光/增益刚改过，latest 还是旧设置的帧：等一帧新的
                frame = worker.wait_frame_since(
                    frame.seq, min_mono, timeout=timeout)
        else:
            frame = worker.wait_frame_since(after_seq, min_mono, timeout=timeout)
            if frame is None:
                raise RuntimeError(
                    "相机 %d 在 %.1f s 内没有新帧（上一张 seq=%d，"
                    "曝光/增益是否刚改过？），请等采集刷新后再按"
                    % (camera, timeout, after_seq))
        if frame is None:
            raise RuntimeError("相机 %d 还没有出帧" % camera)
        age = time.perf_counter() - frame.mono_ts
        if age > MAX_FRAME_AGE_S:
            raise RuntimeError("相机 %d 的帧已过期 %.0f ms（可能已停流），拒绝采集"
                               % (camera, age * 1000))
        return frame, age

    @staticmethod
    def _last_seq(sess: Session, camera: int, phase: str) -> int | None:
        """该相机在该阶段已存样本里的最大 seq；没有则 None。"""
        last = None
        for s in sess.samples:
            if s.kind != "single" or s.phase != phase:
                continue
            meta = s.images.get(str(camera)) or {}
            if meta.get("seq") is not None:
                last = int(meta["seq"])
        return last

    @staticmethod
    def _last_pair_key(sess: Session, phase: str):
        """最近一条同步帧组各相机的 seq 元组，用于判断是否真的换了新帧组。"""
        for s in reversed(sess.samples):
            if s.kind != "stereo" or s.phase != phase:
                continue
            try:
                return tuple(int(s.images[k]["seq"])
                             for k in sorted(s.images, key=int))
            except (KeyError, TypeError, ValueError):
                return None
        return None

    def capture_single(self, camera: int, *, force: bool = False,
                       phase: str = "intrinsic") -> dict:
        sess = self._require_session()
        spec = sess.spec
        camera = int(camera)

        # 一次采集只取一张新帧、只做一次棋盘格检测；不做三帧稳定性检查。
        # 曝光/增益修改后的旧帧防护由 _fresh_frame 的 control_changed_mono 负责。
        frame, age = self._fresh_frame(
            camera, after_seq=self._last_seq(sess, camera, phase))
        gray = frame.gray
        det = board_mod.detect(gray, spec)
        overlay = board_mod.draw_overlay(gray, det, spec, label_step=4)

        meta = self._side_meta(frame, camera)
        meta["frame_age_ms"] = round(age * 1000.0, 1)

        sig = board_mod.pose_signature(det, spec) if det.ok else {}
        # 外参阶段板是固定的，多拍几张本来就应该几乎一样，不做判重
        dup = (None if (not det.ok or phase == "extrinsic")
               else board_mod.is_duplicate(sig, sess.signatures(camera, phase=phase)))
        status, reason, warning = self._classify_detection(
            det, phase, duplicate=dup, force=force)
        if status == "valid":
            meta["signature"] = sig

        sample = sess.add_single(camera, gray, det, meta, overlay=overlay,
                                 status=status, reason=reason, note=warning,
                                 signature=meta.get("signature", {}), phase=phase)
        self._invalidate(phase)

        return {
            "ok": status == "valid",
            "sample": sample.id,
            "camera": camera,
            "phase": phase,
            "status": status,
            "reason": reason,
            "warning": warning,
            "detection": det.to_dict(),
            "quality": det.quality,
            "frame_age_ms": meta["frame_age_ms"],
            "stats": sess.stats(),
            "message": ("已采集 %s（相机 %d，%s）" % (sample.id, camera, phase)
                        if status == "valid" else "未计入有效样本：%s" % reason),
        }

    @staticmethod
    def _last_single_pair_seq(sess: Session, phase: str) -> int | None:
        """外参样本里记录的最大同步帧对序号（双相机同帧采集时写入）。"""
        last = None
        for s in sess.samples:
            if s.kind != "single" or s.phase != phase:
                continue
            for meta in (s.images or {}).values():
                v = meta.get("pair_seq")
                if v is not None:
                    last = int(v) if last is None else max(last, int(v))
        return last

    def _acquire_sync_group(self, sess: Session, *, last_key=None,
                            last_pair_seq: int | None = None,
                            force: bool = False, timeout: float = 1.5):
        """从运行中的同步服务取一组**新**同步帧；重复帧组会被拒绝。"""
        svc = sync_service()
        deadline = time.perf_counter() + timeout
        while True:
            recents = svc.recent_groups(1)
            if not recents:
                raise RuntimeError("还没有同步帧组：确认相机都在 streaming，"
                                   "且 /api/sync/status 的 groups_total 在增长")
            rec = recents[0]
            key = tuple(rec.frames[c].seq for c in rec.cameras)
            same = ((last_key is not None and tuple(last_key) == key)
                    or (last_pair_seq is not None
                        and last_pair_seq == rec.group_seq))
            if force or not same:
                break
            if time.perf_counter() > deadline:
                raise RuntimeError(
                    "最近一组同步帧（seq=%s）已经采过，%.1f s 内没有新帧组，"
                    "请稍后再按" % (key, timeout))
            time.sleep(0.05)

        age = time.perf_counter() - rec.created_mono
        if age > MAX_PAIR_AGE_S:
            raise RuntimeError("最近一组同步帧已过期 %.0f ms，请重新触发（相机是否停流？）"
                               % (age * 1000))
        if rec.span_ms > svc.max_dt_ms + 1e-6:
            raise RuntimeError("帧组时间跨度 %.1f ms 超过阈值 %.0f ms"
                               % (rec.span_ms, svc.max_dt_ms))

        for cam in rec.cameras:
            frame = rec.frames[cam]
            want = sess.image_size_for(cam)
            if (frame.gray.shape[1], frame.gray.shape[0]) != want:
                raise RuntimeError(
                    "相机 %d 当前分辨率与会话登记的不一致（%s vs %s）"
                    % (cam, frame.gray.shape[:2][::-1], want))
        return rec, age

    # 兼容旧名
    def _acquire_sync_pair(self, sess, **kw):
        return self._acquire_sync_group(sess, **kw)

    def capture_group(self, *, force: bool = False,
                      phase: str = "validation") -> dict:
        """采集一组多相机同步帧。默认写 validation；外参用 capture_extrinsic_group。

        组里实际有几台相机就采几台；某台相机本组缺席时按“缺失”记录，不会
        用其它相机的图像补位。
        """
        sess = self._require_session()
        spec = sess.spec
        cams = [int(c) for c in sess.cameras]
        if len(cams) < 2:
            raise RuntimeError("会话只登记了 %d 台相机，无法做多相机采集" % len(cams))

        rec, age = self._acquire_sync_group(
            sess, last_key=self._last_pair_key(sess, phase), force=force)
        present = [c for c in cams if c in rec.frames]
        if len(present) < 2:
            raise RuntimeError("本次同步帧组只有 %d 台相机（%s），至少需要 2 台"
                               % (len(present), present))

        dets, grays, overlay = {}, {}, {}
        for cam in present:
            frame = rec.frames[cam]
            det = board_mod.detect(frame.gray, spec)
            dets[cam] = det
            grays[cam] = frame.gray
            overlay[str(cam)] = board_mod.draw_overlay(
                frame.gray, det, spec, label_step=3)

        ok_cams = [c for c in present if dets[c].ok]
        status, reason, warning = "valid", "", ""
        signature = {}
        if len(ok_cams) < 2:
            status = "invalid"
            reason = "同步帧组里检测到完整棋盘格的相机不足 2 台：%s" % (
                "，".join("相机%d %s" % (c, dets[c].reason or "OK")
                         for c in present))
        else:
            signature = board_mod.pose_signature(dets[ok_cams[0]], spec)
            dup = board_mod.is_duplicate(signature,
                                         sess.signatures(ok_cams[0], kind="stereo"))
            min_cov = min(dets[c].quality["coverage"] for c in ok_cams)
            min_sharp = min(dets[c].quality["sharpness"] for c in ok_cams)
            if min_sharp < MIN_SHARPNESS:
                status, reason = "invalid", "至少一路图像偏模糊"
            elif min_cov < MIN_COVERAGE_EXTRINSIC:
                status, reason = "invalid", (
                    "至少一路标定板太小（最低 %.1f%%，外参/验证最低 %.1f%%）"
                    % (100 * min_cov, 100 * MIN_COVERAGE_EXTRINSIC))
            elif dup and not force:
                status, reason = "invalid", (
                    "与已有帧组 %s 姿态几乎相同，换一个角度再采" % dup["sample"])
            elif min_cov < MIN_COVERAGE:
                warning = low_coverage_warning(min_cov)

        group_meta = {str(c): self._side_meta(rec.frames[c], c) for c in present}
        for c in present:
            group_meta[str(c)]["pair_seq"] = int(rec.group_seq)
            group_meta[str(c)]["group_seq"] = int(rec.group_seq)
            group_meta[str(c)]["dt_ms"] = round(float(rec.span_ms), 3)
            group_meta[str(c)]["span_ms"] = round(float(rec.span_ms), 3)
        sample = sess.add_group(
            group_meta, grays, dets, dt_ms=rec.span_ms, overlay=overlay,
            status=status, reason=reason, signature=signature, phase=phase,
            note=warning)
        self._invalidate(phase)

        return {
            "ok": status == "valid",
            "sample": sample.id,
            "status": status,
            "reason": reason,
            "warning": warning,
            "dt_ms": round(rec.span_ms, 3),
            "span_ms": round(rec.span_ms, 3),
            "pair_seq": rec.group_seq,
            "group_seq": rec.group_seq,
            "cameras": present,
            "detections": {str(c): dets[c].to_dict() for c in present},
            "frame_age_ms": round(age * 1000.0, 1),
            "stats": sess.stats(),
            "message": ("已采集帧组 %s（%d 台相机，跨度 %.1f ms）"
                        % (sample.id, len(present), rec.span_ms)
                        if status == "valid" else "未计入有效帧组：%s" % reason),
            "caveat": "帧组来自软件级时间戳分组，非硬件曝光同步；仅适用于静止标定板",
        }

    # 兼容旧名
    def capture_stereo(self, *, force: bool = False,
                       phase: str = "validation") -> dict:
        return self.capture_group(force=force, phase=phase)

    # ------------------------------------------------------------------
    # 世界系外参：固定棋盘格 + solvePnP
    # ------------------------------------------------------------------
    def capture_extrinsic(self, camera: int) -> dict:
        """外参阶段单相机采集（CLI/旧接口保留；网页已改为双相机同帧采集）。"""
        return self.capture_single(camera, force=True, phase="extrinsic")

    def capture_extrinsic_group(self, *, force: bool = False) -> dict:
        """一次采集一组多相机同步帧，分别存进各相机的 extrinsic 阶段。

        每台相机的检测质量、有效状态独立判断；一张有效图就足够 ``solvePnP``。
        复用 ``SyncService``，不会重新打开相机；同一帧组被拒绝重复采集。
        """
        sess = self._require_session()
        spec = sess.spec
        cams = [int(c) for c in sess.cameras]
        if len(cams) < 2:
            raise RuntimeError("会话只登记了 %d 台相机，无法同时采集" % len(cams))

        independent = False
        rec = None
        age = 0.0
        try:
            rec, age = self._acquire_sync_group(
                sess, last_pair_seq=self._last_single_pair_seq(sess, "extrinsic"),
                force=force)
            frames_by_cam = {c: rec.frames[c] for c in cams if c in rec.frames}
        except RuntimeError as exc:
            # 没有可用同步帧组（长曝光/少相机）时，各相机独立取一张新帧。
            # 即使没检测到角点也保存原始 PNG，便于后端处理；这些样本不会
            # 标记为 valid，也不会参与 solvePnP。
            independent = True
            frames_by_cam = {}
            for cam in cams:
                worker = manager().worker(cam)
                if worker is None or worker.state != "streaming":
                    continue
                try:
                    frame, _age = self._fresh_frame(cam, after_seq=None, timeout=4.0)
                except Exception:
                    continue
                frames_by_cam[cam] = frame
            if not frames_by_cam:
                raise RuntimeError("没有可采集的相机帧（同步帧组不可用：%s）" % exc)

        present = [c for c in cams if c in frames_by_cam]
        results = {}

        for cam in present:
            frame = frames_by_cam[cam]
            det = board_mod.detect(frame.gray, spec)
            overlay = board_mod.draw_overlay(frame.gray, det, spec, label_step=3)
            status, reason, warning = self._classify_detection(
                det, "extrinsic", coverage_label="外参")

            meta = self._side_meta(frame, cam)
            if rec is not None:
                meta["pair_seq"] = int(rec.group_seq)
                meta["group_seq"] = int(rec.group_seq)
                meta["dt_ms"] = round(float(rec.span_ms), 3)
                meta["span_ms"] = round(float(rec.span_ms), 3)
            else:
                meta["independent"] = True
            sample = sess.add_single(
                cam, frame.gray, det, meta, overlay=overlay,
                status=status, reason=reason, note=warning,
                signature=(board_mod.pose_signature(det, spec) if det.ok else {}),
                phase="extrinsic")
            results[str(cam)] = {
                "ok": status == "valid",
                "status": status,
                "reason": reason,
                "warning": warning,
                "sample": sample.id,
                "detection": det.to_dict(),
                "quality": det.quality,
                "frames": sess.stats()["by_phase"]["extrinsic"].get(str(cam), 0),
            }
        self._invalidate("extrinsic")

        ok = all(v["ok"] for v in results.values())
        summary = "，".join("相机 %s %s" % (k, "有效" if v["ok"] else "已保存/无角点")
                           for k, v in results.items())
        span = rec.span_ms if rec is not None else None
        return {
            "ok": ok,
            "saved": len(results),
            "independent": independent,
            "message": ("已保存 %d 张原始图（%s%s）"
                        % (len(results), summary,
                           "，独立采集" if independent else
                           ("，跨度 %.1f ms" % span if span is not None else ""))),
            "pair_seq": rec.group_seq if rec is not None else None,
            "group_seq": rec.group_seq if rec is not None else None,
            "dt_ms": round(span, 3) if span is not None else None,
            "span_ms": round(span, 3) if span is not None else None,
            "frame_age_ms": round(age * 1000.0, 1) if rec is not None else None,
            "cameras": results,
            "stats": sess.stats(),
            "caveat": ("各相机独立采集，非同步帧组；无角点的样本仅保存原始图，"
                       "不会参与 solvePnP" if independent else
                       "帧组来自软件级时间戳分组，非硬件曝光同步；仅适用于静止标定板"),
        }

    # 兼容旧名
    def capture_extrinsic_pair(self, *, force: bool = False) -> dict:
        return self.capture_extrinsic_group(force=force)

    # ------------------------------------------------------------------
    # LED 世界系外参：单 LED / 三点板 / 地面基准
    # ------------------------------------------------------------------
    def capture_led_group(self, *, expected: int, phase: str,
                          force: bool = False) -> dict:
        """采集一组同步帧，按预期 LED 数检测（单 LED=1，三点板=3）。"""
        from led.detector import detect_leds
        sess = self._require_session()
        cams = [int(c) for c in sess.cameras]
        if len(cams) < 2:
            raise RuntimeError("会话只登记了 %d 台相机" % len(cams))
        expected = int(expected)
        rec, age = self._acquire_sync_group(
            sess, last_key=self._last_pair_key(sess, phase), force=force)
        present = [c for c in cams if c in rec.frames]
        if len(present) < 2:
            raise RuntimeError("本次同步帧组只有 %d 台相机（%s），至少需要 2 台"
                               % (len(present), present))

        dets, grays, overlays = {}, {}, {}
        valid = []
        count_by_cam = {}
        for cam in present:
            frame = rec.frames[cam]
            try:
                det = detect_leds(frame.gray, _led_params(cam))
                leds = det.get("leds") or []
            except Exception as exc:
                leds = []
                det = {"warnings": [str(exc).strip().splitlines()[-1]]}
            pts = np.array([[float(d["x"]), float(d["y"])] for d in leds],
                           np.float64).reshape(-1, 2)
            n = len(pts)
            count_by_cam[str(cam)] = n
            ok = n == expected
            if ok:
                valid.append(cam)
            dets[cam] = board_mod.Detection(
                ok=ok,
                corners=(pts.reshape(-1, 1, 2) if ok else None),
                method="led_%d" % expected,
                polarity="normal",
                reason=("" if ok else "检测到 %d 个 LED，期望 %d 个" % (n, expected)),
                quality={"count": n, "expected": expected,
                         "warnings": list(det.get("warnings") or [])},
            )
            grays[cam] = frame.gray
            overlays[str(cam)] = _draw_led_points(frame.gray, pts)

        status = "valid" if len(valid) >= 2 else "invalid"
        reason = ""
        if status != "valid":
            reason = ("本组只有 %d 台相机检测到 %d 个 LED（至少 2 台）"
                      % (len(valid), expected))
        meta = {str(c): self._side_meta(rec.frames[c], c) for c in present}
        for c in present:
            meta[str(c)].update({
                "pair_seq": int(rec.group_seq),
                "group_seq": int(rec.group_seq),
                "dt_ms": round(float(rec.span_ms), 3),
                "span_ms": round(float(rec.span_ms), 3),
            })
        sample = sess.add_group(
            meta, grays, dets, dt_ms=rec.span_ms, overlay=overlays,
            status=status, reason=reason, signature={}, phase=phase,
            note=("LED 数：%s" % count_by_cam))
        self._invalidate(phase)
        return {
            "ok": status == "valid",
            "sample": sample.id,
            "phase": phase,
            "expected": expected,
            "status": status,
            "reason": reason,
            "counts": count_by_cam,
            "valid_cameras": valid,
            "cameras": present,
            "group_seq": rec.group_seq,
            "span_ms": round(rec.span_ms, 3),
            "frame_age_ms": round(age * 1000.0, 1),
            "stats": sess.stats(),
            "message": ("已采集 %s（%d 台相机，%d 个 LED）"
                        % (sample.id, len(present), expected)
                        if status == "valid" else "未计入有效样本：%s" % reason),
        }

    def capture_led_single(self, *, force: bool = False) -> dict:
        return self.capture_led_group(expected=1, phase=LED_SINGLE_PHASE,
                                      force=force)

    def capture_led_board(self, *, force: bool = False) -> dict:
        return self.capture_led_group(expected=3, phase=LED_BOARD_PHASE,
                                      force=force)

    def capture_led_validation(self, *, force: bool = False) -> dict:
        return self.capture_led_group(expected=3, phase=LED_VALIDATION_PHASE,
                                      force=force)

    def capture_led_base(self, *, force: bool = False) -> dict:
        out = self.capture_led_group(expected=3, phase=LED_BOARD_PHASE,
                                     force=force)
        if out.get("ok"):
            self.set_led_base_placement(out["sample"])
            out["base_placement"] = out["sample"]
        return out

    def set_led_base_placement(self, sample_id: str) -> dict:
        sess = self._require_session()
        target = next((s for s in sess.samples
                       if s.id == sample_id and s.phase == LED_BOARD_PHASE), None)
        if target is None:
            raise ValueError("找不到三点板摆位 %s" % sample_id)
        if target.status != "valid":
            raise ValueError("摆位 %s 不是有效样本：%s" % (sample_id, target.reason))
        sess.meta["led_base_placement"] = sample_id
        sess.save()
        return {"ok": True, "base_placement": sample_id,
                "stats": sess.stats()}

    def led_base_placement(self) -> str | None:
        sess = self._require_session()
        return sess.meta.get("led_base_placement")

    def _led_observations(self, phase: str, expected: int):
        sess = self._require_session()
        cams = [int(c) for c in sess.cameras]
        obs = {}
        for s in sess.group_samples(phase=phase):
            dets = {}
            for c in cams:
                corners = s.corners(c)
                if corners is None:
                    continue
                pts = np.asarray(corners, np.float64).reshape(-1, 2)
                if len(pts) == expected and np.isfinite(pts).all():
                    dets[c] = pts
            if len(dets) >= 2:
                obs[s.id] = dets
        return obs

    def _led_pair_counts(self, phase: str, expected: int) -> dict:
        """统计每对相机在某一 LED 阶段共同有效的摆位数。

        只统计整组 valid 的样本；某个相机漏检/多检（点数不等于 expected）
        时不计入该相机，也不计入它参与的任何相机对。
        """
        sess = self._session
        if sess is None:
            return {}
        cams = [int(c) for c in sess.cameras]
        pairs = {"%d-%d" % (a, b): 0
                 for a, b in itertools.combinations(cams, 2)}
        for s in sess.group_samples(phase=phase):
            ok = []
            for c in cams:
                corners = s.corners(c)
                if corners is None:
                    continue
                pts = np.asarray(corners, np.float64).reshape(-1, 2)
                if len(pts) == expected and np.isfinite(pts).all():
                    ok.append(c)
            if len(ok) < 2:
                continue
            for a, b in itertools.combinations(ok, 2):
                key = "%d-%d" % (a, b)
                if key in pairs:
                    pairs[key] += 1
        return pairs

    def solve_led_extrinsic(self, *, ref_camera: int | None = None,
                            base_placement: str | None = None,
                            flip180: bool = False,
                            orientation_confirmed: bool = False) -> dict:
        sess = self._require_session()
        cams = [int(c) for c in sess.cameras]
        missing = [str(c) for c in cams if str(c) not in self._intrinsics]
        if missing:
            raise ValueError("相机 %s 还没有内参结果，请先完成棋盘格内参标定"
                             % ", ".join(missing))
        singles = self._led_observations(LED_SINGLE_PHASE, 1)
        boards = self._led_observations(LED_BOARD_PHASE, 3)
        if len(singles) < 5:
            raise ValueError("单 LED 摆位只有 %d 个，至少需要 5 个（建议 10–20 个）"
                             % len(singles))
        if len(boards) < 2:
            raise ValueError("三点板摆位只有 %d 个，至少需要 2 个（建议 6–10 个）"
                             % len(boards))
        base = base_placement or self.led_base_placement()
        if base is None:
            raise ValueError("还没有指定地面基准摆位，请先选择一个三点板摆位")
        base = str(base)
        if base not in boards:
            raise ValueError("基准摆位 %s 没有有效的三点板观测" % base)
        intr = {c: (intr_mod.K_from(self._intrinsics[str(c)]),
                    intr_mod.D_from(self._intrinsics[str(c)]))
                for c in cams if str(c) in self._intrinsics}
        rig = led_ext_mod.solve(
            singles, boards, intr, ref_camera=ref_camera,
            base_placement=base, flip180=flip180, robust=True,
            orientation_confirmed=orientation_confirmed)
        rig["created"] = _now_iso()
        rig["computed_at"] = rig["created"]
        rig["source"] = "computed"
        rig["source_session"] = project_relative(sess.root)
        rig["cameras_used"] = [int(c) for c in rig.get("cameras_used") or cams]
        rig["camera_pair"] = rig["cameras_used"][:2]
        rig["intrinsics"] = _intrinsics_snapshot(self._intrinsics,
                                                 rig["cameras_used"])
        rig["device_keys"] = {str(c): _device_key(c)
                              for c in rig["cameras_used"]}
        for c in rig["cameras_used"]:
            if str(c) in rig.get("cameras", {}):
                rig["cameras"][str(c)]["device_key"] = _device_key(c)
        rig["single_placements_used"] = sorted(singles)
        rig["board_placements_used"] = sorted(boards)

        rms = float(rig.get("reprojection_rms_px") or 999.0)
        max_edge = 0.0
        for st in (rig.get("placements") or {}).values():
            max_edge = max(max_edge, max([abs(v) for v in
                                          st.get("edge_error_mm") or [0.0]]))
        quality_ok = (len(rig["cameras_used"]) >= 2
                      and len(rig.get("placements") or {}) >= 3
                      and rms <= 1.0 and max_edge <= 8.0)
        rig["quality"] = {
            "accepted": bool(quality_ok),
            "reprojection_rms_px": rms,
            "max_edge_error_mm": round(max_edge, 3),
            "criteria": "RMS <= 1.0 px 且最大三边误差 <= 8 mm 且 >=3 个板摆位",
        }
        if not quality_ok:
            rig.setdefault("warnings", []).append(
                "LED 外参未达到保存门槛（RMS %.3f px，最大边误差 %.1f mm），"
                "仅写入会话结果，不覆盖跨会话最新外参" % (rms, max_edge))

        with self._lock:
            self._extrinsic = rig

        saved_to = None
        save_errors = []
        try:
            saved_to = project_relative(
                sess.save_result("result_extrinsic.json", rig))
        except Exception as exc:
            save_errors.append("会话结果保存失败：%s"
                               % str(exc).strip().splitlines()[-1])
        latest_saved, latest_error = False, None
        # 未人工确认方向或未达质量门槛时，不覆盖已验证的最新外参。
        if quality_ok and orientation_confirmed:
            try:
                self._save_latest_extrinsics(rig)
                latest_saved = True
            except Exception as exc:
                latest_error = str(exc).strip().splitlines()[-1]
                save_errors.append("最新外参保存失败：%s" % latest_error)
        else:
            save_errors.append("质量门槛或方向确认未通过，未写入世界系外参最新文件")
        out = dict(rig)
        out.update({"saved_to": saved_to,
                    "latest_path": project_relative(DEFAULT_EXTRINSICS_PATH),
                    "latest_saved": latest_saved, "latest_error": latest_error,
                    "save_errors": save_errors})
        return out

    def confirm_led_orientation(self, confirmed: bool = True) -> dict:
        sess = self._require_session()
        rig = self._extrinsic
        if not rig or rig.get("target_type") != "led_triangle":
            raise ValueError("还没有 LED 外参结果，请先解 LED 外参")
        rig["orientation_confirmed"] = bool(confirmed)
        rig["orientation_ok"] = bool(confirmed)
        sess.save_result("result_extrinsic.json", rig)
        latest_saved = False
        latest_error = None
        if confirmed:
            if (rig.get("quality") or {}).get("accepted"):
                try:
                    self._save_latest_extrinsics(rig)
                    latest_saved = True
                except Exception as exc:
                    latest_error = str(exc).strip().splitlines()[-1]
            else:
                latest_error = "质量门槛未通过，未写入最新世界系外参"
        return {"ok": True, "orientation_confirmed": bool(confirmed),
                "latest_saved": latest_saved, "latest_error": latest_error,
                "extrinsic": rig}

    def validate_led_extrinsic(self) -> dict:
        sess = self._require_session()
        rig = self._extrinsic
        if not rig or rig.get("target_type") != "led_triangle":
            raise ValueError("还没有 LED 外参结果")
        cams = [int(c) for c in rig.get("cameras_used") or []]
        intr = {c: (intr_mod.K_from(self._intrinsics[str(c)]),
                    intr_mod.D_from(self._intrinsics[str(c)]))
                for c in cams if str(c) in self._intrinsics}
        poses = {c: (np.asarray(rig["cameras"][str(c)]["R"], np.float64),
                     np.asarray(rig["cameras"][str(c)]["t"], np.float64))
                 for c in cams if str(c) in rig.get("cameras", {})}
        obs = {}
        for s in sess.group_samples(phase=LED_VALIDATION_PHASE):
            dets = {}
            for c in poses:
                corners = s.corners(c)
                if corners is None:
                    continue
                pts = np.asarray(corners, np.float64).reshape(-1, 2)
                if len(pts) == 3:
                    dets[c] = pts
            if len(dets) >= 2:
                obs[s.id] = dets
        if len(obs) < 1:
            raise ValueError("没有独立的 LED 验证摆位；请先采集三点板验证组")
        val = led_ext_mod.validate_board_observations(obs, poses, intr)
        val.update({"created": _now_iso(),
                    "source": "led_triangle",
                    "sample_ids": sorted(obs)})
        sess.save_result("result_led_validation.json", val)
        self._validation = val
        rig["validation"] = val
        rig["orientation_ok"] = bool(rig.get("orientation_confirmed"))
        return val

    def solve_extrinsic(self, *, flip180: bool = False, flip_cam=None,
                        orientation_confirmed: bool = False, exclude=()) -> dict:
        sess = self._require_session()
        cams = [int(c) for c in sess.cameras]
        if len(cams) < 2:
            raise ValueError("会话只登记了 %d 台相机" % len(cams))
        missing = [str(c) for c in cams if str(c) not in self._intrinsics]
        if missing:
            raise ValueError("相机 %s 还没有内参结果，请先执行内参标定"
                             % ", ".join(missing))

        frames, ids, low_cov, used = {}, {}, [], []
        for cam in cams:
            samples = sess.single_samples(cam, phase="extrinsic", exclude=exclude)
            if len(samples) < ext_mod.MIN_FRAMES:
                raise ValueError(
                    "相机 %d 的外参图像只有 %d 张，至少需要 %d 张（建议 %d 张）"
                    % (cam, len(samples), ext_mod.MIN_FRAMES,
                       ext_mod.RECOMMENDED_FRAMES))
            frames[cam] = [s.corners(cam) for s in samples]
            ids[cam] = [s.id for s in samples]
            used.append(cam)
            low_cov += [s.id for s in samples if s.note]
        rig = ext_mod.solve_rig_multi(
            frames, sess.spec,
            {c: (intr_mod.K_from(self._intrinsics[str(c)]),
                 intr_mod.D_from(self._intrinsics[str(c)])) for c in used},
            flip180=flip180, flip_cam=flip_cam,
            orientation_confirmed=orientation_confirmed)
        rig["created"] = _now_iso()
        rig["computed_at"] = rig["created"]
        rig["camera_pair"] = [used[0], used[1]]
        rig["cameras_used"] = used
        rig["frames"] = {str(k): v for k, v in ids.items()}
        rig["intrinsic_rms_px"] = {str(c): self._intrinsics[str(c)].get("rms_px")
                                   for c in used}
        rig["world_frame"] = sess.spec.world_frame()
        rig["intrinsics"] = _intrinsics_snapshot(self._intrinsics, used)
        rig["device_keys"] = {str(c): _device_key(c) for c in used}
        for c in used:
            if str(c) in rig.get("cameras", {}):
                rig["cameras"][str(c)]["device_key"] = _device_key(c)
        rig["source"] = "computed"
        rig["source_session"] = project_relative(sess.root)
        if low_cov:
            rig.setdefault("warnings", []).append(
                "外参图覆盖率偏低：%s。单张固定板仍可求解，但位姿/深度精度会下降；"
                "条件允许时请把板移近或更正对相机后重采"
                % "、".join(sorted(set(low_cov))))

        with self._lock:
            self._extrinsic = rig

        save_errors = []
        saved_to = None
        try:
            saved_to = sess.save_result("result_extrinsic.json", rig)
            saved_to = project_relative(saved_to)
        except Exception as exc:
            save_errors.append("会话外参结果保存失败：%s"
                               % str(exc).strip().splitlines()[-1])

        latest_saved, latest_error = False, None
        try:
            self._save_latest_extrinsics(rig)
            latest_saved = True
        except Exception as exc:
            latest_error = str(exc).strip().splitlines()[-1]
            save_errors.append("最新外参文件保存失败：%s" % latest_error)

        out = dict(rig)
        out.update({
            "saved_to": saved_to,
            "latest_path": project_relative(DEFAULT_EXTRINSICS_PATH),
            "latest_saved": latest_saved, "latest_error": latest_error,
            "save_errors": save_errors,
        })
        return out

    # ------------------------------------------------------------------
    # 跨会话最新结果：自动保存 / 载入
    # ------------------------------------------------------------------
    def _save_latest_intrinsics(self, results: dict) -> str:
        """把本次成功的相机合并进 captures/calibration/intrinsics.json。"""
        sess = self._require_session()
        path = DEFAULT_INTRINSICS_PATH
        existing = {}
        if os.path.isfile(path):
            try:
                existing = _read_json_file(path)
            except (OSError, ValueError):
                existing = {}
        raw = existing.get("cameras")
        cameras = dict(raw) if isinstance(raw, dict) else {}
        for key, res in results.items():
            cam = int(key)
            w = manager().worker(cam)
            cameras[str(cam)] = _intrinsic_entry(
                cam, res, device=(w.device_name if w else None),
                source=res.get("source", "computed"), session_root=sess.root)
        payload = {
            "schema": INTRINSICS_SCHEMA,
            "version": 1,
            "created": existing.get("created") or _now_iso(),
            "updated": _now_iso(),
            "cameras": cameras,
        }
        atomic_json_write(path, payload)
        return project_relative(path)

    def _save_latest_extrinsics(self, rig: dict) -> str:
        """保存最新有效世界系外参（未确认方向也保存为待确认结果）。"""
        sess = self._require_session()
        cams = [int(c) for c in sess.cameras]
        payload = dict(rig)
        common = {
            "schema": EXTRINSICS_SCHEMA,
            "version": 1,
            "created": rig.get("created") or _now_iso(),
            "updated": _now_iso(),
            "source_session": project_relative(sess.root),
            "intrinsics": rig.get("intrinsics")
            or _intrinsics_snapshot(self._intrinsics, cams),
            "orientation_confirmed": bool(rig.get("orientation_confirmed")),
        }
        payload.update(common)
        if rig.get("target_type") != "led_triangle":
            # 旧棋盘格外参格式；LED 结果使用板坐标系，不注入棋盘格 board/world_frame。
            payload.update({
                "board": rig.get("board") or sess.spec.to_dict(),
                "world_frame": rig.get("world_frame") or sess.spec.world_frame(),
            })
        atomic_json_write(DEFAULT_EXTRINSICS_PATH, payload)
        return project_relative(DEFAULT_EXTRINSICS_PATH)

    def _invalidate_extrinsic_if_intrinsics_changed(self) -> bool:
        """新内参与已解外参的内参快照不一致时，旧外参必须作废。"""
        rig = self._extrinsic
        sess = self._session
        if not rig or sess is None:
            return False
        snap = rig.get("intrinsics")
        if not isinstance(snap, dict) or not snap:
            return False                  # 旧格式结果没有快照，无法可靠比较
        cams = [int(c) for c in sess.cameras]
        if not _intrinsics_mismatch(snap, self._intrinsics, cams):
            return False
        with self._lock:
            self._extrinsic = None
            self._validation = None
        return True

    def _load_result_file(self, path, default_path, schema, kind, file_label):
        sess = self._require_session()
        if len(sess.cameras) < 2:
            raise ValueError("会话只登记了 %d 台相机，无法载入双相机%s"
                             % (len(sess.cameras), kind))
        p = resolve_path(path or default_path)
        rel = project_relative(p)
        if not os.path.isfile(p):
            raise FileNotFoundError("%s不存在：%s" % (file_label, rel))
        try:
            data = _read_json_file(p)
        except (OSError, ValueError) as exc:
            raise ValueError("%s读取失败：%s" % (file_label, exc))
        if data.get("schema") != schema:
            raise ValueError("%s格式不兼容（schema=%r，期望 %r）"
                             % (file_label, data.get("schema"), schema))
        return sess, data, rel

    def load_intrinsics(self, path: str | None = None) -> dict:
        """从跨会话 intrinsics.json 恢复 K/D，不重新采集或重算。

        只应用通过校验的相机；校验失败的相机保持当前内存结果不变。
        """
        sess, data, rel = self._load_result_file(
            path, DEFAULT_INTRINSICS_PATH, INTRINSICS_SCHEMA, "内参", "内参文件")
        cameras = data.get("cameras")
        if not isinstance(cameras, dict):
            raise ValueError("内参文件格式不兼容：缺少 cameras 对象")

        cams = [int(c) for c in sess.cameras]
        loaded, problems = {}, {}
        for cam in cams:
            key = str(cam)
            entry = cameras.get(key)
            if not isinstance(entry, dict):
                problems[key] = "文件中没有相机 %s 的内参" % key
                continue
            size = sess.image_size_for(cam)
            why = _validate_intrinsic_entry(entry, cam, size)
            if why:
                problems[key] = "；".join(why)
                continue
            K = np.asarray(entry["K"], np.float64)
            loaded[key] = {
                "camera": cam,
                "K": entry["K"],
                "D": entry["D"],
                "rms_px": entry.get("rms_px"),
                "image_size": [int(v) for v in entry["image_size"]],
                "num_views": entry.get("num_views"),
                "focal_px": entry.get("focal_px") or [float(K[0, 0]), float(K[1, 1])],
                "principal_point_px": entry.get("principal_point_px")
                or [float(K[0, 2]), float(K[1, 2])],
                "coverage": entry.get("coverage")
                or {"covered_ratio": entry.get("coverage_ratio")},
                "created": entry.get("created"),
                "source": "loaded",
                "loaded_from": rel,
                "loaded_at": _now_iso(),
            }
        if not loaded:
            raise ValueError("内参文件不兼容，未载入任何相机：%s"
                             % "；".join(problems.values()))

        with self._lock:
            self._intrinsics.update(loaded)

        save_error = None
        try:
            sess.save_result("result_intrinsic.json", {
                "intrinsics": self._intrinsics, "loaded_from": rel,
                "loaded_at": _now_iso(), "errors": problems})
            saved_to = project_relative(os.path.join(sess.root,
                                                     "result_intrinsic.json"))
        except Exception as exc:
            saved_to = None
            save_error = str(exc).strip().splitlines()[-1]

        extrinsic_invalidated = self._invalidate_extrinsic_if_intrinsics_changed()
        return {"loaded": loaded, "errors": problems, "path": rel,
                "saved_to": saved_to, "save_error": save_error,
                "extrinsic_invalidated": extrinsic_invalidated}

    def load_extrinsics(self, path: str | None = None) -> dict:
        """从跨会话 world_extrinsics.json 恢复外参，不重新采集或求解。"""
        sess, data, rel = self._load_result_file(
            path, DEFAULT_EXTRINSICS_PATH, EXTRINSICS_SCHEMA,
            "外参", "世界系外参文件")
        if data.get("target_type") == "led_triangle":
            return self._load_led_extrinsics(sess, data, rel)

        cams = [int(c) for c in sess.cameras]
        problems = _board_mismatch(data.get("board") or {}, sess.spec)
        problems += _world_frame_mismatch(data.get("world_frame") or {}, sess.spec)
        cameras = data.get("cameras")
        if not isinstance(cameras, dict):
            problems.append("文件缺少 cameras 对象")
            cameras = {}
        # 只使用文件里确实存在的相机（旧的双相机结果可以在四相机会话里只载入 0/1）
        available = [c for c in cams if isinstance(cameras.get(str(c)), dict)]
        if len(available) < 2:
            problems.append("文件里有效的相机不足 2 台")
        for cam in cams:
            entry = cameras.get(str(cam))
            if not isinstance(entry, dict):
                continue
            for key in ("R", "t", "camera_centre_world",
                        "height_above_floor_m", "reprojection",
                        "optical_axis_world", "distance_to_pattern_centre_m",
                        "correspondence", "rotation", "points_in_front",
                        "cam_to_world"):
                if key not in entry:
                    problems.append("相机 %d 外参缺少 %s" % (cam, key))
            try:
                R = np.asarray(entry.get("R"), np.float64)
                t = np.asarray(entry.get("t"), np.float64).reshape(-1)
                if R.shape != (3, 3) or t.size != 3:
                    problems.append("相机 %d 的 R/t 形状不合法" % cam)
                if np.asarray(entry.get("optical_axis_world"),
                              np.float64).reshape(-1).size != 3:
                    problems.append("相机 %d 的光轴不是三维向量" % cam)
                cw = entry.get("cam_to_world") or {}
                if (np.asarray(cw.get("R_wc")).shape != (3, 3)
                        or np.asarray(cw.get("t_wc")).reshape(-1).size != 3):
                    problems.append("相机 %d 缺少有效的 cam_to_world" % cam)
                if not isinstance(entry.get("reprojection"), dict):
                    problems.append("相机 %d 缺少 reprojection" % cam)
            except (TypeError, ValueError):
                problems.append("相机 %d 的 R/t 不是数值矩阵" % cam)
        rel_pose = data.get("relative") or {}
        try:
            if (np.asarray(rel_pose.get("R_10")).shape != (3, 3)
                    or np.asarray(rel_pose.get("T_10")).reshape(-1).size != 3):
                problems.append("相对位姿 R_10/T_10 形状不合法")
        except (TypeError, ValueError):
            problems.append("相对位姿 R_10/T_10 不是数值矩阵")
        for key in ("baseline_m", "baseline_vector_c0_to_c1_m",
                    "rotation_angle_deg", "E", "rotation"):
            if key not in rel_pose:
                problems.append("相对位姿缺少 %s" % key)
        for key in ("method", "stability", "corner_correspondence",
                    "consistency", "board", "world_frame"):
            if key not in data:
                problems.append("外参文件缺少 %s" % key)
        if not isinstance(data.get("consistency"), dict):
            problems.append("缺少三角化自洽 consistency")
        # 只校验文件里确实包含的相机：四相机会话可以只载入旧的双相机外参
        problems += _intrinsics_mismatch(data.get("intrinsics") or {},
                                         self._intrinsics, available)
        if problems:
            raise ValueError("世界系外参文件不兼容，未载入：" + "；".join(problems))

        keys = ("method", "board", "world_frame", "flip180", "flip_cam",
                "orientation_confirmed", "orientation_ok", "cameras", "relative",
                "convention", "T_unit", "baseline_m", "consistency", "stability",
                "corner_correspondence", "warnings", "caveat", "created",
                "computed_at", "source_session", "frames", "camera_pair",
                "intrinsics")
        rig = {k: data[k] for k in keys if k in data}
        rig["camera_pair"] = [int(c) for c in (rig.get("camera_pair") or cams)]
        rig["frames"] = rig.get("frames") or {}
        rig["intrinsic_rms_px"] = {
            str(c): self._intrinsics[str(c)].get("rms_px")
            for c in available if str(c) in self._intrinsics}
        rig["orientation_confirmed"] = bool(rig.get("orientation_confirmed"))
        rig["orientation_ok"] = bool(rig.get("orientation_ok",
                                             rig["orientation_confirmed"]))
        rig["source"] = "loaded"
        rig["loaded_from"] = rel
        rig["loaded_at"] = _now_iso()

        with self._lock:
            self._extrinsic = rig
            self._validation = None       # 旧验证结果不适用于新载入的外参

        save_error = None
        try:
            sess.save_result("result_extrinsic.json", rig)
            saved_to = project_relative(os.path.join(sess.root,
                                                     "result_extrinsic.json"))
        except Exception as exc:
            saved_to = None
            save_error = str(exc).strip().splitlines()[-1]

        out = dict(rig)
        out.update({"path": rel, "saved_to": saved_to,
                    "save_error": save_error})
        return out

    def _load_led_extrinsics(self, sess: Session, data: dict, rel: str) -> dict:
        """载入 LED 三点板外参；与棋盘格文件分开校验。"""
        cams = [int(c) for c in sess.cameras]
        available = [c for c in cams
                     if isinstance((data.get("cameras") or {}).get(str(c)), dict)]
        problems = []
        if len(available) < 2:
            problems.append("文件里有效的相机不足 2 台")
        for cam in available:
            entry = data["cameras"][str(cam)]
            for key in ("R", "t", "camera_centre_world", "cam_to_world",
                        "optical_axis_world", "reprojection"):
                if key not in entry:
                    problems.append("相机 %d 外参缺少 %s" % (cam, key))
            try:
                R = np.asarray(entry.get("R"), np.float64)
                t = np.asarray(entry.get("t"), np.float64).reshape(-1)
                if R.shape != (3, 3) or t.size != 3:
                    problems.append("相机 %d 的 R/t 形状不合法" % cam)
                cw = entry.get("cam_to_world") or {}
                if (np.asarray(cw.get("R_wc")).shape != (3, 3)
                        or np.asarray(cw.get("t_wc")).reshape(-1).size != 3):
                    problems.append("相机 %d 缺少有效的 cam_to_world" % cam)
            except (TypeError, ValueError):
                problems.append("相机 %d 的 R/t 不是数值矩阵" % cam)
        wf = data.get("world_frame") or {}
        if not isinstance(wf, dict) or wf.get("origin") is None:
            problems.append("缺少 LED 世界系定义")
        if data.get("base_placement") is None:
            problems.append("缺少地面基准摆位")
        problems += _intrinsics_mismatch(data.get("intrinsics") or {},
                                         self._intrinsics, available)
        if problems:
            raise ValueError("LED 世界系外参文件不兼容，未载入："
                             + "；".join(problems))
        keys = ("method", "target_type", "schema_target", "triangle_mm",
                "board", "world_frame", "flip180", "base_placement",
                "orientation_confirmed", "orientation_ok", "cameras",
                "cameras_used", "reprojection_rms_px", "relative_edges",
                "edge_scales", "placements",
                "convention", "quality", "warnings", "caveat", "created",
                "computed_at", "source_session", "single_placements_used",
                "board_placements_used", "intrinsics")
        rig = {k: data[k] for k in keys if k in data}
        rig["camera_pair"] = [int(c) for c in
                              (data.get("camera_pair") or available)]
        rig["frames"] = data.get("frames") or {}
        rig["source"] = "loaded"
        rig["loaded_from"] = rel
        rig["loaded_at"] = _now_iso()
        rig["orientation_confirmed"] = bool(rig.get("orientation_confirmed"))
        rig["orientation_ok"] = bool(rig.get("orientation_ok",
                                             rig["orientation_confirmed"]))
        with self._lock:
            self._extrinsic = rig
            self._validation = None
        save_error = None
        try:
            sess.save_result("result_extrinsic.json", rig)
            saved_to = project_relative(os.path.join(sess.root,
                                                     "result_extrinsic.json"))
        except Exception as exc:
            saved_to = None
            save_error = str(exc).strip().splitlines()[-1]
        out = dict(rig)
        out.update({"path": rel, "saved_to": saved_to,
                    "save_error": save_error})
        return out

    def invalidate_extrinsic(self, reason: str = "180° 方向设置已修改") -> dict:
        """修改 180° 后，旧外参和方向确认都不再可信，必须重新 solvePnP。"""
        with self._lock:
            had = self._extrinsic is not None
            self._extrinsic = None
            self._validation = None
        return {"invalidated": had, "reason": reason,
                "message": ("旧外参与方向确认已失效，请重新解外参"
                            if had else "当前没有可失效的外参")}

    def _led_world_overlay(self, camera: int, *, scale: float = 0.6,
                           quality: int = 72) -> tuple[bytes, dict]:
        """把 LED 世界系原点/XYZ 轴投影到当前画面，供人工确认方向。"""
        rig = self._extrinsic
        if not rig or rig.get("target_type") != "led_triangle":
            raise RuntimeError("还没有 LED 世界系外参")
        entry = (rig.get("cameras") or {}).get(str(int(camera)))
        if not entry:
            raise RuntimeError("LED 外参缺少相机 %d" % int(camera))
        K = intr_mod.K_from(self._intrinsics[str(int(camera))])
        D = intr_mod.D_from(self._intrinsics[str(int(camera))])
        R = np.asarray(entry["R"], np.float64)
        t = np.asarray(entry["t"], np.float64).reshape(3)
        frame, age = self._fresh_frame(int(camera))
        img = cv2.cvtColor(np.ascontiguousarray(frame.gray), cv2.COLOR_GRAY2BGR)
        axes = [
            (np.array([0.0, 0, 0]), np.array([0.20, 0, 0]), (0, 0, 255), "X"),
            (np.array([0.0, 0, 0]), np.array([0, 0.20, 0]), (0, 255, 0), "Y"),
            (np.array([0.0, 0, 0]), np.array([0, 0, 0.12]), (255, 0, 0), "Z"),
        ]
        drawn = 0
        for p0, p1, color, label in axes:
            q, _ = cv2.projectPoints(np.vstack([p0, p1]).reshape(-1, 1, 3),
                                     cv2.Rodrigues(R)[0], t.reshape(3, 1),
                                     K, D)
            q = q.reshape(-1, 2)
            a = (int(round(q[0][0])), int(round(q[0][1])))
            b = (int(round(q[1][0])), int(round(q[1][1])))
            cv2.line(img, a, b, color, 2, cv2.LINE_AA)
            cv2.putText(img, label, (b[0] + 4, b[1] - 3),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1, cv2.LINE_AA)
            drawn += 1
        # 基准板三角形（世界 z=0）
        tri = led_ext_mod.BOARD_POINTS
        q, _ = cv2.projectPoints(tri.reshape(-1, 1, 3),
                                 cv2.Rodrigues(R)[0], t.reshape(3, 1), K, D)
        poly = np.round(q.reshape(-1, 2)).astype(np.int32)
        cv2.polylines(img, [poly], True, (0, 220, 220), 1, cv2.LINE_AA)
        if scale != 1.0:
            img = cv2.resize(img, None, fx=float(scale), fy=float(scale),
                             interpolation=cv2.INTER_AREA)
        ok, buf = cv2.imencode(".jpg", img,
                               [int(cv2.IMWRITE_JPEG_QUALITY), int(quality)])
        if not ok:
            raise RuntimeError("JPEG 编码失败")
        return buf.tobytes(), {
            "camera": int(camera), "ok": True, "method": "led_triangle",
            "axes": drawn, "frame_age_ms": round(age * 1000.0, 1),
            "base_placement": rig.get("base_placement"),
            "orientation_confirmed": bool(rig.get("orientation_confirmed")),
        }

    def extrinsic_overlay(self, camera: int, *, scale: float = 0.6,
                          quality: int = 72) -> tuple[bytes, dict]:
        """把 LED 世界系原点与 X/Y/Z 轴投影到当前画面，供人工确认方向。"""
        return self._led_world_overlay(int(camera), scale=scale,
                                       quality=quality)

    def validate_rig(self, *, holdout: bool = False, expected_centres=None) -> dict:
        """独立验证：用 validation 阶段的同步帧组（板挪到多个位置/高度）。"""
        sess = self._require_session()
        rig = self._extrinsic
        if not rig:
            raise ValueError("还没有外参结果，请先执行 solvePnP 外参标定")
        cams = [int(c) for c in sess.cameras]
        pairs = sess.stereo_samples(phase="validation")
        if not pairs:
            raise ValueError("没有验证帧组：请把板挪到其它位置/高度，用"
                             "「采集并验证三维精度」逐点采集，且不要把验证用的图混进外参标定")

        if holdout and len(pairs) >= 6:
            pairs_sorted = sorted(pairs, key=lambda s: s.id)
            val = [s for i, s in enumerate(pairs_sorted) if i % 3 == 2]
            pairs = val or pairs_sorted

        placements = [{"id": s.id,
                       "corners": {c: s.corners(c) for c in cams},
                       "dt_ms": s.dt_ms} for s in pairs]
        out = ext_mod.validate_rig_multi(
            placements, sess.spec, rig,
            {c: (intr_mod.K_from(self._intrinsics[str(c)]),
                 intr_mod.D_from(self._intrinsics[str(c)]))
             for c in cams if str(c) in self._intrinsics},
            expected_centres=expected_centres)
        out["created"] = _now_iso()
        out["sample_ids"] = [p["id"] for p in placements]
        low_cov = [s.id for s in pairs if s.note]
        if low_cov:
            out.setdefault("notes", []).append(
                "验证帧对覆盖率偏低：%s；间距/平面度指标可能被噪声放大"
                % "、".join(sorted(set(low_cov))))
        with self._lock:
            self._validation = out
        sess.save_result("result_validation.json", out)
        return out

    def capture_and_validate(self, *, force: bool = False) -> dict:
        """「采集并验证三维精度」：取一对同步帧 → 入库 → 立刻用已有内外参验证。

        只有内外参都已求解、且本次采集通过质检时才自动验证。失败样本以
        ``status=invalid`` 落盘（原图保留供离线检查），不会计入有效结果。
        """
        sess = self._require_session()
        cams = sess.cameras
        if len(cams) < 2:
            raise ValueError("会话只登记了 %d 台相机，无法采集同步帧组" % len(cams))
        missing = [str(c) for c in cams if str(int(c)) not in self._intrinsics]
        if missing:
            raise ValueError("相机 %s 还没有内参结果，请先完成内参标定"
                             % ", ".join(missing))
        if not self._extrinsic:
            raise ValueError("还没有外参结果，请先采集多相机图片并执行 solvePnP 外参标定")

        capture = self.capture_group(force=force, phase="validation")
        out = {"ok": bool(capture.get("ok")), "capture": capture,
               "validation": None, "validation_error": None}
        if not capture.get("ok"):
            out["validation_error"] = ("本次采集未通过质检，未计入有效验证样本：%s"
                                       % (capture.get("reason") or "未知原因"))
            return out
        try:
            out["validation"] = self.validate_rig()
        except Exception as exc:
            out["ok"] = False
            out["validation_error"] = str(exc).strip().splitlines()[-1]
        return out

    def _side_meta(self, frame, camera: int) -> dict:
        w = manager().worker(camera)
        return {
            "seq": int(frame.seq),
            "mf_ts": int(frame.mf_ts),
            "host_ts": float(frame.host_ts),
            "mono_ts": float(frame.mono_ts),
            "device": w.device_name if w else None,
            "format": w.format_info if w else None,
        }

    # ------------------------------------------------------------------
    # 实况检测（只画图，不入库）
    # ------------------------------------------------------------------
    PREVIEW_MAX_W = 640          # 预览检测的降采样宽度（不影响入库采集）
    def _preview_detect(self, camera: int, frame, spec: BoardSpec, *,
                        fast: bool):
        """按“相机身份 + 流会话 + 帧序号 + 板规格 + 检测精度”复用预览检测。

        这里的结果只用于实时叠加，正式采集仍然走 ``board_mod.detect()`` 的
        EXHAUSTIVE|ACCURACY，不会被预览缓存污染。
        """
        worker = manager().worker(int(camera))
        ident = (getattr(worker, "device_key", None),
                 getattr(worker, "_opened_at", None),
                 getattr(worker, "format_info", None))
        key = (int(camera), ident, int(frame.seq),
               int(spec.cols), int(spec.rows), float(spec.square_mm),
               float(spec.surface_height_m), bool(fast))

        # 同一帧的并发请求（例如 /live 与 /live/info）只让一个线程真正检测，
        # 其余线程等待结果后命中缓存；不同相机/帧/精度互不阻塞。
        while True:
            with self._live_lock:
                hit = self._live_cache.get(key)
                if hit is not None:
                    self._live_cache.move_to_end(key)
                    self._live_hits += 1
                    return hit
                pending = self._live_pending.get(key)
                if pending is None:
                    pending = threading.Event()
                    self._live_pending[key] = pending
                    owner = True
                    break
            pending.wait()
            owner = False

        if owner:
            err = None
            try:
                t0 = time.perf_counter()
                # 预览检测在 ≤PREVIEW_MAX_W 宽的小图上做（手机端 10 Hz 轮询的
                # 性能优化，来自 mobile_preview 分支），角点再按比例映射回原图；
                # 只用于实时叠加，正式采集仍走原始分辨率的 EXHAUSTIVE|ACCURACY。
                gray = frame.gray
                h, w = gray.shape[:2]
                factor = 1.0
                if w > self.PREVIEW_MAX_W:
                    factor = self.PREVIEW_MAX_W / float(w)
                    small = cv2.resize(
                        gray, (self.PREVIEW_MAX_W, max(1, int(round(h * factor)))),
                        interpolation=cv2.INTER_AREA)
                else:
                    small = gray
                det = board_mod.detect(small, spec, fast=fast, preview=True)
                if factor != 1.0 and det.ok and det.corners is not None:
                    det.corners = (det.corners.reshape(-1, 2) / factor).reshape(
                        -1, 1, 2).astype(np.float32)
                dt_ms = (time.perf_counter() - t0) * 1000.0
            except Exception as exc:      # 唤醒等待者，让其中一个重试
                err = exc
            if err is None:
                with self._live_lock:
                    self._live_cache[key] = (det, dt_ms)
                    self._live_cache.move_to_end(key)
                    while len(self._live_cache) > self._live_cache_size:
                        self._live_cache.popitem(last=False)
                    self._live_misses += 1
            with self._live_lock:
                self._live_pending.pop(key, None)
            pending.set()
            if err is not None:
                raise err
            return det, dt_ms
        # 等到的结果已经写入缓存，下一轮循环读取
        return self._preview_detect(camera, frame, spec, fast=fast)

    def preview_cache_stats(self) -> dict:
        with self._live_lock:
            return {
                "cache_size": self._live_cache_size,
                "cache_entries": len(self._live_cache),
                "hits": self._live_hits,
                "misses": self._live_misses,
            }

    def detect_live(self, camera: int, *, scale: float = 0.6,
                    quality: int = 70, render: bool = True) -> tuple[bytes, dict]:
        frame, age = self._fresh_frame(camera)
        sess = self._session
        spec = sess.spec if sess else BoardSpec()
        # 实时叠加只做显示，用快速检测（SB 默认标志）；真正入库的采集走
        # EXHAUSTIVE|ACCURACY，两者不共用同一个质量等级是有意为之。
        det, dt_ms = self._preview_detect(camera, frame, spec, fast=True)
        info = {
            "ok": det.ok,
            "method": det.method,
            "quality": det.quality,
            "reason": det.reason,
            "detect_ms": round(dt_ms, 1),
            "frame_age_ms": round(age * 1000.0, 1),
            "seq": int(frame.seq),
        }
        if not render:
            return b"", info
        img = board_mod.draw_overlay(frame.gray, det, spec, scale=scale, label_step=3)
        ok, buf = cv2.imencode(".jpg", img, [int(cv2.IMWRITE_JPEG_QUALITY), int(quality)])
        if not ok:
            raise RuntimeError("JPEG 编码失败")
        return buf.tobytes(), info

    # ------------------------------------------------------------------
    # 求解
    # ------------------------------------------------------------------
    def run_intrinsic(self, cameras=None, *, exclude=()) -> dict:
        sess = self._require_session()
        spec = sess.spec
        targets = [int(c) for c in (cameras if isinstance(cameras, (list, tuple)) else
                                    ([cameras] if cameras is not None else sess.cameras))]

        results, errors = {}, {}
        for cam in targets:
            size = sess.image_size_for(cam)
            samples = sess.single_samples(cam, exclude=exclude, phase="intrinsic")
            try:
                res = intr_mod.calibrate(samples, spec, size, camera=cam)
                res["camera"] = cam
                res["created"] = _now_iso()
                res["device_key"] = _device_key(cam)
                # 区域覆盖率：复用 board.coverage_map 的 6×6 网格统计，只统计
                # 本相机 phase="intrinsic" 的有效样本（samples 已按该阶段筛选）。
                cov = board_mod.coverage_map(_detections_for(samples, cam), size, spec)
                res["coverage"] = {k: cov[k] for k in
                                   ("cells", "covered_ratio", "corner_hits", "suggestion")}
                results[str(cam)] = res
            except (ValueError, cv2.error) as exc:
                errors[str(cam)] = str(exc).strip().splitlines()[-1]

        if not results:
            raise ValueError("内参标定失败：" + "；".join(
                "%s: %s" % (k, v) for k, v in errors.items()))

        # 标记来源，和“载入历史内参”区分开
        for key, res in results.items():
            res["source"] = "computed"
            res["source_session"] = project_relative(sess.root)
        with self._lock:
            self._intrinsics.update(results)

        save_errors = []
        saved_to = None
        try:
            saved_to = sess.save_result(
                "result_intrinsic.json",
                {"intrinsics": self._intrinsics, "errors": errors,
                 "created": _now_iso()})
            saved_to = project_relative(saved_to)
        except Exception as exc:            # 计算成功不能因落盘失败而丢掉结果
            save_errors.append("会话内参结果保存失败：%s"
                               % str(exc).strip().splitlines()[-1])

        latest_saved, latest_error = False, None
        try:
            self._save_latest_intrinsics(results)
            latest_saved = True
        except Exception as exc:
            latest_error = str(exc).strip().splitlines()[-1]
            save_errors.append("最新内参文件保存失败：%s" % latest_error)

        extrinsic_invalidated = self._invalidate_extrinsic_if_intrinsics_changed()
        return {"intrinsics": results, "errors": errors,
                "saved_to": saved_to,
                "latest_path": project_relative(DEFAULT_INTRINSICS_PATH),
                "latest_saved": latest_saved, "latest_error": latest_error,
                "save_errors": save_errors,
                "extrinsic_invalidated": extrinsic_invalidated}

    def run_stereo(self, *, exclude=(), auto_flip: bool = True,
                   flip_b: bool | None = None) -> dict:
        sess = self._require_session()
        cams = sess.cameras
        if len(cams) < 2:
            raise ValueError("会话只登记了 %d 台相机" % len(cams))
        ca, cb = str(int(cams[0])), str(int(cams[1]))
        missing = [c for c in (ca, cb) if c not in self._intrinsics]
        if missing:
            raise ValueError("相机 %s 还没有内参结果，请先执行内参标定"
                             % ", ".join(missing))
        size_a = sess.image_size_for(int(cams[0]))
        size_b = sess.image_size_for(int(cams[1]))
        if size_a != size_b:
            raise ValueError(
                "离线双目标定交叉校验要求两台相机分辨率相同（当前 %s vs %s）；"
                "多相机外参请用 solvePnP 路线" % (size_a, size_b))

        samples = sess.stereo_samples(exclude=exclude)
        res = stereo_mod.calibrate(
            samples, sess.spec, size_a,
            self._intrinsics[ca], self._intrinsics[cb],
            auto_flip=auto_flip, flip_b=flip_b)
        res["created"] = _now_iso()
        res["camera_pair"] = [int(cams[0]), int(cams[1])]
        res["intrinsic_source"] = {"camera_0": self._intrinsics[ca].get("rms_px"),
                                   "camera_1": self._intrinsics[cb].get("rms_px")}

        with self._lock:
            self._stereo = res
        sess.save_result("result_stereo.json", res)
        return res

    def localization_snapshot(self) -> dict:
        """给 LED 定位用的只读标定快照（深拷贝，避免外部修改运行状态）。"""
        with self._lock:
            intr = copy.deepcopy(self._intrinsics)
            rig = copy.deepcopy(self._extrinsic)
            cams = [int(c) for c in (self._session.cameras
                                     if self._session else [0, 1])]
            board = self._session.spec.to_dict() if self._session else None
            image_sizes = ({str(c): list(v) for c, v in
                            self._session.image_sizes.items()}
                           if self._session else None)
            image_size = list(self._session.image_size) if self._session else None
        return {"intrinsics": intr, "extrinsic": rig, "cameras": cams,
                "board": board, "image_size": image_size,
                "image_sizes": image_sizes,
                "device_keys": {str(c): _device_key(c) for c in cams}}

    # ------------------------------------------------------------------
    # 结果保存 / 加载
    # ------------------------------------------------------------------
    def build_result(self) -> dict:
        sess = self._require_session()
        cams = [int(c) for c in sess.cameras]
        missing = [str(c) for c in cams if str(c) not in self._intrinsics]
        if missing:
            raise ValueError("内参不完整：缺少相机 %s 的结果" % ", ".join(missing))
        if not self._extrinsic and not self._stereo:
            raise ValueError("还没有外参结果，请先执行「解外参（solvePnP）」")

        workers = {c: manager().worker(c) for c in cams}
        spec = sess.spec
        ext = None
        if self._extrinsic:
            rig = self._extrinsic
            cams_out = {}
            for key in sorted(rig["cameras"], key=int):
                p = rig["cameras"][key]
                cw = p["cam_to_world"]
                cams_out[key] = {
                    "index": int(key),
                    # 世界 → 相机：X_cam = R @ X_world + t
                    "R_world_to_cam": p["R"],
                    "t_world_to_cam_m": p["t"],
                    # 相机 → 世界：X_world = R_wc @ X_cam + t_wc
                    "R_cam_to_world": cw["R_wc"],
                    "t_cam_to_world_m": cw["t_wc"],
                    "camera_centre_world_m": p["camera_centre_world"],
                    "height_above_pattern_m": p["height_above_pattern_m"],
                    "height_above_floor_m": p["height_above_floor_m"],
                    "distance_to_pattern_centre_m": p["distance_to_pattern_centre_m"],
                    "optical_axis_world": p["optical_axis_world"],
                    "reprojection_rms_px": p["reprojection"]["rms_px"],
                    "reprojection_max_px": p["reprojection"]["max_px"],
                    "points_in_front": p["points_in_front"],
                    "correspondence": p["correspondence"],
                    "rotation": p["rotation"],
                    "frames": rig.get("frames", {}).get(key),
                }
            rel = rig["relative"]
            ext = {
                "method": rig["method"],
                "camera_pair": rig.get("camera_pair", [int(c) for c in cams]),
                "world_frame": spec.world_frame(),
                "flip_cam": rig.get("flip_cam"),
                "orientation_confirmed": bool(rig.get("orientation_confirmed")),
                "orientation_ok": bool(rig.get("orientation_ok")),
                "cameras": cams_out,
                # 相对位姿：X_cam1 = R_10 @ X_cam0 + T_10
                "convention": "X_cam1 = R_10 @ X_cam0 + T_10",
                "R_10": rel["R_10"],
                "T_10": rel["T_10"],
                "T_unit": "m",
                "baseline_m": rel["baseline_m"],
                "baseline_vector_c0_to_c1_m": rel["baseline_vector_c0_to_c1_m"],
                "rotation_angle_deg": rel["rotation_angle_deg"],
                "E": rel["E"],
                "F": rel.get("F"),
                "relative_check": rel["rotation"],
                "consistency": rig["consistency"],
                "stability": rig["stability"],
                "corner_correspondence": rig["corner_correspondence"],
                "warnings": rig.get("warnings", []),
                "caveat": rig.get("caveat"),
            }

        result = {
            "schema": "lowcost-mocap/calibration",
            "version": 2,
            "created": _now_iso(),
            "generated_by": "computer_code/api/calibration",
            "session": {
                # 项目内相对路径（可迁移）；读回时 service 会按 computer_code 解析
                "root": project_relative(sess.root),
                "session_id": sess.meta.get("session_id"),
                "created": sess.meta.get("created"),
            },
            "cameras": {
                str(c): {
                    "index": int(c),
                    "device": workers[c].device_name if workers[c] else None,
                    "device_key": _device_key(c),
                    "format": workers[c].format_info if workers[c] else None,
                    "width": int(sess.image_size_for(c)[0]),
                    "height": int(sess.image_size_for(c)[1]),
                } for c in cams},
            "board": spec.to_dict(),
            "world_frame": spec.world_frame(),
            "image_convention": sess.meta.get("image_convention"),
            "image_sizes": {str(c): list(sess.image_size_for(c)) for c in cams},
            "intrinsics": {
                str(c): _slim_intrinsic(self._intrinsics[str(c)]) for c in cams},
            "extrinsics": ext,
            "validation": self._validation,
            "data": sess.stats(),
            "caveats": [
                "帧同步为软件级（主机单调时间戳最近邻配对），非硬件曝光同步",
                "标定精度只在标定距离段、静止目标条件下成立，不能外推为动捕整体精度",
                "图像坐标基于未旋转未缩放的原始灰度图；若后续改变分辨率/裁剪，"
                "K 必须按比例换算",
                "已去畸变的点不得再次去畸变（例如同时用了 cv2.undistort 和 "
                "undistortPoints）",
            ],
        }
        return result

    def save_result(self, path: str | None = None) -> dict:
        """保存标定结果。

        不传 ``path`` 时只写当前会话目录的 ``calibration.json``；传 ``path``
        时才额外导出一份。旧的全局兼容文件已废弃，不会自动生成。
        """
        result = self.build_result()
        sess = self._require_session()
        session_path = sess.save_result("calibration.json", result)

        if path:
            path = resolve_path(path)
            os.makedirs(os.path.dirname(path), exist_ok=True)
            tmp = path + ".tmp"
            with open(tmp, "w", encoding="utf-8") as fh:
                json.dump(to_jsonable(result), fh, ensure_ascii=False, indent=2)
            os.replace(tmp, path)
            saved_path = path
        else:
            saved_path = session_path

        self._result_path = saved_path
        ext = result["extrinsics"] or {}
        # 两台相机**各自**的重投影 RMS 取大者；与"三角化自洽残差（毫米）"不是一回事
        rms = None
        if ext.get("cameras"):
            vals = [c.get("reprojection_rms_px") for c in ext["cameras"].values()]
            vals = [v for v in vals if v is not None]
            rms = round(max(vals), 4) if vals else None
        return {"path": project_relative(saved_path),
                "baseline_m": ext.get("baseline_m"),
                "max_reprojection_rms_px": rms,
                "consistency_max_mm": (round(ext.get("consistency", {})
                                             .get("max_m", 0.0) * 1000, 4)
                                       if ext.get("consistency") else None),
                "orientation_confirmed": ext.get("orientation_confirmed"),
                "method": ext.get("method"),
                "session_copy": project_relative(
                    os.path.join(sess.root, "calibration.json"))}

    # ------------------------------------------------------------------
    # 状态
    # ------------------------------------------------------------------
    @staticmethod
    def _camera_config_status() -> dict | None:
        try:
            import camera_config
            cfg = camera_config.load(create=False)
            return {"path": cfg.get("path"),
                    "cameras": camera_config.resolve(cfg)}
        except Exception as exc:
            return {"error": str(exc).strip().splitlines()[-1]}

    def status(self) -> dict:
        sess = self._session
        sync_st = None
        try:
            sync_st = sync_service().status()
        except Exception:
            pass

        sess_summary = sess.summary() if sess else None
        if sess_summary:
            sess_summary["root"] = project_relative(sess_summary["root"])
        result_path_abs = self.result_path_abs
        out = {
            "session": sess_summary,
            "intrinsics": {
                k: {"K": v.get("K"), "D": v.get("D"),
                    "rms_px": v.get("rms_px"), "num_views": v.get("num_views"),
                    "image_size": v.get("image_size"),
                    "focal_px": v.get("focal_px"),
                    "principal_point_px": v.get("principal_point_px"),
                    "coverage": v.get("coverage"),
                    "coverage_ratio": (v.get("coverage") or {}).get("covered_ratio"),
                    "source": v.get("source"),
                    "source_session": v.get("source_session"),
                    "loaded_from": v.get("loaded_from"),
                    "loaded_at": v.get("loaded_at"),
                    "created": v.get("created")}
                for k, v in self._intrinsics.items()},
            "latest_intrinsics": {
                "path": project_relative(DEFAULT_INTRINSICS_PATH),
                "exists": os.path.isfile(DEFAULT_INTRINSICS_PATH)},
            "latest_extrinsics": {
                "path": project_relative(DEFAULT_EXTRINSICS_PATH),
                "exists": os.path.isfile(DEFAULT_EXTRINSICS_PATH)},
            "stereo": None,
            "extrinsic": None,
            "validation": None,
            "led_extrinsic": {
                "single": len(sess.group_samples(phase=LED_SINGLE_PHASE))
                if sess else 0,
                "board": len(sess.group_samples(phase=LED_BOARD_PHASE))
                if sess else 0,
                "validation": len(sess.group_samples(
                    phase=LED_VALIDATION_PHASE)) if sess else 0,
                "base_placement": (sess.meta.get("led_base_placement")
                                   if sess else None),
                "pairs": {
                    "single": self._led_pair_counts(LED_SINGLE_PHASE, 1),
                    "board": self._led_pair_counts(LED_BOARD_PHASE, 3),
                },
            },
            "preview_cache": self.preview_cache_stats(),
            "result_path": self.result_path,
            "result_exists": bool(result_path_abs
                                  and os.path.isfile(result_path_abs)),
            "sync": {k: sync_st.get(k) for k in
                     ("groups_total", "group_rate", "max_dt_ms",
                      "last_span_ms", "group_sizes")}
                    if sync_st else None,
            "cameras": [{"index": c.index, "name": c.device_name,
                         "device_key": c.device_key, "state": c.state,
                         "format": c.format_info}
                        for c in (manager().worker(i) for i in (sess.cameras if sess else []))
                        if c is not None],
            "camera_config": self._camera_config_status(),
        }
        if self._extrinsic:
            rig = self._extrinsic
            out["extrinsic"] = {
                "method": rig["method"],
                "flip_cam": rig.get("flip_cam"),
                "orientation_confirmed": bool(rig.get("orientation_confirmed")),
                "orientation_ok": bool(rig.get("orientation_ok")),
                "baseline_m": rig["relative"]["baseline_m"],
                "R_10": rig["relative"].get("R_10"),
                "T_10": rig["relative"].get("T_10"),
                "relative_rotation_deg": rig["relative"]["rotation_angle_deg"],
                "consistency_max_mm": round(rig["consistency"]["max_m"] * 1000, 4),
                "created": rig.get("created"),
                "computed_at": rig.get("computed_at"),
                "source": rig.get("source"),
                "source_session": rig.get("source_session"),
                "loaded_from": rig.get("loaded_from"),
                "loaded_at": rig.get("loaded_at"),
                "cameras": {
                    k: {
                        "centre_m": v["camera_centre_world"],
                        "height_above_floor_m": v["height_above_floor_m"],
                        "distance_to_pattern_m": v["distance_to_pattern_centre_m"],
                        "optical_axis": v["optical_axis_world"],
                        # 相机系 → 世界系的完整旋转，供三维视图画真实视锥体
                        "R_cam_to_world": v["cam_to_world"]["R_wc"],
                        "t_cam_to_world_m": v["cam_to_world"]["t_wc"],
                        "reprojection_rms_px": v["reprojection"]["rms_px"],
                        "reprojection_max_px": v["reprojection"].get("max_px"),
                        "correspondence": v["correspondence"],
                        "frames": len((rig.get("frames", {}).get(k) or [])),
                    } for k, v in rig["cameras"].items()},
                "stability": rig["stability"],
                "warnings": rig.get("warnings", []),
            }
        if self._stereo:
            out["stereo"] = {
                "rms_px": self._stereo["rms_px"],
                "baseline_m": self._stereo["baseline_m"],
                "num_pairs": self._stereo["num_pairs"],
                "flip_b": self._stereo["flip_b"],
                "rotation_angle_deg": self._stereo["checks"]["rotation_angle_deg"],
                "epipolar_median_px": self._stereo["epipolar"]["median_px"],
                "role": "cross-check only (stereoCalibrate)",
            }
        if self._validation:
            val = self._validation or {}
            agg = val.get("aggregate") or {}
            out["validation"] = {
                "placements": agg.get("placements"),
                "spacing_abs_error_mm": agg.get("spacing_abs_error_mm"),
                "reprojection_rms_px": agg.get("reprojection_rms_px"),
                "epipolar_median_px": agg.get("epipolar_median_px"),
                "centre_z_range_m": agg.get("centre_z_range_m"),
                # 供前端显示最新一组 / 历史列表
                "aggregate": agg,
                "per_placement": val.get("per_placement") or [],
                "notes": val.get("notes") or [],
                "created": val.get("created"),
            }
        return out


def _slim_intrinsic(d: dict) -> dict:
    """落盘时保留必要字段，砍掉逐张明细以外的冗余。"""
    keep = ("K", "D", "rms_px", "reprojection", "num_views", "sample_ids",
            "image_size", "focal_px", "principal_point_px", "distortion_model",
            "warnings", "created", "camera", "per_view", "outlier_suggestion",
            "coverage", "coverage_ratio", "source", "source_session",
            "loaded_from", "loaded_at")
    return {k: d[k] for k in keep if k in d}


# ---------------------------------------------------------------------------
# 供后续三维定位用的加载接口（采集模块不需要它）
# ---------------------------------------------------------------------------
def load_calibration(path: str) -> dict:
    """读取并做基本一致性检查。**不修改** calibration.json。

    路径必须显式给出（会话目录下的 ``calibration.json`` 或显式导出的文件）；
    不再回退到已废弃的全局兼容文件。
    """
    if not path:
        raise ValueError("必须提供标定结果文件路径")
    path = resolve_path(path)
    if not os.path.isfile(path):
        raise FileNotFoundError("没有标定结果文件：%s（请先完成标定并保存）" % path)
    with open(path, encoding="utf-8") as fh:
        data = json.load(fh)
    _normalize_validation_units(data.get("validation"))

    problems = []
    if data.get("schema") != "lowcost-mocap/calibration":
        problems.append("schema 不匹配")
    intr = data.get("intrinsics") or {}
    for key in ("0", "1"):
        ok, why = intr_mod.validate_result(intr.get(key, {}))
        if not ok:
            problems.append("相机 %s 内参：%s" % (key, "；".join(why)))
    ext = data.get("extrinsics") or {}
    for key in ("R_10", "T_10", "baseline_m"):
        if key not in ext:
            problems.append("外参缺少 %s" % key)
    if problems:
        raise ValueError("标定文件不合法：\n  - " + "\n  - ".join(problems))
    return data


def stereo_matrices(data: dict, *, scaled_size: tuple[int, int] | None = None):
    """取出 (K0, D0, K1, D1, R, T)，可选按新分辨率缩放 K。

    ``scaled_size`` 用于"标定时 1280x720，运行时改成别的分辨率"的场景：
    按 fx*sx, fy*sy, cx*sx, cy*sy 缩放。畸变系数不变。
    """
    intr = data["intrinsics"]
    K0 = np.asarray(intr["0"]["K"], np.float64)
    D0 = np.asarray(intr["0"]["D"], np.float64).reshape(-1)
    K1 = np.asarray(intr["1"]["K"], np.float64)
    D1 = np.asarray(intr["1"]["D"], np.float64).reshape(-1)

    if scaled_size is not None:
        w0, h0 = intr["0"]["image_size"]
        sx, sy = scaled_size[0] / float(w0), scaled_size[1] / float(h0)
        if abs(sx - 1) > 1e-9 or abs(sy - 1) > 1e-9:
            S = np.array([[sx, 0, 0], [0, sy, 0], [0, 0, 1]], np.float64)
            K0, K1 = S @ K0, S @ K1

    ext = data["extrinsics"]
    R = np.asarray(ext["R_10"], np.float64)
    T = np.asarray(ext["T_10"], np.float64).reshape(3)
    return K0, D0, K1, D1, R, T


_instance: CalibrationService | None = None
_lock = threading.Lock()


def service() -> CalibrationService:
    global _instance
    with _lock:
        if _instance is None:
            _instance = CalibrationService()
        return _instance
