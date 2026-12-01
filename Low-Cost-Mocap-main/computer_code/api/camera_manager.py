"""双 / 多 USB 红外相机并发采集管理器（Windows + Media Foundation）。

设计要点
--------------------------------------------------------------------------
* 复用同目录的 ``ir_camera.py``（设备枚举 + 单相机取帧 + COM/MF 资源管理），
  本模块只负责“多路调度”，不改动单相机 CLI 的行为。
* **逻辑编号**（0..3）是采集、同步、标定、LED、录制共用的身份；每台相机按
  ``camera_config.json`` 里的设备实例 key 打开，不依赖枚举顺序。
* Media Foundation 的采集对象按 COM STA 规则“谁创建谁释放”，所以**每台相机
  一个线程，open() / grab() / close() 全部在该线程内完成**，主线程只读缓存。
* 只保留**最新一帧**（latest-frame cache）：读端永远拿到最新数据，网页卡顿或
  刷新都不会造成延迟累积。
* 另外维护一份**定长历史缓存**（默认 45 帧，约 1.5s@30fps）供帧同步使用；
  两份缓存共享同一份 ndarray，不额外占内存（见 ``_publish``）。
* 一台相机离线时保留逻辑编号并持续重连，其他相机不补位。

帧数据
--------------------------------------------------------------------------
``Frame`` 同时保留：
  gray       np.uint8[H, W]      原始灰度，未做任何拉伸/伪彩色
  seq        递增帧号
  mf_ts      Media Foundation 的流时间戳（100ns 为单位，原始值）
  host_ts    取到该帧时的主机墙钟时间 time.time()
  mono_ts    time.perf_counter()，用于本机单调计时
"""

from __future__ import annotations

import os
import sys
import threading
import time
import traceback
from collections import OrderedDict, deque
from dataclasses import dataclass
from datetime import datetime

import cv2
import numpy as np

import camera_controls
import ir_camera as irc


MF_TICK_SECONDS = 1e-7  # Media Foundation 时间单位是 100ns

# 历史缓存深度：45 帧 ≈ 1.5s@30fps。1280x720 uint8 单帧 0.92MB，
# 四路合计约 166MB；内存紧张可用 MOCAP_SYNC_BUFFER=30 调小。
DEFAULT_HISTORY = int(os.environ.get("MOCAP_SYNC_BUFFER", "45"))


@dataclass
class Frame:
    """一帧红外图 + 元数据。gray 为未处理的原始灰度。"""

    gray: np.ndarray
    seq: int
    mf_ts: int
    host_ts: float
    mono_ts: float

    @property
    def shape(self) -> tuple[int, int]:
        return int(self.gray.shape[1]), int(self.gray.shape[0])

    def meta(self) -> dict:
        return {
            "seq": self.seq,
            "width": int(self.gray.shape[1]),
            "height": int(self.gray.shape[0]),
            "mf_timestamp": int(self.mf_ts),
            "mf_timestamp_seconds": self.mf_ts * MF_TICK_SECONDS,
            "host_timestamp": self.host_ts,
            "monotonic_timestamp": self.mono_ts,
            "dtype": str(self.gray.dtype),
            "mean": float(self.gray.mean()) if self.gray.size else 0.0,
        }


def _resolve_device(device_key: str | None):
    """按设备实例 key 一次性取得 (枚举索引, 名称, symbolic link)。

    每次打开只枚举一次：``ir_camera.list_devices`` 会 MFStartup/MFShutdown，
    在 4 路并发时反复枚举会增加启动抖动。
    """
    if not device_key:
        return None
    try:
        for index, friendly, link in irc.list_devices():
            if camera_controls.device_key(link) == device_key:
                return int(index), friendly, link
    except Exception:
        return None
    return None


def _resolve_mf_index(device_key: str | None) -> int | None:
    resolved = _resolve_device(device_key)
    return resolved[0] if resolved else None


def _error_hint(message: str) -> str:
    """把常见 HRESULT 翻译成可操作提示；日志只打印一次/分钟，提示要够清楚。"""
    if "0xC00D3704" in message:
        return "；设备被其他程序占用或无法启动取流，请关闭其它相机程序/预览实例"
    return ""


class CameraWorker:
    """一台相机的采集线程。start() 之后用 latest()/wait_frame() 读最新帧。"""

    def __init__(self, index: int, width: int = 1280, height: int = 720,
                 fps: float = 30.0, pixel_format: str = "NV12",
                 name: str | None = None, reconnect: bool = True,
                 jpeg_quality: int = 80, history_len: int = DEFAULT_HISTORY,
                 device_key: str | None = None, mf_index: int | None = None):
        self.index = int(index)                     # 逻辑编号
        self.device_key = camera_controls.device_key(device_key) or None
        self.mf_index = mf_index                    # 最近一次解析到的枚举索引
        self.requested = {
            "width": int(width), "height": int(height),
            "fps": float(fps), "pixel_format": pixel_format.upper(),
        }
        self.name_filter = name
        self.reconnect = reconnect
        self.jpeg_quality = int(jpeg_quality)
        # 供帧同步使用；为 0 时不保留历史（省内存）
        self.history_len = max(0, int(history_len))
        self._history: deque[Frame] = deque(maxlen=self.history_len or None) \
            if self.history_len else deque()

        self._cond = threading.Condition()
        self._frame: Frame | None = None
        # JPEG 预览缓存：最近 4 帧（键为 (quality, seq)）。独立编码锁保证
        # 同一帧的并发请求只编码一次，且编码期间不持有采集条件变量锁。
        self._jpeg_cache: OrderedDict[tuple[int, int], bytes] = OrderedDict()
        self._jpeg_cache_size = 4
        self._encode_lock = threading.Lock()
        self._jpeg_encodes = 0
        self._jpeg_cache_hits = 0
        self._jpeg_encode_ms_total = 0.0
        self._seq = 0
        self._thread: threading.Thread | None = None
        self._stop_evt = threading.Event()

        self._fps = 0.0
        self._fps_count = 0
        self._fps_t0 = time.perf_counter()
        self._frames_total = 0
        self._corrupt_frames = 0
        self._last_corrupt_log = 0.0
        self._prev_gray: np.ndarray | None = None
        # 最近一次曝光/增益被修改的时刻（mono）；采集标定样本时必须只接受
        # mono_ts 晚于它的帧，避免把旧曝光的缓存帧当成新设置下的样本。
        self.control_changed_mono = 0.0
        self._last_frame_mono: float | None = None
        self._intervals_ms: deque[float] = deque(maxlen=120)

        # idle / offline / opening / streaming / error / stopped
        self.state = "idle"
        self.error: str | None = None
        self.format_info: str | None = None
        self.device_name: str | None = None
        self.device_link: str | None = None
        self.control_restore: dict | None = None
        self._opened_at: float | None = None
        self._offline_since: float | None = None
        self._last_logged_error: str | None = None
        self._last_logged_at = 0.0
        self._last_autorebind_log = 0.0

    # -- 生命周期 ---------------------------------------------------------
    def start(self) -> "CameraWorker":
        if self._thread and self._thread.is_alive():
            return self
        self._stop_evt.clear()
        self.state = "opening"
        self.error = None
        self._thread = threading.Thread(target=self._run, name="cam-%d" % self.index,
                                        daemon=True)
        self._thread.start()
        return self

    def stop(self, timeout: float = 3.0) -> None:
        self._stop_evt.set()
        with self._cond:
            self._cond.notify_all()
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=timeout)
        self.state = "stopped"
        self._clear_jpeg_cache()

    def _clear_jpeg_cache(self) -> None:
        """相机重开 / 停止 / 格式或身份变化时，旧 JPEG 不能再用。"""
        with self._cond:
            self._jpeg_cache.clear()

    @property
    def alive(self) -> bool:
        return bool(self._thread and self._thread.is_alive())

    @property
    def streaming(self) -> bool:
        return self.state == "streaming"

    # -- 采集线程 ---------------------------------------------------------
    def _run(self) -> None:
        backoff = 0.5
        while not self._stop_evt.is_set():
            cam = None
            try:
                friendly = link = None
                if self.device_key:
                    resolved = _resolve_device(self.device_key)
                    if resolved is None and self.reconnect:
                        # 设备换了 USB 口/枚举 key 变化时，自动接管系统里
                        # 唯一一台未绑定相机；confirmed=false，历史标定不会
                        # 自动套用到新设备上。
                        resolved = self._auto_rebind()
                    if resolved is None:
                        self._mark_offline("设备未连接（按设备实例标识未找到）")
                        if not self.reconnect:
                            break
                        self._sleep_backoff(backoff)
                        backoff = min(backoff * 2, 5.0)
                        continue
                    mf_index, friendly, link = resolved
                else:
                    mf_index = self.mf_index
                if mf_index is None:
                    self._mark_offline("设备未连接（没有枚举索引）")
                    if not self.reconnect:
                        break
                    self._sleep_backoff(backoff)
                    backoff = min(backoff * 2, 5.0)
                    continue
                self.mf_index = mf_index
                # 注意：必须在**本线程**内 open/close，COM STA 要求同线程创建与释放
                cam = irc.IRCamera(index=mf_index, name=self.name_filter,
                                   verbose=False, **{
                                       "width": self.requested["width"],
                                       "height": self.requested["height"],
                                       "fps": self.requested["fps"],
                                       "pixel_format": self.requested["pixel_format"],
                                   })
                cam.open()
                # 新一轮取流可能换了设备/格式/分辨率，seq 也会从头开始；
                # 旧缓存不能与新帧序号混用。
                self._clear_jpeg_cache()
                self.state = "streaming"
                self.error = None
                self._offline_since = None
                self.format_info = cam.info
                # 名称/link 来自打开前的同一次枚举，避免 open 之后再
                # MFStartup/MFShutdown 两次（4 路并发时会造成启动抖动）。
                self.device_name = friendly
                self.device_link = link
                if self.device_key is None:
                    self.device_name = self._device_name(mf_index)
                    self.device_link = self._device_link(mf_index)
                    if self.device_link:
                        self.device_key = camera_controls.device_key(
                            self.device_link)
                self._opened_at = time.time()
                # 按设备实例路径恢复上一次成功设置的曝光/增益；即使 USB
                # 枚举顺序变化，也不会把 cam0 的参数写到 cam1。
                try:
                    import camera_controls as _controls
                    self.control_restore = _controls.restore_controls(
                        self.index, self.device_link)
                except BaseException as exc:
                    self.control_restore = {
                        "ok": False,
                        "error": "%s: %s" % (type(exc).__name__, exc)}
                backoff = 0.5
                self._prev_gray = None

                while not self._stop_evt.is_set():
                    try:
                        gray, mf_ts = cam.grab()
                    except irc.IncompleteFrame:
                        self._note_corrupt("解码失败/截断")
                        continue
                    if gray is None:
                        # 刚开流时可能还没有帧，稍等避免空转
                        time.sleep(0.002)
                        continue
                    # 按用户要求不在预览路径做逐帧完整性检查（降低开销）：
                    # 只把解码层明确报错的帧（IncompleteFrame）丢掉，其余原样发布。
                    self._publish(gray, mf_ts)

            except BaseException as exc:  # 断线 / 格式不支持 / UVC 被占用
                if self._stop_evt.is_set():
                    break
                self.state = "error"
                self.error = "%s: %s" % (type(exc).__name__, exc)
                self.format_info = None
                # 同一个错误最多每分钟打印一次：设备被其它程序占用时，
                # 重连循环会反复“打开成功 → ReadSample 失败”，只在错误
                # 变化时打印仍会每秒刷屏。
                now = time.time()
                if (self.error != self._last_logged_error
                        or now - self._last_logged_at > 60.0):
                    print("[cam %d] 采集异常：%s%s（将自动重连）"
                          % (self.index, self.error,
                             _error_hint(self.error)), file=sys.stderr)
                    self._last_logged_error = self.error
                    self._last_logged_at = now
                    if os.environ.get("MOCAP_DEBUG"):
                        traceback.print_exc()
            finally:
                if cam is not None:
                    try:
                        cam.close()
                    except BaseException:
                        pass

            if self._stop_evt.is_set() or not self.reconnect:
                break
            # 断线重连（拔插 / 被其它程序占用后释放）
            self.state = "reconnecting"
            self._sleep_backoff(backoff)
            backoff = min(backoff * 2, 5.0)

        self.state = "stopped"

    def _mark_offline(self, reason: str) -> None:
        if self.state != "offline":
            print("[cam %d] %s" % (self.index, reason), file=sys.stderr)
        self.state = "offline"
        self.error = reason
        if self._offline_since is None:
            self._offline_since = time.time()

    def _sleep_backoff(self, seconds: float) -> None:
        slept = 0.0
        while slept < seconds and not self._stop_evt.is_set():
            time.sleep(0.1)
            slept += 0.1

    def _device_name(self, mf_index: int) -> str | None:
        try:
            for i, friendly, _link in irc.list_devices():
                if i == mf_index:
                    return friendly
        except BaseException:
            pass
        return None

    def _device_link(self, mf_index: int) -> str | None:
        try:
            for i, _friendly, link in irc.list_devices():
                if i == mf_index:
                    return link
        except BaseException:
            pass
        return None

    @staticmethod
    def _longest_run(mask: np.ndarray) -> int:
        run = best = 0
        for v in mask:
            if v:
                run += 1
                if run > best:
                    best = run
            else:
                run = 0
        return best

    @staticmethod
    def _multi_band(gray: np.ndarray) -> bool:
        """检测“多重横向错位”帧：整行宽强不连续出现 3 次以上。

        长曝光下该 UVC 设备会把一帧拼成多条不同时刻的横带；自然场景里
        整行宽、强对比、且是局部极大的水平边缘很少连续出现 3 条。
        """
        h = int(gray.shape[0])
        if h < 64:
            return False
        a = gray.astype(np.int16)
        g = np.abs(a[1:] - a[:-1]).mean(axis=1)
        med = float(np.median(g))
        strong = g > max(10.0, 6.0 * med)
        count = 0
        for y in range(1, len(g) - 9):
            if strong[y] and g[y] >= g[y - 1] and g[y] >= g[y + 1]:
                count += 1
        return count >= 3

    def _splice_like(self, gray: np.ndarray, prev_rows: np.ndarray) -> bool:
        """识别“非全黑”的拼接/错位。

        两个条件必须同时成立：
        1) 当前帧内部存在**整行宽**的强不连续（拼接边界）；
        2) 该边界附近的行相对上一张有效帧发生明显变化（说明是不同时刻的数据），
           同时画面别处仍有大量未变化行（排除整幅画面换灯/换场景）。
        静止场景里的真实水平边缘：条件 1 成立、条件 2 不成立；
        运动物体：条件 1 不成立；暗场 LED 图：没有整行宽边界。
        """
        h = int(gray.shape[0])
        a = gray.astype(np.int16)
        g = np.abs(a[1:] - a[:-1]).mean(axis=1)
        if g.size < 64:
            return False
        med = float(np.median(g))
        y = int(np.argmax(g))
        if y >= g.size - 8:
            return False
        if g[y] <= max(10.0, 6.0 * med + 2.0):
            return False
        prev = self._prev_gray
        if prev is None or prev.shape != gray.shape:
            return False
        diff_rows = np.abs(a - prev.astype(np.int16)).mean(axis=1)
        high = diff_rows > 10.0
        low = diff_rows < 4.0
        if not high.any() or low.mean() < 0.30:
            return False
        band = high[max(0, y - 3):min(h, y + 4)]
        if band.mean() < 0.6:
            return False
        return self._longest_run(high) >= max(24, h // 10)

    def _complete(self, gray: np.ndarray) -> str | None:
        """检查驱动交付的帧是否完整；返回异常原因，正常返回 None。

        1) 缺失行：上一张有效帧这些行还有内容、这一帧突然整段变全黑；
        2) 拼接/错位：内嵌整行宽不连续 + 边界处相对上一帧有明显变化（见 _splice_like）。
        大面积黑（暗场、只有 LED 亮）本身不是异常，不能据此丢帧。
        """
        h = int(gray.shape[0])
        if h < 32:
            return None
        rows = gray.mean(axis=1)
        black = rows < 0.5
        prev_rows = None
        if self._prev_gray is not None and self._prev_gray.shape == gray.shape:
            prev_rows = self._prev_gray.mean(axis=1)
        if prev_rows is not None and black.any() and not black.all():
            newly_black = black & (prev_rows > 1.0)
            if self._longest_run(newly_black) >= max(24, h // 10):
                return "缺失行/半帧"
        if self._multi_band(gray):
            return "多重横向错位"
        if prev_rows is not None and self._splice_like(gray, prev_rows):
            return "跨帧拼接"
        self._prev_gray = gray       # 只保留最近一张有效帧
        return None

    def _note_corrupt(self, reason: str) -> None:
        self._corrupt_frames += 1
        now = time.time()
        if now - self._last_corrupt_log > 30.0:
            self._last_corrupt_log = now
            print("[cam %d] 丢弃不完整帧（%s），累计 %d 帧"
                  % (self.index, reason, self._corrupt_frames), file=sys.stderr)

    def _auto_rebind(self):
        """绑定的设备 key 找不到时，自动接管系统里唯一一台未绑定相机。

        仅当恰好 1 台未绑定设备时生效；写入 confirmed=false，历史标定不会
        自动套用到新设备上，仍需在网页“相机身份绑定”里人工确认。
        """
        try:
            devs = irc.list_devices()
        except Exception:
            return None
        m = manager()
        with m._lock:
            bound = {w.device_key for i, w in m._workers.items()
                     if i != self.index and w.device_key}
            unbound = []
            for i, friendly, link in devs:
                key = camera_controls.device_key(link)
                if key and key not in bound:
                    unbound.append((int(i), friendly, link, key))
            if len(unbound) != 1:
                now = time.time()
                if unbound and now - self._last_autorebind_log > 30.0:
                    self._last_autorebind_log = now
                    print("[cam %d] 检测到 %d 台未绑定相机，"
                          "请在网页“相机身份绑定”里确认"
                          % (self.index, len(unbound)), file=sys.stderr)
                return None
            i, friendly, link, key = unbound[0]
            self.device_key = key
            self.device_name = friendly
            self.device_link = link
        try:
            import camera_config
            camera_config.update(self.index, {
                "device_key": key, "device_name": friendly, "confirmed": False})
        except Exception as exc:
            print("[cam %d] 自动绑定保存失败：%s" % (self.index, exc),
                  file=sys.stderr)
        print("[cam %d] 自动连接未绑定设备 %s（confirmed=false，历史标定不会自动套用）"
              % (self.index, key[-20:]), file=sys.stderr)
        return i, friendly, link

    def _publish(self, gray: np.ndarray, mf_ts: int) -> None:
        now_wall = time.time()
        now_mono = time.perf_counter()
        with self._cond:
            if self._last_frame_mono is not None:
                dt_ms = (now_mono - self._last_frame_mono) * 1000.0
                if 0.0 < dt_ms < 2000.0:
                    self._intervals_ms.append(dt_ms)
            self._last_frame_mono = now_mono
        # NV12/YUY2 的 Y 平面是跨步视图（[:, ::2]），会连带持有整块 1.38MB 的
        # NV12 buffer。转成连续数组后：缓存 45 帧只占 45*0.92MB，
        # 且 cv2 编码/写盘不用再做隐式转换（对已连续的 MJPG 则是零拷贝）。
        if not gray.flags.c_contiguous:
            gray = np.ascontiguousarray(gray)
        frame = Frame(gray=gray, seq=self._seq + 1, mf_ts=int(mf_ts),
                      host_ts=now_wall, mono_ts=now_mono)
        with self._cond:
            self._seq += 1
            self._frame = frame
            if self.history_len:
                self._history.append(frame)   # 与 latest 共享同一个 ndarray
            self._cond.notify_all()

        self._frames_total += 1
        self._fps_count += 1
        dt = now_mono - self._fps_t0
        if dt >= 0.5:
            self._fps = self._fps_count / dt
            self._fps_count = 0
            self._fps_t0 = now_mono

    # -- 读端 -------------------------------------------------------------
    def latest(self) -> Frame | None:
        with self._cond:
            return self._frame

    def wait_frame(self, after_seq: int = -1, timeout: float = 1.0) -> Frame | None:
        """等一帧比 after_seq 更新的帧；超时返回 None（由调用方决定是否继续）。

        条件变量可能伪唤醒，必须用截止时间循环等待，否则会把伪唤醒当成超时。
        """
        deadline = time.monotonic() + float(timeout)
        with self._cond:
            while True:
                frame = self._frame
                if frame is not None and frame.seq > after_seq:
                    return frame
                remain = deadline - time.monotonic()
                if remain <= 0:
                    return None
                self._cond.wait(remain)
        return frame

    def wait_frame_since(self, after_seq: int = -1, min_mono: float = 0.0,
                         timeout: float = 3.0) -> Frame | None:
        """等一帧 seq>after_seq 且采集时刻 mono_ts>=min_mono 的帧。

        修改曝光/增益后，旧设置的缓存帧可能还在；标定采集必须跳过它们。
        """
        deadline = time.monotonic() + float(timeout)
        with self._cond:
            while True:
                frame = self._frame
                if (frame is not None and frame.seq > after_seq
                        and frame.mono_ts >= min_mono):
                    return frame
                remain = deadline - time.monotonic()
                if remain <= 0:
                    return None
                self._cond.wait(remain)

    def history_after(self, after_seq: int) -> list[Frame]:
        """返回历史缓存中 seq > after_seq 的帧（按时间升序，最老在前）。

        供帧同步配对使用。在锁内复制一份列表，避免调用方遍历时 deque 被
        采集线程改动（deque 迭代期间被修改会抛 RuntimeError）。
        """
        if not self.history_len:
            return []
        with self._cond:
            return [f for f in self._history if f.seq > after_seq]

    @property
    def buffered(self) -> int:
        """当前历史缓存里有多少帧。"""
        with self._cond:
            return len(self._history)

    @property
    def frames_total(self) -> int:
        return self._frames_total

    def jpeg(self, frame: "Frame | None" = None) -> bytes | None:
        """把指定帧（默认最新帧）编码成 JPEG，同一帧只编码一次。

        调用方必须把**用于写响应头/流头的同一帧**传进来：jpeg() 自己再取
        latest() 可能编码到更新的 seq，造成响应体与 X-Frame-Seq 不属于同一帧，
        MJPEG 还会把同一帧重复推送。

        最近 4 帧的有界缓存让多个客户端/快照请求共享结果；同一帧的并发
        请求由 ``_encode_lock`` 串行化，后到的请求命中缓存，不会重复编码。
        编码期间不持有 ``_cond``（采集线程只会在发布帧时短暂持有它）。
        """
        if frame is None:
            frame = self.latest()
        if frame is None:
            return None
        key = (int(self.jpeg_quality), int(frame.seq))
        with self._cond:
            data = self._jpeg_cache.get(key)
            if data is not None:
                self._jpeg_cache.move_to_end(key)
                self._jpeg_cache_hits += 1
                return data

        with self._encode_lock:
            # 双重检查：等待编码锁期间，别的请求可能已经编好同一帧
            with self._cond:
                data = self._jpeg_cache.get(key)
                if data is not None:
                    self._jpeg_cache.move_to_end(key)
                    self._jpeg_cache_hits += 1
                    return data
            t0 = time.perf_counter()
            ok, buf = cv2.imencode(
                ".jpg", frame.gray,
                [int(cv2.IMWRITE_JPEG_QUALITY), self.jpeg_quality])
            encode_ms = (time.perf_counter() - t0) * 1000.0
            if not ok:
                return None
            data = buf.tobytes()
            with self._cond:
                self._jpeg_cache[key] = data
                self._jpeg_cache.move_to_end(key)
                while len(self._jpeg_cache) > self._jpeg_cache_size:
                    self._jpeg_cache.popitem(last=False)
                self._jpeg_encodes += 1
                self._jpeg_encode_ms_total += encode_ms
            return data

    def jpeg_stats(self) -> dict:
        """轻量累计计数，供测试/性能诊断读取（不参与预览 UI）。"""
        with self._cond:
            entries = len(self._jpeg_cache)
            encodes = self._jpeg_encodes
            hits = self._jpeg_cache_hits
            total_ms = self._jpeg_encode_ms_total
        return {
            "cache_size": self._jpeg_cache_size,
            "cache_entries": entries,
            "encodes": encodes,
            "cache_hits": hits,
            "encode_ms_total": round(total_ms, 3),
            "encode_ms_mean": round(total_ms / encodes, 3) if encodes else None,
        }

    def status(self) -> dict:
        frame = self.latest()
        with self._cond:
            intervals = list(self._intervals_ms)
        if intervals:
            arr = np.asarray(intervals, np.float64)
            interval = {
                "mean_ms": round(float(arr.mean()), 2),
                "p95_ms": round(float(np.percentile(arr, 95)), 2),
                "max_ms": round(float(arr.max()), 2),
                "min_ms": round(float(arr.min()), 2),
                "samples": int(arr.size),
                "delivered_fps": round(1000.0 / float(arr.mean()), 2)
                if arr.mean() > 0 else None,
            }
        else:
            interval = None
        return {
            "index": self.index,                 # 逻辑编号
            "logical_index": self.index,
            "mf_index": self.mf_index,
            "device_key": self.device_key,
            "name": self.device_name,
            "device_link": self.device_link,
            "control_restore": self.control_restore,
            "state": self.state,
            "error": self.error,
            "format": self.format_info,
            "requested": dict(self.requested),
            "fps": round(self._fps, 1),
            "frame_interval_ms": interval,
            "frames_total": self._frames_total,
            "corrupt_frames": self._corrupt_frames,
            "buffered": self.buffered,
            "jpeg": self.jpeg_stats(),
            "frame": frame.meta() if frame else None,
            "opened_at": self._opened_at,
        }


class CameraManager:
    """按**逻辑编号**管理多路相机。逻辑编号全局唯一，同一设备不会被打开两次。"""

    def __init__(self, jpeg_quality: int = 80):
        self._lock = threading.RLock()
        self._workers: dict[int, CameraWorker] = {}
        self._jpeg_quality = jpeg_quality
        self._shutdown = threading.Event()

    # -- 启停 -------------------------------------------------------------
    @property
    def stopping(self) -> bool:
        return self._shutdown.is_set()

    def start(self, configs, width=None, height=None, fps=None,
              pixel_format=None, names=None, history_len=None) -> dict:
        """启动相机。

        ``configs`` 可以是 ``[{index, device_key, width, height, fps, format}]``
        （推荐），也可以是旧的整数索引列表（此时用 width/height/fps/format）。
        """
        if configs and isinstance(configs[0], dict):
            entries = []
            for item in configs:
                entries.append({
                    "index": int(item["index"]),
                    "device_key": camera_controls.device_key(
                        item.get("device_key")) or None,
                    "width": int(item.get("width", width or 1280)),
                    "height": int(item.get("height", height or 720)),
                    "fps": float(item.get("fps", fps or 30.0)),
                    "format": str(item.get("format")
                                  or pixel_format or "NV12").upper(),
                })
        else:
            entries = [{"index": int(i), "device_key": None,
                        "width": int(width or 1280),
                        "height": int(height or 720),
                        "fps": float(fps or 30.0),
                        "format": str(pixel_format or "NV12").upper()}
                       for i in configs]
        idxs = [e["index"] for e in entries]
        if len(set(idxs)) != len(idxs):
            raise ValueError("逻辑编号重复：%s" % idxs)
        keys = [e["device_key"] for e in entries if e["device_key"]]
        if len(set(keys)) != len(keys):
            raise ValueError("同一台物理设备不能绑定两个逻辑编号")

        hist = DEFAULT_HISTORY if history_len is None else int(history_len)

        self._shutdown.clear()
        with self._lock:
            running = {i for i, w in self._workers.items() if w.alive}
            dup = running & set(idxs)
            if dup:
                raise ValueError("相机 %s 已在采集中，不能重复打开" % sorted(dup))

            for entry in entries:
                idx = entry["index"]
                old = self._workers.pop(idx, None)
                if old is not None:
                    old.stop()
                worker = CameraWorker(
                    index=idx, width=entry["width"], height=entry["height"],
                    fps=entry["fps"], pixel_format=entry["format"],
                    name=(names or {}).get(str(idx)) or (names or {}).get(idx),
                    jpeg_quality=self._jpeg_quality,
                    history_len=hist, device_key=entry["device_key"],
                )
                self._workers[idx] = worker
                worker.start()
        return self.status()

    def stop(self, indices=None) -> dict:
        with self._lock:
            targets = list(self._workers) if indices is None else [int(i) for i in indices]
            for idx in targets:
                worker = self._workers.pop(idx, None)
                if worker is not None:
                    worker.stop()
        return self.status()

    def stop_all(self) -> None:
        self._shutdown.set()
        self.stop()

    # -- 读取 -------------------------------------------------------------
    def worker(self, index: int) -> CameraWorker | None:
        with self._lock:
            return self._workers.get(int(index))

    def workers(self) -> list[CameraWorker]:
        with self._lock:
            return [self._workers[k] for k in sorted(self._workers)]

    def status(self) -> dict:
        with self._lock:
            workers = [self._workers[k] for k in sorted(self._workers)]
        return {
            "cameras": [w.status() for w in workers],
            "count": len(workers),
            "indices": [w.index for w in workers],
        }

    def devices(self) -> list[dict]:
        """枚举当前系统里的视频采集设备（不打开它们），并标出逻辑绑定。"""
        with self._lock:
            bound = {w.device_key: w.index for w in self._workers.values()
                     if w.device_key}
        out = []
        for i, friendly, link in irc.list_devices():
            key = camera_controls.device_key(link)
            out.append({"mf_index": i, "name": friendly, "symbolic_link": link,
                        "device_key": key, "logical_index": bound.get(key),
                        "in_use": key in bound})
        return out

    # -- 保存原始帧 -------------------------------------------------------
    def save_raw(self, out_dir: str, indices=None) -> list[dict]:
        """把各路最新帧按**原始灰度**存 PNG（不拉伸、不伪彩色），带时间戳元数据。"""
        os.makedirs(out_dir, exist_ok=True)
        with self._lock:
            targets = list(self._workers) if indices is None else [int(i) for i in indices]
        saved = []
        for idx in targets:
            worker = self.worker(idx)
            frame = worker.latest() if worker else None
            if frame is None:
                continue
            stamp = datetime.fromtimestamp(frame.host_ts).strftime("%Y%m%d_%H%M%S_%f")[:-3]
            path = os.path.abspath(os.path.join(out_dir, "ir_cam%d_%s.png" % (idx, stamp)))
            if not cv2.imwrite(path, frame.gray):  # 8bit 灰度，原样写入
                raise OSError("写入失败：%s" % path)
            meta = frame.meta()
            meta.update({"index": idx, "path": path,
                         "host_time_iso": datetime.fromtimestamp(frame.host_ts).isoformat(),
                         "format": worker.format_info, "device": worker.device_name,
                         "device_key": worker.device_key})
            saved.append(meta)
        return saved

    def shutdown(self) -> None:
        self.stop_all()


# 进程级单例：Flask 的多个请求共享同一份采集线程
_instance: CameraManager | None = None
_instance_lock = threading.Lock()


def manager() -> CameraManager:
    global _instance
    with _instance_lock:
        if _instance is None:
            # 带宽/CPU 紧张时可用 MOCAP_JPEG_QUALITY=60 降低单帧体积
            _instance = CameraManager(jpeg_quality=int(os.environ.get("MOCAP_JPEG_QUALITY", "80")))
        return _instance
