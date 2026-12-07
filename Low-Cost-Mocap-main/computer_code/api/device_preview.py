"""未绑定设备的临时实时预览。

“相机身份绑定”需要让用户先看到每台设备实际画面，再手动指定逻辑编号。
已绑定且正在采集的设备直接复用 ``CameraManager`` 的 worker；未绑定设备
由本模块临时打开一路 ``CameraWorker``，只用于识别，不参与同步、标定或录制。

UVC 设备是独占资源，因此这里始终保证同一个 ``device_key`` 只有一路采集：
绑定 worker 存在且存活时优先复用，逻辑相机启动前会先停掉对应的预览 worker。
"""

from __future__ import annotations

import threading
import time

import camera_controls
import ir_camera
from camera_manager import CameraWorker, manager


class DevicePreviewManager:
    def __init__(self) -> None:
        self._lock = threading.RLock()
        self._workers: dict[str, CameraWorker] = {}
        self._retry_at: dict[str, float] = {}
        self._leases: dict[str, int] = {}
        self._release_timers: dict[str, threading.Timer] = {}

    @staticmethod
    def _bound_worker(key: str) -> CameraWorker | None:
        for worker in manager().workers():
            if worker.device_key == key and worker.alive:
                return worker
        return None

    def worker_for(self, device_key: str) -> CameraWorker | None:
        """返回该设备可用的预览 worker；设备不存在时返回 None。"""
        key = camera_controls.device_key(device_key)
        if not key:
            return None

        bound = self._bound_worker(key)
        if bound is not None:
            return bound

        with self._lock:
            worker = self._workers.get(key)
            if worker is not None:
                if worker.alive:
                    return worker
                # 短暂失败不要紧密重试；到期后允许重新打开。
                if time.monotonic() < self._retry_at.get(key, 0.0):
                    return worker
                self._workers.pop(key, None)

            resolved = None
            try:
                for index, friendly, link in ir_camera.list_devices():
                    if camera_controls.device_key(link) == key:
                        resolved = (int(index), friendly, link)
                        break
            except Exception:
                return None
            if resolved is None:
                return None

            index, friendly, link = resolved
            # 预览 worker 不参与逻辑相机控制；负索引配合 device_link 仍可安全
            # 恢复该设备上次保存的曝光/增益，也不会占用 0..3 的逻辑编号。
            preview_index = -1 - (abs(hash(key)) % 1000000)
            worker = CameraWorker(
                index=preview_index, width=1280, height=720, fps=30.0,
                pixel_format="NV12", name=friendly, reconnect=False,
                jpeg_quality=70, history_len=0, device_key=key,
                mf_index=index,
            )
            self._workers[key] = worker
            self._retry_at[key] = time.monotonic() + 5.0
            worker.start()
            return worker

    def acquire(self, device_key: str) -> CameraWorker | None:
        """取得预览 worker 并登记一个客户端租约，供 MJPEG 流使用。"""
        key = camera_controls.device_key(device_key)
        if not key:
            return None
        worker = self.worker_for(key)
        if worker is None:
            return None
        with self._lock:
            self._leases[key] = self._leases.get(key, 0) + 1
            timer = self._release_timers.pop(key, None)
            if timer is not None:
                timer.cancel()
        return worker

    def release(self, device_key: str) -> None:
        key = camera_controls.device_key(device_key)
        if not key:
            return
        with self._lock:
            count = self._leases.get(key, 0)
            if count > 1:
                self._leases[key] = count - 1
                return
            self._leases.pop(key, None)
            old = self._release_timers.pop(key, None)
            if old is not None:
                old.cancel()
            # 给页面刷新/重连留一点宽限，避免马上关闭再打开。
            timer = threading.Timer(10.0, self._stop_if_idle, args=(key,))
            timer.daemon = True
            self._release_timers[key] = timer
            timer.start()

    def _stop_if_idle(self, key: str) -> None:
        with self._lock:
            if self._leases.get(key, 0):
                return
            self._release_timers.pop(key, None)
        # 已绑定设备由逻辑相机负责，不能因为预览断开而停掉。
        if self._bound_worker(key) is None:
            self.stop_for_device(key)

    def stop_for_device(self, device_key: str) -> None:
        key = camera_controls.device_key(device_key)
        if not key:
            return
        with self._lock:
            worker = self._workers.pop(key, None)
            self._retry_at.pop(key, None)
            timer = self._release_timers.pop(key, None)
            if timer is not None:
                timer.cancel()
        if worker is not None:
            worker.stop()

    def stop_all(self) -> None:
        with self._lock:
            workers = list(self._workers.values())
            self._workers.clear()
            self._retry_at.clear()
            self._leases.clear()
            timers = list(self._release_timers.values())
            self._release_timers.clear()
        for timer in timers:
            timer.cancel()
        for worker in workers:
            worker.stop()


_instance: DevicePreviewManager | None = None
_instance_lock = threading.Lock()


def preview_manager() -> DevicePreviewManager:
    global _instance
    with _instance_lock:
        if _instance is None:
            _instance = DevicePreviewManager()
        return _instance


def stop_for_device(device_key: str) -> None:
    preview_manager().stop_for_device(device_key)


def stop_all() -> None:
    preview_manager().stop_all()


__all__ = ["DevicePreviewManager", "preview_manager", "stop_for_device", "stop_all"]
