"""Common non-blocking camera interface for RealSense and Orbbec cameras."""

import gc
import threading
import time

import numpy as np


class CameraAdapter:
    """Capture frames in a worker thread and expose the latest complete sample."""

    startup_attempts = 1
    startup_retry_delay = 0.0

    def __init__(self, name, serial, save_depth):
        self.name = name
        self.serial = serial
        self.save_depth = save_depth
        self.model = ""
        self.width = None
        self.height = None
        self.fps = None
        self._lock = threading.Lock()
        self._ready = threading.Event()
        self._running = False
        self._thread = None
        self._latest_color = None
        self._latest_depth = None
        self._latest_timestamp = None
        self.last_error = None
        self.startup_attempts_used = 0

    def start(self, ready_timeout=5.0, retry_callback=None):
        """Open the camera and wait until a complete sample is available."""
        errors = []
        for attempt in range(1, self.startup_attempts + 1):
            self.startup_attempts_used = attempt
            self._ready.clear()
            self.last_error = None
            with self._lock:
                self._latest_color = None
                self._latest_depth = None
                self._latest_timestamp = None

            try:
                self._open()
                self._running = True
                self._thread = threading.Thread(
                    target=self._capture_loop,
                    name=f"{self.name}_capture",
                    daemon=True,
                )
                self._thread.start()
                if self._ready.wait(ready_timeout):
                    return
                error = self.last_error or "timed out waiting for the first frame"
            except Exception as exc:
                error = str(exc)

            errors.append(error)
            self.stop()
            if attempt < self.startup_attempts:
                if retry_callback is not None:
                    retry_callback(attempt, self.startup_attempts, error)
                # pyorbbecsdk releases its native USB handles when its Python
                # wrappers are destroyed. Force that release before re-enumerating.
                gc.collect()
                time.sleep(self.startup_retry_delay)

        details = "; ".join(
            f"attempt {index}: {error}"
            for index, error in enumerate(errors, start=1)
        )
        raise RuntimeError(f"{self.name}: startup failed ({details})")

    def _capture_loop(self):
        while self._running:
            try:
                color, depth = self._read_frames()
                if color is None or (self.save_depth and depth is None):
                    continue
                with self._lock:
                    self._latest_color = color
                    self._latest_depth = depth
                    self._latest_timestamp = time.time()
                    self.last_error = None
                self._ready.set()
            except Exception as exc:
                self.last_error = str(exc)
                if self._running:
                    time.sleep(0.05)

    def get_latest_frames(self):
        with self._lock:
            if self._latest_color is None:
                return None
            return {
                "color": self._latest_color,
                "depth": self._latest_depth,
                "timestamp": self._latest_timestamp,
            }

    def stop(self):
        self._running = False
        if self._thread is not None:
            self._thread.join(timeout=1.5)
        self._close()
        if self._thread is not None and self._thread.is_alive():
            self._thread.join(timeout=0.5)
        self._thread = None

    def metadata(self):
        return {
            "name": self.name,
            "type": self.camera_type,
            "model": self.model,
            "serial": self.serial,
            "width": self.width,
            "height": self.height,
            "fps": self.fps,
            "color_format": "BGR8",
            "depth_format": "uint16_mm" if self.save_depth else None,
            "depth_aligned_to_color": self.save_depth,
        }

    def _open(self):
        raise NotImplementedError

    def _read_frames(self):
        raise NotImplementedError

    def _close(self):
        raise NotImplementedError


class RealSenseCamera(CameraAdapter):
    camera_type = "realsense"

    def _open(self):
        import pyrealsense2 as rs

        self._rs = rs
        self._pipeline = rs.pipeline()
        config = rs.config()
        config.enable_device(self.serial)
        config.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 30)
        if self.save_depth:
            config.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)

        profile = self._pipeline.start(config)
        device = profile.get_device()
        self.model = device.get_info(rs.camera_info.name)
        self.width, self.height, self.fps = 640, 480, 30
        if self.save_depth:
            self._align = rs.align(rs.stream.color)
            self._depth_scale_mm = device.first_depth_sensor().get_depth_scale() * 1000.0
        else:
            self._align = None

    def _read_frames(self):
        frames = self._pipeline.wait_for_frames(1000)
        if self._align is not None:
            frames = self._align.process(frames)
        color_frame = frames.get_color_frame()
        if not color_frame:
            return None, None
        color = np.asanyarray(color_frame.get_data()).copy()

        depth = None
        if self.save_depth:
            depth_frame = frames.get_depth_frame()
            if not depth_frame:
                return None, None
            raw_depth = np.asanyarray(depth_frame.get_data())
            depth = np.clip(
                np.rint(raw_depth.astype(np.float32) * self._depth_scale_mm),
                0,
                np.iinfo(np.uint16).max,
            ).astype(np.uint16)
        return color, depth

    def _close(self):
        pipeline = getattr(self, "_pipeline", None)
        if pipeline is not None:
            try:
                pipeline.stop()
            except Exception:
                pass
            self._pipeline = None


class OrbbecCamera(CameraAdapter):
    camera_type = "orbbec"
    # Some Orbbec devices leave the USB stream in a stale state after the
    # previous process exits. One start/stop cycle reliably clears that state.
    startup_attempts = 2
    startup_retry_delay = 1.0

    def _open(self):
        import cv2
        from pyorbbecsdk import (
            AlignFilter,
            Config,
            Context,
            OBFormat,
            OBFrameAggregateOutputMode,
            OBSensorType,
            OBStreamType,
            Pipeline,
        )

        self._cv2 = cv2
        self._OBFormat = OBFormat
        self._context = Context()
        device_list = self._context.query_devices()
        device = device_list.get_device_by_serial_number(self.serial)
        info = device.get_device_info()
        self.model = info.get_name()

        self._pipeline = Pipeline(device)
        config = Config()
        color_profiles = self._pipeline.get_stream_profile_list(OBSensorType.COLOR_SENSOR)
        color_profile = color_profiles.get_default_video_stream_profile()
        config.enable_stream(color_profile)
        self.width = color_profile.get_width()
        self.height = color_profile.get_height()
        self.fps = color_profile.get_fps()

        if self.save_depth:
            depth_profile = self._pipeline.get_stream_profile_list(
                OBSensorType.DEPTH_SENSOR
            ).get_default_video_stream_profile()
            config.enable_stream(depth_profile)
            config.set_frame_aggregate_output_mode(
                OBFrameAggregateOutputMode.FULL_FRAME_REQUIRE
            )
            self._align = AlignFilter(align_to_stream=OBStreamType.COLOR_STREAM)
            try:
                self._pipeline.enable_frame_sync()
            except Exception:
                pass
        else:
            self._align = None

        self._pipeline.start(config)

    def _color_to_bgr(self, frame):
        width = frame.get_width()
        height = frame.get_height()
        data = np.frombuffer(frame.get_data(), dtype=np.uint8)
        color_format = frame.get_format()
        ob_format = self._OBFormat

        if color_format == ob_format.BGR:
            return data.reshape(height, width, 3).copy()
        if color_format == ob_format.RGB:
            rgb = data.reshape(height, width, 3)
            return self._cv2.cvtColor(rgb, self._cv2.COLOR_RGB2BGR)
        if color_format == ob_format.YUYV:
            yuyv = data.reshape(height, width, 2)
            return self._cv2.cvtColor(yuyv, self._cv2.COLOR_YUV2BGR_YUY2)
        if color_format == ob_format.UYVY:
            uyvy = data.reshape(height, width, 2)
            return self._cv2.cvtColor(uyvy, self._cv2.COLOR_YUV2BGR_UYVY)
        if color_format == ob_format.MJPG:
            image = self._cv2.imdecode(data, self._cv2.IMREAD_COLOR)
            if image is None:
                raise RuntimeError("failed to decode Orbbec MJPEG color frame")
            return image
        raise RuntimeError(f"unsupported Orbbec color format: {color_format}")

    def _read_frames(self):
        frames = self._pipeline.wait_for_frames(1000)
        if frames is None:
            return None, None
        if self._align is not None:
            frames = self._align.process(frames)
            if frames is None:
                return None, None
        color_frame = frames.get_color_frame()
        if color_frame is None:
            return None, None
        color = self._color_to_bgr(color_frame)

        depth = None
        if self.save_depth:
            depth_frame = frames.get_depth_frame()
            if depth_frame is None:
                return None, None
            raw_depth = np.frombuffer(depth_frame.get_data(), dtype=np.uint16)
            raw_depth = raw_depth.reshape(depth_frame.get_height(), depth_frame.get_width())
            depth = np.clip(
                np.rint(raw_depth.astype(np.float32) * depth_frame.get_depth_scale()),
                0,
                np.iinfo(np.uint16).max,
            ).astype(np.uint16)
        return color, depth

    def _close(self):
        pipeline = getattr(self, "_pipeline", None)
        if pipeline is not None:
            try:
                pipeline.stop()
            except Exception:
                pass
            self._pipeline = None
        self._align = None
        self._context = None


def discover_cameras(camera_type):
    """Return available camera identity dictionaries without opening streams."""
    if camera_type == "realsense":
        import pyrealsense2 as rs

        devices = rs.context().query_devices()
        return [
            {
                "serial": device.get_info(rs.camera_info.serial_number),
                "model": device.get_info(rs.camera_info.name),
            }
            for device in devices
        ]

    if camera_type == "orbbec":
        from pyorbbecsdk import Context

        context = Context()
        device_list = context.query_devices()
        return [
            {
                "serial": device_list.get_device_serial_number_by_index(index),
                "model": device_list.get_device_name_by_index(index),
            }
            for index in range(device_list.get_count())
        ]

    raise ValueError(f"unsupported camera type: {camera_type}")


def make_camera(camera_type, name, serial, save_depth):
    if camera_type == "realsense":
        return RealSenseCamera(name, serial, save_depth)
    if camera_type == "orbbec":
        return OrbbecCamera(name, serial, save_depth)
    raise ValueError(f"unsupported camera type: {camera_type}")
