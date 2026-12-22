#!/usr/bin/env python3
"""Dual-backend (Hikrobot MVS SDK / Aravis GenICam USB3 Vision) ROS 2 JPEG camera publisher.

Publishes bandwidth-safe JPEG frames for Foxglove over the SSH loopback bridge:
  - /hik_camera/image_raw/compressed  (sensor_msgs/msg/CompressedImage, BEST_EFFORT)
  - /hik_camera/camera_info           (sensor_msgs/msg/CameraInfo, BEST_EFFORT)
  - /hik_camera/status                (std_msgs/msg/String JSON, TRANSIENT_LOCAL)
Subscribes to live config updates:
  - /hik_camera/config                (std_msgs/msg/String JSON, TRANSIENT_LOCAL)
"""

from __future__ import annotations

import argparse
import ctypes
import json
import os
from pathlib import Path
import signal
import sys
import threading
import time
from typing import Any


HIKROBOT_VID = '2bdf'
VISION_PROCESS_PATTERNS = (
    'nyush-rm-vision/build/',
    '/mt_standard',
    '/camera_test',
    '/auto_aim_camera_test',
    '/sentry_debug',
    '/sentry_multithread',
)

# Bandwidth-safe profiles over SSH loopback tunnel (ws://127.0.0.1:8766).
STREAM_PROFILES: dict[str, dict[str, Any]] = {
    'low': {'max_width': 480, 'fps': 12.0, 'jpeg_quality': 65, 'label': 'Low 480p'},
    'smooth': {'max_width': 640, 'fps': 20.0, 'jpeg_quality': 75, 'label': 'Smooth 640p'},
    'hd': {'max_width': 1280, 'fps': 15.0, 'jpeg_quality': 72, 'label': 'HD 1280p'},
}

DEFAULT_CAMERA_CONFIG: dict[str, Any] = {
    'profile': 'smooth',
    'exposure_mode': 'auto',   # 'auto' | 'armor' | 'manual'
    'exposure_ms': 12.0,
    'gain_db': 8.0,
}

ARMOR_EXPOSURE_MS = 3.0
ARMOR_GAIN_DB = 16.0

# Calibrated intrinsics for 1280x1024 from nyush-rm-vision/configs/sentry.yaml.
CALIB_BASE_WIDTH = 1280.0
CALIB_BASE_HEIGHT = 1024.0
CALIB_FX = 1193.0176540028315
CALIB_FY = 1189.4052506048649
CALIB_CX = 704.67604661770372
CALIB_CY = 532.12505947935426
CALIB_D = [-0.1397578896338367, 0.12933220546236238, -0.0032656984766207707, 0.015008361413482876, 0.0]

SETUP_COMMAND = (
    'sudo install -m 0644 ros2_ws/system/70-nyush-sentry.rules /etc/udev/rules.d/70-nyush-sentry.rules && '
    'sudo udevadm control --reload-rules && sudo udevadm trigger --attr-match=idVendor=2bdf && '
    'sudo apt-get install -y libaravis-0.8-0 gir1.2-aravis-0.8'
)

# GenICam PFNC / MVS 32-bit pixel format constants (shared across MVS and Aravis).
PIX_MONO8 = 0x01080001
PIX_BAYER_GR8 = 0x01080008
PIX_BAYER_RG8 = 0x01080009
PIX_BAYER_GB8 = 0x0108000A
PIX_BAYER_BG8 = 0x0108000B
PIX_RGB8_PACKED = 0x02180014
PIX_BGR8_PACKED = 0x02180015
PIX_YUV422_PACKED = 0x0210001F
PIX_YUV422_YUYV_PACKED = 0x02100032

PIXEL_FORMAT_NAMES = {
    PIX_MONO8: 'Mono8',
    PIX_BAYER_GR8: 'BayerGR8',
    PIX_BAYER_RG8: 'BayerRG8',
    PIX_BAYER_GB8: 'BayerGB8',
    PIX_BAYER_BG8: 'BayerBG8',
    PIX_RGB8_PACKED: 'RGB8',
    PIX_BGR8_PACKED: 'BGR8',
    PIX_YUV422_PACKED: 'YUV422_UYVY',
    PIX_YUV422_YUYV_PACKED: 'YUV422_YUYV',
}


def _read_sysfs(path: Path) -> str:
    try:
        return path.read_text(encoding='utf-8', errors='replace').strip()
    except OSError:
        return ''


def probe_hikrobot_usb() -> dict[str, Any]:
    """Read-only sysfs probe for Hikrobot USB3 Vision cameras (VID 2bdf)."""
    usb_root = Path('/sys/bus/usb/devices')
    if not usb_root.is_dir():
        return {
            'detected': False,
            'vid_pid': None,
            'model': None,
            'serial': None,
            'devnode': None,
            'writable': False,
        }
    for entry in sorted(usb_root.iterdir()):
        if ':' in entry.name:
            continue
        vid = _read_sysfs(entry / 'idVendor').lower()
        if vid != HIKROBOT_VID:
            continue
        pid = _read_sysfs(entry / 'idProduct').lower()
        manufacturer = _read_sysfs(entry / 'manufacturer')
        product = _read_sysfs(entry / 'product')
        serial = _read_sysfs(entry / 'serial')
        busnum = _read_sysfs(entry / 'busnum')
        devnum = _read_sysfs(entry / 'devnum')
        devnode = None
        writable = False
        if busnum.isdigit() and devnum.isdigit():
            devnode = f'/dev/bus/usb/{int(busnum):03d}/{int(devnum):03d}'
            writable = os.access(devnode, os.R_OK | os.W_OK)
        model = ' '.join(part for part in (manufacturer, product) if part) or f'Hikrobot {vid}:{pid}'
        return {
            'detected': True,
            'vid_pid': f'{vid}:{pid}' if pid else vid,
            'model': model,
            'serial': serial or None,
            'devnode': devnode,
            'writable': writable,
        }
    return {
        'detected': False,
        'vid_pid': None,
        'model': None,
        'serial': None,
        'devnode': None,
        'writable': False,
    }


def _find_mvs_lib_dir() -> Path | None:
    """Return a complete MVS runtime directory containing both Control and USB3V TL libs."""
    candidates: list[Path] = []
    env_run = os.environ.get('MVCAM_COMMON_RUNENV', '').strip()
    if env_run:
        candidates.extend([Path(env_run) / '64', Path(env_run) / 'aarch64', Path(env_run)])
    candidates.extend([
        Path('/opt/MVS/lib/64'),
        Path('/opt/MVS/lib/aarch64'),
        Path('/usr/local/MVS/lib/64'),
    ])
    for folder in candidates:
        if (folder / 'libMvCameraControl.so').is_file() and (folder / 'libMvUsb3vTL.so').is_file():
            return folder
    return None


def _aravis_available() -> bool:
    typelib_paths = (
        Path('/usr/lib/x86_64-linux-gnu/girepository-1.0/Aravis-0.8.typelib'),
        Path('/usr/lib/aarch64-linux-gnu/girepository-1.0/Aravis-0.8.typelib'),
        Path('/usr/lib/girepository-1.0/Aravis-0.8.typelib'),
        Path('/usr/local/lib/girepository-1.0/Aravis-0.8.typelib'),
    )
    if any(p.is_file() for p in typelib_paths):
        return True
    try:
        import gi  # type: ignore[import-not-found]
        gi.require_version('Aravis', '0.8')
        from gi.repository import Aravis  # noqa: F401
        return True
    except Exception:
        return False


def detect_camera_backend() -> tuple[str | None, Path | None]:
    """Select the best available USB3 Vision backend on this host."""
    mvs_dir = _find_mvs_lib_dir()
    if mvs_dir is not None:
        return 'mvs', mvs_dir
    if _aravis_available():
        return 'aravis', None
    return None, None


def vision_process_owner() -> str | None:
    """Detect if a local nyush-rm-vision binary is currently running and likely owns USB."""
    my_pid = os.getpid()
    proc = Path('/proc')
    if not proc.is_dir():
        return None
    for entry in proc.iterdir():
        if not entry.name.isdecimal():
            continue
        pid = int(entry.name)
        if pid == my_pid:
            continue
        try:
            raw = (entry / 'cmdline').read_bytes()
        except OSError:
            continue
        if not raw:
            continue
        cmdline = raw.replace(b'\x00', b' ').decode('utf-8', errors='replace')
        for pattern in VISION_PROCESS_PATTERNS:
            if pattern in cmdline:
                first = cmdline.split()[0] if cmdline.split() else pattern
                return f'{Path(first).name} (pid {pid})'
    return None


def normalize_camera_config(raw: dict[str, Any] | None, current: dict[str, Any] | None = None) -> dict[str, Any]:
    cfg = dict(DEFAULT_CAMERA_CONFIG)
    if current:
        cfg.update(current)
    if not isinstance(raw, dict):
        return cfg
    profile = raw.get('profile')
    if isinstance(profile, str) and profile in STREAM_PROFILES:
        cfg['profile'] = profile
    exp_mode = raw.get('exposure_mode')
    if isinstance(exp_mode, str) and exp_mode in ('auto', 'armor', 'manual'):
        cfg['exposure_mode'] = exp_mode
    exp_ms = raw.get('exposure_ms')
    if isinstance(exp_ms, (int, float)) and not isinstance(exp_ms, bool):
        cfg['exposure_ms'] = round(max(0.2, min(80.0, float(exp_ms))), 2)
    gain_db = raw.get('gain_db')
    if isinstance(gain_db, (int, float)) and not isinstance(gain_db, bool):
        cfg['gain_db'] = round(max(0.0, min(23.0, float(gain_db))), 1)
    return cfg


def decode_frame_to_bgr(raw_bytes: bytes, width: int, height: int, pixel_format: int):
    """Convert raw GenICam/MVS camera frame bytes into an OpenCV BGR uint8 image."""
    import cv2
    import numpy as np

    if width <= 0 or height <= 0:
        raise ValueError(f'Invalid image dimensions: {width}x{height}')

    # Note: OpenCV Bayer*2RGB matches GenICam PFNC origin and outputs BGR directly.
    bayer_map = {
        PIX_BAYER_GR8: cv2.COLOR_BayerGR2RGB,
        PIX_BAYER_RG8: cv2.COLOR_BayerRG2RGB,
        PIX_BAYER_GB8: cv2.COLOR_BayerGB2RGB,
        PIX_BAYER_BG8: cv2.COLOR_BayerBG2RGB,
    }
    expected_1ch = width * height
    expected_2ch = width * height * 2
    expected_3ch = width * height * 3

    if pixel_format in bayer_map and len(raw_bytes) >= expected_1ch:
        arr = np.frombuffer(raw_bytes, dtype=np.uint8, count=expected_1ch).reshape((height, width))
        return cv2.cvtColor(arr, bayer_map[pixel_format])
    if pixel_format == PIX_MONO8 and len(raw_bytes) >= expected_1ch:
        arr = np.frombuffer(raw_bytes, dtype=np.uint8, count=expected_1ch).reshape((height, width))
        return cv2.cvtColor(arr, cv2.COLOR_GRAY2BGR)
    if pixel_format == PIX_RGB8_PACKED and len(raw_bytes) >= expected_3ch:
        arr = np.frombuffer(raw_bytes, dtype=np.uint8, count=expected_3ch).reshape((height, width, 3))
        return cv2.cvtColor(arr, cv2.COLOR_RGB2BGR)
    if pixel_format == PIX_BGR8_PACKED and len(raw_bytes) >= expected_3ch:
        return np.frombuffer(raw_bytes, dtype=np.uint8, count=expected_3ch).reshape((height, width, 3)).copy()
    if pixel_format == PIX_YUV422_PACKED and len(raw_bytes) >= expected_2ch:
        arr = np.frombuffer(raw_bytes, dtype=np.uint8, count=expected_2ch).reshape((height, width, 2))
        return cv2.cvtColor(arr, cv2.COLOR_YUV2BGR_UYVY)
    if pixel_format == PIX_YUV422_YUYV_PACKED and len(raw_bytes) >= expected_2ch:
        arr = np.frombuffer(raw_bytes, dtype=np.uint8, count=expected_2ch).reshape((height, width, 2))
        return cv2.cvtColor(arr, cv2.COLOR_YUV2BGR_YUYV)
    if len(raw_bytes) >= expected_3ch:
        return np.frombuffer(raw_bytes, dtype=np.uint8, count=expected_3ch).reshape((height, width, 3)).copy()
    if len(raw_bytes) >= expected_1ch:
        arr = np.frombuffer(raw_bytes, dtype=np.uint8, count=expected_1ch).reshape((height, width))
        return cv2.cvtColor(arr, cv2.COLOR_GRAY2BGR)
    raise ValueError(f'Buffer too small ({len(raw_bytes)} B) for {width}x{height} fmt=0x{pixel_format:08x}')


def encode_jpeg_frame(bgr, profile_name: str) -> tuple[bytes, int, int]:
    """Scale BGR frame to profile target width and encode as JPEG bytes."""
    import cv2

    spec = STREAM_PROFILES.get(profile_name, STREAM_PROFILES['smooth'])
    h, w = bgr.shape[:2]
    max_w = int(spec['max_width'])
    if w > max_w > 0:
        scale = max_w / float(w)
        out_w = max_w
        out_h = max(2, int(round(h * scale)) & ~1)
        bgr = cv2.resize(bgr, (out_w, out_h), interpolation=cv2.INTER_AREA)
    else:
        out_w, out_h = w, h
    ok, encoded = cv2.imencode('.jpg', bgr, [int(cv2.IMWRITE_JPEG_QUALITY), int(spec['jpeg_quality'])])
    if not ok:
        raise RuntimeError('OpenCV JPEG encode failed')
    return encoded.tobytes(), out_w, out_h


def build_camera_info_fields(out_w: int, out_h: int) -> dict[str, Any]:
    sx = float(out_w) / CALIB_BASE_WIDTH
    sy = float(out_h) / CALIB_BASE_HEIGHT
    fx, fy = CALIB_FX * sx, CALIB_FY * sy
    cx, cy = CALIB_CX * sx, CALIB_CY * sy
    return {
        'width': int(out_w),
        'height': int(out_h),
        'distortion_model': 'plumb_bob',
        'd': list(CALIB_D),
        'k': [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0],
        'r': [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
        'p': [fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0],
    }


# ---------------------------------------------------------------------------
# Backend 1: Hikrobot MVS SDK (/opt/MVS/lib/64/libMvCameraControl.so)
# ---------------------------------------------------------------------------

class _MV_CC_DEVICE_INFO_LIST(ctypes.Structure):
    _fields_ = [
        ('nDeviceNum', ctypes.c_uint32),
        ('pDeviceInfo', ctypes.c_void_p * 256),
    ]


class _MV_FRAME_OUT_INFO_EX(ctypes.Structure):
    _fields_ = [
        ('nWidth', ctypes.c_uint16),
        ('nHeight', ctypes.c_uint16),
        ('enPixelType', ctypes.c_uint32),
        ('nFrameNum', ctypes.c_uint32),
        ('nDevTimeStampHigh', ctypes.c_uint32),
        ('nDevTimeStampLow', ctypes.c_uint32),
        ('nReserved0', ctypes.c_uint32),
        ('nHostTimeStamp', ctypes.c_int64),
        ('nFrameLen', ctypes.c_uint32),
        ('nSecondCount', ctypes.c_uint32),
        ('nCycleCount', ctypes.c_uint32),
        ('nCycleOffset', ctypes.c_uint32),
        ('fGain', ctypes.c_float),
        ('fExposureTime', ctypes.c_float),
        ('nAverageBrightness', ctypes.c_uint32),
        ('nRed', ctypes.c_uint32),
        ('nGreen', ctypes.c_uint32),
        ('nBlue', ctypes.c_uint32),
        ('nFrameCounter', ctypes.c_uint32),
        ('nTriggerIndex', ctypes.c_uint32),
        ('nInput', ctypes.c_uint32),
        ('nOutput', ctypes.c_uint32),
        ('nOffsetX', ctypes.c_uint16),
        ('nOffsetY', ctypes.c_uint16),
        ('nChunkWidth', ctypes.c_uint16),
        ('nChunkHeight', ctypes.c_uint16),
        ('nLostPacket', ctypes.c_uint32),
        ('nUnparsedChunkNum', ctypes.c_uint32),
        ('nAligning', ctypes.c_int64),
        ('nExtendWidth', ctypes.c_uint32),
        ('nExtendHeight', ctypes.c_uint32),
        ('nReserved', ctypes.c_uint32 * 34),
    ]


class _MV_FRAME_OUT(ctypes.Structure):
    _fields_ = [
        ('pBufAddr', ctypes.c_void_p),
        ('stFrameInfo', _MV_FRAME_OUT_INFO_EX),
        ('nRes', ctypes.c_uint32 * 16),
    ]


class MvsCameraBackend:
    name = 'mvs'
    MV_USB_DEVICE = 0x00000004
    MV_E_NODATA = 0x80000007

    def __init__(self, lib_dir: Path):
        os.environ.setdefault('MVCAM_COMMON_RUNENV', str(lib_dir.parent))
        self.lib = ctypes.CDLL(str(lib_dir / 'libMvCameraControl.so'))
        self.handle = ctypes.c_void_p()
        self.opened = False
        self.grabbing = False

    def open(self, cfg: dict[str, Any]) -> None:
        dev_list = _MV_CC_DEVICE_INFO_LIST()
        ret = self.lib.MV_CC_EnumDevices(self.MV_USB_DEVICE, ctypes.byref(dev_list)) & 0xFFFFFFFF
        if ret != 0:
            raise RuntimeError(f'MV_CC_EnumDevices failed: 0x{ret:08x}')
        if dev_list.nDeviceNum == 0:
            raise FileNotFoundError('No Hikrobot USB camera enumerated by MVS')
        ret = self.lib.MV_CC_CreateHandle(ctypes.byref(self.handle), ctypes.c_void_p(dev_list.pDeviceInfo[0])) & 0xFFFFFFFF
        if ret != 0:
            raise RuntimeError(f'MV_CC_CreateHandle failed: 0x{ret:08x}')
        ret = self.lib.MV_CC_OpenDevice(self.handle, ctypes.c_uint32(1), ctypes.c_uint16(0)) & 0xFFFFFFFF
        if ret != 0:
            self.close()
            raise PermissionError(f'MV_CC_OpenDevice failed: 0x{ret:08x}')
        self.opened = True

        # Continuous capture, trigger off, auto white balance, latest-frame-only strategy.
        self._set_enum(b'AcquisitionMode', 2)
        self._set_enum(b'TriggerMode', 0)
        self._set_enum(b'BalanceWhiteAuto', 2)
        if hasattr(self.lib, 'MV_CC_SetGrabStrategy'):
            self.lib.MV_CC_SetGrabStrategy(self.handle, ctypes.c_uint32(1))
        self.apply_config(cfg)

        ret = self.lib.MV_CC_StartGrabbing(self.handle) & 0xFFFFFFFF
        if ret != 0:
            self.close()
            raise RuntimeError(f'MV_CC_StartGrabbing failed: 0x{ret:08x}')
        self.grabbing = True

    def _set_enum(self, name: bytes, value: int) -> None:
        self.lib.MV_CC_SetEnumValue(self.handle, ctypes.c_char_p(name), ctypes.c_uint32(value))

    def _set_float(self, name: bytes, value: float) -> None:
        self.lib.MV_CC_SetFloatValue(self.handle, ctypes.c_char_p(name), ctypes.c_float(float(value)))

    def apply_config(self, cfg: dict[str, Any]) -> None:
        if not self.opened:
            return
        mode = cfg['exposure_mode']
        if mode == 'auto':
            self._set_enum(b'ExposureAuto', 2)
            self._set_enum(b'GainAuto', 2)
        elif mode == 'armor':
            self._set_enum(b'ExposureAuto', 0)
            self._set_enum(b'GainAuto', 0)
            self._set_float(b'ExposureTime', ARMOR_EXPOSURE_MS * 1000.0)
            self._set_float(b'Gain', ARMOR_GAIN_DB)
        else:
            self._set_enum(b'ExposureAuto', 0)
            self._set_enum(b'GainAuto', 0)
            self._set_float(b'ExposureTime', float(cfg['exposure_ms']) * 1000.0)
            self._set_float(b'Gain', float(cfg['gain_db']))
        spec = STREAM_PROFILES.get(cfg['profile'], STREAM_PROFILES['smooth'])
        self._set_float(b'AcquisitionFrameRate', float(spec['fps']))

    def grab(self, timeout_ms: int = 250) -> tuple[bytes, int, int, int, float | None, float | None] | None:
        frame = _MV_FRAME_OUT()
        ret = self.lib.MV_CC_GetImageBuffer(self.handle, ctypes.byref(frame), ctypes.c_uint32(timeout_ms)) & 0xFFFFFFFF
        if ret == self.MV_E_NODATA:
            return None
        if ret != 0:
            raise RuntimeError(f'MV_CC_GetImageBuffer failed: 0x{ret:08x}')
        try:
            info = frame.stFrameInfo
            width = int(info.nExtendWidth or info.nWidth)
            height = int(info.nExtendHeight or info.nHeight)
            pix = int(info.enPixelType)
            length = int(info.nFrameLen)
            data = ctypes.string_at(frame.pBufAddr, length)
            exp_ms = round(float(info.fExposureTime) / 1000.0, 2) if info.fExposureTime > 0 else None
            gain_db = round(float(info.fGain), 1) if info.fGain >= 0 else None
            return data, width, height, pix, exp_ms, gain_db
        finally:
            self.lib.MV_CC_FreeImageBuffer(self.handle, ctypes.byref(frame))

    def close(self) -> None:
        if self.handle and self.handle.value:
            if self.grabbing:
                self.lib.MV_CC_StopGrabbing(self.handle)
                self.grabbing = False
            if self.opened:
                self.lib.MV_CC_CloseDevice(self.handle)
                self.opened = False
            self.lib.MV_CC_DestroyHandle(self.handle)
            self.handle = ctypes.c_void_p()


# ---------------------------------------------------------------------------
# Backend 2: Open-source Aravis 0.8 (GenICam USB3 Vision via gi.repository)
# ---------------------------------------------------------------------------

class AravisCameraBackend:
    name = 'aravis'

    def __init__(self) -> None:
        import gi  # type: ignore[import-not-found]
        gi.require_version('Aravis', '0.8')
        from gi.repository import Aravis
        self._aravis = Aravis
        self.camera = None
        self.stream = None
        self._acquiring = False
        self._last_meta_at = 0.0
        self._cached_exp_ms: float | None = None
        self._cached_gain_db: float | None = None

    def open(self, cfg: dict[str, Any]) -> None:
        Aravis = self._aravis
        Aravis.update_device_list()
        n = int(Aravis.get_n_devices())
        if n <= 0:
            raise FileNotFoundError('No GenICam/USB3 Vision camera found by Aravis')
        chosen_id = None
        for idx in range(n):
            dev_id = Aravis.get_device_id(idx) or ''
            vendor = (Aravis.get_device_vendor(idx) or '').lower()
            model = (Aravis.get_device_model(idx) or '').lower()
            if 'hik' in vendor or 'mv-' in model or '2bdf' in dev_id.lower():
                chosen_id = dev_id
                break
        if chosen_id is None:
            chosen_id = Aravis.get_device_id(0)

        cam = Aravis.Camera.new(chosen_id)
        if cam is None:
            raise RuntimeError(f'Failed to open Aravis camera {chosen_id}')
        self.camera = cam

        # Configure continuous free-running acquisition and auto white balance.
        for fn, args in (
            (cam.clear_triggers, ()),
            (cam.set_acquisition_mode, (Aravis.AcquisitionMode.CONTINUOUS,)),
            (cam.set_string, ('TriggerMode', 'Off')),
            (cam.set_string, ('BalanceWhiteAuto', 'Continuous')),
            (cam.set_boolean, ('AcquisitionFrameRateEnable', True)),
        ):
            try:
                fn(*args)
            except Exception:
                pass

        self.apply_config(cfg)

        payload = int(cam.get_payload())
        if payload <= 0:
            self.close()
            raise RuntimeError('Aravis camera reported zero payload size')
        stream = cam.create_stream(None, None)
        if stream is None:
            self.close()
            raise RuntimeError('Failed to create Aravis USB3 Vision stream')
        self.stream = stream
        for _ in range(6):
            stream.push_buffer(Aravis.Buffer.new_allocate(payload))
        cam.start_acquisition()
        self._acquiring = True

    def apply_config(self, cfg: dict[str, Any]) -> None:
        cam = self.camera
        if cam is None:
            return
        Aravis = self._aravis
        mode = cfg['exposure_mode']
        try:
            if mode == 'auto':
                cam.set_exposure_time_auto(Aravis.Auto.CONTINUOUS)
                cam.set_gain_auto(Aravis.Auto.CONTINUOUS)
            else:
                exp_us = (ARMOR_EXPOSURE_MS if mode == 'armor' else float(cfg['exposure_ms'])) * 1000.0
                gain_db = ARMOR_GAIN_DB if mode == 'armor' else float(cfg['gain_db'])
                cam.set_exposure_time_auto(Aravis.Auto.OFF)
                cam.set_gain_auto(Aravis.Auto.OFF)
                try:
                    lo, hi = cam.get_exposure_time_bounds()
                    exp_us = max(float(lo), min(float(hi), exp_us))
                except Exception:
                    pass
                cam.set_exposure_time(exp_us)
                try:
                    lo, hi = cam.get_gain_bounds()
                    gain_db = max(float(lo), min(float(hi), gain_db))
                except Exception:
                    pass
                cam.set_gain(gain_db)
        except Exception:
            pass
        try:
            spec = STREAM_PROFILES.get(cfg['profile'], STREAM_PROFILES['smooth'])
            cam.set_frame_rate(float(spec['fps']))
        except Exception:
            pass

    def grab(self, timeout_ms: int = 250) -> tuple[bytes, int, int, int, float | None, float | None] | None:
        stream = self.stream
        Aravis = self._aravis
        if stream is None:
            return None
        buf = stream.timeout_pop_buffer(int(timeout_ms) * 1000)
        if buf is None:
            return None
        # Drain queued older frames immediately to guarantee minimum latency.
        while True:
            newer = stream.try_pop_buffer()
            if newer is None:
                break
            stream.push_buffer(buf)
            buf = newer
        try:
            if buf.get_status() != Aravis.BufferStatus.SUCCESS:
                return None
            width = int(buf.get_image_width())
            height = int(buf.get_image_height())
            pix = int(buf.get_image_pixel_format()) & 0xFFFFFFFF
            data = bytes(buf.get_data())
        finally:
            stream.push_buffer(buf)

        now = time.monotonic()
        if now - self._last_meta_at >= 0.5 and self.camera is not None:
            self._last_meta_at = now
            try:
                self._cached_exp_ms = round(float(self.camera.get_exposure_time()) / 1000.0, 2)
            except Exception:
                pass
            try:
                self._cached_gain_db = round(float(self.camera.get_gain()), 1)
            except Exception:
                pass
        return data, width, height, pix, self._cached_exp_ms, self._cached_gain_db

    def close(self) -> None:
        if self.camera is not None and self._acquiring:
            try:
                self.camera.stop_acquisition()
            except Exception:
                pass
            self._acquiring = False
        self.stream = None
        self.camera = None


# ---------------------------------------------------------------------------
# ROS 2 Node
# ---------------------------------------------------------------------------

def run_node(initial_cfg: dict[str, Any]) -> None:
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from rclpy.signals import SignalHandlerOptions
    from sensor_msgs.msg import CameraInfo, CompressedImage
    from std_msgs.msg import String

    class HikCameraNode(Node):
        def __init__(self, cfg: dict[str, Any]):
            super().__init__('hik_camera_publisher')
            self._lock = threading.Lock()
            self._stop = threading.Event()
            self._cfg = normalize_camera_config(cfg)
            self._cfg_dirty = False

            latched = QoSProfile(
                depth=1,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
            )
            self.image_pub = self.create_publisher(
                CompressedImage, '/hik_camera/image_raw/compressed', qos_profile_sensor_data,
            )
            self.info_pub = self.create_publisher(
                CameraInfo, '/hik_camera/camera_info', qos_profile_sensor_data,
            )
            self.status_pub = self.create_publisher(String, '/hik_camera/status', latched)
            self.create_subscription(String, '/hik_camera/config', self._on_config, latched)

            self._status: dict[str, Any] = {
                'state': 'starting',
                'backend': None,
                'usb_detected': False,
                'usb_model': None,
                'usb_serial': None,
                'usb_vid_pid': None,
                'usb_writable': False,
                'native_width': None,
                'native_height': None,
                'output_width': None,
                'output_height': None,
                'pixel_format': None,
                'fps': 0.0,
                'bitrate_kbps': 0.0,
                'frame_count': 0,
                'exposure_mode': self._cfg['exposure_mode'],
                'exposure_ms': self._cfg['exposure_ms'],
                'gain_db': self._cfg['gain_db'],
                'profile': self._cfg['profile'],
                'message': 'Initializing Hikrobot camera…',
                'hint': None,
                'setup_cmd': None,
            }
            self._publish_status()
            self._worker = threading.Thread(target=self._capture_loop, daemon=True)
            self._worker.start()

        def _on_config(self, msg: String) -> None:
            try:
                raw = json.loads(msg.data)
            except ValueError:
                return
            if not isinstance(raw, dict):
                return
            with self._lock:
                self._cfg = normalize_camera_config(raw, self._cfg)
                self._cfg_dirty = True
                self._status['profile'] = self._cfg['profile']
                self._status['exposure_mode'] = self._cfg['exposure_mode']
                if self._cfg['exposure_mode'] == 'manual':
                    self._status['exposure_ms'] = self._cfg['exposure_ms']
                    self._status['gain_db'] = self._cfg['gain_db']
                elif self._cfg['exposure_mode'] == 'armor':
                    self._status['exposure_ms'] = ARMOR_EXPOSURE_MS
                    self._status['gain_db'] = ARMOR_GAIN_DB

        def _publish_status(self) -> None:
            with self._lock:
                payload = json.dumps(self._status, ensure_ascii=False, separators=(',', ':'))
            try:
                self.status_pub.publish(String(data=payload))
            except RuntimeError:
                pass

        def _set_status(self, **updates: Any) -> None:
            with self._lock:
                self._status.update(updates)
                payload = json.dumps(self._status, ensure_ascii=False, separators=(',', ':'))
            try:
                self.status_pub.publish(String(data=payload))
            except RuntimeError:
                pass

        def _capture_loop(self) -> None:
            backend = None
            last_status_at = 0.0
            fps_frames = 0
            fps_bytes = 0
            fps_window_start = time.monotonic()
            frame_count = 0
            last_pub_at = 0.0
            cached_info_key = None
            cached_info_msg = None

            while not self._stop.is_set():
                usb = probe_hikrobot_usb()
                backend_name, mvs_dir = detect_camera_backend()
                with self._lock:
                    cfg = dict(self._cfg)

                base_usb = {
                    'usb_detected': usb['detected'],
                    'usb_model': usb['model'],
                    'usb_serial': usb['serial'],
                    'usb_vid_pid': usb['vid_pid'],
                    'usb_writable': usb['writable'],
                    'backend': backend_name,
                    'profile': cfg['profile'],
                    'exposure_mode': cfg['exposure_mode'],
                }

                if not usb['detected']:
                    self._set_status(
                        **base_usb,
                        state='no_device',
                        fps=0.0,
                        bitrate_kbps=0.0,
                        message='No Hikrobot USB camera detected (VID 2bdf)',
                        hint='Check the USB 3.0 cable to the NUC and camera power.',
                        setup_cmd=None,
                    )
                    self._stop.wait(1.5)
                    continue

                if not usb['writable']:
                    self._set_status(
                        **base_usb,
                        state='permission_denied',
                        fps=0.0,
                        bitrate_kbps=0.0,
                        message=f"USB permission denied on {usb['devnode']} ({usb['model']})",
                        hint='Install the Hikrobot udev rule (idVendor=2bdf) and Aravis runtime on the NUC.',
                        setup_cmd=SETUP_COMMAND,
                    )
                    self._stop.wait(1.5)
                    continue

                if backend_name is None:
                    self._set_status(
                        **base_usb,
                        state='missing_driver',
                        fps=0.0,
                        bitrate_kbps=0.0,
                        message='No USB3 Vision runtime found (neither /opt/MVS nor libaravis-0.8)',
                        hint='Install Aravis (libaravis-0.8-0 gir1.2-aravis-0.8) or Hikrobot MVS SDK.',
                        setup_cmd=SETUP_COMMAND,
                    )
                    self._stop.wait(1.5)
                    continue

                owner = vision_process_owner()
                if owner is not None:
                    self._set_status(
                        **base_usb,
                        state='busy',
                        fps=0.0,
                        bitrate_kbps=0.0,
                        message=f'Camera is busy (owned by {owner})',
                        hint='Stop nyush-rm-vision before starting Foxglove camera preview.',
                        setup_cmd=None,
                    )
                    self._stop.wait(1.5)
                    continue

                try:
                    self._set_status(
                        **base_usb,
                        state='starting',
                        message=f"Opening {usb['model']} via {backend_name.upper()}…",
                        hint=None,
                        setup_cmd=None,
                    )
                    backend = MvsCameraBackend(mvs_dir) if backend_name == 'mvs' and mvs_dir else AravisCameraBackend()
                    backend.open(cfg)
                    fps_frames = 0
                    fps_bytes = 0
                    fps_window_start = time.monotonic()
                    last_status_at = 0.0
                    no_frame_since = time.monotonic()

                    while not self._stop.is_set():
                        with self._lock:
                            if self._cfg_dirty:
                                cfg = dict(self._cfg)
                                self._cfg_dirty = False
                                apply_now = True
                            else:
                                apply_now = False
                        if apply_now:
                            backend.apply_config(cfg)

                        grabbed = backend.grab(timeout_ms=250)
                        now = time.monotonic()
                        if grabbed is None:
                            if now - no_frame_since > 4.0:
                                raise TimeoutError('Timed out waiting for camera frames (>4 s)')
                            continue
                        no_frame_since = now

                        spec = STREAM_PROFILES.get(cfg['profile'], STREAM_PROFILES['smooth'])
                        min_dt = 1.0 / max(1.0, float(spec['fps']))
                        if now - last_pub_at < min_dt * 0.92:
                            continue
                        last_pub_at = now

                        raw_bytes, native_w, native_h, pix_fmt, live_exp_ms, live_gain_db = grabbed
                        bgr = decode_frame_to_bgr(raw_bytes, native_w, native_h, pix_fmt)
                        jpeg_bytes, out_w, out_h = encode_jpeg_frame(bgr, cfg['profile'])

                        stamp = self.get_clock().now().to_msg()
                        img_msg = CompressedImage()
                        img_msg.header.stamp = stamp
                        img_msg.header.frame_id = 'hik_camera_optical_frame'
                        img_msg.format = 'jpeg'
                        img_msg.data = jpeg_bytes
                        self.image_pub.publish(img_msg)

                        if cached_info_key != (out_w, out_h):
                            fields = build_camera_info_fields(out_w, out_h)
                            info_msg = CameraInfo()
                            info_msg.header.frame_id = 'hik_camera_optical_frame'
                            info_msg.width = fields['width']
                            info_msg.height = fields['height']
                            info_msg.distortion_model = fields['distortion_model']
                            info_msg.d = fields['d']
                            info_msg.k = fields['k']
                            info_msg.r = fields['r']
                            info_msg.p = fields['p']
                            cached_info_msg = info_msg
                            cached_info_key = (out_w, out_h)
                        if cached_info_msg is not None:
                            cached_info_msg.header.stamp = stamp
                            self.info_pub.publish(cached_info_msg)

                        frame_count += 1
                        fps_frames += 1
                        fps_bytes += len(jpeg_bytes)
                        elapsed = now - fps_window_start
                        if elapsed >= 0.5 or last_status_at == 0.0:
                            fps = round(fps_frames / max(elapsed, 1e-3), 1) if elapsed >= 0.25 else float(spec['fps'])
                            kbps = round((fps_bytes / max(elapsed, 1e-3)) / 1024.0, 1) if elapsed >= 0.25 else 0.0
                            if elapsed >= 1.0:
                                fps_frames = 0
                                fps_bytes = 0
                                fps_window_start = now
                            last_status_at = now
                            self._set_status(
                                **base_usb,
                                state='streaming',
                                native_width=native_w,
                                native_height=native_h,
                                output_width=out_w,
                                output_height=out_h,
                                pixel_format=PIXEL_FORMAT_NAMES.get(pix_fmt, f'0x{pix_fmt:08x}'),
                                fps=fps,
                                bitrate_kbps=kbps,
                                frame_count=frame_count,
                                exposure_ms=live_exp_ms if live_exp_ms is not None else cfg['exposure_ms'],
                                gain_db=live_gain_db if live_gain_db is not None else cfg['gain_db'],
                                message=f"Streaming {out_w}×{out_h} @ {fps:.1f} fps",
                                hint=None,
                                setup_cmd=None,
                            )
                except Exception as exc:
                    owner = vision_process_owner()
                    if owner is not None:
                        self._set_status(
                            **base_usb,
                            state='busy',
                            fps=0.0,
                            bitrate_kbps=0.0,
                            message=f'Camera is busy (owned by {owner})',
                            hint='Stop nyush-rm-vision before starting Foxglove camera preview.',
                            setup_cmd=None,
                        )
                    else:
                        self._set_status(
                            **base_usb,
                            state='error',
                            fps=0.0,
                            bitrate_kbps=0.0,
                            message=f'Camera error ({backend_name}): {exc}',
                            hint='Check USB 3.0 cable or toggle camera off and on.',
                            setup_cmd=None,
                        )
                    self._stop.wait(1.5)
                finally:
                    if backend is not None:
                        try:
                            backend.close()
                        except Exception:
                            pass
                        backend = None

            self._set_status(
                state='stopped',
                fps=0.0,
                bitrate_kbps=0.0,
                message='Camera stopped (USB released)',
                hint=None,
            )

        def shutdown(self) -> None:
            self._stop.set()
            self._worker.join(timeout=3.0)

    shutdown_event = threading.Event()
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: shutdown_event.set())
    node = HikCameraNode(initial_cfg)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    try:
        while not shutdown_event.is_set() and rclpy.ok():
            executor.spin_once(timeout_sec=0.1)
    finally:
        node.shutdown()
        executor.remove_node(node)
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def main() -> None:
    parser = argparse.ArgumentParser(description='Hikrobot USB3 Vision ROS 2 JPEG publisher for Foxglove.')
    parser.add_argument('--profile', choices=tuple(STREAM_PROFILES), default=DEFAULT_CAMERA_CONFIG['profile'])
    parser.add_argument('--exposure-mode', choices=('auto', 'armor', 'manual'), default=DEFAULT_CAMERA_CONFIG['exposure_mode'])
    parser.add_argument('--exposure-ms', type=float, default=DEFAULT_CAMERA_CONFIG['exposure_ms'])
    parser.add_argument('--gain-db', type=float, default=DEFAULT_CAMERA_CONFIG['gain_db'])
    parser.add_argument('--probe', action='store_true', help='Print USB + backend probe JSON and exit.')
    args = parser.parse_args()

    if args.probe:
        backend, mvs_dir = detect_camera_backend()
        print(json.dumps({
            'usb': probe_hikrobot_usb(),
            'backend': backend,
            'mvs_dir': str(mvs_dir) if mvs_dir else None,
            'vision_owner': vision_process_owner(),
        }, indent=2, ensure_ascii=False))
        return

    run_node({
        'profile': args.profile,
        'exposure_mode': args.exposure_mode,
        'exposure_ms': args.exposure_ms,
        'gain_db': args.gain_db,
    })


if __name__ == '__main__':
    main()
