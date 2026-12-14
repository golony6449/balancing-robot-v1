"""펌웨어 제어 공유 라이브러리 빌드 및 ctypes 래퍼."""

from __future__ import annotations

import ctypes
import os
import shutil
import subprocess
import sys
from dataclasses import dataclass
from pathlib import Path

SIM_DIR: Path = Path(__file__).resolve().parents[2]
REPO_ROOT: Path = Path(__file__).resolve().parents[4]
FIRMWARE_SRC: Path = REPO_ROOT / "firmware" / "balance" / "src"
SIM_API_CPP: Path = SIM_DIR / "native" / "sim_api.cpp"
BUILD_DIR: Path = SIM_DIR / "build"

# 순수 C++ 제어 모듈 및 의존 소스 목록(하드웨어·Arduino·FreeRTOS 없음)
FIRMWARE_SOURCES: tuple[str, ...] = (
    "control_step.cpp",
    "comp_filter.cpp",
    "tilt.cpp",
    "angle_pid.cpp",
    "wheel_speed.cpp",
    "speed_loop.cpp",
    "motor_safety.cpp",
    "drive_cmd.cpp",
    "pid_params.cpp",
    "strict_number.cpp",
    "hmac_sha256.cpp",
)

SAFETY_REASON_NAMES: tuple[str, ...] = (
    "none",
    "mode",
    "sensor",
    "tilt",
    "estop",
    "rearm",
)

DRIVE_REASON_NAMES: tuple[str, ...] = (
    "idle",
    "active",
    "lease",
    "gate",
    "rearm",
)


class CompilerNotFound(RuntimeError):
    """C++ 컴파일러(g++)를 찾지 못했을 때 발생한다."""


class _BalaTickIn(ctypes.Structure):
    _fields_ = [
        ("now_us", ctypes.c_uint32),
        ("ax", ctypes.c_float),
        ("ay", ctypes.c_float),
        ("az", ctypes.c_float),
        ("gx", ctypes.c_float),
        ("imu_ok", ctypes.c_int),
        ("enc_l", ctypes.c_int32),
        ("enc_r", ctypes.c_int32),
    ]


class _BalaTickOut(ctypes.Structure):
    _fields_ = [
        ("motor_l", ctypes.c_int16),
        ("motor_r", ctypes.c_int16),
        ("tilt", ctypes.c_float),
        ("gyro", ctypes.c_float),
        ("filt", ctypes.c_float),
        ("rate", ctypes.c_float),
        ("allow", ctypes.c_int),
        ("safety_reason", ctypes.c_int),
        ("wheel_raw_cps", ctypes.c_float),
        ("wheel_cps", ctypes.c_float),
        ("tilt_offset", ctypes.c_float),
        ("drv_v", ctypes.c_float),
        ("drv_w", ctypes.c_float),
        ("drv_reason", ctypes.c_int),
        ("enc_l", ctypes.c_int32),
        ("enc_r", ctypes.c_int32),
    ]


@dataclass(frozen=True)
class TickOut:
    """제어 한 틱의 출력."""

    motor_l: int
    motor_r: int
    tilt: float
    gyro: float
    filt: float
    rate: float
    allow: int
    safety_reason: int
    wheel_raw_cps: float
    wheel_cps: float
    tilt_offset: float
    drv_v: float
    drv_w: float
    drv_reason: int
    enc_l: int
    enc_r: int


def _library_filename() -> str:
    return "bala_ctrl.dll" if sys.platform == "win32" else "bala_ctrl.so"


def _source_inputs() -> list[Path]:
    paths: list[Path] = [SIM_API_CPP]
    paths.extend(FIRMWARE_SRC / name for name in FIRMWARE_SOURCES)
    paths.extend(sorted(FIRMWARE_SRC.glob("*.h")))
    return paths


def _needs_rebuild(lib_path: Path) -> bool:
    if not lib_path.exists():
        return True
    lib_mtime = lib_path.stat().st_mtime
    for src in _source_inputs():
        if src.exists() and src.stat().st_mtime > lib_mtime:
            return True
    return False


def build_library(force: bool = False) -> Path:
    """펌웨어 제어 소스를 공유 라이브러리로 빌드하고 경로를 돌려준다."""
    lib_path = BUILD_DIR / _library_filename()
    if not force and not _needs_rebuild(lib_path):
        return lib_path

    gxx = shutil.which("g++")
    if gxx is None:
        raise CompilerNotFound(
            "g++를 찾을 수 없습니다. MinGW-w64(WinLibs) g++를 설치해 PATH에 넣어 주세요."
        )

    BUILD_DIR.mkdir(parents=True, exist_ok=True)
    tmp_path = BUILD_DIR / f".tmp.{os.getpid()}.{_library_filename()}"
    cmd = [
        gxx,
        "-O2",
        "-shared",
        "-std=gnu++17",
    ]
    if sys.platform == "win32":
        # 다른 MinGW 런타임 DLL이 PATH에 없어도 ctypes가 로드할 수 있게 정적 링크한다.
        cmd.append("-static")
    else:
        cmd.append("-fPIC")
    cmd.extend([f"-I{FIRMWARE_SRC}", str(SIM_API_CPP)])
    cmd.extend(str(FIRMWARE_SRC / name) for name in FIRMWARE_SOURCES)
    cmd.extend(["-o", str(tmp_path)])

    try:
        completed = subprocess.run(cmd, capture_output=True, text=True)
        if completed.returncode != 0:
            raise RuntimeError(
                f"제어 공유 라이브러리 빌드에 실패했습니다 (종료 코드 {completed.returncode}):\n"
                f"{completed.stderr or completed.stdout}"
            )
        os.replace(tmp_path, lib_path)
    finally:
        if tmp_path.exists():
            tmp_path.unlink(missing_ok=True)
    return lib_path


def _bind_library(lib: ctypes.CDLL) -> None:
    lib.bala_ctrl_create.argtypes = []
    lib.bala_ctrl_create.restype = ctypes.c_void_p

    lib.bala_ctrl_destroy.argtypes = [ctypes.c_void_p]
    lib.bala_ctrl_destroy.restype = None

    lib.bala_ctrl_reset.argtypes = [ctypes.c_void_p]
    lib.bala_ctrl_reset.restype = None

    lib.bala_ctrl_set_pid.argtypes = [
        ctypes.c_void_p,
        ctypes.c_float,
        ctypes.c_float,
        ctypes.c_float,
        ctypes.c_float,
        ctypes.c_float,
        ctypes.c_float,
    ]
    lib.bala_ctrl_set_pid.restype = None

    lib.bala_ctrl_set_request.argtypes = [ctypes.c_void_p, ctypes.c_int]
    lib.bala_ctrl_set_request.restype = None

    lib.bala_ctrl_send_drive.argtypes = [
        ctypes.c_void_p,
        ctypes.c_float,
        ctypes.c_float,
        ctypes.c_uint32,
    ]
    lib.bala_ctrl_send_drive.restype = None

    lib.bala_ctrl_tick.argtypes = [
        ctypes.c_void_p,
        ctypes.POINTER(_BalaTickIn),
        ctypes.POINTER(_BalaTickOut),
    ]
    lib.bala_ctrl_tick.restype = None


def _unload_cdll(lib: ctypes.CDLL) -> None:
    """Windows에서는 LoadLibrary 참조 카운트를 내려 DLL 파일 잠금을 해제한다."""
    if sys.platform != "win32":
        return
    handle = getattr(lib, "_handle", None)
    if not handle:
        return
    kernel32 = ctypes.WinDLL("kernel32", use_last_error=True)
    kernel32.FreeLibrary.argtypes = [ctypes.c_void_p]
    kernel32.FreeLibrary.restype = ctypes.c_int
    kernel32.FreeLibrary(ctypes.c_void_p(handle))


class Controller:
    """펌웨어 `controlStep`을 호출하는 Python 래퍼."""

    def __init__(self, lib_path: Path | None = None) -> None:
        resolved = lib_path if lib_path is not None else build_library()
        self._lib: ctypes.CDLL | None = ctypes.CDLL(str(resolved))
        _bind_library(self._lib)
        self._handle = self._lib.bala_ctrl_create()
        if not self._handle:
            _unload_cdll(self._lib)
            self._lib = None
            raise RuntimeError("bala_ctrl_create 호출에 실패했습니다.")

    def __enter__(self) -> Controller:
        return self

    def __exit__(self, *_args: object) -> None:
        self.close()

    def __del__(self) -> None:
        try:
            self.close()
        except Exception:
            pass

    def _require_handle(self) -> int:
        if not self._handle:
            raise RuntimeError("이미 닫힌 Controller 인스턴스입니다.")
        return self._handle

    def reset(self) -> None:
        self._lib.bala_ctrl_reset(self._require_handle())

    def set_pid(
        self,
        kp: float,
        ki: float,
        kd: float,
        target_deg: float,
        vkp: float,
        vki: float,
    ) -> None:
        self._lib.bala_ctrl_set_pid(
            self._require_handle(), kp, ki, kd, target_deg, vkp, vki
        )

    def set_request(self, requested: bool) -> None:
        self._lib.bala_ctrl_set_request(
            self._require_handle(), 1 if requested else 0
        )

    def send_drive(self, v_rps: float, w_dps: float, rx_ms: int) -> None:
        self._lib.bala_ctrl_send_drive(
            self._require_handle(), v_rps, w_dps, rx_ms
        )

    def tick(
        self,
        now_us: int,
        ax: float,
        ay: float,
        az: float,
        gx: float,
        enc_l: int,
        enc_r: int,
        imu_ok: bool = True,
    ) -> TickOut:
        tin = _BalaTickIn(
            now_us=now_us,
            ax=ax,
            ay=ay,
            az=az,
            gx=gx,
            imu_ok=1 if imu_ok else 0,
            enc_l=enc_l,
            enc_r=enc_r,
        )
        tout = _BalaTickOut()
        self._lib.bala_ctrl_tick(
            self._require_handle(), ctypes.byref(tin), ctypes.byref(tout)
        )
        return TickOut(
            motor_l=int(tout.motor_l),
            motor_r=int(tout.motor_r),
            tilt=float(tout.tilt),
            gyro=float(tout.gyro),
            filt=float(tout.filt),
            rate=float(tout.rate),
            allow=int(tout.allow),
            safety_reason=int(tout.safety_reason),
            wheel_raw_cps=float(tout.wheel_raw_cps),
            wheel_cps=float(tout.wheel_cps),
            tilt_offset=float(tout.tilt_offset),
            drv_v=float(tout.drv_v),
            drv_w=float(tout.drv_w),
            drv_reason=int(tout.drv_reason),
            enc_l=int(tout.enc_l),
            enc_r=int(tout.enc_r),
        )

    def close(self) -> None:
        handle = getattr(self, "_handle", None)
        lib = getattr(self, "_lib", None)
        if handle and lib is not None:
            lib.bala_ctrl_destroy(handle)
        self._handle = None
        if lib is not None:
            _unload_cdll(lib)
            self._lib = None
