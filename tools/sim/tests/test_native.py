"""제어 공유 라이브러리 빌드 및 ctypes 래퍼 테스트."""

from __future__ import annotations

import os
import shutil
import time

import pytest

from bala_sim.native import (
    FIRMWARE_SRC,
    CompilerNotFound,
    Controller,
    build_library,
)


def test_build_and_tick_blocked_without_request() -> None:
    with Controller() as ctrl:
        for i in range(10):
            out = ctrl.tick(
                now_us=(i + 1) * 5000,
                ax=0.0,
                ay=0.0,
                az=1.0,
                gx=0.0,
                enc_l=0,
                enc_r=0,
            )
            assert out.motor_l == 0
            assert out.motor_r == 0
            assert out.allow == 0


def test_forward_tilt_negative_board_cmd() -> None:
    with Controller() as ctrl:
        ctrl.set_pid(kp=50.0, ki=1.0, kd=2.0, target_deg=2.0, vkp=5.0, vki=6.0)
        # 첫 틱: 요청 없음 상태로 안전 게이트 무장(armed=true)
        ctrl.set_request(False)
        ctrl.tick(now_us=5000, ax=0.0, ay=-0.0872, az=0.9962, gx=0.0, enc_l=0, enc_r=0)

        # 이후: 요청 허용 상태로 5틱 진행 (앞 5° 기울기 -> 보드 명령 음수)
        ctrl.set_request(True)
        out = None
        for i in range(2, 7):
            out = ctrl.tick(
                now_us=i * 5000,
                ax=0.0,
                ay=-0.0872,
                az=0.9962,
                gx=0.0,
                enc_l=0,
                enc_r=0,
            )
        assert out is not None
        assert out.allow == 1
        assert out.motor_l < 0
        assert out.motor_l == out.motor_r


def test_rebuild_when_source_newer() -> None:
    lib_path = build_library()
    assert lib_path.is_file()

    # 라이브러리 수정 시각을 control_step.h보다 과거로 되돌린다.
    header_mtime = (FIRMWARE_SRC / "control_step.h").stat().st_mtime
    past_mtime = header_mtime - 60.0
    os.utime(lib_path, (past_mtime, past_mtime))
    assert lib_path.stat().st_mtime < header_mtime

    time.sleep(0.02)
    rebuilt_path = build_library()
    assert rebuilt_path == lib_path
    assert rebuilt_path.stat().st_mtime >= header_mtime


def test_missing_compiler_message(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(shutil, "which", lambda _name: None)
    with pytest.raises(CompilerNotFound, match="g\\+\\+를 찾을 수 없습니다"):
        build_library(force=True)
