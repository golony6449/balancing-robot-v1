"""실시간 시뮬레이터 놀이터(LiveApp) 단위 테스트."""

from __future__ import annotations

import math

import matplotlib

matplotlib.use("Agg")

import matplotlib.pyplot as plt

from bala_sim.live import LiveApp
from bala_sim.physics import load_params
from bala_sim.simulation import Simulation


def _make_app() -> tuple[Simulation, LiveApp]:
    sim = Simulation(load_params())
    app = LiveApp(sim, show=False)
    return sim, app


def test_default_keymaps_cleared() -> None:
    sim, app = _make_app()
    try:
        for key in (
            "keymap.save",
            "keymap.fullscreen",
            "keymap.quit",
            "keymap.yscale",
            "keymap.xscale",
            "keymap.pan",
        ):
            assert plt.rcParams[key] == []
    finally:
        plt.close(app.fig)
        sim.close()


def test_frame_caps_ticks_at_40() -> None:
    sim, app = _make_app()
    try:
        ticks = app.advance(10.0)
        assert ticks == 40
        assert sim.t_ms == 200
    finally:
        plt.close(app.fig)
        sim.close()


def test_pause_does_not_accumulate_time() -> None:
    sim, app = _make_app()
    try:
        app.on_key_press("p")
        assert app.paused is True
        assert app.advance(1.0) == 0
        app.on_key_press("p")
        assert app.paused is False
        assert app.advance(0.01) == 2
    finally:
        plt.close(app.fig)
        sim.close()


def test_push_key_tilts_robot() -> None:
    sim, app = _make_app()
    try:
        for _ in range(5):  # 1초 진행 (최대 40틱씩 5번 = 200틱)
            app.advance(0.2)
        app.on_key_press("x")
        app.advance(0.2)
        assert abs(math.degrees(sim.state.pitch_rad)) > 1.0
    finally:
        plt.close(app.fig)
        sim.close()


def test_slider_vkp_zero_applies() -> None:
    sim, app = _make_app()
    try:
        app.set_slider("vkp", 0.0)
        assert sim.gains.vkp == 0.0
    finally:
        plt.close(app.fig)
        sim.close()


def test_key_r_resets() -> None:
    sim, app = _make_app()
    try:
        app.advance(0.2)
        assert sim.t_ms > 0
        app.on_key_press("r")
        assert sim.t_ms == 0
        assert sim.state.pitch_rad == 0.0
    finally:
        plt.close(app.fig)
        sim.close()


def test_drive_keys_hold_and_release() -> None:
    sim, app = _make_app()
    try:
        # 부팅 무장·중립 해제를 지나도록 0.1초(20틱) 먼저 진행한다.
        app.advance(0.1)
        app.on_key_press("w")
        row = sim.tick()
        assert abs(float(row["drv_v"]) - 0.3) < 1e-6

        app.on_key_release("w")
        for _ in range(80):  # 0.4초 진행
            row = sim.tick()
        assert float(row["drv_v"]) == 0.0
    finally:
        plt.close(app.fig)
        sim.close()


def test_speed_keys() -> None:
    sim, app = _make_app()
    try:
        assert app.speed == 1.0
        app.on_key_press("]")
        assert app.speed == 2.0
        app.on_key_press("[")
        app.on_key_press("[")
        app.on_key_press("[")
        assert app.speed == 0.25
        app.on_key_press("[")
        assert app.speed == 0.25
    finally:
        plt.close(app.fig)
        sim.close()
