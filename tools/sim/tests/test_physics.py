"""바퀴 달린 거꾸로 선 진자 물리 모델 단위 테스트."""

from __future__ import annotations

import math

from bala_sim.physics import (
    PhysState,
    free_wheel_speed_cps,
    load_params,
    step,
)


def test_falls_forward_without_control() -> None:
    p = load_params()
    st = PhysState(pitch_rad=math.radians(1.0), pitch_rate=0.0, wheel_rad=0.0, wheel_rate=0.0)
    dt = 0.001
    for _ in range(1000):
        st = step(st, p, board_cmd=0, dt=dt)
    assert math.degrees(st.pitch_rad) > 10.0


def test_upright_zero_cmd_stays_still() -> None:
    p = load_params()
    st = PhysState(pitch_rad=0.0, pitch_rate=0.0, wheel_rad=0.0, wheel_rate=0.0)
    dt = 0.001
    for _ in range(1000):
        st = step(st, p, board_cmd=0, dt=dt)
    assert abs(st.pitch_rad) < 1e-6
    assert abs(st.wheel_rad) < 1e-6


def test_free_wheel_cmd150_about_350cps() -> None:
    p = load_params()
    cps = free_wheel_speed_cps(p, board_cmd=150)
    # 보드 +명령은 바퀴를 뒤로 돌리므로 엔코더 속도 부호는 음수(-350 ± 20%)
    assert -420.0 <= cps <= -280.0


def test_deadzone_cmd100_does_not_turn() -> None:
    p = load_params()
    cps = free_wheel_speed_cps(p, board_cmd=100)
    assert abs(cps) <= 5.0


def test_positive_cmd_rolls_wheels_backward() -> None:
    p = load_params()
    st = PhysState(pitch_rad=0.0, pitch_rate=0.0, wheel_rad=0.0, wheel_rate=0.0)
    dt = 0.001
    for _ in range(100):
        st = step(st, p, board_cmd=300, dt=dt)
    assert st.wheel_rate < 0.0


def test_halving_dt_gives_same_fall() -> None:
    p = load_params()
    st1 = PhysState(pitch_rad=math.radians(2.0), pitch_rate=0.0, wheel_rad=0.0, wheel_rate=0.0)
    for _ in range(500):
        st1 = step(st1, p, board_cmd=0, dt=0.001)

    st2 = PhysState(pitch_rad=math.radians(2.0), pitch_rate=0.0, wheel_rad=0.0, wheel_rate=0.0)
    for _ in range(1000):
        st2 = step(st2, p, board_cmd=0, dt=0.0005)

    diff_deg = abs(math.degrees(st1.pitch_rad - st2.pitch_rad))
    assert diff_deg < 0.5
