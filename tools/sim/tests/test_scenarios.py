"""시뮬레이션 실행 루프 및 완료 기준 시나리오 테스트."""

from __future__ import annotations

import math

from bala_sim.physics import load_params
from bala_sim.runner import run
from bala_sim.scenarios import NAMED


def test_stand_default_gains() -> None:
    p = load_params()
    rows = run(NAMED["stand"], p)
    assert len(rows) == 2000
    assert all(row["allow"] == 1 for row in rows[2:])
    after_2s = [row for row in rows if row["t_ms"] >= 2000]
    assert after_2s
    assert all(abs(float(row["true_pitch"])) < 5.0 for row in after_2s)


def test_vkp50_keeps_oscillating() -> None:
    p = load_params()
    rows = run(NAMED["vkp50"], p)
    assert len(rows) == 4000
    last_6s = [float(row["wheel_pos_m"]) for row in rows if row["t_ms"] >= 14000]
    mid_6s = [float(row["wheel_pos_m"]) for row in rows if 8000 <= row["t_ms"] < 14000]
    amp_last = max(last_6s) - min(last_6s)
    amp_mid = max(mid_6s) - min(mid_6s)
    assert amp_last > 0.01
    assert amp_last > amp_mid * 0.5


def test_vkp0_push_runs_away() -> None:
    p = load_params()
    rows = run(NAMED["vkp0-push"], p)
    assert any(
        row["safety"] == "tilt" or abs(float(row["wheel_cps"])) > 1000.0
        for row in rows
    )


def test_drive_step_recorded_but_not_followed_yet() -> None:
    p = load_params()
    stand_rows = run(NAMED["stand"], p)
    drive_rows = run(NAMED["drive-step"], p)
    after_3s_drive = [row for row in drive_rows if row["t_ms"] >= 3000]
    after_3s_stand = [row for row in stand_rows if row["t_ms"] >= 3000]
    assert all(abs(float(row["drv_v"]) - 0.3) < 1e-6 for row in after_3s_drive)
    for d_row, s_row in zip(after_3s_drive, after_3s_stand, strict=True):
        assert abs(float(d_row["wheel_pos_m"]) - float(s_row["wheel_pos_m"])) < 0.05


def test_fallen_robot_keeps_running_without_nan() -> None:
    p = load_params()
    rows = run(NAMED["vkp0-push"], p)
    assert len(rows) == 2000
    skip_str_cols = {"mode", "safety", "drv_reason"}
    for row in rows:
        for key, val in row.items():
            if key in skip_str_cols:
                continue
            assert not math.isnan(float(val)), f"NaN 발생: key={key}, t_ms={row['t_ms']}"
    # 넘어진 뒤(safety=="tilt")에는 allow == 0이어야 한다.
    tilt_rows = [row for row in rows if row["safety"] == "tilt"]
    assert tilt_rows
    assert all(row["allow"] == 0 for row in tilt_rows)
