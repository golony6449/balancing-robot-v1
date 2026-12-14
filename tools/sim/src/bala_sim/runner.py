"""시뮬레이션 실행 루프(1kHz 물리, 200Hz 제어) 및 CSV 출력."""

from __future__ import annotations

import csv
import math
import random
from pathlib import Path

from bala_sim.native import (
    DRIVE_REASON_NAMES,
    SAFETY_REASON_NAMES,
    Controller,
)
from bala_sim.physics import (
    COUNTS_PER_REV,
    PhysParams,
    PhysState,
    body_linear_accel,
    step,
)
from bala_sim.scenarios import Scenario
from bala_sim.sensors import encoder_counts, imu_sample

CONTROL_DT_S: float = 0.005
SUBSTEPS: int = 5
PHYS_DT_S: float = CONTROL_DT_S / SUBSTEPS
DRIVE_REFRESH_TICKS: int = 10  # 50ms마다 조종 목표 갱신 (데드맨 300ms 방어)

COLUMNS: tuple[str, ...] = (
    "t_ms",
    "mode",
    "tilt",
    "gyro",
    "filt",
    "gx",
    "bat",
    "jitter_max_us",
    "enc_l",
    "enc_r",
    "motor_l",
    "motor_r",
    "drv_v",
    "drv_w",
    "true_pitch",
    "wheel_pos_m",
    "wheel_cps_true",
    "tilt_offset",
    "wheel_cps",
    "allow",
    "safety",
    "drv_reason",
)


def _reason_name(names: tuple[str, ...], idx: int) -> str:
    if 0 <= idx < len(names):
        return names[idx]
    return f"unknown({idx})"


def _active_drive(scenario: Scenario, t_s: float) -> tuple[float, float]:
    v_rps, w_dps = 0.0, 0.0
    for d in scenario.drives:
        if d.t_s <= t_s + 1e-9:
            v_rps, w_dps = d.v_rps, d.w_dps
    return (v_rps, w_dps)


def _active_push_force(scenario: Scenario, t_s: float) -> float:
    total = 0.0
    for p in scenario.pushes:
        if p.t_s <= t_s < p.t_s + p.duration_s:
            total += p.force_n
    return total


def run(
    scenario: Scenario,
    params: PhysParams,
    controller: Controller | None = None,
) -> list[dict[str, float | int | str]]:
    """시나리오를 끝까지 실행하고 200Hz 제어 틱마다 한 행씩 돌려준다."""
    n_ticks = max(1, int(round(scenario.seconds / CONTROL_DT_S)))
    rng = random.Random(scenario.seed)

    own_ctrl = controller is None
    ctrl = Controller() if own_ctrl else controller
    assert ctrl is not None

    rows: list[dict[str, float | int | str]] = []
    try:
        g = scenario.gains
        ctrl.set_pid(g.kp, g.ki, g.kd, g.target_deg, g.vkp, g.vki)

        state = PhysState(
            pitch_rad=math.radians(scenario.tilt0_deg),
            pitch_rate=0.0,
            wheel_rad=0.0,
            wheel_rate=0.0,
        )
        accel = (0.0, 0.0)
        last_sent_drive: tuple[float, float] | None = None

        for k in range(n_ticks):
            t_ms = k * 5
            t_s = t_ms / 1000.0
            now_us = k * 5000

            # 시작: 첫 틱만 요청 해제 상태로 무장(armed=true), 둘째 틱부터 밸런싱 허용.
            if k == 0:
                ctrl.set_request(False)
            elif k == 1:
                ctrl.set_request(True)

            cur_drive = _active_drive(scenario, t_s)
            if k == 0 or (k % DRIVE_REFRESH_TICKS == 0) or (cur_drive != last_sent_drive):
                ctrl.send_drive(cur_drive[0], cur_drive[1], t_ms)
                last_sent_drive = cur_drive

            enc = encoder_counts(state)
            ax, ay, az, gx = imu_sample(state, params, accel, scenario.noise, rng)
            tout = ctrl.tick(now_us, ax, ay, az, gx, enc, enc, imu_ok=True)

            rows.append(
                {
                    "t_ms": t_ms,
                    "mode": "N",
                    "tilt": tout.tilt,
                    "gyro": tout.gyro,
                    "filt": tout.filt,
                    "gx": gx,
                    "bat": 100,
                    "jitter_max_us": 5000,
                    "enc_l": tout.enc_l,
                    "enc_r": tout.enc_r,
                    "motor_l": tout.motor_l,
                    "motor_r": tout.motor_r,
                    "drv_v": tout.drv_v,
                    "drv_w": tout.drv_w,
                    "true_pitch": math.degrees(state.pitch_rad),
                    "wheel_pos_m": state.wheel_rad * params.wheel_radius_m,
                    "wheel_cps_true": (state.wheel_rate / (2.0 * math.pi)) * COUNTS_PER_REV,
                    "tilt_offset": tout.tilt_offset,
                    "wheel_cps": tout.wheel_cps,
                    "allow": tout.allow,
                    "safety": _reason_name(SAFETY_REASON_NAMES, tout.safety_reason),
                    "drv_reason": _reason_name(DRIVE_REASON_NAMES, tout.drv_reason),
                }
            )

            # 다음 제어 틱까지 1ms 물리 5스텝 진행
            for sub in range(SUBSTEPS):
                sub_t_s = t_s + (sub + 0.5) * PHYS_DT_S
                push_f = _active_push_force(scenario, sub_t_s)
                prev_sub = state
                state = step(state, params, tout.motor_l, PHYS_DT_S, push_f)
                if sub == SUBSTEPS - 1:
                    accel = body_linear_accel(state, params, prev_sub, PHYS_DT_S)
    finally:
        if own_ctrl:
            ctrl.close()

    return rows


def write_csv(rows: list[dict[str, float | int | str]], path: Path) -> None:
    """시뮬레이션 행 목록을 COLUMNS 순서의 CSV로 저장한다."""
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(COLUMNS))
        writer.writeheader()
        writer.writerows(rows)
