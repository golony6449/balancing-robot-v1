"""한 제어 틱(5ms) 단위로 시뮬레이션을 진행하는 상태 객체."""

from __future__ import annotations

import math
import random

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
from bala_sim.scenarios import Gains
from bala_sim.sensors import NoiseConfig, encoder_counts, imu_sample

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


class Simulation:
    """5ms 제어 틱과 1ms 물리 5스텝을 함께 진행하는 시뮬레이션 상태 객체."""

    def __init__(
        self,
        params: PhysParams,
        gains: Gains | None = None,
        noise: NoiseConfig | None = None,
        seed: int = 0,
        tilt0_deg: float = 0.0,
        controller: Controller | None = None,
    ) -> None:
        self.params = params
        self.gains = gains if gains is not None else Gains()
        self.noise = noise if noise is not None else NoiseConfig()
        self.seed = seed

        self._own_ctrl = controller is None
        self._closed = False
        self._ctrl = Controller() if self._own_ctrl else controller
        assert self._ctrl is not None

        self.t_ms: int = 0
        self.state: PhysState = PhysState(0.0, 0.0, 0.0, 0.0)
        self._tick_idx: int = 0
        self._rng: random.Random = random.Random(self.seed)
        self._accel: tuple[float, float] = (0.0, 0.0)
        self._drive_target: tuple[float, float] = (0.0, 0.0)
        self._last_sent_drive: tuple[float, float] | None = None
        # (시작 시각 s, 종료 시각 s, 힘 N)
        self._pushes: list[tuple[float, float, float]] = []

        try:
            self._apply_gains()
            self._init_runtime(tilt0_deg)
        except Exception:
            self.close()
            raise

    def __enter__(self) -> Simulation:
        return self

    def __exit__(self, *_args: object) -> None:
        self.close()

    def _apply_gains(self) -> None:
        g = self.gains
        self._ctrl.set_pid(g.kp, g.ki, g.kd, g.target_deg, g.vkp, g.vki)

    def _init_runtime(self, tilt0_deg: float) -> None:
        self._tick_idx = 0
        self.t_ms = 0
        self.state = PhysState(
            pitch_rad=math.radians(tilt0_deg),
            pitch_rate=0.0,
            wheel_rad=0.0,
            wheel_rate=0.0,
        )
        self._rng = random.Random(self.seed)
        self._accel = (0.0, 0.0)
        self._drive_target = (0.0, 0.0)
        self._last_sent_drive = None
        self._pushes.clear()

    def _active_push_force(self, t_s: float) -> float:
        total = 0.0
        for start_s, end_s, force_n in self._pushes:
            if start_s <= t_s < end_s:
                total += force_n
        return total

    def set_gains(self, gains: Gains) -> None:
        """제어기 6개 계수를 바꾼다(다음 틱부터 반영)."""
        self.gains = gains
        self._apply_gains()

    def set_drive(self, v_rps: float, w_dps: float) -> None:
        """원격 조종 목표 속도와 회전각속도를 설정한다."""
        self._drive_target = (float(v_rps), float(w_dps))

    def push(self, force_n: float, duration_s: float = 0.1) -> None:
        """현재 시뮬 시각부터 지정한 힘과 지속시간으로 외란을 건다."""
        if duration_s <= 0.0:
            return
        start_s = self.t_ms / 1000.0
        self._pushes.append((start_s, start_s + duration_s, float(force_n)))

    def tick(self) -> dict[str, float | int | str]:
        """한 제어 틱(5ms)과 물리 5스텝을 진행하고 COLUMNS 행을 돌려준다."""
        k = self._tick_idx
        t_ms = k * 5
        t_s = t_ms / 1000.0
        now_us = k * 5000

        # 시작: 첫 틱만 요청 해제 상태로 무장(armed=true), 둘째 틱부터 밸런싱 허용.
        if k == 0:
            self._ctrl.set_request(False)
        elif k == 1:
            self._ctrl.set_request(True)

        cur_drive = self._drive_target
        if k == 0 or (k % DRIVE_REFRESH_TICKS == 0) or (cur_drive != self._last_sent_drive):
            self._ctrl.send_drive(cur_drive[0], cur_drive[1], t_ms)
            self._last_sent_drive = cur_drive

        enc = encoder_counts(self.state)
        ax, ay, az, gx = imu_sample(self.state, self.params, self._accel, self.noise, self._rng)
        tout = self._ctrl.tick(now_us, ax, ay, az, gx, enc, enc, imu_ok=True)

        row: dict[str, float | int | str] = {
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
            "true_pitch": math.degrees(self.state.pitch_rad),
            "wheel_pos_m": self.state.wheel_rad * self.params.wheel_radius_m,
            "wheel_cps_true": (self.state.wheel_rate / (2.0 * math.pi)) * COUNTS_PER_REV,
            "tilt_offset": tout.tilt_offset,
            "wheel_cps": tout.wheel_cps,
            "allow": tout.allow,
            "safety": _reason_name(SAFETY_REASON_NAMES, tout.safety_reason),
            "drv_reason": _reason_name(DRIVE_REASON_NAMES, tout.drv_reason),
        }

        # 다음 제어 틱까지 1ms 물리 5스텝 진행
        state = self.state
        accel = self._accel
        for sub in range(SUBSTEPS):
            sub_t_s = t_s + (sub + 0.5) * PHYS_DT_S
            push_f = self._active_push_force(sub_t_s)
            prev_sub = state
            state = step(state, self.params, tout.motor_l, PHYS_DT_S, push_f)
            if sub == SUBSTEPS - 1:
                accel = body_linear_accel(state, self.params, prev_sub, PHYS_DT_S)

        self.state = state
        self._accel = accel
        self._tick_idx = k + 1
        self.t_ms = self._tick_idx * 5
        next_t_s = self.t_ms / 1000.0
        self._pushes = [p for p in self._pushes if p[1] > next_t_s]
        return row

    def reset(self, tilt0_deg: float = 0.0) -> None:
        """물리 상태·제어기·시작 처리·시각을 0으로 되돌린다."""
        self._ctrl.reset()
        self._apply_gains()
        self._init_runtime(tilt0_deg)

    def close(self) -> None:
        """직접 만든 Controller만 닫는다."""
        if self._own_ctrl and not self._closed:
            self._closed = True
            self._ctrl.close()
