"""IMU(가속도·자이로)와 엔코더 센서 모델."""

from __future__ import annotations

import math
import random
from dataclasses import dataclass

from bala_sim.physics import COUNTS_PER_REV, PhysParams, PhysState


@dataclass(frozen=True)
class NoiseConfig:
    """센서 오프셋·잡음 설정."""

    gyro_bias_dps: float = 0.0
    gyro_noise_dps: float = 0.0
    accel_noise_g: float = 0.0

    @classmethod
    def default_noisy(cls) -> NoiseConfig:
        """--noise 옵션용 작은 기본 잡음."""
        return cls(gyro_bias_dps=0.15, gyro_noise_dps=0.3, accel_noise_g=0.015)


def imu_sample(
    state: PhysState,
    p: PhysParams,
    accel: tuple[float, float],
    noise: NoiseConfig,
    rng: random.Random,
) -> tuple[float, float, float, float]:
    """물리 상태와 선가속도에서 IMU 샘플 (ax, ay, az, gx)를 생성한다.

    축 배치(tilt.cpp 및 imu_reader.h 기준):
      - 똑바로 정지 시 ay = 0, az = +1 G
      - 앞으로 기울면(pitch > 0) ay = -sin(θ), az = cos(θ)
      - 앞으로 회전 시(pitch_rate > 0) gx < 0
    """
    theta_meas = state.pitch_rad + math.radians(p.mount_offset_deg)
    ax_world, ay_world = accel
    fx = ax_world
    fy = ay_world + p.gravity

    cos_t = math.cos(theta_meas)
    sin_t = math.sin(theta_meas)
    g = p.gravity

    ax = 0.0
    ay = (fx * cos_t - fy * sin_t) / g
    az = (fx * sin_t + fy * cos_t) / g
    gx = -math.degrees(state.pitch_rate) + noise.gyro_bias_dps

    if noise.accel_noise_g > 0.0:
        ax += rng.gauss(0.0, noise.accel_noise_g)
        ay += rng.gauss(0.0, noise.accel_noise_g)
        az += rng.gauss(0.0, noise.accel_noise_g)
    if noise.gyro_noise_dps > 0.0:
        gx += rng.gauss(0.0, noise.gyro_noise_dps)

    return (ax, ay, az, gx)


def encoder_counts(state: PhysState, counts_per_rev: int = int(COUNTS_PER_REV)) -> int:
    """바퀴 회전각(앞 +)을 정수 엔코더 카운트로 내린다."""
    return math.floor((state.wheel_rad / (2.0 * math.pi)) * counts_per_rev)
