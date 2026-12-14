"""IMU 및 엔코더 센서 모델 단위 테스트."""

from __future__ import annotations

import math
import random

from bala_sim.physics import PhysState, load_params
from bala_sim.sensors import NoiseConfig, encoder_counts, imu_sample


def test_static_forward_tilt_matches_tilt_formula() -> None:
    p = load_params()
    p_no_offset = type(p)(**{**p.__dict__, "mount_offset_deg": 0.0})
    st = PhysState(pitch_rad=math.radians(5.0), pitch_rate=0.0, wheel_rad=0.0, wheel_rate=0.0)
    rng = random.Random(0)
    _ax, ay, az, _gx = imu_sample(st, p_no_offset, (0.0, 0.0), NoiseConfig(), rng)
    tilt_deg = math.degrees(math.atan2(-ay, az))
    assert abs(tilt_deg - 5.0) < 0.01


def test_forward_rotation_gives_negative_gx() -> None:
    p = load_params()
    st = PhysState(pitch_rad=0.0, pitch_rate=math.radians(30.0), wheel_rad=0.0, wheel_rate=0.0)
    rng = random.Random(0)
    _ax, _ay, _az, gx = imu_sample(st, p, (0.0, 0.0), NoiseConfig(), rng)
    assert gx < 0.0
    assert abs(gx + 30.0) < 1e-6


def test_encoder_forward_one_rev_is_380() -> None:
    st = PhysState(pitch_rad=0.0, pitch_rate=0.0, wheel_rad=2.0 * math.pi, wheel_rate=0.0)
    assert encoder_counts(st) == 380
