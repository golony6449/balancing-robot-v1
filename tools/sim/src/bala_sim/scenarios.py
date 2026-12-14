"""시뮬레이션 시나리오 및 게인/외란 데이터 정의."""

from __future__ import annotations

from dataclasses import dataclass, field

from bala_sim.sensors import NoiseConfig


@dataclass(frozen=True)
class Push:
    """무게중심 높이에 가하는 짧은 수평 밀기 외란."""

    t_s: float
    force_n: float
    duration_s: float = 0.1


@dataclass(frozen=True)
class DriveStep:
    """지정 시각에 바뀌는 원격 조종 목표(#drv1)."""

    t_s: float
    v_rps: float
    w_dps: float = 0.0


@dataclass(frozen=True)
class Gains:
    """제어기 6개 계수(기본값은 세션 28 NVS 저장값)."""

    kp: float = 50.0
    ki: float = 1.0
    kd: float = 2.0
    target_deg: float = 2.0
    vkp: float = 5.0
    vki: float = 6.0


@dataclass(frozen=True)
class Scenario:
    """시뮬레이션 실행 조건."""

    name: str
    seconds: float = 10.0
    gains: Gains = field(default_factory=Gains)
    pushes: list[Push] = field(default_factory=list)
    drives: list[DriveStep] = field(default_factory=list)
    tilt0_deg: float = 0.0
    noise: NoiseConfig = field(default_factory=NoiseConfig)
    seed: int = 0


NAMED: dict[str, Scenario] = {
    "stand": Scenario(
        name="stand",
        seconds=10.0,
        gains=Gains(),
    ),
    "push": Scenario(
        name="push",
        seconds=10.0,
        gains=Gains(),
        pushes=[Push(t_s=2.0, force_n=0.35, duration_s=0.1)],
    ),
    "vkp50": Scenario(
        name="vkp50",
        seconds=20.0,
        gains=Gains(kp=50.0, ki=1.0, kd=2.0, target_deg=2.0, vkp=50.0, vki=0.0),
        pushes=[Push(t_s=2.0, force_n=0.15, duration_s=0.1)],
    ),
    "vkp0-push": Scenario(
        name="vkp0-push",
        seconds=10.0,
        gains=Gains(kp=50.0, ki=1.0, kd=2.0, target_deg=2.0, vkp=0.0, vki=0.0),
        pushes=[Push(t_s=2.0, force_n=0.45, duration_s=0.1)],
    ),
    "drive-step": Scenario(
        name="drive-step",
        seconds=10.0,
        gains=Gains(),
        drives=[DriveStep(t_s=2.0, v_rps=0.3, w_dps=0.0)],
    ),
}
