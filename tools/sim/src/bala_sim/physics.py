"""바퀴 달린 거꾸로 선 진자(2자유도 앞뒤 평면) 물리 모델.

좌표 및 부호 규약(모두 SI 단위, 앞 = +):
  - pitch_rad (θ): 수직 위를 0으로 두고 앞으로 기울면 +, 뒤로 기울면 - [rad]
  - wheel_rad (φ): 바닥 기준 바퀴 회전각, 앞으로 굴러가면 + [rad]
  - 바퀴 축 수평 위치: x = r * φ [m]
  - 모터 보드 명령 board_cmd: [-1023, 1023], +명령은 바퀴를 뒤(-)로 돌린다.

라그랑주 운동방정식:
  M11 = (m_w + m_b) * r^2 + I_w
  M12(θ) = m_b * r * l * cos(θ)
  M22 = I_b + m_b * l^2

  M11 * φ'' + M12(θ) * θ'' = τ_m + F_push * r + m_b * r * l * sin(θ) * (θ')^2
  M12(θ) * φ'' + M22 * θ'' = -τ_m + F_push * l * cos(θ) + m_b * g * l * sin(θ)

여기서:
  - m_b: 몸체 질량 [kg], l: 바퀴 축에서 몸체 무게중심까지 높이 [m]
  - I_b: 무게중심 기준 몸체 관성모멘트 [kg*m^2]
  - m_w, I_w: 양쪽 바퀴 2개 합산 질량 [kg]과 회전 관성모멘트 [kg*m^2], r: 바퀴 반지름 [m]
  - τ_m: 모터가 바퀴에 가하는 앞(+) 방향 토크 [N*m] (몸체에는 반작용 -τ_m이 걸림)
  - F_push: 무게중심 높이에 앞(+) 방향으로 가해지는 외부 힘 [N]
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass
from pathlib import Path

DEFAULT_PARAMS_PATH: Path = Path(__file__).resolve().parents[2] / "params.json"
COUNTS_PER_REV: float = 380.0
_STICK_REL_RATE_RAD_S: float = 0.05


@dataclass(frozen=True)
class PhysParams:
    """물리 시뮬레이션 파라미터."""

    body_mass_kg: float
    com_height_m: float
    body_inertia_kgm2: float
    wheel_radius_m: float
    wheel_mass_kg: float
    wheel_inertia_kgm2: float
    mount_offset_deg: float
    motor_torque_per_cmd_nm: float
    motor_back_emf_nms: float
    motor_static_friction_nm: float
    floor_angle_deg: float
    gravity: float


@dataclass(frozen=True)
class PhysState:
    """2자유도 물리 상태."""

    pitch_rad: float
    pitch_rate: float
    wheel_rad: float
    wheel_rate: float


def load_params(path: Path | None = None) -> PhysParams:
    """JSON 파일에서 물리 파라미터를 읽는다."""
    target = path if path is not None else DEFAULT_PARAMS_PATH
    raw = json.loads(target.read_text(encoding="utf-8"))

    def val(key: str) -> float:
        entry = raw[key]
        if isinstance(entry, dict):
            return float(entry["value"])
        return float(entry)

    return PhysParams(
        body_mass_kg=val("body_mass_kg"),
        com_height_m=val("com_height_m"),
        body_inertia_kgm2=val("body_inertia_kgm2"),
        wheel_radius_m=val("wheel_radius_m"),
        wheel_mass_kg=val("wheel_mass_kg"),
        wheel_inertia_kgm2=val("wheel_inertia_kgm2"),
        mount_offset_deg=val("mount_offset_deg"),
        motor_torque_per_cmd_nm=val("motor_torque_per_cmd_nm"),
        motor_back_emf_nms=val("motor_back_emf_nms"),
        motor_static_friction_nm=val("motor_static_friction_nm"),
        floor_angle_deg=val("floor_angle_deg"),
        gravity=val("gravity"),
    )


def _motor_torque_nm(p: PhysParams, board_cmd: int, rel_wheel_rate: float) -> float:
    """보드 명령과 바퀴-몸체 상대 각속도에서 모터 토크(앞 방향 +, N*m)를 계산한다."""
    clamped_cmd = max(-1023, min(1023, int(board_cmd)))
    # 실측 부호: 보드 +명령은 바퀴를 뒤(-)로 돌린다.
    tau_drive = -p.motor_torque_per_cmd_nm * float(clamped_cmd)
    tau_f = p.motor_static_friction_nm

    if abs(rel_wheel_rate) <= _STICK_REL_RATE_RAD_S:
        if abs(tau_drive) <= tau_f:
            return 0.0
        sign_d = 1.0 if tau_drive > 0.0 else -1.0
        return tau_drive - tau_f * sign_d - p.motor_back_emf_nms * rel_wheel_rate

    sign_w = 1.0 if rel_wheel_rate > 0.0 else -1.0
    return tau_drive - p.motor_back_emf_nms * rel_wheel_rate - tau_f * sign_w


def _accelerations(
    state: PhysState,
    p: PhysParams,
    board_cmd: int,
    push_force_n: float,
) -> tuple[float, float]:
    """현재 상태에서 (pitch_acc, wheel_acc) [rad/s^2]를 계산한다."""
    theta = state.pitch_rad
    dtheta = state.pitch_rate
    dphi = state.wheel_rate

    cos_t = math.cos(theta)
    sin_t = math.sin(theta)

    m_b = p.body_mass_kg
    l = p.com_height_m
    r = p.wheel_radius_m

    m11 = (p.wheel_mass_kg + m_b) * r * r + p.wheel_inertia_kgm2
    m12 = m_b * r * l * cos_t
    m22 = p.body_inertia_kgm2 + m_b * l * l

    tau_m = _motor_torque_nm(p, board_cmd, dphi - dtheta)

    rhs1 = tau_m + push_force_n * r + m_b * r * l * sin_t * dtheta * dtheta
    rhs2 = -tau_m + push_force_n * l * cos_t + m_b * p.gravity * l * sin_t

    det = m11 * m22 - m12 * m12
    wheel_acc = (rhs1 * m22 - rhs2 * m12) / det
    pitch_acc = (m11 * rhs2 - m12 * rhs1) / det
    return pitch_acc, wheel_acc


def _deriv(
    state: PhysState,
    p: PhysParams,
    board_cmd: int,
    push_force_n: float,
) -> tuple[float, float, float, float]:
    pitch_acc, wheel_acc = _accelerations(state, p, board_cmd, push_force_n)
    return (state.pitch_rate, pitch_acc, state.wheel_rate, wheel_acc)


def step(
    state: PhysState,
    p: PhysParams,
    board_cmd: int,
    dt: float,
    push_force_n: float = 0.0,
) -> PhysState:
    """RK4로 dt [s]만큼 물리를 한 걸음 진행하고 바닥 충돌을 처리한다."""
    if dt <= 0.0:
        return state

    k1 = _deriv(state, p, board_cmd, push_force_n)
    s2 = PhysState(
        state.pitch_rad + 0.5 * dt * k1[0],
        state.pitch_rate + 0.5 * dt * k1[1],
        state.wheel_rad + 0.5 * dt * k1[2],
        state.wheel_rate + 0.5 * dt * k1[3],
    )
    k2 = _deriv(s2, p, board_cmd, push_force_n)
    s3 = PhysState(
        state.pitch_rad + 0.5 * dt * k2[0],
        state.pitch_rate + 0.5 * dt * k2[1],
        state.wheel_rad + 0.5 * dt * k2[2],
        state.wheel_rate + 0.5 * dt * k2[3],
    )
    k3 = _deriv(s3, p, board_cmd, push_force_n)
    s4 = PhysState(
        state.pitch_rad + dt * k3[0],
        state.pitch_rate + dt * k3[1],
        state.wheel_rad + dt * k3[2],
        state.wheel_rate + dt * k3[3],
    )
    k4 = _deriv(s4, p, board_cmd, push_force_n)

    pitch = state.pitch_rad + (dt / 6.0) * (k1[0] + 2.0 * k2[0] + 2.0 * k3[0] + k4[0])
    pitch_rate = state.pitch_rate + (dt / 6.0) * (k1[1] + 2.0 * k2[1] + 2.0 * k3[1] + k4[1])
    wheel = state.wheel_rad + (dt / 6.0) * (k1[2] + 2.0 * k2[2] + 2.0 * k3[2] + k4[2])
    wheel_rate = state.wheel_rate + (dt / 6.0) * (k1[3] + 2.0 * k2[3] + 2.0 * k3[3] + k4[3])

    floor_rad = math.radians(p.floor_angle_deg)
    if pitch >= floor_rad:
        pitch = floor_rad
        if pitch_rate > 0.0:
            pitch_rate = 0.0
    elif pitch <= -floor_rad:
        pitch = -floor_rad
        if pitch_rate < 0.0:
            pitch_rate = 0.0

    return PhysState(pitch, pitch_rate, wheel, wheel_rate)


def body_linear_accel(
    state: PhysState,
    p: PhysParams,
    prev_state: PhysState,
    dt: float,
) -> tuple[float, float]:
    """IMU 위치(무게중심)의 월드 선가속도 (ax_world, ay_world) [m/s^2]를 구한다."""
    if dt <= 0.0:
        return (0.0, 0.0)
    wheel_acc = (state.wheel_rate - prev_state.wheel_rate) / dt
    pitch_acc = (state.pitch_rate - prev_state.pitch_rate) / dt
    theta = state.pitch_rad
    dtheta = state.pitch_rate
    cos_t = math.cos(theta)
    sin_t = math.sin(theta)
    l = p.com_height_m
    ax_world = p.wheel_radius_m * wheel_acc + l * (pitch_acc * cos_t - dtheta * dtheta * sin_t)
    ay_world = l * (-pitch_acc * sin_t - dtheta * dtheta * cos_t)
    return (ax_world, ay_world)


def free_wheel_speed_cps(
    p: PhysParams,
    board_cmd: int,
    seconds: float = 2.0,
) -> float:
    """바퀴를 공중에 띄운(몸체 고정) 상태에서 정상 속도(엔코더 부호, cps)를 계산한다."""
    dt = 0.001
    steps = max(1, int(round(seconds / dt)))
    omega = 0.0
    inertia = p.wheel_inertia_kgm2
    for _ in range(steps):
        tau = _motor_torque_nm(p, board_cmd, omega)
        alpha = tau / inertia
        next_omega = omega + alpha * dt
        # 정지 마찰 범위에서 0을 가로지르면 멈춘다.
        if omega * next_omega <= 0.0 and abs(board_cmd) * p.motor_torque_per_cmd_nm <= p.motor_static_friction_nm:
            next_omega = 0.0
        omega = next_omega
    return (omega / (2.0 * math.pi)) * COUNTS_PER_REV
