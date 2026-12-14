"""실시간 시뮬레이터 놀이터(matplotlib 창, 키보드 조종·밀기, 6개 계수 슬라이더)."""

from __future__ import annotations

import math
import time
from collections import deque
from pathlib import Path
from typing import Any

import matplotlib
import matplotlib.pyplot as plt
from matplotlib.patches import Circle
from matplotlib.widgets import Slider

from bala_sim.physics import load_params
from bala_sim.scenarios import Gains
from bala_sim.sensors import NoiseConfig
from bala_sim.simulation import CONTROL_DT_S, Simulation

SPEEDS: tuple[float, ...] = (0.25, 0.5, 1.0, 2.0)
MAX_TICKS_PER_FRAME: int = 40
PUSH_FORCE_N: float = 0.35
PUSH_DURATION_S: float = 0.1
DRIVE_SPEED_RPS: float = 0.3
DRIVE_TURN_DPS: float = 90.0
WINDOW_SECONDS: float = 5.0
TIMER_INTERVAL_MS: int = 30
BODY_HEIGHT_M: float = 0.065  # 실제 몸체 높이 약 6.5cm
ROBOT_VIEW_HALF_W: float = 0.18
ROBOT_CAMERA_MARGIN: float = 0.14

_HISTORY_MAXLEN: int = int(round(WINDOW_SECONDS / CONTROL_DT_S))

_SLIDER_SPECS: tuple[tuple[str, str, float, float], ...] = (
    ("kp", "kp", 0.0, 150.0),
    ("ki", "ki", 0.0, 10.0),
    ("kd", "kd", 0.0, 10.0),
    ("target_deg", "target_deg", -5.0, 5.0),
    ("vkp", "vkp", 0.0, 60.0),
    ("vki", "vki", 0.0, 20.0),
)

_DRIVE_KEY_MAP: dict[str, str] = {
    "w": "fwd",
    "up": "fwd",
    "s": "back",
    "down": "back",
    "a": "left",
    "left": "left",
    "d": "right",
    "right": "right",
}


def _clear_default_keymaps() -> None:
    """matplotlib 기본 단축키(s, f, p, q, l, k 등)가 놀이터 키와 겹치지 않게 끈다."""
    for key in list(plt.rcParams):
        if key.startswith("keymap."):
            plt.rcParams[key] = []


def _compute_drive_target(pressed: set[str]) -> tuple[float, float]:
    v = 0.0
    if "fwd" in pressed and "back" not in pressed:
        v = DRIVE_SPEED_RPS
    elif "back" in pressed and "fwd" not in pressed:
        v = -DRIVE_SPEED_RPS
    w = 0.0
    if "left" in pressed and "right" not in pressed:
        w = DRIVE_TURN_DPS
    elif "right" in pressed and "left" not in pressed:
        w = -DRIVE_TURN_DPS
    return (v, w)


class LiveApp:
    """matplotlib 기반 실시간 밸런싱 로봇 시뮬레이터 놀이터."""

    def __init__(self, sim: Simulation, show: bool = True) -> None:
        if not show and matplotlib.get_backend().lower() != "agg":
            plt.switch_backend("Agg")

        plt.rcParams["font.sans-serif"] = ["Malgun Gothic", "NanumGothic", "DejaVu Sans"]
        plt.rcParams["axes.unicode_minus"] = False
        _clear_default_keymaps()

        self.sim = sim
        self.show = show
        self.paused: bool = False
        self._speed_idx: int = SPEEDS.index(1.0)
        self.speed: float = SPEEDS[self._speed_idx]

        self._time_accum_s: float = 0.0
        self._last_wall_s: float = time.monotonic()
        self._slow: bool = False
        self._cam_x: float = 0.0
        self._pressed_drive: set[str] = set()
        self.last_row: dict[str, float | int | str] | None = None
        self._timer: Any = None

        self._hist_t: deque[float] = deque(maxlen=_HISTORY_MAXLEN)
        self._hist_filt: deque[float] = deque(maxlen=_HISTORY_MAXLEN)
        self._hist_true: deque[float] = deque(maxlen=_HISTORY_MAXLEN)
        self._hist_cps: deque[float] = deque(maxlen=_HISTORY_MAXLEN)
        self._hist_mot: deque[float] = deque(maxlen=_HISTORY_MAXLEN)

        self.fig = plt.figure(figsize=(13.0, 8.5))
        if self.fig.canvas.manager is not None:
            self.fig.canvas.manager.set_window_title("Bala2 시뮬 놀이터")
        self.fig.suptitle("Bala2 시뮬 놀이터", fontsize=13, fontweight="bold", y=0.97)

        # 왼쪽: 옆에서 본 로봇 그림
        self._ax_robot = self.fig.add_axes((0.065, 0.39, 0.39, 0.51))
        self._ax_robot.set_aspect("equal", adjustable="box")
        self._ax_robot.set_xlim(-ROBOT_VIEW_HALF_W, ROBOT_VIEW_HALF_W)
        self._ax_robot.set_ylim(-0.02, 0.13)
        self._ax_robot.set_xlabel("위치 (m)")
        self._ax_robot.set_ylabel("높이 (m)")
        self._ax_robot.set_title("옆에서 본 로봇 (앞 = 오른쪽)")
        self._ax_robot.grid(True, alpha=0.25)

        r = self.sim.params.wheel_radius_m
        com_l = self.sim.params.com_height_m
        (self._floor_line,) = self._ax_robot.plot(
            [-ROBOT_VIEW_HALF_W - 0.1, ROBOT_VIEW_HALF_W + 0.1],
            [0.0, 0.0],
            color="black",
            linewidth=1.8,
        )
        self._wheel_patch = Circle((0.0, r), r, fill=False, edgecolor="tab:blue", linewidth=2.5)
        self._ax_robot.add_patch(self._wheel_patch)
        (self._spoke_line,) = self._ax_robot.plot(
            [0.0, 0.0], [r, r + r], color="tab:cyan", linewidth=1.8
        )
        (self._body_line,) = self._ax_robot.plot(
            [0.0, 0.0],
            [r, r + BODY_HEIGHT_M],
            color="tab:orange",
            linewidth=4.0,
            solid_capstyle="round",
        )
        (self._com_dot,) = self._ax_robot.plot(
            [0.0], [r + com_l], marker="o", color="crimson", markersize=6
        )
        self._fallen_text = self._ax_robot.text(
            0.5,
            0.86,
            "",
            transform=self._ax_robot.transAxes,
            ha="center",
            va="center",
            fontsize=15,
            fontweight="bold",
            color="crimson",
            bbox={"boxstyle": "round,pad=0.35", "facecolor": "mistyrose", "edgecolor": "crimson"},
        )
        self._fallen_text.set_visible(False)

        # 오른쪽: 최근 5초 그래프 3칸
        self._ax_ang = self.fig.add_axes((0.53, 0.75, 0.44, 0.15))
        self._ax_spd = self.fig.add_axes((0.53, 0.57, 0.44, 0.15), sharex=self._ax_ang)
        self._ax_mot = self.fig.add_axes((0.53, 0.39, 0.44, 0.15), sharex=self._ax_ang)

        (self._line_filt,) = self._ax_ang.plot([], [], label="filt (°)", linewidth=1.4)
        (self._line_true,) = self._ax_ang.plot(
            [], [], label="true_pitch (°)", linewidth=1.0, alpha=0.85
        )
        self._ax_ang.set_ylabel("각도 (°)")
        self._ax_ang.grid(True, alpha=0.3)
        self._ax_ang.legend(loc="upper left", fontsize=8)
        plt.setp(self._ax_ang.get_xticklabels(), visible=False)

        (self._line_cps,) = self._ax_spd.plot([], [], label="wheel_cps", color="tab:green", linewidth=1.4)
        self._ax_spd.set_ylabel("바퀴 (cps)")
        self._ax_spd.grid(True, alpha=0.3)
        self._ax_spd.legend(loc="upper left", fontsize=8)
        plt.setp(self._ax_spd.get_xticklabels(), visible=False)

        (self._line_mot,) = self._ax_mot.plot([], [], label="motor_l", color="tab:red", linewidth=1.4)
        self._ax_mot.set_ylabel("모터 명령")
        self._ax_mot.set_xlabel("시간 (s)")
        self._ax_mot.grid(True, alpha=0.3)
        self._ax_mot.legend(loc="upper left", fontsize=8)

        # 아래: 상태 글 + 슬라이더 6개 (2열 x 3행)
        self._status_text = self.fig.text(
            0.05, 0.285, "", fontsize=9.5, va="center", ha="left", linespacing=1.45
        )

        self._sliders: dict[str, Slider] = {}
        positions = (
            (0.11, 0.185),
            (0.11, 0.125),
            (0.11, 0.065),
            (0.58, 0.185),
            (0.58, 0.125),
            (0.58, 0.065),
        )
        for (name, label, vmin, vmax), (sx, sy) in zip(_SLIDER_SPECS, positions, strict=True):
            ax_s = self.fig.add_axes((sx, sy, 0.33, 0.028))
            init_val = float(getattr(self.sim.gains, name))
            slider = Slider(ax_s, label, vmin, vmax, valinit=init_val)
            slider.on_changed(self._on_slider_changed)
            self._sliders[name] = slider

        self.fig.canvas.mpl_connect("key_press_event", self._handle_key_press_event)
        self.fig.canvas.mpl_connect("key_release_event", self._handle_key_release_event)

        self.redraw()

    def _on_slider_changed(self, _val: float) -> None:
        gains = Gains(
            kp=float(self._sliders["kp"].val),
            ki=float(self._sliders["ki"].val),
            kd=float(self._sliders["kd"].val),
            target_deg=float(self._sliders["target_deg"].val),
            vkp=float(self._sliders["vkp"].val),
            vki=float(self._sliders["vki"].val),
        )
        self.sim.set_gains(gains)

    def _handle_key_press_event(self, event: Any) -> None:
        if event.key is not None:
            self.on_key_press(str(event.key))

    def _handle_key_release_event(self, event: Any) -> None:
        if event.key is not None:
            self.on_key_release(str(event.key))

    def _clear_history(self) -> None:
        self._hist_t.clear()
        self._hist_filt.clear()
        self._hist_true.clear()
        self._hist_cps.clear()
        self._hist_mot.clear()

    def _record_row(self, row: dict[str, float | int | str]) -> None:
        self.last_row = row
        self._hist_t.append(float(row["t_ms"]) / 1000.0)
        self._hist_filt.append(float(row["filt"]))
        self._hist_true.append(float(row["true_pitch"]))
        self._hist_cps.append(float(row["wheel_cps"]))
        self._hist_mot.append(float(row["motor_l"]))

    def advance(self, wall_dt_s: float) -> int:
        """실제 경과 시간 * 배속만큼 시뮬 틱을 진행한다(일시정지면 0, 최대 40틱)."""
        if self.paused or wall_dt_s <= 0.0:
            self._slow = False
            return 0

        self._time_accum_s += wall_dt_s * self.speed
        n_ticks = int((self._time_accum_s + 1e-12) / CONTROL_DT_S)
        if n_ticks > MAX_TICKS_PER_FRAME:
            n_ticks = MAX_TICKS_PER_FRAME
            # 밀린 시간을 버려 창이 멈추고 폭주하는 것을 막는다.
            self._time_accum_s = 0.0
            self._slow = True
        else:
            self._time_accum_s = max(0.0, self._time_accum_s - n_ticks * CONTROL_DT_S)
            self._slow = False

        for _ in range(n_ticks):
            self._record_row(self.sim.tick())
        return n_ticks

    def on_key_press(self, key: str) -> None:
        """키 누름 이벤트를 처리한다."""
        k = key.lower()
        if k in _DRIVE_KEY_MAP:
            self._pressed_drive.add(_DRIVE_KEY_MAP[k])
            self.sim.set_drive(*_compute_drive_target(self._pressed_drive))
            return

        if k in (" ", "space"):
            self._pressed_drive.clear()
            self.sim.set_drive(0.0, 0.0)
        elif k == "x":
            self.sim.push(PUSH_FORCE_N, PUSH_DURATION_S)
        elif k == "z":
            self.sim.push(-PUSH_FORCE_N, PUSH_DURATION_S)
        elif k == "p":
            self.paused = not self.paused
            self._time_accum_s = 0.0
            self._last_wall_s = time.monotonic()
            self._slow = False
            self.redraw()
        elif k == "r":
            self.sim.reset()
            self._clear_history()
            self.last_row = None
            self._cam_x = 0.0
            self._pressed_drive.clear()
            self._time_accum_s = 0.0
            self._last_wall_s = time.monotonic()
            self._slow = False
            self.redraw()
        elif k == "[":
            if self._speed_idx > 0:
                self._speed_idx -= 1
                self.speed = SPEEDS[self._speed_idx]
            self.redraw()
        elif k == "]":
            if self._speed_idx < len(SPEEDS) - 1:
                self._speed_idx += 1
                self.speed = SPEEDS[self._speed_idx]
            self.redraw()
        elif k in ("escape", "esc"):
            plt.close(self.fig)

    def on_key_release(self, key: str) -> None:
        """키 뗌 이벤트를 처리한다."""
        logical = _DRIVE_KEY_MAP.get(key.lower())
        if logical is not None and logical in self._pressed_drive:
            self._pressed_drive.discard(logical)
            self.sim.set_drive(*_compute_drive_target(self._pressed_drive))

    def set_slider(self, name: str, value: float) -> None:
        """지정한 이름의 슬라이더 값을 바꾸고 제어기 계수에 반영한다."""
        if name not in self._sliders:
            raise KeyError(f"알 수 없는 슬라이더입니다: {name}")
        self._sliders[name].set_val(float(value))

    def redraw(self) -> None:
        """현재 물리 상태, 최근 5초 그래프, 상태 안내를 다시 그린다."""
        r = self.sim.params.wheel_radius_m
        com_l = self.sim.params.com_height_m
        theta = self.sim.state.pitch_rad
        phi = self.sim.state.wheel_rad
        x = phi * r

        if abs(x - self._cam_x) > ROBOT_CAMERA_MARGIN:
            self._cam_x = x
        xlim_lo = self._cam_x - ROBOT_VIEW_HALF_W
        xlim_hi = self._cam_x + ROBOT_VIEW_HALF_W
        self._ax_robot.set_xlim(xlim_lo, xlim_hi)
        self._floor_line.set_data([xlim_lo - 0.1, xlim_hi + 0.1], [0.0, 0.0])

        self._wheel_patch.center = (x, r)
        self._spoke_line.set_data(
            [x, x + r * math.sin(phi)],
            [r, r + r * math.cos(phi)],
        )
        self._body_line.set_data(
            [x, x + BODY_HEIGHT_M * math.sin(theta)],
            [r, r + BODY_HEIGHT_M * math.cos(theta)],
        )
        self._com_dot.set_data(
            [x + com_l * math.sin(theta)],
            [r + com_l * math.cos(theta)],
        )

        t_arr = list(self._hist_t)
        self._line_filt.set_data(t_arr, list(self._hist_filt))
        self._line_true.set_data(t_arr, list(self._hist_true))
        self._line_cps.set_data(t_arr, list(self._hist_cps))
        self._line_mot.set_data(t_arr, list(self._hist_mot))

        t_now = t_arr[-1] if t_arr else 0.0
        t_min = max(0.0, t_now - WINDOW_SECONDS)
        t_max = max(WINDOW_SECONDS, t_now)
        self._ax_ang.set_xlim(t_min, t_max)
        for ax in (self._ax_ang, self._ax_spd, self._ax_mot):
            ax.relim()
            ax.autoscale_view(scalex=False, scaley=True)

        row = self.last_row
        allow = int(row["allow"]) if row is not None else 0
        safety = str(row["safety"]) if row is not None else "none"
        drv_v = float(row["drv_v"]) if row is not None else 0.0
        drv_w = float(row["drv_w"]) if row is not None else 0.0

        state_label = "일시정지" if self.paused else "실행 중"
        slow_label = " [느림]" if self._slow else ""
        line1 = (
            f"시각: {self.sim.t_ms / 1000.0:.2f}s | 배속: {self.speed:g}x | "
            f"상태: {state_label}{slow_label} | 게이트: allow={allow} ({safety})"
        )
        line2 = (
            f"조종 목표: drv_v={drv_v:+.2f} rev/s, drv_w={drv_w:+.0f} deg/s "
            "(SCRUM-440 전이라 텔레메트리 값만 보이며 로봇은 따라가지 않음)"
        )
        line3 = (
            "키: W/S/A/D·방향키 조종(누르는 동안), Space=조종0 | "
            "X=앞으로 밀기, Z=뒤로 밀기(0.35N) | P=일시정지, R=다시 세우기, [/]=배속, Esc=닫기"
        )
        self._status_text.set_text(f"{line1}\n{line2}\n{line3}")

        if safety == "tilt":
            self._fallen_text.set_text("넘어짐 — R로 다시 세우기")
            self._fallen_text.set_visible(True)
        else:
            self._fallen_text.set_visible(False)

        self.fig.canvas.draw_idle()

    def _on_timer(self) -> None:
        now = time.monotonic()
        wall_dt = now - self._last_wall_s
        self._last_wall_s = now
        if self.paused:
            return
        if self.advance(wall_dt) > 0:
            self.redraw()

    def run(self) -> None:
        """창 타이머를 시작하고 matplotlib 이벤트 루프를 실행한다."""
        self._last_wall_s = time.monotonic()
        timer = self.fig.canvas.new_timer(interval=TIMER_INTERVAL_MS)
        timer.add_callback(self._on_timer)
        self._timer = timer
        timer.start()
        try:
            plt.show()
        finally:
            timer.stop()


def main_live(
    params_path: Path | None,
    gains: Gains,
    noise: bool,
    seed: int,
) -> int:
    """실시간 놀이터 창을 띄워 실행하고 종료 코드를 돌려준다."""
    params = load_params(params_path)
    noise_cfg = NoiseConfig.default_noisy() if noise else NoiseConfig()
    with Simulation(params=params, gains=gains, noise=noise_cfg, seed=seed) as sim:
        app = LiveApp(sim, show=True)
        app.run()
    return 0
