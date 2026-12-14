"""Simulation 클래스 및 runner.run() 회귀 테스트."""

from __future__ import annotations

from dataclasses import replace
from pathlib import Path

from bala_sim.native import Controller, TickOut
from bala_sim.physics import load_params
from bala_sim.runner import run, write_csv
from bala_sim.scenarios import NAMED, Gains
from bala_sim.simulation import Simulation

DATA_DIR = Path(__file__).resolve().parent / "data"


class _SpyController:
    """실제 Controller 호출을 위임하면서 set_pid 인자를 기록하는 래퍼."""

    def __init__(self, inner: Controller) -> None:
        self._inner = inner
        self.pid_history: list[tuple[float, float, float, float, float, float]] = []

    def reset(self) -> None:
        self._inner.reset()

    def set_pid(
        self,
        kp: float,
        ki: float,
        kd: float,
        target_deg: float,
        vkp: float,
        vki: float,
    ) -> None:
        self.pid_history.append((kp, ki, kd, target_deg, vkp, vki))
        self._inner.set_pid(kp, ki, kd, target_deg, vkp, vki)

    def set_request(self, requested: bool) -> None:
        self._inner.set_request(requested)

    def send_drive(self, v_rps: float, w_dps: float, rx_ms: int) -> None:
        self._inner.send_drive(v_rps, w_dps, rx_ms)

    def tick(
        self,
        now_us: int,
        ax: float,
        ay: float,
        az: float,
        gx: float,
        enc_l: int,
        enc_r: int,
        imu_ok: bool = True,
    ) -> TickOut:
        return self._inner.tick(now_us, ax, ay, az, gx, enc_l, enc_r, imu_ok=imu_ok)

    def close(self) -> None:
        self._inner.close()


def test_run_rows_unchanged_stand(tmp_path: Path) -> None:
    p = load_params()
    rows = run(replace(NAMED["stand"], seconds=2.0), p)
    out_csv = tmp_path / "stand.csv"
    write_csv(rows, out_csv)
    expected = (DATA_DIR / "run-stand-2s.csv").read_text(encoding="utf-8")
    assert out_csv.read_text(encoding="utf-8") == expected


def test_run_rows_unchanged_vkp0_push(tmp_path: Path) -> None:
    p = load_params()
    rows = run(replace(NAMED["vkp0-push"], seconds=3.0), p)
    out_csv = tmp_path / "vkp0-push.csv"
    write_csv(rows, out_csv)
    expected = (DATA_DIR / "run-vkp0-push-3s.csv").read_text(encoding="utf-8")
    assert out_csv.read_text(encoding="utf-8") == expected


def test_push_changes_pitch() -> None:
    p = load_params()
    with Simulation(p) as sim:
        for _ in range(200):  # 1초 진행
            sim.tick()
        sim.push(0.35)
        last = None
        for _ in range(40):  # 0.2초 진행
            last = sim.tick()
        assert last is not None
        assert abs(float(last["true_pitch"])) > 1.0


def test_set_gains_next_tick() -> None:
    p = load_params()
    with Controller() as real_ctrl:
        spy = _SpyController(real_ctrl)
        with Simulation(p, gains=Gains(), controller=spy) as sim:
            for _ in range(20):
                sim.tick()
            sim.push(0.35)
            for _ in range(40):
                sim.tick()

            new_gains = Gains(vkp=0.0, vki=0.0)
            sim.set_gains(new_gains)
            row = sim.tick()
            assert spy.pid_history[-1] == (
                new_gains.kp,
                new_gains.ki,
                new_gains.kd,
                new_gains.target_deg,
                0.0,
                0.0,
            )
            # 50Hz 엔코더 틱(최대 4틱) 이후 속도 루프 보정각이 0으로 유지된다.
            rows = [row] + [sim.tick() for _ in range(10)]
            assert rows[-1]["tilt_offset"] == 0.0


def test_reset_restarts_balancing() -> None:
    p = load_params()
    vkp0 = Gains(kp=50.0, ki=1.0, kd=2.0, target_deg=2.0, vkp=0.0, vki=0.0)
    with Simulation(p, gains=vkp0) as sim:
        for _ in range(200):
            sim.tick()
        sim.push(0.45, duration_s=0.1)
        fell = False
        for _ in range(1000):
            row = sim.tick()
            if row["safety"] == "tilt":
                fell = True
                break
        assert fell, "로봇이 tilt 안전 게이트에 걸리지 않았습니다."

        sim.reset()
        assert sim.state.pitch_rad == 0.0
        assert sim.t_ms == 0

        after_rows = [sim.tick() for _ in range(20)]  # 0.1초
        assert any(r["allow"] == 1 for r in after_rows)
