"""시뮬레이션 실행 루프(1kHz 물리, 200Hz 제어) 및 CSV 출력."""

from __future__ import annotations

import csv
from pathlib import Path

from bala_sim.native import Controller
from bala_sim.physics import PhysParams
from bala_sim.scenarios import Scenario
from bala_sim.simulation import (
    COLUMNS,
    CONTROL_DT_S,
    DRIVE_REFRESH_TICKS,
    PHYS_DT_S,
    SUBSTEPS,
    Simulation,
)

__all__ = [
    "COLUMNS",
    "CONTROL_DT_S",
    "DRIVE_REFRESH_TICKS",
    "PHYS_DT_S",
    "SUBSTEPS",
    "run",
    "write_csv",
]


def _active_drive(scenario: Scenario, t_s: float) -> tuple[float, float]:
    v_rps, w_dps = 0.0, 0.0
    for d in scenario.drives:
        if d.t_s <= t_s + 1e-9:
            v_rps, w_dps = d.v_rps, d.w_dps
    return (v_rps, w_dps)


def run(
    scenario: Scenario,
    params: PhysParams,
    controller: Controller | None = None,
) -> list[dict[str, float | int | str]]:
    """시나리오를 끝까지 실행하고 200Hz 제어 틱마다 한 행씩 돌려준다."""
    n_ticks = max(1, int(round(scenario.seconds / CONTROL_DT_S)))
    pushes = sorted(scenario.pushes, key=lambda p: p.t_s)
    push_idx = 0

    rows: list[dict[str, float | int | str]] = []
    with Simulation(
        params=params,
        gains=scenario.gains,
        noise=scenario.noise,
        seed=scenario.seed,
        tilt0_deg=scenario.tilt0_deg,
        controller=controller,
    ) as sim:
        for _ in range(n_ticks):
            t_s = sim.t_ms / 1000.0
            sim.set_drive(*_active_drive(scenario, t_s))
            while push_idx < len(pushes) and pushes[push_idx].t_s <= t_s + 1e-9:
                p = pushes[push_idx]
                sim.push(p.force_n, p.duration_s)
                push_idx += 1
            rows.append(sim.tick())

    return rows


def write_csv(rows: list[dict[str, float | int | str]], path: Path) -> None:
    """시뮬레이션 행 목록을 COLUMNS 순서의 CSV로 저장한다."""
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(COLUMNS))
        writer.writeheader()
        writer.writerows(rows)
