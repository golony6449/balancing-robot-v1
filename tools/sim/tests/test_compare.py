"""실측 CSV 겹쳐 보기 로더 테스트."""

from __future__ import annotations

from pathlib import Path

import pytest

from bala_sim.compare import UnknownSegment, load_measured

REPO_ROOT = Path(__file__).resolve().parents[3]
SESSION28_CSV = (
    REPO_ROOT / "docs" / "journal" / "data" / "2026-12-12-speed-loop-tuning-session28-highlights.csv"
)


def test_load_highlights_segment() -> None:
    m = load_measured(SESSION28_CSV, segment="vkp50_limit_cycle")
    assert len(m.t_s) == 1150
    assert m.t_s[0] == 0.0
    assert m.gains is not None
    assert m.gains.kp == 50.0
    assert m.gains.vkp == 50.0
    assert m.gains.vki == 0.0


def test_load_dashboard_blank_cells(tmp_path: Path) -> None:
    csv_path = tmp_path / "dash.csv"
    csv_path.write_text(
        "id,recv_ts,t_ms,mode,tilt,gyro,filt,gx,bat,jitter_max_us,enc_l,enc_r,motor_l,motor_r,drv_v,drv_w,kp,ki,kd,target_deg,vkp,vki\n"
        "1,2026-12-14T00:00:00Z,1000,N,1.0,1.1,1.05,-0.2,100,5000,10,10,-20,-20,,,,,,\n"
        "2,2026-12-14T00:00:00Z,1020,N,1.2,1.3,1.25,-0.3,100,5000,12,12,-25,-25,0.1,0.0,50,1,2,2,5,6\n",
        encoding="utf-8",
    )
    m = load_measured(csv_path)
    assert len(m.t_s) == 2
    assert m.t_s == [0.0, 0.02]
    assert m.columns["drv_v"][0] is None
    assert m.columns["kp"][0] is None
    assert m.columns["drv_v"][1] == pytest.approx(0.1)
    assert m.gains is None


def test_load_missing_columns(tmp_path: Path) -> None:
    csv_path = tmp_path / "minimal.csv"
    csv_path.write_text(
        "t_ms,filt\n"
        "500,1.25\n"
        "520,1.35\n",
        encoding="utf-8",
    )
    m = load_measured(csv_path)
    assert list(m.columns.keys()) == ["filt"]
    assert m.columns["filt"] == [1.25, 1.35]
    assert m.t_s == [0.0, 0.02]
    assert m.gains is None


def test_unknown_segment_lists_available() -> None:
    with pytest.raises(UnknownSegment) as exc_info:
        load_measured(SESSION28_CSV, segment="nope")
    assert "vkp0_runaway" in exc_info.value.available
    assert "vkp0_runaway" in str(exc_info.value)
