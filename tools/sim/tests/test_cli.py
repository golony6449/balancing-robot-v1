"""CLI 및 출력 파일 생성 테스트."""

from __future__ import annotations

import csv
import json
from pathlib import Path

import pytest

import bala_sim.cli as cli_mod
from bala_sim.cli import main
from bala_sim.runner import COLUMNS

REPO_ROOT = Path(__file__).resolve().parents[3]
SESSION28_CSV = (
    REPO_ROOT / "docs" / "journal" / "data" / "2026-12-12-speed-loop-tuning-session28-highlights.csv"
)


def test_cli_stand_writes_csv_and_png(tmp_path: Path) -> None:
    code = main(["stand", "--seconds", "2", "--no-show", "--out", str(tmp_path)])
    assert code == 0

    csv_files = list(tmp_path.glob("*-stand.csv"))
    png_files = list(tmp_path.glob("*-stand.png"))
    assert len(csv_files) == 1
    assert len(png_files) == 1
    assert png_files[0].stat().st_size > 0

    with csv_files[0].open("r", encoding="utf-8", newline="") as f:
        reader = csv.reader(f)
        header = next(reader)
        rows = list(reader)
    assert tuple(header) == COLUMNS
    assert len(rows) == 400


def test_cli_compare_uses_segment_gains(tmp_path: Path) -> None:
    code = main(
        [
            "stand",
            "--compare",
            str(SESSION28_CSV),
            "--segment",
            "vkp0_runaway",
            "--seconds",
            "1",
            "--no-show",
            "--out",
            str(tmp_path),
        ]
    )
    assert code == 0

    meta_files = list(tmp_path.glob("*-stand.json"))
    assert len(meta_files) == 1
    meta = json.loads(meta_files[0].read_text(encoding="utf-8"))
    assert meta["gains"]["vkp"] == 1.0
    assert meta["gains"]["vki"] == 0.0


def test_unknown_segment_exit_code(tmp_path: Path) -> None:
    code = main(
        [
            "stand",
            "--compare",
            str(SESSION28_CSV),
            "--segment",
            "nope",
            "--seconds",
            "1",
            "--no-show",
            "--out",
            str(tmp_path),
        ]
    )
    assert code == 2


def test_cli_live_calls_main_live(monkeypatch: pytest.MonkeyPatch) -> None:
    captured: dict[str, object] = {}

    def fake_main_live(params_path: Path | None, gains: object, noise: bool, seed: int) -> int:
        captured["params_path"] = params_path
        captured["gains"] = gains
        captured["noise"] = noise
        captured["seed"] = seed
        return 0

    monkeypatch.setattr(cli_mod, "main_live", fake_main_live)
    code = main(["--live", "--vkp", "3"])
    assert code == 0
    assert captured["gains"].vkp == 3.0  # type: ignore[union-attr]
    assert captured["noise"] is False
    assert captured["seed"] == 0
