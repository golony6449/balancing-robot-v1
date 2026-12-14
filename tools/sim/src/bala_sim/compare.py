"""실측 텔레메트리 CSV(집필노트 하이라이트·홈서버 대시보드) 로더."""

from __future__ import annotations

import csv
from dataclasses import dataclass
from pathlib import Path

from bala_sim.scenarios import Gains

_COLUMN_ALIASES: dict[str, str] = {
    "tMs": "t_ms",
    "recvTs": "recv_ts",
    "jitterMaxUs": "jitter_max_us",
    "encL": "enc_l",
    "encR": "enc_r",
    "motorL": "motor_l",
    "motorR": "motor_r",
    "drvV": "drv_v",
    "drvW": "drv_w",
    "targetDeg": "target_deg",
    "wheelCps": "wheel_cps",
    "tiltOffset": "tilt_offset",
}

_META_COLUMNS: set[str] = {"t_ms", "segment", "part", "id", "recv_ts", "mode"}
_GAIN_KEYS: tuple[str, ...] = ("kp", "ki", "kd", "target_deg", "vkp", "vki")


class UnknownSegment(ValueError):
    """요청한 구간 이름이 CSV에 없을 때 발생한다."""

    def __init__(self, segment: str, available: list[str]) -> None:
        self.segment = segment
        self.available = available
        if available:
            avail_text = ", ".join(available)
            msg = f"없는 구간입니다: {segment} (사용 가능: {avail_text})"
        else:
            msg = f"없는 구간입니다: {segment} (구간 열이 비어 있거나 없습니다)"
        super().__init__(msg)


@dataclass(frozen=True)
class MeasuredRun:
    """실측 CSV에서 읽어 온 시계열과(있으면) 계수."""

    t_s: list[float]
    columns: dict[str, list[float | None]]
    gains: Gains | None


def _parse_float(raw: str | None) -> float | None:
    if raw is None:
        return None
    text = raw.strip()
    if not text:
        return None
    try:
        return float(text)
    except ValueError:
        return None


def load_measured(path: Path, segment: str | None = None) -> MeasuredRun:
    """열 이름으로 실측 CSV를 읽고 구간 시작을 0초로 맞춘다."""
    with path.open("r", encoding="utf-8", newline="") as f:
        reader = csv.DictReader(f)
        if reader.fieldnames is None:
            raise ValueError(f"CSV 헤더가 비어 있습니다: {path}")

        canonical_names = [_COLUMN_ALIASES.get(name, name) for name in reader.fieldnames]
        if "t_ms" not in canonical_names:
            raise ValueError(f"CSV에 t_ms 열이 없습니다: {path}")

        raw_rows: list[dict[str, str | None]] = []
        for row in reader:
            mapped: dict[str, str | None] = {}
            for orig_name, canon_name in zip(reader.fieldnames, canonical_names, strict=True):
                mapped[canon_name] = row.get(orig_name)
            raw_rows.append(mapped)

    seg_col = "segment" if "segment" in canonical_names else ("part" if "part" in canonical_names else None)
    if segment is not None:
        if seg_col is None:
            raise UnknownSegment(segment, [])
        available = list(
            dict.fromkeys(
                (r.get(seg_col) or "").strip()
                for r in raw_rows
                if (r.get(seg_col) or "").strip()
            )
        )
        if segment not in available:
            raise UnknownSegment(segment, available)
        raw_rows = [r for r in raw_rows if (r.get(seg_col) or "").strip() == segment]

    if not raw_rows:
        return MeasuredRun(t_s=[], columns={}, gains=None)

    value_cols = [c for c in canonical_names if c not in _META_COLUMNS]
    t_ms_vals: list[float] = []
    columns: dict[str, list[float | None]] = {c: [] for c in value_cols}

    for r in raw_rows:
        t_val = _parse_float(r.get("t_ms"))
        if t_val is None:
            continue
        t_ms_vals.append(t_val)
        for c in value_cols:
            columns[c].append(_parse_float(r.get(c)))

    if not t_ms_vals:
        return MeasuredRun(t_s=[], columns={}, gains=None)

    t0 = t_ms_vals[0]
    t_s = [(t - t0) / 1000.0 for t in t_ms_vals]

    gains: Gains | None = None
    if all(k in columns and len(columns[k]) > 0 and columns[k][0] is not None for k in _GAIN_KEYS):
        gains = Gains(
            kp=float(columns["kp"][0]),  # type: ignore[arg-type]
            ki=float(columns["ki"][0]),  # type: ignore[arg-type]
            kd=float(columns["kd"][0]),  # type: ignore[arg-type]
            target_deg=float(columns["target_deg"][0]),  # type: ignore[arg-type]
            vkp=float(columns["vkp"][0]),  # type: ignore[arg-type]
            vki=float(columns["vki"][0]),  # type: ignore[arg-type]
        )

    return MeasuredRun(t_s=t_s, columns=columns, gains=gains)
