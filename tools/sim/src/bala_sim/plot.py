"""시뮬레이션 결과 및 실측 비교 그래프 생성."""

from __future__ import annotations

from pathlib import Path
from typing import Sequence

import matplotlib

from bala_sim.compare import MeasuredRun


def _measured_wheel_cps(measured: MeasuredRun) -> tuple[list[float], list[float]] | None:
    cols = measured.columns
    if "wheel_cps" in cols:
        pairs = [
            (t, v)
            for t, v in zip(measured.t_s, cols["wheel_cps"], strict=True)
            if v is not None
        ]
        if pairs:
            return ([p[0] for p in pairs], [p[1] for p in pairs])

    has_l = "enc_l" in cols
    has_r = "enc_r" in cols
    if not has_l and not has_r:
        return None

    enc_series: list[float | None] = []
    for i in range(len(measured.t_s)):
        el = cols["enc_l"][i] if has_l else None
        er = cols["enc_r"][i] if has_r else None
        if el is not None and er is not None:
            enc_series.append(0.5 * (el + er))
        elif el is not None:
            enc_series.append(el)
        elif er is not None:
            enc_series.append(er)
        else:
            enc_series.append(None)

    t_out: list[float] = []
    cps_out: list[float] = []
    prev_t: float | None = None
    prev_enc: float | None = None
    for t, enc in zip(measured.t_s, enc_series, strict=True):
        if enc is None:
            continue
        if prev_t is not None and prev_enc is not None:
            dt = t - prev_t
            if dt > 0.0:
                t_out.append(t)
                cps_out.append((enc - prev_enc) / dt)
        prev_t = t
        prev_enc = enc

    if not t_out:
        return None
    return (t_out, cps_out)


def _xy_valid(t_s: list[float], vals: list[float | None]) -> tuple[list[float], list[float]]:
    xs: list[float] = []
    ys: list[float] = []
    for t, v in zip(t_s, vals, strict=True):
        if v is not None:
            xs.append(t)
            ys.append(v)
    return xs, ys


def plot_run(
    sim_rows: Sequence[dict[str, float | int | str]],
    measured: MeasuredRun | None,
    out_png: Path,
    show: bool,
) -> None:
    """시뮬 결과와(선택) 실측 데이터를 4칸 그래프로 그려 PNG로 저장한다."""
    if not show:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    if not show and matplotlib.get_backend().lower() != "agg":
        plt.switch_backend("Agg")

    plt.rcParams["font.sans-serif"] = ["Malgun Gothic", "NanumGothic", "DejaVu Sans"]
    plt.rcParams["axes.unicode_minus"] = False

    sim_t = [float(r["t_ms"]) / 1000.0 for r in sim_rows]
    sim_filt = [float(r["filt"]) for r in sim_rows]
    sim_true = [float(r["true_pitch"]) for r in sim_rows]
    sim_cps = [float(r["wheel_cps"]) for r in sim_rows]
    sim_mot = [float(r["motor_l"]) for r in sim_rows]
    sim_drv_v = [float(r["drv_v"]) for r in sim_rows]
    sim_tilt_off = [float(r["tilt_offset"]) for r in sim_rows]

    fig, axes = plt.subplots(4, 1, sharex=True, figsize=(11, 9))
    ax_ang, ax_spd, ax_mot, ax_tgt = axes

    # 1. 각도
    ax_ang.plot(sim_t, sim_filt, label="시뮬 filt (°)", linewidth=1.4)
    ax_ang.plot(sim_t, sim_true, label="시뮬 true_pitch (°)", linewidth=1.0, alpha=0.8)
    if measured is not None and "filt" in measured.columns:
        mx, my = _xy_valid(measured.t_s, measured.columns["filt"])
        if mx:
            ax_ang.plot(mx, my, "--", label="실측 filt (°)", linewidth=1.2, alpha=0.85)
    ax_ang.set_ylabel("각도 (°)")
    ax_ang.grid(True, alpha=0.3)
    ax_ang.legend(loc="upper right", fontsize=8)

    # 2. 바퀴 속도
    ax_spd.plot(sim_t, sim_cps, label="시뮬 wheel_cps (cps)", linewidth=1.4)
    if measured is not None:
        m_cps = _measured_wheel_cps(measured)
        if m_cps is not None:
            ax_spd.plot(m_cps[0], m_cps[1], "--", label="실측 enc 차분 (cps)", linewidth=1.1, alpha=0.8)
    ax_spd.set_ylabel("바퀴 속도 (cps)")
    ax_spd.grid(True, alpha=0.3)
    ax_spd.legend(loc="upper right", fontsize=8)

    # 3. 모터 명령
    ax_mot.plot(sim_t, sim_mot, label="시뮬 motor_l", linewidth=1.4)
    if measured is not None and "motor_l" in measured.columns:
        mx, my = _xy_valid(measured.t_s, measured.columns["motor_l"])
        if mx:
            ax_mot.plot(mx, my, "--", label="실측 motor_l", linewidth=1.1, alpha=0.8)
    ax_mot.set_ylabel("모터 명령")
    ax_mot.grid(True, alpha=0.3)
    ax_mot.legend(loc="upper right", fontsize=8)

    # 4. 목표(drv_v, tilt_offset)
    l1 = ax_tgt.plot(sim_t, sim_drv_v, label="drv_v (rev/s)", color="tab:blue", linewidth=1.4)
    ax_tgt.set_ylabel("drv_v (rev/s)")
    ax_tgt.set_xlabel("시간 (s)")
    ax_tgt.grid(True, alpha=0.3)

    ax_tgt_r = ax_tgt.twinx()
    l2 = ax_tgt_r.plot(
        sim_t, sim_tilt_off, label="tilt_offset (°)", color="tab:orange", linewidth=1.2
    )
    ax_tgt_r.set_ylabel("tilt_offset (°)")
    lines = l1 + l2
    labels = [line.get_label() for line in lines]
    ax_tgt.legend(lines, labels, loc="upper right", fontsize=8)

    fig.tight_layout()
    out_png.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_png, dpi=150, bbox_inches="tight")

    if show:
        plt.show()
    else:
        plt.close(fig)
