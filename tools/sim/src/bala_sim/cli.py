"""bala-sim 명령줄 진입점."""

from __future__ import annotations

import argparse
import json
import sys
from dataclasses import asdict, replace
from datetime import datetime
from pathlib import Path

from bala_sim.compare import MeasuredRun, UnknownSegment, load_measured
from bala_sim.live import main_live
from bala_sim.native import SIM_DIR, CompilerNotFound
from bala_sim.physics import load_params
from bala_sim.plot import plot_run
from bala_sim.runner import run, write_csv
from bala_sim.scenarios import NAMED, DriveStep, Gains, Push, Scenario
from bala_sim.sensors import NoiseConfig


def _parse_push(spec: str) -> Push:
    parts = spec.split(":")
    if len(parts) not in (2, 3):
        raise ValueError(f"--push 형식은 시각:힘[:지속시간]입니다: {spec}")
    t_s = float(parts[0])
    force_n = float(parts[1])
    duration_s = float(parts[2]) if len(parts) == 3 else 0.1
    return Push(t_s=t_s, force_n=force_n, duration_s=duration_s)


def _parse_drive(spec: str) -> DriveStep:
    parts = spec.split(":")
    if len(parts) not in (2, 3):
        raise ValueError(f"--drive 형식은 시각:속도[:회전]입니다: {spec}")
    t_s = float(parts[0])
    v_rps = float(parts[1])
    w_dps = float(parts[2]) if len(parts) == 3 else 0.0
    return DriveStep(t_s=t_s, v_rps=v_rps, w_dps=w_dps)


def _build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="bala-sim",
        description="Bala2 Fire 실제 펌웨어 제어 코드를 PC 물리 모델로 시뮬레이션합니다.",
    )
    parser.add_argument(
        "scenario",
        nargs="?",
        default="stand",
        choices=list(NAMED.keys()),
        help="실행할 기본 시나리오 (기본: stand)",
    )
    parser.add_argument("--seconds", type=float, default=None, help="시뮬레이션 길이(초)")
    parser.add_argument("--kp", type=float, default=None, help="각도 비례 게인")
    parser.add_argument("--ki", type=float, default=None, help="각도 적분 게인")
    parser.add_argument("--kd", type=float, default=None, help="각도 미분 게인")
    parser.add_argument("--target-deg", type=float, default=None, help="목표 기울기(도)")
    parser.add_argument("--vkp", type=float, default=None, help="속도 비례 게인")
    parser.add_argument("--vki", type=float, default=None, help="위치 적분 게인")
    parser.add_argument(
        "--push",
        action="append",
        default=None,
        metavar="T:N[:D]",
        help="밀기 외란 추가(시각초:힘N[:지속초], 여러 번 지정 가능)",
    )
    parser.add_argument(
        "--drive",
        action="append",
        default=None,
        metavar="T:V[:W]",
        help="조종 목표 계단 추가(시각초:속도rps[:회전dps], 여러 번 지정 가능)",
    )
    parser.add_argument("--tilt0", type=float, default=None, help="초기 몸체 기울기(도)")
    parser.add_argument("--noise", action="store_true", help="센서 오프셋·잡음 활성화")
    parser.add_argument("--seed", type=int, default=None, help="난수 시드")
    parser.add_argument("--params", type=Path, default=None, help="물리 파라미터 JSON 경로")
    parser.add_argument("--compare", type=Path, default=None, help="겹쳐 볼 실측 CSV 경로")
    parser.add_argument("--segment", type=str, default=None, help="실측 CSV에서 고를 구간 이름")
    parser.add_argument(
        "--out",
        type=Path,
        default=SIM_DIR / "runs",
        help="결과 CSV·PNG 저장 폴더 (기본: tools/sim/runs)",
    )
    parser.add_argument("--no-show", action="store_true", help="그래프 창을 띄우지 않음")
    parser.add_argument("--live", action="store_true", help="실시간 시뮬레이터 놀이터 창 실행")
    return parser


def _resolve_gains(base: Gains, measured: MeasuredRun | None, args: argparse.Namespace) -> Gains:
    g = measured.gains if (measured is not None and measured.gains is not None) else base
    return Gains(
        kp=args.kp if args.kp is not None else g.kp,
        ki=args.ki if args.ki is not None else g.ki,
        kd=args.kd if args.kd is not None else g.kd,
        target_deg=args.target_deg if args.target_deg is not None else g.target_deg,
        vkp=args.vkp if args.vkp is not None else g.vkp,
        vki=args.vki if args.vki is not None else g.vki,
    )


def _unique_stem(out_dir: Path, scenario_name: str) -> str:
    stamp = datetime.now().strftime("%Y%m%d-%H%M%S")
    base = f"{stamp}-{scenario_name}"
    if not (out_dir / f"{base}.csv").exists():
        return base
    for idx in range(1, 1000):
        cand = f"{base}-{idx:02d}"
        if not (out_dir / f"{cand}.csv").exists():
            return cand
    return base


def main(argv: list[str] | None = None) -> int:
    """CLI를 실행하고 종료 코드를 돌려준다."""
    parser = _build_parser()
    args = parser.parse_args(argv)

    try:
        if args.live:
            live_gains = _resolve_gains(Gains(), None, args)
            live_seed = args.seed if args.seed is not None else 0
            return main_live(args.params, live_gains, args.noise, live_seed)

        measured: MeasuredRun | None = None
        if args.compare is not None:
            measured = load_measured(args.compare, segment=args.segment)

        base_sc = NAMED[args.scenario]
        gains = _resolve_gains(base_sc.gains, measured, args)

        pushes = [_parse_push(s) for s in args.push] if args.push is not None else list(base_sc.pushes)
        drives = [_parse_drive(s) for s in args.drive] if args.drive is not None else list(base_sc.drives)
        noise = NoiseConfig.default_noisy() if args.noise else base_sc.noise

        scenario: Scenario = replace(
            base_sc,
            seconds=args.seconds if args.seconds is not None else base_sc.seconds,
            gains=gains,
            pushes=pushes,
            drives=drives,
            tilt0_deg=args.tilt0 if args.tilt0 is not None else base_sc.tilt0_deg,
            noise=noise,
            seed=args.seed if args.seed is not None else base_sc.seed,
        )

        params = load_params(args.params)
        rows = run(scenario, params)

        out_dir: Path = args.out
        out_dir.mkdir(parents=True, exist_ok=True)
        stem = _unique_stem(out_dir, scenario.name)
        csv_path = out_dir / f"{stem}.csv"
        png_path = out_dir / f"{stem}.png"
        meta_path = out_dir / f"{stem}.json"

        write_csv(rows, csv_path)
        meta_path.write_text(
            json.dumps(
                {
                    "scenario": scenario.name,
                    "seconds": scenario.seconds,
                    "gains": asdict(scenario.gains),
                    "tilt0_deg": scenario.tilt0_deg,
                    "seed": scenario.seed,
                    "compare": str(args.compare) if args.compare is not None else None,
                    "segment": args.segment,
                },
                ensure_ascii=False,
                indent=2,
            ),
            encoding="utf-8",
        )
        plot_run(rows, measured, png_path, show=not args.no_show)

        print(f"CSV 저장 완료: {csv_path}")
        print(f"그래프 저장 완료: {png_path}")
        return 0
    except (CompilerNotFound, UnknownSegment, FileNotFoundError, ValueError) as exc:
        print(f"오류: {exc}", file=sys.stderr)
        return 2
