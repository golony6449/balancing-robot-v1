"""serial-plot 명령줄 진입점."""

from __future__ import annotations

import argparse
import sys
from datetime import datetime
from pathlib import Path
from typing import NoReturn

import matplotlib
import serial

from .buffer import SeriesBuffer
from .logfile import LogWriter
from .parse import parse_line
from .plot import parse_panels, render
from .sources import SerialSource, replay_records


class _KoreanArgumentParser(argparse.ArgumentParser):
    """argparse 기본 오류 문구를 한국어로 바꾼다."""

    def error(self, message: str) -> NoReturn:
        self.print_usage(sys.stderr)
        self.exit(2, f"{self.prog}: 오류: {message}\n")


def _build_parser() -> argparse.ArgumentParser:
    parser = _KoreanArgumentParser(
        prog="serial-plot",
        description="밸런싱 로봇이 시리얼로 보내는 값을 PC에서 실시간 그래프로 봅니다.",
        add_help=False,
    )
    parser.add_argument(
        "-h", "--help", action="help", help="이 도움말을 보여 주고 끝냅니다"
    )
    parser.add_argument(
        "--port", help="시리얼 포트(예: COM4). --replay와 둘 중 하나만 씁니다"
    )
    parser.add_argument("--baud", type=int, default=115200, help="보율(기본 115200)")
    parser.add_argument(
        "--reset",
        action="store_true",
        help="포트를 연 뒤 RTS를 0.1초 올렸다 내려 보드를 리셋합니다",
    )
    parser.add_argument("--replay", type=Path, help="기록 파일을 재생합니다")
    parser.add_argument(
        "--panels",
        default="tilt",
        help="';'로 패널을, ','로 한 패널에 겹칠 키를 나눕니다(기본 tilt)",
    )
    parser.add_argument(
        "--window", type=float, default=10.0, help="실시간 화면에 보일 최근 초(기본 10)"
    )
    parser.add_argument(
        "--log-dir", type=Path, default=Path("logs"), help="실시간 기록 폴더(기본 logs)"
    )
    parser.add_argument(
        "--png", type=Path, help="재생 결과를 PNG로 저장하고 끝냅니다(--replay와 함께)"
    )
    parser._optionals.title = "옵션"
    return parser


def _set_korean_font() -> None:
    """기본 글꼴에 한글이 없으면 설치된 한글 글꼴을 고른다."""
    from matplotlib import font_manager, rcParams

    installed = {font.name for font in font_manager.fontManager.ttflist}
    for name in ("Malgun Gothic", "AppleGothic", "NanumGothic", "Noto Sans CJK KR"):
        if name in installed:
            rcParams["font.family"] = [name, "DejaVu Sans"]
            rcParams["axes.unicode_minus"] = False
            return


def _load_replay(path: Path) -> SeriesBuffer:
    buffer = SeriesBuffer(window_s=None)
    for t_s, line in replay_records(path):
        record = parse_line(line)
        if record is not None:
            buffer.add(t_s, record)
    return buffer


def _run_replay(path: Path, panels: list[list[str]], png: Path | None) -> int:
    try:
        buffer = _load_replay(path)
    except (OSError, ValueError) as exc:
        print(f"기록 파일을 읽지 못했습니다: {path}\n{exc}", file=sys.stderr)
        return 1

    if png is None:
        import matplotlib.pyplot as plt

        fig = plt.figure()
        render(buffer, panels, fig=fig)
        plt.show()
        return 0

    # 창을 띄우지 않고 PNG만 만든다.
    matplotlib.use("Agg")
    fig = render(buffer, panels)
    png.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(png)
    return 0


def _run_serial(args: argparse.Namespace, panels: list[list[str]]) -> int:
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation

    start = datetime.now().astimezone()
    log_path = args.log_dir / f"{start:%Y%m%d-%H%M%S}.log"
    header = (
        f"serial-plot port={args.port} baud={args.baud} "
        f"start={start.isoformat(timespec='seconds')}"
    )
    writer = LogWriter(log_path, header)
    buffer = SeriesBuffer(window_s=args.window)
    source = SerialSource(args.port, args.baud, writer, args.reset)
    try:
        source.start()
    except serial.SerialException as exc:
        writer.close()
        print(f"시리얼 포트를 열지 못했습니다: {args.port}\n{exc}", file=sys.stderr)
        return 1

    print(f"기록 파일: {log_path}")

    fig = plt.figure()
    render(buffer, panels, fig=fig)

    def update(_frame: int) -> None:
        for t_s, line in source.drain():
            record = parse_line(line)
            if record is not None:
                buffer.add(t_s, record)
        render(buffer, panels, fig=fig)

    _animation = FuncAnimation(fig, update, interval=100)
    try:
        plt.show()
    finally:
        source.stop()
    return 0


def main(argv: list[str] | None = None) -> int:
    parser = _build_parser()
    args = parser.parse_args(argv)

    if (args.port is None) == (args.replay is None):
        parser.error("--port와 --replay 중 하나만 지정해 주세요.")
    if args.png is not None and args.replay is None:
        parser.error("--png는 --replay와 함께만 쓸 수 있습니다.")

    panels = parse_panels(args.panels)
    if not panels:
        parser.error("--panels에 표시할 키를 하나 이상 지정해 주세요.")

    _set_korean_font()

    if args.replay is not None:
        return _run_replay(args.replay, panels, args.png)
    return _run_serial(args, panels)


if __name__ == "__main__":
    raise SystemExit(main())
