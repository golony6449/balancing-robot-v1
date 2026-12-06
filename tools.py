"""레포 도구 실행기.

사용법:
    python tools.py <도구> [인자...]

파이썬 표준 라이브러리만 쓰는 단일 파일 스크립트다. 새 도구는 아래 TOOLS
등록표에 Tool(...) 한 줄을 더해 추가한다.
"""

from __future__ import annotations

import shlex
import subprocess
import sys
from collections.abc import Callable
from dataclasses import dataclass
from pathlib import Path
from typing import TextIO

# 도구.py가 있는 폴더가 이 레포의 루트다. 어느 폴더에서 실행해도 여기 기준으로 돈다.
ROOT: Path = Path(__file__).resolve().parent

# 실행기 시그니처: (명령 목록, 실행 폴더) -> 종료 코드
Runner = Callable[[list[str], Path], int]

DEFAULT_FIRMWARE = "balance"
DEFAULT_PORT = "COM4"
DEFAULT_PLOT_ARGS = ("--port", "COM4", "--panels", "tilt;ay,az;gx,gy,gz")

FLASH_USAGE = "사용법: python tools.py flash [펌웨어] [--port 포트]"
BUILD_USAGE = "사용법: python tools.py build [펌웨어]"


def run_command(cmd: list[str], cwd: Path) -> int:
    """외부 명령을 목록으로 실행하고 종료 코드를 그대로 돌려준다.

    shell=True는 쓰지 않는다. 실행 전에 어떤 명령을 돌릴지 한 줄로 알린다.
    """
    print(f"실행: {shlex.join(cmd)}")
    try:
        completed = subprocess.run(cmd, cwd=cwd, check=False)
    except FileNotFoundError:
        print(f"명령을 찾을 수 없습니다: {cmd[0]}", file=sys.stderr)
        return 127
    except OSError as exc:
        print(f"명령을 실행하지 못했습니다: {exc}", file=sys.stderr)
        return 1
    return completed.returncode


@dataclass(frozen=True)
class Tool:
    """도구 하나. name은 실행에 쓰는 이름, help는 한 줄 설명이다."""

    name: str
    help: str
    run: Callable[[list[str], Runner], int]


def _firmware_names() -> list[str]:
    """firmware/ 아래에서 platformio.ini가 있는 폴더 이름을 모은다."""
    return sorted(path.parent.name for path in (ROOT / "firmware").glob("*/platformio.ini"))


def _check_firmware(name: str) -> int | None:
    """펌웨어 폴더가 있는지 확인한다. 없으면 한국어 오류를 내고 종료 코드 2를 돌려준다."""
    if name in _firmware_names():
        return None
    print(f"없는 펌웨어입니다: {name}", file=sys.stderr)
    names = _firmware_names()
    if names:
        print(f"있는 펌웨어: {', '.join(names)}", file=sys.stderr)
    else:
        print("firmware/ 폴더에 platformio.ini가 있는 펌웨어가 없습니다.", file=sys.stderr)
    return 2


def _run_list(args: list[str], runner: Runner) -> int:
    """등록된 도구 목록을 보여 준다."""
    _print_tool_list()
    return 0


def _run_plot(args: list[str], runner: Runner) -> int:
    """serial-plot을 레포 루트에서 실행한다. 인자는 고치지 않고 그대로 넘긴다."""
    plot_args = list(args) if args else list(DEFAULT_PLOT_ARGS)
    cmd = ["uv", "run", "--directory", "tools/serial-plot", "serial-plot", *plot_args]
    return runner(cmd, ROOT)


def _run_build(args: list[str], runner: Runner) -> int:
    """pio run -d firmware/<이름>으로 펌웨어를 빌드한다."""
    firmware = DEFAULT_FIRMWARE
    if args:
        if args[0].startswith("-"):
            print(f"알 수 없는 옵션입니다: {args[0]}", file=sys.stderr)
            print(BUILD_USAGE, file=sys.stderr)
            return 2
        firmware = args[0]
        if len(args) > 1:
            print(f"펌웨어 이름 뒤에 인자가 더 있습니다: {' '.join(args[1:])}", file=sys.stderr)
            print(BUILD_USAGE, file=sys.stderr)
            return 2
    error = _check_firmware(firmware)
    if error is not None:
        return error
    return runner(["pio", "run", "-d", f"firmware/{firmware}"], ROOT)


def _run_flash(args: list[str], runner: Runner) -> int:
    """pio run -d firmware/<이름> -e bala2fire -t upload --upload-port <포트>로 굽는다."""
    firmware = DEFAULT_FIRMWARE
    port = DEFAULT_PORT
    firmware_seen = False
    index = 0
    while index < len(args):
        arg = args[index]
        if arg == "--port":
            if index + 1 >= len(args) or not args[index + 1]:
                print("--port 뒤에 포트 이름이 필요합니다.", file=sys.stderr)
                print(FLASH_USAGE, file=sys.stderr)
                return 2
            port = args[index + 1]
            index += 2
            continue
        if arg.startswith("-"):
            print(f"알 수 없는 옵션입니다: {arg}", file=sys.stderr)
            print(FLASH_USAGE, file=sys.stderr)
            return 2
        if firmware_seen:
            print(f"펌웨어 이름은 하나만 줄 수 있습니다: {arg}", file=sys.stderr)
            print(FLASH_USAGE, file=sys.stderr)
            return 2
        firmware = arg
        firmware_seen = True
        index += 1
    error = _check_firmware(firmware)
    if error is not None:
        return error
    cmd = [
        "pio",
        "run",
        "-d",
        f"firmware/{firmware}",
        "-e",
        "bala2fire",
        "-t",
        "upload",
        "--upload-port",
        port,
    ]
    return runner(cmd, ROOT)


# 도구 등록표. 새 도구는 여기에 Tool(...) 한 줄을 더하면 된다.
TOOLS: dict[str, Tool] = {
    tool.name: tool
    for tool in (
        Tool(
            name="list",
            help="등록된 도구와 설명을 보여 줍니다",
            run=_run_list,
        ),
        Tool(
            name="plot",
            help="시리얼 값을 실시간 그래프로 보거나 기록 파일을 다시 재생합니다",
            run=_run_plot,
        ),
        Tool(
            name="build",
            help="펌웨어를 빌드합니다 (기본: balance)",
            run=_run_build,
        ),
        Tool(
            name="flash",
            help="펌웨어를 기기에 굽습니다 (기본: balance, COM4)",
            run=_run_flash,
        ),
    )
}


def _print_tool_list(stream: TextIO | None = None) -> None:
    """도구 이름과 한 줄 설명을 정렬해 출력한다."""
    out = sys.stdout if stream is None else stream
    width = max(len(name) for name in TOOLS)
    for tool in TOOLS.values():
        print(f"  {tool.name.ljust(width)}  {tool.help}", file=out)


def _print_help() -> None:
    """사용법과 도구 목록, 예를 출력한다."""
    print("사용법: python tools.py <도구> [인자...]")
    print()
    print("도구:")
    _print_tool_list()
    print()
    print("예:")
    print("  python tools.py plot")
    print("  python tools.py build charge-only")
    print("  python tools.py flash balance --port COM4")
    print()
    print("plot에 주는 상대 경로는 레포 루트가 아니라 tools/serial-plot/ 폴더 기준입니다")
    print("(예: --replay ../../docs/journal/data/2026-11-28-tilt-and-shake.log).")


def main(argv: list[str] | None = None, runner: Runner = run_command) -> int:
    """명령줄 인자를 보고 도구를 골라 실행한다. 종료 코드를 돌려준다."""
    args = list(sys.argv[1:] if argv is None else argv)
    if not args or args[0] in ("-h", "--help"):
        _print_help()
        return 0
    name, rest = args[0], args[1:]
    tool = TOOLS.get(name)
    if tool is None:
        print(f"모르는 도구입니다: {name}", file=sys.stderr)
        print("사용할 수 있는 도구:", file=sys.stderr)
        _print_tool_list(stream=sys.stderr)
        return 2
    return tool.run(rest, runner)


if __name__ == "__main__":
    raise SystemExit(main())
