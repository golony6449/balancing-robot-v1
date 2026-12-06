"""레포 루트 도구 통합 실행기.

파이썬 표준 라이브러리만 사용하며, 어느 폴더에서 실행해도 레포 루트를 기준으로 동작한다.
"""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass
from pathlib import Path
import shlex
import subprocess
import sys
from typing import TextIO

# 이 파일이 위치한 레포 루트 경로
ROOT: Path = Path(__file__).resolve().parent

# (명령 목록, 실행 폴더) -> 종료 코드
Runner = Callable[[list[str], Path], int]

_DEFAULT_FIRMWARE = "balance"
_DEFAULT_PORT = "COM4"
_DEFAULT_PLOT_ARGS = ["--port", _DEFAULT_PORT, "--panels", "tilt;ay,az;gx,gy,gz"]


def run_command(cmd: list[str], cwd: Path) -> int:
    """외부 명령을 shell=False로 실행하고 종료 코드를 그대로 돌려준다."""
    print(f"실행: {shlex.join(cmd)}", flush=True)
    try:
        completed = subprocess.run(cmd, cwd=cwd)
    except FileNotFoundError:
        print(f"오류: 실행할 명령을 찾을 수 없습니다: {cmd[0]}", file=sys.stderr)
        return 127
    return completed.returncode


@dataclass(frozen=True)
class Tool:
    """등록 가능한 단일 도구 정의."""

    name: str
    help: str
    run: Callable[[list[str], Runner], int]


def _print_tools(stream: TextIO | None = None) -> None:
    """등록된 도구 이름과 설명을 출력한다."""
    out = sys.stdout if stream is None else stream
    print("사용 가능한 도구:", file=out)
    width = max((len(name) for name in TOOLS), default=4)
    for tool in TOOLS.values():
        print(f"  {tool.name:<{width}}  {tool.help}", file=out)


def _print_usage() -> None:
    """전체 사용법과 등록된 도구 목록을 출력한다."""
    print("사용법: python tools.py <도구> [인자...]")
    print()
    print(
        "주의: plot 도구는 tools/serial-plot 폴더에서 실행되므로, "
        "상대 경로 인자(--replay, --png 등)는 tools/serial-plot/ 기준입니다."
    )
    print()
    _print_tools()


def _available_firmwares() -> list[str]:
    """firmware/ 아래에서 platformio.ini가 있는 펌웨어 이름 목록을 반환한다."""
    firmware_dir = ROOT / "firmware"
    if not firmware_dir.is_dir():
        return []
    return sorted(
        entry.name
        for entry in firmware_dir.iterdir()
        if entry.is_dir() and (entry / "platformio.ini").is_file()
    )


def _validate_firmware(name: str) -> bool:
    """펌웨어 이름이 유효한지 확인하고, 없으면 한국어 오류와 목록을 출력한다."""
    available = _available_firmwares()
    if name in available:
        return True
    print(f"오류: 알 수 없는 펌웨어입니다: {name}", file=sys.stderr)
    if available:
        print(f"사용 가능한 펌웨어: {', '.join(available)}", file=sys.stderr)
    else:
        print("사용 가능한 펌웨어가 없습니다(firmware/<이름>/platformio.ini 필요).", file=sys.stderr)
    return False


def _run_list(args: list[str], runner: Runner) -> int:
    """등록된 도구 목록을 출력한다."""
    _print_tools()
    return 0


def _run_plot(args: list[str], runner: Runner) -> int:
    """serial-plot을 실행한다. 인자가 없으면 기본 패널 옵션을 사용한다."""
    plot_args = args if args else list(_DEFAULT_PLOT_ARGS)
    cmd = ["uv", "run", "--directory", "tools/serial-plot", "serial-plot", *plot_args]
    return runner(cmd, ROOT)


def _run_build(args: list[str], runner: Runner) -> int:
    """지정한 펌웨어를 PlatformIO로 컴파일한다."""
    if args and args[0] in ("-h", "--help"):
        available = ", ".join(_available_firmwares()) or "(없음)"
        print(f"사용법: python tools.py build [펌웨어] (기본: {_DEFAULT_FIRMWARE})")
        print(f"사용 가능한 펌웨어: {available}")
        return 0
    if len(args) > 1:
        print("오류: build 인자가 너무 많습니다. 사용법: python tools.py build [펌웨어]", file=sys.stderr)
        return 2
    firmware = args[0] if args else _DEFAULT_FIRMWARE
    if firmware.startswith("-"):
        print(f"오류: 알 수 없는 옵션입니다: {firmware}", file=sys.stderr)
        return 2
    if not _validate_firmware(firmware):
        return 2
    cmd = ["pio", "run", "-d", f"firmware/{firmware}"]
    return runner(cmd, ROOT)


def _run_flash(args: list[str], runner: Runner) -> int:
    """지정한 펌웨어를 기기에 업로드한다."""
    firmware: str | None = None
    port = _DEFAULT_PORT
    i = 0
    while i < len(args):
        arg = args[i]
        if arg in ("-h", "--help"):
            available = ", ".join(_available_firmwares()) or "(없음)"
            print(
                f"사용법: python tools.py flash [펌웨어] [--port 포트] "
                f"(기본: {_DEFAULT_FIRMWARE}, {_DEFAULT_PORT})"
            )
            print(f"사용 가능한 펌웨어: {available}")
            return 0
        if arg == "--port":
            if i + 1 >= len(args) or not args[i + 1]:
                print("오류: --port 뒤에 포트 이름이 필요합니다.", file=sys.stderr)
                return 2
            port = args[i + 1]
            i += 2
            continue
        if arg.startswith("--port="):
            port = arg.split("=", 1)[1]
            if not port:
                print("오류: --port= 뒤에 포트 이름이 필요합니다.", file=sys.stderr)
                return 2
            i += 1
            continue
        if arg.startswith("-"):
            print(f"오류: 알 수 없는 옵션입니다: {arg}", file=sys.stderr)
            return 2
        if firmware is not None:
            print(f"오류: 펌웨어 이름이 중복 지정되었습니다: {arg}", file=sys.stderr)
            return 2
        firmware = arg
        i += 1

    target = firmware if firmware is not None else _DEFAULT_FIRMWARE
    if not _validate_firmware(target):
        return 2
    cmd = [
        "pio",
        "run",
        "-d",
        f"firmware/{target}",
        "-e",
        "bala2fire",
        "-t",
        "upload",
        "--upload-port",
        port,
    ]
    return runner(cmd, ROOT)


# 등록표: 새 도구는 여기에 한 줄 추가한다.
TOOLS: dict[str, Tool] = {
    "list": Tool("list", "등록된 도구 이름과 설명을 출력합니다.", _run_list),
    "plot": Tool("plot", "시리얼 값을 그래프로 봅니다(상대 경로는 tools/serial-plot/ 기준).", _run_plot),
    "build": Tool("build", "펌웨어를 컴파일합니다(기본: balance).", _run_build),
    "flash": Tool("flash", "펌웨어를 기기에 굽습니다(기본: balance, COM4).", _run_flash),
}


def main(argv: list[str] | None = None, runner: Runner = run_command) -> int:
    """CLI 진입점. 도구 이름에 따라 실행하고 종료 코드를 반환한다."""
    args = sys.argv[1:] if argv is None else argv
    if not args or args[0] in ("-h", "--help"):
        _print_usage()
        return 0

    tool_name, rest = args[0], args[1:]
    tool = TOOLS.get(tool_name)
    if tool is None:
        print(f"오류: 알 수 없는 도구입니다: {tool_name}", file=sys.stderr)
        _print_tools(stream=sys.stderr)
        return 2
    return tool.run(rest, runner)


if __name__ == "__main__":
    raise SystemExit(main())
