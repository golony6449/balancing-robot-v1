"""레포 도구 실행기. `python tools.py <도구> [인자...]`로 쓴다.

파이썬 표준 라이브러리만 쓴다(uv 없이 바로 돈다). 경로는 이 파일이 있는 레포 루트 기준이다.
새 도구는 아래 `TOOLS` 등록표에 한 줄 더하면 된다.
"""

from __future__ import annotations

import subprocess
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Callable

# 레포 루트(이 파일이 있는 폴더). 어느 폴더에서 실행해도 이 기준으로 경로를 잡는다.
ROOT = Path(__file__).resolve().parent

# (명령 목록, 실행 폴더) -> 종료 코드. 테스트에서는 가짜 실행기를 주입한다.
Runner = Callable[[list[str], Path], int]

DEFAULT_PORT = "COM4"
DEFAULT_PANELS = "tilt;ay,az;gx,gy,gz"
DEFAULT_FIRMWARE = "balance"
FIRMWARE_ENV = "bala2fire"


def run_command(cmd: list[str], cwd: Path) -> int:
    """명령을 실제로 실행하고 종료 코드를 그대로 돌려준다. shell은 쓰지 않는다."""
    print("실행: " + subprocess.list2cmdline(cmd), flush=True)
    try:
        completed = subprocess.run(cmd, cwd=cwd)
    except FileNotFoundError:
        # 명령 파일을 못 찾으면 파이썬 예외 대신 한국어 안내와 종료 코드 127을 준다.
        print(f"명령을 찾을 수 없습니다: {cmd[0]} (PATH에 설치돼 있는지 확인)", file=sys.stderr)
        return 127
    return completed.returncode


@dataclass(frozen=True)
class Tool:
    name: str
    help: str  # 한 줄 설명
    run: Callable[[list[str], Runner], int]  # (남은 인자, 실행기) -> 종료 코드


def _available_firmware() -> list[str]:
    """`firmware/<이름>/platformio.ini`가 있는 펌웨어 이름을 정렬해서 돌려준다."""
    firmware_dir = ROOT / "firmware"
    if not firmware_dir.is_dir():
        return []
    return sorted(
        child.name
        for child in firmware_dir.iterdir()
        if (child / "platformio.ini").is_file()
    )


def _check_firmware(name: str) -> int | None:
    """펌웨어 이름이 맞으면 None, 아니면 오류를 출력하고 종료 코드 2를 돌려준다."""
    available = _available_firmware()
    if name in available:
        return None
    print(f"펌웨어 '{name}'를 찾을 수 없습니다.", file=sys.stderr)
    print("있는 펌웨어: " + (", ".join(available) or "(없음)"), file=sys.stderr)
    return 2


def _run_list(args: list[str], runner: Runner) -> int:
    print_tool_list(sys.stdout)
    return 0


def _run_plot(args: list[str], runner: Runner) -> int:
    # 인자가 하나도 없으면 기본 포트와 패널을 쓴다. 인자가 있으면 그대로 넘긴다(-h 포함).
    if not args:
        args = ["--port", DEFAULT_PORT, "--panels", DEFAULT_PANELS]
    cmd = ["uv", "run", "--directory", "tools/serial-plot", "serial-plot", *args]
    return runner(cmd, ROOT)


def _run_build(args: list[str], runner: Runner) -> int:
    if args and args[0] in ("-h", "--help"):
        print("사용법: python tools.py build [펌웨어]  (기본: balance)")
        print("펌웨어 목록: " + ", ".join(_available_firmware()))
        return 0
    if len(args) > 1 or any(a.startswith("-") for a in args):
        print("사용법: python tools.py build [펌웨어]", file=sys.stderr)
        return 2
    name = args[0] if args else DEFAULT_FIRMWARE
    bad = _check_firmware(name)
    if bad is not None:
        return bad
    cmd = ["pio", "run", "-d", f"firmware/{name}"]
    return runner(cmd, ROOT)


def _run_flash(args: list[str], runner: Runner) -> int:
    if args and args[0] in ("-h", "--help"):
        print(f"사용법: python tools.py flash [펌웨어] [--port 포트]  (기본: {DEFAULT_FIRMWARE}, {DEFAULT_PORT})")
        print("펌웨어 목록: " + ", ".join(_available_firmware()))
        return 0
    name = DEFAULT_FIRMWARE
    port = DEFAULT_PORT
    positional: list[str] = []
    i = 0
    while i < len(args):
        arg = args[i]
        if arg == "--port":
            if i + 1 >= len(args):
                print("--port 뒤에 포트 이름이 필요합니다(예: --port COM7).", file=sys.stderr)
                return 2
            port = args[i + 1]
            i += 2
            continue
        if arg.startswith("--port="):
            port = arg[len("--port="):]
            i += 1
            continue
        if arg.startswith("-"):
            print(f"알 수 없는 옵션: {arg}", file=sys.stderr)
            return 2
        positional.append(arg)
        i += 1
    if len(positional) > 1:
        print("펌웨어 이름은 하나만 줄 수 있습니다.", file=sys.stderr)
        return 2
    if positional:
        name = positional[0]
    bad = _check_firmware(name)
    if bad is not None:
        return bad
    # 굽기 명령이다. 이 함수는 runner에 명령을 넘길 뿐이고, 실제 실행 여부는 runner가 정한다.
    cmd = [
        "pio", "run", "-d", f"firmware/{name}",
        "-e", FIRMWARE_ENV, "-t", "upload", "--upload-port", port,
    ]
    return runner(cmd, ROOT)


# 등록표. 새 도구는 여기에 한 줄 추가한다.
TOOLS: dict[str, Tool] = {
    tool.name: tool
    for tool in (
        Tool("list", "등록된 도구 이름과 설명 보기", _run_list),
        Tool("plot", "시리얼 값을 실시간 그래프로 보기(serial-plot)", _run_plot),
        Tool("build", "펌웨어 컴파일만 하기(기기에 굽지 않음)", _run_build),
        Tool("flash", "펌웨어를 기기에 굽기(USB 포트 필요)", _run_flash),
    )
}


def print_tool_list(stream) -> None:
    print("사용 가능한 도구:", file=stream)
    for tool in TOOLS.values():
        print(f"  {tool.name:<6} {tool.help}", file=stream)


def print_usage(stream) -> None:
    print("사용법: python tools.py <도구> [인자...]", file=stream)
    print("", file=stream)
    print_tool_list(stream)
    print("", file=stream)
    print(
        "주의: plot의 상대 경로 인자(예: ../../docs/...)는 tools/serial-plot 폴더 기준이다."
        " tools.py는 인자를 고치지 않고 그대로 넘긴다.",
        file=stream,
    )


def main(argv: list[str] | None = None, runner: Runner = run_command) -> int:
    args = list(sys.argv[1:] if argv is None else argv)
    if not args:
        print_usage(sys.stdout)
        return 0
    if args[0] in ("-h", "--help"):
        print_usage(sys.stdout)
        return 0
    name, rest = args[0], args[1:]
    tool = TOOLS.get(name)
    if tool is None:
        print(f"알 수 없는 도구: {name}", file=sys.stderr)
        print_tool_list(sys.stderr)
        return 2
    return tool.run(rest, runner)


if __name__ == "__main__":
    sys.exit(main())
