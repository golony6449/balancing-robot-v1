"""레포 도구 실행기.

사용법:
    python tools.py <도구> [인자...]

도구 이름과 설명은 `python tools.py list`로 본다.
표준 라이브러리만 쓰고, 외부 명령은 subprocess.run(명령 목록, cwd=레포 루트)로 실행해
그 종료 코드를 그대로 돌려준다(shell=True를 쓰지 않는다).

참고: plot은 tools/serial-plot 폴더에서 실행되므로, 플롯에 준 상대 경로 인자는
그 폴더 기준이 된다(예: --replay ../../docs/journal/data/....log).
"""

import shlex
import subprocess
import sys
from collections.abc import Callable
from dataclasses import dataclass
from pathlib import Path
from typing import TextIO

# 어느 폴더에서 실행해도 경로는 이 파일이 있는 폴더(레포 루트) 기준으로 잡는다.
ROOT: Path = Path(__file__).resolve().parent

# (명령 목록, 실행 폴더) -> 종료 코드
Runner = Callable[[list[str], Path], int]


def run_command(cmd: list[str], cwd: Path) -> int:
    """명령을 실제로 실행하고 종료 코드를 그대로 돌려준다."""
    print(f"실행: {shlex.join(cmd)}", flush=True)  # 실행 전에 돌릴 명령을 한 줄로 보여 준다
    completed = subprocess.run(cmd, cwd=cwd)  # shell=True를 쓰지 않고 명령을 목록으로 넘긴다
    return completed.returncode


@dataclass(frozen=True)
class Tool:
    """도구 하나. run은 (남은 인자, 실행기)를 받아 종료 코드를 돌려준다."""

    name: str
    help: str
    run: Callable[[list[str], Runner], int]


def _available_firmware() -> list[str]:
    """firmware/<이름>/platformio.ini가 있는 폴더 이름을 정렬해 돌려준다."""
    firmware_dir = ROOT / "firmware"
    if not firmware_dir.is_dir():
        return []
    return sorted(
        ini.parent.name for ini in firmware_dir.glob("*/platformio.ini") if ini.is_file()
    )


def _check_firmware(name: str) -> bool:
    """펌웨어 폴더가 있는지 확인한다. 없으면 오류와 목록을 보여 주고 False."""
    available = _available_firmware()
    if name in available:
        return True
    print(f"오류: 없는 펌웨어입니다: {name} (firmware/{name}/platformio.ini 없음)", file=sys.stderr)
    if available:
        print(f"사용 가능한 펌웨어: {', '.join(available)}", file=sys.stderr)
    else:
        print("사용 가능한 펌웨어가 없습니다. firmware/ 폴더를 확인하세요.", file=sys.stderr)
    return False


def _run_list(_args: list[str], _runner: Runner) -> int:
    """등록된 도구 이름과 설명을 출력한다."""
    _print_tool_list(sys.stdout)
    return 0


def _run_plot(args: list[str], runner: Runner) -> int:
    """uv로 serial-plot을 실행한다. 인자는 고치지 않고 그대로 넘긴다."""
    if args:
        plot_args = list(args)
    else:
        # 실측에서 쓰던 기본값(포트 COM4, 기울기·가속도·자이로 패널).
        plot_args = ["--port", "COM4", "--panels", "tilt;ay,az;gx,gy,gz"]
    cmd = ["uv", "run", "--directory", "tools/serial-plot", "serial-plot", *plot_args]
    return runner(cmd, ROOT)


def _run_build(args: list[str], runner: Runner) -> int:
    """pio로 펌웨어를 빌드한다. 펌웨어 기본값은 balance."""
    if len(args) > 1:
        print("오류: build에 쓸 수 있는 인자는 펌웨어 이름 하나뿐입니다.", file=sys.stderr)
        print("사용법: python tools.py build [펌웨어]", file=sys.stderr)
        return 2
    firmware = args[0] if args else "balance"
    if not _check_firmware(firmware):
        return 2
    return runner(["pio", "run", "-d", f"firmware/{firmware}"], ROOT)


def _run_flash(args: list[str], runner: Runner) -> int:
    """pio로 펌웨어를 굽는다. 펌웨어 기본값 balance, 포트 기본값 COM4."""
    firmware = "balance"
    firmware_given = False
    port = "COM4"
    i = 0
    while i < len(args):
        arg = args[i]
        if arg == "--port":
            if i + 1 >= len(args) or not args[i + 1] or args[i + 1].startswith("-"):
                print("오류: --port 다음에 포트 이름이 필요합니다.", file=sys.stderr)
                return 2
            port = args[i + 1]
            i += 2
        elif arg.startswith("--port="):
            port = arg[len("--port="):]
            if not port:
                print("오류: --port에 포트 이름이 필요합니다.", file=sys.stderr)
                return 2
            i += 1
        elif arg.startswith("-"):
            print(f"오류: flash에 없는 옵션입니다: {arg}", file=sys.stderr)
            print("사용법: python tools.py flash [펌웨어] [--port 포트]", file=sys.stderr)
            return 2
        else:
            if firmware_given:
                print("오류: flash에는 펌웨어 이름을 하나만 줄 수 있습니다.", file=sys.stderr)
                return 2
            firmware = arg
            firmware_given = True
            i += 1
    if not _check_firmware(firmware):
        return 2
    cmd = [
        "pio", "run", "-d", f"firmware/{firmware}",
        "-e", "bala2fire", "-t", "upload", "--upload-port", port,
    ]
    return runner(cmd, ROOT)


def _run_tune(args: list[str], runner: Runner) -> int:
    """실행 중 PID 계수 튜닝 CLI(tools/tune.py)를 실행한다. 인자는 그대로 넘긴다."""
    cmd = [sys.executable, str(ROOT / "tools" / "tune.py"), *args]
    return runner(cmd, ROOT)


def _run_drive(args: list[str], runner: Runner) -> int:
    """PC 키보드 조종 도구(tools/drive.py)를 실행한다. 인자는 그대로 넘긴다."""
    cmd = [sys.executable, str(ROOT / "tools" / "drive.py"), *args]
    return runner(cmd, ROOT)


def _run_sim(args: list[str], runner: Runner) -> int:
    """uv로 PC 시뮬레이터(bala-sim)를 실행한다. 인자는 그대로 넘긴다."""
    cmd = ["uv", "run", "--project", "tools/sim", "bala-sim", *args]
    return runner(cmd, ROOT)


def _print_tool_list(stream: TextIO) -> None:
    """도구 이름과 한 줄 설명을 출력한다."""
    for tool in TOOLS.values():
        print(f"  {tool.name}: {tool.help}", file=stream)


def _print_usage(stream: TextIO) -> None:
    """사용법, 도구 목록, 참고 사항을 출력한다."""
    print("사용법: python tools.py <도구> [인자...]", file=stream)
    print("        python tools.py -h | --help", file=stream)
    print("", file=stream)
    print("도구:", file=stream)
    _print_tool_list(stream)
    print("", file=stream)
    print("참고:", file=stream)
    print("- 펌웨어 이름은 firmware/<이름>/platformio.ini가 있는 폴더만 쓸 수 있습니다.", file=stream)
    print(
        "- plot은 tools/serial-plot 폴더에서 실행되므로, 거기에 준 상대 경로 인자는 그 폴더 기준입니다.",
        file=stream,
    )


# 도구 등록표. 새 도구는 여기에 한 줄 추가한다.
TOOLS: dict[str, Tool] = {
    "list": Tool("list", "등록된 도구 이름과 한 줄 설명을 보여 준다", _run_list),
    "plot": Tool("plot", "시리얼 플롯: plot [인자...] (인자가 없으면 기본 포트·패널)", _run_plot),
    "build": Tool("build", "펌웨어 빌드: build [펌웨어] (기본 balance)", _run_build),
    "flash": Tool("flash", "펌웨어 굽기: flash [펌웨어] [--port 포트] (기본 balance, COM4)", _run_flash),
    "tune": Tool("tune", "실행 중 PID 계수 조회·변경·저장: tune <get|set|save|reset> [...]", _run_tune),
    "drive": Tool(
        "drive",
        "PC 키보드 조종(#drv1 송신): drive [--host 주소] [--speed V] [--turn W] [--dry-run]",
        _run_drive,
    ),
    "sim": Tool(
        "sim",
        "PC 시뮬레이터 실행: sim [stand|push|vkp50|vkp0-push|drive-step] [옵션...]",
        _run_sim,
    ),
}


def main(argv: list[str] | None = None, runner: Runner = run_command) -> int:
    """도구 하나를 골라 실행하고 종료 코드를 그대로 돌려준다."""
    args = sys.argv[1:] if argv is None else list(argv)
    if not args or args[0] in ("-h", "--help"):
        _print_usage(sys.stdout)
        return 0
    name = args[0]
    tool = TOOLS.get(name)
    if tool is None:
        print(f"오류: 모르는 도구입니다: {name}", file=sys.stderr)
        _print_tool_list(sys.stderr)
        return 2
    return tool.run(args[1:], runner)


if __name__ == "__main__":
    sys.exit(main())
