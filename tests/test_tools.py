"""tools.py 테스트. 실제 명령은 실행하지 않는다.

가짜 실행기(FakeRunner)는 받은 (명령 목록, 실행 폴더)를 쌓기만 하고 종료 코드를 돌려준다.
기기에 굽는 명령도 실제로 실행하지 않는다.
"""

from __future__ import annotations

import contextlib
import io
import sys
import unittest
from pathlib import Path
from unittest import mock

# 레포 루트의 tools.py를 불러오기 위해 레포 루트를 경로에 넣는다.
ROOT = Path(__file__).resolve().parent.parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

import tools  # noqa: E402


class FakeRunner:
    """실행하지 않고 받은 (명령, 실행 폴더)만 기록한다."""

    def __init__(self, code: int = 0) -> None:
        self.calls: list[tuple[list[str], Path]] = []
        self.code = code

    def __call__(self, cmd: list[str], cwd: Path) -> int:
        self.calls.append((list(cmd), cwd))
        return self.code


def run_main(argv: list[str], runner: FakeRunner) -> tuple[int, str, str]:
    """main을 돌리고 (종료 코드, 표준 출력, 표준 오류)를 돌려준다."""
    out = io.StringIO()
    err = io.StringIO()
    with contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
        code = tools.main(argv, runner=runner)
    return code, out.getvalue(), err.getvalue()


class PlotTests(unittest.TestCase):
    def test_plot_default_args(self) -> None:
        runner = FakeRunner()
        code, _, _ = run_main(["plot"], runner)
        self.assertEqual(code, 0)
        self.assertEqual(
            runner.calls,
            [(
                [
                    "uv", "run", "--directory", "tools/serial-plot", "serial-plot",
                    "--port", "COM4", "--panels", "tilt;ay,az;gx,gy,gz",
                ],
                tools.ROOT,
            )],
        )

    def test_plot_passes_given_args_without_defaults(self) -> None:
        runner = FakeRunner()
        run_main(["plot", "--replay", "x.log", "--png", "y.png"], runner)
        self.assertEqual(
            runner.calls,
            [(
                [
                    "uv", "run", "--directory", "tools/serial-plot", "serial-plot",
                    "--replay", "x.log", "--png", "y.png",
                ],
                tools.ROOT,
            )],
        )

    def test_plot_help_is_passed_through(self) -> None:
        runner = FakeRunner()
        run_main(["plot", "-h"], runner)
        self.assertEqual(
            runner.calls[0][0],
            ["uv", "run", "--directory", "tools/serial-plot", "serial-plot", "-h"],
        )


class BuildTests(unittest.TestCase):
    def test_build_default_is_balance(self) -> None:
        runner = FakeRunner()
        code, _, _ = run_main(["build"], runner)
        self.assertEqual(code, 0)
        self.assertEqual(runner.calls, [(["pio", "run", "-d", "firmware/balance"], tools.ROOT)])

    def test_build_charge_only(self) -> None:
        runner = FakeRunner()
        run_main(["build", "charge-only"], runner)
        self.assertEqual(
            runner.calls,
            [(["pio", "run", "-d", "firmware/charge-only"], tools.ROOT)],
        )

    def test_build_unknown_firmware_exits_2_without_running(self) -> None:
        runner = FakeRunner()
        code, _, err = run_main(["build", "nope"], runner)
        self.assertEqual(code, 2)
        self.assertEqual(runner.calls, [])
        self.assertIn("nope", err)
        self.assertIn("balance", err)


class FlashTests(unittest.TestCase):
    def test_flash_with_port(self) -> None:
        runner = FakeRunner()
        code, _, _ = run_main(["flash", "--port", "COM7"], runner)
        self.assertEqual(code, 0)
        self.assertEqual(
            runner.calls,
            [(
                [
                    "pio", "run", "-d", "firmware/balance", "-e", "bala2fire",
                    "-t", "upload", "--upload-port", "COM7",
                ],
                tools.ROOT,
            )],
        )

    def test_flash_default_port_is_com4(self) -> None:
        runner = FakeRunner()
        run_main(["flash"], runner)
        self.assertEqual(
            runner.calls[0][0],
            [
                "pio", "run", "-d", "firmware/balance", "-e", "bala2fire",
                "-t", "upload", "--upload-port", "COM4",
            ],
        )

    def test_flash_unknown_firmware_exits_2_without_running(self) -> None:
        runner = FakeRunner()
        code, _, _ = run_main(["flash", "nope"], runner)
        self.assertEqual(code, 2)
        self.assertEqual(runner.calls, [])

    def test_flash_rejects_path_like_firmware_name(self) -> None:
        # 펌웨어 이름은 firmware/ 아래 등록된 폴더 이름만 허용한다(경로 이탈 차단).
        runner = FakeRunner()
        code, _, _ = run_main(["flash", "../tools"], runner)
        self.assertEqual(code, 2)
        self.assertEqual(runner.calls, [])

    def test_flash_port_option_without_value_exits_2(self) -> None:
        runner = FakeRunner()
        code, _, _ = run_main(["flash", "--port"], runner)
        self.assertEqual(code, 2)
        self.assertEqual(runner.calls, [])


class MainTests(unittest.TestCase):
    def test_unknown_tool_exits_2(self) -> None:
        runner = FakeRunner()
        code, _, err = run_main(["unknown"], runner)
        self.assertEqual(code, 2)
        self.assertEqual(runner.calls, [])
        self.assertIn("unknown", err)

    def test_no_args_exits_0_with_usage(self) -> None:
        runner = FakeRunner()
        code, out, _ = run_main([], runner)
        self.assertEqual(code, 0)
        self.assertEqual(runner.calls, [])
        self.assertIn("사용법", out)

    def test_list_exits_0_and_shows_tools(self) -> None:
        runner = FakeRunner()
        code, out, _ = run_main(["list"], runner)
        self.assertEqual(code, 0)
        self.assertEqual(runner.calls, [])
        for name in ("plot", "build", "flash"):
            self.assertIn(name, out)

    def test_runner_exit_code_is_returned_as_is(self) -> None:
        runner = FakeRunner(code=3)
        code, _, _ = run_main(["build"], runner)
        self.assertEqual(code, 3)

    def test_default_runner_is_run_command(self) -> None:
        # 기본 실행기는 run_command다. 여기서는 subprocess.run을 가짜로 바꿔 실제 실행을 막는다.
        fake_completed = mock.Mock(returncode=0)
        with mock.patch.object(tools.subprocess, "run", return_value=fake_completed) as run_mock:
            with contextlib.redirect_stdout(io.StringIO()):
                code = tools.main(["build", "charge-only"])
        self.assertEqual(code, 0)
        args, kwargs = run_mock.call_args
        self.assertEqual(args[0], ["pio", "run", "-d", "firmware/charge-only"])
        self.assertEqual(kwargs["cwd"], tools.ROOT)
        self.assertFalse(kwargs.get("shell", False))


class RunCommandTests(unittest.TestCase):
    def test_run_command_uses_list_no_shell_and_returns_exit_code(self) -> None:
        fake_completed = mock.Mock(returncode=5)
        with mock.patch.object(tools.subprocess, "run", return_value=fake_completed) as run_mock:
            with contextlib.redirect_stdout(io.StringIO()):
                code = tools.run_command(["pio", "run"], tools.ROOT)
        self.assertEqual(code, 5)
        args, kwargs = run_mock.call_args
        self.assertEqual(args[0], ["pio", "run"])
        self.assertEqual(kwargs["cwd"], tools.ROOT)
        self.assertFalse(kwargs.get("shell", False))

    def test_run_command_missing_executable_returns_127(self) -> None:
        with mock.patch.object(tools.subprocess, "run", side_effect=FileNotFoundError):
            with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
                code = tools.run_command(["no-such-tool"], tools.ROOT)
        self.assertEqual(code, 127)


class RootTests(unittest.TestCase):
    def test_root_is_directory_of_tools_py(self) -> None:
        self.assertEqual(tools.ROOT, Path(tools.__file__).resolve().parent)
        self.assertTrue((tools.ROOT / "tools.py").is_file())

    def test_commands_run_from_repo_root_regardless_of_cwd(self) -> None:
        runner = FakeRunner()
        run_main(["build"], runner)
        self.assertEqual(runner.calls[0][1], tools.ROOT)


if __name__ == "__main__":
    unittest.main()
