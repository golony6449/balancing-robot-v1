"""레포 루트 tools.py 단위 테스트."""

from __future__ import annotations

from contextlib import redirect_stderr, redirect_stdout
import io
from pathlib import Path
import sys
import unittest
from unittest.mock import MagicMock, patch

# 어느 위치에서 테스트를 실행해도 레포 루트의 tools.py를 불러오도록 경로 추가
REPO_ROOT = Path(__file__).resolve().parent.parent
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

import tools  # noqa: E402


class FakeRunner:
    """실제 명령을 실행하지 않고 (cmd, cwd) 호출 이력을 기록하는 가짜 실행기."""

    def __init__(self, return_code: int = 0) -> None:
        self.calls: list[tuple[list[str], Path]] = []
        self.return_code = return_code

    def __call__(self, cmd: list[str], cwd: Path) -> int:
        self.calls.append((cmd, cwd))
        return self.return_code


class ToolsTests(unittest.TestCase):
    """tools.py CLI 동작 및 명령 조립 검증."""

    def test_root_is_repo_root(self) -> None:
        self.assertEqual(tools.ROOT, REPO_ROOT)

    def test_plot_default_args(self) -> None:
        runner = FakeRunner()
        code = tools.main(["plot"], runner=runner)
        self.assertEqual(code, 0)
        self.assertEqual(
            runner.calls,
            [
                (
                    [
                        "uv",
                        "run",
                        "--directory",
                        "tools/serial-plot",
                        "serial-plot",
                        "--port",
                        "COM4",
                        "--panels",
                        "tilt;ay,az;gx,gy,gz",
                    ],
                    tools.ROOT,
                )
            ],
        )

    def test_plot_custom_args_without_defaults(self) -> None:
        runner = FakeRunner()
        code = tools.main(["plot", "--replay", "x.log", "--png", "y.png"], runner=runner)
        self.assertEqual(code, 0)
        self.assertEqual(
            runner.calls,
            [
                (
                    [
                        "uv",
                        "run",
                        "--directory",
                        "tools/serial-plot",
                        "serial-plot",
                        "--replay",
                        "x.log",
                        "--png",
                        "y.png",
                    ],
                    tools.ROOT,
                )
            ],
        )

    def test_plot_passes_help_flag_through(self) -> None:
        runner = FakeRunner()
        code = tools.main(["plot", "-h"], runner=runner)
        self.assertEqual(code, 0)
        self.assertEqual(
            runner.calls,
            [
                (
                    ["uv", "run", "--directory", "tools/serial-plot", "serial-plot", "-h"],
                    tools.ROOT,
                )
            ],
        )

    def test_build_default_firmware(self) -> None:
        runner = FakeRunner()
        code = tools.main(["build"], runner=runner)
        self.assertEqual(code, 0)
        self.assertEqual(
            runner.calls,
            [(["pio", "run", "-d", "firmware/balance"], tools.ROOT)],
        )

    def test_build_charge_only(self) -> None:
        runner = FakeRunner()
        code = tools.main(["build", "charge-only"], runner=runner)
        self.assertEqual(code, 0)
        self.assertEqual(
            runner.calls,
            [(["pio", "run", "-d", "firmware/charge-only"], tools.ROOT)],
        )

    def test_build_unknown_firmware_returns_2_without_running(self) -> None:
        runner = FakeRunner()
        err = io.StringIO()
        with redirect_stderr(err):
            code = tools.main(["build", "nope"], runner=runner)
        self.assertEqual(code, 2)
        self.assertEqual(runner.calls, [])
        self.assertIn("balance", err.getvalue())
        self.assertIn("charge-only", err.getvalue())

    def test_flash_default(self) -> None:
        runner = FakeRunner()
        code = tools.main(["flash"], runner=runner)
        self.assertEqual(code, 0)
        self.assertEqual(
            runner.calls,
            [
                (
                    [
                        "pio",
                        "run",
                        "-d",
                        "firmware/balance",
                        "-e",
                        "bala2fire",
                        "-t",
                        "upload",
                        "--upload-port",
                        "COM4",
                    ],
                    tools.ROOT,
                )
            ],
        )

    def test_flash_with_port(self) -> None:
        runner = FakeRunner()
        code = tools.main(["flash", "--port", "COM7"], runner=runner)
        self.assertEqual(code, 0)
        self.assertEqual(
            runner.calls,
            [
                (
                    [
                        "pio",
                        "run",
                        "-d",
                        "firmware/balance",
                        "-e",
                        "bala2fire",
                        "-t",
                        "upload",
                        "--upload-port",
                        "COM7",
                    ],
                    tools.ROOT,
                )
            ],
        )

    def test_flash_with_firmware_and_port(self) -> None:
        runner = FakeRunner()
        code = tools.main(["flash", "charge-only", "--port", "COM5"], runner=runner)
        self.assertEqual(code, 0)
        self.assertEqual(
            runner.calls,
            [
                (
                    [
                        "pio",
                        "run",
                        "-d",
                        "firmware/charge-only",
                        "-e",
                        "bala2fire",
                        "-t",
                        "upload",
                        "--upload-port",
                        "COM5",
                    ],
                    tools.ROOT,
                )
            ],
        )

    def test_flash_unknown_firmware_returns_2_without_running(self) -> None:
        runner = FakeRunner()
        err = io.StringIO()
        with redirect_stderr(err):
            code = tools.main(["flash", "nope"], runner=runner)
        self.assertEqual(code, 2)
        self.assertEqual(runner.calls, [])
        self.assertIn("balance", err.getvalue())

    def test_flash_missing_port_value_returns_2(self) -> None:
        runner = FakeRunner()
        err = io.StringIO()
        with redirect_stderr(err):
            code = tools.main(["flash", "--port"], runner=runner)
        self.assertEqual(code, 2)
        self.assertEqual(runner.calls, [])

    def test_unknown_tool_returns_2(self) -> None:
        runner = FakeRunner()
        err = io.StringIO()
        with redirect_stderr(err):
            code = tools.main(["unknown"], runner=runner)
        self.assertEqual(code, 2)
        self.assertEqual(runner.calls, [])
        self.assertIn("plot", err.getvalue())

    def test_no_args_prints_usage_and_returns_0(self) -> None:
        runner = FakeRunner()
        out = io.StringIO()
        with redirect_stdout(out):
            code = tools.main([], runner=runner)
        self.assertEqual(code, 0)
        self.assertEqual(runner.calls, [])
        text = out.getvalue()
        self.assertIn("tools/serial-plot/", text)
        self.assertIn("plot", text)
        self.assertIn("build", text)
        self.assertIn("flash", text)

    def test_help_flag_prints_usage_and_returns_0(self) -> None:
        runner = FakeRunner()
        out = io.StringIO()
        with redirect_stdout(out):
            code = tools.main(["--help"], runner=runner)
        self.assertEqual(code, 0)
        self.assertEqual(runner.calls, [])
        self.assertIn("list", out.getvalue())

    def test_list_prints_tools_and_returns_0(self) -> None:
        runner = FakeRunner()
        out = io.StringIO()
        with redirect_stdout(out):
            code = tools.main(["list"], runner=runner)
        self.assertEqual(code, 0)
        self.assertEqual(runner.calls, [])
        text = out.getvalue()
        self.assertIn("plot", text)
        self.assertIn("build", text)
        self.assertIn("flash", text)

    def test_runner_exit_code_is_propagated(self) -> None:
        runner = FakeRunner(return_code=3)
        code = tools.main(["build"], runner=runner)
        self.assertEqual(code, 3)

    def test_run_command_uses_subprocess_without_shell(self) -> None:
        fake_completed = MagicMock(returncode=4)
        out = io.StringIO()
        with patch("tools.subprocess.run", return_value=fake_completed) as mock_run:
            with redirect_stdout(out):
                code = tools.run_command(["pio", "run", "-d", "firmware/balance"], tools.ROOT)
        self.assertEqual(code, 4)
        mock_run.assert_called_once_with(
            ["pio", "run", "-d", "firmware/balance"],
            cwd=tools.ROOT,
        )
        self.assertIn("pio run -d firmware/balance", out.getvalue())


if __name__ == "__main__":
    unittest.main()
