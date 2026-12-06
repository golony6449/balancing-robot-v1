"""tools.py 실행기 테스트.

실제 명령(특히 기기에 굽는 명령)은 절대 실행하지 않는다. main()에 가짜 실행기를
넘겨 "어떤 명령 목록을 어디서 실행하려 했는지"만 확인한다.
"""

from __future__ import annotations

import contextlib
import io
import sys
import unittest
from pathlib import Path
from unittest import mock

# 레포 루트의 tools.py를 불러온다.
REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

import tools  # noqa: E402


class FakeRunner:
    """받은 (명령 목록, 실행 폴더)를 쌓아 두고 정해진 종료 코드를 돌려주는 가짜 실행기."""

    def __init__(self, returncode: int = 0) -> None:
        self.returncode = returncode
        self.calls: list[tuple[list[str], Path]] = []

    def __call__(self, cmd: list[str], cwd: Path) -> int:
        self.calls.append((list(cmd), Path(cwd)))
        return self.returncode


class ToolsTest(unittest.TestCase):
    def run_main(
        self, argv: list[str], runner: FakeRunner | None = None
    ) -> tuple[int, FakeRunner, str, str]:
        """main()을 돌리고 (종료 코드, 가짜 실행기, 표준 출력, 표준 오류)를 돌려준다."""
        fake = runner if runner is not None else FakeRunner()
        out = io.StringIO()
        err = io.StringIO()
        with contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
            code = tools.main(argv, runner=fake)
        return code, fake, out.getvalue(), err.getvalue()

    def test_root_is_repo_root(self) -> None:
        self.assertEqual(tools.ROOT, REPO_ROOT)
        self.assertTrue((tools.ROOT / "firmware" / "balance" / "platformio.ini").is_file())

    def test_plot_defaults(self) -> None:
        code, runner, _, _ = self.run_main(["plot"])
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

    def test_plot_passes_arguments_through(self) -> None:
        code, runner, _, _ = self.run_main(
            ["plot", "--replay", "x.log", "--png", "y.png"]
        )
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

    def test_plot_help_passes_through(self) -> None:
        code, runner, _, _ = self.run_main(["plot", "-h"])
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
                        "-h",
                    ],
                    tools.ROOT,
                )
            ],
        )

    def test_build_default(self) -> None:
        code, runner, _, _ = self.run_main(["build"])
        self.assertEqual(code, 0)
        self.assertEqual(runner.calls, [(["pio", "run", "-d", "firmware/balance"], tools.ROOT)])

    def test_build_charge_only(self) -> None:
        code, runner, _, _ = self.run_main(["build", "charge-only"])
        self.assertEqual(code, 0)
        self.assertEqual(
            runner.calls, [(["pio", "run", "-d", "firmware/charge-only"], tools.ROOT)]
        )

    def test_build_missing_firmware(self) -> None:
        code, runner, _, err = self.run_main(["build", "nope"])
        self.assertEqual(code, 2)
        self.assertEqual(runner.calls, [])
        self.assertIn("nope", err)
        self.assertIn("balance", err)

    def test_flash_default(self) -> None:
        code, runner, _, _ = self.run_main(["flash"])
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

    def test_flash_port_option(self) -> None:
        code, runner, _, _ = self.run_main(["flash", "--port", "COM7"])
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

    def test_flash_firmware_and_port(self) -> None:
        code, runner, _, _ = self.run_main(["flash", "charge-only", "--port", "COM7"])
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
                        "COM7",
                    ],
                    tools.ROOT,
                )
            ],
        )

    def test_flash_missing_firmware(self) -> None:
        code, runner, _, err = self.run_main(["flash", "nope"])
        self.assertEqual(code, 2)
        self.assertEqual(runner.calls, [])
        self.assertIn("nope", err)
        self.assertIn("charge-only", err)

    def test_flash_port_without_value(self) -> None:
        code, runner, _, err = self.run_main(["flash", "--port"])
        self.assertEqual(code, 2)
        self.assertEqual(runner.calls, [])
        self.assertIn("--port", err)

    def test_unknown_tool(self) -> None:
        code, runner, _, err = self.run_main(["unknown"])
        self.assertEqual(code, 2)
        self.assertEqual(runner.calls, [])
        self.assertIn("unknown", err)
        self.assertIn("plot", err)
        self.assertIn("build", err)
        self.assertIn("flash", err)

    def test_no_arguments_shows_help(self) -> None:
        code, runner, out, _ = self.run_main([])
        self.assertEqual(code, 0)
        self.assertEqual(runner.calls, [])
        self.assertIn("사용법", out)
        self.assertIn("plot", out)

    def test_help_flag(self) -> None:
        for flag in ("-h", "--help"):
            with self.subTest(flag=flag):
                code, runner, out, _ = self.run_main([flag])
                self.assertEqual(code, 0)
                self.assertEqual(runner.calls, [])
                self.assertIn("사용법", out)

    def test_list(self) -> None:
        code, runner, out, _ = self.run_main(["list"])
        self.assertEqual(code, 0)
        self.assertEqual(runner.calls, [])
        for name in ("plot", "build", "flash"):
            self.assertIn(name, out)

    def test_exit_code_passthrough(self) -> None:
        fake = FakeRunner(returncode=3)
        code, runner, _, _ = self.run_main(["build"], runner=fake)
        self.assertEqual(code, 3)
        self.assertEqual(len(runner.calls), 1)

    def test_run_command_uses_list_and_cwd(self) -> None:
        """실제 실행 없이 subprocess.run에 목록과 cwd가 전달되는지 확인한다."""
        completed = mock.Mock(returncode=7)
        with mock.patch("tools.subprocess.run", return_value=completed) as run:
            out = io.StringIO()
            with contextlib.redirect_stdout(out):
                code = tools.run_command(["echo", "hello"], tools.ROOT)
        self.assertEqual(code, 7)
        run.assert_called_once_with(["echo", "hello"], cwd=tools.ROOT, check=False)
        self.assertIn("실행:", out.getvalue())


if __name__ == "__main__":
    unittest.main()
