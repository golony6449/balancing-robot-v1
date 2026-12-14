"""tools.py 테스트.

실제 명령(특히 기기에 굽는 명령)은 절대 실행하지 않는다. 실행 함수를 주입받는 구조를 써서
가짜 실행기로 "어떤 명령 목록을 어느 폴더에서 실행하려 했는지"만 확인한다.
"""

import contextlib
import io
import sys
import unittest
from pathlib import Path
from unittest import mock

# 레포 루트의 tools.py를 불러온다(테스트는 어느 폴더에서 불러도 되게 경로를 직접 넣는다).
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

import tools  # noqa: E402  (sys.path를 먼저 넣어야 해서 import를 아래에 둔다)


class FakeRunner:
    """받은 (명령 목록, 실행 폴더)를 쌓아 두고 정해진 종료 코드를 돌려주는 가짜 실행기."""

    def __init__(self, returncode: int = 0) -> None:
        self.calls: list[tuple[list[str], Path]] = []
        self.returncode = returncode

    def __call__(self, cmd: list[str], cwd: Path) -> int:
        self.calls.append((list(cmd), cwd))
        return self.returncode


def run_main(argv: list[str], runner: FakeRunner) -> tuple[int, str, str]:
    """main을 부르면서 표준 출력·오류를 잡아 (종료 코드, stdout, stderr)를 돌려준다."""
    out = io.StringIO()
    err = io.StringIO()
    with contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
        code = tools.main(argv, runner=runner)
    return code, out.getvalue(), err.getvalue()


class PlotTests(unittest.TestCase):
    def test_plot_without_arguments_uses_defaults(self):
        fake = FakeRunner()

        code, _, _ = run_main(["plot"], fake)

        self.assertEqual(code, 0)
        self.assertEqual(
            fake.calls,
            [(
                [
                    "uv", "run", "--directory", "tools/serial-plot", "serial-plot",
                    "--port", "COM4", "--panels", "tilt;ay,az;gx,gy,gz",
                ],
                tools.ROOT,
            )],
        )

    def test_plot_passes_given_arguments_unchanged(self):
        fake = FakeRunner()

        code, _, _ = run_main(["plot", "--replay", "x.log", "--png", "y.png"], fake)

        self.assertEqual(code, 0)
        self.assertEqual(len(fake.calls), 1)
        cmd, cwd = fake.calls[0]
        self.assertEqual(
            cmd,
            [
                "uv", "run", "--directory", "tools/serial-plot", "serial-plot",
                "--replay", "x.log", "--png", "y.png",
            ],
        )
        self.assertEqual(cwd, tools.ROOT)

    def test_plot_replay_sample_matches_real_command(self):
        """실제 표본(2026-11-28) 둘째 줄과 글자 그대로 같은 명령이어야 한다."""
        fake = FakeRunner()

        code, _, _ = run_main(
            [
                "plot",
                "--replay", "../../docs/journal/data/2026-11-28-tilt-and-shake.log",
                "--panels", "tilt;ay,az;gx",
                "--png", "../../docs/journal/img/2026-11-28-tilt-and-shake.png",
            ],
            fake,
        )

        self.assertEqual(code, 0)
        self.assertEqual(
            fake.calls[0][0],
            [
                "uv", "run", "--directory", "tools/serial-plot", "serial-plot",
                "--replay", "../../docs/journal/data/2026-11-28-tilt-and-shake.log",
                "--panels", "tilt;ay,az;gx",
                "--png", "../../docs/journal/img/2026-11-28-tilt-and-shake.png",
            ],
        )

    def test_plot_help_is_passed_through_to_serial_plot(self):
        fake = FakeRunner()

        code, _, _ = run_main(["plot", "-h"], fake)

        self.assertEqual(code, 0)
        self.assertEqual(fake.calls[0][0][-1], "-h")


class BuildTests(unittest.TestCase):
    def test_build_defaults_to_balance(self):
        fake = FakeRunner()

        code, _, _ = run_main(["build"], fake)

        self.assertEqual(code, 0)
        self.assertEqual(fake.calls, [(["pio", "run", "-d", "firmware/balance"], tools.ROOT)])

    def test_build_charge_only(self):
        fake = FakeRunner()

        code, _, _ = run_main(["build", "charge-only"], fake)

        self.assertEqual(code, 0)
        self.assertEqual(
            fake.calls,
            [(["pio", "run", "-d", "firmware/charge-only"], tools.ROOT)],
        )

    def test_build_unknown_firmware_does_not_run_and_returns_2(self):
        fake = FakeRunner()

        code, _, err = run_main(["build", "nope"], fake)

        self.assertEqual(code, 2)
        self.assertEqual(fake.calls, [])
        self.assertIn("nope", err)
        self.assertIn("balance", err)
        self.assertIn("charge-only", err)


class FlashTests(unittest.TestCase):
    def test_flash_defaults_match_real_command(self):
        """실제 표본(2026-11-28) 넷째 줄과 글자 그대로 같은 명령이어야 한다."""
        fake = FakeRunner()

        code, _, _ = run_main(["flash"], fake)

        self.assertEqual(code, 0)
        self.assertEqual(
            fake.calls,
            [(
                [
                    "pio", "run", "-d", "firmware/balance",
                    "-e", "bala2fire", "-t", "upload", "--upload-port", "COM4",
                ],
                tools.ROOT,
            )],
        )

    def test_flash_with_port(self):
        fake = FakeRunner()

        code, _, _ = run_main(["flash", "--port", "COM7"], fake)

        self.assertEqual(code, 0)
        self.assertEqual(
            fake.calls,
            [(
                [
                    "pio", "run", "-d", "firmware/balance",
                    "-e", "bala2fire", "-t", "upload", "--upload-port", "COM7",
                ],
                tools.ROOT,
            )],
        )

    def test_flash_firmware_and_port_in_any_order(self):
        fake = FakeRunner()

        code, _, _ = run_main(["flash", "--port", "COM7", "charge-only"], fake)

        self.assertEqual(code, 0)
        self.assertEqual(
            fake.calls[0][0],
            [
                "pio", "run", "-d", "firmware/charge-only",
                "-e", "bala2fire", "-t", "upload", "--upload-port", "COM7",
            ],
        )

    def test_flash_unknown_firmware_does_not_run_and_returns_2(self):
        fake = FakeRunner()

        code, _, err = run_main(["flash", "nope"], fake)

        self.assertEqual(code, 2)
        self.assertEqual(fake.calls, [])
        self.assertIn("nope", err)

    def test_flash_port_without_value_returns_2_without_running(self):
        fake = FakeRunner()

        code, _, err = run_main(["flash", "--port"], fake)

        self.assertEqual(code, 2)
        self.assertEqual(fake.calls, [])
        self.assertIn("--port", err)


class MainTests(unittest.TestCase):
    def test_no_arguments_shows_usage_and_returns_0(self):
        fake = FakeRunner()

        code, out, _ = run_main([], fake)

        self.assertEqual(code, 0)
        self.assertIn("사용법", out)
        self.assertEqual(fake.calls, [])

    def test_help_returns_0(self):
        fake = FakeRunner()

        for argv in (["-h"], ["--help"]):
            with self.subTest(argv=argv):
                code, out, _ = run_main(argv, fake)
                self.assertEqual(code, 0)
                self.assertIn("사용법", out)
        self.assertEqual(fake.calls, [])

    def test_list_shows_registered_tools(self):
        fake = FakeRunner()

        code, out, _ = run_main(["list"], fake)

        self.assertEqual(code, 0)
        for name in ("plot", "build", "flash", "tune", "drive", "sim"):
            self.assertIn(name, out)
        self.assertEqual(fake.calls, [])

    def test_unknown_tool_returns_2_without_running(self):
        fake = FakeRunner()

        code, _, err = run_main(["unknown"], fake)

        self.assertEqual(code, 2)
        self.assertEqual(fake.calls, [])
        self.assertIn("unknown", err)
        self.assertIn("plot", err)

    def test_runner_exit_code_is_returned_unchanged(self):
        fake = FakeRunner(returncode=3)

        code, _, _ = run_main(["build"], fake)

        self.assertEqual(code, 3)
        self.assertEqual(len(fake.calls), 1)


class RunCommandTests(unittest.TestCase):
    def test_run_command_passes_command_list_and_cwd_without_shell(self):
        """실제 subprocess.run은 부르지 않고(모의 객체), 넘기는 인자만 확인한다."""
        completed = mock.Mock(returncode=5)
        out = io.StringIO()

        with mock.patch.object(tools.subprocess, "run", return_value=completed) as subprocess_run:
            with contextlib.redirect_stdout(out):
                code = tools.run_command(["pio", "run"], tools.ROOT)

        self.assertEqual(code, 5)
        subprocess_run.assert_called_once_with(["pio", "run"], cwd=tools.ROOT)
        _, kwargs = subprocess_run.call_args
        self.assertNotIn("shell", kwargs)
        self.assertIn("pio run", out.getvalue())  # 실행 전에 명령을 한 줄 출력한다


class TuneTests(unittest.TestCase):
    def test_tune_delegates_to_tune_script_with_args(self):
        fake = FakeRunner()

        code, _, _ = run_main(
            ["tune", "set", "--kp", "12.5", "--url", "http://127.0.0.1:8780"],
            fake,
        )

        self.assertEqual(code, 0)
        self.assertEqual(
            fake.calls,
            [(
                [
                    sys.executable,
                    str(tools.ROOT / "tools" / "tune.py"),
                    "set",
                    "--kp",
                    "12.5",
                    "--url",
                    "http://127.0.0.1:8780",
                ],
                tools.ROOT,
            )],
        )

    def test_tune_propagates_exit_code(self):
        fake = FakeRunner(returncode=2)

        code, _, _ = run_main(["tune", "set"], fake)

        self.assertEqual(code, 2)
        self.assertEqual(len(fake.calls), 1)


class DriveTests(unittest.TestCase):
    def test_drive_delegates_to_drive_script_with_args(self):
        fake = FakeRunner()

        code, _, _ = run_main(["drive", "--dry-run", "--host", "192.168.0.50", "--speed", "0.2"], fake)

        self.assertEqual(code, 0)
        self.assertEqual(
            fake.calls,
            [(
                [
                    sys.executable,
                    str(tools.ROOT / "tools" / "drive.py"),
                    "--dry-run",
                    "--host",
                    "192.168.0.50",
                    "--speed",
                    "0.2",
                ],
                tools.ROOT,
            )],
        )

    def test_drive_propagates_exit_code(self):
        fake = FakeRunner(returncode=1)

        code, _, _ = run_main(["drive"], fake)

        self.assertEqual(code, 1)
        self.assertEqual(len(fake.calls), 1)


class SimTests(unittest.TestCase):
    def test_sim_runs_uv_project(self):
        fake = FakeRunner()

        code, _, _ = run_main(["sim", "stand", "--no-show"], fake)

        self.assertEqual(code, 0)
        self.assertEqual(
            fake.calls,
            [(
                ["uv", "run", "--project", "tools/sim", "bala-sim", "stand", "--no-show"],
                tools.ROOT,
            )],
        )


if __name__ == "__main__":
    unittest.main()
