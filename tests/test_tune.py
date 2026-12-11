"""tools/tune.py 단위 테스트.

외부 패키지 없이 파이썬 표준 라이브러리(unittest, http.server)만 사용해
로컬 목 HTTP 서버와 통신하며 CLI 인자 처리, URL 우선순위, 오류 코드 매핑을 검증한다.
"""

from __future__ import annotations

import io
import json
import socket
import sys
import threading
import unittest
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parents[1]
TOOLS_DIR = ROOT / "tools"
sys.path.insert(0, str(TOOLS_DIR))

import tune  # noqa: E402


class _MockServer:
    """요청을 기록하고 미리 정한 상태·JSON 응답을 돌려주는 로컬 목 HTTP 서버."""

    def __init__(self) -> None:
        self.requests: list[dict[str, Any]] = []
        self.status_code: int = 200
        self.response_body: dict[str, Any] = {
            "ok": True,
            "rev": 1,
            "persisted": False,
            "params": {
                "kp": 0.0,
                "ki": 0.0,
                "kd": 0.0,
                "target_deg": 0.0,
                "vkp": 0.0,
                "vki": 0.0,
            },
        }
        owner = self

        class Handler(BaseHTTPRequestHandler):
            def do_POST(self) -> None:  # noqa: N802
                length = int(self.headers.get("Content-Length", "0"))
                raw_body = self.rfile.read(length).decode("utf-8")
                owner.requests.append(
                    {
                        "path": self.path,
                        "content_type": self.headers.get("Content-Type"),
                        "json": json.loads(raw_body),
                    }
                )
                encoded = json.dumps(owner.response_body).encode("utf-8")
                self.send_response(owner.status_code)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(encoded)))
                self.end_headers()
                self.wfile.write(encoded)

            def log_message(self, format: str, *args: Any) -> None:  # noqa: A002
                return

        self._server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
        self._thread = threading.Thread(target=self._server.serve_forever, daemon=True)
        self._thread.start()

    @property
    def base_url(self) -> str:
        host, port = self._server.server_address
        return f"http://{host}:{port}"

    def close(self) -> None:
        self._server.shutdown()
        self._server.server_close()
        self._thread.join(timeout=2.0)


def _run_tune(
    argv: list[str],
    *,
    environ: dict[str, str] | None = None,
) -> tuple[int, str, str]:
    out = io.StringIO()
    err = io.StringIO()
    code = tune.main(argv, environ={} if environ is None else environ, stdout=out, stderr=err)
    return code, out.getvalue(), err.getvalue()


class ResolveUrlTests(unittest.TestCase):
    def test_resolve_url_priority(self) -> None:
        self.assertEqual(
            tune.resolve_url(
                "http://127.0.0.1:8780/",
                {tune.DASHBOARD_URL_ENV: "https://env.example.com/"},
            ),
            "http://127.0.0.1:8780",
        )
        self.assertEqual(
            tune.resolve_url(
                None,
                {tune.DASHBOARD_URL_ENV: "https://env.example.com///"},
            ),
            "https://env.example.com",
        )
        self.assertEqual(
            tune.resolve_url(None, {}),
            tune.DEFAULT_DASHBOARD_URL,
        )
        self.assertEqual(
            tune.resolve_url("   ", {tune.DASHBOARD_URL_ENV: ""}),
            tune.DEFAULT_DASHBOARD_URL,
        )


class TuneCliTests(unittest.TestCase):
    def setUp(self) -> None:
        self.mock_server = _MockServer()

    def tearDown(self) -> None:
        self.mock_server.close()

    def test_tune_get_posts_cli_action_and_formats_output(self) -> None:
        for persisted, expected_tag in ((False, "[RAM]"), (True, "[NVS]")):
            with self.subTest(persisted=persisted):
                self.mock_server.requests.clear()
                self.mock_server.response_body = {
                    "ok": True,
                    "rev": 3,
                    "persisted": persisted,
                    "params": {
                        "kp": 12.5,
                        "ki": 0.1,
                        "kd": 0.45,
                        "target_deg": -0.3,
                        "vkp": 2.5,
                        "vki": 0.5,
                    },
                }

                code, out, err = _run_tune(["get", "--url", self.mock_server.base_url])

                self.assertEqual(code, 0, msg=err)
                self.assertEqual(err, "")
                self.assertEqual(
                    out.strip(),
                    f"OK rev=3 kp=12.5000 ki=0.1000 kd=0.4500 target_deg=-0.3000 "
                    f"vkp=2.5000 vki=0.5000 {expected_tag}",
                )
                self.assertEqual(len(self.mock_server.requests), 1)
                req = self.mock_server.requests[0]
                self.assertEqual(req["path"], "/api/robot/params")
                self.assertEqual(req["content_type"], "application/json")
                self.assertEqual(req["json"], {"action": "get", "source": "cli"})

    def test_tune_set_partial_and_full_params(self) -> None:
        self.mock_server.response_body = {
            "ok": True,
            "rev": 4,
            "persisted": False,
            "params": {
                "kp": 12.5,
                "ki": 0.0,
                "kd": 0.0,
                "target_deg": -0.3,
                "vkp": 2.5,
                "vki": 0.5,
            },
        }

        code, out, err = _run_tune(
            ["set", "--kp", "12.5", "--target-deg", "-0.3", "--url", self.mock_server.base_url]
        )

        self.assertEqual(code, 0, msg=err)
        self.assertIn("rev=4", out)
        self.assertIn("vkp=2.5000 vki=0.5000", out)
        self.assertEqual(
            self.mock_server.requests[0]["json"],
            {
                "action": "set",
                "source": "cli",
                "params": {"kp": 12.5, "target_deg": -0.3},
            },
        )

        self.mock_server.requests.clear()
        code, out, err = _run_tune(
            [
                "set",
                "--kp", "10",
                "--ki", "0.2",
                "--kd", "0.5",
                "--target-deg", "0.1",
                "--vkp", "2.5",
                "--vki", "0.5",
                "--url", self.mock_server.base_url,
            ]
        )
        self.assertEqual(code, 0, msg=err)
        self.assertIn("vkp=2.5000 vki=0.5000", out)
        self.assertEqual(
            self.mock_server.requests[0]["json"]["params"],
            {"kp": 10.0, "ki": 0.2, "kd": 0.5, "target_deg": 0.1, "vkp": 2.5, "vki": 0.5},
        )

    def test_tune_set_vkp_vki_alone(self) -> None:
        self.mock_server.response_body = {
            "ok": True,
            "rev": 7,
            "persisted": False,
            "params": {
                "kp": 50.0,
                "ki": 1.0,
                "kd": 2.0,
                "target_deg": 2.0,
                "vkp": 2.5,
                "vki": 0.5,
            },
        }

        # --vkp 단독
        code, out, err = _run_tune(["set", "--vkp", "2.5", "--url", self.mock_server.base_url])
        self.assertEqual(code, 0, msg=err)
        self.assertIn("vkp=2.5000 vki=0.5000", out)
        self.assertEqual(
            self.mock_server.requests[0]["json"],
            {"action": "set", "source": "cli", "params": {"vkp": 2.5}},
        )

        # --vki 단독
        self.mock_server.requests.clear()
        code, out, err = _run_tune(["set", "--vki", "0.5", "--url", self.mock_server.base_url])
        self.assertEqual(code, 0, msg=err)
        self.assertIn("vkp=2.5000 vki=0.5000", out)
        self.assertEqual(
            self.mock_server.requests[0]["json"],
            {"action": "set", "source": "cli", "params": {"vki": 0.5}},
        )

    def test_tune_old_server_response_without_vkp_vki_falls_back_to_zero(self) -> None:
        # 구 서버(SCRUM-363)는 params에 vkp/vki를 넣지 않는다. 요약 줄은 0.0으로 채운다.
        self.mock_server.response_body = {
            "ok": True,
            "rev": 8,
            "persisted": False,
            "params": {"kp": 12.5, "ki": 0.1, "kd": 0.45, "target_deg": -0.3},
        }

        code, out, err = _run_tune(["get", "--url", self.mock_server.base_url])

        self.assertEqual(code, 0, msg=err)
        self.assertEqual(
            out.strip(),
            "OK rev=8 kp=12.5000 ki=0.1000 kd=0.4500 target_deg=-0.3000 "
            "vkp=0.0000 vki=0.0000 [RAM]",
        )

    def test_tune_set_without_any_param_returns_2_without_http(self) -> None:
        code, _, err = _run_tune(["set", "--url", self.mock_server.base_url])

        self.assertEqual(code, 2)
        self.assertEqual(self.mock_server.requests, [])
        self.assertIn("지정", err)
        self.assertIn("--vkp", err)
        self.assertIn("--vki", err)

    def test_tune_save_and_reset(self) -> None:
        self.mock_server.response_body = {
            "ok": True,
            "rev": 5,
            "persisted": True,
            "params": {
                "kp": 12.5,
                "ki": 0.1,
                "kd": 0.45,
                "target_deg": -0.3,
                "vkp": 2.5,
                "vki": 0.5,
            },
        }
        code, out, err = _run_tune(["save", "--url", self.mock_server.base_url])
        self.assertEqual(code, 0, msg=err)
        self.assertIn("[NVS]", out)
        self.assertIn("vkp=2.5000 vki=0.5000", out)
        self.assertEqual(self.mock_server.requests[0]["json"], {"action": "save", "source": "cli"})

        self.mock_server.requests.clear()
        self.mock_server.response_body = {
            "ok": True,
            "rev": 6,
            "persisted": False,
            "params": {
                "kp": 0.0,
                "ki": 0.0,
                "kd": 0.0,
                "target_deg": 0.0,
                "vkp": 0.0,
                "vki": 0.0,
            },
        }
        code, out, err = _run_tune(["reset", "--url", self.mock_server.base_url])
        self.assertEqual(code, 0, msg=err)
        self.assertIn("[RAM]", out)
        self.assertIn("vkp=0.0000 vki=0.0000", out)
        self.assertEqual(self.mock_server.requests[0]["json"], {"action": "reset", "source": "cli"})

    def test_tune_uses_env_url_and_top_level_url(self) -> None:
        code, _, err = _run_tune(
            ["get"],
            environ={tune.DASHBOARD_URL_ENV: self.mock_server.base_url},
        )
        self.assertEqual(code, 0, msg=err)
        self.assertEqual(len(self.mock_server.requests), 1)

        self.mock_server.requests.clear()
        code, _, err = _run_tune(["--url", self.mock_server.base_url, "get"])
        self.assertEqual(code, 0, msg=err)
        self.assertEqual(len(self.mock_server.requests), 1)

    def test_tune_rejects_nan_inf_client_side(self) -> None:
        for argv in (
            ["set", "--kp", "nan", "--url", self.mock_server.base_url],
            ["set", "--ki", "inf", "--url", self.mock_server.base_url],
            ["set", "--kd=-inf", "--url", self.mock_server.base_url],
            ["set", "--target-deg", "NaN", "--url", self.mock_server.base_url],
            ["set", "--vkp", "nan", "--url", self.mock_server.base_url],
            ["set", "--vki", "inf", "--url", self.mock_server.base_url],
            ["set", "--vki=-inf", "--url", self.mock_server.base_url],
        ):
            with self.subTest(argv=argv):
                code, _, err = _run_tune(argv)
                self.assertEqual(code, 2)
                self.assertEqual(self.mock_server.requests, [])
                self.assertNotEqual(err.strip(), "")

    def test_tune_rejects_invalid_timeout_or_url_client_side(self) -> None:
        for argv in (
            ["get", "--timeout", "0", "--url", self.mock_server.base_url],
            ["get", "--timeout", "nan", "--url", self.mock_server.base_url],
            ["get", "--url", "ftp://127.0.0.1:8780"],
        ):
            with self.subTest(argv=argv):
                code, _, err = _run_tune(argv)
                self.assertEqual(code, 2)
                self.assertEqual(self.mock_server.requests, [])
                self.assertNotEqual(err.strip(), "")

    def test_tune_maps_server_error_codes_to_nonzero_exit(self) -> None:
        cases = (
            (400, {"error": "invalid_param"}, "invalid_param"),
            (400, {"error": "out_of_range"}, "out_of_range"),
            (409, {"error": "motors_running"}, "motors_running"),
            (503, {"error": "robot_offline"}, "robot_offline"),
            (504, {"error": "ack_timeout"}, "ack_timeout"),
        )
        for status, body, expected_token in cases:
            with self.subTest(status=status, body=body):
                self.mock_server.status_code = status
                self.mock_server.response_body = body

                code, out, err = _run_tune(["get", "--url", self.mock_server.base_url])

                self.assertEqual(code, 1)
                self.assertEqual(out, "")
                self.assertIn("오류", err)
                self.assertIn(str(status), err)
                self.assertIn(expected_token, err)

    def test_tune_connection_failure_returns_1_with_korean_message(self) -> None:
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
            sock.bind(("127.0.0.1", 0))
            closed_port = sock.getsockname()[1]

        code, out, err = _run_tune(
            ["get", "--url", f"http://127.0.0.1:{closed_port}", "--timeout", "0.5"]
        )

        self.assertEqual(code, 1)
        self.assertEqual(out, "")
        self.assertIn("연결", err)

    def test_tune_help_returns_0(self) -> None:
        code, out, err = _run_tune(["-h"])

        self.assertEqual(code, 0)
        self.assertEqual(err, "")
        self.assertIn("tools.py tune", out)


if __name__ == "__main__":
    unittest.main()
