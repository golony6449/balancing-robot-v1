"""밸런싱 로봇 실행 중 PID 계수 튜닝 CLI.

홈서버 대시보드 API(`POST /api/robot/params`)를 표준 라이브러리만으로 호출해
로봇의 PID 계수(`kp`, `ki`, `kd`, `target_deg`, `vkp`, `vki`)를 조회·변경·저장·초기화한다.
"""

from __future__ import annotations

import argparse
import contextlib
import json
import math
import os
import sys
import urllib.error
import urllib.parse
import urllib.request
from collections.abc import Mapping
from typing import Any, TextIO

DEFAULT_DASHBOARD_URL = "https://dash.golony.dev"
DASHBOARD_URL_ENV = "ROBOT_DASHBOARD_URL"
DEFAULT_TIMEOUT_SEC = 3.0
PARAMS_API_PATH = "/api/robot/params"

_ERROR_HINTS: dict[str, str] = {
    "invalid_param": "잘못된 파라미터입니다.",
    "out_of_range": "파라미터가 허용 범위를 벗어났습니다.",
    "bad_request": "요청 형식이 올바르지 않습니다.",
    "motors_running": "모터가 동작 중이어서 NVS에 저장할 수 없습니다. 모터를 멈춘 뒤 다시 시도하세요.",
    "robot_offline": "로봇이 오프라인 상태입니다. 로봇 전원과 Wi-Fi 연결을 확인하세요.",
    "hmac_unconfigured": "수신기에 HMAC 서명 키가 설정되지 않았습니다.",
    "receiver_unavailable": "로봇 수신기(robot_receiver)에 연결할 수 없습니다.",
    "ack_timeout": "로봇 응답(ACK) 시간이 초과되었습니다.",
    "nvs_error": "로봇 NVS 저장에 실패했습니다.",
    "robot_error": "로봇에서 명령 처리 오류가 발생했습니다.",
}

_STATUS_HINTS: dict[int, str] = {
    400: "잘못된 요청입니다.",
    409: "현재 로봇 상태에서는 요청을 처리할 수 없습니다.",
    502: "로봇 또는 수신기 처리 중 오류가 발생했습니다.",
    503: "서비스를 사용할 수 없습니다.",
    504: "응답 시간이 초과되었습니다.",
}


def resolve_url(cli_url: str | None, environ: Mapping[str, str] | None = None) -> str:
    """대상 대시보드 기본 URL을 우선순위에 따라 결정한다.

    우선순위: --url 인자 > ROBOT_DASHBOARD_URL 환경변수 > https://dash.golony.dev
    """
    env = os.environ if environ is None else environ
    for candidate in (cli_url, env.get(DASHBOARD_URL_ENV), DEFAULT_DASHBOARD_URL):
        if candidate is not None:
            stripped = candidate.strip()
            if stripped:
                return stripped.rstrip("/")
    return DEFAULT_DASHBOARD_URL


def _build_parser() -> argparse.ArgumentParser:
    """tune 서브커맨드용 argparse 파서를 구성한다."""
    common = argparse.ArgumentParser(add_help=False)
    common.add_argument(
        "--url",
        dest="sub_url",
        metavar="URL",
        default=None,
        help=f"대시보드 기본 URL (기본: ${DASHBOARD_URL_ENV} 또는 {DEFAULT_DASHBOARD_URL})",
    )
    common.add_argument(
        "--timeout",
        dest="sub_timeout",
        metavar="SEC",
        type=float,
        default=None,
        help=f"HTTP 요청 제한 시간(초, 기본: {DEFAULT_TIMEOUT_SEC})",
    )

    parser = argparse.ArgumentParser(
        prog="tools.py tune",
        description="실행 중 밸런싱 로봇 PID 계수를 대시보드 API(/api/robot/params)로 조회·변경·저장한다.",
    )
    parser.add_argument(
        "--url",
        dest="top_url",
        metavar="URL",
        default=None,
        help=f"대시보드 기본 URL (기본: ${DASHBOARD_URL_ENV} 또는 {DEFAULT_DASHBOARD_URL})",
    )
    parser.add_argument(
        "--timeout",
        dest="top_timeout",
        metavar="SEC",
        type=float,
        default=None,
        help=f"HTTP 요청 제한 시간(초, 기본: {DEFAULT_TIMEOUT_SEC})",
    )

    subparsers = parser.add_subparsers(dest="action", required=True, metavar="<명령>")
    subparsers.add_parser("get", parents=[common], help="현재 로봇 PID 계수 조회")

    set_parser = subparsers.add_parser("set", parents=[common], help="RAM의 PID 계수 변경")
    set_parser.add_argument("--kp", type=float, default=None, help="비례 계수 kp")
    set_parser.add_argument("--ki", type=float, default=None, help="적분 계수 ki")
    set_parser.add_argument("--kd", type=float, default=None, help="미분 계수 kd")
    set_parser.add_argument("--target-deg", type=float, default=None, help="목표 균형 각도(deg)")
    set_parser.add_argument("--vkp", type=float, default=None, help="속도 비례 계수 vkp")
    set_parser.add_argument("--vki", type=float, default=None, help="속도 적분(위치) 계수 vki")

    subparsers.add_parser("save", parents=[common], help="현재 RAM 계수를 로봇 NVS에 저장")
    subparsers.add_parser("reset", parents=[common], help="RAM 계수를 0으로 초기화")
    return parser


def _parse_http_error(status: int, body: str) -> str:
    """HTTP 오류 상태 코드와 응답 본문을 한국어 안내 문장으로 변환한다."""
    error_code: str | None = None
    try:
        parsed = json.loads(body)
        if isinstance(parsed, dict) and isinstance(parsed.get("error"), str):
            error_code = parsed["error"]
    except ValueError:
        error_code = None

    if error_code:
        hint = _ERROR_HINTS.get(error_code) or _STATUS_HINTS.get(status) or "요청이 실패했습니다."
        return f"오류 (HTTP {status} {error_code}): {hint}"
    hint = _STATUS_HINTS.get(status) or "요청이 실패했습니다."
    return f"오류 (HTTP {status}): {hint}"


def _format_success(data: dict[str, Any]) -> str:
    """성공 응답 JSON을 1줄 요약 문자열로 바꾼다.

    구 서버 응답에는 `vkp`/`vki`가 없을 수 있으므로 그때는 0.0으로 채운다.
    """
    params = data.get("params")
    if not isinstance(params, dict):
        raise ValueError("응답에 params 객체가 없습니다.")
    rev = int(data["rev"])
    persisted = bool(data.get("persisted", False))
    kp = float(params["kp"])
    ki = float(params["ki"])
    kd = float(params["kd"])
    target_deg = float(params["target_deg"])
    vkp = float(params.get("vkp", 0.0))
    vki = float(params.get("vki", 0.0))
    storage = "[NVS]" if persisted else "[RAM]"
    return (
        f"OK rev={rev} kp={kp:.4f} ki={ki:.4f} kd={kd:.4f} target_deg={target_deg:.4f} "
        f"vkp={vkp:.4f} vki={vki:.4f} {storage}"
    )


def _post_params(endpoint: str, payload: dict[str, Any], timeout: float) -> dict[str, Any]:
    """대시보드 `/api/robot/params`에 JSON POST 요청을 보내고 응답을 파싱한다."""
    body = json.dumps(payload, allow_nan=False).encode("utf-8")
    req = urllib.request.Request(
        endpoint,
        data=body,
        method="POST",
        headers={"Content-Type": "application/json"},
    )
    with urllib.request.urlopen(req, timeout=timeout) as resp:
        raw = resp.read().decode("utf-8", errors="replace")
    data = json.loads(raw)
    if not isinstance(data, dict):
        raise ValueError("응답 JSON이 객체가 아닙니다.")
    return data


def main(
    argv: list[str] | None = None,
    *,
    environ: Mapping[str, str] | None = None,
    stdout: TextIO | None = None,
    stderr: TextIO | None = None,
) -> int:
    """CLI 인자를 해석해 대시보드 API를 호출하고 종료 코드를 반환한다."""
    out_stream = sys.stdout if stdout is None else stdout
    err_stream = sys.stderr if stderr is None else stderr
    raw_args = sys.argv[1:] if argv is None else list(argv)

    parser = _build_parser()
    try:
        with contextlib.redirect_stdout(out_stream), contextlib.redirect_stderr(err_stream):
            args = parser.parse_args(raw_args)
    except SystemExit as exc:
        return int(exc.code) if isinstance(exc.code, int) else 2

    cli_url = args.sub_url if args.sub_url is not None else args.top_url
    base_url = resolve_url(cli_url, environ=environ)
    parsed_url = urllib.parse.urlsplit(base_url)
    if parsed_url.scheme not in ("http", "https") or not parsed_url.netloc:
        print(f"오류: 올바른 http/https URL이 아닙니다: {base_url}", file=err_stream)
        return 2

    timeout = (
        args.sub_timeout
        if args.sub_timeout is not None
        else (args.top_timeout if args.top_timeout is not None else DEFAULT_TIMEOUT_SEC)
    )
    if not math.isfinite(timeout) or timeout <= 0:
        print(f"오류: --timeout은 0보다 큰 유한한 수여야 합니다: {timeout}", file=err_stream)
        return 2

    payload: dict[str, Any] = {
        "action": args.action,
        "source": "cli",
    }
    if args.action == "set":
        params: dict[str, float] = {}
        for flag, key, value in (
            ("--kp", "kp", args.kp),
            ("--ki", "ki", args.ki),
            ("--kd", "kd", args.kd),
            ("--target-deg", "target_deg", args.target_deg),
            ("--vkp", "vkp", args.vkp),
            ("--vki", "vki", args.vki),
        ):
            if value is None:
                continue
            if not math.isfinite(value):
                print(f"오류: {flag} 값은 유한한 실수여야 합니다: {value}", file=err_stream)
                return 2
            params[key] = value
        if not params:
            print(
                "오류: set 명령에는 --kp, --ki, --kd, --target-deg, --vkp, --vki 중 "
                "하나 이상을 지정해야 합니다.",
                file=err_stream,
            )
            return 2
        payload["params"] = params

    endpoint = f"{base_url}{PARAMS_API_PATH}"
    try:
        data = _post_params(endpoint, payload, timeout=timeout)
    except urllib.error.HTTPError as exc:
        try:
            body = exc.read().decode("utf-8", errors="replace")
            status = exc.code
        finally:
            exc.close()
        print(_parse_http_error(status, body), file=err_stream)
        return 1
    except urllib.error.URLError as exc:
        print(f"오류: 대시보드 서버({endpoint})에 연결하지 못했습니다: {exc.reason}", file=err_stream)
        return 1
    except (TimeoutError, OSError) as exc:
        print(f"오류: 대시보드 서버({endpoint})와 통신하지 못했습니다: {exc}", file=err_stream)
        return 1
    except ValueError as exc:
        print(f"오류: 서버 응답을 해석하지 못했습니다: {exc}", file=err_stream)
        return 1

    if data.get("ok") is not True:
        err_code = data.get("error")
        if isinstance(err_code, str) and err_code:
            hint = _ERROR_HINTS.get(err_code, "요청이 실패했습니다.")
            print(f"오류 ({err_code}): {hint}", file=err_stream)
        else:
            print("오류: 서버가 정상 응답(ok=true)을 반환하지 않았습니다.", file=err_stream)
        return 1

    try:
        summary = _format_success(data)
    except (KeyError, TypeError, ValueError) as exc:
        print(f"오류: 서버 응답 형식이 올바르지 않습니다: {exc}", file=err_stream)
        return 1

    print(summary, file=out_stream)
    return 0


if __name__ == "__main__":
    sys.exit(main())
