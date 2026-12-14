"""PC 키보드로 밸런싱 로봇 조종 명령(#drv1)을 보내는 도구(SCRUM-439).

사용법:
    python tools.py drive [--host bala2-v1.local] [--port 5051] [--url URL]
                          [--speed 0.3] [--turn 90] [--dry-run]

- 50ms마다 지금 목표(v rev/s, w deg/s)를 UDP로 보낸다. 눌린 키가 없으면 (0, 0)을 보낸다.
- 키를 떼면 바로 한 번 더 보내고, 창이 포커스를 잃거나 Space를 누르면 즉시 0을 보낸다.
- Esc·창 닫기 때 0을 3번 보내고 끝낸다.
- 세션 정보(deviceId·bootId)는 대시보드 GET /api/robot/params에서 2초마다 읽는다.
- 조종 목표는 로봇의 안전 게이트를 열지 못한다. 밸런싱 시작은 로봇의 A 길게뿐이다.

표준 라이브러리만 쓴다. HMAC 키는 키 도우미 스크립트(KEY_HELPER)를 실행해 파이프로 값만 받는다.
패킷 조립·서명·순번·목표 계산·응답 파싱은 tkinter 없이 테스트할 수 있는 순수 함수로 둔다.
"""

from __future__ import annotations

import argparse
import contextlib
import hashlib
import hmac
import json
import math
import os
import queue
import socket
import subprocess
import sys
import threading
import time
import urllib.error
import urllib.parse
import urllib.request
from collections.abc import Callable, Iterable, Mapping
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Protocol, TextIO

sys.path.insert(0, str(Path(__file__).resolve().parent))

from tune import DASHBOARD_URL_ENV, DEFAULT_DASHBOARD_URL, PARAMS_API_PATH, resolve_url  # noqa: E402

# ---- 상수 ----

DEFAULT_HOST = "bala2-v1.local"
DEFAULT_PORT = 5051
MAX_SPEED_RPS = 0.3  # 펌웨어 kDriveMaxSpeedRps
MAX_TURN_DPS = 90.0  # 펌웨어 kDriveMaxTurnDps
MAX_PACKET_BYTES = 128  # 펌웨어 kDriveMaxPacketBytes
UINT32_MAX = 4294967295
SEQ_EPOCH = 1_700_000_000  # 순번 시계 기준(초)
SEQ_PER_SEC = 20  # 50ms당 1

SEND_INTERVAL_MS = 50
RELEASE_DELAY_MS = 30  # X11 자동 반복(KeyRelease→KeyPress 쌍) 대비 지연
STOP_REPEAT = 3  # 종료 때 0을 보내는 횟수
POLL_INTERVAL_SEC = 2.0
SESSION_STALE_SEC = 10.0  # 조회 실패가 이 시간을 넘으면 송신을 멈춘다
HTTP_TIMEOUT_SEC = 1.5

HMAC_KEY_NAME = "robot_telemetry_hmac"
# 키 도우미: 공용 시크릿 저장소에서 이 키 하나만 읽어 표준출력에 JSON 한 줄
# {"robot_telemetry_hmac": "<값>"}으로 내는 스크립트(zzal-key 등 기존 *-key 도우미와 같은 방식).
KEY_HELPER = Path.home() / ".claude" / "skills" / "robot-hmac-key" / "get-robot-hmac-key.py"
KEY_HELPER_TIMEOUT_SEC = 15.0
DRY_RUN_SIGNATURE = "hmac256:" + "0" * 64

# tkinter keysym(소문자로 맞춘 값) → 논리 키
KEY_MAP: dict[str, str] = {
    "w": "fwd",
    "up": "fwd",
    "s": "back",
    "down": "back",
    "a": "left",
    "left": "left",
    "d": "right",
    "right": "right",
}


class HmacKeyError(Exception):
    """HMAC 키를 얻지 못했을 때. 메시지에 키 값을 넣지 않는다."""


# ---- 숫자 표기·패킷 ----


def format_speed(v: float) -> str:
    """v_rps 표기: 소수 셋째 자리. -0.000이 나오지 않게 0은 0.000으로 둔다."""
    text = f"{v:.3f}"
    return "0.000" if float(text) == 0.0 else text


def format_turn(w: float) -> str:
    """w_dps 표기: 소수 첫째 자리. -0.0이 나오지 않게 0은 0.0으로 둔다."""
    text = f"{w:.1f}"
    return "0.0" if float(text) == 0.0 else text


def _check_session_field(name: str, value: Any) -> None:
    """device_id·boot_id가 패킷 필드로 쓸 수 있는 값인지 본다(비어 있음·쉼표·제어문자 거부)."""
    if not isinstance(value, str) or not value:
        raise ValueError(f"{name}가 비어 있습니다.")
    for ch in value:
        if ch == "," or ord(ch) < 0x20 or ord(ch) == 0x7F:
            raise ValueError(f"{name}에 쓸 수 없는 문자가 있습니다.")


def sign_canonical(canonical: str, key: str) -> str:
    """마지막 쉼표 앞까지의 문자열(UTF-8)에 HMAC-SHA256을 걸어 소문자 hex로 돌려준다."""
    return hmac.new(key.encode("utf-8"), canonical.encode("utf-8"), hashlib.sha256).hexdigest()


def build_packet(
    device_id: str,
    boot_id: str,
    seq: int,
    v_rps: float,
    w_dps: float,
    key: str | None,
) -> bytes:
    """#drv1 패킷을 만든다. key가 None이면(dry-run) 서명 자리에 0 64개를 넣는다."""
    _check_session_field("device_id", device_id)
    _check_session_field("boot_id", boot_id)
    if not isinstance(seq, int) or seq < 1 or seq > UINT32_MAX:
        raise ValueError(f"순번이 범위(1~{UINT32_MAX})를 벗어났습니다: {seq}")
    if not (math.isfinite(v_rps) and math.isfinite(w_dps)):
        raise ValueError("목표 값은 유한한 수여야 합니다.")
    canonical = f"#drv1,{device_id},{boot_id},{seq},{format_speed(v_rps)},{format_turn(w_dps)}"
    if key is None:
        signature = DRY_RUN_SIGNATURE
    else:
        if not key:
            raise HmacKeyError("HMAC 키가 비어 있습니다.")
        signature = "hmac256:" + sign_canonical(canonical, key)
    packet = f"{canonical},{signature}\n".encode("utf-8")
    if len(packet) > MAX_PACKET_BYTES:
        raise ValueError(f"패킷이 {MAX_PACKET_BYTES}바이트를 넘습니다({len(packet)}바이트).")
    return packet


# ---- 순번 ----


def next_seq(last: int, now: float) -> int:
    """시계 기반 순번. 도구를 다시 켜도 같은 boot_id에서 옛 순번으로 버려지지 않게 한다.

    seq = max(last + 1, int((now - 1_700_000_000) * 20)). 1~uint32 밖이면 ValueError.
    """
    seq = max(last + 1, int((now - SEQ_EPOCH) * SEQ_PER_SEC))
    if seq < 1 or seq > UINT32_MAX:
        raise ValueError(f"순번이 범위(1~{UINT32_MAX})를 벗어났습니다: {seq}")
    return seq


# ---- 목표 계산 ----


def clamp_limits(speed: float, turn: float) -> tuple[float, float, list[str]]:
    """--speed·--turn을 펌웨어 상한으로 자르고 경고 문장 목록을 함께 돌려준다.

    0 이하·유한하지 않은 값은 ValueError.
    """
    if not math.isfinite(speed) or speed <= 0:
        raise ValueError(f"--speed는 0보다 큰 유한한 수여야 합니다: {speed}")
    if not math.isfinite(turn) or turn <= 0:
        raise ValueError(f"--turn은 0보다 큰 유한한 수여야 합니다: {turn}")
    warnings: list[str] = []
    if speed > MAX_SPEED_RPS:
        warnings.append(f"경고: --speed {speed}가 펌웨어 상한 {MAX_SPEED_RPS}보다 커서 상한으로 자릅니다.")
        speed = MAX_SPEED_RPS
    if turn > MAX_TURN_DPS:
        warnings.append(f"경고: --turn {turn}가 펌웨어 상한 {MAX_TURN_DPS}보다 커서 상한으로 자릅니다.")
        turn = MAX_TURN_DPS
    return speed, turn, warnings


def target_from_keys(pressed: Iterable[str], speed: float, turn: float) -> tuple[float, float]:
    """눌린 논리 키 집합 → (v, w). 앞뒤·좌우를 같이 누르면 각각 0. 앞뒤와 회전은 동시에 된다."""
    keys = set(pressed)
    v = 0.0
    if "fwd" in keys and "back" not in keys:
        v = speed
    elif "back" in keys and "fwd" not in keys:
        v = -speed
    w = 0.0
    if "left" in keys and "right" not in keys:
        w = turn  # 왼쪽(반시계) = +
    elif "right" in keys and "left" not in keys:
        w = -turn
    return v, w


def logical_key(keysym: str) -> str | None:
    """tkinter keysym을 논리 키(fwd/back/left/right)로 바꾼다. 조종 키가 아니면 None."""
    return KEY_MAP.get(keysym.lower())


# ---- 대시보드 응답·세션 ----


@dataclass(frozen=True)
class Session:
    device_id: str
    boot_id: str


def parse_params_response(data: Any) -> Session | None:
    """GET /api/robot/params 응답에서 세션을 꺼낸다. 오프라인·값 없음·형식 이상이면 None."""
    if not isinstance(data, dict) or data.get("online") is not True:
        return None
    device_id = data.get("deviceId")
    boot_id = data.get("bootId")
    try:
        _check_session_field("deviceId", device_id)
        _check_session_field("bootId", boot_id)
    except ValueError:
        return None
    return Session(device_id, boot_id)


class SessionTracker:
    """대시보드 조회 결과로 지금 쓸 세션을 정한다(시각을 인자로 받아 테스트한다).

    - 조회 성공·온라인: 그 세션을 쓴다(bootId가 바뀌면 새 값으로 바꾼다. 순번은 이어 간다).
    - 조회 성공·오프라인: 세션 없음(송신 멈춤).
    - 조회 실패: 마지막 성공 뒤 10초까지는 직전 세션을 유지하고, 넘으면 세션 없음.
    """

    def __init__(self) -> None:
        self.session: Session | None = None
        self.offline = False
        self.last_ok: float | None = None
        self.fail_since: float | None = None
        self.last_error: str | None = None

    def on_ok(self, session: Session | None, now: float) -> None:
        self.last_ok = now
        self.fail_since = None
        self.last_error = None
        self.offline = session is None
        self.session = session

    def on_fail(self, error: str, now: float) -> None:
        if self.fail_since is None:
            self.fail_since = now
        self.last_error = error

    def current(self, now: float) -> Session | None:
        if self.session is None:
            return None
        if self.fail_since is not None and self.last_ok is not None:
            if now - self.last_ok > SESSION_STALE_SEC:
                return None
        return self.session

    def status_text(self, now: float) -> str:
        if self.fail_since is not None:
            secs = int(now - self.fail_since)
            stale = " (송신 멈춤)" if self.current(now) is None else ""
            return f"실패 {secs}초{stale}"
        if self.last_ok is None:
            return "조회 중"
        if self.offline:
            return "로봇 오프라인"
        return "정상"


def fetch_params(base_url: str, timeout: float = HTTP_TIMEOUT_SEC) -> Any:
    """대시보드 GET /api/robot/params를 불러 JSON을 돌려준다(작업 스레드에서 부른다)."""
    req = urllib.request.Request(f"{base_url}{PARAMS_API_PATH}", method="GET")
    with urllib.request.urlopen(req, timeout=timeout) as resp:
        raw = resp.read().decode("utf-8", errors="replace")
    return json.loads(raw)


# ---- 비밀키 ----


def parse_key_helper_output(stdout: str) -> str | None:
    """키 도우미 출력(JSON 한 줄)에서 키 값을 꺼낸다. 형식이 맞지 않으면 None."""
    try:
        data = json.loads(stdout)
    except ValueError:
        return None
    if not isinstance(data, dict):
        return None
    value = data.get(HMAC_KEY_NAME)
    return value if isinstance(value, str) and value else None


def default_key_supplier() -> str | None:
    """키 도우미를 실행해 파이프로 키 값만 받는다. 도우미의 출력·오류는 화면에 내지 않는다."""
    if not KEY_HELPER.is_file():
        raise HmacKeyError(f"HMAC 키 없음: 키 도우미가 없습니다({KEY_HELPER}).")
    try:
        completed = subprocess.run(
            [sys.executable, "-I", str(KEY_HELPER)],
            stdin=subprocess.DEVNULL,
            capture_output=True,
            text=True,
            timeout=KEY_HELPER_TIMEOUT_SEC,
        )
    except (OSError, subprocess.SubprocessError) as exc:
        raise HmacKeyError(f"HMAC 키 없음: 키 도우미를 실행하지 못했습니다({type(exc).__name__}).") from None
    if completed.returncode != 0:
        raise HmacKeyError(f"HMAC 키 없음: 키 도우미가 실패했습니다(종료 코드 {completed.returncode}).")
    return parse_key_helper_output(completed.stdout)


def load_hmac_key(supplier: Callable[[], str | None]) -> str:
    """키 공급 함수를 불러 키를 받는다. 없거나 실패하면 HmacKeyError(메시지에 키 값을 넣지 않음)."""
    try:
        key = supplier()
    except HmacKeyError:
        raise
    except Exception as exc:  # noqa: BLE001  예외 문구에 값이 섞일 수 있어 종류 이름만 쓴다
        raise HmacKeyError(
            f"HMAC 키 없음: 키 {HMAC_KEY_NAME}를 읽지 못했습니다({type(exc).__name__})."
        ) from None
    if not isinstance(key, str) or not key:
        raise HmacKeyError(f"HMAC 키 없음: 키 {HMAC_KEY_NAME}가 설정되어 있지 않습니다.")
    return key


# ---- 주소 ----


def resolve_ipv4(host: str, port: int) -> str:
    """--host를 IPv4 주소 하나로 해석한다. 실패하면 OSError."""
    infos = socket.getaddrinfo(host, port, socket.AF_INET, socket.SOCK_DGRAM)
    if not infos:
        raise OSError(f"{host}의 IPv4 주소가 없습니다.")
    return infos[0][4][0]


# ---- 키 상태(지연 해제) ----


class Scheduler(Protocol):
    def after(self, ms: int, func: Callable[[], None]) -> Any: ...

    def after_cancel(self, handle: Any) -> None: ...


class KeyTracker:
    """눌린 논리 키 집합. KeyRelease는 30ms 미뤘다가 그사이 같은 키 KeyPress가 오면 취소한다.

    Windows 자동 반복은 KeyPress만 반복되므로 다시 넣어도 무해하고,
    X11 자동 반복의 KeyRelease→KeyPress 쌍은 지연 중 취소되어 해제로 보지 않는다.
    on_release는 해제가 확정됐을 때 불린다(즉시 송신용).
    """

    def __init__(self, scheduler: Scheduler, on_release: Callable[[], None]) -> None:
        self._scheduler = scheduler
        self._on_release = on_release
        self.pressed: set[str] = set()
        self._pending: dict[str, Any] = {}

    def press(self, key: str) -> None:
        handle = self._pending.pop(key, None)
        if handle is not None:
            self._scheduler.after_cancel(handle)
        self.pressed.add(key)

    def release(self, key: str) -> None:
        if key not in self.pressed:
            return
        old = self._pending.pop(key, None)
        if old is not None:
            self._scheduler.after_cancel(old)
        self._pending[key] = self._scheduler.after(RELEASE_DELAY_MS, lambda: self._commit(key))

    def _commit(self, key: str) -> None:
        self._pending.pop(key, None)
        if key in self.pressed:
            self.pressed.discard(key)
            self._on_release()

    def clear(self) -> None:
        """눌린 키를 모두 잊는다(Space·FocusOut). 대기 중인 해제도 취소한다."""
        for handle in self._pending.values():
            self._scheduler.after_cancel(handle)
        self._pending.clear()
        self.pressed.clear()


# ---- 송신기 ----


class Sender:
    """세션·순번·키를 묶어 패킷을 만들고 보낸다. 실제 소켓 송신은 send_func로 주입한다."""

    def __init__(
        self,
        key: str | None,
        send_func: Callable[[bytes], None] | None,
        clock: Callable[[], float] = time.time,
    ) -> None:
        self._key = key
        self._send_func = send_func  # None이면 dry-run(보내지 않음)
        self._clock = clock
        self.last_seq = 0
        self.sent = 0
        self.errors = 0
        self.last_error: str | None = None
        self.last_packet: bytes | None = None

    def __repr__(self) -> str:  # 키 값이 repr에 나오지 않게 한다
        return f"Sender(last_seq={self.last_seq}, sent={self.sent}, errors={self.errors})"

    def send(self, session: Session | None, v: float, w: float) -> bool:
        """세션이 있으면 패킷 하나를 만들어 보낸다. 보냈으면(dry-run은 만들었으면) True."""
        if session is None:
            return False
        try:
            seq = next_seq(self.last_seq, self._clock())
            packet = build_packet(session.device_id, session.boot_id, seq, v, w, self._key)
        except (ValueError, HmacKeyError) as exc:
            self.errors += 1
            self.last_error = str(exc)
            return False
        self.last_seq = seq
        self.last_packet = packet
        if self._send_func is not None:
            try:
                self._send_func(packet)
            except OSError as exc:
                self.errors += 1
                self.last_error = f"송신 실패: {exc}"
                return False
        self.sent += 1
        self.last_error = None
        return True


# ---- 창(tkinter) ----


def _poll_worker(base_url: str, results: queue.Queue, stop: threading.Event) -> None:
    """작업 스레드: 2초마다 대시보드를 조회해 결과를 큐에 넣는다(메인 스레드를 막지 않음)."""
    while not stop.is_set():
        try:
            data = fetch_params(base_url)
            results.put(("ok", parse_params_response(data)))
        except urllib.error.HTTPError as exc:
            exc.close()
            results.put(("fail", f"HTTP {exc.code}"))
        except urllib.error.URLError as exc:
            results.put(("fail", f"연결 실패: {exc.reason}"))
        except (OSError, ValueError) as exc:
            results.put(("fail", type(exc).__name__))
        stop.wait(POLL_INTERVAL_SEC)


@dataclass
class DriveConfig:
    host: str
    port: int
    address: str | None  # 해석한 IPv4(dry-run에서 해석 실패면 None)
    url: str
    speed: float
    turn: float
    dry_run: bool
    key: str | None = None

    def __repr__(self) -> str:  # 키 값이 repr에 나오지 않게 한다
        return (
            f"DriveConfig(host={self.host!r}, port={self.port}, address={self.address!r}, "
            f"url={self.url!r}, speed={self.speed}, turn={self.turn}, dry_run={self.dry_run})"
        )


DRY_RUN_SESSION = Session("dry-run", "00000000")


def run_gui(cfg: DriveConfig, out: TextIO) -> int:
    """tkinter 창을 띄워 조종한다. 자동 테스트하지 않는다(사용자 확인)."""
    import tkinter as tk

    sock: socket.socket | None = None
    send_func: Callable[[bytes], None] | None = None
    if not cfg.dry_run:
        udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        udp.setblocking(False)
        sock = udp
        target = (cfg.address, cfg.port)

        def send_func(packet: bytes) -> None:
            udp.sendto(packet, target)

    sender = Sender(cfg.key, send_func)
    tracker = SessionTracker()
    results: queue.Queue = queue.Queue()
    stop = threading.Event()
    worker = threading.Thread(target=_poll_worker, args=(cfg.url, results, stop), daemon=True)

    root = tk.Tk()
    title = "밸런싱 로봇 키보드 조종"
    root.title(f"[DRY RUN] {title}" if cfg.dry_run else title)
    root.resizable(False, False)

    big = ("Consolas", 26, "bold")
    v_label = tk.Label(root, font=big, anchor="w", width=20)
    w_label = tk.Label(root, font=big, anchor="w", width=20)
    status_label = tk.Label(root, font=("Consolas", 10), justify="left", anchor="w")
    help_text = (
        "W/↑ 앞   S/↓ 뒤   A/← 왼쪽 회전   D/→ 오른쪽 회전\n"
        "Space 즉시 정지   Esc·창 닫기: 0을 3번 보내고 종료\n"
        "로봇은 A 길게로 밸런싱을 켜야 움직인다\n"
        "창 밖을 누르면(포커스를 잃으면) 정지"
    )
    help_label = tk.Label(root, text=help_text, justify="left", anchor="w", fg="#555555")
    for widget in (v_label, w_label, status_label, help_label):
        widget.pack(fill="x", padx=12, pady=4)

    state: dict[str, Any] = {"target": (0.0, 0.0), "closing": False, "logged": None}

    def current_session(now: float) -> Session | None:
        session = tracker.current(now)
        if session is None and cfg.dry_run:
            return DRY_RUN_SESSION  # dry-run은 대시보드 없이도 화면·로그가 돌게 한다
        return session

    def refresh(now: float) -> None:
        v, w = state["target"]
        v_label.config(text=f"v = {v:+.2f} rev/s", fg="#888888" if v == 0 else "#000000")
        w_label.config(text=f"w = {w:+.0f} deg/s", fg="#888888" if w == 0 else "#000000")
        session = tracker.current(now)
        lines = [
            f"대상: {cfg.host}:{cfg.port} ({cfg.address or '해석 안 됨'})",
            f"device_id: {session.device_id if session else '-'}",
            f"boot_id: {session.boot_id[:8] if session else '-'}",
            f"마지막 순번: {sender.last_seq}   보낸 패킷: {sender.sent}   송신 오류: {sender.errors}",
            f"대시보드: {tracker.status_text(now)}",
        ]
        if tracker.offline:
            lines.append("로봇 오프라인: 보내지 않는다")
        elif session is None and not cfg.dry_run:
            lines.append("세션 없음: 보내지 않는다")
        if sender.last_error:
            lines.append(f"오류: {sender.last_error}")
        status_label.config(text="\n".join(lines))

    def send_now() -> None:
        if state["closing"]:
            return
        v, w = target_from_keys(keys.pressed, cfg.speed, cfg.turn)
        state["target"] = (v, w)
        now = time.time()
        sent = sender.send(current_session(now), v, w)
        if sent and state["logged"] != (v, w):
            state["logged"] = (v, w)
            mode = "[DRY RUN] " if cfg.dry_run else ""
            print(
                f"{mode}목표 v={format_speed(v)} w={format_turn(w)} seq={sender.last_seq}",
                file=out,
                flush=True,
            )
        refresh(now)

    def drain_results() -> None:
        now = time.time()
        while True:
            try:
                kind, payload = results.get_nowait()
            except queue.Empty:
                break
            if kind == "ok":
                tracker.on_ok(payload, now)
            else:
                tracker.on_fail(payload, now)

    def tick() -> None:
        if state["closing"]:
            return
        drain_results()
        send_now()
        root.after(SEND_INTERVAL_MS, tick)

    keys = KeyTracker(root, send_now)

    def close() -> None:
        if state["closing"]:
            return
        keys.clear()
        now = time.time()
        for _ in range(STOP_REPEAT):
            sender.send(current_session(now), 0.0, 0.0)
        state["closing"] = True
        stop.set()
        print(
            f"종료: 0을 {STOP_REPEAT}번 보냄(보낸 패킷 {sender.sent}, 송신 오류 {sender.errors})",
            file=out,
            flush=True,
        )
        root.destroy()

    def on_press(event: Any) -> None:
        sym = event.keysym
        if sym == "space":
            keys.clear()
            send_now()
            return
        if sym == "Escape":
            close()
            return
        key = logical_key(sym)
        if key is not None:
            keys.press(key)

    def on_release(event: Any) -> None:
        key = logical_key(event.keysym)
        if key is not None:
            keys.release(key)

    def on_focus_out(_event: Any) -> None:
        keys.clear()
        send_now()

    root.bind("<KeyPress>", on_press)
    root.bind("<KeyRelease>", on_release)
    root.bind("<FocusOut>", on_focus_out)
    root.protocol("WM_DELETE_WINDOW", close)

    worker.start()
    root.after(0, tick)
    root.focus_force()
    try:
        root.mainloop()
    finally:
        stop.set()
        if sock is not None:
            sock.close()
    return 0


# ---- CLI ----


def _build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="tools.py drive",
        description="PC 키보드로 밸런싱 로봇에 조종 명령(#drv1)을 보낸다(UDP, 50ms 주기).",
    )
    parser.add_argument("--host", default=DEFAULT_HOST, help=f"로봇 주소(기본 {DEFAULT_HOST})")
    parser.add_argument(
        "--port", type=int, default=DEFAULT_PORT, help=f"로봇 조종 UDP 포트(기본 {DEFAULT_PORT})"
    )
    parser.add_argument(
        "--url",
        default=None,
        help=f"대시보드 기본 URL(기본: ${DASHBOARD_URL_ENV} 또는 {DEFAULT_DASHBOARD_URL})",
    )
    parser.add_argument(
        "--speed", type=float, default=MAX_SPEED_RPS, help=f"앞뒤 크기 rev/s(기본·상한 {MAX_SPEED_RPS})"
    )
    parser.add_argument(
        "--turn", type=float, default=MAX_TURN_DPS, help=f"회전 크기 deg/s(기본·상한 {MAX_TURN_DPS})"
    )
    parser.add_argument(
        "--dry-run", action="store_true", help="보내지 않고 화면·로그만 동작(키 없이 실행 가능)"
    )
    return parser


def main(
    argv: list[str] | None = None,
    *,
    environ: Mapping[str, str] | None = None,
    key_supplier: Callable[[], str | None] = default_key_supplier,
    resolver: Callable[[str, int], str] = resolve_ipv4,
    gui: Callable[[DriveConfig, TextIO], int] = run_gui,
    stdout: TextIO | None = None,
    stderr: TextIO | None = None,
) -> int:
    """인자를 해석하고 키·주소를 준비해 창을 띄운다. 종료 코드를 돌려준다."""
    out = sys.stdout if stdout is None else stdout
    err = sys.stderr if stderr is None else stderr
    raw_args = sys.argv[1:] if argv is None else list(argv)

    parser = _build_parser()
    try:
        with contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
            args = parser.parse_args(raw_args)
    except SystemExit as exc:
        return int(exc.code) if isinstance(exc.code, int) else 2

    if not 1 <= args.port <= 65535:
        print(f"오류: --port는 1~65535여야 합니다: {args.port}", file=err)
        return 2

    base_url = resolve_url(args.url, environ=os.environ if environ is None else environ)
    parsed = urllib.parse.urlsplit(base_url)
    if parsed.scheme not in ("http", "https") or not parsed.netloc:
        print(f"오류: 올바른 http/https URL이 아닙니다: {base_url}", file=err)
        return 2

    try:
        speed, turn, warnings = clamp_limits(args.speed, args.turn)
    except ValueError as exc:
        print(f"오류: {exc}", file=err)
        return 2
    for warning in warnings:
        print(warning, file=err)

    key: str | None = None
    if not args.dry_run:
        try:
            key = load_hmac_key(key_supplier)
        except HmacKeyError as exc:
            print(f"오류: {exc}", file=err)
            return 1

    address: str | None
    try:
        address = resolver(args.host, args.port)
    except OSError as exc:
        if args.dry_run:
            print(f"경고: {args.host} 주소를 해석하지 못했습니다({exc}). dry-run이라 계속합니다.", file=err)
            address = None
        else:
            print(
                f"오류: {args.host} 주소를 해석하지 못했습니다({exc}). "
                "시리얼 net: 줄의 ip=<주소>를 --host로 주세요.",
                file=err,
            )
            return 1

    cfg = DriveConfig(
        host=args.host,
        port=args.port,
        address=address,
        url=base_url,
        speed=speed,
        turn=turn,
        dry_run=args.dry_run,
        key=key,
    )
    return gui(cfg, out)


if __name__ == "__main__":
    sys.exit(main())
