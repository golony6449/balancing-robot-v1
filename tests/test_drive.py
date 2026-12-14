"""tools/drive.py 단위 테스트(SCRUM-439).

표준 라이브러리만 쓴다. 실제 패킷 송신·창 띄우기·대시보드 호출·키 도우미 실행은 하지 않는다.
키는 명백한 가짜 문자열을 키 공급 함수로 주입한다.
"""

from __future__ import annotations

import hashlib
import hmac
import io
import sys
import unittest
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))

import drive  # noqa: E402

DUMMY_HMAC_KEY = "test-key-439"
DEV = "bala2-v1"
BOOT = "a3f91c20"

# 펌웨어 파서(drive_cmd.cpp, g++로 PC에서 컴파일)가 DUMMY_HMAC_KEY·DEV·BOOT 기준으로 Ok를 낸 패킷.
# 펌웨어 test_drive_cmd의 정상 예시(seq 7, 0.25, -45.5)와 같은 값에 도구 표기 규칙을 적용했다.
FIRMWARE_ACCEPTED = [
    (
        (7, 0.25, -45.5),
        b"#drv1,bala2-v1,a3f91c20,7,0.250,-45.5,"
        b"hmac256:ddb0df9d38cd9a539b9da4ad3395b7be51b71279167baddb39398760fc7cf14e\n",
    ),
    (
        (1, 0.0, 0.0),
        b"#drv1,bala2-v1,a3f91c20,1,0.000,0.0,"
        b"hmac256:fe39dbb5f16f01f2a81bae0135441c5b427206ed51ba35a4c78a548709c12165\n",
    ),
    (
        (4294967295, -0.3, 90.0),
        b"#drv1,bala2-v1,a3f91c20,4294967295,-0.300,90.0,"
        b"hmac256:570149a2a19318b040380433b234f33c8a3f424e1dfb0233599958358cb60145\n",
    ),
]


class PacketTests(unittest.TestCase):
    def test_signature_matches_hmac_module_over_canonical(self):
        packet = drive.build_packet(DEV, BOOT, 42, 0.3, -90.0, DUMMY_HMAC_KEY).decode("utf-8")
        canonical, signature = packet.rstrip("\n").rsplit(",", 1)
        expected = hmac.new(DUMMY_HMAC_KEY.encode(), canonical.encode(), hashlib.sha256).hexdigest()
        self.assertEqual(signature, "hmac256:" + expected)
        self.assertEqual(canonical, "#drv1,bala2-v1,a3f91c20,42,0.300,-90.0")

    def test_matches_packets_accepted_by_firmware_parser(self):
        for (seq, v, w), expected in FIRMWARE_ACCEPTED:
            with self.subTest(seq=seq):
                self.assertEqual(drive.build_packet(DEV, BOOT, seq, v, w, DUMMY_HMAC_KEY), expected)

    def test_shape_seven_fields_newline_and_size(self):
        packet = drive.build_packet(DEV, BOOT, 4294967295, -0.3, -90.0, DUMMY_HMAC_KEY)
        self.assertTrue(packet.endswith(b"\n"))
        self.assertEqual(packet.count(b"\n"), 1)
        self.assertEqual(len(packet.rstrip(b"\n").split(b",")), 7)
        self.assertLessEqual(len(packet), 128)
        hexpart = packet.rstrip(b"\n").split(b",")[6][len(b"hmac256:"):]
        self.assertEqual(len(hexpart), 64)
        self.assertEqual(hexpart, hexpart.lower())

    def test_number_format(self):
        self.assertEqual(drive.format_speed(0.0), "0.000")
        self.assertEqual(drive.format_speed(-0.0), "0.000")
        self.assertEqual(drive.format_speed(-0.0001), "0.000")
        self.assertEqual(drive.format_speed(-0.3), "-0.300")
        self.assertEqual(drive.format_speed(0.3), "0.300")
        self.assertEqual(drive.format_turn(90.0), "90.0")
        self.assertEqual(drive.format_turn(-90.0), "-90.0")
        self.assertEqual(drive.format_turn(-0.0), "0.0")
        self.assertEqual(drive.format_turn(-0.04), "0.0")
        packet = drive.build_packet(DEV, BOOT, 1, -0.0, -0.0, DUMMY_HMAC_KEY)
        self.assertNotIn(b"-0.0", packet)

    def test_dry_run_signature_is_zeros(self):
        packet = drive.build_packet(DEV, BOOT, 1, 0.0, 0.0, None)
        self.assertTrue(packet.endswith(b",hmac256:" + b"0" * 64 + b"\n"))

    def test_rejects_bad_fields_and_oversize(self):
        with self.assertRaises(ValueError):
            drive.build_packet("bad,id", BOOT, 1, 0.0, 0.0, DUMMY_HMAC_KEY)
        with self.assertRaises(ValueError):
            drive.build_packet(DEV, "", 1, 0.0, 0.0, DUMMY_HMAC_KEY)
        with self.assertRaises(ValueError):
            drive.build_packet(DEV, "a\nb", 1, 0.0, 0.0, DUMMY_HMAC_KEY)
        with self.assertRaises(ValueError):
            drive.build_packet(DEV, BOOT, 0, 0.0, 0.0, DUMMY_HMAC_KEY)
        with self.assertRaises(ValueError):
            drive.build_packet(DEV, BOOT, 1, float("nan"), 0.0, DUMMY_HMAC_KEY)
        with self.assertRaises(ValueError):
            drive.build_packet("x" * 40, BOOT, 1, 0.0, 0.0, DUMMY_HMAC_KEY)


class SeqTests(unittest.TestCase):
    def test_clock_based_value(self):
        now = 1_700_000_000 + 1000.0
        self.assertEqual(drive.next_seq(0, now), 20000)
        self.assertEqual(drive.next_seq(0, now + 0.5), 20010)  # 50ms당 1

    def test_same_time_consecutive_calls_increment(self):
        now = 1_800_000_000.0
        first = drive.next_seq(0, now)
        second = drive.next_seq(first, now)
        third = drive.next_seq(second, now)
        self.assertEqual((second, third), (first + 1, first + 2))

    def test_clock_going_back_does_not_decrease(self):
        last = drive.next_seq(0, 1_800_000_000.0)
        self.assertEqual(drive.next_seq(last, 1_799_999_000.0), last + 1)
        self.assertEqual(drive.next_seq(0, 1_600_000_000.0), 1)  # 기준보다 이른 시계도 1 이상

    def test_uint32_overflow_raises(self):
        with self.assertRaises(ValueError):
            drive.next_seq(4294967295, 1_800_000_000.0)
        with self.assertRaises(ValueError):
            drive.next_seq(0, 1_700_000_000 + 4294967296 / 20 + 1)


class TargetTests(unittest.TestCase):
    def test_single_keys(self):
        cases = {
            "fwd": (0.3, 0.0),
            "back": (-0.3, 0.0),
            "left": (0.0, 90.0),
            "right": (0.0, -90.0),
        }
        for key, expected in cases.items():
            with self.subTest(key=key):
                self.assertEqual(drive.target_from_keys({key}, 0.3, 90.0), expected)

    def test_no_keys_is_zero(self):
        self.assertEqual(drive.target_from_keys(set(), 0.3, 90.0), (0.0, 0.0))

    def test_combined_and_cancelled(self):
        self.assertEqual(drive.target_from_keys({"fwd", "left"}, 0.2, 45.0), (0.2, 45.0))
        self.assertEqual(drive.target_from_keys({"back", "right"}, 0.2, 45.0), (-0.2, -45.0))
        self.assertEqual(drive.target_from_keys({"fwd", "back"}, 0.2, 45.0), (0.0, 0.0))
        self.assertEqual(drive.target_from_keys({"left", "right", "fwd"}, 0.2, 45.0), (0.2, 0.0))
        self.assertEqual(drive.target_from_keys({"fwd", "back", "left", "right"}, 0.2, 45.0), (0.0, 0.0))

    def test_keysym_mapping(self):
        for sym, key in (("w", "fwd"), ("W", "fwd"), ("Up", "fwd"), ("s", "back"), ("Down", "back"),
                         ("a", "left"), ("Left", "left"), ("d", "right"), ("Right", "right")):
            with self.subTest(sym=sym):
                self.assertEqual(drive.logical_key(sym), key)
        self.assertIsNone(drive.logical_key("q"))
        self.assertIsNone(drive.logical_key("space"))

    def test_clamp_limits(self):
        self.assertEqual(drive.clamp_limits(0.2, 45.0), (0.2, 45.0, []))
        speed, turn, warnings = drive.clamp_limits(1.0, 200.0)
        self.assertEqual((speed, turn), (0.3, 90.0))
        self.assertEqual(len(warnings), 2)
        for bad in ((0.0, 90.0), (-0.1, 90.0), (0.3, float("inf")), (float("nan"), 90.0)):
            with self.subTest(bad=bad):
                with self.assertRaises(ValueError):
                    drive.clamp_limits(*bad)


class ParamsResponseTests(unittest.TestCase):
    def test_online(self):
        data = {"online": True, "sessionId": "s", "deviceId": DEV, "bootId": BOOT, "latest": None}
        self.assertEqual(drive.parse_params_response(data), drive.Session(DEV, BOOT))

    def test_offline(self):
        self.assertIsNone(drive.parse_params_response({"online": False, "deviceId": DEV, "bootId": BOOT}))

    def test_missing_or_bad_fields(self):
        for data in (
            {"online": True, "deviceId": DEV},
            {"online": True, "bootId": BOOT},
            {"online": True, "deviceId": DEV, "bootId": None},
            {"online": True, "deviceId": DEV, "bootId": ""},
            {"online": True, "deviceId": "a,b", "bootId": BOOT},
            {"online": "yes", "deviceId": DEV, "bootId": BOOT},
            [],
            None,
        ):
            with self.subTest(data=data):
                self.assertIsNone(drive.parse_params_response(data))


class SessionTrackerTests(unittest.TestCase):
    def test_ok_then_boot_change(self):
        t = drive.SessionTracker()
        self.assertIsNone(t.current(0.0))
        self.assertEqual(t.status_text(0.0), "조회 중")
        t.on_ok(drive.Session(DEV, BOOT), 1.0)
        self.assertEqual(t.current(1.0), drive.Session(DEV, BOOT))
        self.assertEqual(t.status_text(1.0), "정상")
        t.on_ok(drive.Session(DEV, "bbbbbbbb"), 3.0)
        self.assertEqual(t.current(3.0), drive.Session(DEV, "bbbbbbbb"))

    def test_offline_stops(self):
        t = drive.SessionTracker()
        t.on_ok(drive.Session(DEV, BOOT), 1.0)
        t.on_ok(None, 3.0)
        self.assertIsNone(t.current(3.0))
        self.assertEqual(t.status_text(3.0), "로봇 오프라인")

    def test_failure_keeps_previous_for_10_seconds(self):
        t = drive.SessionTracker()
        t.on_ok(drive.Session(DEV, BOOT), 100.0)
        t.on_fail("연결 실패", 102.0)
        self.assertEqual(t.current(110.0), drive.Session(DEV, BOOT))
        self.assertEqual(t.status_text(110.0), "실패 8초")
        t.on_fail("연결 실패", 111.0)
        self.assertIsNone(t.current(110.5 + 0.1))
        self.assertIn("송신 멈춤", t.status_text(111.0))
        t.on_ok(drive.Session(DEV, BOOT), 112.0)
        self.assertEqual(t.current(112.0), drive.Session(DEV, BOOT))


class FakeScheduler:
    """tkinter after/after_cancel 대신 쓰는 가짜 스케줄러. run_due로 시간을 흘린다."""

    def __init__(self) -> None:
        self.now = 0
        self._next = 0
        self.jobs: dict[int, tuple[int, Any]] = {}

    def after(self, ms: int, func: Any) -> int:
        self._next += 1
        self.jobs[self._next] = (self.now + ms, func)
        return self._next

    def after_cancel(self, handle: int) -> None:
        self.jobs.pop(handle, None)

    def advance(self, ms: int) -> None:
        self.now += ms
        for handle, (due, func) in sorted(self.jobs.items()):
            if due <= self.now and handle in self.jobs:
                del self.jobs[handle]
                func()


class KeyTrackerTests(unittest.TestCase):
    def setUp(self) -> None:
        self.sched = FakeScheduler()
        self.released = 0
        self.keys = drive.KeyTracker(self.sched, self._on_release)

    def _on_release(self) -> None:
        self.released += 1

    def test_release_commits_after_delay_and_notifies(self):
        self.keys.press("fwd")
        self.keys.release("fwd")
        self.assertIn("fwd", self.keys.pressed)  # 아직 지연 중
        self.sched.advance(drive.RELEASE_DELAY_MS)
        self.assertNotIn("fwd", self.keys.pressed)
        self.assertEqual(self.released, 1)

    def test_x11_autorepeat_pair_is_ignored(self):
        self.keys.press("fwd")
        for _ in range(5):  # X11: KeyRelease→KeyPress 쌍이 반복된다
            self.keys.release("fwd")
            self.sched.advance(1)
            self.keys.press("fwd")
            self.sched.advance(30)
        self.assertIn("fwd", self.keys.pressed)
        self.assertEqual(self.released, 0)

    def test_windows_autorepeat_press_only_is_harmless(self):
        for _ in range(5):
            self.keys.press("left")
        self.assertEqual(self.keys.pressed, {"left"})

    def test_clear_forgets_all_and_cancels_pending(self):
        self.keys.press("fwd")
        self.keys.press("left")
        self.keys.release("left")
        self.keys.clear()
        self.assertEqual(self.keys.pressed, set())
        self.sched.advance(100)
        self.assertEqual(self.released, 0)  # 취소된 해제는 알리지 않는다
        self.assertEqual(self.sched.jobs, {})


class SenderTests(unittest.TestCase):
    def test_sends_signed_packets_and_counts(self):
        sent: list[bytes] = []
        sender = drive.Sender(DUMMY_HMAC_KEY, sent.append, clock=lambda: 1_700_000_000 + 1000.0)
        self.assertTrue(sender.send(drive.Session(DEV, BOOT), 0.3, 0.0))
        self.assertTrue(sender.send(drive.Session(DEV, BOOT), 0.0, 0.0))
        self.assertEqual(sender.sent, 2)
        self.assertEqual(sender.last_seq, 20001)
        self.assertTrue(sent[0].startswith(b"#drv1,bala2-v1,a3f91c20,20000,0.300,0.0,hmac256:"))
        self.assertNotIn(DUMMY_HMAC_KEY, repr(sender))

    def test_no_session_does_not_send(self):
        sent: list[bytes] = []
        sender = drive.Sender(DUMMY_HMAC_KEY, sent.append)
        self.assertFalse(sender.send(None, 0.3, 0.0))
        self.assertEqual(sent, [])

    def test_socket_error_is_counted_and_continues(self):
        calls = {"n": 0}

        def flaky(_packet: bytes) -> None:
            calls["n"] += 1
            if calls["n"] == 1:
                raise OSError("network unreachable")

        sender = drive.Sender(DUMMY_HMAC_KEY, flaky, clock=lambda: 1_800_000_000.0)
        self.assertFalse(sender.send(drive.Session(DEV, BOOT), 0.0, 0.0))
        self.assertEqual(sender.errors, 1)
        self.assertIn("송신 실패", sender.last_error or "")
        self.assertTrue(sender.send(drive.Session(DEV, BOOT), 0.0, 0.0))
        self.assertEqual(sender.sent, 1)
        self.assertIsNone(sender.last_error)

    def test_dry_run_builds_without_sending(self):
        sender = drive.Sender(None, None, clock=lambda: 1_800_000_000.0)
        self.assertTrue(sender.send(drive.Session(DEV, BOOT), 0.0, 0.0))
        self.assertTrue((sender.last_packet or b"").endswith(b"0" * 64 + b"\n"))


class HmacKeyTests(unittest.TestCase):
    def test_supplier_none_or_empty_raises(self):
        for value in (None, ""):
            with self.subTest(value=value):
                with self.assertRaises(drive.HmacKeyError) as ctx:
                    drive.load_hmac_key(lambda v=value: v)
                self.assertIn("HMAC 키 없음", str(ctx.exception))

    def test_supplier_exception_message_does_not_leak_value(self):
        def leaky() -> str:
            raise RuntimeError(f"bad value {DUMMY_HMAC_KEY}")

        with self.assertRaises(drive.HmacKeyError) as ctx:
            drive.load_hmac_key(leaky)
        self.assertNotIn(DUMMY_HMAC_KEY, str(ctx.exception))
        self.assertIsNone(ctx.exception.__cause__)
        self.assertTrue(ctx.exception.__suppress_context__)

    def test_supplier_value_returned(self):
        self.assertEqual(drive.load_hmac_key(lambda: DUMMY_HMAC_KEY), DUMMY_HMAC_KEY)

    def test_key_helper_output_parsing(self):
        self.assertEqual(
            drive.parse_key_helper_output('{"robot_telemetry_hmac": "test-key-439"}\n'), DUMMY_HMAC_KEY
        )
        for text in ("", "not json", "[]", '{"other": "x"}', '{"robot_telemetry_hmac": ""}'):
            with self.subTest(text=text):
                self.assertIsNone(drive.parse_key_helper_output(text))


class MainTests(unittest.TestCase):
    def _run(self, argv: list[str], key_value: Any = DUMMY_HMAC_KEY, resolver: Any = None):
        out, err = io.StringIO(), io.StringIO()
        seen: list[drive.DriveConfig] = []

        def fake_gui(cfg: drive.DriveConfig, _out: Any) -> int:
            seen.append(cfg)
            return 0

        def fake_resolver(_host: str, _port: int) -> str:
            return "192.168.0.50"

        code = drive.main(
            argv,
            environ={},
            key_supplier=lambda: key_value,
            resolver=resolver or fake_resolver,
            gui=fake_gui,
            stdout=out,
            stderr=err,
        )
        return code, seen, out.getvalue(), err.getvalue()

    def test_defaults(self):
        code, seen, _, err = self._run([])
        self.assertEqual(code, 0)
        cfg = seen[0]
        self.assertEqual((cfg.host, cfg.port, cfg.address), ("bala2-v1.local", 5051, "192.168.0.50"))
        self.assertEqual(cfg.url, "https://dash.golony.dev")
        self.assertEqual((cfg.speed, cfg.turn, cfg.dry_run), (0.3, 90.0, False))
        self.assertEqual(cfg.key, DUMMY_HMAC_KEY)
        self.assertNotIn(DUMMY_HMAC_KEY, repr(cfg))
        self.assertEqual(err, "")

    def test_url_priority_uses_tune_rule(self):
        out, err = io.StringIO(), io.StringIO()
        seen: list[drive.DriveConfig] = []
        drive.main(
            [],
            environ={"ROBOT_DASHBOARD_URL": "http://127.0.0.1:8780/"},
            key_supplier=lambda: DUMMY_HMAC_KEY,
            resolver=lambda h, p: "10.0.0.1",
            gui=lambda cfg, _o: seen.append(cfg) or 0,
            stdout=out,
            stderr=err,
        )
        self.assertEqual(seen[0].url, "http://127.0.0.1:8780")
        _, seen2, _, _ = self._run(["--url", "http://example.test"])
        self.assertEqual(seen2[0].url, "http://example.test")

    def test_over_limit_warns_and_clamps(self):
        code, seen, _, err = self._run(["--speed", "0.5", "--turn", "120"])
        self.assertEqual(code, 0)
        self.assertEqual((seen[0].speed, seen[0].turn), (0.3, 90.0))
        self.assertIn("경고", err)

    def test_missing_key_exits_without_window(self):
        code, seen, _, err = self._run([], key_value=None)
        self.assertEqual(code, 1)
        self.assertEqual(seen, [])
        self.assertIn("HMAC 키 없음", err)

    def test_dry_run_needs_no_key_and_tolerates_resolve_failure(self):
        def failing(_h: str, _p: int) -> str:
            raise OSError("not found")

        code, seen, _, err = self._run(["--dry-run"], key_value=None, resolver=failing)
        self.assertEqual(code, 0)
        self.assertTrue(seen[0].dry_run)
        self.assertIsNone(seen[0].key)
        self.assertIsNone(seen[0].address)
        self.assertIn("경고", err)

    def test_resolve_failure_exits_with_hint(self):
        def failing(_h: str, _p: int) -> str:
            raise OSError("not found")

        code, seen, _, err = self._run([], resolver=failing)
        self.assertEqual(code, 1)
        self.assertEqual(seen, [])
        self.assertIn("ip=", err)
        self.assertIn("--host", err)

    def test_bad_arguments_return_2(self):
        for argv in (["--speed", "0"], ["--turn", "-5"], ["--port", "0"], ["--url", "ftp://x"]):
            with self.subTest(argv=argv):
                code, seen, _, _ = self._run(argv)
                self.assertEqual(code, 2)
                self.assertEqual(seen, [])


if __name__ == "__main__":
    unittest.main()
