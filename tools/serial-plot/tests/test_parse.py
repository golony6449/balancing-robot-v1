"""실제 표본 줄로 파서를 확인한다."""

import math

from serial_plot.parse import decode_line, parse_line

FIRST_STATUS = (
    "t=9695 mode=CHARGING ax=-0.015 ay=0.890 az=0.484 gx=-0.12 gy=-1.40 "
    "gz=-0.73 tilt=-61.46 bat=100 chg=1 motor=ok"
)
SECOND_STATUS = (
    "t=9894 mode=CHARGING ax=-0.035 ay=0.884 az=0.444 gx=-0.06 gy=1.53 "
    "gz=-0.43 tilt=nan bat=100 chg=1 motor=ok"
)

# 부팅 직후 실측한 ESP32 ROM 로그와 펌웨어 줄, B 버튼을 눌렀을 때의 줄.
BOOT_LINES = [
    "ets Jul 29 2019 12:21:46",
    "",
    "rst:0x1 (POWERON_RESET),boot:0x17 (SPI_FAST_FLASH_BOOT)",
    "E (227) quad_psram: PSRAM ID read error: 0xffffffff, PSRAM chip not found or not supported",
    "I2C devices: 0x3A 0x68 0x75",
    "imu: enabled",
    "wired: on",
]


def test_status_line_is_parsed_as_expected() -> None:
    assert parse_line(FIRST_STATUS) == {
        "t": 9695.0,
        "mode": "CHARGING",
        "ax": -0.015,
        "ay": 0.890,
        "az": 0.484,
        "gx": -0.12,
        "gy": -1.40,
        "gz": -0.73,
        "tilt": -61.46,
        "bat": 100.0,
        "chg": 1.0,
        "motor": "ok",
    }


def test_nan_tilt_becomes_float_nan() -> None:
    record = parse_line(SECOND_STATUS)
    assert record is not None
    assert math.isnan(record["tilt"])
    assert record["mode"] == "CHARGING"
    assert record["motor"] == "ok"
    assert record["t"] == 9894.0


def test_lines_not_starting_with_t_are_none() -> None:
    for line in BOOT_LINES:
        assert parse_line(line) is None


def test_decode_line_strips_only_line_ending() -> None:
    assert decode_line(b"t=1 ax=0.1\r\n") == "t=1 ax=0.1"
    assert decode_line(b"t=1 ax=0.1\n") == "t=1 ax=0.1"


def test_decode_line_escapes_non_ascii_bytes() -> None:
    assert decode_line(b"\xbd\xd1ok\r\n") == "\\xbd\\xd1ok"
