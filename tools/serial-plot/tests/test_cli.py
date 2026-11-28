"""CLI 재생·오류 처리와 시리얼 공급원을 가짜 객체로 확인한다."""

import time

import pytest

from serial_plot.cli import main
from serial_plot.logfile import LogWriter, read_log
from serial_plot.parse import decode_line, parse_line
from serial_plot.sources import SerialSource

BOOT_LINES = [
    "ets Jul 29 2019 12:21:46",
    "",
    "rst:0x1 (POWERON_RESET),boot:0x17 (SPI_FAST_FLASH_BOOT)",
    "E (227) quad_psram: PSRAM ID read error: 0xffffffff, PSRAM chip not found or not supported",
    "I2C devices: 0x3A 0x68 0x75",
    "imu: enabled",
]
STATUS_LINES = [
    "t=9695 mode=CHARGING ax=-0.015 ay=0.890 az=0.484 gx=-0.12 gy=-1.40 "
    "gz=-0.73 tilt=-61.46 bat=100 chg=1 motor=ok",
    "t=9894 mode=CHARGING ax=-0.035 ay=0.884 az=0.444 gx=-0.06 gy=1.53 "
    "gz=-0.43 tilt=nan bat=100 chg=1 motor=ok",
]
WIRED_LINE = "wired: on"


def _write_sample_log(tmp_path):
    log_path = tmp_path / "logs" / "20261128-233000.log"
    writer = LogWriter(
        log_path, "serial-plot port=COM4 baud=115200 start=2026-11-28T23:30:00"
    )
    for index, line in enumerate([*BOOT_LINES, *STATUS_LINES, WIRED_LINE]):
        writer.write(0.1 * index, line)
    writer.close()
    return log_path


def test_replay_writes_png(tmp_path) -> None:
    log_path = _write_sample_log(tmp_path)
    png_path = tmp_path / "img" / "drift.png"

    code = main(
        ["--replay", str(log_path), "--panels", "tilt;ay,az", "--png", str(png_path)]
    )

    assert code == 0
    assert png_path.stat().st_size > 0


@pytest.mark.parametrize(
    "argv",
    [
        [],
        ["--port", "COM9", "--replay", "x.log"],
    ],
)
def test_port_and_replay_are_required_and_exclusive(argv) -> None:
    with pytest.raises(SystemExit) as excinfo:
        main(argv)
    assert excinfo.value.code == 2


def test_png_requires_replay() -> None:
    with pytest.raises(SystemExit) as excinfo:
        main(["--port", "COM9", "--png", "x.png"])
    assert excinfo.value.code == 2


def test_error_message_is_korean(capsys) -> None:
    with pytest.raises(SystemExit):
        main([])
    assert "지정해 주세요" in capsys.readouterr().err


class FakeSerial:
    """실제 포트 대신 정해 둔 줄을 readline()으로 돌려주는 가짜 객체."""

    def __init__(self, lines: list[bytes]) -> None:
        self._lines = list(lines)
        self._rts = False
        self.open_state: dict[str, object] | None = None
        self.rts_after_open: list[bool] = []
        self.closed = False

    @property
    def rts(self) -> bool:
        return self._rts

    @rts.setter
    def rts(self, value: bool) -> None:
        if self.open_state is not None:
            self.rts_after_open.append(value)
        self._rts = value

    def open(self) -> None:
        self.open_state = {
            "port": self.port,
            "baudrate": self.baudrate,
            "timeout": self.timeout,
            "dtr": self.dtr,
            "rts": self.rts,
        }

    def readline(self) -> bytes:
        if self._lines:
            return self._lines.pop(0)
        time.sleep(0.01)
        return b""

    def close(self) -> None:
        self.closed = True


def test_serial_source_writes_raw_lines_and_drains(tmp_path) -> None:
    sample_lines = [*BOOT_LINES, *STATUS_LINES, WIRED_LINE]
    raw_lines = [f"{line}\r\n".encode("ascii") for line in sample_lines]
    fake = FakeSerial(raw_lines)
    log_path = tmp_path / "live.log"
    writer = LogWriter(log_path, "serial-plot port=COM9 baud=115200")
    source = SerialSource("COM9", 115200, writer, reset=False, opener=lambda: fake)

    source.start()
    drained: list[tuple[float, str]] = []
    deadline = time.monotonic() + 2.0
    while time.monotonic() < deadline and len(drained) < len(raw_lines):
        time.sleep(0.02)
        drained.extend(source.drain())
    source.stop()
    drained.extend(source.drain())

    # DTR/RTS를 open() 전에 정해 두어야 보드가 리셋되지 않는다.
    assert fake.open_state == {
        "port": "COM9",
        "baudrate": 115200,
        "timeout": 0.2,
        "dtr": False,
        "rts": False,
    }
    assert fake.rts_after_open == []
    assert fake.closed

    expected = [decode_line(raw) for raw in raw_lines]
    assert [line for _t_s, line in drained] == expected
    assert any(parse_line(line) is not None for _t_s, line in drained)

    records = read_log(log_path)
    assert [line for _t_s, line in records] == expected


def test_reset_pulses_rts_after_open(tmp_path) -> None:
    fake = FakeSerial([b"t=1 mode=CHARGING\r\n"])
    writer = LogWriter(tmp_path / "reset.log", "serial-plot port=COM9 baud=115200")
    source = SerialSource("COM9", 115200, writer, reset=True, opener=lambda: fake)

    source.start()
    source.stop()

    assert fake.open_state is not None
    assert fake.open_state["rts"] is False
    assert fake.rts_after_open == [True, False]
