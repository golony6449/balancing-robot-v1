"""기록 파일이 원시 줄과 단조 시각을 그대로 보존하는지 확인한다."""

import pytest

from serial_plot.logfile import LogWriter, read_log


def test_roundtrip_keeps_raw_lines_and_time(tmp_path) -> None:
    log_path = tmp_path / "logs" / "sample.log"
    header = "serial-plot port=COM4 baud=115200 start=2026-11-28T23:30:00"
    lines = [
        (0.0, "ets Jul 29 2019 12:21:46"),
        (0.012345, ""),
        (0.1, "I2C devices: 0x3A 0x68 0x75"),
        (0.2, "imu: enabled"),
        (0.3, "wired: on"),
        (
            0.4,
            "t=9695 mode=CHARGING ax=-0.015 ay=0.890 az=0.484 gx=-0.12 "
            "gy=-1.40 gz=-0.73 tilt=-61.46 bat=100 chg=1 motor=ok",
        ),
    ]

    writer = LogWriter(log_path, header)
    try:
        for t_s, line in lines:
            writer.write(t_s, line)
    finally:
        writer.close()

    records = read_log(log_path)

    assert len(records) == len(lines)
    for (expected_t, expected_line), (actual_t, actual_line) in zip(lines, records):
        assert actual_t == pytest.approx(expected_t, abs=1e-6)
        assert actual_line == expected_line

    assert log_path.read_text(encoding="utf-8").startswith(f"# {header}\n")


def test_tabs_inside_raw_line_are_kept(tmp_path) -> None:
    log_path = tmp_path / "tab.log"
    writer = LogWriter(log_path, "header")
    writer.write(1.5, "weird\tline")
    writer.close()

    assert read_log(log_path) == [(1.5, "weird\tline")]
