"""SeriesBuffer의 시간 창과 값 종류 처리를 확인한다."""

import math

from serial_plot.buffer import SeriesBuffer


def test_window_drops_records_older_than_window() -> None:
    buffer = SeriesBuffer(window_s=1.0)
    for t_s in (0.0, 0.5, 1.2, 2.0):
        buffer.add(t_s, {"tilt": t_s})

    times, values = buffer.series("tilt")

    assert times == [1.2, 2.0]
    assert values == [1.2, 2.0]


def test_none_window_keeps_everything() -> None:
    buffer = SeriesBuffer(window_s=None)
    for t_s in (0.0, 0.5, 1.2, 2.0):
        buffer.add(t_s, {"tilt": t_s})

    times, _values = buffer.series("tilt")

    assert times == [0.0, 0.5, 1.2, 2.0]


def test_string_values_only_come_from_latest() -> None:
    buffer = SeriesBuffer(window_s=None)
    buffer.add(0.0, {"mode": "CHARGING", "tilt": 1.0})
    buffer.add(0.1, {"mode": "WIRED", "tilt": 2.0})

    times, values = buffer.series("mode")

    assert times == []
    assert values == []
    assert buffer.latest("mode") == "WIRED"
    assert buffer.latest("tilt") == 2.0
    assert buffer.latest("none") is None


def test_series_keeps_nan_as_gap() -> None:
    buffer = SeriesBuffer(window_s=None)
    buffer.add(0.0, {"tilt": 1.0})
    buffer.add(0.1, {"tilt": float("nan")})

    times, values = buffer.series("tilt")

    assert times == [0.0, 0.1]
    assert values[0] == 1.0
    assert math.isnan(values[1])
