"""패널 나누기와 그래프 그리기를 확인한다."""

from serial_plot.buffer import SeriesBuffer
from serial_plot.plot import parse_panels, render


def test_parse_panels_splits_panels_and_keys() -> None:
    assert parse_panels("tilt;ay,az;") == [["tilt"], ["ay", "az"]]


def test_render_makes_one_subplot_per_panel_and_one_line_per_key() -> None:
    buffer = SeriesBuffer(window_s=None)
    buffer.add(
        0.0, {"tilt": 1.0, "ay": 0.1, "az": 0.2, "mode": "CHARGING", "bat": 100.0}
    )
    buffer.add(
        1.0, {"tilt": 2.0, "ay": 0.3, "az": 0.4, "mode": "CHARGING", "bat": 99.0}
    )

    fig = render(buffer, [["tilt"], ["ay", "az"]])

    assert len(fig.axes) == 2
    assert len(fig.axes[0].lines) == 1
    assert len(fig.axes[1].lines) == 2
    assert fig.axes[0].lines[0].get_label() == "tilt"
    assert fig.axes[1].lines[0].get_label() == "ay"
    assert fig.axes[1].lines[1].get_label() == "az"
    assert "mode=CHARGING" in fig.get_suptitle()
    assert "bat=99" in fig.get_suptitle()
    assert fig.axes[-1].get_xlabel() == "시간(s)"


def test_string_values_are_not_drawn_as_points() -> None:
    buffer = SeriesBuffer(window_s=None)
    buffer.add(0.0, {"mode": "CHARGING", "motor": "ok"})

    fig = render(buffer, [["mode"]])

    assert list(fig.axes[0].lines[0].get_xdata()) == []
    assert list(fig.axes[0].lines[0].get_ydata()) == []
