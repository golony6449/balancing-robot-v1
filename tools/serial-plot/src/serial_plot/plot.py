"""그래프 창을 만든다."""

from __future__ import annotations

from matplotlib.figure import Figure

from .buffer import SeriesBuffer


def parse_panels(spec: str) -> list[list[str]]:
    """';'로 패널을, ','로 한 패널 안에 겹칠 키를 나눈다. 빈 키는 버린다."""
    panels: list[list[str]] = []
    for panel_text in spec.split(";"):
        keys = [key.strip() for key in panel_text.split(",") if key.strip()]
        if keys:
            panels.append(keys)
    return panels


def _title(buffer: SeriesBuffer) -> str:
    """최근 mode와 bat 값이 있으면 제목으로 쓴다."""
    parts: list[str] = []
    mode = buffer.latest("mode")
    if mode is not None:
        parts.append(f"mode={mode}")
    battery = buffer.latest("bat")
    if battery is not None:
        battery_text = f"{battery:g}" if isinstance(battery, float) else str(battery)
        parts.append(f"bat={battery_text}")
    return " ".join(parts)


def render(
    buffer: SeriesBuffer, panels: list[list[str]], fig: Figure | None = None
) -> Figure:
    """패널마다 서브플롯 하나, 키마다 선 하나(범례에 키 이름)를 그린다."""
    if fig is None:
        fig = Figure()
    fig.clear()

    axes = fig.subplots(len(panels), 1, sharex=True, squeeze=False)[:, 0]
    for axis, keys in zip(axes, panels):
        for key in keys:
            times, values = buffer.series(key)
            axis.plot(times, values, label=key)
        axis.legend()
        axis.grid(True)

    axes[-1].set_xlabel("시간(s)")

    title = _title(buffer)
    if title:
        fig.suptitle(title)
    return fig
