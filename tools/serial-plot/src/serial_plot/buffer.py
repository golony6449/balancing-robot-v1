"""그래프에 그릴 값을 최근 시간 창만큼 들고 있는 버퍼."""

from __future__ import annotations

from .parse import Value


class SeriesBuffer:
    """(시각, 기록)을 시간 순서대로 쌓고, 창(window)보다 오래된 것은 버린다."""

    def __init__(self, window_s: float | None) -> None:
        self._window_s = window_s
        self._records: list[tuple[float, dict[str, Value]]] = []

    def add(self, t_s: float, record: dict[str, Value]) -> None:
        self._records.append((t_s, record))
        if self._window_s is not None:
            cutoff = t_s - self._window_s
            self._records = [
                (record_t, record_value)
                for record_t, record_value in self._records
                if record_t >= cutoff
            ]

    def series(self, key: str) -> tuple[list[float], list[float]]:
        """그 key가 숫자(float)인 기록만 (시각들, 값들)로 돌려준다."""
        times: list[float] = []
        values: list[float] = []
        for t_s, record in self._records:
            value = record.get(key)
            if isinstance(value, float):
                times.append(t_s)
                values.append(value)
        return times, values

    def latest(self, key: str) -> Value | None:
        """가장 최근 기록의 key 값(문자열 포함). 없으면 None."""
        for _t_s, record in reversed(self._records):
            if key in record:
                return record[key]
        return None
