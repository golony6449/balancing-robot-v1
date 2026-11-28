"""시리얼 포트에서 줄을 읽는 공급원과 기록 파일 재생."""

from __future__ import annotations

import queue
import threading
import time
from pathlib import Path
from typing import Any, Callable

import serial

from .logfile import LogWriter, read_log
from .parse import decode_line


class SerialSource:
    """백그라운드 스레드로 줄을 읽어 기록 파일에 바로 쓰고, (시각, 줄)을 큐에 넣는다."""

    def __init__(
        self,
        port: str,
        baud: int,
        writer: LogWriter,
        reset: bool,
        opener: Callable[..., Any] = serial.Serial,
    ) -> None:
        self._port = port
        self._baud = baud
        self._writer = writer
        self._reset = reset
        self._opener = opener
        self._queue: queue.Queue[tuple[float, str]] = queue.Queue()
        self._stop_event = threading.Event()
        self._thread: threading.Thread | None = None
        self._serial: Any = None
        self._start_time = 0.0

    def start(self) -> None:
        self._start_time = time.monotonic()
        self._serial = self._open_port()
        self._thread = threading.Thread(
            target=self._run, name="serial-plot-reader", daemon=True
        )
        self._thread.start()

    def _open_port(self) -> Any:
        # 포트 없는 객체를 만들어 DTR/RTS를 먼저 정한 뒤 연다.
        # 이렇게 해야 ESP32 보드가 포트를 열 때 자동 리셋되지 않는다.
        serial_port = self._opener()
        serial_port.port = self._port
        serial_port.baudrate = self._baud
        serial_port.timeout = 0.2
        serial_port.dtr = False
        serial_port.rts = False
        serial_port.open()
        if self._reset:
            serial_port.rts = True
            time.sleep(0.1)
            serial_port.rts = False
        return serial_port

    def _run(self) -> None:
        while not self._stop_event.is_set():
            try:
                raw = self._serial.readline()
            except (serial.SerialException, OSError):
                break
            if not raw:
                continue
            t_s = time.monotonic() - self._start_time
            line = decode_line(raw)
            self._writer.write(t_s, line)
            self._queue.put((t_s, line))

    def drain(self) -> list[tuple[float, str]]:
        """큐에 쌓인 것을 모두 꺼낸다(막지 않음)."""
        records: list[tuple[float, str]] = []
        while True:
            try:
                records.append(self._queue.get_nowait())
            except queue.Empty:
                return records

    def stop(self) -> None:
        """스레드를 멈추고 포트·기록 파일을 닫는다."""
        self._stop_event.set()
        if self._thread is not None:
            self._thread.join(timeout=1.0)
            self._thread = None
        if self._serial is not None:
            try:
                self._serial.close()
            finally:
                self._serial = None
        self._writer.close()


def replay_records(path: Path) -> list[tuple[float, str]]:
    """기록 파일의 (시각, 원시 줄)을 그대로 돌려준다."""
    return read_log(path)
