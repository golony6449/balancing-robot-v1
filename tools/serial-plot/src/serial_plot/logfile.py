"""원시 줄과 단조 시각을 기록 파일에 남기고 다시 읽는다."""

from __future__ import annotations

from pathlib import Path


def _chomp(text: str) -> str:
    """끝의 줄바꿈(\\r\\n) 하나만 뗀다."""
    return text.removesuffix("\n").removesuffix("\r")


class LogWriter:
    """'{단조 시각}\\t{원시 줄}'을 한 줄씩 바로 flush해서 쓴다."""

    def __init__(self, path: Path, header: str) -> None:
        path = Path(path)
        path.parent.mkdir(parents=True, exist_ok=True)
        self._file = path.open("w", encoding="utf-8", newline="")
        self._file.write(f"# {header}\n")
        self._file.flush()

    def write(self, t_s: float, line: str) -> None:
        self._file.write(f"{t_s:.6f}\t{line}\n")
        self._file.flush()

    def close(self) -> None:
        self._file.close()


def read_log(path: Path) -> list[tuple[float, str]]:
    """기록 파일을 읽어 (시각, 원시 줄) 목록을 돌려준다.

    '#'로 시작하는 머리글 줄은 건너뛴다. 원시 줄 안의 탭은 그대로 두고
    첫 탭에서만 시각과 줄을 나눈다.
    """
    records: list[tuple[float, str]] = []
    with Path(path).open("r", encoding="utf-8", newline="") as file:
        for text in file:
            line = _chomp(text)
            if not line or line.startswith("#"):
                continue
            t_text, sep, raw_line = line.partition("\t")
            if not sep:
                continue
            records.append((float(t_text), raw_line))
    return records
