"""펌웨어가 시리얼로 보내는 줄을 해석한다."""

from __future__ import annotations

Value = float | str


def decode_line(raw: bytes) -> str:
    """시리얼 한 줄(bytes)을 문자열로 바꾼다.

    ASCII 밖의 바이트는 backslashreplace로 남기고, 끝의 줄바꿈(\\r\\n)만 뗀다.
    """
    text = raw.decode("ascii", errors="backslashreplace")
    return text.removesuffix("\n").removesuffix("\r")


def parse_line(line: str) -> dict[str, Value] | None:
    """'t='로 시작하는 상태 줄을 key=value 사전으로 나눈다. 아니면 None.

    공백으로 나눈 토큰 중 '='가 없는 것은 무시한다. 값은 float()가 되면 float,
    아니면 문자열로 둔다. 'nan'도 float('nan')이 된다.
    """
    if not line.startswith("t="):
        return None

    record: dict[str, Value] = {}
    for token in line.split():
        key, sep, value = token.partition("=")
        if not sep or not key:
            continue
        try:
            record[key] = float(value)
        except ValueError:
            record[key] = value
    return record
