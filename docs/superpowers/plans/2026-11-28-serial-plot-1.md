# 2단계 1회차: 시리얼 값을 PC에서 실시간 그래프로 보는 도구

- Jira: SCRUM-349(서브태스크, 큰 일감 SCRUM-341)
- 계획 라벨: `plan-balancing-robot`
- 회차: 1(2단계의 첫 회차. 1단계 계획: `docs/superpowers/plans/2026-11-28-balance-stage1-1.md`)
- 쓰임새: 2단계(드리프트 관찰 SCRUM-371, 오프셋 보정 SCRUM-350, 상보 필터 SCRUM-351·352)에서 펌웨어가 시리얼로 찍는 값을 PC에서 실시간 그래프로 보고, 기록 파일로 남겨 집필 노트용 그림(PNG)을 만든다.

## Global Constraints

- 새 uv 프로젝트를 `tools/serial-plot/`에 만든다. 파이썬 3.12 이상. `uv init --package`(src 레이아웃, 패키지 이름 `serial_plot`)로 만들고 `pyproject.toml`과 `uv.lock`을 커밋한다. pip·venv를 따로 쓰지 않는다.
- 의존성: `pyserial`, `matplotlib`. 개발 의존성: `pytest`(`uv add --dev pytest`).
- 실행 진입점: `pyproject.toml`의 `[project.scripts]`에 `serial-plot = "serial_plot.cli:main"`.
- 검사 명령: `uv run --directory tools/serial-plot pytest -q` (레포 루트에서).
- **시리얼 포트를 실제로 열지 않는다.** 이 세션은 기기에 닿지 않는다. 시리얼 읽기는 테스트에서 가짜 줄 공급원으로 시험한다.
- 테스트는 화면을 띄우지 않는다. matplotlib는 테스트에서 `Agg` 백엔드를 쓴다.
- 사용자에게 보이는 메시지(오류, 도움말)는 한국어로 쓴다. 코드 주석도 한국어.
- 원시 기록 원칙(레포 지식 베이스의 임베디드 원칙): **기록 파일에는 파싱한 값이 아니라 받은 원시 줄과 단조 시각을 남긴다.**
- `firmware/`는 건드리지 않는다.

## 실제 표본

`firmware/balance` 펌웨어가 COM4(115200)로 내보내는 줄이다(`실측`, 2026-11-28). 테스트에 그대로 넣는다.

부팅 직후(ESP32 ROM 로그와 펌웨어 줄이 섞인다):

```
ets Jul 29 2019 12:21:46

rst:0x1 (POWERON_RESET),boot:0x17 (SPI_FAST_FLASH_BOOT)
E (227) quad_psram: PSRAM ID read error: 0xffffffff, PSRAM chip not found or not supported
I2C devices: 0x3A 0x68 0x75
imu: enabled
```

100ms마다 상태 줄:

```
t=9695 mode=CHARGING ax=-0.015 ay=0.890 az=0.484 gx=-0.12 gy=-1.40 gz=-0.73 tilt=-61.46 bat=100 chg=1 motor=ok
t=9894 mode=CHARGING ax=-0.035 ay=0.884 az=0.444 gx=-0.06 gy=1.53 gz=-0.43 tilt=nan bat=100 chg=1 motor=ok
```

B 버튼을 누르면:

```
wired: on
```

기대 파싱 결과(첫 상태 줄):

```python
{"t": 9695.0, "mode": "CHARGING", "ax": -0.015, "ay": 0.890, "az": 0.484,
 "gx": -0.12, "gy": -1.40, "gz": -0.73, "tilt": -61.46, "bat": 100.0, "chg": 1.0, "motor": "ok"}
```

- `tilt=nan`은 `float("nan")`(그래프에서 끊긴 구간으로 보인다).
- `t=`로 시작하지 않는 줄(부팅 로그, `wired: on`, 빈 줄)은 파싱 결과가 `None`이지만 **기록 파일에는 그대로 남는다.**
- 시리얼에서 비ASCII 바이트가 올 수 있다(부팅 직후 실측). 줄 디코딩은 `bytes.decode("ascii", errors="backslashreplace")`로 하고, 끝의 `\r\n`만 떼어 낸다.
- ESP32 보드는 포트를 열 때 DTR/RTS 상태에 따라 리셋될 수 있다(`문헌 기반`, 자동 리셋 회로). 기본은 리셋하지 않게 열고, `--reset`을 주면 RTS를 잠깐 올렸다 내려 부팅 로그부터 받는다.

## 작업

### 작업 1: 파서, 버퍼, 기록 파일

**Files:**
- Create: `tools/serial-plot/pyproject.toml`
- Create: `tools/serial-plot/uv.lock`
- Create: `tools/serial-plot/README.md`
- Create: `tools/serial-plot/src/serial_plot/__init__.py`
- Create: `tools/serial-plot/src/serial_plot/parse.py`
- Create: `tools/serial-plot/src/serial_plot/buffer.py`
- Create: `tools/serial-plot/src/serial_plot/logfile.py`
- Test: `tools/serial-plot/tests/test_parse.py`
- Test: `tools/serial-plot/tests/test_buffer.py`
- Test: `tools/serial-plot/tests/test_logfile.py`
- Modify: `.gitignore` (`tools/serial-plot/logs/` 추가)
- Modify: `CLAUDE.md` ("구성"에 `tools/serial-plot/` 한 줄)

핵심 인터페이스:

```python
# parse.py
Value = float | str

def decode_line(raw: bytes) -> str:
    """시리얼 한 줄(bytes)을 문자열로. ASCII 밖은 backslashreplace, 끝의 \\r\\n만 뗀다."""

def parse_line(line: str) -> dict[str, Value] | None:
    """'t='로 시작하는 상태 줄만 key=value로 나눈다. 아니면 None.
    공백으로 나눈 토큰 중 '='가 없는 것은 무시. 값은 float()가 되면 float('nan' 포함), 아니면 문자열."""

# buffer.py
class SeriesBuffer:
    def __init__(self, window_s: float | None) -> None: ...
        """window_s 초보다 오래된 기록은 버린다. None이면 모두 둔다(재생용)."""
    def add(self, t_s: float, record: dict[str, Value]) -> None: ...
    def series(self, key: str) -> tuple[list[float], list[float]]: ...
        """(시각들, 값들). 그 key가 숫자(float)인 기록만. 없으면 빈 리스트 둘."""
    def latest(self, key: str) -> Value | None: ...
        """가장 최근 기록의 key 값(문자열 포함). 없으면 None."""

# logfile.py
class LogWriter:
    def __init__(self, path: Path, header: str) -> None: ...
        """첫 줄 '# ' + header. 부모 폴더가 없으면 만든다."""
    def write(self, t_s: float, line: str) -> None: ...
        """'{t_s:.6f}\\t{line}\\n'으로 쓰고 바로 flush."""
    def close(self) -> None: ...

def read_log(path: Path) -> list[tuple[float, str]]:
    """'#'로 시작하는 줄은 건너뛰고 (시각, 원시 줄) 목록을 돌려준다. 원시 줄 안의 탭은 그대로 둔다(첫 탭에서만 나눈다)."""
```

테스트(최소):
- "실제 표본"의 두 상태 줄이 기대 파싱 결과와 같다(`tilt=nan`은 `math.isnan`).
- 부팅 로그 각 줄, `wired: on`, 빈 줄은 `None`.
- `decode_line(b"t=1 ax=0.1\r\n") == "t=1 ax=0.1"`, 비ASCII 바이트(`b"\xbd\xd1ok\r\n"`)가 예외 없이 `\\xbd\\xd1ok`로.
- `SeriesBuffer(window_s=1.0)`에 0.0, 0.5, 1.2, 2.0초 기록을 넣으면 `series`에 1.0초 이상(2.0-1.0)만 남는다. `window_s=None`이면 다 남는다. 문자열 값(`mode`)은 `series`에 안 나오고 `latest`로는 나온다.
- `LogWriter`로 쓴 뒤 `read_log`가 같은 (시각, 줄)을 돌려준다(시각은 소수 6자리로 비교). 부팅 로그 줄도 그대로 남는다.

### 작업 2: 실시간 그래프, 재생, PNG 저장 CLI

**Files:**
- Create: `tools/serial-plot/src/serial_plot/sources.py`
- Create: `tools/serial-plot/src/serial_plot/plot.py`
- Create: `tools/serial-plot/src/serial_plot/cli.py`
- Modify: `tools/serial-plot/pyproject.toml` (`[project.scripts]`)
- Modify: `tools/serial-plot/README.md`
- Test: `tools/serial-plot/tests/test_cli.py`
- Test: `tools/serial-plot/tests/test_plot.py`

사용법(README에 그대로):

```
# 실시간 (레포 루트에서)
uv run --directory tools/serial-plot serial-plot --port COM4 --panels "tilt;ay,az;gx,gy,gz"

# 기록 파일 재생해서 PNG로 저장(창을 띄우지 않음)
uv run --directory tools/serial-plot serial-plot --replay logs/20261128-233000.log --panels "tilt;gx,gy,gz" --png ../../docs/journal/img/drift.png
```

옵션:

| 옵션 | 기본 | 뜻 |
|---|---|---|
| `--port` | 없음 | 시리얼 포트(실시간). `--replay`와 둘 중 하나만, 꼭 하나 |
| `--baud` | 115200 | |
| `--reset` | 끔 | 포트를 연 뒤 RTS를 0.1초 올렸다 내려 보드를 리셋 |
| `--replay` | 없음 | 기록 파일 재생 |
| `--panels` | `tilt` | `;`로 패널(위아래 서브플롯)을, `,`로 한 패널 안에 겹칠 키를 나눈다 |
| `--window` | 10 | 실시간 화면에 보일 최근 초 수. 재생에서는 무시(전체) |
| `--log-dir` | `logs` | 실시간 기록 폴더(`--directory` 기준이면 `tools/serial-plot/logs/`). 파일 이름 `YYYYMMDD-HHMMSS.log` |
| `--png` | 없음 | 재생 결과를 PNG로 저장하고 끝낸다(창 없음). `--replay`와만 쓴다 |

핵심 인터페이스:

```python
# sources.py
class SerialSource:
    """백그라운드 스레드로 줄을 읽어 기록 파일에 바로 쓰고, (시각, 줄)을 큐에 넣는다."""
    def __init__(self, port: str, baud: int, writer: LogWriter, reset: bool,
                 opener: Callable[..., Any] = serial.Serial) -> None: ...
    def start(self) -> None: ...
    def drain(self) -> list[tuple[float, str]]: ...   # 큐에 쌓인 것을 모두 꺼낸다(막지 않음)
    def stop(self) -> None: ...                       # 스레드 멈춤, 포트·기록 파일 닫기

def replay_records(path: Path) -> list[tuple[float, str]]: ...  # read_log 그대로

# plot.py
def parse_panels(spec: str) -> list[list[str]]: ...   # "tilt;ay,az" -> [["tilt"], ["ay", "az"]]. 빈 키는 버린다
def render(buffer: SeriesBuffer, panels: list[list[str]], fig=None) -> Figure: ...
    """패널마다 서브플롯 하나, 키마다 선 하나(범례에 키 이름). x축 '시간(s)'.
    제목에 최근 mode와 bat 값(있으면)."""

# cli.py
def main(argv: list[str] | None = None) -> int: ...
```

동작:
- **시리얼 열기**: 리셋하지 않게 `opener()`로 포트 없는 객체를 만들고 `port`, `baudrate`, `timeout=0.2`, `dtr=False`, `rts=False`를 정한 뒤 `open()`한다. `--reset`이면 연 뒤 `rts=True` → 0.1초 → `rts=False`.
- **시각**: 기록 파일과 그래프의 x축은 PC의 `time.monotonic()`에서 시작 시각을 뺀 초다(펌웨어의 `t`가 아니다. 리셋되면 `t`가 0으로 돌아가기 때문).
- **실시간**: 기록 파일 머리글은 `serial-plot port=<포트> baud=<보율> start=<로컬 ISO 시각>`. matplotlib `FuncAnimation`(간격 100ms)으로 매번 `drain()` → `parse_line` → `SeriesBuffer(window_s=--window)`에 넣고 다시 그린다. 창을 닫으면 `stop()`, 시작할 때 기록 파일 경로를 출력한다.
- **재생**: `replay_records` → 전부 파싱해 `SeriesBuffer(window_s=None)`. `--png`면 `Agg`로 `render` 후 `savefig`(부모 폴더 없으면 만든다), 아니면 창으로 보여 준다.
- **오류**: 포트를 못 열면 `serial.SerialException` 메시지를 붙여 한국어로 알리고 종료 코드 1. `--port`·`--replay`를 둘 다 주거나 둘 다 안 주면 argparse 오류(종료 코드 2). `--png`를 `--replay` 없이 주면 오류.

테스트(최소):
- `parse_panels("tilt;ay,az;")` == `[["tilt"], ["ay", "az"]]`.
- 표본 기록 파일(tmp_path에 `LogWriter`로 부팅 로그 + 상태 줄 몇 개)을 `main(["--replay", ..., "--panels", "tilt;ay,az", "--png", out])`으로 돌리면 종료 코드 0, PNG 파일이 생기고 크기가 0보다 크다.
- `main([])`, `main(["--port", "COM9", "--replay", "x.log"])`는 `SystemExit`(코드 2).
- `SerialSource`에 가짜 opener(줄 목록을 `readline()`으로 돌려주는 객체)를 넣고 start → 잠시 뒤 drain → stop 하면, 기록 파일에 모든 줄(부팅 로그 포함)이 남고 drain 결과에 상태 줄이 있다. 가짜 객체에 `dtr=False`, `rts=False`가 `open()` 전에 정해졌는지 확인한다.
- `render`가 패널 수만큼 서브플롯을 만들고 각 서브플롯의 선 개수가 키 개수와 같다.

## Review Focus

1. 기록 파일에 원시 줄(부팅 로그, `wired: on` 포함)과 단조 시각이 남는다. 파싱 실패한 줄을 버리지 않는다.
2. "실제 표본"의 줄이 기대 파싱 결과와 같다. `nan`은 float nan, 문자열 값(`mode`, `motor`)은 그래프에 그리지 않는다.
3. 시리얼은 기본으로 리셋하지 않게 연다(`dtr`·`rts`를 `open()` 전에 False). `--reset`일 때만 RTS를 올렸다 내린다.
4. 테스트가 실제 포트를 열거나 창을 띄우지 않는다(가짜 opener, `Agg`).
5. 실시간 x축이 PC 단조 시각이고, `--window`보다 오래된 값은 버퍼에서 빠진다.
6. `pyproject.toml`·`uv.lock`이 커밋되고 `uv run --directory tools/serial-plot pytest -q`가 통과한다. `firmware/`는 바뀌지 않는다.
