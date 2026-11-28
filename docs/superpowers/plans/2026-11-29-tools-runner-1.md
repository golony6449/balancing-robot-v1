# 레포 도구 실행기 tools.py

- Jira: SCRUM-373
- 계획 라벨: `plan-balancing-robot`
- 회차: 1

## Global Constraints

- 레포 루트에 `tools.py` 하나. **파이썬 표준 라이브러리만** 쓴다(uv 없이 `python tools.py`로 바로 돈다). 파이썬 3.12 이상.
- 실행: `python tools.py <도구> [인자...]`. 어느 폴더에서 실행해도 경로는 `tools.py`가 있는 폴더(레포 루트) 기준으로 잡는다(`Path(__file__).resolve().parent`).
- 외부 명령은 `subprocess.run(list, cwd=레포 루트)`로 실행하고 그 종료 코드를 그대로 돌려준다. `shell=True`는 쓰지 않는다.
- 사용자에게 보이는 글(도움말, 오류)은 한국어. 주석도 한국어.
- 테스트는 실제 명령을 실행하지 않는다. 실행 함수를 주입받아 가짜 실행기로 "어떤 명령 목록을 어디서 실행하려 했는지"만 확인한다. **테스트에서 기기에 굽는 명령을 실제로 실행하지 않는다.**
- 검사 명령: `python -m unittest discover -s tests -v` (레포 루트에서).
- `firmware/`, `tools/serial-plot/`의 코드는 바꾸지 않는다.

## 실제 표본

지금 레포에서 실제로 쓰는 명령(`실측`, 2026-11-28):

```
uv run --directory tools/serial-plot serial-plot --port COM4 --panels "tilt;ay,az;gx,gy,gz"
uv run --directory tools/serial-plot serial-plot --replay ../../docs/journal/data/2026-11-28-tilt-and-shake.log --panels "tilt;ay,az;gx" --png ../../docs/journal/img/2026-11-28-tilt-and-shake.png
pio run -d firmware/balance
pio run -d firmware/balance -e bala2fire -t upload --upload-port COM4
```

- 펌웨어 폴더: `firmware/balance`, `firmware/charge-only`. 둘 다 `[env:bala2fire]`.
- 기본 포트: `COM4`.
- 주의: `serial-plot`은 `--directory tools/serial-plot`에서 돌기 때문에, 사용자가 준 **상대 경로 인자는 그 폴더 기준**이 된다(위 둘째 줄의 `../../`). `tools.py`는 인자를 고치지 않고 그대로 넘긴다. 이 점을 도움말에 한 줄 적는다.

## 작업

### 작업 1: 도구 실행기

**Files:**
- Create: `tools.py`
- Test: `tests/test_tools.py`
- Modify: `CLAUDE.md` ("구성"에 `tools.py` 한 줄, 사용 예 두세 줄)

핵심 인터페이스:

```python
ROOT: Path  # 레포 루트

Runner = Callable[[list[str], Path], int]   # (명령 목록, 실행 폴더) -> 종료 코드

def run_command(cmd: list[str], cwd: Path) -> int: ...   # 실제 실행(subprocess.run). 시작 전에 실행할 명령을 한 줄 출력

@dataclass(frozen=True)
class Tool:
    name: str
    help: str                                        # 한 줄 설명
    run: Callable[[list[str], Runner], int]          # (남은 인자, 실행기) -> 종료 코드

TOOLS: dict[str, Tool]   # 등록표. 새 도구는 여기에 한 줄 추가

def main(argv: list[str] | None = None, runner: Runner = run_command) -> int: ...
```

도구:

| 이름 | 동작 |
|---|---|
| `list` | 등록된 도구 이름과 설명을 출력. 종료 코드 0 |
| `plot [인자...]` | `uv run --directory tools/serial-plot serial-plot <인자...>`를 레포 루트에서 실행. 인자가 하나도 없으면 `--port COM4 --panels tilt;ay,az;gx,gy,gz`를 기본으로 쓴다 |
| `build [펌웨어]` | `pio run -d firmware/<펌웨어>`. 펌웨어 기본 `balance` |
| `flash [펌웨어] [--port 포트]` | `pio run -d firmware/<펌웨어> -e bala2fire -t upload --upload-port <포트>`. 펌웨어 기본 `balance`, 포트 기본 `COM4` |

- `build`·`flash`의 펌웨어 이름은 `firmware/<이름>/platformio.ini`가 있어야 한다. 없으면 한국어 오류와 함께 있는 펌웨어 목록을 보여 주고 종료 코드 2(명령은 실행하지 않는다).
- 인자 없이(`python tools.py`) 또는 `-h`/`--help`면 사용법과 `list` 결과를 보여 주고 종료 코드 0.
- 모르는 도구 이름이면 한국어 오류 + 도구 목록, 종료 코드 2.
- `plot`에 `-h`를 주면 그대로 serial-plot에 넘긴다(serial-plot의 도움말이 나온다).

테스트(최소, `unittest`, 가짜 실행기는 받은 (cmd, cwd)를 목록에 쌓고 0을 돌려준다):
- `main(["plot"])` → `["uv", "run", "--directory", "tools/serial-plot", "serial-plot", "--port", "COM4", "--panels", "tilt;ay,az;gx,gy,gz"]`, cwd는 `ROOT`.
- `main(["plot", "--replay", "x.log", "--png", "y.png"])` → 기본값 없이 받은 인자만 이어 붙는다.
- `main(["build"])` → `["pio", "run", "-d", "firmware/balance"]`.
- `main(["build", "charge-only"])` → `firmware/charge-only`.
- `main(["flash", "--port", "COM7"])` → `["pio", "run", "-d", "firmware/balance", "-e", "bala2fire", "-t", "upload", "--upload-port", "COM7"]`.
- `main(["flash", "nope"])` → 종료 코드 2, 가짜 실행기가 한 번도 불리지 않음.
- `main(["unknown"])` → 2, `main([])` → 0, `main(["list"])` → 0이고 출력에 `plot`, `build`, `flash`가 있다.
- 실행기가 돌려준 종료 코드(예: 3)가 `main`의 반환값으로 그대로 나온다.

## Review Focus

1. 표준 라이브러리만 쓴다. `shell=True` 없이 명령 목록으로 실행하고, cwd는 레포 루트다.
2. "실제 표본"의 명령과 테스트 기대 명령이 글자 그대로 같다(키 순서, `bala2fire`, `--upload-port`).
3. 없는 펌웨어나 모르는 도구면 명령을 실행하지 않고 종료 코드 2.
4. 테스트가 실제 명령(특히 굽기)을 실행하지 않는다.
5. 새 도구를 `TOOLS`에 한 줄로 더할 수 있는 구조다.
