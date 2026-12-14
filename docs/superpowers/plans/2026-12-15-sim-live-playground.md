# 시뮬레이터 실시간 놀이터 (SCRUM-455) 구현 계획

> **For agentic workers:** `junior-selector` 판단 후 주니어(`ds-loop.py`)가 작업 1~2를 순서대로 구현한다. 검증은 Qwen. 단계는 체크박스(`- [ ]`)로 추적한다.

**Goal:** 454 시뮬의 한 틱 진행을 `Simulation` 클래스로 빼내 배치 실행과 공유하고, 그 위에 matplotlib 실시간 놀이터(`python tools.py sim --live`)를 만든다.

**Architecture:** `bala_sim/simulation.py`의 `Simulation`이 물리 5스텝 + 제어 1틱 + 시작 처리 + 조종 재전송 + 밀기를 한 틱씩 진행한다. `runner.run()`은 시나리오대로 `Simulation`을 돌리는 얇은 함수가 되고(출력 동일), `bala_sim/live.py`는 matplotlib 타이머로 실제 시간 × 배속만큼 `Simulation`을 진행하며 로봇 그림·그래프·슬라이더·키를 다룬다.

**Tech Stack:** Python 3.12+, matplotlib(기존 의존성, `matplotlib.widgets.Slider`, `fig.canvas.new_timer`, `mpl_connect`), pytest, 454의 `Controller`(ctypes).

**Spec:** `docs/superpowers/specs/2026-12-15-sim-live-playground-design.md` (앞 일감 설계: `docs/superpowers/specs/2026-12-14-pc-simulator-design.md`)

## Global Constraints

- 펌웨어 소스(`firmware/balance/**`)를 고치지 않는다. 제어는 기존 `Controller`로만 부른다.
- 새 의존성을 추가하지 않는다(`tools/sim/pyproject.toml`·`uv.lock` 변경 금지).
- 실행 루프는 `Simulation` 한 벌만 둔다. `runner.run()`과 `live.py`가 같이 쓴다.
- `runner.run()`의 출력(`runner.COLUMNS` 행 목록)은 리팩터링 전과 같아야 한다.
- 놀이터 상수: 밀기 0.35N·0.1초, 조종 ±0.3 rev/s·±90 deg/s, 배속 단계 `(0.25, 0.5, 1.0, 2.0)` 기본 1.0, 한 프레임 최대 40틱, 그래프 창 5초, 슬라이더 범위 `kp 0~150, ki 0~10, kd 0~10, target_deg -5~5, vkp 0~60, vki 0~20`, 초기값 `Gains()` 기본(NVS 계수).
- 사용자에게 보이는 글(창 제목, 상태 글, CLI 메시지)과 주석은 한국어. 한글 글꼴은 454 `plot.py`가 쓰는 설정을 그대로 쓴다.
- `firmware/balance/src/wifi_secrets.h`·`wifi_secrets.example.h`는 읽지도 쓰지도 않는다.

## Review Focus

1. **배치 결과가 바뀜:** 리팩터링 뒤 `run()`의 행이 한 값이라도 달라지면 454 완료 기준 테스트의 의미가 바뀐다 → 작업 1 `test_run_rows_unchanged_*`(리팩터링 전 CSV를 고정 파일로 저장해 비교).
2. **창이 느릴 때 시간 폭주:** 그리기가 밀려 실제 시간이 많이 흐르면 한 프레임에 수천 틱을 돌려 창이 멈춘다 → 작업 2 `test_frame_caps_ticks_at_40`.
3. **넘어진 뒤 다시 세우기:** `R` 뒤에 물리 상태가 0으로 돌아오고, 안전 게이트가 다시 허용(시작 처리 재실행)돼야 한다 → 작업 1 `test_reset_restarts_balancing`, 작업 2 `test_key_r_resets`.
4. **matplotlib 기본 단축키 충돌:** `s`(저장), `f`(전체 화면), `l`/`k`(로그 축), `p`(이동), `q`(닫기) 등이 놀이터 키와 겹치면 엉뚱한 동작이 난다 → 작업 2 `test_default_keymaps_cleared`.
5. **일시정지 중 시간:** 일시정지를 풀 때 멈춰 있던 실제 시간만큼 한꺼번에 진행하면 안 된다 → 작업 2 `test_pause_does_not_accumulate_time`.

---

### 작업 1: `Simulation` 클래스와 `runner.run()` 리팩터링

**Files:**
- Create: `tools/sim/src/bala_sim/simulation.py`
- Modify: `tools/sim/src/bala_sim/runner.py`
- Create: `tools/sim/tests/data/run-stand-2s.csv`, `tools/sim/tests/data/run-vkp0-push-3s.csv` (리팩터링 **전** 코드로 만든 기준 출력)
- Test: `tools/sim/tests/test_simulation.py`

**Interfaces:**
- Consumes: `native.Controller`, `physics.PhysParams/PhysState/step/body_linear_accel/COUNTS_PER_REV`, `sensors.imu_sample/encoder_counts/NoiseConfig`, `scenarios.Gains/Scenario`, `runner.COLUMNS`.
- Produces (`simulation.py`):

```python
class Simulation:
    def __init__(self, params: PhysParams, gains: Gains | None = None,
                 noise: NoiseConfig | None = None, seed: int = 0, tilt0_deg: float = 0.0,
                 controller: Controller | None = None) -> None: ...
    t_ms: int                      # 다음 틱의 시뮬 시각(ms)
    state: PhysState               # 현재 물리 상태(그림용, 읽기 전용으로 쓴다)
    gains: Gains
    def set_gains(self, gains: Gains) -> None: ...          # 다음 틱부터
    def set_drive(self, v_rps: float, w_dps: float) -> None: ...
    def push(self, force_n: float, duration_s: float = 0.1) -> None: ...  # 지금 시각부터
    def tick(self) -> dict[str, float | int | str]: ...     # 한 제어 틱(물리 5스텝 포함), runner.COLUMNS 행
    def reset(self, tilt0_deg: float = 0.0) -> None: ...    # 물리·컨트롤러·시작 처리·시각 0
    def close(self) -> None: ...                            # 자기가 만든 Controller만 닫는다
```
  `runner.run(scenario, params, controller=None)`은 시그니처 그대로, 내부는 `Simulation`을 만들고 매 틱 시나리오의 `drives`(현재 목표)·`pushes`(시작 시각이 된 것)를 반영한 뒤 `tick()`을 모은다. 밀기 힘이 물리 하위 스텝 중간 시각 기준으로 걸리던 기존 규칙(`_active_push_force(sub_t_s)`)을 그대로 지킨다.

- [ ] **Step 1: 기준 출력 고정** — 리팩터링 전 코드로 `run(NAMED["stand"] 2초)`, `run(NAMED["vkp0-push"] 3초)` 결과를 `runner.write_csv`로 `tests/data/`에 저장하고 커밋한다.
- [ ] **Step 2: 실패하는 테스트 작성** — `test_simulation.py`:
  - `test_run_rows_unchanged_stand`, `test_run_rows_unchanged_vkp0_push`: 현재 `run()` 행을 CSV로 쓴 문자열이 고정 파일과 같다(부동소수는 CSV 문자열 그대로 비교).
  - `test_push_changes_pitch`: `Simulation` 1초 진행 → `push(0.35)` → 0.2초 뒤 `|true_pitch| > 1`.
  - `test_set_gains_next_tick`: `set_gains(Gains(vkp=0.0, vki=0.0))` 뒤 `tick()` 한 번 → `controller`에 넘어간 계수가 바뀜(가짜 컨트롤러 또는 `TickOut.tilt_offset`이 이후 0 유지로 확인).
  - `test_reset_restarts_balancing`: `vkp0` 계수로 밀어 넘어뜨린 뒤(`safety=="tilt"`) `reset()` → `state.pitch_rad==0`, `t_ms==0`, 이후 0.1초 안에 `allow==1`.
- [ ] **Step 3: 실패 확인** — `uv run --directory tools/sim pytest tests/test_simulation.py -v` → import 실패.
- [ ] **Step 4: 구현** — `simulation.py` 작성, `runner.run()`을 그 위로 옮긴다.
- [ ] **Step 5: 통과 확인** — `uv run --directory tools/sim pytest -v` 전부 PASS(454 테스트 포함).
- [ ] **Step 6: 커밋** — `refactor(sim): SCRUM-455 한 틱 진행을 Simulation 클래스로 분리`

### 작업 2: 실시간 놀이터 `live.py`와 `--live`

**Files:**
- Create: `tools/sim/src/bala_sim/live.py`
- Modify: `tools/sim/src/bala_sim/cli.py` (`--live`), `tools/sim/README.md`, `CLAUDE.md`(`tools.py sim` 줄에 `--live` 한 마디)
- Test: `tools/sim/tests/test_live.py`, `tools/sim/tests/test_cli.py`(`--live` 분기)

**Interfaces:**
- Consumes: 작업 1 `Simulation`.
- Produces (`live.py`):

```python
SPEEDS: tuple[float, ...] = (0.25, 0.5, 1.0, 2.0)
MAX_TICKS_PER_FRAME: int = 40
PUSH_FORCE_N: float = 0.35
class LiveApp:
    def __init__(self, sim: Simulation, show: bool = True) -> None: ...  # 그림·슬라이더·키 연결, 기본 단축키 끄기
    fig: matplotlib.figure.Figure
    paused: bool
    speed: float
    def advance(self, wall_dt_s: float) -> int: ...   # 실제 시간만큼 틱 진행(일시정지면 0, 최대 40), 진행한 틱 수
    def on_key_press(self, key: str) -> None: ...      # matplotlib key 문자열("w", "up", " ", "x", "z", "p", "r", "[", "]", "escape")
    def on_key_release(self, key: str) -> None: ...
    def set_slider(self, name: str, value: float) -> None: ...  # 슬라이더 값 바꾸기(테스트·내부 공용) → sim.set_gains
    def redraw(self) -> None: ...
    def run(self) -> None: ...                          # 타이머 시작 + plt.show()
def main_live(params_path: Path | None, gains: Gains, noise: bool, seed: int) -> int: ...
```
  `cli.main`은 `--live`면 `main_live(...)`를 부르고 끝낸다(시나리오 인자 무시, 계수 옵션은 슬라이더 초기값).

- [ ] **Step 1: 실패하는 테스트 작성** — `test_live.py`(맨 위 `matplotlib.use("Agg")`, `show=False`):
  - `test_default_keymaps_cleared`: 앱을 만든 뒤 `plt.rcParams["keymap.save"]`, `["keymap.fullscreen"]`, `["keymap.quit"]`, `["keymap.yscale"]`, `["keymap.xscale"]`, `["keymap.pan"]`가 모두 빈 목록.
  - `test_frame_caps_ticks_at_40`: `advance(10.0)` → 반환 40, `sim.t_ms == 200`.
  - `test_pause_does_not_accumulate_time`: `on_key_press("p")` → `advance(1.0)` 반환 0 → 다시 `"p"` → `advance(0.01)` 반환 2.
  - `test_push_key_tilts_robot`: 1초 진행 뒤 `on_key_press("x")` → 0.2초 진행 → `|degrees(sim.state.pitch_rad)| > 1`.
  - `test_slider_vkp_zero_applies`: `set_slider("vkp", 0.0)` → `sim.gains.vkp == 0.0`.
  - `test_key_r_resets`: 진행 뒤 `on_key_press("r")` → `sim.t_ms == 0`.
  - `test_drive_keys_hold_and_release`: `on_key_press("w")` → 다음 틱 행 `drv_v == 0.3`(±1e-6), `on_key_release("w")` → 0.4초 진행 뒤 `drv_v == 0`.
  - `test_speed_keys`: `"]"` → `speed == 2.0`, `"["` 세 번 → `0.25`(끝에서 멈춤).
  - `test_cli.py::test_cli_live_calls_main_live`: `main(["--live", "--vkp", "3"])`에서 `main_live`를 가짜로 바꿔 받은 `gains.vkp == 3.0` 확인, 반환 0.
- [ ] **Step 2: 실패 확인** — `uv run --directory tools/sim pytest tests/test_live.py tests/test_cli.py -v` → 실패.
- [ ] **Step 3: 구현** — 설계 5.2대로. 로봇 그림은 `matplotlib.patches.Circle`(바퀴) + `Line2D`(몸체, 바퀴 회전 표시). 몸체 그림 길이는 실제 키(약 6.5cm)를 쓰되 무게중심 표시 점을 찍는다.
- [ ] **Step 4: 통과 확인** — `uv run --directory tools/sim pytest -v` 전부 PASS, `python -m unittest discover -s tests` 전부 OK.
- [ ] **Step 5: 손 확인(가능한 범위)** — `uv run --directory tools/sim python -c "import matplotlib; matplotlib.use('Agg'); ..."`로 `LiveApp`을 만들어 5초 진행 후 `fig.savefig(".ds-tmp/live-snapshot.png")` → 그림에 로봇·그래프·슬라이더가 다 보이는지 PR 본문에 경로를 적는다(창 띄우기 확인은 사용자 몫).
- [ ] **Step 6: 커밋** — `feat(sim): SCRUM-455 실시간 놀이터(tools.py sim --live)`
