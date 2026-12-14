# PC 시뮬레이터 (SCRUM-454) 구현 계획

> **For agentic workers:** 구현 전에 `junior-selector`로 작업별 구현 주체를 정한다. 작업 1~2(펌웨어 제어 경로)는 모터 안전과 닿아 있어 Claude(시니어)가, 작업 3~6은 주니어가 맡는 것을 기본으로 한다. 검증은 Qwen(`qwen-review.py`)으로 한다. 단계는 체크박스(`- [ ]`)로 추적한다.

**Goal:** `main.cpp` 제어 순서를 순수 함수 `controlStep`으로 빼내 펌웨어와 PC 시뮬레이터가 같은 코드를 쓰게 하고, 파이썬 물리 모델 + C++ 제어 라이브러리(ctypes)로 `python tools.py sim`을 만든다.

**Architecture:** 펌웨어는 `control_step.{h,cpp}`(순수 C++, 하드웨어는 함수 포인터 콜백)로 한 틱을 진행하고, `main.cpp`는 공유 상태 읽기·지터·게시만 남긴다. 시뮬은 같은 소스를 g++로 공유 라이브러리로 빌드해 `ctypes`로 부르고, 파이썬이 1kHz 물리(바퀴 달린 거꾸로 선 진자)·센서를 만들어 5ms마다 제어 틱을 부른다. 결과는 텔레메트리 열 이름 CSV + matplotlib 그래프, 실측 CSV 겹쳐 보기.

**Tech Stack:** C++(PlatformIO `bala2fire` + `native` Unity), MinGW-w64 g++ 16(x86_64), Python 3.12+ uv 프로젝트(matplotlib, pytest), 표준 라이브러리 `ctypes`.

**Spec:** `docs/superpowers/specs/2026-12-14-pc-simulator-design.md`

## Global Constraints

- 펌웨어 동작을 바꾸지 않는다: 모터에 나가는 값·순서·실패 처리·리셋 조건이 리팩터링 전과 같아야 한다.
- 제어 코드·제어 순서를 시뮬 쪽에 복사하지 않는다. 시뮬은 `firmware/balance/src`의 소스를 그대로 컴파일한다.
- `TODO(SCRUM-440)`, `TODO(SCRUM-442)`는 구현하지 않고 `control_step.cpp`의 같은 논리 위치로 옮겨 남긴다. 모터는 계속 `cmdL = cmdR = cmd`.
- `control_step.{h,cpp}`는 표준 헤더와 기존 순수 헤더(`motor_safety.h`, `drive_cmd.h`, `angle_pid.h`, `speed_loop.h`, `wheel_speed.h`, `comp_filter.h`, `tilt.h`, `imu_reader.h`, `gyro_cal.h`, `pid_params.h`, `mode.h`, `bala_motor.h`)만 포함한다. `Arduino.h`·`M5Unified.h`·FreeRTOS·`shared_state.h`·`i2c_lock.h` 금지.
- `firmware/balance/src/wifi_secrets.h`·`wifi_secrets.example.h`는 읽지도 쓰지도 않는다.
- 부호(실측): 보드 `+명령 = 바퀴 뒤로`, 엔코더 `앞으로 굴리면 +`, 앞으로 기울면 `gx` 음수, 필터 각도 앞 = +. `tiltFromAccel`: 똑바로 `az≈+1`, 앞으로 눕히면 `ay≈-1`.
- 상수: 제어 5ms(200Hz), 엔코더 4틱마다(50Hz), 필터 α=0.99, 바퀴 속도 EMA α=0.7, 380 counts/rev, 모터 상한 ±600, 안전 래치 40°.
- 물리 실측값: 바퀴 지름 4.5cm(반지름 0.0225m), 무게중심 바닥에서 약 3cm(축 위 약 0.0075m), 바퀴 띄움 `+150 → 약 350 cps`, 데드존 약 `±120`, 정지 균형점 `filt ≈ +0.28°`. 나머지(질량·관성·모터 계수)는 `추정`.
- 현재 NVS 계수: `kp=50, ki=1, kd=2, target_deg=2, vkp=5, vki=6`.
- 산출물 폴더 `tools/sim/runs/`, `tools/sim/build/`는 git에 넣지 않는다.
- 사용자에게 보이는 CLI 메시지·주석은 한국어.

## Review Focus

1. **제어 소스를 고쳤는데 시뮬이 옛 라이브러리를 씀:** `firmware/balance/src`의 `.cpp`/`.h` 또는 `sim_api.cpp`가 라이브러리보다 새로우면 실행 때 다시 빌드돼야 한다 → 작업 3 `test_rebuild_when_source_newer`.
2. **g++가 없는 PC:** 파이썬 예외 더미가 아니라 "g++를 찾을 수 없습니다 …" 한국어 안내와 0이 아닌 종료 코드 → 작업 3 `test_missing_compiler_message`.
3. **대시보드 CSV의 빈 칸·없는 열:** 대시보드는 `None`을 빈 칸으로 내보내고, 옛 CSV에는 `drv_v`·계수 열이 없다. 로더가 죽지 않고 그 열만 빼고 그려야 한다 → 작업 6 `test_load_dashboard_blank_cells`, `test_load_missing_columns`.
4. **넘어진 뒤에도 시뮬이 계속 돈다:** 래치 후 바닥에 누운 상태에서 NaN 없이 끝까지 CSV가 나오고, `allow=0`, `safety=tilt`가 기록돼야 한다 → 작업 5 `test_fallen_robot_keeps_running_without_nan`.
5. **없는 구간 이름:** `--segment` 오타면 있는 구간 목록을 보여 주고 종료 코드 2 → 작업 6 `test_unknown_segment_lists_available`.

## 실제 표본

- 세션 28 하이라이트 `docs/journal/data/2026-12-12-speed-loop-tuning-session28-highlights.csv`
  - 헤더: `segment,id,recv_ts,t_ms,mode,tilt,gyro,filt,gx,bat,jitter_max_us,enc_l,enc_r,motor_l,motor_r,kp,ki,kd,target_deg,vkp,vki`
  - 구간: `vkp0_runaway`(325행, 계수 열은 `vkp=1.0`), `vkp3_double_push_brake`(400), `vkp5_vki6_long_stand`(17050), `vkp50_limit_cycle`(1150), `vkp50_to_5_damping`(700)
  - 행 예: `vkp0_runaway,4624099,2026-12-11T14:59:45.509Z,60011,N,2.64,65.48,2.93,0.61,100,5003,670,794,-37,-37,50.0,1.0,2.0,2.0,1.0,0.0`
- 대시보드 CSV(`agent-job-scheduler` `render_session_csv`): 헤더 `id,recv_ts,t_ms,mode,tilt,gyro,filt,gx,bat,jitter_max_us,enc_l,enc_r,motor_l,motor_r,drv_v,drv_w,kp,ki,kd,target_deg,vkp,vki`, 값이 없으면 빈 칸.
- 실측 현상: `vkp=50` 84초 연속 약 3cm 왕복 한계 진동, `vkp=3`에서 밀린 뒤 약 1.4초 만에 정지, `vkp≈0~1`에서 밀리자 `945 → 1795 cps`로 가속하다 1.4초 만에 40° 래치.

---

### 작업 1: `control_step` 빼내기 (펌웨어)

**Files:**
- Create: `firmware/balance/src/control_step.h`, `firmware/balance/src/control_step.cpp`
- Modify: `firmware/balance/src/main.cpp` (`controlTask` 341~551줄, 상수 38~65줄)
- Modify: `firmware/balance/platformio.ini` (`[env:native]` `build_src_filter`에 `+<control_step.cpp> +<comp_filter.cpp> +<tilt.cpp>`)
- Test: `firmware/balance/test/test_control_step/test_main.cpp`

**Interfaces:**
- Produces (`control_step.h`):

```cpp
constexpr uint32_t kControlPeriodMs = 5;
constexpr uint32_t kMotorCmdDivisor = 1;
constexpr uint32_t kEncoderDivisor = 4;
constexpr float kFilterAlpha = 0.99f;

struct ControlDriveRx { float speedRps; float turnDps; uint32_t rxMs; uint32_t rxCount; };

struct ControlInput {
  uint32_t nowUs;            // 이번 틱 micros()
  uint32_t nowMs;            // 이번 틱 millis() (데드맨·임대 판단에 같은 값 사용)
  GyroOffset gyroOffset;
  PidParams pid;
  Mode mode;
  bool motorRequested;       // 밸런싱 임대가 살아 있음(main이 계산)
  uint32_t estopCount;
  uint32_t estopClearCount;
  ControlDriveRx drive;      // 마지막으로 게시된 조종 명령
};

// 하드웨어 콜백. ctx는 구현이 쓰는 포인터.
struct MotorIoResult {
  bool locked;               // false면 쓰기·읽기 모두 안 함 → motorOk=false, motorL/R 유지
  bool writeOk;              // false면 motorOk=false, motorL=R=0
  int16_t sentL, sentR;      // 보드에 실제로 보낸 값(±kMotorLimit로 자른 값)
  bool encRead;              // 이번에 엔코더 읽기를 시도해 성공했는지
  int32_t encL, encR;
};
struct ControlHw {
  void* ctx;
  ImuSample (*readImu)(void* ctx);  // 잠금 실패·읽기 실패면 ok=false인 샘플
  // 잠금 → setMotorSpeed(cmdL, cmdR) → readEncoders면 엔코더 읽기 → 잠금 해제, 순서 고정
  MotorIoResult (*motorIo)(void* ctx, int32_t cmdL, int32_t cmdR, bool readEncoders);
};

struct ControlState { /* controlTask의 지역 상태 전부(필터·자이로·PID·속도 루프·바퀴 속도·안전·조종·분주 카운터·pidDtAccumSec·엔코더·lastEncUs·motorL/R·motorOk 등) */ };

struct ControlOutput {
  ImuSample imu; float tiltDeg; float gyroDeg; float filterDeg;
  bool hasRate; float rateDegPerSec;
  bool motorOk; int16_t motorL, motorR; int32_t encL, encR;
  SafetyOutput safety;
  float wheelSpeedRawCps, wheelSpeedCps, tiltOffsetDeg;
  DriveOutput drive;
};

void controlStateInit(ControlState& st, uint32_t estopCount, uint32_t estopClearCount,
                      uint32_t driveRxCount);
void controlStep(ControlState& st, const ControlInput& in, const ControlHw& hw, ControlOutput& out);
```

- `main.cpp`는 `controlStep` 출력으로 지금과 같은 `ControlSnapshot`·`TelemetrySample`을 만든다. 지터 기록(`sharedRecordJitter`)과 `vTaskDelayUntil`은 `main.cpp`에 남는다. 펌웨어 `motorIo` 구현은 `I2cGuard` 하나 안에서 `bala::setMotorSpeed` → (요청 시) `bala::readEncoders`. `readImu`는 `I2cGuard` 안에서 `imuRead()`, 잠금 실패면 `ImuSample{}`.

- [ ] **Step 1: 실패하는 테스트 작성** — `test_control_step/test_main.cpp`. 가짜 하드웨어(`FakeHw`: 다음 IMU 샘플, 잠금 성공 여부, 쓰기 성공 여부, 엔코더 값, 받은 `cmdL/cmdR`·`readEncoders` 호출 기록). 테스트:
  - `test_first_valid_imu_starts_filter_without_pid`: 첫 틱 `ok=true, ay=-0.0872, az=0.9962`(앞 5°) → `out.filterDeg≈5.0`(±0.01), `out.hasRate==false`, 받은 명령 `0`.
  - `test_gate_blocked_writes_zero_and_resets`: `motorRequested=false`로 앞 5° 10틱 → 매 틱 `cmdL==cmdR==0`, `out.safety.allow==false`, `out.tiltOffsetDeg==0`.
  - `test_allowed_forward_tilt_gives_negative_board_cmd`: 첫 틱 `motorRequested=false`, 이후 `true`, 앞 5° 고정, `gx=0` → 3틱째 이후 `cmdL<0 && cmdL==cmdR`(앞으로 굴리려면 보드 명령 음수), `out.safety.allow==true`.
  - `test_encoders_read_every_fourth_tick`: 12틱 → `readEncoders==true`인 호출이 틱 1, 5, 9(첫 틱 포함)에서만.
  - `test_lock_failure_keeps_previous_motor_values`: 허용 상태에서 한 틱 `locked=false` → `out.motorOk==false`, `out.motorL`은 직전 값 유지.
  - `test_write_failure_zeroes_display`: `writeOk=false` → `out.motorOk==false`, `out.motorL==0`.
  - `test_drive_rx_count_change_feeds_drive_state`: `drive.rxCount` 1 증가 + `(0,0)` → 다음 출력 `drive.reason`이 `Rearm`이 아님(게이트 허용 시 `Active`/`Idle` 쪽).
  - `test_motor_cmd_clamped_to_limit`: 앞 30°·허용 → `|cmdL|`가 PID 출력 상한(`bala::kMotorLimit`=600)을 넘지 않음.
- [ ] **Step 2: 실패 확인** — `cd firmware/balance && pio test -e native -f test_control_step` → 컴파일 실패(`control_step.h` 없음).
- [ ] **Step 3: `control_step.{h,cpp}` 구현** — `controlTask` 루프 본문 중 IMU 읽기부터 엔코더·속도 루프 처리까지를 순서 그대로 옮긴다. `millis()` 대신 `in.nowMs`, `micros()` 대신 `in.nowUs`. `TODO(SCRUM-440)`·`TODO(SCRUM-442)` 주석을 같은 논리 위치에 옮기고, 파일 머리에 "제어 한 틱의 순서. 펌웨어(main.cpp)와 PC 시뮬레이터(tools/sim)가 같이 쓴다"를 적는다.
- [ ] **Step 4: `main.cpp` 연결** — 상수는 `control_step.h`를 쓰고, `controlTask`는 공유 상태에서 `ControlInput`을 채워 `controlStep`을 부른 뒤 스냅샷·텔레메트리를 만든다. `testActive` 계산은 `in.nowMs` 기준.
- [ ] **Step 5: 테스트 통과 확인** — `pio test -e native` → 기존 98개 + 새 테스트 전부 PASS. `pio run -e bala2fire` → SUCCESS.
- [ ] **Step 6: 커밋** — `refactor(firmware): SCRUM-454 제어 한 틱을 control_step으로 분리`

### 작업 2: 리팩터링 펌웨어 실기 확인

**Files:** 없음(측정 기록은 스크래치패드와 Jira 댓글)

- [ ] **Step 1: 기준값 잡기(굽기 전)** — `main`의 현재 펌웨어가 올라가 있는 로봇(COM4, USB 연결)에서 시리얼을 60초 읽어(DTR·RTS 끈 상태로 열기) 상태 줄 예시, `jitter max/over`, `drv=` 값, `net:` 줄을 기록한다.
- [ ] **Step 2: 굽기** — `python tools.py flash balance --port COM4` → 성공.
- [ ] **Step 3: 비교** — 같은 방법으로 60초. 기대: 상태 줄 형식 동일, `jitter max ≈ 5000us`대·`over=0`, `drv=gate`(USB 연결 상태), 재부팅·예외 없음, `pid source=nvs`.
- [ ] **Step 4: 사용자 바닥 확인 요청** — 사용자가 USB를 뽑고 바닥에서 A 길게로 세워 30초 이상 서는지 본다. **이 확인은 PR 머지 전 조건이며, 작업 3 이후 진행을 막지 않는다.**

### 작업 3: 제어 공유 라이브러리와 ctypes 래퍼

**Files:**
- Create: `tools/sim/pyproject.toml`(uv, `name="bala-sim"`, 스크립트 `bala-sim = "bala_sim.cli:main"`, 의존성 `matplotlib`, dev `pytest`; `tools/serial-plot/pyproject.toml` 형식을 따름), `tools/sim/README.md`
- Create: `tools/sim/native/sim_api.cpp`
- Create: `tools/sim/src/bala_sim/__init__.py`, `tools/sim/src/bala_sim/native.py`
- Modify: `.gitignore` (`tools/sim/runs/`, `tools/sim/build/`)
- Test: `tools/sim/tests/test_native.py`

**Interfaces:**
- Consumes: 작업 1의 `controlStateInit`, `controlStep`, `ControlHw`, `MotorIoResult`.
- Produces (C, `extern "C"`, `sim_api.cpp`):

```c
typedef struct { uint32_t now_us; float ax, ay, az, gx; int imu_ok; int32_t enc_l, enc_r; } BalaTickIn;
typedef struct {
  int16_t motor_l, motor_r; float tilt, gyro, filt, rate; int allow; int safety_reason;
  float wheel_raw_cps, wheel_cps, tilt_offset, drv_v, drv_w; int drv_reason; int32_t enc_l, enc_r;
} BalaTickOut;
void* bala_ctrl_create(void);
void  bala_ctrl_destroy(void* h);
void  bala_ctrl_set_pid(void* h, float kp, float ki, float kd, float target_deg, float vkp, float vki);
void  bala_ctrl_set_request(void* h, int requested);
void  bala_ctrl_send_drive(void* h, float v_rps, float w_dps, uint32_t rx_ms);
void  bala_ctrl_tick(void* h, const BalaTickIn* in, BalaTickOut* out);
```
  모드는 항상 `Mode::Normal`, 자이로 오프셋 0, 잠금·쓰기·엔코더 읽기는 항상 성공(`sentL/R`은 `clampMotor(cmd, bala::kMotorLimit)`), `now_ms = now_us / 1000`.
- Produces (Python, `native.py`):
  - `FIRMWARE_SRC: Path`(= 레포 `firmware/balance/src`), `FIRMWARE_SOURCES: tuple[str, ...]` = `control_step.cpp, comp_filter.cpp, tilt.cpp, angle_pid.cpp, wheel_speed.cpp, speed_loop.cpp, motor_safety.cpp, drive_cmd.cpp, pid_params.cpp, strict_number.cpp`(링크에 필요한 만큼, 빌더가 확정)
  - `class CompilerNotFound(RuntimeError)`
  - `build_library(force: bool = False) -> Path` — `tools/sim/build/bala_ctrl.dll`(리눅스 `.so`). 소스·헤더·`sim_api.cpp` 중 하나라도 라이브러리보다 새로우면 다시 빌드. 명령 `g++ -O2 -shared -std=gnu++17 -I<FIRMWARE_SRC> ... -o <임시이름>` 후 `os.replace`. g++가 `shutil.which`에 없으면 `CompilerNotFound("g++를 찾을 수 없습니다. MinGW-w64(WinLibs) g++를 설치해 PATH에 넣어 주세요.")`.
  - `class Controller` — `__init__(lib_path: Path | None = None)`, `set_pid(kp, ki, kd, target_deg, vkp, vki) -> None`, `set_request(requested: bool) -> None`, `send_drive(v_rps: float, w_dps: float, rx_ms: int) -> None`, `tick(now_us: int, ax: float, ay: float, az: float, gx: float, enc_l: int, enc_r: int, imu_ok: bool = True) -> TickOut`, `close() -> None`. `TickOut`은 `BalaTickOut` 필드와 같은 이름의 dataclass.

- [ ] **Step 1: 실패하는 테스트 작성** — `test_native.py`:
  - `test_build_and_tick_blocked_without_request`: `Controller()`로 똑바로(`ay=0, az=1`) 10틱 → `out.motor_l == 0`, `out.allow == 0`.
  - `test_forward_tilt_negative_board_cmd`: 첫 틱 `set_request(False)` 후 `True`, NVS 계수, 앞 5°(`ay=-0.0872, az=0.9962`) 5틱 → 마지막 `out.motor_l < 0`.
  - `test_rebuild_when_source_newer`: `build_library()` 뒤 임시 복사본 대신 `os.utime`으로 `FIRMWARE_SRC/"control_step.h"`보다 라이브러리 mtime을 과거로 돌리고 다시 호출 → 라이브러리 mtime이 갱신됨.
  - `test_missing_compiler_message`: `monkeypatch`로 `shutil.which`가 `None`을 돌려주게 하고 `build_library(force=True)` → `CompilerNotFound`, 메시지에 `"g++를 찾을 수 없습니다"`.
- [ ] **Step 2: 실패 확인** — `uv run --directory tools/sim pytest tests/test_native.py -v` → `ModuleNotFoundError`/import 실패.
- [ ] **Step 3: `sim_api.cpp`, `native.py`, `pyproject.toml` 구현** — `ctypes.CDLL`, 구조체는 `ctypes.Structure`로 C와 같은 순서·타입.
- [ ] **Step 4: 통과 확인** — 같은 명령 → 4개 PASS.
- [ ] **Step 5: 커밋** — `feat(sim): SCRUM-454 제어 공유 라이브러리와 ctypes 래퍼`

### 작업 4: 물리 모델

**Files:**
- Create: `tools/sim/src/bala_sim/physics.py`, `tools/sim/params.json`
- Test: `tools/sim/tests/test_physics.py`

**Interfaces:**
- Produces:
  - `@dataclass PhysParams`: `body_mass_kg`, `com_height_m`(축 위, 기본 0.0075), `body_inertia_kgm2`(무게중심 기준), `wheel_radius_m`(0.0225), `wheel_mass_kg`, `wheel_inertia_kgm2`, `mount_offset_deg`(0.28), `motor_torque_per_cmd_nm`, `motor_back_emf_nms`(속도 비례 감쇠), `motor_static_friction_nm`(데드존), `floor_angle_deg`(80), `gravity`(9.81). `params.json`은 값마다 `{"value": …, "source": "실측|추정|확인 필요", "note": "…"}`.
  - `load_params(path: Path | None = None) -> PhysParams`
  - `@dataclass PhysState`: `pitch_rad`(앞 +, 무게중심이 축 바로 위일 때 0), `pitch_rate`, `wheel_rad`(앞 +, 바닥 기준 바퀴 회전), `wheel_rate`
  - `step(state: PhysState, p: PhysParams, board_cmd: int, dt: float, push_force_n: float = 0.0) -> PhysState` — 보드 `+` 명령은 바퀴를 **뒤로** 돌리는 토크. 몸체와 바퀴 사이 모터 토크의 반작용이 몸체에 걸린다. 밀기는 무게중심 높이에 수평 힘.
  - `body_linear_accel(state, p, prev_state, dt) -> tuple[float, float]` 또는 같은 정보를 `step`이 돌려주는 방식(센서가 가속도계 선가속도를 쓰도록) — 형태는 빌더 판단, 작업 5가 쓴다.
  - `free_wheel_speed_cps(p: PhysParams, board_cmd: int, seconds: float = 2.0) -> float` — 바퀴를 띄운(몸체 고정) 상태에서 정상 속도(엔코더 부호, cps).
- 식은 표준 바퀴 거꾸로 진자 2자유도(라그랑주) 형태로 주석에 단위와 함께 적는다. 적분은 1ms 반암시적 오일러 또는 RK4.

- [ ] **Step 1: 실패하는 테스트 작성** — `test_physics.py`:
  - `test_falls_forward_without_control`: `pitch=1°`, 명령 0, 1초 → `pitch > 10°` 또는 바닥 각도.
  - `test_upright_zero_cmd_stays_still`: 모두 0, 1초 → `|pitch| < 1e-6`, `|wheel_rad| < 1e-6`.
  - `test_free_wheel_cmd150_about_350cps`: `free_wheel_speed_cps(p, 150)` → `-350 ± 20%`(보드 `+` = 뒤로 = 엔코더 음수).
  - `test_deadzone_cmd100_does_not_turn`: `free_wheel_speed_cps(p, 100)` → `0`(±5).
  - `test_positive_cmd_rolls_wheels_backward`: 몸체 고정 아님, `pitch=0`, 명령 +300 0.1초 → `wheel_rate < 0`.
  - `test_halving_dt_gives_same_fall`: 1ms와 0.5ms로 0.5초 넘어지기 → 각도 차이 < 0.5°.
- [ ] **Step 2: 실패 확인** — `uv run --directory tools/sim pytest tests/test_physics.py -v` → import 실패.
- [ ] **Step 3: 구현과 `params.json` 추정값** — 질량은 Bala2 Fire 공개 자료가 있으면 그 값(`추정`, 출처 note), 없으면 크기에서 추정. 모터 계수는 위 두 실측 테스트를 맞추도록 정한다.
- [ ] **Step 4: 통과 확인** — 6개 PASS.
- [ ] **Step 5: 커밋** — `feat(sim): SCRUM-454 바퀴 거꾸로 진자 물리 모델`

### 작업 5: 센서와 시뮬 실행 루프, 완료 기준 시나리오

**Files:**
- Create: `tools/sim/src/bala_sim/sensors.py`, `tools/sim/src/bala_sim/runner.py`, `tools/sim/src/bala_sim/scenarios.py`
- Test: `tools/sim/tests/test_sensors.py`, `tools/sim/tests/test_scenarios.py`

**Interfaces:**
- Consumes: 작업 3 `Controller`, 작업 4 `PhysParams`/`PhysState`/`step`.
- Produces:
  - `sensors.imu_sample(state, p, accel, noise: NoiseConfig, rng) -> tuple[float, float, float, float]`(`ax, ay, az, gx`): 측정 각도 = `pitch + mount_offset`, 정지 시 `ay = -sin`, `az = cos`, 선가속도 반영, `gx = -(pitch_rate의 deg/s) + 바이어스 + 잡음`. `sensors.encoder_counts(state, counts_per_rev=380) -> int`(앞 +, `math.floor`).
  - `@dataclass NoiseConfig`: `gyro_bias_dps=0.0`, `gyro_noise_dps=0.0`, `accel_noise_g=0.0`(`--noise`면 작은 기본값).
  - `@dataclass Push(t_s: float, force_n: float, duration_s: float = 0.1)`, `@dataclass DriveStep(t_s: float, v_rps: float, w_dps: float = 0.0)`, `@dataclass Gains(kp=50.0, ki=1.0, kd=2.0, target_deg=2.0, vkp=5.0, vki=6.0)`
  - `@dataclass Scenario(name: str, seconds: float = 10.0, gains: Gains, pushes: list[Push], drives: list[DriveStep], tilt0_deg: float = 0.0, noise: NoiseConfig, seed: int = 0)`
  - `runner.run(scenario: Scenario, params: PhysParams, controller: Controller | None = None) -> list[dict[str, float | int | str]]` — 1ms 물리 5번마다 제어 틱 1번. 시작: `set_request(False)` 한 틱 → `True`, `t=0`에 `send_drive(0,0)`, 이후 50ms마다 현재 조종 목표 다시 보내기(데드맨 300ms). 매 제어 틱 한 행.
  - 행 열(순서 고정 `runner.COLUMNS`): `t_ms,mode,tilt,gyro,filt,gx,bat,jitter_max_us,enc_l,enc_r,motor_l,motor_r,drv_v,drv_w` + `true_pitch,wheel_pos_m,wheel_cps_true,tilt_offset,wheel_cps,allow,safety,drv_reason`. `mode="N"`, `bat=100`, `jitter_max_us=5000`. `gyro` 열은 펌웨어 자이로 적분 각도.
  - `scenarios.NAMED: dict[str, Scenario]` — `stand`(10초), `push`(2초에 앞으로 밀기), `vkp50`(`vkp=50`, 2초에 약한 밀기, 20초), `vkp0-push`(`vkp=0, vki=0`, 2초에 밀기), `drive-step`(2초에 `v=0.3`).
  - `runner.write_csv(rows, path: Path) -> None`
- [ ] **Step 1: 실패하는 테스트 작성** —
  - `test_sensors.py::test_static_forward_tilt_matches_tilt_formula`: `pitch=5°`, 정지, `mount_offset=0` → `atan2(-ay, az)`가 5°(±0.01).
  - `test_sensors.py::test_forward_rotation_gives_negative_gx`: `pitch_rate>0` → `gx<0`.
  - `test_sensors.py::test_encoder_forward_one_rev_is_380`: `wheel_rad=2π` → `380`.
  - `test_scenarios.py::test_stand_default_gains`: `stand` → 모든 행 `allow==1`(첫 두 틱 제외), 2초 이후 `|true_pitch| < 5`.
  - `test_scenarios.py::test_vkp50_keeps_oscillating`: `vkp50` → 마지막 6초 바퀴 위치 최대-최소 > 0.01m, 그리고 14~20초 진폭 > 8~14초 진폭의 0.5배.
  - `test_scenarios.py::test_vkp0_push_runs_away`: `vkp0-push` → 어떤 행이든 `safety=="tilt"` 또는 `|wheel_cps| > 1000`.
  - `test_scenarios.py::test_drive_step_recorded_but_not_followed_yet`: `drive-step` → 3초 이후 `drv_v == 0.3`(±1e-6), 바퀴 위치는 `stand`와 0.05m 안(SCRUM-440 전이라 목표를 안 따름).
  - `test_scenarios.py::test_fallen_robot_keeps_running_without_nan`: `vkp0-push` 10초 → 행 수 2000, 숫자 열에 NaN 없음(`filt` 제외 시 사유 주석), 넘어진 뒤 `allow==0`.
- [ ] **Step 2: 실패 확인** — `uv run --directory tools/sim pytest tests/test_sensors.py tests/test_scenarios.py -v` → import 실패.
- [ ] **Step 3: 구현** — 시나리오 기준이 추정 물리 값으로 안 맞으면 `params.json`의 `추정` 값(관성·모터 계수)을 조정해 맞추고 note에 남긴다. 테스트 기준을 느슨하게 고치는 것은 사용자 확인 없이는 하지 않는다.
- [ ] **Step 4: 통과 확인** — 전부 PASS.
- [ ] **Step 5: 커밋** — `feat(sim): SCRUM-454 센서·실행 루프와 완료 기준 시나리오`

### 작업 6: CLI·그래프·실측 겹쳐 보기, `tools.py sim`, 문서

**Files:**
- Create: `tools/sim/src/bala_sim/cli.py`, `tools/sim/src/bala_sim/plot.py`, `tools/sim/src/bala_sim/compare.py`
- Modify: `tools.py`(`sim` 도구: `["uv", "run", "--project", "tools/sim", "bala-sim", *args]`, cwd=레포 루트), `tests/test_tools.py`
- Modify: `CLAUDE.md`(구성에 `tools/sim/`·`python tools.py sim` 한 줄, 제어 순서는 `control_step.*`에 있고 펌웨어·시뮬이 같이 쓴다는 한 줄), `tools/sim/README.md`
- Create: `docs/journal/2026-12-14-pc-simulator.md`(왜 제어 순서를 빼냈나, 시뮬 구조, 추정값 기준 세 시나리오 그래프 PNG `docs/journal/img/`; 형식은 기존 집필노트)
- Test: `tools/sim/tests/test_compare.py`, `tools/sim/tests/test_cli.py`

**Interfaces:**
- Consumes: 작업 5 `runner.run`, `runner.write_csv`, `scenarios.NAMED`, `Gains`, `Push`, `DriveStep`.
- Produces:
  - `compare.load_measured(path: Path, segment: str | None = None) -> MeasuredRun` — 열 이름으로 읽는다. `segment` 또는 `part` 열이 있으면 구간을 고르고(없는 이름이면 `UnknownSegment(available: list[str])`), `t_ms`를 첫 행 0초 기준 초로 바꾼다. 빈 칸은 `None`, 없는 열은 키 없음. 계수 열(`kp,ki,kd,target_deg,vkp,vki`)이 있으면 첫 행 값을 `MeasuredRun.gains: Gains | None`로.
  - `@dataclass MeasuredRun(t_s: list[float], columns: dict[str, list[float | None]], gains: Gains | None)`
  - `plot.plot_run(sim_rows, measured: MeasuredRun | None, out_png: Path, show: bool) -> None` — 4칸: 각도(`filt`, `true_pitch`, 실측 `filt`), 바퀴 속도(`wheel_cps`, 실측은 `enc` 차분으로 cps), 모터(`motor_l`, 실측 `motor_l`), 목표(`drv_v`, `tilt_offset`).
  - `cli.main(argv: list[str] | None = None) -> int` — `bala-sim [시나리오 이름] [--seconds S] [--kp …] [--ki …] [--kd …] [--target-deg …] [--vkp …] [--vki …] [--push T:N[:D]]… [--drive T:V[:W]]… [--tilt0 DEG] [--noise] [--seed N] [--params PATH] [--compare CSV] [--segment NAME] [--out DIR] [--no-show]`. 우선순위: 시나리오 기본 < `--compare` 구간 계수 < 명시 옵션. 결과 CSV·PNG는 `tools/sim/runs/<시각>-<시나리오>.{csv,png}`, 경로를 한국어로 출력. `--no-show`면 창을 띄우지 않음. `CompilerNotFound`·`UnknownSegment`는 한국어 메시지 + 종료 코드 2.
- [ ] **Step 1: 실패하는 테스트 작성** —
  - `test_compare.py::test_load_highlights_segment`: 세션 28 CSV, `segment="vkp50_limit_cycle"` → 행 1150, `t_s[0]==0`, `gains.vkp==50.0`.
  - `test_compare.py::test_load_dashboard_blank_cells`: 임시 대시보드 형식 CSV(헤더는 실제 표본, `drv_v`·`kp` 빈 칸) → 로드 성공, 해당 값 `None`, `gains is None`.
  - `test_compare.py::test_load_missing_columns`: `t_ms,filt`만 있는 CSV → `columns`에 `filt`만.
  - `test_compare.py::test_unknown_segment_lists_available`: `segment="nope"` → `UnknownSegment`, `available`에 `vkp0_runaway` 포함.
  - `test_cli.py::test_cli_stand_writes_csv_and_png`: `main(["stand", "--seconds", "2", "--no-show", "--out", tmp])` → 0, CSV 헤더가 `runner.COLUMNS`, PNG 존재.
  - `test_cli.py::test_cli_compare_uses_segment_gains`: `--compare <세션28> --segment vkp0_runaway --seconds 1 --no-show` → 실행된 계수 `vkp==1.0`(CSV 옆에 쓴 `<이름>.json` 메타데이터 또는 반환값으로 확인, 빌더 판단).
  - `test_cli.py::test_unknown_segment_exit_code`: → 2.
  - `tests/test_tools.py::test_sim_runs_uv_project`: `tools.py sim stand --no-show` → 러너가 받은 명령이 `["uv","run","--project","tools/sim","bala-sim","stand","--no-show"]`.
- [ ] **Step 2: 실패 확인** — `uv run --directory tools/sim pytest -v`, `python -m pytest tests/test_tools.py -v` → 새 테스트 FAIL.
- [ ] **Step 3: 구현**
- [ ] **Step 4: 통과 확인** — `uv run --directory tools/sim pytest -v` 전부 PASS, `python -m pytest tests -v` 전부 PASS, `cd firmware/balance && pio test -e native` 전부 PASS.
- [ ] **Step 5: 손 확인** — `python tools.py sim stand`, `python tools.py sim vkp50 --compare docs/journal/data/2026-12-12-speed-loop-tuning-session28-highlights.csv --segment vkp50_limit_cycle` 실행 → 그래프 창·PNG. 집필노트에 그림 3장(stand, vkp50, vkp0-push)과 관찰을 적는다(근거 표기: 시뮬 결과는 `추정 물리 값 기준 시뮬`).
- [ ] **Step 6: 커밋** — `feat(sim): SCRUM-454 tools.py sim CLI·그래프·실측 겹쳐 보기와 문서`

### 마무리(팀장)

- Qwen 검증 → PR(`feature/SCRUM-454`) → 작업 2 Step 4 사용자 바닥 확인 → 사용자 머지 승인 → 머지 → Jira SCRUM-454 결과 댓글(구현 주체 줄 포함)·완료. SCRUM-455·456이 풀린다.
