# SCRUM-367 속도 루프(캐스케이드 PID) 및 `vkp`/`vki` 튜닝 채널 확장 설계

- 작성일: 2026-12-11
- 대상 일감: `SCRUM-367` (상위: `SCRUM-345` 속도·위치 루프를 더해 혼자 서기, 에픽: `SCRUM-339`)
- 대상 레포:
  1. `balancing-robot-v1` (펌웨어 `speed_loop`, `pid_params`/`pid_protocol`/`pid_store`, `tools/tune.py`)
  2. `agent-job-scheduler` (서버 `robot_telemetry` + 대시보드 `robot_api`/`robot.html`)

---

## 1. 배경과 목표

`SCRUM-365`에서 각도 PID(`kp=50, ki=1, kd=2, target_deg=2.0`)만으로 **152.54초** 제자리 버티기에 성공했지만, 외란(손으로 밀기)을 주면 균형을 잡으려 계속 가속하다가 40° 틸트 락에 걸려 쓰러졌다(`실측`, Session 21). 각도 PID는 "쓰러지지 않게 바퀴를 굴리는 일"만 알 뿐, 로봇이 앞으로 달리고 있다는 사실을 모르기 때문이다.

`SCRUM-366`에서 50Hz 바퀴 속도(`wheelSpeedCps`, 앞 = `+`, 뒤 = `-`, EMA `α=0.7`)를 확보했으므로, 이번 `SCRUM-367`에서는 **캐스케이드(2단) 제어 구조**로 바깥쪽 속도·위치 PI 루프를 추가해 안쪽 각도 PID의 목표 각도를 동적으로 조정하고, 무선 튜닝 채널(`#cmd1`/`#ack1`, CLI, 대시보드, SQLite, NVS)에도 속도 루프 계수 `vkp`·`vki`를 통합한다.

### 성공 기준
1. 순수 C++ `speed_loop.{h,cpp}` 모듈과 Unity 단위 테스트(`pio test -e native`) 통과.
2. `vkp=0, vki=0`(기본값)일 때 `tiltOffsetDeg == 0`이 되어 기존 `SCRUM-365` 동작(`50/1/2/2`)과 100% 동일하게 유지되고, 기존 NVS `ver=1` 저장값이 손실 없이 로드됨.
3. `vkp > 0`일 때 바퀴를 앞으로 굴리면 목표 각도가 뒤(`-`)로, 뒤로 굴리면 앞(`+`)으로 보정되며 `±6.0°` 상한을 넘지 않음.
4. 안전 게이트가 막혀 있는 동안(`!safetyOut.allow`) 속도 루프 적분(`posRev`)이 리셋되어 재개 시 튀지 않음.
5. `tools/tune.py`, 대시보드 `/robot` UI, UDP `#cmd1`/`#ack1`, SQLite `param_events`, CSV 내보내기에서 `vkp`/`vki`가 끝까지 동작하고 기존 데이터/구 펌웨어와 무중단 호환됨.
6. 200Hz 제어 루프 지터 목표(5ms, `over=0`) 유지.

### 비목표
- UDP 텔레메트리 `#v1` 샘플 포맷(12필드) 변경 (기존 `enc_l`/`enc_r`/`filt`/`motor` + 시리얼 `tilt_off`로 충분).
- 실제 바닥 `vkp`/`vki` 값 튜닝 (`SCRUM-368`에서 수행).

---

## 2. 캐스케이드 제어 아키텍처와 부호 규약

```
[바깥 루프: 50Hz 속도·위치 PI (speed_loop)]
  wheelSpeedCps (앞=+) ─▶ speedRps = wheelSpeedCps / 380.0
                       ─▶ tiltOffsetDeg = clamp(-(vkp * speedRps + vki * posRev), -6.0°, +6.0°)
                                   │
                                   ▼
                     effectiveTargetDeg = pid.targetDeg + tiltOffsetDeg
                                   │
                                   ▼
[안쪽 루프: 200Hz 각도 PID (angle_pid)]
  error = filterDeg - effectiveTargetDeg ─▶ forwardCmd ─▶ anglePidToMotorBoardCmd() ─▶ 모터 보드
```

### 부호 검증 (`실측` 좌표계 기반)
- `filterDeg`: 앞(화면 쪽) `+`, 뒤 `-`.
- `wheelSpeedCps`: 앞으로 굴러감 `+`, 뒤로 굴러감 `-` (한 바퀴 ≈ 370~390 카운트 → 정규화 상수 `kSpeedLoopCountsPerRev = 380.0f`).
- `angle_pid`: `error = angleDeg - targetDeg`, `forwardCmd > 0`이면 바퀴를 앞으로 구동.
- **앞으로 달릴 때(`speedRps > 0`)**: `tiltOffsetDeg < 0` → `effectiveTargetDeg`가 뒤(`-`)로 이동 → 몸통을 뒤로 눕혀 감속·정지.
- **뒤로 달릴 때(`speedRps < 0`)**: `tiltOffsetDeg > 0` → `effectiveTargetDeg`가 앞(`+`)으로 이동 → 몸통을 앞으로 숙여 감속·정지.
- **외란으로 앞으로 밀렸을 때(`posRev > 0`, `vki > 0`)**: `tiltOffsetDeg < 0` 유지 → 천천히 뒤로 굴러 원래 자리(`posRev → 0`)로 복귀.

---

## 3. 펌웨어 `speed_loop` 모듈 설계

파일: `firmware/balance/src/speed_loop.{h,cpp}` (순수 C++, Arduino/M5/FreeRTOS 의존 없음, `pio test -e native` 호환)

### 상수 및 구조체
```cpp
constexpr float kSpeedLoopCountsPerRev = 380.0f;  // Bala2 엔코더 실측 370~390 counts/rev 중앙값
constexpr float kSpeedLoopMaxTiltDeg = 6.0f;      // 목표 각도 보정 절대 상한(±6°)
constexpr float kSpeedLoopMaxDtSec = 0.2f;        // 단일 스텝 적분 dt 상한(장시간 지연 방어)

struct SpeedLoopState {
  float posRev;  // 적분 위치(바퀴 회전 수, 앞 = +)
};

struct SpeedLoopOutput {
  float speedRps;       // 정규화 속도 (rev/s, 앞 = +)
  float pDeg;           // 속도 비례 항 (-vkp * speedRps)
  float iDeg;           // 위치 적분 항 (-vki * posRev)
  float tiltOffsetDeg;  // 최종 보정 각도 ([-maxTiltDeg, +maxTiltDeg])
};

void speedLoopReset(SpeedLoopState& state);
SpeedLoopOutput speedLoopStep(SpeedLoopState& state, float vkp, float vki,
                              float wheelSpeedCps, float dtSec,
                              float maxTiltDeg = kSpeedLoopMaxTiltDeg);
```

### 연산 및 안전 규칙
1. **비정상 입력 방어**: `vkp`, `vki`, `wheelSpeedCps`, `dtSec`, `maxTiltDeg` 중 하나라도 `!isfinite`, 또는 `dtSec <= 0`, `maxTiltDeg <= 0`, `vkp < 0`, `vki < 0`이면 `state`를 바꾸지 않고 전부 `0`을 반환한다.
2. **정규화**: `speedRps = wheelSpeedCps / kSpeedLoopCountsPerRev`, `dt = min(dtSec, kSpeedLoopMaxDtSec)`.
3. **비례항**: `pDeg = -(vkp * speedRps)`.
4. **적분항 및 안티와인드업**:
   - `vki <= 0.0f`이면 `state.posRev = 0.0f`, `iDeg = 0.0f` (적분 끄기 시 잔여 위치 즉시 소거).
   - `vki > 0.0f`이면:
     - `maxPosRev = maxTiltDeg / vki`로 기존 `state.posRev` 클램프.
     - `preTotal = pDeg - vki * state.posRev`.
     - 조건부 적분: 이미 출력이 `maxTiltDeg`에 포화(`preTotal <= -maxTiltDeg && speedRps > 0` 또는 `preTotal >= maxTiltDeg && speedRps < 0`)되어 있고 `speedRps`가 포화를 더 키우는 방향이면 적분을 멈춘다. 반대 방향(회복 방향)이면 정상 적분한다.
     - 적분 후 `state.posRev`를 `[-maxPosRev, +maxPosRev]`로 클램프하고 `iDeg = -(vki * state.posRev)`.
5. **최종 클램프**: `tiltOffsetDeg = clamp(pDeg + iDeg, -maxTiltDeg, +maxTiltDeg)`.

### `controlTask` 통합 (`firmware/balance/src/main.cpp`)
- `SpeedLoopState speedLoopState`와 `float tiltOffsetDeg = 0.0f`를 `controlTask` 로컬 상태로 둔다.
- **200Hz 각도 PID 직전**:
  - `safetyOut.allow && hasRate`이면 `PidParams effectivePid = pid; effectivePid.targetDeg = pid.targetDeg + tiltOffsetDeg;`로 `anglePidStep(...)` 호출.
  - `!safetyOut.allow`이면 기존 `anglePidReset(pidState)`와 함께 `speedLoopReset(speedLoopState); tiltOffsetDeg = 0.0f;`를 수행.
- **50Hz 엔코더 읽기 성공 직후 (`wheelSpeedStep` 바로 아래)**:
  - `if (safetyOut.allow && ws.valid)`이면 `SpeedLoopOutput sl = speedLoopStep(speedLoopState, pid.vkp, pid.vki, wheelSpeedCps, encDtSec); tiltOffsetDeg = sl.tiltOffsetDeg;`.
  - 아니면(`!safetyOut.allow`) `speedLoopReset(speedLoopState); tiltOffsetDeg = 0.0f;`.
- **`ControlSnapshot` / `printStatus`**:
  - `ControlSnapshot`에 `float tiltOffsetDeg` 필드 추가.
  - `printStatus()` 맨 끝에 `tilt_off=%.2f`만 덧붙여 기존 키·순서를 보존한다.

---

## 4. 파라미터·프로토콜·NVS·서버·UI 확장

### 파라미터 규격 (`pid_params` & 서버 `PID_PARAM_BOUNDS`)
| 키 | 설명 | 범위 | 기본값 | 단위 |
|---|---|---:|---:|---|
| `kp` | 각도 비례 | `0.0 ~ 200.0` | `0.0` | `cmd / deg` |
| `ki` | 각도 적분 | `0.0 ~ 100.0` | `0.0` | `cmd / (deg·s)` |
| `kd` | 각도 미분 | `0.0 ~ 50.0` | `0.0` | `cmd / (deg/s)` |
| `target_deg` | 기준 균형 각도 | `-10.0 ~ 10.0` | `0.0` | `deg` |
| `vkp` | 속도 비례 | `0.0 ~ 50.0` | `0.0` | `deg / (rev/s)` |
| `vki` | 속도 적분(위치) | `0.0 ~ 50.0` | `0.0` | `deg / rev` |

- `pidParamsReset()`은 6개 모두 `0.0f`로 초기화한다.
- 부분 갱신(`pid set vkp=2.0`)은 기존과 동일하게 지정한 키만 바꾸고 나머지는 유지한다(원자적 검증).

### NVS 하위 호환 (`firmware/balance/src/pid_store.cpp`)
- 이름공간 `"balpid"`, 키 `"ver"` / `"vals"` 유지.
- `kVersionV1 = 1` (`StoredPidValuesV1`: 4 floats, 16B), `kVersion = 2` (`StoredPidValuesV2`: 6 floats, 24B).
- `loadPidParams()`:
  - `ver == 2 && len == sizeof(StoredPidValuesV2)` → 6개 모두 로드.
  - `ver == 1 && len == sizeof(StoredPidValuesV1)` → 기존 4개 로드 + `vkp = 0.0f, vki = 0.0f`로 채워 성공 반환(기존 `50/1/2/2` 무손실 유지).
- `savePidParams()`: 항상 `ver = 2`로 6개 저장.

### 양방향 UDP 프로토콜 하위 호환 (`#cmd1` / `#ack1`)
- **`#cmd1`**: 포맷 변경 없음(`k=v;...` 페이로드에 `vkp`, `vki` 키 추가).
- **`#ack1`**:
  - 펌웨어 송신(16필드): `#ack1,<dev>,<boot>,<seq>,<status>,<detail>,<t_ms>,<rev>,<persisted>,<kp>,<ki>,<kd>,<target_deg>,<vkp>,<vki>,<auth>\n`
  - 서버 수신(`parse_verified_ack`): **14필드(구 펌웨어, `vkp=0.0, vki=0.0` 간주)와 16필드(신 펌웨어) 모두 수락**.

### 시리얼 명령 (`pid_protocol.cpp`, `main.cpp`)
- `pid set vkp=2.0 vki=0.5` 등 6개 키 모두 파싱·검증.
- 시리얼 응답 및 부팅 출력: `pid: ok rev=... kp=... ki=... kd=... target_deg=... vkp=... vki=... persisted=...`.

### `balancing-robot-v1` CLI 확장 (`tools/tune.py`)
- `set` 서브커맨드에 `--vkp`, `--vki` 옵션 추가(유한 실수 검증).
- 성공 요약 줄에 `vkp=... vki=...` 포함(응답에 없으면 `0.0` 폴백).
