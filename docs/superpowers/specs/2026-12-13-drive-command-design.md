# 조종 명령 통로(`#drv1`)와 안전장치 설계 (SCRUM-438)

- 상위: SCRUM-434 (원격 조종으로 앞뒤로 가고 돌기), 결정: SCRUM-437 결과 댓글(2026-12-13)
- 범위: 펌웨어 `firmware/balance` + 대시보드(`agent-job-scheduler`의 `robot_telemetry`·`dashboard`)
- 범위 밖: 목표를 속도 루프에 넣는 제어 로직(SCRUM-440), 좌우 차동(SCRUM-442), PC 키보드 도구(SCRUM-439)

## 1. 결정 요약 (SCRUM-437)

| 항목 | 값 |
|---|---|
| 입력 장치 | PC 키보드(`tools.py drive`, SCRUM-439). 메시지는 장치 무관 |
| 통로 | 조종 전용 `#drv1`, PC → 로봇 직접 UDP, 응답 없음, 최신 명령만 씀 |
| 앞뒤 상한 | ±0.3 rev/s (`kDriveMaxSpeedRps`) |
| 회전 상한 | ±90 deg/s (`kDriveMaxTurnDps`) |
| 데드맨 | 300ms (`kDriveLeaseMs`). PC는 50ms마다 보낸다 |
| 데드맨 발동 시 | 목표 0(그 자리에 서기). 모터 0이 아니다 |
| 원격 시작 | 불가. 밸런싱 시작은 A 길게(0.5초)뿐 |

## 2. 메시지 형식 `#drv1`

```
#drv1,<device_id>,<boot_id>,<seq>,<v_rps>,<w_dps>,hmac256:<64 소문자 hex>\n
```

- 정확히 7필드(쉼표 6개). 끝의 `\n`(또는 `\r\n`)은 있어도 없어도 된다. 그 밖의 제어문자(0x00~0x1f, 0x7f)가 있으면 거부.
- 최대 길이 128바이트(`kDriveMaxPacketBytes`). 넘으면 거부.
- 서명: `HMAC-SHA256(TELEMETRY_HMAC_KEY, <마지막 쉼표 앞까지의 바이트>)`의 소문자 hex. `#cmd1`과 같은 키·같은 방식(`hmac_sha256.h`의 `hmacSha256`, `bytesToLowerHex`, `constantTimeEqual`)이다. 키가 비어 있으면 모두 거부(fail-closed).
- 검사 순서(`#cmd1`과 같다): 접두사 → 제어문자 → 키 비었는지 → 필드 수·빈 필드 → **HMAC** → 세션(`device_id`·`boot_id`) → `seq`(1 이상 uint32, 엄격한 10진) → `v_rps`·`w_dps`(유한 10진 실수, `#cmd1`의 `parseFiniteDecimalFloat`와 같은 규칙: 공백·`0x`·`nan`·`inf`·꼬리 문자 거부).
- 범위를 넘는 값은 거부하지 않고 **자른다**(클램프는 4절 목표 상태에서 한다). 파서는 유한성만 본다.
- 부호: `v_rps` 앞 = +, `w_dps` 왼쪽(반시계, 위에서 봤을 때) = +.
- 순번: `seq`가 지금까지 받은 최대값보다 클 때만 받는다(같거나 작으면 버림, 재전송·지연 패킷 무시). 부팅마다 `boot_id`가 바뀌므로 PC는 새 `boot_id`에서 1부터 다시 센다.
- 응답 없음. 받았는지는 텔레메트리(6절)와 시리얼 `net:` 줄 카운터로 본다.

### 받는 곳

- 로봇이 고정 UDP 포트 **5051**(`DRIVE_PORT`, `wifi_secrets.h`에서 바꿀 수 있고 기본 5051)에 별도 `WiFiUDP` 소켓을 연다. 기존 텔레메트리 소켓은 `udp.begin(0)`(임의 포트)이라 PC가 직접 보낼 수 없기 때문이다.
- Wi-Fi가 연결될 때 열고(`begin`), 끊기거나 네트워크를 끌 때 닫는다(`stop`). 텔레메트리 소켓과 같은 자리에서 한다.
- 로봇 찾기: 연결되면 mDNS 호스트 이름 `TELEMETRY_DEVICE_ID`(기본 `bala2-v1` → `bala2-v1.local`)를 건다(`ESPmDNS`). 끊기면 내린다. 대비책으로 시리얼 `net:` 줄 끝에 `ip=<로컬 IP>`를 붙인다(연결 전에는 `ip=-`).
- `boot_id`: PC 도구는 대시보드 `GET /api/robot/params` 응답의 `bootId`를 쓴다(이미 있음).
- 한 netTask 틱(10ms)에 조종 소켓에서 최대 4패킷을 처리한다.

## 3. 펌웨어 모듈 `drive_cmd` (순수 C++, `pio test -e native`)

`firmware/balance/src/drive_cmd.h/.cpp`. Arduino·M5·FreeRTOS 헤더를 넣지 않는다. `platformio.ini`의 native `build_src_filter`에 `+<drive_cmd.cpp>`를 더한다.

```cpp
constexpr size_t kDriveMaxPacketBytes = 128;
constexpr float kDriveMaxSpeedRps = 0.3f;
constexpr float kDriveMaxTurnDps = 90.0f;
constexpr uint32_t kDriveLeaseMs = 300;

enum class DriveParseResult { Ok, Ignored, BadAuth, BadSession, InvalidFormat, InvalidParam };

struct DriveCommand {
  uint32_t seq;
  float speedRps;  // 앞 = +, 아직 자르지 않은 값(유한)
  float turnDps;   // 왼쪽 = +
};

// 2절 형식을 검증·파싱한다. Ok가 아니면 out은 0으로 채운다.
DriveParseResult driveParseVerifiedCommand(const char* raw, size_t rawLen,
                                           const char* expectedDeviceId,
                                           const char* expectedBootId, const char* hmacKey,
                                           DriveCommand& out);

// 순번 추적(최대값보다 클 때만 true를 돌려주고 갱신).
struct DriveSeqTracker { uint32_t lastSeq; };
void driveSeqTrackerInit(DriveSeqTracker& t);
bool driveSeqTrackerAccept(DriveSeqTracker& t, uint32_t seq);

// 목표 상태(제어 태스크가 소유). 4절 규칙.
enum class DriveReason { Idle, Active, Lease, Gate, Rearm };
struct DriveState {
  float speedRps;      // 자른 값
  float turnDps;
  uint32_t rxMs;       // 마지막 명령을 받은 millis
  bool hasCmd;         // 받은 명령이 하나라도 있는가
  bool needNeutral;    // 게이트가 막힌 뒤 0 명령을 받아야 다시 움직인다
};
struct DriveOutput {
  float speedRps;      // 제어에 넘길 목표(막히면 0)
  float turnDps;
  DriveReason reason;
};
void driveStateInit(DriveState& s);  // needNeutral = true로 시작한다
void driveStateOnCommand(DriveState& s, float speedRps, float turnDps, uint32_t rxMs);
DriveOutput driveStateStep(DriveState& s, uint32_t nowMs, bool gateAllow);
```

## 4. 목표 상태 규칙 (안전 핵심, 단위 테스트로 지킨다)

1. **자르기**: `driveStateOnCommand`가 `speedRps`를 ±`kDriveMaxSpeedRps`, `turnDps`를 ±`kDriveMaxTurnDps`로 자른다. 유한하지 않은 값이 들어오면(파서를 거쳐 오지 않은 경우 대비) 0으로 본다.
2. **게이트**: `driveStateStep`에 `gateAllow == false`가 들어오면 출력 0, `reason = Gate`, 저장한 목표를 지우고 `needNeutral = true`로 둔다. 모터 출력은 지금처럼 `motor_safety` 게이트만 결정한다. 조종 목표는 게이트를 열거나 우회하지 못한다.
3. **재무장(중립)**: `needNeutral`이면 출력 0, `reason = Rearm`. `speedRps == 0 && turnDps == 0`인 명령을 받으면 `needNeutral = false`. 키를 누른 채 밸런싱을 켜거나 래치가 풀렸을 때 로봇이 갑자기 튀어 나가지 않게 한다(버튼 A의 재무장과 같은 생각). 부팅 직후에도 `needNeutral = true`다.
4. **데드맨**: 명령이 없거나(`!hasCmd`) `nowMs - rxMs > kDriveLeaseMs`(부호 없는 뺄셈으로 millis 넘침에 안전)이면 출력 0, `reason = Lease`(받은 적 없으면 `Idle`). 만료되면 저장 목표도 지운다(늦은 패킷 없이 되살아나지 않게). 만료 뒤 새 명령이 오면 다시 따른다(중립 요구는 게이트가 막혔을 때만).
5. 그 밖에는 저장한(자른) 목표를 그대로 내고 `reason = Active`.
6. 판단 순서: 게이트 → 재무장 → 데드맨 → 활성.

## 5. 펌웨어 연결

- **공유 상태**(`shared_state`): netTask가 검증을 통과하고 순번도 통과한 명령을 스핀락으로 게시한다: `sharedPublishDriveCmd(speedRps, turnDps, rxMs)`. 단조 증가 `rxCount`를 함께 올린다. 제어 태스크는 `sharedReadDriveCmd()`로 읽어 `rxCount`가 바뀌었을 때만 `driveStateOnCommand`를 부른다.
- **제어 태스크**(`main.cpp`): 모터 명령 차례마다 `safetyStep` 뒤에 `driveStateStep(driveState, millis(), safetyOut.allow)`를 부른다. 결과 `drive.speedRps`·`drive.turnDps`를 스냅샷·텔레메트리 샘플에 넣는다.
  - **사용자 몫 자리**: 목표를 속도 루프에 넣는 곳(SCRUM-440)과 좌우 바퀴 차이(SCRUM-442)는 코드를 쓰지 않고 `// TODO(SCRUM-440): ...`, `// TODO(SCRUM-442): ...` 주석으로 자리만 표시한다. **이번 변경으로 모터 동작은 1비트도 바뀌지 않는다**(지금처럼 `setMotorSpeed(cmd, cmd)`).
- **스냅샷**(`ControlSnapshot`): `driveSpeedRps`, `driveTurnDps`, `driveReason`을 끝에 더한다.
- **시리얼 상태 줄**: 끝에 ` drv_v=%.2f drv_w=%.1f drv=<reason>`을 덧붙인다(기존 키·순서 유지). reason 이름: `idle`·`active`·`lease`·`gate`·`rearm`.
- **시리얼 `net:` 줄**: 끝에 ` rx_drv=%lu rx_drv_inv=%lu ip=<IP 또는 ->`. `NetStatus`에 `rxDrive`, `rxDriveInvalid`를 더한다(서명·세션·형식 실패와 순번 탈락 모두 `rxDriveInvalid`).
- 화면(`ui`)은 이번에 바꾸지 않는다.

## 6. 텔레메트리 14열 (두 레포 계약)

프로토콜 v1 헤더(`#v1,...`)는 그대로 두고, 샘플 줄을 12열에서 **14열**로 늘린다.

```
t_ms,mode,tilt,gyro,filt,gx,bat,jitter_max_us,enc_l,enc_r,motor_l,motor_r,drv_v,drv_w
```

- `drv_v`: 제어 태스크가 쓴 조종 목표 앞뒤 속도(rev/s, 앞 = +), `drv_w`: 목표 회전 속도(deg/s, 왼쪽 = +). 둘 다 4절의 **출력**(자르고·게이트·데드맨을 거친 값)이다.
- 형식은 다른 실수 열과 같다(`%.2f`, 유한하지 않으면 `nan`). 5샘플 패킷도 1024바이트 안에 든다.
- HMAC은 지금처럼 패킷 전체에 건다. 헤더 형식은 바뀌지 않는다.

### 대시보드 쪽(agent-job-scheduler) 요구

1. `robot_telemetry/protocol.py`의 샘플 파서가 **12열과 14열을 모두** 받는다. 12열이면 `drv_v = drv_w = 0.0`. 다른 열 수는 지금처럼 거부. `drv_v`·`drv_w`는 기존 실수 열 규칙(`nan` 허용 여부 포함)을 따른다.
2. 저장(`storage.py`): `samples`에 `drv_v REAL NOT NULL DEFAULT 0.0`, `drv_w REAL NOT NULL DEFAULT 0.0`을 `_ensure_schema()`의 무중단 `ALTER TABLE ... ADD COLUMN`으로 더한다(SCRUM-367 `vkp`·`vki` 때와 같은 방식). 읽기 전용 조회는 구 DB에서도 예외 없이 0.0을 돌려준다. `nan`은 기존 실수 열과 같은 방식으로 저장한다.
3. 응답: 샘플 API·SSE `samples` 이벤트·세션 CSV에 `drvV`·`drvW`(CSV는 `drv_v`·`drv_w` 열)를 더한다. `/robot` 그래프에 선을 더하는 것은 선택이다.
4. 테스트: 12열·14열 파싱, 13·15열 거부, 구 DB 마이그레이션, CSV 열.
5. **배포 순서**: 대시보드(12·14열 모두 허용)를 홈서버에 먼저 반영한 뒤에 14열 펌웨어를 굽는다. 반대로 하면 반영 전까지 모든 샘플이 버려진다.

## 7. 펌웨어 단위 테스트 (`test/test_drive_cmd`)

- 파서: 정상 패킷(끝 `\n` 유무), 접두사 다름 → Ignored, 키 빔 → BadAuth, 서명 틀림·길이 틀림 → BadAuth, device/boot 다름 → BadSession, 필드 6·8개·빈 필드 → InvalidFormat, seq 0·음수·11자리·공백 → InvalidFormat, `nan`·`inf`·`0x1p3`·`1.0abc`·공백 → InvalidParam, 제어문자 → InvalidFormat, 128바이트 초과 → InvalidFormat. 서명 계산은 테스트 안에서 `hmacSha256`로 만든다.
- 순번: 0 거부, 증가만 통과, 같은 값·작은 값 거부.
- 목표 상태: 부팅 직후 Rearm, 중립 명령 뒤 Active, 클램프(±0.5 → ±0.3, ±200 → ±90), 300ms 정확히는 유지·301ms는 Lease, 만료 뒤 목표 지워짐, 게이트 막힘 → 0·Gate, 게이트가 다시 열려도 중립 전에는 Rearm, millis 넘침(rxMs = 0xFFFFFF00, now = 0x00000010) 정상, 비유한 입력 → 0.
- 텔레메트리: 14열 포맷 검사(기존 `test_telemetry_hmac` 갱신).

## 8. 검증

- `cd firmware/balance && pio test -e native` 전부 통과, `pio run` 빌드 통과.
- 실기(굽기 담당): 부팅 시리얼에 상태 줄 끝 `drv_v=0.00 drv_w=0.0 drv=rearm`, `net:` 줄에 `rx_drv=0 rx_drv_inv=0 ip=...`. 실제 조종 E2E는 SCRUM-439 도구가 생긴 뒤 한다.
