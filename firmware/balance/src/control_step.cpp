// 제어 한 틱의 순서(SCRUM-454). 펌웨어(main.cpp)와 PC 시뮬레이터(tools/sim)가 같이 쓴다.
// 이 파일을 고치면 펌웨어와 시뮬레이터 모두에 들어간다. 순서를 바꿀 때는 안전 게이트 규칙
// (모터에 0이 아닌 값을 쓰는 길은 safetyStep의 allow 하나뿐)을 지킨다.
#include "control_step.h"

#include <math.h>

#include "bala_motor.h"
#include "comp_filter.h"
#include "tilt.h"

void controlStateInit(ControlState& st, uint32_t estopCount, uint32_t estopClearCount,
                      uint32_t driveRxCount) {
  st.gyroDeg = 0.0f;
  st.filterDeg = NAN;
  st.gyroStarted = false;
  st.lastGyroUs = 0;
  st.motorCmdTicks = kMotorCmdDivisor;  // 첫 틱에서 바로 한 번 쓴다(정지)
  st.encoderTicks = kEncoderDivisor;    // 첫 틱에서 바로 한 번 읽는다
  st.motorL = 0;
  st.motorR = 0;
  st.motorOk = true;
  st.encL = 0;
  st.encR = 0;
  // 바퀴 속도(SCRUM-366): 엔코더 읽기가 성공한 차례마다 실측 dt로 차분한다.
  st.wheelSpeed = {};
  wheelSpeedReset(st.wheelSpeed);
  st.lastEncUs = 0;
  st.hasLastEnc = false;
  st.wheelSpeedRawCps = 0.0f;
  st.wheelSpeedCps = 0.0f;
  // 속도·위치 PI(SCRUM-367). 안전 게이트가 허용할 때만 적분하고, 막히면 매 틱 리셋한다.
  st.speedLoop = {};
  speedLoopReset(st.speedLoop);
  st.tiltOffsetDeg = 0.0f;
  // 각도 PID(SCRUM-364) 적분 상태. 안전 게이트가 막으면 매 틱 리셋한다.
  st.pid = {};
  anglePidReset(st.pid);
  st.pidDtAccumSec = 0.0f;
  // 안전 게이트(SCRUM-362). 시작 시점의 비상 정지 카운터를 "이미 본 값"으로 둔다.
  safetyInit(st.safety, estopCount, estopClearCount);
  st.safetyOut = {false, SafetyReason::Rearm};
  // 조종 목표 상태(SCRUM-438). 부팅 직후에는 중립 명령을 먼저 받아야 한다(Rearm).
  driveStateInit(st.drive);
  st.driveRxSeen = driveRxCount;
  st.driveOut = {0.0f, 0.0f, DriveReason::Rearm};
}

void controlStep(ControlState& st, const ControlInput& in, const ControlHw& hw,
                 ControlOutput& out) {
  const uint32_t nowUs = in.nowUs;

  // IMU는 내부 I2C를 쓰므로 콜백이 잠금 안에서 읽는다. 못 잠그면 이번 틱은 실패 샘플(ok=false)이다.
  const ImuSample s = hw.readImu(hw.ctx);

  // tilt: 가속도로 구한 각도
  const float tiltDeg = tiltFromAccel(s.ax, s.ay, s.az);

  // 자이로 적분: 각도 += 회전 속도 × 지난 시간 (SCRUM-371, 보정 없이 드리프트 관찰)
  bool hasRate = false;  // 이번 틱에 유효한 각속도(= 두 번째 유효 샘플부터)가 있는지
  float rateDegPerSec = 0.0f;
  if (s.ok) {               // 읽기 실패면 gx를 믿을 수 없으니 건너뛴다
    if (!st.gyroStarted) {  // 첫 읽기: 시각만 기억한다(dt가 부팅 후 전체 시간이 되지 않게)
      st.gyroStarted = true;
      st.filterDeg = tiltDeg;  // 필터는 가속도 각도에서 시작한다(NAN이면 다음 걸음에서 다시 시도)
    } else {
      const float dtSec = (float)(nowUs - st.lastGyroUs) / 1000000.0f;
      rateDegPerSec = -(s.gx - in.gyroOffset.x);  // 앞으로 기울 때 gx가 음수(실측)
      st.gyroDeg = st.gyroDeg + rateDegPerSec * dtSec;

      // 상보 필터(SCRUM-351): 자이로로 예측하고 가속도 각도로 조금씩 바로잡는다
      st.filterDeg = compFilterStep(st.filterDeg, rateDegPerSec, dtSec, tiltDeg, kFilterAlpha);
      hasRate = true;
      st.pidDtAccumSec += dtSec;
    }
    st.lastGyroUs = nowUs;
  }

  // SCRUM-364: 제어 틱마다 PID 설정(NVS 값 스냅샷)을 읽는다(부르는 쪽이 in.pid로 넘긴다).
  const PidParams& pid = in.pid;

  // 모터: 200Hz로 안전 게이트를 거쳐 각도 PID 출력을 쓰고, 50Hz로 엔코더를 읽는다.
  // 돌려도 되는 조건은 매번 안전 게이트가 판단한다.
  //  - NORMAL 모드(USB 분리·유선 모드 꺼짐), IMU·각도 유효, 기울기·비상 정지 래치 없음
  //  - 화면/관리 태스크가 갱신한 밸런싱 임대(lease) 기한이 아직 남아 있음(= 요청)
  // 게이트가 막으면 적분을 리셋하고 0을 쓴다. 이번 틱에 못 잠그면 다음 차례에 다시 쓴다.
  ++st.motorCmdTicks;
  if (st.motorCmdTicks >= kMotorCmdDivisor) {
    st.motorCmdTicks = 0;
    const float pidDtSec = st.pidDtAccumSec;  // 이번 명령에 쓸 dt. 정지 뒤에도 1주기 값만 들어간다
    st.pidDtAccumSec = 0.0f;
    const SafetyInput safetyIn = {in.mode,           s.ok,         st.filterDeg,
                                  in.motorRequested, in.estopCount, in.estopClearCount};
    st.safetyOut = safetyStep(st.safety, safetyIn);

    // 조종 목표(SCRUM-438): 새로 게시된 명령이 있으면 목표 상태에 넣고, 안전 게이트
    // 판단을 넣어 한 걸음 진행한다. 게이트가 막히면 목표도 0이다. 조종 목표는 게이트를 열거나
    // 우회하지 못하며, 이번 변경에서는 모터 명령에 쓰지 않는다(표시·텔레메트리만).
    if (in.drive.rxCount != st.driveRxSeen) {
      st.driveRxSeen = in.drive.rxCount;
      driveStateOnCommand(st.drive, in.drive.speedRps, in.drive.turnDps, in.drive.rxMs);
    }
    st.driveOut = driveStateStep(st.drive, in.nowMs, st.safetyOut.allow);

    int16_t cmd = 0;  // 보드에 쓸 값(+ = 뒤). 앞으로 굴리려면 음수
    if (st.safetyOut.allow && hasRate) {
      // 속도 루프(SCRUM-367)가 만든 보정 각도를 목표에 더해 안쪽 각도 PID에 넘긴다.
      // vkp=vki=0(기본값)이면 tiltOffsetDeg도 0이라 기존 SCRUM-365 동작과 같다.
      PidParams effectivePid = pid;
      effectivePid.targetDeg = pid.targetDeg + st.tiltOffsetDeg;
      const AnglePidOutput pidOut = anglePidStep(st.pid, effectivePid, st.filterDeg,
                                                 rateDegPerSec, pidDtSec, bala::kMotorLimit);
      cmd = anglePidToMotorBoardCmd(pidOut.forwardCmd);
    } else {
      anglePidReset(st.pid);
      speedLoopReset(st.speedLoop);
      st.tiltOffsetDeg = 0.0f;
    }

    ++st.encoderTicks;
    const bool readEncNow = (st.encoderTicks >= kEncoderDivisor);
    if (readEncNow) st.encoderTicks = 0;

    // TODO(SCRUM-442): 조종 목표 회전(drive.turnDps, deg/s, 왼쪽 = +)으로 좌우 바퀴 차이를 만든다.
    const int32_t cmdL = cmd;
    const int32_t cmdR = cmd;
    // 잠금 → 모터 쓰기 → (차례면) 엔코더 읽기 → 잠금 해제는 콜백 안에서 이 순서로 한다.
    const MotorIoResult io = hw.motorIo(hw.ctx, cmdL, cmdR, readEncNow);
    if (io.locked) {
      st.motorOk = io.writeOk;
      if (st.motorOk) {
        st.motorL = io.sentL;
        st.motorR = io.sentR;
      } else {
        st.motorL = 0;  // 쓰기에 실패하면 보드가 무엇을 받았는지 모른다. 표시는 0으로 둔다
        st.motorR = 0;
      }
      if (readEncNow && io.encRead) {
        st.encL = io.encL;
        st.encR = io.encR;
        // 실패한 차례는 lastEncUs를 건드리지 않아, 다음 성공 때 실제 간격으로 계산된다.
        const float encDtSec =
            st.hasLastEnc ? static_cast<float>(nowUs - st.lastEncUs) / 1000000.0f : 0.0f;
        st.lastEncUs = nowUs;
        st.hasLastEnc = true;
        const WheelSpeedOutput ws = wheelSpeedStep(st.wheelSpeed, st.encL, st.encR, encDtSec);
        st.wheelSpeedRawCps = ws.valid ? ws.rawAvgCps : 0.0f;
        st.wheelSpeedCps = ws.filteredCps;
        // 속도 루프는 엔코더 읽기가 성공한 50Hz 차례에만 한 스텝 적분한다(SCRUM-367).
        if (st.safetyOut.allow && ws.valid) {
          // TODO(SCRUM-440): 조종 목표 앞뒤 속도(drive.speedRps, rev/s, 앞 = +)를 속도 루프
          // 목표로 넣는다(지금은 목표 0 = 제자리 유지).
          const SpeedLoopOutput sl =
              speedLoopStep(st.speedLoop, pid.vkp, pid.vki, st.wheelSpeedCps, encDtSec);
          st.tiltOffsetDeg = sl.tiltOffsetDeg;
        } else if (!st.safetyOut.allow) {
          // 정지 중 바퀴가 굴러도 재개 시 적분이 튀지 않게 매번 지운다.
          speedLoopReset(st.speedLoop);
          st.tiltOffsetDeg = 0.0f;
        }
      }
    } else {
      st.motorOk = false;  // 못 잠갔으면 쓰지도 읽지도 않았다. 표시는 직전 값 그대로
    }
  }

  out.imu = s;
  out.tiltDeg = tiltDeg;
  out.gyroDeg = st.gyroDeg;
  out.filterDeg = st.filterDeg;
  out.hasRate = hasRate;
  out.rateDegPerSec = rateDegPerSec;
  out.motorOk = st.motorOk;
  out.motorL = st.motorL;
  out.motorR = st.motorR;
  out.encL = st.encL;
  out.encR = st.encR;
  out.safety = st.safetyOut;
  out.wheelSpeedRawCps = st.wheelSpeedRawCps;
  out.wheelSpeedCps = st.wheelSpeedCps;
  out.tiltOffsetDeg = st.tiltOffsetDeg;
  out.drive = st.driveOut;
}
