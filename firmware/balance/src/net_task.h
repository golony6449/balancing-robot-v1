#pragma once
#include <stdint.h>

// Wi-Fi UDP 텔레메트리 전송·명령 수신 상태. netTask가 갱신하고 uiTask가 읽는다.
enum class NetState { Disabled, Connecting, Connected, Backoff };

struct NetStatus {
  bool enabled;     // 스트리밍을 켜려는 의사(설정이 비어 있으면 false)
  bool configured;  // wifi_secrets.h에 SSID·호스트·포트가 채워졌는지
  NetState state;   // netTask가 실제로 돌고 있는 상태
  int rssi;
  uint32_t txPackets;
  uint32_t dropSamples;
  uint16_t queueDepth;
  uint32_t rxCmds;
  uint32_t rxCmdInvalid;
  // 조종 명령 #drv1(SCRUM-438, UDP 포트 DRIVE_PORT 기본 5051). 서명·세션·형식 실패와 순번 탈락은 모두 invalid.
  uint32_t rxDrive;
  uint32_t rxDriveInvalid;
  char ip[16];  // 연결됐을 때 로컬 IP("192.168.0.10"), 아니면 "-"
};

// 시리얼 net: 줄에 쓰는 상태 이름("disabled"/"connecting"/"connected"/"backoff").
const char* netStateName(NetState state);

// 부팅마다 boot_id를 만들고 시크릿·목적지 IP를 준비한다. 태스크 생성 전 setup에서 한 번.
void netInit();

// 스트리밍 ON/OFF 의사 설정. 실제 Wi-Fi 시작·종료는 netTask가 한다.
void netSetEnabled(bool enabled);
bool netToggleEnabled();

NetStatus netGetStatus();

// Core 0에서 도는 Wi-Fi 상태 머신·UDP 전송 태스크.
void netTask(void* param);
