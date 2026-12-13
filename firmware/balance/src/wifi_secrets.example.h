#pragma once
// 이 파일을 wifi_secrets.h로 복사해 집 Wi-Fi와 수신기 IP를 채운다.
// wifi_secrets.h는 .gitignore에 등록되어 커밋되지 않는다.
#define WIFI_SSID ""
#define WIFI_PASSWORD ""
#define TELEMETRY_HOST ""
#define TELEMETRY_PORT 5050
#define TELEMETRY_DEVICE_ID "bala2-v1"
#define TELEMETRY_HMAC_KEY ""
// 조종 명령 #drv1(SCRUM-438)을 받는 UDP 포트. 이 줄이 없으면 5051.
#define DRIVE_PORT 5051
