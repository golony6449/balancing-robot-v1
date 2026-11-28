# backup

M5Stack Bala2 Fire 공장 펌웨어의 플래시 전체 덤프(2026-11-28, esptool v5.7.0 `read-flash 0 ALL`).

- 칩: ESP32-D0WDQ6-V3 (rev v3.1), 플래시 16MB
- SHA256: `12A2BA58B54540CC649AF55B198C48271964120D4F92D5A81C695D534AC1B108`
- NVS(0x9000)에 이 기기의 자이로 보정값(`Bala2Cal`: gryo_x/y/z)이 들어 있다.

| 파티션 | 오프셋 | 크기 |
|---|---|---|
| nvs | 0x009000 | 0x005000 |
| otadata | 0x00e000 | 0x002000 |
| app0 | 0x010000 | 0x140000 |
| app1 | 0x150000 | 0x140000 |
| spiffs | 0x290000 | 0x170000 |

복원:

```
uvx --from esptool esptool --port COM4 --baud 921600 write-flash 0 backup/bala2-factory-16MB.bin
```
