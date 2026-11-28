# serial-plot

밸런싱 로봇(`firmware/balance`)이 시리얼로 보내는 상태 줄을 PC에서 실시간 그래프로 보는 도구다.

- `serial_plot.parse`: 시리얼 줄(bytes)을 ASCII로 디코딩하고 `t=` 상태 줄을 key=value로 나눈다.
- `serial_plot.buffer`: 최근 시간 창만 남기는 버퍼. 문자열 값(`mode`, `motor`)은 그래프에 쓰지 않는다.
- `serial_plot.logfile`: 기록 파일에 **파싱한 값이 아니라 받은 원시 줄**과 PC 단조 시각을 남기고 다시 읽는다.
- `serial_plot.sources`: 백그라운드 스레드로 시리얼을 읽는 공급원. 기본은 DTR/RTS를 내린 채 열어 보드를 리셋하지 않는다.
- `serial_plot.plot`: `;`(패널)·`,`(겹칠 키)로 그래프를 그린다.
- `serial_plot.cli`: `serial-plot` 명령줄 진입점.

## 사용법

레포 루트에서:

```
# 실시간 (레포 루트에서)
uv run --directory tools/serial-plot serial-plot --port COM4 --panels "tilt;ay,az;gx,gy,gz"

# 기록 파일 재생해서 PNG로 저장(창을 띄우지 않음)
uv run --directory tools/serial-plot serial-plot --replay logs/20261128-233000.log --panels "tilt;gx,gy,gz" --png ../../docs/journal/img/drift.png
```

| 옵션 | 기본 | 뜻 |
|---|---|---|
| `--port` | 없음 | 시리얼 포트(실시간). `--replay`와 둘 중 하나만, 꼭 하나 |
| `--baud` | 115200 | 보율 |
| `--reset` | 끔 | 포트를 연 뒤 RTS를 0.1초 올렸다 내려 보드를 리셋 |
| `--replay` | 없음 | 기록 파일 재생 |
| `--panels` | `tilt` | `;`로 패널(위아래 서브플롯)을, `,`로 한 패널 안에 겹칠 키를 나눈다 |
| `--window` | 10 | 실시간 화면에 보일 최근 초 수. 재생에서는 무시(전체) |
| `--log-dir` | `logs` | 실시간 기록 폴더(`--directory` 기준이면 `tools/serial-plot/logs/`). 파일 이름 `YYYYMMDD-HHMMSS.log` |
| `--png` | 없음 | 재생 결과를 PNG로 저장하고 끝낸다(창 없음). `--replay`와만 쓴다 |

실시간 기록 파일은 첫 줄이 `# serial-plot port=<포트> baud=<보율> start=<로컬 ISO 시각>`이고,
그 아래로 `{PC 단조 시각(초)}\t{받은 원시 줄}`이 남는다. 파싱에 실패한 부팅 로그와
`wired: on`도 버리지 않고 그대로 남는다.

## 개발

레포 루트에서:

```
uv run --directory tools/serial-plot pytest -q
```

테스트는 실제 시리얼 포트를 열지 않고 가짜 줄 공급원을 쓰며, matplotlib는 `Agg` 백엔드로
창을 띄우지 않는다.
