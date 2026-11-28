# serial-plot

밸런싱 로봇(`firmware/balance`)이 시리얼로 보내는 상태 줄을 PC에서 실시간 그래프로 보는 도구다.

- `serial_plot.parse`: 시리얼 줄(bytes)을 ASCII로 디코딩하고 `t=` 상태 줄을 key=value로 나눈다.
- `serial_plot.buffer`: 최근 시간 창만 남기는 버퍼. 문자열 값(`mode`, `motor`)은 그래프에 쓰지 않는다.
- `serial_plot.logfile`: 기록 파일에 **파싱한 값이 아니라 받은 원시 줄**과 PC 단조 시각을 남기고 다시 읽는다.

## 개발

레포 루트에서:

```
uv run --directory tools/serial-plot pytest -q
```
