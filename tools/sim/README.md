# bala-sim (Bala2 Fire PC 시뮬레이터)

`firmware/balance/src/control_step.cpp`의 실제 펌웨어 제어 코드를 g++ 공유 라이브러리(`.dll`/`.so`)로 빌드해 `ctypes`로 부르고, 파이썬 2자유도 물리 모델(1kHz)과 200Hz 센서 모델로 시뮬레이션하는 도구입니다.

## 실행 방법

레포 루트에서 `tools.py`로 실행합니다(`--no-show`를 주면 창을 띄우지 않고 파일만 저장합니다).

```bash
python tools.py sim --live
python tools.py sim stand --no-show
python tools.py sim push --no-show
python tools.py sim vkp50 --compare docs/journal/data/2026-12-12-speed-loop-tuning-session28-highlights.csv --segment vkp50_limit_cycle --no-show
python tools.py sim vkp0-push --no-show
python tools.py sim drive-step --no-show
```

## 시나리오와 주요 옵션

- 실시간 놀이터: `--live` (키보드로 조종·밀기 `X`/`Z`, 슬라이더로 계수 6개 실시간 변경, `P` 일시정지, `R` 다시 세우기, `[`/`]` 배속, `Esc` 닫기. 시나리오 인자는 무시)
- 시나리오: `stand`, `push`, `vkp50`, `vkp0-push`, `drive-step`
- 길이·초기값·잡음: `--seconds 10`, `--tilt0 1.5`, `--noise`, `--seed 0`
- 계수 덮어쓰기: `--kp --ki --kd --target-deg --vkp --vki`
- 외란·조종 계단: `--push T:힘N[:지속초]`, `--drive T:속도rps[:회전dps]`
- 실측 겹쳐 보기: `--compare <CSV 경로> [--segment <구간 이름>]`
- 물리 파라미터 파일·출력 위치: `--params tools/sim/params.json`, `--out tools/sim/runs`

## 출력과 빌드

- 결과 CSV(텔레메트리 14열 + 시뮬 전용 열), 그래프 PNG, 실행 메타데이터 JSON이 `tools/sim/runs/`에 저장됩니다(git 무시).
- `firmware/balance/src/`의 제어 소스·헤더나 `tools/sim/native/sim_api.cpp`가 수정되면 실행 시 `tools/sim/build/bala_ctrl.{dll,so}`를 자동으로 다시 빌드합니다. MinGW-w64 `g++`가 PATH에 필요합니다.
- 물리 파라미터는 `tools/sim/params.json`에 `실측`·`추정` 근거와 함께 정리되어 있습니다.
