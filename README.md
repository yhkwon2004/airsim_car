# AirSim Car Lab

AirSimNH의 Neighborhood 지도에서 차량이 시계 방향으로 순환한다. 전방 깊이 영상으로 정지·이동 장애물을 감지하고, 향후 3초를 예측해 경로 추종·우회·제동을 선택한다.

## VS Code에서 실행

1. **터미널 → 작업 실행 → 차량 0 · AirSim 열기**를 실행한다. 차량 선택 창에서 **예(Y)**를 누른다.
2. **터미널 → 새 터미널**로 숫자 조작 메뉴를 연다.

| 키 | 동작 |
| --- | --- |
| `0` | 브레이크를 걸고 대기 |
| `1` | AirSim 차량을 출발 위치로 초기화 |
| `2` | 도로 경로를 계속 순환 |
| `3` | 세 바퀴 주행 후 정지 |
| `4` | 현재 위치와 속도 표시 |
| `9` | 정지 후 콘솔 종료 |

일반 셸은 새 터미널의 프로필 목록에서 **PowerShell**을 선택한다. 다른 컴퓨터에서는 Python 3.12로 아래 명령을 실행하고 AirSim 설치 위치가 다르면 `start-sim.ps1`의 `-AirSimExe`에 경로를 지정한다.

```powershell
py -3.12 -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
.\.venv\Scripts\python.exe -m car_lab drive --laps 3 --reset
```

## 주행 방식

차량의 NED 자세와 `neighborhood.json` 경로로 Pure Pursuit 조향을 계산한다. 기본 목표 상한은 8.2 m/s(29.5 km/h)이며 코너에서는 감속한다. 깊이 영상에서 노면을 제외한 점을 격자로 묶어 정지 점유와 움직이는 군집을 추적한다. 중앙과 좌우 1.85 m 경로를 0.2초 간격으로 예측해, 중앙이 막히면 회피 경로를 선택하거나 제동한다. 정지 물체는 통과 중 카메라에서 사라져도 최근 위치를 보존한다. 차량은 AirSim 조향·가속·제동 API로 움직이며, 경로 이탈이나 충돌을 감지하면 정지한다. [AirSim 차량 API](https://microsoft.github.io/AirSim/apis/#apis-for-car)

터미널에 실제/목표 속도, 판단, 조향·가속·제동 입력, 중앙 경로 예상 충돌 시간(TTC), 선택한 경로 오프셋과 계산 시간을 표시한다. `runs/<실행 시각>/telemetry.csv`는 제어 주기별 기록이며 `report.json`은 거리, 완주 수, 충돌, 판단별 표본 수를 기록한다.

## 시험 재현

AirSim 차량 모드에서 다른 주행을 정지한 뒤 PowerShell 터미널에서 실행한다. 두 장애물 시험은 지정된 큐브를 시뮬레이터에 배치하고, 종료 시 제거한다. 시험 도구의 장애물 위치는 `actor.csv`에 저장하며 주행 제어에는 깊이 영상과 차량 자세를 사용한다.

```powershell
.\.venv\Scripts\python.exe -m unittest discover -s tests -v
.\.venv\Scripts\python.exe -m car_lab.scenario static
.\.venv\Scripts\python.exe -m car_lab.scenario approach
.\.venv\Scripts\python.exe -m car_lab drive --laps 2 --reset --timeout 450
```

버전별 변경 이유, 실패 사례와 재시험 결과는 [개발 일지](STUDY.md)에 기록한다.
