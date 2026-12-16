<div align="center">

# Input Shaper · 로봇팔과 진자 미로

두산 로봇팔로 실에 매단 공을 옮기며, 미로 코너에서 멈추지 않고도 입력 성형으로 흔들림을 얼마나 줄일 수 있는지 비교한다.

![Python 3.10 이상](https://img.shields.io/badge/Python-3.10%2B-3776AB) ![ROS 2 Jazzy](https://img.shields.io/badge/ROS_2-Jazzy-22314E) ![실기 주행 미검증](https://img.shields.io/badge/Robot-mock%20tested-9A5800)

[시작하기](#시작하기) · [동작 구조](#동작-구조) · [드라이버 연결](#드라이버-연결) · [검증 결과](#검증-결과) · [명령어](#명령어) · [자주 묻는 질문](#자주-묻는-질문)

`python3 run_main.py`로 로봇 연결 없이 입구 배치와 미로 주행을 시험한다.

<img src="hardware/pendulum_v2/preview/assembly.png" width="680" alt="진자 V2 손잡이, 공, 골인 컵 조립도">

</div>

## 시작하기

### 1. 새 PC에 코드 받기

비공개 저장소에 접근할 수 있는 GitHub 계정과 Git이 필요하다. 아래는 기존 두산 워크스페이스가 `~/ws_cobot_pjt/ws_dsr`에 있는 경우다. 위치가 다르면 `ws_dsr`의 상위 폴더에서 같은 `git clone` 명령을 실행한다.

```bash
mkdir -p ~/ws_cobot_pjt &&
    cd ~/ws_cobot_pjt &&
    git clone https://github.com/yg-gulbi/input-shaper.git Input_shaper_project_with_arm &&
    cd Input_shaper_project_with_arm
```

이미 복제했다면 로봇 정지와 프로그램 종료를 확인하고 프로젝트 폴더에서 `git status --short`로 변경 사항을 확인한다. 변경이 없으면 `git pull --ff-only`로 갱신한다. 기존 폴더에 Git으로 관리하지 않는 코드가 있다면 보존하고 새 폴더에 복제한다.

### 2. 로봇 없이 먼저 확인

Python 3.10 이상과 PyQt5가 설치된 데스크톱에서 실행한다. ROS 2 없이 미로 화면을 확인할 수 있다.

```bash
python3 run_main.py
```

[main 시뮬레이션](docs/main_입구와_주행.md)에서 줄 길이와 블록 높이를 입력하고 **파지 · 입구 배치**를 누른다. 손잡이를 모의 파지하고 공 밑면을 5 mm 띄운 채 ZVDD로 A1에 진입한다. 미로, 속도, 셰이퍼와 목적지를 선택하고 **주행 시작**을 누르면 현재 칸부터 A* 경로를 계산한다.

### 3. 수동 이동 미리보기

```bash
python3 run_jog.py
```

[test_mode](docs/수동_이동.md)에서 유효 줄 길이, 속도와 셰이퍼를 설정하고 **수평 이동 시작**을 누른다. 전진·후진·좌·우 버튼을 누르고 놓을 때 같은 필터를 적용한다. **이동 종료**까지 높이와 자세를 유지하며 그리퍼 명령은 보내지 않는다.

[자동 화면](docs/switch_main.png) · [수동 화면](docs/switch_test_mode.png) · [입구 배치](docs/main_entry.png) · [main 주행](docs/main_route.png) · [네 방향 시험 기록](docs/비자동_이동.png)

## 동작 구조

| 입력 | 경로와 명령 생성 | 검증 | 출력 |
|---|---|---|---|
| [미로](maze/maps/)와 [설정](config/) | [A* 탐색](src/planning/)과 [궤적 생성](src/trajectory/) | [진자 시뮬레이션](src/simulation/)과 [자동화 테스트](tests/) | main 경로와 예상 흔들림 |
| 방향, 줄 길이, 속도 | [입력 성형](src/input_shaper/)을 적용해 10 ms마다 목표 위치 계산 | [제어기 상태와 위치 피드백](src/robot/) 확인 | test_mode 궤적과 실행별 기록 |

## 드라이버 연결

드라이버 PC에는 **ROS 2 Jazzy, 빌드된 `ws_dsr`, 두산 드라이버와 메시지 패키지**가 별도로 필요하다. `sod`, `sodvir`, `sodreal`, `shaperui`는 각 PC의 셸 설정에 따라 제공된다. [공통 연결 창](docs/드라이버_연결.md)은 이미 실행 중인 드라이버에 연결한다. 같은 대상을 중복 기동하지 않는다.

| 대상 | UI에서 선택 | 준비 사항 |
|---|---|---|
| 이 PC의 가상 팔 | 가상 팔 → 이 PC | `sodvir` 환경, 도메인 10, `/dsr01` |
| 이 PC의 실기 | 실기 → 이 PC | 같은 PC의 로컬 전용 `sodreal`, 도메인 10, `/dsr01` |
| 다른 PC의 실기 | 실기 → 다른 PC | [드라이버 PC 안내](docs/드라이버_PC.md)에 따라 상대 PC에서 로컬 전용 드라이버와 `python3 run_controller.py --real`을 별도 터미널에서 실행 |

**두 PC로 운용할 때**는 양쪽 코드 버전과 [통신 설정](config/straight.json)을 맞춘다. 다른 PC에도 저장소를 복제했다면 해당 폴더에서 제어기를 실행할 수 있다. 원격 송신자 인증이 없으므로 신뢰할 수 있는 전용망에서만 사용한다.

UI를 표시할 PC에서 실행한다.

```bash
source ../ws_dsr/install/setup.bash && python3 run_ui.py
```

**연결 확인 후 제어 화면 열기**는 상태를 조회한다. 실기에서는 장비와 작업 공간, 정지 장치, TCP와 툴을 현장에서 확인한다. 수동 이동 전 **현재 위치 등록**을 누르고 그리퍼가 닫혀 있으면 파지 상태를 직접 확인한다. [실기 자동 주행](docs/main_실기.md)은 [실측 설정](config/main_real.json)을 채우고 파지를 확인해야 진행할 수 있다.

## 검증 결과

| 검증 대상 | 조건 | 결과 |
|---|---|---|
| [모의 드라이버와 통신](tests/test_split_loopback.py) | 2026-12-16 로컬 DDS 통합 검사 포함 | 115개 테스트 통과, 위치 명령 1,291개 중 1,291개 수신 |
| [수평 이동](tests/test_c1_jog.py) | 모의 제어기, ZVD, 줄 길이 300 mm, 10 mm/s | 그리퍼 열림·닫힘 모두 Z 239 mm 유지, 그리퍼 출력 쓰기 0건 |
| [V2 CAD 간섭](hardware/pendulum_v2/docs/verification.md) | 컵 입구에서 공 중심 수평 편차 비교 | 0.99 mm에서 여유 0.01 mm, 1.01 mm에서 간섭 |

모의 드라이버는 목표 위치를 피드백으로 복사한다. 두 PC 사이의 실제 통신, 실기 추종과 정지 시간, 공의 흔들림과 출력물 치수는 현장에서 별도로 검증해야 한다.

## 명령어

| 프로젝트 루트에서 실행 | 결과 | 조건 |
|---|---|---|
| `python3 run_ui.py` | 가상 팔·실기 선택, 상태와 ServoL 구독 확인 후 제어 창 열기 | [드라이버 별도 실행](docs/드라이버_연결.md) |
| `python3 run_main.py` | ZVDD 입구 이송 후 A* 주행 시뮬레이션 | Python 3.10 이상, PyQt5. 기본 4배속, `--rate 1`은 실시간 |
| `python3 run_main.py --virtual` | 로컬 ROS 2 가상 M0609 이송 및 주행 | [전용 가상 제어기](docs/main_입구와_주행.md) 실행 중, 도메인 182, `/shaper_sim`, RG2 모의 파지 |
| `python3 run_main.py --remote --execute` | [실기 자동 주행](docs/main_실기.md) · 파지 확인 후 ZVDD 입구 이송과 A* 목표 이동 | C-1 도메인 10, `/dsr01`, 실측값 및 준비점 확인 |
| `python3 run_jog.py` | 수동 이동 패널, 궤적과 명령 위치 표시 | PyQt5, 기본은 미리보기 |
| `python3 check_robot.py --controller` | 원격 제어 노드를 통한 읽기 전용 상태 조회 | 드라이버 PC에서 제어 노드 실행 중 |
| `python3 check_robot.py --remote` | 공용망에 직접 연결된 기존 드라이버 조회 | 로컬 전용 구성은 `--controller` 사용 |
| `python3 run_jog.py --remote --execute` | C-1 실기 test_mode 패널 | [TCP·툴·시작점 확인](docs/수동_이동.md) |
| `python3 run_straight.py` | 설정 파일의 셰이퍼로 미리보기 (초기값 ZVD) | Python 3.10 이상. 두 좌표가 비어 있으면 상대좌표 예제 |
| `python3 run_straight.py --shaper zv` | 이번 실행의 직진 구간에만 적용 | `none`, `zv`, `zvd`, `zvdd` 중 하나를 선택 |
| `python3 run_maze.py --build` | 지도 10종과 오프라인 HTML 생성 | [일반 미로](docs/미로_경로.md), `--hard` 추가 시 [고난도 미로](docs/고난도_미로.md) |
| `python3 pack_controller.py` | `output/input_shaper_controller.zip` 생성 | 드라이버 PC용 코드와 설정만 배포할 때 사용 |
| `python3 -m unittest discover -s tests -v` | 수식·궤적·입력과 UI 검증 | 환경에 따라 일부 검사 생략, DDS 통합 검사 별도 선택 |

별도 프로그램인 `run_straight.py`는 기존 OnRobot 폭 제어 방식으로 파지와 수직 이동을 수행한다. [직진 시험 안내](docs/직진_시험.md)에서 좌표와 파지 조건을 확인한다.

## 자주 묻는 질문

<details>
<summary><b>실행 기록은 어디에 남는가?</b></summary>

연결 창과 지도 생성 기록은 `logs/`, 미리보기는 `experiments/simulation/`, 실기 제어는 `experiments/robot/`에 저장한다. 로컬 기록은 저장소에서 제외한다. [실험 기록 양식](docs/실험_기록_양식.md)에 입력 성형 적용 전후를 같은 조건으로 기록한다.

</details>

<details>
<summary><b>진자 V1과 V2의 설계 기준과 출력 파일은?</b></summary>

| CAD 설계값 | [V1](hardware/pendulum_v1/조립_안내.md) | [V2](hardware/pendulum_v2/docs/requirements.md) |
|---|---:|---:|
| 공 지름 | 24 mm | 38 mm |
| 컵 내경 | 40 mm | 40 mm |
| 컵 높이 | 21 mm | 29 mm |
| 공 중심의 편측 여유 | 8 mm | 1 mm |
| 손잡이 하단부터 공 중심까지 | 150 mm | 150 mm |

| V2 자료 | 바로가기 |
|---|---|
| 부품과 조립 | [부품 목록](hardware/pendulum_v2/bom.csv) · [부품 STEP](hardware/pendulum_v2/cad/) · [조립 STEP](hardware/pendulum_v2/assembly/) |
| 출력용 STL | [손잡이](hardware/pendulum_v2/print/rg2_handle.stl) · [공](hardware/pendulum_v2/print/ball_38.stl) · [컵](hardware/pendulum_v2/print/goal_cup.stl) |
| 조립과 미로 | [조립 안내](hardware/pendulum_v2/조립_안내.md) · [오프라인 미리보기](hardware/pendulum_v2/preview/index.html) · [미로 CAD](maze/cad/) |

</details>

<details>
<summary><b>컵에 들어간 공의 측벽 접촉도 따로 기록하는 이유는?</b></summary>

공이 컵 벽에 부딪힌 뒤 바닥에 안착할 수 있다. 이동 중 미로 벽 접촉, 골인 시 컵 측벽 접촉, 바닥 안착을 각각 기록하면 흔들림이 어느 구간에서 영향을 줬는지 비교할 수 있다.

</details>
