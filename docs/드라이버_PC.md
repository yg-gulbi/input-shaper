# M0609 실기 제어 노드 설치와 연결

실기 드라이버와 100 Hz 목표 위치 생성은 드라이버 PC에서 실행한다. UI PC는 방향, 버튼 해제, 설정과 자동 경로 요청을 전송한다. 이 절차는 연결과 상태 확인까지만 다룬다.

**신뢰할 수 있는 전용망에서만 실행한다.** 이 버전은 원격 송신자를 인증하지 않는다. 두 PC에 같은 버전을 설치한다. 이전 인증 버전과는 통신할 수 없다.

| 위치 | 실행 항목 | ROS 2 통신 범위 |
|---|---|---|
| 드라이버 PC 터미널 1 | `sodreal` | 도메인 10, `LOCALHOST`, `/dsr01` |
| 드라이버 PC 터미널 2 | `python3 run_controller.py --real` | 로봇 제어는 로컬 전용, 별도 중계 프로세스만 공용 서버 사용 |
| UI PC | `python3 run_ui.py` | 공용 서버로 중계 프로세스와 연결 |

## 1. 배포본 준비

드라이버 PC에는 ROS 2 Jazzy, 빌드된 `ws_dsr`, `dsr_msgs2`, `std_msgs`, `sensor_msgs`, Python 3 및 PyQt5가 필요하다. 저장소와 ZIP에는 두산 드라이버나 외부 패키지, `sod`·`sodreal` 같은 셸 명령이 포함되지 않는다. 두 PC의 코드와 설정을 같은 버전으로 맞춘다.

### Git으로 설치

비공개 저장소에 접근할 수 있는 계정으로 드라이버 PC에서 처음 한 번만 복제한다. 기존 `ws_dsr`과 같은 상위 폴더에 둔다.

```bash
cd "$HOME/ws_cobot_pjt" &&
    git clone https://github.com/yg-gulbi/input-shaper.git Input_shaper_project_with_arm
```

이미 복제했다면 로봇이 정지하고 양쪽 프로그램이 종료된 상태에서 각 PC의 프로젝트 루트로 이동한다. `git status --short`로 로컬 변경을 확인하고, 변경이 없으면 `git pull --ff-only`로 갱신한다. **두 PC의 `git rev-parse HEAD` 결과가 같은지 확인한다.** 로컬에서 바꾼 `config/straight.json`과 `config/main_real.json`은 별도로 대조한다. 복제한 폴더에서 제어 노드를 바로 실행할 수 있다.

### ZIP으로 설치

UI PC의 프로젝트 루트에서 실행한다.

```bash
python3 pack_controller.py
```

생성된 `output/input_shaper_controller.zip`을 드라이버 PC의 홈 디렉터리에 복사한다. 기존 ZIP이 있으면 별도 이름으로 보관한다. ZIP에는 UI가 빠져 있으므로 UI는 원본 프로젝트가 있는 PC에서 연다.

## 2. 드라이버 PC 터미널 1

현장에서 로봇과 그리퍼의 상태, 작업 공간, 정지 장치를 확인한다. `sodreal`의 실제 대상이 작업할 M0609인지 확인한다. 기존 드라이버가 같은 PC의 로컬 전용 환경에서 실행 중이면 중복 기동하지 않는다. 공용 검색에 연결된 드라이버를 사용 중이면 먼저 현장 작업자와 함께 정상 정지·종료를 확인한다.

```bash
sod
unset ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT ROS_STATIC_PEERS ROS_LOCALHOST_ONLY
unset FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE FASTDDS_ENVIRONMENT_FILE
export ROS_DOMAIN_ID=10 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
sodreal
```

`sod`는 ROS 2와 `ws_dsr` 환경을 불러온다. 이 터미널에서는 공용 서버를 설정하지 않는다. 로봇 제어기 주소와 공용 Discovery Server 주소는 별개다.

## 3. 드라이버 PC 터미널 2

**Git으로 설치했다면** `cd "$HOME/ws_cobot_pjt/Input_shaper_project_with_arm"`으로 이동하고 압축 해제 단계를 건너뛴다.

**ZIP으로 설치했다면** 최초 설치 또는 새 버전 배포 시 빈 폴더에 압축을 푼다. 이전 설정과 로그를 보존하려면 출력된 경로를 기록해 둔다.

```bash
install_dir=$(mktemp -d "$HOME/shaper.XXXXXXXX")
unzip "$HOME/input_shaper_controller.zip" -d "$install_dir" &&
    cd "$install_dir/input_shaper_controller" && pwd
```

재실행 시에는 기존 배포 폴더로 이동한다. `run_controller.py`가 있는 폴더에서 아래 명령을 실행한다.

```bash
source "$HOME/ws_cobot_pjt/ws_dsr/install/setup.bash"
python3 run_controller.py --real
```

터미널에 **실기 제어 대기**가 표시되면 UI에서 연결을 확인한다. 중계 프로세스는 [straight.json](../config/straight.json)의 `remote_ros`를 읽는다. 기본 설정은 도메인 10과 `;172.24.0.136:11811`이며 앞의 세미콜론도 설정값에 포함된다.

## 4. UI PC 연결 확인

UI PC의 프로젝트 루트에서 실행한다.

```bash
python3 run_ui.py
```

1. **실기 → 다른 PC**를 선택한다.
2. 연결 확인을 누른 뒤 대상이 실기 M0609인지 확인한다. 실행이나 연결만으로 이동을 시작하지 않는다.
3. **test_mode**에서 실기 통신 확인 결과를 현장 펜던트의 대기 상태, TCP, 툴, 현재 위치와 대조한다. 출력값만으로 물체 파지를 판단할 수 없다. 자동 주행은 실측값과 작업자 확인이 필요하다.
4. 통신 단절이나 오류가 발생하면 현장에서 실제 정지와 파지 상태를 먼저 확인한다. 정지 요청 수락 메시지로 실제 정지를 확정할 수 없다. 작업 중에는 터미널을 닫지 않는다.

## 5. 연결 문제와 기록

| 증상 | 확인할 항목 |
|---|---|
| 중계 응답 없음 | 두 PC의 프로그램 버전, 서버 주소, 도메인과 `relay.log` |
| 원격 제어 노드 중복 | UI가 상태 발행자를 두 개 이상 발견하면 명령을 보내지 않는다. 대상 제어 노드 한 개만 연결되어 있는지 확인한다. |
| 드라이버 조회 실패 | 터미널 1의 로컬 전용 설정, 드라이버 상태, `/dsr01` 중복 및 다른 ServoL 발행자 |
| 설정 또는 계획 불일치 | 양쪽 PC의 소스 버전, `config/straight.json`, `config/main_real.json`과 실측 입력 |
| 이동 중단 | 드라이버 PC 실행 폴더 아래 `experiments/robot/*_controller/`의 `events.log`와 생성된 `stream.csv`, `diagnostics.csv` |

제어 PC와 UI가 사용하는 토픽은 `/dsr01/input_shaper/command`와 `/dsr01/input_shaper/status`이다. 체크섬은 전송 오류를 검사한다. 이 프로그램은 토픽 접근 권한을 제한하거나 메시지를 암호화하지 않는다.

## 6. 조작과 진단

- 방향 버튼을 놓으면 선택한 셰이퍼로 감속한다. 작업 중 드라이버 PC가 250 ms 동안 유효한 UI 입력 갱신을 받지 못하면 작업을 취소하고 이동 중 정지를 요청한다. 자동 재개하지 않는다. 이 시간은 실제 정지 완료 시간을 보장하지 않는다.
- 수동 실기의 위치 오차 한도는 5 mm다. DO 출력과 TCP 위치 조회의 250 ms 기한은 유지한다. 조회 요청 시각과 콜백에서 완료를 확인한 시각, 모션 루프에서 검사한 시각을 구분한다.
- 드라이버 PC의 `config/straight.json`에서 `servol_limits`의 기본값은 `null`이다. 기본 동작은 계획값을 그대로 따른다. 따로 설정할 경우 `speed_mm_s`와 `acceleration_mm_s2` 두 필드를 함께 지정해야 하며 수평 수동 동작에만 쓰인다. 기존 구성 상한인 40 mm/s와 80 mm/s²를 유지한다. 자동 이동과 가상 팔에는 적용하지 않는다.
- 각 UI 작업 로그의 `job`과 같은 이름의 드라이버 PC 하위 폴더를 찾는다. `stream.csv`에는 위치 명령·피드백이, `diagnostics.csv`에는 발행 시작·종료, 위치·출력 조회 시간, 속도 응답과 추정 가속도가 기록된다. 시각은 드라이버 PC의 단조 시계 기준이며 제어기 내부 수신 시각은 알 수 없다. 가속도는 속도 응답 차이를 조회 요청 간격으로 나눠 구한다.
