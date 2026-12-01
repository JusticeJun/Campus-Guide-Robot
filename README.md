# Campus Guide Robot 

ROS 2 Humble, NVIDIA Jetson Orin Nano, RealSense D435if, Pixhawk 6C/ArduRover로
캠퍼스 Ackermann 로버의 지도 생성과 자율주행을 구현한다.

현재 소스는 **카메라·라이다 기반 RTAB-Map/Nav2 주행과 웹 기반 임무 수행 계층**으로 구성된다.
GPS 없이 카메라/융합 오도메트리를 Pixhawk ExternalNav에 전달하며, 기존 GPS 경로 그래프 코드는 별도 실행 경로로 남아 있다.

## 백경누비 서비스 흐름

![사용자 요청에서 지도 확인, 경로 승인, 주행과 관찰 결과까지 이어지는 백경누비 서비스 개요](docs/service-flow/overview.png)

대화 요청이 지도 후보와 주행 승인으로 이어지는 과정, 센서·위치추정·관찰 결과의 연결을 단계별로 살펴볼 수 있다. [대화형 흐름도 HTML 내려받기](https://github.com/JusticeJun/Campus-Guide-Robot/raw/refs/heads/develop/docs/service-flow/service-map.html) 후 브라우저에서 연다.

## 구현 범위

- RGB-D/IMU 수집, 카메라·라이다 오도메트리 융합, RTAB-Map 새 지도·이어 촬영
- 지도별 DB·카메라 설정 보관과 원본을 보존하는 localization DB 캐시
- RViz/웹 목표점 → Smac Hybrid-A* → Ackermann 전후진 RPP → 충돌 검사·보호 노드 → MAVROS/Pixhawk
- 라이다 코스트맵 갱신, 장애물 감속·정지·재계획
- 지도별 장소 선택, 목적지와 출발 승인, 웹 임무 시작·일시정지·취소, 도착 후 새 사진의 로컬 VLM 분석
- 부팅 시 웹·로컬 AI 시작, 요청 시 센서·지도 준비와 GUIDED·시동 절차
- 위치추정·TF·경로·명령 유효성 검사와 추적 손실 시 정지/HOLD 요청
- SSH 연결이 끊겨도 유지되는 tmux 실행, 회차별 주행·웹 임무 기록
- 차량 회전반경·속도·조향 응답 및 GPS 샘플링 도구와 회귀 테스트

카메라 기반 map1 주행과 라이다 회피는 실차 시험 이력이 있다.
후진·새 관찰 자세 도착 판정·웹 시작 절차는 소프트웨어/격리 ROS 검증과 실차 검증을 구분한다.
기본 대화와 사진 분석은 Jetson의 Ollama 모델을 사용한다. 실제 목적지는 운용 지도의 `places.yaml`에서 확인한다.

## 개발 상태

통합 브랜치는 `develop`이다. 실차 구성을 재현하려면 해당 회차의 소스 리비전과 장비별 지도·설정을 함께 준비한다.

- 기존 카메라 지도 `map1`의 `local_odometry:=auto`는 카메라 추정을 사용한다. 라이다 회피는 별도 선택이다.
- 카메라·라이다로 만든 지도는 `auto`에서 융합을 선택한다. 기존 지도에서 융합을 시험하려면 `local_odometry:=fused`를 지정한다.
- 카메라 상실 시 라이다가 유효한 동안 로컬 추정은 이어갈 수 있지만, 목적지 도착이나 라이다 단독 전역 정합을 보장하지 않는다.
- 현재 기본값 `localization_memory:=global`은 지도 전체에서 선별한 참조를 메모리에 적재한다. `full`은 전체 참조를 사용하는 진단 모드다. [위치추정 캐시와 메모리 정책](docs/navigation.md#5-위치추정-확인과-주행)

## 시작하기

새 개발 환경에서는 저장소를 ROS 작업 공간의 `src`에 복제한다. 현장 소스 사본을 설치한 장비에서는
`cd ~/ros2_ws` 뒤에 복제 단계를 건너뛰고 빌드한다.

```bash
mkdir -p ~/ros2_ws
cd ~/ros2_ws
git clone --branch develop https://github.com/JusticeJun/Campus-Guide-Robot.git src
source /opt/ros/humble/setup.bash
sudo apt install python3-colcon-common-extensions python3-rosdep python3-pip
rosdep install --from-paths src --ignore-src -r -y --rosdistro humble
colcon build --base-paths src --packages-up-to rover_navigation --symlink-install
source install/setup.bash
```

ROS 2 Humble/Ubuntu 22.04 환경을 사용한다. 현재 Jetson의 ROS 패키지는 Nav2 1.1.20,
RTAB-Map 0.23.13, RealSense ROS 4.58.4, ROS용 librealsense 2.58.4다.
현재 마스터맵을 새 Jetson에 배포할 때는 위 빌드에 이어 `bash src/rover_navigation/native/rtabmap/build.sh`로
고정 지도 위치추정에 쓰는 코어를 설치한다. 이 스크립트는 설치된 RTAB-Map의 버전·헤더를 검사한다. [위치추정 코어 빌드](rover_navigation/native/rtabmap/README.md)
`rosdep`은 의존 패키지를 설치하지만 이 버전 조합이나 Jetson 카메라 IMU 커널 지원까지 고정하지 않는다.
MAVROS 지리 데이터가 없다면 설치 패키지의 `install_geographiclib_datasets.sh`도 실행해야 한다.
tmux를 사용하려면 `sudo apt install tmux`가 필요하다.

센서 준비부터 지도 저장, validation/drive 실행까지는 [실행 안내](docs/navigation.md)를 따른다.
지도 파일은 별도로 준비해야 하므로 복제 직후 실차 주행이 가능한 배포 이미지는 아니다.

## 구조와 문서

| 경로 | 역할 |
|---|---|
| `rover_navigation/` | ROS 노드, launch, 설정, Python 테스트 |
| `apps/campus_mission/` | 웹·임무 앱, 프런트엔드, 배포 설정, 테스트 |
| `rover_camera/` | 웹과 기록기가 사용하는 카메라 JPEG 미리보기 컴포넌트 |
| `ackermann_planner/` | Smac Hybrid-A* 경로 계획, 차체 궤적 검사, 코스트맵 팽창 플러그인 |
| `ackermann_rpp/` | 전후진·곡률 제한을 적용하는 Nav2 controller |
| `localization_recovery_bt/` | Nav2 위치추정 대기 BT 플러그인과 C++ 테스트 |
| `tools/ros_session*.sh` | 연결 끊김에 대비한 실행·로그 접속 도구 |
| [웹 임무·자동 실행](docs/campus_missions.md) | 웹 접속·시동 준비·지도별 장소·API 설정 |
| [실행 안내](docs/navigation.md) | 지도 생성·저장·주행·복구 명령 |
| [구조](docs/architecture.md) | 토픽, TF 소유권, 명령과 정지 경로 |
| [하드웨어](docs/hardware.md) | 치수, 센서 장착, FCU 검증값과 한계 |

소스와 실제 운영 데이터는 다음처럼 분리한다. **Git 저장소는 `src/`뿐이다.**

```text
~/ros2_ws/                       SSD의 ROS 작업 공간
├── src/                        Git: 코드·공개 설정·문서
│   ├── apps/campus_mission/     웹·임무 서비스
│   ├── rover_navigation/        주행·매핑·센서 통합
│   ├── rover_camera/            카메라 미리보기
│   ├── ackermann_planner/       경로 계획·코스트맵
│   ├── ackermann_rpp/          차량 경로 추종
│   ├── localization_recovery_bt/
│   ├── docs/                   현재 구조·운영 안내
│   └── tools/                  공통 실행·정비 진입점
├── maps/                       지도 DB·이미지·장소 좌표
├── field_tests/                실차 기록과 검증 자료
│   ├── navigation/  web/       회차별 주행·웹 원본 기록
│   ├── verification/           주행 분석·재생 검증
│   └── ai/20261118/            과거 대화 모델 비교 실험
├── mission_data/               임무 기록·사진
├── models/ollama/              Jetson의 대화·사진 분석 모델
├── artifacts/poster/           발표용 하드웨어 도해와 제작 자료
├── build/  install/  log/       ROS 빌드·실행 산출물
├── .cache/                     재사용 localization DB·ExternalNav 상태
└── backups/fcu/                기체 설정 복구에 필요한 최소 기록
~/.config/campus-rover/          비밀키·장비별 서비스 설정
~/.config/systemd/user/         설치한 사용자 서비스
```

`rover_navigation`은 기존 `gps_navigator`의 이름을 현재 역할에 맞게 변경한 패키지다.
카메라·라이다·매핑·Nav2·Pixhawk 연결을 포함하며, 이름 변경으로 속도·TF·주행 알고리즘은 바꾸지 않는다.
기존 명령의 패키지 이름만 `ros2 launch rover_navigation ...`으로 바꾼다.
`ackermann_rpp`와 `localization_recovery_bt`는 Nav2 플러그인으로 별도 유지한다.

홈 전체를 SSD에 옮길 때도 사용자 경로는 `/home/ykk/...`를 유지한다.
[저장장치 이전 절차](docs/navigation.md#홈-전체를-ssd로-옮기기)를 참고한다.

`instructions.md`는 이 장비의 개인 실행 메모로 Git에서 제외한다. 타인에게 필요한 절차는 `docs/`에 둔다.
웹 `dist/`와 dependency lockfile은 배포용으로 포함하고 `node_modules`, 키, 지도 DB, 사진, 로그는 올리지 않는다.

## 검증

```bash
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=87 PYTHONNOUSERSITE=1 \
  colcon test --base-paths src --packages-up-to rover_navigation \
    --event-handlers console_direct+ --return-code-on-test-failure
colcon test-result --verbose
```

`PYTHONNOUSERSITE=1`은 사용자 홈에 설치된 무관한 pytest 플러그인이 ROS 시스템 테스트 환경을
덮어쓰지 않도록 한다. 기능 테스트는 센서·모터 없이 실행하며, 실차 검증과 구분한다.
기존 저작권 헤더 검사는 프로젝트 소스의 라이선스 정리가 완료되지 않아 건너뛰는 상태다.
