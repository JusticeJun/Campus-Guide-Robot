# 실행 안내

모든 명령은 로버의 Jetson에서 실행한다. 먼저 [빌드](../README.md#시작하기)를 마치고,
센서 연결·TF·정지 수단을 확인한다. mapping/validation/drive는 동시에 실행하지 않는다.

## 1. 터미널 환경과 지도 폴더

새 터미널마다 실행한다. 아래 지도 이름은 예시이며 본인의 폴더로 바꾼다.

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
source ~/ros2_ws/install/rover_navigation/share/rover_navigation/config/runtime_env.sh
export MAP_DIR="$HOME/ros2_ws/maps/navigation_map/map_1_2_3_5_6_7_9_cleaned"
roskeep() { bash "$HOME/ros2_ws/src/tools/ros_session.sh" "$@"; }
```

`MAP_DIR`은 지도 관련 명령에만 필요하다. 기본 DDS 설정은 Jetson 내부 통신용이다.

## 2. 센서 실행 방식

센서를 각각 실행하려면 아래 명령을 사용한다. 카메라 런치가 장착 TF도 함께 발행하므로
별도의 `static_transform_publisher`를 중복 실행하지 않는다.

```bash
roskeep start mavros ros2 launch rover_navigation mavros.launch.py \
  fcu_url:=serial:///dev/ttyACM0:115200
roskeep start camera ros2 launch rover_navigation camera.launch.py
roskeep start lidar ros2 launch rover_navigation lidar.launch.py
```

현재 웹 지도에서 센서를 따로 켜려면 파생 지도의 `profile.yaml`이 참조하는 마스터 설정을 사용한다.

```bash
roskeep start camera ros2 launch rover_navigation camera.launch.py \
  runtime_file:="$HOME/ros2_ws/maps/master_map/map_1_2_3_5_6_7_9/localization.yaml"
```

또는 센서를 따로 실행하지 않고 아래 통합 명령의 `start_mavros:=true start_camera:=true
start_lidar:=true`를 사용한다. 이미 센서가 켜져 있다면 해당 인자를 생략한다(기본 false).
mapping과 navigation은 동시에 실행하지 않으며, 웹에서 준비한 navigation과도 중복 실행하지 않는다.

## 3. 새 지도·이어 촬영

VNC 데스크톱 터미널에서 실행하면 RTAB-Map 화면도 함께 열린다. 새 지도는 비어 있는
`MAP_DIR`을 사용한다. 다음 예시는 센서까지 통합 실행한다.

카메라 전용 새 지도:

```bash
roskeep start mapping ros2 launch rover_navigation mapping.launch.py \
  map_dir:="$MAP_DIR" sensors:=rgbd rtabmap_viz:=true \
  start_mavros:=true start_camera:=true
```

카메라·라이다 융합 새 지도:

```bash
roskeep start mapping ros2 launch rover_navigation mapping.launch.py \
  map_dir:="$MAP_DIR" sensors:=rgbd_lidar rtabmap_viz:=true \
  start_mavros:=true start_camera:=true start_lidar:=true
```

이어 촬영은 기존 `rtabmap.db`와 `localization.yaml`이 있는 폴더를 지정한다.
`sensors:=auto`가 저장된 센서 구성을 유지한다. 기존 구간에서 정합된 것을 확인하고 이동한다.

```bash
roskeep start mapping ros2 launch rover_navigation mapping.launch.py \
  map_dir:="$MAP_DIR" continue:=true rtabmap_viz:=true \
  start_mavros:=true start_camera:=true start_lidar:=true
```

카메라 전용 지도이며 라이다가 없다면 `start_lidar:=true`를 생략한다.
카메라 전용 DB를 이어 촬영하면서 융합 지도로 바꾸지 않는다. 센서 구성을 바꾸려면 새 지도를 만든다.
원본을 보존하며 이어 촬영하려면 mapping 정상 종료 뒤 지도 폴더를 복사하고 새 경로를 지정한다.

## 4. 지도 저장

차량을 멈추고 mapping이 켜진 상태에서 2D 지도를 저장한다. 이어 촬영 후에도 다시 내보낸다.

```bash
ros2 run nav2_map_server map_saver_cli -f "$MAP_DIR/rtabmap" --ros-args \
  -p map_subscribe_transient_local:=true -p save_map_timeout:=10.0 -r map:=/rtabmap/map
roskeep stop mapping
roskeep stop viz
```

DB 저장이 끝나 정상 종료될 때까지 기다린다. 다음 네 파일을 함께 유지한다.

```text
map1/
├── rtabmap.db
├── localization.yaml
├── rtabmap.yaml
└── rtabmap.pgm
```

## 5. 위치추정 확인과 주행

아래는 VNC 터미널에서 센서까지 통합 실행하는 예시다. 센서를 별도로 실행했다면 `start_*:=true`를 생략한다.

```bash
roskeep start navigation ros2 launch rover_navigation navigation.launch.py \
  mode:=validation map_dir:="$MAP_DIR" rviz:=true \
  start_mavros:=true start_camera:=true start_lidar:=true lidar_obstacles:=true
```

```bash
ros2 topic echo /navigation/ready std_msgs/msg/Bool --once
ros2 topic echo /navigation/status std_msgs/msg/String --qos-durability transient_local --once
ros2 run tf2_ros tf2_echo map base_link
```

필요하면 RViz 2D Pose Estimate를 입력한다. TF 이동만으로 정합 성공은 아니다.
`ready=true`와 실제 위치·방향, 관측한 구조물의 지도 일치를 확인한다.
validation은 차량 어댑터가 없어 이동하지 않는다. 먼 목표를 오래 유지하면 progress 검사로 실패할 수 있다.

대형 마스터의 기본값은 `localization_memory:=global`이다. 최적화된 전역 좌표와
시야 방향을 기준으로 200개 기준 장면을 고르고, 위치를 찾은 뒤 주변 데이터를
추가로 읽는다. 작업 메모리 목표는 300개 노드다. 시작 힌트가 있으면 최대 50개를
그 주변에 배정하고, 로버를 다시 원점에 둔 경우를 위해 원점 주변 최대 20개도 유지한다.
중복은 한 번만 세며 나머지는 지도 전체에 분산한다. 원본 DB의 노드·영상·특징은
삭제하지 않으며 `.cache/localization/` 사본만 준비한다. 전체 최적화 좌표나 단어
데이터가 불완전하면 준비를 중단한다. 사본의 특징 단어 ID가 임시 사전 ID로 바뀌어
동일 ID의 descriptor를 확정할 수 없는 경우에는, RTAB 실행 전 writer 잠금을 유지한 채
보존된 원본에서 사본을 한 번 재작성한다. 새 사본도 같은 200개 기준 장면·전역 좌표 검사를
통과해야 교체하며 실패하면 기존 사본을 유지하고 준비를 중단한다. 원본 DB는 수정하지 않는다.
이 재작성에는 원본 DB 복사 시간이 추가되며 무제한 전체 메모리 로딩으로 전환하지 않는다.
`full`은 진단용 명시 선택이며 8GB Jetson에서 큰 마스터에 사용하지 않는다.
추가 검색은 전역·주변 각각 1개씩 처리해 디스크·색인 갱신이 센서 처리를 오래
막지 않게 한다. 주변 검색은 저장된 지도 좌표·방향의 작은 숫자 색인으로 현재 예측 위치에
가까운 장면을 먼저 고르며, 연결 이웃을 순서대로 읽느라 현재 위치를 뒤쫓지 못하는 일을 줄인다.
이 색인은 모든 영상·특징·사전 로딩이나 새 정합 성공을 의미하지 않는다.
사본의 역방향 연결 복원에서는 통합된 과거 노드의 null 연결을
제외한다. 이전 어댑터가 추가했던 null 역방향 연결만 제거하며 원본 연결은 유지한다.

주행 중 실제 승인된 정합의 지도상 위치·영상 촬영 시각을
`~/.local/state/campus-rover/last-localization.json`에 저장한다. 제어 콜백은 파일을 쓰지
않고 최신 관측 한 개를 별도 저장 스레드에 넘긴다. 웹 주행준비는 지도 폴더의
`startup_pose.yaml`을 명시적으로 사용한다. 현재 캠퍼스 지도의 출발점은
`x=0, y=0, yaw=0`이다. 같은 자리에서 AI 작업 후 복귀하는 경우에는 일회용 정지
체크포인트를 먼저 검사한다. 수동 런치는 명시적 시작 힌트, 마지막 승인 정합,
지도 폴더의 출발점 순으로 선택한다. 시작 자세가 있으면 RTAB은 주변 지도 특징점이
현재 영상에 보일 위치를 예측해 첫 근거리 정합에 사용한다. 예측 위치에서 특징점을
찾지 못하면 기존 방식으로 같은 장면을 다시 비교한다. 첫 정합 후에는 기존 주행 정합을 사용한다.
웹으로 준비하는 동안 첫 지도 정합 전에 카메라 추적 실패가 새 측정에서 연속 20초 확인되면,
차량 정지·시동 해제·목표 없음 상태에서 같은 요청으로 카메라를 한 번 재연결한다.
지도가 바뀌었거나 검증되지 않은 기록은 사용하지 않는다. 기록은 검색 힌트이며 현재 차량
위치나 준비 승인으로 표시하지 않는다. 로버를 다른 장소로 옮겼어도 실제 센서 정합 전에는
주행을 허용하지 않는다. `last_localization_hint_file:=''`로 자동 저장·재사용을 해제할 수 있다.

부분 메모리에서는 첫 정합 후 연결된 일부 지도만 검색 후보에 남던 문제를 보정한
RTAB-Map 0.23.13 코어를 사용한다. 이미 로드된 참조의 저장된 지도 좌표를 복원하며,
새 정합 성공이나 현재 위치를 만들어 내지 않는다. 보정 코어는 위치추정 프로세스에만
적용하고 오도메트리 프로세스에는 배포 기본 라이브러리를 유지한다. 최초 빌드와 재빌드는
`bash ~/ros2_ws/src/rover_navigation/native/rtabmap/build.sh`를 사용한다.
런치가 코어·패치·설치 헤더 식별을 검증하므로 업데이트로 호환성이 달라지면 준비 단계에서
원인을 기록하고 종료한다. 원본 지도나 `/opt/ros` 라이브러리는 덮어쓰지 않는다.

정합 결과는 영상 촬영 시각의 odom과 결합한 `map→odom` 보정이며, 현재 위치는 여기에
현재 연속 odom을 결합한다. 정합 계산 중에도 경로 추종은 별도로 진행한다. 정합은 모든
프레임에서 성공할 필요가 없다. `/navigation/localization_state`는 마지막 정합의 촬영 시각,
처리 지연, 이후 이동 거리와 현재 위치 유효성을 각각 보고한다. 상태 발행 시각이나 TF의
발행 시각을 새 영상 정합 시각으로 취급하지 않는다. AI 복귀용 거리 예산 만료는 이미
정상 주행 중인 차량에 새 정지 조건을 추가하지 않는다.

큰 지도 보정, 로컬 odom 좌표 초기화, RTAB 처리 노드 재시작 또는 장기 위치 추적 중단은
이전 정합의 좌표 기준을 무효화한다. 이런 경우에는 초기화 경계보다 뒤에 촬영된 영상의
실제 승인 정합이 있어야 웹 위치 표시와 주행 준비가 복구된다. 과거 정합 플래그, 새 TF,
tracking ACK나 새 목표만으로 복구하지 않는다. 정합 복구가 기존 정지 latch를 자동 해제하지도
않는다. 정상 회전·작은 센서 잡음·짧은 지연과 단순 수동/시동 상태 변경은 새 정합을 요구하지 않는다.

웹이 시작하는 `campus-navigation.service` 전체에는 `MemoryHigh=infinity`, `MemoryMax=4G`,
`MemorySwapMax=256M`, `OOMPolicy=stop`을 적용한다. 노드 수 제한은 바이트 상한이
아니므로 이 별도 cgroup 제한도 유지한다. 메모리 한도 도달 시 주행 서비스를
중단하며, 수동 `ros2 launch`에는 이 systemd 한도가 적용되지 않는다.
3GiB 감속 기준은 실제 센서·Nav2 동시 실행에서 정상 사용량에도 reclaim 정체를
일으켜 제거했다. RTAB 단독 RSS로 전체 서비스 메모리 예산을 판단하지 않는다.
2026-11-13 오프라인 측정은 사본 준비 3.4초, RTAB 초기화 16.6초,
영상 처리 포함 최대 RSS 약 1.16GiB였다. 이는 센서·Nav2 전체 준비 시간이나
실차 성공 측정이 아니다. 기록은 `field_tests/startup_optimization_*/`에 있다.

`roskeep stop navigation`으로 validation을 정상 종료한 뒤 실차 주행을 실행한다.

```bash
roskeep start navigation python3 -m rover_navigation.field_session -- \
  ros2 launch rover_navigation navigation.launch.py mode:=drive map_dir:="$MAP_DIR" rviz:=true \
  start_mavros:=true start_camera:=true start_lidar:=true lidar_obstacles:=true
```

기본 `local_odometry:=auto`는 지도에 저장된 센서 구성을 따른다. 카메라 전용 `map1`에서도
라이다 회피는 위 명령으로 켜지지만, EKF까지 시험하려면 `local_odometry:=fused`를 추가한다.
라이다 없이 카메라만 사용하려면 `start_lidar:=true`를 빼고 `lidar_obstacles:=false`로 실행한다.

정합·ready 상태를 확인하고 운영자가 GUIDED/아밍과 정지 수단을 준비한 뒤 Nav2 Goal을 지정한다.
직선 목표·전진 상한은 **0.4m/s**다. RPP가 반경 3m 이하 곡선과 장애물 비용에 따라
감속하며 곡률 감속 하한은 0.28m/s, 목적지 접근 최저 설정은 0.24m/s, 후진 상한은 0.32m/s다.
velocity smoother는 선속도·각속도를 함께 비례 조절해 가감속 중 조향 곡률을 보존한다.
20Hz로 가속을 0.12m/s²까지 제한해 정지에서 0.4m/s까지 최소 약 3.3초에 걸쳐 올린다.
이동 속도·가속도는 이전 0.5m/s 설정의 80%이며, smoother 각속도 상한은 ±0.288rad/s,
각가속도 상한은 0.4rad/s²다. 회전반경과 제동 상한은 유지한다.
차량 명령 어댑터에서도 같은 가속 상한을 적용해 장애물·추적 중단 후 재개할 때
상위 명령이 이미 최대 속도여도 천천히 출발한다. 각속도도 함께 줄여 경로 곡률을 유지한다.
어댑터는 감속·0 명령을 지연하지 않으며 방향 전환은 0을 거친다.
타이머 지연 시간을 한 번의 큰 가속으로 보상하지 않는다.
감속 0.8m/s²와 충돌·watchdog 정지는 유지한다. 모터 PWM을 강제 고정하지 않으며
실제 최소 구동 출력은 FCU의 스로틀 보정값과 노면 실측으로 확인한다.
FCU 실제 속도와 방향이 명령을 따르는지는 별도로 확인한다.
Goal이 aborted여도 노드가 정상이고 ready라면 launch 재시작 없이 새 Goal을 지정할 수 있다.
기본 경로 탐색의 시간 상한은 5초다. `retrospective_penalty=0.15`를 처음부터 적용한다.
11월 15일 17:14 누리관 경로는 이전 값 0.015에서 매번 5초 상한을 소모한 뒤 이 값의
보완 탐색으로 성공했다. 해당 지도 구간 비교에서는 같은 경로·차체 여유를 유지하면서
요청 시간이 약 6.82초에서 0.94초로 줄었다. 지도별 옛 설정에도 같은 정책을 적용한다.
라이다 회피의 `ackermann_planner/GuardedHybrid`는 70m 이상 떨어진 목표에서 비용 지도 통로를
먼저 확인한다. 전체 차체 검사를 통과한 경로가 후진으로 시작하면 0.75초 예산의 Smac 후보와
주행 비용을 비교한다. 통과한 경로가 없으면 기본 Smac과 기존 보완 탐색을 사용한다.
그 밖의 거리는 Smac 기본·보완 탐색을 우선한다. 전진 구간의 차체 여유가 장애물 셀에 걸리면
접촉 구간 양끝을 최소 회전반경을 지키는 전진 곡선으로 다시 잇고 전체 경로를 검사한다.
기본 후보가 이 검사까지 탈락하면
같은 비용 지도에서 장애물 주변의 통과 비용 가중치를 두 배로 높여 다시 탐색한다.
새 후보에도 같은 차체 검사와 회전반경을 적용한다. 이 탐색에서 유효한 경로를 찾지 못하고
목표까지 8m를 넘으면 비용 지도 통로를 2m 회전반경의 Reeds–Shepp 곡선으로 잇는다.
통로 경로에도 계산 시작 시각을 붙여 목표 접수 전이나 위치 추적 복구 전의 경로와 구분한다.

후진으로 시작하는 통로 경로는 가까운 전진 구간에 이어지는 2m 회전반경의 전진 출발 구간을 시도한다.
차체 검사와 주행 비용 조건을 만족하면 앞부분을 교체한다. 후진 거리는 전진 거리의 2배로 계산하고
기어 변경마다 1m를 더하며, 전진 우회는 3m 이내로 제한한다. 보조 탐색에서 비슷한 길이로 통과할 수 있다면
짧은 전후진 전환 대신 연속 전진 곡선을 사용한다. 주행용 Smac 탐색의 목표 예산은 15초다.
웹은 보완 탐색을 중간에 끊지 않도록 결과를 최대 17초 기다리며, 목적지 후보 비교의
전체 20초 예산과 취소 처리는 유지한다. 웹에서 목적지를 처음 확인한 뒤에는 기본 탐색이 빈 경로를
반환하면 그 시점의 전역 비용 지도를 복사해 격리된 같은 Hybrid A*로 시간 제한 없이 탐색한다.
실시간 비용 지도에는 라이다 장애물과 인플레이션 비용이 포함된다. 계산 중 취소하면 전용 프로세스도 종료된다.
지도에서 통행 공간이 끊긴 경우와 탐색이 유효한 차량 경로를 확인하지 못한 경우는 구분해 표시한다.

플래너의 기하·비용 설정은 lifecycle 재구성으로 적용한다. 실행 중 일부 파라미터만
바꾸면 Humble의 공유 탐색 테이블과 불일치할 수 있어 해당 변경을 거절한다.
지도 오프라인 시험의 성공은 실차 위치추정·동적 장애물·경로 추종 성공을 보장하지 않는다.

### 경로 유지와 복귀

일반 목적지와 경유점 주행 모두 준비 상태·운영자 일시정지로 planner/controller 하위 트리를
정지시키고 목표를 보존한다. 정상 경로는 매 주기 교체하지 않는다. 2Hz로 재사용 조건을
확인하고, 5초 갱신 또는 장애물·경로 이탈 때 새 경로를 계산한다. 이미 추종 중이면
`PipelineSequence`가 비동기 재계획 동안에도 FollowPath를 계속 실행한다.

현재 기어 구간에서 경로까지 0.45m를 초과하면 조기에 재계획한다. 0.75m에서 끊어진
경로로 판단하는 제어기 한계와 전후진 차체 충돌 검사는 유지한다. 재계획 실패 시에는
목표·경유점 순서가 같고, 현재 위치와 연결되고, 충돌 검사를 통과한 경로만 유지한다.
새 경로의 이득이 작으면 기존 경로를 유지해 좌우 우회 방향의 반복 변경을 억제한다.
추종 실패 후 재시도 대기는 1초이며, 10초 동안 0.15m도 진행하지 못하면 재계획한다.
11월 15일 17:14 기록에서는 3.3초 가속 명령과 구동계 반응·영상 처리 지연으로 첫 5초의
측정 이동량이 약 0.07m였다. 기존 5초 판정은 움직이기 시작할 때 취소하고 약 7초 재계획을
반복했다. 10초 여유는 출발·재출발을 위한 것이며, 이동할 때마다 진행 기준점이 갱신된다.
장애물 정지, 명령 watchdog, 유효 위치추정 상실 시 정지는 별도로 유지한다.
길이 막혔거나 센서·정합이 잘못된 경우 계속 전진하도록 보장하는 설정은 아니다.

구현 근거는 설치된 ROS 2 Humble에 맞춘 공식
[RPP 설명](https://github.com/ros-navigation/navigation2/blob/humble/nav2_regulated_pure_pursuit_controller/README.md),
[velocity smoother 설명](https://github.com/ros-navigation/navigation2/blob/humble/nav2_velocity_smoother/README.md),
[PipelineSequence 구현](https://github.com/ros-navigation/navigation2/blob/humble/nav2_behavior_tree/plugins/control/pipeline_sequence.cpp)이다.
0.45m·1초·10초 등은 이 로버의 구현 선택이며 공식 문서가 보장하는 실차 성능 수치가 아니다.

### AI 작업 후 위치 복원

웹은 정지·시동 해제 후 현재 pose, 신선한 라이다 관측, 위치추정 출처를 저장한다.
파생 지도에서는 `profile.yaml`의 실제 DB 경로를 사용한다. 유효한 복귀 기록은
다음 drive 시작 때 한 번만 소비하며, RTAB의 `initial_pose`로 지도 좌표와 새 odom을 연결한다.
별도의 `map→odom` 발행자를 추가하지 않는다.

같은 부팅·같은 지도·30분 이내 기록에 한해, 새 odom의 정지와 센서 정상 상태,
복원한 위치·방향, 정지 전후 라이다 일치를 확인하면 영상 재정합을 기다리지 않고
준비할 수 있다. 라이다는 최소 0.5초 동안 서로 다른 3개 이상 스캔을 검사한다.
평행 벽처럼 이동을 구분하기 어려운 관측, 오래된 관측, 위치 변경은 이 경로를 허용하지
않으며 일반 RTAB 정합으로 돌아간다. 관측 일치는 외부 이동이 전혀 없었다는 물리적 증명이 아니다.

복원 후에도 RTAB 정합은 계속 실행한다. 새로운 정합 없이 이동할 수 있는 누적 거리는
30m로 제한하며, 그 전에 다시 AI를 사용해도 남은 거리만 이월한다. 한도를 넘으면 정지한다.
확인된 map 보정이 로버 위치에서 0.6m 또는 0.35rad를 넘게 급변하면 정지·목표 취소를
유지하고 위치 확인 후 navigation을 다시 준비한다. 일반 초기 pose 힌트는 이 복귀 자격을 갖지 않는다.
복귀는 자동 시동이나 이전 목표의 자동 재개를 허용하지 않는다.

RTAB 좌표 복원은 [0.23.7의 setInitialPose 구현](https://github.com/introlab/rtabmap/blob/0.23.7/corelib/src/Rtabmap.cpp)을
기반으로 한다. 복귀 승인·라이다 비교·거리 한도는 이 프로젝트의 추가 정책이다.

추적 손실로 정지가 래치되면 실제 정지·FCU HOLD·위치추정 회복·기존 Goal 취소를 확인한 뒤 해제한다.

```bash
ros2 service call /navigation/acknowledge_tracking_stop std_srvs/srv/Trigger '{}'
```

서비스 성공과 `ready=true`를 확인하고 GUIDED 전환 후 새 Goal을 지정한다.
이 서비스는 아밍이나 자동 출발 명령이 아니다. 추적 손실 래치에만 적용되며,
운영자 정지 등 다른 영구 정지 원인은 원인을 해결한 뒤 launch를 다시 시작해야 한다.

## 6. 접속 복구·종료·저장 공간

```bash
roskeep status
roskeep attach mapping
```

로그에서 **Ctrl+B, D**는 분리만 하고 계속 실행한다. **Ctrl+C**는 실제 노드를 종료한다.
SSH/VNC 연결이 끊겨도 세션은 유지되지만 재부팅·전원 차단에는 적용되지 않는다.
종료할 때는 navigation/mapping을 먼저 정상 종료하고 센서를 종료한다.

```bash
roskeep stop camera
roskeep stop mavros
roskeep stop lidar
```

| 경로 (`~/ros2_ws` 아래) | 내용 / 정리 기준 |
|---|---|
| `src/` | Git 소스와 문서 |
| `maps/` | 원본 지도; 자동 생성 가능 파일로 취급하지 않음 |
| `.cache/localization/` | 재사용 DB; navigation 종료 후 삭제 가능, 다음 시작이 느려짐 |
| `field_tests/` | `navigation/`과 `web/`에 회차별 실측 기록, `verification/`에 재현 자료, `ai/`에 과거 모델 비교 결과 |
| `mission_data/` | 실제 임무 DB·사용자 사진; 단순 임시 파일로 취급하지 않음 |
| `build/`, `install/` | 빌드·실행 파일; 특히 symlink-install은 build도 필요 |
| `log/build_*`, `log/test_*` | 빌드·테스트 기록 |

### 실차 시험 기록

웹에서 주행 준비를 누를 때마다 `field_tests/navigation/<UTC시각_ID>/`가 만들어진다.
AI 작업 때문에 navigation을 다시 켜면 새 회차가 생기며 시간·임무/Goal ID로 연결한다.
수동 실차 주행도 위 `field_session` 명령으로 실행한다. UTC 시각은 한국 시각보다 9시간 느리다.

| 파일 | 분석 용도 |
|---|---|
| `session.json`, `source.zip`, `source.sha256.json` | 시작·종료·코드 버전, 미커밋 변경을 포함한 당시 구현 |
| `*.yaml`, `map.pgm`, `map_source.json`, `behavior_trees/` | 실제 점유지도·설정·행동트리와 원본 DB 식별 |
| `trace/` | 10Hz 명령/추정 속도, TF, 센서 수신 지연, FCU·주행·위치추정 상태; 5초 간격 메모리·부하·온도 |
| `bag/`, `bag_status.json` | 라이다, TF, 오도메트리, 경로·코스트맵/갱신, 단계별 속도, 두 Nav2 action 상태/피드백, ROS 오류 |
| `service.*.jsonl`, `ros/` | navigation 출력, 웹·AI 서비스 오류와 종료 이력 |
| `camera/` | 기존 웹 미리보기 최대 0.5Hz JPEG; 캡처 ROS 시각은 service 기록에 연결 |
| `summary.json` | 기록 누락·주행 상태 변화·2초 이상 정지 구간; 정상 장애물 대기도 포함하므로 원인 판정은 별도 |
| `field_tests/web/<UTC시각_ID>/` | 웹 요청·계획·임무·AI 응답과 관찰 사진; 주행 준비 전후도 보존 |

사진은 장면 확인용 640×480 이하 미리보기다. 매 프레임 RGB-D는 기본 저장하지 않으므로 시각 정합을
완전히 재연할 수 있는 기록은 아니다. 필요할 때만 `record_camera:=true`로 원본 RGB-D를 추가한다.
HTTP 미리보기는 별도 스레드에서 2초 간격으로 조회하며, 웹이 없거나 영상이 오래되면 이유를 기록한다.
주행 동작·시동·모드를 바꾸는 API는 호출하지 않는다.

rosbag은 60초 또는 256MiB마다 분할하고 16MiB 캐시와 SQLite resilient 모드를 사용한다.
이전 파일을 덮어쓰거나 14일 후 자동 삭제하지 않는다. [ROS 2 Humble rosbag2 공식 설명](https://github.com/ros2/rosbag2/blob/humble/README.md).
디스크 여유가 5GiB 미만이면 추가 진단 기록을 중단한다. JSON 기록은 비동기 큐로 보내며
밀린 항목 수를 남긴다. 기록기 종료가 navigation을 종료시키지는 않는다.
`bag_status.json`, `trace/*.error.json`, `/navigation/recording_status`와 요약에서 누락 여부를 확인한다.
전원 차단 시 마지막 파일/요약은 미완성일 수 있으므로 파일 존재만으로 완전한 기록이라고 판단하지 않는다.

문제 발생 시 해당 날짜·대략적인 시각과 증상을 알려주면 이 폴더에서 원인을 대조한다.
오프라인 요약은 차량에 접속하지 않는다:

```bash
python3 -m rover_navigation.field_review ~/ros2_ws/field_tests/navigation/<회차폴더>
```

누리관·청운관 정문 도착을 재검토할 때는 해당 주행 회차와 같은 시각의 웹 회차를 함께 사용한다.
실제 경로는 `bag/`에, 승인한 목적지와 임무 결과는 웹 이벤트에 있다.
기록을 정리할 때는 종료된 회차 단위로 옮긴다. 루트의 `COLCON_IGNORE`는 과거 검증용 CMake 프로젝트를
작업 공간 빌드에서 제외한다.

현재 홈과 작업 공간은 SSD에 있다. `tools/check_storage.sh`가 SD 대체 경로에 기록하지 않도록 확인한다.
기체 복구용 `backups/fcu/`, 실행에 쓰는 `build/`·`install/`은 정리 대상이 아니다.

## 7. 기존 GPS 경로와 차량 시험 도구

RTAB 주행과 동시에 실행하지 않는다. 검토된 GPS waypoint 그래프를 사용하는 기존 방식:

```bash
ros2 launch rover_navigation gps_navigation.launch.py destination:=W05
```

별도 시험 실행점은 `turn_radius_calibration`, `speed_calibration`,
`steering_pid_recorder`, `gps_waypoint_sampler`다. 차량을 움직이는 시험은 Nav2·다른 명령
발행자를 종료하고 모드·아밍·중단 수단을 준비한 뒤 실행한다.
