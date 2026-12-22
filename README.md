# 2025 F1TENTH 레이스카 시뮬레이터

ROS 2에서 **ICCAS 2025 트랙**을 달리는 가상 차량의 주행 경로와 조향 제어를 시험하는 워크스페이스입니다. 차량이 보낸 LiDAR 스캔과 위치로 장애물을 추적하고, 여러 후보 경로 중 하나를 선택해 Pure Pursuit 제어기로 따라갑니다. RViz에서는 차량 위치, 트랙 경계, 랩타임과 충돌 횟수를 확인할 수 있습니다.

```mermaid
flowchart LR
    M["트랙 지도와 경계"] --> S["차량 시뮬레이터"]
    M --> P["Lattice 경로 계획"]
    S -->|LiDAR| T["장애물 추적"]
    T -->|검출 결과| P
    S -->|차량 위치| P
    P -->|선택 경로| C["Pure Pursuit"]
    C -->|조향과 가감속| S
    S --> R["랩타임과 충돌 집계"]
```

## 빌드

Ubuntu 24.04와 ROS 2 Jazzy에서 검증했습니다. ROS 2 Desktop, colcon, 초기화된 rosdep이 필요합니다. 새 터미널에서 다른 로봇 워크스페이스를 불러오지 않은 상태로 시작하세요.

```bash
source /opt/ros/jazzy/setup.bash
git clone https://github.com/gwon352/2025f1tenth.git
cd 2025f1tenth
rosdep install --from-paths src --ignore-src -r -y
colcon build --allow-overriding control_msgs
source install/local_setup.bash
```

이 프로젝트의 [control_msgs](src/control_msgs)는 차량 상태와 경로를 정의하는 **프로젝트 전용 패키지**입니다. 같은 이름의 ROS 표준 패키지와 인터페이스가 다릅니다. 다른 로봇을 운용하는 셸과 분리하고, 이 워크스페이스를 전역 셸 설정에 등록하지 마세요. `ackermann_msgs`를 찾지 못하면 Jazzy용 `ros-jazzy-ackermann-msgs` 패키지를 설치한 뒤 다시 빌드하세요.

## ICCAS 2025 주행

저장소 루트에서 터미널 4개를 열고 각각 아래 환경을 설정합니다. 모든 터미널은 같은 전용 ROS 도메인을 사용합니다.

```bash
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
export ROS_DOMAIN_ID=187
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
```

아래 명령을 터미널별로 순서대로 실행합니다. 마지막 제어 노드를 실행하면 차량이 출발합니다.

| 터미널 | 명령 | 확인할 내용 |
| --- | --- | --- |
| 1 | `ros2 launch racecar_simulator simulator.launch.py` | RViz와 지도, 중앙선, 좌우 경계 |
| 2 | `ros2 launch lidar_object_tracker lidar_object_tracker.launch.py` | LiDAR 스캔으로 물체를 추적해 `/tracked_detections` 발행 |
| 3 | `ros2 launch lattice_planner lattice_planner.launch.py` | 장애물과 트랙 경계를 반영한 `/lattice_path` 발행 |
| 4 | `ros2 run pure_pursuit pure_pursuit` | `/ackermann_cmd0`으로 가상 차량의 조향과 가감속 제어 |

- 화면 없이 시험하려면 첫 명령 끝에 `rviz:=false`를 추가합니다.
- RViz의 **Publish Point**로 트랙 위를 클릭하면 가상 장애물이 생깁니다. 시뮬레이터를 재시작하면 원래 지도를 불러옵니다.
- 종료할 때는 제어 노드부터 역순으로 각 터미널에서 `Ctrl+C`를 누릅니다.

## 구성과 설정

| 항목 | 기본 설정 | 관련 파일 |
| --- | --- | --- |
| 트랙 | ICCAS 2025, 378 × 464 셀, 셀당 0.05 m | [지도와 경로 데이터](src/racecar_simulator/maps/f1tenth_racetracks/iccas2025) |
| 차량 | 1대, Pacejka 타이어 모델, 40 Hz | [simulation.yaml](src/racecar_simulator/params/simulation.yaml) |
| LiDAR | 270°, 1,080개 빔, 10 Hz | [시뮬레이터](src/racecar_simulator/src/simulator.cpp) |
| 물체 추적 | 트랙 경계와 중앙선을 이용한 관심 영역 필터링 | [추적 노드](src/lidar_object_tracker/lidar_object_tracker/src/lidar_object_tracker_node.cpp) |
| 경로 계획 | 횡방향 오프셋 17개로 경로 후보 생성 | [Lattice Planner](src/lattice_planner/src/lattice_planner_node.cpp) |
| 경로 추종 | 전방 주시 거리 1.3 m, 축간 거리 0.34 m | [Pure Pursuit](src/pure_pursuit/src/pure_pursuit.cpp) |
| 기록 | 기본 평가 시간 180초 | [race_stats.yaml](src/racecar_simulator/params/race_stats.yaml) |

[실행 파일](src/racecar_simulator/launch/simulator.launch.py)은 설치된 패키지에서 지도와 설정을 읽습니다. 소스의 설정이나 지도를 바꾼 뒤에는 `colcon build --packages-select racecar_simulator`로 다시 설치합니다. 다른 트랙은 지도 형식과 CSV 열 구성이 다를 수 있습니다.

지도 폭을 다시 계산하는 선택 도구 [track_widths_one_lap.py](src/racecar_simulator/maps/lane_process/track_widths_one_lap.py)는 NumPy, pandas와 Matplotlib을 사용합니다. 시뮬레이션은 저장된 CSV를 읽으므로 이 도구를 미리 실행할 필요가 없습니다.

## 검증 기록

Ubuntu 24.04에서 ROS 2 Jazzy로 5개 패키지를 새로 빌드했습니다. 검증 환경에서는 `ackermann_msgs` 2.0.2의 메시지 정의를 Jazzy로 별도 빌드해 사용했습니다. 5개 패키지의 XML 명세와 `control_msgs`의 CMake 및 XML 검사를 통과했습니다.

기본 ICCAS 2025 지도에서 가상 차량 1대와 제어 노드를 함께 실행했습니다. RViz를 끄고 장애물을 추가하지 않은 조건입니다. 지도, 경로, LiDAR, 위치, 제어 명령, 충돌과 경주 기록 등 ROS 토픽 12개를 관찰했습니다.

| 평가 시간 | 완주 | 충돌 | 평균 랩타임 | 최단 랩타임 |
| --- | --- | --- | --- | --- |
| 180초 | 20랩 | 0회 | 8.619초 | 8.524초 |

평균은 경주 통계 노드가 기록한 완주 20회의 산술평균입니다. 경주 통계는 첫 제어 명령부터 집계하며 `/race_stats_markers`에서 확인할 수 있습니다.

경로 계획 노드는 기본 `sample_interval` 0.01 m가 최솟값보다 작아 0.05 m로 자동 조정합니다. 그래픽 화면과 별도 장애물 회피 성능, 실차 주행은 이번 점검 범위에 포함하지 않았습니다.

## 자료 출처와 라이선스

- 트랙 모음의 [원본 설명과 인용 정보](src/racecar_simulator/maps/f1tenth_racetracks/README.md), [GPL v3 전문](src/racecar_simulator/maps/f1tenth_racetracks/LICENSE), [변환 도구의 MIT 고지](src/racecar_simulator/maps/f1tenth_racetracks/convert.py)를 함께 보존했습니다.
- `control_msgs`, `lidar_object_tracker`, `racecar_simulator`는 각 패키지 명세에 [Apache 2.0](LICENSES/Apache-2.0.txt)을 표시합니다. `lattice_planner`와 `pure_pursuit`의 원본 명세는 라이선스가 미지정 상태입니다.
- 기존 지도 정리 도구 `maps/f1tenth_racetracks/rename.py`는 작업 디렉터리 아래의 PGM 파일을 삭제합니다. 시뮬레이션 실행에는 필요하지 않으므로 원본 지도에서 실행하지 마세요.
