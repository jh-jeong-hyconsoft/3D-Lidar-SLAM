# lastmile_robot_navigation

navigation repository

## localization
- **slam**
- **robot_localization**

---

## slam

### 1) 기존 오픈소스 대비 변경 사항
원본: [lidarslam_ros2](https://github.com/rsasaki0109/lidarslam_ros2)

- 입력 토픽을 Ouster에 맞춤
  - `input_cloud_topic`: `/ouster/segmented_points`
  - `imu_topic`: `/ouster/imu`
- 정합 안정화 기능 추가 및 파라미터 연동
  - 2D 모드(모바일 로봇 평면 가정) 적용 옵션
  - 수렴 여부 확인, 피트니스 스코어 검증(임계값 기반)
  - 정지 상태 감지(미세 이동/회전 시 드리프트 억제)
- NDT/voxel/루프 검출 등 매개변수 전반 튜닝
  - 예: `ndt_resolution`, `vg_size_for_input`, `vg_size_for_map`, `map_publish_period`, `num_targeted_cloud` 등
- 런치 구성 정리
  - 스캔매처는 파라미터로 입력 토픽을 지정(리맵 최소화)
  - `tf` 노드는 비활성화(`#tf,`)
- 코드 정리
  - 오탈자 수정: `corrent_pose_stamped_` → `current_pose_stamped_`

참고 커밋
- launch(lidarslam): remap 제거/파라미터 기반 입력, TF 임시 비활성화
- params(lidarslam): Ouster 토픽 전환 + NDT/그리드/루프 파라미터 튜닝 + 검증/2D/정지감지 파라미터 추가
- scanmatcher: 2D 투영/수렴·피트니스 검증/정지 감지, 파라미터·디버그 연동, 오탈자 수정

### 2) 빌드 방법
사전 준비: ROS 2 (humble), `rosdep` 사용 가능 환경

```bash
# git clone
mkdri -p ~/nav_ws/src && cd ~/nav_ws/src
git clone --recursive https://github.com/Hyconsoft-RND-Center/lastmile_robot_navigation.git

# 의존성 설치
# ndt_omp_ros2 clone
git clone https://github.com/rsasaki0109/ndt_omp_ros2.git
cd ..
rosdep install --from-paths src --ignore-src -r -y

# 빌드
cd ~/nav_ws
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

### 3) 실행 방법(예: Ouster 기반 매핑)
```bash
# 기본 파라미터로 실행
ros2 launch lidarslam lidarslam.launch.py

# 또는 명시적으로 파라미터 경로 지정
ros2 launch lidarslam lidarslam.launch.py \
  main_param_dir:=$(ros2 pkg prefix lidarslam)/share/lidarslam/param/lidarslam.yaml
```

- 필요한 토픽
  - `/ouster/segmented_points` (sensor_msgs/PointCloud2)
  - `/ouster/imu` (sensor_msgs/Imu, 선택)
  - `/initial_pose` (geometry_msgs/PoseStamped, 선택)
- 출력 토픽
  - `/current_pose`, `/map`, `/path` 등
- 맵 저장
  ```bash
  ros2 service call /map_save std_srvs/Empty
  ```

자세한 입출력/파라미터 설명은 원본 README(`slam/lidarslam_ros2/README.md`)를 참고하세요.

## robot_localization

- 설정 파일(ekf.yaml): [Google Drive](https://drive.google.com/file/d/1IlP8Qc8SFSPfNyzJQhCEv3pWhdZxkImy/view?usp=drive_link)

### 1) ROS 2 Humble에서 robot_localization 설치
```bash
# ROS 2 Humble 환경 활성화(필요 시)
source /opt/ros/humble/setup.bash

# 패키지 설치(Ubuntu apt)
sudo apt update && sudo apt install -y ros-humble-robot-localization
```

### 2) 제공된 ekf.yaml로 실행
```bash
# 작업공간 경로 예시
export WS=~/lastmile_navigation_ws

# ekf.yaml 저장 위치(예시)
mkdir -p "$WS"/src/lastmile_robot_navigation/localization
wget -O "$WS"/src/lastmile_robot_navigation/localization/ekf.yaml \
  "https://drive.google.com/uc?export=download&id=1IlP8Qc8SFSPfNyzJQhCEv3pWhdZxkImy"

# 워크스페이스 환경 활성화(이미 빌드된 상태 가정)
source "$WS"/install/setup.bash || source /opt/ros/humble/setup.bash

# EKF 노드 실행(ekf.yaml 사용)
ros2 run robot_localization ekf_node --ros-args \
  --params-file "$WS"/src/lastmile_robot_navigation/localization/ekf.yaml
```

- 참고
  - `ekf.yaml`의 `map_frame`/`odom_frame`/`base_link_frame` 및 센서 토픽(예: IMU, Odom)은 실제 시스템 명세와 일치해야 합니다.
  - 기본 출력: `/odometry/filtered`, TF(`/odom`→`base_link` 등). 확인 예시: `ros2 topic echo /odometry/filtered --once`
