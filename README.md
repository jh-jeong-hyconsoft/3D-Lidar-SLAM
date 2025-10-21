# lastmile_robot_navigation

navigation repository

## localization
- **slam**
- **nav2**

---

## slam

### 1) 기존 오픈소스 대비 변경 사항
원본: [lidarslam_ros2](https://github.com/rsasaki0109/lidarslam_ros2)

- 'output_pose' 공분산 추정 추가
  - 분산 = max(floor, scale * fitness / n_pts)
- 정합 안정화 기능 추가 및 파라미터 연동
  - 2D 모드(모바일 로봇 평면 가정) 적용 옵션
  - 수렴 여부 확인, 피트니스 스코어 검증(임계값 기반)
  - 정지 상태 감지(미세 이동/회전 시 드리프트 억제)
- NDT/voxel/루프 검출 등 매개변수 전반 튜닝
  - 예: `ndt_resolution`, `vg_size_for_input`, `vg_size_for_map`, `map_publish_period`, `num_targeted_cloud` 등
- 런치 구성 정리
  - 스캔매처는 파라미터로 입력 토픽을 지정(리맵 최소화)
  - `tf` 노드는 비활성화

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
# indoor, outdoor 지정 default indoor
# indoor config file: lidarslam_indoor.yaml
# outdoor cinfig file: lidarslam_outdoor
ros2 launch lidarslam lidarslam.launch.py mode:=outdoor
```

### 4) 사전 맵을 활용한 하이브리드 SLAM (실험적 기능)

사전 맵을 로드하여 위치 추정과 동시에 맵을 업데이트할 수 있습니다.

#### 워크플로우
1. **초기 맵핑**: SLAM을 진행하여 맵 저장
```bash
ros2 launch lidarslam lidarslam.launch.py
ros2 service call /map_save std_srvs/Empty
# map.pcd와 pose_graph.g2o가 저장됨
```

2. **사전 맵 활용**: 저장한 맵을 로드하여 SLAM 재시작
```bash
# 커맨드 라인으로 파라미터 전달
ros2 launch lidarslam lidarslam.launch.py \
  use_prior_map:=true \
  initial_map_pcd_path:=/path/to/saved/map.pcd \
  max_submaps_to_keep:=50
```

또는 `prior_map.yaml`을 수정하여 사용:
```bash
# slam/lidarslam_ros2/lidarslam/param/prior_map.yaml 편집
# use_prior_map: true
# initial_map_pcd_path: "/absolute/path/to/map.pcd"

# 런치 시 추가 파라미터 파일 로드 (TODO: 런치 파일 통합 필요)
```

#### 파라미터 설명
- `use_prior_map`: 사전 맵 사용 여부 (기본값: `false`)
- `initial_map_pcd_path`: 초기 맵 PCD 파일 절대 경로
- `max_submaps_to_keep`: 메모리에 유지할 최대 서브맵 개수 (0 = 무제한, 기본값: 50)

#### 주의사항
- 사전 맵은 **현재 환경과 유사**해야 정합이 안정적입니다.
- `max_submaps_to_keep`을 설정하여 메모리 사용량을 제한할 수 있습니다.
- 맵 업데이트 후 주기적으로 `/map_save` 서비스를 호출하여 변경사항을 저장하세요.

#### 동작 원리
- **사전 맵 로드**: PCD 파일을 로드하고 `vg_size_for_map` 크기로 다운샘플링
- **로컬 매칭**: 최근 `num_targeted_cloud`개 서브맵만 registration target으로 사용 (기본 20개)
- **사전 맵 보호**: 첫 번째 서브맵(사전 맵)은 trimming에서 제외되어 항상 유지
- **메모리 관리 (Frontend)**: 사전 맵(1개) + 새 서브맵(`max_submaps_to_keep`개) 유지, 초과 시 오래된 것부터 제거
- **전체 맵 관리 (Backend)**: `graph_based_slam`이 모든 서브맵을 누적 저장하여 `/modified_map`으로 전체 맵 발행
- **넓은 맵 처리**: 전체 맵이 아닌 최근 서브맵들만 사용하므로 넓은 환경에서도 실시간 처리 가능


### 5) IO
- frontend(scan-matcher) 
- input
```yaml
/input_cloud  (sensor_msgs/PointCloud2)  
/tf(from "base_link" to LiDAR's frame)  
/initial_pose  (geometry_msgs/PoseStamed)(optional)  
/imu  (sensor_msgs/Imu)(optional)  
/tf(from "odom" to "base_link")(Odometry)
/tf(from "map" to "odom")(map)
```
- output
```yaml  
/current_pose_cov (geometry_msgs/PoseWithCovarianceStamped)  
/map  (sensor_msgs/PointCloud2)  
/path  (nav_msgs/Path)  
/tf(from "map" to "base_link")  
/map_array(lidarslam_msgs/MapArray)
```
- backend(graph-based-slam)
- input
```yaml  
/map_array(lidarslam_msgs/MapArray)
```
- output
```yaml  
/modified_path  (nav_msgs/Path)   
/modified_map  (sensor_msgs/PointCloud2)  
```
- srv
```yaml
/map_save  (std_srvs/Empty)　　
```
- how to save the map
  - `pose_graph.g2o` and `map.pcd` are saved in loop closing or using the following service call.
```bash
source install/setup.bash
ros2 service call /map_save std_srvs/Empty
```
- 자세한 입출력/파라미터 설명은 원본 README(`slam/lidarslam_ros2/README.md`)를 참고하세요.
---
## Nav2
