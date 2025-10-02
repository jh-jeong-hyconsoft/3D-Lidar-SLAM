# LiDAR Localization Output (PoseWithCovariance) Integration Guide

본 문서는 본 프로젝트에 적용된 LiDAR 기반 로컬라이제이션 출력(`geometry_msgs/PoseWithCovarianceStamped`) 및 공분산 모델, 파라미터 구성, 그리고 `robot_localization` 연동 방법을 공식적으로 기술한다.

## 개요
- SLAM 스캔 정합 결과를 `PoseStamped`와 더불어 `PoseWithCovarianceStamped`(기본 토픽명: `pcl_pose`)로 퍼블리시한다.
- 공분산은 정합 품질(Registration Fitness Score)에 기반한 대각 공분산으로 산출하며, 모드에 따라 스케일, 임계값 기반, 상수 모델을 선택적으로 지원한다.
- `map->odom` 프레임은 `robot_localization` 패키지가 발행하며, 본 패키지의 TF 퍼블리시는 파라미터로 on/off 가능하다.

## 변경 사항 요약
- `scanmatcher` 구성 요소
  - `PoseWithCovarianceStamped` 퍼블리셔 추가(토픽: `pose_with_cov_topic`, 기본값 `pcl_pose`).
  - 공분산 모드 추가: `Scaled` | `Threshold` | `Constant`.
  - 정합 품질(`registration_->getFitnessScore()`) 기반 공분산 산출 로직 구현.
  - 토픽명/TF/출력 제어를 파라미터화: 입력/출력 토픽, TF 발행 여부 등 런타임에서 조정 가능.
- 파라미터 파일(`lidarslam/param/lidarslam.yaml`) 업데이트
  - Jetson AGX Orin + Ouster OS1-32 + Urban 환경 권장 값 반영.
  - 공분산 관련 파라미터 및 토픽명/TF 제어 파라미터 추가.

## 파라미터 구성
`scan_matcher.ros__parameters` 섹션에서 다음 파라미터를 제공한다.

- 프레임/토픽
  - `global_frame_id`(기본: `map`), `robot_frame_id`(기본: `base_link`), `odom_frame_id`(기본: `odom`)
  - `input_cloud_topic`, `imu_topic`, `initial_pose_topic`, `pose_topic`, `pose_with_cov_topic`, `map_topic`, `map_array_topic`, `path_topic`
  - `publish_tf`(기본: `false`) — `map->base_link` TF 퍼블리시 여부
- 공분산 출력
  - `publish_pose_with_covariance`(기본: `true`)
  - `covariance_mode`: `Scaled` | `Threshold` | `Constant`
  - Scaled: `cov_scale_trans`, `cov_scale_rot`, `cov_min_trans`, `cov_min_rot`
  - Threshold: `cov_threshold`, `cov_low_value_trans`, `cov_low_value_rot` (+ `cov_scale_*`, `cov_min_*`)
  - Constant: `cov_const_trans`, `cov_const_rot`
- 센서/정합/맵
  - `registration_method`(`NDT`/`GICP`)
  - `ndt_resolution`, `ndt_num_threads`, `gicp_corr_dist_threshold`
  - `vg_size_for_input`, `vg_size_for_map`, `use_min_max_filter`, `scan_min_range`, `scan_max_range`, `scan_period`
  - `num_targeted_cloud`, `trans_for_mapupdate`, `map_publish_period`
  - `use_odom`, `use_imu`, `set_initial_pose`, `initial_pose_*`

## 권장 파라미터(Orin + OS1-32 + Urban)
`lidarslam/param/lidarslam.yaml`에 반영된 값은 다음 시나리오를 대상으로 한다.
- 환경: 도시(직선/교차로/고층 구조물), 동적 물체 다수 가능
- 센서: Ouster OS1-32 10Hz 가정 (`scan_period: 0.1`)
- 플랫폼: Jetson AGX Orin(멀티스레드 활용)
- 파라미터 하이라이트:
  - `registration_method: NDT`, `ndt_resolution: 1.5`, `ndt_num_threads: 8`
  - `scan_min_range: 2.0`, `scan_max_range: 120.0`, `scan_period: 0.1`
  - `vg_size_for_input: 0.4`, `vg_size_for_map: 0.2`
  - `num_targeted_cloud: 12`, `trans_for_mapupdate: 1.0`
  - 공분산: `covariance_mode: Threshold`, `cov_threshold: 0.6`, `cov_low_value_trans/rot: 1.0e-3`, `cov_scale_trans/rot: 4.0`, `cov_min_trans/rot: 1.0e-4`
  - TF: `publish_tf: false`(권장), `use_odom: true`, `use_imu: (센서 유무에 따라 설정)`

## 공분산 모델 설명
- Scaled 모드
  - `fitness`와(선택적으로) 유효 포인트수에 비례하여 대각 공분산을 스케일링.
  - 환경이 안정화된 후 부드러운 추정을 위해 권장.
- Threshold 모드
  - `fitness < cov_threshold`일 때 작은 고정값(신뢰 높음), 그 외엔 스케일/최소치 반영.
  - 미탐지/신규 구역 빈발 환경에 대해 견고성이 높아 권장 기본값.
- Constant 모드
  - 고정 공분산. 디버깅/리플레이 등에 적합.

## robot_localization 연동
- 입력: `pcl_pose`(`geometry_msgs/PoseWithCovarianceStamped`)
- 프레임: `world_frame: map`, `base_link_frame: base_link` 권장
- TF: `map->odom`는 `robot_localization`에서 발행. 본 패키지에서는 `publish_tf: false` 권장
- 정합 품질이 낮을 때 공분산이 커지므로, EKF/UKF의 측정 노이즈 설정과 균형을 맞출 것

## 실행 예시
- RViz 설정 파일 로드 후 노드 실행:
```
rviz2 -d src/lidarslam_ros2/scanmatcher/rviz/mapping.rviz
ros2 launch lidarslam lidarslam.launch.py
```
- `robot_localization` 구성 예시는 프로젝트 요구사항에 맞춰 별도 `.yaml`에서 `ekf_filter_node` 입력으로 `pcl_pose`를 지정한다.

## 주의 사항
- 동적 물체가 많은 환경에서는 `cov_scale_*`를 증가시켜 LiDAR 측정 신뢰를 낮추는 것을 고려한다.
- 수렴성 개선이 필요할 경우 `use_odom`, `use_imu`를 활성화하고, 초기 포즈 제공 또는 `set_initial_pose` 사용을 권장한다.
- 파라미터 변경 시 반드시 해당 런치/컴포넌트의 네임스페이스 및 리매핑을 확인한다.

## 라이선스
- 본 저장소의 라이선스 정책을 따른다.
