# Changelog

## v0.1.0 - 2025-10-14

### Added
- scanmatcher: 2D projection 지원, 수렴 여부/피트니스 스코어 검증, 정지 상태 감지 추가 및 관련 파라미터/디버그 로그 연동.

### Changed
- params(lidarslam): Ouster 토픽(`/ouster/segmented_points`, `/ouster/imu`)로 전환, NDT/voxel/grid/루프 검출 파라미터 전반 튜닝.
- launch(lidarslam): 입력 포인트는 리맵 대신 파라미터 사용을 전제로, 런치에서는 임시로 TF 노드 비활성화.

### Notes
- 지도 업데이트/정합 안정성을 위해 2D 모드와 정지 감지를 활성화하는 구성이 기본값으로 포함되었습니다.
- 이후 버전에서 TF 노드 동작은 시스템 구성에 맞춰 재조정될 수 있습니다.
