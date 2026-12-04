# Aerial Filming Development

## 2026-12-04

### 완료 사항
- Rocket Drone Gazebo 시뮬레이션
- PX4 / ROS2 / DDS 통신
- Standard VTOL 원형 이동 시험
- YOLO v11 모델 적용
- 지상 영상 검출 시험
- 5m 고도 호버링 및 착륙 시험
- 카메라 영상 및 비행 데이터 녹화
- 기존 추종 미션 코드 분석

### 시험 결과
- 지상 영상: 338 frames
- 검출 프레임: 327
- 검출 프레임 비율: 96.75%
- 평균 추론 시간: 8.6ms
- 호버링 시험 영상: 810 frames
- 검출 프레임: 25
- 검출 프레임 비율: 3.09%
- 평균 추론 시간: 8.7ms
- Yaw 변화에 따른 시야 이탈 관찰

### 다음 개발 과제
- 상대 거리 측정 신뢰성 검증
- 안전거리 유지 검증
- 충돌 방지 검증
- 비상 대응 검증

### 로컬 녹화 데이터
- recordings/vtol_10ms.mp4
- recordings/hover_camera_01/
- recordings/hover_camera_01.mp4
- recordings/runs/detect/results/

추종 비행 및 안전 기능은 아직 검증되지 않음.
