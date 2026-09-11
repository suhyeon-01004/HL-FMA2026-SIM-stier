# RDDF Path Planner

`path_planner`는 checkpoint를 통과하는 Lanelet2 전역 경로를 계산하고, 그 경로의 기존 centerline을 RDDF로 사용한다. 차량 위치를 RDDF에 투영한 뒤 앞쪽 구간을 일정 간격으로 잘라 `/local_path`로 발행한다.

## 입출력

| 방향 | 토픽 | 타입 | 의미 |
|---|---|---|---|
| 입력 | `/ego_status` | `interfaces/msg/EgoStatus` | `map` 기준 후륜축 pose와 속도 |
| 출력 | `/global_path` | `std_msgs/msg/Int64MultiArray` | `shortestPathVia`가 선택한 lanelet ID 순서 |
| 출력 | `/local_path` | `nav_msgs/msg/Path` | `base_link` 기준 RDDF 전방 구간 |
| 출력 | `/search_tree` | `interfaces/msg/SearchTree` | 선택된 RDDF 구간을 한 개 체인으로 표현 |

QoS는 `BEST_EFFORT / VOLATILE / KEEP_LAST(1)`이다. 경로 기하를 만드는 데 `/dynamic_status`를 기다리지 않는다.

## 처리 순서

1. 시작할 때 `checkpoint/checkpoints.csv`의 `seq,x,y`를 읽고 각 좌표를 가장 가까운 lanelet에 대응시킨다.
2. ego footprint, 중심선 거리, heading, 기존 route 포함 여부를 함께 사용해 현재 lanelet을 고른다.
3. 현재 lanelet과 남은 checkpoint lanelet을 `RoutingGraph::shortestPathVia()`에 넣는다.
4. 반환된 ID 순서를 그대로 `/global_path`에 발행한다.
5. 선택된 lanelet들의 `centerline3d()`를 순서대로 이어 RDDF를 만든다.
6. ego를 RDDF에 투영하고 `rddf_lookahead_m`만큼 잘라 `rddf_sample_distance_m` 간격으로 다시 샘플링한다.
7. 이웃 점의 `atan2(dy, dx)`로 각 점의 yaw를 계산하고 ego pose를 기준으로 `base_link` 좌표로 변환한다.

RViz의 굵은 녹색 전역 경로도 `/global_path` ID를 Visualizer 맵의 lanelet centerline으로 복원한 결과다. Planner와 Visualizer가 같은 `hdmap.bin`을 읽으면 `/local_path`의 원본 기하는 녹색 선과 같다.

## 차선 변경

전역 경로의 다음 lanelet이 `RoutingGraph::left/right(current)`이고 heading 정렬 시간이 `alignment_duration_s`를 넘으면, 다음 lanelet의 centerline을 활성 RDDF로 선택한다. 현재 차선 중앙선과 목표 차선 중앙선을 대각선으로 연결하는 별도 궤적은 만들지 않는다. Controller가 목표 centerline까지의 횡오차를 줄이며 차선을 바꾼다.

대기 상태에서는 현재 lanelet과 전역 경로상의 longitudinal successor만 RDDF에 포함한다. lateral edge를 centerline 연결로 취급하지 않으므로 평행 차선 사이에 순간적인 3.6m 선분이 생기지 않는다. Controller의 `maximum_projection_distance_m`는 일반 차선 폭만큼 떨어진 목표 centerline을 받을 수 있도록 5m로 설정한다.

## 실패와 정지 계약

현재 lanelet을 찾지 못하거나 routing/centerline/projection이 실패하거나 목적지에 도달하면 pose 하나가 원점이고 orientation이 identity인 `base_link` Path를 발행한다. 이는 Control이 사용하는 명시적 정지 요청이다. 유효한 ego 입력에 대해 빈 Path를 발행하지 않는다.

## 설정

```yaml
path_planner:
  ros__parameters:
    route_update_hz: 10.0
    rddf_publish_hz: 20.0
    rddf_lookahead_m: 50.0
    rddf_sample_distance_m: 0.5
    duplicate_point_epsilon_m: 0.02
    projection_heading_limit_deg: 70.0
    checkpoint_radius_m: 2.0
    heading_tolerance_deg: 10.0
    alignment_duration_s: 1.0
```

## 검증

```bash
colcon build --packages-select path_planner
ctest --test-dir build/path_planner --output-on-failure
```

회귀 테스트는 10cm lanelet을 포함한 longitudinal RDDF 연결, lateral target centerline 선택, 50m 절단, yaw, `map`에서 `base_link` 변환, 정지 Path 계약을 확인한다. `test/smoke.py`는 `/dynamic_status` 없이 `/global_path`, 두 점 이상의 `/local_path`, 동일 길이의 `/search_tree`가 발행되는지 확인한다.

이 구현은 정적 Lanelet2 경로 기하를 Controller에 공급한다. 동적 객체 점유를 이용한 충돌 회피나 차선 변경 안전 간격 판단은 이 Planner에서 수행하지 않는다. 그 기능이 필요한 주행 조건에서는 별도 안전 계층을 추가하고 VTD 시나리오로 검증해야 한다.
