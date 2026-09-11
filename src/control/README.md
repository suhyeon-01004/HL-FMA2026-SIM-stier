# Control

Autoware.AI `mpc_follower`의 kinematic bicycle model과 qpOASES MPC를 ROS 2에서
사용한다. 원본 MPC의 조향 계산과 파라미터를 유지하고, 이 프로젝트의
`/local_path`와 `interfaces/ControlCommand` 변환만 어댑터에서 처리한다.

## 계약

- `/ego_status`: 현재 map pose와 속도
- `/local_path`: `base_link` 기준 `nav_msgs/Path`
- `/ctrl_cmd`: raw Autoware 형식 명령. `steering`, `speed`, `target_accel`
- `/control/candidate`: 출력 비활성 상태에서도 확인할 동일 명령
- `/control/status`: MPC 성공 여부와 계산 시간

MPC는 `/speed_limit`를 구독하지 않는다. 유효한 경로에서는 설정된
`target_speed_mps=8.0`, `target_acceleration_mps2=0.0`과 MPC 조향을 발행한다.
입력이나 경로가 없거나 MPC 풀이에 실패하면 Autoware 원본 동작처럼 speed와
target_accel을 0으로 두고 직전 조향을 유지한다. 실제 cap은 `speed_filter`가
`/ctrl_cmd/filterd`를 만들 때 적용한다.

`wheelbase_m=2.944`, `maximum_steering_rad=0.48`은 IONIQ 6 설정이다. MPC의
prediction horizon, vehicle delay model, cost weight, steering rate constraint와
qpOASES hot-start는 [출처 문서](AUTOWARE_MPC_SOURCE.md)에 기록한 Autoware.AI
구현을 따른다.

## 실행

```bash
source install/setup.bash
ros2 launch control control.launch.py
```

저장소의 `config/control.yaml`은 실제 `/ctrl_cmd` 발행을 활성화한다. 독립 테스트는
출력을 비활성화하고 `/control/candidate`만 확인한다.
