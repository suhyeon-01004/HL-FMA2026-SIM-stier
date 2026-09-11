# Speed Filter

`speed_filter`는 기존 Speed Annotator의 HD map footprint cap 계산을 소유하고,
그 cap을 실제 제어 명령에 적용한다.

- 입력: `/ego_pose`, `/dynamic_status`, `/ctrl_cmd`
- 출력: `/ctrl_cmd/filterd`
- 진단 출력: `/speed_limit` (`std_msgs/Float32`)

유효하고 최신인 입력에 대해 아래 계약만 적용한다.

```text
filtered.speed = min(raw.speed, applicable_speed_cap)
```

Header, steering, target_accel, turn_signal은 그대로 복사한다. HD map cap이 아직
없거나 0.25초 이상 갱신되지 않으면 적용 cap을 0m/s로 두어 정지 속도 명령을
발행한다. `/ctrl_cmd/filterd`의 철자는 현재 시스템 계약을 그대로 따른다.
