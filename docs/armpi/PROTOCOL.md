# ArmPi Unity·backend 통신 규격

## 기준과 호환성

기존 관절 확장 backend 기준은 `942a6feddd10eeabee421048f3e411d14b81d9a4`다. 원본 참고 checkout을 보존하고 `.local/ArmPro_Cpp_ROS2` 작업본에서 정식 joint 경로를 추가했다. 재현용 변경은 [armpi_joint_v1.patch](../../patches/armpi_joint_v1.patch)와 [metadata](../../patches/armpi_joint_v1.metadata.json)에 있다. 로컬 소프트웨어 변경이며 실물에 배포하지 않았다.

기본 TCP 클라이언트는 최신 [`4ab02ad`](https://github.com/Ksyear/ArmPro_Cpp_ROS2/commit/4ab02adc9cc35542f6b8532dd98c85d92129b36c)의 `arm.target_policy: nearest`에 맞춘다. 이 변경은 작업 범위·관절 숫자를 넓히는 것이 아니라, 불가능한 목표를 가능한 위치·pitch로 보정하는 정책이다. 새 브랜치를 기존 관절 확장 작업본이나 로봇에 덮어쓰지 않았다. latest의 joint capability 유무는 기존 조건으로 별도 확인한다.

protocol은 계속 **3**이다. 기존 command/arm_command/event 필드 집합, 정확한 ACK8필드, discovery 응답 형식·포트를 유지한다. joint는 capability로 확인하는 별도 타입이며 미지원 서버에서 Cartesian이나 joint_debug로 대체하지 않는다.

## UDP 명령

UDP/IPv4 기본5001, 동일 소켓 ACK, 최대2048byte UTF-8 JSON이다. protocol/sequence는 JSON 정수, sequence는 0…2^53−1, client_id는 non-nil 36자 UUID다. 중복·추가·누락 필드, 잘못된 타입·비유한 숫자를 거부한다.

| 타입 | 정확한 필드 | 의미 |
|---|---|---|
| command | protocol,type,client_id,sequence,control_active,forward,strafe,turn | 8필드, 정규화 −1…1; +앞/+왼쪽/+좌회전 |
| arm_command | protocol,type,client_id,sequence,control_active,x,y,z,pitch,gripper | 10필드, ROS m·rad, pitch ±π |
| arm_joint_command | protocol,type,client_id,sequence,control_active,joints,gripper | **7필드**, q1,q2,q3,q4 순서의 rad 숫자4개 |
| emergency_stop / clear_emergency / disconnect | protocol,type,client_id,sequence | 기존4필드 이벤트 |

합성 형식 예제:

```json
{"protocol":3,"type":"arm_joint_command","client_id":"d8b27f10-09a8-4c21-b649-1e7058d46b72","sequence":42,"control_active":true,"joints":[0.0,0.5,-1.0,0.2],"gripper":0.3}
```

두 팔 타입의 gripper는 0=열림,1=닫힘이며 `r_joint` rad와 다르다. joint5는 backend 설정의 고정값이다. q1…q4+gripper는 기존 Cartesian과 맞춘 임시 개발 기준이며 최종 연구 자유도 확정은 아니다.

팔 중립은 control_active=false다. joints 배열 길이·타입·유한성과 gripper 범위는 유지하되 새 운동 목표를 적용하지 않으므로 활성 관절/FK 범위는 적용하지 않는다. encoder는 invariant roundtrip 정밀도를 사용한다.

## capability

`nearest` 자체를 알리는 capability 필드는 최신 서버에 없다. Unity 기본 씬이 `RobotNearest`를 명시적으로 선택하며, 구 서버 비교용 `LocalValidated`를 유지한다. 자동으로 joint 지원을 추정하지 않는다.

joint 모드는 아래 **두 발행원 모두** 같은 연결 세대에서 신선하게 일치해야 허용한다.

| String JSON 토픽 | source | 필요한 선언 |
|---|---|---|
| /armpi/status | armpi_control | supports_joint_control:true, joint_command_schema:"arm_joint_command_v1" |
| /armpi_vr_bridge/state | armpi_vr_bridge | 동일 boolean과 정확한 schema |

필드 없는 이전 서버, false·다른 schema·stale·이전 epoch는 지원 확인이 아니다. Unity status/bridge freshness 기본값은 각각1.5s다. bridge는 자체 `arm.joint_control_enabled`와 신선한 `/armpi/control_state`의 일치하는 선언을 함께 확인한다(기본 최대 age2.0s). 어느 노드에서든 끄면 joint를 허용하지 않는다. ACK/discovery에는 capability를 추가하지 않았다.

실제 grab에는 capability 외에도 신선한 status/joint_states, 알려진 position_source, 초기화·fault·estop·udp_allowed·mode·중립 조건이 필요하다. Joint capability 만료 및 Joint/LocalValidated의 arm_ik_blocked는 held input을 차단하고 복구 뒤에도 새 grab을 요구한다. RobotNearest의 IK 차단 표시는 로봇이 다음 요청을 보정할 수 있는 진단으로 취급하며 실제 fault·정지·수신기 거부는 계속 중립 처리한다.

## ACK·세션·모드

정확한 ACK8필드는 protocol,type,client_id,sequence,accepted,reason,emergency_stop,state다. state/reason 집합은 기존 v3와 같고 accepted는 reason==ok와 일치해야 한다. null UUID/sequence−1 응답을 파싱해도 세션 진행에는 쓰지 않는다.

`RobotNearest`에서는 원요청을 보내고 로봇이 box → pitch → anchor 쪽 위치 순서로 보정한다. 로컬 projector는 미리보기 전용이다. 새 grab의 현재 자세 seed를 정확한 active ACK까지 고정한 뒤 상대 입력을 시작한다. `LastAcceptedArmTarget`은 ACK된 **송신 요청**이며 보정된 목표가 아니다. 보정 결과는 신선한 `/armpi/status.arm_target` 또는 소유자가 맞는 bridge의 `arm_target`에서 별도로 읽는다. 이 보고에는 요청별 대응 ID가 없어 한 요청의 적용·도착 확인으로 사용하지 않는다.

차체와 두 팔 모드는 소켓·UUID·공용 증가 sequence 하나를 사용한다. Cartesian/joint는 **같은 팔 채널의 다른 모드**다. 송신 이력의 채널·타입·모드·시각·중립 여부로 ACK를 찾는다. endpoint/UUID가 다르거나 이력 없는·중복·역순·너무 늦은 ACK는 진행에 사용하지 않는다. 이전 모드 idle ACK로 새 모드 중립을 확인하지 않는다.

모드 전환은 팔 손잡이 놓기 → 이전 모드 중립 요청 → 새 모드 typed neutral → 해당 idle ACK → 현재 보고 자세 동기화 → 새 grab 순서다. held switch와 trial 기록 중 조건 변경은 거부한다. backend는 다른 모드의 활성 패킷을 받으면 팔을 해제하고 기존 neutral_required를 반환한다. 활성 패킷으로 모드를 자동 변경하지 않는다. 차체/팔 중립 확인도 독립적이다.

Unity 기본값은 채널별20Hz, ACK timeout0.30s, ACK 최대 age0.20s, 입력 공급 timeout0.30s다. 지연 뒤 과거 명령을 burst로 보내지 않는다. 놓기·추적 상실·pause/focus 상실·UI 재배치·입력 공급 중단·거부·timeout·clear 뒤 중립과 새 grab을 요구한다. 복구된 held input을 자동 재무장하지 않는다.

명시적 연결은 새 UUID, 자동 소켓 복구는 기존 UUID·sequence를 유지한다. owner는 UUID+IP+송신 포트다. 재시도는 lease를 고려한1.1s 간격이며 disconnect UUID는 재사용하지 않는다. estop은 확인 ACK까지50ms마다 새 sequence로 재시도하고 연결 전 정지 의도도 보존한다.

## backend 경로·정지

| 모드 | ROS 출력·제어 경로 |
|---|---|
| Cartesian | /armpi/arm/target ArmTarget → Cartesian 보간 → IK → 관절 속도 제한 → 서보 |
| Joint | /armpi/arm/joint_target ArmJointTarget → 직접 q 목표·관절 속도 제한 → 서보 |

ArmJointTarget은 Header,active,float64[4] positions,gripper다. frame은 armpi_arm_base, positions는 q1…q4 rad다. bridge는 수락 직후와 active 동안 기본20Hz로 발행한다. 신규 control callback은 활성 메시지 frame/stamp age를 확인한다. Unity는 운동 ROS 토픽이나 joint_debug를 직접 발행하지 않는다.

joint 경로는 IK를 다시 풀지 않는다. FK는 보고와 관절 한계·TCP workspace·elbow/wrist floor·최소 굽힘·중간 목표 검사에 사용한다. 이 envelope는 전체 CAD 자기충돌/차체 충돌 인증이 아니다. 공통 기본 관절 속도2rad/s, gripper1/s, tick catch-up 최대50ms를 적용한다. 설정 변경 시 Unity/backend 기구학·한계도 함께 맞춘다.

거부된 목표는 마지막 수락 목표나 팔 watchdog을 갱신하지 않는다. workspace_limit/ik_unreachable과 네트워크 실패를 구분하고 Unity는 팔을 해제·중립 복구한다. 기존 backend의 의미 판정 전 새 owner sequence에 의한 lease 갱신 순서는 유지했다.

확장 backend hold/release/watchdog/estop은 토크를 유지한 MOVE_STOP을 여섯 서보에 먼저 보내고 bounded POS_READ로 정지 자세를 동기화한다. 명시적 hold/estop은 timed home/debug도 취소한다. STOP 실패는 fault, 위치 읽기 불완전은 미초기화로 처리해 명시적 home 복구를 요구한다. 이전 목표를 실측 현재각으로 재전송하지 않는다. 정기적인 비활성 UDP heartbeat가 독립 home 이동을 취소하지는 않는다. 실물 STOP/직렬 지연은 검증 대기다.

## 검색·상태·영상

사용자 요청 시 UDP5002로 ARMPI_DISCOVER/1|nonce를 보내고 정확한6구획 ARMPI_HERE/1|nonce|device_id|encoded_name|control_port|3을 받는다. 출발 포트·32hex nonce·버전·ID·name·결과 age를 검증한다. 자동 검색/연결은 없다.

rosbridge 기본9090은 controller.rosbridgePort로 변경한다. status/bridge의 String JSON과 joint_states name[]/position[]를 별도로 파싱한다. status는 hardware·안전·배터리·initialized/mode/moving/IK/result·position_source를 제공한다. `arm_current`·`arm_target`은 선택적으로 보존하며 나타난 값의 유한성·protocol pitch·gripper 범위를 확인한다. 로컬 workspace/IK 범위는 보고 데이터의 파싱 조건이 아니다. `RobotNearest`의 새 잡기는 신선한 `arm_current`를 필수로 요구한다. 추가 필드는 허용하지만 필수 안전 필드 누락/타입 오류는 거부한다. 연결이 바뀌면 이전 snapshot을 지운다.

최신 C++ bridge의 source 없는 정상 full state도 소유자·sequence·arm target 표시용으로 읽는다. 이 경로는 joint capability를 항상 false로 두며, joint 선언 확인에는 기존 source+schema 조건을 유지한다. bridge의 `last_sequence`는 채널 공용 값이므로 특정 팔 요청과 적용 목표를 연결하는 증거가 아니다.

commanded/measured/unknown을 구분한다. JointState stamp는 발행 시각이며 서보별 측정 age가 아니다. 보고 q의 FK로 계산한 TCP도 같은 source의 파생값이며 직접 측정된 말단 위치가 아니다. ACK는 수락이며 물리 도착·집기 성공·정지 확인이 아니다.

지원 서비스는 /armpi/emergency_stop, /armpi/reset_estop, /armpi/arm/home Trigger뿐이다. ID·service·연결 세대·deadline을 검증하고 재연결 때 요청을 재전송하지 않는다. reset_estop 성공 뒤 fault가 남을 수 있다.

카메라는 기존 MJPEG 수신과 HTTP8080 /stream?topic=/usb_cam/image_raw&type=ros_compressed를 사용한다. 영상 freshness·메모리 제한·재연결과 제어 상태는 별도로 관리한다. 카메라 없는 mock도 두 팔 경로를 시험할 수 있다.
