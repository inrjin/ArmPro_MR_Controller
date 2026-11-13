# ArmPi 통합 실행 안내

## 구현 범위

ArmPi 전용 씬에 StickGrip 주행, 공식 차체/팔 가동형 prefab, 손 추적·컨트롤러 joint/TCP·집게 조작, 상태·영상·trial 기록을 연결했다. 정리 후 유효한 빌드 씬은 `Assets/Scenes/ArmPiScene.unity` 하나다. 이전 SampleScene·BallGrip 루트·PuppyPi v2 스택은 검증된 백업을 남기고 제거했다. 복구 범위는 [CLEANUP.md](CLEANUP.md)를 따른다.

backend 작업본은 `.local/ArmPro_Cpp_ROS2`, 기준 commit은 `942a6feddd10eeabee421048f3e411d14b81d9a4`, 브랜치는 armpi-vr-joint-integration이다. 정식 joint 경로의 로컬 구현이 포함된다. 원본 참고 checkout·실물 로봇은 변경하지 않았고 backend push/merge/배포·모터 동작은 수행하지 않았다. Quest 클라이언트의 설치·기동 결과는 아래에 기록하며 ROS 전체 node·헤드셋 내 조작·실물 검증과 구분한다.

## 모델·씬 생성

상세 출처·해시·단위·변환 환경과 캐시 옵션은 [ASSET_PIPELINE.md](ASSET_PIPELINE.md)를 따른다. 저장소 루트에서:

```bash
python3 tools/assets/fetch_robot_assets.py --verify-only
python3 tools/assets/validate_robot_assets.py
```

캐시 없는 환경은 fetch_robot_assets.py로 고정 원본을 확보하고 Gmsh4.15.2 격리 환경에서 convert_robot_assets.py의 `--unity-output 'My project/Assets/PuppyPi/ArmPi/Models/Generated'`를 사용한다. 기존 원본은 --arm-source-dir/--chassis-source-file로 재사용할 수 있다. 해시가 다른 CAD를 임의 채택하지 않는다.

1. Unity Hub에서 `My project/`를 **6000.0.62f1**로 연다.
2. **ArmPi > Rebuild official articulated model prefab**으로 Assets/PuppyPi/ArmPi/Prefabs/ArmPiPro.prefab을 생성/갱신한다. fixed URDF origin·pivot·mimic·TCP·네 wheel pivot을 조립한다.
3. **ArmPi > Configure ArmPi cockpit scene**으로 저장소의 `Assets/Scenes/ArmPiScene.unity`를 구성한다. **Console_StickGrip**의 기존 메시·배치·입력 튜닝을 사용하고 ArmPiScene을 첫 번째 활성 빌드 씬으로 지정한다. 현재 목록에는 이 씬만 있다. 씬 파일이 없으면 Git 또는 백업에서 복구한다. 제거된 SampleScene을 복사해 만드는 fallback은 없다.
4. ArmPiScene을 열고 Play한다. 시작만으로 검색·소켓·영상·운동을 실행하지 않는다. 도구는 ArmPi 씬을 재구성하므로 직접 편집한 씬은 먼저 저장/백업한다.

같은 프로젝트의 Editor를 동시에 실행하지 않는다. 열린 Editor는 메뉴/Test Runner를 사용하거나 정상 저장·종료 후 CLI를 사용한다. macOS 생성 예:

```bash
UNITY_EDITOR='/Applications/Unity/Hub/Editor/6000.0.62f1/Unity.app/Contents/MacOS/Unity'
mkdir -p TestResults
"$UNITY_EDITOR" -batchmode -nographics -projectPath "$PWD/My project" \
  -executeMethod BuildArmPiModel.Run -quit -logFile "$PWD/TestResults/armpi_model_build.log"
"$UNITY_EDITOR" -batchmode -nographics -projectPath "$PWD/My project" \
  -executeMethod ConfigureArmPi.Run -quit -logFile "$PWD/TestResults/armpi_scene_build.log"
```

## 로컬 mock

현재 .local backend 작업본에는 변경이 이미 적용되어 있다. 패치를 다시 적용하지 않는다. 재현은 기준 commit의 별도 깨끗한 checkout에서 [armpi_joint_v1.patch](../../patches/armpi_joint_v1.patch)를 git apply --check 후 적용한다. 원본/사용자 변경을 reset하지 않는다.

실물 대신 loopback Python reference mock을 실행한다.

```bash
python3 .local/ArmPro_Cpp_ROS2/protocol_v3/mock_robot.py \
  --bind 127.0.0.1 --port 15001 --discovery-port 15002 \
  --rosbridge-port 15090 --camera-port 0
```

Play 전에 **ArmPiRobotController.rosbridgePort=15090**으로 설정한다(기본9090). IP127.0.0.1, UDP15001로 CONNECT한다. mock 검색을 쓸 때만 ArmPiDiscovery.discoveryPort도15002로 맞춘다. 카메라를 껐으므로 NO CAMERA가 정상이다. 종료는 mock 터미널 Ctrl+C다.

외부 backend 기본 제어/검색 포트는5001/5002다. SEARCH ROBOTS → 선택 → USE 또는 IPv4/port → CONNECT로 명시적으로 연결한다. v2 PuppyPi와 v3 ArmPi는 같은 포트여도 호환되지 않는다. BallGripInput.editorPreview가 켜져 있으면 loopback 외 주소를 차단한다. 장비 접속/동작은 별도 승인된 대상에서만 진행한다.

## Quest 빌드

Android를 **File > Build Profiles**에서 활성화한 뒤 **ArmPi > Build Quest development APK**를 사용한다. 출력은 `.local/quest/ArmProQuest.apk`이며 현재 활성 빌드 씬은 ArmPiScene이다. 제품명은 **ArmPro MR Controller**, application identifier는 `com.inrjin.armpromr`다. 기존 `com.inrjin.puppypimr` 앱을 보존하도록 별도 package로 설치했다.

2026-11-05 Unity **6000.0.62f1**에서 ARM64/IL2CPP development APK 빌드에 성공했다. 이번 APK의 min SDK는32, target SDK는36이며 Quest 3(API34)에 설치했다. `am start -W` 결과는 **Status ok / COLD / 358ms**다. 파일 크기·SHA256·증거 경로는 [VALIDATION.md](VALIDATION.md)를 따른다.

앱 프로세스 유지, XR FOCUSED·TrackingAcquired, 패스스루 layer RESUMED와 양손 데이터 연결을 로그에서 확인했다. 캡처에는 패스스루와 손 윤곽이 보인다. 수집 로그에 Unity 예외·충돌은 없으며 시작 중 boundary 조회/손 데이터 remap 경고는 별도로 기록했다. 수정판 캡처에서는 설정 패널·모델 표시와 청록색 테두리 정렬을 확인했다. 실제 착용 시 정렬·버튼·손/컨트롤러 잡기, ROS·실물 로봇 동작은 검증 대기다. 빌드 씬은 `networkEnabled=false`와 빈 로봇 주소를 유지한다.

**초기 자세 복귀 UI·JOINT DIRECT 진단 추가판은2026-11-10 APK 빌드·서명 검증, 2026-11-12 Quest 3 업데이트 설치·기동을 완료**했다(Status ok / COLD / 351ms). 위11월5일 설치 기록은 이전 빌드의 결과다. 헤드셋 내 조작·실물 복귀·관절 지원은 확인 대기이며, 최신 결과와 APK 증거는 [VALIDATION.md](VALIDATION.md)를 따른다.

이전 TCP·그리퍼 표시 유지·수동 재시도 추가판은2026-11-12 빌드·서명 검증 후 같은 Quest 3에 업데이트했다(Status ok / COLD / 316ms). 이전351ms 기동은 위 Home/관절 진단 빌드의 기록이다.

현재 최신판은 로봇 `4ab02ad`의 nearest 정책에 맞췄다. core345개·EditMode614개·PlayMode26개 통과 후 같은 Quest 3에 설치·기동했다(Status ok / COLD / 341ms). 실제 조작·집기는 확인 대기이며 APK·실행 근거는 [VALIDATION.md](VALIDATION.md)를 따른다.

## 주행·팔 모드

차체·팔 중립 ACK를 기다린 뒤 **StickGrip 중앙 손잡이**를 놓았다가 새로 잡아 전후/회전 주행한다. 기존 2축 입력과 최대 기울기40°를 유지하며, 기본 deadzone은5°다. 횡이동은 명령 계층에 있지만 현재 콘솔은 strafe=0이다. 가상 wheel 회전은 명령 기반 추정이며 odometry가 아니다.

콘솔 전체를 옮길 때는 청록색 **MOVE CONSOLE** 양쪽 막대를 손 또는 컨트롤러로 잡는다. 중앙 주행 손잡이와 별도 배치용 대상이다. 콘솔 앞뒤 모양을 180° 바로잡고, 소환한 시야 기준으로 앞으로 밀면 전진·몸 쪽으로 당기면 후진하도록 입력을 맞춘다.

오른손의 Quest 시스템 재소환 제스처 또는 오른쪽 컨트롤러 **A**로 작업 공간을 다시 배치한다. 시스템 재소환은 갱신된 머리 추적이 안정된 뒤 적용한다. 고개 기울기와 무관하게 수평 시야 방향을 사용하며 콘솔은 앞30cm·아래45cm, 모델 바닥은 앞45cm·왼쪽30cm·아래48cm에 둔다. 설정 패널은 앞60cm·오른쪽40cm·위5cm에 두고 선택한 크기를 유지한다. 초기 패널 크기는65%다. 첫 실행도 유효한 머리 추적을 기다려 같은 위치에 놓는다. 이동·소환 뒤에는 놓기 → 중립 ACK → 새 grab으로 다시 시작한다.

로봇 모델 전체 위치는 바닥 양쪽의 **MOVE ROBOT DISPLAY** 손잡이로 옮긴다. 연결 전에도 손/컨트롤러로 사용할 수 있고 회전·확대 없이 위치만 이동한다. 실제 로봇 이동 명령이나 관절 좌표 변경은 발생하지 않는다. 모델 배치 중에는 주행·팔 입력이 중립 처리되며 HOME·모드 전환·개폐 조작을 먼저 놓아야 한다.

Inspector의 `BallGripInput`·`BallGripJointDriver`는 StickGrip의 공통 2축 입력 구현이다. `BallGripMath`, `PuppyPiCockpitPlacement`, `PuppyPiCameraStream`, `PuppyPiFloatingScreen`, `MjpegFrameParser`까지 공용 클래스 7개와 해당 `.meta`, `PuppyPi` namespace/assembly 이름은 직렬화·참조 호환성을 위해 유지한다. 원래 StickGrip 메시와 루트 배율2를 유지하며 씬 재구성은 기존 입력 튜닝을 기본값으로 초기화하지 않는다.

- **CARTESIAN / TCP**: 신선한 status/joint_states와 팔 중립 확인 후 TCP 손잡이를 손/컨트롤러로 잡는다. 기본 씬의 `RobotNearest`는 서버가 보고한 `arm_current`를 기준으로 상대 XYZ+pitch 원요청을 보내고, 최신 로봇이 가능한 위치·각도로 보정한다. 독립 yaw/roll은 보내지 않는다.
- **JOINT DIRECT**: control status와 bridge state의 신선한 arm_joint_command_v1 선언이 모두 있어야 선택한다. Q1…Q4 중 하나를 잡아 해당 축으로 회전한다. parent frame/quaternion twist로 선택 관절만 바꾸고 arm_joint_command를 보낸다. FK→IK 우회나 joint_debug를 쓰지 않는다.
- **OPEN GRIPPER / CLOSE GRIPPER**: 현재 모드의 유효한 입력을 잡고 무장된 동안 별도로0/1을 지정한다. 잡기 자체가 그리퍼를 닫지 않는다. 두 모드 모두 q1…q4+gripper이며 joint5는 설정 고정값을 유지하는 임시 개발 조건이다.

모드 전환은 놓기 → 이전 중립 요청 → 새 타입 중립·idle ACK → 현재 보고 자세 동기화 → 새 grab 순서다. trial 중에는 조건 변경을 거부한다. target preview와 reported model은 다른 상태/오브젝트다.

### JOINT DIRECT가 회색일 때

모드 버튼 아래에 실제 비활성 사유를 표시한다. rosbridge 미연결, robot status 미수신/오래됨, 로봇 schema 불일치 또는 미지원, bridge capability 미수신/오래됨/불일치를 구분한다. 초기 자세 복귀·배치·trial 진행 또는 팔 입력을 잡고 있는 동안의 전환 제한도 표시한다.

활성화에는 `/armpi/status`의 control 선언과 `/armpi_vr_bridge/state`의 bridge 선언 **둘 다** 현재 연결에서 신선해야 하며, `supports_joint_control=true`와 `joint_command_schema="arm_joint_command_v1"`이 일치해야 한다. 회색 사유에 따라 연결·실행 중인 로봇 버전·설정을 확인한다. 미지원 서버를 Unity에서 강제로 활성화하거나 joint_debug로 우회하지 않는다. 이번 확인에서는 사용자 설명상 로봇 전원이 꺼져 있어 실제 서버의 지원 여부는 검증하지 않았다.

### 분리된 집게 조작부로 개폐

TCP/Joint 모드 모두 팔 끝과 분리된 **GRIPPER CONTROL**의 왼쪽 또는 오른쪽 손잡이를 한 손/컨트롤러로 잡는다. 바깥쪽으로 끌면 열리고 안쪽으로 모으면 닫힌다. 조작부는 모델 옆에 고정되며 TCP를 움직여도 따라오지 않는다. 모델 전체를 옮기면 함께 이동한다. 두 손잡이는 같은 개폐값으로 대칭 표시되고 잡는 순간의 개폐량에서 상대적으로 시작한다.

직접 개폐 중에는 잡는 순간의 TCP+pitch 또는 관절 목표를 유지한다. 중앙 TCP/Q 손잡이·반대쪽 턱을 추가로 잡아도 제어권이 넘어가지 않으며 panel 개폐 버튼도 잠긴다. 반대로 중앙/Q 손잡이를 잡고 있으면 직접 개폐를 시작하지 않는다. **놓기 → 중립 ACK → 다른 손잡이를 새로 잡기**로 작업을 바꾼다. 추적·상태가 복구돼도 계속 잡고 있던 입력을 자동 재개하지 않는다.

턱 표시는 개폐 명령을 조작하는 가상 목표이며 실제 mm 간격을 의미하지 않는다. 입력 gain은 배율을 한 번 제거한 model-local 변위에서 연속 deadzone1mm를 뺀 뒤 40mm당 개폐값1이다. 실제 CAD 그리퍼는 기존 미보정 표시를 유지한다. 기본 `RobotNearest`는 서버의 현재 Cartesian 자세·개폐값을 캡처하고 개폐값만 바꾼다. 복제된 IK 분기·servo75/450·손목0 설정으로 개폐를 먼저 거부하지 않는다. `LocalValidated`와 Joint 모드는 기존 분기·고정 손목 검증을 유지한다.

추적 confidence/pose 상실, stale 상태/joints/capability, 모델 제어 frame/배율 변경, UI 이동, timeout/로봇 수신기 거부는 팔을 중립으로 전환한다. 복구된 held input을 자동 재무장하지 않는다. 놓고 신선한 중립 ACK를 받은 뒤 다시 잡는다. 프레임 지연 뒤 과거 목표를 몰아 보내지 않는다.

### 경계에서 잡기를 유지하는 조작

아래 로컬 경계·제한 재시도 절차는 `LocalValidated` TCP 및 Joint 모드에 해당한다. 기본 `RobotNearest`의 동작은 다음 절을 따른다.

로컬 작업 공간·관절·손목 각도 또는 도달 한계에 닿으면 **주황색**으로 표시하고, 마지막 유효 목표에서 가능한 경계까지만 움직인다. 손잡이를 놓지 않고 손을 가능한 방향으로 조금 되돌리면 이어서 조작한다. 경계 밖으로 밀었던 양은 누적하지 않는다. TCP 목표·관절·그리퍼는 계속 검증된 값만 전송한다.

**추적/통신 상실, 좌표계·배율 변경, 정지·fault, 로봇 수신기의 거부 응답 또는 ArmIkBlocked**는 계속 중립 처리하고 놓기 → 새 중립 ACK → 새 grab을 요구한다. 주황색 경계 처리로 이런 상태를 자동 해제하지 않는다. 허용 범위나 물리 보정값은 확대하지 않았다.

### 조작부 표시와 IK 차단 뒤 재시도

현재 자세가 workspace/IK/FK 검증을 통과하지 못해도 유한한 피드백으로 TCP와 옆 **GRIPPER CONTROL**을 표시한다. 피드백이 잠시 없으면 마지막 표시를 유지한다. 표시가 남아 있어도 입력 허용 조건을 충족하기 전에는 잡을 수 없으며, 유효한 표시 frame·배율이 없으면 숨긴다.

**IK 차단** 뒤에는 모든 팔 손잡이를 놓고 중립 ACK와 이후의 신선한 정지 상태·관절값을 기다린다. 현재 자세가 기존 범위·IK/FK·관절 branch·고정 손목 설정을 통과하면 새 잡기로 다른 방향을 조금 시도할 수 있다. 전체 초기 자세 복귀를 자동으로 요청하지 않는다.

재시도는 첫 변경 목표를 TCP 최대5mm/pitch0.03rad/그리퍼0.05, Joint 최대1.99°/그리퍼0.049로 제한하고 고정한다. 정확한 active ACK 뒤 새 status·joint 수신과 IK 차단 해제를1초 안에 확인하면 현재 손 자세로 입력을 다시 맞춰 조작을 잇는다. 그 전의 추가 손 움직임이나 panel 개폐는 목표에 누적되지 않는다. 거부·timeout·새 오류·추적/통신 손실은 중립으로 멈추며 자동 재시도하지 않는다. 현재 자세 자체가 유효하지 않거나 팔이 미초기화 상태라면 **RETURN ARM TO START** 등 명시적 복구가 여전히 필요하다.

작업 범위·IK/FK 검사는 로봇 좌표와 기구 제약이다. 이 저장소의 로컬 backend에는 주변 벽·바닥 접촉을 감지하는 정지 루프가 없으며, 실제 펌웨어의 충돌 보호를 전제로 제한을 제거하지 않는다.

### 최신 로봇 nearest 정책과 MR 역할

기준은 [`4ab02ad`](https://github.com/Ksyear/ArmPro_Cpp_ROS2/commit/4ab02adc9cc35542f6b8532dd98c85d92129b36c), `feat/arm-target-nearest-logind`의2026-11-12 변경이다. `main`과 다른 최신 브랜치다. 작업 범위 숫자를 확대하는 변경이 아니라, 닿지 않는 요청을 상자 면 → 가까운 pitch → 이전 목표 쪽 위치로 보정하는 정책이다. 기존 `.local/ArmPro_Cpp_ROS2`와 관절 확장 패치는 비교용으로 보존했으며 이 버전으로 덮어쓰거나 실물에 배포하지 않았다.

기본 씬과 **Configure ArmPi cockpit scene**은 `RobotNearest`를 선택한다. 새 잡기는 신선한 `arm_current`와 정지·중립 상태를 요구한다. MR은 상대 위치·각도 요청을 보내고 로봇이 자신의 profile과 `arm.nearest.*` 설정으로 보정한다. 복제된 workspace·고정 pitch IK·관절 범위로 원요청을 잘라내지 않는다. 개폐값도 `arm_current.gripper`에서 시작한다. `ArmIkBlocked`는 이 모드에서 주황색 진단이며, 이를 이유로 손잡이를 강제 해제하거나5mm/1초 복구 probe를 요구하지 않는다. 실제 fault·정지·미초기화·수신기 거부·ACK/상태 timeout·추적/좌표계 상실은 계속 중립 처리한다.

첫 active ACK까지 현재 자세 목표를 고정해 로봇의 보정 기준 목표를 확보한다. ACK 뒤 현재 손 자세로 매핑을 다시 맞추므로 준비 중 손 이동·개폐가 나중에 몰아서 반영되지 않는다. 이는 초기 자세 복귀나 물리 도착 대기가 아니며, 기존 ACK timeout을 따른다.

`RequestedTarget`은 송신 요청, `PredictedTarget`/TCP 미리보기는 복제된 기구학의 참고 계산, `RobotTarget`은 로봇이 보고한 목표다. 미리보기가 실패하거나 다르더라도 원요청을 대체하지 않는다. ACK는 요청 수락이며 적용된 자세·물리 도착 확인이 아니다. 서버 보고에 명령별 대응 ID가 없으므로 마지막 요청과 같은 순간의 목표라고 단정하지 않는다. 그리퍼 조작 중에는 캡처한 서버 자세를 유지하고 개폐값만 바꾼다. 크게 범위 밖으로 끌었으면 놓고 다시 잡아 서버 현재 자세에서 기준을 다시 잡을 수 있다.

이 정책은 최신 `nearest` 로봇을 전제로 한다. 구 `reject` 서버는 요청을 거부할 수 있으며 MR이 이를 자동 우회하거나 서버 설정을 바꾸지 않는다. Joint 모드는 기존 capability 검증을 유지한다.

## 정지·표시·보정 상태

| UI | 동작 |
|---|---|
| STOP / 오른쪽 B | UDP estop 즉시 요청·확인까지 재시도. rosbridge 연결 시 서비스 latch도 요청 |
| CLEAR UDP / 왼쪽 Y | 입력을 놓고 stop ACK를 확인한 뒤 UDP latch 해제 |
| RESET ROBOT | 신선한 상태/해제 조건에서 서비스 latch 해제. fault는 남을 수 있음 |
| RETURN ARM TO START | 팔 조작 영역에서 로봇 설정의 초기 자세 복귀를 요청. 팔과 집게가 함께 복귀하며 대기·이동 상태 표시 |
| OPEN CAMERA WINDOW | 기존 독립 영상 창. rim 이동/양손 확대 중 운동 입력 차단 |

### 로봇 초기 자세로 복귀

1. 주행·팔·집게·모델/패널 이동 손잡이를 모두 놓고, rosbridge 연결과 로봇이 이동·조종 중이 아니며 fault/비상정지가 없는 신선한 상태를 확인한다.
2. 팔 조작 영역의 **RETURN ARM TO START**를 누른다. 기존 `/armpi/arm/home` Trigger 서비스를 한 번 호출하며, 목표는 실행 중인 로봇의 `arm.home_servo_values`와 `arm.home_duration_ms`다. Unity에서 임의의 관절 0도나 고정 TCP 좌표를 보내지 않는다. 집게도 로봇에 설정된 초기값으로 돌아간다.
3. 요청 대기·이동 중에는 **RETURNING...**으로 표시하고 중복 요청과 운동 입력을 차단한다. 서비스 응답 뒤 새 상태를 관찰해 로봇이 idle을 보고했는지 표시한다. 매우 짧은 이동에서는 `homing` 상태를 보지 못할 수 있다. 서비스 수락·idle 보고 모두 물리 도착 확인은 아니다.
4. timeout·연결 단절·거부는 실행 미확인/거부 사유를 표시하며 자동 재시도하지 않는다. 상태와 실제 로봇을 확인한 뒤 필요할 때 새로 요청한다. 조작 재개는 **놓기 → 새 중립 ACK → 새 grab** 순서다.

이 초기 자세 서비스는 UDP 제어 세션과 별개인 rosbridge 경로다. 신선하고 호출 가능한 상태가 있으면 **UDP 중립 ACK·팔 초기화 완료·Joint capability 없이도** 미초기화 팔 복구 등에 요청할 수 있다. 비상정지 해제인 RESET ROBOT과는 다른 동작이며, 미연결 상태에서 로컬 모델만 초기 자세로 옮기는 버튼도 아니다. 이번에는 로봇이 꺼져 있어 서비스의 실기 동작은 확인하지 않았다.

STOP이 UDP/service latch를 모두 걸었으면 RESET ROBOT과 CLEAR UDP가 각각 필요할 수 있다. clear/reset 뒤 중립과 새 잡기가 필요하다. ACK/서비스 응답은 물리 도착/정지 확인이 아니다. 확장 backend는 timed home/debug에도 토크 유지 STOP과 위치 재동기화를 적용한다. STOP 실패는 fault, 위치 읽기 불완전은 미초기화로 처리하고 자동 home을 하지 않는다. 실물 STOP/직렬 지연은 검증 대기다.

ArmIkBlocked는 Cartesian 중간 IK 또는 joint 경로/FK envelope 차단을 뜻한다. 입력을 멈추고 놓은 뒤 원인 확인·필요 시 명시적 home으로 복구한다. flag 해제·새 중립·새 grab 전에는 재개하지 않는다. envelope만으로 CAD 자기충돌/실물 충돌을 보장하지 않는다.

Commanded/Measured/Unknown과 수신 age를 확인한다. JointState stamp를 서보 측정 시각으로 해석하지 않는다. 정상 외형 표시나 ACK가 실제 추종 정확도 증거는 아니다.

공식 차체/FPV 원본 전체를 유지하며 mount·차체 front는 CAD/제조사 조립 참고의 **PROVISIONAL**이다. 실물 구멍 정렬·전방·센서 보정 완료값이 아니다. ArmMountCalibration.visualGripperMappingEnabled는 기본false다. backend servo75/450과 URDF jaw 개구를 잇는 검증된 pulse→gap 곡선이 없어 개폐 외형을 보정 완료처럼 표시하지 않는다. 모터0…1과 보고 r_joint rad 변환은 유지하지만 jaw 시각은 기본 자세를 유지할 수 있다. [MODEL_ASSEMBLY.md](MODEL_ASSEMBLY.md), [PHYSICAL_ASSEMBLY_REFERENCE.md](PHYSICAL_ASSEMBLY_REFERENCE.md), [DECISIONS.md](DECISIONS.md)를 확인한다.

## trial UI·로그

1. 모드를 선택하고 입력을 놓은 상태에서 팔 중립 ACK를 확인한다.
2. **BEGIN TRIAL**: condition은 Cartesian/Joint, trial 번호는 증가하며 task는 controller.trialTask다.
3. 연구자가 **MARK SUCCESS / MARK FAILURE**로 결과를 기록한다. 자동 물리 성공 판정은 없다.
4. **END TRIAL** 후 다른 모드를 선택한다.

자동 기록은 없다. Application.persistentDataPath/ArmPiLogs/*.jsonl에 schema_version1로 조건/task/trial/mode, UTC/단조 시각, raw 송신·sequence·채널, ACK/reason/RTT, grab/추적·손/컨트롤러 world pose, 선택 관절·preview, timeout/freshness/fault/IK를 기록한다.

`arm_input_dof`는 `none`/`tcp`/`joint`/`gripper`로 현재 팔 입력 소유권을 기록한다. 직접 개폐도 기존 condition/target/log 필드를 사용하며 팔 자세를 실측 고정했다고 주장하지 않는다.

target은 마지막 수락 Cartesian [x,y,z,pitch,gripper], target_q는 마지막 수락 joint [q1,q2,q3,q4,gripper]이며 preview와 구분한다. reported_q는 q1…q5,r_joint rad다. 보고 q의 FK로 계산한 reported TCP도 같은 position_source를 보존한 **파생값**이며 직접 측정된 말단 위치가 아니다. 발행시각·수신 age·측정 age 미상을 구분하고 RTT/2를 실측 단방향 지연으로 사용하지 않는다.

## 검증

저장소 루트에서:

```bash
python3 tools/armpi_core_tests/run.py
python3 -m unittest discover -s tools/assets/tests -v
python3 .local/ArmPro_Cpp_ROS2/scripts/test_joint_extension.py --no-network
python3 .local/ArmPro_Cpp_ROS2/scripts/test_joint_extension.py
python3 -m unittest discover -s .local/ArmPro_Cpp_ROS2/protocol_v3 -p test_joint_extension.py -v
python3 .local/ArmPro_Cpp_ROS2/scripts/test_joint_mock.py \
  --json-report "$PWD/TestResults/armpi_backend/python_conformance.json"
```

포터블 C++은 실제 parser/session/UdpServer/arm·chassis controller/mock servo·wheel을 사용하고 네트워크는 loopback 임시 포트만 사용한다. Python mock 규격시험은 별도 reference 구현이다. tools/armpi_core_tests는 캐시의 실제 NUnit을 사용하는 C#9/.NET10 검사다. 결과/실행 범위와 정리 전·후 실행 시점은 [VALIDATION.md](VALIDATION.md), `TestResults/armpi_core/`, `TestResults/armpi_backend/`를 확인한다. 제거한 PuppyPi v2 수신기·검색·validator 명령은 현재 실행 절차에 포함하지 않는다.

Unity Test Runner의 EditMode/PlayMode도 실행한다. CLI 예:

```bash
"$UNITY_EDITOR" -batchmode -nographics -projectPath "$PWD/My project" \
  -runTests -testPlatform EditMode \
  -testResults "$PWD/TestResults/armpi_editmode.xml" -logFile "$PWD/TestResults/armpi_editmode.log"
```

실제 Unity→Python mock PlayMode 왕복은 앞의 mock 실행 후 다음처럼 명시적으로 활성화한다. 환경변수 없으면 해당 시험은 skip하며 주소는127.0.0.1로 고정이다.

```bash
ARMPI_MOCK_CONTROL_PORT=15001 ARMPI_MOCK_ROSBRIDGE_PORT=15090 \
  "$UNITY_EDITOR" -batchmode -nographics -projectPath "$PWD/My project" \
  -runTests -testPlatform PlayMode -testFilter PuppyPi.Tests.ArmPiMockRoundtripTests \
  -testResults "$PWD/TestResults/armpi_mock_roundtrip.xml" -logFile "$PWD/TestResults/armpi_mock_roundtrip.log"
```

ROS2 Humble 환경이 있을 때만 확장 backend 메시지 생성·전체 node 빌드와 ros2 launch armpi_bringup armpi_mock.launch.py를 별도로 검증한다. 현재 macOS에는 ROS/colcon이 없고 Docker daemon socket도 없다. 포터블 코어/Editor 시험, Quest 설치·기동, ROS 그래프·헤드셋 내 상호작용·실물 동작의 검증 범위를 구분한다. real launch는 home_on_start로 팔을 움직일 수 있으므로 로컬 mock 실행과 구분한다.
