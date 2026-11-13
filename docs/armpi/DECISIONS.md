# ArmPi 통합 결정 기록

## 현재 작업 범위와 정리 정책

현재 프로젝트는 **ArmPro MR Controller**다. 기존 PuppyPi 프로젝트의 일치하는 Unity HEAD `9fe6797…`에서 출발했고 기존 Git 원격·추적 연결을 해제했다. 이후 모델 조립·정식 joint 통합 지시로 로컬 backend 변경까지 허용했다. 현재 작업본은 `.local/ArmPro_Cpp_ROS2`, 기준 commit `942a6feddd10eeabee421048f3e411d14b81d9a4`, 브랜치 `armpi-vr-joint-integration`이다. 원본 참고 checkout·실물·외부 원격은 변경하지 않았으며 push/merge·장비 배포·모터 동작은 수행하지 않았다.

사용자가 현재 ArmPro에 필요 없는 복제 잔여물의 정리를 승인했다. 소스 백업을 검증한 뒤 SampleScene·BallGrip 루트·PuppyPi v2 송신/지도/동작/수신기·옛 문서/도구와 오래된 산출물을 제거했다. `AGENTS.md`도 별도 사용자 승인에 따라 현재 프로젝트 기준으로 갱신했다. 복구 위치·파일 해시·삭제 범위는 [CLEANUP.md](CLEANUP.md)에 기록한다. 백업의 과거 절차를 현재 실행 지침으로 재사용하지 않는다.

현재 ArmPi 런타임·씬·공식 원본·변환 캐시·backend 작업본·joint 패치·검증 증거와 오프라인 Unity 환경은 보존한다. 공용 클래스 7개(`BallGripInput`, `BallGripJointDriver`, `BallGripMath`, `PuppyPiCockpitPlacement`, `PuppyPiCameraStream`, `PuppyPiFloatingScreen`, `MjpegFrameParser`)와 `.meta`, `PuppyPi` namespace/assembly 이름은 실제 사용과 직렬화 호환성을 위해 유지한다.

## 씬·주행·빌드

- 기본 콘솔은 **Console_StickGrip**이다. 원래 Base/Body/Head 메시·배율2·제작 프레임을 유지하며, 스프링 중심 복귀형 2축 `ConfigurableJoint`로 전후/회전을 조작한다. 기본 최대 기울기40°·deadzone5°이며 strafe는0이다.
- 손 추적과 컨트롤러가 같은 손잡이를 사용한다. 별도 MOVE CONSOLE 막대와 Quest 시스템 재소환/오른쪽 A로 배치한다. 시스템 재소환 후 유효한 머리 추적을 기다리고 수평 시야 기준으로 콘솔·모델·패널을 함께 배치한다. 콘솔 제작 기울기·배율은 유지하며 정면은180° 보정하고 입력은 시야 기준 전후/좌우를 보존한다.
- 유효한 현재 빌드 씬은 **ArmPiScene** 하나다. **ArmPi > Configure ArmPi cockpit scene**은 저장소의 기존 씬과 현재 튜닝을 재사용한다. SampleScene 복사 fallback이나 튜닝 기본값 초기화를 하지 않는다.
- **ArmPi > Build Quest development APK**의 출력은 `.local/quest/ArmProQuest.apk`다. 기존 Android application identifier는 설치 호환성을 위해 유지한다. 정리 작업에서는 APK 빌드·기기 설치를 하지 않았다.

## 팔 자유도·모드·입력 소유권

Cartesian은 XYZ+pitch, Joint Direct는 정식 `arm_joint_command_v1`으로 q1…q4를 직접 조작한다. 두 모드는 같은 gripper0…1과 고정 joint5를 사용하는 **임시 개발 조건**이다. 독립 wrist roll과 추가 주행축을 최종 연구 조건으로 확정하지 않았다. Joint 모드는 control과 bridge 양쪽의 신선하고 일치하는 capability를 요구한다. FK는 검증·표시에 사용하며 joint 명령을 FK→IK로 우회하지 않는다.

중앙 TCP·Q 관절 손잡이·분리된 GRIPPER CONTROL 중 하나만 팔 입력을 소유한다. 개폐 조작부는 팔 끝 대신 모델 옆 고정 프레임에 두어 TCP 잡기와의 선택 간섭을 줄인다. 바깥으로 끌면 열리고 안쪽으로 끌면 닫힌다. 잡는 순간의 TCP+pitch 또는 q1…q4와 개폐값을 캡처하며, 손 회전·직교 이동·다른 손의 Select가 팔 목표나 제어권을 바꾸지 않는다. 직접 개폐 중 panel 개폐 버튼도 잠긴다.

MOVE ROBOT DISPLAY는 reported/target 모델의 공통 표시 루트를 위치만 이동한다. 물리 로봇이나 backend 목표를 옮기는 기능이 아니다. 배치·추적 상실·시스템 재소환 시 기존 입력을 무효화하고 중립 ACK 뒤 새 잡기를 요구한다.

집게 입력은 고정 모델 좌표계에서 표시 배율을 한 번 제거한다. 상대 기준으로 grab 점프를 막고, signed deadzone1mm를 뺀 변위40mm당 개폐값1로 계산한다. 이는 가상 UI gain이며 물리 jaw 간격이 아니다. Cartesian의 보고 관절과 IK 분기가 다르거나 양 모드의 보고 joint5가 설정된 고정 wrist와 다르면 직접 개폐를 거부한다. 기본 wrist0rad는 backend servo500과 대응한다.

동작 전환은 **놓기 → 이전 중립 요청 → 새 타입 idle/중립 ACK → 신선한 보고 자세 → 새 grab** 순서다. 추적·상태·capability·연결·제어 frame·배율 상실, UI 이동, timeout·거부는 중립과 재잡기를 요구한다. held input은 복구만으로 재무장하지 않는다. trial 중 조건 변경은 거부하며 성공/실패는 연구자가 명시적으로 기록한다.

## 공식 조립·그리퍼 근거와 한계

사용자는 실물 기준을 우선하고 제조사 자료를 직접 조사하도록 요청했다. 공식 Pro 조립 Step7은 **완전한 FPV 베이스 유지**, Step1은 M4×8 기둥을 확인한다. 보고 모델은 공식 원본 전체를 유지하고, 목표 미리보기만 고정 베이스 renderer를 숨긴다. CAD에서 구한 장착 기준·차체 front는 구멍 정렬과 실제 모터 전방을 검증한 실측 보정값이 아니다. [PHYSICAL_ASSEMBLY_REFERENCE.md](PHYSICAL_ASSEMBLY_REFERENCE.md)를 따른다.

공식 FPV 도면의 최대 개구55mm는 확인했다. 그러나 공식 controller init700과 backend 영점500, 과제별 pulse 예시와 URDF 범위가 일치하지 않아 pulse→gap 곡선을 확정할 수 없다. backend75/450을 유지하고 `visualGripperMappingEnabled=false`로 둔다. 후보 -1.4/0rad는 채택한 보정이 아니며 메시를 늘려55mm에 맞추지 않는다. [GRIPPER_REFERENCE_RESEARCH.md](GRIPPER_REFERENCE_RESEARCH.md)에 확인 사실과 미확인 항목을 구분한다.

## 검증·후속 경계

실행은 [RUNBOOK.md](RUNBOOK.md), 정리 전·후 시험 결과는 [VALIDATION.md](VALIDATION.md)를 따른다. ACK·목표 표시·commanded telemetry·가상 wheel 회전은 실물 도착/정지·추종 정확도·odometry 증거가 아니다. 소프트웨어 envelope는 CAD 자기충돌이나 실제 충돌을 보장하지 않는다.

현재 소프트웨어/mock 작업과 실물 Pi·ROS 전체 graph·Quest 기기 검증을 구분한다. 실제 접속·배포·모터 동작, 새 ROS 환경 설치, 추가 연구 자유도·실험 과제는 해당 단계의 범위를 확인한 뒤 진행한다. 이미 승인된 로컬 구현·정리를 다시 승인받을 필요는 없다.
