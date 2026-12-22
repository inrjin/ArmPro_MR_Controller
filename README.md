# ArmPro MR Controller

한국어 | [日本語](README.ja.md)

ArmPi Pro를 Quest에서 조작하는 Unity 프로젝트다. 기본 콘솔은 StickGrip이며 손 추적과 컨트롤러를 모두 지원한다.

## 시작

1. Unity Hub에 **`My project/`**를 추가하고 **Unity 6000.0.62f1**로 연다.
2. **`Assets/Scenes/ArmPiScene.unity`**를 열고 Play한다.
3. 로봇 또는 로컬 mock에 명시적으로 연결한다. Play만으로 네트워크나 모터를 시작하지 않는다.

실행·mock·입력·정지·로그 절차는 [실행 안내](docs/armpi/RUNBOOK.md), 실제 시험 결과와 미검증 항목은 [검증 기록](docs/armpi/VALIDATION.md)을 따른다.

## 주요 기능

- StickGrip 전후/회전 주행, 독립 콘솔 이동과 손 제스처/컨트롤러 재소환
- 관절 직접 조작과 TCP 위치·pitch 조작
- 모델 옆의 독립 GRIPPER CONTROL을 잡아 개폐: 팔 목표와 입력 소유권 유지
- 모델 바닥 MOVE ROBOT DISPLAY 손잡이로 가상 로봇 전체 위치 조절
- 기본 TCP 조작은 최신 로봇의 `nearest` 정책 사용: 위치·각도 원요청 전송, 로봇에서 가능한 자세로 보정
- 기존 로컬 검증 TCP·관절 모드의 경계 클램프와 새 잡기 복구 지원
- 자세·피드백 문제에도 마지막 유한 TCP/그리퍼 표시 유지, IK 차단 뒤 중립·새 잡기로 작은 목표 재시도
- 팔 조작 영역의 **RETURN ARM TO START**: 로봇에 설정된 초기 자세로 팔과 집게 복귀
- capability·상태 freshness, 중립 ACK·새 grab, 비상정지·재연결
- **JOINT DIRECT**가 회색일 때 연결·상태·로봇/bridge 지원 선언 등 실제 비활성 사유 표시
- MJPEG 영상, 상태 대시보드, 실험자 trial/outcome JSONL 기록

현재 q1…q4+gripper/joint5 고정은 개발 설정이다. 가상 목표 집게와 실제 그리퍼 간격 보정, Quest 설치·기동과 헤드셋 내 조작·실물·ROS 검증을 구분한다.

기본 씬은 로봇 최신 `4ab02ad`의 `nearest` 처리에 맞춘다. MR의 복제된 IK·관절 범위·그리퍼 servo 끝값으로 TCP 요청을 먼저 거부하지 않는다. 새 잡기는 로봇의 신선한 `arm_current`에서 시작하고, 원요청·로컬 예상 위치·로봇 보고 목표를 구분한다. 로컬 예상 계산이 실패해도 요청은 유지하며, 최종 보정은 로봇 설정이 결정한다. 이전 `reject` 서버와의 비교용 `LocalValidated` 모드는 남겨 둔다.

초기 자세 복귀는 기존 rosbridge `/armpi/arm/home` 서비스를 사용한다. 모든 조작을 놓고 로봇이 이동·조종 중이 아닌 신선한 상태에서 요청하며, 요청 중복을 차단하고 이동 상태를 표시한다. idle 보고는 물리 도착 확인이 아니며 timeout·연결 단절 시 자동 재시도하지 않는다. 이후 놓기 → 새 중립 ACK → 새 grab으로 조작을 재개한다. 이 서비스에는 UDP ACK·팔 초기화 완료·Joint capability가 별도 선행 조건이 아니다.

JOINT DIRECT는 control과 bridge 양쪽의 신선하고 일치하는 `arm_joint_command_v1` 지원 선언이 필요하다. 이 조건을 Unity에서 우회하지 않는다. 실물 서버 지원과 복귀 동작은 별도 검증 대상이다. 자세한 사용 조건은 [실행 안내](docs/armpi/RUNBOOK.md)를 따른다.

## 구성

| 경로 | 역할 |
|---|---|
| `My project/Assets/PuppyPi/ArmPi/` | ArmPi 런타임·모델·prefab·보정 설정 |
| `My project/Assets/PuppyPi/`의 공용 코드 | 실제 사용 중인 grab 입력·배치·영상 처리 |
| `My project/Assets/PuppyPi/Tests/` | 현재 기능의 EditMode/PlayMode 시험 |
| `My project/Assets/Editor/` | ArmPi 씬 구성·모델 생성·Quest 빌드 |
| `tools/assets/` | 공식 모델 확보·해시 검사·변환 |
| `tools/armpi_core_tests/` | Unity 캐시 NUnit을 사용하는 독립 C# 시험 |
| `docs/armpi/` | 프로토콜·조립 근거·실행·검증 안내 |
| `patches/armpi_joint_v1.*` | 별도 backend 작업본의 정식 joint 경로 변경 |

`PuppyPi` namespace/assembly와 일부 공용 클래스명은 Unity 직렬화·참조 호환성을 위해 유지한다. PuppyPi v2 송신·지도·동작 그룹·수신기 기능은 현재 프로젝트에서 제거했다.

## 개발 명령

```bash
python3 tools/assets/fetch_robot_assets.py --verify-only
python3 tools/assets/validate_robot_assets.py
python3 -m unittest discover -s tools/assets/tests -v
python3 tools/armpi_core_tests/run.py
```

Unity 시험은 **Window > General > Test Runner** 또는 [RUNBOOK의 CLI](docs/armpi/RUNBOOK.md)를 사용한다. 모델은 **ArmPi > Rebuild official articulated model prefab**, 씬은 **ArmPi > Configure ArmPi cockpit scene**으로 재구성한다. 씬 도구는 저장된 ArmPiScene과 현재 설정을 사용한다.

Quest는 Android 빌드 타깃 선택 후 **ArmPi > Build Quest development APK**를 사용한다. 산출물은 `.local/quest/ArmProQuest.apk`, 제품명은 **ArmPro MR Controller**, package는 `com.inrjin.armpromr`다. 기존 `com.inrjin.puppypimr` 앱은 보존한다. 2026-11-05 ARM64/IL2CPP 빌드와 Quest 3 설치·프로세스 기동을 확인했다. 수정판 기기 캡처에서 설정 패널·모델 표시와 테두리 정렬을 확인했다. 실제 버튼·손/컨트롤러 조작과 ROS·실물 동작은 별도 검증 대기다.

초기 자세 복귀 UI와 JOINT DIRECT 진단 추가판은 EditMode440개·PlayMode25개를 통과했고, 2026-11-10 APK 빌드와 서명 검증을 완료했다. 2026-11-12 Quest 3에 업데이트 설치하고 앱 기동을 확인했다(Status ok / COLD / 351ms). 헤드셋 내 조작과 실물 복귀·관절 지원은 별도 확인 대상이다. 최신 결과는 [검증 기록](docs/armpi/VALIDATION.md)에서 확인한다.

2026-11-12 TCP·그리퍼 표시 유지와 IK 차단 뒤 수동 재시도 추가판은 독립 core269개·EditMode513개·PlayMode25개를 통과했다. Quest 3에 최신 APK를 업데이트 설치하고 앱 기동을 확인했다(Status ok / COLD / 316ms). 실물 로봇 명령과 복구·개폐 동작은 시험하지 않았다.

현재 최신판은 로봇 `4ab02ad`의 nearest 정책에 맞춘 TCP 요청 경로다. core345개·EditMode614개·PlayMode26개를 통과했고, 원본 nearest mock과 UDP/WebSocket 왕복도 확인했다. 2026-11-12 Quest 3 설치·기동 성공(Status ok / COLD / 341ms). 실물 조작·집기는 확인 대기다.

## 복구·출처

정리 전 소스와 오래된 로컬 자료의 복구 위치·범위는 [정리 기록](docs/armpi/CLEANUP.md)에 있다. `.local/`과 `TestResults/`는 Git에 포함되지 않는다. 공식 자산 출처·라이선스·보정 한계는 [ASSET_PIPELINE](docs/armpi/ASSET_PIPELINE.md)과 모델의 NOTICE를 유지한다.
