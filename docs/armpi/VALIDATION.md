# ArmPro 현재 검증 기록

시험일: **2026-11-05**, 복구·후속 빌드 확인일: **2026-11-10**. 아래는 PuppyPi 전용 파일·내용 정리 후 현재 구성의 결과다. 이전 구현/시험 기록은 [정리 전 백업](CLEANUP.md)에 보존했다. 겹치는 테스트 수는 합산하지 않는다.

## 환경·기준

- Unity **6000.0.62f1**, macOS arm64/Apple M4, Meta Core85/Interaction OVR201, Unity Test Framework1.6.0.
- Unity 출발 HEAD `9fe6797a584c6a66a2d2bbd214f8911fd23b7e50`, main. 변경은 미커밋 상태다. 정리 시점의 파일 해시/metadata/원격 상태는 `TestResults/armpi_file_audit.json`, 후속 Quest 빌드 변경은 `TestResults/quest_build_validation.json`에 남긴다.
- backend 기준 `942a6feddd10eeabee421048f3e411d14b81d9a4`, 독립 작업본 `.local/ArmPro_Cpp_ROS2`, 브랜치 `armpi-vr-joint-integration`. 이번 정리에서 backend source와 joint patch는 변경하지 않았다.
- 최신 TCP 정책 참조는 `feat/arm-target-nearest-logind`의2026-11-12 commit `4ab02adc9cc35542f6b8532dd98c85d92129b36c`다. 기존 로컬 backend를 최신 원격으로 간주하지 않고 별도 pinned reference로 검증했다.
- Python3.9.6, Apple clang17, Gmsh4.15.2, 독립 runner .NET10.0.8/C#9 + 캐시의 실제 NUnit. Unity/Meta 패키지 일괄 업그레이드나 새 대형 의존성 설치 없음.

## 정리 후 실행 결과

| 검사 | 결과 | 증거 |
|---|---|---|
| Unity 구성·컴파일·dependency audit | **성공**, Missing Script/object/local fileID0 | `cleanup_unity_migration.log`, `cleanup_unity_final_config.log`, `cleanup_unity_dependencies{,_final}.json` |
| Unity EditMode 전체 | **614/614**, 실패/skip0 | `TestResults/nearest_editmode.xml`, `.log` |
| Unity PlayMode 전체 | **26/26**, 실패/skip0 | `TestResults/nearest_playmode.xml`, `.log` |
| 자산 pipeline Python | **18/18** | `python3 -m unittest discover -s tools/assets/tests -v` |
| 원본 검증 | **arm20파일 + STEP 통과** | `python3 tools/assets/fetch_robot_assets.py --verify-only` |
| 생성 geometry 검사 | **19 OBJ 통과**, 255 solids 정확히1회 분할 | `python3 tools/assets/validate_robot_assets.py`; `TestResults/robot_assets/validation.json` |
| 독립 C# production core | **345/345**, compiler 경고/오류0 | `TestResults/nearest_core/`; 실제 NUnit/.NET10 및 source SHA256 기록 |
| Quest Android APK | **2026-11-12 빌드·서명 검증 성공**, ARM64/IL2CPP development | `TestResults/nearest_quest_build.log` |
| 최신 APK 기기 설치·기동 | **2026-11-12 성공**, Quest 3 / Status ok / COLD / 341ms | `TestResults/nearest_quest_validation.json` |

Unity 명령은 같은 프로젝트의 Editor를 동시에 실행하지 않은 상태에서 사용했다:

```bash
UNITY_EDITOR='/Applications/Unity/Hub/Editor/6000.0.62f1/Unity.app/Contents/MacOS/Unity'
"$UNITY_EDITOR" -batchmode -nographics -projectPath "$PWD/My project" \
  -runTests -testPlatform EditMode \
  -testResults "$PWD/TestResults/home_joint_editmode.xml" -logFile "$PWD/TestResults/home_joint_editmode.log"

ARMPI_MOCK_CONTROL_PORT=15001 ARMPI_MOCK_ROSBRIDGE_PORT=15090 \
  "$UNITY_EDITOR" -batchmode -nographics -projectPath "$PWD/My project" \
  -runTests -testPlatform PlayMode \
  -testResults "$PWD/TestResults/home_joint_playmode.xml" -logFile "$PWD/TestResults/home_joint_playmode.log"
```

PlayMode의 Python reference mock은 별도 프로세스에서 `127.0.0.1:15001/15002/15090`, camera0으로 실행하고 시험 후 종료했다. 실제 Unity UDP/WebSocket 클라이언트가 capability·중립 ACK·joint target/reported q·모드 중립·estop/clear/disconnect를 왕복했다. 헤드셋 없는 batch focus 신호만 fixture가 명시적으로 공급한다.

기존 v2 전용 기능/시험과 원본 SampleScene을 제거했으므로 예전414pass+1skip/26pass보다 전체 시험 수가 줄었다. 현재 ArmPi와 공용 기능 검사는 유지했고, 대시보드·콘솔 배치 시험은 ArmPi 대상으로 옮겼다. 삭제된 v2 선택 시험을 현재 skip으로 계산하지 않는다.

## 확인한 동작

- StickGrip 손/컨트롤러 실제 SDK dispatch, scale2 제작 frame, 두 축 물리 방향·spring 복귀, 같은 소켓·공용 sequence·speedScale·strafe0, 놓기/추적 상실/재grab.
- joint q1…q4와 Cartesian XYZ+pitch, grab offset, quaternion twist·wrap, parent frame·표시 배율, FK/IK·관절/TCP/floor/중간 경로 제한, stale capability/feedback와 typed neutral.
- 직접 개폐의 Cartesian19/Joint20 SDK cases: 양 턱×양 입력원, 실제 Grabbable Awake/Start와 no-op MonoBehaviour 유지, collider 분리, 팔 목표 유지, 다른 handle/panel/mode/home/clear interlock, focus/pause·epoch/frame·release/cancel·새 grab, 로그 `arm_input_dof=gripper`.
- Cartesian 개폐 전 현재 q와 IK branch 일치, 양 모드 고정 wrist profile 일치 및 새 불일치 시 중립, 명시적 backend endpoint profile의 초기 개폐량.
- 현재 ArmPi 대시보드/영상 창의 독립 이동·크기 제한·recenter·키패드/STOP interlock, MJPEG 파싱·프레임 크기/age, logger IO 실패가 제어 루프로 전파되지 않는 동작.
- ArmPiScene 하나의 client/Stick 입력/배치/소환, legacy 컴포넌트 없음·스크립트 참조 유효, 두 번 구성 시 GUID/GlobalObjectId·input/model 개수 유지, 시작 시 자동 네트워크 없음.

## Quest 빌드·설치·기동

현재 RobotNearest APK는2026-11-12 Unity **6000.0.62f1**로 빌드하고 패키지/v2 서명을 확인했다. Quest 3(API34)에 `adb install -r`로 업데이트 설치하고 앱의 cold start와 PID11017을 확인했다. 같은 날 먼저 설치한 로컬 수동 재시도·Home/관절 진단 APK와11월5일 기록은 이전 빌드의 근거다.

| 항목 | 값 |
|---|---|
| 제품명 / package | **ArmPro MR Controller** / `com.inrjin.armpromr` |
| APK | `.local/quest/ArmProQuest.apk` |
| 파일 크기 | **159,931,108 bytes** |
| SHA256 | `ce26e27f8fda3f19f7f89f6b7dd1db2aed957237a2772ab4b7d7d353f305f031` |
| 아키텍처 / backend | ARM64 / IL2CPP, development APK |
| APK min / target SDK | 32 / 36 |
| 검증 기기 | Quest 3, Android API34(11월12일) |
| 이번 설치·기동 | **성공**, Status ok / COLD / 341ms, PID11017 |

기존 `com.inrjin.puppypimr` 앱은 유지하고 새 package로 분리 설치했다. 11월12일에도 두 package가 남아 있음을 확인했다. 현재 APK 증거는 `TestResults/nearest_quest_build.log`, `TestResults/nearest_apk_verification.json`, `TestResults/nearest_quest_validation.json`이다. 이전 로컬 수동 재시도 APK는 `TestResults/arm_recovery_quest_validation.json`, Home/관절 진단 APK는 `TestResults/quest_install_20261112.json`, 그 이전 설치·로그는 `TestResults/arm_limits_quest_validation.json`에 보존했다.

현재 APK의 앱 전용 로그에서 managed 예외·fatal/crash는 발견되지 않았다. 시작 중 frustum 오류1,140건은20:14:15.378–19.589에 한정됐고 첫 OVRManager 로그 뒤에는 없었다. 이후20:14:22–28에72–73FPS 렌더를 관찰하고28.974에 일시정지했다. 원인·착용 여부는 미확정이며 캡처0bytes는 화면 확인 근거로 쓰지 않는다. `TestResults/nearest_quest_runtime.log`와 `_runtime_checks.json`에 기록했다. 헤드셋 내 새 조작·실물 복구·그리퍼 동작은 미검증이다. GUID240개 중복 없음·보존된 tracked meta 변경 없음도 확인했다.

### 이전 APK의 기동 관찰

이전 수동 재시도 APK(PID9369)는 시작 중 frustum 오류224건이19:43:40.937–45.087에 있었고 첫 OVRManager 로그 뒤에는 없었다. 이후72–73FPS 렌더와 pause를 관찰했다. 근거는 `TestResults/arm_recovery_quest_runtime.log` 및 `_runtime_checks.json`이다.

11월12일 앱 전용 로그에서는 managed 예외·fatal/crash 기록이 발견되지 않았다. 초기 XR culling의 frustum 오류1,072건은17:30:21.057–25.177에 발생했고 OVRManager 초기화 이후에는 없었다. 이후 패스스루 초기화 성공과72–73FPS 렌더 구간을 확인했으며34.406에 일시정지했다. 원인·착용 여부는 로그만으로 확정하지 않는다. 화면 캡처는0bytes여서 이번 화면·조작 검증 근거로 사용하지 않는다. 로그는 `TestResults/quest_install_20261112_runtime.log`이며 로봇 접속·명령은 수행하지 않았다.

이전 빌드의 앱 전용 `TestResults/quest_runtime.log`에서 프로세스 유지, XR FOCUSED·TrackingAcquired, 패스스루 layer RESUMED와 양손 데이터 연결 성공을 확인했다. Unity 예외·fatal signal은 발견되지 않았고 해당 PID의 crash buffer도 비어 있었다. boundary geometry 미지원과 시작 중 손 데이터 remap 경고는 남아 있으나 이후 XR/손 데이터 연결은 성공했다. 공개 HAND_TRACKING 권한은 허용되어 있으며 내부 시스템 권한은 변경하지 않았다. 이 기록은 관찰 구간에 한하며 이후 오류 부재를 보장하지 않는다.

`TestResults/quest_startup.png`에는 패스스루와 손 윤곽이 보인다. 이 최초 캡처만으로는 콘솔·모델 표시와 잡기를 확인하지 못했다. 아래 수정판 캡처는 설정 패널·로봇 모델 표시와 정적 테두리 정렬을 추가로 확인한다. 실제 버튼·손/컨트롤러 잡기·로봇 동작은 별도 확인 대상이다.

## Quest 설정 패널 테두리 수정

사용자가 정지 상태에서도 설정 패널과 테두리의 위치·크기가 다르다고 보고했다. 카메라 창은 아직 확인하지 못했다. 기존 CPU 좌표 검사는 Editor에서 통과했으므로 원래 기기 증상의 세부 원인이 재현됐다고 간주하지 않는다.

설정 패널의 별도 3D 테두리를 제거하고 동일 Canvas의 UI Image로 그린다. 잡기용 BoxCollider도 그 Image와 동일 RectTransform을 사용한다. Canvas 중심·크기·배율은 WorldSpace 모드 전환 뒤 명시한다. 버튼 영역·기존 잡기 루트와 입력 차단 규칙은 유지한다.

PlayMode는 **16 passed / 0 failed / 1 ignored**다. 새 회귀 검사는 실제 UI 모서리와 테두리·콜라이더 정렬을 SDK 한 손 이동, 두 손 확대·축소, 재배치 뒤 확인한다. 이번 UI 검사에서는 선택적 Python reference mock을 시작하지 않아 해당 1건만 제외했다. 정리 시점의 mock 포함 전체 통과 기록은 위와 별개다. 증거는 `TestResults/quest_ui_playmode.xml`, `TestResults/quest_ui_validation.json`이다.

이전 테두리 수정판은 Quest에 업데이트 설치하고 기동했다(Status ok / COLD / 340ms). `TestResults/quest_ui_runtime.log`에서 XR FOCUSED·추적·패스스루·손 데이터 연결을 확인했고 수집 구간에 Unity 예외는 없었다. `TestResults/quest_ui_after.png`에서 설정 패널의 네 변과 청록색 테두리가 정렬되고 로봇 모델도 표시되는 것을 확인했다. 착용자가 느끼는 정렬과 실제 버튼/잡기 동작은 사용자 확인 대기다. 최초 APK와 기동 근거는 `.local/quest/build-20261105-initial/`에 보존했다.

## 콘솔 방향·입력 분리·모델 이동·손 제스처 재소환

사용자가 기존 빌드에서 연결과 팔 움직임이 자연스럽다고 확인한 뒤, 콘솔 전후 반대·TCP/집게 선택 간섭·모델 전체 이동 불가·손 제스처 재소환 위치 문제를 보고했다.

- StickGrip의 제작 기울기와 메시·배율을 유지하고 정면을180° 보정했다. 초기/재소환 모두 수평 시야에 정렬하고, 실제 SDK 손/컨트롤러의 시야 기준 밀기·당기기·좌우 입력과 UDP 부호를 검사했다.
- GRIPPER CONTROL을 TCP와 분리한 모델 옆 고정 조작부로 이동했다. 실제 TCP/관절 collider와의 간격, 표시 배율.1/1/4와 개폐 상태, TCP 이동 시 정지·모델 이동 시 추종을 검사했다. 실제 jaw 보정값은 변경하지 않았다.
- MOVE ROBOT DISPLAY 바닥 손잡이는 보고/목표 모델의 공통 표시 프레임을 위치만 옮긴다. 실제 SDK 양 입력원, Rigidbody 상대 자세·배율 유지, tracking/focus 상실·취소·중립/새 grab과 서비스/모드 차단을 확인했다.
- 실제 SDK `OVRDisplay.RecenteredPose` 이벤트를 연결했다. 시스템 손/컨트롤러 재소환 후 유효한 머리 추적3프레임을 기다려 콘솔·모델·패널을 함께 배치한다. 대기 중 새 잡기도 차단하며 초기 실행은 추적 원점0에서 배치하지 않는다. 고개 상하/수직 시선에서도 수평 방향과 근거리 배치를 검사했다.

**EditMode379/379·PlayMode24/24, 실패/skip0.** PlayMode의 reference mock은 `127.0.0.1:15001/15002/15090`에만 바인딩하고 시험 후 종료했다. 실제 로봇 재접속·명령·배포는 수행하지 않았다. 증거: `TestResults/interaction_{configure,editmode,playmode}.log`, 두 결과 XML, `interaction_source_manifest.json`. 이전 정리 직후358/16, 테두리 수정 후16pass+1선택skip 기록과 합산하지 않는다.

새 APK는 Quest에 업데이트 설치하고 기동했다(Status ok / COLD / 338ms, PID9871). 사용자는 설치 후 “거의 완벽”하다고 피드백했다. 설치·기동 직후 USB가 분리되어 추가 기기 로그/캡처를 수집하지 못했으며 빈 로그를 오류 부재 증거로 쓰지 않는다. 새 동작의 확인 범위와 한계는 `TestResults/interaction_quest_validation.json`에 구분한다.

## 로컬 경계 제약의 연속 조작

로컬 기하 한계로 grab이 매번 잠기는 문제를 줄이도록 TCP/Joint 입력을 변경했다. 허용 공간과 각도·FK/IK 검사는 유지한다. 마지막 유효 목표에서 요청 방향의 검증된 구간만 적용하고, 바깥으로 밀었던 손 이동은 버려 작은 반대 이동에 즉시 반응한다. 일반 한계는 주황색으로 표시하고 소유권·arm active·그리퍼를 유지한다.

잘못된 입력/설정, 추적·focus·epoch/frame·freshness 상실, timeout/ACK 거부, backend fault·ArmIkBlocked는 기존의 중립/해제/새 grab 경로를 유지한다. 수신기·실물 코드는 수정하지 않았고 기하 제약을 우회하지 않는다. 경로 샘플 검사는 수신기의 연속 보간·하드웨어 검증을 대체하지 않는다.

독립 core236개와 Unity EditMode410개·PlayMode24개가 통과했다. 추가 검사는 양 입력원의 지속적인 범위 초과·1mm 역방향·유효 wire payload/그리퍼 유지, valid endpoint 사이 invalid 구간, miniature/scale/offset, elbow branch, 제한 중 tracking/backend 거부와 잘못된 수치의 강제 중단을 포함한다. 근거: `TestResults/arm_limits_{core,editmode}`, `arm_limits_source_manifest.json`. 이전 API의 strict 검사는 유지했다. Quest에 업데이트 설치하고 기동했다(Status ok / COLD / 358ms). 기동 로그에는 managed exception·fatal signal·crash buffer 기록이 없었다. 초기 XR culling의 frustum 오류1,104건이 약4초 발생했으나 OVRManager 초기화 전에 종료됐고, 이후 약9초간72–73FPS로 렌더하다 일반 pause로 전환했다. 이전 캡처는 resume 구간이라 신규 회귀 여부를 비교할 근거는 부족하다. 현재 헤드셋은 절전 상태로 화면 캡처와 실제 경계 조작은 확인 대기다. 상세는 `TestResults/arm_limits_quest_validation.json`에 남긴다.

## 초기 자세 복귀 버튼·관절 모드 진단

기존 `/armpi/arm/home` Trigger 서비스가 로봇 설정의 초기 자세 복귀 기능임을 소스로 확인했다. Unity 팔 조작 영역의 **RETURN ARM TO START**가 같은 서비스를 한 번 호출한다. 서버의 `arm.home_servo_values`와 `arm.home_duration_ms`를 사용하며 팔·그리퍼를 함께 복귀시킨다. 고정 TCP·관절0도나 별도 서보 명령은 보내지 않는다.

요청과 복귀 상태 대기 중에는 버튼을 **RETURNING...**으로 바꾸고 운동 입력·중복 호출을 차단한다. 서비스 수락과 이후 로봇의 homing/idle 보고를 구분한다. 짧은 이동에서 homing을 못 보면 응답 후 서로 다른 idle 수신과1초 관찰 구간을 사용한다. 상태 메시지에는 서버 시각·sequence가 없어 이 관찰은 지연 도착한 과거 상태나 물리 도착을 증명하지 않는다. timeout·연결 단절·거부 뒤 자동 재시도하지 않고, 취소 시 아직 보내지 않은 요청을 제거한다. 이미 전송한 요청은 실행 여부가 미확인일 수 있다. 복귀 뒤 놓기 → 새 중립 ACK → 새 grab을 유지한다.

**EditMode440/440·PlayMode25/25, 실패/skip0.** 서비스 ID/epoch 연결, 중복 클릭, 입력·UI 이동 차단, 미초기화/UDP ACK 없는 복구, homing→idle/짧은 이동, 거부·timeout·연결 단절·미전송 취소와 재grab을 확인했다. 실제 localhost reference mock의 `/armpi/arm/home` 수락과 후속 idle을 Unity 클라이언트로 왕복했다(`home_joint_mock.log`: 서비스 성공 기록). 대시보드 실제 클릭과 즉시 비활성화도 검사했다. 프로토콜 서버는 `127.0.0.1:15001/15002/15090`만 사용했으며 종료를 확인했다.

JOINT DIRECT에는 비활성 사유를 직접 표시한다. 연결·status/capability 수신 age·양쪽 지원 선언·schema·작업 중 제한을 구분하며, 기능 지원 조건을 우회하지 않는다. 해당 진단에14사례를 추가했다. 로컬 backend 확장본과 실제 설치본은 별개다. 사용자가 실제 로봇 전원이 꺼져 있다고 알려, 실물 서버의 관절 지원과 복귀 동작은 확인하지 않았다. 실물 접속·이동 명령·배포·backend 수정은 수행하지 않았다.

11월7일 복구에서 빌드가 시작되지 않았음을 확인했고,11월10일 재개 시 통과한 PlayMode 결과 이후 C# 변경이 없고 복구 source SHA256도 일치함을 확인했다. 따라서 같은 검사를 반복하지 않고 해당 소스로 APK를 빌드했다. 11월10일 ARM64/IL2CPP 빌드·패키지·v2 서명 검증, 11월12일 Quest 3 설치·기동을 완료했다. 실물 복귀·관절 동작은 미실행이다. 근거는 `TestResults/home_joint_{editmode,playmode}.xml`, 각 로그, `home_joint_source_manifest.json`이며 최신 APK 결과는 별도로 기록한다.

## 로컬 검증 모드의 표시 유지와 제한 뒤 수동 재시도

2026-11-12 사용자는 팔을 낮추면 TCP와 그리퍼 조작부가 모두 사라지고 IK 차단 뒤 **RETURN ARM TO START**가 필요하다고 보고했다. Cartesian의 표시가 workspace/IK seed 검증에 종속되고 Joint UI가 숨겨지는 target 모델의 자식인 경로를 확인했다. 두 모드에서 표시와 명령 허용을 분리했다. 유한 raw FK/개폐 피드백으로 갱신하고 일시 stale/FK 실패에는 마지막 표시를 유지하되 입력은 비활성화한다. 잘못된 표시 frame·배율이나 비활성 컴포넌트는 숨긴다. 비활성 그리퍼는 회색으로 표시한다.

기존 held grab에서 IK 차단이 발생하면 여전히 중립으로 멈춘다. 실제 release 뒤 새 typed-neutral ACK와 그 이후의 status·joint 수신, hold/idle·미이동, 유효 raw seed·branch·고정 손목·frame을 확인한 새 grab만 제한된 재시도를 허용한다. 첫 변경 목표를 TCP5mm/pitch0.03rad/개폐0.05 또는 Joint1.99°/개폐0.049 이내로 고정한다. 해당 목표의 active ACK 뒤 새 status·joint 수신과 차단 해제를1초 안에 확인해야 조작을 잇는다. 대기 중 손 움직임은 현재 source pose로 재기준화해 누적하지 않는다. timeout/거부/추적·상태 상실/새 오류는 중립과 새 release를 요구하며 자동 재시도나 자동 home을 하지 않는다.

전체 보호 해제는 적용하지 않았다. 로컬 backend의 정상 `on_target`/`on_joint_target`와 보간 검사 경로를 사용하며 workspace·IK/FK·관절·branch·손목·capability·비상정지·fault 처리를 유지한다. 확인한 backend에는 주변 벽·바닥 접촉 또는 전류·힘에 따른 정지 루프가 없다. 서보 펌웨어의 충돌 보호는 미확인이다. 현재 자세가 유효 seed를 만들지 못하거나 STOP 뒤 위치를 알 수 없어 미초기화되면 명시적 초기 복귀가 여전히 필요하다.

**독립 core269/269, EditMode513/513, PlayMode25/25; 실패/skip0.** 새 gate의 receipt/sequence/시간 경계와 실제 Meta SDK의 손·컨트롤러/TCP·양쪽 그리퍼 입력, 작은 고정 probe, ACK만 수락된 경우, frame/epoch·손목·이동 상태가 새 잡기 직전에 바뀐 경우, tracking/stale/fault/거부/timeout, 재차 차단과 재기준화를 검사했다. PlayMode는 localhost mock만 사용하고 종료했다. source57파일의 테스트 전후 해시는 일치한다(`TestResults/arm_recovery_source_manifest.json`). 보존된 tracked `.meta`는 변경 없고 GUID236개가 중복되지 않는다.

근거는 `TestResults/arm_recovery_{editmode,playmode}.xml`, 각 로그, `arm_recovery_core_final/`, `arm_recovery_mock.log`다. 최초 독립 실행의 소켓11개는 샌드박스 권한으로 실패했고, localhost 소켓을 허용한 최종 실행에서269개 모두 통과했다. status/joints에는 명령 ID나 물리 도착 확인이 없으므로 후속 수신으로 실물 회복·충돌 회피를 증명하지 않는다. 실제 로봇 접속·명령·backend 수정은 수행하지 않았다.

## 최신 nearest 정책에 맞춘 MR 요청 경로

최신 원격 [`4ab02ad`](https://github.com/Ksyear/ArmPro_Cpp_ROS2/commit/4ab02adc9cc35542f6b8532dd98c85d92129b36c)를 확인했다. 이 변경은 기존 관절·workspace 범위는 유지하고, 닿지 않는 요청을 box → 가까운 pitch → 기존 목표 쪽 위치 순으로 보정한다. 기존 MR의 고정 pitch IK·prefix 클램프가 이 처리 전에 요청을 잘라 버리는 병목이었다. 참조 commit/blob은 `upstream_nearest_reference.json`에 기록했다.

기본 씬·ConfigureArmPi는 **RobotNearest**를 선택한다. 요청은 상대 XYZ·pitch·개폐값으로 전송하고 로봇의 calibrated policy에 보정을 맡긴다. 복제된 IK·workspace·고정 손목·servo 끝값을 TCP 요청의 사전 거부 조건으로 쓰지 않는다. 새 잡기는 신선한 서버 `arm_current`를 사용하고, 첫 정확한 active ACK까지 이 seed를 고정해 receiver anchor를 확보한다. 대기 중 손 이동은 ACK 뒤 현재 source pose로 재기준화한다. `ArmIkBlocked`는 이 모드에서 주황색 진단이며 기존5mm/1초 probe를 적용하지 않는다. 실제 정지·fault·미초기화·수신기 거부·timeout·추적/좌표계 상실은 중립과 새 잡기를 요구한다. 이전 LocalValidated·Joint 경로도 남긴다.

`RequestedTarget`(송신), `PredictedTarget`(참고 미리보기), `RobotTarget`(서버 보고)을 분리했다. 로컬 projector 계산은 송신을 바꾸거나 차단하지 않는다. status의 current/target과 source 없는 정상 bridge 목표를 파싱하되 joint capability는 기존 source/schema 확인을 유지한다. ACK된 요청을 서버가 보정한 목표·실물 도착으로 취급하지 않는다.

**core345/345·EditMode614/614·PlayMode26/26, 실패/skip0.** SDK의 양 입력원·개폐 독점·out-of-box/고정 pitch IK 불가 원요청·그리퍼 server seed·잘못된 local profile·실제 hard fault·추적/epoch/scale·policy/패널 경합·첫 seed ACK·재기준화를 검사했다. 기존 동작 회귀와 최신 UDP 왕복을 함께 확인했고 source64파일의 테스트 전후 해시는 동일하다(`TestResults/nearest_source_manifest.json`).

새 PlayMode 검사는 pinned 원본 mock(수정 없음, SHA256 `788f66e0a3c9452499c9088c2726fc748e114cd585d7ff1210a72b33c518249f`)에 production UDP client로 요청하고 실제 WebSocket으로 목표를 읽었다. `(x=.15,y=0,z=.12,pitch=-π/2,gripper=.37)` 원요청은 그대로 송신·ACK됐고 서버 목표는 같은 XYZ/그리퍼에 pitch약−.908rad로 보정됐다. 로그에는 수락8·pitch보정1이 있다(`nearest_upstream_mock.log`). 이는 목표 보정 증거이며 물리 도착·실물 집기 검증이 아니다.

공개 mock은 실제 C++ status의 initialized/mode 등 일부 필드를 생략하고 source가 `mock_robot`다. 따라서 이 왕복은 raw observer를 사용하며 production telemetry readiness 전체를 검증했다고 주장하지 않는다. 완전한 C++ status를 쓰는 SDK fixture와 기존 확장 mock의 production telemetry 시험은 별도다. 최초 새 Play fixture의 source 가정을 수정한 뒤26개 모두 통과했다. 두 mock은 loopback만 사용하고 종료했다. 기존 backend 수정·로봇 배포·실물 접속·동작 시험은 수행하지 않았다.

## 모델·backend 기존 검증 근거

공식 arm14STL은216,836triangles, 선택한 chassis는341,418개 유효 triangles다. STEP111,028,417bytes의 SHA256은 `68b44f2bb2bd043cdd185635d7735bb6160eb348ce56df14e4507b0d24419229`이다. 메시에는 open/nonmanifold edges가 있어 시각용이며 검증된 충돌체가 아니다. 별도 Gmsh 재생성의 분할·축·bounds 일치와 cache 재실행 불변성은 `TestResults/robot_assets/`에 남아 있다.

실제 pinned C++ FK9표본과 Unity hierarchy TCP/pitch를1mm/1° 소프트웨어 허용오차로 비교했다. `backend_fk_reference.json`에 원본 source hashes가 있다. 기존 실제 Unity 렌더는 `TestResults/armpi_model_preview/`이며 현재 유지한 메시/GUID를 사용한다.

backend 포터블 검증은 `TestResults/armpi_backend/`에 있다: native offline52/UDP loopback81 **assertions**, Python unit6, conformance47pass/8skip/0fail, 참고 C#46/46(.NET 및 Unity Mono). 실제 parser/session/controller/mock servo·wheel을 실행한 결과이며 ROS 그래프 전체 실행은 아니다. joint 패치는 별도 clean checkout에서 `git apply --check`를 통과했다.

## 실기·환경 한계

- ROS2/colcon 없음, Docker 실행 파일은 있으나 daemon socket 없음: 전체 메시지 생성·ROS node build/test·ROS graph mock 종단은 미실행.
- Quest 3 APK 설치·프로세스 기동은 확인했다. 수정판의 설정 패널·모델 표시와 정적 테두리 정렬은 기기 캡처에서 확인했다. 실제 버튼·손/컨트롤러 입력·착용 시 정렬·무선 지연·GPU 성능·실제 MJPEG 서버는 검증 대기다. Editor synthetic tracking의 결과와 별도로 기록한다.
- 실제 장착/전방/servo·wheel 방향·TCP·그리퍼 개구·충돌 여유·물리 STOP/직렬 지연·Wi-Fi 유실 검증은 미실행.
- 공식 complete FPV base+8mm spacer를 유지하고 mount는 CAD/reference provisional이다. 실제 jaw 시각 매핑은 계속 비활성이며 새 target jaw 폭/입력 gain은 실측mm가 아니다.
- commanded/measured/unknown과 receipt age를 구분한다. FK TCP는 reported q의 파생값, ACK는 수락이며 실측 도착/집기 성공/물리 정지 증거가 아니다.
- q1…q4+gripper/joint5 고정은 임시 개발 설정이다. 추가 횡이동 입력과 최종 연구 자유도·과제는 확정하지 않았다.
- commit/push/merge·backend 실물 배포·로봇 원격 재연결은 수행하지 않았다. Quest 클라이언트 설치·기동 결과는 위에 별도로 기록했다. 정리 범위·백업과 보존 항목은 [CLEANUP.md](CLEANUP.md)를 따른다.
