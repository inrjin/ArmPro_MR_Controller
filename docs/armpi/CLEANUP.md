# ArmPro 전용 정리 기록

정리일: 2026-11-05. 사용자는 PuppyPi 복제본에서 현재 ArmPro에 필요하지 않은 파일·내용의 정리를 요청했고, 기존 AGENTS.md도 ArmPro 기준으로 갱신하도록 승인했다.

## 삭제 전 보관

복구 위치: **`.local/cleanup_backups/20261105-115222/`**.

- `source-before-cleanup.tar.gz`: 기존 tracked/untracked 소스와 현재 로컬 backend 소스 **845개**, 압축 47,445,952 bytes. 전체 member 목록·원본 SHA256은 `manifest.json`에 있다.
- 위 archive SHA256: `2430d5c19a6d810165c2a20227ffd930a9d09d5ac87ffae68fc284af564c3438`.
- `legacy-local-sources.tar.gz`: 오래된 로컬 디렉터리의 비 APK 자료 129개. 압축 1,747,736 bytes; 별도 해시·member는 `TestResults/cleanup_removed_external.json`에 기록했다.
- Git metadata, Unity 재생성 캐시와 크래시 덤프는 소스 archive에 넣지 않았다. 오래된 APK 4개는 생성 산출물로 제거했다. 현재 backend·공식 로봇 원본/cache는 원래 위치에 보존한다.

백업은 `.local/` 아래 있으므로 Git으로 전달되지 않는다. 필요한 경우 다음처럼 **빈 복구 폴더에 먼저** 풀어 확인하고, 원하는 파일과 Unity `.meta`를 함께 복원한다.

```bash
mkdir -p .local/cleanup_restore
tar -xzf .local/cleanup_backups/20261105-115222/source-before-cleanup.tar.gz \
  -C .local/cleanup_restore
```

## 제거 범위

합계 **439개 파일, 795,554,103 bytes의 논리 크기**를 제거했다. 재사용 테스트의 이름 변경과 임시 정리 도구의 보관은 이 삭제 수에 포함하지 않는다.

| 범위 | 정리 내용 | 상세 기록 |
|---|---|---|
| 외부 소스·산출물 310개 | PuppyPi `raspberry_pi/`, v2 검증·설치 도구, 이전 문서·발표 노트·패치, 오래된 APK·진단, 중복 CAD 검증 출력, tracked crash/Android 임시 출력 | `TestResults/cleanup_removed_external.json` |
| 코드·테스트 56개 | v2 client/session/ACK, 이전 discovery·map/media/action UI와 ROS bridge, legacy UDP·샘플 코드·전용 테스트 및 metadata | `TestResults/cleanup_removed_code.json` |
| 에셋·metadata 70개 | 이전 SampleScene·BallGrip 원본, 예전 카메라/모니터 재질·renderTexture, 선택적 SDK 예제·Unity 소개 자료·미사용 KeyShot 재질 라이브러리 | `TestResults/cleanup_removed_assets.json` |
| 추가 정리 3개 | 대체된 통합 계획 문서와 빈 미사용 폴더 metadata | `TestResults/cleanup_removed_misc.json` |

씬에서는 원형 콘솔, 이전 테스트 큐브, Robot_Camera, Main_Monitor, NetworkManager와 StickGrip의 legacy 송신·HUD·고정 베이스 grab 보조를 제거했다. 먼저 씬에서 컴포넌트를 없앤 뒤 스크립트를 삭제해 Missing Script를 방지했다.

## 유지한 기능과 호환성

- StickGrip, XR rig/passthrough, ArmPi host·공식 모델, 손/컨트롤러 joint/TCP/개폐, 대시보드·영상·로그를 유지한다.
- 현재 scene dependencies **373개**와 설정/전역 Resources를 조사했다. Meta SDK의 동적 `InputActions` 로딩과 Shader.Find도 확인했다. 사용 중인 에셋 GUID와 metadata를 유지했다.
- `BallGripInput/JointDriver/Math`, `PuppyPiCameraStream`, `MjpegFrameParser`, `PuppyPiCockpitPlacement`, `PuppyPiFloatingScreen`은 현재 ArmPi가 실제 쓰는 공용 코드다. namespace/assembly와 이름은 직렬화·참조 호환성을 위해 보존했다.
- 정리 단계에서는 기존 Android application ID를 유지했다. 이후 Quest 빌드에서 제품명을 **ArmPro MR Controller**, package를 `com.inrjin.armpromr`로 분리해 설치된 `com.inrjin.puppypimr` 앱을 보존했다. Quest 빌드 메뉴와 새 출력은 **ArmPi > Build Quest development APK**, `.local/quest/ArmProQuest.apk`다.
- 공식 모델 원본·pipeline cache, `.local/ArmPro_Cpp_ROS2`, joint patch, 라이선스·출처·보정 근거, Unity Library/PackageCache와 실제 XR/렌더 설정을 보존했다.
- 대시보드·콘솔 배치 시험을 ArmPi 대상으로 옮겼다. 현재 입력·영상·물리·세션 시험은 유지하고 제거한 v2 기능만의 시험은 폐기했다.

## 검증·상태

정리 후 Unity 구성·컴파일 성공, Missing Script/깨진 object/local fileID 참조 **0개**다. 임시 migration 도구는 `TestResults/cleanup_tools/`에 보관하고 Assets에서 제거했다.

EditMode **358/358**, PlayMode **16/16**, asset pipeline **18/18** 통과. 기존 핵심 C# **225개 통과** 결과의 소스 19개도 동일하다. 자세한 명령·범위·제한은 [VALIDATION.md](VALIDATION.md)를 따른다.

Git history·원격 해제 상태를 유지했다. 정리 단계에서는 commit/push/merge·실물 로봇 배포·Quest APK 빌드를 수행하지 않았다. 후속 작업에서 Quest APK 빌드·Quest 3 설치·프로세스 기동에 성공했으며 상세 결과와 헤드셋 내 조작·ROS·실물 검증의 남은 범위는 [VALIDATION.md](VALIDATION.md)에 기록했다.
