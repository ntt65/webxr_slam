# Spatial SLAM Mapper

WebXR, **XR Blocks (`xrblocks@0.25.0`)**, **Three.js (`three@0.186.0`)** 및 Vanilla TypeScript로 구현한 **순수 WebXR AR 실시간 3D 공간 지도(SLAM) 매핑 및 드리프트 보정** 웹 애플리케이션입니다.

불필요한 PC 가상 룸 모드를 완전히 제거하고, Android Chrome(ARCore) 및 Android XR 기기에서 **라이브 카메라 패스스루(`immersive-ar`)**로 바로 진입하도록 설계되었습니다. `plane-detection`, `mesh-detection`, `anchors`, `hit-test`, `dom-overlay`를 통합해 실제 카메라 화면 위에 3D SLAM 평면·교선 모서리 엣지·앵커 핀은 물론 2D 컨트롤 HUD와 우측 상단 2D 미니맵까지 함께 오버레이합니다.

---

## 1. 구현된 전체 기능

### 1) 메인 홈 · 전용 설정 · 세션 종료 화면 (`home` / `SettingsOverlay` / `finished`)
- **시작 화면 = 메인 홈(`home`)**: 앱 실행 시 항상 메인 화면이 먼저 열리며, 단일 기본 버튼(`AR 카메라 스캔 시작`)이 사용자 제스처 안에서 동기적으로 `immersive-ar` WebXR 세션을 시작합니다(`fallbackToVR: false`, 세션 종료·재시작 경합 방지 가드 적용).
- **전용 설정 화면(`SettingsOverlay`)**: 메인 화면의 `⚙ 설정` 버튼은 물론 **실시간 AR 스캔 화면 상단의 `⚙ 설정` 버튼**에서도 열 수 있습니다. 스캔 중에 설정을 열면 AR 카메라 세션을 끊지 않고 `#slam-dom-overlay-root` 위에 바로 오버레이되며, 닫을 때 원래 화면(`← 스캔으로 돌아가기` / `← 메인으로 돌아가기`)으로 안전하게 복귀합니다.
- **인식된 전체 공간 지도 미리보기**: 스캔 도중 `← 메인` 버튼으로 돌아오거나 AR 세션을 종료하면, 기존 스캔 데이터(평면·교선 엣지·6DoF 궤적·원점·앵커)가 그대로 보존된 전체 2D 지도를 자동 맞춤(Auto-Fit)으로 확인하고 **AR 카메라 다시 시작 / 지도 초기화 / 세션 종료**를 선택할 수 있습니다.
- **세션 종료 요약(`finished`)**: 최종 인식 평면 수(벽·계단 포함), 교선 모서리 수, 인식 면적(m²), 총 이동 거리(m), 드리프트 보정 횟수, 앵커 좌표 목록을 요약하며 `← 메인으로` 복귀 및 `새 AR 카메라 스캔 시작`을 제공합니다.

### 2) 안정적 네이티브 WebXR SLAM 매핑 (크래시·메모리 누수 방지 구조)
- **1:1 `Map<XRPlane, PlaneRecord>` + `lastChangedTime` 게이팅**:
  - WebXR `frame.detectedPlanes`의 `XRPlane` 객체 자체를 키로 1:1 매핑하여 매 프레임 중복 메쉬 생성을 원천 차단합니다.
  - `plane.lastChangedTime`이 실제로 갱신되었을 때만 폴리곤 지오메트리를 재계산하여 모바일 CPU/GPU 부하와 발열을 대폭 절감합니다.
  - 위치를 잠시 읽을 수 없는 평면은 이전 경계를 유지하고 3D 표시와 선택을 보류합니다. 기기 목록에서 빠진 면은 관측 이력에 따라 보존하며, 병합·삭제로 사라진 면은 지오메트리를 해제합니다.
- **카테고리별 공유 셰이더 재질**: 평면마다 새 셰이더를 컴파일하지 않고 7개 카테고리(`floor`, `wall`, `ceiling`, `step`, `table`, `shelf`, `bench`)의 사전 컴파일된 공유 `ShaderMaterial`과 외곽선 재질을 재사용해 모바일 WebGL 컨텍스트 크래시를 방지합니다.
- **수평 바닥·수직 벽·천장·계단(단차) 자동 분류**: ARCore 평면의 `orientation` 및 기준 바닥 높이 대비 상대 고도로 바닥, 계단/단차, 테이블, 벽, 천장을 실시간 분류하고 커스텀 GLSL 안티앨리어싱 미터 그리드(`0.25m` / `1.0m`)와 외곽선(`THREE.LineLoop`)을 렌더링합니다.
- **네이티브 `mesh-detection` 지원**: 헤드셋 등 `frame.detectedMeshes`를 지원하는 기기에서는 `Map<XRMesh, XrMeshEntry>` + `lastChangedTime` 기반으로 공간 와이어프레임 메쉬도 함께 추적합니다.

### 3) 기하학적 평면 교선 기반 3D 모서리 엣지 추출 (`PlaneIntersectionEdgeExtractor`)
- 매 프레임 무거운 깊이(Depth) 레이캐스트를 반복하는 대신, 평면 토폴로지 버전(`topologyVersion`)이 실제로 바뀔 때 **딱 1회만** 정확한 해석 기하학 계산을 수행합니다.
- **바닥/천장 ∩ 수직 벽 교선**: 수평면과 수직면이 만나는 정확한 3D 직선 교차 선분을 추출해 모서리 엣지(Crease)로 표시합니다.
- **벽 ∩ 벽 수직 코너**: 직교·교차하는 두 수직 벽면 사이의 코너 수직선을 자동 계산합니다.
- **계단·단차 실루엣 엣지**: 단차가 있는 평면의 외곽 경계를 실루엣 엣지로 강조 표시합니다.

### 4) 5계층 재방문 드리프트 보정 및 재위치 추정 (`DriftRelocalizer`)
1. **통합 좌표계(`MapRoot`)**: 평면 지도, 3D 교선 엣지, 6DoF 이동 궤적, 공간 앵커를 단일 `MapRoot` 하위에 배치해 강체(Rigid Body)로 일관되게 정렬합니다.
2. **원점 기준 앵커**: 첫 안정적 평면 인식 시 원점 `XRAnchor` 및 `XRReferenceSpace` `reset` 이벤트를 추적해 누적 오차를 감시합니다.
3. **고신뢰 평면 잠금(`LOCKED_MAPPED`)**: 충분히 관측·수렴된 평면을 잠금 상태로 표시하고 `Map Lock` 토글로 스캔 업데이트를 일시 고정할 수 있습니다.
4. **재방문과 드리프트 보정**: `2.0m` 이상 이동 후 이전 구역으로 돌아오면 재방문을 기록합니다. 원점 앵커로 보정할 수 없는 세션에서는 같은 바닥과 방향이 다른 두 벽이 대응하고 잔차가 줄어들 때 지도 위치와 방향을 보정합니다.
5. **빠른 회전 게이팅 & 원탭 보정**: 각속도 `42 deg/s` 초과의 급격한 회전 중에는 스캔 갱신을 자동 보류하며, 하단 `위치·방향 보정` 버튼으로 즉시 재정렬할 수 있습니다.

### 5) WebXR AR 2D DOM 오버레이 (`dom-overlay`) & 3D 공간 제어판
- **2D DOM 오버레이 안정화**: `#slam-dom-overlay-root`(`:xr-overlay`)에 `optionalFeatures` 중복 제거 후 이중 바인딩하고, 모든 하위 오버레이를 `position: absolute`로 통일해 Android Chrome Top Layer에서도 UI가 잘리거나 사라지지 않습니다.
- **독립 고정 레이아웃 (`← 메인` · `⚙ 설정` · 2D 미니맵 상시 노출)**: 좌측 상단 내비게이션/상태 바와 우측 상단 2D 미니맵을 독립 고정 배치하여, 좁은 세로 화면이나 미니맵 확대 시에도 `← 메인` 버튼과 2D 지도가 화면 밖으로 밀리지 않고 프레임 0부터 항상 표시됩니다.
- **터치 이벤트 분리**: 모든 2D UI 패널(HUD·미니맵·설정·홈)에 `beforexrselect` 차단을 적용해 버튼/슬라이더 조작 시 뒤쪽 AR 공간에 앵커가 잘못 찍히는 문제를 방지합니다.
- **3D 공간 제어판(`SpatialControlCard`)**: `dom-overlay`를 지원하지 않는 XR 헤드셋이나 시뮬레이터에서는 XR Blocks `UICard` 패널이 사용자 시선 앞에 자동 배치됩니다.
- **인터랙티브 공간 앵커 & 거리 라벨**: 스캔된 표면을 탭/핀치하거나 `앵커 고정` 버튼을 누르면 6파트 3D 앵커 핀과 카메라 거리(`CAM x.xx m`)·이전 앵커 구간 거리(`Δ x.xx m`) `UICard` 라벨, 점선 연결선이 고정됩니다.

---

## 2. 핵심 모듈별 역할

| 모듈 / 클래스 | 위치 | 주요 역할 |
| :--- | :--- | :--- |
| **`SlamMapperScene`** | `src/SlamMapperScene.ts` | `xb.Script` 기반 메인 오케스트레이터. `MapRoot` 구성, `home / scanning / finished` 및 `SettingsOverlay` 전환, 세션 종료·시작 경합 방지 및 HUD 표시 불변성 가드, `domOverlayState` 감지(2D HUD vs 3D 카드 자동 전환) |
| **`ProgressiveSlamMapper`** | `src/slam/ProgressiveSlamMapper.ts` | 순수 WebXR AR SLAM 엔진. 1:1 `Map<XRPlane, PlaneRecord>` 및 `Map<XRMesh, XrMeshEntry>`, `lastChangedTime` 기반 갱신, 삭제 평면 즉시 `.dispose()`, 공유 카테고리 셰이더 재질, `topologyVersion` 관리 |
| **`PlaneIntersectionEdgeExtractor`** | `src/slam/PlaneIntersectionEdgeExtractor.ts` | 토폴로지 변경 시 1회 실행되는 해석 기하학 엣지 추출기. 바닥/천장∩벽 모서리, 벽∩벽 수직 코너, 계단 실루엣 3D 라인 생성 및 2D 미니맵 엣지 데이터 제공 |
| **`DriftRelocalizer`** | `src/slam/DriftRelocalizer.ts` | 5계층 드리프트 보정 엔진. 카메라 선/각속도 분석, 빠른 회전 게이팅(`> 42 deg/s`), 짐벌락 방지 수평 방향 추출(`extractHorizontalForwardXZ`), 원점 `XRAnchor` 및 `reset` 이벤트 추적, 루프 클로저, `MapRoot` 강체 보정 |
| **`PathTrailVisualizer`** | `src/slam/PathTrailVisualizer.ts` | `MapRoot` 기준 6DoF 카메라 이동 궤적 샘플링, 바닥 투영 3D 경로 라인(`THREE.Line`) 및 웨이포인트 브레드크럼(`InstancedMesh`) 렌더링, 총 이동 거리 계산 |
| **`AnchorPinManager`** | `src/slam/AnchorPinManager.ts` | 6파트 절차적 복합 3D 앵커 핀, XR Blocks `UICard` + `FaceCamera` 실시간 거리 측정 라벨, 이전 앵커 구간 점선, WebXR `xb.world.anchors` 연동 |
| **`slamGridShader`** | `src/shaders/slamGridShader.ts` | 안티앨리어싱 `0.25m`/`1.0m` 미터 격자, 장거리 페이드, 카테고리별 공유 외곽선 재질 |
| **`MainHomeOverlay`** | `src/ui/MainHomeOverlay.ts` | `#slam-dom-overlay-root`에 마운트되는 시작 메인 홈 및 세션 종료 요약 오버레이. 원탭 `AR 카메라 스캔 시작`, `⚙ 설정`, `← 메인으로`, 전체 2D 지도 요약 및 앵커 목록 제공 |
| **`SettingsOverlay`** | `src/ui/SettingsOverlay.ts` | 메인 화면 및 실시간 AR 스캔 화면 모두에서 열리는 전용 설정 오버레이(AR 세션 유지). 2D 지도 방향, 그리드 투명도, 교선 엣지, 스캔 잠금, 지도 초기화 및 원래 화면 복귀 제공 |
| **`DesktopHudOverlay`** | `src/ui/DesktopHudOverlay.ts` | WebXR AR `dom-overlay` 위에서 동작하는 2D HUD. 독립 고정된 좌측 상단(`← 메인`, `⚙ 설정`, 상태·6DoF) 및 우측 상단 2D 미니맵, `beforexrselect` 차단, 접이식 하단 컨트롤 독 제공 |
| **`SlamMapCanvasRenderer`** | `src/ui/SlamMapCanvasRenderer.ts` | 우측 상단 2D 미니맵과 메인 전체 지도가 공유하는 탑다운 캔버스 렌더러(`Heading-Up` / `North-Up` / `Auto-Fit`, 평면·교선 엣지·원점·6DoF 궤적·앵커·ARCore 68° 시야각 콘) |
| **`SpatialControlCard`** | `src/ui/SpatialControlCard.ts` | `dom-overlay` 미지원 XR 헤드셋 및 XR 시뮬레이터용 3D 공간 컨트롤 카드(`UICard`) |

---

## 3. Android Chrome 최적 인식 설정 및 사용 방법

1. **Android Chrome에서 보안 접속**
   - ARCore를 지원하는 기기에서 HTTPS 주소를 엽니다. 개발 PC의 서버를 USB로 연결할 때는 Chrome DevTools 포트 포워딩을 거쳐 휴대폰의 `localhost`에서 엽니다. [Android WebXR 실행 조건](https://developers.google.com/ar/develop/webxr/requirements)
   - 데스크톱 브라우저가 WebXR AR을 지원하지 않으면 홈에서 **데스크톱 시뮬레이터**를 열 수 있습니다.
2. **스캔 요령 (단안 RGB + IMU 시차 원리)**
   - 앱 실행 후 **`AR 카메라 스캔 시작`**을 탭해 라이브 카메라 패스스루에 진입합니다.
   - 제자리에서 고개만 돌리기보다, 기기를 들고 **좌우·전후로 40~60cm 천천히 평행 이동**하면서 바닥과 벽이 만나는 경계·기둥을 비추면 시차(Parallax)가 확보되어 평면과 모서리 엣지가 빠르게 확장됩니다.
3. **AR 화면 조작**
   - **표면 탭 / 핀치 / `앵커 고정` 버튼**: 해당 3D 위치에 앵커 핀과 거리 라벨 고정
   - **우측 상단 2D 미니맵 탭**: 미니맵 확대/축소 전환 (`시선 기준` / `지도 고정` 전환 가능)
   - **상단 `⚙ 설정` 버튼**: AR 카메라 세션을 유지한 채 지도 방향·그리드 투명도·모서리 엣지·스캔 잠금 변경 후 스캔으로 즉시 복귀
   - **상단 `← 메인` 버튼**: 스캔 데이터를 유지한 채 메인 전체 지도 화면으로 복귀

---

## 4. 아키텍처 및 폴더 구조

```text
SlamMapperScene (xb.Script)
 ├─ Lighting (Hemisphere + Key Directional + Fill Directional)
 ├─ SpatialControlCard (XR Blocks UICard: dom-overlay 미지원 헤드셋/시뮬레이터용)
 └─ MapRoot (THREE.Group ◀── DriftRelocalizer가 위치/Yaw 강체 보정 적용)
     ├─ ProgressiveSlamMapper           (1:1 XRPlane/XRMesh Map, lastChangedTime 갱신, 공유 GLSL 재질)
     ├─ PlaneIntersectionEdgeExtractor  (토폴로지 변경 시 1회 기하학 교선/코너 엣지 계산)
     ├─ PathTrailVisualizer             (6DoF 궤적 라인 & 웨이포인트 노드)
     └─ AnchorPinManager                (복합 3D 앵커 핀, UICard 거리 라벨, 구간 점선)
```

```text
.
├── index.html                           # 앱 엔트리 HTML, #slam-dom-overlay-root 컨테이너, 메타 태그
├── metadata.json                        # 앱 이름/설명 및 camera 권한 메타데이터
├── package.json                         # 의존성(xrblocks@0.25.0, three@0.186.0, vite, typescript)
├── tsconfig.json                        # TypeScript 엄격 모드 설정
├── README.md                            # 프로젝트 문서 (본 파일)
└── src/
    ├── index.ts                         # XR Blocks 옵션(fallbackToVR=false, plane/mesh/anchors/hit-test, dom-overlay) 및 부트스트랩
    ├── index.css                        # #slam-dom-overlay-root(:xr-overlay), 메인 홈, AR HUD, 2D 미니맵 반응형 스타일
    ├── types.ts                         # 순수 WebXR AR 상태, 평면/교선 엣지/앵커/재보정/텔레메트리 타입 정의
    ├── SlamMapperScene.ts               # 메인 xb.Script 씬 오케스트레이터 (AR 세션 직접 실행, domOverlayState 전환, MapRoot)
    ├── shaders/
    │   └── slamGridShader.ts            # 커스텀 GLSL 안티앨리어싱 미터 격자와 공유 외곽선 재질
    ├── slam/
    │   ├── ProgressiveSlamMapper.ts     # 1:1 XRPlane/XRMesh 매핑, lastChangedTime 최적화, 즉시 dispose, 토폴로지 버전 관리
    │   ├── PlaneIntersectionEdgeExtractor.ts # 평면 교선 기반 3D 모서리·벽 코너·계단 실루엣 엣지 추출기
    │   ├── DriftRelocalizer.ts          # 5계층 드리프트 보정(원점 앵커, 빠른 회전 게이팅, 루프 클로저, 수동 보정)
    │   ├── PathTrailVisualizer.ts       # 6DoF 이동 궤적 3D 라인 및 웨이포인트 브레드크럼 시각화
    │   └── AnchorPinManager.ts          # 6파트 3D 앵커 핀, XR Blocks UICard 거리 라벨, 구간 점선, WebXR 앵커 등록
    └── ui/
        ├── MainHomeOverlay.ts           # 시작 메인 홈(원탭 AR 스캔 시작·설정·전체 지도) 및 세션 종료 요약 오버레이
        ├── SettingsOverlay.ts           # 메인 및 실시간 AR 스캔 중(세션 유지) 공용 전용 설정 오버레이
        ├── DesktopHudOverlay.ts         # WebXR AR dom-overlay 2D HUD(독립 고정 ← 메인, ⚙ 설정, 6DoF, 2D 미니맵, 하단 독)
        ├── SlamMapCanvasRenderer.ts     # 미니맵 및 메인 전체 지도 공용 2D 탑다운 캔버스 렌더러
        └── SpatialControlCard.ts        # dom-overlay 미지원 헤드셋·시뮬레이터용 3D 공간 제어판(UICard)
```

---

## 5. 로컬 실행 및 빌드

### 개발용 스캔 기록

- 첫 실행에서는 기기 평면으로 스캔합니다. `설정 → 깊이 평면 융합 (실험적)`과 `상세 스캔 기록 (개발용)`은 각각 켤 수 있습니다. 두 설정 모두 기본값은 OFF이고, 마지막 선택이 다음 스캔부터 적용됩니다.
- 상세 기록을 켜면 AR 스캔과 시뮬레이터에서 기기 내 IndexedDB에 기록을 저장합니다. AR에서는 최대 10Hz로 기기가 반환한 평면·메시, 카메라 포즈·투영행렬, 지도 변환과 앱의 인식 수치를 수집합니다. 시뮬레이터에서는 앱 처리 수치를 기록합니다.
- 하단 컨트롤의 `문제 표시`로 인식이 잘되지 않는 시점을 남길 수 있습니다. 지도 초기화·잠금·수동 보정과 기준 공간 재설정도 이벤트로 기록됩니다.
- 홈의 `스캔 기록`에서 JSON 내보내기와 선택 삭제를 할 수 있습니다. 파일에는 표면 ID와 지오메트리 버전이 포함되며, 변경된 폴리곤·메시 데이터가 해당 버전에 저장됩니다. 각 표본의 표면 목록으로 당시 추적 상태를 확인할 수 있습니다.
- 약 1초마다 기록 청크를 저장합니다. 갑자기 페이지가 닫히면 마지막 저장 청크까지 내보낼 수 있으며 `미종료`로 표시됩니다. 저장 한도는 스캔당 16MiB, 전체 100MiB, 저장 대기 4MiB입니다. 기록 한도·저장 오류는 스캔 화면에 표시됩니다.
- 깊이 융합을 켠 AR 세션에서는 카메라 깊이를 읽은 뒤 Web Worker 하나에 보내 셀 누적, 깊이 평면의 합집합·차집합과 기록용 격자 JSON 변환을 처리합니다. 이전 작업이 끝날 때까지 다음 깊이 표본 수집을 건너뜁니다. 네이티브 평면 추적과 화면 그리기는 계속 진행합니다. v2 진단의 `depthProcessingMs`는 메인 스레드의 보완 관측 제출·결과 적용 비용, `depthWorkerMs`는 백그라운드 계산 시간, `depthResultLatencyMs`는 관측부터 결과 반영까지 경과 시간입니다.
- 새 JSON은 v2입니다. 기존 v1도 열 수 있습니다. v2는 빌드 ID, 융합 설정, 깊이 격자(mm), 화면 내 표본 위치, 뷰·투영·지도 행렬과 겹침 계산에 사용한 네이티브 경계를 저장합니다. 누적 기록이 8MiB 또는 저장 대기가 2MiB에 이르면 깊이 입력 저장을 종료하고 이후 구간에는 측정값을 남깁니다.
- 홈의 `기록 재생` 또는 `JSON 불러오기`에서 카메라 이동과 네이티브 관측을 확인합니다. `현재 코드로 평면 비교`를 누르면 v2의 깊이 입력을 실시간과 같은 함수로 다시 처리해 확정면 경계를 지도에 표시합니다. 재생 제목에 표시된 요약 구간에서는 당시 측정값을 봅니다.
- 스캔 중 지도 범위에서 반경 3·5·10·20m 또는 전체 지도를 선택할 수 있습니다. 잠긴 평면과 서로 다른 위치에서 반복 관측한 작은 벽은 추적 목록에서 빠져도 2D 지도에 보존합니다. 핀은 현재 추적 중인 네이티브 면과 깊이로 확정한 면에 놓을 수 있습니다.
- 카메라 화면에는 인식 평면의 외곽선과 미터 격자, 미니맵에는 외곽선을 표시합니다. 깊이 관측을 켜고 옆으로 천천히 움직이면 앱이 10cm 이상 떨어진 세 카메라 위치에서 같은 구역을 확인해 바닥·벽 후보를 확정합니다. 양옆에서 확정된 셀 사이에 두 위치에서 실제로 관측한 셀이 있으면 경계를 연결합니다. 같은 평면에서 실제로 맞닿거나 겹친 영역은 하나의 외곽선으로 표시하고, 문과 창의 빈 공간은 유지합니다. 네이티브 면과 국소적으로 겹친 부분은 추가 면적에서 뺍니다. 바닥 높이를 확인할 수 없는 수평면은 별도로 분류합니다. 히트 테스트 접점은 개발용 기록에만 사용합니다.
- 영속 앵커를 제공하는 기기에서는 이전 지도 하나를 기기에 보관합니다. AR 재시작 시 같은 앵커를 다시 추적하면 이전에 관측한 평면을 2D 지도에 복원하고 이어서 스캔합니다. 복원이 불가능하면 새 스캔을 시작하며, 이전 측정은 홈의 기록으로 열 수 있습니다. `지도 초기화`는 이어서 스캔할 지도도 초기화합니다. [WebXR Anchors Module](https://immersive-web.github.io/anchors/)
- 같은 기기·빌드·동선에서 기본, 깊이만, 녹화만, 둘 다 켠 조건을 각각 3회씩 60초 이상 비교합니다. 매회 지도를 초기화하고 순서를 바꿉니다. HUD에서 최근 1초 FPS와 첫 바닥·벽의 시각 및 출처를 확인합니다. 종료 화면에는 세션 중앙 FPS와 60초에 표시된 가장 큰 연결 벽 하나의 면적(구멍 제외)이 표시됩니다. 60초 미만은 ‘미측정’, 60초에 벽이 없으면 0㎡입니다. 녹화 OFF 회차는 종료 화면을 캡처합니다.
- 재생 화면에서 10·30·60초의 바닥·벽 합집합 면적과 깊이로 추가된 면적, XR 프레임 간격 중앙값을 환산한 FPS, 최초 벽 감지 시각을 확인합니다. 인식이 좁아지는 순간에는 `문제 표시`를 누르고 각 기록을 JSON으로 내보냅니다.

### 실행 명령

```bash
# 의존성 설치
npm install

# 개발 서버 실행 (http://localhost:3000)
npm run dev

# TypeScript 타입 검사
npm run lint

# 프로덕션 빌드
npm run build
```
