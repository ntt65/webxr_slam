import * as THREE from 'three';
import * as xb from 'xrblocks';
import { AnchorPinManager } from './slam/AnchorPinManager.ts';
import {
  DriftRelocalizer,
  extractHorizontalForwardXZ,
  type MotionGateSnapshot,
} from './slam/DriftRelocalizer.ts';
import { PathTrailVisualizer } from './slam/PathTrailVisualizer.ts';
import { PlaneIntersectionEdgeExtractor } from './slam/PlaneIntersectionEdgeExtractor.ts';
import { ProgressiveSlamMapper } from './slam/ProgressiveSlamMapper.ts';
import { ScanMeasurements } from './slam/ScanMeasurements.ts';
import { configureScanSession, saveScanOptions, scanBuildId, scanOptions, type ScanOptions } from './slam/ScanOptions.ts';
import { ScanRecorder } from './slam/ScanRecorder.ts';
import { SurfaceObservationMapper } from './slam/SurfaceObservationMapper.ts';
import { ScanSessionCheckpoint } from './slam/ScanSessionCheckpoint.ts';
import type {
  AppScreenState,
  MinimapOrientationMode,
  SlamRunMode,
  SlamTelemetry,
} from './types.ts';
import { DesktopHudOverlay } from './ui/DesktopHudOverlay.ts';
import { MainHomeOverlay } from './ui/MainHomeOverlay.ts';
import { SettingsOverlay } from './ui/SettingsOverlay.ts';
import { SpatialControlCard } from './ui/SpatialControlCard.ts';

const INITIAL_GRID_OPACITY = 0.72;
const INITIAL_MINIMAP_MODE: MinimapOrientationMode = 'heading-up';

const _rayOrigin = new THREE.Vector3();
const _rayDir = new THREE.Vector3();
const _mat4 = new THREE.Matrix4();
const _fallbackCamPos = new THREE.Vector3();

/**
 * Pure WebXR AR Spatial SLAM Mapper Scene:
 * - Always opens on the Main (`home`) screen.
 * - Clean deterministic transitions across Main (`home`), Settings (`SettingsOverlay`),
 *   Live AR Scan (`scanning`), and Summary (`finished`).
 * - Settings can be opened from BOTH Main and inside live AR Scan without ending
 *   the camera session.
 * - Guarantees the `← 메인` button, `⚙ 설정` button, and top-right 2D minimap stay
 *   visible throughout scanning with zero session-teardown race conditions.
 */
export class SlamMapperScene extends xb.Script {
  private mapRoot = new THREE.Group();
  private readonly surfaceObservations = new SurfaceObservationMapper();
  private readonly checkpoint = new ScanSessionCheckpoint();
  private activeOptions = scanOptions();
  private launchOptions?: ScanOptions;
  private measurements?: ScanMeasurements;
  private readonly observedSources = () => this.slamMapper?.observedSources() ?? [];
  private readonly largestWall = () => (this.slamMapper?.getPlaneSnapshots() ?? []).reduce(
    (area, plane) => plane.category === 'wall' ? Math.max(area, plane.areaM2) : area, 0,
  );
  private depthProcessingMs = 0;
  private depthWorkerMs = 0;
  private depthSubmissionMs = 0;
  private depthResultLatencyMs = 0;
  private slamMapper?: ProgressiveSlamMapper;
  private edgeExtractor?: PlaneIntersectionEdgeExtractor;
  private pathTrail?: PathTrailVisualizer;
  private anchorManager?: AnchorPinManager;
  private driftRelocalizer?: DriftRelocalizer;

  private spatialCard?: SpatialControlCard;
  private hudOverlay?: DesktopHudOverlay;
  private homeOverlay?: MainHomeOverlay;
  private settingsOverlay?: SettingsOverlay;

  private screenState: AppScreenState = 'home';
  private mode: SlamRunMode = 'idle';
  private minimapMode: MinimapOrientationMode = INITIAL_MINIMAP_MODE;
  private webxrSupported = false;
  private checkingWebXRSupport = true;
  private hudThrottleAccum = 0;
  private pendingCardPlacementFrames = 0;
  private endingSessionPromise: Promise<void> | null = null;
  private isLaunchingSession = false;
  private scanRecorder?: ScanRecorder;
  private recordingGeneration = 0;
  private recordingReferenceSpace?: XRReferenceSpace;
  private readonly onRecordingReset = (event: XRReferenceSpaceEvent) => {
    if (!event.transform) {
      const locked = this.slamMapper?.isMapLocked() ?? false;
      this.slamMapper?.resetMap();
      this.slamMapper?.setMapLocked(locked);
      this.edgeExtractor?.reset();
      this.pathTrail?.reset();
      this.anchorManager?.clearAll();
      this.driftRelocalizer?.reset();
      this.resetDepthTiming();
    }
    this.scanRecorder?.recordEvent('reference-space-reset', {
      transform: event.transform ? Array.from(event.transform.matrix) : null,
    });
  };

  private lastMotion: MotionGateSnapshot = {
    angularSpeedDegPerSec: 0,
    linearSpeedMps: 0,
    fastTurningGated: false,
    hasMeaningfulMotion: false,
    forwardXZ: { x: 0, z: -1 },
    mapSpaceCameraPos: new THREE.Vector3(0, 0, 0),
  };

  private onContextLost?: (e: Event) => void;
  private onContextRestored?: () => void;
  private readonly onViewportResize = () => this.handleViewportChange();

  async init() {
    const renderer = xb.core.renderer;
    const scene = xb.core.scene;

    if (renderer instanceof THREE.WebGLRenderer) {
      renderer.outputColorSpace = THREE.SRGBColorSpace;
      renderer.toneMapping = THREE.ACESFilmicToneMapping;
      renderer.toneMappingExposure = 1.05;
      renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));

      this.onContextLost = (e: Event) => {
        e.preventDefault();
        this.hudOverlay?.showToast('WebGL 컨텍스트가 일시 중단되었습니다. 복구를 기다리는 중...');
      };
      this.onContextRestored = () => {
        this.hudOverlay?.showToast('WebGL 컨텍스트가 복구되었습니다.');
      };
      renderer.domElement.addEventListener('webglcontextlost', this.onContextLost);
      renderer.domElement.addEventListener('webglcontextrestored', this.onContextRestored);
    }

    // Keep transparent background so live AR camera passthrough is NEVER blocked
    scene.background = null;
    scene.fog = null;

    const hemi = new THREE.HemisphereLight(0xe2e8f0, 0x334155, 1.8);
    this.add(hemi);
    const keyLight = new THREE.DirectionalLight(0xffffff, 1.4);
    keyLight.position.set(1.5, 4.0, 2.0);
    this.add(keyLight);

    // 1. Unified MapRoot Group (shifts rigidly during drift relocalization)
    this.mapRoot.name = 'SlamMapRoot';
    this.add(this.mapRoot);

    // 2. 5-Layer Drift Relocalizer & Origin Anchor Controller
    this.driftRelocalizer = new DriftRelocalizer(this.mapRoot, (info) => {
      if (this.screenState !== 'scanning') return;
      this.scanRecorder?.recordEvent('map-correction', info);
      const reasonText =
        info.reason === 'manual'
          ? '수동 위치·방향 재보정 완료'
          : info.reason === 'origin-anchor'
            ? '원점 앵커 기준 공간 드리프트 보정'
            : info.reason === 'reference-reset'
              ? 'WebXR 기준 공간 변경 반영'
              : '재관측한 바닥과 벽으로 지도 위치 보정';
      this.hudOverlay?.showToast(
        `${reasonText} (오차 ${info.lastErrorMeters.toFixed(2)}m · ${info.lastErrorDeg.toFixed(1)}°)`,
      );
    }, (id) => {
      this.scanRecorder?.recordEvent('map-revisit', { id });
      this.hudOverlay?.showToast('이전에 스캔한 구역에 돌아왔습니다.');
    });

    // 3. Pure WebXR SLAM Plane & Mesh Mapper (1:1 XRPlane Map + lastChangedTime gating)
    this.slamMapper = new ProgressiveSlamMapper({
      onFirstStableHit: (mapPoint) => {
        const dist = this.pathTrail?.getTotalDistance() ?? 0;
        void this.driftRelocalizer?.ensureOriginAnchor(mapPoint, xb.core.camera, dist);
      },
      onPlaneLocked: (id, center) => {
        const dist = this.pathTrail?.getTotalDistance() ?? 0;
        this.driftRelocalizer?.registerLandmark(id, center, dist);
      },
      onPlaneTrackingChange: (id, reason, replacementId) => {
        this.scanRecorder?.recordEvent('plane-tracking', { id, reason, replacementId });
      },
    });
    this.slamMapper.setGridOpacity(INITIAL_GRID_OPACITY);
    this.mapRoot.add(this.slamMapper);

    // 4. Exact Plane-to-Plane Intersection Edge Extractor (runs ONLY on plane topology change)
    this.edgeExtractor = new PlaneIntersectionEdgeExtractor();
    this.mapRoot.add(this.edgeExtractor);

    // 5. 6DoF Camera Path Trail Visualizer (MapRoot space)
    this.pathTrail = new PathTrailVisualizer();
    this.mapRoot.add(this.pathTrail);

    // 6. Composite Spatial Anchor Pin Manager (MapRoot space)
    this.anchorManager = new AnchorPinManager();
    this.mapRoot.add(this.anchorManager);

    // 7. XR Blocks 3D Spatial Control Card (fallback for headsets without dom-overlay)
    this.spatialCard = new SpatialControlCard(INITIAL_GRID_OPACITY, {
      onGridOpacityChange: (val) => this.handleGridOpacityChange(val, 'spatial'),
      onToggleMapLock: () => this.handleToggleMapLock(),
      onRecalibratePose: () => this.handleRecalibratePose(),
      onResetMap: () => this.handleResetMap(false),
      onClearAnchors: () => this.handleClearAnchors(),
      onReturnHome: () => this.handleReturnHome(),
    });
    this.spatialCard.setVisible(false);
    this.add(this.spatialCard.card);

    // 8. Live WebXR AR 2D DOM-Overlay HUD
    this.hudOverlay = new DesktopHudOverlay(
      INITIAL_GRID_OPACITY,
      this.minimapMode,
      {
        onReturnHome: () => this.handleReturnHome(),
        onOpenSettings: () => this.handleOpenSettings('scanning'),
        onFinishSession: () => this.handleFinishSession(),
        onToggleMinimapMode: () => this.handleToggleMinimapMode(),
        onGridOpacityChange: (val) => this.handleGridOpacityChange(val, 'hud'),
        onToggleEdgeDetection: () => this.handleToggleEdgeDetection(),
        onToggleMapLock: () => this.handleToggleMapLock(),
        onRecalibratePose: () => this.handleRecalibratePose(),
        onPinAtCrosshair: () => void this.handlePinAtCrosshair(),
        onClearAnchors: () => this.handleClearAnchors(),
        onResetMap: () => this.handleResetMap(false),
        onMarkScanProblem: () => {
          const recorded = this.scanRecorder?.recordEvent('problem-marker');
          this.hudOverlay?.showToast(recorded
            ? '현재 시점을 스캔 기록에 표시했습니다.'
            : '스캔 기록 상태를 확인해 주세요.');
        },
      },
    );

    // 9. Main Home & Full Map Summary Overlay (Initial Screen)
    this.homeOverlay = new MainHomeOverlay(
      INITIAL_GRID_OPACITY,
      this.minimapMode,
      {
        onGridOpacityChange: (val) => this.handleGridOpacityChange(val, 'home'),
        onSelectMinimapMode: (mode) => this.handleSelectMinimapMode(mode),
        onOpenSettings: () => this.handleOpenSettings('home'),
        onBackToHome: () => this.handleBackToHomeFromFinished(),
        onLaunchAR: () => void this.handleLaunchAR(),
        onLaunchSimulator: () => void this.handleLaunchSimulator(),
        onResetMap: () => this.handleResetMap(true),
        onFinishSession: () => this.handleFinishSession(),
      },
    );

    // 10. Dedicated Settings Overlay (works from Main AND inside live AR Scan)
    this.settingsOverlay = new SettingsOverlay(
      INITIAL_GRID_OPACITY,
      this.minimapMode,
      {
        onClose: () => this.handleCloseSettings(),
        onReturnHome: () => this.handleReturnHome(),
        onSelectMinimapMode: (mode) => this.handleSelectMinimapMode(mode),
        onGridOpacityChange: (val) => this.handleGridOpacityChange(val, 'settings'),
        onToggleEdgeDetection: () => this.handleToggleEdgeDetection(),
        onToggleMapLock: () => this.handleToggleMapLock(),
        onResetMap: () => this.handleResetMap(this.screenState !== 'scanning'),
        onSupplementalScanChange: depth => this.setNextScanOptions({ depth }),
        onRecordingChange: recording => this.setNextScanOptions({ recording }),
      },
    );

    // Enforce initial screen state = Main ('home')
    this.screenState = 'home';
    this.syncOverlayVisibility();

    // Detect WebXR immersive-ar support
    await this.detectWebXRSupport();
    this.checkingWebXRSupport = false;
    this.homeOverlay?.showSimulator(!this.webxrSupported && !/Android|iPad|iPhone|Mobile/i.test(navigator.userAgent));

    if (xb.core.xrButton?.domElement) {
      xb.core.xrButton.domElement.style.display = 'none';
    }

    this.ensureDomOverlayBound();

    // Listen to WebXRSessionManager ready / error events so Android support status stays accurate
    const sessionManager = xb.core.webXRSessionManager;
    if (sessionManager) {
      sessionManager.addEventListener(xb.WebXRSessionEventType.READY, () => {
        this.webxrSupported = true;
        this.homeOverlay?.showSimulator(false);
        this.ensureDomOverlayBound();
        this.refreshHomeOverview(xb.core.camera);
      });
      sessionManager.addEventListener(xb.WebXRSessionEventType.SESSION_ERROR, ({ error }) => {
        this.isLaunchingSession = false;
        this.launchOptions = undefined;
        this.homeOverlay?.setBusy(false);
        this.screenState = 'home';
        this.syncOverlayVisibility();
        const denied = error instanceof DOMException && (error.name === 'NotAllowedError' || error.name === 'SecurityError');
        this.homeOverlay?.showNotice(denied
          ? 'AR 카메라 접근이 거부됐습니다. Chrome 사이트 권한을 확인한 뒤 다시 눌러주세요.'
          : 'AR 카메라 세션을 시작하지 못했습니다. Google Play Services for AR과 브라우저의 AR 지원을 확인해 주세요.');
        this.refreshHomeOverview(xb.core.camera);
      });
    }

    window.addEventListener('resize', this.onViewportResize);
    window.addEventListener('orientationchange', this.onViewportResize);
    this.refreshHomeOverview(xb.core.camera);
  }

  /**
   * Single source of truth for DOM overlay visibility across Main / Scan / Finished / Settings.
   * Ensures Scan screen ALWAYS displays `← 메인`, `⚙ 설정`, and the top-right 2D minimap.
   */
  private syncOverlayVisibility() {
    const isScanning = this.screenState === 'scanning';
    this.homeOverlay?.setVisible(!isScanning);
    this.hudOverlay?.setVisible(isScanning);
  }

  private async detectWebXRSupport() {
    try {
      if (navigator.xr && typeof navigator.xr.isSessionSupported === 'function') {
        this.webxrSupported = await navigator.xr.isSessionSupported('immersive-ar');
      }
    } catch {
      this.webxrSupported = false;
    }
  }

  private setNextScanOptions(change: Partial<ScanOptions>) {
    saveScanOptions({ ...scanOptions(), ...change });
    this.ensureDomOverlayBound();
  }

  private ensureDomOverlayBound() {
    const overlayRoot = document.getElementById('slam-dom-overlay-root');
    const sessionOptions = xb.core.webXRSessionManager?.getSessionOptions() as
      | (XRSessionInit & { domOverlay?: { root: Element } })
      | undefined;
    configureScanSession(sessionOptions, overlayRoot, scanOptions().depth);
  }

  private handleViewportChange() {
    if (this.screenState === 'scanning') {
      this.pushLiveTelemetry(xb.core.camera);
    } else {
      this.refreshHomeOverview(xb.core.camera);
    }
  }

  onXRSessionStarted(session?: XRSession) {
    if (xb.core.simulatorRunning) {
      this.onSimulatorStarted();
      return;
    }

    this.isLaunchingSession = false;
    this.endingSessionPromise = null;
    this.homeOverlay?.setBusy(false);
    this.settingsOverlay?.close();

    this.mode = 'webxr';
    this.beginScan(session);
    this.screenState = 'scanning';
    this.syncOverlayVisibility();

    xb.core.scene.background = null;
    xb.core.scene.fog = null;

    const domOverlayActive = Boolean(
      (session as (XRSession & { domOverlayState?: { type?: string } }) | undefined)
        ?.domOverlayState,
    );
    this.spatialCard?.setVisible(!domOverlayActive);
    this.pendingCardPlacementFrames = domOverlayActive ? 0 : 8;

    this.slamMapper?.resetMap();
    this.surfaceObservations.reset();
    this.resetDepthTiming();
    this.edgeExtractor?.reset();
    if (this.edgeExtractor) this.edgeExtractor.userData.lastSyncedVer = -1;
    this.pathTrail?.reset();
    this.anchorManager?.clearAll();
    this.driftRelocalizer?.reset();

    if (session) {
      this.checkpoint.start(session);
      if (this.activeOptions.depth && this.measurements?.depthStatus !== '미허용') void this.surfaceObservations.attachSession(session);
      void this.slamMapper?.attachXRSession(session);
      this.driftRelocalizer?.attachReferenceSpace(xb.core.renderer.xr?.getReferenceSpace?.());
    }
    this.startScanRecording(session);

    // Render 2D minimap and HUD immediately on frame 0 so it never starts blank
    this.hudThrottleAccum = 0;
    this.pushLiveTelemetry(xb.core.camera);

    this.hudOverlay?.showToast(
      domOverlayActive
        ? 'WebXR AR 카메라 시작 · 모서리·바닥을 비추며 천천히 이동하세요'
        : 'WebXR AR 모드 · 3D 패널에서 메인 메뉴 및 설정을 조작할 수 있습니다',
    );
  }

  onSimulatorStarted() {
    if (this.mode === 'simulator' && this.screenState === 'scanning') return;
    this.isLaunchingSession = false;
    this.homeOverlay?.setBusy(false);
    this.settingsOverlay?.close();

    this.mode = 'simulator';
    this.beginScan();
    this.screenState = 'scanning';
    this.syncOverlayVisibility();

    xb.core.scene.background = null;
    xb.core.scene.fog = null;

    this.spatialCard?.setVisible(true);
    this.slamMapper?.resetMap();
    this.resetDepthTiming();
    this.edgeExtractor?.reset();
    if (this.edgeExtractor) this.edgeExtractor.userData.lastSyncedVer = -1;
    this.pathTrail?.reset();
    this.driftRelocalizer?.reset();

    this.startScanRecording();
    this.hudThrottleAccum = 0;
    this.pushLiveTelemetry(xb.core.camera);
    this.hudOverlay?.showToast('XR 시뮬레이터 미리보기 모드');
  }

  onXRSessionEnded() {
    // Guard against stale end events if a fresh XR session is already presenting
    if (xb.core.renderer.xr?.getSession?.()) {
      return;
    }

    void this.finishScanRecording('session-end');
    this.isLaunchingSession = false;
    this.endingSessionPromise = null;
    this.homeOverlay?.setBusy(false);
    this.mode = 'idle';
    this.slamMapper?.detachXRSession();
    this.surfaceObservations.detach();
    this.checkpoint.stop();
    this.driftRelocalizer?.detachReferenceSpace();
    this.spatialCard?.setVisible(false);
    this.settingsOverlay?.close();

    // Always return cleanly to Main / Summary with the scanned 2D map preserved
    if (this.screenState === 'scanning') {
      this.screenState = 'finished';
    }
    this.syncOverlayVisibility();
    this.refreshHomeOverview(xb.core.camera);
  }

  onSelectEnd(event: xb.SelectEvent) {
    if (this.screenState !== 'scanning' || this.settingsOverlay?.isOpen()) return;

    const target = event?.target ?? event?.surface;
    if (
      target &&
      this.spatialCard &&
      xb.objectIsDescendantOf(target, this.spatialCard.card)
    ) {
      return;
    }

    const controller = event?.source?.controller;
    if (controller && this.slamMapper) {
      _mat4.identity().extractRotation(controller.matrixWorld);
      _rayOrigin.setFromMatrixPosition(controller.matrixWorld);
      _rayDir.set(0, 0, -1).applyMatrix4(_mat4).normalize();

      const hit = this.slamMapper.raycastMappedFromRay(_rayOrigin, _rayDir);
      if (hit) {
        void this.dropAnchorAtHit(hit);
        return;
      }
    }

    const centerHit = this.slamMapper?.getCurrentHoverHit();
    if (centerHit) {
      void this.dropAnchorAtHit(centerHit);
    }
  }

  private handleOpenSettings(from: 'home' | 'scanning') {
    const telemetry = this.buildTelemetry(xb.core.camera);
    this.settingsOverlay?.open(from, telemetry);
  }

  private handleCloseSettings() {
    const returnTo = this.settingsOverlay?.getOpenedFrom() ?? 'home';
    this.settingsOverlay?.close();

    if (returnTo === 'scanning' && (this.mode === 'webxr' || this.mode === 'simulator')) {
      this.screenState = 'scanning';
      this.syncOverlayVisibility();
      this.pushLiveTelemetry(xb.core.camera);
    } else {
      if (this.screenState === 'scanning') {
        this.screenState = 'home';
      }
      this.syncOverlayVisibility();
      this.refreshHomeOverview(xb.core.camera);
    }
  }

  private handleBackToHomeFromFinished() {
    this.settingsOverlay?.close();
    this.screenState = 'home';
    this.syncOverlayVisibility();
    this.refreshHomeOverview(xb.core.camera);
  }

  private handleSelectMinimapMode(mode: MinimapOrientationMode) {
    this.minimapMode = mode;
    const telemetry = this.buildTelemetry(xb.core.camera);
    this.settingsOverlay?.sync(telemetry);
    if (this.screenState === 'scanning') {
      this.pushLiveTelemetry(xb.core.camera);
    } else {
      this.refreshHomeOverview(xb.core.camera);
    }
  }

  private handleToggleMinimapMode() {
    this.minimapMode = this.minimapMode === 'heading-up' ? 'north-up' : 'heading-up';
    const telemetry = this.buildTelemetry(xb.core.camera);
    this.settingsOverlay?.sync(telemetry);
    this.pushLiveTelemetry(xb.core.camera);
    this.hudOverlay?.showToast(
      this.minimapMode === 'heading-up'
        ? '2D 지도: 시선 기준 회전 (Heading-Up)'
        : '2D 지도: 북쪽 고정 (North-Up)',
    );
  }

  private endActiveXRSessionSafely() {
    const activeSession = xb.core.renderer.xr?.getSession?.();
    if (!activeSession || this.endingSessionPromise) return;

    this.homeOverlay?.setBusy(true, 'AR 세션 정리 중...');
    this.endingSessionPromise = activeSession
      .end()
      .catch(() => undefined)
      .finally(() => {
        this.endingSessionPromise = null;
        this.isLaunchingSession = false;
        this.homeOverlay?.setBusy(false);
        this.refreshHomeOverview(xb.core.camera);
      });
  }

  private handleReturnHome() {
    void this.finishScanRecording('home');
    this.settingsOverlay?.close();
    this.screenState = 'home';
    this.spatialCard?.setVisible(false);
    this.syncOverlayVisibility();
    this.endActiveXRSessionSafely();
    this.refreshHomeOverview(xb.core.camera);
  }

  private handleFinishSession() {
    void this.finishScanRecording('finish');
    this.settingsOverlay?.close();
    this.screenState = 'finished';
    this.spatialCard?.setVisible(false);
    this.syncOverlayVisibility();
    this.endActiveXRSessionSafely();
    this.refreshHomeOverview(xb.core.camera);
  }

  private async handlePinAtCrosshair() {
    if (!this.slamMapper || this.screenState !== 'scanning') return;
    const hit = this.slamMapper.getCurrentHoverHit();
    if (!hit) {
      this.hudOverlay?.showToast('조준 위치에 인식된 평면이 없습니다. 바닥이나 벽을 먼저 스캔하세요.');
      return;
    }
    await this.dropAnchorAtHit(hit);
  }

  private async dropAnchorAtHit(
    hit: NonNullable<ReturnType<ProgressiveSlamMapper['getCurrentHoverHit']>>,
  ) {
    if (!this.anchorManager) return;
    const pin = await this.anchorManager.placeAnchor(hit, xb.core.camera);
    this.driftRelocalizer?.registerLandmark(
      pin.id,
      pin.position,
      this.pathTrail?.getTotalDistance() ?? 0,
    );
    const segText =
      pin.distanceFromPrev !== null ? ` · 이전 앵커와 ${pin.distanceFromPrev.toFixed(2)}m` : '';
    this.hudOverlay?.showToast(
      `앵커 #${pin.index} 고정 (${pin.surfaceLabel} · 거리 ${pin.distanceFromCamera.toFixed(2)}m${segText})`,
    );
  }

  private handleGridOpacityChange(
    opacity: number,
    source: 'hud' | 'spatial' | 'home' | 'settings',
  ) {
    this.slamMapper?.setGridOpacity(opacity);
    if (source !== 'spatial') this.spatialCard?.syncOpacity(opacity);
    if (source !== 'hud') this.hudOverlay?.syncOpacity(opacity);
    if (source !== 'settings' && this.settingsOverlay?.isOpen()) {
      this.settingsOverlay.sync(this.buildTelemetry(xb.core.camera));
    }
    if (source !== 'home' && this.screenState !== 'scanning') {
      this.refreshHomeOverview(xb.core.camera);
    }
  }

  private handleToggleMapLock() {
    if (!this.slamMapper) return;
    const next = !this.slamMapper.isMapLocked();
    this.slamMapper.setMapLocked(next);
    this.scanRecorder?.recordEvent('map-lock', { locked: next });
    if (this.settingsOverlay?.isOpen()) {
      this.settingsOverlay.sync(this.buildTelemetry(xb.core.camera));
    }
    this.hudOverlay?.showToast(
      next
        ? '스캔 잠금 ON · 기존 지도를 고정하고 위치·방향 추적만 유지합니다'
        : '스캔 잠금 OFF · 미탐색 구역 이동 시 지도가 계속 확장됩니다',
    );
  }

  private handleRecalibratePose() {
    if (!this.driftRelocalizer) return;
    this.scanRecorder?.recordEvent('manual-recalibration');
    if (!this.driftRelocalizer.recalibrateNow(xb.core.camera)) {
      this.hudOverlay?.showToast('현재 원점 앵커에서 적용할 위치 차이를 확인하지 못했습니다.');
    }
  }

  private handleClearAnchors() {
    this.anchorManager?.clearAll();
    this.hudOverlay?.showToast('배치된 모든 공간 앵커를 삭제했습니다.');
  }

  private handleToggleEdgeDetection() {
    if (!this.edgeExtractor) return;
    const next = !this.edgeExtractor.isEnabled();
    this.edgeExtractor.setEnabled(next);
    if (this.settingsOverlay?.isOpen()) {
      this.settingsOverlay.sync(this.buildTelemetry(xb.core.camera));
    }
    this.hudOverlay?.showToast(
      next
        ? '평면 교선 모서리 엣지(바닥·벽·계단) 표시 ON'
        : '평면 교선 모서리 엣지 표시 OFF',
    );
  }

  private resetDepthTiming() {
    this.depthProcessingMs = 0;
    this.depthSubmissionMs = 0;
    this.depthWorkerMs = 0;
    this.depthResultLatencyMs = 0;
  }

  private handleResetMap(refreshHome: boolean) {
    this.resetDepthTiming();
    this.checkpoint.clear();
    this.surfaceObservations.reset();
    this.scanRecorder?.recordEvent('map-reset');
    this.slamMapper?.resetMap();
    this.edgeExtractor?.reset();
    if (this.edgeExtractor) this.edgeExtractor.userData.lastSyncedVer = -1;
    this.pathTrail?.reset();
    this.anchorManager?.clearAll();
    this.driftRelocalizer?.reset();
    if (refreshHome || this.screenState !== 'scanning') {
      this.refreshHomeOverview(xb.core.camera);
    } else {
      this.pushLiveTelemetry(xb.core.camera);
      this.hudOverlay?.showToast('공간 지도를 초기화했습니다. 이동하며 새로 스캔하세요.');
    }
  }

  /**
   * Launches real WebXR AR synchronously inside the user's tap gesture on Android
   * (no `await` before requestSession so Chrome never rejects with SecurityError).
   * Never falls into Simulator on WebXR-capable Android devices.
   */
  private handleLaunchAR() {
    if (this.isLaunchingSession || this.endingSessionPromise) return;

    if (!window.isSecureContext) {
      this.homeOverlay?.showNotice('AR 카메라에는 HTTPS 또는 휴대폰의 localhost 접속이 필요합니다.');
      return;
    }
    if (this.checkingWebXRSupport) {
      this.homeOverlay?.showNotice('AR 카메라 지원을 확인 중입니다. 잠시 후 다시 눌러주세요.');
      return;
    }

    this.ensureDomOverlayBound();

    const sessionManager = xb.core.webXRSessionManager;
    if (sessionManager?.isXRSupported()) {
      this.isLaunchingSession = true;
      this.homeOverlay?.setBusy(true, 'AR 카메라 여는 중...');
      try {
        this.launchOptions = scanOptions();
        sessionManager.startSession();
        return;
      } catch (err) {
        this.launchOptions = undefined;
        console.error('Failed to start WebXR AR session directly:', err);
        this.isLaunchingSession = false;
        this.homeOverlay?.setBusy(false);
        this.homeOverlay?.showNotice(
          'AR 세션이 정리되는 중입니다. 잠시 후 다시 "AR 카메라 스캔 시작"을 눌러주세요.',
        );
        return;
      }
    }

    if (this.webxrSupported) {
      this.homeOverlay?.showNotice('AR 카메라를 준비 중입니다. 잠시 후 다시 눌러주세요.');
      return;
    }

    this.homeOverlay?.showNotice('이 기기 또는 브라우저에서 WebXR AR을 사용할 수 없습니다. ARCore 지원 기기의 Chrome에서 열어주세요.');
  }

  private async handleLaunchSimulator() {
    if (this.isLaunchingSession || this.endingSessionPromise) return;
    if (xb.core.simulatorRunning) {
      this.onSimulatorStarted();
      return;
    }
    this.isLaunchingSession = true;
    this.homeOverlay?.setBusy(true);
    try {
      await xb.core.startSimulator();
    } catch (error) {
      console.error('Failed to start the XR simulator:', error);
      this.homeOverlay?.showNotice('데스크톱 시뮬레이터를 시작하지 못했습니다.');
    } finally {
      this.isLaunchingSession = false;
      this.homeOverlay?.setBusy(false);
    }
  }

  private beginScan(session?: XRSession) {
    void this.finishScanRecording('restart');
    this.activeOptions = this.launchOptions ?? scanOptions();
    this.launchOptions = undefined;
    const features = (session as (XRSession & { enabledFeatures?: readonly string[] }) | undefined)?.enabledFeatures;
    const depthStatus = !this.activeOptions.depth ? 'OFF' : this.mode === 'simulator' ? '시뮬레이터'
      : !features ? '허용 미확인' : features.includes('depth-sensing') ? '허용' : '미허용';
    this.measurements = new ScanMeasurements(performance.now(), this.activeOptions, scanBuildId(), depthStatus,
      this.activeOptions.recording ? 'ON' : 'OFF', this.mode === 'simulator');
  }

  private startScanRecording(session?: XRSession) {
    const generation = ++this.recordingGeneration;
    if (!this.activeOptions.recording) {
      this.hudOverlay?.setRecordingStatus('상세 기록 OFF');
      this.spatialCard?.setRecordingStatus('상세 기록 OFF');
      return;
    }
    try {
      this.scanRecorder = new ScanRecorder(this.mode, session, (message, status) => {
        if (generation !== this.recordingGeneration) return;
        if (this.measurements) this.measurements.recordingStatus = status;
        if (this.screenState === 'finished') this.refreshHomeOverview(xb.core.camera);
        this.hudOverlay?.setRecordingStatus(message);
        this.spatialCard?.setRecordingStatus(message);
        if (message.includes('중단') || message.includes('한도')) this.hudOverlay?.showToast(message);
      }, this.activeOptions);
      this.scanRecorder.recordEvent('supplemental-mode', { enabled: this.activeOptions.depth });
    } catch (error) {
      if (this.measurements) this.measurements.recordingStatus = '시작 실패';
      this.spatialCard?.setRecordingStatus('기록 시작 실패');
      this.hudOverlay?.setRecordingStatus(`기록 시작 실패 · ${String(error)}`);
    }
  }

  private async finishScanRecording(reason: string) {
    const recorder = this.scanRecorder;
    this.scanRecorder = undefined;
    this.recordingReferenceSpace?.removeEventListener('reset', this.onRecordingReset);
    this.recordingReferenceSpace = undefined;
    this.measurements?.publish();
    if (!recorder) return;
    await recorder.finish(reason, this.measurements?.snapshot());
    this.homeOverlay?.refreshScanRecords();
  }

  update() {
    const dt = Math.min(xb.getDeltaTime() || 0.016, 0.1);
    const camera = xb.core.camera;
    const isScanning = this.screenState === 'scanning';

    if (!isScanning) return;

    // Defensive invariant #1: if WebXR session ended silently without callback, recover cleanly to Home
    if (
      this.mode === 'webxr' &&
      !xb.core.renderer.xr.isPresenting &&
      !this.endingSessionPromise &&
      !this.isLaunchingSession
    ) {
      this.onXRSessionEnded();
      return;
    }

    // Defensive invariant #2: ensure Scan HUD (`← 메인`, `⚙ 설정`, 2D minimap) NEVER disappears while scanning
    if (this.hudOverlay && !this.hudOverlay.isVisible()) {
      this.syncOverlayVisibility();
    }

    // 1. Motion analysis, fast-turn gating & Origin Anchor drift compensation
    const frame = xb.core.currentFrame;
    const frameTime = performance.now();
    const referenceSpace = xb.core.renderer.xr.getReferenceSpace?.() ?? null;
    if (referenceSpace && referenceSpace !== this.recordingReferenceSpace) {
      this.recordingReferenceSpace?.removeEventListener('reset', this.onRecordingReset);
      this.recordingReferenceSpace = referenceSpace;
      referenceSpace.addEventListener('reset', this.onRecordingReset);
    }
    if (this.mode === 'webxr' && referenceSpace) this.driftRelocalizer?.attachReferenceSpace(referenceSpace);
    if (frame && referenceSpace && this.slamMapper && this.checkpoint.waiting) {
      const resumed = this.checkpoint.restore(frame, referenceSpace);
      if (resumed) {
        this.driftRelocalizer?.alignMap(resumed.transform);
        this.slamMapper.restoreCheckpointPlanes(resumed.planes);
        this.scanRecorder?.recordEvent('checkpoint-restored', { planes: resumed.planes });
        this.hudOverlay?.showToast('이전 공간 지도를 이어서 스캔합니다.');
      } else if (!this.checkpoint.waiting) {
        this.hudOverlay?.showToast('이전 지도의 위치를 찾지 못해 새 스캔을 시작합니다.');
      }
    }
    const viewer = frame && referenceSpace ? frame.getViewerPose(referenceSpace) : null;
    const validViewer = this.mode === 'simulator' || Boolean(viewer && !viewer.emulatedPosition);
    if (this.driftRelocalizer && validViewer) {
      this.lastMotion = this.driftRelocalizer.update(
        dt,
        camera,
        this.mode === 'webxr',
        this.pathTrail?.getTotalDistance() ?? 0,
        frame && referenceSpace && !this.slamMapper?.isMapLocked()
          ? () => this.slamMapper?.getPlaneAlignmentObservations(frame, referenceSpace) ?? []
          : undefined,
      );
    }

    // Place 3D SpatialControlCard right in front of XR camera if dom-overlay wasn't granted
    if (this.pendingCardPlacementFrames > 0 && this.spatialCard && this.mode === 'webxr') {
      this.pendingCardPlacementFrames--;
      if (this.pendingCardPlacementFrames === 0) {
        this.spatialCard.placeInFrontOfCamera(camera);
      }
    }

    // 2. Pure WebXR AR Plane & Mesh Sync (1:1 Map + lastChangedTime gating)
    if (this.slamMapper && !this.checkpoint.waiting) {
      const simPlanes = this.mode === 'simulator' ? (xb.world?.planes?.get() ?? []) : undefined;
      this.slamMapper.updateSlam(
        camera,
        true,
        this.driftRelocalizer?.isRecentlyRelocalized() ?? false,
        xb.core.currentFrame,
        simPlanes,
      );

    }

    // 4. Record 6DoF Trajectory Trail in MapRoot frame
    if (validViewer && !this.checkpoint.waiting) this.pathTrail?.sampleMapPosition(this.lastMotion.mapSpaceCameraPos);

    // 5. Animate Anchor Pins & Distance Labels
    this.anchorManager?.updateAnchors(dt, camera);
    const mainStart = performance.now();
    if (this.slamMapper?.drainDepthResult()) this.depthProcessingMs = this.depthSubmissionMs + performance.now() - mainStart;
    if (frame && referenceSpace && this.activeOptions.depth && !this.checkpoint.waiting && this.slamMapper?.depthSampleReady && !this.lastMotion.fastTurningGated) {
      const observation = this.surfaceObservations.sample(frame, referenceSpace, this.mapRoot.matrixWorld);
      if (observation) {
        if (observation.grids.length && this.measurements?.depthStatus === '허용 미확인') this.measurements.depthStatus = '허용';
        const recorder = this.scanRecorder;
        const mode = this.slamMapper.updateLiveDepth(observation.grids, observation.timeMs, recorder?.wantsDepthInput ?? false, (native, workerMs, gridsJson) => {
          this.depthWorkerMs = workerMs;
          this.depthResultLatencyMs = performance.now() - observation.timeMs;
          if (recorder === this.scanRecorder) recorder?.recordDepthSample(observation, native, gridsJson);
        }, () => {
          if (this.measurements) this.measurements.depthStatus = '처리 중단';
          this.hudOverlay?.showToast('깊이 계산이 중단되어 기기 평면으로 스캔을 계속합니다.');
          this.scanRecorder?.recordEvent('depth-worker-error');
        });
        this.depthSubmissionMs = performance.now() - observation.timeMs;
        if (mode === 'inline') this.depthProcessingMs = this.depthSubmissionMs;
      }
    }
    if (this.edgeExtractor && this.slamMapper) {
      const version = this.slamMapper.getTopologyVersion();
      if (version !== this.edgeExtractor.userData.lastSyncedVer) {
        this.edgeExtractor.userData.lastSyncedVer = version;
        this.edgeExtractor.syncFromPlanes(this.slamMapper.getStructuralPlaneInputs(), version);
      }
    }
    if (frame && referenceSpace && this.slamMapper) {
      this.checkpoint.save(frame, referenceSpace, this.mapRoot.matrixWorld, () => this.slamMapper?.checkpointPlanes() ?? []);
    }

    if (frame && this.mode === 'webxr' && this.slamMapper) {
      this.measurements?.frame(frameTime, this.slamMapper.getTopologyVersion(), this.observedSources, this.largestWall);
    }
    if (this.scanRecorder) {
      if (!this.checkpoint.waiting) this.scanRecorder.captureFrame(
        xb.core.currentFrame,
        referenceSpace,
        () => this.buildTelemetry(camera),
        this.mapRoot.matrixWorld.elements,
        this.measurements?.frameIntervalMs,
      );
    }

    // 6. Throttled HUD & Spatial Card Telemetry (~15 Hz)
    this.hudThrottleAccum += dt;
    if (this.hudThrottleAccum >= 0.066) {
      this.hudThrottleAccum = 0;
      this.pushLiveTelemetry(camera);
    }
  }

  private buildTelemetry(camera: THREE.Camera): SlamTelemetry {
    const session = xb.core.renderer.xr?.getSession?.() as (XRSession & { enabledFeatures?: readonly string[] }) | null | undefined;
    const features = session?.enabledFeatures;
    const projection = session && xb.core.renderer.xr.getCamera().cameras[0]?.projectionMatrix.elements;
    const horizontalFov = projection && projection[0] > 0 ? Math.atan((1 + projection[8]) / projection[0]) + Math.atan((1 - projection[8]) / projection[0]) : undefined;
    const featureStatus = this.checkpoint.waiting ? '이전 지도 앵커 찾는 중' : this.mode !== 'webxr' ? '시뮬레이터' : features
      ? [['plane-detection', '평면'], ['mesh-detection', '메시'], ['depth-sensing', '깊이'], ['hit-test', '히트 테스트']]
        .filter(([feature]) => features.includes(feature)).map(([, label]) => label).join(' · ') || '관측 기능 미허용'
      : '기능 허용 정보 미제공';
    const stats = this.slamMapper?.getAggregateStats() ?? {
      planeCount: 0,
      lockedPlaneCount: 0,
      wallCount: 0,
      stepCount: 0,
      totalAreaM2: 0,
      avgConfidence: 0,
    };
    const reloc = this.driftRelocalizer?.getStats() ?? {
      relocalizationCount: 0,
      lastErrorMeters: 0,
      lastErrorDeg: 0,
      angularSpeedDegPerSec: 0,
    };

    const camPos =
      this.screenState === 'scanning'
        ? this.lastMotion.mapSpaceCameraPos
        : camera.getWorldPosition(_fallbackCamPos);
    const forwardXZ =
      this.screenState === 'scanning'
        ? this.lastMotion.forwardXZ
        : extractHorizontalForwardXZ(camera, 0);

    return {
      screenState: this.screenState,
      trackingState: this.slamMapper?.getTrackingState() ?? 'Searching',
      mode: this.mode,
      minimapMode: this.minimapMode,
      planeCount: stats.planeCount,
      lockedPlaneCount: stats.lockedPlaneCount,
      wallCount: stats.wallCount,
      stepCount: stats.stepCount,
      edgeSegmentCount: this.edgeExtractor?.getEdgeSegmentCount() ?? 0,
      edgeDetectionEnabled: this.edgeExtractor?.isEnabled() ?? true,
      totalAreaM2: stats.totalAreaM2,
      avgConfidence: stats.avgConfidence,
      cameraPosition: camPos,
      cameraForwardXZ: forwardXZ,
      originPosition: this.driftRelocalizer?.getOriginPosition() ?? null,
      pathDistanceM: this.pathTrail?.getTotalDistance() ?? 0,
      anchorCount: this.anchorManager?.getAnchorCount() ?? 0,
      gridOpacity: this.slamMapper?.getGridOpacity() ?? INITIAL_GRID_OPACITY,
      mapLocked: this.slamMapper?.isMapLocked() ?? false,
      fastTurningGated: this.lastMotion.fastTurningGated,
      angularSpeedDegPerSec: reloc.angularSpeedDegPerSec,
      relocalizationCount: reloc.relocalizationCount,
      lastDriftErrorM: reloc.lastErrorMeters,
      lastDriftErrorDeg: reloc.lastErrorDeg,
      webxrSupported: this.webxrSupported,
      nextScanOptions: scanOptions(),
      scanMeasurements: this.measurements?.snapshot(),
      horizontalFov,
      coverage: this.slamMapper?.getCoverage(),
      scanDiagnostics: {
        featureStatus,
        ...(this.slamMapper?.getObservationCounts() ?? { meshCount: 0, retainedPlanes: 0 }),
        surfacePoints: this.slamMapper?.depthCellCount ?? 0,
        depthWorkerMs: this.depthWorkerMs,
        depthResultLatencyMs: this.depthResultLatencyMs,
        depthProcessingMs: this.depthProcessingMs,
      },
    };
  }

  private pushLiveTelemetry(camera: THREE.Camera) {
    if (!this.slamMapper || !this.pathTrail || !this.anchorManager) return;
    const telemetry = this.buildTelemetry(camera);
    this.spatialCard?.updateTelemetry(telemetry);
    this.hudOverlay?.update(
      telemetry,
      this.slamMapper.getPlaneSnapshots(),
      this.pathTrail.getTrailPoints(),
      this.anchorManager.getAnchorSnapshots(camera),
      this.edgeExtractor?.getEdgeSegments2D(),
    );
  }

  private refreshHomeOverview(camera: THREE.Camera) {
    if (!this.slamMapper || !this.pathTrail || !this.anchorManager) return;
    const telemetry = this.buildTelemetry(camera);
    this.homeOverlay?.update(
      telemetry,
      this.slamMapper.getPlaneSnapshots(),
      this.pathTrail.getTrailPoints(),
      this.anchorManager.getAnchorSnapshots(camera),
      this.edgeExtractor?.getEdgeSegments2D(),
    );
  }

  dispose() {
    window.removeEventListener('resize', this.onViewportResize);
    window.removeEventListener('orientationchange', this.onViewportResize);
    void this.finishScanRecording('dispose');

    const renderer = xb.core.renderer;
    if (renderer instanceof THREE.WebGLRenderer) {
      if (this.onContextLost) {
        renderer.domElement.removeEventListener('webglcontextlost', this.onContextLost);
      }
      if (this.onContextRestored) {
        renderer.domElement.removeEventListener('webglcontextrestored', this.onContextRestored);
      }
    }
    this.settingsOverlay?.dispose();
    this.homeOverlay?.dispose();
    this.hudOverlay?.dispose();
    this.driftRelocalizer?.dispose();
    this.edgeExtractor?.dispose();
    this.slamMapper?.dispose();
    this.surfaceObservations.dispose();
    this.checkpoint.stop();
    this.pathTrail?.dispose();
    this.anchorManager?.dispose();
  }
}
