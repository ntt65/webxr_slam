import { liveMetrics } from '../slam/ScanMeasurements.ts';
import * as THREE from 'three';
import type {
  AnchorPinSnapshot,
  EdgeSegment2D,
  MinimapOrientationMode,
  SlamPlaneSnapshot,
  SlamTelemetry,
} from '../types.ts';
import { renderSlamMap2D } from './SlamMapCanvasRenderer.ts';

export interface DesktopHudCallbacks {
  onReturnHome: () => void;
  onOpenSettings: () => void;
  onFinishSession: () => void;
  onToggleMinimapMode: () => void;
  onGridOpacityChange: (opacity: number) => void;
  onToggleEdgeDetection: () => void;
  onToggleMapLock: () => void;
  onRecalibratePose: () => void;
  onPinAtCrosshair: () => void;
  onClearAnchors: () => void;
  onResetMap: () => void;
  onMarkScanProblem: () => void;
}

/**
 * Live WebXR AR 2D DOM-Overlay HUD:
 * - Top-left (pinned): `← 메인` + `⚙ 설정` buttons + SLAM status & compact metrics/6DoF
 * - Top-right (pinned independently): Always-visible 2D SLAM Minimap (never pushed offscreen
 *   even on narrow portrait phones or when expanded)
 * - Bottom-center: Collapsible dock with grid opacity, corner edges toggle, map lock,
 *   pose recalibration, pin anchor, clear anchors, reset, finish
 */
export class DesktopHudOverlay {
  private readonly root: HTMLDivElement;
  private readonly statusSwatch: HTMLSpanElement;
  private readonly statusLabel: HTMLSpanElement;
  private readonly planesValue: HTMLSpanElement;
  private readonly edgesValue: HTMLSpanElement;
  private readonly areaValue: HTMLSpanElement;
  private readonly relocValue: HTMLSpanElement;
  private readonly coordX: HTMLSpanElement;
  private readonly coordY: HTMLSpanElement;
  private readonly coordZ: HTMLSpanElement;

  private readonly minimapCard: HTMLDivElement;
  private readonly minimapModeBtn: HTMLButtonElement;
  private readonly minimapCanvas: HTMLCanvasElement;
  private readonly minimapCtx: CanvasRenderingContext2D;
  private minimapExpanded = false;
  private mapHalfExtent = 5;
  private overview = false;

  private readonly toastEl: HTMLDivElement;
  private toastTimeout: number | null = null;

  private readonly dockWrapper: HTMLDivElement;
  private readonly dockToggleBtn: HTMLButtonElement;
  private readonly opacityRange: HTMLInputElement;
  private readonly opacityValueEl: HTMLSpanElement;
  private readonly edgeToggleBtn: HTMLButtonElement;
  private readonly mapLockBtn: HTMLButtonElement;
  private isCollapsed = false;
  private readonly scanMetrics = document.createElement('div');
  private readonly recordingStatus = document.createElement('div');
  private readonly scanDiagnostics = document.createElement('div');

  constructor(
    initialOpacity: number,
    initialMinimapMode: MinimapOrientationMode,
    callbacks: DesktopHudCallbacks,
  ) {
    this.root = document.createElement('div');
    this.root.className = 'slam-hud-root is-hidden';

    // Top-left Pinned Telemetry & Navigation Bar (independent from top-right minimap)
    const telemetryBar = document.createElement('div');
    telemetryBar.className = 'slam-telemetry-bar';

    const navRow = document.createElement('div');
    navRow.className = 'slam-nav-row';

    const backHomeBtn = document.createElement('button');
    backHomeBtn.type = 'button';
    backHomeBtn.className = 'slam-home-back-btn';
    backHomeBtn.textContent = '← 메인';
    backHomeBtn.addEventListener('click', () => callbacks.onReturnHome());

    const settingsBtn = document.createElement('button');
    settingsBtn.type = 'button';
    settingsBtn.className = 'slam-home-back-btn slam-settings-open-btn';
    settingsBtn.textContent = '⚙ 설정';
    settingsBtn.addEventListener('click', () => callbacks.onOpenSettings());

    const statusBlock = document.createElement('div');
    statusBlock.className = 'slam-status-block';
    this.statusSwatch = document.createElement('span');
    this.statusSwatch.className = 'slam-status-swatch searching';
    this.statusLabel = document.createElement('span');
    this.statusLabel.className = 'slam-status-label';
    this.statusLabel.textContent = 'Searching';
    statusBlock.append(this.statusSwatch, this.statusLabel);

    navRow.append(backHomeBtn, settingsBtn, statusBlock);

    const metaGroup = document.createElement('div');
    metaGroup.className = 'slam-meta-group';

    this.planesValue = document.createElement('span');
    this.planesValue.className = 'slam-meta-value';
    this.planesValue.textContent = '0';

    this.edgesValue = document.createElement('span');
    this.edgesValue.className = 'slam-meta-value';
    this.edgesValue.textContent = '0';

    this.areaValue = document.createElement('span');
    this.areaValue.className = 'slam-meta-value';
    this.areaValue.textContent = '0.0 m²';

    this.relocValue = document.createElement('span');
    this.relocValue.className = 'slam-meta-value';
    this.relocValue.textContent = '0회';

    const sep = () => {
      const s = document.createElement('span');
      s.className = 'slam-meta-sep';
      s.setAttribute('aria-hidden', 'true');
      s.textContent = '·';
      return s;
    };
    const metricSpan = (label: string, valEl: HTMLElement) => {
      const wrap = document.createElement('span');
      wrap.append(document.createTextNode(`${label} `), valEl);
      return wrap;
    };

    metaGroup.append(
      metricSpan('평면', this.planesValue),
      sep(),
      metricSpan('엣지', this.edgesValue),
      sep(),
      metricSpan('면적', this.areaValue),
      sep(),
      metricSpan('보정', this.relocValue),
    );

    const poseReadout = document.createElement('div');
    poseReadout.className = 'slam-pose-readout';
    this.coordX = document.createElement('span');
    this.coordX.className = 'slam-pose-axis';
    this.coordX.textContent = '+0.00';
    this.coordY = document.createElement('span');
    this.coordY.className = 'slam-pose-axis';
    this.coordY.textContent = '+0.00';
    this.coordZ = document.createElement('span');
    this.coordZ.className = 'slam-pose-axis';
    this.coordZ.textContent = '+0.00';

    const axisPair = (axis: string, cls: string, valEl: HTMLElement) => {
      const wrap = document.createElement('span');
      const a = document.createElement('span');
      a.className = cls;
      a.textContent = `${axis}:`;
      wrap.append(a, valEl);
      return wrap;
    };

    poseReadout.append(
      axisPair('X', 'slam-axis-x', this.coordX),
      axisPair('Y', 'slam-axis-y', this.coordY),
      axisPair('Z', 'slam-axis-z', this.coordZ),
    );

    this.scanMetrics.className = 'slam-help-line';
    telemetryBar.append(navRow, metaGroup, poseReadout, this.scanMetrics);

    // Top-right ALWAYS-VISIBLE 2D SLAM Minimap (mounted independently so it can NEVER overflow)
    this.minimapCard = document.createElement('div');
    this.minimapCard.className = 'slam-minimap-card';

    const mmHeader = document.createElement('div');
    mmHeader.className = 'slam-minimap-header';
    const mmTitle = document.createElement('span');
    mmTitle.className = 'slam-minimap-title';
    mmTitle.textContent = '2D 지도';

    this.minimapModeBtn = document.createElement('button');
    this.minimapModeBtn.type = 'button';
    this.minimapModeBtn.className = 'slam-minimap-mode-btn';
    this.minimapModeBtn.textContent = initialMinimapMode === 'heading-up' ? '시선 기준' : '지도 고정';
    this.minimapModeBtn.addEventListener('click', (e) => {
      e.stopPropagation();
      callbacks.onToggleMinimapMode();
    });
    const range = document.createElement('select');
    range.className = 'slam-minimap-mode-btn';
    range.setAttribute('aria-label', '지도 표시 범위');
    for (const meters of [3, 5, 10, 20]) range.add(new Option(`반경 ${meters}m`, String(meters)));
    range.add(new Option('전체 지도', 'overview'));
    range.value = '5';
    range.addEventListener('change', () => {
      this.overview = range.value === 'overview';
      if (!this.overview) this.mapHalfExtent = Number(range.value);
    });
    mmHeader.append(mmTitle, this.minimapModeBtn, range);

    this.minimapCanvas = document.createElement('canvas');
    this.minimapCanvas.width = 320;
    this.minimapCanvas.height = 264;
    this.minimapCanvas.className = 'slam-minimap-canvas';
    this.minimapCanvas.title = '탭하여 미니맵 확대/축소';
    this.minimapCtx = this.minimapCanvas.getContext('2d')!;
    this.minimapCanvas.addEventListener('click', () => {
      this.minimapExpanded = !this.minimapExpanded;
      this.minimapCard.classList.toggle('is-expanded', this.minimapExpanded);
    });

    const mmLegend = document.createElement('div');
    mmLegend.className = 'slam-minimap-legend';
    const legendItem = (color: string, text: string) => {
      const item = document.createElement('span');
      item.className = 'slam-legend-item';
      const sw = document.createElement('span');
      sw.className = 'slam-legend-swatch';
      sw.style.backgroundColor = color;
      item.append(sw, document.createTextNode(text));
      return item;
    };
    mmLegend.append(
      legendItem('#2dd4bf', '바닥'),
      legendItem('#fb923c', '계단'),
      legendItem('#38bdf8', '벽'),
      legendItem('#fbbf24', '엣지'),
    );

    this.minimapCard.append(mmHeader, this.minimapCanvas, mmLegend);

    // Toast notification
    this.toastEl = document.createElement('div');
    this.toastEl.className = 'slam-toast';

    // Collapsible Bottom Control Dock
    this.dockWrapper = document.createElement('div');
    this.dockWrapper.className = 'slam-dock-wrapper';

    this.dockToggleBtn = document.createElement('button');
    this.dockToggleBtn.type = 'button';
    this.dockToggleBtn.className = 'slam-dock-toggle';
    this.dockToggleBtn.textContent = '▾ 컨트롤 숨기기';
    this.dockToggleBtn.addEventListener('click', () => this.toggleDock());

    const dockPanel = document.createElement('div');
    dockPanel.className = 'slam-dock-panel';

    // Opacity Slider
    const sliderGroup = document.createElement('div');
    sliderGroup.className = 'slam-slider-group';
    const sliderLabel = document.createElement('label');
    sliderLabel.className = 'slam-slider-label';
    sliderLabel.textContent = '그리드';
    sliderLabel.htmlFor = 'slam-grid-opacity';

    this.opacityRange = document.createElement('input');
    this.opacityRange.id = 'slam-grid-opacity';
    this.opacityRange.type = 'range';
    this.opacityRange.className = 'slam-range';
    this.opacityRange.min = '0';
    this.opacityRange.max = '100';
    this.opacityRange.step = '2';
    this.opacityRange.value = String(Math.round(initialOpacity * 100));

    this.opacityValueEl = document.createElement('span');
    this.opacityValueEl.className = 'slam-slider-value';
    this.opacityValueEl.textContent = `${Math.round(initialOpacity * 100)}%`;

    this.opacityRange.addEventListener('input', () => {
      const val = Number(this.opacityRange.value);
      this.opacityValueEl.textContent = `${val}%`;
      callbacks.onGridOpacityChange(val / 100);
    });
    sliderGroup.append(sliderLabel, this.opacityRange, this.opacityValueEl);

    // AR Controls
    this.edgeToggleBtn = this.makeButton('모서리 엣지: ON', 'slam-btn is-active', () =>
      callbacks.onToggleEdgeDetection(),
    );
    this.mapLockBtn = this.makeButton('스캔 잠금: OFF', 'slam-btn', () =>
      callbacks.onToggleMapLock(),
    );
    const recalBtn = this.makeButton('위치·방향 보정', 'slam-btn', () =>
      callbacks.onRecalibratePose(),
    );
    const pinBtn = this.makeButton('앵커 고정', 'slam-btn is-primary', () =>
      callbacks.onPinAtCrosshair(),
    );
    const clearPinsBtn = this.makeButton('앵커 삭제', 'slam-btn', () =>
      callbacks.onClearAnchors(),
    );
    const resetBtn = this.makeButton('초기화', 'slam-btn', () => callbacks.onResetMap());
    const markProblemBtn = this.makeButton('문제 표시', 'slam-btn', () => callbacks.onMarkScanProblem());
    this.recordingStatus.className = 'slam-help-line';
    this.scanDiagnostics.className = 'slam-help-line';
    this.recordingStatus.setAttribute('role', 'status');
    const finishBtn = this.makeButton('스캔 종료', 'slam-btn is-danger', () =>
      callbacks.onFinishSession(),
    );

    const helpLine = document.createElement('div');
    helpLine.className = 'slam-help-line';
    helpLine.textContent =
      'ARCore 평면 1:1 추적(lastChangedTime 최적화) + 바닥·벽 교선 모서리 엣지 · 화면 탭: 앵커 고정';

    dockPanel.append(
      sliderGroup,
      this.edgeToggleBtn,
      this.mapLockBtn,
      recalBtn,
      pinBtn,
      clearPinsBtn,
      resetBtn,
      finishBtn,
      markProblemBtn,
      this.recordingStatus,
      this.scanDiagnostics,
      helpLine,
    );

    this.dockWrapper.append(this.dockToggleBtn, dockPanel);
    this.root.append(telemetryBar, this.minimapCard, this.toastEl, this.dockWrapper);

    // Prevent WebXR AR select events from firing when tapping 2D DOM Overlay UI controls
    const blockXrSelect = (e: Event) => {
      e.preventDefault();
    };
    for (const el of [telemetryBar, this.minimapCard, this.dockWrapper]) {
      el.addEventListener('beforexrselect', blockXrSelect);
    }

    const mountTarget = document.getElementById('slam-dom-overlay-root') ?? document.body;
    mountTarget.appendChild(this.root);
  }

  private makeButton(label: string, className: string, onClick: () => void): HTMLButtonElement {
    const btn = document.createElement('button');
    btn.type = 'button';
    btn.className = className;
    btn.textContent = label;
    btn.addEventListener('click', onClick);
    return btn;
  }

  toggleDock() {
    this.isCollapsed = !this.isCollapsed;
    this.dockWrapper.classList.toggle('is-collapsed', this.isCollapsed);
    this.dockToggleBtn.textContent = this.isCollapsed ? '▴ 컨트롤 보기' : '▾ 컨트롤 숨기기';
  }

  setVisible(visible: boolean) {
    this.root.classList.toggle('is-hidden', !visible);
    if (!visible && this.minimapExpanded) {
      this.minimapExpanded = false;
      this.minimapCard.classList.remove('is-expanded');
    }
  }

  isVisible(): boolean {
    return !this.root.classList.contains('is-hidden');
  }

  syncOpacity(opacity: number) {
    const pct = Math.round(opacity * 100);
    this.opacityRange.value = String(pct);
    this.opacityValueEl.textContent = `${pct}%`;
  }

  showToast(message: string) {
    this.toastEl.textContent = message;
    this.toastEl.classList.add('is-visible');
    if (this.toastTimeout !== null) {
      window.clearTimeout(this.toastTimeout);
    }
    this.toastTimeout = window.setTimeout(() => {
      this.toastEl.classList.remove('is-visible');
      this.toastTimeout = null;
    }, 2600);
  }

  setRecordingStatus(message: string) {
    this.recordingStatus.textContent = message;
  }

  update(
    t: SlamTelemetry,
    planes: SlamPlaneSnapshot[],
    trail: readonly THREE.Vector3[],
    anchors: AnchorPinSnapshot[],
    edges?: readonly EdgeSegment2D[],
    observations?: readonly THREE.Vector3[],
  ) {
    const metrics = t.scanMeasurements ? liveMetrics(t.scanMeasurements) : '';
    if (this.scanMetrics.textContent !== metrics) this.scanMetrics.textContent = metrics;
    const swatchCls =
      t.trackingState === 'Locked'
        ? 'locked'
        : t.trackingState === 'Relocalized'
          ? 'relocalized'
          : t.trackingState === 'Tracking'
            ? 'tracking'
            : 'searching';
    this.statusSwatch.className = `slam-status-swatch ${swatchCls}`;
    this.statusLabel.textContent = t.mapLocked ? '지도 잠금' : t.trackingState;
    const diagnostics = t.scanDiagnostics;
    if (diagnostics) {
      this.scanDiagnostics.textContent = `${diagnostics.featureStatus} · 메시 ${diagnostics.meshCount} · 보존 평면 ${diagnostics.retainedPlanes} · 관측 셀 ${diagnostics.surfacePoints} · 깊이 확정면 ${diagnostics.depthPlanes ?? 0}`;
    }

    this.planesValue.textContent = String(t.planeCount);
    this.edgesValue.textContent = String(t.edgeSegmentCount);
    this.areaValue.textContent = `${t.totalAreaM2.toFixed(1)} m²`;
    this.relocValue.textContent = `${t.relocalizationCount}회`;

    const fmt = (n: number) => (n >= 0 ? `+${n.toFixed(2)}` : n.toFixed(2));
    this.coordX.textContent = fmt(t.cameraPosition.x);
    this.coordY.textContent = fmt(t.cameraPosition.y);
    this.coordZ.textContent = fmt(t.cameraPosition.z);

    this.edgeToggleBtn.textContent = t.edgeDetectionEnabled
      ? '모서리 엣지: ON'
      : '모서리 엣지: OFF';
    this.edgeToggleBtn.classList.toggle('is-active', t.edgeDetectionEnabled);

    this.mapLockBtn.textContent = t.mapLocked ? '스캔 잠금: ON' : '스캔 잠금: OFF';
    this.mapLockBtn.classList.toggle('is-warn', t.mapLocked);

    this.minimapModeBtn.textContent = t.minimapMode === 'heading-up' ? '시선 기준' : '지도 고정';

    renderSlamMap2D(
      this.minimapCtx,
      this.minimapCanvas.width,
      this.minimapCanvas.height,
      t,
      planes,
      trail,
      anchors,
      {
        mode: t.minimapMode,
        autoFit: this.overview,
        worldHalfExtent: this.mapHalfExtent,
        showFovCone: false,
        showAnchorNumbers: this.minimapExpanded,
      },
      edges,
      observations,
    );
  }

  dispose() {
    if (this.toastTimeout !== null) {
      window.clearTimeout(this.toastTimeout);
    }
    this.root.remove();
  }
}
