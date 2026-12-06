import { formatFirst } from '../slam/ScanMeasurements.ts';
import * as THREE from 'three';
import type {
  AnchorPinSnapshot,
  EdgeSegment2D,
  MinimapOrientationMode,
  SlamPlaneSnapshot,
  SlamTelemetry,
} from '../types.ts';
import { renderSlamMap2D } from './SlamMapCanvasRenderer.ts';
import { ScanRecordPanel } from './ScanRecordPanel.ts';

export interface MainHomeCallbacks {
  onGridOpacityChange: (opacity: number) => void;
  onSelectMinimapMode: (mode: MinimapOrientationMode) => void;
  onOpenSettings: () => void;
  onBackToHome: () => void;
  onLaunchAR: () => void;
  onLaunchSimulator: () => void;
  onResetMap: () => void;
  onFinishSession: () => void;
}

/**
 * Full-screen Main Home & Session Summary Overlay (WebXR AR-Only):
 * - Always the initial screen when the app launches.
 * - Single primary action: directly launches live WebXR AR camera on Android.
 * - Dedicated Settings button (`⚙ 설정`) opens SettingsOverlay cleanly.
 * - Displays full scanned 2D SLAM map overview, metrics, and anchor pin list.
 */
export class MainHomeOverlay {
  private readonly root: HTMLDivElement;
  private readonly metaLabel: HTMLSpanElement;
  private readonly finishBanner: HTMLDivElement;

  private readonly opacityRange: HTMLInputElement;
  private readonly opacityVal: HTMLSpanElement;
  private readonly minimapHeadingBtn: HTMLButtonElement;
  private readonly minimapNorthBtn: HTMLButtonElement;

  private readonly launchArBtn: HTMLButtonElement;
  private readonly simulatorBtn: HTMLButtonElement;
  private readonly openSettingsBtn: HTMLButtonElement;
  private readonly backToHomeBtn: HTMLButtonElement;
  private readonly resetBtn: HTMLButtonElement;
  private readonly finishBtn: HTMLButtonElement;
  private readonly arSupportNote: HTMLParagraphElement;

  private readonly overviewCanvas: HTMLCanvasElement;
  private readonly overviewCtx: CanvasRenderingContext2D;
  private readonly overviewEmpty: HTMLDivElement;
  private readonly statPlanes: HTMLSpanElement;
  private readonly statArea: HTMLSpanElement;
  private readonly statDist: HTMLSpanElement;
  private readonly statReloc: HTMLSpanElement;
  private readonly anchorList: HTMLDivElement;
  private isBusy = false;
  private readonly records = new ScanRecordPanel();

  constructor(
    initialOpacity: number,
    initialMinimapMode: MinimapOrientationMode,
    callbacks: MainHomeCallbacks,
  ) {
    this.root = document.createElement('div');
    this.root.className = 'slam-home-overlay';

    const shell = document.createElement('div');
    shell.className = 'slam-home-shell';

    // Header
    const header = document.createElement('div');
    header.className = 'slam-home-header';

    const titleWrap = document.createElement('div');
    const title = document.createElement('h1');
    title.className = 'slam-home-title';
    title.textContent = 'Spatial SLAM Mapper';
    const subtitle = document.createElement('p');
    subtitle.className = 'slam-home-subtitle';
    subtitle.textContent =
      'Android WebXR AR 카메라로 바닥·벽·기둥을 실시간 3D 공간 매핑하고, 평면 교선 모서리와 이동 궤적을 기록합니다.';
    titleWrap.append(title, subtitle);

    const headerRight = document.createElement('div');
    headerRight.className = 'slam-home-header-right';

    this.metaLabel = document.createElement('span');
    this.metaLabel.className = 'slam-home-meta';
    this.metaLabel.textContent = 'WebXR AR 전용 · 세로·가로 대응';

    this.openSettingsBtn = document.createElement('button');
    this.openSettingsBtn.type = 'button';
    this.openSettingsBtn.className = 'slam-home-back-btn';
    this.openSettingsBtn.textContent = '⚙ 설정';
    this.openSettingsBtn.addEventListener('click', () => callbacks.onOpenSettings());

    headerRight.append(this.metaLabel, this.openSettingsBtn);
    header.append(titleWrap, headerRight);

    // Finished Banner (hidden unless screenState === 'finished')
    this.finishBanner = document.createElement('div');
    this.finishBanner.className = 'slam-finish-banner is-hidden';
    this.finishBanner.textContent =
      'AR 스캔 세션이 종료되었습니다. 아래에서 최종 인식된 전체 공간 지도와 앵커 측정 결과를 확인하세요.';

    // Main 2-column grid
    const grid = document.createElement('div');
    grid.className = 'slam-home-grid';

    // LEFT CARD: AR Launch & Quick Settings
    const settingsCard = document.createElement('section');
    settingsCard.className = 'slam-home-card';

    const arTitle = document.createElement('h2');
    arTitle.className = 'slam-section-title';
    arTitle.append(document.createTextNode('WebXR AR 스캔 시작'));
    const arBadge = document.createElement('span');
    arBadge.className = 'slam-section-hint';
    arBadge.textContent = 'plane-detection · mesh-detection';
    arTitle.append(arBadge);

    // 1. Minimap orientation setting
    const mmRow = document.createElement('div');
    mmRow.className = 'slam-setting-row';
    const mmLabelRow = document.createElement('div');
    mmLabelRow.className = 'slam-setting-label-row';
    mmLabelRow.textContent = '우측 상단 2D 지도 방향';
    const mmSeg = document.createElement('div');
    mmSeg.className = 'slam-segmented two-col';

    this.minimapHeadingBtn = this.makeSegBtn(
      '시선 기준',
      'Heading-Up',
      initialMinimapMode === 'heading-up',
      () => callbacks.onSelectMinimapMode('heading-up'),
    );
    this.minimapNorthBtn = this.makeSegBtn(
      '지도 고정',
      'North-Up',
      initialMinimapMode === 'north-up',
      () => callbacks.onSelectMinimapMode('north-up'),
    );
    mmSeg.append(this.minimapHeadingBtn, this.minimapNorthBtn);
    mmRow.append(mmLabelRow, mmSeg);

    // 2. Grid opacity slider
    const opRow = document.createElement('div');
    opRow.className = 'slam-setting-row';
    const opHeader = document.createElement('div');
    opHeader.className = 'slam-setting-label-row';
    const opLabel = document.createElement('label');
    opLabel.htmlFor = 'slam-home-opacity';
    opLabel.textContent = '초기 그리드 투명도';
    this.opacityVal = document.createElement('span');
    this.opacityVal.className = 'slam-slider-value';
    this.opacityVal.textContent = `${Math.round(initialOpacity * 100)}%`;
    opHeader.append(opLabel, this.opacityVal);

    this.opacityRange = document.createElement('input');
    this.opacityRange.id = 'slam-home-opacity';
    this.opacityRange.type = 'range';
    this.opacityRange.className = 'slam-range';
    this.opacityRange.style.width = '100%';
    this.opacityRange.min = '0';
    this.opacityRange.max = '100';
    this.opacityRange.step = '2';
    this.opacityRange.value = String(Math.round(initialOpacity * 100));
    this.opacityRange.addEventListener('input', () => {
      const v = Number(this.opacityRange.value);
      this.opacityVal.textContent = `${v}%`;
      callbacks.onGridOpacityChange(v / 100);
    });
    opRow.append(opHeader, this.opacityRange);

    // Primary Actions — ONLY real WebXR AR launch
    const actionsWrap = document.createElement('div');
    actionsWrap.className = 'slam-home-actions';

    this.launchArBtn = this.makeCta('AR 카메라 스캔 시작', 'slam-cta-btn is-primary', () =>
      callbacks.onLaunchAR(),
    );
    this.simulatorBtn = this.makeCta('데스크톱 시뮬레이터', 'slam-cta-btn', callbacks.onLaunchSimulator);
    this.showSimulator(false);
    this.backToHomeBtn = this.makeCta('← 메인으로', 'slam-cta-btn', () =>
      callbacks.onBackToHome(),
    );
    this.resetBtn = this.makeCta('지도 초기화', 'slam-cta-btn', () => callbacks.onResetMap());
    this.finishBtn = this.makeCta('세션 종료', 'slam-cta-btn is-danger', () =>
      callbacks.onFinishSession(),
    );
    actionsWrap.append(this.launchArBtn, this.simulatorBtn, this.backToHomeBtn, this.resetBtn, this.finishBtn);

    this.arSupportNote = document.createElement('p');
    this.arSupportNote.className = 'slam-home-subtitle';
    this.arSupportNote.style.marginTop = '12px';
    this.arSupportNote.style.fontSize = '0.75rem';
    this.arSupportNote.style.lineHeight = '1.5';
    this.arSupportNote.textContent =
      'Android Chrome에서 HTTPS로 접속하세요. 벽을 스캔할 때 문틀이나 모서리를 비추며 좌우로 천천히 이동하세요.';

    settingsCard.append(arTitle, mmRow, opRow, actionsWrap, this.arSupportNote);

    // RIGHT CARD: Full Map Overview & Session Metrics
    const mapCard = document.createElement('section');
    mapCard.className = 'slam-home-card';

    const mapTitle = document.createElement('h2');
    mapTitle.className = 'slam-section-title';
    mapTitle.append(document.createTextNode('인식된 전체 공간 지도'));
    const mapHint = document.createElement('span');
    mapHint.className = 'slam-section-hint';
    mapHint.textContent = '평면 · 모서리 엣지 · 이동 궤적 · 앵커';
    mapTitle.append(mapHint);

    const canvasWrap = document.createElement('div');
    canvasWrap.className = 'slam-overview-canvas-wrap';

    this.overviewCanvas = document.createElement('canvas');
    this.overviewCanvas.width = 640;
    this.overviewCanvas.height = 480;
    this.overviewCanvas.className = 'slam-overview-canvas';
    this.overviewCtx = this.overviewCanvas.getContext('2d')!;

    this.overviewEmpty = document.createElement('div');
    this.overviewEmpty.className = 'slam-overview-empty';
    this.overviewEmpty.innerHTML =
      '<strong>아직 스캔된 지도가 없습니다</strong><span>AR 카메라 스캔 시작 버튼을 눌러 실제 공간을 비추면 바닥·벽·모서리가 지도에 기록됩니다.</span>';

    canvasWrap.append(this.overviewCanvas, this.overviewEmpty);

    // 4 summary stat cells
    const statsGrid = document.createElement('div');
    statsGrid.className = 'slam-overview-stats';
    const makeStat = (label: string) => {
      const cell = document.createElement('div');
      cell.className = 'slam-stat-cell';
      const l = document.createElement('span');
      l.className = 'slam-stat-label';
      l.textContent = label;
      const n = document.createElement('span');
      n.className = 'slam-stat-num';
      n.textContent = '0';
      cell.append(l, n);
      return { cell, num: n };
    };
    const sPlanes = makeStat('인식 평면');
    const sArea = makeStat('인식 면적');
    const sDist = makeStat('이동 거리');
    const sReloc = makeStat('드리프트 보정');
    this.statPlanes = sPlanes.num;
    this.statArea = sArea.num;
    this.statDist = sDist.num;
    this.statReloc = sReloc.num;
    statsGrid.append(sPlanes.cell, sArea.cell, sDist.cell, sReloc.cell);

    // Anchor list
    this.anchorList = document.createElement('div');
    this.anchorList.className = 'slam-anchor-list';

    mapCard.append(mapTitle, canvasWrap, statsGrid, this.anchorList);

    grid.append(settingsCard, mapCard);
    shell.append(header, this.finishBanner, grid, this.records.element);
    this.root.appendChild(shell);
    this.root.addEventListener('beforexrselect', (e) => {
      e.preventDefault();
    });
    const mountTarget = document.getElementById('slam-dom-overlay-root') ?? document.body;
    mountTarget.appendChild(this.root);
  }

  private makeSegBtn(
    main: string,
    sub: string,
    active: boolean,
    onClick: () => void,
  ): HTMLButtonElement {
    const btn = document.createElement('button');
    btn.type = 'button';
    btn.className = `slam-seg-btn${active ? ' is-active' : ''}`;
    const m = document.createElement('span');
    m.className = 'slam-seg-main';
    m.style.fontSize = '0.84rem';
    m.textContent = main;
    const s = document.createElement('span');
    s.className = 'slam-seg-sub';
    s.textContent = sub;
    btn.append(m, s);
    btn.addEventListener('click', onClick);
    return btn;
  }

  private makeCta(label: string, className: string, onClick: () => void): HTMLButtonElement {
    const btn = document.createElement('button');
    btn.type = 'button';
    btn.className = className;
    btn.textContent = label;
    btn.addEventListener('click', onClick);
    return btn;
  }

  setVisible(visible: boolean) {
    this.root.classList.toggle('is-hidden', !visible);
    if (visible) void this.records.refresh();
    else this.records.closeReplay();
  }

  refreshScanRecords() {
    void this.records.refresh();
  }

  setBusy(busy: boolean, label?: string) {
    this.isBusy = busy;
    this.launchArBtn.disabled = busy;
    this.simulatorBtn.disabled = busy;
    if (busy && label) {
      this.launchArBtn.textContent = label;
    }
  }

  showSimulator(visible: boolean) {
    this.simulatorBtn.style.display = visible ? '' : 'none';
  }

  showNotice(text: string) {
    this.arSupportNote.textContent = text;
  }

  update(
    t: SlamTelemetry,
    planes: SlamPlaneSnapshot[],
    trail: readonly THREE.Vector3[],
    anchors: AnchorPinSnapshot[],
    edges?: readonly EdgeSegment2D[],
    observations?: readonly THREE.Vector3[],
  ) {
    const isFinished = t.screenState === 'finished';
    const hasMapData =
      planes.length > 0 || trail.length > 1 || anchors.length > 0 || (edges?.length ?? 0) > 0 || (observations?.length ?? 0) > 0;

    this.finishBanner.classList.toggle('is-hidden', !isFinished);
    const m = t.scanMeasurements;
    if (isFinished && m) {
      const wall = m.largestWall60 === null ? '미측정' : m.largestWall60.toFixed(2) + '㎡';
      const depth = m.options.depth ? 'ON · ' + m.depthStatus : 'OFF';
      this.finishBanner.style.whiteSpace = 'pre-line';
      this.finishBanner.textContent = [
        (m.simulator ? '시뮬레이터 결과' : 'AR 스캔 결과') + ' · 빌드 ' + (m.buildId ?? '미확인'),
        '깊이 융합 ' + depth + ' / 상세 기록 ' + m.recordingStatus,
        '중앙 FPS ' + (m.medianFps?.toFixed(1) ?? '미측정') + ' / 60초 최대 연결 벽 ' + wall,
        '첫 바닥 ' + formatFirst(m.first.nativeFloor, m.first.depthFloor) +
          ' / 첫 벽 ' + formatFirst(m.first.nativeWall, m.first.depthWall),
      ].join('\n');
    }

    const orientLabel = window.innerWidth >= window.innerHeight ? '가로 화면' : '세로 화면';
    this.metaLabel.textContent = t.webxrSupported
      ? `WebXR AR 지원 · ${orientLabel}`
      : `WebXR AR 대기 · ${orientLabel}`;

    this.minimapHeadingBtn.classList.toggle('is-active', t.minimapMode === 'heading-up');
    this.minimapNorthBtn.classList.toggle('is-active', t.minimapMode === 'north-up');

    const pct = Math.round(t.gridOpacity * 100);
    if (this.opacityRange.value !== String(pct)) {
      this.opacityRange.value = String(pct);
    }
    this.opacityVal.textContent = `${pct}%`;

    if (!this.isBusy) {
      if (t.webxrSupported) {
        this.launchArBtn.textContent = isFinished
          ? '새 AR 카메라 스캔 시작'
          : hasMapData
            ? 'AR 카메라 다시 시작'
            : 'AR 카메라 스캔 시작';
      } else {
        this.launchArBtn.textContent = 'AR 카메라 스캔 시작';
      }
    }

    this.backToHomeBtn.style.display = isFinished ? 'inline-flex' : 'none';
    this.resetBtn.style.display = hasMapData && !isFinished ? 'inline-flex' : 'none';
    this.finishBtn.style.display = hasMapData && !isFinished ? 'inline-flex' : 'none';

    // Update stats
    this.statPlanes.textContent =
      t.wallCount > 0 || t.stepCount > 0
        ? `${t.planeCount} (벽${t.wallCount}·계단${t.stepCount})`
        : t.lockedPlaneCount > 0
          ? `${t.planeCount} (잠금 ${t.lockedPlaneCount})`
          : String(t.planeCount);
    this.statArea.textContent = `${t.totalAreaM2.toFixed(1)} m²`;
    this.statDist.textContent = `${t.pathDistanceM.toFixed(1)} m`;
    this.statReloc.textContent = `${t.relocalizationCount}회 · 엣지 ${t.edgeSegmentCount}`;

    // Render full map overview canvas
    this.overviewEmpty.classList.toggle('is-hidden', hasMapData);
    renderSlamMap2D(
      this.overviewCtx,
      this.overviewCanvas.width,
      this.overviewCanvas.height,
      t,
      planes,
      trail,
      anchors,
      {
        mode: 'north-up',
        autoFit: true,
        showFovCone: hasMapData,
        showAnchorNumbers: true,
      },
      edges,
      observations,
    );

    // Anchor summary rows
    this.anchorList.innerHTML = '';
    if (anchors.length === 0) {
      const emptyRow = document.createElement('div');
      emptyRow.className = 'slam-anchor-row';
      emptyRow.textContent = '고정된 앵커 마커 없음 · AR 스캔 중 화면을 탭하면 거리 라벨이 기록됩니다.';
      this.anchorList.appendChild(emptyRow);
    } else {
      for (const a of anchors) {
        const row = document.createElement('div');
        row.className = 'slam-anchor-row';
        const left = document.createElement('span');
        left.textContent = `#${a.index} ${a.surfaceLabel}`;
        const right = document.createElement('span');
        const deltaStr =
          a.distanceFromPrev !== null ? ` · Δ ${a.distanceFromPrev.toFixed(2)}m` : '';
        right.textContent = `(${a.position.x.toFixed(1)}, ${a.position.y.toFixed(1)}, ${a.position.z.toFixed(1)})${deltaStr}`;
        row.append(left, right);
        this.anchorList.appendChild(row);
      }
    }
  }

  dispose() {
    this.records.dispose();
    this.root.remove();
  }
}
