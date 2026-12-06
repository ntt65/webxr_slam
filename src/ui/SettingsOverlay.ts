import type { MinimapOrientationMode, SlamTelemetry } from '../types.ts';

export interface SettingsOverlayCallbacks {
  onClose: () => void;
  onReturnHome: () => void;
  onSelectMinimapMode: (mode: MinimapOrientationMode) => void;
  onGridOpacityChange: (opacity: number) => void;
  onToggleEdgeDetection: () => void;
  onToggleMapLock: () => void;
  onRecordingChange: (enabled: boolean) => void;
  onSupplementalScanChange: (enabled: boolean) => void;
  onResetMap: () => void;
}

/**
 * Dedicated Settings Overlay mounted inside `#slam-dom-overlay-root`.
 * Can be opened from BOTH the Main Home screen AND the live WebXR AR Scan screen
 * without terminating the active AR camera session. Closing always returns cleanly
 * to whichever screen opened it.
 */
export class SettingsOverlay {
  private readonly root: HTMLDivElement;
  private readonly backBtn: HTMLButtonElement;
  private readonly returnHomeBtn: HTMLButtonElement;
  private readonly subtitleEl: HTMLParagraphElement;

  private readonly minimapHeadingBtn: HTMLButtonElement;
  private readonly minimapNorthBtn: HTMLButtonElement;
  private readonly opacityRange: HTMLInputElement;
  private readonly opacityVal: HTMLSpanElement;
  private readonly edgeOnBtn: HTMLButtonElement;
  private readonly edgeOffBtn: HTMLButtonElement;
  private readonly lockOnBtn: HTMLButtonElement;
  private readonly lockOffBtn: HTMLButtonElement;

  private openedFrom: 'home' | 'scanning' = 'home';
  private readonly recording = document.createElement('input');
  private readonly supplementalScan = document.createElement('input');

  constructor(
    initialOpacity: number,
    initialMinimapMode: MinimapOrientationMode,
    callbacks: SettingsOverlayCallbacks,
  ) {
    this.root = document.createElement('div');
    this.root.className = 'slam-settings-overlay is-hidden';

    const panel = document.createElement('div');
    panel.className = 'slam-settings-panel';

    // Header
    const header = document.createElement('div');
    header.className = 'slam-settings-header';

    const titleWrap = document.createElement('div');
    const title = document.createElement('h2');
    title.className = 'slam-settings-title';
    title.textContent = '스캔 및 지도 설정';
    this.subtitleEl = document.createElement('p');
    this.subtitleEl.className = 'slam-settings-subtitle';
    this.subtitleEl.textContent = '설정은 즉시 반영되며 진행 중인 스캔을 유지합니다.';
    titleWrap.append(title, this.subtitleEl);

    this.backBtn = document.createElement('button');
    this.backBtn.type = 'button';
    this.backBtn.className = 'slam-cta-btn is-primary slam-settings-close-btn';
    this.backBtn.textContent = '← 돌아가기';
    this.backBtn.addEventListener('click', () => callbacks.onClose());

    header.append(titleWrap, this.backBtn);

    // Body
    const body = document.createElement('div');
    body.className = 'slam-settings-body';

    // 1. 2D Minimap orientation
    const mmRow = document.createElement('div');
    mmRow.className = 'slam-setting-row';
    mmRow.style.borderTop = 'none';
    mmRow.style.paddingTop = '0';
    const mmLabel = document.createElement('div');
    mmLabel.className = 'slam-setting-label-row';
    mmLabel.textContent = '우측 상단 2D 지도 방향';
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
    mmRow.append(mmLabel, mmSeg);

    // 2. Grid opacity
    const opRow = document.createElement('div');
    opRow.className = 'slam-setting-row';
    const opHeader = document.createElement('div');
    opHeader.className = 'slam-setting-label-row';
    const opLabel = document.createElement('label');
    opLabel.htmlFor = 'slam-settings-opacity';
    opLabel.textContent = '3D 그리드 투명도';
    this.opacityVal = document.createElement('span');
    this.opacityVal.className = 'slam-slider-value';
    this.opacityVal.textContent = `${Math.round(initialOpacity * 100)}%`;
    opHeader.append(opLabel, this.opacityVal);

    this.opacityRange = document.createElement('input');
    this.opacityRange.id = 'slam-settings-opacity';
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

    // 3. Corner/Edge extraction toggle
    const edgeRow = document.createElement('div');
    edgeRow.className = 'slam-setting-row';
    const edgeLabel = document.createElement('div');
    edgeLabel.className = 'slam-setting-label-row';
    edgeLabel.textContent = '바닥·벽 교선 모서리 엣지';
    const edgeSeg = document.createElement('div');
    edgeSeg.className = 'slam-segmented two-col';

    this.edgeOnBtn = this.makeSegBtn('표시 ON', '코너·경계선 강조', true, () => {
      if (!this.edgeOnBtn.classList.contains('is-active')) {
        callbacks.onToggleEdgeDetection();
      }
    });
    this.edgeOffBtn = this.makeSegBtn('표시 OFF', '평면 그리드만', false, () => {
      if (!this.edgeOffBtn.classList.contains('is-active')) {
        callbacks.onToggleEdgeDetection();
      }
    });
    edgeSeg.append(this.edgeOnBtn, this.edgeOffBtn);
    edgeRow.append(edgeLabel, edgeSeg);

    // 4. Scan Lock toggle
    const lockRow = document.createElement('div');
    lockRow.className = 'slam-setting-row';
    const lockLabel = document.createElement('div');
    lockLabel.className = 'slam-setting-label-row';
    lockLabel.textContent = '스캔 잠금 (Map Lock)';
    const lockSeg = document.createElement('div');
    lockSeg.className = 'slam-segmented two-col';

    this.lockOffBtn = this.makeSegBtn('자동 확장', '이동 시 지도 누적', true, () => {
      if (!this.lockOffBtn.classList.contains('is-active')) {
        callbacks.onToggleMapLock();
      }
    });
    this.lockOnBtn = this.makeSegBtn('지도 잠금', '위치 추적만 유지', false, () => {
      if (!this.lockOnBtn.classList.contains('is-active')) {
        callbacks.onToggleMapLock();
      }
    });
    lockSeg.append(this.lockOffBtn, this.lockOnBtn);
    lockRow.append(lockLabel, lockSeg);

    const samplingRow = document.createElement('label');
    samplingRow.className = 'slam-setting-row slam-setting-label-row';
    this.supplementalScan.type = 'checkbox';
    this.supplementalScan.addEventListener('change', () => {
      callbacks.onSupplementalScanChange(this.supplementalScan.checked);
    });
    samplingRow.append('깊이 평면 융합 (실험적)', this.supplementalScan);
    const recordingRow = document.createElement('label');
    recordingRow.className = samplingRow.className;
    this.recording.type = 'checkbox';
    this.recording.addEventListener('change', () => callbacks.onRecordingChange(this.recording.checked));
    recordingRow.append('상세 스캔 기록 (개발용)', this.recording);
    const scope = document.createElement('small');
    scope.textContent = '두 설정은 다음 스캔을 시작할 때 적용됩니다.';

    // 5. Chrome ARCore tip
    const tipBox = document.createElement('div');
    tipBox.className = 'slam-settings-tip';
    tipBox.textContent =
      'Android Chrome 벽·천장 인식 팁: 주소창 chrome://flags → WebXR Incubations를 Enabled로 켜고 브라우저를 재시작하세요. 스캔 시작 시 좌우로 40~60cm 천천히 평행 이동하면 시차가 확보되어 모서리와 벽면이 안정적으로 잡힙니다.';

    // Footer actions
    const footer = document.createElement('div');
    footer.className = 'slam-settings-footer';

    const resetBtn = document.createElement('button');
    resetBtn.type = 'button';
    resetBtn.className = 'slam-cta-btn';
    resetBtn.textContent = '지도 초기화';
    resetBtn.addEventListener('click', () => callbacks.onResetMap());

    this.returnHomeBtn = document.createElement('button');
    this.returnHomeBtn.type = 'button';
    this.returnHomeBtn.className = 'slam-cta-btn is-danger';
    this.returnHomeBtn.textContent = '← 메인으로 이동';
    this.returnHomeBtn.addEventListener('click', () => callbacks.onReturnHome());

    footer.append(resetBtn, this.returnHomeBtn);

    body.append(mmRow, opRow, edgeRow, lockRow, samplingRow, recordingRow, scope, tipBox);
    panel.append(header, body, footer);
    this.root.appendChild(panel);

    // Block WebXR select events while interacting with Settings inside AR dom-overlay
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

  open(from: 'home' | 'scanning', telemetry: SlamTelemetry) {
    this.openedFrom = from;
    this.backBtn.textContent = from === 'scanning' ? '← 스캔으로 돌아가기' : '← 메인으로 돌아가기';
    this.subtitleEl.textContent =
      from === 'scanning'
        ? 'AR 카메라 세션을 유지한 채 설정을 변경합니다.'
        : 'AR 스캔 시작 전 기본 표시 옵션을 설정합니다.';
    this.returnHomeBtn.style.display = from === 'scanning' ? 'inline-flex' : 'none';
    this.sync(telemetry);
    this.root.classList.remove('is-hidden');
  }

  close() {
    this.root.classList.add('is-hidden');
  }

  isOpen(): boolean {
    return !this.root.classList.contains('is-hidden');
  }

  getOpenedFrom(): 'home' | 'scanning' {
    return this.openedFrom;
  }

  sync(t: SlamTelemetry) {
    this.supplementalScan.checked = t.nextScanOptions?.depth ?? false;
    this.recording.checked = t.nextScanOptions?.recording ?? false;
    this.minimapHeadingBtn.classList.toggle('is-active', t.minimapMode === 'heading-up');
    this.minimapNorthBtn.classList.toggle('is-active', t.minimapMode === 'north-up');

    const pct = Math.round(t.gridOpacity * 100);
    if (this.opacityRange.value !== String(pct)) {
      this.opacityRange.value = String(pct);
    }
    this.opacityVal.textContent = `${pct}%`;

    this.edgeOnBtn.classList.toggle('is-active', t.edgeDetectionEnabled);
    this.edgeOffBtn.classList.toggle('is-active', !t.edgeDetectionEnabled);

    this.lockOnBtn.classList.toggle('is-active', t.mapLocked);
    this.lockOffBtn.classList.toggle('is-active', !t.mapLocked);
  }

  dispose() {
    this.root.remove();
  }
}
