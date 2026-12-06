import type { SlamPlaneSnapshot } from '../types.ts';
import { deleteScanRecord, exportScanRecord, listScanRecords } from '../slam/ScanRecorder.ts';
import { MAX_REPLAY_FILE_BYTES, ScanRecordReplay } from '../slam/ScanRecordReplay.ts';
import { renderSlamMap2D } from './SlamMapCanvasRenderer.ts';

function formatTime(ms: number) {
  return `${(ms / 1000).toFixed(1)}초`;
}

export class ScanRecordPanel {
  readonly element = document.createElement('section');
  private readonly list = document.createElement('div');
  private readonly message = document.createElement('p');
  private readonly replayPanel = document.createElement('div');
  private readonly canvas = document.createElement('canvas');
  private readonly context = this.canvas.getContext('2d');
  private readonly timeline = document.createElement('input');
  private readonly clock = document.createElement('span');
  private readonly metrics = document.createElement('p');
  private readonly measurement = document.createElement('p');
  private readonly markers = document.createElement('select');
  private readonly replayTitle = document.createElement('h3');
  private readonly play = this.button('재생', async () => this.togglePlayback());
  private readonly comparison = document.createElement('p');
  private comparisonRun?: AbortController;
  private comparisonResults?: Array<{ planeCount: number; areaM2: number; depth?: SlamPlaneSnapshot[]; summaryOnly?: boolean }>;
  private replay?: ScanRecordReplay;
  private elapsedMs = 0;
  private renderedFrame = -1;
  private animationId: number | null = null;
  private loadGeneration = 0;
  private refreshGeneration = 0;
  private disposed = false;

  constructor() {
    this.element.className = 'slam-home-card slam-records-card';
    const title = document.createElement('h2');
    title.className = 'slam-section-title';
    title.textContent = '스캔 기록';
    const refresh = this.button('새로고침', () => this.refresh());
    const file = document.createElement('input');
    file.type = 'file';
    file.accept = '.json,application/json';
    file.hidden = true;
    const open = this.button('JSON 불러오기', async () => file.click());
    file.addEventListener('change', () => {
      const selected = file.files?.[0];
      file.value = '';
      if (selected) void this.loadReplay(async () => selected);
    });
    const controls = document.createElement('div');
    controls.className = 'slam-record-actions';
    controls.append(open, refresh, file);
    title.append(controls);
    this.message.className = 'slam-records-message';
    this.message.setAttribute('role', 'status');
    this.list.className = 'slam-records-list';
    this.replayPanel.hidden = true;
    this.replayPanel.className = 'slam-record-replay';
    this.canvas.width = 640;
    this.canvas.height = 360;
    this.canvas.setAttribute('aria-label', '스캔 기록의 관측 지도');
    this.timeline.type = 'range';
    this.timeline.min = '0';
    this.timeline.step = 'any';
    this.timeline.className = 'slam-range';
    this.timeline.setAttribute('aria-label', '기록 재생 위치');
    this.timeline.addEventListener('input', () => {
      this.pause();
      this.seek(this.timeline.valueAsNumber);
    });
    this.markers.setAttribute('aria-label', '문제 표시로 이동');
    this.markers.addEventListener('change', () => {
      if (this.markers.value === '') return;
      this.pause();
      this.seek(Number(this.markers.value));
      this.markers.value = '';
    });
    const transport = document.createElement('div');
    transport.className = 'slam-record-actions slam-record-transport';
    transport.append(this.play, this.timeline, this.clock);
    const close = this.button('재생 닫기', async () => this.closeReplay());
    const compare = this.button('현재 코드로 평면 비교', () => this.compare());
    this.comparison.setAttribute('role', 'status');
    this.replayPanel.append(this.replayTitle, this.canvas, transport, this.metrics, this.measurement, this.markers, compare, this.comparison, close);
    this.element.append(title, this.message, this.replayPanel, this.list);
  }

  private async loadReplay(read: () => Promise<Blob>) {
    const generation = ++this.loadGeneration;
    this.pause();
    this.message.textContent = '스캔 기록을 읽는 중입니다.';
    try {
      const blob = await read();
      if (blob.size > MAX_REPLAY_FILE_BYTES) throw new Error('재생 파일은 24MiB 이하로 선택해 주세요.');
      const text = await blob.text();
      if (this.disposed || generation !== this.loadGeneration) return;
      const replay = new ScanRecordReplay(text);
      this.comparisonRun?.abort();
      this.comparisonResults = undefined;
      this.comparison.textContent = '';
      this.replay = replay;
      this.renderedFrame = -1;
      this.replayTitle.textContent = `${new Date(replay.startedAt).toLocaleString()} 스캔 재생 · v${replay.schemaVersion}${replay.depthInputEndMs === undefined ? '' : ' · ' + formatTime(replay.depthInputEndMs) + '부터 요약'}`;
      this.measurement.textContent = [10, 30, 60].flatMap(seconds => {
        const sample = replay.measurementAt(seconds);
        const c = sample?.coverage;
        const coverage = c ? ` · 바닥 ${(c.nativeFloor + c.addedFloor).toFixed(2)}㎡ (+${c.addedFloor.toFixed(2)}) · 벽 ${(c.nativeWall + c.addedWall).toFixed(2)}㎡ (+${c.addedWall.toFixed(2)})` : '';
        return sample ? [`${seconds}초 · ${sample.areaM2.toFixed(2)}㎡${coverage}${replay.schemaVersion === 1 ? ' · 보완점 ' + sample.supplementalPoints + '개' : ''}${sample.sampledFps === null ? '' : ` · 약 ${Math.round(sample.sampledFps)} FPS`}`] : [];
      }).join(' / ');
      this.timeline.max = String(replay.durationMs);
      this.markers.replaceChildren(new Option('문제 표시로 이동', ''));
      replay.problemTimes.forEach((ms, index) => {
        this.markers.add(new Option(`문제 ${index + 1} · ${formatTime(ms)}`, String(ms)));
      });
      this.markers.hidden = replay.problemTimes.length === 0;
      this.replayPanel.hidden = false;
      this.seek(0);
      this.message.textContent = '';
    } catch (error) {
      if (!this.disposed && generation === this.loadGeneration) {
        this.message.textContent = error instanceof Error ? error.message : String(error);
      }
    }
  }

  private seek(ms: number) {
    const replay = this.replay;
    if (!replay) return;
    this.elapsedMs = Math.min(Math.max(0, ms), replay.durationMs);
    this.timeline.value = String(this.elapsedMs);
    this.clock.textContent = `${formatTime(this.elapsedMs)} / ${formatTime(replay.durationMs)}`;
    const frameIndex = replay.frameIndexAt(this.elapsedMs);
    if (frameIndex === this.renderedFrame) return;
    this.renderedFrame = frameIndex;
    const { telemetry, planes, trail, meshEdges, rawPlaneCount, rawAreaM2, unposedPlaneCount, meshCount, sampledMeshes, observations } = replay.snapshotAt(this.elapsedMs);
    const compared = this.comparisonResults?.[frameIndex];
    if (compared?.depth && !compared.summaryOnly) planes.push(...compared.depth);
    if (this.context) {
      renderSlamMap2D(this.context, this.canvas.width, this.canvas.height, telemetry, planes, trail, [],
        { mode: 'north-up', autoFit: true, showFovCone: false }, meshEdges, observations);
    }
    this.metrics.textContent = `관측 평면 ${rawPlaneCount}개 (${rawAreaM2.toFixed(2)}㎡) · 앱 반영 ${telemetry.planeCount}개 (${telemetry.totalAreaM2.toFixed(2)}㎡) · 포즈 없음 ${unposedPlaneCount}개 · 메시 ${meshCount}개${sampledMeshes ? ' (일부 표시)' : ''}`;
    const firstWall = replay.frames[frameIndex].firstWallMs;
    if (firstWall !== undefined) this.metrics.textContent += ' · 첫 벽 ' + formatTime(firstWall);
    this.showComparison();
  }

  private async compare() {
    const replay = this.replay;
    if (!replay) return;
    if (!replay.frames.some(frame => frame.planeApiAvailable || frame.depthInputs.some(input => input?.grids.length))) {
      this.comparison.textContent = '이 기록에는 평면 감지 입력이 없습니다.';
      return;
    }
    this.comparisonRun?.abort();
    const run = new AbortController();
    this.comparisonRun = run;
    this.comparison.textContent = '저장된 평면 입력을 처리하는 중입니다.';
    try {
      const { compareScanRecord } = await import('../slam/ScanRecordComparison.ts');
      const results = await compareScanRecord(replay, run.signal);
      if (run.signal.aborted) return;
      this.comparisonResults = results;
      this.renderedFrame = -1;
      this.seek(this.elapsedMs);
    } catch (error) {
      if (!run.signal.aborted) this.comparison.textContent = error instanceof Error ? error.message : String(error);
    }
  }

  private showComparison() {
    const result = this.comparisonResults?.[this.renderedFrame];
    if (result?.summaryOnly) this.comparison.textContent = '이 구간은 당시 측정값만 저장했습니다.';
    else if (result) this.comparison.textContent = `현재 코드 · 평면 ${result.planeCount}개 (${result.areaM2.toFixed(2)}㎡)`;
  }

  private togglePlayback() {
    const replay = this.replay;
    if (!replay) return;
    if (this.animationId !== null) {
      this.pause();
      return;
    }
    if (this.elapsedMs >= replay.durationMs) this.seek(0);
    const startedAt = performance.now() - this.elapsedMs;
    this.play.textContent = '일시정지';
    const tick = (now: number) => {
      this.seek(now - startedAt);
      if (this.elapsedMs >= replay.durationMs) this.pause();
      else this.animationId = requestAnimationFrame(tick);
    };
    this.animationId = requestAnimationFrame(tick);
  }

  private pause() {
    if (this.animationId !== null) cancelAnimationFrame(this.animationId);
    this.animationId = null;
    this.play.textContent = '재생';
  }

  closeReplay() {
    this.loadGeneration++;
    this.pause();
    this.replay = undefined;
    this.comparisonRun?.abort();
    this.comparisonResults = undefined;
    this.replayPanel.hidden = true;
  }

  private button(label: string, action: () => Promise<void>): HTMLButtonElement {
    const button = document.createElement('button');
    button.type = 'button';
    button.className = 'slam-btn';
    button.textContent = label;
    button.addEventListener('click', () => {
      button.disabled = true;
      void action().catch((error: unknown) => {
        this.message.textContent = error instanceof Error ? error.message : String(error);
      }).finally(() => { button.disabled = false; });
    });
    return button;
  }

  async refresh() {
    const generation = ++this.refreshGeneration;
    try {
      const records = await listScanRecords();
      if (this.disposed || generation !== this.refreshGeneration) return;
      this.list.replaceChildren();
      this.message.textContent = records.length > 0
        ? '기록을 JSON으로 내보내 개발 시 관측 데이터와 앱 처리 결과를 비교할 수 있습니다.'
        : '설정에서 상세 스캔 기록을 켜면 다음 스캔부터 이 기기에 저장합니다.';
      for (const record of records) {
        const row = document.createElement('div');
        row.className = 'slam-record-row';
        const details = document.createElement('div');
        const title = document.createElement('strong');
        title.textContent = new Date(record.startedAt).toLocaleString();
        const summary = document.createElement('span');
        const states = { recording: '미종료', completed: '저장 완료', interrupted: '일부 저장', error: '저장 오류' };
        summary.textContent = `${record.mode} · ${states[record.status]} · ${record.frameCount}개 표본 · ${(record.bytes / 1024).toFixed(0)} KB`;
        details.append(title, summary);
        if (record.error) {
          const error = document.createElement('span');
          error.textContent = record.error;
          details.append(error);
        }
        const actions = document.createElement('div');
        actions.className = 'slam-record-actions';
        actions.append(
          this.button('기록 재생', () => this.loadReplay(() => exportScanRecord(record.id))),
          this.button('JSON 내보내기', async () => {
            const blob = await exportScanRecord(record.id);
            if (this.disposed) return;
            const url = URL.createObjectURL(blob);
            const link = document.createElement('a');
            link.href = url;
            link.download = `scan-${record.startedAt.replace(/[:.]/g, '-')}-${record.id}.json`;
            document.body.append(link);
            link.click();
            link.remove();
            window.setTimeout(() => URL.revokeObjectURL(url), 30_000);
          }),
          this.button('삭제', async () => {
            if (!window.confirm(`${title.textContent} 스캔 기록을 삭제할까요?`)) return;
            await deleteScanRecord(record.id);
            await this.refresh();
          }),
        );
        row.append(details, actions);
        this.list.append(row);
      }
    } catch (error) {
      if (!this.disposed && generation === this.refreshGeneration) {
        this.message.textContent = error instanceof Error ? error.message : String(error);
      }
    }
  }

  dispose() {
    this.disposed = true;
    this.closeReplay();
    this.refreshGeneration++;
    this.element.remove();
  }
}
