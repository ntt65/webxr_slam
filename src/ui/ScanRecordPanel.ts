import { deleteScanRecord, exportScanRecord, listScanRecords } from '../slam/ScanRecorder.ts';

export class ScanRecordPanel {
  readonly element = document.createElement('section');
  private readonly list = document.createElement('div');
  private readonly message = document.createElement('p');
  private refreshGeneration = 0;
  private disposed = false;

  constructor() {
    this.element.className = 'slam-home-card slam-records-card';
    const title = document.createElement('h2');
    title.className = 'slam-section-title';
    title.textContent = '스캔 기록';
    const refresh = this.button('새로고침', () => this.refresh());
    title.append(refresh);
    this.message.className = 'slam-records-message';
    this.message.setAttribute('role', 'status');
    this.list.className = 'slam-records-list';
    this.element.append(title, this.message, this.list);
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
        : 'AR 스캔을 시작하면 이 기기에 관측 기록을 자동 저장합니다.';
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
    this.refreshGeneration++;
    this.element.remove();
  }
}
