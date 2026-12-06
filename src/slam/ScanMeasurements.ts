import type { ScanOptions } from './ScanOptions.ts';

export type SurfaceSource = 'nativeFloor' | 'nativeWall' | 'depthFloor' | 'depthWall';
export type FirstSeen = Partial<Record<SurfaceSource, number>>;
export interface ScanMeasurementSnapshot {
  options: ScanOptions;
  buildId: string | null;
  simulator: boolean;
  depthStatus: string;
  recordingStatus: string;
  fps: number | null;
  medianFps: number | null;
  first: FirstSeen;
  largestWall60: number | null;
}

/** All times use the session's monotonic clock, including the frames spent restoring tracking. */
export class ScanMeasurements {
  private readonly intervals = new Uint32Array(1001);
  private count = 0;
  private previous?: number;
  private recent: number[] = [];
  private nextPublish = -Infinity;
  private lastVersion = -1;
  private readonly first: FirstSeen = {};
  private publishedFirst: FirstSeen = {};
  private wall60: number | null = null;
  private fps: number | null = null;
  private median: number | null = null;
  frameIntervalMs: number | null = null;

  constructor(readonly started: number, readonly options: ScanOptions, readonly buildId: string | null,
    public depthStatus: string, public recordingStatus: string, readonly simulator = false) {}

  frame(now: number, version: number, sources: () => SurfaceSource[], largestWall: () => number) {
    const interval = this.previous === undefined ? null : now - this.previous;
    this.previous = now;
    this.frameIntervalMs = interval;
    if (interval !== null && interval > 0) {
      this.intervals[Math.max(1, Math.min(1000, Math.round(interval)))]++;
      this.count++;
    }
    this.recent.push(now);
    while (this.recent.length > 1 && this.recent[0] < now - 1000) this.recent.shift();
    if (version !== this.lastVersion) {
      for (const source of sources()) this.first[source] ??= now - this.started;
      this.lastVersion = version;
    }
    if (this.wall60 === null && now - this.started >= 60_000) this.wall60 = largestWall();
    if (now >= this.nextPublish) {
      this.publish();
      this.nextPublish = now + 500;
    }
  }

  publish() {
    this.publishedFirst = { ...this.first };
    const span = this.recent.length > 1 ? this.recent[this.recent.length - 1] - this.recent[0] : 0;
    this.fps = span > 0 ? 1000 * (this.recent.length - 1) / span : null;
    let frames = 0;
    let lower = 0;
    for (let ms = 1; this.count && ms < this.intervals.length; ms++) {
      frames += this.intervals[ms];
      if (!lower && frames >= Math.ceil(this.count / 2)) lower = ms;
      if (frames > this.count / 2) {
        this.median = 2000 / (lower + ms);
        break;
      }
    }
  }

  snapshot(): ScanMeasurementSnapshot {
    return { options: this.options, buildId: this.buildId, simulator: this.simulator, depthStatus: this.depthStatus, recordingStatus: this.recordingStatus,
      fps: this.fps, medianFps: this.median, first: this.publishedFirst, largestWall60: this.wall60 };
  }
}

export function formatFirst(native?: number, depth?: number) {
  if (native === undefined && depth === undefined) return '미감지';
  const ms = Math.min(native ?? Infinity, depth ?? Infinity);
  const source = native === depth ? '기기·깊이' : ms === native ? '기기' : '깊이';
  return (ms / 1000).toFixed(1) + '초(' + source + ')';
}

export function liveMetrics(m: ScanMeasurementSnapshot) {
  if (m.simulator) return '시뮬레이터 · XR 측정 없음';
  return 'FPS ' + (m.fps?.toFixed(0) ?? '—') + ' · 첫 바닥 ' + formatFirst(m.first.nativeFloor, m.first.depthFloor) +
    ' · 첫 벽 ' + formatFirst(m.first.nativeWall, m.first.depthWall);
}
