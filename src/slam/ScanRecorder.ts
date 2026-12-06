import { fusionSettings } from './DepthSurfaceFusion.ts';
import type { SurfaceSample } from './SurfaceObservationMapper.ts';
import type { SlamPlaneSnapshot, SlamTelemetry } from '../types.ts';

declare const __SCAN_BUILD_ID__: string;

const DATABASE_NAME = 'spatial-slam-recordings';
const MAX_SCAN_BYTES = 16 * 1024 * 1024;
const MAX_STORAGE_BYTES = 100 * 1024 * 1024;
const MAX_QUEUE_BYTES = 4 * 1024 * 1024;
const encoder = new TextEncoder();

interface NativePlane {
  planeSpace: XRSpace;
  polygon: ReadonlyArray<{ x: number; y: number; z: number }>;
  orientation?: string | null;
  semanticLabel?: string | null;
  lastChangedTime?: number;
}

interface NativeMesh {
  meshSpace: XRSpace;
  vertices: Float32Array;
  indices: Uint32Array | Uint16Array;
  lastChangedTime?: number;
}

interface ObservationFrame {
  detectedPlanes?: Set<NativePlane>;
  detectedMeshes?: Set<NativeMesh>;
}

interface SurfaceVersion {
  id: number;
  changedAt: number | undefined;
  revision: number;
}

export interface ScanRecordSummary {
  schemaVersion: 1 | 2;
  fusionSettings?: typeof fusionSettings;
  id: string;
  startedAt: string;
  updatedAt: string;
  endedAt: string | null;
  timeZone: string;
  mode: SlamTelemetry['mode'];
  status: 'recording' | 'completed' | 'interrupted' | 'error';
  error: string | null;
  browser: string;
  origin: string;
  appBuildId: string | null;
  enabledFeatures: readonly string[] | null;
  sampleIntervalMs: number;
  frameCount: number;
  eventCount: number;
  chunkCount: number;
  bytes: number;
  durationMs: number;
  lastStats: { planeCount: number; areaM2: number; pathDistanceM: number } | null;
}

interface ScanChunk {
  scanId: string;
  sequence: number;
  payload: string;
}

let databasePromise: Promise<IDBDatabase> | null = null;
const activeRecordIds = new Set<string>();

function openDatabase(): Promise<IDBDatabase> {
  if (databasePromise) return databasePromise;
  databasePromise = new Promise<IDBDatabase>((resolve, reject) => {
    const request = indexedDB.open(DATABASE_NAME, 1);
    let blocked = false;
    request.onupgradeneeded = () => {
      request.result.createObjectStore('scans', { keyPath: 'id' });
      request.result.createObjectStore('chunks', { keyPath: ['scanId', 'sequence'] });
    };
    request.onerror = () => reject(request.error ?? new Error('기록 저장소를 열지 못했습니다.'));
    request.onblocked = () => {
      blocked = true;
      reject(new Error('다른 탭의 스캔 화면을 닫고 기록 저장소를 다시 열어주세요.'));
    };
    request.onsuccess = () => {
      if (blocked) {
        request.result.close();
        return;
      }
      request.result.onversionchange = () => {
        request.result.close();
        databasePromise = null;
      };
      resolve(request.result);
    };
  }).catch((error: unknown) => {
    databasePromise = null;
    throw error;
  });
  return databasePromise;
}

function chunkRange(id: string) {
  return IDBKeyRange.bound([id, 0], [id, Number.MAX_SAFE_INTEGER]);
}

// The shared read/write transaction also serializes storage limits across tabs.
async function writeRecord(summary: ScanRecordSummary, chunk?: ScanChunk, allowCreate = false): Promise<void> {
  const database = await openDatabase();
  return new Promise((resolve, reject) => {
    const transaction = database.transaction(['scans', 'chunks'], 'readwrite');
    const scans = transaction.objectStore('scans');
    let failure: Error | null = null;
    const request = scans.getAll();
    request.onsuccess = () => {
      const summaries = request.result as ScanRecordSummary[];
      if (!allowCreate && !summaries.some(record => record.id === summary.id)) {
        failure = new Error('저장 대상 기록이 삭제되어 수집을 중단했습니다.');
        transaction.abort();
        return;
      }
      const otherBytes = summaries.reduce((sum, record) => {
        return sum + (record.id === summary.id ? 0 : record.bytes);
      }, 0);
      if (otherBytes + summary.bytes > MAX_STORAGE_BYTES) {
        failure = new Error('스캔 기록 저장 한도에 도달했습니다. 기존 기록을 내보낸 뒤 선택 삭제해 주세요.');
        transaction.abort();
        return;
      }
      scans.put(summary);
      if (chunk) transaction.objectStore('chunks').put(chunk);
    };
    transaction.oncomplete = () => resolve();
    transaction.onabort = () => reject(failure ?? transaction.error ?? new Error('스캔 기록 저장이 중단되었습니다.'));
    transaction.onerror = () => { /* onabort reports the transaction failure. */ };
  });
}

export async function listScanRecords(): Promise<ScanRecordSummary[]> {
  const database = await openDatabase();
  return new Promise((resolve, reject) => {
    const transaction = database.transaction('scans', 'readonly');
    const request = transaction.objectStore('scans').getAll();
    transaction.oncomplete = () => {
      const records = request.result as ScanRecordSummary[];
      resolve(records.sort((a, b) => b.startedAt.localeCompare(a.startedAt)));
    };
    transaction.onabort = () => reject(transaction.error ?? new Error('기록 목록을 읽지 못했습니다.'));
  });
}

export async function exportScanRecord(id: string): Promise<Blob> {
  const database = await openDatabase();
  return new Promise((resolve, reject) => {
    const transaction = database.transaction(['scans', 'chunks'], 'readonly');
    const summaryRequest = transaction.objectStore('scans').get(id);
    const chunksRequest = transaction.objectStore('chunks').getAll(chunkRange(id));
    transaction.onabort = () => reject(transaction.error ?? new Error('기록을 읽지 못했습니다.'));
    transaction.oncomplete = () => {
      const summary = summaryRequest.result as ScanRecordSummary | undefined;
      if (!summary) {
        reject(new Error('선택한 스캔 기록을 찾을 수 없습니다.'));
        return;
      }
      const chunks = chunksRequest.result as ScanChunk[];
      const parts: BlobPart[] = [
        `{"schemaVersion":${summary.schemaVersion},"coordinateConvention":{"unit":"meter","matrixOrder":"column-major","nativeSpace":"xr-reference","mappedSpace":"MapRoot"},"summary":`,
        JSON.stringify(summary),
        ',"chunks":[',
      ];
      chunks.forEach((chunk, index) => {
        if (index > 0) parts.push(',');
        parts.push(`{"sequence":${chunk.sequence},"entries":`, chunk.payload, '}');
      });
      parts.push(']}');
      resolve(new Blob(parts, { type: 'application/json' }));
    };
  });
}

export async function deleteScanRecord(id: string): Promise<void> {
  if (activeRecordIds.has(id)) throw new Error('스캔 기록 저장이 끝난 뒤 삭제해 주세요.');
  const database = await openDatabase();
  return new Promise((resolve, reject) => {
    const transaction = database.transaction(['scans', 'chunks'], 'readwrite');
    transaction.objectStore('scans').delete(id);
    transaction.objectStore('chunks').delete(chunkRange(id));
    transaction.oncomplete = () => resolve();
    transaction.onabort = () => reject(transaction.error ?? new Error('기록을 삭제하지 못했습니다.'));
  });
}

export class ScanRecorder {
  private readonly started = performance.now();
  private readonly planes = new WeakMap<object, SurfaceVersion>();
  private readonly meshes = new WeakMap<object, SurfaceVersion>();
  private surfaceSequence = 0;
  private lastSampleAt = -Infinity;
  private previousFrameAt: number | undefined;
  private readonly frameIntervals = new Uint32Array(1001);
  private intervalCount = 0;
  private firstWallMs?: number;
  private depthInputComplete = true;
  private recordedNative?: readonly SlamPlaneSnapshot[];
  private pending: string[] = [];
  private pendingBytes = 0;
  private queuedBytes = 0;
  private writeTail = Promise.resolve();
  private stopped = false;
  private failed = false;
  private lastCommitted: ScanRecordSummary;
  private readonly timer: number;
  private readonly summary: ScanRecordSummary;

  constructor(
    mode: SlamTelemetry['mode'],
    session: XRSession | undefined,
    private readonly onStatus: (message: string) => void,
  ) {
    const now = new Date().toISOString();
    const features = (session as (XRSession & { enabledFeatures?: readonly string[] }) | undefined)?.enabledFeatures;
    this.summary = {
      schemaVersion: 2,
      fusionSettings,
      id: crypto.randomUUID(),
      startedAt: now,
      updatedAt: now,
      endedAt: null,
      timeZone: Intl.DateTimeFormat().resolvedOptions().timeZone,
      mode,
      status: 'recording',
      error: null,
      browser: navigator.userAgent,
      origin: location.origin,
      appBuildId: document.querySelector<HTMLMetaElement>('meta[name="app-build-id"]')?.content ?? (typeof __SCAN_BUILD_ID__ === 'string' ? __SCAN_BUILD_ID__ : null),
      enabledFeatures: features ? Array.from(features) : null,
      sampleIntervalMs: 100,
      frameCount: 0,
      eventCount: 0,
      chunkCount: 0,
      bytes: 0,
      durationMs: 0,
      lastStats: null,
    };
    this.lastCommitted = { ...this.summary };
    this.timer = window.setInterval(() => this.flush(), 1000);
    activeRecordIds.add(this.summary.id);
    this.queueWrite({ ...this.summary }, undefined, 0, true);
    this.onStatus('스캔 기록 저장 중');
    this.recordEvent('start');
  }

  private queueWrite(summary: ScanRecordSummary, chunk?: ScanChunk, bytes = 0, allowCreate = false) {
    this.queuedBytes += bytes;
    this.writeTail = this.writeTail.then(async () => {
      if (this.failed) return;
      await writeRecord(summary, chunk, allowCreate);
      this.lastCommitted = summary;
    }).catch((error: unknown) => this.fail(error)).finally(() => {
      this.queuedBytes -= bytes;
    });
  }

  private async fail(error: unknown) {
    if (this.failed) return;
    this.failed = true;
    this.stopped = true;
    window.clearInterval(this.timer);
    this.pending = [];
    this.pendingBytes = 0;
    const message = error instanceof Error ? error.message : String(error);
    this.summary.status = 'error';
    this.summary.error = message;
    this.onStatus(`스캔 기록 중단 · ${message}`);
    // Keep the summary consistent with the last transaction that reached storage.
    const failedSummary: ScanRecordSummary = {
      ...this.lastCommitted,
      status: 'error',
      error: message,
      endedAt: new Date().toISOString(),
      updatedAt: new Date().toISOString(),
    };
    try {
      await writeRecord(failedSummary);
    } catch {
      // The live error remains visible even when storage itself is unavailable.
    } finally {
      activeRecordIds.delete(this.summary.id);
    }
  }

  private append(entry: object): boolean {
    if (this.stopped) return false;
    const text = JSON.stringify(entry);
    return this.appendText(text, encoder.encode(text).byteLength + 1);
  }

  private appendText(text: string, bytes: number): boolean {
    if (this.pendingBytes + this.queuedBytes + bytes > MAX_QUEUE_BYTES ||
        this.summary.bytes + this.pendingBytes + bytes > MAX_SCAN_BYTES) {
      this.flush();
      this.recordLimit();
      return false;
    }
    this.pending.push(text);
    this.pendingBytes += bytes;
    return true;
  }

  private recordLimit() {
    this.stopped = true;
    window.clearInterval(this.timer);
    this.summary.status = 'interrupted';
    this.summary.error = '기록 크기 또는 저장 대기 한도에 도달했습니다.';
    this.summary.endedAt = new Date().toISOString();
    this.onStatus('기록 한도 도달 · 저장된 구간을 홈에서 내보낼 수 있습니다');
    this.queueWrite({ ...this.summary });
  }

  recordEvent(name: string, detail?: unknown) {
    if (name === 'map-reset') this.firstWallMs = undefined;
    if (this.append({ type: 'event', elapsedMs: performance.now() - this.started, name, detail })) {
      this.summary.eventCount++;
      return true;
    }
    return false;
  }

  get wantsDepthInput() { return !this.stopped && this.depthInputComplete; }

  recordDepthSample(sample: SurfaceSample, native?: readonly SlamPlaneSnapshot[], gridsJson?: string) {
    if (this.stopped) return;
    if (sample.depthError) this.recordEvent('depth-error', { name: sample.depthError });
    if (sample.hits.length) this.recordEvent('supplemental-samples', { source: 'hit-test', millimeters: sample.hits });
    if (!this.depthInputComplete) return;
    // Keep space for tracking/area summaries when full-resolution input is exhausted.
    const masks = native && native !== this.recordedNative ? native.map(plane => ({
      category: plane.category, orientation: plane.orientation, polygon: plane.worldPolygon.map(point => point.toArray()),
    })) : undefined;
    const elapsedMs = performance.now() - this.started;
    const detail = JSON.stringify({ timeMs: sample.timeMs, native: masks });
    const prefix = `{"type":"event","elapsedMs":${elapsedMs},"name":"depth-input","detail":${detail.slice(0, -1)},"grids":`;
    const grids = gridsJson ?? JSON.stringify(sample.grids);
    const text = prefix + grids + '}}';
    // Depth grids contain fixed ASCII field names and numbers. Only the envelope needs encoding.
    const bytes = encoder.encode(prefix).byteLength + grids.length + 3;
    if (this.summary.bytes + this.pendingBytes + bytes >= MAX_SCAN_BYTES / 2 ||
        this.queuedBytes + this.pendingBytes + bytes >= MAX_QUEUE_BYTES / 2) {
      this.depthInputComplete = false;
      this.recordEvent('depth-input-end');
      return;
    }
    if (this.appendText(text, bytes)) {
      this.summary.eventCount++;
      if (native) this.recordedNative = native;
    }
  }

  private medianFps() {
    if (!this.intervalCount) return null;
    let count = 0;
    for (let ms = 1; ms < this.frameIntervals.length; ms++) {
      count += this.frameIntervals[ms];
      if (count * 2 >= this.intervalCount) return 1000 / ms;
    }
    return null;
  }

  private version(object: object, changedAt: number | undefined, versions: WeakMap<object, SurfaceVersion>) {
    let version = versions.get(object);
    const changed = !version || changedAt === undefined || version.changedAt !== changedAt;
    if (!version) {
      version = { id: ++this.surfaceSequence, changedAt, revision: 0 };
      versions.set(object, version);
    }
    if (changed) {
      version.revision++;
      version.changedAt = changedAt;
    }
    return { ...version, changed };
  }

  captureFrame(
    frame: XRFrame | null | undefined,
    referenceSpace: XRReferenceSpace | null,
    telemetrySource: SlamTelemetry | (() => SlamTelemetry),
    mapTransform: readonly number[],
    hasWall?: () => boolean,
  ) {
    const elapsedMs = performance.now() - this.started;
    const frameIntervalMs = this.previousFrameAt === undefined ? null : elapsedMs - this.previousFrameAt;
    if (frame && frameIntervalMs && frameIntervalMs > 0) {
      this.frameIntervals[Math.max(1, Math.min(1000, Math.round(frameIntervalMs)))]++;
      this.intervalCount++;
    }
    this.previousFrameAt = elapsedMs;
    if (this.stopped) return;
    if (this.firstWallMs === undefined && (typeof telemetrySource === 'function' ? hasWall?.() : telemetrySource.wallCount > 0)) this.firstWallMs = elapsedMs;
    const intervalMs = !this.depthInputComplete && this.summary.bytes >= MAX_SCAN_BYTES * 0.75 ? 1000 : this.summary.sampleIntervalMs;
    if (elapsedMs - this.lastSampleAt < intervalMs) return;
    this.lastSampleAt = elapsedMs;
    try {
      const telemetry = typeof telemetrySource === 'function' ? telemetrySource() : telemetrySource;
      const source = frame as (XRFrame & ObservationFrame) | null | undefined;
      const viewer = frame && referenceSpace ? frame.getViewerPose(referenceSpace) : null;
      const nativePlanes = source?.detectedPlanes;
      const nativeMeshes = source?.detectedMeshes;
      const planes = [];
      const meshes = [];
      let copiedValues = 0;
      let rawPlaneAreaM2 = 0;
      for (const plane of nativePlanes ?? []) {
        const version = this.version(plane, plane.lastChangedTime, this.planes);
        const pose = referenceSpace && frame ? frame.getPose(plane.planeSpace, referenceSpace) : null;
        copiedValues += version.changed ? plane.polygon.length * 3 : 0;
        if (copiedValues > 150_000) throw new Error('한 프레임의 관측 데이터가 기록 한도를 초과했습니다.');
        let signedArea = 0;
        for (let i = 0; i < plane.polygon.length; i++) {
          const point = plane.polygon[i];
          const next = plane.polygon[(i + 1) % plane.polygon.length];
          signedArea += point.x * next.z - next.x * point.z;
        }
        rawPlaneAreaM2 += Math.abs(signedArea) / 2;
        planes.push({
          id: version.id,
          revision: version.revision,
          changedAt: plane.lastChangedTime ?? null,
          pose: pose ? Array.from(pose.transform.matrix) : null,
          orientation: plane.orientation ?? null,
          semanticLabel: plane.semanticLabel ?? null,
          polygon: version.changed ? plane.polygon.map(point => [point.x, point.y, point.z]) : undefined,
        });
      }
      for (const mesh of nativeMeshes ?? []) {
        const version = this.version(mesh, mesh.lastChangedTime, this.meshes);
        const pose = referenceSpace && frame ? frame.getPose(mesh.meshSpace, referenceSpace) : null;
        copiedValues += version.changed ? mesh.vertices.length + mesh.indices.length : 0;
        if (copiedValues > 150_000) throw new Error('한 프레임의 관측 데이터가 기록 한도를 초과했습니다.');
        meshes.push({
          id: version.id,
          revision: version.revision,
          pose: pose ? Array.from(pose.transform.matrix) : null,
          vertices: version.changed ? Array.from(mesh.vertices) : undefined,
          indices: version.changed ? Array.from(mesh.indices) : undefined,
        });
      }
      const stats = {
        planeCount: telemetry.planeCount,
        areaM2: telemetry.totalAreaM2,
        pathDistanceM: telemetry.pathDistanceM,
      };
      if (this.append({
        type: 'frame',
        elapsedMs,
        frameIntervalMs,
        viewport: { width: window.innerWidth, height: window.innerHeight },
        raw: {
          planeApiAvailable: nativePlanes !== undefined,
          meshApiAvailable: nativeMeshes !== undefined,
          planeCount: nativePlanes?.size ?? null,
          meshCount: nativeMeshes?.size ?? null,
          planeAreaM2: nativePlanes ? rawPlaneAreaM2 : null,
          planes,
          meshes,
          viewerPose: viewer ? Array.from(viewer.transform.matrix) : null,
          emulatedPosition: viewer?.emulatedPosition ?? null,
          views: viewer?.views.map(view => ({
            eye: view.eye,
            transform: Array.from(view.transform.matrix),
            projection: Array.from(view.projectionMatrix),
          })) ?? [],
        },
        mapped: {
          ...stats,
          mapTransform,
          cameraPosition: telemetry.cameraPosition.toArray(),
          trackingState: telemetry.trackingState,
          mapLocked: telemetry.mapLocked,
          gridOpacity: telemetry.gridOpacity,
          fastTurningGated: telemetry.fastTurningGated,
          edgeCount: telemetry.edgeSegmentCount,
          anchorCount: telemetry.anchorCount,
          scanDiagnostics: telemetry.scanDiagnostics,
          coverage: telemetry.coverage,
          medianFps: this.medianFps(),
          firstWallMs: this.firstWallMs,
        },
      })) {
        this.summary.frameCount++;
        this.summary.durationMs = elapsedMs;
        this.summary.lastStats = stats;
      }
    } catch (error) {
      // A recording failure must not interrupt the live XR update loop.
      this.flush();
      this.writeTail = this.writeTail.then(() => this.fail(error));
      this.stopped = true;
    }
  }

  flush() {
    if (this.failed || this.pending.length === 0) return this.writeTail;
    const payload = `[${this.pending.join(',')}]`;
    const bytes = this.pendingBytes + 1; // Entries already include one byte each for a comma; add the remaining bracket.
    const chunk: ScanChunk = { scanId: this.summary.id, sequence: this.summary.chunkCount++, payload };
    this.pending = [];
    this.pendingBytes = 0;
    this.summary.bytes += bytes;
    this.summary.updatedAt = new Date().toISOString();
    this.queueWrite({ ...this.summary }, chunk, bytes);
    return this.writeTail;
  }

  async finish(reason = 'session-end') {
    if (!this.stopped && this.recordEvent('end', { reason })) {
      this.stopped = true;
      window.clearInterval(this.timer);
      this.summary.status = 'completed';
      this.summary.endedAt = new Date().toISOString();
      this.summary.updatedAt = this.summary.endedAt;
      this.flush();
      this.queueWrite({ ...this.summary });
    }
    await this.writeTail;
    activeRecordIds.delete(this.summary.id);
    if (!this.failed && this.summary.status === 'completed') this.onStatus('스캔 기록 저장 완료');
  }
}
