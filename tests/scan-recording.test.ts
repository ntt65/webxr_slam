import 'fake-indexeddb/auto';
import * as THREE from 'three';
import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest';
import { deleteScanRecord, exportScanRecord, listScanRecords, ScanRecorder } from '../src/slam/ScanRecorder.ts';
import { ScanRecordReplay } from '../src/slam/ScanRecordReplay.ts';
import type { SlamTelemetry } from '../src/types.ts';
import { ProgressiveSlamMapper, type WebXRPlaneLike } from '../src/slam/ProgressiveSlamMapper.ts';

vi.mock('xrblocks', () => ({}));

const identity = [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1];
const referenceSpace = {} as XRReferenceSpace;
const telemetry = {
  mode: 'webxr',
  planeCount: 1,
  totalAreaM2: 1,
  pathDistanceM: 2,
  cameraPosition: { toArray: () => [0, 1.5, 0] },
  trackingState: 'Tracking',
  mapLocked: false,
  gridOpacity: 0.72,
  fastTurningGated: false,
  edgeSegmentCount: 0,
  anchorCount: 0,
} as SlamTelemetry;

function observationFrame() {
  const plane = {
    planeSpace: {} as XRSpace,
    polygon: [{ x: 0, y: 0, z: 0 }, { x: 1, y: 0, z: 0 }, { x: 1, y: 0, z: 1 }, { x: 0, y: 0, z: 1 }],
    orientation: 'horizontal',
    lastChangedTime: 1,
  };
  const frame = {
    detectedPlanes: new Set([plane]),
    detectedMeshes: new Set(),
    getViewerPose: () => null,
    getPose: () => ({ transform: { matrix: identity } }),
  } as unknown as XRFrame;
  return { plane, frame };
}

beforeEach(() => {
  vi.useFakeTimers({ toFake: ['performance', 'setInterval', 'clearInterval'] });
  vi.stubGlobal('window', globalThis);
  vi.stubGlobal('navigator', { userAgent: 'scan-recorder-test' });
  vi.stubGlobal('location', { origin: 'https://scan.test' });
  vi.stubGlobal('document', { querySelector: () => null });
  vi.stubGlobal('innerWidth', 400);
  vi.stubGlobal('innerHeight', 800);
});

afterEach(async () => {
  vi.clearAllTimers();
  vi.useRealTimers();
  vi.unstubAllGlobals();
  for (const record of await listScanRecords()) await deleteScanRecord(record.id);
});

describe('persistent scan recordings', () => {
  it('exports raw observations, mapped results and geometry revisions after completion', async () => {
    const recorder = new ScanRecorder('webxr', undefined, vi.fn());
    const { plane, frame } = observationFrame();
    recorder.captureFrame(frame, referenceSpace, telemetry, identity);
    vi.advanceTimersByTime(120);
    recorder.captureFrame(frame, referenceSpace, telemetry, identity);
    plane.lastChangedTime = 2;
    plane.polygon[1].x = 2;
    vi.advanceTimersByTime(120);
    recorder.captureFrame(frame, referenceSpace, telemetry, identity);
    recorder.recordEvent('problem-marker');
    await recorder.finish();
    await recorder.finish();

    const records = await listScanRecords();
    expect(records).toHaveLength(1);
    expect(records[0]).toMatchObject({ status: 'completed', frameCount: 3, eventCount: 3 });
    const text = await (await exportScanRecord(records[0].id)).text();
    const file = JSON.parse(text);
    const entries = file.chunks.flatMap((chunk: { entries: unknown[] }) => chunk.entries);
    const frames = entries.filter((entry: { type: string }) => entry.type === 'frame');
    expect(frames[0].raw.planeAreaM2).toBe(1);
    expect(frames[0].mapped.areaM2).toBe(1);
    expect(frames[0].raw.planes[0].polygon[1][0]).toBe(1);
    expect(frames[1].raw.planes[0].polygon).toBeUndefined();
    expect(frames[1].raw.planes[0].revision).toBe(1);
    expect(frames[2].raw.planes[0].revision).toBe(2);
    expect(frames[2].raw.planes[0].polygon[1][0]).toBe(2);

    const replay = new ScanRecordReplay(text);
    expect(replay.problemTimes).toHaveLength(1);
    expect(replay.snapshotAt(replay.problemTimes[0]).planes[0].worldPolygon[1].x).toBe(2);
    expect(replay.snapshotAt(120).planes[0].worldPolygon[1].x).toBe(1);
    expect(replay.snapshotAt(0).rawAreaM2).toBe(1);

    expect(file.schemaVersion).toBe(2);
    expect(new ScanRecordReplay(JSON.stringify({ ...file, schemaVersion: 1 })).frames).toHaveLength(3);
    frames[1].raw.planes[0].revision = 999;
    expect(() => new ScanRecordReplay(JSON.stringify(file))).toThrow('지오메트리 버전');
    file.schemaVersion = 3;
    expect(() => new ScanRecordReplay(JSON.stringify(file))).toThrow('기록 버전');
  });

  it('records the grid actually used, its pose and the observation phase in v2', async () => {
    const recorder = new ScanRecorder('webxr', undefined, vi.fn());
    const { frame } = observationFrame();
    const grid = { width: 2, height: 2, projection: identity, view: identity, map: identity,
      sampleOffset: [0.25, 0.75] as [number, number], millimeters: [0, 1000, 1100, 1200] };
    recorder.recordDepthSample({ timeMs: 125, grids: [grid], hits: [] }, []);
    recorder.captureFrame(frame, referenceSpace, telemetry, identity);
    await recorder.finish();
    const [record] = await listScanRecords();
    const replay = new ScanRecordReplay(await (await exportScanRecord(record.id)).text());
    expect(replay.schemaVersion).toBe(2);
    expect(replay.frames[0].depthInputs[0]?.grids[0]).toEqual(grid);
  });

  it('builds detailed telemetry only on sampled frames and exports the worker-encoded depth grid', async () => {
    const recorder = new ScanRecorder('webxr', undefined, vi.fn());
    const { frame } = observationFrame();
    const details = vi.fn(() => telemetry);
    const grid = { width: 2, height: 2, projection: identity, view: identity, map: identity, millimeters: [0, 250, 1000, 8000] };
    recorder.recordDepthSample({ timeMs: 30, grids: [], hits: [] }, [], JSON.stringify([grid]));
    recorder.captureFrame(frame, referenceSpace, details, identity, () => false);
    recorder.captureFrame(frame, referenceSpace, details, identity, () => true);
    expect(details).toHaveBeenCalledTimes(1);
    await recorder.finish();
    const [record] = await listScanRecords();
    const replay = new ScanRecordReplay(await (await exportScanRecord(record.id)).text());
    expect(replay.frames[0].depthInputs[0]?.grids[0].millimeters).toEqual(grid.millimeters);
  });

  it('keeps overlapping session writes isolated', async () => {
    const first = new ScanRecorder('webxr', undefined, vi.fn());
    first.recordEvent('first-only');
    const finishing = first.finish();
    const second = new ScanRecorder('simulator', undefined, vi.fn());
    second.recordEvent('second-only');
    await Promise.all([finishing, second.finish()]);
    const records = await listScanRecords();
    expect(records).toHaveLength(2);
    for (const record of records) {
      const text = await (await exportScanRecord(record.id)).text();
      expect(text).toContain(record.mode === 'webxr' ? 'first-only' : 'second-only');
      expect(text).not.toContain(record.mode === 'webxr' ? 'second-only' : 'first-only');
    }
  });

  it('runs recorded input through the current mapper and keeps a stable plane after loss', async () => {
    const { compareScanRecord } = await import('../src/slam/ScanRecordComparison.ts');
    const recorder = new ScanRecorder('webxr', undefined, vi.fn());
    const { frame, plane } = observationFrame();
    recorder.captureFrame(frame, referenceSpace, telemetry, identity);
    vi.advanceTimersByTime(120);
    (frame as unknown as { detectedPlanes: Set<typeof plane> }).detectedPlanes.clear();
    recorder.captureFrame(frame, referenceSpace, { ...telemetry, planeCount: 0, totalAreaM2: 0 }, identity);
    await recorder.finish();
    const [record] = await listScanRecords();
    const replay = new ScanRecordReplay(await (await exportScanRecord(record.id)).text());
    const results = await compareScanRecord(replay, new AbortController().signal);
    expect(results).toEqual([{ planeCount: 1, areaM2: 1 }, { planeCount: 1, areaM2: 1 }]);
    expect(replay.snapshotAt(120).telemetry.planeCount).toBe(0);
  });

  it.each([0.23, 0.32])('keeps a repeatedly observed %s m² wall and restores its selection', area => {
    const mapper = new ProgressiveSlamMapper();
    const wall = (): WebXRPlaneLike => ({
      planeSpace: {} as XRSpace, orientation: 'vertical', lastChangedTime: 1,
      polygon: [{ x: 0, y: 0, z: 0 }, { x: 1, y: 0, z: 0 }, { x: 1, y: 0, z: -area }, { x: 0, y: 0, z: -area }],
    });
    const pose = new THREE.Matrix4().makeRotationX(Math.PI / 2).setPosition(0, 0, -2).elements;
    const a = wall();
    const b = wall();
    const ingest = (planes: WebXRPlaneLike[], cameraX: number, missing?: XRSpace) =>
      mapper.ingestObservations({
        detectedPlanes: new Set(planes),
        getPose: space => space === missing ? null : { transform: { matrix: pose } },
      }, referenceSpace, new THREE.Vector3(cameraX, 0, 0));
    const hit = () => mapper.raycastMappedFromRay(new THREE.Vector3(0.5, area / 2, 0), new THREE.Vector3(0, 0, -1));
    try {
      ingest([a], 0);
      ingest([a], 0.2);
      const id = hit()?.planeId;
      expect(id).toBeDefined();
      ingest([a, b], 0.2, a.planeSpace);
      expect(hit()?.planeId).not.toBe(id);
      ingest([a], 0.2);
      expect(hit()?.planeId).toBe(id);
      ingest([], 0.2);
      expect(mapper.getCoverage().nativeWall).toBeCloseTo(area);
      expect(hit()).toBeNull();
      ingest([a], 0.2);
      expect(hit()?.planeId).toBe(id);
      ingest([], 0.2);
      ingest([b], 0.2);
      expect(mapper.getAggregateStats().wallCount).toBe(1);
      expect(mapper.getCoverage().nativeWall).toBeCloseTo(area);
      ingest([], 0.2);
      expect(mapper.getAggregateStats().wallCount).toBe(1);
    } finally { mapper.dispose(); }
  });

  it('does not archive a small wall observed from only one position', () => {
    const mapper = new ProgressiveSlamMapper();
    const { plane } = observationFrame();
    const smallWall = { ...plane, orientation: 'vertical', polygon: plane.polygon.map(p => ({ ...p, x: p.x * 0.23 })) };
    const frame = { detectedPlanes: new Set([smallWall]), getPose: () => ({ transform: { matrix: identity } }) };
    try {
      mapper.ingestObservations(frame, referenceSpace, new THREE.Vector3());
      mapper.ingestObservations(frame, referenceSpace, new THREE.Vector3(0.04, 0, 0));
      frame.detectedPlanes.clear();
      mapper.ingestObservations(frame, referenceSpace);
      expect(mapper.getAggregateStats().planeCount).toBe(0);
    } finally { mapper.dispose(); }
  });

  it('replays supplemental observations and clears their map on reset', async () => {
    const recorder = new ScanRecorder('webxr', undefined, vi.fn());
    const { frame } = observationFrame();
    recorder.recordEvent('supplemental-samples', { source: 'depth', millimeters: [1200, 0, -2500] });
    recorder.captureFrame(frame, referenceSpace, telemetry, identity);
    vi.advanceTimersByTime(10_000);
    recorder.captureFrame(frame, referenceSpace, telemetry, identity);
    vi.advanceTimersByTime(120);
    recorder.recordEvent('map-reset');
    recorder.captureFrame(frame, referenceSpace, telemetry, identity);
    await recorder.finish();

    const [record] = await listScanRecords();
    const replay = new ScanRecordReplay(await (await exportScanRecord(record.id)).text());
    expect(replay.snapshotAt(0).observations[0].toArray()).toEqual([1.2, 0, -2.5]);
    expect(replay.measurementAt(10)?.supplementalPoints).toBe(1);
    expect(replay.measurementAt(30)).toBeNull();
    expect(replay.snapshotAt(10_120).observations).toHaveLength(0);
  });

  it('retains committed entries when a later frame fails', async () => {
    const status = vi.fn();
    const recorder = new ScanRecorder('webxr', undefined, status);
    const { frame } = observationFrame();
    recorder.captureFrame(frame, referenceSpace, telemetry, identity);
    vi.advanceTimersByTime(120);
    const badFrame = { getViewerPose: () => { throw new Error('lost-frame'); } } as unknown as XRFrame;
    expect(() => recorder.captureFrame(badFrame, referenceSpace, telemetry, identity)).not.toThrow();
    await recorder.finish();
    const [record] = await listScanRecords();
    expect(record).toMatchObject({ status: 'error', error: 'lost-frame', frameCount: 1 });
    expect(status).toHaveBeenCalledWith(expect.stringContaining('lost-frame'));
  });

  it('preserves interruption status when the queue limit is exceeded', async () => {
    const recorder = new ScanRecorder('webxr', undefined, vi.fn());
    expect(recorder.recordEvent('too-large', 'x'.repeat(4 * 1024 * 1024))).toBe(false);
    await recorder.finish();
    const [record] = await listScanRecords();
    expect(record.status).toBe('interrupted');
    expect(record.eventCount).toBe(1);
    expect(await (await exportScanRecord(record.id)).text()).not.toContain('too-large');
  });

  it('protects an active writer and deletes its completed data atomically', async () => {
    const recorder = new ScanRecorder('webxr', undefined, vi.fn());
    await recorder.flush();
    const records = await listScanRecords();
    expect(records).toHaveLength(1);
    await expect(deleteScanRecord(records[0].id)).rejects.toThrow('저장');
    await recorder.finish();
    await deleteScanRecord(records[0].id);
    expect(await listScanRecords()).toHaveLength(0);
    await expect(exportScanRecord(records[0].id)).rejects.toThrow('찾을 수');
  });
});
