import * as THREE from 'three';
import type { EdgeSegment2D, SlamPlaneSnapshot, SlamTelemetry } from '../types.ts';
import type { DepthGrid } from './DepthSurfaceFusion.ts';
import type { StoredSlamPlane } from './ProgressiveSlamMapper.ts';
import { validCheckpointPlanes } from './ScanSessionCheckpoint.ts';

export const MAX_REPLAY_FILE_BYTES = 24 * 1024 * 1024;
const MAX_ENTRIES = 100_000;

interface ReplayPlane {
  id: number;
  revision: number;
  pose: number[] | null;
  polygon: number[][];
  orientation: string | null;
  label: string | null;
}

interface ReplayMesh {
  pose: number[] | null;
  vertices: number[];
  indices: number[];
}

interface ReplayFrame {
  elapsedMs: number;
  epoch: number;
  planes: ReplayPlane[];
  meshes: ReplayMesh[];
  mapTransform: number[];
  cameraPosition: number[];
  viewerPose: number[] | null;
  emulatedPosition?: boolean;
  mappedPlaneCount: number;
  mappedAreaM2: number;
  pathDistanceM: number;
  mapLocked: boolean;
  planeApiAvailable: boolean;
  checkpointPlanes?: StoredSlamPlane[];
  frameIntervalMs: number | null;
  depthInputs: ({ timeMs: number; grids: DepthGrid[]; native: { version: number; planes: SlamPlaneSnapshot[] } } | null)[];
  depthComplete: boolean;
  nativeEpoch: number;
  coverage?: SlamTelemetry['coverage'];
  medianFps: number | null;
  firstWallMs?: number;
  observationStart: number;
  observationEnd: number;
}

export interface ReplaySnapshot {
  frameIndex: number;
  telemetry: SlamTelemetry;
  planes: SlamPlaneSnapshot[];
  trail: THREE.Vector3[];
  meshEdges: EdgeSegment2D[];
  rawPlaneCount: number;
  rawAreaM2: number;
  unposedPlaneCount: number;
  meshCount: number;
  sampledMeshes: boolean;
  observations: THREE.Vector3[];
}

function object(value: unknown): Record<string, unknown> {
  if (!value || typeof value !== 'object' || Array.isArray(value)) throw new Error('기록 객체 형식이 올바르지 않습니다.');
  return value as Record<string, unknown>;
}

function array(value: unknown, maxLength = MAX_ENTRIES): unknown[] {
  if (!Array.isArray(value) || value.length > maxLength) throw new Error('기록 배열 형식 또는 크기가 올바르지 않습니다.');
  return value;
}

function number(value: unknown, min = -1e9, max = 1e9): number {
  if (typeof value !== 'number' || !Number.isFinite(value) || value < min || value > max) {
    throw new Error('기록에 유효하지 않은 숫자가 있습니다.');
  }
  return value;
}

function integer(value: unknown): number {
  const result = number(value, 0);
  if (!Number.isInteger(result)) throw new Error('기록 ID 또는 인덱스가 정수가 아닙니다.');
  return result;
}

function numbers(value: unknown, length?: number): number[] {
  const result = array(value, 150_000);
  if (length !== undefined && result.length !== length) throw new Error('좌표 또는 행렬 길이가 올바르지 않습니다.');
  result.forEach(item => number(item));
  return result as number[];
}

function transform(value: unknown): number[] {
  const result = numbers(value, 16);
  const determinant = new THREE.Matrix4().fromArray(result).determinant();
  if (!Number.isFinite(determinant) || Math.abs(determinant) < 1e-10 ||
      result[3] !== 0 || result[7] !== 0 || result[11] !== 0 || result[15] !== 1) {
    throw new Error('기록의 좌표 변환 행렬이 유효하지 않습니다.');
  }
  return result;
}

function optionalText(value: unknown): string | null {
  if (value === undefined || value === null) return null;
  if (typeof value !== 'string' || value.length > 2000) throw new Error('기록 문자열 형식이 올바르지 않습니다.');
  return value;
}

function polygonArea(polygon: number[][]): number {
  let area = 0;
  for (let i = 0; i < polygon.length; i++) {
    const point = polygon[i];
    const next = polygon[(i + 1) % polygon.length];
    area += point[0] * next[2] - next[0] * point[2];
  }
  return Math.abs(area) / 2;
}

function readDepthGrid(value: unknown): DepthGrid {
  const grid = object(value);
  const width = integer(grid.width), height = integer(grid.height);
  if (width < 2 || height < 2 || width > 64 || height > 64) throw new Error('깊이 격자 크기가 올바르지 않습니다.');
  const millimeters = numbers(grid.millimeters, width * height);
  if (millimeters.some(mm => !Number.isInteger(mm) || (mm !== 0 && (mm < 250 || mm > 8000)))) {
    throw new Error('기록의 깊이 값이 유효하지 않습니다.');
  }
  const projection = numbers(grid.projection, 16);
  if (Math.abs(new THREE.Matrix4().fromArray(projection).determinant()) < 1e-10) throw new Error('깊이 투영 행렬이 유효하지 않습니다.');
  const offsets = grid.sampleOffset === undefined ? [0.5, 0.5] : numbers(grid.sampleOffset, 2);
  const sampleOffset: [number, number] = [number(offsets[0], 0, 1), number(offsets[1], 0, 1)];
  return { width, height, sampleOffset, millimeters, projection, view: transform(grid.view), map: transform(grid.map) };
}

function readMasks(value: unknown): SlamPlaneSnapshot[] {
  return array(value, 4096).map((entry, index) => {
    const mask = object(entry);
    const orientation = mask.orientation;
    const category = mask.category;
    if ((orientation !== 'vertical' && orientation !== 'horizontal') || typeof category !== 'string' ||
        !['wall', 'floor', 'table', 'shelf', 'step', 'bench', 'ceiling', 'horizontal'].includes(category)) throw new Error('깊이 입력의 평면 분류가 유효하지 않습니다.');
    const worldPolygon = array(mask.polygon, 50000).map(point => new THREE.Vector3().fromArray(numbers(point, 3)));
    if (worldPolygon.length < 3) throw new Error('평면 경계의 점이 부족합니다.');
    return { id: String(index), category: category as SlamPlaneSnapshot['category'], orientation, worldPolygon,
      label: '', confidence: 1, locked: true, areaM2: 0 };
  });
}

function readCoverage(value: unknown): SlamTelemetry['coverage'] {
  if (value == null) return;
  const c = object(value);
  return { nativeFloor: number(c.nativeFloor, 0), addedFloor: number(c.addedFloor, 0),
    nativeWall: number(c.nativeWall, 0), addedWall: number(c.addedWall, 0), addedHorizontal: number(c.addedHorizontal, 0) };
}

/** Restores recorded native observations without retaining XR objects or GPU resources. */
export class ScanRecordReplay {
  readonly schemaVersion: 1 | 2;
  depthInputEndMs?: number;
  readonly frames: readonly ReplayFrame[];
  readonly problemTimes: readonly number[];
  readonly durationMs: number;
  readonly id: string;
  readonly mode: SlamTelemetry['mode'];
  readonly startedAt: string;
  private readonly supplementalPoints: number[] = [];

  constructor(text: string) {
    if (text.length > MAX_REPLAY_FILE_BYTES || new TextEncoder().encode(text).byteLength > MAX_REPLAY_FILE_BYTES) {
      throw new Error('재생 파일은 24MiB 이하로 선택해 주세요.');
    }
    let parsed: unknown;
    try {
      parsed = JSON.parse(text);
    } catch {
      throw new Error('스캔 기록 JSON을 읽을 수 없습니다.');
    }
    const file = object(parsed);
    if (file.schemaVersion !== 1 && file.schemaVersion !== 2) throw new Error('지원하지 않는 스캔 기록 버전입니다.');
    this.schemaVersion = file.schemaVersion;
    const convention = object(file.coordinateConvention);
    if (convention.unit !== 'meter' || convention.matrixOrder !== 'column-major' ||
        convention.nativeSpace !== 'xr-reference' || convention.mappedSpace !== 'MapRoot') {
      throw new Error('지원하지 않는 좌표계 형식입니다.');
    }
    const summary = object(file.summary);
    this.id = optionalText(summary.id) ?? '';
    this.startedAt = optionalText(summary.startedAt) ?? '';
    if (!this.id || !Number.isFinite(Date.parse(this.startedAt))) throw new Error('기록 ID 또는 시작 시각이 올바르지 않습니다.');
    if (summary.mode !== 'webxr' && summary.mode !== 'simulator' && summary.mode !== 'idle') throw new Error('기록 모드가 올바르지 않습니다.');
    this.mode = summary.mode;
    const planeGeometry = new Map<string, number[][]>();
    const meshGeometry = new Map<string, { vertices: number[]; indices: number[] }>();
    const frames: ReplayFrame[] = [];
    const problemTimes: number[] = [];
    let elapsedMs = 0;
    let epoch = 0;
    let nativeEpoch = 0;
    let masks = { version: 0, planes: [] as SlamPlaneSnapshot[] };
    let depthInputs: ReplayFrame['depthInputs'] = [];
    let entryCount = 0;
    let checkpointPlanes: StoredSlamPlane[] | undefined;
    let observationStart = 0;

    for (const [sequence, rawChunk] of array(file.chunks).entries()) {
      const chunk = object(rawChunk);
      if (chunk.sequence !== sequence) throw new Error('기록 청크가 누락되었거나 순서가 잘못되었습니다.');
      for (const rawEntry of array(chunk.entries)) {
        if (++entryCount > MAX_ENTRIES) throw new Error('재생 가능한 기록 항목 수를 초과했습니다.');
        const entry = object(rawEntry);
        elapsedMs = number(entry.elapsedMs, elapsedMs);
        if (entry.type === 'event') {
          const name = optionalText(entry.name);
          if (name === 'problem-marker') problemTimes.push(elapsedMs);
          if (name === 'reference-space-reset' || name === 'map-reset') epoch++;
          const unknownReset = name === 'reference-space-reset' && !object(entry.detail ?? {}).transform;
          if (name === 'map-reset' || unknownReset || (name === 'reference-space-reset' && this.schemaVersion === 1)) nativeEpoch++;
          if (this.schemaVersion === 2) {
            if (name === 'depth-input-end') this.depthInputEndMs = elapsedMs;
            if (name === 'depth-input' && this.depthInputEndMs === undefined) {
              const detail = object(entry.detail);
              if (detail.native !== undefined) masks = { version: masks.version + 1, planes: readMasks(detail.native) };
              depthInputs.push({ timeMs: number(detail.timeMs, 0, Number.MAX_SAFE_INTEGER), grids: array(detail.grids, 4).map(readDepthGrid), native: masks });
            }
            if (name === 'map-reset' || unknownReset ||
                (name === 'supplemental-mode' && object(entry.detail).enabled === false)) depthInputs = [null];
          }
          if (name === 'checkpoint-restored' && entry.detail) {
            const planes = object(entry.detail).planes;
            if (validCheckpointPlanes(planes)) checkpointPlanes = planes;
          }
          if (name === 'map-reset' || (unknownReset && this.schemaVersion === 2)) {
            checkpointPlanes = undefined;
            observationStart = this.supplementalPoints.length;
          }
          if (name === 'supplemental-samples') {
            const values = numbers(object(entry.detail).millimeters);
            if (values.length % 3 || values.length > 6000 || this.supplementalPoints.length + values.length > 1_000_000) {
              throw new Error('보완 관측 데이터의 형식 또는 크기가 올바르지 않습니다.');
            }
            this.supplementalPoints.push(...values);
          }
          continue;
        }
        if (entry.type !== 'frame') throw new Error('지원하지 않는 기록 항목입니다.');
        const raw = object(entry.raw);
        const mapped = object(entry.mapped);
        const planeIds = new Set<number>();
        const planes = array(raw.planes).map(rawPlane => {
          const plane = object(rawPlane);
          const id = integer(plane.id);
          if (planeIds.has(id)) throw new Error('프레임에 중복된 평면 ID가 있습니다.');
          planeIds.add(id);
          const revision = integer(plane.revision);
          const key = `${id}:${revision}`;
          if (plane.polygon !== undefined) {
            if (planeGeometry.has(key)) throw new Error('중복된 평면 지오메트리 버전입니다.');
            planeGeometry.set(key, array(plane.polygon, 50_000).map(point => numbers(point, 3)));
          }
          const polygon = planeGeometry.get(key);
          if (!polygon) throw new Error('참조한 평면 지오메트리 버전이 없습니다.');
          return {
            id,
            revision,
            polygon,
            pose: plane.pose === null ? null : transform(plane.pose),
            orientation: optionalText(plane.orientation),
            label: optionalText(plane.semanticLabel),
          };
        });
        const meshIds = new Set<number>();
        const meshes = array(raw.meshes).map(rawMesh => {
          const mesh = object(rawMesh);
          const id = integer(mesh.id);
          if (meshIds.has(id)) throw new Error('프레임에 중복된 메시 ID가 있습니다.');
          meshIds.add(id);
          const key = `${id}:${integer(mesh.revision)}`;
          if (mesh.vertices !== undefined || mesh.indices !== undefined) {
            if (meshGeometry.has(key)) throw new Error('중복된 메시 지오메트리 버전입니다.');
            const vertices = numbers(mesh.vertices);
            const indices = numbers(mesh.indices);
            if (vertices.length % 3 || indices.length % 3) throw new Error('메시 삼각형 형식이 올바르지 않습니다.');
            for (const index of indices) {
              if (integer(index) >= vertices.length / 3) throw new Error('메시 인덱스가 정점 범위를 벗어납니다.');
            }
            meshGeometry.set(key, { vertices, indices });
          }
          const geometry = meshGeometry.get(key);
          if (!geometry) throw new Error('참조한 메시 지오메트리 버전이 없습니다.');
          return { ...geometry, pose: mesh.pose === null ? null : transform(mesh.pose) };
        });
        frames.push({
          elapsedMs,
          epoch,
          planes,
          meshes,
          mapTransform: transform(mapped.mapTransform),
          cameraPosition: numbers(mapped.cameraPosition, 3),
          viewerPose: raw.viewerPose === null ? null : transform(raw.viewerPose),
          emulatedPosition: raw.emulatedPosition === true,
          mappedPlaneCount: integer(mapped.planeCount),
          mappedAreaM2: number(mapped.areaM2, 0),
          pathDistanceM: number(mapped.pathDistanceM, 0),
          mapLocked: mapped.mapLocked === true,
          planeApiAvailable: raw.planeApiAvailable === true,
          checkpointPlanes,
          frameIntervalMs: entry.frameIntervalMs == null ? null : number(entry.frameIntervalMs, 0),
          depthInputs, nativeEpoch, depthComplete: this.depthInputEndMs === undefined,
          medianFps: mapped.medianFps == null ? null : number(mapped.medianFps, 0),
          coverage: readCoverage(mapped.coverage),
          firstWallMs: mapped.firstWallMs == null ? undefined : number(mapped.firstWallMs, 0),
          observationStart,
          observationEnd: this.supplementalPoints.length,
        });
        depthInputs = [];
        checkpointPlanes = undefined;
      }
    }
    if (frames.length === 0) throw new Error('이 기록에는 재생할 프레임이 없습니다.');
    this.frames = frames;
    this.problemTimes = problemTimes;
    this.durationMs = elapsedMs;
  }

  frameIndexAt(elapsedMs: number): number {
    let low = 0;
    let high = this.frames.length - 1;
    while (low < high) {
      const mid = Math.ceil((low + high) / 2);
      if (this.frames[mid].elapsedMs <= elapsedMs) low = mid;
      else high = mid - 1;
    }
    return low;
  }

  measurementAt(seconds: number) {
    const limit = seconds * 1000;
    if (this.durationMs < limit || this.frames[0].elapsedMs > limit) return null;
    const frame = this.frames[this.frameIndexAt(limit)];
    const intervals = this.frames.filter(item => item.elapsedMs <= limit && (item.frameIntervalMs ?? 0) > 0);
    const elapsed = intervals.reduce((sum, item) => sum + (item.frameIntervalMs ?? 0), 0);
    return {
      areaM2: frame.mappedAreaM2,
      supplementalPoints: (frame.observationEnd - frame.observationStart) / 3,
      sampledFps: this.schemaVersion === 2 ? frame.medianFps : elapsed > 0 ? intervals.length * 1000 / elapsed : null,
      coverage: frame.coverage,
    };
  }

  snapshotAt(elapsedMs: number): ReplaySnapshot {
    const frameIndex = this.frameIndexAt(elapsedMs);
    const frame = this.frames[frameIndex];
    const observations: THREE.Vector3[] = [];
    const observationStride = Math.max(1, Math.ceil((frame.observationEnd - frame.observationStart) / 3000));
    for (let index = frame.observationStart; index < frame.observationEnd; index += observationStride * 3) {
      observations.push(new THREE.Vector3().fromArray(this.supplementalPoints, index).multiplyScalar(0.001));
    }
    const inverseMap = new THREE.Matrix4().fromArray(frame.mapTransform).invert();
    const planes: SlamPlaneSnapshot[] = [];
    let rawAreaM2 = 0;
    let unposedPlaneCount = 0;
    for (const plane of frame.planes) {
      const areaM2 = polygonArea(plane.polygon);
      rawAreaM2 += areaM2;
      if (!plane.pose) {
        unposedPlaneCount++;
        continue;
      }
      const matrix = new THREE.Matrix4().multiplyMatrices(inverseMap, new THREE.Matrix4().fromArray(plane.pose));
      const vertical = plane.orientation === 'vertical' || (!plane.orientation && Math.abs(new THREE.Vector3(0, 1, 0).transformDirection(matrix).y) < 0.26);
      // Keep the map renderer's pairwise wall projection bounded for imported files.
      const stride = vertical ? Math.max(1, Math.ceil(plane.polygon.length / 128)) : 1;
      planes.push({
        id: `recorded-plane-${plane.id}`,
        label: plane.label ?? '관측 평면',
        category: vertical ? 'wall' : 'floor',
        orientation: vertical ? 'vertical' : 'horizontal',
        confidence: 1,
        locked: false,
        areaM2,
        worldPolygon: plane.polygon.filter((_, index) => index % stride === 0)
          .map(point => new THREE.Vector3().fromArray(point).applyMatrix4(matrix)),
      });
    }
    // The app records its trail in MapRoot coordinates. A reset starts a new segment.
    const trail: THREE.Vector3[] = [];
    for (let i = frameIndex; i >= Math.max(0, frameIndex - 599); i--) {
      const previous = this.frames[i];
      if (previous.epoch !== frame.epoch) break;
      trail.push(new THREE.Vector3().fromArray(previous.cameraPosition));
    }
    trail.reverse();
    const meshEdges: EdgeSegment2D[] = [];
    const triangleCount = frame.meshes.reduce((sum, mesh) => sum + mesh.indices.length / 3, 0);
    const triangleStride = Math.max(1, Math.ceil(triangleCount / 1000));
    let triangleIndex = 0;
    for (const mesh of frame.meshes) {
      if (!mesh.pose) continue;
      const matrix = new THREE.Matrix4().multiplyMatrices(inverseMap, new THREE.Matrix4().fromArray(mesh.pose));
      for (let i = 0; i < mesh.indices.length; i += 3) {
        if (triangleIndex++ % triangleStride !== 0) continue;
        const points = mesh.indices.slice(i, i + 3).map(index => new THREE.Vector3().fromArray(mesh.vertices, index * 3).applyMatrix4(matrix));
        for (let edge = 0; edge < 3; edge++) {
          const a = points[edge];
          const b = points[(edge + 1) % 3];
          meshEdges.push({ x1: a.x, z1: a.z, x2: b.x, z2: b.z, kind: 'silhouette' });
        }
      }
    }
    const forward = new THREE.Vector3(0, 0, -1);
    if (frame.viewerPose) {
      const cameraTransform = new THREE.Matrix4().multiplyMatrices(inverseMap, new THREE.Matrix4().fromArray(frame.viewerPose));
      forward.transformDirection(cameraTransform);
    }
    const telemetry: SlamTelemetry = {
      screenState: 'home', trackingState: 'Searching', mode: this.mode, minimapMode: 'north-up',
      planeCount: frame.mappedPlaneCount, lockedPlaneCount: 0, wallCount: 0, stepCount: 0,
      edgeSegmentCount: 0, edgeDetectionEnabled: true, totalAreaM2: frame.mappedAreaM2, avgConfidence: 0,
      cameraPosition: new THREE.Vector3().fromArray(frame.cameraPosition),
      cameraForwardXZ: { x: forward.x, z: forward.z }, originPosition: null,
      pathDistanceM: frame.pathDistanceM, anchorCount: 0, gridOpacity: 1, mapLocked: false,
      fastTurningGated: false, angularSpeedDegPerSec: 0, relocalizationCount: 0,
      lastDriftErrorM: 0, lastDriftErrorDeg: 0, webxrSupported: false,
    };
    return {
      frameIndex, telemetry, planes, trail, meshEdges, rawPlaneCount: frame.planes.length,
      rawAreaM2, unposedPlaneCount, meshCount: frame.meshes.length, sampledMeshes: triangleStride > 1, observations,
    };
  }
}
