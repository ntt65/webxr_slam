import type { SurfaceSource } from './ScanMeasurements.ts';
import * as THREE from 'three';
import * as xb from 'xrblocks';
import {
  createSlamGridMaterial,
  createSlamOutlineMaterial,
} from '../shaders/slamGridShader.ts';
import type {
  PlaneCategory,
  PlaneOrientation,
  SlamHitResult,
  SlamPlaneSnapshot,
  SlamTrackingState,
  Vec2Point,
} from '../types.ts';
import { DepthWorkerClient } from './DepthWorkerClient.ts';
import { unpackPatch } from './DepthFusionTask.ts';
import { connectedOutlines } from './ConnectedPlaneOutlines.ts';
import { DepthSurfaceFusion, nativeAreas, type DepthGrid, type DepthPatch } from './DepthSurfaceFusion.ts';
import type { StructuralPlaneInput } from './PlaneIntersectionEdgeExtractor.ts';
import type { PlaneAlignmentObservation } from './DriftRelocalizer.ts';

export interface WebXRPlaneLike {
  planeSpace: XRSpace;
  polygon: ReadonlyArray<{ x: number; y: number; z: number }>;
  orientation?: string;
  semanticLabel?: string;
  lastChangedTime?: number;
}

interface WebXRMeshLike {
  meshSpace: XRSpace;
  vertices: Float32Array;
  indices: Uint32Array | Uint16Array;
  semanticLabel?: string;
  lastChangedTime?: number;
}

export interface WebXRFrameLike {
  getPose(space: XRSpace, baseSpace: XRSpace): { transform: { matrix: ArrayLike<number> } } | null | undefined;
  detectedPlanes?: Set<WebXRPlaneLike>;
  detectedMeshes?: Set<WebXRMeshLike>;
}

interface XrMeshEntry {
  mesh: THREE.Mesh;
  lastChangedTime: number;
}

interface PlaneRecord {
  id: string;
  label: string;
  category: PlaneCategory;
  orientation: PlaneOrientation;
  center: THREE.Vector3;
  quaternion: THREE.Quaternion;
  /** Local matrix relative to ProgressiveSlamMapper (MapRoot space) */
  localMatrix: THREE.Matrix4;
  displayHull2D: Vec2Point[];
  confidence: number;
  locked: boolean;
  lockedNotified: boolean;
  materialized: boolean;
  tracked: boolean;
  repeatObservation?: { camera: THREE.Vector3; center: THREE.Vector3; normal: THREE.Vector3; area: number };
  repeatConfirmed?: boolean;
  lockedPose?: THREE.Matrix4;
  lastEdgeMatrix: THREE.Matrix4;
  areaM2: number;
  /** Cached ARCore/WebXR lastChangedTime so geometry only rebuilds when ARCore actually changes it */
  xrLastChangedTime: number;
  group: THREE.Group;
  gridMesh: THREE.Mesh;
  outlineLoop: THREE.LineLoop;
  gridMaterial: THREE.ShaderMaterial;
  outlineMaterial: THREE.LineBasicMaterial;
}

export interface StoredSlamPlane {
  matrix: number[];
  hull: Vec2Point[];
  label: string;
  category: PlaneCategory;
  orientation: PlaneOrientation;
}

export interface ProgressiveSlamCallbacks {
  onFirstStableHit?: (mapPoint: THREE.Vector3) => void;
  onPlaneLocked?: (id: string, center: THREE.Vector3, normal: THREE.Vector3) => void;
  onPlaneTrackingChange?: (id: string, reason: 'pose-lost' | 'removed' | 'reacquired' | 'merged', replacementId?: string) => void;
}

// Pre-allocated scratch math helpers (zero GC in render loop)
const _raycaster = new THREE.Raycaster();
const _ndc = new THREE.Vector2();
const _worldPt = new THREE.Vector3();
const _camPos = new THREE.Vector3();
const _normal = new THREE.Vector3();
const _upVec = new THREE.Vector3(0, 0, 1);
const _quat = new THREE.Quaternion();
const _invMapperWorld = new THREE.Matrix4();
const _poseMat = new THREE.Matrix4();
const _localMat = new THREE.Matrix4();
const _posePos = new THREE.Vector3();
const _poseQuat = new THREE.Quaternion();
const _poseScale = new THREE.Vector3();
const _rotFixPlaneXY = new THREE.Quaternion().setFromEuler(new THREE.Euler(-Math.PI / 2, 0, 0));
const SAME_PLANE_NORMAL = Math.cos(THREE.MathUtils.degToRad(15));

/** Shoelace polygon area in square meters */
function computePolygonArea(poly: Vec2Point[]): number {
  if (poly.length < 3) return 0;
  let area = 0;
  for (let i = 0; i < poly.length; i++) {
    const a = poly[i];
    const b = poly[(i + 1) % poly.length];
    area += a.x * b.y - b.x * a.y;
  }
  return Math.abs(area) * 0.5;
}

function containsPoint(polygon: Vec2Point[], x: number, y: number): boolean {
  let inside = false;
  for (let index = 0; index < polygon.length; index++) {
    const a = polygon[index];
    const b = polygon[(index + 1) % polygon.length];
    const dx = b.x - a.x;
    const dy = b.y - a.y;
    const squaredLength = dx * dx + dy * dy;
    if (squaredLength > 0) {
      const fraction = THREE.MathUtils.clamp(((x - a.x) * dx + (y - a.y) * dy) / squaredLength, 0, 1);
      if (Math.hypot(x - a.x - fraction * dx, y - a.y - fraction * dy) <= 0.015) return true;
    }
    if ((a.y > y) !== (b.y > y) && x < a.x + (y - a.y) * dx / dy) inside = !inside;
  }
  return inside;
}

function classifySemanticLabel(label?: string, orientation?: string): PlaneCategory {
  const lower = (label ?? '').toLowerCase();
  if (lower.includes('floor')) return 'floor';
  if (lower.includes('stair') || lower.includes('step') || lower.includes('curb')) return 'step';
  if (lower.includes('table') || lower.includes('desk')) return 'table';
  if (lower.includes('shelf') || lower.includes('counter')) return 'shelf';
  if (lower.includes('bench') || lower.includes('couch') || lower.includes('seat')) return 'bench';
  if (lower.includes('ceiling')) return 'ceiling';
  if (lower.includes('wall') || (orientation ?? '').toLowerCase() === 'vertical') return 'wall';
  return 'floor';
}

function buildPolygonGeometry(hull: Vec2Point[]): THREE.ShapeGeometry {
  const shape = new THREE.Shape();
  shape.moveTo(hull[0].x, hull[0].y);
  for (let i = 1; i < hull.length; i++) {
    shape.lineTo(hull[i].x, hull[i].y);
  }
  shape.closePath();
  return new THREE.ShapeGeometry(shape);
}

function buildOutlineGeometry(hull: Vec2Point[]): THREE.BufferGeometry {
  const arr = new Float32Array(hull.length * 3);
  for (let i = 0; i < hull.length; i++) {
    arr[i * 3] = hull[i].x;
    arr[i * 3 + 1] = hull[i].y;
    arr[i * 3 + 2] = 0.004;
  }
  const geo = new THREE.BufferGeometry();
  geo.setAttribute('position', new THREE.BufferAttribute(arr, 3));
  return geo;
}

/**
 * Pure WebXR AR Spatial Mapping Engine (ARCore plane-detection + mesh-detection + hit-test):
 * - 1:1 `Map<XRPlane, PlaneRecord>`: never duplicates meshes across frames.
 * - `lastChangedTime`-gated geometry rebuilds: zero CPU/GPU churn when planes haven't changed.
 * - Immediately removes and `.dispose()`s subsumed or dropped planes/meshes.
 * - Shared pre-compiled GPU materials per category (at most 7 shaders total).
 * - Exposes monotonic `topologyVersion` so plane-intersection edge extraction runs strictly once per change.
 */
export class ProgressiveSlamMapper extends THREE.Group {
  private readonly combinedLines = new THREE.Group();
  private readonly hiddenOutlines = new Set<THREE.LineLoop>();
  private combinedIds = new Set<string>();
  private combinedSnapshots: SlamPlaneSnapshot[] = [];
  private combinedVersion = -1;
  private nextOutlineUpdate = 0;
  private readonly depthWorker = new DepthWorkerClient();
  private workerCells?: number;
  readonly depthFusion = new DepthSurfaceFusion();
  private readonly depthObjects = new Map<string, { patch: DepthPatch; group: THREE.Group; mesh: THREE.Mesh }>();
  private nativeCacheVersion = -1;
  private nativeSnapshots: SlamPlaneSnapshot[] = [];
  private nativeArea = { total: 0, floor: 0, wall: 0 };
  private lastDepthUpdate = -Infinity;

  private readonly planes = new Map<string, PlaneRecord>();
  private readonly xrPlaneMap = new Map<WebXRPlaneLike, PlaneRecord>();
  private readonly archivedPlanes = new Map<PlaneRecord, WebXRPlaneLike | undefined>();
  private readonly xrMeshMap = new Map<WebXRMeshLike, XrMeshEntry>();

  private readonly sharedGridMaterials = new Map<PlaneCategory, THREE.ShaderMaterial>();
  private readonly sharedOutlineMaterials = new Map<PlaneCategory, THREE.LineBasicMaterial>();
  private readonly sharedXrMeshMaterial: THREE.MeshBasicMaterial;

  private callbacks: ProgressiveSlamCallbacks = {};
  private xrPlaneSeq = 0;
  private topologyVersion = 0;
  private depthTopologyVersion = 0;

  private readonly reticleGroup: THREE.Group;
  private readonly reticleRingMat: THREE.MeshBasicMaterial;
  private currentHoverHit: SlamHitResult | null = null;

  private gridOpacity = 0.72;
  private mapLocked = false;
  private firstStableHitEmitted = false;

  private trackingState: SlamTrackingState = 'Searching';

  private xrHitTestSource: XRHitTestSource | null = null;
  private hitTestSession?: XRSession;
  private hitTestGeneration = 0;
  private lastXrHitPose: { point: THREE.Vector3; normal: THREE.Vector3 } | null = null;

  constructor(callbacks?: ProgressiveSlamCallbacks) {
    super();
    this.name = 'ProgressiveSlamMapper';
    if (callbacks) this.callbacks = callbacks;

    this.sharedXrMeshMaterial = new THREE.MeshBasicMaterial({ visible: false });

    // 3D Surface-Aligned Hit-Test Reticle
    this.reticleGroup = new THREE.Group();
    this.reticleGroup.visible = false;
    this.reticleGroup.renderOrder = 25;
    this.reticleRingMat = new THREE.MeshBasicMaterial({
      color: 0x5eead4,
      transparent: true,
      opacity: 0.9,
      side: THREE.DoubleSide,
      depthWrite: false,
    });
    const outerRing = new THREE.Mesh(
      new THREE.RingGeometry(0.068, 0.082, 32),
      this.reticleRingMat,
    );
    const innerDot = new THREE.Mesh(
      new THREE.CircleGeometry(0.012, 16),
      this.reticleRingMat,
    );
    this.reticleGroup.add(outerRing, innerDot);
    this.add(this.reticleGroup);
  }

  setMapLocked(locked: boolean) {
    this.mapLocked = locked;
  }

  isMapLocked(): boolean {
    return this.mapLocked;
  }

  setGridOpacity(opacity: number) {
    this.gridOpacity = THREE.MathUtils.clamp(opacity, 0, 1);
    const outlineOp =
      this.gridOpacity <= 0.01 ? 0 : Math.min(1, this.gridOpacity * 1.15 + 0.12);
    for (const mat of this.sharedGridMaterials.values()) {
      mat.uniforms.uOpacity.value = this.gridOpacity;
    }
    for (const mat of this.sharedOutlineMaterials.values()) {
      mat.opacity = outlineOp;
    }
  }

  getGridOpacity(): number {
    return this.gridOpacity;
  }

  getTrackingState(): SlamTrackingState {
    return this.trackingState;
  }

  getTopologyVersion(): number {
    return this.topologyVersion + this.depthTopologyVersion;
  }

  getObservationCounts() {
    let retainedPlanes = 0;
    for (const record of this.planes.values()) if (record.materialized && !record.tracked) retainedPlanes++;
    let maxLayerRmsMeters = 0;
    for (const { patch } of this.depthObjects.values()) maxLayerRmsMeters = Math.max(maxLayerRmsMeters, patch.layerRmsMeters);
    return { meshCount: this.xrMeshMap.size, retainedPlanes, depthPlanes: this.depthObjects.size, maxLayerRmsMeters };
  }

  getCurrentHoverHit(): SlamHitResult | null {
    return this.currentHoverHit;
  }

  private cacheNative() {
    if (this.nativeCacheVersion === this.topologyVersion) return;
    this.nativeSnapshots = this.getNativeSnapshots();
    this.nativeArea = nativeAreas(this.nativeSnapshots);
    this.nativeCacheVersion = this.topologyVersion;
  }

  clearDepth() {
    this.clearCombinedOutlines();
    this.depthWorker.reset();
    this.workerCells = undefined;
    this.depthFusion.reset();
    if (this.depthObjects.size) this.depthTopologyVersion++;
    if (this.currentHoverHit && this.depthObjects.has(this.currentHoverHit.planeId)) {
      this.currentHoverHit = null;
      this.reticleGroup.visible = false;
    }
    for (const object of this.depthObjects.values()) this.removeDepthGroup(object.group);
    this.depthObjects.clear();
    this.lastDepthUpdate = -Infinity;
  }

  private clearCombinedOutlines() {
    for (const line of this.hiddenOutlines) line.visible = true;
    this.hiddenOutlines.clear();
    for (const line of this.combinedLines.children) {
      if (line instanceof THREE.LineLoop) line.geometry.dispose();
    }
    this.combinedLines.clear();
    this.combinedIds.clear();
    this.combinedSnapshots = [];
    this.combinedVersion = -1;
    this.nextOutlineUpdate = 0;
  }

  private updateCombinedOutlines() {
    const version = this.getTopologyVersion();
    if (version === this.combinedVersion || performance.now() < this.nextOutlineUpdate) return;
    this.clearCombinedOutlines();
    this.cacheNative();
    this.nextOutlineUpdate = performance.now() + 250;
    this.combinedVersion = version;
    if (!this.combinedLines.parent) this.add(this.combinedLines);
    const active = this.nativeSnapshots.filter(p => this.planes.get(p.id)?.tracked);
    for (const group of connectedOutlines(active.concat(this.getDepthSnapshots()))) {
      for (const p of group.members) {
        this.combinedIds.add(p.id);
        const native = this.planes.get(p.id);
        if (native) this.hiddenOutlines.add(native.outlineLoop);
        for (const child of this.depthObjects.get(p.id)?.group.children ?? []) {
          if (child instanceof THREE.LineLoop) this.hiddenOutlines.add(child);
        }
      }
      for (const p of group.outlines) {
        this.combinedSnapshots.push(p);
        for (const ring of [p.worldPolygon, ...(p.holes ?? [])]) {
          const line = new THREE.LineLoop(new THREE.BufferGeometry().setFromPoints(ring), this.getSharedOutlineMaterial(p.category));
          line.renderOrder = 9;
          this.combinedLines.add(line);
        }
      }
    }
    for (const line of this.hiddenOutlines) line.visible = false;
  }

  private removeDepthGroup(group: THREE.Group) {
    group.removeFromParent();
    for (const child of group.children) {
      if (child instanceof THREE.Mesh || child instanceof THREE.LineLoop) child.geometry.dispose();
    }
  }

  get depthSampleReady() { return !this.mapLocked && this.depthWorker.ready; }
  get depthCellCount() { return this.workerCells ?? this.depthFusion.count; }

  drainDepthResult() {
    return !this.mapLocked && this.depthWorker.drain();
  }

  updateLiveDepth(grids: readonly DepthGrid[], timeMs: number, recordGrids: boolean,
    onApplied: (native: SlamPlaneSnapshot[] | undefined, workerMs: number, gridsJson?: string) => void, onError: () => void) {
    if (!this.depthSampleReady) return 'skipped';
    this.cacheNative();
    const native = this.nativeSnapshots;
    const status = this.depthWorker.submit(grids, timeMs, native, this.topologyVersion, recordGrids, reply => {
      this.workerCells = reply.count;
      if (reply.geometry) {
        const changed = new Map(reply.geometry.changed.map(p => [p.id, unpackPatch(p)]));
        const patches = reply.geometry.ids.map(id => changed.get(id) ?? this.depthObjects.get(id)!.patch);
        this.applyDepthPatches(patches);
      }
      onApplied(reply.geometry ? native : undefined, reply.workerMs, reply.gridsJson);
    }, onError);
    if (status === 'unavailable') {
      onApplied(this.updateDepth(grids, timeMs), 0);
      return 'inline';
    }
    return status;
  }

  updateDepth(grids: readonly DepthGrid[], timeMs: number, recorded?: { planes: SlamPlaneSnapshot[]; version: number }) {
    if (this.mapLocked) return;
    for (const grid of grids) this.depthFusion.ingest(grid);
    if (timeMs - this.lastDepthUpdate < 250) return;
    this.lastDepthUpdate = timeMs;
    if (!recorded) this.cacheNative();
    const native = recorded?.planes ?? this.nativeSnapshots;
    this.applyDepthPatches(this.depthFusion.patches(native, recorded?.version ?? this.topologyVersion));
    return native;
  }

  private applyDepthPatches(patches: DepthPatch[]) {
    const remaining = new Set(this.depthObjects.keys());
    for (const patch of patches) {
      remaining.delete(patch.id);
      const previous = this.depthObjects.get(patch.id);
      if (previous?.patch === patch) continue;
      if (previous) this.removeDepthGroup(previous.group);
      const rings = patch.polygon.map(ring => ring.slice(0, -1).map(([x, y]) => new THREE.Vector2(x, y)));
      const shape = new THREE.Shape(rings[0]);
      shape.holes = rings.slice(1).map(ring => new THREE.Path(ring));
      const group = new THREE.Group();
      group.matrixAutoUpdate = false;
      group.matrix.copy(patch.matrix);
      const mesh = new THREE.Mesh(new THREE.ShapeGeometry(shape), this.getSharedGridMaterial(patch.category));
      mesh.userData.slamPlaneId = patch.id;
      mesh.userData.surfaceLabel = patch.label;
      mesh.userData.category = patch.category;
      mesh.renderOrder = 8;
      group.add(mesh);
      for (const ring of rings) {
        const line = new THREE.LineLoop(buildOutlineGeometry(ring), this.getSharedOutlineMaterial(patch.category));
        line.renderOrder = 9;
        group.add(line);
      }
      this.add(group);
      this.depthObjects.set(patch.id, { patch, group, mesh });
      this.depthTopologyVersion++;
    }
    for (const id of remaining) {
      this.removeDepthGroup(this.depthObjects.get(id)!.group);
      this.depthObjects.delete(id);
      this.depthTopologyVersion++;
    }
  }

  getDepthSnapshots() {
    return [...this.depthObjects.values()].map(o => o.patch);
  }

  getCoverage() {
    this.cacheNative();
    const coverage = { nativeFloor: this.nativeArea.floor, nativeWall: this.nativeArea.wall, addedFloor: 0, addedWall: 0, addedHorizontal: 0 };
    for (const { patch } of this.depthObjects.values()) {
      if (patch.category === 'wall') coverage.addedWall += patch.areaM2;
      else if (patch.category === 'floor') coverage.addedFloor += patch.areaM2;
      else coverage.addedHorizontal += patch.areaM2;
    }
    return coverage;
  }

  observedSources(): SurfaceSource[] {
    const seen = new Set<SurfaceSource>();
    for (const rec of this.planes.values()) {
      if (!rec.materialized || !rec.tracked) continue;
      if (rec.category === 'wall') seen.add('nativeWall');
      if (rec.category === 'floor') seen.add('nativeFloor');
    }
    for (const { patch } of this.depthObjects.values()) {
      if (patch.category === 'wall') seen.add('depthWall');
      if (patch.category === 'floor') seen.add('depthFloor');
    }
    return [...seen];
  }

  getAggregateStats(): {
    planeCount: number;
    lockedPlaneCount: number;
    wallCount: number;
    stepCount: number;
    totalAreaM2: number;
    avgConfidence: number;
  } {
    let count = 0;
    let lockedCount = 0;
    let wallCount = 0;
    let stepCount = 0;
    this.cacheNative();
    let totalArea = this.nativeArea.total;
    let sumConf = 0;
    for (const rec of this.planes.values()) {
      if (!rec.materialized) continue;
      count++;
      if (rec.locked) lockedCount++;
      if (rec.category === 'wall') wallCount++;
      if (rec.category === 'step') stepCount++;
      sumConf += rec.confidence;
    }
    for (const { patch: snapshot } of this.depthObjects.values()) {
      count++;
      lockedCount++;
      if (snapshot.category === 'wall') wallCount++;
      totalArea += snapshot.areaM2;
      sumConf += snapshot.confidence;
    }
    return {
      planeCount: count,
      lockedPlaneCount: lockedCount,
      wallCount,
      stepCount,
      totalAreaM2: totalArea,
      avgConfidence: count > 0 ? sumConf / count : 0,
    };
  }

  getPrimaryFloorY(): number | null {
    let bestY: number | null = null;
    let bestScore = -Infinity;
    for (const rec of this.planes.values()) {
      if (!rec.materialized || rec.orientation !== 'horizontal') continue;
      const catBonus = rec.category === 'floor' ? 4.0 : 0;
      const score = catBonus + rec.areaM2 - rec.center.y * 0.5;
      if (score > bestScore) {
        bestScore = score;
        bestY = rec.center.y;
      }
    }
    return bestY;
  }

  /** Export clean plane geometry in MapRoot space for exact plane-intersection edge extraction */
  getStructuralPlaneInputs(): StructuralPlaneInput[] {
    const out: StructuralPlaneInput[] = [];
    for (const rec of this.planes.values()) {
      if (!rec.materialized || rec.displayHull2D.length < 3) continue;
      const poly3D: THREE.Vector3[] = [];
      for (const pt of rec.displayHull2D) {
        poly3D.push(new THREE.Vector3(pt.x, pt.y, 0).applyMatrix4(rec.localMatrix));
      }
      const normal = new THREE.Vector3(0, 0, 1).applyQuaternion(rec.quaternion).normalize();
      out.push({
        id: rec.id,
        category: rec.category,
        orientation: rec.orientation,
        center: rec.center.clone(),
        normal,
        polygon3D: poly3D,
      });
    }
    for (const { patch } of this.depthObjects.values()) {
      out.push({
        id: patch.id,
        category: patch.category,
        orientation: patch.orientation,
        center: patch.worldPolygon[0],
        normal: _upVec.clone().applyNormalMatrix(new THREE.Matrix3().getNormalMatrix(patch.matrix)),
        polygon3D: patch.worldPolygon,
        holes: patch.holes,
        depth: true,
      });
    }
    return out;
  }

  /** Export map-space polygons for the 2D minimap and Home full-map overview */
  getPlaneSnapshots(): SlamPlaneSnapshot[] {
    this.cacheNative();
    return this.nativeSnapshots.concat(this.getDepthSnapshots()).filter(p => !this.combinedIds.has(p.id)).concat(this.combinedSnapshots);
  }

  private getNativeSnapshots(): SlamPlaneSnapshot[] {
    const out: SlamPlaneSnapshot[] = [];
    for (const rec of this.planes.values()) {
      if (!rec.materialized || rec.displayHull2D.length < 3) continue;
      const mapPoly: THREE.Vector3[] = [];
      for (const pt of rec.displayHull2D) {
        mapPoly.push(new THREE.Vector3(pt.x, pt.y, 0).applyMatrix4(rec.localMatrix));
      }
      out.push({
        id: rec.id,
        label: rec.label,
        category: rec.category,
        orientation: rec.orientation,
        areaM2: rec.areaM2,
        confidence: rec.confidence,
        locked: rec.locked,
        worldPolygon: mapPoly,
      });
    }
    return out;
  }

  checkpointPlanes(): StoredSlamPlane[] {
    return [...this.planes.values()].filter(record => record.materialized && record.locked)
      .slice(-128).map(record => ({
        matrix: record.localMatrix.toArray(),
        hull: record.displayHull2D.map(point => ({ ...point })),
        label: record.label,
        category: record.category,
        orientation: record.orientation,
      }));
  }

  restoreCheckpointPlanes(planes: readonly StoredSlamPlane[]) {
    for (const plane of planes) {
      _localMat.fromArray(plane.matrix).decompose(_posePos, _poseQuat, _poseScale);
      const id = `restored_plane_${++this.xrPlaneSeq}`;
      const record = this.createPlaneRecord(id, plane.label, plane.category, plane.orientation, _posePos, _poseQuat);
      record.displayHull2D = plane.hull;
      record.areaM2 = computePolygonArea(plane.hull);
      record.tracked = false;
      record.locked = true;
      record.lockedNotified = true;
      record.materialized = true;
      record.group.visible = false;
      this.planes.set(id, record);
      this.archivedPlanes.set(record, undefined);
    }
    this.topologyVersion++;
  }

  async attachXRSession(session: XRSession) {
    this.detachXRSession();
    this.hitTestSession = session;
    const generation = this.hitTestGeneration;
    if (!session.requestHitTestSource) return;
    try {
      const viewerSpace = await session.requestReferenceSpace('viewer');
      if (generation !== this.hitTestGeneration) return;
      const source = await session.requestHitTestSource({ space: viewerSpace });
      if (generation === this.hitTestGeneration) this.xrHitTestSource = source ?? null;
      else source?.cancel();
    } catch {
      // Hit testing is optional and may be declined or invalidated during teardown.
    }
  }

  detachXRSession() {
    this.depthWorker.reset();
    this.hitTestGeneration++;
    this.hitTestSession = undefined;
    if (this.xrHitTestSource) {
      try {
        this.xrHitTestSource.cancel();
      } catch {
        // ignore cancel errors after session end
      }
    }
    this.xrHitTestSource = null;
    this.lastXrHitPose = null;
  }

  updateSlam(
    camera: THREE.Camera,
    scanningActive: boolean,
    isRecentlyRelocalized: boolean,
    xrFrame?: XRFrame | null,
    simulatorPlanes?: xb.DetectedPlane[],
  ) {
    if (scanningActive) {
      if (!this.mapLocked) {
        this.syncWebXRFrame(xrFrame ?? null, simulatorPlanes ?? []);
        this.updateCombinedOutlines();
      }
      this.updateWebXRHitTest(xrFrame ?? null);
    }

    // Determine authoritative SLAM status
    const materializedCount = this.getMaterializedCount() + this.xrMeshMap.size + this.depthObjects.size;
    if (this.mapLocked && materializedCount > 0) {
      this.trackingState = 'Locked';
    } else if (isRecentlyRelocalized && materializedCount > 0) {
      this.trackingState = 'Relocalized';
    } else if (materializedCount >= 1) {
      this.trackingState = 'Tracking';
    } else {
      this.trackingState = 'Searching';
    }

    for (const rec of this.planes.values()) {
      if (rec.locked && !rec.lockedNotified) {
        rec.lockedNotified = true;
        _normal.copy(_upVec).applyQuaternion(rec.quaternion).normalize();
        this.callbacks.onPlaneLocked?.(rec.id, rec.center.clone(), _normal.clone());
      }
    }

    this.updateCenterReticle(camera, scanningActive);
  }

  private getMaterializedCount(): number {
    let n = 0;
    for (const rec of this.planes.values()) {
      if (rec.materialized && rec.tracked) n++;
    }
    return n;
  }

  private getSharedGridMaterial(category: PlaneCategory): THREE.ShaderMaterial {
    let mat = this.sharedGridMaterials.get(category);
    if (!mat) {
      mat = createSlamGridMaterial(category, this.gridOpacity);
      this.sharedGridMaterials.set(category, mat);
    }
    return mat;
  }

  private getSharedOutlineMaterial(category: PlaneCategory): THREE.LineBasicMaterial {
    let mat = this.sharedOutlineMaterials.get(category);
    if (!mat) {
      mat = createSlamOutlineMaterial(category, this.gridOpacity);
      this.sharedOutlineMaterials.set(category, mat);
    }
    return mat;
  }

  private createPlaneRecord(
    id: string,
    label: string,
    category: PlaneCategory,
    orientation: PlaneOrientation,
    center: THREE.Vector3,
    quaternion: THREE.Quaternion,
  ): PlaneRecord {
    const group = new THREE.Group();
    group.name = `SlamPlane_${id}`;
    group.position.copy(center);
    group.quaternion.copy(quaternion);
    group.updateMatrix();

    const gridMaterial = this.getSharedGridMaterial(category);
    const outlineMaterial = this.getSharedOutlineMaterial(category);

    const gridMesh = new THREE.Mesh(new THREE.BufferGeometry(), gridMaterial);
    gridMesh.renderOrder = 8;
    gridMesh.userData.slamPlaneId = id;
    gridMesh.userData.surfaceLabel = label;
    gridMesh.userData.category = category;

    const outlineLoop = new THREE.LineLoop(new THREE.BufferGeometry(), outlineMaterial);
    outlineLoop.renderOrder = 9;

    group.add(gridMesh, outlineLoop);
    this.add(group);

    return {
      id,
      label,
      category,
      orientation,
      center: center.clone(),
      quaternion: quaternion.clone(),
      localMatrix: group.matrix.clone(),
      displayHull2D: [],
      confidence: 0.94,
      locked: false,
      lockedNotified: false,
      materialized: false,
      tracked: true,
      lastEdgeMatrix: group.matrix.clone(),
      areaM2: 0,
      xrLastChangedTime: -1,
      group,
      gridMesh,
      outlineLoop,
      gridMaterial,
      outlineMaterial,
    };
  }

  private syncWebXRFrame(xrFrame: XRFrame | null, simulatorPlanes: xb.DetectedPlane[]) {
    const frameLike = xrFrame as WebXRFrameLike | null;
    const refSpace = xb.core.renderer.xr?.getReferenceSpace?.() ?? null;
    if (frameLike && xrFrame && refSpace) {
      const viewer = xrFrame.getViewerPose(refSpace);
      const position = viewer && !viewer.emulatedPosition ? viewer.transform.position : undefined;
      this.ingestObservations(frameLike, refSpace, position ? new THREE.Vector3(position.x, position.y, position.z) : undefined);
    }

    if (xb.core.simulatorRunning && simulatorPlanes.length > 0) {
      this.updateWorldMatrix(true, false);
      _invMapperWorld.copy(this.matrixWorld).invert();
      this.syncSimulatorPlanes(simulatorPlanes);
    }
  }

  ingestObservations(frameLike: WebXRFrameLike, refSpace: XRReferenceSpace, viewerPosition?: THREE.Vector3) {
    if (this.mapLocked) return;
    this.updateWorldMatrix(true, false);
    _invMapperWorld.copy(this.matrixWorld).invert();
    if (frameLike.detectedPlanes) {
      this.syncNativeXRPlanes(frameLike, frameLike.detectedPlanes, refSpace, viewerPosition?.clone().applyMatrix4(_invMapperWorld));
    }
    if (frameLike.detectedMeshes) {
      this.syncNativeXRMeshes(frameLike, frameLike.detectedMeshes, refSpace);
    }
  }

  private syncNativeXRPlanes(
    frame: WebXRFrameLike,
    detectedPlanes: Set<WebXRPlaneLike>,
    refSpace: XRReferenceSpace,
    viewerPosition?: THREE.Vector3,
  ) {
    let topologyChanged = false;

    // Keep a bounded map of stable observations when the runtime drops their live handles.
    for (const [xrPlane, rec] of this.xrPlaneMap.entries()) {
      if (detectedPlanes.has(xrPlane)) continue;
      this.xrPlaneMap.delete(xrPlane);
      rec.tracked = false;
      rec.group.visible = false;
      this.callbacks.onPlaneTrackingChange?.(rec.id, 'removed');
      if (rec.materialized && (rec.locked || rec.repeatConfirmed)) this.archivedPlanes.set(rec, xrPlane);
      else this.removePlaneRecord(rec);
      topologyChanged = true;
    }

    let lowestFloorY = this.getPrimaryFloorY();
    if (lowestFloorY === null) {
      lowestFloorY = Infinity;
    }

    // 2. Create or update existing XRPlanes 1:1
    for (const xrPlane of detectedPlanes) {
      const pose = frame.getPose(xrPlane.planeSpace, refSpace);
      if (!pose) {
        const record = this.xrPlaneMap.get(xrPlane);
        if (record?.tracked) {
          record.tracked = false;
          record.group.visible = false;
          topologyChanged = true;
          this.callbacks.onPlaneTrackingChange?.(record.id, 'pose-lost');
        }
        continue;
      }

      _poseMat.fromArray(pose.transform.matrix);
      _localMat.multiplyMatrices(_invMapperWorld, _poseMat);
      _localMat.decompose(_posePos, _poseQuat, _poseScale);
      // Align Three.js local XY plane geometry with WebXR plane local XZ (normal +Y -> +Z)
      _poseQuat.multiply(_rotFixPlaneXY);

      const orientation = xrPlane.orientation?.toLowerCase();
      const isVertical = orientation === 'vertical' ||
        (!orientation && Math.abs(_normal.copy(_upVec).applyQuaternion(_poseQuat).y) < 0.26);
      if (!isVertical && _posePos.y < lowestFloorY) {
        lowestFloorY = _posePos.y;
      }

      let rec = this.xrPlaneMap.get(xrPlane);
      const changedTime = xrPlane.lastChangedTime ?? 0;
      if (!rec) {
        for (const [previous, handle] of this.archivedPlanes) {
          if (handle !== xrPlane) continue;
          this.archivedPlanes.delete(previous);
          this.xrPlaneMap.set(xrPlane, previous);
          rec = previous;
          break;
        }
      }

      if (!rec) {
        const id = `xr_plane_${++this.xrPlaneSeq}`;
        const { category, label } = this.classifyWebXRPlane(
          xrPlane.semanticLabel,
          isVertical,
          _posePos.y,
          lowestFloorY,
        );
        rec = this.createPlaneRecord(
          id,
          label,
          category,
          isVertical ? 'vertical' : 'horizontal',
          _posePos,
          _poseQuat,
        );
        this.xrPlaneMap.set(xrPlane, rec);
        this.planes.set(id, rec);
        topologyChanged = true;
      } else {
        if (!rec.tracked) {
          topologyChanged = true;
          this.callbacks.onPlaneTrackingChange?.(rec.id, 'reacquired');
        }
        rec.tracked = true;
        rec.group.visible = true;
        rec.group.position.copy(_posePos);
        rec.group.quaternion.copy(_poseQuat);
        rec.group.updateMatrix();
        rec.localMatrix.copy(rec.group.matrix);
        rec.center.copy(_posePos);
        rec.quaternion.copy(_poseQuat);
        const matrix = rec.group.matrix.elements;
        if (rec.lastEdgeMatrix.elements.some((value, index) => Math.abs(value - matrix[index]) >= 0.02)) {
          rec.lastEdgeMatrix.copy(rec.group.matrix);
          topologyChanged = true;
        }

        const nextOrientation = isVertical ? 'vertical' : 'horizontal';
        if (nextOrientation !== rec.orientation) {
          rec.orientation = nextOrientation;
          topologyChanged = true;
        }
        {
          const { category, label } = this.classifyWebXRPlane(
            xrPlane.semanticLabel,
            isVertical,
            _posePos.y,
            lowestFloorY,
          );
          if (category !== rec.category) {
            rec.category = category;
            rec.label = label;
            rec.gridMaterial = this.getSharedGridMaterial(category);
            rec.outlineMaterial = this.getSharedOutlineMaterial(category);
            rec.gridMesh.material = rec.gridMaterial;
            rec.outlineLoop.material = rec.outlineMaterial;
            rec.gridMesh.userData.category = category;
            rec.gridMesh.userData.surfaceLabel = label;
            topologyChanged = true;
          }
        }
      }

      // Rebuild geometry ONLY when ARCore updates lastChangedTime
      if (!rec.materialized || rec.xrLastChangedTime !== changedTime) {
        const poly = xrPlane.polygon;
        if (!poly || poly.length < 3) continue;

        const poly2D: Vec2Point[] = [];
        for (let i = 0; i < poly.length; i++) {
          poly2D.push({ x: poly[i].x, y: -poly[i].z });
        }
        const area = computePolygonArea(poly2D);
        if (area < 0.025) continue;

        // Replace fully covered archived observations instead of counting them twice.
        const normal = _upVec.clone().applyQuaternion(rec.quaternion);
        for (const previous of this.archivedPlanes.keys()) {
          if (previous.orientation !== rec.orientation ||
              Math.abs(normal.dot(_normal.copy(_upVec).applyQuaternion(previous.quaternion))) < SAME_PLANE_NORMAL) continue;
          const relative = new THREE.Matrix4().copy(rec.localMatrix).invert().multiply(previous.localMatrix);
          const projected = previous.displayHull2D.map(point => new THREE.Vector3(point.x, point.y, 0).applyMatrix4(relative));
          if (!projected.every(point => Math.abs(point.z) < 0.08 && containsPoint(poly2D, point.x, point.y))) continue;
          rec.repeatConfirmed = true;
          this.removePlaneRecord(previous);
          this.callbacks.onPlaneTrackingChange?.(previous.id, 'merged', rec.id);
        }

        rec.displayHull2D = poly2D;
        rec.areaM2 = area;
        rec.materialized = true;
        rec.xrLastChangedTime = changedTime;
        if (area >= 0.35 && !rec.locked) {
          rec.locked = true;
          rec.lockedPose = rec.localMatrix.clone();
        }

        const oldGridGeo = rec.gridMesh.geometry;
        rec.gridMesh.geometry = buildPolygonGeometry(poly2D);
        oldGridGeo.dispose();

        const oldOutlineGeo = rec.outlineLoop.geometry;
        rec.outlineLoop.geometry = buildOutlineGeometry(poly2D);
        oldOutlineGeo.dispose();

        if (!this.firstStableHitEmitted) {
          this.firstStableHitEmitted = true;
          this.callbacks.onFirstStableHit?.(rec.center.clone());
        }
        topologyChanged = true;
      }
      if (viewerPosition && rec.materialized && rec.orientation === 'vertical' && !rec.locked && !rec.repeatConfirmed) {
        this.confirmRepeatedObservation(rec, viewerPosition);
      }
    }

    for (const record of this.archivedPlanes.keys()) {
      if (this.archivedPlanes.size <= 128) break;
      this.removePlaneRecord(record);
      topologyChanged = true;
    }

    if (topologyChanged) {
      this.topologyVersion++;
    }
  }

  private confirmRepeatedObservation(record: PlaneRecord, camera: THREE.Vector3) {
    const first = record.repeatObservation;
    const normal = _upVec.clone().applyQuaternion(record.quaternion);
    if (!first || first.center.distanceToSquared(record.center) > 0.08 ** 2 ||
        Math.abs(first.normal.dot(normal)) < SAME_PLANE_NORMAL ||
        Math.min(first.area, record.areaM2) < 0.75 * Math.max(first.area, record.areaM2)) {
      record.repeatObservation = { camera: camera.clone(), center: record.center.clone(), normal, area: record.areaM2 };
    } else if (first.camera.distanceToSquared(camera) >= 0.10 ** 2) {
      record.repeatConfirmed = true;
      record.repeatObservation = undefined;
    }
  }

  getPlaneAlignmentObservations(frame: XRFrame, space: XRReferenceSpace): PlaneAlignmentObservation[] {
    const tracked = (frame as WebXRFrameLike).detectedPlanes;
    const observations: PlaneAlignmentObservation[] = [];
    if (!tracked) return observations;
    for (const [plane, record] of this.xrPlaneMap) {
      if (!record.lockedPose || !tracked.has(plane) || (record.category !== 'floor' && record.category !== 'wall')) continue;
      const pose = frame.getPose(plane.planeSpace, space);
      if (!pose || pose.emulatedPosition) continue;
      const live = new THREE.Matrix4().fromArray(pose.transform.matrix);
      observations.push({
        category: record.category,
        mapPoint: new THREE.Vector3().setFromMatrixPosition(record.lockedPose),
        mapNormal: _upVec.clone().transformDirection(record.lockedPose),
        xrPoint: new THREE.Vector3().setFromMatrixPosition(live),
        xrNormal: new THREE.Vector3(0, 1, 0).transformDirection(live),
      });
    }
    return observations;
  }

  private classifyWebXRPlane(
    semanticLabel: string | undefined,
    isVertical: boolean,
    planeY: number,
    lowestFloorY: number,
  ): { category: PlaneCategory; label: string } {
    if (isVertical) {
      const label = semanticLabel
        ? semanticLabel.charAt(0).toUpperCase() + semanticLabel.slice(1)
        : 'Wall';
      return { category: 'wall', label };
    }
    if (semanticLabel) {
      const cat = classifySemanticLabel(semanticLabel, 'horizontal');
      const label = semanticLabel.charAt(0).toUpperCase() + semanticLabel.slice(1);
      return { category: cat, label };
    }
    if (Number.isFinite(lowestFloorY)) {
      const relY = planeY - lowestFloorY;
      if (relY > 1.85) return { category: 'ceiling', label: 'Ceiling' };
      if (relY >= 0.52) return { category: 'table', label: 'Table' };
      if (relY >= 0.13) return { category: 'step', label: 'Step / Curb' };
    }
    return { category: 'floor', label: 'Floor' };
  }

  private syncNativeXRMeshes(
    frame: WebXRFrameLike,
    detectedMeshes: Set<WebXRMeshLike>,
    refSpace: XRReferenceSpace,
  ) {
    for (const [xrMesh, entry] of this.xrMeshMap.entries()) {
      if (!detectedMeshes.has(xrMesh)) {
        entry.mesh.removeFromParent();
        entry.mesh.geometry.dispose();
        this.xrMeshMap.delete(xrMesh);
      }
    }

    for (const xrMesh of detectedMeshes) {
      const pose = frame.getPose(xrMesh.meshSpace, refSpace);
      if (!pose) continue;

      let entry = this.xrMeshMap.get(xrMesh);
      const changedTime = xrMesh.lastChangedTime ?? 0;

      if (!entry) {
        const mesh = new THREE.Mesh(new THREE.BufferGeometry(), this.sharedXrMeshMaterial);
        mesh.renderOrder = 7;
        mesh.frustumCulled = false;
        this.add(mesh);
        entry = { mesh, lastChangedTime: -1 };
        this.xrMeshMap.set(xrMesh, entry);
      }

      _poseMat.fromArray(pose.transform.matrix);
      _localMat.multiplyMatrices(_invMapperWorld, _poseMat);
      _localMat.decompose(_posePos, _poseQuat, _poseScale);
      entry.mesh.position.copy(_posePos);
      entry.mesh.quaternion.copy(_poseQuat);
      entry.mesh.scale.copy(_poseScale);

      if (entry.lastChangedTime !== changedTime && xrMesh.vertices?.length >= 9) {
        const oldGeo = entry.mesh.geometry;
        const geo = new THREE.BufferGeometry();
        geo.setAttribute('position', new THREE.BufferAttribute(new Float32Array(xrMesh.vertices), 3));
        if (xrMesh.indices && xrMesh.indices.length >= 3) {
          geo.setIndex(new THREE.BufferAttribute(new Uint32Array(xrMesh.indices), 1));
        }
        geo.computeBoundingSphere();
        entry.mesh.geometry = geo;
        oldGeo.dispose();
        entry.lastChangedTime = changedTime;
      }
    }
  }

  private syncSimulatorPlanes(detectedPlanes: xb.DetectedPlane[]) {
    const activeIds = new Set<string>();
    let topologyChanged = false;

    for (let i = 0; i < detectedPlanes.length; i++) {
      const dp = detectedPlanes[i];
      const id = `sim_plane_${dp.uuid}`;
      const simPolygon = dp.simulatorPlane?.polygon;
      if (!simPolygon || simPolygon.length < 3) continue;

      const poly2D: Vec2Point[] = [];
      for (const p of simPolygon) {
        poly2D.push({ x: p.x, y: -p.y });
      }
      const area = computePolygonArea(poly2D);
      if (area < 0.03) continue;

      activeIds.add(id);
      const isVertical = (dp.orientation ?? '').toLowerCase() === 'vertical';
      _poseQuat.copy(dp.quaternion).multiply(_rotFixPlaneXY);
      _posePos.copy(dp.position).applyMatrix4(_invMapperWorld);

      let rec = this.planes.get(id);
      if (!rec) {
        const category = classifySemanticLabel(dp.label, isVertical ? 'vertical' : 'horizontal');
        const label = dp.label || (isVertical ? 'Wall' : 'Floor');
        rec = this.createPlaneRecord(
          id,
          label,
          category,
          isVertical ? 'vertical' : 'horizontal',
          _posePos,
          _poseQuat,
        );
        this.planes.set(id, rec);
        topologyChanged = true;
      }

      if (!rec.materialized || Math.abs(area - rec.areaM2) > 0.04) {
        rec.displayHull2D = poly2D;
        rec.areaM2 = area;
        rec.materialized = true;
        const oldGridGeo = rec.gridMesh.geometry;
        rec.gridMesh.geometry = buildPolygonGeometry(poly2D);
        oldGridGeo.dispose();
        const oldOutlineGeo = rec.outlineLoop.geometry;
        rec.outlineLoop.geometry = buildOutlineGeometry(poly2D);
        oldOutlineGeo.dispose();
        topologyChanged = true;
      }
    }

    for (const [id, rec] of this.planes.entries()) {
      if (id.startsWith('sim_plane_') && !activeIds.has(id)) {
        this.disposePlaneRecord(rec);
        this.planes.delete(id);
        topologyChanged = true;
      }
    }

    if (topologyChanged) {
      this.topologyVersion++;
    }
  }

  private updateWebXRHitTest(frame: XRFrame | null) {
    this.lastXrHitPose = null;
    if (!frame || frame.session !== this.hitTestSession || !this.xrHitTestSource) return;
    const refSpace = xb.core.renderer.xr?.getReferenceSpace?.();
    if (!refSpace) return;
    try {
      const pose = frame.getHitTestResults(this.xrHitTestSource)[0]?.getPose(refSpace);
      if (pose) {
        const p = pose.transform.position;
        const o = pose.transform.orientation;
        const normal = new THREE.Vector3(0, 1, 0).applyQuaternion(
          new THREE.Quaternion(o.x, o.y, o.z, o.w),
        );
        this.lastXrHitPose = {
          point: new THREE.Vector3(p.x, p.y, p.z),
          normal,
        };
      }
    } catch {
      // An invalid or cancelled hit-test source must not interrupt mapping.
    }
  }

  raycastMappedFromNDC(ndcX: number, ndcY: number, camera: THREE.Camera): SlamHitResult | null {
    _ndc.set(ndcX, ndcY);
    _raycaster.setFromCamera(_ndc, camera);
    return this.intersectMappedSurfaces();
  }

  raycastMappedFromRay(origin: THREE.Vector3, direction: THREE.Vector3): SlamHitResult | null {
    _raycaster.set(origin, direction);
    return this.intersectMappedSurfaces();
  }

  private intersectMappedSurfaces(): SlamHitResult | null {
    const meshes = this.getMappedGridMeshes();
    if (!meshes.length) return null;
    this.updateWorldMatrix(true, true);
    _raycaster.near = 0.1;
    _raycaster.far = 14;
    const hit = _raycaster.intersectObjects(meshes, false)[0];
    if (!hit) return null;
    const { slamPlaneId, surfaceLabel, category } = hit.object.userData;
    return {
      point: hit.point.clone(),
      normal: _upVec.clone().applyNormalMatrix(new THREE.Matrix3().getNormalMatrix(hit.object.matrixWorld)),
      distance: hit.distance,
      planeId: slamPlaneId,
      surfaceLabel,
      category,
    };
  }

  private getMappedGridMeshes(): THREE.Mesh[] {
    const list: THREE.Mesh[] = [];
    for (const rec of this.planes.values()) {
      if (rec.tracked && rec.materialized && rec.displayHull2D.length >= 3) {
        list.push(rec.gridMesh);
      }
    }
    for (const { mesh } of this.depthObjects.values()) list.push(mesh);
    return list;
  }

  private updateCenterReticle(camera: THREE.Camera, scanningActive: boolean) {
    if (!scanningActive) {
      this.currentHoverHit = null;
      this.reticleGroup.visible = false;
      return;
    }

    let hit = this.raycastMappedFromNDC(0, 0, camera);

    if (!hit && this.lastXrHitPose) {
      camera.getWorldPosition(_camPos);
      hit = {
        point: this.lastXrHitPose.point.clone(),
        normal: this.lastXrHitPose.normal.clone(),
        distance: _camPos.distanceTo(this.lastXrHitPose.point),
        planeId: 'xr_hittest',
        surfaceLabel: 'XR Surface',
        category: Math.abs(this.lastXrHitPose.normal.y) > 0.65 ? 'floor' : 'wall',
      };
    }

    this.currentHoverHit = hit;
    if (!hit) {
      this.reticleGroup.visible = false;
      return;
    }

    this.reticleGroup.visible = true;
    this.updateMatrixWorld(true);
    _invMapperWorld.copy(this.matrixWorld).invert();
    _worldPt.copy(hit.point).addScaledVector(hit.normal, 0.008).applyMatrix4(_invMapperWorld);
    this.reticleGroup.position.copy(_worldPt);
    _quat.setFromUnitVectors(_upVec, _normal.copy(hit.normal).transformDirection(_invMapperWorld));
    this.reticleGroup.quaternion.copy(_quat);
    const scale = THREE.MathUtils.clamp(hit.distance * 0.35, 0.55, 1.35);
    this.reticleGroup.scale.setScalar(scale);
  }

  resetMap() {
    this.clearDepth();
    for (const rec of this.planes.values()) {
      this.disposePlaneRecord(rec);
    }
    this.planes.clear();
    this.xrPlaneMap.clear();
    this.archivedPlanes.clear();

    for (const entry of this.xrMeshMap.values()) {
      entry.mesh.removeFromParent();
      entry.mesh.geometry.dispose();
    }
    this.xrMeshMap.clear();

    this.topologyVersion++;
    this.firstStableHitEmitted = false;
    this.mapLocked = false;
    this.trackingState = 'Searching';
    this.currentHoverHit = null;
    this.reticleGroup.visible = false;
  }

  private disposePlaneRecord(rec: PlaneRecord) {
    rec.group.removeFromParent();
    rec.gridMesh.geometry.dispose();
    rec.outlineLoop.geometry.dispose();
  }

  private removePlaneRecord(record: PlaneRecord) {
    this.archivedPlanes.delete(record);
    this.planes.delete(record.id);
    this.disposePlaneRecord(record);
  }

  dispose() {
    this.detachXRSession();
    this.resetMap();
    for (const mat of this.sharedGridMaterials.values()) {
      mat.dispose();
    }
    this.sharedGridMaterials.clear();
    for (const mat of this.sharedOutlineMaterials.values()) {
      mat.dispose();
    }
    this.sharedOutlineMaterials.clear();
    this.sharedXrMeshMaterial.dispose();
    this.reticleRingMat.dispose();
    this.reticleGroup.traverse((child) => {
      if (child instanceof THREE.Mesh) {
        child.geometry.dispose();
      }
    });
  }
}
