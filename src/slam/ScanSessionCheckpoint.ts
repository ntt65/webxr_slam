import * as THREE from 'three';
import type { StoredSlamPlane } from './ProgressiveSlamMapper.ts';

const KEY = 'spatial-slam-checkpoint-v1';
const MAX_CHECKPOINT_CHARS = 750_000;
const RESTORE_WAIT_MS = 4500;

interface Checkpoint {
  handle: string;
  anchorToMap: number[];
  planes: StoredSlamPlane[];
}

export function alignCheckpoint(anchorPose: ArrayLike<number>, anchorToMap: number[]): THREE.Matrix4 {
  return new THREE.Matrix4().fromArray(anchorPose).multiply(new THREE.Matrix4().fromArray(anchorToMap));
}

function validMatrix(value: unknown): value is number[] {
  return Array.isArray(value) && value.length === 16 && value.every(Number.isFinite) &&
    Math.abs(new THREE.Matrix4().fromArray(value).determinant()) > 1e-8;
}

export function validCheckpointPlanes(value: unknown): value is StoredSlamPlane[] {
  const categories = ['floor', 'wall', 'table', 'shelf', 'bench', 'step', 'ceiling'];
  return Array.isArray(value) && value.length <= 128 && value.every(plane =>
    plane && validMatrix(plane.matrix) && typeof plane.label === 'string' && categories.includes(plane.category) &&
    ['horizontal', 'vertical'].includes(plane.orientation) && Array.isArray(plane.hull) && plane.hull.length >= 3 &&
    plane.hull.length <= 1024 && plane.hull.every((point: { x: number; y: number } | null) =>
      point && Number.isFinite(point.x) && Number.isFinite(point.y)));
}

function loadCheckpoint(): Checkpoint | undefined {
  try {
    const raw = localStorage.getItem(KEY);
    if (!raw || raw.length > MAX_CHECKPOINT_CHARS) return;
    const value = JSON.parse(raw) as Checkpoint;
    if (typeof value.handle !== 'string' || !value.handle || !validMatrix(value.anchorToMap) ||
        !validCheckpointPlanes(value.planes)) return;
    return value;
  } catch { return undefined; }
}

export class ScanSessionCheckpoint {
  private session?: XRSession;
  private anchor?: XRAnchor;
  private handle?: string;
  private pending?: Checkpoint;
  private expiresAt = 0;
  private attempted = false;
  private generation = 0;
  private nextSave = 0;

  start(session: XRSession) {
    this.stop();
    this.session = session;
    this.pending = session.restorePersistentAnchor ? loadCheckpoint() : undefined;
    if (!this.pending) return;
    this.attempted = true;
    this.expiresAt = performance.now() + RESTORE_WAIT_MS;
    const generation = this.generation;
    void session.restorePersistentAnchor!(this.pending.handle).then(anchor => {
      if (this.generation !== generation || !this.pending) {
        anchor.delete();
        return;
      }
      this.anchor = anchor;
      this.handle = this.pending.handle;
    }).catch(() => {
      if (this.generation === generation) this.pending = undefined;
    });
  }

  get waiting() {
    if (this.pending && performance.now() >= this.expiresAt) {
      // Keep the earlier room until explicitly reset or restored in another session.
      this.pending = undefined;
      try { this.anchor?.delete(); } catch { /* The runtime may have closed the session. */ }
      this.anchor = undefined;
      this.handle = undefined;
    }
    return this.pending !== undefined;
  }

  restore(frame: XRFrame, space: XRReferenceSpace) {
    const previous = this.pending;
    if (!previous || frame.session !== this.session) return;
    let pose: XRPose | null | undefined;
    if (this.anchor) {
      try { pose = frame.getPose(this.anchor.anchorSpace, space); } catch { /* Wait for a valid XR frame. */ }
    }
    if (pose && !pose.emulatedPosition) {
      this.pending = undefined;
      return { transform: alignCheckpoint(pose.transform.matrix, previous.anchorToMap), planes: previous.planes };
    }
  }

  save(frame: XRFrame, space: XRReferenceSpace, mapTransform: THREE.Matrix4, getPlanes: () => StoredSlamPlane[]) {
    const session = this.session;
    if (!session?.restorePersistentAnchor || frame.session !== session || this.pending || performance.now() < this.nextSave) return;
    this.nextSave = performance.now() + 2000;
    const planes = getPlanes().filter(plane => plane.hull.length <= 1024);
    if (planes.length === 0) return;
    if (this.anchor && this.handle) {
      try {
        const pose = frame.getPose(this.anchor.anchorSpace, space);
        if (!pose || pose.emulatedPosition) return;
        const anchorToMap = new THREE.Matrix4().fromArray(pose.transform.matrix).invert().multiply(mapTransform).toArray();
        const serialized = JSON.stringify({ handle: this.handle, anchorToMap, planes });
        if (serialized.length <= MAX_CHECKPOINT_CHARS) localStorage.setItem(KEY, serialized);
      } catch { /* The regular scan recording remains available when local storage is full. */ }
      return;
    }
    if (this.attempted || !frame.createAnchor) return;
    const viewer = frame.getViewerPose(space);
    if (!viewer || viewer.emulatedPosition) return;
    this.attempted = true;
    const generation = this.generation;
    void frame.createAnchor(viewer.transform, space).then(async anchor => {
      try {
        if (generation !== this.generation) return;
        const handle = await anchor.requestPersistentHandle?.();
        if (!handle) return;
        if (generation !== this.generation) {
          await session.deletePersistentAnchor?.(handle);
          return;
        }
        this.anchor = anchor;
        this.handle = handle;
      } finally {
        if (this.anchor !== anchor) anchor.delete();
      }
    }).catch(() => { /* This device may support session anchors only. */ });
  }

  clear() {
    const session = this.session;
    const handle = this.handle ?? loadCheckpoint()?.handle;
    try { localStorage.removeItem(KEY); } catch { /* Storage can be disabled. */ }
    this.stop();
    this.session = session;
    if (handle) void session?.deletePersistentAnchor?.(handle).catch(() => undefined);
  }

  stop() {
    this.generation++;
    try { this.anchor?.delete(); } catch { /* The anchor may already have been deleted by the runtime. */ }
    this.anchor = undefined;
    this.handle = undefined;
    this.pending = undefined;
    this.session = undefined;
    this.attempted = false;
    this.nextSave = 0;
  }
}
