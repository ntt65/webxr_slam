import * as THREE from 'three';

const MAX_POINTS = 30_000;
const CELL_SIZE = 0.08;
const MAX_TRIANGLES = 20_000;
const GRID_WIDTH = 16;
const GRID_HEIGHT = 12;

export function canJoinDepthTriangle(a: THREE.Vector3, b: THREE.Vector3, c: THREE.Vector3, maxEdge: number): boolean {
  const limit = maxEdge * maxEdge;
  return a.distanceToSquared(b) <= limit && b.distanceToSquared(c) <= limit && c.distanceToSquared(a) <= limit &&
    b.clone().sub(a).cross(c.clone().sub(a)).lengthSq() > 1e-8;
}

export class SurfaceObservationMapper extends THREE.Points<THREE.BufferGeometry, THREE.PointsMaterial> {
  private readonly cells = new Set<string>();
  private readonly positions = new Float32Array(MAX_POINTS * 3);
  private readonly attribute = new THREE.BufferAttribute(this.positions, 3).setUsage(THREE.DynamicDrawUsage);
  private readonly point = new THREE.Vector3();
  private readonly inverseProjection = new THREE.Matrix4();
  private readonly viewToMap = new THREE.Matrix4();
  private readonly inverseMap = new THREE.Matrix4();
  private readonly viewTransform = new THREE.Matrix4();
  private readonly depthGrid = Array.from({ length: GRID_WIDTH * GRID_HEIGHT }, () => new THREE.Vector3());
  private readonly depths = new Float32Array(GRID_WIDTH * GRID_HEIGHT);
  private readonly trianglePositions = new Float32Array(MAX_TRIANGLES * 9);
  private readonly triangleAttribute = new THREE.BufferAttribute(this.trianglePositions, 3).setUsage(THREE.DynamicDrawUsage);
  private readonly surfaceMesh = new THREE.Mesh(new THREE.BufferGeometry(), new THREE.MeshBasicMaterial({
    color: 0x38bdf8, opacity: 0.22, transparent: true, depthWrite: false, side: THREE.DoubleSide,
  }));
  private readonly triangles = new Set<string>();
  private session?: XRSession;
  private sources: XRHitTestSource[] = [];
  private lastSample = -Infinity;
  private depthFailed = false;

  constructor() {
    super(new THREE.BufferGeometry(), new THREE.PointsMaterial({ color: 0x7dd3fc, size: 0.025 }));
    this.geometry.setAttribute('position', this.attribute);
    this.geometry.setDrawRange(0, 0);
    this.frustumCulled = false;
    this.surfaceMesh.geometry.setAttribute('position', this.triangleAttribute);
    this.surfaceMesh.geometry.setDrawRange(0, 0);
    this.surfaceMesh.frustumCulled = false;
    this.add(this.surfaceMesh);
  }

  async attachSession(session: XRSession) {
    this.detach();
    this.session = session;
    if (!session.requestHitTestSource || typeof XRRay === 'undefined') return;
    try {
      const space = await session.requestReferenceSpace('viewer');
      if (this.session !== session) return;
      const directions = [[0, 0], [-0.26, 0], [0.26, 0], [0, -0.26], [0, 0.26]];
      for (const [x, y] of directions) {
        try {
          const source = await session.requestHitTestSource({ space, offsetRay: new XRRay(undefined, { x, y, z: -1, w: 0 }) });
          if (!source) continue;
          if (this.session === session) this.sources.push(source);
          else this.cancel(source);
        } catch {
          // Browsers can limit or decline hit-test sources independently of plane detection.
        }
        if (this.session !== session) return;
      }
    } catch {
      // Plane and mesh acquisition continue if viewer-space hits are unavailable.
    }
  }

  private cancel(source: XRHitTestSource) {
    try { source.cancel(); } catch { /* The runtime may have closed the session already. */ }
  }

  detach() {
    this.session = undefined;
    for (const source of this.sources) this.cancel(source);
    this.sources = [];
    this.depthFailed = false;
  }

  get count() { return this.cells.size; }
  get triangleCount() { return this.triangles.size; }

  private addSample(point: THREE.Vector3) {
    if (!Number.isFinite(point.x + point.y + point.z) || this.count >= MAX_POINTS) return;
    const key = [point.x, point.y, point.z].map(value => Math.floor(value / CELL_SIZE)).join(',');
    if (this.cells.has(key)) return;
    point.toArray(this.positions, this.count * 3);
    this.cells.add(key);
  }

  private addDepthTriangle(a: number, b: number, c: number) {
    if (this.triangleCount >= MAX_TRIANGLES) return;
    const nearest = Math.min(this.depths[a], this.depths[b], this.depths[c]);
    const farthest = Math.max(this.depths[a], this.depths[b], this.depths[c]);
    if (nearest <= 0 || farthest - nearest > 0.06 + 0.07 * nearest) return;
    const vertices = [this.depthGrid[a], this.depthGrid[b], this.depthGrid[c]];
    if (!canJoinDepthTriangle(vertices[0], vertices[1], vertices[2], 0.05 + 0.18 * nearest)) return;
    const key = vertices.map(point => [point.x, point.y, point.z].map(value => Math.floor(value / CELL_SIZE)).join(','))
      .sort().join('|');
    if (this.triangles.has(key)) return;
    vertices.forEach((point, index) => point.toArray(this.trianglePositions, this.triangleCount * 9 + index * 3));
    this.triangles.add(key);
  }

  sample(frame: XRFrame, space: XRReferenceSpace, mapTransform: THREE.Matrix4, capture = false) {
    const now = performance.now();
    if (!this.session || frame.session !== this.session || now - this.lastSample < 125 ||
        (this.count >= MAX_POINTS && this.triangleCount >= MAX_TRIANGLES)) return;
    this.lastSample = now;
    const viewer = frame.getViewerPose(space);
    if (!viewer || viewer.emulatedPosition) return;
    const before = this.count;
    const trianglesBefore = this.triangleCount;
    this.inverseMap.copy(mapTransform).invert();
    let hasDepth = false;
    if (!this.depthFailed && typeof frame.getDepthInformation === 'function') {
      try {
        for (const view of viewer.views) {
          const depth = frame.getDepthInformation(view);
          if (!depth) continue;
          this.inverseProjection.fromArray(view.projectionMatrix).invert();
          this.viewToMap.multiplyMatrices(this.inverseMap, this.viewTransform.fromArray(view.transform.matrix));
          this.depths.fill(0);
          for (let row = 0; row < GRID_HEIGHT; row++) {
            for (let col = 0; col < GRID_WIDTH; col++) {
              const u = (col + 0.5) / GRID_WIDTH;
              const v = (row + 0.5) / GRID_HEIGHT;
              const meters = depth.getDepthInMeters(u, v);
              if (!Number.isFinite(meters) || meters < 0.25 || meters > 8) continue;
              this.point.set(2 * u - 1, 1 - 2 * v, 0).applyMatrix4(this.inverseProjection);
              if (this.point.z >= -1e-6) continue;
              this.point.multiplyScalar(meters / -this.point.z).applyMatrix4(this.viewToMap);
              const index = row * GRID_WIDTH + col;
              this.depths[index] = meters;
              this.depthGrid[index].copy(this.point);
              this.addSample(this.point);
              hasDepth = true;
            }
          }
          for (let row = 0; row < GRID_HEIGHT - 1; row++) {
            for (let col = 0; col < GRID_WIDTH - 1; col++) {
              const top = row * GRID_WIDTH + col;
              const bottom = top + GRID_WIDTH;
              this.addDepthTriangle(top, top + 1, bottom);
              this.addDepthTriangle(top + 1, bottom + 1, bottom);
            }
          }
        }
      } catch {
        this.depthFailed = true;
      }
    }
    if (!hasDepth) {
      for (const source of this.sources) {
        try {
          const point = frame.getHitTestResults(source)[0]?.getPose(space)?.transform.position;
          if (point) this.addSample(this.point.set(point.x, point.y, point.z).applyMatrix4(this.inverseMap));
        } catch { /* An ended session can invalidate a pending source. */ }
      }
    }
    if (this.count !== before) {
      this.attribute.addUpdateRange(before * 3, (this.count - before) * 3);
      this.attribute.needsUpdate = true;
      this.geometry.setDrawRange(0, this.count);
    }
    if (this.triangleCount !== trianglesBefore) {
      this.triangleAttribute.addUpdateRange(trianglesBefore * 9, (this.triangleCount - trianglesBefore) * 9);
      this.triangleAttribute.needsUpdate = true;
      this.surfaceMesh.geometry.setDrawRange(0, this.triangleCount * 3);
    }
    if (capture) {
      return {
        source: hasDepth ? 'depth' : 'hit-test',
        millimeters: Array.from(this.positions.subarray(before * 3, this.count * 3), value => Math.round(value * 1000)),
        trianglesAdded: this.triangleCount - trianglesBefore,
        processingMs: performance.now() - now,
      };
    }
  }

  mapPoints(): THREE.Vector3[] {
    const points: THREE.Vector3[] = [];
    const stride = Math.max(1, Math.ceil(this.count / 1000));
    for (let index = 0; index < this.count; index += stride) {
      points.push(new THREE.Vector3().fromArray(this.positions, index * 3));
    }
    return points;
  }

  reset() {
    this.cells.clear();
    this.attribute.clearUpdateRanges();
    this.geometry.setDrawRange(0, 0);
    this.triangles.clear();
    this.triangleAttribute.clearUpdateRanges();
    this.surfaceMesh.geometry.setDrawRange(0, 0);
    this.lastSample = -Infinity;
  }

  dispose() {
    this.detach();
    this.geometry.dispose();
    this.material.dispose();
    this.surfaceMesh.geometry.dispose();
    this.surfaceMesh.material.dispose();
  }
}
