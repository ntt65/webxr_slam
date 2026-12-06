import * as THREE from 'three';
import type { EdgeSegment2D, PlaneCategory, PlaneOrientation } from '../types.ts';

export interface StructuralPlaneInput {
  id: string;
  category: PlaneCategory;
  orientation: PlaneOrientation;
  /** Plane center in MapRoot space */
  center: THREE.Vector3;
  /** Unit normal in MapRoot space */
  normal: THREE.Vector3;
  /** Plane boundary polygon vertices in MapRoot space */
  polygon3D: THREE.Vector3[];
  holes?: THREE.Vector3[][];
  depth?: boolean;
}

const EDGE_EPSILON = 1e-5;

function ringIntervals(
  ring: readonly THREE.Vector3[],
  origin: THREE.Vector3,
  direction: THREE.Vector3,
  across: THREE.Vector3,
): [number, number][] {
  const offsets = ring.map(point => {
    const offset = point.clone().sub(origin);
    return { along: offset.dot(direction), side: offset.dot(across) };
  });
  const crossings: number[] = [];
  const intervals: [number, number][] = [];
  for (let i = 0; i < offsets.length; i++) {
    const a = offsets[i];
    const b = offsets[(i + 1) % offsets.length];
    const sideA = Math.abs(a.side) <= EDGE_EPSILON ? 0 : a.side;
    const sideB = Math.abs(b.side) <= EDGE_EPSILON ? 0 : b.side;
    if (sideA === 0 && sideB === 0) {
      intervals.push([Math.min(a.along, b.along), Math.max(a.along, b.along)]);
    } else if ((sideA > 0) !== (sideB > 0)) {
      crossings.push(a.along + (b.along - a.along) * (sideA / (sideA - sideB)));
    }
  }
  crossings.sort((a, b) => a - b);
  for (let i = 1; i < crossings.length; i += 2) intervals.push([crossings[i - 1], crossings[i]]);
  intervals.sort((a, b) => a[0] - b[0]);
  const merged: [number, number][] = [];
  for (const interval of intervals) {
    const last = merged.at(-1);
    if (last && interval[0] <= last[1] + EDGE_EPSILON) last[1] = Math.max(last[1], interval[1]);
    else merged.push(interval);
  }
  return merged;
}

function clipToPlane(plane: StructuralPlaneInput, origin: THREE.Vector3, direction: THREE.Vector3) {
  const across = new THREE.Vector3().crossVectors(plane.normal, direction);
  let intervals = ringIntervals(plane.polygon3D, origin, direction, across);
  for (const ring of plane.holes ?? []) {
    for (const [holeStart, holeEnd] of ringIntervals(ring, origin, direction, across)) {
      const remaining: [number, number][] = [];
      for (const [start, end] of intervals) {
        if (end <= holeStart || start >= holeEnd) remaining.push([start, end]);
        else {
          if (start < holeStart) remaining.push([start, holeStart]);
          if (end > holeEnd) remaining.push([holeEnd, end]);
        }
      }
      intervals = remaining;
    }
  }
  return intervals;
}

const MAX_EDGE_SEGMENTS = 1200;
const CREASE_COLOR = new THREE.Color(0xfbbf24); // Warm amber: floor-wall & wall-wall corners
const SILHOUETTE_COLOR = new THREE.Color(0x7dd3fc); // Sky cyan: step / curb lips

/**
 * Exact Plane-to-Plane Geometric Edge Extractor (Zero Per-Frame Polling):
 * - Runs ONLY when `ProgressiveSlamMapper.getTopologyVersion()` changes (e.g. when ARCore
 *   updates `plane.lastChangedTime` or a new plane is added/removed).
 * - Never polls depth buffers, never raycasts, and never creates fake planes.
 * - Extracts three exact architectural edge types in MapRoot space:
 *   1. Floor/Ceiling ∩ Wall horizontal crease lines (baseboard & cornice corners)
 *   2. Wall A ∩ Wall B vertical corner intersection lines
 *   3. Step / Stair / Curb perimeter silhouette edges
 */
export class PlaneIntersectionEdgeExtractor extends THREE.Group {
  private readonly positions = new Float32Array(MAX_EDGE_SEGMENTS * 6);
  private readonly colors = new Float32Array(MAX_EDGE_SEGMENTS * 6);
  private readonly geometry: THREE.BufferGeometry;
  private readonly material: THREE.LineBasicMaterial;
  private readonly lines: THREE.LineSegments;

  private readonly edge2DSegments: EdgeSegment2D[] = [];
  private segmentCount = 0;
  private enabled = true;
  private lastTopologyVersion = -1;

  constructor() {
    super();
    this.name = 'PlaneIntersectionEdgeExtractor';

    this.geometry = new THREE.BufferGeometry();
    const posAttr = new THREE.BufferAttribute(this.positions, 3);
    posAttr.setUsage(THREE.DynamicDrawUsage);
    const colAttr = new THREE.BufferAttribute(this.colors, 3);
    colAttr.setUsage(THREE.DynamicDrawUsage);
    this.geometry.setAttribute('position', posAttr);
    this.geometry.setAttribute('color', colAttr);
    this.geometry.setDrawRange(0, 0);

    this.material = new THREE.LineBasicMaterial({
      vertexColors: true,
      transparent: true,
      opacity: 0.95,
      depthWrite: false,
    });

    this.lines = new THREE.LineSegments(this.geometry, this.material);
    this.lines.frustumCulled = false;
    this.lines.renderOrder = 16;
    this.add(this.lines);
  }

  setEnabled(enabled: boolean) {
    this.enabled = enabled;
    this.lines.visible = enabled;
  }

  isEnabled(): boolean {
    return this.enabled;
  }

  getEdgeSegmentCount(): number {
    return this.segmentCount;
  }

  getEdgeSegments2D(): readonly EdgeSegment2D[] {
    return this.enabled ? this.edge2DSegments : [];
  }

  /**
   * Recomputes exact geometric corner & step edges ONLY if `topologyVersion` has changed.
   */
  syncFromPlanes(planes: StructuralPlaneInput[], topologyVersion: number): boolean {
    if (topologyVersion === this.lastTopologyVersion) {
      return false;
    }
    this.lastTopologyVersion = topologyVersion;

    this.segmentCount = 0;
    this.edge2DSegments.length = 0;

    if (planes.length === 0) {
      this.commitBuffer();
      return true;
    }

    interface HorizInfo {
      plane: StructuralPlaneInput;
      y: number;
      minX: number;
      maxX: number;
      minZ: number;
      maxZ: number;
    }

    interface VertInfo {
      plane: StructuralPlaneInput;
      nx: number;
      nz: number;
      /** Signed distance n · p in XZ */
      d: number;
      /** Tangent vector perpendicular to normal in XZ: (-nz, nx) */
      tx: number;
      tz: number;
      minU: number;
      maxU: number;
      minY: number;
      maxY: number;
    }

    const horizList: HorizInfo[] = [];
    const vertList: VertInfo[] = [];

    for (const p of planes) {
      if (p.depth || p.polygon3D.length < 3) continue;

      if (p.orientation === 'horizontal') {
        let sumY = 0;
        let minX = Infinity;
        let maxX = -Infinity;
        let minZ = Infinity;
        let maxZ = -Infinity;
        for (const v of p.polygon3D) {
          sumY += v.y;
          if (v.x < minX) minX = v.x;
          if (v.x > maxX) maxX = v.x;
          if (v.z < minZ) minZ = v.z;
          if (v.z > maxZ) maxZ = v.z;
        }
        horizList.push({
          plane: p,
          y: sumY / p.polygon3D.length,
          minX,
          maxX,
          minZ,
          maxZ,
        });
      } else {
        const horizLen = Math.hypot(p.normal.x, p.normal.z);
        if (horizLen < 0.3) continue;
        const nx = p.normal.x / horizLen;
        const nz = p.normal.z / horizLen;
        const tx = -nz;
        const tz = nx;

        let sumD = 0;
        let minU = Infinity;
        let maxU = -Infinity;
        let minY = Infinity;
        let maxY = -Infinity;
        for (const v of p.polygon3D) {
          sumD += v.x * nx + v.z * nz;
          const u = v.x * tx + v.z * tz;
          if (u < minU) minU = u;
          if (u > maxU) maxU = u;
          if (v.y < minY) minY = v.y;
          if (v.y > maxY) maxY = v.y;
        }
        vertList.push({
          plane: p,
          nx,
          nz,
          d: sumD / p.polygon3D.length,
          tx,
          tz,
          minU,
          maxU,
          minY,
          maxY,
        });
      }
    }

    // 1. Floor / Ceiling ∩ Wall exact horizontal crease edges
    const VERT_PROXIMITY_Y = 0.48;
    const HORIZ_PROXIMITY_M = 0.42;

    for (const h of horizList) {
      for (const v of vertList) {
        // Horizontal plane elevation must lie near the vertical wall's vertical extent
        if (h.y < v.minY - VERT_PROXIMITY_Y || h.y > v.maxY + VERT_PROXIMITY_Y) {
          continue;
        }

        // Check how close the horizontal plane's vertices come to the wall plane line (n · p = d)
        let minSigned = Infinity;
        let maxSigned = -Infinity;
        let hMinU = Infinity;
        let hMaxU = -Infinity;

        for (const pt of h.plane.polygon3D) {
          const dist = pt.x * v.nx + pt.z * v.nz - v.d;
          if (dist < minSigned) minSigned = dist;
          if (dist > maxSigned) maxSigned = dist;
          if (Math.abs(dist) <= HORIZ_PROXIMITY_M + 0.5) {
            const u = pt.x * v.tx + pt.z * v.tz;
            if (u < hMinU) hMinU = u;
            if (u > hMaxU) hMaxU = u;
          }
        }

        // Wall line must either intersect the horizontal plane or sit within HORIZ_PROXIMITY_M
        const planeDistanceToWall =
          minSigned <= 0 && maxSigned >= 0
            ? 0
            : Math.min(Math.abs(minSigned), Math.abs(maxSigned));
        if (planeDistanceToWall > HORIZ_PROXIMITY_M) continue;

        // If no single vertex was near the wall, project all vertices to bound the clipped span
        if (!Number.isFinite(hMinU) || !Number.isFinite(hMaxU)) {
          for (const pt of h.plane.polygon3D) {
            const u = pt.x * v.tx + pt.z * v.tz;
            if (u < hMinU) hMinU = u;
            if (u > hMaxU) hMaxU = u;
          }
        }

        const uStart = Math.max(v.minU, hMinU - 0.15);
        const uEnd = Math.min(v.maxU, hMaxU + 0.15);
        if (uEnd - uStart < 0.16) continue;

        const yEdge = h.y + 0.008;
        const ax = v.nx * v.d + v.tx * uStart;
        const az = v.nz * v.d + v.tz * uStart;
        const bx = v.nx * v.d + v.tx * uEnd;
        const bz = v.nz * v.d + v.tz * uEnd;

        this.pushSegment(ax, yEdge, az, bx, yEdge, bz, 'crease', true);
      }
    }

    // 2. Wall A ∩ Wall B exact vertical corner intersection edges
    const WALL_CORNER_GAP = 0.45;
    for (let i = 0; i < vertList.length; i++) {
      const a = vertList[i];
      for (let j = i + 1; j < vertList.length; j++) {
        const b = vertList[j];

        // Skip nearly parallel walls (angle < ~40 deg or > ~140 deg)
        const dot = Math.abs(a.nx * b.nx + a.nz * b.nz);
        if (dot > 0.76) continue;

        // Solve 2x2: a.nx*x + a.nz*z = a.d, b.nx*x + b.nz*z = b.d
        const det = a.nx * b.nz - a.nz * b.nx;
        if (Math.abs(det) < 0.2) continue;

        const cx = (a.d * b.nz - a.nz * b.d) / det;
        const cz = (a.nx * b.d - a.d * b.nx) / det;

        // Corner must lie within or near BOTH wall horizontal spans
        const uA = cx * a.tx + cz * a.tz;
        const uB = cx * b.tx + cz * b.tz;
        if (
          uA < a.minU - WALL_CORNER_GAP ||
          uA > a.maxU + WALL_CORNER_GAP ||
          uB < b.minU - WALL_CORNER_GAP ||
          uB > b.maxU + WALL_CORNER_GAP
        ) {
          continue;
        }

        const yMin = Math.max(a.minY, b.minY);
        const yMax = Math.min(a.maxY, b.maxY);
        if (yMax - yMin < 0.2) continue;

        this.pushSegment(cx, yMin, cz, cx, yMax, cz, 'crease', false);
      }
    }

    // Clip intersections involving fused depth to the observed polygons, including openings.
    for (const [index, depth] of planes.entries()) {
      if (!depth.depth) continue;
      for (const [otherIndex, other] of planes.entries()) {
        if (index === otherIndex || (other.depth && otherIndex < index)) continue;
        this.pushClippedIntersection(depth, other);
      }
    }

    // 3. Step / Stair / Curb silhouette perimeter edges
    for (const h of horizList) {
      if (h.plane.category !== 'step') continue;
      const poly = h.plane.polygon3D;
      for (let i = 0; i < poly.length; i++) {
        const p1 = poly[i];
        const p2 = poly[(i + 1) % poly.length];
        if (p1.distanceToSquared(p2) < 0.01) continue;
        this.pushSegment(
          p1.x,
          p1.y + 0.01,
          p1.z,
          p2.x,
          p2.y + 0.01,
          p2.z,
          'silhouette',
          true,
        );
      }
    }

    this.commitBuffer();
    return true;
  }

  private pushClippedIntersection(a: StructuralPlaneInput, b: StructuralPlaneInput) {
    const direction = new THREE.Vector3().crossVectors(a.normal, b.normal);
    const lengthSquared = direction.lengthSq();
    if (lengthSquared < 0.42) return;
    const origin = new THREE.Vector3().crossVectors(b.normal, direction).multiplyScalar(a.normal.dot(a.center))
      .addScaledVector(new THREE.Vector3().crossVectors(direction, a.normal), b.normal.dot(b.center))
      .multiplyScalar(1 / lengthSquared);
    direction.normalize();
    const intervalsA = clipToPlane(a, origin, direction);
    const intervalsB = clipToPlane(b, origin, direction);
    const includeIn2D = a.orientation !== b.orientation;
    for (const [startA, endA] of intervalsA) {
      for (const [startB, endB] of intervalsB) {
        const start = Math.max(startA, startB);
        const end = Math.min(endA, endB);
        if (end - start < 0.16) continue;
        const from = origin.clone().addScaledVector(direction, start);
        const to = origin.clone().addScaledVector(direction, end);
        this.pushSegment(from.x, from.y, from.z, to.x, to.y, to.z, 'crease', includeIn2D);
      }
    }
  }

  private pushSegment(
    ax: number,
    ay: number,
    az: number,
    bx: number,
    by: number,
    bz: number,
    kind: 'crease' | 'silhouette',
    includeIn2D: boolean,
  ) {
    if (this.segmentCount >= MAX_EDGE_SEGMENTS) return;

    const base = this.segmentCount * 6;
    this.positions[base] = ax;
    this.positions[base + 1] = ay;
    this.positions[base + 2] = az;
    this.positions[base + 3] = bx;
    this.positions[base + 4] = by;
    this.positions[base + 5] = bz;

    const c = kind === 'crease' ? CREASE_COLOR : SILHOUETTE_COLOR;
    this.colors[base] = c.r;
    this.colors[base + 1] = c.g;
    this.colors[base + 2] = c.b;
    this.colors[base + 3] = c.r;
    this.colors[base + 4] = c.g;
    this.colors[base + 5] = c.b;

    this.segmentCount++;

    if (includeIn2D && this.edge2DSegments.length < 400) {
      this.edge2DSegments.push({ x1: ax, z1: az, x2: bx, z2: bz, kind });
    }
  }

  private commitBuffer() {
    this.geometry.setDrawRange(0, this.segmentCount * 2);
    (this.geometry.attributes.position as THREE.BufferAttribute).needsUpdate = true;
    (this.geometry.attributes.color as THREE.BufferAttribute).needsUpdate = true;
  }

  reset() {
    this.segmentCount = 0;
    this.edge2DSegments.length = 0;
    this.lastTopologyVersion = -1;
    this.commitBuffer();
  }

  dispose() {
    this.reset();
    this.geometry.dispose();
    this.material.dispose();
  }
}
