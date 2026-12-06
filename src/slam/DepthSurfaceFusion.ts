import * as THREE from 'three';
import clipping, { type MultiPolygon, type Pair, type Polygon } from 'polygon-clipping';
import type { PlaneCategory, SlamPlaneSnapshot } from '../types.ts';

export const fusionSettings = {
  revision: 2, cellSize: 0.08, poseSpacing: 0.10, requiredViews: 3,
  normalDegrees: 15, maxResidual: 0.05, minCells: 12, maxCells: 30000,
} as const;

export interface DepthGrid {
  width: number;
  height: number;
  sampleOffset?: [number, number];
  projection: number[];
  view: number[];
  map: number[];
  millimeters: number[];
}

export interface DepthPatch extends SlamPlaneSnapshot {
  matrix: THREE.Matrix4;
  polygon: Polygon;
  layerSupportCells: number;
  layerRmsMeters: number;
}

interface Cell {
  poses: THREE.Vector3[];
  hits: number;
  squaredResidual: number;
  seen: number;
}

interface Layer {
  id: number;
  normal: THREE.Vector3;
  basisNormal: THREE.Vector3;
  offset: number;
  fit: { count: number; meanU: number; meanDepth: number; spread: number; cross: number };
  origin: THREE.Vector3;
  u: THREE.Vector3;
  v: THREE.Vector3;
  matrix: THREE.Matrix4;
  cells: Map<string, Cell>;
  dirty: boolean;
  footprint: MultiPolygon;
  archived: MultiPolygon;
  archivedSupport: number;
  patches: DepthPatch[];
  lastSeen: number;
  nativeKey?: string;
  maskKey?: string;
}

const settings = fusionSettings;
const angle = THREE.MathUtils.degToRad(settings.normalDegrees);
const cosAngle = Math.cos(angle);
const cellSize = settings.cellSize;
const up = new THREE.Vector3(0, 1, 0);
const across = new THREE.Vector3(1, 0, 0);

function polygonArea(polygon: Polygon) {
  return polygon.reduce((sum, ring, i) => {
    let twiceArea = 0;
    for (let j = 1; j < ring.length; j++) {
      twiceArea += ring[j - 1][0] * ring[j][1] - ring[j][0] * ring[j - 1][1];
    }
    return sum + (i ? -1 : 1) * Math.abs(twiceArea) / 2;
  }, 0);
}

// Union horizontal runs of observed cells. Gaps remain holes or separate polygons.
function cellFootprint(cells: Iterable<[string, Cell]>) {
  const rows = new Map<number, number[]>();
  const observations = cells instanceof Map ? cells : new Map(cells);
  const confirmed = (x: number, y: number) => (observations.get(x + ',' + y)?.poses.length ?? 0) >= settings.requiredViews;
  for (const [key, cell] of observations) {
    if (cell.poses.length < settings.requiredViews - 1) continue;
    const [x, y] = key.split(',').map(Number);
    if (cell.poses.length < settings.requiredViews &&
        !(confirmed(x - 1, y) && confirmed(x + 1, y)) &&
        !(confirmed(x, y - 1) && confirmed(x, y + 1))) continue;
    const row = rows.get(y) ?? [];
    row.push(x);
    rows.set(y, row);
  }
  const runs: MultiPolygon = [];
  for (const [y, xs] of rows) {
    xs.sort((a, b) => a - b);
    for (let i = 0; i < xs.length; i++) {
      const left = xs[i] * cellSize;
      while (i + 1 < xs.length && xs[i + 1] === xs[i] + 1) i++;
      const right = (xs[i] + 1) * cellSize;
      const low = y * cellSize, high = (y + 1) * cellSize;
      runs.push([[[left, low], [right, low], [right, high], [left, high], [left, low]]]);
    }
  }
  return runs.length ? clipping.union(runs) : [];
}

// Clip the projection to the strip where BOTH measured planes agree in map space.
function supportedMask(layer: Layer, plane: SlamPlaneSnapshot): MultiPolygon {
  if ((plane.orientation === 'vertical') !== (layer.normal.y === 0) || plane.worldPolygon.length < 3) return [];
  const normal = polygonNormal(plane.worldPolygon);
  if (Math.abs(normal.dot(layer.normal)) < cosAngle) return [];
  const distances = plane.worldPolygon.map(p => layer.normal.dot(p) - layer.offset);
  if (distances.every(d => d > settings.maxResidual) || distances.every(d => d < -settings.maxResidual)) return [];
  const rings: Polygon = [plane.worldPolygon, ...(plane.holes ?? [])].map(ring =>
    ring.map((p): Pair => [layer.u.dot(p), layer.v.dot(p)]));
  if (distances.every(d => Math.abs(d) <= settings.maxResidual)) return [rings];

  // In layer coordinates the separation of two planes is affine. Clip a bounding
  // rectangle first, then intersect the original polygon so concavities and holes survive.
  let xMin = Infinity, yMin = Infinity, xMax = -Infinity, yMax = -Infinity;
  for (const [x, y] of rings[0]) {
    xMin = Math.min(xMin, x); xMax = Math.max(xMax, x);
    yMin = Math.min(yMin, y); yMax = Math.max(yMax, y);
  }
  const scale = layer.normal.dot(layer.basisNormal) / normal.dot(layer.basisNormal);
  const a = layer.normal.dot(layer.u) - scale * normal.dot(layer.u);
  const b = layer.normal.dot(layer.v) - scale * normal.dot(layer.v);
  const c = scale * normal.dot(plane.worldPolygon[0]) - layer.offset;
  let strip: Pair[] = [[xMin,yMin], [xMax,yMin], [xMax,yMax], [xMin,yMax]];
  for (const sign of [-1, 1]) {
    const clipped: Pair[] = [];
    for (let i = 0; i < strip.length; i++) {
      const p = strip[i], q = strip[(i + 1) % strip.length];
      const dp = sign * (a*p[0] + b*p[1] + c) - settings.maxResidual;
      const dq = sign * (a*q[0] + b*q[1] + c) - settings.maxResidual;
      if (dp <= 0) clipped.push(p);
      if ((dp < 0 && dq > 0) || (dp > 0 && dq < 0)) {
        const t = dp / (dp - dq);
        clipped.push([p[0] + t*(q[0]-p[0]), p[1] + t*(q[1]-p[1])]);
      }
    }
    strip = clipped;
  }
  return strip.length >= 3 ? clipping.intersection(rings, [strip]) : [];
}

function polygonNormal(points: readonly THREE.Vector3[]) {
  const normal = new THREE.Vector3(), a = new THREE.Vector3(), b = new THREE.Vector3();
  for (let i = 1; i + 1 < points.length; i++) {
    normal.add(a.subVectors(points[i], points[0]).cross(b.subVectors(points[i + 1], points[0])));
  }
  return normal.normalize();
}

/** Project coplanar native outlines before measuring overlap. Inclined or separated planes stay separate. */
export function nativeAreas(planes: readonly SlamPlaneSnapshot[]) {
  const groups: { normal: THREE.Vector3; origin: THREE.Vector3; u: THREE.Vector3; v: THREE.Vector3; category: PlaneCategory; polygons: MultiPolygon }[] = [];
  for (const plane of planes) {
    const points = plane.worldPolygon;
    if (points.length < 3) continue;
    const origin = points[0], normal = polygonNormal(points);
    if (!normal.lengthSq()) continue;
    let group = groups.find(g => g.category === plane.category && Math.abs(g.normal.dot(normal)) > cosAngle &&
      points.every(p => Math.abs(g.normal.dot(p) - g.normal.dot(g.origin)) <= settings.maxResidual));
    if (!group) {
      const u = new THREE.Vector3().crossVectors(Math.abs(normal.y) > 0.9 ? across : up, normal).normalize();
      group = { normal, origin, u, v: new THREE.Vector3().crossVectors(normal, u), category: plane.category, polygons: [] };
      groups.push(group);
    }
    const { u, v } = group;
    const ring = points.map((p): Pair => [u.dot(p), v.dot(p)]);
    ring.push(ring[0]);
    group.polygons.push([ring]);
  }
  const areas = { floor: 0, wall: 0, total: 0 };
  for (const group of groups) {
    const polygons = group.polygons.length === 1 ? group.polygons : clipping.union(group.polygons);
    const area = polygons.reduce((sum, poly) => sum + polygonArea(poly), 0);
    areas.total += area;
    if (group.category === 'wall' || group.category === 'floor') areas[group.category] += area;
  }
  return areas;
}

/** Map-local evidence only. The live and recorded grids enter through the same method. */
export class DepthSurfaceFusion {
  private layers: Layer[] = [];
  private nextId = 0;
  private sequence = 0;
  private cellCount = 0;
  private lastLayerEviction = -1;
  private points: THREE.Vector3[] = [];
  private readonly normal = new THREE.Vector3();
  private readonly edge = new THREE.Vector3();
  private readonly flat = new THREE.Vector3();
  get count() { return this.cellCount; }

  reset() {
    this.layers = [];
    this.nextId = 0;
    this.sequence = 0;
    this.lastLayerEviction = -1;
    this.cellCount = 0;
  }

  private layerFor(point: THREE.Vector3, normal: THREE.Vector3) {
    const n = this.flat.copy(normal);
    if (Math.abs(n.y) >= cosAngle) n.copy(up);
    else if (Math.abs(n.y) <= Math.sin(angle)) {
      n.y = 0;
      n.normalize();
    } else return;
    let best: Layer | undefined;
    let smallest: number = settings.maxResidual;
    for (const layer of this.layers) {
      if (Math.abs(layer.normal.dot(n)) < cosAngle) continue;
      const residual = Math.abs(layer.normal.dot(point) - layer.offset);
      if (residual <= smallest) { smallest = residual; best = layer; }
    }
    if (best) return best;
    if (this.layers.length >= 128) {
      // Retire a small stale hypothesis so early noisy frames cannot exhaust all directions.
      if (this.lastLayerEviction === this.sequence) return;
      this.lastLayerEviction = this.sequence;
      let stale = this.layers.findIndex(l => !l.footprint.length && this.sequence - l.lastSeen > 8);
      if (stale < 0) stale = this.layers.findIndex(l => this.sequence - l.lastSeen > 64);
      if (stale === -1) return;
      this.cellCount -= this.layers[stale].cells.size;
      this.layers.splice(stale, 1);
      for (const remaining of this.layers) remaining.nativeKey = undefined;
    }
    const origin = n.clone().multiplyScalar(n.dot(point));
    const u = n.y ? across.clone() : new THREE.Vector3().crossVectors(up, n).normalize();
    const v = new THREE.Vector3().crossVectors(n, u);
    const layer: Layer = {
      id: ++this.nextId, normal: n.clone(), basisNormal: n.clone(), origin, offset: n.dot(origin), u, v,
      fit: { count: 0, meanU: 0, meanDepth: 0, spread: 0, cross: 0 },
      matrix: new THREE.Matrix4().makeBasis(u, v, n).setPosition(origin),
      lastSeen: this.sequence, cells: new Map(), dirty: false, footprint: [], archived: [], archivedSupport: 0, patches: [],
    };
    this.layers.push(layer);
    return layer;
  }

  private makeRoom(active: Layer) {
    // Free a batch at a time, preserving established cells whenever possible.
    const candidates = this.layers.flatMap(layer => [...layer.cells].map(([key, cell]) => ({ layer, key, cell })));
    candidates.sort((a, b) => a.cell.poses.length - b.cell.poses.length || a.cell.seen - b.cell.seen);
    const archive = new Map<Layer, [string, Cell][]>();
    for (const { layer, key, cell } of candidates.slice(0, Math.ceil(settings.maxCells * 0.1))) {
      layer.cells.delete(key);
      if (cell.poses.length >= settings.requiredViews) {
        const cells = archive.get(layer) ?? [];
        cells.push([key, cell]);
        archive.set(layer, cells);
        layer.dirty = true;
      }
      this.cellCount--;
    }
    for (const [layer, cells] of archive) {
      const merged = clipping.union(layer.archived, cellFootprint(cells));
      // Bound the archived outline complexity, retaining larger connected regions first.
      let vertices = 0;
      layer.archived = merged.sort((a, b) => polygonArea(b) - polygonArea(a)).filter(poly => {
        const size = poly.reduce((sum, ring) => sum + ring.length, 0);
        if (vertices + size > 8192) return false;
        vertices += size;
        return true;
      });
      layer.archivedSupport = Math.round(layer.archived.reduce((sum, p) => sum + polygonArea(p), 0) / cellSize ** 2);
    }
    this.layers = this.layers.filter(layer => layer === active || layer.cells.size > 0 || layer.archived.length);
    for (const layer of this.layers) layer.nativeKey = undefined;
  }

  ingest(grid: Omit<DepthGrid, 'millimeters'> & { millimeters: ArrayLike<number> }) {
    const { width, height, millimeters } = grid;
    const [offsetX, offsetY] = grid.sampleOffset ?? [0.5, 0.5];
    const inverseProjection = new THREE.Matrix4().fromArray(grid.projection).invert();
    const toMap = new THREE.Matrix4().fromArray(grid.map).invert().multiply(new THREE.Matrix4().fromArray(grid.view));
    const camera = new THREE.Vector3().setFromMatrixPosition(toMap);
    this.sequence++;
    while (this.points.length < millimeters.length) this.points.push(new THREE.Vector3());
    for (let i = 0; i < millimeters.length; i++) {
      if (!millimeters[i]) continue;
      const point = this.points[i].set(2 * (i % width + offsetX) / width - 1,
        1 - 2 * (Math.floor(i / width) + offsetY) / height, 0).applyMatrix4(inverseProjection);
      point.multiplyScalar(-millimeters[i] / (1000 * point.z)).applyMatrix4(toMap);
    }
    const observed = new Set<Layer>();
    for (let y = 0; y < height - 1; y++) {
      for (let x = 0; x < width - 1; x++) {
        const i = y * width + x;
        const z = millimeters[i], right = millimeters[i + 1], below = millimeters[i + width];
        if (!z || !right || !below || Math.max(z, right, below) - Math.min(z, right, below) > 40 + 0.04 * z) continue;
        const point = this.points[i];
        if (!Number.isFinite(point.x + point.y + point.z)) continue;
        const limit = 0.04 * z + 40;
        const left = x > 0 && Math.abs(millimeters[i - 1] - z) < limit ? i - 1 : i;
        const above = y > 0 && Math.abs(millimeters[i - width] - z) < limit ? i - width : i;
        this.normal.subVectors(this.points[i + 1], this.points[left]).cross(this.edge.subVectors(this.points[i + width], this.points[above]));
        if (this.normal.lengthSq() < 1e-12) continue;
        const layer = this.layerFor(point, this.normal.normalize());
        if (!layer) continue;
        layer.lastSeen = this.sequence;
        const key = Math.floor(layer.u.dot(point) / cellSize) + ',' + Math.floor(layer.v.dot(point) / cellSize);
        let cell = layer.cells.get(key);
        if (!cell) {
          if (this.cellCount >= settings.maxCells) this.makeRoom(layer);
          cell = { poses: [], hits: 0, squaredResidual: 0, seen: 0 };
          layer.cells.set(key, cell);
          this.cellCount++;
        }
        if (cell.seen === this.sequence) continue;
        cell.seen = this.sequence;
        cell.hits++;
        cell.squaredResidual += (layer.normal.dot(point) - layer.offset) ** 2;
        const fit = layer.fit;
        const u = layer.u.dot(point), depth = layer.basisNormal.dot(point);
        const du = u - fit.meanU;
        fit.count++;
        fit.meanU += du / fit.count;
        fit.meanDepth += (depth - fit.meanDepth) / fit.count;
        fit.spread += du * (u - fit.meanU);
        fit.cross += du * (depth - fit.meanDepth);
        observed.add(layer);
        if (cell.poses.length < settings.requiredViews && cell.poses.every(p => p.distanceToSquared(camera) >= settings.poseSpacing ** 2)) {
          cell.poses.push(camera);
          if (cell.poses.length >= settings.requiredViews - 1) layer.dirty = true;
        }
      }
    }
    for (const layer of observed) {
      const fit = layer.fit;
      if (fit.count < settings.minCells) continue;
      const slope = layer.normal.y !== 0 || fit.spread < 0.01 ? 0 : fit.cross / fit.spread;
      if (Math.abs(slope) > Math.tan(angle)) continue;
      const intercept = fit.meanDepth - slope * fit.meanU;
      const normal = layer.basisNormal.clone().addScaledVector(layer.u, -slope).normalize();
      const offset = intercept / Math.hypot(1, slope);
      if (Math.abs(layer.offset - offset) < 0.005 && layer.normal.dot(normal) > 0.99996) continue;
      layer.normal.copy(normal);
      layer.offset = offset;
      layer.origin.copy(layer.basisNormal).multiplyScalar(intercept);
      layer.matrix.makeBasis(layer.u.clone().addScaledVector(layer.basisNormal, slope), layer.v, normal).setPosition(layer.origin);
      layer.nativeKey = undefined;
      layer.maskKey = undefined;
    }
  }

  patches(native: readonly SlamPlaneSnapshot[], nativeVersion: number) {
    const result: DepthPatch[] = [];
    const visible = [...native];
    let priorChanged = false;
    for (const layer of this.layers) {
      const key = String(nativeVersion);
      const needsFootprint = layer.dirty;
      if (layer.dirty) {
        const cells = cellFootprint(layer.cells);
        const shape = layer.archived.length ? clipping.union(layer.archived, cells) : cells;
        layer.footprint = shape.filter(poly => polygonArea(poly) >= settings.minCells * cellSize ** 2);
      }
      if (needsFootprint || priorChanged || layer.nativeKey !== key) {
        const masks: MultiPolygon = [], floorMasks: MultiPolygon = [];
        if (layer.footprint.length) {
          for (const plane of visible) {
            const mask = supportedMask(layer, plane);
            masks.push(...mask);
            if (plane.category === 'floor' && native.includes(plane)) floorMasks.push(...mask);
          }
        }
        const categories: PlaneCategory[] = layer.footprint.map(component => {
          if (!layer.normal.y) return 'wall';
          const overlap = floorMasks.length ? clipping.intersection(component, floorMasks) : [];
          return overlap.some(p => polygonArea(p) >= 2 * cellSize ** 2) ? 'floor' : 'horizontal';
        });
        const maskKey = JSON.stringify([categories, masks]);
        if (needsFootprint || maskKey !== layer.maskKey) {
          const polygons = layer.footprint.flatMap((component, i) =>
            (masks.length ? clipping.difference(component, masks) : [component]).map(polygon => ({ polygon, category: categories[i] })));
          let hits = 0, error = 0, support = layer.archivedSupport;
          for (const cell of layer.cells.values()) {
            if (cell.poses.length < settings.requiredViews) continue;
            support++;
            hits += cell.hits;
            error += cell.squaredResidual;
          }
          const rms = Math.sqrt(error / Math.max(1, hits));
          const areaScale = new THREE.Vector3().setFromMatrixColumn(layer.matrix, 0).length();
          layer.patches = [];
          for (const [index, { polygon, category }] of polygons.entries()) {
            const areaM2 = polygonArea(polygon) * areaScale;
            if (areaM2 < settings.minCells * cellSize ** 2) continue;
            const matrix = layer.matrix.clone();
            const rings = polygon.map(ring => ring.slice(0, -1).map(([x, y]) => new THREE.Vector3(x, y, 0).applyMatrix4(matrix)));
            layer.patches.push({
              id: 'depth-' + layer.id + '-' + index, matrix, polygon, category, areaM2,
              worldPolygon: rings[0], holes: rings.slice(1), layerSupportCells: support, layerRmsMeters: rms,
              label: '깊이 확정면', orientation: category === 'wall' ? 'vertical' : 'horizontal',
              locked: true, confidence: 1 - Math.min(1, rms / settings.maxResidual),
            });
          }
          layer.maskKey = maskKey;
          priorChanged = true;
        }
        layer.nativeKey = key;
        layer.dirty = false;
      }
      result.push(...layer.patches);
      visible.push(...layer.patches);
    }
    return result;
  }
}
