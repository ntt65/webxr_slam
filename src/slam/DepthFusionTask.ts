import * as THREE from 'three';
import type { SlamPlaneSnapshot } from '../types.ts';
import { DepthSurfaceFusion, type DepthGrid, type DepthPatch } from './DepthSurfaceFusion.ts';

type PackedPlane = Omit<SlamPlaneSnapshot, 'holes' | 'worldPolygon'> & {
  worldPolygon: number[][];
  holes?: number[][][];
};

export interface FusionRequest {
  grids: (Omit<DepthGrid, 'millimeters'> & { millimeters: Uint16Array })[];
  timeMs: number;
  nativeVersion: number;
  recordGrids: boolean;
  native?: PackedPlane[];
}

type PackedPatch = Omit<DepthPatch, 'matrix' | 'holes' | 'worldPolygon'> & { matrix: number[] };
export interface FusionReply {
  count: number;
  workerMs: number;
  gridsJson?: string;
  geometry?: { ids: string[]; changed: PackedPatch[] };
}

export function packNative(planes: readonly SlamPlaneSnapshot[]): PackedPlane[] {
  return planes.map(p => ({
    ...p, worldPolygon: p.worldPolygon.map(v => v.toArray()),
    holes: p.holes?.map(ring => ring.map(v => v.toArray())),
  }));
}

export function unpackPatch(p: PackedPatch): DepthPatch {
  const matrix = new THREE.Matrix4().fromArray(p.matrix);
  const rings = p.polygon.map(ring => ring.slice(0, -1).map(([x, y]) => new THREE.Vector3(x, y, 0).applyMatrix4(matrix)));
  return { ...p, matrix, worldPolygon: rings[0], holes: rings.slice(1) };
}

// Each live session owns one task. Keep the map and unchanged geometry on its worker.
export class DepthFusionTask {
  private readonly fusion = new DepthSurfaceFusion();
  private native: SlamPlaneSnapshot[] = [];
  private previous = new Map<string, DepthPatch>();
  private lastUpdate = -Infinity;

  run(input: FusionRequest): FusionReply {
    const start = performance.now();
    if (input.native) {
      this.native = input.native.map(p => ({
        ...p, worldPolygon: p.worldPolygon.map(v => new THREE.Vector3().fromArray(v)),
        holes: p.holes?.map(ring => ring.map(v => new THREE.Vector3().fromArray(v))),
      }));
    }
    for (const grid of input.grids) this.fusion.ingest(grid);
    const reply: FusionReply = { count: this.fusion.count, workerMs: 0 };
    if (input.timeMs - this.lastUpdate >= 250) {
      this.lastUpdate = input.timeMs;
      const patches = this.fusion.patches(this.native, input.nativeVersion);
      const changed: PackedPatch[] = [];
      for (const p of patches) {
        if (this.previous.get(p.id) === p) continue;
        const { matrix, worldPolygon, holes, ...rest } = p;
        changed.push({ ...rest, matrix: matrix.toArray() });
      }
      reply.geometry = { ids: patches.map(p => p.id), changed };
      this.previous = new Map(patches.map(p => [p.id, p]));
    }
    if (input.recordGrids) {
      reply.gridsJson = JSON.stringify(input.grids.map(grid => ({ ...grid, millimeters: Array.from(grid.millimeters) })));
    }
    reply.workerMs = performance.now() - start;
    return reply;
  }
}
