import * as THREE from 'three';
import { expect, it, vi } from 'vitest';
import { DepthSurfaceFusion, fusionSettings, nativeAreas, type DepthGrid } from '../src/slam/DepthSurfaceFusion.ts';
import { connectedOutlines } from '../src/slam/ConnectedPlaneOutlines.ts';
import { ProgressiveSlamMapper } from '../src/slam/ProgressiveSlamMapper.ts';
import { PlaneIntersectionEdgeExtractor } from '../src/slam/PlaneIntersectionEdgeExtractor.ts';
import { compareScanRecord } from '../src/slam/ScanRecordComparison.ts';
import { ScanRecordReplay } from '../src/slam/ScanRecordReplay.ts';
import type { SlamPlaneSnapshot } from '../src/types.ts';

vi.mock('xrblocks', () => ({}));

const camera = new THREE.PerspectiveCamera(45, 1, 0.1, 20);
const identity = new THREE.Matrix4().toArray();

function wallGrid(cameraX: number, opening = false, z = 3): DepthGrid {
  const width = 56, height = 56;
  const projection = camera.projectionMatrix.toArray();
  const millimeters = Array.from({ length: width * height }, (_, i) => {
    const x = cameraX + (2 * (i % width + 0.5) / width - 1) * z / projection[0];
    const y = (1 - 2 * (Math.floor(i / width) + 0.5) / height) * z / projection[5];
    return opening && Math.abs(x) < 0.28 && Math.abs(y) < 0.5 ? 0 : z * 1000;
  });
  return { width, height, projection, view: new THREE.Matrix4().makeTranslation(cameraX, 0, 0).toArray(), map: identity, millimeters };
}

function wall(xMin: number, xMax: number): SlamPlaneSnapshot {
  return { id: 'native', category: 'wall', orientation: 'vertical', label: 'wall', locked: true, confidence: 1, areaM2: 4 * (xMax - xMin),
    worldPolygon: [[xMin, -2], [xMax, -2], [xMax, 2], [xMin, 2]].map(([x, y]) => new THREE.Vector3(x, y, -3)) };
}

it('joins touching observations while retaining a window, a gap and a parallel wall', () => {
  const frame = wall(0, 1);
  frame.holes = [[[0.2, -1], [0.8, -1], [0.8, 1], [0.2, 1]].map(([x, y]) => new THREE.Vector3(x, y, -3))];
  const next = { ...wall(1, 2), id: 'depth-extension' };
  const other = wall(0, 2);
  other.worldPolygon.forEach(p => { p.z -= 0.2; });
  const groups = connectedOutlines([frame, next, wall(2.1, 3), other]);
  expect(groups).toHaveLength(1);
  expect(groups[0].members).toHaveLength(2);
  expect(groups[0].outlines[0].holes).toHaveLength(1);
  expect(groups[0].outlines[0].areaM2).toBeCloseTo(6.8);
});

it('discounts the locally coplanar portion of a tilted native wall', () => {
  const fusion = new DepthSurfaceFusion();
  for (const x of [0, 0.16, 0.32]) fusion.ingest(wallGrid(x));
  const original = fusion.patches([], 0).reduce((sum, p) => sum + p.areaM2, 0);
  const tilted = wall(-2, 2);
  for (const p of tilted.worldPolygon) p.z += 0.08 * p.x;
  const remaining = fusion.patches([tilted], 1).reduce((sum, p) => sum + p.areaM2, 0);
  expect(remaining).toBeGreaterThan(0);
  expect(remaining).toBeLessThan(original);
});

it('requires translation, retains the opening and discounts native overlap', () => {
  const fusion = new DepthSurfaceFusion();
  const grid = wallGrid(0, true);
  for (let i = 0; i < 5; i++) fusion.ingest(grid);
  expect(fusion.patches([], 0)).toHaveLength(0);
  fusion.ingest(wallGrid(0.16, true));
  fusion.ingest(wallGrid(0.32, true));
  const original = fusion.patches([], 0);
  expect(original.some(p => p.holes?.length)).toBe(true);
  expect(original.every(p => p.category === 'wall' && p.worldPolygon.every(v => Math.abs(v.z + 3) < 0.001))).toBe(true);
  const area = original.reduce((sum, p) => sum + p.areaM2, 0);
  expect(area).toBeGreaterThan(1);
  fusion.ingest(grid);
  expect(fusion.patches([], 0).reduce((sum, p) => sum + p.areaM2, 0)).toBeCloseTo(area);
  expect(fusion.patches([wall(-3, 3)], 1)).toHaveLength(0);
  expect(nativeAreas([wall(-1, 1), wall(0, 2)]).wall).toBeCloseTo(12);
  fusion.reset();
  expect(fusion.patches([], 2)).toHaveLength(0);
});

it('keeps floor and wall support separate and continues collecting after the cell budget fills', () => {
  const fusion = new DepthSurfaceFusion();
  for (let section = 0; section < 38; section++) {
    fusion.ingest(wallGrid(section * 4));
    expect(fusion.count).toBeLessThanOrEqual(fusionSettings.maxCells);
  }
  for (const x of [152, 152.16, 152.32]) {
    fusion.ingest(wallGrid(x));
    const floor = wallGrid(x);
    floor.view = new THREE.Matrix4().makeRotationX(-Math.PI / 2).setPosition(x, 1.5, 0).toArray();
    fusion.ingest(floor);
  }
  const patches = fusion.patches([], 0);
  expect(patches.some(p => p.category === 'wall' && p.worldPolygon[0].x > 145)).toBe(true);
  expect(patches.some(p => p.orientation === 'horizontal' && p.worldPolygon.every(v => Math.abs(v.y + 1.5) < 0.001))).toBe(true);
});

it('classifies unlabelled native surfaces from their pose and pauses depth ingestion while locked', () => {
  const mapper = new ProgressiveSlamMapper();
  try {
    const polygon = [{ x: 0, y: 0, z: 0 }, { x: 1, y: 0, z: 0 }, { x: 1, y: 0, z: 1 }];
    const floor = { planeSpace: {} as XRSpace, polygon, lastChangedTime: 1 };
    const vertical = { ...floor, planeSpace: {} as XRSpace };
    const rotation = new THREE.Matrix4().makeRotationX(Math.PI / 2).toArray();
    mapper.ingestObservations({ detectedPlanes: new Set([floor, vertical]), getPose: space => ({
      transform: { matrix: space === floor.planeSpace ? identity : rotation },
    }) }, {} as XRReferenceSpace);
    expect(mapper.getPlaneSnapshots().map(p => p.orientation)).toEqual(['horizontal', 'vertical']);
    mapper.setMapLocked(true);
    mapper.updateDepth([wallGrid(0)], 0);
    expect(mapper.depthFusion.count).toBe(0);
  } finally { mapper.dispose(); }
});

it('selects a fused wall and clips its floor intersection around an opening', () => {
  const mapper = new ProgressiveSlamMapper();
  const edges = new PlaneIntersectionEdgeExtractor();
  const floor = {
    planeSpace: {} as XRSpace, orientation: 'horizontal', semanticLabel: 'floor', lastChangedTime: 1,
    polygon: [[-2, -4], [2, -4], [2, 0], [-2, 0]].map(([x, z]) => ({ x, y: 0, z })),
  };
  const rayDirection = new THREE.Vector3(0, 0, -1);
  try {
    mapper.ingestObservations({
      detectedPlanes: new Set([floor]),
      getPose: () => ({ transform: { matrix: identity } }),
    }, {} as XRReferenceSpace);
    for (const [index, x] of [0, 0.16, 0.32].entries()) {
      mapper.updateDepth([wallGrid(x, true)], index * 300);
    }
    const hit = mapper.raycastMappedFromRay(new THREE.Vector3(0.8, 0, 0), rayDirection);
    expect(hit?.planeId).toMatch(/^depth-/);
    expect(hit?.category).toBe('wall');
    expect(Math.abs(hit!.normal.z)).toBeCloseTo(1);
    expect(mapper.raycastMappedFromRay(new THREE.Vector3(0, 0, 0), rayDirection)).toBeNull();

    const view = new THREE.PerspectiveCamera(45, 1, 0.1, 20);
    view.position.x = 0.8;
    view.updateMatrixWorld();
    expect(mapper.raycastMappedFromNDC(0, 0, view)?.planeId).toBe(hit?.planeId);
    const version = mapper.getTopologyVersion();
    edges.syncFromPlanes(mapper.getStructuralPlaneInputs(), version);
    const segments = edges.getEdgeSegments2D();
    expect(segments.some(edge => edge.x1 < 0 && edge.x2 < 0)).toBe(true);
    expect(segments.some(edge => edge.x1 > 0 && edge.x2 > 0)).toBe(true);
    expect(segments.every(edge => edge.x1 * edge.x2 > 0)).toBe(true);

    mapper.clearDepth();
    expect(mapper.getTopologyVersion()).toBeGreaterThan(version);
    edges.syncFromPlanes(mapper.getStructuralPlaneInputs(), mapper.getTopologyVersion());
    expect(edges.getEdgeSegments2D()).toHaveLength(0);
    expect(mapper.raycastMappedFromRay(new THREE.Vector3(0.8, 0, 0), rayDirection)).toBeNull();
    expect(mapper.raycastMappedFromRay(new THREE.Vector3(0, 1, -2), new THREE.Vector3(0, -1, 0))?.category).toBe('floor');
  } finally {
    edges.dispose();
    mapper.dispose();
  }
});

it('replays precisely the depth grids consumed live and marks the summary-only tail', async () => {
  const mapper = new ProgressiveSlamMapper();
  try {
    const entries: object[] = [];
    const frame = (elapsedMs: number) => ({
      type: 'frame', elapsedMs, raw: { planes: [], meshes: [], viewerPose: identity, planeApiAvailable: false },
      mapped: { mapTransform: identity, cameraPosition: [0, 0, 0], planeCount: 0, areaM2: 0, pathDistanceM: 0 },
    });
    for (const [i, x] of [0, 0.16, 0.32].entries()) {
      const timeMs = i * 300, grid = wallGrid(x);
      mapper.updateDepth([grid], timeMs);
      entries.push({ type: 'event', name: 'depth-input', elapsedMs: timeMs, detail: { timeMs, grids: [grid], native: [] } }, frame(timeMs));
    }
    entries.push({ type: 'event', name: 'depth-input-end', elapsedMs: 800 }, frame(900));
    const replay = new ScanRecordReplay(JSON.stringify({ schemaVersion: 2,
      coordinateConvention: { unit: 'meter', matrixOrder: 'column-major', nativeSpace: 'xr-reference', mappedSpace: 'MapRoot' },
      summary: { id: 'test', startedAt: new Date(0).toISOString(), mode: 'webxr' }, chunks: [{ sequence: 0, entries }] }));
    const results = await compareScanRecord(replay, new AbortController().signal);
    expect(results[2].areaM2).toBeGreaterThan(1);
    expect(results[2].areaM2).toBeCloseTo(mapper.getAggregateStats().totalAreaM2);
    expect(results[3].summaryOnly).toBe(true);
  } finally { mapper.dispose(); }
});
