import * as THREE from 'three';
import { expect, it, vi } from 'vitest';
import { alignCheckpoint, validCheckpointPlanes } from '../src/slam/ScanSessionCheckpoint.ts';
import { SurfaceObservationMapper } from '../src/slam/SurfaceObservationMapper.ts';
import { DriftRelocalizer, type PlaneAlignmentObservation } from '../src/slam/DriftRelocalizer.ts';
import { ProgressiveSlamMapper } from '../src/slam/ProgressiveSlamMapper.ts';

const xr = vi.hoisted(() => ({
  create: vi.fn(),
  getPose: vi.fn(),
  remove: vi.fn(),
  getReferenceSpace: vi.fn(),
}));
vi.mock('xrblocks', () => ({
  world: { anchors: { capability: 'session-only', create: xr.create, getPose: xr.getPose, delete: xr.remove } },
  core: { renderer: { xr: { getReferenceSpace: xr.getReferenceSpace } } },
}));

it('repositions a saved map from the restored anchor pose', () => {
  const originalAnchor = new THREE.Matrix4().makeTranslation(2, 0, 0);
  const originalMap = new THREE.Matrix4().makeTranslation(3, 0, 0);
  const anchorToMap = originalAnchor.clone().invert().multiply(originalMap);
  const restoredAnchor = new THREE.Matrix4().makeRotationY(Math.PI / 2).setPosition(8, 0, 4);
  const result = new THREE.Vector3().setFromMatrixPosition(alignCheckpoint(restoredAnchor.elements, anchorToMap.elements));
  expect(result.toArray()).toEqual([8, 0, 3]);
  expect(validCheckpointPlanes([{ matrix: originalMap.elements, category: 'wall', orientation: 'vertical', label: '벽', hull: [null, null, null] }])).toBe(false);
});

it('keeps depth grid neighbours and resumes after a transient CPU depth error', async () => {
  const mapper = new SurfaceObservationMapper();
  const session = {} as XRSession;
  await mapper.attachSession(session);
  const identity = new THREE.Matrix4();
  const camera = new THREE.PerspectiveCamera(60, 1, 0.1, 20);
  let time = 100;
  const clock = vi.spyOn(performance, 'now').mockImplementation(() => time);
  const depth = { width: 32, height: 24, getDepthInMeters: (u: number) => u < 0.5 ? 1 : 2 };
  const read = vi.fn().mockImplementationOnce(() => { throw new Error('depth unavailable'); }).mockReturnValue(depth);
  const frame = {
    session,
    getViewerPose: () => ({ views: [{ transform: { matrix: identity.elements }, projectionMatrix: camera.projectionMatrix.elements }] }),
    getDepthInformation: read,
  } as unknown as XRFrame;
  try {
    expect(mapper.sample(frame, {} as XRReferenceSpace, identity)?.depthError).toBe('Error');
    time += 200;
    expect(mapper.sample(frame, {} as XRReferenceSpace, identity)?.grids).toEqual([]);
    time += 1000;
    const grid = mapper.sample(frame, {} as XRReferenceSpace, identity)!.grids[0];
    expect(grid.millimeters).toHaveLength(grid.width * grid.height);
    expect(grid.millimeters[0]).toBe(1000);
    expect(grid.millimeters[grid.width - 1]).toBe(2000);
  } finally {
    clock.mockRestore();
    mapper.dispose();
  }
});

it.each(['resolve', 'reject'])('keeps session B hit testing after an obsolete request completes with %s', async outcome => {
  const mapper = new ProgressiveSlamMapper();
  const space = {} as XRReferenceSpace;
  const oldSource = { cancel: vi.fn() };
  const newSource = { cancel: vi.fn() };
  const late = Promise.withResolvers<typeof oldSource>();
  const session = (requestHitTestSource: () => Promise<typeof oldSource>) => ({
    requestReferenceSpace: async () => space, requestHitTestSource,
  }) as unknown as XRSession;
  const oldRequest = vi.fn(() => late.promise);
  const a = session(oldRequest);
  const b = session(async () => newSource);
  xr.getReferenceSpace.mockReturnValue(space);
  try {
    const openingA = mapper.attachXRSession(a);
    await Promise.resolve();
    expect(oldRequest).toHaveBeenCalledOnce();
    await mapper.attachXRSession(b);
    if (outcome === 'resolve') late.resolve(oldSource);
    else late.reject(new Error('stale session'));
    await openingA;

    const hit = { transform: { position: { x: 0, y: 0, z: -1 }, orientation: { x: 0, y: 0, z: 0, w: 1 } } };
    const results = vi.fn().mockReturnValueOnce([{ getPose: () => hit }])
      .mockImplementationOnce(() => { throw new DOMException('inactive source', 'InvalidStateError'); });
    const frame = { session: b, getViewerPose: () => null, getHitTestResults: results } as unknown as XRFrame;
    const camera = new THREE.PerspectiveCamera();
    mapper.updateSlam(camera, true, false, frame);
    expect(results).toHaveBeenCalledWith(newSource);
    expect(mapper.getCurrentHoverHit()?.planeId).toBe('xr_hittest');
    expect(() => mapper.updateSlam(camera, true, false, frame)).not.toThrow();
    expect(mapper.getCurrentHoverHit()).toBeNull();
    expect(oldSource.cancel).toHaveBeenCalledTimes(outcome === 'resolve' ? 1 : 0);
    expect(newSource.cancel).not.toHaveBeenCalled();
  } finally { mapper.dispose(); }
});

it('creates the origin anchor in the restored XR space and only applies observed corrections', async () => {
  const root = new THREE.Group();
  const changes = vi.fn();
  const relocalizer = new DriftRelocalizer(root, changes);
  const camera = new THREE.PerspectiveCamera();
  const map = new THREE.Matrix4().makeRotationY(Math.PI / 2).setPosition(2, 0, 0);
  const mapPoint = new THREE.Vector3(1, 0, 0);
  vi.stubGlobal('XRRigidTransform', class {
    constructor(public position: DOMPointInit, public orientation: DOMPointInit) {}
  });
  xr.create.mockResolvedValue({ id: 'origin' });
  try {
    relocalizer.alignMap(map);
    await relocalizer.ensureOriginAnchor(mapPoint, camera, 0);
    const pose = xr.create.mock.lastCall?.[0] as XRRigidTransform;
    const anchorPosition = new THREE.Vector3().copy(mapPoint).applyMatrix4(map);
    expect(pose.position.x).toBeCloseTo(anchorPosition.x);
    expect(pose.position.z).toBeCloseTo(anchorPosition.z);

    const stationary = new THREE.Matrix4().makeTranslation(anchorPosition.x, anchorPosition.y, anchorPosition.z);
    xr.getPose.mockReturnValue({ transform: { matrix: stationary.elements } });
    relocalizer.update(0.1, camera, true, 0);
    for (const [index, value] of map.elements.entries()) expect(root.matrix.elements[index]).toBeCloseTo(value, 5);
    expect(changes).not.toHaveBeenCalled();

    const drift = new THREE.Matrix4().makeRotationY(0.1).setPosition(0.15, 0, 0);
    xr.getPose.mockReturnValue({ transform: { matrix: drift.clone().multiply(stationary).elements } });
    relocalizer.update(0.1, camera, true, 0);
    const duringCorrection = root.matrix.clone();
    xr.getPose.mockReturnValueOnce(null);
    relocalizer.update(0.1, camera, true, 0);
    expect(root.matrix.equals(duringCorrection)).toBe(true);
    for (let i = 0; i < 35; i++) relocalizer.update(0.1, camera, true, 0);
    for (const [index, value] of drift.multiply(map).elements.entries()) expect(root.matrix.elements[index]).toBeCloseTo(value, 5);
    expect(changes).toHaveBeenCalledOnce();
  } finally {
    relocalizer.dispose();
    vi.unstubAllGlobals();
  }
});

it.each([false, true])('counts a revisit correction only when an observed corner moved (%s)', displaced => {
  const root = new THREE.Group();
  const corrections = vi.fn();
  const revisits = vi.fn();
  const relocalizer = new DriftRelocalizer(root, corrections, revisits);
  const camera = new THREE.PerspectiveCamera();
  const corner = new THREE.Matrix4().makeRotationY(displaced ? 0.08 : 0).setPosition(displaced ? 0.20 : 0, 0, 0);
  const cornerNormals: [PlaneAlignmentObservation['category'], THREE.Vector3][] = [
    ['floor', new THREE.Vector3(0, 1, 0)],
    ['wall', new THREE.Vector3(1, 0, 0)],
    ['wall', new THREE.Vector3(0, 0, 1)],
  ];
  const observations: PlaneAlignmentObservation[] = cornerNormals.map(([category, normal]) => ({
    category,
    mapPoint: new THREE.Vector3(),
    mapNormal: normal,
    xrPoint: new THREE.Vector3().applyMatrix4(corner),
    xrNormal: normal.clone().transformDirection(corner),
  }));
  try {
    relocalizer.registerLandmark('corner', new THREE.Vector3(), 0);
    relocalizer.update(0.1, camera, true, 0, () => observations);
    camera.position.x = 2;
    for (let i = 0; i < 50; i++) relocalizer.update(0.1, camera, true, 2, () => observations);
    camera.position.x = 0;
    relocalizer.update(0.1, camera, true, 4, () => observations);
    expect(revisits).toHaveBeenCalledExactlyOnceWith('corner');
    expect(corrections).toHaveBeenCalledTimes(displaced ? 1 : 0);
    if (displaced) {
      const event = corrections.mock.lastCall?.[0];
      expect(event.remainingErrorMeters).toBeLessThan(event.lastErrorMeters);
      expect(event.remainingErrorDeg).toBeLessThan(event.lastErrorDeg);
    }
  } finally { relocalizer.dispose(); }
});
