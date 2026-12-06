import * as THREE from 'three';
import { expect, it, vi } from 'vitest';
import { alignCheckpoint, validCheckpointPlanes } from '../src/slam/ScanSessionCheckpoint.ts';
import { SurfaceObservationMapper } from '../src/slam/SurfaceObservationMapper.ts';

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
