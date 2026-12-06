import * as THREE from 'three';
import { expect, it } from 'vitest';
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

it('triangulates depth samples without connecting foreground to background', async () => {
  const mapper = new SurfaceObservationMapper();
  const session = {} as XRSession;
  await mapper.attachSession(session);
  const identity = new THREE.Matrix4();
  const camera = new THREE.PerspectiveCamera(60, 1, 0.1, 20);
  const frame = {
    session,
    getViewerPose: () => ({ views: [{ transform: { matrix: identity.elements }, projectionMatrix: camera.projectionMatrix.elements }] }),
    getDepthInformation: () => ({ getDepthInMeters: (u: number) => u < 0.5 ? 1 : 2 }),
  } as unknown as XRFrame;
  try {
    mapper.sample(frame, {} as XRReferenceSpace, identity);
    expect(mapper.count).toBeGreaterThan(0);
    expect(mapper.triangleCount).toBe(308);
    mapper.reset();
    expect(mapper.triangleCount).toBe(0);
  } finally {
    mapper.dispose();
  }
});
