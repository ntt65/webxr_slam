import * as THREE from 'three';
import type { DepthGrid } from './DepthSurfaceFusion.ts';

export interface SurfaceSample {
  timeMs: number;
  grids: DepthGrid[];
  hits: number[];
  depthError?: string;
}

export class SurfaceObservationMapper {
  private session?: XRSession;
  private sources: XRHitTestSource[] = [];
  private lastSample = -Infinity;
  private retryDepthAt = 0;
  private phase = 0;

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
    this.retryDepthAt = 0;
  }

  sample(frame: XRFrame, space: XRReferenceSpace, map: THREE.Matrix4): SurfaceSample | undefined {
    const timeMs = performance.now();
    if (frame.session !== this.session || !this.session || timeMs - this.lastSample < 125) return;
    this.lastSample = timeMs;
    const viewer = frame.getViewerPose(space);
    if (!viewer || viewer.emulatedPosition) return;
    const sampleOffset: [number, number] = [this.phase % 2 ? 0.75 : 0.25, this.phase >= 2 ? 0.75 : 0.25];
    this.phase = (this.phase + 1) % 4;
    const sample: SurfaceSample = { timeMs, grids: [], hits: [] };
    if (timeMs >= this.retryDepthAt && typeof frame.getDepthInformation === 'function') {
      try {
        for (const view of viewer.views) {
          const depth = frame.getDepthInformation(view);
          if (!depth) continue;
          const projection = Array.from(view.projectionMatrix);
          // Estimate spacing for the farther visible surfaces, within the CPU sample budget.
          const probes = [[0.25, 0.25], [0.75, 0.25], [0.5, 0.5], [0.25, 0.75], [0.75, 0.75]]
            .map(([u, v]) => depth.getDepthInMeters(u, v)).filter(d => d >= 0.25 && d <= 8).sort((a, b) => a - b);
          const range = Math.max(3, probes[Math.floor(probes.length * 0.75)] ?? 3);
          const axisSize = (scale: number, pixels: number) => Math.max(2, Math.min(64, pixels,
            Math.ceil(2 * range / (Math.abs(scale) * 0.08))));
          const width = axisSize(projection[0], depth.width);
          const height = axisSize(projection[5], depth.height);
          const millimeters: number[] = [];
          let valid = false;
          for (let y = 0; y < height; y++) {
            for (let x = 0; x < width; x++) {
              const meters = depth.getDepthInMeters((x + sampleOffset[0]) / width, (y + sampleOffset[1]) / height);
              const mm = meters >= 0.25 && meters <= 8 ? Math.round(meters * 1000) : 0;
              millimeters.push(mm);
              valid ||= mm > 0;
            }
          }
          if (valid) sample.grids.push({ width, height, sampleOffset, projection, view: Array.from(view.transform.matrix), map: map.toArray(), millimeters });
        }
      } catch (error) {
        this.retryDepthAt = timeMs + 1000;
        sample.depthError = error instanceof Error ? error.name : 'depth-read-error';
      }
    }
    if (!sample.grids.length) {
      const inverse = map.clone().invert();
      for (const source of this.sources) {
        try {
          const hit = frame.getHitTestResults(source)[0]?.getPose(space)?.transform.position;
          if (!hit) continue;
          const point = new THREE.Vector3(hit.x, hit.y, hit.z).applyMatrix4(inverse);
          sample.hits.push(Math.round(point.x * 1000), Math.round(point.y * 1000), Math.round(point.z * 1000));
        } catch { /* Session teardown can invalidate the source. */ }
      }
    }
    return sample;
  }

  reset() {
    this.lastSample = -Infinity;
    this.retryDepthAt = 0;
    this.phase = 0;
  }

  dispose() { this.detach(); }
}
