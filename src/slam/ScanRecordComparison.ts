import { ProgressiveSlamMapper, type WebXRPlaneLike } from './ProgressiveSlamMapper.ts';
import type { ScanRecordReplay } from './ScanRecordReplay.ts';

export async function compareScanRecord(replay: ScanRecordReplay, signal: AbortSignal) {
  const mapper = new ProgressiveSlamMapper();
  const reference = {} as XRReferenceSpace;
  const handles = new Map<number, WebXRPlaneLike>();
  const poses = new Map<XRSpace, number[]>();
  const results: Array<{ planeCount: number; areaM2: number }> = [];
  let epoch = -1;
  mapper.matrixAutoUpdate = false;
  try {
    for (const [index, frame] of replay.frames.entries()) {
      signal.throwIfAborted();
      if (frame.epoch !== epoch) {
        mapper.resetMap();
        handles.clear();
        epoch = frame.epoch;
      }
      mapper.matrix.fromArray(frame.mapTransform);
      if (frame.checkpointPlanes) mapper.restoreCheckpointPlanes(frame.checkpointPlanes);
      mapper.setMapLocked(frame.mapLocked);
      const planes = new Set<WebXRPlaneLike>();
      poses.clear();
      for (const plane of frame.planes) {
        let handle = handles.get(plane.id);
        if (!handle) {
          handle = { planeSpace: {} as XRSpace, polygon: [] };
          handles.set(plane.id, handle);
        }
        if (handle.lastChangedTime !== plane.revision) {
          handle.polygon = plane.polygon.map(([x, y, z]) => ({ x, y, z }));
          handle.lastChangedTime = plane.revision;
        }
        handle.orientation = plane.orientation ?? undefined;
        handle.semanticLabel = plane.label ?? undefined;
        planes.add(handle);
        if (plane.pose) poses.set(handle.planeSpace, plane.pose);
      }
      mapper.ingestObservations({
        detectedPlanes: frame.planeApiAvailable ? planes : undefined,
        getPose(space) {
          const matrix = poses.get(space);
          return matrix ? { transform: { matrix } } : null;
        },
      }, reference);
      const stats = mapper.getAggregateStats();
      results.push({ planeCount: stats.planeCount, areaM2: stats.totalAreaM2 });
      if (index % 20 === 19) await new Promise<void>(resolve => setTimeout(resolve, 0));
    }
    return results;
  } finally {
    mapper.dispose();
  }
}
