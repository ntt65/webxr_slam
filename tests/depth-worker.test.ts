import { describe, expect, it, vi } from 'vitest';
import * as THREE from 'three';
import { DepthWorkerClient } from '../src/slam/DepthWorkerClient.ts';
import { DepthFusionTask, unpackPatch, type FusionReply, type FusionRequest } from '../src/slam/DepthFusionTask.ts';
import { DepthSurfaceFusion, type DepthGrid } from '../src/slam/DepthSurfaceFusion.ts';

describe('depth worker', () => {
  it('sends one sample at a time, drains once, and ignores replies from a reset session', () => {
    const fake = () => ({
      postMessage: vi.fn(), terminate: vi.fn(),
      onmessage: undefined as undefined | ((e: { data: FusionReply }) => void),
    });
    const first = fake(), second = fake();
    const create = vi.fn().mockReturnValueOnce(first).mockReturnValueOnce(second);
    const client = new DepthWorkerClient(create);
    const apply = vi.fn(), fail = vi.fn();
    const send = () => client.submit([], 125, [], 1, false, apply, fail);
    expect(send()).toBe('queued');
    expect(send()).toBe('skipped');
    const result = { count: 2, workerMs: 1 };
    first.onmessage!({ data: result });
    expect(apply).not.toHaveBeenCalled();
    expect(client.drain()).toBe(true);
    expect(client.drain()).toBe(false);
    expect(apply).toHaveBeenCalledTimes(1);
    send();
    expect(first.postMessage.mock.lastCall![0].native).toBeUndefined();
    const late = first.onmessage!;
    client.reset();
    expect(first.terminate).toHaveBeenCalledOnce();
    send();
    late({ data: result });
    expect(client.drain()).toBe(false);
    second.onmessage!({ data: result });
    client.drain();
    expect(apply).toHaveBeenCalledTimes(2);
  });

  it('reconstructs the same wall as synchronous fusion and encodes replayable grid values', () => {
    const task = new DepthFusionTask(), sync = new DepthSurfaceFusion();
    const camera = new THREE.PerspectiveCamera(45, 1, 0.1, 20);
    let reply: FusionReply | undefined;
    for (const [i, x] of [0, 0.16, 0.32].entries()) {
      const grid: DepthGrid = { width: 48, height: 48, projection: camera.projectionMatrix.toArray(),
        view: new THREE.Matrix4().makeTranslation(x, 0, 0).toArray(), map: new THREE.Matrix4().toArray(),
        millimeters: Array(48 * 48).fill(3000) };
      sync.ingest(grid);
      const input: FusionRequest = { grids: [{ ...grid, millimeters: Uint16Array.from(grid.millimeters) }],
        timeMs: i * 300, nativeVersion: 0, recordGrids: true };
      reply = task.run(input);
      expect(JSON.parse(reply.gridsJson!)).toEqual([grid]);
    }
    const patches = sync.patches([], 0);
    expect(patches.length).toBeGreaterThan(0);
    expect(reply!.geometry!.changed.map(unpackPatch)).toEqual(patches);
    const unchanged = task.run({ grids: [], timeMs: 900, recordGrids: false, nativeVersion: 0 });
    expect(unchanged.geometry!.changed).toEqual([]);
    expect(unchanged.gridsJson).toBeUndefined();
  });
});
