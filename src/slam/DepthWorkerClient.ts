import type { SlamPlaneSnapshot } from '../types.ts';
import type { DepthGrid } from './DepthSurfaceFusion.ts';
import { packNative, type FusionReply, type FusionRequest } from './DepthFusionTask.ts';

export class DepthWorkerClient {
  private worker?: Worker;
  private consume?: (reply: FusionReply) => void;
  private reply?: FusionReply;
  private nativeVersion = -1;
  private unavailable = false;
  private failed = false;

  constructor(private readonly createWorker = () => new Worker(new URL('./depth-fusion.worker.ts', import.meta.url), { type: 'module' })) {}

  get ready() { return !this.consume && !this.failed; }

  // Apply results only inside an active, unlocked XR update.
  drain() {
    if (!this.reply) return false;
    const reply = this.reply;
    const consume = this.consume;
    this.reply = undefined;
    this.consume = undefined;
    consume?.(reply);
    return true;
  }

  submit(grids: readonly DepthGrid[], timeMs: number, planes: SlamPlaneSnapshot[], version: number, recordGrids: boolean,
    consume: (reply: FusionReply) => void, onError: () => void): 'queued' | 'unavailable' | 'skipped' {
    if (!this.ready) return 'skipped';
    if (this.unavailable) return 'unavailable';
    if (!this.worker) {
      try { this.worker = this.createWorker(); }
      catch { this.unavailable = true; return 'unavailable'; }
    }
    const worker = this.worker;
    this.consume = consume;
    worker.onmessage = (event: MessageEvent<FusionReply>) => {
      if (this.worker === worker) this.reply = event.data;
    };
    const fail = () => {
      if (this.worker !== worker) return;
      this.reset();
      this.failed = true;
      onError();
    };
    worker.onerror = fail;
    worker.onmessageerror = fail;
    try {
      const packed = grids.map(g => ({ ...g, millimeters: Uint16Array.from(g.millimeters) }));
      const request: FusionRequest = { grids: packed, timeMs, nativeVersion: version, recordGrids };
      if (this.nativeVersion !== version) request.native = packNative(planes);
      worker.postMessage(request, packed.map(g => g.millimeters.buffer));
      this.nativeVersion = version;
    } catch {
      fail();
      return 'skipped';
    }
    return 'queued';
  }

  reset() {
    this.worker?.terminate();
    this.worker = undefined;
    this.consume = undefined;
    this.reply = undefined;
    this.nativeVersion = -1;
    this.failed = false;
  }
}
