import { DepthFusionTask, type FusionRequest } from './DepthFusionTask.ts';

const task = new DepthFusionTask();
self.onmessage = (event: MessageEvent<FusionRequest>) => {
  self.postMessage(task.run(event.data));
};
