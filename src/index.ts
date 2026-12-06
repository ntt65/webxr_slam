import * as xb from 'xrblocks';
import { SlamMapperScene } from './SlamMapperScene.ts';

import { configureScanSession, scanOptions } from './slam/ScanOptions.ts';

function bindDomOverlayToInit(options: XRSessionInit | undefined, root: Element | null) {
  configureScanSession(options, root, scanOptions().depth);
}

function start() {
  const options = new xb.Options();

  // Enable WebXR SLAM features: plane-detection, mesh-detection, anchors, hit-test, dom-overlay
  // NOTE: Intentionally omit heavy depthMesh polling so Android Chrome stays cool and crash-free.
  options.fallbackToVR = false;
  options.enableSimulator = false;
  options.enablePlaneDetection();
  options.world.enableMeshDetection();
  options.enableReticles();

  options.world.enableAnchors();
  options.world.anchors.simulatorFallback = true;
  options.world.planes.showDebugVisualizations = false;
  options.world.meshes.showDebugVisualizations = false;

  // Core.ts automatically adds plane-detection, mesh-detection, anchors from options above;
  // explicitly add hit-test and dom-overlay without duplicates.
  const features = ['hit-test', 'dom-overlay'];
  if (scanOptions().depth) features.push('depth-sensing');
  for (const feature of features) {
    if (!options.webxrOptionalFeatures.includes(feature)) {
      options.webxrOptionalFeatures.push(feature);
    }
  }

  // CRITICAL: Attach domOverlay root onto xb.core.webXRSettings BEFORE xb.init(options)
  // so both navigator.xr.offerSession() and requestSession() grant dom-overlay on Android Chrome.
  const overlayRoot = document.getElementById('slam-dom-overlay-root');
  const coreWithSettings = xb.core as unknown as {
    webXRSettings?: XRSessionInit & { domOverlay?: { root: Element } };
  };
  if (coreWithSettings?.webXRSettings) {
    bindDomOverlayToInit(coreWithSettings.webXRSettings, overlayRoot);
  }

  options.setAppTitle('Spatial SLAM Mapper');
  options.setAppDescription(
    '실시간 WebXR plane-detection·mesh-detection SLAM 매핑, 평면 교선 모서리 추출 및 드리프트 자동 보정',
  );

  xb.add(new SlamMapperScene());
  void xb.init(options).then(() => {
    const wrapper =
      xb.core.xrButton?.domElement ?? document.getElementById('XRButtonWrapper');
    if (wrapper) {
      wrapper.style.display = 'none';
    }

    const sessionManager = xb.core.webXRSessionManager;
    if (sessionManager) {
      bindDomOverlayToInit(
        sessionManager.getSessionOptions() as
          | (XRSessionInit & { domOverlay?: { root: Element } })
          | undefined,
        overlayRoot,
      );
      sessionManager.addEventListener(xb.WebXRSessionEventType.READY, (ev) => {
        bindDomOverlayToInit(
          ev.sessionOptions as
            | (XRSessionInit & { domOverlay?: { root: Element } })
            | undefined,
          overlayRoot,
        );
      });
    }
  });
}

document.addEventListener('DOMContentLoaded', start);
