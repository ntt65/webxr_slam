import * as xb from 'xrblocks';
import { SlamMapperScene } from './SlamMapperScene.ts';

function bindDomOverlayToInit(
  sessionOptions: (XRSessionInit & { domOverlay?: { root: Element } }) | undefined,
  overlayRoot: Element | null,
) {
  if (!sessionOptions || !overlayRoot) return;
  const deduped = Array.from(new Set([...(sessionOptions.optionalFeatures ?? []), 'depth-sensing']));
  sessionOptions.depthSensing ??= {
    usagePreference: ['cpu-optimized'],
    dataFormatPreference: ['luminance-alpha', 'float32'],
  };
  if (!deduped.includes('dom-overlay')) {
    deduped.push('dom-overlay');
  }
  sessionOptions.optionalFeatures = deduped;
  sessionOptions.domOverlay = { root: overlayRoot };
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
  for (const feature of ['hit-test', 'dom-overlay']) {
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
  if (overlayRoot && coreWithSettings?.webXRSettings) {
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
    if (sessionManager && overlayRoot) {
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
