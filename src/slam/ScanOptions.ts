export interface ScanOptions {
  depth: boolean;
  recording: boolean;
}

const key = 'slam.scan-options.v1';
let saved: ScanOptions | undefined;
export function scanOptions(): ScanOptions {
  if (!saved) {
    let value: Partial<ScanOptions> | null = null;
    try { value = JSON.parse(localStorage.getItem(key) ?? 'null'); } catch { /* Storage may be unavailable. */ }
    saved = { depth: value?.depth === true, recording: value?.recording === true };
  }
  return { ...saved };
}

export function saveScanOptions(value: ScanOptions) {
  saved = { ...value };
  try { localStorage.setItem(key, JSON.stringify(saved)); } catch { /* Keep the in-memory preference. */ }
}

export function configureScanSession(options: XRSessionInit | undefined, root: Element | null, depth: boolean) {
  if (!options) return;
  const features = new Set(options.optionalFeatures);
  if (depth) {
    features.add('depth-sensing');
    options.depthSensing = { usagePreference: ['cpu-optimized'], dataFormatPreference: ['luminance-alpha', 'float32'] };
  } else {
    features.delete('depth-sensing');
    delete options.depthSensing;
  }
  if (root) {
    features.add('dom-overlay');
    options.domOverlay = { root };
  }
  options.optionalFeatures = [...features];
}

declare const __SCAN_BUILD_ID__: string;
export function scanBuildId() {
  return document.querySelector<HTMLMetaElement>('meta[name="app-build-id"]')?.content ??
    (typeof __SCAN_BUILD_ID__ === 'string' ? __SCAN_BUILD_ID__ : null);
}
