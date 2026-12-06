import { afterEach, describe, expect, it, vi } from 'vitest';
import { formatFirst, ScanMeasurements } from '../src/slam/ScanMeasurements.ts';
import { configureScanSession } from '../src/slam/ScanOptions.ts';

afterEach(() => vi.unstubAllGlobals());

describe('scan conditions', () => {
  it('starts with both options off and restores independent choices on reload', async () => {
    const values = new Map<string, string>();
    vi.stubGlobal('localStorage', {
      getItem: (key: string) => values.get(key) ?? null,
      setItem: (key: string, value: string) => values.set(key, value),
    });
    vi.resetModules();
    let prefs = await import('../src/slam/ScanOptions.ts');
    expect(prefs.scanOptions()).toEqual({ depth: false, recording: false });
    for (const depth of [false, true]) {
      for (const recording of [false, true]) {
        prefs.saveScanOptions({ depth, recording });
        vi.resetModules();
        prefs = await import('../src/slam/ScanOptions.ts');
        expect(prefs.scanOptions()).toEqual({ depth, recording });
      }
    }
  });

  it('removes optional depth on the next request while retaining native features', () => {
    const init: XRSessionInit = { optionalFeatures: ['plane-detection', 'hit-test'] };
    configureScanSession(init, null, true);
    expect(init.optionalFeatures).toContain('depth-sensing');
    expect(init.depthSensing?.usagePreference).toEqual(['cpu-optimized']);
    configureScanSession(init, null, false);
    expect(init.optionalFeatures).toEqual(['plane-detection', 'hit-test']);
    expect(init.depthSensing).toBeUndefined();
  });

  it('measures first observations by source and the displayed wall once at 60 seconds', () => {
    const m = new ScanMeasurements(100, { depth: true, recording: false }, 'test', '허용', 'OFF');
    const largest = vi.fn(() => 1.75);
    m.frame(110, 0, () => [], largest);
    m.frame(130, 1, () => ['nativeWall', 'depthWall'], largest);
    m.frame(150, 2, () => ['nativeFloor', 'nativeWall'], largest);
    m.publish();
    const before = m.snapshot();
    expect(before.first).toEqual({ nativeWall: 30, depthWall: 30, nativeFloor: 50 });
    expect(formatFirst(before.first.nativeWall, before.first.depthWall)).toContain('기기·깊이');
    expect(formatFirst()).toBe('미감지');
    expect(before.fps).toBe(50);
    expect(before.medianFps).toBe(50);
    m.frame(60_099, 2, () => [], largest);
    expect(m.snapshot().largestWall60).toBeNull();
    m.frame(60_100, 2, () => [], largest);
    m.frame(60_200, 2, () => [], largest);
    expect(largest).toHaveBeenCalledTimes(1);
    expect(m.snapshot().largestWall60).toBe(1.75);
  });
});
