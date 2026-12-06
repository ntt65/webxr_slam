import * as THREE from 'three';

export type SlamTrackingState = 'Searching' | 'Tracking' | 'Relocalized' | 'Locked';

export type SlamRunMode = 'idle' | 'webxr' | 'simulator';

export type AppScreenState = 'home' | 'scanning' | 'finished';

export type MinimapOrientationMode = 'heading-up' | 'north-up';

export type PlaneCategory =
  | 'floor'
  | 'wall'
  | 'table'
  | 'shelf'
  | 'bench'
  | 'step'
  | 'ceiling'
  | 'horizontal';

export type PlaneOrientation = 'horizontal' | 'vertical';

export interface Vec2Point {
  x: number;
  y: number;
}

export interface EdgeSegment2D {
  x1: number;
  z1: number;
  x2: number;
  z2: number;
  kind: 'crease' | 'silhouette';
}

export interface SlamPlaneSnapshot {
  id: string;
  label: string;
  category: PlaneCategory;
  orientation: PlaneOrientation;
  areaM2: number;
  confidence: number;
  locked: boolean;
  worldPolygon: THREE.Vector3[];
  holes?: THREE.Vector3[][];
}

export interface SlamHitResult {
  point: THREE.Vector3;
  normal: THREE.Vector3;
  distance: number;
  planeId: string;
  surfaceLabel: string;
  category: PlaneCategory;
}

export interface AnchorPinSnapshot {
  id: string;
  index: number;
  position: THREE.Vector3;
  surfaceLabel: string;
  distanceFromCamera: number;
  distanceFromPrev: number | null;
}

export interface RelocalizationEventInfo {
  count: number;
  lastErrorMeters: number;
  lastErrorDeg: number;
  remainingErrorMeters: number;
  remainingErrorDeg: number;
  lastTimestamp: number;
  reason: 'loop-closure' | 'origin-anchor' | 'reference-reset' | 'manual';
}

export interface SlamTelemetry {
  screenState: AppScreenState;
  trackingState: SlamTrackingState;
  mode: SlamRunMode;
  minimapMode: MinimapOrientationMode;
  planeCount: number;
  lockedPlaneCount: number;
  wallCount: number;
  stepCount: number;
  edgeSegmentCount: number;
  edgeDetectionEnabled: boolean;
  totalAreaM2: number;
  avgConfidence: number;
  cameraPosition: THREE.Vector3;
  /** Gimbal-free horizontal forward unit vector (x, z) in map space */
  cameraForwardXZ: { x: number; z: number };
  originPosition: THREE.Vector3 | null;
  pathDistanceM: number;
  anchorCount: number;
  gridOpacity: number;
  mapLocked: boolean;
  fastTurningGated: boolean;
  angularSpeedDegPerSec: number;
  relocalizationCount: number;
  lastDriftErrorM: number;
  lastDriftErrorDeg: number;
  webxrSupported: boolean;
  horizontalFov?: number;
  coverage?: { nativeFloor: number; addedFloor: number; nativeWall: number; addedWall: number; addedHorizontal: number };
  scanDiagnostics?: { featureStatus: string; meshCount: number; retainedPlanes: number; surfacePoints: number; depthTriangles?: number; depthPlanes?: number; depthProcessingMs?: number; depthWorkerMs?: number; depthResultLatencyMs?: number; maxLayerRmsMeters?: number };
  nextScanOptions?: import('./slam/ScanOptions.ts').ScanOptions;
  scanMeasurements?: import('./slam/ScanMeasurements.ts').ScanMeasurementSnapshot;
}
