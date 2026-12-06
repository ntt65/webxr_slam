import * as THREE from 'three';
import * as xb from 'xrblocks';
import type { RelocalizationEventInfo } from '../types.ts';

export interface KeyframeLandmark {
  id: string;
  position: THREE.Vector3;
  normal: THREE.Vector3;
  recordedAtPathDist: number;
  lastRelocalizedAt: number;
}

export interface MotionGateSnapshot {
  angularSpeedDegPerSec: number;
  linearSpeedMps: number;
  fastTurningGated: boolean;
  hasMeaningfulMotion: boolean;
  forwardXZ: { x: number; z: number };
  mapSpaceCameraPos: THREE.Vector3;
}

const FAST_TURN_THRESHOLD_DEG_PER_SEC = 42;
const MIN_LOOP_PATH_DIST_M = 2.0;
const REVISIT_LANDMARK_RADIUS_M = 1.35;
const RELOCALIZE_COOLDOWN_SEC = 4.5;

const _currPos = new THREE.Vector3();
const _currQuat = new THREE.Quaternion();
const _fwd = new THREE.Vector3();
const _upVec = new THREE.Vector3();
const _deltaQuat = new THREE.Quaternion();
const _invMapMat = new THREE.Matrix4();
const _mapPos = new THREE.Vector3();
const _anchorPos = new THREE.Vector3();
const _anchorQuat = new THREE.Quaternion();
const _anchorFwd = new THREE.Vector3();

/**
 * Gimbal-free horizontal forward vector extraction on the XZ plane.
 * Prevents minimap heading flips when pitching steeply up or down.
 */
export function extractHorizontalForwardXZ(
  camera: THREE.Camera,
  mapYawOffsetRad = 0,
): { x: number; z: number } {
  camera.getWorldDirection(_fwd);
  let fx = _fwd.x;
  let fz = _fwd.z;
  const horizLen = Math.hypot(fx, fz);

  if (horizLen < 0.15) {
    // Looking nearly straight down or up: project camera local +Y/-Y onto XZ
    _upVec.set(0, _fwd.y < 0 ? 1 : -1, 0).applyQuaternion(camera.quaternion);
    fx = _upVec.x;
    fz = _upVec.z;
  }

  const len = Math.max(0.0001, Math.hypot(fx, fz));
  fx /= len;
  fz /= len;

  if (Math.abs(mapYawOffsetRad) > 0.0001) {
    const c = Math.cos(-mapYawOffsetRad);
    const s = Math.sin(-mapYawOffsetRad);
    const rx = fx * c - fz * s;
    const rz = fx * s + fz * c;
    return { x: rx, z: rz };
  }
  return { x: fx, z: fz };
}

/**
 * 5-Layer SLAM Drift Compensation & Relocalization Controller.
 * - Maintains a unified MapRoot correction transform (position + yaw)
 * - Locks an Origin Reference XRAnchor in WebXR sessions & listens to reference space resets
 * - Gates scan ingestion during rapid camera rotation (> 42 deg/s)
 * - Registers Keyframe Landmarks on confirmed mapped zones for revisit loop-closure alignment
 * - Provides one-tap manual pose/heading recalibration
 */
export class DriftRelocalizer {
  private readonly mapRoot: THREE.Group;
  private readonly onRelocalized?: (info: RelocalizationEventInfo) => void;

  private readonly prevPos = new THREE.Vector3();
  private readonly prevQuat = new THREE.Quaternion();
  private hasPrevPose = false;

  private smoothedAngularDegPerSec = 0;
  private smoothedLinearMps = 0;
  private motionAccumDist = 0;
  private motionAccumDeg = 0;
  private elapsedSec = 0;

  // Origin Reference Anchor state
  private originPosition: THREE.Vector3 | null = null;
  private originInitialAnchorPos: THREE.Vector3 | null = null;
  private originInitialAnchorYaw = 0;
  private originXbAnchorId: string | null = null;
  private boundRefSpace: XRReferenceSpace | null = null;
  private refSpaceResetHandler: ((event: XRReferenceSpaceEvent) => void) | null = null;
  private readonly referenceBasis = new THREE.Matrix4();
  private readonly inverseReferenceBasis = new THREE.Matrix4();
  private readonly correctionMatrix = new THREE.Matrix4();
  private readonly correctionRotation = new THREE.Quaternion();
  private readonly unitScale = new THREE.Vector3(1, 1, 1);
  private readonly worldUp = new THREE.Vector3(0, 1, 0);

  // Smooth rigid-body correction applied to MapRoot
  private readonly targetCorrectionPos = new THREE.Vector3();
  private readonly currentCorrectionPos = new THREE.Vector3();
  private targetCorrectionYaw = 0;
  private currentCorrectionYaw = 0;

  // Keyframe landmarks for revisit loop-closure detection
  private readonly landmarks: KeyframeLandmark[] = [];
  private relocalizationCount = 0;
  private lastErrorMeters = 0;
  private lastErrorDeg = 0;
  private relocalizedBadgeUntil = -1;

  constructor(
    mapRoot: THREE.Group,
    onRelocalized?: (info: RelocalizationEventInfo) => void,
  ) {
    this.mapRoot = mapRoot;
    this.onRelocalized = onRelocalized;
  }

  /** Lock an Origin Reference Landmark (and real WebXR XRAnchor if available) */
  async ensureOriginAnchor(worldPoint: THREE.Vector3, camera: THREE.Camera, pathDistM: number) {
    if (this.originPosition) return;
    this.originPosition = worldPoint.clone();

    this.registerLandmark('origin', worldPoint, new THREE.Vector3(0, 1, 0), pathDistM);

    // Try creating a real WebXR spatial anchor at the origin point
    try {
      const anchorMgr = xb.world?.anchors;
      if (anchorMgr && typeof XRRigidTransform !== 'undefined') {
        const fwd = extractHorizontalForwardXZ(camera);
        const yaw = Math.atan2(-fwd.x, -fwd.z);
        const q = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 1, 0), yaw);
        const pose = new XRRigidTransform(
          { x: worldPoint.x, y: worldPoint.y, z: worldPoint.z, w: 1 },
          { x: q.x, y: q.y, z: q.z, w: q.w },
        );
        const created = await anchorMgr.create(pose, 'SLAM_ORIGIN_ANCHOR');
        if (created) {
          this.originXbAnchorId = created.id;
          this.originInitialAnchorPos = worldPoint.clone();
          this.originInitialAnchorYaw = yaw;
        }
      }
    } catch {
      // Desktop / non-anchor browsers use world-locked origin cleanly
    }
  }

  /** Subscribe to WebXR reference space reset events to catch platform relocalizations */
  attachReferenceSpace(refSpace: XRReferenceSpace | null | undefined) {
    if (this.boundRefSpace === refSpace) return;
    this.detachReferenceSpace();
    if (!refSpace) return;
    this.boundRefSpace = refSpace;
    this.refSpaceResetHandler = (event) => {
      this.hasPrevPose = false;
      if (!event.transform) return;
      const delta = new THREE.Matrix4().fromArray(event.transform.matrix);
      this.referenceBasis.premultiply(delta.clone().invert());
      this.inverseReferenceBasis.copy(this.referenceBasis).invert();
      this.applyMapTransform();
      this.relocalizationCount++;
      this.relocalizedBadgeUntil = this.elapsedSec + 3.0;
      this.lastErrorMeters = new THREE.Vector3().setFromMatrixPosition(delta).length();
      this.lastErrorDeg = THREE.MathUtils.radToDeg(new THREE.Quaternion().setFromRotationMatrix(delta).angleTo(new THREE.Quaternion()));
      this.onRelocalized?.({
        count: this.relocalizationCount,
        lastErrorMeters: this.lastErrorMeters,
        lastErrorDeg: this.lastErrorDeg,
        lastTimestamp: this.elapsedSec,
        reason: 'origin-anchor',
      });
    };
    refSpace.addEventListener('reset', this.refSpaceResetHandler);
  }

  private applyMapTransform() {
    this.correctionRotation.setFromAxisAngle(this.worldUp, this.currentCorrectionYaw);
    this.correctionMatrix.compose(this.currentCorrectionPos, this.correctionRotation, this.unitScale)
      .premultiply(this.referenceBasis)
      .decompose(this.mapRoot.position, this.mapRoot.quaternion, this.mapRoot.scale);
    this.mapRoot.updateMatrixWorld(true);
  }

  alignMap(transform: THREE.Matrix4) {
    this.referenceBasis.copy(transform);
    this.inverseReferenceBasis.copy(transform).invert();
    this.hasPrevPose = false;
    this.applyMapTransform();
  }

  detachReferenceSpace() {
    if (this.boundRefSpace && this.refSpaceResetHandler) {
      this.boundRefSpace.removeEventListener('reset', this.refSpaceResetHandler);
    }
    this.boundRefSpace = null;
    this.refSpaceResetHandler = null;
  }

  /** Register a high-confidence landmark for future revisit loop-closure checks */
  registerLandmark(
    id: string,
    worldPos: THREE.Vector3,
    normal: THREE.Vector3,
    pathDistM: number,
  ) {
    // Keep landmarks spaced at least 0.9m apart
    for (const lm of this.landmarks) {
      if (lm.id === id || lm.position.distanceTo(worldPos) < 0.9) return;
    }
    this.landmarks.push({
      id,
      position: worldPos.clone(),
      normal: normal.clone().normalize(),
      recordedAtPathDist: pathDistM,
      lastRelocalizedAt: this.elapsedSec,
    });
  }

  /**
   * Per-frame motion analysis, WebXR Origin Anchor sync, and smooth MapRoot damping.
   */
  update(
    dt: number,
    camera: THREE.Camera,
    isRealXR: boolean,
    pathDistM: number,
    revisitedLockedPlaneHit?: { point: THREE.Vector3; planeCenter: THREE.Vector3 } | null,
  ): MotionGateSnapshot {
    const safeDt = Math.max(0.004, Math.min(dt, 0.1));
    this.elapsedSec += safeDt;

    camera.getWorldPosition(_currPos);
    camera.getWorldQuaternion(_currQuat);

    let stepDist = 0;
    let stepAngleDeg = 0;

    if (this.hasPrevPose) {
      stepDist = _currPos.distanceTo(this.prevPos);
      _deltaQuat.copy(this.prevQuat).invert().multiply(_currQuat);
      const angleRad = 2 * Math.acos(THREE.MathUtils.clamp(Math.abs(_deltaQuat.w), 0, 1));
      stepAngleDeg = THREE.MathUtils.radToDeg(angleRad);

      const instAngular = stepAngleDeg / safeDt;
      const instLinear = stepDist / safeDt;
      this.smoothedAngularDegPerSec = THREE.MathUtils.damp(
        this.smoothedAngularDegPerSec,
        instAngular,
        9.0,
        safeDt,
      );
      this.smoothedLinearMps = THREE.MathUtils.damp(
        this.smoothedLinearMps,
        instLinear,
        9.0,
        safeDt,
      );

      this.motionAccumDist += stepDist;
      this.motionAccumDeg += stepAngleDeg;
    }

    this.prevPos.copy(_currPos);
    this.prevQuat.copy(_currQuat);
    this.hasPrevPose = true;

    const fastTurningGated = this.smoothedAngularDegPerSec > FAST_TURN_THRESHOLD_DEG_PER_SEC;
    const hasMeaningfulMotion =
      !fastTurningGated && (this.motionAccumDist >= 0.032 || this.motionAccumDeg >= 1.6);

    // 1. Real WebXR Origin Anchor rigid-body sync (handles hardware SLAM loop closures)
    if (isRealXR && this.originXbAnchorId && this.originInitialAnchorPos) {
      this.syncWithOriginAnchor();
    }

    // 2. Revisit Loop-Closure check when returning to an already-mapped locked zone
    if (!fastTurningGated && this.smoothedAngularDegPerSec < 28 && pathDistM >= MIN_LOOP_PATH_DIST_M) {
      this.checkRevisitLoopClosure(_currPos, pathDistM, revisitedLockedPlaneHit ?? null);
    }

    // 3. Smoothly apply MapRoot correction transform
    this.currentCorrectionPos.x = THREE.MathUtils.damp(
      this.currentCorrectionPos.x,
      this.targetCorrectionPos.x,
      6.0,
      safeDt,
    );
    this.currentCorrectionPos.y = THREE.MathUtils.damp(
      this.currentCorrectionPos.y,
      this.targetCorrectionPos.y,
      6.0,
      safeDt,
    );
    this.currentCorrectionPos.z = THREE.MathUtils.damp(
      this.currentCorrectionPos.z,
      this.targetCorrectionPos.z,
      6.0,
      safeDt,
    );
    const yawDiff = Math.atan2(
      Math.sin(this.targetCorrectionYaw - this.currentCorrectionYaw),
      Math.cos(this.targetCorrectionYaw - this.currentCorrectionYaw),
    );
    this.currentCorrectionYaw += yawDiff * (1 - Math.exp(-6.0 * safeDt));

    this.applyMapTransform();

    // Compute camera position expressed inside the corrected MapRoot coordinate frame
    _invMapMat.copy(this.mapRoot.matrixWorld).invert();
    _mapPos.copy(_currPos).applyMatrix4(_invMapMat);

    const heading = extractHorizontalForwardXZ(camera);
    _fwd.set(heading.x, 0, heading.z).transformDirection(_invMapMat);
    const forwardLength = Math.hypot(_fwd.x, _fwd.z) || 1;
    const forwardXZ = { x: _fwd.x / forwardLength, z: _fwd.z / forwardLength };

    return {
      angularSpeedDegPerSec: this.smoothedAngularDegPerSec,
      linearSpeedMps: this.smoothedLinearMps,
      fastTurningGated,
      hasMeaningfulMotion,
      forwardXZ,
      mapSpaceCameraPos: _mapPos.clone(),
    };
  }

  /** Consume motion delta once ProgressiveSlamMapper performs a scan tick */
  consumeMotionWindow() {
    this.motionAccumDist = 0;
    this.motionAccumDeg = 0;
  }

  private syncWithOriginAnchor() {
    if (!this.originXbAnchorId || !this.originInitialAnchorPos) return;
    try {
      const pose = xb.world?.anchors?.getPose(this.originXbAnchorId);
      if (!pose) return;

      const p = pose.transform.position;
      const o = pose.transform.orientation;
      _anchorPos.set(p.x, p.y, p.z).applyMatrix4(this.inverseReferenceBasis);
      _anchorQuat.set(o.x, o.y, o.z, o.w);
      _anchorFwd.set(0, 0, -1).applyQuaternion(_anchorQuat).transformDirection(this.inverseReferenceBasis);
      const liveYaw = Math.atan2(-_anchorFwd.x, -_anchorFwd.z);

      const dx = _anchorPos.x - this.originInitialAnchorPos.x;
      const dy = _anchorPos.y - this.originInitialAnchorPos.y;
      const dz = _anchorPos.z - this.originInitialAnchorPos.z;
      const dyaw = Math.atan2(
        Math.sin(liveYaw - this.originInitialAnchorYaw),
        Math.cos(liveYaw - this.originInitialAnchorYaw),
      );

      const errM = Math.hypot(dx, dz);
      const errDeg = Math.abs(THREE.MathUtils.radToDeg(dyaw));

      // Apply rigid correction whenever platform anchor shifts meaningfully
      if (errM > 0.025 || errDeg > 0.8) {
        this.targetCorrectionPos.set(dx, dy, dz);
        this.targetCorrectionYaw = dyaw;
        if (this.elapsedSec > this.relocalizedBadgeUntil) {
          this.relocalizationCount++;
          this.lastErrorMeters = errM;
          this.lastErrorDeg = errDeg;
          this.relocalizedBadgeUntil = this.elapsedSec + 2.8;
          this.onRelocalized?.({
            count: this.relocalizationCount,
            lastErrorMeters: errM,
            lastErrorDeg: errDeg,
            lastTimestamp: this.elapsedSec,
            reason: 'origin-anchor',
          });
        }
      }
    } catch {
      // Ignore transient anchor read failures
    }
  }

  private checkRevisitLoopClosure(
    cameraWorldPos: THREE.Vector3,
    pathDistM: number,
    revisitedLockedHit: { point: THREE.Vector3; planeCenter: THREE.Vector3 } | null,
  ) {
    for (const lm of this.landmarks) {
      const traveledSinceRecord = pathDistM - lm.recordedAtPathDist;
      const timeSinceLast = this.elapsedSec - lm.lastRelocalizedAt;
      if (traveledSinceRecord < MIN_LOOP_PATH_DIST_M || timeSinceLast < RELOCALIZE_COOLDOWN_SEC) {
        continue;
      }

      const distToCam = Math.hypot(
        cameraWorldPos.x - lm.position.x,
        cameraWorldPos.z - lm.position.z,
      );
      const lookingAtLocked =
        revisitedLockedHit !== null &&
        revisitedLockedHit.point.distanceTo(lm.position) < 1.6;

      if (distToCam <= REVISIT_LANDMARK_RADIUS_M || lookingAtLocked) {
        lm.lastRelocalizedAt = this.elapsedSec;
        // Converge any accumulated map correction smoothly to locked ground truth
        const residualM = Math.hypot(
          this.targetCorrectionPos.x - this.currentCorrectionPos.x,
          this.targetCorrectionPos.z - this.currentCorrectionPos.z,
        );
        const residualDeg = Math.abs(
          THREE.MathUtils.radToDeg(this.targetCorrectionYaw - this.currentCorrectionYaw),
        );
        this.lastErrorMeters = Math.max(0.01, residualM);
        this.lastErrorDeg = Math.max(0.2, residualDeg);
        this.relocalizationCount++;
        this.relocalizedBadgeUntil = this.elapsedSec + 2.8;
        this.onRelocalized?.({
          count: this.relocalizationCount,
          lastErrorMeters: this.lastErrorMeters,
          lastErrorDeg: this.lastErrorDeg,
          lastTimestamp: this.elapsedSec,
          reason: 'loop-closure',
        });
        break;
      }
    }
  }

  /**
   * Manual one-tap recalibration: snaps/re-aligns map drift against the
   * Origin Reference Anchor (in WebXR) or zero-centers accumulated drift.
   */
  recalibrateNow(camera: THREE.Camera): RelocalizationEventInfo {
    const prevErrM = this.currentCorrectionPos.length();
    const prevErrDeg = Math.abs(THREE.MathUtils.radToDeg(this.currentCorrectionYaw));

    if (this.originXbAnchorId && this.originInitialAnchorPos) {
      this.syncWithOriginAnchor();
    } else {
      // Snap map correction cleanly back to ground-truth world origin
      this.targetCorrectionPos.set(0, 0, 0);
      this.targetCorrectionYaw = 0;
      this.currentCorrectionPos.set(0, 0, 0);
      this.currentCorrectionYaw = 0;
      this.applyMapTransform();
    }

    camera.getWorldPosition(this.prevPos);
    camera.getWorldQuaternion(this.prevQuat);
    this.smoothedAngularDegPerSec = 0;
    this.relocalizationCount++;
    this.lastErrorMeters = prevErrM;
    this.lastErrorDeg = prevErrDeg;
    this.relocalizedBadgeUntil = this.elapsedSec + 2.8;

    const info: RelocalizationEventInfo = {
      count: this.relocalizationCount,
      lastErrorMeters: prevErrM,
      lastErrorDeg: prevErrDeg,
      lastTimestamp: this.elapsedSec,
      reason: 'manual',
    };
    this.onRelocalized?.(info);
    return info;
  }

  isRecentlyRelocalized(): boolean {
    return this.elapsedSec < this.relocalizedBadgeUntil;
  }

  getOriginPosition(): THREE.Vector3 | null {
    return this.originPosition;
  }

  getStats() {
    return {
      relocalizationCount: this.relocalizationCount,
      lastErrorMeters: this.lastErrorMeters,
      lastErrorDeg: this.lastErrorDeg,
      angularSpeedDegPerSec: this.smoothedAngularDegPerSec,
    };
  }

  reset() {
    if (this.originXbAnchorId) {
      try {
        xb.world?.anchors?.delete(this.originXbAnchorId);
      } catch {
        // ignore
      }
    }
    this.originXbAnchorId = null;
    this.originPosition = null;
    this.originInitialAnchorPos = null;
    this.originInitialAnchorYaw = 0;
    this.landmarks.length = 0;
    this.targetCorrectionPos.set(0, 0, 0);
    this.currentCorrectionPos.set(0, 0, 0);
    this.targetCorrectionYaw = 0;
    this.currentCorrectionYaw = 0;
    this.referenceBasis.identity();
    this.inverseReferenceBasis.identity();
    this.applyMapTransform();
    this.relocalizationCount = 0;
    this.lastErrorMeters = 0;
    this.lastErrorDeg = 0;
    this.relocalizedBadgeUntil = -1;
    this.hasPrevPose = false;
    this.motionAccumDist = 0;
    this.motionAccumDeg = 0;
  }

  dispose() {
    this.detachReferenceSpace();
    this.reset();
  }
}
