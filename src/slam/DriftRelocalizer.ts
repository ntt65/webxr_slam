import * as THREE from 'three';
import * as xb from 'xrblocks';
import type { RelocalizationEventInfo } from '../types.ts';

interface KeyframeLandmark {
  id: string;
  position: THREE.Vector3;
  recordedAtPathDist: number;
  lastRevisitedAt: number;
  wasNear: boolean;
  left: boolean;
}

export interface PlaneAlignmentObservation {
  category: 'floor' | 'wall';
  mapPoint: THREE.Vector3;
  mapNormal: THREE.Vector3;
  xrPoint: THREE.Vector3;
  xrNormal: THREE.Vector3;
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
const UP = new THREE.Vector3(0, 1, 0);
const MIN_CORRECTION_METERS = 0.025;
const MIN_CORRECTION_RADIANS = THREE.MathUtils.degToRad(0.8);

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
  private mapToAnchor?: THREE.Matrix4;
  private anchorGeneration = 0;
  private originXbAnchorId: string | null = null;
  private boundRefSpace: XRReferenceSpace | null = null;
  private refSpaceResetHandler: ((event: XRReferenceSpaceEvent) => void) | null = null;
  private readonly referenceBasis = new THREE.Matrix4();
  private readonly inverseReferenceBasis = new THREE.Matrix4();
  private readonly correctionMatrix = new THREE.Matrix4();
  private readonly unitScale = new THREE.Vector3(1, 1, 1);

  // Smooth rigid-body correction applied to MapRoot
  private readonly targetCorrectionPos = new THREE.Vector3();
  private readonly currentCorrectionPos = new THREE.Vector3();
  private readonly targetCorrectionRotation = new THREE.Quaternion();
  private readonly currentCorrectionRotation = new THREE.Quaternion();

  // Keyframe landmarks for revisit loop-closure detection
  private readonly landmarks: KeyframeLandmark[] = [];
  private relocalizationCount = 0;
  private lastErrorMeters = 0;
  private lastErrorDeg = 0;
  private relocalizedBadgeUntil = -1;

  constructor(
    mapRoot: THREE.Group,
    onRelocalized?: (info: RelocalizationEventInfo) => void,
    private readonly onRevisit?: (id: string) => void,
  ) {
    this.mapRoot = mapRoot;
    this.onRelocalized = onRelocalized;
  }

  /** Lock an Origin Reference Landmark (and real WebXR XRAnchor if available) */
  async ensureOriginAnchor(mapPoint: THREE.Vector3, camera: THREE.Camera, pathDistM: number) {
    if (this.originPosition) return;
    this.originPosition = mapPoint.clone();
    this.registerLandmark('origin', mapPoint, pathDistM);

    const generation = this.anchorGeneration;
    try {
      const anchorMgr = xb.world?.anchors;
      if (anchorMgr && (anchorMgr.capability === 'session-only' || anchorMgr.capability === 'persistent') &&
          typeof XRRigidTransform !== 'undefined') {
        const fwd = extractHorizontalForwardXZ(camera);
        const yaw = Math.atan2(-fwd.x, -fwd.z);
        this.mapRoot.updateWorldMatrix(true, false);
        const xrPosition = mapPoint.clone().applyMatrix4(this.mapRoot.matrixWorld);
        const xrRotation = new THREE.Quaternion().setFromAxisAngle(UP, yaw);
        const pose = new XRRigidTransform(
          { x: xrPosition.x, y: xrPosition.y, z: xrPosition.z, w: 1 },
          { x: xrRotation.x, y: xrRotation.y, z: xrRotation.z, w: xrRotation.w },
        );
        const mapToAnchor = new THREE.Matrix4().compose(xrPosition, xrRotation, this.unitScale).invert()
          .multiply(this.mapRoot.matrixWorld);
        const created = await anchorMgr.create(pose, 'SLAM_ORIGIN_ANCHOR', this.boundRefSpace);
        if (!created) return;
        if (generation !== this.anchorGeneration) {
          anchorMgr.delete(created.id);
          return;
        }
        this.originXbAnchorId = created.id;
        this.mapToAnchor = mapToAnchor;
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
      const meters = new THREE.Vector3().setFromMatrixPosition(delta).length();
      const angle = new THREE.Quaternion().setFromRotationMatrix(delta).angleTo(new THREE.Quaternion());
      if (meters > 1e-6 || angle > 1e-6) this.reportCorrection('reference-reset', meters, angle, 0, 0);
    };
    refSpace.addEventListener('reset', this.refSpaceResetHandler);
  }

  private applyMapTransform() {
    this.correctionMatrix.compose(this.currentCorrectionPos, this.currentCorrectionRotation, this.unitScale)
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
      this.anchorGeneration++;
    }
    this.boundRefSpace = null;
    this.refSpaceResetHandler = null;
  }

  /** Register a high-confidence landmark for future revisit loop-closure checks */
  registerLandmark(
    id: string,
    mapPosition: THREE.Vector3,
    pathDistM: number,
  ) {
    // Keep landmarks spaced at least 0.9m apart
    for (const lm of this.landmarks) {
      if (lm.id === id || lm.position.distanceTo(mapPosition) < 0.9) return;
    }
    this.landmarks.push({
      id,
      position: mapPosition.clone(),
      recordedAtPathDist: pathDistM,
      lastRevisitedAt: this.elapsedSec,
      wasNear: false,
      left: false,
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
    getPlaneObservations?: () => PlaneAlignmentObservation[],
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

    if (isRealXR && this.originXbAnchorId) {
      const target = this.readAnchorCorrection();
      if (target) this.correctFromAnchor(target, 1 - Math.exp(-6 * safeDt), 'origin-anchor');
    }

    _mapPos.copy(_currPos).applyMatrix4(_invMapMat.copy(this.mapRoot.matrixWorld).invert());
    if (this.smoothedAngularDegPerSec < 28 && this.checkRevisit(_mapPos, pathDistM) &&
        isRealXR && !this.originXbAnchorId && getPlaneObservations) {
      this.alignRevisitedPlanes(getPlaneObservations());
    }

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

  private readAnchorCorrection(): THREE.Matrix4 | undefined {
    if (!this.originXbAnchorId || !this.mapToAnchor) return;
    try {
      const pose = xb.world?.anchors?.getPose(this.originXbAnchorId, this.boundRefSpace ?? undefined);
      if (!pose || pose.emulatedPosition) return;
      return new THREE.Matrix4().fromArray(pose.transform.matrix).multiply(this.mapToAnchor)
        .premultiply(this.inverseReferenceBasis);
    } catch {
      // Ignore transient anchor read failures
    }
  }

  private correctFromAnchor(target: THREE.Matrix4, amount: number, reason: 'origin-anchor' | 'manual') {
    const position = new THREE.Vector3().setFromMatrixPosition(target);
    const rotation = new THREE.Quaternion().setFromRotationMatrix(target);
    const changed = position.distanceTo(this.targetCorrectionPos) > MIN_CORRECTION_METERS ||
      rotation.angleTo(this.targetCorrectionRotation) > MIN_CORRECTION_RADIANS;
    if (changed || reason === 'manual') {
      this.targetCorrectionPos.copy(position);
      this.targetCorrectionRotation.copy(rotation);
    }
    const beforeM = this.currentCorrectionPos.distanceTo(this.targetCorrectionPos);
    const beforeAngle = this.currentCorrectionRotation.angleTo(this.targetCorrectionRotation);
    if (beforeM < 1e-6 && beforeAngle < 1e-6) return false;
    this.currentCorrectionPos.lerp(this.targetCorrectionPos, amount);
    this.currentCorrectionRotation.slerp(this.targetCorrectionRotation, amount);
    this.applyMapTransform();
    if (changed || reason === 'manual') {
      this.reportCorrection(reason, beforeM, beforeAngle,
        this.currentCorrectionPos.distanceTo(this.targetCorrectionPos),
        this.currentCorrectionRotation.angleTo(this.targetCorrectionRotation));
    }
    return true;
  }

  private checkRevisit(position: THREE.Vector3, pathDistM: number) {
    let revisited = false;
    for (const lm of this.landmarks) {
      const distance = Math.hypot(position.x - lm.position.x, position.z - lm.position.z);
      if (distance > REVISIT_LANDMARK_RADIUS_M + 0.25 && lm.wasNear) lm.left = true;
      if (distance > REVISIT_LANDMARK_RADIUS_M) continue;
      lm.wasNear = true;
      if (lm.left && pathDistM - lm.recordedAtPathDist >= MIN_LOOP_PATH_DIST_M &&
          this.elapsedSec - lm.lastRevisitedAt >= RELOCALIZE_COOLDOWN_SEC) {
        lm.left = false;
        lm.lastRevisitedAt = this.elapsedSec;
        this.onRevisit?.(lm.id);
        revisited = true;
      }
    }
    return revisited;
  }

  private alignRevisitedPlanes(observations: PlaneAlignmentObservation[]) {
    const planes = observations.map(plane => {
      const point = plane.xrPoint.clone().applyMatrix4(this.inverseReferenceBasis);
      const normal = plane.xrNormal.clone().transformDirection(this.inverseReferenceBasis);
      if (plane.mapNormal.clone().applyQuaternion(this.currentCorrectionRotation).dot(normal) < 0) normal.negate();
      return { ...plane, point, normal };
    });
    const floor = planes.find(plane => plane.category === 'floor' && Math.abs(plane.normal.y) > 0.96);
    const wall = planes.find(plane => plane.category === 'wall' && Math.abs(plane.normal.y) < 0.20);
    const otherWall = wall && planes.find(plane => plane.category === 'wall' && Math.abs(plane.normal.y) < 0.20 &&
      Math.abs(plane.normal.dot(wall.normal)) < 0.76 && Math.abs(plane.mapNormal.dot(wall.mapNormal)) < 0.76);
    if (!floor || !wall || !otherWall) return;
    const yaw = Math.atan2(wall.mapNormal.z * wall.normal.x - wall.mapNormal.x * wall.normal.z,
      wall.mapNormal.x * wall.normal.x + wall.mapNormal.z * wall.normal.z);
    const rotation = new THREE.Quaternion().setFromAxisAngle(UP, yaw);
    const angleChange = this.currentCorrectionRotation.angleTo(rotation);
    if (angleChange > THREE.MathUtils.degToRad(15)) return;

    const constraints = [floor, wall, otherWall];
    const [a, b, c] = constraints.map(plane => plane.normal);
    const normals = new THREE.Matrix3().set(a.x, a.y, a.z, b.x, b.y, b.z, c.x, c.y, c.z);
    if (Math.abs(normals.determinant()) < 0.5) return;
    const distances = constraints.map(plane => plane.normal.dot(plane.point.clone().sub(
      plane.mapPoint.clone().applyQuaternion(rotation),
    )));
    const position = new THREE.Vector3(distances[0], distances[1], distances[2]).applyMatrix3(normals.invert());
    const shift = this.currentCorrectionPos.distanceTo(position);
    if (shift > 0.5 || (shift < MIN_CORRECTION_METERS && angleChange < MIN_CORRECTION_RADIANS)) return;

    const residual = (translation: THREE.Vector3, orientation: THREE.Quaternion) => {
      let meters = 0;
      let angle = 0;
      for (const plane of planes) {
        const mapped = plane.mapPoint.clone().applyQuaternion(orientation).add(translation);
        meters = Math.max(meters, Math.abs(plane.normal.dot(mapped.sub(plane.point))));
        angle = Math.max(angle, plane.mapNormal.clone().applyQuaternion(orientation).angleTo(plane.normal));
      }
      return { meters, angle };
    };
    const before = residual(this.currentCorrectionPos, this.currentCorrectionRotation);
    const after = residual(position, rotation);
    const angularTolerance = THREE.MathUtils.degToRad(4);
    if (after.meters > 0.04 || after.angle > angularTolerance ||
        after.meters / 0.04 + after.angle / angularTolerance >= before.meters / 0.04 + before.angle / angularTolerance) return;
    this.currentCorrectionPos.copy(position);
    this.currentCorrectionRotation.copy(rotation);
    this.targetCorrectionPos.copy(position);
    this.targetCorrectionRotation.copy(rotation);
    this.applyMapTransform();
    this.reportCorrection('loop-closure', before.meters, before.angle, after.meters, after.angle);
  }

  private reportCorrection(reason: RelocalizationEventInfo['reason'], beforeM: number, beforeAngle: number, afterM: number, afterAngle: number) {
    this.relocalizationCount++;
    this.lastErrorMeters = beforeM;
    this.lastErrorDeg = THREE.MathUtils.radToDeg(beforeAngle);
    this.relocalizedBadgeUntil = this.elapsedSec + 2.8;
    this.onRelocalized?.({
      count: this.relocalizationCount,
      lastErrorMeters: beforeM,
      lastErrorDeg: this.lastErrorDeg,
      remainingErrorMeters: afterM,
      remainingErrorDeg: THREE.MathUtils.radToDeg(afterAngle),
      lastTimestamp: this.elapsedSec,
      reason,
    });
  }

  /**
   * Manual one-tap recalibration: snaps/re-aligns map drift against the
   * Origin Reference Anchor (in WebXR) or zero-centers accumulated drift.
   */
  recalibrateNow(camera: THREE.Camera) {
    camera.getWorldPosition(this.prevPos);
    camera.getWorldQuaternion(this.prevQuat);
    this.smoothedAngularDegPerSec = 0;
    const target = this.readAnchorCorrection();
    return target ? this.correctFromAnchor(target, 1, 'manual') : false;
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
    this.anchorGeneration++;
    if (this.originXbAnchorId) {
      try {
        xb.world?.anchors?.delete(this.originXbAnchorId);
      } catch {
        // ignore
      }
    }
    this.originXbAnchorId = null;
    this.originPosition = null;
    this.mapToAnchor = undefined;
    this.landmarks.length = 0;
    this.targetCorrectionPos.set(0, 0, 0);
    this.currentCorrectionPos.set(0, 0, 0);
    this.targetCorrectionRotation.identity();
    this.currentCorrectionRotation.identity();
    this.referenceBasis.identity();
    this.inverseReferenceBasis.identity();
    this.applyMapTransform();
    this.relocalizationCount = 0;
    this.lastErrorMeters = 0;
    this.lastErrorDeg = 0;
    this.relocalizedBadgeUntil = -1;
    this.hasPrevPose = false;
    this.smoothedAngularDegPerSec = 0;
    this.smoothedLinearMps = 0;
    this.elapsedSec = 0;
    this.motionAccumDist = 0;
    this.motionAccumDeg = 0;
  }

  dispose() {
    this.detachReferenceSpace();
    this.reset();
  }
}
