import * as THREE from 'three';
import * as xb from 'xrblocks';
import type { AnchorPinSnapshot, SlamHitResult } from '../types.ts';

interface ManagedAnchor {
  id: string;
  index: number;
  position: THREE.Vector3;
  normal: THREE.Vector3;
  surfaceLabel: string;
  rootGroup: THREE.Group;
  beaconHead: THREE.Mesh;
  labelCard: xb.UICard;
  titleText: xb.UIText;
  distanceText: xb.UIText;
  segmentLine?: THREE.Line;
  distanceFromPrev: number | null;
  xbAnchorId?: string;
}

const _up = new THREE.Vector3(0, 1, 0);
const _camPos = new THREE.Vector3();

/**
 * Manages interactive 3D Spatial Anchor Pins placed on scanned SLAM surfaces.
 * Each pin is a composite 6-part procedural beacon with an XR Blocks UICard
 * distance measurement label and connecting laser measurement segments.
 */
export class AnchorPinManager extends THREE.Group {
  private readonly anchors: ManagedAnchor[] = [];
  private nextIndex = 1;
  private elapsed = 0;

  // Shared geometries & materials for efficiency
  private readonly baseRingGeo: THREE.RingGeometry;
  private readonly stemGeo: THREE.LatheGeometry;
  private readonly headGeo: THREE.OctahedronGeometry;
  private readonly collarGeo: THREE.TorusGeometry;
  private readonly coreGeo: THREE.SphereGeometry;

  private readonly metalMat: THREE.MeshStandardMaterial;
  private readonly accentMat: THREE.MeshStandardMaterial;
  private readonly ringMat: THREE.MeshBasicMaterial;
  private readonly segmentMat: THREE.LineDashedMaterial;

  constructor() {
    super();
    this.name = 'AnchorPinManager';

    this.baseRingGeo = new THREE.RingGeometry(0.036, 0.052, 28);
    this.baseRingGeo.rotateX(-Math.PI / 2);

    const stemPts = [
      new THREE.Vector2(0.016, 0),
      new THREE.Vector2(0.012, 0.025),
      new THREE.Vector2(0.006, 0.14),
      new THREE.Vector2(0.011, 0.165),
    ];
    this.stemGeo = new THREE.LatheGeometry(stemPts, 16);
    this.headGeo = new THREE.OctahedronGeometry(0.034, 0);
    this.collarGeo = new THREE.TorusGeometry(0.044, 0.0045, 10, 28);
    this.collarGeo.rotateX(Math.PI / 2);
    this.coreGeo = new THREE.SphereGeometry(0.015, 12, 12);

    this.metalMat = new THREE.MeshStandardMaterial({
      color: 0xdbe4ef,
      roughness: 0.25,
      metalness: 0.85,
    });
    this.accentMat = new THREE.MeshStandardMaterial({
      color: 0x2dd4bf,
      emissive: 0x0d9488,
      emissiveIntensity: 0.55,
      roughness: 0.22,
      metalness: 0.45,
    });
    this.ringMat = new THREE.MeshBasicMaterial({
      color: 0x5eead4,
      transparent: true,
      opacity: 0.9,
      side: THREE.DoubleSide,
      depthWrite: false,
    });
    this.segmentMat = new THREE.LineDashedMaterial({
      color: 0xfcd34d,
      dashSize: 0.06,
      gapSize: 0.04,
      transparent: true,
      opacity: 0.82,
      depthWrite: false,
    });
  }

  async placeAnchor(hit: SlamHitResult, camera: THREE.Camera): Promise<AnchorPinSnapshot> {
    const index = this.nextIndex++;
    const id = `anchor_${index}`;
    const localPoint = hit.point.clone();
    this.updateMatrixWorld(true);
    this.worldToLocal(localPoint);
    const localNormal = hit.normal.clone().transformDirection(this.matrixWorld.clone().invert());

    const prev = this.anchors.length > 0 ? this.anchors[this.anchors.length - 1] : null;
    const distanceFromPrev = prev ? localPoint.distanceTo(prev.position) : null;

    camera.getWorldPosition(_camPos);
    const camDist = _camPos.distanceTo(hit.point);

    // Composite 6-part Anchor Pin Group oriented along the surface normal
    const rootGroup = new THREE.Group();
    rootGroup.position.copy(localPoint);
    rootGroup.quaternion.setFromUnitVectors(_up, localNormal);

    // 1. Flush surface contact ring
    const contactRing = new THREE.Mesh(this.baseRingGeo, this.ringMat);
    contactRing.position.y = 0.005;
    contactRing.renderOrder = 14;

    // 2. Contact center disc
    const baseCap = new THREE.Mesh(
      new THREE.CylinderGeometry(0.02, 0.026, 0.008, 16),
      this.metalMat,
    );
    baseCap.position.y = 0.004;

    // 3. Tapered titanium stem (LatheGeometry)
    const stem = new THREE.Mesh(this.stemGeo, this.metalMat);
    stem.castShadow = true;

    // 4. Faceted diamond beacon head
    const beaconHead = new THREE.Mesh(this.headGeo, this.accentMat);
    beaconHead.position.y = 0.205;
    beaconHead.castShadow = true;

    // 5. Equatorial collar ring
    const collar = new THREE.Mesh(this.collarGeo, this.metalMat);
    collar.position.y = 0.205;

    // 6. Inner emissive core
    const core = new THREE.Mesh(this.coreGeo, this.ringMat);
    core.position.y = 0.205;

    rootGroup.add(contactRing, baseCap, stem, beaconHead, collar, core);
    this.add(rootGroup);

    // Spatial XR Blocks UICard distance measurement label
    const titleText = new xb.UIText({
      text: `#${index} · ${hit.surfaceLabel}`,
      pointerEvents: 'none',
      style: {
        fontSize: 18,
        fontWeight: 'bold',
        color: '#f8fafc',
        textAlign: 'center',
      },
    });
    const distSummary = this.formatDistanceLine(camDist, distanceFromPrev);
    const distanceText = new xb.UIText({
      text: distSummary,
      pointerEvents: 'none',
      style: {
        fontSize: 16,
        color: '#5eead4',
        textAlign: 'center',
      },
    });

    const labelCard = new xb.UICard({
      size: { width: 0.3, height: 'auto' },
      anchorY: 'bottom',
      pointerEvents: 'none',
      style: {
        flexDirection: 'column',
        alignItems: 'center',
        gap: 3,
        padding: 10,
        borderRadius: 12,
        backgroundColor: 'rgba(11, 15, 23, 0.88)',
        borderColor: 'rgba(94, 234, 212, 0.45)',
        borderWidth: 1.5,
      },
      children: [titleText, distanceText],
    });
    // Position label slightly above beacon head in map space
    const labelOffset = localNormal.clone().multiplyScalar(0.28);
    labelCard.position.copy(localPoint).add(labelOffset);
    labelCard.add(new xb.FaceCamera({ mode: 'spherical', smoothing: 1 }));
    this.add(labelCard);

    // Optional connecting measurement segment to previous anchor
    let segmentLine: THREE.Line | undefined;
    if (prev) {
      const segGeo = new THREE.BufferGeometry().setFromPoints([
        prev.position.clone().addScaledVector(prev.normal, 0.04),
        localPoint.clone().addScaledVector(localNormal, 0.04),
      ]);
      segmentLine = new THREE.Line(segGeo, this.segmentMat);
      segmentLine.computeLineDistances();
      segmentLine.renderOrder = 16;
      this.add(segmentLine);
    }

    // Also register with XR Blocks AnchorManager when available (WebXR anchors)
    let xbAnchorId: string | undefined;
    try {
      const anchorMgr = xb.world?.anchors;
      if (anchorMgr && typeof XRRigidTransform !== 'undefined') {
        const alignQuat = new THREE.Quaternion().setFromUnitVectors(_up, hit.normal);
        const pose = new XRRigidTransform(
          { x: hit.point.x, y: hit.point.y, z: hit.point.z, w: 1 },
          { x: alignQuat.x, y: alignQuat.y, z: alignQuat.z, w: alignQuat.w },
        );
        const created = await anchorMgr.create(pose, `${hit.surfaceLabel} #${index}`);
        xbAnchorId = created?.id;
      }
    } catch {
      // Simulator / desktop browser gracefully falls back to world-locked anchor
    }

    const record: ManagedAnchor = {
      id,
      index,
      position: localPoint.clone(),
      normal: localNormal,
      surfaceLabel: hit.surfaceLabel,
      rootGroup,
      beaconHead,
      labelCard,
      titleText,
      distanceText,
      segmentLine,
      distanceFromPrev,
      xbAnchorId,
    };
    this.anchors.push(record);

    return {
      id,
      index,
      position: localPoint.clone(),
      surfaceLabel: hit.surfaceLabel,
      distanceFromCamera: camDist,
      distanceFromPrev,
    };
  }

  private formatDistanceLine(camDist: number, prevDist: number | null): string {
    const base = `CAM ${camDist.toFixed(2)}m`;
    if (prevDist !== null) {
      return `${base}  |  Δ ${prevDist.toFixed(2)}m`;
    }
    return base;
  }

  updateAnchors(dt: number, camera: THREE.Camera) {
    this.elapsed += dt;
    camera.getWorldPosition(_camPos);
    this.worldToLocal(_camPos);

    for (let i = 0; i < this.anchors.length; i++) {
      const a = this.anchors[i];
      // Subtle rotation on beacon diamond
      a.beaconHead.rotation.y = this.elapsed * 1.1 + i * 0.7;

      // Update live camera distance on the spatial label every few frames
      if ((Math.floor(this.elapsed * 12) + i) % 3 === 0) {
        const dist = _camPos.distanceTo(a.position);
        a.distanceText.text = this.formatDistanceLine(dist, a.distanceFromPrev);
      }
    }
  }

  getAnchorCount(): number {
    return this.anchors.length;
  }

  getAnchorSnapshots(camera: THREE.Camera): AnchorPinSnapshot[] {
    camera.getWorldPosition(_camPos);
    this.worldToLocal(_camPos);
    return this.anchors.map((a) => ({
      id: a.id,
      index: a.index,
      position: a.position,
      surfaceLabel: a.surfaceLabel,
      distanceFromCamera: _camPos.distanceTo(a.position),
      distanceFromPrev: a.distanceFromPrev,
    }));
  }

  clearAll() {
    for (const a of this.anchors) {
      a.rootGroup.removeFromParent();
      a.labelCard.removeFromParent();
      if (a.segmentLine) {
        a.segmentLine.removeFromParent();
        a.segmentLine.geometry.dispose();
      }
      if (a.xbAnchorId) {
        try {
          xb.world?.anchors?.delete(a.xbAnchorId);
        } catch {
          // ignore
        }
      }
    }
    this.anchors.length = 0;
    this.nextIndex = 1;
  }

  dispose() {
    this.clearAll();
    this.baseRingGeo.dispose();
    this.stemGeo.dispose();
    this.headGeo.dispose();
    this.collarGeo.dispose();
    this.coreGeo.dispose();
    this.metalMat.dispose();
    this.accentMat.dispose();
    this.ringMat.dispose();
    this.segmentMat.dispose();
  }
}
