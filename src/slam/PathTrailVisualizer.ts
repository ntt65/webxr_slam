import * as THREE from 'three';

const MAX_TRAIL_POINTS = 600;
const MIN_SAMPLE_DIST = 0.1;
const NODE_INTERVAL_DIST = 0.45;
const MAX_NODES = 220;

const _dummy = new THREE.Object3D();
const _currPos = new THREE.Vector3();

/**
 * Tracks the 6DoF camera position and renders a glowing ground-projected
 * trajectory trail + waypoint breadcrumbs in 3D space, while also providing
 * the trail points for the 2D HUD minimap.
 */
export class PathTrailVisualizer extends THREE.Group {
  private readonly lineGeometry: THREE.BufferGeometry;
  private readonly linePositions: Float32Array;
  private readonly trailLine: THREE.Line;
  private readonly lineMaterial: THREE.LineBasicMaterial;

  private readonly nodeMesh: THREE.InstancedMesh;
  private readonly nodeMaterial: THREE.MeshBasicMaterial;
  private nodeCount = 0;
  private distSinceLastNode = 0;

  private readonly points: THREE.Vector3[] = [];
  private totalDistanceM = 0;

  constructor() {
    super();
    this.name = 'SlamPathTrail';

    this.linePositions = new Float32Array(MAX_TRAIL_POINTS * 3);
    this.lineGeometry = new THREE.BufferGeometry();
    this.lineGeometry.setAttribute(
      'position',
      new THREE.BufferAttribute(this.linePositions, 3),
    );
    this.lineGeometry.setDrawRange(0, 0);

    this.lineMaterial = new THREE.LineBasicMaterial({
      color: 0x38bdf8,
      transparent: true,
      opacity: 0.85,
      depthWrite: false,
    });
    this.trailLine = new THREE.Line(this.lineGeometry, this.lineMaterial);
    this.trailLine.frustumCulled = false;
    this.trailLine.renderOrder = 12;
    this.add(this.trailLine);

    const nodeGeo = new THREE.CylinderGeometry(0.022, 0.022, 0.008, 12);
    this.nodeMaterial = new THREE.MeshBasicMaterial({
      color: 0x7dd3fc,
      transparent: true,
      opacity: 0.8,
      depthWrite: false,
    });
    this.nodeMesh = new THREE.InstancedMesh(nodeGeo, this.nodeMaterial, MAX_NODES);
    this.nodeMesh.count = 0;
    this.nodeMesh.frustumCulled = false;
    this.nodeMesh.renderOrder = 13;
    this.add(this.nodeMesh);
  }

  sampleCameraPosition(camera: THREE.Camera) {
    camera.getWorldPosition(_currPos);
    if (this.parent) {
      this.parent.worldToLocal(_currPos);
    }
    this.sampleMapPosition(_currPos);
  }

  sampleMapPosition(mapPos: THREE.Vector3) {
    if (this.points.length === 0) {
      this.pushPoint(mapPos);
      return;
    }

    const last = this.points[this.points.length - 1];
    const step = last.distanceTo(mapPos);
    if (step < MIN_SAMPLE_DIST) return;

    this.totalDistanceM += step;
    this.distSinceLastNode += step;
    this.pushPoint(mapPos);

    if (this.distSinceLastNode >= NODE_INTERVAL_DIST) {
      this.distSinceLastNode = 0;
      this.pushWaypointNode(mapPos);
    }
  }

  private pushPoint(pos: THREE.Vector3) {
    if (this.points.length >= MAX_TRAIL_POINTS) {
      this.points.shift();
      // Shift buffer left by 3 floats
      this.linePositions.copyWithin(0, 3, MAX_TRAIL_POINTS * 3);
      const lastIdx = (MAX_TRAIL_POINTS - 1) * 3;
      this.linePositions[lastIdx] = pos.x;
      this.linePositions[lastIdx + 1] = 0.045;
      this.linePositions[lastIdx + 2] = pos.z;
    } else {
      const idx = this.points.length * 3;
      this.linePositions[idx] = pos.x;
      this.linePositions[idx + 1] = 0.045;
      this.linePositions[idx + 2] = pos.z;
    }

    this.points.push(pos.clone());
    const attr = this.lineGeometry.getAttribute('position') as THREE.BufferAttribute;
    attr.needsUpdate = true;
    this.lineGeometry.setDrawRange(0, this.points.length);
  }

  private pushWaypointNode(pos: THREE.Vector3) {
    const slot = this.nodeCount < MAX_NODES ? this.nodeCount : this.nodeCount % MAX_NODES;
    _dummy.position.set(pos.x, 0.046, pos.z);
    _dummy.rotation.set(0, 0, 0);
    _dummy.scale.setScalar(1);
    _dummy.updateMatrix();
    this.nodeMesh.setMatrixAt(slot, _dummy.matrix);
    this.nodeMesh.instanceMatrix.needsUpdate = true;
    this.nodeCount++;
    this.nodeMesh.count = Math.min(this.nodeCount, MAX_NODES);
  }

  getTotalDistance(): number {
    return this.totalDistanceM;
  }

  getTrailPoints(): readonly THREE.Vector3[] {
    return this.points;
  }

  reset() {
    this.points.length = 0;
    this.totalDistanceM = 0;
    this.distSinceLastNode = 0;
    this.nodeCount = 0;
    this.nodeMesh.count = 0;
    this.lineGeometry.setDrawRange(0, 0);
  }

  dispose() {
    this.lineGeometry.dispose();
    this.lineMaterial.dispose();
    this.nodeMesh.geometry.dispose();
    this.nodeMaterial.dispose();
  }
}
