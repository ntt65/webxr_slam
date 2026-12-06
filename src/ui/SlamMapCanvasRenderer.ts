import * as THREE from 'three';
import type {
  AnchorPinSnapshot,
  EdgeSegment2D,
  MinimapOrientationMode,
  SlamPlaneSnapshot,
  SlamTelemetry,
} from '../types.ts';

export interface MapRenderOptions {
  mode: MinimapOrientationMode;
  autoFit?: boolean;
  showFovCone?: boolean;
  showAnchorNumbers?: boolean;
  worldHalfExtent?: number;
}

/**
 * Shared 2D Top-Down SLAM Map Canvas Renderer used by both the live top-right
 * minimap (`heading-up` / `north-up`) and the Main Home full-map overview.
 * Uses gimbal-free `cameraForwardXZ` so heading never flips when pitching up/down.
 */
export function renderSlamMap2D(
  ctx: CanvasRenderingContext2D,
  w: number,
  h: number,
  t: SlamTelemetry,
  planes: SlamPlaneSnapshot[],
  trail: readonly THREE.Vector3[],
  anchors: AnchorPinSnapshot[],
  options: MapRenderOptions,
  edges?: readonly EdgeSegment2D[],
  observations: readonly THREE.Vector3[] = [],
) {
  ctx.clearRect(0, 0, w, h);

  // Subtle background
  ctx.fillStyle = '#060a11';
  ctx.fillRect(0, 0, w, h);

  const headingUp = options.mode === 'heading-up' && !options.autoFit;
  const cxCanvas = w * 0.5;
  const cyCanvas = h * 0.5;

  // Determine world center & scale (px per meter)
  let centerX = 0;
  let centerZ = 0;
  let pxPerMeter = Math.min(w, h) / ((options.worldHalfExtent ?? 3.5) * 2);

  if (options.autoFit) {
    let minX = Infinity;
    let maxX = -Infinity;
    let minZ = Infinity;
    let maxZ = -Infinity;
    const expand = (x: number, z: number) => {
      if (x < minX) minX = x;
      if (x > maxX) maxX = x;
      if (z < minZ) minZ = z;
      if (z > maxZ) maxZ = z;
    };

    for (const p of planes) {
      for (const pt of p.worldPolygon) expand(pt.x, pt.z);
    }
    for (const pt of trail) expand(pt.x, pt.z);
    for (const pt of observations) expand(pt.x, pt.z);
    for (const a of anchors) expand(a.position.x, a.position.z);
    if (edges) {
      for (const e of edges) {
        expand(e.x1, e.z1);
        expand(e.x2, e.z2);
      }
    }
    if (t.originPosition) expand(t.originPosition.x, t.originPosition.z);
    expand(t.cameraPosition.x, t.cameraPosition.z);

    if (Number.isFinite(minX)) {
      centerX = (minX + maxX) * 0.5;
      centerZ = (minZ + maxZ) * 0.5;
      const spanX = Math.max(2.6, maxX - minX + 1.2);
      const spanZ = Math.max(2.6, maxZ - minZ + 1.2);
      pxPerMeter = Math.min((w - 36) / spanX, (h - 36) / spanZ);
    } else {
      centerX = 0;
      centerZ = 0;
      pxPerMeter = Math.min(w, h) / 7.2;
    }
  } else {
    centerX = t.cameraPosition.x;
    centerZ = t.cameraPosition.z;
  }

  // Forward direction in map XZ
  const fwdX = t.cameraForwardXZ.x;
  const fwdZ = t.cameraForwardXZ.z;
  // Angle in canvas coords (canvas +X right, +Y down == world +Z)
  const headingAngle = Math.atan2(fwdZ, fwdX);

  ctx.save();
  ctx.translate(cxCanvas, cyCanvas);
  if (headingUp) {
    // Rotate world so the camera's forward vector points straight UP (-PI/2)
    ctx.rotate(-headingAngle - Math.PI * 0.5);
  }

  const wxToX = (wx: number) => (wx - centerX) * pxPerMeter;
  const wzToY = (wz: number) => (wz - centerZ) * pxPerMeter;

  // 1m metric reference grid
  ctx.strokeStyle = 'rgba(148, 163, 184, 0.11)';
  ctx.lineWidth = 1;
  const gridRange = Math.hypot(w, h) / (2 * pxPerMeter);
  const gridStep = Math.max(1, 10 ** Math.ceil(Math.log10(gridRange / 20)));
  const startGridX = Math.floor((centerX - gridRange) / gridStep) * gridStep;
  const endGridX = centerX + gridRange;
  const startGridZ = Math.floor((centerZ - gridRange) / gridStep) * gridStep;
  const endGridZ = centerZ + gridRange;

  for (let gx = startGridX; gx <= endGridX; gx += gridStep) {
    const px = wxToX(gx);
    ctx.beginPath();
    ctx.moveTo(px, wzToY(startGridZ));
    ctx.lineTo(px, wzToY(endGridZ));
    ctx.stroke();
  }
  for (let gz = startGridZ; gz <= endGridZ; gz += gridStep) {
    const py = wzToY(gz);
    ctx.beginPath();
    ctx.moveTo(wxToX(startGridX), py);
    ctx.lineTo(wxToX(endGridX), py);
    ctx.stroke();
  }

  ctx.fillStyle = 'rgba(125, 211, 252, 0.65)';
  for (const point of observations) ctx.fillRect(wxToX(point.x), wzToY(point.z), 2, 2);

  // Draw planes sorted: floor -> tables/benches -> vertical walls
  const sorted = planes.slice().sort((a, b) => {
    const rank = (c: SlamPlaneSnapshot['category']) =>
      c === 'floor' ? 0 : c === 'wall' ? 2 : 1;
    return rank(a.category) - rank(b.category);
  });

  for (const p of sorted) {
    if (p.worldPolygon.length < 2) continue;

    if (p.orientation === 'vertical') {
      let minP = p.worldPolygon[0];
      let maxP = p.worldPolygon[0];
      let maxDistSq = -1;
      for (let i = 0; i < p.worldPolygon.length; i++) {
        for (let j = i + 1; j < p.worldPolygon.length; j++) {
          const dx = p.worldPolygon[i].x - p.worldPolygon[j].x;
          const dz = p.worldPolygon[i].z - p.worldPolygon[j].z;
          const d2 = dx * dx + dz * dz;
          if (d2 > maxDistSq) {
            maxDistSq = d2;
            minP = p.worldPolygon[i];
            maxP = p.worldPolygon[j];
          }
        }
      }
      ctx.strokeStyle = p.locked ? '#38bdf8' : 'rgba(56, 189, 248, 0.72)';
      ctx.lineWidth = p.locked ? 3.2 : 2.2;
      ctx.beginPath();
      ctx.moveTo(wxToX(minP.x), wzToY(minP.z));
      ctx.lineTo(wxToX(maxP.x), wzToY(maxP.z));
      ctx.stroke();
    } else {
      const isFloor = p.category === 'floor';
      const isStep = p.category === 'step';
      ctx.fillStyle = isFloor
        ? `rgba(45, 212, 191, ${0.15 + p.confidence * 0.2})`
        : isStep
          ? `rgba(251, 146, 60, ${0.28 + p.confidence * 0.25})`
          : `rgba(245, 158, 11, ${0.24 + p.confidence * 0.24})`;
      ctx.strokeStyle = p.locked
        ? isFloor
          ? '#5eead4'
          : isStep
            ? '#fdba74'
            : '#fcd34d'
        : isFloor
          ? 'rgba(45, 212, 191, 0.75)'
          : isStep
            ? 'rgba(251, 146, 60, 0.85)'
            : 'rgba(251, 191, 36, 0.75)';
      ctx.lineWidth = p.locked ? 1.8 : 1.2;
      ctx.beginPath();
      p.worldPolygon.forEach((pt, idx) => {
        const mx = wxToX(pt.x);
        const my = wzToY(pt.z);
        if (idx === 0) ctx.moveTo(mx, my);
        else ctx.lineTo(mx, my);
      });
      ctx.closePath();
      ctx.fill();
      ctx.stroke();
    }
  }

  // Draw detected 3D geometric corner/crease & silhouette edges
  if (edges && edges.length > 0 && t.edgeDetectionEnabled) {
    ctx.lineWidth = 1.3;
    ctx.strokeStyle = 'rgba(251, 191, 36, 0.78)';
    ctx.beginPath();
    for (const e of edges) {
      if (e.kind !== 'crease') continue;
      ctx.moveTo(wxToX(e.x1), wzToY(e.z1));
      ctx.lineTo(wxToX(e.x2), wzToY(e.z2));
    }
    ctx.stroke();

    ctx.strokeStyle = 'rgba(125, 211, 252, 0.58)';
    ctx.beginPath();
    for (const e of edges) {
      if (e.kind !== 'silhouette') continue;
      ctx.moveTo(wxToX(e.x1), wzToY(e.z1));
      ctx.lineTo(wxToX(e.x2), wzToY(e.z2));
    }
    ctx.stroke();
  }

  // Draw Origin Reference Anchor crosshair
  if (t.originPosition) {
    const ox = wxToX(t.originPosition.x);
    const oy = wzToY(t.originPosition.z);
    ctx.strokeStyle = '#4ade80';
    ctx.lineWidth = 1.6;
    ctx.beginPath();
    ctx.moveTo(ox - 6, oy);
    ctx.lineTo(ox + 6, oy);
    ctx.moveTo(ox, oy - 6);
    ctx.lineTo(ox, oy + 6);
    ctx.stroke();
    ctx.beginPath();
    ctx.arc(ox, oy, 4.5, 0, Math.PI * 2);
    ctx.stroke();
  }

  // Draw 6DoF Path Trail
  if (trail.length >= 2) {
    ctx.strokeStyle = 'rgba(125, 211, 252, 0.88)';
    ctx.lineWidth = 2.2;
    ctx.beginPath();
    for (let i = 0; i < trail.length; i++) {
      const mx = wxToX(trail[i].x);
      const my = wzToY(trail[i].z);
      if (i === 0) ctx.moveTo(mx, my);
      else ctx.lineTo(mx, my);
    }
    ctx.stroke();
  }

  // Draw Anchor Pins
  for (const a of anchors) {
    const ax = wxToX(a.position.x);
    const ay = wzToY(a.position.z);
    ctx.fillStyle = '#fcd34d';
    ctx.beginPath();
    ctx.arc(ax, ay, options.showAnchorNumbers ? 6.5 : 4.5, 0, Math.PI * 2);
    ctx.fill();
    ctx.strokeStyle = '#060a11';
    ctx.lineWidth = 1.6;
    ctx.stroke();

    if (options.showAnchorNumbers) {
      ctx.save();
      ctx.translate(ax, ay);
      if (headingUp) ctx.rotate(headingAngle + Math.PI * 0.5);
      ctx.fillStyle = '#041315';
      ctx.font = '700 9px "JetBrains Mono", monospace';
      ctx.textAlign = 'center';
      ctx.textBaseline = 'middle';
      ctx.fillText(String(a.index), 0, 0.5);
      ctx.restore();
    }
  }

  // Draw Camera Pose & Effective Horizontal FOV Cone
  if (planes.length > 0 || trail.length > 0 || !options.autoFit) {
    const camX = wxToX(t.cameraPosition.x);
    const camY = wzToY(t.cameraPosition.z);

    if (options.showFovCone !== false) {
      const halfConeRad = THREE.MathUtils.degToRad(68 * 0.5);
      const coneLen = Math.min(54, pxPerMeter * 1.45);
      ctx.fillStyle = t.fastTurningGated
        ? 'rgba(245, 158, 11, 0.16)'
        : 'rgba(94, 234, 212, 0.18)';
      ctx.beginPath();
      ctx.moveTo(camX, camY);
      ctx.arc(camX, camY, coneLen, headingAngle - halfConeRad, headingAngle + halfConeRad);
      ctx.closePath();
      ctx.fill();
    }

    ctx.save();
    ctx.translate(camX, camY);
    ctx.rotate(headingAngle);
    ctx.fillStyle = '#f8fafc';
    ctx.beginPath();
    ctx.moveTo(8, 0);
    ctx.lineTo(-5, -5);
    ctx.lineTo(-3, 0);
    ctx.lineTo(-5, 5);
    ctx.closePath();
    ctx.fill();
    ctx.restore();
  }

  ctx.restore();

  // Subtle North indicator in top-left corner of canvas
  ctx.save();
  ctx.font = '700 10px "JetBrains Mono", monospace';
  ctx.fillStyle = 'rgba(148, 163, 184, 0.72)';
  ctx.textAlign = 'left';
  ctx.textBaseline = 'top';
  ctx.fillText(headingUp ? 'HEADING ▲' : 'N ▲', 8, 6);
  ctx.restore();
}
