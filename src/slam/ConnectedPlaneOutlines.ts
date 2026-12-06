import * as THREE from 'three';
import clipping, { type Pair, type Polygon } from 'polygon-clipping';
import type { SlamPlaneSnapshot } from '../types.ts';

interface OutlineGroup {
  members: SlamPlaneSnapshot[];
  origin: THREE.Vector3;
  normal: THREE.Vector3;
  u: THREE.Vector3;
  v: THREE.Vector3;
}

function project(group: OutlineGroup, plane: SlamPlaneSnapshot): Polygon {
  return [plane.worldPolygon, ...(plane.holes ?? [])].map(ring => ring.map(p => {
    const x = group.u.dot(p) - group.u.dot(group.origin);
    const y = group.v.dot(p) - group.v.dot(group.origin);
    return [Math.round(x * 1000) / 1000, Math.round(y * 1000) / 1000] as Pair;
  }));
}

/** Join measured outlines only when their planar union forms one connected polygon. */
export function connectedOutlines(planes: SlamPlaneSnapshot[]) {
  const groups: OutlineGroup[] = [];
  for (const plane of [...planes].sort((a, b) => b.areaM2 - a.areaM2)) {
    const points = plane.worldPolygon;
    if (points.length < 3) continue;
    const origin = points[0];
    const normal = new THREE.Vector3(), a = new THREE.Vector3(), b = new THREE.Vector3();
    for (let i = 1; i + 1 < points.length; i++) {
      normal.add(a.subVectors(points[i], origin).cross(b.subVectors(points[i + 1], origin)));
    }
    if (normal.lengthSq() < 1e-12) continue;
    normal.normalize();
    // Keep disconnected polygons in a common plane coordinate system. A later
    // observation can connect two earlier components regardless of insertion order.
    let group = groups.find(g => g.members[0].category === plane.category &&
      Math.abs(normal.dot(g.normal)) >= Math.cos(Math.PI / 18) &&
      points.every(p => Math.abs(g.normal.dot(p) - g.normal.dot(g.origin)) <= 0.05));
    if (!group) {
      const u = new THREE.Vector3().crossVectors(Math.abs(normal.y) > 0.9 ? new THREE.Vector3(1, 0, 0) : new THREE.Vector3(0, 1, 0), normal).normalize();
      group = { members: [], origin, normal, u, v: new THREE.Vector3().crossVectors(normal, u) };
      groups.push(group);
    }
    group.members.push(plane);
  }
  const merged: { members: SlamPlaneSnapshot[]; outlines: SlamPlaneSnapshot[] }[] = [];
  for (const group of groups) {
    if (group.members.length < 2) continue;
    const polygons = group.members.map(p => project(group, p));
    const union = clipping.union(polygons);
    if (union.length >= polygons.length) continue;
    for (const [index, polygon] of union.entries()) {
      const members = group.members.filter((_, i) => union.length === 1 || clipping.intersection(polygon, polygons[i]).length > 0);
      if (members.length < 2) continue;
      const rings = polygon.map(ring => ring.slice(0, -1).map(([x, y]) =>
        group.origin.clone().addScaledVector(group.u, x).addScaledVector(group.v, y)));
      const areaM2 = polygon.reduce((area, ring, i) => {
        const twice = ring.slice(1).reduce((sum, q, j) => sum + ring[j][0] * q[1] - q[0] * ring[j][1], 0);
        return area + (i ? -1 : 1) * Math.abs(twice) / 2;
      }, 0);
      const outline = { ...members[0], id: 'outline-' + members[0].id + '-' + index,
        areaM2, worldPolygon: rings[0], holes: rings.slice(1) };
      merged.push({ members, outlines: [outline] });
    }
  }
  return merged;
}
