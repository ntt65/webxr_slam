import * as THREE from 'three';
import type { PlaneCategory } from '../types.ts';

export interface SlamCategoryPalette {
  gridColor: THREE.Color;
  fillColor: THREE.Color;
  outlineColor: THREE.Color;
  accentHex: string;
}

const PALETTES: Record<PlaneCategory, { grid: number; fill: number; outline: number; hex: string }> = {
  floor: { grid: 0x2dd4bf, fill: 0x0f766e, outline: 0x5eead4, hex: '#2dd4bf' },
  table: { grid: 0xf59e0b, fill: 0xb45309, outline: 0xfcd34d, hex: '#f59e0b' },
  bench: { grid: 0x34d399, fill: 0x047857, outline: 0x6ee7b7, hex: '#34d399' },
  shelf: { grid: 0xfbbf24, fill: 0x92400e, outline: 0xfde68a, hex: '#fbbf24' },
  step: { grid: 0xfb923c, fill: 0x9a3412, outline: 0xfdba74, hex: '#fb923c' },
  wall: { grid: 0x38bdf8, fill: 0x0369a1, outline: 0x7dd3fc, hex: '#38bdf8' },
  ceiling: { grid: 0x94a3b8, fill: 0x334155, outline: 0xcbd5e1, hex: '#94a3b8' },
};

export function getSlamCategoryPalette(category: PlaneCategory): SlamCategoryPalette {
  const entry = PALETTES[category] ?? PALETTES.floor;
  return {
    gridColor: new THREE.Color(entry.grid),
    fillColor: new THREE.Color(entry.fill),
    outlineColor: new THREE.Color(entry.outline),
    accentHex: entry.hex,
  };
}

const VERTEX_SHADER = /* glsl */ `
  varying vec2 vPlanePos;
  varying vec3 vWorldPos;
  varying vec3 vWorldNormal;

  void main() {
    vPlanePos = position.xy;
    vec4 worldPos = modelMatrix * vec4(position, 1.0);
    vWorldPos = worldPos.xyz;
    vWorldNormal = normalize(mat3(modelMatrix) * normal);
    gl_Position = projectionMatrix * viewMatrix * worldPos;
  }
`;

const FRAGMENT_SHADER = /* glsl */ `
  uniform vec3 uGridColor;
  uniform vec3 uFillColor;
  uniform float uOpacity;
  uniform float uConfidence;
  uniform float uTime;
  uniform vec3 uScanOrigin;
  uniform float uScanRadius;
  uniform float uScanStrength;

  varying vec2 vPlanePos;
  varying vec3 vWorldPos;
  varying vec3 vWorldNormal;

  float gridLine(vec2 coord, float spacing, float thickness) {
    vec2 scaled = coord / spacing;
    vec2 grid = abs(fract(scaled - 0.5) - 0.5) / max(fwidth(scaled), vec2(0.0005));
    float line = min(grid.x, grid.y);
    return 1.0 - smoothstep(thickness - 0.4, thickness + 0.6, line);
  }

  void main() {
    // Sub-grid (0.25 m) and major metric grid (1.0 m)
    float subGrid = gridLine(vPlanePos, 0.25, 0.85);
    float majorGrid = gridLine(vPlanePos, 1.0, 1.35);

    // Subtle intersection dots at 0.25m lattice points
    vec2 cell = abs(fract(vPlanePos / 0.25 + 0.5) - 0.5);
    float dotDist = length(cell);
    float nodeDot = 1.0 - smoothstep(0.035, 0.085, dotDist);

    // Distance fade so far planes stay calm and readable
    float distToCam = length(cameraPosition - vWorldPos);
    float distFade = 1.0 - smoothstep(9.0, 18.0, distToCam);

    // Active LiDAR / SLAM radial scan pulse wave
    float scanDist = length(vWorldPos - uScanOrigin);
    float ringDelta = abs(scanDist - uScanRadius);
    float scanWave = (1.0 - smoothstep(0.0, 0.36, ringDelta)) * uScanStrength;

    // Early discovery pulse while confidence is still converging
    float settlePulse = (1.0 - uConfidence) * (0.12 + 0.10 * sin(uTime * 5.0 + vPlanePos.x * 3.0 + vPlanePos.y * 3.0));

    // Combine base translucent fill + grid lines + scan wave
    float baseFillAlpha = mix(0.14, 0.22, uConfidence) + settlePulse;
    float lineAlpha = subGrid * 0.42 + majorGrid * 0.78 + nodeDot * 0.28;
    float combinedAlpha = clamp((baseFillAlpha + lineAlpha * 0.62 + scanWave * 0.45) * uOpacity * distFade, 0.0, 0.92);

    vec3 color = mix(uFillColor, uGridColor, clamp(lineAlpha * 0.85 + 0.25, 0.0, 1.0));
    color += uGridColor * (scanWave * 0.55 + majorGrid * 0.18);

    if (combinedAlpha < 0.004) discard;
    gl_FragColor = vec4(color, combinedAlpha);
  }
`;

export function createSlamGridMaterial(category: PlaneCategory, initialOpacity: number): THREE.ShaderMaterial {
  const palette = getSlamCategoryPalette(category);
  return new THREE.ShaderMaterial({
    uniforms: {
      uGridColor: { value: palette.gridColor },
      uFillColor: { value: palette.fillColor },
      uOpacity: { value: initialOpacity },
      uConfidence: { value: 0.25 },
      uTime: { value: 0 },
      uScanOrigin: { value: new THREE.Vector3() },
      uScanRadius: { value: 0 },
      uScanStrength: { value: 0 },
    },
    vertexShader: VERTEX_SHADER,
    fragmentShader: FRAGMENT_SHADER,
    transparent: true,
    depthWrite: false,
    side: THREE.DoubleSide,
    polygonOffset: true,
    polygonOffsetFactor: -2,
    polygonOffsetUnits: -2,
  });
}

export function createSlamOutlineMaterial(category: PlaneCategory, initialOpacity: number): THREE.LineBasicMaterial {
  const palette = getSlamCategoryPalette(category);
  return new THREE.LineBasicMaterial({
    color: palette.outlineColor,
    transparent: true,
    opacity: Math.min(1, initialOpacity * 1.15 + 0.15),
    depthWrite: false,
  });
}
