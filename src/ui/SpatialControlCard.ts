import { liveMetrics } from '../slam/ScanMeasurements.ts';
import * as THREE from 'three';
import * as xb from 'xrblocks';
import type { SlamTelemetry } from '../types.ts';

export interface SpatialControlCardHandlers {
  onGridOpacityChange: (opacity: number) => void;
  onToggleMapLock: () => void;
  onRecalibratePose: () => void;
  onResetMap: () => void;
  onClearAnchors: () => void;
  onReturnHome: () => void;
}

/**
 * XR Blocks world-space spatial UI panel (UICard) used inside WebXR AR
 * and XR Blocks Simulator sessions so SLAM controls, drift protection,
 * and live telemetry remain directly usable in 3D space.
 */
export class SpatialControlCard {
  private recordingStatus = '';
  readonly card: xb.UICard;

  private readonly statusText: xb.UIText;
  private readonly metricsText: xb.UIText;
  private readonly poseText: xb.UIText;
  private readonly opacityValueText: xb.UIText;
  private readonly opacitySlider: xb.UISlider;
  private readonly lockBtn: xb.UIButton;

  constructor(initialOpacity: number, handlers: SpatialControlCardHandlers) {
    this.statusText = new xb.UIText({
      text: 'SLAM: Searching...',
      pointerEvents: 'none',
      style: {
        fontSize: 20,
        fontWeight: 'bold',
        color: '#f59e0b',
        textAlign: 'center',
      },
    });

    this.metricsText = new xb.UIText({
      text: 'Planes: 0  ·  Area: 0.0 m²  ·  Reloc: 0',
      pointerEvents: 'none',
      style: {
        fontSize: 16,
        color: '#cbd5e1',
        textAlign: 'center',
      },
    });

    this.poseText = new xb.UIText({
      text: '6DoF  X: 0.00  Y: 1.56  Z: 2.05 m',
      pointerEvents: 'none',
      style: {
        fontSize: 15,
        color: '#94a3b8',
        textAlign: 'center',
      },
    });

    this.opacityValueText = new xb.UIText({
      text: `${Math.round(initialOpacity * 100)}%`,
      pointerEvents: 'none',
      style: {
        fontSize: 16,
        fontWeight: 'bold',
        color: '#5eead4',
      },
    });

    this.opacitySlider = new xb.UISlider({
      ariaLabel: 'SLAM grid opacity',
      min: 0,
      max: 100,
      step: 5,
      value: Math.round(initialOpacity * 100),
      style: { width: '100%', height: 34 },
      onInput: (val: number) => {
        this.opacityValueText.text = `${Math.round(val)}%`;
        handlers.onGridOpacityChange(val / 100);
      },
    });

    this.lockBtn = new xb.UIButton({
      label: 'Map Lock: OFF',
      icon: 'lock_open',
      style: { flexGrow: 1 },
      onClick: () => handlers.onToggleMapLock(),
    });

    const alignBtn = new xb.UIButton({
      label: 'Align Pose',
      icon: 'my_location',
      style: { flexGrow: 1 },
      onClick: () => handlers.onRecalibratePose(),
    });

    const resetBtn = new xb.UIButton({
      label: 'Reset Map',
      icon: 'restart_alt',
      style: { flexGrow: 1 },
      onClick: () => handlers.onResetMap(),
    });

    const clearAnchorsBtn = new xb.UIButton({
      label: 'Clear Pins',
      icon: 'delete',
      style: { flexGrow: 1 },
      onClick: () => handlers.onClearAnchors(),
    });

    const homeBtn = new xb.UIButton({
      label: 'Main Home',
      icon: 'home',
      style: { width: '100%' },
      onClick: () => handlers.onReturnHome(),
    });

    this.card = new xb.UICard({
      size: { width: 0.64, height: 'auto' },
      manipulation: true,
      edge: true,
      style: {
        flexDirection: 'column',
        gap: 10,
        padding: 18,
        backgroundColor: 'rgba(11, 15, 23, 0.9)',
        borderColor: 'rgba(226, 232, 240, 0.16)',
        borderWidth: 1.5,
        borderRadius: 18,
      },
      children: [
        new xb.UIText({
          text: 'Spatial SLAM Mapper',
          pointerEvents: 'none',
          style: {
            fontSize: 24,
            fontWeight: 'bold',
            color: '#f8fafc',
            textAlign: 'center',
          },
        }),
        this.statusText,
        this.metricsText,
        this.poseText,
        new xb.UIPanel({
          style: {
            width: '100%',
            flexDirection: 'row',
            justifyContent: 'space-between',
            alignItems: 'center',
          },
          children: [
            new xb.UIText({
              text: 'Grid Opacity',
              pointerEvents: 'none',
              style: { fontSize: 16, color: '#e2e8f0' },
            }),
            this.opacityValueText,
          ],
        }),
        this.opacitySlider,
        new xb.UIPanel({
          style: { width: '100%', flexDirection: 'row', gap: 10 },
          children: [this.lockBtn, alignBtn],
        }),
        new xb.UIPanel({
          style: { width: '100%', flexDirection: 'row', gap: 10 },
          children: [resetBtn, clearAnchorsBtn],
        }),
        homeBtn,
        new xb.UIExitButton(),
      ],
    });
    this.card.name = 'SLAM Control Panel';
    this.card.position.set(-0.78, 1.38, -1.15);
    this.card.rotation.y = 0.35;
  }

  syncOpacity(opacity: number) {
    const pct = Math.round(opacity * 100);
    if (this.opacitySlider.value !== pct) {
      this.opacitySlider.value = pct;
    }
    this.opacityValueText.text = `${pct}%`;
  }

  updateTelemetry(t: SlamTelemetry) {
    const colorMap: Record<SlamTelemetry['trackingState'], string> = {
      Searching: '#f59e0b',
      Tracking: '#2dd4bf',
      Relocalized: '#4ade80',
      Locked: '#38bdf8',
    };
    this.statusText.text = `SLAM: ${t.trackingState}`;
    this.statusText.style.color = colorMap[t.trackingState];

    this.metricsText.text = `Planes: ${t.planeCount} (W:${t.wallCount} S:${t.stepCount}) · Edges: ${t.edgeSegmentCount} · ${t.totalAreaM2.toFixed(1)} m²\n${this.recordingStatus}  ${t.scanMeasurements ? liveMetrics(t.scanMeasurements) : ''}`;

    const p = t.cameraPosition;
    const fx = (v: number) => (v >= 0 ? `+${v.toFixed(2)}` : v.toFixed(2));
    this.poseText.text = `6DoF  X:${fx(p.x)}  Y:${fx(p.y)}  Z:${fx(p.z)}  ·  Pins ${t.anchorCount}`;

    this.lockBtn.label = t.mapLocked ? 'Map Lock: ON' : 'Map Lock: OFF';
    this.lockBtn.icon = t.mapLocked ? 'lock' : 'lock_open';
  }

  setRecordingStatus(message: string) {
    this.recordingStatus = message;
  }

  /** Place the 3D control card comfortably in front of the user's current view */
  placeInFrontOfCamera(camera: THREE.Camera) {
    const camPos = new THREE.Vector3();
    const camDir = new THREE.Vector3();
    camera.getWorldPosition(camPos);
    camera.getWorldDirection(camDir);
    // Flatten direction horizontally so the card stays upright
    camDir.y = 0;
    if (camDir.lengthSq() < 1e-4) {
      camDir.set(0, 0, -1);
    } else {
      camDir.normalize();
    }
    const right = new THREE.Vector3().crossVectors(camDir, new THREE.Vector3(0, 1, 0)).normalize();
    this.card.position
      .copy(camPos)
      .addScaledVector(camDir, 1.15)
      .addScaledVector(right, -0.28);
    this.card.position.y = camPos.y - 0.14;
    this.card.lookAt(camPos.x, this.card.position.y, camPos.z);
  }

  setVisible(visible: boolean) {
    this.card.visible = visible;
  }
}
