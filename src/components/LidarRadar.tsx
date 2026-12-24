import { useEffect, useRef } from 'react';
import { LIDAR_SPEC } from '../sim/constants.ts';
import type { OccupancyGrid } from '../sim/occupancyGrid.ts';
import type { RobotState } from '../sim/simulation.ts';

export type RadarViewMode = 'scan' | 'slam';

interface LidarRadarProps {
  robotStateRef: React.MutableRefObject<RobotState>;
  occupancyGridRef: React.MutableRefObject<OccupancyGrid>;
  mode: RadarViewMode;
  scanTick: number;
}

export function LidarRadar({
  robotStateRef,
  occupancyGridRef,
  mode,
  scanTick,
}: LidarRadarProps) {
  const canvasRef = useRef<HTMLCanvasElement | null>(null);

  useEffect(() => {
    const canvas = canvasRef.current;
    if (!canvas) return;
    const ctx = canvas.getContext('2d');
    if (!ctx) return;

    const w = canvas.width;
    const h = canvas.height;
    const cx = w / 2;
    const cy = h / 2;
    const state = robotStateRef.current;

    ctx.clearRect(0, 0, w, h);

    if (mode === 'scan') {
      ctx.fillStyle = '#090f1d';
      ctx.fillRect(0, 0, w, h);

      const maxDisplayRange = 4.8; // meters (fits the 6m room nicely)
      const scale = (Math.min(w, h) * 0.45) / maxDisplayRange;

      // Range rings
      ctx.strokeStyle = 'rgba(100, 116, 139, 0.25)';
      ctx.lineWidth = 1;
      for (let r = 1; r <= 4; r++) {
        ctx.beginPath();
        ctx.arc(cx, cy, r * scale, 0, Math.PI * 2);
        ctx.stroke();
        ctx.fillStyle = 'rgba(148, 163, 184, 0.55)';
        ctx.font = '9px ui-monospace, monospace';
        ctx.fillText(`${r}m`, cx + 3, cy - r * scale + 9);
      }

      // Crosshairs
      ctx.beginPath();
      ctx.moveTo(cx, 8);
      ctx.lineTo(cx, h - 8);
      ctx.moveTo(8, cy);
      ctx.lineTo(w - 8, cy);
      ctx.stroke();

      // Lidar rays (forward +X points UP on the polar radar)
      ctx.strokeStyle = 'rgba(56, 189, 248, 0.16)';
      ctx.lineWidth = 1;
      for (let i = 0; i < LIDAR_SPEC.samples; i += 6) {
        if (!state.scanHitValid[i]) continue;
        const angle = LIDAR_SPEC.minAngle + (i * (LIDAR_SPEC.maxAngle - LIDAR_SPEC.minAngle)) / LIDAR_SPEC.samples;
        const range = Math.min(state.scanRanges[i], maxDisplayRange);
        // Local ROS X (forward) -> screen -Y; local ROS Y (left) -> screen -X
        const px = cx - Math.sin(angle) * range * scale;
        const py = cy - Math.cos(angle) * range * scale;
        ctx.beginPath();
        ctx.moveTo(cx, cy);
        ctx.lineTo(px, py);
        ctx.stroke();
      }

      // Hit points
      ctx.fillStyle = '#fb7185';
      for (let i = 0; i < LIDAR_SPEC.samples; i++) {
        if (!state.scanHitValid[i]) continue;
        const angle = LIDAR_SPEC.minAngle + (i * (LIDAR_SPEC.maxAngle - LIDAR_SPEC.minAngle)) / LIDAR_SPEC.samples;
        const range = state.scanRanges[i];
        if (range > maxDisplayRange * 1.15) continue;
        const px = cx - Math.sin(angle) * range * scale;
        const py = cy - Math.cos(angle) * range * scale;
        ctx.fillRect(px - 1.2, py - 1.2, 2.4, 2.4);
      }

      // Robot footprint at center pointing UP
      ctx.fillStyle = '#2563eb';
      ctx.fillRect(cx - 5, cy - 7, 10, 14);
      ctx.fillStyle = '#38bdf8';
      ctx.fillRect(cx - 4, cy - 8, 8, 2);
      ctx.fillStyle = '#ef4444';
      ctx.beginPath();
      ctx.arc(cx, cy, 2.5, 0, Math.PI * 2);
      ctx.fill();
    } else {
      // SLAM Occupancy Grid (5 cm cells: gray unknown, white free, black wall)
      const grid = occupancyGridRef.current;
      ctx.fillStyle = '#64748b';
      ctx.fillRect(0, 0, w, h);

      const cellW = w / grid.width;
      const cellH = h / grid.height;

      for (let gy = 0; gy < grid.height; gy++) {
        for (let gx = 0; gx < grid.width; gx++) {
          const val = grid.logOdds[gy * grid.width + gx];
          if (Math.abs(val) < 0.05) continue;
          if (val > 0.2) {
            ctx.fillStyle = '#020617';
          } else {
            ctx.fillStyle = '#e2e8f0';
          }
          // World +X right, +Y up
          const sx = gx * cellW;
          const sy = (grid.height - 1 - gy) * cellH;
          ctx.fillRect(sx, sy, Math.ceil(cellW), Math.ceil(cellH));
        }
      }

      // Robot pose arrow in world coordinates
      const rx = ((state.x - grid.originX) / (grid.width * grid.cellSize)) * w;
      const ry =
        h - ((state.y - grid.originY) / (grid.height * grid.cellSize)) * h;
      ctx.save();
      ctx.translate(rx, ry);
      ctx.rotate(-state.yaw);
      ctx.fillStyle = '#2563eb';
      ctx.beginPath();
      ctx.moveTo(8, 0);
      ctx.lineTo(-5, -5);
      ctx.lineTo(-5, 5);
      ctx.closePath();
      ctx.fill();
      ctx.strokeStyle = '#ffffff';
      ctx.lineWidth = 1;
      ctx.stroke();
      ctx.restore();
    }
  }, [mode, scanTick, robotStateRef, occupancyGridRef]);

  return (
    <canvas
      ref={canvasRef}
      width={200}
      height={200}
      className="w-full aspect-square rounded-lg border border-slate-700/80 bg-slate-950 block"
    />
  );
}
