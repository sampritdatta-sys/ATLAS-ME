import { useEffect, useRef } from 'react';
import { LIDAR_SPEC } from '../sim/constants.ts';
import type { OccupancyGrid } from '../sim/occupancyGrid.ts';
import type { Waypoint } from '../sim/planner.ts';
import type { RobotState } from '../sim/simulation.ts';
import type { CylinderObstacle, WorldDefinition } from '../sim/worlds.ts';

export type RadarViewMode = 'scan' | 'slam' | 'nav2';

interface LidarRadarProps {
  robotStateRef: React.MutableRefObject<RobotState>;
  occupancyGridRef: React.MutableRefObject<OccupancyGrid>;
  world: WorldDefinition;
  startPoint: Waypoint;
  finishPoint: Waypoint;
  dynamicObstacles: CylinderObstacle[];
  navPath: Waypoint[];
  navGoal: Waypoint | null;
  mode: RadarViewMode;
  scanTick: number;
  characterPos?: Waypoint | null;
  followActive?: boolean;
  onSelectGoal?: (goal: Waypoint) => void;
}

export function LidarRadar({
  robotStateRef,
  occupancyGridRef,
  world,
  startPoint,
  finishPoint,
  dynamicObstacles,
  navPath,
  navGoal,
  mode,
  scanTick,
  characterPos,
  followActive,
  onSelectGoal,
}: LidarRadarProps) {
  const canvasRef = useRef<HTMLCanvasElement | null>(null);
  const offCanvasRef = useRef<HTMLCanvasElement | null>(null);
  const imgDataRef = useRef<ImageData | null>(null);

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

      const maxDisplayRange = Math.max(4.8, world.mapExtent * 0.55);
      const scale = (Math.min(w, h) * 0.45) / maxDisplayRange;

      ctx.strokeStyle = 'rgba(100, 116, 139, 0.25)';
      ctx.lineWidth = 1;
      for (let r = 1; r <= Math.floor(maxDisplayRange); r++) {
        ctx.beginPath();
        ctx.arc(cx, cy, r * scale, 0, Math.PI * 2);
        ctx.stroke();
      }

      ctx.beginPath();
      ctx.moveTo(cx, 8);
      ctx.lineTo(cx, h - 8);
      ctx.moveTo(8, cy);
      ctx.lineTo(w - 8, cy);
      ctx.stroke();

      ctx.strokeStyle = 'rgba(56, 189, 248, 0.16)';
      for (let i = 0; i < LIDAR_SPEC.samples; i += 6) {
        if (!state.scanHitValid[i]) continue;
        const angle =
          LIDAR_SPEC.minAngle +
          (i * (LIDAR_SPEC.maxAngle - LIDAR_SPEC.minAngle)) / LIDAR_SPEC.samples;
        const range = Math.min(state.scanRanges[i], maxDisplayRange);
        ctx.beginPath();
        ctx.moveTo(cx, cy);
        ctx.lineTo(
          cx - Math.sin(angle) * range * scale,
          cy - Math.cos(angle) * range * scale
        );
        ctx.stroke();
      }

      ctx.fillStyle = '#fb7185';
      for (let i = 0; i < LIDAR_SPEC.samples; i++) {
        if (!state.scanHitValid[i]) continue;
        const angle =
          LIDAR_SPEC.minAngle +
          (i * (LIDAR_SPEC.maxAngle - LIDAR_SPEC.minAngle)) / LIDAR_SPEC.samples;
        const range = state.scanRanges[i];
        if (range > maxDisplayRange * 1.15) continue;
        const px = cx - Math.sin(angle) * range * scale;
        const py = cy - Math.cos(angle) * range * scale;
        ctx.fillRect(px - 1.2, py - 1.2, 2.4, 2.4);
      }

      ctx.fillStyle = '#2563eb';
      ctx.fillRect(cx - 5, cy - 7, 10, 14);
      ctx.fillStyle = '#38bdf8';
      ctx.fillRect(cx - 4, cy - 8, 8, 2);
      ctx.fillStyle = '#ef4444';
      ctx.beginPath();
      ctx.arc(cx, cy, 2.5, 0, Math.PI * 2);
      ctx.fill();
      return;
    }

    const grid = occupancyGridRef.current;
    const extent = grid.width * grid.cellSize;
    const toSx = (wx: number) => ((wx - grid.originX) / extent) * w;
    const toSy = (wy: number) => h - ((wy - grid.originY) / extent) * h;

    // Occupancy Grid blit via pooled offscreen ImageData (50x faster than fillRect per cell)
    let off = offCanvasRef.current;
    if (!off || off.width !== grid.width || off.height !== grid.height) {
      off = document.createElement('canvas');
      off.width = grid.width;
      off.height = grid.height;
      offCanvasRef.current = off;
      imgDataRef.current = null;
    }
    const offCtx = off.getContext('2d');
    if (offCtx) {
      let img = imgDataRef.current;
      if (!img || img.width !== grid.width || img.height !== grid.height) {
        img = offCtx.createImageData(grid.width, grid.height);
        imgDataRef.current = img;
      }
      const data = img.data;
      const logOdds = grid.logOdds;
      const gw = grid.width;
      const gh = grid.height;
      for (let gy = 0; gy < gh; gy++) {
        const srcRow = gy * gw;
        const dstRow = (gh - 1 - gy) * gw;
        for (let gx = 0; gx < gw; gx++) {
          const val = logOdds[srcRow + gx];
          const p = (dstRow + gx) * 4;
          if (val > 0.2) {
            data[p] = 2;
            data[p + 1] = 6;
            data[p + 2] = 23;
          } else if (val < -0.05) {
            data[p] = 226;
            data[p + 1] = 232;
            data[p + 2] = 240;
          } else {
            data[p] = 100;
            data[p + 1] = 116;
            data[p + 2] = 139;
          }
          data[p + 3] = 255;
        }
      }
      offCtx.putImageData(img, 0, 0);
      ctx.imageSmoothingEnabled = false;
      ctx.drawImage(off, 0, 0, w, h);
    }

    // In Nav2 mode, also draw subtle blueprint overlay of walls & dynamic obstacles for goal clicking
    if (mode === 'nav2') {
      ctx.fillStyle = 'rgba(15, 23, 42, 0.52)';
      for (const b of world.boxes) {
        const x1 = toSx(b.x - b.sx * 0.5);
        const y1 = toSy(b.y + b.sy * 0.5);
        const bw = (b.sx / extent) * w;
        const bh = (b.sy / extent) * h;
        ctx.fillRect(x1, y1, Math.max(1.5, bw), Math.max(1.5, bh));
      }
      for (const c of world.cylinders) {
        ctx.beginPath();
        ctx.arc(toSx(c.x), toSy(c.y), Math.max(2, (c.radius / extent) * w), 0, Math.PI * 2);
        ctx.fill();
      }
    }

    // Dynamic obstacles
    ctx.fillStyle = '#e11d48';
    for (const d of dynamicObstacles) {
      ctx.beginPath();
      ctx.arc(toSx(d.x), toSy(d.y), Math.max(3, (d.radius / extent) * w), 0, Math.PI * 2);
      ctx.fill();
    }

    // Planned Nav2 global path
    if (navPath.length > 1) {
      ctx.strokeStyle = '#eab308';
      ctx.lineWidth = 2.2;
      ctx.beginPath();
      ctx.moveTo(toSx(navPath[0].x), toSy(navPath[0].y));
      for (let i = 1; i < navPath.length; i++) {
        ctx.lineTo(toSx(navPath[i].x), toSy(navPath[i].y));
      }
      ctx.stroke();
    }

    // Goal crosshair
    if (navGoal) {
      const gx = toSx(navGoal.x);
      const gy = toSy(navGoal.y);
      ctx.strokeStyle = '#facc15';
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.arc(gx, gy, 5.5, 0, Math.PI * 2);
      ctx.stroke();
      ctx.beginPath();
      ctx.moveTo(gx - 8, gy);
      ctx.lineTo(gx + 8, gy);
      ctx.moveTo(gx, gy - 8);
      ctx.lineTo(gx, gy + 8);
      ctx.stroke();
    }

    // Detected exploration frontier clusters (cyan dots)
    if (grid.frontiers.length > 0) {
      ctx.fillStyle = '#06b6d4';
      for (let i = 0; i < grid.frontiers.length; i++) {
        const f = grid.frontiers[i];
        ctx.beginPath();
        ctx.arc(toSx(f.x), toSy(f.y), i === 0 ? 4.2 : 2.8, 0, Math.PI * 2);
        ctx.fill();
      }
    }

    // Start marker (green S) & Finish marker (gold F) when not strictly following
    if (!followActive) {
      const sx = toSx(startPoint.x);
      const sy = toSy(startPoint.y);
      ctx.fillStyle = '#059669';
      ctx.beginPath();
      ctx.arc(sx, sy, 8, 0, Math.PI * 2);
      ctx.fill();
      ctx.strokeStyle = '#ecfdf5';
      ctx.lineWidth = 1.5;
      ctx.stroke();
      ctx.fillStyle = '#ffffff';
      ctx.font = 'bold 9px ui-sans-serif, system-ui, sans-serif';
      ctx.textAlign = 'center';
      ctx.textBaseline = 'middle';
      ctx.fillText('S', sx, sy + 0.5);

      const fx = toSx(finishPoint.x);
      const fy = toSy(finishPoint.y);
      ctx.fillStyle = '#f59e0b';
      ctx.beginPath();
      ctx.arc(fx, fy, 8, 0, Math.PI * 2);
      ctx.fill();
      ctx.strokeStyle = '#0f172a';
      ctx.lineWidth = 1.5;
      ctx.stroke();
      ctx.fillStyle = '#0f172a';
      ctx.fillText('F', fx, fy + 0.5);
    }

    // Character tracking tether & violet P marker
    if (characterPos) {
      const px = toSx(characterPos.x);
      const py = toSy(characterPos.y);
      if (followActive) {
        ctx.save();
        ctx.setLineDash([4, 3]);
        ctx.strokeStyle = '#a78bfa';
        ctx.lineWidth = 1.6;
        ctx.beginPath();
        ctx.moveTo(toSx(state.x), toSy(state.y));
        ctx.lineTo(px, py);
        ctx.stroke();
        ctx.restore();
      }
      ctx.fillStyle = '#7c3aed';
      ctx.beginPath();
      ctx.arc(px, py, 7.5, 0, Math.PI * 2);
      ctx.fill();
      ctx.strokeStyle = '#f5f3ff';
      ctx.lineWidth = 1.5;
      ctx.stroke();
      ctx.fillStyle = '#ffffff';
      ctx.font = 'bold 9px ui-sans-serif, system-ui, sans-serif';
      ctx.textAlign = 'center';
      ctx.textBaseline = 'middle';
      ctx.fillText('P', px, py + 0.5);
    }

    // Robot pose arrow
    const rx = toSx(state.x);
    const ry = toSy(state.y);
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
  }, [mode, scanTick, robotStateRef, occupancyGridRef, world, startPoint, finishPoint, dynamicObstacles, navPath, navGoal, characterPos, followActive]);

  const handleClick = (e: React.MouseEvent<HTMLCanvasElement>) => {
    if (!onSelectGoal || mode === 'scan') return;
    const rect = e.currentTarget.getBoundingClientRect();
    const nx = (e.clientX - rect.left) / rect.width;
    const ny = (e.clientY - rect.top) / rect.height;
    const grid = occupancyGridRef.current;
    const extent = grid.width * grid.cellSize;
    const wx = grid.originX + nx * extent;
    const wy = grid.originY + (1 - ny) * extent;
    onSelectGoal({ x: wx, y: wy });
  };

  return (
    <canvas
      ref={canvasRef}
      width={220}
      height={220}
      onClick={handleClick}
      className={`w-full aspect-square rounded-lg border border-slate-700/80 bg-slate-950 block ${
        mode === 'scan' ? '' : 'cursor-crosshair'
      }`}
      title={mode === 'scan' ? '2D LaserScan' : 'Click anywhere to send Nav2 goal'}
    />
  );
}
