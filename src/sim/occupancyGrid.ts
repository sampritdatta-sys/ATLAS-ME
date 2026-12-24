import { LIDAR_SPEC, WORLD_SPEC } from './constants.ts';
import type { RobotState } from './simulation.ts';

/**
 * Simple 2D log-odds occupancy grid matching the 5 cm cell size spec in WORK.
 * Cell values: -1 unknown, 0 free, 100 occupied (ROS nav_msgs/OccupancyGrid convention).
 */
export class OccupancyGrid {
  readonly cellSize: number;
  readonly width: number;
  readonly height: number;
  readonly originX: number;
  readonly originY: number;
  readonly logOdds: Float32Array;

  constructor(cellSize = WORLD_SPEC.mapCellSize, extent = WORLD_SPEC.mapExtent) {
    this.cellSize = cellSize;
    const size = Math.ceil(extent / cellSize);
    this.width = size;
    this.height = size;
    this.originX = -(size * cellSize) / 2;
    this.originY = -(size * cellSize) / 2;
    this.logOdds = new Float32Array(size * size);
  }

  reset(): void {
    this.logOdds.fill(0);
  }

  private toCell(wx: number, wy: number): [number, number] | null {
    const cx = Math.floor((wx - this.originX) / this.cellSize);
    const cy = Math.floor((wy - this.originY) / this.cellSize);
    if (cx < 0 || cx >= this.width || cy < 0 || cy >= this.height) return null;
    return [cx, cy];
  }

  integrateScan(state: RobotState): void {
    const startCell = this.toCell(state.x, state.y);
    if (!startCell) return;
    const [sx, sy] = startCell;

    for (let i = 0; i < LIDAR_SPEC.samples; i++) {
      if (!state.scanHitValid[i]) continue;
      const hx = state.scanHitX[i];
      const hy = state.scanHitY[i];
      const endCell = this.toCell(hx, hy);
      if (!endCell) continue;
      const [ex, ey] = endCell;

      // Bresenham line trace marking free cells before the hit
      let x0 = sx;
      let y0 = sy;
      const dx = Math.abs(ex - x0);
      const dy = Math.abs(ey - y0);
      const stepX = x0 < ex ? 1 : -1;
      const stepY = y0 < ey ? 1 : -1;
      let err = dx - dy;

      let steps = 0;
      const maxSteps = this.width + this.height;
      while (steps++ < maxSteps) {
        if (x0 === ex && y0 === ey) {
          const idx = y0 * this.width + x0;
          this.logOdds[idx] = Math.min(4.0, this.logOdds[idx] + 0.9);
          break;
        }
        if (x0 >= 0 && x0 < this.width && y0 >= 0 && y0 < this.height) {
          const idx = y0 * this.width + x0;
          this.logOdds[idx] = Math.max(-3.0, this.logOdds[idx] - 0.35);
        }
        const e2 = 2 * err;
        if (e2 > -dy) {
          err -= dy;
          x0 += stepX;
        }
        if (e2 < dx) {
          err += dx;
          y0 += stepY;
        }
      }
    }
  }
}
