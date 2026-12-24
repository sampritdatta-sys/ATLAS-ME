import { LIDAR_SPEC, WORLD_SPEC } from './constants.ts';
import type { RobotState } from './simulation.ts';

/**
 * 2D log-odds occupancy grid matching the 5 cm cell size spec in WORK.
 * ROS map_server convention: white (254) = free, black (0) = occupied, gray (205) = unknown.
 */
export class OccupancyGrid {
  cellSize: number;
  width: number;
  height: number;
  originX: number;
  originY: number;
  logOdds: Float32Array;

  constructor(
    cellSize: number = WORLD_SPEC.mapCellSize,
    extent: number = WORLD_SPEC.mapExtent
  ) {
    this.cellSize = cellSize;
    const size = Math.ceil(extent / cellSize);
    this.width = size;
    this.height = size;
    this.originX = -(size * cellSize) / 2;
    this.originY = -(size * cellSize) / 2;
    this.logOdds = new Float32Array(size * size);
  }

  resize(extent: number, cellSize = this.cellSize): void {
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

  exploredRatio(): number {
    let known = 0;
    for (let i = 0; i < this.logOdds.length; i++) {
      if (Math.abs(this.logOdds[i]) > 0.15) known += 1;
    }
    return known / Math.max(1, this.logOdds.length);
  }

  exportMapYaml(imageFileName = 'atlas_map.png'): string {
    return [
      `image: ${imageFileName}`,
      `mode: trinary`,
      `resolution: ${this.cellSize.toFixed(3)}`,
      `origin: [${this.originX.toFixed(3)}, ${this.originY.toFixed(3)}, 0.0]`,
      `negate: 0`,
      `occupied_thresh: 0.65`,
      `free_thresh: 0.25`,
      '',
    ].join('\n');
  }

  async exportMapPngBlob(): Promise<Blob | null> {
    const canvas = document.createElement('canvas');
    canvas.width = this.width;
    canvas.height = this.height;
    const ctx = canvas.getContext('2d');
    if (!ctx) return null;
    const img = ctx.createImageData(this.width, this.height);
    for (let gy = 0; gy < this.height; gy++) {
      for (let gx = 0; gx < this.width; gx++) {
        const val = this.logOdds[gy * this.width + gx];
        let shade = 205; // unknown
        if (val > 0.25) shade = 0; // occupied
        else if (val < -0.15) shade = 254; // free
        // Flip Y so top of image corresponds to +Y in ROS world
        const py = this.height - 1 - gy;
        const idx = (py * this.width + gx) * 4;
        img.data[idx] = shade;
        img.data[idx + 1] = shade;
        img.data[idx + 2] = shade;
        img.data[idx + 3] = 255;
      }
    }
    ctx.putImageData(img, 0, 0);
    return new Promise((resolve) => canvas.toBlob(resolve, 'image/png'));
  }
}
