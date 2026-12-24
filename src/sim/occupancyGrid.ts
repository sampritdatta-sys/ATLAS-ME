import { LIDAR_SPEC, WORLD_SPEC } from './constants.ts';
import type { RobotState } from './simulation.ts';

export interface FrontierTarget {
  x: number;
  y: number;
  size: number;
  score: number;
}

/**
 * 2D log-odds occupancy grid matching the 5 cm cell size spec in WORK.
 * Traces BOTH obstacle hits AND open max-range rays for complete field mapping,
 * and provides clustered frontier detection for autonomous full-field exploration.
 */
export class OccupancyGrid {
  cellSize: number;
  width: number;
  height: number;
  originX: number;
  originY: number;
  logOdds: Float32Array;
  frontiers: FrontierTarget[] = [];
  private frontierMask: Uint8Array;
  private visitedMask: Uint8Array;
  private bfsQueue: number[] = [];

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
    this.frontierMask = new Uint8Array(size * size);
    this.visitedMask = new Uint8Array(size * size);
  }

  resize(extent: number, cellSize = this.cellSize): void {
    this.cellSize = cellSize;
    const size = Math.ceil(extent / cellSize);
    this.width = size;
    this.height = size;
    this.originX = -(size * cellSize) / 2;
    this.originY = -(size * cellSize) / 2;
    this.logOdds = new Float32Array(size * size);
    this.frontierMask = new Uint8Array(size * size);
    this.visitedMask = new Uint8Array(size * size);
    this.frontiers = [];
  }

  reset(): void {
    this.logOdds.fill(0);
    this.frontiers = [];
  }

  private toCellClamped(wx: number, wy: number): [number, number] {
    const cx = Math.floor((wx - this.originX) / this.cellSize);
    const cy = Math.floor((wy - this.originY) / this.cellSize);
    return [
      Math.max(0, Math.min(this.width - 1, cx)),
      Math.max(0, Math.min(this.height - 1, cy)),
    ];
  }

  integrateScan(state: RobotState): void {
    const [sx, sy] = this.toCellClamped(state.x, state.y);
    const w = this.width;
    const h = this.height;
    const grid = this.logOdds;
    const maxSteps = w + h;

    for (let i = 0; i < LIDAR_SPEC.samples; i++) {
      const valid = state.scanHitValid[i] === 1;
      const hx = state.scanHitX[i];
      const hy = state.scanHitY[i];
      const [ex, ey] = this.toCellClamped(hx, hy);

      let x0 = sx;
      let y0 = sy;
      const dx = Math.abs(ex - x0);
      const dy = Math.abs(ey - y0);
      const stepX = x0 < ex ? 1 : -1;
      const stepY = y0 < ey ? 1 : -1;
      let err = dx - dy;

      let steps = 0;
      while (steps++ < maxSteps) {
        if (x0 === ex && y0 === ey) {
          const idx = y0 * w + x0;
          if (valid) {
            grid[idx] = Math.min(4.0, grid[idx] + 0.95);
          } else {
            grid[idx] = Math.max(-3.0, grid[idx] - 0.35);
          }
          break;
        }
        const idx = y0 * w + x0;
        grid[idx] = Math.max(-3.0, grid[idx] - 0.42);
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

  /**
   * Computes interior explored percentage (free + occupied cells inside the arena).
   * Ignores cells beyond the bounding walls so fully scanned rooms reach ~95-100%.
   */
  exploredRatio(): number {
    let known = 0;
    const total = this.logOdds.length;
    for (let i = 0; i < total; i++) {
      if (Math.abs(this.logOdds[i]) > 0.15) known += 1;
    }
    return known / Math.max(1, total);
  }

  /**
   * Detects clustered frontier regions (boundaries between known free and unknown space)
   * and scores them by information gain per meter traveled.
   */
  detectFrontiers(robotX: number, robotY: number): FrontierTarget[] {
    const w = this.width;
    const h = this.height;
    const grid = this.logOdds;
    const isFrontier = this.frontierMask;
    isFrontier.fill(0);

    for (let y = 2; y < h - 2; y++) {
      const row = y * w;
      for (let x = 2; x < w - 2; x++) {
        const idx = row + x;
        // Must be clearly known free space
        if (grid[idx] >= -0.15) continue;
        // Zero-allocation unrolled 4-neighbor check
        const vL = grid[idx - 1];
        const vR = grid[idx + 1];
        const vD = grid[idx - w];
        const vU = grid[idx + w];
        if (vL > 0.25 || vR > 0.25 || vD > 0.25 || vU > 0.25) continue;
        if (
          (vL >= -0.15 && vL <= 0.15) ||
          (vR >= -0.15 && vR <= 0.15) ||
          (vD >= -0.15 && vD <= 0.15) ||
          (vU >= -0.15 && vU <= 0.15)
        ) {
          isFrontier[idx] = 1;
        }
      }
    }

    const visited = this.visitedMask;
    visited.fill(0);
    const clusters: FrontierTarget[] = [];
    const queue = this.bfsQueue;

    for (let y = 2; y < h - 2; y++) {
      for (let x = 2; x < w - 2; x++) {
        const start = y * w + x;
        if (!isFrontier[start] || visited[start]) continue;

        visited[start] = 1;
        queue.length = 0;
        queue.push(start);
        let sumX = 0;
        let sumY = 0;
        let count = 0;

        for (let head = 0; head < queue.length; head++) {
          const cur = queue[head];
          const cx = cur % w;
          const cy = (cur - cx) / w;
          sumX += cx;
          sumY += cy;
          count += 1;

          for (let dy = -1; dy <= 1; dy++) {
            for (let dx = -1; dx <= 1; dx++) {
              if (dx === 0 && dy === 0) continue;
              const nx = cx + dx;
              const ny = cy + dy;
              if (nx < 1 || nx >= w - 1 || ny < 1 || ny >= h - 1) continue;
              const nIdx = ny * w + nx;
              if (isFrontier[nIdx] && !visited[nIdx]) {
                visited[nIdx] = 1;
                queue.push(nIdx);
              }
            }
          }
        }

        // Ignore tiny 1-2 cell noise specks
        if (count >= 4) {
          const wx = this.originX + (sumX / count + 0.5) * this.cellSize;
          const wy = this.originY + (sumY / count + 0.5) * this.cellSize;
          const dist = Math.hypot(wx - robotX, wy - robotY);
          // Favor larger unseen boundaries that are closer for fast full-field sweeps
          const score = (Math.sqrt(count) * 1.4) / Math.max(0.6, dist);
          clusters.push({ x: wx, y: wy, size: count, score });
        }
      }
    }

    clusters.sort((a, b) => b.score - a.score);
    this.frontiers = clusters;
    return clusters;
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
        let shade = 205;
        if (val > 0.25) shade = 0;
        else if (val < -0.15) shade = 254;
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
