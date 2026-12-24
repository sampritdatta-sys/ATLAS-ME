import { useEffect, useRef } from 'react';
import type { PidSample } from '../sim/pidController.ts';

interface PidChartProps {
  history: PidSample[];
}

export function PidChart({ history }: PidChartProps) {
  const canvasRef = useRef<HTMLCanvasElement | null>(null);

  useEffect(() => {
    const canvas = canvasRef.current;
    if (!canvas) return;
    const ctx = canvas.getContext('2d');
    if (!ctx) return;

    const w = canvas.width;
    const h = canvas.height;
    ctx.fillStyle = '#070d19';
    ctx.fillRect(0, 0, w, h);

    // Zero line
    const midY = h / 2;
    ctx.strokeStyle = 'rgba(100, 116, 139, 0.35)';
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.moveTo(0, midY);
    ctx.lineTo(w, midY);
    ctx.stroke();

    // Grid lines
    ctx.strokeStyle = 'rgba(71, 85, 105, 0.2)';
    for (const frac of [0.25, 0.75]) {
      ctx.beginPath();
      ctx.moveTo(0, h * frac);
      ctx.lineTo(w, h * frac);
      ctx.stroke();
    }

    const maxRpm = 140;
    const toY = (rpm: number) => midY - (Math.max(-maxRpm, Math.min(maxRpm, rpm)) / maxRpm) * (h * 0.44);

    if (history.length > 1) {
      const dx = w / Math.max(1, 99);
      const offset = Math.max(0, 100 - history.length);

      const drawSeries = (getter: (s: PidSample) => number, color: string, dashed = false) => {
        ctx.save();
        ctx.strokeStyle = color;
        ctx.lineWidth = dashed ? 1.4 : 2;
        if (dashed) ctx.setLineDash([4, 3]);
        ctx.beginPath();
        history.forEach((s, i) => {
          const x = (offset + i) * dx;
          const y = toY(getter(s));
          if (i === 0) ctx.moveTo(x, y);
          else ctx.lineTo(x, y);
        });
        ctx.stroke();
        ctx.restore();
      };

      drawSeries((s) => s.targetLeftRpm, '#94a3b8', true);
      drawSeries((s) => s.actualLeftRpm, '#38bdf8', false);
      drawSeries((s) => s.actualRightRpm, '#34d399', false);
    }

    ctx.font = '10px ui-monospace, monospace';
    ctx.fillStyle = '#94a3b8';
    ctx.fillText('Target', 6, 13);
    ctx.fillStyle = '#38bdf8';
    ctx.fillText('L Actual', 52, 13);
    ctx.fillStyle = '#34d399';
    ctx.fillText('R Actual', 108, 13);
  }, [history]);

  return (
    <canvas
      ref={canvasRef}
      width={360}
      height={118}
      className="w-full h-[118px] rounded-lg border border-slate-800 bg-slate-950 block"
    />
  );
}
