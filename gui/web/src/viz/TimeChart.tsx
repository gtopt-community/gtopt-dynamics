// SPDX-License-Identifier: AGPL-3.0-or-later OR LicenseRef-gtopt-commercial
/** One uPlot time chart: one y axis, 2 px lines, synced crosshair, live legend. */

import { useEffect, useRef } from "react";
import uPlot from "uplot";
import "uplot/dist/uPlot.min.css";

import { tickLabel } from "./status";

export interface Series {
  label: string;
  colour: string;
  values: ArrayLike<number>;
  dash?: number[];
}

interface Props {
  title: string;
  unit: string;
  t: ArrayLike<number>;
  series: Series[];
  height?: number;
  sync?: string;
  marker?: number | null;
  onPick?(t: number): void;
  /** draw y = 0 as a baseline (signed quantities: errors) */
  zero?: boolean;
  /** shade ±band around 0 (a tolerance) */
  band?: number | null;
  /** labelled points (e.g. the largest error) */
  points?: { t: number; v: number; label: string }[];
}

function ink(el: HTMLElement, name: string, fallback: string) {
  return getComputedStyle(el).getPropertyValue(name).trim() || fallback;
}

export function TimeChart({ title, unit, t, series, height = 220, sync = "stab", marker = null, onPick, zero = false, band = null, points }: Props) {
  const box = useRef<HTMLDivElement>(null);
  const plot = useRef<uPlot | null>(null);
  const markerRef = useRef(marker);
  const pickRef = useRef(onPick);
  const decor = useRef({ zero, band, points });
  useEffect(() => {
    decor.current = { zero, band, points };
    plot.current?.redraw(false);
  }, [zero, band, points]);
  useEffect(() => {
    markerRef.current = marker;
    pickRef.current = onPick;
    plot.current?.redraw(false);
  }, [marker, onPick]);

  useEffect(() => {
    const el = box.current;
    if (!el) return;
    const text = ink(el, "--ink-2", "#666");
    const grid = ink(el, "--rule", "#e6e6e6");
    const ink1 = ink(el, "--ink", "#111");
    const surface = ink(el, "--bg", "#fff");
    const baseline = ink(el, "--ink-2", "#999");
    const bandFill = "rgba(128,128,128,0.14)";
    const opts: uPlot.Options = {
      width: Math.max(200, el.clientWidth),
      height,
      cursor: { sync: { key: sync }, drag: { x: true, y: false } },
      legend: { live: true },
      scales: { x: { time: false } },
      axes: [
        { stroke: text, grid: { stroke: grid, width: 1 }, ticks: { stroke: grid }, label: "time (s)", labelSize: 18 },
        { stroke: text, grid: { stroke: grid, width: 1 }, ticks: { stroke: grid }, label: unit, labelSize: 18, size: 58, values: (_u, splits) => splits.map(tickLabel) },
      ],
      series: [
        { label: "t (s)", value: (_u, v) => (v === null ? "—" : v.toFixed(3)) },
        ...series.map((s) => ({
          label: s.label,
          stroke: s.colour,
          width: 2,
          dash: s.dash,
          points: { show: false },
          value: (_u: uPlot, v: number | null) => (v === null ? "—" : v.toPrecision(5)),
        })),
      ],
      hooks: {
        drawClear: [
          (u) => {
            const { band: b } = decor.current;
            if (!b || !(b > 0)) return;
            const ctx = u.ctx;
            const top = u.bbox.top;
            const bottom = u.bbox.top + u.bbox.height;
            const clamp = (y: number) => Math.min(bottom, Math.max(top, y));
            const y0 = clamp(u.valToPos(b, "y", true));
            const y1 = clamp(u.valToPos(-b, "y", true));
            ctx.save();
            ctx.fillStyle = bandFill;
            ctx.fillRect(u.bbox.left, Math.min(y0, y1), u.bbox.width, Math.abs(y1 - y0));
            ctx.restore();
          },
        ],
        draw: [
          (u) => {
            const { zero: z, points: pts } = decor.current;
            const ctx = u.ctx;
            const dpr = devicePixelRatio || 1;
            ctx.save();
            if (z) {
              const y = Math.round(u.valToPos(0, "y", true));
              ctx.strokeStyle = baseline;
              ctx.lineWidth = dpr;
              ctx.beginPath();
              ctx.moveTo(u.bbox.left, y);
              ctx.lineTo(u.bbox.left + u.bbox.width, y);
              ctx.stroke();
            }
            for (const p of pts ?? []) {
              const x = u.valToPos(p.t, "x", true);
              const y = u.valToPos(p.v, "y", true);
              ctx.beginPath();
              ctx.arc(x, y, 5 * dpr, 0, 2 * Math.PI);
              ctx.fillStyle = series[0]?.colour ?? text;
              ctx.strokeStyle = surface;
              ctx.lineWidth = 2 * dpr;
              ctx.fill();
              ctx.stroke();
              ctx.fillStyle = ink1;
              ctx.font = `${12 * dpr}px system-ui, sans-serif`;
              const right = x > u.bbox.left + u.bbox.width * 0.7;
              ctx.textAlign = right ? "right" : "left";
              ctx.fillText(p.label, x + (right ? -9 : 9) * dpr, y - 8 * dpr);
            }
            ctx.restore();
          },
          (u) => {
            const m = markerRef.current;
            if (m === null) return;
            const x = Math.round(u.valToPos(m, "x", true));
            const ctx = u.ctx;
            ctx.save();
            ctx.strokeStyle = text;
            ctx.lineWidth = 1;
            ctx.setLineDash([3, 3]);
            ctx.beginPath();
            ctx.moveTo(x, u.bbox.top);
            ctx.lineTo(x, u.bbox.top + u.bbox.height);
            ctx.stroke();
            ctx.restore();
          },
        ],
      },
    };
    const data: uPlot.AlignedData = [Array.from(t), ...series.map((s) => Array.from(s.values))];
    const u = new uPlot(opts, data, el);
    plot.current = u;
    const click = () => {
      const idx = u.cursor.idx;
      const xs = u.data[0];
      if (idx !== null && idx !== undefined && pickRef.current) pickRef.current(xs[idx] ?? 0);
    };
    u.over.addEventListener("click", click);
    const ro = new ResizeObserver(() => u.setSize({ width: Math.max(200, el.clientWidth), height }));
    ro.observe(el);
    return () => {
      ro.disconnect();
      u.over.removeEventListener("click", click);
      u.destroy();
      plot.current = null;
    };
  }, [t, series, unit, height, sync]);

  return (
    <figure className="chart">
      <figcaption>{title}</figcaption>
      <div ref={box} className="chart-box" />
    </figure>
  );
}
