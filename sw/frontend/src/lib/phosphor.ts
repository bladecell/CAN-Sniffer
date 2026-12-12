// "Phosphor" background: a full honeycomb of filled cells, most dim and a few glowing, like a lit display. Absolute
// coordinates, so the pattern does not depend on the window size. The slider glides each cell to a new brightness.
import { hash, morph } from "./soundWave";

export type PhosphorOpts = {
  width: number; height: number; seed: number;
  phase: number; // continuous morph, see soundWave.morph
  side: number; // cell side, px
  bgColor: string; bgColor2: string; lineColor: string;
  opacity: number; // brightness of the brightest cells
  density?: number; // multiplier on the cell count, 1 = designed
};

const SQ3 = 1.7321;
const LEVELS = 6;
const r1 = (n: number) => Math.round(n * 10) / 10;

export function phosphorSvg(o: PhosphorOpts): string {
  const side = Math.max(8, o.side / Math.sqrt(o.density ?? 1)), w = SQ3 * side;
  const cols = Math.ceil(o.width / w) + 1, rows = Math.ceil(o.height / (1.5 * side) + 0.5) + 1;
  const corners = [[0, -side], [w / 2, -side / 2], [w / 2, side / 2], [0, side], [-w / 2, side / 2], [-w / 2, -side / 2]];
  const paths: string[] = Array(LEVELS).fill("");
  for (let f = 0; f < cols; f++) for (let e = 0; e < rows; e++) {
    const v = morph(o.phase, (z) => hash(f * 4099 + e, o.seed + z * 31));
    const lvl = Math.min(LEVELS - 1, Math.floor(v ** 3 * LEVELS)); // cubed: most cells stay dim
    const cx = w * f + (e % 2) * (w / 2), cy = 1.5 * side * e;
    paths[lvl] += `M${corners.map(([dx, dy]) => `${r1(cx + dx)} ${r1(cy + dy)}`).join("L")}z`;
  }
  const cells = paths.map((d, i) => d && `<path d="${d}" fill-opacity="${r1(((i + 0.5) / LEVELS) * o.opacity * 100) / 100}"/>`).join("");
  return `<svg xmlns="http://www.w3.org/2000/svg" width="${o.width}" height="${o.height}" viewBox="0 0 ${o.width} ${o.height}">` +
    `<defs><linearGradient id="g" x1="0" y1="0" x2="1" y2="1"><stop offset="0" stop-color="${o.bgColor}"/><stop offset="1" stop-color="${o.bgColor2}"/></linearGradient></defs>` +
    `<rect width="100%" height="100%" fill="url(#g)"/>` +
    `<g fill="${o.lineColor}" stroke="${o.bgColor}" stroke-width="${r1(Math.max(1, side / 14))}" stroke-linejoin="round">${cells}</g></svg>`;
}
