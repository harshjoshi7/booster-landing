// Small builder for conic programs, solved with Clarabel (WebAssembly). Mirrors boosterlanding/conic.py.
// A row is a flat array [index, coefficient, index, coefficient, ...].
import init, { solve as clarabel } from "../vendor/clarabel/clarabel_wasm.js";

export const loadSolver = (source) => init(source === undefined ? undefined : { module_or_path: source });

export class Conic {
  constructor(n) {
    this.n = n;
    this.p = new Float64Array(n);
    this.q = new Float64Array(n);
    this.eqs = [];
    this.les = [];
    this.socs = [];
  }
  eq(row, rhs) { this.eqs.push([row, rhs]); }          // row . x = rhs
  le(row, rhs) { this.les.push([row, rhs]); }          // row . x <= rhs
  soc(exprs) { this.socs.push(exprs); }                // ||(e1, e2, ...)|| <= e0, each e = [row, constant]

  solve(tol = 1e-8) {
    const n = this.n, count = new Uint32Array(n + 1), b = [];
    const each = (f) => {
      let i = 0;
      for (const [row, rhs] of this.eqs) f(row, i++, 1, rhs);
      for (const [row, rhs] of this.les) f(row, i++, 1, rhs);
      for (const c of this.socs) for (const [row, k] of c) f(row, i++, -1, k);
      return i;
    };
    const m = each((row, i, sign, rhs) => {
      b.push(rhs);
      for (let j = 0; j < row.length; j += 2) count[row[j] + 1]++;
    });
    for (let j = 0; j < n; j++) count[j + 1] += count[j];
    const at = count.slice(), idx = new Uint32Array(count[n]), val = new Float64Array(count[n]);
    each((row, i, sign) => {
      for (let j = 0; j < row.length; j += 2) {
        const k = at[row[j]]++;
        idx[k] = i;
        val[k] = sign * row[j + 1];
      }
    });
    const pc = Uint32Array.from({ length: n + 1 }, (_, i) => i), pi = Uint32Array.from({ length: n }, (_, i) => i);
    const cones = { zero: this.eqs.length, nonneg: this.les.length, soc: this.socs.map((c) => c.length), exp: 0, power: [] };
    const r = clarabel(pc, pi, this.p, this.q, count, idx, val, new Float64Array(b), n, m, JSON.stringify(cones),
      JSON.stringify({ verbose: false, max_iter: 200, time_limit: 1e10, tol_gap_abs: tol, tol_gap_rel: tol }));
    return [r.status === "optimal" ? r.x : null, r.status];
  }
}
