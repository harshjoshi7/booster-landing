"""Small builder for conic programs, solved with Clarabel.

    minimise  1/2 sum p_i x_i^2 + q'x
    subject to  rows of three kinds: equality, inequality, second-order cone.

A row is a dict {variable index: coefficient}. The browser uses the same builder
(web/js/conic.js), so both sides hand the solver the same problem.
"""
import clarabel
import numpy as np
from scipy import sparse


class Conic:
    def __init__(self, n):
        self.n = n
        self.p = np.zeros(n)
        self.q = np.zeros(n)
        self._eq, self._le, self._soc = [], [], []

    def eq(self, row, rhs):
        """row . x = rhs"""
        self._eq.append((row, rhs))

    def le(self, row, rhs):
        """row . x <= rhs"""
        self._le.append((row, rhs))

    def soc(self, exprs):
        """||(e1, e2, ...)|| <= e0, each e = (row, constant) meaning row . x + constant"""
        self._soc.append(exprs)

    def solve(self, tol=1e-8):
        rows, cols, vals, b = [], [], [], []
        i = 0
        for group in (self._eq, self._le):
            for row, rhs in group:
                for j, a in row.items():
                    rows.append(i), cols.append(j), vals.append(a)
                b.append(rhs)
                i += 1
        cones = [clarabel.ZeroConeT(len(self._eq))]
        if self._le:
            cones.append(clarabel.NonnegativeConeT(len(self._le)))
        for exprs in self._soc:
            for row, const in exprs:
                for j, a in row.items():
                    rows.append(i), cols.append(j), vals.append(-a)
                b.append(const)
                i += 1
            cones.append(clarabel.SecondOrderConeT(len(exprs)))
        A = sparse.csc_matrix((vals, (rows, cols)), shape=(i, self.n))
        s = clarabel.DefaultSettings()
        s.verbose = False
        s.tol_gap_abs = s.tol_gap_rel = s.tol_feas = tol
        sol = clarabel.DefaultSolver(sparse.diags(self.p, format="csc"), self.q, A, np.array(b, float), cones, s).solve()
        ok = str(sol.status) in ("Solved", "AlmostSolved")
        return (np.array(sol.x) if ok else None), str(sol.status)
