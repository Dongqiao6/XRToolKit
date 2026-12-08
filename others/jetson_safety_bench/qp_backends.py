"""Persistent CPU QP adapters for a common two-sided benchmark matrix."""

from dataclasses import dataclass
from importlib.metadata import version
from time import perf_counter_ns

import numpy as np


N = 14
TOL = 1e-7
FEASIBILITY_TOL = 1e-5
SENTINEL = 1e9


@dataclass
class Solution:
    x: object
    y: object
    solved: bool
    status: str
    update_ns: int
    solve_ns: int
    native_solve_ns: float | None = None


class OSQP:
    def __init__(self, P, matrix, lo, hi):
        import osqp
        from scipy.sparse import csc_matrix

        count = matrix.shape[0] - N
        rows = np.concatenate([np.r_[axis, np.arange(N, N + count)] for axis in range(N)])
        indptr = np.arange(N + 1) * (count + 1)
        self.ax = np.empty((N, count + 1), dtype=np.float64)
        self.ax[:, 0] = 1.0
        self.ax[:, 1:] = matrix[N:].T
        self.qp = osqp.OSQP(algebra="builtin")
        self.qp.setup(P=csc_matrix(np.triu(P)), q=np.zeros(N),
                      A=csc_matrix((self.ax.ravel(), rows, indptr), shape=matrix.shape),
                      l=lo, u=hi, eps_abs=TOL, eps_rel=0.0, warm_starting=True,
                      max_iter=3000, check_termination=10, adaptive_rho_interval=25,
                      polishing=False, verbose=False)

    def run(self, c, matrix, lo, hi):
        t0 = perf_counter_ns()
        self.ax[:, 1:] = matrix[N:].T
        self.qp.update(Ax=self.ax.ravel(), q=c, l=lo, u=hi)
        t1 = perf_counter_ns()
        r = self.qp.solve(raise_error=False)
        t2 = perf_counter_ns()
        return Solution(r.x, r.y, r.info.status_val in (1, 2), r.info.status,
                        t1 - t0, t2 - t1, r.info.solve_time * 1e9)


class DAQP:
    def __init__(self, P, matrix, lo, hi):
        import daqp

        self.qp = daqp.Model()
        self.qp.settings = {**self.qp.settings, "primal_tol": TOL, "dual_tol": TOL, "iter_limit": 3000}
        status, _ = self.qp.setup(P, np.zeros(N), matrix[N:], hi, lo, np.zeros(len(lo), dtype=np.int32))
        if status < 0:
            raise ValueError(f"DAQP workspace setup failed ({status})")

    def run(self, c, matrix, lo, hi):
        t0 = perf_counter_ns()
        status = self.qp.update(f=c, A=matrix[N:], bupper=hi, blower=lo)
        t1 = perf_counter_ns()
        if status < 0:
            return Solution(None, None, False, f"update:{status}", t1 - t0, 0)
        x, _, flag, info = self.qp.solve()
        t2 = perf_counter_ns()
        return Solution(x, info.get("lam"), flag == 1, str(flag), t1 - t0, t2 - t1,
                        info.get("solve_time", 0.0) * 1e9)


class ProxQP:
    def __init__(self, P, matrix, lo, hi):
        from proxsuite import proxqp

        self.proxqp = proxqp
        self.P = P
        self.workspaces = {}

    def workspace(self, count, c, dense_rows, lb, ub, l_box, u_box):
        qp = self.workspaces.get(count)
        if qp is None:
            qp = self.proxqp.dense.QP(N, 0, count, True)
            qp.settings.eps_abs = TOL
            qp.settings.eps_rel = 0.0
            qp.settings.max_iter = 100
            qp.settings.initial_guess = self.proxqp.WARM_START_WITH_PREVIOUS_RESULT
            qp.init(H=self.P, g=c, C=dense_rows, l=lb, u=ub, l_box=l_box, u_box=u_box)
            self.workspaces[count] = qp
        else:
            qp.update(g=c, C=dense_rows, l=lb, u=ub, l_box=l_box, u_box=u_box, update_preconditioner=True)
        return qp

    def run(self, c, matrix, lo, hi):
        t0 = perf_counter_ns()
        count = int(np.count_nonzero(lo[N:] != -SENTINEL))
        bound = N + count
        qp = self.workspace(count, c, matrix[N:bound], lo[N:bound], hi[N:bound], lo[:N], hi[:N])
        t1 = perf_counter_ns()
        qp.solve()
        t2 = perf_counter_ns()
        r = qp.results
        y = np.zeros(len(lo))
        y[:N], y[N:bound] = r.z[count:], r.z[:count]
        return Solution(r.x, y, r.info.status == self.proxqp.PROXQP_SOLVED,
                        str(r.info.status), t1 - t0, t2 - t1)


class Quadprog:
    def __init__(self, P, matrix, lo, hi):
        import quadprog

        self.solve_qp = quadprog.solve_qp
        # The package accepts R^{-1} for P = R.T @ R to reuse factorization.
        self.inverse_factor = np.linalg.inv(np.linalg.cholesky(P).T)
        self.count = len(lo)

    def run(self, c, matrix, lo, hi):
        t0 = perf_counter_ns()
        finite_lower = np.flatnonzero(lo > -SENTINEL)
        finite_upper = np.flatnonzero(hi < SENTINEL)
        vectors = np.ascontiguousarray(np.concatenate((matrix[finite_lower], -matrix[finite_upper])).T)
        bounds = np.r_[lo[finite_lower], -hi[finite_upper]]
        t1 = perf_counter_ns()
        try:
            x, _, _, _, lagrange, _ = self.solve_qp(self.inverse_factor, -c, vectors, bounds, factorized=True)
        except ValueError as exc:
            return Solution(None, None, False, str(exc), t1 - t0, perf_counter_ns() - t1)
        t2 = perf_counter_ns()
        y = np.zeros(self.count)
        y[finite_lower] -= lagrange[:len(finite_lower)]
        y[finite_upper] += lagrange[len(finite_lower):]
        return Solution(x, y, True, "solved", t1 - t0, t2 - t1)


class BoxFastPath(OSQP):
    """Exact diagonal-box optimum when all other rows pass; otherwise OSQP."""

    def __init__(self, P, matrix, lo, hi):
        super().__init__(P, matrix, lo, hi)
        diagonal = np.diag(P)
        self.hessian = diagonal if np.array_equal(np.diag(diagonal), P) and np.all(diagonal > 0) else None
        self.shortcuts = 0

    def run(self, c, matrix, lo, hi):
        t0 = perf_counter_ns()
        if self.hessian is not None:
            x = np.clip(-c / self.hessian, lo[:N], hi[:N])
            yhat = matrix[N:] @ x
            if np.all(yhat >= lo[N:] - TOL) and np.all(yhat <= hi[N:] + TOL):
                y = np.zeros(len(lo))
                y[:N] = -(self.hessian * x + c)
                self.shortcuts += 1
                return Solution(x, y, True, "diagonal_box", 0, perf_counter_ns() - t0)
        t1 = perf_counter_ns()
        solved = super().run(c, matrix, lo, hi)
        solved.update_ns += t1 - t0
        return solved


BACKENDS = {"osqp": OSQP, "daqp": DAQP, "proxqp": ProxQP, "quadprog": Quadprog, "osqp_box": BoxFastPath}


def backend_version(name):
    return version({"proxqp": "proxsuite", "osqp_box": "osqp"}.get(name, name))


def check_solution(P, c, matrix, lo, hi, solution):
    """Measure all solved candidates against the same physical constraint rows."""
    x = solution.x
    if x is None or np.shape(x) != (N,) or not np.isfinite(x).all():
        return False, None, None, None
    denom = np.linalg.norm(x, ord=np.inf)
    if denom > SENTINEL:
        return False, None, None, None
    value = matrix @ x
    feasibility = float(max(0.0, (lo - value).max(), (value - hi).max()))
    accepted = solution.solved and feasibility <= FEASIBILITY_TOL
    if not accepted:
        return False, feasibility if solution.solved else None, None, None
    y = solution.y
    kkt = None if y is None or np.shape(y) != lo.shape else float(np.linalg.norm(P @ x + c + matrix.T @ y, ord=np.inf))
    objective = float(0.5 * x @ P @ x + c @ x)
    return accepted, feasibility, kkt, objective
