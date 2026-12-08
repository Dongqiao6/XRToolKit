"""Deadline-checked two-level QP with independently checked, synchronized braking."""

from dataclasses import dataclass
from time import perf_counter_ns

import numpy as np


N = 14
RESIDUAL_LIMIT = 1e-5
SOLVER_TOL = 1e-7
INACTIVE = 1e9
DEFAULT_ACCEL = np.r_[.85, 1.9, np.full(12, 3.8)]
NS_MS = 1e-6


@dataclass(frozen=True)
class Result:
    x: np.ndarray
    tier: int
    status: str
    backend: str | None
    residual: float | None
    validation_ms: float
    elapsed_ms: float
    slack: np.ndarray
    brake_ratio: float = 1.
    stop_ticks: int = 0
    stop_displacement: np.ndarray | None = None
    stop_hard_residual: float | None = None
    escalate: bool = False
    stop_margin: float | None = None
    update_ms: float = 0.
    solve_ms: float = 0.
    native_solve_ms: float = 0.
    attempts: tuple = ()


def residual(x, lo, hi, A, b):
    """Recheck original (not solver-scaled) rows and variable bounds."""
    if x is None or x.shape != lo.shape or not np.isfinite(x).all():
        return float('inf')
    return float(max(0., np.max(lo - x), np.max(x - hi), np.max(b - A @ x, initial=0.)))


def synchronized_brake(previous, step_limit, dt):
    """Scale all axes equally; displacement covers the remaining command steps."""
    stretch = float(np.max(np.abs(previous) / step_limit))
    if stretch <= 1.:
        return np.zeros_like(previous), 0., int(stretch > 0.), np.zeros_like(previous)
    steps = int(np.ceil(stretch))
    ratio = 1. - 1. / stretch
    # Sum the nonzero commands u[k] = (1-k/stretch) u[0], k>0.
    displacement = np.abs(previous) * dt * (steps - 1) * (1. - steps / (2. * stretch))
    return previous * ratio, ratio, steps, displacement


class _Workspace:
    def __init__(self, name, P, rows, budget_s):
        self.name = name
        self.dim = n = P.shape[0]
        self.rows = rows
        self.budget_s = budget_s
        self.A = np.zeros((rows, n))
        self.lo = np.r_[np.full(n, -1.), np.full(rows, -INACTIVE)]
        self.hi = np.r_[np.ones(n), np.full(rows, INACTIVE)]
        if name == 'daqp':
            import daqp

            self.qp = daqp.Model()
            self.settings = {**self.qp.settings, 'primal_tol': SOLVER_TOL, 'dual_tol': SOLVER_TOL,
                             'iter_limit': 400, 'time_limit': budget_s}
            self.qp.settings = self.settings
            status, _ = self.qp.setup(P, np.zeros(n), self.A, self.hi, self.lo,
                                      np.zeros(n + rows, dtype=np.int32))
            if status < 0:
                raise ValueError(f'daqp setup failed ({status})')
        elif name == 'osqp':
            import osqp
            from scipy.sparse import csc_matrix

            self.values = np.zeros((n, rows + 1))
            self.values[:, 0] = 1.
            indices = np.concatenate([np.r_[i, np.arange(n, n+rows)] for i in range(n)])
            ptr = np.arange(n+1) * (rows+1)
            csc = csc_matrix((self.values.ravel(), indices, ptr), shape=(n+rows, n))
            self.qp = osqp.OSQP(algebra='builtin')
            self.qp.setup(P=csc_matrix(np.triu(P)), q=np.zeros(n), A=csc, l=self.lo, u=self.hi,
                          warm_starting=True, polishing=False, verbose=False, eps_abs=SOLVER_TOL,
                          eps_rel=0., max_iter=500, check_termination=10, time_limit=budget_s,
                          adaptive_rho_interval=25)
        else:
            raise ValueError(f'Unknown strict QP backend: {name}')
        self.last_limit = budget_s

    def run(self, c, lo, hi, A, b, budget_s):
        start = perf_counter_ns()
        n, m = self.dim, len(b)
        self.A[:m], self.A[m:] = A, 0.
        self.lo[:n], self.hi[:n] = lo, hi
        self.lo[n:n+m], self.lo[n+m:] = b, -INACTIVE
        if self.name == 'daqp':
            if budget_s < .8 * self.last_limit or budget_s > 1.2 * self.last_limit:
                self.settings['time_limit'] = self.last_limit = budget_s
                self.qp.settings = self.settings
            flag = self.qp.update(f=c, A=self.A, bupper=self.hi, blower=self.lo)
            updated = perf_counter_ns()
            if flag < 0:
                return None, False, f'update:{flag}', updated-start, 0, 0.
            x, _, flag, info = self.qp.solve()
            return x, flag == 1, str(flag), updated-start, perf_counter_ns()-updated, info.get('solve_time', 0.)*1e3
        if budget_s < .8 * self.last_limit or budget_s > 1.2 * self.last_limit:
            self.last_limit = budget_s
            self.qp.update_settings(time_limit=budget_s)
        self.values[:, 1:] = self.A.T
        self.qp.update(q=c, Ax=self.values.ravel(), l=self.lo, u=self.hi)
        updated = perf_counter_ns()
        answer = self.qp.solve(raise_error=False)
        return (answer.x, answer.info.status_val in (1, 2), answer.info.status,
                updated-start, perf_counter_ns()-updated, answer.info.solve_time*1e3)


class StrictQP:
    """Positive slack caps identify secondary rows. Every other row stays hard.

    Deadline checks discard late results. A scheduler and independent stop path
    are still required on hardware, since a native call may overrun its budget.
    """

    def __init__(self, P, max_rows=64, *, solver='daqp', backup='osqp', dt=.008,
                 accel=DEFAULT_ACCEL, budget_ms=3.):
        self.P = np.array(P, dtype=float, copy=True, order='C')
        self.accel = np.broadcast_to(accel, N).astype(float)
        if (self.P.shape != (N, N) or not np.isfinite(self.P).all()
                or not np.array_equal(self.P, self.P.T) or not np.all(np.linalg.eigvalsh(self.P) > 0.)):
            raise ValueError('The nominal Hessian must be symmetric positive definite and 14-by-14')
        if (not np.isfinite(self.accel).all() or np.any(self.accel <= 0.)
                or not np.isfinite([dt, budget_ms]).all() or dt <= 0. or budget_ms < 0. or max_rows < 1):
            raise ValueError('Positive timing, row and acceleration limits are required')
        names = tuple(dict.fromkeys(name for name in (solver, backup) if name is not None))
        if any(name not in ('daqp', 'osqp') for name in names):
            raise ValueError('Strict QP exposes DAQP and OSQP')
        self.backends = names
        self.dt = dt
        self.budget_ms = budget_ms
        self.step_limit = dt * self.accel
        self.max_rows = int(max_rows)
        self.work = {}
        self.unavailable = {}
        self.latched = False
        for name in names:
            self._get(name, 0)

    def _get(self, name, slack_count):
        key = name, slack_count
        if key in self.work or key in self.unavailable:
            return self.work.get(key)
        P = self.P
        if slack_count:
            P = np.zeros((N + slack_count, N + slack_count))
            P[:N, :N] = self.P
            P[N:, N:] = 1e4 * np.eye(slack_count)
        try:
            self.work[key] = _Workspace(name, P, self.max_rows, max(.00002, self.budget_ms*.001))
        except (ImportError, OSError, RuntimeError, ValueError) as error:
            self.unavailable[key] = str(error)
        return self.work.get(key)

    def solve(self, linear, lo, hi, A, b, *, previous, slack_cap=None, hold=False,
              stop_reason='permit_hold', physical_lo=None, physical_hi=None,
              stop_limits=None, hold_latched=True):
        """Solve A @ u >= b. stop_limits optionally bounds absolute command travel per axis."""
        started = perf_counter_ns()
        c, lo, hi, A, b, previous = map(np.asarray, (linear, lo, hi, A, b, previous))
        cap = np.zeros_like(b, dtype=float) if slack_cap is None else np.asarray(slack_cap)
        p_lo = lo if physical_lo is None else np.asarray(physical_lo)
        p_hi = hi if physical_hi is None else np.asarray(physical_hi)
        if previous.shape != (N,) or not np.isfinite(previous).all():
            raise ValueError('No authoritative last dispatched command. Activate independent stop authority.')
        if (lo.shape != (N,) or hi.shape != (N,) or c.shape != (N,) or A.ndim != 2 or A.shape[1] != N
                or b.shape != (len(A),) or cap.shape != b.shape or p_lo.shape != (N,) or p_hi.shape != (N,)):
            raise ValueError('Invalid QP or braking-audit dimensions')
        if stop_limits is not None:
            stop_limits = np.asarray(stop_limits)
            if stop_limits.shape != (N,) or np.isnan(stop_limits).any() or np.any(stop_limits < 0.):
                raise ValueError('Invalid absolute braking travel bounds')
        an, bn = np.maximum(lo, previous - self.step_limit), np.minimum(hi, previous + self.step_limit)
        valid = all(np.isfinite(value).all() for value in (c, lo, hi, A, b, cap, p_lo, p_hi)) and np.all(cap >= 0.)
        latched = hold_latched and self.latched
        self.latched = False
        validation_ns, update_ns, solve_ns, native_ms = 0, 0, 0, 0.
        attempts = []

        def ms():
            return (perf_counter_ns()-started)*NS_MS

        if hold:
            reason = stop_reason
        elif latched:
            reason = 'brake_latched'
        elif not valid:
            reason = 'invalid_qp_input'
        elif len(A) > self.max_rows:
            reason = 'hard_row_capacity'
        elif np.any(an > bn):
            reason = 'empty_hard_box'
        else:
            reason = 'qp_failed'
            relax = np.flatnonzero(cap > 0.)
            for tier in ((1, 2) if len(relax) else (1,)):
                if tier == 1:
                    count, c_try, A_try, lo_try, hi_try = 0, c, A, an, bn
                else:
                    count = len(relax)
                    c_try, lo_try, hi_try = np.r_[c, np.zeros(count)], np.r_[an, np.zeros(count)], np.r_[bn, cap[relax]]
                    A_try = np.zeros((len(A), N+count))
                    A_try[:, :N] = A
                    A_try[relax, N+np.arange(count)] = 1.
                for name in self.backends:
                    if ms() >= self.budget_ms:
                        break
                    work = self._get(name, count)
                    remaining = (self.budget_ms-ms())*.001
                    if work is None or remaining <= 0.:
                        continue
                    try:
                        x, solved, status, update, solve, native = work.run(c_try, lo_try, hi_try, A_try, b, remaining)
                    except (OSError, RuntimeError, ValueError, FloatingPointError) as error:
                        attempts.append((tier, name, type(error).__name__))
                        continue
                    update_ns, solve_ns, native_ms = update_ns+update, solve_ns+solve, native_ms+native
                    checked = perf_counter_ns()
                    primal = residual(x, lo_try, hi_try, A_try, b)
                    # Snap only solver round-off within tolerance and check
                    # original units again after snapping. No large repair.
                    if primal <= RESIDUAL_LIMIT:
                        x = np.clip(x, lo_try, hi_try)
                        primal = max(primal, residual(x, lo_try, hi_try, A_try, b))
                    validation_ns += perf_counter_ns()-checked
                    attempts.append((tier, name, status if primal <= RESIDUAL_LIMIT or not solved else 'residual_rejected'))
                    elapsed = ms()
                    if solved and primal <= RESIDUAL_LIMIT and elapsed < self.budget_ms:
                        slack = np.zeros_like(b, dtype=float)
                        if count:
                            slack[relax] = x[N:]
                        return Result(x[:N], tier, status, name, primal, validation_ns*NS_MS, elapsed, slack,
                                      update_ms=update_ns*NS_MS, solve_ms=solve_ns*NS_MS,
                                      native_solve_ms=native_ms, attempts=tuple(attempts))
                    if status in ('-1', 'primal infeasible'):
                        # A backend infeasibility status advances the tier.
                        # Other faults can still try the backup in this tier.
                        break
            if ms() >= self.budget_ms:
                reason = 'deadline'

        checked = perf_counter_ns()
        brake, ratio, stop_ticks, displacement = synchronized_brake(previous, self.step_limit, self.dt)
        self.latched = hold_latched and ratio > 0.
        hard = cap <= 0.
        instant = residual(brake, p_lo, p_hi, A[hard], b[hard]) if valid else None
        stop_margin = None if stop_limits is None else float(np.min(stop_limits-displacement))
        if stop_margin is not None and not np.isfinite(stop_margin):
            stop_margin = None
        dynamic_residual = float(np.max(np.abs(brake-previous)-self.step_limit))
        escalate = (instant is None or instant > RESIDUAL_LIMIT or dynamic_residual > 1e-10
                    or (stop_margin is not None and stop_margin < -1e-10)
                    or reason in ('hard_row_capacity', 'row_capacity'))
        validation_ns += perf_counter_ns()-checked
        return Result(brake, 3, reason, None, None, validation_ns*NS_MS, ms(), np.zeros_like(b, dtype=float),
                      ratio, stop_ticks, displacement, instant, bool(escalate), stop_margin,
                      update_ns*NS_MS, solve_ns*NS_MS, native_ms, tuple(attempts))
