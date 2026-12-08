"""Offline 14-input safety replay for Windows and Linux aarch64."""

import argparse
import gc
import hashlib
import json
import os
from pathlib import Path
import platform
import sys
from time import perf_counter_ns

for variable in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ.setdefault(variable, "1")

import numpy as np

if __package__:
    from .geometry_replay import GeometryReplay
    from .qp_backends import BACKENDS, N, SENTINEL, FEASIBILITY_TOL, TOL, backend_version, check_solution
else:
    from geometry_replay import GeometryReplay
    from qp_backends import BACKENDS, N, SENTINEL, FEASIBILITY_TOL, TOL, backend_version, check_solution


ROOT = Path(__file__).resolve().parent
FIELDS = ("P", "c", "lo", "hi", "A", "b", "row_count", "tick", "hold", "u_safe")
GEOMETRY_FIELDS = ("vertices", "offsets", "pos", "rot", "query_pairs", "joint_origin", "joint_axis",
                   "ancestors", "base", "geom_has_base", "row_pair")


def load_tape(path, mode):
    with np.load(path, allow_pickle=False) as archive:
        missing = set(FIELDS) - set(archive.files)
        if mode == "full":
            missing |= set(GEOMETRY_FIELDS) - set(archive.files)
        if missing:
            raise ValueError(f"Replay lacks fields: {', '.join(sorted(missing))}")
        keys = archive.files if mode == "full" else FIELDS
        tape = {k: archive[k] for k in keys}
    count = len(tape["tick"])
    capacity = tape["A"].shape[1]
    if tape["P"].shape != (N, N) or tape["A"].shape != (count, capacity, N):
        raise ValueError("Replay does not use the 14-input box and general-row QP schema")
    for field, shape in {"c": (count, N), "lo": (count, N), "hi": (count, N), "u_safe": (count, N),
                         "A": (count, capacity, N), "b": (count, capacity), "P": (N, N)}.items():
        array = np.ascontiguousarray(tape[field], dtype=np.float64)
        if array.shape != shape or not np.isfinite(array).all():
            raise ValueError(f"Invalid shape or nonfinite entries for {field}")
        tape[field] = array
    if not np.all((tape["row_count"] >= 0) & (tape["row_count"] <= capacity)):
        raise ValueError("A general row count exceeds its recorded bank")
    if mode == "full":
        tape["query_pairs"] = np.ascontiguousarray(tape["query_pairs"], dtype=np.int32)
        tape["row_pair"] = np.ascontiguousarray(tape["row_pair"], dtype=np.int32)
        pairs = tape["query_pairs"]
        valid = pairs[:, :, 0] >= 0
        mapped = tape["row_pair"] >= 0
        if (np.any(pairs[valid] < 0) or np.any(pairs[valid] >= len(tape["offsets"]) - 1)
                or np.any(mapped & (tape["row_pair"] >= valid.sum(axis=1)[:, None]))):
            raise ValueError("Invalid geom ID or mapped query row")
    return tape


def quantiles(values, multiplier=1.0):
    if len(values) == 0:
        return None
    clean = np.asarray(values, dtype=np.float64) * multiplier
    return dict(zip(("p50", "p95", "p99", "max"), map(float, np.quantile(clean, [0.5, .95, .99, 1.]))))


def violations(times, threshold_ms):
    count = int(np.count_nonzero(np.asarray(times) > threshold_ms * 1e6))
    return {"frames": count, "ratio": count / len(times)}


class Runner:
    def __init__(self, tape, args, name):
        self.tape = tape
        self.args = args
        m = N + tape["A"].shape[1]
        self.matrix = np.zeros((m, N), dtype=float)
        self.matrix[:N] = np.eye(N)
        self.lo = np.full(m, -SENTINEL)
        self.hi = np.full(m, SENTINEL)
        self.geometry = None if args.mode == "qp" else GeometryReplay(
            tape, args.library, args.geometry == "batch", args.jacobian == "vector", args.transform == "packed")
        self.frame_arrays = (self.matrix, self.lo, self.hi)
        self.setup(name)

    def setup(self, name):
        self.matrix[N:, 0] = 1.0
        self.backend = BACKENDS[name](self.tape["P"], *self.frame_arrays)

    def sample(self, i, hold):
        start = perf_counter_ns()
        gc_before = self.gc_time
        tape = self.tape
        count = int(tape["row_count"][i])
        M, l, u = self.frame_arrays
        geom_t = start
        jac_t = start
        mapped = None
        if self.geometry is not None:
            pairs, witnesses, codes = self.geometry.distance_pairs(i)
            geom_t = perf_counter_ns()
            mapped, jac, good = self.geometry.point_rows(i, N, pairs, witnesses, codes, tape["row_pair"][i, :count])
            jac_t = perf_counter_ns()
            self.gjk_pairs += len(pairs)
            self.gjk_unresolved += int((codes < 0).sum())
        l[:N], u[:N] = tape["lo"][i], tape["hi"][i]
        M[N:N + count] = tape["A"][i, :count]
        l[N:N + count] = tape["b"][i, :count]
        M[N + count:] = 0.
        M[N + count:, 0] = 1.0
        l[N + count:] = -SENTINEL
        assembly_t = perf_counter_ns()
        # Compare against the original constraint tape by default. The
        # optional recomputed row path only replaces independently valid rows.
        if mapped is not None and len(mapped):
            mapped = mapped[good]
            self.jac_rows += len(good)
            self.jac_valid_rows += len(mapped)
            if len(mapped):
                gap = np.max(np.abs(jac[good] - M[N + mapped]), axis=1)
                self.jac_row_gaps.extend(gap)
                if self.args.recompute_rows:
                    M[N + mapped] = jac[good]
        audit_t = perf_counter_ns()
        update_ns, solve_ns, native_ns, score, error, displacement, objective = 0, 0, None, None, None, None, None
        outcome = "held"
        if not hold and np.any(l[:N] > u[:N]):
            outcome = "rejected:infeasible_box"
        elif not hold:
            answer = self.backend.run(tape["c"][i], M, l, u)
            update_ns = answer.update_ns
            solve_ns = answer.solve_ns
            native_ns = answer.native_solve_ns
            accepted, score, error, objective = check_solution(tape["P"], tape["c"][i], M, l, u, answer)
            if accepted:
                outcome = "accepted"
                displacement = float(np.max(np.abs(tape["u_safe"][i] - answer.x)))
            else:
                outcome = "rejected:" + answer.status
        stop = perf_counter_ns()
        # Exclude offline row-difference auditing from the timed pipeline.
        total = stop - start - (audit_t - assembly_t)
        cycle_ns = (geom_t - start, jac_t - geom_t, assembly_t - jac_t, update_ns, solve_ns,
                    total, self.gc_time - gc_before)
        return cycle_ns, outcome, score, error, displacement, objective, native_ns

    def gc_callback(self, phase, info):
        if phase == "start":
            self.gc_begin = perf_counter_ns()
        else:
            self.gc_time += perf_counter_ns() - self.gc_begin
            self.gc_passes += 1

    def run(self, indices):
        self.gc_begin = self.gc_time = self.gc_passes = 0
        self.gjk_pairs = self.gjk_unresolved = self.jac_rows = self.jac_valid_rows = 0
        self.jac_row_gaps = []
        if hasattr(self.backend, "shortcuts"):
            self.backend.shortcuts = 0
        rows = []
        prior_gc = gc.isenabled()
        gc.collect()
        if self.args.gc_mode == "off":
            gc.disable()
        elif self.args.gc_mode == "on":
            gc.enable()
        gc.callbacks.append(self.gc_callback)
        try:
            for i in indices:
                hold = bool(self.tape["hold"][i]) and not self.args.solve_hold
                rows.append(self.sample(i, hold))
        finally:
            gc.callbacks.remove(self.gc_callback)
            (gc.enable if prior_gc else gc.disable)()
        return rows


def summarize(rows, runner, name, indices):
    samples = np.asarray([row[0] for row in rows])
    attempted = np.asarray([row[1] != "held" for row in rows], dtype=bool)
    successful = [row for row in rows if row[1] == "accepted"]
    failing = sorted({row[1] for row in rows if row[1].startswith("rejected:")})
    nsolved = int(attempted.sum())
    total = samples[:, 5]
    late8, late16 = violations(total, 8.), violations(total, 16.)
    published = quantiles(total, 1e-6)
    limit = runner.args.deadline_miss_limit
    if late8["ratio"] <= limit and published["p99"] <= 8.:
        choice = "支持 125 Hz 单速率"
    elif late16["ratio"] <= limit and published["p99"] <= 16.:
        choice = "建议 62.5 Hz+125 Hz 双速率"
    else:
        choice = "本次回放不支持 62.5 Hz 滤波预算"
    return {
        "solver_version": backend_version(name), "frames": len(rows), "qp_attempts": nsolved,
        "accepted": len(successful), "ratio_accepted": len(successful) / max(1, nsolved),
        "closed_form_box_optima": int(getattr(runner.backend, "shortcuts", 0)),
        "max_active_matrix_rows": int(np.max(runner.tape["row_count"][indices])),
        "attempted_active_row_count": quantiles(runner.tape["row_count"][indices][attempted]),
        "fail_status": {reason: sum(row[1] == reason for row in rows) for reason in failing},
        "rejected_tick_ids": [int(runner.tape["tick"][i]) for i, row in zip(indices, rows)
                              if row[1].startswith("rejected:")],
        "primal_residual_accepted_inf": quantiles([row[2] for row in successful if row[2] is not None]),
        "stationarity_accepted_inf": quantiles([row[3] for row in successful if row[3] is not None]),
        "delta_from_logged_reference_inf_all_accepted": quantiles([row[4] for row in successful if row[4] is not None]),
        "objective_accepted": quantiles([row[5] for row in successful]),
        "geometry_ms": quantiles(samples[:, 0], 1e-6) if runner.geometry else None,
        "jacobian_ms": quantiles(samples[:, 1], 1e-6) if runner.geometry else None,
        "assembly_ms": quantiles(samples[:, 2], 1e-6),
        "python_wrapper_residual_ms": quantiles(np.maximum(total - samples[:, :5].sum(axis=1), 0), 1e-6),
        "qp_update_ms_attempted": quantiles(samples[attempted, 3], 1e-6),
        "qp_solve_ms_attempted": quantiles(samples[attempted, 4], 1e-6),
        "qp_call_ms_attempted": quantiles(samples[attempted, 3] + samples[attempted, 4], 1e-6),
        "qp_native_solve_ms_where_available": quantiles([row[6] for row in rows if row[6] is not None], 1e-6),
        "total_cycle_ms": published, "over_8ms": late8, "over_16ms": late16,
        "frequency_decision": choice if runner.geometry else "仅 QP 对比，不判定全链频率",
        "nominal_compute_hz_from_p99": float(1000. / published["p99"]),
        "gc_events": runner.gc_passes, "gc_measured_ms": runner.gc_time * 1e-6,
        "frames_with_gc": int(np.count_nonzero(samples[:, 6])),
        "gc_frame_ms": quantiles(samples[samples[:, 6] > 0, 6], 1e-6),
        "convex_queries": runner.gjk_pairs, "nonconverged_convex_queries": runner.gjk_unresolved,
        "jacobian_rows_with_recorded_pairs": runner.jac_rows,
        "jacobian_rows_with_valid_witness": runner.jac_valid_rows,
        "jacobian_delta_from_recorded_inf": quantiles(runner.jac_row_gaps),
    }


def benchmark(args):
    tape = load_tape(args.tape, args.mode)
    if args.compare_wholebody:
        if __package__:
            from .compare_wholebody import benchmark_wholebody
        else:
            from compare_wholebody import benchmark_wholebody
        return benchmark_wholebody(args, tape)
    if args.compare_upgrade:
        if __package__:
            from .compare_upgrade import benchmark_upgrade
        else:
            from compare_upgrade import benchmark_upgrade
        return benchmark_upgrade(args, tape)
    indices = np.arange(len(tape["tick"]))
    if args.limit:
        indices = indices[:args.limit]
    if not len(indices):
        raise ValueError("No replay frames")
    result = {
        "mode": args.mode, "geometry_path": args.geometry if args.mode == "full" else None,
        "jacobian_path": args.jacobian if args.mode == "full" else None,
        "transform_path": args.transform if args.mode == "full" else None,
        "gc": args.gc_mode, "recomputed_constraint_rows": args.recompute_rows,
        "hold_steps_solve_qp": args.solve_hold, "tape_sha256": hashlib.sha256(args.tape.read_bytes()).hexdigest(),
        "platform": platform.platform(), "machine": platform.machine(), "python": sys.version.split()[0],
        "target_machine_class": platform.system() == "Linux" and platform.machine().lower() in ("aarch64", "arm64"),
        "feasibility_tolerance": FEASIBILITY_TOL, "solver_abs_tolerance": TOL,
        "deadline_miss_ratio_limit": args.deadline_miss_limit, "warmup_frames": min(args.warmup, len(indices)),
        "solvers": {},
    }
    names = list(BACKENDS) if args.solver == "all" else args.solver.split(",")
    for name in names:
        p = Runner(tape, args, name)
        p.run(indices[:args.warmup])
        data = p.run(indices)
        record = summarize(data, p, name, indices)
        result["solvers"][name] = record
        print(f"{name:6} {record['solver_version']:12} QP {record['accepted']}/{record['qp_attempts']}, "
              f"完整周期 p99 {record['total_cycle_ms']['p99']:.3f} ms，"
              f">8 ms {record['over_8ms']['ratio']:.2%}，>16 ms {record['over_16ms']['ratio']:.2%}", flush=True)
        print(record["frequency_decision"], flush=True)
    if not result["target_machine_class"]:
        print("本机验证。Jetson aarch64 实测仍待在目标设备运行。", flush=True)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, ensure_ascii=False, allow_nan=False, indent=2) + "\n", encoding="utf-8")
    return result


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--tape", type=Path)
    parser.add_argument("--mode", choices=("full", "qp"), default="full")
    comparison = parser.add_mutually_exclusive_group()
    comparison.add_argument("--compare-upgrade", action="store_true", help="compare legacy GJK+OSQP with fast geometry+strict DAQP tiers")
    comparison.add_argument("--compare-wholebody", action="store_true", help="compare v2 Python rows with v3 native FK, Jacobians and rows")
    parser.add_argument("--solver", default="osqp", help="osqp, daqp, proxqp, quadprog, osqp_box, a comma-separated list, or all")
    parser.add_argument("--gc", dest="gc_mode", choices=("on", "off"), default="off")
    parser.add_argument("--geometry", choices=("scalar", "batch"), default="batch")
    parser.add_argument("--jacobian", choices=("scalar", "vector"), default="vector")
    parser.add_argument("--transform", choices=("scalar", "packed"), default="scalar")
    parser.add_argument("--library", type=Path, default=ROOT / ("geometry_bench.dll" if os.name == "nt" else "libgeometry.so"))
    parser.add_argument("--output", type=Path)
    parser.add_argument("--warmup", type=int, default=32)
    parser.add_argument("--limit", type=int, default=0)
    parser.add_argument("--solve-hold", action="store_true", help="also solve rows captured while the task held")
    parser.add_argument("--recompute-rows", action="store_true", help="experimental geometric Jacobian row substitution")
    parser.add_argument("--deadline-miss-limit", type=float, default=.01)
    args = parser.parse_args()
    if args.warmup < 0 or args.limit < 0 or not 0 <= args.deadline_miss_limit <= 1:
        parser.error("Invalid benchmark length or deadline fallback ratio")
    if args.mode == "qp" and args.recompute_rows:
        parser.error("Recomputing Jacobian rows requires full replay mode")
    if args.solver != "all" and not set(args.solver.split(",")) <= set(BACKENDS):
        parser.error("Unrecognized QP solver")
    if (args.compare_upgrade or args.compare_wholebody) and (args.mode != "full" or args.solve_hold or args.recompute_rows):
        parser.error("Architecture comparison measures full replay with recorded holds and geometric row reconstruction")
    if args.tape is None:
        name = "task_replay_v3.npz" if args.compare_wholebody else "task_replay_v2.npz" if args.compare_upgrade else "task_replay.npz"
        args.tape = ROOT / name
    if args.output is None:
        name = "wholebody_ab.json" if args.compare_wholebody else "upgrade_ab.json" if args.compare_upgrade else "bench_report.json"
        args.output = ROOT / name
    return args


if __name__ == "__main__":
    benchmark(parse_args())
