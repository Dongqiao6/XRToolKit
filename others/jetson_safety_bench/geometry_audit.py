"""Audit closed hull containment and compare geometry on the frozen 4,096 frames."""

import argparse
from hashlib import sha256
import json
from pathlib import Path
from time import perf_counter_ns

import numpy as np

try:
    from .fast_geometry import FastGeometryReplay
    from .geometry_replay import GeometryReplay
except ImportError:
    from fast_geometry import FastGeometryReplay
    from geometry_replay import GeometryReplay


def quantiles(samples):
    return dict(zip(('p50', 'p95', 'p99', 'max'), map(float, np.percentile(samples, [50, 95, 99, 100]))))


def verify_capsules(vertices, offsets, names, capsules):
    k = np.arange(2048)
    z = 1 - (k + .5) / 1024
    azimuth = np.pi * (3 - np.sqrt(5)) * k
    planar_radius = np.sqrt(1 - z*z)
    directions = np.r_[np.column_stack((planar_radius * np.cos(azimuth),
                                        planar_radius * np.sin(azimuth), z)),
                       np.eye(3), -np.eye(3)]
    receipt = []
    for name, begin, end, capsule in zip(names, offsets[:-1], offsets[1:], capsules):
        hull = vertices[begin:end]
        a, b, r = capsule[:3], capsule[3:6], capsule[6]
        length = np.linalg.norm(b - a)
        if length:
            direction = (b - a) / length
            parameter = (hull-a) @ direction
            projection = a + np.clip(parameter, 0., length)[:, None] * direction
        else:
            projection = a
        radial = np.linalg.norm(hull-projection, axis=1)
        slack = r-radial
        support_excess = np.maximum(directions @ a, directions @ b) + r - np.max(directions @ hull.T, axis=1)
        # Distance to a convex set is convex. The farthest point of the
        # capsule is within one radius plus the larger endpoint-to-hull gap.
        # Nearest vertex is a cheap, independently conservative endpoint bound.
        excess_upper = r + max(np.linalg.norm(hull-a, axis=1).min(), np.linalg.norm(hull-b, axis=1).min())
        receipt.append({
            'geom': str(name), 'vertices': len(hull), 'cap_a_m': a.tolist(), 'cap_b_m': b.tolist(),
            'capsule_radius_mm': float(1000*r), 'capsule_spine_length_mm': float(1000*length),
            'minimum_vertex_containment_mm': float(1000*slack.min()),
            'maximum_vertex_containment_mm': float(1000*slack.max()),
            'maximum_undercoverage_mm': float(1000*max(0, -slack.min())),
            'sampled_maximum_support_excess_mm': float(1000*support_excess.max()),
            'overcoverage_certified_upper_bound_mm': float(1000*excess_upper),
        })
    return receipt


def run(tape_path, library):
    with np.load(tape_path, allow_pickle=False) as source:
        tape = dict(source)
    tape["query_pairs"] = np.ascontiguousarray(tape["query_pairs"], dtype=np.int32)
    baseline = GeometryReplay(tape, library, True, True, False)
    faster = FastGeometryReplay(tape, library)
    proof = verify_capsules(faster.vertices, faster.offsets, tape['names'], faster.fast.capsules)
    if any(row['minimum_vertex_containment_mm'] <= 0 for row in proof):
        raise ValueError("An original vertex is not strictly contained in its capsule")
    for i in range(32):
        baseline.distance_pairs(i)
        faster.distance_pairs(i)
    faster.native_fallbacks = 0
    output = np.empty(tape["query_pairs"].shape[1])
    old_times, new_times, delta, proxy_delta = [], [], [], []
    statuses = 0
    max_witness = 0.
    for i in range(len(tape['tick'])):
        if i % 2:
            start = perf_counter_ns()
            pairs, old, old_status = baseline.distance_pairs(i)
            split = perf_counter_ns()
            _, new, new_status = faster.distance_pairs(i)
            end = perf_counter_ns()
            old_times.append((split-start)*1e-6)
            new_times.append((end-split)*1e-6)
        else:
            start = perf_counter_ns()
            _, new, new_status = faster.distance_pairs(i)
            split = perf_counter_ns()
            pairs, old, old_status = baseline.distance_pairs(i)
            end = perf_counter_ns()
            new_times.append((split-start)*1e-6)
            old_times.append((end-split)*1e-6)
        faster.fast.capsule_pairs(faster.fast_pos[i], faster.fast_rot[i], pairs, output)
        delta.append(new[:, 0] - old[:, 0])
        proxy_delta.append(output[:len(pairs)] - old[:, 0])
        statuses += int(np.count_nonzero(old_status != new_status))
        if len(pairs):
            max_witness = max(max_witness, float(np.max(np.linalg.norm(
                (new[:, 1:] - old[:, 1:]).reshape(-1, 2, 3), axis=2))))
    signed = np.concatenate(delta)*1000
    proxy_signed = np.concatenate(proxy_delta)*1000
    return {
        'frames': len(tape['tick']), 'tape_sha256': sha256(tape_path.read_bytes()).hexdigest(),
        'library_sha256': sha256(library.read_bytes()).hexdigest(),
        'pair_queries': len(signed), 'original_vertices': len(faster.vertices),
        'shape_count': len(proof), 'warmup_frames': 32,
        'timing_ms': {'gjk_reference': quantiles(old_times), 'fast_hull': quantiles(new_times)},
        'median_speedup': float(np.median(old_times)/np.median(new_times)),
        'gjk_status_mismatches': statuses, 'extended_precision_fallbacks': faster.native_fallbacks,
        'exact_distance_fast_minus_reference_mm': [float(signed.min()), float(signed.max())],
        'witness_point_maximum_delta_mm': 1000*max_witness,
        'capsule_lower_bound_minus_reference_mm': [float(proxy_signed.min()), float(proxy_signed.max())],
        'minimum_strict_vertex_containment_mm': min(row['minimum_vertex_containment_mm'] for row in proof),
        'max_undercoverage_mm': max(row['maximum_undercoverage_mm'] for row in proof),
        'max_sampled_capsule_support_excess_mm': max(row['sampled_maximum_support_excess_mm'] for row in proof),
        'max_certified_capsule_overcoverage_bound_mm': max(row['overcoverage_certified_upper_bound_mm'] for row in proof),
        'per_geometry': proof,
        'capsule_role': 'Pose-aware culling only. Exact original-hull witnesses form all active constraints.',
    }


def frozen_live_trace(tape_path, trace_path, library):
    """Optional desktop test with full candidate sets and no physics advancement."""
    from sim_safety_demo_task.__main__ import PLACING
    from sim_safety_demo_task.geometry import GeometryBank as OriginalGeometryBank
    from sim_safety_demo_task.perception import Pose
    from sim_safety_demo_task.plant import TaskPlant
    from sim_safety_demo_v2.geometry import GeometryBank

    with trace_path.open(encoding='utf-8') as stream:
        rows = [json.loads(row) for row in stream]
    with np.load(tape_path, allow_pickle=False) as tape:
        ticks = tape['tick']
    plant = TaskPlant()
    old, new = OriginalGeometryBank(plant), GeometryBank(plant, library)
    geometry_ms, jacobian_ms, pair_counts = [], [], []
    nearest_delta = jacobian_delta = bound_delta = 0.
    missing, extra = 0, 0
    for i in ticks:
        row = rows[i]
        plant.write_q(row['q'])
        pose = row['box_estimate_xyz']
        box = None if pose is None else Pose(pose, row['box_estimate_rot'])
        args = (box, row['hand_estimate_xyz'], np.asarray(row['hand_estimate_velocity']),
                row['grasped'], row['stage'] in ('approach', 'grasp', 'lift'),
                row['stage'] in PLACING, row['released'])
        old_gaps, old_rows = old.measure(*args)
        new_gaps, new_rows = new.measure(*args)
        former = {entry[0]: (entry[1], entry[2]) for entry in old_rows}
        latter = {entry[0]: (entry[1], entry[2]) for entry in new_rows}
        missing += len(former.keys() - latter.keys())
        extra += len(latter.keys() - former.keys())
        for k in former.keys() & latter.keys():
            jacobian_delta = max(jacobian_delta, float(np.max(np.abs(former[k][0] - latter[k][0]))))
            bound_delta = max(bound_delta, abs(float(former[k][1] - latter[k][1])))
        for k, previous_distance in old_gaps.items():
            next_distance = new_gaps[k]
            if previous_distance is None or next_distance is None:
                if previous_distance != next_distance:
                    raise ValueError(f'Geometry presence changed for tick {i} and {k}')
            else:
                nearest_delta = max(nearest_delta, abs(previous_distance - next_distance))
        geometry_ms.append((old.geometry_ns*1e-6, new.geometry_ns*1e-6))
        jacobian_ms.append((old.jacobian_ns*1e-6, new.jacobian_ns*1e-6))
        pair_counts.append((len(old.last_queried), len(new.last_queried)))
    return {
        'frames': len(ticks), 'trace_sha256': sha256(trace_path.read_bytes()).hexdigest(),
        'geometry_ms_reference': quantiles(np.asarray(geometry_ms)[:, 0]),
        'geometry_ms_fast': quantiles(np.asarray(geometry_ms)[:, 1]),
        'jacobian_ms_reference': quantiles(np.asarray(jacobian_ms)[:, 0]),
        'jacobian_ms_fast': quantiles(np.asarray(jacobian_ms)[:, 1]),
        'mean_exact_queries_reference_and_fast': list(map(float, np.mean(pair_counts, axis=0))),
        'maximum_nearest_distance_abs_delta_m': nearest_delta,
        'maximum_near_constraint_coefficient_abs_delta': jacobian_delta,
        'maximum_near_constraint_bound_abs_delta': bound_delta,
        'missing_near_pairs': missing, 'extra_near_pairs': extra,
        'extended_precision_fallbacks': new.native_fallbacks,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    package = Path(__file__).resolve().parent
    parser.add_argument('--tape', type=Path, default=package/'task_replay.npz')
    parser.add_argument('--library', type=Path, required=True)
    parser.add_argument('--live-trace', type=Path, help='Optional full desktop broad-phase validation on matching v1 trace')
    parser.add_argument('--out', type=Path, default=package/'geometry_audit.json')
    args = parser.parse_args()
    report = run(args.tape, args.library)
    if args.live_trace is not None:
        report['grouped_live_frozen_pose_check'] = frozen_live_trace(args.tape, args.live_trace, args.library)
    args.out.write_text(json.dumps(report, indent=2, allow_nan=False) + '\n', encoding='utf-8')
    print(json.dumps({k: v for k, v in report.items() if k != 'per_geometry'}, indent=2))


if __name__ == '__main__':
    main()
