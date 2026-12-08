"""Pack a chronological task subset for the target host."""

import argparse
from hashlib import sha256
from pathlib import Path

import numpy as np


STATIC = {"P", "vertices", "offsets", "ancestors", "geom_has_base", "names", "cargo_index",
          "human_index", "sphere_radius", "schema_version", "dt", "accel", "qp_budget_ms", "geometry_cbf_gain",
          "source_tape_sha256", "source_tier2_replacements"}


def subset(source, target, frames, preserve_tier2=False):
    with np.load(source, allow_pickle=False) as tape:
        full_count = len(tape["tick"])
        selected = np.linspace(0, full_count - 1, min(frames, full_count), dtype=int)
        replacements = []
        if preserve_tier2:
            tier = tape["tier"]
            if tier.shape != (full_count,):
                raise ValueError("Tier channel must contain one entry per source frame")
            missed = np.setdiff1d(np.flatnonzero(tier == 2), selected)
            for tick in missed:
                candidates = np.flatnonzero((selected > 0) & (selected < full_count - 1) & (tier[selected] == 1))
                stable = candidates[(tier[selected[candidates] - 1] == 1) & (tier[selected[candidates] + 1] == 1)]
                if len(stable):
                    candidates = stable
                if not len(candidates):
                    raise ValueError("Some Tier 2 events cannot fit while preserving the endpoint samples")
                replace = candidates[np.argmin(np.abs(selected[candidates] - tick))]
                replacements.append((int(tape["tick"][selected[replace]]), int(tape["tick"][tick])))
                selected[replace] = tick
            selected.sort()
        packed = {}
        for key in tape.files:
            v = tape[key]
            packed[key] = v[selected] if key not in STATIC and v.ndim and v.shape[0] == full_count else v
        packed["source_frame_count"] = np.array(full_count, dtype=np.int32)
        packed["source_selected_indices"] = selected
        if preserve_tier2:
            packed["source_tape_sha256"] = np.array(sha256(source.read_bytes()).hexdigest())
            packed["source_tier2_replacements"] = np.asarray(replacements, dtype=np.int32).reshape(-1, 2)
        np.savez_compressed(target, **packed)
    print(f"{len(selected)}/{full_count} original frames packed: {target}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("target", type=Path)
    parser.add_argument("--frames", type=int, default=4096)
    parser.add_argument("--preserve-tier2", action="store_true", help="retain every recorded Tier 2 event by replacing nearby Tier 1 samples")
    args = parser.parse_args()
    if args.frames < 1:
        parser.error("--frames must be positive")
    subset(args.source, args.target, args.frames, args.preserve_tier2)
