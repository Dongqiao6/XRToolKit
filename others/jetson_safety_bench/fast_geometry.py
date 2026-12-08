"""Native conservative broad phase and exact support oracle shared by v2 and replay."""

import ctypes as ct
from pathlib import Path

import numpy as np

try:
    from .geometry_replay import GeometryReplay, _pointer
except ImportError:
    from geometry_replay import GeometryReplay, _pointer


CAPSULE_GUARD_M = 1e-5


def _point_segment_distance(points, first, second):
    edge = second - first
    length_squared = edge @ edge
    if length_squared == 0:
        return np.linalg.norm(points - first, axis=1)
    along = np.clip((points - first) @ edge / length_squared, 0., 1.)
    return np.linalg.norm(points - (first + along[:, None] * edge), axis=1)


def fit_capsules(vertices, offsets):
    """Fit a segment and inflate its sweep radius against every original vertex."""
    capsules, certificates = [], []
    for start, stop in zip(offsets[:-1], offsets[1:]):
        segment = vertices[start:stop]
        center = segment.mean(axis=0)
        shifted = segment - center
        sphere = np.max(np.linalg.norm(shifted, axis=1))
        if len(segment) == 1:
            first = second = center
        else:
            eigenvectors = np.linalg.eigh(shifted.T @ shifted)[1].T
            projected = shifted @ np.vstack((eigenvectors, np.eye(3))).T
            best = (sphere**3, center, center)
            for axis, coordinate in zip(np.vstack((eigenvectors, np.eye(3))), projected.T):
                radial = np.linalg.norm(shifted - coordinate[:, None] * axis, axis=1)
                for radius in np.linspace(np.max(radial), sphere, 13):
                    axial = np.sqrt(np.maximum(0., radius**2 - radial**2))
                    lo, hi = min(coordinate + axial), max(coordinate - axial)
                    if lo > hi:
                        lo = hi = .5 * (lo + hi)
                    volume = radius**3 + .75 * (hi - lo) * radius**2
                    if volume < best[0]:
                        best = (volume, center + lo * axis, center + hi * axis)
            _, first, second = best
        radial = _point_segment_distance(segment, first, second)
        radius = np.max(radial) + CAPSULE_GUARD_M
        slack = radius - radial
        if not np.isfinite(slack).all() or not np.all(slack > 0.):
            raise ValueError("Capsule fit must strictly contain every original vertex")
        capsules.append(np.r_[first, second, radius])
        certificates.append((len(segment), float(min(slack)), float(max(slack))))
    return np.ascontiguousarray(capsules), certificates


class FastGeometry:
    def __init__(self, local, offsets, library):
        self.local = np.ascontiguousarray(local, dtype=np.float64)
        self.offsets = np.ascontiguousarray(offsets, dtype=np.int64)
        if (self.local.ndim != 2 or self.local.shape[1] != 3 or self.offsets[0] != 0
                or self.offsets[-1] != len(self.local) or np.any(np.diff(self.offsets) < 1)
                or not np.isfinite(self.local).all()):
            raise ValueError("Invalid finite packed hull bank")
        self.capsules, self.certificates = fit_capsules(self.local, self.offsets)
        self.dll = ct.CDLL(str(Path(library).resolve()))
        ptr, integer, real = ct.c_void_p, ct.c_int, ct.c_double
        self.dll.fast_geometry_create.argtypes = [ptr, ptr, integer, ptr]
        self.dll.fast_geometry_create.restype = ptr
        self.dll.fast_geometry_destroy.argtypes = [ptr]
        self.dll.fast_geometry_destroy.restype = None
        self.dll.fast_geometry_pairs.argtypes = [ptr, ptr, ptr, ptr, integer, ptr, ptr]
        self.dll.fast_geometry_pairs.restype = integer
        self.dll.fast_geometry_capsule_pairs.argtypes = [ptr, ptr, ptr, ptr, integer, ptr]
        self.dll.fast_geometry_capsule_pairs.restype = None
        self.dll.fast_geometry_groups.argtypes = [
            ptr, ptr, ptr, ptr, ptr, integer, ptr, integer, integer, integer,
            integer, integer, real, ptr, ptr, ptr, ptr, ptr, ptr,
        ]
        self.dll.fast_geometry_groups.restype = integer
        self.handle = self.dll.fast_geometry_create(
            _pointer(self.local), _pointer(self.offsets), len(self.offsets) - 1, _pointer(self.capsules))
        if not self.handle:
            raise RuntimeError("Failed to initialize C++ geometry workspace")

    def __del__(self):
        if getattr(self, 'handle', None):
            self.dll.fast_geometry_destroy(self.handle)
            self.handle = None

    def distance_pairs(self, pos, rot, pairs, out, status):
        pos, rot = (np.ascontiguousarray(a, dtype=np.float64) for a in (pos, rot))
        pairs = np.ascontiguousarray(pairs, dtype=np.int32)
        return self.dll.fast_geometry_pairs(self.handle, _pointer(pos), _pointer(rot),
                                            _pointer(pairs), len(pairs), _pointer(out), _pointer(status))

    def capsule_pairs(self, pos, rot, pairs, out):
        pos, rot = (np.ascontiguousarray(a, dtype=np.float64) for a in (pos, rot))
        pairs = np.ascontiguousarray(pairs, dtype=np.int32)
        self.dll.fast_geometry_capsule_pairs(self.handle, _pointer(pos), _pointer(rot),
                                            _pointer(pairs), len(pairs), _pointer(out))


class FastGeometryReplay(GeometryReplay):
    def __init__(self, tape, library, batch=True, vector_jacobian=True, packed_transform=False):
        super().__init__(tape, library, batch, vector_jacobian, packed_transform)
        self.fast = FastGeometry(self.vertices, self.offsets, library)
        self.fast_pairs = np.ascontiguousarray(tape["query_pairs"], dtype=np.int32)
        self.fast_pos = np.ascontiguousarray(tape["pos"], dtype=np.float64)
        self.fast_rot = np.ascontiguousarray(tape["rot"], dtype=np.float64)
        self.native_fallbacks = 0

    def distance_pairs(self, frame):
        count = int(self.pair_counts[frame])
        pairs = self.fast_pairs[frame, :count]
        self.native_fallbacks += self.fast.distance_pairs(
            self.fast_pos[frame], self.fast_rot[frame], pairs, self.result, self.status)
        return pairs, self.result[:count], self.status[:count]
