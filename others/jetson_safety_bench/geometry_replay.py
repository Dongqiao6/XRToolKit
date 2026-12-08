"""Headless convex distance and analytic point Jacobian replay."""

import ctypes as ct

import numpy as np


def _pointer(array):
    return ct.c_void_p(array.ctypes.data)


class GeometryReplay:
    def __init__(self, tape, library, batch, vector_jacobian, packed_transform):
        self.tape = tape
        self.batch = batch
        self.vector_jacobian = vector_jacobian
        self.packed_transform = packed_transform
        self.dll = ct.CDLL(str(library.resolve()))
        self.dll.convex_distance.argtypes = [ct.c_void_p, ct.c_int, ct.c_void_p, ct.c_int, ct.c_void_p]
        self.dll.convex_distance.restype = ct.c_int
        self.dll.benchmark_distance_batch.argtypes = [ct.c_void_p, ct.c_void_p, ct.c_void_p, ct.c_int,
                                                        ct.c_void_p, ct.c_void_p]
        self.dll.benchmark_distance_batch.restype = None
        self.vertices = np.ascontiguousarray(tape["vertices"], dtype=np.float64)
        self.offsets = np.ascontiguousarray(tape["offsets"], dtype=np.int64)
        self.slices = [slice(int(a), int(b)) for a, b in zip(self.offsets[:-1], self.offsets[1:])]
        self.world = np.empty_like(self.vertices)
        self.owners = np.repeat(np.arange(len(self.slices)), np.diff(self.offsets))
        if np.any(np.diff(self.offsets) < 1) or len(self.owners) != len(self.vertices):
            raise ValueError("Every packed convex hull must contain at least one vertex")
        self.result = np.empty((tape["query_pairs"].shape[1], 7), dtype=np.float64)
        self.status = np.empty(len(self.result), dtype=np.int32)
        self.ancestors = np.asarray(tape["ancestors"], dtype=float)
        self.has_base = np.asarray(tape["geom_has_base"], dtype=float)
        self.radii = np.asarray(tape["sphere_radius"], dtype=float) if "sphere_radius" in tape else np.zeros(len(self.slices))
        if "human_index" in tape:
            self.radii = self.radii.copy()
            self.radii[int(tape["human_index"].item())] += .031
        self.cargo_index = int(tape["cargo_index"].item()) if "cargo_index" in tape else -1
        self.pair_counts = (tape["query_pairs"][:, :, 0] >= 0).sum(axis=1)
        self.world_ptr = int(self.world.ctypes.data)
        self.out_ptr = int(self.result.ctypes.data)

    def distance_pairs(self, frame):
        tape = self.tape
        pos = tape["pos"][frame]
        rot = tape["rot"][frame]
        if self.packed_transform:
            np.einsum("vij,vj->vi", rot[self.owners], self.vertices, out=self.world)
            self.world += pos[self.owners]
        else:
            for gid, sl in enumerate(self.slices):
                self.world[sl] = self.vertices[sl] @ rot[gid].T + pos[gid]
        count = int(self.pair_counts[frame])
        pairs = tape["query_pairs"][frame, :count]
        if self.batch:
            self.dll.benchmark_distance_batch(_pointer(self.world), _pointer(self.offsets),
                                              _pointer(pairs), count, _pointer(self.result), _pointer(self.status))
        else:
            for i, (a, b) in enumerate(pairs):
                a0, a1 = self.slices[a].start, self.slices[a].stop
                b0, b1 = self.slices[b].start, self.slices[b].stop
                self.status[i] = self.dll.convex_distance(self.world_ptr + 24 * a0, int(a1 - a0),
                                                          self.world_ptr + 24 * b0, int(b1 - b0),
                                                          self.out_ptr + 56 * i)
        return pairs, self.result[:count], self.status[:count]

    def point_rows(self, frame, u14_size, pairs, witnesses, status, row_pair):
        mapped = np.flatnonzero(row_pair >= 0)
        if not len(mapped):
            return mapped, np.empty((0, u14_size)), np.empty(0, dtype=bool)
        ix = row_pair[mapped]
        geoms = pairs[ix]
        world_z = np.array([0., 0., 1.])
        position = self.tape["base"][frame]
        base_p = self.tape["yaw_pivot"][frame] if "yaw_pivot" in self.tape else np.r_[position[:2], 0.]
        base_v = np.array([np.cos(position[2]), np.sin(position[2]), 0.])
        origin = self.tape["joint_origin"][frame]
        axis = self.tape["joint_axis"][frame]
        points = witnesses[ix, 1:].reshape(-1, 2, 3).copy()
        vector = points[:, 1] - points[:, 0]
        norm = np.linalg.norm(vector, axis=1)
        good = (status[ix] == 0) & np.isfinite(norm) & (norm > 1e-12)
        normal = np.divide(vector, norm[:, None], out=np.zeros_like(vector), where=good[:, None])
        points[:, 0] += self.radii[geoms[:, 0], None] * normal
        points[:, 1] -= self.radii[geoms[:, 1], None] * normal
        base_weight = self.has_base[geoms].copy()
        joint_weight = self.ancestors[geoms].copy()
        if self.cargo_index >= 0 and "attached" in self.tape:
            cargo = geoms == self.cargo_index
            attached = self.tape["attached"][frame]
            base_weight[cargo] = float(attached)
            if not attached:
                joint_weight[cargo] = 0.
        rows = np.empty((len(mapped), u14_size), dtype=float)
        if self.vector_jacobian:
            rows[:, 0] = (normal @ base_v) * (base_weight[:, 1] - base_weight[:, 0])
            yaw = np.cross(world_z, points - base_p) * base_weight[:, :, None]
            rows[:, 1] = np.einsum("ki,ki->k", normal, yaw[:, 1] - yaw[:, 0])
            arm = np.cross(axis, points[:, :, None, :] - origin) * joint_weight[..., None]
            rows[:, 2:] = np.einsum("ki,kji->kj", normal, arm[:, 1] - arm[:, 0])
        else:
            for k in range(len(mapped)):
                j0 = np.empty((2, u14_size, 3))
                for side in (0, 1):
                    j0[side, 0] = base_weight[k, side] * base_v
                    j0[side, 1] = base_weight[k, side] * np.cross(world_z, points[k, side] - base_p)
                    j0[side, 2:] = joint_weight[k, side, :, None] * np.cross(axis, points[k, side] - origin)
                rows[k] = (j0[1] - j0[0]) @ normal[k]
        return mapped, rows, good
