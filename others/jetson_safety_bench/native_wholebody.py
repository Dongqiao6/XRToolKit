"""MuJoCo-free ctypes bindings for the shared native whole-body calculation."""

import ctypes as ct
from pathlib import Path

import numpy as np


def pointer(array):
    return ct.c_void_p(array.ctypes.data)


def packed(value, dtype=np.float64):
    return np.ascontiguousarray(value, dtype=dtype)


MODEL_KEYS = ('parents','body_poses','joint_offsets','joint_order','joint_kind','joint_data',
              'geom_bodies','geom_poses','tcp_bodies','tcp_poses')
INTEGER_KEYS = {'parents','joint_offsets','joint_order','joint_kind','geom_bodies','tcp_bodies'}


class NativeWholeBody:
    def __init__(self, library, model):
        self.model = {name: packed(model[name], np.int32 if name in INTEGER_KEYS else np.float64)
                      for name in MODEL_KEYS}
        nb = len(self.model['parents'])
        ng = self.geom_count = len(self.model['geom_bodies'])
        expected = {'parents':(nb,), 'body_poses':(nb,12), 'joint_offsets':(nb+1,),
                    'joint_order':(15,), 'joint_kind':(15,), 'joint_data':(15,7),
                    'geom_bodies':(ng,), 'geom_poses':(ng,12), 'tcp_bodies':(2,), 'tcp_poses':(2,12)}
        if any(self.model[k].shape != shape or not np.isfinite(self.model[k]).all()
               for k, shape in expected.items()):
            raise ValueError('Invalid packed whole-body model shape or non-finite calibration')
        parents=self.model['parents']
        off=self.model['joint_offsets']
        if (not nb or not np.all((-1 <= parents) & (parents < np.arange(nb)))
                or off[0] != 0 or off[-1] != 15 or np.any(np.diff(off)<0)
                or not np.array_equal(np.sort(self.model['joint_order']), np.arange(15))
                or not np.array_equal(self.model['joint_kind'], np.r_[2,2,np.full(13,3)])
                or np.any(self.model['geom_bodies']<0) or np.any(self.model['geom_bodies']>=nb)
                or np.any(self.model['tcp_bodies']<0) or np.any(self.model['tcp_bodies']>=nb)):
            raise ValueError('Invalid body topology or non-JAKA joint mapping')
        self.dll = ct.CDLL(str(Path(library).resolve()))
        p, n, f = ct.c_void_p, ct.c_int, ct.c_double
        self.dll.wholebody_create.argtypes = [n]
        self.dll.wholebody_create.restype = p
        self.dll.wholebody_destroy.argtypes = [p]
        self.dll.wholebody_destroy.restype = None
        self.dll.wholebody_fk.argtypes = [p]*10+[n]+[p]*10
        self.dll.wholebody_fk.restype = None
        self.dll.wholebody_relative.argtypes = [p]*9+[f]+[p]*8
        self.dll.wholebody_relative.restype = None
        self.dll.wholebody_collision.argtypes = [p]*4+[n]+[p]*9+[f,p,n,n,n,p,n,f]+[p]*7
        self.dll.wholebody_collision.restype = n
        self.handle = self.dll.wholebody_create(nb)
        if not self.handle:
            raise RuntimeError('Native whole-body workspace initialization failed')
        self.q = np.empty(15)
        self.geom_pos = np.empty((ng,3))
        self.geom_rot = np.empty((ng,3,3))
        self.origin, self.axis = np.empty((12,3)), np.empty((12,3))
        self.pivot = np.empty(3)
        self.tcp_pos, self.tcp_rot, self.tcp_jac = np.empty((2,3)), np.empty((2,3,3)), np.empty((2,6,14))
        self.error, self.relative, self.mean = np.empty(6), np.empty((6,14)), np.empty((6,14))
        self.anchor_pos, self.anchor_rot = np.empty((2,3)), np.empty((2,3,3))
        self.chain_a, self.chain_b, self.chain_caps = np.empty((24,14)), np.empty(24), np.empty(24)
        md = self.model
        self._fk_model = (*(pointer(md[k]) for k in MODEL_KEYS[:8]),ng,*(pointer(md[k]) for k in MODEL_KEYS[8:]))
        self._fk_out = tuple(map(pointer,(self.geom_pos,self.geom_rot,self.origin,self.axis,self.pivot,
                                          self.tcp_pos,self.tcp_rot,self.tcp_jac)))

    def __del__(self):
        if getattr(self,'handle',None):
            self.dll.wholebody_destroy(self.handle)
            self.handle = None

    def evaluate(self, q, *, validated=False):
        if not validated and (np.shape(q)!=(15,) or not np.isfinite(q).all()):
            raise ValueError('FK requires the calibrated 15-element configuration')
        np.copyto(self.q,q)
        self.dll.wholebody_fk(self.handle,pointer(self.q),*self._fk_model,*self._fk_out)
        return self

    def closure(self, positions, rotations, gain, track, guard, slack, guard_gain):
        arrays=tuple(map(packed,(positions,rotations,self.tcp_pos,self.tcp_rot,self.tcp_jac,gain,track,guard,slack)))
        outputs=(self.error,self.relative,self.mean,self.anchor_pos,self.anchor_rot,
                 self.chain_a,self.chain_b,self.chain_caps)
        self.dll.wholebody_relative(*map(pointer,arrays),float(guard_gain),
                                     *map(pointer,outputs))
        return self


class NativeCollisionRows:
    def __init__(self, native, capacity, bands, floors, radii, ancestry, mobile, *,
                 human, cargo, table, fingers):
        self.dll=native.dll
        self.capacity=capacity
        self.bands,self.floors,self.radii,self.ancestry,self.mobile=map(packed,(bands,floors,radii,ancestry,mobile))
        self.fingers=packed(fingers,np.int32)
        self.human,self.cargo,self.table=int(human),int(cargo),int(table)
        self.A,self.b=np.empty((capacity,14)),np.empty(capacity)
        self.query,self.group=np.empty(capacity,dtype=np.int32),np.empty(capacity,dtype=np.int32)
        self.points,self.normals,self.closing=np.empty((capacity,2,3)),np.empty((capacity,3)),np.empty(capacity)
        self._buffers=tuple(map(pointer,(self.A,self.b,self.query,self.group,self.points,self.normals,self.closing)))

    def assemble(self,pairs,results,status,counts,positions,origins,axes,pivot,yaw,
                 hand_velocity,flags,gain=3.2):
        length=len(pairs)
        if length>self.capacity or results.shape!=(length,7) or len(status)!=length:
            raise ValueError('Invalid native collision witness buffers')
        return self.dll.wholebody_collision(
            pointer(pairs),pointer(results),pointer(status),pointer(counts),len(counts),
            pointer(self.bands),pointer(self.floors),pointer(positions),pointer(self.radii),
            pointer(self.ancestry),pointer(self.mobile),pointer(origins),pointer(axes),pointer(pivot),
            float(yaw),pointer(hand_velocity),self.human,self.cargo,self.table,
            pointer(self.fingers),int(flags),float(gain),*self._buffers)
