"""Independent NumPy/SciPy reference for the retained JAKA kinematics."""

import numpy as np
from scipy.spatial.transform import Rotation


def reference_fk(model,q):
    parent = model['parents']
    local_p = model['body_poses'][:,:3]
    local_r = model['body_poses'][:,3:].reshape(-1,3,3)
    p = np.empty_like(local_p)
    r = np.empty_like(local_r)
    origins = np.empty((15,3))
    axes = np.empty_like(origins)
    joint=model['joint_data']
    offsets=model['joint_offsets']
    order=model['joint_order']
    relative=Rotation.from_rotvec((q[2:]-joint[2:,6])[:,None]*joint[2:,:3]).as_matrix()
    for body,upstream in enumerate(parent):
        if upstream==-1:
            p[body],r[body]=local_p[body],local_r[body]
        else:
            p[body]=p[upstream]+r[upstream]@local_p[body]
            r[body]=r[upstream]@local_r[body]
        for i in order[offsets[body]:offsets[body+1]]:
            vector,anchor=joint[i,:3],joint[i,3:6]
            axes[i],origins[i]=r[body]@vector,p[body]+r[body]@anchor
            if model['joint_kind'][i]==2:
                p[body]+=(q[i]-joint[i,6])*axes[i]
            else:
                r[body]=r[body]@relative[i-2]
                p[body]=origins[i]-r[body]@anchor

    def attach(body,data):
        xyz=p[body]+np.einsum('mij,mj->mi',r[body],data[:,:3])
        orientation=r[body]@data[:,3:].reshape(-1,3,3)
        return xyz,orientation

    tcp_p,tcp_r=attach(model['tcp_bodies'],model['tcp_poses'])
    geom_p,geom_r=attach(model['geom_bodies'],model['geom_poses'])
    j=np.zeros((2,6,14))
    identity=np.array([0,0,1.])
    j[:,:3,0]=[np.cos(q[2]),np.sin(q[2]),0.]
    j[:,:3,1]=np.cross(identity,tcp_p-origins[2])
    j[:,3:,1]=identity
    for side,arm in enumerate((slice(3,9),slice(9,15))):
        region=slice(2+6*side,8+6*side)
        j[side,:3,region]=np.cross(axes[arm],tcp_p[side]-origins[arm]).T
        j[side,3:,region]=axes[arm].T
    return geom_p,geom_r,origins[3:],axes[3:],origins[2],tcp_p,tcp_r,j


def reference_closure(anchor_p,anchor_r,tcp_p,tcp_r,tcp_j,gain,track,guard,slack,guard_gain):
    offset=np.einsum('mij,mj->mi',tcp_r,anchor_p)
    p=tcp_p+offset
    r=tcp_r@anchor_r
    relative=tcp_j.copy()
    relative[:,:3,:]+=np.cross(relative[:,3:,:].transpose(0,2,1),offset[:,None,:]).transpose(0,2,1)
    angle=Rotation.from_matrix(r[1]@r[0].T).as_rotvec()
    error=np.r_[p[1]-p[0],angle]
    jac=relative[1]-relative[0]
    a=np.empty((24,14)); b=np.empty(24); cap=np.zeros(24)
    a[0::4]=a[1::4]=jac
    a[2::4]=a[3::4]=-jac
    b[0::4]=guard_gain*(-guard-error)
    b[2::4]=guard_gain*(-guard+error)
    b[1::4]=-gain*error-track
    b[3::4]=gain*error-track
    cap[1::4]=cap[3::4]=slack
    return error,jac,relative.mean(axis=0),p,r,a,b,cap
