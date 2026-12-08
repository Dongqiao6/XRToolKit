// Shared FK, collision Jacobians and two-hand closure solver inputs.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <vector>

#ifdef _WIN32
#define WB_EXPORT extern "C" __declspec(dllexport)
#else
#define WB_EXPORT extern "C"
#endif

namespace {
using V = std::array<double, 3>;
using R = std::array<double, 9>;
constexpr int variables = 14;
constexpr int joints = 15;
constexpr R identity = {1,0,0,0,1,0,0,0,1};
constexpr V up = {0,0,1};

V v(const double* data) { return {data[0],data[1],data[2]}; }
R r(const double* data) {
    R result;
    std::copy_n(data, 9, result.begin());
    return result;
}
V plus(V a,V b) { return {a[0]+b[0],a[1]+b[1],a[2]+b[2]}; }
V minus(V a,V b) { return {a[0]-b[0],a[1]-b[1],a[2]-b[2]}; }
V times(V a,double s) { return {a[0]*s,a[1]*s,a[2]*s}; }
V cross(V a,V b) {return {a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]}; }
double dot(V a,V b) {return a[0]*b[0]+a[1]*b[1]+a[2]*b[2];}
double norm(V a) {return std::sqrt(dot(a,a));}
V mulv(R a,V b) {return {dot(v(a.data()),b),dot(v(a.data()+3),b),dot(v(a.data()+6),b)};}
R multiply(R a,R b) {
    R value;
    for (int i=0;i<3;++i) for (int j=0;j<3;++j)
        value[3*i+j]=a[3*i]*b[j]+a[3*i+1]*b[3+j]+a[3*i+2]*b[6+j];
    return value;
}
R transpose(R a) {return {a[0],a[3],a[6],a[1],a[4],a[7],a[2],a[5],a[8]};}
R rotation(V a,double angle) {
    const double c=std::cos(angle), s=std::sin(angle), d=1.-c;
    const auto [x,y,z]=a;
    return {c+x*x*d,x*y*d-z*s,x*z*d+y*s,
            y*x*d+z*s,c+y*y*d,y*z*d-x*s,
            z*x*d-y*s,z*y*d+x*s,c+z*z*d};
}
V log_rotation(R q) {
    // Extract the quaternion using its largest component.  This remains
    // well-conditioned both at zero and at pi.
    const double trace=q[0]+q[4]+q[8];
    double w;
    V axis;
    if (trace>0.) {
        const double s=2.*std::sqrt(1.+trace);
        w=.25*s; axis={(q[7]-q[5])/s,(q[2]-q[6])/s,(q[3]-q[1])/s};
    } else if (q[0]>=q[4] && q[0]>=q[8]) {
        const double s=2.*std::sqrt(std::max(0.,1.+q[0]-q[4]-q[8]));
        w=(q[7]-q[5])/s; axis={.25*s,(q[1]+q[3])/s,(q[2]+q[6])/s};
    } else if (q[4]>=q[8]) {
        const double s=2.*std::sqrt(std::max(0.,1.+q[4]-q[0]-q[8]));
        w=(q[2]-q[6])/s; axis={(q[1]+q[3])/s,.25*s,(q[5]+q[7])/s};
    } else {
        const double s=2.*std::sqrt(std::max(0.,1.+q[8]-q[0]-q[4]));
        w=(q[3]-q[1])/s; axis={(q[2]+q[6])/s,(q[5]+q[7])/s,.25*s};
    }
    if (w<0.) {w=-w; axis=times(axis,-1.);}
    const double length=norm(axis);
    return times(axis,length<1e-15 ? 2. : 2.*std::atan2(length,w)/length);
}

struct Pose { V p={0,0,0}; R rot=identity; };
struct Workspace {
    explicit Workspace(int n): poses(n) {}
    std::vector<Pose> poses;
    std::array<V,joints> axis, origin;
};
Pose pose(const double* data) {return {v(data),r(data+3)};}
Pose compose(Pose base,Pose offset) {return {plus(base.p,mulv(base.rot,offset.p)),multiply(base.rot,offset.rot)};}
void save(Pose p,double* p_out,double* r_out) {
    std::copy(p.p.begin(),p.p.end(),p_out);
    std::copy(p.rot.begin(),p.rot.end(),r_out);
}
void twist(double* jac,int column,V linear,V angular) {
    for(int i=0;i<3;++i) {
        jac[i*variables+column]=linear[i];
        jac[(i+3)*variables+column]=angular[i];
    }
}
}

WB_EXPORT void* wholebody_create(int bodies) {
    if(bodies<=0) return nullptr;
    try { return new Workspace(bodies); } catch (...) { return nullptr; }
}
WB_EXPORT void wholebody_destroy(void* handle) { delete static_cast<Workspace*>(handle); }

WB_EXPORT void wholebody_fk(
    void* handle,const double* q,const std::int32_t* parents,const double* body_poses,
    const std::int32_t* joint_offsets,const std::int32_t* joint_order,
    const std::int32_t* joint_kind,const double* joint_data,const std::int32_t* geom_bodies,
    const double* geoms,int geom_count,const std::int32_t* tcp_bodies,const double* tcps,
    double* geom_pos,double* geom_rot,double* origins,double* axes,double* pivot,
    double* tcp_pos,double* tcp_rot,double* tcp_jac) {
    auto& w=*static_cast<Workspace*>(handle);
    for (std::size_t b=0;b<w.poses.size();++b) {
        Pose current=pose(body_poses+12*b);
        if (parents[b]>=0) current=compose(w.poses[parents[b]],current);
        for(int k=joint_offsets[b];k<joint_offsets[b+1];++k) {
            const int idx=joint_order[k];
            const auto* data=joint_data+7*idx;
            const V local_axis=v(data), local_anchor=v(data+3);
            w.axis[idx]=mulv(current.rot,local_axis);
            w.origin[idx]=plus(current.p,mulv(current.rot,local_anchor));
            const double delta=q[idx]-data[6];
            if (joint_kind[idx]==2) {
                current.p=plus(current.p,times(w.axis[idx],delta));
            } else {
                current.rot=multiply(current.rot,rotation(local_axis,delta));
                current.p=minus(w.origin[idx],mulv(current.rot,local_anchor));
            }
        }
        w.poses[b]=current;
    }
    for(int i=0;i<geom_count;++i)
        save(compose(w.poses[geom_bodies[i]],pose(geoms+12*i)),geom_pos+3*i,geom_rot+9*i);
    for(int i=0;i<12;++i) {
        std::copy(w.origin[i+3].begin(),w.origin[i+3].end(),origins+3*i);
        std::copy(w.axis[i+3].begin(),w.axis[i+3].end(),axes+3*i);
    }
    std::copy(w.origin[2].begin(),w.origin[2].end(),pivot);
    V heading{std::cos(q[2]),std::sin(q[2]),0.};
    for(int side=0;side<2;++side) {
        const Pose tcp=compose(w.poses[tcp_bodies[side]],pose(tcps+12*side));
        save(tcp,tcp_pos+3*side,tcp_rot+9*side);
        double* j=tcp_jac+6*variables*side;
        std::fill_n(j,6*variables,0.);
        twist(j,0,heading,{0,0,0});
        twist(j,1,cross(up,minus(tcp.p,w.origin[2])),up);
        for(int joint=3+6*side;joint<9+6*side;++joint)
            twist(j,joint-1,cross(w.axis[joint],minus(tcp.p,w.origin[joint])),w.axis[joint]);
    }
}

WB_EXPORT void wholebody_relative(
    const double* local_anchor,const double* local_rot,const double* tcp_pos,const double* tcp_rot,
    const double* tcp_jac,const double* gain,const double* track,const double* guard,
    const double* slack,double guard_gain,double* error,double* relative,double* mean,
    double* anchor_pos,double* anchor_rot,double* a,double* b,double* cap) {
    std::array<Pose,2> anchors;
    double jac[2][6*variables];
    for(int side=0;side<2;++side) {
        const Pose tcp={v(tcp_pos+3*side),r(tcp_rot+9*side)};
        const V offset=mulv(tcp.rot,v(local_anchor+3*side));
        anchors[side]={plus(tcp.p,offset),multiply(tcp.rot,r(local_rot+9*side))};
        save(anchors[side],anchor_pos+3*side,anchor_rot+9*side);
        const double* source=tcp_jac+6*variables*side;
        std::copy_n(source,6*variables,jac[side]);
        for(int j=0;j<variables;++j) {
            V angular{source[3*variables+j],source[4*variables+j],source[5*variables+j]};
            V effect=cross(angular,offset);
            for(int k=0;k<3;++k) jac[side][k*variables+j]+=effect[k];
        }
    }
    const V translation=minus(anchors[1].p,anchors[0].p);
    const V angle=log_rotation(multiply(anchors[1].rot,transpose(anchors[0].rot)));
    std::copy(translation.begin(),translation.end(),error);
    std::copy(angle.begin(),angle.end(),error+3);
    for(int axis=0;axis<6;++axis) {
        for(int j=0;j<variables;++j) {
            const int k=axis*variables+j;
            relative[k]=jac[1][k]-jac[0][k];
            mean[k]=.5*(jac[1][k]+jac[0][k]);
        }
        for(int direction=0;direction<2;++direction) {
            const double sign=direction==0 ? 1. : -1.;
            const int k=4*axis+2*direction;
            for(int j=0;j<variables;++j) a[k*variables+j]=a[(k+1)*variables+j]=sign*relative[axis*variables+j];
            b[k]=guard_gain*(-guard[axis]-sign*error[axis]);
            b[k+1]=-sign*gain[axis]*error[axis]-track[axis];
            cap[k]=0.;
            cap[k+1]=slack[axis];
        }
    }
}

// Pairs/results are the fast_geometry.cpp ABI.  A selected group determines
// the physical floor, and ancestor weights carry both object grip chains.
WB_EXPORT int wholebody_collision(
    const std::int32_t* pairs,const double* results,const std::int32_t* statuses,
    const std::int32_t* group_counts,int group_count,const double* bands,const double* floors,
    const double* positions,const double* radii,const double* joint_weights,const double* base_weights,
    const double* origins,const double* axes,const double* pivot_data,double yaw,
    const double* hand_velocity,int hand,int cargo,int table,const std::int32_t* fingers,int flags,
    double gain,double* out_a,double* out_b,std::int32_t* out_query,std::int32_t* out_group,
    double* points,double* normals,double* closing) {
    const bool attached=flags&1,supported=flags&2,placing=flags&4,releasing=flags&8,raw=flags&16;
    const V pivot=v(pivot_data), heading={std::cos(yaw),std::sin(yaw),0.};
    const V hand_v=v(hand_velocity);
    int query=0, rows=0;
    for(int group=0;group<group_count;++group) {
        for(int k=0;k<group_counts[group];++k,++query) {
            const int a=pairs[2*query],b=pairs[2*query+1];
            const auto* result=results+7*query;
            V p=v(result+1),q=v(result+4);
            V normal=minus(q,p);
            double length=norm(normal);
            if (length<1e-10) {
                normal=minus(v(positions+3*b),v(positions+3*a));
                length=norm(normal);
            }
            normal=times(normal,1./std::max(length,1e-10));
            p=plus(p,times(normal,radii[a]));
            q=minus(q,times(normal,radii[b]));
            std::copy(p.begin(),p.end(),points+6*query);
            std::copy(q.begin(),q.end(),points+6*query+3);
            std::copy(normal.begin(),normal.end(),normals+3*query);
            closing[query]=b==hand ? dot(normal,hand_v) : 0.;
            double distance=result[0];
            if (raw) distance-=radii[a]+radii[b];
            if (statuses[query]<0 || !(distance<bands[group])) continue;
            const double base_a = a==cargo ? double(attached) : base_weights[a];
            const double base_b = b==cargo ? double(attached) : base_weights[b];
            auto* row=out_a+variables*rows;
            row[0]=(base_b-base_a)*dot(normal,heading);
            row[1]=base_b*dot(normal,cross(up,minus(q,pivot)))-base_a*dot(normal,cross(up,minus(p,pivot)));
            for(int j=0;j<12;++j) {
                const V axis=v(axes+3*j), origin=v(origins+3*j), term=cross(normal,axis);
                row[j+2]= (b!=cargo || attached ? joint_weights[12*b+j]*dot(term,minus(q,origin)) : 0.)
                         -(a!=cargo || attached ? joint_weights[12*a+j]*dot(term,minus(p,origin)) : 0.);
            }
            out_group[rows]=group;
            out_query[rows]=query;
            double floor=floors[group];
            if (group==4 && supported) floor=.008;
            if (group==3 && placing && b==table && fingers[a]) floor=.005;
            if (group==5 && (supported || releasing)) floor=.004;
            out_b[rows]=-gain*(distance-floor)-closing[query];
            ++rows;
        }
    }
    return rows;
}
