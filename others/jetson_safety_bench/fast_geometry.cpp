// Fixed local hulls, double-precision support and a certified simplex solve.
// C++17. No per-frame vertex transforms or allocations in the native work.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <numeric>
#include <vector>

#if defined(_WIN32)
#define GEOMETRY_EXPORT extern "C" __declspec(dllexport)
#else
#define GEOMETRY_EXPORT extern "C" __attribute__((visibility("default")))
#endif

extern "C" int convex_distance(const double*, int, const double*, int, double*);

namespace {
constexpr double infinity = std::numeric_limits<double>::infinity();
constexpr double guard = 1e-9;

struct V {
    double x = 0, y = 0, z = 0;
    V operator+(V b) const { return {x+b.x,y+b.y,z+b.z}; }
    V operator-(V b) const { return {x-b.x,y-b.y,z-b.z}; }
    V operator*(double s) const { return {x*s,y*s,z*s}; }
    double operator[](int j) const { return j == 0 ? x : j == 1 ? y : z; }
};

double dot(V a,V b) { return a.x*b.x+a.y*b.y+a.z*b.z; }
V cross(V a,V b) { return {a.y*b.z-a.z*b.y,a.z*b.x-a.x*b.z,a.x*b.y-a.y*b.x}; }
double squared(V a) { return dot(a,a); }
double norm(V a) { return std::sqrt(squared(a)); }
V load(const double* p) { return {p[0],p[1],p[2]}; }
void store(double* p,V a) { p[0]=a.x; p[1]=a.y; p[2]=a.z; }
V minimum(V a,V b) { return {std::min(a.x,b.x),std::min(a.y,b.y),std::min(a.z,b.z)}; }
V maximum(V a,V b) { return {std::max(a.x,b.x),std::max(a.y,b.y),std::max(a.z,b.z)}; }

struct Node {
    V low,high;
    int begin,end,first=-1,second=-1;
};

struct Hull {
    std::vector<V> points;
    std::vector<Node> tree;
    V a,b;
    double radius,world_radius;
    V low,high,world_a,world_b,position;
    const double* m = nullptr;
    int build(int begin,int end) {
        V lo=points[begin],hi=lo;
        for (int k=begin+1;k<end;++k) {
            lo=minimum(lo,points[k]); hi=maximum(hi,points[k]);
        }
        const int id=static_cast<int>(tree.size());
        tree.push_back({lo,hi,begin,end});
        if (end-begin>18) {
            const V span=hi-lo;
            const int axis = span.x>=span.y && span.x>=span.z ? 0 : span.y>=span.z ? 1 : 2;
            const int mid=(begin+end)/2;
            std::nth_element(points.begin()+begin,points.begin()+mid,points.begin()+end,
                [axis](V p,V q){return p[axis]<q[axis];});
            const int first=build(begin,mid),second=build(mid,end);
            tree[id].first=first; tree[id].second=second;
        }
        return id;
    }
    V local_axis(V n) const {
        return {n.x*m[0]+n.y*m[3]+n.z*m[6], n.x*m[1]+n.y*m[4]+n.z*m[7],
                n.x*m[2]+n.y*m[5]+n.z*m[8]};
    }
    V world(V p) const { return position+V{dot(p,load(m)),dot(p,load(m+3)),dot(p,load(m+6))}; }
    static double upper(const Node& box,V d) {
        const V p={d.x>=0?box.high.x:box.low.x,d.y>=0?box.high.y:box.low.y,d.z>=0?box.high.z:box.low.z};
        return dot(p,d);
    }
    void lookup(int id,V d,double& best,int& at) const {
        const Node& node=tree[id];
        if (node.first<0) {
            for (int i=node.begin;i<node.end;++i) {
                const double value=dot(points[i],d);
                if (value>best) {best=value;at=i;}
            }
            return;
        }
        const double l=upper(tree[node.first],d),r=upper(tree[node.second],d);
        const double margin=1e-13*(1+std::abs(d.x)+std::abs(d.y)+std::abs(d.z));
        if (l>=r) {
            if (l+margin>=best) lookup(node.first,d,best,at);
            if (r+margin>=best) lookup(node.second,d,best,at);
        } else {
            if (r+margin>=best) lookup(node.second,d,best,at);
            if (l+margin>=best) lookup(node.first,d,best,at);
        }
    }
    V support(V d) const {
        const V local=local_axis(d);
        double best=dot(points[0],local);
        int at=0;
        lookup(0,local,best,at);
        return world(points[at]);
    }
    void pose(const double* pos,const double* matrix,bool need_bounds) {
        position=load(pos); m=matrix;
        if (!need_bounds) return;
        // Transform the exact local AABB using interval arithmetic. It is a
        // broad-phase outer box, so this operation cannot mask a near pair.
        const V lo=tree[0].low,hi=tree[0].high;
        const V mid=world((lo+hi)*.5),half=(hi-lo)*.5;
        const V extent={dot(half,{std::abs(m[0]),std::abs(m[1]),std::abs(m[2])}),
                        dot(half,{std::abs(m[3]),std::abs(m[4]),std::abs(m[5])}),
                        dot(half,{std::abs(m[6]),std::abs(m[7]),std::abs(m[8])})};
        const V margin={guard,guard,guard};
        low=mid-extent-margin; high=mid+extent+margin;
        world_a=world(a); world_b=world(b);
        // The recorded rotations are quantized to float32. Bound the operator
        // norm via the largest absolute row sum of R^T R to keep the spherical
        // sweep conservative even when a matrix is slightly nonorthogonal.
        const V x=local_axis({1,0,0}),y=local_axis({0,1,0}),z=local_axis({0,0,1});
        const V c0={x.x,y.x,z.x},c1={x.y,y.y,z.y},c2={x.z,y.z,z.z};
        const double xy=std::abs(dot(c0,c1)),xz=std::abs(dot(c0,c2)),yz=std::abs(dot(c1,c2));
        world_radius=radius * std::sqrt(std::max({squared(c0)+xy+xz,squared(c1)+xy+yz,squared(c2)+xz+yz}));
    }
};

struct S { V w,p,q; };
S support(const Hull& a,const Hull& b,V n) {
    const V p=a.support(n),q=b.support(n*-1.);
    return {p-q,p,q};
}

struct Simplex {
    std::array<S,4> v{};
    int n=0;
    V p,q,d;
    double best=infinity;
    void offer(const S* points,const int* ids,const double* weights,int size) {
        V point{},first{},second{};
        for (int i=0;i<size;++i) {
            const S& s=points[ids[i]];
            point=point+s.w*weights[i]; first=first+s.p*weights[i]; second=second+s.q*weights[i];
        }
        const double d2=squared(point);
        if (d2>=best) return;
        best=d2; n=0; p=first; q=second; d=point;
        for (int i=0;i<size;++i)
            if (weights[i]>0.) v[n++]=points[ids[i]];
    }
};

void line(Simplex& out,const S* p,int a,int b) {
    const V edge=p[b].w-p[a].w;
    const double length=squared(edge);
    const double t=length>0 ? std::clamp(-dot(edge,p[a].w)/length,0.,1.) : 0.;
    const double w[2]={1-t,t}; const int ids[]={a,b};
    out.offer(p,ids,w,2);
}

void triangle(Simplex& out,const S* p,int a,int b,int c) {
    const V e=p[b].w-p[a].w,f=p[c].w-p[a].w,n=cross(e,f);
    const double denom=squared(n);
    if (denom>1e-27*squared(e)*squared(f)) {
        const double x=-dot(cross(p[a].w,f),n)/denom;
        const double y=-dot(cross(e,p[a].w),n)/denom;
        if (x>=0 && y>=0 && x+y<=1) {
            const double w[3]={1-x-y,x,y}; const int ids[]={a,b,c};
            out.offer(p,ids,w,3);
            return;
        }
    }
    line(out,p,a,b); line(out,p,b,c); line(out,p,c,a);
}

Simplex project(const S* p,int size) {
    Simplex out;
    if (size==1) { const double w[]={1}; const int ids[]={0}; out.offer(p,ids,w,1); }
    else if (size==2) line(out,p,0,1);
    else if (size==3) triangle(out,p,0,1,2);
    else {
        const V e=p[1].w-p[0].w,f=p[2].w-p[0].w,g=p[3].w-p[0].w,r=p[0].w*-1;
        const double det=dot(e,cross(f,g));
        if (std::abs(det)>1e-14*norm(e)*norm(f)*norm(g)) {
            const double x=dot(r,cross(f,g))/det,y=dot(e,cross(r,g))/det,z=dot(e,cross(f,r))/det;
            if (x>=0 && y>=0 && z>=0 && x+y+z<=1) {
                const double w[]={1-x-y-z,x,y,z}; const int ids[]={0,1,2,3};
                out.offer(p,ids,w,4);
                return out;
            }
        }
        triangle(out,p,0,1,2); triangle(out,p,0,1,3);
        triangle(out,p,0,2,3); triangle(out,p,1,2,3);
    }
    return out;
}

struct Workspace {
    std::vector<Hull> shapes;
    std::vector<double> spare_a,spare_b;
    int fallbacks=0;

    int exact(int ia,int ib,double* out) {
        const Hull& a=shapes[ia];
        const Hull& b=shapes[ib];
        V start=b.position-a.position;
        if (squared(start)<1e-16) start={1,0,0};
        S simplex[4]={support(a,b,start)};
        Simplex current=project(simplex,1);
        for (int i=0;i<48;++i) {
            const double upper=std::sqrt(current.best);
            if (upper<=1e-11) {
                out[0]=0.; store(out+1,current.p); store(out+4,current.q);
                return 1;
            }
            const S next=support(a,b,current.d*-1);
            const double lower=std::max(0.,dot(current.d,next.w)/upper);
            if (upper-lower<=1e-10*(1+upper)) {
                // The support planes certify a lower bound. A fixed outward
                // guard covers coordinate arithmetic and exact-bounds pruning.
                out[0]=std::max(0.,std::min(lower,upper)-guard);
                store(out+1,current.p); store(out+4,current.q);
                return 0;
            }
            if (current.n>=4) break;
            bool repeated=false;
            for (int j=0;j<current.n;++j) {
                simplex[j]=current.v[j];
                repeated=repeated || squared(simplex[j].w-next.w)<1e-30;
            }
            if (repeated) break;
            simplex[current.n]=next;
            current=project(simplex,current.n+1);
        }
        ++fallbacks;
        const int na=static_cast<int>(a.points.size()),nb=static_cast<int>(b.points.size());
        for (int k=0;k<na;++k) store(spare_a.data()+3*k,a.world(a.points[k]));
        for (int k=0;k<nb;++k) store(spare_b.data()+3*k,b.world(b.points[k]));
        const int status=convex_distance(spare_a.data(),na,spare_b.data(),nb,out);
        if (status>=0) out[0]=std::max(0.,out[0]-guard);
        else {
            V n=load(out+4)-load(out+1);
            const double length=norm(n);
            if (std::isfinite(length) && length>1e-12) {
                n=n*(1./length);
                const S witness=support(a,b,n);
                out[0]=std::max(0.,dot(witness.q-witness.p,n)-guard);
            } else { out[0]=0.; store(out+1,a.position); store(out+4,b.position); }
        }
        return status;
    }
    void pose(const double* positions,const double* rotations,bool bounds) {
        fallbacks=0;
        for (std::size_t i=0;i<shapes.size();++i) shapes[i].pose(positions+3*i,rotations+9*i,bounds);
    }
};

double aabb(const Hull& a,const Hull& b) {
    return norm(maximum(maximum(a.low-b.high,b.low-a.high),{}));
}

// Exact closest approach of two segments. Their sweep radii are subtracted
// only as an outer-envelope bound, never as a constraint's feature witness.
double segment_distance(V a,V b,V c,V d) {
    const V u=b-a,v=d-c,delta=a-c;
    const double aa=squared(u),bb=dot(u,v),cc=squared(v),dd=dot(u,delta),ee=dot(v,delta);
    double s=0.,t=0.;
    if (aa<=1e-28) t=cc>1e-28 ? std::clamp(ee/cc,0.,1.) : 0.;
    else if (cc<=1e-28) s=std::clamp(-dd/aa,0.,1.);
    else {
        const double det=squared(cross(u,v));
        // At an ill-conditioned near-parallel crossing, fall back to the
        // AABB lower bound instead of risking an overestimated gap.
        if (det<=1e-13*aa*cc) return 0.;
        s=std::clamp((bb*ee-cc*dd)/det,0.,1.);
        t=(bb*s+ee)/cc;
        if (t<0.) {t=0.;s=std::clamp(-dd/aa,0.,1.);}
        if (t>1.) {t=1.;s=std::clamp((bb-dd)/aa,0.,1.);}
    }
    return norm(delta+u*s-v*t);
}

double lower_bound(const Hull& a,const Hull& b) {
    const double envelope=segment_distance(a.world_a,a.world_b,b.world_a,b.world_b)-a.world_radius-b.world_radius-guard;
    return std::max(aabb(a,b),envelope);
}
} // namespace

GEOMETRY_EXPORT void* fast_geometry_create(
        const double* local,const std::int64_t* offsets,int count,const double* capsules) {
    auto* workspace=new Workspace;
    workspace->shapes.resize(count);
    int largest=0;
    for (int i=0;i<count;++i) {
        auto& shape=workspace->shapes[i];
        for (std::int64_t k=offsets[i];k<offsets[i+1];++k) shape.points.push_back(load(local+3*k));
        const int n=static_cast<int>(shape.points.size());
        largest=std::max(largest,n);
        shape.build(0,n);
        shape.a=load(capsules+7*i);
        shape.b=load(capsules+7*i+3);
        shape.radius=capsules[7*i+6];
    }
    workspace->spare_a.resize(largest*3); workspace->spare_b.resize(largest*3);
    return workspace;
}

GEOMETRY_EXPORT void fast_geometry_destroy(void* workspace) {
    delete static_cast<Workspace*>(workspace);
}

GEOMETRY_EXPORT int fast_geometry_pairs(void* workspace,const double* pos,const double* rot,
        const std::int32_t* pairs,int count,double* out,std::int32_t* status) {
    auto& w=*static_cast<Workspace*>(workspace);
    w.pose(pos,rot,false);
    for (int i=0;i<count;++i) status[i]=w.exact(pairs[2*i],pairs[2*i+1],out+7*i);
    return w.fallbacks;
}

GEOMETRY_EXPORT void fast_geometry_capsule_pairs(void* workspace,const double* pos,const double* rot,
        const std::int32_t* pairs,int count,double* out) {
    auto& w=*static_cast<Workspace*>(workspace);
    w.pose(pos,rot,true);
    for (int i=0;i<count;++i) {
        const auto& a=w.shapes[pairs[2*i]];
        const auto& b=w.shapes[pairs[2*i+1]];
        out[i]=segment_distance(a.world_a,a.world_b,b.world_a,b.world_b)-a.world_radius-b.world_radius-guard;
    }
}

GEOMETRY_EXPORT int fast_geometry_groups(void* workspace,const double* pos,const double* rot,
        const std::int32_t* pairs,const std::int32_t* offsets,int groups,
        const double* bands,int cargo,int hand,int rack,int table,int flags,double human_padding,
        std::int32_t* queried,double* results,std::int32_t* status,std::int32_t* counts,
        std::int32_t* previous,std::int32_t* minimum_at) {
    auto& w=*static_cast<Workspace*>(workspace);
    w.pose(pos,rot,true);
    const int has_cargo=flags&1,has_hand=flags&2,placing=flags&4;
    int count=0;
    for (int group=0;group<groups;++group) {
        const int begin=offsets[group],end=offsets[group+1];
        const double pad=group==6 ? human_padding : 0.;
        counts[group]=0; minimum_at[group]=-1;
        if (((group==4 || group==5) && !has_cargo) || (group==6 && !has_hand)) continue;
        const auto allowed=[&](int id) {
            const int a=pairs[2*id],b=pairs[2*id+1];
            return (group!=4 || (b!=rack && (!placing || b!=table))) &&
                   (group!=6 || (b==hand && (has_cargo || a!=cargo))) && id>=begin && id<end;
        };
        double best=infinity, incumbent=infinity;
        const auto query=[&](int id) {
            const int a=pairs[2*id],b=pairs[2*id+1];
            queried[2*count]=a; queried[2*count+1]=b;
            double* out=results+7*count;
            status[count]=w.exact(a,b,out);
            out[0]-=pad;
            if (out[0]<best) {best=out[0];minimum_at[group]=count;previous[group]=id;}
            // Candidate pruning for the nearest-pair receipt needs a feasible
            // upper incumbent. The reported support-plane lower bound alone
            // would permit pruning another pair within its tolerance band.
            if (status[count]>=0) incumbent=std::min(incumbent,norm(load(out+4)-load(out+1))-pad+guard);
            ++count; ++counts[group];
        };
        int prior=previous[group];
        if (prior<begin || prior>=end || !allowed(prior)) {
            prior=-1;
            double lowest=infinity;
            for (int id=begin;id<end;++id) if (allowed(id)) {
                const auto& a=w.shapes[pairs[2*id]];
                const auto& b=w.shapes[pairs[2*id+1]];
                const double bound=aabb(a,b);
                if (bound<lowest) {lowest=bound;prior=id;}
            }
        }
        if (prior>=0) query(prior);
        for (int id=begin;id<end;++id) if (id!=prior && allowed(id)) {
            const auto& a=w.shapes[pairs[2*id]];
            const auto& b=w.shapes[pairs[2*id+1]];
            const double limit=std::max(incumbent,bands[group])+pad;
            if (aabb(a,b)<=limit && lower_bound(a,b)<=limit) query(id);
        }
    }
    return w.fallbacks;
}
