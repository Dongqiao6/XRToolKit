// Independent convex-polytope distance for the local simulation prototype.
// C++17, no external dependencies. Inputs are world-space convex-hull vertices;
// their ordering and triangle connectivity are irrelevant. This routine does
// not make a curved shape exact when that shape is supplied as sampled vertices.
//
// Build on Windows through the workspace's tools/windows-gcc.py wrapper.
// ABI: out7 = [distance, witness_A.x/y/z, witness_B.x/y/z].
// Return 0: separated and converged; 1: intersecting/touching within tolerance;
//       -1: invalid input; -2: iteration limit; -3: numerical stagnation.
// Negative returns must not be treated as a certified distance. On -2/-3 the
// output still contains the best feasible witness pair found so far.
// Intersections return zero, not penetration depth: EPA is deliberately absent.

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

#if defined(_WIN32)
#define GEOMETRY_EXPORT extern "C" __declspec(dllexport)
#else
#define GEOMETRY_EXPORT extern "C" __attribute__((visibility("default")))
#endif

namespace {
// Extended precision protects the tiny affine systems from Gram-matrix
// cancellation. Input/output remain double precision at the C ABI boundary.
using Real = long double;

struct Vec {
  Real x = 0, y = 0, z = 0;
  Vec operator+(const Vec& b) const { return {x+b.x, y+b.y, z+b.z}; }
  Vec operator-(const Vec& b) const { return {x-b.x, y-b.y, z-b.z}; }
  Vec operator*(Real s) const { return {x*s, y*s, z*s}; }
};

Real dot(const Vec& a, const Vec& b) {
  return a.x*b.x + a.y*b.y + a.z*b.z;
}
Vec cross(const Vec& a, const Vec& b) {
  return {a.y*b.z-a.z*b.y, a.z*b.x-a.x*b.z, a.x*b.y-a.y*b.x};
}
Real norm(const Vec& a) { return std::sqrt(std::max(Real(0), dot(a,a))); }
Vec vertex(const double* data, int i) {
  return {Real(data[3*i]), Real(data[3*i+1]), Real(data[3*i+2])};
}

struct Support {
  Vec w, a, b;  // Minkowski point a-b, plus its original witness pair.
  int ia = 0, ib = 0;
};

Support support(const double* a, int na, const double* b, int nb,
                const Vec& direction) {
  int ia = 0, ib = 0;
  Real best_a = dot(vertex(a,0), direction);
  Real best_b = dot(vertex(b,0), direction);
  for (int i=1; i<na; ++i) {
    const Real score = dot(vertex(a,i), direction);
    if (score > best_a) { best_a=score; ia=i; }
  }
  for (int i=1; i<nb; ++i) {
    const Real score = dot(vertex(b,i), direction);
    if (score < best_b) { best_b=score; ib=i; }
  }
  const Vec pa=vertex(a,ia), pb=vertex(b,ib);
  return {pa-pb, pa, pb, ia, ib};
}

// Partial-pivoting solve for the reduced KKT stationarity equations, at most
// 3x3. Affinely degenerate subsets are skipped: their proper faces are also
// enumerated, so a smaller, well-defined subset represents the same optimum.
bool solve(Real matrix[3][4], int size, Real solution[3]) {
  Real scale=0;
  for (int i=0;i<size;++i)
    for (int j=0;j<size;++j) scale=std::max(scale,std::abs(matrix[i][j]));
  if (!(scale>0)) return false;
  const Real pivot_floor=scale*Real(1e-25L);
  for (int col=0;col<size;++col) {
    int pivot=col;
    for (int row=col+1;row<size;++row)
      if (std::abs(matrix[row][col])>std::abs(matrix[pivot][col])) pivot=row;
    if (std::abs(matrix[pivot][col])<=pivot_floor) return false;
    if (pivot!=col)
      for (int j=col;j<=size;++j) std::swap(matrix[pivot][j],matrix[col][j]);
    for (int row=col+1;row<size;++row) {
      const Real factor=matrix[row][col]/matrix[col][col];
      matrix[row][col]=0;
      for (int j=col+1;j<=size;++j) matrix[row][j]-=factor*matrix[col][j];
    }
  }
  for (int row=size-1;row>=0;--row) {
    Real value=matrix[row][size];
    for (int j=row+1;j<size;++j) value-=matrix[row][j]*solution[j];
    solution[row]=value/matrix[row][row];
    if (!std::isfinite(solution[row])) return false;
  }
  return true;
}

struct Closest {
  std::array<Support,4> points{};
  std::array<Real,4> weights{};
  int size=0;
  Vec v, a, b;
  Real squared=std::numeric_limits<Real>::infinity();
};

// Find the exact closest point in the simplex convex hull by checking all
// nonempty subsets of <=4 points. There can be five temporary points when a
// new support point is appended. Caratheodory's theorem makes four sufficient.
// For a subset w0,...,wk, write v=w0+E*t. E'*(w0+E*t)=0 is the equality-KKT
// system with the sum-to-one constraint eliminated. Barycentric nonnegativity
// then decides whether its affine minimizer lies on the subset's convex hull.
// Use geometric line/plane projections instead of summing almost cancelling
// coordinates for v: near contact, a tiny tangential cancellation error would
// be amplified by division by the separation in the support-plane certificate.
Closest closest(const std::array<Support,5>& points, int size) {
  Closest best;
  for (unsigned mask=1;mask<(1u<<size);++mask) {
    int ids[4], count=0;
    bool too_many=false;
    for (int i=0;i<size;++i) if (mask&(1u<<i)) {
      if (count==4) { too_many=true; break; }
      ids[count++]=i;
    }
    if (too_many) continue;
    Real weights[4]={1,0,0,0};
    Vec affine=points[ids[0]].w;
    if (count>1) {
      Vec edges[3];
      for (int i=0;i<count-1;++i) edges[i]=points[ids[i+1]].w-points[ids[0]].w;
      Real solution[3]{};
      const Vec origin=points[ids[0]].w;
      if (count==2) {
        const Real length_squared=dot(edges[0],edges[0]);
        if (!(length_squared>0)) continue;
        solution[0]=-dot(edges[0],origin)/length_squared;
        affine=cross(edges[0],cross(origin,edges[0]))*(Real(1)/length_squared);
      } else if (count==3) {
        const Vec normal=cross(edges[0],edges[1]);
        const Real area_squared=dot(normal,normal);
        if (!(area_squared>Real(1e-28L)*dot(edges[0],edges[0])*dot(edges[1],edges[1]))) continue;
        affine=normal*(dot(origin,normal)/area_squared);
        const Vec displacement=affine-origin;
        solution[0]=dot(cross(displacement,edges[1]),normal)/area_squared;
        solution[1]=dot(cross(edges[0],displacement),normal)/area_squared;
      } else {
        // A nondegenerate tetrahedron's affine hull is all of R^3. Solve
        // E*t=-w0 directly, avoiding the squared condition number of E'*E.
        Real matrix[3][4]={
          {edges[0].x,edges[1].x,edges[2].x,-origin.x},
          {edges[0].y,edges[1].y,edges[2].y,-origin.y},
          {edges[0].z,edges[1].z,edges[2].z,-origin.z}};
        if (!solve(matrix,3,solution)) continue;
        affine={0,0,0};
      }
      for (int i=1;i<count;++i) {
        weights[i]=solution[i-1]; weights[0]-=weights[i];
      }
    }
    bool feasible=true, clamped=false;
    Real total=0;
    for (int i=0;i<count;++i) {
      if (weights[i]<Real(-1e-13L)) { feasible=false; break; }
      clamped=clamped || weights[i]<0;
      weights[i]=std::max(Real(0),weights[i]); total+=weights[i];
    }
    if (!feasible || !(total>0)) continue;
    Vec v{},a{},b{};
    for (int i=0;i<count;++i) {
      weights[i]/=total;
      v=v+points[ids[i]].w*weights[i];
      a=a+points[ids[i]].a*weights[i];
      b=b+points[ids[i]].b*weights[i];
    }
    Real coordinate_scale=1;
    for (int i=0;i<count;++i) coordinate_scale=std::max(coordinate_scale,norm(points[ids[i]].w));
    // Only replace roundoff from the feasible convex combination. This guard
    // prevents an ill-conditioned affine solve from inventing an interior
    // point when its barycentric witnesses do not actually reconstruct it.
    if (!clamped && norm(affine-v)<=Real(64)*std::numeric_limits<Real>::epsilon()*coordinate_scale)
      v=affine;
    const Real squared=dot(v,v);
    if (squared<best.squared) {
      best=Closest{}; best.squared=squared; best.v=v; best.a=a; best.b=b;
      for (int i=0;i<count;++i) if (weights[i]>Real(1e-18L)) {
        best.points[best.size]=points[ids[i]];
        best.weights[best.size]=weights[i];
        ++best.size;
      }
    }
  }
  return best;
}

void output(const Closest& point, double* out, bool intersects=false) {
  out[0]=intersects?0.0:double(std::sqrt(std::max(Real(0),point.squared)));
  out[1]=double(point.a.x); out[2]=double(point.a.y); out[3]=double(point.a.z);
  out[4]=double(point.b.x); out[5]=double(point.b.y); out[6]=double(point.b.z);
}

bool bounds(const double* data, int count, Vec& center, Real& diagonal) {
  Vec low=vertex(data,0), high=low;
  for (int i=0;i<count;++i) {
    const Vec v=vertex(data,i);
    if (!std::isfinite(v.x)||!std::isfinite(v.y)||!std::isfinite(v.z)) return false;
    low.x=std::min(low.x,v.x); low.y=std::min(low.y,v.y); low.z=std::min(low.z,v.z);
    high.x=std::max(high.x,v.x); high.y=std::max(high.y,v.y); high.z=std::max(high.z,v.z);
  }
  center=(low+high)*Real(.5L); diagonal=norm(high-low);
  return true;
}
}  // namespace

GEOMETRY_EXPORT int convex_distance(const double* a, int na,
                                    const double* b, int nb, double* out7) {
  if (!out7) return -1;
  for (int i=0;i<7;++i) out7[i]=std::numeric_limits<double>::quiet_NaN();
  if (!a||!b||na<=0||nb<=0) return -1;
  Vec ca,cb; Real da=0,db=0;
  if (!bounds(a,na,ca,da)||!bounds(b,nb,cb,db)) return -1;
  const Real scale=std::max(Real(1),da+db);
  // The stopping certificate is a distance upper/lower-bound gap, not just
  // small movement of iterates. Typical meter-scale error is below 1e-9 m.
  const Real absolute_tolerance=Real(1e-11L)*scale;
  const Real intersection_tolerance=Real(1e-12L)*scale;
  Vec direction=cb-ca;
  if (norm(direction)<intersection_tolerance) direction={1,0,0};
  std::array<Support,5> simplex{};
  simplex[0]=support(a,na,b,nb,direction);
  Closest current=closest(simplex,1);
  for (int iteration=0;iteration<256;++iteration) {
    const Real upper=std::sqrt(std::max(Real(0),current.squared));
    if (upper<=intersection_tolerance) { output(current,out7,true); return 1; }
    const Support next=support(a,na,b,nb,current.v*Real(-1));
    // Every Minkowski point has projection >= this support plane's offset.
    // Its nonnegative offset is a valid lower bound on the true separation.
    const Real lower=std::max(Real(0),dot(current.v,next.w)/upper);
    const Real gap=std::max(Real(0),upper-lower);
    const Real tolerance=absolute_tolerance+Real(1e-12L)*upper;
    if (gap<=tolerance) { output(current,out7); return 0; }
    bool repeated=false;
    for (int i=0;i<current.size;++i) {
      if ((current.points[i].ia==next.ia && current.points[i].ib==next.ib) ||
          norm(current.points[i].w-next.w)<=Real(1e-16L)*scale) repeated=true;
      simplex[i]=current.points[i];
    }
    if (repeated) {
      output(current,out7);
      // Permit only a still-bounded tiny roundoff gap; otherwise tell the caller
      // that convergence was not established instead of silently returning safe.
      return gap<=Real(8)*tolerance?0:-3;
    }
    simplex[current.size]=next;
    Closest updated=closest(simplex,current.size+1);
    if (!updated.size || !std::isfinite(updated.squared)) {
      output(current,out7); return -3;
    }
    current=updated;
  }
  output(current,out7);
  return -2;
}
