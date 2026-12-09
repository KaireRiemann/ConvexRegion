// Offline union-volume audit; no ROS dependency, does not modify extraction.
#include <vector>
#include <cmath>
#include <cstdint>
struct Geometry {
 const double* h; const int* offsets; int nr;
 bool contains(const double* c,int r) const {
  for(int j=offsets[r];j<offsets[r+1];++j) {
   const double* p=h+4*j;
   if(p[0]*c[0]+p[1]*c[1]+p[2]*c[2]+p[3]>1e-8) return false;
  }
  return true;
 }
 // 1 contained, 0 possibly intersecting, -1 certified disjoint.
 int cube(const double* c,double half,int r) const {
  bool inside=true;
  for(int j=offsets[r];j<offsets[r+1];++j) {
   const double* p=h+4*j;
   double d=p[0]*c[0]+p[1]*c[1]+p[2]*c[2]+p[3];
   double support=half*(std::abs(p[0])+std::abs(p[1])+std::abs(p[2]));
   if(d-support>1e-8) return -1;
   if(d+support>1e-8) inside=false;
  }
  return inside?1:0;
 }
};
extern "C" void point_counts(const double* xyz,int n,const double* h,const int* offsets,int nr,int* out) {
 Geometry g{h,offsets,nr};
 for(int i=0;i<n;++i) {out[i]=0;for(int r=0;r<nr;++r) out[i]+=g.contains(xyz+3*i,r);}
}
void recurse(const Geometry& g,const double* c,double half,const std::vector<int>& candidates,int level,int depth,double volume,double* lower,double* upper) {
 std::vector<int> next;next.reserve(candidates.size());
 for(int r:candidates) {
  int kind=g.cube(c,half,r);
  if(kind==1) {
   for(int d=level;d<=depth;++d) {lower[d]+=volume;upper[d]+=volume;}
   return;
  }
  if(kind==0) next.push_back(r);
 }
 if(next.empty()) return;
 upper[level]+=volume;
 if(level==depth) return;
 for(int x:{-1,1}) for(int y:{-1,1}) for(int z:{-1,1}) {
  double child[3]={c[0]+x*half/2,c[1]+y*half/2,c[2]+z*half/2};
  recurse(g,child,half/2,next,level+1,depth,volume/8,lower,upper);
 }
}
extern "C" void volume_bounds(const double* xyz,int n,const double* h,const int* offsets,int nr,double half,int depth,double* lower,double* upper) {
 Geometry g{h,offsets,nr};std::vector<int> all;
 for(int r=0;r<nr;++r) all.push_back(r);
 for(int d=0;d<=depth;++d) lower[d]=upper[d]=0;
 for(int i=0;i<n;++i) recurse(g,xyz+3*i,half,all,0,depth,1.0,lower,upper);
}
