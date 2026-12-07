#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <random>
#include <vector>

namespace b2w_ground {
struct Point {double x,y,z;};
struct Plane {double a=0,b=0,c=0;bool valid=false;std::size_t support=0;};
inline double residual(const Plane& f,const Point& p){return p.z-f.a*p.x-f.b*p.y-f.c;}
inline bool plausible(const Plane& f){return std::isfinite(f.a)&&std::isfinite(f.b)&&std::isfinite(f.c)&&f.c> -1.4&&f.c<-.5&&std::hypot(f.a,f.b)<std::tan(12.*3.141592653589793/180.);}
inline Plane fit(const std::vector<Point>& input){
 // Front floor sample. Bounds intentionally exclude the body and upper shelves.
 // If a broad, near-horizontal floor is not visible, return invalid (no free scan).
 std::vector<Point> selected;
 for(const auto& p:input){double r=std::hypot(p.x,p.y);
  if(std::isfinite(p.x)&&std::isfinite(p.y)&&std::isfinite(p.z)&&p.x>.5&&r>.8&&r<4.&&p.z> -1.8&&p.z<-.3)selected.push_back(p);
 }
 if(selected.size()<200)return {};
 std::mt19937 rng(12);
 if(selected.size()>3000){std::shuffle(selected.begin(),selected.end(),rng);selected.resize(3000);}
 Plane best;std::uniform_int_distribution<std::size_t> pick(0,selected.size()-1);
 for(int iteration=0;iteration<256;iteration++){
  auto p=selected[pick(rng)],q=selected[pick(rng)],r=selected[pick(rng)];
  double ux=q.x-p.x,uy=q.y-p.y,uz=q.z-p.z,vx=r.x-p.x,vy=r.y-p.y,vz=r.z-p.z;
  double nx=uy*vz-uz*vy,ny=uz*vx-ux*vz,nz=ux*vy-uy*vx;
  if(std::abs(nz)<1e-8)continue;
  Plane f{-nx/nz,-ny/nz,(nx*p.x+ny*p.y+nz*p.z)/nz};if(!plausible(f))continue;
  for(const auto& v:selected)if(std::abs(residual(f,v))<.02)f.support++;
  if(f.support>best.support)best=f;
 }
 if(best.support<200||best.support<selected.size()*.4)return {};
 double m[3][4]{};
 for(const auto& p:selected)if(std::abs(residual(best,p))<.02){
  double v[3]={p.x,p.y,1.};for(int i=0;i<3;i++){for(int j=0;j<3;j++)m[i][j]+=v[i]*v[j];m[i][3]+=v[i]*p.z;}
 }
 for(int i=0;i<3;i++){
  int pivot=i;for(int k=i+1;k<3;k++)if(std::abs(m[k][i])>std::abs(m[pivot][i]))pivot=k;
  if(std::abs(m[pivot][i])<1e-9)return {};
  for(int k=i;k<4;k++)std::swap(m[i][k],m[pivot][k]);
  double d=m[i][i];for(int k=i;k<4;k++)m[i][k]/=d;
  for(int j=0;j<3;j++)if(j!=i){d=m[j][i];for(int k=i;k<4;k++)m[j][k]-=d*m[i][k];}
 }
 Plane result{m[0][3],m[1][3],m[2][3]};if(!plausible(result))return {};
 double minx=1e9,maxx=-1e9,miny=1e9,maxy=-1e9;
 for(const auto& p:selected)if(std::abs(residual(result,p))<.02){result.support++;minx=std::min(minx,p.x);maxx=std::max(maxx,p.x);miny=std::min(miny,p.y);maxy=std::max(maxy,p.y);}
 result.valid=result.support>=200&&result.support>=selected.size()*.4&&maxx-minx>1.&&maxy-miny>1.;return result;
}
inline bool obstacle(const Plane& f,const Point& p,double min_height){
 return f.valid&&residual(f,p)/std::sqrt(1.+f.a*f.a+f.b*f.b)>=min_height-1e-6;
}
}
