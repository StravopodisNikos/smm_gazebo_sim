#pragma once
#include <array>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace smm {
using V = std::array<double,3>;
inline V add(V a,V b){for(int i=0;i<3;++i)a[i]+=b[i];return a;}
inline V sub(V a,V b){for(int i=0;i<3;++i)a[i]-=b[i];return a;}
inline V mul(V a,double s){for(double &v:a)v*=s;return a;}
inline double dot(V a,V b){return a[0]*b[0]+a[1]*b[1]+a[2]*b[2];}
inline double norm(V a){return std::sqrt(dot(a,a));}
inline bool finite(V a){return std::all_of(a.begin(),a.end(),[](double x){return std::isfinite(x);});}
struct Geometry{V p,n;double gap,depth;};
inline Geometry geometry(V x,V a,double R){
  if(!finite(x)||!finite(a)||!std::isfinite(R)||R<=0||*std::min_element(a.begin(),a.end())<=0)
    throw std::runtime_error("invalid contact geometry");
  auto f=[&](double l){double s=0;for(int i=0;i<3;++i){double z=a[i]*x[i]/(a[i]*a[i]+l);s+=z*z;}return s-1;};
  if(f(0)<=0)throw std::runtime_error("sphere center inside ellipsoid: model invalid");
  double lo=0, hi=std::max(1e-8,norm(x)*(*std::max_element(a.begin(),a.end())));
  while(f(hi)>0)hi*=2;
  for(int j=0;j<65;++j){double m=(lo+hi)/2;if(f(m)>0)lo=m;else hi=m;}
  V p{};for(int i=0;i<3;++i)p[i]=a[i]*a[i]*x[i]/(a[i]*a[i]+(lo+hi)/2);
  V d=sub(x,p);double D=norm(d);
  return {p,mul(d,1/D),D-R,std::max(0.,R-D)};
}
struct Reaction{V force;double fn,ft,depth_rate;};
inline Reaction reaction(const Geometry &g,V vc,V vp,double k,double b,double mu,double vs,double onset){
  if(!finite(vc)||!finite(vp))throw std::runtime_error("invalid point velocity");
  double dd=-dot(g.n,vc);
  if(g.depth<=0)return {{0,0,0},0,0,dd};
  double fn=std::max(0.,k*g.depth+b*(-std::expm1(-g.depth/onset))*dd);
  V vt=sub(vp,mul(g.n,dot(vp,g.n)));
  V ft=mul(vt,-mu*fn/std::sqrt(dot(vt,vt)+vs*vs));
  return {add(mul(g.n,fn),ft),fn,norm(ft),dd};
}
}
