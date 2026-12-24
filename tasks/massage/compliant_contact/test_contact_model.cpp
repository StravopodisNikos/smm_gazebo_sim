#include "contact_model.hpp"
#include <cassert>
#include <iostream>
using namespace smm;
int main(){
 V a{.32,.20,.06}; double R=.025;
 auto calc=[&](double d){return geometry({0,0,a[2]+R-d},a,R);};
 auto g=calc(.0004);
 assert(std::abs(g.depth-.0004)<1e-12);
 auto f=reaction(g,{0,0,0},{.01,0,0},5000,30,.3,.002,.0002);
 assert(std::abs(f.fn-2)<1e-9 && f.force[0]<0 && f.ft<.6);
 assert(reaction(calc(-.001),{0,0,-1},{0,0,-1},5000,30,.3,.002,.0002).fn==0);
 assert(reaction(g,{0,0,-.01},{0,0,-.01},5000,30,.3,.002,.0002).fn>2);
 assert(reaction(g,{0,0,1},{0,0,1},5000,30,.3,.002,.0002).fn==0);
 V p{-.18,.055,.06*std::sqrt(1-std::pow(.18/.32,2)-std::pow(.055/.20,2))};
 V n{p[0]/(.32*.32),p[1]/(.20*.20),p[2]/(.06*.06)};n=mul(n,1/norm(n));
 auto q=geometry(add(p,mul(n,R-.001)),a,R);
 assert(norm(sub(q.p,p))<1e-12 && norm(sub(q.n,n))<1e-12 && std::abs(q.depth-.001)<1e-12);
 assert(std::abs(reaction(q,{0,0,0},{0,0,0},5000,30,.3,.002,.0002).fn-5)<1e-9);
 bool fail=false;try{geometry({0,0,0},a,R);}catch(...){fail=true;}assert(fail);
 std::cout<<"Contact math PASS: static force, damping, friction, separation, oblique projection, invalid geometry\n";
}
