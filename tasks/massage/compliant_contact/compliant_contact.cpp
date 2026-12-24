#include "contact_model.hpp"
#include <gz/sim/System.hh>
#include <gz/sim/World.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/Events.hh>
#include <gz/sim/EventManager.hh>
#include <gz/math/Pose3.hh>
#include <gz/sim/components/Geometry.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/sim/components/Static.hh>
#include <gz/plugin/Register.hh>
#include <gz/transport/Node.hh>
#include <gz/msgs/stringmsg.pb.h>
#include <gz/common/Console.hh>
#include <sdf/Element.hh>
#include <sdf/Geometry.hh>
#include <sdf/Sphere.hh>
#include <chrono>
#include <sstream>
#include <iomanip>
#include <memory>

namespace smm {
using namespace gz::sim;
using G = gz::math::Vector3d;
using P = gz::math::Pose3d;
static G gv(V x){return {x[0],x[1],x[2]};}
static V v(G x){return {x.X(),x.Y(),x.Z()};}
class CompliantContact final : public System, public ISystemConfigure, public ISystemPreUpdate {
 Entity world{kNullEntity}, tool{kNullEntity}, phantom{kNullEntity};
 EventManager *events=nullptr;
 gz::transport::Node node;
 gz::transport::Node::Publisher status, telemetry;
 std::string id;
 G axes, centerOffset;
 P surfacePose, expectedPose;
 double R{},k{},b{},mu{},vs{},onset{},depthMax{},forceMax{};
 bool faulted=false,ready=false;
 std::string faultReason;
 std::chrono::steady_clock::time_point faultStatus{};
 double lastStatus=-1,lastTelemetry=-1;
 void send(gz::transport::Node::Publisher &pub,const std::string &str){
   gz::msgs::StringMsg msg; msg.set_data(str);pub.Publish(msg);
 }
 void fault(const std::string &reason){
   if(!faulted){gzerr<<"SMM compliant contact FAULT: "<<reason<<"\n";faultReason=reason;}
   faulted=true;
   auto now=std::chrono::steady_clock::now();
   if(now-faultStatus>=std::chrono::milliseconds(500)){
     send(status,id+" FAULT "+faultReason);faultStatus=now;
   }
   if(events)events->Emit<gz::sim::events::Pause>(true);
 }
 public:
 void Configure(const Entity &_entity,const std::shared_ptr<const sdf::Element> &_sdf,
                EntityComponentManager &,EventManager &_events) override {
   world=_entity;events=&_events;
   status=node.Advertise<gz::msgs::StringMsg>("/massage/compliant_status");
   telemetry=node.Advertise<gz::msgs::StringMsg>("/massage/compliant_contact");
   try{
     id=_sdf->Get<std::string>("config_id");
     axes=_sdf->Get<G>("radii");
     centerOffset=_sdf->Get<G>("sphere_center");
     surfacePose=_sdf->Get<P>("surface_pose");
     expectedPose=_sdf->Get<P>("expected_world_surface_pose");
     R=_sdf->Get<double>("sphere_radius");k=_sdf->Get<double>("stiffness");
     b=_sdf->Get<double>("damping");mu=_sdf->Get<double>("friction");
     vs=_sdf->Get<double>("friction_velocity");onset=_sdf->Get<double>("damping_onset");
     depthMax=_sdf->Get<double>("max_depth");forceMax=_sdf->Get<double>("max_force");
     if(!finite(v(axes))||!finite(v(centerOffset))||axes.Min()<=0||
        !(R>0&&k>0&&b>=0&&mu>=0&&vs>0&&onset>0&&depthMax>0&&forceMax>0))
       throw std::runtime_error("invalid configuration");
     gzmsg<<"SMM compliant contact configured: "<<id<<"\n";
   }catch(const std::exception &e){fault(e.what());}
 }
 void PreUpdate(const UpdateInfo &info, EntityComponentManager &ecm) override {
   if(faulted){
     if(!info.paused)fault(faultReason);
     else if(std::chrono::steady_clock::now()-faultStatus>=std::chrono::milliseconds(500)){
       send(status,id+" FAULT "+faultReason);faultStatus=std::chrono::steady_clock::now();
     }
     return;
   }
   if(info.paused || info.dt<=std::chrono::steady_clock::duration::zero())return;
   double t=std::chrono::duration<double>(info.simTime).count();
   try{
     if(tool==kNullEntity){
       World w(world);
       auto target=w.ModelByName(ecm,"human_back_target");
       auto robot=w.ModelByName(ecm,"smm");
       if(target==kNullEntity||robot==kNullEntity)return;
       const auto *stat=ecm.Component<components::Static>(target);
       if(!stat||!stat->Data())throw std::runtime_error("phantom is not static");
       phantom=Model(target).LinkByName(ecm,"back_surface");
       tool=Model(robot).LinkByName(ecm,"massage_tool");
       if(tool==kNullEntity||phantom==kNullEntity)throw std::runtime_error("required link missing");
       if(!Link(phantom).Collisions(ecm).empty())throw std::runtime_error("rigid phantom collision still present");
       const auto cols=Link(tool).Collisions(ecm);
       if(cols.size()!=1)throw std::runtime_error("expected exactly one tool collision");
       const auto *geo=ecm.Component<components::Geometry>(cols[0]);
       const auto *pose=ecm.Component<components::Pose>(cols[0]);
       if(!geo||!pose||!geo->Data().SphereShape()||
           std::abs(geo->Data().SphereShape()->Radius()-R)>1e-8||
           (pose->Data().Pos()-centerOffset).Length()>1e-8)
         throw std::runtime_error("live massage_tool sphere does not match planned URDF");
       Link(tool).EnableVelocityChecks(ecm);
       return;
     }
     if(!Link(tool).Valid(ecm)||!Link(phantom).Valid(ecm))
       throw std::runtime_error("model removed");
     const P pose=worldPose(tool,ecm);
     const P linkPose=worldPose(phantom,ecm);
     const P surf(linkPose.Pos()+linkPose.Rot().RotateVector(surfacePose.Pos()),
                  linkPose.Rot()*surfacePose.Rot());
     if((surf.Pos()-expectedPose.Pos()).Length()>1e-6||
         (surf.Rot().RotateVector(G(1,0,0))-expectedPose.Rot().RotateVector(G(1,0,0))).Length()>1e-6||
         (surf.Rot().RotateVector(G(0,1,0))-expectedPose.Rot().RotateVector(G(0,1,0))).Length()>1e-6)
       throw std::runtime_error("live phantom pose changed");
     const G c=pose.Pos()+pose.Rot().RotateVector(centerOffset);
     auto g=geometry(v(surf.Rot().RotateVectorReverse(c-surf.Pos())),v(axes),R);
     const G nw=surf.Rot().RotateVector(gv(g.n));
     const G point=c-R*nw;
     const G bodyOffset=pose.Rot().RotateVectorReverse(point-pose.Pos());
     auto vc=Link(tool).WorldLinearVelocity(ecm,centerOffset);
     auto vp=Link(tool).WorldLinearVelocity(ecm,bodyOffset);
     if(!vc||!vp){if(ready)throw std::runtime_error("point velocity unavailable");return;}
     auto f=reaction(g,v(surf.Rot().RotateVectorReverse(*vc)),
                    v(surf.Rot().RotateVectorReverse(*vp)),k,b,mu,vs,onset);
     const G F=surf.Rot().RotateVector(gv(f.force));
     if(!finite(v(F))||g.depth>depthMax||F.Length()>forceMax)
       throw std::runtime_error("contact model validity/force guard exceeded");
     if(g.depth>0)Link(tool).AddWorldWrench(ecm,F,G(0,0,0),bodyOffset);
     if(!ready||t-lastStatus>=.1-1e-9||t<lastStatus){
       send(status,id+" READY");lastStatus=t;ready=true;
     }
     if(g.depth>0 || t-lastTelemetry>=.01-1e-9 || t<lastTelemetry){
       std::ostringstream s;s<<std::setprecision(12)
         <<"{\"sim_s\":"<<t<<",\"gap_m\":"<<g.gap<<",\"indentation_m\":"<<g.depth
         <<",\"Fn_N\":"<<f.fn<<",\"Ft_N\":"<<f.ft<<",\"indentation_rate_m_s\":"<<f.depth_rate
         <<",\"force_world_N\":["<<F.X()<<","<<F.Y()<<","<<F.Z()
         <<"],\"normal_world\":["<<nw.X()<<","<<nw.Y()<<","<<nw.Z()
         <<"],\"force_point_world_m\":["<<point.X()<<","<<point.Y()<<","<<point.Z()<<"]}";
       send(telemetry,s.str());lastTelemetry=t;
     }
   }catch(const std::exception &e){fault(e.what());}
 }
};
}
GZ_ADD_PLUGIN(smm::CompliantContact,gz::sim::System,smm::CompliantContact::ISystemConfigure,smm::CompliantContact::ISystemPreUpdate)
GZ_ADD_PLUGIN_ALIAS(smm::CompliantContact,"smm::CompliantContact")
