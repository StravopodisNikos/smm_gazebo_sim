#include "disturbance_profile.hpp"
#include <gz/sim/System.hh>
#include <gz/sim/World.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/Joint.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Inertial.hh>
#include <gz/plugin/Register.hh>
#include <gz/common/Console.hh>
#include <gz/math/Vector3.hh>
#include <gz/math/Inertial.hh>
#include <sdf/Element.hh>
#include <sdf/Joint.hh>
#include <sdf/JointAxis.hh>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <map>
#include <memory>
#include <stdexcept>
#include <sstream>
#include <set>
#include <string>
#include <vector>
#include <unistd.h>

namespace smm {
using namespace gz::sim;
using V = gz::math::Vector3d;
namespace fs = std::filesystem;

struct JointSpec {
    std::string name, childName;
    V axis;
    double amplitude{};
    Entity joint{kNullEntity}, child{kNullEntity}, parent{kNullEntity};
};

class JointDisturbance final : public System, public ISystemConfigure, public ISystemPreUpdate {
    Entity world{kNullEntity};
    fs::path dir;
    std::string robotName;
    std::vector<JointSpec> joints;
    RandomProfile profile;
    RandomProfile::Torque scalar;
    bool ready=false, armed=false, stopped=false;
    double start{}, duration{}, expiry{}, lastPoll=-1., lastSim=-1.;
    std::ofstream log;
    unsigned long count=0;

    void status(const std::string &value) {
        auto tmp=dir/"status.tmp";
        {std::ofstream f(tmp); f.exceptions(std::ios::failbit|std::ios::badbit); f<<value<<"\n";}
        fs::rename(tmp,dir/"status");
    }
    void fault(const std::string &why) {
        stopped=true;
        if(log.is_open())log.close();
        gzerr<<"SMM disturbance FAULT: "<<why<<"\n";
        try { if(!dir.empty())status("FAULT "+why); } catch(...) {}
    }
    bool resolve(EntityComponentManager &ecm) {
        Entity model=World(world).ModelByName(ecm,robotName);
        if(model==kNullEntity)return false;
        for(auto &j:joints){
            j.joint=Model(model).JointByName(ecm,j.name);
            if(j.joint==kNullEntity)return false;
            Joint joint(j.joint);
            auto type=joint.Type(ecm);
            auto child=joint.ChildLinkName(ecm);
            auto parent=joint.ParentLinkName(ecm);
            if(!type || !child || !parent)return false;
            auto axes=joint.Axis(ecm);
            auto pose=joint.Pose(ecm);
            if(!axes || !pose)return false;
            if(axes->size()!=1 || (!axes->front().XyzExpressedIn().empty() &&
                                  axes->front().XyzExpressedIn()!=j.name))
                throw std::runtime_error("Unsupported converted axis frame: "+j.name);
            // SDF joint pose is child-relative. Verify the converted axis before
            // using the URDF child-frame axis to apply the external couple.
            const V converted=pose->Rot().RotateVector(axes->front().Xyz());
            if((converted-j.axis).Length()>1e-5)
                throw std::runtime_error("Converted joint axis differs from URDF: "+j.name);
            if(*type!=sdf::JointType::REVOLUTE || *child!=j.childName)
                throw std::runtime_error("Unexpected converted joint/child: "+j.name);
            j.child=Model(model).LinkByName(ecm,*child);
            if(j.child==kNullEntity)return false;
            j.parent= *parent=="world" ? kNullEntity : Model(model).LinkByName(ecm,*parent);
            if(*parent!="world" && j.parent==kNullEntity)return false;
            if(j.parent==j.child)throw std::runtime_error("Identical joint links");
        }
        // Record the effective local inertials AFTER SDF fixed-link reduction.
        std::map<std::string, gz::math::Inertiald> live;
        for(auto entity:Model(model).Links(ecm)){
            auto name=Link(entity).Name(ecm);
            const auto *inertial=ecm.Component<components::Inertial>(entity);
            if(name && inertial)live.emplace(*name,inertial->Data());
        }
        if(live.empty())throw std::runtime_error("No live Gazebo inertials");
        {
            std::ofstream f(dir/"live_link_inertia.csv");
            f<<"link,mass_kg,ixx,ixy,ixz,iyy,iyz,izz\n"<<std::setprecision(17);
            for(const auto &item:live){
                const auto &mm=item.second.MassMatrix();
                const auto I=mm.Moi();
                f<<item.first<<","<<mm.Mass()<<","<<I(0,0)<<","<<I(0,1)<<","<<I(0,2)
                 <<","<<I(1,1)<<","<<I(1,2)<<","<<I(2,2)<<"\n";
            }
            if(!f)throw std::runtime_error("Cannot record live Gazebo inertials");
        }
        // Active joint child retains the URDF joint frame. Fixed-link reduction
        // may change parent name, so it is read from the actual Gazebo joint.
        log.open(dir/"disturbance.csv", std::ios::out|std::ios::trunc);
        if(!log)throw std::runtime_error("Cannot open disturbance log");
        log<<"sim_time_s,task_time_s";
        for(size_t i=0;i<joints.size();++i)log<<",disturbance_j"<<i+1<<"_Nm";
        log<<"\n"<<std::setprecision(17);
        log.flush();
        status("READY");
        gzmsg<<"SMM disturbance READY: "<<robotName<<" ("<<joints.size()<<" active DOF)\n";
        return true;
    }
public:
    void Configure(const Entity &entity, const std::shared_ptr<const sdf::Element> &sdf,
                   EntityComponentManager &, EventManager &) override {
        try {
            world=entity;
            dir=sdf->Get<std::string>("case_dir");
            robotName=sdf->Get<std::string>("robot_name");
            if(fs::exists(dir/"pid"))throw std::runtime_error("Previous Gazebo PID exists; reset case first");
            {std::ofstream f(dir/"pid"); if(!(f<<getpid()<<"\n"))throw std::runtime_error("PID write failed");}
            std::ifstream f(dir/"joints.tsv");
            if(!f)throw std::runtime_error("Missing runtime joint specification");
            std::set<std::string> seen;
            std::string line;
            while(std::getline(f,line)){
                std::istringstream row(line);
                JointSpec j; double x,y,z;
                if(!(row>>j.name>>j.childName>>x>>y>>z>>j.amplitude))
                    throw std::runtime_error("Malformed joint specification");
                row>>std::ws;
                if(!row.eof() || !seen.insert(j.name).second)
                    throw std::runtime_error("Extra fields or duplicate joint name");
                j.axis=V(x,y,z);
                if(!std::isfinite(j.amplitude)||j.amplitude<0||j.amplitude>1||
                   !std::isfinite(j.axis.Length())||std::abs(j.axis.Length()-1.)>1e-8)
                    throw std::runtime_error("Invalid joint specification");
                joints.push_back(j);
            }
            if(f.bad()||joints.empty())throw std::runtime_error("No valid active joint specifications");
        } catch(const std::exception &e){fault(e.what());}
    }

    void PreUpdate(const UpdateInfo &info, EntityComponentManager &ecm) override {
        if(stopped||info.paused||info.dt<=std::chrono::steady_clock::duration::zero())return;
        const double t=std::chrono::duration<double>(info.simTime).count();
        try {
            if(t<lastSim)throw std::runtime_error("Simulation clock reset");
            lastSim=t;
            if(!ready){ready=resolve(ecm);if(!ready)return;}
            if(t-lastPoll>=.02 || lastPoll<0){
                lastPoll=t;
                if(fs::exists(dir/"stop"))throw std::runtime_error("Stopped by benchmark; no further disturbances");
                if(!armed && fs::exists(dir/"arm")){
                    std::ifstream f(dir/"arm");
                    if(!(f>>start>>duration)||!std::isfinite(start)||!std::isfinite(duration)||
                       duration<=0||t>=start)
                        throw std::runtime_error("Invalid or late arm");
                    std::ifstream profileFile(dir/"disturbance_profile.tsv");
                    RandomProfile::Torque bounds(joints.size(),0.);
                    for(size_t i=0;i<joints.size();++i)bounds[i]=joints[i].amplitude;
                    profile.load(profileFile,duration,bounds);
                    scalar.resize(joints.size());
                    armed=true;
                    status("ARMED");
                }
                if(armed){
                    std::ifstream f(dir/"lease");
                    if(!(f>>expiry)||!std::isfinite(expiry))throw std::runtime_error("Missing or invalid lease");
                }
            }
            if(!armed)return;
            if(t>expiry)throw std::runtime_error("Benchmark heartbeat expired");
            if(t<start)return;
            const double elapsed=t-start;
            profile.sample(elapsed,scalar);
            // Aggregate all incident torques before applying one wrench per link.
            std::map<Entity,V> torques;
            for(size_t i=0;i<joints.size();++i){
                const auto &j=joints[i];
                const double tau=scalar[i];
                if(tau==0)continue;
                if(!Link(j.child).Valid(ecm)||
                   (j.parent!=kNullEntity&&!Link(j.parent).Valid(ecm)))
                    throw std::runtime_error("Joint link disappeared");
                const V worldAxis=worldPose(j.child,ecm).Rot().RotateVector(j.axis);
                const V moment=worldAxis*tau;
                torques.try_emplace(j.child,V(0,0,0)).first->second+=moment;
                if(j.parent!=kNullEntity)
                    torques.try_emplace(j.parent,V(0,0,0)).first->second-=moment;
            }
            for(const auto &kv:torques)Link(kv.first).AddWorldWrench(ecm,V(0,0,0),kv.second);
            log<<t<<","<<elapsed;
            for(double tau:scalar)log<<","<<tau;
            log<<"\n";
            if(++count%100==0)log.flush();
            if(!log)throw std::runtime_error("Disturbance log write failed");
            if(elapsed>=duration){
                log.flush();
                log.close();
                status("DONE");
                stopped=true;
            }
        } catch(const std::exception &e){fault(e.what());}
    }
};
}
GZ_ADD_PLUGIN(smm::JointDisturbance,gz::sim::System,
              smm::JointDisturbance::ISystemConfigure,
              smm::JointDisturbance::ISystemPreUpdate)
GZ_ADD_PLUGIN_ALIAS(smm::JointDisturbance,"smm::JointDisturbance")
