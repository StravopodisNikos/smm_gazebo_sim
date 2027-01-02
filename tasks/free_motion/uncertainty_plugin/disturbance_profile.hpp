#ifndef SMM_DISTURBANCE_PROFILE_HPP
#define SMM_DISTURBANCE_PROFILE_HPP
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <istream>
#include <stdexcept>
#include <vector>

namespace smm {
// ROS/Gazebo-independent N-DOF sampler. All dimensions come from the
// runtime ordered joint list and validated profile header.
struct RandomProfile {
    using Torque = std::vector<double>;
    double dt{}, duration{};
    std::size_t dof{};
    std::vector<Torque> knots;

    void load(std::istream &f, double expectedDuration, const Torque &bounds) {
        std::size_t n{}, parsedDof{};
        if(!(f>>dt>>duration>>n>>parsedDof) || !std::isfinite(dt) || dt<.05 || dt>30. ||
           !std::isfinite(duration) || duration<=0 ||
           std::abs(duration-expectedDuration)>1e-8 ||
           n<2 || n>100000 || parsedDof==0 || parsedDof!=bounds.size() ||
           parsedDof>2000000/n ||
           static_cast<double>(n)-1.!=std::ceil(duration/dt))
            throw std::runtime_error("Invalid N-DOF random profile header");
        for(double bound:bounds)
            if(!std::isfinite(bound)||bound<0.||bound>1.)
                throw std::runtime_error("Invalid joint disturbance amplitude");
        dof=parsedDof;
        knots.assign(n,Torque(dof,0.));
        for(auto &k:knots){
            for(std::size_t j=0;j<dof;++j){
                if(!(f>>k[j]) || !std::isfinite(k[j]) || std::abs(k[j])>bounds[j]+1e-12)
                    throw std::runtime_error("Invalid random torque target");
            }
        }
        if(std::any_of(knots[0].begin(),knots[0].end(),[](double x){return x!=0.;}))
            throw std::runtime_error("Nonzero initial torque target");
        f>>std::ws;
        if(!f.eof())throw std::runtime_error("Unexpected extra random profile values");
    }

    // Reuse a preallocated output vector in the simulation update loop.
    void sample(double t,Torque &result) const {
        if(dof==0 || knots.size()<2 || !std::isfinite(t))
            throw std::runtime_error("Invalid or uninitialized N-DOF profile");
        result.resize(dof);
        if(t<=0. || t>=duration){
            std::fill(result.begin(),result.end(),0.);
            return;
        }
        constexpr double pi=3.14159265358979323846;
        const double x=t/dt;
        const std::size_t k=std::min(static_cast<std::size_t>(std::floor(x)),knots.size()-2);
        const double u=std::clamp(x-static_cast<double>(k),0.,1.);
        const double w=.5*(1.-std::cos(pi*u));
        const double v=std::min(1.,(duration-t)/dt);
        const double fade=.5*(1.-std::cos(pi*v));
        for(std::size_t j=0;j<dof;++j)
            result[j]=(knots[k][j]+(knots[k+1][j]-knots[k][j])*w)*fade;
    }
};
}
#endif
