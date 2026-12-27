#pragma once
#include <Eigen/Core>
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

namespace gt::analysis::contact_rate {

// Constrained inverse-mass direction normalized to n.dot(response) = 1.
// Each impulse/reaction is expressed in rate units in that direction.
struct Mode {
    Eigen::VectorXd n,response;
    double target, impulse=0.,reaction=0.;
};

// Coincident CAD samples may impose slightly different bounds along the
// same constrained direction. Scalar sweeps can then take millions of steps
// to unload the weaker witness. Test the two-variable active set with just
// the stronger constraint active, retaining the full mass-metric response.
inline void releaseRedundant(std::vector<Mode>& modes,Eigen::VectorXd& rate,bool accel) {
    for(auto& a:modes) {
        double& x=accel?a.reaction:a.impulse;
        if(x<=0.) continue;
        const double excess=a.n.dot(rate)-(accel?0.:a.target);
        if(excess<=0.) continue;
        for(auto& b:modes) {
            if(&a==&b) continue;
            double& y=accel?b.reaction:b.impulse;
            if(y<=0.) continue;
            const double ab=a.n.dot(b.response);
            const double ba=b.n.dot(a.response);
            if(ab<=0. || ab*ba<.95) continue;
            const double dy=(accel?0.:b.target)-b.n.dot(rate)+ba*x;
            if(y+dy<0. || excess-x+ab*dy<0.) continue;
            rate.noalias()+=dy*b.response-x*a.response;
            y+=dy;
            x=0.;
            break;
        }
    }
}

inline void project(std::vector<Mode>& modes, double h, Eigen::VectorXd& velocity,
                    Eigen::VectorXd& acceleration) {
    // For redundant or nearly parallel witnesses enforce non-negative
    // impulses and complementary outgoing speeds, not simultaneous equality.
    for(int sweep=0;sweep<1024;++sweep) {
        for(auto& mode:modes) {
            const double next=std::max(0.,mode.impulse+mode.target-mode.n.dot(velocity));
            velocity.noalias()+=(next-mode.impulse)*mode.response;
            mode.impulse=next;
            // A supported patch has no continuing inward acceleration. This
            // prevents a position-only constraint from pumping Newmark rates.
            if(mode.target<=1.e-6) {
                const double reaction=std::max(0.,mode.reaction-mode.n.dot(acceleration));
                acceleration.noalias()+=(reaction-mode.reaction)*mode.response;
                mode.reaction=reaction;
            }
        }
        if(sweep==2 || (sweep>2 && sweep%16==0)) {
            releaseRedundant(modes,velocity,false);
            releaseRedundant(modes,acceleration,true);
        }
        double violation=0.;
        // An impulse on a separating witness must also relax to zero.
        // Checking only closing rates can inject energy at oblique corners.
        for(const auto& mode:modes) {
            const double dv=mode.target-mode.n.dot(velocity);
            violation=std::max(violation,std::abs(std::max(-mode.impulse,dv)));
            if(mode.target<=1.e-6) {
                const double da=-mode.n.dot(acceleration);
                violation=std::max(violation,h*std::abs(std::max(-mode.reaction,da)));
            }
        }
        if(violation<1.e-9) return;
    }
    throw std::runtime_error("增广接触冲击的法向速度或加速度投影未收敛，请减小步长或检查约束。");
}

} // namespace gt::analysis::contact_rate
