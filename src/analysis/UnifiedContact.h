#pragma once

#include "math/LinearAlgebra.h"
#include <QString>
#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>
#include <vector>

namespace gt::analysis::unified {
using namespace gt::math;

// A material witness is identified on BOTH bodies. On the infinite ground
// plane only the moving anchor is material. Store impulses in world axes
// so tangent basis changes (including sign flips) do not reset sticking.
struct Anchor {
    int a=0,b=0,pair=-1,site=-1;
    Vector3 localA=Vector3::Zero(),localB=Vector3::Zero();
    Vector3 normal=Vector3::UnitZ(),force=Vector3::Zero();
};

struct Point {
    Anchor anchor;
    Matrix3 axes;
    double gap=0.,reach=0.,mu=0.,staticMu=0.,restitution=0.,weight=1.;
    bool persistent=false;
    std::array<Vector,3> J,B; // J^T and [ M G^T ; G 0 ]^-1 [ J^T ; 0 ]
    Vector3 incoming=Vector3::Zero(),impulse=Vector3::Zero();
    double target=0.,normalMassInv=0.,tangentBound=0.,push=0.;

    void prepare(int size, const Vector3& n,double ratio,double overrideE) {
        anchor.normal=axes.col(0)=n;
        axes.col(1)=n.unitOrthogonal();
        axes.col(2)=n.cross(axes.col(1));
        restitution=overrideE>=0. ? overrideE : ratio>=1. ? 0. :
            std::exp(-std::numbers::pi*ratio/std::sqrt(1.-ratio*ratio));
        for(auto& j:J) j=Vector::Zero(size);
    }

    void match(const std::vector<Anchor>& last,std::vector<bool>& used,double h) {
        double best=reach*reach;
        int index=-1;
        for(int k=0;k<int(last.size());++k) {
            const Anchor& old=last[k];
            if(used[k] || old.a!=anchor.a || old.b!=anchor.b || old.pair!=anchor.pair ||
               old.site!=anchor.site || old.normal.dot(anchor.normal)<.9) continue;
            const double d=(old.localA-anchor.localA).squaredNorm()+(old.localB-anchor.localB).squaredNorm();
            if(d<best) { best=d; index=k; }
        }
        if(index<0) return;
        persistent=true;
        used[index]=true;
        impulse=h*(axes.transpose()*last[index].force);
        impulse.x()=std::max(0.,impulse.x());
        clampDisk(impulse);
    }

    void clampDisk(Vector3& p) const {
        const double r=mu*p.x(), t=p.tail<2>().norm();
        if(t>r) p.tail<2>()*=r/t;
    }
};

// Redundant constraint multipliers have a gauge freedom. A regularized
// solve is accepted only if it satisfies the original equations.
inline bool factor(const SparseMatrix& metric,int n,int attempt,SparseLUSolver& lu) {
    if(attempt) {
        SparseMatrix kkt=metric;
        for(int i=n;i<kkt.rows();++i) kkt.coeffRef(i,i)-=1.e-12;
        kkt.makeCompressed();
        lu.compute(kkt);
    } else lu.compute(metric);
    return lu.info()==Eigen::Success;
}

inline bool checkedSolve(const SparseMatrix& metric,SparseLUSolver& lu,const Vector& rhs,Vector& result) {
    result=lu.solve(rhs);
    return lu.info()==Eigen::Success && result.allFinite() &&
           (metric*result-rhs).lpNorm<Eigen::Infinity>()<=1.e-7*std::max(1.,rhs.norm());
}

inline bool recoverImpulse(const SparseMatrix& metric,const Vector& rhs,int n,Vector& result) {
    SparseLUSolver lu;
    for(int attempt=0;attempt<2;++attempt)
        if(factor(metric,n,attempt,lu) && checkedSolve(metric,lu,rhs,result)) return true;
    return false;
}

struct Step {
    std::vector<Point> points;
    Vector rate,correction;
    int sweeps=0,impacts=0,reductions=0;
    double loss=0.,gapResidual=0.,rateResidual=0.;

    // Factor once per pose, never invert the contact-space matrix. In
    // particular four support corners can have only three independent
    // normal rows. A redundant bilateral gauge is checked on the true KKT.
    bool responses(const SparseMatrix& metric,int n) {
        SparseLUSolver lu;
        for(int attempt=0;attempt<2;++attempt) {
            if(!factor(metric,n,attempt,lu)) continue;
            Vector rhs=Vector::Zero(metric.rows());
            bool ok=true;
            for(auto& c:points) {
                for(int d=0;d<(c.mu>0.?3:1);++d) {
                    rhs.head(n)=c.J[d];
                    if(!checkedSolve(metric,lu,rhs,c.B[d])) {
                        ok=false;
                        break;
                    }
                }
                if(!ok) break;
                c.normalMassInv=c.J[0].dot(c.B[0].head(n));
                if(c.mu>0.) {
                    // Largest eigenvalue of the two-dimensional tangent block.
                    const double a=c.J[1].dot(c.B[1].head(n)),b=c.J[2].dot(c.B[2].head(n));
                    c.tangentBound=.5*(a+b+std::hypot(a-b,2.*c.J[1].dot(c.B[2].head(n))));
                }
                if(c.normalMassInv< -1.e-9) {ok=false;break;}
            }
            if(ok) return true;
        }
        return false;
    }

    // Block Gauss-Seidel on J M_constrained^-1 J^T. Every point sees all
    // previous updates, including the changes transmitted through joints.
    // Normal complementarity + maximum dissipation on the circular section
    // give a non-dilatant Coulomb law (no normal lift due to slip speed).
    bool solveRates(double restitutionScale,double h) {
        const int n=int(correction.size());
        rate.setZero();
        for(auto& c:points) {
            if(c.normalMassInv<=1.e-12 || restitutionScale<1.) c.impulse.setZero();
            if(c.tangentBound<=1.e-12) c.impulse.tail<2>().setZero();
            for(int d=0;d<(c.mu>0.?3:1);++d)
                rate.noalias()+=c.impulse[d]*c.B[d];
        }
        for(int k=0;k<300;++k) {
            ++sweeps;
            double residual=0.;
            for(auto& c:points) {
                const double a=c.normalMassInv;
                if(a<=1.e-12) continue;
                // Small positive compliance selects a finite distribution
                // among overlapping samples without adding a stiff spring.
                const double r=1.e-9/std::max(.05,c.weight);
                const double vn=c.incoming.x()+c.J[0].dot(rate.head(n))-restitutionScale*c.target;
                const double dn=std::max(0.,(c.impulse.x()-vn/a)/(1.+r))-c.impulse.x();
                rate.noalias()+=dn*c.B[0];
                c.impulse.x()+=dn;
                const double tolerance=1.e-7+2.e-7*(std::abs(c.incoming.x())+a*c.impulse.x());
                residual=std::max(residual,std::abs(dn)*a/tolerance);
                if(c.mu<=0.) continue;
                // Even a fully prescribed sliding direction contributes to
                // support reactions. Its mobility can vanish exactly.
                const double bound=std::max(c.tangentBound,1.e-10*a);
                Vector3 trial=c.impulse;
                for(int d=1;d<3;++d) {
                    const double vt=c.incoming[d]+c.J[d].dot(rate.head(n));
                    trial[d]=(trial[d]-vt/bound)/(1.+r);
                }
                c.clampDisk(trial);
                for(int d=1;d<3;++d) {
                    const double delta=trial[d]-c.impulse[d];
                    rate.noalias()+=delta*c.B[d];
                    residual=std::max(residual,std::abs(delta)*bound/tolerance);
                }
                c.impulse=trial;
            }
            rateResidual=residual;
            if(residual<=1. && rate.allFinite()) {
                loss=0.;
                for(auto& c:points) {
                    if(c.normalMassInv<=1.e-12 && c.incoming.x()+c.J[0].dot(rate.head(n))< -1.e-6)
                        return false;
                    for(int d=0;d<(c.mu>0.?3:1);++d)
                        loss-=c.impulse[d]*(c.incoming[d]+.5*c.J[d].dot(rate.head(n)));
                }
                rate/=h;
                return rate.allFinite() && std::isfinite(loss);
            }
        }
        return false;
    }

    // Separate geometric correction from momentum. Penetration is never
    // converted to a rebound speed. Preserve the bilateral tangent space.
    bool solveGaps() {
        const int n=int(correction.size());
        for(int k=0;k<300;++k) {
            double residual=0.;
            for(auto& c:points) {
                const double g=c.gap+c.J[0].dot(correction);
                const double a=c.normalMassInv;
                if(a<=1.e-12) {
                    if(g< -1.e-7) {gapResidual=-g;return false;}
                    continue;
                }
                const double dp=std::max(0.,c.push-g/a)-c.push;
                correction.noalias()+=dp*c.B[0].head(n);
                c.push+=dp;
                residual=std::max(residual,std::abs(dp)*a);
            }
            gapResidual=residual;
            if(residual<2.e-9) return correction.allFinite();
        }
        return false;
    }

    bool solve(const SparseMatrix& kkt,const Vector& v,const Vector& priorVelocity,double h,
               const std::vector<Anchor>& last,double stickSpeed,QString& reason) {
        const int n=int(v.size());
        rate.resize(kkt.rows());
        correction=Vector::Zero(n);
        std::vector<bool> used(last.size());
        for(auto& c:points) {
            for(int j=0;j<3;++j) c.incoming[j]=c.J[j].dot(v);
            // Decide onset from the last accepted motion. A body resting
            // under preload acquires a large *trial* closing speed each step.
            const double priorSlip=std::hypot(c.J[1].dot(priorVelocity),c.J[2].dot(priorVelocity));
            if(priorSlip<=stickSpeed) c.mu=std::max(c.mu,c.staticMu);
            c.match(last,used,h);
            const double closing=std::min(-c.J[0].dot(priorVelocity),-c.incoming.x());
            if(!c.persistent && closing>1.e-3) {
                c.target=c.restitution*closing;
                ++impacts;
                c.impulse.setZero();
            }
        }
        if(!responses(kkt,n)) {
            reason=QStringLiteral("统一接触质量投影失败，请检查质量和约束。");
            return false;
        }
        // Resolve the deepest inequalities first. Several distinct
        // witnesses can become parallel after support elimination.
        std::stable_sort(points.begin(),points.end(),[](const Point& a,const Point& b) {
            return a.gap/std::sqrt(std::max(1.e-12,a.normalMassInv)) <
                   b.gap/std::sqrt(std::max(1.e-12,b.normalMassInv));
        });
        if(!solveGaps()) {
            reason=QStringLiteral("统一接触间隙未收敛（%1 m），请检查强制穿透、支座与运动副。").arg(gapResidual);
            return false;
        }
        // Newton restitution at several interacting points can add energy.
        // Reduce the restitution together if the relative impulse work is
        // positive; never damp a whole body's free translational motion.
        for(double scale:{1.,.5,0.}) {
            if(scale<1.) {
                if(!impacts) break;
                ++reductions;
            }
            if(!solveRates(scale,h) || loss< -1.e-10) continue;
            if(kkt.rows()>n) {
                const auto G=kkt.block(n,0,kkt.rows()-n,n);
                if((G*correction).lpNorm<Eigen::Infinity>()>1.e-9 ||
                   h*(G*rate.head(n)).lpNorm<Eigen::Infinity>()>1.e-7) {
                    reason=QStringLiteral("统一接触修正与运动约束不相容。");
                    return false;
                }
            }
            return true;
        }
        reason=QStringLiteral("统一接触摩擦锥或冲击能量检查未通过（相对残差 %1，耗能 %2 J）。")
            .arg(rateResidual).arg(loss);
        return false;
    }
};
} // namespace gt::analysis::unified
