#pragma once
#include "analysis/SurfaceGeometry.h"
#include "analysis/AugmentedContact.h"
#include "analysis/PlanePairContact.h"

namespace gt::analysis::surface3d {
// Local signed-distance jet at one witness. For a round slave the material
// point used in the normal energy is the centre of its circular section.
struct Sample : Hit {
    V tangent=V::Zero();
    double dn=0., radius=0.;
};
// The multipliers stay fixed during a nonlinear solve. Only the converged
// configuration is re-evaluated with a projection output for the outer loop.
struct Projection {
    AugmentedPoints points;
    AugmentedPoints anchors; // previous force, current material location
    double error=0.;
};
class Pair {
public:
    explicit Pair(const QJsonObject& pair);
    std::vector<Sample> contacts(const M& R,const V& t,double margin=0.) const;
    double impactFraction(const M& r0,const V& t0,const M& r1,const V& t1) const;
    plane_contact::Response evaluate(const plane_contact::Affine& map,
        const std::optional<plane_contact::Affine>& previous,const V& originA,const V& originB,
        const V& motion,double stiffness,double mu,double width,bool tangent,
        const AugmentedPoints* multipliers=nullptr,Projection* projection=nullptr) const;
private:
    struct Strip;
    Geometry geometry;
    std::shared_ptr<const Strip> strip;
    double ballRadius=0.;
};
} // namespace gt::analysis::surface3d
