#pragma once

#include <casadi/casadi.hpp>

namespace gt::analysis::contact {

using casadi::SX;

struct NormalResponse {
    SX compression;
    SX elastic;
    SX total;
};

// Same smooth potential as the structural equilibrium system. Dashpots can
// unload a contact on rebound but may never generate an adhesive reaction.
inline NormalResponse normalResponse(const SX& gap, const SX& gapRate,
                                     const SX& stiffness, const SX& width, const SX& damping) {
    const SX r = SX::sqrt(gap*gap + width*width);
    const SX p = 0.5*(r-gap);
    const SX w = 0.5*(1.-gap/r);
    const SX elastic = stiffness*p*w;
    const SX trial = elastic-damping*w*w*gapRate;
    return {p, elastic, SX::if_else(trial > 0., trial, SX(0.))};
}

struct TangentResponse {
    SX force;
    SX slip;
};

// Project the elastic tangent displacement onto the Coulomb disk. Its origin
// is attached to the last accepted contact, never a line-search candidate.
// The velocity scale also controls the static-to-kinetic transition.
inline TangentResponse tangentResponse(const SX& relativeVelocity, const SX& normal,
                                       const SX& reaction, const SX& mu, const SX& v0,
                                       bool stick, const SX& staticMu, const SX& stiffness,
                                       const SX& prior, const SX& h) {
    const SX vt = relativeVelocity - normal * SX::dot(normal,relativeVelocity);
    const SX speed = SX::sqrt(SX::dot(vt,vt) + v0*v0);
    if (!stick) return {-mu*reaction*vt/speed, SX::zeros(3,1)};
    const SX trial = prior - normal*SX::dot(normal,prior) + h*vt;
    const SX kt = 0.5*stiffness;
    const SX limit = (mu+(staticMu-mu)*v0/speed)*reaction;
    const SX magnitude = kt*SX::sqrt(SX::dot(trial,trial)+1.e-36);
    const SX ratio = SX::if_else(reaction > 0.,
        SX::if_else(magnitude > limit, limit/magnitude, SX(1.)), SX(0.));
    const SX slip = trial*ratio;
    return {-kt*slip, slip};
}

} // namespace gt::analysis::contact
