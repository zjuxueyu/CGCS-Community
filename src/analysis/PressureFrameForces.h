#pragma once

#include "analysis/FormFindingTypes.h"

#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>
#include <map>
#include <unordered_map>
#include <utility>
#include <vector>

namespace gt::analysis {

// World-space forces on the membrane sites before the rigid-body DOF mapping.
// Use the same oriented triangles (including automatic caps) and gas potential
// as inflationEnergyExpression in CasadiEquilibriumSystemBuilder.
inline void appendPressureFrameForces(const FormFindingResult& result, std::vector<FrameForce>& out) {
    using V = math::Vector3;
    const auto& sites = result.tables.solverNodeToSubnodeId;
    std::map<std::pair<int,int>, V> forces;
    for (const auto& load : result.tables.inflationLoadRecords) {
        double volume = 0.;
        std::unordered_map<int, V> gradients;
        auto accumulate = [&](const std::array<int,3>& triangle) {
            std::array<int,3> ids;
            std::array<const V*,3> p;
            for (int k = 0; k < 3; ++k) {
                if (triangle[k] <= 0 || triangle[k] > int(sites.size())) return false;
                ids[k] = sites[triangle[k] - 1];
                auto it = result.solvedSubnodeCoords.find(ids[k]);
                if (it == result.solvedSubnodeCoords.end() || !it->second.allFinite()) return false;
                p[k] = &it->second;
            }
            // d(a . (b x c) / 6) / da = (b x c) / 6 and cyclic permutations.
            for (int k = 0; k < 3; ++k) {
                const V dv = p[(k+1)%3]->cross(*p[(k+2)%3]) / 6.;
                if (k == 0) volume += p[0]->dot(dv);
                gradients.try_emplace(ids[k], V::Zero()).first->second += dv;
            }
            return true;
        };
        // A partial surface would give an incorrect volume and nodal loads.
        if (!std::all_of(load.membraneTriangles.begin(), load.membraneTriangles.end(), accumulate) ||
            !std::all_of(load.capTriangles.begin(), load.capTriangles.end(), accumulate)) continue;

        double gauge = load.initialGaugePressure;
        if (load.pressureMode == InflationPressureMode::SealedGas) {
            const double initial = load.externalPressure + load.initialGaugePressure;
            if (initial > 0. && load.referenceVolume > 0.) {
                // d log((V+sqrt(V²+eps²))/2) / dV = 1/sqrt(V²+eps²).
                const double divisor = load.volumeRegularization > 0.
                    ? std::hypot(volume, load.volumeRegularization) : volume;
                if (!(divisor > 0.)) continue;
                gauge = initial * load.referenceVolume / divisor - load.externalPressure;
            } else {
                gauge = 0.; // The solver omits this gas potential.
            }
        }
        const double pressure = load.directionSign * gauge;
        if (!std::isfinite(pressure)) continue;
        for (const auto& [site, dv] : gradients)
            forces.try_emplace(std::pair{load.id, site}, V::Zero()).first->second += pressure * dv;
    }
    for (const auto& [key, force] : forces)
        out.push_back({FrameForce::Kind::Pressure, key.second, key.first, -1, force, 0.});
}

} // namespace gt::analysis
