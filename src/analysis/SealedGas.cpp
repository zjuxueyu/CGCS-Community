#include "analysis/SealedGas.h"

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <stdexcept>
#include <string_view>

namespace gt::analysis {
namespace {
using math::Matrix;
using math::SparseMatrix;
using math::Triplet;
using math::Vector;
using math::Vector3;

bool disabled(const char* name) {
    const char* value = std::getenv(name);
    if (!value) return false;
    const std::string_view s(value);
    return s == "1" || s == "true" || s == "TRUE" || s == "on" || s == "ON";
}

bool sealed(const InflationLoadRecord& load) {
    return load.pressureMode == InflationPressureMode::SealedGas;
}

bool validParameters(const InflationLoadRecord& load) {
    const double absolute = load.externalPressure + load.initialGaugePressure;
    return absolute > 0. && load.referenceVolume > 0. && std::isfinite(absolute * load.referenceVolume)
        && std::isfinite(load.volumeRegularization) && std::isfinite(load.directionSign);
}

// Only independent world-space translations have the identity coordinate
// map used below. A rigid body elsewhere in the structure is harmless.
std::vector<int> translationOffsets(const SolverTables& tables) {
    std::vector<int> base(tables.nodeTable.rows() + 1, -1);
    for (const auto& body : tables.bodyRecords) {
        for (int id : body.solverNodeIds) {
            if (id <= 0 || id >= static_cast<int>(base.size())) continue;
            if (base[id] != -1 || body.solverNodeIds.size() != 1
                || (body.solverType != 4 && body.solverType != 6) || body.baseIndex < 0)
                base[id] = -2;
            else
                base[id] = body.baseIndex;
        }
    }
    return base;
}

template<class Visit>
void forEachFace(const InflationLoadRecord& load, const std::vector<int>& base, Visit visit) {
    for (const auto* faces : {&load.membraneTriangles, &load.capTriangles})
        for (const auto& f : *faces)
            visit(base[f[0]], base[f[1]], base[f[2]]);
}

// The gas potential depends on the signed volume only. Its Hessian is
// E'(V) * Hessian(V) + E''(V) * grad(V) * grad(V)^T.
struct Derivatives {
    double first;
    double second;
};

Derivatives evaluate(const InflationLoadRecord& load, const std::vector<int>& base,
                     const Vector& x, Vector* gradient = nullptr) {
    double volume = 0.;
    if (gradient) gradient->setZero(x.size());
    forEachFace(load, base, [&](int i, int j, int k) {
        const Vector3 a = x.segment<3>(i), b = x.segment<3>(j), c = x.segment<3>(k);
        const Vector3 bc = b.cross(c);
        volume += a.dot(bc) / 6.;
        if (gradient) {
            gradient->segment<3>(i) += bc / 6.;
            gradient->segment<3>(j) += c.cross(a) / 6.;
            gradient->segment<3>(k) += a.cross(b) / 6.;
        }
    });
    // d log((V + sqrt(V² + eps²)) / 2) / dV = 1 / hypot(V,eps).
    // Without smoothing the original derivative is 1/V, including its sign.
    const double s = load.volumeRegularization > 0. ? std::hypot(volume, load.volumeRegularization) : volume;
    const double absolute = (load.externalPressure + load.initialGaugePressure) * load.referenceVolume / s;
    return {-load.directionSign * (absolute - load.externalPressure),
            load.directionSign * absolute * (volume / s) / s};
}

} // namespace

std::shared_ptr<SealedGas> SealedGas::prepare(const SolverTables& tables) {
    const auto& loads = tables.inflationLoadRecords;
    if (std::none_of(loads.begin(), loads.end(), sealed)
        || disabled("GT_DISABLE_SEALED_GAS_LOW_RANK") || disabled("GT_DISABLE_ELEMENT_AD"))
        return {};

    auto gas = std::shared_ptr<SealedGas>(new SealedGas);
    gas->baseByNode_ = translationOffsets(tables);
    for (const auto& load : loads) {
        if (!sealed(load)) continue;
        if (!validParameters(load) || load.membraneTriangles.empty()) return {};
        for (const auto* faces : {&load.membraneTriangles, &load.capTriangles}) {
            for (const auto& face : *faces) {
                for (int id : face) {
                    if (id <= 0 || id >= static_cast<int>(gas->baseByNode_.size())) return {};
                    const int offset = gas->baseByNode_[id];
                    if (offset < 0) return {};
                    gas->requiredDofs_ = std::max(gas->requiredDofs_, offset + 3);
                }
            }
            gas->triangleCount_ += faces->size();
        }
        ++gas->chamberCount_;
    }
    gas->loads_ = loads;
    return gas;
}

void SealedGas::strip(SolverTables& tables) {
    std::erase_if(tables.inflationLoadRecords, sealed);
}

bool SealedGas::update(const SolverTables& tables) {
    const auto& loads = tables.inflationLoadRecords;
    if (loads.size() != loads_.size() || translationOffsets(tables) != baseByNode_) return false;
    // Validate all rows before changing any channel. A constant pressure load
    // is still owned by the original graph, so it cannot be updated here.
    for (std::size_t i = 0; i < loads.size(); ++i) {
        const auto& a = loads_[i];
        const auto& b = loads[i];
        if (a.id != b.id || a.pressureMode != b.pressureMode
            || a.membraneTriangles != b.membraneTriangles || a.capTriangles != b.capTriangles)
            return false;
        if (sealed(b)) {
            if (!validParameters(b)) return false;
        } else if (a.initialGaugePressure != b.initialGaugePressure || a.directionSign != b.directionSign
                   || a.externalPressure != b.externalPressure || a.referenceVolume != b.referenceVolume
                   || a.volumeRegularization != b.volumeRegularization || a.gasTemperature != b.gasTemperature) {
            return false;
        }
    }
    for (std::size_t i = 0; i < loads.size(); ++i) {
        auto& a = loads_[i];
        const auto& b = loads[i];
        if (!sealed(b)) continue;
        a.initialGaugePressure = b.initialGaugePressure;
        a.externalPressure = b.externalPressure;
        a.referenceVolume = b.referenceVolume;
        a.volumeRegularization = b.volumeRegularization;
        a.directionSign = b.directionSign;
        a.gasTemperature = b.gasTemperature;
    }
    return true;
}

void SealedGas::addResidual(const Vector& x, Vector& residual) const {
    Vector gradient;
    for (const auto& load : loads_) {
        if (!sealed(load)) continue;
        const auto law = evaluate(load, baseByNode_, x, &gradient);
        residual += law.first * gradient;
    }
}

SparseMatrix SealedGas::localTangent(const Vector& x) const {
    std::vector<Triplet> entries;
    entries.reserve(36 * triangleCount_);
    for (const auto& load : loads_) {
        if (!sealed(load)) continue;
        const double scale = evaluate(load, baseByNode_, x).first / 6.;
        const auto block = [&](int a, int b, int c) {
            // d²V/(da db) maps db to db cross c / 6. Also insert its
            // transpose, retaining the same pattern even at zero pressure.
            for (int i = 0; i < 3; ++i) {
                const int j = (i + 1) % 3;
                const double v = scale * x(c + (i + 2) % 3);
                entries.emplace_back(a + i, b + j,  v);
                entries.emplace_back(b + j, a + i,  v);
                entries.emplace_back(a + j, b + i, -v);
                entries.emplace_back(b + i, a + j, -v);
            }
        };
        forEachFace(load, baseByNode_, [&](int a, int b, int c) {
            block(a, b, c);
            block(b, c, a);
            block(c, a, b);
        });
    }
    SparseMatrix result(x.size(), x.size());
    result.setFromTriplets(entries.begin(), entries.end());
    return result;
}

Matrix SealedGas::columns(const Vector& x) const {
    if (x.size() < requiredDofs_) throw std::invalid_argument("Missing sealed-gas coordinates.");
    Matrix result(x.size(), chamberCount_);
    int col = 0;
    Vector gradient;
    for (const auto& load : loads_) {
        if (!sealed(load)) continue;
        const auto law = evaluate(load, baseByNode_, x, &gradient);
        result.col(col++) = std::sqrt(std::abs(law.second)) * gradient;
    }
    return result;
}

Vector SealedGas::signs(const Vector& x) const {
    if (x.size() < requiredDofs_) throw std::invalid_argument("Missing sealed-gas coordinates.");
    Vector result(chamberCount_);
    int col = 0;
    for (const auto& load : loads_) {
        if (sealed(load))
            result(col++) = evaluate(load, baseByNode_, x).second < 0. ? -1. : 1.;
    }
    return result;
}

void SealedGas::attach(CasadiEquilibriumSystem& system) const {
    if (system.dofNumber < requiredDofs_ || !system.sparseJacobianFunction || !system.residualFunction)
        throw std::invalid_argument("Incompatible equilibrium system for sealed gas.");
    const auto gas = shared_from_this();
    system.residualFunction = [gas, base = system.residualFunction](const Vector& x) {
        Vector residual = base(x);
        gas->addResidual(x, residual);
        return residual;
    };
    system.sparseJacobianFunction = [gas, base = system.sparseJacobianFunction](const Vector& x) {
        SparseMatrix tangent = base(x);
        tangent += gas->localTangent(x);
        tangent.makeCompressed();
        return tangent;
    };
    system.jacobianFunction = [gas, sparse = system.sparseJacobianFunction](const Vector& x) {
        Matrix tangent(sparse(x));
        const Matrix u = gas->columns(x);
        tangent.noalias() += u * gas->signs(x).asDiagonal() * u.transpose();
        return tangent;
    };
    system.derivativeBackendReason += QStringLiteral(";sealed_gas=%1").arg(chamberCount_);
}

} // namespace gt::analysis
