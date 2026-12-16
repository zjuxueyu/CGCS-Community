#pragma once

#include <algorithm>
#include <cmath>
#include <limits>
#include <unordered_map>
#include <utility>
#include <vector>

#include "analysis/FormFindingTypes.h"
#include "math/LinearAlgebra.h"
#include "model/GuiModel.h"

// Helpers shared by the sensitivity-driven shape and prestress optimizers.
namespace gt::analysis::optimization {

constexpr double kTiny = 1.0e-12;
// Score added per unit of relative limit violation (f / limit - 1).
constexpr double kViolationPenalty = 1000.0;

inline double finiteOrZero(double value) {
    return std::isfinite(value) ? value : 0.0;
}

// Member forces of one solve, keyed by model element id.
struct MemberForces {
    std::unordered_map<int, double> lineAxial;
    std::unordered_map<int, double> beamAxial;

    explicit MemberForces(const FormFindingResult& result) {
        const std::size_t lineCount =
            std::min(result.tables.modelElementIds.size(), result.elementForces.size());
        lineAxial.reserve(lineCount + result.elementSegmentForces.size());
        for (std::size_t idx = 0; idx < lineCount; ++idx) {
            lineAxial.emplace(result.tables.modelElementIds[idx], finiteOrZero(result.elementForces[idx]));
        }
        for (const auto& [elementId, forces] : result.elementSegmentForces) {
            if (lineAxial.find(elementId) != lineAxial.end()) {
                continue;
            }
            double governing = 0.0;
            for (double force : forces) {
                if (std::abs(force) > std::abs(governing)) {
                    governing = finiteOrZero(force);
                }
            }
            lineAxial.emplace(elementId, governing);
        }
        const std::size_t beamCount =
            std::min(result.tables.beamElementRecords.size(), result.beamElementForces.size());
        beamAxial.reserve(beamCount);
        for (std::size_t idx = 0; idx < beamCount; ++idx) {
            beamAxial.emplace(result.tables.beamElementRecords[idx].id, finiteOrZero(result.beamElementForces[idx]));
        }
    }

    double line(int elementId) const {
        const auto it = lineAxial.find(elementId);
        return it != lineAxial.end() ? it->second : 0.0;
    }
    double beamN(int beamId) const {
        const auto it = beamAxial.find(beamId);
        return it != beamAxial.end() ? it->second : 0.0;
    }
};

// Forces of the listed line elements that have a solver row of their own, in
// list order. Segmented elements are solved as separate segments and have no
// force sensitivity, so the force uniformity leaves them out.
inline std::vector<std::pair<int, double>> solverLineForces(const FormFindingResult& result,
                                                            const std::vector<int>& elementIds) {
    std::unordered_map<int, double> forceById;
    const std::size_t count = std::min(result.tables.modelElementIds.size(), result.elementForces.size());
    forceById.reserve(count);
    for (std::size_t idx = 0; idx < count; ++idx) {
        forceById.emplace(result.tables.modelElementIds[idx], finiteOrZero(result.elementForces[idx]));
    }
    std::vector<std::pair<int, double>> forces;
    forces.reserve(elementIds.size());
    for (int elementId : elementIds) {
        const auto it = forceById.find(elementId);
        if (it != forceById.end()) {
            forces.emplace_back(elementId, it->second);
        }
    }
    return forces;
}

// Force uniformity: coefficient of variation std/mean of |F| (0 for fewer than
// two forces or a zero mean).
inline double forceSpread(const std::vector<std::pair<int, double>>& forces) {
    const int n = static_cast<int>(forces.size());
    if (n < 2) {
        return 0.0;
    }
    double mean = 0.0;
    for (const auto& [id, force] : forces) {
        mean += std::abs(force);
    }
    mean /= static_cast<double>(n);
    if (!(mean > kTiny)) {
        return 0.0;
    }
    double variance = 0.0;
    for (const auto& [id, force] : forces) {
        const double deviation = std::abs(force) - mean;
        variance += deviation * deviation;
    }
    return std::sqrt(variance / static_cast<double>(n)) / mean;
}

// Objective configs of both optimizers share {weight, limit, hasLimit}.
template <typename Config>
bool objectiveActive(const Config& config) {
    return config.weight > 0.0 || (config.hasLimit && config.limit > 0.0);
}

template <typename Config>
bool limitViolated(const Config& config, double value) {
    return config.hasLimit && config.limit > 0.0 && value > config.limit;
}

// Normalisation for an objective term: its value in the starting state, else
// its limit, else 1. Dividing by it puts every term on a common scale.
template <typename Config>
double objectiveScale(const Config& config, double startValue) {
    if (std::isfinite(startValue) && std::abs(startValue) > kTiny) {
        return std::abs(startValue);
    }
    if (config.hasLimit && config.limit > kTiny) {
        return config.limit;
    }
    return 1.0;
}

// Contribution of one term to the score: weight * value / scale, plus the
// penalty for exceeding its limit.
template <typename Config>
double objectiveScore(const Config& config, double scale, double value) {
    double score = config.weight > 0.0 ? config.weight * value / scale : 0.0;
    if (limitViolated(config, value)) {
        score += kViolationPenalty * (value / config.limit - 1.0);
    }
    return score;
}

// dScore/dValue of one term at its current value.
template <typename Config>
double objectiveSlope(const Config& config, double scale, double value) {
    double slope = config.weight > 0.0 ? config.weight / scale : 0.0;
    if (limitViolated(config, value)) {
        slope += kViolationPenalty / config.limit;
    }
    return slope;
}

// Gauss-Newton model of a score made of terms f >= 0. A term f = ||r|| enters
// with the slope dScore/df; scaling its rows by slope/f makes the model
// gradient equal the score gradient, so terms in different units combine on
// the score's own normalised scale.
struct GaussNewtonModel {
    gt::math::Matrix hessian;
    gt::math::Vector gradient;
    int termCount = 0;

    explicit GaussNewtonModel(int parameterCount)
        : hessian(gt::math::Matrix::Zero(parameterCount, parameterCount)),
          gradient(gt::math::Vector::Zero(parameterCount)) {}

    void addTerm(const gt::math::Matrix& jacobian, const gt::math::Vector& residual, double slope) {
        if (!(slope > 0.0) || !std::isfinite(slope)
            || jacobian.rows() != residual.size() || jacobian.cols() != gradient.size()
            || residual.size() == 0) {
            return;
        }
        const double value = residual.norm();
        if (!(value > 1.0e-300) || !std::isfinite(value) || !jacobian.allFinite()) {
            return;
        }
        const double scale = slope / value;
        hessian.noalias() += scale * (jacobian.transpose() * jacobian);
        gradient.noalias() += scale * (jacobian.transpose() * residual);
        ++termCount;
    }

    void addScalarTerm(const gt::math::Vector& valueGradient, double value, double slope) {
        if (valueGradient.size() != gradient.size()) {
            return;
        }
        gt::math::Matrix jacobian(1, gradient.size());
        jacobian.row(0) = valueGradient.transpose();
        gt::math::Vector residual(1);
        residual(0) = value;
        addTerm(jacobian, residual, slope);
    }
};

// Adds the force spread as ||r||, r_j = (|F_j| - mean) / (sqrt(n) mean). Row j
// of `forceGradients` is dF_j/dv for force j of `forces`.
inline void addForceSpreadTerm(GaussNewtonModel* model,
                               const std::vector<std::pair<int, double>>& forces,
                               const gt::math::Matrix& forceGradients,
                               double slope) {
    const int n = static_cast<int>(forces.size());
    if (n < 2 || forceGradients.rows() != n || !(slope > 0.0)) {
        return;
    }
    gt::math::Vector absForces(n);
    gt::math::Matrix absGradients(n, forceGradients.cols());
    for (int idx = 0; idx < n; ++idx) {
        const double force = forces[static_cast<std::size_t>(idx)].second;
        absForces(idx) = std::abs(force);
        absGradients.row(idx) = (force >= 0.0 ? 1.0 : -1.0) * forceGradients.row(idx);
    }
    const double mean = absForces.mean();
    if (!(mean > kTiny)) {
        return;
    }
    const Eigen::RowVectorXd meanGradient = absGradients.colwise().mean();
    const double normalizer = std::sqrt(static_cast<double>(n)) * mean;
    gt::math::Matrix jacobian(n, forceGradients.cols());
    gt::math::Vector residual(n);
    for (int idx = 0; idx < n; ++idx) {
        const double deviation = absForces(idx) - mean;
        residual(idx) = deviation / normalizer;
        jacobian.row(idx) = ((absGradients.row(idx) - meanGradient) - (deviation / mean) * meanGradient) / normalizer;
    }
    model->addTerm(jacobian, residual, slope);
}

// Minimiser of the model over the free parameters (the others stay fixed),
// with Levenberg damping relative to the largest free diagonal entry. The
// damping keeps directions the model barely curves (e.g. scaling prestress
// that hardly matters) from dominating the step.
inline gt::math::Vector gaussNewtonStep(const GaussNewtonModel& model,
                                        const std::vector<bool>& freeParameters,
                                        double relativeDamping) {
    const int n = static_cast<int>(model.gradient.size());
    std::vector<int> freeIndices;
    for (int idx = 0; idx < n; ++idx) {
        if (idx < static_cast<int>(freeParameters.size()) && freeParameters[static_cast<std::size_t>(idx)]) {
            freeIndices.push_back(idx);
        }
    }
    gt::math::Vector step = gt::math::Vector::Zero(n);
    const int m = static_cast<int>(freeIndices.size());
    if (m == 0) {
        return step;
    }
    gt::math::Matrix reduced(m, m);
    gt::math::Vector rhs(m);
    double maxDiagonal = 0.0;
    for (int row = 0; row < m; ++row) {
        rhs(row) = -model.gradient(freeIndices[static_cast<std::size_t>(row)]);
        for (int col = 0; col < m; ++col) {
            reduced(row, col) = model.hessian(freeIndices[static_cast<std::size_t>(row)],
                                              freeIndices[static_cast<std::size_t>(col)]);
        }
        maxDiagonal = std::max(maxDiagonal, std::abs(reduced(row, row)));
    }
    const double damping = std::max(relativeDamping, 1.0e-14) * std::max(maxDiagonal, 1.0e-300);
    reduced.diagonal().array() += damping;
    const gt::math::Vector reducedStep = reduced.ldlt().solve(rhs);
    if (!reducedStep.allFinite()) {
        return gt::math::Vector();
    }
    for (int row = 0; row < m; ++row) {
        step(freeIndices[static_cast<std::size_t>(row)]) = reducedStep(row);
    }
    return step;
}

} // namespace gt::analysis::optimization
