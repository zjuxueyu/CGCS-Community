#include "model/DesignBaselineService.h"

#include "analysis/MembraneMaterial.h"

#include <cmath>
#include <limits>

namespace {

double initialLengthFromForce(double currentLength,
                              double axialRigidity,
                              double forceValue) {
    const double denominator = axialRigidity + forceValue;
    if (!std::isfinite(currentLength) || !std::isfinite(axialRigidity) || !std::isfinite(forceValue)
        || currentLength <= 0.0 || axialRigidity <= 0.0 || denominator <= 0.0) {
        return std::numeric_limits<double>::quiet_NaN();
    }
    return axialRigidity * currentLength / denominator;
}

bool scaledMembraneReferenceMetric(const std::array<double, 3>& currentMetric,
                                   double surfaceStiffness,
                                   double poissonRatio,
                                   double forceValue,
                                   std::array<double, 3>* referenceMetricOut) {
    if (referenceMetricOut == nullptr) {
        return false;
    }
    const double g11 = currentMetric[0];
    const double g12 = currentMetric[1];
    const double g22 = currentMetric[2];
    const double detCurrent = g11 * g22 - g12 * g12;
    if (!(detCurrent > 1.0e-12) || !(surfaceStiffness > 0.0)) {
        return false;
    }

    const double nu = std::clamp(poissonRatio, -0.49, 0.49);
    const double stretchSquared = 1.0 + 2.0 * (1.0 - nu) * forceValue / surfaceStiffness;
    if (!(stretchSquared > 1.0e-12) || !std::isfinite(stretchSquared)) {
        return false;
    }

    *referenceMetricOut = {
        g11 / stretchSquared,
        g12 / stretchSquared,
        g22 / stretchSquared
    };
    const double detReference =
        (*referenceMetricOut)[0] * (*referenceMetricOut)[2] - (*referenceMetricOut)[1] * (*referenceMetricOut)[1];
    return detReference > 1.0e-12;
}

bool isValidMembraneReferenceMetric(const std::array<double, 3>& metric) {
    const double g11 = metric[0];
    const double g12 = metric[1];
    const double g22 = metric[2];
    const double det = g11 * g22 - g12 * g12;
    return std::isfinite(g11)
           && std::isfinite(g12)
           && std::isfinite(g22)
           && g11 > 1.0e-12
           && g22 > 1.0e-12
           && det > 1.0e-12;
}

} // namespace

namespace gt::model {

bool DesignBaselineService::applyType1Baseline(GuiModel& guiModel,
                                               DesignBaselineSummary* summaryOut,
                                               QString* errorMessage) {
    DesignBaselineSummary summary;

    const std::vector<Element> elements = guiModel.elements();
    std::vector<Element> updatedElements;
    updatedElements.reserve(elements.size());
    for (const Element& element : elements) {
        if (gt::model::isMembraneElement(element)) {
            if (element.subnodeIds.size() != 3) {
                continue;
            }

            std::array<double, 3> referenceMetric = element.referenceMetric;
            if (element.analysisType == 0) {
                std::array<double, 3> currentMetric = {0.0, 0.0, 0.0};
                bool recoveredMetric = false;
                if (guiModel.membraneReferenceMetricPrecise(element.subnodeIds, &currentMetric)) {
                    if (gt::model::isOrthotropicMembraneElement(element)) {
                        const gt::model::Subnode* s1 = guiModel.findSubnode(element.subnodeIds[0]);
                        const gt::model::Subnode* s2 = guiModel.findSubnode(element.subnodeIds[1]);
                        const gt::model::Subnode* s3 = guiModel.findSubnode(element.subnodeIds[2]);
                        if (s1 != nullptr && s2 != nullptr && s3 != nullptr) {
                            recoveredMetric =
                                gt::analysis::computeOrthotropicReferenceMetricFromIsotropicTension(
                                    s1->preciseLocalCoord,
                                    s2->preciseLocalCoord,
                                    s3->preciseLocalCoord,
                                    element.forceValue,
                                    element.membraneE1,
                                    element.membraneE2,
                                    element.membraneG12,
                                    element.membraneNu12,
                                    element.thickness,
                                    element.membraneMaterialAngle,
                                    &referenceMetric);
                        }
                    } else {
                        recoveredMetric = scaledMembraneReferenceMetric(currentMetric,
                                                                        element.stiffness,
                                                                        element.poissonRatio,
                                                                        element.forceValue,
                                                                        &referenceMetric);
                    }
                }
                if (!recoveredMetric) {
                    if (errorMessage != nullptr) {
                        *errorMessage =
                            QStringLiteral("Element %1 produced an invalid design baseline metric. current=[%2,%3,%4] Eh=%5 nu=%6 force=%7")
                                .arg(element.id)
                                .arg(currentMetric[0], 0, 'g', 16)
                                .arg(currentMetric[1], 0, 'g', 16)
                                .arg(currentMetric[2], 0, 'g', 16)
                                .arg(element.stiffness, 0, 'g', 16)
                                .arg(element.poissonRatio, 0, 'g', 16)
                                .arg(element.forceValue, 0, 'g', 16);
                    }
                    return false;
                }
                ++summary.convertedType0Count;
            } else if (!isValidMembraneReferenceMetric(referenceMetric)) {
                if (!guiModel.membraneReferenceMetricPrecise(element.subnodeIds, &referenceMetric)) {
                    if (errorMessage != nullptr) {
                        *errorMessage = QStringLiteral("Element %1 has an invalid membrane reference metric.")
                                            .arg(element.id);
                    }
                    return false;
                }
            }

            Element updated = element;
            updated.family = QStringLiteral("membrane");
            updated.analysisType = 1;
            updated.role = QStringLiteral("Membrane");
            updated.stiffness = element.stiffness;
            updated.restLength = 0.0;
            updated.forceValue = element.forceValue;
            updated.rhoOverE = std::max(0.0, element.rhoOverE);
            updated.poissonRatio = std::clamp(element.poissonRatio, -0.49, 0.49);
            updated.referenceMetric = referenceMetric;
            updatedElements.push_back(std::move(updated));
            ++summary.updatedCount;
            continue;
        }

        if (element.subnodeIds.size() < 2) {
            continue;
        }
        if (element.analysisType != 0 && element.analysisType != 1) {
            continue;
        }

        const double currentLength = guiModel.sequenceLength(element.subnodeIds);
        if (!std::isfinite(currentLength) || currentLength <= 0.0) {
            if (errorMessage != nullptr) {
                *errorMessage = QStringLiteral("Element %1 has an invalid current length.").arg(element.id);
            }
            return false;
        }

        double restLength = element.restLength;
        if (element.analysisType == 0) {
            restLength = initialLengthFromForce(currentLength, element.stiffness, element.forceValue);
            if (!std::isfinite(restLength) || restLength <= 0.0) {
                if (errorMessage != nullptr) {
                    *errorMessage = QStringLiteral("Element %1 produced an invalid design baseline length.")
                                        .arg(element.id);
                }
                return false;
            }
            ++summary.convertedType0Count;
        } else if (!std::isfinite(restLength) || restLength <= 0.0) {
            restLength = currentLength;
        }

        Element updated = element;
        updated.family = QStringLiteral("line");
        updated.analysisType = 1;
        updated.role = normalizedLineElementRole(element.role);
        updated.stiffness = element.stiffness;
        updated.restLength = restLength;
        updated.forceValue = element.forceValue;
        updated.rhoOverE = std::max(0.0, element.rhoOverE);
        updatedElements.push_back(std::move(updated));
        ++summary.updatedCount;
    }

    if (!guiModel.applyDesignBaselineUpdates(updatedElements)) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("Failed to apply design baseline element updates.");
        }
        return false;
    }

    if (summaryOut != nullptr) {
        *summaryOut = summary;
    }
    return true;
}

} // namespace gt::model
