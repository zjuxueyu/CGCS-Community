#include "model/AxialSpring.h"
#include "postprocessing/MainWindowPostProcessingHelpers.h"

#include "analysis/FormFindingModelBuilder.h"
#include "analysis/FormFindingService.h"
#include "analysis/MembraneMaterial.h"
#include "model/FormFindingResultApplier.h"
#include "model/SectionGeometry.h"
#include "ui/UiScale.h"

#include <QBrush>
#include <QFont>
#include <QJsonObject>
#include <QTreeWidgetItem>
#include <QVector3D>

#include <Eigen/SVD>

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <unordered_map>

namespace gt::mainwindow_post {

std::vector<int> normalizedDrivenTargetElementIds(const gt::analysis::DrivenSimulationOptions& options) {
    std::vector<int> ids;
    ids.reserve(options.drivenElementRanges.size() + options.targetElementIds.size() + 1);
    auto append = [&ids](int elementId) {
        if (elementId <= 0
            || std::find(ids.begin(), ids.end(), elementId) != ids.end()) {
            return;
        }
        ids.push_back(elementId);
    };
    for (const gt::analysis::DrivenElementDriveRange& range : options.drivenElementRanges) {
        append(range.elementId);
    }
    for (int elementId : options.targetElementIds) {
        append(elementId);
    }
    append(options.targetElementId);
    return ids;
}

std::vector<int> normalizedDrivenTargetElementIds(const gt::analysis::DrivenSimulationResult& result) {
    std::vector<int> ids;
    ids.reserve(result.drivenElementRanges.size() + result.targetElementIds.size() + 1);
    auto append = [&ids](int elementId) {
        if (elementId <= 0
            || std::find(ids.begin(), ids.end(), elementId) != ids.end()) {
            return;
        }
        ids.push_back(elementId);
    };
    for (const gt::analysis::DrivenElementDriveRange& range : result.drivenElementRanges) {
        append(range.elementId);
    }
    for (int elementId : result.targetElementIds) {
        append(elementId);
    }
    append(result.targetElementId);
    return ids;
}

QString previewComponent(const QString& previewKind, const QString& defaultComponent) {
    const int separator = previewKind.lastIndexOf(QLatin1Char(':'));
    if (separator < 0) {
        return defaultComponent;
    }
    const QString component = previewKind.mid(separator + 1).trimmed().toLower();
    return component.isEmpty() ? defaultComponent : component;
}

QString previewBaseKind(const QString& previewKind) {
    const int separator = previewKind.lastIndexOf(QLatin1Char(':'));
    return separator < 0 ? previewKind : previewKind.left(separator);
}

bool previewKindMatches(const QString& previewKind, const QString& expected) {
    return previewBaseKind(previewKind) == expected;
}

bool previewKindStartsWith(const QString& previewKind, const QString& prefix) {
    return previewBaseKind(previewKind).startsWith(prefix);
}

int previewStepIndexAfterPrefix(const QString& previewKind,
                                const QString& prefix,
                                bool* okOut) {
    bool ok = false;
    const QString base = previewBaseKind(previewKind);
    const int value = base.mid(prefix.size()).toInt(&ok);
    if (okOut != nullptr) {
        *okOut = ok;
    }
    return value;
}

bool isStaticResponseCurveConfigValid(const gt::analysis::DrivenResponseCurveConfig& config) {
    if (config.targetId <= 0) {
        return false;
    }
    if (gt::analysis::normalizedDrivenResponseType(config.responseType) == QStringLiteral("element_force")) {
        return true;
    }
    return !gt::analysis::normalizedDrivenResponseComponent(config.component, config.responseType).isEmpty();
}

gt::analysis::DrivenResponseCurveConfig defaultStaticResponseCurveConfig() {
    gt::analysis::DrivenResponseCurveConfig config;
    config.responseType = QStringLiteral("node_displacement");
    config.targetId = 0;
    config.component = QStringLiteral("umag");
    return config;
}

double residualNormOf(const gt::analysis::FormFindingResult& result) {
    return gt::analysis::convergenceResidualRmsNorm(result);
}

QString safeFormFindingResultSummary(const gt::analysis::FormFindingResult& result) {
    return QStringLiteral("RMS residual %1 | DOF %2 | Unknowns %3")
        .arg(residualNormOf(result), 0, 'e', 3)
        .arg(result.dofNumber)
        .arg(result.unknownNumber);
}

QVector<double> eigenVectorToQVector(const gt::math::Vector& values) {
    QVector<double> output;
    output.reserve(static_cast<int>(values.size()));
    for (int idx = 0; idx < values.size(); ++idx) {
        output.push_back(values(idx));
    }
    return output;
}

bool tryResultElementForceById(const gt::analysis::FormFindingResult& result,
                               int elementId,
                               double* valueOut) {
    if (valueOut == nullptr || elementId <= 0) {
        return false;
    }

    const std::size_t forceCount = result.elementForces.size();
    if (!result.tables.modelElementIds.empty()
        && result.tables.modelElementIds.size() == forceCount) {
        for (std::size_t idx = 0; idx < result.tables.modelElementIds.size(); ++idx) {
            if (result.tables.modelElementIds[idx] == elementId) {
                *valueOut = result.elementForces[idx];
                return true;
            }
        }
    }
    return false;
}

bool tryResultBeamForceById(const gt::analysis::FormFindingResult& result,
                            const gt::model::GuiModel* sceneModel,
                            int beamElementId,
                            double* valueOut) {
    if (valueOut == nullptr || beamElementId <= 0) {
        return false;
    }
    for (std::size_t idx = 0; idx < result.tables.beamElementRecords.size()
                              && idx < result.beamElementForces.size();
         ++idx) {
        if (result.tables.beamElementRecords[idx].id == beamElementId) {
            *valueOut = result.beamElementForces[idx];
            return true;
        }
    }
    if (sceneModel != nullptr
        && result.beamElementForces.size() == sceneModel->beamElements().size()) {
        for (std::size_t idx = 0; idx < sceneModel->beamElements().size(); ++idx) {
            if (sceneModel->beamElements()[idx].id == beamElementId) {
                *valueOut = result.beamElementForces[idx];
                return true;
            }
        }
    }
    return false;
}

QVector<int> beamElementIdsForResultFrame(const gt::analysis::FormFindingResult& result,
                                          const gt::model::GuiModel* sceneModel) {
    QVector<int> ids;
    if (!result.tables.beamElementRecords.empty()) {
        ids.reserve(static_cast<int>(result.tables.beamElementRecords.size()));
        for (const auto& record : result.tables.beamElementRecords) {
            ids.push_back(record.id);
        }
        return ids;
    }
    if (sceneModel != nullptr
        && result.beamElementForces.size() == sceneModel->beamElements().size()) {
        ids.reserve(static_cast<int>(sceneModel->beamElements().size()));
        for (const auto& beamElement : sceneModel->beamElements()) {
            ids.push_back(beamElement.id);
        }
    }
    return ids;
}

QVector3D subnodeCenter(const gt::model::GuiModel& guiModel, int subnodeId);
QVector3D elementCenter(const gt::model::GuiModel& guiModel, int elementId);
double elementForceForPreview(const gt::model::Element& element,
                              const gt::model::GuiModel& sceneModel,
                              const gt::analysis::FormFindingResult& result,
                              std::size_t fallbackIndex);

long long elementSegmentScalarKey(int elementId, std::size_t segmentIndex) {
    return (static_cast<long long>(elementId) << 32)
           ^ static_cast<long long>(static_cast<unsigned int>(segmentIndex));
}

MembraneContourComponent membraneContourComponentFromKey(const QString& key) {
    const QString trimmed = key.trimmed();
    if (trimmed.compare(QStringLiteral("N12"), Qt::CaseInsensitive) == 0) {
        return MembraneContourComponent::N12;
    }
    if (trimmed.compare(QStringLiteral("N2"), Qt::CaseInsensitive) == 0) {
        return MembraneContourComponent::N2;
    }
    return MembraneContourComponent::N1;
}

QString membraneContourComponentKey(MembraneContourComponent component) {
    switch (component) {
        case MembraneContourComponent::N2:
            return QStringLiteral("N2");
        case MembraneContourComponent::N12:
            return QStringLiteral("N12");
        default:
            return QStringLiteral("N1");
    }
}

gt::math::Matrix3 beamReferenceFrame(const gt::analysis::BeamElementRecord& beamElement) {
    const gt::math::Vector3 axis = beamElement.referenceEnd - beamElement.referenceStart;
    gt::math::Vector3 ex(1.0, 0.0, 0.0);
    if (axis.squaredNorm() > 1.0e-12) {
        ex = axis.normalized();
    }
    gt::math::Vector3 ey = beamElement.referenceAxisY;
    if (ey.squaredNorm() <= 1.0e-12) {
        ey = std::abs(ex.dot(gt::math::Vector3(0.0, 0.0, 1.0))) > 0.98
                 ? gt::math::Vector3(0.0, 1.0, 0.0)
                 : gt::math::Vector3(0.0, 0.0, 1.0);
    }
    ey = ey - ex * ex.dot(ey);
    if (ey.squaredNorm() <= 1.0e-12) {
        ey = gt::math::Vector3(0.0, 1.0, 0.0) - ex * ex.dot(gt::math::Vector3(0.0, 1.0, 0.0));
    }
    ey.normalize();
    gt::math::Vector3 ez = ex.cross(ey);
    if (ez.squaredNorm() <= 1.0e-12) {
        ez = beamElement.referenceAxisZ;
    }
    if (ez.squaredNorm() <= 1.0e-12) {
        ez = gt::math::Vector3(0.0, 0.0, 1.0);
    }
    ez.normalize();
    ey = ez.cross(ex).normalized();

    gt::math::Matrix3 frame = gt::math::Matrix3::Zero();
    frame.col(0) = ex;
    frame.col(1) = ey;
    frame.col(2) = ez;
    return frame;
}

gt::math::Matrix3 beamRotationMatrixA1(double angle) {
    const double c = std::cos(angle);
    const double s = std::sin(angle);
    gt::math::Matrix3 matrix = gt::math::Matrix3::Identity();
    matrix(1, 1) = c;
    matrix(1, 2) = -s;
    matrix(2, 1) = s;
    matrix(2, 2) = c;
    return matrix;
}

gt::math::Matrix3 beamRotationMatrixA2(double angle) {
    const double c = std::cos(angle);
    const double s = std::sin(angle);
    gt::math::Matrix3 matrix = gt::math::Matrix3::Identity();
    matrix(0, 0) = c;
    matrix(0, 2) = s;
    matrix(2, 0) = -s;
    matrix(2, 2) = c;
    return matrix;
}

gt::math::Matrix3 beamRotationMatrixA3(double angle) {
    const double c = std::cos(angle);
    const double s = std::sin(angle);
    gt::math::Matrix3 matrix = gt::math::Matrix3::Identity();
    matrix(0, 0) = c;
    matrix(0, 1) = -s;
    matrix(1, 0) = s;
    matrix(1, 1) = c;
    return matrix;
}

gt::math::Matrix3 beamNodeRotationIncrement(const gt::math::Vector& solution, int baseIndex) {
    if (baseIndex < 0 || solution.size() <= baseIndex + 5) {
        return gt::math::Matrix3::Identity();
    }
    return beamRotationMatrixA1(solution(baseIndex + 3))
           * beamRotationMatrixA2(solution(baseIndex + 4))
           * beamRotationMatrixA3(solution(baseIndex + 5));
}

bool solvedPositionForSolverNode(const gt::analysis::FormFindingResult& result,
                                 int solverNodeId,
                                 gt::math::Vector3* position) {
    if (position == nullptr || solverNodeId <= 0) {
        return false;
    }
    const std::size_t index = static_cast<std::size_t>(solverNodeId - 1);
    if (index < result.tables.solverNodeToSubnodeId.size()) {
        const auto solvedIt = result.solvedSubnodeCoords.find(result.tables.solverNodeToSubnodeId[index]);
        if (solvedIt != result.solvedSubnodeCoords.end() && solvedIt->second.allFinite()) {
            *position = solvedIt->second;
            return true;
        }
    }
    const int row = solverNodeId - 1;
    if (row >= 0 && row < result.solvedNodeTable.rows() && result.solvedNodeTable.cols() >= 4) {
        gt::math::Vector3 value(result.solvedNodeTable(row, 1),
                                result.solvedNodeTable(row, 2),
                                result.solvedNodeTable(row, 3));
        if (value.allFinite()) {
            *position = value;
            return true;
        }
    }
    return false;
}

gt::math::Vector3 normalizedBeamVector(const gt::math::Vector3& value,
                                       const gt::math::Vector3& fallback) {
    const double norm = value.norm();
    if (norm > 1.0e-12 && std::isfinite(norm)) {
        return value / norm;
    }
    const double fallbackNorm = fallback.norm();
    if (fallbackNorm > 1.0e-12 && std::isfinite(fallbackNorm)) {
        return fallback / fallbackNorm;
    }
    return gt::math::Vector3(1.0, 0.0, 0.0);
}

gt::math::Vector3 rotationVectorFromMatrixLogMap(const gt::math::Matrix3& rotation) {
    gt::math::Vector3 skewVee;
    skewVee(0) = rotation(2, 1) - rotation(1, 2);
    skewVee(1) = rotation(0, 2) - rotation(2, 0);
    skewVee(2) = rotation(1, 0) - rotation(0, 1);

    const double sinAngle = 0.5 * skewVee.norm();
    const double cosAngle = 0.5 * (rotation.trace() - 1.0);
    if (sinAngle > 1.0e-8 && std::isfinite(sinAngle) && std::isfinite(cosAngle)) {
        const double angle = std::atan2(sinAngle, cosAngle);
        return (angle / (2.0 * sinAngle)) * skewVee;
    }
    return 0.5 * skewVee;
}

bool beamCorotationalEndRotations(const gt::analysis::BeamElementRecord& beamElement,
                                  const gt::analysis::FormFindingResult& result,
                                  gt::math::Vector3* startOmega,
                                  gt::math::Vector3* endOmega) {
    if (startOmega == nullptr
        || endOmega == nullptr
        || beamElement.startBaseIndex < 0
        || beamElement.endBaseIndex < 0
        || result.solution.size() <= std::max(beamElement.startBaseIndex + 5,
                                       beamElement.endBaseIndex + 5)) {
        return false;
    }

    gt::math::Vector3 startPosition = gt::math::Vector3::Zero();
    gt::math::Vector3 endPosition = gt::math::Vector3::Zero();
    if (!solvedPositionForSolverNode(result, beamElement.startSolverNodeId, &startPosition)
        || !solvedPositionForSolverNode(result, beamElement.endSolverNodeId, &endPosition)) {
        return false;
    }
    const gt::math::Vector3 chord = endPosition - startPosition;
    if (!(chord.squaredNorm() > 1.0e-16)) {
        return false;
    }

    const gt::math::Matrix3 referenceFrame = beamReferenceFrame(beamElement);
    const gt::math::Matrix3 startRotation =
        beamNodeRotationIncrement(result.solution, beamElement.startBaseIndex) * referenceFrame;
    const gt::math::Matrix3 endRotation =
        beamNodeRotationIncrement(result.solution, beamElement.endBaseIndex) * referenceFrame;

    const gt::math::Vector3 ex = normalizedBeamVector(chord, referenceFrame.col(0));
    gt::math::Vector3 ey = startRotation.col(1) + endRotation.col(1);
    ey = ey - ex * ex.dot(ey);
    ey = normalizedBeamVector(ey, referenceFrame.col(1) - ex * ex.dot(referenceFrame.col(1)));
    gt::math::Vector3 ez = normalizedBeamVector(ex.cross(ey), referenceFrame.col(2));
    ey = normalizedBeamVector(ez.cross(ex), ey);

    gt::math::Matrix3 corotationalFrame = gt::math::Matrix3::Zero();
    corotationalFrame.col(0) = ex;
    corotationalFrame.col(1) = ey;
    corotationalFrame.col(2) = ez;

    *startOmega = rotationVectorFromMatrixLogMap(corotationalFrame.transpose() * startRotation);
    *endOmega = rotationVectorFromMatrixLogMap(corotationalFrame.transpose() * endRotation);
    return startOmega->allFinite() && endOmega->allFinite();
}

bool tryBeamEndMomentsById(const gt::analysis::FormFindingResult& result,
                           int beamElementId,
                           double* startMy,
                           double* endMy,
                           double* startMz,
                           double* endMz) {
    if (beamElementId <= 0
        || startMy == nullptr
        || endMy == nullptr
        || startMz == nullptr
        || endMz == nullptr) {
        return false;
    }
    for (const gt::analysis::BeamEndMomentRecord& moment : result.beamEndMoments) {
        if (moment.id == beamElementId) {
            *startMy = moment.startMy;
            *endMy = moment.endMy;
            *startMz = moment.startMz;
            *endMz = moment.endMz;
            return true;
        }
    }
    if (result.solution.size() <= 0) {
        return false;
    }
    for (const gt::analysis::BeamElementRecord& beamElement : result.tables.beamElementRecords) {
        if (beamElement.id != beamElementId) {
            continue;
        }
        if (beamElement.startBaseIndex < 0
            || beamElement.endBaseIndex < 0
            || result.solution.size() <= std::max(beamElement.startBaseIndex + 5,
                                                  beamElement.endBaseIndex + 5)
            || !(beamElement.referenceLength > 1.0e-12)) {
            return false;
        }

        gt::math::Vector3 startOmega = gt::math::Vector3::Zero();
        gt::math::Vector3 endOmega = gt::math::Vector3::Zero();
        if (!beamCorotationalEndRotations(beamElement, result, &startOmega, &endOmega)) {
            return false;
        }
        const double coeffY = beamElement.elasticModulus * beamElement.inertiaY / beamElement.referenceLength;
        const double coeffZ = beamElement.elasticModulus * beamElement.inertiaZ / beamElement.referenceLength;
        if (!std::isfinite(coeffY) || !std::isfinite(coeffZ)) {
            return false;
        }
        *startMy = coeffY * (4.0 * startOmega(1) + 2.0 * endOmega(1));
        *endMy = coeffY * (2.0 * startOmega(1) + 4.0 * endOmega(1));
        *startMz = coeffZ * (4.0 * startOmega(2) + 2.0 * endOmega(2));
        *endMz = coeffZ * (2.0 * startOmega(2) + 4.0 * endOmega(2));
        return true;
    }
    return false;
}

double positiveJsonDouble(const QJsonObject& object,
                          std::initializer_list<QString> keys,
                          double fallback = 0.0) {
    for (const QString& key : keys) {
        const double value = object.value(key).toDouble(std::numeric_limits<double>::quiet_NaN());
        if (std::isfinite(value) && value > 0.0) {
            return value;
        }
    }
    return fallback;
}

struct SectionExtremeFiberDistances {
    double cy = 0.0;
    double cz = 0.0;
};

SectionExtremeFiberDistances sectionExtremeFiberDistances(const QJsonObject& sectionParameters,
                                                          double area,
                                                          double inertiaY,
                                                          double inertiaZ) {
    const QString shape = sectionParameters.value(QStringLiteral("shape")).toString().trimmed().toLower();
    SectionExtremeFiberDistances distances;
    if (shape == QStringLiteral("circular")) {
        const double diameter =
            positiveJsonDouble(sectionParameters,
                               {QStringLiteral("outerDiameter"),
                                QStringLiteral("outerDiameter_m"),
                                QStringLiteral("equivalentDiameter"),
                                QStringLiteral("equivalentDiameter_m")});
        if (diameter > 0.0) {
            distances.cy = 0.5 * diameter;
            distances.cz = 0.5 * diameter;
            return distances;
        }
    } else if (shape == QStringLiteral("rectangular")) {
        const double width =
            positiveJsonDouble(sectionParameters,
                               {QStringLiteral("outerWidth"), QStringLiteral("width"), QStringLiteral("width_m")});
        const double height =
            positiveJsonDouble(sectionParameters,
                               {QStringLiteral("outerHeight"), QStringLiteral("height"), QStringLiteral("height_m")});
        if (width > 0.0) {
            distances.cy = 0.5 * width;
        }
        if (height > 0.0) {
            distances.cz = 0.5 * height;
        }
        if (distances.cy > 0.0 && distances.cz > 0.0) {
            return distances;
        }
    } else if (shape == QStringLiteral("h")) {
        const double width =
            positiveJsonDouble(sectionParameters,
                               {QStringLiteral("flangeWidth"), QStringLiteral("width"), QStringLiteral("width_m")});
        const double height =
            positiveJsonDouble(sectionParameters, {QStringLiteral("height"), QStringLiteral("height_m")});
        if (width > 0.0) {
            distances.cy = 0.5 * width;
        }
        if (height > 0.0) {
            distances.cz = 0.5 * height;
        }
        if (distances.cy > 0.0 && distances.cz > 0.0) {
            return distances;
        }
    } else {
        // Remaining shapes are not doubly symmetric in general: measure from the centroid.
        const gt::sections::SectionGeometry geometry = gt::sections::computeSectionGeometry(sectionParameters);
        if (geometry.valid) {
            distances.cy = geometry.extremeY;
            distances.cz = geometry.extremeZ;
            return distances;
        }
    }

    if (area > 0.0 && std::isfinite(area)) {
        const double equivalentDiameter = std::sqrt(4.0 * area / std::numbers::pi);
        distances.cy = 0.5 * equivalentDiameter;
        distances.cz = 0.5 * equivalentDiameter;
    }
    if (!(distances.cy > 0.0) && inertiaZ > 0.0 && area > 0.0) {
        distances.cy = std::sqrt(std::max(0.0, 4.0 * inertiaZ / area));
    }
    if (!(distances.cz > 0.0) && inertiaY > 0.0 && area > 0.0) {
        distances.cz = std::sqrt(std::max(0.0, 4.0 * inertiaY / area));
    }
    return distances;
}

double stressMpa(double stressPa) {
    return stressPa * 1.0e-6;
}

bool signedLineStressMpa(const gt::model::Element& element,
                         double axialForce,
                         double* valueOut) {
    if (valueOut == nullptr || !(element.area > 0.0) || !std::isfinite(element.area)) {
        return false;
    }
    const double stress = axialForce / element.area;
    if (!std::isfinite(stress)) {
        return false;
    }
    *valueOut = stressMpa(stress);
    return true;
}

bool signedMembraneStressMpa(const gt::model::Element& element,
                             double membraneForcePerLength,
                             double* valueOut) {
    if (valueOut == nullptr
        || !gt::model::isMembraneElement(element)
        || !(element.thickness > 0.0)
        || !std::isfinite(element.thickness)) {
        return false;
    }
    const double stress = membraneForcePerLength / element.thickness;
    if (!std::isfinite(stress)) {
        return false;
    }
    *valueOut = stressMpa(stress);
    return true;
}



double pickMembraneStressComponent(const gt::analysis::MembraneStressResult& stress,
                                   MembraneContourComponent component) {
    switch (component) {
        case MembraneContourComponent::N2:
            return stress.N2;
        case MembraneContourComponent::N12:
            return stress.N12;
        default:
            return stress.N1;
    }
}

bool membraneContourForcePerLength(const gt::model::Element& element,
                                   const gt::model::GuiModel& sceneModel,
                                   double fallbackForcePerLength,
                                   MembraneContourComponent component,
                                   double* valueOut) {
    if (valueOut == nullptr || !gt::model::isMembraneElement(element)) {
        return false;
    }
    if (element.analysisType == 0) {
        *valueOut = component == MembraneContourComponent::N12 ? 0.0 : fallbackForcePerLength;
        return std::isfinite(*valueOut);
    }
    if (element.analysisType != 1) {
        return false;
    }
    std::array<double, 3> currentMetric{};
    if (!sceneModel.membraneReferenceMetricPrecise(element.subnodeIds, &currentMetric)) {
        return false;
    }
    gt::analysis::MembraneStressResult stress;
    const bool ok = gt::model::isOrthotropicMembraneElement(element)
        ? gt::analysis::computeOrthotropicMembraneStress(currentMetric, element.referenceMetric,
              element.membraneE1 * element.thickness, element.membraneE2 * element.thickness,
              element.membraneG12 * element.thickness, element.membraneNu12,
              element.membraneMaterialAngle, &stress)
        : gt::analysis::computeIsotropicMembraneStress(currentMetric, element.referenceMetric,
              element.stiffness, element.poissonRatio, &stress);
    if (!ok) {
        return false; // Do not present an old scalar result as a directional stress.
    }
    *valueOut = pickMembraneStressComponent(stress, component);
    return std::isfinite(*valueOut);
}

bool signedMembraneContourStressMpa(const gt::model::Element& element,
                                    const gt::model::GuiModel& sceneModel,
                                    double fallbackForcePerLength,
                                    MembraneContourComponent component,
                                    double* valueOut) {
    double forcePerLength = 0.0;
    if (!membraneContourForcePerLength(element,
                                       sceneModel,
                                       fallbackForcePerLength,
                                       component,
                                       &forcePerLength)) {
        return false;
    }
    return signedMembraneStressMpa(element, forcePerLength, valueOut);
}

bool signedBeamMaxStressMpa(const gt::model::BeamElement& beamElement,
                            double axialForce,
                            double startMy,
                            double endMy,
                            double startMz,
                            double endMz,
                            double* valueOut) {
    if (valueOut == nullptr
        || !(beamElement.area > 0.0)
        || !(beamElement.inertiaY > 0.0)
        || !(beamElement.inertiaZ > 0.0)
        || !std::isfinite(beamElement.area)
        || !std::isfinite(beamElement.inertiaY)
        || !std::isfinite(beamElement.inertiaZ)) {
        return false;
    }
    const SectionExtremeFiberDistances distances =
        sectionExtremeFiberDistances(beamElement.sectionParameters,
                                     beamElement.area,
                                     beamElement.inertiaY,
                                     beamElement.inertiaZ);
    if (!(distances.cy > 0.0) || !(distances.cz > 0.0)) {
        return false;
    }
    const double axialStress = axialForce / beamElement.area;
    const double wy = beamElement.inertiaY / distances.cz;
    const double wz = beamElement.inertiaZ / distances.cy;
    if (!std::isfinite(axialStress) || !(wy > 0.0) || !(wz > 0.0)) {
        return false;
    }

    double controllingStress = axialStress;
    auto considerMomentPair = [&](double my, double mz) {
        const double bendY = my / wy;
        const double bendZ = mz / wz;
        if (!std::isfinite(bendY) || !std::isfinite(bendZ)) {
            return;
        }
        for (double sy : {-1.0, 1.0}) {
            for (double sz : {-1.0, 1.0}) {
                const double candidate = axialStress + sy * bendY + sz * bendZ;
                if (std::abs(candidate) > std::abs(controllingStress)) {
                    controllingStress = candidate;
                }
            }
        }
    };
    considerMomentPair(startMy, startMz);
    considerMomentPair(endMy, endMz);
    if (!std::isfinite(controllingStress)) {
        return false;
    }
    *valueOut = stressMpa(controllingStress);
    return true;
}

void applyFormFindingElementForces(gt::model::GuiModel& model,
                                   const gt::analysis::FormFindingResult& result) {
    for (std::size_t idx = 0; idx < model.elements().size(); ++idx) {
        const int elementId = model.elements()[idx].id;
        double value = 0.0;
        if (!tryResultElementForceById(result, elementId, &value)) {
            if (idx >= result.elementForces.size()) {
                continue;
            }
            value = result.elementForces[idx];
        }
        gt::model::Element* element = const_cast<gt::model::Element*>(model.findElement(elementId));
        if (element != nullptr) {
            element->forceValue = value;
        }
    }
}

bool applyFormFindingResultForPreview(gt::model::GuiModel& model,
                                      const gt::analysis::FormFindingResult& result,
                                      QString* errorMessage = nullptr) {
    if (result.solution.size() <= 0 || result.dofNumber <= 0) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("No solved state is available for preview.");
        }
        return false;
    }

    QString applyError;
    if (!gt::model::FormFindingResultApplier::apply(model, result, &applyError)) {
        if (errorMessage != nullptr) {
            *errorMessage = applyError;
        }
        return false;
    }
    applyFormFindingElementForces(model, result);
    return true;
}

double elementForceForPreview(const gt::model::Element& element,
                              const gt::model::GuiModel& sceneModel,
                              const gt::analysis::FormFindingResult& result,
                              std::size_t fallbackIndex) {
    double value = 0.0;
    if (tryResultElementForceById(result, element.id, &value)) {
        return value;
    }

    if (fallbackIndex < result.elementForces.size()) {
        return result.elementForces[fallbackIndex];
    }

    if (gt::model::isMembraneElement(element)) {
        return sceneModel.membraneStressValue(element);
    }

    if (element.analysisType == 0) {
        return element.forceValue;
    }

    const double currentLength = sceneModel.sequenceLengthPrecise(element.subnodeIds);
    if (gt::model::isAxialSpring(element))
        return gt::model::springForce(gt::model::springSettings(element),currentLength);
    if (element.analysisType == 1
        && std::isfinite(currentLength)
        && currentLength > 0.0
        && element.restLength > 0.0
        && element.stiffness > 0.0) {
        return element.stiffness / element.restLength * (currentLength - element.restLength);
    }
    return 0.0;
}

double maxAbsElementForceForResult(const gt::analysis::FormFindingResult& result) {
    double maxAbsValue = 0.0;
    for (double value : result.elementForces) {
        maxAbsValue = std::max(maxAbsValue, std::abs(value));
    }
    for (const auto& [elementId, segmentForces] : result.elementSegmentForces) {
        Q_UNUSED(elementId);
        for (double value : segmentForces) {
            maxAbsValue = std::max(maxAbsValue, std::abs(value));
        }
    }
    for (double value : result.beamElementForces) {
        maxAbsValue = std::max(maxAbsValue, std::abs(value));
    }
    return maxAbsValue;
}

double maxAbsElementForceForDrivenSteps(const gt::analysis::DrivenSimulationResult& result) {
    double maxAbsValue = 0.0;
    for (const gt::analysis::DrivenSimulationStepResult& step : result.steps) {
        maxAbsValue = std::max(maxAbsValue, maxAbsElementForceForResult(step.formFindingResult));
        for (double value : step.formFindingResult.beamElementForces) {
            maxAbsValue = std::max(maxAbsValue, std::abs(value));
        }
    }
    return maxAbsValue;
}

double maxAbsBeamMomentForDrivenSteps(const gt::analysis::DrivenSimulationResult& result,
                                      const QString& component) {
    double maxAbsValue = 0.0;
    for (const gt::analysis::DrivenSimulationStepResult& step : result.steps) {
        if (!step.formFindingResult.beamEndMoments.empty()) {
            for (const auto& moment : step.formFindingResult.beamEndMoments) {
                const double a = component == QStringLiteral("moment_y") ? moment.startMy : moment.startMz;
                const double b = component == QStringLiteral("moment_y") ? moment.endMy : moment.endMz;
                maxAbsValue = std::max(maxAbsValue, std::abs(a));
                maxAbsValue = std::max(maxAbsValue, std::abs(b));
            }
        } else {
            for (const auto& beamElement : step.formFindingResult.tables.beamElementRecords) {
                double startMy = 0.0;
                double endMy = 0.0;
                double startMz = 0.0;
                double endMz = 0.0;
                if (!tryBeamEndMomentsById(step.formFindingResult,
                                           beamElement.id,
                                           &startMy,
                                           &endMy,
                                           &startMz,
                                           &endMz)) {
                    continue;
                }
                const double a = component == QStringLiteral("moment_y") ? startMy : startMz;
                const double b = component == QStringLiteral("moment_y") ? endMy : endMz;
                maxAbsValue = std::max(maxAbsValue, std::abs(a));
                maxAbsValue = std::max(maxAbsValue, std::abs(b));
            }
        }
    }
    return maxAbsValue;
}

double maxAbsElementForceForStaticSteps(const gt::analysis::AnalysisTask::StaticResult& result) {
    double maxAbsValue = 0.0;
    for (const gt::analysis::AnalysisTask::StaticStepResult& step : result.steps) {
        maxAbsValue = std::max(maxAbsValue, maxAbsElementForceForResult(step.formFindingResult));
        for (double value : step.formFindingResult.beamElementForces) {
            maxAbsValue = std::max(maxAbsValue, std::abs(value));
        }
    }
    return maxAbsValue;
}

double maxAbsBeamMomentForStaticSteps(const gt::analysis::AnalysisTask::StaticResult& result,
                                      const QString& component) {
    double maxAbsValue = 0.0;
    for (const gt::analysis::AnalysisTask::StaticStepResult& step : result.steps) {
        if (!step.formFindingResult.beamEndMoments.empty()) {
            for (const auto& moment : step.formFindingResult.beamEndMoments) {
                const double a = component == QStringLiteral("moment_y") ? moment.startMy : moment.startMz;
                const double b = component == QStringLiteral("moment_y") ? moment.endMy : moment.endMz;
                maxAbsValue = std::max(maxAbsValue, std::abs(a));
                maxAbsValue = std::max(maxAbsValue, std::abs(b));
            }
        } else {
            for (const auto& beamElement : step.formFindingResult.tables.beamElementRecords) {
                double startMy = 0.0;
                double endMy = 0.0;
                double startMz = 0.0;
                double endMz = 0.0;
                if (!tryBeamEndMomentsById(step.formFindingResult,
                                           beamElement.id,
                                           &startMy,
                                           &endMy,
                                           &startMz,
                                           &endMz)) {
                    continue;
                }
                const double a = component == QStringLiteral("moment_y") ? startMy : startMz;
                const double b = component == QStringLiteral("moment_y") ? endMy : endMz;
                maxAbsValue = std::max(maxAbsValue, std::abs(a));
                maxAbsValue = std::max(maxAbsValue, std::abs(b));
            }
        }
    }
    return maxAbsValue;
}

double maxAbsStressForResult(const gt::model::GuiModel& sceneModel,
                             const gt::analysis::FormFindingResult& result) {
    double maxAbsValue = 0.0;
    for (std::size_t idx = 0; idx < sceneModel.elements().size(); ++idx) {
        const gt::model::Element& element = sceneModel.elements()[idx];
        if (gt::model::isMembraneElement(element)) {
            double stress = 0.0;
            if (!signedMembraneContourStressMpa(element,
                                                sceneModel,
                                                elementForceForPreview(element, sceneModel, result, idx),
                                                MembraneContourComponent::N1,
                                                &stress)) {
                continue;
            }
            maxAbsValue = std::max(maxAbsValue, std::abs(stress));
            continue;
        }
        if (!gt::model::isLineElement(element)) {
            continue;
        }
        const auto segmentIt = result.elementSegmentForces.find(element.id);
        if (segmentIt != result.elementSegmentForces.end()) {
            for (double force : segmentIt->second) {
                double stress = 0.0;
                if (signedLineStressMpa(element, force, &stress)) {
                    maxAbsValue = std::max(maxAbsValue, std::abs(stress));
                }
            }
            continue;
        }
        double stress = 0.0;
        if (signedLineStressMpa(element,
                                elementForceForPreview(element, sceneModel, result, idx),
                                &stress)) {
            maxAbsValue = std::max(maxAbsValue, std::abs(stress));
        }
    }

    for (const gt::model::BeamElement& beamElement : sceneModel.beamElements()) {
        double axialForce = 0.0;
        if (!tryResultBeamForceById(result, &sceneModel, beamElement.id, &axialForce)) {
            continue;
        }
        double startMy = 0.0;
        double endMy = 0.0;
        double startMz = 0.0;
        double endMz = 0.0;
        if (!tryBeamEndMomentsById(result, beamElement.id, &startMy, &endMy, &startMz, &endMz)) {
            startMy = 0.0;
            endMy = 0.0;
            startMz = 0.0;
            endMz = 0.0;
        }
        double stress = 0.0;
        if (signedBeamMaxStressMpa(beamElement,
                                   axialForce,
                                   startMy,
                                   endMy,
                                   startMz,
                                   endMz,
                                   &stress)) {
            maxAbsValue = std::max(maxAbsValue, std::abs(stress));
        }
    }
    return maxAbsValue;
}

double maxAbsStressForStaticSteps(const gt::analysis::AnalysisTask::StaticResult& result,
                                  const gt::model::GuiModel* referenceModel) {
    if (referenceModel == nullptr) {
        return 0.0;
    }
    double maxAbsValue = 0.0;
    for (const gt::analysis::AnalysisTask::StaticStepResult& step : result.steps) {
        const gt::model::GuiModel* sceneModel =
            !step.previewModel.generalizedNodes().empty() ? &step.previewModel : referenceModel;
        maxAbsValue = std::max(maxAbsValue, maxAbsStressForResult(*sceneModel, step.formFindingResult));
    }
    return maxAbsValue;
}

double maxAbsStressForDrivenSteps(const gt::analysis::DrivenSimulationResult& result,
                                  const gt::model::GuiModel* referenceModel) {
    double maxAbsValue = 0.0;
    for (const gt::analysis::DrivenSimulationStepResult& step : result.steps) {
        const gt::model::GuiModel* sceneModel =
            !step.previewModel.generalizedNodes().empty()
                ? &step.previewModel
                : (!result.baseModel.generalizedNodes().empty() ? &result.baseModel : referenceModel);
        if (sceneModel == nullptr) {
            continue;
        }
        maxAbsValue = std::max(maxAbsValue, maxAbsStressForResult(*sceneModel, step.formFindingResult));
    }
    return maxAbsValue;
}

const gt::model::Subnode* matchingReferenceSubnode(const gt::model::GuiModel* referenceModel,
                                                   int nodeId,
                                                   int subnodeId,
                                                   std::size_t fallbackSubnodeIndex) {
    if (referenceModel == nullptr) {
        return nullptr;
    }
    const gt::model::Subnode* refSubnode = referenceModel->findSubnode(subnodeId);
    if (refSubnode != nullptr) {
        return refSubnode;
    }
    const gt::model::GeneralizedNode* refNode = referenceModel->findGeneralizedNode(nodeId);
    if (refNode == nullptr || fallbackSubnodeIndex >= refNode->subnodes.size()) {
        return nullptr;
    }
    return &refNode->subnodes[fallbackSubnodeIndex];
}

double maxDisplacementBetweenModels(const gt::model::GuiModel& deformedModel,
                                    const gt::model::GuiModel* referenceModel) {
    if (referenceModel == nullptr) {
        return 0.0;
    }
    const ReferenceSubnodeLookup referenceLookup(referenceModel);
    double maxValue = 0.0;
    for (const auto& node : deformedModel.generalizedNodes()) {
        for (std::size_t idx = 0; idx < node.subnodes.size(); ++idx) {
            const auto& subnode = node.subnodes[idx];
            const gt::model::Subnode* refSubnode =
                referenceLookup.find(node.id, subnode.id, idx);
            if (refSubnode == nullptr) {
                continue;
            }
            const double value =
                (subnode.preciseLocalCoord - refSubnode->preciseLocalCoord).norm();
            if (!std::isfinite(value)) {
                continue;
            }
            maxValue = std::max(maxValue, value);
        }
    }
    return maxValue;
}

double maxDisplacementForResultFrame(const gt::analysis::FormFindingResult& result,
                                     const gt::model::GuiModel* referenceModel) {
    if (referenceModel == nullptr) {
        return 0.0;
    }
    double maxValue = 0.0;
    for (const auto& entry : result.solvedSubnodeCoords) {
        const gt::model::Subnode* refSubnode = referenceModel->findSubnode(entry.first);
        if (refSubnode == nullptr) {
            continue;
        }
        const double value = (entry.second - refSubnode->preciseLocalCoord).norm();
        if (std::isfinite(value)) {
            maxValue = std::max(maxValue, value);
        }
    }
    return maxValue;
}

double maxDisplacementForDrivenSteps(const gt::analysis::DrivenSimulationResult& result,
                                     const gt::model::GuiModel* referenceModel) {
    double maxValue = 0.0;
    for (const auto& step : result.steps) {
        maxValue = std::max(maxValue,
                            maxDisplacementForResultFrame(step.formFindingResult, referenceModel));
    }
    return maxValue;
}

double maxDisplacementForStaticSteps(const gt::analysis::AnalysisTask::StaticResult& result,
                                     const gt::model::GuiModel* referenceModel) {
    double maxValue = 0.0;
    for (const auto& step : result.steps) {
        maxValue = std::max(maxValue,
                            maxDisplacementForResultFrame(step.formFindingResult, referenceModel));
    }
    return maxValue;
}

QString listNumber(double value) {
    return std::isfinite(value) ? QString::number(value, 'g', 10) : QStringLiteral("nan");
}

QString listPoint(const QVector3D& point) {
    return QStringLiteral("%1\t%2\t%3")
        .arg(listNumber(point.x()),
             listNumber(point.y()),
             listNumber(point.z()));
}

QString listSubnodeIds(const std::vector<int>& ids) {
    QStringList parts;
    parts.reserve(static_cast<qsizetype>(ids.size()));
    for (int id : ids) {
        parts << QString::number(id);
    }
    return parts.join(QStringLiteral(","));
}

QString elementTypeText(const gt::model::Element& element) {
    return element.analysisType == 0 ? QStringLiteral("type0") : QStringLiteral("type1");
}

double elementMeasureForList(const gt::model::GuiModel& model, const gt::model::Element& element) {
    if (gt::model::isMembraneElement(element)) {
        return model.membraneAreaPrecise(element.subnodeIds);
    }
    return model.sequenceLengthPrecise(element.subnodeIds);
}

QString elementMeasureHeader(const gt::model::Element& element) {
    return gt::model::isMembraneElement(element) ? QStringLiteral("Area") : QStringLiteral("Length");
}

const gt::model::Subnode* matchingReferenceSubnodeForList(const gt::model::GuiModel* referenceModel,
                                                          const gt::model::GeneralizedNode& node,
                                                          std::size_t subnodeIndex) {
    if (referenceModel == nullptr || subnodeIndex >= node.subnodes.size()) {
        return nullptr;
    }
    const gt::model::Subnode& subnode = node.subnodes[subnodeIndex];
    const gt::model::Subnode* referenceSubnode = referenceModel->findSubnode(subnode.id);
    if (referenceSubnode != nullptr) {
        return referenceSubnode;
    }
    const gt::model::GeneralizedNode* referenceNode = referenceModel->findGeneralizedNode(node.id);
    if (referenceNode == nullptr || subnodeIndex >= referenceNode->subnodes.size()) {
        return nullptr;
    }
    return &referenceNode->subnodes[subnodeIndex];
}

bool scaleModelLoads(gt::model::GuiModel& model, double scaleFactor) {
    const auto loads = model.loads();
    for (const auto& load : loads) {
        const QVector3D force(static_cast<float>(load.preciseForce(0) * scaleFactor),
                              static_cast<float>(load.preciseForce(1) * scaleFactor),
                              static_cast<float>(load.preciseForce(2) * scaleFactor));
        if (!model.updateLoad(load.id, load.targetSubnodeId, load.groupId, force)) {
            return false;
        }
    }
    return true;
}

bool applyStaticLoadStepping(gt::model::GuiModel& model,
                             double scaleFactor,
                             const std::vector<int>& activeLoadGroupIds,
                             const std::vector<int>& steppedLoadGroupIds) {
    const QSet<int> activeGroupSet =
        QSet<int>(activeLoadGroupIds.begin(), activeLoadGroupIds.end());
    for (int groupId : steppedLoadGroupIds) {
        if (groupId <= 0 || !activeGroupSet.contains(groupId)) {
            continue;
        }
        model.scaleLoadGroupForPreview(groupId, scaleFactor);
    }
    return true;
}

QVector3D subnodeCenter(const gt::model::GuiModel& guiModel, int subnodeId) {
    const gt::model::Subnode* subnode = guiModel.findSubnode(subnodeId);
    return subnode != nullptr ? subnode->localCoord : QVector3D(0.0f, 0.0f, 0.0f);
}

QVector3D elementCenter(const gt::model::GuiModel& guiModel, int elementId) {
    const gt::model::Element* element = guiModel.findElement(elementId);
    if (element == nullptr) {
        return QVector3D(0.0f, 0.0f, 0.0f);
    }

    QVector3D center(0.0f, 0.0f, 0.0f);
    int count = 0;
    for (int subnodeId : element->subnodeIds) {
        const gt::model::Subnode* subnode = guiModel.findSubnode(subnodeId);
        if (subnode == nullptr) {
            continue;
        }
        center += subnode->localCoord;
        ++count;
    }
    if (count <= 0) {
        return QVector3D(0.0f, 0.0f, 0.0f);
    }
    return center / static_cast<float>(count);
}


namespace {

constexpr int kTaskItemKindRole = Qt::UserRole + 1;
constexpr int kTaskIdRole = Qt::UserRole + 2;
constexpr int kTaskPreviewKindRole = Qt::UserRole + 3;

void applyTaskSectionAppearance(QTreeWidgetItem* item, bool emphasize = false) {
    if (item == nullptr) {
        return;
    }
    item->setForeground(0, QBrush(emphasize ? QColor(QStringLiteral("#294252"))
                                            : QColor(QStringLiteral("#3a5160"))));
    QFont font = item->font(0);
    font.setFamily(QStringLiteral("Microsoft YaHei"));
    font.setPointSizeF(10.0 * gt::ui::UiScale::instance().fontScale());
    font.setBold(false);
    item->setFont(0, font);
}

} // namespace

QTreeWidgetItem* addAnalysisPreviewItem(QTreeWidgetItem* parent,
                                        int taskId,
                                        const QString& label,
                                        const QString& previewKind,
                                        bool emphasize) {
    auto* item = new QTreeWidgetItem(parent, {label});
    item->setData(0, kTaskItemKindRole, QStringLiteral("analysis_preview"));
    item->setData(0, kTaskIdRole, taskId);
    item->setData(0, kTaskPreviewKindRole, previewKind);
    applyTaskSectionAppearance(item, emphasize);
    return item;
}

QTreeWidgetItem* addAnalysisResultGroupItem(QTreeWidgetItem* parent,
                                           int taskId,
                                           const QString& label,
                                           const QString& previewKind) {
    auto* item = new QTreeWidgetItem(parent, {label});
    item->setData(0, kTaskItemKindRole, QStringLiteral("analysis_result_group"));
    item->setData(0, kTaskIdRole, taskId);
    if (!previewKind.isEmpty()) {
        item->setData(0, kTaskPreviewKindRole, previewKind);
    }
    applyTaskSectionAppearance(item, true);
    return item;
}

void addDisplacementPreviewItems(QTreeWidgetItem* parent,
                                 int taskId,
                                 const QString& basePreviewKind) {
    QTreeWidgetItem* root = addAnalysisPreviewItem(parent,
                                                   taskId,
                                                   QStringLiteral("位移"),
                                                   basePreviewKind + QStringLiteral(":total"));
    addAnalysisPreviewItem(root, taskId, QStringLiteral("总位移"), basePreviewKind + QStringLiteral(":total"));
    addAnalysisPreviewItem(root, taskId, QStringLiteral("X"), basePreviewKind + QStringLiteral(":x"));
    addAnalysisPreviewItem(root, taskId, QStringLiteral("Y"), basePreviewKind + QStringLiteral(":y"));
    addAnalysisPreviewItem(root, taskId, QStringLiteral("Z"), basePreviewKind + QStringLiteral(":z"));
}

void addForcePreviewItems(QTreeWidgetItem* parent,
                          int taskId,
                          const QString& basePreviewKind,
                          bool hasBeamElements) {
    QTreeWidgetItem* root = addAnalysisPreviewItem(parent,
                                                   taskId,
                                                   QStringLiteral("内力"),
                                                   basePreviewKind + QStringLiteral(":axial"));
    addAnalysisPreviewItem(root, taskId, QStringLiteral("轴力"), basePreviewKind + QStringLiteral(":axial"));
    addAnalysisPreviewItem(root, taskId, QStringLiteral("应力"), basePreviewKind + QStringLiteral(":stress"));
    if (hasBeamElements) {
        auto* momentRoot = addAnalysisResultGroupItem(root, taskId, QStringLiteral("梁端弯矩"));
        addAnalysisPreviewItem(momentRoot, taskId, QStringLiteral("My 弯矩"), basePreviewKind + QStringLiteral(":moment_y"));
        addAnalysisPreviewItem(momentRoot, taskId, QStringLiteral("Mz 弯矩"), basePreviewKind + QStringLiteral(":moment_z"));
    }
}

std::vector<int> constraintEquationCounts(const gt::model::GuiModel& guiModel) {
    std::vector<int> counts;
    counts.reserve(guiModel.constraints().size());
    for (const auto& constraint : guiModel.constraints()) {
        const QString type = constraint.type.trimmed().toLower();
        if (type == QStringLiteral("support")) {
            int supportCount = static_cast<int>(std::count(constraint.fixedTranslations.begin(),
                                                           constraint.fixedTranslations.end(),
                                                           true));
            if (!constraint.subnodeIds.empty()) {
                const int ownerNodeId = guiModel.ownerNodeIdForSubnode(constraint.subnodeIds.front());
                const gt::model::GeneralizedNode* ownerNode = guiModel.findGeneralizedNode(ownerNodeId);
                const bool targetUsesRotationalDofs =
                    ownerNode != nullptr
                    && ownerNode->kind.trimmed().compare(QStringLiteral("Single node"), Qt::CaseInsensitive) == 0
                    && ownerNode->rotationalDofsEnabled;
                if (targetUsesRotationalDofs) {
                    supportCount += static_cast<int>(std::count(constraint.fixedRotations.begin(),
                                                                constraint.fixedRotations.end(),
                                                                true));
                }
            }
            counts.push_back(supportCount);
        } else if (type == QStringLiteral("spherical")) {
            counts.push_back(3);
        } else if (type == QStringLiteral("revolute")) {
            counts.push_back(6);
        } else if (type == QStringLiteral("cylindrical")) {
            counts.push_back(5);
        } else if (type == QStringLiteral("prismatic")) {
            counts.push_back(7);
        } else {
            counts.push_back(0);
        }
    }
    return counts;
}

QVector3D constraintCenter(const gt::model::GuiModel& guiModel, const gt::model::Constraint& constraint) {
    QVector3D center(0.0f, 0.0f, 0.0f);
    int count = 0;
    for (int subnodeId : constraint.subnodeIds) {
        const gt::model::Subnode* subnode = guiModel.findSubnode(subnodeId);
        if (subnode == nullptr) {
            continue;
        }
        center += subnode->localCoord;
        ++count;
    }
    if (count <= 0) {
        return QVector3D(0.0f, 0.0f, 0.0f);
    }
    return center / static_cast<float>(count);
}


gt::math::Vector3 meanVector3(const std::vector<gt::math::Vector3>& coords) {
    if (coords.empty()) {
        return gt::math::Vector3::Zero();
    }
    gt::math::Vector3 mean = gt::math::Vector3::Zero();
    for (const auto& coord : coords) {
        mean += coord;
    }
    return mean / static_cast<double>(coords.size());
}

gt::math::Vector3 axisUnitVector3(const std::vector<gt::math::Vector3>& coords) {
    if (coords.size() < 2) {
        return gt::math::Vector3(1.0, 0.0, 0.0);
    }
    const gt::math::Vector3 axis = coords.back() - coords.front();
    if (axis.squaredNorm() <= 1.0e-12) {
        return gt::math::Vector3(1.0, 0.0, 0.0);
    }
    return axis.normalized();
}

gt::math::Matrix3 bestFitRigidRotation(const std::vector<gt::math::Vector3>& sourceCoords,
                                       const std::vector<gt::math::Vector3>& targetCoords,
                                       const gt::math::Vector3& sourceCenter,
                                       const gt::math::Vector3& targetCenter) {
    gt::math::Matrix3 covariance = gt::math::Matrix3::Zero();
    const std::size_t count = std::min(sourceCoords.size(), targetCoords.size());
    for (std::size_t idx = 0; idx < count; ++idx) {
        covariance += (targetCoords[idx] - targetCenter) * (sourceCoords[idx] - sourceCenter).transpose();
    }

    Eigen::JacobiSVD<gt::math::Matrix3> svd(covariance, Eigen::ComputeFullU | Eigen::ComputeFullV);
    gt::math::Matrix3 rotation = svd.matrixU() * svd.matrixV().transpose();
    if (rotation.determinant() < 0.0) {
        gt::math::Matrix3 U = svd.matrixU();
        U.col(2) *= -1.0;
        rotation = U * svd.matrixV().transpose();
    }
    return rotation;
}

std::vector<gt::math::Vector3> restoreOwnedCoordsFromStabilityMode(
    const gt::analysis::BodyRecord& record,
    const std::unordered_map<int, gt::math::Vector3>& activeCoordsBySubnodeId) {
    std::vector<gt::math::Vector3> coords;
    coords.reserve(record.ownedSubnodeIds.size());

    std::vector<gt::math::Vector3> sourceActiveCoords;
    std::vector<gt::math::Vector3> targetActiveCoords;
    sourceActiveCoords.reserve(record.activeSubnodeIds.size());
    targetActiveCoords.reserve(record.activeSubnodeIds.size());
    for (std::size_t idx = 0; idx < record.activeSubnodeIds.size(); ++idx) {
        const auto targetIt = activeCoordsBySubnodeId.find(record.activeSubnodeIds[idx]);
        if (targetIt == activeCoordsBySubnodeId.end()) {
            continue;
        }
        if (idx < record.initialActiveCoords.size()) {
            sourceActiveCoords.push_back(record.initialActiveCoords[idx]);
            targetActiveCoords.push_back(targetIt->second);
        }
    }

    if (sourceActiveCoords.empty()) {
        return record.initialOwnedCoords;
    }

    if (record.solverType == 3 && sourceActiveCoords.size() >= 3) {
        const gt::math::Vector3 sourceCenter = meanVector3(sourceActiveCoords);
        const gt::math::Vector3 targetCenter = meanVector3(targetActiveCoords);
        const gt::math::Matrix3 rotation =
            bestFitRigidRotation(sourceActiveCoords, targetActiveCoords, sourceCenter, targetCenter);
        for (const auto& coord : record.initialOwnedCoords) {
            coords.push_back(targetCenter + rotation * (coord - sourceCenter));
        }
        return coords;
    }

    if (record.solverType == 2 && sourceActiveCoords.size() >= 2) {
        const gt::math::Vector3 sourceCenter = meanVector3(sourceActiveCoords);
        const gt::math::Vector3 targetCenter = meanVector3(targetActiveCoords);
        const gt::math::Vector3 sourceAxis = axisUnitVector3(sourceActiveCoords);
        const gt::math::Vector3 targetAxis = axisUnitVector3(targetActiveCoords);
        for (const auto& coord : record.initialOwnedCoords) {
            const double scalarCoord = (coord - sourceCenter).dot(sourceAxis);
            coords.push_back(targetCenter + scalarCoord * targetAxis);
        }
        return coords;
    }

    const gt::math::Vector3 sourceCenter = meanVector3(sourceActiveCoords);
    const gt::math::Vector3 targetCenter = meanVector3(targetActiveCoords);
    for (const auto& coord : record.initialOwnedCoords) {
        coords.push_back(coord + (targetCenter - sourceCenter));
    }
    return coords;
}

bool buildStabilityPreviewModel(const gt::model::GuiModel& sourceModel,
                                const gt::math::Matrix& deformedNodeTable,
                                gt::model::GuiModel* previewModelOut) {
    if (previewModelOut == nullptr) {
        return false;
    }

    gt::analysis::SolverTables tables =
        gt::analysis::FormFindingModelBuilder::build(sourceModel, gt::analysis::FormFindingOptions());
    if (deformedNodeTable.rows() <= 0
        || deformedNodeTable.rows() != static_cast<int>(tables.solverNodeToSubnodeId.size())) {
        return false;
    }

    *previewModelOut = sourceModel;
    std::unordered_map<int, gt::math::Vector3> activeCoordsBySubnodeId;
    activeCoordsBySubnodeId.reserve(static_cast<std::size_t>(deformedNodeTable.rows()));
    for (int row = 0; row < deformedNodeTable.rows(); ++row) {
        const int subnodeId = tables.solverNodeToSubnodeId[static_cast<std::size_t>(row)];
        activeCoordsBySubnodeId[subnodeId] = gt::math::Vector3(deformedNodeTable(row, 1),
                                                               deformedNodeTable(row, 2),
                                                               deformedNodeTable(row, 3));
    }

    std::unordered_map<int, gt::math::Vector3> restoredCoordsBySubnodeId;
    std::size_t restoredCoordCapacity = 0;
    for (const auto& record : tables.bodyRecords) {
        restoredCoordCapacity += record.ownedSubnodeIds.size();
    }
    restoredCoordsBySubnodeId.reserve(restoredCoordCapacity);

    for (const auto& record : tables.bodyRecords) {
        if (record.nodeId <= 0 || record.ownedSubnodeIds.empty()) {
            continue;
        }
        bool hasActiveTarget = false;
        for (int subnodeId : record.activeSubnodeIds) {
            if (activeCoordsBySubnodeId.contains(subnodeId)) {
                hasActiveTarget = true;
                break;
            }
        }
        if (!hasActiveTarget) {
            continue;
        }

        const std::vector<gt::math::Vector3> coords =
            restoreOwnedCoordsFromStabilityMode(record, activeCoordsBySubnodeId);
        if (coords.size() == record.ownedSubnodeIds.size()) {
            for (std::size_t idx = 0; idx < coords.size(); ++idx) {
                restoredCoordsBySubnodeId[record.ownedSubnodeIds[idx]] = coords[idx];
            }
        }
    }

    return previewModelOut->applySolvedSubnodeCoords(restoredCoordsBySubnodeId);
}

} // namespace gt::mainwindow_post
