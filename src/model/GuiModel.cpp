#include "model/AxialSpring.h"
#include "model/GuiModel.h"
#include "model/SolvedContactGeometry.h"
#include "model/LineElementLength.h"

#include "analysis/BeamBending.h"
#include "analysis/BeamDistributedLoad.h"
#include "analysis/MembraneMaterial.h"

#include "math/LinearAlgebra.h"
#include "model/GeneralizedNodeMeshBuilder.h"

#include <Eigen/SVD>
#include <Eigen/Eigenvalues>
#include <QSet>
#include <QJsonArray>
#include <QStringList>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <iterator>
#include <map>
#include <numbers>
#include <set>
#include <unordered_map>
#include <unordered_set>
#include <utility>

namespace {

constexpr double kEpsilon = 1.0e-8;
constexpr double kDefaultLineElasticModulus = 2.06e11;
constexpr double kDefaultMembraneElasticModulus = 1.0e9;
constexpr double kDefaultMembranePoissonRatio = 0.3;

void setError(QString* errorMessage, const QString& message);

bool materialValueChanged(double currentValue, double nextValue) {
    if (!std::isfinite(currentValue) || !std::isfinite(nextValue)) {
        return currentValue != nextValue;
    }
    const double scale = std::max({1.0, std::abs(currentValue), std::abs(nextValue)});
    return std::abs(currentValue - nextValue) > scale * 1.0e-9;
}

void clearLineSection(gt::model::Element& element) {
    element.sectionLibraryKind.clear();
    element.sectionName.clear();
    element.sectionParameters = gt::model::retainPulleyParameters(element.sectionParameters, {});
}

void clearBeamSection(gt::model::BeamElement& beamElement) {
    beamElement.sectionLibraryKind.clear();
    beamElement.sectionName.clear();
    beamElement.sectionParameters = QJsonObject();
}

QString normalizedMembraneMaterialModel(const QString& model) {
    return model.trimmed().compare(QStringLiteral("orthotropic"), Qt::CaseInsensitive) == 0
               ? QStringLiteral("orthotropic")
               : QStringLiteral("isotropic");
}

double defaultMembraneShearModulus(double elasticModulus, double poissonRatio) {
    const double E = elasticModulus > 0.0 && std::isfinite(elasticModulus)
                         ? elasticModulus
                         : kDefaultMembraneElasticModulus;
    const double nu = std::clamp(std::isfinite(poissonRatio) ? poissonRatio : kDefaultMembranePoissonRatio,
                                 -0.49,
                                 0.49);
    return E / (2.0 * (1.0 + nu));
}
constexpr double kSupportSnapTolerance = 1.0e-6;

QVector3D toQVector3D(const gt::math::Vector3& value) {
    return QVector3D(static_cast<float>(value(0)),
                     static_cast<float>(value(1)),
                     static_cast<float>(value(2)));
}

gt::math::Vector3 toVector3(const QVector3D& value) {
    return gt::math::Vector3(static_cast<double>(value.x()),
                             static_cast<double>(value.y()),
                             static_cast<double>(value.z()));
}

std::vector<QVector3D> toQVector3DList(const std::vector<gt::math::Vector3>& values) {
    std::vector<QVector3D> result;
    result.reserve(values.size());
    for (const auto& value : values) {
        result.push_back(toQVector3D(value));
    }
    return result;
}

std::vector<gt::math::Vector3> toVector3List(const std::vector<QVector3D>& values) {
    std::vector<gt::math::Vector3> result;
    result.reserve(values.size());
    for (const auto& value : values) {
        result.push_back(toVector3(value));
    }
    return result;
}

bool isStlNode(const gt::model::GeneralizedNode& node) {
    return node.kind.compare(QStringLiteral("STL"), Qt::CaseInsensitive) == 0;
}

bool isPrimitiveRigidBodyNode(const gt::model::GeneralizedNode& node) {
    const QString kind = node.kind.trimmed();
    return kind == QStringLiteral("Ring")
           || kind == QStringLiteral("Triangle Plate")
           || kind == QStringLiteral("Cuboid")
           || kind == QStringLiteral("Prism")
           || kind == QStringLiteral("Frustum")
           || kind == QStringLiteral("Pyramid")
           || kind == QStringLiteral("Cylinder")
           || kind == QStringLiteral("Cone")
           || kind == QStringLiteral("Sphere");
}

bool hasExternalRigidMesh(const gt::model::GeneralizedNode& node) {
    return !isPrimitiveRigidBodyNode(node)
           && !node.meshVertices.empty()
           && !node.meshFaces.empty();
}

bool isSupportedTemperatureLineElement(const gt::model::Element* element) {
    return element != nullptr
           && gt::model::isLineElement(*element)
           && element->analysisType == 1;
}

struct InflationTriangleAdjacency {
    std::size_t neighborIndex = 0;
    int currentDirection = 1;
    int neighborDirection = 1;
};

bool inflationBoundaryNodeIsFixed(const gt::model::GuiModel& model, int subnodeId) {
    std::array<bool, 3> fixed = {false, false, false};
    for (const gt::model::Constraint& constraint : model.constraints()) {
        if (constraint.type.trimmed().compare(QStringLiteral("Support"), Qt::CaseInsensitive) != 0
            || std::find(constraint.subnodeIds.begin(), constraint.subnodeIds.end(), subnodeId)
                   == constraint.subnodeIds.end()) {
            continue;
        }
        for (int idx = 0; idx < 3; ++idx) {
            fixed[static_cast<std::size_t>(idx)] =
                fixed[static_cast<std::size_t>(idx)] || constraint.fixedTranslations[static_cast<std::size_t>(idx)];
        }
    }
    return fixed[0] && fixed[1] && fixed[2];
}

bool inflationCavityVolumeFromModel(const gt::model::GuiModel& model,
                                    const std::vector<int>& membraneElementIds,
                                    gt::model::InflationClosureMode closureMode,
                                    double* volumeOut,
                                    QString* errorMessage) {
    if (volumeOut == nullptr) {
        return false;
    }
    *volumeOut = 0.0;

    std::vector<std::array<int, 3>> triangles;
    triangles.reserve(membraneElementIds.size());
    std::unordered_set<int> seenElements;
    for (int elementId : membraneElementIds) {
        if (elementId <= 0 || !seenElements.insert(elementId).second) {
            continue;
        }
        const gt::model::Element* element = model.findElement(elementId);
        if (element == nullptr || !gt::model::isMembraneElement(*element) || element->analysisType != 1
            || element->subnodeIds.size() != 3) {
            continue;
        }
        triangles.push_back({element->subnodeIds[0], element->subnodeIds[1], element->subnodeIds[2]});
    }
    if (triangles.empty()) {
        setError(errorMessage, QStringLiteral("充气荷载至少需要一个 type1 三角膜单元。"));
        return false;
    }

    struct EdgeMembership {
        std::size_t triangleIndex = 0;
        int direction = 1;
    };
    std::map<std::pair<int, int>, std::vector<EdgeMembership>> edgeMemberships;
    for (std::size_t triangleIndex = 0; triangleIndex < triangles.size(); ++triangleIndex) {
        const auto& triangle = triangles[triangleIndex];
        for (int idx = 0; idx < 3; ++idx) {
            const int a = triangle[static_cast<std::size_t>(idx)];
            const int b = triangle[static_cast<std::size_t>((idx + 1) % 3)];
            if (a <= 0 || b <= 0 || a == b || model.findSubnode(a) == nullptr || model.findSubnode(b) == nullptr) {
                setError(errorMessage, QStringLiteral("充气荷载目标中存在无效膜三角形。"));
                return false;
            }
            edgeMemberships[std::minmax(a, b)].push_back({triangleIndex, a <= b ? 1 : -1});
        }
    }

    std::vector<std::vector<InflationTriangleAdjacency>> adjacency(triangles.size());
    for (const auto& [edge, memberships] : edgeMemberships) {
        if (memberships.size() > 2) {
            setError(errorMessage, QStringLiteral("充气荷载目标存在非流形边：一条边连接了两个以上膜三角形。"));
            return false;
        }
        if (memberships.size() == 2) {
            const EdgeMembership& a = memberships[0];
            const EdgeMembership& b = memberships[1];
            adjacency[a.triangleIndex].push_back({b.triangleIndex, a.direction, b.direction});
            adjacency[b.triangleIndex].push_back({a.triangleIndex, b.direction, a.direction});
        }
    }

    std::vector<int> orientation(triangles.size(), 0);
    std::vector<std::size_t> stack;
    int connectedComponents = 0;
    for (std::size_t seed = 0; seed < orientation.size(); ++seed) {
        if (orientation[seed] != 0) {
            continue;
        }
        ++connectedComponents;
        orientation[seed] = 1;
        stack.push_back(seed);
        while (!stack.empty()) {
            const std::size_t current = stack.back();
            stack.pop_back();
            for (const InflationTriangleAdjacency& neighbor : adjacency[current]) {
                const int requiredOrientation =
                    -orientation[current] * neighbor.currentDirection * neighbor.neighborDirection;
                if (orientation[neighbor.neighborIndex] == 0) {
                    orientation[neighbor.neighborIndex] = requiredOrientation;
                    stack.push_back(neighbor.neighborIndex);
                } else if (orientation[neighbor.neighborIndex] != requiredOrientation) {
                    setError(errorMessage, QStringLiteral("充气荷载目标膜面无法统一三角形朝向。"));
                    return false;
                }
            }
        }
    }
    if (connectedComponents != 1) {
        setError(errorMessage, QStringLiteral("一个充气荷载只能对应一个公共边连通的气室。"));
        return false;
    }
    for (std::size_t idx = 0; idx < triangles.size(); ++idx) {
        if (orientation[idx] < 0) {
            std::swap(triangles[idx][1], triangles[idx][2]);
        }
    }

    std::map<std::pair<int, int>, std::vector<std::array<int, 2>>> boundaryEdges;
    for (const auto& triangle : triangles) {
        for (int idx = 0; idx < 3; ++idx) {
            const int a = triangle[static_cast<std::size_t>(idx)];
            const int b = triangle[static_cast<std::size_t>((idx + 1) % 3)];
            boundaryEdges[std::minmax(a, b)].push_back({a, b});
        }
    }
    std::vector<std::array<int, 2>> openEdges;
    for (const auto& [edge, orientedEdges] : boundaryEdges) {
        if (orientedEdges.size() == 1) {
            openEdges.push_back(orientedEdges.front());
        } else if (orientedEdges.size() != 2) {
            setError(errorMessage, QStringLiteral("充气荷载目标存在无效边界。"));
            return false;
        }
    }

    std::vector<std::array<int, 3>> capTriangles;
    if (!openEdges.empty()) {
        if (closureMode != gt::model::InflationClosureMode::AutoPlanarCap) {
            setError(errorMessage, QStringLiteral("目标膜面不是闭合膜壳，请选择“自动平面封底”。"));
            return false;
        }
        std::unordered_map<int, int> nextByNode;
        std::unordered_map<int, int> incomingCount;
        for (const auto& edge : openEdges) {
            if (!nextByNode.emplace(edge[0], edge[1]).second) {
                setError(errorMessage, QStringLiteral("开放膜片边界不是单一闭合环。"));
                return false;
            }
            ++incomingCount[edge[1]];
        }
        for (const auto& [nodeId, nextNode] : nextByNode) {
            if (incomingCount[nodeId] != 1) {
                setError(errorMessage, QStringLiteral("开放膜片边界不是单一闭合环。"));
                return false;
            }
        }
        std::vector<int> loop;
        const int start = openEdges.front()[0];
        int current = start;
        std::unordered_set<int> visited;
        while (current > 0 && visited.insert(current).second) {
            loop.push_back(current);
            const auto nextIt = nextByNode.find(current);
            if (nextIt == nextByNode.end()) {
                break;
            }
            current = nextIt->second;
            if (current == start) {
                break;
            }
        }
        if (loop.size() < 3 || current != start || loop.size() != nextByNode.size()) {
            setError(errorMessage, QStringLiteral("开放膜片只能有一个边界环。"));
            return false;
        }

        std::vector<gt::math::Vector3> loopCoords;
        loopCoords.reserve(loop.size());
        for (int subnodeId : loop) {
            const gt::model::Subnode* subnode = model.findSubnode(subnodeId);
            if (subnode == nullptr) {
                setError(errorMessage, QStringLiteral("开放膜片边界包含无效节点。"));
                return false;
            }
            if (!inflationBoundaryNodeIsFixed(model, subnodeId)) {
                setError(errorMessage, QStringLiteral("自动平面封底要求边界节点的三个平动自由度均已约束。"));
                return false;
            }
            loopCoords.push_back(subnode->preciseLocalCoord);
        }
        const gt::math::Vector3 origin = loopCoords.front();
        gt::math::Vector3 normal = gt::math::Vector3::Zero();
        for (std::size_t idx = 1; idx + 1 < loopCoords.size(); ++idx) {
            normal += (loopCoords[idx] - origin).cross(loopCoords[idx + 1] - origin);
        }
        const double normalNorm = normal.norm();
        if (!(normalNorm > 1.0e-12)) {
            setError(errorMessage, QStringLiteral("自动封底边界退化，无法确定封底平面。"));
            return false;
        }
        normal /= normalNorm;
        double maxDistance = 0.0;
        double radius = 0.0;
        for (const gt::math::Vector3& coord : loopCoords) {
            maxDistance = std::max(maxDistance, std::abs((coord - origin).dot(normal)));
            radius = std::max(radius, (coord - origin).norm());
        }
        const double tolerance = std::max(1.0e-8, radius * 1.0e-4);
        if (maxDistance > tolerance) {
            setError(errorMessage, QStringLiteral("自动平面封底要求边界节点近似共面。"));
            return false;
        }
        for (std::size_t idx = 1; idx + 1 < loop.size(); ++idx) {
            capTriangles.push_back({loop[0], loop[idx + 1], loop[idx]});
        }
    }

    double volume = 0.0;
    auto accumulateTriangle = [&](const std::array<int, 3>& triangle) {
        const gt::model::Subnode* a = model.findSubnode(triangle[0]);
        const gt::model::Subnode* b = model.findSubnode(triangle[1]);
        const gt::model::Subnode* c = model.findSubnode(triangle[2]);
        if (a != nullptr && b != nullptr && c != nullptr) {
            volume += a->preciseLocalCoord.dot(b->preciseLocalCoord.cross(c->preciseLocalCoord)) / 6.0;
        }
    };
    for (const auto& triangle : triangles) {
        accumulateTriangle(triangle);
    }
    for (const auto& triangle : capTriangles) {
        accumulateTriangle(triangle);
    }
    *volumeOut = std::abs(volume);
    return true;
}

bool isExternalMeshSelectedSubnode(const gt::model::GeneralizedNode& node, std::size_t subnodeIndex) {
    return hasExternalRigidMesh(node)
           && subnodeIndex < node.selectedAnchorMask.size()
           && node.selectedAnchorMask[subnodeIndex];
}

void syncExternalMeshAnchorState(gt::model::GeneralizedNode& node, bool defaultSelectedForNewAnchors = false) {
    if (!hasExternalRigidMesh(node)) {
        return;
    }

    const std::vector<bool> oldMask = node.selectedAnchorMask;
    node.candidatePoints.clear();
    node.candidatePoints.reserve(node.subnodes.size());
    for (const auto& subnode : node.subnodes) {
        node.candidatePoints.push_back(subnode.localCoord);
    }

    node.selectedAnchorMask.assign(node.subnodes.size(), defaultSelectedForNewAnchors);
    for (std::size_t idx = 0; idx < node.selectedAnchorMask.size() && idx < oldMask.size(); ++idx) {
        node.selectedAnchorMask[idx] = oldMask[idx];
    }
}

QVector3D safeNormalized(const QVector3D& input, const QVector3D& fallback) {
    if (input.lengthSquared() <= static_cast<float>(kEpsilon)) {
        return fallback.normalized();
    }
    return input.normalized();
}

QVector3D rotatePointAboutAxis(const QVector3D& point,
                               const QVector3D& center,
                               const QVector3D& axis,
                               double angleRad) {
    const QVector3D unitAxis = safeNormalized(axis, QVector3D(0.0f, 0.0f, 1.0f));
    const QVector3D relative = point - center;
    const float cosValue = static_cast<float>(std::cos(angleRad));
    const float sinValue = static_cast<float>(std::sin(angleRad));
    return center
           + relative * cosValue
           + QVector3D::crossProduct(unitAxis, relative) * sinValue
           + unitAxis * QVector3D::dotProduct(unitAxis, relative) * (1.0f - cosValue);
}

void buildOrthonormalFrame(const QVector3D& axis, QVector3D& tangent, QVector3D& bitangent) {
    const QVector3D unitAxis = safeNormalized(axis, QVector3D(0.0f, 0.0f, 1.0f));
    const QVector3D referenceAxis =
        (std::abs(QVector3D::dotProduct(unitAxis, QVector3D(0.0f, 0.0f, 1.0f))) > 0.9f)
            ? QVector3D(1.0f, 0.0f, 0.0f)
            : QVector3D(0.0f, 0.0f, 1.0f);
    tangent = QVector3D::crossProduct(unitAxis, referenceAxis).normalized();
    bitangent = QVector3D::crossProduct(unitAxis, tangent).normalized();
}

QString stlSubnodeName(int index) {
    return QStringLiteral("A%1").arg(index + 1);
}

std::vector<bool> normalizeStlSelectionMask(const std::vector<QVector3D>& candidatePoints,
                                            const std::vector<bool>& selectedAnchorMask,
                                            const std::vector<QVector3D>& anchorPoints) {
    if (candidatePoints.empty()) {
        return std::vector<bool>(anchorPoints.size(), true);
    }

    std::vector<bool> mask(candidatePoints.size(), false);
    for (std::size_t idx = 0; idx < candidatePoints.size() && idx < selectedAnchorMask.size(); ++idx) {
        mask[idx] = selectedAnchorMask[idx];
    }

    const bool hasSelected = std::any_of(mask.begin(), mask.end(), [](bool value) { return value; });
    if (hasSelected || anchorPoints.empty()) {
        return mask;
    }

    constexpr float matchTol = 1.0e-5f;
    for (const QVector3D& anchorPoint : anchorPoints) {
        for (std::size_t idx = 0; idx < candidatePoints.size(); ++idx) {
            if ((candidatePoints[idx] - anchorPoint).length() <= matchTol) {
                mask[idx] = true;
                break;
            }
        }
    }
    return mask;
}

void translatePointList(std::vector<QVector3D>& points, const QVector3D& delta) {
    for (QVector3D& point : points) {
        point += delta;
    }
}

void rotatePointList(std::vector<QVector3D>& points,
                     const QVector3D& center,
                     const QVector3D& axis,
                     double angleRad) {
    for (QVector3D& point : points) {
        point = rotatePointAboutAxis(point, center, axis, angleRad);
    }
}

void scalePointList(std::vector<QVector3D>& points,
                    const QVector3D& center,
                    const QString& directionName,
                    double scaleFactor) {
    const QString direction = directionName.trimmed().toLower();
    for (QVector3D& point : points) {
        QVector3D relative = point - center;
        if (direction == QStringLiteral("x")) {
            relative.setX(relative.x() * static_cast<float>(scaleFactor));
        } else if (direction == QStringLiteral("y")) {
            relative.setY(relative.y() * static_cast<float>(scaleFactor));
        } else if (direction == QStringLiteral("z")) {
            relative.setZ(relative.z() * static_cast<float>(scaleFactor));
        } else {
            relative *= static_cast<float>(scaleFactor);
        }
        point = center + relative;
    }
}

gt::math::Matrix3 skewMatrix(const QVector3D& axis) {
    gt::math::Matrix3 skew;
    skew << 0.0, -axis.z(), axis.y(),
            axis.z(), 0.0, -axis.x(),
            -axis.y(), axis.x(), 0.0;
    return skew;
}

bool pointSetIsCollinear(const std::vector<QVector3D>& points) {
    if (points.size() <= 2) {
        return true;
    }

    const QVector3D origin = points.front();
    QVector3D axis(0.0f, 0.0f, 0.0f);
    for (std::size_t idx = 1; idx < points.size(); ++idx) {
        axis = points[idx] - origin;
        if (axis.lengthSquared() > static_cast<float>(kEpsilon)) {
            break;
        }
    }
    if (axis.lengthSquared() <= static_cast<float>(kEpsilon)) {
        return true;
    }

    const QVector3D unitAxis = axis.normalized();
    for (const QVector3D& point : points) {
        const QVector3D offset = point - origin;
        if (QVector3D::crossProduct(unitAxis, offset).lengthSquared() > 1.0e-8f) {
            return false;
        }
    }
    return true;
}

bool nearlyEqual(double a, double b, double relTol = 1.0e-8, double absTol = 1.0e-10) {
    const double scale = std::max({1.0, std::abs(a), std::abs(b)});
    return std::abs(a - b) <= std::max(absTol, relTol * scale);
}

void normalizeLineElementMaterial(gt::model::Element& element) {
    if (gt::model::isAxialSpring(element)) return;
    if (!gt::model::isLineElement(element)) {
        return;
    }
    element.sectionLibraryKind = element.sectionLibraryKind.trimmed().toLower();
    element.sectionName = element.sectionName.trimmed();

    if (!(element.elasticModulus > 0.0) || !std::isfinite(element.elasticModulus)) {
        element.elasticModulus = kDefaultLineElasticModulus;
    }

    if (!(element.area > 0.0) || !std::isfinite(element.area)) {
        element.area = element.stiffness > 0.0 && std::isfinite(element.stiffness)
                           ? element.stiffness / element.elasticModulus
                           : 0.0;
    }

    if (!std::isfinite(element.density) || element.density < 0.0) {
        element.density = 0.0;
    }
    if (!(element.density > 0.0)
        && element.rhoOverE > 0.0
        && std::isfinite(element.rhoOverE)) {
        element.density = element.rhoOverE * element.elasticModulus;
    }

    element.stiffness = element.elasticModulus * std::max(0.0, element.area);
    element.rhoOverE = element.elasticModulus > 0.0 ? element.density / element.elasticModulus : 0.0;

    const std::size_t expectedWrapAngleCount =
        element.subnodeIds.size() >= 3 ? element.subnodeIds.size() - 2 : 0U;
    if (expectedWrapAngleCount == 0U) {
        element.frictionEnabled = false;
        element.frictionWrapAngles.clear();
        return;
    }

    std::vector<double> normalizedWrapAngles;
    normalizedWrapAngles.reserve(expectedWrapAngleCount);
    for (std::size_t idx = 0; idx < expectedWrapAngleCount; ++idx) {
        double angle = 0.0;
        if (idx < element.frictionWrapAngles.size()
            && std::isfinite(element.frictionWrapAngles[idx])) {
            angle = std::max(0.0, element.frictionWrapAngles[idx]);
        }
        normalizedWrapAngles.push_back(angle);
    }
    element.frictionWrapAngles = std::move(normalizedWrapAngles);
}

void normalizeElementMaterial(gt::model::Element& element) {
    element.family = gt::model::normalizedElementFamily(element.family);
    if (gt::model::isLineElement(element)) {
        normalizeLineElementMaterial(element);
        return;
    }

    if (gt::model::isContactElement(element)) {
        element.sectionLibraryKind.clear();
        element.sectionName.clear();
        element.sectionParameters = QJsonObject();
        if (!std::isfinite(element.stiffness) || element.stiffness < 0.0) {
            element.stiffness = 0.0;
        }
        if (!std::isfinite(element.contactDistance) || element.contactDistance < 0.0) {
            element.contactDistance = 0.0;
        }
        if (!std::isfinite(element.contactActivationDistance)) {
            element.contactActivationDistance = 0.0;
        }
        if (!std::isfinite(element.contactSmoothWidth) || element.contactSmoothWidth < 1.0e-12) {
            element.contactSmoothWidth = 1.0e-12;
        }
        element.contactDampingRatio =
            std::isfinite(element.contactDampingRatio)
                ? std::clamp(element.contactDampingRatio, 0.0, 5.0)
                : 0.0;
        element.contactMode = gt::model::normalizedContactMode(element.contactMode);
        element.area = 0.0;
        element.density = 0.0;
        element.rhoOverE = 0.0;
        element.forceValue = 0.0;
        element.restLength = 0.0;
        return;
    }

    element.sectionLibraryKind.clear();
    element.sectionName.clear();
    element.sectionParameters = QJsonObject();
    if (!std::isfinite(element.stiffness) || element.stiffness < 0.0) {
        element.stiffness = 0.0;
    }
    if (!std::isfinite(element.rhoOverE) || element.rhoOverE < 0.0) {
        element.rhoOverE = 0.0;
    }
    if (!(element.elasticModulus > 0.0) || !std::isfinite(element.elasticModulus)) {
        element.elasticModulus = kDefaultMembraneElasticModulus;
    }
    if (!(element.thickness > 0.0) || !std::isfinite(element.thickness)) {
        element.thickness = element.stiffness > 0.0 ? element.stiffness / element.elasticModulus : 0.0;
    }
    if (!std::isfinite(element.density) || element.density < 0.0) {
        element.density = 0.0;
    }
    if (!(element.density > 0.0)
        && element.rhoOverE > 0.0
        && std::isfinite(element.rhoOverE)) {
        element.density = element.rhoOverE * element.elasticModulus;
    }
    element.stiffness = element.elasticModulus * std::max(0.0, element.thickness);
    element.rhoOverE = element.elasticModulus > 0.0 ? element.density / element.elasticModulus : 0.0;
    element.poissonRatio = std::clamp(std::isfinite(element.poissonRatio)
                                          ? element.poissonRatio
                                          : kDefaultMembranePoissonRatio,
                                      -0.49,
                                      0.49);
    element.membraneMaterialModel = normalizedMembraneMaterialModel(element.membraneMaterialModel);
    if (!(element.membraneE1 > 0.0) || !std::isfinite(element.membraneE1)) {
        element.membraneE1 = element.elasticModulus;
    }
    if (!(element.membraneE2 > 0.0) || !std::isfinite(element.membraneE2)) {
        element.membraneE2 = element.elasticModulus;
    }
    if (!(element.membraneG12 > 0.0) || !std::isfinite(element.membraneG12)) {
        element.membraneG12 = defaultMembraneShearModulus(element.elasticModulus, element.poissonRatio);
    }
    if (!std::isfinite(element.membraneNu12)) {
        element.membraneNu12 = element.poissonRatio;
    }
    element.membraneNu12 = std::clamp(element.membraneNu12, -0.95, 0.95);
    if (!std::isfinite(element.membraneMaterialAngle)) {
        element.membraneMaterialAngle = 0.0;
    }
    if (element.membraneMaterialModel == QStringLiteral("isotropic")) {
        element.membraneE1 = element.elasticModulus;
        element.membraneE2 = element.elasticModulus;
        element.membraneG12 = defaultMembraneShearModulus(element.elasticModulus, element.poissonRatio);
        element.membraneNu12 = element.poissonRatio;
    }
    element.area = 0.0;
}

bool sameLineEquilibriumParameters(const gt::model::Element& before,
                                   const gt::model::Element& after) {
    // Density and rho/E affect mass and weight, but do not change the existing
    // equilibrium unknowns. Compare normalized mechanical values exactly.
    return before.analysisType == after.analysisType
        && gt::model::normalizedLineElementRole(before.role)
               == gt::model::normalizedLineElementRole(after.role)
        && before.subnodeIds == after.subnodeIds
        && before.forceValue == after.forceValue
        && before.stiffness == after.stiffness
        && before.restLength == after.restLength
        && before.elasticModulus == after.elasticModulus
        && before.area == after.area
        && before.frictionEnabled == after.frictionEnabled
        && gt::model::elementPulleyDefaults(before) == gt::model::elementPulleyDefaults(after)
        && before.frictionWrapAngles == after.frictionWrapAngles;
}

bool sameBeamEquilibriumParameters(const gt::model::BeamElement& before,
                                   const gt::model::BeamElement& after) {
    return before.startSubnodeId == after.startSubnodeId
        && before.endSubnodeId == after.endSubnodeId
        && (before.referenceStart.array() == after.referenceStart.array()).all()
        && (before.referenceEnd.array() == after.referenceEnd.array()).all()
        && (before.localYHint.array() == after.localYHint.array()).all()
        && before.elasticModulus == after.elasticModulus
        && before.area == after.area
        && before.inertiaY == after.inertiaY
        && before.inertiaZ == after.inertiaZ
        && before.torsionConstant == after.torsionConstant
        && before.poissonRatio == after.poissonRatio
        && before.formulation == after.formulation
        && gt::analysis::beamShearFactors(before) == gt::analysis::beamShearFactors(after)
        && before.enabled == after.enabled;
}

bool sameMembraneEquilibriumParameters(const gt::model::Element& before,
                                       const gt::model::Element& after) {
    // Compare the values actually stored after normalization. Density and rho/E
    // change external weight loads, not the layout of q/lambda or membrane law;
    // the solver must still evaluate its residual with the updated loads.
    // Keep exact comparisons so even small real stiffness/reference edits clear
    // the guess instead of being mistaken for a density-only update.
    return before.analysisType == after.analysisType
        && before.subnodeIds == after.subnodeIds
        && before.forceValue == after.forceValue
        && before.stiffness == after.stiffness
        && before.restLength == after.restLength
        && before.elasticModulus == after.elasticModulus
        && before.thickness == after.thickness
        && before.poissonRatio == after.poissonRatio
        && before.referenceMetric == after.referenceMetric
        && normalizedMembraneMaterialModel(before.membraneMaterialModel)
               == normalizedMembraneMaterialModel(after.membraneMaterialModel)
        && before.membraneE1 == after.membraneE1
        && before.membraneE2 == after.membraneE2
        && before.membraneG12 == after.membraneG12
        && before.membraneNu12 == after.membraneNu12
        && before.membraneMaterialAngle == after.membraneMaterialAngle;
}

void setError(QString* errorMessage, const QString& message) {
    if (errorMessage != nullptr) {
        *errorMessage = message;
    }
}

bool isOrdinaryCableSegment(const gt::model::Element& element, QString* errorMessage) {
    if (!gt::model::isLineElement(element)) {
        setError(errorMessage, QStringLiteral("只能合并索。"));
        return false;
    }
    if (element.membraneBoundarySegment) {
        setError(errorMessage, QStringLiteral("膜边界索不能合并为连续索。"));
        return false;
    }
    if (!gt::model::isCableRole(element.role)) {
        setError(errorMessage, QStringLiteral("只能合并普通拉索，选择中包含杆或其他线单元。"));
        return false;
    }
    if (element.subnodeIds.size() != 2) {
        setError(errorMessage, QStringLiteral("当前版本只支持把两节点短索合并为连续索。"));
        return false;
    }
    if (element.subnodeIds[0] <= 0 || element.subnodeIds[1] <= 0 || element.subnodeIds[0] == element.subnodeIds[1]) {
        setError(errorMessage, QStringLiteral("选择中存在无效索段。"));
        return false;
    }
    return true;
}

bool cableMergeParametersMatch(const gt::model::Element& reference,
                               const gt::model::Element& candidate,
                               QString* errorMessage) {
    if (reference.analysisType != candidate.analysisType) {
        setError(errorMessage, QStringLiteral("选择索段的分析类型不一致，不能合并。"));
        return false;
    }
    if (gt::model::normalizedLineElementRole(reference.role)
        .compare(gt::model::normalizedLineElementRole(candidate.role), Qt::CaseInsensitive) != 0) {
        setError(errorMessage, QStringLiteral("选择索段的类型不一致，不能合并。"));
        return false;
    }
    if (!nearlyEqual(reference.stiffness, candidate.stiffness)) {
        setError(errorMessage, QStringLiteral("选择索段的刚度不一致，不能合并。"));
        return false;
    }
    if (reference.analysisType == 0 && !nearlyEqual(reference.forceValue, candidate.forceValue)) {
        setError(errorMessage, QStringLiteral("选择索段的初始内力不一致，不能合并。"));
        return false;
    }
    if (!nearlyEqual(reference.rhoOverE, candidate.rhoOverE)) {
        setError(errorMessage, QStringLiteral("选择索段的自重参数不一致，不能合并。"));
        return false;
    }
    return true;
}

QVector3D axisFromPointSet(const std::vector<QVector3D>& points) {
    if (points.size() < 2) {
        return QVector3D(1.0f, 0.0f, 0.0f);
    }
    QVector3D axis = points.back() - points.front();
    if (axis.lengthSquared() <= static_cast<float>(kEpsilon)) {
        return QVector3D(1.0f, 0.0f, 0.0f);
    }
    return axis.normalized();
}

gt::math::Matrix3 rotationBetweenVectors(const QVector3D& sourceVec,
                                         const QVector3D& targetVec) {
    const QVector3D sourceUnit = safeNormalized(sourceVec, QVector3D(1.0f, 0.0f, 0.0f));
    const QVector3D targetUnit = safeNormalized(targetVec, QVector3D(1.0f, 0.0f, 0.0f));
    const QVector3D v = QVector3D::crossProduct(sourceUnit, targetUnit);
    const double c = QVector3D::dotProduct(sourceUnit, targetUnit);
    const double s = static_cast<double>(v.length());

    gt::math::Matrix3 identity = gt::math::Matrix3::Identity();
    if (s <= 1.0e-12) {
        if (c >= 0.0) {
            return identity;
        }
        QVector3D tangent;
        QVector3D bitangent;
        buildOrthonormalFrame(sourceUnit, tangent, bitangent);
        const gt::math::Matrix3 K = skewMatrix(tangent);
        return identity + 2.0 * K * K;
    }

    const QVector3D vUnit = v / static_cast<float>(s);
    const gt::math::Matrix3 K = skewMatrix(vUnit);
    const double angle = std::atan2(s, c);
    return identity + std::sin(angle) * K + (1.0 - std::cos(angle)) * (K * K);
}

bool bestFitRigidTransform(const std::vector<QVector3D>& sourcePoints,
                           const std::vector<QVector3D>& targetPoints,
                           gt::math::Matrix3* rotationOut,
                           QVector3D* translationOut) {
    if (rotationOut == nullptr || translationOut == nullptr) {
        return false;
    }
    if (sourcePoints.size() != targetPoints.size() || sourcePoints.empty()) {
        return false;
    }

    gt::math::Matrix3 rotation = gt::math::Matrix3::Identity();
    QVector3D translation(0.0f, 0.0f, 0.0f);

    if (sourcePoints.size() == 1) {
        translation = targetPoints.front() - sourcePoints.front();
        *rotationOut = rotation;
        *translationOut = translation;
        return true;
    }

    QVector3D sourceCenter(0.0f, 0.0f, 0.0f);
    QVector3D targetCenter(0.0f, 0.0f, 0.0f);
    for (std::size_t idx = 0; idx < sourcePoints.size(); ++idx) {
        sourceCenter += sourcePoints[idx];
        targetCenter += targetPoints[idx];
    }
    sourceCenter /= static_cast<float>(sourcePoints.size());
    targetCenter /= static_cast<float>(targetPoints.size());

    if (sourcePoints.size() == 2 || pointSetIsCollinear(sourcePoints) || pointSetIsCollinear(targetPoints)) {
        rotation = rotationBetweenVectors(axisFromPointSet(sourcePoints), axisFromPointSet(targetPoints));
        const gt::math::Vector3 centered(sourceCenter.x(), sourceCenter.y(), sourceCenter.z());
        const gt::math::Vector3 rotated = rotation * centered;
        translation = targetCenter - QVector3D(static_cast<float>(rotated(0)),
                                               static_cast<float>(rotated(1)),
                                               static_cast<float>(rotated(2)));
        *rotationOut = rotation;
        *translationOut = translation;
        return true;
    }

    gt::math::Matrix covariance = gt::math::Matrix::Zero(3, 3);
    for (std::size_t idx = 0; idx < sourcePoints.size(); ++idx) {
        const gt::math::Vector3 source(sourcePoints[idx].x() - sourceCenter.x(),
                                       sourcePoints[idx].y() - sourceCenter.y(),
                                       sourcePoints[idx].z() - sourceCenter.z());
        const gt::math::Vector3 target(targetPoints[idx].x() - targetCenter.x(),
                                       targetPoints[idx].y() - targetCenter.y(),
                                       targetPoints[idx].z() - targetCenter.z());
        covariance += source * target.transpose();
    }

    const Eigen::JacobiSVD<gt::math::Matrix> svd(covariance, Eigen::ComputeFullU | Eigen::ComputeFullV);
    gt::math::Matrix3 U = svd.matrixU().block<3, 3>(0, 0);
    gt::math::Matrix3 V = svd.matrixV().block<3, 3>(0, 0);
    rotation = V * U.transpose();
    if (rotation.determinant() < 0.0) {
        V.col(2) *= -1.0;
        rotation = V * U.transpose();
    }

    const gt::math::Vector3 centered(sourceCenter.x(), sourceCenter.y(), sourceCenter.z());
    const gt::math::Vector3 rotated = rotation * centered;
    translation = targetCenter - QVector3D(static_cast<float>(rotated(0)),
                                           static_cast<float>(rotated(1)),
                                           static_cast<float>(rotated(2)));

    *rotationOut = rotation;
    *translationOut = translation;
    return true;
}

void transformPointListRigid(std::vector<QVector3D>& points,
                             const gt::math::Matrix3& rotation,
                             const QVector3D& translation) {
    for (QVector3D& point : points) {
        const gt::math::Vector3 value(point.x(), point.y(), point.z());
        const gt::math::Vector3 transformed = rotation * value;
        point = QVector3D(static_cast<float>(transformed(0)),
                          static_cast<float>(transformed(1)),
                          static_cast<float>(transformed(2)))
                + translation;
    }
}

void transformPointListRigid(std::vector<QVector3D>& points,
                             const std::vector<QVector3D>& sourcePoints,
                             const std::vector<QVector3D>& targetPoints) {
    gt::math::Matrix3 rotation;
    QVector3D translation(0.0f, 0.0f, 0.0f);
    if (!bestFitRigidTransform(sourcePoints, targetPoints, &rotation, &translation)) {
        return;
    }

    transformPointListRigid(points, rotation, translation);
}

void addTriangleFace(std::vector<std::array<int, 3>>& faces, int a, int b, int c) {
    faces.push_back({a, b, c});
}

bool mergeNodeMeshes(const std::vector<gt::model::GeneralizedNode>& nodes,
                     std::vector<QVector3D>* meshVertices,
                     std::vector<std::array<int, 3>>* meshFaces,
                     std::vector<int>* meshFaceGroups = nullptr) {
    if (meshVertices == nullptr || meshFaces == nullptr) {
        return false;
    }

    meshVertices->clear();
    meshFaces->clear();
    // 面分组：每个来源各自的分组整体平移，互不重叠；有来源没有分组时整体放弃（显示时按折角判断）。
    std::vector<int> groups;
    bool groupsValid = true;
    int groupOffset = 0;
    bool hasMesh = false;
    for (const gt::model::GeneralizedNode& node : nodes) {
        if (node.meshVertices.empty() || node.meshFaces.empty()) {
            continue;
        }

        const bool nodeGrouped = node.meshFaceGroups.size() == node.meshFaces.size();
        groupsValid = groupsValid && nodeGrouped;
        int nodeGroupCount = 0;
        const int vertexOffset = static_cast<int>(meshVertices->size());
        meshVertices->insert(meshVertices->end(), node.meshVertices.begin(), node.meshVertices.end());
        for (std::size_t faceIndex = 0; faceIndex < node.meshFaces.size(); ++faceIndex) {
            const auto& face = node.meshFaces[faceIndex];
            if (face[0] < 0 || face[1] < 0 || face[2] < 0
                || face[0] >= static_cast<int>(node.meshVertices.size())
                || face[1] >= static_cast<int>(node.meshVertices.size())
                || face[2] >= static_cast<int>(node.meshVertices.size())) {
                continue;
            }
            meshFaces->push_back({
                face[0] + vertexOffset,
                face[1] + vertexOffset,
                face[2] + vertexOffset
            });
            if (groupsValid) {
                const int group = std::max(0, node.meshFaceGroups[faceIndex]);
                groups.push_back(groupOffset + group);
                nodeGroupCount = std::max(nodeGroupCount, group + 1);
            }
        }
        groupOffset += nodeGroupCount;
        hasMesh = true;
    }

    if (!hasMesh || meshVertices->empty() || meshFaces->empty()) {
        meshVertices->clear();
        meshFaces->clear();
        return false;
    }
    if (meshFaceGroups != nullptr) {
        *meshFaceGroups = groupsValid && groups.size() == meshFaces->size() ? std::move(groups) : std::vector<int>{};
    }
    return true;
}

void addPolygonFan(std::vector<std::array<int, 3>>& faces,
                   int centerIndex,
                   const std::vector<int>& ringIndices,
                   bool reverse) {
    if (ringIndices.size() < 3) {
        return;
    }
    for (std::size_t idx = 0; idx < ringIndices.size(); ++idx) {
        const int current = ringIndices[idx];
        const int next = ringIndices[(idx + 1) % ringIndices.size()];
        if (reverse) {
            addTriangleFace(faces, centerIndex, next, current);
        } else {
            addTriangleFace(faces, centerIndex, current, next);
        }
    }
}

void addPolygonTriangulation(std::vector<std::array<int, 3>>& faces,
                             const std::vector<int>& polygonIndices,
                             bool reverse) {
    if (polygonIndices.size() < 3) {
        return;
    }
    const int root = polygonIndices.front();
    for (std::size_t idx = 1; idx + 1 < polygonIndices.size(); ++idx) {
        if (reverse) {
            addTriangleFace(faces, root, polygonIndices[idx + 1], polygonIndices[idx]);
        } else {
            addTriangleFace(faces, root, polygonIndices[idx], polygonIndices[idx + 1]);
        }
    }
}

std::vector<int> sequentialIndices(int start, int count) {
    std::vector<int> indices;
    indices.reserve(static_cast<std::size_t>(std::max(0, count)));
    for (int idx = 0; idx < count; ++idx) {
        indices.push_back(start + idx);
    }
    return indices;
}

std::vector<int> parseSphereLatitudeOrder(const gt::model::GeneralizedNode& node) {
    std::map<int, int> latitudeCounts;
    for (std::size_t idx = 3; idx < node.subnodes.size(); ++idx) {
        const QString name = node.subnodes[idx].name.trimmed();
        if (!name.startsWith(QStringLiteral("L"))) {
            return {};
        }
        const QStringList parts = name.mid(1).split(QLatin1Char('-'));
        if (parts.size() != 2) {
            return {};
        }
        bool latOk = false;
        bool lonOk = false;
        const int latIndex = parts[0].toInt(&latOk);
        parts[1].toInt(&lonOk);
        if (!latOk || !lonOk || latIndex <= 0) {
            return {};
        }
        latitudeCounts[latIndex] += 1;
    }

    if (latitudeCounts.empty()) {
        return {};
    }

    const int ringCount = latitudeCounts.rbegin()->first;
    const int lonCount = latitudeCounts.begin()->second;
    if (ringCount <= 0 || lonCount < 3) {
        return {};
    }

    std::vector<int> counts;
    counts.reserve(static_cast<std::size_t>(ringCount));
    for (int latIndex = 1; latIndex <= ringCount; ++latIndex) {
        const auto it = latitudeCounts.find(latIndex);
        if (it == latitudeCounts.end() || it->second != lonCount) {
            return {};
        }
        counts.push_back(it->second);
    }
    return counts;
}

std::vector<QVector3D> primitiveMeshVerticesFromSubnodes(const gt::model::GeneralizedNode& node) {
    std::vector<QVector3D> vertices;
    if (!isPrimitiveRigidBodyNode(node)) {
        return vertices;
    }

    const auto& subnodes = node.subnodes;
    const QString kind = node.kind.trimmed();
    if (kind == QStringLiteral("Ring")) {
        if (subnodes.size() < 4) {
            return {};
        }
        vertices.reserve(subnodes.size());
        for (const auto& subnode : subnodes) {
            vertices.push_back(subnode.localCoord);
        }
        return vertices;
    }

    if (kind == QStringLiteral("Triangle Plate")) {
        if (subnodes.size() < 3) {
            return {};
        }
        vertices.reserve(3);
        for (int idx = 0; idx < 3; ++idx) {
            vertices.push_back(subnodes[static_cast<std::size_t>(idx)].localCoord);
        }
        return vertices;
    }

    if (kind == QStringLiteral("Cuboid")) {
        if (subnodes.size() < 8) {
            return {};
        }
        vertices.reserve(8);
        for (int idx = 0; idx < 8; ++idx) {
            vertices.push_back(subnodes[static_cast<std::size_t>(idx)].localCoord);
        }
        return vertices;
    }

    if (kind == QStringLiteral("Sphere")) {
        if (subnodes.size() < 6) {
            return {};
        }
        vertices.reserve(subnodes.size() - 1);
        for (std::size_t idx = 1; idx < subnodes.size(); ++idx) {
            vertices.push_back(subnodes[idx].localCoord);
        }
        return vertices;
    }

    if (kind == QStringLiteral("Prism")
        || kind == QStringLiteral("Frustum")
        || kind == QStringLiteral("Pyramid")
        || kind == QStringLiteral("Cylinder")
        || kind == QStringLiteral("Cone")) {
        if (subnodes.size() < 4) {
            return {};
        }
        vertices.reserve(subnodes.size());
        for (const auto& subnode : subnodes) {
            vertices.push_back(subnode.localCoord);
        }
        return vertices;
    }

    return vertices;
}

bool rebuildPrimitiveMesh(gt::model::GeneralizedNode& node) {
    if (!isPrimitiveRigidBodyNode(node)) {
        if (!isStlNode(node) && !hasExternalRigidMesh(node)) {
            node.meshVertices.clear();
            node.meshFaces.clear();
            node.meshFaceGroups.clear();
        }
        return false;
    }

    node.meshVertices = primitiveMeshVerticesFromSubnodes(node);
    node.meshFaces.clear();
    node.meshFaceGroups.clear();
    if (node.meshVertices.empty()) {
        return false;
    }

    const QString kind = node.kind.trimmed();
    if (kind == QStringLiteral("Ring")) {
        addPolygonFan(node.meshFaces, 0, sequentialIndices(1, static_cast<int>(node.meshVertices.size()) - 1), false);
        return !node.meshFaces.empty();
    }

    if (kind == QStringLiteral("Triangle Plate")) {
        addTriangleFace(node.meshFaces, 0, 1, 2);
        return true;
    }

    if (kind == QStringLiteral("Cuboid")) {
        node.meshFaces = {
            {0, 1, 2}, {0, 2, 3},
            {4, 6, 5}, {4, 7, 6},
            {0, 4, 5}, {0, 5, 1},
            {1, 5, 6}, {1, 6, 2},
            {2, 6, 7}, {2, 7, 3},
            {3, 7, 4}, {3, 4, 0}
        };
        return true;
    }

    if (kind == QStringLiteral("Prism") || kind == QStringLiteral("Frustum")) {
        const int vertexCount = static_cast<int>(node.meshVertices.size());
        if (vertexCount < 6 || vertexCount % 2 != 0) {
            node.meshVertices.clear();
            return false;
        }
        const int sideCount = vertexCount / 2;
        const std::vector<int> bottomIndices = sequentialIndices(0, sideCount);
        const std::vector<int> topIndices = sequentialIndices(sideCount, sideCount);
        addPolygonTriangulation(node.meshFaces, bottomIndices, true);
        addPolygonTriangulation(node.meshFaces, topIndices, false);
        for (int idx = 0; idx < sideCount; ++idx) {
            const int next = (idx + 1) % sideCount;
            const int b0 = idx;
            const int b1 = next;
            const int t0 = sideCount + idx;
            const int t1 = sideCount + next;
            addTriangleFace(node.meshFaces, b0, b1, t0);
            addTriangleFace(node.meshFaces, t0, b1, t1);
        }
        return !node.meshFaces.empty();
    }

    if (kind == QStringLiteral("Pyramid")) {
        const int vertexCount = static_cast<int>(node.meshVertices.size());
        if (vertexCount < 4) {
            node.meshVertices.clear();
            return false;
        }
        const int apexIndex = vertexCount - 1;
        const std::vector<int> bottomIndices = sequentialIndices(0, apexIndex);
        addPolygonTriangulation(node.meshFaces, bottomIndices, true);
        for (int idx = 0; idx < apexIndex; ++idx) {
            const int next = (idx + 1) % apexIndex;
            addTriangleFace(node.meshFaces, idx, next, apexIndex);
        }
        return !node.meshFaces.empty();
    }

    if (kind == QStringLiteral("Cylinder")) {
        const int vertexCount = static_cast<int>(node.meshVertices.size());
        if (vertexCount < 8 || ((vertexCount - 2) % 2) != 0) {
            node.meshVertices.clear();
            return false;
        }
        const int segmentCount = (vertexCount - 2) / 2;
        std::vector<int> bottomRing;
        std::vector<int> topRing;
        bottomRing.reserve(segmentCount);
        topRing.reserve(segmentCount);
        for (int idx = 0; idx < segmentCount; ++idx) {
            bottomRing.push_back(2 + 2 * idx);
            topRing.push_back(3 + 2 * idx);
        }
        addPolygonFan(node.meshFaces, 0, bottomRing, true);
        addPolygonFan(node.meshFaces, 1, topRing, false);
        for (int idx = 0; idx < segmentCount; ++idx) {
            const int next = (idx + 1) % segmentCount;
            const int b0 = bottomRing[static_cast<std::size_t>(idx)];
            const int b1 = bottomRing[static_cast<std::size_t>(next)];
            const int t0 = topRing[static_cast<std::size_t>(idx)];
            const int t1 = topRing[static_cast<std::size_t>(next)];
            addTriangleFace(node.meshFaces, b0, b1, t0);
            addTriangleFace(node.meshFaces, t0, b1, t1);
        }
        return !node.meshFaces.empty();
    }

    if (kind == QStringLiteral("Cone")) {
        const int vertexCount = static_cast<int>(node.meshVertices.size());
        if (vertexCount < 5) {
            node.meshVertices.clear();
            return false;
        }
        const int apexIndex = 1;
        const std::vector<int> baseRing = sequentialIndices(2, vertexCount - 2);
        addPolygonFan(node.meshFaces, 0, baseRing, true);
        for (std::size_t idx = 0; idx < baseRing.size(); ++idx) {
            const int current = baseRing[idx];
            const int next = baseRing[(idx + 1) % baseRing.size()];
            addTriangleFace(node.meshFaces, apexIndex, current, next);
        }
        return !node.meshFaces.empty();
    }

    if (kind == QStringLiteral("Sphere")) {
        const auto latitudeCounts = parseSphereLatitudeOrder(node);
        if (latitudeCounts.empty()) {
            node.meshVertices.clear();
            return false;
        }
        const int northIndex = 0;
        const int southIndex = 1;
        const int ringCount = static_cast<int>(latitudeCounts.size());
        const int lonCount = latitudeCounts.front();
        const int expectedVertexCount = 2 + ringCount * lonCount;
        if (static_cast<int>(node.meshVertices.size()) != expectedVertexCount) {
            node.meshVertices.clear();
            return false;
        }

        const int firstRingStart = 2;
        std::vector<int> firstRing = sequentialIndices(firstRingStart, lonCount);
        for (int idx = 0; idx < lonCount; ++idx) {
            const int next = (idx + 1) % lonCount;
            addTriangleFace(node.meshFaces, northIndex, firstRing[static_cast<std::size_t>(idx)], firstRing[static_cast<std::size_t>(next)]);
        }

        for (int ringIdx = 0; ringIdx + 1 < ringCount; ++ringIdx) {
            const int currentStart = 2 + ringIdx * lonCount;
            const int nextStart = currentStart + lonCount;
            for (int lonIdx = 0; lonIdx < lonCount; ++lonIdx) {
                const int nextLon = (lonIdx + 1) % lonCount;
                const int a = currentStart + lonIdx;
                const int b = currentStart + nextLon;
                const int c = nextStart + lonIdx;
                const int d = nextStart + nextLon;
                // 与两极扇面同为外法向；否则有符号体积相互抵消，按密度算的质量偏小。
                addTriangleFace(node.meshFaces, a, c, b);
                addTriangleFace(node.meshFaces, c, d, b);
            }
        }

        const int lastRingStart = 2 + (ringCount - 1) * lonCount;
        for (int idx = 0; idx < lonCount; ++idx) {
            const int next = (idx + 1) % lonCount;
            addTriangleFace(node.meshFaces, southIndex, lastRingStart + next, lastRingStart + idx);
        }
        return !node.meshFaces.empty();
    }

    node.meshVertices.clear();
    return false;
}

void syncPrimitiveMeshVertices(gt::model::GeneralizedNode& node) {
    if (!isPrimitiveRigidBodyNode(node)) {
        return;
    }
    const std::vector<QVector3D> vertices = primitiveMeshVerticesFromSubnodes(node);
    if (!vertices.empty()
        && !node.meshFaces.empty()
        && vertices.size() == node.meshVertices.size()) {
        node.meshVertices = vertices;
        return;
    }
    rebuildPrimitiveMesh(node);
}

std::vector<int> normalizedConstraintIds(const std::vector<int>& subnodeIds) {
    std::vector<int> ids;
    ids.reserve(subnodeIds.size());
    for (int id : subnodeIds) {
        if (id > 0) {
            ids.push_back(id);
        }
    }
    return ids;
}

double distanceBetweenSubnodes(const gt::model::GuiModel& model, int subnodeIdA, int subnodeIdB) {
    const gt::model::Subnode* a = model.findSubnode(subnodeIdA);
    const gt::model::Subnode* b = model.findSubnode(subnodeIdB);
    if (a == nullptr || b == nullptr) {
        return 0.0;
    }
    return (a->preciseLocalCoord - b->preciseLocalCoord).norm();
}

double computeConstraintRatio(const gt::model::GuiModel& model, const std::vector<int>& subnodeIds) {
    if (subnodeIds.size() < 4) {
        return 0.0;
    }
    const double lenA = distanceBetweenSubnodes(model, subnodeIds[0], subnodeIds[1]);
    const double lenB = distanceBetweenSubnodes(model, subnodeIds[2], subnodeIds[3]);
    if (lenA <= kEpsilon || lenB <= kEpsilon) {
        return 0.0;
    }
    return lenA / lenB;
}

std::vector<int> normalizedElementIds(const gt::model::GuiModel& model,
                                      const std::vector<int>& subnodeIds) {
    std::vector<int> ids;
    ids.reserve(subnodeIds.size());
    for (int id : subnodeIds) {
        if (id <= 0 || model.findSubnode(id) == nullptr) {
            continue;
        }
        if (!ids.empty() && ids.back() == id) {
            continue;
        }
        ids.push_back(id);
    }
    return ids;
}

QString bracketedIds(const std::vector<int>& ids) {
    QStringList parts;
    parts.reserve(static_cast<int>(ids.size()));
    for (int id : ids) {
        parts.push_back(QString::number(id));
    }
    return QStringLiteral("[%1]").arg(parts.join(QStringLiteral(", ")));
}

bool validateLineElementSubnodeIds(const gt::model::GuiModel& model,
                                   const std::vector<int>& subnodeIds,
                                   QString* errorMessage) {
    if (subnodeIds.size() < 2) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("Cannot create line element: subnodeIds must contain at least two subnode ids.");
        }
        return false;
    }

    std::vector<int> missingIds;
    missingIds.reserve(subnodeIds.size());
    for (int id : subnodeIds) {
        if (id <= 0 || model.findSubnode(id) == nullptr) {
            missingIds.push_back(id);
        }
    }
    if (!missingIds.empty()) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("Cannot create line element: subnodeIds contain nonexistent ids %1.")
                                .arg(bracketedIds(missingIds));
        }
        return false;
    }

    if (normalizedElementIds(model, subnodeIds).size() < 2) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("Cannot create line element: subnodeIds must reference at least two distinct existing subnodes.");
        }
        return false;
    }

    return true;
}

bool validateElementSubnodeIdsExist(const gt::model::GuiModel& model,
                                    const std::vector<int>& subnodeIds,
                                    const QString& elementKind,
                                    QString* errorMessage) {
    std::vector<int> missingIds;
    missingIds.reserve(subnodeIds.size());
    for (int id : subnodeIds) {
        if (id <= 0 || model.findSubnode(id) == nullptr) {
            missingIds.push_back(id);
        }
    }
    if (!missingIds.empty()) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("Cannot create %1 element: subnodeIds contain nonexistent ids %2.")
                                .arg(elementKind)
                                .arg(bracketedIds(missingIds));
        }
        return false;
    }
    return true;
}

std::vector<int> normalizedSuperElementSubnodeIds(const gt::model::GuiModel& model,
                                                  const std::vector<int>& subnodeIds) {
    std::vector<int> ids;
    ids.reserve(subnodeIds.size());
    for (int id : subnodeIds) {
        if (id <= 0 || model.findSubnode(id) == nullptr) {
            continue;
        }
        if (std::find(ids.begin(), ids.end(), id) != ids.end()) {
            continue;
        }
        ids.push_back(id);
    }
    return ids;
}

bool isBeamCompatibleOwner(const gt::model::GuiModel& model, int subnodeId) {
    const int ownerId = model.ownerNodeIdForSubnode(subnodeId);
    const gt::model::GeneralizedNode* owner = model.findGeneralizedNode(ownerId);
    if (owner == nullptr) {
        return false;
    }
    if (owner->kind.trimmed().compare(QStringLiteral("Single node"), Qt::CaseInsensitive) == 0) {
        return owner->subnodes.size() == 1
           && owner->subnodes.front().id == subnodeId;
    }
    return std::find_if(owner->subnodes.begin(),
                        owner->subnodes.end(),
                        [subnodeId](const gt::model::Subnode& subnode) {
                            return subnode.id == subnodeId;
                        }) != owner->subnodes.end();
}

bool isValidBeamEndpointPair(const gt::model::GuiModel& model, int startSubnodeId, int endSubnodeId) {
    if (startSubnodeId <= 0 || endSubnodeId <= 0 || startSubnodeId == endSubnodeId) {
        return false;
    }
    const int startOwnerId = model.ownerNodeIdForSubnode(startSubnodeId);
    const int endOwnerId = model.ownerNodeIdForSubnode(endSubnodeId);
    if (startOwnerId > 0 && startOwnerId == endOwnerId) {
        return false;
    }
    return isBeamCompatibleOwner(model, startSubnodeId)
           && isBeamCompatibleOwner(model, endSubnodeId);
}

bool isFiniteVector3(const gt::math::Vector3& value) {
    return std::isfinite(value(0)) && std::isfinite(value(1)) && std::isfinite(value(2));
}

bool isFiniteMatrix(const gt::math::Matrix& matrix) {
    for (int row = 0; row < matrix.rows(); ++row) {
        for (int col = 0; col < matrix.cols(); ++col) {
            if (!std::isfinite(matrix(row, col))) {
                return false;
            }
        }
    }
    return true;
}

std::vector<gt::math::Vector3> superElementReferenceCoordsFromModel(
    const gt::model::GuiModel& model,
    const std::vector<int>& subnodeIds) {
    std::vector<gt::math::Vector3> coords;
    coords.reserve(subnodeIds.size());
    for (int subnodeId : subnodeIds) {
        const gt::model::Subnode* subnode = model.findSubnode(subnodeId);
        coords.push_back(subnode == nullptr ? gt::math::Vector3::Zero() : subnode->preciseLocalCoord);
    }
    return coords;
}

std::vector<gt::model::SuperElement> normalizeSuperElements(
    const gt::model::GuiModel& model,
    std::vector<gt::model::SuperElement> superElements) {
    std::vector<gt::model::SuperElement> normalized;
    normalized.reserve(superElements.size());
    std::vector<int> seenIds;

    auto nextId = [&normalized]() {
        int value = 1;
        for (const gt::model::SuperElement& superElement : normalized) {
            value = std::max(value, superElement.id + 1);
        }
        return value;
    };

    for (gt::model::SuperElement& superElement : superElements) {
        superElement.subnodeIds = normalizedSuperElementSubnodeIds(model, superElement.subnodeIds);
        if (superElement.subnodeIds.empty()) {
            continue;
        }

        const int expectedSize = 3 * static_cast<int>(superElement.subnodeIds.size());
        if (superElement.stiffnessMatrix.rows() != expectedSize
            || superElement.stiffnessMatrix.cols() != expectedSize
            || !isFiniteMatrix(superElement.stiffnessMatrix)) {
            continue;
        }

        bool validReferences = superElement.referenceCoords.size() == superElement.subnodeIds.size();
        if (validReferences) {
            for (const gt::math::Vector3& coord : superElement.referenceCoords) {
                if (!isFiniteVector3(coord)) {
                    validReferences = false;
                    break;
                }
            }
        }
        if (!validReferences) {
            superElement.referenceCoords =
                superElementReferenceCoordsFromModel(model, superElement.subnodeIds);
        }

        if (superElement.id <= 0
            || std::find(seenIds.begin(), seenIds.end(), superElement.id) != seenIds.end()) {
            superElement.id = nextId();
        }
        seenIds.push_back(superElement.id);

        if (superElement.name.trimmed().isEmpty()) {
            superElement.name = QStringLiteral("Super Element %1").arg(superElement.id);
        }
        normalized.push_back(std::move(superElement));
    }
    return normalized;
}

std::vector<gt::model::BeamElement> normalizeBeamElements(
    const gt::model::GuiModel& model,
    std::vector<gt::model::BeamElement> beamElements) {
    std::vector<gt::model::BeamElement> normalized;
    normalized.reserve(beamElements.size());
    // Hashed, not searched in `normalized`: the linear scans made a 50k-beam import take seconds.
    std::unordered_set<int> seenIds;
    std::unordered_set<std::uint64_t> seenEndpointPairs;
    seenIds.reserve(beamElements.size());
    seenEndpointPairs.reserve(beamElements.size());
    const auto endpointPairKey = [](int a, int b) {
        return (static_cast<std::uint64_t>(static_cast<std::uint32_t>(std::min(a, b))) << 32)
               | static_cast<std::uint32_t>(std::max(a, b));
    };
    int nextFreeId = 1; // one past the largest id kept so far

    for (gt::model::BeamElement& beamElement : beamElements) {
        if (!isValidBeamEndpointPair(model, beamElement.startSubnodeId, beamElement.endSubnodeId)) {
            continue;
        }
        const std::uint64_t pairKey = endpointPairKey(beamElement.startSubnodeId, beamElement.endSubnodeId);
        if (seenEndpointPairs.contains(pairKey)) {
            continue;
        }
        const gt::model::Subnode* startSubnode = model.findSubnode(beamElement.startSubnodeId);
        const gt::model::Subnode* endSubnode = model.findSubnode(beamElement.endSubnodeId);
        if (startSubnode == nullptr || endSubnode == nullptr) {
            continue;
        }
        if (!isFiniteVector3(beamElement.referenceStart)) {
            beamElement.referenceStart = startSubnode->preciseLocalCoord;
        }
        if (!isFiniteVector3(beamElement.referenceEnd)) {
            beamElement.referenceEnd = endSubnode->preciseLocalCoord;
        }
        if ((beamElement.referenceEnd - beamElement.referenceStart).norm() <= kEpsilon) {
            continue;
        }
        if (!isFiniteVector3(beamElement.localYHint) || beamElement.localYHint.squaredNorm() <= kEpsilon) {
            beamElement.localYHint = gt::math::Vector3(0.0, 0.0, 1.0);
        }
        if (!(beamElement.elasticModulus > 0.0) || !std::isfinite(beamElement.elasticModulus)) {
            beamElement.elasticModulus = 2.06e11;
        }
        if (!(beamElement.area > 0.0) || !std::isfinite(beamElement.area)) {
            beamElement.area = 1.0e-4;
        }
        if (!(beamElement.inertiaY > 0.0) || !std::isfinite(beamElement.inertiaY)) {
            beamElement.inertiaY = 1.0e-8;
        }
        if (!(beamElement.inertiaZ > 0.0) || !std::isfinite(beamElement.inertiaZ)) {
            beamElement.inertiaZ = 1.0e-8;
        }
        if (!(beamElement.torsionConstant > 0.0) || !std::isfinite(beamElement.torsionConstant)) {
            beamElement.torsionConstant = 1.0e-8;
        }
        if (!std::isfinite(beamElement.density) || beamElement.density < 0.0) {
            beamElement.density = 0.0;
        }
        if (!std::isfinite(beamElement.poissonRatio)) {
            beamElement.poissonRatio = 0.3;
        }
        beamElement.poissonRatio = std::clamp(beamElement.poissonRatio, -0.49, 0.49);
        if (beamElement.formulation != gt::model::diagnosticEulerBeam) {
            beamElement.formulation = gt::model::timoshenkoBeam;
        }

        if (beamElement.id <= 0 || seenIds.contains(beamElement.id)) {
            beamElement.id = nextFreeId;
        }
        seenIds.insert(beamElement.id);
        seenEndpointPairs.insert(pairKey);
        nextFreeId = std::max(nextFreeId, beamElement.id + 1);
        if (beamElement.name.trimmed().isEmpty()) {
            beamElement.name = QStringLiteral("Beam %1").arg(beamElement.id);
        }
        normalized.push_back(std::move(beamElement));
    }
    return normalized;
}

bool isValidMembraneMetric(const std::array<double, 3>& metric) {
    const double g11 = metric[0];
    const double g12 = metric[1];
    const double g22 = metric[2];
    return std::isfinite(g11)
           && std::isfinite(g12)
           && std::isfinite(g22)
           && g11 > kEpsilon
           && g22 > kEpsilon
           && (g11 * g22 - g12 * g12) > kEpsilon;
}

bool membraneMetricFromCoords(const std::vector<gt::math::Vector3>& coords,
                              std::array<double, 3>* metricOut) {
    if (metricOut == nullptr || coords.size() != 3) {
        return false;
    }

    const gt::math::Vector3 d1 = coords[1] - coords[0];
    const gt::math::Vector3 d2 = coords[2] - coords[0];
    std::array<double, 3> metric = {
        d1.dot(d1),
        d1.dot(d2),
        d2.dot(d2)
    };
    if (!isValidMembraneMetric(metric)) {
        return false;
    }

    *metricOut = metric;
    return true;
}

double membraneAreaFromCoords(const std::vector<gt::math::Vector3>& coords) {
    if (coords.size() != 3) {
        return 0.0;
    }
    return 0.5 * ((coords[1] - coords[0]).cross(coords[2] - coords[0])).norm();
}

double membraneReferenceAreaFromMetric(const std::array<double, 3>& metric) {
    if (!isValidMembraneMetric(metric)) {
        return 0.0;
    }
    return 0.5 * std::sqrt(metric[0] * metric[2] - metric[1] * metric[1]);
}

std::vector<gt::math::Vector3> preciseCoordsForSubnodes(const gt::model::GuiModel& model,
                                                        const std::vector<int>& subnodeIds) {
    std::vector<gt::math::Vector3> coords;
    coords.reserve(subnodeIds.size());
    for (int subnodeId : subnodeIds) {
        const gt::model::Subnode* subnode = model.findSubnode(subnodeId);
        if (subnode == nullptr) {
            continue;
        }
        coords.push_back(subnode->preciseLocalCoord);
    }
    return coords;
}

void syncSubnodeDisplayCoord(gt::model::Subnode& subnode) {
    subnode.localCoord.setX(static_cast<float>(subnode.preciseLocalCoord(0)));
    subnode.localCoord.setY(static_cast<float>(subnode.preciseLocalCoord(1)));
    subnode.localCoord.setZ(static_cast<float>(subnode.preciseLocalCoord(2)));
}

void syncLoadDisplayForce(gt::model::PointLoad& load) {
    load.force = toQVector3D(load.preciseForce);
}

void syncLineLoadDisplayVector(gt::model::LineLoad& load) {
    load.load = toQVector3D(load.preciseLoad);
}

void syncSurfaceLoadDisplayVector(gt::model::SurfaceLoad& load) {
    load.load = toQVector3D(load.preciseLoad);
}

struct FittedSurfaceGeometry {
    gt::math::Vector3 origin = gt::math::Vector3::Zero();
    gt::math::Vector3 normal = gt::math::Vector3(0.0, 0.0, 1.0);
    gt::math::Vector3 axisU = gt::math::Vector3(1.0, 0.0, 0.0);
    gt::math::Vector3 axisV = gt::math::Vector3(0.0, 1.0, 0.0);
    std::vector<int> hullSubnodeIds;
    double area = 0.0;
    double rms = 0.0;
};

bool fitSurfaceGeometryFromSubnodes(const gt::model::GuiModel& model,
                                    const std::vector<int>& subnodeIds,
                                    FittedSurfaceGeometry* geometry,
                                    QString* errorMessage) {
    if (geometry == nullptr) {
        return false;
    }

    std::vector<int> uniqueIds;
    uniqueIds.reserve(subnodeIds.size());
    for (int id : subnodeIds) {
        if (id <= 0 || std::find(uniqueIds.begin(), uniqueIds.end(), id) != uniqueIds.end()) {
            continue;
        }
        uniqueIds.push_back(id);
    }
    if (uniqueIds.size() < 3) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("至少需要选择 3 个有效节点。");
        }
        return false;
    }

    std::vector<int> validIds;
    validIds.reserve(uniqueIds.size());
    std::vector<gt::math::Vector3> points;
    points.reserve(uniqueIds.size());
    for (int id : uniqueIds) {
        const gt::model::Subnode* subnode = model.findSubnode(id);
        if (subnode == nullptr) {
            continue;
        }
        validIds.push_back(id);
        points.push_back(subnode->preciseLocalCoord);
    }
    if (points.size() < 3) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("选择中有效节点不足 3 个。");
        }
        return false;
    }

    gt::math::Vector3 origin = gt::math::Vector3::Zero();
    for (const gt::math::Vector3& point : points) {
        origin += point;
    }
    origin /= static_cast<double>(points.size());

    gt::math::Matrix covariance = gt::math::Matrix::Zero(3, 3);
    for (const gt::math::Vector3& point : points) {
        const gt::math::Vector3 centered = point - origin;
        covariance += centered * centered.transpose();
    }
    Eigen::SelfAdjointEigenSolver<gt::math::Matrix> solver(covariance);
    if (solver.info() != Eigen::Success) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("拟合平面失败。");
        }
        return false;
    }

    gt::math::Vector3 normal = solver.eigenvectors().col(0);
    if (normal.norm() <= kEpsilon) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("选中点无法形成有效平面。");
        }
        return false;
    }
    normal.normalize();

    gt::math::Vector3 axisU = solver.eigenvectors().col(2);
    axisU -= normal * axisU.dot(normal);
    if (axisU.norm() <= kEpsilon) {
        axisU = normal.cross(gt::math::Vector3(1.0, 0.0, 0.0));
        if (axisU.norm() <= kEpsilon) {
            axisU = normal.cross(gt::math::Vector3(0.0, 1.0, 0.0));
        }
    }
    if (axisU.norm() <= kEpsilon) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("拟合平面坐标系无效。");
        }
        return false;
    }
    axisU.normalize();
    gt::math::Vector3 axisV = normal.cross(axisU);
    axisV.normalize();

    struct ProjectedPoint {
        int subnodeId = 0;
        double u = 0.0;
        double v = 0.0;
    };
    std::vector<ProjectedPoint> projected;
    projected.reserve(points.size());
    double squaredDistanceSum = 0.0;
    for (std::size_t i = 0; i < points.size(); ++i) {
        const gt::math::Vector3 relative = points[i] - origin;
        squaredDistanceSum += std::pow(relative.dot(normal), 2.0);
        projected.push_back(ProjectedPoint{
            validIds[i],
            relative.dot(axisU),
            relative.dot(axisV)
        });
    }

    std::sort(projected.begin(), projected.end(), [](const ProjectedPoint& a, const ProjectedPoint& b) {
        if (std::abs(a.u - b.u) > 1.0e-12) {
            return a.u < b.u;
        }
        if (std::abs(a.v - b.v) > 1.0e-12) {
            return a.v < b.v;
        }
        return a.subnodeId < b.subnodeId;
    });

    auto cross2 = [](const ProjectedPoint& o, const ProjectedPoint& a, const ProjectedPoint& b) {
        return (a.u - o.u) * (b.v - o.v) - (a.v - o.v) * (b.u - o.u);
    };

    std::vector<ProjectedPoint> hull;
    hull.reserve(projected.size() * 2);
    for (const ProjectedPoint& point : projected) {
        while (hull.size() >= 2
               && cross2(hull[hull.size() - 2], hull[hull.size() - 1], point) <= 1.0e-12) {
            hull.pop_back();
        }
        hull.push_back(point);
    }
    const std::size_t lowerSize = hull.size();
    for (auto it = projected.rbegin(); it != projected.rend(); ++it) {
        while (hull.size() > lowerSize
               && cross2(hull[hull.size() - 2], hull[hull.size() - 1], *it) <= 1.0e-12) {
            hull.pop_back();
        }
        hull.push_back(*it);
    }
    if (!hull.empty()) {
        hull.pop_back();
    }

    if (hull.size() < 3) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("选中点无法形成有效平面区域。");
        }
        return false;
    }

    double signedArea2 = 0.0;
    for (std::size_t i = 0; i < hull.size(); ++i) {
        const ProjectedPoint& a = hull[i];
        const ProjectedPoint& b = hull[(i + 1) % hull.size()];
        signedArea2 += a.u * b.v - b.u * a.v;
    }
    const double area = 0.5 * std::abs(signedArea2);
    if (area <= kEpsilon) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("拟合面面积过小，无法创建面荷载。");
        }
        return false;
    }

    geometry->origin = origin;
    geometry->normal = normal;
    geometry->axisU = axisU;
    geometry->axisV = axisV;
    geometry->hullSubnodeIds.clear();
    geometry->hullSubnodeIds.reserve(hull.size());
    for (const ProjectedPoint& point : hull) {
        geometry->hullSubnodeIds.push_back(point.subnodeId);
    }
    geometry->area = area;
    geometry->rms = std::sqrt(squaredDistanceSum / static_cast<double>(points.size()));
    return true;
}

bool surfaceLoadGeometryCacheIsMissing(const gt::model::SurfaceLoad& load) {
    return load.projectedHullSubnodeIds.empty()
           || load.fittedPlaneOrigin.allFinite() == false
           || load.fittedPlaneNormal.allFinite() == false
           || load.fittedPlaneAxisU.allFinite() == false
           || load.fittedPlaneAxisV.allFinite() == false
           || load.fittedPlaneNormal.norm() <= kEpsilon
           || load.fittedPlaneAxisU.norm() <= kEpsilon
           || load.fittedPlaneAxisV.norm() <= kEpsilon
           || !std::isfinite(load.fitRms);
}

void rebuildSurfaceLoadGeometryCacheIfNeeded(const gt::model::GuiModel& model,
                                             gt::model::SurfaceLoad& load) {
    if (!surfaceLoadGeometryCacheIsMissing(load)) {
        return;
    }

    FittedSurfaceGeometry geometry;
    if (!fitSurfaceGeometryFromSubnodes(model, load.targetSubnodeIds, &geometry, nullptr)) {
        if (load.projectedHullSubnodeIds.empty()) {
            load.projectedHullSubnodeIds = load.targetSubnodeIds;
        }
        return;
    }

    load.fittedPlaneOrigin = geometry.origin;
    load.fittedPlaneNormal = geometry.normal;
    load.fittedPlaneAxisU = geometry.axisU;
    load.fittedPlaneAxisV = geometry.axisV;
    load.projectedHullSubnodeIds = std::move(geometry.hullSubnodeIds);
    if (!(load.referenceArea > 0.0) || !std::isfinite(load.referenceArea)) {
        load.referenceArea = geometry.area;
    }
    load.fitRms = geometry.rms;
}

void syncConstraintDisplayTranslation(gt::model::Constraint& constraint) {
    constraint.prescribedTranslation = toQVector3D(constraint.precisePrescribedTranslation);
}

void syncConstraintDisplayRotation(gt::model::Constraint& constraint) {
    constraint.prescribedRotation = toQVector3D(constraint.precisePrescribedRotation);
}

void normalizeSupportPosition(const gt::model::GuiModel& model, gt::model::Constraint& constraint) {
    if (constraint.type.trimmed().compare(QStringLiteral("Support"), Qt::CaseInsensitive) != 0
        || constraint.subnodeIds.empty()) {
        syncConstraintDisplayTranslation(constraint);
        return;
    }
    const gt::model::Subnode* subnode = model.findSubnode(constraint.subnodeIds.front());
    if (subnode == nullptr) {
        syncConstraintDisplayTranslation(constraint);
        return;
    }
    const bool positionIsZero = constraint.precisePrescribedTranslation.isZero(kEpsilon)
                                && constraint.prescribedTranslation.lengthSquared()
                                       <= static_cast<float>(kEpsilon);
    const bool subnodeAtOrigin = subnode->preciseLocalCoord.isZero(kEpsilon);
    if (positionIsZero && !subnodeAtOrigin) {
        constraint.precisePrescribedTranslation = subnode->preciseLocalCoord;
    } else if ((constraint.precisePrescribedTranslation - subnode->preciseLocalCoord).norm()
               <= kSupportSnapTolerance) {
        constraint.precisePrescribedTranslation = subnode->preciseLocalCoord;
    }
    syncConstraintDisplayTranslation(constraint);
}

void syncNodeDisplayCoords(gt::model::GeneralizedNode& node) {
    for (auto& subnode : node.subnodes) {
        syncSubnodeDisplayCoord(subnode);
    }
}

void syncNodeStorageCoords(gt::model::GeneralizedNode& node) {
    for (auto& subnode : node.subnodes) {
        const bool preciseIsNearZero =
            std::abs(subnode.preciseLocalCoord(0)) <= kEpsilon
            && std::abs(subnode.preciseLocalCoord(1)) <= kEpsilon
            && std::abs(subnode.preciseLocalCoord(2)) <= kEpsilon;
        const double displayLengthSquared =
            static_cast<double>(subnode.localCoord.x()) * static_cast<double>(subnode.localCoord.x())
            + static_cast<double>(subnode.localCoord.y()) * static_cast<double>(subnode.localCoord.y())
            + static_cast<double>(subnode.localCoord.z()) * static_cast<double>(subnode.localCoord.z());
        if (preciseIsNearZero && displayLengthSquared > kEpsilon) {
            subnode.preciseLocalCoord(0) = static_cast<double>(subnode.localCoord.x());
            subnode.preciseLocalCoord(1) = static_cast<double>(subnode.localCoord.y());
            subnode.preciseLocalCoord(2) = static_cast<double>(subnode.localCoord.z());
        }
        syncSubnodeDisplayCoord(subnode);
    }
}

} // namespace

namespace gt::model {

ElementFamilyIdPartition partitionElementIdsByFamily(const GuiModel& model,
                                                      const std::vector<int>& elementIds) {
    ElementFamilyIdPartition partition;
    partition.lineElementIds.reserve(elementIds.size());
    partition.membraneElementIds.reserve(elementIds.size());
    partition.contactElementIds.reserve(elementIds.size());
    partition.missingElementIds.reserve(elementIds.size());

    std::unordered_set<int> seenElementIds;
    seenElementIds.reserve(elementIds.size());
    for (int elementId : elementIds) {
        if (!seenElementIds.insert(elementId).second) {
            continue;
        }
        const Element* element = model.findElement(elementId);
        if (element == nullptr) {
            partition.missingElementIds.push_back(elementId);
        } else if (isContactElement(*element)) {
            partition.contactElementIds.push_back(elementId);
        } else if (isMembraneElement(*element)) {
            partition.membraneElementIds.push_back(elementId);
        } else if (isLineElement(*element)) {
            partition.lineElementIds.push_back(elementId);
        } else {
            partition.missingElementIds.push_back(elementId);
        }
    }
    return partition;
}

double restLengthFromInitialStrain(double currentLength, double initialStrain) {
    const double denominator = 1.0 + initialStrain;
    if (!std::isfinite(currentLength) || currentLength <= 0.0
        || !std::isfinite(initialStrain) || denominator <= 1.0e-9) {
        return 0.0;
    }
    return currentLength / denominator;
}

double initialStrainFromRestLength(double currentLength, double restLength) {
    if (!std::isfinite(currentLength) || !std::isfinite(restLength) || restLength <= 0.0) {
        return 0.0;
    }
    return currentLength / restLength - 1.0;
}

bool isPrimitiveRigidBodyKind(const QString& kind) {
    GeneralizedNode probe;
    probe.kind = kind;
    return isPrimitiveRigidBodyNode(probe);
}

bool isMeshSolidKind(const QString& kind) {
    static const QStringList kinds = {
        QStringLiteral("Solid body"),
        QStringLiteral("Torus"),
        QStringLiteral("Tube"),
        QStringLiteral("Wedge"),
        QStringLiteral("Ellipsoid"),
        QStringLiteral("Hemisphere"),
        QStringLiteral("Capsule"),
        QStringLiteral("Polyhedron"),
    };
    return kinds.contains(kind.trimmed(), Qt::CaseInsensitive);
}

double meshVolume(const std::vector<QVector3D>& vertices,
                  const std::vector<std::array<int, 3>>& faces) {
    if (vertices.empty() || faces.empty()) {
        return 0.0;
    }

    double signedVolume = 0.0;
    for (const auto& face : faces) {
        if (face[0] < 0 || face[1] < 0 || face[2] < 0
            || face[0] >= static_cast<int>(vertices.size())
            || face[1] >= static_cast<int>(vertices.size())
            || face[2] >= static_cast<int>(vertices.size())) {
            continue;
        }
        const gt::math::Vector3 a = toVector3(vertices[static_cast<std::size_t>(face[0])]);
        const gt::math::Vector3 b = toVector3(vertices[static_cast<std::size_t>(face[1])]);
        const gt::math::Vector3 c = toVector3(vertices[static_cast<std::size_t>(face[2])]);
        if (!std::isfinite(a.x()) || !std::isfinite(a.y()) || !std::isfinite(a.z())
            || !std::isfinite(b.x()) || !std::isfinite(b.y()) || !std::isfinite(b.z())
            || !std::isfinite(c.x()) || !std::isfinite(c.y()) || !std::isfinite(c.z())) {
            continue;
        }
        signedVolume += a.dot(b.cross(c)) / 6.0;
    }
    const double volume = std::abs(signedVolume);
    return std::isfinite(volume) ? volume : 0.0;
}

double generalizedNodeMeshVolume(const GeneralizedNode& node) {
    return meshVolume(node.meshVertices, node.meshFaces);
}

double generalizedNodeEffectiveMass(const GeneralizedNode& node) {
    const double explicitMass = std::isfinite(node.mass) && node.mass > 0.0f
                                    ? static_cast<double>(node.mass)
                                    : 0.0;
    const double density = std::isfinite(node.density) && node.density > 0.0
                               ? node.density
                               : 0.0;
    if (!(density > 0.0)) {
        return explicitMass;
    }
    const double volume = generalizedNodeMeshVolume(node);
    const double volumeMass = volume > 0.0 ? density * volume : 0.0;
    return explicitMass + (std::isfinite(volumeMass) && volumeMass > 0.0 ? volumeMass : 0.0);
}

QString normalizedLineElementRole(const QString& role) {
    const QString trimmed = role.trimmed();
    if (trimmed.isEmpty()) {
        return QStringLiteral("Cable");
    }
    const QString lower = trimmed.toLower();
    if (trimmed.compare(QStringLiteral("Strut"), Qt::CaseInsensitive) == 0
        || trimmed == QStringLiteral("杆")
        || trimmed == QStringLiteral("压杆")
        || trimmed == QStringLiteral("撑杆")
        || lower == QStringLiteral("rod")
        || lower == QStringLiteral("bar")
        || lower == QStringLiteral("compression")
        || lower == QStringLiteral("compression_member")
        || lower.contains(QStringLiteral("strut"))
        || lower.contains(QStringLiteral("rod"))
        || lower.contains(QStringLiteral("bar"))
        || lower.contains(QStringLiteral("compression"))
        || trimmed.contains(QStringLiteral("杆"))
        || trimmed.contains(QStringLiteral("压杆"))
        || trimmed.contains(QStringLiteral("撑杆"))) {
        return QStringLiteral("Strut");
    }
    if (trimmed.compare(QStringLiteral("Cable"), Qt::CaseInsensitive) == 0
        || trimmed == QStringLiteral("索")
        || trimmed == QStringLiteral("拉索")
        || trimmed == QStringLiteral("普通拉索")
        || lower == QStringLiteral("cable")
        || lower == QStringLiteral("tendon")
        || lower == QStringLiteral("tie")
        || lower == QStringLiteral("tension")
        || lower == QStringLiteral("tension_member")
        || lower.contains(QStringLiteral("cable"))
        || lower.contains(QStringLiteral("tendon"))
        || lower.contains(QStringLiteral("tension"))
        || trimmed.contains(QStringLiteral("索"))) {
        return QStringLiteral("Cable");
    }
    return trimmed;
}

bool isCableRole(const QString& role) {
    return normalizedLineElementRole(role).compare(QStringLiteral("Cable"), Qt::CaseInsensitive) == 0;
}

bool isStrutRole(const QString& role) {
    return normalizedLineElementRole(role).compare(QStringLiteral("Strut"), Qt::CaseInsensitive) == 0;
}

GuiModel GuiModel::createDemoModel() {
    GuiModel model;

    GeneralizedNode node1;
    node1.id = 1;
    node1.name = QStringLiteral("Node 1");
    node1.kind = QStringLiteral("Single node");
    node1.mass = 0.0f;
    node1.subnodes = {
        Subnode{1, QStringLiteral("P1"), QVector3D(0.0f, 0.0f, 0.0f), gt::math::Vector3(0.0, 0.0, 0.0), true}
    };

    GeneralizedNode node2;
    node2.id = 2;
    node2.name = QStringLiteral("Body 2");
    node2.kind = QStringLiteral("Cuboid");
    node2.mass = 12.5f;
    node2.subnodes = {
        Subnode{2, QStringLiteral("S1"), QVector3D(-1.0f, -0.5f, 0.0f), gt::math::Vector3(-1.0, -0.5, 0.0), true},
        Subnode{3, QStringLiteral("S2"), QVector3D(1.0f, -0.5f, 0.0f), gt::math::Vector3(1.0, -0.5, 0.0), true},
        Subnode{4, QStringLiteral("S3"), QVector3D(1.0f, 0.5f, 0.0f), gt::math::Vector3(1.0, 0.5, 0.0), true},
        Subnode{5, QStringLiteral("S4"), QVector3D(-1.0f, 0.5f, 0.0f), gt::math::Vector3(-1.0, 0.5, 0.0), true}
    };
    rebuildPrimitiveMesh(node2);

    model.generalizedNodes_ = {node1, node2};

    Element demoCable;
    demoCable.id = 1;
    demoCable.name = QStringLiteral("Element 1");
    demoCable.family = QStringLiteral("line");
    demoCable.analysisType = 1;
    demoCable.role = QStringLiteral("Cable");
    demoCable.subnodeIds = {1, 2};
    demoCable.forceValue = 100.0;
    demoCable.stiffness = 10000.0;
    demoCable.restLength = 2.50;

    Element demoStrut;
    demoStrut.id = 2;
    demoStrut.name = QStringLiteral("Element 2");
    demoStrut.family = QStringLiteral("line");
    demoStrut.analysisType = 0;
    demoStrut.role = QStringLiteral("Strut");
    demoStrut.subnodeIds = {3, 4};
    demoStrut.forceValue = -50.0;
    demoStrut.stiffness = 12000.0;
    demoStrut.restLength = 2.00;

    normalizeLineElementMaterial(demoCable);
    normalizeLineElementMaterial(demoStrut);
    model.elements_ = {demoCable, demoStrut};

    model.loadGroups_ = {
        LoadGroup{1, QStringLiteral("self-weight"), true},
        LoadGroup{2, QStringLiteral("Wind Case"), false}
    };

    model.loads_ = {
        PointLoad{1, QStringLiteral("Load 1"), 2, 2, QVector3D(0.0f, 0.0f, -100.0f), gt::math::Vector3(0.0, 0.0, -100.0)},
        PointLoad{2, QStringLiteral("Load 2"), 3, 2, QVector3D(20.0f, 0.0f, -80.0f), gt::math::Vector3(20.0, 0.0, -80.0)}
    };

    model.constraints_ = {
        Constraint{1, QStringLiteral("Support 1"), QStringLiteral("Support"), {1}, {true, true, true}, QVector3D(0.0f, 0.0f, 0.0f), gt::math::Vector3(0.0, 0.0, 0.0)},
        Constraint{2, QStringLiteral("Joint 1"), QStringLiteral("Spherical"), {2, 3}, {false, false, false}, QVector3D(0.0f, 0.0f, 0.0f), gt::math::Vector3(0.0, 0.0, 0.0)}
    };

    model.nodeGroups_.clear();
    model.elementGroups_.clear();
    model.lineLoads_.clear();
    model.surfaceLoads_.clear();
    model.temperatureLoads_.clear();
    model.inflationLoads_.clear();
    model.ensureDefaultLoadGroup();
    model.syncSelfWeightLoads();

    return model;
}

GuiModel::BulkMutationGuard::BulkMutationGuard(GuiModel& model) noexcept
    : model_(&model) {
    model_->beginBulkMutationInternal();
}

GuiModel::BulkMutationGuard::~BulkMutationGuard() {
    if (model_ != nullptr) {
        model_->endBulkMutationInternal();
    }
}

GuiModel::BulkMutationGuard::BulkMutationGuard(BulkMutationGuard&& other) noexcept
    : model_(other.model_) {
    other.model_ = nullptr;
}

GuiModel::BulkMutationGuard& GuiModel::BulkMutationGuard::operator=(BulkMutationGuard&& other) noexcept {
    if (this == &other) {
        return *this;
    }
    if (model_ != nullptr) {
        model_->endBulkMutationInternal();
    }
    model_ = other.model_;
    other.model_ = nullptr;
    return *this;
}

GuiModel::BulkMutationGuard GuiModel::beginBulkMutation() noexcept {
    return BulkMutationGuard(*this);
}

void GuiModel::beginBulkMutationInternal() noexcept {
    if (bulkMutationDepth_ == 0) {
        bulkNextGeneralizedNodeId_ = nextGeneralizedNodeId();
        bulkNextSubnodeId_ = nextSubnodeId();
        bulkNextElementId_ = nextElementId();
        bulkNextLoadGroupId_ = nextLoadGroupId();
        bulkNextLoadId_ = nextLoadId();
        bulkNextConstraintId_ = nextConstraintId();
        bulkNextInflationLoadId_ = nextInflationLoadId();
        bulkNextBeamElementId_ = nextBeamElementId();
        invalidateLookupCache();
    }
    ++bulkMutationDepth_;
}

void GuiModel::endBulkMutationInternal() {
    if (bulkMutationDepth_ <= 0) {
        return;
    }
    --bulkMutationDepth_;
    if (bulkMutationDepth_ > 0) {
        return;
    }

    const bool nodesChanged = pendingBulkNodesChanged_;
    const bool elementsChanged = pendingBulkElementsChanged_;
    const bool clearGuess = pendingBulkClearSolutionGuess_;
    const bool syncSelfWeight = pendingBulkSyncSelfWeightLoads_;
    pendingBulkNodesChanged_ = false;
    pendingBulkElementsChanged_ = false;
    pendingBulkClearSolutionGuess_ = false;
    pendingBulkSyncSelfWeightLoads_ = false;
    bulkNextGeneralizedNodeId_ = 0;
    bulkNextSubnodeId_ = 0;
    bulkNextElementId_ = 0;
    bulkNextLoadGroupId_ = 0;
    bulkNextLoadId_ = 0;
    bulkNextConstraintId_ = 0;
    bulkNextInflationLoadId_ = 0;
    bulkNextBeamElementId_ = 0;

    if (nodesChanged || elementsChanged) {
        invalidateAutoGroups(nodesChanged, elementsChanged);
    }
    if (clearGuess) {
        clearSolutionGuess();
    } else if (nodesChanged || elementsChanged) {
        invalidateLookupCache();
    }
    if (syncSelfWeight) {
        syncSelfWeightLoads();
    }
}

void GuiModel::clear() {
    importAudit_ = {};
    bulkMutationDepth_ = 0;
    pendingBulkClearSolutionGuess_ = false;
    pendingBulkSyncSelfWeightLoads_ = false;
    pendingBulkNodesChanged_ = false;
    pendingBulkElementsChanged_ = false;
    bulkNextGeneralizedNodeId_ = 0;
    bulkNextSubnodeId_ = 0;
    bulkNextElementId_ = 0;
    bulkNextLoadGroupId_ = 0;
    bulkNextLoadId_ = 0;
    bulkNextConstraintId_ = 0;
    bulkNextInflationLoadId_ = 0;
    bulkNextBeamElementId_ = 0;
    generalizedNodes_.clear();
    elements_.clear();
    loads_.clear();
    lineLoads_.clear();
    surfaceLoads_.clear();
    temperatureLoads_.clear();
    inflationLoads_.clear();
    constraints_.clear();
    superElements_.clear();
    beamElements_.clear();
    loadGroups_.clear();
    nodeGroups_.clear();
    elementGroups_.clear();
    unitInputMetadata_.clear();
    membraneCuttingSettings_ = QJsonObject();
    gradientAnalysisState_ = QJsonObject();
    modelContactOptions_ = QJsonObject();
    groundContactOptions_ = GroundContactOptions();
    clearSolutionGuess();
    invalidateLookupCache();
    ensureDefaultLoadGroup();
}

void GuiModel::invalidateLookupCache() const noexcept {
    lookupCacheValid_ = false;
}

bool GuiModel::ensureLookupCache() const noexcept {
    try {
        // Inside a bulk mutation, appends keep the cache (every cached index
        // stays valid) and only the new tails are indexed here. Rebuilding
        // per appended item made bulk builders O(n^2): a 10k-triangle
        // inflatable template took ~10 s.
        if (!lookupCacheValid_) {
            rebuildLookupCache();
        } else if (bulkMutationDepth_ > 0 && !indexLookupCacheTails()) {
            rebuildLookupCache();
        }
    } catch (...) {
        invalidateLookupCache();
        return false;
    }
    return lookupCacheValid_;
}

void GuiModel::rebuildLookupCache() const {
    nodeIndexById_.clear();
    subnodeIndexById_.clear();
    elementIndexById_.clear();
    loadGroupIndexById_.clear();
    loadIndexById_.clear();
    lineLoadIndexById_.clear();
    surfaceLoadIndexById_.clear();
    temperatureLoadIndexById_.clear();
    inflationLoadIndexById_.clear();
    constraintIndexById_.clear();
    superElementIndexById_.clear();
    beamElementIndexById_.clear();
    lookupIndexedCounts_ = {};

    nodeIndexById_.reserve(generalizedNodes_.size());
    elementIndexById_.reserve(elements_.size());
    loadGroupIndexById_.reserve(loadGroups_.size());
    loadIndexById_.reserve(loads_.size());
    lineLoadIndexById_.reserve(lineLoads_.size());
    surfaceLoadIndexById_.reserve(surfaceLoads_.size());
    temperatureLoadIndexById_.reserve(temperatureLoads_.size());
    inflationLoadIndexById_.reserve(inflationLoads_.size());
    constraintIndexById_.reserve(constraints_.size());
    superElementIndexById_.reserve(superElements_.size());
    beamElementIndexById_.reserve(beamElements_.size());
    indexLookupCacheTails();
    lookupCacheValid_ = true;
}

bool GuiModel::indexLookupCacheTails() const {
    LookupIndexedCounts& counts = lookupIndexedCounts_;
    if (generalizedNodes_.size() < counts.nodes
        || elements_.size() < counts.elements
        || loadGroups_.size() < counts.loadGroups
        || loads_.size() < counts.loads
        || lineLoads_.size() < counts.lineLoads
        || surfaceLoads_.size() < counts.surfaceLoads
        || temperatureLoads_.size() < counts.temperatureLoads
        || inflationLoads_.size() < counts.inflationLoads
        || constraints_.size() < counts.constraints
        || superElements_.size() < counts.superElements
        || beamElements_.size() < counts.beamElements) {
        return false;
    }

    for (std::size_t nodeIndex = counts.nodes; nodeIndex < generalizedNodes_.size(); ++nodeIndex) {
        const GeneralizedNode& node = generalizedNodes_[nodeIndex];
        if (node.id > 0) {
            nodeIndexById_.emplace(node.id, nodeIndex);
        }
        for (std::size_t subnodeIndex = 0; subnodeIndex < node.subnodes.size(); ++subnodeIndex) {
            const int subnodeId = node.subnodes[subnodeIndex].id;
            if (subnodeId > 0) {
                subnodeIndexById_.emplace(subnodeId, SubnodeIndexEntry{nodeIndex, subnodeIndex});
            }
        }
    }
    counts.nodes = generalizedNodes_.size();

    auto fillIndex = [](const auto& values, auto& indexById, std::size_t& indexedCount) {
        for (std::size_t idx = indexedCount; idx < values.size(); ++idx) {
            if (values[idx].id > 0) {
                indexById.emplace(values[idx].id, idx);
            }
        }
        indexedCount = values.size();
    };
    fillIndex(elements_, elementIndexById_, counts.elements);
    fillIndex(loadGroups_, loadGroupIndexById_, counts.loadGroups);
    fillIndex(loads_, loadIndexById_, counts.loads);
    fillIndex(lineLoads_, lineLoadIndexById_, counts.lineLoads);
    fillIndex(surfaceLoads_, surfaceLoadIndexById_, counts.surfaceLoads);
    fillIndex(temperatureLoads_, temperatureLoadIndexById_, counts.temperatureLoads);
    fillIndex(inflationLoads_, inflationLoadIndexById_, counts.inflationLoads);
    fillIndex(constraints_, constraintIndexById_, counts.constraints);
    fillIndex(superElements_, superElementIndexById_, counts.superElements);
    fillIndex(beamElements_, beamElementIndexById_, counts.beamElements);
    return true;
}

void GuiModel::replaceData(const std::vector<GeneralizedNode>& generalizedNodes,
                           const std::vector<Element>& elements,
                           const std::vector<LoadGroup>& loadGroups,
                           const std::vector<PointLoad>& loads,
                           const std::vector<LineLoad>& lineLoads,
                           const std::vector<SurfaceLoad>& surfaceLoads,
                           const std::vector<Constraint>& constraints,
                           const std::vector<SuperElement>& superElements,
                           const std::vector<ItemGroup>& nodeGroups,
                           const std::vector<ItemGroup>& elementGroups,
                           const std::vector<BeamElement>& beamElements,
                           const std::vector<TemperatureLoad>& temperatureLoads,
                           const std::vector<InflationLoad>& inflationLoads) {
    replaceData(std::vector<GeneralizedNode>(generalizedNodes.begin(), generalizedNodes.end()),
                std::vector<Element>(elements.begin(), elements.end()),
                std::vector<LoadGroup>(loadGroups.begin(), loadGroups.end()),
                std::vector<PointLoad>(loads.begin(), loads.end()),
                std::vector<LineLoad>(lineLoads.begin(), lineLoads.end()),
                std::vector<SurfaceLoad>(surfaceLoads.begin(), surfaceLoads.end()),
                std::vector<Constraint>(constraints.begin(), constraints.end()),
                std::vector<SuperElement>(superElements.begin(), superElements.end()),
                std::vector<ItemGroup>(nodeGroups.begin(), nodeGroups.end()),
                std::vector<ItemGroup>(elementGroups.begin(), elementGroups.end()),
                std::vector<BeamElement>(beamElements.begin(), beamElements.end()),
                std::vector<TemperatureLoad>(temperatureLoads.begin(), temperatureLoads.end()),
                std::vector<InflationLoad>(inflationLoads.begin(), inflationLoads.end()));
}

void GuiModel::replaceData(std::vector<GeneralizedNode>&& generalizedNodes,
                           std::vector<Element>&& elements,
                           std::vector<LoadGroup>&& loadGroups,
                           std::vector<PointLoad>&& loads,
                           std::vector<LineLoad>&& lineLoads,
                           std::vector<SurfaceLoad>&& surfaceLoads,
                           std::vector<Constraint>&& constraints,
                           std::vector<SuperElement>&& superElements,
                           std::vector<ItemGroup>&& nodeGroups,
                           std::vector<ItemGroup>&& elementGroups,
                           std::vector<BeamElement>&& beamElements,
                           std::vector<TemperatureLoad>&& temperatureLoads,
                           std::vector<InflationLoad>&& inflationLoads) {
    generalizedNodes_ = std::move(generalizedNodes);
    for (GeneralizedNode& node : generalizedNodes_) {
        if (!std::isfinite(node.density) || node.density < 0.0) {
            node.density = 0.0;
        }
        if (!std::isfinite(node.mass) || node.mass < 0.0f) {
            node.mass = 0.0f;
        }
        syncNodeStorageCoords(node);
        if (isPrimitiveRigidBodyNode(node)) {
            syncPrimitiveMeshVertices(node);
        }
    }
    invalidateLookupCache();

    elements_ = std::move(elements);
    for (Element& element : elements_) {
        element.family = normalizedElementFamily(element.family);
        if (isMembraneElement(element)) {
            element.role = QStringLiteral("Membrane");
            element.restLength = 0.0;
            if (!std::isfinite(element.poissonRatio)) {
                element.poissonRatio = 0.3;
            }
            element.poissonRatio = std::clamp(element.poissonRatio, -0.49, 0.49);
            if (!isValidMembraneMetric(element.referenceMetric)) {
                std::array<double, 3> metric = {0.0, 0.0, 0.0};
                if (membraneMetricFromCoords(preciseCoordsForSubnodes(*this, element.subnodeIds), &metric)) {
                    element.referenceMetric = metric;
                }
            }
            element.membraneBoundarySegment = false;
            element.membraneBoundarySourceElementId = 0;
            element.membraneBoundarySourceStartSubnodeId = 0;
            element.membraneBoundarySourceEndSubnodeId = 0;
        } else {
            if (element.role.trimmed().isEmpty()) {
                element.role = QStringLiteral("Cable");
            }
            element.poissonRatio = 0.3;
            element.referenceMetric = {0.0, 0.0, 0.0};
        }
        normalizeElementMaterial(element);
    }

    loadGroups_ = std::move(loadGroups);
    loads_ = std::move(loads);
    for (PointLoad& load : loads_) {
        if (load.preciseForce.isZero(kEpsilon)
            && load.force.lengthSquared() > static_cast<float>(kEpsilon)) {
            load.preciseForce = toVector3(load.force);
        }
        syncLoadDisplayForce(load);
    }
    lineLoads_ = std::move(lineLoads);
    for (LineLoad& load : lineLoads_) {
        if (load.preciseLoad.isZero(kEpsilon)
            && load.load.lengthSquared() > static_cast<float>(kEpsilon)) {
            load.preciseLoad = toVector3(load.load);
        }
        syncLineLoadDisplayVector(load);
    }
    surfaceLoads_ = std::move(surfaceLoads);
    if (!surfaceLoads_.empty()) {
        // Index the new nodes first: activateReferencedSubnodes otherwise scans every node for
        // every target subnode (seconds for 60k imported pressure loads).
        ensureLookupCache();
    }
    for (SurfaceLoad& load : surfaceLoads_) {
        if (load.preciseLoad.isZero(kEpsilon)
            && load.load.lengthSquared() > static_cast<float>(kEpsilon)) {
            load.preciseLoad = toVector3(load.load);
        }
        syncSurfaceLoadDisplayVector(load);
        rebuildSurfaceLoadGeometryCacheIfNeeded(*this, load);
        activateReferencedSubnodes(load.targetSubnodeIds);
    }
    temperatureLoads_ = std::move(temperatureLoads);
    inflationLoads_ = std::move(inflationLoads);
    constraints_ = std::move(constraints);
    for (Constraint& constraint : constraints_) {
        if (constraint.precisePrescribedTranslation.isZero(kEpsilon)
            && constraint.prescribedTranslation.lengthSquared() > static_cast<float>(kEpsilon)) {
            constraint.precisePrescribedTranslation = toVector3(constraint.prescribedTranslation);
        }
        normalizeSupportPosition(*this, constraint);
        if (constraint.precisePrescribedRotation.isZero(kEpsilon)
            && constraint.prescribedRotation.lengthSquared() > static_cast<float>(kEpsilon)) {
            constraint.precisePrescribedRotation = toVector3(constraint.prescribedRotation);
        }
        syncConstraintDisplayRotation(constraint);
    }
    superElements_ = normalizeSuperElements(*this, std::move(superElements));
    beamElements_ = normalizeBeamElements(*this, std::move(beamElements));
    // Endpoint validation may have built the lookup cache before the new beam
    // vector was installed. Group validation must see the newly loaded beams.
    invalidateLookupCache();
    reconcileBeamNodeDofModes();
    ensureDefaultLoadGroup();
    nodeGroups_ = normalizeGroups(std::move(nodeGroups), QStringLiteral("node"));
    std::vector<ItemGroup> lineElementGroups;
    std::vector<ItemGroup> beamElementGroups;
    lineElementGroups.reserve(elementGroups.size());
    beamElementGroups.reserve(elementGroups.size());
    for (ItemGroup& group : elementGroups) {
        if (group.objectType.trimmed().compare(QStringLiteral("beam"), Qt::CaseInsensitive) == 0
            || group.objectType.trimmed().compare(QStringLiteral("beamElement"), Qt::CaseInsensitive) == 0) {
            beamElementGroups.push_back(std::move(group));
        } else {
            lineElementGroups.push_back(std::move(group));
        }
    }
    lineElementGroups = normalizeGroups(std::move(lineElementGroups), QStringLiteral("element"));
    beamElementGroups = normalizeGroups(std::move(beamElementGroups), QStringLiteral("beam"));
    elementGroups_.reserve(lineElementGroups.size() + beamElementGroups.size());
    elementGroups_ = std::move(lineElementGroups);
    elementGroups_.insert(elementGroups_.end(),
                          std::make_move_iterator(beamElementGroups.begin()),
                          std::make_move_iterator(beamElementGroups.end()));
    std::vector<int> usedElementGroupIds;
    usedElementGroupIds.reserve(elementGroups_.size());
    for (ItemGroup& group : elementGroups_) {
        if (group.id <= 0
            || std::find(usedElementGroupIds.begin(), usedElementGroupIds.end(), group.id) != usedElementGroupIds.end()) {
            int nextId = 1;
            while (std::find(usedElementGroupIds.begin(), usedElementGroupIds.end(), nextId) != usedElementGroupIds.end()) {
                ++nextId;
            }
            group.id = nextId;
        }
        usedElementGroupIds.push_back(group.id);
    }
    clearSolutionGuess();
    syncSelfWeightLoads();
}

const GeneralizedNode* GuiModel::findGeneralizedNode(int nodeId) const noexcept {
    if (ensureLookupCache()) {
        const auto it = nodeIndexById_.find(nodeId);
        return it == nodeIndexById_.end() || it->second >= generalizedNodes_.size()
                   ? nullptr
                   : &generalizedNodes_[it->second];
    }
    const auto it = std::find_if(generalizedNodes_.begin(), generalizedNodes_.end(), [nodeId](const GeneralizedNode& node) {
        return node.id == nodeId;
    });
    return it == generalizedNodes_.end() ? nullptr : &(*it);
}

GeneralizedNode* GuiModel::findGeneralizedNodeMutable(int nodeId) noexcept {
    if (ensureLookupCache()) {
        const auto it = nodeIndexById_.find(nodeId);
        return it == nodeIndexById_.end() || it->second >= generalizedNodes_.size()
                   ? nullptr
                   : &generalizedNodes_[it->second];
    }
    const auto it = std::find_if(generalizedNodes_.begin(), generalizedNodes_.end(), [nodeId](const GeneralizedNode& node) {
        return node.id == nodeId;
    });
    return it == generalizedNodes_.end() ? nullptr : &(*it);
}

const Subnode* GuiModel::findSubnode(int subnodeId) const noexcept {
    if (ensureLookupCache()) {
        const auto it = subnodeIndexById_.find(subnodeId);
        if (it == subnodeIndexById_.end()
            || it->second.nodeIndex >= generalizedNodes_.size()
            || it->second.subnodeIndex >= generalizedNodes_[it->second.nodeIndex].subnodes.size()) {
            return nullptr;
        }
        return &generalizedNodes_[it->second.nodeIndex].subnodes[it->second.subnodeIndex];
    }
    for (const GeneralizedNode& node : generalizedNodes_) {
        const auto it = std::find_if(node.subnodes.begin(), node.subnodes.end(), [subnodeId](const Subnode& subnode) {
            return subnode.id == subnodeId;
        });
        if (it != node.subnodes.end()) {
            return &(*it);
        }
    }
    return nullptr;
}

bool GuiModel::isInteractiveSubnode(int subnodeId) const noexcept {
    if (subnodeId <= 0) {
        return false;
    }
    if (ensureLookupCache()) {
        const auto it = subnodeIndexById_.find(subnodeId);
        if (it == subnodeIndexById_.end()
            || it->second.nodeIndex >= generalizedNodes_.size()
            || it->second.subnodeIndex >= generalizedNodes_[it->second.nodeIndex].subnodes.size()) {
            return false;
        }
        const GeneralizedNode& node = generalizedNodes_[it->second.nodeIndex];
        const Subnode& subnode = node.subnodes[it->second.subnodeIndex];
        return subnode.active || isExternalMeshSelectedSubnode(node, it->second.subnodeIndex);
    }
    for (const GeneralizedNode& node : generalizedNodes_) {
        for (std::size_t idx = 0; idx < node.subnodes.size(); ++idx) {
            const Subnode& subnode = node.subnodes[idx];
            if (subnode.id == subnodeId) {
                return subnode.active || isExternalMeshSelectedSubnode(node, idx);
            }
        }
    }
    return false;
}

QVector<int> GuiModel::interactiveSubnodeIdsForOwner(int ownerId) const {
    QVector<int> ids;
    const GeneralizedNode* node = findGeneralizedNode(ownerId);
    if (node == nullptr) {
        return ids;
    }
    ids.reserve(static_cast<qsizetype>(node->subnodes.size()));
    for (std::size_t idx = 0; idx < node->subnodes.size(); ++idx) {
        const Subnode& subnode = node->subnodes[idx];
        if (subnode.active || isExternalMeshSelectedSubnode(*node, idx)) {
            ids.push_back(subnode.id);
        }
    }
    return ids;
}

const Element* GuiModel::findElement(int elementId) const noexcept {
    if (ensureLookupCache()) {
        const auto it = elementIndexById_.find(elementId);
        return it == elementIndexById_.end() || it->second >= elements_.size()
                   ? nullptr
                   : &elements_[it->second];
    }
    const auto it = std::find_if(elements_.begin(), elements_.end(), [elementId](const Element& element) {
        return element.id == elementId;
    });
    return it == elements_.end() ? nullptr : &(*it);
}

Element* GuiModel::findElementMutable(int elementId) noexcept {
    return const_cast<Element*>(std::as_const(*this).findElement(elementId));
}

const LoadGroup* GuiModel::findLoadGroup(int groupId) const noexcept {
    if (ensureLookupCache()) {
        const auto it = loadGroupIndexById_.find(groupId);
        return it == loadGroupIndexById_.end() || it->second >= loadGroups_.size()
                   ? nullptr
                   : &loadGroups_[it->second];
    }
    const auto it = std::find_if(loadGroups_.begin(), loadGroups_.end(), [groupId](const LoadGroup& group) {
        return group.id == groupId;
    });
    return it == loadGroups_.end() ? nullptr : &(*it);
}

const ItemGroup* GuiModel::findNodeGroup(int groupId) const noexcept {
    const auto it = std::find_if(nodeGroups_.begin(), nodeGroups_.end(), [groupId](const ItemGroup& group) {
        return group.id == groupId;
    });
    return it == nodeGroups_.end() ? nullptr : &(*it);
}

const ItemGroup* GuiModel::findElementGroup(int groupId) const noexcept {
    const auto it = std::find_if(elementGroups_.begin(), elementGroups_.end(), [groupId](const ItemGroup& group) {
        return group.id == groupId
               && group.objectType.trimmed().compare(QStringLiteral("beam"), Qt::CaseInsensitive) != 0;
    });
    return it == elementGroups_.end() ? nullptr : &(*it);
}

const ItemGroup* GuiModel::findBeamElementGroup(int groupId) const noexcept {
    const auto it = std::find_if(elementGroups_.begin(), elementGroups_.end(), [groupId](const ItemGroup& group) {
        return group.id == groupId
               && group.objectType.trimmed().compare(QStringLiteral("beam"), Qt::CaseInsensitive) == 0;
    });
    return it == elementGroups_.end() ? nullptr : &(*it);
}

const PointLoad* GuiModel::findLoad(int loadId) const noexcept {
    if (ensureLookupCache()) {
        const auto it = loadIndexById_.find(loadId);
        return it == loadIndexById_.end() || it->second >= loads_.size()
                   ? nullptr
                   : &loads_[it->second];
    }
    const auto it = std::find_if(loads_.begin(), loads_.end(), [loadId](const PointLoad& load) {
        return load.id == loadId;
    });
    return it == loads_.end() ? nullptr : &(*it);
}

const LineLoad* GuiModel::findLineLoad(int loadId) const noexcept {
    if (ensureLookupCache()) {
        const auto it = lineLoadIndexById_.find(loadId);
        return it == lineLoadIndexById_.end() || it->second >= lineLoads_.size()
                   ? nullptr
                   : &lineLoads_[it->second];
    }
    const auto it = std::find_if(lineLoads_.begin(), lineLoads_.end(), [loadId](const LineLoad& load) {
        return load.id == loadId;
    });
    return it == lineLoads_.end() ? nullptr : &(*it);
}

const SurfaceLoad* GuiModel::findSurfaceLoad(int loadId) const noexcept {
    if (ensureLookupCache()) {
        const auto it = surfaceLoadIndexById_.find(loadId);
        return it == surfaceLoadIndexById_.end() || it->second >= surfaceLoads_.size()
                   ? nullptr
                   : &surfaceLoads_[it->second];
    }
    const auto it = std::find_if(surfaceLoads_.begin(), surfaceLoads_.end(), [loadId](const SurfaceLoad& load) {
        return load.id == loadId;
    });
    return it == surfaceLoads_.end() ? nullptr : &(*it);
}

const TemperatureLoad* GuiModel::findTemperatureLoad(int loadId) const noexcept {
    if (ensureLookupCache()) {
        const auto it = temperatureLoadIndexById_.find(loadId);
        return it == temperatureLoadIndexById_.end() || it->second >= temperatureLoads_.size()
                   ? nullptr
                   : &temperatureLoads_[it->second];
    }
    const auto it =
        std::find_if(temperatureLoads_.begin(), temperatureLoads_.end(), [loadId](const TemperatureLoad& load) {
            return load.id == loadId;
        });
    return it == temperatureLoads_.end() ? nullptr : &(*it);
}

const InflationLoad* GuiModel::findInflationLoad(int loadId) const noexcept {
    if (ensureLookupCache()) {
        const auto it = inflationLoadIndexById_.find(loadId);
        return it == inflationLoadIndexById_.end() || it->second >= inflationLoads_.size()
                   ? nullptr
                   : &inflationLoads_[it->second];
    }
    const auto it =
        std::find_if(inflationLoads_.begin(), inflationLoads_.end(), [loadId](const InflationLoad& load) {
            return load.id == loadId;
        });
    return it == inflationLoads_.end() ? nullptr : &(*it);
}

bool GuiModel::inflationCavityVolume(const std::vector<int>& membraneElementIds,
                                     InflationClosureMode closureMode,
                                     double* volumeOut,
                                     QString* errorMessage) const {
    return inflationCavityVolumeFromModel(*this,
                                          membraneElementIds,
                                          closureMode,
                                          volumeOut,
                                          errorMessage);
}

const Constraint* GuiModel::findConstraint(int constraintId) const noexcept {
    if (ensureLookupCache()) {
        const auto it = constraintIndexById_.find(constraintId);
        return it == constraintIndexById_.end() || it->second >= constraints_.size()
                   ? nullptr
                   : &constraints_[it->second];
    }
    const auto it = std::find_if(constraints_.begin(), constraints_.end(), [constraintId](const Constraint& constraint) {
        return constraint.id == constraintId;
    });
    return it == constraints_.end() ? nullptr : &(*it);
}

const SuperElement* GuiModel::findSuperElement(int superElementId) const noexcept {
    if (ensureLookupCache()) {
        const auto it = superElementIndexById_.find(superElementId);
        return it == superElementIndexById_.end() || it->second >= superElements_.size()
                   ? nullptr
                   : &superElements_[it->second];
    }
    const auto it = std::find_if(superElements_.begin(),
                                 superElements_.end(),
                                 [superElementId](const SuperElement& superElement) {
        return superElement.id == superElementId;
    });
    return it == superElements_.end() ? nullptr : &(*it);
}

const BeamElement* GuiModel::findBeamElement(int beamElementId) const noexcept {
    if (ensureLookupCache()) {
        const auto it = beamElementIndexById_.find(beamElementId);
        return it == beamElementIndexById_.end() || it->second >= beamElements_.size()
                   ? nullptr
                   : &beamElements_[it->second];
    }
    const auto it = std::find_if(beamElements_.begin(),
                                 beamElements_.end(),
                                 [beamElementId](const BeamElement& beamElement) {
        return beamElement.id == beamElementId;
    });
    return it == beamElements_.end() ? nullptr : &(*it);
}

BeamElement* GuiModel::findBeamElementMutable(int beamElementId) noexcept {
    return const_cast<BeamElement*>(std::as_const(*this).findBeamElement(beamElementId));
}

int GuiModel::ownerNodeIdForSubnode(int subnodeId) const noexcept {
    if (ensureLookupCache()) {
        const auto it = subnodeIndexById_.find(subnodeId);
        if (it == subnodeIndexById_.end() || it->second.nodeIndex >= generalizedNodes_.size()) {
            return 0;
        }
        return generalizedNodes_[it->second.nodeIndex].id;
    }
    for (const GeneralizedNode& node : generalizedNodes_) {
        const auto it = std::find_if(node.subnodes.begin(), node.subnodes.end(), [subnodeId](const Subnode& subnode) {
            return subnode.id == subnodeId;
        });
        if (it != node.subnodes.end()) {
            return node.id;
        }
    }
    return 0;
}

int GuiModel::addSingleNode(const QString& nodeName, const QVector3D& coord, float mass, double density) {
    return addSingleNodePrecise(nodeName, toVector3(coord), mass, density);
}

int GuiModel::addSingleNodePrecise(const QString& nodeName,
                                  const gt::math::Vector3& coord,
                                  float mass,
                                  double density) {
    const int nodeId = nextGeneralizedNodeId();
    const int subnodeId = nextSubnodeId();

    GeneralizedNode node;
    node.id = nodeId;
    node.name = nodeName;
    node.kind = QStringLiteral("Single node");
    node.mass = mass;
    node.density = density;
    node.subnodes.push_back(Subnode{subnodeId, QStringLiteral("P1"), toQVector3D(coord), coord, true});
    generalizedNodes_.push_back(node);
    invalidateAutoGroupsAfterAppend(true, true);
    clearSolutionGuess();
    syncSelfWeightLoads();
    return nodeId;
}

int GuiModel::addRingNode(const QString& nodeName,
                          const QVector3D& center,
                          double radius,
                          int segments,
                          const QVector3D& normal,
                          float mass,
                          double density) {
    const int nodeId = nextGeneralizedNodeId();
    const int firstSubnodeId = nextSubnodeId();

    GeneralizedNode node;
    node.id = nodeId;
    node.name = nodeName;
    node.kind = QStringLiteral("Ring");
    node.mass = mass;
    node.density = density;

    QVector3D tangent;
    QVector3D bitangent;
    buildOrthonormalFrame(normal, tangent, bitangent);

    node.subnodes.push_back(Subnode{firstSubnodeId, QStringLiteral("C"), center, toVector3(center), true});
    int subnodeId = firstSubnodeId + 1;
    const int segmentCount = std::max(3, segments);
    for (int idx = 0; idx < segmentCount; ++idx) {
        const double angle = (2.0 * std::numbers::pi * static_cast<double>(idx)) / static_cast<double>(segmentCount);
        const QVector3D offset =
            static_cast<float>(radius * std::cos(angle)) * tangent +
            static_cast<float>(radius * std::sin(angle)) * bitangent;
        node.subnodes.push_back(Subnode{subnodeId++,
                                        QStringLiteral("P%1").arg(idx + 1),
                                        center + offset,
                                        toVector3(center + offset),
                                        true});
    }
    rebuildPrimitiveMesh(node);

    generalizedNodes_.push_back(node);
    invalidateAutoGroups(true, true);
    clearSolutionGuess();
    syncSelfWeightLoads();
    return nodeId;
}

int GuiModel::addTriangleNode(const QString& nodeName,
                              const QVector3D& vertex1,
                              const QVector3D& vertex2,
                              const QVector3D& vertex3,
                              float mass,
                              double density) {
    const int nodeId = nextGeneralizedNodeId();
    const int firstSubnodeId = nextSubnodeId();

    GeneralizedNode node;
    node.id = nodeId;
    node.name = nodeName;
    node.kind = QStringLiteral("Triangle Plate");
    node.mass = mass;
    node.density = density;
    node.subnodes.push_back(Subnode{firstSubnodeId + 0, QStringLiteral("P1"), vertex1, toVector3(vertex1), true});
    node.subnodes.push_back(Subnode{firstSubnodeId + 1, QStringLiteral("P2"), vertex2, toVector3(vertex2), true});
    node.subnodes.push_back(Subnode{firstSubnodeId + 2, QStringLiteral("P3"), vertex3, toVector3(vertex3), true});
    rebuildPrimitiveMesh(node);

    generalizedNodes_.push_back(node);
    invalidateAutoGroups(true, true);
    clearSolutionGuess();
    syncSelfWeightLoads();
    return nodeId;
}

int GuiModel::addCuboidNode(const QString& nodeName,
                            const QVector3D& center,
                            double length,
                            double width,
                            double height,
                            float mass,
                            double density) {
    const int nodeId = nextGeneralizedNodeId();
    const float hx = static_cast<float>(length * 0.5);
    const float hy = static_cast<float>(width * 0.5);
    const float hz = static_cast<float>(height * 0.5);

    static const std::vector<QVector3D> offsets = {
        {-1.0f, -1.0f, -1.0f}, {1.0f, -1.0f, -1.0f}, {1.0f, 1.0f, -1.0f}, {-1.0f, 1.0f, -1.0f},
        {-1.0f, -1.0f, 1.0f},  {1.0f, -1.0f, 1.0f},  {1.0f, 1.0f, 1.0f},  {-1.0f, 1.0f, 1.0f}
    };

    GeneralizedNode node;
    node.id = nodeId;
    node.name = nodeName;
    node.kind = QStringLiteral("Cuboid");
    node.mass = mass;
    node.density = density;

    int subnodeId = nextSubnodeId();
    for (int idx = 0; idx < static_cast<int>(offsets.size()); ++idx) {
        const QVector3D offset(offsets[idx].x() * hx, offsets[idx].y() * hy, offsets[idx].z() * hz);
        node.subnodes.push_back(Subnode{subnodeId++,
                                        QStringLiteral("S%1").arg(idx + 1),
                                        center + offset,
                                        toVector3(center + offset),
                                        true});
    }
    rebuildPrimitiveMesh(node);

    generalizedNodes_.push_back(node);
    invalidateAutoGroups(true, true);
    clearSolutionGuess();
    syncSelfWeightLoads();
    return nodeId;
}

int GuiModel::addPrismNode(const QString& nodeName,
                           const QVector3D& baseCenter,
                           int sides,
                           double bottomRadius,
                           double topRadius,
                           double height,
                           float mass,
                           double density) {
    const int nodeId = nextGeneralizedNodeId();
    const int firstSubnodeId = nextSubnodeId();
    const int sideCount = std::max(3, sides);
    const double bottomR = std::max(bottomRadius, 0.0);
    const double topR = std::max(topRadius, 0.0);

    GeneralizedNode node;
    node.id = nodeId;
    node.name = nodeName;
    if (topR <= kEpsilon) {
        node.kind = QStringLiteral("Pyramid");
    } else if (std::abs(bottomR - topR) <= kEpsilon) {
        node.kind = QStringLiteral("Prism");
    } else {
        node.kind = QStringLiteral("Frustum");
    }
    node.mass = mass;
    node.density = density;

    int subnodeId = firstSubnodeId;
    for (int idx = 0; idx < sideCount; ++idx) {
        const double angle = (2.0 * std::numbers::pi * static_cast<double>(idx)) / static_cast<double>(sideCount);
        const QVector3D offset(static_cast<float>(bottomR * std::cos(angle)),
                               static_cast<float>(bottomR * std::sin(angle)),
                               0.0f);
        node.subnodes.push_back(Subnode{subnodeId++,
                                        QStringLiteral("B%1").arg(idx + 1),
                                        baseCenter + offset,
                                        toVector3(baseCenter + offset),
                                        true});
    }

    const QVector3D topCenter = baseCenter + QVector3D(0.0f, 0.0f, static_cast<float>(height));
    if (topR <= kEpsilon) {
        node.subnodes.push_back(Subnode{subnodeId++, QStringLiteral("Apex"), topCenter, toVector3(topCenter), true});
    } else {
        for (int idx = 0; idx < sideCount; ++idx) {
            const double angle = (2.0 * std::numbers::pi * static_cast<double>(idx)) / static_cast<double>(sideCount);
            const QVector3D offset(static_cast<float>(topR * std::cos(angle)),
                                   static_cast<float>(topR * std::sin(angle)),
                                   0.0f);
            node.subnodes.push_back(Subnode{subnodeId++,
                                            QStringLiteral("T%1").arg(idx + 1),
                                            topCenter + offset,
                                            toVector3(topCenter + offset),
                                            true});
        }
    }
    rebuildPrimitiveMesh(node);

    generalizedNodes_.push_back(node);
    invalidateAutoGroups(true, true);
    clearSolutionGuess();
    syncSelfWeightLoads();
    return nodeId;
}

int GuiModel::addCylinderNode(const QString& nodeName,
                              const QVector3D& baseCenter,
                              double radius,
                              double height,
                              int segments,
                              float mass,
                              double density) {
    const int nodeId = nextGeneralizedNodeId();
    const int firstSubnodeId = nextSubnodeId();
    const int segmentCount = std::max(3, segments);
    const double r = std::max(radius, 0.0);
    const QVector3D topCenter = baseCenter + QVector3D(0.0f, 0.0f, static_cast<float>(height));

    GeneralizedNode node;
    node.id = nodeId;
    node.name = nodeName;
    node.kind = QStringLiteral("Cylinder");
    node.mass = mass;
    node.density = density;
    node.subnodes.push_back(Subnode{firstSubnodeId + 0, QStringLiteral("B"), baseCenter, toVector3(baseCenter), true});
    node.subnodes.push_back(Subnode{firstSubnodeId + 1, QStringLiteral("T"), topCenter, toVector3(topCenter), true});

    int subnodeId = firstSubnodeId + 2;
    for (int idx = 0; idx < segmentCount; ++idx) {
        const double angle = (2.0 * std::numbers::pi * static_cast<double>(idx)) / static_cast<double>(segmentCount);
        const QVector3D radialOffset(static_cast<float>(r * std::cos(angle)),
                                     static_cast<float>(r * std::sin(angle)),
                                     0.0f);
        node.subnodes.push_back(Subnode{subnodeId++,
                                        QStringLiteral("B%1").arg(idx + 1),
                                        baseCenter + radialOffset,
                                        toVector3(baseCenter + radialOffset),
                                        true});
        node.subnodes.push_back(Subnode{subnodeId++,
                                        QStringLiteral("T%1").arg(idx + 1),
                                        topCenter + radialOffset,
                                        toVector3(topCenter + radialOffset),
                                        true});
    }
    rebuildPrimitiveMesh(node);

    generalizedNodes_.push_back(node);
    invalidateAutoGroups(true, true);
    clearSolutionGuess();
    syncSelfWeightLoads();
    return nodeId;
}

int GuiModel::addConeNode(const QString& nodeName,
                          const QVector3D& baseCenter,
                          double baseRadius,
                          double height,
                          int segments,
                          float mass,
                          double density) {
    const int nodeId = nextGeneralizedNodeId();
    const int firstSubnodeId = nextSubnodeId();
    const int segmentCount = std::max(3, segments);
    const double r = std::max(baseRadius, 0.0);
    const QVector3D apex = baseCenter + QVector3D(0.0f, 0.0f, static_cast<float>(height));

    GeneralizedNode node;
    node.id = nodeId;
    node.name = nodeName;
    node.kind = QStringLiteral("Cone");
    node.mass = mass;
    node.density = density;
    node.subnodes.push_back(Subnode{firstSubnodeId + 0, QStringLiteral("Base"), baseCenter, toVector3(baseCenter), true});
    node.subnodes.push_back(Subnode{firstSubnodeId + 1, QStringLiteral("Apex"), apex, toVector3(apex), true});

    int subnodeId = firstSubnodeId + 2;
    for (int idx = 0; idx < segmentCount; ++idx) {
        const double angle = (2.0 * std::numbers::pi * static_cast<double>(idx)) / static_cast<double>(segmentCount);
        const QVector3D radialOffset(static_cast<float>(r * std::cos(angle)),
                                     static_cast<float>(r * std::sin(angle)),
                                     0.0f);
        node.subnodes.push_back(Subnode{subnodeId++,
                                        QStringLiteral("P%1").arg(idx + 1),
                                        baseCenter + radialOffset,
                                        toVector3(baseCenter + radialOffset),
                                        true});
    }
    rebuildPrimitiveMesh(node);

    generalizedNodes_.push_back(node);
    invalidateAutoGroups(true, true);
    clearSolutionGuess();
    syncSelfWeightLoads();
    return nodeId;
}

int GuiModel::addSphereNode(const QString& nodeName,
                            const QVector3D& center,
                            double radius,
                            int latitudeSegments,
                            int longitudeSegments,
                            float mass,
                            double density) {
    const int nodeId = nextGeneralizedNodeId();
    const int firstSubnodeId = nextSubnodeId();
    const int latCount = std::max(2, latitudeSegments);
    const int lonCount = std::max(3, longitudeSegments);
    const double r = std::max(radius, 0.0);

    GeneralizedNode node;
    node.id = nodeId;
    node.name = nodeName;
    node.kind = QStringLiteral("Sphere");
    node.mass = mass;
    node.density = density;
    node.subnodes.push_back(Subnode{firstSubnodeId + 0, QStringLiteral("C"), center, toVector3(center), true});
    node.subnodes.push_back(Subnode{firstSubnodeId + 1,
                                    QStringLiteral("North"),
                                    center + QVector3D(0.0f, 0.0f, static_cast<float>(r)),
                                    toVector3(center + QVector3D(0.0f, 0.0f, static_cast<float>(r))),
                                    true});
    node.subnodes.push_back(Subnode{firstSubnodeId + 2,
                                    QStringLiteral("South"),
                                    center + QVector3D(0.0f, 0.0f, static_cast<float>(-r)),
                                    toVector3(center + QVector3D(0.0f, 0.0f, static_cast<float>(-r))),
                                    true});

    int subnodeId = firstSubnodeId + 3;
    for (int latIdx = 1; latIdx < latCount; ++latIdx) {
        const double phi = std::numbers::pi * static_cast<double>(latIdx) / static_cast<double>(latCount);
        const double sinPhi = std::sin(phi);
        const double cosPhi = std::cos(phi);
        for (int lonIdx = 0; lonIdx < lonCount; ++lonIdx) {
            const double theta = (2.0 * std::numbers::pi * static_cast<double>(lonIdx)) / static_cast<double>(lonCount);
            const QVector3D offset(static_cast<float>(r * sinPhi * std::cos(theta)),
                                   static_cast<float>(r * sinPhi * std::sin(theta)),
                                   static_cast<float>(r * cosPhi));
            node.subnodes.push_back(Subnode{subnodeId++,
                                            QStringLiteral("L%1-%2").arg(latIdx).arg(lonIdx + 1),
                                            center + offset,
                                            toVector3(center + offset),
                                            true});
        }
    }
    rebuildPrimitiveMesh(node);

    generalizedNodes_.push_back(node);
    invalidateAutoGroups(true, true);
    clearSolutionGuess();
    syncSelfWeightLoads();
    return nodeId;
}

int GuiModel::addStlNode(const QString& nodeName,
                         const QString& sourceFile,
                         const std::vector<QVector3D>& anchorPoints,
                         const std::vector<QVector3D>& meshVertices,
                         const std::vector<std::array<int, 3>>& meshFaces,
                         const std::vector<QVector3D>& candidatePoints,
                         const std::vector<bool>& selectedAnchorMask,
                         float mass,
                         double density) {
    const int nodeId = nextGeneralizedNodeId();
    int subnodeId = nextSubnodeId();

    GeneralizedNode node;
    node.id = nodeId;
    node.name = nodeName;
    node.kind = QStringLiteral("STL");
    node.mass = mass;
    node.density = density;
    node.sourceFile = sourceFile;
    node.meshVertices = meshVertices;
    node.meshFaces = meshFaces;
    node.candidatePoints = candidatePoints.empty() ? anchorPoints : candidatePoints;
    node.selectedAnchorMask = normalizeStlSelectionMask(node.candidatePoints, selectedAnchorMask, anchorPoints);

    for (std::size_t idx = 0; idx < node.candidatePoints.size(); ++idx) {
        node.subnodes.push_back(Subnode{
            subnodeId++,
            stlSubnodeName(static_cast<int>(idx)),
            node.candidatePoints[idx],
            toVector3(node.candidatePoints[idx]),
            false});
    }

    generalizedNodes_.push_back(std::move(node));
    invalidateAutoGroups(true, true);
    clearSolutionGuess();
    syncSelfWeightLoads();
    return nodeId;
}

int GuiModel::addMeshSolidNode(const QString& nodeName,
                               const QString& kind,
                               const std::vector<QVector3D>& meshVertices,
                               const std::vector<std::array<int, 3>>& meshFaces,
                               const std::vector<Subnode>& anchors,
                               float mass,
                               double density,
                               const std::vector<int>& meshFaceGroups) {
    if (meshVertices.size() < 3 || meshFaces.empty() || anchors.empty()) {
        return 0;
    }
    const int nodeId = nextGeneralizedNodeId();
    int subnodeId = nextSubnodeId();

    GeneralizedNode node;
    node.id = nodeId;
    node.name = nodeName;
    node.kind = kind.trimmed().isEmpty() ? QStringLiteral("Solid body") : kind.trimmed();
    node.mass = mass;
    node.density = density;
    node.meshVertices = meshVertices;
    node.meshFaces = meshFaces;
    if (meshFaceGroups.size() == meshFaces.size()) {
        node.meshFaceGroups = meshFaceGroups;
    }
    node.subnodes.reserve(anchors.size());
    node.candidatePoints.reserve(anchors.size());
    node.selectedAnchorMask.reserve(anchors.size());
    for (std::size_t idx = 0; idx < anchors.size(); ++idx) {
        const Subnode& anchor = anchors[idx];
        Subnode subnode;
        subnode.id = subnodeId++;
        subnode.name = anchor.name.trimmed().isEmpty() ? QStringLiteral("S%1").arg(idx + 1) : anchor.name;
        // 以双精度坐标为准；调用方只给了 QVector3D 时 preciseLocalCoord 为零向量。
        const bool hasPrecise = anchor.preciseLocalCoord.squaredNorm() > 0.0
                                || anchor.localCoord.lengthSquared() <= 0.0f;
        subnode.preciseLocalCoord = hasPrecise ? anchor.preciseLocalCoord : toVector3(anchor.localCoord);
        subnode.localCoord = toQVector3D(subnode.preciseLocalCoord);
        subnode.active = anchor.active;
        node.subnodes.push_back(subnode);
        node.candidatePoints.push_back(subnode.localCoord);
        node.selectedAnchorMask.push_back(anchor.active);
    }

    generalizedNodes_.push_back(std::move(node));
    invalidateAutoGroups(true, true);
    clearSolutionGuess();
    syncSelfWeightLoads();
    return nodeId;
}

bool GuiModel::replaceMeshSolidGeometry(int nodeId,
                                        const std::vector<QVector3D>& meshVertices,
                                        const std::vector<std::array<int, 3>>& meshFaces,
                                        const std::vector<int>& meshFaceGroups,
                                        const std::vector<gt::math::Vector3>& subnodeCoords,
                                        const std::vector<Subnode>& additions,
                                        const std::vector<int>& deactivateIds,
                                        const QJsonObject& geometryLink,
                                        QString* errorMessage) {
    GeneralizedNode* node = findGeneralizedNodeMutable(nodeId);
    if (node == nullptr) {
        setError(errorMessage, QStringLiteral("找不到该刚体。"));
        return false;
    }
    const bool linkedPrimitive = isPrimitiveRigidBodyNode(*node) && !node->geometryLink.isEmpty() && !geometryLink.isEmpty();
    if (!hasExternalRigidMesh(*node) && !linkedPrimitive) {
        setError(errorMessage, QStringLiteral("该节点不是网格实体刚体。"));
        return false;
    }
    if (meshVertices.size() < 3 || meshFaces.empty() || subnodeCoords.size() != node->subnodes.size()) {
        setError(errorMessage, QStringLiteral("新的网格或子节点坐标不完整。"));
        return false;
    }
    for (const gt::math::Vector3& coord : subnodeCoords) {
        if (!coord.allFinite()) {
            setError(errorMessage, QStringLiteral("子节点坐标无效。"));
            return false;
        }
    }
    // 仅在实体真正改形后转为通用网格刚体，避免按旧基本体规则重新生成表面。
    if (linkedPrimitive) node->kind = QStringLiteral("Solid body");
    node->meshVertices = meshVertices;
    node->meshFaces = meshFaces;
    node->meshParts = {};
    node->meshFaceGroups = meshFaceGroups.size() == meshFaces.size() ? meshFaceGroups : std::vector<int>{};
    std::vector<bool> mask = node->selectedAnchorMask;
    mask.resize(node->subnodes.size(), false);
    for (std::size_t idx = 0; idx < node->subnodes.size(); ++idx) {
        node->subnodes[idx].preciseLocalCoord = subnodeCoords[idx];
        syncSubnodeDisplayCoord(node->subnodes[idx]);
    }
    int subnodeId = nextSubnodeId();
    for (const Subnode& addition : additions) {
        if (!addition.preciseLocalCoord.allFinite()) {
            continue;
        }
        Subnode subnode;
        subnode.id = subnodeId++;
        subnode.name = addition.name.trimmed().isEmpty() ? QStringLiteral("S%1").arg(node->subnodes.size() + 1) : addition.name.trimmed();
        subnode.preciseLocalCoord = addition.preciseLocalCoord;
        syncSubnodeDisplayCoord(subnode);
        subnode.active = true;
        node->subnodes.push_back(subnode);
        mask.push_back(true);
    }
    node->selectedAnchorMask = mask;
    node->candidatePoints.clear();
    node->candidatePoints.reserve(node->subnodes.size());
    for (const Subnode& subnode : node->subnodes) {
        node->candidatePoints.push_back(subnode.localCoord);
    }
    node->geometryLink = geometryLink;
    if (!deactivateIds.empty()) {
        setSubnodesActive(deactivateIds, false);
    }
    invalidateAutoGroups(true, true);
    clearSolutionGuess();
    syncSelfWeightLoads();
    return true;
}

bool GuiModel::setGeometryLink(int nodeId, const QJsonObject& geometryLink) {
    GeneralizedNode* node = findGeneralizedNodeMutable(nodeId);
    if (node == nullptr) {
        return false;
    }
    node->geometryLink = geometryLink;
    return true;
}

int GuiModel::transferSubnodes(int fromNodeId, int toNodeId, const std::vector<int>& subnodeIds) {
    GeneralizedNode* from = findGeneralizedNodeMutable(fromNodeId);
    GeneralizedNode* to = findGeneralizedNodeMutable(toNodeId);
    if (from == nullptr || to == nullptr || from == to || subnodeIds.empty()) {
        return 0;
    }
    const std::unordered_set<int> ids(subnodeIds.begin(), subnodeIds.end());
    std::vector<Subnode> remaining;
    std::vector<bool> remainingMask;
    std::vector<Subnode> moved;
    for (std::size_t idx = 0; idx < from->subnodes.size(); ++idx) {
        if (ids.contains(from->subnodes[idx].id)) {
            moved.push_back(from->subnodes[idx]);
        } else {
            remaining.push_back(from->subnodes[idx]);
            remainingMask.push_back(idx < from->selectedAnchorMask.size() ? from->selectedAnchorMask[idx] : true);
        }
    }
    if (moved.empty()) {
        return 0;
    }
    const auto rebuildCandidates = [](GeneralizedNode& node) {
        node.candidatePoints.clear();
        for (const Subnode& subnode : node.subnodes) {
            node.candidatePoints.push_back(subnode.localCoord);
        }
    };
    from->subnodes = std::move(remaining);
    from->selectedAnchorMask = std::move(remainingMask);
    if (hasExternalRigidMesh(*from)) {
        rebuildCandidates(*from);
    }
    to->selectedAnchorMask.resize(to->subnodes.size(), true);
    for (const Subnode& subnode : moved) {
        to->subnodes.push_back(subnode);
        to->selectedAnchorMask.push_back(true);
    }
    if (hasExternalRigidMesh(*to)) {
        rebuildCandidates(*to);
    }
    invalidateLookupCache();
    invalidateAutoGroups(true, true);
    clearSolutionGuess();
    syncSelfWeightLoads();
    return static_cast<int>(moved.size());
}

bool GuiModel::canEditSubnodesOf(int nodeId, QString* reason) const {
    const GeneralizedNode* node = findGeneralizedNode(nodeId);
    if (node == nullptr) {
        setError(reason, QStringLiteral("找不到该节点。"));
        return false;
    }
    if (node->kind.trimmed().compare(QStringLiteral("Single node"), Qt::CaseInsensitive) == 0) {
        setError(reason, QStringLiteral("单节点只有一个点，不是刚体，不能增删子节点。"));
        return false;
    }
    if (!node->realJoint.isEmpty()) {
        setError(reason, QStringLiteral("真实节点的子节点由连接关系自动生成，不能手动增删。"));
        return false;
    }
    if (!isPrimitiveRigidBodyNode(*node) && !hasExternalRigidMesh(*node)) {
        setError(reason, QStringLiteral("该节点没有实体外形，不能增删子节点。"));
        return false;
    }
    return true;
}

int GuiModel::addSubnodeToGeneralizedNode(int nodeId,
                                          const QString& name,
                                          const gt::math::Vector3& coord,
                                          QString* errorMessage) {
    if (!canEditSubnodesOf(nodeId, errorMessage)) {
        return 0;
    }
    if (!std::isfinite(coord.x()) || !std::isfinite(coord.y()) || !std::isfinite(coord.z())) {
        setError(errorMessage, QStringLiteral("子节点坐标无效。"));
        return 0;
    }
    const int subnodeId = nextSubnodeId();
    GeneralizedNode* node = findGeneralizedNodeMutable(nodeId);
    if (node == nullptr) {
        return 0;
    }
    if (isPrimitiveRigidBodyNode(*node)) {
        // 基本形体的网格顶点就是子节点，多一个子节点会破坏网格；先冻结当前网格，转为
        // 网格与子节点相互独立的实体刚体。
        syncPrimitiveMeshVertices(*node);
        if (node->meshVertices.size() < 3 || node->meshFaces.empty()) {
            setError(errorMessage, QStringLiteral("该基本形体缺少网格外形，无法转换为实体刚体。"));
            return 0;
        }
        node->kind = QStringLiteral("Solid body");
        node->candidatePoints.clear();
        node->selectedAnchorMask.clear();
        for (const Subnode& subnode : node->subnodes) {
            node->candidatePoints.push_back(subnode.localCoord);
            node->selectedAnchorMask.push_back(subnode.active);
        }
    }

    Subnode subnode;
    subnode.id = subnodeId;
    subnode.name = name.trimmed().isEmpty() ? QStringLiteral("S%1").arg(node->subnodes.size() + 1) : name.trimmed();
    subnode.preciseLocalCoord = coord;
    subnode.localCoord = toQVector3D(coord);
    subnode.active = true;
    const bool externalMesh = hasExternalRigidMesh(*node);
    if (externalMesh) {
        // candidatePoints/selectedAnchorMask 与子节点逐一对应。
        node->candidatePoints.resize(node->subnodes.size());
        for (std::size_t idx = 0; idx < node->subnodes.size(); ++idx) {
            node->candidatePoints[idx] = node->subnodes[idx].localCoord;
        }
        node->selectedAnchorMask.resize(node->subnodes.size(), false);
    }
    node->subnodes.push_back(subnode);
    if (externalMesh) {
        node->candidatePoints.push_back(subnode.localCoord);
        node->selectedAnchorMask.push_back(true);
    }
    invalidateAutoGroups(true, true);
    clearSolutionGuess();
    syncSelfWeightLoads();
    return subnodeId;
}

SubnodeDependencySummary GuiModel::subnodeDependencies(const std::vector<int>& subnodeIds) const {
    SubnodeDependencySummary summary;
    const std::unordered_set<int> ids(subnodeIds.begin(), subnodeIds.end());
    const auto referencesAny = [&ids](const std::vector<int>& refs) {
        return std::any_of(refs.begin(), refs.end(), [&ids](int id) { return ids.contains(id); });
    };
    for (const Element& element : elements_) {
        if (!referencesAny(element.subnodeIds)) {
            continue;
        }
        if (isMembraneElement(element)) {
            ++summary.membraneElements;
        } else if (isContactElement(element)) {
            ++summary.contactElements;
        } else {
            ++summary.lineElements;
        }
    }
    for (const BeamElement& beam : beamElements_) {
        if (ids.contains(beam.startSubnodeId) || ids.contains(beam.endSubnodeId)) {
            ++summary.beamElements;
        }
    }
    for (const SuperElement& superElement : superElements_) {
        if (referencesAny(superElement.subnodeIds)) {
            ++summary.superElements;
        }
    }
    for (const Constraint& constraint : constraints_) {
        if (referencesAny(constraint.subnodeIds)) {
            ++summary.constraints;
        }
    }
    for (const PointLoad& load : loads_) {
        if (ids.contains(load.targetSubnodeId)) {
            ++summary.loads;
        }
    }
    for (const SurfaceLoad& load : surfaceLoads_) {
        if (referencesAny(load.targetSubnodeIds) || referencesAny(load.projectedHullSubnodeIds)) {
            ++summary.loads;
        }
    }
    return summary;
}

int GuiModel::setSubnodesActive(const std::vector<int>& subnodeIds, bool active) {
    const std::unordered_set<int> ids(subnodeIds.begin(), subnodeIds.end());
    std::vector<int> changedIds;
    for (GeneralizedNode& node : generalizedNodes_) {
        const bool externalMesh = hasExternalRigidMesh(node);
        if (externalMesh && node.selectedAnchorMask.size() < node.subnodes.size()) {
            node.selectedAnchorMask.resize(node.subnodes.size(), false);
        }
        for (std::size_t idx = 0; idx < node.subnodes.size(); ++idx) {
            Subnode& subnode = node.subnodes[idx];
            if (!ids.contains(subnode.id)) {
                continue;
            }
            const bool wasInteractive = subnode.active || isExternalMeshSelectedSubnode(node, idx);
            subnode.active = active;
            if (externalMesh) {
                node.selectedAnchorMask[idx] = active;
            }
            if (wasInteractive != active) {
                changedIds.push_back(subnode.id);
            }
        }
    }
    if (changedIds.empty()) {
        return 0;
    }
    if (!active) {
        removeItemsReferencingSubnodes(changedIds);
        reconcileBeamNodeDofModes();
    }
    invalidateAutoGroups(true, true);
    clearSolutionGuess();
    syncSelfWeightLoads();
    return static_cast<int>(changedIds.size());
}

int GuiModel::addElement(const QString& elementName,
                         int subnodeIdA,
                         int subnodeIdB,
                         int analysisType,
                         const QString& role,
                         double stiffness,
                         double restLength,
                         double forceValue,
                         double rhoOverE,
                         QString* errorMessage) {
    return addElement(elementName,
                      std::vector<int>{subnodeIdA, subnodeIdB},
                      analysisType,
                      role,
                      stiffness,
                      restLength,
                      forceValue,
                      rhoOverE,
                      errorMessage);
}

int GuiModel::addElement(const QString& elementName,
                         const std::vector<int>& subnodeIds,
                         int analysisType,
                         const QString& role,
                         double stiffness,
                         double restLength,
                         double forceValue,
                         double rhoOverE,
                         QString* errorMessage) {
    if (errorMessage != nullptr) {
        errorMessage->clear();
    }
    if (!validateLineElementSubnodeIds(*this, subnodeIds, errorMessage)) {
        return 0;
    }
    const std::vector<int> normalizedIds = normalizedElementIds(*this, subnodeIds);
    if (normalizedIds.size() < 2) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("Cannot create line element: subnodeIds must reference at least two distinct existing subnodes.");
        }
        return 0;
    }

    const QString normalizedRole = normalizedLineElementRole(role);
    if (isStrutRole(normalizedRole)
        && normalizedIds.size() != 2) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("Cannot create line element: Strut elements must reference exactly two subnodes.");
        }
        return 0;
    }
    const double computedRestLength = (analysisType == 1 && restLength <= 0.0)
                                          ? sequenceLength(normalizedIds)
                                          : restLength;
    if (analysisType == 1 && computedRestLength <= 0.0) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("Cannot create line element: type1 rest length could not be computed from the selected subnodes.");
        }
        return 0;
    }

    Element element;
    element.id = nextElementId();
    element.name = elementName;
    element.family = QStringLiteral("line");
    element.analysisType = analysisType;
    element.role = normalizedRole;
    element.subnodeIds = normalizedIds;
    element.forceValue = forceValue;
    element.stiffness = stiffness;
    element.restLength = computedRestLength;
    element.rhoOverE = std::max(0.0, rhoOverE);
    normalizeLineElementMaterial(element);
    activateReferencedSubnodes(normalizedIds);
    elements_.push_back(element);
    invalidateAutoGroupsAfterAppend(false, true);
    clearSolutionGuess();
    syncSelfWeightLoads();
    return element.id;
}

int GuiModel::addContactElement(const QString& elementName,
                                int subnodeIdA,
                                int subnodeIdB,
                                double stiffness,
                                double contactDistance,
                                double activationDistance,
                                double smoothWidth,
                                double dampingRatio,
                                const QString& contactMode,
                                QString* errorMessage) {
    if (errorMessage != nullptr) {
        errorMessage->clear();
    }
    const std::vector<int> subnodeIds{subnodeIdA, subnodeIdB};
    if (!validateLineElementSubnodeIds(*this, subnodeIds, errorMessage)) {
        return 0;
    }
    const std::vector<int> normalizedIds = normalizedElementIds(*this, subnodeIds);
    if (normalizedIds.size() != 2 || normalizedIds[0] == normalizedIds[1]) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("接触单元需要两个不同的有效节点。");
        }
        return 0;
    }
    if (!(stiffness > 0.0) || !std::isfinite(stiffness)) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("接触单元刚度必须为正。");
        }
        return 0;
    }

    Element element;
    element.id = nextElementId();
    element.name = elementName;
    element.family = QStringLiteral("contact");
    element.analysisType = 1;
    element.role = QStringLiteral("接触");
    element.subnodeIds = normalizedIds;
    element.stiffness = stiffness;
    element.contactDistance = std::max(0.0, contactDistance);
    element.contactActivationDistance =
        std::isfinite(activationDistance) ? activationDistance : 0.0;
    element.contactSmoothWidth = std::max(1.0e-12, smoothWidth);
    element.contactDampingRatio =
        std::isfinite(dampingRatio) ? std::clamp(dampingRatio, 0.0, 5.0) : 0.0;
    element.contactMode = normalizedContactMode(contactMode);
    normalizeElementMaterial(element);
    activateReferencedSubnodes(normalizedIds);
    elements_.push_back(element);
    invalidateAutoGroups(false, true);
    clearSolutionGuess();
    return element.id;
}

bool GuiModel::updateContactElement(int elementId,
                                    int subnodeIdA,
                                    int subnodeIdB,
                                    double stiffness,
                                    double contactDistance,
                                    double activationDistance,
                                    double smoothWidth,
                                    double dampingRatio,
                                    const QString& contactMode,
                                    QString* errorMessage) {
    if (errorMessage != nullptr) {
        errorMessage->clear();
    }
    Element* target = nullptr;
    for (Element& element : elements_) {
        if (element.id == elementId) {
            target = &element;
            break;
        }
    }
    if (target == nullptr || !isContactElement(*target)) {
        setError(errorMessage, QStringLiteral("接触单元不存在，无法更新。"));
        return false;
    }
    const std::vector<int> subnodeIds{subnodeIdA, subnodeIdB};
    if (!validateLineElementSubnodeIds(*this, subnodeIds, errorMessage)) {
        return false;
    }
    const std::vector<int> normalizedIds = normalizedElementIds(*this, subnodeIds);
    if (normalizedIds.size() != 2 || normalizedIds[0] == normalizedIds[1]) {
        setError(errorMessage, QStringLiteral("接触单元需要两个不同的有效节点。"));
        return false;
    }
    if (!(stiffness > 0.0) || !std::isfinite(stiffness)) {
        setError(errorMessage, QStringLiteral("接触单元刚度必须为正。"));
        return false;
    }

    target->subnodeIds = normalizedIds;
    target->stiffness = stiffness;
    target->contactDistance = std::max(0.0, contactDistance);
    target->contactActivationDistance =
        std::isfinite(activationDistance) ? activationDistance : 0.0;
    target->contactSmoothWidth = std::max(1.0e-12, smoothWidth);
    target->contactDampingRatio =
        std::isfinite(dampingRatio) ? std::clamp(dampingRatio, 0.0, 5.0) : 0.0;
    target->contactMode = normalizedContactMode(contactMode);
    normalizeElementMaterial(*target);
    activateReferencedSubnodes(normalizedIds);
    invalidateAutoGroups(false, true);
    clearSolutionGuess();
    return true;
}

int GuiModel::updateContactElementsBatch(const std::vector<int>& elementIds,
                                         const ContactElementBatchUpdate& update,
                                         int* failedCount) {
    if (failedCount != nullptr) {
        *failedCount = 0;
    }
    if (elementIds.empty()) {
        return 0;
    }

    const bool invalidUpdate =
        (update.overwriteDistance
         && (!std::isfinite(update.contactDistance) || update.contactDistance < 0.0))
        || (update.overwriteStiffness
            && (!std::isfinite(update.stiffness) || !(update.stiffness > 0.0)))
        || (update.overwriteDampingRatio
            && (!std::isfinite(update.contactDampingRatio)
                || update.contactDampingRatio < 0.0
                || update.contactDampingRatio > 5.0))
        || (update.overwriteActivationDistance
            && !std::isfinite(update.contactActivationDistance))
        || (update.overwriteSmoothWidth
            && (!std::isfinite(update.contactSmoothWidth)
                || !(update.contactSmoothWidth > 0.0)));
    if (invalidUpdate) {
        if (failedCount != nullptr) {
            *failedCount = static_cast<int>(elementIds.size());
        }
        return 0;
    }

    std::unordered_map<int, std::size_t> elementIndexById;
    elementIndexById.reserve(elements_.size());
    for (std::size_t idx = 0; idx < elements_.size(); ++idx) {
        elementIndexById.emplace(elements_[idx].id, idx);
    }

    int updatedCount = 0;
    int failed = 0;
    std::unordered_set<int> visitedIds;
    visitedIds.reserve(elementIds.size());
    for (int elementId : elementIds) {
        if (!visitedIds.insert(elementId).second) {
            continue;
        }
        const auto it = elementIndexById.find(elementId);
        if (it == elementIndexById.end()) {
            ++failed;
            continue;
        }
        Element& element = elements_[it->second];
        if (!isContactElement(element)) {
            ++failed;
            continue;
        }
        if (update.overwriteMode) {
            element.contactMode = normalizedContactMode(update.contactMode);
        }
        if (update.overwriteDistance) {
            element.contactDistance = update.contactDistance;
        }
        if (update.overwriteStiffness) {
            element.stiffness = update.stiffness;
        }
        if (update.overwriteDampingRatio) {
            element.contactDampingRatio = update.contactDampingRatio;
        }
        if (update.overwriteActivationDistance) {
            element.contactActivationDistance = update.contactActivationDistance;
        }
        if (update.overwriteSmoothWidth) {
            element.contactSmoothWidth = update.contactSmoothWidth;
        }
        normalizeElementMaterial(element);
        ++updatedCount;
    }

    if (updatedCount > 0) {
        invalidateAutoGroups(false, true);
        clearSolutionGuess();
    }
    if (failedCount != nullptr) {
        *failedCount = failed;
    }
    return updatedCount;
}

int GuiModel::addMembraneElement(const QString& elementName,
                                 const std::vector<int>& subnodeIds,
                                 int analysisType,
                                 double stiffness,
                                 double forceValue,
                                 double poissonRatio,
                                 const std::array<double, 3>& referenceMetric,
                                 double rhoOverE,
                                 double elasticModulus,
                                 double thickness,
                                 double density,
                                 QString* errorMessage) {
    if (errorMessage != nullptr) {
        errorMessage->clear();
    }
    if (!validateElementSubnodeIdsExist(*this, subnodeIds, QStringLiteral("membrane"), errorMessage)) {
        return 0;
    }
    const std::vector<int> normalizedIds = normalizedElementIds(*this, subnodeIds);
    if (normalizedIds.size() != 3) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("Cannot create membrane element: subnodeIds must reference exactly three existing subnodes.");
        }
        return 0;
    }

    std::array<double, 3> metric = referenceMetric;
    if (!isValidMembraneMetric(metric)
        && !membraneMetricFromCoords(preciseCoordsForSubnodes(*this, normalizedIds), &metric)) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("Cannot create membrane element: reference metric is invalid.");
        }
        return 0;
    }

    Element element;
    element.id = nextElementId();
    element.name = elementName;
    element.family = QStringLiteral("membrane");
    element.analysisType = analysisType;
    element.role = QStringLiteral("Membrane");
    element.subnodeIds = normalizedIds;
    element.forceValue = forceValue;
    element.stiffness = stiffness;
    element.restLength = 0.0;
    element.rhoOverE = std::max(0.0, rhoOverE);
    element.elasticModulus = elasticModulus;
    element.thickness = thickness;
    element.density = density;
    element.poissonRatio = std::clamp(poissonRatio, -0.49, 0.49);
    element.referenceMetric = metric;
    normalizeElementMaterial(element);
    activateReferencedSubnodes(normalizedIds);
    elements_.push_back(element);
    invalidateAutoGroupsAfterAppend(false, true);
    clearSolutionGuess();
    syncSelfWeightLoads();
    return element.id;
}

int GuiModel::addLoadGroup(const QString& groupName, bool autoGenerated) {
    LoadGroup group;
    group.id = nextLoadGroupId();
    group.name = groupName;
    group.autoGenerated = autoGenerated;
    loadGroups_.push_back(group);
    ensureDefaultLoadGroup();
    clearSolutionGuess();
    return group.id;
}

int GuiModel::addPointLoad(const QString& loadName,
                           int targetSubnodeId,
                           int groupId,
                           const QVector3D& force) {
    PointLoad load;
    load.id = nextLoadId();
    load.name = loadName;
    load.targetSubnodeId = targetSubnodeId;
    load.groupId = groupId;
    load.force = force;
    load.preciseForce = toVector3(force);
    activateReferencedSubnode(targetSubnodeId);
    loads_.push_back(load);
    clearSolutionGuess();
    return load.id;
}

int GuiModel::addLineLoad(const QString& loadName,
                          LineLoadTargetKind targetKind,
                          int targetElementId,
                          int groupId,
                          const QVector3D& loadVector,
                          QString* errorMessage) {
    if (const LoadGroup* group = findLoadGroup(groupId); group == nullptr || group->autoGenerated) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("请选择有效的荷载组。");
        }
        return 0;
    }

    double referenceLength = 0.0;
    if (targetKind == LineLoadTargetKind::BeamElement) {
        const BeamElement* beam = findBeamElement(targetElementId);
        if (beam == nullptr || !beam->enabled) {
            if (errorMessage != nullptr) {
                *errorMessage = QStringLiteral("请选择有效的梁。");
            }
            return 0;
        }
        referenceLength = (beam->referenceEnd - beam->referenceStart).norm();
        if (!(referenceLength > kEpsilon)) {
            const Subnode* a = findSubnode(beam->startSubnodeId);
            const Subnode* b = findSubnode(beam->endSubnodeId);
            if (a != nullptr && b != nullptr) {
                referenceLength = (b->preciseLocalCoord - a->preciseLocalCoord).norm();
            }
        }
    } else {
        const Element* element = findElement(targetElementId);
        if (element == nullptr || !isLineElement(*element)) {
            if (errorMessage != nullptr) {
                *errorMessage = QStringLiteral("请选择有效的线单元。");
            }
            return 0;
        }
        referenceLength = lineElementLengthPrecise(*element);
    }
    if (!(referenceLength > kEpsilon)) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("目标单元长度无效，无法创建线荷载。");
        }
        return 0;
    }

    LineLoad load;
    load.id = nextLineLoadId();
    load.name = loadName;
    load.groupId = groupId;
    load.targetKind = targetKind;
    load.targetElementId = targetElementId;
    load.load = loadVector;
    load.preciseLoad = toVector3(loadVector);
    load.referenceLength = referenceLength;
    lineLoads_.push_back(load);
    clearSolutionGuess();
    return load.id;
}

int GuiModel::addFittedSurfaceLoad(const QString& loadName,
                                   const std::vector<int>& targetSubnodeIds,
                                   int groupId,
                                   const QVector3D& loadVector,
                                   QString* errorMessage) {
    if (const LoadGroup* group = findLoadGroup(groupId); group == nullptr || group->autoGenerated) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("请选择有效的荷载组。");
        }
        return 0;
    }

    FittedSurfaceGeometry geometry;
    if (!fitSurfaceGeometryFromSubnodes(*this, targetSubnodeIds, &geometry, errorMessage)) {
        return 0;
    }

    SurfaceLoad load;
    load.id = nextSurfaceLoadId();
    load.name = loadName;
    load.groupId = groupId;
    load.targetSubnodeIds = targetSubnodeIds;
    std::sort(load.targetSubnodeIds.begin(), load.targetSubnodeIds.end());
    load.targetSubnodeIds.erase(std::unique(load.targetSubnodeIds.begin(), load.targetSubnodeIds.end()),
                                load.targetSubnodeIds.end());
    load.load = loadVector;
    load.preciseLoad = toVector3(loadVector);
    load.fittedPlaneOrigin = geometry.origin;
    load.fittedPlaneNormal = geometry.normal;
    load.fittedPlaneAxisU = geometry.axisU;
    load.fittedPlaneAxisV = geometry.axisV;
    load.projectedHullSubnodeIds = geometry.hullSubnodeIds;
    load.referenceArea = geometry.area;
    load.fitRms = geometry.rms;
    activateReferencedSubnodes(load.targetSubnodeIds);
    surfaceLoads_.push_back(load);
    clearSolutionGuess();
    return load.id;
}

int GuiModel::addTemperatureLoad(const QString& loadName,
                                 const std::vector<TemperatureLoadTarget>& targets,
                                 int groupId,
                                 double deltaTemperature,
                                 double thermalExpansionCoefficient,
                                 QString* errorMessage) {
    if (const LoadGroup* group = findLoadGroup(groupId); group == nullptr || group->autoGenerated) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("Please select a valid load group.");
        }
        return 0;
    }
    if (!std::isfinite(deltaTemperature) || !std::isfinite(thermalExpansionCoefficient)) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("Temperature load parameters must be finite.");
        }
        return 0;
    }
    const double thermalStrain = deltaTemperature * thermalExpansionCoefficient;
    if (!(1.0 + thermalStrain > kEpsilon)) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("Temperature load is invalid because 1 + alpha*dT must be positive.");
        }
        return 0;
    }

    std::vector<TemperatureLoadTarget> validTargets;
    validTargets.reserve(targets.size());
    std::set<std::pair<int, int>> seen;
    for (const TemperatureLoadTarget& target : targets) {
        if (target.elementId <= 0) {
            continue;
        }
        if (target.kind == TemperatureLoadTargetKind::BeamElement) {
            const BeamElement* beam = findBeamElement(target.elementId);
            if (beam == nullptr || !beam->enabled) {
                continue;
            }
        } else {
            const Element* element = findElement(target.elementId);
            if (element == nullptr || !isLineElement(*element) || element->analysisType != 1) {
                continue;
            }
        }
        const auto key = std::make_pair(static_cast<int>(target.kind), target.elementId);
        if (seen.insert(key).second) {
            validTargets.push_back(target);
        }
    }
    if (validTargets.empty()) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("Temperature load requires at least one type1 line element or enabled beam element.");
        }
        return 0;
    }

    TemperatureLoad load;
    load.id = nextTemperatureLoadId();
    load.name = loadName;
    load.groupId = groupId;
    load.targets = std::move(validTargets);
    load.deltaTemperature = deltaTemperature;
    load.thermalExpansionCoefficient = thermalExpansionCoefficient;
    temperatureLoads_.push_back(std::move(load));
    clearSolutionGuess();
    return temperatureLoads_.back().id;
}

int GuiModel::addInflationLoad(const QString& loadName,
                               const std::vector<int>& targetMembraneElementIds,
                               int groupId,
                               InflationPressureMode pressureMode,
                               double initialGaugePressure,
                               double externalPressure,
                               double referenceVolume,
                               double gasTemperature,
                               double volumeRegularization,
                               InflationClosureMode closureMode,
                               bool reverseDirection,
                               QString* errorMessage) {
    if (const LoadGroup* group = findLoadGroup(groupId); group == nullptr || group->autoGenerated) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("充气荷载需要有效的用户荷载组。");
        }
        return 0;
    }
    if (!std::isfinite(initialGaugePressure)
        || !std::isfinite(externalPressure)
        || !std::isfinite(referenceVolume)
        || !std::isfinite(gasTemperature)
        || !std::isfinite(volumeRegularization)) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("充气荷载参数必须是有限数值。");
        }
        return 0;
    }
    std::vector<int> validElementIds;
    validElementIds.reserve(targetMembraneElementIds.size());
    std::unordered_set<int> seen;
    for (int elementId : targetMembraneElementIds) {
        if (elementId <= 0 || !seen.insert(elementId).second) {
            continue;
        }
        const Element* element = findElement(elementId);
        if (element == nullptr || !isMembraneElement(*element) || element->analysisType != 1
            || element->subnodeIds.size() != 3) {
            continue;
        }
        validElementIds.push_back(elementId);
    }
    if (validElementIds.empty()) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("充气荷载至少需要一个 type1 三角膜单元。");
        }
        return 0;
    }
    double detectedReferenceVolume = 0.0;
    if (!inflationCavityVolumeFromModel(*this,
                                        validElementIds,
                                        closureMode,
                                        &detectedReferenceVolume,
                                        errorMessage)) {
        return 0;
    }

    if (referenceVolume < 0.0) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("充气荷载的参考体积不能为负数。");
        }
        return 0;
    }
    if (volumeRegularization < 0.0) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("充气荷载的体积正则化参数不能为负数。");
        }
        return 0;
    }
    const double normalizedReferenceVolume =
        referenceVolume > kEpsilon ? referenceVolume : detectedReferenceVolume;
    const double normalizedRegularization =
        volumeRegularization > 0.0
            ? volumeRegularization
            : (pressureMode == InflationPressureMode::SealedGas
                   ? std::max(1.0e-12, normalizedReferenceVolume * 1.0e-6)
                   : 0.0);
    if (pressureMode == InflationPressureMode::SealedGas) {
        if (!(externalPressure + initialGaugePressure > kEpsilon)) {
            if (errorMessage != nullptr) {
                *errorMessage = QStringLiteral("封闭气体荷载要求初始绝对内压大于 0。");
            }
            return 0;
        }
        if (!(normalizedReferenceVolume > kEpsilon)) {
            if (errorMessage != nullptr) {
                *errorMessage = QStringLiteral("封闭气体荷载要求参考体积大于 0。");
            }
            return 0;
        }
        if (!(gasTemperature > kEpsilon)) {
            if (errorMessage != nullptr) {
                *errorMessage = QStringLiteral("封闭气体荷载要求气体温度大于 0 K。");
            }
            return 0;
        }
    }

    InflationLoad load;
    load.id = nextInflationLoadId();
    load.name = loadName;
    load.groupId = groupId;
    load.targetMembraneElementIds = std::move(validElementIds);
    load.pressureMode = pressureMode;
    load.initialGaugePressure = initialGaugePressure;
    load.externalPressure = externalPressure;
    load.referenceVolume = normalizedReferenceVolume;
    load.gasTemperature = gasTemperature;
    load.volumeRegularization = normalizedRegularization;
    load.closureMode = closureMode;
    load.reverseDirection = reverseDirection;
    inflationLoads_.push_back(std::move(load));
    clearSolutionGuess();
    return inflationLoads_.back().id;
}

void GuiModel::replaceLoadData(const std::vector<LoadGroup>& loadGroups,
                               const std::vector<PointLoad>& loads,
                               const std::vector<LineLoad>& lineLoads,
                               const std::vector<SurfaceLoad>& surfaceLoads,
                               bool clearGuess,
                               const std::vector<TemperatureLoad>& temperatureLoads,
                               const std::vector<InflationLoad>& inflationLoads) {
    loadGroups_ = loadGroups;
    loads_ = loads;
    for (PointLoad& load : loads_) {
        activateReferencedSubnode(load.targetSubnodeId);
        if (load.preciseForce.isZero(kEpsilon)
            && load.force.lengthSquared() > static_cast<float>(kEpsilon)) {
            load.preciseForce = toVector3(load.force);
        }
        syncLoadDisplayForce(load);
    }
    lineLoads_ = lineLoads;
    for (LineLoad& load : lineLoads_) {
        if (load.preciseLoad.isZero(kEpsilon)
            && load.load.lengthSquared() > static_cast<float>(kEpsilon)) {
            load.preciseLoad = toVector3(load.load);
        }
        syncLineLoadDisplayVector(load);
    }
    surfaceLoads_ = surfaceLoads;
    for (SurfaceLoad& load : surfaceLoads_) {
        if (load.preciseLoad.isZero(kEpsilon)
            && load.load.lengthSquared() > static_cast<float>(kEpsilon)) {
            load.preciseLoad = toVector3(load.load);
        }
        syncSurfaceLoadDisplayVector(load);
        activateReferencedSubnodes(load.targetSubnodeIds);
    }
    temperatureLoads_ = temperatureLoads;
    inflationLoads_ = inflationLoads;
    invalidateLookupCache();
    ensureDefaultLoadGroup();
    syncSelfWeightLoads();
    if (clearGuess) {
        clearSolutionGuess();
    }
}

int GuiModel::addSupportConstraint(const QString& constraintName,
                                   int targetSubnodeId,
                                   const std::array<bool, 3>& fixedTranslations,
                                   const QVector3D& prescribedTranslation,
                                   const std::array<bool, 3>& fixedRotations,
                                   const QVector3D& prescribedRotation) {
    Constraint constraint;
    constraint.id = nextConstraintId();
    constraint.name = constraintName;
    constraint.type = QStringLiteral("Support");
    constraint.subnodeIds = {targetSubnodeId};
    constraint.fixedTranslations = fixedTranslations;
    constraint.prescribedTranslation = prescribedTranslation;
    constraint.precisePrescribedTranslation = toVector3(prescribedTranslation);
    constraint.fixedRotations = fixedRotations;
    constraint.prescribedRotation = prescribedRotation;
    constraint.precisePrescribedRotation = toVector3(prescribedRotation);
    activateReferencedSubnode(targetSubnodeId);
    normalizeSupportPosition(*this, constraint);
    constraints_.push_back(constraint);
    clearSolutionGuess();
    return constraint.id;
}

JointStiffness JointStiffness::forType(const QString& type) const {
    const QString key = type.trimmed().toLower();
    const bool slide = key == QStringLiteral("prismatic") || key == QStringLiteral("cylindrical");
    const bool rotate = key == QStringLiteral("revolute") || key == QStringLiteral("cylindrical")
                        || key == QStringLiteral("spherical");
    return {slide && std::isfinite(sliding) && sliding > 0.0 ? sliding : 0.0,
            rotate && std::isfinite(rotational) && rotational > 0.0 ? rotational : 0.0};
}

int GuiModel::addSphericalConstraint(const QString& constraintName,
                                     int subnodeIdA,
                                     int subnodeIdB,
                                     JointStiffness stiffness) {
    Constraint constraint;
    constraint.id = nextConstraintId();
    constraint.name = constraintName;
    constraint.type = QStringLiteral("Spherical");
    constraint.stiffness = stiffness.forType(constraint.type);
    constraint.subnodeIds = {subnodeIdA, subnodeIdB};
    activateReferencedSubnodes(constraint.subnodeIds);
    constraints_.push_back(constraint);
    clearSolutionGuess();
    return constraint.id;
}

int GuiModel::addRevoluteConstraint(const QString& constraintName,
                                    const std::vector<int>& subnodeIds,
                                    JointStiffness stiffness) {
    Constraint constraint;
    constraint.id = nextConstraintId();
    constraint.name = constraintName;
    constraint.type = QStringLiteral("Revolute");
    constraint.stiffness = stiffness.forType(constraint.type);
    constraint.subnodeIds = normalizedConstraintIds(subnodeIds);
    activateReferencedSubnodes(constraint.subnodeIds);
    constraints_.push_back(constraint);
    clearSolutionGuess();
    return constraint.id;
}

int GuiModel::addCylindricalConstraint(const QString& constraintName,
                                       const std::vector<int>& subnodeIds,
                                       JointStiffness stiffness) {
    Constraint constraint;
    constraint.id = nextConstraintId();
    constraint.name = constraintName;
    constraint.type = QStringLiteral("Cylindrical");
    constraint.stiffness = stiffness.forType(constraint.type);
    constraint.subnodeIds = normalizedConstraintIds(subnodeIds);
    constraint.ratio = computeConstraintRatio(*this, constraint.subnodeIds);
    activateReferencedSubnodes(constraint.subnodeIds);
    constraints_.push_back(constraint);
    clearSolutionGuess();
    return constraint.id;
}

int GuiModel::addPrismaticConstraint(const QString& constraintName,
                                     const std::vector<int>& subnodeIds,
                                     JointStiffness stiffness) {
    Constraint constraint;
    constraint.id = nextConstraintId();
    constraint.name = constraintName;
    constraint.type = QStringLiteral("Prismatic");
    constraint.stiffness = stiffness.forType(constraint.type);
    constraint.subnodeIds = normalizedConstraintIds(subnodeIds);
    constraint.ratio = computeConstraintRatio(*this, constraint.subnodeIds);
    activateReferencedSubnodes(constraint.subnodeIds);
    constraints_.push_back(constraint);
    clearSolutionGuess();
    return constraint.id;
}

int GuiModel::addSuperElement(const QString& name,
                              const std::vector<int>& subnodeIds,
                              const std::vector<gt::math::Vector3>& referenceCoords,
                              const gt::math::Matrix& stiffnessMatrix,
                              bool enabled) {
    const std::vector<int> normalizedIds = normalizedSuperElementSubnodeIds(*this, subnodeIds);
    if (normalizedIds.empty()) {
        return 0;
    }
    const int expectedSize = 3 * static_cast<int>(normalizedIds.size());
    if (stiffnessMatrix.rows() != expectedSize
        || stiffnessMatrix.cols() != expectedSize
        || !isFiniteMatrix(stiffnessMatrix)) {
        return 0;
    }

    std::vector<gt::math::Vector3> normalizedRefs = referenceCoords;
    bool validReferences = normalizedRefs.size() == normalizedIds.size();
    if (validReferences) {
        for (const gt::math::Vector3& coord : normalizedRefs) {
            if (!isFiniteVector3(coord)) {
                validReferences = false;
                break;
            }
        }
    }
    if (!validReferences) {
        normalizedRefs = superElementReferenceCoordsFromModel(*this, normalizedIds);
    }

    SuperElement superElement;
    superElement.id = nextSuperElementId();
    superElement.name = name.trimmed().isEmpty()
                            ? QStringLiteral("Super Element %1").arg(superElement.id)
                            : name.trimmed();
    superElement.subnodeIds = normalizedIds;
    superElement.referenceCoords = std::move(normalizedRefs);
    superElement.stiffnessMatrix = stiffnessMatrix;
    superElement.enabled = enabled;
    activateReferencedSubnodes(superElement.subnodeIds);
    superElements_.push_back(std::move(superElement));
    clearSolutionGuess();
    return superElements_.back().id;
}

int GuiModel::addBeamElement(const QString& name,
                             int startSubnodeId,
                             int endSubnodeId,
                             double elasticModulus,
                             double area,
                             double inertiaY,
                             double inertiaZ,
                             double torsionConstant,
                             double density,
                             double poissonRatio,
                             bool enabled,
                             const gt::math::Vector3& localYHint) {
    if (!isValidBeamEndpointPair(*this, startSubnodeId, endSubnodeId)) {
        return 0;
    }
    const Subnode* startSubnode = findSubnode(startSubnodeId);
    const Subnode* endSubnode = findSubnode(endSubnodeId);
    if (startSubnode == nullptr || endSubnode == nullptr) {
        return 0;
    }

    BeamElement beamElement;
    beamElement.id = nextBeamElementId();
    beamElement.name = name.trimmed().isEmpty()
                           ? QStringLiteral("Beam %1").arg(beamElement.id)
                           : name.trimmed();
    beamElement.startSubnodeId = startSubnodeId;
    beamElement.endSubnodeId = endSubnodeId;
    beamElement.referenceStart = startSubnode->preciseLocalCoord;
    beamElement.referenceEnd = endSubnode->preciseLocalCoord;
    beamElement.localYHint = localYHint;
    beamElement.elasticModulus = elasticModulus;
    beamElement.area = area;
    beamElement.inertiaY = inertiaY;
    beamElement.inertiaZ = inertiaZ;
    beamElement.torsionConstant = torsionConstant;
    beamElement.density = density;
    beamElement.poissonRatio = poissonRatio;
    beamElement.enabled = enabled;
    beamElement.sectionLibraryKind = beamElement.sectionLibraryKind.trimmed().toLower();
    beamElement.sectionName = beamElement.sectionName.trimmed();
    std::vector<BeamElement> normalized = normalizeBeamElements(*this, {beamElement});
    if (normalized.empty()) {
        // A rejected beam must not use up a bulk id (item-by-item adds leave no gap).
        if (bulkMutationDepth_ > 0 && bulkNextBeamElementId_ == beamElement.id + 1) {
            --bulkNextBeamElementId_;
        }
        return 0;
    }
    activateReferencedSubnodes({startSubnodeId, endSubnodeId});
    beamElements_.push_back(std::move(normalized.front()));
    if (bulkMutationDepth_ > 0) {
        // A full reconcile scans every node per beam (O(n^2) for ring-beam
        // templates); an appended beam can only switch on its own endpoints.
        if (beamElements_.back().enabled) {
            for (int subnodeId : {startSubnodeId, endSubnodeId}) {
                GeneralizedNode* owner = findGeneralizedNodeMutable(ownerNodeIdForSubnode(subnodeId));
                if (owner != nullptr
                    && owner->kind.trimmed().compare(QStringLiteral("Single node"), Qt::CaseInsensitive) == 0
                    && owner->subnodes.size() == 1) {
                    owner->rotationalDofsEnabled = true;
                }
            }
        }
    } else {
        reconcileBeamNodeDofModes();
    }
    clearSolutionGuess();
    syncSelfWeightLoads();
    return beamElements_.back().id;
}

bool GuiModel::updateSubnode(int subnodeId, const QString& name, const QVector3D& coord, bool active) {
    for (GeneralizedNode& node : generalizedNodes_) {
        for (std::size_t idx = 0; idx < node.subnodes.size(); ++idx) {
            Subnode& subnode = node.subnodes[idx];
            if (subnode.id != subnodeId) {
                continue;
            }
            subnode.name = name;
            subnode.localCoord = coord;
            subnode.preciseLocalCoord = toVector3(coord);
            subnode.active = active;
            if (hasExternalRigidMesh(node) && idx < node.candidatePoints.size()) {
                node.candidatePoints[idx] = coord;
                if (node.selectedAnchorMask.size() < node.candidatePoints.size()) {
                    node.selectedAnchorMask.resize(node.candidatePoints.size(), false);
                }
            }
            syncPrimitiveMeshVertices(node);
            invalidateAutoGroups(true, true);
            clearSolutionGuess();
            syncSelfWeightLoads();
            return true;
        }
    }
    return false;
}

bool GuiModel::updateSubnode(int subnodeId,
                             const QString& name,
                             const gt::math::Vector3& coord,
                             bool active) {
    for (GeneralizedNode& node : generalizedNodes_) {
        for (std::size_t idx = 0; idx < node.subnodes.size(); ++idx) {
            Subnode& subnode = node.subnodes[idx];
            if (subnode.id != subnodeId) {
                continue;
            }
            subnode.name = name;
            subnode.localCoord = toQVector3D(coord);
            subnode.preciseLocalCoord = coord;
            subnode.active = active;
            if (hasExternalRigidMesh(node) && idx < node.candidatePoints.size()) {
                node.candidatePoints[idx] = subnode.localCoord;
                if (node.selectedAnchorMask.size() < node.candidatePoints.size()) {
                    node.selectedAnchorMask.resize(node.candidatePoints.size(), false);
                }
            }
            syncPrimitiveMeshVertices(node);
            invalidateAutoGroups(true, true);
            clearSolutionGuess();
            syncSelfWeightLoads();
            return true;
        }
    }
    return false;
}

bool GuiModel::updateElement(int elementId,
                             int analysisType,
                             const QString& role,
                             double stiffness,
                             double restLength,
                             double forceValue,
                             double rhoOverE) {
    for (Element& element : elements_) {
        if (element.id != elementId) {
            continue;
        }
        if (!isLineElement(element) || isAxialSpring(element) || role.trimmed()=="Spring") {
            return false;
        }
        const QString normalizedRole = normalizedLineElementRole(role);
        if (isStrutRole(normalizedRole)
            && element.subnodeIds.size() != 2) {
            return false;
        }
        const Element previous = element;
        element.family = QStringLiteral("line");
        element.analysisType = analysisType;
        element.role = normalizedRole;
        const bool hasExplicitMaterial =
            element.elasticModulus > 0.0
            && std::isfinite(element.elasticModulus)
            && element.area > 0.0
            && std::isfinite(element.area);
        if (!hasExplicitMaterial) {
            element.stiffness = stiffness;
            element.rhoOverE = std::max(0.0, rhoOverE);
        }
        element.restLength = (analysisType == 1 && restLength <= 0.0)
                                 ? lineElementLengthPrecise(element)
                                 : restLength;
        element.forceValue = forceValue;
        normalizeLineElementMaterial(element);
        bool removedTemperatureTargets = false;
        if (element.analysisType != 1) {
            std::erase_if(temperatureLoads_, [elementId, &removedTemperatureTargets](TemperatureLoad& load) {
                const auto removed = std::erase_if(load.targets, [elementId](const TemperatureLoadTarget& target) {
                    return target.kind == TemperatureLoadTargetKind::LineElement
                           && target.elementId == elementId;
                });
                removedTemperatureTargets = removedTemperatureTargets || removed > 0;
                return load.targets.empty();
            });
        }
        if (removedTemperatureTargets || !sameLineEquilibriumParameters(previous, element)) {
            clearSolutionGuess();
        }
        syncSelfWeightLoads();
        return true;
    }
    return false;
}

bool GuiModel::updateElementMaterial(int elementId,
                                     double elasticModulus,
                                     double area,
                                     double density) {
    Element* found = findElementMutable(elementId);
    if (found == nullptr || !isLineElement(*found) || isAxialSpring(*found)) {
        return false;
    }
    Element& element = *found;
    const Element previous = element;
    const bool sectionMaterialChanged =
        materialValueChanged(element.elasticModulus, elasticModulus)
        || materialValueChanged(element.area, area);
    element.elasticModulus = elasticModulus;
    element.area = area;
    element.density = density;
    // Explicit zero must not be restored from the legacy rho/E fallback.
    element.rhoOverE = 0.0;
    if (sectionMaterialChanged) {
        clearLineSection(element);
    }
    normalizeLineElementMaterial(element);
    if (!sameLineEquilibriumParameters(previous, element)) {
        clearSolutionGuess();
    }
    syncSelfWeightLoads();
    return true;
}

bool GuiModel::updateElementFriction(int elementId,
                                     bool frictionEnabled,
                                     const std::vector<double>& wrapAngles) {
    for (Element& element : elements_) {
        if (element.id != elementId) {
            continue;
        }
        if (!isLineElement(element)) {
            return false;
        }
        const Element previous = element;
        element.frictionEnabled = frictionEnabled;
        element.frictionWrapAngles = wrapAngles;
        normalizeLineElementMaterial(element);
        if (!sameLineEquilibriumParameters(previous, element)) {
            clearSolutionGuess();
        }
        return true;
    }
    return false;
}

int GuiModel::updateLineElementsBatch(const std::vector<int>& elementIds,
                                      const LineElementBatchUpdate& update,
                                      int* failedCount,
                                      std::vector<int>* updatedElementIds) {
    if (failedCount != nullptr) {
        *failedCount = 0;
    }
    if (updatedElementIds != nullptr) {
        updatedElementIds->clear();
        updatedElementIds->reserve(elementIds.size());
    }
    if (elementIds.empty()) {
        return 0;
    }

    std::unordered_map<int, std::size_t> elementIndexById;
    elementIndexById.reserve(elements_.size());
    for (std::size_t idx = 0; idx < elements_.size(); ++idx) {
        elementIndexById.emplace(elements_[idx].id, idx);
    }

    int updatedCount = 0;
    int failed = 0;
    bool clearGuess = false;
    for (int elementId : elementIds) {
        const auto it = elementIndexById.find(elementId);
        if (it == elementIndexById.end()) {
            ++failed;
            continue;
        }

        Element& element = elements_[it->second];
        if (!isLineElement(element) || isAxialSpring(element) || (update.overwriteRole && update.role.trimmed()=="Spring")) {
            ++failed;
            continue;
        }

        const QString requestedRole = update.overwriteRole ? update.role : element.role;
        const QString normalizedRole = normalizedLineElementRole(requestedRole);
        if (isStrutRole(normalizedRole)
            && element.subnodeIds.size() != 2) {
            ++failed;
            continue;
        }
        const int targetAnalysisType = update.overwriteAnalysisType ? update.analysisType : element.analysisType;
        double computedRestLength = 0.0;
        if (update.overwriteInitialStrain && targetAnalysisType != 1) {
            ++failed;
            continue;
        }
        if (update.overwriteInitialStrain) {
            double length;
            if (update.overwriteSection && update.sectionParameters.contains("pulleyRadius")) {
                auto candidate = element;
                candidate.sectionParameters = update.sectionParameters;
                length = lineElementLengthPrecise(candidate);
            } else {
                length = lineElementLengthPrecise(element);
            }
            computedRestLength = restLengthFromInitialStrain(length, update.initialStrain);
            if (computedRestLength <= 0.0) {
                ++failed;
                continue;
            }
        }

        const Element previous = element;
        element.family = QStringLiteral("line");
        if (update.overwriteAnalysisType) {
            element.analysisType = update.analysisType;
        }
        if (update.overwriteRole) {
            element.role = normalizedRole;
        } else if (element.role.trimmed().isEmpty()) {
            element.role = QStringLiteral("Cable");
        }
        const bool clearStaleSection =
            !update.overwriteSection
            && ((update.overwriteElasticModulus && materialValueChanged(element.elasticModulus, update.elasticModulus))
                || (update.overwriteArea && materialValueChanged(element.area, update.area)));
        if (update.overwriteElasticModulus) {
            element.elasticModulus = update.elasticModulus;
        }
        if (update.overwriteArea) {
            element.area = update.area;
        }
        if (update.overwriteDensity) {
            element.density = update.density;
        }
        if (update.overwriteFrictionEnabled) {
            element.frictionEnabled = update.frictionEnabled;
        }
        if (update.overwriteFrictionWrapAngles) {
            element.frictionWrapAngles = update.frictionWrapAngles;
        }
        if (update.overwriteSection) {
            element.sectionLibraryKind = update.sectionLibraryKind.trimmed().toLower();
            element.sectionName = update.sectionName.trimmed();
            element.sectionParameters = retainPulleyParameters(element.sectionParameters, update.sectionParameters);
        } else if (clearStaleSection) {
            clearLineSection(element);
        }

        const bool hasExplicitMaterial =
            element.elasticModulus > 0.0
            && std::isfinite(element.elasticModulus)
            && element.area > 0.0
            && std::isfinite(element.area);
        if (update.overwriteStiffness && !hasExplicitMaterial) {
            element.stiffness = update.stiffness;
        }
        if (update.overwriteRhoOverE && !hasExplicitMaterial) {
            element.rhoOverE = std::max(0.0, update.rhoOverE);
        }
        if (update.overwriteInitialStrain && element.analysisType == 1) {
            element.restLength = computedRestLength;
        } else if (update.overwriteRestLength) {
            element.restLength = (element.analysisType == 1 && update.restLength <= 0.0)
                                     ? lineElementLengthPrecise(element)
                                     : update.restLength;
        } else if (element.analysisType == 1 && element.restLength <= 0.0) {
            element.restLength = lineElementLengthPrecise(element);
        }
        if (update.overwriteForceValue) {
            element.forceValue = update.forceValue;
        }

        if (update.overwriteDensity) {
            // Explicit density, including zero, takes precedence over the
            // legacy rho/E fallback used when loading older models.
            element.rhoOverE = 0.0;
        }
        normalizeLineElementMaterial(element);
        clearGuess = clearGuess || !sameLineEquilibriumParameters(previous, element);
        if (updatedElementIds != nullptr) {
            updatedElementIds->push_back(element.id);
        }
        ++updatedCount;
    }

    if (updatedCount > 0) {
        std::erase_if(temperatureLoads_, [this, &clearGuess](TemperatureLoad& load) {
            const auto removed = std::erase_if(load.targets, [this](const TemperatureLoadTarget& target) {
                return target.kind == TemperatureLoadTargetKind::LineElement
                       && !isSupportedTemperatureLineElement(findElement(target.elementId));
            });
            clearGuess = clearGuess || removed > 0;
            return load.targets.empty();
        });
        if (clearGuess) {
            clearSolutionGuess();
        }
        syncSelfWeightLoads();
    }
    if (failedCount != nullptr) {
        *failedCount = failed;
    }
    return updatedCount;
}

std::vector<int> GuiModel::divideCableElement(int elementId, int segmentCount) {
    if (segmentCount < 2) {
        return {};
    }

    const Element* sourceElement = findElement(elementId);
    if (sourceElement == nullptr
        || isMembraneElement(*sourceElement)
        || sourceElement->role.trimmed().compare(QStringLiteral("Strut"), Qt::CaseInsensitive) == 0
        || sourceElement->subnodeIds.size() < 2) {
        return {};
    }

    const Element original = *sourceElement;
    const std::vector<int> originalSubnodeIds = original.subnodeIds;
    const double originalCurrentLength = sequenceLengthPrecise(originalSubnodeIds);
    if (!(originalCurrentLength > kEpsilon)) {
        return {};
    }

    std::vector<GeneralizedNode> insertedNodes;
    insertedNodes.reserve((originalSubnodeIds.size() - 1) * static_cast<std::size_t>(segmentCount - 1));
    std::vector<int> dividedSubnodeIds;
    dividedSubnodeIds.reserve(originalSubnodeIds.size()
                              + (originalSubnodeIds.size() - 1) * static_cast<std::size_t>(segmentCount - 1));
    dividedSubnodeIds.push_back(originalSubnodeIds.front());

    int nextInsertedIndex = 1;
    int nextNodeId = nextGeneralizedNodeId();
    int nextSubnodeIdValue = nextSubnodeId();
    std::map<int, gt::math::Vector3> insertedCoordsBySubnodeId;
    for (std::size_t idx = 0; idx + 1 < originalSubnodeIds.size(); ++idx) {
        const int startSubnodeId = originalSubnodeIds[idx];
        const int endSubnodeId = originalSubnodeIds[idx + 1];
        const Subnode* startSubnode = findSubnode(startSubnodeId);
        const Subnode* endSubnode = findSubnode(endSubnodeId);
        if (startSubnode == nullptr || endSubnode == nullptr) {
            return {};
        }

        const gt::math::Vector3 startCoord = startSubnode->preciseLocalCoord;
        const gt::math::Vector3 endCoord = endSubnode->preciseLocalCoord;
        for (int divisionIdx = 1; divisionIdx < segmentCount; ++divisionIdx) {
            const double ratio = static_cast<double>(divisionIdx) / static_cast<double>(segmentCount);
            const gt::math::Vector3 preciseCoord = (1.0 - ratio) * startCoord + ratio * endCoord;
            const QVector3D displayCoord = toQVector3D(preciseCoord);
            const QString nodeName = original.name.trimmed().isEmpty()
                                         ? QStringLiteral("Cable node %1").arg(nextInsertedIndex)
                                         : QStringLiteral("%1 node %2").arg(original.name).arg(nextInsertedIndex);

            GeneralizedNode node;
            node.id = nextNodeId++;
            node.name = nodeName;
            node.kind = QStringLiteral("Single node");
            node.mass = 0.0f;
            node.subnodes.push_back(Subnode{
                nextSubnodeIdValue,
                QStringLiteral("P1"),
                displayCoord,
                preciseCoord,
                true
            });
            dividedSubnodeIds.push_back(nextSubnodeIdValue);
            insertedCoordsBySubnodeId[nextSubnodeIdValue] = preciseCoord;
            ++nextSubnodeIdValue;
            insertedNodes.push_back(std::move(node));
            ++nextInsertedIndex;
        }
        dividedSubnodeIds.push_back(endSubnodeId);
    }

    if (dividedSubnodeIds.size() < 2) {
        return {};
    }

    // New subdivision nodes are material/fixed split boundaries. Original internal points of a
    // continuous cable are not boundaries: keep their adjacent micro-spans in one multi-node
    // child element so the original point remains a sliding/pass-through point.
    std::vector<std::vector<int>> replacementSubnodeSequences;
    replacementSubnodeSequences.reserve(dividedSubnodeIds.size() - 1);
    std::vector<int> childSequence{dividedSubnodeIds.front()};
    for (std::size_t idx = 1; idx < dividedSubnodeIds.size(); ++idx) {
        const int subnodeId = dividedSubnodeIds[idx];
        childSequence.push_back(subnodeId);
        const bool insertedSplitBoundary = insertedCoordsBySubnodeId.contains(subnodeId);
        const bool pathEnd = idx + 1 == dividedSubnodeIds.size();
        if (insertedSplitBoundary || pathEnd) {
            if (childSequence.size() < 2) {
                return {};
            }
            replacementSubnodeSequences.push_back(childSequence);
            if (!pathEnd) {
                childSequence.assign(1, subnodeId);
            }
        }
    }
    if (replacementSubnodeSequences.empty()) {
        return {};
    }

    std::map<int, double> originalWrapAngleBySubnodeId;
    for (std::size_t idx = 1; idx + 1 < originalSubnodeIds.size(); ++idx) {
        const double angle = idx - 1 < original.frictionWrapAngles.size()
                                 && std::isfinite(original.frictionWrapAngles[idx - 1])
                                 ? std::max(0.0, original.frictionWrapAngles[idx - 1])
                                 : 0.0;
        originalWrapAngleBySubnodeId.emplace(originalSubnodeIds[idx], angle);
    }

    std::vector<Element> replacementElements;
    replacementElements.reserve(replacementSubnodeSequences.size());
    int nextElementIdValue = nextElementId();
    auto preciseCoordForDividedSubnode = [this, &insertedCoordsBySubnodeId](int subnodeId,
                                                                            gt::math::Vector3* coordOut) {
        if (coordOut == nullptr) {
            return false;
        }
        if (const Subnode* subnode = findSubnode(subnodeId)) {
            *coordOut = subnode->preciseLocalCoord;
            return true;
        }
        const auto insertedIt = insertedCoordsBySubnodeId.find(subnodeId);
        if (insertedIt == insertedCoordsBySubnodeId.end()) {
            return false;
        }
        *coordOut = insertedIt->second;
        return true;
    };
    for (std::size_t idx = 0; idx < replacementSubnodeSequences.size(); ++idx) {
        const std::vector<int>& replacementSequence = replacementSubnodeSequences[idx];
        double segmentLength = 0.0;
        for (std::size_t nodeIdx = 1; nodeIdx < replacementSequence.size(); ++nodeIdx) {
            gt::math::Vector3 startCoord = gt::math::Vector3::Zero();
            gt::math::Vector3 endCoord = gt::math::Vector3::Zero();
            if (!preciseCoordForDividedSubnode(replacementSequence[nodeIdx - 1], &startCoord)
                || !preciseCoordForDividedSubnode(replacementSequence[nodeIdx], &endCoord)) {
                return {};
            }
            segmentLength += (startCoord - endCoord).norm();
        }
        if (!(segmentLength > kEpsilon)) {
            return {};
        }

        Element segment = original;
        segment.id = nextElementIdValue++;
        segment.family = QStringLiteral("line");
        segment.role = QStringLiteral("Cable");
        segment.subnodeIds = replacementSequence;
        segment.membraneBoundarySegment = original.membraneBoundarySegment;
        segment.membraneBoundarySourceElementId = original.membraneBoundarySourceElementId;
        segment.membraneBoundarySourceStartSubnodeId = original.membraneBoundarySourceStartSubnodeId;
        segment.membraneBoundarySourceEndSubnodeId = original.membraneBoundarySourceEndSubnodeId;
        segment.name = original.name.trimmed().isEmpty()
                           ? QStringLiteral("Cable Seg %1").arg(static_cast<int>(idx) + 1)
                           : QStringLiteral("%1 Seg %2").arg(original.name).arg(static_cast<int>(idx) + 1);
        if (segment.analysisType == 1) {
            segment.restLength = original.restLength > 0.0
                                     ? original.restLength * segmentLength / originalCurrentLength
                                     : segmentLength;
        }
        segment.frictionEnabled = original.frictionEnabled && segment.subnodeIds.size() >= 3;
        segment.frictionWrapAngles.clear();
        for (std::size_t nodeIdx = 1; nodeIdx + 1 < segment.subnodeIds.size(); ++nodeIdx) {
            const auto angleIt = originalWrapAngleBySubnodeId.find(segment.subnodeIds[nodeIdx]);
            segment.frictionWrapAngles.push_back(angleIt != originalWrapAngleBySubnodeId.end()
                                                     ? angleIt->second
                                                     : 0.0);
        }
        normalizeLineElementMaterial(segment);
        replacementElements.push_back(std::move(segment));
    }

    const auto sourceIt = std::find_if(elements_.begin(), elements_.end(), [elementId](const Element& element) {
        return element.id == elementId;
    });
    if (sourceIt == elements_.end()) {
        return {};
    }
    const auto insertPos = elements_.erase(sourceIt);
    generalizedNodes_.insert(generalizedNodes_.end(),
                             std::make_move_iterator(insertedNodes.begin()),
                             std::make_move_iterator(insertedNodes.end()));
    std::vector<int> newElementIds;
    newElementIds.reserve(replacementElements.size());
    for (const Element& element : replacementElements) {
        newElementIds.push_back(element.id);
    }
    elements_.insert(insertPos,
                     std::make_move_iterator(replacementElements.begin()),
                     std::make_move_iterator(replacementElements.end()));
    for (const Element& element : elements_) {
        if (std::find(newElementIds.begin(), newElementIds.end(), element.id) != newElementIds.end()) {
            activateReferencedSubnodes(element.subnodeIds);
        }
    }
    for (ItemGroup& group : elementGroups_) {
        std::vector<int> members;
        members.reserve(group.memberIds.size() + newElementIds.size());
        for (int memberId : group.memberIds) {
            if (memberId == elementId) {
                for (int newElementId : newElementIds) {
                    if (std::find(members.begin(), members.end(), newElementId) == members.end()) {
                        members.push_back(newElementId);
                    }
                }
            } else if (std::find(members.begin(), members.end(), memberId) == members.end()) {
                members.push_back(memberId);
            }
        }
        group.memberIds = std::move(members);
    }
    // The element/node vectors have already been replaced. Group normalization resolves every
    // member through the lookup cache, so invalidate stale source-element indices first or all
    // newly assigned group members are discarded as nonexistent.
    invalidateLookupCache();
    invalidateAutoGroups(true, true);
    clearSolutionGuess();
    syncSelfWeightLoads();
    return newElementIds;
}

int GuiModel::mergeCableElementsToContinuousCable(const std::vector<int>& elementIds,
                                                  QString* errorMessage) {
    std::vector<int> uniqueElementIds;
    uniqueElementIds.reserve(elementIds.size());
    for (int elementId : elementIds) {
        if (elementId > 0
            && std::find(uniqueElementIds.begin(), uniqueElementIds.end(), elementId) == uniqueElementIds.end()) {
            uniqueElementIds.push_back(elementId);
        }
    }
    if (uniqueElementIds.size() < 2) {
        setError(errorMessage, QStringLiteral("请至少选择两根可连续连接的普通索。"));
        return 0;
    }

    std::vector<Element> selectedElements;
    selectedElements.reserve(uniqueElementIds.size());
    for (int elementId : uniqueElementIds) {
        const Element* element = findElement(elementId);
        if (element == nullptr) {
            setError(errorMessage, QStringLiteral("选择中包含不存在的单元。"));
            return 0;
        }
        if (!isOrdinaryCableSegment(*element, errorMessage)) {
            return 0;
        }
        if (!selectedElements.empty()
            && !cableMergeParametersMatch(selectedElements.front(), *element, errorMessage)) {
            return 0;
        }
        selectedElements.push_back(*element);
    }

    std::map<int, std::vector<int>> adjacency;
    std::set<std::pair<int, int>> uniqueEdges;
    double mergedRestLength = 0.0;
    for (const Element& element : selectedElements) {
        const int a = element.subnodeIds[0];
        const int b = element.subnodeIds[1];
        const auto edge = std::minmax(a, b);
        if (!uniqueEdges.insert(edge).second) {
            setError(errorMessage, QStringLiteral("选择中存在重复索段，不能合并。"));
            return 0;
        }
        adjacency[a].push_back(b);
        adjacency[b].push_back(a);
        if (element.restLength > kEpsilon) {
            mergedRestLength += element.restLength;
        } else {
            mergedRestLength += sequenceLengthPrecise(element.subnodeIds);
        }
    }

    const bool hasOpenChainNodeCount = adjacency.size() == selectedElements.size() + 1;
    const bool hasClosedLoopNodeCount = adjacency.size() == selectedElements.size();
    if (!hasOpenChainNodeCount && !hasClosedLoopNodeCount) {
        setError(errorMessage, QStringLiteral("选择的索段不是单条开放连续链，可能存在闭环或断开。"));
        return 0;
    }

    std::vector<int> endpoints;
    endpoints.reserve(2);
    for (const auto& [subnodeId, neighbors] : adjacency) {
        if (neighbors.size() == 1) {
            endpoints.push_back(subnodeId);
        } else if (neighbors.size() != 2) {
            setError(errorMessage, QStringLiteral("选择的索段存在分叉，不能合并为一根连续索。"));
            return 0;
        }
    }
    const bool isOpenChain = hasOpenChainNodeCount && endpoints.size() == 2;
    const bool isClosedLoop = hasClosedLoopNodeCount && endpoints.empty();
    if (!isOpenChain && !isClosedLoop) {
        setError(errorMessage, QStringLiteral("选择的索段必须形成开放连续链或单一闭合索环。"));
        return 0;
    }

    std::vector<int> orderedSubnodeIds;
    orderedSubnodeIds.reserve(adjacency.size() + (isClosedLoop ? 1 : 0));
    int previous = 0;
    int current = isOpenChain ? endpoints.front() : adjacency.begin()->first;
    while (current > 0) {
        orderedSubnodeIds.push_back(current);
        if (isClosedLoop
            && orderedSubnodeIds.size() == adjacency.size() + 1
            && orderedSubnodeIds.front() == orderedSubnodeIds.back()) {
            break;
        }
        const auto neighborIt = adjacency.find(current);
        if (neighborIt == adjacency.end()) {
            break;
        }
        int next = 0;
        for (int neighbor : neighborIt->second) {
            if (neighbor != previous) {
                next = neighbor;
                break;
            }
        }
        if (next == 0) {
            break;
        }
        previous = current;
        current = next;
    }
    if (isOpenChain
        && (orderedSubnodeIds.size() != adjacency.size()
            || orderedSubnodeIds.back() != endpoints.back())) {
        setError(errorMessage, QStringLiteral("选择的索段不是单条连续路径，不能自动排序。"));
        return 0;
    }

    if (isClosedLoop) {
        if (orderedSubnodeIds.size() != adjacency.size() + 1
            || orderedSubnodeIds.front() != orderedSubnodeIds.back()) {
            setError(errorMessage, QStringLiteral("选择的闭合索环不能自动排序为闭合路径。"));
            return 0;
        }
        std::set<int> visitedLoopNodes;
        for (std::size_t idx = 0; idx + 1 < orderedSubnodeIds.size(); ++idx) {
            if (!visitedLoopNodes.insert(orderedSubnodeIds[idx]).second) {
                setError(errorMessage, QStringLiteral("选择的闭合索环存在重复路径，不能合并。"));
                return 0;
            }
        }
    }

    Element merged = selectedElements.front();
    merged.id = nextElementId();
    merged.name = QStringLiteral("连续索 %1").arg(merged.id);
    merged.name =
        (isClosedLoop ? QStringLiteral("闭合连续索 %1") : QStringLiteral("连续索 %1"))
            .arg(merged.id);
    merged.family = QStringLiteral("line");
    merged.role = QStringLiteral("Cable");
    merged.subnodeIds = std::move(orderedSubnodeIds);
    merged.restLength = mergedRestLength;
    merged.membraneBoundarySegment = false;
    merged.membraneBoundarySourceElementId = 0;
    merged.membraneBoundarySourceStartSubnodeId = 0;
    merged.membraneBoundarySourceEndSubnodeId = 0;

    const std::set<int> removedIds(uniqueElementIds.begin(), uniqueElementIds.end());
    auto firstIt = std::find_if(elements_.begin(), elements_.end(), [&removedIds](const Element& element) {
        return removedIds.contains(element.id);
    });
    const std::ptrdiff_t insertIndex =
        firstIt == elements_.end() ? static_cast<std::ptrdiff_t>(elements_.size())
                                   : std::distance(elements_.begin(), firstIt);
    std::erase_if(elements_, [&removedIds](const Element& element) {
        return removedIds.contains(element.id);
    });
    elements_.insert(elements_.begin() + std::min<std::ptrdiff_t>(insertIndex, elements_.size()), merged);

    for (ItemGroup& group : elementGroups_) {
        std::vector<int> members;
        members.reserve(group.memberIds.size());
        bool insertedMerged = false;
        for (int memberId : group.memberIds) {
            if (removedIds.contains(memberId)) {
                if (!insertedMerged) {
                    members.push_back(merged.id);
                    insertedMerged = true;
                }
                continue;
            }
            if (std::find(members.begin(), members.end(), memberId) == members.end()) {
                members.push_back(memberId);
            }
        }
        group.memberIds = std::move(members);
    }

    activateReferencedSubnodes(merged.subnodeIds);
    invalidateAutoGroups(false, true);
    clearSolutionGuess();
    syncSelfWeightLoads();
    return merged.id;
}

int GuiModel::mergeGeneralizedNodes(const std::vector<int>& nodeIds,
                                    QString* errorMessage) {
    std::vector<int> uniqueNodeIds;
    uniqueNodeIds.reserve(nodeIds.size());
    for (int nodeId : nodeIds) {
        if (nodeId > 0 && std::find(uniqueNodeIds.begin(), uniqueNodeIds.end(), nodeId) == uniqueNodeIds.end()) {
            uniqueNodeIds.push_back(nodeId);
        }
    }
    if (uniqueNodeIds.size() < 2) {
        setError(errorMessage, QStringLiteral("请至少选择两个要合并的刚体或节点。"));
        return 0;
    }

    std::vector<GeneralizedNode> selectedNodes;
    selectedNodes.reserve(uniqueNodeIds.size());
    for (int nodeId : uniqueNodeIds) {
        const GeneralizedNode* node = findGeneralizedNode(nodeId);
        if (node == nullptr) {
            setError(errorMessage, QStringLiteral("选择中包含不存在的刚体节点。"));
            return 0;
        }
        if (node->subnodes.empty()) {
            setError(errorMessage, QStringLiteral("选择中包含没有子节点的刚体，不能合并。"));
            return 0;
        }
        selectedNodes.push_back(*node);
    }

    GeneralizedNode merged;
    merged.id = nextGeneralizedNodeId();
    const int mergedNodeId = merged.id;
    merged.name = QStringLiteral("合并刚体 %1").arg(merged.id);
    merged.kind = QStringLiteral("Merged Rigid Body");
    merged.mass = 0.0f;
    merged.rotationalDofsEnabled = false;
    for (const GeneralizedNode& node : selectedNodes) {
        merged.mass += node.mass;
        merged.rotationalDofsEnabled = merged.rotationalDofsEnabled || node.rotationalDofsEnabled;
        for (const Subnode& subnode : node.subnodes) {
            merged.subnodes.push_back(subnode);
        }
    }

    std::vector<QVector3D> meshVertices;
    std::vector<std::array<int, 3>> meshFaces;
    std::vector<int> meshFaceGroups;
    if (mergeNodeMeshes(selectedNodes, &meshVertices, &meshFaces, &meshFaceGroups)
        || buildFallbackMeshFromSubnodes(merged, &meshVertices, &meshFaces)) {
        merged.meshVertices = std::move(meshVertices);
        merged.meshFaces = std::move(meshFaces);
        if (meshFaceGroups.size() == merged.meshFaces.size()) {
            merged.meshFaceGroups = std::move(meshFaceGroups);
        }
    }

    const std::set<int> removedIds(uniqueNodeIds.begin(), uniqueNodeIds.end());
    auto firstIt = std::find_if(generalizedNodes_.begin(),
                                generalizedNodes_.end(),
                                [&removedIds](const GeneralizedNode& node) {
                                    return removedIds.contains(node.id);
                                });
    const std::ptrdiff_t insertIndex =
        firstIt == generalizedNodes_.end() ? static_cast<std::ptrdiff_t>(generalizedNodes_.size())
                                           : std::distance(generalizedNodes_.begin(), firstIt);
    std::erase_if(generalizedNodes_, [&removedIds](const GeneralizedNode& node) {
        return removedIds.contains(node.id);
    });
    generalizedNodes_.insert(generalizedNodes_.begin()
                                 + std::min<std::ptrdiff_t>(insertIndex, generalizedNodes_.size()),
                             std::move(merged));

    for (ItemGroup& group : nodeGroups_) {
        std::vector<int> members;
        members.reserve(group.memberIds.size());
        bool insertedMerged = false;
        for (int memberId : group.memberIds) {
            if (removedIds.contains(memberId)) {
                if (!insertedMerged) {
                    members.push_back(mergedNodeId);
                    insertedMerged = true;
                }
                continue;
            }
            if (std::find(members.begin(), members.end(), memberId) == members.end()) {
                members.push_back(memberId);
            }
        }
        group.memberIds = std::move(members);
    }

    invalidateAutoGroups(true, false);
    clearSolutionGuess();
    syncSelfWeightLoads();
    return mergedNodeId;
}

bool GuiModel::updateMembraneElement(int elementId,
                                     int analysisType,
                                     double stiffness,
                                     double forceValue,
                                     double poissonRatio,
                                     const std::array<double, 3>& referenceMetric,
                                     double rhoOverE,
                                     double elasticModulus,
                                     double thickness,
                                     double density) {
    for (Element& element : elements_) {
        if (element.id != elementId) {
            continue;
        }
        if (!isMembraneElement(element) || element.subnodeIds.size() != 3) {
            return false;
        }

        std::array<double, 3> metric = referenceMetric;
        if (!isValidMembraneMetric(metric)
            && !membraneMetricFromCoords(preciseCoordsForSubnodes(*this, element.subnodeIds), &metric)) {
            return false;
        }

        const Element previous = element;
        element.family = QStringLiteral("membrane");
        element.analysisType = analysisType;
        element.role = QStringLiteral("Membrane");
        element.stiffness = stiffness;
        element.restLength = 0.0;
        element.forceValue = forceValue;
        element.rhoOverE = std::max(0.0, rhoOverE);
        element.elasticModulus = elasticModulus;
        element.thickness = thickness;
        element.density = density;
        element.poissonRatio = std::clamp(poissonRatio, -0.49, 0.49);
        if (element.membraneMaterialModel.trimmed().isEmpty()) {
            element.membraneMaterialModel = QStringLiteral("isotropic");
        }
        element.referenceMetric = metric;
        normalizeElementMaterial(element);
        if (!sameMembraneEquilibriumParameters(previous, element)) {
            clearSolutionGuess();
        }
        syncSelfWeightLoads();
        return true;
    }
    return false;
}

int GuiModel::updateMembraneElementsBatch(const std::vector<Element>& updatedElements,
                                          int* failedCount) {
    if (failedCount != nullptr) {
        *failedCount = 0;
    }
    if (updatedElements.empty()) {
        return 0;
    }

    std::unordered_map<int, std::size_t> elementIndexById;
    elementIndexById.reserve(elements_.size());
    for (std::size_t idx = 0; idx < elements_.size(); ++idx) {
        elementIndexById.emplace(elements_[idx].id, idx);
    }

    int updatedCount = 0;
    int failed = 0;
    bool clearGuess = false;
    for (const Element& candidate : updatedElements) {
        const auto it = elementIndexById.find(candidate.id);
        if (it == elementIndexById.end()) {
            ++failed;
            continue;
        }

        Element& target = elements_[it->second];
        if (!isMembraneElement(target) || target.subnodeIds.size() != 3) {
            ++failed;
            continue;
        }

        Element updated = candidate;
        updated.id = target.id;
        updated.name = target.name;
        updated.subnodeIds = target.subnodeIds;
        updated.family = QStringLiteral("membrane");
        updated.role = QStringLiteral("Membrane");
        updated.restLength = 0.0;
        updated.rhoOverE = std::max(0.0, updated.rhoOverE);
        updated.poissonRatio = std::clamp(updated.poissonRatio, -0.49, 0.49);
        if (updated.membraneMaterialModel.trimmed().isEmpty()) {
            updated.membraneMaterialModel = QStringLiteral("isotropic");
        }

        std::array<double, 3> metric = updated.referenceMetric;
        if (!isValidMembraneMetric(metric)
            && !membraneMetricFromCoords(preciseCoordsForSubnodes(*this, updated.subnodeIds), &metric)) {
            ++failed;
            continue;
        }
        updated.referenceMetric = metric;
        normalizeElementMaterial(updated);
        clearGuess = clearGuess || !sameMembraneEquilibriumParameters(target, updated);
        target = std::move(updated);
        ++updatedCount;
    }

    if (updatedCount > 0) {
        if (clearGuess) {
            clearSolutionGuess();
        }
        syncSelfWeightLoads();
    }
    if (failedCount != nullptr) {
        *failedCount = failed;
    }
    return updatedCount;
}

bool GuiModel::updateMembraneMaterialModel(int elementId,
                                           const QString& materialModel,
                                           double membraneE1,
                                           double membraneE2,
                                           double membraneG12,
                                           double membraneNu12,
                                           double membraneMaterialAngle) {
    Element* found = findElementMutable(elementId);
    if (found == nullptr || !isMembraneElement(*found)) {
        return false;
    }
    Element& element = *found;
    const Element previous = element;
    element.membraneMaterialModel = normalizedMembraneMaterialModel(materialModel);
    element.membraneE1 = membraneE1;
    element.membraneE2 = membraneE2;
    element.membraneG12 = membraneG12;
    element.membraneNu12 = membraneNu12;
    element.membraneMaterialAngle = membraneMaterialAngle;
    normalizeElementMaterial(element);
    if (!sameMembraneEquilibriumParameters(previous, element)) {
        clearSolutionGuess();
    }
    syncSelfWeightLoads();
    return true;
}

bool GuiModel::markMembraneBoundarySegment(int elementId,
                                           int sourceElementId,
                                           int sourceStartSubnodeId,
                                           int sourceEndSubnodeId) {
    Element* element = findElementMutable(elementId);
    if (element == nullptr || isMembraneElement(*element)) {
        return false;
    }
    element->membraneBoundarySegment = true;
    element->membraneBoundarySourceElementId = sourceElementId;
    element->membraneBoundarySourceStartSubnodeId = sourceStartSubnodeId;
    element->membraneBoundarySourceEndSubnodeId = sourceEndSubnodeId;
    return true;
}

double GuiModel::sequenceLength(const std::vector<int>& subnodeIds) const {
    if (subnodeIds.size() < 2) {
        return 0.0;
    }
    double lengthValue = 0.0;
    for (std::size_t idx = 1; idx < subnodeIds.size(); ++idx) {
        lengthValue += distanceBetweenSubnodes(*this, subnodeIds[idx - 1], subnodeIds[idx]);
    }
    return lengthValue;
}

double GuiModel::lineElementLengthPrecise(const Element& element) const {
    if (element.subnodeIds.size() < 3) return sequenceLengthPrecise(element.subnodeIds);
    try {
        return cableLengthForSettings(*this, element, linePulleySettings(*this, element));
    } catch (const std::invalid_argument&) {
        // A transient invalid edit must not crash the property inspector or
        // produce an apparently valid prestress using a straight polyline.
        return 0.;
    }
}

double GuiModel::sequenceLengthPrecise(const std::vector<int>& subnodeIds) const {
    if (subnodeIds.size() < 2) {
        return 0.0;
    }
    double lengthValue = 0.0;
    for (std::size_t idx = 1; idx < subnodeIds.size(); ++idx) {
        const Subnode* a = findSubnode(subnodeIds[idx - 1]);
        const Subnode* b = findSubnode(subnodeIds[idx]);
        if (a == nullptr || b == nullptr) {
            continue;
        }
        lengthValue += (a->preciseLocalCoord - b->preciseLocalCoord).norm();
    }
    return lengthValue;
}

double GuiModel::membraneArea(const std::vector<int>& subnodeIds) const {
    return membraneAreaPrecise(subnodeIds);
}

double GuiModel::membraneAreaPrecise(const std::vector<int>& subnodeIds) const {
    return membraneAreaFromCoords(preciseCoordsForSubnodes(*this, subnodeIds));
}

bool GuiModel::membraneReferenceMetricFromCurrent(const std::vector<int>& subnodeIds,
                                                  std::array<double, 3>* metricOut) const {
    return membraneReferenceMetricPrecise(subnodeIds, metricOut);
}

bool GuiModel::membraneReferenceMetricPrecise(const std::vector<int>& subnodeIds,
                                              std::array<double, 3>* metricOut) const {
    return membraneMetricFromCoords(preciseCoordsForSubnodes(*this, subnodeIds), metricOut);
}

double GuiModel::membraneStressValue(const Element& element) const {
    if (!isMembraneElement(element)) {
        return 0.0;
    }
    if (element.analysisType == 0) {
        return element.forceValue;
    }
    if (element.analysisType != 1
        || !(element.stiffness > 0.0)
        || !isValidMembraneMetric(element.referenceMetric)) {
        return element.forceValue;
    }

    std::array<double, 3> currentMetric = {0.0, 0.0, 0.0};
    if (!membraneReferenceMetricPrecise(element.subnodeIds, &currentMetric)) {
        return element.forceValue;
    }

    const double g11 = currentMetric[0];
    const double g12 = currentMetric[1];
    const double g22 = currentMetric[2];
    const double G11 = element.referenceMetric[0];
    const double G12 = element.referenceMetric[1];
    const double G22 = element.referenceMetric[2];
    const double detG = G11 * G22 - G12 * G12;
    if (!(detG > kEpsilon)) {
        return element.forceValue;
    }

    if (isOrthotropicMembraneElement(element)) {
        gt::analysis::MembraneStressResult stress;
        if (gt::analysis::computeOrthotropicMembraneStress(currentMetric,
                                                           element.referenceMetric,
                                                           element.membraneE1 * element.thickness,
                                                           element.membraneE2 * element.thickness,
                                                           element.membraneG12 * element.thickness,
                                                           element.membraneNu12,
                                                           element.membraneMaterialAngle,
                                                           &stress)) {
            return stress.scalarForce;
        }
        return element.forceValue;
    }

    gt::analysis::MembraneStressResult stress;
    if (gt::analysis::computeIsotropicMembraneStress({g11, g12, g22}, {G11, G12, G22},
                                                     element.stiffness, element.poissonRatio, &stress)) {
        return stress.scalarForce;
    }
    return element.forceValue;
}

void GuiModel::normalizeElementMaterials() {
    for (Element& element : elements_) {
        normalizeElementMaterial(element);
    }
}

bool GuiModel::updateLoad(int loadId, int targetSubnodeId, int groupId, const QVector3D& force) {
    for (PointLoad& load : loads_) {
        if (load.id != loadId) {
            continue;
        }
        activateReferencedSubnode(targetSubnodeId);
        load.targetSubnodeId = targetSubnodeId;
        if (const LoadGroup* group = findLoadGroup(groupId); group != nullptr && !group->autoGenerated) {
            load.groupId = groupId;
        }
        load.force = force;
        load.preciseForce = toVector3(force);
        clearSolutionGuess();
        return true;
    }
    return false;
}

bool GuiModel::updateLineLoad(int loadId, int groupId, const QVector3D& loadVector) {
    for (LineLoad& load : lineLoads_) {
        if (load.id != loadId) {
            continue;
        }
        if (const LoadGroup* group = findLoadGroup(groupId); group != nullptr && !group->autoGenerated) {
            load.groupId = groupId;
        }
        load.load = loadVector;
        load.preciseLoad = toVector3(loadVector);
        clearSolutionGuess();
        return true;
    }
    return false;
}

bool GuiModel::updateSurfaceLoad(int loadId, int groupId, const QVector3D& loadVector) {
    for (SurfaceLoad& load : surfaceLoads_) {
        if (load.id != loadId) {
            continue;
        }
        if (const LoadGroup* group = findLoadGroup(groupId); group != nullptr && !group->autoGenerated) {
            load.groupId = groupId;
        }
        load.load = loadVector;
        load.preciseLoad = toVector3(loadVector);
        clearSolutionGuess();
        return true;
    }
    return false;
}

bool GuiModel::updateTemperatureLoad(int loadId,
                                     int groupId,
                                     double deltaTemperature,
                                     double thermalExpansionCoefficient,
                                     QString* errorMessage) {
    if (!std::isfinite(deltaTemperature) || !std::isfinite(thermalExpansionCoefficient)) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("Temperature load parameters must be finite.");
        }
        return false;
    }
    const double thermalStrain = deltaTemperature * thermalExpansionCoefficient;
    if (!(1.0 + thermalStrain > kEpsilon)) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("Temperature load is invalid because 1 + alpha*dT must be positive.");
        }
        return false;
    }
    for (TemperatureLoad& load : temperatureLoads_) {
        if (load.id != loadId) {
            continue;
        }
        if (const LoadGroup* group = findLoadGroup(groupId); group != nullptr && !group->autoGenerated) {
            load.groupId = groupId;
        }
        load.deltaTemperature = deltaTemperature;
        load.thermalExpansionCoefficient = thermalExpansionCoefficient;
        clearSolutionGuess();
        return true;
    }
    return false;
}

bool GuiModel::updateInflationLoad(int loadId,
                                   int groupId,
                                   InflationPressureMode pressureMode,
                                   double initialGaugePressure,
                                   double externalPressure,
                                   double referenceVolume,
                                   double gasTemperature,
                                   double volumeRegularization,
                                   InflationClosureMode closureMode,
                                   bool reverseDirection,
                                   QString* errorMessage) {
    InflationLoad* targetLoad = nullptr;
    for (InflationLoad& load : inflationLoads_) {
        if (load.id == loadId) {
            targetLoad = &load;
            break;
        }
    }
    if (targetLoad == nullptr) {
        return false;
    }
    if (!std::isfinite(initialGaugePressure)
        || !std::isfinite(externalPressure)
        || !std::isfinite(referenceVolume)
        || !std::isfinite(gasTemperature)
        || !std::isfinite(volumeRegularization)) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("充气荷载参数必须是有限数值。");
        }
        return false;
    }
    if (referenceVolume < 0.0) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("充气荷载的参考体积不能为负数。");
        }
        return false;
    }
    if (volumeRegularization < 0.0) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("充气荷载的体积正则化参数不能为负数。");
        }
        return false;
    }
    double detectedReferenceVolume = 0.0;
    if (!inflationCavityVolumeFromModel(*this,
                                        targetLoad->targetMembraneElementIds,
                                        closureMode,
                                        &detectedReferenceVolume,
                                        errorMessage)) {
        return false;
    }
    const double normalizedReferenceVolume =
        referenceVolume > kEpsilon ? referenceVolume : detectedReferenceVolume;
    const double normalizedRegularization =
        volumeRegularization > 0.0
            ? volumeRegularization
            : (pressureMode == InflationPressureMode::SealedGas
                   ? std::max(1.0e-12, normalizedReferenceVolume * 1.0e-6)
                   : 0.0);
    if (pressureMode == InflationPressureMode::SealedGas) {
        if (!(externalPressure + initialGaugePressure > kEpsilon)) {
            if (errorMessage != nullptr) {
                *errorMessage = QStringLiteral("封闭气体荷载要求初始绝对内压大于 0。");
            }
            return false;
        }
        if (!(normalizedReferenceVolume > kEpsilon)) {
            if (errorMessage != nullptr) {
                *errorMessage = QStringLiteral("封闭气体荷载要求参考体积大于 0。");
            }
            return false;
        }
        if (!(gasTemperature > kEpsilon)) {
            if (errorMessage != nullptr) {
                *errorMessage = QStringLiteral("封闭气体荷载要求气体温度大于 0 K。");
            }
            return false;
        }
    }
    if (const LoadGroup* group = findLoadGroup(groupId); group != nullptr && !group->autoGenerated) {
        targetLoad->groupId = groupId;
    }
    targetLoad->pressureMode = pressureMode;
    targetLoad->initialGaugePressure = initialGaugePressure;
    targetLoad->externalPressure = externalPressure;
    targetLoad->referenceVolume = normalizedReferenceVolume;
    targetLoad->gasTemperature = gasTemperature;
    targetLoad->volumeRegularization = normalizedRegularization;
    targetLoad->closureMode = closureMode;
    targetLoad->reverseDirection = reverseDirection;
    clearSolutionGuess();
    return true;
}

bool GuiModel::updateSupportConstraint(int constraintId,
                                       int targetSubnodeId,
                                       const std::array<bool, 3>& fixedTranslations,
                                       const QVector3D& prescribedTranslation,
                                       const std::array<bool, 3>& fixedRotations,
                                       const QVector3D& prescribedRotation) {
    for (Constraint& constraint : constraints_) {
        if (constraint.id != constraintId) {
            continue;
        }
        activateReferencedSubnode(targetSubnodeId);
        constraint.type = QStringLiteral("Support");
        constraint.stiffness = {};
        constraint.motors.clear();
        constraint.subnodeIds = {targetSubnodeId};
        constraint.fixedTranslations = fixedTranslations;
        constraint.prescribedTranslation = prescribedTranslation;
        constraint.precisePrescribedTranslation = toVector3(prescribedTranslation);
        constraint.fixedRotations = fixedRotations;
        constraint.prescribedRotation = prescribedRotation;
        constraint.precisePrescribedRotation = toVector3(prescribedRotation);
        normalizeSupportPosition(*this, constraint);
        clearSolutionGuess();
        return true;
    }
    return false;
}

bool GuiModel::updateSupportConstraint(int constraintId,
                                       int targetSubnodeId,
                                       const std::array<bool, 3>& fixedTranslations,
                                       const gt::math::Vector3& prescribedTranslation,
                                       const std::array<bool, 3>& fixedRotations,
                                       const gt::math::Vector3& prescribedRotation) {
    for (Constraint& constraint : constraints_) {
        if (constraint.id != constraintId) {
            continue;
        }
        activateReferencedSubnode(targetSubnodeId);
        constraint.type = QStringLiteral("Support");
        constraint.stiffness = {};
        constraint.motors.clear();
        constraint.subnodeIds = {targetSubnodeId};
        constraint.fixedTranslations = fixedTranslations;
        constraint.precisePrescribedTranslation = prescribedTranslation;
        constraint.prescribedTranslation = toQVector3D(prescribedTranslation);
        constraint.fixedRotations = fixedRotations;
        constraint.precisePrescribedRotation = prescribedRotation;
        constraint.prescribedRotation = toQVector3D(prescribedRotation);
        normalizeSupportPosition(*this, constraint);
        clearSolutionGuess();
        return true;
    }
    return false;
}

bool GuiModel::updateSphericalConstraint(int constraintId, int subnodeIdA, int subnodeIdB,
                                         std::optional<JointStiffness> stiffness) {
    for (Constraint& constraint : constraints_) {
        if (constraint.id != constraintId) {
            continue;
        }
        activateReferencedSubnode(subnodeIdA);
        activateReferencedSubnode(subnodeIdB);
        constraint.type = QStringLiteral("Spherical");
        constraint.stiffness = stiffness.value_or(constraint.stiffness).forType(constraint.type);
        std::erase_if(constraint.motors, [&](const auto& motor) {
            return !jointMotorAxes(constraint.type).contains(motor.axis);
        });
        constraint.subnodeIds = {subnodeIdA, subnodeIdB};
        constraint.fixedTranslations = {false, false, false};
        constraint.prescribedTranslation = QVector3D(0.0f, 0.0f, 0.0f);
        constraint.precisePrescribedTranslation = gt::math::Vector3::Zero();
        constraint.fixedRotations = {false, false, false};
        constraint.prescribedRotation = QVector3D(0.0f, 0.0f, 0.0f);
        constraint.precisePrescribedRotation = gt::math::Vector3::Zero();
        clearSolutionGuess();
        return true;
    }
    return false;
}

bool GuiModel::updateRevoluteConstraint(int constraintId, const std::vector<int>& subnodeIds,
                                        std::optional<JointStiffness> stiffness) {
    for (Constraint& constraint : constraints_) {
        if (constraint.id != constraintId) {
            continue;
        }
        activateReferencedSubnodes(subnodeIds);
        constraint.type = QStringLiteral("Revolute");
        constraint.stiffness = stiffness.value_or(constraint.stiffness).forType(constraint.type);
        std::erase_if(constraint.motors, [&](const auto& motor) {
            return !jointMotorAxes(constraint.type).contains(motor.axis);
        });
        constraint.subnodeIds = normalizedConstraintIds(subnodeIds);
        constraint.fixedTranslations = {false, false, false};
        constraint.prescribedTranslation = QVector3D(0.0f, 0.0f, 0.0f);
        constraint.precisePrescribedTranslation = gt::math::Vector3::Zero();
        constraint.fixedRotations = {false, false, false};
        constraint.prescribedRotation = QVector3D(0.0f, 0.0f, 0.0f);
        constraint.precisePrescribedRotation = gt::math::Vector3::Zero();
        constraint.ratio = 0.0;
        clearSolutionGuess();
        return true;
    }
    return false;
}

bool GuiModel::updateCylindricalConstraint(int constraintId, const std::vector<int>& subnodeIds,
                                           std::optional<JointStiffness> stiffness) {
    for (Constraint& constraint : constraints_) {
        if (constraint.id != constraintId) {
            continue;
        }
        activateReferencedSubnodes(subnodeIds);
        constraint.type = QStringLiteral("Cylindrical");
        constraint.stiffness = stiffness.value_or(constraint.stiffness).forType(constraint.type);
        std::erase_if(constraint.motors, [&](const auto& motor) {
            return !jointMotorAxes(constraint.type).contains(motor.axis);
        });
        constraint.subnodeIds = normalizedConstraintIds(subnodeIds);
        constraint.fixedTranslations = {false, false, false};
        constraint.prescribedTranslation = QVector3D(0.0f, 0.0f, 0.0f);
        constraint.precisePrescribedTranslation = gt::math::Vector3::Zero();
        constraint.fixedRotations = {false, false, false};
        constraint.prescribedRotation = QVector3D(0.0f, 0.0f, 0.0f);
        constraint.precisePrescribedRotation = gt::math::Vector3::Zero();
        constraint.ratio = computeConstraintRatio(*this, constraint.subnodeIds);
        clearSolutionGuess();
        return true;
    }
    return false;
}

bool GuiModel::updatePrismaticConstraint(int constraintId, const std::vector<int>& subnodeIds,
                                         std::optional<JointStiffness> stiffness) {
    for (Constraint& constraint : constraints_) {
        if (constraint.id != constraintId) {
            continue;
        }
        activateReferencedSubnodes(subnodeIds);
        constraint.type = QStringLiteral("Prismatic");
        constraint.stiffness = stiffness.value_or(constraint.stiffness).forType(constraint.type);
        std::erase_if(constraint.motors, [&](const auto& motor) {
            return !jointMotorAxes(constraint.type).contains(motor.axis);
        });
        constraint.subnodeIds = normalizedConstraintIds(subnodeIds);
        constraint.fixedTranslations = {false, false, false};
        constraint.prescribedTranslation = QVector3D(0.0f, 0.0f, 0.0f);
        constraint.precisePrescribedTranslation = gt::math::Vector3::Zero();
        constraint.fixedRotations = {false, false, false};
        constraint.prescribedRotation = QVector3D(0.0f, 0.0f, 0.0f);
        constraint.precisePrescribedRotation = gt::math::Vector3::Zero();
        constraint.ratio = computeConstraintRatio(*this, constraint.subnodeIds);
        clearSolutionGuess();
        return true;
    }
    return false;
}

bool GuiModel::updateSuperElement(int superElementId,
                                  const QString& name,
                                  const std::vector<int>& subnodeIds,
                                  const std::vector<gt::math::Vector3>& referenceCoords,
                                  const gt::math::Matrix& stiffnessMatrix,
                                  bool enabled) {
    const std::vector<int> normalizedIds = normalizedSuperElementSubnodeIds(*this, subnodeIds);
    if (normalizedIds.empty()) {
        return false;
    }
    const int expectedSize = 3 * static_cast<int>(normalizedIds.size());
    if (stiffnessMatrix.rows() != expectedSize
        || stiffnessMatrix.cols() != expectedSize
        || !isFiniteMatrix(stiffnessMatrix)) {
        return false;
    }

    std::vector<gt::math::Vector3> normalizedRefs = referenceCoords;
    bool validReferences = normalizedRefs.size() == normalizedIds.size();
    if (validReferences) {
        for (const gt::math::Vector3& coord : normalizedRefs) {
            if (!isFiniteVector3(coord)) {
                validReferences = false;
                break;
            }
        }
    }
    if (!validReferences) {
        normalizedRefs = superElementReferenceCoordsFromModel(*this, normalizedIds);
    }

    for (SuperElement& superElement : superElements_) {
        if (superElement.id != superElementId) {
            continue;
        }
        superElement.name = name.trimmed().isEmpty()
                                ? QStringLiteral("Super Element %1").arg(superElement.id)
                                : name.trimmed();
        superElement.subnodeIds = normalizedIds;
        superElement.referenceCoords = std::move(normalizedRefs);
        superElement.stiffnessMatrix = stiffnessMatrix;
        superElement.enabled = enabled;
        activateReferencedSubnodes(superElement.subnodeIds);
        clearSolutionGuess();
        return true;
    }
    return false;
}

bool GuiModel::updateBeamElement(int beamElementId,
                                 const QString& name,
                                 int startSubnodeId,
                                 int endSubnodeId,
                                 double elasticModulus,
                                 double area,
                                 double inertiaY,
                                 double inertiaZ,
                                 double torsionConstant,
                                 double density,
                                 double poissonRatio,
                                 bool enabled,
                                 const gt::math::Vector3& localYHint,
                                 bool resetReferenceToCurrent) {
    if (!isValidBeamEndpointPair(*this, startSubnodeId, endSubnodeId)) {
        return false;
    }
    const Subnode* startSubnode = findSubnode(startSubnodeId);
    const Subnode* endSubnode = findSubnode(endSubnodeId);
    if (startSubnode == nullptr || endSubnode == nullptr) {
        return false;
    }

    for (BeamElement& beamElement : beamElements_) {
        if (beamElement.id != beamElementId) {
            continue;
        }
        const bool sectionMaterialChanged =
            materialValueChanged(beamElement.elasticModulus, elasticModulus)
            || materialValueChanged(beamElement.area, area)
            || materialValueChanged(beamElement.inertiaY, inertiaY)
            || materialValueChanged(beamElement.inertiaZ, inertiaZ)
            || materialValueChanged(beamElement.torsionConstant, torsionConstant);
        BeamElement updated = beamElement;
        updated.name = name.trimmed().isEmpty()
                           ? QStringLiteral("Beam %1").arg(beamElement.id)
                           : name.trimmed();
        updated.startSubnodeId = startSubnodeId;
        updated.endSubnodeId = endSubnodeId;
        // Material edits must preserve the stress-free reference geometry.
        // Rebuild it only for new endpoints or an explicit modelling operation.
        if (resetReferenceToCurrent
            || startSubnodeId != beamElement.startSubnodeId
            || endSubnodeId != beamElement.endSubnodeId) {
            updated.referenceStart = startSubnode->preciseLocalCoord;
            updated.referenceEnd = endSubnode->preciseLocalCoord;
        }
        updated.localYHint = localYHint;
        updated.elasticModulus = elasticModulus;
        updated.area = area;
        updated.inertiaY = inertiaY;
        updated.inertiaZ = inertiaZ;
        updated.torsionConstant = torsionConstant;
        updated.density = density;
        updated.poissonRatio = poissonRatio;
        updated.enabled = enabled;
        updated.sectionLibraryKind = updated.sectionLibraryKind.trimmed().toLower();
        updated.sectionName = updated.sectionName.trimmed();
        if (sectionMaterialChanged) {
            clearBeamSection(updated);
        }
        std::vector<BeamElement> normalized = normalizeBeamElements(*this, {updated});
        if (normalized.empty()) {
            return false;
        }
        bool clearGuess = !sameBeamEquilibriumParameters(beamElement, normalized.front());
        beamElement = std::move(normalized.front());
        const bool activated = activateReferencedSubnodes({beamElement.startSubnodeId, beamElement.endSubnodeId});
        const bool dofsChanged = reconcileBeamNodeDofModes();
        clearGuess = clearGuess || activated || dofsChanged;
        if (clearGuess) {
            clearSolutionGuess();
        }
        syncSelfWeightLoads();
        return true;
    }
    return false;
}

bool GuiModel::setBeamElementReferenceGeometry(int beamElementId,
                                               const gt::math::Vector3& referenceStart,
                                               const gt::math::Vector3& referenceEnd) {
    BeamElement* beamElement = findBeamElementMutable(beamElementId);
    if (beamElement == nullptr
        || !isFiniteVector3(referenceStart)
        || !isFiniteVector3(referenceEnd)
        || (referenceEnd - referenceStart).norm() <= kEpsilon) {
        return false;
    }
    if ((beamElement->referenceStart.array() == referenceStart.array()).all()
        && (beamElement->referenceEnd.array() == referenceEnd.array()).all()) {
        return true;
    }
    beamElement->referenceStart = referenceStart;
    beamElement->referenceEnd = referenceEnd;
    clearSolutionGuess();
    syncSelfWeightLoads();
    return true;
}

int GuiModel::updateBeamElementsBatch(const std::vector<int>& beamElementIds,
                                      const BeamElementBatchUpdate& update,
                                      int* failedCount) {
    if (failedCount != nullptr) {
        *failedCount = 0;
    }
    if (beamElementIds.empty()) {
        return 0;
    }
    if ((update.overwriteElasticModulus
         && (!(update.elasticModulus > 0.0) || !std::isfinite(update.elasticModulus)))
        || (update.overwriteArea && (!(update.area > 0.0) || !std::isfinite(update.area)))
        || (update.overwriteInertiaY && (!(update.inertiaY > 0.0) || !std::isfinite(update.inertiaY)))
        || (update.overwriteInertiaZ && (!(update.inertiaZ > 0.0) || !std::isfinite(update.inertiaZ)))
        || (update.overwriteTorsionConstant
            && (!(update.torsionConstant > 0.0) || !std::isfinite(update.torsionConstant)))
        || (update.overwriteDensity && (update.density < 0.0 || !std::isfinite(update.density)))
        || (update.overwritePoissonRatio
            && (!std::isfinite(update.poissonRatio)
                || update.poissonRatio <= -0.49
                || update.poissonRatio >= 0.49))) {
        if (failedCount != nullptr) {
            *failedCount = static_cast<int>(beamElementIds.size());
        }
        return 0;
    }

    QSet<int> requestedIds;
    requestedIds.reserve(static_cast<qsizetype>(beamElementIds.size()));
    for (int beamElementId : beamElementIds) {
        if (beamElementId > 0) {
            requestedIds.insert(beamElementId);
        }
    }

    int updatedCount = 0;
    bool clearGuess = false;
    for (BeamElement& beamElement : beamElements_) {
        if (!requestedIds.contains(beamElement.id)) {
            continue;
        }
        const BeamElement previous = beamElement;
        const bool clearStaleSection =
            !update.overwriteSection
            && ((update.overwriteElasticModulus && materialValueChanged(beamElement.elasticModulus, update.elasticModulus))
                || (update.overwriteArea && materialValueChanged(beamElement.area, update.area))
                || (update.overwriteInertiaY && materialValueChanged(beamElement.inertiaY, update.inertiaY))
                || (update.overwriteInertiaZ && materialValueChanged(beamElement.inertiaZ, update.inertiaZ))
                || (update.overwriteTorsionConstant
                    && materialValueChanged(beamElement.torsionConstant, update.torsionConstant)));
        if (update.overwriteElasticModulus) {
            beamElement.elasticModulus = update.elasticModulus;
        }
        if (update.overwriteArea) {
            beamElement.area = update.area;
        }
        if (update.overwriteInertiaY) {
            beamElement.inertiaY = update.inertiaY;
        }
        if (update.overwriteInertiaZ) {
            beamElement.inertiaZ = update.inertiaZ;
        }
        if (update.overwriteTorsionConstant) {
            beamElement.torsionConstant = update.torsionConstant;
        }
        if (update.overwriteDensity) {
            beamElement.density = update.density;
        }
        if (update.overwritePoissonRatio) {
            beamElement.poissonRatio = update.poissonRatio;
        }
        if (update.overwriteEnabled) {
            beamElement.enabled = update.enabled;
        }
        if (update.overwriteSection) {
            beamElement.sectionLibraryKind = update.sectionLibraryKind.trimmed().toLower();
            beamElement.sectionName = update.sectionName.trimmed();
            beamElement.sectionParameters = update.sectionParameters;
        } else if (clearStaleSection) {
            clearBeamSection(beamElement);
        }
        clearGuess = clearGuess || !sameBeamEquilibriumParameters(previous, beamElement);
        ++updatedCount;
    }

    if (failedCount != nullptr) {
        *failedCount = requestedIds.size() - updatedCount;
    }
    if (updatedCount > 0) {
        if (update.overwriteEnabled) {
            const bool dofsChanged = reconcileBeamNodeDofModes();
            clearGuess = clearGuess || dofsChanged;
        }
        if (clearGuess) {
            clearSolutionGuess();
        }
        if (update.overwriteArea || update.overwriteDensity || update.overwriteEnabled) {
            syncSelfWeightLoads();
        }
    }
    return updatedCount;
}

bool GuiModel::setGeneralizedNodeMass(int nodeId, float mass) {
    for (GeneralizedNode& node : generalizedNodes_) {
        if (node.id != nodeId) {
            continue;
        }
        node.mass = mass;
        clearSolutionGuess();
        syncSelfWeightLoads();
        return true;
    }
    return false;
}

bool GuiModel::setGeneralizedNodeDensity(int nodeId, double density) {
    if (!std::isfinite(density) || density < 0.0) {
        return false;
    }
    for (GeneralizedNode& node : generalizedNodes_) {
        if (node.id != nodeId) {
            continue;
        }
        node.density = density;
        clearSolutionGuess();
        syncSelfWeightLoads();
        return true;
    }
    return false;
}

bool GuiModel::setGeneralizedNodeWorldCoords(int nodeId, const std::vector<QVector3D>& coords) {
    GeneralizedNode* node = findGeneralizedNodeMutable(nodeId);
    if (node == nullptr || coords.size() != node->subnodes.size()) {
        return false;
    }

    std::vector<QVector3D> oldCoords;
    oldCoords.reserve(node->subnodes.size());
    for (const Subnode& subnode : node->subnodes) {
        oldCoords.push_back(subnode.localCoord);
    }

    for (std::size_t idx = 0; idx < node->subnodes.size(); ++idx) {
        node->subnodes[idx].localCoord = coords[idx];
        node->subnodes[idx].preciseLocalCoord = toVector3(coords[idx]);
    }

    if (isStlNode(*node) || hasExternalRigidMesh(*node)) {
        if (!node->meshVertices.empty()) {
            transformPointListRigid(node->meshVertices, oldCoords, coords);
        }
        syncExternalMeshAnchorState(*node);
    } else {
        syncPrimitiveMeshVertices(*node);
    }

    invalidateAutoGroups(true, true);
    clearSolutionGuess();
    syncSelfWeightLoads();
    return true;
}

bool GuiModel::setGeneralizedNodeWorldCoordsPrecise(int nodeId, const std::vector<gt::math::Vector3>& coords) {
    GeneralizedNode* node = findGeneralizedNodeMutable(nodeId);
    if (node == nullptr || coords.size() != node->subnodes.size()) {
        return false;
    }

    std::vector<QVector3D> oldCoords;
    oldCoords.reserve(node->subnodes.size());
    for (const Subnode& subnode : node->subnodes) {
        oldCoords.push_back(subnode.localCoord);
    }

    std::vector<QVector3D> displayCoords;
    displayCoords.reserve(coords.size());
    for (std::size_t idx = 0; idx < node->subnodes.size(); ++idx) {
        node->subnodes[idx].preciseLocalCoord = coords[idx];
        syncSubnodeDisplayCoord(node->subnodes[idx]);
        displayCoords.push_back(node->subnodes[idx].localCoord);
    }

    if (isStlNode(*node) || hasExternalRigidMesh(*node)) {
        if (!node->meshVertices.empty()) {
            transformPointListRigid(node->meshVertices, oldCoords, displayCoords);
        }
        syncExternalMeshAnchorState(*node);
    } else {
        syncPrimitiveMeshVertices(*node);
    }

    invalidateAutoGroups(true, true);
    clearSolutionGuess();
    syncSelfWeightLoads();
    return true;
}

bool GuiModel::translateGeneralizedNode(int nodeId, const QVector3D& delta) {
    for (GeneralizedNode& node : generalizedNodes_) {
        if (node.id != nodeId) {
            continue;
        }
        for (Subnode& subnode : node.subnodes) {
            subnode.localCoord += delta;
            subnode.preciseLocalCoord += toVector3(delta);
        }
        if (isStlNode(node) || hasExternalRigidMesh(node)) {
            translatePointList(node.meshVertices, delta);
            if (hasExternalRigidMesh(node)) {
                translatePointList(node.candidatePoints, delta);
            }
        } else {
            syncPrimitiveMeshVertices(node);
        }
        invalidateAutoGroups(true, true);
        clearSolutionGuess();
        syncSelfWeightLoads();
        return true;
    }
    return false;
}

bool GuiModel::translateGeneralizedNodePrecise(int nodeId, const gt::math::Vector3& delta) {
    GeneralizedNode* node = findGeneralizedNodeMutable(nodeId);
    if (node == nullptr) {
        return false;
    }
    for (Subnode& subnode : node->subnodes) {
        subnode.preciseLocalCoord += delta;
        syncSubnodeDisplayCoord(subnode);
    }
    if (isStlNode(*node) || hasExternalRigidMesh(*node)) {
        const QVector3D displayDelta = toQVector3D(delta);
        translatePointList(node->meshVertices, displayDelta);
        if (hasExternalRigidMesh(*node)) {
            translatePointList(node->candidatePoints, displayDelta);
        }
    } else {
        syncPrimitiveMeshVertices(*node);
    }
    invalidateAutoGroups(true, true);
    clearSolutionGuess();
    syncSelfWeightLoads();
    return true;
}

bool GuiModel::rotateGeneralizedNode(int nodeId,
                                     const QVector3D& center,
                                     const QVector3D& axis,
                                     double angleRad) {
    for (GeneralizedNode& node : generalizedNodes_) {
        if (node.id != nodeId) {
            continue;
        }
        for (Subnode& subnode : node.subnodes) {
            subnode.localCoord = rotatePointAboutAxis(subnode.localCoord, center, axis, angleRad);
            subnode.preciseLocalCoord = toVector3(subnode.localCoord);
        }
        if (isStlNode(node) || hasExternalRigidMesh(node)) {
            rotatePointList(node.meshVertices, center, axis, angleRad);
            if (hasExternalRigidMesh(node)) {
                rotatePointList(node.candidatePoints, center, axis, angleRad);
            }
        } else {
            syncPrimitiveMeshVertices(node);
        }
        if (!node.realJoint.isEmpty()) {
            auto options = node.realJoint.value(QStringLiteral("options")).toObject();
            const auto savedAxis = options.value(QStringLiteral("localAxis")).toArray();
            if (savedAxis.size() == 3) {
                const QVector3D direction(savedAxis[0].toDouble(), savedAxis[1].toDouble(), savedAxis[2].toDouble());
                const auto rotated = rotatePointAboutAxis(direction, QVector3D(), axis, angleRad);
                options.insert(QStringLiteral("localAxis"), QJsonArray{rotated.x(), rotated.y(), rotated.z()});
                node.realJoint.insert(QStringLiteral("options"), options);
            }
        }
        invalidateAutoGroups(true, true);
        clearSolutionGuess();
        syncSelfWeightLoads();
        return true;
    }
    return false;
}

bool GuiModel::scaleGeneralizedNode(int nodeId,
                                    const QVector3D& center,
                                    const QString& directionName,
                                    double scaleFactor) {
    if (!std::isfinite(scaleFactor) || scaleFactor <= 0.0) {
        return false;
    }

    for (GeneralizedNode& node : generalizedNodes_) {
        if (node.id != nodeId) {
            continue;
        }

        for (Subnode& subnode : node.subnodes) {
            std::vector<QVector3D> coord = {subnode.localCoord};
            scalePointList(coord, center, directionName, scaleFactor);
            subnode.localCoord = coord.front();
            subnode.preciseLocalCoord = toVector3(subnode.localCoord);
        }
        if (isStlNode(node) || hasExternalRigidMesh(node)) {
            scalePointList(node.meshVertices, center, directionName, scaleFactor);
            if (hasExternalRigidMesh(node)) {
                scalePointList(node.candidatePoints, center, directionName, scaleFactor);
            }
        } else {
            syncPrimitiveMeshVertices(node);
        }
        invalidateAutoGroups(true, true);
        clearSolutionGuess();
        syncSelfWeightLoads();
        return true;
    }
    return false;
}

int GuiModel::duplicateGeneralizedNodeTranslated(int nodeId,
                                                 const QVector3D& delta,
                                                 const QString& nameSuffix) {
    const GeneralizedNode* sourceNode = findGeneralizedNode(nodeId);
    if (sourceNode == nullptr) {
        return 0;
    }

    if (!sourceNode->realJoint.isEmpty()) {
        CopySelectionSpec selection;
        selection.generalizedNodeIds = {nodeId};
        CopySelectionResult result;
        if (duplicateSelectionTranslated(selection, delta, nameSuffix, &result) <= 0)
            return 0;
        for (int id : result.generalizedNodeIds) {
            const auto *copy = findGeneralizedNode(id);
            if (copy && copy->realJoint.value(QStringLiteral("parentNodeId")).toInt() == 0)
                return id;
        }
        return result.generalizedNodeIds.empty() ? 0 : result.generalizedNodeIds.front();
    }

    GeneralizedNode duplicate = *sourceNode;
    duplicate.id = nextGeneralizedNodeId();
    duplicate.name = nameSuffix.isEmpty() ? QStringLiteral("%1 Copy").arg(sourceNode->name)
                                          : QStringLiteral("%1%2").arg(sourceNode->name, nameSuffix);

    int nextSubId = nextSubnodeId();
    for (Subnode& subnode : duplicate.subnodes) {
        subnode.id = nextSubId++;
        subnode.localCoord += delta;
        subnode.preciseLocalCoord += toVector3(delta);
    }
    if (isStlNode(duplicate) || hasExternalRigidMesh(duplicate)) {
        translatePointList(duplicate.meshVertices, delta);
        if (hasExternalRigidMesh(duplicate)) {
            translatePointList(duplicate.candidatePoints, delta);
        }
    } else {
        syncPrimitiveMeshVertices(duplicate);
    }

    generalizedNodes_.push_back(std::move(duplicate));
    invalidateAutoGroups(true, true);
    clearSolutionGuess();
    syncSelfWeightLoads();
    return generalizedNodes_.back().id;
}

int GuiModel::duplicateSelectionTranslated(const CopySelectionSpec& selection,
                                           const QVector3D& delta,
                                           const QString& nameSuffix,
                                           CopySelectionResult* resultOut,
                                           QString* errorMessage) {
    if (errorMessage != nullptr) {
        errorMessage->clear();
    }
    CopySelectionResult result;

    std::vector<int> nodeIds;
    std::vector<int> elementIds;
    std::vector<int> beamElementIds;
    std::vector<int> superElementIds;
    std::vector<int> constraintIds;
    std::vector<int> pointLoadIds;
    std::vector<int> lineLoadIds;
    std::vector<int> surfaceLoadIds;
    std::vector<int> temperatureLoadIds;
    std::vector<int> inflationLoadIds;
    std::unordered_set<int> nodeIdSet;
    std::unordered_set<int> elementIdSet;
    std::unordered_set<int> beamElementIdSet;
    std::unordered_set<int> superElementIdSet;
    std::unordered_set<int> constraintIdSet;
    std::unordered_set<int> pointLoadIdSet;
    std::unordered_set<int> lineLoadIdSet;
    std::unordered_set<int> surfaceLoadIdSet;
    std::unordered_set<int> temperatureLoadIdSet;
    std::unordered_set<int> inflationLoadIdSet;

    auto appendUnique = [](std::vector<int>& ids, std::unordered_set<int>& seen, int id) {
        if (id > 0 && seen.insert(id).second) {
            ids.push_back(id);
        }
    };
    auto addOwnerForSubnode = [this, &appendUnique, &nodeIds, &nodeIdSet](int subnodeId) {
        const int ownerId = ownerNodeIdForSubnode(subnodeId);
        appendUnique(nodeIds, nodeIdSet, ownerId);
    };
    auto addElementWithNodes =
        [this, &appendUnique, &addOwnerForSubnode, &elementIds, &elementIdSet](int elementId) {
            appendUnique(elementIds, elementIdSet, elementId);
            const Element* element = findElement(elementId);
            if (element == nullptr) {
                return;
            }
            for (int subnodeId : element->subnodeIds) {
                addOwnerForSubnode(subnodeId);
            }
        };
    auto addBeamWithNodes =
        [this, &appendUnique, &addOwnerForSubnode, &beamElementIds, &beamElementIdSet](int beamElementId) {
            appendUnique(beamElementIds, beamElementIdSet, beamElementId);
            const BeamElement* beam = findBeamElement(beamElementId);
            if (beam == nullptr) {
                return;
            }
            addOwnerForSubnode(beam->startSubnodeId);
            addOwnerForSubnode(beam->endSubnodeId);
        };
    auto addSuperElementWithNodes =
        [this, &appendUnique, &addOwnerForSubnode, &superElementIds, &superElementIdSet](int superElementId) {
            appendUnique(superElementIds, superElementIdSet, superElementId);
            const SuperElement* superElement = findSuperElement(superElementId);
            if (superElement == nullptr) {
                return;
            }
            for (int subnodeId : superElement->subnodeIds) {
                addOwnerForSubnode(subnodeId);
            }
        };
    auto addConstraintWithNodes =
        [this, &appendUnique, &addOwnerForSubnode, &constraintIds, &constraintIdSet](int constraintId) {
            appendUnique(constraintIds, constraintIdSet, constraintId);
            const Constraint* constraint = findConstraint(constraintId);
            if (constraint == nullptr) {
                return;
            }
            for (int subnodeId : constraint->subnodeIds) {
                addOwnerForSubnode(subnodeId);
            }
        };

    for (int nodeId : selection.generalizedNodeIds) {
        appendUnique(nodeIds, nodeIdSet, nodeId);
    }
    for (int elementId : selection.elementIds) {
        addElementWithNodes(elementId);
    }
    for (int beamElementId : selection.beamElementIds) {
        addBeamWithNodes(beamElementId);
    }
    for (int superElementId : selection.superElementIds) {
        addSuperElementWithNodes(superElementId);
    }
    for (int constraintId : selection.constraintIds) {
        addConstraintWithNodes(constraintId);
    }
    for (int loadId : selection.pointLoadIds) {
        appendUnique(pointLoadIds, pointLoadIdSet, loadId);
        const PointLoad* load = findLoad(loadId);
        if (load != nullptr) {
            addOwnerForSubnode(load->targetSubnodeId);
        }
    }
    for (int loadId : selection.lineLoadIds) {
        appendUnique(lineLoadIds, lineLoadIdSet, loadId);
        const LineLoad* load = findLineLoad(loadId);
        if (load == nullptr) {
            continue;
        }
        if (load->targetKind == LineLoadTargetKind::BeamElement) {
            addBeamWithNodes(load->targetElementId);
        } else {
            addElementWithNodes(load->targetElementId);
        }
    }
    for (int loadId : selection.surfaceLoadIds) {
        appendUnique(surfaceLoadIds, surfaceLoadIdSet, loadId);
        const SurfaceLoad* load = findSurfaceLoad(loadId);
        if (load == nullptr) {
            continue;
        }
        for (int subnodeId : load->targetSubnodeIds) {
            addOwnerForSubnode(subnodeId);
        }
    }
    for (int loadId : selection.temperatureLoadIds) {
        appendUnique(temperatureLoadIds, temperatureLoadIdSet, loadId);
        const TemperatureLoad* load = findTemperatureLoad(loadId);
        if (load == nullptr) {
            continue;
        }
        for (const TemperatureLoadTarget& target : load->targets) {
            if (target.kind == TemperatureLoadTargetKind::BeamElement) {
                addBeamWithNodes(target.elementId);
            } else {
                addElementWithNodes(target.elementId);
            }
        }
    }
    for (int loadId : selection.inflationLoadIds) {
        appendUnique(inflationLoadIds, inflationLoadIdSet, loadId);
        const InflationLoad* load = findInflationLoad(loadId);
        if (load == nullptr) {
            continue;
        }
        for (int elementId : load->targetMembraneElementIds) {
            addElementWithNodes(elementId);
        }
    }

    // Parametric joint connectors and their owned hinges are copied together.
    for (std::size_t index = 0; index < nodeIds.size(); ++index) {
        const GeneralizedNode *node = findGeneralizedNode(nodeIds[index]);
        if (node == nullptr || node->realJoint.isEmpty())
            continue;
        const int parent = node->realJoint.value(QStringLiteral("parentNodeId")).toInt();
        if (parent > 0)
            appendUnique(nodeIds, nodeIdSet, parent);
        for (const QJsonValue &value : node->realJoint.value(QStringLiteral("constraintIds")).toArray())
            addConstraintWithNodes(value.toInt());
    }

    const bool requestedAnything = !nodeIds.empty()
                                   || !elementIds.empty()
                                   || !beamElementIds.empty()
                                   || !superElementIds.empty()
                                   || !constraintIds.empty()
                                   || !pointLoadIds.empty()
                                   || !lineLoadIds.empty()
                                   || !surfaceLoadIds.empty()
                                   || !temperatureLoadIds.empty()
                                   || !inflationLoadIds.empty();
    if (!requestedAnything) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("Nothing is selected to copy.");
        }
        return 0;
    }

    auto remapSubnodeIds = [](const std::vector<int>& sourceIds,
                              const std::unordered_map<int, int>& subnodeIdMap,
                              std::vector<int>* remappedIds) {
        remappedIds->clear();
        remappedIds->reserve(sourceIds.size());
        for (int subnodeId : sourceIds) {
            const auto it = subnodeIdMap.find(subnodeId);
            if (it == subnodeIdMap.end()) {
                return false;
            }
            remappedIds->push_back(it->second);
        }
        return true;
    };
    auto copyName = [](const QString& sourceName, const QString& suffix, const QString& fallback) {
        const QString base = sourceName.trimmed().isEmpty() ? fallback : sourceName.trimmed();
        return suffix.isEmpty() ? QStringLiteral("%1 Copy").arg(base)
                                : QStringLiteral("%1%2").arg(base, suffix);
    };

    std::unordered_map<int, int> subnodeIdMap;
    std::unordered_map<int, int> copiedOwnerIdMap;
    std::unordered_map<int, int> copiedConstraintIdMap;
    std::unordered_map<int, int> elementIdMap;
    std::unordered_map<int, int> beamElementIdMap;
    std::unordered_map<int, int> superElementIdMap;
    std::vector<GeneralizedNode> nodeCopies;
    int nextNodeIdValue = nextGeneralizedNodeId();
    int nextSubnodeIdValue = nextSubnodeId();
    const gt::math::Vector3 preciseDelta = toVector3(delta);
    nodeCopies.reserve(nodeIds.size());
    for (int nodeId : nodeIds) {
        const GeneralizedNode* sourceNode = findGeneralizedNode(nodeId);
        if (sourceNode == nullptr) {
            continue;
        }
        GeneralizedNode duplicate = *sourceNode;
        duplicate.id = nextNodeIdValue++;
        copiedOwnerIdMap.emplace(sourceNode->id, duplicate.id);
        duplicate.name = copyName(sourceNode->name,
                                  nameSuffix,
                                  QStringLiteral("Node %1").arg(sourceNode->id));
        for (Subnode& subnode : duplicate.subnodes) {
            const int sourceSubnodeId = subnode.id;
            subnode.id = nextSubnodeIdValue++;
            subnode.localCoord += delta;
            subnode.preciseLocalCoord += preciseDelta;
            subnodeIdMap.emplace(sourceSubnodeId, subnode.id);
        }
        if (isStlNode(duplicate) || hasExternalRigidMesh(duplicate)) {
            translatePointList(duplicate.meshVertices, delta);
            if (hasExternalRigidMesh(duplicate)) {
                translatePointList(duplicate.candidatePoints, delta);
            }
        } else {
            syncPrimitiveMeshVertices(duplicate);
        }
        result.generalizedNodeIds.push_back(duplicate.id);
        nodeCopies.push_back(std::move(duplicate));
    }

    struct ElementCopyPlan {
        Element source;
        int newId = 0;
        std::vector<int> subnodeIds;
    };
    std::vector<ElementCopyPlan> elementPlans;
    int nextElementIdValue = nextElementId();
    for (int elementId : elementIds) {
        const Element* sourceElement = findElement(elementId);
        if (sourceElement == nullptr) {
            continue;
        }
        std::vector<int> remappedIds;
        if (!remapSubnodeIds(sourceElement->subnodeIds, subnodeIdMap, &remappedIds)) {
            continue;
        }
        ElementCopyPlan plan;
        plan.source = *sourceElement;
        plan.newId = nextElementIdValue++;
        plan.subnodeIds = std::move(remappedIds);
        elementIdMap.emplace(sourceElement->id, plan.newId);
        elementPlans.push_back(std::move(plan));
    }

    struct BeamCopyPlan {
        BeamElement source;
        int newId = 0;
        int startSubnodeId = 0;
        int endSubnodeId = 0;
    };
    std::vector<BeamCopyPlan> beamPlans;
    int nextBeamElementIdValue = nextBeamElementId();
    for (int beamElementId : beamElementIds) {
        const BeamElement* sourceBeam = findBeamElement(beamElementId);
        if (sourceBeam == nullptr) {
            continue;
        }
        const auto startIt = subnodeIdMap.find(sourceBeam->startSubnodeId);
        const auto endIt = subnodeIdMap.find(sourceBeam->endSubnodeId);
        if (startIt == subnodeIdMap.end() || endIt == subnodeIdMap.end()) {
            continue;
        }
        BeamCopyPlan plan;
        plan.source = *sourceBeam;
        plan.newId = nextBeamElementIdValue++;
        plan.startSubnodeId = startIt->second;
        plan.endSubnodeId = endIt->second;
        beamElementIdMap.emplace(sourceBeam->id, plan.newId);
        beamPlans.push_back(std::move(plan));
    }

    struct SuperElementCopyPlan {
        SuperElement source;
        int newId = 0;
        std::vector<int> subnodeIds;
    };
    std::vector<SuperElementCopyPlan> superElementPlans;
    int nextSuperElementIdValue = nextSuperElementId();
    for (int superElementId : superElementIds) {
        const SuperElement* sourceSuperElement = findSuperElement(superElementId);
        if (sourceSuperElement == nullptr) {
            continue;
        }
        std::vector<int> remappedIds;
        if (!remapSubnodeIds(sourceSuperElement->subnodeIds, subnodeIdMap, &remappedIds)) {
            continue;
        }
        SuperElementCopyPlan plan;
        plan.source = *sourceSuperElement;
        plan.newId = nextSuperElementIdValue++;
        plan.subnodeIds = std::move(remappedIds);
        superElementIdMap.emplace(sourceSuperElement->id, plan.newId);
        superElementPlans.push_back(std::move(plan));
    }

    struct ConstraintCopyPlan {
        Constraint source;
        int newId = 0;
        std::vector<int> subnodeIds;
    };
    std::vector<ConstraintCopyPlan> constraintPlans;
    int nextConstraintIdValue = nextConstraintId();
    for (int constraintId : constraintIds) {
        const Constraint* sourceConstraint = findConstraint(constraintId);
        if (sourceConstraint == nullptr) {
            continue;
        }
        std::vector<int> remappedIds;
        if (!remapSubnodeIds(sourceConstraint->subnodeIds, subnodeIdMap, &remappedIds)) {
            continue;
        }
        ConstraintCopyPlan plan;
        plan.source = *sourceConstraint;
        plan.newId = nextConstraintIdValue++;
        copiedConstraintIdMap.emplace(sourceConstraint->id, plan.newId);
        plan.subnodeIds = std::move(remappedIds);
        constraintPlans.push_back(std::move(plan));
    }

    std::vector<PointLoad> pointLoadCopies;
    int nextPointLoadIdValue = nextLoadId();
    for (int loadId : pointLoadIds) {
        const PointLoad* sourceLoad = findLoad(loadId);
        if (sourceLoad == nullptr) {
            continue;
        }
        const auto targetIt = subnodeIdMap.find(sourceLoad->targetSubnodeId);
        if (targetIt == subnodeIdMap.end()) {
            continue;
        }
        PointLoad copy = *sourceLoad;
        copy.id = nextPointLoadIdValue++;
        copy.name = copyName(sourceLoad->name, nameSuffix, QStringLiteral("Load %1").arg(sourceLoad->id));
        copy.targetSubnodeId = targetIt->second;
        result.pointLoadIds.push_back(copy.id);
        pointLoadCopies.push_back(std::move(copy));
    }

    std::vector<LineLoad> lineLoadCopies;
    int nextLineLoadIdValue = nextLineLoadId();
    for (int loadId : lineLoadIds) {
        const LineLoad* sourceLoad = findLineLoad(loadId);
        if (sourceLoad == nullptr) {
            continue;
        }
        const std::unordered_map<int, int>& targetMap =
            sourceLoad->targetKind == LineLoadTargetKind::BeamElement ? beamElementIdMap : elementIdMap;
        const auto targetIt = targetMap.find(sourceLoad->targetElementId);
        if (targetIt == targetMap.end()) {
            continue;
        }
        LineLoad copy = *sourceLoad;
        copy.id = nextLineLoadIdValue++;
        copy.name = copyName(sourceLoad->name, nameSuffix, QStringLiteral("Line Load %1").arg(sourceLoad->id));
        copy.targetElementId = targetIt->second;
        result.lineLoadIds.push_back(copy.id);
        lineLoadCopies.push_back(std::move(copy));
    }

    std::vector<SurfaceLoad> surfaceLoadCopies;
    int nextSurfaceLoadIdValue = nextSurfaceLoadId();
    for (int loadId : surfaceLoadIds) {
        const SurfaceLoad* sourceLoad = findSurfaceLoad(loadId);
        if (sourceLoad == nullptr) {
            continue;
        }
        std::vector<int> remappedTargetIds;
        if (!remapSubnodeIds(sourceLoad->targetSubnodeIds, subnodeIdMap, &remappedTargetIds)) {
            continue;
        }
        std::vector<int> remappedHullIds;
        if (!sourceLoad->projectedHullSubnodeIds.empty()
            && !remapSubnodeIds(sourceLoad->projectedHullSubnodeIds, subnodeIdMap, &remappedHullIds)) {
            remappedHullIds.clear();
        }
        SurfaceLoad copy = *sourceLoad;
        copy.id = nextSurfaceLoadIdValue++;
        copy.name = copyName(sourceLoad->name, nameSuffix, QStringLiteral("Surface Load %1").arg(sourceLoad->id));
        copy.targetSubnodeIds = std::move(remappedTargetIds);
        copy.projectedHullSubnodeIds = std::move(remappedHullIds);
        copy.fittedPlaneOrigin += preciseDelta;
        result.surfaceLoadIds.push_back(copy.id);
        surfaceLoadCopies.push_back(std::move(copy));
    }

    std::vector<TemperatureLoad> temperatureLoadCopies;
    int nextTemperatureLoadIdValue = nextTemperatureLoadId();
    for (int loadId : temperatureLoadIds) {
        const TemperatureLoad* sourceLoad = findTemperatureLoad(loadId);
        if (sourceLoad == nullptr) {
            continue;
        }
        TemperatureLoad copy = *sourceLoad;
        copy.targets.clear();
        for (const TemperatureLoadTarget& target : sourceLoad->targets) {
            const std::unordered_map<int, int>& targetMap =
                target.kind == TemperatureLoadTargetKind::BeamElement ? beamElementIdMap : elementIdMap;
            const auto targetIt = targetMap.find(target.elementId);
            if (targetIt == targetMap.end()) {
                continue;
            }
            copy.targets.push_back(TemperatureLoadTarget{target.kind, targetIt->second});
        }
        if (copy.targets.empty()) {
            continue;
        }
        copy.id = nextTemperatureLoadIdValue++;
        copy.name = copyName(sourceLoad->name,
                             nameSuffix,
                             QStringLiteral("Temperature Load %1").arg(sourceLoad->id));
        result.temperatureLoadIds.push_back(copy.id);
        temperatureLoadCopies.push_back(std::move(copy));
    }

    std::vector<InflationLoad> inflationLoadCopies;
    int nextInflationLoadIdValue = nextInflationLoadId();
    for (int loadId : inflationLoadIds) {
        const InflationLoad* sourceLoad = findInflationLoad(loadId);
        if (sourceLoad == nullptr) {
            continue;
        }
        InflationLoad copy = *sourceLoad;
        copy.targetMembraneElementIds.clear();
        for (int elementId : sourceLoad->targetMembraneElementIds) {
            const auto targetIt = elementIdMap.find(elementId);
            if (targetIt != elementIdMap.end()) {
                copy.targetMembraneElementIds.push_back(targetIt->second);
            }
        }
        if (copy.targetMembraneElementIds.empty()) {
            continue;
        }
        copy.id = nextInflationLoadIdValue++;
        copy.name = copyName(sourceLoad->name, nameSuffix, QStringLiteral("Inflation Load %1").arg(sourceLoad->id));
        result.inflationLoadIds.push_back(copy.id);
        inflationLoadCopies.push_back(std::move(copy));
    }

    for (GeneralizedNode &node : nodeCopies) {
        if (node.realJoint.isEmpty())
            continue;
        const int parent = node.realJoint.value(QStringLiteral("parentNodeId")).toInt();
        if (parent > 0)
            node.realJoint.insert(QStringLiteral("parentNodeId"),
                                  copiedOwnerIdMap.contains(parent) ? copiedOwnerIdMap.at(parent) : 0);
        QJsonArray constraints;
        for (const QJsonValue &value : node.realJoint.value(QStringLiteral("constraintIds")).toArray())
            if (copiedConstraintIdMap.contains(value.toInt()))
                constraints.append(copiedConstraintIdMap.at(value.toInt()));
        node.realJoint.insert(QStringLiteral("constraintIds"), constraints);
        QJsonArray ports;
        for (const QJsonValue &value : node.realJoint.value(QStringLiteral("ports")).toArray()) {
            QJsonObject port = value.toObject();
            const int subnode = port.value(QStringLiteral("subnodeId")).toInt();
            const int element = port.value(QStringLiteral("elementId")).toInt();
            const auto &map = port.value(QStringLiteral("kind")).toString() == QStringLiteral("beam") ? beamElementIdMap
                                                                                                      : elementIdMap;
            if (!subnodeIdMap.contains(subnode) || !map.contains(element))
                continue;
            port.insert(QStringLiteral("subnodeId"), subnodeIdMap.at(subnode));
            port.insert(QStringLiteral("elementId"), map.at(element));
            ports.append(port);
        }
        node.realJoint.insert(QStringLiteral("ports"), ports);
    }

    if (nodeCopies.empty()) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("The selected objects could not be copied because their nodes could not be resolved.");
        }
        return 0;
    }

    generalizedNodes_.insert(generalizedNodes_.end(),
                             std::make_move_iterator(nodeCopies.begin()),
                             std::make_move_iterator(nodeCopies.end()));
    invalidateLookupCache();
    for (ElementCopyPlan& plan : elementPlans) {
        Element copy = std::move(plan.source);
        copy.id = plan.newId;
        copy.name = copyName(copy.name, nameSuffix, QStringLiteral("Element %1").arg(plan.newId));
        copy.subnodeIds = std::move(plan.subnodeIds);
        if (copy.membraneBoundarySourceElementId > 0) {
            const auto elementIt = elementIdMap.find(copy.membraneBoundarySourceElementId);
            copy.membraneBoundarySourceElementId =
                elementIt != elementIdMap.end() ? elementIt->second : 0;
        }
        if (copy.membraneBoundarySourceStartSubnodeId > 0) {
            const auto subnodeIt = subnodeIdMap.find(copy.membraneBoundarySourceStartSubnodeId);
            copy.membraneBoundarySourceStartSubnodeId =
                subnodeIt != subnodeIdMap.end() ? subnodeIt->second : 0;
        }
        if (copy.membraneBoundarySourceEndSubnodeId > 0) {
            const auto subnodeIt = subnodeIdMap.find(copy.membraneBoundarySourceEndSubnodeId);
            copy.membraneBoundarySourceEndSubnodeId =
                subnodeIt != subnodeIdMap.end() ? subnodeIt->second : 0;
        }
        result.elementIds.push_back(copy.id);
        elements_.push_back(std::move(copy));
    }
    for (BeamCopyPlan& plan : beamPlans) {
        BeamElement copy = std::move(plan.source);
        copy.id = plan.newId;
        copy.name = copyName(copy.name, nameSuffix, QStringLiteral("Beam %1").arg(plan.newId));
        copy.startSubnodeId = plan.startSubnodeId;
        copy.endSubnodeId = plan.endSubnodeId;
        copy.referenceStart += preciseDelta;
        copy.referenceEnd += preciseDelta;
        result.beamElementIds.push_back(copy.id);
        beamElements_.push_back(std::move(copy));
    }
    for (SuperElementCopyPlan& plan : superElementPlans) {
        SuperElement copy = std::move(plan.source);
        copy.id = plan.newId;
        copy.name = copyName(copy.name, nameSuffix, QStringLiteral("Super Element %1").arg(plan.newId));
        copy.subnodeIds = std::move(plan.subnodeIds);
        for (gt::math::Vector3& referenceCoord : copy.referenceCoords) {
            referenceCoord += preciseDelta;
        }
        result.superElementIds.push_back(copy.id);
        superElements_.push_back(std::move(copy));
    }
    for (ConstraintCopyPlan& plan : constraintPlans) {
        Constraint copy = std::move(plan.source);
        copy.id = plan.newId;
        copy.name = copyName(copy.name, nameSuffix, QStringLiteral("Constraint %1").arg(plan.newId));
        copy.subnodeIds = std::move(plan.subnodeIds);
        if (copy.type.trimmed().compare(QStringLiteral("Support"), Qt::CaseInsensitive) == 0) {
            copy.precisePrescribedTranslation += preciseDelta;
            copy.prescribedTranslation += delta;
        } else if (copy.type.trimmed().compare(QStringLiteral("Cylindrical"), Qt::CaseInsensitive) == 0
                   || copy.type.trimmed().compare(QStringLiteral("Prismatic"), Qt::CaseInsensitive) == 0) {
            copy.ratio = computeConstraintRatio(*this, copy.subnodeIds);
        }
        result.constraintIds.push_back(copy.id);
        constraints_.push_back(std::move(copy));
    }
    loads_.insert(loads_.end(),
                  std::make_move_iterator(pointLoadCopies.begin()),
                  std::make_move_iterator(pointLoadCopies.end()));
    lineLoads_.insert(lineLoads_.end(),
                      std::make_move_iterator(lineLoadCopies.begin()),
                      std::make_move_iterator(lineLoadCopies.end()));
    surfaceLoads_.insert(surfaceLoads_.end(),
                         std::make_move_iterator(surfaceLoadCopies.begin()),
                         std::make_move_iterator(surfaceLoadCopies.end()));
    temperatureLoads_.insert(temperatureLoads_.end(),
                             std::make_move_iterator(temperatureLoadCopies.begin()),
                             std::make_move_iterator(temperatureLoadCopies.end()));
    inflationLoads_.insert(inflationLoads_.end(),
                           std::make_move_iterator(inflationLoadCopies.begin()),
                           std::make_move_iterator(inflationLoadCopies.end()));

    if (result.totalCreated() <= 0) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("The selected objects could not be copied.");
        }
        return 0;
    }

    invalidateLookupCache();
    invalidateAutoGroups(!result.generalizedNodeIds.empty(),
                         !result.elementIds.empty() || !result.beamElementIds.empty());
    reconcileBeamNodeDofModes();
    clearSolutionGuess();
    syncSelfWeightLoads();
    if (resultOut != nullptr) {
        *resultOut = result;
    }
    return result.totalCreated();
}

void GuiModel::pruneRemovedContactReferences() {
    if (modelContactOptions_.isEmpty()) return;
    invalidateLookupCache();
    for (const auto* key : {"surfaceContacts", "pulleys"}) {
        if (!modelContactOptions_.contains(key)) continue;
        QJsonArray kept;
        for (const auto& entry : modelContactOptions_.value(key).toArray()) {
            const auto row = entry.toObject();
            if (row.contains("elementId")) {
                if (!findElement(row.value("elementId").toInt())) continue;
            } else if (!findGeneralizedNode(row.value("slaveBody").toInt()) ||
                       !findGeneralizedNode(row.value("masterBody").toInt())) {
                continue;
            }
            kept.append(row);
        }
        modelContactOptions_[key] = kept;
    }
}

bool GuiModel::removeGeneralizedNode(int nodeId) {
    return removeGeneralizedNodes(QVector<int>{nodeId}) > 0;
}

int GuiModel::removeGeneralizedNodes(const QVector<int>& nodeIds) {
    if (nodeIds.isEmpty()) {
        return 0;
    }

    QSet<int> requestedNodeIds;
    requestedNodeIds.reserve(nodeIds.size());
    for (int nodeId : nodeIds) {
        if (nodeId > 0) {
            requestedNodeIds.insert(nodeId);
        }
    }
    if (requestedNodeIds.isEmpty()) {
        return 0;
    }

    for (const GeneralizedNode &node : generalizedNodes_) {
        if (requestedNodeIds.contains(node.realJoint.value(QStringLiteral("parentNodeId")).toInt()))
            requestedNodeIds.insert(node.id);
    }

    QSet<int> removedNodeIds;
    QSet<int> removedSubnodeIds;
    removedNodeIds.reserve(requestedNodeIds.size());
    for (const GeneralizedNode& node : generalizedNodes_) {
        if (!requestedNodeIds.contains(node.id)) {
            continue;
        }
        removedNodeIds.insert(node.id);
        for (const Subnode& subnode : node.subnodes) {
            removedSubnodeIds.insert(subnode.id);
        }
    }
    if (removedNodeIds.isEmpty()) {
        return 0;
    }

    const auto oldSize = generalizedNodes_.size();
    std::erase_if(generalizedNodes_, [&removedNodeIds](const GeneralizedNode& node) {
        return removedNodeIds.contains(node.id);
    });
    const int removedCount = static_cast<int>(oldSize - generalizedNodes_.size());

    auto referencesRemovedSubnode = [&removedSubnodeIds](const std::vector<int>& ids) {
        return std::any_of(ids.begin(), ids.end(), [&removedSubnodeIds](int id) {
            return removedSubnodeIds.contains(id);
        });
    };

    std::erase_if(elements_, [&referencesRemovedSubnode](const Element& element) {
        return referencesRemovedSubnode(element.subnodeIds);
    });
    std::erase_if(loads_, [&removedSubnodeIds](const PointLoad& load) {
        return removedSubnodeIds.contains(load.targetSubnodeId);
    });
    std::erase_if(surfaceLoads_, [&referencesRemovedSubnode](const SurfaceLoad& load) {
        return referencesRemovedSubnode(load.targetSubnodeIds)
               || referencesRemovedSubnode(load.projectedHullSubnodeIds);
    });
    std::erase_if(constraints_, [&referencesRemovedSubnode](const Constraint& constraint) {
        return referencesRemovedSubnode(constraint.subnodeIds);
    });
    std::erase_if(superElements_, [&referencesRemovedSubnode](const SuperElement& superElement) {
        return referencesRemovedSubnode(superElement.subnodeIds);
    });
    std::erase_if(beamElements_, [&removedSubnodeIds](const BeamElement& beamElement) {
        return removedSubnodeIds.contains(beamElement.startSubnodeId)
               || removedSubnodeIds.contains(beamElement.endSubnodeId);
    });
    // Erasing nodes and members shifts cached vector indices. Dependent-load
    // cleanup below must resolve references against the surviving objects.
    invalidateLookupCache();
    pruneRemovedContactReferences();
    std::erase_if(lineLoads_, [this](const LineLoad& load) {
        return load.targetKind == LineLoadTargetKind::LineElement
                   ? findElement(load.targetElementId) == nullptr
                   : findBeamElement(load.targetElementId) == nullptr;
    });
    std::erase_if(temperatureLoads_, [this](TemperatureLoad& load) {
        std::erase_if(load.targets, [this](const TemperatureLoadTarget& target) {
            return target.kind == TemperatureLoadTargetKind::LineElement
                       ? !isSupportedTemperatureLineElement(findElement(target.elementId))
                       : findBeamElement(target.elementId) == nullptr;
        });
        return load.targets.empty();
    });
    std::erase_if(inflationLoads_, [this](InflationLoad& load) {
        std::erase_if(load.targetMembraneElementIds, [this](int elementId) {
            const Element* element = findElement(elementId);
            return element == nullptr || !isMembraneElement(*element) || element->analysisType != 1;
        });
        return load.targetMembraneElementIds.empty();
    });
    invalidateLookupCache();
    reconcileBeamNodeDofModes();
    invalidateAutoGroups(true, true);
    clearSolutionGuess();
    syncSelfWeightLoads();
    // Self-weight generation can perform lookups before appending new loads.
    // Keep every lookup correct, including inside an outer bulk mutation.
    invalidateLookupCache();
    return removedCount;
}

bool GuiModel::removeSubnode(int subnodeId) {
    for (GeneralizedNode& node : generalizedNodes_) {
        auto subnodeIt = std::find_if(node.subnodes.begin(), node.subnodes.end(), [subnodeId](const Subnode& subnode) {
            return subnode.id == subnodeId;
        });
        if (subnodeIt == node.subnodes.end()) {
            continue;
        }
        const std::size_t removedIndex = static_cast<std::size_t>(std::distance(node.subnodes.begin(), subnodeIt));
        node.subnodes.erase(subnodeIt);
        if (hasExternalRigidMesh(node)) {
            if (removedIndex < node.candidatePoints.size()) {
                node.candidatePoints.erase(node.candidatePoints.begin() + static_cast<std::ptrdiff_t>(removedIndex));
            }
            if (removedIndex < node.selectedAnchorMask.size()) {
                node.selectedAnchorMask.erase(node.selectedAnchorMask.begin() + static_cast<std::ptrdiff_t>(removedIndex));
            }
        } else {
            rebuildPrimitiveMesh(node);
        }

        removeItemsReferencingSubnodes({subnodeId});
        reconcileBeamNodeDofModes();
        invalidateAutoGroups(true, true);
        clearSolutionGuess();
        syncSelfWeightLoads();
        return true;
    }
    return false;
}

void GuiModel::removeItemsReferencingSubnodes(const std::vector<int>& subnodeIds) {
    const std::unordered_set<int> ids(subnodeIds.begin(), subnodeIds.end());
    if (ids.empty()) {
        return;
    }
    const auto referencesAny = [&ids](const std::vector<int>& refs) {
        return std::any_of(refs.begin(), refs.end(), [&ids](int id) { return ids.contains(id); });
    };
    std::erase_if(elements_, [&](const Element& element) {
        return referencesAny(element.subnodeIds);
    });
    std::erase_if(loads_, [&ids](const PointLoad& load) {
        return ids.contains(load.targetSubnodeId);
    });
    std::erase_if(surfaceLoads_, [&](const SurfaceLoad& load) {
        return referencesAny(load.targetSubnodeIds) || referencesAny(load.projectedHullSubnodeIds);
    });
    std::erase_if(constraints_, [&](const Constraint& constraint) {
        return referencesAny(constraint.subnodeIds);
    });
    std::erase_if(superElements_, [&](const SuperElement& superElement) {
        return referencesAny(superElement.subnodeIds);
    });
    std::erase_if(beamElements_, [&ids](const BeamElement& beamElement) {
        return ids.contains(beamElement.startSubnodeId) || ids.contains(beamElement.endSubnodeId);
    });
    // 元素表变了，按 id 的查找缓存需在下面的 find* 之前失效。
    invalidateLookupCache();
    pruneRemovedContactReferences();
    std::erase_if(lineLoads_, [this](const LineLoad& load) {
        return load.targetKind == LineLoadTargetKind::LineElement
                   ? findElement(load.targetElementId) == nullptr
                   : findBeamElement(load.targetElementId) == nullptr;
    });
    std::erase_if(temperatureLoads_, [this](TemperatureLoad& load) {
        std::erase_if(load.targets, [this](const TemperatureLoadTarget& target) {
            return target.kind == TemperatureLoadTargetKind::LineElement
                       ? !isSupportedTemperatureLineElement(findElement(target.elementId))
                       : findBeamElement(target.elementId) == nullptr;
        });
        return load.targets.empty();
    });
    std::erase_if(inflationLoads_, [this](InflationLoad& load) {
        std::erase_if(load.targetMembraneElementIds, [this](int elementId) {
            const Element* element = findElement(elementId);
            return element == nullptr || !isMembraneElement(*element) || element->analysisType != 1;
        });
        return load.targetMembraneElementIds.empty();
    });
    invalidateLookupCache();
}

bool GuiModel::removeElement(int elementId) {
    const auto oldSize = elements_.size();
    std::erase_if(elements_, [elementId](const Element& element) {
        return element.id == elementId;
    });
    if (elements_.size() != oldSize) {
        std::erase_if(lineLoads_, [elementId](const LineLoad& load) {
            return load.targetKind == LineLoadTargetKind::LineElement
                   && load.targetElementId == elementId;
        });
        std::erase_if(temperatureLoads_, [elementId](TemperatureLoad& load) {
            std::erase_if(load.targets, [elementId](const TemperatureLoadTarget& target) {
                return target.kind == TemperatureLoadTargetKind::LineElement
                       && target.elementId == elementId;
            });
            return load.targets.empty();
        });
        std::erase_if(inflationLoads_, [elementId](InflationLoad& load) {
            std::erase_if(load.targetMembraneElementIds, [elementId](int targetElementId) {
                return targetElementId == elementId;
            });
            return load.targetMembraneElementIds.empty();
        });
        pruneRemovedContactReferences();
        invalidateAutoGroups(false, true);
        clearSolutionGuess();
        syncSelfWeightLoads();
    }
    return elements_.size() != oldSize;
}

int GuiModel::removeElements(const QVector<int>& elementIds) {
    if (elementIds.isEmpty()) {
        return 0;
    }

    QSet<int> idsToRemove;
    idsToRemove.reserve(elementIds.size());
    for (int elementId : elementIds) {
        if (elementId > 0) {
            idsToRemove.insert(elementId);
        }
    }
    if (idsToRemove.isEmpty()) {
        return 0;
    }

    const auto oldSize = elements_.size();
    std::erase_if(elements_, [&idsToRemove](const Element& element) {
        return idsToRemove.contains(element.id);
    });
    const int removedCount = static_cast<int>(oldSize - elements_.size());
    if (removedCount <= 0) {
        return 0;
    }

    std::erase_if(lineLoads_, [&idsToRemove](const LineLoad& load) {
        return load.targetKind == LineLoadTargetKind::LineElement
               && idsToRemove.contains(load.targetElementId);
    });
    std::erase_if(temperatureLoads_, [&idsToRemove](TemperatureLoad& load) {
        std::erase_if(load.targets, [&idsToRemove](const TemperatureLoadTarget& target) {
            return target.kind == TemperatureLoadTargetKind::LineElement
                   && idsToRemove.contains(target.elementId);
        });
        return load.targets.empty();
    });
    std::erase_if(inflationLoads_, [&idsToRemove](InflationLoad& load) {
        std::erase_if(load.targetMembraneElementIds, [&idsToRemove](int elementId) {
            return idsToRemove.contains(elementId);
        });
        return load.targetMembraneElementIds.empty();
    });
    pruneRemovedContactReferences();
    invalidateAutoGroups(false, true);
    clearSolutionGuess();
    syncSelfWeightLoads();
    return removedCount;
}

bool GuiModel::removeLoadGroup(int groupId) {
    const auto groupOldSize = loadGroups_.size();
    bool removedSelfWeightGroup = false;
    std::erase_if(loadGroups_, [groupId, &removedSelfWeightGroup](const LoadGroup& group) {
        const bool shouldRemove = group.id == groupId && !group.autoGenerated;
        if (shouldRemove) {
            removedSelfWeightGroup =
                group.name.trimmed().compare(QStringLiteral("self-weight"), Qt::CaseInsensitive) == 0;
        }
        return shouldRemove;
    });
    if (loadGroups_.size() == groupOldSize) {
        return false;
    }
    std::erase_if(loads_, [groupId](const PointLoad& load) {
        return load.groupId == groupId;
    });
    std::erase_if(lineLoads_, [groupId](const LineLoad& load) {
        return load.groupId == groupId;
    });
    std::erase_if(surfaceLoads_, [groupId](const SurfaceLoad& load) {
        return load.groupId == groupId;
    });
    std::erase_if(temperatureLoads_, [groupId](const TemperatureLoad& load) {
        return load.groupId == groupId;
    });
    std::erase_if(inflationLoads_, [groupId](const InflationLoad& load) {
        return load.groupId == groupId;
    });
    ensureDefaultLoadGroup();
    clearSolutionGuess();
    if (removedSelfWeightGroup) {
        syncSelfWeightLoads();
    }
    return true;
}

bool GuiModel::removeLoad(int loadId) {
    const auto oldSize = loads_.size();
    std::erase_if(loads_, [loadId](const PointLoad& load) {
        return load.id == loadId;
    });
    if (loads_.size() != oldSize) {
        clearSolutionGuess();
    }
    return loads_.size() != oldSize;
}

bool GuiModel::removeLineLoad(int loadId) {
    const auto oldSize = lineLoads_.size();
    std::erase_if(lineLoads_, [loadId](const LineLoad& load) {
        return load.id == loadId;
    });
    if (lineLoads_.size() != oldSize) {
        clearSolutionGuess();
    }
    return lineLoads_.size() != oldSize;
}

bool GuiModel::removeSurfaceLoad(int loadId) {
    const auto oldSize = surfaceLoads_.size();
    std::erase_if(surfaceLoads_, [loadId](const SurfaceLoad& load) {
        return load.id == loadId;
    });
    if (surfaceLoads_.size() != oldSize) {
        clearSolutionGuess();
    }
    return surfaceLoads_.size() != oldSize;
}

bool GuiModel::removeTemperatureLoad(int loadId) {
    const auto oldSize = temperatureLoads_.size();
    std::erase_if(temperatureLoads_, [loadId](const TemperatureLoad& load) {
        return load.id == loadId;
    });
    if (temperatureLoads_.size() != oldSize) {
        clearSolutionGuess();
    }
    return temperatureLoads_.size() != oldSize;
}

bool GuiModel::removeInflationLoad(int loadId) {
    const auto oldSize = inflationLoads_.size();
    std::erase_if(inflationLoads_, [loadId](const InflationLoad& load) {
        return load.id == loadId;
    });
    if (inflationLoads_.size() != oldSize) {
        clearSolutionGuess();
    }
    return inflationLoads_.size() != oldSize;
}

bool GuiModel::removeConstraint(int constraintId) {
    const auto oldSize = constraints_.size();
    std::erase_if(constraints_, [constraintId](const Constraint& constraint) {
        return constraint.id == constraintId;
    });
    if (constraints_.size() != oldSize) {
        clearSolutionGuess();
    }
    return constraints_.size() != oldSize;
}

bool GuiModel::removeSuperElement(int superElementId) {
    const auto oldSize = superElements_.size();
    std::erase_if(superElements_, [superElementId](const SuperElement& superElement) {
        return superElement.id == superElementId;
    });
    if (superElements_.size() != oldSize) {
        clearSolutionGuess();
    }
    return superElements_.size() != oldSize;
}

bool GuiModel::removeBeamElement(int beamElementId) {
    const auto oldSize = beamElements_.size();
    std::erase_if(beamElements_, [beamElementId](const BeamElement& beamElement) {
        return beamElement.id == beamElementId;
    });
    if (beamElements_.size() != oldSize) {
        std::erase_if(lineLoads_, [beamElementId](const LineLoad& load) {
            return load.targetKind == LineLoadTargetKind::BeamElement
                   && load.targetElementId == beamElementId;
        });
        std::erase_if(temperatureLoads_, [beamElementId](TemperatureLoad& load) {
            std::erase_if(load.targets, [beamElementId](const TemperatureLoadTarget& target) {
                return target.kind == TemperatureLoadTargetKind::BeamElement
                       && target.elementId == beamElementId;
            });
            return load.targets.empty();
        });
        // The beam index shifted; inside a bulk mutation syncSelfWeightLoads()
        // is deferred and would not invalidate it.
        invalidateLookupCache();
        reconcileBeamNodeDofModes();
        clearSolutionGuess();
        syncSelfWeightLoads();
    }
    return beamElements_.size() != oldSize;
}

int GuiModel::removeBeamElements(const QVector<int>& beamElementIds) {
    if (beamElementIds.isEmpty()) {
        return 0;
    }

    QSet<int> idsToRemove;
    idsToRemove.reserve(beamElementIds.size());
    for (int beamElementId : beamElementIds) {
        if (beamElementId > 0) {
            idsToRemove.insert(beamElementId);
        }
    }
    if (idsToRemove.isEmpty()) {
        return 0;
    }

    const auto oldSize = beamElements_.size();
    std::erase_if(beamElements_, [&idsToRemove](const BeamElement& beamElement) {
        return idsToRemove.contains(beamElement.id);
    });
    const int removedCount = static_cast<int>(oldSize - beamElements_.size());
    if (removedCount <= 0) {
        return 0;
    }

    std::erase_if(lineLoads_, [&idsToRemove](const LineLoad& load) {
        return load.targetKind == LineLoadTargetKind::BeamElement
               && idsToRemove.contains(load.targetElementId);
    });
    std::erase_if(temperatureLoads_, [&idsToRemove](TemperatureLoad& load) {
        std::erase_if(load.targets, [&idsToRemove](const TemperatureLoadTarget& target) {
            return target.kind == TemperatureLoadTargetKind::BeamElement
                   && idsToRemove.contains(target.elementId);
        });
        return load.targets.empty();
    });
    invalidateLookupCache();
    reconcileBeamNodeDofModes();
    clearSolutionGuess();
    syncSelfWeightLoads();
    return removedCount;
}

bool GuiModel::removeNodeGroup(int groupId) {
    const auto oldSize = nodeGroups_.size();
    std::erase_if(nodeGroups_, [groupId](const ItemGroup& group) {
        return group.id == groupId;
    });
    return nodeGroups_.size() != oldSize;
}

bool GuiModel::removeElementGroup(int groupId) {
    const auto oldSize = elementGroups_.size();
    std::erase_if(elementGroups_, [groupId](const ItemGroup& group) {
        return group.id == groupId;
    });
    return elementGroups_.size() != oldSize;
}

bool GuiModel::canCreateTwoPointElement() const noexcept {
    return totalInteractiveSubnodeCount() >= 2;
}

std::pair<int, int> GuiModel::firstTwoSubnodeIds() const noexcept {
    int firstId = 0;
    int secondId = 0;
    for (const GeneralizedNode& node : generalizedNodes_) {
        for (std::size_t idx = 0; idx < node.subnodes.size(); ++idx) {
            const Subnode& subnode = node.subnodes[idx];
            if (!(subnode.active || isExternalMeshSelectedSubnode(node, idx))) {
                continue;
            }
            if (firstId <= 0) {
                firstId = subnode.id;
            } else if (secondId <= 0) {
                secondId = subnode.id;
                return {firstId, secondId};
            }
        }
    }
    return {firstId, secondId};
}

int GuiModel::totalSubnodeCount() const noexcept {
    int count = 0;
    for (const GeneralizedNode& node : generalizedNodes_) {
        for (const Subnode& subnode : node.subnodes) {
            if (subnode.active) {
                ++count;
            }
        }
    }
    return count;
}

int GuiModel::totalInteractiveSubnodeCount() const noexcept {
    int count = 0;
    for (const GeneralizedNode& node : generalizedNodes_) {
        for (std::size_t idx = 0; idx < node.subnodes.size(); ++idx) {
            const Subnode& subnode = node.subnodes[idx];
            if (subnode.active || isExternalMeshSelectedSubnode(node, idx)) {
                ++count;
            }
        }
    }
    return count;
}

int GuiModel::loadCountForGroup(int groupId) const noexcept {
    int count = 0;
    for (const PointLoad& load : loads_) {
        if (load.groupId == groupId) {
            ++count;
        }
    }
    for (const LineLoad& load : lineLoads_) {
        if (load.groupId == groupId) {
            ++count;
        }
    }
    for (const SurfaceLoad& load : surfaceLoads_) {
        if (load.groupId == groupId) {
            ++count;
        }
    }
    for (const TemperatureLoad& load : temperatureLoads_) {
        if (load.groupId == groupId) {
            ++count;
        }
    }
    for (const InflationLoad& load : inflationLoads_) {
        if (load.groupId == groupId) {
            ++count;
        }
    }
    return count;
}

QString GuiModel::describeLoadGroup(int groupId) const {
    for (const LoadGroup& group : loadGroups_) {
        if (group.id != groupId) {
            continue;
        }
        if (group.autoGenerated) {
            return QStringLiteral("automatic");
        }
        return QStringLiteral("%1 loads").arg(loadCountForGroup(groupId));
    }
    return QString();
}

void GuiModel::setSolutionGuess(const SolutionGuess& solutionGuess) {
    solutionGuess_ = normalizeSolutionGuess(solutionGuess);
}

void GuiModel::setSolutionGuess(const std::vector<double>& values,
                                int dofNumber,
                                int constraintNumber,
                                int unknownNumber,
                                const QString& source) {
    SolutionGuess solutionGuess;
    solutionGuess.values = values;
    solutionGuess.dofNumber = dofNumber;
    solutionGuess.constraintNumber = constraintNumber;
    solutionGuess.unknownNumber = unknownNumber;
    solutionGuess.source = source;
    setSolutionGuess(solutionGuess);
}

void GuiModel::clearSolutionGuess() {
    if (bulkMutationDepth_ > 0) {
        pendingBulkClearSolutionGuess_ = true;
        return;
    }
    solutionGuess_ = emptySolutionGuess();
    invalidateLookupCache();
}

void GuiModel::setNodeGroups(std::vector<ItemGroup> groups) {
    nodeGroups_ = normalizeGroups(std::move(groups), QStringLiteral("node"));
}

void GuiModel::setElementGroups(std::vector<ItemGroup> groups) {
    std::vector<ItemGroup> beamGroups;
    beamGroups.reserve(elementGroups_.size());
    for (const ItemGroup& group : elementGroups_) {
        if (group.objectType.trimmed().compare(QStringLiteral("beam"), Qt::CaseInsensitive) == 0) {
            beamGroups.push_back(group);
        }
    }
    elementGroups_ = normalizeGroups(std::move(groups), QStringLiteral("element"));
    beamGroups = normalizeGroups(std::move(beamGroups), QStringLiteral("beam"));
    elementGroups_.insert(elementGroups_.end(),
                          std::make_move_iterator(beamGroups.begin()),
                          std::make_move_iterator(beamGroups.end()));
    std::vector<int> usedElementGroupIds;
    usedElementGroupIds.reserve(elementGroups_.size());
    for (ItemGroup& group : elementGroups_) {
        if (group.id <= 0
            || std::find(usedElementGroupIds.begin(), usedElementGroupIds.end(), group.id) != usedElementGroupIds.end()) {
            int nextId = 1;
            while (std::find(usedElementGroupIds.begin(), usedElementGroupIds.end(), nextId) != usedElementGroupIds.end()) {
                ++nextId;
            }
            group.id = nextId;
        }
        usedElementGroupIds.push_back(group.id);
    }
}

void GuiModel::setBeamElementGroups(std::vector<ItemGroup> groups) {
    std::vector<ItemGroup> elementGroups;
    elementGroups.reserve(elementGroups_.size());
    for (const ItemGroup& group : elementGroups_) {
        if (group.objectType.trimmed().compare(QStringLiteral("beam"), Qt::CaseInsensitive) != 0) {
            elementGroups.push_back(group);
        }
    }
    elementGroups_ = normalizeGroups(std::move(elementGroups), QStringLiteral("element"));
    groups = normalizeGroups(std::move(groups), QStringLiteral("beam"));
    elementGroups_.insert(elementGroups_.end(),
                          std::make_move_iterator(groups.begin()),
                          std::make_move_iterator(groups.end()));
    std::vector<int> usedElementGroupIds;
    usedElementGroupIds.reserve(elementGroups_.size());
    for (ItemGroup& group : elementGroups_) {
        if (group.id <= 0
            || std::find(usedElementGroupIds.begin(), usedElementGroupIds.end(), group.id) != usedElementGroupIds.end()) {
            int nextId = 1;
            while (std::find(usedElementGroupIds.begin(), usedElementGroupIds.end(), nextId) != usedElementGroupIds.end()) {
                ++nextId;
            }
            group.id = nextId;
        }
        usedElementGroupIds.push_back(group.id);
    }
}

bool GuiModel::setLineElementSection(int elementId,
                                     const QString& sectionLibraryKind,
                                     const QString& sectionName,
                                     const QJsonObject& sectionParameters) {
    // Indexed lookup: templates call this once per member, and a linear scan
    // made a 300x300 cable net with a chosen section take ~40 s.
    Element* element = findElementMutable(elementId);
    if (element == nullptr || !isLineElement(*element) || isAxialSpring(*element)) {
        return false;
    }
    element->sectionLibraryKind = sectionLibraryKind.trimmed().toLower();
    element->sectionName = sectionName.trimmed();
    const auto previousPulley = elementPulleyDefaults(*element);
    element->sectionParameters = retainPulleyParameters(element->sectionParameters, sectionParameters);
    if (previousPulley != elementPulleyDefaults(*element)) clearSolutionGuess();
    return true;
}

bool GuiModel::setBeamElementSection(int beamElementId,
                                     const QString& sectionLibraryKind,
                                     const QString& sectionName,
                                     const QJsonObject& sectionParameters) {
    BeamElement* beamElement = findBeamElementMutable(beamElementId);
    if (beamElement == nullptr) {
        return false;
    }
    const auto previousFactors = gt::analysis::beamShearFactors(*beamElement);
    beamElement->sectionLibraryKind = sectionLibraryKind.trimmed().toLower();
    beamElement->sectionName = sectionName.trimmed();
    beamElement->sectionParameters = sectionParameters;
    if (previousFactors != gt::analysis::beamShearFactors(*beamElement)) clearSolutionGuess();
    return true;
}

void GuiModel::clearNodeGroups() {
    nodeGroups_.clear();
}

void GuiModel::clearElementGroups() {
    elementGroups_.clear();
}

void GuiModel::setUnitInputMetadata(const QHash<QString, UnitInputRecord>& metadata) {
    unitInputMetadata_ = metadata;
}

void GuiModel::setUnitInputMetadata(QHash<QString, UnitInputRecord>&& metadata) {
    unitInputMetadata_ = std::move(metadata);
}

void GuiModel::setUnitInputRecord(const QString& key, const UnitInputRecord& record) {
    const QString normalizedKey = key.trimmed();
    if (normalizedKey.isEmpty()) {
        return;
    }
    unitInputMetadata_.insert(normalizedKey, record);
}

void GuiModel::setUnitInputRecords(const std::vector<std::pair<QString, UnitInputRecord>>& records) {
    unitInputMetadata_.reserve(unitInputMetadata_.size() + static_cast<qsizetype>(records.size()));
    for (const auto& [key, record] : records) {
        const QString normalizedKey = key.trimmed();
        if (!normalizedKey.isEmpty()) {
            unitInputMetadata_.insert(normalizedKey, record);
        }
    }
}

UnitInputRecord GuiModel::unitInputRecord(const QString& key, const UnitInputRecord& fallback) const {
    const auto it = unitInputMetadata_.constFind(key.trimmed());
    return it == unitInputMetadata_.constEnd() ? fallback : it.value();
}

void GuiModel::setMembraneCuttingSettings(const QJsonObject& settings) {
    membraneCuttingSettings_ = settings;
}

void GuiModel::clearMembraneCuttingSettings() {
    membraneCuttingSettings_ = QJsonObject();
}

void GuiModel::setGradientAnalysisState(const QJsonObject& state) {
    gradientAnalysisState_ = state;
}

void GuiModel::clearGradientAnalysisState() {
    gradientAnalysisState_ = QJsonObject();
}

void GuiModel::setGroundContactOptions(const GroundContactOptions& options, bool clearGuess) {
    groundContactOptions_ = options;
    groundContactOptions_.stiffness = std::max(0.0, groundContactOptions_.stiffness);
    groundContactOptions_.smoothWidth = std::max(1.0e-12, groundContactOptions_.smoothWidth);
    groundContactOptions_.dampingRatio =
        std::isfinite(groundContactOptions_.dampingRatio)
            ? std::clamp(groundContactOptions_.dampingRatio, 0.0, 5.0)
            : 0.0;
    groundContactOptions_.planeSize = std::max(1.0, groundContactOptions_.planeSize);
    if (clearGuess) {
        clearSolutionGuess();
    }
}

void GuiModel::clearGroundContactOptions(bool clearGuess) {
    groundContactOptions_ = GroundContactOptions();
    if (clearGuess) {
        clearSolutionGuess();
    }
}

bool GuiModel::applySolvedSubnodeCoords(const std::unordered_map<int, gt::math::Vector3>& coords,
                                        bool syncDerivedState) {
    if (coords.empty()) {
        return false;
    }

    auto contacts = modelContactOptions_.value("surfaceContacts").toArray();
    QSet<int> contactBodies;
    for (const auto& item : contacts) {
        const auto row = item.toObject();
        contactBodies.insert(row.value("masterBody").toInt());
        contactBodies.insert(row.value("slaveBody").toInt());
    }
    bool updatedContacts = false;
    bool changed = false;
    for (GeneralizedNode& node : generalizedNodes_) {
        bool nodeChanged = false;
        std::vector<QVector3D> oldCoords;
        oldCoords.reserve(node.subnodes.size());
        for (const Subnode& subnode : node.subnodes) {
            oldCoords.push_back(subnode.localCoord);
        }

        for (Subnode& subnode : node.subnodes) {
            const auto solvedIt = coords.find(subnode.id);
            if (solvedIt == coords.end()) {
                continue;
            }
            subnode.preciseLocalCoord = solvedIt->second;
            syncSubnodeDisplayCoord(subnode);
            nodeChanged = true;
        }

        if (!nodeChanged) {
            continue;
        }

        const bool external = isStlNode(node) || hasExternalRigidMesh(node);
        const bool attached = contactBodies.contains(node.id);
        QString oldKey;
        detail::SolvedContactPose pose;
        if (external || attached) {
            std::vector<QVector3D> displayCoords;
            displayCoords.reserve(node.subnodes.size());
            for (const Subnode& subnode : node.subnodes) {
                displayCoords.push_back(subnode.localCoord);
            }
            QVector3D shift;
            if (displayCoords != oldCoords
                && bestFitRigidTransform(oldCoords, displayCoords, &pose.rotation, &shift)) {
                if (attached) {
                    pose.translation = gt::math::Vector3(shift.x(), shift.y(), shift.z());
                    if (pose.matches(oldCoords, displayCoords)) oldKey = faceGeometryKey(node);
                }
                if (external) transformPointListRigid(node.meshVertices, pose.rotation, shift);
            }
        }
        if (external) {
            syncExternalMeshAnchorState(node);
        } else {
            syncPrimitiveMeshVertices(node);
        }
        if (!oldKey.isEmpty()) {
            pose.apply(node, oldKey, contacts);
            updatedContacts = true;
        }
        changed = true;
    }
    if (updatedContacts) modelContactOptions_.insert("surfaceContacts", contacts);

    if (changed && syncDerivedState) {
        for (Constraint& constraint : constraints_) {
            if (constraint.type.trimmed().compare(QStringLiteral("Support"), Qt::CaseInsensitive) != 0
                || constraint.subnodeIds.empty()) {
                continue;
            }
            const auto solvedIt = coords.find(constraint.subnodeIds.front());
            if (solvedIt == coords.end()) {
                continue;
            }
            constraint.precisePrescribedTranslation = solvedIt->second;
            syncConstraintDisplayTranslation(constraint);
        }
        invalidateAutoGroups(true, true);
        clearSolutionGuess();
        syncSelfWeightLoads();
    }

    return changed;
}

void GuiModel::applyElementForceValues(const std::vector<int>& elementIds,
                                       const std::vector<double>& elementForces) {
    if (elementForces.empty()) {
        return;
    }

    std::unordered_map<int, std::size_t> elementIndexById;
    elementIndexById.reserve(elements_.size());
    for (std::size_t idx = 0; idx < elements_.size(); ++idx) {
        elementIndexById.emplace(elements_[idx].id, idx);
    }

    const std::size_t mappedCount = std::min(elementIds.size(), elementForces.size());
    for (std::size_t idx = 0; idx < mappedCount; ++idx) {
        const auto it = elementIndexById.find(elementIds[idx]);
        if (it != elementIndexById.end()) {
            elements_[it->second].forceValue = elementForces[idx];
        }
    }

    if (mappedCount == elementForces.size()) {
        return;
    }

    const std::size_t fallbackCount = std::min(elements_.size(), elementForces.size());
    for (std::size_t idx = 0; idx < fallbackCount; ++idx) {
        elements_[idx].forceValue = elementForces[idx];
    }
}

void GuiModel::applyLineElementRestLengths(const std::vector<int>& elementIds,
                                           const std::vector<double>& restLengths) {
    if (elementIds.empty() || restLengths.empty()) {
        return;
    }

    std::unordered_map<int, std::size_t> elementIndexById;
    elementIndexById.reserve(elements_.size());
    for (std::size_t idx = 0; idx < elements_.size(); ++idx) {
        elementIndexById.emplace(elements_[idx].id, idx);
    }

    const std::size_t count = std::min(elementIds.size(), restLengths.size());
    for (std::size_t idx = 0; idx < count; ++idx) {
        const auto it = elementIndexById.find(elementIds[idx]);
        if (it == elementIndexById.end()) {
            continue;
        }
        Element& element = elements_[it->second];
        if (isLineElement(element)) {
            element.restLength = restLengths[idx];
        }
    }
}

bool GuiModel::applyDesignBaselineUpdates(const std::vector<Element>& updatedElements) {
    if (updatedElements.empty()) {
        return true;
    }

    std::unordered_map<int, std::size_t> elementIndexById;
    elementIndexById.reserve(elements_.size());
    for (std::size_t idx = 0; idx < elements_.size(); ++idx) {
        elementIndexById.emplace(elements_[idx].id, idx);
    }

    for (const Element& updated : updatedElements) {
        const auto it = elementIndexById.find(updated.id);
        if (it == elementIndexById.end()) {
            return false;
        }
        Element normalized = updated;
        normalizeElementMaterial(normalized);
        elements_[it->second] = std::move(normalized);
    }

    clearSolutionGuess();
    syncSelfWeightLoads();
    return true;
}

void GuiModel::scaleLoadGroupForPreview(int groupId, double loadFactor) {
    if (groupId <= 0) {
        return;
    }
    for (PointLoad& load : loads_) {
        if (load.groupId != groupId) {
            continue;
        }
        load.preciseForce *= loadFactor;
        syncLoadDisplayForce(load);
    }
    for (LineLoad& load : lineLoads_) {
        if (load.groupId != groupId) {
            continue;
        }
        load.preciseLoad *= loadFactor;
        syncLineLoadDisplayVector(load);
    }
    for (SurfaceLoad& load : surfaceLoads_) {
        if (load.groupId != groupId) {
            continue;
        }
        load.preciseLoad *= loadFactor;
        syncSurfaceLoadDisplayVector(load);
    }
    for (InflationLoad& load : inflationLoads_) {
        if (load.groupId != groupId) {
            continue;
        }
        load.initialGaugePressure *= loadFactor;
    }
    for (TemperatureLoad& load : temperatureLoads_) {
        if (load.groupId != groupId) {
            continue;
        }
        load.deltaTemperature *= loadFactor;
    }
}

SolutionGuess GuiModel::emptySolutionGuess() {
    return SolutionGuess();
}

bool GuiModel::activateReferencedSubnode(int subnodeId) noexcept {
    if (subnodeId <= 0) {
        return false;
    }
    // Use the cache only when it is already built: forcing a rebuild here
    // would cost more than the scan for one-off adds outside bulk mutations.
    if (lookupCacheValid_ && ensureLookupCache()) {
        const auto it = subnodeIndexById_.find(subnodeId);
        if (it == subnodeIndexById_.end()
            || it->second.nodeIndex >= generalizedNodes_.size()
            || it->second.subnodeIndex >= generalizedNodes_[it->second.nodeIndex].subnodes.size()) {
            return false;
        }
        Subnode& subnode = generalizedNodes_[it->second.nodeIndex].subnodes[it->second.subnodeIndex];
        if (!subnode.active) {
            subnode.active = true;
            return true;
        }
        return false;
    }
    for (GeneralizedNode& node : generalizedNodes_) {
        for (Subnode& subnode : node.subnodes) {
            if (subnode.id != subnodeId) {
                continue;
            }
            if (!subnode.active) {
                subnode.active = true;
                return true;
            }
            return false;
        }
    }
    return false;
}

bool GuiModel::activateReferencedSubnodes(const std::vector<int>& subnodeIds) noexcept {
    bool changed = false;
    for (int subnodeId : subnodeIds) {
        changed = activateReferencedSubnode(subnodeId) || changed;
    }
    return changed;
}

SolutionGuess GuiModel::normalizeSolutionGuess(SolutionGuess solutionGuess) {
    if (solutionGuess.dofNumber < 0) {
        solutionGuess.dofNumber = 0;
    }
    if (solutionGuess.constraintNumber < 0) {
        solutionGuess.constraintNumber = 0;
    }
    if (solutionGuess.unknownNumber < 0) {
        solutionGuess.unknownNumber = 0;
    }

    std::vector<double> normalizedValues;
    normalizedValues.reserve(solutionGuess.values.size());
    for (double value : solutionGuess.values) {
        if (!std::isfinite(value)) {
            return emptySolutionGuess();
        }
        normalizedValues.push_back(value);
    }
    solutionGuess.values = std::move(normalizedValues);

    if (solutionGuess.unknownNumber <= 0) {
        solutionGuess.unknownNumber = static_cast<int>(solutionGuess.values.size());
    }
    if (solutionGuess.unknownNumber != static_cast<int>(solutionGuess.values.size())) {
        return emptySolutionGuess();
    }

    if (solutionGuess.dofNumber + solutionGuess.constraintNumber > solutionGuess.unknownNumber) {
        return emptySolutionGuess();
    }

    return solutionGuess;
}

int GuiModel::nextGeneralizedNodeId() const noexcept {
    if (bulkMutationDepth_ > 0 && bulkNextGeneralizedNodeId_ > 0) {
        return bulkNextGeneralizedNodeId_++;
    }
    int nextId = 1;
    for (const GeneralizedNode& node : generalizedNodes_) {
        nextId = std::max(nextId, node.id + 1);
    }
    return nextId;
}

int GuiModel::nextSubnodeId() const noexcept {
    if (bulkMutationDepth_ > 0 && bulkNextSubnodeId_ > 0) {
        return bulkNextSubnodeId_++;
    }
    int nextId = 1;
    for (const GeneralizedNode& node : generalizedNodes_) {
        for (const Subnode& subnode : node.subnodes) {
            nextId = std::max(nextId, subnode.id + 1);
        }
    }
    return nextId;
}

int GuiModel::nextElementId() const noexcept {
    if (bulkMutationDepth_ > 0 && bulkNextElementId_ > 0) {
        return bulkNextElementId_++;
    }
    int nextId = 1;
    for (const Element& element : elements_) {
        nextId = std::max(nextId, element.id + 1);
    }
    return nextId;
}

int GuiModel::nextLoadGroupId() const noexcept {
    if (bulkMutationDepth_ > 0 && bulkNextLoadGroupId_ > 0) {
        return bulkNextLoadGroupId_++;
    }
    int nextId = 1;
    for (const LoadGroup& group : loadGroups_) {
        nextId = std::max(nextId, group.id + 1);
    }
    return nextId;
}

int GuiModel::nextLoadId() const noexcept {
    if (bulkMutationDepth_ > 0 && bulkNextLoadId_ > 0) {
        return bulkNextLoadId_++;
    }
    int nextId = 1;
    for (const PointLoad& load : loads_) {
        nextId = std::max(nextId, load.id + 1);
    }
    return nextId;
}

int GuiModel::nextLineLoadId() const noexcept {
    int nextId = 1;
    for (const LineLoad& load : lineLoads_) {
        nextId = std::max(nextId, load.id + 1);
    }
    return nextId;
}

int GuiModel::nextSurfaceLoadId() const noexcept {
    int nextId = 1;
    for (const SurfaceLoad& load : surfaceLoads_) {
        nextId = std::max(nextId, load.id + 1);
    }
    return nextId;
}

int GuiModel::nextTemperatureLoadId() const noexcept {
    int nextId = 1;
    for (const TemperatureLoad& load : temperatureLoads_) {
        nextId = std::max(nextId, load.id + 1);
    }
    return nextId;
}

int GuiModel::nextInflationLoadId() const noexcept {
    if (bulkMutationDepth_ > 0 && bulkNextInflationLoadId_ > 0) {
        return bulkNextInflationLoadId_++;
    }
    int nextId = 1;
    for (const InflationLoad& load : inflationLoads_) {
        nextId = std::max(nextId, load.id + 1);
    }
    return nextId;
}

int GuiModel::nextConstraintId() const noexcept {
    if (bulkMutationDepth_ > 0 && bulkNextConstraintId_ > 0) {
        return bulkNextConstraintId_++;
    }
    int nextId = 1;
    for (const Constraint& constraint : constraints_) {
        nextId = std::max(nextId, constraint.id + 1);
    }
    return nextId;
}

int GuiModel::nextSuperElementId() const noexcept {
    int nextId = 1;
    for (const SuperElement& superElement : superElements_) {
        nextId = std::max(nextId, superElement.id + 1);
    }
    return nextId;
}

int GuiModel::nextBeamElementId() const noexcept {
    if (bulkMutationDepth_ > 0 && bulkNextBeamElementId_ > 0) {
        return bulkNextBeamElementId_++;
    }
    int nextId = 1;
    for (const BeamElement& beamElement : beamElements_) {
        nextId = std::max(nextId, beamElement.id + 1);
    }
    return nextId;
}

int GuiModel::nextGroupId(const std::vector<ItemGroup>& groups) const noexcept {
    int nextId = 1;
    for (const ItemGroup& group : groups) {
        nextId = std::max(nextId, group.id + 1);
    }
    return nextId;
}

bool GuiModel::reconcileBeamNodeDofModes() {
    std::unordered_set<int> beamSubnodeIds;
    beamSubnodeIds.reserve(beamElements_.size() * 2);
    for (const BeamElement& beamElement : beamElements_) {
        if (beamElement.enabled) {
            beamSubnodeIds.insert(beamElement.startSubnodeId);
            beamSubnodeIds.insert(beamElement.endSubnodeId);
        }
    }

    bool changed = false;
    for (GeneralizedNode& node : generalizedNodes_) {
        const bool shouldEnable =
            node.kind.trimmed().compare(QStringLiteral("Single node"), Qt::CaseInsensitive) == 0
            && node.subnodes.size() == 1
            && beamSubnodeIds.contains(node.subnodes.front().id);
        if (node.rotationalDofsEnabled != shouldEnable) {
            node.rotationalDofsEnabled = shouldEnable;
            changed = true;
        }
    }
    return changed;
}

void GuiModel::ensureDefaultLoadGroup() {
    const int existingId = selfWeightGroupId();
    if (existingId > 0) {
        for (LoadGroup& group : loadGroups_) {
            if (group.id == existingId) {
                group.name = QStringLiteral("self-weight");
                group.autoGenerated = true;
                break;
            }
        }
        return;
    }

    loadGroups_.insert(loadGroups_.begin(), LoadGroup{nextLoadGroupId(), QStringLiteral("self-weight"), true});
  }

int GuiModel::selfWeightGroupId() const noexcept {
    for (const LoadGroup& group : loadGroups_) {
        if (group.autoGenerated
            || group.name.trimmed().compare(QStringLiteral("self-weight"), Qt::CaseInsensitive) == 0) {
            return group.id;
        }
    }
    return 0;
}

void GuiModel::syncSelfWeightLoads() {
    if (bulkMutationDepth_ > 0) {
        pendingBulkSyncSelfWeightLoads_ = true;
        return;
    }
    ensureDefaultLoadGroup();
    const int groupId = selfWeightGroupId();
      if (groupId <= 0) {
        return;
    }

    std::erase_if(loads_, [groupId](const PointLoad& load) {
        return load.groupId == groupId;
    });

    std::vector<PointLoad> generatedLoads;
    std::unordered_map<int, double> forceBySubnodeId;

    auto accumulateForce = [&forceBySubnodeId](int subnodeId, double forceZ) {
        if (subnodeId > 0 && forceZ != 0.0 && std::isfinite(forceZ)) {
            forceBySubnodeId[subnodeId] += forceZ;
        }
    };

    constexpr double gravityMagnitude = gt::analysis::gravityAcceleration;
    for (const GeneralizedNode& node : generalizedNodes_) {
        const double nodeMass = generalizedNodeEffectiveMass(node);
        if (!(nodeMass > 0.0)) {
            continue;
        }
        std::vector<int> activeSubnodeIds;
        activeSubnodeIds.reserve(node.subnodes.size());
        for (const Subnode& subnode : node.subnodes) {
            if (subnode.active) {
                activeSubnodeIds.push_back(subnode.id);
            }
        }
        if (activeSubnodeIds.empty()) {
            continue;
        }
        const double share = -nodeMass * gravityMagnitude / static_cast<double>(activeSubnodeIds.size());
        for (int subnodeId : activeSubnodeIds) {
            accumulateForce(subnodeId, share);
        }
    }

    for (const Element& element : elements_) {
        if (isAxialSpring(element)) {
            const double mass=element.sectionParameters.value("mass").toDouble();
            if(mass>0. && element.subnodeIds.size()==2)
                for(int id:element.subnodeIds) accumulateForce(id,-.5*gravityMagnitude*mass);
            continue;
        }
        if (element.rhoOverE <= 0.0 || element.stiffness <= 0.0) {
            continue;
        }
        if (isMembraneElement(element)) {
            if (element.subnodeIds.size() != 3) {
                continue;
            }
            double referenceArea = membraneReferenceAreaFromMetric(element.referenceMetric);
            if (!(referenceArea > 0.0)) {
                referenceArea = membraneAreaPrecise(element.subnodeIds);
            }
            if (!(referenceArea > 0.0)) {
                continue;
            }

            const double elementMass = element.rhoOverE * element.stiffness * referenceArea;
            if (!(elementMass > 0.0)) {
                continue;
            }

            const double share = -elementMass * gravityMagnitude / 3.0;
            for (int subnodeId : element.subnodeIds) {
                accumulateForce(subnodeId, share);
            }
            continue;
        }
        if (element.subnodeIds.size() < 2) {
            continue;
        }
        const double referenceLength = element.restLength > 0.0 ? element.restLength : lineElementLengthPrecise(element);
        if (!(referenceLength > 0.0)) {
            continue;
        }
        const double elementMass = element.rhoOverE * element.stiffness * referenceLength;
        if (!(elementMass > 0.0)) {
            continue;
        }
        const int firstSubnodeId = element.subnodeIds.front();
        const int lastSubnodeId = element.subnodeIds.back();
        const double share = -0.5 * elementMass * gravityMagnitude;
        accumulateForce(firstSubnodeId, share);
        accumulateForce(lastSubnodeId, share);
    }

    for (const BeamElement& beamElement : beamElements_) {
        const double weightZ = gt::analysis::beamWeightPerLength(beamElement).z();
        if (weightZ == 0.0) continue;
        double referenceLength = (beamElement.referenceEnd - beamElement.referenceStart).norm();
        if (!(referenceLength > 0.0)) {
            const Subnode* startSubnode = findSubnode(beamElement.startSubnodeId);
            const Subnode* endSubnode = findSubnode(beamElement.endSubnodeId);
            if (startSubnode != nullptr && endSubnode != nullptr) {
                referenceLength = (endSubnode->preciseLocalCoord - startSubnode->preciseLocalCoord).norm();
            }
        }
        if (!(referenceLength > 0.0)) {
            continue;
        }
        const double share = 0.5 * weightZ * referenceLength;
        accumulateForce(beamElement.startSubnodeId, share);
        accumulateForce(beamElement.endSubnodeId, share);
    }

    generatedLoads.reserve(forceBySubnodeId.size());
    const int firstGeneratedLoadId = nextLoadId();
    for (const auto& entry : forceBySubnodeId) {
        PointLoad load;
        load.id = firstGeneratedLoadId + static_cast<int>(generatedLoads.size());
        load.name = QStringLiteral("Self-weight %1").arg(entry.first);
        load.targetSubnodeId = entry.first;
        load.groupId = groupId;
        load.force = QVector3D(0.0f, 0.0f, static_cast<float>(entry.second));
        load.preciseForce = gt::math::Vector3(0.0, 0.0, entry.second);
        generatedLoads.push_back(load);
    }

    loads_.insert(loads_.end(), generatedLoads.begin(), generatedLoads.end());
    // Weight regeneration changes load IDs/indices even when a density-only
    // edit deliberately keeps the solver's initial guess.
    invalidateLookupCache();
  }

void GuiModel::invalidateAutoGroupsAfterAppend(bool nodesAppended, bool elementsAppended) {
    if (bulkMutationDepth_ > 0) {
        // A pure append leaves the lookup cache valid; ensureLookupCache()
        // indexes the new tail, so only the group normalization is deferred.
        pendingBulkNodesChanged_ = pendingBulkNodesChanged_ || nodesAppended;
        pendingBulkElementsChanged_ = pendingBulkElementsChanged_ || elementsAppended;
        return;
    }
    invalidateAutoGroups(nodesAppended, elementsAppended);
}

void GuiModel::invalidateAutoGroups(bool nodesChanged, bool elementsChanged) {
    // Group normalization may be deferred, but callers can query IDs between
    // mutations in the same batch. Those lookups must see the changed vectors.
    if (nodesChanged || elementsChanged) {
        invalidateLookupCache();
    }
    if (bulkMutationDepth_ > 0) {
        pendingBulkNodesChanged_ = pendingBulkNodesChanged_ || nodesChanged;
        pendingBulkElementsChanged_ = pendingBulkElementsChanged_ || elementsChanged;
        return;
    }
    if (nodesChanged) {
        nodeGroups_ = normalizeGroups(std::move(nodeGroups_), QStringLiteral("node"));
    }
    if (elementsChanged) {
        // Beam IDs and ordinary element IDs are separate namespaces, even
        // though their groups share this container.
        std::vector<ItemGroup> elementGroups;
        std::vector<ItemGroup> beamGroups;
        for (ItemGroup& group : elementGroups_) {
            if (group.objectType.compare(QStringLiteral("beam"), Qt::CaseInsensitive) == 0) {
                beamGroups.push_back(std::move(group));
            } else {
                elementGroups.push_back(std::move(group));
            }
        }
        elementGroups_ = normalizeGroups(std::move(elementGroups), QStringLiteral("element"));
        beamGroups = normalizeGroups(std::move(beamGroups), QStringLiteral("beam"));
        elementGroups_.insert(elementGroups_.end(),
                              std::make_move_iterator(beamGroups.begin()),
                              std::make_move_iterator(beamGroups.end()));
    }
}

std::vector<ItemGroup> GuiModel::normalizeGroups(std::vector<ItemGroup> groups,
                                                 const QString& objectType) const {
    std::vector<ItemGroup> normalized;
    normalized.reserve(groups.size());
    std::vector<int> seenIds;
    for (ItemGroup& group : groups) {
        std::vector<int> memberIds;
        memberIds.reserve(group.memberIds.size());
        // 模板生成的分组可有上万成员（网架上弦），线性查重会让每次编辑都变成 O(n²)。
        std::unordered_set<int> seenMembers;
        seenMembers.reserve(group.memberIds.size());
        for (int memberId : group.memberIds) {
            const bool valid =
                objectType.compare(QStringLiteral("element"), Qt::CaseInsensitive) == 0
                    ? (findElement(memberId) != nullptr)
                    : (objectType.compare(QStringLiteral("beam"), Qt::CaseInsensitive) == 0
                           ? (findBeamElement(memberId) != nullptr)
                           : (findGeneralizedNode(memberId) != nullptr));
            if (!valid || !seenMembers.insert(memberId).second) {
                continue;
            }
            memberIds.push_back(memberId);
        }
        if (memberIds.empty()) {
            continue;
        }
        group.objectType = objectType;
        group.memberIds = std::move(memberIds);
        if (group.id <= 0 || std::find(seenIds.begin(), seenIds.end(), group.id) != seenIds.end()) {
            group.id = nextGroupId(normalized);
        }
        if (group.name.trimmed().isEmpty()) {
            const QString prefix =
                objectType.compare(QStringLiteral("element"), Qt::CaseInsensitive) == 0
                    ? QStringLiteral("单元组")
                    : (objectType.compare(QStringLiteral("beam"), Qt::CaseInsensitive) == 0
                           ? QStringLiteral("梁单元组")
                           : QStringLiteral("节点组"));
            group.name = QStringLiteral("%1 %2").arg(prefix).arg(group.id);
        }
        seenIds.push_back(group.id);
        normalized.push_back(group);
    }
    return normalized;
}

} // namespace gt::model
