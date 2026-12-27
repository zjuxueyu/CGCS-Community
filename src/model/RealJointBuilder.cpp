#include "model/RealJointBuilder.h"
#include "model/LineElementLength.h"
#include "model/SectionGeometry.h"
#include "model/SectionTorsion.h"

#include <QHash>
#include <QJsonDocument>
#include <QSet>

#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <limits>
#include <map>
#include <set>
#include <numbers>
#include <unordered_map>
#include <unordered_set>

#ifdef GT_HAS_OPENCASCADE
#include <BRepAlgoAPI_Cut.hxx>
#include <BRep_Builder.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepFilletAPI_MakeFillet.hxx>
#include <BRepMesh_IncrementalMesh.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakeSphere.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <BRep_Tool.hxx>
#include <Poly_Triangulation.hxx>
#include <Standard_Failure.hxx>
#include <ShapeFix_Shape.hxx>
#include <ShapeUpgrade_UnifySameDomain.hxx>
#include <TopAbs_Orientation.hxx>
#include <TopExp_Explorer.hxx>
#include <TopLoc_Location.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Shape.hxx>
#include <TopoDS_Wire.hxx>
#include <gp_Ax2.hxx>
#include <gp_Dir.hxx>
#include <gp_Pnt.hxx>
#include <gp_Vec.hxx>
#endif

namespace {

using gt::math::Vector3;

constexpr double kEpsilon = 1.0e-9;

QVector3D toQVector3D(const Vector3& value) {
    return QVector3D(static_cast<float>(value.x()),
                     static_cast<float>(value.y()),
                     static_cast<float>(value.z()));
}

bool isFinite(double value) {
    return std::isfinite(value);
}

bool isFiniteVector(const Vector3& value) {
    return std::isfinite(value.x()) && std::isfinite(value.y()) && std::isfinite(value.z());
}

Vector3 normalizedOrZero(const Vector3& value) {
    if (!isFiniteVector(value)) {
        return Vector3::Zero();
    }
    const double norm = value.norm();
    if (!(norm > kEpsilon)) {
        return Vector3::Zero();
    }
    return value / norm;
}

bool appendUnique(std::vector<int>* ids, int id) {
    if (ids == nullptr || id <= 0 || std::find(ids->begin(), ids->end(), id) != ids->end()) {
        return false;
    }
    ids->push_back(id);
    return true;
}

int nextNodeId(const std::vector<gt::model::GeneralizedNode>& nodes) {
    int value = 1;
    for (const auto& node : nodes) {
        value = std::max(value, node.id + 1);
    }
    return value;
}

int nextSubnodeId(const std::vector<gt::model::GeneralizedNode>& nodes) {
    int value = 1;
    for (const auto& node : nodes) {
        for (const auto& subnode : node.subnodes) {
            value = std::max(value, subnode.id + 1);
        }
    }
    return value;
}

int nextElementId(const std::vector<gt::model::Element>& elements) {
    int value = 1;
    for (const auto& element : elements) {
        value = std::max(value, element.id + 1);
    }
    return value;
}

int nextBeamElementId(const std::vector<gt::model::BeamElement>& beams) {
    int value = 1;
    for (const auto& beam : beams) {
        value = std::max(value, beam.id + 1);
    }
    return value;
}

int nextCompactBeamIndex(const std::vector<gt::model::BeamElement>& beams) {
    int value = 1;
    for (const auto& beam : beams) {
        const QString name = beam.name.trimmed();
        if (!name.startsWith(QStringLiteral("Beam "))) {
            continue;
        }
        bool ok = false;
        const int index = name.mid(QStringLiteral("Beam ").size()).toInt(&ok);
        if (ok) {
            value = std::max(value, index + 1);
        }
    }
    return value;
}

const gt::model::Subnode* findSubnodeIn(const std::vector<gt::model::GeneralizedNode>& nodes, int subnodeId) {
    for (const auto& node : nodes) {
        for (const auto& subnode : node.subnodes) {
            if (subnode.id == subnodeId) {
                return &subnode;
            }
        }
    }
    return nullptr;
}

int ownerNodeIdIn(const std::vector<gt::model::GeneralizedNode>& nodes, int subnodeId) {
    for (const auto& node : nodes) {
        for (const auto& subnode : node.subnodes) {
            if (subnode.id == subnodeId) {
                return node.id;
            }
        }
    }
    return 0;
}

bool isSingleNodeKind(const QString& kind) {
    return kind.trimmed().compare(QStringLiteral("Single node"), Qt::CaseInsensitive) == 0;
}

std::vector<int> interactiveSubnodesForNode(const std::vector<gt::model::GeneralizedNode>& nodes, int nodeId) {
    std::vector<int> ids;
    for (const auto& node : nodes) {
        if (node.id != nodeId) {
            continue;
        }
        if (!isSingleNodeKind(node.kind) || node.subnodes.size() != 1) {
            break;
        }
        for (const auto& subnode : node.subnodes) {
            if (subnode.active) {
                appendUnique(&ids, subnode.id);
            }
        }
        if (ids.empty() && !node.subnodes.empty()) {
            ids.push_back(node.subnodes.front().id);
        }
        break;
    }
    return ids;
}

double sequenceLength(const std::vector<gt::model::GeneralizedNode>& nodes, const std::vector<int>& subnodeIds) {
    if (subnodeIds.size() < 2) {
        return 0.0;
    }
    double length = 0.0;
    for (std::size_t idx = 1; idx < subnodeIds.size(); ++idx) {
        const auto* a = findSubnodeIn(nodes, subnodeIds[idx - 1]);
        const auto* b = findSubnodeIn(nodes, subnodeIds[idx]);
        if (a == nullptr || b == nullptr) {
            return 0.0;
        }
        length += (b->preciseLocalCoord - a->preciseLocalCoord).norm();
    }
    return length;
}

double sequenceLength(const std::unordered_map<int, Vector3>& subnodeCoords,
                      const std::vector<int>& subnodeIds) {
    if (subnodeIds.size() < 2) {
        return 0.0;
    }
    double length = 0.0;
    for (std::size_t idx = 1; idx < subnodeIds.size(); ++idx) {
        const auto a = subnodeCoords.find(subnodeIds[idx - 1]);
        const auto b = subnodeCoords.find(subnodeIds[idx]);
        if (a == subnodeCoords.end() || b == subnodeCoords.end()) {
            return 0.0;
        }
        length += (b->second - a->second).norm();
    }
    return length;
}

bool lineHasBlockedLoads(const std::vector<gt::model::LineLoad>& lineLoads,
                         const std::vector<gt::model::TemperatureLoad>& temperatureLoads,
                         int elementId,
                         QStringList* warnings) {
    bool blocked = false;
    for (const auto& load : lineLoads) {
        if (load.targetKind == gt::model::LineLoadTargetKind::LineElement
            && load.targetElementId == elementId) {
            blocked = true;
            if (warnings != nullptr) {
                warnings->push_back(QStringLiteral("线单元 %1 带有线荷载，首版未自动转换为梁荷载，已跳过杆转梁。").arg(elementId));
            }
            break;
        }
    }
    for (const auto& load : temperatureLoads) {
        for (const auto& target : load.targets) {
            if (target.kind == gt::model::TemperatureLoadTargetKind::LineElement
                && target.elementId == elementId) {
                blocked = true;
                if (warnings != nullptr) {
                    warnings->push_back(QStringLiteral("线单元 %1 带有温度荷载，首版未自动转换为梁温度荷载，已跳过杆转梁。").arg(elementId));
                }
                break;
            }
        }
    }
    return blocked;
}

struct ConnectionInfo {
    enum class Kind {
        Cable,
        Strut,
        Beam
    };
    Kind kind = Kind::Cable;
    int id = 0;
    int endpointIndex = -1;
    int otherSubnodeId = 0;
    Vector3 direction = Vector3::Zero();
    Vector3 farPoint = Vector3::Zero();
};

Vector3 fallbackNormalForDirection(const Vector3& direction, const std::vector<Vector3>& preferredDirections) {
    for (const Vector3& candidateDirection : preferredDirections) {
        Vector3 normal = direction.cross(candidateDirection);
        if (normal.norm() > 1.0e-8) {
            return normal.normalized();
        }
    }
    const Vector3 globalZ(0.0, 0.0, 1.0);
    Vector3 normal = direction.cross(globalZ);
    if (normal.norm() > 1.0e-8) {
        return normal.normalized();
    }
    const Vector3 globalY(0.0, 1.0, 0.0);
    normal = direction.cross(globalY);
    if (normal.norm() > 1.0e-8) {
        return normal.normalized();
    }
    return Vector3(1.0, 0.0, 0.0);
}

void appendEarPlateMesh(gt::model::GeneralizedNode* node,
                        const Vector3& center,
                        const Vector3& direction,
                        const Vector3& normal,
                        double length,
                        double width,
                        double thickness) {
    if (node == nullptr) {
        return;
    }
    const Vector3 a = normalizedOrZero(direction);
    if (a.isZero(kEpsilon)) {
        return;
    }
    Vector3 n = normalizedOrZero(normal);
    if (n.isZero(kEpsilon) || std::abs(a.dot(n)) > 0.95) {
        n = fallbackNormalForDirection(a, {});
    }
    Vector3 b = normalizedOrZero(n.cross(a));
    if (b.isZero(kEpsilon)) {
        b = fallbackNormalForDirection(a, {});
    }
    n = normalizedOrZero(a.cross(b));
    const double halfLength = std::max(length, 0.02) * 0.5;
    const double halfWidth = std::max(width, 0.01) * 0.5;
    const double halfThickness = std::max(thickness, 0.002) * 0.5;
    const int base = static_cast<int>(node->meshVertices.size());
    const std::array<Vector3, 8> vertices = {
        center - a * halfLength - b * halfWidth - n * halfThickness,
        center + a * halfLength - b * halfWidth - n * halfThickness,
        center + a * halfLength + b * halfWidth - n * halfThickness,
        center - a * halfLength + b * halfWidth - n * halfThickness,
        center - a * halfLength - b * halfWidth + n * halfThickness,
        center + a * halfLength - b * halfWidth + n * halfThickness,
        center + a * halfLength + b * halfWidth + n * halfThickness,
        center - a * halfLength + b * halfWidth + n * halfThickness,
    };
    for (const Vector3& vertex : vertices) {
        node->meshVertices.push_back(toQVector3D(vertex));
    }
    const std::array<std::array<int, 3>, 12> faces = {
        std::array<int, 3>{0, 1, 2}, std::array<int, 3>{0, 2, 3},
        std::array<int, 3>{4, 6, 5}, std::array<int, 3>{4, 7, 6},
        std::array<int, 3>{0, 4, 5}, std::array<int, 3>{0, 5, 1},
        std::array<int, 3>{1, 5, 6}, std::array<int, 3>{1, 6, 2},
        std::array<int, 3>{2, 6, 7}, std::array<int, 3>{2, 7, 3},
        std::array<int, 3>{3, 7, 4}, std::array<int, 3>{3, 4, 0},
    };
    for (const auto& face : faces) {
        node->meshFaces.push_back({base + face[0], base + face[1], base + face[2]});
    }
}

double positiveJsonDouble(const QJsonObject& object, std::initializer_list<QString> keys) {
    for (const QString& key : keys) {
        const QJsonValue value = object.value(key);
        double parsed = 0.0;
        if (value.isDouble()) {
            parsed = value.toDouble();
        } else if (value.isString()) {
            bool ok = false;
            parsed = value.toString().toDouble(&ok);
            if (!ok) {
                parsed = 0.0;
            }
        }
        if (parsed > 0.0 && std::isfinite(parsed)) {
            return parsed;
        }
    }
    return 0.0;
}

struct SectionVisualProfile {
    QString shape = QStringLiteral("circular");
    double outerDiameter = 0.0;
    double innerDiameter = 0.0;
    double width = 0.0;
    double height = 0.0;
    double innerWidth = 0.0;
    double innerHeight = 0.0;
    double flangeWidth = 0.0;
    double webThickness = 0.0;
    double flangeThickness = 0.0;
    double thickness = 0.0;
    // shape == "plates": centroidal pieces; width/height hold the bounding box.
    std::vector<gt::sections::SectionPlate> plates;
    Vector3 localYHint = Vector3(0.0, 0.0, 1.0);
};

struct SectionMechanicalProperties {
    double area = 0.0;
    double inertiaY = 0.0;
    double inertiaZ = 0.0;
    double torsionConstant = 0.0;
};

double circularStubInnerRadius(const SectionVisualProfile& profile) {
    const double outerRadius = profile.outerDiameter * 0.5;
    if (!(outerRadius > 0.0)) {
        return 0.0;
    }
    return std::clamp(profile.innerDiameter * 0.5, 0.0, outerRadius * 0.92);
}

double rectangularStubInnerSize(double outerSize, double innerSize) {
    if (!(outerSize > 0.0) || !(innerSize > 0.0)) {
        return 0.0;
    }
    return std::clamp(innerSize, 0.0, outerSize * 0.92);
}

double rectangularInteriorCutterSize(double outerSize, double innerSize) {
    const double safeInnerSize = rectangularStubInnerSize(outerSize, innerSize);
    if (!(safeInnerSize > 0.0)) {
        return 0.0;
    }
    return safeInnerSize * 0.985;
}

struct EarPlateDimensions {
    double cableDiameter = 0.0;
    double length = 0.0;
    double width = 0.0;
    double thickness = 0.0;
    double holeDiameter = 0.0;
    double clearDistance = 0.0;
    double holeCenterDistance = 0.0;
};

struct CableHeadDimensions {
    double pinRadius = 0.0;
    double pinLength = 0.0;
    double socketRadius = 0.0;
    double socketLength = 0.0;
};

double equivalentJointRadius(double area, const gt::model::RealJointOptions& options);
void sectionFrame(const Vector3& axis,
                  const Vector3& localYHint,
                  Vector3* yOut,
                  Vector3* zOut);
#ifdef GT_HAS_OPENCASCADE
TopoDS_Shape cleanOccShape(const TopoDS_Shape& shape);
#endif

struct SectionLoop {
    std::vector<Vector3> offsets;
    bool hole = false;
};

struct SupportStubGeometry {
    int connectionIndex = -1;
    Vector3 direction = Vector3::Zero();
    SectionVisualProfile profile;
    int throughPartner = -1; // the collinear stub on the far side of the node, if any
};

void addRectLoop(std::vector<SectionLoop>* loops, double centerY, double centerZ, double width, double height, bool clockwise) {
    if (loops == nullptr || !(width > 0.0) || !(height > 0.0)) {
        return;
    }
    const double hy = width * 0.5;
    const double hz = height * 0.5;
    SectionLoop loop;
    if (!clockwise) {
        loop.offsets = {
            Vector3(0.0, centerY - hy, centerZ - hz),
            Vector3(0.0, centerY + hy, centerZ - hz),
            Vector3(0.0, centerY + hy, centerZ + hz),
            Vector3(0.0, centerY - hy, centerZ + hz),
        };
    } else {
        loop.hole = true;
        loop.offsets = {
            Vector3(0.0, centerY - hy, centerZ - hz),
            Vector3(0.0, centerY - hy, centerZ + hz),
            Vector3(0.0, centerY + hy, centerZ + hz),
            Vector3(0.0, centerY + hy, centerZ - hz),
        };
    }
    loops->push_back(std::move(loop));
}

void addCircleLoop(std::vector<SectionLoop>* loops, double radius, bool clockwise, int segments) {
    if (loops == nullptr || !(radius > 0.0) || segments < 12) {
        return;
    }
    SectionLoop loop;
    loop.offsets.reserve(static_cast<std::size_t>(segments));
    if (!clockwise) {
        for (int idx = 0; idx < segments; ++idx) {
            const double theta = 2.0 * std::numbers::pi * static_cast<double>(idx) / static_cast<double>(segments);
            loop.offsets.push_back(Vector3(0.0, std::cos(theta) * radius, std::sin(theta) * radius));
        }
    } else {
        loop.hole = true;
        for (int idx = segments - 1; idx >= 0; --idx) {
            const double theta = 2.0 * std::numbers::pi * static_cast<double>(idx) / static_cast<double>(segments);
            loop.offsets.push_back(Vector3(0.0, std::cos(theta) * radius, std::sin(theta) * radius));
        }
    }
    loops->push_back(std::move(loop));
}

SectionVisualProfile sectionVisualProfile(const QString& sectionKind,
                                          const QJsonObject& sectionParameters,
                                          double area,
                                          const Vector3& direction,
                                          const Vector3& localYHint,
                                          const gt::model::RealJointOptions& options) {
    SectionVisualProfile profile;
    profile.localYHint = localYHint;
    const QString shape = sectionParameters.value(QStringLiteral("shape")).toString(sectionKind).trimmed().toLower();
    if (!shape.isEmpty()
        && shape != QStringLiteral("rectangular")
        && shape != QStringLiteral("box")
        && shape != QStringLiteral("h")) {
        // Monosymmetric and composite shapes: draw the plates about the centroid,
        // matching the member as rendered in the viewport.
        QJsonObject parameters = sectionParameters;
        parameters.insert(QStringLiteral("shape"), shape);
        const gt::sections::SectionGeometry geometry = gt::sections::computeSectionGeometry(parameters);
        if (geometry.valid && !geometry.round && !geometry.plates.empty()) {
            profile.shape = QStringLiteral("plates");
            profile.plates = geometry.plates;
            profile.width = geometry.width;
            profile.height = geometry.height;
            return profile;
        }
    }
    if (shape == QStringLiteral("rectangular")
        || shape == QStringLiteral("box")
        || shape == QStringLiteral("h")
        || shape == QStringLiteral("l")) {
        const double fallbackSide = area > 0.0 && std::isfinite(area)
                                        ? std::sqrt(area)
                                        : equivalentJointRadius(area, options) * 2.0;
        const double minimum = std::max({options.earPlateThickness * 2.0, options.holeDiameter * 0.45, 0.006});
        if (shape == QStringLiteral("h")) {
            profile.shape = QStringLiteral("h");
            profile.height = positiveJsonDouble(sectionParameters, {QStringLiteral("height"), QStringLiteral("height_m")});
            profile.flangeWidth = positiveJsonDouble(sectionParameters,
                                                     {QStringLiteral("flangeWidth"),
                                                      QStringLiteral("flangeWidth_m"),
                                                      QStringLiteral("width"),
                                                      QStringLiteral("width_m")});
            profile.webThickness = positiveJsonDouble(sectionParameters, {QStringLiteral("webThickness"), QStringLiteral("webThickness_m")});
            profile.flangeThickness = positiveJsonDouble(sectionParameters, {QStringLiteral("flangeThickness"), QStringLiteral("flangeThickness_m")});
            if (!(profile.height > 0.0) || !(profile.flangeWidth > 0.0)) {
                profile.shape = QStringLiteral("rectangular");
                profile.width = std::max(profile.flangeWidth, fallbackSide);
                profile.height = std::max(profile.height, fallbackSide);
            } else {
                profile.webThickness = profile.webThickness > 0.0 ? profile.webThickness : std::max(profile.flangeWidth * 0.12, minimum);
                profile.flangeThickness = profile.flangeThickness > 0.0 ? profile.flangeThickness : std::max(profile.height * 0.10, minimum);
                if (2.0 * profile.flangeThickness >= profile.height) {
                    profile.shape = QStringLiteral("rectangular");
                    profile.width = profile.flangeWidth;
                }
            }
        } else if (shape == QStringLiteral("l")) {
            profile.shape = QStringLiteral("l");
            profile.width = positiveJsonDouble(sectionParameters, {QStringLiteral("width"), QStringLiteral("width_m")});
            profile.height = positiveJsonDouble(sectionParameters, {QStringLiteral("height"), QStringLiteral("height_m")});
            profile.thickness = positiveJsonDouble(sectionParameters, {QStringLiteral("thickness"), QStringLiteral("thickness_m")});
            if (!(profile.width > 0.0) || !(profile.height > 0.0)) {
                profile.shape = QStringLiteral("rectangular");
                profile.width = profile.width > 0.0 ? profile.width : fallbackSide;
                profile.height = profile.height > 0.0 ? profile.height : fallbackSide;
            } else {
                profile.thickness = profile.thickness > 0.0 ? profile.thickness : std::max(std::min(profile.width, profile.height) * 0.12, minimum);
            }
        } else {
            profile.shape = QStringLiteral("rectangular");
            profile.width = positiveJsonDouble(sectionParameters,
                                               {QStringLiteral("outerWidth"),
                                                QStringLiteral("width"),
                                                QStringLiteral("width_m"),
                                                QStringLiteral("flangeWidth")});
            profile.height = positiveJsonDouble(sectionParameters,
                                                {QStringLiteral("outerHeight"),
                                                 QStringLiteral("height"),
                                                 QStringLiteral("height_m")});
            const bool hasExplicitWidth = profile.width > 0.0;
            const bool hasExplicitHeight = profile.height > 0.0;
            profile.innerWidth = positiveJsonDouble(sectionParameters,
                                                    {QStringLiteral("innerWidth"),
                                                     QStringLiteral("innerWidth_m")});
            profile.innerHeight = positiveJsonDouble(sectionParameters,
                                                     {QStringLiteral("innerHeight"),
                                                      QStringLiteral("innerHeight_m")});
            if (shape == QStringLiteral("box")) {
                const double web = positiveJsonDouble(sectionParameters, {QStringLiteral("webThickness")});
                const double flange = positiveJsonDouble(sectionParameters, {QStringLiteral("flangeThickness")});
                if (!(profile.innerWidth > 0.0) && web > 0.0) {
                    profile.innerWidth = std::max(0.0, profile.width - 2.0 * web);
                }
                if (!(profile.innerHeight > 0.0) && flange > 0.0) {
                    profile.innerHeight = std::max(0.0, profile.height - 2.0 * flange);
                }
            }
            profile.width = hasExplicitWidth ? profile.width : std::max(fallbackSide, minimum);
            profile.height = hasExplicitHeight ? profile.height : std::max(fallbackSide, minimum);
        }
        if (profile.shape != QStringLiteral("rectangular")) {
            profile.width = profile.width > 0.0 ? profile.width : fallbackSide;
            profile.height = profile.height > 0.0 ? profile.height : fallbackSide;
        }
        profile.width = std::max(profile.width, 1.0e-5);
        profile.height = std::max(profile.height, 1.0e-5);
        profile.innerWidth = rectangularStubInnerSize(profile.width, profile.innerWidth);
        profile.innerHeight = rectangularStubInnerSize(profile.height, profile.innerHeight);
        profile.flangeWidth = std::max(profile.flangeWidth, minimum);
        profile.webThickness = std::clamp(profile.webThickness, minimum, std::max(profile.flangeWidth, minimum));
        profile.flangeThickness = std::clamp(profile.flangeThickness, minimum, std::max(profile.height * 0.45, minimum));
        profile.thickness = std::clamp(profile.thickness, minimum, std::max(std::min(profile.width, profile.height), minimum));
        return profile;
    }

    profile.shape = QStringLiteral("circular");
    profile.outerDiameter = positiveJsonDouble(sectionParameters,
                                               {QStringLiteral("outerDiameter"),
                                                QStringLiteral("outerDiameter_m"),
                                                QStringLiteral("equivalentDiameter"),
                                                QStringLiteral("equivalentDiameter_m"),
                                                QStringLiteral("diameter"),
                                                QStringLiteral("diameter_m")});
    const bool hasExplicitDiameter = profile.outerDiameter > 0.0;
    profile.innerDiameter = positiveJsonDouble(sectionParameters,
                                               {QStringLiteral("innerDiameter"),
                                                QStringLiteral("innerDiameter_m")});
    if (!(profile.outerDiameter > 0.0)) {
        profile.outerDiameter = 2.0 * equivalentJointRadius(area, options);
    }
    const double minimumDiameter = std::max({options.earPlateWidth * 0.56,
                                             options.earPlateThickness * 3.6,
                                             options.holeDiameter * 1.1,
                                             0.012});
    profile.outerDiameter = hasExplicitDiameter ? std::max(profile.outerDiameter, 1.0e-5)
                                                : std::max(profile.outerDiameter, minimumDiameter);
    profile.innerDiameter = std::clamp(profile.innerDiameter, 0.0, profile.outerDiameter * 0.92);
    Q_UNUSED(direction);
    return profile;
}

std::vector<SectionLoop> buildSectionLoops(const SectionVisualProfile& profile) {
    std::vector<SectionLoop> loops;
    if (profile.shape == QStringLiteral("plates")) {
        for (const gt::sections::SectionPlate& plate : profile.plates) {
            addRectLoop(&loops, plate.centerY, plate.centerZ, plate.width, plate.height, false);
        }
        return loops;
    }
    if (profile.shape == QStringLiteral("h")) {
        const double webHeight = profile.height - 2.0 * profile.flangeThickness;
        addRectLoop(&loops, 0.0, profile.height * 0.5 - profile.flangeThickness * 0.5, profile.flangeWidth, profile.flangeThickness, false);
        addRectLoop(&loops, 0.0, -profile.height * 0.5 + profile.flangeThickness * 0.5, profile.flangeWidth, profile.flangeThickness, false);
        addRectLoop(&loops, 0.0, 0.0, profile.webThickness, webHeight, false);
        return loops;
    }
    if (profile.shape == QStringLiteral("l")) {
        addRectLoop(&loops, 0.0, -profile.height * 0.5 + profile.thickness * 0.5, profile.width, profile.thickness, false);
        addRectLoop(&loops, -profile.width * 0.5 + profile.thickness * 0.5, 0.0, profile.thickness, profile.height, false);
        return loops;
    }
    if (profile.shape == QStringLiteral("rectangular")) {
        addRectLoop(&loops, 0.0, 0.0, profile.width, profile.height, false);
        if (profile.innerWidth > 0.0
            && profile.innerHeight > 0.0
            && profile.innerWidth < profile.width
            && profile.innerHeight < profile.height) {
            addRectLoop(&loops, 0.0, 0.0, profile.innerWidth, profile.innerHeight, true);
        }
        return loops;
    }

    const int segments = profile.outerDiameter < 0.04 ? 24 : (profile.outerDiameter < 0.18 ? 36 : 48);
    addCircleLoop(&loops, profile.outerDiameter * 0.5, false, segments);
    if (profile.innerDiameter > 0.0 && profile.innerDiameter < profile.outerDiameter) {
        addCircleLoop(&loops, profile.innerDiameter * 0.5, true, segments);
    }
    return loops;
}

double supportRadiusAlongDirection(const SupportStubGeometry& support,
                                   const Vector3& radialDirection) {
    const Vector3 axis = normalizedOrZero(support.direction);
    const Vector3 radial = normalizedOrZero(radialDirection - axis * axis.dot(radialDirection));
    if (axis.isZero(kEpsilon) || radial.isZero(kEpsilon)) {
        return 0.0;
    }
    Vector3 y;
    Vector3 z;
    sectionFrame(axis, support.profile.localYHint, &y, &z);
    const double ry = std::abs(radial.dot(y));
    const double rz = std::abs(radial.dot(z));
    if (support.profile.shape == QStringLiteral("circular")) {
        return support.profile.outerDiameter * 0.5;
    }
    auto rayDistanceToBox = [](double halfWidth, double halfHeight, double ry, double rz) {
        double distance = std::numeric_limits<double>::infinity();
        if (ry > 1.0e-8 && halfWidth > 0.0) {
            distance = std::min(distance, halfWidth / ry);
        }
        if (rz > 1.0e-8 && halfHeight > 0.0) {
            distance = std::min(distance, halfHeight / rz);
        }
        return std::isfinite(distance) ? distance : 0.0;
    };

    double halfWidth = support.profile.width * 0.5;
    double halfHeight = support.profile.height * 0.5;
    if (support.profile.shape == QStringLiteral("h")) {
        halfWidth = support.profile.flangeWidth * 0.5;
        halfHeight = support.profile.height * 0.5;
    } else if (support.profile.shape == QStringLiteral("l")) {
        halfWidth = support.profile.width * 0.5;
        halfHeight = support.profile.height * 0.5;
    }
    const double radius = rayDistanceToBox(halfWidth, halfHeight, ry, rz);
    return std::max(radius, std::max(halfWidth, halfHeight) * 0.35);
}

double supportSolidWallDepthAlongDirection(const SupportStubGeometry& support,
                                           const Vector3& radialDirection) {
    const Vector3 axis = normalizedOrZero(support.direction);
    const Vector3 radial = normalizedOrZero(radialDirection - axis * axis.dot(radialDirection));
    if (axis.isZero(kEpsilon) || radial.isZero(kEpsilon)) {
        return 0.0;
    }
    if (support.profile.shape == QStringLiteral("circular")) {
        const double outerRadius = support.profile.outerDiameter * 0.5;
        const double innerRadius = std::clamp(support.profile.innerDiameter * 0.5, 0.0, outerRadius * 0.92);
        return innerRadius > outerRadius * 0.04 ? std::max(outerRadius - innerRadius, 0.0) : 0.0;
    }
    if (support.profile.shape != QStringLiteral("rectangular")
        || !(support.profile.innerWidth > 0.0)
        || !(support.profile.innerHeight > 0.0)
        || !(support.profile.innerWidth < support.profile.width)
        || !(support.profile.innerHeight < support.profile.height)) {
        return 0.0;
    }

    Vector3 y;
    Vector3 z;
    sectionFrame(axis, support.profile.localYHint, &y, &z);
    const double ry = std::abs(radial.dot(y));
    const double rz = std::abs(radial.dot(z));
    auto rayDistanceToBox = [](double halfWidth, double halfHeight, double ry, double rz) {
        double distance = std::numeric_limits<double>::infinity();
        if (ry > 1.0e-8 && halfWidth > 0.0) {
            distance = std::min(distance, halfWidth / ry);
        }
        if (rz > 1.0e-8 && halfHeight > 0.0) {
            distance = std::min(distance, halfHeight / rz);
        }
        return std::isfinite(distance) ? distance : 0.0;
    };
    const double outerRadius = rayDistanceToBox(support.profile.width * 0.5,
                                                support.profile.height * 0.5,
                                                ry,
                                                rz);
    const double innerRadius = rayDistanceToBox(support.profile.innerWidth * 0.5,
                                                support.profile.innerHeight * 0.5,
                                                ry,
                                                rz);
    return outerRadius > innerRadius ? outerRadius - innerRadius : 0.0;
}

const SupportStubGeometry* bestSupportForCable(const std::vector<SupportStubGeometry>& supports,
                                               const Vector3& cableDirection) {
    if (supports.empty()) {
        return nullptr;
    }
    const SupportStubGeometry* best = &supports.front();
    double bestScore = -std::numeric_limits<double>::infinity();
    for (const SupportStubGeometry& support : supports) {
        const double alignment = std::abs(normalizedOrZero(support.direction).dot(cableDirection));
        const double perpendicularity = 1.0 - alignment;
        const double radius = supportRadiusAlongDirection(support, cableDirection);
        const double score = perpendicularity + radius * 0.02;
        if (score > bestScore) {
            best = &support;
            bestScore = score;
        }
    }
    return best;
}

struct EarPlatePlacement {
    Vector3 rootPoint = Vector3::Zero();
    Vector3 holePoint = Vector3::Zero();
    Vector3 direction = Vector3::Zero();
    Vector3 normal = Vector3::Zero();
    int supportConnectionIndex = -1;
    double requiredSupportLength = 0.0;
};

EarPlatePlacement earPlatePlacement(const Vector3& source,
                                    const Vector3& cableDirection,
                                    const Vector3& preferredNormal,
                                    const std::vector<SupportStubGeometry>& supports,
                                    const EarPlateDimensions& dimensions) {
    EarPlatePlacement placement;
    placement.direction = normalizedOrZero(cableDirection);
    if (placement.direction.isZero(kEpsilon)) {
        placement.direction = Vector3(1.0, 0.0, 0.0);
    }
    placement.normal = normalizedOrZero(preferredNormal);
    if (placement.normal.isZero(kEpsilon) || std::abs(placement.direction.dot(placement.normal)) > 0.95) {
        placement.normal = fallbackNormalForDirection(placement.direction, {});
    }
    Vector3 side = normalizedOrZero(placement.normal.cross(placement.direction));
    if (side.isZero(kEpsilon)) {
        side = fallbackNormalForDirection(placement.direction, {});
    }
    placement.normal = normalizedOrZero(placement.direction.cross(side));

    const SupportStubGeometry* support = bestSupportForCable(supports, placement.direction);
    bool hasRootPoint = false;
    double holeTravelFromRoot = 0.0;
    if (support != nullptr) {
        const Vector3 supportAxis = normalizedOrZero(support->direction);
        Vector3 radial = placement.direction - supportAxis * supportAxis.dot(placement.direction);
        if (radial.norm() <= 1.0e-8) {
            radial = placement.normal - supportAxis * supportAxis.dot(placement.normal);
        }
        radial = normalizedOrZero(radial);
        if (!radial.isZero(kEpsilon)) {
            const double supportRadius = supportRadiusAlongDirection(*support, radial);
            const double rootEmbed = std::min(std::max({dimensions.thickness * 2.4,
                                                        dimensions.holeDiameter * 0.22,
                                                        0.006}),
                                             std::max(supportRadius * 0.72, 0.006));
            const double surfaceOffset = std::max(supportRadius - rootEmbed, supportRadius * 0.18);
            const double landingStation = support->throughPartner >= 0
                                              ? 0.0
                                              : std::max({dimensions.width * 0.55,
                                                          dimensions.holeDiameter * 0.9,
                                                          dimensions.thickness * 2.0,
                                                          0.012});
            Vector3 supportWidth = supportAxis - placement.direction * supportAxis.dot(placement.direction);
            if (supportWidth.norm() > 1.0e-8) {
                supportWidth.normalize();
                placement.normal = normalizedOrZero(placement.direction.cross(supportWidth));
                side = normalizedOrZero(placement.normal.cross(placement.direction));
            }
            placement.rootPoint = source + supportAxis * landingStation + radial * surfaceOffset;
            placement.supportConnectionIndex = support->connectionIndex;
            const double halfWidth = std::max({dimensions.width * 0.5,
                                               dimensions.holeDiameter * 0.85,
                                               dimensions.thickness * 1.8,
                                               0.006});
            const double halfThickness = std::max(dimensions.thickness, 0.002) * 0.5;
            const double axialCover = std::abs(side.dot(supportAxis)) * halfWidth
                                      + std::abs(placement.normal.dot(supportAxis)) * halfThickness;
            const double radialProjection = std::max(std::abs(placement.direction.dot(radial)), 1.0e-3);
            const double rootInset = std::max(supportRadius - surfaceOffset, 0.0);
            const double clearLength = std::max({dimensions.holeCenterDistance,
                                                 dimensions.holeDiameter * 1.35,
                                                 dimensions.thickness * 2.0});
            holeTravelFromRoot = (rootInset + clearLength) / radialProjection;
            const double surfaceIntersectionAxial =
                std::abs(placement.direction.dot(supportAxis)) * (rootInset / radialProjection);
            const double weldAllowance = std::max({dimensions.thickness * 2.0,
                                                   dimensions.holeDiameter * 0.20,
                                                   0.006});
            // The rigid stub must cover the plate/stub intersection line, including the skewed
            // part of the plate that passes from its embedded root to the support surface.
            placement.requiredSupportLength = landingStation
                                              + surfaceIntersectionAxial
                                              + axialCover
                                              + weldAllowance;
            hasRootPoint = true;
        }
    }
    if (!hasRootPoint) {
        const double fallbackOffset = std::max({dimensions.width * 0.52,
                                                dimensions.holeDiameter * 0.8,
                                                dimensions.thickness * 1.5,
                                                0.008});
        placement.rootPoint = source + placement.normal * fallbackOffset;
    }

    const double clearLength = std::max({dimensions.holeCenterDistance,
                                         dimensions.holeDiameter * 1.35,
                                         dimensions.thickness * 2.0});
    if (!(holeTravelFromRoot > 0.0) || !std::isfinite(holeTravelFromRoot)) {
        holeTravelFromRoot = clearLength;
    }
    placement.holePoint = placement.rootPoint + placement.direction * holeTravelFromRoot;
    return placement;
}

void sectionFrame(const Vector3& axis,
                  const Vector3& localYHint,
                  Vector3* yOut,
                  Vector3* zOut) {
    if (yOut == nullptr || zOut == nullptr) {
        return;
    }
    Vector3 y = localYHint - axis * axis.dot(localYHint);
    if (y.norm() <= 1.0e-8) {
        y = fallbackNormalForDirection(axis, {});
    } else {
        y.normalize();
    }
    Vector3 z = normalizedOrZero(axis.cross(y));
    if (z.isZero(kEpsilon)) {
        z = fallbackNormalForDirection(axis, {});
        y = normalizedOrZero(z.cross(axis));
    }
    *yOut = y;
    *zOut = z;
}

void appendCircularSectionStubMesh(gt::model::GeneralizedNode* node,
                                   const Vector3& start,
                                   const Vector3& end,
                                   const SectionVisualProfile& profile,
                                   int segments = 32) {
    if (node == nullptr || segments < 12 || !(profile.outerDiameter > 0.0)) {
        return;
    }
    const Vector3 axis = normalizedOrZero(end - start);
    const double length = (end - start).norm();
    if (axis.isZero(kEpsilon) || !(length > kEpsilon)) {
        return;
    }
    Vector3 y;
    Vector3 z;
    sectionFrame(axis, profile.localYHint, &y, &z);

    const double outerRadius = profile.outerDiameter * 0.5;
    const double innerRadius = std::clamp(profile.innerDiameter * 0.5, 0.0, outerRadius * 0.92);
    const bool hollow = innerRadius > outerRadius * 0.08;
    const int base = static_cast<int>(node->meshVertices.size());
    const int startCenter = base;
    const int endCenter = base + 1;
    node->meshVertices.push_back(toQVector3D(start));
    node->meshVertices.push_back(toQVector3D(end));
    std::vector<int> outerStart;
    std::vector<int> outerEnd;
    std::vector<int> innerStart;
    std::vector<int> innerEnd;
    outerStart.reserve(static_cast<std::size_t>(segments));
    outerEnd.reserve(static_cast<std::size_t>(segments));
    innerStart.reserve(static_cast<std::size_t>(segments));
    innerEnd.reserve(static_cast<std::size_t>(segments));
    for (int idx = 0; idx < segments; ++idx) {
        const double theta = 2.0 * std::numbers::pi * static_cast<double>(idx) / static_cast<double>(segments);
        const Vector3 radial = std::cos(theta) * y + std::sin(theta) * z;
        outerStart.push_back(static_cast<int>(node->meshVertices.size()));
        node->meshVertices.push_back(toQVector3D(start + radial * outerRadius));
        outerEnd.push_back(static_cast<int>(node->meshVertices.size()));
        node->meshVertices.push_back(toQVector3D(end + radial * outerRadius));
        if (hollow) {
            innerStart.push_back(static_cast<int>(node->meshVertices.size()));
            node->meshVertices.push_back(toQVector3D(start + radial * innerRadius));
            innerEnd.push_back(static_cast<int>(node->meshVertices.size()));
            node->meshVertices.push_back(toQVector3D(end + radial * innerRadius));
        }
    }
    for (int idx = 0; idx < segments; ++idx) {
        const int next = (idx + 1) % segments;
        const int os0 = outerStart[static_cast<std::size_t>(idx)];
        const int os1 = outerStart[static_cast<std::size_t>(next)];
        const int oe0 = outerEnd[static_cast<std::size_t>(idx)];
        const int oe1 = outerEnd[static_cast<std::size_t>(next)];
        node->meshFaces.push_back({os0, os1, oe0});
        node->meshFaces.push_back({oe0, os1, oe1});
        if (!hollow) {
            node->meshFaces.push_back({startCenter, os1, os0});
            node->meshFaces.push_back({endCenter, oe0, oe1});
            continue;
        }
        const int is0 = innerStart[static_cast<std::size_t>(idx)];
        const int is1 = innerStart[static_cast<std::size_t>(next)];
        const int ie0 = innerEnd[static_cast<std::size_t>(idx)];
        const int ie1 = innerEnd[static_cast<std::size_t>(next)];
        node->meshFaces.push_back({is0, ie0, is1});
        node->meshFaces.push_back({is1, ie0, ie1});
        node->meshFaces.push_back({os0, is0, os1});
        node->meshFaces.push_back({os1, is0, is1});
        node->meshFaces.push_back({oe0, oe1, ie0});
        node->meshFaces.push_back({ie0, oe1, ie1});
    }
}

void appendProfileLoopStubMesh(gt::model::GeneralizedNode* node,
                               const Vector3& start,
                               const Vector3& end,
                               const SectionVisualProfile& profile) {
    if (node == nullptr) {
        return;
    }
    const Vector3 axis = normalizedOrZero(end - start);
    if (axis.isZero(kEpsilon)) {
        return;
    }
    Vector3 y;
    Vector3 z;
    sectionFrame(axis, profile.localYHint, &y, &z);
    const std::vector<SectionLoop> loops = buildSectionLoops(profile);
    for (const SectionLoop& loop : loops) {
        const std::size_t count = loop.offsets.size();
        if (count < 3) {
            continue;
        }
        std::vector<int> startIndices;
        std::vector<int> endIndices;
        startIndices.reserve(count);
        endIndices.reserve(count);
        Vector3 centerOffset = Vector3::Zero();
        for (const Vector3& offset : loop.offsets) {
            centerOffset += offset;
        }
        centerOffset /= static_cast<double>(count);
        const Vector3 startCenter = start + y * centerOffset.y() + z * centerOffset.z();
        const Vector3 endCenter = end + y * centerOffset.y() + z * centerOffset.z();
        const int startCenterIndex = static_cast<int>(node->meshVertices.size());
        if (!loop.hole) {
            node->meshVertices.push_back(toQVector3D(startCenter));
        }
        const int endCenterIndex = static_cast<int>(node->meshVertices.size());
        if (!loop.hole) {
            node->meshVertices.push_back(toQVector3D(endCenter));
        }
        for (const Vector3& offset : loop.offsets) {
            startIndices.push_back(static_cast<int>(node->meshVertices.size()));
            node->meshVertices.push_back(toQVector3D(start + y * offset.y() + z * offset.z()));
            endIndices.push_back(static_cast<int>(node->meshVertices.size()));
            node->meshVertices.push_back(toQVector3D(end + y * offset.y() + z * offset.z()));
        }
        for (std::size_t idx = 0; idx < count; ++idx) {
            const std::size_t next = (idx + 1) % count;
            const int s0 = startIndices[idx];
            const int s1 = startIndices[next];
            const int e0 = endIndices[idx];
            const int e1 = endIndices[next];
            node->meshFaces.push_back({s0, s1, e0});
            node->meshFaces.push_back({e0, s1, e1});
            if (!loop.hole) {
                node->meshFaces.push_back({startCenterIndex, s1, s0});
                node->meshFaces.push_back({endCenterIndex, e0, e1});
            }
        }
    }
}

// Outer wall, far end ring, inner wall and near end ring form one closed band.
void appendRectangularTubeStubMesh(gt::model::GeneralizedNode* node,
                                   const Vector3& start,
                                   const Vector3& end,
                                   const SectionVisualProfile& profile) {
    const Vector3 axis = normalizedOrZero(end - start);
    if (node == nullptr || axis.isZero(kEpsilon)) {
        return;
    }
    Vector3 y;
    Vector3 z;
    sectionFrame(axis, profile.localYHint, &y, &z);
    const int base = static_cast<int>(node->meshVertices.size());
    const std::array<std::array<double, 2>, 4> corners = {{{1.0, 1.0}, {-1.0, 1.0}, {-1.0, -1.0}, {1.0, -1.0}}};
    auto addRow = [&](const Vector3& origin, double width, double height) {
        for (const auto& corner : corners) {
            node->meshVertices.push_back(
                toQVector3D(origin + y * (corner[0] * width * 0.5) + z * (corner[1] * height * 0.5)));
        }
    };
    addRow(start, profile.width, profile.height);
    addRow(end, profile.width, profile.height);
    addRow(end, profile.innerWidth, profile.innerHeight);
    addRow(start, profile.innerWidth, profile.innerHeight);
    for (int row = 0; row < 4; ++row) {
        const int next = (row + 1) % 4;
        for (int corner = 0; corner < 4; ++corner) {
            const int following = (corner + 1) % 4;
            const int a = base + row * 4 + corner;
            const int b = base + row * 4 + following;
            const int c = base + next * 4 + corner;
            const int d = base + next * 4 + following;
            node->meshFaces.push_back({a, b, c});
            node->meshFaces.push_back({c, b, d});
        }
    }
}

void appendSectionStubMesh(gt::model::GeneralizedNode* node,
                           const Vector3& start,
                           const Vector3& end,
                           const SectionVisualProfile& profile) {
    if (profile.shape == QStringLiteral("circular")) {
        appendCircularSectionStubMesh(node, start, end, profile);
    } else if (profile.shape == QStringLiteral("rectangular") && profile.innerWidth > 0.0
               && profile.innerHeight > 0.0 && profile.innerWidth < profile.width
               && profile.innerHeight < profile.height) {
        appendRectangularTubeStubMesh(node, start, end, profile);
    } else {
        appendProfileLoopStubMesh(node, start, end, profile);
    }
}

#ifdef GT_HAS_OPENCASCADE

gp_Pnt toOccPoint(const Vector3& value) {
    return gp_Pnt(value.x(), value.y(), value.z());
}

gp_Dir toOccDir(const Vector3& value, const Vector3& fallback = Vector3(1.0, 0.0, 0.0)) {
    Vector3 direction = normalizedOrZero(value);
    if (direction.isZero(kEpsilon)) {
        direction = normalizedOrZero(fallback);
    }
    if (direction.isZero(kEpsilon)) {
        direction = Vector3(1.0, 0.0, 0.0);
    }
    return gp_Dir(direction.x(), direction.y(), direction.z());
}

void appendMeshFromOccShape(const TopoDS_Shape& shape,
                            gt::model::GeneralizedNode* node,
                            double linearDeflection = 0.006,
                            double angularDeflection = 0.35) {
    if (node == nullptr || shape.IsNull()) {
        return;
    }
    QHash<QString, int> vertexIndexByKey;
    auto keyFor = [](const Vector3& point) {
        const double scale = 1.0 / 1.0e-7;
        return QStringLiteral("%1,%2,%3")
            .arg(std::llround(point.x() * scale))
            .arg(std::llround(point.y() * scale))
            .arg(std::llround(point.z() * scale));
    };
    auto addVertex = [&](const Vector3& point) {
        const QString key = keyFor(point);
        const auto existing = vertexIndexByKey.constFind(key);
        if (existing != vertexIndexByKey.constEnd()) {
            return existing.value();
        }
        const int index = static_cast<int>(node->meshVertices.size());
        node->meshVertices.push_back(toQVector3D(point));
        vertexIndexByKey.insert(key, index);
        return index;
    };

    BRepMesh_IncrementalMesh mesher(shape, linearDeflection, Standard_False, angularDeflection, Standard_True);
    Q_UNUSED(mesher);
    for (TopExp_Explorer faceExplorer(shape, TopAbs_FACE); faceExplorer.More(); faceExplorer.Next()) {
        const TopoDS_Face face = TopoDS::Face(faceExplorer.Current());
        TopLoc_Location location;
        Handle(Poly_Triangulation) triangulation = BRep_Tool::Triangulation(face, location);
        if (triangulation.IsNull()) {
            continue;
        }
        const gp_Trsf transform = location.Transformation();
        const bool reversed = face.Orientation() == TopAbs_REVERSED;
        for (Standard_Integer triIdx = 1; triIdx <= triangulation->NbTriangles(); ++triIdx) {
            Standard_Integer n1 = 0;
            Standard_Integer n2 = 0;
            Standard_Integer n3 = 0;
            triangulation->Triangle(triIdx).Get(n1, n2, n3);
            const gp_Pnt p1 = triangulation->Node(n1).Transformed(transform);
            const gp_Pnt p2 = triangulation->Node(n2).Transformed(transform);
            const gp_Pnt p3 = triangulation->Node(n3).Transformed(transform);
            const int i1 = addVertex(Vector3(p1.X(), p1.Y(), p1.Z()));
            const int i2 = addVertex(Vector3(p2.X(), p2.Y(), p2.Z()));
            const int i3 = addVertex(Vector3(p3.X(), p3.Y(), p3.Z()));
            if (i1 == i2 || i2 == i3 || i3 == i1) {
                continue;
            }
            node->meshFaces.push_back(reversed ? std::array<int, 3>{i1, i3, i2}
                                               : std::array<int, 3>{i1, i2, i3});
        }
    }
}

TopoDS_Wire makeOccLoopWire(const SectionLoop& loop,
                            const Vector3& origin,
                            const Vector3& y,
                            const Vector3& z) {
    BRepBuilderAPI_MakePolygon polygon;
    for (const Vector3& offset : loop.offsets) {
        polygon.Add(toOccPoint(origin + y * offset.y() + z * offset.z()));
    }
    polygon.Close();
    return polygon.Wire();
}

TopoDS_Shape makeOccProfilePrism(const Vector3& start,
                                 const Vector3& end,
                                 const SectionVisualProfile& profile) {
    const Vector3 axis = normalizedOrZero(end - start);
    if (axis.isZero(kEpsilon)) {
        return TopoDS_Shape();
    }
    Vector3 y;
    Vector3 z;
    sectionFrame(axis, profile.localYHint, &y, &z);
    const std::vector<SectionLoop> loops = buildSectionLoops(profile);
    TopoDS_Compound compound;
    BRep_Builder builder;
    builder.MakeCompound(compound);
    for (const SectionLoop& loop : loops) {
        if (loop.hole || loop.offsets.size() < 3) {
            continue;
        }
        BRepBuilderAPI_MakeFace faceBuilder(makeOccLoopWire(loop, start, y, z));
        for (const SectionLoop& hole : loops) {
            if (!hole.hole || hole.offsets.size() < 3) {
                continue;
            }
            faceBuilder.Add(makeOccLoopWire(hole, start, y, z));
        }
        if (!faceBuilder.IsDone()) {
            continue;
        }
        const Vector3 lengthVector = end - start;
        TopoDS_Shape prism = BRepPrimAPI_MakePrism(faceBuilder.Face(),
                                                   gp_Vec(lengthVector.x(), lengthVector.y(), lengthVector.z()),
                                                   Standard_False,
                                                   Standard_True).Shape();
        if (!prism.IsNull()) {
            builder.Add(compound, prism);
        }
    }
    return compound;
}

TopoDS_Shape makeOccCircularPrism(const Vector3& start,
                                  const Vector3& end,
                                  const SectionVisualProfile& profile) {
    const Vector3 axis = normalizedOrZero(end - start);
    const double length = (end - start).norm();
    if (axis.isZero(kEpsilon) || !(length > kEpsilon) || !(profile.outerDiameter > 0.0)) {
        return TopoDS_Shape();
    }
    Vector3 y;
    Vector3 z;
    sectionFrame(axis, profile.localYHint, &y, &z);
    Q_UNUSED(z);
    const gp_Ax2 axis2(toOccPoint(start), toOccDir(axis), toOccDir(y));
    TopoDS_Shape outer = BRepPrimAPI_MakeCylinder(axis2, profile.outerDiameter * 0.5, length).Shape();
    const double innerRadius = circularStubInnerRadius(profile);
    if (innerRadius > profile.outerDiameter * 0.04) {
        TopoDS_Shape inner = BRepPrimAPI_MakeCylinder(axis2, innerRadius, length).Shape();
        outer = BRepAlgoAPI_Cut(outer, inner).Shape();
    }
    return outer;
}

TopoDS_Shape makeOccSectionStubEnvelopeShape(const Vector3& start,
                                             const Vector3& end,
                                             const SectionVisualProfile& profile) {
    const Vector3 axis = normalizedOrZero(end - start);
    const double length = (end - start).norm();
    if (axis.isZero(kEpsilon) || !(length > kEpsilon)) {
        return TopoDS_Shape();
    }
    try {
        if (profile.shape == QStringLiteral("circular")) {
            if (!(profile.outerDiameter > 0.0)) {
                return TopoDS_Shape();
            }
            Vector3 y;
            Vector3 z;
            sectionFrame(axis, profile.localYHint, &y, &z);
            Q_UNUSED(z);
            const gp_Ax2 axis2(toOccPoint(start), toOccDir(axis), toOccDir(y));
            return BRepPrimAPI_MakeCylinder(axis2, profile.outerDiameter * 0.5, length).Shape();
        }

        SectionVisualProfile envelope = profile;
        envelope.shape = QStringLiteral("rectangular");
        envelope.innerWidth = 0.0;
        envelope.innerHeight = 0.0;
        if (profile.shape == QStringLiteral("h")) {
            envelope.width = std::max(profile.flangeWidth, profile.width);
            envelope.height = profile.height;
        } else if (profile.shape == QStringLiteral("l")) {
            envelope.width = profile.width;
            envelope.height = profile.height;
        }
        envelope.width = std::max(envelope.width, 1.0e-5);
        envelope.height = std::max(envelope.height, 1.0e-5);
        return makeOccProfilePrism(start, end, envelope);
    } catch (const Standard_Failure&) {
        return TopoDS_Shape();
    } catch (...) {
        return TopoDS_Shape();
    }
}

TopoDS_Shape makeOccSectionStubShape(const Vector3& start,
                                     const Vector3& end,
                                     const SectionVisualProfile& profile) {
    try {
        return profile.shape == QStringLiteral("circular")
                   ? makeOccCircularPrism(start, end, profile)
                   : makeOccProfilePrism(start, end, profile);
    } catch (const Standard_Failure&) {
        return TopoDS_Shape();
    } catch (...) {
        return TopoDS_Shape();
    }
}

bool appendOccSectionStubMesh(gt::model::GeneralizedNode* node,
                              const Vector3& start,
                              const Vector3& end,
                              const SectionVisualProfile& profile) {
    if (node == nullptr) {
        return false;
    }
    const int oldFaceCount = static_cast<int>(node->meshFaces.size());
    const TopoDS_Shape shape = makeOccSectionStubShape(start, end, profile);
    if (shape.IsNull()) {
        return false;
    }
    appendMeshFromOccShape(shape, node);
    return static_cast<int>(node->meshFaces.size()) > oldFaceCount;
}

TopoDS_Shape makeOccRoundedEarPlateShape(const Vector3& rootPoint,
                                         const Vector3& holePoint,
                                         const Vector3& direction,
                                         const Vector3& normal,
                                         double width,
                                         double thickness,
                                         double holeDiameter) {
    const Vector3 a = normalizedOrZero(direction);
    if (a.isZero(kEpsilon)) {
        return TopoDS_Shape();
    }
    Vector3 n = normalizedOrZero(normal);
    if (n.isZero(kEpsilon) || std::abs(a.dot(n)) > 0.95) {
        n = fallbackNormalForDirection(a, {});
    }
    Vector3 b = normalizedOrZero(n.cross(a));
    if (b.isZero(kEpsilon)) {
        b = fallbackNormalForDirection(a, {});
    }
    n = normalizedOrZero(a.cross(b));

    const double backLength = std::max((holePoint - rootPoint).norm(), 0.02);
    const double halfWidth = std::max({width * 0.5, holeDiameter * 0.85, thickness * 1.8, 0.006});
    const double holeRadius = std::clamp(holeDiameter * 0.5, 0.001, halfWidth * 0.62);
    const double halfThickness = std::max(thickness, 0.002) * 0.5;
    const int segments = 32;
    SectionLoop outline;
    outline.offsets.reserve(static_cast<std::size_t>(segments + 3));
    outline.offsets.push_back(Vector3(0.0, -backLength, -halfWidth));
    outline.offsets.push_back(Vector3(0.0, 0.0, -halfWidth));
    for (int idx = 0; idx <= segments; ++idx) {
        const double theta = -0.5 * std::numbers::pi
                             + std::numbers::pi * static_cast<double>(idx) / static_cast<double>(segments);
        outline.offsets.push_back(Vector3(0.0, std::cos(theta) * halfWidth, std::sin(theta) * halfWidth));
    }
    outline.offsets.push_back(Vector3(0.0, -backLength, halfWidth));
    try {
        TopoDS_Face face =
            BRepBuilderAPI_MakeFace(makeOccLoopWire(outline, holePoint - n * halfThickness, a, b)).Face();
        TopoDS_Shape plate = BRepPrimAPI_MakePrism(face,
                                                    gp_Vec(n.x() * thickness, n.y() * thickness, n.z() * thickness),
                                                    Standard_False,
                                                   Standard_True).Shape();
        const Vector3 cutStart = holePoint - n * (halfThickness * 2.5);
        const gp_Ax2 holeAxis(toOccPoint(cutStart), toOccDir(n), toOccDir(a));
        TopoDS_Shape cutter = BRepPrimAPI_MakeCylinder(holeAxis, holeRadius, thickness * 5.0).Shape();
        plate = BRepAlgoAPI_Cut(plate, cutter).Shape();

        BRepFilletAPI_MakeFillet fillet(plate);
        const double filletRadius = std::min({halfWidth * 0.10, thickness * 0.45, holeRadius * 0.22});
        if (filletRadius > 1.0e-4) {
            for (TopExp_Explorer edgeExplorer(plate, TopAbs_EDGE); edgeExplorer.More(); edgeExplorer.Next()) {
                fillet.Add(filletRadius, TopoDS::Edge(edgeExplorer.Current()));
            }
            if (fillet.IsDone()) {
                plate = fillet.Shape();
            }
        }
        return plate;
    } catch (const Standard_Failure&) {
        return TopoDS_Shape();
    } catch (...) {
        return TopoDS_Shape();
    }
}

bool appendOccRoundedEarPlateMesh(gt::model::GeneralizedNode* node,
                                  const Vector3& rootPoint,
                                  const Vector3& holePoint,
                                  const Vector3& direction,
                                  const Vector3& normal,
                                  double width,
                                  double thickness,
                                  double holeDiameter) {
    if (node == nullptr) {
        return false;
    }
    const int oldFaceCount = static_cast<int>(node->meshFaces.size());
    const TopoDS_Shape plate = makeOccRoundedEarPlateShape(rootPoint,
                                                          holePoint,
                                                          direction,
                                                          normal,
                                                          width,
                                                          thickness,
                                                          holeDiameter);
    if (plate.IsNull()) {
        return false;
    }
    appendMeshFromOccShape(plate, node);
    return static_cast<int>(node->meshFaces.size()) > oldFaceCount;
}

#endif

void appendRoundedEarPlateMesh(gt::model::GeneralizedNode* node,
                               const Vector3& rootPoint,
                               const Vector3& holePoint,
                               const Vector3& direction,
                               const Vector3& normal,
                               double width,
                               double thickness,
                               double holeDiameter,
                               int segments = 40) {
    if (node == nullptr || segments < 16) {
        return;
    }
    const Vector3 a = normalizedOrZero(direction);
    if (a.isZero(kEpsilon)) {
        return;
    }
    Vector3 n = normalizedOrZero(normal);
    if (n.isZero(kEpsilon) || std::abs(a.dot(n)) > 0.95) {
        n = fallbackNormalForDirection(a, {});
    }
    Vector3 b = normalizedOrZero(n.cross(a));
    if (b.isZero(kEpsilon)) {
        b = fallbackNormalForDirection(a, {});
    }
    n = normalizedOrZero(a.cross(b));

    const double backLength = std::max((holePoint - rootPoint).norm(), 0.02);
    const double halfWidth = std::max({width * 0.5, holeDiameter * 0.85, thickness * 1.8, 0.006});
    const double holeRadius = std::clamp(holeDiameter * 0.5, 0.001, halfWidth * 0.62);
    const double halfThickness = std::max(thickness, 0.002) * 0.5;

    const int base = static_cast<int>(node->meshVertices.size());
    Q_UNUSED(base);
    std::vector<int> outerFront;
    std::vector<int> innerFront;
    std::vector<int> outerBack;
    std::vector<int> innerBack;
    std::vector<Vector3> outerOffsets;
    outerOffsets.reserve(static_cast<std::size_t>(segments + 3));
    outerOffsets.push_back(-a * backLength - b * halfWidth);
    outerOffsets.push_back(-b * halfWidth);
    for (int idx = 0; idx <= segments; ++idx) {
        const double theta = -0.5 * std::numbers::pi
                             + std::numbers::pi * static_cast<double>(idx) / static_cast<double>(segments);
        outerOffsets.push_back(a * (std::cos(theta) * halfWidth) + b * (std::sin(theta) * halfWidth));
    }
    outerOffsets.push_back(-a * backLength + b * halfWidth);
    outerFront.reserve(outerOffsets.size());
    innerFront.reserve(static_cast<std::size_t>(segments));
    outerBack.reserve(outerOffsets.size());
    innerBack.reserve(static_cast<std::size_t>(segments));

    auto addVertex = [&](const Vector3& point) {
        const int index = static_cast<int>(node->meshVertices.size());
        node->meshVertices.push_back(toQVector3D(point));
        return index;
    };

    for (const Vector3& offset : outerOffsets) {
        const Vector3 outerMid = holePoint + offset;
        outerFront.push_back(addVertex(outerMid + n * halfThickness));
        outerBack.push_back(addVertex(outerMid - n * halfThickness));
    }
    for (int idx = 0; idx < segments; ++idx) {
        const double theta = 2.0 * std::numbers::pi * static_cast<double>(idx) / static_cast<double>(segments);
        const Vector3 innerMid = holePoint + a * (holeRadius * std::cos(theta)) + b * (holeRadius * std::sin(theta));
        innerFront.push_back(addVertex(innerMid + n * halfThickness));
        innerBack.push_back(addVertex(innerMid - n * halfThickness));
    }

    for (std::size_t idx = 0; idx < outerFront.size(); ++idx) {
        const std::size_t next = (idx + 1) % outerFront.size();
        const int of0 = outerFront[static_cast<std::size_t>(idx)];
        const int of1 = outerFront[static_cast<std::size_t>(next)];
        const int ob0 = outerBack[static_cast<std::size_t>(idx)];
        const int ob1 = outerBack[static_cast<std::size_t>(next)];

        node->meshFaces.push_back({of0, ob0, ob1});
        node->meshFaces.push_back({of0, ob1, of1});
    }
    for (int idx = 0; idx < segments; ++idx) {
        const int next = (idx + 1) % segments;
        const int if0 = innerFront[static_cast<std::size_t>(idx)];
        const int if1 = innerFront[static_cast<std::size_t>(next)];
        const int ib0 = innerBack[static_cast<std::size_t>(idx)];
        const int ib1 = innerBack[static_cast<std::size_t>(next)];
        node->meshFaces.push_back({if0, ib1, ib0});
        node->meshFaces.push_back({if0, if1, ib1});
    }
}

#ifdef GT_HAS_OPENCASCADE
TopoDS_Shape cleanOccShape(const TopoDS_Shape& shape) {
    if (shape.IsNull()) {
        return TopoDS_Shape();
    }
    try {
        TopoDS_Shape cleaned = shape;
        ShapeFix_Shape fixer(cleaned);
        if (fixer.Perform() && !fixer.Shape().IsNull()) {
            cleaned = fixer.Shape();
        }
        ShapeUpgrade_UnifySameDomain unify(cleaned, Standard_True, Standard_True, Standard_False);
        unify.Build();
        if (!unify.Shape().IsNull()) {
            cleaned = unify.Shape();
        }
        return cleaned;
    } catch (const Standard_Failure&) {
        return shape;
    } catch (...) {
        return shape;
    }
}

TopoDS_Shape makeOccCableHeadShape(const Vector3& holePoint,
                                   const Vector3& direction,
                                   const Vector3& normal,
                                   const CableHeadDimensions& dimensions) {
    const Vector3 a = normalizedOrZero(direction);
    if (a.isZero(kEpsilon)) {
        return TopoDS_Shape();
    }
    Vector3 n = normalizedOrZero(normal);
    if (n.isZero(kEpsilon) || std::abs(a.dot(n)) > 0.95) {
        n = fallbackNormalForDirection(a, {});
    }
    const double pinRadius = std::max(dimensions.pinRadius, 0.001);
    const double pinLength = std::max(dimensions.pinLength, pinRadius * 3.0);
    const double socketRadius = std::max(dimensions.socketRadius, pinRadius * 1.2);
    const double socketLength = std::max(dimensions.socketLength, socketRadius * 2.0);
    try {
        TopoDS_Compound compound;
        BRep_Builder builder;
        builder.MakeCompound(compound);
        const Vector3 pinStart = holePoint - n * (pinLength * 0.5);
        const gp_Ax2 pinAxis(toOccPoint(pinStart), toOccDir(n), toOccDir(a));
        builder.Add(compound, BRepPrimAPI_MakeCylinder(pinAxis, pinRadius, pinLength).Shape());
        const Vector3 socketStart = holePoint + a * std::max(pinRadius * 1.4, socketRadius * 0.35);
        const gp_Ax2 socketAxis(toOccPoint(socketStart), toOccDir(a), toOccDir(n));
        TopoDS_Shape socket = BRepPrimAPI_MakeCylinder(socketAxis, socketRadius, socketLength).Shape();
        BRepFilletAPI_MakeFillet fillet(socket);
        const double filletRadius = std::min(socketRadius * 0.18, socketLength * 0.08);
        if (filletRadius > 1.0e-4) {
            for (TopExp_Explorer edgeExplorer(socket, TopAbs_EDGE); edgeExplorer.More(); edgeExplorer.Next()) {
                fillet.Add(filletRadius, TopoDS::Edge(edgeExplorer.Current()));
            }
            if (fillet.IsDone()) {
                socket = fillet.Shape();
            }
        }
        builder.Add(compound, socket);
        return compound;
    } catch (const Standard_Failure&) {
        return TopoDS_Shape();
    } catch (...) {
        return TopoDS_Shape();
    }
}

bool appendOccCableHeadMesh(gt::model::GeneralizedNode* node,
                            const Vector3& holePoint,
                            const Vector3& direction,
                            const Vector3& normal,
                            const CableHeadDimensions& dimensions) {
    if (node == nullptr) {
        return false;
    }
    const int oldFaceCount = static_cast<int>(node->meshFaces.size());
    const TopoDS_Shape shape = makeOccCableHeadShape(holePoint, direction, normal, dimensions);
    if (shape.IsNull()) {
        return false;
    }
    appendMeshFromOccShape(shape, node);
    return static_cast<int>(node->meshFaces.size()) > oldFaceCount;
}

TopoDS_Shape makeOccCompoundShape(const std::vector<TopoDS_Shape>& shapes) {
    try {
        TopoDS_Compound compound;
        BRep_Builder builder;
        builder.MakeCompound(compound);
        bool hasShape = false;
        for (const TopoDS_Shape& shape : shapes) {
            if (!shape.IsNull()) {
                builder.Add(compound, shape);
                hasShape = true;
            }
        }
        return hasShape ? TopoDS_Shape(compound) : TopoDS_Shape();
    } catch (const Standard_Failure&) {
        return TopoDS_Shape();
    } catch (...) {
        return TopoDS_Shape();
    }
}

#endif

double equivalentJointRadius(double area, const gt::model::RealJointOptions& options) {
    double radius = 0.0;
    if (area > 0.0 && std::isfinite(area)) {
        radius = std::sqrt(area / std::numbers::pi);
    }
    const double visualMinimum = std::max({options.earPlateWidth * 0.28,
                                           options.earPlateThickness * 1.8,
                                           options.holeDiameter * 0.55,
                                           0.006});
    return std::max(radius, visualMinimum);
}

SectionMechanicalProperties mechanicalPropertiesFromSection(const QString& sectionLibraryKind,
                                                            const QJsonObject& sectionParameters,
                                                            double fallbackArea,
                                                            const gt::model::RealJointOptions& options) {
    SectionMechanicalProperties properties;
    properties.area = fallbackArea > 0.0 && std::isfinite(fallbackArea) ? fallbackArea : options.beamArea;
    properties.inertiaY = options.beamInertiaY;
    properties.inertiaZ = options.beamInertiaZ;
    properties.torsionConstant = options.beamTorsionConstant;

    const QString kind = sectionParameters.value(QStringLiteral("shape"))
                             .toString(sectionLibraryKind)
                             .trimmed()
                             .toLower();
    if (kind == QStringLiteral("circular") || kind == QStringLiteral("pipe") || kind == QStringLiteral("tube")) {
        const double dOuter = positiveJsonDouble(sectionParameters,
                                                 {QStringLiteral("outerDiameter"),
                                                  QStringLiteral("outerDiameter_m"),
                                                  QStringLiteral("diameter"),
                                                  QStringLiteral("diameter_m")});
        double dInner = positiveJsonDouble(sectionParameters,
                                           {QStringLiteral("innerDiameter"),
                                            QStringLiteral("innerDiameter_m")});
        if (!(dInner >= 0.0)) {
            dInner = 0.0;
        }
        if (dOuter > 0.0) {
            dInner = std::clamp(dInner, 0.0, dOuter);
            properties.area = std::numbers::pi / 4.0 * (std::pow(dOuter, 2.0) - std::pow(dInner, 2.0));
            properties.inertiaY = std::numbers::pi / 64.0 * (std::pow(dOuter, 4.0) - std::pow(dInner, 4.0));
            properties.inertiaZ = properties.inertiaY;
            properties.torsionConstant = std::numbers::pi / 32.0 * (std::pow(dOuter, 4.0) - std::pow(dInner, 4.0));
        }
    } else if (kind == QStringLiteral("rectangular") || kind == QStringLiteral("box")) {
        const double bOuter = positiveJsonDouble(sectionParameters,
                                                 {QStringLiteral("outerWidth"),
                                                  QStringLiteral("width"),
                                                  QStringLiteral("width_m"),
                                                  QStringLiteral("flangeWidth")});
        const double hOuter = positiveJsonDouble(sectionParameters,
                                                 {QStringLiteral("outerHeight"),
                                                  QStringLiteral("height"),
                                                  QStringLiteral("height_m")});
        double bInner = positiveJsonDouble(sectionParameters,
                                           {QStringLiteral("innerWidth"),
                                            QStringLiteral("innerWidth_m")});
        double hInner = positiveJsonDouble(sectionParameters,
                                           {QStringLiteral("innerHeight"),
                                            QStringLiteral("innerHeight_m")});
        if (bOuter > 0.0 && hOuter > 0.0) {
            bInner = std::clamp(bInner, 0.0, bOuter);
            hInner = std::clamp(hInner, 0.0, hOuter);
            properties.area = bOuter * hOuter - bInner * hInner;
            properties.inertiaY = bOuter * std::pow(hOuter, 3.0) / 12.0
                                  - bInner * std::pow(hInner, 3.0) / 12.0;
            properties.inertiaZ = hOuter * std::pow(bOuter, 3.0) / 12.0
                                  - hInner * std::pow(bInner, 3.0) / 12.0;
            properties.torsionConstant = gt::model::rectangularSectionTorsion(bOuter, hOuter, bInner, hInner);
        }
    } else if (kind == QStringLiteral("h") || kind == QStringLiteral("i")) {
        const double h = positiveJsonDouble(sectionParameters, {QStringLiteral("height"), QStringLiteral("height_m")});
        const double b = positiveJsonDouble(sectionParameters,
                                            {QStringLiteral("flangeWidth"),
                                             QStringLiteral("flangeWidth_m"),
                                             QStringLiteral("width"),
                                             QStringLiteral("width_m")});
        double tw = positiveJsonDouble(sectionParameters, {QStringLiteral("webThickness"), QStringLiteral("webThickness_m")});
        double tf = positiveJsonDouble(sectionParameters, {QStringLiteral("flangeThickness"), QStringLiteral("flangeThickness_m")});
        if (h > 0.0 && b > 0.0) {
            tw = std::clamp(tw, 0.0, b);
            tf = std::clamp(tf, 0.0, h * 0.5);
            const double webHeight = std::max(0.0, h - 2.0 * tf);
            properties.area = 2.0 * b * tf + webHeight * tw;
            properties.inertiaY = b * std::pow(h, 3.0) / 12.0
                                  - (b - tw) * std::pow(webHeight, 3.0) / 12.0;
            properties.inertiaZ = 2.0 * tf * std::pow(b, 3.0) / 12.0
                                  + webHeight * std::pow(tw, 3.0) / 12.0;
            properties.torsionConstant =
                (2.0 * b * std::pow(tf, 3.0) + webHeight * std::pow(tw, 3.0)) / 3.0;
        }
    } else {
        // Angles, channels, tees and the other plate-assembled shapes.
        QJsonObject parameters = sectionParameters;
        parameters.insert(QStringLiteral("shape"), kind);
        const gt::sections::SectionGeometry geometry = gt::sections::computeSectionGeometry(parameters);
        if (geometry.valid) {
            properties.area = geometry.area;
            properties.inertiaY = geometry.inertiaY;
            properties.inertiaZ = geometry.inertiaZ;
            properties.torsionConstant = geometry.torsionConstant;
        }
    }

    if (!(properties.area > 0.0) || !std::isfinite(properties.area)) {
        properties.area = options.beamArea;
    }
    if (!(properties.inertiaY > 0.0) || !std::isfinite(properties.inertiaY)) {
        properties.inertiaY = options.beamInertiaY;
    }
    if (!(properties.inertiaZ > 0.0) || !std::isfinite(properties.inertiaZ)) {
        properties.inertiaZ = options.beamInertiaZ;
    }
    if (!(properties.torsionConstant > 0.0) || !std::isfinite(properties.torsionConstant)) {
        properties.torsionConstant = std::max(options.beamTorsionConstant, properties.inertiaY + properties.inertiaZ);
    }
    return properties;
}

double positiveJsonLengthFlexible(const QJsonObject& object,
                                  std::initializer_list<QString> meterKeys,
                                  std::initializer_list<QString> millimeterKeys) {
    const double meters = positiveJsonDouble(object, meterKeys);
    if (meters > 0.0) {
        return meters;
    }
    const double millimeters = positiveJsonDouble(object, millimeterKeys);
    return millimeters > 0.0 ? millimeters * 1.0e-3 : 0.0;
}

double cableDiameterFromElement(const gt::model::Element& element,
                                const gt::model::RealJointOptions& options) {
    double diameter = positiveJsonLengthFlexible(element.sectionParameters,
                                                 {QStringLiteral("nominalDiameter_m"),
                                                  QStringLiteral("equivalentDiameter_m"),
                                                  QStringLiteral("outerDiameter_m"),
                                                  QStringLiteral("diameter_m"),
                                                  QStringLiteral("nominalDiameter"),
                                                  QStringLiteral("equivalentDiameter"),
                                                  QStringLiteral("outerDiameter"),
                                                  QStringLiteral("diameter")},
                                                 {QStringLiteral("nominalDiameterMm"),
                                                  QStringLiteral("diameterMm"),
                                                  QStringLiteral("outerDiameterMm")});
    if (!(diameter > 0.0) && element.area > 0.0 && std::isfinite(element.area)) {
        diameter = std::sqrt(4.0 * element.area / std::numbers::pi);
    }
    if (!(diameter > 0.0) || !std::isfinite(diameter)) {
        diameter = std::max(options.holeDiameter * 0.72, 0.006);
    }
    return std::clamp(diameter, 1.0e-5, 10.0);
}

EarPlateDimensions earPlateDimensionsForCable(const gt::model::Element& cable,
                                              const gt::model::RealJointOptions& options) {
    EarPlateDimensions dimensions;
    dimensions.cableDiameter = cableDiameterFromElement(cable, options);
    const double widthRatio = options.earPlateWidthDiameterRatio > 0.0
                                  ? options.earPlateWidthDiameterRatio
                                  : 4.0;
    const double thicknessRatio = options.earPlateThicknessDiameterRatio > 0.0
                                      ? options.earPlateThicknessDiameterRatio
                                      : 1.5;
    const double clearanceRatio = options.holeClearanceDiameterRatio > 0.0
                                      ? options.holeClearanceDiameterRatio
                                      : 5.0;
    const double holeRatio = options.holeDiameterRatio > 0.0
                                 ? options.holeDiameterRatio
                                 : 1.25;
    if (options.useFixedEarPlateDimensions) {
        dimensions.width = std::max(options.earPlateWidth, 0.006);
        dimensions.thickness = std::max(options.earPlateThickness, 0.003);
    } else {
        dimensions.width = std::max(dimensions.cableDiameter * widthRatio, 0.006);
        dimensions.thickness = std::max(dimensions.cableDiameter * thicknessRatio, 0.003);
    }
    dimensions.holeDiameter = std::max(dimensions.cableDiameter * holeRatio, dimensions.cableDiameter + 0.002);
    const double halfWidth = std::max({dimensions.width * 0.5,
                                       dimensions.holeDiameter * 0.85,
                                       dimensions.thickness * 1.8,
                                       0.006});
    const double requestedHoleCenterDistance = options.useFixedEarPlateDimensions
                                                   ? dimensions.cableDiameter * clearanceRatio
                                                   : std::max(options.earPlateLength,
                                                              dimensions.cableDiameter * clearanceRatio);
    dimensions.holeCenterDistance = std::max({requestedHoleCenterDistance,
                                              dimensions.holeDiameter * 1.35,
                                              dimensions.thickness * 2.0});
    dimensions.length = dimensions.holeCenterDistance + halfWidth;
    dimensions.clearDistance = dimensions.length;
    return dimensions;
}

CableHeadDimensions cableHeadDimensionsForEarPlate(const EarPlateDimensions& plate,
                                                   const gt::model::RealJointOptions& options) {
    CableHeadDimensions dimensions;
    const double cableDiameter = std::max(plate.cableDiameter, 1.0e-5);
    const double pinDiameterRatio = options.cableHeadPinDiameterRatio > 0.0
                                        ? options.cableHeadPinDiameterRatio
                                        : 0.95;
    const double pinLengthThicknessRatio = options.cableHeadPinLengthThicknessRatio > 0.0
                                               ? options.cableHeadPinLengthThicknessRatio
                                               : 1.25;
    const double socketDiameterRatio = options.cableHeadSocketDiameterRatio > 0.0
                                           ? options.cableHeadSocketDiameterRatio
                                           : 1.8;
    const double socketLengthRatio = options.cableHeadSocketLengthDiameterRatio > 0.0
                                         ? options.cableHeadSocketLengthDiameterRatio
                                         : 3.0;
    // The hole-proportional and absolute floors only fill out small pins; they
    // must never eat the assembly clearance (thin cables have hole = d + 2 mm).
    const double fillDiameter = std::min(std::max(plate.holeDiameter * 0.84, 0.004),
                                         plate.holeDiameter - options.minimumClearance);
    dimensions.pinRadius = std::max(cableDiameter * pinDiameterRatio, fillDiameter) * 0.5;
    dimensions.pinLength = std::max({plate.thickness * pinLengthThicknessRatio,
                                     dimensions.pinRadius * 3.0,
                                     0.012});
    dimensions.socketRadius = std::max({cableDiameter * socketDiameterRatio * 0.5,
                                        dimensions.pinRadius * 1.25,
                                        0.003});
    dimensions.socketLength = std::max({cableDiameter * socketLengthRatio,
                                        dimensions.socketRadius * 2.4,
                                        0.018});
    return dimensions;
}

EarPlateDimensions defaultEarPlateDimensions(const gt::model::RealJointOptions& options) {
    EarPlateDimensions dimensions;
    // Equivalent rod size for the pin hole; no absolute floor, or its pin
    // (0.95 x 6 mm) would not fit holes up to 7 mm.
    dimensions.cableDiameter = options.holeDiameter * 0.72;
    dimensions.width = options.earPlateWidth;
    dimensions.thickness = options.earPlateThickness;
    dimensions.holeDiameter = options.holeDiameter;
    const double halfWidth = std::max({dimensions.width * 0.5,
                                       dimensions.holeDiameter * 0.85,
                                       dimensions.thickness * 1.8,
                                       0.006});
    dimensions.holeCenterDistance = std::max({options.earPlateLength,
                                              options.holeDiameter * 3.0,
                                              dimensions.holeDiameter * 1.35});
    dimensions.length = dimensions.holeCenterDistance + halfWidth;
    dimensions.clearDistance = dimensions.length;
    return dimensions;
}

struct GeneratedEndpoint {
    int beamSubnodeId = 0;
    int cableHoleSubnodeId = 0;
    Vector3 beamPoint = Vector3::Zero();
};

struct CableClampLayer {
    std::array<int, 2> connectionIndices = {-1, -1};
    Vector3 axis = Vector3::Zero();
    double diameter = 0.0;
    int score = 0;
};

struct CableClampLayout {
    CableClampLayer upper;
    CableClampLayer lower;
    Vector3 normal = Vector3(0.0, 0.0, 1.0);
    double clearance = 0.0;
    double referenceDiameter = 0.0;
};

struct CableClampGeometry {
    double footprint = 0.0; // side of the rhombus; the cables run along its sides
    double thickness = 0.0; // spacing between the two cable planes
    double cover = 0.0;
    double seam = 0.0;
    double upperRib = 0.0;
    double lowerRib = 0.0;
    double boltDiameter = 0.0;
    double boltOffset = 0.0; // along both cable axes from the centre
};

CableClampGeometry cableClampGeometry(const CableClampLayout& clampLayout,
                                      const gt::model::RealJointOptions& options) {
    CableClampGeometry geometry;
    const double d = std::max(clampLayout.referenceDiameter, 0.010);
    const double requested = std::max(options.clampLengthDiameterRatio, 4.0) * d;
    const double layerGap = clampLayout.upper.diameter * 0.5 + clampLayout.lower.diameter * 0.5
                            + clampLayout.clearance;
    geometry.thickness = std::max(layerGap, 0.75 * d);
    geometry.cover = std::max(std::min(clampLayout.upper.diameter, clampLayout.lower.diameter) * 0.45, d * 0.25);
    geometry.seam = std::max(d * 0.02, 0.0005);
    geometry.upperRib = std::max(clampLayout.upper.diameter * 0.8, d * 0.35);
    geometry.lowerRib = std::max(clampLayout.lower.diameter * 0.8, d * 0.35);
    geometry.boltDiameter = std::clamp(d * 0.55, requested * 0.06, requested * 0.16);
    // Bolts sit in the four quadrants between the cables. Their distance from a cable
    // shrinks with the crossing angle, so a shallow crossing needs a longer clamp.
    const double sine = std::max(clampLayout.upper.axis.cross(clampLayout.lower.axis).norm(), 0.1);
    const double washer = geometry.boltDiameter * 1.05;
    const double clearCable = std::max(geometry.upperRib, geometry.lowerRib) + washer + 0.1 * d;
    const double clearEdge = washer + 0.2 * d;
    geometry.footprint = std::max(requested, 2.0 * (clearCable + clearEdge) / sine);
    geometry.boltOffset = std::max(clearCable / sine, geometry.footprint * 0.28);
    return geometry;
}

int clampLayerScoreForElement(const gt::model::Element& element) {
    const QString text =
        QStringLiteral("%1 %2 %3 %4")
            .arg(element.role, element.name, element.sectionName, QString::fromUtf8(QJsonDocument(element.sectionParameters).toJson(QJsonDocument::Compact)))
            .toLower();
    int score = 0;
    if (text.contains(QStringLiteral("承重"))
        || text.contains(QStringLiteral("carrying"))
        || text.contains(QStringLiteral("lower"))) {
        score += 10;
    }
    if (text.contains(QStringLiteral("稳定"))
        || text.contains(QStringLiteral("stabilizing"))
        || text.contains(QStringLiteral("upper"))) {
        score -= 10;
    }
    return score;
}

bool buildCableClampLayout(const std::vector<ConnectionInfo>& connections,
                           const std::vector<gt::model::Element>& elements,
                           const gt::model::RealJointOptions& options,
                           CableClampLayout* layout,
                           QString* errorMessage) {
    if (layout == nullptr) {
        return false;
    }
    std::vector<int> cableIndices;
    cableIndices.reserve(connections.size());
    for (std::size_t idx = 0; idx < connections.size(); ++idx) {
        if (connections[idx].kind == ConnectionInfo::Kind::Cable) {
            cableIndices.push_back(static_cast<int>(idx));
        }
    }
    if (cableIndices.size() != 4) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("正交索夹节点需要恰好 4 根索。");
        }
        return false;
    }

    auto elementForConnection = [&elements](const ConnectionInfo& info) -> const gt::model::Element* {
        for (const gt::model::Element& element : elements) {
            if (element.id == info.id) {
                return &element;
            }
        }
        return nullptr;
    };
    auto pairParallelScore = [&connections](int lhs, int rhs) {
        return -connections[static_cast<std::size_t>(lhs)].direction.dot(
            connections[static_cast<std::size_t>(rhs)].direction);
    };

    const std::array<std::array<int, 4>, 3> pairings = {{
        {0, 1, 2, 3},
        {0, 2, 1, 3},
        {0, 3, 1, 2}
    }};
    double bestScore = -1.0;
    std::array<int, 4> bestPairing = pairings[0];
    for (const auto& pairing : pairings) {
        const double score = pairParallelScore(cableIndices[static_cast<std::size_t>(pairing[0])],
                                               cableIndices[static_cast<std::size_t>(pairing[1])])
                             + pairParallelScore(cableIndices[static_cast<std::size_t>(pairing[2])],
                                                 cableIndices[static_cast<std::size_t>(pairing[3])]);
        if (score > bestScore) {
            bestScore = score;
            bestPairing = pairing;
        }
    }
    if (bestScore < 1.90 || pairParallelScore(cableIndices[bestPairing[0]], cableIndices[bestPairing[1]]) < 0.95 ||
        pairParallelScore(cableIndices[bestPairing[2]], cableIndices[bestPairing[3]]) < 0.95) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("正交索夹节点的 4 根索不能识别为两组近似共线索。");
        }
        return false;
    }

    auto makeLayer = [&](int a, int b) {
        CableClampLayer layer;
        layer.connectionIndices = {a, b};
        Vector3 axis = connections[static_cast<std::size_t>(a)].direction;
        if (axis.dot(connections[static_cast<std::size_t>(b)].direction) < 0.0) {
            axis = normalizedOrZero(axis - connections[static_cast<std::size_t>(b)].direction);
        } else {
            axis = normalizedOrZero(axis + connections[static_cast<std::size_t>(b)].direction);
        }
        if (axis.isZero(kEpsilon)) {
            axis = connections[static_cast<std::size_t>(a)].direction;
        }
        layer.axis = axis;
        for (int connectionIndex : layer.connectionIndices) {
            const gt::model::Element* element = elementForConnection(connections[static_cast<std::size_t>(connectionIndex)]);
            if (element != nullptr) {
                layer.diameter = std::max(layer.diameter, cableDiameterFromElement(*element, options));
                layer.score += clampLayerScoreForElement(*element);
            }
        }
        return layer;
    };

    CableClampLayer first = makeLayer(cableIndices[static_cast<std::size_t>(bestPairing[0])],
                                      cableIndices[static_cast<std::size_t>(bestPairing[1])]);
    CableClampLayer second = makeLayer(cableIndices[static_cast<std::size_t>(bestPairing[2])],
                                       cableIndices[static_cast<std::size_t>(bestPairing[3])]);
    const double angleDot = std::abs(first.axis.dot(second.axis));
    const double maxOrthogonalDot = std::cos(70.0 * std::numbers::pi / 180.0);
    if (angleDot > (options.jointType == QStringLiteral("angled_cable_clamp")
                        ? std::cos(10.0 * std::numbers::pi / 180.0)
                        : maxOrthogonalDot)) {
        if (errorMessage != nullptr) {
            *errorMessage = options.jointType == QStringLiteral("angled_cable_clamp")
                                ? QStringLiteral("斜交索夹的两组索夹角应在 10°-170° 范围内。")
                                : QStringLiteral("正交索夹节点的两组索夹角不在 70°-110° 范围内。");
        }
        return false;
    }

    // Carrying cables are intentionally placed on the lower layer; stabilizing cables stay above.
    bool usedMetadata = first.score != second.score;
    if (first.score < second.score) {
        std::swap(first, second);
    }
    if (options.clampSwapLayers) {
        std::swap(first, second);
    }
    if (!usedMetadata && !options.clampSwapLayers && errorMessage != nullptr) {
        *errorMessage = QStringLiteral("未能从名称/角色识别承重索和稳定索，已按第一组索作为承重索。");
    }

    Vector3 normal = normalizedOrZero(first.axis.cross(second.axis));
    if (normal.isZero(kEpsilon)) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("正交索夹节点局部法向无效。");
        }
        return false;
    }
    if (normal.dot(Vector3(0.0, 0.0, 1.0)) < 0.0) {
        normal = -normal;
    }
    const double referenceDiameter = std::max({first.diameter, second.diameter, 0.010});
    layout->upper = second;
    layout->lower = first;
    layout->normal = normal;
    layout->referenceDiameter = referenceDiameter;
    layout->clearance = std::max(0.0, options.clampClearanceDiameterRatio) * referenceDiameter;
    return true;
}

// All templates use the same closed meshes in preview and final generation.
// Tessellation is the only preview simplification.
template <class F> void appendPositivePart(gt::model::GeneralizedNode &node, F append) {
    const auto first = node.meshFaces.size();
    append();
    double volume = 0;
    const Vector3 origin =
        node.meshVertices.empty()
            ? Vector3::Zero()
            : Vector3(node.meshVertices.front().x(), node.meshVertices.front().y(), node.meshVertices.front().z());
    for (size_t i = first; i < node.meshFaces.size(); ++i) {
        const auto f = node.meshFaces[i];
        auto point = [&](int j) -> Vector3 {
            const auto v = node.meshVertices[j];
            return Vector3(v.x(), v.y(), v.z()) - origin;
        };
        volume += point(f[0]).dot(point(f[1]).cross(point(f[2])));
    }
    if (volume < 0)
        for (size_t i = first; i < node.meshFaces.size(); ++i)
            std::swap(node.meshFaces[i][1], node.meshFaces[i][2]);
}

using Point2 = Eigen::Vector2d;

std::vector<Point2> convexHull(std::vector<Point2> points) {
    std::sort(points.begin(), points.end(), [](const Point2 &a, const Point2 &b) {
        return a.x() < b.x() || (a.x() == b.x() && a.y() < b.y());
    });
    auto turn = [](const Point2 &o, const Point2 &a, const Point2 &b) {
        return (a.x() - o.x()) * (b.y() - o.y()) - (a.y() - o.y()) * (b.x() - o.x());
    };
    if (points.size() < 3)
        return points;
    std::vector<Point2> hull(2 * points.size());
    size_t count = 0;
    for (const Point2 &point : points) {
        while (count >= 2 && turn(hull[count - 2], hull[count - 1], point) <= 1e-14)
            --count;
        hull[count++] = point;
    }
    const size_t lower = count + 1;
    for (size_t i = points.size() - 1; i > 0; --i) {
        const Point2 &point = points[i - 1];
        while (count >= lower && turn(hull[count - 2], hull[count - 1], point) <= 1e-14)
            --count;
        hull[count++] = point;
    }
    hull.resize(count - 1);
    return hull;
}

void appendCirclePoints(std::vector<Point2> &points, const Point2 &center, double radius, int segments) {
    for (int i = 0; i < segments; ++i) {
        const double angle = 2 * std::numbers::pi * i / segments;
        points.push_back(center + radius * Point2(std::cos(angle), std::sin(angle)));
    }
}

// Plan of a plate around one round hole. The outline must be star-shaped about the
// hole, so the plate is laid out along rays from it and no triangulator is needed.
struct PlateRays {
    std::vector<Point2> outer;
    std::vector<Point2> inner;
};

PlateRays plateRays(const std::vector<Point2> &outline, const Point2 &hole, double holeRadius, int holeSegments) {
    auto cross = [](const Point2 &a, const Point2 &b) { return a.x() * b.y() - a.y() * b.x(); };
    std::vector<std::pair<double, bool>> rays;
    for (int j = 0; j < holeSegments; ++j)
        rays.push_back({2 * std::numbers::pi * j / holeSegments, false});
    for (const Point2 &point : outline) {
        const double angle = std::atan2(point.y() - hole.y(), point.x() - hole.x());
        rays.push_back({angle < 0 ? angle + 2 * std::numbers::pi : angle, true});
    }
    std::sort(rays.begin(), rays.end());
    // Rays closer than this would leave sliver faces; outline corners take priority.
    constexpr double merge = 2e-3;
    std::vector<std::pair<double, bool>> angles;
    for (const auto &ray : rays) {
        if (!angles.empty() && ray.first - angles.back().first < merge) {
            if (ray.second && !angles.back().second)
                angles.back() = ray;
            continue;
        }
        angles.push_back(ray);
    }
    if (angles.size() > 1 && angles.front().first + 2 * std::numbers::pi - angles.back().first < merge) {
        if (angles.back().second && !angles.front().second)
            angles.front() = {angles.back().first - 2 * std::numbers::pi, true};
        angles.pop_back();
    }
    PlateRays plan;
    for (const auto &angle : angles) {
        const Point2 ray(std::cos(angle.first), std::sin(angle.first));
        double reach = std::numeric_limits<double>::max();
        for (size_t k = 0; k < outline.size(); ++k) {
            const Point2 p = outline[k] - hole, edge = outline[(k + 1) % outline.size()] - outline[k];
            const double denominator = cross(ray, edge);
            if (std::abs(denominator) < 1e-14)
                continue;
            const double t = cross(p, edge) / denominator, s = cross(p, ray) / denominator;
            if (t > 0 && s >= -1e-9 && s <= 1 + 1e-9)
                reach = std::min(reach, t);
        }
        plan.outer.push_back(hole + ray * reach);
        plan.inner.push_back(hole + ray * holeRadius);
    }
    return plan;
}

// Closed plate with one round hole.
void jointHoledPlate(gt::model::GeneralizedNode &node, const Vector3 &origin, const Vector3 &u, const Vector3 &v,
                     const Vector3 &z, double thickness, const std::vector<Point2> &outline, const Point2 &hole,
                     double holeRadius, int holeSegments) {
    const PlateRays plan = plateRays(outline, hole, holeRadius, holeSegments);
    appendPositivePart(node, [&] {
        const int base = int(node.meshVertices.size());
        auto place = [&](const Point2 &point, double side) {
            node.meshVertices.push_back(
                toQVector3D(origin + u * point.x() + v * point.y() + z * (side * thickness / 2)));
        };
        for (size_t k = 0; k < plan.outer.size(); ++k) {
            place(plan.outer[k], -1);
            place(plan.inner[k], -1);
            place(plan.outer[k], 1);
            place(plan.inner[k], 1);
        }
        for (size_t k = 0; k < plan.outer.size(); ++k) {
            int a = base + int(k) * 4, b = base + int((k + 1) % plan.outer.size()) * 4;
            node.meshFaces.insert(node.meshFaces.end(), {{a, b, a + 2},
                                                         {a + 2, b, b + 2},
                                                         {a + 1, a + 3, b + 1},
                                                         {a + 3, b + 3, b + 1},
                                                         {a + 2, b + 2, a + 3},
                                                         {a + 3, b + 2, b + 3},
                                                         {a, a + 1, b},
                                                         {a + 1, b + 1, b}});
        }
    });
}

// Plan triangles welded by position. Extruded, walls appear only on the free edges,
// so pieces laid side by side become one plate with no seam between them.
struct FlatMesh {
    std::vector<Point2> points;
    std::vector<std::array<int, 3>> triangles;
    std::map<std::pair<long long, long long>, int> cells;

    int add(const Point2 &point) {
        constexpr double cell = 1e-7;
        const long long cx = std::llround(point.x() / cell), cy = std::llround(point.y() / cell);
        for (long long dx = -1; dx <= 1; ++dx)
            for (long long dy = -1; dy <= 1; ++dy) {
                const auto found = cells.find({cx + dx, cy + dy});
                if (found != cells.end())
                    return found->second;
            }
        points.push_back(point);
        cells[{cx, cy}] = int(points.size()) - 1;
        return int(points.size()) - 1;
    }
};

void jointExtrude(gt::model::GeneralizedNode &node, const Vector3 &origin, const Vector3 &u, const Vector3 &v,
                  const Vector3 &z, double thickness, const FlatMesh &plan) {
    appendPositivePart(node, [&] {
        const int top = int(node.meshVertices.size()), bottom = top + int(plan.points.size());
        for (double side : {1., -1.})
            for (const Point2 &point : plan.points)
                node.meshVertices.push_back(
                    toQVector3D(origin + u * point.x() + v * point.y() + z * (side * thickness / 2)));
        std::set<std::pair<int, int>> edges;
        for (const auto &t : plan.triangles) {
            node.meshFaces.push_back({top + t[0], top + t[1], top + t[2]});
            node.meshFaces.push_back({bottom + t[0], bottom + t[2], bottom + t[1]});
            for (int i = 0; i < 3; ++i)
                edges.insert({t[i], t[(i + 1) % 3]});
        }
        for (const auto &[a, b] : edges)
            if (!edges.contains({b, a}))
                node.meshFaces.insert(node.meshFaces.end(), {{top + b, top + a, bottom + a},
                                                             {top + b, bottom + a, bottom + b}});
    });
}

// Closed plate from a convex outline.
void jointPolygonPlate(gt::model::GeneralizedNode &node, const Vector3 &origin, const Vector3 &u, const Vector3 &v,
                       const Vector3 &z, double thickness, const std::vector<Point2> &outline) {
    if (outline.size() < 3)
        return;
    Point2 mean = Point2::Zero();
    for (const Point2 &point : outline)
        mean += point;
    mean /= double(outline.size());
    appendPositivePart(node, [&] {
        auto place = [&](const Point2 &point, double side) {
            node.meshVertices.push_back(
                toQVector3D(origin + u * point.x() + v * point.y() + z * (side * thickness / 2)));
        };
        const int top = int(node.meshVertices.size()), bottom = top + 1, ring = top + 2;
        place(mean, 1);
        place(mean, -1);
        for (const Point2 &point : outline) {
            place(point, 1);
            place(point, -1);
        }
        const int count = int(outline.size());
        for (int i = 0; i < count; ++i) {
            const int t0 = ring + 2 * i, b0 = t0 + 1, t1 = ring + 2 * ((i + 1) % count), b1 = t1 + 1;
            node.meshFaces.insert(node.meshFaces.end(),
                                  {{top, t0, t1}, {bottom, b1, b0}, {t1, t0, b0}, {t1, b0, b1}});
        }
    });
}

// Closed solid of revolution. Rows are {station along the axis, radius}; both
// ends are capped, so a row may step in or out. Six segments give a hexagon.
void jointRevolve(gt::model::GeneralizedNode &node, const Vector3 &base, const Vector3 &axis,
                  const std::vector<std::array<double, 2>> &rows, int segments) {
    const Vector3 z = normalizedOrZero(axis);
    if (z.isZero(kEpsilon) || rows.size() < 2)
        return;
    const Vector3 x = fallbackNormalForDirection(z, {}), y = z.cross(x);
    appendPositivePart(node, [&] {
        const int first = int(node.meshVertices.size()), rowCount = int(rows.size());
        node.meshVertices.push_back(toQVector3D(base + z * rows.front()[0]));
        for (const auto &row : rows)
            for (int i = 0; i < segments; ++i) {
                const double angle = 2 * std::numbers::pi * i / segments;
                node.meshVertices.push_back(
                    toQVector3D(base + z * row[0] + (x * std::cos(angle) + y * std::sin(angle)) * row[1]));
            }
        const int last = int(node.meshVertices.size());
        node.meshVertices.push_back(toQVector3D(base + z * rows.back()[0]));
        auto at = [&](int row, int i) { return first + 1 + row * segments + i % segments; };
        for (int i = 0; i < segments; ++i) {
            node.meshFaces.push_back({first, at(0, i + 1), at(0, i)});
            for (int row = 0; row + 1 < rowCount; ++row) {
                const int a = at(row, i), b = at(row, i + 1), c = at(row + 1, i), d = at(row + 1, i + 1);
                node.meshFaces.insert(node.meshFaces.end(), {{a, b, c}, {c, b, d}});
            }
            node.meshFaces.push_back({last, at(rowCount - 1, i), at(rowCount - 1, i + 1)});
        }
    });
}

// Closed loft through rings of equal size; the two end rings must be convex.
void jointLoft(gt::model::GeneralizedNode &node, const std::vector<std::vector<Vector3>> &rings) {
    if (rings.size() < 2 || rings.front().size() < 3)
        return;
    const int count = int(rings.front().size()), rowCount = int(rings.size());
    auto mean = [&](const std::vector<Vector3> &ring) {
        Vector3 sum = Vector3::Zero();
        for (const Vector3 &point : ring)
            sum += point;
        return Vector3(sum / double(ring.size()));
    };
    appendPositivePart(node, [&] {
        const int first = int(node.meshVertices.size());
        node.meshVertices.push_back(toQVector3D(mean(rings.front())));
        for (const auto &ring : rings)
            for (const Vector3 &point : ring)
                node.meshVertices.push_back(toQVector3D(point));
        const int last = int(node.meshVertices.size());
        node.meshVertices.push_back(toQVector3D(mean(rings.back())));
        auto at = [&](int row, int i) { return first + 1 + row * count + i % count; };
        for (int i = 0; i < count; ++i) {
            node.meshFaces.push_back({first, at(0, i + 1), at(0, i)});
            for (int row = 0; row + 1 < rowCount; ++row) {
                const int a = at(row, i), b = at(row, i + 1), c = at(row + 1, i), d = at(row + 1, i + 1);
                node.meshFaces.insert(node.meshFaces.end(), {{a, b, c}, {c, b, d}});
            }
            node.meshFaces.push_back({last, at(rowCount - 1, i), at(rowCount - 1, i + 1)});
        }
    });
}

// Rectangle and circle rings with matching vertex order, for lofts between them.
std::vector<Vector3> rectangleRing(const Vector3 &center, const Vector3 &y, const Vector3 &z, double halfY,
                                   double halfZ, int count) {
    const std::array<Point2, 5> corners = {Point2(halfY, halfZ), Point2(-halfY, halfZ), Point2(-halfY, -halfZ),
                                           Point2(halfY, -halfZ), Point2(halfY, halfZ)};
    std::vector<Vector3> ring;
    const int perEdge = count / 4;
    for (int edge = 0; edge < 4; ++edge)
        for (int i = 0; i < perEdge; ++i) {
            const Point2 point = corners[edge] + (corners[edge + 1] - corners[edge]) * (double(i) / perEdge);
            ring.push_back(center + y * point.x() + z * point.y());
        }
    return ring;
}

std::vector<Vector3> circleRing(const Vector3 &center, const Vector3 &y, const Vector3 &z, double radius, int count) {
    std::vector<Vector3> ring;
    for (int i = 0; i < count; ++i) {
        const double angle = std::numbers::pi / 4 + 2 * std::numbers::pi * i / count;
        ring.push_back(center + (y * std::cos(angle) + z * std::sin(angle)) * radius);
    }
    return ring;
}

void jointCylinder(gt::model::GeneralizedNode &node, const Vector3 &start, const Vector3 &end, double diameter,
                   double inner = 0, int segments = 32) {
    SectionVisualProfile p;
    p.outerDiameter = diameter;
    p.innerDiameter = inner;
    p.localYHint = fallbackNormalForDirection(normalizedOrZero(end - start), {});
    appendPositivePart(node, [&] { appendCircularSectionStubMesh(&node, start, end, p, segments); });
}

void jointSphere(gt::model::GeneralizedNode &node, const Vector3 &center, double radius, double wall, int segments) {
    auto surface = [&](double r, bool inward) {
        const int base = int(node.meshVertices.size()), rings = segments / 2;
        node.meshVertices.push_back(toQVector3D(center + Vector3(0, 0, r)));
        for (int j = 1; j < rings; ++j)
            for (int i = 0; i < segments; ++i) {
                const double t = std::numbers::pi * j / rings, p = 2 * std::numbers::pi * i / segments;
                node.meshVertices.push_back(toQVector3D(
                    center + Vector3(r * std::sin(t) * std::cos(p), r * std::sin(t) * std::sin(p), r * std::cos(t))));
            }
        const int bottom = int(node.meshVertices.size());
        node.meshVertices.push_back(toQVector3D(center - Vector3(0, 0, r)));
        auto face = [&](int a, int b, int c) {
            if (inward)
                std::swap(b, c);
            node.meshFaces.push_back({a, b, c});
        };
        for (int i = 0; i < segments; ++i) {
            int next = (i + 1) % segments;
            face(base, base + 1 + i, base + 1 + next);
            for (int j = 0; j < rings - 2; ++j) {
                int a = base + 1 + j * segments + i, b = base + 1 + j * segments + next;
                face(a, a + segments, b);
                face(b, a + segments, b + segments);
            }
            face(bottom, base + 1 + (rings - 2) * segments + next, base + 1 + (rings - 2) * segments + i);
        }
    };
    surface(radius, false);
    if (wall > 0 && wall < radius)
        surface(radius - wall, true);
}

// Fastener proportions follow common hexagon bolts: the seat is the plate surface.
double washerThickness(double bolt) { return bolt * .14; }
double nutHeight(double bolt) { return bolt * .85; }
double boltHeadHeight(double bolt) { return bolt * .62; }
double washerRadius(double bolt) { return bolt * 1.05; }

void jointHexagon(gt::model::GeneralizedNode &node, const Vector3 &seat, const Vector3 &outward, double bolt,
                  double height) {
    const double corner = bolt * .92;
    jointRevolve(node, seat, outward,
                 {{0, corner * .93}, {height * .12, corner}, {height * .88, corner}, {height, corner * .93}}, 6);
}

void jointWasher(gt::model::GeneralizedNode &node, const Vector3 &seat, const Vector3 &outward, double bolt,
                 int segments) {
    jointRevolve(node, seat, outward, {{0, washerRadius(bolt)}, {washerThickness(bolt), washerRadius(bolt)}}, segments);
}

void jointRod(gt::model::GeneralizedNode &node, const Vector3 &start, const Vector3 &axis, double length,
              double diameter, int segments) {
    const double r = diameter / 2, chamfer = r * .35;
    jointRevolve(node, start, axis,
                 {{0, r * .82}, {chamfer, r}, {length - chamfer, r}, {length, r * .82}}, segments);
}

// Bolt through a stack of plates: head and washer seated `headOffset` along +axis
// from `center`, nut and washer `nutOffset` along -axis, thread showing past the nut.
void jointThroughBolt(gt::model::GeneralizedNode &node, const Vector3 &center, const Vector3 &axis, double headOffset,
                      double nutOffset, double bolt, int segments) {
    const double washer = washerThickness(bolt);
    jointWasher(node, center + axis * headOffset, axis, bolt, segments);
    jointHexagon(node, center + axis * (headOffset + washer), axis, bolt, boltHeadHeight(bolt));
    jointWasher(node, center - axis * nutOffset, -axis, bolt, segments);
    jointHexagon(node, center - axis * (nutOffset + washer), -axis, bolt, nutHeight(bolt));
    const double bottom = nutOffset + washer + nutHeight(bolt) + bolt * .45,
                 top = headOffset + washer + boltHeadHeight(bolt) * .5;
    jointRod(node, center - axis * bottom, axis, bottom + top, bolt, segments);
}

// Anchor rod cast into the foundation: nut and washer on the plate, rod running on below it.
void jointAnchorBolt(gt::model::GeneralizedNode &node, const Vector3 &seat, const Vector3 &axis, double plateThickness,
                     double bolt, int segments) {
    const double washer = washerThickness(bolt), top = washer + nutHeight(bolt) + bolt * .9,
                 bottom = plateThickness + bolt * 5;
    jointWasher(node, seat, axis, bolt, segments);
    jointHexagon(node, seat + axis * washer, axis, bolt, nutHeight(bolt));
    jointRod(node, seat - axis * bottom, axis, bottom + top, bolt, segments);
}

// Outline of a lug: rounded head about the hole, straight flanks down to the root.
// `feet` replaces the square root end when the lug stands on a surface.
void jointEar(gt::model::GeneralizedNode &node, const Vector3 &root, const Vector3 &hole, const Vector3 &direction,
              const Vector3 &normal, double width, double thickness, double holeDiameter, int segments,
              const std::vector<Vector3> &feet = {}) {
    const Vector3 x = normalizedOrZero(direction), z = normalizedOrZero(normal - x * x.dot(normal)), y = z.cross(x);
    const double back = std::max((hole - root).dot(x), holeDiameter), half = width / 2;
    std::vector<Point2> outline;
    appendCirclePoints(outline, Point2::Zero(), half, segments);
    if (feet.empty()) {
        outline.push_back({-back, half});
        outline.push_back({-back, -half});
    }
    for (const Vector3 &foot : feet)
        outline.push_back({(foot - hole).dot(x), (foot - hole).dot(y)});
    jointHoledPlate(node, hole, x, y, z, thickness, convexHull(std::move(outline)), Point2::Zero(), holeDiameter / 2,
                    segments);
}

void jointPin(gt::model::GeneralizedNode &node, const Vector3 &center, const Vector3 &axis, double outerHalfWidth,
              double length, double diameter, int segments) {
    jointRod(node, center - axis * (length / 2), axis, length, diameter, segments);
    const double head = diameter * .34;
    jointRevolve(node, center - axis * outerHalfWidth, -axis,
                 {{0, diameter * .82}, {head * .7, diameter * .82}, {head, diameter * .7}}, segments);
    jointHexagon(node, center + axis * outerHalfWidth, axis, diameter, nutHeight(diameter) * .7);
}

// Forged fork terminal, in stations measured from the pin along the cable. The arms
// clear the ear plate head, merge into a solid block and neck down to the socket.
struct ForkGeometry {
    double arm = 0.0;
    double halfThickness = 0.0;
    double headRadius = 0.0;
    double neckHalfWidth = 0.0;
    double slotEnd = 0.0;
    double blockEnd = 0.0;
    double shoulderEnd = 0.0;
    double noseStart = 0.0;
    double end = 0.0;
    double noseRadius = 0.0;
    double pinLength = 0.0;
};

ForkGeometry forkGeometry(const EarPlateDimensions &plate, const gt::model::RealJointOptions &options) {
    const auto head = cableHeadDimensionsForEarPlate(plate, options);
    ForkGeometry fork;
    fork.arm = std::max(options.plateThickness, plate.thickness * .65);
    fork.halfThickness = plate.thickness / 2 + options.forkClearance + fork.arm;
    fork.headRadius = std::min(plate.width / 2, std::max(plate.holeDiameter * 1.15, head.socketRadius * 1.1));
    fork.neckHalfWidth = std::max(fork.headRadius * .92, head.socketRadius);
    fork.slotEnd = plate.width / 2 + std::max(2 * options.forkClearance, plate.cableDiameter * .1);
    fork.blockEnd = fork.slotEnd + fork.neckHalfWidth * .45;
    const double wide = std::max(fork.neckHalfWidth, fork.halfThickness);
    fork.shoulderEnd = fork.blockEnd + std::max((wide - head.socketRadius) * .9, head.socketRadius * .3);
    fork.noseStart = fork.shoulderEnd + head.socketLength;
    fork.noseRadius = std::max(plate.cableDiameter * .56, head.socketRadius * .72);
    fork.end = fork.noseStart + head.socketRadius * .35;
    fork.pinLength = std::max(head.pinLength, 2 * fork.halfThickness + 2 * options.minimumClearance);
    return fork;
}

void jointFork(gt::model::GeneralizedNode &node, const Vector3 &hole, const Vector3 &direction, const Vector3 &normal,
               const EarPlateDimensions &plate, const gt::model::RealJointOptions &options) {
    const auto head = cableHeadDimensionsForEarPlate(plate, options);
    const ForkGeometry fork = forkGeometry(plate, options);
    const Vector3 x = normalizedOrZero(direction), z = normalizedOrZero(normal - x * x.dot(normal)), y = z.cross(x);
    const int segments = options.lightweightPreview ? 20 : 36, ringCount = options.lightweightPreview ? 24 : 32;
    std::vector<Point2> outline{{fork.slotEnd, fork.neckHalfWidth}, {fork.slotEnd, -fork.neckHalfWidth}};
    appendCirclePoints(outline, Point2::Zero(), fork.headRadius, segments);
    outline = convexHull(std::move(outline));
    for (double sign : {-1., 1.})
        jointHoledPlate(node, hole + z * (sign * (fork.halfThickness - fork.arm / 2)), x, y, z, fork.arm, outline,
                        Point2::Zero(), plate.holeDiameter / 2, segments);
    jointLoft(node, {rectangleRing(hole + x * fork.slotEnd, y, z, fork.neckHalfWidth, fork.halfThickness, ringCount),
                     rectangleRing(hole + x * fork.blockEnd, y, z, fork.neckHalfWidth, fork.halfThickness, ringCount),
                     circleRing(hole + x * fork.shoulderEnd, y, z, head.socketRadius, ringCount),
                     circleRing(hole + x * fork.noseStart, y, z, head.socketRadius, ringCount),
                     circleRing(hole + x * fork.end, y, z, fork.noseRadius, ringCount)});
    jointPin(node, hole, z, fork.halfThickness, fork.pinLength, head.pinRadius * 2, segments);
}

struct JointPortPlan {
    ConnectionInfo connection;
    int side = 0; // -1 previous path point, +1 next path point
    Vector3 point = Vector3::Zero();  // where the member attaches
    Vector3 hinge = Vector3::Zero();  // centre of the release of a hinged beam end
    Vector3 outlet = Vector3::Zero(); // tip of the joint body, for the clearance check
    Vector3 normal = Vector3(0, 0, 1);
    double radius = 0;
    std::vector<Vector3> path; // ordered entry -> exit for a continuous saddle
    gt::model::GeneralizedNode connectorMesh;
    QJsonObject dimensions;
};

// A circular plate planned as one sector per bolt hole, avoiding a triangulator for
// several holes. Neighbouring sectors weld together into a single plate.
void jointBoltPlate(gt::model::GeneralizedNode &node, const Vector3 &center, const Vector3 &z,
                    const gt::model::RealJointOptions &o) {
    const Vector3 x = fallbackNormalForDirection(z, {}), y = z.cross(x);
    const double radius = o.bodyDiameter / 2, halfAngle = std::numbers::pi / o.boltCount;
    const Point2 hole(o.boltCircleDiameter / 2, 0);
    const double holeRadius = (o.boltDiameter + o.minimumClearance) / 2;
    const int arcSegments = std::max(4, (o.lightweightPreview ? 48 : 96) / o.boltCount);
    std::vector<Point2> outline{{0, 0}};
    for (int j = 0; j <= arcSegments; ++j) {
        const double a = -halfAngle + 2 * halfAngle * j / arcSegments;
        outline.push_back({radius * std::cos(a), radius * std::sin(a)});
    }
    const PlateRays sector = plateRays(outline, hole, holeRadius, o.lightweightPreview ? 16 : 32);
    FlatMesh plan;
    for (int i = 0; i < o.boltCount; ++i) {
        const double angle = 2 * std::numbers::pi * i / o.boltCount, c = std::cos(angle), s = std::sin(angle);
        auto add = [&](const Point2 &p) { return plan.add({p.x() * c - p.y() * s, p.x() * s + p.y() * c}); };
        const size_t count = sector.outer.size();
        for (size_t k = 0; k < count; ++k) {
            const size_t next = (k + 1) % count;
            const int o0 = add(sector.outer[k]), o1 = add(sector.outer[next]), i0 = add(sector.inner[k]),
                      i1 = add(sector.inner[next]);
            if (o0 != o1)
                plan.triangles.push_back({o0, o1, i0});
            plan.triangles.push_back({i0, o1, i1});
        }
    }
    jointExtrude(node, center, x, y, z, o.plateThickness, plan);
}

double sectionBoxWidth(const SectionVisualProfile &section) {
    return section.shape == QStringLiteral("h") ? section.flangeWidth : section.width;
}

double sectionSmallestSize(const SectionVisualProfile &section) {
    return section.shape == QStringLiteral("circular") ? section.outerDiameter
                                                       : std::min(sectionBoxWidth(section), section.height);
}

double sectionLargestSize(const SectionVisualProfile &section) {
    return section.shape == QStringLiteral("circular") ? section.outerDiameter
                                                       : std::max(sectionBoxWidth(section), section.height);
}

// Half extent of a member section measured across `across`.
double sectionHalfExtent(const SectionVisualProfile &section, const Vector3 &axis, const Vector3 &across) {
    if (section.shape == QStringLiteral("circular"))
        return section.outerDiameter / 2;
    Vector3 y, z;
    sectionFrame(axis, section.localYHint, &y, &z);
    return (std::abs(across.dot(y)) * sectionBoxWidth(section) + std::abs(across.dot(z)) * section.height) / 2;
}

bool sectionIsHollow(const SectionVisualProfile &section) {
    if (section.shape == QStringLiteral("circular"))
        return section.innerDiameter > 0;
    return section.shape == QStringLiteral("rectangular") && section.innerWidth > 0 && section.innerHeight > 0;
}

// Plate as wide as the member section, starting at `start` and running along `x`.
void jointSectionPlate(gt::model::GeneralizedNode &node, const Vector3 &start, const Vector3 &x,
                       const SectionVisualProfile &section, double thickness) {
    SectionVisualProfile plate;
    plate.localYHint = section.localYHint;
    if (section.shape == QStringLiteral("circular")) {
        plate.outerDiameter = section.outerDiameter;
    } else {
        plate.shape = QStringLiteral("rectangular");
        plate.width = sectionBoxWidth(section);
        plate.height = section.height;
    }
    appendPositivePart(node, [&] { appendSectionStubMesh(&node, start, start + x * thickness, plate); });
}

// Closes a tube end facing the node. Returns the length taken along the member.
double jointTubeEnd(gt::model::GeneralizedNode &node, const Vector3 &start, const Vector3 &x,
                    const SectionVisualProfile &section, double plateThickness, int segments) {
    if (section.shape == QStringLiteral("circular")) {
        const double radius = section.outerDiameter / 2, length = radius * .9;
        jointRevolve(node, start, x, {{0, radius * .42}, {length, radius}, {length * 1.1, radius}}, segments);
        return length;
    }
    if (sectionIsHollow(section))
        jointSectionPlate(node, start, x, section, plateThickness);
    return 0;
}

// Fork socket into a member: a welded cone for round sections, an end plate
// otherwise. Returns the station along the member where its section starts.
double jointForkAdapter(gt::model::GeneralizedNode &node, const Vector3 &hole, const Vector3 &x,
                        const SectionVisualProfile &section, const EarPlateDimensions &plate,
                        const gt::model::RealJointOptions &o, int segments) {
    const auto head = cableHeadDimensionsForEarPlate(plate, o);
    const ForkGeometry fork = forkGeometry(plate, o);
    const double tail = std::max(sectionSmallestSize(section) * .2, .02);
    double station = fork.noseStart;
    if (section.shape == QStringLiteral("circular")) {
        const double radius = section.outerDiameter / 2;
        const double cone = std::max((radius - head.socketRadius) * 1.1, 0.);
        jointRevolve(node, hole + x * station, x,
                     {{0, head.socketRadius}, {cone + 1e-4, radius}, {cone + tail, radius}}, segments);
        station += cone;
    } else {
        const double thickness = std::max(o.plateThickness, sectionSmallestSize(section) * .06);
        jointSectionPlate(node, hole + x * station, x, section, thickness);
        station += thickness;
    }
    appendPositivePart(node, [&] { appendSectionStubMesh(&node, hole + x * station, hole + x * (station + tail), section); });
    return station + tail;
}

// Hinged beam end drawn as a real release: the body carries a lug or a ball cup,
// the connector carries the fork or the ball and an end plate that takes the beam.
void jointBeamHinge(JointPortPlan &port, gt::model::GeneralizedNode &joint, const Vector3 &stubEnd,
                    const SectionVisualProfile &section, const gt::model::RealJointOptions &o) {
    const Vector3 x = port.connection.direction, n = normalizedOrZero(port.normal - x * x.dot(port.normal)),
                  side = n.cross(x);
    const double size = sectionSmallestSize(section), plate = std::max(o.plateThickness, size * .06),
                 gap = std::max(o.forkClearance, size * .01);
    const int segments = o.lightweightPreview ? 20 : 32;
    auto &link = port.connectorMesh;
    jointSectionPlate(joint, stubEnd, x, section, plate);
    const Vector3 root = stubEnd + x * plate;
    double reach = 0;
    if (o.beamConnection == QStringLiteral("spherical")) {
        const double ball = size * .3;
        port.hinge = root + x * (ball * .95);
        jointRevolve(joint, root, x, {{0, ball * 1.45}, {ball * .6, ball * 1.45}, {ball * .92, ball * 1.12}}, segments);
        jointSphere(link, port.hinge, ball, 0, o.lightweightPreview ? 16 : 24);
        reach = ball * 1.7;
        jointCylinder(link, port.hinge, port.hinge + x * reach, ball * 1.1, 0, segments);
    } else {
        const double lug = size * .55, thick = size * .16, arm = size * .13, pin = size * .2;
        port.hinge = root + x * (lug * .62);
        jointEar(joint, root, port.hinge, x, n, lug, thick, pin * 1.1, segments);
        reach = lug * .65 + gap;
        std::vector<Point2> outline{{reach, lug * .55}, {reach, -lug * .55}};
        appendCirclePoints(outline, Point2::Zero(), lug / 2, segments);
        outline = convexHull(std::move(outline));
        const double middle = thick / 2 + gap + arm / 2;
        for (double sign : {-1., 1.})
            jointHoledPlate(link, port.hinge + n * (sign * middle), x, side, n, arm, outline, Point2::Zero(), pin * .55,
                            segments);
        const double outer = middle + arm / 2;
        jointPin(link, port.hinge, n, outer, 2 * outer + 2 * o.minimumClearance, pin, segments);
    }
    const Vector3 end = port.hinge + x * reach;
    jointSectionPlate(link, end, x, section, plate);
    port.point = end + x * (plate + std::max(size * .25, .02));
    appendPositivePart(link, [&] { appendSectionStubMesh(&link, end + x * plate, port.point, section); });
}

// Stiffening ribs from a plate up the member, midway between the bolts.
void jointRibs(gt::model::GeneralizedNode &node, const Vector3 &seat, const Vector3 &z,
               const SectionVisualProfile &section, const gt::model::RealJointOptions &o, double maxHeight) {
    const Vector3 x = fallbackNormalForDirection(z, {}), y = z.cross(x);
    const double plateRadius = o.bodyDiameter / 2, thickness = std::max(o.plateThickness * .6, .004);
    const double spacing = o.boltCircleDiameter / 2 * std::sin(std::numbers::pi / o.boltCount);
    if (spacing < washerRadius(o.boltDiameter) + thickness)
        return;
    const int step = o.boltCount > 8 ? 2 : 1;
    SupportStubGeometry member;
    member.direction = z;
    member.profile = section;
    for (int i = 0; i < o.boltCount; i += step) {
        const double angle = 2 * std::numbers::pi * (i + .5) / o.boltCount;
        const Vector3 radial = x * std::cos(angle) + y * std::sin(angle);
        const double inner = supportRadiusAlongDirection(member, radial) * .97, outer = plateRadius * .96;
        const double height = std::min((outer - inner) * 1.2, maxHeight);
        if (outer < inner * 1.12 || height < thickness)
            continue;
        jointPolygonPlate(node, seat, radial, z, radial.cross(z), thickness,
                          {{inner, 0}, {outer, 0}, {outer, height * .18}, {inner, height}});
    }
}

// Half-round cover over a cable. The end faces follow `edge`, the direction of the
// plate edge they meet, so a skewed clamp keeps its ribs flush with the plates.
void appendHalfCylinderRibMesh(gt::model::GeneralizedNode* node,
                               const Vector3& center,
                               const Vector3& axis,
                               const Vector3& outward,
                               const Vector3& edge,
                               double length,
                               double radius,
                               int segments = 16) {
    if (node == nullptr || !(length > kEpsilon) || !(radius > kEpsilon) || segments < 6) {
        return;
    }
    const Vector3 u = normalizedOrZero(axis);
    const Vector3 n = normalizedOrZero(outward);
    if (u.isZero(kEpsilon) || n.isZero(kEpsilon)) {
        return;
    }
    Vector3 v = normalizedOrZero(n.cross(u));
    if (v.isZero(kEpsilon)) {
        v = fallbackNormalForDirection(u, {});
    }
    const double across = edge.dot(v);
    const double shear = std::abs(across) > 1.0e-6 ? edge.dot(u) / across : 0.0;

    const Vector3 start = center - u * (length * 0.5);
    const Vector3 end = center + u * (length * 0.5);
    const int startCenter = static_cast<int>(node->meshVertices.size());
    node->meshVertices.push_back(toQVector3D(start));
    const int endCenter = static_cast<int>(node->meshVertices.size());
    node->meshVertices.push_back(toQVector3D(end));

    std::vector<int> startArc;
    std::vector<int> endArc;
    startArc.reserve(static_cast<std::size_t>(segments + 1));
    endArc.reserve(static_cast<std::size_t>(segments + 1));
    for (int idx = 0; idx <= segments; ++idx) {
        const double theta = std::numbers::pi * static_cast<double>(idx) / static_cast<double>(segments);
        const Vector3 radial = v * (std::cos(theta) * radius) + n * (std::sin(theta) * radius);
        const Vector3 skew = u * (std::cos(theta) * radius * shear);
        startArc.push_back(static_cast<int>(node->meshVertices.size()));
        node->meshVertices.push_back(toQVector3D(start + radial + skew));
        endArc.push_back(static_cast<int>(node->meshVertices.size()));
        node->meshVertices.push_back(toQVector3D(end + radial + skew));
    }
    for (int idx = 0; idx < segments; ++idx) {
        const int s0 = startArc[static_cast<std::size_t>(idx)];
        const int s1 = startArc[static_cast<std::size_t>(idx + 1)];
        const int e0 = endArc[static_cast<std::size_t>(idx)];
        const int e1 = endArc[static_cast<std::size_t>(idx + 1)];
        node->meshFaces.push_back({s0, s1, e0});
        node->meshFaces.push_back({e0, s1, e1});
        node->meshFaces.push_back({startCenter, s1, s0});
        node->meshFaces.push_back({endCenter, e0, e1});
    }
    const int sFirst = startArc.front();
    const int sLast = startArc.back();
    const int eFirst = endArc.front();
    const int eLast = endArc.back();
    node->meshFaces.push_back({sFirst, eFirst, startCenter});
    node->meshFaces.push_back({startCenter, eFirst, endCenter});
    node->meshFaces.push_back({startCenter, endCenter, sLast});
    node->meshFaces.push_back({sLast, endCenter, eLast});
}

// Three plates bolted through: a middle plate between the two cable layers and a
// cover plate over each layer. The rhombus sides run along the two cables, so each
// cable leaves through the middle of an edge at any crossing angle.
void appendCableClampMesh(gt::model::GeneralizedNode* node,
                          const Vector3& center,
                          const CableClampLayout& clampLayout,
                          const gt::model::RealJointOptions& options) {
    if (node == nullptr) {
        return;
    }
    const Vector3 x = normalizedOrZero(clampLayout.upper.axis);
    const Vector3 lower = normalizedOrZero(clampLayout.lower.axis);
    const Vector3 z = normalizedOrZero(clampLayout.normal);
    if (x.isZero(kEpsilon) || lower.isZero(kEpsilon) || z.isZero(kEpsilon)) {
        return;
    }
    const Vector3 y = z.cross(x);
    const CableClampGeometry geometry = cableClampGeometry(clampLayout, options);
    const double half = geometry.footprint * 0.5;
    const Point2 along(half, 0.0), across = Point2(lower.dot(x), lower.dot(y)) * half;
    const std::vector<Point2> outline =
        convexHull({along + across, across - along, -along - across, along - across});
    jointPolygonPlate(*node, center, x, y, z, geometry.thickness - 2.0 * geometry.seam, outline);
    for (double side : {1.0, -1.0}) {
        jointPolygonPlate(*node,
                          center + z * (side * (geometry.thickness + geometry.cover) * 0.5),
                          x,
                          y,
                          z,
                          geometry.cover,
                          outline);
    }
    const int segments = options.lightweightPreview ? 16 : 28;
    appendPositivePart(*node, [&] {
        appendHalfCylinderRibMesh(node, center + z * (geometry.thickness * 0.5), x, z, lower, geometry.footprint,
                                  geometry.upperRib, segments);
    });
    appendPositivePart(*node, [&] {
        appendHalfCylinderRibMesh(node, center - z * (geometry.thickness * 0.5), lower, -z, x, geometry.footprint,
                                  geometry.lowerRib, segments);
    });
    const double face = geometry.thickness * 0.5 + geometry.cover;
    for (double sx : {-1.0, 1.0}) {
        for (double sy : {-1.0, 1.0}) {
            jointThroughBolt(*node, center + (x * sx + lower * sy) * geometry.boltOffset, z, face, face,
                             geometry.boltDiameter, options.lightweightPreview ? 12 : 16);
        }
    }
}

QString validateJointOptions(const gt::model::RealJointOptions &o) {
    if (!gt::model::realJointTypes().contains(o.jointType))
        return QStringLiteral("不支持的节点类型：%1").arg(o.jointType);
    const QJsonObject values = gt::model::realJointOptionsToJson(o);
    for (auto it = values.begin(); it != values.end(); ++it)
        if (it.value().isDouble() && !std::isfinite(it.value().toDouble()))
            return QStringLiteral("参数 %1 必须是有限数值。").arg(it.key());
    for (double v : {o.stubLength,
                     o.earPlateWidthDiameterRatio,
                     o.earPlateThicknessDiameterRatio,
                     o.holeClearanceDiameterRatio,
                     o.holeDiameterRatio,
                     o.cableHeadPinDiameterRatio,
                     o.cableHeadPinLengthThicknessRatio,
                     o.cableHeadSocketDiameterRatio,
                     o.cableHeadSocketLengthDiameterRatio,
                     o.clampLengthDiameterRatio,
                     o.bodyDiameter,
                     o.plateThickness,
                     o.connectionLength,
                     o.minimumClearance,
                     o.boltDiameter,
                     o.boltCircleDiameter,
                     o.saddleRadius,
                     o.beamElasticModulus,
                     o.beamArea,
                     o.beamInertiaY,
                     o.beamInertiaZ,
                     o.beamTorsionConstant,
                     o.boltBallMemberStrength,
                     o.boltBallForceRatio})
        if (!(v > 0))
            return QStringLiteral("长度、比例和截面参数必须为正数。");
    if (o.earPlateLength < 0 || o.forkClearance < 0 || o.clampClearanceDiameterRatio < 0 || o.flangeGap < 0 ||
        o.beamDensity < 0 || o.bodyWallThickness < 0 || o.bodyWallThickness >= o.bodyDiameter / 2 || o.boltCount < 3 ||
        o.boltCount > 64 || o.saddleSegments < 4 || o.saddleSegments > 64 || o.beamPoissonRatio <= -1 ||
        o.beamPoissonRatio >= .5 || !isFiniteVector(o.localAxis) || o.localAxis.norm() < 1e-9)
        return QStringLiteral("壁厚、间隙、螺栓数、分段数、泊松比或局部轴参数无效。");
    if (o.useFixedEarPlateDimensions && (!(o.earPlateWidth > 0) || !(o.earPlateThickness > 0)))
        return QStringLiteral("固定耳板尺寸必须为正数。");
    if (!QStringList{"fixed", "sliding", "friction"}.contains(o.cableConnection) ||
        !QStringList{"rigid", "spherical", "revolute"}.contains(o.beamConnection) ||
        !QStringList{"none", "fixed", "pinned", "roller"}.contains(o.supportMode))
        return QStringLiteral("连接方式或支座方式无效。");
    if ((o.jointType == "anchor_base" || o.jointType == "flange") &&
        (o.boltCircleDiameter + o.boltDiameter + 3 * o.minimumClearance >= o.bodyDiameter ||
         o.boltCircleDiameter * std::sin(std::numbers::pi / o.boltCount) <= o.boltDiameter + 2 * o.minimumClearance))
        return QStringLiteral("螺栓孔与外缘或相邻螺栓的净距不足。");
    return {};
}

// Sheave in a bolted yoke. The cable runs in a round groove on the side facing the
// node, so the cheek plates and the base stand on the opposite side of the wheel.
void jointSaddle(gt::model::GeneralizedNode &joint, const Vector3 &center, const Vector3 &normal,
                 const Vector3 &awayFromCable, double cableDiameter, const gt::model::RealJointOptions &o) {
    const double wheelRadius = o.saddleRadius, d = cableDiameter, t = o.plateThickness;
    const int segments = o.lightweightPreview ? 56 : 112, round = o.lightweightPreview ? 20 : 32;
    const double core = std::max(wheelRadius - d / 2, wheelRadius * .3);
    const double axle = std::min(std::max({o.boltDiameter, wheelRadius * .14, d * 1.2}), core * .5);
    const double rimHalf = d + t, rimTop = wheelRadius + d / 2, chamfer = std::min(t, d) * .25;
    const double groove = d * .54, hub = std::min(axle * 1.7, core * .85), hubHalf = rimHalf * 1.15;
    const double rimInner = wheelRadius - d / 2 - std::max(d * .8, t);
    std::vector<std::array<double, 2>> rows;
    const bool spoked = rimInner > hub * 1.6;
    if (spoked) {
        const double web = std::max(t * .5, d * .25);
        rows.insert(rows.end(), {{-hubHalf, hub}, {-web, hub * 1.2}, {-web, rimInner * .94}, {-rimHalf, rimInner}});
    } else {
        rows.push_back({-rimHalf, hub});
    }
    rows.insert(rows.end(), {{-rimHalf, rimTop - chamfer}, {-rimHalf + chamfer, rimTop}, {-groove - d * .3, rimTop}});
    const int arc = o.lightweightPreview ? 8 : 14;
    for (int i = 0; i <= arc; ++i) {
        const double angle = std::numbers::pi * (1 + double(i) / arc);
        rows.push_back({groove * std::cos(angle), wheelRadius + groove * std::sin(angle)});
    }
    rows.insert(rows.end(), {{groove + d * .3, rimTop}, {rimHalf - chamfer, rimTop}, {rimHalf, rimTop - chamfer}});
    if (spoked) {
        const double web = std::max(t * .5, d * .25);
        rows.insert(rows.end(), {{rimHalf, rimInner}, {web, rimInner * .94}, {web, hub * 1.2}, {hubHalf, hub}});
    } else {
        rows.push_back({rimHalf, hub});
    }
    jointRevolve(joint, center, normal, rows, segments);

    const Vector3 down = awayFromCable, along = normal.cross(down);
    const double cheek = spoked ? hubHalf : rimHalf, cheekMiddle = cheek + std::max(o.forkClearance, .002) + t / 2;
    const double cheekOuter = cheekMiddle + t / 2, base = rimTop + std::max(wheelRadius * .08, d * .5);
    const double foot = wheelRadius * .82, headRadius = axle * 1.9, baseThickness = t * 1.6;
    std::vector<Point2> outline{{base + baseThickness / 2, foot}, {base + baseThickness / 2, -foot}};
    appendCirclePoints(outline, Point2::Zero(), headRadius, round);
    outline = convexHull(std::move(outline));
    for (double sign : {-1., 1.})
        jointHoledPlate(joint, center + normal * (sign * cheekMiddle), down, along, normal, t, outline, Point2::Zero(),
                        axle * .52, round);
    jointPin(joint, center, normal, cheekOuter, 2 * cheekOuter + 2 * o.minimumClearance, axle, round);

    const double bolt = std::max(o.boltDiameter, wheelRadius * .07), halfLength = foot * 1.25;
    const double halfWidth = cheekOuter + washerRadius(bolt) * 2.4;
    const Vector3 baseCenter = center + down * (base + baseThickness / 2);
    jointPolygonPlate(joint, baseCenter, along, normal, down, baseThickness,
                      {{halfLength, halfWidth}, {-halfLength, halfWidth}, {-halfLength, -halfWidth}, {halfLength, -halfWidth}});
    for (double sa : {-1., 1.})
        for (double sn : {-1., 1.}) {
            const Vector3 c = baseCenter + along * (sa * (halfLength - washerRadius(bolt) * 1.6)) +
                              normal * (sn * (halfWidth - washerRadius(bolt) * 1.2));
            jointThroughBolt(joint, c, -down, baseThickness / 2, baseThickness / 2, bolt, round);
        }
}

// Common plate for lugs that meet only each other. Each lug runs in until it clears
// its neighbours, and the plate is the convex hull of those root corners.
void jointLugHub(gt::model::GeneralizedNode &joint, const Vector3 &source, const Vector3 &axis,
                 const std::vector<EarPlatePlacement> &placements, const std::vector<EarPlateDimensions> &dimensions) {
    const Vector3 u = fallbackNormalForDirection(axis, {}), v = axis.cross(u);
    std::vector<Point2> outline;
    double low = std::numeric_limits<double>::max(), high = -low, widest = 0;
    for (size_t i = 0; i < placements.size(); ++i) {
        const Vector3 d = placements[i].direction, n = placements[i].normal, side = n.cross(d);
        const double half = dimensions[i].width / 2, thick = dimensions[i].thickness / 2;
        const double hole = (placements[i].holePoint - source).dot(d);
        double root = half * .6;
        for (size_t j = 0; j < placements.size(); ++j) {
            const double cosine = std::clamp(d.dot(placements[j].direction), -1., 1.),
                         sine = std::sqrt(1 - cosine * cosine);
            if (j != i && sine > .12)
                root = std::max(root, (dimensions[j].width / 2 + half * cosine) / sine);
        }
        root = std::max(std::min(root, hole - half * 1.05), 0.);
        widest = std::max(widest, half);
        for (double s : {-1., 1.})
            for (double t : {-1., 1.}) {
                const Vector3 corner = d * root + side * (s * half) + n * (t * thick);
                outline.push_back({corner.dot(u), corner.dot(v)});
                low = std::min(low, corner.dot(axis));
                high = std::max(high, corner.dot(axis));
            }
    }
    outline = convexHull(std::move(outline));
    Point2 mean = Point2::Zero();
    for (const Point2 &point : outline)
        mean += point;
    double area = 0;
    for (size_t k = 0; k < outline.size(); ++k) {
        const Point2 &a = outline[k], &b = outline[(k + 1) % outline.size()];
        area += a.x() * b.y() - a.y() * b.x();
    }
    const double proud = std::max((high - low) * .05, .001);
    const Vector3 middle = source + axis * ((low + high) / 2);
    if (outline.size() >= 3 && area / 2 > widest * widest * .5)
        jointPolygonPlate(joint, middle, u, v, axis, high - low + 2 * proud, outline);
    else
        jointCylinder(joint, source + axis * (low - proud), source + axis * (high + proud), widest * 2.2);
}

// ---- Bolt-ball joint (螺栓球节点), JGJ 7-2010 section 5.3 ---------------------------
// Steel ball with a milled face per member; a high-strength bolt runs from the cone
// or sealing plate welded into the tube, through a hexagonal sleeve, into the ball.

struct BoltBallBolt {
    int size;     // nominal diameter, mm
    double pitch; // mm
    double area;  // effective area at the thread A_eff, mm2
    double capacity; // tensile design capacity N_t^b, kN
};

// JGJ 7-2010 table 5.3.4: grade 10.9 for M12-M36 (430 MPa), 9.8 for M39-M64x4 (385 MPa).
constexpr std::array<BoltBallBolt, 18> kBoltBallBolts = {
    {{12, 1.75, 84, 36.1},     {14, 2, 115, 49.5},     {16, 2, 157, 67.5},     {20, 2.5, 245, 105.3},
     {22, 2.5, 303, 130.5},    {24, 3, 353, 151.5},    {27, 3, 459, 197.5},    {30, 3.5, 561, 241.2},
     {33, 3.5, 694, 298.4},    {36, 4, 817, 351.3},    {39, 4, 976, 375.6},    {42, 4.5, 1120, 431.5},
     {45, 4.5, 1310, 502.8},   {48, 5, 1470, 567.1},   {52, 5, 1760, 676.7},   {56, 4, 2144, 825.4},
     {60, 4, 2485, 956.6},     {64, 4, 2851, 1097.6}}};
constexpr double kBoltBallEngagement = 1.1;  // xi: thread length screwed into the ball / bolt diameter
constexpr double kBoltBallSleeveRatio = 1.8; // lambda: sleeve circumscribed diameter / bolt diameter
constexpr double kBoltBallConeAngle = 30.0;  // cone wall to member axis, degrees (code limit 40)

QString boltBallBoltName(int size) {
    return size >= 56 ? QStringLiteral("M%1×4").arg(size) : QStringLiteral("M%1").arg(size);
}

// JGJ 7-2010 table 5.3.7: minimum sealing plate / cone base thickness, mm. From M36 up
// the table gives a cone base only.
double boltBallEndPlateThickness(int size) {
    if (size <= 14)
        return 12;
    if (size <= 16)
        return 14;
    if (size <= 24)
        return 16;
    if (size <= 33)
        return 20;
    if (size <= 42)
        return 30;
    if (size <= 52)
        return 35;
    if (size <= 60)
        return 40;
    return 45;
}

// Set screw 0.16-0.18 times the bolt diameter, not under 3 mm, from M5 to M10.
int boltBallScrewSize(int size) {
    const double wanted = std::max(3.0, .17 * size);
    for (int screw : {5, 6, 8, 10})
        if (screw >= wanted)
            return screw;
    return 10;
}

struct BoltBallMember {
    int bolt = 0;
    double designForce = 0.0, capacity = 0.0;                         // N
    double sleeveFlats = 0.0, sleeveCorner = 0.0, sleeveLength = 0.0; // m; corner = circumscribed diameter
    int screw = 0;
    bool cone = false;
    double plateThickness = 0.0, baseRadius = 0.0, coneLength = 0.0; // m
    double tubeDiameter = 0.0;
    double faceRadius() const { return sleeveCorner / 2 + 5e-4; }
    double faceDistance(double ballRadius) const {
        return std::sqrt(std::max(ballRadius * ballRadius - faceRadius() * faceRadius(), 0.));
    }
    double tubeStart(double ballRadius) const {
        return faceDistance(ballRadius) + sleeveLength + plateThickness + coneLength;
    }
    // Corners of the parts on this member as (distance from the ball centre, radius).
    std::vector<Point2> outline(double ballRadius) const {
        const double end = faceDistance(ballRadius) + sleeveLength;
        std::vector<Point2> corners{{faceDistance(ballRadius), sleeveCorner / 2}, {end, sleeveCorner / 2}};
        if (cone)
            corners.insert(corners.end(), {{end, baseRadius}, {end + plateThickness + coneLength, tubeDiameter / 2}});
        else
            corners.push_back({end, std::max(tubeDiameter, sleeveCorner) / 2});
        return corners;
    }
    // Half angle seen from the ball centre that this member's parts take up.
    double envelope(double ballRadius) const {
        double angle = 0;
        for (const Point2 &corner : outline(ballRadius))
            angle = std::max(angle, std::atan2(corner.y(), corner.x()));
        return angle;
    }
};

// Bolt for the design force, the sleeve and the end piece of one member.
QString sizeBoltBallMember(double area, const SectionVisualProfile &section, const gt::model::RealJointOptions &o,
                           BoltBallMember *m) {
    m->tubeDiameter = section.outerDiameter;
    m->designForce = o.boltBallForceRatio * area * o.boltBallMemberStrength * 1e6;
    const BoltBallBolt *bolt = nullptr;
    for (const auto &candidate : kBoltBallBolts)
        if (candidate.capacity * 1e3 >= m->designForce) {
            bolt = &candidate;
            break;
        }
    if (!bolt)
        return QStringLiteral("设计拉力 %1 kN 超过 M64×4 高强度螺栓的受拉承载力 %2 kN")
            .arg(m->designForce / 1e3, 0, 'f', 1)
            .arg(kBoltBallBolts.back().capacity, 0, 'f', 1);
    const double d = bolt->size; // mm
    m->bolt = bolt->size;
    m->capacity = bolt->capacity * 1e3;
    m->screw = boltBallScrewSize(bolt->size);
    // Sleeve (5.3.6): the smallest wrench size whose corners reach lambda d and whose net
    // section at the screw hole carries the design force in compression. Bore = bolt + 1 mm.
    // Table 5.3.2: Q235B for bores 13-34 mm, Q345 / 45 steel for 37-65 mm.
    const double sleeveStrength = bolt->size <= 33 ? 215.0 : 295.0;
    static constexpr double flats[] = {22, 24, 27, 30, 32, 34, 36, 41, 46, 50, 55, 60, 65, 70,
                                       75, 80, 85, 90, 95, 100, 105, 110, 115, 120, 130, 140, 150, 160};
    double across = 0;
    for (double s : flats) {
        const double bore = d + 1, wall = (s - bore) / 2;
        const double net = std::sqrt(3.) / 2 * s * s - std::numbers::pi * bore * bore / 4 - m->screw * wall;
        if (s * 2 / std::sqrt(3.) >= kBoltBallSleeveRatio * d && wall > m->screw * .5 &&
            net * sleeveStrength >= m->designForce) {
            across = s;
            break;
        }
    }
    if (across <= 0)
        return QStringLiteral("%1 的套筒在常用扳手尺寸内无法满足承压要求").arg(boltBallBoltName(bolt->size));
    m->sleeveFlats = across / 1e3;
    m->sleeveCorner = across * 2 / std::sqrt(3.) / 1e3;
    // Sleeve length l = m + B + n: slot B = xi d - K, K the thread left outside the
    // sleeve (at least two pitches), m and n from the slot ends to the sleeve ends.
    const double keep = std::max(4.0, 2 * bolt->pitch), slot = kBoltBallEngagement * d - keep;
    m->sleeveLength = std::ceil(slot + 2 * 1.5 * m->screw) / 1e3;
    m->plateThickness = boltBallEndPlateThickness(bolt->size) / 1e3;
    // 5.3.7 and its commentary: sealing plates for tubes under 76 mm, cones from 76 mm;
    // table 5.3.7 has cone bases only from M36. Cone base 1-2 mm wider than the sleeve
    // corners, wall inclination under 40 degrees.
    m->baseRadius = m->sleeveCorner / 2 + 1e-3;
    m->cone = section.outerDiameter >= .076 - 1e-9 || bolt->size >= 36;
    m->coneLength = m->cone ? std::abs(section.outerDiameter / 2 - m->baseRadius) /
                                  std::tan(kBoltBallConeAngle * std::numbers::pi / 180)
                            : 0.;
    return {};
}

// JGJ 7 5.3.3: the neighbouring bolts must not meet inside the ball (5.3.3-1), and the
// sleeves need their full contact faces (5.3.3-2). d1 >= ds are the two bolts at the
// angle theta, xi = 1.1, lambda = 1.8.
double boltBallFormulaDiameter(const std::vector<Vector3> &directions, const std::vector<BoltBallMember> &members) {
    double diameter = 0;
    for (const auto &m : members)
        diameter = std::max(diameter, m.faceRadius() * 2 * 1.2);
    for (size_t i = 0; i < members.size(); ++i)
        for (size_t j = i + 1; j < members.size(); ++j) {
            const double theta = std::acos(std::clamp(directions[i].dot(directions[j]), -1., 1.));
            if (theta > std::numbers::pi / 2)
                continue;
            const auto &big = members[i].bolt >= members[j].bolt ? members[i] : members[j];
            const auto &small = members[i].bolt >= members[j].bolt ? members[j] : members[i];
            const double d1 = big.bolt / 1e3, ds = small.bolt / 1e3, s = std::sin(theta), c = std::cos(theta) / s;
            const double xi = kBoltBallEngagement, lambda = kBoltBallSleeveRatio;
            diameter = std::max(diameter, std::hypot(ds / s + d1 * c + 2 * xi * d1, lambda * d1));
            diameter = std::max(diameter, std::hypot(lambda * ds / s + lambda * d1 * c, lambda * d1));
        }
    return diameter;
}

// JGJ 7 5.3.3: the parts on neighbouring members must not touch, checked as the sum
// of the angles they take up against the angle between the members.
bool boltBallPartsClear(const std::vector<Vector3> &directions, const std::vector<BoltBallMember> &members,
                        double ballRadius, std::pair<size_t, size_t> *conflict = nullptr) {
    for (size_t i = 0; i < members.size(); ++i)
        for (size_t j = i + 1; j < members.size(); ++j) {
            const double theta = std::acos(std::clamp(directions[i].dot(directions[j]), -1., 1.));
            if (members[i].envelope(ballRadius) + members[j].envelope(ballRadius) > theta + 1e-9) {
                if (conflict)
                    *conflict = {i, j};
                return false;
            }
        }
    return true;
}

void appendBoltBall(gt::model::GeneralizedNode &joint, const Vector3 &center, double radius,
                    const std::vector<Vector3> &directions, const std::vector<BoltBallMember> &members, bool light) {
#ifdef GT_HAS_OPENCASCADE
    try {
        TopoDS_Shape ball = BRepPrimAPI_MakeSphere(toOccPoint(center), radius).Shape();
        std::vector<TopoDS_Shape> cutters;
        for (size_t i = 0; i < members.size(); ++i) {
            const double h = members[i].faceDistance(radius);
            gp_Ax2 axis(toOccPoint(center + directions[i] * h), toOccDir(directions[i]));
            cutters.push_back(
                BRepPrimAPI_MakeCylinder(axis, members[i].faceRadius() * 1.05, radius - h + 1e-3).Shape());
        }
        BRepAlgoAPI_Cut cut(ball, makeOccCompoundShape(cutters));
        if (cut.IsDone() && !cut.Shape().IsNull()) {
            const auto before = joint.meshFaces.size();
            appendPositivePart(joint, [&] {
                appendMeshFromOccShape(cut.Shape(), &joint, radius * (light ? .012 : .004), light ? .3 : .15);
            });
            if (joint.meshFaces.size() > before)
                return;
        }
    } catch (const Standard_Failure &) {
    } catch (...) {
    }
#endif
    jointSphere(joint, center, radius, 0, light ? 24 : 48);
}

bool jointBoltBall(gt::model::GeneralizedNode &joint, const Vector3 &source, std::vector<JointPortPlan> &ports,
                   const std::function<SectionVisualProfile(const ConnectionInfo &)> &profile,
                   const std::function<double(const ConnectionInfo &)> &memberArea,
                   const gt::model::RealJointOptions &o, QString *error) {
    std::vector<BoltBallMember> members(ports.size());
    std::vector<SectionVisualProfile> sections(ports.size());
    std::vector<Vector3> directions;
    for (size_t i = 0; i < ports.size(); ++i) {
        const auto &c = ports[i].connection;
        directions.push_back(c.direction);
        if (c.kind == ConnectionInfo::Kind::Cable) {
            *error = QStringLiteral("螺栓球节点只连接钢管杆件（杆或梁），不连接索。");
            return false;
        }
        sections[i] = profile(c);
        if (sections[i].shape != QStringLiteral("circular") || !(sections[i].outerDiameter > 0)) {
            *error = QStringLiteral("螺栓球节点只连接圆钢管，构件 %1 的截面不是圆管。").arg(c.id);
            return false;
        }
        double area = memberArea(c);
        if (!(area > 0)) {
            const double outer = sections[i].outerDiameter, inner = sections[i].innerDiameter;
            area = std::numbers::pi / 4 * (outer * outer - inner * inner);
        }
        if (const QString why = sizeBoltBallMember(area, sections[i], o, &members[i]); !why.isEmpty()) {
            *error = QStringLiteral("构件 %1：%2。").arg(c.id).arg(why);
            return false;
        }
    }
    for (size_t i = 0; i < ports.size(); ++i)
        for (size_t j = i + 1; j < ports.size(); ++j)
            if (directions[i].dot(directions[j]) > std::cos(5 * std::numbers::pi / 180)) {
                *error = QStringLiteral("构件 %1 与 %2 的夹角小于 5°，无法在螺栓球上布置。")
                             .arg(ports[i].connection.id)
                             .arg(ports[j].connection.id);
                return false;
            }
    // Smallest ball meeting the formulas and the parts clearance, in 10 mm steps.
    const double formula = boltBallFormulaDiameter(directions, members);
    double required = std::ceil(formula * 100 - 1e-6) / 100;
    while (!boltBallPartsClear(directions, members, required / 2) && required < 1.0)
        required += .01;
    std::pair<size_t, size_t> conflict;
    if (!boltBallPartsClear(directions, members, required / 2, &conflict)) {
        *error = QStringLiteral("构件 %1 与 %2 的夹角过小，球径 1 m 内锥头 / 封板仍会相碰。")
                     .arg(ports[conflict.first].connection.id)
                     .arg(ports[conflict.second].connection.id);
        return false;
    }
    double diameter = required;
    if (!o.boltBallAutoDiameter) {
        diameter = o.bodyDiameter;
        if (diameter < formula - 1e-9 || !boltBallPartsClear(directions, members, diameter / 2)) {
            *error = QStringLiteral("指定球径 %1 mm 小于规程要求，至少需要 %2 mm。")
                         .arg(diameter * 1e3, 0, 'f', 0)
                         .arg(required * 1e3, 0, 'f', 0);
            return false;
        }
    }
    const double radius = diameter / 2;
    const bool light = o.lightweightPreview;
    const int round = light ? 24 : 48;
    appendBoltBall(joint, source, radius, directions, members, light);
    for (size_t i = 0; i < ports.size(); ++i) {
        const auto &m = members[i];
        const Vector3 a = directions[i];
        const double face = m.faceDistance(radius), end = face + m.sleeveLength;
        const double corner = m.sleeveCorner / 2, chamfer = std::min(m.sleeveLength * .08, corner * .12);
        jointRevolve(joint, source + a * face, a,
                     {{0, corner * .93}, {chamfer, corner}, {m.sleeveLength - chamfer, corner},
                      {m.sleeveLength, corner * .93}},
                     6);
        if (m.cone)
            jointRevolve(joint, source + a * end, a,
                         {{0, m.baseRadius},
                          {m.plateThickness, m.baseRadius},
                          {m.plateThickness + m.coneLength, m.tubeDiameter / 2}},
                         round);
        else
            jointCylinder(joint, source + a * end, source + a * (end + m.plateThickness),
                          std::max(m.tubeDiameter, m.sleeveCorner), 0, round);
        const double start = m.tubeStart(radius), outlet = start + o.connectionLength;
        const Vector3 tubeEnd = source + a * outlet;
        appendPositivePart(joint, [&] { appendSectionStubMesh(&joint, source + a * start, tubeEnd, sections[i]); });
        auto &p = ports[i];
        p.point = p.outlet = p.hinge = tubeEnd;
        p.normal = fallbackNormalForDirection(a, {o.localAxis.normalized()});
        p.radius = m.tubeDiameter / 2;
        p.dimensions = {{"ballDiameter", diameter},
                        {"boltSize", m.bolt},
                        {"boltName", boltBallBoltName(m.bolt)},
                        {"boltGrade", m.bolt <= 36 ? "10.9" : "9.8"},
                        {"boltCapacity", m.capacity},
                        {"designForce", m.designForce},
                        {"sleeveAcrossFlats", m.sleeveFlats},
                        {"sleeveLength", m.sleeveLength},
                        {"screwSize", m.screw},
                        {"endType", m.cone ? "cone" : "sealing_plate"},
                        {"endPlateThickness", m.plateThickness},
                        {"coneLength", m.coneLength},
                        {"tubeDiameter", m.tubeDiameter}};
    }
    joint.realJoint.insert("boltBall", QJsonObject{{"ballDiameter", diameter},
                                                   {"requiredDiameter", required},
                                                   {"formulaDiameter", formula},
                                                   {"ballMaterial", QStringLiteral("45号钢")}});
    return !joint.meshFaces.empty();
}

bool generateJointGeometry(gt::model::GeneralizedNode &joint, const Vector3 &source, std::vector<JointPortPlan> &ports,
                           const std::vector<gt::model::Element> &elements,
                           const std::vector<gt::model::BeamElement> &beams, const gt::model::RealJointOptions &o,
                           QString *error) {
    const QString type = o.jointType;
    const Vector3 axis = o.localAxis.normalized();
    const double radius = o.bodyDiameter / 2;
    const int round = o.lightweightPreview ? 20 : 32, lugSegments = o.lightweightPreview ? 24 : 48;
    auto lineFor = [&](int id) -> const gt::model::Element * {
        for (const auto &e : elements)
            if (e.id == id)
                return &e;
        return nullptr;
    };
    auto profile = [&](const ConnectionInfo &c) {
        if (c.kind == ConnectionInfo::Kind::Beam)
            for (const auto &b : beams)
                if (b.id == c.id)
                    return sectionVisualProfile(b.sectionLibraryKind, b.sectionParameters, b.area, c.direction,
                                                b.localYHint, o);
        if (const auto *e = lineFor(c.id))
            return sectionVisualProfile(e->sectionLibraryKind, e->sectionParameters, e->area, c.direction, axis, o);
        return sectionVisualProfile({}, {}, o.beamArea, c.direction, axis, o);
    };
    if (type == "orthogonal_cable_clamp" || type == "angled_cable_clamp") {
        std::vector<ConnectionInfo> connections;
        for (const auto &p : ports)
            connections.push_back(p.connection);
        CableClampLayout layout;
        QString why;
        if (!buildCableClampLayout(connections, elements, o, &layout, &why)) {
            *error = why;
            return false;
        }
        if (std::any_of(ports.begin(), ports.end(),
                        [](const auto &p) { return p.connection.kind != ConnectionInfo::Kind::Cable; })) {
            *error = QStringLiteral("索夹只能连接索。");
            return false;
        }
        const auto geometry = cableClampGeometry(layout, o);
        for (const auto *layer : {&layout.upper, &layout.lower}) {
            const double level = (layer == &layout.upper ? 1 : -1) * geometry.thickness / 2;
            for (int index : layer->connectionIndices) {
                auto &p = ports[index];
                const double sign = p.connection.direction.dot(layer->axis) > 0 ? 1 : -1;
                p.point = source + layer->axis * (sign * geometry.footprint / 2) + layout.normal * level;
                p.normal = layout.normal;
                p.radius = layer->diameter / 2;
                p.dimensions = {{"clampLength", geometry.footprint},
                                {"clampThickness", geometry.thickness + 2 * geometry.cover},
                                {"cableDiameter", layer->diameter}};
            }
        }
        appendCableClampMesh(&joint, source, layout, o);
        return true;
    }
    if (type == "bolt_ball")
        return jointBoltBall(
            joint, source, ports, profile,
            [&](const ConnectionInfo &c) {
                if (c.kind == ConnectionInfo::Kind::Beam)
                    for (const auto &b : beams)
                        if (b.id == c.id)
                            return b.area;
                const auto *e = lineFor(c.id);
                return e ? e->area : 0.;
            },
            o, error);
    if (type == "cable_saddle") {
        if (ports.size() != 2 || ports[0].connection.kind != ConnectionInfo::Kind::Cable ||
            ports[1].connection.kind != ConnectionInfo::Kind::Cable ||
            ports[0].connection.id != ports[1].connection.id ||
            ports[0].connection.endpointIndex != ports[1].connection.endpointIndex || o.cableConnection == "fixed") {
            *error = QStringLiteral("索鞍需要一根连续索的中间节点，并选择滑动或摩擦连接。");
            return false;
        }
        if (ports[0].side > 0)
            std::swap(ports[0], ports[1]);
        Vector3 u = ports[0].connection.direction, v = ports[1].connection.direction;
        const double angle = std::acos(std::clamp(u.dot(v), -1., 1.));
        if (angle < 10 * std::numbers::pi / 180 || angle > 175 * std::numbers::pi / 180) {
            *error = QStringLiteral("索鞍两侧索夹角应在 10°–175° 之间。");
            return false;
        }
        const Vector3 normal = normalizedOrZero(u.cross(v)), middle = normalizedOrZero(u + v);
        const Vector3 center = source + middle * (o.saddleRadius / std::sin(angle / 2));
        const Vector3 entry = source + u * (o.saddleRadius / std::tan(angle / 2));
        const Vector3 a = normalizedOrZero(entry - center), b = normal.cross(a);
        const double sweep = -(std::numbers::pi - angle);
        const double cableDiameter = cableDiameterFromElement(*lineFor(ports[0].connection.id), o);
        for (int i = 0; i <= o.saddleSegments; ++i) {
            double t = sweep * i / o.saddleSegments;
            ports[0].path.push_back(center + (a * std::cos(t) + b * std::sin(t)) * o.saddleRadius);
        }
        ports[0].point = ports[0].path.front();
        ports[1].point = ports[0].path.back();
        ports[0].normal = ports[1].normal = normal;
        jointSaddle(joint, center, normal, middle, cableDiameter, o);
        return true;
    }
    if (type == "spherical_hub")
        jointSphere(joint, source, radius, o.bodyWallThickness, o.lightweightPreview ? 24 : 48);
    Vector3 plateAxis = axis; // base and flange plates: faces the members
    const double flangeGap = type == "flange" ? o.flangeGap : 0;
    if (type == "anchor_base" || type == "flange") {
        if (type == "flange") {
            if (ports.size() > 2 || ports.empty() ||
                (ports.size() == 2 && ports[0].connection.direction.dot(ports[1].connection.direction) > -.98)) {
                *error = QStringLiteral("法兰连接需要一根构件端部，或两根方向相反的共线构件。");
                return false;
            }
            plateAxis = ports[0].connection.direction;
        } else {
            Vector3 mean = Vector3::Zero();
            for (const auto &p : ports)
                mean += p.connection.direction;
            if (mean.dot(axis) < 0)
                plateAxis = -axis;
        }
        const Vector3 z = plateAxis, x = fallbackNormalForDirection(z, {}), y = z.cross(x);
        const double seat = flangeGap / 2 + o.plateThickness;
        for (double s : (type == "flange" ? std::vector<double>{-1, 1} : std::vector<double>{-1}))
            jointBoltPlate(joint, source + z * (s * (flangeGap / 2 + o.plateThickness / 2)), z, o);
        for (int i = 0; i < o.boltCount; ++i) {
            const double t = 2 * std::numbers::pi * i / o.boltCount;
            const Vector3 c = source + (x * std::cos(t) + y * std::sin(t)) * o.boltCircleDiameter / 2;
            if (type == "flange")
                jointThroughBolt(joint, c, z, seat, seat, o.boltDiameter, o.lightweightPreview ? 12 : 16);
            else
                jointAnchorBolt(joint, c, z, o.plateThickness, o.boltDiameter, o.lightweightPreview ? 12 : 16);
        }
    }
    std::vector<SupportStubGeometry> supports;
    if (type == "ear_plate")
        for (size_t i = 0; i < ports.size(); ++i)
            if (ports[i].connection.kind != ConnectionInfo::Kind::Cable) {
                SupportStubGeometry stub;
                stub.connectionIndex = int(i);
                stub.direction = ports[i].connection.direction;
                stub.profile = profile(ports[i].connection);
                supports.push_back(stub);
            }
    // A member continuing straight through the node carries the plates at the node
    // itself, so nothing is offset along it and both stubs stay the same length.
    for (auto &a : supports)
        for (const auto &b : supports)
            if (a.direction.dot(b.direction) < -.995)
                a.throughPartner = b.connectionIndex;
    std::vector<double> stubLengths(ports.size(), o.stubLength);
    std::vector<EarPlatePlacement> placements(ports.size());
    std::vector<EarPlateDimensions> dimensions(ports.size());
    std::vector<std::vector<Vector3>> feet(ports.size());
    std::vector<Vector3> directions;
    for (const auto &p : ports)
        directions.push_back(p.connection.direction);
    for (size_t i = 0; i < ports.size(); ++i) {
        auto &p = ports[i];
        const Vector3 d = p.connection.direction;
        if (type == "gusset_plate" && std::abs(d.dot(axis)) > .035) {
            *error = QStringLiteral("节点板的构件应位于板面内；请调整板面法向或使用星形节点。");
            return false;
        }
        if (p.connection.kind == ConnectionInfo::Kind::Cable || type == "fork_pin") {
            dimensions[i] = p.connection.kind == ConnectionInfo::Kind::Cable
                                ? earPlateDimensionsForCable(*lineFor(p.connection.id), o)
                                : defaultEarPlateDimensions(o);
            auto &dim = dimensions[i];
            if (dim.width < dim.holeDiameter + 2 * o.minimumClearance) {
                *error = QStringLiteral("耳板宽度不足以容纳孔径和边缘净距。");
                return false;
            }
            const auto head = cableHeadDimensionsForEarPlate(dim, o);
            if (2 * head.pinRadius + o.minimumClearance > dim.holeDiameter) {
                const QString fix = p.connection.kind == ConnectionInfo::Kind::Cable
                                        ? QStringLiteral("请减小“销轴直径 / 索径”或增大“索端孔径 / 索径”")
                                        : QStringLiteral("请增大“杆端销孔直径”");
                *error = QStringLiteral("销轴直径 %1 mm 加最小装配净距 %2 mm 超过孔径 %3 mm；%4。")
                             .arg(2e3 * head.pinRadius, 0, 'f', 1)
                             .arg(1e3 * o.minimumClearance, 0, 'f', 1)
                             .arg(1e3 * dim.holeDiameter, 0, 'f', 1)
                             .arg(fix);
                return false;
            }
            Vector3 normal = normalizedOrZero(axis - d * d.dot(axis));
            if (type == "anchor_base")
                normal = normalizedOrZero(plateAxis.cross(d)); // the lug stands up from the plate
            if (normal.isZero(kEpsilon))
                normal = fallbackNormalForDirection(d, directions);
            if (type == "gusset_plate")
                normal = axis;
            if (type == "fork_pin" && p.connection.kind != ConnectionInfo::Kind::Cable) {
                placements[i].direction = d;
                placements[i].normal = normal;
                placements[i].rootPoint = source;
                placements[i].holePoint = source + d * o.connectionLength;
            } else if (type == "ear_plate" || type == "fork_pin") {
                placements[i] = earPlatePlacement(source, d, normal, supports, dim);
                if (supports.empty()) {
                    placements[i].rootPoint = source;
                    placements[i].holePoint = source + d * dim.holeCenterDistance;
                }
                const int support = placements[i].supportConnectionIndex;
                if (support >= 0) {
                    stubLengths[support] = std::max(stubLengths[support], placements[i].requiredSupportLength);
                    for (const auto &s : supports)
                        if (s.connectionIndex == support && s.throughPartner >= 0)
                            stubLengths[s.throughPartner] =
                                std::max(stubLengths[s.throughPartner], placements[i].requiredSupportLength);
                }
            } else {
                auto &placement = placements[i];
                placement.direction = d;
                placement.normal = normal;
                double rootRadius = radius * .85;
                if (type == "star_plate")
                    rootRadius = radius * .3;
                else if (type == "anchor_base")
                    rootRadius = 0;
                else if (type == "flange")
                    rootRadius = flangeGap / 2 + o.plateThickness;
                else if (type == "spherical_hub")
                    rootRadius = std::sqrt(std::max(radius * radius - dim.width * dim.width / 4, 0.)) * .96;
                placement.rootPoint = source + d * rootRadius;
                placement.holePoint = source + d * (radius + o.connectionLength);
                if (type == "anchor_base") {
                    const double lift = dim.width * .55 - (placement.holePoint - source).dot(plateAxis);
                    if (lift > 0)
                        placement.holePoint += plateAxis * lift;
                    Vector3 along = normalizedOrZero(d - plateAxis * plateAxis.dot(d));
                    if (along.isZero(kEpsilon))
                        along = normalizedOrZero(normal.cross(plateAxis));
                    const double offset = (placement.holePoint - source).dot(along), edge = radius * .92;
                    const Vector3 embedded = source - plateAxis * (o.plateThickness / 4);
                    const double back = ports.size() > 1 && offset > dim.width * .3 ? 0. : dim.width * .6;
                    feet[i] = {embedded + along * std::clamp(std::min(0., offset) - back, -edge, edge),
                               embedded + along * std::clamp(std::max(0., offset) + dim.width * .6, -edge, edge)};
                }
            }
            if (p.connection.kind == ConnectionInfo::Kind::Cable) {
                // The hole sits off the node, so the head lines up with the cable as it really runs.
                const Vector3 aim = normalizedOrZero(p.connection.farPoint - placements[i].holePoint);
                const Vector3 aimedNormal = normalizedOrZero(placements[i].normal - aim * aim.dot(placements[i].normal));
                if (aim.dot(d) > .5 && !aimedNormal.isZero(kEpsilon)) {
                    placements[i].direction = aim;
                    placements[i].normal = aimedNormal;
                }
            }
            p.point = p.outlet = p.hinge = placements[i].holePoint;
            p.normal = placements[i].normal;
            p.radius = dim.width / 2;
            const ForkGeometry fork = forkGeometry(dim, o);
            p.dimensions = {{"plateWidth", dim.width},
                            {"plateThickness", dim.thickness},
                            {"holeDiameter", dim.holeDiameter},
                            {"pinDiameter", head.pinRadius * 2},
                            {"pinLength", fork.pinLength},
                            {"socketDiameter", head.socketRadius * 2},
                            {"socketLength", head.socketLength}};
        }
    }
    // Gusset and star members stop short of each other; the plates carry them to the node.
    const bool plated = type == "gusset_plate" || type == "star_plate";
    const double hubRadius = o.bodyDiameter * .225;
    std::vector<double> setback(ports.size(), 0.), halfWidth(ports.size(), 0.);
    std::array<int, 2> chord = {-1, -1};
    auto isMember = [&](size_t i) { return ports[i].connection.kind != ConnectionInfo::Kind::Cable; };
    if (plated) {
        for (size_t i = 0; i < ports.size(); ++i) {
            const Vector3 d = ports[i].connection.direction;
            if (!isMember(i))
                halfWidth[i] = dimensions[i].width / 2;
            else if (type == "gusset_plate")
                halfWidth[i] = sectionHalfExtent(profile(ports[i].connection), d, axis.cross(d).normalized());
            else
                halfWidth[i] = sectionLargestSize(profile(ports[i].connection)) / 2;
        }
        if (type == "gusset_plate") {
            double widest = 0;
            for (size_t i = 0; i < ports.size(); ++i)
                for (size_t j = i + 1; j < ports.size(); ++j)
                    if (isMember(i) && isMember(j) &&
                        ports[i].connection.direction.dot(ports[j].connection.direction) < -.98 &&
                        halfWidth[i] + halfWidth[j] > widest) {
                        widest = halfWidth[i] + halfWidth[j];
                        chord = {int(i), int(j)};
                    }
        }
        const double clearance = std::max(2 * o.plateThickness, .02);
        for (size_t i = 0; i < ports.size(); ++i) {
            if (!isMember(i) || int(i) == chord[0] || int(i) == chord[1])
                continue;
            double distance = type == "star_plate" ? hubRadius + clearance / 2 : 0;
            for (size_t j = 0; j < ports.size(); ++j) {
                const double cosine =
                    std::clamp(ports[i].connection.direction.dot(ports[j].connection.direction), -1., 1.);
                const double sine = std::sqrt(1 - cosine * cosine);
                if (j != i && sine > .05)
                    distance = std::max(distance, (halfWidth[j] + halfWidth[i] * cosine) / sine + clearance);
            }
            setback[i] = distance;
        }
    }
    std::vector<int> through(ports.size(), -1);
    for (const auto &s : supports)
        through[s.connectionIndex] = s.throughPartner;
    if (chord[0] >= 0) {
        through[chord[0]] = chord[1];
        through[chord[1]] = chord[0];
    }
    auto sameOutline = [&](size_t i, size_t j) {
        const auto a = profile(ports[i].connection), b = profile(ports[j].connection);
        return a.shape == b.shape && a.shape != QStringLiteral("plates") &&
               std::abs(sectionLargestSize(a) - sectionLargestSize(b)) < 1e-9 &&
               std::abs(sectionSmallestSize(a) - sectionSmallestSize(b)) < 1e-9 &&
               sectionIsHollow(a) == sectionIsHollow(b);
    };
    std::vector<double> plateReach(ports.size(), 0.);
    double hubHeight = std::max(4 * o.plateThickness, o.bodyDiameter * .25);
    for (size_t i = 0; i < ports.size(); ++i) {
        auto &p = ports[i];
        const auto &c = p.connection;
        const bool hinged = c.kind == ConnectionInfo::Kind::Beam && o.beamConnection != "rigid";
        if (c.kind == ConnectionInfo::Kind::Cable || type == "fork_pin") {
            const auto &d = dimensions[i];
            const auto &a = placements[i];
            jointEar(joint, a.rootPoint, a.holePoint, a.direction, a.normal, d.width, d.thickness, d.holeDiameter,
                     lugSegments, feet[i]);
            auto &forkBody = hinged ? p.connectorMesh : joint;
            jointFork(forkBody, a.holePoint, a.direction, a.normal, d, o);
            if (c.kind != ConnectionInfo::Kind::Cable)
                p.point = a.holePoint +
                          a.direction * jointForkAdapter(forkBody, a.holePoint, a.direction, profile(c), d, o, round);
            plateReach[i] = (a.rootPoint - source).norm() + d.width * .3;
            hubHeight = std::max(hubHeight, d.thickness * 1.3);
        } else {
            const auto section = profile(c);
            double start = 0, length = radius + o.connectionLength;
            if (type == "ear_plate")
                length = stubLengths[i];
            else if (type == "flange") {
                start = flangeGap / 2 + o.plateThickness / 2;
                length = o.plateThickness + flangeGap / 2 + o.connectionLength;
            } else if (type == "spherical_hub") {
                const double half = sectionLargestSize(section) / 2;
                start = std::sqrt(std::max(radius * radius - half * half, 0.)) * .9;
            } else if (plated && setback[i] > 0) {
                const double headLength =
                    jointTubeEnd(joint, source + c.direction * setback[i], c.direction, section, o.plateThickness, round);
                start = setback[i] + headLength;
                length = std::max(length, start + o.connectionLength * .6);
                plateReach[i] = setback[i] + std::max(headLength * .55, o.plateThickness);
            }
            if (plated && plateReach[i] <= 0)
                plateReach[i] = std::max(radius, setback[i]);
            const Vector3 stubEnd = source + c.direction * length;
            p.point = p.outlet = p.hinge = stubEnd;
            p.normal = fallbackNormalForDirection(c.direction, {axis});
            p.radius = sectionLargestSize(section) / 2;
            const int partner = through[i];
            const bool joined = partner >= 0 && sameOutline(i, size_t(partner));
            if (joined)
                start = -length;
            if (!joined || int(i) < partner)
                appendPositivePart(joint, [&] {
                    appendSectionStubMesh(&joint, source + c.direction * start, stubEnd, section);
                });
            if (type == "ear_plate" && ports.size() > 1 && supports.size() == 1) {
                const double cap = std::max(o.plateThickness, sectionSmallestSize(section) * .06);
                jointSectionPlate(joint, source - c.direction * cap, c.direction, section, cap);
            }
            if (type == "anchor_base" || type == "flange")
                if (std::abs(c.direction.dot(plateAxis)) > .9)
                    jointRibs(joint, source + c.direction * (flangeGap / 2 + (type == "flange" ? o.plateThickness : 0)),
                              c.direction, section, o, (length - start) * .8);
            if (hinged)
                jointBeamHinge(p, joint, stubEnd, section, o);
        }
    }
    if (type == "gusset_plate") {
        const Vector3 u = fallbackNormalForDirection(axis, {}), v = axis.cross(u);
        std::vector<Point2> outline;
        for (size_t i = 0; i < ports.size(); ++i) {
            const Vector3 d = ports[i].connection.direction, side = axis.cross(d).normalized();
            // Inside a through member the plate stays hidden; at a branch it runs into the member end.
            const double half = halfWidth[i] * (int(i) == chord[0] || int(i) == chord[1] ? .94 : .8);
            for (double s : {-1., 1.})
                for (double reach : {0., plateReach[i]}) {
                    const Vector3 corner = d * reach + side * (s * half);
                    outline.push_back({corner.dot(u), corner.dot(v)});
                }
        }
        jointPolygonPlate(joint, source, u, v, axis, o.plateThickness, convexHull(std::move(outline)));
    }
    if (type == "star_plate") {
        jointCylinder(joint, source - axis * hubHeight / 2, source + axis * hubHeight / 2, hubRadius * 2, 0, round * 2);
        for (size_t i = 0; i < ports.size(); ++i) {
            if (!isMember(i))
                continue;
            const Vector3 d = ports[i].connection.direction;
            Vector3 n = normalizedOrZero(axis.cross(d));
            if (n.isZero(kEpsilon))
                n = fallbackNormalForDirection(d, directions);
            const double root = std::min(hubHeight / 2, halfWidth[i] * 1.5), tip = halfWidth[i] * .7;
            jointPolygonPlate(joint, source, d, n.cross(d), n, o.plateThickness,
                              {{hubRadius * .4, root}, {hubRadius * .4, -root}, {plateReach[i], -tip}, {plateReach[i], tip}});
        }
    }
    if ((type == "ear_plate" && supports.empty()) || type == "fork_pin")
        if (ports.size() > 1)
            jointLugHub(joint, source, axis, placements, dimensions);
    // Outlets must not occupy the same space. Internal plate/stub intersections
    // are intentional; this checks assembly clearance between independent ends.
    // A lug welded to a stub, or the far half of a through member, is not independent
    // of it, however wide the section is.
    auto carriedBy = [&](size_t lug, size_t member) {
        const int support = placements[lug].supportConnectionIndex;
        return support >= 0 && (support == int(member) || through[size_t(support)] == int(member));
    };
    for (size_t i = 0; i < ports.size(); ++i)
        for (size_t j = i + 1; j < ports.size(); ++j)
            if (through[i] != int(j) && !carriedBy(i, j) && !carriedBy(j, i) &&
                (ports[i].outlet - ports[j].outlet).norm() < ports[i].radius + ports[j].radius + o.minimumClearance) {
                *error = QStringLiteral("连接出口 %1 与 %2 的间距不足，请增大节点尺寸或调整构件方向。")
                             .arg(i + 1)
                             .arg(j + 1);
                return false;
            }
    return !joint.meshFaces.empty();
}

QJsonArray toJson(const std::vector<int>& ids) {
    QJsonArray array;
    for (int id : ids) {
        array.push_back(id);
    }
    return array;
}

} // namespace

namespace gt::model {

QJsonArray idsToJsonArray(const std::vector<int>& ids) {
    return toJson(ids);
}

QJsonArray warningsToJsonArray(const QStringList& warnings) {
    QJsonArray array;
    for (const QString& warning : warnings) {
        array.push_back(warning);
    }
    return array;
}

QStringList realJointTypes() {
    return {"ear_plate",
            "orthogonal_cable_clamp",
            "angled_cable_clamp",
            "fork_pin",
            "spherical_hub",
            "bolt_ball",
            "gusset_plate",
            "star_plate",
            "anchor_base",
            "flange",
            "cable_saddle"};
}
QString realJointTypeName(const QString &type) {
    const QStringList names = {QStringLiteral("耳板式"),       QStringLiteral("正交索夹"),
                               QStringLiteral("斜交索夹"),     QStringLiteral("叉耳销轴"),
                               QStringLiteral("球形多向节点"), QStringLiteral("螺栓球节点"),
                               QStringLiteral("节点板"),
                               QStringLiteral("星形节点"),     QStringLiteral("锚固底板"),
                               QStringLiteral("法兰连接"),     QStringLiteral("索鞍 / 导索轮")};
    const int index = realJointTypes().indexOf(type);
    return index < 0 ? type : names[index];
}
bool isEditableRealJoint(const GeneralizedNode &node) {
    return node.kind.compare("Real Joint", Qt::CaseInsensitive) == 0 && !node.subnodes.empty() &&
           node.realJoint.value("parentNodeId").toInt() == 0;
}

QJsonObject realJointOptionsToJson(const RealJointOptions &o) {
    QJsonObject json;
#define RJ_OPTION(name) json.insert(QStringLiteral(#name), o.name)
    RJ_OPTION(jointType);
    RJ_OPTION(stubLength);
    RJ_OPTION(earPlateLength);
    RJ_OPTION(earPlateWidth);
    RJ_OPTION(earPlateThickness);
    RJ_OPTION(holeDiameter);
    RJ_OPTION(useFixedEarPlateDimensions);
    RJ_OPTION(earPlateWidthDiameterRatio);
    RJ_OPTION(earPlateThicknessDiameterRatio);
    RJ_OPTION(holeClearanceDiameterRatio);
    RJ_OPTION(holeDiameterRatio);
    RJ_OPTION(cableHeadPinDiameterRatio);
    RJ_OPTION(cableHeadPinLengthThicknessRatio);
    RJ_OPTION(cableHeadSocketDiameterRatio);
    RJ_OPTION(cableHeadSocketLengthDiameterRatio);
    RJ_OPTION(clampClearanceDiameterRatio);
    RJ_OPTION(clampLengthDiameterRatio);
    RJ_OPTION(clampWidthDiameterRatio);
    RJ_OPTION(clampThicknessDiameterRatio);
    RJ_OPTION(clampSwapLayers);
    RJ_OPTION(cableConnection);
    RJ_OPTION(beamConnection);
    RJ_OPTION(bodyDiameter);
    RJ_OPTION(bodyWallThickness);
    RJ_OPTION(plateThickness);
    RJ_OPTION(connectionLength);
    RJ_OPTION(forkClearance);
    RJ_OPTION(minimumClearance);
    RJ_OPTION(boltCount);
    RJ_OPTION(boltDiameter);
    RJ_OPTION(boltCircleDiameter);
    RJ_OPTION(flangeGap);
    RJ_OPTION(supportMode);
    RJ_OPTION(saddleRadius);
    RJ_OPTION(saddleSegments);
    RJ_OPTION(beamElasticModulus);
    RJ_OPTION(beamArea);
    RJ_OPTION(beamInertiaY);
    RJ_OPTION(beamInertiaZ);
    RJ_OPTION(beamTorsionConstant);
    RJ_OPTION(beamDensity);
    RJ_OPTION(beamPoissonRatio);
    RJ_OPTION(boltBallAutoDiameter);
    RJ_OPTION(boltBallMemberStrength);
    RJ_OPTION(boltBallForceRatio);
#undef RJ_OPTION
    json.insert("localAxis", QJsonArray{o.localAxis.x(), o.localAxis.y(), o.localAxis.z()});
    return json;
}
RealJointOptions realJointOptionsFromJson(const QJsonObject &json) {
    RealJointOptions o;
#define RJ_DOUBLE(name) o.name = json.value(QStringLiteral(#name)).toDouble(o.name)
#define RJ_STRING(name) o.name = json.value(QStringLiteral(#name)).toString(o.name).trimmed().toLower()
    RJ_STRING(jointType);
    RJ_STRING(cableConnection);
    RJ_STRING(beamConnection);
    RJ_STRING(supportMode);
    RJ_DOUBLE(stubLength);
    RJ_DOUBLE(earPlateLength);
    RJ_DOUBLE(earPlateWidth);
    RJ_DOUBLE(earPlateThickness);
    RJ_DOUBLE(holeDiameter);
    RJ_DOUBLE(earPlateWidthDiameterRatio);
    RJ_DOUBLE(earPlateThicknessDiameterRatio);
    RJ_DOUBLE(holeClearanceDiameterRatio);
    RJ_DOUBLE(holeDiameterRatio);
    RJ_DOUBLE(cableHeadPinDiameterRatio);
    RJ_DOUBLE(cableHeadPinLengthThicknessRatio);
    RJ_DOUBLE(cableHeadSocketDiameterRatio);
    RJ_DOUBLE(cableHeadSocketLengthDiameterRatio);
    RJ_DOUBLE(clampClearanceDiameterRatio);
    RJ_DOUBLE(clampLengthDiameterRatio);
    RJ_DOUBLE(clampWidthDiameterRatio);
    RJ_DOUBLE(clampThicknessDiameterRatio);
    RJ_DOUBLE(bodyDiameter);
    RJ_DOUBLE(bodyWallThickness);
    RJ_DOUBLE(plateThickness);
    RJ_DOUBLE(connectionLength);
    RJ_DOUBLE(forkClearance);
    RJ_DOUBLE(minimumClearance);
    RJ_DOUBLE(boltDiameter);
    RJ_DOUBLE(boltCircleDiameter);
    RJ_DOUBLE(flangeGap);
    RJ_DOUBLE(saddleRadius);
    RJ_DOUBLE(beamElasticModulus);
    RJ_DOUBLE(beamArea);
    RJ_DOUBLE(beamInertiaY);
    RJ_DOUBLE(beamInertiaZ);
    RJ_DOUBLE(beamTorsionConstant);
    RJ_DOUBLE(beamDensity);
    RJ_DOUBLE(beamPoissonRatio);
    RJ_DOUBLE(boltBallMemberStrength);
    RJ_DOUBLE(boltBallForceRatio);
#undef RJ_DOUBLE
#undef RJ_STRING
    o.useFixedEarPlateDimensions = json.value("useFixedEarPlateDimensions").toBool(o.useFixedEarPlateDimensions);
    o.clampSwapLayers = json.value("clampSwapLayers").toBool(o.clampSwapLayers);
    o.boltBallAutoDiameter = json.value("boltBallAutoDiameter").toBool(o.boltBallAutoDiameter);
    o.boltCount = json.value("boltCount").toInt(o.boltCount);
    o.saddleSegments = json.value("saddleSegments").toInt(o.saddleSegments);
    const auto axis = json.value("localAxis").toArray();
    if (axis.size() == 3)
        o.localAxis = Vector3(axis[0].toDouble(), axis[1].toDouble(), axis[2].toDouble());
    return o;
}

RealJointBuildResult createBasicRealJoints(GuiModel *model, const std::vector<int> &nodeIds,
                                           const std::vector<int> &subnodeIds, const RealJointOptions &options) {
    RealJointBuildResult result;
    auto fail = [&](const QString &message) {
        RealJointBuildResult failure;
        failure.message = message;
        return failure;
    };
    if (!model)
        return fail(QStringLiteral("模型为空。"));
    RealJointOptions o = options;
    o.jointType = o.jointType.trimmed().toLower();
    if (o.jointType.isEmpty())
        o.jointType = "ear_plate";
    if (const auto error = validateJointOptions(o); !error.isEmpty())
        return fail(error);
    if (o.jointType == "bolt_ball")
        o.beamConnection = "rigid"; // members end in the ball; no separate hinge connectors

    // Work on a complete transaction. No mutation is committed until every selected
    // joint, external span and reference has passed validation.
    auto nodes = model->generalizedNodes();
    auto elements = model->elements();
    auto beams = model->beamElements();
    auto loads = model->loads();
    auto lineLoads = model->lineLoads();
    auto surfaceLoads = model->surfaceLoads();
    auto constraints = model->constraints();
    auto supers = model->superElements();
    auto groups = model->elementGroups();
    auto nodeGroups = model->nodeGroups();
    auto temperatureLoads = model->temperatureLoads();
    auto inflationLoads = model->inflationLoads();
    auto loadGroups = model->loadGroups();
    std::map<int, size_t> nodeIndex;
    std::unordered_map<int, Vector3> coords;
    for (size_t i = 0; i < nodes.size(); ++i) {
        nodeIndex[nodes[i].id] = i;
        for (const auto &s : nodes[i].subnodes)
            coords[s.id] = s.preciseLocalCoord;
    }
    std::set<int> targets;
    auto target = [&](int id) {
        auto it = nodeIndex.find(id);
        if (it == nodeIndex.end())
            return;
        const auto &n = nodes[it->second];
        int parent = n.realJoint.value("parentNodeId").toInt();
        targets.insert(parent > 0 ? parent : id);
    };
    for (int id : nodeIds)
        target(id);
    for (int id : subnodeIds)
        target(model->ownerNodeIdForSubnode(id));
    if (targets.empty())
        return fail(QStringLiteral("请选择普通节点或已有真实节点。"));
    std::map<int, int> centerByOwner;
    std::unordered_map<int, int> collapse;
    std::set<int> retiredOwners, managedConstraints;
    for (int id : targets) {
        if (!nodeIndex.contains(id))
            return fail(QStringLiteral("真实节点的主节点不存在。"));
        const auto &n = nodes[nodeIndex.at(id)];
        if (!(isSingleNodeKind(n.kind) && n.subnodes.size() == 1) && !isEditableRealJoint(n))
            return fail(QStringLiteral("节点 %1 不是普通节点或可编辑的真实节点。").arg(id));
        if (n.realJoint.value("version").toInt(1) > 1)
            return fail(QStringLiteral("节点 %1 来自更新版本，无法重建。").arg(id));
        int center = n.subnodes.front().id;
        for (const auto &s : n.subnodes)
            if (s.name == "C")
                center = s.id;
        centerByOwner[id] = center;
        for (const auto &s : n.subnodes)
            collapse[s.id] = center;
        for (const auto &value : n.realJoint.value("constraintIds").toArray())
            managedConstraints.insert(value.toInt());
        for (const auto &child : nodes)
            if (child.realJoint.value("parentNodeId").toInt() == id) {
                retiredOwners.insert(child.id);
                for (const auto &s : child.subnodes)
                    collapse[s.id] = center;
            }
    }
    std::map<int, Constraint> oldManagedConstraints;
    for (const auto &c : constraints)
        if (managedConstraints.contains(c.id))
            oldManagedConstraints.emplace(c.id, c);
    std::erase_if(constraints, [&](const Constraint &c) { return managedConstraints.contains(c.id); });
    auto key = [](bool beam, int id, int index, int side) {
        return QStringLiteral("%1:%2:%3:%4").arg(beam ? 1 : 0).arg(id).arg(index).arg(side);
    };
    QHash<QString, int> reuse, attachment;
    std::map<int, double> oldLength, oldStrain;
    std::map<int, std::map<int, double>> oldWrapAngles;
    for (auto &e : elements)
        if (isLineElement(e)) {
            oldLength[e.id] = model->lineElementLengthPrecise(e);
            oldStrain[e.id] = initialStrainFromRestLength(oldLength[e.id], e.restLength);
            for (size_t i = 1; i + 1 < e.subnodeIds.size(); ++i)
                oldWrapAngles[e.id][e.subnodeIds[i]] =
                    i - 1 < e.frictionWrapAngles.size() ? e.frictionWrapAngles[i - 1] : 0;
            std::vector<int> canonical;
            for (size_t i = 0; i < e.subnodeIds.size();) {
                int original = e.subnodeIds[i], center = collapse.contains(original) ? collapse.at(original) : original;
                size_t end = i + 1;
                if (collapse.contains(original))
                    while (end < e.subnodeIds.size() && collapse.contains(e.subnodeIds[end]) &&
                           collapse.at(e.subnodeIds[end]) == center)
                        ++end;
                int index = int(canonical.size());
                canonical.push_back(center);
                if (original != center)
                    reuse[key(false, e.id, index, -1)] = original;
                if (e.subnodeIds[end - 1] != center)
                    reuse[key(false, e.id, index, 1)] = e.subnodeIds[end - 1];
                i = end;
            }
            e.subnodeIds = canonical;
        }
    for (auto &b : beams) {
        if (collapse.contains(b.startSubnodeId)) {
            reuse[key(true, b.id, 0, 1)] = b.startSubnodeId;
            b.startSubnodeId = collapse.at(b.startSubnodeId);
        }
        if (collapse.contains(b.endSubnodeId)) {
            reuse[key(true, b.id, 1, -1)] = b.endSubnodeId;
            b.endSubnodeId = collapse.at(b.endSubnodeId);
        }
    }
    int nextNode = nextNodeId(nodes), nextSub = nextSubnodeId(nodes), nextLine = nextElementId(elements),
        nextBeam = nextBeamElementId(beams), nextConstraint = 1;
    for (const auto &c : model->constraints())
        nextConstraint = std::max(nextConstraint, c.id + 1);
    std::set<int> usedIds;
    for (const auto &[owner, center] : centerByOwner)
        usedIds.insert(center);
    auto allocate = [&](const QString &k) {
        int id = reuse.value(k);
        if (id <= 0 || usedIds.contains(id))
            id = nextSub++;
        usedIds.insert(id);
        return id;
    };
    auto reuseAnchor = [&](int id) {
        if (id <= 0 || usedIds.contains(id))
            id = nextSub++;
        usedIds.insert(id);
        return id;
    };
    auto addSub = [&](GeneralizedNode &n, int id, const QString &name, const Vector3 &point) {
        Subnode s;
        s.id = id;
        s.name = name;
        s.active = true;
        s.preciseLocalCoord = point;
        s.localCoord = toQVector3D(point);
        n.subnodes.push_back(s);
        coords[id] = point;
        appendUnique(&result.createdSubnodeIds, id);
    };
    std::map<std::pair<int, int>, std::vector<int>> slidingPaths;
    std::set<int> touchedLines, touchedBeams;
    std::map<int, GeneralizedNode> builtNodes;
    std::vector<GeneralizedNode> children;
    for (int owner : targets) {
        int center = centerByOwner.at(owner);
        Vector3 source = coords.at(center);
        if (!isFiniteVector(source))
            return fail(QStringLiteral("节点 %1 坐标无效。").arg(owner));
        std::vector<JointPortPlan> ports;
        for (const auto &e : elements)
            if (isLineElement(e))
                for (size_t i = 0; i < e.subnodeIds.size(); ++i)
                    if (e.subnodeIds[i] == center) {
                        for (int side : {-1, 1}) {
                            int other = int(i) + side;
                            if (other < 0 || other >= int(e.subnodeIds.size()))
                                continue;
                            if (!coords.contains(e.subnodeIds[other]))
                                return fail(QStringLiteral("构件 %1 引用了不存在的子节点。").arg(e.id));
                            JointPortPlan p;
                            p.side = side;
                            p.connection.kind =
                                isStrutRole(e.role) ? ConnectionInfo::Kind::Strut : ConnectionInfo::Kind::Cable;
                            p.connection.id = e.id;
                            p.connection.endpointIndex = int(i);
                            p.connection.otherSubnodeId = e.subnodeIds[other];
                            p.connection.direction = normalizedOrZero(coords.at(e.subnodeIds[other]) - source);
                            p.connection.farPoint = coords.at(e.subnodeIds[other]);
                            if (p.connection.direction.isZero(kEpsilon))
                                return fail(QStringLiteral("构件 %1 存在零长度分支。").arg(e.id));
                            ports.push_back(p);
                            touchedLines.insert(e.id);
                        }
                    }
        for (const auto &b : beams)
            if (b.startSubnodeId == center || b.endSubnodeId == center) {
                JointPortPlan p;
                p.connection.kind = ConnectionInfo::Kind::Beam;
                p.connection.id = b.id;
                bool start = b.startSubnodeId == center;
                p.connection.endpointIndex = start ? 0 : 1;
                p.side = start ? 1 : -1;
                p.connection.otherSubnodeId = start ? b.endSubnodeId : b.startSubnodeId;
                if (!coords.contains(p.connection.otherSubnodeId))
                    return fail(QStringLiteral("梁 %1 的端点不存在。").arg(b.id));
                p.connection.direction = normalizedOrZero(coords.at(p.connection.otherSubnodeId) - source);
                p.connection.farPoint = coords.at(p.connection.otherSubnodeId);
                if (p.connection.direction.isZero(kEpsilon))
                    return fail(QStringLiteral("梁 %1 长度为零。").arg(b.id));
                ports.push_back(p);
                touchedBeams.insert(b.id);
            }
        if (ports.empty())
            return fail(QStringLiteral("节点 %1 没有连接索、杆或梁。").arg(owner));
        GeneralizedNode joint = nodes[nodeIndex.at(owner)];
        const bool edited = isEditableRealJoint(joint);
        joint.kind = "Real Joint";
        joint.meshVertices.clear();
        joint.meshFaces.clear();
        joint.meshFaceGroups.clear();
        joint.subnodes.clear();
        joint.candidatePoints.clear();
        joint.selectedAnchorMask.clear();
        joint.realJoint = {{"version", 1}, {"options", realJointOptionsToJson(o)}};
        if (!edited)
            joint.name = realJointTypeName(o.jointType) + QStringLiteral(" %1").arg(owner);
        if (o.beamDensity > 0)
            joint.density = o.beamDensity;
        if (!(joint.density > 0))
            for (const auto &p : ports) {
                double density = 0;
                if (p.connection.kind == ConnectionInfo::Kind::Beam)
                    for (const auto &b : beams)
                        if (b.id == p.connection.id)
                            density = b.density;
                if (p.connection.kind != ConnectionInfo::Kind::Beam)
                    for (const auto &e : elements)
                        if (e.id == p.connection.id)
                            density = e.density;
                if (density > 0) {
                    joint.density = density;
                    break;
                }
            }
        addSub(joint, center, "C", source);
        QString error;
        if (!generateJointGeometry(joint, source, ports, elements, beams, o, &error))
            return fail(QStringLiteral("节点 %1：%2").arg(owner).arg(error));
        QJsonArray ownedConstraints, portRecords;
        for (auto &p : ports) {
            const auto &c = p.connection;
            bool isBeam = c.kind == ConnectionInfo::Kind::Beam;
            const QString k = key(isBeam, c.id, c.endpointIndex, p.side);
            int id = allocate(k);
            attachment[k] = id;
            const bool hinged = isBeam && o.beamConnection != "rigid";
            if (hinged) {
                // The beam end is carried by a separate rigid connector. An explicit
                // constraint joins it to the body, so the release enters the solver.
                const auto *oldChild = model->findGeneralizedNode(model->ownerNodeIdForSubnode(id));
                const bool hadChild = oldChild && oldChild->realJoint.value("parentNodeId").toInt() == owner;
                const Constraint *previous = nullptr;
                for (const auto &[oldId, old] : oldManagedConstraints) {
                    const bool onChild =
                        hadChild && std::any_of(old.subnodeIds.begin(), old.subnodeIds.end(), [&](int subnode) {
                            return std::any_of(oldChild->subnodes.begin(), oldChild->subnodes.end(),
                                               [&](const Subnode &s) { return s.id == subnode; });
                        });
                    if (onChild && (old.type == "Spherical" || old.type == "Revolute")) {
                        previous = &old;
                        break;
                    }
                }
                GeneralizedNode child = std::move(p.connectorMesh);
                child.id =
                    hadChild ? oldChild->id : nextNode++;
                child.kind = "Real Joint Connector";
                child.density = joint.density;
                child.name = QStringLiteral("%1 梁端 %2").arg(joint.name).arg(c.id);
                child.realJoint = {{"parentNodeId", owner}};
                addSub(child, id, "B", p.point);
                const size_t childAnchor = previous && previous->type == "Revolute" ? 2 : 1;
                const int join = reuseAnchor(previous && previous->subnodeIds.size() > childAnchor
                                                 ? previous->subnodeIds[childAnchor]
                                                 : 0);
                addSub(child, join, "J", p.hinge);
                int a = reuseAnchor(previous && !previous->subnodeIds.empty() ? previous->subnodeIds[0] : 0);
                addSub(joint, a, "H", p.hinge);
                Constraint constraint;
                constraint.id = previous ? previous->id : nextConstraint++;
                constraint.name = QStringLiteral("%1 %2").arg(joint.name, o.beamConnection);
                if (o.beamConnection == "spherical") {
                    constraint.type = "Spherical";
                    constraint.subnodeIds = {a, join};
                } else {
                    const bool hadAxis = previous && previous->type == "Revolute" && previous->subnodeIds.size() == 4;
                    int a2 = reuseAnchor(hadAxis ? previous->subnodeIds[1] : 0),
                        b2 = reuseAnchor(hadAxis ? previous->subnodeIds[3] : 0);
                    Vector3 q = p.hinge + p.normal * std::max(.01, o.plateThickness);
                    addSub(joint, a2, "Axis", q);
                    addSub(child, b2, "Axis", q);
                    constraint.type = "Revolute";
                    constraint.subnodeIds = {a, a2, join, b2};
                }
                constraints.push_back(constraint);
                ownedConstraints.append(constraint.id);
                result.createdConstraintIds.push_back(constraint.id);
                children.push_back(child);
            } else
                addSub(joint, id, QStringLiteral("P%1").arg(joint.subnodes.size()), p.point);
            portRecords.append(QJsonObject{{"subnodeId", id},
                                           {"kind", isBeam ? "beam" : "line"},
                                           {"elementId", c.id},
                                           {"pathIndex", c.endpointIndex},
                                           {"side", p.side},
                                           {"dimensions", p.dimensions}});
        }
        // Continuous passage keeps a single cable element. Fixed passage is split
        // below, so each side can carry its own axial force.
        if (o.cableConnection != "fixed") {
            std::map<std::pair<int, int>, std::vector<size_t>> pairs;
            for (size_t i = 0; i < ports.size(); ++i)
                if (ports[i].connection.kind == ConnectionInfo::Kind::Cable)
                    pairs[{ports[i].connection.id, ports[i].connection.endpointIndex}].push_back(i);
            for (const auto &[where, indices] : pairs) {
                if (indices.size() != 2)
                    return fail(QStringLiteral("滑动/摩擦连接需要一根连续索的中间节点；独立索端请选固定连接。"));
                const auto &a = ports[indices[0]].side < 0 ? ports[indices[0]] : ports[indices[1]];
                const auto &b = ports[indices[0]].side > 0 ? ports[indices[0]] : ports[indices[1]];
                std::vector<int> path{attachment.value(key(false, where.first, where.second, -1))};
                for (size_t j = 1; j + 1 < a.path.size(); ++j) {
                    int id = nextSub++;
                    addSub(joint, id, QStringLiteral("S%1").arg(j), a.path[j]);
                    path.push_back(id);
                }
                path.push_back(attachment.value(key(false, where.first, where.second, 1)));
                slidingPaths[where] = path;
            }
        }
        if (o.jointType == "anchor_base" && o.supportMode != "none") {
            auto existing = std::find_if(constraints.begin(), constraints.end(), [&](const auto &c) {
                return c.type.compare("Support", Qt::CaseInsensitive) == 0 && c.subnodeIds == std::vector<int>{center};
            });
            int ownedSupport = 0;
            for (const auto &[id, c] : oldManagedConstraints)
                if (c.type == "Support" && c.subnodeIds == std::vector<int>{center})
                    ownedSupport = id;
            Constraint support;
            support.id =
                existing == constraints.end() ? (ownedSupport > 0 ? ownedSupport : nextConstraint++) : existing->id;
            support.name = joint.name + QStringLiteral(" 支座");
            support.type = "Support";
            support.subnodeIds = {center};
            support.fixedTranslations = {true, true, true};
            if (o.supportMode == "roller")
                support.fixedTranslations = {false, false, true};
            support.fixedRotations = {o.supportMode == "fixed", o.supportMode == "fixed", o.supportMode == "fixed"};
            support.precisePrescribedTranslation = source;
            support.prescribedTranslation = toQVector3D(source);
            if (existing == constraints.end()) {
                constraints.push_back(support);
                ownedConstraints.append(support.id);
                result.createdConstraintIds.push_back(support.id);
            } else
                *existing = support;
        }
        joint.realJoint.insert("constraintIds", ownedConstraints);
        joint.realJoint.insert("ports", portRecords);
        builtNodes.emplace(owner, std::move(joint));
        if (edited)
            result.updatedNodeIds.push_back(owner);
        else
            result.createdNodeIds.push_back(owner);
    }
    auto endpoint = [&](bool beam, int id, int idx, int side, int original) {
        return attachment.value(key(beam, id, idx, side), original);
    };
    // Validate all free spans together, including both ends changed in this batch.
    for (const auto &e : elements)
        if (isLineElement(e) && touchedLines.contains(e.id))
            for (size_t i = 1; i < e.subnodeIds.size(); ++i) {
                int a = endpoint(false, e.id, int(i) - 1, 1, e.subnodeIds[i - 1]),
                    b = endpoint(false, e.id, int(i), -1, e.subnodeIds[i]);
                Vector3 old = coords.at(e.subnodeIds[i]) - coords.at(e.subnodeIds[i - 1]),
                        now = coords.at(b) - coords.at(a);
                if (old.norm() <= kEpsilon || now.dot(old.normalized()) <= o.minimumClearance)
                    return fail(
                        QStringLiteral("构件 %1 的节点占用长度超过可用长度，生成会使端点重合或反转。").arg(e.id));
            }
    for (const auto &b : beams)
        if (touchedBeams.contains(b.id)) {
            int a = endpoint(true, b.id, 0, 1, b.startSubnodeId), z = endpoint(true, b.id, 1, -1, b.endSubnodeId);
            Vector3 old = coords.at(b.endSubnodeId) - coords.at(b.startSubnodeId), now = coords.at(z) - coords.at(a);
            if (old.norm() <= kEpsilon || now.dot(old.normalized()) <= o.minimumClearance)
                return fail(QStringLiteral("梁 %1 的剩余长度不足。").arg(b.id));
        }
    std::map<int, std::vector<int>> lineChildren;
    std::vector<Element> rebuiltElements;
    std::map<int, int> converted;
    for (const auto &original : elements) {
        if (!isLineElement(original) || !touchedLines.contains(original.id)) {
            rebuiltElements.push_back(original);
            continue;
        }
        std::vector<std::vector<int>> paths(1);
        for (size_t i = 0; i < original.subnodeIds.size(); ++i) {
            int center = original.subnodeIds[i];
            int incoming = endpoint(false, original.id, int(i), -1, center),
                outgoing = endpoint(false, original.id, int(i), 1, center);
            auto sliding = slidingPaths.find({original.id, int(i)});
            if (sliding != slidingPaths.end())
                paths.back().insert(paths.back().end(), sliding->second.begin(), sliding->second.end());
            else if (i == 0)
                paths.back().push_back(outgoing);
            else if (i + 1 == original.subnodeIds.size())
                paths.back().push_back(incoming);
            else if (incoming != center || outgoing != center) {
                paths.back().push_back(incoming);
                paths.push_back({outgoing});
            } else
                paths.back().push_back(center);
        }
        // Keep the existing automatic two-node strut-to-beam policy, as requested.
        if (isStrutRole(original.role) && paths.size() == 1 && paths[0].size() == 2 &&
            !lineHasBlockedLoads(lineLoads, temperatureLoads, original.id, &result.warnings)) {
            auto section = mechanicalPropertiesFromSection(original.sectionLibraryKind, original.sectionParameters,
                                                           original.area, o);
            BeamElement beam;
            beam.id = nextBeam++;
            beam.name = original.name;
            beam.startSubnodeId = paths[0][0];
            beam.endSubnodeId = paths[0][1];
            beam.referenceStart = coords.at(beam.startSubnodeId);
            beam.referenceEnd = coords.at(beam.endSubnodeId);
            beam.localYHint = fallbackNormalForDirection(normalizedOrZero(beam.referenceEnd - beam.referenceStart), {});
            beam.elasticModulus = original.elasticModulus > 0 ? original.elasticModulus : o.beamElasticModulus;
            beam.area = section.area;
            beam.inertiaY = section.inertiaY;
            beam.inertiaZ = section.inertiaZ;
            beam.torsionConstant = section.torsionConstant;
            beam.density = original.density;
            beam.poissonRatio = original.poissonRatio;
            beam.sectionLibraryKind = original.sectionLibraryKind;
            beam.sectionName = original.sectionName;
            beam.sectionParameters = original.sectionParameters;
            beams.push_back(beam);
            converted[original.id] = beam.id;
            result.convertedStrutElementIds.push_back(original.id);
            result.createdBeamElementIds.push_back(beam.id);
            continue;
        }
        for (size_t i = 0; i < paths.size(); ++i) {
            Element e = original;
            e.id = i == 0 ? original.id : nextLine++;
            e.subnodeIds = paths[i];
            const auto pulley = linePulleySettings(*model, original);
            if (!pulley.isEmpty() && (paths.size() != 1 || e.subnodeIds.size() != original.subnodeIds.size()))
                return fail(QStringLiteral("构件 %1 的滑轮索绕行路径需要保留原来的导向点。").arg(original.id));
            double length;
            try {
                length = pulley.isEmpty() ? sequenceLength(coords, e.subnodeIds)
                    : routedCableLength(e, pulley, [&](int id) { return coords.at(id); });
            } catch (const std::invalid_argument& ex) {
                return fail(QString::fromUtf8(ex.what()));
            }
            if (e.subnodeIds.size() < 2 || length <= o.minimumClearance)
                return fail(QStringLiteral("构件 %1 转换后长度无效。").arg(original.id));
            if (e.analysisType == 1)
                e.restLength = restLengthFromInitialStrain(length, oldStrain.at(original.id));
            if (i > 0) {
                e.name += QStringLiteral(" / %1").arg(i + 1);
                result.createdElementIds.push_back(e.id);
            }
            e.frictionWrapAngles.clear();
            for (size_t j = 1; j + 1 < e.subnodeIds.size(); ++j) {
                int id = e.subnodeIds[j];
                auto existing = oldWrapAngles[original.id].find(id);
                double angle = 0;
                if (existing != oldWrapAngles[original.id].end())
                    angle = existing->second;
                else {
                    Vector3 a = normalizedOrZero(coords.at(id) - coords.at(e.subnodeIds[j - 1])),
                            b = normalizedOrZero(coords.at(e.subnodeIds[j + 1]) - coords.at(id));
                    angle = std::acos(std::clamp(a.dot(b), -1., 1.));
                }
                e.frictionWrapAngles.push_back(angle);
            }
            e.frictionEnabled =
                e.subnodeIds.size() > 2 && (original.frictionEnabled || o.cableConnection == "friction");
            lineChildren[original.id].push_back(e.id);
            rebuiltElements.push_back(e);
        }
        appendUnique(&result.updatedCableElementIds, original.id);
    }
    // Beam endpoints retain the existing reference reset behavior of this feature.
    for (auto &b : beams)
        if (touchedBeams.contains(b.id)) {
            int a = endpoint(true, b.id, 0, 1, b.startSubnodeId), z = endpoint(true, b.id, 1, -1, b.endSubnodeId);
            if (a != b.startSubnodeId || collapse.contains(b.startSubnodeId)) {
                b.startSubnodeId = a;
                b.referenceStart = coords.at(a);
            }
            if (z != b.endSubnodeId || collapse.contains(b.endSubnodeId)) {
                b.endSubnodeId = z;
                b.referenceEnd = coords.at(z);
            }
            result.updatedBeamElementIds.push_back(b.id);
        }
    // Expand associations for fixed cable splits without dropping any load family.
    int nextLineLoad = 1;
    for (const auto &l : lineLoads)
        nextLineLoad = std::max(nextLineLoad, l.id + 1);
    auto originalLineLoads = lineLoads;
    for (const auto &original : originalLineLoads)
        if (original.targetKind == LineLoadTargetKind::LineElement && lineChildren.contains(original.targetElementId)) {
            const auto &ids = lineChildren.at(original.targetElementId);
            if (ids.size() < 2)
                continue;
            double total = 0;
            for (int id : ids)
                for (const auto &e : rebuiltElements)
                    if (e.id == id)
                        total += sequenceLength(coords, e.subnodeIds);
            for (size_t i = 0; i < ids.size(); ++i) {
                LineLoad copy = original;
                copy.targetElementId = ids[i];
                double length = 0;
                for (const auto &e : rebuiltElements)
                    if (e.id == ids[i])
                        length = sequenceLength(coords, e.subnodeIds);
                if (copy.referenceLength > 0)
                    copy.referenceLength *= length / total;
                if (i == 0) {
                    for (auto &l : lineLoads)
                        if (l.id == original.id)
                            l = copy;
                } else {
                    copy.id = nextLineLoad++;
                    lineLoads.push_back(copy);
                }
            }
        }
    for (auto &load : temperatureLoads) {
        const auto old = load.targets;
        for (const auto &t : old)
            if (t.kind == TemperatureLoadTargetKind::LineElement && lineChildren.contains(t.elementId))
                for (int id : lineChildren.at(t.elementId))
                    if (id != t.elementId)
                        load.targets.push_back({TemperatureLoadTargetKind::LineElement, id});
    }
    int nextGroup = 1;
    for (const auto &group : groups)
        nextGroup = std::max(nextGroup, group.id + 1);
    std::vector<ItemGroup> beamGroups;
    for (auto &group : groups)
        if (group.objectType.compare("beam", Qt::CaseInsensitive) != 0 &&
            group.objectType.compare("beamElement", Qt::CaseInsensitive) != 0) {
            auto old = group.memberIds;
            group.memberIds.clear();
            ItemGroup beamGroup;
            beamGroup.name = group.name + QStringLiteral("（梁）");
            beamGroup.objectType = "beam";
            for (int id : old) {
                if (converted.contains(id))
                    beamGroup.memberIds.push_back(converted.at(id));
                else if (lineChildren.contains(id))
                    for (int child : lineChildren.at(id))
                        appendUnique(&group.memberIds, child);
                else
                    appendUnique(&group.memberIds, id);
            }
            if (!beamGroup.memberIds.empty()) {
                beamGroup.id = nextGroup++;
                beamGroups.push_back(beamGroup);
            }
        }
    groups.insert(groups.end(), beamGroups.begin(), beamGroups.end());
    // Update stored connection records after conversion and fixed cable splits.
    for (auto &[id, joint] : builtNodes) {
        QJsonArray records;
        for (auto value : joint.realJoint.value("ports").toArray()) {
            auto record = value.toObject();
            int old = record.value("elementId").toInt();
            if (record.value("kind").toString() == "line") {
                if (converted.contains(old)) {
                    record["kind"] = "beam";
                    record["elementId"] = converted.at(old);
                } else if (lineChildren.contains(old))
                    for (int child : lineChildren.at(old)) {
                        const auto it = std::find_if(rebuiltElements.begin(), rebuiltElements.end(),
                                                     [&](const Element &e) { return e.id == child; });
                        if (it == rebuiltElements.end())
                            continue;
                        const auto port =
                            std::find(it->subnodeIds.begin(), it->subnodeIds.end(), record.value("subnodeId").toInt());
                        if (port != it->subnodeIds.end()) {
                            record["elementId"] = child;
                            record["pathIndex"] = int(port - it->subnodeIds.begin());
                            break;
                        }
                    }
            }
            records.append(record);
        }
        joint.realJoint["ports"] = records;
    }
    // Keep externally referenced old anchors when template changes remove a port.
    // They remain in the same rigid body, retaining their coordinates and IDs.
    std::set<int> referenced;
    for (const auto &e : rebuiltElements)
        referenced.insert(e.subnodeIds.begin(), e.subnodeIds.end());
    for (const auto &b : beams) {
        referenced.insert(b.startSubnodeId);
        referenced.insert(b.endSubnodeId);
    }
    for (const auto &c : constraints)
        referenced.insert(c.subnodeIds.begin(), c.subnodeIds.end());
    for (const auto &l : loads)
        referenced.insert(l.targetSubnodeId);
    for (const auto &l : surfaceLoads) {
        referenced.insert(l.targetSubnodeIds.begin(), l.targetSubnodeIds.end());
        referenced.insert(l.projectedHullSubnodeIds.begin(), l.projectedHullSubnodeIds.end());
    }
    for (const auto &s : supers)
        referenced.insert(s.subnodeIds.begin(), s.subnodeIds.end());
    std::set<int> live;
    for (const auto &[id, n] : builtNodes)
        for (const auto &s : n.subnodes)
            live.insert(s.id);
    for (const auto &n : children)
        for (const auto &s : n.subnodes)
            live.insert(s.id);
    for (const auto &old : nodes)
        if (targets.contains(old.id) || retiredOwners.contains(old.id)) {
            int owner = targets.contains(old.id) ? old.id : old.realJoint.value("parentNodeId").toInt();
            auto child = std::find_if(children.begin(), children.end(), [&](const auto &n) { return n.id == old.id; });
            auto &retainedBody = child == children.end() ? builtNodes.at(owner) : *child;
            for (const auto &s : old.subnodes)
                if (referenced.contains(s.id) && !live.contains(s.id)) {
                    retainedBody.subnodes.push_back(s);
                    live.insert(s.id);
                }
        }
    for (auto &n : nodes)
        if (builtNodes.contains(n.id))
            n = std::move(builtNodes.at(n.id));
    for (auto &group : nodeGroups)
        for (int &id : group.memberIds)
            if (retiredOwners.contains(id) &&
                std::none_of(children.begin(), children.end(), [&](const auto &n) { return n.id == id; }))
                id = model->findGeneralizedNode(id)->realJoint.value("parentNodeId").toInt();
    std::erase_if(nodes, [&](const auto &n) { return retiredOwners.contains(n.id); });
    nodes.insert(nodes.end(), children.begin(), children.end());
    // Consistency check catches dangling references before replaceData can normalize
    // away invalid elements. Original membrane/contact/super-element IDs stay intact.
    std::set<int> allSubnodes;
    for (const auto &n : nodes)
        for (const auto &s : n.subnodes)
            if (!allSubnodes.insert(s.id).second)
                return fail(QStringLiteral("生成的子节点编号重复。"));
    for (int id : referenced)
        if (!allSubnodes.contains(id))
            return fail(QStringLiteral("转换会留下不存在的子节点引用 %1。").arg(id));
    model->replaceData(std::move(nodes), std::move(rebuiltElements), std::move(loadGroups), std::move(loads),
                       std::move(lineLoads), std::move(surfaceLoads), std::move(constraints), std::move(supers),
                       std::move(nodeGroups), std::move(groups), std::move(beams), std::move(temperatureLoads),
                       std::move(inflationLoads));
    result.success = true;
    result.message = QStringLiteral("已生成 %1 个、更新 %2 个真实节点。")
                         .arg(result.createdNodeIds.size())
                         .arg(result.updatedNodeIds.size());
    if (o.cableConnection == "friction")
        result.warnings.push_back(QStringLiteral("已保留连续索与包角；摩擦系数在静力/驱动分析任务中设置。"));
    return result;
}

} // namespace gt::model
