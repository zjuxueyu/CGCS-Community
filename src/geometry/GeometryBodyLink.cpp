#include "geometry/GeometryBodyLink.h"
#include "modelling/SolidFromMesh.h"

#include <QHash>
#include <QJsonArray>
#include <QSet>
#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <unordered_set>

#include <Eigen/Geometry>

namespace gt::geometry {

namespace solid = gt::modelling::solid;

namespace {

gt::math::Vector3 toVector3(const QVector3D& point) {
    return gt::math::Vector3(static_cast<double>(point.x()), static_cast<double>(point.y()), static_cast<double>(point.z()));
}

QVector3D toQ(const gt::math::Vector3& point) {
    return QVector3D(static_cast<float>(point.x()), static_cast<float>(point.y()), static_cast<float>(point.z()));
}

struct MeshQuality {
    double relative = 0.004;
    double angularDeg = 12.0;
    std::size_t maxTriangles = 20000;
};

MeshQuality meshQualityForIndex(int index) {
    switch (index) {
    case 0:
        return {0.01, 20.0, 6000};
    case 2:
        return {0.0015, 8.0, 60000};
    default:
        return {0.004, 12.0, 20000};
    }
}

QJsonArray pointJson(const QVector3D& point) {
    return QJsonArray{static_cast<double>(point.x()), static_cast<double>(point.y()), static_cast<double>(point.z())};
}

QVector3D pointFromJson(const QJsonValue& value) {
    const QJsonArray array = value.toArray();
    return QVector3D(static_cast<float>(array.at(0).toDouble()), static_cast<float>(array.at(1).toDouble()),
                     static_cast<float>(array.at(2).toDouble()));
}

double diagonalOf(const std::vector<QVector3D>& points) {
    if (points.empty()) {
        return 1.0;
    }
    QVector3D minPoint = points.front();
    QVector3D maxPoint = points.front();
    for (const QVector3D& point : points) {
        for (int axis = 0; axis < 3; ++axis) {
            minPoint[axis] = std::min(minPoint[axis], point[axis]);
            maxPoint[axis] = std::max(maxPoint[axis], point[axis]);
        }
    }
    return std::max(1.0e-9, static_cast<double>((maxPoint - minPoint).length()));
}

// 结构模型中被单元、约束或荷载引用的子节点。
std::unordered_set<int> referencedSubnodeIds(const gt::model::GuiModel& model) {
    std::unordered_set<int> ids;
    for (const auto& element : model.elements()) {
        ids.insert(element.subnodeIds.begin(), element.subnodeIds.end());
    }
    for (const auto& beam : model.beamElements()) {
        ids.insert(beam.startSubnodeId);
        ids.insert(beam.endSubnodeId);
    }
    for (const auto& superElement : model.superElements()) {
        ids.insert(superElement.subnodeIds.begin(), superElement.subnodeIds.end());
    }
    for (const auto& constraint : model.constraints()) {
        ids.insert(constraint.subnodeIds.begin(), constraint.subnodeIds.end());
    }
    for (const auto& load : model.loads()) {
        ids.insert(load.targetSubnodeId);
    }
    for (const auto& load : model.surfaceLoads()) {
        ids.insert(load.targetSubnodeIds.begin(), load.targetSubnodeIds.end());
        ids.insert(load.projectedHullSubnodeIds.begin(), load.projectedHullSubnodeIds.end());
    }
    return ids;
}

// 恢复位姿用的参考顶点：沿 ±X/±Y/±Z 与四条体对角线方向的极值点（去重）。
void chooseReferenceVertices(const std::vector<QVector3D>& vertices, std::vector<int>* indices) {
    indices->clear();
    if (vertices.empty()) {
        return;
    }
    const QVector3D directions[] = {QVector3D(1, 0, 0),  QVector3D(-1, 0, 0), QVector3D(0, 1, 0),  QVector3D(0, -1, 0),
                                    QVector3D(0, 0, 1),  QVector3D(0, 0, -1), QVector3D(1, 1, 1),  QVector3D(-1, -1, 1),
                                    QVector3D(1, -1, -1), QVector3D(-1, 1, -1)};
    for (const QVector3D& direction : directions) {
        int best = 0;
        float bestValue = -std::numeric_limits<float>::max();
        for (std::size_t index = 0; index < vertices.size(); ++index) {
            const float value = QVector3D::dotProduct(vertices[index], direction);
            if (value > bestValue) {
                bestValue = value;
                best = static_cast<int>(index);
            }
        }
        if (std::find(indices->begin(), indices->end(), best) == indices->end()) {
            indices->push_back(best);
        }
    }
    // 沿斜轴的细长件可能只有两端入选。补上离轴、离平面最远的点，才能区分绕轴转动与镜像。
    if (indices->size() >= 2 && indices->size() < 4) {
        const gt::math::Vector3 origin = toVector3(vertices[indices->front()]);
        const gt::math::Vector3 axis = toVector3(vertices[indices->at(1)]) - origin;
        auto farthest = [&](const auto& distance) {
            double maximum = 0.0;
            int best = -1;
            for (std::size_t i = 0; i < vertices.size(); ++i) {
                const double value = distance(toVector3(vertices[i]) - origin);
                if (value > maximum) {
                    maximum = value;
                    best = static_cast<int>(i);
                }
            }
            if (best >= 0 && std::find(indices->begin(), indices->end(), best) == indices->end()) {
                indices->push_back(best);
            }
            return best;
        };
        const int third = farthest([&](const gt::math::Vector3& v) { return axis.cross(v).squaredNorm(); });
        if (third >= 0) {
            const gt::math::Vector3 normal = axis.cross(toVector3(vertices[third]) - origin);
            farthest([&](const gt::math::Vector3& v) { return std::abs(normal.dot(v)); });
        }
    }
}

} // namespace

// —— RigidTransform ——

gt::math::Vector3 RigidTransform::map(const gt::math::Vector3& p) const {
    const auto& r = rotation;
    return gt::math::Vector3(r[0] * p.x() + r[1] * p.y() + r[2] * p.z() + translation[0],
                             r[3] * p.x() + r[4] * p.y() + r[5] * p.z() + translation[1],
                             r[6] * p.x() + r[7] * p.y() + r[8] * p.z() + translation[2]);
}

gt::math::Vector3 RigidTransform::mapInverse(const gt::math::Vector3& point) const {
    const auto& r = rotation;
    const double x = point.x() - translation[0];
    const double y = point.y() - translation[1];
    const double z = point.z() - translation[2];
    return gt::math::Vector3(r[0] * x + r[3] * y + r[6] * z, r[1] * x + r[4] * y + r[7] * z, r[2] * x + r[5] * y + r[8] * z);
}

QVector3D RigidTransform::map(const QVector3D& point) const {
    return toQ(map(toVector3(point)));
}

QVector3D RigidTransform::mapInverse(const QVector3D& point) const {
    return toQ(mapInverse(toVector3(point)));
}

bool RigidTransform::isIdentity(double tolerance) const {
    static const std::array<double, 9> identity = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
    for (std::size_t index = 0; index < 9; ++index) {
        if (std::abs(rotation[index] - identity[index]) > 1.0e-7) {
            return false;
        }
    }
    return std::abs(translation[0]) <= tolerance && std::abs(translation[1]) <= tolerance && std::abs(translation[2]) <= tolerance;
}

QMatrix4x4 RigidTransform::toMatrix() const {
    const auto& r = rotation;
    return QMatrix4x4(static_cast<float>(r[0]), static_cast<float>(r[1]), static_cast<float>(r[2]), static_cast<float>(translation[0]),
                      static_cast<float>(r[3]), static_cast<float>(r[4]), static_cast<float>(r[5]), static_cast<float>(translation[1]),
                      static_cast<float>(r[6]), static_cast<float>(r[7]), static_cast<float>(r[8]), static_cast<float>(translation[2]),
                      0.0f, 0.0f, 0.0f, 1.0f);
}

RigidTransform RigidTransform::fromMatrix(const QMatrix4x4& matrix) {
    Eigen::Matrix3d m;
    for (int row = 0; row < 3; ++row) {
        for (int column = 0; column < 3; ++column) {
            m(row, column) = static_cast<double>(matrix(row, column));
        }
    }
    // 正交化（Gram-Schmidt），去掉单精度矩阵的误差。
    Eigen::Vector3d c0 = m.col(0).normalized();
    Eigen::Vector3d c1 = (m.col(1) - c0.dot(m.col(1)) * c0).normalized();
    Eigen::Vector3d c2 = c0.cross(c1);
    RigidTransform transform;
    for (int row = 0; row < 3; ++row) {
        transform.rotation[static_cast<std::size_t>(row * 3 + 0)] = c0(row);
        transform.rotation[static_cast<std::size_t>(row * 3 + 1)] = c1(row);
        transform.rotation[static_cast<std::size_t>(row * 3 + 2)] = c2(row);
        transform.translation[static_cast<std::size_t>(row)] = static_cast<double>(matrix(row, 3));
    }
    return transform;
}

bool RigidTransform::isProper() const {
    const auto& r = rotation;
    const double det = r[0] * (r[4] * r[8] - r[5] * r[7]) - r[1] * (r[3] * r[8] - r[5] * r[6]) + r[2] * (r[3] * r[7] - r[4] * r[6]);
    return det > 0.0;
}

// —— 设置与关联的 JSON ——

QJsonObject RigidBodySettings::toJson() const {
    QJsonObject anchorObject{{QStringLiteral("vertices"), anchors.vertices},
                             {QStringLiteral("edgePoints"), anchors.edgePoints},
                             {QStringLiteral("straight"), anchors.straightEdgeDivisions},
                             {QStringLiteral("curved"), anchors.curvedEdgeDivisions},
                             {QStringLiteral("circleCenters"), anchors.circleCenters},
                             {QStringLiteral("faceCenters"), anchors.planarFaceCenters},
                             {QStringLiteral("centroid"), anchors.centroid},
                             {QStringLiteral("surfaceGrid"), anchors.surfaceGridMode},
                             {QStringLiteral("gridU"), anchors.surfaceGridU},
                             {QStringLiteral("gridV"), anchors.surfaceGridV}};
    return QJsonObject{{QStringLiteral("mesh"), meshQuality},
                       {QStringLiteral("density"), density},
                       {QStringLiteral("anchors"), anchorObject}};
}

RigidBodySettings RigidBodySettings::fromJson(const QJsonObject& object) {
    RigidBodySettings settings;
    settings.meshQuality = std::clamp(object.value(QStringLiteral("mesh")).toInt(settings.meshQuality), 0, 2);
    settings.density = std::max(0.0, object.value(QStringLiteral("density")).toDouble(settings.density));
    const QJsonObject anchors = object.value(QStringLiteral("anchors")).toObject();
    solid::AnchorOptions& a = settings.anchors;
    a.vertices = anchors.value(QStringLiteral("vertices")).toBool(a.vertices);
    a.edgePoints = anchors.value(QStringLiteral("edgePoints")).toBool(a.edgePoints);
    a.straightEdgeDivisions = std::clamp(anchors.value(QStringLiteral("straight")).toInt(a.straightEdgeDivisions), 1, 50);
    a.curvedEdgeDivisions = std::clamp(anchors.value(QStringLiteral("curved")).toInt(a.curvedEdgeDivisions), 2, 144);
    a.circleCenters = anchors.value(QStringLiteral("circleCenters")).toBool(a.circleCenters);
    a.planarFaceCenters = anchors.value(QStringLiteral("faceCenters")).toBool(a.planarFaceCenters);
    a.centroid = anchors.value(QStringLiteral("centroid")).toBool(a.centroid);
    a.surfaceGridMode = std::clamp(anchors.value(QStringLiteral("surfaceGrid")).toInt(a.surfaceGridMode), 0, 2);
    a.surfaceGridU = std::clamp(anchors.value(QStringLiteral("gridU")).toInt(a.surfaceGridU), 3, 144);
    a.surfaceGridV = std::clamp(anchors.value(QStringLiteral("gridV")).toInt(a.surfaceGridV), 1, 72);
    return settings;
}

QJsonObject BodyLink::toJson() const {
    QJsonArray objects;
    for (int id : objectIds) {
        objects.append(id);
    }
    QJsonArray revisionArray;
    for (qint64 revision : revisions) {
        revisionArray.append(static_cast<double>(revision));
    }
    QJsonArray indices;
    for (int index : referenceIndices) {
        indices.append(index);
    }
    QJsonArray points;
    for (const QVector3D& point : referencePoints) {
        points.append(pointJson(point));
    }
    return QJsonObject{{QStringLiteral("version"), 1},
                       {QStringLiteral("objects"), objects},
                       {QStringLiteral("revisions"), revisionArray},
                       {QStringLiteral("refIndices"), indices},
                       {QStringLiteral("refPoints"), points},
                       {QStringLiteral("topology"), topology},
                       {QStringLiteral("names"), QJsonArray::fromStringList(generatedNames)},
                       {QStringLiteral("settings"), settings.toJson()},
                       {QStringLiteral("preserveAnchors"), preserveAnchors ? QJsonValue(true) : QJsonValue(QJsonValue::Undefined)},
                       {QStringLiteral("name"), name}};
}

bool BodyLink::fromJson(const QJsonObject& object, BodyLink* link) {
    if (link == nullptr || object.isEmpty()) {
        return false;
    }
    BodyLink result;
    for (const QJsonValue& value : object.value(QStringLiteral("objects")).toArray()) {
        result.objectIds.push_back(value.toInt());
    }
    for (const QJsonValue& value : object.value(QStringLiteral("revisions")).toArray()) {
        result.revisions.push_back(static_cast<qint64>(value.toDouble()));
    }
    for (const QJsonValue& value : object.value(QStringLiteral("refIndices")).toArray()) {
        result.referenceIndices.push_back(value.toInt());
    }
    for (const QJsonValue& value : object.value(QStringLiteral("refPoints")).toArray()) {
        result.referencePoints.push_back(pointFromJson(value));
    }
    result.topology = object.value(QStringLiteral("topology")).toString();
    for (const QJsonValue& value : object.value(QStringLiteral("names")).toArray()) {
        result.generatedNames.push_back(value.toString());
    }
    result.settings = RigidBodySettings::fromJson(object.value(QStringLiteral("settings")).toObject());
    result.name = object.value(QStringLiteral("name")).toString();
    result.preserveAnchors = object.value(QStringLiteral("preserveAnchors")).toBool();
    if (result.objectIds.isEmpty() || result.objectIds.size() != result.revisions.size()
        || result.referenceIndices.size() != result.referencePoints.size() || result.referenceIndices.size() < 3) {
        return false;
    }
    *link = std::move(result);
    return true;
}

void BodyLink::rebase(const gt::model::GeneralizedNode& node, int objectId, qint64 revision) {
    objectIds = {objectId};
    revisions = {revision};
    chooseReferenceVertices(node.meshVertices, &referenceIndices);
    referencePoints.clear();
    for (int index : referenceIndices) {
        referencePoints.push_back(node.meshVertices[static_cast<std::size_t>(index)]);
    }
}

// —— 生成与同步 ——

namespace {

BuiltBody buildBodyImpl(const solid::Shape& shape,
                        const RigidBodySettings& settings,
                        const RigidTransform& transform,
                        const QList<int>& objectIds,
                        const QList<qint64>& revisions,
                        bool preserveAnchors) {
    BuiltBody body;
    if (shape.isNull() || shape.kind() != solid::ShapeKind::Solid) {
        body.error = QStringLiteral("只有实体可以生成刚体。");
        return body;
    }
    const MeshQuality quality = meshQualityForIndex(settings.meshQuality);
    const solid::Tessellation mesh = solid::tessellate(shape, quality.relative, quality.angularDeg, quality.maxTriangles);
    if (mesh.vertices.size() < 3 || mesh.faces.empty()) {
        body.error = QStringLiteral("网格划分失败。");
        return body;
    }
    std::vector<solid::Anchor> anchors;
    if (!preserveAnchors) {
        anchors = solid::extractAnchors(shape, settings.anchors);
        if (anchors.empty()) {
            body.error = QStringLiteral("按当前设置没有子节点，请在刚体设置中至少勾选一种子节点。");
            return body;
        }
    }
    body.vertices.reserve(mesh.vertices.size());
    for (const QVector3D& vertex : mesh.vertices) {
        body.vertices.push_back(transform.map(vertex));
    }
    body.faces = mesh.faces;
    if (!transform.isProper()) {
        // 镜像后三角形绕向反了：调回法向朝外。
        for (auto& face : body.faces) {
            std::swap(face[1], face[2]);
        }
    }
    body.faceGroups = mesh.faceGroups;
    for (const solid::Anchor& anchor : anchors) {
        body.anchorNames.push_back(anchor.name);
        body.anchorPoints.push_back(transform.map(toVector3(anchor.point)));
        body.link.generatedNames.push_back(anchor.name);
    }
    body.volume = solid::properties(shape).volume;
    chooseReferenceVertices(mesh.vertices, &body.link.referenceIndices);
    for (int index : body.link.referenceIndices) {
        body.link.referencePoints.push_back(mesh.vertices[static_cast<std::size_t>(index)]);
    }
    body.link.objectIds = objectIds;
    body.link.revisions = revisions;
    body.link.topology = solid::topologySignature(shape);
    body.link.settings = settings;
    body.link.preserveAnchors = preserveAnchors;
    return body;
}

} // namespace

BuiltBody buildBody(const solid::Shape& shape,
                    const RigidBodySettings& settings,
                    const RigidTransform& transform,
                    const QList<int>& objectIds,
                    const QList<qint64>& revisions) {
    return buildBodyImpl(shape, settings, transform, objectIds, revisions, false);
}

namespace {

// 把 source 变到 target 的最佳正交变换；mirror 为 true 时先对 source 作 x → -x 的镜像（结果含镜像）。
bool fitTransform(const std::vector<Eigen::Vector3d>& sourcePoints,
                  const std::vector<Eigen::Vector3d>& target,
                  bool mirror,
                  RigidTransform* transform,
                  double* residual) {
    Eigen::Matrix3d reflection = Eigen::Matrix3d::Identity();
    if (mirror) {
        reflection(0, 0) = -1.0;
    }
    std::vector<Eigen::Vector3d> source;
    source.reserve(sourcePoints.size());
    for (const Eigen::Vector3d& point : sourcePoints) {
        source.push_back(reflection * point);
    }
    Eigen::Vector3d sourceCenter = Eigen::Vector3d::Zero();
    Eigen::Vector3d targetCenter = Eigen::Vector3d::Zero();
    for (std::size_t k = 0; k < source.size(); ++k) {
        sourceCenter += source[k];
        targetCenter += target[k];
    }
    sourceCenter /= static_cast<double>(source.size());
    targetCenter /= static_cast<double>(target.size());
    Eigen::Matrix3d s = Eigen::Matrix3d::Zero();
    for (std::size_t k = 0; k < source.size(); ++k) {
        s += (source[k] - sourceCenter) * (target[k] - targetCenter).transpose();
    }
    // Horn 四元数法：N 的最大特征值对应的特征向量即把 source 转到 target 的单位四元数（必为纯旋转）。
    Eigen::Matrix4d n;
    n << s(0, 0) + s(1, 1) + s(2, 2), s(1, 2) - s(2, 1), s(2, 0) - s(0, 2), s(0, 1) - s(1, 0),
        s(1, 2) - s(2, 1), s(0, 0) - s(1, 1) - s(2, 2), s(0, 1) + s(1, 0), s(2, 0) + s(0, 2),
        s(2, 0) - s(0, 2), s(0, 1) + s(1, 0), -s(0, 0) + s(1, 1) - s(2, 2), s(1, 2) + s(2, 1),
        s(0, 1) - s(1, 0), s(2, 0) + s(0, 2), s(1, 2) + s(2, 1), -s(0, 0) - s(1, 1) + s(2, 2);
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix4d> solver(n);
    if (solver.info() != Eigen::Success) {
        return false;
    }
    const Eigen::Vector4d q = solver.eigenvectors().col(3);
    const Eigen::Matrix3d r = Eigen::Quaterniond(q(0), q(1), q(2), q(3)).normalized().toRotationMatrix();
    const Eigen::Vector3d t = targetCenter - r * sourceCenter;
    double worst = 0.0;
    for (std::size_t k = 0; k < source.size(); ++k) {
        worst = std::max(worst, (r * source[k] + t - target[k]).norm());
    }
    const Eigen::Matrix3d full = r * reflection;
    RigidTransform result;
    for (int row = 0; row < 3; ++row) {
        for (int column = 0; column < 3; ++column) {
            result.rotation[static_cast<std::size_t>(row * 3 + column)] = full(row, column);
        }
        result.translation[static_cast<std::size_t>(row)] = t(row);
    }
    *residual = worst;
    *transform = result;
    return true;
}

} // namespace

bool recoverTransform(const gt::model::GeneralizedNode& node, const BodyLink& link, RigidTransform* transform, double* residual) {
    if (transform == nullptr || link.referenceIndices.size() < 3 || link.referenceIndices.size() != link.referencePoints.size()) {
        return false;
    }
    std::vector<Eigen::Vector3d> source;
    std::vector<Eigen::Vector3d> target;
    for (std::size_t k = 0; k < link.referenceIndices.size(); ++k) {
        const int index = link.referenceIndices[k];
        if (index < 0 || index >= static_cast<int>(node.meshVertices.size())) {
            return false;
        }
        const QVector3D& p = link.referencePoints[k];
        const QVector3D& q = node.meshVertices[static_cast<std::size_t>(index)];
        source.emplace_back(p.x(), p.y(), p.z());
        target.emplace_back(q.x(), q.y(), q.z());
    }
    RigidTransform proper;
    double properResidual = 0.0;
    if (!fitTransform(source, target, false, &proper, &properResidual)) {
        return false;
    }
    if (!transformTrusted(node, properResidual)) {
        // 刚体在建模中被镜像过：再试含镜像的变换。
        RigidTransform mirrored;
        double mirroredResidual = 0.0;
        if (fitTransform(source, target, true, &mirrored, &mirroredResidual) && mirroredResidual < properResidual) {
            proper = mirrored;
            properResidual = mirroredResidual;
        }
    }
    if (residual != nullptr) {
        *residual = properResidual;
    }
    *transform = proper;
    return true;
}

bool transformTrusted(const gt::model::GeneralizedNode& node, double residual) {
    // 网格顶点是单精度：容差取刚体尺寸的十万分之一量级。
    return std::isfinite(residual) && residual <= std::max(1.0e-6, 2.0e-5 * diagonalOf(node.meshVertices));
}

BodySync syncBody(const gt::model::GuiModel& model,
                  const gt::model::GeneralizedNode& node,
                  const BodyLink& link,
                  const solid::Shape& oldShape,
                  const solid::Shape& newShape,
                  const QList<qint64>& newRevisions,
                  const RigidBodySettings& settings) {
    BodySync result;
    result.nodeId = node.id;
    result.nodeName = node.name;
    RigidTransform transform;
    double residual = 0.0;
    if (!recoverTransform(node, link, &transform, &residual) || !transformTrusted(node, residual)) {
        result.error = QStringLiteral("刚体网格已被改动（变形、镜像或合并），无法与几何对象对应。");
        result.transformLost = true;
        return result;
    }
    if (link.preserveAnchors) {
        // 结构定义的连接点可能在体内，运动副导向点甚至在体外。只有明确的整体变换才能改变它们。
        std::array<double, 12> affine{};
        const bool placementOnly = solid::placementChange(oldShape, newShape, &affine);
        const Eigen::Map<const Eigen::Matrix<double, 3, 4, Eigen::RowMajor>> matrix(affine.data());
        const auto mapGeometry = [&](const gt::math::Vector3& p) -> gt::math::Vector3 {
            return matrix.leftCols<3>() * p + matrix.col(3);
        };
        const auto mapWorld = [&](const gt::math::Vector3& p) {
            return transform.map(mapGeometry(transform.mapInverse(p)));
        };
        if (placementOnly && settings.meshQuality == link.settings.meshQuality) {
            // 保留原始网格的索引、分面和绕向，避免移动后重新剖分引起惯量、碰撞外形变化。
            result.body.vertices.reserve(node.meshVertices.size());
            for (const QVector3D& vertex : node.meshVertices) {
                result.body.vertices.push_back(toQ(mapWorld(toVector3(vertex))));
            }
            result.body.faces = node.meshFaces;
            if (matrix.leftCols<3>().determinant() < 0.0) {
                for (auto& face : result.body.faces) {
                    std::swap(face[1], face[2]);
                }
            }
            result.body.faceGroups = node.meshFaceGroups;
            result.body.volume = solid::properties(newShape).volume;
            result.body.link = link;
            result.body.link.revisions = newRevisions;
            result.body.link.settings = settings;
            for (QVector3D& p : result.body.link.referencePoints) {
                p = toQ(mapGeometry(toVector3(p)));
            }
        } else {
            result.body = buildBodyImpl(newShape, settings, transform, link.objectIds, newRevisions, true);
            if (!result.body.ok()) {
                result.error = result.body.error;
                return result;
            }
            result.body.link.name = link.name;
        }
        result.subnodeCoords.reserve(node.subnodes.size());
        for (const gt::model::Subnode& subnode : node.subnodes) {
            const gt::math::Vector3& p = subnode.preciseLocalCoord;
            result.subnodeCoords.push_back(placementOnly ? mapWorld(p) : p);
        }
        return result;
    }
    result.body = buildBody(newShape, settings, transform, link.objectIds, newRevisions);
    if (!result.body.ok()) {
        result.error = result.body.error;
        return result;
    }
    const bool sameTopology = !link.topology.isEmpty() && link.topology == result.body.link.topology;
    const double diagonal = diagonalOf(result.body.vertices);
    const double coincident = std::max(1.0e-9, 1.0e-5 * diagonal);
    const double reportDistance = std::max(1.0e-9, 1.0e-4 * diagonal);
    QHash<QString, int> anchorByName;
    for (std::size_t index = 0; index < result.body.anchorNames.size(); ++index) {
        anchorByName.insert(result.body.anchorNames[index], static_cast<int>(index));
    }
    const QSet<QString> generated(link.generatedNames.begin(), link.generatedNames.end());
    const std::unordered_set<int> referenced = referencedSubnodeIds(model);
    const auto nearestOnNew = [&](const gt::math::Vector3& geometryPoint, gt::math::Vector3* world) {
        QVector3D point;
        if (!solid::closestPoint(newShape, toQ(geometryPoint), &point)) {
            return false;
        }
        *world = transform.map(toVector3(point));
        return true;
    };

    result.subnodeCoords.reserve(node.subnodes.size());
    std::vector<bool> kept(node.subnodes.size(), true);
    for (std::size_t index = 0; index < node.subnodes.size(); ++index) {
        const gt::model::Subnode& subnode = node.subnodes[index];
        const gt::math::Vector3 oldWorld = subnode.preciseLocalCoord;
        const gt::math::Vector3 geometryPoint = transform.mapInverse(oldWorld);
        const bool isReferenced = referenced.contains(subnode.id);
        gt::math::Vector3 world = oldWorld;
        bool mapped = false;
        if (sameTopology) {
            // 拓扑不变：按规则生成的子节点按名称对应；用户自加的子节点按所在子形体与参数对应。
            if (generated.contains(subnode.name) && anchorByName.contains(subnode.name)) {
                world = result.body.anchorPoints[static_cast<std::size_t>(anchorByName.value(subnode.name))];
                mapped = true;
                ++result.byName;
            } else if (generated.contains(subnode.name) && !isReferenced) {
                // 新设置下不再生成的规则子节点（未连接）停用；坐标照常随外形映射。
                kept[index] = false;
                if (subnode.active) {
                    result.deactivateIds.push_back(subnode.id);
                }
                QVector3D point;
                double distance = 0.0;
                const solid::PointAttachment attachment =
                    oldShape.isNull() ? solid::PointAttachment{} : solid::attachPoint(oldShape, toQ(geometryPoint), &distance);
                gt::math::Vector3 projected;
                if (attachment.type != solid::PointAttachment::Type::None && solid::evaluateAttachment(newShape, attachment, &point)) {
                    world = transform.map(toVector3(point));
                } else if (nearestOnNew(geometryPoint, &projected)) {
                    world = projected;
                }
                mapped = true;
            } else if (!oldShape.isNull()) {
                double distance = 0.0;
                const solid::PointAttachment attachment = solid::attachPoint(oldShape, toQ(geometryPoint), &distance);
                QVector3D point;
                if (attachment.type != solid::PointAttachment::Type::None && distance <= 10.0 * coincident
                    && solid::evaluateAttachment(newShape, attachment, &point)) {
                    world = transform.map(toVector3(point));
                    mapped = true;
                    ++result.byParameter;
                }
            }
        } else if (generated.contains(subnode.name) && !isReferenced) {
            // 拓扑变了：没有连接的规则子节点停用（新外形的子节点另行追加），坐标投到新外形上以免影响外形显示。
            kept[index] = false;
            if (subnode.active) {
                result.deactivateIds.push_back(subnode.id);
            }
            gt::math::Vector3 projected;
            world = nearestOnNew(geometryPoint, &projected) ? projected : oldWorld;
            mapped = true;
        }
        if (!mapped && solid::containsPoint(newShape, toQ(geometryPoint), coincident)) {
            // 仍在新外形上或其内部（如布尔并后）：刚体上的点不必落在表面，原地保留。
            mapped = true;
        }
        if (!mapped) {
            gt::math::Vector3 projected;
            if (nearestOnNew(geometryPoint, &projected)) {
                world = projected;
            }
            ++result.byProjection;
            const double distance = (world - oldWorld).norm();
            if (isReferenced && distance > reportDistance) {
                result.projected.push_back({subnode.id, subnode.name, distance});
            }
        }
        result.subnodeCoords.push_back(world);
    }

    // 新外形上的规则子节点：拓扑不变时补上名称缺失的；拓扑变了时补上离保留子节点都不重合的。
    QSet<QString> existingNames;
    for (const gt::model::Subnode& subnode : node.subnodes) {
        existingNames.insert(subnode.name);
    }
    std::vector<QString> finalNames;
    std::vector<bool> claimed(node.subnodes.size(), false);
    for (const gt::model::Subnode& subnode : node.subnodes) {
        finalNames.push_back(subnode.name);
    }
    for (std::size_t anchor = 0; anchor < result.body.anchorNames.size(); ++anchor) {
        const QString& name = result.body.anchorNames[anchor];
        const gt::math::Vector3& point = result.body.anchorPoints[anchor];
        bool add = false;
        if (sameTopology) {
            add = !existingNames.contains(name);
        } else {
            add = true;
            for (std::size_t index = 0; index < node.subnodes.size() && add; ++index) {
                if (kept[index] && node.subnodes[index].active && (result.subnodeCoords[index] - point).norm() <= 10.0 * coincident) {
                    add = false;
                    // 保留下来的规则子节点与新外形的规则子节点重合：改用新名称，以后按名称对应。
                    if (generated.contains(node.subnodes[index].name) && !claimed[index]) {
                        claimed[index] = true;
                        finalNames[index] = name;
                    }
                }
            }
        }
        if (add) {
            gt::model::Subnode addition;
            addition.name = name;
            addition.preciseLocalCoord = point;
            addition.localCoord = toQ(point);
            addition.active = true;
            result.additions.push_back(addition);
        }
    }
    if (!sameTopology) {
        // 其余保留的子节点若与新外形的规则子节点重名，改名避开（否则以后按名称对应时会跳到那里）。
        QSet<QString> taken(result.body.anchorNames.begin(), result.body.anchorNames.end());
        for (std::size_t index = 0; index < node.subnodes.size(); ++index) {
            if (claimed[index] || !kept[index]) {
                continue;
            }
            if (taken.contains(finalNames[index])) {
                QString candidate = finalNames[index] + QStringLiteral("'");
                while (taken.contains(candidate)) {
                    candidate += QStringLiteral("'");
                }
                finalNames[index] = candidate;
            }
            taken.insert(finalNames[index]);
        }
        for (std::size_t index = 0; index < node.subnodes.size(); ++index) {
            if (finalNames[index] != node.subnodes[index].name) {
                result.renames.emplace_back(node.subnodes[index].id, finalNames[index]);
            }
        }
    }
    std::sort(result.projected.begin(), result.projected.end(),
              [](const BodySync::Moved& a, const BodySync::Moved& b) { return a.distance > b.distance; });
    return result;
}

} // namespace gt::geometry
