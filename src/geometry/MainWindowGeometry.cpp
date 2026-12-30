#include <QCoreApplication>
#include "MainWindow.h"

#include <QAbstractButton>
#include <QApplication>
#include <QJsonArray>
#include <QJsonDocument>
#include <QLineEdit>
#include <QScopedValueRollback>
#include <QTimer>
#include <QScopeGuard>
#include <QThreadPool>
#include "modelling/SolidFromMesh.h"
#include "ui/UiLanguage.h"
#include <QToolButton>
#include <algorithm>
#include <cmath>
#include <unordered_set>

#include "geometry/GeometryBodyLink.h"
#include "modelling/SolidModelingKernel.h"

// 主窗口与几何工作区的协作：几何实体就是结构模型中的刚体，几何的线是建模中的参考虚线、端点带单节点。
// 两边随时对应（reconcileGeometry）：几何改了重建刚体、增删刚体与端点单节点；刚体在建模中被移动、
// 镜像、复制、删除或改名后，几何实体随之改变。

namespace solid = gt::modelling::solid;
using gt::geometry::BodyLink;
using gt::geometry::GeometryWorkbench;
using gt::geometry::RigidTransform;

namespace {

const QString kPathEndsKey = QStringLiteral("pathEnds");

struct LinkedBody {
    int nodeId = 0;
    BodyLink link;
};

std::vector<LinkedBody> linkedBodies(const gt::model::GuiModel& model) {
    std::vector<LinkedBody> bodies;
    for (const gt::model::GeneralizedNode& node : model.generalizedNodes()) {
        BodyLink link;
        if (!node.geometryLink.isEmpty() && BodyLink::fromJson(node.geometryLink, &link)) {
            bodies.push_back({node.id, std::move(link)});
        }
    }
    return bodies;
}

double meshDiagonal(const gt::model::GeneralizedNode& node) {
    if (node.meshVertices.empty()) {
        return 1.0;
    }
    QVector3D minPoint = node.meshVertices.front();
    QVector3D maxPoint = node.meshVertices.front();
    for (const QVector3D& vertex : node.meshVertices) {
        for (int axis = 0; axis < 3; ++axis) {
            minPoint[axis] = std::min(minPoint[axis], vertex[axis]);
            maxPoint[axis] = std::max(maxPoint[axis], vertex[axis]);
        }
    }
    return std::max(1.0e-9, static_cast<double>((maxPoint - minPoint).length()));
}

double placementTolerance(const gt::model::GeneralizedNode& node) {
    return std::max(1.0e-9, 1.0e-6 * meshDiagonal(node));
}

// 刚体是否就在几何实体原处（几何工作区里由实体代表，不重复画外形）。
bool bodyInPlace(const gt::model::GeneralizedNode& node, const BodyLink& link) {
    RigidTransform transform;
    double residual = 0.0;
    return gt::geometry::recoverTransform(node, link, &transform, &residual) && gt::geometry::transformTrusted(node, residual)
           && transform.isIdentity(placementTolerance(node));
}

QString uniqueNodeName(const gt::model::GuiModel& model, const QString& base, int ignoreNodeId = 0) {
    const auto taken = [&](const QString& name) {
        return std::any_of(model.generalizedNodes().begin(), model.generalizedNodes().end(), [&](const gt::model::GeneralizedNode& node) {
            return node.id != ignoreNodeId && node.name == name;
        });
    };
    const QString trimmed = base.trimmed().isEmpty() ? QStringLiteral("刚体") : base.trimmed();
    if (!taken(trimmed)) {
        return trimmed;
    }
    for (int index = 2;; ++index) {
        const QString candidate = QStringLiteral("%1-%2").arg(trimmed).arg(index);
        if (!taken(candidate)) {
            return candidate;
        }
    }
}

QString uniqueObjectName(const GeometryWorkbench& workbench, const QString& base) {
    const auto taken = [&](const QString& name) {
        return std::any_of(workbench.objects().begin(), workbench.objects().end(),
                           [&](const GeometryWorkbench::WorkspaceObject& object) { return object.name == name; });
    };
    const QString trimmed = base.trimmed().isEmpty() ? QStringLiteral("实体") : base.trimmed();
    if (!taken(trimmed)) {
        return trimmed;
    }
    for (int index = 2;; ++index) {
        const QString candidate = QStringLiteral("%1-%2").arg(trimmed).arg(index);
        if (!taken(candidate)) {
            return candidate;
        }
    }
}

QString formatDistance(double value) {
    return QString::number(value, 'g', 4);
}

gt::math::Vector3 toVector3(const QVector3D& point) {
    return gt::math::Vector3(static_cast<double>(point.x()), static_cast<double>(point.y()), static_cast<double>(point.z()));
}

QVector3D toQ(const gt::math::Vector3& point) {
    return QVector3D(static_cast<float>(point.x()), static_cast<float>(point.y()), static_cast<float>(point.z()));
}

// 被单元、约束或荷载引用的子节点。
std::unordered_set<int> referencedSubnodes(const gt::model::GuiModel& model) {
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

// 路径端点单节点的关联：[[对象 id, 0 起点 / 1 终点], ...]
using PathEnd = QPair<int, int>;

QList<PathEnd> pathEndsOf(const QJsonObject& link) {
    QList<PathEnd> ends;
    for (const QJsonValue& value : link.value(kPathEndsKey).toArray()) {
        const QJsonArray pair = value.toArray();
        if (pair.size() == 2) {
            ends.push_back({pair.at(0).toInt(), pair.at(1).toInt()});
        }
    }
    return ends;
}

QJsonObject pathEndLink(const QList<PathEnd>& ends) {
    QJsonArray array;
    for (const PathEnd& end : ends) {
        array.append(QJsonArray{end.first, end.second});
    }
    return QJsonObject{{kPathEndsKey, array}};
}

// 点的网格索引：按容差找重合点。
class PointIndex {
public:
    explicit PointIndex(double tolerance) : tolerance_(tolerance), cell_(std::max(tolerance * 64.0, 1.0e-9)) {}

    void add(const QVector3D& point, int id) {
        cells_[key(cellOf(point.x()), cellOf(point.y()), cellOf(point.z()))].push_back({point, id});
    }

    // 容差内的点（返回其 id，没有返回 0）。
    int find(const QVector3D& point, int ignoreId = 0) const {
        const qint64 cx = cellOf(point.x());
        const qint64 cy = cellOf(point.y());
        const qint64 cz = cellOf(point.z());
        for (qint64 dx = -1; dx <= 1; ++dx) {
            for (qint64 dy = -1; dy <= 1; ++dy) {
                for (qint64 dz = -1; dz <= 1; ++dz) {
                    const auto it = cells_.constFind(key(cx + dx, cy + dy, cz + dz));
                    if (it == cells_.constEnd()) {
                        continue;
                    }
                    for (const auto& [candidate, id] : *it) {
                        if (id != ignoreId && static_cast<double>((candidate - point).length()) <= tolerance_) {
                            return id;
                        }
                    }
                }
            }
        }
        return 0;
    }

private:
    qint64 cellOf(float value) const { return static_cast<qint64>(std::floor(static_cast<double>(value) / cell_)); }
    static quint64 key(qint64 x, qint64 y, qint64 z) {
        return (static_cast<quint64>(x & 0x1FFFFF) << 42) | (static_cast<quint64>(y & 0x1FFFFF) << 21) | static_cast<quint64>(z & 0x1FFFFF);
    }

    double tolerance_;
    double cell_;
    QHash<quint64, std::vector<std::pair<QVector3D, int>>> cells_;
};

double pointSegmentDistance(const QVector3D& point, const QVector3D& a, const QVector3D& b) {
    const QVector3D ab = b - a;
    const float lengthSquared = ab.lengthSquared();
    if (lengthSquared <= 0.0f) {
        return static_cast<double>((point - a).length());
    }
    const float t = std::clamp(QVector3D::dotProduct(point - a, ab) / lengthSquared, 0.0f, 1.0f);
    return static_cast<double>((point - (a + ab * t)).length());
}

} // namespace

void MainWindow::setupGeometryWorkbench() {
    if (geometryWorkbench_ == nullptr) {
        return;
    }
    geometryWorkbench_->setDialogParent(this);
    registerAiGeometryBridge();
    geometryWorkbench_->setAiConnectionProvider([this]() {
        return gt::ai::ConnectionConfig{aiEndpointUrl(), aiApiKey(), aiModelName(), aiNativeToolCallsEnabled_};
    });
    geometryWorkbench_->setExternalSnapProvider([this]() { return geometrySnapCandidates(); });
    // 建模 AI 只读结构模型：结构页签里的选择随之带上（“这根梁”指的就是它）。
    geometryWorkbench_->setStructureProvider([this]() {
        gt::ai::StructureView view;
        view.model = &guiModel_;
        const QVector<int> subnodeIds = selectedSubnodeIds_.isEmpty() ? selectedTreeSubnodeIds() : selectedSubnodeIds_;
        view.selectedSubnodeIds = QSet<int>(subnodeIds.begin(), subnodeIds.end());
        const QVector<int> lineIds = aiSelectedLineElementIds();
        view.selectedLineElementIds = QSet<int>(lineIds.begin(), lineIds.end());
        const QVector<int> beamIds = aiSelectedBeamElementIds();
        view.selectedBeamElementIds = QSet<int>(beamIds.begin(), beamIds.end());
        return view;
    });
    // 几何与结构模型共用一条撤销链。
    geometryWorkbench_->setUndoHandlers([this]() { pushModellingUndoSnapshot(); }, [this]() { return undoModellingStep(); },
                                        [this]() { return redoModellingStep(); });
    connect(geometryWorkbench_, &GeometryWorkbench::objectsChanged, this, [this]() {
        if (geometryStateLoading_) {
            return;
        }
        projectDirty_ = true;
        updateProjectFileLabel();
        updateUtilityRailUi();
        scheduleGeometryReconcile();
    });
    connect(geometryWorkbench_, &GeometryWorkbench::rigidBodySettingsChanged, this, [this]() { scheduleGeometryReconcile(); });
    connect(geometryWorkbench_, &GeometryWorkbench::selectionChanged, this, [this]() {
        if (currentWorkspaceTab_ == GeometryTab) {
            refreshContextInspector();
            updateUtilityRailUi();
        }
    });
    connect(geometryWorkbench_, &GeometryWorkbench::activeCommandChanged, this, [this](const QString& commandKey) {
        for (auto it = geometryCommandButtons_.constBegin(); it != geometryCommandButtons_.constEnd(); ++it) {
            if (it.value() != nullptr && it.value()->isCheckable()) {
                it.value()->setChecked(it.key() == commandKey);
            }
        }
    });
}

void MainWindow::stripGeometryLinks(gt::model::GuiModel& model) {
    std::vector<int> ids;
    for (const gt::model::GeneralizedNode& node : model.generalizedNodes()) {
        if (!node.geometryLink.isEmpty()) {
            ids.push_back(node.id);
        }
    }
    for (int id : ids) {
        model.setGeometryLink(id, QJsonObject());
    }
}

void MainWindow::detachGeometryBodies() {
    if (geometryWorkbench_ == nullptr) {
        return;
    }
    // 替换结构模型时，旧模型的派生实体不能变成新模型中的独立刚体。
    QList<int> derived;
    for (const auto& object : geometryWorkbench_->objects()) {
        const auto* node = guiModel_.findGeneralizedNode(object.bodyNodeId);
        if (node && node->geometryLink.value(QStringLiteral("preserveAnchors")).toBool())
            derived.append(object.id);
        else
            geometryWorkbench_->setObjectBodyNode(object.id, 0);
    }
    if (!derived.isEmpty()) {
        geometryWorkbench_->removeObjectsExternally(derived);
        geometryWorkbench_->finishExternalChanges();
    }
    geometryMeshFailures_.clear();
    geometryBodyFailureKeys_.clear();
    scheduleGeometryReconcile();
}

std::vector<std::pair<QVector3D, QString>> MainWindow::geometrySnapCandidates() const {
    std::vector<std::pair<QVector3D, QString>> candidates;
    for (const gt::model::GeneralizedNode& node : guiModel_.generalizedNodes()) {
        for (const gt::model::Subnode& subnode : node.subnodes) {
            if (guiModel_.isInteractiveSubnode(subnode.id)) {
                candidates.emplace_back(subnode.localCoord, QStringLiteral("节点"));
            }
        }
    }
    return candidates;
}

void MainWindow::scheduleGeometryReconcile() {
    if (geometryWorkbench_ == nullptr || geometryReconcileQueued_ || geometryReconciling_) {
        return;
    }
    geometryReconcileQueued_ = true;
    QTimer::singleShot(0, this, [this]() {
        if (geometryReconcileQueued_) {
            reconcileGeometry();
        }
    });
}

void MainWindow::reconcileGeometry() {
    geometryReconcileQueued_ = false;
    if (geometryWorkbench_ == nullptr || geometryReconciling_ || geometryStateLoading_) {
        return;
    }
    if (constructionSimulationRunning()) {
        refreshGeometryDisplayState();
        return;
    }
    const bool anyLink = std::any_of(guiModel_.generalizedNodes().begin(), guiModel_.generalizedNodes().end(),
                                     [](const gt::model::GeneralizedNode& node) { return !node.geometryLink.isEmpty(); });
    if (currentWorkspaceTab_ != GeometryTab && geometryWorkbench_->isEmpty() && !anyLink) {
        geometryReferenceLines_.clear();
        refreshGeometryDisplayState();
        return;
    }
    QScopedValueRollback<bool> guard(geometryReconciling_, true);
    bool modelChanged = false;  // 结构有变（刚体增删、外形或子节点变了）
    bool linkChanged = false;   // 只改了关联或名称
    bool geometryChanged = false;
    bool bodiesRemoved = false;
    QStringList notes;

    const gt::geometry::RigidBodySettings settings = geometryWorkbench_->rigidBodySettings();
    const QJsonObject settingsJson = settings.toJson();

    // —— 1) 刚体按实体分组 ——
    QHash<int, std::vector<LinkedBody>> bodiesByObject;
    for (LinkedBody& linked : linkedBodies(guiModel_)) {
        if (linked.link.objectIds.size() != 1) {
            guiModel_.setGeometryLink(linked.nodeId, QJsonObject());  // 多个实体合成的旧刚体：脱离
            linkChanged = true;
            continue;
        }
        bodiesByObject[linked.link.objectIds.front()].push_back(std::move(linked));
    }

    const auto writeLink = [this](int nodeId, const BodyLink& link) { guiModel_.setGeometryLink(nodeId, link.toJson()); };

    // —— 2) 各实体与其刚体 ——
    QList<int> objectsToDelete;
    const std::vector<GeometryWorkbench::WorkspaceObject> objects = geometryWorkbench_->objects();
    for (const GeometryWorkbench::WorkspaceObject& object : objects) {
        if (object.shape.kind() != solid::ShapeKind::Solid) {
            continue;
        }
        std::vector<LinkedBody> bodies = bodiesByObject.take(object.id);
        if (bodies.empty()) {
            if (object.bodyNodeId > 0) {
                // 刚体在建模中被删除（或合并、变形后脱离）：实体随之删除。
                objectsToDelete.push_back(object.id);
                continue;
            }
            const QString failureKey = QStringLiteral("%1/%2").arg(object.revision).arg(QString::fromUtf8(QJsonDocument(settingsJson).toJson(QJsonDocument::Compact)));
            if (geometryBodyFailureKeys_.value(object.id) == failureKey) {
                continue;
            }
            gt::geometry::BuiltBody body = gt::geometry::buildBody(object.shape, settings, RigidTransform(), {object.id}, {object.revision});
            if (!body.ok()) {
                geometryBodyFailureKeys_.insert(object.id, failureKey);
                notes.push_back(QCoreApplication::translate("CGCS", "%1：无法生成刚体（%2）").arg(object.name, body.error));
                continue;
            }
            geometryBodyFailureKeys_.remove(object.id);
            std::vector<gt::model::Subnode> anchors;
            anchors.reserve(body.anchorPoints.size());
            for (std::size_t index = 0; index < body.anchorPoints.size(); ++index) {
                gt::model::Subnode anchor;
                anchor.name = body.anchorNames[index];
                anchor.preciseLocalCoord = body.anchorPoints[index];
                anchor.localCoord = toQ(anchor.preciseLocalCoord);
                anchor.active = true;
                anchors.push_back(anchor);
            }
            const QString name = uniqueNodeName(guiModel_, object.name);
            const int nodeId = guiModel_.addMeshSolidNode(name, QStringLiteral("Solid body"), body.vertices, body.faces, anchors, 0.0f,
                                                          object.density >= 0. ? object.density : settings.density, body.faceGroups);
            if (nodeId <= 0) {
                continue;
            }
            if (auto* created = guiModel_.findGeneralizedNodeMutable(nodeId)) {
                created->appearance = object.appearance;
                created->collision = object.collision;
            }
            body.link.name = name;
            writeLink(nodeId, body.link);
            geometryWorkbench_->setObjectBodyNode(object.id, nodeId);
            modelChanged = true;
            continue;
        }

        // 主刚体：实体记下的那个；没有时取在原处的那个。其余是建模中复制出来的。
        auto primaryIt = std::find_if(bodies.begin(), bodies.end(), [&](const LinkedBody& body) { return body.nodeId == object.bodyNodeId; });
        if (primaryIt == bodies.end()) {
            primaryIt = std::find_if(bodies.begin(), bodies.end(), [&](const LinkedBody& body) {
                const gt::model::GeneralizedNode* node = guiModel_.findGeneralizedNode(body.nodeId);
                return node != nullptr && bodyInPlace(*node, body.link);
            });
        }
        if (primaryIt == bodies.end()) {
            primaryIt = bodies.begin();
        }
        LinkedBody primary = std::move(*primaryIt);
        bodies.erase(primaryIt);
        if (object.bodyNodeId != primary.nodeId) {
            geometryWorkbench_->setObjectBodyNode(object.id, primary.nodeId);
            geometryChanged = true;
        }

        const gt::model::GeneralizedNode* node = guiModel_.findGeneralizedNode(primary.nodeId);
        RigidTransform transform;
        double residual = 0.0;
        if (node == nullptr || !gt::geometry::recoverTransform(*node, primary.link, &transform, &residual)
            || !gt::geometry::transformTrusted(*node, residual)) {
            // 刚体在建模中被变形（缩放等），再也对不上实体：成为独立刚体，实体删除。
            guiModel_.setGeometryLink(primary.nodeId, QJsonObject());
            linkChanged = true;
            objectsToDelete.push_back(object.id);
            if (node != nullptr) {
                notes.push_back(QCoreApplication::translate("CGCS", "%1 在结构页被变形，已成为独立刚体，对应的几何实体已删除。").arg(node->name));
            }
        } else {
            BodyLink link = primary.link;
            // a) 实体改过或刚体设置变了：按新外形重建刚体，子节点映射到新外形上。
            if (link.revisions.value(0) != object.revision || link.settings.toJson() != settingsJson) {
                const solid::Shape oldShape = geometryWorkbench_->shapeAtRevision(object.id, link.revisions.value(0));
                const double previousDensity = link.settings.density;
                gt::geometry::BodySync sync = gt::geometry::syncBody(guiModel_, *node, link, oldShape, object.shape, {object.revision}, settings);
                QString error;
                if (!sync.ok()) {
                    notes.push_back(QCoreApplication::translate("CGCS", "%1：刚体未能更新（%2）").arg(node->name, sync.error));
                } else {
                    sync.body.link.name = link.name;
                    if (guiModel_.replaceMeshSolidGeometry(sync.nodeId, sync.body.vertices, sync.body.faces, sync.body.faceGroups,
                                                           sync.subnodeCoords, sync.additions, sync.deactivateIds, sync.body.link.toJson(),
                                                           &error)) {
                        modelChanged = true;
                        for (const auto& [subnodeId, newName] : sync.renames) {
                            const gt::model::GeneralizedNode* owner = guiModel_.findGeneralizedNode(sync.nodeId);
                            for (const gt::model::Subnode& subnode : owner->subnodes) {
                                if (subnode.id == subnodeId) {
                                    guiModel_.updateSubnode(subnodeId, newName, subnode.preciseLocalCoord, subnode.active);
                                    break;
                                }
                            }
                        }
                        if (!link.preserveAnchors && std::abs(node->density - previousDensity) < 1.0e-12 && std::abs(settings.density - previousDensity) > 1.0e-12) {
                            guiModel_.setGeneralizedNodeDensity(sync.nodeId, settings.density);
                        }
                        for (const gt::geometry::BodySync::Moved& moved : sync.projected) {
                            notes.push_back(QCoreApplication::translate("CGCS", "%1 / %2（连有单元、约束或荷载）移到新外形上最近的位置，移动 %3 m")
                                                .arg(sync.nodeName,
                                                     moved.name.isEmpty() ? QStringLiteral("#%1").arg(moved.subnodeId) : moved.name,
                                                     formatDistance(moved.distance)));
                        }
                        link = sync.body.link;
                    } else {
                        notes.push_back(QCoreApplication::translate("CGCS", "%1：刚体未能更新（%2）").arg(sync.nodeName, error));
                    }
                }
            }
            node = guiModel_.findGeneralizedNode(primary.nodeId);
            // b) 刚体在建模中被移动、旋转或镜像：实体随之变换，刚体回到“在原处”。
            if (gt::geometry::recoverTransform(*node, link, &transform, &residual) && gt::geometry::transformTrusted(*node, residual)
                && !transform.isIdentity(placementTolerance(*node))) {
                const GeometryWorkbench::WorkspaceObject* current = geometryWorkbench_->findObject(object.id);
                const solid::Result moved = solid::transformedRigid(current->shape, transform.rotation, transform.translation);
                if (moved.ok()) {
                    const qint64 revision = geometryWorkbench_->replaceObjectShape(object.id, moved.shape);
                    link.rebase(*node, object.id, revision);
                    writeLink(node->id, link);
                    geometryChanged = true;
                    linkChanged = true;
                } else {
                    notes.push_back(QCoreApplication::translate("CGCS", "%1：几何实体未能随刚体移动（%2）").arg(object.name, moved.error));
                }
            }
            // c) 名称：几何里改了名，刚体跟着改；建模里改了名，实体跟着改。
            node = guiModel_.findGeneralizedNode(primary.nodeId);
            const GeometryWorkbench::WorkspaceObject* current = geometryWorkbench_->findObject(object.id);
            QString agreed = current->name;
            if (node->name != current->name) {
                if (!link.name.isEmpty() && node->name != link.name) {
                    // 建模里改了名
                    const QString objectName = uniqueObjectName(*geometryWorkbench_, node->name);
                    if (objectName != current->name) {
                        geometryWorkbench_->renameObject(object.id, objectName);
                        geometryChanged = true;
                    }
                    agreed = node->name;
                } else {
                    // 几何里改了名（刚体名与别的节点重名时加后缀）
                    const QString nodeName = uniqueNodeName(guiModel_, current->name, node->id);
                    if (nodeName != node->name) {
                        guiModel_.findGeneralizedNodeMutable(node->id)->name = nodeName;
                        linkChanged = true;
                    }
                    agreed = nodeName;
                }
            }
            if (link.name != agreed) {
                link.name = agreed;
                writeLink(node->id, link);
                linkChanged = true;
            }
        }

        // 复制出来的刚体：各自成为新的几何实体。
        for (LinkedBody& copy : bodies) {
            const gt::model::GeneralizedNode* copyNode = guiModel_.findGeneralizedNode(copy.nodeId);
            RigidTransform copyTransform;
            double copyResidual = 0.0;
            if (copyNode == nullptr || !gt::geometry::recoverTransform(*copyNode, copy.link, &copyTransform, &copyResidual)
                || !gt::geometry::transformTrusted(*copyNode, copyResidual)) {
                guiModel_.setGeometryLink(copy.nodeId, QJsonObject());
                linkChanged = true;
                continue;
            }
            solid::Shape base = geometryWorkbench_->shapeAtRevision(object.id, copy.link.revisions.value(0));
            if (base.isNull()) {
                base = object.shape;
            }
            const solid::Result moved = solid::transformedRigid(base, copyTransform.rotation, copyTransform.translation);
            if (!moved.ok()) {
                guiModel_.setGeometryLink(copy.nodeId, QJsonObject());
                linkChanged = true;
                notes.push_back(QCoreApplication::translate("CGCS", "%1：无法生成对应的几何实体（%2），已成为独立刚体。").arg(copyNode->name, moved.error));
                continue;
            }
            const int newId = geometryWorkbench_->addLinkedObject(moved.shape, uniqueObjectName(*geometryWorkbench_, copyNode->name));
            const GeometryWorkbench::WorkspaceObject* created = geometryWorkbench_->findObject(newId);
            BodyLink link = copy.link;
            link.rebase(*copyNode, newId, created->revision);
            link.name = created->name;
            if (copyNode->name != created->name) {
                guiModel_.findGeneralizedNodeMutable(copyNode->id)->name = uniqueNodeName(guiModel_, created->name, copyNode->id);
            }
            writeLink(copyNode->id, link);
            geometryWorkbench_->setObjectBodyNode(newId, copyNode->id);
            geometryChanged = true;
            linkChanged = true;
        }
    }

    // —— 3) 实体已在几何中删除的刚体：删除；连有单元等的子节点若落在别的刚体上（布尔并等）就移过去 ——
    if (!bodiesByObject.isEmpty()) {
        std::unordered_set<int> referenced = referencedSubnodes(guiModel_);
        struct Target {
            int nodeId = 0;
            solid::Shape shape;
        };
        std::vector<Target> targets;
        for (const GeometryWorkbench::WorkspaceObject& object : geometryWorkbench_->objects()) {
            if (object.shape.kind() == solid::ShapeKind::Solid && object.bodyNodeId > 0 && !objectsToDelete.contains(object.id)
                && guiModel_.findGeneralizedNode(object.bodyNodeId) != nullptr) {
                targets.push_back({object.bodyNodeId, object.shape});
            }
        }
        for (auto it = bodiesByObject.constBegin(); it != bodiesByObject.constEnd(); ++it) {
            for (const LinkedBody& removed : it.value()) {
                const gt::model::GeneralizedNode* node = guiModel_.findGeneralizedNode(removed.nodeId);
                if (node == nullptr) {
                    continue;
                }
                const QString removedName = node->name;
                const double tolerance = std::max(1.0e-6, 1.0e-5 * meshDiagonal(*node));
                QHash<int, std::vector<int>> transfers;
                int lost = 0;
                for (const gt::model::Subnode& subnode : node->subnodes) {
                    if (!subnode.active || !referenced.contains(subnode.id)) {
                        continue;
                    }
                    const auto target = std::find_if(targets.begin(), targets.end(), [&](const Target& candidate) {
                        return solid::containsPoint(candidate.shape, subnode.localCoord, tolerance);
                    });
                    if (target == targets.end()) {
                        ++lost;
                    } else {
                        transfers[target->nodeId].push_back(subnode.id);
                    }
                }
                for (auto transfer = transfers.constBegin(); transfer != transfers.constEnd(); ++transfer) {
                    const gt::model::GeneralizedNode* targetNode = guiModel_.findGeneralizedNode(transfer.key());
                    BodyLink targetLink;
                    BodyLink::fromJson(targetNode->geometryLink, &targetLink);
                    const QSet<QString> generated(targetLink.generatedNames.begin(), targetLink.generatedNames.end());
                    // 与目标刚体上未连接的规则子节点重合：接过它的名称（以后按名称对应），去掉那个。
                    std::vector<std::pair<int, QString>> renames;
                    std::vector<int> replacedIds;
                    for (int subnodeId : transfer.value()) {
                        const gt::model::Subnode* moving = nullptr;
                        for (const gt::model::Subnode& subnode : guiModel_.findGeneralizedNode(removed.nodeId)->subnodes) {
                            if (subnode.id == subnodeId) {
                                moving = &subnode;
                            }
                        }
                        if (moving == nullptr) {
                            continue;
                        }
                        QString newName = moving->name;
                        for (const gt::model::Subnode& candidate : targetNode->subnodes) {
                            if (candidate.active && generated.contains(candidate.name) && !referenced.contains(candidate.id)
                                && (candidate.preciseLocalCoord - moving->preciseLocalCoord).norm() <= tolerance
                                && std::find(replacedIds.begin(), replacedIds.end(), candidate.id) == replacedIds.end()) {
                                newName = candidate.name;
                                replacedIds.push_back(candidate.id);
                                break;
                            }
                        }
                        if (newName == moving->name && generated.contains(newName)) {
                            while (generated.contains(newName)) {
                                newName += QStringLiteral("'");
                            }
                        }
                        if (newName != moving->name) {
                            renames.emplace_back(subnodeId, newName);
                        }
                    }
                    guiModel_.transferSubnodes(removed.nodeId, transfer.key(), transfer.value());
                    for (int replacedId : replacedIds) {
                        guiModel_.removeSubnode(replacedId);
                    }
                    for (const auto& [subnodeId, newName] : renames) {
                        for (const gt::model::Subnode& subnode : guiModel_.findGeneralizedNode(transfer.key())->subnodes) {
                            if (subnode.id == subnodeId) {
                                guiModel_.updateSubnode(subnodeId, newName, subnode.preciseLocalCoord, subnode.active);
                                break;
                            }
                        }
                    }
                }
                guiModel_.removeGeneralizedNode(removed.nodeId);
                modelChanged = true;
                bodiesRemoved = true;
                if (lost > 0) {
                    notes.push_back(QCoreApplication::translate("CGCS", "%1 已删除，连在其上的单元、约束与荷载一并删除。").arg(removedName));
                }
            }
        }
    }

    // —— 4) 刚体在建模中被删除的实体 ——
    if (!objectsToDelete.isEmpty()) {
        geometryWorkbench_->removeObjectsExternally(objectsToDelete);
        geometryChanged = true;
    }

    // —— 5) 路径端点的单节点 ——
    if (reconcileGeometryPathNodes()) {
        modelChanged = true;
        bodiesRemoved = true;  // 可能删了单节点
    }

    if (geometryChanged) {
        geometryWorkbench_->finishExternalChanges();
    }
    if (modelChanged || linkChanged) {
        if (modelChanged) {
            pendingModellingMutationResultClear_ =
                pendingModellingMutationResultClear_ || hasAnyDesignResultData() || hasAnyAnalysisResultData();
        }
        if (bodiesRemoved) {
            clearViewportSelection();
        }
        refreshModelTreeView();
        refreshSceneModelBindings();
        markProjectDirty();
    }
    for (const QString& note : notes) {
        geometryWorkbench_->appendCommandLog(note, true);
    }
    // 已删除或脱离的关联先由上面的双向同步处理，避免把删除操作误判为新建。
    if (currentWorkspaceTab_ == GeometryTab) ensureRigidBodyGeometry();
    computeGeometryReferenceLines();
    refreshGeometryDisplayState();
    geometryWorkbench_->invalidateExternalSnaps();
}

bool MainWindow::reconcileGeometryPathNodes() {
    struct EndPoint {
        PathEnd key;
        QVector3D point;
        QString name;
    };
    std::vector<EndPoint> ends;
    QHash<PathEnd, QVector3D> endPoints;
    double scale = 1.0;
    for (const GeometryWorkbench::WorkspaceObject& object : geometryWorkbench_->objects()) {
        QVector3D start;
        QVector3D end;
        if (object.shape.kind() != solid::ShapeKind::Path || !solid::pathEnds(object.shape, &start, &end)) {
            continue;
        }
        ends.push_back({{object.id, 0}, start, QCoreApplication::translate("CGCS", "%1-起点").arg(object.name)});
        ends.push_back({{object.id, 1}, end, QCoreApplication::translate("CGCS", "%1-终点").arg(object.name)});
        endPoints.insert({object.id, 0}, start);
        endPoints.insert({object.id, 1}, end);
        for (const QVector3D& point : {start, end}) {
            scale = std::max({scale, std::abs(static_cast<double>(point.x())), std::abs(static_cast<double>(point.y())),
                              std::abs(static_cast<double>(point.z()))});
        }
    }
    struct AutoNode {
        int nodeId = 0;
        QList<PathEnd> ends;
        QVector3D position;
    };
    std::vector<AutoNode> autos;
    for (const gt::model::GeneralizedNode& node : guiModel_.generalizedNodes()) {
        if (node.geometryLink.contains(kPathEndsKey) && node.subnodes.size() == 1) {
            autos.push_back({node.id, pathEndsOf(node.geometryLink), node.subnodes.front().localCoord});
        }
    }
    if (ends.empty() && autos.empty()) {
        return false;
    }
    const double tolerance = 1.0e-5 * scale;
    const std::unordered_set<int> referenced = referencedSubnodes(guiModel_);
    const auto isReferenced = [&](int nodeId) {
        const gt::model::GeneralizedNode* node = guiModel_.findGeneralizedNode(nodeId);
        return node != nullptr && !node->subnodes.empty() && referenced.contains(node->subnodes.front().id);
    };
    bool changed = false;
    QSet<int> autoIds;
    for (const AutoNode& node : autos) {
        autoIds.insert(node.nodeId);
    }
    // 其他节点与刚体子节点（端点落在这些点上就不另加单节点）。
    PointIndex others(tolerance);
    for (const gt::model::GeneralizedNode& node : guiModel_.generalizedNodes()) {
        if (autoIds.contains(node.id)) {
            continue;
        }
        for (const gt::model::Subnode& subnode : node.subnodes) {
            if (subnode.active) {
                others.add(subnode.localCoord, node.id);
            }
        }
    }

    // 1) 已有的端点单节点：跟着端点移动；端点都没了就删（连了单元的留下，成为普通节点）。
    QSet<PathEnd> claimed;
    std::vector<AutoNode> kept;
    for (AutoNode& node : autos) {
        QList<PathEnd> alive;
        bool hasTarget = false;
        QVector3D target;
        for (const PathEnd& end : node.ends) {
            const auto it = endPoints.constFind(end);
            if (it == endPoints.constEnd()) {
                continue;
            }
            if (!hasTarget) {
                target = it.value();
                hasTarget = true;
                alive.push_back(end);
            } else if (static_cast<double>((it.value() - target).length()) <= tolerance) {
                alive.push_back(end);
            }
        }
        const bool used = isReferenced(node.nodeId);
        if (!hasTarget || (!used && others.find(target) != 0)) {
            // 路径删了，或端点落到了别的节点/刚体子节点上（已有连接点）。
            if (used) {
                guiModel_.setGeometryLink(node.nodeId, QJsonObject());
            } else {
                guiModel_.removeGeneralizedNode(node.nodeId);
            }
            changed = true;
            continue;
        }
        if (static_cast<double>((node.position - target).length()) > tolerance) {
            guiModel_.setGeneralizedNodeWorldCoordsPrecise(node.nodeId, {toVector3(target)});
            node.position = target;
            changed = true;
        }
        if (alive != node.ends) {
            node.ends = alive;
            guiModel_.setGeometryLink(node.nodeId, pathEndLink(alive));
            changed = true;
        }
        for (const PathEnd& end : alive) {
            claimed.insert(end);
        }
        kept.push_back(node);
    }

    // 2) 还没有单节点的端点：落在已有端点单节点上就并入；落在别的节点或刚体子节点上就不加；否则新建。
    for (const EndPoint& end : ends) {
        if (claimed.contains(end.key)) {
            continue;
        }
        const auto shared = std::find_if(kept.begin(), kept.end(), [&](const AutoNode& node) {
            return static_cast<double>((node.position - end.point).length()) <= tolerance;
        });
        if (shared != kept.end()) {
            shared->ends.push_back(end.key);
            guiModel_.setGeometryLink(shared->nodeId, pathEndLink(shared->ends));
            claimed.insert(end.key);
            changed = true;
            continue;
        }
        if (others.find(end.point) != 0) {
            continue;
        }
        const int nodeId = guiModel_.addSingleNodePrecise(uniqueNodeName(guiModel_, end.name), toVector3(end.point));
        if (nodeId <= 0) {
            continue;
        }
        guiModel_.setGeometryLink(nodeId, pathEndLink({end.key}));
        kept.push_back({nodeId, {end.key}, end.point});
        claimed.insert(end.key);
        changed = true;
    }
    return changed;
}

void MainWindow::computeGeometryReferenceLines() {
    geometryReferenceLines_.clear();
    if (geometryWorkbench_ == nullptr) {
        return;
    }
    // 线对象（路径与轮廓边界）的折线。
    std::vector<std::vector<QVector3D>> polylines;
    QSet<QPair<int, qint64>> live;
    double scale = 1.0;
    for (const GeometryWorkbench::WorkspaceObject& object : geometryWorkbench_->objects()) {
        if (!object.visible || (object.shape.kind() != solid::ShapeKind::Path && object.shape.kind() != solid::ShapeKind::Profile)) {
            continue;
        }
        const QPair<int, qint64> key(object.id, object.revision);
        live.insert(key);
        auto it = geometryWireCache_.find(key);
        if (it == geometryWireCache_.end()) {
            it = geometryWireCache_.insert(key, solid::wireframe(object.shape));
        }
        for (const std::vector<QVector3D>& polyline : it.value()) {
            if (polyline.size() >= 2) {
                polylines.push_back(polyline);
                for (const QVector3D& point : polyline) {
                    scale = std::max({scale, std::abs(static_cast<double>(point.x())), std::abs(static_cast<double>(point.y())),
                                      std::abs(static_cast<double>(point.z()))});
                }
            }
        }
    }
    for (auto it = geometryWireCache_.begin(); it != geometryWireCache_.end();) {
        it = live.contains(it.key()) ? std::next(it) : geometryWireCache_.erase(it);
    }
    if (polylines.empty()) {
        return;
    }
    // 两端点的单元（索、杆、梁）的线段。
    QHash<int, QVector3D> coords;
    for (const gt::model::GeneralizedNode& node : guiModel_.generalizedNodes()) {
        for (const gt::model::Subnode& subnode : node.subnodes) {
            coords.insert(subnode.id, subnode.localCoord);
        }
    }
    std::vector<std::pair<QVector3D, QVector3D>> segments;
    for (const auto& element : guiModel_.elements()) {
        if (element.subnodeIds.size() == 2 && coords.contains(element.subnodeIds[0]) && coords.contains(element.subnodeIds[1])) {
            segments.emplace_back(coords.value(element.subnodeIds[0]), coords.value(element.subnodeIds[1]));
        }
    }
    for (const auto& beam : guiModel_.beamElements()) {
        if (coords.contains(beam.startSubnodeId) && coords.contains(beam.endSubnodeId)) {
            segments.emplace_back(coords.value(beam.startSubnodeId), coords.value(beam.endSubnodeId));
        }
    }
    // 一条棱边上的采样点都落在某个单元上（容差取棱长的 1%）就算已建了单元，不再画参考线。
    for (std::vector<QVector3D>& polyline : polylines) {
        double length = 0.0;
        QVector3D minPoint = polyline.front();
        QVector3D maxPoint = polyline.front();
        for (std::size_t index = 0; index < polyline.size(); ++index) {
            if (index > 0) {
                length += static_cast<double>((polyline[index] - polyline[index - 1]).length());
            }
            for (int axis = 0; axis < 3; ++axis) {
                minPoint[axis] = std::min(minPoint[axis], polyline[index][axis]);
                maxPoint[axis] = std::max(maxPoint[axis], polyline[index][axis]);
            }
        }
        const double tolerance = std::max(1.0e-5 * scale, 0.01 * length);
        std::vector<const std::pair<QVector3D, QVector3D>*> nearby;
        for (const auto& segment : segments) {
            bool overlaps = true;
            for (int axis = 0; axis < 3 && overlaps; ++axis) {
                const double low = std::min(segment.first[axis], segment.second[axis]);
                const double high = std::max(segment.first[axis], segment.second[axis]);
                overlaps = high >= minPoint[axis] - tolerance && low <= maxPoint[axis] + tolerance;
            }
            if (overlaps) {
                nearby.push_back(&segment);
            }
        }
        const auto covered = [&](const QVector3D& point) {
            return std::any_of(nearby.begin(), nearby.end(), [&](const std::pair<QVector3D, QVector3D>* segment) {
                return pointSegmentDistance(point, segment->first, segment->second) <= tolerance;
            });
        };
        bool allCovered = !nearby.empty();
        for (std::size_t index = 1; index < polyline.size() && allCovered; ++index) {
            for (float t : {0.0f, 0.25f, 0.5f, 0.75f, 1.0f}) {
                if (!covered(polyline[index - 1] + (polyline[index] - polyline[index - 1]) * t)) {
                    allCovered = false;
                    break;
                }
            }
        }
        if (!allCovered) {
            geometryReferenceLines_.push_back(std::move(polyline));
        }
    }
}

void MainWindow::refreshGeometryDisplayState() {
    geometryHiddenOwnerIds_.clear();
    geometryHiddenSubnodeOwnerIds_.clear();
    if (geometryWorkbench_ != nullptr) {
        geometryWorkbench_->refreshRetainedMeshes(currentWorkspaceTab_ == GeometryTab ? &guiModel_ : nullptr);
        geometryWorkbench_->refreshBodyProperties(guiModel_);
        for (const LinkedBody& linked : linkedBodies(guiModel_)) {
            const gt::model::GeneralizedNode* node = guiModel_.findGeneralizedNode(linked.nodeId);
            const GeometryWorkbench::WorkspaceObject* object =
                linked.link.objectIds.size() == 1 ? geometryWorkbench_->findObject(linked.link.objectIds.front()) : nullptr;
            if (node == nullptr || object == nullptr || object->shape.kind() != solid::ShapeKind::Solid || !bodyInPlace(*node, linked.link)) {
                continue;
            }
            geometryHiddenOwnerIds_.insert(node->id);
            if (!object->visible) {
                geometryHiddenSubnodeOwnerIds_.insert(node->id);
            }
        }
    }
    if (viewport_ != nullptr) {
        const bool geometryTab = currentWorkspaceTab_ == GeometryTab;
        viewport_->setHiddenOwnerIds(geometryTab ? geometryHiddenOwnerIds_ : QSet<int>{},
                                     geometryTab ? geometryHiddenSubnodeOwnerIds_ : QSet<int>{});
        viewport_->setReferenceLines(currentWorkspaceTab_ == ModellingTab ? geometryReferenceLines_ : std::vector<std::vector<QVector3D>>{});
    }
}

void MainWindow::ensureRigidBodyGeometry() {
    // 按需构造可编辑外形。只在几何页补齐，打开工程做分析时不额外构造 B-rep。
    struct Pending {
        const gt::model::GeneralizedNode* node;
        solid::Result result;
    };
    const auto fingerprint = [](const gt::model::GeneralizedNode& node) {
        size_t key = qHashMulti(0, node.meshVertices.size(), node.meshFaces.size());
        for (const auto& v : node.meshVertices) key = qHashMulti(key, v.x(), v.y(), v.z());
        for (const auto& f : node.meshFaces) key = qHashMulti(key, f[0], f[1], f[2]);
        return key;
    };
    std::vector<Pending> pending;
    for (const auto& node : guiModel_.generalizedNodes()) {
        if (!node.geometryLink.isEmpty() || node.meshVertices.empty() || node.meshFaces.empty()) continue;
        const auto failed = geometryMeshFailures_.constFind(node.id);
        if (failed != geometryMeshFailures_.cend() && *failed == fingerprint(node)) continue;
        pending.push_back({&node, {}});
    }
    if (pending.empty()) return;

    QApplication::setOverrideCursor(Qt::WaitCursor);
    const auto restore = qScopeGuard([] { QApplication::restoreOverrideCursor(); });
    // 独立网格可同时转换。等全部完成后，按结构节点顺序在主线程分配对象 ID。
    auto convert = [](Pending& item) {
        item.result = solid::solidFromMesh(item.node->meshVertices, item.node->meshFaces);
    };
    if (pending.size() == 1) {
        convert(pending.front());
    } else {
        QThreadPool pool;
        pool.setMaxThreadCount(std::clamp(pool.maxThreadCount(), 1, 4));
        for (auto& item : pending) pool.start([&item, convert] { convert(item); });
        pool.waitForDone();
    }

    const auto settings = geometryWorkbench_->rigidBodySettings();
    bool added = false;
    for (const auto& item : pending) {
        const auto& node = *item.node;
        if (!item.result.ok()) {
            geometryMeshFailures_.insert(node.id, fingerprint(node));
            const auto note = gt::ui::isEnglish()
                ? QStringLiteral("%1 · Kept the original mesh (%2)")
                : QStringLiteral("%1 · 保留原网格（%2）");
            geometryWorkbench_->appendCommandLog(note.arg(node.name, item.result.error), true);
            continue;
        }
        geometryMeshFailures_.remove(node.id);
        const int id = geometryWorkbench_->addLinkedObject(item.result.shape, node.name);
        BodyLink link;
        link.preserveAnchors = true;
        link.settings = settings;
        link.name = node.name;
        link.rebase(node, id, geometryWorkbench_->findObject(id)->revision);
        guiModel_.setGeometryLink(node.id, link.toJson());
        geometryWorkbench_->setObjectBodyNode(id, node.id);
        added = true;
    }
    if (added) {
        // 初次显示只补齐编辑数据，不改结构网格、选择、撤销栈或求解结果。
        QScopedValueRollback<bool> loading(geometryStateLoading_, true);
        geometryWorkbench_->beginDeferredRefresh();
        geometryWorkbench_->refreshBodyProperties(guiModel_);
        geometryWorkbench_->finishExternalChanges();
        geometryWorkbench_->endDeferredRefresh();
        updateUtilityRailUi();
    }
}

void MainWindow::editBodyInGeometry(int nodeId) {
    if (!geometryWorkbench_ || !guiModel_.findGeneralizedNode(nodeId)) return;
    if (currentWorkspaceTab_ != GeometryTab) handleWorkspaceTabChanged(GeometryTab);
    else reconcileGeometry();
    const auto* node = guiModel_.findGeneralizedNode(nodeId);
    BodyLink link;
    if (!node) return;
    if (!BodyLink::fromJson(node->geometryLink, &link)) {
        const int id = gt::geometry::GeometryViewLayer::retainedMeshId(nodeId);
        if (!geometryWorkbench_->findObject(id)) return;
        link.objectIds = {id};
    }
    geometryWorkbench_->setSelectedObjectIds(link.objectIds);
    geometryWorkbench_->applyViewPreset(QStringLiteral("fit"));
}
