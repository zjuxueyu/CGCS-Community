#include "managers/SubnodeEditManager.h"

#include <QGuiApplication>
#include <QMessageBox>
#include <QStringList>
#include <QTimer>
#include <algorithm>
#include <cmath>
#include <unordered_map>

#include "SceneViewportWidget.h"
#include "dialogs/SubnodeEditorDialog.h"
#include "model/GuiModel.h"
#include "modelling/PlacementSnapService.h"
#include "ui/ChineseLocalization.h"
#include "ui/UiHelpers.h"

namespace {

QString formatNumber(double value) {
    return QString::number(std::abs(value) < 5.0e-7 ? 0.0 : value, 'g', 7);
}

QString formatPoint(const QVector3D& point) {
    return QStringLiteral("(%1, %2, %3)").arg(formatNumber(point.x()), formatNumber(point.y()), formatNumber(point.z()));
}

QString kindDisplayName(const QString& kind) {
    static const QHash<QString, QString> names = {
        {QStringLiteral("Ring"), QStringLiteral("圆环")},
        {QStringLiteral("Triangle Plate"), QStringLiteral("三角板")},
        {QStringLiteral("Cuboid"), QStringLiteral("长方体")},
        {QStringLiteral("Prism"), QStringLiteral("棱柱")},
        {QStringLiteral("Frustum"), QStringLiteral("棱台")},
        {QStringLiteral("Pyramid"), QStringLiteral("棱锥")},
        {QStringLiteral("Cylinder"), QStringLiteral("圆柱")},
        {QStringLiteral("Cone"), QStringLiteral("圆锥")},
        {QStringLiteral("Sphere"), QStringLiteral("球体")},
        {QStringLiteral("Torus"), QStringLiteral("圆环体")},
        {QStringLiteral("Tube"), QStringLiteral("圆管")},
        {QStringLiteral("Wedge"), QStringLiteral("楔体")},
        {QStringLiteral("Ellipsoid"), QStringLiteral("椭球")},
        {QStringLiteral("Hemisphere"), QStringLiteral("半球")},
        {QStringLiteral("Capsule"), QStringLiteral("胶囊体")},
        {QStringLiteral("Polyhedron"), QStringLiteral("正多面体")},
        {QStringLiteral("Solid body"), QStringLiteral("实体刚体")},
        {QStringLiteral("Rigid body"), QStringLiteral("CAD 刚体")},
        {QStringLiteral("STL"), QStringLiteral("STL 刚体")},
        {QStringLiteral("Merged Rigid Body"), QStringLiteral("合并刚体")},
    };
    return names.value(kind.trimmed(), kind.trimmed());
}

// 每个子节点被单元、约束、荷载引用的次数（一次遍历）。
std::unordered_map<int, int> dependencyCounts(const gt::model::GuiModel& model) {
    std::unordered_map<int, int> counts;
    const auto add = [&counts](const std::vector<int>& ids) {
        for (int id : ids) {
            ++counts[id];
        }
    };
    for (const auto& element : model.elements()) {
        add(element.subnodeIds);
    }
    for (const auto& beam : model.beamElements()) {
        ++counts[beam.startSubnodeId];
        ++counts[beam.endSubnodeId];
    }
    for (const auto& superElement : model.superElements()) {
        add(superElement.subnodeIds);
    }
    for (const auto& constraint : model.constraints()) {
        add(constraint.subnodeIds);
    }
    for (const auto& load : model.loads()) {
        ++counts[load.targetSubnodeId];
    }
    for (const auto& load : model.surfaceLoads()) {
        add(load.targetSubnodeIds);
    }
    return counts;
}

} // namespace

SubnodeEditManager::SubnodeEditManager(gt::model::GuiModel& guiModel,
                                       SceneViewportWidget* viewport,
                                       QWidget* ownerWidget,
                                       Callbacks callbacks)
    : QObject(ownerWidget)
    , guiModel_(guiModel)
    , viewport_(viewport)
    , ownerWidget_(ownerWidget)
    , callbacks_(std::move(callbacks)) {
    if (viewport_ != nullptr) {
        connect(viewport_, &SceneViewportWidget::placementHovered, this, &SubnodeEditManager::handleHovered);
        connect(viewport_, &SceneViewportWidget::placementClicked, this, &SubnodeEditManager::handleClicked);
        connect(viewport_, &SceneViewportWidget::pickModeEnded, this, &SubnodeEditManager::handlePickModeEnded);
        connect(viewport_, &SceneViewportWidget::ownerPicked, this, &SubnodeEditManager::handleOwnerPicked);
    }
}

SubnodeEditManager::~SubnodeEditManager() {
    close();
    if (dialog_ != nullptr) {
        delete dialog_;
    }
}

SubnodeEditorDialog* SubnodeEditManager::dialog() const {
    return dialog_.data();
}

bool SubnodeEditManager::isOpen() const noexcept {
    return dialog_ != nullptr && dialog_->isVisible();
}

void SubnodeEditManager::open(int nodeId) {
    if (dialog_ == nullptr) {
        dialog_ = new SubnodeEditorDialog(ownerWidget_);
        connect(dialog_, &SubnodeEditorDialog::bodyChanged, this, [this](int id) { setTarget(id); });
        connect(dialog_, &SubnodeEditorDialog::pickBodyRequested, this, [this]() {
            if (viewport_ == nullptr) {
                return;
            }
            pickingOwner_ = true;
            changingMode_ = true;
            viewport_->beginOwnerPick(QStringLiteral("单击要编辑子节点的刚体"));
            changingMode_ = false;
            dialog_->setStatus(QStringLiteral("在绘图区单击一个刚体……"));
        });
        connect(dialog_, &SubnodeEditorDialog::modeChanged, this, [this]() { syncViewportMode(); });
        connect(dialog_, &SubnodeEditorDialog::snapOptionsChanged, this, [this]() { syncViewportMode(); });
        connect(dialog_, &SubnodeEditorDialog::selectionChanged, this, [this]() { rebuildMarkers(); });
        connect(dialog_, &SubnodeEditorDialog::deactivateRequested, this, [this]() { setSelectedActive(false); });
        connect(dialog_, &SubnodeEditorDialog::activateRequested, this, [this]() { setSelectedActive(true); });
        connect(dialog_, &SubnodeEditorDialog::removeRequested, this, [this]() { removeSelected(); });
        connect(dialog_, &SubnodeEditorDialog::addAtCoordinateRequested, this, [this]() {
            if (dialog_ != nullptr) {
                addSubnodeAt(dialog_->coordinate());
            }
        });
        connect(dialog_, &QDialog::finished, this, [this](int) { close(); });
    }
    QString reason;
    targetId_ = nodeId > 0 && guiModel_.canEditSubnodesOf(nodeId, &reason) ? nodeId : 0;
    dialog_->show();
    dialog_->raise();
    dialog_->activateWindow();
    refreshDialog();
    if (nodeId > 0 && targetId_ == 0) {
        dialog_->setStatus(reason);
    }
    syncViewportMode();
}

void SubnodeEditManager::close() {
    pickingOwner_ = false;
    if (viewport_ != nullptr) {
        viewport_->setHighlightedOwnerIds({});
        if (viewport_->pickMode() == SceneViewportWidget::PickMode::Placement && targetId_ > 0) {
            changingMode_ = true;
            viewport_->setPlacementPreview(SceneViewportWidget::PlacementPreview{});
            viewport_->endPickMode();
            changingMode_ = false;
        }
    }
    targetId_ = 0;
    if (dialog_ != nullptr && dialog_->isVisible()) {
        dialog_->hide();
    }
    if (callbacks_.clearStatusText) {
        callbacks_.clearStatusText();
    }
}

bool SubnodeEditManager::handleEscape() {
    if (!isOpen()) {
        return false;
    }
    if (pickingOwner_) {
        pickingOwner_ = false;
        syncViewportMode();
        return true;
    }
    close();
    return true;
}

void SubnodeEditManager::setTarget(int nodeId) {
    QString reason;
    if (nodeId > 0 && !guiModel_.canEditSubnodesOf(nodeId, &reason)) {
        if (dialog_ != nullptr) {
            dialog_->setStatus(reason);
        }
        return;
    }
    targetId_ = nodeId;
    if (dialog_ != nullptr) {
        dialog_->setSelectedSubnodeIds({});
    }
    refreshDialog();
    syncViewportMode();
}

void SubnodeEditManager::refreshFromModel() {
    if (!isOpen() || refreshing_) {
        return;
    }
    if (targetId_ > 0 && guiModel_.findGeneralizedNode(targetId_) == nullptr) {
        targetId_ = 0;
    }
    refreshDialog();
    syncViewportMode();
}

void SubnodeEditManager::refreshDialog() {
    if (dialog_ == nullptr) {
        return;
    }
    refreshing_ = true;
    std::vector<SubnodeEditorDialog::BodyEntry> bodies;
    for (const auto& node : guiModel_.generalizedNodes()) {
        if (!guiModel_.canEditSubnodesOf(node.id)) {
            continue;
        }
        bodies.push_back({node.id, QStringLiteral("%1 · %2（%3 个子节点）")
                                       .arg(node.name, kindDisplayName(node.kind))
                                       .arg(node.subnodes.size())});
    }
    dialog_->setBodies(bodies, targetId_);

    std::vector<SubnodeEditorDialog::SubnodeRow> rows;
    QString info;
    bool canRemove = false;
    if (const gt::model::GeneralizedNode* node = targetId_ > 0 ? guiModel_.findGeneralizedNode(targetId_) : nullptr) {
        const std::unordered_map<int, int> counts = dependencyCounts(guiModel_);
        int activeCount = 0;
        for (const auto& subnode : node->subnodes) {
            const bool active = guiModel_.isInteractiveSubnode(subnode.id);
            activeCount += active ? 1 : 0;
            const auto it = counts.find(subnode.id);
            rows.push_back({subnode.id, subnode.name, subnode.localCoord, active, it != counts.end() ? it->second : 0});
        }
        const bool primitive = gt::model::isPrimitiveRigidBodyKind(node->kind);
        canRemove = !primitive && node->subnodes.size() > 1;
        info = QStringLiteral("%1：%2 个子节点，%3 个启用。停用 = 删除：停用的子节点不能连接单元、不参加拓扑优化，但可随时再启用。")
                   .arg(kindDisplayName(node->kind))
                   .arg(node->subnodes.size())
                   .arg(activeCount);
        if (primitive) {
            info += QStringLiteral("<br>新增子节点会把该基本形体转为“实体刚体”（外形网格保持不变）。");
        }
    } else {
        info = bodies.empty() ? QStringLiteral("模型中没有可编辑子节点的刚体（单节点、真实节点除外）。")
                              : QStringLiteral("请选择刚体，或点“绘图区点选”。");
    }
    dialog_->setSubnodes(rows, info, canRemove);
    refreshing_ = false;
    if (viewport_ != nullptr) {
        viewport_->setHighlightedOwnerIds(targetId_ > 0 ? QVector<int>{targetId_} : QVector<int>{});
    }
}

void SubnodeEditManager::syncViewportMode() {
    if (viewport_ == nullptr || dialog_ == nullptr || !dialog_->isVisible() || pickingOwner_) {
        return;
    }
    const gt::model::GeneralizedNode* node = targetId_ > 0 ? guiModel_.findGeneralizedNode(targetId_) : nullptr;
    if (node == nullptr) {
        if (viewport_->pickMode() == SceneViewportWidget::PickMode::Placement) {
            changingMode_ = true;
            viewport_->setPlacementPreview(SceneViewportWidget::PlacementPreview{});
            viewport_->endPickMode();
            changingMode_ = false;
        }
        return;
    }
    SceneViewportWidget::PlacementSettings settings;
    settings.useCustomSnapCandidates = true;
    settings.requireSnap = true;
    QString prompt;
    if (dialog_->mode() == SubnodeEditorDialog::Mode::Add) {
        settings.snapFilter = dialog_->addSnapFilter();
        settings.surfaceOwnerId = settings.snapFilter.surfacePoint ? node->id : 0;
        if (node->meshVertices.size() >= 3 && !node->meshFaces.empty()) {
            const gt::modelling::SolidFeatures features = gt::modelling::analyzeSolidFeatures(node->meshVertices, node->meshFaces);
            const auto append = [&settings](const std::vector<QVector3D>& points, gt::modelling::SnapKind kind) {
                for (const QVector3D& point : points) {
                    settings.customSnapCandidates.push_back({point, kind});
                }
            };
            append(features.corners, gt::modelling::SnapKind::Corner);
            append(features.edgeMidpoints, gt::modelling::SnapKind::EdgeMidpoint);
            append(features.circleCenters, gt::modelling::SnapKind::CircleCenter);
            append(features.faceCenters, gt::modelling::SnapKind::FaceCenter);
            append(node->meshVertices, gt::modelling::SnapKind::MeshVertex);
        }
        prompt = QStringLiteral("添加子节点：单击刚体表面或特征点（角点/边中点/圆心/面心）；Esc 退出。");
    } else {
        settings.snapFilter = gt::modelling::SnapFilter{};
        settings.snapFilter.node = true;
        settings.snapFilter.corner = false;
        settings.snapFilter.edgeMidpoint = false;
        settings.snapFilter.circleCenter = false;
        settings.snapFilter.memberMidpoint = false;
        settings.snapFilter.faceCenter = false;
        for (const auto& subnode : node->subnodes) {
            settings.customSnapCandidates.push_back({subnode.localCoord, gt::modelling::SnapKind::Node});
        }
        prompt = QStringLiteral("选择子节点：单击子节点选中，Ctrl 多选；实心为启用、空心为停用。Esc 退出。");
    }
    changingMode_ = true;
    viewport_->beginPlacement(settings, prompt);
    changingMode_ = false;
    rebuildMarkers();
    if (callbacks_.setStatusText) {
        callbacks_.setStatusText(prompt);
    }
}

void SubnodeEditManager::rebuildMarkers() {
    if (viewport_ == nullptr || viewport_->pickMode() != SceneViewportWidget::PickMode::Placement) {
        return;
    }
    SceneViewportWidget::PlacementPreview preview;
    const gt::model::GeneralizedNode* node = targetId_ > 0 ? guiModel_.findGeneralizedNode(targetId_) : nullptr;
    if (node != nullptr) {
        const QList<int> selected = dialog_ != nullptr ? dialog_->selectedSubnodeIds() : QList<int>{};
        for (const auto& subnode : node->subnodes) {
            using Style = SceneViewportWidget::PlacementMarker::Style;
            const bool active = guiModel_.isInteractiveSubnode(subnode.id);
            const bool isSelected = selected.contains(subnode.id);
            const Style style = active ? (isSelected ? Style::Selected : Style::Active)
                                       : (isSelected ? Style::SelectedInactive : Style::Inactive);
            preview.staticMarkers.push_back({subnode.localCoord, style});
        }
    }
    viewport_->setPlacementPreview(preview);
}

void SubnodeEditManager::handleHovered(const QVector3D& point, int snapKind, int planeAxis) {
    Q_UNUSED(planeAxis);
    if (!isOpen() || targetId_ <= 0 || pickingOwner_) {
        return;
    }
    const QString kindText = gt::modelling::snapKindLabel(static_cast<gt::modelling::SnapKind>(snapKind));
    if (dialog_->mode() == SubnodeEditorDialog::Mode::Add) {
        if (!dialog_->isEditingCoordinate()) {
            dialog_->setCoordinate(point);
        }
        dialog_->setStatus(QStringLiteral("%1 %2 —— 单击在此添加子节点").arg(kindText, formatPoint(point)));
    } else {
        dialog_->setStatus(QStringLiteral("子节点 %1 —— 单击选择（Ctrl 多选）").arg(formatPoint(point)));
    }
}

void SubnodeEditManager::handleClicked(const QVector3D& point, int snapKind, int planeAxis) {
    Q_UNUSED(snapKind);
    Q_UNUSED(planeAxis);
    if (!isOpen() || targetId_ <= 0 || pickingOwner_) {
        return;
    }
    if (dialog_->mode() == SubnodeEditorDialog::Mode::Add) {
        dialog_->setCoordinate(point);
        addSubnodeAt(point);
        return;
    }
    const gt::model::GeneralizedNode* node = guiModel_.findGeneralizedNode(targetId_);
    if (node == nullptr) {
        return;
    }
    int nearestId = 0;
    float nearest = 0.0f;
    for (const auto& subnode : node->subnodes) {
        const float distance = (subnode.localCoord - point).lengthSquared();
        if (nearestId == 0 || distance < nearest) {
            nearestId = subnode.id;
            nearest = distance;
        }
    }
    if (nearestId <= 0) {
        return;
    }
    QList<int> selection = dialog_->selectedSubnodeIds();
    if (QGuiApplication::keyboardModifiers() & (Qt::ControlModifier | Qt::ShiftModifier)) {
        if (selection.contains(nearestId)) {
            selection.removeAll(nearestId);
        } else {
            selection.push_back(nearestId);
        }
    } else {
        selection = {nearestId};
    }
    dialog_->setSelectedSubnodeIds(selection);
}

void SubnodeEditManager::handlePickModeEnded() {
    if (changingMode_ || !isOpen() || targetId_ <= 0 || resumeQueued_ || pickingOwner_) {
        return;
    }
    resumeQueued_ = true;
    QTimer::singleShot(0, this, [this]() {
        resumeQueued_ = false;
        if (!isOpen() || viewport_ == nullptr || pickingOwner_) {
            return;
        }
        if (viewport_->pickMode() != SceneViewportWidget::PickMode::None) {
            if (viewport_->pickMode() != SceneViewportWidget::PickMode::Placement) {
                close();
            }
            return;
        }
        syncViewportMode();
    });
}

void SubnodeEditManager::handleOwnerPicked(int ownerId) {
    if (!pickingOwner_ || !isOpen()) {
        return;
    }
    pickingOwner_ = false;
    QString reason;
    if (!guiModel_.canEditSubnodesOf(ownerId, &reason)) {
        dialog_->setStatus(reason);
        syncViewportMode();
        return;
    }
    setTarget(ownerId);
}

bool SubnodeEditManager::confirmDependencies(const QList<int>& ids, const QString& action) {
    const gt::model::SubnodeDependencySummary summary =
        guiModel_.subnodeDependencies(std::vector<int>(ids.begin(), ids.end()));
    if (summary.total() <= 0) {
        return true;
    }
    QStringList parts;
    if (summary.lineElements > 0) parts << QStringLiteral("%1 个索/杆单元").arg(summary.lineElements);
    if (summary.membraneElements > 0) parts << QStringLiteral("%1 个膜单元").arg(summary.membraneElements);
    if (summary.contactElements > 0) parts << QStringLiteral("%1 个接触单元").arg(summary.contactElements);
    if (summary.beamElements > 0) parts << QStringLiteral("%1 个梁单元").arg(summary.beamElements);
    if (summary.superElements > 0) parts << QStringLiteral("%1 个超单元").arg(summary.superElements);
    if (summary.constraints > 0) parts << QStringLiteral("%1 个约束").arg(summary.constraints);
    if (summary.loads > 0) parts << QStringLiteral("%1 个荷载").arg(summary.loads);
    return QMessageBox::question(dialog_ != nullptr ? static_cast<QWidget*>(dialog_) : ownerWidget_.data(),
                                 QStringLiteral("编辑刚体子节点"),
                                 QStringLiteral("所选子节点连接着 %1。\n%2后这些对象将一并删除，是否继续？")
                                     .arg(parts.join(QStringLiteral("、")), action))
           == QMessageBox::Yes;
}

bool SubnodeEditManager::addSubnodeAt(const QVector3D& point) {
    if (targetId_ <= 0) {
        if (dialog_ != nullptr) {
            dialog_->setStatus(QStringLiteral("请先选择刚体。"));
        }
        return false;
    }
    const gt::model::GeneralizedNode* node = guiModel_.findGeneralizedNode(targetId_);
    if (node == nullptr) {
        return false;
    }
    // 已有子节点处不重复添加：停用的直接提示启用。
    double scale = 1.0;
    for (const QVector3D& vertex : node->meshVertices) {
        scale = std::max(scale, static_cast<double>(vertex.length()));
    }
    for (const auto& subnode : node->subnodes) {
        if ((subnode.localCoord - point).length() <= static_cast<float>(scale * 1.0e-6)) {
            if (dialog_ != nullptr) {
                dialog_->setSelectedSubnodeIds({subnode.id});
                dialog_->setStatus(guiModel_.isInteractiveSubnode(subnode.id)
                                       ? QStringLiteral("该位置已有子节点 %1。").arg(subnode.id)
                                       : QStringLiteral("该位置已有停用的子节点 %1，可点“启用”恢复。").arg(subnode.id));
            }
            return false;
        }
    }
    const bool wasPrimitive = gt::model::isPrimitiveRigidBodyKind(node->kind);
    const QString name = dialog_ != nullptr ? dialog_->newSubnodeName() : QString();
    if (callbacks_.prepareMutation && !callbacks_.prepareMutation()) {
        return false;
    }
    QString error;
    const int subnodeId = guiModel_.addSubnodeToGeneralizedNode(
        targetId_,
        name,
        gt::math::Vector3(static_cast<double>(point.x()), static_cast<double>(point.y()), static_cast<double>(point.z())),
        &error);
    if (subnodeId <= 0) {
        if (callbacks_.discardMutation) {
            callbacks_.discardMutation();
        }
        if (dialog_ != nullptr) {
            dialog_->setStatus(error);
        }
        return false;
    }
    if (callbacks_.afterMutation) {
        callbacks_.afterMutation();
    }
    refreshDialog();
    if (dialog_ != nullptr) {
        dialog_->setSelectedSubnodeIds({subnodeId});
        dialog_->setStatus(QStringLiteral("已添加子节点 %1 %2%3")
                               .arg(subnodeId)
                               .arg(formatPoint(point))
                               .arg(wasPrimitive ? QStringLiteral("；基本形体已转为实体刚体。") : QString()));
    }
    syncViewportMode();
    return true;
}

bool SubnodeEditManager::setSelectedActive(bool active, bool confirm) {
    if (dialog_ == nullptr || targetId_ <= 0) {
        return false;
    }
    QList<int> ids;
    for (int id : dialog_->selectedSubnodeIds()) {
        if (guiModel_.isInteractiveSubnode(id) != active) {
            ids.push_back(id);
        }
    }
    if (ids.isEmpty()) {
        dialog_->setStatus(active ? QStringLiteral("所选子节点都已启用。") : QStringLiteral("请先选择要停用的启用子节点。"));
        return false;
    }
    if (!active && confirm && !confirmDependencies(ids, QStringLiteral("停用"))) {
        return false;
    }
    if (callbacks_.prepareMutation && !callbacks_.prepareMutation()) {
        return false;
    }
    const int changed = guiModel_.setSubnodesActive(std::vector<int>(ids.begin(), ids.end()), active);
    if (changed <= 0) {
        if (callbacks_.discardMutation) {
            callbacks_.discardMutation();
        }
        return false;
    }
    if (callbacks_.afterMutation) {
        callbacks_.afterMutation();
    }
    refreshDialog();
    dialog_->setSelectedSubnodeIds(ids);
    dialog_->setStatus(active ? QStringLiteral("已启用 %1 个子节点。").arg(changed)
                              : QStringLiteral("已停用 %1 个子节点（不再能连接单元、不参加拓扑优化）。").arg(changed));
    syncViewportMode();
    return true;
}

bool SubnodeEditManager::removeSelected(bool confirm) {
    if (dialog_ == nullptr || targetId_ <= 0) {
        return false;
    }
    const gt::model::GeneralizedNode* node = guiModel_.findGeneralizedNode(targetId_);
    if (node == nullptr) {
        return false;
    }
    if (gt::model::isPrimitiveRigidBodyKind(node->kind)) {
        dialog_->setStatus(QStringLiteral("基本形体的子节点就是外形网格顶点，只能停用，不能移除。"));
        return false;
    }
    const QList<int> ids = dialog_->selectedSubnodeIds();
    if (ids.isEmpty()) {
        dialog_->setStatus(QStringLiteral("请先选择要移除的子节点。"));
        return false;
    }
    if (static_cast<std::size_t>(ids.size()) >= node->subnodes.size()) {
        dialog_->setStatus(QStringLiteral("刚体至少要保留一个子节点。"));
        return false;
    }
    if (confirm) {
        if (!confirmDependencies(ids, QStringLiteral("移除"))) {
            return false;
        }
        if (QMessageBox::question(dialog_, QStringLiteral("编辑刚体子节点"),
                                  QStringLiteral("彻底移除 %1 个子节点？（可用撤销恢复）").arg(ids.size()))
            != QMessageBox::Yes) {
            return false;
        }
    }
    if (callbacks_.prepareMutation && !callbacks_.prepareMutation()) {
        return false;
    }
    int removed = 0;
    for (int id : ids) {
        removed += guiModel_.removeSubnode(id) ? 1 : 0;
    }
    if (removed <= 0) {
        if (callbacks_.discardMutation) {
            callbacks_.discardMutation();
        }
        return false;
    }
    if (callbacks_.afterMutation) {
        callbacks_.afterMutation();
    }
    refreshDialog();
    dialog_->setStatus(QStringLiteral("已移除 %1 个子节点。").arg(removed));
    syncViewportMode();
    return true;
}
