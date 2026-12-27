#include "ui/UiLanguage.h"
#include "ui/AxialSpringUi.h"
#include <QCoreApplication>
#include "tree/ModelTreeModel.h"

#include <QBrush>
#include <QColor>
#include <QFont>
#include <QHash>
#include <QJsonObject>
#include <QRegularExpression>

#include "ui/ChineseLocalization.h"
#include "ui/UiScale.h"
#include "model/GuiModel.h"
#include "model/ImportReviewGroup.h"
#include "model/SectionGeometry.h"
#include <QStringList>
#include <algorithm>
#include <cmath>
#include <unordered_map>
#include <unordered_set>

namespace {

bool isSinglePointNodeKind(const QString& kind) {
    return kind.trimmed().compare(QStringLiteral("Single node"), Qt::CaseInsensitive) == 0;
}

QString nodeTreeLabel(const gt::model::GeneralizedNode& node) {
    if (isSinglePointNodeKind(node.kind)) {
        return QStringLiteral("Node %1").arg(node.id);
    }
    return QStringLiteral("Joint %1").arg(node.id);
}

// 自动生成的默认名（含早期英文名和一度乱码的梁组名）仍按类型显示；用户起的名字直接显示。
bool hasCustomGroupName(const gt::model::ItemGroup& group) {
    static const QRegularExpression defaultName(QCoreApplication::translate("CGCS", "^(Element Group|Beam Group|Node Group|Element group|Beam group|Node group|Group|单元组|梁单元组|节点组|姊佸崟鍏冪粍)\\s*\\d+$"));
    const QString name = group.name.trimmed();
    return !name.isEmpty() && !defaultName.match(name).hasMatch();
}

QString customGroupTreeLabel(const gt::model::ItemGroup& group) {
    return QStringLiteral("%1 (%2)").arg(group.name.trimmed()).arg(static_cast<int>(group.memberIds.size()));
}

QString nodeGroupTreeLabel(const gt::model::ItemGroup& group) {
    if (hasCustomGroupName(group)) {
        return customGroupTreeLabel(group);
    }
    return QStringLiteral("Node group %1 (%2)")
        .arg(group.id)
        .arg(static_cast<int>(group.memberIds.size()));
}

QString nodeRootTreeLabel(const gt::model::GuiModel& guiModel) {
    int nodeCount = 0;
    int jointCount = 0;
    for (const auto& node : guiModel.generalizedNodes()) {
        if (isSinglePointNodeKind(node.kind)) {
            ++nodeCount;
        } else {
            ++jointCount;
        }
    }
    if (jointCount <= 0) {
        return QStringLiteral("nodes (%1)").arg(nodeCount);
    }
    if (nodeCount <= 0) {
        return QStringLiteral("joints (%1)").arg(jointCount);
    }
    return QStringLiteral("nodes (%1), joints (%2)").arg(nodeCount).arg(jointCount);
}

QString formatSubnodeLabel(const gt::model::Subnode& subnode) {
    return QStringLiteral("Subnode %1").arg(subnode.id);
}

QVector<int> activeSubnodeIds(const gt::model::GeneralizedNode& node) {
    QVector<int> ids;
    ids.reserve(static_cast<qsizetype>(node.subnodes.size()));
    for (const auto& subnode : node.subnodes) {
        if (subnode.active) {
            ids.push_back(subnode.id);
        }
    }
    return ids;
}

QVector<int> interactiveSubnodeIds(const gt::model::GuiModel* guiModel, const gt::model::GeneralizedNode& node) {
    return guiModel == nullptr ? QVector<int>{} : guiModel->interactiveSubnodeIdsForOwner(node.id);
}

QVector<int> elementSubnodeIds(const gt::model::Element& element) {
    QVector<int> ids;
    ids.reserve(static_cast<qsizetype>(element.subnodeIds.size()));
    for (int subnodeId : element.subnodeIds) {
        if (subnodeId > 0) {
            ids.push_back(subnodeId);
        }
    }
    return ids;
}

double displayedElementResponse(const gt::model::GuiModel& guiModel, const gt::model::Element& element) {
    if (gt::model::isMembraneElement(element)) {
        return guiModel.membraneStressValue(element);
    }
    if (element.analysisType == 1 && element.stiffness > 0.0 && element.restLength > 0.0) {
        const double currentLength = guiModel.sequenceLengthPrecise(element.subnodeIds);
        return element.stiffness / element.restLength * (currentLength - element.restLength);
    }
    return element.forceValue;
}

double membraneReferenceArea(const gt::model::Element& element) {
    if (!gt::model::isMembraneElement(element)) {
        return 0.0;
    }
    const double g11 = element.referenceMetric[0];
    const double g12 = element.referenceMetric[1];
    const double g22 = element.referenceMetric[2];
    const double det = g11 * g22 - g12 * g12;
    return det > 0.0 ? 0.5 * std::sqrt(det) : 0.0;
}

bool isCompactTypedName(const QString& name, const QString& prefix) {
    const QString trimmed = name.trimmed();
    if (!trimmed.startsWith(prefix)) {
        return false;
    }
    bool ok = false;
    trimmed.mid(prefix.size()).toInt(&ok);
    return ok;
}

QString compactMmText(double valueMeters) {
    if (!std::isfinite(valueMeters) || valueMeters <= 0.0) {
        return QString();
    }
    const double valueMm = valueMeters * 1000.0;
    if (std::abs(valueMm - std::round(valueMm)) < 1.0e-6) {
        return QString::number(static_cast<int>(std::round(valueMm)));
    }
    return QString::number(valueMm, 'g', 4);
}

double jsonLength(const QJsonObject& object, const QString& key) {
    const double value = object.value(key).toDouble(0.0);
    return std::isfinite(value) && value > 0.0 ? value : 0.0;
}

QString compactSectionLabel(const QString& sectionLibraryKind, const QJsonObject& sectionParameters) {
    const QString kind = sectionLibraryKind.trimmed().toLower();
    QString shape = sectionParameters.value(QStringLiteral("shape")).toString().trimmed().toLower();
    if (shape.isEmpty()) {
        shape = kind;
    }

    // Standard profiles are best identified by their designation, e.g. HN400×200×8×13.
    const QString designation = sectionParameters.value(QStringLiteral("designation")).toString().trimmed();
    if (kind != QStringLiteral("cable") && !designation.isEmpty()) {
        return designation;
    }

    static const QHash<QString, QString> symbols = {
        {QStringLiteral("rectangular"), gt::ui::isEnglish() ? QStringLiteral("RHS") : QStringLiteral("口")},
        {QStringLiteral("box"), gt::ui::isEnglish() ? QStringLiteral("Box") : QStringLiteral("箱")},
        {QStringLiteral("h"), QStringLiteral("H")},
        {QStringLiteral("mono_i"), gt::ui::isEnglish() ? QStringLiteral("I") : QStringLiteral("工")},
        {QStringLiteral("channel"), QStringLiteral("[")},
        {QStringLiteral("lipped_channel"), QStringLiteral("C")},
        {QStringLiteral("t"), QStringLiteral("T")},
        {QStringLiteral("l"), QStringLiteral("L")},
        {QStringLiteral("double_angle"), QStringLiteral("2L")},
        {QStringLiteral("cross"), gt::ui::isEnglish() ? QStringLiteral("Cruciform") : QStringLiteral("十")},
    };
    double size = 0.0;
    QString symbol;
    if (kind == QStringLiteral("cable")) {
        size = jsonLength(sectionParameters, QStringLiteral("outerDiameter"));
        symbol = QCoreApplication::translate("CGCS", "索");
    } else if (shape == QStringLiteral("circular")) {
        size = jsonLength(sectionParameters, QStringLiteral("outerDiameter"));
        symbol = QStringLiteral("O");
    } else if (symbols.contains(shape)) {
        const gt::sections::SectionGeometry geometry = gt::sections::computeSectionGeometry(sectionParameters);
        size = geometry.valid ? std::max(geometry.width, geometry.height) : 0.0;
        symbol = symbols.value(shape);
    }

    const QString sizeText = compactMmText(size);
    if (!sizeText.isEmpty() && !symbol.isEmpty()) {
        return QStringLiteral("%1-%2").arg(symbol, sizeText);
    }
    return gt::sections::sectionShapeLabel(sectionLibraryKind);
}

QString elementTreeLabel(const gt::model::Element& element) {
    const auto appendSection = [](const QString& label,
                                  const QString& sectionLibraryKind,
                                  const QJsonObject& sectionParameters) {
        const QString sectionLabel = compactSectionLabel(sectionLibraryKind, sectionParameters);
        return sectionLabel.isEmpty() ? label : QStringLiteral("%1 [%2]").arg(label, sectionLabel);
    };
    if (gt::model::isMembraneElement(element)) {
        return QCoreApplication::translate("CGCS", "膜%1").arg(element.id);
    }
    if (gt::model::isAxialSpring(element)) {
        const bool damper = element.sectionParameters["mode"] == "damper";
        const QString prefix = damper ? (gt::ui::isEnglish() ? "Damper" : "阻尼器")
                                      : (gt::ui::isEnglish() ? "Spring" : "弹簧");
        const QString name = element.name.trimmed();
        const QString label = QStringLiteral("%1 %2").arg(prefix).arg(element.id);
        if (name.isEmpty() || name == label || name == QStringLiteral("弹簧 %1").arg(element.id)) return label;
        return label + QStringLiteral(" · ") + name;
    }
    if (gt::model::isContactElement(element)) {
        const QString name = element.name.trimmed();
        return !gt::ui::isEnglish() && isCompactTypedName(name, QStringLiteral("接触")) ? name
                                                                : QCoreApplication::translate("CGCS", "接触%1").arg(element.id);
    }
    if (element.membraneBoundarySegment) {
        return appendSection(QCoreApplication::translate("CGCS", "边界索%1").arg(element.id),
                             element.sectionLibraryKind,
                             element.sectionParameters);
    }

    const QString prefix = gt::model::isStrutRole(element.role) ? QStringLiteral("杆") : QStringLiteral("索");
    const QString name = element.name.trimmed();
    const QString label = gt::ui::isEnglish()
        ? QStringLiteral("%1 %2").arg(gt::ui::displayText(prefix)).arg(element.id)
        : (isCompactTypedName(name, prefix) ? name : QStringLiteral("%1%2").arg(prefix).arg(element.id));
    return appendSection(label, element.sectionLibraryKind, element.sectionParameters);
}

QString elementGroupTreeLabel(const gt::model::GuiModel* guiModel, const gt::model::ItemGroup& group) {
    const int memberCount = static_cast<int>(group.memberIds.size());
    if (gt::model::isImportReviewGroup(group.name,group.summary))
        return QStringLiteral("%1 (%2)").arg(group.name).arg(memberCount);
    if (hasCustomGroupName(group)) {
        return customGroupTreeLabel(group);
    }
    if (group.objectType.trimmed().compare(QStringLiteral("beam"), Qt::CaseInsensitive) == 0) {
        return QCoreApplication::translate("CGCS", "梁单元组 %1 (%2)").arg(group.id).arg(memberCount);
    }
    if (guiModel == nullptr || memberCount <= 0) {
        return QStringLiteral("Element group %1 (%2)").arg(group.id).arg(memberCount);
    }

    int validCount = 0;
    int membraneCount = 0;
    int boundaryCableCount = 0;
    int springCount = 0;
    for (int memberId : group.memberIds) {
        const gt::model::Element* element = guiModel->findElement(memberId);
        if (element == nullptr) {
            continue;
        }
        ++validCount;
        if (gt::model::isMembraneElement(*element)) {
            ++membraneCount;
        } else if (gt::model::isAxialSpring(*element)) {
            ++springCount;
        } else if (element->membraneBoundarySegment) {
            ++boundaryCableCount;
        }
    }

    if (validCount > 0 && membraneCount == validCount) {
        return QStringLiteral("Membrane group %1 (%2)").arg(group.id).arg(memberCount);
    }
    if (validCount > 0 && springCount == validCount) {
        return (gt::ui::isEnglish() ? QStringLiteral("Spring group %1 (%2)") : QStringLiteral("弹簧组 %1 (%2)"))
            .arg(group.id).arg(memberCount);
    }
    if (validCount > 0 && boundaryCableCount == validCount) {
        return QStringLiteral("Boundary cable group %1 (%2)").arg(group.id).arg(memberCount);
    }
    return QStringLiteral("Element group %1 (%2)").arg(group.id).arg(memberCount);
}

QVector<int> superElementSubnodeIds(const gt::model::SuperElement& superElement) {
    QVector<int> ids;
    ids.reserve(static_cast<qsizetype>(superElement.subnodeIds.size()));
    for (int subnodeId : superElement.subnodeIds) {
        if (subnodeId > 0 && !ids.contains(subnodeId)) {
            ids.push_back(subnodeId);
        }
    }
    return ids;
}

QString superElementTreeLabel(const gt::model::SuperElement& superElement) {
    const QString name = superElement.name.trimmed().isEmpty()
                             ? QCoreApplication::translate("CGCS", "超级单元 %1").arg(superElement.id)
                             : superElement.name.trimmed();
    return QCoreApplication::translate("CGCS", "%1 (%2 节点)").arg(name).arg(static_cast<int>(superElement.subnodeIds.size()));
}

QVector<int> beamElementSubnodeIds(const gt::model::BeamElement& beamElement) {
    QVector<int> ids;
    if (beamElement.startSubnodeId > 0) {
        ids.push_back(beamElement.startSubnodeId);
    }
    if (beamElement.endSubnodeId > 0 && beamElement.endSubnodeId != beamElement.startSubnodeId) {
        ids.push_back(beamElement.endSubnodeId);
    }
    return ids;
}

QString beamElementTreeLabel(const gt::model::BeamElement& beamElement) {
    const QString name = beamElement.name.trimmed();
    const QString label =
        !gt::ui::isEnglish() && isCompactTypedName(name, QStringLiteral("梁")) ? name : QCoreApplication::translate("CGCS", "梁%1").arg(beamElement.id);
    const QString sectionLabel = compactSectionLabel(beamElement.sectionLibraryKind, beamElement.sectionParameters);
    return sectionLabel.isEmpty() ? label : QStringLiteral("%1 [%2]").arg(label, sectionLabel);
}

} // namespace

ModelTreeModel::ModelTreeModel(QObject* parent)
    : QAbstractItemModel(parent),
      root_(std::make_unique<TreeNode>()) {
    root_->text = QStringLiteral("root");
}

ModelTreeModel::~ModelTreeModel() = default;

void ModelTreeModel::setGuiModel(const gt::model::GuiModel* guiModel) {
    beginResetModel();
    guiModel_ = guiModel;
    itemNodeCache_.clear();
    rebuildTree();
    endResetModel();
}

QModelIndex ModelTreeModel::index(int row, int column, const QModelIndex& parentIndex) const {
    if (column != 0 || row < 0) {
        return QModelIndex();
    }

    TreeNode* parentNode = nodeFromIndex(parentIndex);
    if (parentNode == nullptr || row >= static_cast<int>(parentNode->children.size())) {
        return QModelIndex();
    }

    return createIndex(row, column, parentNode->children[static_cast<std::size_t>(row)].get());
}

QModelIndex ModelTreeModel::parent(const QModelIndex& child) const {
    if (!child.isValid()) {
        return QModelIndex();
    }

    TreeNode* childNode = nodeFromIndex(child);
    if (childNode == nullptr || childNode->parent == nullptr || childNode->parent == root_.get()) {
        return QModelIndex();
    }

    TreeNode* parentNode = childNode->parent;
    TreeNode* grandParent = parentNode->parent;
    if (grandParent == nullptr) {
        return QModelIndex();
    }

    for (std::size_t row = 0; row < grandParent->children.size(); ++row) {
        if (grandParent->children[row].get() == parentNode) {
            return createIndex(static_cast<int>(row), 0, parentNode);
        }
    }

    return QModelIndex();
}

int ModelTreeModel::rowCount(const QModelIndex& parentIndex) const {
    TreeNode* parentNode = nodeFromIndex(parentIndex);
    if (parentNode == nullptr) {
        return 0;
    }
    return static_cast<int>(parentNode->children.size());
}

int ModelTreeModel::columnCount(const QModelIndex& parent) const {
    Q_UNUSED(parent);
    return 1;
}

QVariant ModelTreeModel::data(const QModelIndex& index, int role) const {
    if (!index.isValid()) {
        return QVariant();
    }
    TreeNode* node = nodeFromIndex(index);
    if (node == nullptr) {
        return QVariant();
    }
    if (role == Qt::DisplayRole) {
        return node->literalText ? node->text : gt::ui::zhText(node->text);
    }
    const bool topLevelSection = node->parent == root_.get();
    const bool sectionFolder =
        !topLevelSection
        && node->itemRef.kind == ItemKind::None
        && (node->deferredKind != DeferredKind::None || !node->children.empty());
    const bool detailLine =
        !topLevelSection
        && node->itemRef.kind == ItemKind::None
        && node->deferredKind == DeferredKind::None
        && node->children.empty();
    if (role == Qt::FontRole) {
        QFont font(QStringLiteral("Microsoft YaHei"));
        if (topLevelSection) {
            font.setPointSizeF(10.0 * gt::ui::UiScale::instance().fontScale());
            font.setBold(false);
        } else if (sectionFolder) {
            font.setPointSizeF(10.0 * gt::ui::UiScale::instance().fontScale());
            font.setBold(false);
        } else if (detailLine) {
            font.setPointSizeF(9.0 * gt::ui::UiScale::instance().fontScale());
            font.setBold(false);
        } else {
            font.setPointSizeF(10.0 * gt::ui::UiScale::instance().fontScale());
            font.setBold(false);
        }
        return font;
    }
    if (role == Qt::ForegroundRole) {
        if (topLevelSection || sectionFolder) {
            return QBrush(QColor(QStringLiteral("#dde5ec")));
        }
        if (detailLine) {
            return QBrush(QColor(QStringLiteral("#8a97a4")));
        }
        return QBrush(QColor(QStringLiteral("#c9d3dc")));
    }
    return QVariant();
}

QVariant ModelTreeModel::headerData(int section, Qt::Orientation orientation, int role) const {
    if (orientation == Qt::Horizontal && role == Qt::DisplayRole && section == 0) {
        return gt::ui::zhText(QStringLiteral("Model"));
    }
    return QVariant();
}

Qt::ItemFlags ModelTreeModel::flags(const QModelIndex& index) const {
    if (!index.isValid()) {
        return Qt::NoItemFlags;
    }
    return Qt::ItemIsEnabled | Qt::ItemIsSelectable;
}

bool ModelTreeModel::hasChildren(const QModelIndex& parent) const {
    TreeNode* node = nodeFromIndex(parent);
    if (node == nullptr) {
        return false;
    }
    return !node->children.empty() || (!node->childrenLoaded && node->deferredKind != DeferredKind::None);
}

QVector<int> ModelTreeModel::subnodeIdsForIndex(const QModelIndex& index) const {
    TreeNode* node = nodeFromIndex(index);
    if (node == nullptr) {
        return {};
    }
    return node->subnodeIds;
}

ModelTreeModel::ItemRef ModelTreeModel::itemRefForIndex(const QModelIndex& index) const {
    TreeNode* node = nodeFromIndex(index);
    if (node == nullptr) {
        return {};
    }
    return node->itemRef;
}

QModelIndex ModelTreeModel::indexForItemRef(ItemKind kind, int id) {
    if (id <= 0 || root_ == nullptr) {
        return {};
    }
    return indexForNode(findNodeForItemRef(root_.get(), kind, id));
}

QModelIndex ModelTreeModel::bestIndexForSubnodeIds(const QVector<int>& subnodeIds) const {
    if (subnodeIds.isEmpty() || root_ == nullptr) {
        return {};
    }
    return indexForNode(findBestNodeForSubnodeIds(root_.get(), subnodeIds));
}

void ModelTreeModel::ensureChildrenLoaded(const QModelIndex& index) {
    if (!index.isValid()) {
        return;
    }
    TreeNode* node = nodeFromIndex(index);
    if (node == nullptr || node->childrenLoaded || node->deferredKind == DeferredKind::None) {
        return;
    }

    TreeNode tempParent;
    buildDeferredChildren(node, &tempParent);
    const int insertCount = static_cast<int>(tempParent.children.size());
    node->childrenLoaded = true;
    if (insertCount <= 0) {
        return;
    }

    beginInsertRows(index, 0, insertCount - 1);
    for (auto& child : tempParent.children) {
        child->parent = node;
        if (child->itemRef.kind != ItemKind::None && child->itemRef.id > 0) {
            itemNodeCache_.insert(itemRefKey(child->itemRef.kind, child->itemRef.id), child.get());
        }
        node->children.push_back(std::move(child));
    }
    endInsertRows();
}

void ModelTreeModel::rebuildTree() {
    root_->children.clear();
    liveNodes_.clear();
    if (guiModel_ == nullptr) {
        return;
    }

    TreeNode* rigidRoot =
        appendChild(root_.get(),
                    nodeRootTreeLabel(*guiModel_));
    rigidRoot->deferredKind = DeferredKind::GeneralizedNodeRoot;
    rigidRoot->childrenLoaded = false;

    const int elementLikeCount =
        static_cast<int>(guiModel_->elements().size()
                         + guiModel_->superElements().size()
                         + guiModel_->beamElements().size());
    TreeNode* elementRoot =
        appendChild(root_.get(),
                    QStringLiteral("elements (%1)").arg(elementLikeCount));
    elementRoot->deferredKind = DeferredKind::ElementRoot;
    elementRoot->childrenLoaded = false;

    TreeNode* loadRoot =
        appendChild(root_.get(),
                    QStringLiteral("loads (%1)").arg(static_cast<int>(guiModel_->loadGroups().size())));
    loadRoot->deferredKind = DeferredKind::LoadRoot;
    loadRoot->childrenLoaded = false;

    TreeNode* constraintRoot =
        appendChild(root_.get(),
                    QStringLiteral("constraints (%1)").arg(static_cast<int>(guiModel_->constraints().size())));
    constraintRoot->deferredKind = DeferredKind::ConstraintRoot;
    constraintRoot->childrenLoaded = false;

}

void ModelTreeModel::buildDeferredChildren(const TreeNode* sourceParent, TreeNode* targetParent) {
    if (sourceParent == nullptr || targetParent == nullptr || guiModel_ == nullptr) {
        return;
    }

    switch (sourceParent->deferredKind) {
    case DeferredKind::GeneralizedNodeRoot: {
        std::unordered_set<int> groupedNodeIds;
        if (!guiModel_->nodeGroups().empty()) {
            appendChild(targetParent,
                        QStringLiteral("node groups (%1)").arg(static_cast<int>(guiModel_->nodeGroups().size())));
            TreeNode* groupRoot = targetParent->children.back().get();
            for (const auto& group : guiModel_->nodeGroups()) {
                for (int memberId : group.memberIds) {
                    if (memberId > 0) {
                        groupedNodeIds.insert(memberId);
                    }
                }
                QVector<int> groupSubnodeIds;
                    for (int memberId : group.memberIds) {
                        const gt::model::GeneralizedNode* node = guiModel_->findGeneralizedNode(memberId);
                        if (node == nullptr) {
                            continue;
                        }
                    for (int subnodeId : interactiveSubnodeIds(guiModel_, *node)) {
                            if (!groupSubnodeIds.contains(subnodeId)) {
                                groupSubnodeIds.push_back(subnodeId);
                            }
                        }
                    }
                TreeNode* groupEntry =
                    appendChild(groupRoot,
                                nodeGroupTreeLabel(group),
                                groupSubnodeIds,
                                {ItemKind::NodeGroup, group.id});
                groupEntry->literalText = hasCustomGroupName(group);
                groupEntry->deferredKind = DeferredKind::NodeGroupMembers;
                groupEntry->deferredId = group.id;
                groupEntry->childrenLoaded = false;
            }
        }
        for (const auto& node : guiModel_->generalizedNodes()) {
            if (groupedNodeIds.contains(node.id)) {
                continue;
            }
            TreeNode* nodeEntry = appendChild(targetParent,
                                              nodeTreeLabel(node),
                                              interactiveSubnodeIds(guiModel_, node),
                                              {ItemKind::GeneralizedNode, node.id});
            nodeEntry->deferredKind = DeferredKind::NodeDetails;
            nodeEntry->deferredId = node.id;
            nodeEntry->childrenLoaded = false;
        }
        break;
    }
    case DeferredKind::NodeDetails: {
        const gt::model::GeneralizedNode* node = guiModel_->findGeneralizedNode(sourceParent->deferredId);
        if (node != nullptr) {
            appendNodeDetails(targetParent, *node);
        }
        break;
    }
    case DeferredKind::NodeGroupMembers: {
        const gt::model::ItemGroup* group = guiModel_->findNodeGroup(sourceParent->deferredId);
        if (group != nullptr) {
            appendNodeGroupMembers(targetParent, *group);
        }
        break;
    }
    case DeferredKind::ElementRoot: {
        std::unordered_set<int> groupedElementIds;
        std::unordered_set<int> groupedBeamElementIds;
        if (!guiModel_->elementGroups().empty()) {
            appendChild(targetParent,
                        QStringLiteral("element groups (%1)").arg(static_cast<int>(guiModel_->elementGroups().size())));
            TreeNode* groupRoot = targetParent->children.back().get();
            for (const auto& group : guiModel_->elementGroups()) {
                const bool beamGroup =
                    group.objectType.trimmed().compare(QStringLiteral("beam"), Qt::CaseInsensitive) == 0;
                for (int memberId : group.memberIds) {
                    if (memberId > 0) {
                        if (beamGroup) {
                            groupedBeamElementIds.insert(memberId);
                        } else {
                            groupedElementIds.insert(memberId);
                        }
                    }
                }
                QVector<int> groupSubnodeIds;
                for (int memberId : group.memberIds) {
                    QVector<int> memberSubnodeIds;
                    if (beamGroup) {
                        const gt::model::BeamElement* beamElement = guiModel_->findBeamElement(memberId);
                        if (beamElement != nullptr) {
                            memberSubnodeIds = beamElementSubnodeIds(*beamElement);
                        }
                    } else {
                        const gt::model::Element* element = guiModel_->findElement(memberId);
                        if (element != nullptr) {
                            memberSubnodeIds = elementSubnodeIds(*element);
                        }
                    }
                    for (int subnodeId : memberSubnodeIds) {
                        if (!groupSubnodeIds.contains(subnodeId)) {
                            groupSubnodeIds.push_back(subnodeId);
                        }
                    }
                }
                TreeNode* groupEntry =
                    appendChild(groupRoot,
                                elementGroupTreeLabel(guiModel_, group),
                                groupSubnodeIds,
                                {ItemKind::ElementGroup, group.id});
                groupEntry->literalText = hasCustomGroupName(group) || gt::model::isImportReviewGroup(group.name, group.summary);
                groupEntry->deferredKind = DeferredKind::ElementGroupMembers;
                groupEntry->deferredId = group.id;
                groupEntry->childrenLoaded = false;
            }
        }
        for (const auto& element : guiModel_->elements()) {
            if (groupedElementIds.contains(element.id)) {
                continue;
            }
            TreeNode* elementEntry =
                appendChild(targetParent,
                            elementTreeLabel(element),
                            elementSubnodeIds(element),
                            {ItemKind::Element, element.id});
            elementEntry->deferredKind = DeferredKind::ElementDetails;
            elementEntry->deferredId = element.id;
            elementEntry->childrenLoaded = false;
        }
        for (const auto& superElement : guiModel_->superElements()) {
            TreeNode* entry =
                appendChild(targetParent,
                            superElementTreeLabel(superElement),
                            superElementSubnodeIds(superElement),
                            {ItemKind::SuperElement, superElement.id});
            entry->deferredKind = DeferredKind::SuperElementDetails;
            entry->deferredId = superElement.id;
            entry->childrenLoaded = false;
        }
        for (const auto& beamElement : guiModel_->beamElements()) {
            if (groupedBeamElementIds.contains(beamElement.id)) {
                continue;
            }
            TreeNode* entry =
                appendChild(targetParent,
                            beamElementTreeLabel(beamElement),
                            beamElementSubnodeIds(beamElement),
                            {ItemKind::BeamElement, beamElement.id});
            entry->deferredKind = DeferredKind::BeamElementDetails;
            entry->deferredId = beamElement.id;
            entry->childrenLoaded = false;
        }
        break;
    }
    case DeferredKind::ElementDetails: {
        const gt::model::Element* element = guiModel_->findElement(sourceParent->deferredId);
        if (element != nullptr) {
            appendElementDetails(targetParent, *element);
        }
        break;
    }
    case DeferredKind::ElementGroupMembers: {
        const gt::model::ItemGroup* group = guiModel_->findElementGroup(sourceParent->deferredId);
        if (group == nullptr) {
            group = guiModel_->findBeamElementGroup(sourceParent->deferredId);
        }
        if (group != nullptr) {
            appendElementGroupMembers(targetParent, *group);
        }
        break;
    }
    case DeferredKind::LoadRoot: {
        struct LoadGroupSummary {
            int count = 0;
        };
        std::unordered_map<int, LoadGroupSummary> summaries;
        summaries.reserve(static_cast<size_t>(guiModel_->loadGroups().size()));
        for (const auto& load : guiModel_->loads()) {
            LoadGroupSummary& summary = summaries[load.groupId];
            ++summary.count;
        }
        for (const auto& load : guiModel_->lineLoads()) {
            LoadGroupSummary& summary = summaries[load.groupId];
            ++summary.count;
        }
        for (const auto& load : guiModel_->surfaceLoads()) {
            LoadGroupSummary& summary = summaries[load.groupId];
            ++summary.count;
        }
        for (const auto& load : guiModel_->temperatureLoads()) {
            LoadGroupSummary& summary = summaries[load.groupId];
            ++summary.count;
        }
        for (const auto& load : guiModel_->inflationLoads()) {
            LoadGroupSummary& summary = summaries[load.groupId];
            ++summary.count;
        }
        for (const auto& group : guiModel_->loadGroups()) {
            const auto summaryIt = summaries.find(group.id);
            const int loadCount = summaryIt != summaries.end() ? summaryIt->second.count : 0;
            const QString suffix =
                group.autoGenerated ? QStringLiteral("automatic") : QStringLiteral("%1 loads").arg(loadCount);
            TreeNode* groupEntry =
                appendChild(targetParent,
                            suffix.isEmpty()
                                ? group.name
                                : QStringLiteral("%1 (%2)").arg(group.name, suffix),
                            {},
                            {ItemKind::LoadGroup, group.id});
            groupEntry->deferredKind = DeferredKind::LoadGroupContents;
            groupEntry->deferredId = group.id;
            groupEntry->childrenLoaded = false;
        }
        break;
    }
    case DeferredKind::LoadGroupContents: {
        const gt::model::LoadGroup* group = guiModel_->findLoadGroup(sourceParent->deferredId);
        if (group != nullptr) {
            appendLoadGroupContents(targetParent, *group);
        }
        break;
    }
    case DeferredKind::LoadDetails: {
        const gt::model::PointLoad* load = guiModel_->findLoad(sourceParent->deferredId);
        if (load != nullptr) {
            appendLoadDetails(targetParent, *load);
        }
        break;
    }
    case DeferredKind::LineLoadDetails: {
        const gt::model::LineLoad* lineLoad = guiModel_->findLineLoad(sourceParent->deferredId);
        if (lineLoad != nullptr) {
            appendLineLoadDetails(targetParent, *lineLoad);
        }
        break;
    }
    case DeferredKind::SurfaceLoadDetails: {
        const gt::model::SurfaceLoad* surfaceLoad = guiModel_->findSurfaceLoad(sourceParent->deferredId);
        if (surfaceLoad != nullptr) {
            appendSurfaceLoadDetails(targetParent, *surfaceLoad);
        }
        break;
    }
    case DeferredKind::TemperatureLoadDetails: {
        const gt::model::TemperatureLoad* temperatureLoad = guiModel_->findTemperatureLoad(sourceParent->deferredId);
        if (temperatureLoad != nullptr) {
            appendTemperatureLoadDetails(targetParent, *temperatureLoad);
        }
        break;
    }
    case DeferredKind::InflationLoadDetails: {
        const gt::model::InflationLoad* inflationLoad = guiModel_->findInflationLoad(sourceParent->deferredId);
        if (inflationLoad != nullptr) {
            appendInflationLoadDetails(targetParent, *inflationLoad);
        }
        break;
    }
    case DeferredKind::ConstraintRoot: {
        for (const auto& constraint : guiModel_->constraints()) {
            QVector<int> subnodeIds;
            subnodeIds.reserve(static_cast<qsizetype>(constraint.subnodeIds.size()));
            for (int subnodeId : constraint.subnodeIds) {
                if (subnodeId > 0) {
                    subnodeIds.push_back(subnodeId);
                }
            }
            TreeNode* constraintEntry =
                appendChild(targetParent,
                            QStringLiteral("%1 - %2").arg(constraint.name, constraint.type),
                            subnodeIds,
                            {ItemKind::Constraint, constraint.id});
            constraintEntry->deferredKind = DeferredKind::ConstraintDetails;
            constraintEntry->deferredId = constraint.id;
            constraintEntry->childrenLoaded = false;
        }
        break;
    }
    case DeferredKind::ConstraintDetails: {
        const gt::model::Constraint* constraint = guiModel_->findConstraint(sourceParent->deferredId);
        if (constraint != nullptr) {
            appendConstraintDetails(targetParent, *constraint);
        }
        break;
    }
    case DeferredKind::SuperElementRoot: {
        for (const auto& superElement : guiModel_->superElements()) {
            TreeNode* entry =
                appendChild(targetParent,
                            superElementTreeLabel(superElement),
                            superElementSubnodeIds(superElement),
                            {ItemKind::SuperElement, superElement.id});
            entry->deferredKind = DeferredKind::SuperElementDetails;
            entry->deferredId = superElement.id;
            entry->childrenLoaded = false;
        }
        break;
    }
    case DeferredKind::SuperElementDetails: {
        const gt::model::SuperElement* superElement = guiModel_->findSuperElement(sourceParent->deferredId);
        if (superElement != nullptr) {
            appendSuperElementDetails(targetParent, *superElement);
        }
        break;
    }
    case DeferredKind::BeamElementDetails: {
        const gt::model::BeamElement* beamElement = guiModel_->findBeamElement(sourceParent->deferredId);
        if (beamElement != nullptr) {
            appendBeamElementDetails(targetParent, *beamElement);
        }
        break;
    }
    default:
        break;
    }
}

void ModelTreeModel::appendNodeDetails(TreeNode* parent, const gt::model::GeneralizedNode& node) {
    if (isSinglePointNodeKind(node.kind) && node.subnodes.size() <= 1) {
        return;
    }
    appendChild(parent,
                QCoreApplication::translate("CGCS", "质量: %1 kg").arg(gt::model::generalizedNodeEffectiveMass(node), 0, 'g', 6));
    appendChild(parent, QCoreApplication::translate("CGCS", "密度: %1 kg/m3").arg(node.density, 0, 'g', 6));
    appendChild(parent,
                QCoreApplication::translate("CGCS", "实体体积: %1 m3").arg(gt::model::generalizedNodeMeshVolume(node), 0, 'g', 6));
    for (const auto& subnode : node.subnodes) {
        appendChild(parent,
                    formatSubnodeLabel(subnode),
                    {subnode.id},
                    {ItemKind::Subnode, subnode.id});
    }
}

void ModelTreeModel::appendNodeGroupMembers(TreeNode* parent, const gt::model::ItemGroup& group) {
    if (!group.summary.trimmed().isEmpty()) {
        appendChild(parent, group.summary);
    }
    for (int memberId : group.memberIds) {
        const gt::model::GeneralizedNode* node = guiModel_->findGeneralizedNode(memberId);
        if (node == nullptr) {
            continue;
        }
        TreeNode* entry = appendChild(parent,
                                      nodeTreeLabel(*node),
                                      interactiveSubnodeIds(guiModel_, *node),
                                      {ItemKind::GeneralizedNode, node->id});
        entry->deferredKind = DeferredKind::NodeDetails;
        entry->deferredId = node->id;
        entry->childrenLoaded = false;
    }
}

void ModelTreeModel::appendElementDetails(TreeNode* parent, const gt::model::Element& element) {
    if (gt::model::isAxialSpring(element)) {
        const double length = guiModel_ ? guiModel_->sequenceLengthPrecise(element.subnodeIds) : 0.;
        const auto rows = gt::ui::springProperties(element, length);
        for (const auto& row : rows) appendChild(parent, row.first + QStringLiteral("  ") + row.second);
        const auto ids = elementSubnodeIds(element);
        if (ids.size() == 2) appendChild(parent, QStringLiteral("A %1 ↔ B %2").arg(ids[0]).arg(ids[1]), ids);
        return;
    }
    if (gt::model::isContactElement(element)) {
        const double currentLength = guiModel_ != nullptr
                                         ? guiModel_->sequenceLengthPrecise(element.subnodeIds)
                                         : 0.0;
        appendChild(parent, QStringLiteral("family: contact"));
        appendChild(parent,
                    QCoreApplication::translate("CGCS", "类型: %1")
                        .arg(gt::model::isAdhesiveContactElement(element) ? QCoreApplication::translate("CGCS", "吸附")
                                                                          : QCoreApplication::translate("CGCS", "排斥")));
        appendChild(parent, QCoreApplication::translate("CGCS", "接触距离: %1").arg(element.contactDistance, 0, 'g', 6));
        appendChild(parent, QCoreApplication::translate("CGCS", "刚度 k: %1").arg(element.stiffness, 0, 'g', 6));
        appendChild(parent, QCoreApplication::translate("CGCS", "法向阻尼比 ζ: %1").arg(element.contactDampingRatio, 0, 'g', 6));
        appendChild(parent, QCoreApplication::translate("CGCS", "激活距离: %1").arg(element.contactActivationDistance, 0, 'g', 6));
        appendChild(parent, QCoreApplication::translate("CGCS", "光滑宽度: %1").arg(element.contactSmoothWidth, 0, 'g', 6));
        appendChild(parent, QCoreApplication::translate("CGCS", "当前间距: %1").arg(currentLength, 0, 'g', 6));
        if (element.subnodeIds.size() >= 2) {
            QStringList sequenceParts;
            sequenceParts.reserve(static_cast<qsizetype>(element.subnodeIds.size()));
            for (int subnodeId : element.subnodeIds) {
                sequenceParts.push_back(QString::number(subnodeId));
            }
            appendChild(parent,
                        QStringLiteral("subnodes: %1").arg(sequenceParts.join(QStringLiteral(" <-> "))),
                        elementSubnodeIds(element));
        }
        return;
    }
    const bool isMembrane = gt::model::isMembraneElement(element);
    const double currentLength = !isMembrane && guiModel_ != nullptr
                                     ? guiModel_->sequenceLengthPrecise(element.subnodeIds)
                                     : 0.0;
    const double currentArea = isMembrane && guiModel_ != nullptr
                                   ? guiModel_->membraneAreaPrecise(element.subnodeIds)
                                   : 0.0;
    appendChild(parent, QStringLiteral("type: %1").arg(element.analysisType));
    appendChild(parent,
                QStringLiteral("family: %1")
                    .arg(isMembrane ? QStringLiteral("membrane") : QStringLiteral("line")));
    appendChild(parent,
                QStringLiteral("%1: %2")
                    .arg(isMembrane ? QStringLiteral("Eh") : QStringLiteral("EA"))
                    .arg(element.stiffness, 0, 'g', 6));
    if (isMembrane) {
        appendChild(parent, QStringLiteral("E: %1").arg(element.elasticModulus, 0, 'g', 6));
        appendChild(parent, QStringLiteral("h: %1").arg(element.thickness, 0, 'g', 6));
        appendChild(parent, QStringLiteral("poisson ratio: %1").arg(element.poissonRatio, 0, 'g', 6));
        appendChild(parent, QStringLiteral("current area: %1").arg(currentArea, 0, 'g', 6));
        appendChild(parent,
                    QStringLiteral("reference area: %1").arg(membraneReferenceArea(element), 0, 'g', 6));
        appendChild(parent,
                    QStringLiteral("stress: %1").arg(displayedElementResponse(*guiModel_, element), 0, 'g', 6));
        appendChild(parent, QStringLiteral("density: %1").arg(element.density, 0, 'g', 6));
    } else {
        const QString sectionLabel = compactSectionLabel(element.sectionLibraryKind, element.sectionParameters);
        if (!sectionLabel.isEmpty()) {
            appendChild(parent, QStringLiteral("section: %1").arg(sectionLabel));
        }
        appendChild(parent, QStringLiteral("E: %1").arg(element.elasticModulus, 0, 'g', 6));
        appendChild(parent, QStringLiteral("A: %1").arg(element.area, 0, 'g', 6));
        appendChild(parent, QStringLiteral("current length: %1").arg(currentLength, 0, 'g', 6));
        appendChild(parent, QStringLiteral("rest length: %1").arg(element.restLength, 0, 'g', 6));
        appendChild(parent,
                    QStringLiteral("force: %1").arg(displayedElementResponse(*guiModel_, element), 0, 'g', 6));
        appendChild(parent, QStringLiteral("density: %1").arg(element.density, 0, 'g', 6));
    }
    if ((!isMembrane && element.subnodeIds.size() >= 2) || (isMembrane && element.subnodeIds.size() == 3)) {
        QStringList sequenceParts;
        sequenceParts.reserve(static_cast<qsizetype>(element.subnodeIds.size()));
        for (int subnodeId : element.subnodeIds) {
            sequenceParts.push_back(QString::number(subnodeId));
        }
        appendChild(parent,
                    QStringLiteral("subnodes: %1")
                        .arg(sequenceParts.join(isMembrane ? QStringLiteral(" , ") : QStringLiteral(" -> "))),
                    elementSubnodeIds(element));
    }
}

void ModelTreeModel::appendElementGroupMembers(TreeNode* parent, const gt::model::ItemGroup& group) {
    if (!group.summary.trimmed().isEmpty()) {
        appendChild(parent, group.summary);
    }
    const bool beamGroup = group.objectType.trimmed().compare(QStringLiteral("beam"), Qt::CaseInsensitive) == 0;
    for (int memberId : group.memberIds) {
        if (beamGroup) {
            const gt::model::BeamElement* beamElement = guiModel_->findBeamElement(memberId);
            if (beamElement == nullptr) {
                continue;
            }
            TreeNode* entry = appendChild(parent,
                                          beamElementTreeLabel(*beamElement),
                                          beamElementSubnodeIds(*beamElement),
                                          {ItemKind::BeamElement, beamElement->id});
            entry->deferredKind = DeferredKind::BeamElementDetails;
            entry->deferredId = beamElement->id;
            entry->childrenLoaded = false;
            continue;
        }
        const gt::model::Element* element = guiModel_->findElement(memberId);
        if (element == nullptr) {
            continue;
        }
        TreeNode* entry = appendChild(parent,
                                      elementTreeLabel(*element),
                                      elementSubnodeIds(*element),
                                      {ItemKind::Element, element->id});
        entry->deferredKind = DeferredKind::ElementDetails;
        entry->deferredId = element->id;
        entry->childrenLoaded = false;
    }
}

void ModelTreeModel::appendLoadGroupContents(TreeNode* parent, const gt::model::LoadGroup& group) {
    for (const auto& load : guiModel_->loads()) {
        if (load.groupId != group.id) {
            continue;
        }
        TreeNode* entry = appendChild(parent,
                                      QStringLiteral("%1 - [%2, %3, %4]")
                                          .arg(load.name)
                                          .arg(load.force.x(), 0, 'g', 4)
                                          .arg(load.force.y(), 0, 'g', 4)
                                          .arg(load.force.z(), 0, 'g', 4),
                                      load.targetSubnodeId > 0 ? QVector<int>{load.targetSubnodeId} : QVector<int>{},
                                      {ItemKind::Load, load.id});
        entry->deferredKind = DeferredKind::LoadDetails;
        entry->deferredId = load.id;
        entry->childrenLoaded = false;
    }
    for (const auto& load : guiModel_->lineLoads()) {
        if (load.groupId != group.id) {
            continue;
        }
        QVector<int> subnodeIds;
        QString targetLabel;
        if (load.targetKind == gt::model::LineLoadTargetKind::BeamElement) {
            const auto* beam = guiModel_->findBeamElement(load.targetElementId);
            targetLabel = QCoreApplication::translate("CGCS", "梁单元 %1").arg(load.targetElementId);
            if (beam != nullptr) {
                subnodeIds = {beam->startSubnodeId, beam->endSubnodeId};
            }
        } else {
            const auto* element = guiModel_->findElement(load.targetElementId);
            targetLabel = QCoreApplication::translate("CGCS", "线单元 %1").arg(load.targetElementId);
            if (element != nullptr) {
                subnodeIds = QVector<int>(element->subnodeIds.begin(), element->subnodeIds.end());
            }
        }
        TreeNode* entry = appendChild(parent,
                                      QCoreApplication::translate("CGCS", "%1 - 线荷载 [%2, %3, %4] / %5")
                                          .arg(load.name)
                                          .arg(load.load.x(), 0, 'g', 4)
                                          .arg(load.load.y(), 0, 'g', 4)
                                          .arg(load.load.z(), 0, 'g', 4)
                                          .arg(targetLabel),
                                      subnodeIds,
                                      {ItemKind::LineLoad, load.id});
        entry->deferredKind = DeferredKind::LineLoadDetails;
        entry->deferredId = load.id;
        entry->childrenLoaded = false;
    }
    for (const auto& load : guiModel_->surfaceLoads()) {
        if (load.groupId != group.id) {
            continue;
        }
        QVector<int> subnodeIds;
        const std::vector<int>& ids =
            load.projectedHullSubnodeIds.empty() ? load.targetSubnodeIds : load.projectedHullSubnodeIds;
        subnodeIds.reserve(static_cast<qsizetype>(ids.size()));
        for (int id : ids) {
            if (id > 0) {
                subnodeIds.push_back(id);
            }
        }
        TreeNode* entry = appendChild(parent,
                                      QCoreApplication::translate("CGCS", "%1 - 面荷载 [%2, %3, %4], 面积 %5")
                                          .arg(load.name)
                                          .arg(load.load.x(), 0, 'g', 4)
                                          .arg(load.load.y(), 0, 'g', 4)
                                          .arg(load.load.z(), 0, 'g', 4)
                                          .arg(load.referenceArea, 0, 'g', 4),
                                      subnodeIds,
                                      {ItemKind::SurfaceLoad, load.id});
        entry->deferredKind = DeferredKind::SurfaceLoadDetails;
        entry->deferredId = load.id;
        entry->childrenLoaded = false;
    }
    for (const auto& load : guiModel_->temperatureLoads()) {
        if (load.groupId != group.id) {
            continue;
        }
        QVector<int> subnodeIds;
        int lineCount = 0;
        int beamCount = 0;
        for (const auto& target : load.targets) {
            if (target.kind == gt::model::TemperatureLoadTargetKind::BeamElement) {
                ++beamCount;
                const auto* beam = guiModel_->findBeamElement(target.elementId);
                if (beam != nullptr) {
                    subnodeIds.push_back(beam->startSubnodeId);
                    subnodeIds.push_back(beam->endSubnodeId);
                }
            } else {
                ++lineCount;
                const auto* element = guiModel_->findElement(target.elementId);
                if (element != nullptr) {
                    for (int subnodeId : element->subnodeIds) {
                        subnodeIds.push_back(subnodeId);
                    }
                }
            }
        }
        std::sort(subnodeIds.begin(), subnodeIds.end());
        subnodeIds.erase(std::unique(subnodeIds.begin(), subnodeIds.end()), subnodeIds.end());
        const double thermalStrain = load.deltaTemperature * load.thermalExpansionCoefficient;
        TreeNode* entry = appendChild(parent,
                                      QStringLiteral("%1 - temperature dT %2, alpha %3, strain %4, targets %5")
                                          .arg(load.name)
                                          .arg(load.deltaTemperature, 0, 'g', 4)
                                          .arg(load.thermalExpansionCoefficient, 0, 'g', 4)
                                          .arg(thermalStrain, 0, 'g', 4)
                                          .arg(lineCount + beamCount),
                                      subnodeIds,
                                      {ItemKind::TemperatureLoad, load.id});
        entry->deferredKind = DeferredKind::TemperatureLoadDetails;
        entry->deferredId = load.id;
        entry->childrenLoaded = false;
    }
    for (const auto& load : guiModel_->inflationLoads()) {
        if (load.groupId != group.id) {
            continue;
        }
        QVector<int> subnodeIds;
        for (int elementId : load.targetMembraneElementIds) {
            const auto* element = guiModel_->findElement(elementId);
            if (element == nullptr) {
                continue;
            }
            for (int subnodeId : element->subnodeIds) {
                subnodeIds.push_back(subnodeId);
            }
        }
        std::sort(subnodeIds.begin(), subnodeIds.end());
        subnodeIds.erase(std::unique(subnodeIds.begin(), subnodeIds.end()), subnodeIds.end());
        const QString modeLabel =
            load.pressureMode == gt::model::InflationPressureMode::SealedGas
                ? QCoreApplication::translate("CGCS", "封闭气体")
                : QCoreApplication::translate("CGCS", "恒定压差");
        TreeNode* entry = appendChild(parent,
                                      QCoreApplication::translate("CGCS", "%1 - 充气 %2, 初始压差 %3 Pa, 膜单元 %4")
                                          .arg(load.name)
                                          .arg(modeLabel)
                                          .arg(load.initialGaugePressure, 0, 'g', 4)
                                          .arg(static_cast<int>(load.targetMembraneElementIds.size())),
                                      subnodeIds,
                                      {ItemKind::InflationLoad, load.id});
        entry->deferredKind = DeferredKind::InflationLoadDetails;
        entry->deferredId = load.id;
        entry->childrenLoaded = false;
    }
}

void ModelTreeModel::appendLoadDetails(TreeNode* parent, const gt::model::PointLoad& load) {
    appendChild(parent,
                QStringLiteral("target subnode: %1").arg(load.targetSubnodeId),
                load.targetSubnodeId > 0 ? QVector<int>{load.targetSubnodeId} : QVector<int>{});
}

void ModelTreeModel::appendLineLoadDetails(TreeNode* parent, const gt::model::LineLoad& load) {
    appendChild(parent,
                load.targetKind == gt::model::LineLoadTargetKind::BeamElement
                    ? QStringLiteral("target: beam element %1").arg(load.targetElementId)
                    : QStringLiteral("target: line element %1").arg(load.targetElementId));
    appendChild(parent, QStringLiteral("reference length: %1").arg(load.referenceLength, 0, 'g', 6));
    appendChild(parent,
                QStringLiteral("load: [%1, %2, %3] N/m")
                    .arg(load.load.x(), 0, 'g', 6)
                    .arg(load.load.y(), 0, 'g', 6)
                    .arg(load.load.z(), 0, 'g', 6));
}

void ModelTreeModel::appendSurfaceLoadDetails(TreeNode* parent, const gt::model::SurfaceLoad& load) {
    appendChild(parent, QStringLiteral("target: fitted node patch"));
    appendChild(parent, QStringLiteral("area: %1").arg(load.referenceArea, 0, 'g', 6));
    appendChild(parent, QStringLiteral("fit RMS: %1").arg(load.fitRms, 0, 'g', 6));
    QStringList ids;
    for (int subnodeId : load.projectedHullSubnodeIds) {
        ids.push_back(QString::number(subnodeId));
    }
    appendChild(parent,
                QStringLiteral("hull subnodes: %1").arg(ids.join(QStringLiteral(" -> "))),
                QVector<int>(load.projectedHullSubnodeIds.begin(), load.projectedHullSubnodeIds.end()));
}

void ModelTreeModel::appendTemperatureLoadDetails(TreeNode* parent, const gt::model::TemperatureLoad& load) {
    int lineCount = 0;
    int beamCount = 0;
    QVector<int> subnodeIds;
    for (const auto& target : load.targets) {
        if (target.kind == gt::model::TemperatureLoadTargetKind::BeamElement) {
            ++beamCount;
            if (const auto* beam = guiModel_->findBeamElement(target.elementId); beam != nullptr) {
                subnodeIds.push_back(beam->startSubnodeId);
                subnodeIds.push_back(beam->endSubnodeId);
            }
        } else {
            ++lineCount;
            if (const auto* element = guiModel_->findElement(target.elementId); element != nullptr) {
                for (int subnodeId : element->subnodeIds) {
                    subnodeIds.push_back(subnodeId);
                }
            }
        }
    }
    std::sort(subnodeIds.begin(), subnodeIds.end());
    subnodeIds.erase(std::unique(subnodeIds.begin(), subnodeIds.end()), subnodeIds.end());
    appendChild(parent, QStringLiteral("targets: %1 line, %2 beam").arg(lineCount).arg(beamCount), subnodeIds);
    appendChild(parent, QStringLiteral("delta temperature: %1").arg(load.deltaTemperature, 0, 'g', 6));
    appendChild(parent,
                QStringLiteral("thermal expansion coefficient: %1")
                    .arg(load.thermalExpansionCoefficient, 0, 'g', 6));
    appendChild(parent,
                QStringLiteral("thermal strain: %1")
                    .arg(load.deltaTemperature * load.thermalExpansionCoefficient, 0, 'g', 6));
}

void ModelTreeModel::appendInflationLoadDetails(TreeNode* parent, const gt::model::InflationLoad& load) {
    QVector<int> subnodeIds;
    for (int elementId : load.targetMembraneElementIds) {
        if (const auto* element = guiModel_->findElement(elementId); element != nullptr) {
            for (int subnodeId : element->subnodeIds) {
                subnodeIds.push_back(subnodeId);
            }
        }
    }
    std::sort(subnodeIds.begin(), subnodeIds.end());
    subnodeIds.erase(std::unique(subnodeIds.begin(), subnodeIds.end()), subnodeIds.end());
    appendChild(parent,
                QCoreApplication::translate("CGCS", "目标膜单元: %1")
                    .arg(static_cast<int>(load.targetMembraneElementIds.size())),
                subnodeIds);
    appendChild(parent,
                QCoreApplication::translate("CGCS", "压力模式: %1")
                    .arg(load.pressureMode == gt::model::InflationPressureMode::SealedGas
                             ? QCoreApplication::translate("CGCS", "封闭气体")
                             : QCoreApplication::translate("CGCS", "恒定压差")));
    appendChild(parent, QCoreApplication::translate("CGCS", "初始压差: %1 Pa").arg(load.initialGaugePressure, 0, 'g', 6));
    if (load.pressureMode == gt::model::InflationPressureMode::SealedGas) {
        appendChild(parent, QCoreApplication::translate("CGCS", "外界压力: %1 Pa").arg(load.externalPressure, 0, 'g', 6));
        double currentVolume = 0.0;
        if (guiModel_->inflationCavityVolume(load.targetMembraneElementIds,
                                             load.closureMode,
                                             &currentVolume)) {
            appendChild(parent, QCoreApplication::translate("CGCS", "当前体积: %1 m3").arg(currentVolume, 0, 'g', 6));
            appendChild(parent,
                        QCoreApplication::translate("CGCS", "体积差 ΔV: %1 m3")
                            .arg(load.referenceVolume - currentVolume, 0, 'g', 6));
        } else {
            appendChild(parent, QCoreApplication::translate("CGCS", "当前体积: 无法计算"));
        }
        appendChild(parent,
                    load.referenceVolume > 0.0
                        ? QCoreApplication::translate("CGCS", "参考体积: %1 m3").arg(load.referenceVolume, 0, 'g', 6)
                        : QCoreApplication::translate("CGCS", "参考体积: 自动计算"));
        appendChild(parent, QCoreApplication::translate("CGCS", "气体温度: %1 K").arg(load.gasTemperature, 0, 'g', 6));
        appendChild(parent,
                    load.volumeRegularization > 0.0
                        ? QCoreApplication::translate("CGCS", "体积正则化: %1 m3").arg(load.volumeRegularization, 0, 'g', 6)
                        : QCoreApplication::translate("CGCS", "体积正则化: 自动计算"));
    }
    appendChild(parent,
                QCoreApplication::translate("CGCS", "封闭方式: %1")
                    .arg(load.closureMode == gt::model::InflationClosureMode::AutoPlanarCap
                             ? QCoreApplication::translate("CGCS", "自动平面封底")
                             : QCoreApplication::translate("CGCS", "闭合膜壳")));
    appendChild(parent,
                QCoreApplication::translate("CGCS", "方向: %1")
                    .arg(load.reverseDirection ? QCoreApplication::translate("CGCS", "反向") : QCoreApplication::translate("CGCS", "向外")));
}

void ModelTreeModel::appendConstraintDetails(TreeNode* parent, const gt::model::Constraint& constraint) {
    if (!constraint.subnodeIds.empty()) {
        QStringList ids;
        for (int subnodeId : constraint.subnodeIds) {
            ids.push_back(QString::number(subnodeId));
        }
        appendChild(parent,
                    QStringLiteral("subnodes: %1").arg(ids.join(QStringLiteral(", "))),
                    QVector<int>(constraint.subnodeIds.begin(), constraint.subnodeIds.end()));
    }
    if (constraint.type == QStringLiteral("Support")) {
        appendChild(parent,
                    QStringLiteral("position: [%1, %2, %3]")
                        .arg(constraint.prescribedTranslation.x(), 0, 'g', 6)
                        .arg(constraint.prescribedTranslation.y(), 0, 'g', 6)
                        .arg(constraint.prescribedTranslation.z(), 0, 'g', 6),
                    QVector<int>(constraint.subnodeIds.begin(), constraint.subnodeIds.end()));
        appendChild(parent,
                    QStringLiteral("fixed: [%1, %2, %3]")
                        .arg(constraint.fixedTranslations[0] ? QStringLiteral("x") : QStringLiteral("-"))
                        .arg(constraint.fixedTranslations[1] ? QStringLiteral("y") : QStringLiteral("-"))
                        .arg(constraint.fixedTranslations[2] ? QStringLiteral("z") : QStringLiteral("-")));
        if (constraint.fixedRotations[0] || constraint.fixedRotations[1] || constraint.fixedRotations[2]) {
            appendChild(parent,
                        QStringLiteral("rotation: [%1, %2, %3]")
                            .arg(constraint.fixedRotations[0] ? QStringLiteral("rx") : QStringLiteral("-"))
                            .arg(constraint.fixedRotations[1] ? QStringLiteral("ry") : QStringLiteral("-"))
                            .arg(constraint.fixedRotations[2] ? QStringLiteral("rz") : QStringLiteral("-")));
        }
    } else if (constraint.type == QStringLiteral("Cylindrical")
               || constraint.type == QStringLiteral("Prismatic")) {
        appendChild(parent, QStringLiteral("ratio a: %1").arg(constraint.ratio, 0, 'g', 6));
    } else {
        appendChild(parent, QStringLiteral("anchors: %1").arg(static_cast<int>(constraint.subnodeIds.size())));
    }
    if (constraint.stiffness.sliding > 0.0) {
        appendChild(parent, QCoreApplication::translate("CGCS", "滑动刚度: %1 N/m").arg(constraint.stiffness.sliding, 0, 'g', 8));
    }
    if (constraint.stiffness.rotational > 0.0) {
        appendChild(parent, QCoreApplication::translate("CGCS", "转动刚度: %1 N·m/rad").arg(constraint.stiffness.rotational, 0, 'g', 8));
    }
}

void ModelTreeModel::appendSuperElementDetails(TreeNode* parent, const gt::model::SuperElement& superElement) {
    appendChild(parent,
                QCoreApplication::translate("CGCS", "启用: %1").arg(superElement.enabled ? QCoreApplication::translate("CGCS", "是") : QCoreApplication::translate("CGCS", "否")));
    appendChild(parent, QCoreApplication::translate("CGCS", "节点数: %1").arg(static_cast<int>(superElement.subnodeIds.size())));
    appendChild(parent,
                QCoreApplication::translate("CGCS", "矩阵: %1 x %2")
                    .arg(superElement.stiffnessMatrix.rows())
                    .arg(superElement.stiffnessMatrix.cols()));
    if (!superElement.subnodeIds.empty()) {
        QStringList ids;
        ids.reserve(static_cast<qsizetype>(superElement.subnodeIds.size()));
        for (int subnodeId : superElement.subnodeIds) {
            ids.push_back(QString::number(subnodeId));
        }
        appendChild(parent,
                    QCoreApplication::translate("CGCS", "子节点: %1").arg(ids.join(QStringLiteral(", "))),
                    superElementSubnodeIds(superElement));
    }
}

void ModelTreeModel::appendBeamElementDetails(TreeNode* parent, const gt::model::BeamElement& beamElement) {
    appendChild(parent,
                QCoreApplication::translate("CGCS", "启用: %1").arg(beamElement.enabled ? QCoreApplication::translate("CGCS", "是") : QCoreApplication::translate("CGCS", "否")));
    appendChild(parent,
                QCoreApplication::translate("CGCS", "端点: %1 - %2").arg(beamElement.startSubnodeId).arg(beamElement.endSubnodeId),
                beamElementSubnodeIds(beamElement));
    appendChild(parent, QStringLiteral("E: %1").arg(beamElement.elasticModulus, 0, 'g', 6));
    appendChild(parent, QStringLiteral("A: %1").arg(beamElement.area, 0, 'g', 6));
    appendChild(parent, QStringLiteral("Iy: %1").arg(beamElement.inertiaY, 0, 'g', 6));
    appendChild(parent, QStringLiteral("Iz: %1").arg(beamElement.inertiaZ, 0, 'g', 6));
    appendChild(parent, QStringLiteral("J: %1").arg(beamElement.torsionConstant, 0, 'g', 6));
    appendChild(parent, QStringLiteral("density: %1").arg(beamElement.density, 0, 'g', 6));
    appendChild(parent, QStringLiteral("ν: %1").arg(beamElement.poissonRatio, 0, 'g', 6));
    const QString sectionLabel = compactSectionLabel(beamElement.sectionLibraryKind, beamElement.sectionParameters);
    if (!sectionLabel.isEmpty()) {
        appendChild(parent, QStringLiteral("section: %1").arg(sectionLabel));
    }
}

bool ModelTreeModel::ownsNodePointer(const TreeNode* node) const {
    if (node == nullptr || root_ == nullptr) {
        return false;
    }
    return node == root_.get() || liveNodes_.contains(node);
}

bool ModelTreeModel::indexBelongsToModel(const QModelIndex& index) const {
    if (!index.isValid()) {
        return true;
    }
    if (index.model() != this) {
        return false;
    }
    return ownsNodePointer(static_cast<const TreeNode*>(index.internalPointer()));
}

ModelTreeModel::TreeNode* ModelTreeModel::nodeFromIndex(const QModelIndex& index) const {
    if (!index.isValid()) {
        return root_.get();
    }
    if (!indexBelongsToModel(index)) {
        return nullptr;
    }
    return static_cast<TreeNode*>(index.internalPointer());
}

QModelIndex ModelTreeModel::indexForNode(const TreeNode* node) const {
    if (node == nullptr || node == root_.get() || node->parent == nullptr) {
        return {};
    }

    const TreeNode* parentNode = node->parent;
    for (std::size_t row = 0; row < parentNode->children.size(); ++row) {
        if (parentNode->children[row].get() == node) {
            return createIndex(static_cast<int>(row), 0, const_cast<TreeNode*>(node));
        }
    }
    return {};
}

qulonglong ModelTreeModel::itemRefKey(ItemKind kind, int id) {
    return (static_cast<qulonglong>(static_cast<unsigned int>(kind)) << 32)
           | static_cast<unsigned int>(id);
}

bool ModelTreeModel::deferredBranchCanContain(DeferredKind deferredKind, ItemKind targetKind) {
    switch (deferredKind) {
    case DeferredKind::GeneralizedNodeRoot:
        return targetKind == ItemKind::GeneralizedNode
               || targetKind == ItemKind::NodeGroup
               || targetKind == ItemKind::Subnode;
    case DeferredKind::NodeGroupMembers:
        return targetKind == ItemKind::GeneralizedNode
               || targetKind == ItemKind::Subnode;
    case DeferredKind::NodeDetails:
        return targetKind == ItemKind::Subnode;
    case DeferredKind::ElementRoot:
        return targetKind == ItemKind::Element
               || targetKind == ItemKind::ElementGroup
               || targetKind == ItemKind::SuperElement
               || targetKind == ItemKind::BeamElement;
    case DeferredKind::ElementGroupMembers:
        return targetKind == ItemKind::Element
               || targetKind == ItemKind::BeamElement;
    case DeferredKind::LoadRoot:
        return targetKind == ItemKind::Load
               || targetKind == ItemKind::LineLoad
               || targetKind == ItemKind::SurfaceLoad
               || targetKind == ItemKind::TemperatureLoad
               || targetKind == ItemKind::InflationLoad
               || targetKind == ItemKind::LoadGroup;
    case DeferredKind::LoadGroupContents:
        return targetKind == ItemKind::Load
               || targetKind == ItemKind::LineLoad
               || targetKind == ItemKind::SurfaceLoad
               || targetKind == ItemKind::TemperatureLoad
               || targetKind == ItemKind::InflationLoad;
    case DeferredKind::LineLoadDetails:
        return targetKind == ItemKind::LineLoad;
    case DeferredKind::SurfaceLoadDetails:
        return targetKind == ItemKind::SurfaceLoad;
    case DeferredKind::TemperatureLoadDetails:
        return targetKind == ItemKind::TemperatureLoad;
    case DeferredKind::InflationLoadDetails:
        return targetKind == ItemKind::InflationLoad;
    case DeferredKind::ConstraintRoot:
        return targetKind == ItemKind::Constraint;
    case DeferredKind::SuperElementRoot:
        return targetKind == ItemKind::SuperElement;
    case DeferredKind::BeamElementDetails:
        return targetKind == ItemKind::BeamElement;
    default:
        return false;
    }
}

ModelTreeModel::TreeNode* ModelTreeModel::findNodeForItemRef(TreeNode* parent, ItemKind kind, int id) {
    if (parent == nullptr) {
        return nullptr;
    }
    if (id > 0) {
        const auto cachedIt = itemNodeCache_.constFind(itemRefKey(kind, id));
        if (cachedIt != itemNodeCache_.constEnd() && *cachedIt != nullptr) {
            return *cachedIt;
        }
    }
    if (parent->itemRef.kind == kind && parent->itemRef.id == id) {
        if (id > 0) {
            itemNodeCache_.insert(itemRefKey(kind, id), parent);
        }
        return parent;
    }

    if (!parent->childrenLoaded
        && parent->deferredKind != DeferredKind::None
        && deferredBranchCanContain(parent->deferredKind, kind)) {
        ensureChildrenLoaded(indexForNode(parent));
    }

    for (const auto& child : parent->children) {
        TreeNode* match = findNodeForItemRef(child.get(), kind, id);
        if (match != nullptr) {
            return match;
        }
    }
    return nullptr;
}

ModelTreeModel::TreeNode* ModelTreeModel::findBestNodeForSubnodeIds(TreeNode* parent,
                                                                    const QVector<int>& subnodeIds) const {
    if (parent == nullptr || subnodeIds.isEmpty()) {
        return nullptr;
    }

    if (!parent->childrenLoaded && parent->deferredKind != DeferredKind::None) {
        const_cast<ModelTreeModel*>(this)->ensureChildrenLoaded(indexForNode(parent));
    }

    auto containsAllIds = [&subnodeIds](const QVector<int>& nodeIds) {
        if (nodeIds.isEmpty()) {
            return false;
        }
        for (int id : subnodeIds) {
            if (!nodeIds.contains(id)) {
                return false;
            }
        }
        return true;
    };

    auto priority = [](ItemKind kind) {
        switch (kind) {
        case ItemKind::Element:
            return 100;
        case ItemKind::ElementGroup:
            return 95;
        case ItemKind::Load:
        case ItemKind::LineLoad:
        case ItemKind::SurfaceLoad:
        case ItemKind::TemperatureLoad:
        case ItemKind::InflationLoad:
            return 90;
        case ItemKind::Constraint:
            return 80;
        case ItemKind::SuperElement:
        case ItemKind::BeamElement:
            return 75;
        case ItemKind::Subnode:
            return 70;
        case ItemKind::NodeGroup:
            return 60;
        case ItemKind::GeneralizedNode:
            return 50;
        default:
            return 0;
        }
    };

    TreeNode* best = nullptr;
    if (containsAllIds(parent->subnodeIds) && priority(parent->itemRef.kind) > 0) {
        best = parent;
    }

    for (const auto& child : parent->children) {
        TreeNode* match = findBestNodeForSubnodeIds(child.get(), subnodeIds);
        if (match == nullptr) {
            continue;
        }
        if (best == nullptr) {
            best = match;
            continue;
        }

        const bool matchExact = match->subnodeIds.size() == subnodeIds.size();
        const bool bestExact = best->subnodeIds.size() == subnodeIds.size();
        if (matchExact != bestExact) {
            if (matchExact) {
                best = match;
            }
            continue;
        }

        const int matchPriority = priority(match->itemRef.kind);
        const int bestPriority = priority(best->itemRef.kind);
        if (matchPriority != bestPriority) {
            if (matchPriority > bestPriority) {
                best = match;
            }
            continue;
        }

        if (match->subnodeIds.size() < best->subnodeIds.size()) {
            best = match;
        }
    }
    return best;
}

ModelTreeModel::TreeNode* ModelTreeModel::appendChild(TreeNode* parent,
                                                      QString text,
                                                      QVector<int> subnodeIds,
                                                      ItemRef itemRef) {
    auto child = std::make_unique<TreeNode>();
    child->text = std::move(text);
    child->subnodeIds = std::move(subnodeIds);
    child->itemRef = itemRef;
    child->parent = parent;
    liveNodes_.insert(child.get());
    parent->children.push_back(std::move(child));
    return parent->children.back().get();
}
