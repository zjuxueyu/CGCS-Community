#pragma once

#include <QAbstractItemModel>
#include <QHash>
#include <QSet>
#include <QVector>
#include <memory>
#include <vector>

#include "model/GuiModel.h"

class ModelTreeModel : public QAbstractItemModel {
    Q_OBJECT

public:
    enum class ItemKind {
        None,
        GeneralizedNode,
        NodeGroup,
        Subnode,
        Element,
        ElementGroup,
        LoadGroup,
        Load,
        LineLoad,
        SurfaceLoad,
        TemperatureLoad,
        InflationLoad,
        Constraint,
        SuperElement,
        BeamElement
    };

    struct ItemRef {
        ItemKind kind = ItemKind::None;
        int id = 0;
    };

    explicit ModelTreeModel(QObject* parent = nullptr);
    ~ModelTreeModel() override;

    void setGuiModel(const gt::model::GuiModel* guiModel);

    QModelIndex index(int row, int column, const QModelIndex& parent = QModelIndex()) const override;
    QModelIndex parent(const QModelIndex& child) const override;
    int rowCount(const QModelIndex& parent = QModelIndex()) const override;
    int columnCount(const QModelIndex& parent = QModelIndex()) const override;
    QVariant data(const QModelIndex& index, int role = Qt::DisplayRole) const override;
    QVariant headerData(int section, Qt::Orientation orientation, int role = Qt::DisplayRole) const override;
    Qt::ItemFlags flags(const QModelIndex& index) const override;
    bool hasChildren(const QModelIndex& parent = QModelIndex()) const override;
    QVector<int> subnodeIdsForIndex(const QModelIndex& index) const;
    ItemRef itemRefForIndex(const QModelIndex& index) const;
    QModelIndex indexForItemRef(ItemKind kind, int id);
    QModelIndex bestIndexForSubnodeIds(const QVector<int>& subnodeIds) const;
    void ensureChildrenLoaded(const QModelIndex& index);

private:
    enum class DeferredKind {
        None,
        GeneralizedNodeRoot,
        NodeDetails,
        NodeGroupMembers,
        ElementRoot,
        ElementDetails,
        ElementGroupMembers,
        LoadRoot,
        LoadGroupContents,
        LoadDetails,
        LineLoadDetails,
        SurfaceLoadDetails,
        TemperatureLoadDetails,
        InflationLoadDetails,
        ConstraintRoot,
        ConstraintDetails,
        SuperElementRoot,
        SuperElementDetails,
        BeamElementDetails
    };

    struct TreeNode {
        QString text;
        QVector<int> subnodeIds;
        ItemRef itemRef;
        TreeNode* parent = nullptr;
        DeferredKind deferredKind = DeferredKind::None;
        int deferredId = 0;
        bool childrenLoaded = true;
        // 用户起的名称（如分组名）原样显示，不经 zhText 翻译。
        bool literalText = false;
        std::vector<std::unique_ptr<TreeNode>> children;
    };

    void rebuildTree();
    void buildDeferredChildren(const TreeNode* sourceParent, TreeNode* targetParent);
    void appendNodeDetails(TreeNode* parent, const gt::model::GeneralizedNode& node);
    void appendNodeGroupMembers(TreeNode* parent, const gt::model::ItemGroup& group);
    void appendElementDetails(TreeNode* parent, const gt::model::Element& element);
    void appendElementGroupMembers(TreeNode* parent, const gt::model::ItemGroup& group);
    void appendLoadGroupContents(TreeNode* parent, const gt::model::LoadGroup& group);
    void appendLoadDetails(TreeNode* parent, const gt::model::PointLoad& load);
    void appendLineLoadDetails(TreeNode* parent, const gt::model::LineLoad& load);
    void appendSurfaceLoadDetails(TreeNode* parent, const gt::model::SurfaceLoad& load);
    void appendTemperatureLoadDetails(TreeNode* parent, const gt::model::TemperatureLoad& load);
    void appendInflationLoadDetails(TreeNode* parent, const gt::model::InflationLoad& load);
    void appendConstraintDetails(TreeNode* parent, const gt::model::Constraint& constraint);
    void appendSuperElementDetails(TreeNode* parent, const gt::model::SuperElement& superElement);
    void appendBeamElementDetails(TreeNode* parent, const gt::model::BeamElement& beamElement);
    bool ownsNodePointer(const TreeNode* node) const;
    bool indexBelongsToModel(const QModelIndex& index) const;
    TreeNode* nodeFromIndex(const QModelIndex& index) const;
    QModelIndex indexForNode(const TreeNode* node) const;
    static qulonglong itemRefKey(ItemKind kind, int id);
    static bool deferredBranchCanContain(DeferredKind deferredKind, ItemKind targetKind);
    TreeNode* findNodeForItemRef(TreeNode* parent, ItemKind kind, int id);
    TreeNode* findBestNodeForSubnodeIds(TreeNode* parent, const QVector<int>& subnodeIds) const;
    TreeNode* appendChild(TreeNode* parent,
                          QString text,
                          QVector<int> subnodeIds = {},
                          ItemRef itemRef = {});

    std::unique_ptr<TreeNode> root_;
    const gt::model::GuiModel* guiModel_ = nullptr;
    QHash<qulonglong, TreeNode*> itemNodeCache_;
    // Every node below root_, so validating an index is O(1); the view checks
    // one per row it lays out, which made a tree walk O(n^2) for big models.
    QSet<const TreeNode*> liveNodes_;
};
