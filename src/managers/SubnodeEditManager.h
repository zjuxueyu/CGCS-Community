#pragma once

#include <QList>
#include <QObject>
#include <QPointer>
#include <QString>
#include <QVector3D>
#include <functional>

class QWidget;
class SceneViewportWidget;
class SubnodeEditorDialog;

namespace gt::model {
class GuiModel;
}

// 刚体子节点编辑：对话框列出所选刚体的子节点；绘图区进入放置拾取模式，只捕捉该刚体的
// 特征点/表面（添加）或其子节点（选择），并以实心/空心标记显示子节点的启用/停用状态。
class SubnodeEditManager : public QObject {
    Q_OBJECT

public:
    struct Callbacks {
        std::function<bool()> prepareMutation;
        std::function<void()> discardMutation;
        // 模型修改后的统一刷新（设计状态复位、模型树、脏标记）。
        std::function<void()> afterMutation;
        std::function<void(const QString&)> setStatusText;
        std::function<void()> clearStatusText;
    };

    SubnodeEditManager(gt::model::GuiModel& guiModel, SceneViewportWidget* viewport, QWidget* ownerWidget, Callbacks callbacks);
    ~SubnodeEditManager() override;

    // nodeId<=0 时打开后在对话框中选择刚体或去绘图区点选。
    void open(int nodeId);
    void close();
    bool isOpen() const noexcept;
    bool handleEscape();
    // 模型在别处改变（撤销、删除等）后同步列表与绘图区标记。
    void refreshFromModel();
    SubnodeEditorDialog* dialog() const;

    // 以下操作供界面与测试调用。
    bool addSubnodeAt(const QVector3D& point);
    bool setSelectedActive(bool active, bool confirmDependencies = true);
    bool removeSelected(bool confirm = true);

private:
    void setTarget(int nodeId);
    void refreshDialog();
    void syncViewportMode();
    void rebuildMarkers();
    void handleHovered(const QVector3D& point, int snapKind, int planeAxis);
    void handleClicked(const QVector3D& point, int snapKind, int planeAxis);
    void handlePickModeEnded();
    void handleOwnerPicked(int ownerId);
    bool confirmDependencies(const QList<int>& ids, const QString& action);

    gt::model::GuiModel& guiModel_;
    SceneViewportWidget* viewport_ = nullptr;
    QPointer<QWidget> ownerWidget_;
    Callbacks callbacks_;
    QPointer<SubnodeEditorDialog> dialog_;
    int targetId_ = 0;
    bool pickingOwner_ = false;
    bool changingMode_ = false;
    bool resumeQueued_ = false;
    bool refreshing_ = false;
};
