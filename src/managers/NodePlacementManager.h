#pragma once

#include <QObject>
#include <QPointer>
#include <QString>
#include <QVector3D>
#include <functional>

class NodeCreationDialog;
class SceneViewportWidget;
class QWidget;

// 创建节点对话框（非模态）与绘图区放置模式的协调：鼠标在绘图区悬停时，把捕捉点/工作平面点
// 实时写入对话框坐标并显示预览；单击即按当前坐标创建单节点。也可不点输入框直接键入坐标回车
// （x,y,z 绝对、@dx,dy,dz 相对上一点等，由绘图区解析）；“批量导入”从坐标文件一次创建多个节点。
// 鼠标离开绘图区时对话框坐标恢复为悬停前的值，键入的坐标不会被路过的鼠标冲掉。
class NodePlacementManager : public QObject {
    Q_OBJECT

public:
    struct Callbacks {
        std::function<void(NodeCreationDialog&)> applyCreation;
        std::function<void()> clearStatusText;
        // 批量导入：弹出导入对话框并创建节点，返回新建节点数。
        std::function<int(NodeCreationDialog&)> importNodes;
    };

    NodePlacementManager(SceneViewportWidget* viewport, QWidget* ownerWidget, Callbacks callbacks);
    ~NodePlacementManager() override;

    void open();
    void close();
    bool isOpen() const noexcept;
    // Esc：关闭对话框。返回 true 表示已处理（键入坐标框非空时 Esc 先由绘图区清空输入）。
    bool handleEscape();

private:
    void syncPlacementMode();
    void pushSettings();
    void createAt(const QVector3D& point);
    void importNodes();
    void handleHovered(const QVector3D& point, int snapKind, int planeAxis);
    void handleClicked(const QVector3D& point, int snapKind, int planeAxis);
    void handleHoverLeft();
    void handlePickModeEnded();

    SceneViewportWidget* viewport_ = nullptr;
    QPointer<QWidget> ownerWidget_;
    Callbacks callbacks_;
    QPointer<NodeCreationDialog> dialog_;
    // 悬停开始前对话框中的坐标，离开绘图区时写回。
    QVector3D committedPoint_ = QVector3D(0.0f, 0.0f, 0.0f);
    bool hovering_ = false;
    // 上一个创建的节点：键入 @dx,dy,dz 相对坐标与直接距离的基点。
    bool hasLastPoint_ = false;
    QVector3D lastPoint_ = QVector3D(0.0f, 0.0f, 0.0f);
    // 自身切换拾取模式期间忽略 pickModeEnded。
    bool changingMode_ = false;
    bool resumeQueued_ = false;
};
