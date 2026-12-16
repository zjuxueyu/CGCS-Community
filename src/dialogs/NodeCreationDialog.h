#pragma once

#include <array>
#include <QDialog>
#include <QString>
#include <QVector3D>

#include "modelling/PlacementSnapService.h"

class QComboBox;
class QLabel;
class QPushButton;
class QCheckBox;

namespace gt::ui {
class UnitValueWidget;
}

// 创建单节点（非模态）。坐标可在对话框中输入、在绘图区单击放置，或不点输入框直接键入
// x,y,z 回车（见 SceneViewportWidget 的键入坐标）；也可从坐标文件批量导入。
// 三维实体节点在“实体建模”中创建，这里不再提供。
class NodeCreationDialog : public QDialog {
    Q_OBJECT

public:
    struct Result {
        float mass = 0.0f;
        std::array<double, 3> coord = {0.0, 0.0, 0.0};
    };

    // 绘图区放置设置。workPlane：0=自动 1=XY 2=XZ 3=YZ；
    // planeOffsets 为各坐标平面位置：[0]=YZ 平面的 X，[1]=XZ 平面的 Y，[2]=XY 平面的 Z。
    struct PlacementOptions {
        int workPlane = 0;
        std::array<double, 3> planeOffsets = {0.0, 0.0, 0.0};
        gt::modelling::SnapFilter snapFilter;
    };

    explicit NodeCreationDialog(QWidget* parent = nullptr);

    Result result() const;

    // —— 绘图区放置 ——
    QVector3D placementPoint() const;
    // 程序写入坐标，不触发 coordinatesEdited。
    void setPlacementPoint(const QVector3D& point);
    // 用户正在对话框里键入坐标（对话框激活且焦点在坐标框）时，鼠标悬停不应覆盖输入。
    bool isEditingCoordinates() const;
    PlacementOptions placementOptions() const;
    // 自动工作平面随视角切换时，同步平面位置输入框的标签与数值。
    void setActivePlaneAxis(int axis);

signals:
    void applyRequested();
    void placementOptionsChanged();
    // 用户手动修改了坐标。
    void coordinatesEdited();
    void batchImportRequested();

private:
    void refreshPlaneOffsetEditor();

    gt::ui::UnitValueWidget* massSpin_ = nullptr;
    std::array<gt::ui::UnitValueWidget*, 3> coordSpins_{};
    QComboBox* workPlaneCombo_ = nullptr;
    QLabel* planeOffsetLabel_ = nullptr;
    gt::ui::UnitValueWidget* planeOffsetSpin_ = nullptr;
    QCheckBox* snapNodeCheck_ = nullptr;
    QCheckBox* snapCornerCheck_ = nullptr;
    QCheckBox* snapEdgeMidpointCheck_ = nullptr;
    QCheckBox* snapCircleCenterCheck_ = nullptr;
    QCheckBox* snapMemberMidpointCheck_ = nullptr;
    QCheckBox* snapFaceCenterCheck_ = nullptr;
    std::array<double, 3> planeOffsets_ = {0.0, 0.0, 0.0};
    int activePlaneAxis_ = 2;
};
