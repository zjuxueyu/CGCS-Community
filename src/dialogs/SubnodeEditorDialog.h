#pragma once

#include <QDialog>
#include <QList>
#include <QString>
#include <QVector3D>
#include <array>
#include <vector>

#include "modelling/PlacementSnapService.h"

class QCheckBox;
class QComboBox;
class QDoubleSpinBox;
class QLabel;
class QLineEdit;
class QPushButton;
class QRadioButton;
class QTableWidget;

// 刚体子节点编辑（非模态）：列出刚体全部子节点及其启用状态；可在绘图区单击刚体表面/特征点
// 或按坐标新增子节点；“停用”相当于删除——停用的子节点不能连接单元、不参加拓扑优化，
// 但保留坐标、可再次启用。
class SubnodeEditorDialog : public QDialog {
    Q_OBJECT

public:
    enum class Mode {
        Select = 0,
        Add
    };

    struct BodyEntry {
        int id = 0;
        QString label;
    };

    struct SubnodeRow {
        int id = 0;
        QString name;
        QVector3D coord = QVector3D(0.0f, 0.0f, 0.0f);
        bool active = true;
        int dependencies = 0;
    };

    explicit SubnodeEditorDialog(QWidget* parent = nullptr);

    void setBodies(const std::vector<BodyEntry>& bodies, int currentId);
    int currentBodyId() const;
    void setSubnodes(const std::vector<SubnodeRow>& rows, const QString& bodyInfo, bool canRemovePermanently);
    QList<int> selectedSubnodeIds() const;
    void setSelectedSubnodeIds(const QList<int>& ids);
    Mode mode() const;
    void setMode(Mode mode);
    gt::modelling::SnapFilter addSnapFilter() const;
    QVector3D coordinate() const;
    void setCoordinate(const QVector3D& point);
    bool isEditingCoordinate() const;
    QString newSubnodeName() const;
    void setStatus(const QString& text);

signals:
    void bodyChanged(int nodeId);
    void pickBodyRequested();
    void modeChanged();
    void snapOptionsChanged();
    void selectionChanged();
    void deactivateRequested();
    void activateRequested();
    void removeRequested();
    void addAtCoordinateRequested();

private:
    QComboBox* bodyCombo_ = nullptr;
    QPushButton* pickBodyButton_ = nullptr;
    QLabel* bodyInfoLabel_ = nullptr;
    QTableWidget* table_ = nullptr;
    QPushButton* deactivateButton_ = nullptr;
    QPushButton* activateButton_ = nullptr;
    QPushButton* removeButton_ = nullptr;
    QRadioButton* selectModeRadio_ = nullptr;
    QRadioButton* addModeRadio_ = nullptr;
    QCheckBox* snapCornerCheck_ = nullptr;
    QCheckBox* snapEdgeMidpointCheck_ = nullptr;
    QCheckBox* snapCircleCenterCheck_ = nullptr;
    QCheckBox* snapFaceCenterCheck_ = nullptr;
    QCheckBox* snapMeshVertexCheck_ = nullptr;
    QCheckBox* snapSurfaceCheck_ = nullptr;
    std::array<QDoubleSpinBox*, 3> coordSpins_{};
    QLineEdit* nameEdit_ = nullptr;
    QLabel* statusLabel_ = nullptr;
    bool updating_ = false;
    bool canRemovePermanently_ = false;
};
