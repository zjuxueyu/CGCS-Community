#pragma once

#include <QJsonObject>
#include <QObject>
#include <QString>

#include "templates/RingTrussTemplateService.h"

class QCheckBox;
class QComboBox;
class QGroupBox;
class QLabel;
class QPushButton;
class QWidget;

namespace gt::ui {
class UnitValueWidget;
}

// 可复用的「边界环梁」参数组，供索网/索穹顶/索桁架对话框共享。
// 暴露启用开关、截面形式、径向宽度/竖向高度与一个截面选择按钮；
// 截面材料（E/A/Iy/Iz/J/密度）由截面选择对话框写入，未选择时用默认钢材值。
class RingBeamOptionGroup : public QObject {
    Q_OBJECT

public:
    explicit RingBeamOptionGroup(QObject* parent = nullptr);

    // 创建并返回参数组的 QGroupBox（含全部控件）。parent 也用作截面对话框的父窗口。
    QGroupBox* build(QWidget* parent);

    void setState(bool enabled, const gt::templates::RingBeamProfile& profile);
    bool enabled() const;
    gt::templates::RingBeamProfile profile() const;

signals:
    void changed();

private:
    void chooseSection();
    void updateSectionLabel();
    void updateControlState();

    QWidget* parentWidget_ = nullptr;
    QGroupBox* groupBox_ = nullptr;
    QCheckBox* enableCheck_ = nullptr;
    QComboBox* shapeCombo_ = nullptr;
    gt::ui::UnitValueWidget* widthEdit_ = nullptr;
    gt::ui::UnitValueWidget* heightEdit_ = nullptr;
    gt::ui::UnitValueWidget* spacingEdit_ = nullptr;
    QCheckBox* diagonalsCheck_ = nullptr;
    QPushButton* sectionButton_ = nullptr;
    QLabel* sectionLabel_ = nullptr;

    QString sectionLibraryKind_;
    QString sectionName_;
    QJsonObject sectionParameters_;
    double elasticModulus_ = 2.06e11;
    double area_ = 1.0e-2;
    double inertiaY_ = 1.0e-5;
    double inertiaZ_ = 1.0e-5;
    double torsionConstant_ = 2.0e-5;
    double density_ = 7850.0;
    double poissonRatio_ = 0.3;
};
