#pragma once

#include <QCheckBox>
#include <QDoubleSpinBox>
#include <QGridLayout>
#include <QLabel>
#include <QString>

#include <array>

#include "ui/UiScale.h"

// Objective rows of the structural optimization settings. A row is "use +
// weight" (the objective) and "limit" (a constraint); either or both may be
// set. Grid columns: 0 name, 1 weight, 2 limit switch, 3 limit.
namespace gt::ui {

struct ObjectiveRowSpec {
    QString name;
    QString toolTip;
    int limitDecimals = 3;
    double limitMinimum = 1.0e-3;
    double limitMaximum = 1.0e9;
    double limitDefault = 1.0;
    QString limitSuffix;
    // Limit in the dialog's unit times this gives the optimizer's unit (kN -> N, % -> ratio).
    double limitScale = 1.0;
};

struct ObjectiveRow {
    QCheckBox* use = nullptr;
    QDoubleSpinBox* weight = nullptr;
    QCheckBox* hasLimit = nullptr;
    QDoubleSpinBox* limit = nullptr;
    double limitScale = 1.0;

    bool active() const {
        return use->isChecked() || hasLimit->isChecked();
    }

    void updateEnabled() const {
        weight->setEnabled(use->isChecked());
        limit->setEnabled(hasLimit->isChecked());
    }

    // Config is either optimizer's {weight, limit, hasLimit}.
    template <typename Config>
    Config config() const {
        Config value;
        value.weight = use->isChecked() ? weight->value() : 0.0;
        value.hasLimit = hasLimit->isChecked();
        value.limit = value.hasLimit ? limit->value() * limitScale : 0.0;
        return value;
    }
};

inline QDoubleSpinBox* createObjectiveSpin(QWidget* parent, double minimum, double maximum, int decimals, double value) {
    auto* spin = new QDoubleSpinBox(parent);
    spin->setRange(minimum, maximum);
    spin->setDecimals(decimals);
    spin->setValue(value);
    spin->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
    // Typed or wheeled; arrows would not fit the slim settings column.
    spin->setButtonSymbols(QAbstractSpinBox::NoButtons);
    return spin;
}

inline void addObjectiveHeader(QGridLayout* grid, int row, QWidget* parent) {
    grid->addWidget(new QLabel(QStringLiteral("权重"), parent), row, 1);
    grid->addWidget(new QLabel(QStringLiteral("限值"), parent), row, 2, 1, 2);
}

inline ObjectiveRow addObjectiveRow(QGridLayout* grid, int row, const ObjectiveRowSpec& spec, QWidget* parent) {
    ObjectiveRow controls;
    controls.use = new QCheckBox(spec.name, parent);
    controls.use->setToolTip(spec.toolTip);
    controls.weight = createObjectiveSpin(parent, 0.01, 1000.0, 2, 1.0);
    controls.weight->setMinimumWidth(dp(56));
    controls.hasLimit = new QCheckBox(parent);
    controls.limit = createObjectiveSpin(parent, spec.limitMinimum, spec.limitMaximum, spec.limitDecimals, spec.limitDefault);
    controls.limit->setSuffix(spec.limitSuffix);
    controls.limit->setMinimumWidth(dp(80));
    controls.limitScale = spec.limitScale;
    grid->addWidget(controls.use, row, 0);
    grid->addWidget(controls.weight, row, 1);
    grid->addWidget(controls.hasLimit, row, 2);
    grid->addWidget(controls.limit, row, 3);
    return controls;
}

// The objectives both optimizers share, in row order: deformation norm,
// maximum displacement, force uniformity. `displacementOrigin` says where the
// displacements are measured from, `uniformityElements` whose forces count.
inline std::array<ObjectiveRowSpec, 3> unifiedObjectiveRowSpecs(const QString& displacementOrigin,
                                                                const QString& uniformityElements) {
    return {{
        {QStringLiteral("整体变形"),
         QStringLiteral("各荷载工况下全部节点位移的平方和开方，%1").arg(displacementOrigin),
         4, 1.0e-4, 1.0e4, 0.1, QStringLiteral(" m")},
        {QStringLiteral("最大位移"),
         QStringLiteral("各荷载工况下节点位移的最大值，%1").arg(displacementOrigin),
         4, 1.0e-4, 1.0e4, 0.05, QStringLiteral(" m")},
        {QStringLiteral("索力均匀性"),
         QStringLiteral("不加荷载的找形平衡态下，%1轴力绝对值的变异系数（标准差/平均值）").arg(uniformityElements),
         1, 0.1, 1000.0, 5.0, QStringLiteral(" %"), 0.01},
    }};
}

} // namespace gt::ui
