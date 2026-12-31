#include "dialogs/MotorLimitsDialog.h"
#include "ui/UiHelpers.h"
#include "ui/UiLanguage.h"

#include <QCheckBox>
#include <QDialogButtonBox>
#include <QFormLayout>
#include <QMessageBox>
#include <QPushButton>
#include <QVBoxLayout>
#include <cmath>
#include <utility>

namespace gt::ui {
namespace {
QString textFor(const char* zh, const char* en) {
    return QString::fromUtf8(isEnglish() ? en : zh);
}

struct LimitField {
    SmartDoubleSpinBox* box;
    double original, displayed, scale;

    // Opening the dialog must not round a saved value through degrees or
    // the display precision when the user only edits a different limit.
    double value() const {
        return box->value() == displayed ? original : box->value() / scale;
    }
};
} // namespace

bool editMotorLimits(QWidget* parent, const QString& jointType, const QString& title, model::JointMotor& motor) {
    QDialog dialog(parent);
    dialog.setObjectName("motorLimitsDialog");
    dialog.setWindowTitle(textFor("电机限制", "Motor limits") + " · " + title);
    const bool linear = motor.axis == "translation";
    const double scale = linear ? 1. : 180. / std::acos(-1.);
    auto* layout = new QVBoxLayout(&dialog);
    auto* form = new QFormLayout;
    form->setFieldGrowthPolicy(QFormLayout::AllNonFixedFieldsGrow);
    layout->addLayout(form);
    auto field = [&](const char* name, const QString& label, double value, double factor = 1., bool travel = false) {
        auto* box = new SmartDoubleSpinBox(&dialog);
        box->setObjectName(name);
        box->setDecimals(12);
        box->setMinimumWidth(dp(150));
        const double maximum = travel ? (linear ? 1.e10 : 180.) : 1.e14;
        box->setRange(travel ? -maximum : 0., maximum);
        box->setValue(value * factor);
        form->addRow(label, box);
        return LimitField{box, value, box->value(), factor};
    };
    const auto limit = field("motorLimit", linear ? textFor("推力上限 (N)", "Force limit (N)")
                                                 : textFor("力矩上限 (N·m)", "Torque limit (N·m)"), motor.limit);
    const auto power = field("motorPowerLimit", textFor("功率上限 (W)", "Power limit (W)"), motor.power);
    const auto speed = field("motorSpeedLimit", linear ? textFor("速度上限 (m/s)", "Speed limit (m/s)")
                                                      : textFor("角速度上限 (°/s)", "Speed limit (°/s)"),
                             motor.speed, scale);
    for (auto* box : {power.box, speed.box}) {
        box->setSpecialValueText(textFor("不限", "Unlimited"));
        box->setToolTip(textFor("设为 0 表示不限。", "Set to 0 for no limit."));
    }

    auto* stops = new QCheckBox(textFor("启用关节行程限位", "Enable joint travel stops"), &dialog);
    stops->setObjectName("jointStops");
    stops->setChecked(motor.limitsEnabled);
    form->addRow(stops);
    const auto unit = linear ? " (m)" : " (°)";
    const bool newStops = !motor.limitsEnabled && motor.lowerLimit == 0. && motor.upperLimit == 0.;
    const double travel = linear ? .1 : std::acos(-1.) / 2.;
    const auto lower = field("stopLower", textFor("下限", "Lower") + unit,
                             newStops ? -travel : motor.lowerLimit, scale, true);
    const auto upper = field("stopUpper", textFor("上限", "Upper") + unit,
                             newStops ? travel : motor.upperLimit, scale, true);
    const auto stiffness = field("stopStiffness", textFor("限位刚度", "Stiffness") + (linear ? " (N/m)" : " (N·m/rad)"),
                                 motor.limitStiffness);
    const auto damping = field("stopDamping", textFor("限位阻尼", "Damping") + (linear ? " (N·s/m)" : " (N·m·s/rad)"),
                               motor.limitDamping);
    for (auto* box : {lower.box, upper.box, stiffness.box, damping.box}) {
        auto* label = form->labelForField(box);
        for (QWidget* widget : {label, static_cast<QWidget*>(box)}) {
            widget->setEnabled(stops->isChecked());
            QObject::connect(stops, &QCheckBox::toggled, widget, &QWidget::setEnabled);
        }
    }

    auto* controls = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dialog);
    controls->button(QDialogButtonBox::Ok)->setText(textFor("确定", "OK"));
    controls->button(QDialogButtonBox::Cancel)->setText(textFor("取消", "Cancel"));
    layout->addWidget(controls);
    QObject::connect(controls, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
    QObject::connect(controls, &QDialogButtonBox::accepted, &dialog, [&] {
        auto candidate = motor;
        candidate.limit = limit.value();
        candidate.power = power.value();
        candidate.speed = speed.value();
        candidate.limitsEnabled = stops->isChecked();
        if (candidate.limitsEnabled) {
            candidate.lowerLimit = lower.value();
            candidate.upperLimit = upper.value();
            candidate.limitStiffness = stiffness.value();
            candidate.limitDamping = damping.value();
        }
        QString error;
        if (candidate.limit <= 0.) {
            QMessageBox::warning(&dialog, dialog.windowTitle(),
                textFor("推力或力矩上限必须大于零。", "The force or torque limit must be positive."));
            limit.box->setFocus();
            return;
        }
        if (!model::validateJointMotors(jointType, {candidate}, &error)) {
            QMessageBox::warning(&dialog, dialog.windowTitle(), isEnglish() ? error
                : error.contains("Angular joint") ? QStringLiteral("角度限位必须在 −180° 与 180° 之间。")
                : error.contains("Joint stops") ? QStringLiteral("下限须小于上限，限位刚度须大于零，阻尼须非负。")
                : QStringLiteral("请检查本轴的控制参数和目标时程。"));
            return;
        }
        motor = std::move(candidate);
        dialog.accept();
    });
    return dialog.exec() == QDialog::Accepted;
}
} // namespace gt::ui
