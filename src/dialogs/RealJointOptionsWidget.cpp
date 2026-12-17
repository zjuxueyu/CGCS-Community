#include <QCoreApplication>
#include "dialogs/RealJointOptionsWidget.h"
#include "ui/UnitValueWidget.h"
#include <QCheckBox>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QGroupBox>
#include <QLabel>
#include <QSpinBox>
#include <QVBoxLayout>

namespace gt::ui {
RealJointOptionsWidget::RealJointOptionsWidget(QWidget *parent) : QWidget(parent) {
    auto *layout = new QVBoxLayout(this);
    layout->setContentsMargins(0, 0, 0, 0);
    auto *basic = new QFormLayout;
    layout->addLayout(basic);
    auto *advancedGroup = new QGroupBox(QCoreApplication::translate("CGCS", "高级尺寸与局部轴"), this);
    advancedGroup->setSizePolicy(QSizePolicy::Preferred, QSizePolicy::Maximum);
    advancedGroup->setCheckable(true);
    auto *advancedLayout = new QVBoxLayout(advancedGroup);
    auto *advancedPanel = new QWidget(advancedGroup);
    auto *advanced = new QFormLayout(advancedPanel);
    advancedLayout->addWidget(advancedPanel);
    layout->addWidget(advancedGroup);
    connect(advancedGroup, &QGroupBox::toggled, advancedPanel, &QWidget::setVisible);
    advancedGroup->setChecked(false);
    advancedPanel->hide();
    auto add = [&](QFormLayout *form, const QString &key, const QString &label, QWidget *field) {
        field->setObjectName(QStringLiteral("realJoint_%1").arg(key));
        fields_[key] = field;
        forms_[key] = form;
        form->addRow(label, field);
    };
    auto choice = [&](const QString &key, const QString &label, const QStringList &names, const QStringList &values) {
        auto *box = new QComboBox(this);
        for (int i = 0; i < names.size(); ++i)
            box->addItem(names[i], values[i]);
        choices_[key] = box;
        add(basic, key, label, box);
        connect(box, &QComboBox::currentIndexChanged, this, [this, key] {
            if (!loading_ && key == "jointType" && choices_[key]->currentData() == "cable_saddle" &&
                choices_["cableConnection"]->currentData() == "fixed")
                choices_["cableConnection"]->setCurrentIndex(1);
            changed();
        });
    };
    QStringList names;
    for (const auto &type : gt::model::realJointTypes())
        names << gt::model::realJointTypeName(type);
    choice("jointType", QStringLiteral("节点类型"), names, gt::model::realJointTypes());
    choice("cableConnection", QStringLiteral("连续索连接"),
           {QStringLiteral("固定夹持（分段）"), QStringLiteral("无摩擦滑动"),
            QStringLiteral("摩擦（系数在分析任务设置）")},
           {"fixed", "sliding", "friction"});
    choice("beamConnection", QStringLiteral("已有梁端连接"),
           {QStringLiteral("刚接"), QStringLiteral("球铰"), QStringLiteral("销轴转动铰")},
           {"rigid", "spherical", "revolute"});
    choice("supportMode", QStringLiteral("支座"),
           {QStringLiteral("沿用现有约束"), QStringLiteral("铰支"), QStringLiteral("固定"),
            QStringLiteral("滚动（约束全局 Z）")},
           {"none", "pinned", "fixed", "roller"});
    auto length = [&](QFormLayout *form, const QString &key, const QString &label, bool zero = false) {
        auto *field = new UnitValueWidget(gt::units::Quantity::Length, this);
        field->setRange(zero ? 0 : .001, 1e9);
        field->setDecimals(4);
        lengths_[key] = field;
        add(form, key, label, field);
        connect(field, &UnitValueWidget::valueChanged, this, [this] { changed(); });
    };
    auto scalar = [&](QFormLayout *form, const QString &key, const QString &label, double low, double high,
                      const QString &suffix = QString()) {
        auto *field = new QDoubleSpinBox(this);
        field->setRange(low, high);
        field->setDecimals(4);
        field->setSingleStep(.1);
        field->setSuffix(suffix);
        scalars_[key] = field;
        add(form, key, label, field);
        connect(field, &QDoubleSpinBox::valueChanged, this, [this] { changed(); });
    };
    auto integer = [&](const QString &key, const QString &label, int min, int max) {
        auto *f = new QSpinBox(this);
        f->setRange(min, max);
        integers_[key] = f;
        add(advanced, key, label, f);
        connect(f, &QSpinBox::valueChanged, this, [this] { changed(); });
    };
    auto flag = [&](QFormLayout *form, const QString &key, const QString &label) {
        auto *f = new QCheckBox(this);
        flags_[key] = f;
        add(form, key, label, f);
        connect(f, &QCheckBox::toggled, this, [this] { changed(); });
    };
    length(basic, "bodyDiameter", QStringLiteral("主体直径"));
    length(basic, "bodyWallThickness", QStringLiteral("球体壁厚（0 为实心）"), true);
    length(basic, "plateThickness", QStringLiteral("连接板 / 法兰厚度"));
    length(basic, "connectionLength", QStringLiteral("接头伸出长度"));
    length(basic, "saddleRadius", QStringLiteral("索鞍中心线半径"));
    scalar(basic, "earPlateWidthDiameterRatio", QStringLiteral("耳板宽度 / 索径"), .5, 30);
    scalar(basic, "earPlateThicknessDiameterRatio", QStringLiteral("耳板厚度 / 索径"), .1, 10);
    scalar(basic, "holeClearanceDiameterRatio", QStringLiteral("孔心距梁面 / 索径"), .5, 30);
    scalar(basic, "clampLengthDiameterRatio", QStringLiteral("索夹长度 / 索径"), 4, 50);
    scalar(basic, "clampClearanceDiameterRatio", QStringLiteral("索层净距 / 索径"), 0, 10);
    flag(basic, "clampSwapLayers", QStringLiteral("交换上下层"));
    flag(basic, "boltBallAutoDiameter", QStringLiteral("球径按规程自动确定"));
    scalar(basic, "boltBallMemberStrength", QStringLiteral("杆件钢材强度设计值"), 100, 1000, QStringLiteral(" MPa"));
    scalar(basic, "boltBallForceRatio", QStringLiteral("螺栓设计拉力 / 杆件截面承载力"), .05, 2);
    length(advanced, "stubLength", QStringLiteral("短柱基础长度"));
    flag(advanced, "useFixedEarPlateDimensions", QStringLiteral("固定耳板尺寸"));
    length(advanced, "earPlateLength", QStringLiteral("最小孔心距离（0 自动）"), true);
    length(advanced, "earPlateWidth", QStringLiteral("耳板宽度"));
    length(advanced, "earPlateThickness", QStringLiteral("耳板厚度"));
    length(advanced, "holeDiameter", QStringLiteral("杆端销孔直径"));
    scalar(advanced, "holeDiameterRatio", QStringLiteral("索端孔径 / 索径"), 1.01, 8);
    scalar(advanced, "cableHeadPinDiameterRatio", QStringLiteral("销轴直径 / 索径"), .1, 8);
    scalar(advanced, "cableHeadPinLengthThicknessRatio", QStringLiteral("销轴长度 / 耳板厚"), .5, 10);
    scalar(advanced, "cableHeadSocketDiameterRatio", QStringLiteral("套筒直径 / 索径"), .5, 10);
    scalar(advanced, "cableHeadSocketLengthDiameterRatio", QStringLiteral("套筒长度 / 索径"), .5, 20);
    length(advanced, "forkClearance", QStringLiteral("叉口单侧净距"), true);
    length(advanced, "minimumClearance", QStringLiteral("最小装配净距"));
    length(advanced, "boltDiameter", QStringLiteral("螺栓直径"));
    length(advanced, "boltCircleDiameter", QStringLiteral("螺栓孔圆直径"));
    integer("boltCount", QStringLiteral("螺栓数量"), 3, 64);
    length(advanced, "flangeGap", QStringLiteral("法兰间隙"), true);
    integer("saddleSegments", QStringLiteral("索鞍路径分段数"), 4, 64);
    for (const auto &a : QStringList{"axisX", "axisY", "axisZ"})
        scalar(advanced, a, QCoreApplication::translate("CGCS", "局部轴 %1").arg(a.right(1)), -1e6, 1e6);
    scalar(advanced, "beamDensity", QStringLiteral("连接件密度（0 沿用）"), 0, 1e6, QStringLiteral(" kg/m³"));
    layout->addStretch();
    setOptions({});
}
gt::model::RealJointOptions RealJointOptionsWidget::options() const {
    QJsonObject json = base_;
    for (auto it = lengths_.begin(); it != lengths_.end(); ++it)
        json[it.key()] = it.value()->siValue();
    for (auto it = scalars_.begin(); it != scalars_.end(); ++it)
        json[it.key()] = it.value()->value();
    for (auto it = integers_.begin(); it != integers_.end(); ++it)
        json[it.key()] = it.value()->value();
    for (auto it = choices_.begin(); it != choices_.end(); ++it)
        json[it.key()] = it.value()->currentData().toString();
    for (auto it = flags_.begin(); it != flags_.end(); ++it)
        json[it.key()] = it.value()->isChecked();
    json["localAxis"] = QJsonArray{scalars_["axisX"]->value(), scalars_["axisY"]->value(), scalars_["axisZ"]->value()};
    return gt::model::realJointOptionsFromJson(json);
}
void RealJointOptionsWidget::setOptions(const gt::model::RealJointOptions &o) {
    loading_ = true;
    base_ = gt::model::realJointOptionsToJson(o);
    for (auto it = lengths_.begin(); it != lengths_.end(); ++it)
        it.value()->setSiValue(base_.value(it.key()).toDouble(), "mm");
    for (auto it = scalars_.begin(); it != scalars_.end(); ++it)
        it.value()->setValue(base_.value(it.key()).toDouble());
    for (auto it = integers_.begin(); it != integers_.end(); ++it)
        it.value()->setValue(base_.value(it.key()).toInt());
    for (auto it = choices_.begin(); it != choices_.end(); ++it)
        it.value()->setCurrentIndex(it.value()->findData(base_.value(it.key()).toString()));
    for (auto it = flags_.begin(); it != flags_.end(); ++it)
        it.value()->setChecked(base_.value(it.key()).toBool());
    scalars_["axisX"]->setValue(o.localAxis.x());
    scalars_["axisY"]->setValue(o.localAxis.y());
    scalars_["axisZ"]->setValue(o.localAxis.z());
    loading_ = false;
    updateFields();
}
void RealJointOptionsWidget::changed() {
    if (loading_)
        return;
    updateFields();
    if (onChanged)
        onChanged();
}
void RealJointOptionsWidget::updateFields() {
    const auto type = choices_["jointType"]->currentData().toString();
    const bool clamp = type.contains("cable_clamp"), saddle = type == "cable_saddle",
               bolt = type == "anchor_base" || type == "flange";
    auto visible = [&](const QStringList &keys, bool show) {
        for (const auto &key : keys)
            forms_[key]->setRowVisible(fields_[key], show);
    };
    visible({"supportMode"}, type == "anchor_base");
    const bool boltBall = type == "bolt_ball";
    visible({"bodyDiameter"}, !clamp && !saddle && type != "ear_plate" && type != "fork_pin" &&
                                  !(boltBall && flags_["boltBallAutoDiameter"]->isChecked()));
    visible({"boltBallAutoDiameter", "boltBallMemberStrength", "boltBallForceRatio"}, boltBall);
    visible({"connectionLength"}, !clamp && !saddle && type != "ear_plate");
    visible({"bodyWallThickness"}, type == "spherical_hub");
    visible({"saddleRadius", "saddleSegments"}, saddle);
    visible({"clampLengthDiameterRatio", "clampClearanceDiameterRatio", "clampSwapLayers"}, clamp);
    visible({"earPlateWidthDiameterRatio", "earPlateThicknessDiameterRatio", "holeClearanceDiameterRatio", "stubLength",
             "useFixedEarPlateDimensions", "earPlateLength", "earPlateWidth", "earPlateThickness", "holeDiameter",
             "holeDiameterRatio", "cableHeadPinDiameterRatio", "cableHeadPinLengthThicknessRatio",
             "cableHeadSocketDiameterRatio", "cableHeadSocketLengthDiameterRatio", "forkClearance"},
            !clamp && !saddle && !boltBall);
    visible({"beamConnection", "cableConnection"}, !boltBall);
    visible({"boltDiameter"}, bolt || saddle);
    visible({"boltCircleDiameter", "boltCount", "flangeGap"}, bolt);
    lengths_["earPlateWidth"]->setEnabled(flags_["useFixedEarPlateDimensions"]->isChecked());
    lengths_["earPlateThickness"]->setEnabled(flags_["useFixedEarPlateDimensions"]->isChecked());
}
} // namespace gt::ui
