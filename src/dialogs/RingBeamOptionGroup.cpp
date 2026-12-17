#include <QCoreApplication>
#include "dialogs/RingBeamOptionGroup.h"

#include "dialogs/SectionSelectionDialog.h"
#include "ui/UiScale.h"
#include "ui/UnitValueWidget.h"
#include "model/SectionGeometry.h"

#include <QCheckBox>
#include <QComboBox>
#include <QDialog>
#include <QFormLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QPushButton>
#include <QWidget>

namespace {

void setupEdit(gt::ui::UnitValueWidget* edit, double value) {
    if (edit == nullptr) {
        return;
    }
    edit->setRange(0.0, 1.0e18);
    edit->setDecimals(6);
    edit->setSingleStep(0.1);
    edit->setSiValue(value, QStringLiteral("m"));
}

} // namespace

RingBeamOptionGroup::RingBeamOptionGroup(QObject* parent)
    : QObject(parent) {}

QGroupBox* RingBeamOptionGroup::build(QWidget* parent) {
    parentWidget_ = parent;
    groupBox_ = new QGroupBox(QCoreApplication::translate("CGCS", "边界环梁"), parent);
    auto* form = new QFormLayout(groupBox_);
    form->setHorizontalSpacing(gt::ui::dp(12));
    form->setVerticalSpacing(gt::ui::dp(8));

    enableCheck_ = new QCheckBox(QCoreApplication::translate("CGCS", "生成边界环梁（替代边界支座）"), groupBox_);
    shapeCombo_ = new QComboBox(groupBox_);
    shapeCombo_->addItem(QCoreApplication::translate("CGCS", "三角形截面（尖朝内）"), QStringLiteral("triangle"));
    shapeCombo_->addItem(QCoreApplication::translate("CGCS", "菱形截面"), QStringLiteral("rhombus"));
    widthEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Length, groupBox_);
    heightEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Length, groupBox_);
    spacingEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Length, groupBox_);
    diagonalsCheck_ = new QCheckBox(QCoreApplication::translate("CGCS", "生成 Warren 斜腹杆"), groupBox_);

    auto* sectionRow = new QWidget(groupBox_);
    auto* sectionLayout = new QHBoxLayout(sectionRow);
    sectionLayout->setContentsMargins(0, 0, 0, 0);
    sectionLayout->setSpacing(gt::ui::dp(8));
    sectionButton_ = new QPushButton(QCoreApplication::translate("CGCS", "选择截面"), sectionRow);
    sectionLabel_ = new QLabel(QCoreApplication::translate("CGCS", "未选择截面"), sectionRow);
    sectionLabel_->setWordWrap(true);
    sectionLayout->addWidget(sectionButton_);
    sectionLayout->addWidget(sectionLabel_, 1);

    form->addRow(QString(), enableCheck_);
    form->addRow(QCoreApplication::translate("CGCS", "截面形式"), shapeCombo_);
    form->addRow(QCoreApplication::translate("CGCS", "径向宽度"), widthEdit_);
    form->addRow(QCoreApplication::translate("CGCS", "竖向高度"), heightEdit_);
    form->addRow(QCoreApplication::translate("CGCS", "平面间距(0=每索节点一道)"), spacingEdit_);
    form->addRow(QString(), diagonalsCheck_);
    form->addRow(QCoreApplication::translate("CGCS", "截面"), sectionRow);

    connect(enableCheck_, &QCheckBox::toggled, this, [this] {
        updateControlState();
        emit changed();
    });
    connect(shapeCombo_, qOverload<int>(&QComboBox::currentIndexChanged), this, [this] { emit changed(); });
    connect(widthEdit_, &gt::ui::UnitValueWidget::valueChanged, this, [this] { emit changed(); });
    connect(heightEdit_, &gt::ui::UnitValueWidget::valueChanged, this, [this] { emit changed(); });
    connect(spacingEdit_, &gt::ui::UnitValueWidget::valueChanged, this, [this] { emit changed(); });
    connect(diagonalsCheck_, &QCheckBox::toggled, this, [this] { emit changed(); });
    connect(sectionButton_, &QPushButton::clicked, this, &RingBeamOptionGroup::chooseSection);

    return groupBox_;
}

void RingBeamOptionGroup::setState(bool enabled, const gt::templates::RingBeamProfile& profile) {
    if (enableCheck_ != nullptr) {
        enableCheck_->setChecked(enabled);
    }
    if (shapeCombo_ != nullptr) {
        const int index = shapeCombo_->findData(profile.sectionShape.trimmed().toLower());
        shapeCombo_->setCurrentIndex(index >= 0 ? index : 0);
    }
    setupEdit(widthEdit_, profile.width);
    setupEdit(heightEdit_, profile.height);
    setupEdit(spacingEdit_, profile.sectionSpacing);
    if (diagonalsCheck_ != nullptr) {
        diagonalsCheck_->setChecked(profile.includeDiagonals);
    }
    sectionLibraryKind_ = profile.sectionLibraryKind.trimmed().toLower();
    sectionName_ = profile.sectionName.trimmed();
    sectionParameters_ = profile.sectionParameters;
    elasticModulus_ = profile.elasticModulus;
    area_ = profile.area;
    inertiaY_ = profile.inertiaY;
    inertiaZ_ = profile.inertiaZ;
    torsionConstant_ = profile.torsionConstant;
    density_ = profile.density;
    poissonRatio_ = profile.poissonRatio;
    updateSectionLabel();
    updateControlState();
}

bool RingBeamOptionGroup::enabled() const {
    return enableCheck_ != nullptr && enableCheck_->isChecked();
}

gt::templates::RingBeamProfile RingBeamOptionGroup::profile() const {
    gt::templates::RingBeamProfile profile;
    profile.sectionShape = shapeCombo_ != nullptr ? shapeCombo_->currentData().toString() : QStringLiteral("triangle");
    profile.width = widthEdit_ != nullptr ? widthEdit_->siValue() : profile.width;
    profile.height = heightEdit_ != nullptr ? heightEdit_->siValue() : profile.height;
    profile.sectionSpacing = spacingEdit_ != nullptr ? spacingEdit_->siValue() : profile.sectionSpacing;
    profile.includeFrames = true;
    profile.includeDiagonals = diagonalsCheck_ == nullptr || diagonalsCheck_->isChecked();
    profile.elasticModulus = elasticModulus_;
    profile.area = area_;
    profile.inertiaY = inertiaY_;
    profile.inertiaZ = inertiaZ_;
    profile.torsionConstant = torsionConstant_;
    profile.density = density_;
    profile.poissonRatio = poissonRatio_;
    profile.sectionLibraryKind = sectionLibraryKind_;
    profile.sectionName = sectionName_;
    profile.sectionParameters = sectionParameters_;
    return profile;
}

void RingBeamOptionGroup::chooseSection() {
    SectionSelectionDialog::Result initial;
    initial.sectionLibraryKind = sectionLibraryKind_;
    initial.sectionName = sectionName_;
    initial.sectionParameters = sectionParameters_;
    initial.elasticModulus = elasticModulus_;
    initial.area = area_;
    initial.inertiaY = inertiaY_;
    initial.inertiaZ = inertiaZ_;
    initial.torsionConstant = torsionConstant_;
    initial.density = density_;
    initial.poissonRatio = poissonRatio_;

    SectionSelectionDialog dialog(initial, parentWidget_);
    if (dialog.exec() != QDialog::Accepted) {
        return;
    }
    const SectionSelectionDialog::Result selected = dialog.result();
    sectionLibraryKind_ = selected.sectionLibraryKind.trimmed().toLower();
    sectionName_ = selected.sectionName.trimmed();
    sectionParameters_ = selected.sectionParameters;
    elasticModulus_ = selected.elasticModulus;
    area_ = selected.area;
    inertiaY_ = selected.inertiaY;
    inertiaZ_ = selected.inertiaZ;
    torsionConstant_ = selected.torsionConstant;
    density_ = selected.density;
    poissonRatio_ = selected.poissonRatio;
    updateSectionLabel();
    emit changed();
}

void RingBeamOptionGroup::updateSectionLabel() {
    if (sectionLabel_ == nullptr) {
        return;
    }
    const QString kindLabel = gt::sections::sectionShapeLabel(sectionLibraryKind_);
    if (kindLabel.isEmpty() && sectionName_.trimmed().isEmpty()) {
        sectionLabel_->setText(QCoreApplication::translate("CGCS", "未选择截面（默认钢材占位）"));
        return;
    }
    sectionLabel_->setText(sectionName_.trimmed().isEmpty()
                               ? kindLabel
                               : QStringLiteral("%1 · %2").arg(kindLabel.isEmpty() ? QCoreApplication::translate("CGCS", "截面") : kindLabel,
                                                               sectionName_.trimmed()));
}

void RingBeamOptionGroup::updateControlState() {
    const bool on = enabled();
    for (QWidget* widget : {static_cast<QWidget*>(shapeCombo_),
                            static_cast<QWidget*>(widthEdit_),
                            static_cast<QWidget*>(heightEdit_),
                            static_cast<QWidget*>(spacingEdit_),
                            static_cast<QWidget*>(diagonalsCheck_),
                            static_cast<QWidget*>(sectionButton_)}) {
        if (widget != nullptr) {
            widget->setEnabled(on);
        }
    }
}
