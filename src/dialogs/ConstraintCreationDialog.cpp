#include "dialogs/ConstraintCreationDialog.h"

#include <algorithm>
#include <QCheckBox>
#include <QComboBox>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QVBoxLayout>

#include "ui/UiHelpers.h"
#include "ui/UiScale.h"
#include "ui/JointStiffnessWidget.h"
#include "ui/UnitValueWidget.h"

namespace {

QStringList constraintTargetLabels(const QString& typeKey) {
    if (typeKey == QStringLiteral("support")) {
        return {QStringLiteral("Target")};
    }
    if (typeKey == QStringLiteral("spherical")) {
        return {QStringLiteral("Anchor A"), QStringLiteral("Anchor B")};
    }
    if (typeKey == QStringLiteral("revolute")) {
        return {QStringLiteral("A1"), QStringLiteral("A2"), QStringLiteral("B1"), QStringLiteral("B2")};
    }
    if (typeKey == QStringLiteral("cylindrical")) {
        return {QStringLiteral("A1"), QStringLiteral("A2"), QStringLiteral("B1"), QStringLiteral("B2")};
    }
    if (typeKey == QStringLiteral("prismatic")) {
        return {QStringLiteral("A1"), QStringLiteral("A2"), QStringLiteral("B1"), QStringLiteral("B2"),
                QStringLiteral("A3"), QStringLiteral("B3"), QStringLiteral("B4")};
    }
    return {};
}

std::vector<int> sanitizePreferredSubnodeIds(const std::vector<int>& preferredSubnodeIds) {
    std::vector<int> ids;
    ids.reserve(preferredSubnodeIds.size());
    for (int id : preferredSubnodeIds) {
        if (id > 0 && std::find(ids.begin(), ids.end(), id) == ids.end()) {
            ids.push_back(id);
        }
    }
    return ids;
}

} // namespace

ConstraintCreationDialog::ConstraintCreationDialog(const gt::model::GuiModel& guiModel,
                                                   const std::vector<int>& preferredSubnodeIds,
                                                   QWidget* parent)
    : QDialog(parent)
    , preferredSubnodeIds_(sanitizePreferredSubnodeIds(preferredSubnodeIds)) {
    setWindowTitle(QStringLiteral("Create Constraint"));
    setModal(true);
    resize(gt::ui::dps(460, 600));

    auto* rootLayout = new QVBoxLayout(this);
    rootLayout->setContentsMargins(gt::ui::dp(16), gt::ui::dp(16), gt::ui::dp(16), gt::ui::dp(16));
    rootLayout->setSpacing(gt::ui::dp(10));

    auto* titleLabel = new QLabel(QStringLiteral("Create Constraint"), this);
    QFont titleFont = titleLabel->font();
    titleFont.setPointSizeF(13.0 * gt::ui::UiScale::instance().fontScale());
    titleFont.setBold(true);
    titleLabel->setFont(titleFont);
    rootLayout->addWidget(titleLabel);

    auto* topForm = new QFormLayout();
    topForm->setHorizontalSpacing(gt::ui::dp(12));
    topForm->setVerticalSpacing(gt::ui::dp(8));
    typeCombo_ = new QComboBox(this);
    typeCombo_->addItem(QStringLiteral("Support"), QStringLiteral("support"));
    typeCombo_->addItem(QStringLiteral("Spherical Joint"), QStringLiteral("spherical"));
    typeCombo_->addItem(QStringLiteral("Revolute Joint"), QStringLiteral("revolute"));
    typeCombo_->addItem(QStringLiteral("Cylindrical Joint"), QStringLiteral("cylindrical"));
    typeCombo_->addItem(QStringLiteral("Prismatic Joint"), QStringLiteral("prismatic"));
    topForm->addRow(QStringLiteral("Constraint Type"), typeCombo_);
    rootLayout->addLayout(topForm);

    targetGroup_ = new QGroupBox(QStringLiteral("Targets"), this);
    auto* targetLayout = new QFormLayout(targetGroup_);
    targetLayout->setHorizontalSpacing(12);
    targetLayout->setVerticalSpacing(8);
    for (std::size_t idx = 0; idx < targetLabels_.size(); ++idx) {
        targetLabels_[idx] = new QLabel(targetGroup_);
        targetCombos_[idx] = new QComboBox(targetGroup_);
        targetLayout->addRow(targetLabels_[idx], targetCombos_[idx]);
    }
    populateTargetCombos(guiModel, preferredSubnodeIds_);
    rootLayout->addWidget(targetGroup_);

    supportGroup_ = new QGroupBox(QStringLiteral("Support Position"), this);
    auto* supportLayout = new QFormLayout(supportGroup_);
    supportLayout->setHorizontalSpacing(12);
    supportLayout->setVerticalSpacing(8);

    auto* fixRow = new QWidget(supportGroup_);
    auto* fixLayout = new QHBoxLayout(fixRow);
    fixLayout->setContentsMargins(0, 0, 0, 0);
    fixXCheck_ = new QCheckBox(QStringLiteral("X"), fixRow);
    fixYCheck_ = new QCheckBox(QStringLiteral("Y"), fixRow);
    fixZCheck_ = new QCheckBox(QStringLiteral("Z"), fixRow);
    fixXCheck_->setChecked(true);
    fixYCheck_->setChecked(true);
    fixZCheck_->setChecked(true);
    fixLayout->addWidget(fixXCheck_);
    fixLayout->addWidget(fixYCheck_);
    fixLayout->addWidget(fixZCheck_);
    fixLayout->addStretch(1);
    supportLayout->addRow(QStringLiteral("Fixed Translation"), fixRow);

    auto* fixRotationRow = new QWidget(supportGroup_);
    auto* fixRotationLayout = new QHBoxLayout(fixRotationRow);
    fixRotationLayout->setContentsMargins(0, 0, 0, 0);
    fixRxCheck_ = new QCheckBox(QStringLiteral("Rx"), fixRotationRow);
    fixRyCheck_ = new QCheckBox(QStringLiteral("Ry"), fixRotationRow);
    fixRzCheck_ = new QCheckBox(QStringLiteral("Rz"), fixRotationRow);
    fixRotationLayout->addWidget(fixRxCheck_);
    fixRotationLayout->addWidget(fixRyCheck_);
    fixRotationLayout->addWidget(fixRzCheck_);
    fixRotationLayout->addStretch(1);
    supportLayout->addRow(QStringLiteral("Fixed Rotation"), fixRotationRow);

    valueXSpin_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Length, supportGroup_);
    valueYSpin_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Length, supportGroup_);
    valueZSpin_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Length, supportGroup_);
    for (gt::ui::UnitValueWidget* spin : {valueXSpin_, valueYSpin_, valueZSpin_}) {
        spin->setRange(-1.0e9, 1.0e9);
        spin->setDecimals(6);
        spin->setSiValue(0.0);
    }
    supportLayout->addRow(QStringLiteral("X Position"), valueXSpin_);
    supportLayout->addRow(QStringLiteral("Y Position"), valueYSpin_);
    supportLayout->addRow(QStringLiteral("Z Position"), valueZSpin_);
    rootLayout->addWidget(supportGroup_);
    stiffnessWidget_ = new gt::ui::JointStiffnessWidget(this);
    rootLayout->addWidget(stiffnessWidget_);

    auto* buttonBox = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, this);
    connect(buttonBox, &QDialogButtonBox::accepted, this, &QDialog::accept);
    connect(buttonBox, &QDialogButtonBox::rejected, this, &QDialog::reject);
    rootLayout->addWidget(buttonBox);

    connect(typeCombo_, &QComboBox::currentIndexChanged, this, [this]() { updateUiState(); });
    updateUiState();
    gt::ui::finalizeDialogWindow(this, parentWidget(), QSize(460, 600));
}

ConstraintCreationDialog::ConstraintCreationDialog(const gt::model::GuiModel& guiModel,
                                                   int preferredSubnodeA,
                                                   int preferredSubnodeB,
                                                   QWidget* parent)
    : ConstraintCreationDialog(guiModel,
                               std::vector<int>{preferredSubnodeA, preferredSubnodeB},
                               parent) {}

ConstraintCreationDialog::ConstraintCreationDialog(const gt::model::GuiModel& guiModel,
                                                   const Result& initialValue,
                                                   QWidget* parent)
    : ConstraintCreationDialog(guiModel,
                               initialValue.subnodeIds,
                               parent) {
    const int typeIndex = typeCombo_->findData(initialValue.typeKey);
    if (typeIndex >= 0) {
        typeCombo_->setCurrentIndex(typeIndex);
    }

    for (std::size_t idx = 0; idx < targetCombos_.size() && idx < initialValue.subnodeIds.size(); ++idx) {
        const int comboIndex = targetCombos_[idx]->findData(initialValue.subnodeIds[idx]);
        if (comboIndex >= 0) {
            targetCombos_[idx]->setCurrentIndex(comboIndex);
        }
    }
    stiffnessWidget_->setValue(initialValue.stiffness);
    stiffnessWidget_->setMotors(initialValue.motors);
    fixXCheck_->setChecked(initialValue.fixedTranslations[0]);
    fixYCheck_->setChecked(initialValue.fixedTranslations[1]);
    fixZCheck_->setChecked(initialValue.fixedTranslations[2]);
    fixRxCheck_->setChecked(initialValue.fixedRotations[0]);
    fixRyCheck_->setChecked(initialValue.fixedRotations[1]);
    fixRzCheck_->setChecked(initialValue.fixedRotations[2]);
    valueXSpin_->setSiValue(initialValue.supportPosition.x());
    valueYSpin_->setSiValue(initialValue.supportPosition.y());
    valueZSpin_->setSiValue(initialValue.supportPosition.z());
    updateUiState();
}

ConstraintCreationDialog::Result ConstraintCreationDialog::result() const {
    Result value;
    value.stiffness = stiffnessWidget_->value();
    value.motors = stiffnessWidget_->motors();
    value.typeKey = typeCombo_->currentData().toString();
    const QStringList labels = visibleTargetLabels();
    value.subnodeIds.reserve(static_cast<std::size_t>(labels.size()));
    for (int idx = 0; idx < labels.size(); ++idx) {
        value.subnodeIds.push_back(targetCombos_[static_cast<std::size_t>(idx)]->currentData().toInt());
    }
    value.fixedTranslations = {fixXCheck_->isChecked(), fixYCheck_->isChecked(), fixZCheck_->isChecked()};
    value.supportPosition = QVector3D(static_cast<float>(valueXSpin_->siValue()),
                                      static_cast<float>(valueYSpin_->siValue()),
                                      static_cast<float>(valueZSpin_->siValue()));
    value.fixedRotations = {fixRxCheck_->isChecked(), fixRyCheck_->isChecked(), fixRzCheck_->isChecked()};
    return value;
}

void ConstraintCreationDialog::populateTargetCombos(const gt::model::GuiModel& guiModel,
                                                    const std::vector<int>& preferredSubnodeIds) {
    targetOptions_.clear();
    targetOptions_.reserve(guiModel.totalSubnodeCount());
    targetComboPopulated_.fill(false);
    for (QComboBox* combo : targetCombos_) {
        combo->clear();
    }

    for (const auto& node : guiModel.generalizedNodes()) {
        for (const auto& subnode : node.subnodes) {
            if (!guiModel.isInteractiveSubnode(subnode.id)) {
                continue;
            }
            const QString text = QStringLiteral("%1 / %2 (id %3)")
                                     .arg(node.name)
                                     .arg(subnode.name)
                                     .arg(subnode.id);
            targetOptions_.push_back(TargetOption{text, subnode.id});
        }
    }

    const QStringList labels = visibleTargetLabels();
    for (std::size_t idx = 0; idx < targetCombos_.size()
         && idx < static_cast<std::size_t>(labels.size()); ++idx) {
        populateTargetCombo(idx);
    }
}

void ConstraintCreationDialog::populateTargetCombo(std::size_t idx) {
    if (idx >= targetCombos_.size()
        || targetCombos_[idx] == nullptr
        || targetComboPopulated_[idx]) {
        return;
    }

    QComboBox* combo = targetCombos_[idx];
    combo->clear();
    combo->setUpdatesEnabled(false);
    for (const TargetOption& option : targetOptions_) {
        combo->addItem(option.text, option.subnodeId);
        if (idx < preferredSubnodeIds_.size()
            && preferredSubnodeIds_[idx] > 0
            && preferredSubnodeIds_[idx] == option.subnodeId) {
            combo->setCurrentIndex(combo->count() - 1);
        }
    }
    combo->setUpdatesEnabled(true);

    if (combo->currentIndex() < 0) {
        if (idx > 0 && combo->count() > static_cast<int>(idx)) {
            combo->setCurrentIndex(static_cast<int>(idx));
        } else if (combo->count() > 0) {
            combo->setCurrentIndex(0);
        }
    }
    targetComboPopulated_[idx] = true;
}

QStringList ConstraintCreationDialog::visibleTargetLabels() const {
    return constraintTargetLabels(typeCombo_->currentData().toString());
}

void ConstraintCreationDialog::updateUiState() {
    const QString typeKey = typeCombo_->currentData().toString();

    const QStringList labels = visibleTargetLabels();
    for (std::size_t idx = 0; idx < targetLabels_.size(); ++idx) {
        const bool visible = idx < static_cast<std::size_t>(labels.size());
        targetLabels_[idx]->setVisible(visible);
        targetCombos_[idx]->setVisible(visible);
        if (visible) {
            populateTargetCombo(idx);
            targetLabels_[idx]->setText(labels[static_cast<int>(idx)]);
        }
    }

    const bool supportMode = typeKey == QStringLiteral("support");
    supportGroup_->setVisible(supportMode);
    stiffnessWidget_->setJointType(typeKey);
    fixXCheck_->setEnabled(supportMode);
    fixYCheck_->setEnabled(supportMode);
    fixZCheck_->setEnabled(supportMode);
    fixRxCheck_->setEnabled(supportMode);
    fixRyCheck_->setEnabled(supportMode);
    fixRzCheck_->setEnabled(supportMode);
    valueXSpin_->setEnabled(supportMode);
    valueYSpin_->setEnabled(supportMode);
    valueZSpin_->setEnabled(supportMode);
}
