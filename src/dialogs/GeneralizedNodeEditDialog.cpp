#include "dialogs/GeneralizedNodeEditDialog.h"

#include "dialogs/AssetAppearanceDialog.h"
#include "model/GuiModel.h"
#include "rendering/StudioRenderer.h"
#include "ui/UiLanguage.h"

#include <QColorDialog>
#include <QGridLayout>
#include <QPushButton>
#include <QSignalBlocker>
#include <QStyle>
#include <QToolButton>
#include <utility>
#include <QComboBox>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QFont>
#include <QFormLayout>
#include <QLabel>
#include <QVBoxLayout>

#include "ui/UiHelpers.h"
#include "ui/UiScale.h"
#include "ui/UnitValueWidget.h"

namespace {
QString nodeText(const char* zh, const char* en) {
    return QString::fromUtf8(gt::ui::isEnglish() ? en : zh);
}

QColor materialColor(const gt::rendering::AssetAppearance& style) {
    const gt::rendering::StudioMaterial finish(QColor("#4588dd"), .34f, .32f, style);
    return QColor::fromRgbF(finish.base.x(), finish.base.y(), finish.base.z());
}
}

BodyAppearanceEditor::BodyAppearanceEditor(QWidget* parent) : QWidget(parent) {
    auto* grid = new QGridLayout(this);
    grid->setContentsMargins(0, 0, 0, 0);
    grid->setHorizontalSpacing(gt::ui::dp(7));
    grid->setVerticalSpacing(gt::ui::dp(5));
    grid->setColumnStretch(1, 1);
    auto label = [&](int row, const QString& text, QWidget* buddy) {
        auto* name = new QLabel(text, this);
        name->setObjectName("propertyName");
        name->setFixedWidth(gt::ui::dp(62));
        name->setBuddy(buddy);
        grid->addWidget(name, row, 0);
    };
    materialCombo_ = new QComboBox(this);
    materialCombo_->setObjectName("bodyMaterialCombo");
    materialCombo_->setPlaceholderText(nodeText("多个值", "Mixed"));
    materialCombo_->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Fixed);
    gt::ui::populateAppearanceMaterials(materialCombo_);
    label(0, nodeText("材质", "Material"), materialCombo_);
    grid->addWidget(materialCombo_, 0, 1);

    auto* colors = new QHBoxLayout;
    colors->setSpacing(gt::ui::dp(3));
    colorButton_ = new QPushButton(this);
    colorButton_->setObjectName("bodyColorButton");
    colorButton_->setAutoDefault(false);
    colorButton_->setMinimumHeight(gt::ui::dp(26));
    colorButton_->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Fixed);
    colorButton_->setToolTip(nodeText("选择颜色", "Choose color"));
    resetButton_ = new QToolButton(this);
    resetButton_->setObjectName("bodyColorReset");
    resetButton_->setAutoRaise(true);
    resetButton_->setStyleSheet(QStringLiteral(
        "QToolButton { background: transparent; border: 0; padding: 0; }"
        "QToolButton:hover { background: #334454; border-radius: 3px; }"));
    resetButton_->setToolTip(nodeText("恢复材质默认颜色", "Use the material color"));
    resetButton_->setAccessibleName(resetButton_->toolTip());
    resetButton_->setIcon(style()->standardIcon(QStyle::SP_BrowserReload));
    resetButton_->setFixedSize(gt::ui::dps(25, 26));
    resetButton_->setIconSize(gt::ui::dps(14, 14));
    colors->addWidget(colorButton_, 1);
    colors->addWidget(resetButton_);
    label(1, nodeText("颜色", "Color"), colorButton_);
    grid->addLayout(colors, 1, 1);

    connect(materialCombo_, &QComboBox::currentIndexChanged, this, [this](int index) {
        if (index < 0 || ids_.isEmpty()) return;
        material_ = materialCombo_->currentData().toString();
        updateControls();
        emit editedByUser();
    });
    connect(colorButton_, &QPushButton::clicked, this, [this]() {
        if (ids_.isEmpty()) return;
        const auto selection = ids_;
        const auto initial = materialColor(edited(originals_.first()));
        const auto chosen = QColorDialog::getColor(initial, this, colorButton_->toolTip());
        if (!chosen.isValid() || ids_ != selection) return;
        color_ = chosen;
        updateControls();
        emit editedByUser();
    });
    connect(resetButton_, &QToolButton::clicked, this, [this]() {
        color_ = QColor();
        updateControls();
        emit editedByUser();
    });
}

bool BodyAppearanceEditor::setBodies(const gt::model::GuiModel& model, const QVector<int>& ids) {
    material_.reset();
    color_.reset();
    ids_.clear();
    originals_.clear();
    for (const int id : ids) {
        const auto* node = model.findGeneralizedNode(id);
        if (!node || node->meshVertices.empty() || node->meshFaces.empty()) {
            originals_.clear();
            return false;
        }
        originals_.append(node->appearance);
    }
    if (originals_.isEmpty()) return false;
    ids_ = ids;
    updateControls();
    return true;
}

gt::rendering::AssetAppearance BodyAppearanceEditor::edited(gt::rendering::AssetAppearance value) const {
    if (material_ && value.material != *material_) {
        value.material = *material_;
        // Explicit finish values would otherwise mask a newly selected preset.
        value.metalness = value.roughness = -1.;
    }
    if (color_) value.color = *color_;
    return value;
}

void BodyAppearanceEditor::updateControls() {
    const auto first = edited(originals_.first());
    bool mixedColor = false, mixedMaterial = false;
    for (const auto& initial : std::as_const(originals_)) {
        const auto value = edited(initial);
        mixedMaterial |= value.material != first.material;
        mixedColor |= value.color != first.color;
    }
    const QSignalBlocker block(materialCombo_);
    materialCombo_->setCurrentIndex(mixedMaterial ? -1 : materialCombo_->findData(first.material));
    const auto color = first.color;
    resetButton_->setEnabled(mixedColor || color.isValid());
    const bool custom = !mixedColor && color.isValid();
    const auto background = custom ? color.name().toUpper() : QStringLiteral("#232d37");
    const auto text = custom ? background : mixedColor ? nodeText("多个值", "Mixed") : nodeText("自动", "Auto");
    colorButton_->setText(text);
    colorButton_->setStyleSheet(QStringLiteral(
        "QPushButton#bodyColorButton { background-color: %1; color: %2; border: 1px solid %3;"
        " border-radius: 4px; padding: 1px 2px; }"
        "QPushButton#bodyColorButton:hover { border-color: #9acaff; }")
        .arg(background, custom && qGray(color.rgb()) > 140 ? "#101820" : "#ffffff",
             custom ? "#61768a" : "#374756"));
    QIcon icon;
    if (!mixedColor && !mixedMaterial && !custom && !first.material.isEmpty()) {
        QPixmap swatch(gt::ui::dps(13, 13));
        swatch.fill(materialColor(first));
        icon = QIcon(swatch);
    }
    colorButton_->setIcon(icon);
}

void GeneralizedNodeEditDialog::setBodies(const gt::model::GuiModel& model, const QVector<int>& ids) {
    if (!appearance_->setBodies(model, ids)) return;
    modeCombo_->insertItem(0, nodeText("外观", "Appearance"), static_cast<int>(EditMode::Appearance));
    modeCombo_->setCurrentIndex(0);
    if (!batchMode_) {
        setWindowTitle(nodeText("编辑刚体", "Edit rigid body"));
        titleLabel_->setText(nodeText("刚体 · %1", "Body · %1").arg(model.findGeneralizedNode(ids.first())->name));
    }
}

GeneralizedNodeEditDialog::GeneralizedNodeEditDialog(const QString& nodeName,
                                                     float currentMass,
                                                     double currentDensity,
                                                     QWidget* parent,
                                                     bool batchMode)
    : QDialog(parent),
      batchMode_(batchMode) {
    setWindowTitle(batchMode_ ? QStringLiteral("Batch Edit Nodes")
                              : QStringLiteral("Edit Node"));
    setModal(true);
    resize(gt::ui::dps(380, 280));

    auto* rootLayout = new QVBoxLayout(this);
    rootLayout->setContentsMargins(gt::ui::dp(16), gt::ui::dp(16), gt::ui::dp(16), gt::ui::dp(16));
    rootLayout->setSpacing(gt::ui::dp(10));

    titleLabel_ = new QLabel(batchMode_
                                 ? QStringLiteral("Batch Edit %1").arg(nodeName)
                                 : QStringLiteral("Edit \"%1\"").arg(nodeName),
                             this);
    QFont titleFont = titleLabel_->font();
    titleFont.setPointSizeF(13.0 * gt::ui::UiScale::instance().fontScale());
    titleFont.setBold(true);
    titleLabel_->setFont(titleFont);
    titleLabel_->setWordWrap(true);
    rootLayout->addWidget(titleLabel_);

    form_ = new QFormLayout();
    form_->setHorizontalSpacing(gt::ui::dp(7));
    form_->setVerticalSpacing(8);

    modeCombo_ = new QComboBox(this);
    modeCombo_->setObjectName("nodeEditMode");
    modeCombo_->addItem(QStringLiteral("Rotate"), static_cast<int>(EditMode::Rotate));
    modeCombo_->addItem(QStringLiteral("Scale"), static_cast<int>(EditMode::Scale));
    modeCombo_->addItem(QStringLiteral("Mass"), static_cast<int>(EditMode::Mass));
    modeCombo_->addItem(nodeText("密度", "Density"), static_cast<int>(EditMode::Density));
    form_->addRow(nodeText("模式", "Mode"), modeCombo_);
    form_->labelForField(modeCombo_)->setFixedWidth(gt::ui::dp(62));

    axisCombo_ = new QComboBox(this);
    axisCombo_->addItem(QStringLiteral("X"), QStringLiteral("X"));
    axisCombo_->addItem(QStringLiteral("Y"), QStringLiteral("Y"));
    axisCombo_->addItem(QStringLiteral("Z"), QStringLiteral("Z"));
    form_->addRow(QStringLiteral("Axis"), axisCombo_);

    angleSpin_ = new gt::ui::SmartDoubleSpinBox(this);
    angleSpin_->setRange(-3600.0, 3600.0);
    angleSpin_->setDecimals(4);
    angleSpin_->setSingleStep(5.0);
    angleSpin_->setValue(30.0);
    form_->addRow(QStringLiteral("Angle (deg)"), angleSpin_);

    directionCombo_ = new QComboBox(this);
    directionCombo_->addItem(QStringLiteral("Global"), QStringLiteral("Global"));
    directionCombo_->addItem(QStringLiteral("X"), QStringLiteral("X"));
    directionCombo_->addItem(QStringLiteral("Y"), QStringLiteral("Y"));
    directionCombo_->addItem(QStringLiteral("Z"), QStringLiteral("Z"));
    form_->addRow(QStringLiteral("Direction"), directionCombo_);

    scaleSpin_ = new gt::ui::SmartDoubleSpinBox(this);
    scaleSpin_->setRange(1.0e-6, 1.0e6);
    scaleSpin_->setDecimals(6);
    scaleSpin_->setSingleStep(0.1);
    scaleSpin_->setValue(1.2);
    form_->addRow(QStringLiteral("Scale"), scaleSpin_);

    massSpin_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Mass, this);
    massSpin_->setRange(0.0, 1.0e12);
    massSpin_->setDecimals(6);
    massSpin_->setSiValue(currentMass);
    form_->addRow(QStringLiteral("Mass"), massSpin_);

    densitySpin_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Density, this);
    densitySpin_->setRange(0.0, 1.0e12);
    densitySpin_->setDecimals(6);
    densitySpin_->setSiValue(currentDensity, QStringLiteral("kg/m3"));
    form_->addRow(nodeText("密度", "Density"), densitySpin_);

    rootLayout->addLayout(form_);
    appearance_ = new BodyAppearanceEditor(this);
    rootLayout->addWidget(appearance_);
    rootLayout->addStretch();

    auto* buttonBox = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, this);
    connect(buttonBox, &QDialogButtonBox::accepted, this, &QDialog::accept);
    connect(buttonBox, &QDialogButtonBox::rejected, this, &QDialog::reject);
    rootLayout->addWidget(buttonBox);

    connect(modeCombo_, &QComboBox::currentIndexChanged, this, [this]() { updateUiState(); });
    updateUiState();
    gt::ui::finalizeDialogWindow(this, parentWidget(), QSize(330, 212));
    // Preserve the same width across modes, including short body names.
    rootLayout->setSizeConstraint(QLayout::SetNoConstraint);
}

GeneralizedNodeEditDialog::Result GeneralizedNodeEditDialog::result() const {
    Result value;
    value.mode = static_cast<EditMode>(modeCombo_->currentData().toInt());
    value.axisName = axisCombo_->currentData().toString();
    value.directionName = directionCombo_->currentData().toString();
    value.angleDeg = angleSpin_->value();
    value.scaleFactor = scaleSpin_->value();
    value.massValue = massSpin_->siValue();
    value.densityValue = densitySpin_->siValue();
    return value;
}

void GeneralizedNodeEditDialog::setDialogTitles(const QString& windowTitle,
                                                const QString& headline,
                                                const QString& hint) {
    Q_UNUSED(hint);
    if (batchMode_ && !appearance_->bodyIds().isEmpty()) {
        setWindowTitle(nodeText("批量编辑刚体", "Edit rigid bodies"));
        titleLabel_->setText(nodeText("批量编辑 · %1 个刚体", "Edit %1 rigid bodies").arg(appearance_->bodyIds().size()));
        return;
    }
    if (!windowTitle.trimmed().isEmpty()) {
        setWindowTitle(windowTitle);
    }
    if (titleLabel_ != nullptr && !headline.trimmed().isEmpty()) {
        titleLabel_->setText(headline);
    }
}

void GeneralizedNodeEditDialog::updateUiState() {
    const EditMode mode = static_cast<EditMode>(modeCombo_->currentData().toInt());
    const bool rotateMode = mode == EditMode::Rotate;
    const bool scaleMode = mode == EditMode::Scale;
    const bool massMode = mode == EditMode::Mass;
    const bool densityMode = mode == EditMode::Density;

    appearance_->setVisible(mode == EditMode::Appearance);
    form_->setRowVisible(axisCombo_, rotateMode);
    form_->setRowVisible(angleSpin_, rotateMode);
    form_->setRowVisible(directionCombo_, scaleMode);
    form_->setRowVisible(scaleSpin_, scaleMode);
    form_->setRowVisible(massSpin_, massMode);
    form_->setRowVisible(densitySpin_, densityMode);
    axisCombo_->setEnabled(rotateMode);
    angleSpin_->setEnabled(rotateMode);
    directionCombo_->setEnabled(scaleMode);
    scaleSpin_->setEnabled(scaleMode);
    massSpin_->setEnabled(massMode);
    densitySpin_->setEnabled(densityMode);
}
