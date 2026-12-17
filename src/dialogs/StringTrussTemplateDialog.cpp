#include <QCoreApplication>
#include "dialogs/StringTrussTemplateDialog.h"

#include "dialogs/SectionSelectionDialog.h"
#include "SceneViewportWidget.h"
#include "model/GuiModel.h"
#include "model/SectionGeometry.h"
#include "ui/UiScale.h"
#include "ui/UnitValueWidget.h"

#include <QCheckBox>
#include <QComboBox>
#include <QDialogButtonBox>
#include <QFormLayout>
#include <QFrame>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QPushButton>
#include <QScrollArea>
#include <QSignalBlocker>
#include <QSizePolicy>
#include <QSpinBox>
#include <QSplitter>
#include <QTimer>
#include <QVBoxLayout>

#include <algorithm>
#include <exception>
#include <initializer_list>

namespace {

constexpr int kPreviewNodeLimit = 15000;

void setComboData(QComboBox* combo, const QString& value) {
    if (combo == nullptr) {
        return;
    }
    const int index = combo->findData(value.trimmed().toLower());
    combo->setCurrentIndex(index >= 0 ? index : 0);
}

void setupEdit(gt::ui::UnitValueWidget* edit, double value, const QString& unitId) {
    if (edit == nullptr) {
        return;
    }
    edit->setRange(0.0, 1.0e18);
    edit->setDecimals(6);
    edit->setSingleStep(0.1);
    edit->setSiValue(value, unitId);
}

void setupSignedEdit(gt::ui::UnitValueWidget* edit, double value, const QString& unitId) {
    if (edit == nullptr) {
        return;
    }
    edit->setRange(-1.0e18, 1.0e18);
    edit->setDecimals(6);
    edit->setSingleStep(0.1);
    edit->setSiValue(value, unitId);
}

double siOr(const gt::ui::UnitValueWidget* edit, double fallback) {
    return edit != nullptr ? edit->siValue() : fallback;
}

QFormLayout* makeForm(QGroupBox* group) {
    auto* form = new QFormLayout(group);
    form->setHorizontalSpacing(gt::ui::dp(12));
    form->setVerticalSpacing(gt::ui::dp(8));
    return form;
}

} // namespace

StringTrussTemplateDialog::StringTrussTemplateDialog(QWidget* parent)
    : QDialog(parent) {
    setWindowTitle(QCoreApplication::translate("CGCS", "张弦桁架模板"));
    setModal(true);
    resize(gt::ui::dp(1160), gt::ui::dp(760));
    setMinimumSize(gt::ui::dps(920, 580));
    buildUi();
    setOptions(gt::templates::StringTrussTemplateOptions());
    connectPreviewInputs();
    refreshPreview();
}

void StringTrussTemplateDialog::buildUi() {
    auto* rootLayout = new QVBoxLayout(this);
    rootLayout->setContentsMargins(gt::ui::dp(14), gt::ui::dp(14), gt::ui::dp(14), gt::ui::dp(12));
    rootLayout->setSpacing(gt::ui::dp(10));

    auto* splitter = new QSplitter(Qt::Horizontal, this);
    splitter->setChildrenCollapsible(false);
    rootLayout->addWidget(splitter, 1);

    auto* scrollArea = new QScrollArea(splitter);
    scrollArea->setWidgetResizable(true);
    scrollArea->setFrameShape(QFrame::NoFrame);
    scrollArea->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    auto* parameterPanel = new QWidget(scrollArea);
    auto* parameterLayout = new QVBoxLayout(parameterPanel);
    parameterLayout->setContentsMargins(0, 0, gt::ui::dp(8), 0);
    parameterLayout->setSpacing(gt::ui::dp(10));

    // 1. 几何与桁架截面
    auto* geometryGroup = new QGroupBox(QCoreApplication::translate("CGCS", "单榀几何与桁架截面"), parameterPanel);
    auto* geometryForm = makeForm(geometryGroup);
    nameEdit_ = new QLineEdit(geometryGroup);
    sectionShapeCombo_ = new QComboBox(geometryGroup);
    sectionShapeCombo_->addItem(QCoreApplication::translate("CGCS", "倒三角形空间管桁架（2 上弦 + 1 下弦）"),
                                QStringLiteral("inverted_triangle"));
    sectionShapeCombo_->addItem(QCoreApplication::translate("CGCS", "矩形空间桁架（2 上弦 + 2 下弦）"),
                                QStringLiteral("rectangle"));
    sectionShapeCombo_->addItem(QCoreApplication::translate("CGCS", "正三角形空间桁架（1 上弦 + 2 下弦）"),
                                QStringLiteral("upright_triangle"));
    cableLayoutCombo_ = new QComboBox(geometryGroup);
    cableLayoutCombo_->addItem(QCoreApplication::translate("CGCS", "单下弦索（双下弦截面配 V 形双撑杆）"), QStringLiteral("single"));
    cableLayoutCombo_->addItem(QCoreApplication::translate("CGCS", "双下弦索（双下弦截面配竖向双撑杆）"), QStringLiteral("double"));
    cableLayoutCombo_->setToolTip(QCoreApplication::translate("CGCS", "倒三角形截面仅 1 根下弦，自动采用单下弦索与竖向撑杆。"));

    spanEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Length, geometryGroup);
    divisionsSpin_ = new QSpinBox(geometryGroup);
    divisionsSpin_->setRange(2, 200);
    archRiseEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Length, geometryGroup);
    trussDepthEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Length, geometryGroup);
    endTrussDepthEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Length, geometryGroup);
    endTrussDepthEdit_->setToolTip(QCoreApplication::translate("CGCS", "填 0 表示等高桁架（与跨中同高）；大于 0 时桁架高度呈抛物线渐变。"));
    trussWidthEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Length, geometryGroup);
    cableSagEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Length, geometryGroup);
    supportHeightEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Length, geometryGroup);
    strutIntervalSpin_ = new QSpinBox(geometryGroup);
    strutIntervalSpin_->setRange(1, 50);
    strutIntervalSpin_->setToolTip(QCoreApplication::translate("CGCS", "每隔几个桁架节间设一道撑杆（从两端对称向跨中排布）。"));
    strutStyleCombo_ = new QComboBox(geometryGroup);
    strutStyleCombo_->addItem(QCoreApplication::translate("CGCS", "竖向直撑杆"), QStringLiteral("vertical"));
    strutStyleCombo_->addItem(QCoreApplication::translate("CGCS", "面内 V 字型斜撑"), QStringLiteral("v_shape"));
    strutStyleCombo_->setToolTip(QCoreApplication::translate("CGCS", "面内 V 字型斜撑在跨度立面形成三角形，能直接抵抗滑动连续索在索夹处的切向不平衡力。"));
    vStrutSpanPanelsSpin_ = new QSpinBox(geometryGroup);
    vStrutSpanPanelsSpin_->setRange(1, 20);
    vStrutSpanPanelsSpin_->setToolTip(
        QCoreApplication::translate("CGCS", "V 撑上端在桁架下弦张开的节间数：2 表示左右各 1 节间（步距=2 时成连续 W 形，步距≥3 时成独立 V 形）；1 表示单节间中点下垂 V 撑。"));
    includeFramesCheck_ = new QCheckBox(QCoreApplication::translate("CGCS", "生成截面横隔框"), geometryGroup);
    includeDiagonalsCheck_ = new QCheckBox(QCoreApplication::translate("CGCS", "生成 Warren 斜腹杆"), geometryGroup);

    geometryForm->addRow(QCoreApplication::translate("CGCS", "名称"), nameEdit_);
    geometryForm->addRow(QCoreApplication::translate("CGCS", "桁架截面"), sectionShapeCombo_);
    geometryForm->addRow(QCoreApplication::translate("CGCS", "下弦索布置"), cableLayoutCombo_);
    geometryForm->addRow(QCoreApplication::translate("CGCS", "跨度"), spanEdit_);
    geometryForm->addRow(QCoreApplication::translate("CGCS", "跨向节间数"), divisionsSpin_);
    geometryForm->addRow(QCoreApplication::translate("CGCS", "上弦起拱矢高"), archRiseEdit_);
    geometryForm->addRow(QCoreApplication::translate("CGCS", "跨中桁架高度"), trussDepthEdit_);
    geometryForm->addRow(QCoreApplication::translate("CGCS", "端部桁架高度"), endTrussDepthEdit_);
    geometryForm->addRow(QCoreApplication::translate("CGCS", "桁架截面宽度"), trussWidthEdit_);
    geometryForm->addRow(QCoreApplication::translate("CGCS", "下弦索垂度"), cableSagEdit_);
    geometryForm->addRow(QCoreApplication::translate("CGCS", "支座标高"), supportHeightEdit_);
    geometryForm->addRow(QCoreApplication::translate("CGCS", "撑杆步距（节间）"), strutIntervalSpin_);
    geometryForm->addRow(QCoreApplication::translate("CGCS", "撑杆形式"), strutStyleCombo_);
    geometryForm->addRow(QCoreApplication::translate("CGCS", "V 撑张开节间数"), vStrutSpanPanelsSpin_);
    geometryForm->addRow(QString(), includeFramesCheck_);
    geometryForm->addRow(QString(), includeDiagonalsCheck_);
    parameterLayout->addWidget(geometryGroup);

    // 2. 多榀布置与支座
    auto* layoutGroup = new QGroupBox(QCoreApplication::translate("CGCS", "多榀布置与支座"), parameterPanel);
    auto* layoutForm = makeForm(layoutGroup);
    trussCountSpin_ = new QSpinBox(layoutGroup);
    trussCountSpin_->setRange(1, 50);
    trussSpacingEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Length, layoutGroup);
    includeLongitudinalTiesCheck_ = new QCheckBox(QCoreApplication::translate("CGCS", "生成上弦纵向系杆/檩条"), layoutGroup);
    includeLowerTiesCheck_ = new QCheckBox(QCoreApplication::translate("CGCS", "生成下弦纵向系杆（端部与撑杆处）"), layoutGroup);
    roofBracingModeCombo_ = new QComboBox(layoutGroup);
    roofBracingModeCombo_->addItem(QCoreApplication::translate("CGCS", "端开间 X 形水平支撑"), QStringLiteral("end_bays"));
    roofBracingModeCombo_->addItem(QCoreApplication::translate("CGCS", "全开间 X 形水平支撑"), QStringLiteral("all_bays"));
    roofBracingModeCombo_->addItem(QCoreApplication::translate("CGCS", "不设屋面水平支撑"), QStringLiteral("none"));
    includeSupportsCheck_ = new QCheckBox(QCoreApplication::translate("CGCS", "生成支座约束"), layoutGroup);
    supportModeCombo_ = new QComboBox(layoutGroup);
    supportModeCombo_->addItem(QCoreApplication::translate("CGCS", "一端固定铰 + 一端滑动铰（自平衡）"), QStringLiteral("pinned_roller"));
    supportModeCombo_->addItem(QCoreApplication::translate("CGCS", "两端固定铰支"), QStringLiteral("pinned"));
    supportModeCombo_->addItem(QCoreApplication::translate("CGCS", "两端固结"), QStringLiteral("fixed"));
    supportModeCombo_->addItem(QCoreApplication::translate("CGCS", "不设支座"), QStringLiteral("none"));

    layoutForm->addRow(QCoreApplication::translate("CGCS", "桁架榀数"), trussCountSpin_);
    layoutForm->addRow(QCoreApplication::translate("CGCS", "相邻榀中心距"), trussSpacingEdit_);
    layoutForm->addRow(QString(), includeLongitudinalTiesCheck_);
    layoutForm->addRow(QString(), includeLowerTiesCheck_);
    layoutForm->addRow(QCoreApplication::translate("CGCS", "屋面水平支撑"), roofBracingModeCombo_);
    layoutForm->addRow(QString(), includeSupportsCheck_);
    layoutForm->addRow(QCoreApplication::translate("CGCS", "支座形式"), supportModeCombo_);
    parameterLayout->addWidget(layoutGroup);

    // 3. 下弦拉索与预应力
    auto* cableGroup = new QGroupBox(QCoreApplication::translate("CGCS", "下弦拉索与预应力"), parameterPanel);
    auto* cableForm = makeForm(cableGroup);
    cableContinuityCombo_ = new QComboBox(cableGroup);
    cableContinuityCombo_->addItem(QCoreApplication::translate("CGCS", "分段普通索（索夹处分段）"), false);
    cableContinuityCombo_->addItem(QCoreApplication::translate("CGCS", "滑动连续索（多节点连续滑移索）"), true);
    cableContinuityCombo_->setToolTip(
        QCoreApplication::translate("CGCS", "滑动连续索整根拉索生成 1 个多节点连续索单元，拉索可在各撑杆底端索夹节点自由滑移；建议配合面内 V 形斜撑使用。"));
    cableAnalysisTypeCombo_ = new QComboBox(cableGroup);
    cableAnalysisTypeCombo_->addItem(QCoreApplication::translate("CGCS", "弹性原长（type1，按预拉力反算原长）"), 1);
    cableAnalysisTypeCombo_->addItem(QCoreApplication::translate("CGCS", "初始力（type0，恒力单元）"), 0);
    cablePrestressLabel_ = new QLabel(QCoreApplication::translate("CGCS", "单索水平预拉力"), cableGroup);
    cablePrestressEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Force, cableGroup);
    cablePrestressEdit_->setToolTip(QCoreApplication::translate("CGCS", "分段普通索为水平预拉力 H（各段 N = H·L/Lh）；滑动连续索为整索统一预拉力 T。"));
    cableEditors_.elasticModulus = new gt::ui::UnitValueWidget(gt::units::Quantity::ElasticModulus, cableGroup);
    cableEditors_.area = new gt::ui::UnitValueWidget(gt::units::Quantity::Area, cableGroup);
    cableEditors_.density = new gt::ui::UnitValueWidget(gt::units::Quantity::Density, cableGroup);
    auto* cableSecRow = new QWidget(cableGroup);
    auto* cableSecLayout = new QHBoxLayout(cableSecRow);
    cableSecLayout->setContentsMargins(0, 0, 0, 0);
    cableSecLayout->setSpacing(gt::ui::dp(8));
    cableEditors_.sectionButton = new QPushButton(QCoreApplication::translate("CGCS", "选择截面"), cableSecRow);
    cableEditors_.sectionLabel = new QLabel(QCoreApplication::translate("CGCS", "未选择截面"), cableSecRow);
    cableEditors_.sectionLabel->setWordWrap(true);
    cableSecLayout->addWidget(cableEditors_.sectionButton);
    cableSecLayout->addWidget(cableEditors_.sectionLabel, 1);

    cableForm->addRow(QCoreApplication::translate("CGCS", "拉索连接方式"), cableContinuityCombo_);
    cableForm->addRow(QCoreApplication::translate("CGCS", "索单元类型"), cableAnalysisTypeCombo_);
    cableForm->addRow(cablePrestressLabel_, cablePrestressEdit_);
    cableForm->addRow(QCoreApplication::translate("CGCS", "截面"), cableSecRow);
    cableForm->addRow(QStringLiteral("E"), cableEditors_.elasticModulus);
    cableForm->addRow(QStringLiteral("A"), cableEditors_.area);
    cableForm->addRow(QCoreApplication::translate("CGCS", "密度"), cableEditors_.density);
    parameterLayout->addWidget(cableGroup);

    // 4. 撑杆（二力杆 type1）
    auto* strutGroup = new QGroupBox(QCoreApplication::translate("CGCS", "撑杆（二力杆 type1）"), parameterPanel);
    auto* strutForm = makeForm(strutGroup);
    strutEditors_.elasticModulus = new gt::ui::UnitValueWidget(gt::units::Quantity::ElasticModulus, strutGroup);
    strutEditors_.area = new gt::ui::UnitValueWidget(gt::units::Quantity::Area, strutGroup);
    strutEditors_.density = new gt::ui::UnitValueWidget(gt::units::Quantity::Density, strutGroup);
    auto* strutSecRow = new QWidget(strutGroup);
    auto* strutSecLayout = new QHBoxLayout(strutSecRow);
    strutSecLayout->setContentsMargins(0, 0, 0, 0);
    strutSecLayout->setSpacing(gt::ui::dp(8));
    strutEditors_.sectionButton = new QPushButton(QCoreApplication::translate("CGCS", "选择截面"), strutSecRow);
    strutEditors_.sectionLabel = new QLabel(QCoreApplication::translate("CGCS", "未选择截面"), strutSecRow);
    strutEditors_.sectionLabel->setWordWrap(true);
    strutSecLayout->addWidget(strutEditors_.sectionButton);
    strutSecLayout->addWidget(strutEditors_.sectionLabel, 1);

    strutForm->addRow(QCoreApplication::translate("CGCS", "截面"), strutSecRow);
    strutForm->addRow(QStringLiteral("E"), strutEditors_.elasticModulus);
    strutForm->addRow(QStringLiteral("A"), strutEditors_.area);
    strutForm->addRow(QCoreApplication::translate("CGCS", "密度"), strutEditors_.density);
    parameterLayout->addWidget(strutGroup);

    // 5. 上弦桁架弦杆 & 腹杆/系杆（梁单元）
    parameterLayout->addWidget(
        buildBeamMaterialGroup(QStringLiteral("桁架弦杆（梁单元，默认 Φ245×10）"), parameterPanel, &chordEditors_));
    parameterLayout->addWidget(
        buildBeamMaterialGroup(QStringLiteral("腹杆/横隔/系杆（梁单元，默认 Φ140×6）"), parameterPanel, &webEditors_));

    parameterLayout->addStretch(1);
    scrollArea->setWidget(parameterPanel);

    // 右侧三维实时预览
    auto* previewPanel = new QWidget(splitter);
    auto* previewLayout = new QVBoxLayout(previewPanel);
    previewLayout->setContentsMargins(gt::ui::dp(6), 0, 0, 0);
    previewLayout->setSpacing(gt::ui::dp(8));
    previewViewport_ = new SceneViewportWidget(previewPanel);
    previewViewport_->setMinimumSize(gt::ui::dps(460, 400));
    previewLayout->addWidget(previewViewport_, 1);
    previewInfoLabel_ = new QLabel(previewPanel);
    previewInfoLabel_->setWordWrap(true);
    previewInfoLabel_->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Minimum);
    previewLayout->addWidget(previewInfoLabel_, 0);
    splitter->addWidget(previewPanel);
    splitter->setSizes({gt::ui::dp(430), gt::ui::dp(710)});

    buttonBox_ = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, this);
    if (QPushButton* okButton = buttonBox_->button(QDialogButtonBox::Ok)) {
        okButton->setText(QCoreApplication::translate("CGCS", "创建"));
    }
    if (QPushButton* cancelButton = buttonBox_->button(QDialogButtonBox::Cancel)) {
        cancelButton->setText(QCoreApplication::translate("CGCS", "取消"));
    }
    connect(buttonBox_, &QDialogButtonBox::accepted, this, &QDialog::accept);
    connect(buttonBox_, &QDialogButtonBox::rejected, this, &QDialog::reject);
    rootLayout->addWidget(buttonBox_, 0);

    previewTimer_ = new QTimer(this);
    previewTimer_->setSingleShot(true);
    previewTimer_->setInterval(150);
    connect(previewTimer_, &QTimer::timeout, this, &StringTrussTemplateDialog::refreshPreview);
}

QWidget* StringTrussTemplateDialog::buildBeamMaterialGroup(const QString& title,
                                                           QWidget* parent,
                                                           BeamMaterialEditors* editors) {
    auto* group = new QGroupBox(title, parent);
    auto* form = makeForm(group);
    editors->elasticModulus = new gt::ui::UnitValueWidget(gt::units::Quantity::ElasticModulus, group);
    editors->area = new gt::ui::UnitValueWidget(gt::units::Quantity::Area, group);
    editors->inertiaY = new gt::ui::UnitValueWidget(gt::units::Quantity::Inertia, group);
    editors->inertiaZ = new gt::ui::UnitValueWidget(gt::units::Quantity::Inertia, group);
    editors->torsionConstant = new gt::ui::UnitValueWidget(gt::units::Quantity::Inertia, group);
    editors->density = new gt::ui::UnitValueWidget(gt::units::Quantity::Density, group);
    auto* sectionRow = new QWidget(group);
    auto* sectionLayout = new QHBoxLayout(sectionRow);
    sectionLayout->setContentsMargins(0, 0, 0, 0);
    sectionLayout->setSpacing(gt::ui::dp(8));
    editors->sectionButton = new QPushButton(QCoreApplication::translate("CGCS", "选择截面"), sectionRow);
    editors->sectionLabel = new QLabel(QCoreApplication::translate("CGCS", "未选择截面"), sectionRow);
    editors->sectionLabel->setWordWrap(true);
    sectionLayout->addWidget(editors->sectionButton);
    sectionLayout->addWidget(editors->sectionLabel, 1);
    form->addRow(QCoreApplication::translate("CGCS", "截面"), sectionRow);
    form->addRow(QStringLiteral("E"), editors->elasticModulus);
    form->addRow(QStringLiteral("A"), editors->area);
    form->addRow(QStringLiteral("Iy"), editors->inertiaY);
    form->addRow(QStringLiteral("Iz"), editors->inertiaZ);
    form->addRow(QStringLiteral("J"), editors->torsionConstant);
    form->addRow(QCoreApplication::translate("CGCS", "密度"), editors->density);
    return group;
}

void StringTrussTemplateDialog::connectPreviewInputs() {
    connect(nameEdit_, &QLineEdit::textChanged, this, &StringTrussTemplateDialog::schedulePreviewRefresh);
    connect(sectionShapeCombo_, qOverload<int>(&QComboBox::currentIndexChanged), this, [this] {
        updateControlState();
        schedulePreviewRefresh();
    });
    for (QComboBox* combo : {strutStyleCombo_, cableContinuityCombo_}) {
        connect(combo, qOverload<int>(&QComboBox::currentIndexChanged), this, [this] {
            updateControlState();
            schedulePreviewRefresh();
        });
    }
    for (QComboBox* combo : {cableLayoutCombo_, roofBracingModeCombo_, supportModeCombo_, cableAnalysisTypeCombo_}) {
        connect(combo, qOverload<int>(&QComboBox::currentIndexChanged),
                this, &StringTrussTemplateDialog::schedulePreviewRefresh);
    }
    connect(trussCountSpin_, qOverload<int>(&QSpinBox::valueChanged), this, [this] {
        updateControlState();
        schedulePreviewRefresh();
    });
    for (QSpinBox* spin : {divisionsSpin_, strutIntervalSpin_, vStrutSpanPanelsSpin_}) {
        connect(spin, qOverload<int>(&QSpinBox::valueChanged),
                this, &StringTrussTemplateDialog::schedulePreviewRefresh);
    }
    for (QCheckBox* check : {includeFramesCheck_, includeDiagonalsCheck_, includeLongitudinalTiesCheck_,
                             includeLowerTiesCheck_, includeSupportsCheck_}) {
        connect(check, &QCheckBox::toggled, this, [this] {
            updateControlState();
            schedulePreviewRefresh();
        });
    }
    for (gt::ui::UnitValueWidget* edit : {spanEdit_, archRiseEdit_, trussDepthEdit_, endTrussDepthEdit_,
                                          trussWidthEdit_, cableSagEdit_, supportHeightEdit_, trussSpacingEdit_,
                                          cablePrestressEdit_, cableEditors_.elasticModulus, cableEditors_.area,
                                          cableEditors_.density, strutEditors_.elasticModulus, strutEditors_.area,
                                          strutEditors_.density}) {
        connect(edit, &gt::ui::UnitValueWidget::valueChanged,
                this, &StringTrussTemplateDialog::schedulePreviewRefresh);
    }
    connect(cableEditors_.sectionButton, &QPushButton::clicked, this, [this] { chooseLineSection(&cableEditors_); });
    connect(strutEditors_.sectionButton, &QPushButton::clicked, this, [this] { chooseLineSection(&strutEditors_); });
    for (BeamMaterialEditors* editors : {&chordEditors_, &webEditors_}) {
        for (gt::ui::UnitValueWidget* edit : {editors->elasticModulus, editors->area, editors->inertiaY,
                                              editors->inertiaZ, editors->torsionConstant, editors->density}) {
            connect(edit, &gt::ui::UnitValueWidget::valueChanged,
                    this, &StringTrussTemplateDialog::schedulePreviewRefresh);
        }
        connect(editors->sectionButton, &QPushButton::clicked, this, [this, editors] { chooseBeamSection(editors); });
    }
}

void StringTrussTemplateDialog::setOptions(const gt::templates::StringTrussTemplateOptions& inputOptions) {
    const QSignalBlocker b1(sectionShapeCombo_);
    const QSignalBlocker b2(cableLayoutCombo_);
    const QSignalBlocker b3(divisionsSpin_);
    const QSignalBlocker b4(strutIntervalSpin_);
    const QSignalBlocker b5(trussCountSpin_);
    const QSignalBlocker b6(roofBracingModeCombo_);
    const QSignalBlocker b7(supportModeCombo_);
    const QSignalBlocker b8(cableAnalysisTypeCombo_);
    const QSignalBlocker b9(includeFramesCheck_);
    const QSignalBlocker b10(includeDiagonalsCheck_);
    const QSignalBlocker b11(includeLongitudinalTiesCheck_);
    const QSignalBlocker b12(includeLowerTiesCheck_);
    const QSignalBlocker b13(includeSupportsCheck_);
    const QSignalBlocker b14(strutStyleCombo_);
    const QSignalBlocker b15(vStrutSpanPanelsSpin_);
    const QSignalBlocker b16(cableContinuityCombo_);

    gt::templates::StringTrussTemplateOptions value = inputOptions;
    value.sectionShape = gt::templates::normalizedStringTrussSectionShape(value.sectionShape);
    value.cableLayout = gt::templates::normalizedStringTrussCableLayout(value.cableLayout);
    value.strutStyle = gt::templates::normalizedStringTrussStrutStyle(value.strutStyle);
    value.roofBracingMode = gt::templates::normalizedStringTrussRoofBracingMode(value.roofBracingMode);
    value.supportMode = gt::templates::normalizedStringTrussSupportMode(value.supportMode);

    nameEdit_->setText(value.name.trimmed().isEmpty() ? QStringLiteral("String Truss") : value.name);
    setComboData(sectionShapeCombo_, value.sectionShape);
    setComboData(cableLayoutCombo_, value.cableLayout);
    setupEdit(spanEdit_, value.span, QStringLiteral("m"));
    divisionsSpin_->setValue(std::clamp(value.divisions, 2, 200));
    setupSignedEdit(archRiseEdit_, value.archRise, QStringLiteral("m"));
    setupEdit(trussDepthEdit_, value.trussDepth, QStringLiteral("m"));
    setupEdit(endTrussDepthEdit_, std::max(0.0, value.endTrussDepth), QStringLiteral("m"));
    setupEdit(trussWidthEdit_, value.trussWidth, QStringLiteral("m"));
    setupSignedEdit(cableSagEdit_, value.cableSag, QStringLiteral("m"));
    setupSignedEdit(supportHeightEdit_, value.supportHeight, QStringLiteral("m"));
    strutIntervalSpin_->setValue(std::clamp(value.strutInterval, 1, 50));
    setComboData(strutStyleCombo_, value.strutStyle);
    vStrutSpanPanelsSpin_->setValue(std::clamp(value.vStrutSpanPanels, 1, 20));
    includeFramesCheck_->setChecked(value.includeFrames);
    includeDiagonalsCheck_->setChecked(value.includeDiagonals);

    trussCountSpin_->setValue(std::clamp(value.trussCount, 1, 50));
    setupEdit(trussSpacingEdit_, value.trussSpacing, QStringLiteral("m"));
    includeLongitudinalTiesCheck_->setChecked(value.includeLongitudinalTies);
    includeLowerTiesCheck_->setChecked(value.includeLowerTies);
    setComboData(roofBracingModeCombo_, value.roofBracingMode);
    includeSupportsCheck_->setChecked(value.includeSupports);
    setComboData(supportModeCombo_, value.supportMode);

    cableContinuityCombo_->setCurrentIndex(std::max(0, cableContinuityCombo_->findData(value.continuousSlidingCable)));
    cableAnalysisTypeCombo_->setCurrentIndex(std::max(0, cableAnalysisTypeCombo_->findData(value.cableAnalysisType == 0 ? 0 : 1)));
    setupEdit(cablePrestressEdit_, value.cablePrestress, QStringLiteral("kN"));

    auto setLine = [](LineMaterialEditors* editors,
                      double elasticModulus,
                      double area,
                      double density,
                      const QString& kind,
                      const QString& name,
                      const QJsonObject& parameters) {
        setupEdit(editors->elasticModulus, elasticModulus, QStringLiteral("GPa"));
        setupEdit(editors->area, area, QStringLiteral("mm2"));
        setupEdit(editors->density, density, QStringLiteral("kg/m3"));
        editors->sectionLibraryKind = kind.trimmed().toLower();
        editors->sectionName = name.trimmed();
        editors->sectionParameters = parameters;
        updateSectionLabel(editors->sectionLabel, editors->sectionLibraryKind, editors->sectionName);
    };
    setLine(&cableEditors_, value.cableElasticModulus, value.cableArea, value.cableDensity,
            value.cableSectionLibraryKind, value.cableSectionName, value.cableSectionParameters);
    setLine(&strutEditors_, value.strutElasticModulus, value.strutArea, value.strutDensity,
            value.strutSectionLibraryKind, value.strutSectionName, value.strutSectionParameters);

    auto setBeam = [](BeamMaterialEditors* editors,
                      double elasticModulus,
                      double area,
                      double inertiaY,
                      double inertiaZ,
                      double torsionConstant,
                      double density,
                      const QString& kind,
                      const QString& name,
                      const QJsonObject& parameters) {
        setupEdit(editors->elasticModulus, elasticModulus, QStringLiteral("GPa"));
        setupEdit(editors->area, area, QStringLiteral("mm2"));
        setupEdit(editors->inertiaY, inertiaY, QStringLiteral("mm4"));
        setupEdit(editors->inertiaZ, inertiaZ, QStringLiteral("mm4"));
        setupEdit(editors->torsionConstant, torsionConstant, QStringLiteral("mm4"));
        setupEdit(editors->density, density, QStringLiteral("kg/m3"));
        editors->sectionLibraryKind = kind.trimmed().toLower();
        editors->sectionName = name.trimmed();
        editors->sectionParameters = parameters;
        updateSectionLabel(editors->sectionLabel, editors->sectionLibraryKind, editors->sectionName);
    };
    setBeam(&chordEditors_, value.chordElasticModulus, value.chordArea, value.chordInertiaY,
            value.chordInertiaZ, value.chordTorsionConstant, value.chordDensity,
            value.chordSectionLibraryKind, value.chordSectionName, value.chordSectionParameters);
    setBeam(&webEditors_, value.webElasticModulus, value.webArea, value.webInertiaY,
            value.webInertiaZ, value.webTorsionConstant, value.webDensity,
            value.webSectionLibraryKind, value.webSectionName, value.webSectionParameters);

    updateControlState();
}

gt::templates::StringTrussTemplateOptions StringTrussTemplateDialog::options() const {
    gt::templates::StringTrussTemplateOptions value;
    value.name = nameEdit_ != nullptr && !nameEdit_->text().trimmed().isEmpty()
                     ? nameEdit_->text().trimmed()
                     : QStringLiteral("String Truss");
    value.sectionShape = sectionShapeCombo_ != nullptr
                             ? sectionShapeCombo_->currentData().toString()
                             : value.sectionShape;
    value.cableLayout = cableLayoutCombo_ != nullptr
                            ? cableLayoutCombo_->currentData().toString()
                            : value.cableLayout;
    value.span = siOr(spanEdit_, value.span);
    value.divisions = divisionsSpin_ != nullptr ? divisionsSpin_->value() : value.divisions;
    value.archRise = siOr(archRiseEdit_, value.archRise);
    value.trussDepth = siOr(trussDepthEdit_, value.trussDepth);
    value.endTrussDepth = siOr(endTrussDepthEdit_, value.endTrussDepth);
    value.trussWidth = siOr(trussWidthEdit_, value.trussWidth);
    value.cableSag = siOr(cableSagEdit_, value.cableSag);
    value.supportHeight = siOr(supportHeightEdit_, value.supportHeight);
    value.strutInterval = strutIntervalSpin_ != nullptr ? strutIntervalSpin_->value() : value.strutInterval;
    value.strutStyle = strutStyleCombo_ != nullptr ? strutStyleCombo_->currentData().toString() : value.strutStyle;
    value.vStrutSpanPanels = vStrutSpanPanelsSpin_ != nullptr ? vStrutSpanPanelsSpin_->value() : value.vStrutSpanPanels;
    value.includeFrames = includeFramesCheck_ == nullptr || includeFramesCheck_->isChecked();
    value.includeDiagonals = includeDiagonalsCheck_ == nullptr || includeDiagonalsCheck_->isChecked();

    value.trussCount = trussCountSpin_ != nullptr ? trussCountSpin_->value() : value.trussCount;
    value.trussSpacing = siOr(trussSpacingEdit_, value.trussSpacing);
    value.includeLongitudinalTies = includeLongitudinalTiesCheck_ == nullptr || includeLongitudinalTiesCheck_->isChecked();
    value.includeLowerTies = includeLowerTiesCheck_ == nullptr || includeLowerTiesCheck_->isChecked();
    value.roofBracingMode = roofBracingModeCombo_ != nullptr
                                ? roofBracingModeCombo_->currentData().toString()
                                : value.roofBracingMode;
    value.includeSupports = includeSupportsCheck_ == nullptr || includeSupportsCheck_->isChecked();
    value.supportMode = supportModeCombo_ != nullptr
                            ? supportModeCombo_->currentData().toString()
                            : value.supportMode;

    value.continuousSlidingCable = cableContinuityCombo_ != nullptr && cableContinuityCombo_->currentData().toBool();
    value.cableAnalysisType = cableAnalysisTypeCombo_ != nullptr ? cableAnalysisTypeCombo_->currentData().toInt() : 1;
    value.cablePrestress = siOr(cablePrestressEdit_, value.cablePrestress);
    value.cableElasticModulus = siOr(cableEditors_.elasticModulus, value.cableElasticModulus);
    value.cableArea = siOr(cableEditors_.area, value.cableArea);
    value.cableDensity = siOr(cableEditors_.density, value.cableDensity);
    value.cableSectionLibraryKind = cableEditors_.sectionLibraryKind;
    value.cableSectionName = cableEditors_.sectionName;
    value.cableSectionParameters = cableEditors_.sectionParameters;

    value.strutElasticModulus = siOr(strutEditors_.elasticModulus, value.strutElasticModulus);
    value.strutArea = siOr(strutEditors_.area, value.strutArea);
    value.strutDensity = siOr(strutEditors_.density, value.strutDensity);
    value.strutSectionLibraryKind = strutEditors_.sectionLibraryKind;
    value.strutSectionName = strutEditors_.sectionName;
    value.strutSectionParameters = strutEditors_.sectionParameters;

    value.chordElasticModulus = siOr(chordEditors_.elasticModulus, value.chordElasticModulus);
    value.chordArea = siOr(chordEditors_.area, value.chordArea);
    value.chordInertiaY = siOr(chordEditors_.inertiaY, value.chordInertiaY);
    value.chordInertiaZ = siOr(chordEditors_.inertiaZ, value.chordInertiaZ);
    value.chordTorsionConstant = siOr(chordEditors_.torsionConstant, value.chordTorsionConstant);
    value.chordDensity = siOr(chordEditors_.density, value.chordDensity);
    value.chordSectionLibraryKind = chordEditors_.sectionLibraryKind;
    value.chordSectionName = chordEditors_.sectionName;
    value.chordSectionParameters = chordEditors_.sectionParameters;

    value.webElasticModulus = siOr(webEditors_.elasticModulus, value.webElasticModulus);
    value.webArea = siOr(webEditors_.area, value.webArea);
    value.webInertiaY = siOr(webEditors_.inertiaY, value.webInertiaY);
    value.webInertiaZ = siOr(webEditors_.inertiaZ, value.webInertiaZ);
    value.webTorsionConstant = siOr(webEditors_.torsionConstant, value.webTorsionConstant);
    value.webDensity = siOr(webEditors_.density, value.webDensity);
    value.webSectionLibraryKind = webEditors_.sectionLibraryKind;
    value.webSectionName = webEditors_.sectionName;
    value.webSectionParameters = webEditors_.sectionParameters;

    return value;
}

void StringTrussTemplateDialog::updateControlState() {
    const QString shape = sectionShapeCombo_ != nullptr
                              ? sectionShapeCombo_->currentData().toString()
                              : QStringLiteral("inverted_triangle");
    const bool isInverted = (shape == QStringLiteral("inverted_triangle"));
    if (cableLayoutCombo_ != nullptr) {
        if (isInverted) {
            const QSignalBlocker blocker(cableLayoutCombo_);
            setComboData(cableLayoutCombo_, QStringLiteral("single"));
        }
        cableLayoutCombo_->setEnabled(!isInverted);
    }

    const bool multiTruss = trussCountSpin_ != nullptr && trussCountSpin_->value() > 1;
    for (QWidget* widget : std::initializer_list<QWidget*>{trussSpacingEdit_, includeLongitudinalTiesCheck_,
                                                           includeLowerTiesCheck_, roofBracingModeCombo_}) {
        if (widget != nullptr) {
            widget->setEnabled(multiTruss);
        }
    }

    if (supportModeCombo_ != nullptr) {
        supportModeCombo_->setEnabled(includeSupportsCheck_ == nullptr || includeSupportsCheck_->isChecked());
    }

    const bool isVShape = strutStyleCombo_ != nullptr
                          && strutStyleCombo_->currentData().toString() == QStringLiteral("v_shape");
    if (vStrutSpanPanelsSpin_ != nullptr) {
        vStrutSpanPanelsSpin_->setEnabled(isVShape);
    }

    const bool isSliding = cableContinuityCombo_ != nullptr && cableContinuityCombo_->currentData().toBool();
    if (cablePrestressLabel_ != nullptr) {
        cablePrestressLabel_->setText(isSliding ? QCoreApplication::translate("CGCS", "单索预拉力（整索统一）")
                                                : QCoreApplication::translate("CGCS", "单索水平预拉力"));
    }
}

void StringTrussTemplateDialog::schedulePreviewRefresh() {
    if (previewTimer_ != nullptr) {
        previewTimer_->start();
    }
}

void StringTrussTemplateDialog::chooseBeamSection(BeamMaterialEditors* editors) {
    if (editors == nullptr) {
        return;
    }
    SectionSelectionDialog::Result initial;
    initial.sectionLibraryKind = editors->sectionLibraryKind;
    initial.sectionName = editors->sectionName;
    initial.sectionParameters = editors->sectionParameters;
    initial.elasticModulus = siOr(editors->elasticModulus, initial.elasticModulus);
    initial.area = siOr(editors->area, initial.area);
    initial.inertiaY = siOr(editors->inertiaY, initial.inertiaY);
    initial.inertiaZ = siOr(editors->inertiaZ, initial.inertiaZ);
    initial.torsionConstant = siOr(editors->torsionConstant, initial.torsionConstant);
    initial.density = siOr(editors->density, initial.density);

    SectionSelectionDialog dialog(initial, this);
    if (dialog.exec() != QDialog::Accepted) {
        return;
    }
    const SectionSelectionDialog::Result selected = dialog.result();
    editors->sectionLibraryKind = selected.sectionLibraryKind.trimmed().toLower();
    editors->sectionName = selected.sectionName.trimmed();
    editors->sectionParameters = selected.sectionParameters;
    editors->elasticModulus->setSiValue(selected.elasticModulus, QStringLiteral("GPa"));
    editors->area->setSiValue(selected.area, QStringLiteral("mm2"));
    editors->inertiaY->setSiValue(selected.inertiaY, QStringLiteral("mm4"));
    editors->inertiaZ->setSiValue(selected.inertiaZ, QStringLiteral("mm4"));
    editors->torsionConstant->setSiValue(selected.torsionConstant, QStringLiteral("mm4"));
    editors->density->setSiValue(selected.density, QStringLiteral("kg/m3"));
    updateSectionLabel(editors->sectionLabel, editors->sectionLibraryKind, editors->sectionName);
    schedulePreviewRefresh();
}

void StringTrussTemplateDialog::chooseLineSection(LineMaterialEditors* editors) {
    if (editors == nullptr) {
        return;
    }
    SectionSelectionDialog::Result initial;
    initial.sectionLibraryKind = editors->sectionLibraryKind;
    initial.sectionName = editors->sectionName;
    initial.sectionParameters = editors->sectionParameters;
    initial.elasticModulus = siOr(editors->elasticModulus, initial.elasticModulus);
    initial.area = siOr(editors->area, initial.area);
    initial.density = siOr(editors->density, initial.density);

    SectionSelectionDialog dialog(initial, this);
    if (dialog.exec() != QDialog::Accepted) {
        return;
    }
    const SectionSelectionDialog::Result selected = dialog.result();
    editors->sectionLibraryKind = selected.sectionLibraryKind.trimmed().toLower();
    editors->sectionName = selected.sectionName.trimmed();
    editors->sectionParameters = selected.sectionParameters;
    editors->elasticModulus->setSiValue(selected.elasticModulus, QStringLiteral("GPa"));
    editors->area->setSiValue(selected.area, QStringLiteral("mm2"));
    editors->density->setSiValue(selected.density, QStringLiteral("kg/m3"));
    updateSectionLabel(editors->sectionLabel, editors->sectionLibraryKind, editors->sectionName);
    schedulePreviewRefresh();
}

void StringTrussTemplateDialog::updateSectionLabel(QLabel* label,
                                                   const QString& sectionLibraryKind,
                                                   const QString& sectionName) {
    if (label == nullptr) {
        return;
    }
    const QString kindLabel = gt::sections::sectionShapeLabel(sectionLibraryKind);
    if (kindLabel.isEmpty() && sectionName.trimmed().isEmpty()) {
        label->setText(QCoreApplication::translate("CGCS", "未选择截面（按下方参数）"));
        return;
    }
    label->setText(sectionName.trimmed().isEmpty()
                       ? kindLabel
                       : QStringLiteral("%1 · %2").arg(kindLabel.isEmpty() ? QCoreApplication::translate("CGCS", "截面") : kindLabel,
                                                       sectionName.trimmed()));
}

int StringTrussTemplateDialog::estimatedNodeCount() const {
    const int count = trussCountSpin_ != nullptr ? trussCountSpin_->value() : 1;
    const int divisions = divisionsSpin_ != nullptr ? divisionsSpin_->value() : 12;
    return count * (divisions + 1) * 5 + std::max(0, count - 1) * divisions;
}

void StringTrussTemplateDialog::refreshPreview() {
    if (previewViewport_ == nullptr || previewInfoLabel_ == nullptr) {
        return;
    }
    const int estimate = estimatedNodeCount();
    if (estimate > kPreviewNodeLimit) {
        previewModel_.reset();
        previewViewport_->setGuiModel(nullptr);
        previewInfoLabel_->setText(
            QCoreApplication::translate("CGCS", "当前规模约 %1 个节点，预览已暂停；创建时仍会按当前参数生成。").arg(estimate));
        return;
    }

    auto model = std::make_unique<gt::model::GuiModel>();
    gt::templates::StringTrussTemplateResult result;
    try {
        result = gt::templates::createStringTruss(*model, options());
    } catch (const std::exception& ex) {
        previewModel_.reset();
        previewViewport_->setGuiModel(nullptr);
        previewInfoLabel_->setText(QString::fromUtf8(ex.what()));
        return;
    }
    if (!result.ok) {
        previewModel_.reset();
        previewViewport_->setGuiModel(nullptr);
        previewInfoLabel_->setText(result.message);
        return;
    }

    previewModel_ = std::move(model);
    previewViewport_->setGuiModel(previewModel_.get());
    previewViewport_->fitView();

    const QJsonObject data = result.data;
    QString text = QCoreApplication::translate("CGCS", "%1 榀 | 节点 %2 | 桁架梁 %3（上弦 %4 / 下弦 %5 / 横隔 %6 / 腹杆 %7）| 支座 %8")
                       .arg(data.value(QStringLiteral("trussCount")).toInt())
                       .arg(data.value(QStringLiteral("nodeCount")).toInt())
                       .arg(data.value(QStringLiteral("beamElementCount")).toInt())
                       .arg(data.value(QStringLiteral("upperChordBeamCount")).toInt())
                       .arg(data.value(QStringLiteral("lowerChordBeamCount")).toInt())
                       .arg(data.value(QStringLiteral("frameBeamCount")).toInt())
                       .arg(data.value(QStringLiteral("webBeamCount")).toInt())
                       .arg(data.value(QStringLiteral("supportCount")).toInt());
    const bool isSliding = data.value(QStringLiteral("continuousSlidingCable")).toBool();
    const QString cableDesc = isSliding
                                  ? QCoreApplication::translate("CGCS", "%1 根滑动连续索 · %2 段")
                                        .arg(data.value(QStringLiteral("cableElementCount")).toInt())
                                        .arg(data.value(QStringLiteral("cableSegmentCount")).toInt())
                                  : QCoreApplication::translate("CGCS", "%1 段普通索")
                                        .arg(data.value(QStringLiteral("cableElementCount")).toInt());
    const QString strutDesc = data.value(QStringLiteral("strutStyle")).toString() == QStringLiteral("v_shape")
                                  ? QStringLiteral("V 形斜撑")
                                  : QStringLiteral("竖向撑杆");
    text += QCoreApplication::translate("CGCS", "\n下弦索 %1（最大初始拉力 %2 kN，%3）| %4 %5 根（%6 组）")
                .arg(cableDesc)
                .arg(data.value(QStringLiteral("maxCableSegmentForce")).toDouble() / 1000.0, 0, 'f', 1)
                .arg(data.value(QStringLiteral("cableAnalysisType")).toInt() == 1
                         ? QStringLiteral("type1 弹性原长")
                         : QStringLiteral("type0 初始力"))
                .arg(strutDesc)
                .arg(data.value(QStringLiteral("strutElementCount")).toInt())
                .arg(data.value(QStringLiteral("strutStationCount")).toInt());
    const int tieCount = data.value(QStringLiteral("longitudinalTieBeamCount")).toInt();
    const int bracingCount = data.value(QStringLiteral("roofBracingBeamCount")).toInt();
    if (tieCount > 0 || bracingCount > 0) {
        text += QCoreApplication::translate("CGCS", "\n纵向系杆 %1 | 屋面水平支撑 %2").arg(tieCount).arg(bracingCount);
    }
    previewInfoLabel_->setText(text);
}
