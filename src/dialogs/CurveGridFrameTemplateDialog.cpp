#include <QCoreApplication>
#include "dialogs/CurveGridFrameTemplateDialog.h"

#include "dialogs/SectionSelectionDialog.h"
#include "SceneViewportWidget.h"
#include "model/GuiModel.h"
#include "ui/UiScale.h"
#include "ui/UnitValueWidget.h"
#include "model/SectionGeometry.h"

#include <QAbstractItemView>
#include <QCheckBox>
#include <QComboBox>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QGroupBox>
#include <QHeaderView>
#include <QHBoxLayout>
#include <QJsonObject>
#include <QLabel>
#include <QLineEdit>
#include <QPushButton>
#include <QScrollArea>
#include <QSignalBlocker>
#include <QSizePolicy>
#include <QSpinBox>
#include <QSplitter>
#include <QTableWidget>
#include <QTableWidgetItem>
#include <QTimer>
#include <QVBoxLayout>

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>

namespace {

constexpr int kPreviewNodeLimit = 12000;
constexpr int kParameterPanelWidth = 350;
constexpr int kUnitEditWidth = 176;
constexpr int kLineEditWidth = 190;
constexpr int kSpinWidth = 86;
constexpr int kVectorSpinWidth = 62;

double tableDouble(const QTableWidget* table, int row, int column, double fallback = 0.0) {
    if (table == nullptr) {
        return fallback;
    }
    const QTableWidgetItem* item = table->item(row, column);
    if (item == nullptr) {
        return fallback;
    }
    bool ok = false;
    const double value = item->text().trimmed().toDouble(&ok);
    return ok && std::isfinite(value) ? value : fallback;
}

QTableWidgetItem* numericItem(double value) {
    auto* item = new QTableWidgetItem(QString::number(value, 'g', 8));
    item->setTextAlignment(Qt::AlignRight | Qt::AlignVCenter);
    return item;
}

std::vector<QVector3D> smoothCurvePoints(const std::vector<QVector3D>& controls) {
    if (controls.size() < 3) {
        return controls;
    }
    constexpr int kSamplesPerSegment = 10;
    std::vector<QVector3D> points;
    points.reserve((controls.size() - 1) * kSamplesPerSegment + 1);
    auto catmullRom = [](const QVector3D& p0,
                         const QVector3D& p1,
                         const QVector3D& p2,
                         const QVector3D& p3,
                         float t) {
        const float t2 = t * t;
        const float t3 = t2 * t;
        return (p1 * 2.0f
                + (p2 - p0) * t
                + (p0 * 2.0f - p1 * 5.0f + p2 * 4.0f - p3) * t2
                + (-p0 + p1 * 3.0f - p2 * 3.0f + p3) * t3) * 0.5f;
    };
    for (std::size_t i = 0; i + 1 < controls.size(); ++i) {
        const QVector3D& p0 = i > 0 ? controls[i - 1] : controls[i];
        const QVector3D& p1 = controls[i];
        const QVector3D& p2 = controls[i + 1];
        const QVector3D& p3 = i + 2 < controls.size() ? controls[i + 2] : controls[i + 1];
        for (int sample = 0; sample < kSamplesPerSegment; ++sample) {
            const float t = static_cast<float>(sample) / static_cast<float>(kSamplesPerSegment);
            const QVector3D point = catmullRom(p0, p1, p2, p3, t);
            if (points.empty() || (point - points.back()).length() > 1.0e-6f) {
                points.push_back(point);
            }
        }
    }
    points.push_back(controls.back());
    return points;
}

void setupLengthEdit(gt::ui::UnitValueWidget* edit, double value, const QString& unitId = QStringLiteral("m")) {
    if (edit == nullptr) {
        return;
    }
    edit->setMaximumWidth(gt::ui::dp(kUnitEditWidth));
    edit->setRange(0.0, 1.0e9);
    edit->setDecimals(6);
    edit->setSingleStep(0.1);
    edit->setSiValue(value, unitId);
}

void setupPhysicalEdit(gt::ui::UnitValueWidget* edit, double value, const QString& unitId) {
    if (edit == nullptr) {
        return;
    }
    edit->setMaximumWidth(gt::ui::dp(kUnitEditWidth));
    edit->setRange(0.0, 1.0e18);
    edit->setDecimals(6);
    edit->setSiValue(value, unitId);
}

QDoubleSpinBox* makeDirectionSpin(QWidget* parent, double value) {
    auto* spin = new QDoubleSpinBox(parent);
    spin->setRange(-1.0e6, 1.0e6);
    spin->setDecimals(4);
    spin->setSingleStep(0.1);
    spin->setValue(value);
    spin->setFixedWidth(gt::ui::dp(kVectorSpinWidth));
    return spin;
}

QWidget* makeVectorRow(QDoubleSpinBox*& xSpin,
                       QDoubleSpinBox*& ySpin,
                       QDoubleSpinBox*& zSpin,
                       const QVector3D& value,
                       QWidget* parent) {
    auto* row = new QWidget(parent);
    auto* layout = new QHBoxLayout(row);
    layout->setContentsMargins(0, 0, 0, 0);
    layout->setSpacing(gt::ui::dp(5));
    xSpin = makeDirectionSpin(row, value.x());
    ySpin = makeDirectionSpin(row, value.y());
    zSpin = makeDirectionSpin(row, value.z());
    layout->addWidget(xSpin);
    layout->addWidget(ySpin);
    layout->addWidget(zSpin);
    return row;
}

int findDataIndex(QComboBox* combo, const QString& value) {
    if (combo == nullptr) {
        return 0;
    }
    const int index = combo->findData(value.trimmed().toLower());
    return index >= 0 ? index : 0;
}

} // namespace

CurveGridFrameTemplateDialog::CurveGridFrameTemplateDialog(QWidget* parent)
    : QDialog(parent) {
    setWindowTitle(QCoreApplication::translate("CGCS", "曲面网架"));
    setModal(true);
    resize(gt::ui::dp(1180), gt::ui::dp(760));
    setMinimumSize(gt::ui::dps(960, 600));
    buildUi();
    setOptions(gt::templates::CurveGridFrameTemplateOptions());
    connectPreviewInputs();
    refreshPreview();
}

void CurveGridFrameTemplateDialog::buildUi() {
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
    scrollArea->setMinimumWidth(gt::ui::dp(kParameterPanelWidth));
    scrollArea->setMaximumWidth(gt::ui::dp(kParameterPanelWidth));
    auto* parameterPanel = new QWidget(scrollArea);
    auto* parameterLayout = new QVBoxLayout(parameterPanel);
    parameterLayout->setContentsMargins(0, 0, gt::ui::dp(4), 0);
    parameterLayout->setSpacing(gt::ui::dp(8));

    auto* basicGroup = new QGroupBox(QCoreApplication::translate("CGCS", "基础参数"), parameterPanel);
    auto* basicForm = new QFormLayout(basicGroup);
    basicForm->setHorizontalSpacing(gt::ui::dp(12));
    basicForm->setVerticalSpacing(gt::ui::dp(6));
    nameEdit_ = new QLineEdit(basicGroup);
    nameEdit_->setMaximumWidth(gt::ui::dp(kLineEditWidth));
    widthEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Length, basicGroup);
    widthDivisionsSpin_ = new QSpinBox(basicGroup);
    widthDivisionsSpin_->setRange(1, 300);
    widthDivisionsSpin_->setMaximumWidth(gt::ui::dp(kSpinWidth));
    curveDivisionsSpin_ = new QSpinBox(basicGroup);
    curveDivisionsSpin_->setRange(0, 500);
    curveDivisionsSpin_->setMaximumWidth(gt::ui::dp(kSpinWidth));
    curveDivisionsSpin_->setSpecialValueText(QStringLiteral("按控制点"));
    targetCurveGridLengthEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Length, basicGroup);
    depthEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Length, basicGroup);
    basicForm->addRow(QCoreApplication::translate("CGCS", "名称"), nameEdit_);
    basicForm->addRow(QCoreApplication::translate("CGCS", "网架宽度"), widthEdit_);
    basicForm->addRow(QCoreApplication::translate("CGCS", "宽度划分"), widthDivisionsSpin_);
    basicForm->addRow(QCoreApplication::translate("CGCS", "曲线划分"), curveDivisionsSpin_);
    basicForm->addRow(QCoreApplication::translate("CGCS", "目标网格长"), targetCurveGridLengthEdit_);
    basicForm->addRow(QCoreApplication::translate("CGCS", "层间高度"), depthEdit_);
    parameterLayout->addWidget(basicGroup);

    auto* curveGroup = new QGroupBox(QCoreApplication::translate("CGCS", "曲线控制点"), parameterPanel);
    auto* curveLayout = new QVBoxLayout(curveGroup);
    curveLayout->setContentsMargins(gt::ui::dp(9), gt::ui::dp(9), gt::ui::dp(9), gt::ui::dp(9));
    curveLayout->setSpacing(gt::ui::dp(6));
    fitModeCombo_ = new QComboBox(curveGroup);
    fitModeCombo_->setMaximumWidth(gt::ui::dp(kLineEditWidth));
    fitModeCombo_->addItem(QCoreApplication::translate("CGCS", "拟合曲线"), QStringLiteral("curve"));
    fitModeCombo_->addItem(QCoreApplication::translate("CGCS", "拟合直线"), QStringLiteral("line"));
    auto* fitModeRow = new QWidget(curveGroup);
    auto* fitModeLayout = new QHBoxLayout(fitModeRow);
    fitModeLayout->setContentsMargins(0, 0, 0, 0);
    fitModeLayout->setSpacing(gt::ui::dp(8));
    fitModeLayout->addWidget(new QLabel(QCoreApplication::translate("CGCS", "拟合方式"), fitModeRow), 0);
    fitModeLayout->addWidget(fitModeCombo_, 1);
    curveLayout->addWidget(fitModeRow, 0);
    curvePointTable_ = new QTableWidget(curveGroup);
    curvePointTable_->setColumnCount(3);
    curvePointTable_->setHorizontalHeaderLabels({QStringLiteral("X"), QStringLiteral("Y"), QStringLiteral("Z")});
    curvePointTable_->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
    curvePointTable_->verticalHeader()->setSectionResizeMode(QHeaderView::Fixed);
    curvePointTable_->verticalHeader()->setDefaultSectionSize(gt::ui::dp(24));
    curvePointTable_->setSelectionBehavior(QAbstractItemView::SelectRows);
    curvePointTable_->setSelectionMode(QAbstractItemView::ExtendedSelection);
    curvePointTable_->setMinimumHeight(gt::ui::dp(124));
    curveLayout->addWidget(curvePointTable_, 1);
    auto* pointButtonRow = new QWidget(curveGroup);
    auto* pointButtonLayout = new QHBoxLayout(pointButtonRow);
    pointButtonLayout->setContentsMargins(0, 0, 0, 0);
    pointButtonLayout->setSpacing(gt::ui::dp(4));
    addPointButton_ = new QPushButton(QCoreApplication::translate("CGCS", "添加点"), pointButtonRow);
    removePointButton_ = new QPushButton(QCoreApplication::translate("CGCS", "删除点"), pointButtonRow);
    straightButton_ = new QPushButton(QCoreApplication::translate("CGCS", "直线"), pointButtonRow);
    archButton_ = new QPushButton(QCoreApplication::translate("CGCS", "拱线"), pointButtonRow);
    pointButtonLayout->addWidget(addPointButton_);
    pointButtonLayout->addWidget(removePointButton_);
    pointButtonLayout->addStretch(1);
    pointButtonLayout->addWidget(straightButton_);
    pointButtonLayout->addWidget(archButton_);
    curveLayout->addWidget(pointButtonRow);
    parameterLayout->addWidget(curveGroup);

    auto* directionGroup = new QGroupBox(QCoreApplication::translate("CGCS", "方向设置"), parameterPanel);
    auto* directionForm = new QFormLayout(directionGroup);
    directionForm->setHorizontalSpacing(gt::ui::dp(12));
    directionForm->setVerticalSpacing(gt::ui::dp(6));
    directionForm->addRow(QCoreApplication::translate("CGCS", "宽度方向 XYZ"),
                          makeVectorRow(widthDirectionXSpin_,
                                        widthDirectionYSpin_,
                                        widthDirectionZSpin_,
                                        QVector3D(0.0f, 1.0f, 0.0f),
                                        directionGroup));
    directionForm->addRow(QCoreApplication::translate("CGCS", "层偏移方向 XYZ"),
                          makeVectorRow(layerOffsetXSpin_,
                                        layerOffsetYSpin_,
                                        layerOffsetZSpin_,
                                        QVector3D(0.0f, 0.0f, -1.0f),
                                        directionGroup));
    centerWidthCheck_ = new QCheckBox(QCoreApplication::translate("CGCS", "以曲线为宽度中心线"), directionGroup);
    directionForm->addRow(QString(), centerWidthCheck_);
    directionGroup->hide();

    auto* supportGroup = new QGroupBox(QCoreApplication::translate("CGCS", "支座"), parameterPanel);
    auto* supportForm = new QFormLayout(supportGroup);
    supportForm->setHorizontalSpacing(gt::ui::dp(12));
    supportForm->setVerticalSpacing(gt::ui::dp(6));
    includeSupportsCheck_ = new QCheckBox(QCoreApplication::translate("CGCS", "生成支座约束"), supportGroup);
    supportModeCombo_ = new QComboBox(supportGroup);
    supportModeCombo_->setMaximumWidth(gt::ui::dp(kLineEditWidth));
    supportModeCombo_->addItem(QCoreApplication::translate("CGCS", "曲线两端"), QStringLiteral("curve_ends"));
    supportModeCombo_->addItem(QCoreApplication::translate("CGCS", "角点"), QStringLiteral("corners"));
    supportModeCombo_->addItem(QCoreApplication::translate("CGCS", "边界"), QStringLiteral("edges"));
    supportModeCombo_->addItem(QCoreApplication::translate("CGCS", "宽度边界"), QStringLiteral("width_edges"));
    supportModeCombo_->addItem(QCoreApplication::translate("CGCS", "不生成"), QStringLiteral("none"));
    supportForm->addRow(QString(), includeSupportsCheck_);
    supportForm->addRow(QCoreApplication::translate("CGCS", "支座位置"), supportModeCombo_);
    parameterLayout->addWidget(supportGroup);

    auto* materialGroup = new QGroupBox(QCoreApplication::translate("CGCS", "材料与截面"), parameterPanel);
    auto* materialForm = new QFormLayout(materialGroup);
    materialForm->setHorizontalSpacing(gt::ui::dp(12));
    materialForm->setVerticalSpacing(gt::ui::dp(6));
    elasticModulusEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::ElasticModulus, materialGroup);
    areaEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Area, materialGroup);
    inertiaYEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Inertia, materialGroup);
    inertiaZEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Inertia, materialGroup);
    torsionEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Inertia, materialGroup);
    densityEdit_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Density, materialGroup);
    poissonRatioSpin_ = new QDoubleSpinBox(materialGroup);
    poissonRatioSpin_->setRange(-0.49, 0.49);
    poissonRatioSpin_->setDecimals(4);
    poissonRatioSpin_->setSingleStep(0.01);
    poissonRatioSpin_->setMaximumWidth(gt::ui::dp(kSpinWidth));
    auto* sectionRow = new QWidget(materialGroup);
    auto* sectionLayout = new QHBoxLayout(sectionRow);
    sectionLayout->setContentsMargins(0, 0, 0, 0);
    sectionLayout->setSpacing(gt::ui::dp(8));
    sectionButton_ = new QPushButton(QCoreApplication::translate("CGCS", "选择截面"), sectionRow);
    sectionLabel_ = new QLabel(QCoreApplication::translate("CGCS", "未选择截面"), sectionRow);
    sectionLabel_->setWordWrap(true);
    sectionLayout->addWidget(sectionButton_);
    sectionLayout->addWidget(sectionLabel_, 1);
    materialForm->addRow(QCoreApplication::translate("CGCS", "截面"), sectionRow);
    materialForm->addRow(QStringLiteral("E"), elasticModulusEdit_);
    materialForm->addRow(QStringLiteral("A"), areaEdit_);
    materialForm->addRow(QStringLiteral("Iy"), inertiaYEdit_);
    materialForm->addRow(QStringLiteral("Iz"), inertiaZEdit_);
    materialForm->addRow(QStringLiteral("J"), torsionEdit_);
    materialForm->addRow(QCoreApplication::translate("CGCS", "密度"), densityEdit_);
    materialForm->addRow(QCoreApplication::translate("CGCS", "泊松比"), poissonRatioSpin_);
    parameterLayout->addWidget(materialGroup);
    parameterLayout->addStretch(1);
    scrollArea->setWidget(parameterPanel);
    splitter->addWidget(scrollArea);

    auto* previewPanel = new QWidget(splitter);
    auto* previewLayout = new QVBoxLayout(previewPanel);
    previewLayout->setContentsMargins(gt::ui::dp(10), 0, 0, 0);
    previewLayout->setSpacing(gt::ui::dp(8));
    auto* previewTitle = new QLabel(QCoreApplication::translate("CGCS", "预览"), previewPanel);
    QFont previewTitleFont = previewTitle->font();
    previewTitleFont.setBold(true);
    previewTitle->setFont(previewTitleFont);
    previewLayout->addWidget(previewTitle, 0);
    previewViewport_ = new SceneViewportWidget(previewPanel);
    previewViewport_->setMinimumSize(gt::ui::dps(440, 380));
    previewViewport_->setInteractionMode(SceneViewportWidget::InteractionMode::Rotate);
    SceneViewportWidget::DisplayOptions displayOptions = previewViewport_->displayOptions();
    displayOptions.showGround = false;
    displayOptions.showGroundReactions = false;
    displayOptions.showLoads = false;
    displayOptions.showBrandOverlay = false;
    previewViewport_->setDisplayOptions(displayOptions);
    SceneViewportWidget::DisplayStyle displayStyle = previewViewport_->displayStyle();
    displayStyle.cableWidth = 2.0;
    displayStyle.rodWidth = 2.0;
    displayStyle.beamWidth = 2.0;
    previewViewport_->setDisplayStyle(displayStyle);
    previewLayout->addWidget(previewViewport_, 1);
    previewInfoLabel_ = new QLabel(previewPanel);
    previewInfoLabel_->setWordWrap(true);
    previewInfoLabel_->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Minimum);
    previewLayout->addWidget(previewInfoLabel_, 0);
    splitter->addWidget(previewPanel);
    splitter->setSizes({gt::ui::dp(kParameterPanelWidth), gt::ui::dp(820)});
    splitter->setStretchFactor(0, 0);
    splitter->setStretchFactor(1, 1);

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
    previewTimer_->setInterval(120);
    connect(previewTimer_, &QTimer::timeout, this, &CurveGridFrameTemplateDialog::refreshPreview);
}

void CurveGridFrameTemplateDialog::connectPreviewInputs() {
    connect(nameEdit_, &QLineEdit::textChanged, this, &CurveGridFrameTemplateDialog::schedulePreviewRefresh);
    connect(fitModeCombo_, qOverload<int>(&QComboBox::currentIndexChanged), this, &CurveGridFrameTemplateDialog::schedulePreviewRefresh);
    connect(curvePointTable_, &QTableWidget::itemChanged, this, &CurveGridFrameTemplateDialog::schedulePreviewRefresh);
    connect(addPointButton_, &QPushButton::clicked, this, [this] {
        const std::vector<QVector3D> points = curvePoints();
        const QVector3D point = points.empty()
                                    ? QVector3D(0.0f, 0.0f, 0.0f)
                                    : points.back() + QVector3D(2.0f, 0.0f, 0.0f);
        addCurvePoint(point);
        schedulePreviewRefresh();
    });
    connect(removePointButton_, &QPushButton::clicked, this, &CurveGridFrameTemplateDialog::removeSelectedCurvePoints);
    connect(straightButton_, &QPushButton::clicked, this, &CurveGridFrameTemplateDialog::resetStraightCurve);
    connect(archButton_, &QPushButton::clicked, this, &CurveGridFrameTemplateDialog::resetArchCurve);

    for (gt::ui::UnitValueWidget* edit : {widthEdit_,
                                          targetCurveGridLengthEdit_,
                                          depthEdit_,
                                          elasticModulusEdit_,
                                          areaEdit_,
                                          inertiaYEdit_,
                                          inertiaZEdit_,
                                          torsionEdit_,
                                          densityEdit_}) {
        connect(edit, &gt::ui::UnitValueWidget::valueChanged, this, &CurveGridFrameTemplateDialog::schedulePreviewRefresh);
    }
    for (QSpinBox* spin : {widthDivisionsSpin_, curveDivisionsSpin_}) {
        connect(spin, qOverload<int>(&QSpinBox::valueChanged), this, &CurveGridFrameTemplateDialog::schedulePreviewRefresh);
    }
    for (QDoubleSpinBox* spin : {widthDirectionXSpin_,
                                 widthDirectionYSpin_,
                                 widthDirectionZSpin_,
                                 layerOffsetXSpin_,
                                 layerOffsetYSpin_,
                                 layerOffsetZSpin_,
                                 poissonRatioSpin_}) {
        connect(spin, qOverload<double>(&QDoubleSpinBox::valueChanged), this, &CurveGridFrameTemplateDialog::schedulePreviewRefresh);
    }
    connect(centerWidthCheck_, &QCheckBox::toggled, this, &CurveGridFrameTemplateDialog::schedulePreviewRefresh);
    connect(includeSupportsCheck_, &QCheckBox::toggled, this, [this] {
        updateControlState();
        schedulePreviewRefresh();
    });
    connect(supportModeCombo_, qOverload<int>(&QComboBox::currentIndexChanged), this, &CurveGridFrameTemplateDialog::schedulePreviewRefresh);
    connect(sectionButton_, &QPushButton::clicked, this, &CurveGridFrameTemplateDialog::chooseSection);
}

void CurveGridFrameTemplateDialog::setOptions(const gt::templates::CurveGridFrameTemplateOptions& inputOptions) {
    gt::templates::CurveGridFrameTemplateOptions value = inputOptions;
    if (value.name.trimmed().isEmpty()) {
        value.name = QStringLiteral("Curve Grid Frame");
    }
    const QSignalBlocker nameBlocker(nameEdit_);
    const QSignalBlocker fitModeBlocker(fitModeCombo_);
    const QSignalBlocker tableBlocker(curvePointTable_);
    const QSignalBlocker widthDivisionsBlocker(widthDivisionsSpin_);
    const QSignalBlocker curveDivisionsBlocker(curveDivisionsSpin_);
    const QSignalBlocker centerWidthBlocker(centerWidthCheck_);
    const QSignalBlocker supportsBlocker(includeSupportsCheck_);
    const QSignalBlocker supportModeBlocker(supportModeCombo_);
    const QSignalBlocker poissonBlocker(poissonRatioSpin_);
    nameEdit_->setText(value.name);
    if (fitModeCombo_ != nullptr) {
        fitModeCombo_->setCurrentIndex(0);
    }
    curvePointTable_->setRowCount(0);
    if (value.curvePoints.empty()) {
        value.curvePoints = {QVector3D(-5.0f, 0.0f, 0.0f), QVector3D(5.0f, 0.0f, 0.0f)};
    }
    for (const QVector3D& point : value.curvePoints) {
        addCurvePoint(point);
    }
    setupLengthEdit(widthEdit_, value.width);
    widthDivisionsSpin_->setValue(std::clamp(value.widthDivisions, 1, 300));
    curveDivisionsSpin_->setValue(value.curveDivisions > 0
                                      ? std::clamp(value.curveDivisions, 1, 500)
                                      : 12);
    setupLengthEdit(targetCurveGridLengthEdit_, value.targetCurveGridLength);
    setupLengthEdit(depthEdit_, value.depth);
    widthDirectionXSpin_->setValue(value.widthDirection.x());
    widthDirectionYSpin_->setValue(value.widthDirection.y());
    widthDirectionZSpin_->setValue(value.widthDirection.z());
    layerOffsetXSpin_->setValue(value.layerOffsetDirection.x());
    layerOffsetYSpin_->setValue(value.layerOffsetDirection.y());
    layerOffsetZSpin_->setValue(value.layerOffsetDirection.z());
    centerWidthCheck_->setChecked(value.centerWidth);
    includeSupportsCheck_->setChecked(value.includeSupports);
    supportModeCombo_->setCurrentIndex(findDataIndex(supportModeCombo_, value.supportMode));
    setupPhysicalEdit(elasticModulusEdit_, value.elasticModulus, QStringLiteral("GPa"));
    setupPhysicalEdit(areaEdit_, value.area, QStringLiteral("mm2"));
    setupPhysicalEdit(inertiaYEdit_, value.inertiaY, QStringLiteral("mm4"));
    setupPhysicalEdit(inertiaZEdit_, value.inertiaZ, QStringLiteral("mm4"));
    setupPhysicalEdit(torsionEdit_, value.torsionConstant, QStringLiteral("mm4"));
    setupPhysicalEdit(densityEdit_, value.density, QStringLiteral("kg/m3"));
    poissonRatioSpin_->setValue(std::clamp(std::isfinite(value.poissonRatio) ? value.poissonRatio : 0.3,
                                           -0.49,
                                           0.49));
    sectionLibraryKind_ = value.sectionLibraryKind.trimmed().toLower();
    sectionName_ = value.sectionName.trimmed();
    sectionParameters_ = value.sectionParameters;
    updateSectionLabel();
    updateControlState();
}

gt::templates::CurveGridFrameTemplateOptions CurveGridFrameTemplateDialog::options() const {
    gt::templates::CurveGridFrameTemplateOptions value;
    value.name = nameEdit_ != nullptr ? nameEdit_->text().trimmed() : QString();
    if (value.name.isEmpty()) {
        value.name = QStringLiteral("Curve Grid Frame");
    }
    value.curvePoints = curvePoints();
    value.width = widthEdit_ != nullptr ? widthEdit_->siValue() : value.width;
    value.widthDivisions = widthDivisionsSpin_ != nullptr ? widthDivisionsSpin_->value() : value.widthDivisions;
    value.curveDivisions = curveDivisionsSpin_ != nullptr ? curveDivisionsSpin_->value() : value.curveDivisions;
    value.targetCurveGridLength = targetCurveGridLengthEdit_ != nullptr ? targetCurveGridLengthEdit_->siValue() : value.targetCurveGridLength;
    value.depth = depthEdit_ != nullptr ? depthEdit_->siValue() : value.depth;
    value.widthDirection = QVector3D(0.0f, 1.0f, 0.0f);
    value.layerOffsetDirection = QVector3D(0.0f, 0.0f, -1.0f);
    value.centerWidth = centerWidthCheck_ != nullptr ? centerWidthCheck_->isChecked() : value.centerWidth;
    value.includeSupports = includeSupportsCheck_ != nullptr ? includeSupportsCheck_->isChecked() : value.includeSupports;
    value.supportMode = supportModeCombo_ != nullptr ? supportModeCombo_->currentData().toString() : QStringLiteral("curve_ends");
    if (value.supportMode.isEmpty()) {
        value.supportMode = QStringLiteral("curve_ends");
    }
    value.elasticModulus = elasticModulusEdit_ != nullptr ? elasticModulusEdit_->siValue() : value.elasticModulus;
    value.area = areaEdit_ != nullptr ? areaEdit_->siValue() : value.area;
    value.inertiaY = inertiaYEdit_ != nullptr ? inertiaYEdit_->siValue() : value.inertiaY;
    value.inertiaZ = inertiaZEdit_ != nullptr ? inertiaZEdit_->siValue() : value.inertiaZ;
    value.torsionConstant = torsionEdit_ != nullptr ? torsionEdit_->siValue() : value.torsionConstant;
    value.density = densityEdit_ != nullptr ? densityEdit_->siValue() : value.density;
    value.poissonRatio = poissonRatioSpin_ != nullptr ? poissonRatioSpin_->value() : value.poissonRatio;
    value.sectionLibraryKind = sectionLibraryKind_;
    value.sectionName = sectionName_;
    value.sectionParameters = sectionParameters_;
    return value;
}

void CurveGridFrameTemplateDialog::updateControlState() {
    if (supportModeCombo_ != nullptr) {
        supportModeCombo_->setEnabled(includeSupportsCheck_ != nullptr && includeSupportsCheck_->isChecked());
    }
}

void CurveGridFrameTemplateDialog::schedulePreviewRefresh() {
    if (previewTimer_ != nullptr) {
        previewTimer_->start();
    }
}

void CurveGridFrameTemplateDialog::chooseSection() {
    SectionSelectionDialog::Result initial;
    initial.sectionLibraryKind = sectionLibraryKind_;
    initial.sectionName = sectionName_;
    initial.sectionParameters = sectionParameters_;
    initial.elasticModulus = elasticModulusEdit_ != nullptr ? elasticModulusEdit_->siValue() : initial.elasticModulus;
    initial.area = areaEdit_ != nullptr ? areaEdit_->siValue() : initial.area;
    initial.inertiaY = inertiaYEdit_ != nullptr ? inertiaYEdit_->siValue() : initial.inertiaY;
    initial.inertiaZ = inertiaZEdit_ != nullptr ? inertiaZEdit_->siValue() : initial.inertiaZ;
    initial.torsionConstant = torsionEdit_ != nullptr ? torsionEdit_->siValue() : initial.torsionConstant;
    initial.density = densityEdit_ != nullptr ? densityEdit_->siValue() : initial.density;
    initial.poissonRatio = poissonRatioSpin_ != nullptr ? poissonRatioSpin_->value() : initial.poissonRatio;

    SectionSelectionDialog dialog(initial, this);
    if (dialog.exec() != QDialog::Accepted) {
        return;
    }

    const SectionSelectionDialog::Result selected = dialog.result();
    sectionLibraryKind_ = selected.sectionLibraryKind.trimmed().toLower();
    sectionName_ = selected.sectionName.trimmed();
    sectionParameters_ = selected.sectionParameters;
    if (elasticModulusEdit_ != nullptr) {
        elasticModulusEdit_->setSiValue(selected.elasticModulus, QStringLiteral("GPa"));
    }
    if (areaEdit_ != nullptr) {
        areaEdit_->setSiValue(selected.area, QStringLiteral("mm2"));
    }
    if (inertiaYEdit_ != nullptr) {
        inertiaYEdit_->setSiValue(selected.inertiaY, QStringLiteral("mm4"));
    }
    if (inertiaZEdit_ != nullptr) {
        inertiaZEdit_->setSiValue(selected.inertiaZ, QStringLiteral("mm4"));
    }
    if (torsionEdit_ != nullptr) {
        torsionEdit_->setSiValue(selected.torsionConstant, QStringLiteral("mm4"));
    }
    if (densityEdit_ != nullptr) {
        densityEdit_->setSiValue(selected.density, QStringLiteral("kg/m3"));
    }
    if (poissonRatioSpin_ != nullptr) {
        poissonRatioSpin_->setValue(std::clamp(std::isfinite(selected.poissonRatio) ? selected.poissonRatio : 0.3,
                                               -0.49,
                                               0.49));
    }
    updateSectionLabel();
    schedulePreviewRefresh();
}

void CurveGridFrameTemplateDialog::updateSectionLabel() {
    if (sectionLabel_ == nullptr) {
        return;
    }
    const QString label = gt::sections::sectionShapeLabel(sectionLibraryKind_);
    if (label.isEmpty() && sectionName_.trimmed().isEmpty()) {
        sectionLabel_->setText(QCoreApplication::translate("CGCS", "未选择截面"));
        return;
    }
    sectionLabel_->setText(sectionName_.trimmed().isEmpty()
                               ? label
                               : QStringLiteral("%1 · %2").arg(label.isEmpty() ? QCoreApplication::translate("CGCS", "截面") : label,
                                                               sectionName_.trimmed()));
}

void CurveGridFrameTemplateDialog::addCurvePoint(const QVector3D& point) {
    if (curvePointTable_ == nullptr) {
        return;
    }
    const int row = curvePointTable_->rowCount();
    curvePointTable_->insertRow(row);
    curvePointTable_->setItem(row, 0, numericItem(point.x()));
    curvePointTable_->setItem(row, 1, numericItem(point.y()));
    curvePointTable_->setItem(row, 2, numericItem(point.z()));
}

void CurveGridFrameTemplateDialog::removeSelectedCurvePoints() {
    if (curvePointTable_ == nullptr) {
        return;
    }
    QList<int> rows;
    for (const QModelIndex& index : curvePointTable_->selectionModel()->selectedRows()) {
        rows.push_back(index.row());
    }
    std::sort(rows.begin(), rows.end(), std::greater<int>());
    const QSignalBlocker blocker(curvePointTable_);
    for (int row : rows) {
        if (curvePointTable_->rowCount() > 2) {
            curvePointTable_->removeRow(row);
        }
    }
    schedulePreviewRefresh();
}

void CurveGridFrameTemplateDialog::resetStraightCurve() {
    const QSignalBlocker blocker(curvePointTable_);
    curvePointTable_->setRowCount(0);
    addCurvePoint(QVector3D(-5.0f, 0.0f, 0.0f));
    addCurvePoint(QVector3D(5.0f, 0.0f, 1.5f));
    if (fitModeCombo_ != nullptr) {
        fitModeCombo_->setCurrentIndex(findDataIndex(fitModeCombo_, QStringLiteral("line")));
    }
    curveDivisionsSpin_->setValue(std::max(curveDivisionsSpin_->value(), 10));
    schedulePreviewRefresh();
}

void CurveGridFrameTemplateDialog::resetArchCurve() {
    const QSignalBlocker blocker(curvePointTable_);
    curvePointTable_->setRowCount(0);
    addCurvePoint(QVector3D(-6.0f, 0.0f, 0.0f));
    addCurvePoint(QVector3D(0.0f, 0.0f, 2.0f));
    addCurvePoint(QVector3D(6.0f, 0.0f, 0.0f));
    if (fitModeCombo_ != nullptr) {
        fitModeCombo_->setCurrentIndex(findDataIndex(fitModeCombo_, QStringLiteral("curve")));
    }
    curveDivisionsSpin_->setValue(std::max(curveDivisionsSpin_->value(), 16));
    schedulePreviewRefresh();
}

std::vector<QVector3D> CurveGridFrameTemplateDialog::curvePoints() const {
    std::vector<QVector3D> points;
    if (curvePointTable_ == nullptr) {
        return points;
    }
    points.reserve(static_cast<std::size_t>(curvePointTable_->rowCount()));
    for (int row = 0; row < curvePointTable_->rowCount(); ++row) {
        const double x = tableDouble(curvePointTable_, row, 0, std::numeric_limits<double>::quiet_NaN());
        const double y = tableDouble(curvePointTable_, row, 1, std::numeric_limits<double>::quiet_NaN());
        const double z = tableDouble(curvePointTable_, row, 2, std::numeric_limits<double>::quiet_NaN());
        if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
            continue;
        }
        const QVector3D point(static_cast<float>(x), static_cast<float>(y), static_cast<float>(z));
        if (points.empty() || (point - points.back()).length() > 1.0e-6f) {
            points.push_back(point);
        }
    }
    const QString fitMode = fitModeCombo_ != nullptr
                                ? fitModeCombo_->currentData().toString()
                                : QStringLiteral("curve");
    if (fitMode == QStringLiteral("line") && points.size() > 2) {
        return {points.front(), points.back()};
    }
    if (fitMode == QStringLiteral("curve") && points.size() > 2) {
        return smoothCurvePoints(points);
    }
    return points;
}

int CurveGridFrameTemplateDialog::estimatedNodeCount() const {
    const int curvePointCount = static_cast<int>(curvePoints().size());
    int curveDivisions = curveDivisionsSpin_ != nullptr ? curveDivisionsSpin_->value() : 0;
    if (curveDivisions <= 0) {
        curveDivisions = std::max(1, curvePointCount - 1);
    }
    const int nx = curveDivisions + 1;
    const int ny = (widthDivisionsSpin_ != nullptr ? widthDivisionsSpin_->value() : 1) + 1;
    return nx * ny + std::max(0, nx - 1) * std::max(0, ny - 1);
}

void CurveGridFrameTemplateDialog::refreshPreview() {
    if (previewViewport_ == nullptr || previewInfoLabel_ == nullptr) {
        return;
    }
    if (curvePoints().size() < 2) {
        previewModel_.reset();
        previewViewport_->setGuiModel(nullptr);
        previewInfoLabel_->setText(QCoreApplication::translate("CGCS", "至少需要两个有效曲线控制点。"));
        return;
    }

    const int estimate = estimatedNodeCount();
    if (estimate > kPreviewNodeLimit) {
        previewModel_.reset();
        previewViewport_->setGuiModel(nullptr);
        previewInfoLabel_->setText(QCoreApplication::translate("CGCS", "当前规模约 %1 个节点，预览已暂停；创建时仍会按当前参数生成。")
                                       .arg(estimate));
        return;
    }

    auto model = std::make_unique<gt::model::GuiModel>();
    const gt::templates::CurveGridFrameTemplateResult result =
        gt::templates::createCurveGridFrame(*model, options());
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
    previewInfoLabel_->setText(QCoreApplication::translate("CGCS", "节点 %1 | 梁单元 %2 | 腹杆 %3 | 支座 %4 | 曲线网格长 %5")
                                   .arg(data.value(QStringLiteral("nodeCount")).toInt())
                                   .arg(data.value(QStringLiteral("beamElementCount")).toInt())
                                   .arg(data.value(QStringLiteral("webMemberCount")).toInt())
                                   .arg(data.value(QStringLiteral("supportCount")).toInt())
                                   .arg(data.value(QStringLiteral("actualCurveGridLength")).toDouble(), 0, 'g', 4));
}
