#include "dialogs/ContactFaceDialog.h"
#include "dialogs/ModelContactDialog.h"
#include "dialogs/ContactPairPanel.h"
#include "dialogs/ViewportContactPicker.h"
#include <functional>
#include "analysis/ModelContactOptions.h"
#include "model/FaceSelection.h"
#include <QCoreApplication>
#include "dialogs/DrivenSimulationTaskDialog.h"
#include "analysis/DrivenContact.h"
#include <QJsonArray>
#include <QJsonObject>
#include <QTabWidget>

#include <QAbstractItemView>
#include <QApplication>
#include <QCheckBox>
#include <QComboBox>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QFrame>
#include <QGridLayout>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QLabel>
#include <QLineEdit>
#include <QListWidget>
#include <QListWidgetItem>
#include <QLocale>
#include <QMessageBox>
#include <QPushButton>
#include <QScreen>
#include <QSet>
#include <QSignalBlocker>
#include <QSpinBox>
#include <QStringList>
#include <QTableWidget>
#include <QTableWidgetItem>
#include <QVBoxLayout>

#include <algorithm>
#include <cmath>
#include <iterator>

#include "ui/ChineseLocalization.h"
#include "ui/UiHelpers.h"
#include "ui/UiScale.h"
#include "ui/UiLanguage.h"

namespace {

// 线驱动每行是一个驱动组，组内单元号在下方列表里列出。
enum DrivenElementColumn {
    ElementColumn = 0,
    MemberCountColumn,
    StartDeltaColumn,
    EndDeltaColumn,
    StartStepColumn,
    EndStepColumn,
    DrivenElementColumnCount
};

enum DrivenInflationColumn {
    InflationChamberColumn = 0,
    CurrentVolumeColumn,
    StartVolumeDeltaColumn,
    EndVolumeDeltaColumn,
    InflationStartStepColumn,
    InflationEndStepColumn,
    DrivenInflationColumnCount
};

enum DrivenJointColumn {
    JointColumn = 0,
    JointKindColumn,
    JointStartValueColumn,
    JointEndValueColumn,
    JointStartStepColumn,
    JointEndStepColumn,
    DrivenJointColumnCount
};

enum DrivenSupportColumn {
    SupportColumn = 0,
    SupportDispXColumn,
    SupportDispYColumn,
    SupportDispZColumn,
    SupportStartStepColumn,
    SupportEndStepColumn,
    DrivenSupportColumnCount
};

constexpr double kPaPerPa = 0.001;
constexpr double paPerKpa = 1000.0;
constexpr int kMaxDrivenStep = 1000;
constexpr int kMaxSupportStep = 10001;
// 线驱动组行的标记：组号存在 Qt::UserRole，防止把别的模式的表格行当成驱动组读回。
constexpr int kLineGroupRowRole = Qt::UserRole + 2;

QString drivenRangeKey(int elementId, int segmentIndex) {
    return QStringLiteral("%1:%2").arg(elementId).arg(std::max(0, segmentIndex));
}

QString drivenInflationKey(int loadId) {
    return QString::number(std::max(0, loadId));
}

QString membraneElementSetKey(std::vector<int> ids) {
    std::sort(ids.begin(), ids.end());
    ids.erase(std::unique(ids.begin(), ids.end()), ids.end());
    QStringList parts;
    parts.reserve(static_cast<qsizetype>(ids.size()));
    for (int id : ids) {
        if (id > 0) {
            parts.push_back(QString::number(id));
        }
    }
    return parts.join(QLatin1Char(','));
}

int inferredDrivenStepCount(const std::vector<gt::analysis::DrivenElementDriveRange>& ranges,
                            int fallback = 2) {
    int maxStep = 0;
    for (const gt::analysis::DrivenElementDriveRange& range : ranges) {
        maxStep = std::max(maxStep, range.startStep);
        maxStep = std::max(maxStep, range.endStep);
    }
    return std::max(2, maxStep > 0 ? maxStep : fallback);
}

QFrame* createSectionSeparator(QWidget* parent) {
    auto* line = new QFrame(parent);
    line->setFrameShape(QFrame::HLine);
    line->setFrameShadow(QFrame::Sunken);
    return line;
}

QWidget* createFrictionRow(QWidget* parent,
                           QCheckBox*& groundContactCheck,
                           QCheckBox*& frictionEnabledCheck,
                           QComboBox*& frictionModeCombo,
                           QDoubleSpinBox*& frictionMuSpin,
                           QLabel*& frictionMuLabel) {
    auto* row = new QWidget(parent);
    auto* layout = new QHBoxLayout(row);
    layout->setContentsMargins(0, 0, 0, 0);
    layout->setSpacing(6);

    groundContactCheck = new QCheckBox(QCoreApplication::translate("CGCS", "\u8003\u8651\u5730\u9762"), row);
    layout->addWidget(groundContactCheck);

    frictionEnabledCheck = new QCheckBox(QCoreApplication::translate("CGCS", "\u8003\u8651\u6469\u64e6"), row);
    layout->addWidget(frictionEnabledCheck);

    frictionModeCombo = new QComboBox(row);
    frictionModeCombo->addItem(QCoreApplication::translate("CGCS", "\u4e0d\u8003\u8651\u6469\u64e6"), QStringLiteral("disabled"));
    frictionModeCombo->addItem(QCoreApplication::translate("CGCS", "\u8003\u8651\u6469\u64e6"), QStringLiteral("enabled"));
    frictionModeCombo->setVisible(false);

    frictionMuLabel = new QLabel(QCoreApplication::translate("CGCS", "\u6469\u64e6\u7cfb\u6570 \u03bc"), row);
    layout->addWidget(frictionMuLabel);

    frictionMuSpin = new QDoubleSpinBox(row);
    frictionMuSpin->setRange(0.0, 10.0);
    frictionMuSpin->setDecimals(6);
    frictionMuSpin->setSingleStep(0.01);
    frictionMuSpin->setValue(0.15);
    frictionMuSpin->setButtonSymbols(QAbstractSpinBox::NoButtons);
    frictionMuSpin->setMaximumWidth(gt::ui::dp(78));
    layout->addWidget(frictionMuSpin);

    layout->addStretch(1);
    return row;
}

} // namespace

DrivenSimulationTaskDialog::DrivenSimulationTaskDialog(QWidget* parent)
    : QDialog(parent) {
    setWindowTitle(QCoreApplication::translate("CGCS", "\u9a71\u52a8\u6a21\u62df"));
    setModal(false);
    setWindowModality(Qt::NonModal);
    setSizeGripEnabled(false);

    auto* rootLayout = new QVBoxLayout(this);
    rootLayout->setContentsMargins(6, 6, 6, 6);
    rootLayout->setSpacing(3);

    auto* titleLabel = new QLabel(QCoreApplication::translate("CGCS", "\u9a71\u52a8\u6a21\u62df\u4efb\u52a1"), this);
    QFont titleFont = titleLabel->font();
    titleFont.setPointSizeF(13.0 * gt::ui::UiScale::instance().fontScale());
    titleFont.setBold(true);
    titleLabel->setFont(titleFont);
    rootLayout->addWidget(titleLabel);

    auto* modeGroup = new QFrame(this);
    auto* modeLayout = new QVBoxLayout(modeGroup);
    modeLayout->setContentsMargins(0, 0, 0, 0);
    modeLayout->setSpacing(2);

    auto* modeTitle = new QLabel(QCoreApplication::translate("CGCS", "分析模式"), modeGroup);
    modeTitle->hide();
    QFont sectionFont = font();
    sectionFont.setBold(true);

    auto* modeForm = new QFormLayout();
    modeForm->setHorizontalSpacing(18);
    modeForm->setVerticalSpacing(2);
    modeForm->setFieldGrowthPolicy(QFormLayout::FieldsStayAtSizeHint);
    modeForm->setLabelAlignment(Qt::AlignLeft | Qt::AlignVCenter);

    nameEdit_ = new QLineEdit(this);
    nameEdit_->setMinimumWidth(gt::ui::dp(160));
    modeForm->addRow(QCoreApplication::translate("CGCS", "\u4efb\u52a1\u540d\u79f0"), nameEdit_);

    driverModeCombo_ = new QComboBox(this);
    driverModeCombo_->addItem(QCoreApplication::translate("CGCS", "线驱动"), QStringLiteral("line"));
    driverModeCombo_->addItem(QCoreApplication::translate("CGCS", "空气驱动"), QStringLiteral("air"));
    driverModeCombo_->addItem(gt::ui::isEnglish() ? "Joint displacement" : "关节位移", "joint");
    driverModeCombo_->addItem(QCoreApplication::translate("CGCS", "位移加载"), QStringLiteral("support"));
    driverModeCombo_->setMinimumWidth(gt::ui::dp(120));

    auto* driverModeRow = new QWidget(this);
    auto* driverModeRowLayout = new QHBoxLayout(driverModeRow);
    driverModeRowLayout->setContentsMargins(0, 0, 0, 0);
    driverModeRowLayout->setSpacing(gt::ui::dp(10));
    driverModeRowLayout->addWidget(driverModeCombo_, 0, Qt::AlignLeft | Qt::AlignVCenter);
    airDriveModeWidget_ = new QWidget(driverModeRow);
    auto* airDriveModeLayout = new QHBoxLayout(airDriveModeWidget_);
    airDriveModeLayout->setContentsMargins(0, 0, 0, 0);
    airDriveModeLayout->setSpacing(gt::ui::dp(6));
    volumeDriveCheck_ = new QCheckBox(QCoreApplication::translate("CGCS", "气量"), airDriveModeWidget_);
    pressureDriveCheck_ = new QCheckBox(QCoreApplication::translate("CGCS", "压强"), airDriveModeWidget_);
    airDriveModeLayout->addWidget(volumeDriveCheck_);
    airDriveModeLayout->addWidget(pressureDriveCheck_);
    airDriveModeLayout->addStretch(1);
    driverModeRowLayout->addWidget(airDriveModeWidget_, 0, Qt::AlignLeft | Qt::AlignVCenter);
    returnToStartCheck_ = new QCheckBox(gt::ui::isEnglish() ? "Return" : "往返", driverModeRow);
    returnToStartCheck_->setObjectName("drivenReturnToStart");
    returnToStartCheck_->hide();
    returnToStartCheck_->setToolTip(gt::ui::isEnglish() ?
        "Repeat the displacement schedule in reverse. Step numbers refer to the outward leg." :
        "按原步序反向卸载。表内步数为单程，换向处分别保留加载和卸载两帧。");
    driverModeRowLayout->addWidget(returnToStartCheck_);
    driverModeRowLayout->addStretch(1);
    modeForm->addRow(QCoreApplication::translate("CGCS", "驱动类型"), driverModeRow);

    auto* frictionRow = createFrictionRow(this,
                                          groundContactCheck_,
                                          frictionEnabledCheck_,
                                          frictionModeCombo_,
                                          frictionMuSpin_,
                                          frictionMuLabel_);
    modeForm->addRow(QString(), frictionRow);

    modeLayout->addLayout(modeForm);
    const bool en = gt::ui::isEnglish();
    auto* timingHeader = new QHBoxLayout;
    dynamicCheck_ = new QCheckBox(en ? "Include inertia" : "考虑动力效应", modeGroup);
    dynamicCheck_->setObjectName("drivenDynamic");
    dynamicCheck_->setToolTip(en ? "Use the dynamic solver. Leave clear for quasi-static equilibrium."
                                 : "勾选后按时间积分求解，关闭时按原驱动步求准静态平衡。");
    timingHeader->addWidget(dynamicCheck_);
    smoothCheck_ = new QCheckBox(en ? "Smooth ends" : "起止平滑", modeGroup);
    smoothCheck_->setObjectName("drivenSmooth");
    smoothCheck_->setToolTip(en ? "Quintic ramp with zero end velocity and acceleration."
                                : "每个驱动区间采用五次曲线，起止速度和加速度为零。关闭后线性过渡。");
    smoothCheck_->setChecked(true);
    timingHeader->addWidget(smoothCheck_);
    timingHeader->addStretch(1);
    timeSummary_ = new QLabel(modeGroup);
    timeSummary_->setObjectName("drivenTimeSummary");
    timingHeader->addWidget(timeSummary_);
    modeLayout->addLayout(timingHeader);

    timeline_ = new QWidget(modeGroup);
    timeline_->setObjectName("drivenTimeline");
    auto* timing = new QGridLayout(timeline_);
    timing->setContentsMargins(0, 0, 0, 0);
    timing->setHorizontalSpacing(gt::ui::dp(6));
    timing->setVerticalSpacing(gt::ui::dp(2));
    auto timeField = [this](const char* name, double low, double high, double value) {
        auto* spin = new gt::ui::SmartDoubleSpinBox(timeline_);
        spin->setObjectName(name);
        spin->setDecimals(9);
        spin->setRange(low, high);
        spin->setValue(value);
        return spin;
    };
    durationSpin_ = timeField("drivenDuration", 1.e-9, 1.e6, 1.);
    durationSpin_->setToolTip(en ? "The first step is at 0 s. The last step is at the end of this leg."
                                 : "表中第 1 步对应 0 秒，最大结束步对应单程时长，中间各步等间距。");
    timeStepMsSpin_ = timeField("drivenTimeStepMs", 1.e-6, 1.e6, 1.);
    timeStepMsSpin_->setToolTip(en ? "Maximum step in milliseconds, adjusted to hit each leg end."
                                   : "积分步长上限，单位毫秒。必要时略微减小，使积分步落在换向点和终点。");
    outputEverySpin_ = new QSpinBox(timeline_);
    outputEverySpin_->setObjectName("drivenOutputEvery");
    outputEverySpin_->setRange(1, 1000000000);
    outputEverySpin_->setToolTip(en ? "Save a result every N integration steps." : "每 N 个积分步保存一帧。");
    massDampingSpin_ = timeField("drivenMassDamping", 0., 1.e9, 0.);
    massDampingSpin_->setToolTip(en ? "Mass-proportional damping, C = αM." : "质量比例阻尼，C = αM。");
    auto timingCell = [&](int row, int col, const QString& label, QAbstractSpinBox* spin) {
        spin->setButtonSymbols(QAbstractSpinBox::NoButtons);
        spin->setMinimumWidth(gt::ui::dp(64));
        spin->setSizePolicy(QSizePolicy::Ignored,QSizePolicy::Fixed);
        timing->addWidget(new QLabel(label, timeline_), row, col);
        timing->addWidget(spin, row, col+1);
        timing->setColumnStretch(col+1,1);
    };
    timingCell(0,0,en ? "Leg (s)" : "单程时长 (s)", durationSpin_);
    timingCell(0,2,en ? "Step (ms)" : "步长 (ms)", timeStepMsSpin_);
    autoContactTimeStepCheck_ = new QCheckBox(en ? "Auto subdivide" : "自动细分", timeline_);
    autoContactTimeStepCheck_->setObjectName("drivenAutoContactTimeStep");
    autoContactTimeStepCheck_->setChecked(true);
    autoContactTimeStepCheck_->setToolTip(en
        ? "Refine integration without changing output times. Unified contacts skip stiffness-based refinement. "
          "Use a sufficiently small step to resolve impacts."
        : "细分积分步，输出间隔不变。统一接触不按接触刚度预先细分。冲击过程仍需选用足够小的步长。");
    timing->addWidget(autoContactTimeStepCheck_, 0, 4, 1, 2);
    timingCell(1,0,en ? "Save every (steps)" : "输出间隔 (步)", outputEverySpin_);
    timingCell(1,2,en ? "Mass damping (1/s)" : "质量阻尼 (1/s)", massDampingSpin_);
    auto* contactMu = timeField("drivenContactFriction", 0., 10., 0.);
    contactMu->setSingleStep(.01);
    contactMu->setToolTip(en
        ? "Friction for ground and automatic rigid contacts. Explicit face coefficients take priority. Independent of cable slip."
        : "地面和自动刚体碰撞的摩擦系数。接触对已设置的摩擦系数优先，与索段摩擦无关。");
    timingCell(1,4,en ? "Contact μ" : "接触 μ",contactMu);
    modeLayout->addWidget(timeline_);
    connect(dynamicCheck_, &QCheckBox::toggled, this, &DrivenSimulationTaskDialog::updateDriveTimeline);
    connect(returnToStartCheck_, &QCheckBox::toggled, this, &DrivenSimulationTaskDialog::updateDriveTimeline);
    connect(durationSpin_, &QDoubleSpinBox::valueChanged, this, &DrivenSimulationTaskDialog::updateDriveTimeline);
    connect(timeStepMsSpin_, &QDoubleSpinBox::valueChanged, this, &DrivenSimulationTaskDialog::updateDriveTimeline);
    connect(autoContactTimeStepCheck_, &QCheckBox::toggled, this, &DrivenSimulationTaskDialog::updateDriveTimeline);
    updateDriveTimeline();
    rootLayout->addWidget(modeGroup);

    rootLayout->addWidget(createSectionSeparator(this));

    auto* driveGroup = new QFrame(this);
    auto* driveLayout = new QVBoxLayout(driveGroup);
    driveLayout->setContentsMargins(0, 0, 0, 0);
    driveLayout->setSpacing(2);

    auto* driveHeaderRow = new QWidget(driveGroup);
    auto* driveHeaderLayout = new QHBoxLayout(driveHeaderRow);
    driveHeaderLayout->setContentsMargins(0, 0, 0, 0);
    driveHeaderLayout->setSpacing(6);

    auto* driveTitle = new QLabel(QCoreApplication::translate("CGCS", "\u9a71\u52a8\u5bf9\u8c61"), driveHeaderRow);
    driveTitle->setFont(sectionFont);
    driveHeaderLayout->addWidget(driveTitle);
    driveHeaderLayout->addStretch(1);
    contactButton_ = new QPushButton(driveHeaderRow);
    contactButton_->setObjectName("drivenContactOptions");
    contactButton_->hide();
    driveHeaderLayout->addWidget(contactButton_);
    connect(contactButton_, &QPushButton::clicked, this, &DrivenSimulationTaskDialog::editContactOptions);

    addGroupButton_ = new QPushButton(QCoreApplication::translate("CGCS", "\u65b0\u5efa"), driveHeaderRow);
    addGroupButton_->setObjectName(QStringLiteral("drivenAddGroupButton"));
    addGroupButton_->setToolTip(QCoreApplication::translate("CGCS", "\u65b0\u5efa\u9a71\u52a8\u7ec4"));
    driveHeaderLayout->addWidget(addGroupButton_);

    pickButton_ = new QPushButton(QCoreApplication::translate("CGCS", "\u62fe\u53d6"), driveHeaderRow);
    pickButton_->setObjectName(QStringLiteral("drivenPickButton"));
    driveHeaderLayout->addWidget(pickButton_);

    removeButton_ = new QPushButton(QCoreApplication::translate("CGCS", "\u79fb\u9664"), driveHeaderRow);
    removeButton_->setObjectName(QStringLiteral("drivenRemoveButton"));
    driveHeaderLayout->addWidget(removeButton_);

    driveLayout->addWidget(driveHeaderRow);

    auto* elementRow = new QWidget(driveGroup);
    auto* elementLayout = new QVBoxLayout(elementRow);
    elementLayout->setContentsMargins(0, 0, 0, 0);
    elementLayout->setSpacing(2);

    elementTable_ = new QTableWidget(elementRow);
    elementTable_->setObjectName(QStringLiteral("drivenElementTable"));
    elementTable_->setSelectionBehavior(QAbstractItemView::SelectRows);
    elementTable_->setSelectionMode(QAbstractItemView::ExtendedSelection);
    elementTable_->setEditTriggers(QAbstractItemView::NoEditTriggers);
    elementTable_->verticalHeader()->setVisible(false);
    elementTable_->setMinimumHeight(gt::ui::dp(170));
    elementTable_->setMaximumHeight(gt::ui::dp(220));
    elementTable_->setMinimumWidth(gt::ui::dp(320));
    elementLayout->addWidget(elementTable_, 1);
    driveLayout->addWidget(elementRow);

    memberSection_ = new QWidget(driveGroup);
    auto* memberLayout = new QVBoxLayout(memberSection_);
    memberLayout->setContentsMargins(0, gt::ui::dp(2), 0, 0);
    memberLayout->setSpacing(2);
    auto* memberHeaderRow = new QWidget(memberSection_);
    auto* memberHeaderLayout = new QHBoxLayout(memberHeaderRow);
    memberHeaderLayout->setContentsMargins(0, 0, 0, 0);
    memberHeaderLayout->setSpacing(6);
    memberTitleLabel_ = new QLabel(QCoreApplication::translate("CGCS", "单元"), memberHeaderRow);
    memberTitleLabel_->setFont(sectionFont);
    memberHeaderLayout->addWidget(memberTitleLabel_);
    memberHeaderLayout->addStretch(1);
    memberPickButton_ = new QPushButton(QCoreApplication::translate("CGCS", "拾取"), memberHeaderRow);
    memberPickButton_->setObjectName(QStringLiteral("drivenMemberPickButton"));
    memberPickButton_->setToolTip(QCoreApplication::translate("CGCS", "在视口中点选或框选单元，加入当前驱动组"));
    memberHeaderLayout->addWidget(memberPickButton_);
    memberRemoveButton_ = new QPushButton(QCoreApplication::translate("CGCS", "移除"), memberHeaderRow);
    memberRemoveButton_->setObjectName(QStringLiteral("drivenMemberRemoveButton"));
    memberHeaderLayout->addWidget(memberRemoveButton_);
    memberLayout->addWidget(memberHeaderRow);

    // 当前组的单元只列单元号，横向排开自动换行；可多选后移除。
    memberList_ = new QListWidget(memberSection_);
    memberList_->setObjectName(QStringLiteral("drivenMemberList"));
    memberList_->setFlow(QListView::LeftToRight);
    memberList_->setWrapping(true);
    memberList_->setResizeMode(QListView::Adjust);
    memberList_->setSpacing(gt::ui::dp(4));
    memberList_->setSelectionMode(QAbstractItemView::ExtendedSelection);
    memberList_->setEditTriggers(QAbstractItemView::NoEditTriggers);
    memberList_->setMinimumHeight(gt::ui::dp(72));
    memberList_->setMinimumWidth(gt::ui::dp(320));
    memberLayout->addWidget(memberList_, 1);
    driveLayout->addWidget(memberSection_, 1);
    driveLayout->addStretch(0);

    elementHintLabel_ = new QLabel(this);
    elementHintLabel_->setWordWrap(true);
    elementHintLabel_->setStyleSheet(QStringLiteral("color:#8a97a4;"));
    elementHintLabel_->setVisible(false);
    driveLayout->addWidget(elementHintLabel_);

    maxIterationsSpin_ = new QSpinBox(this);
    maxIterationsSpin_->setRange(1, 1000000);
    maxIterationsSpin_->setValue(gt::analysis::defaultDrivenSimulationOptions().maxIterations);
    maxIterationsSpin_->setButtonSymbols(QAbstractSpinBox::NoButtons);
    maxIterationsSpin_->setMaximumWidth(gt::ui::dp(100));
    modeForm->addRow(QCoreApplication::translate("CGCS", "\u6700\u5927\u8fed\u4ee3\u6b21\u6570"), maxIterationsSpin_);

    loadGroupList_ = new QListWidget(this);
    loadGroupList_->setSelectionMode(QAbstractItemView::NoSelection);
    loadGroupList_->setMinimumHeight(gt::ui::dp(72));
    loadGroupList_->setMaximumHeight(gt::ui::dp(92));
    loadGroupList_->setMinimumWidth(gt::ui::dp(320));
    modeForm->addRow(QCoreApplication::translate("CGCS", "\u8377\u8f7d\u7ec4"), loadGroupList_);

    useCasadiCheck_ = new QCheckBox(QStringLiteral("Use CasADi AD"), this);
    useCasadiCheck_->setChecked(true);
    useCasadiCheck_->setVisible(false);

    rootLayout->addWidget(driveGroup, 1);

    auto* buttonBox = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, this);
    connect(buttonBox, &QDialogButtonBox::accepted, this, &DrivenSimulationTaskDialog::tryAccept);
    connect(buttonBox, &QDialogButtonBox::rejected, this, &QDialog::reject);
    rootLayout->addWidget(buttonBox);

    connect(elementTable_,
            &QTableWidget::itemSelectionChanged,
            this,
            &DrivenSimulationTaskDialog::handleElementTableSelectionChanged);
    connect(memberList_,
            &QListWidget::itemSelectionChanged,
            this,
            &DrivenSimulationTaskDialog::syncElementHint);
    // 输入框会吃掉表格点击。聚焦到其他驱动组或关节行时，让拾取目标和预览跟随切换。
    connect(qApp,
            &QApplication::focusChanged,
            this,
            [this](QWidget*, QWidget* now) {
                if (elementTable_ == nullptr
                    || (drivenOptions_.driverMode != QStringLiteral("line")
                        && drivenOptions_.driverMode != QStringLiteral("joint"))) {
                    return;
                }
                for (QWidget* widget = now; widget != nullptr; widget = widget->parentWidget()) {
                    if (widget->parentWidget() != elementTable_->viewport()) {
                        continue;
                    }
                    const QModelIndex index = elementTable_->indexAt(widget->geometry().center());
                    if (index.isValid()
                        && (index.row() != elementTable_->currentRow()
                            || !elementTable_->selectionModel()->isRowSelected(index.row(), QModelIndex()))) {
                        elementTable_->selectRow(index.row());
                    }
                    return;
                }
            });
    connect(elementTable_,
            &QTableWidget::cellClicked,
            this,
            [this](int row, int) {
                if (elementTable_ == nullptr || row < 0 || row >= elementTable_->rowCount()) {
                    return;
                }
                syncElementHint();
            });
    connect(driverModeCombo_,
            &QComboBox::currentIndexChanged,
            this,
            [this]() {
                captureCurrentTableState(drivenOptions_.airDriveMode);
                if (driverModeCombo_ != nullptr) {
                    drivenOptions_.driverMode = driverModeCombo_->currentData().toString();
                }
                syncDriverModeUi();
            });
    connect(volumeDriveCheck_,
            &QCheckBox::toggled,
            this,
            [this](bool checked) {
                if (!checked) {
                    if (pressureDriveCheck_ != nullptr && !pressureDriveCheck_->isChecked()) {
                        volumeDriveCheck_->setChecked(true);
                    }
                    return;
                }
                if (pressureDriveCheck_ != nullptr) {
                    QSignalBlocker blocker(pressureDriveCheck_);
                    pressureDriveCheck_->setChecked(false);
                }
                captureCurrentTableState(QStringLiteral("pressure"));
                drivenOptions_.airDriveMode = QStringLiteral("volume_delta");
                syncDriverModeUi();
            });
    connect(pressureDriveCheck_,
            &QCheckBox::toggled,
            this,
            [this](bool checked) {
                if (!checked) {
                    if (volumeDriveCheck_ != nullptr && !volumeDriveCheck_->isChecked()) {
                        pressureDriveCheck_->setChecked(true);
                    }
                    return;
                }
                if (volumeDriveCheck_ != nullptr) {
                    QSignalBlocker blocker(volumeDriveCheck_);
                    volumeDriveCheck_->setChecked(false);
                }
                captureCurrentTableState(QStringLiteral("volume_delta"));
                drivenOptions_.airDriveMode = QStringLiteral("pressure");
                syncDriverModeUi();
            });
    connect(pickButton_, &QPushButton::clicked, this, &DrivenSimulationTaskDialog::pickDrivenElementRequested);
    connect(removeButton_, &QPushButton::clicked, this, &DrivenSimulationTaskDialog::removeSelectedElements);
    connect(addGroupButton_, &QPushButton::clicked, this, &DrivenSimulationTaskDialog::addLineGroup);
    connect(memberPickButton_,
            &QPushButton::clicked,
            this,
            &DrivenSimulationTaskDialog::pickDrivenElementRequested);
    connect(memberRemoveButton_, &QPushButton::clicked, this, &DrivenSimulationTaskDialog::removeSelectedMembers);
    connect(frictionEnabledCheck_,
            &QCheckBox::toggled,
            this,
            [this](bool enabled) {
                if (frictionMuSpin_ != nullptr) {
                    frictionMuSpin_->setEnabled(enabled);
                    frictionMuSpin_->setVisible(enabled);
                }
                if (frictionMuLabel_ != nullptr) {
                    frictionMuLabel_->setEnabled(enabled);
                    frictionMuLabel_->setVisible(enabled);
                }
            });

    gt::ui::UiScale::instance().applyToWidgetTree(this);
    gt::ui::localizeWidgetTree(this);
    const QSize initialSize = gt::ui::UiScale::instance().size(390, 530);
    const QSize minimumSize = gt::ui::UiScale::instance().size(370, 480);
    resize(sizeHint().expandedTo(initialSize));
    setMinimumSize(minimumSize);
    gt::ui::placeDialogTopRight(this, parentWidget());
}

void DrivenSimulationTaskDialog::offerJointDriveWindow() {
    auto* buttons = findChild<QDialogButtonBox*>();
    auto* launch = buttons->addButton(gt::ui::isEnglish() ? "Joint drives…" : "关节驱动…",
                                      QDialogButtonBox::ActionRole);
    launch->setObjectName("openJointDrives");
    connect(launch, &QPushButton::clicked, this, [this] { done(OpenJointDrives); });
}

void DrivenSimulationTaskDialog::setTask(const gt::analysis::AnalysisTask& task) {
    taskId_ = task.id;
    taskName_ = task.name;
    runtimeStatus_ = task.runtimeStatus;
    runtimeMessage_ = task.runtimeMessage;
    hasResult_ = task.hasResult;

    drivenOptions_ = gt::analysis::defaultDrivenSimulationOptions();
    const QString taskDriverMode = task.drivenOptions.driverMode.trimmed().toLower();
    drivenOptions_.driverMode = taskDriverMode == QStringLiteral("air")
                                    ? QStringLiteral("air")
                                    : (taskDriverMode == QStringLiteral("joint")
                                           ? QStringLiteral("joint")
                                           : (taskDriverMode == QStringLiteral("support")
                                                  ? QStringLiteral("support")
                                                  : QStringLiteral("line")));
    drivenOptions_.airDriveMode = task.drivenOptions.airDriveMode.trimmed().toLower() == QStringLiteral("pressure")
                                      ? QStringLiteral("pressure")
                                      : QStringLiteral("volume_delta");
    drivenOptions_.baseTaskSourceKey = task.drivenOptions.baseTaskSourceKey;
    drivenOptions_.baseTaskId = task.drivenOptions.baseTaskId;
    drivenOptions_.baseTaskName = task.drivenOptions.baseTaskName;
    drivenOptions_.targetElementId = task.drivenOptions.targetElementId;
    drivenOptions_.targetElementIds = task.drivenOptions.targetElementIds;
    drivenOptions_.drivenElementRanges = task.drivenOptions.drivenElementRanges;
    drivenOptions_.drivenInflationRanges = task.drivenOptions.drivenInflationRanges;
    drivenOptions_.drivenJointRanges = task.drivenOptions.drivenJointRanges;
    drivenOptions_.drivenSupportRanges = task.drivenOptions.drivenSupportRanges;
    drivenOptions_.returnToStart = task.drivenOptions.returnToStart;
    drivenOptions_.contactOptions = task.drivenOptions.contactOptions;
    drivenOptions_.dynamicDrive = task.drivenOptions.dynamicDrive;
    const auto& timing = drivenOptions_.dynamicDrive;
    durationSpin_->setValue(timing.value("duration").toDouble(1.));
    timeStepMsSpin_->setValue(1000. * timing.value("timeStep").toDouble(.001));
    autoContactTimeStepCheck_->setChecked(timing.value("autoContactTimeStep").toBool(true));
    outputEverySpin_->setValue(timing.value("outputEveryNSteps").toInt(1));
    massDampingSpin_->setValue(timing.value("massDamping").toDouble(0.));
    timeline_->findChild<QDoubleSpinBox*>("drivenContactFriction")->setValue(timing.value("frictionMu").toDouble());
    smoothCheck_->setChecked(timing.value("smooth").toBool(true));
    dynamicCheck_->setChecked(timing.value("enabled").toBool());
    returnToStartCheck_->setChecked(drivenOptions_.returnToStart);
    if (drivenOptions_.driverMode == QStringLiteral("line")
        && drivenOptions_.targetElementIds.empty()
        && drivenOptions_.targetElementId > 0) {
        drivenOptions_.targetElementIds.push_back(drivenOptions_.targetElementId);
    }
    if (drivenOptions_.driverMode == QStringLiteral("line") && drivenOptions_.drivenElementRanges.empty()) {
        for (int elementId : drivenOptions_.targetElementIds) {
            gt::analysis::DrivenElementDriveRange range;
            range.elementId = elementId;
            drivenOptions_.drivenElementRanges.push_back(range);
        }
    }
    if (drivenOptions_.driverMode == QStringLiteral("line") && !drivenOptions_.targetElementIds.empty()) {
        drivenOptions_.targetElementId = drivenOptions_.targetElementIds.front();
    }
    drivenOptions_.startLength = task.drivenOptions.startLength;
    drivenOptions_.endLength = task.drivenOptions.endLength;
    drivenOptions_.stepCount = std::clamp(task.drivenOptions.stepCount, 2,
                                          taskDriverMode == "support" ? kMaxSupportStep : kMaxDrivenStep);
    rebuildLineGroupsFromRanges();
    drivenOptions_.solverAlgorithm =
        gt::analysis::normalizedFormFindingAlgorithm(task.drivenOptions.solverAlgorithm);
    drivenOptions_.autoResidualTolerance = task.drivenOptions.autoResidualTolerance;
    drivenOptions_.residualTolerance =
        task.drivenOptions.residualTolerance > 0.0
            ? task.drivenOptions.residualTolerance
            : drivenOptions_.residualTolerance;
    drivenOptions_.stepTolerance =
        task.drivenOptions.stepTolerance > 0.0
            ? task.drivenOptions.stepTolerance
            : drivenOptions_.stepTolerance;
    drivenOptions_.maxIterations =
        task.drivenOptions.maxIterations > 0
            ? task.drivenOptions.maxIterations
            : drivenOptions_.maxIterations;
    drivenOptions_.initialLambda = task.drivenOptions.initialLambda;
    drivenOptions_.lambdaFactor = task.drivenOptions.lambdaFactor;
    drivenOptions_.maxLambda = task.drivenOptions.maxLambda;
    drivenOptions_.minLambda = gt::analysis::normalizedLmMinLambda(task.drivenOptions.minLambda);
    drivenOptions_.finiteDifferenceStep = task.drivenOptions.finiteDifferenceStep;
    drivenOptions_.useCasadi = true;
    drivenOptions_.activeLoadGroupIds = task.drivenOptions.activeLoadGroupIds;
    drivenOptions_.considerSelfWeight = false;
    drivenOptions_.considerGroundContact = task.drivenOptions.considerGroundContact;
    drivenOptions_.frictionMode = gt::analysis::normalizedStaticFrictionMode(task.drivenOptions.frictionMode);
    drivenOptions_.globalFrictionMu =
        task.drivenOptions.globalFrictionMu > 0.0 ? task.drivenOptions.globalFrictionMu : 0.15;
    drivenOptions_.statusCallback = {};
    drivenOptions_.iterationCallback = {};

    responseCurveConfig_ = gt::analysis::defaultDrivenResponseCurveConfig();
    responseCurveConfig_.responseType = QStringLiteral("element_force");
    responseCurveConfig_.component = QStringLiteral("force");
    responseCurveConfig_.targetId = std::max(0, drivenOptions_.targetElementId);

    if (nameEdit_ != nullptr) {
        nameEdit_->setText(task.name);
    }
    if (driverModeCombo_ != nullptr) {
        QSignalBlocker blocker(driverModeCombo_);
        const int modeIndex = driverModeCombo_->findData(drivenOptions_.driverMode);
        driverModeCombo_->setCurrentIndex(modeIndex >= 0 ? modeIndex : 0);
    }
    if (volumeDriveCheck_ != nullptr && pressureDriveCheck_ != nullptr) {
        QSignalBlocker volumeBlocker(volumeDriveCheck_);
        QSignalBlocker pressureBlocker(pressureDriveCheck_);
        const bool pressureMode = drivenOptions_.airDriveMode == QStringLiteral("pressure");
        volumeDriveCheck_->setChecked(!pressureMode);
        pressureDriveCheck_->setChecked(pressureMode);
    }
    if (maxIterationsSpin_ != nullptr) {
        maxIterationsSpin_->setValue(std::max(1, drivenOptions_.maxIterations));
    }
    if (groundContactCheck_ != nullptr) {
        groundContactCheck_->setChecked(drivenOptions_.considerGroundContact);
    }
    if (frictionEnabledCheck_ != nullptr) {
        frictionEnabledCheck_->setChecked(drivenOptions_.frictionMode == QStringLiteral("enabled"));
    }
    if (frictionModeCombo_ != nullptr) {
        const int frictionIndex = frictionModeCombo_->findData(drivenOptions_.frictionMode);
        frictionModeCombo_->setCurrentIndex(frictionIndex >= 0 ? frictionIndex : 0);
    }
    if (frictionMuSpin_ != nullptr) {
        frictionMuSpin_->setValue(drivenOptions_.globalFrictionMu > 0.0 ? drivenOptions_.globalFrictionMu : 0.15);
    }
    syncDriverModeUi();
    rebuildLoadGroupList();
    if (frictionEnabledCheck_ != nullptr) {
        emit frictionEnabledCheck_->toggled(frictionEnabledCheck_->isChecked());
    }
    syncElementHint();
}

void DrivenSimulationTaskDialog::setBaseTaskOptions(const QVector<BaseTaskOption>& options) {
    baseTaskOptions_ = options;
}

void DrivenSimulationTaskDialog::setElementOptions(const QVector<ElementOption>& options) {
    captureCurrentTableState(drivenOptions_.airDriveMode);
    elementOptions_ = options;
    rebuildElementTable();
}

int inferredJointDrivenStepCount(const std::vector<gt::analysis::DrivenJointDriveRange>& ranges,
                                 int fallback = 2) {
    int maxStep = 0;
    for (const gt::analysis::DrivenJointDriveRange& range : ranges) {
        maxStep = std::max(maxStep, range.startStep);
        maxStep = std::max(maxStep, range.endStep);
    }
    return std::max(2, maxStep > 0 ? maxStep : fallback);
}

int inferredSupportDrivenStepCount(const std::vector<gt::analysis::DrivenSupportDriveRange>& ranges,
                                   int fallback = 2) {
    int maxStep = 0;
    for (const gt::analysis::DrivenSupportDriveRange& range : ranges) {
        maxStep = std::max(maxStep, range.startStep);
        maxStep = std::max(maxStep, range.endStep);
    }
    return std::max(2, maxStep > 0 ? maxStep : fallback);
}

void DrivenSimulationTaskDialog::setInflationLoadOptions(const QVector<InflationLoadOption>& options) {
    captureCurrentTableState(drivenOptions_.airDriveMode);
    inflationLoadOptions_ = options;
    if (drivenOptions_.driverMode == QStringLiteral("air")) {
        reconcileDrivenInflationRangesForAirMode();
    }
    rebuildElementTable();
}

void DrivenSimulationTaskDialog::setJointOptions(const QVector<JointOption>& options) {
    captureCurrentTableState(drivenOptions_.airDriveMode);
    jointOptions_ = options;
    rebuildElementTable();
}

void DrivenSimulationTaskDialog::setSupportOptions(const QVector<SupportOption>& options) {
    captureCurrentTableState(drivenOptions_.airDriveMode);
    supportOptions_ = options;
    rebuildElementTable();
}

void DrivenSimulationTaskDialog::setLoadGroupOptions(const std::vector<LoadGroupOption>& groups) {
    loadGroups_ = groups;
    rebuildLoadGroupList();
}

void DrivenSimulationTaskDialog::addElementOption(const ElementOption& option) {
    if (option.id <= 0) {
        return;
    }
    auto it = std::find_if(elementOptions_.begin(),
                           elementOptions_.end(),
                           [&option](const ElementOption& existing) {
                               return existing.id == option.id
                                      && existing.segmentIndex == option.segmentIndex;
                           });
    if (it == elementOptions_.end()) {
        elementOptions_.push_back(option);
    } else {
        *it = option;
    }
}

bool DrivenSimulationTaskDialog::frictionEnabled() const {
    // 与 resultTask() 写出的 frictionMode 同一口径。
    return drivenOptions_.driverMode != QStringLiteral("air")
           && drivenOptions_.driverMode != QStringLiteral("joint")
           && frictionEnabledCheck_ != nullptr
           && frictionEnabledCheck_->isChecked();
}

QString DrivenSimulationTaskDialog::lineDriveSelectionError() const {
    if (drivenOptions_.driverMode != QStringLiteral("line") || !frictionEnabled()) {
        return QString();
    }
    QStringList wholeCables;
    for (const LineDriveGroup& group : lineGroups_) {
        for (const auto& [elementId, segmentIndex] : group.members) {
            const QString label = QStringLiteral("E%1").arg(elementId);
            if (segmentIndex <= 0 && frictionSegmentCableIds_.contains(elementId) && !wholeCables.contains(label)) {
                wholeCables.push_back(label);
            }
        }
    }
    return wholeCables.isEmpty()
               ? QString()
               : QCoreApplication::translate("CGCS", "考虑摩擦时连续索要驱动具体的索段，请把 %1 改选为具体段。")
                     .arg(wholeCables.join(QStringLiteral("、")));
}

QString DrivenSimulationTaskDialog::contactError(const QJsonObject& options, const gt::model::GuiModel* model) {
    if (options.isEmpty()) return {};
    try {
        gt::analysis::validateDrivenContactOptions(options);
    } catch (const std::exception& e) {
        return QString::fromUtf8(e.what());
    }
    if (!model) return {};
    const auto problem=gt::model::checkFaceReferences(*model,options);
    if (!problem.isEmpty()) return problem;
    for (const auto& raw : options["surfaceContacts"].toArray()) {
        const auto row = raw.toObject();
        if (!model->findGeneralizedNode(row["masterBody"].toInt()) ||
            !model->findGeneralizedNode(row["slaveBody"].toInt()))
            return gt::ui::isEnglish() ? "Unknown contact body." : "找不到接触面所在刚体。";
    }
    for (const auto& raw : options["pulleys"].toArray()) {
        const int id = raw.toObject()["elementId"].toInt();
        const auto* e = model->findElement(id);
        if (!e || !gt::model::isLineElement(*e) || !gt::model::isCableRole(e->role) ||
            (e->subnodeIds.size() != 3 && e->subnodeIds.size() != 5))
            return (gt::ui::isEnglish() ? QString("Select an A-C-B or D-A-C-B-E cable for pulley #%1.") :
                                         QString("滑轮索 #%1 须为 A–C–B 或 D–A–C–B–E 连续索。")).arg(id);
    }
    return {};
}

namespace {
QJsonObject driveContactDraft(const gt::model::GuiModel* model, QJsonObject task) {
    if (!model) return task;
    task = gt::analysis::resolvedModelContactOptions(*model, task);
    task.remove("rigidBodyContact"); // The convex hull switch belongs to dynamics.
    return task;
}
} // namespace

void DrivenSimulationTaskDialog::syncContactOptions() {
    const bool support = driverMode() == "support";
    updateDriveTimeline();
    returnToStartCheck_->setVisible(support);
    contactButton_->setVisible(support || !drivenOptions_.contactOptions.isEmpty());
    const auto data = driveContactDraft(contactModel_, drivenOptions_.contactOptions);
    const bool managed = contactModel_ && (contactModel_->modelContactOptions().contains("surfaceContacts") ||
                        contactModel_->modelContactOptions().contains("pulleys"));
    contactButton_->setEnabled(!managed);
    const int contacts = int(data["surfaceContacts"].toArray().size());
    const int pulleys = int(data["pulleys"].toArray().size());
    frictionEnabledCheck_->setText(support ? (gt::ui::isEnglish() ? "Cable slip" : "索段摩擦") :
                                             QCoreApplication::translate("CGCS", "考虑摩擦"));
    const QString title = gt::ui::isEnglish() ? "Contacts / pulleys" : "接触面 / 滑轮";
    contactButton_->setText(managed
        ? (gt::ui::isEnglish() ? QString("Structure · %1 contacts / %2 pulleys")
                               : QString("结构 · %1 处接触 / %2 个滑轮")).arg(contacts).arg(pulleys)
        : title + QStringLiteral("…"));
    contactButton_->setToolTip(managed
        ? (gt::ui::isEnglish() ? QString("Edit in Structure > Contacts") : QString("在结构页的接触面中编辑"))
        : (gt::ui::isEnglish() ? QString("%1 contact pairs, %2 pulleys") :
                                                     QString("%1 组接触对，%2 个滑轮")).arg(contacts).arg(pulleys));
}

namespace {
// Task and structure editors share a contact-pair table and a face picker.
// Only the accepted model draft enters the main window's undo transaction.
bool editContactDraft(QWidget* owner, const gt::model::GuiModel* contactModel, QJsonObject& data,
                      gt::model::GuiModel* draft = nullptr, const gt::analysis::AnalysisTaskState* tasks = nullptr,
                      SceneViewportWidget* viewport = nullptr, bool* bodiesChanged = nullptr) {
    const bool en = gt::ui::isEnglish();
    QDialog dialog(owner);
    dialog.setObjectName(draft ? "modelContactDialog" : "taskContactDialog");
    dialog.setWindowTitle(en ? "Contact faces and pulleys" : "接触面与滑轮");
    const auto dp=[](int px) {return gt::ui::dp(px);};
    const auto available=dialog.screen()->availableGeometry().size();
    dialog.resize(QSize(dp(1100),dp(660)).boundedTo(available-QSize(dp(32),dp(72))));
    dialog.setSizeGripEnabled(true);
    // End the modal event loop before passing control to the main viewport.
    // The dialog and all its draft widgets stay alive until OK or Cancel.
    constexpr int pickInViewport = 21;
    std::function<void()> pendingPick;
    gt::ui::ContactPairPanel* overview = nullptr;
    QPushButton* bodyFilter = nullptr;
    QWidget *surfacePage = nullptr, *cablePage = nullptr;
    auto* layout = new QVBoxLayout(&dialog);
    QCheckBox* automatic = nullptr;
    layout->setContentsMargins(dp(12),dp(10),dp(12),dp(10));
    layout->setSpacing(dp(9));
    QComboBox* dynamicMethod = nullptr;
    QLabel* restitutionLabel = nullptr;
    QLineEdit* restitution = nullptr;
    QCheckBox* strain = nullptr;
    QComboBox* sources = nullptr;
    QPushButton* extract = nullptr;
    const auto visible = draft ? gt::model::withElementPulleys(*draft,data) : data;
    bool imported = false;
    bool changedSurfaces = false;
    bool changedPulleys = false;
    if (draft && tasks) {
        automatic = new QCheckBox(en ? "Auto-detect rigid collisions" : "自动检测刚体碰撞", &dialog);
        automatic->setObjectName("modelRigidBodyContact");
        automatic->setChecked(data.value("rigidBodyContact").toBool());
        automatic->setToolTip(en ? "Use rigid collision shapes in addition to the pairs below."
                                 : "除下方指定的接触对外，还按刚体碰撞外形自动检测。");
        bodyFilter = gt::ui::collisionBodiesButton(*draft,automatic,&dialog);
        sources = new QComboBox(&dialog);
        sources->setObjectName("contactTaskSource");
        QJsonArray defaults;
        for (const auto& element : draft->elements()) {
            const auto spec = gt::model::elementPulleyDefaults(element);
            if (!spec.isEmpty()) defaults.append(spec);
        }
        for (const auto& task : tasks->tasks) {
            const bool dynamic = task.typeKey == "dynamic";
            if (!dynamic && task.typeKey != "drivensimulation") continue;
            const auto& legacy = dynamic ? task.dynamicOptions.robotDynamics : task.drivenOptions.contactOptions;
            QJsonObject entry;
            for (const auto key : {"surfaceContacts", "pulleys"})
                if (!legacy[key].toArray().isEmpty()) entry[key] = legacy[key];
            if (dynamic && task.dynamicOptions.rigidBodyContact) entry["rigidBodyContact"] = true;
            if (entry.empty()) continue;
            // The currently saved model must not hide the selected task's old pulley geometry.
            if (!defaults.isEmpty()) entry["pulleys"]=gt::analysis::mergedPulleyRows(entry.value("pulleys").toArray(),defaults);
            sources->addItem(QString("#%1  %2").arg(task.id).arg(task.name), entry);
        }
        sources->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
        sources->setMinimumContentsLength(12);
        sources->setMaximumWidth(dp(300));
        extract = new QPushButton(en ? "Load from task" : "从任务提取", &dialog);
        extract->setObjectName("importTaskContacts");
        extract->setToolTip(en ? "Replace this draft with settings from the selected task"
                               : "用所选任务的接触与滑轮替换当前草稿，确定后保存");
        extract->setAutoDefault(false);
        sources->setVisible(sources->count()>0);
        extract->setVisible(sources->count()>0);

        // A model-wide policy, distinct from the settings of the selected pair.
        auto* strip=new QFrame(&dialog);
        strip->setObjectName("dynamicContactBar");
        strip->setStyleSheet("QFrame#dynamicContactBar {background:#1a2129; border:1px solid #303b47; border-radius:5px;}");
        auto* policy=new QHBoxLayout(strip);
        policy->setContentsMargins(dp(12),dp(9),dp(10),dp(9));
        policy->setSpacing(dp(9));
        auto* heading=new QLabel(en ? "Dynamic contact" : "动力接触", strip);
        auto bold=heading->font();
        bold.setBold(true);
        heading->setFont(bold);
        policy->addWidget(heading);
        dynamicMethod = new QComboBox(strip);
        dynamicMethod->setObjectName("modelDynamicContactMethod");
        dynamicMethod->addItem(en ? "Use static settings" : "沿用静力设置",false);
        dynamicMethod->addItem(en ? "Unified (friction cone)" : "统一接触（摩擦锥）",true);
        dynamicMethod->setCurrentIndex(data.value("unifiedContact").toBool()?1:0);
        dynamicMethod->setMinimumWidth(dp(186));
        dynamicMethod->setMinimumHeight(dp(32));
        dynamicMethod->setStyleSheet("QComboBox#modelDynamicContactMethod {background-color:#22364c;"
                                     "color:#e4f1ff; border:1px solid #4775a3; border-radius:4px;}");
        dynamicMethod->setToolTip(en
            ? "Applies to dynamics and drives with inertia across the model. Static equilibrium always uses each pair’s method."
            : "适用于全模型的动力分析和考虑动力效应的驱动。初始静平衡始终使用各接触对的静力设置。");
        heading->setBuddy(dynamicMethod);
        policy->addWidget(dynamicMethod);
        restitutionLabel = new QLabel(en ? "Restitution" : "恢复系数", strip);
        restitution = new QLineEdit(strip);
        restitution->setObjectName("modelContactRestitution");
        restitution->setMinimumWidth(dp(114));
        restitution->setMaximumWidth(dp(164));
        restitution->setClearButtonEnabled(true);
        restitution->setPlaceholderText(en ? "Auto (damping)" : "自动（按阻尼比）");
        restitution->setToolTip(en ? "0 to 1. Clear to derive from the damping ratio."
                                   : "取值 0 到 1。清空后按阻尼比换算。");
        if (data.contains("contactRestitution"))
            restitution->setText(QString::number(data.value("contactRestitution").toDouble(),'g',15));
        restitution->setMinimumHeight(dp(32));
        restitutionLabel->setBuddy(restitution);
        policy->addSpacing(dp(6));
        policy->addWidget(restitutionLabel);
        policy->addWidget(restitution,1);
        policy->addStretch(2);
        auto* divider=new QFrame(strip);
        divider->setFixedWidth(1);
        divider->setStyleSheet("background:#35424e;");
        policy->addWidget(divider);
        policy->addSpacing(dp(5));
        automatic->setFont(bold);
        policy->addWidget(automatic);
        bodyFilter->setMinimumHeight(dp(30));
        policy->addWidget(bodyFilter);
        layout->addWidget(strip);
        QObject::connect(extract, &QPushButton::clicked, &dialog, [&] {
            imported = true;
            automatic->setChecked(sources->currentData().toJsonObject()["rigidBodyContact"].toBool());
            strain->setChecked(false);
        });
    }
    auto* tabs = new QTabWidget(&dialog);
    tabs->setObjectName("contactTabs");
    layout->addWidget(tabs, 1);
    // Apply the same state to existing cells and newly picked/imported faces.
    const auto setDampingCell=[](QTableWidgetItem* item,const QTableWidgetItem* header) {
        const bool overridden=header->data(Qt::UserRole).toBool();
        item->setFlags(item->flags().setFlag(Qt::ItemIsEditable,!overridden)
                                    .setFlag(Qt::ItemIsEnabled,!overridden));
        item->setData(Qt::ForegroundRole,overridden ? QVariant(QColor("#8092a8")) : QVariant());
        item->setToolTip(header->toolTip());
    };
    const auto& surfaceKeys=gt::ui::surfaceColumns();
    const QStringList cableKeys{"elementId","plane","radius","side"};
    auto makePage = [&](bool isPair) {
        auto* page = new QWidget(tabs);
        (isPair ? surfacePage : cablePage) = page;
        const auto paramsTitle = contactModel ? (en?"Parameter table":"参数表") : (en?"Contact pairs":"接触对");
        tabs->addTab(page, isPair ? paramsTitle : (en ? "Pulleys" : "有限半径滑轮"));
        auto* panel = new QVBoxLayout(page);
        panel->setContentsMargins(dp(10),dp(10),dp(10),dp(10));
        auto* table = new QTableWidget(page);
        table->setObjectName(isPair ? "drivenSurfaceTable" : "drivenPulleyTable");
        table->verticalHeader()->setStyleSheet("QHeaderView {background-color:#1c2229;}");
        table->setSelectionMode(QAbstractItemView::SingleSelection);
        table->setSelectionBehavior(QAbstractItemView::SelectRows);
        table->setAlternatingRowColors(true);
        const auto fields = isPair ? surfaceKeys : cableKeys;
        table->setColumnCount(fields.size());
        const QStringList headers = isPair
            ? (en ? QStringList{"Master body","Slave body","Type","K (N/m)","Friction μ","Damping ratio","Method"}
                  : QStringList{"主刚体","从刚体","接触类型","刚度 (N/m)","摩擦系数 μ","法向阻尼比","接触方法"})
            : (en ? QStringList{"Cable ID","Plane","R (m)","Side"}
                  : QStringList{"连续索单元","平面","半径 (m)","方向"});
        table->setHorizontalHeaderLabels(headers);
        if (isPair) {
            table->horizontalHeaderItem(5)->setToolTip(en ? "Leave blank for the dynamics default."
                                                        : "留空沿用动力任务中的法向阻尼比。");
        }
        table->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
        table->horizontalHeader()->setMinimumSectionSize(gt::ui::dp(75));
        if (isPair) {
            // Keep the storage order stable for the shared draft and the picker.
            auto* header=table->horizontalHeader();
            header->moveSection(header->visualIndex(3),fields.size()-1);
            header->setSectionResizeMode(fields.indexOf("contactMethod"),QHeaderView::ResizeToContents);
            header->setSectionResizeMode(2,QHeaderView::ResizeToContents);
            header->setSectionResizeMode(0,QHeaderView::ResizeToContents);
            header->setSectionResizeMode(1,QHeaderView::ResizeToContents);
            header->setMinimumSectionSize(dp(70));
            table->horizontalHeaderItem(6)->setText(en?"Static method":"静力方法");
            table->horizontalHeaderItem(3)->setText(en?"Static K (N/m)":"静力刚度 (N/m)");
            table->horizontalHeaderItem(6)->setToolTip(en?"Also used for initial equilibrium":"找形、静力、拟静力和初始平衡均使用此方法。");
        }
        table->verticalHeader()->setDefaultSectionSize(gt::ui::dp(34));
        auto append = [table, fields, en, isPair, setDampingCell](const QJsonObject& row, int position=-1) {
            const int i = position<0 ? table->rowCount() : position;
            table->insertRow(i);
            for (int j=0; j<fields.size(); ++j) {
                const auto key = fields[j];
                const auto value = row.value(key);
                if (key=="contactMethod") {
                    table->setCellWidget(i,j,gt::ui::contactMethodBox(table,row));
                    continue;
                }
                if (!isPair && (key=="plane" || key=="side")) {
                    auto* box = new QComboBox(table);
                    if (key == "plane") {
                        box->addItems({"XY","XZ","YX","YZ","ZX","ZY"});
                        box->setCurrentText(value.toString("XY").toUpper());
                    } else {
                        box->addItems({"+1","-1"});
                        box->setCurrentIndex(value.toInt(1)<0 ? 1 : 0);
                    }
                    box->setProperty("initialValue",box->currentText());
                    table->setCellWidget(i,j,box);
                    continue;
                }
                auto* item = new QTableWidgetItem(value.isDouble() ? QString::number(value.toDouble(),'g',10) : QString());
                item->setTextAlignment(isPair && j<3 ? Qt::AlignCenter : Qt::AlignRight|Qt::AlignVCenter);
                if (value.isDouble()) item->setData(Qt::UserRole, value.toDouble());
                if (!j) item->setData(Qt::UserRole+1,row);
                if (isPair && j<3) {
                    item->setFlags(item->flags() & ~Qt::ItemIsEditable);
                    if (key=="type") item->setText(gt::ui::contactSurfaceLabel(row));
                    item->setToolTip(en?"Use face options to change this pair":"请通过「接触面设置」修改接触对");
                }
                if (key=="dampingRatio" && row.contains("facePair")) {
                    item->setFlags(item->flags() & ~Qt::ItemIsEditable);
                    item->setText("—");
                    item->setToolTip(en?"Use 3D surfaces for normal damping":"需要法向阻尼时请选用通用曲面");
                } else if (key=="dampingRatio") {
                    setDampingCell(item,table->horizontalHeaderItem(j));
                }
                table->setItem(i,j,item);
            }
        };
        auto populate = [table,append,isPair](const QJsonObject& settings) {
            table->setRowCount(0);
            for (const auto& row : settings[isPair ? "surfaceContacts" : "pulleys"].toArray())
                append(row.toObject());
            if (table->rowCount()) table->setCurrentCell(0,0);
        };
        populate(visible);
        if (extract) QObject::connect(extract, &QPushButton::clicked, table, [populate,sources] {
            populate(sources->currentData().toJsonObject());
        });
        panel->addWidget(table,1);
        auto* actions = new QHBoxLayout;
        auto* add = new QPushButton(en ? "Add" : "添加", page);
        auto* remove = new QPushButton(en ? "Remove" : "删除", page);
        remove->setObjectName(isPair ? "removeContactPair" : "removeContactPulley");
        if(isPair) {
            add->setEnabled(contactModel!=nullptr);
            auto* pick=new QPushButton(en?"+ Add":"＋ 新增",page);
            auto* edit=new QPushButton(en?"Reselect":"重新选面",page);
            auto* advanced=new QPushButton(en?"Face settings…":"接触面设置…",page);
            advanced->setObjectName("advancedContactPair");
            advanced->setToolTip(en?"Select faces, contact type and normal direction":"选择接触面、接触类型和法向");
            advanced->setEnabled(contactModel);
            actions->addWidget(advanced);
            pick->setObjectName("newContactPair"); edit->setObjectName("editContactPair");
            pick->setEnabled(contactModel);edit->setEnabled(contactModel);
            if (contactModel) {
                overview=new gt::ui::ContactPairPanel(*contactModel,table,pick,edit,remove,advanced,tabs);
                tabs->insertTab(0,overview,en?"Contact pairs":"接触对");
            } else { pick->hide();edit->hide(); }
            auto invoke=[contactModel,table,append,viewport,overview,&dialog,&pendingPick](int index, bool options=false) {
                if(!contactModel) return;
                QJsonObject current;
                if(index>=0) {
                    int invalid=-1;
                    current=gt::ui::contactRow(table,index,gt::ui::surfaceColumns(),&invalid);
                    if(invalid>=0) {
                        table->setCurrentCell(index,invalid);
                        table->editItem(table->currentItem());
                        return;
                    }
                } else if(table->rowCount()) {
                    const int ref=std::max(0,table->currentRow());
                    const auto existing=gt::ui::contactRow(table,ref,gt::ui::surfaceColumns());
                    for(const auto* key:{"stiffness","mu","contactMethod"})
                        if(existing.contains(key)) current[key]=existing.value(key);
                }
                auto insert=[=](QJsonObject row) {
                    if(row.isEmpty()) return;
                    if (!row.contains("facePair") && index>=0 && current.contains("dampingRatio"))
                        row["dampingRatio"]=current.value("dampingRatio");
                    const int target=index<0 ? table->rowCount() : index;
                    if(index>=0) table->removeRow(index);
                    append(row,target);
                    table->setCurrentCell(target,0);
                    if(overview) overview->reload();
                };
                if (viewport && !options) {
                    pendingPick=[=] { insert(gt::ui::pickViewportContact(viewport,*contactModel,current)); };
                    dialog.done(pickInViewport);
                } else insert(gt::ui::pickContactFaces(table->window(),*contactModel,current));
            };
            QObject::connect(pick,&QPushButton::clicked,table,[invoke]{invoke(-1);});
            QObject::connect(add,&QPushButton::clicked,pick,&QPushButton::click);
            QObject::connect(advanced,&QPushButton::clicked,table,[table,invoke]{invoke(table->currentRow(),true);});
            QObject::connect(edit,&QPushButton::clicked,table,[table,invoke]{
                if(table->currentRow()>=0) invoke(table->currentRow());
                else if(table->rowCount()) invoke(0);
            });
            QObject::connect(table,&QTableWidget::cellDoubleClicked,table,[table,invoke](int i,int j){
                if(j<3) invoke(i,true);
            });
        } else if(contactModel) {
            auto* list=new QComboBox(page);
            list->setObjectName("pulleyCablePicker");
            list->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
            list->setMinimumContentsLength(15);
            list->setMaximumWidth(dp(350));
            for(const auto& e:contactModel->elements()) {
                if(!gt::model::isLineElement(e) || !gt::model::isCableRole(e.role) || (e.subnodeIds.size()!=3 && e.subnodeIds.size()!=5)) continue;
                auto section=e.sectionParameters;
                list->addItem(QString("#%1  %2").arg(e.id).arg(e.name),QJsonObject{{"elementId",e.id},
                    {"plane",section["pulleyPlane"].toString("ZY")},{"side",section["pulleySide"].toInt(1)},
                    {"radius",section["pulleyRadius"].toDouble(.012)}});
            }
            auto* fromCable=new QPushButton(en?"Use cable":"选用连续索",page);
            fromCable->setEnabled(list->count()>0);
            actions->addWidget(list,1);actions->addWidget(fromCable);
            QObject::connect(fromCable,&QPushButton::clicked,table,[table,list,append]{
                auto row=list->currentData().toJsonObject();
                for(int i=0;i<table->rowCount();++i) if(table->item(i,0)->text().toInt()==row["elementId"].toInt()) {
                    table->setCurrentCell(i,0);return;
                }
                append(row);table->setCurrentCell(table->rowCount()-1,0);
            });
        }
        actions->addWidget(add);
        if (isPair && overview) {
            auto* drop = new QPushButton(en?"Remove":"删除",page);
            QObject::connect(drop,&QPushButton::clicked,remove,&QPushButton::click);
            actions->addWidget(drop);
        } else actions->addWidget(remove);
        if (draft) {
            auto* clear = new QPushButton(en ? "Clear" : "清空", page);
            clear->setObjectName(isPair ? "clearContactPairs" : "clearContactPulleys");
            actions->addWidget(clear);
            QObject::connect(clear, &QPushButton::clicked, table, [table,isPair,overview,&changedSurfaces,&changedPulleys] {
                (isPair ? changedSurfaces : changedPulleys) = true;
                table->setRowCount(0);
                if (isPair && overview) overview->reload();
            });
        }
        actions->addStretch();
        if (!isPair)
            table->horizontalHeaderItem(3)->setToolTip(en ? "Cable A–centre–B. +1 wraps to the left of A→B." :
                                                            "连续索按 A–轮心–B 排列，方向 +1 沿 A→B 左侧绕行。");
        panel->addLayout(actions);
        if (!isPair) QObject::connect(add, &QPushButton::clicked, table, [append, table] {
            append({});
            table->setCurrentCell(table->rowCount()-1,0);
            table->editItem(table->currentItem());
        });
        QObject::connect(remove, &QPushButton::clicked, table, [table,isPair,overview,&changedSurfaces,&changedPulleys] {
            if (table->currentRow()<0) return;
            (isPair ? changedSurfaces : changedPulleys) = true;
            table->removeRow(table->currentRow());
            if(isPair && overview) overview->reload();
        });
        return table;
    };
    auto* surfaces = makePage(true);
    auto* cables = makePage(false);
    if (overview) {
        tabs->setCurrentWidget(overview);
        QObject::connect(tabs,&QTabWidget::currentChanged,overview,[=](int) {
            if (tabs->currentWidget()==overview) overview->reload();
        });
        if (extract) QObject::connect(extract,&QPushButton::clicked,overview,[=] {
            tabs->setCurrentWidget(overview);
            overview->reload();
        });
    }
    auto* footer=new QHBoxLayout;
    footer->setSpacing(dp(8));
    if (extract) {
        footer->addWidget(sources,1);
        footer->addWidget(extract);
    }
    if (draft) {
        strain = new QCheckBox(en ? "Preserve cable strain" : "保持索初应变", &dialog);
        strain->setObjectName("preservePulleyStrain");
        strain->setChecked(true);
        strain->setToolTip(en ? "Clear to retain the original stress-free length." : "修改滑轮时保持索初应变。取消勾选后保留原无应力长度。");
        footer->addWidget(strain);
        strain->setVisible(false);
        QObject::connect(tabs, &QTabWidget::currentChanged, strain, [strain,tabs,cablePage](int){ strain->setVisible(tabs->currentWidget()==cablePage); });
    }
    if (dynamicMethod) {
        const auto syncPolicy=[=] {
            const bool unified=dynamicMethod->currentData().toBool();
            restitutionLabel->setVisible(unified);
            restitution->setVisible(unified);
            const bool overridden=unified && !restitution->text().trimmed().isEmpty();
            if(overview) overview->setDynamicPolicy(unified,overridden);
            auto* header=surfaces->horizontalHeaderItem(5);
            if(header->data(Qt::UserRole).toBool()==overridden) return;
            header->setData(Qt::UserRole,overridden);
            header->setText(overridden ? (en?"Damping (off)":"阻尼比（停用）") : (en?"Damping ratio":"法向阻尼比"));
            header->setToolTip(overridden ?
                (en?"Overridden by the model restitution. Clear it to use damping again.":"已指定全局恢复系数，清空后恢复按阻尼比换算。") :
                (en?"Leave blank for the dynamics default.":"留空沿用动力任务中的法向阻尼比。"));
            for(int i=0;i<surfaces->rowCount();++i) {
                auto* item=surfaces->item(i,5);
                if(!item || surfaces->item(i,0)->data(Qt::UserRole+1).toJsonObject().contains("facePair")) continue;
                setDampingCell(item,header);
            }
        };
        syncPolicy();
        QObject::connect(dynamicMethod,&QComboBox::currentIndexChanged,tabs,syncPolicy);
        QObject::connect(restitution,&QLineEdit::textChanged,tabs,syncPolicy);
    }
    footer->addStretch();
    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dialog);
    footer->addWidget(buttons);
    layout->addLayout(footer);
    QObject::connect(buttons,&QDialogButtonBox::rejected,&dialog,&QDialog::reject);
    QObject::connect(buttons,&QDialogButtonBox::accepted,&dialog,[&] {
        QJsonObject updated;
        for (auto* table : {surfaces,cables}) {
            const auto& fields = table==surfaces ? surfaceKeys : cableKeys;
            QJsonArray rows;
            for (int i=0; i<table->rowCount(); ++i) {
                int invalidColumn;
                const auto row=gt::ui::contactRow(table,i,fields,&invalidColumn);
                if (invalidColumn>=0) {
                    tabs->setCurrentWidget(table==surfaces ? surfacePage : cablePage);
                    table->setCurrentCell(i,invalidColumn);
                    if (!(table->currentItem()->flags() & Qt::ItemIsEnabled) && restitution) {
                        QMessageBox::warning(&dialog,dialog.windowTitle(),
                            en ? "Clear restitution to correct the invalid damping ratio for this pair."
                               : "该接触对的阻尼比无效，请清空恢复系数后修正。");
                        restitution->setFocus();
                        restitution->selectAll();
                        return;
                    }
                    table->editItem(table->currentItem());
                    return;
                }
                rows.append(row);
            }
            if (!rows.empty()) updated[table==surfaces ? "surfaceContacts" : "pulleys"]=rows;
        }
        if (draft) {
            if ((changedSurfaces || imported || data.contains("surfaceContacts")) && !updated.contains("surfaceContacts"))
                updated["surfaceContacts"] = QJsonArray{};
            if (!changedPulleys && updated.value("pulleys").toArray()==visible.value("pulleys").toArray()) {
                // Opening the structure editor must not freeze inherited element radii.
                updated.insert("pulleys",data.value("pulleys"));
            } else if (!updated.contains("pulleys") && (changedPulleys || data.contains("pulleys"))) {
                updated["pulleys"] = QJsonArray{};
            }
            if (automatic->isChecked() || data.contains("rigidBodyContact") || imported)
                updated["rigidBodyContact"] = automatic->isChecked();
            if (dynamicMethod->currentData().toBool() || data.contains("unifiedContact"))
                updated["unifiedContact"] = dynamicMethod->currentData().toBool();
            // Hiding this setting or opening an existing model must not discard
            // its optional override or quantize the saved double.
            const auto original = data.value("contactRestitution");
            const auto input = restitution->text().trimmed();
            if (!dynamicMethod->currentData().toBool() || (original.isDouble() && input==QString::number(original.toDouble(),'g',15))) {
                if (original.isDouble()) updated["contactRestitution"]=original;
            } else if (!input.isEmpty()) {
                bool ok=false;
                const double value=input.toDouble(&ok);
                if (!ok || !std::isfinite(value) || value<0. || value>1.) {
                    QMessageBox::warning(&dialog,dialog.windowTitle(),
                        en ? "Enter a restitution coefficient from 0 to 1, or leave it blank for automatic."
                           : "冲击恢复系数请填写 0 到 1 之间的数值，留空时按阻尼比换算。");
                    restitution->setFocus();
                    restitution->selectAll();
                    return;
                }
                updated["contactRestitution"]=value;
            }
            auto error = gt::model::checkFaceReferences(*draft,updated);
            if (!error.isEmpty() || (updated!=data && !gt::model::setModelContactOptions(*draft,updated,&error,strain->isChecked()))) {
                QMessageBox::warning(&dialog,dialog.windowTitle(),error);
                return;
            }
        } else {
            const auto error=DrivenSimulationTaskDialog::contactError(updated,contactModel);
            if (!error.isEmpty()) {
                QMessageBox::warning(&dialog,dialog.windowTitle(),error);
                return;
            }
        }
        if (draft && bodyFilter && bodiesChanged)
            *bodiesChanged=gt::ui::applyCollisionBodies(*draft,bodyFilter);
        data = updated;
        dialog.accept();
    });
    gt::ui::localizeWidgetTree(&dialog);
    for (;;) {
        const int action=dialog.exec();
        if (action!=pickInViewport || !pendingPick) return action==QDialog::Accepted;
        auto perform=std::move(pendingPick);
        pendingPick={};
        perform();
    }
}
} // namespace

bool gt::ui::editModelContacts(QWidget* owner, gt::model::GuiModel& draft, const gt::analysis::AnalysisTaskState& tasks,
                               SceneViewportWidget* viewport) {
    const auto original = gt::model::modelContactOptions(draft);
    QJsonObject data = original;
    bool bodiesChanged=false;
    return editContactDraft(owner,&draft,data,&draft,&tasks,viewport,&bodiesChanged) && (data!=original || bodiesChanged);
}

void DrivenSimulationTaskDialog::editContactOptions() {
    if (editContactDraft(this, contactModel_, drivenOptions_.contactOptions)) syncContactOptions();
}

void DrivenSimulationTaskDialog::updateDriveTimeline() {
    const bool enabled = dynamicCheck_->isChecked();
    timeline_->setVisible(enabled);
    timeSummary_->setVisible(enabled);
    smoothCheck_->setVisible(enabled);
    const bool en = gt::ui::isEnglish();
    returnToStartCheck_->setToolTip(enabled
        ? (en ? "Reverse the drive over a second leg of equal duration." : "以相同单程时长反向返回起点。")
        : (en ? "Reverse the drive, retaining both states at the turning point."
              : "按原步序反向卸载。表内步数为单程，换向处分别保留加载和卸载两帧。"));
    if (!enabled) return;
    const int legs = driverMode() == "support" && returnToStartCheck_->isChecked() ? 2 : 1;
    const double seconds = durationSpin_->value();
    const double dt = timeStepMsSpin_->value() / 1000.;
    const double steps = std::max(1., std::ceil(seconds / dt - 1.e-10));
    timeSummary_->setText((en ? QString("Total %1 s") : QString("总时长 %1 s")).arg(legs * seconds, 0, 'g', 8));
    const QString summary = autoContactTimeStepCheck_->isChecked()
        ? (en ? "Before subdivision: %1 steps · Δt %2 ms" : "细分前 %1 步 · 步长 %2 ms")
        : (en ? "Integration steps %1 · Δt %2 ms" : "积分步数 %1 · 实际步长 %2 ms");
    timeSummary_->setToolTip(summary.arg(legs * steps, 0, 'f', 0).arg(1000. * seconds / steps, 0, 'g', 8));
}

void DrivenSimulationTaskDialog::tryAccept() {
    QString error = lineDriveSelectionError();
    if (dynamicCheck_->isChecked()) {
        const double dt = timeStepMsSpin_->value() / 1000.;
        const double duration = durationSpin_->value();
        const bool en = gt::ui::isEnglish();
        if (dt > duration)
            error = gt::ui::isEnglish() ? "The integration step cannot exceed the leg duration."
                                        : "积分步长不能大于单程时长。请注意毫秒与秒的换算。";
        else if (frictionEnabled())
            error = gt::ui::isEnglish() ? "Disable segmented cable slip before enabling inertia."
                                        : "动力驱动暂不支持索段摩擦，请关闭索段摩擦后再运行。";
        else if (duration / dt > 1000000.)
            error = en ? "Use at most one million integration steps per leg." : "单程最多支持一百万个积分步，请增大步长。";
        else {
            const int count = std::max(1, int(std::ceil(duration / dt - 1.e-10)));
            const bool reverse = driverMode() == "support" && returnToStartCheck_->isChecked();
            const int stride = outputEverySpin_->value();
            const int frames = 2 + (count * (reverse ? 2 : 1) - 1) / stride +
                               (reverse && count % stride != 0 ? 1 : 0);
            if (frames > 100000)
                error = en ? "Increase the output interval to keep at most 100,000 frames."
                           : "动力驱动输出超过十万帧，请增大输出间隔。";
            for (int row = 0; row < elementTable_->rowCount() && error.isEmpty(); ++row) {
                // Every drive table ends with the same pair of step columns.
                const int endColumn = elementTable_->columnCount() - 1;
                if (stepValueFromCell(row, endColumn - 1) >= stepValueFromCell(row, endColumn))
                    error = (en ? QString("Row %1 must start before its end step.")
                                : QString("第 %1 行的起始步必须小于结束步。")).arg(row + 1);
            }
        }
    }
    if (error.isEmpty()) {
        const auto effective = driveContactDraft(contactModel_, drivenOptions_.contactOptions);
        error = contactError(effective, contactModel_);
        if (error.isEmpty() && frictionEnabled() &&
            (!effective["surfaceContacts"].toArray().isEmpty() || !effective["pulleys"].toArray().isEmpty()))
            error = gt::ui::isEnglish() ? "Disable cable slip friction when using contact pairs or pulleys." :
                                          "使用接触对或滑轮时，请关闭连续索分段摩擦。接触摩擦可在各接触对中设置。";
    }
    if (!error.isEmpty()) {
        QMessageBox::warning(this, QCoreApplication::translate("CGCS", "驱动模拟"), error);
        return;
    }
    accept();
}

int DrivenSimulationTaskDialog::addElementsToCurrentGroup(const QVector<ElementOption>& elements) {
    const bool createdGroup = lineGroups_.empty();
    if (createdGroup) {
        lineGroups_.push_back(defaultLineGroup());
    }
    currentLineGroup_ = std::clamp(currentLineGroup_, 0, static_cast<int>(lineGroups_.size()) - 1);
    LineDriveGroup& current = lineGroups_[static_cast<std::size_t>(currentLineGroup_)];
    QSet<QString> currentKeys;
    for (const auto& member : current.members) {
        currentKeys.insert(drivenRangeKey(member.first, member.second));
    }

    int added = 0;
    for (const ElementOption& option : elements) {
        if (option.id <= 0) {
            continue;
        }
        addElementOption(option);
        const int segmentIndex = std::max(0, option.segmentIndex);
        const QString key = drivenRangeKey(option.id, segmentIndex);
        if (currentKeys.contains(key)) {
            continue;
        }
        // 求解器每个单元（分段）只认一条驱动，已在别的组里就移过来。
        for (std::size_t index = 0; index < lineGroups_.size(); ++index) {
            if (static_cast<int>(index) == currentLineGroup_) {
                continue;
            }
            std::erase_if(lineGroups_[index].members, [&option, segmentIndex](const std::pair<int, int>& member) {
                return member.first == option.id && member.second == segmentIndex;
            });
        }
        current.members.emplace_back(option.id, segmentIndex);
        currentKeys.insert(key);
        ++added;
    }

    if (drivenOptions_.driverMode == QStringLiteral("line")) {
        if (createdGroup) {
            rebuildElementTable();
        } else {
            updateLineGroupCountCells();
            rebuildMemberList();
            syncElementHint();
        }
    }
    return added;
}

void DrivenSimulationTaskDialog::addCurrentInflationLoadId(int loadId) {
    if (loadId <= 0) {
        return;
    }
    drivenOptions_.driverMode = QStringLiteral("air");
    reconcileDrivenInflationRangesForAirMode();
    const bool rangeExists =
        std::find_if(drivenOptions_.drivenInflationRanges.begin(),
                     drivenOptions_.drivenInflationRanges.end(),
                     [loadId](const gt::analysis::DrivenInflationDriveRange& range) {
                         const int id = range.chamberId > 0 ? range.chamberId : range.loadId;
                         return id == loadId;
                     }) != drivenOptions_.drivenInflationRanges.end();
    if (!rangeExists) {
        if (const InflationLoadOption* option = inflationLoadOptionById(loadId)) {
            drivenOptions_.drivenInflationRanges.push_back(defaultInflationRangeForOption(*option));
        } else {
            gt::analysis::DrivenInflationDriveRange range;
            range.chamberId = loadId;
            range.startStep = 1;
            range.endStep = std::max(2, drivenOptions_.stepCount);
            drivenOptions_.drivenInflationRanges.push_back(range);
        }
    }
    syncDriverModeUi();
}

void DrivenSimulationTaskDialog::addCurrentSupportId(int constraintId) {
    if (constraintId <= 0) {
        return;
    }
    drivenOptions_.driverMode = QStringLiteral("support");
    const bool rangeExists =
        std::find_if(drivenOptions_.drivenSupportRanges.begin(),
                     drivenOptions_.drivenSupportRanges.end(),
                     [constraintId](const gt::analysis::DrivenSupportDriveRange& range) {
                         return range.constraintId == constraintId;
                     }) != drivenOptions_.drivenSupportRanges.end();
    if (!rangeExists) {
        gt::analysis::DrivenSupportDriveRange range;
        range.constraintId = constraintId;
        // 位移默认全零：能填哪几格由支座约束了哪些方向决定，用户随后自己填。
        range.startStep = 1;
        range.endStep = std::max(2, drivenOptions_.stepCount);
        drivenOptions_.drivenSupportRanges.push_back(range);
    }
    syncDriverModeUi();
    if (elementTable_ == nullptr) {
        return;
    }
    for (int row = 0; row < elementTable_->rowCount(); ++row) {
        QTableWidgetItem* item = elementTable_->item(row, SupportColumn);
        if (item != nullptr && item->data(Qt::UserRole).toInt() == constraintId) {
            elementTable_->selectRow(row);
            elementTable_->setCurrentCell(row, SupportColumn);
            break;
        }
    }
}

void DrivenSimulationTaskDialog::addCurrentJointId(int constraintId) {
    if (constraintId <= 0) {
        return;
    }
    drivenOptions_.driverMode = QStringLiteral("joint");
    const bool rangeExists =
        std::find_if(drivenOptions_.drivenJointRanges.begin(),
                     drivenOptions_.drivenJointRanges.end(),
                     [constraintId](const gt::analysis::DrivenJointDriveRange& range) {
                         return range.constraintId == constraintId;
                     }) != drivenOptions_.drivenJointRanges.end();
    if (!rangeExists) {
        gt::analysis::DrivenJointDriveRange range;
        range.constraintId = constraintId;
        if (const JointOption* option = jointOptionById(constraintId)) {
            range.jointType = option->type;
            range.coordinate = option->coordinate;
        }
        range.startStep = 1;
        range.endStep = std::max(2, drivenOptions_.stepCount);
        drivenOptions_.drivenJointRanges.push_back(range);
    }
    syncDriverModeUi();
    if (elementTable_ == nullptr) {
        return;
    }
    for (int row = 0; row < elementTable_->rowCount(); ++row) {
        QTableWidgetItem* item = elementTable_->item(row, JointColumn);
        if (item != nullptr && item->data(Qt::UserRole).toInt() == constraintId) {
            elementTable_->selectRow(row);
            elementTable_->setCurrentCell(row, JointColumn);
            break;
        }
    }
    syncElementHint();
}

gt::analysis::AnalysisTask DrivenSimulationTaskDialog::resultTask() const {
    gt::analysis::AnalysisTask task = gt::analysis::makeDrivenSimulationTask(taskId_, taskName_);
    task.id = taskId_;
    task.typeKey = QStringLiteral("drivensimulation");
    task.name = taskName_;
    task.runtimeStatus = runtimeStatus_;
    task.runtimeMessage = runtimeMessage_;
    task.hasResult = hasResult_;
    task.name = nameEdit_ != nullptr ? nameEdit_->text().trimmed() : task.name;
    if (task.name.isEmpty()) {
        task.name = QStringLiteral("Driven simulation");
    }

    task.drivenOptions = drivenOptions_;
    if (dynamicCheck_->isChecked() || !drivenOptions_.dynamicDrive.isEmpty()) {
        task.drivenOptions.dynamicDrive = QJsonObject{
            {"enabled", dynamicCheck_->isChecked()}, {"duration", durationSpin_->value()},
            {"timeStep", timeStepMsSpin_->value() / 1000.}, {"outputEveryNSteps", outputEverySpin_->value()},
            {"autoContactTimeStep", autoContactTimeStepCheck_->isChecked()},
            {"frictionMu", timeline_->findChild<QDoubleSpinBox*>("drivenContactFriction")->value()},
            {"massDamping", massDampingSpin_->value()}, {"smooth", smoothCheck_->isChecked()}};
    }
    task.drivenOptions.driverMode =
        driverModeCombo_ != nullptr ? driverModeCombo_->currentData().toString() : drivenOptions_.driverMode;
    if (task.drivenOptions.driverMode != "support") {
        task.drivenOptions.returnToStart = false;
    }
    const bool pressureAirMode =
        pressureDriveCheck_ != nullptr
            ? pressureDriveCheck_->isChecked()
            : drivenOptions_.airDriveMode == QStringLiteral("pressure");
    task.drivenOptions.airDriveMode =
        pressureAirMode ? QStringLiteral("pressure") : QStringLiteral("volume_delta");
    if (task.drivenOptions.driverMode == QStringLiteral("joint")
        || task.drivenOptions.driverMode == QStringLiteral("support")) {
        task.drivenOptions.airDriveMode = QStringLiteral("volume_delta");
    } else if (task.drivenOptions.driverMode != QStringLiteral("air")) {
        task.drivenOptions.driverMode = QStringLiteral("line");
        task.drivenOptions.airDriveMode = QStringLiteral("volume_delta");
    } else if (task.drivenOptions.airDriveMode != QStringLiteral("pressure")) {
        task.drivenOptions.airDriveMode = QStringLiteral("volume_delta");
    }
    task.drivenOptions.statusCallback = {};
    task.drivenOptions.iterationCallback = {};

    task.drivenOptions.targetElementIds.clear();
    task.drivenOptions.drivenElementRanges.clear();
    task.drivenOptions.drivenInflationRanges.clear();
    task.drivenOptions.drivenJointRanges.clear();
    task.drivenOptions.drivenSupportRanges.clear();
    if (task.drivenOptions.driverMode == QStringLiteral("air")) {
        const QVector<gt::analysis::DrivenInflationDriveRange> ranges = tableDrivenInflationRanges();
        task.drivenOptions.drivenInflationRanges.reserve(static_cast<std::size_t>(ranges.size()));
        for (const gt::analysis::DrivenInflationDriveRange& range : ranges) {
            task.drivenOptions.drivenInflationRanges.push_back(range);
        }
        task.drivenOptions.targetElementId = 0;
        int inferredStepCount = 0;
        for (const auto& range : task.drivenOptions.drivenInflationRanges) {
            inferredStepCount = std::max(inferredStepCount, range.startStep);
            inferredStepCount = std::max(inferredStepCount, range.endStep);
        }
        task.drivenOptions.stepCount = std::clamp(inferredStepCount > 0 ? inferredStepCount : 2, 2, kMaxDrivenStep);
        if (!task.drivenOptions.drivenInflationRanges.empty()) {
            const gt::analysis::DrivenInflationDriveRange& firstRange =
                task.drivenOptions.drivenInflationRanges.front();
            task.drivenOptions.startLength =
                pressureAirMode
                    ? firstRange.startGaugePressure
                    : firstRange.startVolumeDelta;
            task.drivenOptions.endLength =
                pressureAirMode
                    ? firstRange.endGaugePressure
                    : firstRange.endVolumeDelta;
        }
    } else if (task.drivenOptions.driverMode == QStringLiteral("support")) {
        task.drivenOptions.returnToStart = returnToStartCheck_->isChecked();
        const QVector<gt::analysis::DrivenSupportDriveRange> ranges = tableDrivenSupportRanges();
        task.drivenOptions.drivenSupportRanges.reserve(static_cast<std::size_t>(ranges.size()));
        int inferredStepCount = 0;
        for (const gt::analysis::DrivenSupportDriveRange& range : ranges) {
            task.drivenOptions.drivenSupportRanges.push_back(range);
            inferredStepCount = std::max(inferredStepCount, range.startStep);
            inferredStepCount = std::max(inferredStepCount, range.endStep);
        }
        task.drivenOptions.targetElementId = 0;
        task.drivenOptions.stepCount =
            std::clamp(inferredStepCount > 0 ? inferredStepCount : drivenOptions_.stepCount, 2, kMaxSupportStep);
        if (!task.drivenOptions.drivenSupportRanges.empty()) {
            task.drivenOptions.startLength = 0.0;
            task.drivenOptions.endLength =
                task.drivenOptions.drivenSupportRanges.front().displacement.norm();
        }
    } else if (task.drivenOptions.driverMode == QStringLiteral("joint")) {
        const QVector<gt::analysis::DrivenJointDriveRange> ranges = tableDrivenJointRanges();
        task.drivenOptions.drivenJointRanges.reserve(static_cast<std::size_t>(ranges.size()));
        int inferredStepCount = 0;
        for (const gt::analysis::DrivenJointDriveRange& range : ranges) {
            task.drivenOptions.drivenJointRanges.push_back(range);
            inferredStepCount = std::max(inferredStepCount, range.startStep);
            inferredStepCount = std::max(inferredStepCount, range.endStep);
        }
        task.drivenOptions.targetElementId = 0;
        task.drivenOptions.stepCount =
            std::clamp(inferredStepCount > 0 ? inferredStepCount : drivenOptions_.stepCount, 2, kMaxDrivenStep);
        if (!task.drivenOptions.drivenJointRanges.empty()) {
            task.drivenOptions.startLength = task.drivenOptions.drivenJointRanges.front().startValue;
            task.drivenOptions.endLength = task.drivenOptions.drivenJointRanges.front().endValue;
        }
    } else {
        const QVector<gt::analysis::DrivenElementDriveRange> ranges = tableDrivenRanges();
        task.drivenOptions.targetElementIds.reserve(static_cast<std::size_t>(ranges.size()));
        task.drivenOptions.drivenElementRanges.reserve(static_cast<std::size_t>(ranges.size()));
        for (const gt::analysis::DrivenElementDriveRange& range : ranges) {
            if (std::find(task.drivenOptions.targetElementIds.begin(),
                          task.drivenOptions.targetElementIds.end(),
                          range.elementId) == task.drivenOptions.targetElementIds.end()) {
                task.drivenOptions.targetElementIds.push_back(range.elementId);
            }
            task.drivenOptions.drivenElementRanges.push_back(range);
        }
        task.drivenOptions.targetElementId =
            task.drivenOptions.targetElementIds.empty() ? 0 : task.drivenOptions.targetElementIds.front();
        task.drivenOptions.stepCount =
            inferredDrivenStepCount(task.drivenOptions.drivenElementRanges, drivenOptions_.stepCount);
        if (!task.drivenOptions.drivenElementRanges.empty()) {
            task.drivenOptions.startLength = task.drivenOptions.drivenElementRanges.front().startDelta;
            task.drivenOptions.endLength = task.drivenOptions.drivenElementRanges.front().endDelta;
        }
    }
    task.drivenOptions.maxIterations =
        maxIterationsSpin_ != nullptr ? std::max(1, maxIterationsSpin_->value())
                                      : std::max(1, drivenOptions_.maxIterations);
    task.drivenOptions.activeLoadGroupIds = checkedLoadGroupIds();
    task.drivenOptions.solverAlgorithm =
        gt::analysis::normalizedFormFindingAlgorithm(drivenOptions_.solverAlgorithm);
    task.drivenOptions.autoResidualTolerance = drivenOptions_.autoResidualTolerance;
    task.drivenOptions.residualTolerance =
        drivenOptions_.residualTolerance > 0.0
            ? drivenOptions_.residualTolerance
            : gt::analysis::defaultDrivenSimulationOptions().residualTolerance;
    task.drivenOptions.stepTolerance =
        drivenOptions_.stepTolerance > 0.0
            ? drivenOptions_.stepTolerance
            : gt::analysis::defaultDrivenSimulationOptions().stepTolerance;
    task.drivenOptions.initialLambda = drivenOptions_.initialLambda;
    task.drivenOptions.lambdaFactor = drivenOptions_.lambdaFactor;
    task.drivenOptions.maxLambda = drivenOptions_.maxLambda;
    task.drivenOptions.minLambda = drivenOptions_.minLambda;
    task.drivenOptions.finiteDifferenceStep = drivenOptions_.finiteDifferenceStep;
    task.drivenOptions.useCasadi = true;
    task.drivenOptions.considerSelfWeight = false;
    task.drivenOptions.considerGroundContact =
        groundContactCheck_ != nullptr && groundContactCheck_->isChecked();
    task.drivenOptions.frictionMode =
        task.drivenOptions.driverMode != QStringLiteral("air")
                && task.drivenOptions.driverMode != QStringLiteral("joint")
                && frictionEnabledCheck_ != nullptr
                && frictionEnabledCheck_->isChecked()
            ? QStringLiteral("enabled")
            : QStringLiteral("disabled");
    task.drivenOptions.globalFrictionMu =
        task.drivenOptions.frictionMode == QStringLiteral("enabled") && frictionMuSpin_ != nullptr
            ? frictionMuSpin_->value()
            : 0.0;

    task.drivenResult.responseCurveConfig = gt::analysis::defaultDrivenResponseCurveConfig();
    task.drivenResult.responseCurveConfig.responseType = QStringLiteral("element_force");
    task.drivenResult.responseCurveConfig.component = QStringLiteral("force");
    task.drivenResult.responseCurveConfig.targetId = std::max(0, task.drivenOptions.targetElementId);
    return task;
}

void DrivenSimulationTaskDialog::rebuildElementTable() {
    if (elementTable_ == nullptr) {
        return;
    }

    const bool airMode = drivenOptions_.driverMode == QStringLiteral("air");
    const bool jointMode = drivenOptions_.driverMode == QStringLiteral("joint");
    const bool supportMode = drivenOptions_.driverMode == QStringLiteral("support");
    const bool pressureMode = airMode && drivenOptions_.airDriveMode == QStringLiteral("pressure");
    if (airMode) {
        elementTable_->setColumnCount(DrivenInflationColumnCount);
        if (pressureMode) {
            elementTable_->setHorizontalHeaderLabels({
                QStringLiteral("气室"),
                QStringLiteral("当前Δp"),
                QStringLiteral("起始Δp"),
                QStringLiteral("结束Δp"),
                QStringLiteral("起始步"),
                QStringLiteral("结束步")
            });
        } else {
            elementTable_->setHorizontalHeaderLabels({
                QStringLiteral("气室"),
                QStringLiteral("当前V"),
                QStringLiteral("起始ΔV"),
                QStringLiteral("结束ΔV"),
                QStringLiteral("起始步"),
                QStringLiteral("结束步")
            });
        }
    } else if (jointMode) {
        elementTable_->setColumnCount(DrivenJointColumnCount);
        elementTable_->setHorizontalHeaderLabels({
            QStringLiteral("关节"),
            QStringLiteral("状态"),
            QStringLiteral("起始"),
            QStringLiteral("结束"),
            QStringLiteral("起始步"),
            QStringLiteral("结束步")
        });
    } else if (supportMode) {
        elementTable_->setColumnCount(DrivenSupportColumnCount);
        elementTable_->setHorizontalHeaderLabels({
            QStringLiteral("支座"),
            QStringLiteral("X位移"),
            QStringLiteral("Y位移"),
            QStringLiteral("Z位移"),
            QStringLiteral("起始步"),
            QStringLiteral("结束步")
        });
    } else {
        elementTable_->setColumnCount(DrivenElementColumnCount);
        elementTable_->setHorizontalHeaderLabels({
            QStringLiteral("\u9a71\u52a8"),
            QStringLiteral("\u5355\u5143"),
            QStringLiteral("\u8d77\u59cb\u0394L"),
            QStringLiteral("\u7ed3\u675f\u0394L"),
            QStringLiteral("\u8d77\u59cb\u6b65"),
            QStringLiteral("\u7ed3\u675f\u6b65")
        });
    }
    elementTable_->horizontalHeader()->setStretchLastSection(false);
    for (int column = 0; column < elementTable_->columnCount(); ++column) {
        elementTable_->horizontalHeader()->setSectionResizeMode(column, QHeaderView::Fixed);
    }
    if (supportMode) {
        elementTable_->setColumnWidth(SupportColumn, gt::ui::dp(46));
        elementTable_->setColumnWidth(SupportDispXColumn, gt::ui::dp(62));
        elementTable_->setColumnWidth(SupportDispYColumn, gt::ui::dp(62));
        elementTable_->setColumnWidth(SupportDispZColumn, gt::ui::dp(62));
        elementTable_->setColumnWidth(SupportStartStepColumn, gt::ui::dp(54));
        elementTable_->setColumnWidth(SupportEndStepColumn, gt::ui::dp(54));
    } else {
        elementTable_->setColumnWidth(0, gt::ui::dp(46));
        elementTable_->setColumnWidth(1, gt::ui::dp(58));
        elementTable_->setColumnWidth(2, gt::ui::dp(62));
        elementTable_->setColumnWidth(3, gt::ui::dp(62));
        elementTable_->setColumnWidth(4, gt::ui::dp(44));
        elementTable_->setColumnWidth(5, gt::ui::dp(44));
    }

    elementTable_->blockSignals(true);
    elementTable_->setRowCount(0);
    QSet<QString> insertedKeys;
    if (airMode) {
        for (const gt::analysis::DrivenInflationDriveRange& range : drivenOptions_.drivenInflationRanges) {
            const InflationLoadOption* option = inflationLoadOptionForRange(range);
            if (option == nullptr) {
                continue;
            }
            const int chamberId = option->id;
            const QString key = QStringLiteral("mem:%1").arg(membraneElementSetKey(option->targetMembraneElementIds));
            if (chamberId <= 0 || insertedKeys.contains(key)) {
                continue;
            }
            const int row = elementTable_->rowCount();
            elementTable_->insertRow(row);

            const QString displayLabel =
                option->shortLabel.isEmpty() ? QStringLiteral("C%1").arg(chamberId) : option->shortLabel;
            auto* loadItem = new QTableWidgetItem(displayLabel);
            loadItem->setData(Qt::UserRole, chamberId);
            loadItem->setToolTip(option->label);
            loadItem->setFlags(loadItem->flags() & ~Qt::ItemIsEditable);
            elementTable_->setItem(row, InflationChamberColumn, loadItem);

            auto* volumeItem = new QTableWidgetItem(
                pressureMode
                    ? QString::number(option->initialGaugePressure * kPaPerPa, 'g', 5)
                    : QString::number(option->currentVolume, 'g', 5));
            volumeItem->setData(Qt::UserRole,
                                pressureMode ? option->initialGaugePressure : option->currentVolume);
            volumeItem->setToolTip(pressureMode
                                       ? QStringLiteral("Δp = %1 kPa").arg(option->initialGaugePressure * kPaPerPa, 0, 'g', 12)
                                       : QStringLiteral("V = %1 m3").arg(option->currentVolume, 0, 'g', 12));
            volumeItem->setTextAlignment(Qt::AlignRight | Qt::AlignVCenter);
            volumeItem->setFlags(volumeItem->flags() & ~Qt::ItemIsEditable);
            elementTable_->setItem(row, CurrentVolumeColumn, volumeItem);

            if (pressureMode) {
                setSpinValueInCell(row, StartVolumeDeltaColumn, range.startGaugePressure * kPaPerPa);
                setSpinValueInCell(row, EndVolumeDeltaColumn, range.endGaugePressure * kPaPerPa);
            } else {
                setSpinValueInCell(row, StartVolumeDeltaColumn, range.startVolumeDelta);
                setSpinValueInCell(row, EndVolumeDeltaColumn, range.endVolumeDelta);
            }
            const int defaultEndStep = std::clamp(drivenOptions_.stepCount, 2, kMaxDrivenStep);
            const int startStep = std::clamp(range.startStep <= 0 ? 1 : range.startStep, 1, kMaxDrivenStep);
            const int endStep = std::clamp(range.endStep <= 0 ? defaultEndStep : range.endStep,
                                           startStep,
                                           kMaxDrivenStep);
            setStepValueInCell(row, InflationStartStepColumn, startStep);
            setStepValueInCell(row, InflationEndStepColumn, endStep);
            insertedKeys.insert(key);
        }
        elementTable_->blockSignals(false);
        syncElementHint();
        return;
    }

    if (jointMode) {
        for (const gt::analysis::DrivenJointDriveRange& range : drivenOptions_.drivenJointRanges) {
            if (range.constraintId <= 0 || insertedKeys.contains(QString::number(range.constraintId))) {
                continue;
            }
            const JointOption* option = jointOptionById(range.constraintId);
            if (option == nullptr) {
                continue;
            }
            const int row = elementTable_->rowCount();
            elementTable_->insertRow(row);

            const QString displayLabel =
                option->shortLabel.isEmpty() ? QStringLiteral("J%1").arg(range.constraintId) : option->shortLabel;
            auto* jointItem = new QTableWidgetItem(displayLabel);
            jointItem->setData(Qt::UserRole, range.constraintId);
            jointItem->setToolTip(option->label);
            jointItem->setFlags(jointItem->flags() & ~Qt::ItemIsEditable);
            elementTable_->setItem(row, JointColumn, jointItem);

            const QString coordinate = range.coordinate.trimmed().toLower();
            const QString kindLabel =
                coordinate == QStringLiteral("angle") ? QStringLiteral("角度(rad)") : QStringLiteral("位移");
            auto* kindItem = new QTableWidgetItem(kindLabel);
            kindItem->setData(Qt::UserRole, coordinate);
            kindItem->setFlags(kindItem->flags() & ~Qt::ItemIsEditable);
            elementTable_->setItem(row, JointKindColumn, kindItem);

            setSpinValueInCell(row, JointStartValueColumn, range.startValue);
            setSpinValueInCell(row, JointEndValueColumn, range.endValue);
            const int defaultEndStep = inferredJointDrivenStepCount(drivenOptions_.drivenJointRanges,
                                                                    drivenOptions_.stepCount);
            const int startStep = std::clamp(range.startStep <= 0 ? 1 : range.startStep, 1, kMaxDrivenStep);
            const int endStep = std::clamp(range.endStep <= 0 ? defaultEndStep : range.endStep,
                                           startStep,
                                           kMaxDrivenStep);
            setStepValueInCell(row, JointStartStepColumn, startStep);
            setStepValueInCell(row, JointEndStepColumn, endStep);
            insertedKeys.insert(QString::number(range.constraintId));
        }
        elementTable_->blockSignals(false);
        syncElementHint();
        return;
    }

    if (supportMode) {
        for (const gt::analysis::DrivenSupportDriveRange& range : drivenOptions_.drivenSupportRanges) {
            if (range.constraintId <= 0 || insertedKeys.contains(QString::number(range.constraintId))) {
                continue;
            }
            const SupportOption* option = supportOptionById(range.constraintId);
            if (option == nullptr) {
                continue;
            }
            const int row = elementTable_->rowCount();
            elementTable_->insertRow(row);

            const QString displayLabel =
                option->shortLabel.isEmpty() ? QStringLiteral("S%1").arg(range.constraintId) : option->shortLabel;
            auto* supportItem = new QTableWidgetItem(displayLabel);
            supportItem->setData(Qt::UserRole, range.constraintId);
            supportItem->setToolTip(option->label);
            supportItem->setFlags(supportItem->flags() & ~Qt::ItemIsEditable);
            elementTable_->setItem(row, SupportColumn, supportItem);

            // 支座约束了哪个方向，哪一格才能填位移；没约束的方向保持自由，格子置零禁用。
            const double displacementComponents[3] = {range.displacement.x(),
                                                      range.displacement.y(),
                                                      range.displacement.z()};
            for (int dof = 0; dof < 3; ++dof) {
                const bool fixedBySupport = option->fixedTranslations[static_cast<std::size_t>(dof)];
                setSpinValueInCell(row,
                                   SupportDispXColumn + dof,
                                   fixedBySupport ? displacementComponents[dof] : 0.0);
                if (auto* edit = qobject_cast<QLineEdit*>(
                        elementTable_->cellWidget(row, SupportDispXColumn + dof))) {
                    if (fixedBySupport) {
                        edit->setToolTip(QCoreApplication::translate("CGCS", "支座约束了该方向，填该方向的目标位移。"));
                    } else {
                        edit->setEnabled(false);
                        edit->setToolTip(QCoreApplication::translate("CGCS", "支座未约束该方向，该方向保持自由，不能施加位移。"));
                    }
                }
            }
            const int defaultEndStep = inferredSupportDrivenStepCount(drivenOptions_.drivenSupportRanges,
                                                                      drivenOptions_.stepCount);
            const int startStep = std::clamp(range.startStep <= 0 ? 1 : range.startStep, 1, kMaxSupportStep);
            const int endStep = std::clamp(range.endStep <= 0 ? defaultEndStep : range.endStep,
                                           startStep,
                                           kMaxSupportStep);
            setStepValueInCell(row, SupportStartStepColumn, startStep);
            setStepValueInCell(row, SupportEndStepColumn, endStep);
            insertedKeys.insert(QString::number(range.constraintId));
        }
        elementTable_->blockSignals(false);
        syncElementHint();
        return;
    }

    if (lineGroups_.empty()) {
        lineGroups_.push_back(defaultLineGroup());
    }
    currentLineGroup_ = std::clamp(currentLineGroup_, 0, static_cast<int>(lineGroups_.size()) - 1);
    elementTable_->setRowCount(static_cast<int>(lineGroups_.size()));
    for (int row = 0; row < static_cast<int>(lineGroups_.size()); ++row) {
        const LineDriveGroup& group = lineGroups_[static_cast<std::size_t>(row)];
        auto* groupItem = new QTableWidgetItem(QStringLiteral("D%1").arg(row + 1));
        groupItem->setData(Qt::UserRole, row);
        groupItem->setData(kLineGroupRowRole, true);
        groupItem->setFlags(groupItem->flags() & ~Qt::ItemIsEditable);
        elementTable_->setItem(row, ElementColumn, groupItem);

        auto* countItem = new QTableWidgetItem();
        countItem->setTextAlignment(Qt::AlignRight | Qt::AlignVCenter);
        countItem->setFlags(countItem->flags() & ~Qt::ItemIsEditable);
        elementTable_->setItem(row, MemberCountColumn, countItem);

        setSpinValueInCell(row, StartDeltaColumn, group.startDelta);
        setSpinValueInCell(row, EndDeltaColumn, group.endDelta);
        setStepValueInCell(row, StartStepColumn, group.startStep);
        setStepValueInCell(row, EndStepColumn, group.endStep);
    }
    updateLineGroupCountCells();
    elementTable_->selectRow(currentLineGroup_);
    elementTable_->blockSignals(false);
    rebuildMemberList();
    syncElementHint();
}

void DrivenSimulationTaskDialog::handleElementTableSelectionChanged() {
    if (drivenOptions_.driverMode == QStringLiteral("line")
        && elementTable_ != nullptr
        && elementTable_->selectionModel() != nullptr) {
        int row = elementTable_->currentRow();
        if (row < 0 || !elementTable_->selectionModel()->isRowSelected(row, QModelIndex())) {
            const QModelIndexList selectedRows = elementTable_->selectionModel()->selectedRows();
            row = selectedRows.isEmpty() ? -1 : selectedRows.front().row();
        }
        QTableWidgetItem* item = row >= 0 ? elementTable_->item(row, ElementColumn) : nullptr;
        if (item != nullptr && item->data(kLineGroupRowRole).toBool()) {
            const int groupIndex = item->data(Qt::UserRole).toInt();
            if (groupIndex != currentLineGroup_
                && groupIndex >= 0
                && groupIndex < static_cast<int>(lineGroups_.size())) {
                currentLineGroup_ = groupIndex;
                rebuildMemberList();
            }
        }
    }
    syncElementHint();
}

void DrivenSimulationTaskDialog::rebuildLineGroupsFromRanges() {
    lineGroups_.clear();
    currentLineGroup_ = 0;
    const int fallbackEndStep =
        inferredDrivenStepCount(drivenOptions_.drivenElementRanges, drivenOptions_.stepCount);
    QSet<QString> groupedKeys;
    for (const gt::analysis::DrivenElementDriveRange& range : drivenOptions_.drivenElementRanges) {
        const int segmentIndex = std::max(0, range.segmentIndex);
        const QString key = drivenRangeKey(range.elementId, segmentIndex);
        if (range.elementId <= 0 || groupedKeys.contains(key)) {
            continue;
        }
        const int startStep = std::clamp(range.startStep <= 0 ? 1 : range.startStep, 1, kMaxDrivenStep);
        const int endStep = std::clamp(range.endStep <= 0 ? fallbackEndStep : range.endStep,
                                       startStep,
                                       kMaxDrivenStep);
        auto groupIt = std::find_if(lineGroups_.begin(),
                                    lineGroups_.end(),
                                    [&range, startStep, endStep](const LineDriveGroup& group) {
                                        return group.startDelta == range.startDelta
                                               && group.endDelta == range.endDelta
                                               && group.startStep == startStep
                                               && group.endStep == endStep;
                                    });
        if (groupIt == lineGroups_.end()) {
            LineDriveGroup group;
            group.startDelta = range.startDelta;
            group.endDelta = range.endDelta;
            group.startStep = startStep;
            group.endStep = endStep;
            lineGroups_.push_back(group);
            groupIt = std::prev(lineGroups_.end());
        }
        groupIt->members.emplace_back(range.elementId, segmentIndex);
        groupedKeys.insert(key);
    }
    if (lineGroups_.empty()) {
        lineGroups_.push_back(defaultLineGroup());
    }
}

DrivenSimulationTaskDialog::LineDriveGroup DrivenSimulationTaskDialog::defaultLineGroup() const {
    LineDriveGroup group;
    group.startStep = 1;
    group.endStep = std::clamp(drivenOptions_.stepCount, 2, kMaxDrivenStep);
    return group;
}

void DrivenSimulationTaskDialog::captureLineGroupParams() {
    if (elementTable_ == nullptr) {
        return;
    }
    for (int row = 0; row < elementTable_->rowCount(); ++row) {
        QTableWidgetItem* item = elementTable_->item(row, ElementColumn);
        if (item == nullptr || !item->data(kLineGroupRowRole).toBool()) {
            continue;
        }
        const int groupIndex = item->data(Qt::UserRole).toInt();
        if (groupIndex < 0 || groupIndex >= static_cast<int>(lineGroups_.size())) {
            continue;
        }
        LineDriveGroup& group = lineGroups_[static_cast<std::size_t>(groupIndex)];
        group.startDelta = spinValueFromCell(row, StartDeltaColumn, group.startDelta);
        group.endDelta = spinValueFromCell(row, EndDeltaColumn, group.endDelta);
        group.startStep = std::clamp(stepValueFromCell(row, StartStepColumn, group.startStep), 1, kMaxDrivenStep);
        group.endStep = std::clamp(stepValueFromCell(row, EndStepColumn, group.endStep),
                                   group.startStep,
                                   kMaxDrivenStep);
    }
}

void DrivenSimulationTaskDialog::addLineGroup() {
    if (drivenOptions_.driverMode != QStringLiteral("line")) {
        return;
    }
    captureLineGroupParams();
    LineDriveGroup group = defaultLineGroup();
    if (currentLineGroup_ >= 0 && currentLineGroup_ < static_cast<int>(lineGroups_.size())) {
        group.startStep = lineGroups_[static_cast<std::size_t>(currentLineGroup_)].startStep;
        group.endStep = lineGroups_[static_cast<std::size_t>(currentLineGroup_)].endStep;
    }
    lineGroups_.push_back(group);
    currentLineGroup_ = static_cast<int>(lineGroups_.size()) - 1;
    rebuildElementTable();
}

void DrivenSimulationTaskDialog::rebuildMemberList() {
    if (memberList_ == nullptr) {
        return;
    }
    const bool validGroup = currentLineGroup_ >= 0 && currentLineGroup_ < static_cast<int>(lineGroups_.size());
    memberList_->blockSignals(true);
    memberList_->clear();
    if (validGroup) {
        for (const auto& member : lineGroups_[static_cast<std::size_t>(currentLineGroup_)].members) {
            const ElementOption* option = lineMemberOption(member.first, member.second);
            if (option == nullptr) {
                continue;
            }
            const QString displayLabel =
                !option->shortLabel.isEmpty()
                    ? option->shortLabel
                    : (member.second > 0 ? QStringLiteral("E%1-S%2").arg(member.first).arg(member.second)
                                         : QStringLiteral("E%1").arg(member.first));
            auto* item = new QListWidgetItem(displayLabel, memberList_);
            item->setData(Qt::UserRole, member.first);
            item->setData(Qt::UserRole + 1, member.second);
            item->setToolTip(option->label);
        }
    }
    memberList_->blockSignals(false);
    if (memberTitleLabel_ != nullptr) {
        memberTitleLabel_->setText(validGroup ? QCoreApplication::translate("CGCS", "D%1 单元").arg(currentLineGroup_ + 1)
                                              : QCoreApplication::translate("CGCS", "单元"));
    }
}

void DrivenSimulationTaskDialog::updateLineGroupCountCells() {
    if (elementTable_ == nullptr) {
        return;
    }
    for (int row = 0; row < elementTable_->rowCount(); ++row) {
        QTableWidgetItem* groupItem = elementTable_->item(row, ElementColumn);
        QTableWidgetItem* countItem = elementTable_->item(row, MemberCountColumn);
        if (groupItem == nullptr || countItem == nullptr || !groupItem->data(kLineGroupRowRole).toBool()) {
            continue;
        }
        const int groupIndex = groupItem->data(Qt::UserRole).toInt();
        if (groupIndex < 0 || groupIndex >= static_cast<int>(lineGroups_.size())) {
            continue;
        }
        QStringList labels;
        int count = 0;
        for (const auto& member : lineGroups_[static_cast<std::size_t>(groupIndex)].members) {
            const ElementOption* option = lineMemberOption(member.first, member.second);
            if (option == nullptr) {
                continue;
            }
            ++count;
            if (labels.size() < 40) {
                labels.push_back(option->shortLabel.isEmpty() ? QStringLiteral("E%1").arg(member.first)
                                                              : option->shortLabel);
            }
        }
        countItem->setText(QString::number(count));
        countItem->setToolTip(count > labels.size() ? labels.join(QStringLiteral(", ")) + QStringLiteral(", …")
                                                    : labels.join(QStringLiteral(", ")));
    }
}

void DrivenSimulationTaskDialog::removeSelectedMembers() {
    if (memberList_ == nullptr
        || currentLineGroup_ < 0
        || currentLineGroup_ >= static_cast<int>(lineGroups_.size())) {
        return;
    }
    QSet<QString> removeKeys;
    for (const QListWidgetItem* item : memberList_->selectedItems()) {
        removeKeys.insert(drivenRangeKey(item->data(Qt::UserRole).toInt(),
                                         std::max(0, item->data(Qt::UserRole + 1).toInt())));
    }
    if (removeKeys.isEmpty()) {
        return;
    }
    std::erase_if(lineGroups_[static_cast<std::size_t>(currentLineGroup_)].members,
                  [&removeKeys](const std::pair<int, int>& member) {
                      return removeKeys.contains(drivenRangeKey(member.first, member.second));
                  });
    updateLineGroupCountCells();
    rebuildMemberList();
    syncElementHint();
}

const DrivenSimulationTaskDialog::ElementOption* DrivenSimulationTaskDialog::lineMemberOption(
    int elementId,
    int segmentIndex) const {
    const ElementOption* option = elementOptionByKey(elementId, segmentIndex);
    if (option == nullptr && segmentIndex > 0) {
        option = elementOptionById(elementId);
    }
    return option;
}

void DrivenSimulationTaskDialog::syncElementHint() {
    if (elementHintLabel_ == nullptr || elementTable_ == nullptr) {
        return;
    }

    if (elementTable_->rowCount() <= 0) {
        elementHintLabel_->setText(drivenOptions_.driverMode == QStringLiteral("air")
                                       ? QCoreApplication::translate("CGCS", "0 个气室")
                                       : (drivenOptions_.driverMode == QStringLiteral("joint")
                                              ? QCoreApplication::translate("CGCS", "0 个关节")
                                              : (drivenOptions_.driverMode == QStringLiteral("support")
                                                     ? QStringLiteral("0 个支座")
                                                     : QStringLiteral("0 elements selected"))));
        emit drivenElementSelectionPreviewRequested({});
        return;
    }

    if (drivenOptions_.driverMode == QStringLiteral("air")) {
        const int selectedCount =
            elementTable_->selectionModel() != nullptr
                ? elementTable_->selectionModel()->selectedRows().size()
                : 0;
        elementHintLabel_->setText(QCoreApplication::translate("CGCS", "%1 个气室%2")
                                       .arg(elementTable_->rowCount())
                                       .arg(selectedCount > 0
                                                ? QCoreApplication::translate("CGCS", " | 已选择 %1 个").arg(selectedCount)
                                                : QString()));
        QVector<PreviewTarget> chamberTargets;
        QSet<int> rows;
        if (elementTable_->selectionModel() != nullptr) {
            const QModelIndexList selectedRows = elementTable_->selectionModel()->selectedRows();
            for (const QModelIndex& index : selectedRows) {
                rows.insert(index.row());
            }
        }
        chamberTargets.reserve(rows.size());
        for (int row : rows) {
            QTableWidgetItem* item = elementTable_->item(row, InflationChamberColumn);
            if (item == nullptr) {
                continue;
            }
            const int chamberId = item->data(Qt::UserRole).toInt();
            const InflationLoadOption* option = inflationLoadOptionById(chamberId);
            if (option == nullptr) {
                continue;
            }
            PreviewTarget target;
            target.elementId = -chamberId;
            target.membraneElementIds = option->targetMembraneElementIds;
            target.closureMode =
                option->closureMode == QStringLiteral("auto_planar_cap")
                    ? gt::model::InflationClosureMode::AutoPlanarCap
                    : gt::model::InflationClosureMode::ClosedSurface;
            target.label = option->shortLabel;
            chamberTargets.push_back(target);
        }
        emit drivenElementSelectionPreviewRequested(chamberTargets);
        return;
    }

    if (drivenOptions_.driverMode == QStringLiteral("joint")) {
        const int selectedCount =
            elementTable_->selectionModel() != nullptr
                ? elementTable_->selectionModel()->selectedRows().size()
                : 0;
        elementHintLabel_->setText(QCoreApplication::translate("CGCS", "%1 个关节%2")
                                       .arg(elementTable_->rowCount())
                                       .arg(selectedCount > 0
                                                ? QCoreApplication::translate("CGCS", " | 已选择 %1 个").arg(selectedCount)
                                                : QString()));
        QSet<int> rows;
        if (elementTable_->selectionModel() != nullptr) {
            const QModelIndexList selectedRows = elementTable_->selectionModel()->selectedRows();
            for (const QModelIndex& index : selectedRows) {
                rows.insert(index.row());
            }
        }
        QVector<PreviewTarget> jointTargets;
        jointTargets.reserve(rows.size());
        QSet<int> seenConstraintIds;
        for (int row : rows) {
            QTableWidgetItem* item = elementTable_->item(row, JointColumn);
            if (item == nullptr) {
                continue;
            }
            const int constraintId = item->data(Qt::UserRole).toInt();
            if (constraintId <= 0 || seenConstraintIds.contains(constraintId)) {
                continue;
            }
            const JointOption* option = jointOptionById(constraintId);
            PreviewTarget target;
            target.constraintId = constraintId;
            target.label = option != nullptr && !option->shortLabel.isEmpty()
                               ? option->shortLabel
                               : QStringLiteral("J%1").arg(constraintId);
            target.driveDelta =
                spinValueFromCell(row, JointEndValueColumn, 0.0)
                - spinValueFromCell(row, JointStartValueColumn, 0.0);
            jointTargets.push_back(target);
            seenConstraintIds.insert(constraintId);
        }
        emit drivenElementSelectionPreviewRequested(jointTargets);
        return;
    }

    if (drivenOptions_.driverMode == QStringLiteral("support")) {
        const int selectedCount =
            elementTable_->selectionModel() != nullptr
                ? elementTable_->selectionModel()->selectedRows().size()
                : 0;
        elementHintLabel_->setText(QCoreApplication::translate("CGCS", "%1 个支座%2")
                                       .arg(elementTable_->rowCount())
                                       .arg(selectedCount > 0
                                                ? QCoreApplication::translate("CGCS", " | 已选择 %1 个").arg(selectedCount)
                                                : QString()));
        QSet<int> rows;
        if (elementTable_->selectionModel() != nullptr) {
            const QModelIndexList selectedRows = elementTable_->selectionModel()->selectedRows();
            for (const QModelIndex& index : selectedRows) {
                rows.insert(index.row());
            }
        }
        QVector<PreviewTarget> supportTargets;
        supportTargets.reserve(rows.size());
        QSet<int> seenConstraintIds;
        for (int row : rows) {
            QTableWidgetItem* item = elementTable_->item(row, SupportColumn);
            if (item == nullptr) {
                continue;
            }
            const int constraintId = item->data(Qt::UserRole).toInt();
            if (constraintId <= 0 || seenConstraintIds.contains(constraintId)) {
                continue;
            }
            const SupportOption* option = supportOptionById(constraintId);
            PreviewTarget target;
            target.constraintId = constraintId;
            target.label = option != nullptr && !option->shortLabel.isEmpty()
                               ? option->shortLabel
                               : QStringLiteral("S%1").arg(constraintId);
            target.driveDelta =
                gt::math::Vector3(spinValueFromCell(row, SupportDispXColumn, 0.0),
                                  spinValueFromCell(row, SupportDispYColumn, 0.0),
                                  spinValueFromCell(row, SupportDispZColumn, 0.0))
                    .norm();
            supportTargets.push_back(target);
            seenConstraintIds.insert(constraintId);
        }
        emit drivenElementSelectionPreviewRequested(supportTargets);
        return;
    }

    // 线驱动：单元列表里选了就只显示这些单元，否则显示当前驱动组的全部单元。
    const double delta = spinValueFromCell(currentLineGroup_, EndDeltaColumn, 0.0)
                         - spinValueFromCell(currentLineGroup_, StartDeltaColumn, 0.0);
    QVector<PreviewTarget> selectedTargets;
    QSet<QString> previewKeys;
    auto addPreviewTarget = [&](int elementId, int segmentIndex) {
        segmentIndex = std::max(0, segmentIndex);
        const QString key = drivenRangeKey(elementId, segmentIndex);
        if (elementId > 0 && !previewKeys.contains(key)) {
            PreviewTarget target;
            target.elementId = elementId;
            target.segmentIndex = segmentIndex;
            target.driveDelta = delta;
            target.label = segmentIndex > 0 ? QStringLiteral("E%1-S%2").arg(elementId).arg(segmentIndex)
                                            : QStringLiteral("E%1").arg(elementId);
            selectedTargets.push_back(target);
            previewKeys.insert(key);
        }
    };
    if (memberList_ != nullptr) {
        for (const QListWidgetItem* item : memberList_->selectedItems()) {
            addPreviewTarget(item->data(Qt::UserRole).toInt(), item->data(Qt::UserRole + 1).toInt());
        }
    }
    int groupMemberCount = 0;
    if (currentLineGroup_ >= 0 && currentLineGroup_ < static_cast<int>(lineGroups_.size())) {
        const bool memberSelection = !selectedTargets.isEmpty();
        for (const auto& member : lineGroups_[static_cast<std::size_t>(currentLineGroup_)].members) {
            if (lineMemberOption(member.first, member.second) == nullptr) {
                continue;
            }
            ++groupMemberCount;
            if (!memberSelection) {
                addPreviewTarget(member.first, member.second);
            }
        }
    }
    elementHintLabel_->setText(QStringLiteral("D%1 | %2 elements")
                                   .arg(currentLineGroup_ + 1)
                                   .arg(groupMemberCount));
    if (selectedTargets.size() == 1) {
        auto& label = selectedTargets.front().label;
        label = QStringLiteral("D%1 · %2").arg(currentLineGroup_ + 1).arg(label);
    }
    emit drivenElementSelectionPreviewRequested(selectedTargets);
}

void DrivenSimulationTaskDialog::removeSelectedElements() {
    if (elementTable_ == nullptr || elementTable_->selectionModel() == nullptr) {
        return;
    }

    // 线驱动：删除选中的驱动组（连同组内单元），至少保留一个空组。
    if (drivenOptions_.driverMode == QStringLiteral("line")) {
        captureLineGroupParams();
        std::vector<int> removeGroups;
        for (const QModelIndex& index : elementTable_->selectionModel()->selectedRows()) {
            QTableWidgetItem* item = elementTable_->item(index.row(), ElementColumn);
            if (item == nullptr || !item->data(kLineGroupRowRole).toBool()) {
                continue;
            }
            const int groupIndex = item->data(Qt::UserRole).toInt();
            if (groupIndex >= 0 && groupIndex < static_cast<int>(lineGroups_.size())) {
                removeGroups.push_back(groupIndex);
            }
        }
        if (removeGroups.empty()) {
            return;
        }
        std::sort(removeGroups.begin(), removeGroups.end());
        removeGroups.erase(std::unique(removeGroups.begin(), removeGroups.end()), removeGroups.end());
        for (auto it = removeGroups.rbegin(); it != removeGroups.rend(); ++it) {
            lineGroups_.erase(lineGroups_.begin() + *it);
        }
        if (lineGroups_.empty()) {
            lineGroups_.push_back(defaultLineGroup());
        }
        currentLineGroup_ = std::clamp(removeGroups.front(), 0, static_cast<int>(lineGroups_.size()) - 1);
        rebuildElementTable();
        return;
    }

    QSet<QString> removeKeys;
    const QModelIndexList selectedRows = elementTable_->selectionModel()->selectedRows();
    for (const QModelIndex& index : selectedRows) {
        const bool airMode = drivenOptions_.driverMode == QStringLiteral("air");
        const bool jointMode = drivenOptions_.driverMode == QStringLiteral("joint");
        const bool supportMode = drivenOptions_.driverMode == QStringLiteral("support");
        QTableWidgetItem* item = elementTable_->item(index.row(),
                                                     airMode ? InflationChamberColumn
                                                             : (jointMode ? JointColumn
                                                                          : (supportMode ? SupportColumn
                                                                                         : ElementColumn)));
        if (item == nullptr) {
            continue;
        }
        if (airMode) {
            const int chamberId = item->data(Qt::UserRole).toInt();
            if (chamberId > 0) {
                gt::analysis::DrivenInflationDriveRange range;
                range.chamberId = chamberId;
                if (const InflationLoadOption* option = inflationLoadOptionById(chamberId)) {
                    range.targetMembraneElementIds = option->targetMembraneElementIds;
                }
                removeKeys.insert(drivenInflationRangeKey(range));
            }
        } else if (jointMode || supportMode) {
            const int constraintId = item->data(Qt::UserRole).toInt();
            if (constraintId > 0) {
                removeKeys.insert(QString::number(constraintId));
            }
        }
    }
    if (removeKeys.isEmpty()) {
        return;
    }

    if (drivenOptions_.driverMode == QStringLiteral("air")) {
        drivenOptions_.drivenInflationRanges.erase(
            std::remove_if(drivenOptions_.drivenInflationRanges.begin(),
                           drivenOptions_.drivenInflationRanges.end(),
                           [&removeKeys](const gt::analysis::DrivenInflationDriveRange& range) {
                               return removeKeys.contains(QStringLiteral("mem:%1")
                                                              .arg(membraneElementSetKey(range.targetMembraneElementIds)))
                                      || removeKeys.contains(QStringLiteral("chamber:%1")
                                                                 .arg(range.chamberId > 0
                                                                          ? range.chamberId
                                                                          : range.loadId));
                           }),
            drivenOptions_.drivenInflationRanges.end());
        rebuildElementTable();
        return;
    }

    if (drivenOptions_.driverMode == QStringLiteral("joint")) {
        drivenOptions_.drivenJointRanges.erase(
            std::remove_if(drivenOptions_.drivenJointRanges.begin(),
                           drivenOptions_.drivenJointRanges.end(),
                           [&removeKeys](const gt::analysis::DrivenJointDriveRange& range) {
                               return removeKeys.contains(QString::number(range.constraintId));
                           }),
            drivenOptions_.drivenJointRanges.end());
        rebuildElementTable();
        return;
    }

    drivenOptions_.drivenSupportRanges.erase(
        std::remove_if(drivenOptions_.drivenSupportRanges.begin(),
                       drivenOptions_.drivenSupportRanges.end(),
                       [&removeKeys](const gt::analysis::DrivenSupportDriveRange& range) {
                           return removeKeys.contains(QString::number(range.constraintId));
                       }),
        drivenOptions_.drivenSupportRanges.end());
    rebuildElementTable();
}

void DrivenSimulationTaskDialog::rebuildLoadGroupList() {
    if (loadGroupList_ == nullptr) {
        return;
    }

    loadGroupList_->clear();
    for (const LoadGroupOption& group : loadGroups_) {
        const bool selfWeight =
            group.name.trimmed().compare(QStringLiteral("self-weight"), Qt::CaseInsensitive) == 0;
        auto* item = new QListWidgetItem(
            selfWeight
                ? QCoreApplication::translate("CGCS", "自重（自动）")
                : (group.autoGenerated ? QCoreApplication::translate("CGCS", "%1（自动）").arg(group.name) : group.name),
            loadGroupList_);
        item->setFlags(item->flags() | Qt::ItemIsUserCheckable);
        item->setData(Qt::UserRole, group.id);
        const bool checked =
            std::find(drivenOptions_.activeLoadGroupIds.begin(),
                      drivenOptions_.activeLoadGroupIds.end(),
                      group.id) != drivenOptions_.activeLoadGroupIds.end();
        item->setCheckState(checked ? Qt::Checked : Qt::Unchecked);
    }

    if (loadGroups_.empty()) {
        auto* item = new QListWidgetItem(QStringLiteral("No load groups available"), loadGroupList_);
        item->setFlags(Qt::NoItemFlags);
    }
}

void DrivenSimulationTaskDialog::captureCurrentTableState(const QString& airDriveMode) {
    if (elementTable_ == nullptr || elementTable_->rowCount() <= 0) {
        return;
    }
    if (drivenOptions_.driverMode == QStringLiteral("air")) {
        const QVector<gt::analysis::DrivenInflationDriveRange> ranges =
            tableDrivenInflationRangesForMode(airDriveMode);
        if (ranges.isEmpty()) {
            return;
        }
        drivenOptions_.drivenInflationRanges.clear();
        drivenOptions_.drivenInflationRanges.reserve(static_cast<std::size_t>(ranges.size()));
        int inferredStepCount = 0;
        for (const gt::analysis::DrivenInflationDriveRange& range : ranges) {
            drivenOptions_.drivenInflationRanges.push_back(range);
            inferredStepCount = std::max(inferredStepCount, range.startStep);
            inferredStepCount = std::max(inferredStepCount, range.endStep);
        }
        if (inferredStepCount > 0) {
            drivenOptions_.stepCount = std::clamp(inferredStepCount, 2, kMaxDrivenStep);
        }
        return;
    }

    if (drivenOptions_.driverMode == QStringLiteral("support")) {
        const QVector<gt::analysis::DrivenSupportDriveRange> ranges = tableDrivenSupportRanges();
        if (ranges.isEmpty()) {
            return;
        }
        drivenOptions_.drivenSupportRanges.clear();
        drivenOptions_.drivenSupportRanges.reserve(static_cast<std::size_t>(ranges.size()));
        int inferredSupportStepCount = 0;
        for (const gt::analysis::DrivenSupportDriveRange& range : ranges) {
            drivenOptions_.drivenSupportRanges.push_back(range);
            inferredSupportStepCount = std::max(inferredSupportStepCount, range.startStep);
            inferredSupportStepCount = std::max(inferredSupportStepCount, range.endStep);
        }
        if (inferredSupportStepCount > 0) {
            drivenOptions_.stepCount = std::clamp(inferredSupportStepCount, 2, kMaxSupportStep);
        }
        return;
    }

    if (drivenOptions_.driverMode == QStringLiteral("joint")) {
        const QVector<gt::analysis::DrivenJointDriveRange> ranges = tableDrivenJointRanges();
        if (ranges.isEmpty()) {
            return;
        }
        drivenOptions_.drivenJointRanges.clear();
        drivenOptions_.drivenJointRanges.reserve(static_cast<std::size_t>(ranges.size()));
        int inferredStepCount = 0;
        for (const gt::analysis::DrivenJointDriveRange& range : ranges) {
            drivenOptions_.drivenJointRanges.push_back(range);
            inferredStepCount = std::max(inferredStepCount, range.startStep);
            inferredStepCount = std::max(inferredStepCount, range.endStep);
        }
        if (inferredStepCount > 0) {
            drivenOptions_.stepCount = std::clamp(inferredStepCount, 2, kMaxDrivenStep);
        }
        return;
    }

    // 线驱动的组成员一直在 lineGroups_ 里，表格只承载各组的 ΔL 与起止步。
    captureLineGroupParams();
    int inferredStepCount = 0;
    for (const LineDriveGroup& group : lineGroups_) {
        inferredStepCount = std::max(inferredStepCount, group.endStep);
    }
    if (inferredStepCount > 0) {
        drivenOptions_.stepCount = std::clamp(inferredStepCount, 2, kMaxDrivenStep);
    }
}

std::vector<int> DrivenSimulationTaskDialog::checkedLoadGroupIds() const {
    std::vector<int> ids;
    if (loadGroupList_ == nullptr) {
        return ids;
    }

    for (int row = 0; row < loadGroupList_->count(); ++row) {
        QListWidgetItem* item = loadGroupList_->item(row);
        if (item == nullptr || !item->flags().testFlag(Qt::ItemIsUserCheckable)) {
            continue;
        }
        if (item->checkState() == Qt::Checked) {
            ids.push_back(item->data(Qt::UserRole).toInt());
        }
    }
    return ids;
}

void DrivenSimulationTaskDialog::syncDriverModeUi() {
    if (driverModeCombo_ != nullptr) {
        drivenOptions_.driverMode = driverModeCombo_->currentData().toString();
    }
    if (drivenOptions_.driverMode == QStringLiteral("joint")
        || drivenOptions_.driverMode == QStringLiteral("support")) {
        drivenOptions_.airDriveMode = QStringLiteral("volume_delta");
    } else if (drivenOptions_.driverMode != QStringLiteral("air")) {
        drivenOptions_.driverMode = QStringLiteral("line");
    } else if (drivenOptions_.airDriveMode != QStringLiteral("pressure")) {
        drivenOptions_.airDriveMode = QStringLiteral("volume_delta");
    }
    const bool airMode = drivenOptions_.driverMode == QStringLiteral("air");
    const bool jointMode = drivenOptions_.driverMode == QStringLiteral("joint");
    const bool supportMode = drivenOptions_.driverMode == QStringLiteral("support");
    const bool pressureMode = airMode && drivenOptions_.airDriveMode == QStringLiteral("pressure");
    if (airMode) {
        reconcileDrivenInflationRangesForAirMode();
    }
    if (volumeDriveCheck_ != nullptr && pressureDriveCheck_ != nullptr) {
        QSignalBlocker volumeBlocker(volumeDriveCheck_);
        QSignalBlocker pressureBlocker(pressureDriveCheck_);
        volumeDriveCheck_->setChecked(!pressureMode);
        pressureDriveCheck_->setChecked(pressureMode);
    }
    if (airDriveModeWidget_ != nullptr) {
        airDriveModeWidget_->setVisible(airMode);
    }
    // 线驱动：上表是驱动组（新建/删除），下方是当前组的单元号列表（拾取/移除）。
    const bool lineMode = !airMode && !jointMode && !supportMode;
    if (memberSection_ != nullptr) {
        memberSection_->setVisible(lineMode);
    }
    if (addGroupButton_ != nullptr) {
        addGroupButton_->setVisible(lineMode);
    }
    if (pickButton_ != nullptr) {
        pickButton_->setVisible(!lineMode);
    }
    if (removeButton_ != nullptr) {
        removeButton_->setText(lineMode ? QCoreApplication::translate("CGCS", "删除") : QCoreApplication::translate("CGCS", "移除"));
        removeButton_->setToolTip(lineMode ? QCoreApplication::translate("CGCS", "删除选中的驱动组") : QString());
    }
    if (elementTable_ != nullptr) {
        elementTable_->setMinimumHeight(gt::ui::dp(lineMode ? 110 : 170));
        elementTable_->setMaximumHeight(gt::ui::dp(lineMode ? 160 : 220));
    }
    // 索长驱动与位移加载都走分段摩擦求解；气压/关节驱动暂不支持摩擦。
    syncContactOptions();
    const bool frictionCapable = !airMode && !jointMode;
    if (pickButton_ != nullptr) {
        pickButton_->setEnabled(!airMode);
        pickButton_->setToolTip(airMode
                                    ? QCoreApplication::translate("CGCS", "空气驱动按气室选择，不需要拾取线单元。")
                                    : (jointMode
                                           ? QCoreApplication::translate("CGCS", "在视口中拾取转动副或棱柱副。")
                                           : (supportMode
                                                  ? QCoreApplication::translate("CGCS", "在视口中拾取要施加位移的支座。")
                                                  : QString())));
    }
    if (frictionEnabledCheck_ != nullptr) {
        frictionEnabledCheck_->setEnabled(frictionCapable);
        if (!frictionCapable) {
            frictionEnabledCheck_->setChecked(false);
        }
    }
    if (frictionMuSpin_ != nullptr) {
        frictionMuSpin_->setEnabled(frictionCapable && frictionEnabledCheck_ != nullptr && frictionEnabledCheck_->isChecked());
        frictionMuSpin_->setVisible(frictionCapable && frictionEnabledCheck_ != nullptr && frictionEnabledCheck_->isChecked());
    }
    if (frictionMuLabel_ != nullptr) {
        frictionMuLabel_->setEnabled(frictionCapable);
        frictionMuLabel_->setVisible(frictionCapable && frictionEnabledCheck_ != nullptr && frictionEnabledCheck_->isChecked());
    }
    rebuildElementTable();
}

bool DrivenSimulationTaskDialog::inflationOptionMatchesCurrentAirMode(
    const InflationLoadOption& option) const {
    return option.id > 0 && !option.targetMembraneElementIds.empty();
}

gt::analysis::DrivenInflationDriveRange DrivenSimulationTaskDialog::defaultInflationRangeForOption(
    const InflationLoadOption& option) const {
    gt::analysis::DrivenInflationDriveRange range;
    range.loadId = 0;
    range.chamberId = option.id;
    range.targetMembraneElementIds = option.targetMembraneElementIds;
    range.closureMode =
        option.closureMode == QStringLiteral("auto_planar_cap")
            ? gt::model::InflationClosureMode::AutoPlanarCap
            : gt::model::InflationClosureMode::ClosedSurface;
    range.externalPressure = option.externalPressure;
    range.gasTemperature = option.gasTemperature;
    range.volumeRegularization = option.volumeRegularization;
    range.reverseDirection = option.reverseDirection;
    range.startVolumeDelta = option.referenceVolumeDelta;
    range.endVolumeDelta = option.referenceVolumeDelta;
    range.startGaugePressure = option.initialGaugePressure;
    range.endGaugePressure = option.initialGaugePressure;
    range.startStep = 1;
    range.endStep = std::clamp(drivenOptions_.stepCount, 2, kMaxDrivenStep);
    return range;
}

void DrivenSimulationTaskDialog::reconcileDrivenInflationRangesForAirMode() {
    if (drivenOptions_.driverMode != QStringLiteral("air")) {
        return;
    }

    for (gt::analysis::DrivenInflationDriveRange& range : drivenOptions_.drivenInflationRanges) {
        const InflationLoadOption* option = inflationLoadOptionForRange(range);
        if (option == nullptr) {
            continue;
        }
        const double startVolumeDelta = range.startVolumeDelta;
        const double endVolumeDelta = range.endVolumeDelta;
        const double startGaugePressure = range.startGaugePressure;
        const double endGaugePressure = range.endGaugePressure;
        const int startStep = range.startStep;
        const int endStep = range.endStep;
        range = defaultInflationRangeForOption(*option);
        range.startVolumeDelta = startVolumeDelta;
        range.endVolumeDelta = endVolumeDelta;
        range.startGaugePressure = startGaugePressure;
        range.endGaugePressure = endGaugePressure;
        range.startStep = startStep;
        range.endStep = endStep;
    }

    drivenOptions_.drivenInflationRanges.erase(
        std::remove_if(drivenOptions_.drivenInflationRanges.begin(),
                       drivenOptions_.drivenInflationRanges.end(),
                       [this](const gt::analysis::DrivenInflationDriveRange& range) {
                           const InflationLoadOption* option = inflationLoadOptionForRange(range);
                           return option == nullptr || !inflationOptionMatchesCurrentAirMode(*option);
                       }),
        drivenOptions_.drivenInflationRanges.end());

    if (!drivenOptions_.drivenInflationRanges.empty()) {
        return;
    }

    const auto optionIt = std::find_if(inflationLoadOptions_.begin(),
                                       inflationLoadOptions_.end(),
                                       [this](const InflationLoadOption& option) {
                                           return inflationOptionMatchesCurrentAirMode(option);
                                       });
    if (optionIt != inflationLoadOptions_.end()) {
        drivenOptions_.drivenInflationRanges.push_back(defaultInflationRangeForOption(*optionIt));
    }
}

const DrivenSimulationTaskDialog::InflationLoadOption* DrivenSimulationTaskDialog::inflationLoadOptionForRange(
    const gt::analysis::DrivenInflationDriveRange& range) const {
    if (!range.targetMembraneElementIds.empty()) {
        const QString rangeKey = membraneElementSetKey(range.targetMembraneElementIds);
        for (const InflationLoadOption& option : inflationLoadOptions_) {
            if (membraneElementSetKey(option.targetMembraneElementIds) == rangeKey) {
                return &option;
            }
        }
    }
    const int chamberId = range.chamberId > 0 ? range.chamberId : range.loadId;
    return chamberId > 0 ? inflationLoadOptionById(chamberId) : nullptr;
}

QString DrivenSimulationTaskDialog::drivenInflationRangeKey(
    const gt::analysis::DrivenInflationDriveRange& range) const {
    const QString membraneKey = membraneElementSetKey(range.targetMembraneElementIds);
    if (!membraneKey.isEmpty()) {
        return QStringLiteral("mem:%1").arg(membraneKey);
    }
    const int chamberId = range.chamberId > 0 ? range.chamberId : range.loadId;
    return QStringLiteral("chamber:%1").arg(std::max(0, chamberId));
}

QVector<gt::analysis::DrivenElementDriveRange> DrivenSimulationTaskDialog::tableDrivenRanges() const {
    QVector<gt::analysis::DrivenElementDriveRange> ranges;
    if (elementTable_ == nullptr) {
        return ranges;
    }
    // 每个驱动组展开成组内各单元的一条驱动；组参数以表格里正在编辑的值为准。
    QSet<QString> seenKeys;
    for (int row = 0; row < elementTable_->rowCount(); ++row) {
        QTableWidgetItem* item = elementTable_->item(row, ElementColumn);
        if (item == nullptr || !item->data(kLineGroupRowRole).toBool()) {
            continue;
        }
        const int groupIndex = item->data(Qt::UserRole).toInt();
        if (groupIndex < 0 || groupIndex >= static_cast<int>(lineGroups_.size())) {
            continue;
        }
        const LineDriveGroup& group = lineGroups_[static_cast<std::size_t>(groupIndex)];
        gt::analysis::DrivenElementDriveRange range;
        range.startDelta = spinValueFromCell(row, StartDeltaColumn, group.startDelta);
        range.endDelta = spinValueFromCell(row, EndDeltaColumn, group.endDelta);
        range.startStep = std::clamp(stepValueFromCell(row, StartStepColumn, group.startStep), 1, kMaxDrivenStep);
        range.endStep = std::clamp(stepValueFromCell(row, EndStepColumn, group.endStep),
                                   range.startStep,
                                   kMaxDrivenStep);
        for (const auto& member : group.members) {
            const QString key = drivenRangeKey(member.first, member.second);
            if (member.first <= 0
                || seenKeys.contains(key)
                || lineMemberOption(member.first, member.second) == nullptr) {
                continue;
            }
            range.elementId = member.first;
            range.segmentIndex = member.second;
            ranges.push_back(range);
            seenKeys.insert(key);
        }
    }
    return ranges;
}

QVector<gt::analysis::DrivenInflationDriveRange> DrivenSimulationTaskDialog::tableDrivenInflationRanges() const {
    const QString mode =
        pressureDriveCheck_ != nullptr && pressureDriveCheck_->isChecked()
            ? QStringLiteral("pressure")
            : drivenOptions_.airDriveMode;
    return tableDrivenInflationRangesForMode(mode);
}

QVector<gt::analysis::DrivenInflationDriveRange> DrivenSimulationTaskDialog::tableDrivenInflationRangesForMode(
    const QString& airDriveMode) const {
    QVector<gt::analysis::DrivenInflationDriveRange> ranges;
    if (elementTable_ == nullptr) {
        return ranges;
    }
    const bool pressureAirMode = airDriveMode.trimmed().toLower() == QStringLiteral("pressure");
    QSet<QString> seenKeys;
    ranges.reserve(elementTable_->rowCount());
    for (int row = 0; row < elementTable_->rowCount(); ++row) {
        QTableWidgetItem* item = elementTable_->item(row, InflationChamberColumn);
        if (item == nullptr) {
            continue;
        }
        const int chamberId = item->data(Qt::UserRole).toInt();
        const InflationLoadOption* option = inflationLoadOptionById(chamberId);
        if (option == nullptr || !inflationOptionMatchesCurrentAirMode(*option)) {
            continue;
        }
        const QString key = QStringLiteral("mem:%1").arg(membraneElementSetKey(option->targetMembraneElementIds));
        if (chamberId <= 0 || seenKeys.contains(key)) {
            continue;
        }
        gt::analysis::DrivenInflationDriveRange range;
        range.loadId = 0;
        range.chamberId = chamberId;
        range.targetMembraneElementIds = option->targetMembraneElementIds;
        range.closureMode =
            option->closureMode == QStringLiteral("auto_planar_cap")
                ? gt::model::InflationClosureMode::AutoPlanarCap
                : gt::model::InflationClosureMode::ClosedSurface;
        range.externalPressure = option->externalPressure;
        range.gasTemperature = option->gasTemperature;
        range.volumeRegularization = option->volumeRegularization;
        range.reverseDirection = option->reverseDirection;
        if (pressureAirMode) {
            range.startGaugePressure = spinValueFromCell(row, StartVolumeDeltaColumn, 0.0) * paPerKpa;
            range.endGaugePressure = spinValueFromCell(row, EndVolumeDeltaColumn, 0.0) * paPerKpa;
            range.startVolumeDelta = option->referenceVolumeDelta;
            range.endVolumeDelta = option->referenceVolumeDelta;
        } else {
            range.startVolumeDelta = spinValueFromCell(row, StartVolumeDeltaColumn, 0.0);
            range.endVolumeDelta = spinValueFromCell(row, EndVolumeDeltaColumn, 0.0);
            range.startGaugePressure = option->initialGaugePressure;
            range.endGaugePressure = option->initialGaugePressure;
        }
        const int defaultEndStep = std::clamp(drivenOptions_.stepCount, 2, kMaxDrivenStep);
        range.startStep = std::clamp(stepValueFromCell(row, InflationStartStepColumn, 1), 1, kMaxDrivenStep);
        range.endStep = std::clamp(stepValueFromCell(row, InflationEndStepColumn, defaultEndStep),
                                   range.startStep,
                                   kMaxDrivenStep);
        ranges.push_back(range);
        seenKeys.insert(key);
    }
    return ranges;
}

QVector<gt::analysis::DrivenJointDriveRange> DrivenSimulationTaskDialog::tableDrivenJointRanges() const {
    QVector<gt::analysis::DrivenJointDriveRange> ranges;
    if (elementTable_ == nullptr) {
        return ranges;
    }
    QSet<int> seenIds;
    ranges.reserve(elementTable_->rowCount());
    for (int row = 0; row < elementTable_->rowCount(); ++row) {
        QTableWidgetItem* item = elementTable_->item(row, JointColumn);
        if (item == nullptr) {
            continue;
        }
        const int constraintId = item->data(Qt::UserRole).toInt();
        if (constraintId <= 0 || seenIds.contains(constraintId)) {
            continue;
        }
        const JointOption* option = jointOptionById(constraintId);
        if (option == nullptr) {
            continue;
        }
        gt::analysis::DrivenJointDriveRange range;
        range.constraintId = constraintId;
        range.jointType = option->type;
        range.coordinate = option->coordinate;
        range.startValue = spinValueFromCell(row, JointStartValueColumn, 0.0);
        range.endValue = spinValueFromCell(row, JointEndValueColumn, 0.0);
        if (std::abs(range.startValue) <= 1.0e-12 && std::abs(range.endValue) <= 1.0e-12) {
            seenIds.insert(constraintId);
            continue;
        }
        const int defaultEndStep = inferredJointDrivenStepCount(drivenOptions_.drivenJointRanges,
                                                                drivenOptions_.stepCount);
        range.startStep = std::clamp(stepValueFromCell(row, JointStartStepColumn, 1), 1, kMaxDrivenStep);
        range.endStep = std::clamp(stepValueFromCell(row, JointEndStepColumn, defaultEndStep),
                                   range.startStep,
                                   kMaxDrivenStep);
        ranges.push_back(range);
        seenIds.insert(constraintId);
    }
    return ranges;
}

const DrivenSimulationTaskDialog::ElementOption* DrivenSimulationTaskDialog::elementOptionById(int elementId) const {
    for (const ElementOption& option : elementOptions_) {
        if (option.id == elementId) {
            return &option;
        }
    }
    return nullptr;
}

const DrivenSimulationTaskDialog::ElementOption* DrivenSimulationTaskDialog::elementOptionByKey(
    int elementId,
    int segmentIndex) const {
    for (const ElementOption& option : elementOptions_) {
        if (option.id == elementId && option.segmentIndex == segmentIndex) {
            return &option;
        }
    }
    return nullptr;
}

const DrivenSimulationTaskDialog::InflationLoadOption* DrivenSimulationTaskDialog::inflationLoadOptionById(int loadId) const {
    for (const InflationLoadOption& option : inflationLoadOptions_) {
        if (option.id == loadId) {
            return &option;
        }
    }
    return nullptr;
}

const DrivenSimulationTaskDialog::JointOption* DrivenSimulationTaskDialog::jointOptionById(int constraintId) const {
    for (const JointOption& option : jointOptions_) {
        if (option.id == constraintId) {
            return &option;
        }
    }
    return nullptr;
}

const DrivenSimulationTaskDialog::SupportOption* DrivenSimulationTaskDialog::supportOptionById(
    int constraintId) const {
    for (const SupportOption& option : supportOptions_) {
        if (option.id == constraintId) {
            return &option;
        }
    }
    return nullptr;
}

QVector<gt::analysis::DrivenSupportDriveRange> DrivenSimulationTaskDialog::tableDrivenSupportRanges() const {
    QVector<gt::analysis::DrivenSupportDriveRange> ranges;
    if (elementTable_ == nullptr) {
        return ranges;
    }
    QSet<int> seenIds;
    ranges.reserve(elementTable_->rowCount());
    for (int row = 0; row < elementTable_->rowCount(); ++row) {
        QTableWidgetItem* item = elementTable_->item(row, SupportColumn);
        if (item == nullptr) {
            continue;
        }
        const int constraintId = item->data(Qt::UserRole).toInt();
        if (constraintId <= 0 || seenIds.contains(constraintId)) {
            continue;
        }
        gt::analysis::DrivenSupportDriveRange range;
        range.constraintId = constraintId;
        // 如实读回表格，不做有效性过滤：刚拾取的支座位移就是 0，在这里丢掉的话
        // "先拾取、再填位移"的中间状态会在任何一次表格重建时消失。
        range.displacement = gt::math::Vector3(spinValueFromCell(row, SupportDispXColumn, 0.0),
                                               spinValueFromCell(row, SupportDispYColumn, 0.0),
                                               spinValueFromCell(row, SupportDispZColumn, 0.0));
        const int defaultEndStep = inferredSupportDrivenStepCount(drivenOptions_.drivenSupportRanges,
                                                                  drivenOptions_.stepCount);
        range.startStep = std::clamp(stepValueFromCell(row, SupportStartStepColumn, 1), 1, kMaxSupportStep);
        range.endStep = std::clamp(stepValueFromCell(row, SupportEndStepColumn, defaultEndStep),
                                   range.startStep,
                                   kMaxSupportStep);
        ranges.push_back(range);
        seenIds.insert(constraintId);
    }
    return ranges;
}

double DrivenSimulationTaskDialog::spinValueFromCell(int row, int column, double fallback) const {
    if (elementTable_ == nullptr) {
        return fallback;
    }
    QWidget* widget = elementTable_->cellWidget(row, column);
    auto* edit = dynamic_cast<QLineEdit*>(widget);
    if (edit == nullptr) {
        return fallback;
    }
    bool ok = false;
    double value = QLocale().toDouble(edit->text().trimmed(), &ok);
    if (!ok) {
        value = edit->text().trimmed().toDouble(&ok);
    }
    return ok && std::isfinite(value) ? value : fallback;
}

void DrivenSimulationTaskDialog::setSpinValueInCell(int row, int column, double value) {
    if (elementTable_ == nullptr) {
        return;
    }
    auto* edit = new QLineEdit(elementTable_);
    auto* validator = new QDoubleValidator(-1.0e12, 1.0e12, 6, edit);
    validator->setNotation(QDoubleValidator::StandardNotation);
    edit->setValidator(validator);
    edit->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
    edit->setText(QString::number(std::isfinite(value) ? value : 0.0, 'g', 8));
    edit->setToolTip(QCoreApplication::translate("CGCS", "驱动目标值"));
    elementTable_->setCellWidget(row, column, edit);
    if (drivenOptions_.driverMode == QStringLiteral("line") || drivenOptions_.driverMode == QStringLiteral("joint")) {
        connect(edit, &QLineEdit::textChanged, this, [this, edit]() {
            if (edit->hasAcceptableInput() && !elementTable_->signalsBlocked()) {
                syncElementHint();
            }
        });
    }
}

int DrivenSimulationTaskDialog::stepValueFromCell(int row, int column, int fallback) const {
    if (elementTable_ == nullptr) {
        return fallback;
    }
    QWidget* widget = elementTable_->cellWidget(row, column);
    auto* spin = dynamic_cast<QSpinBox*>(widget);
    if (spin == nullptr) {
        return fallback;
    }
    return spin->value();
}

void DrivenSimulationTaskDialog::setStepValueInCell(int row, int column, int value) {
    if (elementTable_ == nullptr) {
        return;
    }
    auto* spin = new QSpinBox(elementTable_);
    const int maxStep = drivenOptions_.driverMode == "support" ? kMaxSupportStep : kMaxDrivenStep;
    spin->setRange(1, maxStep);
    spin->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
    spin->setButtonSymbols(QAbstractSpinBox::NoButtons);
    spin->setValue(std::clamp(value, 1, maxStep));
    spin->setToolTip(QCoreApplication::translate("CGCS", "驱动生效步范围"));
    elementTable_->setCellWidget(row, column, spin);

    const bool isStartStepColumn =
        column == StartStepColumn || column == InflationStartStepColumn || column == JointStartStepColumn
        || column == SupportStartStepColumn;
    const bool isEndStepColumn =
        column == EndStepColumn || column == InflationEndStepColumn || column == JointEndStepColumn
        || column == SupportEndStepColumn;
    if (isStartStepColumn) {
        connect(spin,
                QOverload<int>::of(&QSpinBox::valueChanged),
                this,
                [this, row](int startValue) {
                    if (elementTable_ == nullptr) {
                        return;
                    }
                    const bool airMode = drivenOptions_.driverMode == QStringLiteral("air");
                    const bool jointMode = drivenOptions_.driverMode == QStringLiteral("joint");
                    const bool supportMode = drivenOptions_.driverMode == QStringLiteral("support");
                    const int endColumn = airMode ? InflationEndStepColumn
                                                  : (jointMode ? JointEndStepColumn
                                                               : (supportMode ? SupportEndStepColumn
                                                                              : EndStepColumn));
                    auto* endSpin = dynamic_cast<QSpinBox*>(elementTable_->cellWidget(row, endColumn));
                    if (endSpin == nullptr) {
                        return;
                    }
                    QSignalBlocker blockEnd(endSpin);
                    endSpin->setMinimum(startValue);
                    if (endSpin->value() < startValue) {
                        endSpin->setValue(startValue);
                    }
                });
    } else if (isEndStepColumn) {
        connect(spin,
                QOverload<int>::of(&QSpinBox::valueChanged),
                this,
                [this, row](int endValue) {
                    if (elementTable_ == nullptr) {
                        return;
                    }
                    const bool airMode = drivenOptions_.driverMode == QStringLiteral("air");
                    const bool jointMode = drivenOptions_.driverMode == QStringLiteral("joint");
                    const bool supportMode = drivenOptions_.driverMode == QStringLiteral("support");
                    const int startColumn = airMode ? InflationStartStepColumn
                                                    : (jointMode ? JointStartStepColumn
                                                                 : (supportMode ? SupportStartStepColumn
                                                                                : StartStepColumn));
                    auto* startSpin = dynamic_cast<QSpinBox*>(elementTable_->cellWidget(row, startColumn));
                    if (startSpin == nullptr || startSpin->value() <= endValue) {
                        return;
                    }
                    QSignalBlocker blockStart(startSpin);
                    startSpin->setValue(endValue);
                });
    }
}
