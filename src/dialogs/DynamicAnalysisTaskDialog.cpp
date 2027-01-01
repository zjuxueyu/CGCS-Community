#include "ui/JointMotorEditor.h"
#include "ui/UiLanguage.h"
#include <QCoreApplication>
#include "dialogs/DynamicAnalysisTaskDialog.h"
#include "dialogs/ContactSettingsDialog.h"
#include "dialogs/JointDrivePanel.h"
#include "analysis/JointDriveTasks.h"

#include <algorithm>
#include <cmath>
#include <limits>

#include <QAbstractItemView>
#include <QCheckBox>
#include <QComboBox>
#include <QDialogButtonBox>
#include "analysis/MechanismSettings.h"
#include <QJsonDocument>
#include <QJsonArray>
#include <QRegularExpression>
#include <QSet>
#include <Eigen/Eigenvalues>
#include <QPlainTextEdit>
#include <QDoubleSpinBox>
#include <QFileDialog>
#include <QFileInfo>
#include <QFormLayout>
#include <QListView>
#include <QFrame>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QMessageBox>
#include <QHeaderView>
#include <QListWidget>
#include <QListWidgetItem>
#include <QPushButton>
#include <QScrollArea>
#include <QSignalBlocker>
#include <QSpinBox>
#include <QSplitter>
#include <QStackedWidget>
#include <QStandardItem>
#include <QStandardItemModel>
#include <QTableWidget>
#include <QTabWidget>
#include <QVBoxLayout>

#include "ui/UiHelpers.h"

namespace {

// 本弹窗的两列内容都装在 QScrollArea 里（断索/驱动/冲击表格自身也能滚），而 Qt 的
// QAbstractSpinBox/QComboBox 默认 focusPolicy 是 Qt::WheelFocus——鼠标只要划过就会被
// 滚轮改值。故一律用 gt::ui 的带滚轮守卫版本：未获焦点时忽略滚轮并让事件冒泡去滚面板。
QDoubleSpinBox* makeDoubleSpin(double minimum, double maximum, int decimals, double step) {
    auto* spin = new gt::ui::SmartDoubleSpinBox();
    spin->setRange(minimum, maximum);
    spin->setDecimals(decimals);
    spin->setSingleStep(step);
    return spin;
}

const char* const kDirLabels[3] = {"X 向", "Y 向", "Z 向"};

// GuiModel::ensureDefaultLoadGroup normalizes the generated group's name.
bool isSelfWeightGroup(const DynamicAnalysisTaskDialog::LoadGroupOption& group) {
    return group.name.trimmed().compare(QStringLiteral("self-weight"), Qt::CaseInsensitive) == 0;
}

// 用共享条目模型配置一个"选索单元"下拉：所有断索/驱动行复用同一 model（千级线单元下
// 避免每行重复插入上千项的构建卡顿），并选中 elementId。model 为空/无条目时退回单项。
void configureCableCombo(QComboBox* combo,
                         QStandardItemModel* model,
                         int elementId) {
    // 关键：默认 SizeAdjustPolicy=AdjustToContentsOnFirstShow，弹窗显示时会遍历全部条目
    // （千级线单元）算最宽项来定宽——几行下拉即几千次字体测量，是"编辑旧任务卡顿"的主因。
    // 下拉在表格单元里本就被拉宽，不需要按内容自适应，故改为按最小内容长度，避免全表扫描。
    combo->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
    combo->setMinimumContentsLength(8);
    combo->setMaxVisibleItems(20);
    if (model == nullptr || model->rowCount() == 0) {
        combo->addItem(QCoreApplication::translate("CGCS", "单元 %1").arg(elementId), elementId);
        return;
    }
    combo->setModel(model); // 不取得所有权：model 的父是对话框，行删除不会误删共享 model
    int idx = combo->findData(elementId, Qt::UserRole);
    if (idx < 0 && elementId > 0) {
        // 拾取到的 id 不在列表里（理论不应发生）：向共享 model 补一项，保证选中真实 id。
        auto* item = new QStandardItem(QCoreApplication::translate("CGCS", "单元 %1").arg(elementId));
        item->setData(elementId, Qt::UserRole);
        item->setEditable(false);
        model->invisibleRootItem()->appendRow(item);
        idx = combo->findData(elementId, Qt::UserRole);
    }
    combo->setCurrentIndex(idx >= 0 ? idx : 0);
}

QString velocityTargetFallbackLabel(int targetId) {
    return QCoreApplication::translate("CGCS", "节点/刚体 %1").arg(targetId);
}

QString groundContactToolTip() {
    return QCoreApplication::translate("CGCS", "使用结构页配置的地面接触（光滑罚函数法向接触）参与动力时程。\n"
                          "典型用法：断索释放悬挂结构 → 自由下落 → 落地弹跳。\n"
                          "提示：自由下落工况请配合刚度阻尼（断索分析默认即是），"
                          "质量比例阻尼会过阻尼下落运动。");
}

} // namespace

DynamicAnalysisTaskDialog::DynamicAnalysisTaskDialog(QWidget* parent)
    : QDialog(parent) {
    setWindowTitle(QCoreApplication::translate("CGCS", "动力时程分析设置"));
    setModal(true);
    setMinimumSize(760, 520);
    resize(gt::ui::isEnglish() ? 1040 : 940, 620);

    auto* rootLayout = new QVBoxLayout(this);
    rootLayout->setContentsMargins(10, 10, 10, 10);
    rootLayout->setSpacing(8);

    // 分析类型。
    typeHeader_ = new QWidget(this);
    auto* typeRow = new QHBoxLayout(typeHeader_);
    typeRow->setContentsMargins(0, 0, 0, 0);
    typeRow->addWidget(new QLabel(QCoreApplication::translate("CGCS", "分析类型"), this));
    analysisTypeCombo_ = new gt::ui::SmartComboBox(this);
    analysisTypeCombo_->addItem(QCoreApplication::translate("CGCS", "地震分析"), QStringLiteral("seismic"));
    analysisTypeCombo_->addItem(QCoreApplication::translate("CGCS", "断索分析"), QStringLiteral("cable_rupture"));
    analysisTypeCombo_->addItem(QCoreApplication::translate("CGCS", "驱动分析"), QStringLiteral("driven"));
    analysisTypeCombo_->addItem(QCoreApplication::translate("CGCS", "冲击模拟"), QStringLiteral("impact"));
    typeRow->addWidget(analysisTypeCombo_, 1);
    rootLayout->addWidget(typeHeader_);

    // 公共设置和类型输入分列显示；两列都可滚动，避免断索/驱动/冲击表格把按钮挤出窗口。
    auto* contentSplitter = new QSplitter(Qt::Horizontal, this);
    contentSplitter->setChildrenCollapsible(false);

    auto* commonScroll = new QScrollArea(contentSplitter);
    commonScroll->setWidgetResizable(true);
    commonScroll->setFrameShape(QFrame::NoFrame);
    auto* commonPage = new QWidget(commonScroll);
    auto* commonLayout = new QVBoxLayout(commonPage);
    commonLayout_ = commonLayout;
    commonLayout->setContentsMargins(0, 0, 6, 0);
    commonLayout->setSpacing(8);
    commonScroll->setWidget(commonPage);

    auto* typeScroll = new QScrollArea(contentSplitter);
    typeScroll->setWidgetResizable(true);
    typeScroll->setFrameShape(QFrame::NoFrame);
    auto* typeContainer = new QWidget(typeScroll);
    auto* typeLayout = new QVBoxLayout(typeContainer);
    typeLayout->setContentsMargins(6, 0, 0, 0);
    typeLayout->setSpacing(8);
    typeScroll->setWidget(typeContainer);

    // 公共时程设置。
    auto* basicGroup = new QGroupBox(QCoreApplication::translate("CGCS", "时程设置"), this);
    auto* basicForm = new QFormLayout(basicGroup);
    basicForm_ = basicForm;
    basicForm->setContentsMargins(8, 8, 8, 8);
    basicForm->setVerticalSpacing(6);
    totalTimeSpin_ = makeDoubleSpin(1.0e-9, 1.0e6, 9, 0.5);
    timeStepSpin_ = makeDoubleSpin(1.0e-9, 1.0e3, 9, 1.0e-3);
    timeStepSpin_->setObjectName(QStringLiteral("dynamicTimeStepSpin"));
    connect(timeStepSpin_,
            QOverload<double>::of(&QDoubleSpinBox::valueChanged),
            this,
            [this](double timeStep) {
                if (automaticOutputStrideDefault_) {
                    task_.dynamicOptions.outputEveryNSteps =
                        gt::analysis::defaultDynamicOutputEveryNSteps(timeStep);
                }
            });
    autoContactTimeStepCheck_ = new QCheckBox(QCoreApplication::translate("CGCS", "自动接触子步"));
    autoContactTimeStepCheck_->setChecked(true);
    autoContactTimeStepCheck_->setToolTip(
        QCoreApplication::translate("CGCS", "按接触刚度、质量矩阵和接触间隙雅可比估算最短接触周期，"
                       "将用户步长自动细分为整数个内部子步；输出帧间隔保持不变。"));
    integratorCombo_ = new gt::ui::SmartComboBox();
    integratorCombo_->setObjectName("dynamicIntegrator");
    integratorCombo_->addItem(QStringLiteral("Newmark-β"), QStringLiteral("newmark"));
    integratorCombo_->addItem(QCoreApplication::translate("CGCS", "HHT-α (数值阻尼)"), QStringLiteral("hht"));
    massModelCombo_ = new gt::ui::SmartComboBox();
    massModelCombo_->addItem(QCoreApplication::translate("CGCS", "一致质量"), QStringLiteral("consistent"));
    massModelCombo_->addItem(QCoreApplication::translate("CGCS", "集总质量"), QStringLiteral("lumped"));
    startStateCombo_ = new gt::ui::SmartComboBox();
    startStateCombo_->addItem(QCoreApplication::translate("CGCS", "从已求解的静力工况起步"), false);
    startStateCombo_->addItem(QCoreApplication::translate("CGCS", "以当前状态直接起步（不平衡力作激励）"), true);
    startStateCombo_->setToolTip(
        QCoreApplication::translate("CGCS", "从静力工况起步（默认）：直接以所选静力任务的收敛平衡态为初始状态，"
                       "静力荷载工况随之继承，结构绕带载平衡态振动——适合地震/断索等振动类工况；"
                       "平衡不收敛请在该静力任务里调试。\n"
                       "以当前状态直接起步：跳过平衡，用当前几何下的不平衡力（如悬空构型的自重）"
                       "作为动力激励，初始加速度按 a₀=M⁻¹(F−r) 求解——适合自由下落/释放类工况，"
                       "此类构型往往不存在静力平衡。"));
    baseStaticTaskCombo_ = new gt::ui::SmartComboBox();
    // Long project task names must not force the whole form to scroll horizontally.
    if (gt::ui::isEnglish()) {
        for (auto* combo : {startStateCombo_, baseStaticTaskCombo_}) {
            combo->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
            combo->setMinimumContentsLength(14);
        }
    }
    baseStaticTaskCombo_->setToolTip(
        QCoreApplication::translate("CGCS", "选择一个已求解的静力分析任务作为动力初始状态；其荷载工况将作为恒载继承。\n"
                       "列表为空时请先创建并求解一个静力分析任务。"));
    connect(startStateCombo_,
            QOverload<int>::of(&QComboBox::currentIndexChanged),
            this,
            [this](int) {
                if (startStateCombo_ == nullptr) {
                    return;
                }
                const bool fromCurrentState = startStateCombo_->currentData().toBool();
                if (baseStaticTaskCombo_ != nullptr) {
                    baseStaticTaskCombo_->setEnabled(!fromCurrentState);
                }
                // 静力平衡起步模式下荷载工况完全继承所选静力任务，勾选列表只读。
                if (loadGroupList_ != nullptr) {
                    loadGroupList_->setEnabled(fromCurrentState);
                    loadGroupList_->setToolTip(
                        fromCurrentState
                            ? QString()
                            : QCoreApplication::translate("CGCS", "从静力工况起步时，荷载工况完全继承所选的"
                                             "初始静力工况，此处不可编辑。"));
                }
                updateGroundContactInheritance();
            });
    connect(baseStaticTaskCombo_,
            QOverload<int>::of(&QComboBox::currentIndexChanged),
            this,
            [this](int) { updateGroundContactInheritance(); });
    groundContactCheck_ = new QCheckBox(QCoreApplication::translate("CGCS", "考虑地面接触"));
    groundContactCheck_->setToolTip(groundContactToolTip());
    basicForm->addRow(QCoreApplication::translate("CGCS", "总时长 (s)"), totalTimeSpin_);
    basicForm->addRow(QCoreApplication::translate("CGCS", "分析步长 dt (s)"), timeStepSpin_);
    groundContactCheck_->setObjectName("dynamicGround");
    autoContactTimeStepCheck_->setObjectName("dynamicAutoSteps");
    frictionMuSpin_ = makeDoubleSpin(0.0, 10.0, 6, 0.05);
    frictionMuSpin_->setObjectName("dynamicFriction");
    contactSettings_ = new gt::ui::ContactSettingsButton(groundContactCheck_, frictionMuSpin_,
                                                        autoContactTimeStepCheck_, this);
    auto* contactTools = new QHBoxLayout();
    contactTools_ = contactTools;
    contactTools->addWidget(autoContactTimeStepCheck_);
    contactTools->addStretch();
    contactTools->addWidget(contactSettings_);
    basicForm->addRow(QCoreApplication::translate("CGCS", "接触"), contactTools);
    basicForm->addRow(QCoreApplication::translate("CGCS", "时间积分"), integratorCombo_);
    basicForm->addRow(QCoreApplication::translate("CGCS", "质量模型"), massModelCombo_);
    basicForm->addRow(QCoreApplication::translate("CGCS", "起步状态"), startStateCombo_);
    basicForm->addRow(QCoreApplication::translate("CGCS", "初始静力工况"), baseStaticTaskCombo_);
    if (gt::ui::isEnglish()) {
        basicForm->addRow(groundContactCheck_);
        basicForm->addRow(QCoreApplication::translate("CGCS", "摩擦系数 μ"), frictionMuSpin_);
    } else {
        auto* contactRow = new QHBoxLayout();
        groundRow_ = contactRow;
        contactRow->addWidget(groundContactCheck_, 0);
        contactRow->addSpacing(12);
        contactRow->addWidget(new QLabel(QCoreApplication::translate("CGCS", "摩擦系数 μ")), 0);
        contactRow->addWidget(frictionMuSpin_, 1);
        basicForm->addRow(QString(), contactRow);
    }
    auto* advancedRow = new QHBoxLayout();
    advancedRow->addStretch(1);
    advancedButton_ = new QPushButton(QCoreApplication::translate("CGCS", "高级求解参数…"));
    advancedRow->addWidget(advancedButton_);
    const bool en = gt::ui::isEnglish();
    auto* inertiaButton = new QPushButton(en ? "COM and inertia…" : "质心与惯量…");
    inertiaButton->setObjectName("editBodyInertia");
    advancedRow->addWidget(inertiaButton);
    connect(inertiaButton, &QPushButton::clicked, this, &DynamicAnalysisTaskDialog::editInertias);
    auto* servoButton = new QPushButton(en ? "Advanced JSON…" : "高级 JSON…");
    servoButton->setObjectName("editLegacyDynamics");
    advancedRow->addWidget(servoButton);
    connect(servoButton, &QPushButton::clicked, this, [this, en] {
        QDialog dlg(this);
        dlg.setWindowTitle(en ? "Dynamics · Advanced JSON · SI" : "动力分析 · 高级 JSON · SI 单位");
        auto *box = new QVBoxLayout(&dlg);
        auto *help = new QLabel(
            en ? "Body IDs refer to rigid nodes. COM offset is relative to the active point centroid.\n"
                 "Inertia at COM [xx,yy,zz,xy,xz,yz]. Define the hinge in the model first.\n"
                 "Axis in reference pose. Parent 0 = world. Knots [s, rad, rad/s, N·m]."
               : "编号为刚体节点 ID，质心偏移相对初始有效点形心，惯量为初始全局轴下的质心惯量 "
                 "[xx,yy,zz,xy,xz,yz]。\n"
                 "请先在模型建立铰。轴向量取初始姿态，母体 0 "
                 "表示地面。时程行依次为时间、目标角、目标角速度和前馈力矩。\n"
                 "时间用秒，角度用弧度，力矩用 N·m。清空文本可移除这里显示的参数。");
        help->setWordWrap(true);
        box->addWidget(help);
        auto* warning = new QLabel(en
            ? "Legacy motors run independently of the joint motor switch. Never drive the same axis twice. "
              "Task motor overrides are edited separately and preserved here."
            : "旧版 motors 独立生效，关闭运动副电机不会停用旧驱动。请勿重复驱动同一轴。此处保留单独编辑的任务电机设置。");
        warning->setWordWrap(true);
        box->addWidget(warning);
        const bool structurePulleys = contactSettings_->modelDefinesPulleys();
        auto* mechanismHelp = new QLabel(en ? "Select contact pairs in Structure → Contacts."
                                           : "请在结构页的接触面中选取接触对。");
        mechanismHelp->setWordWrap(true);
        box->addWidget(mechanismHelp);
        auto *text = new QPlainTextEdit;
        text->setObjectName("advancedDynamicsJson");
        QStringList editable{"bodies","motors","tensionOnly"};
        if (!structurePulleys) editable.append("pulleys");
        QJsonObject advanced;
        for (const auto& key : editable)
            if (task_.dynamicOptions.robotDynamics.contains(key))
                advanced.insert(key, task_.dynamicOptions.robotDynamics.value(key));
        if (!advanced.isEmpty())
            text->setPlainText(QString::fromUtf8(QJsonDocument(advanced).toJson()));
        const auto sample = QStringLiteral(R"JSON({
  "bodies":[{"id":1,"com":[0,0,0],"inertia":[0.1,0.1,0.08,0,0,0]}],
  "motors":[{"parent":0,"child":1,"axis":[0,1,0],"maxTorque":12,
             "kp":40,"kd":3,"maxPower":80,
             "points":[[0,0,0,0],[0.3,0.5,0,0],[1,0,0,0]]}]
})JSON");
        text->setPlaceholderText(sample);
        box->addWidget(text);
        auto *buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel);
        auto *example = buttons->addButton(en ? "Insert sample" : "填入示例", QDialogButtonBox::ActionRole);
        connect(example, &QPushButton::clicked, &dlg, [=] { text->setPlainText(sample); });
        auto* mechanisms = buttons->addButton(en ? "Pulley example" : "滑轮示例",
                                             QDialogButtonBox::ActionRole);
        mechanisms->setVisible(!structurePulleys);
        connect(mechanisms, &QPushButton::clicked, &dlg, [=] {
            const auto raw = text->toPlainText().trimmed().toUtf8();
            const auto existing = QJsonDocument::fromJson(raw.isEmpty() ? QByteArray("{}") : raw);
            if (!existing.isObject()) {
                QMessageBox::warning(text, "JSON", en ? "Enter a JSON object first." : "请先修正现有 JSON。");
                return;
            }
            auto object = existing.object();
            const auto examples = QJsonDocument::fromJson(R"JSON({
                "pulleys":[{"elementId":1,"radius":0.012,"side":1}]
            })JSON").object();
            for (auto it = examples.constBegin(); it != examples.constEnd(); ++it)
                if (object.value(it.key()).toArray().isEmpty()) object.insert(it.key(), it.value());
            text->setPlainText(QString::fromUtf8(QJsonDocument(object).toJson()));
        });
        connect(buttons, &QDialogButtonBox::rejected, &dlg, &QDialog::reject);
        connect(buttons, &QDialogButtonBox::accepted, &dlg, [&] {
            auto raw = text->toPlainText().trimmed().toUtf8();
            QJsonParseError error;
            auto doc = QJsonDocument::fromJson(raw.isEmpty() ? QByteArray("{}") : raw, &error);
            if (!doc.isObject()) {
                QMessageBox::warning(&dlg, "JSON",
                                     error.error == QJsonParseError::NoError
                                         ? (en ? "Enter a JSON object." : "请输入 JSON 对象。")
                                         : error.errorString());
                return;
            }
            for (const auto& key : doc.object().keys()) {
                if (!editable.contains(key) || !doc.object().value(key).isArray()) {
                    QMessageBox::warning(&dlg, "JSON", (en ? "Editable arrays\n" : "可编辑的数组\n") + editable.join(", "));
                    return;
                }
            }
            const auto edited = doc.object();
            const auto issue = gt::analysis::validateMechanismSettings(edited, motorSearchModel_.get(),
                                                                        task_.dynamicOptions.considerCableFriction);
            if (!issue.isEmpty()) {
                QMessageBox::warning(&dlg, "JSON", issue);
                return;
            }
            // Other entries (including slidingInterface and task-local joint
            // commands) belong to their own editors, even when JSON is cleared.
            auto& updated = task_.dynamicOptions.robotDynamics;
            for (const auto& key : editable) {
                if (edited.contains(key)) updated.insert(key, edited.value(key));
                else updated.remove(key);
            }
            refreshMotorSummary();
            dlg.accept();
        });
        box->addWidget(buttons);
        dlg.resize(780, 580);
        dlg.exec();
    });
    basicForm->addRow(advancedRow);
    commonLayout->addWidget(basicGroup);
    connect(advancedButton_, &QPushButton::clicked, this, &DynamicAnalysisTaskDialog::openAdvancedSettings);

    // 静力荷载工况（勾选后作为恒载施加，结构绕带载平衡态振动；适用于所有分析类型）。
    auto* loadGroup = new QGroupBox(QCoreApplication::translate("CGCS", "静力荷载工况"), this);
    auto* loadGroupLayout = new QVBoxLayout(loadGroup);
    loadGroupLayout->setContentsMargins(8, 8, 8, 8);
    loadGroupLayout->setSpacing(6);
    loadGroupList_ = new QListWidget(this);
    loadGroupList_->setObjectName("dynamicLoadGroups");
    loadGroupList_->setSelectionMode(QAbstractItemView::NoSelection);
    loadGroupList_->setMaximumHeight(76);
    loadGroupLayout->addWidget(loadGroupList_);
    commonLayout->addWidget(loadGroup);

    // 类型相关参数（堆叠页）。
    typeStack_ = new QStackedWidget(this);

    // —— 地震页：X/Y/Z 三向同时输入 ——
    auto* seismicPage = new QWidget();
    auto* seismicLayout = new QVBoxLayout(seismicPage);
    seismicLayout->setContentsMargins(0, 0, 0, 0);
    seismicLayout->setSpacing(6);
    auto* dirGroup = new QGroupBox(QCoreApplication::translate("CGCS", "地震波"), seismicPage);
    auto* dirForm = new QFormLayout(dirGroup);
    dirForm->setContentsMargins(8, 8, 8, 8);
    dirForm->setVerticalSpacing(6);
    for (int d = 0; d < 3; ++d) {
        auto* row = new QHBoxLayout();
        dirWaveCombo_[d] = new gt::ui::SmartComboBox();
        dirScaleSpin_[d] = makeDoubleSpin(-1.0e6, 1.0e6, 4, 0.1);
        dirScaleSpin_[d]->setValue(1.0);
        dirScaleSpin_[d]->setPrefix(QStringLiteral("×"));
        dirScaleSpin_[d]->setFixedWidth(110);
        row->addWidget(dirWaveCombo_[d], 1);
        row->addWidget(new QLabel(QCoreApplication::translate("CGCS", "调幅")));
        row->addWidget(dirScaleSpin_[d], 0);
        dirForm->addRow(QString::fromUtf8(kDirLabels[d]), row);
        connect(dirWaveCombo_[d], &QComboBox::currentIndexChanged, this,
                [this](int) { updateWaveInfoLabel(); });
    }
    seismicLayout->addWidget(dirGroup);
    auto* importRow = new QHBoxLayout();
    auto* importButton = new QPushButton(QCoreApplication::translate("CGCS", "导入地震波…"));
    importRow->addWidget(importButton);
    importRow->addStretch(1);
    seismicLayout->addLayout(importRow);
    waveInfoLabel_ = new QLabel();
    waveInfoLabel_->setStyleSheet(QStringLiteral("color:#8a97a4;"));
    seismicLayout->addWidget(waveInfoLabel_);
    typeStack_->addWidget(seismicPage);
    connect(importButton, &QPushButton::clicked, this, [this]() { importWaveFile(); });

    // —— 断索页：索单元 + 断裂时刻表 ——
    auto* rupturePage = new QWidget();
    auto* ruptureLayout = new QVBoxLayout(rupturePage);
    ruptureLayout->setContentsMargins(0, 0, 0, 0);
    ruptureLayout->setSpacing(6);
    // 断索编辑器仅属于独立“断索分析”页。
    auto* ruptureEditor = new QWidget(rupturePage);
    auto* ruptureEditorLayout = new QVBoxLayout(ruptureEditor);
    ruptureEditorLayout->setContentsMargins(0, 0, 0, 0);
    ruptureEditorLayout->setSpacing(6);
    auto* ruptureGroup = new QGroupBox(QCoreApplication::translate("CGCS", "断索事件"), ruptureEditor);
    auto* ruptureGroupLayout = new QVBoxLayout(ruptureGroup);
    ruptureGroupLayout->setContentsMargins(8, 8, 8, 8);
    ruptureGroupLayout->setSpacing(6);
    ruptureTable_ = new QTableWidget(0, 2, ruptureGroup);
    ruptureTable_->setHorizontalHeaderLabels(
        {QCoreApplication::translate("CGCS", "索单元"), QCoreApplication::translate("CGCS", "断裂时刻 (s)")});
    ruptureTable_->horizontalHeader()->setStretchLastSection(true);
    ruptureTable_->setSelectionBehavior(QAbstractItemView::SelectRows);
    ruptureTable_->setMinimumHeight(120);
    ruptureGroupLayout->addWidget(ruptureTable_);
    auto* ruptureButtonRow = new QHBoxLayout();
    auto* addRuptureButton = new QPushButton(QCoreApplication::translate("CGCS", "添加断索"));
    auto* pickRuptureButton = new QPushButton(QCoreApplication::translate("CGCS", "在绘图区点选"));
    auto* removeRuptureButton = new QPushButton(QCoreApplication::translate("CGCS", "删除所选"));
    ruptureButtonRow->addWidget(addRuptureButton);
    ruptureButtonRow->addWidget(pickRuptureButton);
    ruptureButtonRow->addWidget(removeRuptureButton);
    ruptureButtonRow->addStretch(1);
    ruptureGroupLayout->addLayout(ruptureButtonRow);
    connect(pickRuptureButton, &QPushButton::clicked, this,
            [this]() { emit pickCableFromViewportRequested(); });
    ruptureEditorLayout->addWidget(ruptureGroup);

    // —— 自动识别断索（应力触发）——
    auto* autoRuptureGroup =
        new QGroupBox(QCoreApplication::translate("CGCS", "自动识别断索（应力触发）"), ruptureEditor);
    auto* autoRuptureLayout = new QVBoxLayout(autoRuptureGroup);
    autoRuptureLayout->setContentsMargins(8, 8, 8, 8);
    autoRuptureLayout->setSpacing(6);
    autoRuptureCheck_ = new QCheckBox(
        QCoreApplication::translate("CGCS", "启用自动识别断索（无需手动指定断索）"), autoRuptureGroup);
    autoRuptureLayout->addWidget(autoRuptureCheck_);
    auto* stressRow = new QHBoxLayout();
    stressRow->addWidget(new QLabel(QCoreApplication::translate("CGCS", "断索应力阈值"), autoRuptureGroup));
    ruptureStressSpin_ = makeDoubleSpin(0.0, 1.0e6, 3, 10.0);
    ruptureStressSpin_->setValue(1770.0); // 高强钢绞线抗拉强度典型值 ~1770 MPa
    ruptureStressSpin_->setSuffix(QStringLiteral(" MPa"));
    stressRow->addWidget(ruptureStressSpin_);
    stressRow->addStretch(1);
    autoRuptureLayout->addLayout(stressRow);
    ruptureStressSpin_->setEnabled(false);
    connect(autoRuptureCheck_, &QCheckBox::toggled, ruptureStressSpin_, &QWidget::setEnabled);
    ruptureEditorLayout->addWidget(autoRuptureGroup);
    ruptureLayout->addWidget(ruptureEditor);

    typeStack_->addWidget(rupturePage);
    connect(addRuptureButton, &QPushButton::clicked, this, [this]() {
        const int defaultId = availableCables_.empty() ? 0 : availableCables_.front().first;
        addRuptureRow(defaultId, 0.2 * totalTimeSpin_->value());
    });
    connect(removeRuptureButton, &QPushButton::clicked, this, [this]() {
        const int row = ruptureTable_->currentRow();
        if (row >= 0) {
            ruptureTable_->removeRow(row);
        }
    });

    // —— 驱动页：驱动计划表（索单元 + 起始时刻 + 持续时间 + 原长变化 ΔL）——
    auto* drivenPage = new QWidget();
    auto* drivenLayout = new QVBoxLayout(drivenPage);
    drivenLayout_ = drivenLayout;
    drivenLayout->setContentsMargins(0, 0, 0, 0);
    drivenLayout->setSpacing(6);
    motorsEnabled_ = new QCheckBox(en ? "Joint drives" : "启用关节驱动", drivenPage);
    motorsEnabled_->setObjectName("useJointMotors");
    motorList_ = new QLabel(drivenPage);
    motorList_->setWordWrap(true);
    motorList_->setTextFormat(Qt::PlainText);
    auto* motorControls = new QHBoxLayout;
    motorOverrideButton_ = new QPushButton(en ? "Task motor settings…" : "本任务电机设置…");
    motorOverrideButton_->setObjectName("editMotorOverrides");
    motorControls->addWidget(motorsEnabled_);
    motorControls->addStretch(1);
    motorControls->addWidget(motorOverrideButton_);
    motorSearchButton_ = new QPushButton(en ? "Optimize…" : "优化驱动…", drivenPage);
    motorSearchButton_->setObjectName("optimizeDrive");
    motorSearchButton_->setEnabled(false);
    motorControls->addWidget(motorSearchButton_);
    connect(motorSearchButton_, &QPushButton::clicked, this, [this] {
        if (!motorSearchModel_) return;
        auto candidate = resultTask();
        try {
            if (editMotorOptimization(this, *motorSearchModel_, candidate)) {
                task_.dynamicOptions.robotDynamics = candidate.dynamicOptions.robotDynamics;
                refreshMotorSummary();
            }
        } catch (const std::exception& e) {
            QMessageBox::warning(this, "CGCS", QString::fromUtf8(e.what()));
        }
    });
    drivenLayout->addLayout(motorControls);
    connect(motorOverrideButton_, &QPushButton::clicked, this, &DynamicAnalysisTaskDialog::editMotorOverrides);
    connect(motorsEnabled_, &QCheckBox::toggled, this, &DynamicAnalysisTaskDialog::refreshMotorSummary);
    drivenLayout->addWidget(motorList_);
    auto* driveGroup = new QGroupBox(en ? "Cable drives" : "索驱动计划", drivenPage);
    auto* driveGroupLayout = new QVBoxLayout(driveGroup);
    driveGroupLayout->setContentsMargins(8, 8, 8, 8);
    driveGroupLayout->setSpacing(6);
    driveTable_ = new QTableWidget(0, 5, driveGroup);
    driveTable_->setObjectName("cableScheduleList");
    driveTable_->setHorizontalHeaderLabels({QCoreApplication::translate("CGCS", "索单元"),
                                            QCoreApplication::translate("CGCS", "起始时刻 (s)"),
                                            QCoreApplication::translate("CGCS", "持续时间 (s)"),
                                            QCoreApplication::translate("CGCS", "原长变化 ΔL (m)"),
                                            en ? "Schedule" : "时程"});
    driveTable_->horizontalHeader()->setSectionResizeMode(0, QHeaderView::Stretch);
    driveTable_->horizontalHeader()->setMinimumSectionSize(74);
    for (int column = 1; column < 5; ++column)
        driveTable_->horizontalHeader()->resizeSection(column, column == 4 ? 95 : 105);
    driveTable_->setSelectionBehavior(QAbstractItemView::SelectRows);
    driveTable_->setMinimumHeight(120);
    driveGroupLayout->addWidget(driveTable_);
    driveSummary_ = new QLabel(driveGroup);
    driveSummary_->setWordWrap(true);
    driveSummary_->hide();
    driveGroupLayout->addWidget(driveSummary_);
    auto* driveButtonRow = new QHBoxLayout();
    auto* addDriveButton = new QPushButton(QCoreApplication::translate("CGCS", "添加驱动"));
    auto* pickDriveButton = new QPushButton(QCoreApplication::translate("CGCS", "在绘图区点选"));
    auto* removeDriveButton = new QPushButton(QCoreApplication::translate("CGCS", "删除所选"));
    driveButtonRow->addWidget(addDriveButton);
    driveButtonRow->addWidget(pickDriveButton);
    driveButtonRow->addWidget(removeDriveButton);
    driveButtonRow->addStretch(1);
    driveGroupLayout->addLayout(driveButtonRow);
    connect(pickDriveButton, &QPushButton::clicked, this,
            [this]() { emit pickCableFromViewportRequested(); });
    drivenLayout->addWidget(driveGroup);
    auto* driveHint = new QLabel(
        en ? "Use a linear ramp or open Schedule for multiple points. Negative ΔL shortens the cable. "
             "Positive ΔL lengthens it. Only elastic cables can be driven."
           : "可设置单段线性变化，或点击“时程”列输入多个点。ΔL 为负时收缩，为正时放松。仅弹性索可驱动。",
        drivenPage);
    driveHint->setObjectName("driveScheduleHint");
    driveHint->setWordWrap(true);
    driveHint->setStyleSheet(QStringLiteral("color:#8a97a4;"));
    drivenLayout->addWidget(driveHint);
    typeStack_->addWidget(drivenPage);
    connect(addDriveButton, &QPushButton::clicked, this, [this]() {
        const int defaultId = availableCables_.empty() ? 0 : availableCables_.front().first;
        addDriveRow(defaultId, 0.0, 0.5 * totalTimeSpin_->value(), -0.1);
    });
    connect(removeDriveButton, &QPushButton::clicked, this, [this]() {
        const int row = driveTable_->currentRow();
        if (row >= 0) {
            driveTable_->removeRow(row);
        }
    });

    // —— 冲击页：荷载脉冲与节点速度冲击可独立设置、也可叠加 ——
    auto* impactPage = new QWidget();
    auto* impactLayout = new QVBoxLayout(impactPage);
    impactLayout->setContentsMargins(0, 0, 0, 0);
    impactLayout->setSpacing(6);

    auto* overlayHint = new QLabel(
        QCoreApplication::translate("CGCS", "荷载冲击与节点速度冲击可以单独使用，也可以叠加；"
                       "速度可在任意时刻施加。"),
        impactPage);
    overlayHint->setWordWrap(true);
    overlayHint->setStyleSheet(QStringLiteral("color:#5d7185;"));
    impactLayout->addWidget(overlayHint);

    auto* impactTabs = new QTabWidget(impactPage);

    auto* loadImpactPage = new QWidget(impactTabs);
    auto* loadImpactLayout = new QVBoxLayout(loadImpactPage);
    loadImpactLayout->setContentsMargins(6, 6, 6, 6);
    auto* impactGroup = new QGroupBox(QCoreApplication::translate("CGCS", "冲击荷载"), loadImpactPage);
    auto* impactForm = new QFormLayout(impactGroup);
    impactForm->setContentsMargins(8, 8, 8, 8);
    impactForm->setVerticalSpacing(6);
    impactLoadGroupCombo_ = new gt::ui::SmartComboBox();
    impactLoadGroupCombo_->setToolTip(
        QCoreApplication::translate("CGCS", "选一个已建的静力荷载工况作为冲击的空间分布（该工况内的节点集中力）。\n"
                       "实际施加的力 = 幅值系数 × 该工况的节点力 × 时间脉冲。"));
    impactPulseShapeCombo_ = new gt::ui::SmartComboBox();
    impactPulseShapeCombo_->addItem(QCoreApplication::translate("CGCS", "矩形脉冲（作用时间内恒定）"),
                                    QStringLiteral("rectangular"));
    impactPulseShapeCombo_->addItem(QCoreApplication::translate("CGCS", "半正弦脉冲（更接近真实碰撞）"),
                                    QStringLiteral("half_sine"));
    impactAmplitudeSpin_ = makeDoubleSpin(-1.0e9, 1.0e9, 4, 0.1);
    impactAmplitudeSpin_->setValue(1.0);
    impactAmplitudeSpin_->setPrefix(QStringLiteral("×"));
    impactStartSpin_ = makeDoubleSpin(0.0, 1.0e6, 4, 0.05);
    impactStartSpin_->setValue(0.0);
    impactStartSpin_->setSuffix(QStringLiteral(" s"));
    impactDurationSpin_ = makeDoubleSpin(0.0, 1.0e6, 4, 0.05);
    impactDurationSpin_->setValue(0.1);
    impactDurationSpin_->setSuffix(QStringLiteral(" s"));
    impactForm->addRow(QCoreApplication::translate("CGCS", "荷载工况"), impactLoadGroupCombo_);
    impactForm->addRow(QCoreApplication::translate("CGCS", "脉冲形状"), impactPulseShapeCombo_);
    impactForm->addRow(QCoreApplication::translate("CGCS", "幅值系数"), impactAmplitudeSpin_);
    impactForm->addRow(QCoreApplication::translate("CGCS", "起始时刻"), impactStartSpin_);
    impactForm->addRow(QCoreApplication::translate("CGCS", "作用时间"), impactDurationSpin_);
    loadImpactLayout->addWidget(impactGroup);
    loadImpactLayout->addStretch(1);
    impactTabs->addTab(loadImpactPage, QCoreApplication::translate("CGCS", "荷载脉冲"));

    auto* velocityImpactPage = new QWidget(impactTabs);
    auto* velocityImpactLayout = new QVBoxLayout(velocityImpactPage);
    velocityImpactLayout->setContentsMargins(6, 6, 6, 6);
    velocityImpactLayout->setSpacing(6);
    velocityImpactTable_ = new QTableWidget(0, 5, velocityImpactPage);
    velocityImpactTable_->setObjectName(QStringLiteral("velocityImpactTable"));
    velocityImpactTable_->setHorizontalHeaderLabels(
        {QCoreApplication::translate("CGCS", "目标节点/刚体"), QStringLiteral("Vx(m/s)"),
         QStringLiteral("Vy(m/s)"), QStringLiteral("Vz(m/s)"),
         QCoreApplication::translate("CGCS", "施加时刻(s)")});
    velocityImpactTable_->setSelectionBehavior(QAbstractItemView::SelectRows);
    velocityImpactTable_->setSelectionMode(QAbstractItemView::SingleSelection);
    velocityImpactTable_->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    velocityImpactTable_->horizontalHeader()->setSectionResizeMode(0, QHeaderView::Stretch);
    for (int column = 1; column <= 3; ++column) {
        velocityImpactTable_->horizontalHeader()->setSectionResizeMode(column, QHeaderView::Fixed);
        velocityImpactTable_->setColumnWidth(column, 72);
    }
    velocityImpactTable_->horizontalHeader()->setSectionResizeMode(4, QHeaderView::Fixed);
    velocityImpactTable_->setColumnWidth(4, 88);
    velocityImpactTable_->verticalHeader()->setDefaultSectionSize(30);
    velocityImpactTable_->setMinimumHeight(180);
    velocityImpactLayout->addWidget(velocityImpactTable_, 1);

    auto* velocityButtonRow = new QHBoxLayout();
    auto* addVelocityButton = new QPushButton(QCoreApplication::translate("CGCS", "添加"), velocityImpactPage);
    auto* pickVelocityNodeButton =
        new QPushButton(QCoreApplication::translate("CGCS", "在绘图区点选节点"), velocityImpactPage);
    auto* removeVelocityButton = new QPushButton(QCoreApplication::translate("CGCS", "删除所选"), velocityImpactPage);
    velocityButtonRow->addWidget(addVelocityButton);
    velocityButtonRow->addWidget(pickVelocityNodeButton);
    velocityButtonRow->addWidget(removeVelocityButton);
    velocityButtonRow->addStretch(1);
    velocityImpactLayout->addLayout(velocityButtonRow);

    auto* velocityHint = new QLabel(
        QCoreApplication::translate("CGCS", "仅可对节点/刚体设置全局平动速度分量。t=0 表示设置初速度；"
                       "t>0 表示施加一次速度增量，可与荷载冲击叠加。求解时落在第一个"
                       "不早于请求时刻的收敛时间步；需要精确时刻时请让它与时间步对齐。"
                       "零速度向量将被忽略；当前不设置刚体初始角速度。"),
        velocityImpactPage);
    velocityHint->setWordWrap(true);
    velocityHint->setStyleSheet(QStringLiteral("color:#8a97a4;"));
    velocityImpactLayout->addWidget(velocityHint);
    impactTabs->addTab(velocityImpactPage, QCoreApplication::translate("CGCS", "速度冲击"));

    connect(addVelocityButton, &QPushButton::clicked, this, [this]() {
        int targetId = 0;
        if (!velocityImpactTargets_.empty()) {
            targetId = velocityImpactTargets_.front().id;
        }
        addVelocityImpactRow(targetId, {0.0, 0.0, -1.0}, 1.0, 0.0);
    });
    connect(pickVelocityNodeButton, &QPushButton::clicked, this,
            [this]() { emit pickVelocityNodeFromViewportRequested(); });
    connect(removeVelocityButton, &QPushButton::clicked, this, [this]() {
        const int row = velocityImpactTable_ != nullptr ? velocityImpactTable_->currentRow() : -1;
        if (row >= 0) {
            velocityImpactTable_->removeRow(row);
        }
    });

    impactLayout->addWidget(impactTabs, 1);
    typeStack_->addWidget(impactPage);

    commonLayout->addStretch(1);
    typeLayout->addWidget(typeStack_, 1);
    contentSplitter->addWidget(commonScroll);
    contentSplitter->addWidget(typeScroll);
    contentSplitter->setStretchFactor(0, 2);
    contentSplitter->setStretchFactor(1, 3);
    contentSplitter->setSizes(gt::ui::isEnglish() ? QList<int>{480, 540} : QList<int>{360, 540});
    rootLayout->addWidget(contentSplitter, 1);

    auto* buttonBox = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, this);
    buttonBox->button(QDialogButtonBox::Ok)->setText(en ? "OK" : "确定");
    buttonBox->button(QDialogButtonBox::Cancel)->setText(en ? "Cancel" : "取消");
    connect(buttonBox, &QDialogButtonBox::accepted, this, &QDialog::accept);
    connect(buttonBox, &QDialogButtonBox::rejected, this, &QDialog::reject);
    rootLayout->addWidget(buttonBox);

    connect(analysisTypeCombo_, &QComboBox::currentIndexChanged, this, [this](int idx) {
        typeStack_->setCurrentIndex(idx);
        // 阻尼模型随分析类型自动切换：断索用刚度阻尼，其余用瑞雷（用户仍可在高级参数里改）。
        task_.dynamicOptions.dampingModel = analysisTypeCombo_->currentData().toString() == QStringLiteral("cable_rupture")
                                               ? QStringLiteral("stiffness")
                                               : QStringLiteral("rayleigh");
    });

    populateWavePool();
}

int DynamicAnalysisTaskDialog::addPoolEntry(const gt::analysis::GroundMotionRecord& record) {
    wavePool_.push_back(record);
    return static_cast<int>(wavePool_.size()) - 1;
}

void DynamicAnalysisTaskDialog::populateWavePool() {
    wavePool_.clear();
    for (const gt::analysis::BuiltInGroundMotion& w : gt::analysis::GroundMotionLibrary::builtInList()) {
        gt::analysis::GroundMotionRecord record;
        QString error;
        if (gt::analysis::GroundMotionLibrary::loadFile(w.resourcePath, &record, &error)) {
            record.name = w.displayName;
            addPoolEntry(record);
        }
    }
    refreshDirectionCombos();
    updateWaveInfoLabel();
}

void DynamicAnalysisTaskDialog::refreshDirectionCombos() {
    for (int d = 0; d < 3; ++d) {
        if (dirWaveCombo_[d] == nullptr) {
            continue;
        }
        const int previous =
            dirWaveCombo_[d]->currentData().isValid() ? dirWaveCombo_[d]->currentData().toInt() : -1;
        const QSignalBlocker blocker(dirWaveCombo_[d]);
        dirWaveCombo_[d]->clear();
        dirWaveCombo_[d]->addItem(QCoreApplication::translate("CGCS", "(不施加)"), -1);
        for (int i = 0; i < static_cast<int>(wavePool_.size()); ++i) {
            dirWaveCombo_[d]->addItem(wavePool_[static_cast<std::size_t>(i)].name, i);
        }
        const int idx = dirWaveCombo_[d]->findData(previous);
        dirWaveCombo_[d]->setCurrentIndex(idx >= 0 ? idx : 0);
    }
}

void DynamicAnalysisTaskDialog::importWaveFile() {
    const QString path = QFileDialog::getOpenFileName(
        this, QCoreApplication::translate("CGCS", "导入地震波"), QString(),
        QCoreApplication::translate("CGCS", "地震波 (*.txt *.at2 *.AT2 *.dat *.csv);;所有文件 (*.*)"));
    if (path.isEmpty()) {
        return;
    }
    gt::analysis::GroundMotionRecord record;
    QString error;
    if (!gt::analysis::GroundMotionLibrary::loadFile(path, &record, &error)) {
        QMessageBox::warning(this, QCoreApplication::translate("CGCS", "导入失败"), error);
        return;
    }
    record.name = QStringLiteral("(导入) %1").arg(QFileInfo(path).fileName());
    const int idx = addPoolEntry(record);
    refreshDirectionCombos();
    updateWaveInfoLabel();
    QMessageBox::information(
        this, QCoreApplication::translate("CGCS", "导入成功"),
        QCoreApplication::translate("CGCS", "已加入波库：%1\n点数 %2 | 步长 %3 s | PGA %4 m/s²\n"
                       "请在 X/Y/Z 下拉中选用。")
            .arg(record.name)
            .arg(record.accelTable.size())
            .arg(record.dt, 0, 'g', 4)
            .arg(record.pga, 0, 'g', 4));
    Q_UNUSED(idx);
}

void DynamicAnalysisTaskDialog::updateWaveInfoLabel() {
    if (waveInfoLabel_ == nullptr) {
        return;
    }
    QStringList active;
    for (int d = 0; d < 3; ++d) {
        if (dirWaveCombo_[d] == nullptr) {
            continue;
        }
        const int poolIdx = dirWaveCombo_[d]->currentData().toInt();
        if (poolIdx >= 0 && poolIdx < static_cast<int>(wavePool_.size())) {
            const auto& rec = wavePool_[static_cast<std::size_t>(poolIdx)];
            active << QStringLiteral("%1: %2 (PGA %3 m/s²)")
                          .arg(QString::fromUtf8(kDirLabels[d]), rec.name)
                          .arg(rec.pga, 0, 'g', 3);
        }
    }
    waveInfoLabel_->setText(active.isEmpty()
                                ? QCoreApplication::translate("CGCS", "未选择地震波")
                                : active.join(QStringLiteral("\n")));
}

void DynamicAnalysisTaskDialog::openAdvancedSettings() {
    // Ordinary time histories have a separate confirmation step. Keep edits
    // local to the child until it is accepted, including the stride policy.
    auto options = task_.dynamicOptions;
    bool automaticStride = automaticOutputStrideDefault_;
    QDialog dialog(this);
    dialog.setWindowTitle(QCoreApplication::translate("CGCS", "高级求解参数"));
    dialog.resize(440, 360);
    auto* layout = new QVBoxLayout(&dialog);
    layout->setContentsMargins(10, 10, 10, 10);
    layout->setSpacing(8);
    layout->addWidget(createSolverPanel(options, automaticStride, false));
    auto* buttonBox = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dialog);
    connect(buttonBox, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
    connect(buttonBox, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
    layout->addWidget(buttonBox);

    if (dialog.exec() == QDialog::Accepted) {
        task_.dynamicOptions = std::move(options);
        automaticOutputStrideDefault_ = automaticStride;
    }
}

QWidget* DynamicAnalysisTaskDialog::createSolverPanel(gt::analysis::DynamicAnalysisOptions& options,
                                                      bool& automaticStride, bool drive) {
    auto* panel = new QWidget;
    auto* layout = new QVBoxLayout(panel);
    layout->setContentsMargins(0, 0, 0, 0);
    layout->setSpacing(8);
    auto addGroup = [layout](const QString& title) {
        auto* group = new QGroupBox(title);
        auto* form = new QFormLayout(group);
        form->setContentsMargins(8, 8, 8, 8);
        form->setVerticalSpacing(6);
        layout->addWidget(group);
        return form;
    };
    // Bind only after initialization. Merely visiting the panel must not
    // round imported parameters to the precision of the display.
    auto realField = [](const char* name, double& value, double min, double max, double step) {
        auto* field = makeDoubleSpin(min, max, 6, step);
        field->setObjectName(name);
        field->setValue(value);
        connect(field, &QDoubleSpinBox::valueChanged, field, [&value](double v) { value = v; });
        return field;
    };
    auto integerField = [](const char* name, int& value, int min, int max) {
        auto* field = new gt::ui::SmartSpinBox;
        field->setObjectName(name);
        field->setRange(min, max);
        field->setValue(value);
        connect(field, &QSpinBox::valueChanged, field, [&value](int v) { value = v; });
        return field;
    };
    auto bindChoice = [](QComboBox* combo, QString& value) {
        combo->setCurrentIndex(std::max(0, combo->findData(value)));
        connect(combo, &QComboBox::currentIndexChanged, combo,
                [combo, &value] { value = combo->currentData().toString(); });
    };
    const bool statics = drive && options.robotDynamics.value("quasiStatic").toBool();
    if (!statics) {
        auto* integrator = addGroup(QCoreApplication::translate("CGCS", "时间积分内参"));
        auto* gamma = realField("dynamicNewmarkGamma", options.newmarkGamma, 0., 2., 0.05);
        auto* beta = realField("dynamicNewmarkBeta", options.newmarkBeta, 0.001, 1., 0.01);
        auto* alpha = realField("dynamicHhtAlpha", options.hhtAlpha, -0.333333, 0., 0.01);
        auto updateIntegrator = [this, gamma, beta, alpha] {
            const bool hht = integratorCombo_->currentData() == QStringLiteral("hht");
            gamma->setEnabled(!hht);
            beta->setEnabled(!hht);
            alpha->setEnabled(hht);
        };
        connect(integratorCombo_, &QComboBox::currentIndexChanged, panel, updateIntegrator);
        updateIntegrator();
        integrator->addRow(QStringLiteral("Newmark γ"), gamma);
        integrator->addRow(QStringLiteral("Newmark β"), beta);
        integrator->addRow(QStringLiteral("HHT α"), alpha);

        auto* damping = addGroup(QCoreApplication::translate("CGCS", "阻尼"));
        auto* dampingRow = new QHBoxLayout();
        auto* ratio = realField("dynamicDampingRatio", options.dampingRatio, 0., 1., 0.005);
        auto* model = new gt::ui::SmartComboBox();
        model->setObjectName("dynamicDampingModel");
        model->addItem(QCoreApplication::translate("CGCS", "瑞雷阻尼"), QStringLiteral("rayleigh"));
        model->addItem(QCoreApplication::translate("CGCS", "刚度阻尼"), QStringLiteral("stiffness"));
        bindChoice(model, options.dampingModel);
        dampingRow->addWidget(ratio, 1);
        dampingRow->addWidget(model);
        damping->addRow(QCoreApplication::translate("CGCS", "阻尼比 ζ"), dampingRow);
    }

    if (!drive) {
        auto* friction = addGroup(QCoreApplication::translate("CGCS", "连续索摩擦"));
        auto* enabled = new QCheckBox(QCoreApplication::translate("CGCS", "考虑连续索在节点处的摩擦滑移"));
        enabled->setChecked(options.considerCableFriction);
        enabled->setToolTip(
            gt::ui::isEnglish()
                ? "Each guide uses its current wrap angle and adjacent span forces. This coefficient is independent of surface friction."
                : "根据各导向点的实时包角和两侧索力计算黏滑。此系数与表面接触摩擦系数分别设置。");
        auto* mu = realField("dynamicCableFrictionMu", options.cableFrictionMu, 0., 5., 0.05);
        mu->setEnabled(options.considerCableFriction);
        connect(enabled, &QCheckBox::toggled, mu, &QWidget::setEnabled);
        connect(enabled, &QCheckBox::toggled, panel, [&options](bool on) { options.considerCableFriction = on; });
        friction->addRow(enabled);
        friction->addRow(QCoreApplication::translate("CGCS", "摩擦系数 μ"), mu);
    }

    auto* iteration = addGroup(statics ? (gt::ui::isEnglish() ? "Static equilibrium" : "静力平衡")
                                       : QCoreApplication::translate("CGCS", "迭代与输出"));
    auto* newton = integerField("dynamicMaxNewton", options.maxNewtonIterations, 1,
                                std::max(1000, options.maxNewtonIterations));
    iteration->addRow(QCoreApplication::translate("CGCS", "每步最大 Newton 迭代"), newton);
    if (statics) return panel;

    auto* stride = integerField("dynamicOutputStride", options.outputEveryNSteps, 1, std::numeric_limits<int>::max());
    stride->setToolTip(
        QCoreApplication::translate("CGCS", "新建任务默认随分析步长自动取值，使常规输出频率不超过 100 帧/秒；\n"
                       "手动修改本项后，将保留用户值并停止随 dt 自动调整。\n"
                       "初始帧和不足整间隔时的最终帧仍会单独保存。"));
    connect(stride, &QSpinBox::valueChanged, panel, [&automaticStride] { automaticStride = false; });
    if (drive) {
        connect(timeStepSpin_, &QDoubleSpinBox::valueChanged, panel, [stride, &options, &automaticStride] {
            if (!automaticStride) return;
            const QSignalBlocker block(stride);
            stride->setValue(options.outputEveryNSteps);
        });
    }
    auto* steps = integerField("dynamicContactSteps", options.contactStepsPerPeriod, 10, 1000);
    steps->setToolTip(QCoreApplication::translate("CGCS", "自动控制目标：每个最短接触周期至少包含的内部步数。推荐 40。"));
    auto* substeps = integerField("dynamicMaxSubsteps", options.maxAutomaticContactSubsteps, 1, 100000);
    auto* solver = new gt::ui::SmartComboBox();
    solver->setObjectName("dynamicLinearSolver");
    solver->addItem(QCoreApplication::translate("CGCS", "自动（LU，奇异时转正则化求解）"), QStringLiteral("auto"));
    solver->addItem(QCoreApplication::translate("CGCS", "纯 LU（奇异即中止）"), QStringLiteral("lu"));
    solver->addItem(QCoreApplication::translate("CGCS", "正则化求解（适合过约束模型）"), QStringLiteral("damped_lm"));
    solver->setToolTip(
        QCoreApplication::translate("CGCS", "同一刚体上的冗余支座等过约束会使方程组奇异、LU 分解失败。\n"
                       "自动模式在失败时切换 LM 式正则化求解并继续（约束相容时位移解不受影响）；\n"
                       "已知过约束的模型可直接选正则化求解。"));
    bindChoice(solver, options.linearSolver);
    iteration->addRow(QCoreApplication::translate("CGCS", "每隔几步保存一帧"), stride);
    iteration->addRow(QCoreApplication::translate("CGCS", "每接触周期最少步数"), steps);
    iteration->addRow(QCoreApplication::translate("CGCS", "自动接触子步上限"), substeps);
    iteration->addRow(QCoreApplication::translate("CGCS", "线性求解"), solver);
    return panel;
}

void DynamicAnalysisTaskDialog::setJointMotorModel(const gt::model::GuiModel& model) {
    contactSettings_->setModel(model);
    motorSearchModel_ = gt::analysis::hasDriveAxes(model)
        ? std::make_shared<const gt::model::GuiModel>(model) : nullptr;
    motorJoints_.clear();
    inertiaBodies_.clear();
    for (const auto& joint : model.constraints()) {
        if (joint.motors.empty())
            continue;
        auto copy = joint;
        std::erase_if(copy.motors, [](const auto& m) { return !m.enabled; });
        if (!copy.motors.empty())
            motorJoints_.push_back(std::move(copy));
    }
    for (const auto& body : model.generalizedNodes()) {
        if (body.kind.trimmed().compare("Single node", Qt::CaseInsensitive) == 0 || body.subnodes.empty())
            continue;
        const double mass = gt::model::generalizedNodeEffectiveMass(body);
        if (mass > 0.)
            inertiaBodies_.emplace_back(body.id,
                QString("#%1  %2 · %3 kg").arg(body.id).arg(body.name).arg(mass, 0, 'g', 6));
    }
    refreshMotorSummary();
}

void DynamicAnalysisTaskDialog::refreshMotorSummary() {
    const bool en = gt::ui::isEnglish();
    const auto& config = task_.dynamicOptions.robotDynamics;
    const auto overrides = config.value("motorOverrides").toArray();
    const bool standalone = config.contains("jointDrives");
    motorOverrideButton_->setVisible(!standalone && (!motorJoints_.empty() || !overrides.isEmpty()));
    if (standalone) {
        int ideal = 0, motors = 0;
        QStringList labels;
        for (const auto& raw : config.value("jointDrives").toArray()) {
            const auto a = raw.toObject();
            if (!a.value("enabled").toBool(true)) continue;
            if (a.value("mode").toString() == "ideal") ++ideal;
            else ++motors;
            labels << QString("#%1 · %2").arg(a.value("jointId").toInt())
                           .arg(gt::ui::motorAxisLabel(a.value("axis").toString()));
        }
        motorsEnabled_->setEnabled(!labels.isEmpty());
        motorSearchButton_->setEnabled(motorSearchModel_ && motorsEnabled_->isChecked() && !labels.isEmpty());
        motorList_->setToolTip(labels.join("\n"));
        motorList_->setText((en ? QString("Ideal motion · %1 axes     Motor · %2 axes")
                                : QString("理想驱动 %1 轴    电机 %2 轴")).arg(ideal).arg(motors));
        return;
    }
    QStringList names;
    int disabled = 0;
    for (const auto& joint : motorJoints_) {
        for (const auto& motor : joint.motors) {
            names << QString("#%1 %2 · %3").arg(joint.id).arg(joint.name, gt::ui::motorAxisLabel(motor.axis));
            for (const auto item : overrides) {
                const auto o = item.toObject();
                if (o["jointId"].toInt() == joint.id && o["axis"].toString() == motor.axis && !o["enabled"].toBool(true))
                    ++disabled;
            }
        }
    }
    motorsEnabled_->setEnabled(!names.isEmpty());
    motorSearchButton_->setEnabled(motorSearchModel_ && motorsEnabled_->isChecked()
                                  && names.size() > disabled);
    motorOverrideButton_->setEnabled(!names.isEmpty() || !overrides.isEmpty());
    motorList_->setToolTip(names.join("\n"));
    QStringList summary;
    if (!names.isEmpty()) {
        const int active = motorsEnabled_->isChecked() ? std::max(0, int(names.size()) - disabled) : 0;
        summary << (en ? QString("%1/%2 motors active · %3 task overrides")
                       : QString("启用 %1/%2 轴电机，任务单独设置 %3 轴"))
                        .arg(active).arg(names.size()).arg(overrides.size());
        summary << names.mid(0, 2).join("    ") + (names.size() > 2 ? " …" : "");
    }
    if (!config.value("motors").toArray().isEmpty())
        summary << (en ? "Legacy motors in Advanced JSON remain active independently."
                       : "高级 JSON 中的旧版电机独立生效，请避免重复驱动。");
    motorList_->setText(summary.join("\n"));
}

void DynamicAnalysisTaskDialog::editMotorOverrides() {
    const bool en = gt::ui::isEnglish();
    QDialog dlg(this);
    dlg.setWindowTitle(en ? "Task motor settings" : "本任务电机设置");
    auto* box = new QVBoxLayout(&dlg);
    auto* text = new QLabel(en
        ? "Changes here affect only this task. Select an axis to change its schedule, gains, limits or enabled state."
        : "选择电机轴，可单独调整本任务的时程、增益、限位或启用状态。其他任务和模型默认值保持不变。");
    text->setWordWrap(true);
    box->addWidget(text);
    auto* list = new QListWidget;
    list->setObjectName("taskMotorList");
    box->addWidget(list);
    auto* row = new QHBoxLayout;
    auto* edit = new QPushButton(en ? "Edit axis…" : "编辑此轴…");
    auto* reset = new QPushButton(en ? "Use model" : "使用模型设置");
    auto* resetAll = new QPushButton(en ? "Reset all" : "全部恢复默认");
    edit->setObjectName("editTaskAxis");
    reset->setObjectName("resetTaskAxis");
    for (auto* button : {edit, reset, resetAll}) {
        button->setAutoDefault(false);
        row->addWidget(button);
    }
    box->addLayout(row);
    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel);
    box->addWidget(buttons);
    auto overrides = task_.dynamicOptions.robotDynamics.value("motorOverrides").toArray();
    struct Axis {
        const gt::model::Constraint* joint;
        gt::model::JointMotor settings;
        int index;
    };
    std::vector<Axis> axes;
    auto refresh = [&] {
        const int selected = std::max(0, list->currentRow());
        list->clear();
        axes.clear();
        QSet<int> used;
        for (const auto& joint : motorJoints_) {
            for (const auto& motor : joint.motors) {
                Axis axis{&joint, motor, -1};
                for (int i = 0; i < overrides.size(); ++i) {
                    const auto obj = overrides.at(i).toObject();
                    if (obj["jointId"].toInt() != joint.id || obj["axis"].toString() != motor.axis)
                        continue;
                    try {
                        axis.settings = gt::model::jointMotorsFromJson(QJsonArray{obj}, joint.type).at(0);
                        axis.index = i;
                        used.insert(i);
                    } catch (const std::exception&) {
                        // The invalid row is listed separately, ready for removal.
                    }
                    break;
                }
                const QString origin = axis.index < 0 ? (en ? "Model" : "模型") : (en ? "Task" : "本任务");
                const auto& m = axis.settings;
                const QString mode = !m.enabled ? (en ? "Off" : "停用")
                    : m.mode == "position" ? (en ? "Position" : "位置")
                    : m.mode == "velocity" ? (en ? "Velocity" : "速度")
                    : m.mode == "power" ? (en ? "Power" : "功率")
                    : m.axis == "translation" ? (en ? "Force" : "推力") : (en ? "Torque" : "力矩");
                list->addItem(QString("#%1  %2 · %3     %4 / %5     %6 s")
                    .arg(joint.id).arg(joint.name, gt::ui::motorAxisLabel(m.axis), origin, mode)
                    .arg(m.points.back()[0], 0, 'g', 7));
                axes.push_back(axis);
            }
        }
        for (int i = 0; i < overrides.size(); ++i) {
            if (used.contains(i))
                continue;
            const auto obj = overrides.at(i).toObject();
            list->addItem((en ? QString("Unavailable axis #%1 · %2. Reset to remove.")
                              : QString("无效或停用的轴 #%1 · %2，请恢复默认以移除。"))
                               .arg(obj["jointId"].toInt()).arg(obj["axis"].toString()));
            axes.push_back({nullptr, {}, i});
        }
        resetAll->setEnabled(!overrides.isEmpty());
        list->setCurrentRow(std::min(selected, list->count() - 1));
    };
    connect(list, &QListWidget::currentRowChanged, &dlg, [&](int i) {
        edit->setEnabled(i >= 0 && axes.at(i).joint);
        reset->setEnabled(i >= 0 && axes.at(i).index >= 0);
    });
    connect(edit, &QPushButton::clicked, &dlg, [&] {
        if (list->currentRow() < 0)
            return;
        const auto& axis = axes.at(list->currentRow());
        gt::model::JointMotors edited{axis.settings};
        if (!axis.joint || !gt::ui::editJointMotors(&dlg, axis.joint->type, edited, true))
            return;
        auto o = gt::model::jointMotorsToJson(edited).first().toObject();
        o.insert("jointId", axis.joint->id);
        if (axis.index >= 0)
            overrides.replace(axis.index, o);
        else
            overrides.append(o);
        refresh();
    });
    connect(list, &QListWidget::itemDoubleClicked, edit, &QPushButton::click);
    connect(reset, &QPushButton::clicked, &dlg, [&] {
        if (list->currentRow() >= 0) {
            overrides.removeAt(axes.at(list->currentRow()).index);
            refresh();
        }
    });
    connect(resetAll, &QPushButton::clicked, &dlg, [&] {
        overrides = {};
        refresh();
    });
    connect(buttons, &QDialogButtonBox::rejected, &dlg, &QDialog::reject);
    connect(buttons, &QDialogButtonBox::accepted, &dlg, [&] {
        if (std::any_of(axes.begin(), axes.end(), [](const Axis& a) { return !a.joint; })) {
            QMessageBox::warning(&dlg, "CGCS", en ? "Reset unavailable overrides before saving."
                                                   : "请先移除失效的任务电机设置。");
            return;
        }
        if (overrides.isEmpty())
            task_.dynamicOptions.robotDynamics.remove("motorOverrides");
        else
            task_.dynamicOptions.robotDynamics.insert("motorOverrides", overrides);
        refreshMotorSummary();
        dlg.accept();
    });
    edit->setEnabled(false);
    reset->setEnabled(false);
    refresh();
    dlg.resize(590, 390);
    dlg.exec();
}

void DynamicAnalysisTaskDialog::editInertias() {
    const bool en = gt::ui::isEnglish();
    QDialog dlg(this);
    dlg.setWindowTitle(en ? "Rigid body COM and inertia" : "刚体质心与惯量");
    auto* box = new QVBoxLayout(&dlg);
    auto* help = new QLabel(en
        ? "This task uses the model mass. Enter the COM offset (m) from the initial active point centroid "
          "and the inertia tensor at the COM (kg·m²), both in the initial global axes. "
          "Remove a row to restore the default mass distribution. Verify the gravity load point separately."
        : "本任务沿用模型质量。填入质心相对初始有效点形心的偏移 (m)，以及绕质心的惯量张量 (kg·m²)，均按初始全局轴表示。"
          "删除行可恢复模型默认质量分布。请另行核对自重荷载作用点。");
    help->setWordWrap(true);
    box->addWidget(help);
    auto* controls = new QHBoxLayout;
    auto* bodies = new gt::ui::SmartComboBox;
    bodies->setObjectName("inertiaBody");
    for (const auto& [id, name] : inertiaBodies_)
        bodies->addItem(name, id);
    auto* add = new QPushButton(en ? "Add body" : "添加刚体");
    auto* remove = new QPushButton(en ? "Remove row" : "删除所选");
    add->setObjectName("addInertia");
    add->setEnabled(!inertiaBodies_.empty());
    if (inertiaBodies_.empty())
        bodies->addItem(en ? "No rigid bodies with positive mass" : "尚无质量为正的刚体");
    for (auto* button : {add, remove})
        button->setAutoDefault(false);
    controls->addWidget(bodies, 1);
    controls->addWidget(add);
    controls->addWidget(remove);
    box->addLayout(controls);
    auto* table = new QTableWidget(0, 10);
    table->setObjectName("inertiaTable");
    table->setHorizontalHeaderLabels({en ? "Body" : "刚体", "ΔX", "ΔY", "ΔZ",
                                      "Ixx", "Iyy", "Izz", "Ixy", "Ixz", "Iyz"});
    table->horizontalHeader()->resizeSection(0, 195);
    table->horizontalHeader()->setMinimumSectionSize(72);
    for (int j = 1; j <= 9; ++j)
        table->horizontalHeader()->setSectionResizeMode(j, QHeaderView::Stretch);
    table->setAlternatingRowColors(true);
    box->addWidget(table);
    auto insert = [&](int id, const QJsonArray& offset, const QJsonArray& moments) {
        const int row = table->rowCount();
        table->insertRow(row);
        const int index = bodies->findData(id);
        auto* label = new QTableWidgetItem(index >= 0 ? bodies->itemText(index)
            : (en ? QString("#%1 · unavailable") : QString("#%1 · 不可用")).arg(id));
        label->setData(Qt::UserRole, id);
        label->setFlags(label->flags() & ~Qt::ItemIsEditable);
        table->setItem(row, 0, label);
        for (int col = 1; col <= 9; ++col) {
            const auto& values = col <= 3 ? offset : moments;
            const int component = col <= 3 ? col - 1 : col - 4;
            const auto val = values.at(component);
            auto* cell = new QTableWidgetItem(val.isDouble() ? QString::number(val.toDouble(), 'g', 17)
                                    : (col >= 4 && col <= 6 ? QString() : QString("0")));
            cell->setTextAlignment(Qt::AlignRight | Qt::AlignVCenter);
            table->setItem(row, col, cell);
        }
        table->setCurrentCell(row, 4);
    };
    for (auto item : task_.dynamicOptions.robotDynamics.value("bodies").toArray()) {
        const auto o = item.toObject();
        insert(o["id"].toInt(), o["com"].toArray(), o["inertia"].toArray());
    }
    connect(add, &QPushButton::clicked, &dlg, [&] {
        const int id = bodies->currentData().toInt();
        for (int row = 0; row < table->rowCount(); ++row)
            if (table->item(row, 0)->data(Qt::UserRole).toInt() == id) {
                table->selectRow(row);
                return;
            }
        insert(id, {}, {});
        table->setFocus();
    });
    connect(remove, &QPushButton::clicked, &dlg, [&] {
        if (table->currentRow() >= 0)
            table->removeRow(table->currentRow());
    });
    auto* hint = new QLabel(en
        ? "Use actual tensor entries for Ixy, Ixz, Iyz. For principal axes, set all three to zero. "
          "Only rigid bodies with three rotational DOFs can use these values."
        : "Ixy、Ixz、Iyz 填张量的非对角分量，若全局轴即主惯量轴可填零。仅具有三个转动自由度的刚体可使用此设置。");
    hint->setWordWrap(true);
    box->addWidget(hint);
    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel);
    box->addWidget(buttons);
    connect(buttons, &QDialogButtonBox::rejected, &dlg, &QDialog::reject);
    connect(buttons, &QDialogButtonBox::accepted, &dlg, [&] {
        QJsonArray settings;
        QSet<int> seen;
        for (int row = 0; row < table->rowCount(); ++row) {
            auto reject = [&](int col, const QString& reason) {
                table->setCurrentCell(row, col);
                QMessageBox::warning(&dlg, "CGCS", (en ? QString("Row %1 · ") : QString("第 %1 行 · ")).arg(row + 1) + reason);
            };
            const int id = table->item(row, 0)->data(Qt::UserRole).toInt();
            if (bodies->findData(id) < 0 || seen.contains(id)) {
                reject(0, en ? "Remove missing or duplicated bodies." : "请删除不存在或重复的刚体。");
                return;
            }
            seen.insert(id);
            QJsonArray offset, moments;
            for (int col = 1; col <= 9; ++col) {
                bool ok = false;
                const double v = table->item(row, col)->text().trimmed().toDouble(&ok);
                if (!ok || !std::isfinite(v)) {
                    reject(col, en ? "Enter a finite value." : "请输入有限数值。");
                    return;
                }
                (col <= 3 ? offset : moments).append(v);
            }
            Eigen::Matrix3d tensor;
            tensor << moments.at(0).toDouble(), moments.at(3).toDouble(), moments.at(4).toDouble(),
                      moments.at(3).toDouble(), moments.at(1).toDouble(), moments.at(5).toDouble(),
                      moments.at(4).toDouble(), moments.at(5).toDouble(), moments.at(2).toDouble();
            Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(tensor, Eigen::EigenvaluesOnly);
            if (solver.info() != Eigen::Success || !solver.eigenvalues().allFinite()
                || solver.eigenvalues().minCoeff() <= 0.
                || 2 * solver.eigenvalues().maxCoeff() > tensor.trace() * (1. + 1.e-10)) {
                reject(4, en ? "Principal moments must be positive. None may exceed the sum of the other two."
                             : "主惯量须为正，任一主惯量不得超过其余两项之和。");
                return;
            }
            settings.append(QJsonObject{{"id", id}, {"com", offset}, {"inertia", moments}});
        }
        if (settings.isEmpty())
            task_.dynamicOptions.robotDynamics.remove("bodies");
        else
            task_.dynamicOptions.robotDynamics.insert("bodies", settings);
        dlg.accept();
    });
    dlg.resize(980, 410);
    dlg.exec();
}

void DynamicAnalysisTaskDialog::setAvailableCableElements(
    const std::vector<std::pair<int, QString>>& cables) {
    availableCables_ = cables;
    // 一次性建好共享条目模型（display=名称，data=单元 id）。断索/驱动表每行的下拉都复用它，
    // 无需各自插入上千项——大模型（千级线单元）下这是编辑弹窗卡顿的主因。
    if (cableItemModel_ == nullptr) {
        cableItemModel_ = new QStandardItemModel(this);
    }
    cableItemModel_->clear();
    cableItemModel_->setColumnCount(1);
    QList<QStandardItem*> rows;
    rows.reserve(static_cast<int>(availableCables_.size()));
    for (const auto& cable : availableCables_) {
        auto* item = new QStandardItem(cable.second);
        item->setData(cable.first, Qt::UserRole); // 与 QComboBox 的 userData 同槽，findData 可用
        item->setEditable(false);
        rows.append(item);
    }
    cableItemModel_->invisibleRootItem()->appendRows(rows);
}

void DynamicAnalysisTaskDialog::setLoadGroupOptions(const std::vector<LoadGroupOption>& groups) {
    loadGroups_ = groups;
    rebuildLoadGroupList();
    rebuildImpactLoadGroupCombo();
}

void DynamicAnalysisTaskDialog::setStaticTaskOptions(const std::vector<StaticTaskOption>& tasks) {
    staticTasks_ = tasks;
    if (baseStaticTaskCombo_ == nullptr) {
        return;
    }
    const QSignalBlocker blocker(baseStaticTaskCombo_);
    baseStaticTaskCombo_->clear();
    if (staticTasks_.empty()) {
        baseStaticTaskCombo_->addItem(QCoreApplication::translate("CGCS", "（无已求解的静力任务，请先求解）"), 0);
        return;
    }
    for (const StaticTaskOption& task : staticTasks_) {
        baseStaticTaskCombo_->addItem(
            task.name.isEmpty() ? QCoreApplication::translate("CGCS", "静力任务 %1").arg(task.id) : task.name,
            task.id);
    }
}

void DynamicAnalysisTaskDialog::updateGroundContactInheritance() {
    if (groundContactCheck_ == nullptr || startStateCombo_ == nullptr
        || baseStaticTaskCombo_ == nullptr) {
        return;
    }
    // 静力解若靠地面支承，动力不勾地面就会在 t=0 失去支承而整体下坠；与荷载工况、
    // 自重一样随所选静力任务继承。静力未考虑地面时仍可单独勾选（如悬挂结构断索落地）。
    bool inherited = false;
    if (!startStateCombo_->currentData().toBool()) {
        const int staticTaskId = baseStaticTaskCombo_->currentData().toInt();
        for (const StaticTaskOption& option : staticTasks_) {
            if (option.id == staticTaskId) {
                inherited = option.groundContact;
                break;
            }
        }
    }
    if (inherited) {
        groundContactCheck_->setChecked(true);
    }
    groundContactCheck_->setEnabled(!inherited);
    groundContactCheck_->setToolTip(
        inherited ? QCoreApplication::translate("CGCS", "所选初始静力工况考虑了地面接触，动力分析随之继承，"
                                   "此处不可取消。\n\n")
                        + groundContactToolTip()
                  : groundContactToolTip());
}

void DynamicAnalysisTaskDialog::setVelocityImpactTargets(
    const std::vector<VelocityImpactTargetOption>& targets) {
    velocityImpactTargets_ = targets;
    rebuildVelocityImpactTargetModel();
}

void DynamicAnalysisTaskDialog::rebuildVelocityImpactTargetModel() {
    if (velocityImpactTargetModel_ == nullptr) {
        velocityImpactTargetModel_ = new QStandardItemModel(this);
    }
    velocityImpactTargetModel_->clear();
    velocityImpactTargetModel_->setColumnCount(1);

    QList<QStandardItem*> rows;
    rows.reserve(static_cast<int>(velocityImpactTargets_.size()));
    for (const VelocityImpactTargetOption& target : velocityImpactTargets_) {
        if (target.id <= 0) {
            continue;
        }
        const QString fallback = velocityTargetFallbackLabel(target.id);
        auto* item = new QStandardItem(target.name.trimmed().isEmpty() ? fallback : target.name);
        item->setData(target.id, Qt::UserRole);
        item->setEditable(false);
        rows.append(item);
    }
    velocityImpactTargetModel_->invisibleRootItem()->appendRows(rows);
}

void DynamicAnalysisTaskDialog::rebuildImpactLoadGroupCombo() {
    if (impactLoadGroupCombo_ == nullptr) {
        return;
    }
    // 保留当前选择，重建后尽量选回同一荷载工况 id。
    const int previous = impactLoadGroupCombo_->currentData().isValid()
                             ? impactLoadGroupCombo_->currentData().toInt()
                             : -1;
    const QSignalBlocker blocker(impactLoadGroupCombo_);
    impactLoadGroupCombo_->clear();
    impactLoadGroupCombo_->addItem(QCoreApplication::translate("CGCS", "（选择荷载工况）"), -1);
    for (const LoadGroupOption& group : loadGroups_) {
        impactLoadGroupCombo_->addItem(
            group.name.isEmpty() ? QCoreApplication::translate("CGCS", "荷载工况 %1").arg(group.id) : group.name,
            group.id);
    }
    const int idx = impactLoadGroupCombo_->findData(previous);
    impactLoadGroupCombo_->setCurrentIndex(idx >= 0 ? idx : 0);
}

void DynamicAnalysisTaskDialog::rebuildLoadGroupList() {
    if (loadGroupList_ == nullptr) {
        return;
    }
    const QSignalBlocker blocker(loadGroupList_);
    loadGroupList_->clear();
    if (loadGroups_.empty()) {
        auto* item = new QListWidgetItem(QCoreApplication::translate("CGCS", "（模型中没有荷载工况）"), loadGroupList_);
        item->setFlags(item->flags() & ~Qt::ItemIsUserCheckable & ~Qt::ItemIsSelectable);
        return;
    }
    const std::vector<int>& active = task_.options.activeLoadGroupIds;
    // 旧版任务可直接选择自重组，新版任务可单独设置 considerSelfWeight。
    // 空荷载列表同样是有效选择，复核或重开时不能擅自启用自重。
    for (const LoadGroupOption& group : loadGroups_) {
        auto* item = new QListWidgetItem(
            group.name.isEmpty() ? QCoreApplication::translate("CGCS", "荷载工况 %1").arg(group.id) : group.name,
            loadGroupList_);
        item->setData(Qt::UserRole, group.id);
        item->setFlags(item->flags() | Qt::ItemIsUserCheckable);
        const bool checked = std::find(active.begin(), active.end(), group.id) != active.end()
                             || (task_.options.considerSelfWeight && isSelfWeightGroup(group));
        item->setCheckState(checked ? Qt::Checked : Qt::Unchecked);
    }
}

std::vector<int> DynamicAnalysisTaskDialog::checkedLoadGroupIds() const {
    std::vector<int> ids;
    if (loadGroupList_ == nullptr) {
        return ids;
    }
    for (int row = 0; row < loadGroupList_->count(); ++row) {
        QListWidgetItem* item = loadGroupList_->item(row);
        if (item != nullptr && (item->flags() & Qt::ItemIsUserCheckable)
            && item->checkState() == Qt::Checked) {
            ids.push_back(item->data(Qt::UserRole).toInt());
        }
    }
    return ids;
}

void DynamicAnalysisTaskDialog::addRuptureRow(int elementId, double ruptureTime) {
    if (ruptureTable_ == nullptr) {
        return;
    }
    const int row = ruptureTable_->rowCount();
    ruptureTable_->insertRow(row);
    auto* combo = new gt::ui::SmartComboBox(ruptureTable_);
    configureCableCombo(combo, cableItemModel_, elementId);
    ruptureTable_->setCellWidget(row, 0, combo);
    auto* timeSpin = new gt::ui::SmartDoubleSpinBox(ruptureTable_);
    timeSpin->setDecimals(4);
    timeSpin->setRange(0.0, 1.0e6);
    timeSpin->setValue(ruptureTime);
    ruptureTable_->setCellWidget(row, 1, timeSpin);
}

void DynamicAnalysisTaskDialog::addDriveRow(int elementId,
                                            double startTime,
                                            double duration,
                                            double deltaLength) {
    if (driveTable_ == nullptr) {
        return;
    }
    const int row = driveTable_->rowCount();
    driveTable_->insertRow(row);
    auto* combo = new gt::ui::SmartComboBox(driveTable_);
    configureCableCombo(combo, cableItemModel_, elementId);
    driveTable_->setCellWidget(row, 0, combo);
    auto* startSpin = new gt::ui::SmartDoubleSpinBox(driveTable_);
    startSpin->setDecimals(4);
    startSpin->setRange(0.0, 1.0e6);
    startSpin->setValue(startTime);
    driveTable_->setCellWidget(row, 1, startSpin);
    auto* durationSpin = new gt::ui::SmartDoubleSpinBox(driveTable_);
    durationSpin->setDecimals(4);
    durationSpin->setRange(0.0, 1.0e6);
    durationSpin->setValue(duration);
    driveTable_->setCellWidget(row, 2, durationSpin);
    auto* deltaSpin = new gt::ui::SmartDoubleSpinBox(driveTable_);
    deltaSpin->setDecimals(6);
    deltaSpin->setRange(-1.0e6, 1.0e6);
    deltaSpin->setSingleStep(0.01);
    deltaSpin->setValue(deltaLength);
    driveTable_->setCellWidget(row, 3, deltaSpin);
    auto* schedule = new QPushButton;
    schedule->setObjectName("editCableSchedule");
    schedule->setAutoDefault(false);
    driveTable_->setCellWidget(row, 4, schedule);
    connect(schedule, &QPushButton::clicked, this, [this, schedule] {
        // The row index can change when another cable is removed.
        for (int i = 0; i < driveTable_->rowCount(); ++i)
            if (driveTable_->cellWidget(i, 4) == schedule) {
                editCableSchedule(i);
                break;
            }
    });
    updateCableScheduleDisplay(row);
}

void DynamicAnalysisTaskDialog::updateCableScheduleDisplay(int row) {
    const auto points = driveTable_->cellWidget(row, 0)->property("timeDeltaTable").toJsonArray();
    const bool en = gt::ui::isEnglish();
    auto* button = qobject_cast<QPushButton*>(driveTable_->cellWidget(row, 4));
    button->setText(points.isEmpty() ? (en ? "Ramp…" : "线性…")
                                     : (en ? QString("%1 knots…") : QString("%1 点…")).arg(points.size()));
    for (int col = 1; col <= 3; ++col) {
        auto* spin = qobject_cast<QDoubleSpinBox*>(driveTable_->cellWidget(row, col));
        spin->setEnabled(points.isEmpty());
        spin->setToolTip(points.isEmpty() ? QString() :
            (en ? "First time, time span and final ΔL. Open the schedule for all knots."
                : "表中显示首时刻、跨度和末值。点击时程按钮可查看或修改全部点。"));
        if (!points.isEmpty()) {
            const double start = points.first().toArray().at(0).toDouble();
            const auto last = points.last().toArray();
            spin->setValue(col == 1 ? start : col == 2 ? last.at(0).toDouble() - start : last.at(1).toDouble());
        }
    }
}

void DynamicAnalysisTaskDialog::editCableSchedule(int row) {
    const bool en = gt::ui::isEnglish();
    auto* cell = driveTable_->cellWidget(row, 0);
    auto points = cell->property("timeDeltaTable").toJsonArray();
    QDialog dialog(this);
    dialog.setWindowTitle(en ? "Cable rest length" : "索原长时程");
    auto* layout = new QVBoxLayout(&dialog);
    auto* useTable = new QCheckBox(en ? "Use piecewise linear schedule" : "使用分段线性时程");
    useTable->setObjectName("useCableTable");
    useTable->setChecked(true);
    layout->addWidget(useTable);
    auto* hint = new QLabel(en
        ? "One time (s) and ΔL (m) per row. Paste two columns from a spreadsheet. End values are held. "
          "Uncheck to discard the points and use the ramp on the main page."
        : "每行填写时间 (s) 和原长变化 ΔL (m)，可粘贴表格的两列数值。区间外保持端点值。取消勾选并确认后将丢弃分段点，使用主表的单段斜坡。");
    hint->setWordWrap(true);
    layout->addWidget(hint);
    auto* text = new QPlainTextEdit;
    text->setObjectName("cableSchedulePoints");
    if (points.isEmpty()) {
        const auto read = [&](int col) {
            return qobject_cast<QDoubleSpinBox*>(driveTable_->cellWidget(row, col))->value();
        };
        points.append(QJsonArray{read(1), 0.});
        points.append(QJsonArray{read(1) + std::max(read(2), timeStepSpin_->value()), read(3)});
    }
    QStringList lines;
    for (auto p : points) {
        const auto pair = p.toArray();
        lines << QString::number(pair.at(0).toDouble(), 'g', 17) + "\t" +
                 QString::number(pair.at(1).toDouble(), 'g', 17);
    }
    text->setPlainText(lines.join('\n'));
    connect(useTable, &QCheckBox::toggled, text, &QWidget::setEnabled);
    layout->addWidget(text);
    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel);
    layout->addWidget(buttons);
    connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
    connect(buttons, &QDialogButtonBox::accepted, &dialog, [&] {
        QJsonArray table;
        if (useTable->isChecked()) {
            double prev = -1.;
            int number = 0;
            for (const auto& line : text->toPlainText().split('\n')) {
                ++number;
                if (line.trimmed().isEmpty())
                    continue;
                const auto fields = line.trimmed().split(QRegularExpression("[,，\\s]+"), Qt::SkipEmptyParts);
                bool validTime = false, validLength = false;
                const double t = fields.value(0).toDouble(&validTime);
                const double delta = fields.value(1).toDouble(&validLength);
                if (fields.size() != 2 || !validTime || !validLength || !std::isfinite(t)
                    || !std::isfinite(delta) || t < 0 || t <= prev) {
                    QMessageBox::warning(&dialog, "CGCS",
                        (en ? QString("Check row %1. Enter two finite numbers. Times must be nonnegative and increasing.")
                            : QString("请检查第 %1 行。每行须有两个有限数值，时间非负且严格递增。")).arg(number));
                    return;
                }
                table.append(QJsonArray{t, delta});
                prev = t;
            }
            if (table.isEmpty()) {
                QMessageBox::warning(&dialog, "CGCS", en ? "Enter at least one knot." : "请至少输入一个时程点。");
                return;
            }
        }
        cell->setProperty("timeDeltaTable", table);
        updateCableScheduleDisplay(row);
        dialog.accept();
    });
    dialog.resize(475, 380);
    dialog.exec();
}

void DynamicAnalysisTaskDialog::addVelocityImpactRow(
    int targetId,
    const std::array<double, 3>& direction,
    double speed,
    double applicationTime) {
    if (velocityImpactTable_ == nullptr) {
        return;
    }
    if (velocityImpactTargetModel_ == nullptr) {
        rebuildVelocityImpactTargetModel();
    }

    const int row = velocityImpactTable_->rowCount();
    velocityImpactTable_->insertRow(row);

    auto* targetCombo = new gt::ui::SmartComboBox(velocityImpactTable_);
    targetCombo->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
    targetCombo->setMinimumContentsLength(8);
    targetCombo->setMaxVisibleItems(24);
    if (velocityImpactTargetModel_ != nullptr && velocityImpactTargetModel_->rowCount() > 0) {
        targetCombo->setModel(velocityImpactTargetModel_);
        int matchedIndex = -1;
        for (int index = 0; index < targetCombo->count(); ++index) {
            if (targetCombo->itemData(index, Qt::UserRole).toInt() == targetId) {
                matchedIndex = index;
                break;
            }
        }
        if (matchedIndex < 0 && targetId > 0) {
            const QString label = velocityTargetFallbackLabel(targetId)
                                  + QCoreApplication::translate("CGCS", "（模型中未找到）");
            auto* item = new QStandardItem(label);
            item->setData(targetId, Qt::UserRole);
            item->setEditable(false);
            velocityImpactTargetModel_->appendRow(item);
            matchedIndex = velocityImpactTargetModel_->rowCount() - 1;
        }
        targetCombo->setCurrentIndex(matchedIndex >= 0 ? matchedIndex : 0);
    } else {
        targetCombo->addItem(velocityTargetFallbackLabel(targetId), targetId);
    }
    velocityImpactTable_->setCellWidget(row, 0, targetCombo);

    const double directionNorm =
        std::sqrt(direction[0] * direction[0]
                  + direction[1] * direction[1]
                  + direction[2] * direction[2]);
    const bool hasFiniteVelocity = std::isfinite(speed) && std::isfinite(directionNorm)
                                   && directionNorm > 1.0e-12;
    for (int component = 0; component < 3; ++component) {
        auto* velocitySpin = new gt::ui::SmartDoubleSpinBox(velocityImpactTable_);
        velocitySpin->setDecimals(4);
        velocitySpin->setRange(-1.0e9, 1.0e9);
        velocitySpin->setSingleStep(0.1);
        velocitySpin->setButtonSymbols(QAbstractSpinBox::NoButtons);
        velocitySpin->setMaximumWidth(68);
        const double velocity = hasFiniteVelocity
                                    ? speed * direction[static_cast<std::size_t>(component)]
                                          / directionNorm
                                    : 0.0;
        velocitySpin->setValue(std::isfinite(velocity) ? velocity : 0.0);
        velocitySpin->setToolTip(QCoreApplication::translate("CGCS", "全局速度分量。"));
        velocityImpactTable_->setCellWidget(row, component + 1, velocitySpin);
    }
    auto* timeSpin = new gt::ui::SmartDoubleSpinBox(velocityImpactTable_);
    timeSpin->setDecimals(6);
    timeSpin->setRange(0.0, 1.0e6);
    timeSpin->setSingleStep(0.05);
    timeSpin->setButtonSymbols(QAbstractSpinBox::NoButtons);
    timeSpin->setMaximumWidth(84);
    timeSpin->setValue(std::isfinite(applicationTime) ? std::max(0.0, applicationTime) : 0.0);
    timeSpin->setToolTip(
        QCoreApplication::translate("CGCS", "t=0 设置初速度；t>0 在第一个不早于该时刻的收敛时间步施加一次"
                       "速度增量。精确事件时刻应与动力时间步对齐。"));
    velocityImpactTable_->setCellWidget(row, 4, timeSpin);
}

void DynamicAnalysisTaskDialog::addPickedCable(int elementId) {
    if (elementId <= 0) {
        return;
    }
    // 按当前分析类型路由：驱动页回填驱动行，其余回填断索行（均去重）。
    if (analysisTypeCombo_ != nullptr
        && analysisTypeCombo_->currentData().toString() == QStringLiteral("driven")) {
        if (driveTable_ == nullptr) {
            return;
        }
        for (int row = 0; row < driveTable_->rowCount(); ++row) {
            auto* combo = qobject_cast<QComboBox*>(driveTable_->cellWidget(row, 0));
            if (combo != nullptr && combo->currentData().toInt() == elementId) {
                return;
            }
        }
        addDriveRow(elementId, 0.0,
                    0.5 * (totalTimeSpin_ != nullptr ? totalTimeSpin_->value() : 1.0), -0.1);
        return;
    }
    if (ruptureTable_ == nullptr) {
        return;
    }
    // 去重：已有该单元的断索行则不重复添加。
    for (int row = 0; row < ruptureTable_->rowCount(); ++row) {
        auto* combo = qobject_cast<QComboBox*>(ruptureTable_->cellWidget(row, 0));
        if (combo != nullptr && combo->currentData().toInt() == elementId) {
            return;
        }
    }
    const double defaultTime = 0.2 * (totalTimeSpin_ != nullptr ? totalTimeSpin_->value() : 1.0);
    addRuptureRow(elementId, defaultTime);
}

void DynamicAnalysisTaskDialog::addPickedVelocityNode(int generalizedNodeId) {
    if (generalizedNodeId <= 0 || velocityImpactTable_ == nullptr) {
        return;
    }
    // 同一节点允许在多个时刻重复施加速度增量，因此每次拾取都新建一个事件行。
    addVelocityImpactRow(generalizedNodeId, {0.0, 0.0, -1.0}, 1.0, 0.0);
    velocityImpactTable_->selectRow(velocityImpactTable_->rowCount() - 1);
}

void DynamicAnalysisTaskDialog::setTask(const gt::analysis::AnalysisTask& task,
                                        bool useAutomaticOutputStrideDefault) {
    delete driveSolverPanel_;
    driveSolverPanel_ = nullptr;
    delete rigidSettings_;
    rigidSettings_ = nullptr;
    automaticOutputStrideDefault_ = useAutomaticOutputStrideDefault;
    task_ = task;
    if (useAutomaticOutputStrideDefault && motorSearchModel_ &&
        !task_.dynamicOptions.robotDynamics.contains("jointDrives")) {
        const auto fresh = gt::analysis::makeJointDriveTask(task.id, task.name, *motorSearchModel_, {});
        task_.dynamicOptions.robotDynamics.insert("jointDrives", fresh.dynamicOptions.robotDynamics.value("jointDrives"));
        task_.dynamicOptions.useJointMotors = false;
    }
    // Legacy rigid-body motors still need the standalone schedules page.
    // Keep its role stable if the user edits or removes motors in Advanced JSON.
    auto& o = task_.dynamicOptions;
    const bool unified = property("unifiedDriveHost").toBool();
    const bool drive = o.analysisType == "driven";
    const bool curveEditor = unified && drive && o.robotDynamics.value("motors").toArray().isEmpty();
    driveTable_->setProperty("managedByCurveEditor", curveEditor);
    rebuildFromTask();
    if (!unified) return;

    // Keep the original combo and stack indices aligned for impact analysis.
    const int index = analysisTypeCombo_->findData("driven");
    if (auto* items = qobject_cast<QStandardItemModel*>(analysisTypeCombo_->model()))
        if (auto* item = items->item(index)) item->setEnabled(drive);
    if (auto* list = qobject_cast<QListView*>(analysisTypeCombo_->view())) list->setRowHidden(index, !drive);

    const bool statics = curveEditor && o.robotDynamics.value("quasiStatic").toBool();
    const bool en = gt::ui::isEnglish();
    setWindowTitle(curveEditor ? (en ? "Advanced drive settings" : "驱动高级参数")
                               : QCoreApplication::translate("CGCS", "动力时程分析设置"));
    typeHeader_->setVisible(!curveEditor);
    advancedButton_->setVisible(!curveEditor);
    // The drive editor owns friction and contact switches. Keep the hidden
    // ground control synchronized for inheritance from static initial states.
    basicForm_->setRowVisible(contactTools_, !curveEditor);
    if (groundRow_) {
        basicForm_->setRowVisible(groundRow_, !curveEditor);
    } else {
        basicForm_->setRowVisible(groundContactCheck_, !curveEditor);
        basicForm_->setRowVisible(frictionMuSpin_, !curveEditor);
    }
    basicForm_->setRowVisible(timeStepSpin_, !statics);
    basicForm_->setRowVisible(totalTimeSpin_, !statics);
    basicForm_->setRowVisible(massModelCombo_, !statics);
    basicForm_->setRowVisible(integratorCombo_, !statics);
    motorsEnabled_->setVisible(!curveEditor);
    motorSearchButton_->setVisible(!statics);
    if (auto* hint = findChild<QLabel*>("driveScheduleHint")) hint->setVisible(!curveEditor);
    auto* group = qobject_cast<QGroupBox*>(driveTable_->parentWidget());
    if (!group) return;
    driveTable_->setVisible(!curveEditor);
    for (auto* b : group->findChildren<QPushButton*>()) b->setVisible(!curveEditor);
    group->setTitle(curveEditor ? (en ? "Drive targets" : "驱动对象") : (en ? "Cable drives" : "索驱动计划"));
    driveSummary_->setVisible(curveEditor);
    drivenLayout_->setAlignment(curveEditor ? Qt::AlignTop : Qt::Alignment());
    if (!curveEditor) return;

    motorOverrideButton_->hide();
    driveSummary_->setText((en ? QString("Cables or spans  %1     Chambers  %2     Support axes  %3")
                               : QString("索及索段  %1      气室  %2      支座方向  %3"))
        .arg(o.cableDrives.size()).arg(o.robotDynamics.value("inflationDrives").toArray().size())
        .arg(o.robotDynamics.value("supportDrives").toArray().size()));
    driveSolverPanel_ = createSolverPanel(o, automaticOutputStrideDefault_, true);
    drivenLayout_->insertWidget(0, driveSolverPanel_);
    rigidSettings_ = contactSettings_->createRigidSettings(this);
    commonLayout_->insertWidget(commonLayout_->count() - 1, rigidSettings_);
    if (auto* splitter = findChild<QSplitter*>()) splitter->setSizes({480, 500});
    const QSize available = screen()->availableGeometry().size() - QSize(32, 70);
    resize(gt::ui::dps(en ? 1070 : 980, statics ? 540 : 660).boundedTo(available));
}

void DynamicAnalysisTaskDialog::rebuildFromTask() {
    auto& options = task_.dynamicOptions;

    motorsEnabled_->setChecked(options.useJointMotors);
    refreshMotorSummary();
    const QString type = options.analysisType.trimmed().toLower();
    const int typeIdx = std::max(0, analysisTypeCombo_->findData(type));
    {
        // Changing the analysis type by hand resets the damping model.
        // Loading an existing task must keep its explicit model.
        const QSignalBlocker block(analysisTypeCombo_);
        analysisTypeCombo_->setCurrentIndex(typeIdx);
    }
    typeStack_->setCurrentIndex(typeIdx);

    totalTimeSpin_->setValue(options.totalTime > 0.0 ? options.totalTime : 10.0);
    timeStepSpin_->setValue(options.timeStep > 0.0 ? options.timeStep : 2.0e-3);
    contactSettings_->load(options);
    integratorCombo_->setCurrentIndex(
        options.integrator == gt::analysis::DynamicIntegrator::HHTAlpha ? 1 : 0);
    massModelCombo_->setCurrentIndex(
        options.massModel.trimmed().toLower() == QStringLiteral("consistent") ? 0 : 1);
    startStateCombo_->setCurrentIndex(options.startFromCurrentState ? 1 : 0);
    if (baseStaticTaskCombo_ != nullptr) {
        const int idx = baseStaticTaskCombo_->findData(options.baseStaticTaskId);
        baseStaticTaskCombo_->setCurrentIndex(idx >= 0 ? idx : 0);
        baseStaticTaskCombo_->setEnabled(!options.startFromCurrentState);
    }
    if (loadGroupList_ != nullptr) {
        loadGroupList_->setEnabled(options.startFromCurrentState);
    }
    updateGroundContactInheritance();

    // Advanced edits stay in the task-local copy used by resultTask() and optimization.
    options.dampingModel = options.dampingModel.trimmed().toLower();
    if (options.dampingModel.isEmpty())
        options.dampingModel = type == QStringLiteral("cable_rupture") ? QStringLiteral("stiffness")
                                                                      : QStringLiteral("rayleigh");
    options.outputEveryNSteps = automaticOutputStrideDefault_
                                 ? gt::analysis::defaultDynamicOutputEveryNSteps(timeStepSpin_->value())
                                 : std::max(1, options.outputEveryNSteps);
    if (!driveTable_->property("managedByCurveEditor").toBool())
        options.cableFrictionMu = std::clamp(options.cableFrictionMu, 0., 5.);
    options.contactStepsPerPeriod = std::clamp(options.contactStepsPerPeriod, 10, 1000);
    options.maxAutomaticContactSubsteps = std::clamp(options.maxAutomaticContactSubsteps, 1, 100000);
    options.maxNewtonIterations = std::max(1, options.maxNewtonIterations);
    options.linearSolver = options.linearSolver.trimmed().toLower();
    if (options.linearSolver.isEmpty()) options.linearSolver = QStringLiteral("auto");

    // 已保存的地面运动：作为波库条目载入并选到对应方向。
    populateWavePool(); // 重置为内置波
    for (const gt::analysis::DynamicGroundMotion& gm : options.groundMotions) {
        if (gm.accelTable.size() < 2) {
            continue;
        }
        const int dir = std::clamp(gm.direction, 0, 2);
        gt::analysis::GroundMotionRecord record;
        record.name = gm.name.isEmpty() ? QCoreApplication::translate("CGCS", "已保存波 %1").arg(dir) : gm.name;
        record.accelTable = gm.accelTable;
        record.dt = record.accelTable[1][0] - record.accelTable[0][0];
        record.duration = record.accelTable.back()[0] - record.accelTable.front()[0];
        record.pga = 0.0;
        for (const auto& p : record.accelTable) {
            record.pga = std::max(record.pga, std::abs(p[1]));
        }
        const int idx = addPoolEntry(record);
        refreshDirectionCombos();
        const int comboIdx = dirWaveCombo_[dir]->findData(idx);
        if (comboIdx >= 0) {
            dirWaveCombo_[dir]->setCurrentIndex(comboIdx);
        }
        dirScaleSpin_[dir]->setValue(gm.scale);
    }
    updateWaveInfoLabel();

    // 断索事件载入表。
    if (ruptureTable_ != nullptr) {
        ruptureTable_->setRowCount(0);
        for (const gt::analysis::CableRuptureEvent& ev : options.cableRuptures) {
            addRuptureRow(ev.elementId, ev.ruptureTime);
        }
    }
    // 自动识别断索（应力触发）载入：阈值以 Pa 存储，界面用 MPa 显示。
    if (autoRuptureCheck_ != nullptr) {
        autoRuptureCheck_->setChecked(options.autoRuptureByStress);
    }
    if (ruptureStressSpin_ != nullptr) {
        const double thresholdMPa = options.ruptureStressThreshold > 0.0
                                        ? options.ruptureStressThreshold * 1.0e-6
                                        : 1770.0;
        ruptureStressSpin_->setValue(thresholdMPa);
        ruptureStressSpin_->setEnabled(options.autoRuptureByStress);
    }

    // Store the knots on the row, so editing, reordering or deleting other rows
    // cannot collapse a loading/unloading cycle to its (often zero) final value.
    if (driveTable_ && !driveTable_->property("managedByCurveEditor").toBool()) {
        driveTable_->setRowCount(0);
        for (const auto& drive : options.cableDrives) {
            addDriveRow(drive.elementId, drive.startTime, drive.duration, drive.deltaLength);
            if (!drive.timeDeltaTable.empty()) {
                QJsonArray points;
                for (const auto& pair : drive.timeDeltaTable)
                    points.append(QJsonArray{pair[0], pair[1]});
                const int row = driveTable_->rowCount() - 1;
                auto* cell = driveTable_->cellWidget(row, 0);
                cell->setProperty("scheduleIndex", int(&drive - options.cableDrives.data()));
                cell->setProperty("timeDeltaTable", points);
                updateCableScheduleDisplay(row);
            }
        }
    }

    // 冲击荷载载入：取第一个荷载工况（GUI 仅编辑单个冲击工况）。
    rebuildImpactLoadGroupCombo();
    if (impactLoadGroupCombo_ != nullptr && impactPulseShapeCombo_ != nullptr
        && !options.loadCases.empty()) {
        const gt::analysis::DynamicLoadCase& lc = options.loadCases.front();
        const int groupId =
            lc.sourceLoadGroupIds.empty() ? -1 : lc.sourceLoadGroupIds.front();
        const int comboIdx = impactLoadGroupCombo_->findData(groupId);
        impactLoadGroupCombo_->setCurrentIndex(comboIdx >= 0 ? comboIdx : 0);
        impactPulseShapeCombo_->setCurrentIndex(
            lc.timeFunction == gt::analysis::DynamicLoadTimeFunction::HalfSinePulse ? 1 : 0);
        impactAmplitudeSpin_->setValue(lc.amplitude);
        impactStartSpin_->setValue(lc.startTime);
        impactDurationSpin_->setValue(lc.duration > 0.0 ? lc.duration : 0.1);
    }

    if (velocityImpactTable_ != nullptr) {
        velocityImpactTable_->setRowCount(0);
        for (const gt::analysis::DynamicVelocityImpact& impact : options.velocityImpacts) {
            if (impact.targetKind != gt::analysis::DynamicVelocityTargetKind::Node) {
                continue;
            }
            addVelocityImpactRow(impact.targetId,
                                 impact.direction,
                                 impact.speed,
                                 impact.applicationTime);
        }
    }

    // 静力荷载工况按任务里已激活的工况勾选。
    rebuildLoadGroupList();
}

gt::analysis::AnalysisTask DynamicAnalysisTaskDialog::resultTask() const {
    gt::analysis::AnalysisTask task = task_;
    gt::analysis::DynamicAnalysisOptions& options = task.dynamicOptions;

    // 静力荷载工况：写入 task.options，运行期会据此填 tables.loadTable，使残差带恒载、
    // 结构绕带载平衡态振动（runBackgroundDynamicSolve 据 activeLoadGroupIds 自动开 considerLoads）。
    if (!loadGroups_.empty()) {
        auto& ids = task.options.activeLoadGroupIds;
        ids = checkedLoadGroupIds();
        // 建表会独立叠加自重。只保留一处开关，取消勾选也要清除原有的 true。
        const auto weight = std::find_if(loadGroups_.begin(), loadGroups_.end(), isSelfWeightGroup);
        if (weight != loadGroups_.end())
            task.options.considerSelfWeight = std::erase(ids, weight->id) != 0;
        task.options.considerLoads = !ids.empty();
    }

    options.analysisType = analysisTypeCombo_->currentData().toString();
    options.totalTime = totalTimeSpin_->value();
    options.timeStep = timeStepSpin_->value();
    contactSettings_->save(options);
    task.options.considerGroundContact = options.considerGroundContact;
    task.options.includeRigidContact = options.rigidBodyContact;
    options.integrator = integratorCombo_->currentData().toString() == QStringLiteral("hht")
                             ? gt::analysis::DynamicIntegrator::HHTAlpha
                             : gt::analysis::DynamicIntegrator::Newmark;
    options.massModel = massModelCombo_->currentData().toString();
    options.useJointMotors = motorsEnabled_->isChecked();
    options.startFromCurrentState = startStateCombo_->currentData().toBool();
    options.baseStaticTaskId =
        baseStaticTaskCombo_ != nullptr && baseStaticTaskCombo_->currentData().isValid()
            ? baseStaticTaskCombo_->currentData().toInt()
            : 0;
    // 驱动任务可直接指定瑞雷系数。其他模式由阻尼比和模态频率反算。
    const bool preserveRayleigh = property("unifiedDriveHost").toBool() && options.analysisType == "driven"
                                  && options.dampingRatio == 0.;
    if (!preserveRayleigh) {
        options.rayleighAlphaM = 0.;
        options.rayleighBetaK = 0.;
    }
    options.frictionalCables.clear(); // 运行期由 MainWindow 收集
    options.storeDeformedNodeTables = true;

    options.groundMotions.clear();
    options.loadCases.clear();
    // initialCondition 可能由脚本/旧项目直接给定；编辑 GUI 任务时必须保留。
    // 新增的可编辑速度冲击单独存入 velocityImpacts，运行前再展开到求解自由度。
    options.velocityImpacts.clear();
    options.cableRuptures.clear();
    options.autoRuptureByStress = false;
    options.ruptureStressThreshold = 0.0;
    // The unified editor owns groups and span indices. Do not round-trip
    // them through the legacy table, even for a temporary optimization trial.
    const bool preserveCables = driveTable_ && driveTable_->property("managedByCurveEditor").toBool();
    if (!preserveCables) options.cableDrives.clear();
    if (!preserveCables && options.analysisType == QStringLiteral("driven") && driveTable_ != nullptr) {
        for (int row = 0; row < driveTable_->rowCount(); ++row) {
            auto* combo = qobject_cast<QComboBox*>(driveTable_->cellWidget(row, 0));
            auto* startSpin = qobject_cast<QDoubleSpinBox*>(driveTable_->cellWidget(row, 1));
            auto* durationSpin = qobject_cast<QDoubleSpinBox*>(driveTable_->cellWidget(row, 2));
            auto* deltaSpin = qobject_cast<QDoubleSpinBox*>(driveTable_->cellWidget(row, 3));
            if (combo == nullptr || startSpin == nullptr || durationSpin == nullptr
                || deltaSpin == nullptr) {
                continue;
            }
            gt::analysis::DrivenCableSchedule drive;
            const auto points = combo->property("timeDeltaTable").toJsonArray();
            if (!points.isEmpty()) {
                const auto index = combo->property("scheduleIndex");
                if (index.isValid())
                    drive = task_.dynamicOptions.cableDrives.at(index.toInt());
                drive.elementId = combo->currentData().toInt();
                drive.timeDeltaTable.clear();
                for (const auto point : points) {
                    const auto pair = point.toArray();
                    drive.timeDeltaTable.push_back({pair.at(0).toDouble(), pair.at(1).toDouble()});
                }
                options.cableDrives.push_back(std::move(drive));
                continue;
            }
            drive.elementId = combo->currentData().toInt();
            drive.startTime = startSpin->value();
            drive.duration = durationSpin->value();
            drive.deltaLength = deltaSpin->value();
            if (drive.elementId > 0 && drive.deltaLength != 0.0) {
                options.cableDrives.push_back(std::move(drive));
            }
        }
    }

    if (options.analysisType == QStringLiteral("cable_rupture")
        && ruptureTable_ != nullptr) {
        for (int row = 0; row < ruptureTable_->rowCount(); ++row) {
            auto* combo = qobject_cast<QComboBox*>(ruptureTable_->cellWidget(row, 0));
            auto* timeSpin = qobject_cast<QDoubleSpinBox*>(ruptureTable_->cellWidget(row, 1));
            if (combo == nullptr || timeSpin == nullptr) {
                continue;
            }
            gt::analysis::CableRuptureEvent ev;
            ev.elementId = combo->currentData().toInt();
            ev.ruptureTime = timeSpin->value();
            if (ev.elementId > 0) {
                options.cableRuptures.push_back(ev);
            }
        }
        // 自动识别断索（应力触发）：界面 MPa → 存储 Pa。
        options.autoRuptureByStress =
            autoRuptureCheck_ != nullptr && autoRuptureCheck_->isChecked();
        options.ruptureStressThreshold =
            ruptureStressSpin_ != nullptr ? ruptureStressSpin_->value() * 1.0e6 : 0.0;
    }

    if (options.analysisType == QStringLiteral("impact") && impactLoadGroupCombo_ != nullptr) {
        const int groupId = impactLoadGroupCombo_->currentData().toInt();
        if (groupId > 0) {
            gt::analysis::DynamicLoadCase lc;
            lc.name = impactLoadGroupCombo_->currentText();
            lc.sourceLoadGroupIds.push_back(groupId);
            // 空间力（nodalForces）由运行期用模型解析；这里只存工况引用与时间函数。
            lc.timeFunction =
                impactPulseShapeCombo_->currentData().toString() == QStringLiteral("half_sine")
                    ? gt::analysis::DynamicLoadTimeFunction::HalfSinePulse
                    : gt::analysis::DynamicLoadTimeFunction::Rectangular;
            lc.amplitude = impactAmplitudeSpin_->value();
            lc.startTime = impactStartSpin_->value();
            lc.duration = impactDurationSpin_->value();
            options.loadCases.push_back(std::move(lc));
        }

        if (velocityImpactTable_ != nullptr) {
            for (int row = 0; row < velocityImpactTable_->rowCount(); ++row) {
                auto* targetCombo =
                    qobject_cast<QComboBox*>(velocityImpactTable_->cellWidget(row, 0));
                auto* xSpin =
                    qobject_cast<QDoubleSpinBox*>(velocityImpactTable_->cellWidget(row, 1));
                auto* ySpin =
                    qobject_cast<QDoubleSpinBox*>(velocityImpactTable_->cellWidget(row, 2));
                auto* zSpin =
                    qobject_cast<QDoubleSpinBox*>(velocityImpactTable_->cellWidget(row, 3));
                auto* timeSpin =
                    qobject_cast<QDoubleSpinBox*>(velocityImpactTable_->cellWidget(row, 4));
                if (targetCombo == nullptr || xSpin == nullptr || ySpin == nullptr
                    || zSpin == nullptr || timeSpin == nullptr) {
                    continue;
                }
                gt::analysis::DynamicVelocityImpact impact;
                impact.targetKind = gt::analysis::DynamicVelocityTargetKind::Node;
                impact.targetId = targetCombo->currentData(Qt::UserRole).toInt();
                impact.direction = {xSpin->value(), ySpin->value(), zSpin->value()};
                impact.applicationTime = timeSpin->value();

                const double speed =
                    std::sqrt(impact.direction[0] * impact.direction[0]
                              + impact.direction[1] * impact.direction[1]
                              + impact.direction[2] * impact.direction[2]);
                if (impact.targetId <= 0 || !std::isfinite(speed) || speed <= 1.0e-12) {
                    continue;
                }
                impact.speed = speed;
                for (double& component : impact.direction) {
                    component /= speed;
                }
                options.velocityImpacts.push_back(impact);
            }
        }
    }

    if (options.analysisType == QStringLiteral("seismic")) {
        for (int d = 0; d < 3; ++d) {
            if (dirWaveCombo_[d] == nullptr) {
                continue;
            }
            const int poolIdx = dirWaveCombo_[d]->currentData().toInt();
            if (poolIdx < 0 || poolIdx >= static_cast<int>(wavePool_.size())) {
                continue;
            }
            gt::analysis::DynamicGroundMotion gm;
            gm.name = wavePool_[static_cast<std::size_t>(poolIdx)].name;
            gm.direction = d;
            gm.scale = dirScaleSpin_[d]->value();
            gm.accelTable = wavePool_[static_cast<std::size_t>(poolIdx)].accelTable;
            options.groundMotions.push_back(gm);
        }
    }
    return task;
}
