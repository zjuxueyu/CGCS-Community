#include "dialogs/JointDrivePanel.h"
#include "analysis/CableJumpProject.h"
#include "ui/JointMotorEditor.h"
#include "ui/UiLanguage.h"
#include "ui/UiScale.h"
#include <QCheckBox>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QDialog>
#include <QDialogButtonBox>
#include <QProgressDialog>
#include <QPushButton>
#include <QSpinBox>
#include <QTimer>
#include <QFormLayout>
#include <QHeaderView>
#include <QJsonArray>
#include <QLabel>
#include <QListWidget>
#include <QMessageBox>
#include <QTableWidget>
#include <QVBoxLayout>
#include <algorithm>
#include <future>

namespace {
QString label(const char* zh, const char* en) {
    return QString::fromUtf8(gt::ui::isEnglish() ? en : zh);
}

QString commandName(const gt::model::JointMotor& motor) {
    const bool linear = motor.axis == "translation";
    if (motor.mode == "power") return label("功率", "Power") + " (W)";
    if (motor.mode == "effort")
        return linear ? label("力 (N)", "Force (N)") : label("转矩 (N·m)", "Torque (N·m)");
    if (motor.mode == "velocity")
        return label("速度", "Speed") + (linear ? " (m/s)" : " (rad/s)");
    return label("位置", "Position") + (linear ? " (m)" : " (rad)");
}
}

JointDrivePanel::JointDrivePanel(QWidget* parent) : QWidget(parent) {
    auto* layout = new QVBoxLayout(this);
    layout->setContentsMargins(0, 0, 0, 0);
    hint_ = new QLabel(this);
    hint_->setWordWrap(true);
    layout->addWidget(hint_);
    axes_ = new QTableWidget(0, 4, this);
    axes_->setObjectName("driveMotorAxes");
    axes_->setHorizontalHeaderLabels({label("运动副 / 轴", "Joint / axis"), label("指令", "Command"),
                                     label("时程点", "Points"), label("输出上限", "Effort limit")});
    axes_->setEditTriggers(QAbstractItemView::NoEditTriggers);
    axes_->verticalHeader()->hide();
    axes_->horizontalHeader()->setSectionResizeMode(QHeaderView::ResizeToContents);
    axes_->horizontalHeader()->setSectionResizeMode(0, QHeaderView::Stretch);
    axes_->horizontalHeader()->setMinimumSectionSize(gt::ui::dp(48));
    axes_->setMinimumWidth(gt::ui::dp(400));
    axes_->setAlternatingRowColors(true);
    layout->addWidget(axes_, 1);
    auto* form = new QFormLayout();
    auto spin = [this](const char* id, double low, double high, int precision) {
        auto* item = new QDoubleSpinBox(this);
        item->setObjectName(id);
        item->setDecimals(precision);
        item->setRange(low, high);
        item->setSingleStep(0.1);
        return item;
    };
    properties_ = new QComboBox(this);
    properties_->setObjectName("driveProperties");
    properties_->setToolTip(label("复用刚体质心、惯量、单拉索、摩擦、步长和时长。电机指令取自模型约束。",
                                  "Reuse mass properties, tension-only selections, friction and time settings. "
                                  "Motor commands always come from the model constraints."));
    form->addRow(label("物性与时间参数", "Physical settings"), properties_);
    duration_ = spin("driveDuration", 1.e-9, 1.e6, 9);
    dt_ = spin("driveStepMs", 1.e-6, 1.e6, 6);
    dt_->setValue(1.);
    form->addRow(label("分析时长 (s)", "Duration (s)"), duration_);
    form->addRow(label("时间步长 (ms)", "Time step (ms)"), dt_);
    weight_ = new QCheckBox(label("自重", "Gravity"), this);
    weight_->setObjectName("driveWeight");
    weight_->setChecked(true);
    ground_ = new QCheckBox(label("地面接触", "Ground contact"), this);
    ground_->setObjectName("driveGround");
    mu_ = spin("driveFriction", 0., 10., 4);
    auto* env = new QHBoxLayout();
    env->addWidget(weight_);
    env->addWidget(ground_);
    env->addWidget(new QLabel(label("摩擦系数 μ", "Friction μ"), this));
    env->addWidget(mu_);
    form->addRow(env);
    autoSteps_ = new QCheckBox(label("按接触刚度自动细分时间步", "Automatic contact substeps"), this);
    autoSteps_->setObjectName("driveAutoSteps");
    form->addRow(autoSteps_);
    connect(ground_, &QCheckBox::toggled, mu_, &QWidget::setEnabled);
    connect(ground_, &QCheckBox::toggled, autoSteps_, &QWidget::setEnabled);
    connect(properties_, &QComboBox::currentIndexChanged, this, [this] {
        const auto source = properties_->currentData().toJsonObject();
        mu_->setValue(source.value("mu").toDouble());
        autoSteps_->setChecked(source.value("automatic").toBool(true));
        dt_->setValue(source.value("step").toDouble(.001) * 1000.);
        duration_->setValue(source.value("duration").toDouble(1.));
    });
    layout->addLayout(form);
    review_ = new QCheckBox(label("求解前编辑动力参数、索长时程或优化驱动",
                                  "Review dynamics, cable schedules or optimize before running"), this);
    review_->setObjectName("driveReview");
    layout->addWidget(review_);
}

void JointDrivePanel::populate(const gt::model::GuiModel& model,
                               const gt::analysis::AnalysisTaskState& state) {
    double end = 0.;
    axes_->setRowCount(0);
    for (const auto& joint : model.constraints()) {
        for (const auto& motor : joint.motors) {
            if (!motor.enabled) continue;
            if (!motor.points.empty()) end = std::max(end, motor.points.back()[0]);
            const int row = axes_->rowCount();
            axes_->insertRow(row);
            QString axis = motor.axis;
            if (axis == "translation") axis = label("移动", "linear");
            if (axis == "rotation") axis = label("转动", "rotation");
            const QStringList values{
                QString("#%1 %2 / %3").arg(joint.id).arg(joint.name, axis), commandName(motor),
                QString::number(motor.points.size()),
                QString::number(motor.limit, 'g', 5) + (motor.axis == "translation" ? " N" : " N·m")};
            for (int col = 0; col < values.size(); ++col) {
                auto* item = new QTableWidgetItem(values[col]);
                if (col > 0) item->setTextAlignment(Qt::AlignCenter);
                item->setToolTip(values[col]);
                axes_->setItem(row, col, item);
            }
        }
    }
    hint_->setText(hasCommands()
        ? label("从当前构型起步，按约束中的电机时程求解。结果保存在动力时程任务中。",
                "Start from the current geometry. Joint commands come from constraints. "
                "Results are saved in a dynamic time-history task.")
        : label("请先编辑模型中的运动副，启用电机并设置力或转矩、速度、功率或位置时程。",
                "Enable a joint motor in the model and set a force, torque, speed, power or position command."));
    axes_->setVisible(hasCommands());
    duration_->setValue(end > 0. ? end : 1.);
    ground_->setChecked(model.groundContactOptions().enabled);
    mu_->setEnabled(ground_->isChecked());
    autoSteps_->setEnabled(ground_->isChecked());
    properties_->clear();
    properties_->addItem(label("模型默认值", "Model defaults"), QJsonObject{{"duration", duration_->value()}});
    // Never inherit another run's motor overrides, events, velocities or loads.
    for (const auto& task : state.tasks) {
        if (task.typeKey != "dynamic" || task.dynamicOptions.analysisType != "driven") continue;
        const auto& o = task.dynamicOptions;
        QJsonObject config;
        for (const QString& key : {QStringLiteral("bodies"), QStringLiteral("tensionOnly")})
            if (!o.robotDynamics.value(key).toArray().isEmpty()) config.insert(key, o.robotDynamics.value(key));
        if (config.isEmpty() && o.frictionMu == 0.) continue;
        const QJsonObject settings{{"config", config}, {"mu", o.frictionMu}, {"step", o.timeStep},
                                   {"automatic", o.autoContactTimeStep}, {"duration", o.totalTime},
                                   {"v0", o.frictionRegularizationVelocity}};
        if (properties_->findData(settings) < 0)
            properties_->addItem(QString("#%1 %2").arg(task.id).arg(task.name), settings);
    }
    if (properties_->count() == 2) properties_->setCurrentIndex(1);
}

bool JointDrivePanel::hasCommands() const { return axes_->rowCount() > 0; }
bool JointDrivePanel::reviewRequested() const { return review_->isChecked(); }

bool JointDrivePanel::validateTime() {
    if (!hasCommands()) return false;
    const double steps = duration_->value() * 1000. / dt_->value();
    if (steps >= 1. - 1.e-10 && steps <= 1.e7) return true;
    QMessageBox::warning(this, label("时间步长", "Time step"),
                         label("请调整时长和步长，使分析步数在 1 至 10⁷ 之间。",
                               "Adjust duration and time step to use 1 to 10⁷ steps."));
    return false;
}

gt::analysis::AnalysisTask JointDrivePanel::makeTask(int id, const QString& name) const {
    auto task = gt::analysis::makeDynamicTask(id, name.isEmpty() ? label("电机驱动", "Motor drive") : name);
    task.options.considerLoads = false;
    task.options.activeLoadGroupIds.clear();
    task.options.considerSelfWeight = weight_->isChecked();
    task.options.considerGroundContact = ground_->isChecked();
    task.options.includeJointMotors = true;
    auto& o = task.dynamicOptions;
    o = gt::analysis::DynamicAnalysisOptions{};
    o.analysisType = "driven";
    o.startFromCurrentState = true;
    o.useJointMotors = true;
    o.considerStaticLoads = true;
    o.considerGroundContact = ground_->isChecked();
    o.autoContactTimeStep = autoSteps_->isChecked();
    const auto settings = properties_->currentData().toJsonObject();
    o.robotDynamics = settings.value("config").toObject();
    o.frictionMu = mu_->value();
    o.frictionRegularizationVelocity = settings.value("v0").toDouble(o.frictionRegularizationVelocity);
    o.totalTime = duration_->value();
    o.timeStep = dt_->value() * .001;
    o.outputEveryNSteps = gt::analysis::defaultDynamicOutputEveryNSteps(o.timeStep);
    return task;
}

bool editMotorOptimization(QWidget* parent, const gt::model::GuiModel& model,
                           gt::analysis::AnalysisTask& task) {
    const auto& o = task.dynamicOptions;
    const QString title = label("优化驱动", "Optimize drive");
    if (!o.startFromCurrentState || o.considerCableFriction || !o.useJointMotors
        || o.totalTime < o.timeStep || o.timeStep <= 0.) {
        QMessageBox::information(parent, title,
            label("请使用当前构型起步，启用电机，关闭连续索滑移，并保留至少一个时间步。",
                  "Start from current geometry, enable motors, disable cable slip and allow at least one step."));
        return false;
    }
    QDialog dialog(parent);
    dialog.setObjectName("driveSearch");
    dialog.setWindowTitle(title);
    auto* layout = new QFormLayout(&dialog);
    auto* note = new QLabel(label(
        "按同一倍率缩放所选轴的指令。仅比较全程收敛的方案。增益与各项上限保持不变，结果仅用于本任务。",
        "Scale the selected commands together. Only fully converged histories are compared. "
        "Gains and limits stay fixed. Only this task is updated."), &dialog);
    note->setWordWrap(true);
    note->setMinimumWidth(gt::ui::dp(340));
    layout->addRow(note);
    auto* axis = new QComboBox(&dialog);
    axis->setObjectName("searchAxis");
    const auto overrides = o.robotDynamics.value("motorOverrides").toArray();
    for (const auto& joint : model.constraints()) {
        for (const auto& m : joint.motors) {
            if (!m.enabled) continue;
            bool enabled = true;
            for (const auto& item : overrides) {
                const auto setting = item.toObject();
                if (setting["jointId"].toInt() == joint.id && setting["axis"].toString() == m.axis)
                    enabled = setting["enabled"].toBool(true);
            }
            if (enabled)
                axis->addItem(QString("#%1  %2 / %3").arg(joint.id).arg(joint.name, gt::ui::motorAxisLabel(m.axis)),
                              QJsonObject{{"jointId", joint.id}, {"axis", m.axis}});
        }
    }
    if (!axis->count()) return false;
    layout->addRow(label("电机轴", "Motor axis"), axis);
    auto* linked = new QListWidget(&dialog);
    linked->setObjectName("searchLinkedAxes");
    linked->setMaximumHeight(gt::ui::dp(110));
    linked->setSelectionMode(QAbstractItemView::NoSelection);
    auto* linkedLabel = new QLabel(label("同步缩放（可选）", "Scale together"), &dialog);
    layout->addRow(linkedLabel, linked);
    auto refreshGroup = [=] {
        linked->clear();
        for (int i = 0; i < axis->count(); ++i) {
            const auto other = axis->itemData(i).toJsonObject();
            if (axis->currentIndex() == i || other["axis"] != axis->currentData().toJsonObject().value("axis"))
                continue;
            auto* entry = new QListWidgetItem(axis->itemText(i), linked);
            entry->setData(Qt::UserRole, other["jointId"].toInt());
            entry->setCheckState(Qt::Unchecked);
        }
        layout->setRowVisible(linked, linked->count() > 0);
    };
    QObject::connect(axis, &QComboBox::currentIndexChanged, linked, refreshGroup);
    refreshGroup();
    auto* objective = new QComboBox(&dialog);
    objective->setObjectName("searchObjective");
    objective->addItem(label("所选主轴的关节位置", "Primary joint position"), "joint");
    objective->addItem(label("刚体参考点质量加权高度", "Mass-weighted body reference height"), "height");
    layout->addRow(label("响应", "Response"), objective);
    auto spin = [&](const char* id, double low, double high, double initial, int decimals) {
        auto* field = new QDoubleSpinBox(&dialog);
        field->setObjectName(id);
        field->setDecimals(decimals);
        field->setRange(low, high);
        field->setValue(initial);
        field->setSingleStep(.1);
        return field;
    };
    auto* at = spin("searchTime", o.timeStep, o.totalTime, o.totalTime, 9);
    at->setSingleStep(o.timeStep);
    layout->addRow(label("目标时刻 (s)", "Target time (s)"), at);
    auto* match = new QCheckBox(label("匹配目标值（取消则最大化）", "Match target (clear to maximize)"), &dialog);
    match->setChecked(true);
    auto* goal = spin("searchGoal", -1.e8, 1.e8, 0., 7);
    layout->addRow(match);
    layout->addRow(label("目标值", "Target value"), goal);
    QObject::connect(match, &QCheckBox::toggled, goal, &QWidget::setEnabled);
    auto units = [=] {
        goal->setSuffix(objective->currentData() == "height"
                        || axis->currentData().toJsonObject().value("axis").toString() == "translation"
                        ? " m" : " rad");
    };
    QObject::connect(objective, &QComboBox::currentIndexChanged, goal, units);
    QObject::connect(axis, &QComboBox::currentIndexChanged, goal, units);
    units();
    auto* low = spin("searchLow", -1.e4, 1., .5, 5);
    auto* high = spin("searchHigh", 1., 1.e4, 1.5, 5);
    auto* limits = new QHBoxLayout;
    limits->addWidget(low);
    limits->addWidget(new QLabel(" – ", &dialog));
    limits->addWidget(high);
    layout->addRow(label("倍率范围", "Scale bounds"), limits);
    auto* budget = new QSpinBox(&dialog);
    budget->setRange(3, 1000);
    budget->setValue(7);
    budget->setObjectName("searchBudget");
    layout->addRow(label("最多试算次数", "Trial budget"), budget);
    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dialog);
    buttons->button(QDialogButtonBox::Ok)->setText(label("开始试算", "Run trials"));
    QObject::connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
    QObject::connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
    layout->addRow(buttons);
    if (dialog.exec() != QDialog::Accepted) return false;

    auto request = axis->currentData().toJsonObject();
    QJsonArray linkedIds;
    for (int i = 0; i < linked->count(); ++i) {
        const auto* entry = linked->item(i);
        if (entry->checkState() == Qt::Checked) linkedIds.append(entry->data(Qt::UserRole).toInt());
    }
    request["linkedJoints"] = linkedIds;
    request["objective"] = objective->currentData().toString();
    request["target"] = at->value();
    request["lower"] = low->value();
    request["upper"] = high->value();
    request["budget"] = budget->value();
    if (match->isChecked()) request["goal"] = goal->value();
    try {
        std::atomic_bool cancel{false};
        double scale = 1.;
        QProgressDialog progress(label("正在试算动力时程…", "Solving dynamic trials…"),
                                 label("停止", "Stop"), 0, 0, parent);
        progress.setWindowTitle(title);
        progress.setMinimumDuration(0);
        auto worker = std::async(std::launch::async, [&] {
            return gt::analysis::optimizeMotorDrive(model, task, request, scale, &cancel);
        });
        // Keep the dialog and its model alive until the solver has acknowledged cancellation.
        QTimer poll;
        QObject::connect(&poll, &QTimer::timeout, &progress, [&] {
            if (worker.wait_for(std::chrono::milliseconds(0)) == std::future_status::ready)
                progress.accept();
        });
        poll.start(50);
        if (progress.exec() != QDialog::Accepted || progress.wasCanceled()) cancel.store(true);
        poll.stop();
        if (cancel.load()) {
            worker.wait();
            return false;
        }
        const QString report = worker.get();
        QMessageBox result(QMessageBox::Information, title,
            label("选定倍率 %1。应用后可在“本任务电机设置”中查看指令。",
                  "Selected scale %1. Review the command in Task motor settings after applying.")
                .arg(scale, 0, 'g', 8), QMessageBox::Apply | QMessageBox::Cancel, parent);
        result.setDetailedText(report);
        return result.exec() == QMessageBox::Apply;
    } catch (const std::exception& e) {
        QMessageBox::warning(parent, title, QString::fromUtf8(e.what()));
        return false;
    }
}
