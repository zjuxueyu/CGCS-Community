#include "dialogs/JointDrivePanel.h"
#include "analysis/CableJumpProject.h"
#include "analysis/JointDriveTasks.h"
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

}

bool editMotorOptimization(QWidget* parent, const gt::model::GuiModel& model,
                           gt::analysis::AnalysisTask& task) {
    const auto& o = task.dynamicOptions;
    const QString title = label("优化驱动", "Optimize drive");
    if (!o.startFromCurrentState || o.considerCableFriction || !o.useJointMotors
        || o.totalTime < o.timeStep || o.timeStep <= 0.) {
        QMessageBox::information(parent, title,
            label("请使用当前构型起步，启用关节驱动，关闭连续索滑移，并保留至少一个时间步。",
                  "Start from current geometry, enable joint drives, disable cable slip and allow at least one step."));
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
    const auto effective = gt::analysis::jointDriveModel(model, o);
    for (const auto& joint : effective.constraints()) {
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
    layout->addRow(label("驱动轴", "Drive axis"), axis);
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
            label("选定倍率 %1。应用后可在关节驱动窗口中查看指令。",
                  "Selected scale %1. Review the command in Joint drives after applying.")
                .arg(scale, 0, 'g', 8), QMessageBox::Apply | QMessageBox::Cancel, parent);
        result.setDetailedText(report);
        return result.exec() == QMessageBox::Apply;
    } catch (const std::exception& e) {
        QMessageBox::warning(parent, title, QString::fromUtf8(e.what()));
        return false;
    }
}
