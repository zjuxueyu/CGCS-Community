#include "ui/JointMotorEditor.h"
#include "ui/UiLanguage.h"
#include <QApplication>
#include <QCheckBox>
#include <QClipboard>
#include <QComboBox>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QHeaderView>
#include <QGridLayout>
#include <QHBoxLayout>
#include "ui/UiHelpers.h"
#include <QLabel>
#include <QMessageBox>
#include <QPushButton>
#include <QTabWidget>
#include <QTableWidget>
#include <QVBoxLayout>
#include <cmath>

namespace gt::ui {
namespace {
QString txt(const char *zh, const char *en) {
    return QString::fromUtf8(isEnglish() ? en : zh);
}
class MotorPage : public QWidget {
    QString axis;
    bool linear;
    QComboBox *mode;
    QDoubleSpinBox *kp, *kd, *limit, *power, *speed;
    QCheckBox* stops;
    QWidget* stopPanel;
    QDoubleSpinBox *lower, *upper, *stopK, *stopD;
    QTableWidget *points;
    QString unit;
    double scale;
    model::JointMotor initial;
    QLabel *note;
    using DraftRow = std::array<QString, 4>;
    std::vector<DraftRow> otherDraft;
    bool showingPower = false, hasOtherDraft = false;

    void appendText(const DraftRow &row) {
        int i = points->rowCount();
        points->insertRow(i);
        for (int j = 0; j < 4; j++) {
            auto *value = new QTableWidgetItem(row[j]);
            value->setTextAlignment(Qt::AlignCenter);
            points->setItem(i, j, value);
        }
    }
    void append(const std::array<double, 4> &row) {
        DraftRow text;
        for (int j = 0; j < 4; ++j)
            text[j] = QString::number(row[j] * (j == 1 || j == 2 ? scale : 1.), 'g', 14);
        appendText(text);
    }
    // The fourth input column has incompatible units in power and effort modes.
    // Keep both drafts while editing, even if the pasted time grids differ.
    void showPowerDraft(bool enabled) {
        if (enabled == showingPower)
            return;
        std::vector<DraftRow> current;
        for (int i = 0; i < points->rowCount(); ++i) {
            DraftRow row;
            for (int j = 0; j < 4; ++j)
                row[j] = points->item(i, j)->text();
            current.push_back(row);
            if (!hasOtherDraft)
                otherDraft.push_back({row[0], "0", "0", "0"});
        }
        points->setRowCount(0);
        for (const auto &row : otherDraft)
            appendText(row);
        otherDraft = std::move(current);
        hasOtherDraft = true;
        showingPower = enabled;
    }
    void updateFields() {
        QString key = mode->currentData().toString();
        bool active = key != "none";
        const bool powerMode = key == "power";
        const bool direct = powerMode || key == "effort";
        showPowerDraft(powerMode);
        findChild<QCheckBox *>("motorEnabled")->setEnabled(active);
        kp->setEnabled(key == "position");
        kd->setEnabled(active && !direct);
        for (auto *x : {limit, power, speed})
            x->setEnabled(active);
        stops->setEnabled(active);
        stopPanel->setVisible(active && stops->isChecked());
        points->setEnabled(active);
        points->setColumnHidden(1, key == "velocity" || direct);
        points->setColumnHidden(2, direct);
        const auto label = linear ? txt("推力", "Force") : txt("力矩", "Torque");
        const auto prefix = key == "effort" ? QString() : txt("前馈", "Feed-forward ");
        points->horizontalHeaderItem(3)->setText(powerMode ? txt("指令功率 (W)", "Power command (W)")
                                                         : prefix + label + " (" + unit + ")");
        note->setText(powerMode
            ? txt("功率指令的正负表示驱动方向。与当前速度反向时先制动，静止时非零指令按输出上限起步。"
                  "功率上限独立生效。按时间升序填写，线性插值，末值保持。",
                  "The sign sets drive direction. A reverse command brakes first. A nonzero command starts "
                  "at the effort limit from rest. The power limit applies separately. Enter increasing times. "
                  "Values interpolate linearly and hold at the ends.")
            : txt("以建模构形为零点。时间按升序填写，各列线性插值，末值保持。位置控制中的速度为独立目标，"
                  "位置和速度控制的最后一列为前馈。超速时仍可制动。",
                  "Zero at the model pose. Values interpolate linearly and hold at the ends. Speed is an "
                  "independent target. In position and velocity modes, effort is feed-forward. "
                  "Braking remains available above the speed limit."));
    }

  public:
    explicit MotorPage(QString a, const model::JointMotor *existing, bool taskOverride)
        : axis(a), linear(a == "translation"), unit(linear ? "N" : "N·m"),
          scale(linear ? 1. : 180. / std::acos(-1.)) {
        if (existing)
            initial = *existing;
        else {
            initial.axis = axis;
            initial.upperLimit = linear ? .1 : std::acos(-1.) * .5;
            initial.lowerLimit = -initial.upperLimit;
            initial.limit = linear ? 100. : 12.;
            initial.kp = linear ? 400. : 40.;
            initial.kd = linear ? 20. : 3.;
            initial.points = {{0, 0, 0, 0}, {.5, linear ? .05 : 30. / scale, 0, 0}, {1, 0, 0, 0}};
        }
        auto *layout = new QVBoxLayout(this);
        mode = new QComboBox;
        mode->setObjectName("motorMode");
        if (!taskOverride)
            mode->addItem(txt("不安装电机", "No motor"), "none");
        mode->addItem(txt("位置控制 · PD", "Position · PD"), "position");
        mode->addItem(txt("速度控制", "Velocity"), "velocity");
        mode->addItem(linear ? txt("推力控制", "Force") : txt("力矩控制", "Torque"), "effort");
        mode->addItem(txt("功率控制", "Power"), "power");
        mode->setCurrentIndex(existing ? mode->findData(initial.mode) : 0);
        showingPower = initial.mode == "power";
        auto *activeBox = new QCheckBox(txt("启用", "Enabled"));
        activeBox->setObjectName("motorEnabled");
        activeBox->setChecked(initial.enabled);
        auto *line = new QHBoxLayout;
        line->addWidget(mode, 1);
        line->addWidget(activeBox);
        layout->addLayout(line);
        auto *tuning = new QGridLayout;
        layout->addLayout(tuning);
        auto spin = [&](QString title, double value, int j) {
            auto *box = new SmartDoubleSpinBox;
            box->setRange(0, 1.e14);
            box->setDecimals(7);
            box->setValue(value);
            box->setKeyboardTracking(false);
            if (j >= 3)
                box->setSpecialValueText(txt("不限", "Unlimited"));
            tuning->addWidget(new QLabel(title), j / 2, (j % 2) * 2);
            tuning->addWidget(box, j / 2, (j % 2) * 2 + 1);
            return box;
        };
        kp = spin(linear ? "Kp (N/m)" : "Kp (N·m/rad)", initial.kp, 0);
        kd = spin(linear ? "Kd (N·s/m)" : "Kd (N·m·s/rad)", initial.kd, 1);
        limit = spin(txt("输出上限", "Effort limit") + " (" + unit + ")", initial.limit, 2);
        power = spin(txt("功率上限 (W)", "Power limit (W)"), initial.power, 3);
        speed = spin(txt("速度上限", "Speed limit") + (linear ? " (m/s)" : " (°/s)"), initial.speed * scale, 4);
        kp->setObjectName("motorKp");
        kd->setObjectName("motorKd");
        power->setObjectName("motorPowerLimit");
        stops = new QCheckBox(txt("启用弹性限位（随本轴电机启停）", "Elastic stops while this motor is enabled"));
        stops->setObjectName("jointStops");
        stops->setChecked(initial.limitsEnabled);
        layout->addWidget(stops);
        stopPanel = new QWidget;
        auto* stopGrid = new QGridLayout(stopPanel);
        stopGrid->setContentsMargins(0, 0, 0, 0);
        auto stopInput = [&](int index, const char* name, QString label, double value) {
            auto* box = new SmartDoubleSpinBox;
            const bool position = index < 2;
            box->setObjectName(name);
            box->setDecimals(9);
            box->setRange(position ? (linear ? -1.e10 : -180.) : 0.,
                          position ? (linear ? 1.e10 : 180.) : 1.e14);
            box->setSingleStep(position && linear ? .001 : 1.);
            box->setValue(value);
            stopGrid->addWidget(new QLabel(label), index / 2, 2 * (index % 2));
            stopGrid->addWidget(box, index / 2, 2 * (index % 2) + 1);
            return box;
        };
        const auto stopUnit = linear ? " (m)" : " (°)";
        lower = stopInput(0, "stopLower", txt("下限", "Lower") + stopUnit, initial.lowerLimit * scale);
        upper = stopInput(1, "stopUpper", txt("上限", "Upper") + stopUnit, initial.upperLimit * scale);
        stopK = stopInput(2, "stopStiffness", txt("刚度", "Stiffness") + (linear ? " (N/m)" : " (N·m/rad)"),
                          initial.limitStiffness);
        stopD = stopInput(3, "stopDamping", txt("阻尼", "Damping") + (linear ? " (N·s/m)" : " (N·m·s/rad)"),
                          initial.limitDamping);
        layout->addWidget(stopPanel);
        connect(stops, &QCheckBox::toggled, this, [this] { updateFields(); });
        auto *buttons = new QHBoxLayout;
        auto *add = new QPushButton(txt("添加时刻", "Add time"));
        auto *del = new QPushButton(txt("删除行", "Delete row"));
        auto *paste = new QPushButton(txt("从表格粘贴", "Paste table"));
        paste->setObjectName("motorPaste");
        for (auto *b : {add, del, paste}) {
            b->setAutoDefault(false);
            buttons->addWidget(b);
        }
        buttons->addStretch();
        layout->addLayout(buttons);
        points = new QTableWidget(0, 4);
        points->setObjectName("motorPoints");
        points->setHorizontalHeaderLabels(
            {txt("时间 (s)", "Time (s)"), linear ? txt("位移 (m)", "Travel (m)") : txt("转角 (°)", "Angle (°)"),
             linear ? txt("速度 (m/s)", "Speed (m/s)") : txt("角速度 (°/s)", "Speed (°/s)"),
             linear ? txt("推力 (N)", "Force (N)") : txt("力矩 (N·m)", "Torque (N·m)")});
        points->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
        points->setAlternatingRowColors(true);
        points->setMinimumHeight(152);
        layout->addWidget(points, 1);
        for (auto &row : initial.points)
            append(row);
        note = new QLabel;
        note->setObjectName("motorHint");
        note->setWordWrap(true);
        layout->addWidget(note);
        connect(mode, &QComboBox::currentIndexChanged, this, [this] { updateFields(); });
        connect(add, &QPushButton::clicked, this, [this] {
            double t =
                points->rowCount() ? points->item(points->rowCount() - 1, 0)->text().toDouble() + .1 : 0.;
            append({t, 0, 0, 0});
            points->scrollToBottom();
        });
        connect(del, &QPushButton::clicked, this, [this] {
            if (points->currentRow() >= 0)
                points->removeRow(points->currentRow());
        });
        connect(paste, &QPushButton::clicked, this, [this] {
            int expected = 4 - points->isColumnHidden(1) - points->isColumnHidden(2);
            std::vector<std::array<double, 4>> rows;
            for (auto l : QApplication::clipboard()->text().split('\n', Qt::SkipEmptyParts)) {
                auto fields = l.replace(',', ' ').simplified().split(' ', Qt::SkipEmptyParts);
                auto invalid = [&] {
                    QMessageBox::warning(this, "CGCS",
                                         txt("按显示列顺序粘贴纯数字表格。",
                                             "Paste numeric rows matching the visible columns."));
                };
                if (fields.size() != expected) {
                    invalid();
                    return;
                }
                std::array<double, 4> row{};
                for (int j = 0, k = 0; j < 4; ++j)
                    if (!points->isColumnHidden(j)) {
                        bool ok = false;
                        double v = fields[k++].toDouble(&ok);
                        if (!ok || !std::isfinite(v)) {
                            invalid();
                            return;
                        }
                        row[j] = v / (j == 1 || j == 2 ? scale : 1.);
                    }
                rows.push_back(row);
            }
            if (!rows.empty()) {
                points->setRowCount(0);
                for (auto &r : rows)
                    append(r);
            }
        });
        updateFields();
    }
    bool collect(model::JointMotors &list) {
        auto m = initial;
        m.mode = mode->currentData().toString();
        if (m.mode == "none")
            return true;
        m.enabled = findChild<QCheckBox *>("motorEnabled")->isChecked();
        m.kp = kp->value();
        m.kd = kd->value();
        m.limit = limit->value();
        m.power = power->value();
        m.speed = speed->value() / scale;
        m.limitsEnabled = stops->isChecked();
        if (m.limitsEnabled) {
            m.lowerLimit = lower->value() / scale;
            m.upperLimit = upper->value() / scale;
            m.limitStiffness = stopK->value();
            m.limitDamping = stopD->value();
        }
        m.points.clear();
        for (int i = 0; i < points->rowCount(); i++) {
            std::array<double, 4> row{};
            for (int j = 0; j < 4; j++) {
                bool ok = false;
                if (!points->item(i, j))
                    return false;
                row[j] = points->item(i, j)->text().trimmed().toDouble(&ok) / (j == 1 || j == 2 ? scale : 1.);
                if (!ok || !std::isfinite(row[j])) {
                    points->setCurrentCell(i, j);
                    return false;
                }
            }
            m.points.push_back(row);
        }
        list.push_back(m);
        return true;
    }
};
} // namespace
QString motorAxisLabel(const QString &axis) {
    if (axis == "translation")
        return txt("直线电机", "Linear motor");
    if (axis == "rotation")
        return txt("旋转电机", "Rotary motor");
    return axis.toUpper() + txt(" 轴电机", " axis motor");
}
bool editJointMotors(QWidget *parent, const QString &type, model::JointMotors &motors, bool taskOverride) {
    QDialog dialog(parent);
    dialog.setWindowTitle(taskOverride ? txt("本任务电机设置", "Task motor settings")
                                       : txt("运动副电机", "Joint motors"));
    dialog.resize(740, 600);
    auto *outer = new QVBoxLayout(&dialog);
    auto *tip = new QLabel(
        type.compare("spherical", Qt::CaseInsensitive) == 0
            ? txt("相对于 A 侧的初始局部轴，B 侧按右手定则为正。",
                  "Positive twist of B about each reference axis of A.")
            : txt("正方向由 A1 指向 A2。B 相对 A 平移或按右手定则转动。",
                  "Positive axis from A1 to A2. Motion of B relative to A follows the right-hand rule."));
    tip->setWordWrap(true);
    outer->addWidget(tip);
    auto *tabs = new QTabWidget;
    outer->addWidget(tabs);
    std::vector<MotorPage *> pages;
    for (auto axis : model::jointMotorAxes(type)) {
        const model::JointMotor *existing = nullptr;
        for (auto &m : motors)
            if (m.axis == axis)
                existing = &m;
        if (taskOverride && !existing)
            continue;
        auto *page = new MotorPage(axis, existing, taskOverride);
        pages.push_back(page);
        tabs->addTab(page, motorAxisLabel(axis));
    }
    auto *controls = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel);
    outer->addWidget(controls);
    QObject::connect(controls, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
    QObject::connect(controls, &QDialogButtonBox::accepted, &dialog, [&] {
        model::JointMotors edited;
        QString error;
        for (auto *page : pages)
            if (!page->collect(edited) || !model::validateJointMotors(type, edited, &error)) {
                tabs->setCurrentWidget(page);
                const bool badStops = error.contains("Joint stops") || error.contains("Angular joint");
                QMessageBox::warning(
                    &dialog, "CGCS",
                    isEnglish()
                        ? (error.isEmpty() ? "Enter finite numbers." : error)
                        : (badStops
                               ? QStringLiteral("请确认下限小于上限、刚度为正、阻尼非负。角度限位必须在 −180° 与 180° 之间。")
                               : QStringLiteral("请检查数值、正的输出上限、反馈增益和时程。时间必须非负且严格递增。")));
                return;
            }
        motors = std::move(edited);
        dialog.accept();
    });
    return dialog.exec() == QDialog::Accepted;
}
} // namespace gt::ui
