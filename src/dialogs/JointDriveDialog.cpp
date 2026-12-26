#include "dialogs/JointDriveDialog.h"

#include "analysis/AnalysisTaskTypes.h"
#include "analysis/IdealJointDrive.h"
#include "ui/JointDrivePreview.h"
#include "ui/JointMotorEditor.h"
#include "ui/UiHelpers.h"
#include "ui/UiLanguage.h"

#include <QApplication>
#include <QCheckBox>
#include <QClipboard>
#include <QDialogButtonBox>
#include <QHeaderView>
#include <QLabel>
#include <QLineEdit>
#include <QMessageBox>
#include <QMouseEvent>
#include <QPainter>
#include <QPushButton>
#include <QScrollArea>
#include <QShortcut>
#include <QSignalBlocker>
#include <QSlider>
#include <QSplitter>
#include <QStyledItemDelegate>
#include <QTableWidget>

#include <algorithm>
#include <cmath>
#include <functional>
#include <optional>
#include <stdexcept>

namespace gt::ui {
namespace {
using Motor = model::JointMotor;
using Point = std::array<double, 4>;

QString label(const char* zh, const char* en) {
    return QString::fromUtf8(isEnglish() ? en : zh);
}

QString number(double value, int digits = 12) {
    return QString::number(value, 'g', digits);
}

QColor traceColor(int i) {
    // Distinguish the first eight axes even on a four-legged mechanism.
    static const QColor colors[] = {QColor("#60b9ff"), QColor("#ffb259"), QColor("#49d6b0"),
        QColor("#d499ff"), QColor("#ff8295"), QColor("#d6d568"), QColor("#85a1ff"), QColor("#6de1ee")};
    return i < 8 ? colors[i] : QColor::fromHsv((i * 137) % 360, 130, 247);
}

struct Axis {
    int id;
    QString type, title;
    QColor color;
    Motor drive;
    std::optional<Motor> idealDraft, motorDraft;

    bool ideal() const { return drive.mode == "ideal"; }
    bool linear() const { return drive.axis == "translation"; }
    int column() const {
        return ideal() || drive.mode == "position" ? 1 : drive.mode == "velocity" ? 2 : 3;
    }
    double scale() const { return linear() || column() == 3 ? 1. : 180. / std::acos(-1.); }
    QString unit() const {
        if (column() == 1) return linear() ? "m" : "°";
        if (column() == 2) return linear() ? "m/s" : "°/s";
        if (drive.mode == "power") return "W";
        return linear() ? "N" : "N·m";
    }
    QString quantity() const {
        if (column() == 1) return linear() ? label("位移", "Travel") : label("转角", "Angle");
        if (column() == 2) return label("速度", "Speed");
        if (drive.mode == "power") return label("功率", "Power");
        return linear() ? label("推力", "Force") : label("力矩", "Torque");
    }
    QString mode() const {
        if (ideal()) return label("理想", "Ideal");
        return drive.mode == "position" ? label("位置 PD", "Position PD") : quantity();
    }
    double value(double time) const {
        if (ideal()) return analysis::idealPositionAt(drive, time) * scale();
        const auto& rows = drive.points;
        auto it = std::upper_bound(rows.begin(), rows.end(), time,
                                   [](double t, const Point& p) { return t < p[0]; });
        const int k = column();
        if (it == rows.begin()) return rows.front()[k] * scale();
        if (it == rows.end()) return rows.back()[k] * scale();
        const auto& a = *(it - 1);
        return std::lerp(a[k], (*it)[k], (time - a[0]) / ((*it)[0] - a[0])) * scale();
    }
};

QString axisName(const QString& type, const QString& axis) {
    if (type.compare("spherical", Qt::CaseInsensitive) == 0)
        return axis.toUpper() + label(" 轴", " axis");
    if (axis == "translation") return label("移动", "Slide");
    return label("转动", "Turn");
}

bool needsOrigin(const Motor& m) {
    return m.points.empty() || m.points.front()[0] != 0. || m.points.front()[1] != 0.;
}

Motor toIdeal(const Motor& source) {
    Motor ideal;
    ideal.axis = source.axis;
    ideal.mode = "ideal";
    ideal.enabled = source.enabled;
    ideal.points.clear();
    if (source.points.empty() || source.points.front()[0] > 0.)
        ideal.points.push_back({0., 0., 0., 0.});
    for (auto row : source.points)
        ideal.points.push_back({row[0], row[0] == 0. ? 0. : row[1], 0., 0.});
    // These are prescribed coordinates. No torque, speed or stop applies.
    ideal.limit = 0.;
    return ideal;
}

// Group like units on shared axes. Samples are regenerated only when a target
// changes. Scrubbing and selecting a trace do not resample whole trajectories.
class TargetPlot final : public QWidget {
    struct Series {
        int index;
        QPolygonF values;
    };
    struct Band {
        QString unit;
        double low = 0., high = 0.;
        std::vector<Series> series;
    };
    const std::vector<Axis>& axes;
    std::vector<Band> bands;
    double duration = 1., cursor = 0.;
    int selected = -1;
    QRectF area(int index) const {
        const double h = double(height() - dp(22)) / bands.size();
        return QRectF(dp(61), index * h + dp(10), width() - dp(75), h - dp(20));
    }
    void seek(QPointF pos, bool pick) {
        for (int i = 0; i < int(bands.size()); ++i) {
            auto box = area(i);
            if (pos.y() < box.top() || pos.y() > box.bottom()) continue;
            const double fraction = std::clamp((pos.x() - box.left()) / box.width(), 0., 1.);
            const auto& band = bands[i];
            double distance = dp(12);
            int closest = -1;
            if (pick) {
                for (const auto& s : band.series) {
                    const auto v = axes[s.index].value(duration * fraction);
                    double y = box.bottom() - (v - band.low) * box.height() / (band.high - band.low);
                    if (std::abs(pos.y() - y) < distance) {
                        closest = s.index;
                        distance = std::abs(pos.y() - y);
                    }
                }
            }
            onSeek(fraction, closest);
            return;
        }
    }
protected:
    void mousePressEvent(QMouseEvent* e) override {
        if (e->button() == Qt::LeftButton) seek(e->position(), true);
    }
    void mouseMoveEvent(QMouseEvent* e) override {
        if (e->buttons() & Qt::LeftButton) seek(e->position(), false);
    }
    void paintEvent(QPaintEvent*) override {
        QPainter p(this);
        p.fillRect(rect(), QColor("#17212d"));
        p.setRenderHint(QPainter::Antialiasing);
        const QColor ink("#c6d7ea");
        p.setPen(ink);
        if (bands.empty()) {
            p.drawText(rect(), Qt::AlignCenter, label("勾选关节轴以查看目标曲线", "Enable an axis to plot its targets"));
            return;
        }
        for (int i = 0; i < int(bands.size()); ++i) {
            const auto& b = bands[i];
            const auto box = area(i);
            const double span = b.high - b.low;
            const auto y = [&](double v) { return box.bottom() - (v - b.low) * box.height() / span; };
            const auto x = [&](double t) { return box.left() + t * box.width() / duration; };
            p.setPen(QPen(QColor("#314356"), 1));
            for (int k = 0; k <= 4; ++k) {
                const double tx = x(duration * k / 4.);
                p.drawLine(QPointF(tx, box.top()), QPointF(tx, box.bottom()));
            }
            for (auto yy : {box.top(), y(0.), box.bottom()})
                p.drawLine(QPointF(box.left(), yy), QPointF(box.right(), yy));
            p.setPen(ink);
            auto tick = [&](double center, const QString& value) {
                p.drawText(QRectF(0, center - dp(10), box.left() - dp(7), dp(20)),
                           Qt::AlignVCenter | Qt::AlignRight, value);
            };
            tick(box.top(), number(b.high, 4));
            tick(box.center().y(), b.unit);
            tick(box.bottom(), number(b.low, 4));
            const double tx = x(cursor);
            p.setPen(QPen(QColor("#b2c2d6"), 1, Qt::DashLine));
            p.drawLine(QPointF(tx, box.top()), QPointF(tx, box.bottom()));
            for (bool front : {false, true}) {
                for (const Series& s : b.series) {
                    if ((s.index == selected) != front) continue;
                    const auto& a = axes[s.index];
                    auto color = a.color;
                    color.setAlpha(front ? 255 : 175);
                    QPolygonF line;
                    line.reserve(s.values.size());
                    for (const auto& point : s.values)
                        line << QPointF(x(point.x()), y(point.y()));
                    p.setPen(QPen(color, front ? 2.5 : 1.5));
                    p.drawPolyline(line);
                    if (front) {
                        p.setBrush(color);
                        p.drawEllipse(QPointF(tx, y(a.value(cursor))), 3.5, 3.5);
                        p.setBrush(Qt::NoBrush);
                        if (a.drive.points.size() < 80) {
                            for (const auto& row : a.drive.points)
                                if (row[0] <= duration)
                                    p.drawEllipse(QPointF(x(row[0]), y(row[a.column()] * a.scale())), 2.5, 2.5);
                        }
                    }
                }
            }
        }
        p.setPen(ink);
        auto text = rect().adjusted(dp(56), height() - dp(26), -dp(9), 0);
        p.drawText(text, Qt::AlignLeft | Qt::AlignVCenter, "0");
        p.drawText(text, Qt::AlignCenter, label("时间 (s)", "Time (s)"));
        p.drawText(text, Qt::AlignRight | Qt::AlignVCenter, number(duration, 6));
    }
public:
    explicit TargetPlot(const std::vector<Axis>& source) : axes(source) {
        setObjectName("jointPlot");
        setCursor(Qt::CrossCursor);
        setToolTip(label("单击曲线选择关节，拖动查看各时刻目标。",
                         "Click a curve to select its joint. Drag to scrub through the targets."));
    }
    std::function<void(double, int)> onSeek;
    void setCursorTime(double time, int row) {
        cursor = time;
        selected = row;
        update();
    }
    void rebuild(double end) {
        duration = end;
        bands.clear();
        for (int i = 0; i < int(axes.size()); ++i) {
            const auto& a = axes[i];
            if (!a.drive.enabled) continue;
            const auto unit = a.unit();
            auto it = std::find_if(bands.begin(), bands.end(), [&](const Band& b) { return b.unit == unit; });
            auto& b = it == bands.end() ? bands.emplace_back(Band{unit}) : *it;
            auto& series = b.series.emplace_back(Series{i});
            auto add = [&](double t) {
                const double v = a.value(t);
                series.values << QPointF(t, v);
                b.high = std::max(b.high, v);
                b.low = std::min(b.low, v);
            };
            for (int j = 0; j <= 300; ++j) add(end * j / 300.);
            // Preserve exact knots, even short pulses between regular samples.
            for (const auto& row : a.drive.points)
                if (row[0] <= end) add(row[0]);
            std::sort(series.values.begin(), series.values.end(),
                      [](QPointF a, QPointF b) { return a.x() < b.x(); });
        }
        for (auto& b : bands) {
            if (b.high == b.low) { b.low = -1.; b.high = 1.; }
        }
        setMinimumHeight(dp(22 + 78 * std::max(1, int(bands.size()))));
        update();
    }
};

// Keep the complete editable value in the model even on a narrow display.
class PointDisplay final : public QStyledItemDelegate {
public:
    using QStyledItemDelegate::QStyledItemDelegate;
    QString displayText(const QVariant& value, const QLocale&) const override {
        return number(value.toDouble(), 7);
    }
};

class DriveEditor final : public QDialog {
    std::vector<Axis> axes;
    QTableWidget *joints, *points;
    QLabel *caption, *hint, *count, *clock, *notice;
    QLineEdit* name;
    QDoubleSpinBox *duration, *step, *mu;
    QCheckBox *gravity, *ground, *autoSteps;
    QPushButton *apply, *ideal, *motor, *add, *remove, *paste;
    QSlider* timeline;
    JointDrivePreview* preview;
    TargetPlot* plot;
    int current = -1;
    int unmatched = 0;
    QJsonArray definitions;
    bool adjusted = false;

    void read(const model::GuiModel& model, const analysis::AnalysisTask& task) {
        const auto& config = task.dynamicOptions.robotDynamics;
        const bool saved = config.contains("jointDrives");
        if (saved && !config.value("jointDrives").isArray())
            throw std::invalid_argument("Invalid jointDrives array.");
        const auto specs = config.value("jointDrives").toArray();
        int restored = 0;
        for (const auto& joint : model.constraints()) {
            for (const auto& key : model::jointMotorAxes(joint.type)) {
                QString title = QString("#%1 %2").arg(joint.id).arg(joint.name);
                if (joint.name.isEmpty() || model::jointMotorAxes(joint.type).size() > 1)
                    title += " · " + axisName(joint.type, key);
                Axis a{joint.id, joint.type, title, traceColor(int(axes.size()))};
                Motor initial;
                initial.axis = key;
                initial.enabled = false;
                initial.points.push_back({std::max(1.e-9, task.dynamicOptions.totalTime), 0., 0., 0.});
                for (const auto& m : joint.motors) {
                    if (m.axis != key) continue;
                    if (m.mode != "ideal") a.motorDraft = m;
                    if (!saved && (m.mode == "position" || m.mode == "ideal")) {
                        initial = m;
                        adjusted |= needsOrigin(m);
                    }
                }
                a.drive = toIdeal(initial);
                for (auto entry : specs) {
                    auto obj = entry.toObject();
                    if (obj["jointId"].toInt() != joint.id || obj["axis"].toString() != key) continue;
                    a.drive = model::jointMotorsFromJson({obj}, joint.type).at(0);
                    ++restored;
                    break;
                }
                axes.push_back(std::move(a));
            }
        }
        unmatched = int(specs.size()) - restored;
    }

    QDoubleSpinBox* spin(const char* id, double low, double high, int precision, double value) {
        auto* box = new SmartDoubleSpinBox;
        box->setObjectName(id);
        box->setDecimals(precision);
        box->setRange(low, high);
        box->setValue(value);
        box->setFixedWidth(dp(110));
        return box;
    }

    void frame() {
        const double t = timeline->value() * duration->value() / timeline->maximum();
        clock->setText(number(t, 6) + " s");
        plot->setCursorTime(t, current);
        const QSignalBlocker blocked(joints);
        for (int i = 0; i < int(axes.size()); ++i) {
            const auto& a = axes[i];
            joints->item(i, 2)->setText(a.drive.enabled ? number(a.value(t), 5) + " " + a.unit() : "—");
        }
        if (current >= 0)
            preview->setFrame(definitions, t, axes[current].id, axes[current].drive.axis);
        else
            preview->setFrame(definitions, t, -1, {});
    }
    void refresh() {
        const QSignalBlocker blocked(joints);
        definitions = {};
        int active = 0;
        bool truncated = false;
        for (int i = 0; i < int(axes.size()); ++i) {
            const auto& a = axes[i];
            auto spec = model::jointMotorsToJson({a.drive}).first().toObject();
            spec["jointId"] = a.id;
            definitions.append(spec);
            const bool enabled = a.drive.enabled;
            active += enabled;
            truncated |= enabled && a.drive.points.back()[0] > duration->value() + 1.e-10;
            joints->item(i, 0)->setCheckState(enabled ? Qt::Checked : Qt::Unchecked);
            joints->item(i, 1)->setText(enabled ? a.mode() : label("被动", "Passive"));
            joints->item(i, 1)->setForeground(enabled ? a.color : QColor("#99a7b6"));
        }
        count->setText(label("启用 %1 / %2 轴", "%1 / %2 active").arg(active).arg(axes.size()));
        apply->setEnabled(active > 0);
        notice->setText(axes.empty() ? label("模型中没有可驱动的运动副。", "No compatible joints in the model.")
            : !active ? label("请勾选至少一个驱动轴。", "Select at least one axis.")
            : truncated ? label("分析时长早于部分目标的末点。", "Some targets extend past the analysis duration.")
            : adjusted ? label("已按理想驱动要求补正零点，原目标可在电机设置中查看。",
                               "Ideal targets start at zero. Motor settings retain the original commands.")
            : label("未勾选的轴不施加驱动。", "Unchecked axes are passive."));
        plot->rebuild(duration->value());
        frame();
    }
    void table(int selected = -1) {
        const QSignalBlocker blocked(points);
        points->setRowCount(0);
        for (auto* b : {motor, ideal, add, remove, paste}) b->setEnabled(current >= 0);
        if (current < 0) return;
        const auto& a = axes[current];
        caption->setText(a.title + "  ·  " + a.mode());
        caption->setToolTip(caption->text());
        ideal->setEnabled(!a.ideal());
        hint->setText(a.ideal()
            ? label("理想位置从零起步。相邻点间用五次曲线平滑过渡，每个目标点速度和加速度均为零。",
                    "Ideal motion starts at zero. Quintic segments reach each target at zero speed and acceleration.")
            : label("电机指令线性插值，末值保持。在电机设置中调整增益、前馈和限幅。",
                    "Motor targets interpolate linearly and hold the last value. Edit gains, feed-forward and limits in Motor settings."));
        points->setHorizontalHeaderLabels({label("时间 (s)", "Time (s)"), a.quantity() + " (" + a.unit() + ")"});
        points->setRowCount(int(a.drive.points.size()));
        for (int i = 0; i < points->rowCount(); ++i) {
            const auto& row = a.drive.points[i];
            for (int j = 0; j < 2; ++j) {
                auto* item = new QTableWidgetItem(number(j ? row[a.column()] * a.scale() : row[0], 15));
                item->setTextAlignment(Qt::AlignCenter);
                item->setToolTip(item->text());
                if (i == 0 && a.ideal()) {
                    item->setFlags(item->flags() & ~Qt::ItemIsEditable);
                    item->setToolTip(label("初始构型为零点", "The initial pose is the fixed origin."));
                    item->setForeground(QColor("#91a2b4"));
                }
                points->setItem(i, j, item);
            }
        }
        if (selected >= 0) points->setCurrentCell(std::min(selected, points->rowCount() - 1), 1);
    }
    void select(int row) {
        if (row < 0 || row >= int(axes.size())) return;
        joints->setCurrentCell(row, 0);
        joints->scrollToItem(joints->item(row, 0));
    }
    void invalid() {
        QMessageBox::warning(this, windowTitle(),
            label("请填写有限数值，时间从非负值开始并严格递增。理想驱动第一行必须是 0 秒、目标值 0。",
                  "Enter finite values at strictly increasing nonnegative times. Ideal drives must start at 0 s with target 0."));
    }
    bool replace(std::vector<Point> rows, int focus = -1) {
        auto& a = axes[current];
        auto test = a.drive;
        test.points = std::move(rows);
        if (!model::validateJointMotors(a.type, {test})) {
            table();
            invalid();
            return false;
        }
        test.enabled = true;
        a.drive = std::move(test);
        table(focus);
        refresh();
        return true;
    }
    void editCell(int row, int col) {
        if (current < 0) return;
        auto& a = axes[current];
        const int k = col == 0 ? 0 : a.column();
        bool ok = false;
        const auto value = points->item(row, col)->text().trimmed().toDouble(&ok) / (col ? a.scale() : 1.);
        auto& rows = a.drive.points;
        if (!ok || !std::isfinite(value) || (a.ideal() && row == 0 && value != 0.)
                || (!col && (value < 0. || (row && value <= rows[row-1][0])
                    || (row + 1 < int(rows.size()) && value >= rows[row+1][0])))) {
            const QSignalBlocker blocked(points);
            points->item(row, col)->setText(number(rows[row][k] * (col ? a.scale() : 1.), 14));
            invalid();
            return;
        }
        rows[row][k] = value;
        {
            const QSignalBlocker blocked(points);
            points->item(row, col)->setToolTip(points->item(row, col)->text());
        }
        a.drive.enabled = true;
        refresh();
    }
    void pasteRows() {
        if (current < 0) return;
        const auto& a = axes[current];
        std::vector<Point> rows;
        for (auto line : QApplication::clipboard()->text().split('\n')) {
            line = line.replace(',', ' ').simplified();
            if (line.isEmpty()) continue;
            const auto cells = line.split(' ');
            if (cells.size() != 2) {
                QMessageBox::warning(this, windowTitle(),
                    label("请粘贴两列数字，顺序为时间和目标值。", "Paste two numeric columns, time and target."));
                return;
            }
            bool timeOk = false, targetOk = false;
            const double t = cells[0].toDouble(&timeOk);
            const double target = cells[1].toDouble(&targetOk) / a.scale();
            if (!timeOk || !targetOk || !std::isfinite(t) || !std::isfinite(target)) return invalid();
            // Retain hidden speed and feed-forward commands at matching times.
            Point row{t, 0., 0., 0.};
            const auto& old = a.drive.points;
            auto it = std::lower_bound(old.begin(), old.end(), t,
                                       [](const auto& p, double time) { return p[0] < time; });
            if (it != old.end() && (*it)[0] == t) row = *it;
            row[a.column()] = target;
            rows.push_back(row);
        }
        if (rows.empty()) return invalid();
        replace(std::move(rows), 0);
    }
    void insertRow() {
        auto rows = axes[current].drive.points;
        int index = points->currentRow() + 1;
        if (index == 0) index = int(rows.size());
        auto added = rows[index - 1];
        if (index < int(rows.size())) {
            for (int j = 0; j < 4; ++j)
                added[j] = std::lerp(added[j], rows[index][j], .5);
        } else {
            added[0] = added[0] < duration->value() ? duration->value() : added[0] + .1;
        }
        rows.insert(rows.begin() + index, added);
        replace(std::move(rows), index);
    }
    void deleteRows() {
        auto& a = axes[current];
        auto rows = a.drive.points;
        const int selected = points->currentRow();
        for (int i = int(rows.size()) - 1; i >= 0; --i)
            if (points->item(i, 0)->isSelected() && rows.size() > 1 && !(i == 0 && a.ideal()))
                rows.erase(rows.begin() + i);
        if (rows.size() != a.drive.points.size()) replace(std::move(rows), selected);
    }
    void editMotor() {
        auto& a = axes[current];
        Motor candidate = a.drive;
        if (a.ideal()) {
            candidate = a.motorDraft.value_or(Motor{});
            candidate.axis = a.drive.axis;
            candidate.enabled = true;
            if (!a.motorDraft && a.linear()) {
                candidate.kp = 400.;
                candidate.kd = 20.;
                candidate.limit = 100.;
            }
            if (!a.motorDraft) {
                candidate.lowerLimit = a.linear() ? -.1 : -.5 * std::acos(-1.);
                candidate.upperLimit = -candidate.lowerLimit;
            }
            if (candidate.mode == "position" && !needsOrigin(candidate)) {
                auto rows = a.drive.points;
                // Feed-forward effort and independent target speed belong to
                // the motor draft, not to the ideal position law.
                for (auto& p : rows) {
                    auto it = std::lower_bound(candidate.points.begin(), candidate.points.end(), p[0],
                                               [](const auto& v, double t) { return v[0] < t; });
                    if (it != candidate.points.end() && (*it)[0] == p[0]) {
                        p[2] = (*it)[2];
                        p[3] = (*it)[3];
                    }
                }
                candidate.points = std::move(rows);
            }
        }
        model::JointMotors draft{candidate};
        if (!editJointMotors(this, a.type, draft, true)) return;
        if (a.ideal()) a.idealDraft = a.drive;
        a.drive = draft.front();
        table();
        refresh();
    }
    void restoreIdeal() {
        auto& a = axes[current];
        if (a.ideal()) return;
        if (a.drive.mode == "position" && needsOrigin(a.drive)) {
            const bool append = a.drive.points.front()[0] > 0.;
            if (QMessageBox::question(this, windowTitle(), append
                    ? label("理想驱动必须从零开始。是否在现有目标前插入 (0 s, 0)？",
                            "Ideal motion starts at zero. Insert (0 s, 0) before the current targets?")
                    : label("理想驱动必须从零开始。是否将 0 秒的目标改为零？",
                            "Ideal motion starts at zero. Set the first target at 0 s to zero?"),
                    QMessageBox::Yes | QMessageBox::Cancel, QMessageBox::Cancel) != QMessageBox::Yes)
                return;
        }
        a.motorDraft = a.drive;
        auto restored = a.drive.mode == "position" ? toIdeal(a.drive)
                                                  : a.idealDraft.value_or(toIdeal(a.drive));
        restored.enabled = a.drive.enabled;
        a.drive = std::move(restored);
        table();
        refresh();
    }

    QLabel* heading(QString text) {
        auto* w = new QLabel(text);
        auto f = w->font();
        f.setBold(true);
        w->setFont(f);
        return w;
    }
    QPushButton* button(const char* id, QString text) {
        auto* b = new QPushButton(text);
        b->setObjectName(id);
        b->setAutoDefault(false);
        return b;
    }
    void setupList(QSplitter* split) {
        auto* section = new QWidget(split);
        auto* layout = new QVBoxLayout(section);
        layout->setContentsMargins(0,0,0,0);
        auto* row = new QHBoxLayout;
        row->addWidget(heading(label("关节轴", "Joint axes")));
        row->addStretch();
        count = new QLabel;
        row->addWidget(count);
        layout->addLayout(row);
        joints = new QTableWidget(int(axes.size()), 3);
        joints->setObjectName("jointAxes");
        joints->setHorizontalHeaderLabels({label("关节", "Joint"), label("驱动", "Mode"), label("目标", "Target")});
        joints->setSelectionMode(QAbstractItemView::SingleSelection);
        joints->setSelectionBehavior(QAbstractItemView::SelectRows);
        joints->setEditTriggers(QAbstractItemView::NoEditTriggers);
        joints->verticalHeader()->hide();
        joints->verticalHeader()->setDefaultSectionSize(dp(34));
        joints->setAlternatingRowColors(true);
        joints->setShowGrid(false);
        joints->setWordWrap(false);
        joints->horizontalHeader()->setSectionResizeMode(0, QHeaderView::Stretch);
        joints->horizontalHeader()->setSectionResizeMode(1, QHeaderView::ResizeToContents);
        joints->horizontalHeader()->setMinimumSectionSize(dp(42));
        joints->setColumnWidth(2, dp(74));
        joints->setMinimumWidth(dp(235));
        for (int i = 0; i < int(axes.size()); ++i) {
            const auto& a = axes[i];
            QPixmap key(dps(11,11));
            key.fill(Qt::transparent);
            {
                QPainter p(&key);
                p.setRenderHint(QPainter::Antialiasing);
                p.setPen(Qt::NoPen);
                p.setBrush(a.color);
                p.drawEllipse(key.rect().adjusted(0,0,-1,-1));
            }
            auto* title = new QTableWidgetItem(QIcon(key), a.title);
            title->setToolTip(a.title + "\n" + axisName(a.type, a.drive.axis));
            title->setData(Qt::UserRole, a.id);
            title->setData(Qt::UserRole + 1, a.drive.axis);
            title->setCheckState(a.drive.enabled ? Qt::Checked : Qt::Unchecked);
            joints->setItem(i, 0, title);
            for (int j = 1; j < 3; ++j) {
                auto* cell = new QTableWidgetItem;
                cell->setTextAlignment(Qt::AlignCenter);
                joints->setItem(i, j, cell);
            }
        }
        layout->addWidget(joints, 1);
        auto* actions = new QHBoxLayout;
        auto* all = button("jointAll", label("全部启用", "Enable all"));
        auto* none = button("jointNone", label("全部停用", "Disable all"));
        actions->addWidget(all);
        actions->addWidget(none);
        layout->addLayout(actions);
        for (auto* b : {all, none})
            connect(b, &QPushButton::clicked, this, [this, b, all] {
                for (auto& a : axes) a.drive.enabled = b == all;
                refresh();
            });
        connect(joints, &QTableWidget::currentCellChanged, this, [this](int row) {
            if (current == row || row < 0) return;
            current = row;
            table();
            frame();
        });
        connect(joints, &QTableWidget::cellChanged, this, [this](int i, int j) {
            if (j != 0) return;
            axes[i].drive.enabled = joints->item(i, 0)->checkState() == Qt::Checked;
            select(i);
            refresh();
        });
    }
    void setupTargets(QSplitter* split) {
        auto* section = new QWidget(split);
        auto* layout = new QVBoxLayout(section);
        layout->setContentsMargins(0,0,0,0);
        caption = heading(label("目标时程", "Target schedule"));
        caption->setTextFormat(Qt::PlainText);
        caption->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Preferred);
        layout->addWidget(caption);
        points = new QTableWidget(0, 2);
        points->setObjectName("jointPoints");
        points->setAlternatingRowColors(true);
        points->setItemDelegate(new PointDisplay(points));
        points->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
        points->horizontalHeader()->setSectionResizeMode(0, QHeaderView::Interactive);
        points->setColumnWidth(0, dp(79));
        points->verticalHeader()->setDefaultSectionSize(dp(30));
        points->setSelectionBehavior(QAbstractItemView::SelectRows);
        points->setEditTriggers(QAbstractItemView::DoubleClicked | QAbstractItemView::SelectedClicked
                                | QAbstractItemView::EditKeyPressed | QAbstractItemView::AnyKeyPressed);
        points->setMinimumHeight(dp(110));
        layout->addWidget(points, 1);
        auto* actions = new QHBoxLayout;
        add = button("jointAdd", label("添加", "Add"));
        remove = button("jointDelete", label("删除", "Delete"));
        paste = button("jointPaste", label("粘贴", "Paste"));
        add->setToolTip(label("在当前行后插入时刻", "Insert a time after the selected row"));
        paste->setToolTip(label("以两列数据替换本轴时程，时间和目标用空格、逗号或制表符分隔。",
                                "Replace this schedule with two columns of numbers separated by spaces, commas or tabs."));
        for (auto* b : {add, remove, paste}) actions->addWidget(b);
        layout->addLayout(actions);
        hint = new QLabel;
        hint->setWordWrap(true);
        layout->addWidget(hint);
        auto* modes = new QHBoxLayout;
        motor = button("jointMotor", label("电机设置…", "Motor settings…"));
        ideal = button("jointIdeal", label("恢复理想", "Use ideal"));
        motor->setToolTip(label("确认设置后，本轴使用有限输出的电机。取消保留当前驱动。",
                                "Confirm to use a finite motor on this axis. Cancel to keep the current drive."));
        for (auto* b : {motor, ideal}) modes->addWidget(b);
        layout->addLayout(modes);
        auto* shortcut = new QShortcut(QKeySequence::Paste, points);
        shortcut->setContext(Qt::WidgetShortcut);
        connect(shortcut, &QShortcut::activated, paste, &QPushButton::click);
        connect(add, &QPushButton::clicked, this, &DriveEditor::insertRow);
        connect(remove, &QPushButton::clicked, this, &DriveEditor::deleteRows);
        connect(paste, &QPushButton::clicked, this, &DriveEditor::pasteRows);
        connect(ideal, &QPushButton::clicked, this, &DriveEditor::restoreIdeal);
        connect(motor, &QPushButton::clicked, this, &DriveEditor::editMotor);
        connect(points, &QTableWidget::cellChanged, this, &DriveEditor::editCell);
        connect(points, &QTableWidget::currentCellChanged, this, [this](int row) {
            if (row >= 0 && current >= 0)
                timeline->setValue(qRound(std::min(1., axes[current].drive.points[row][0] / duration->value()) * 1000));
        });
    }
    void setupPreview(QSplitter* split, const model::GuiModel& model) {
        auto* section = new QWidget(split);
        auto* layout = new QVBoxLayout(section);
        layout->setContentsMargins(0,0,0,0);
        preview = new JointDrivePreview(model);
        preview->setObjectName("jointPreview");
        preview->onJointSelected = [this](int id, const QString& axis) {
            for (int i = 0; i < int(axes.size()); ++i)
                if (axes[i].id == id && (axis.isEmpty() || axes[i].drive.axis == axis)) {
                    select(i);
                    return;
                }
        };
        layout->addWidget(preview, 3);
        auto* title = new QHBoxLayout;
        title->addWidget(heading(label("目标曲线", "Target curves")));
        title->addStretch();
        clock = new QLabel;
        clock->setMinimumWidth(dp(105));
        clock->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
        title->addWidget(clock);
        layout->addLayout(title);
        auto* scroll = new QScrollArea;
        scroll->setFrameShape(QFrame::NoFrame);
        scroll->setWidgetResizable(true);
        scroll->setMinimumHeight(dp(102));
        plot = new TargetPlot(axes);
        scroll->setWidget(plot);
        layout->addWidget(scroll, 2);
        timeline = new QSlider(Qt::Horizontal);
        timeline->setObjectName("jointTime");
        timeline->setRange(0, 1000);
        layout->addWidget(timeline);
        plot->onSeek = [this](double fraction, int index) {
            if (index >= 0) select(index);
            timeline->setValue(qRound(fraction * timeline->maximum()));
        };
        connect(timeline, &QSlider::valueChanged, this, &DriveEditor::frame);
    }
public:
    DriveEditor(QWidget* parent, const model::GuiModel& model, const analysis::AnalysisTask& task, bool creating)
        : QDialog(parent) {
        read(model, task);
        setObjectName("jointDriveDialog");
        setWindowTitle(label("关节驱动", "Joint drives"));
        setWindowFlag(Qt::WindowMaximizeButtonHint);
        const auto& o = task.dynamicOptions;
        auto* root = new QVBoxLayout(this);
        root->setSpacing(dp(11));
        auto* top = new QHBoxLayout;
        name = new QLineEdit(task.name);
        name->setObjectName("driveName");
        duration = spin("driveDuration", 1.e-9, 1.e6, 9, o.totalTime);
        step = spin("driveStepMs", 1.e-6, 1.e6, 6, o.timeStep * 1000.);
        top->addWidget(new QLabel(label("任务名称", "Task name")));
        top->addWidget(name, 1);
        top->addWidget(new QLabel(label("时长 (s)", "Duration (s)")));
        top->addWidget(duration);
        top->addWidget(new QLabel(label("步长 (ms)", "Time step (ms)")));
        top->addWidget(step);
        root->addLayout(top);
        auto* split = new QSplitter(Qt::Horizontal);
        split->setChildrenCollapsible(false);
        split->setHandleWidth(dp(12));
        setupList(split);
        setupTargets(split);
        setupPreview(split, model);
        split->setSizes({dp(335), dp(280), dp(510)});
        root->addWidget(split, 1);
        auto* env = new QHBoxLayout;
        gravity = new QCheckBox(label("自重", "Gravity"));
        gravity->setObjectName("driveWeight");
        gravity->setChecked(task.options.considerSelfWeight ||
            std::find(task.options.activeLoadGroupIds.begin(), task.options.activeLoadGroupIds.end(),
                      model.selfWeightGroupId()) != task.options.activeLoadGroupIds.end());
        ground = new QCheckBox(label("地面接触", "Ground contact"));
        ground->setObjectName("driveGround");
        ground->setChecked(o.considerGroundContact);
        mu = spin("driveFriction", 0., 10., 4, o.frictionMu);
        autoSteps = new QCheckBox(label("按接触刚度自动细分时间步", "Automatic contact substeps"));
        autoSteps->setObjectName("driveAutoSteps");
        autoSteps->setChecked(o.autoContactTimeStep);
        env->addWidget(gravity);
        env->addSpacing(dp(14));
        env->addWidget(ground);
        env->addWidget(new QLabel(label("摩擦系数 μ", "Friction μ")));
        env->addWidget(mu);
        env->addWidget(autoSteps);
        env->addStretch();
        root->addLayout(env);
        auto* bottom = new QHBoxLayout;
        notice = new QLabel;
        notice->setWordWrap(true);
        bottom->addWidget(notice, 1);
        auto* actions = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel);
        apply = actions->button(QDialogButtonBox::Ok);
        apply->setObjectName("driveAccept");
        apply->setText(creating ? label("创建并求解", "Create and run") : label("确定", "OK"));
        apply->setDefault(true);
        actions->button(QDialogButtonBox::Cancel)->setText(label("取消", "Cancel"));
        bottom->addWidget(actions);
        root->addLayout(bottom);
        connect(actions, &QDialogButtonBox::rejected, this, &QDialog::reject);
        connect(actions, &QDialogButtonBox::accepted, this, [this] {
            const double steps = duration->value() * 1000. / step->value();
            if (steps < 1. - 1.e-10 || steps > 1.e7) {
                QMessageBox::warning(this, windowTitle(),
                    label("请调整时长和步长，使分析步数在 1 至 10⁷ 之间。",
                          "Use a duration and time step giving 1 to 10⁷ steps."));
                return;
            }
            if (unmatched > 0 && QMessageBox::question(this, windowTitle(),
                    label("原任务有 %1 条重复或已失效的关节轴，无法应用到当前模型。是否移除这些设置并继续？",
                          "%1 saved joint axes are missing or duplicated. Remove these entries and continue?")
                        .arg(unmatched), QMessageBox::Yes | QMessageBox::Cancel,
                    QMessageBox::Cancel) != QMessageBox::Yes)
                return;
            if (apply->isEnabled()) accept();
        });
        for (QWidget* w : {static_cast<QWidget*>(mu), static_cast<QWidget*>(autoSteps)}) {
            w->setEnabled(ground->isChecked());
            connect(ground, &QCheckBox::toggled, w, &QWidget::setEnabled);
        }
        connect(duration, &QDoubleSpinBox::valueChanged, this, &DriveEditor::refresh);
        const auto available = screen()->availableGeometry().size() - QSize(32, 70);
        resize(dps(1190, 690).boundedTo(available));
        refresh();
        if (!axes.empty()) select(0);
        else table();
    }

    void save(analysis::AnalysisTask& task, int weightId) const {
        if (!name->text().trimmed().isEmpty()) task.name = name->text().trimmed();
        std::erase(task.options.activeLoadGroupIds, weightId);
        task.options.considerLoads = !task.options.activeLoadGroupIds.empty();
        task.options.considerSelfWeight = gravity->isChecked();
        task.options.considerGroundContact = ground->isChecked();
        task.options.includeJointMotors = true;
        auto& o = task.dynamicOptions;
        o.useJointMotors = true;
        o.analysisType = "driven";
        o.considerGroundContact = ground->isChecked();
        o.autoContactTimeStep = autoSteps->isChecked();
        o.frictionMu = mu->value();
        o.totalTime = duration->value();
        o.timeStep = step->value() * .001;
        o.robotDynamics.remove("motorOverrides");
        o.robotDynamics["jointDrives"] = definitions;
    }
};
} // namespace

bool editJointDrives(QWidget* parent, const model::GuiModel& model, analysis::AnalysisTask& task, bool creating) {
    try {
        DriveEditor editor(parent, model, task, creating);
        if (editor.exec() != QDialog::Accepted) return false;
        editor.save(task, model.selfWeightGroupId());
        return true;
    } catch (const std::exception& e) {
        QMessageBox::warning(parent, label("关节驱动", "Joint drives"), QString::fromUtf8(e.what()));
        return false;
    }
}
} // namespace gt::ui
