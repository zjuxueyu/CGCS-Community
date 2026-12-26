#include "dialogs/JointDriveDialog.h"

#include "analysis/AnalysisTaskTypes.h"
#include "analysis/IdealJointDrive.h"
#include "analysis/JointDriveTasks.h"
#include "ui/JointDrivePreview.h"
#include "ui/JointMotorEditor.h"
#include "ui/UiHelpers.h"
#include "ui/UiLanguage.h"

#include <QApplication>
#include <QCheckBox>
#include <QClipboard>
#include <QDialogButtonBox>
#include <QElapsedTimer>
#include <QHeaderView>
#include <QLabel>
#include <QLineEdit>
#include <QMessageBox>
#include <QMouseEvent>
#include <QPainter>
#include <QPushButton>
#include <QScrollArea>
#include <QScrollBar>
#include <QShortcut>
#include <QSignalBlocker>
#include <QSlider>
#include <QSplitter>
#include <QStyledItemDelegate>
#include <QTableWidget>
#include <QTimer>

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

constexpr int plotLeft = 47, plotRight = 13;

// One row per enabled coordinate. The horizontal scale is shared; each
// actuator keeps its own command range, including when the units match.
class TargetTrace final : public QWidget {
    const Axis& axis;
    QPolygonF samples;
    double duration = 1., time = 0., low = 0., high = 0.;
    bool selected = false;

    QRectF chart() const {
        const auto top = fontMetrics().height() + dp(13);
        return {double(dp(plotLeft)), double(top), double(std::max(1, width() - dp(plotLeft) - dp(plotRight))),
                double(std::max(1, height() - top - dp(10)))};
    }

    void seek(double x) {
        const auto box = chart();
        onSeek(std::clamp((x - box.left()) / box.width(), 0., 1.), index);
    }
    void mousePressEvent(QMouseEvent* e) override {
        if (e->button() != Qt::LeftButton) return;
        if (e->position().y() < chart().top() - dp(4))
            onSeek(time / duration, index);
        else
            seek(e->position().x());
    }
    void mouseMoveEvent(QMouseEvent* e) override {
        if (e->buttons() & Qt::LeftButton) seek(e->position().x());
    }
    void paintEvent(QPaintEvent*) override {
        QPainter p(this);
        p.setRenderHint(QPainter::Antialiasing);
        const bool dark = palette().color(QPalette::Window).lightness() < 128;
        const QColor paper(dark ? "#19212b" : "#f4f7fa");
        const QColor text(dark ? "#d1dbea" : "#324760");
        const QColor muted(dark ? "#98aabd" : "#61778e");
        const QColor grid(dark ? "#2c3b4a" : "#dce5ec");
        const auto color = dark ? axis.color : axis.color.darker(155);
        const QRectF card = QRectF(rect()).adjusted(.5, .5, -.5, -.5);
        QColor tint = color;
        tint.setAlpha(selected ? 130 : 0);
        p.setPen(QPen(tint, 1));
        p.setBrush(paper);
        p.drawRoundedRect(card, dp(5), dp(5));
        if (selected) {
            tint.setAlpha(15);
            p.setBrush(tint);
            p.setPen(Qt::NoPen);
            p.drawRoundedRect(card, dp(5), dp(5));
        }
        auto font = this->font();
        font.setWeight(QFont::DemiBold);
        p.setFont(font);
        auto header = rect().adjusted(dp(10), dp(3), -dp(10), 0);
        header.setHeight(fontMetrics().height() + dp(3));
        const auto value = number(axis.value(time), 5) + " " + axis.unit();
        p.setPen(color);
        p.drawText(header, Qt::AlignRight | Qt::AlignVCenter, value);
        header.setRight(header.right() - p.fontMetrics().horizontalAdvance(value) - dp(9));
        p.setPen(selected ? color : text);
        p.drawText(header, Qt::AlignLeft | Qt::AlignVCenter,
                   p.fontMetrics().elidedText(axis.title, Qt::ElideMiddle, header.width()));

        const auto box = chart();
        auto x = [&](double t) { return box.left() + (t / duration) * box.width(); };
        auto y = [&](double v) { return box.bottom() - (v - low) / (high - low) * box.height(); };
        p.setPen(QPen(grid, 1));
        for (int k = 0; k <= 4; ++k) {
            const double u = x(duration * k / 4.);
            p.drawLine(QPointF(u, box.top()), QPointF(u, box.bottom()));
        }
        for (const double v : {box.top(), box.bottom()})
            p.drawLine(QPointF(box.left(), v), QPointF(box.right(), v));
        p.setPen(QPen(dark ? QColor("#46576a") : QColor("#b6c8db"), 1));
        p.drawLine(QPointF(box.left(), y(0.)), QPointF(box.right(), y(0.)));
        font.setWeight(QFont::Normal);
        font.setPixelSize(dp(10));
        p.setFont(font);
        p.setPen(muted);
        auto tick = [&](double v) {
            const QRectF bounds(dp(1), y(v) - dp(8), box.left() - dp(7), dp(16));
            p.drawText(bounds, Qt::AlignVCenter | Qt::AlignRight, number(v, 3));
        };
        tick(high);
        tick(low);
        if (std::min(y(0.) - box.top(), box.bottom() - y(0.)) > dp(17)) tick(0.);
        QPolygonF line;
        line.reserve(samples.size() + 2);
        for (const auto& s : samples) line << QPointF(x(s.x()), y(s.y()));
        p.setPen(QPen(color, selected ? dp(2) : 1.65, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
        p.setBrush(Qt::NoBrush);
        p.drawPolyline(line);
        if (selected && axis.drive.points.size() < 48) {
            p.setBrush(paper);
            p.setPen(QPen(color, 1.4));
            for (const auto& key : axis.drive.points)
                if (key[0] <= duration)
                    p.drawEllipse(QPointF(x(key[0]), y(key[axis.column()] * axis.scale())), dp(2), dp(2));
        }
        const double cursor = x(time);
        p.setPen(QPen(muted, 1, Qt::DashLine));
        p.drawLine(QPointF(cursor, box.top()), QPointF(cursor, box.bottom()));
        p.setPen(QPen(paper, 1));
        p.setBrush(color);
        p.drawEllipse(QPointF(cursor, y(axis.value(time))), dp(3), dp(3));
    }

public:
    const int index;
    std::function<void(double, int)> onSeek;

    TargetTrace(const Axis& a, int i) : axis(a), index(i) {
        setObjectName("jointPlotRow");
        setProperty("axisIndex", index);
        setAccessibleName(axis.title);
        setMinimumHeight(dp(47) + fontMetrics().height());
        setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
        setCursor(Qt::CrossCursor);
    }
    void sample(double end) {
        duration = end;
        setToolTip(axis.title + "  ·  " + axis.mode() + "  ·  " + axis.quantity() + " (" + axis.unit() + ")");
        samples.clear();
        low = high = 0.;
        auto add = [&](double t) {
            const double v = axis.value(t);
            samples << QPointF(t, v);
            high = std::max(high, v);
            low = std::min(low, v);
        };
        add(0.);
        // Include each exact knot. Linear motor commands need no intermediate
        // samples; smooth ideal segments are sampled between those same knots.
        auto segment = [&](double t) {
            const auto prev = samples.last().x();
            if (t <= prev) return;
            const int n = axis.ideal() ? std::max(1, int(std::ceil(350. * (t - prev) / end))) : 1;
            for (int k = 1; k < n; ++k) add(std::lerp(prev, t, double(k) / n));
            add(t);
        };
        for (const auto& point : axis.drive.points) {
            if (point[0] >= end) break;
            segment(point[0]);
        }
        segment(end);
        if (high == low) { high = 1.; low = -1.; }
        update();
    }
    void setFrame(double t, int row) {
        time = t;
        selected = row == index;
        update();
    }
};

class TargetPlot final : public QScrollArea {
    const std::vector<Axis>& axes;
    std::vector<TargetTrace*> traces;
    QVBoxLayout* rows;
    QLabel* empty;
    int selected = -1;

    void resizeEvent(QResizeEvent* event) override {
        QScrollArea::resizeEvent(event);
        for (auto* trace : traces)
            if (trace->index == selected)
                ensureWidgetVisible(trace, 0, 0);
    }

public:
    std::function<void(double, int)> onSeek;

    explicit TargetPlot(const std::vector<Axis>& source) : axes(source) {
        setObjectName("jointPlot");
        setFrameShape(QFrame::NoFrame);
        setWidgetResizable(true);
        setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
        setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
        auto* track = new QWidget;
        rows = new QVBoxLayout(track);
        rows->setContentsMargins(0, 0, 0, 0);
        rows->setSpacing(dp(5));
        rows->setSizeConstraint(QLayout::SetMinAndMaxSize);
        empty = new QLabel(label("暂无驱动", "No active drives"));
        empty->setAlignment(Qt::AlignCenter);
        rows->addWidget(empty);
        setWidget(track);
        track->setAutoFillBackground(false);
        viewport()->setAutoFillBackground(false);
    }

    void setCursorTime(double t, int row) {
        for (auto* trace : traces) {
            trace->setFrame(t, row);
            if (trace->index == row && row != selected)
                ensureWidgetVisible(trace, 0, 0);
        }
        selected = row;
    }
    void rebuild(double end) {
        int slot = 0;
        for (int i = 0; i < int(axes.size()); ++i) {
            if (!axes[i].drive.enabled) continue;
            while (slot < int(traces.size()) && traces[slot]->index < i) {
                delete traces[slot];
                traces.erase(traces.begin() + slot);
            }
            if (slot == int(traces.size()) || traces[slot]->index != i) {
                auto* trace = new TargetTrace(axes[i], i);
                trace->onSeek = onSeek;
                rows->insertWidget(slot, trace, 1);
                traces.insert(traces.begin() + slot, trace);
            }
            traces[slot++]->sample(end);
        }
        while (int(traces.size()) > slot) {
            delete traces.back();
            traces.pop_back();
        }
        empty->setVisible(traces.empty());
        rows->activate();
        selected = -1;
    }
};


// Keep the time labels fixed when the list of plots scrolls.
class TimeScale final : public QWidget {
    TargetPlot* plot;
    QDoubleSpinBox* duration;

    void paintEvent(QPaintEvent*) override {
        QPainter p(this);
        p.setPen(palette().color(QPalette::Window).lightness() < 128 ? QColor("#a0b0c4") : QColor("#556b82"));
        auto f = font();
        f.setPixelSize(dp(11));
        p.setFont(f);
        const int span = plot->viewport()->width() - dp(plotLeft) - dp(plotRight);
        const int n = span > 4 * (p.fontMetrics().horizontalAdvance(number(duration->value() / 4., 4)) + dp(12))
            ? 4 : 2;
        p.drawText(QRect(0, 0, dp(plotLeft) - dp(7), height()), Qt::AlignCenter, "t (s)");
        for (int i = 0; i <= n; ++i) {
            const auto tick = number(duration->value() * i / n, 4);
            const int w = p.fontMetrics().horizontalAdvance(tick) + dp(3);
            const int x = std::min(width() - w, dp(plotLeft) + span * i / n - w / 2);
            p.drawText(QRect(x, 0, w, height()), Qt::AlignCenter, tick);
        }
    }
public:
    TimeScale(TargetPlot* plots, QDoubleSpinBox* end) : plot(plots), duration(end) {
        setFixedHeight(dp(19));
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
    QLabel *caption, *count, *clock, *notice;
    QLineEdit* name;
    QDoubleSpinBox *duration, *step, *mu;
    QCheckBox *gravity, *ground, *autoSteps;
    QPushButton *apply, *ideal, *motor, *add, *remove, *paste;
    QSlider* timeline;
    QPushButton* play;
    QTimer playback;
    QElapsedTimer elapsed;
    int startTick = 0;
    JointDrivePreview* preview;
    TargetPlot* plot;
    QWidget* timeScale;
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
        box->setFixedWidth(dp(98));
        return box;
    }

    void frame() {
        const double t = seconds();
        clock->setText(number(t, 6) + " s");
        plot->setCursorTime(t, current);
        if (current >= 0) {
            preview->setAccentColor(axes[current].color);
            preview->setFrame(definitions, t, axes[current].id, axes[current].drive.axis);
        } else {
            preview->setFrame(definitions, t, -1, {});
        }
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
            joints->item(i, 1)->setForeground(enabled ? QBrush() : QBrush(QColor("#8997a7")));
        }
        count->setText(QString("%1 / %2").arg(active).arg(axes.size()));
        apply->setEnabled(active > 0);
        if (!active) play->setChecked(false);
        play->setEnabled(active > 0);
        timeline->setEnabled(active > 0);
        notice->setText(axes.empty() ? label("无可驱动关节", "No compatible joints")
            : truncated ? label("时程超出时长", "Targets exceed duration")
            : adjusted ? label("已补正零点", "Origin adjusted") : QString());
        notice->setToolTip(axes.empty() ? QString()
            : truncated ? label("分析结束后还有目标点。", "Some targets extend past the analysis duration.")
            : label("已按理想驱动要求补正零点，原目标可在电机设置中查看。",
                    "Ideal targets start at zero. Motor settings retain the original commands."));
        notice->setVisible(!notice->text().isEmpty());
        plot->rebuild(duration->value());
        timeScale->setVisible(active > 0);
        timeScale->update();
        frame();
    }
    void table(int selected = -1) {
        const QSignalBlocker blocked(points);
        points->setRowCount(0);
        for (auto* b : {motor, ideal, add, remove, paste}) b->setEnabled(current >= 0);
        ideal->setVisible(current >= 0 && !axes[current].ideal());
        if (current < 0) return;
        const auto& a = axes[current];
        caption->setText(a.title);
        caption->setToolTip(caption->text());
        ideal->setEnabled(!a.ideal());
        points->horizontalHeader()->setToolTip(a.ideal()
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
        play->setChecked(false);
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
        row->addWidget(heading(label("关节轴", "Axes")));
        count = new QLabel;
        row->addWidget(count);
        row->addStretch();
        auto* all = button("jointAll", label("全选", "All"));
        auto* none = button("jointNone", label("全不选", "None"));
        for (auto* b : {all, none}) {
            b->setFlat(true);
            row->addWidget(b);
        }
        layout->addLayout(row);
        joints = new QTableWidget(int(axes.size()), 2);
        joints->setObjectName("jointAxes");
        joints->horizontalHeader()->hide();
        joints->setSelectionMode(QAbstractItemView::SingleSelection);
        joints->setSelectionBehavior(QAbstractItemView::SelectRows);
        joints->setEditTriggers(QAbstractItemView::NoEditTriggers);
        joints->verticalHeader()->hide();
        joints->verticalHeader()->setDefaultSectionSize(dp(30));
        joints->setAlternatingRowColors(true);
        joints->setShowGrid(false);
        joints->setWordWrap(false);
        joints->horizontalHeader()->setSectionResizeMode(0, QHeaderView::Stretch);
        joints->horizontalHeader()->setSectionResizeMode(1, QHeaderView::ResizeToContents);
        joints->horizontalHeader()->setMinimumSectionSize(dp(42));
        joints->setMinimumSize(dps(200, 88));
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
            auto* mode = new QTableWidgetItem;
            mode->setTextAlignment(Qt::AlignCenter);
            joints->setItem(i, 1, mode);
        }
        layout->addWidget(joints, 1);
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
        points->verticalHeader()->hide();
        points->setShowGrid(false);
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
            if (row < 0 || current < 0) return;
            play->setChecked(false);
            timeline->setValue(qRound(std::min(1., axes[current].drive.points[row][0] / duration->value())
                                      * timeline->maximum()));
        });
    }
    void setTimeRange() {
        // Keep sub-millisecond knots reachable even on a narrow screen.
        const QSignalBlocker block(timeline);
        const auto fraction = double(timeline->value()) / timeline->maximum();
        const int ticks = qRound(std::clamp(duration->value() * 1.e6, 1.e5, 1.e8));
        timeline->setRange(0, ticks);
        timeline->setSingleStep(ticks / 1000);
        timeline->setPageStep(ticks / 100);
        timeline->setValue(qRound(fraction * ticks));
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
        layout->addWidget(preview, 1);
        auto* controls = new QHBoxLayout;
        play = button("jointPlay", {});
        play->setCheckable(true);
        play->setFixedWidth(dp(34));
        auto updatePlay = [this](bool running) {
            const auto text = running ? label("暂停", "Pause") : label("播放", "Play");
            play->setToolTip(text);
            play->setAccessibleName(text);
            QPixmap icon(dps(32, 32));
            icon.fill(Qt::transparent);
            QPainter p(&icon);
            p.setRenderHint(QPainter::Antialiasing);
            p.setWindow(0, 0, 32, 32);
            p.setPen(Qt::NoPen);
            p.setBrush(play->palette().color(QPalette::ButtonText));
            if (running) {
                p.drawRect(6, 5, 7, 22);
                p.drawRect(19, 5, 7, 22);
            } else {
                p.drawPolygon(QPolygonF{{8, 4}, {28, 16}, {8, 28}});
            }
            p.end();
            play->setIcon(QIcon(icon));
            play->setIconSize(dps(16, 16));
        };
        updatePlay(false);
        controls->addWidget(play);
        timeline = new QSlider(Qt::Horizontal);
        timeline->setObjectName("jointTime");
        setTimeRange();
        controls->addWidget(timeline, 1);
        clock = new QLabel;
        clock->setMinimumWidth(dp(68));
        clock->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
        controls->addWidget(clock);
        layout->addLayout(controls);

        playback.setInterval(16);
        connect(play, &QPushButton::toggled, this, [this, updatePlay](bool running) {
            updatePlay(running);
            if (!running) {
                playback.stop();
                return;
            }
            if (timeline->value() == timeline->maximum()) timeline->setValue(0);
            startTick = timeline->value();
            elapsed.start();
            playback.start();
        });
        connect(&playback, &QTimer::timeout, this, [this] {
            const auto end = timeline->maximum();
            const double tick = startTick + end * (elapsed.elapsed() * .001 / duration->value());
            timeline->setValue(qRound(std::min(double(end), tick)));
            if (tick >= end) play->setChecked(false);
        });
        connect(timeline, &QSlider::actionTriggered, this, [this] { play->setChecked(false); });
        connect(timeline, &QSlider::sliderPressed, this, [this] { play->setChecked(false); });
        connect(timeline, &QSlider::valueChanged, this, &DriveEditor::frame);
    }
    void setupPlots(QSplitter* split) {
        auto* section = new QWidget(split);
        section->setMinimumWidth(dp(200));
        auto* layout = new QVBoxLayout(section);
        layout->setContentsMargins(0, 0, 0, 0);
        layout->setSpacing(dp(4));
        plot = new TargetPlot(axes);
        layout->addWidget(plot, 1);
        timeScale = new TimeScale(plot, duration);
        layout->addWidget(timeScale);
        connect(plot->verticalScrollBar(), &QScrollBar::rangeChanged, timeScale, [this] { timeScale->update(); });
        plot->onSeek = [this](double fraction, int index) {
            play->setChecked(false);
            select(index);
            timeline->setValue(qRound(fraction * timeline->maximum()));
        };
    }
public:
    static constexpr int OpenDynamics = 2;
    DriveEditor(QWidget* parent, const model::GuiModel& model, const analysis::AnalysisTask& task, bool creating,
                bool withSettings = false)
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
        notice = new QLabel;
        notice->setStyleSheet("color: #d99340;");
        top->addWidget(notice);
        top->addWidget(new QLabel(label("时长 (s)", "Duration (s)")));
        top->addWidget(duration);
        top->addWidget(new QLabel(label("步长 (ms)", "Time step (ms)")));
        top->addWidget(step);
        root->addLayout(top);
        auto* split = new QSplitter(Qt::Horizontal);
        split->setChildrenCollapsible(false);
        split->setHandleWidth(dp(12));
        split->setStyleSheet("QSplitter::handle { background: transparent; }");
        auto* edit = new QSplitter(Qt::Vertical, split);
        edit->setHandleWidth(dp(12));
        edit->setChildrenCollapsible(false);
        setupList(edit);
        setupTargets(edit);
        edit->setSizes({dp(268), dp(272)});
        setupPreview(split, model);
        setupPlots(split);
        split->setSizes({dp(254), dp(620), dp(268)});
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
        mu->setFixedWidth(dp(76));
        autoSteps = new QCheckBox(label("自动子步", "Auto substeps"));
        autoSteps->setToolTip(label("按接触刚度自动细分时间步", "Subdivide the time step based on contact stiffness"));
        autoSteps->setObjectName("driveAutoSteps");
        autoSteps->setChecked(o.autoContactTimeStep);
        env->addWidget(gravity);
        env->addSpacing(dp(14));
        env->addWidget(ground);
        env->addWidget(new QLabel(label("摩擦系数 μ", "Friction μ")));
        env->addWidget(mu);
        env->addSpacing(dp(10));
        env->addWidget(autoSteps);
        env->addStretch();
        QPushButton* settings = nullptr;
        if (withSettings) {
            settings = button("jointDynamics", label("动力设置…", "Dynamics…"));
            settings->setToolTip(label("求解参数、惯量、索驱动和优化", "Solver, inertia, cable drives and optimization"));
            env->addWidget(settings);
        }
        auto* actions = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel);
        apply = actions->button(QDialogButtonBox::Ok);
        apply->setObjectName("driveAccept");
        apply->setText(creating ? label("创建并求解", "Create and run") : label("确定", "OK"));
        apply->setDefault(true);
        actions->button(QDialogButtonBox::Cancel)->setText(label("取消", "Cancel"));
        env->addWidget(actions, 0, Qt::AlignRight);
        root->addLayout(env);
        connect(actions, &QDialogButtonBox::rejected, this, &QDialog::reject);
        auto finish = [this](int result) {
            play->setChecked(false);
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
            if (result == OpenDynamics || apply->isEnabled()) done(result);
        };
        connect(actions, &QDialogButtonBox::accepted, this, [finish] { finish(QDialog::Accepted); });
        if (settings)
            connect(settings, &QPushButton::clicked, this, [finish] { finish(OpenDynamics); });
        for (QWidget* w : {static_cast<QWidget*>(mu), static_cast<QWidget*>(autoSteps)}) {
            w->setEnabled(ground->isChecked());
            connect(ground, &QCheckBox::toggled, w, &QWidget::setEnabled);
        }
        connect(duration, &QDoubleSpinBox::valueChanged, this, [this] {
            play->setChecked(false);
            setTimeRange();
            refresh();
        });
        const auto available = screen()->availableGeometry().size() - QSize(32, 70);
        resize(dps(1190, 690).boundedTo(available));
        refresh();
        if (!axes.empty()) select(0);
        else table();
    }

    int selectedAxis() const { return current; }
    double seconds() const { return timeline->value() * duration->value() / timeline->maximum(); }
    void restoreView(int axis, double t) {
        select(axis);
        timeline->setValue(qRound(std::min(1., t / duration->value()) * timeline->maximum()));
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

bool editDynamicTask(QWidget* parent, const model::GuiModel& model, analysis::AnalysisTask& task,
                     const std::function<bool(analysis::AnalysisTask&)>& editSettings) {
    // Some ordinary dynamics tasks also carry an empty list of joint axes.
    // Keep those tasks, cable-only drives and legacy JSON motors in their editor.
    auto prepare = [&](analysis::DynamicAnalysisOptions& options) {
        if (options.analysisType != "driven" || !options.useJointMotors ||
            !options.robotDynamics.value("motors").toArray().isEmpty() || !analysis::hasDriveAxes(model))
            return false;
        analysis::importLegacyJointDrives(model, options);
        return analysis::hasActiveDrives(model, options);
    };
    auto draft = task;
    if (!prepare(draft.dynamicOptions)) return editSettings(task);

    // Only one dialog is visible at a time so the dynamics page can still
    // pick cables in the main viewport. All changes stay in the local draft.
    try {
        int axis = 0;
        double time = 0.;
        for (;;) {
            DriveEditor editor(parent, model, draft, false, true);
            editor.restoreView(axis, time);
            for (;;) {
                const int result = editor.exec();
                if (result == QDialog::Rejected) return false;
                auto candidate = draft;
                editor.save(candidate, model.selfWeightGroupId());
                if (result == DriveEditor::OpenDynamics) {
                    if (!editSettings(candidate)) continue;
                    // Return to the design unless the user switched analysis
                    // type or explicitly turned off joint drives in settings.
                    auto options = candidate.dynamicOptions;
                    if (prepare(options)) {
                        candidate.dynamicOptions = std::move(options);
                        draft = std::move(candidate);
                        axis = editor.selectedAxis();
                        time = editor.seconds();
                        break;
                    }
                }
                task = std::move(candidate);
                return true;
            }
        }
    } catch (const std::exception& e) {
        QMessageBox::warning(parent, label("关节驱动", "Joint drives"), QString::fromUtf8(e.what()));
        return false;
    }
}
} // namespace gt::ui
