#include "dialogs/JointDriveDialog.h"
#include "dialogs/ActuatorSchedules.h"
#include "dialogs/DriveSelectionDialog.h"
#include <memory>
#include <limits>
#include "dialogs/ContactSettingsDialog.h"

#include "analysis/AnalysisTaskTypes.h"
#include "analysis/IdealJointDrive.h"
#include "analysis/JointDriveTasks.h"
#include "ui/JointDrivePreview.h"
#include "dialogs/MotorLimitsDialog.h"
#include "ui/UiHelpers.h"
#include "ui/UiLanguage.h"

#include <QApplication>
#include <QCheckBox>
#include <QClipboard>
#include <QComboBox>
#include <QMap>
#include <QDialogButtonBox>
#include <QElapsedTimer>
#include <QGridLayout>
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
#include <QSpinBox>
#include "dialogs/SteppedDriveAdapter.h"
#include <QSplitter>
#include <QStyledItemDelegate>
#include <QTableWidget>
#include <QTimer>
#include <QToolTip>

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

Motor toIdeal(const Motor& source);

struct Axis {
    int id;
    QString type, title;
    QColor color;
    Motor drive;
    // Keep the independent commands for each control mode while the dialog is open.
    // Output limits and gains are properties of the axis, shared by the controllers.
    std::optional<Motor> motorDraft;
    QMap<QString, std::vector<Point>> schedules;
    // A tendon-driven finger may already have passive damping/stops. Keep
    // that physical law as the fallback when no command is selected.
    std::optional<Motor> passiveDamper;
    bool newStandby = false;
    bool startUnlimited = false;
    bool explicitZero = false;

    // Non-joint commands use the same table and plot. Their authoritative
    // two-column SI data, groups and legacy ramp representation live in the catalog.
    ActuatorSchedules* catalog = nullptr;
    int slot = -1;
    bool leader = true;
    bool auxiliary() const { return catalog != nullptr; }
    bool cable() const { return type == "cable"; }
    const ActuatorSchedule& curve() const { return catalog->curves[slot]; }
    void sync() {
        if (!catalog) return;
        const auto& c = curve();
        drive.enabled = c.enabled;
        const auto group = catalog->members(slot);
        leader = slot == group.front();
        title = c.title;
        if (group.size() > 1) title = label("索组 #%1 · %2 根", "Group #%1 · %2 cables").arg(c.id).arg(group.size());
        drive.points.clear();
        for (const auto& p : c.points) drive.points.push_back({p[0],0.,0.,p[1]});
    }
    bool commitAuxiliary(const std::vector<Point>& rows) {
        ActuatorPoints knots;
        for (const auto& p:rows) knots.push_back({p[0],p[3]});
        if (!validActuatorPoints(knots)) return false;
        catalog->setPoints(slot,knots);
        sync();
        return true;
    }
    QSet<int> cableIds() const {
        QSet<int> ids;
        if (cable()) for (int i:catalog->members(slot)) ids.insert(catalog->curves[i].id);
        return ids;
    }

    bool ideal() const { return drive.mode == "ideal"; }
    bool speedControl() const { return ideal() ? drive.idealVelocity : drive.mode == "velocity"; }
    bool fixedOrigin() const { return ideal() && !drive.idealVelocity; }
    QString control() const {
        return ideal() ? (drive.idealVelocity ? "velocity" : "position") : drive.mode;
    }
    // A zero-speed channel without feed-forward effort is a damper. It still
    // supplies friction/limits to the solver but has no imposed motion to plot.
    // Zero *position* targets remain visible because they constrain the axis.
    static bool zeroSpeed(const Motor& m) {
        return std::all_of(m.points.begin(), m.points.end(),
            [](const Point& p) { return p[2] == 0. && p[3] == 0.; });
    }
    bool dampingOnly() const { return drive.mode == "velocity" && zeroSpeed(drive); }
    bool activeCurve() const { return drive.enabled && leader; }
    bool solverEnabled() const { return activeCurve() || passiveDamper.has_value(); }
    void setCurveActive(bool checked) {
        if (checked && startUnlimited) {
            // Legacy files may contain a disabled default servo for every
            // axis. Its gains are an optional preset, not an active limit.
            motorDraft = drive;
            drive = toIdeal(drive);
            startUnlimited = false;
        }
        drive.enabled = checked;
        explicitZero = checked && speedControl() && zeroSpeed(drive);
    }
    void edited() {
        // Returning a formerly passive speed command to zero restores the
        // passive axis. An explicitly checked zero-speed curve still works.
        newStandby = false;
        if (!speedControl() || !zeroSpeed(drive)) explicitZero = false;
        drive.enabled = explicitZero || !(passiveDamper && speedControl() && zeroSpeed(drive));
    }
    QJsonObject definition() const {
        const auto spec = [](const Motor& motor) {
            return model::jointMotorsToJson({motor}).first().toObject();
        };
        const bool standby = !activeCurve() && passiveDamper.has_value();
        auto out = spec(standby ? *passiveDamper : drive);
        if (standby) {
            // Leave an untouched passive channel byte-for-byte equivalent.
            if (!newStandby)
                out["inactiveCurve"] = spec(drive);
        } else {
            if (passiveDamper) out["passiveMotor"] = spec(*passiveDamper);
            if (activeCurve() && dampingOnly()) out["showZeroSpeed"] = true;
        }
        out["jointId"] = id;
        return out;
    }
    bool linear() const { return drive.axis == "translation"; }
    int column() const { return speedControl() ? 2 : ideal() || drive.mode == "position" ? 1 : 3; }
    double scale() const { if (catalog) return curve().scale(); return linear() || column() == 3 ? 1. : 180. / std::acos(-1.); }
    QString positionUnit() const { return linear() ? "m" : "°"; }
    QString speedUnit() const { return linear() ? "m/s" : "°/s"; }
    QString effortUnit() const { return linear() ? "N" : "N·m"; }
    QString unit() const {
        if (catalog) return curve().unit();
        if (column() == 1) return positionUnit();
        if (column() == 2) return speedUnit();
        return drive.mode == "power" ? "W" : effortUnit();
    }
    QString positionName() const { return linear() ? label("位移", "Travel") : label("转角", "Angle"); }
    QString speedName() const { return linear() ? label("速度", "Speed") : label("角速度", "Speed"); }
    QString quantity() const {
        if (catalog) return curve().quantity();
        if (column() == 1) return positionName();
        if (column() == 2) return speedName();
        if (drive.mode == "power") return label("功率", "Power");
        return linear() ? label("推力", "Force") : label("力矩", "Torque");
    }
    QString mode() const {
        if (catalog) return cable() ? label("索驱动","Cable") : type=="support" ? label("支座位移","Support") : label("充气","Air");
        if (column() == 1) return label("位置", "Position");
        if (column() == 2) return label("速度", "Speed");
        return quantity();
    }
    double linearValue(double time, int k) const {
        const auto& rows = drive.points;
        auto it = std::upper_bound(rows.begin(), rows.end(), time,
                                   [](double t, const Point& p) { return t < p[0]; });
        if (it == rows.begin()) return rows.front()[k];
        if (it == rows.end()) return rows.back()[k];
        const auto& a = *(it - 1);
        return std::lerp(a[k], (*it)[k], (time - a[0]) / ((*it)[0] - a[0]));
    }
    double value(double time) const {
        return (fixedOrigin() ? analysis::idealPositionAt(drive, time) : linearValue(time, column())) * scale();
    }
    analysis::IdealJointState motion(double time) const {
        if (ideal()) return analysis::idealJointStateAt(drive, time);
        if (speedControl()) return analysis::integratedSpeedAt(drive.points, time);
        return analysis::idealJointStateAt(drive,time);
    }
    // Table order is time, primary target, companion quantity, feed-forward.
    // A negative column denotes a read-only derivative or integral.
    int field(int col) const {
        if (!col) return 0;
        if (col == 1) return column();
        if (col == 2) return -1;
        return 3;
    }
    double displayScale(int k) const { return k == 1 || k == 2 || (k == 3 && catalog) ? scale() : 1.; }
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
    if (source.mode == "ideal") return source;
    Motor ideal;
    ideal.axis = source.axis;
    ideal.mode = "ideal";
    ideal.enabled = source.enabled;
    ideal.points.clear();
    ideal.limit = 0.;
    if (source.mode == "velocity") {
        ideal.idealVelocity = true;
        for (const auto& row : source.points) ideal.points.push_back({row[0], 0., row[2], 0.});
        return ideal;
    }
    if (source.points.empty() || source.points.front()[0] > 0.)
        ideal.points.push_back({0., 0., 0., 0.});
    for (auto row : source.points)
        ideal.points.push_back({row[0], row[0] == 0. ? 0. : row[1], 0., 0.});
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
    int dragged = -1;
    double dragLow=0., dragHigh=0.;

    QRectF chart() const {
        const auto top = fontMetrics().height() + dp(13);
        return {double(dp(plotLeft)), double(top), double(std::max(1, width() - dp(plotLeft) - dp(plotRight))),
                double(std::max(1, height() - top - dp(10)))};
    }

    void seek(double x) {
        const auto box = chart();
        onSeek(std::clamp((x - box.left()) / box.width(), 0., 1.), index);
    }
    int hitKnot(QPointF pos) const {
        if (!axis.auxiliary() || !selected) return -1;
        const auto box=chart();
        double best=dp(6);
        int hit=-1;
        for (int i=0;i<int(axis.drive.points.size());++i) {
            const auto& p=axis.drive.points[i];
            if (p[0]>duration) break;
            const QPointF knot(box.left()+box.width()*p[0]/duration,
                               box.bottom()-box.height()*(p[3]*axis.scale()-low)/(high-low));
            const double d=QLineF(pos,knot).length();
            if (d<=best) {best=d;hit=i;}
        }
        return hit;
    }
    void editAt(QPointF pos,int row) {
        const auto box=chart();
        const double t=std::clamp((pos.x()-box.left())/box.width(),0.,1.)*duration;
        const auto y=(box.bottom()-pos.y())/box.height();
        const auto value=std::lerp(dragLow,dragHigh,y)/axis.scale();
        onEdit(index,row,t,value);
    }
    void mousePressEvent(QMouseEvent* e) override {
        if (e->button() != Qt::LeftButton) return;
        dragged=hitKnot(e->position());
        dragLow=low;
        dragHigh=high;
        if (dragged>=0)
            onSeek(axis.drive.points[dragged][0]/duration,index);
        else if (e->position().y() < chart().top() - dp(4))
            onSeek(time / duration, index);
        else
            seek(e->position().x());
    }
    void mouseMoveEvent(QMouseEvent* e) override {
        if (!(e->buttons() & Qt::LeftButton)) return;
        if (dragged>=0) editAt(e->position(),dragged);
        else seek(e->position().x());
    }
    void mouseReleaseEvent(QMouseEvent*) override {
        if (dragged<0) return;
        dragged=-1;
        sample(duration);
    }
    void mouseDoubleClickEvent(QMouseEvent* e) override {
        if (e->button()!=Qt::LeftButton || !axis.auxiliary() || !chart().contains(e->position()) || hitKnot(e->position())>=0) return;
        dragLow=low;
        dragHigh=high;
        editAt(e->position(),-1);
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
            const QString value = number(v, 6);
            p.drawText(bounds, Qt::AlignVCenter | Qt::AlignRight,
                       p.fontMetrics().horizontalAdvance(value)<bounds.width() ? value : number(v,3));
        };
        tick(high);
        tick(low);
        if (box.height() > dp(128)) {
            for (int k = 1; k < 4; ++k) {
                const double v = std::lerp(low, high, .25 * k);
                if (std::abs(y(v) - y(0.)) < dp(17)) continue;
                p.setPen(QPen(grid, 1));
                p.drawLine(QPointF(box.left(), y(v)), QPointF(box.right(), y(v)));
                p.setPen(muted);
                tick(v);
            }
        }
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
    std::function<void(int,int,double,double)> onEdit;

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
        for (const auto& point : axis.drive.points) {
            if (point[0] >= end) break;
            if (point[0] > 0.) add(point[0]);
        }
        add(end);
        if (high == low) { high = 1.; low = -1.; }
        if (dragged>=0) {low=dragLow;high=dragHigh;}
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
    std::function<void(int,int,double,double)> onEdit;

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
        rows->setSizeConstraint(QLayout::SetMinimumSize);
        empty = new QLabel(label("暂无激活的驱动", "No active drives"));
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
            if (!axes[i].activeCurve()) continue;
            while (slot < int(traces.size()) && traces[slot]->index < i) {
                delete traces[slot];
                traces.erase(traces.begin() + slot);
            }
            if (slot == int(traces.size()) || traces[slot]->index != i) {
                auto* trace = new TargetTrace(axes[i], i);
                trace->onSeek = onSeek;
                trace->onEdit = onEdit;
                rows->insertWidget(slot, trace, 1);
                traces.insert(traces.begin() + slot, trace);
                trace->show();
            }
            traces[slot++]->sample(end);
        }
        while (int(traces.size()) > slot) {
            delete traces.back();
            traces.pop_back();
        }
        empty->setVisible(traces.empty());
        // Keep the common time labels directly below the visible curves.
        // Many axes can still scroll within the available panel height.
        const int count = int(traces.size());
        setMaximumHeight(count ? count * dp(142) + (count - 1) * rows->spacing() : QWIDGETSIZE_MAX);
        rows->activate();
        widget()->resize(viewport()->width(), std::max(viewport()->height(), rows->minimumSize().height()));
        selected = -1;
    }
};


// Keep the time labels fixed when the list of plots scrolls.
class TimeScale final : public QWidget {
    TargetPlot* plot;
    QDoubleSpinBox* duration;
    int steps = 0;

    void paintEvent(QPaintEvent*) override {
        QPainter p(this);
        p.setPen(palette().color(QPalette::Window).lightness() < 128 ? QColor("#a0b0c4") : QColor("#556b82"));
        auto f = font();
        f.setPixelSize(dp(11));
        p.setFont(f);
        const double range = steps > 0 ? double(steps) : duration->value();
        const int span = plot->viewport()->width() - dp(plotLeft) - dp(plotRight);
        const int n = span > 4 * (p.fontMetrics().horizontalAdvance(number(range / 4., 4)) + dp(12))
            ? 4 : 2;
        p.drawText(QRect(0, 0, dp(plotLeft) - dp(7), height()), Qt::AlignCenter, steps > 0 ? label("步", "Step") : QString("t (s)"));
        for (int i = 0; i <= n; ++i) {
            const auto tick = number(range * i / n, 4);
            const int w = p.fontMetrics().horizontalAdvance(tick) + dp(3);
            const int x = std::min(width() - w, dp(plotLeft) + span * i / n - w / 2);
            p.drawText(QRect(x, 0, w, height()), Qt::AlignCenter, tick);
        }
    }
public:
    void setSteps(int count) { steps = count; update(); }
    TimeScale(TargetPlot* plots, QDoubleSpinBox* end) : plot(plots), duration(end) {
        setFixedHeight(dp(19));
    }
};

// Keep the complete editable value in the model even on a narrow display.
class PointDisplay final : public QStyledItemDelegate {
public:
    using QStyledItemDelegate::QStyledItemDelegate;
    void paint(QPainter* painter, const QStyleOptionViewItem& option, const QModelIndex& index) const override {
        QStyledItemDelegate::paint(painter,option,index);
        if ((option.state & QStyle::State_HasFocus) && (index.flags() & Qt::ItemIsEditable)) {
            painter->save();
            painter->setPen(QPen(QColor("#629ff4"),dp(1)));
            painter->setBrush(Qt::NoBrush);
            painter->drawRect(option.rect.adjusted(1,1,-1,-1));
            painter->restore();
        }
    }
    void initStyleOption(QStyleOptionViewItem* option, const QModelIndex& index) const override {
        QStyledItemDelegate::initStyleOption(option, index);
        const double value = index.data(Qt::DisplayRole).toDouble();
        const int available = option->rect.width() - dp(10);
        // Shortening a mantissa is preferable to hiding an exponent.
        for (int digits = 7; digits > 0; --digits) {
            option->text = number(value, digits).replace("e-0", "e-").replace("e+0", "e+");
            if (available <= 0 || option->fontMetrics.horizontalAdvance(option->text) <= available) break;
        }
    }
};

class DriveEditor final : public QDialog {
    std::vector<Axis> axes;
    QTableWidget *joints, *points;
    QLabel *caption, *count, *clock, *notice;
    QLineEdit* name;
    QDoubleSpinBox *duration, *step, *mu;
    QCheckBox *gravity, *ground, *autoSteps;
    ContactSettingsButton* contacts;
    QPushButton *apply, *motor, *add, *remove, *paste;
    QComboBox* controlMode;
    QCheckBox* limits;
    QWidget* gains;
    QLabel *kpLabel, *reading;
    QPushButton* editGroup;
    QDoubleSpinBox *kp, *kd;
    QSlider* timeline;
    QPushButton* play;
    QTimer playback;
    QElapsedTimer elapsed;
    int startTick = 0;
    JointDrivePreview* preview;
    TargetPlot* plot;
    TimeScale* timeScale;
    int current = -1;
    int unmatched = 0;
    QJsonArray definitions;
    bool adjusted = false;
    const model::GuiModel& source;
    std::unique_ptr<ActuatorSchedules> cables, chambers, supports;
    int jointCount = 0, chamberStart = 0, supportStart = 0;
    std::unique_ptr<DriveSelectionDialog> selector;
    QPushButton* removeDrive = nullptr;
    QWidget* targetPanel = nullptr;
    QLabel* noTargets = nullptr;
    bool unified() const { return bool(cables); }
    QCheckBox* dynamics = nullptr;
    QSpinBox* stepCount = nullptr;
    QLabel *stepLabel = nullptr, *countLabel = nullptr, *durationLabel = nullptr;
    bool statics() const { return dynamics && !dynamics->isChecked(); }
    QString timeHeading() const { return statics() ? label("步号","Step") : label("时间 (s)","Time (s)"); }
    double cellScale(const Axis& a, int k) const {
        return !k && statics() ? stepCount->value()/duration->value() : a.displayScale(k);
    }
    void showDuration() {
        // A prescribed speed still needs a physical duration to integrate the target position.
        const bool show = !statics() || std::any_of(axes.begin(), axes.begin()+jointCount,
            [](const auto& a) { return a.activeCurve() && a.speedControl(); });
        durationLabel->setVisible(show);
        duration->setVisible(show);
    }
    QLabel* solveInfo = nullptr;
    QHBoxLayout* transport = nullptr;


    void updateMode() {
        if (!dynamics) return;
        const bool dynamic = dynamics->isChecked();
        autoSteps->setVisible(dynamic);
        step->setVisible(dynamic);
        stepLabel->setVisible(dynamic);
        stepCount->setVisible(!dynamic);
        countLabel->setVisible(!dynamic);
        showDuration();
        timeScale->setSteps(dynamic ? 0 : stepCount->value());
        const int steps = !dynamic ? stepCount->value() : int(std::min(1.e8, std::round(1000. * duration->value() / step->value())));
        const QString method = dynamic ? label("动力积分", "Dynamics") : label("逐步静力平衡", "Static equilibrium");
        solveInfo->setText(label("%1 · %2 步", "%1 · %2 steps").arg(method).arg(std::max(steps,1)));
        solveInfo->setToolTip(dynamic
            ? label("使用质量、惯性与阻尼进行时间积分。", "Integrate with mass, inertia and damping.")
            : label("每步以上一步的平衡解为初值，忽略惯性、速度阻尼和冲击。",
                    "Solve equilibrium at each step using the last solution. Excludes inertia, damping and impact."));
        dynamics->setToolTip(solveInfo->toolTip());
        play->setChecked(false);
        setTimeRange();
        if (current>=0) table();
        frame();
    }

    void updateChannels() {
        const int n = int(std::count_if(axes.begin(), axes.end(), [](const Axis& a){return a.activeCurve();}));
        if (unified()) {
            removeDrive->setEnabled(current>=0);
            noTargets->setVisible(!n);
            joints->setVisible(n>0);
            targetPanel->setVisible(current>=0);
        }
        apply->setEnabled(n > 0);
        if (!n) play->setChecked(false);
        play->setEnabled(n > 0);
        timeline->setEnabled(n > 0);
    }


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
                        adjusted |= m.mode == "position" && needsOrigin(m);
                    }
                }
                a.drive = toIdeal(initial);
                for (auto entry : specs) {
                    auto obj = entry.toObject();
                    if (obj["jointId"].toInt() != joint.id || obj["axis"].toString() != key) continue;
                    a.drive = model::jointMotorsFromJson({obj}, joint.type).at(0);
                    if (a.drive.enabled && a.dampingOnly() && !obj.value("showZeroSpeed").toBool()) {
                        a.passiveDamper = a.motorDraft = a.drive;
                        const auto draft = obj.value("inactiveCurve");
                        a.newStandby = !draft.isObject();
                        if (a.newStandby) {
                            // The damper's (often arbitrary) single timestamp is
                            // not a command. Offer a full-duration blank curve.
                            a.drive = toIdeal(a.drive);
                            a.drive.points = {{0., 0., 0., 0.}, {std::max(1.e-9, task.dynamicOptions.totalTime), 0., 0., 0.}};
                        } else {
                            a.drive = model::jointMotorsFromJson({draft}, joint.type).at(0);
                        }
                        a.drive.enabled = false;
                    } else if (obj.value("passiveMotor").isObject()) {
                        const auto backup = model::jointMotorsFromJson({obj.value("passiveMotor")}, joint.type).at(0);
                        if (backup.axis == key && backup.mode == "velocity" && backup.enabled && Axis::zeroSpeed(backup))
                            a.passiveDamper = backup;
                    }
                    if (a.drive.axis != key) throw std::invalid_argument("Mismatched joint drive axis.");
                    ++restored;
                    break;
                }
                a.setCurveActive(a.drive.enabled);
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
        clock->setText(statics() ? label("第 %1 步", "Step %1").arg(timeline->value()) : number(t, 6) + " s");
        if (current >= 0 && axes[current].auxiliary()) {
            const auto& a=axes[current];
            const auto& c=a.curve();
            const auto issue=a.catalog->problem(a.slot);
            reading->setText(issue.isEmpty() ? QString("%1   %2 %3").arg(c.quantity(),number(c.value(t)*c.scale(),7),c.unit()) : issue);
            reading->setToolTip(issue.isEmpty()? c.description() : issue);
        }
        plot->setCursorTime(t, current);
        if (current >= 0) {
            const auto& axis = axes[current];
            if (axis.column() != 3) {
                const auto state = axis.motion(t);
                const auto position = number(state.position * axis.scale(), 6) + " " + axis.positionUnit();
                const auto speed = number(state.velocity * axis.scale(), 6) + " " + axis.speedUnit();
                const auto title = axis.drive.mode == "velocity" ? label("参考", "Ref.") : label("目标", "Target");
                reading->setText(QString("%1    %2  %3      %4  %5").arg(title, axis.positionName(), position, axis.speedName(), speed));
            }
            preview->setAccentColor(axis.color);
            preview->setFrame(definitions, t, axis.auxiliary() && axis.type!="support" ? -1 : axis.id, axis.type=="support" ? axis.curve().axis : axis.drive.axis);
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
            if (!a.auxiliary()) definitions.append(a.definition());
            const bool enabled = a.activeCurve();
            active += enabled;
            truncated |= enabled && a.drive.points.back()[0] > duration->value() + 1.e-10;
            if (unified()) {
                joints->setRowHidden(i,!enabled);
                if (!enabled) continue;
                auto* item = joints->item(i,0);
                item->setText(a.title);
                QString detail=a.title;
                if (a.auxiliary()) {
                    detail+="\n"+a.curve().description();
                    if (a.cable() && a.catalog->members(a.slot).size()>1)
                        for (int slot:a.catalog->members(a.slot)) detail+="\n"+a.catalog->curves[slot].title;
                }
                item->setToolTip(detail);
                joints->item(i,1)->setText(a.auxiliary() ? a.mode() : label("关节 · ","Joint · ")+a.mode());
                continue;
            }
            joints->item(i, 0)->setCheckState(enabled ? Qt::Checked : Qt::Unchecked);
            const bool damper = !enabled && a.passiveDamper.has_value();
            auto* mode = joints->item(i, 1);
            mode->setText(damper ? label("阻尼", "Damper") : enabled ? a.mode() : label("被动", "Passive"));
            mode->setToolTip(damper
                ? label("未激活时保留原有被动阻尼和限位。激活后按下方设置控制。",
                        "The saved passive damper and stops remain until a command is activated.")
                : QString());
            mode->setForeground(enabled ? QBrush() : QBrush(QColor("#8997a7")));
        }
        count->setText(unified() ? QString::number(active) : QString("%1 / %2").arg(active).arg(axes.size()));
        updateChannels();
        showDuration();
        notice->setText(!unified() && axes.empty() ? label("无可驱动关节", "No compatible joints")
            : truncated ? label("时程超出时长", "Targets exceed duration")
            : adjusted ? label("已补正零点", "Origin adjusted") : QString());
        notice->setToolTip(axes.empty() ? QString()
            : truncated ? label("分析结束后还有目标点。", "Some targets extend past the analysis duration.")
            : label("已按理想位置控制要求补正零点。",
                    "Ideal position targets start at zero."));
        notice->setVisible(!notice->text().isEmpty());
        plot->rebuild(duration->value());
        timeScale->setVisible(active > 0);
        timeScale->update();
        frame();
    }
    void updateDerived() {
        const auto& a = axes[current];
        if (a.column() == 3 || a.field(2) >= 0) return;
        const QSignalBlocker block(points);
        double distance = 0.;
        for (int i = 0; i < points->rowCount(); ++i) {
            const auto& p = a.drive.points[i];
            if (a.speedControl()) {
                if (!i) distance = p[0] * p[2];
                else {
                    const auto& last = a.drive.points[i-1];
                    distance += (p[0] - last[0]) * (.5 * p[2] + .5 * last[2]);
                }
            }
            else if (i+1 < points->rowCount()) {
                const auto& next = a.drive.points[i+1];
                distance = (next[1]-p[1])/(next[0]-p[0]);
            } else distance = 0.;
            auto* item = points->item(i, 2);
            item->setText(number(distance * a.scale(), 15));
            item->setToolTip(item->text());
        }
    }
    void table(int selected = -1) {
        const QSignalBlocker blocked(points), modeBlock(controlMode), limitsBlock(limits);
        const QSignalBlocker pBlock(kp), dBlock(kd);
        points->setRowCount(0);
        for (auto* b : {motor, add, remove, paste}) b->setEnabled(current >= 0);
        controlMode->setEnabled(current >= 0);
        limits->setEnabled(current >= 0);
        controlMode->clear();
        gains->hide();
        reading->hide();
        if (unified()) targetPanel->setVisible(current>=0);
        preview->setCableSelection({},{});
        preview->setHighlightedMembranes({});
        if (current < 0) return;
        const auto& a = axes[current];
        editGroup->setVisible(a.cable());
        controlMode->setVisible(!a.auxiliary());
        motor->setVisible(!a.auxiliary() && !a.ideal());
        limits->setVisible(!a.auxiliary());
        caption->setText(a.title);
        caption->setToolTip(caption->text());
        if (a.auxiliary()) {
            preview->setCableSelection({},a.cableIds());
            if (a.type=="inflation") {
                const auto& membranes=a.curve().membranes;
                preview->setHighlightedMembranes(QSet<int>(membranes.begin(),membranes.end()));
            }
            reading->show();
            reading->setToolTip(a.curve().description());
            points->horizontalHeader()->setToolTip(a.curve().description());
            points->setColumnCount(2);
            points->setHorizontalHeaderLabels({timeHeading(),a.quantity()+" ("+a.unit()+")"});
            fillRows(a,selected);
            return;
        }
        const bool motion = a.column() != 3, limited = !a.ideal();
        controlMode->addItem(label("位置控制", "Position"), "position");
        controlMode->addItem(label("速度控制", "Speed"), "velocity");
        if (limited) {
            controlMode->addItem(a.linear() ? label("推力控制", "Force") : label("力矩控制", "Torque"), "effort");
            controlMode->addItem(label("功率控制", "Power"), "power");
        }
        controlMode->setCurrentIndex(controlMode->findData(a.control()));
        limits->setChecked(limited);
        limits->setEnabled(motion);
        limits->setToolTip(motion
            ? label("关闭时按给定位置或速度运动。开启后由电机跟踪目标，实际运动取决于载荷和输出限制。",
                    "Off prescribes the motion. With limits on, the motor tracks the target subject to loading and available output.")
            : label("力和功率指令需要电机。切换到位置或速度控制后可关闭限制。",
                    "Force and power commands require a motor. Select position or speed to disable limits."));
        motor->setEnabled(limited);
        if (motion && limited) {
            kp->setVisible(!a.speedControl());
            kpLabel->setVisible(!a.speedControl());
            kp->setValue(a.drive.kp);
            kd->setMinimum(a.speedControl() ? 1.e-12 : 0.);
            kd->setValue(a.drive.kd);
            kp->setToolTip(a.linear() ? "Kp (N/m)" : "Kp (N·m/rad)");
            kd->setToolTip(a.linear() ? "Kd (N·s/m)" : "Kd (N·m·s/rad)");
            gains->show();
        }
        reading->setVisible(motion);
        reading->setToolTip({});
        points->horizontalHeader()->setToolTip({});
        QStringList labels{timeHeading(), a.quantity() + " (" + a.unit() + ")"};
        if (motion) {
            labels.append(a.speedControl() ? a.positionName() + " (" + a.positionUnit() + ")"
                                           : a.speedName() + " (" + a.speedUnit() + ")");
            if (limited) labels.append(label("前馈", "FF") + " (" + a.effortUnit() + ")");
        }
        points->setColumnCount(labels.size());
        points->setHorizontalHeaderLabels(labels);
        fillRows(a,selected);
    }
    void fillRows(const Axis& a,int selected) {
        const int n = int(a.drive.points.size());
        points->setRowCount(n);
        for (int i = 0; i < n; ++i) {
            const auto& row = a.drive.points[i];
            for (int j = 0; j < points->columnCount(); ++j) {
                const auto k = a.field(j);
                auto* item = new QTableWidgetItem(k < 0 ? QString() : number(row[k] * cellScale(a,k), 15));
                item->setTextAlignment(Qt::AlignCenter);
                item->setToolTip(item->text());
                if (k < 0 || (!i && a.fixedOrigin())) {
                    item->setFlags(item->flags() & ~Qt::ItemIsEditable);
                    if (k >= 0) item->setToolTip(label("初始构型为零点", "The initial pose is the fixed origin."));
                    item->setForeground(QColor("#91a2b4"));
                }
                points->setItem(i, j, item);
            }
        }
        updateDerived();
        if (selected >= 0) points->setCurrentCell(std::min(selected, n - 1), 1);
    }
    void select(int row) {
        if (row < 0 || row >= int(axes.size())) return;
        joints->setCurrentCell(row, 0);
        joints->scrollToItem(joints->item(row, 0));
    }
    void invalid() {
        QMessageBox::warning(this, windowTitle(),
            label("请填写有限数值，时间从非负值开始并严格递增。理想位置控制第一行必须是 0 秒、目标值 0。",
                  "Enter finite values at strictly increasing nonnegative times. Ideal position targets must start at 0 s with target 0."));
    }
    bool replace(std::vector<Point> rows, int focus = -1) {
        auto& a = axes[current];
        if (a.auxiliary()) {
            if (!a.commitAuxiliary(rows)) { table(); invalid(); return false; }
            table(focus);
            refresh();
            return true;
        }
        auto test = a.drive;
        test.points = std::move(rows);
        if (!model::validateJointMotors(a.type, {test})) {
            table();
            invalid();
            return false;
        }
        a.drive = std::move(test);
        if (!unified()) a.edited();
        table(focus);
        refresh();
        return true;
    }
    void editCell(int row, int col) {
        if (current < 0) return;
        auto& a = axes[current];
        const int k = a.field(col);
        if (k < 0) return;
        bool ok = false;
        const auto value = points->item(row, col)->text().trimmed().toDouble(&ok) / cellScale(a,k);
        auto& rows = a.drive.points;
        if (!ok || !std::isfinite(value) || (a.fixedOrigin() && row == 0 && value != 0.)
                || (!col && (value < 0. || (row && value <= rows[row-1][0])
                    || (row + 1 < int(rows.size()) && value >= rows[row+1][0])))) {
            const QSignalBlocker blocked(points);
            points->item(row, col)->setText(number(rows[row][k] * cellScale(a,k), 14));
            invalid();
            return;
        }
        if (a.auxiliary()) {
            auto candidate=rows;
            candidate[row][k]=value;
            if (!a.commitAuxiliary(candidate)) {table();invalid();return;}
        } else rows[row][k] = value;
        {
            const QSignalBlocker blocked(points);
            points->item(row, col)->setToolTip(points->item(row, col)->text());
        }
        if (!a.auxiliary() && !unified()) a.edited();
        updateDerived();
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
            if (cells.size() < 2 || cells.size() > points->columnCount()) {
                QMessageBox::warning(this, windowTitle(),
                    label("请按表头顺序粘贴时间和目标，可附加后续列。", "Paste time and target, optionally followed by the other displayed columns."));
                return;
            }
            bool ok = false;
            const double t = cells[0].toDouble(&ok) / cellScale(a,0);
            if (!ok || !std::isfinite(t)) return invalid();
            // A two-column paste does not erase existing feed-forward data.
            Point row{t, 0., 0., 0.};
            const auto& old = a.drive.points;
            auto it = std::lower_bound(old.begin(), old.end(), t,
                                       [](const auto& p, double time) { return p[0] < time; });
            if (it != old.end() && (*it)[0] == t) row = *it;
            for (int j = 1; j < cells.size(); ++j) {
                const int k = a.field(j);
                if (k < 0) continue; // Derived values are always recomputed.
                const double value = cells[j].toDouble(&ok) / cellScale(a,k);
                if (!ok || !std::isfinite(value)) return invalid();
                row[k] = value;
            }
            rows.push_back(row);
        }
        if (rows.empty()) return invalid();
        replace(std::move(rows), 0);
    }
    void insertRow() {
        if (current < 0) return;
        auto rows = axes[current].drive.points;
        int index = points->currentRow() + 1;
        if (index == 0) index = int(rows.size());
        // The default two points already span the full duration. Insert in
        // the final interval instead of silently appending outside the task.
        if (unified() && index==int(rows.size()) && index>1 && rows.back()[0]>=duration->value())
            --index;
        auto added = rows[index - 1];
        if (index < int(rows.size())) {
            double fraction=.5;
            if (statics()) {
                const double scale=stepCount->value()/duration->value();
                const auto t=std::round(std::lerp(added[0],rows[index][0],.5)*scale)/scale;
                if (t<=added[0]+1.e-10 || t>=rows[index][0]-1.e-10) {
                    QToolTip::showText(add->mapToGlobal(QPoint(0,add->height())),
                        label("这两点之间没有空步，请选择其他区间或增加驱动步数。",
                              "No unused step here. Select a wider interval or increase the drive steps."),add);
                    return;
                }
                fraction=(t-added[0])/(rows[index][0]-added[0]);
            }
            for (int j = 0; j < 4; ++j)
                added[j] = std::lerp(added[j], rows[index][j], fraction);
        } else {
            added[0] = added[0] < duration->value() ? duration->value() : added[0] + .1;
        }
        rows.insert(rows.begin() + index, added);
        replace(std::move(rows), index);
    }
    void deleteRows() {
        if (current < 0) return;
        auto& a = axes[current];
        auto rows = a.drive.points;
        const int selected = points->currentRow();
        for (int i = int(rows.size()) - 1; i >= 0; --i)
            if (points->item(i, 0)->isSelected() && rows.size() > 1 && !(i == 0 && a.fixedOrigin()))
                rows.erase(rows.begin() + i);
        if (rows.size() != a.drive.points.size()) replace(std::move(rows), selected);
    }
    void focusTarget(int preferred=-1) {
        if (current<0 || !points->rowCount()) return;
        // A newly added command normally has an origin and one editable
        // endpoint. Select its value without moving the preview clock.
        const QSignalBlocker block(points);
        const int last=points->rowCount()-1;
        const int first=axes[current].fixedOrigin() && last>0 ? 1 : 0;
        const int row=preferred<0 ? (last==1 ? 1 : first) : std::clamp(preferred,first,last);
        points->setCurrentCell(row,1);
        points->setFocus(Qt::OtherFocusReason);
    }
    void applyControl(Motor updated) {
        auto& a = axes[current];
        const bool active = a.activeCurve();
        a.drive = std::move(updated);
        a.setCurveActive(active);
        a.newStandby = false;
        play->setChecked(false);
        table();
        refresh();
    }
    void changeControl(int index) {
        if (current < 0 || index < 0) return;
        auto& a = axes[current];
        const auto next = controlMode->itemData(index).toString();
        if (next == a.control()) return;
        a.schedules.insert(a.control(), a.drive.points);
        auto updated = a.drive;
        updated.mode = next;
        updated.idealVelocity = false;
        if (a.schedules.contains(next)) {
            updated.points = a.schedules.value(next);
        } else {
            // Keep the time grid. Never reinterpret an angle as a speed,
            // or a torque as a power command.
            for (auto& row : updated.points) {
                const double speed = next == "velocity" && a.drive.mode == "position" ? row[2] : 0.;
                row = {row[0], 0., speed, 0.};
            }
            if (updated.points.front()[0] > 0.)
                updated.points.insert(updated.points.begin(), {0., 0., 0., 0.});
            if (updated.points.size() == 1)
                updated.points.push_back({duration->value(), 0., 0., 0.});
        }
        if (a.ideal()) {
            // A cached finite-controller schedule can contain auxiliary
            // commands or a nonzero position at the first sample.
            updated = toIdeal(updated);
        } else {
            if (next == "position" && updated.kp <= 0.) updated.kp = a.linear() ? 400. : 40.;
            if (next == "velocity" && updated.kd <= 0.) updated.kd = a.linear() ? 20. : 3.;
        }
        const int previous=points->currentRow();
        applyControl(std::move(updated));
        if (unified()) focusTarget(previous);
    }
    void setLimited(bool enabled) {
        if (current < 0) return;
        auto& a = axes[current];
        const bool currentlyLimited = !a.ideal();
        if (enabled == currentlyLimited) return;
        if (!enabled) {
            if (a.drive.mode == "position" && needsOrigin(a.drive)) {
                const bool append = a.drive.points.front()[0] > 0.;
                if (QMessageBox::question(this, windowTitle(), append
                        ? label("理想位置控制必须从零开始。是否在现有目标前插入 (0 s, 0)？",
                                "Ideal motion starts at zero. Insert (0 s, 0) before the current targets?")
                        : label("理想位置控制必须从零开始。是否将 0 秒的目标改为零？",
                                "Ideal motion starts at zero. Set the first target at 0 s to zero?"),
                        QMessageBox::Yes | QMessageBox::Cancel, QMessageBox::Cancel) != QMessageBox::Yes) {
                    const QSignalBlocker block(limits);
                    limits->setChecked(true);
                    return;
                }
            }
            a.motorDraft = a.drive;
            applyControl(toIdeal(a.drive));
            return;
        }
        auto motor = a.motorDraft.value_or(Motor{});
        motor.axis = a.drive.axis;
        if (!a.motorDraft && a.linear()) {
            motor.kp = 400.;
            motor.kd = 20.;
            motor.limit = 100.;
        }
        if (motor.limit <= 0.) motor.limit = a.linear() ? 100. : 12.;
        if (!a.speedControl() && motor.kp <= 0.) motor.kp = a.linear() ? 400. : 40.;
        if (a.speedControl() && motor.kd <= 0.) motor.kd = a.linear() ? 20. : 3.;
        auto rows = a.drive.points;
        if (motor.mode == a.control()) {
            // Preserve auxiliary servo targets at matching times without
            // replacing any edits to the primary command.
            for (auto& p : rows) {
                auto it = std::lower_bound(motor.points.begin(), motor.points.end(), p[0],
                                           [](const auto& v, double t) { return v[0] < t; });
                if (it != motor.points.end() && (*it)[0] == p[0]) {
                    const int other = a.speedControl() ? 1 : 2;
                    p[other] = (*it)[other];
                    p[3] = (*it)[3];
                }
            }
        }
        motor.mode = a.control();
        motor.idealVelocity = false;
        motor.points = std::move(rows);
        applyControl(std::move(motor));
    }
    void editMotor() {
        play->setChecked(false);
        auto& a = axes[current];
        if (editMotorLimits(this, a.type, a.title, a.drive)) refresh();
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
    // A single visible row represents a joint axis, an entire cable group,
    // or a chamber. Hidden catalog rows keep stable model IDs across selection.
    void focusDrive(int requested) {
        const auto available=[this](int i) {
            return i>=0 && i<int(axes.size()) && (!unified() || axes[i].activeCurve());
        };
        if (!available(requested)) {
            requested=-1;
            for (int i=0;i<int(axes.size());++i) if (available(i)) {requested=i;break;}
        }
        current=requested;
        {
            const QSignalBlocker block(joints);
            joints->clearSelection();
            joints->setCurrentCell(current, current<0 ? -1 : 0);
            if (current>=0) joints->selectRow(current);
        }
        table();
        updateChannels();
        if (current>=0) joints->scrollToItem(joints->item(current,0));
        frame();
    }
    void syncCatalogs(int focus) {
        for (int i=jointCount;i<int(axes.size());++i) axes[i].sync();
        current=-1;
        refresh();
        focusDrive(focus);
    }
    void removeSelected() {
        if (current<0) return;
        play->setChecked(false);
        auto& a=axes[current];
        if (!a.auxiliary()) a.setCurveActive(false);
        else {
            for (int j:a.catalog->members(a.slot)) a.catalog->curves[j].enabled=false;
        }
        int next=-1;
        for (int i=current+1;i<int(axes.size());++i) if (axes[i].activeCurve()) {next=i;break;}
        if (next<0) for (int i=current-1;i>=0;--i) if (axes[i].activeCurve()) {next=i;break;}
        syncCatalogs(next);
    }
    void chooseDrives(int initial=-1, DriveSelectionDialog::Page first=DriveSelectionDialog::Joint) {
        using Picker=DriveSelectionDialog;
        play->setChecked(false);
        if (!selector) {
            int index=-1;
            if (initial>=0) {
                const auto& a=axes[initial];
                first=!a.auxiliary() ? Picker::Joint : a.cable() ? Picker::Cable : a.type=="support" ? Picker::Support : Picker::Chamber;
                index=a.auxiliary()? a.slot : initial;
            }
            std::vector<JointChoice> choices;
            for (int i=0;i<jointCount;++i) {
                const auto& a=axes[i];
                choices.push_back({a.id,a.drive.axis,a.title,a.activeCurve()});
            }
            std::vector<JointChoice> fixed;
            for (const auto& c:supports->curves) fixed.push_back({c.id,c.axis,c.title,c.enabled});
            selector=std::make_unique<Picker>(this,source,definitions,seconds(),choices,*cables,*chambers,first,index,fixed);
        }
        const int result=selector->exec();
        if (result==Picker::MainViewport) {
            done(OpenViewport);
            return;
        }
        if (result==QDialog::Accepted) {
            int added=-1;
            for (int i=0;i<jointCount;++i) {
                const bool on=selector->checked(Picker::Joint,i);
                auto& a=axes[i];
                const bool activating=on && !a.activeCurve();
                a.setCurveActive(on);
                if (activating) {
                    added=i;
                    if (a.ideal() && a.drive.points.size()==1 && a.drive.points.front()[0]==0.)
                        a.drive.points.push_back({duration->value(),0.,0.,0.});
                }
            }
            const auto groups=selector->cableGroups();
            cables->setGroups(groups);
            for (auto& c:cables->curves) c.enabled=false;
            for (const auto& group:groups) {
                if (!axes[jointCount+group.front()].activeCurve()) added=jointCount+group.front();
                for (const int i:group) cables->curves[i].enabled=true;
            }
            for (int i=0;i<int(chambers->curves.size());++i) {
                auto& c=chambers->curves[i];
                const bool on=selector->checked(Picker::Chamber,i);
                if (on && !c.enabled) added=chamberStart+i;
                c.enabled=on;
            }
            for (int i=0;i<int(supports->curves.size());++i) {
                auto& c=supports->curves[i];
                const bool on=selector->checked(Picker::Support,i);
                if (on && !c.enabled) {
                    added=supportStart+i;
                    if (c.untouched && statics() && stepCount->value()>1) c.points.front()[0]=duration->value()/stepCount->value();
                }
                c.enabled=on;
            }
            int preferred=selector->selected();
            if (preferred>=0) preferred+=selector->page()==Picker::Joint ? 0 :
                                           selector->page()==Picker::Cable ? jointCount : selector->page()==Picker::Support ? supportStart : chamberStart;
            int focus=added>=0 ? added : current;
            if (preferred>=0 && preferred<int(axes.size()) && (axes[preferred].auxiliary() ? axes[preferred].curve().enabled : axes[preferred].activeCurve()))
                focus=preferred;
            syncCatalogs(focus);
            focusTarget();
        } else if (current>=0) {
            joints->setFocus(Qt::OtherFocusReason);
        }
        selector.reset();
    }
    void setupList(QSplitter* split) {
        auto* section = new QWidget(split);
        auto* layout = new QVBoxLayout(section);
        layout->setContentsMargins(0,0,0,0);
        auto* row = new QHBoxLayout;
        row->addWidget(heading(unified() ? label("已激活","Active drives") : label("激活曲线", "Active curves")));
        count = new QLabel;
        row->addWidget(count);
        row->addStretch();
        if (unified()) {
            removeDrive=button("driveRemove",label("移除驱动","Remove drive"));
            row->addWidget(removeDrive);
            connect(removeDrive,&QPushButton::clicked,this,&DriveEditor::removeSelected);
        } else {
            for (bool enable:{true,false}) {
                auto* b=button(enable ? "jointAll" : "jointNone",enable ? label("全选","All") : label("全不选","None"));
                b->setFlat(true);
                row->addWidget(b);
                connect(b,&QPushButton::clicked,this,[this,enable]{
                    for (auto& a:axes) a.setCurveActive(enable);
                    refresh();
                });
            }
        }
        if (unified()) {
            using Picker=DriveSelectionDialog;
            auto* add=new QGridLayout;
            add->setSpacing(dp(5));
            auto action=[&](int cell, Picker::Page kind, const char* name, bool available, QString reason) {
                auto* b=button(name,Picker::pageTitle(kind));
                b->setEnabled(available);
                if (!available) b->setToolTip(reason);
                else if (kind==Picker::Support)
                    b->setToolTip(label("给支座已约束的 X、Y、Z 平移方向指定相对位移（mm）。",
                                        "Prescribe relative displacement (mm) along restrained X, Y or Z axes."));
                add->addWidget(b,cell/2,cell%2);
                connect(b,&QPushButton::clicked,this,[this,kind]{chooseDrives(-1,kind);});
            };
            action(0,Picker::Cable,"addCableDrive",std::any_of(cables->curves.begin(),cables->curves.end(),
                   [](const auto& c){return c.issue.isEmpty();}),label("模型中没有可驱动的索","No eligible cables"));
            action(1,Picker::Joint,"addJointDrive",jointCount>0,label("模型中没有可驱动的关节","No eligible joints"));
            action(2,Picker::Chamber,"addAirDrive",!chambers->curves.empty(),label("模型中没有气室","No chambers"));
            action(3,Picker::Support,"addSupportDrive",!supports->curves.empty(),label("需要至少约束一个平移方向的支座","A support needs at least one restrained translation"));
            layout->addLayout(add);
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
            title->setData(Qt::UserRole + 1, a.auxiliary() ? a.type : a.drive.axis);
            if (!unified()) title->setCheckState(a.activeCurve() ? Qt::Checked : Qt::Unchecked);
            joints->setItem(i, 0, title);
            auto* mode = new QTableWidgetItem;
            mode->setTextAlignment(Qt::AlignCenter);
            joints->setItem(i, 1, mode);
        }
        layout->addWidget(joints, 1);
        if (unified()) {
            noTargets=new QLabel(label("点击上方按钮添加驱动","Choose a drive above to get started"));
            noTargets->setAlignment(Qt::AlignCenter);
            layout->addWidget(noTargets,1);
            connect(joints,&QTableWidget::cellDoubleClicked,this,[this](int row){
                if (axes[row].cable()) chooseDrives(row);
            });
        }
        connect(joints, &QTableWidget::currentCellChanged, this, [this](int row) {
            if (current == row || row < 0 || (unified() && !axes[row].activeCurve())) return;
            current = row;
            table();
            frame();
        });
        if (!unified()) connect(joints, &QTableWidget::cellChanged, this, [this](int i, int j) {
            if (j != 0) return;
            axes[i].setCurveActive(joints->item(i, 0)->checkState() == Qt::Checked);
            select(i);
            refresh();
        });
    }
    void setupTargets(QSplitter* split) {
        auto* section = new QWidget(split);
        targetPanel = section;
        auto* layout = new QVBoxLayout(section);
        layout->setContentsMargins(0,0,0,0);
        caption = heading(label("目标时程", "Target schedule"));
        caption->setTextFormat(Qt::PlainText);
        caption->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Preferred);
        layout->setSpacing(dp(5));
        auto* titleRow = new QHBoxLayout;
        titleRow->addWidget(caption, 1);
        controlMode = new QComboBox;
        controlMode->setObjectName("jointControlMode");
        controlMode->setAccessibleName(label("控制方式", "Control mode"));
        controlMode->setMinimumWidth(dp(105));
        controlMode->setSizeAdjustPolicy(QComboBox::AdjustToContents);
        titleRow->addWidget(controlMode);
        layout->addLayout(titleRow);
        reading = new QLabel;
        reading->setObjectName("jointTargetReadout");
        reading->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Preferred);
        layout->addWidget(reading);
        points = new QTableWidget(0, 3);
        points->setObjectName("jointPoints");
        points->setAlternatingRowColors(true);
        points->setItemDelegate(new PointDisplay(points));
        points->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
        points->verticalHeader()->hide();
        points->setShowGrid(false);
        points->verticalHeader()->setDefaultSectionSize(dp(30));
        points->setSelectionBehavior(QAbstractItemView::SelectRows);
        auto triggers=QAbstractItemView::EditKeyPressed | QAbstractItemView::AnyKeyPressed;
        if (!unified()) triggers |= QAbstractItemView::DoubleClicked | QAbstractItemView::SelectedClicked;
        points->setEditTriggers(triggers);
        points->horizontalHeader()->setMinimumSectionSize(dp(60));
        points->setMinimumHeight(dp(92));
        layout->addWidget(points, 1);
        auto* actions = new QHBoxLayout;
        add = button("jointAdd", label("添加点", "Add point"));
        remove = button("jointDelete", label("删除点", "Delete point"));
        paste = button("jointPaste", label("粘贴", "Paste"));
        add->setToolTip(label("在所选点与相邻点之间插入新点", "Insert a point next to the selected point"));
        paste->setToolTip(label("按表头顺序粘贴时间和目标，支持空格、逗号或制表符。只读列自动计算。",
                                "Paste time and target in column order. Read-only columns are recalculated."));
        for (auto* b : {add, remove, paste}) actions->addWidget(b);
        layout->addLayout(actions);
        gains = new QWidget;
        auto* tuning = new QHBoxLayout(gains);
        tuning->setContentsMargins(0, 0, 0, 0);
        kpLabel = new QLabel("Kp");
        kp = spin("jointKp", 1.e-12, 1.e14, 12, 40.);
        kd = spin("jointKd", 0., 1.e14, 12, 3.);
        for (auto* gain : {kp, kd}) {
            gain->setKeyboardTracking(false);
            gain->setMinimumWidth(dp(60));
            gain->setMaximumWidth(QWIDGETSIZE_MAX);
            gain->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Fixed);
        }
        tuning->addWidget(kpLabel);
        tuning->addWidget(kp, 1);
        tuning->addWidget(new QLabel("Kd"));
        tuning->addWidget(kd, 1);
        layout->addWidget(gains);
        auto* modes = new QHBoxLayout;
        editGroup=button("editCableGroup",label("编辑索组…","Edit cable group…"));
        editGroup->hide();
        connect(editGroup,&QPushButton::clicked,this,[this]{if(current>=0) chooseDrives(current);});
        titleRow->addWidget(editGroup);
        limits = new QCheckBox(label("启用电机限制", "Enable motor limits"));
        limits->setObjectName("jointMotorEnabled");
        motor = button("jointMotor", label("限制设置…", "Set limits…"));
        motor->setToolTip(label("设置本轴的输出、功率、速度和行程限制。", "Set effort, power, speed and travel limits for this axis."));
        modes->addWidget(limits);
        modes->addStretch();
        modes->addWidget(motor);
        layout->addLayout(modes);
        auto* shortcut = new QShortcut(QKeySequence::Paste, points);
        shortcut->setContext(Qt::WidgetShortcut);
        connect(shortcut, &QShortcut::activated, paste, &QPushButton::click);
        connect(add, &QPushButton::clicked, this, &DriveEditor::insertRow);
        connect(remove, &QPushButton::clicked, this, &DriveEditor::deleteRows);
        connect(paste, &QPushButton::clicked, this, &DriveEditor::pasteRows);
        connect(controlMode, &QComboBox::currentIndexChanged, this, &DriveEditor::changeControl);
        connect(limits, &QCheckBox::toggled, this, &DriveEditor::setLimited);
        connect(kp, &QDoubleSpinBox::valueChanged, this, [this](double v) {
            if (current >= 0 && axes[current].drive.mode == "position") {
                axes[current].drive.kp = v;
                refresh();
            }
        });
        connect(kd, &QDoubleSpinBox::valueChanged, this, [this](double v) {
            if (current >= 0 && !axes[current].ideal()) {
                axes[current].drive.kd = v;
                refresh();
            }
        });
        connect(motor, &QPushButton::clicked, this, &DriveEditor::editMotor);
        if (unified()) connect(points, &QTableWidget::cellClicked, this, [this](int row,int col) {
            if (QApplication::keyboardModifiers()!=Qt::NoModifier) return;
            auto* item=points->item(row,col);
            if (item && (item->flags() & Qt::ItemIsEditable)) points->editItem(item);
        });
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
        const int ticks = statics() ? stepCount->value() : qRound(std::clamp(duration->value() * 1.e6, 1.e5, 1.e8));
        timeline->setRange(0, ticks);
        timeline->setSingleStep(statics() ? 1 : std::max(1,ticks/1000));
        timeline->setPageStep(std::max(1, ticks / (statics() ? 10 : 100)));
        timeline->setValue(qRound(fraction * ticks));
    }
    void setupPreview(QSplitter* split, const model::GuiModel& model) {
        auto* section = new QWidget(split);
        auto* layout = new QVBoxLayout(section);
        layout->setContentsMargins(0,0,0,0);
        preview = new JointDrivePreview(model);
        preview->setObjectName("jointPreview");
        preview->setToolTip(label("左键旋转，右键平移，滚轮缩放，双击复位。", "Drag to orbit, right-drag to pan, scroll to zoom, double-click to reset."));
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
        if (unified()) transport = controls;
        else layout->addLayout(controls);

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
        layout->addStretch();
        connect(plot->verticalScrollBar(), &QScrollBar::rangeChanged, timeScale, [this] { timeScale->update(); });
        plot->onEdit = [this](int index,int row,double t,double v) {
            play->setChecked(false);
            select(index);
            auto rows=axes[index].drive.points;
            if (statics()) {
                t = duration->value() * std::round(t*stepCount->value()/duration->value()) / stepCount->value();
                if (row>=0 && ((row && t<=rows[row-1][0]) || (row+1<int(rows.size()) && t>=rows[row+1][0]))) return;
            }
            if (row<0) {
                auto it=std::lower_bound(rows.begin(),rows.end(),t,[](const Point& p,double x){return p[0]<x;});
                row=int(it-rows.begin());
                if (it==rows.end() || (*it)[0]!=t) rows.insert(it,{t,0.,0.,v});
            }
            const double first = row ? std::nextafter(rows[row-1][0],std::numeric_limits<double>::infinity()) : 0.;
            const double last = row+1<int(rows.size()) ? std::nextafter(rows[row+1][0],0.) : duration->value();
            if (first>last) return;
            t=std::clamp(t,first,last);
            rows[row]={t,0.,0.,v};
            if (replace(std::move(rows),row))
                timeline->setValue(qRound(t/duration->value()*timeline->maximum()));
        };
        plot->onSeek = [this](double fraction, int index) {
            play->setChecked(false);
            select(index);
            timeline->setValue(qRound(fraction * timeline->maximum()));
        };
    }
public:
    static constexpr int OpenDynamics = 2;
    static constexpr int OpenViewport = 4;
    int execute() {
        for (;;) {
            const int result=exec();
            if (result!=OpenViewport || !selector) return result;
            selector->pickInViewport();
            chooseDrives();
        }
    }
    DriveEditor(QWidget* parent, const model::GuiModel& model, const analysis::AnalysisTask& task, bool creating,
                bool withSettings = false)
        : QDialog(parent),source(model) {
        read(model, task);
        jointCount=int(axes.size());
        setObjectName("jointDriveDialog");
        setWindowTitle(withSettings ? label("驱动时程", "Drive curves") : label("关节驱动", "Joint drives"));
        setWindowFlag(Qt::WindowMaximizeButtonHint);
        const auto& o = task.dynamicOptions;
        if (withSettings) {

            // Turning off joint drives in dynamics makes each axis passive.
            // Keep its command table so it can be turned back on here.
            if (!o.useJointMotors)
                for (auto& axis : axes) {
                    axis.setCurveActive(false);
                    axis.passiveDamper.reset();
                    axis.newStandby = false;
                }
        }
        // Only initialize unused position/speed channels on first activation.
        // Keep saved controllers, passive damping and explicit curves intact.
        for (auto& axis:axes) {
            const auto& m=axis.drive;
            axis.startUnlimited=!m.enabled && !axis.passiveDamper &&
                (m.mode=="position" || m.mode=="velocity") &&
                std::all_of(m.points.begin(),m.points.end(),[](const Point& p) {
                    return p[1]==0. && p[2]==0. && p[3]==0.;
                });
        }
        if (withSettings) {
            cables=std::make_unique<ActuatorSchedules>(model,o,false);
            chambers=std::make_unique<ActuatorSchedules>(model,o,true);
            supports=std::make_unique<ActuatorSchedules>(model,o,false,true);
            for (auto* list:{cables.get(),chambers.get(),supports.get()}) {
                if (list==supports.get()) supportStart=int(axes.size());
                if (list==chambers.get()) chamberStart=int(axes.size());
                for (int i=0;i<int(list->curves.size());++i) {
                    const auto& c=list->curves[i];
                    Axis a{c.id,list==cables.get() ? "cable" : list==supports.get() ? "support" : "inflation",c.title,traceColor(int(axes.size()))};
                    a.catalog=list;
                    a.slot=i;
                    a.drive.mode="effort";
                    a.sync();
                    axes.push_back(std::move(a));
                }
            }
        }
        auto* root = new QVBoxLayout(this);
        root->setSpacing(dp(8));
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
        top->addWidget(durationLabel=new QLabel(label("时长 (s)", "Duration (s)")));
        top->addWidget(duration);
        top->addWidget(stepLabel=new QLabel(label("步长 (ms)", "Time step (ms)")));
        top->addWidget(step);
        if (withSettings) {
            stepCount = new QSpinBox;
            stepCount->setRange(1,10000000);
            stepCount->setObjectName("driveStepCount");
            stepCount->setFixedWidth(dp(98));
            const bool fromTimeSteps = o.robotDynamics.value("quasiStatic").toBool() && o.timeStep>0.;
            const int inherited = fromTimeSteps ? int(std::clamp(std::round(o.totalTime/o.timeStep),1.,1.e7)) : 100;
            stepCount->setValue(o.robotDynamics.value("driveStepCount").toInt(inherited));
            if (fromTimeSteps && o.robotDynamics.contains("driveDynamicDt"))
                step->setValue(o.robotDynamics.value("driveDynamicDt").toDouble()*1000.);
            top->addWidget(countLabel=new QLabel(label("驱动步数","Drive steps")));
            top->addWidget(stepCount);
            dynamics = new QCheckBox(label("考虑动力效应", "Include dynamics"));
            dynamics->setObjectName("driveDynamics");
            dynamics->setChecked(!o.robotDynamics.value("quasiStatic").toBool());
            top->addSpacing(dp(10));
            top->addWidget(dynamics);
        }
        root->addLayout(top);
        auto* split = new QSplitter(Qt::Horizontal);
        split->setChildrenCollapsible(false);
        split->setHandleWidth(dp(12));
        split->setStyleSheet("QSplitter::handle { background: transparent; }");
        auto* edit = new QSplitter(Qt::Vertical, split);
        edit->setMinimumWidth(dp(274));
        edit->setHandleWidth(dp(12));
        edit->setChildrenCollapsible(false);
        setupList(edit);
        setupTargets(edit);
        edit->setSizes(unified() ? QList<int>{dp(282), dp(270)} : QList<int>{dp(241), dp(299)});
        setupPreview(split, model);
        setupPlots(split);
        split->setSizes({dp(309), dp(565), dp(268)});
        root->addWidget(split,1);
        if (unified()) {
            solveInfo = new QLabel;
            solveInfo->setObjectName("driveMethod");
            transport->addSpacing(dp(14));
            transport->addWidget(solveInfo);
            root->addLayout(transport);
        }
        auto* env = new QHBoxLayout;
        gravity = new QCheckBox(label("自重", "Gravity"));
        gravity->setObjectName("driveWeight");
        gravity->setChecked(task.options.considerSelfWeight ||
            std::find(task.options.activeLoadGroupIds.begin(), task.options.activeLoadGroupIds.end(),
                      model.selfWeightGroupId()) != task.options.activeLoadGroupIds.end());
        ground = new QCheckBox(label("地面接触", "Ground contact"));
        ground->setObjectName("driveGround");
        mu = spin("driveFriction", 0., 10., 6, o.frictionMu);
        mu->setFixedWidth(dp(94));
        autoSteps = new QCheckBox(label("自动子步", "Auto substeps"));
        autoSteps->setToolTip(label("按接触刚度自动细分时间步", "Subdivide the time step based on contact stiffness"));
        autoSteps->setObjectName("driveAutoSteps");
        contacts = new ContactSettingsButton(ground, mu, autoSteps, this);
        contacts->setModel(model);
        contacts->load(o);
        env->addWidget(gravity);
        env->addSpacing(dp(14));
        env->addWidget(ground);
        env->addWidget(new QLabel(label("摩擦系数 μ", "Friction μ")));
        env->addWidget(mu);
        env->addSpacing(dp(10));
        env->addWidget(autoSteps);
        env->addWidget(contacts);
        env->addStretch();
        QPushButton* settings = nullptr;
        if (withSettings) {
            settings = button("jointDynamics", label("高级参数…", "Advanced…"));
            settings->setToolTip(label("求解参数、惯量、连续索摩擦和优化", "Solver, inertia, sliding cable friction and optimization"));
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
            if (unified()) {
                for (auto* channel : {cables.get(), chambers.get(), supports.get()}) {
                    const auto error = channel->error();
                    if (!error.isEmpty()) {
                        for (int i=jointCount;i<int(axes.size());++i) {
                            const auto& a=axes[i];
                            if (a.catalog==channel && a.activeCurve() && !channel->problem(a.slot).isEmpty()) {
                                select(i);
                                break;
                            }
                        }
                        QMessageBox::warning(this, windowTitle(), error);
                        return;
                    }
                }
            }
            if (unified() && !dynamics->isChecked() && result == QDialog::Accepted) {
                for (int i = 0; i < jointCount; ++i) {
                    const auto& d = axes[i].drive;
                    if (!d.enabled || (d.mode != "power" && (d.mode != "velocity" ||
                        std::none_of(d.points.begin(), d.points.end(), [](const Point& p) { return p[2] != 0.; })))) continue;

                    select(i);
                    QMessageBox::warning(this, windowTitle(),
                        label("%1 使用非零速度或功率指令。请勾选“考虑动力效应”，或将该轴改为位置或力控制。",
                              "%1 uses a speed or power command. Include dynamics or choose position or effort control.").arg(axes[i].title));
                    return;
                }
            }
            if (unified() && dynamics->isChecked() && result == QDialog::Accepted) {
                for (const auto& support:supports->curves) {
                    if (support.enabled && support.points.front()[1]!=0.) {
                        QMessageBox::warning(this, windowTitle(), label("动力分析的支座位移须从零开始。",
                            "Support motion must start at zero for dynamics."));
                        return;
                    }
                }
            }
            const double steps = statics() ? stepCount->value() : duration->value() * 1000. / step->value();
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
        if (unified()) {
            connect(stepCount, &QSpinBox::valueChanged, this, &DriveEditor::updateMode);
            connect(step, &QDoubleSpinBox::valueChanged, this, &DriveEditor::updateMode);
            connect(dynamics, &QCheckBox::toggled, this, &DriveEditor::updateMode);
            updateMode();
        }
        connect(duration, &QDoubleSpinBox::valueChanged, this, [this] {
            play->setChecked(false);
            setTimeRange();
            for (auto& axis : axes) {
                if (axis.newStandby) axis.drive.points.back()[0] = duration->value();
            }
            if (current >= 0 && axes[current].newStandby) table();
            if (unified()) {
                cables->setDuration(duration->value());
                chambers->setDuration(duration->value());
                supports->setDuration(duration->value());
                for (int i=jointCount;i<int(axes.size());++i) axes[i].sync();
                if (current>=jointCount) table();
                updateMode();
            }
            refresh();
        });
        const auto available = screen()->availableGeometry().size() - QSize(32, 70);
        resize(dps(1190, 690).boundedTo(available));
        refresh();
        const auto first = std::find_if(axes.begin(), axes.end(), [](const Axis& a){ return a.activeCurve(); });
        focusDrive(first != axes.end() ? int(first - axes.begin()) : 0);
    }

    int selectedAxis() const { return current; }
    double seconds() const { return timeline->value() * duration->value() / timeline->maximum(); }
    void restoreView(int axis, double t) {
        if (axis >= 0) focusDrive(axis);
        timeline->setValue(qRound(std::min(1., t / duration->value()) * timeline->maximum()));
    }

    void saveCommands(analysis::AnalysisTask& task) const {
        auto& options=task.dynamicOptions;
        options.robotDynamics["jointDrives"]=definitions;
        cables->save(options);
        chambers->save(options);
        supports->save(options);
    }
    void save(analysis::AnalysisTask& task, int weightId) const {
        if (!name->text().trimmed().isEmpty()) task.name = name->text().trimmed();
        std::erase(task.options.activeLoadGroupIds, weightId);
        task.options.considerLoads = !task.options.activeLoadGroupIds.empty();
        task.options.considerSelfWeight = gravity->isChecked();
        task.options.considerGroundContact = ground->isChecked();
        auto& o = task.dynamicOptions;
        o.useJointMotors = std::any_of(axes.begin(), axes.begin()+jointCount, [](const Axis& a) { return a.solverEnabled(); });
        task.options.includeJointMotors = o.useJointMotors;
        o.analysisType = "driven";
        contacts->save(o);
        task.options.includeRigidContact = o.rigidBodyContact;
        o.totalTime = duration->value();
        o.timeStep = step->value() * .001;
        o.robotDynamics.remove("motorOverrides");
        o.robotDynamics["jointDrives"] = definitions;
        if (unified()) {
            saveCommands(task);
            o.robotDynamics["driveStepCount"] = stepCount->value();
            if (dynamics->isChecked()) {
                if (o.robotDynamics.value("quasiStatic").toBool())
                    o.outputEveryNSteps=std::max(1,o.robotDynamics.value("driveDynamicStride").toInt(1));
                o.robotDynamics.remove("quasiStatic");
                o.robotDynamics.remove("driveDynamicDt");
                o.robotDynamics.remove("driveDynamicStride");
            } else {
                if (!o.robotDynamics.value("quasiStatic").toBool())
                    o.robotDynamics["driveDynamicStride"]=o.outputEveryNSteps;
                o.robotDynamics["quasiStatic"] = true;
                o.robotDynamics["driveDynamicDt"] = o.timeStep;
                o.timeStep = o.totalTime / stepCount->value();
                o.outputEveryNSteps=1;
            }
        }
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
                     const std::function<bool(analysis::AnalysisTask&)>& editSettings, bool creating) {
    auto draft = task;
    const bool engineering = task.typeKey == "drivensimulation";
    auto compatible = [](const analysis::DynamicAnalysisOptions& options) {
        return options.analysisType == "driven" && options.robotDynamics.value("motors").toArray().isEmpty();
    };
    try {
        if (engineering) {
            const auto error=importSteppedDrive(model,draft);
            if (!error.isEmpty()) {
                QMessageBox::warning(parent,label("驱动时程","Drive curves"),error);
                return false;
            }
            draft.dynamicOptions.robotDynamics["preserveDriveOrder"]=true;
        }
        if (!compatible(draft.dynamicOptions)) return editSettings(task);
        if (!engineering) analysis::importLegacyJointDrives(model, draft.dynamicOptions);
        int axis = -1;
        double time = 0.;
        for (;;) {
            DriveEditor editor(parent, model, draft, creating, true);
            editor.restoreView(axis, time);
            for (;;) {
                const int result = editor.execute();
                if (result == QDialog::Rejected) return false;
                auto candidate = draft;
                editor.save(candidate, model.selfWeightGroupId());
                if (result == DriveEditor::OpenDynamics) {
                    if (!editSettings(candidate)) continue;
                    if (compatible(candidate.dynamicOptions)) {
                        // Solver settings cannot replace the curves of grouped members,
                        // remap a sliding span, or reintroduce a hidden dynamic time step.
                        editor.saveCommands(candidate);
                        if (candidate.dynamicOptions.robotDynamics.value("quasiStatic").toBool()) {
                            const auto count=candidate.dynamicOptions.robotDynamics.value("driveStepCount").toInt(1);
                            candidate.dynamicOptions.timeStep=candidate.dynamicOptions.totalTime/std::max(1,count);
                        }
                        analysis::importLegacyJointDrives(model, candidate.dynamicOptions);
                        draft = std::move(candidate);
                        axis = editor.selectedAxis();
                        time = editor.seconds();
                        break;
                    }
                }
                auto& config = candidate.dynamicOptions.robotDynamics;
                config.remove("preserveDriveOrder");
                bool customChamber = false;
                for (const auto& entry:config.value("inflationDrives").toArray())
                    customChamber |= entry.toObject().value("loadId").toInt() < 0;
                if (engineering || customChamber) {
                    // Only use the engineering continuation solver when it can
                    // reproduce the entire history. Never silently drop targets.
                    const auto reason = exportSteppedDrive(model, candidate);
                    if (!reason.isEmpty() && (customChamber || candidate.drivenOptions.returnToStart ||
                        candidate.drivenOptions.baseTaskId>0 || !candidate.drivenOptions.contactOptions.isEmpty())) {
                        QMessageBox::warning(&editor, label("驱动时程","Drive curves"), reason);
                        continue;
                    }
                }
                task = std::move(candidate);
                return true;
            }
        }
    } catch (const std::exception& e) {
        QMessageBox::warning(parent, label("驱动时程", "Drive curves"), QString::fromUtf8(e.what()));
        return false;
    }
}
} // namespace gt::ui
