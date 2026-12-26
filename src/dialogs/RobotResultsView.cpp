#include "dialogs/RobotWorkbench.h"
#include "ui/UiLanguage.h"

#include <QComboBox>
#include <QDialog>
#include <QDialogButtonBox>
#include <QHeaderView>
#include <QTabWidget>
#include <QTableWidget>
#include <QElapsedTimer>
#include <QFileDialog>
#include <QFormLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QJsonArray>
#include <QJsonDocument>
#include <QMap>
#include <memory>
#include <QLabel>
#include <QMessageBox>
#include <QMouseEvent>
#include <QPainter>
#include <QPushButton>
#include <QSaveFile>
#include <QSlider>
#include <QSplitter>
#include <QTimer>
#include <QVector3D>
#include <QVBoxLayout>
#include <QWheelEvent>
#include <algorithm>
#include <cmath>
#include <functional>

namespace gt::ui::robots {
namespace {
QString label(const char *zh, const char *en) { return QString::fromUtf8(isEnglish() ? en : zh); }
using Vec = QVector3D;
void showReport(QWidget *owner, const QJsonObject &summary) {
    const auto m = summary["metrics"].toObject();
    QDialog dialog(owner);
    dialog.setWindowTitle(label("动力分析 · 详细指标", "Dynamics · Metrics"));
    dialog.resize(850, 530);
    auto *layout = new QVBoxLayout(&dialog);
    auto *tabs = new QTabWidget;
    layout->addWidget(tabs);
    auto table = [&](QString name, QStringList fields) {
        auto *w = new QTableWidget(0, int(fields.size()));
        w->setEditTriggers(QAbstractItemView::NoEditTriggers);
        w->setAlternatingRowColors(true);
        w->setHorizontalHeaderLabels(fields);
        w->horizontalHeader()->setSectionResizeMode(QHeaderView::ResizeToContents);
        w->horizontalHeader()->setStretchLastSection(true);
        w->verticalHeader()->hide();
        tabs->addTab(w, name);
        return w;
    };
    auto row = [](QTableWidget *w, QStringList values) {
        int r = w->rowCount();
        w->insertRow(r);
        int j = 0;
        for (const auto &v : values)
            w->setItem(r, j++, new QTableWidgetItem(v));
    };
    auto number = [](QJsonValue v) {
        return v.isDouble() ? QString::number(v.toDouble(), 'g', 8) : QString("—");
    };
    auto *overview =
        table(label("整机与接触", "System and contact"), {label("指标", "Quantity"), label("数值", "Value"),
                                                          label("单位", "Unit"), label("数据项", "Field")});
    auto stat = [&](const char *zh, const char *key, const char *unit) {
        auto v = m.contains(key) ? m[key] : summary[key];
        if (!v.isDouble() && !v.isBool())
            return;
        row(overview,
            {label(zh, key), v.isBool() ? (v.toBool() ? label("是", "Yes") : label("否", "No")) : number(v),
             QString::fromUtf8(unit), key});
    };
    stat("质心升高", "peakRise", "m");
    stat("足端最大净空", "peakFootClearance", "m");
    stat("最长腾空", "flight", "s");
    if (m["flight"].toDouble() > 0.) {
        stat("离地时刻", "takeoff", "s");
        stat("触地时刻", "touchdown", "s");
        stat("稳定落地", "stableLanding", "");
        stat("末段稳定支撑", "stableSupportTime", "s");
        stat("腾空俯仰圈数", "airPitchTurns", "");
        stat("抛体轨迹误差", "ballisticError", "m");
    }
    stat("全程俯仰圈数", "pitchTurns", "");
    stat("末态倾角", "finalTilt", "rad");
    stat("最大足端滑移", "maxFootSlip", "m");
    stat("最大地面压入", "maxPenetration", "m");
    stat("峰值地反力", "peakGroundForce", "N");
    stat("地面法向总冲量", "groundImpulse", "N·s");
    stat("非足部触地时间", "nonFootContactTime", "s");
    stat("最大自穿透", "maxSelfPenetration", "m");
    stat("自接触时间", "selfContactTime", "s");
    stat("最大限位越界", "limitViolation", "rad / m");
    stat("正功", "positiveWork", "J");
    stat("负功", "negativeWork", "J");
    stat("单轴峰值功率", "maxPower", "W");
    stat("能量漂移", "energyDrift", "J");
    stat("角动量平衡误差", "angularMomentumError", "kg·m²/s");
    stat("内部时间步长", "internalStep", "s");
    stat("每步子步数", "substeps", "");
    stat("总子步数", "internalStepCount", "");
    stat("接触最大迭代次数", "maxContactIterations", "");
    stat("迭代触顶步数", "contactIterationLimitSteps", "");
    stat("最大残余冲量增量", "maxImpulseDelta", "N·s");
    stat("冲量容差", "impulseTolerance", "N·s");
    auto axes = m["actuators"].toObject();
    if (!axes.isEmpty()) {
        auto *w = table(label("分轴驱动", "Actuators"),
                        {label("关节", "Joint"), label("峰值输出", "Peak effort"), label("最大速度", "Speed"),
                         label("峰值功率 / W", "Power / W"), label("正功 / J", "Work + / J"),
                         label("负功 / J", "Work − / J")});
        w->setObjectName("robotEfforts");
        for (auto it = axes.begin(); it != axes.end(); ++it) {
            const auto a = it.value().toObject();
            const bool linear = summary["jointTypes"].toObject()[it.key()] == "prismatic";
            row(w, {it.key(), number(a["peakEffort"]) + (linear ? " N" : " N·m"),
                    number(a["maxSpeed"]) + (linear ? " m/s" : " rad/s"), number(a["maxPower"]),
                    number(a["positiveWork"]), number(a["negativeWork"])});
        }
    }
    auto feet = m["feet"].toObject();
    if (!feet.isEmpty()) {
        auto *w = table(label("足部", "Feet"),
                        {label("连杆", "Link"), label("法向冲量 / N·s", "Normal impulse / N·s"),
                         label("峰值法向力 / N", "Peak load / N"), label("最大滑移 / m", "Max slip / m")});
        for (auto it = feet.begin(); it != feet.end(); ++it) {
            const auto f = it.value().toObject();
            row(w,
                {it.key(), number(f["normalImpulse"]), number(f["peakNormalForce"]), number(f["maxSlip"])});
        }
    }
    auto phases = m["phaseTransitions"].toArray();
    if (!phases.isEmpty()) {
        auto *w = table(label("控制阶段", "Control phases"),
                        {label("时间 / s", "Time / s"), label("编号", "ID"), label("进入阶段", "Stage")});
        const QStringList names{label("准备", "Ready"),     label("下蹲", "Crouch"),
                                label("起跳", "Push-off"),  label("腾空", "Flight"),
                                label("触地", "Touchdown"), label("恢复", "Recovery")};
        for (auto item : phases) {
            auto p = item.toObject();
            row(w, {number(p["time"]), number(p["phase"]), names.value(p["phase"].toInt())});
        }
    }
    auto history = summary["iterations"].toArray();
    if (!history.isEmpty()) {
        auto *w = table(label("优化记录", "Optimization"),
                        {label("轮次", "Iteration"), label("得分", "Score"), label("参数", "Parameters")});
        for (auto item : history) {
            auto h = item.toObject();
            row(w,
                {QString::number(w->rowCount()), number(h["score"]),
                 QString::fromUtf8(QJsonDocument(h["parameters"].toArray()).toJson(QJsonDocument::Compact))});
        }
    }
    auto *close = new QDialogButtonBox(QDialogButtonBox::Close);
    QObject::connect(close, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
    layout->addWidget(close);
    dialog.exec();
}
Vec vec(QJsonValue v) {
    const auto a = v.toArray();
    return Vec(a.at(0).toDouble(), a.at(1).toDouble(), a.at(2).toDouble());
}
class Scene final : public QWidget {
    QJsonArray frames_, shapes_, parents_;
    Vec center_;
    double scale_ = .25, yaw_ = -1.13, tilt_ = .25, zoom_ = 1.;
    QPointF last_;
    int i_ = 0;

  public:
    explicit Scene(const QJsonObject &data)
        : frames_(data["frames"].toArray()), shapes_(data["geoms"].toArray()),
          parents_(data["parents"].toArray()) {
        setMinimumSize(230, 160);
        setObjectName("robotScene");
        setCursor(Qt::OpenHandCursor);
        setToolTip(
            label("拖动旋转，滚轮缩放，双击复位。橙色点为整机质心。",
                  "Drag to orbit, scroll to zoom, double-click to reset. Orange marks the center of mass."));
        Vec lo(1e10, 1e10, 1e10), hi(-1e10, -1e10, -1e10);
        for (auto fr : frames_) {
            auto a = fr.toArray();
            for (int k : {1, 2}) {
                auto points = a.at(k).toArray();
                for (int j = k == 1; j < points.size(); ++j) {
                    auto p = vec(points.at(j));
                    const auto g = k == 1 ? QJsonArray{} : shapes_.at(j).toArray();
                    float r = k == 1 ? 0.f : float(g.at(3).toDouble());
                    for (int d = 0; d < 3; ++d) {
                        lo[d] = std::min(lo[d], p[d] - r);
                        hi[d] = std::max(hi[d], p[d] + r);
                    }
                }
            }
        }
        if (hi.z() >= lo.z()) {
            lo.setZ(std::min(0.f, lo.z()));
            center_ = (lo + hi) * .5f;
            scale_ = std::max({.01f, hi.x() - lo.x(), hi.y() - lo.y(), hi.z() - lo.z()});
        }
    }
    void showFrame(int index) {
        i_ = index;
        update();
    }
    void reset() {
        yaw_ = -1.13;
        tilt_ = .25;
        zoom_ = 1;
        update();
    }

  private:
    void mousePressEvent(QMouseEvent *e) override {
        last_ = e->position();
        setCursor(Qt::ClosedHandCursor);
    }
    void mouseReleaseEvent(QMouseEvent *) override { setCursor(Qt::OpenHandCursor); }
    void mouseDoubleClickEvent(QMouseEvent *) override { reset(); }
    void mouseMoveEvent(QMouseEvent *e) override {
        auto diff = e->position() - last_;
        last_ = e->position();
        yaw_ -= .01 * diff.x();
        tilt_ = std::clamp(tilt_ + .01 * diff.y(), -1.55, 1.55);
        update();
    }
    void wheelEvent(QWheelEvent *e) override {
        zoom_ = std::clamp(zoom_ * std::exp(e->angleDelta().y() / 900.), .15, 10.);
        update();
        e->accept();
    }
    void paintEvent(QPaintEvent *) override {
        QPainter p(this);
        p.setRenderHint(QPainter::Antialiasing);
        QLinearGradient bg(0, 0, 0, height());
        bg.setColorAt(0, QColor("#112336"));
        bg.setColorAt(1, QColor("#213d50"));
        p.fillRect(rect(), bg);
        if (frames_.isEmpty())
            return;
        double s = .81 * std::min(width(), height()) * zoom_ / scale_;
        const Vec eye(std::cos(yaw_) * std::cos(tilt_), std::sin(yaw_) * std::cos(tilt_), std::sin(tilt_));
        const Vec right(-std::sin(yaw_), std::cos(yaw_), 0);
        const Vec up = Vec::crossProduct(eye, right);
        auto proj = [&](Vec v) {
            v -= center_;
            return QPointF(width() * .5 + s * Vec::dotProduct(v, right),
                           height() * .5 - s * Vec::dotProduct(v, up));
        };
        auto depth = [&](Vec v) { return Vec::dotProduct(v - center_, eye); };
        auto line = [&](Vec a, Vec b, QColor color, double w) {
            p.setPen(QPen(color, w, Qt::SolidLine, Qt::RoundCap));
            p.drawLine(proj(a), proj(b));
        };
        const float dx = float(scale_ * .125);
        for (int k = -18; k <= 18; ++k) {
            float x = center_.x() + k * dx, y = center_.y() + k * dx;
            line({x, center_.y() - 18 * dx, 0}, {x, center_.y() + 18 * dx, 0}, QColor(95, 140, 158, 66), .8);
            line({center_.x() - 18 * dx, y, 0}, {center_.x() + 18 * dx, y, 0}, QColor(95, 140, 158, 66), .8);
        }
        const auto fr = frames_.at(i_).toArray(), body = fr.at(1).toArray(), pos = fr.at(2).toArray(),
                   rot = fr.at(3).toArray();
        for (int k = 1; k < body.size(); ++k) {
            const int j = parents_.at(k).toInt();
            if (j > 0 && j < body.size())
                line(vec(body.at(k)), vec(body.at(j)), QColor("#99d3d8"), 2.4);
        }
        struct Face {
            float z;
            QPolygonF pts;
            QColor fill;
            double radius = 0;
        };
        std::vector<Face> queue;
        for (int j = 0; j < shapes_.size() && j < pos.size(); ++j) {
            const auto g = shapes_.at(j).toArray(), r = rot.at(j).toArray();
            const int type = g.at(0).toInt();
            const auto c = vec(pos.at(j)), sz = vec(g.at(1));
            auto local = [&](float x, float y, float z) {
                Vec v = c;
                for (int n = 0; n < 3; ++n)
                    v[n] += x * r.at(3 * n).toDouble() + y * r.at(3 * n + 1).toDouble() +
                            z * r.at(3 * n + 2).toDouble();
                return v;
            };
            auto face = [&](std::initializer_list<Vec> points) {
                auto it = points.begin();
                auto normal = Vec::normal(*it, *(it + 1), *(it + 2));
                float light = std::abs(Vec::dotProduct(normal, Vec(-.32, .28, .91)));
                QPolygonF poly;
                float z = 0;
                for (Vec a : points) {
                    poly << proj(a);
                    z += depth(a);
                }
                queue.push_back({z / points.size(), poly,
                                 QColor::fromRgbF(.24 + .23 * light, .51 + .35 * light, .60 + .23 * light)});
            };
            if (type == 6) {
                Vec v[8];
                for (int k = 0; k < 8; ++k)
                    v[k] = local((k & 1) ? sz.x() : -sz.x(), (k & 2) ? sz.y() : -sz.y(),
                                 (k & 4) ? sz.z() : -sz.z());
                for (int d : {1, 2, 4})
                    for (int h : {0, d}) {
                        int a = d == 4 ? 1 : 2 * d, b = a == 4 ? 1 : a * 2;
                        face({v[h], v[h + a], v[h + a + b], v[h + b]});
                    }
            } else if (type == 5 || type == 3) {
                const auto point = [&](int k, int h) {
                    double t = k * 6.283185307179586 / 12;
                    return local(sz.x() * std::cos(t), sz.x() * std::sin(t), h * sz.y());
                };
                for (int k = 0; k < 12; ++k) {
                    face({point(k, -1), point(k + 1, -1), point(k + 1, 1), point(k, 1)});
                    if (type == 5)
                        for (int h : {-1, 1})
                            face({point(k, h), point(k + 1, h), local(0, 0, h * sz.y())});
                }
                if (type == 3)
                    for (int h : {-1, 1}) {
                        auto tip = local(0, 0, h * sz.y());
                        queue.push_back({depth(tip), {proj(tip)}, QColor("#73c7c8"), sz.x() * s});
                    }
            } else if (type == 2)
                queue.push_back({depth(c), {proj(c)}, QColor("#f4c577"), sz.x() * s});
        }
        std::stable_sort(queue.begin(), queue.end(), [](const auto &a, const auto &b) { return a.z < b.z; });
        for (const auto &q : queue) {
            p.setBrush(q.fill);
            p.setPen(QPen(q.fill.lighter(110), .45));
            if (q.radius > 0)
                p.drawEllipse(q.pts.front(), q.radius, q.radius);
            else
                p.drawPolygon(q.pts);
        }
        p.setPen(Qt::NoPen);
        p.setBrush(QColor("#edf9fd"));
        for (int k = 1; k < body.size(); ++k)
            p.drawEllipse(proj(vec(body.at(k))), 2.3, 2.3);
        for (int k = 1; k <= i_; ++k)
            line(vec(frames_.at(k - 1).toArray().at(4)), vec(frames_.at(k).toArray().at(4)),
                 QColor(253, 200, 108, 180), 1.5);
        p.setPen(Qt::white);
        p.setBrush(QColor("#ffab45"));
        p.drawEllipse(proj(vec(fr.at(4))), 4.6, 4.6);
        QString title = frames_.size() == 1 ? label("初始构形", "Initial pose")
                        : fr.at(5).toInt()  ? label("对地接触", "Ground contact")
                                            : label("无对地接触", "No ground contact");
        p.drawText(14, 24, title);
        p.drawText(14, height() - 12,
                   label("拖动旋转 · 滚轮缩放 · 双击复位", "Orbit · Scroll to zoom · Double-click to reset"));
    }
};
class Chart final : public QWidget {
  public:
    QList<double> points;
    double lo = 0, hi = 0;
    int index = 0;
    std::function<void(int)> seek;
    void setPoints(QList<double> v) {
        points = std::move(v);
        if (!points.isEmpty()) {
            auto [a, b] = std::minmax_element(points.begin(), points.end());
            lo = *a;
            hi = *b;
        }
        update();
    }
    void mousePressEvent(QMouseEvent *e) override {
        if (seek && points.size() > 1)
            seek(std::lround((points.size() - 1) *
                             std::clamp((e->position().x() - 72) / std::max(1, width() - 82), 0., 1.)));
    }
    void paintEvent(QPaintEvent *) override {
        QPainter p(this);
        p.fillRect(rect(), QColor("#12273a"));
        if (points.isEmpty())
            return;
        p.setRenderHint(QPainter::Antialiasing);
        auto pt = [&](int i) {
            return QPointF(72. + (width() - 82.) * i / std::max(1, int(points.size()) - 1),
                           11 + (height() - 22.) * (hi == lo ? .5 : (hi - points.at(i)) / (hi - lo)));
        };
        p.setPen(QColor("#b4cedd"));
        p.drawText(5, 17, QString::number(hi, 'g', 5));
        p.drawText(5, height() - 6, QString::number(lo, 'g', 5));
        QPolygonF curve;
        for (int i = 0; i < points.size(); ++i)
            curve << pt(i);
        p.setPen(QPen(QColor("#70e3cc"), 1.9));
        p.drawPolyline(curve);
        auto mark = pt(std::clamp(index, 0, int(points.size()) - 1));
        p.setPen(QPen(QColor("#ffbf70"), 1));
        p.drawLine(QPointF(mark.x(), 3), QPointF(mark.x(), height() - 3));
        p.setBrush(QColor("#ffbf70"));
        p.drawEllipse(mark, 3., 3.);
    }
};
} // namespace

QWidget *resultsView(const QJsonObject &result, QWidget *parent) {
    auto *box = new QWidget(parent);
    auto *layout = new QVBoxLayout(box);
    layout->setContentsMargins(0, 0, 0, 0);
    auto data = result["playback"].toObject();
    auto frames = data["frames"].toArray();
    auto *scene = new Scene(data);
    layout->addWidget(scene, 5);
    if (frames.size() < 2)
        return box;
    auto summary = result["summary"].toObject(), m = summary["metrics"].toObject();
    auto *row = new QHBoxLayout;
    auto *play = new QPushButton(label("播放", "Play"));
    play->setObjectName("robotPlay");
    auto *time = new QLabel;
    auto *slider = new QSlider(Qt::Horizontal);
    slider->setObjectName("robotSeek");
    slider->setRange(0, int(frames.size()) - 1);
    auto *rate = new QComboBox;
    for (double s : {.1, .25, .5, 1., 2.})
        rate->addItem(QString::number(s) + "×", s);
    rate->setCurrentIndex(2);
    auto *timer = new QTimer(box);
    timer->setInterval(16);
    auto *start = new QPushButton(label("从头", "Start"));
    row->addWidget(play);
    row->addWidget(start);
    row->addWidget(slider, 1);
    row->addWidget(time);
    row->addWidget(rate);
    layout->addLayout(row);
    auto *stats = new QLabel;
    stats->setWordWrap(true);
    stats->setTextFormat(Qt::PlainText);
    QStringList info;
    auto add = [&](QString name, QString key, double scale, QString unit, int decimals) {
        if (m[key].isDouble())
            info << name + " " + QString::number(m[key].toDouble() * scale, 'f', decimals) + unit;
    };
    if (m["flight"].toDouble() > .01 && m["stableLanding"].isBool())
        info << (m["stableLanding"].toBool() ? label("落地稳定", "Stable landing")
                                             : label("未通过落地稳定检查", "Landing check failed"));
    else if (summary["profile"] == "go2" || summary["profile"] == "flip" || summary["profile"] == "hopper")
        info << label("未检出连续腾空", "No sustained flight");
    if (summary["profile"] == "flip" && std::abs(m["pitchTurns"].toDouble() + 1.) > .08)
        info << label("后翻圈数未达标", "Incomplete turn");
    add(label("质心升高", "COM rise"), "peakRise", 1000, " mm", 1);
    add(label("腾空", "Flight"), "flight", 1000, " ms", 1);
    if (std::abs(m["pitchTurns"].toDouble()) > .3) {
        add(label("全程俯仰圈数", "Pitch turns"), "pitchTurns", 1, "", 3);
        add(label("腾空圈数", "Airborne turns"), "airPitchTurns", 1, "", 3);
    }
    if (m["contactIterationLimitSteps"].toInt() > 0) {
        add(label("⚠ 接触迭代触顶步数", "Contact limit hits"), "contactIterationLimitSteps", 1, "", 0);
        stats->setStyleSheet("color:#c66122");
    }
    add(label("能量漂移", "Energy drift"), "energyDrift", 1, " J", 8);
    add(label("正功", "Positive work"), "positiveWork", 1, " J", 2);
    add(label("负功", "Negative work"), "negativeWork", 1, " J", 2);
    if (summary["iterations"].toArray().size() > 1) {
        auto a = summary["iterations"].toArray();
        info << label("优化得分", "Score") + QString(" %1 → %2")
                                                 .arg(a.first().toObject()["score"].toDouble(), 0, 'g', 5)
                                                 .arg(a.last().toObject()["score"].toDouble(), 0, 'g', 5);
    }
    stats->setText(info.join("    "));
    layout->addWidget(stats);
    auto *chart = new Chart;
    chart->setMinimumHeight(80);
    chart->setCursor(Qt::CrossCursor);
    auto *channels = new QComboBox;
    channels->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
    channels->setMinimumContentsLength(7);
    channels->setObjectName("robotCurve");
    auto *value = new QLabel;
    auto *detail = new QPushButton(label("详细指标", "Details"));
    detail->setObjectName("robotDetails");
    row->addWidget(detail);
    auto *csv = new QPushButton(label("时程 CSV", "CSV"));
    auto *summaryExport = new QPushButton(label("指标 JSON", "JSON"));
    auto *tools = new QHBoxLayout;
    tools->addWidget(channels, 1);
    tools->addWidget(value);
    tools->addWidget(csv);
    tools->addWidget(summaryExport);
    layout->addLayout(tools);
    layout->addWidget(chart, 2);
    QStringList lines = result["csv"].toString().split('\n', Qt::SkipEmptyParts);
    QStringList names = lines.isEmpty() ? QStringList{} : lines.takeFirst().trimmed().split(',');
    auto axisName = [&](QString key, int index) {
        const auto map = summary[key].toObject();
        for (auto it = map.begin(); it != map.end(); ++it)
            if (it.value().toInt() == index)
                return it.key();
        return QString();
    };
    QMap<QString, QString> known{{"com_dz_m", label("质心升高 / m", "COM rise / m")},
                                 {"ground_N", label("地面反力 / N", "Ground force / N")},
                                 {"kinetic", label("动能 / J", "Kinetic energy / J")},
                                 {"potential", label("势能 / J", "Potential energy / J")},
                                 {"absolute_work_J", label("累计绝对机械功 / J", "Absolute work / J")},
                                 {"positive_work_J", label("累计正功 / J", "Positive work / J")},
                                 {"negative_work_J", label("累计负功 / J", "Negative work / J")},
                                 {"ground_impulse_Ns", label("地面冲量 / N·s", "Ground impulse / N·s")},
                                 {"self_penetration_m", label("自穿透 / m", "Self penetration / m")},
                                 {"foot_clearance_m", label("足端净空 / m", "Foot clearance / m")},
                                 {"contact_sweeps", label("接触迭代次数", "Contact iterations")},
                                 {"impulse_delta_Ns", label("冲量增量 / N·s", "Impulse delta / N·s")},
                                 {"tilt_rad", label("机身倾角 / rad", "Body tilt / rad")},
                                 {"penetration_m", label("地面压入 / m", "Ground penetration / m")},
                                 {"slip_m", label("足端滑移 / m", "Foot slip / m")},
                                 {"phase", label("控制阶段 0–5", "Control phase 0–5")},
                                 {"world_contact", label("地面接触 0/1", "Contact 0/1")},
                                 {"foot_contacts", label("足部接触数", "Foot contacts")},
                                 {"self_contacts", label("自碰撞接触数", "Self contacts")}};
    const auto feet = m["feet"].toObject();
    for (auto i = feet.begin(); i != feet.end(); ++i)
        known[QString("foot_%1_N").arg(i.value().toObject()["id"].toInt())] =
            i.key() + label(" · 法向力 / N", " · load / N");
    for (int k = 1; k < names.size(); ++k) {
        auto name = names[k];
        auto shown = known.value(name, name);
        for (const auto &prefix : QStringList{"q", "v", "effort"}) {
            if (!name.startsWith(prefix))
                continue;
            bool ok = false;
            int i = name.mid(prefix.size()).toInt(&ok);
            if (!ok)
                continue;
            auto axis = axisName(prefix == "q" ? "qpos" : "qvel", i);
            if (axis.isEmpty())
                continue;
            const bool linear = summary["jointTypes"].toObject()[axis] == "prismatic";
            shown = axis + (prefix == "q"   ? label(" · 位置 / ", " · position / ") + (linear ? "m" : "rad")
                            : prefix == "v" ? label(" · 速度 / ", " · speed / ") + (linear ? "m/s" : "rad/s")
                            : linear        ? label(" · 推力 / N", " · force / N")
                                            : label(" · 力矩 / N·m", " · torque / N·m"));
            if (prefix == "effort" && names.contains("v" + QString::number(i)))
                channels->addItem(axis + label(" · 轴功率 / W", " · power / W"), -k);
        }
        channels->addItem(shown, k);
    }
    const auto pause = [=] {
        timer->stop();
        play->setProperty("playing", false);
        play->setText(label("播放", "Play"));
    };
    QObject::connect(detail, &QPushButton::clicked, box, [=] {
        pause();
        showReport(box, summary);
    });
    const auto display = [=](int i) {
        scene->showFrame(i);
        time->setText(QString::number(frames.at(i).toArray().at(0).toDouble(), 'f', 3) + " s");
        chart->index = i;
        chart->update();
        value->setText(QString::number(chart->points.value(i), 'g', 7));
    };
    auto change = [=] {
        int col = channels->currentData().toInt(), k = std::abs(col);
        int velocity = col < 0 ? names.indexOf("v" + names.value(k).mid(6)) : -1;
        QList<double> vals;
        for (const auto &line : lines) {
            const auto fields = line.split(',');
            double v = fields.value(k).toDouble();
            if (velocity >= 0)
                v *= fields.value(velocity).toDouble();
            vals << v;
        }
        chart->setPoints(std::move(vals));
        display(slider->value());
    };
    QObject::connect(channels, &QComboBox::currentIndexChanged, box, change);
    QObject::connect(slider, &QSlider::valueChanged, box, display);
    QObject::connect(slider, &QSlider::sliderPressed, box, pause);
    chart->seek = [=](int i) {
        pause();
        slider->setValue(i);
    };
    auto clock = std::make_shared<QElapsedTimer>();
    auto anchor = std::make_shared<double>(0.);
    double duration = frames.last().toArray().at(0).toDouble();
    const auto begin = [=] {
        if (slider->value() >= slider->maximum())
            slider->setValue(0);
        *anchor = frames.at(slider->value()).toArray().at(0).toDouble();
        play->setText(label("暂停", "Pause"));
        play->setProperty("playing", true);
        clock->start();
        timer->start();
    };
    QObject::connect(rate, &QComboBox::currentIndexChanged, box, [=] {
        if (timer->isActive())
            begin();
    });
    QObject::connect(start, &QPushButton::clicked, box, [=] {
        slider->setValue(0);
        begin();
    });
    QObject::connect(play, &QPushButton::clicked, box, [=] {
        if (timer->isActive())
            pause();
        else
            begin();
    });
    QObject::connect(timer, &QTimer::timeout, box, [=] {
        if (duration <= 0) {
            pause();
            return;
        }
        double target = *anchor + clock->elapsed() * .001 * rate->currentData().toDouble();
        int i = slider->value();
        while (i < slider->maximum() && frames.at(i + 1).toArray().at(0).toDouble() <= target)
            ++i;
        if (i != slider->value())
            slider->setValue(i);
        if (i >= slider->maximum())
            pause();
    });
    auto save = [=](const QString &name, const QByteArray &bytes) {
        auto file = QFileDialog::getSaveFileName(box, label("导出", "Export"), name);
        if (file.isEmpty())
            return;
        QSaveFile f(file);
        if (!f.open(QIODevice::WriteOnly) || f.write(bytes) != bytes.size() || !f.commit())
            QMessageBox::warning(box, label("写入失败", "Cannot write"), f.errorString());
    };
    QObject::connect(csv, &QPushButton::clicked, box,
                     [=] { save("history.csv", result["csv"].toString().toUtf8()); });
    QObject::connect(summaryExport, &QPushButton::clicked, box,
                     [=] { save("result.json", QJsonDocument(summary).toJson()); });
    change();
    return box;
}
} // namespace gt::ui::robots
