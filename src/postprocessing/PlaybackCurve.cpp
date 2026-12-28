#include "postprocessing/PlaybackCurve.h"

#include "analysis/AnalysisTaskTypes.h"
#include "tasks/MainWindowTaskExecutionHelpers.h"
#include "ui/UiLanguage.h"
#include "ui/UiScale.h"

#include <QEvent>
#include <QImage>
#include <QJsonArray>
#include <QLayout>
#include <QMenu>
#include <QMouseEvent>
#include <QPainter>
#include <QPainterPath>
#include <QPointer>
#include <QSignalBlocker>
#include <QToolButton>
#include <QTreeWidgetItemIterator>

#include <algorithm>
#include <cmath>
#include <limits>
#include <unordered_map>
#include <utility>

namespace gt::ui {

QPointF PlaybackCurve::missing() {
    constexpr double nan = std::numeric_limits<double>::quiet_NaN();
    return {nan, nan};
}

bool PlaybackCurve::valid(QPointF p) {
    return std::isfinite(p.x()) && std::isfinite(p.y());
}

QPointF PlaybackCurve::sample(int index, double fraction) const {
    if (index < 0 || index >= points.size()) return missing();
    const QPointF a = points.at(index);
    if (!(fraction > 0.) || index+1 >= points.size()) return a;
    const QPointF b = points.at(index+1);
    if (fraction >= 1.) return b;
    if (!valid(a) || !valid(b)) return missing();
    return {std::lerp(a.x(), b.x(), fraction), std::lerp(a.y(), b.y(), fraction)};
}

namespace {
QString txt(const char* zh, const char* en) {
    return QString::fromUtf8(isEnglish() ? en : zh);
}

QString number(double v, int precision = 4) {
    return QString::number(v, 'g', precision);
}

template<class Steps>
PlaybackCurve displacementEnvelope(const Steps& steps, const model::GuiModel& base,
                                   const QString& xLabel, auto x) {
    PlaybackCurve curve{txt("最大节点位移", "Max. nodal displacement"), xLabel, "|U| (m)"};
    curve.points.reserve(steps.size());
    std::unordered_map<int, gt::math::Vector3> positions;
    for (const auto& body : base.generalizedNodes()) {
        for (const auto& subnode : body.subnodes)
            if (subnode.active) positions.emplace(subnode.id,subnode.preciseLocalCoord);
    }
    for (const auto& step : steps) {
        double displacement = -1.;
        if (step.success || step.exitFlag > 0) {
            for (const auto& [id, p] : step.formFindingResult.solvedSubnodeCoords) {
                if (const auto it = positions.find(id); it!=positions.end())
                    displacement = std::max(displacement, (p - it->second).norm());
            }
        }
        curve.points << (displacement >= 0. ? QPointF(x(step), displacement) : PlaybackCurve::missing());
    }
    return curve;
}
} // namespace

PlaybackCurve overviewCurve(const analysis::AnalysisTask& task) {
    const QString time = txt("时间 (s)", "Time (s)");
    if (task.typeKey == "dynamic" && !task.dynamicResult.steps.empty()
        && task.dynamicResult.steps.size() == task.staticResult.steps.size()) {
        PlaybackCurve curve{txt("整体动能", "Kinetic energy"), time, txt("动能 (J)", "Energy (J)")};
        curve.points.reserve(task.dynamicResult.steps.size());
        for (const auto& s : task.dynamicResult.steps) curve.points << QPointF(s.time, s.kineticEnergy);
        return curve;
    }
    if (task.typeKey == "drivensimulation") {
        const auto& result = task.drivenResult;
        const bool timed = !result.steps.empty() && result.steps.front().time >= 0.;
        const QString label = timed ? time : txt("驱动步", "Step");
        const auto x = [timed](const auto& step) { return timed ? step.time : double(step.index); };
        auto curve = displacementEnvelope(result.steps, result.baseModel, label, x);
        if (std::none_of(curve.points.cbegin(), curve.points.cend(), PlaybackCurve::valid)
            && result.driverMode != "air") {
            curve.title = txt("驱动目标", "Drive target");
            curve.yLabel = result.driverMode == "support" ? "Δu (m)" : "ΔL (m)";
            curve.points.clear();
            for (const auto& s : result.steps)
                curve.points << (s.success || s.exitFlag > 0 ? QPointF(x(s), s.targetDelta) : PlaybackCurve::missing());
        }
        return curve;
    }
    return displacementEnvelope(task.staticResult.steps, task.staticResult.referenceModel,
                                task.typeKey == "dynamic" ? time : txt("荷载系数", "Load factor"),
                                [](const auto& step) { return step.loadFactor; });
}

PlaybackCurve forcePlaybackCurve(const analysis::AnalysisTask& task, const QJsonObject& result, QString title) {
    const auto rows = result.value("rows").toArray();
    auto columns = result.value(isEnglish() ? "columnsEn" : "columns").toArray();
    if (columns.empty()) columns = result.value("columns").toArray();
    if (rows.empty() || columns.size()<3) return {};
    PlaybackCurve curve;
    curve.title = title.isEmpty() ? txt("荷载–位移", "Force–displacement") : std::move(title);
    curve.xLabel = columns.at(0).toString();
    curve.yLabel = columns.at(1).toString();
    curve.alternateLabel = columns.at(2).toString();
    // fd::curve returns successful frames only, retaining result-vector order.
    // Preserve holes even when displayable solver exit codes differ from success.
    int row=0;
    const auto copy = [&](const auto& steps) {
        curve.points.reserve(steps.size());
        curve.alternateX.reserve(steps.size());
        for (const auto& step : steps) {
            if (!step.success) {
                curve.points << PlaybackCurve::missing();
                curve.alternateX << PlaybackCurve::missing().x();
                continue;
            }
            if (row>=rows.size()) return false;
            const auto r = rows.at(row++).toArray();
            if (r.size()!=4 || r.at(3).toInt()!=step.index) return false;
            curve.points << QPointF(r.at(0).toDouble(),r.at(1).toDouble());
            curve.alternateX << r.at(2).toDouble();
        }
        return row==rows.size();
    };
    const bool ok = task.typeKey=="drivensimulation" ? copy(task.drivenResult.steps) : copy(task.staticResult.steps);
    return ok ? curve : PlaybackCurve{};
}

bool swapPlaybackAxis(PlaybackCurve& curve) {
    if (curve.alternateX.empty() || curve.alternateX.size()!=curve.points.size()) return false;
    for (int i=0; i<curve.points.size(); ++i) std::swap(curve.points[i].rx(),curve.alternateX[i]);
    std::swap(curve.xLabel,curve.alternateLabel);
    return true;
}

namespace {
class CurveOverlay final : public QWidget {
    QPointer<QWidget> panel_;
    QToolButton *toggle_ = nullptr, *menuButton_ = nullptr, *close_ = nullptr;
    int taskId_ = -1, count_ = 0, frame_ = -1;
    const void* identity_ = nullptr; // Comparison only. Never dereference a borrowed task.
    QString type_;
    double fraction_ = 0.;
    PlaybackCurve curve_;
    std::function<void(CurveSelection)> choose_;
    QPixmap background_;
    QRectF graph_;
    double xmin_, xmax_, ymin_, ymax_;
    QPoint dragOffset_;
    QPointF anchor_{0., 1.};
    bool dragging_ = false;

    QPointF map(QPointF p) const {
        return {graph_.left() + graph_.width() * ((p.x()-xmin_) / (xmax_-xmin_)),
                graph_.bottom() - graph_.height() * ((p.y()-ymin_) / (ymax_-ymin_))};
    }

    void choose(CurveSelection mode) {
        if (choose_) {
            // Selection may change the tree, re-entering sync() while the dialog runs.
            const auto callback = choose_;
            callback(mode);
        }
    }

    void createMenu() {
        auto* menu = new QMenu(menuButton_);
        menuButton_->setMenu(menu);
        connect(menu, &QMenu::aboutToShow, this, [this, menu] {
            menu->clear();
            const bool dynamic = type_ == "dynamic";
            auto* response = menu->addAction(dynamic ? txt("时程响应…","Time history…")
                                                      : txt("响应曲线…","Response curve…"));
            response->setObjectName("playbackResponse");
            connect(response, &QAction::triggered, this, [this] { choose(CurveSelection::Response); });
            if (dynamic) {
                auto* internal = menu->addAction(txt("位移 / 内力时程…","Displacement / internal force…"));
                connect(internal, &QAction::triggered, this, [this] { choose(CurveSelection::Internal); });
            }
            auto* force = menu->addAction(txt("荷载–位移…","Force–displacement…"));
            force->setObjectName("playbackForceDisplacement");
            connect(force, &QAction::triggered, this, [this] { choose(CurveSelection::ForceDisplacement); });
            auto* overview = menu->addAction(txt("默认曲线","Default curve"));
            connect(overview, &QAction::triggered, this, [this] { choose(CurveSelection::Overview); });
            if (!curve_.alternateX.empty()) {
                menu->addSeparator();
                auto* swap = menu->addAction(txt("横轴  ", "X axis  ") + curve_.alternateLabel);
                swap->setObjectName("playbackSwapAxis");
                connect(swap, &QAction::triggered, this, [this] {
                    if (!swapPlaybackAxis(curve_)) return;
                    background_ = {};
                    updateSample();
                });
            }
        });
    }

    void updateSample() {
        const QPointF point = curve_.sample(frame_, fraction_);
        setProperty("resultFrame", frame_);
        setProperty("sampleValid", PlaybackCurve::valid(point));
        setProperty("sample", point);
        update();
    }

    void place() {
        if (!panel_ || !parentWidget()) return;
        auto* host = parentWidget();
        const int maxWidth = std::max(1, host->width()-24);
        const int maxHeight = std::max(1, host->height()-panel_->height()-32);
        resize(std::min(maxWidth, std::clamp(host->width()/3, dp(330), dp(445))),
               std::min(maxHeight, std::clamp(host->height()/3, dp(194), dp(240))));
        move(12+qRound(anchor_.x()*(maxWidth-width())), 12+qRound(anchor_.y()*(maxHeight-height())));
        raise();
    }

    bool eventFilter(QObject* watched, QEvent* event) override {
        if ((watched == parentWidget() || watched == panel_) && event->type() == QEvent::Resize) place();
        return QWidget::eventFilter(watched, event);
    }

    void mousePressEvent(QMouseEvent* e) override {
        if (!panel_ || e->button() != Qt::LeftButton) return;
        dragging_ = true;
        dragOffset_ = e->position().toPoint();
        setCursor(Qt::ClosedHandCursor);
    }
    void mouseReleaseEvent(QMouseEvent*) override {
        if (!panel_) return;
        dragging_ = false;
        setCursor(Qt::OpenHandCursor);
    }
    void mouseMoveEvent(QMouseEvent* e) override {
        if (!dragging_ || !panel_) return;
        const auto pos = parentWidget()->mapFromGlobal(e->globalPosition().toPoint()) - dragOffset_ - QPoint(12,12);
        anchor_ = {std::clamp(double(pos.x()) / std::max(1, parentWidget()->width()-24-width()), 0., 1.),
                   std::clamp(double(pos.y()) / std::max(1, parentWidget()->height()-panel_->height()-32-height()), 0., 1.)};
        place();
    }
    void resizeEvent(QResizeEvent*) override {
        background_ = {};
        if (!close_) return;
        close_->move(width()-close_->width()-dp(6), dp(4));
        menuButton_->move(close_->x()-menuButton_->width()-dp(3), dp(4));
    }

    void updateBounds() {
        xmin_ = ymin_ = std::numeric_limits<double>::infinity();
        xmax_ = ymax_ = -xmin_;
        for (const auto* series : {&curve_.points, &curve_.reference}) {
            for (const auto& p : std::as_const(*series)) if (PlaybackCurve::valid(p)) {
                xmin_ = std::min(xmin_,p.x()); xmax_ = std::max(xmax_,p.x());
                ymin_ = std::min(ymin_,p.y()); ymax_ = std::max(ymax_,p.y());
            }
        }
        const auto pad = [](double& lo, double& hi) {
            if (lo == hi) {
                const double d = lo == 0. ? 1. : std::abs(lo)*.1;
                lo -= d; hi += d;
            }
        };
        pad(xmin_,xmax_); pad(ymin_,ymax_);
    }

    void drawBase(QPainter& p, bool exporting) {
        p.setRenderHint(QPainter::Antialiasing);
        p.setPen(QColor("#425a70"));
        p.setBrush(QColor(18,29,42,238));
        p.drawRoundedRect(QRectF(rect()).adjusted(.5,.5,-.5,-.5),dp(9),dp(9));
        QFont f = font();
        f.setPixelSize(dp(13)); f.setBold(true);
        p.setFont(f);
        p.setPen(QColor("#e3eff8"));
        const QRect title(dp(12),dp(4), (exporting ? width() : menuButton_->x())-dp(20),dp(24));
        p.drawText(title, Qt::AlignVCenter | Qt::AlignLeft,
                   p.fontMetrics().elidedText(curve_.title,Qt::ElideRight,title.width()));

        f.setPixelSize(dp(11)); f.setBold(false); p.setFont(f);
        const int margin = std::max(p.fontMetrics().horizontalAdvance(number(ymin_,3)),
                                    p.fontMetrics().horizontalAdvance(number(ymax_,3))) + dp(18);
        graph_ = QRectF(rect()).adjusted(margin,dp(62),-dp(18),-dp(29));
        if (graph_.width() <= 1 || graph_.height() <= 1) return;
        for (int i=0; i<=4; ++i) {
            const double tx=i/4.;
            const double px=graph_.left()+tx*graph_.width(), py=graph_.bottom()-tx*graph_.height();
            p.setPen(QColor("#304559"));
            p.drawLine(QPointF(px,graph_.top()), QPointF(px,graph_.bottom()));
            p.drawLine(QPointF(graph_.left(),py), QPointF(graph_.right(),py));
            p.setPen(QColor("#abc0d4"));
            if (i%2==0) {
                p.drawText(QRectF(dp(2),py-dp(10),margin-dp(9),dp(20)), Qt::AlignVCenter|Qt::AlignRight,
                           number(std::lerp(ymin_,ymax_,tx),3));
                p.drawText(QRectF(i==4 ? px-dp(70) : px-dp(36),graph_.bottom()+dp(3),dp(72),dp(20)),
                           Qt::AlignVCenter | (i==4 ? Qt::AlignRight : Qt::AlignHCenter),
                           number(std::lerp(xmin_,xmax_,tx),3));
            }
        }
        const auto line = [&](const QPolygonF& data, const QPen& pen) {
            QPainterPath path;
            bool start=true;
            for (auto point : data) {
                if (!PlaybackCurve::valid(point)) { start=true; continue; }
                if (start) path.moveTo(map(point));
                else path.lineTo(map(point));
                start=false;
            }
            p.setPen(pen);
            p.setBrush(Qt::NoBrush);
            p.drawPath(path);
        };
        if (!curve_.reference.isEmpty()) line(curve_.reference,QPen(QColor("#e39c53"),dp(1),Qt::DashLine));
        line(curve_.points,QPen(QColor("#4cdac7"),1.7*dp(1),Qt::SolidLine,Qt::RoundCap,Qt::RoundJoin));
    }

    void drawSample(QPainter& p) const {
        p.setRenderHint(QPainter::Antialiasing);
        auto point = curve_.sample(frame_,fraction_);
        const bool valid = PlaybackCurve::valid(point);
        QFont f = font(); f.setPixelSize(dp(12)); p.setFont(f);
        const auto draw = [&](int x, const QString& label, double v, QColor c) {
            const QRect area(x,dp(30),width()/2-dp(14),dp(20));
            p.setPen(c);
            const auto value=valid ? number(v,5) : QStringLiteral("—");
            const int space = area.width()-p.fontMetrics().horizontalAdvance("  "+value);
            p.drawText(area,Qt::AlignVCenter | Qt::AlignLeft,
                       p.fontMetrics().elidedText(label,Qt::ElideMiddle,space)+"  "+value);
        };
        draw(dp(12),curve_.xLabel,point.x(),QColor("#c6d7e8"));
        draw(width()/2+dp(1),curve_.yLabel,point.y(),QColor("#ffdb78"));
        if (!valid || graph_.width()<=1 || graph_.height()<=1) return;
        const auto at = map(point);
        p.setPen(QPen(QColor(255,220,119,155),1.,Qt::DashLine));
        p.drawLine(QPointF(at.x(),graph_.bottom()),at);
        p.drawLine(QPointF(graph_.left(),at.y()),at);
        p.setPen(Qt::NoPen);
        p.setBrush(QColor(255,212,80,53));
        p.drawEllipse(at,dp(9),dp(9));
        p.setPen(QPen(QColor("#172537"),dp(2)));
        p.setBrush(QColor("#ffd35c"));
        p.drawEllipse(at,dp(5),dp(5));
    }
    void paintEvent(QPaintEvent*) override {
        if (curve_.points.empty()) return;
        if (background_.isNull() || background_.devicePixelRatio() != devicePixelRatioF()) {
            background_ = QPixmap(size()*devicePixelRatioF());
            background_.setDevicePixelRatio(devicePixelRatioF());
            background_.fill(Qt::transparent);
            QPainter painter(&background_);
            drawBase(painter,!panel_);
        }
        QPainter painter(this);
        painter.drawPixmap(0,0,background_);
        drawSample(painter);
    }
public:
    static PlaybackPreview preview(QWidget* parent) {
        auto* chart = new CurveOverlay(parent, true);
        const auto ptr = QPointer<CurveOverlay>(chart);
        return {chart, [ptr](PlaybackCurve curve) {
            if (!ptr) return;
            ptr->curve_ = std::move(curve);
            if (!ptr->curve_.points.empty()) ptr->updateBounds();
            ptr->background_ = {};
            ptr->updateSample();
        }, [ptr](int frame) {
            if (!ptr) return;
            ptr->frame_ = frame;
            ptr->updateSample();
        }};
    }
    explicit CurveOverlay(QWidget* panel, bool previewOnly = false)
        : QWidget(previewOnly ? panel : panel->parentWidget()), panel_(previewOnly ? nullptr : panel) {
        if (previewOnly) {
            setMinimumHeight(dp(170));
            setObjectName("responseCurvePreview");
            return;
        }
        hide();
        setObjectName("viewportPlaybackCurve");
        setCursor(Qt::OpenHandCursor);
        toggle_ = new QToolButton(panel);
        toggle_->setObjectName("viewportCurveButton");
        toggle_->setText(txt("曲线","Plot"));
        toggle_->setCheckable(true);
        toggle_->setToolTip(txt("显示与动画同步的曲线","Show a curve synchronized with playback"));
        toggle_->setFixedSize(dps(46,27));
        toggle_->setStyleSheet("QToolButton{background:#213244;border:1px solid #486078;border-radius:5px;color:#d6e8fd;}"
                               "QToolButton:hover{background:#2d4f77;}QToolButton:checked{background:#2767be;color:white;}");
        panel->layout()->addWidget(toggle_);
        menuButton_ = new QToolButton(this);
        menuButton_->setObjectName("playbackCurveMenu");
        menuButton_->setFixedSize(dps(72,24));
        menuButton_->setText(txt("切换 ▾", "Curve ▾"));
        menuButton_->setPopupMode(QToolButton::InstantPopup);
        createMenu();
        close_ = new QToolButton(this);
        close_->setObjectName("closePlaybackCurve");
        close_->setText(QString::fromUtf8("×"));
        close_->setFixedSize(dps(24,24));
        for (auto* b : {menuButton_, close_}) {
            b->setCursor(Qt::PointingHandCursor);
            b->setStyleSheet("QToolButton{border:0;background:#273b50;color:#d9ebfb;border-radius:4px;}"
                             "QToolButton:hover{background:#365b7d;}QToolButton::menu-indicator{image:none;}");
        }
        connect(close_, &QToolButton::clicked, this, [this] { toggle_->setChecked(false); });
        connect(toggle_, &QToolButton::toggled, this, [this](bool checked) {
            if (!checked) { hide(); return; }
            if (curve_.points.empty()) choose(CurveSelection::Overview);
            if (curve_.points.empty()) toggle_->setChecked(false);
            else { show(); place(); }
        });
        parentWidget()->installEventFilter(this);
        panel->installEventFilter(this);
    }

    void sync(const analysis::AnalysisTask* task, int frame, double fraction,
              const std::function<void(CurveSelection)>& callback) {
        const bool driven = task && task->typeKey=="drivensimulation";
        const void* data = !task ? nullptr : driven ? static_cast<const void*>(task->drivenResult.steps.data())
                                                     : static_cast<const void*>(task->staticResult.steps.data());
        const int count = !task ? 0 : int(driven ? task->drivenResult.steps.size() : task->staticResult.steps.size());
        if (!task || task->id!=taskId_ || task->typeKey!=type_ || identity_!=data || count!=count_) {
            toggle_->setChecked(false);
            hide();
            curve_ = {};
            background_ = {};
            taskId_ = task ? task->id : -1;
            type_ = task ? task->typeKey : QString();
            identity_ = data; count_=count;
            setProperty("sampleValid",false);
            setProperty("sample",QVariant{});
            setProperty("resultFrame",-1);
        }
        choose_ = callback;
        frame_ = frame;
        fraction_ = fraction;
        if (toggle_->isChecked()) updateSample();
    }

    bool matches(int taskId) const { return taskId_==taskId && count_>0; }

    void disable() { toggle_->setChecked(false); }

    QJsonObject state() const {
        const bool visible = !isHidden() && panel_ && !panel_->isHidden();
        const auto point = curve_.sample(frame_,fraction_);
        const bool valid = visible && PlaybackCurve::valid(point);
        QJsonObject out{{"visible",visible},{"title",curve_.title},{"xLabel",curve_.xLabel},{"yLabel",curve_.yLabel},
                        {"frame",frame_+1},{"fraction",fraction_},{"sampleValid",valid}};
        if (valid) { out["x"]=point.x(); out["y"]=point.y(); }
        return out;
    }

    void install(PlaybackCurve curve) {
        if (curve.points.size()!=count_ || (!curve.alternateX.isEmpty() && curve.alternateX.size()!=count_) ||
            std::none_of(curve.points.cbegin(), curve.points.cend(), PlaybackCurve::valid)) return;
        curve_ = std::move(curve);
        updateBounds();
        background_ = {};
        setToolTip(curve_.title + "\n" + curve_.xLabel + "  ·  " + curve_.yLabel
                   + (curve_.reference.empty() ? QString() : txt("\n虚线为指令值","\nDashed: command")));
        updateSample();
        toggle_->setChecked(true);
        show();
        place();
    }

    void paintOn(QImage& image) {
        if (isHidden() || !panel_ || panel_->isHidden() || image.isNull()) return;
        QPainter p(&image);
        const QSizeF size = image.deviceIndependentSize();
        const double scale = std::min(size.width()*.38/width(),size.height()*.4/height());
        const double margin = std::min(size.width(), size.height())*.022;
        p.translate(margin+anchor_.x()*(size.width()-2*margin-width()*scale),
                    margin+anchor_.y()*(size.height()-2*margin-height()*scale));
        p.scale(scale,scale);
        drawBase(p,true);
        drawSample(p);
    }
};

CurveOverlay* overlay(QWidget* panel) {
    if (!panel || !panel->parentWidget()) return nullptr;
    return static_cast<CurveOverlay*>(panel->parentWidget()->findChild<QWidget*>("viewportPlaybackCurve",Qt::FindDirectChildrenOnly));
}
} // namespace

PlaybackPreview createPlaybackPreview(QWidget* parent) {
    return CurveOverlay::preview(parent);
}

void syncPlaybackCurve(QWidget* panel, const analysis::AnalysisTask* task, int frame, double fraction,
                       const std::function<void(CurveSelection)>& choose) {
    auto* chart = overlay(panel);
    if (!chart && task && panel && panel->layout()) chart = new CurveOverlay(panel);
    if (chart) chart->sync(task,frame,fraction,choose);
}

void pinPlaybackCurve(QWidget* panel, QTreeWidget* tree, int taskId, PlaybackCurve curve) {
    if (curve.points.empty()) return;
    auto* chart = overlay(panel);
    using namespace gt::mainwindow_tasks;
    const auto* item = tree ? tree->currentItem() : nullptr;
    const auto preview = item ? item->data(0,kTaskPreviewKindRole).toString() : QString();
    const bool onFrame = preview.endsWith("_animation") || preview.startsWith("driven_step_")
                        || preview.startsWith("static_step_");
    if (tree && (!onFrame || !chart || !chart->matches(taskId))) {
        for (QTreeWidgetItemIterator it(tree); *it; ++it) {
            if ((*it)->data(0,kTaskIdRole).toInt()!=taskId) continue;
            const auto kind = (*it)->data(0,kTaskPreviewKindRole).toString();
            if (kind!="driven_animation" && kind!="static_animation") continue;
            tree->setCurrentItem(*it,0,QItemSelectionModel::ClearAndSelect);
            tree->scrollToItem(*it);
            break;
        }
        chart=overlay(panel);
    }
    if (chart && chart->matches(taskId)) chart->install(std::move(curve));
}

QJsonObject playbackCurveState(QWidget* panel) {
    if (auto* chart=overlay(panel)) return chart->state();
    return {{"visible",false},{"sampleValid",false}};
}

void hidePlaybackCurve(QWidget* panel) {
    if (auto* chart=overlay(panel)) chart->disable();
}

void paintPlaybackCurve(QWidget* panel, QImage& image) {
    if (auto* chart=overlay(panel)) chart->paintOn(image);
}

} // namespace gt::ui
