#include <QCoreApplication>
#include "construction/ConstructionMemberCurveDialog.h"
#include "model/GuiModel.h"
#include "ui/UiScale.h"

#include <QComboBox>
#include <QCompleter>
#include <QDialogButtonBox>
#include <QHeaderView>
#include <QLabel>
#include <QMouseEvent>
#include <QPainter>
#include <QPainterPath>
#include <QPushButton>
#include <QSignalBlocker>
#include <QTableWidget>
#include <QToolTip>
#include <QVBoxLayout>
#include <algorithm>
#include <cmath>
#include <limits>

namespace gt::construction {
namespace {
constexpr double missing = std::numeric_limits<double>::quiet_NaN();
QString number(double value) { return QString::number(value, 'g', 7); }
QString frameName(const ConstructionFrame& frame) {
    return frame.stageIndex < 0 ? QStringLiteral("初始状态") : frame.substepCount > 1
        ? QStringLiteral("%1 · %2/%3").arg(frame.stageName).arg(frame.substepIndex).arg(frame.substepCount)
        : frame.stageName;
}
bool installed(const ConstructionFrame& frame, const QString& key) {
    if (!frame.inputModel) return false;
    const int id = key.section(':', 1).toInt();
    if (key.startsWith(QStringLiteral("beam:"))) {
        const auto* beam = frame.inputModel->findBeamElement(id);
        return beam && beam->enabled;
    }
    return frame.inputModel->findElement(id) != nullptr;
}
double forceValue(const ConstructionFrame& frame, const QString& key, int component) {
    if (!installed(frame, key)) return missing;
    const int id = key.section(':', 1).toInt();
    if (key.startsWith(QStringLiteral("beam:"))) {
        if (component == 0) {
            for (size_t i = 0; i < frame.result.tables.beamElementRecords.size() && i < frame.result.beamElementForces.size(); ++i)
                if (frame.result.tables.beamElementRecords[i].id == id) return frame.result.beamElementForces[i];
        } else for (const auto& moment : frame.result.beamEndMoments) if (moment.id == id) {
            switch (component) {
            case 1: return moment.startMy;
            case 2: return moment.endMy;
            case 3: return moment.startMz;
            case 4: return moment.endMz;
            }
        }
    } else {
        if (component == 0) {
            for (size_t i = 0; i < frame.result.tables.modelElementIds.size() && i < frame.result.elementForces.size(); ++i)
                if (frame.result.tables.modelElementIds[i] == id) return frame.result.elementForces[i];
        } else {
            const auto segments = frame.result.elementSegmentForces.find(id);
            if (segments != frame.result.elementSegmentForces.end() && component <= static_cast<int>(segments->second.size()))
                return segments->second[component - 1];
        }
    }
    return missing;
}

class ConstructionCurvePlot final : public QWidget {
public:
    QVector<double> values;
    QStringList labels, ticks, events;
    QString title, unit;
    QColor color;
    int selectedFrame = 0;
    std::function<void(int)> navigate;
    explicit ConstructionCurvePlot(QWidget* parent) : QWidget(parent) {
        setMinimumHeight(gt::ui::dp(190));
        setMouseTracking(true);
        setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
    }
    QRectF plotRect() const { return QRectF(rect()).adjusted(gt::ui::dp(90), gt::ui::dp(36), -gt::ui::dp(25), -gt::ui::dp(53)); }
    qreal x(int frame) const { const auto area=plotRect(); return values.size() <= 1 ? area.center().x() : area.left() + frame * area.width() / (values.size()-1); }
    int frameAt(qreal pixel) const {
        const auto area=plotRect();
        return std::clamp(qRound((pixel-area.left()) / std::max(1.0,area.width()) * (values.size()-1)), 0, std::max(0,static_cast<int>(values.size())-1));
    }
protected:
    void paintEvent(QPaintEvent*) override {
        QPainter painter(this); painter.setRenderHint(QPainter::Antialiasing);
        painter.fillRect(rect(),QColor(QStringLiteral("#1b222a")));
        const auto area=plotRect();
        painter.setPen(QColor(QStringLiteral("#dce5ee")));
        painter.drawText(QRectF(gt::ui::dp(14),gt::ui::dp(5),width()-gt::ui::dp(28),gt::ui::dp(25)),title + QStringLiteral(" (%1)").arg(unit));
        double low=0.0,high=0.0; bool hasData=false;
        for (double value:values) if (std::isfinite(value)) { low=std::min(low,value); high=std::max(high,value); hasData=true; }
        double padding=std::max(1e-12,(high-low)*.08);
        if (high==low) padding=std::max(1e-9,std::abs(high)*.1);
        low-=padding; high+=padding;
        auto y=[&](double value){return area.bottom()-(value-low)/(high-low)*area.height();};
        for(int tick=0;tick<=4;++tick) {
            const double value=low+(high-low)*tick/4;
            const qreal row=y(value);
            painter.setPen(QColor(QStringLiteral("#303b47"))); painter.drawLine(QPointF(area.left(),row),QPointF(area.right(),row));
            painter.setPen(QColor(QStringLiteral("#8e9daa")));
            painter.drawText(QRectF(0,row-gt::ui::dp(10),area.left()-gt::ui::dp(8),gt::ui::dp(20)),Qt::AlignRight|Qt::AlignVCenter,number(value));
        }
        const int stride=std::max(1,qCeil(values.size()/7.0));
        for(int frame=0;frame<values.size();++frame) {
            const qreal column=x(frame);
            if (!events.value(frame).isEmpty()) {
                painter.setPen(QPen(events[frame]==QStringLiteral("安装")?QColor("#51d6a5"):QColor("#f07178"),1,Qt::DashLine));
                painter.drawLine(QPointF(column,area.top()),QPointF(column,area.bottom()));
            }
            if(frame%stride==0 || frame==values.size()-1) {
                painter.setPen(QColor("#8e9daa"));
                painter.drawText(QRectF(column-gt::ui::dp(36),area.bottom()+gt::ui::dp(7),gt::ui::dp(72),gt::ui::dp(20)),Qt::AlignCenter,ticks.value(frame));
            }
        }
        painter.drawText(QRectF(area.left(),area.bottom()+gt::ui::dp(30),area.width(),gt::ui::dp(20)),Qt::AlignCenter,QCoreApplication::translate("CGCS", "施工阶段 / 子步"));
        if (!hasData) { painter.drawText(area,Qt::AlignCenter,QCoreApplication::translate("CGCS", "该对象没有此项结果")); return; }
        painter.save(); painter.setClipRect(area.adjusted(-3,-3,3,3));
        QPainterPath curve; bool connected=false;
        for (int frame=0;frame<values.size();++frame) {
            if (!std::isfinite(values[frame])) { connected=false; continue; }
            const QPointF point(x(frame),y(values[frame]));
            if(connected) curve.lineTo(point); else curve.moveTo(point);
            connected=true;
        }
        painter.setPen(QPen(color,gt::ui::dp(2))); painter.drawPath(curve);
        painter.setBrush(color);
        for(int frame=0;frame<values.size();++frame) if(std::isfinite(values[frame])) painter.drawEllipse(QPointF(x(frame),y(values[frame])),2.5,2.5);
        if(selectedFrame>=0 && selectedFrame<values.size()) {
            painter.setPen(QPen(QColor("#dae4ef"),1,Qt::DotLine));
            painter.drawLine(QPointF(x(selectedFrame),area.top()),QPointF(x(selectedFrame),area.bottom()));
        }
        painter.restore();
    }
    void mouseMoveEvent(QMouseEvent* event) override {
        if(values.isEmpty() || !plotRect().contains(event->position())) return;
        const int frame=frameAt(event->position().x());
        const QString value=std::isfinite(values[frame])?number(values[frame])+QStringLiteral(" ")+unit:QStringLiteral("未安装 / 已拆除，或无此项结果");
        QToolTip::showText(event->globalPosition().toPoint(),QCoreApplication::translate("CGCS", "帧 %1 · %2\n%3%4").arg(frame+1).arg(labels.value(frame),value,
            events.value(frame).isEmpty()?QString():QStringLiteral("\n")+events[frame]),this);
    }
    void mousePressEvent(QMouseEvent* event) override {
        if(event->button()==Qt::LeftButton && !values.isEmpty() && plotRect().contains(event->position()) && navigate) navigate(frameAt(event->position().x()));
    }
};
}

ConstructionMemberCurveDialog::ConstructionMemberCurveDialog(const gt::model::GuiModel& baseline,
        const ConstructionRunResult& result, const QString& selectedMember, int selectedFrame,
        std::function<void(int)> navigate, QWidget* parent) : QDialog(parent) {
    setObjectName(QStringLiteral("constructionMemberCurvesDialog"));
    setWindowTitle(QCoreApplication::translate("CGCS", "响应曲线 · 施工过程"));
    resize(gt::ui::dp(980), gt::ui::dp(620));
    auto* layout = new QVBoxLayout(this);
    auto* selectors = new QHBoxLayout;
    auto* members = new QComboBox(this);
    members->setObjectName(QStringLiteral("constructionCurveMember"));
    members->setMinimumWidth(gt::ui::dp(300));
    members->setEditable(true);
    members->setInsertPolicy(QComboBox::NoInsert);
    for (const auto& element : baseline.elements())
        members->addItem(QStringLiteral("element:%1 · %2").arg(element.id).arg(element.name), QStringLiteral("element:%1").arg(element.id));
    for (const auto& beam : baseline.beamElements())
        members->addItem(QStringLiteral("beam:%1 · %2").arg(beam.id).arg(beam.name), QStringLiteral("beam:%1").arg(beam.id));
    for (const auto& owner : baseline.generalizedNodes())
        for (const auto& node : owner.subnodes)
            if (node.active) members->addItem(QCoreApplication::translate("CGCS", "节点 %1 · %2").arg(node.id).arg(node.name), QStringLiteral("node:%1").arg(node.id));
    members->completer()->setFilterMode(Qt::MatchContains);
    members->completer()->setCaseSensitivity(Qt::CaseInsensitive);
    const int selected = members->findData(selectedMember);
    if (selected >= 0) members->setCurrentIndex(selected);
    selectors->addWidget(new QLabel(QCoreApplication::translate("CGCS", "对象"), this));
    selectors->addWidget(members, 1);
    auto* dataButton = new QPushButton(QCoreApplication::translate("CGCS", "数据"), this);
    dataButton->setObjectName(QStringLiteral("constructionCurveShowData"));
    dataButton->setCheckable(true);
    selectors->addWidget(dataButton);
    layout->addLayout(selectors);

    auto* controls = new QHBoxLayout;
    auto* quantity = new QComboBox(this);
    quantity->setObjectName(QStringLiteral("constructionCurveQuantity"));
    auto* force = new QComboBox(this);
    force->setObjectName(QStringLiteral("constructionCurveForceMetric"));
    auto* location = new QComboBox(this);
    location->setObjectName(QStringLiteral("constructionCurveLocation"));
    auto* component = new QComboBox(this);
    component->setObjectName(QStringLiteral("constructionCurveDisplacementMetric"));
    component->addItems({QStringLiteral("|u|"), QStringLiteral("Ux"), QStringLiteral("Uy"), QStringLiteral("Uz")});
    controls->addWidget(new QLabel(QCoreApplication::translate("CGCS", "结果"), this));
    for (auto* selector : {quantity, force, location, component}) controls->addWidget(selector);
    controls->addStretch();
    layout->addLayout(controls);
    auto* plot = new ConstructionCurvePlot(this);
    plot->setObjectName(QStringLiteral("constructionResponseCurve"));
    layout->addWidget(plot, 1);
    auto* data = new QTableWidget(0, 4, this);
    data->setObjectName(QStringLiteral("constructionCurveData"));
    data->setHorizontalHeaderLabels({QStringLiteral("帧"), QStringLiteral("阶段 / 子步"), QStringLiteral("安装状态"), QStringLiteral("结果")});
    data->setEditTriggers(QAbstractItemView::NoEditTriggers);
    data->verticalHeader()->hide();
    data->horizontalHeader()->setSectionResizeMode(QHeaderView::ResizeToContents);
    data->horizontalHeader()->setStretchLastSection(true);
    data->hide();
    layout->addWidget(data, 1);
    auto* legend = new QLabel(this);
    layout->addWidget(legend);
    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Close, this);
    connect(buttons, &QDialogButtonBox::rejected, this, &QDialog::reject);
    layout->addWidget(buttons);

    auto refresh = [=, &baseline, &result]() {
        const QString key = members->currentData().toString();
        const int id = key.section(':', 1).toInt();
        const bool nodeTarget = key.startsWith(QStringLiteral("node:"));
        const bool beam = key.startsWith(QStringLiteral("beam:"));
        const bool displacement = quantity->currentData().toInt() == 1;
        const bool maximum = !nodeTarget && location->currentData().toInt() == -1;
        force->setVisible(!displacement);
        location->setVisible(displacement && !nodeTarget);
        component->setVisible(displacement);
        component->setEnabled(!maximum);
        if (maximum) { const QSignalBlocker blocker(component); component->setCurrentIndex(0); }
        std::vector<int> nodes;
        if (nodeTarget) nodes = {id};
        else if (beam) {
            if (const auto* element = baseline.findBeamElement(id)) nodes = {element->startSubnodeId, element->endSubnodeId};
        } else if (const auto* element = baseline.findElement(id)) nodes = element->subnodeIds;
        plot->values.clear(); plot->labels.clear(); plot->ticks.clear(); plot->events.clear();
        const QString metric = displacement ? (nodeTarget ? component->currentText() : location->currentText() + QStringLiteral(" · ") + component->currentText()) : force->currentText();
        plot->title = (nodeTarget ? QCoreApplication::translate("CGCS", "节点 %1").arg(id) : key) + QStringLiteral(" · ") + metric;
        plot->unit = displacement ? QStringLiteral("m") : beam && force->currentData().toInt() > 0 ? QStringLiteral("N·m") : QStringLiteral("N");
        plot->color = QColor(displacement ? "#66b5ff" : "#f6b654");
        data->setRowCount(static_cast<int>(result.frames.size()));
        data->horizontalHeaderItem(2)->setText(nodeTarget ? QCoreApplication::translate("CGCS", "结果状态") : QCoreApplication::translate("CGCS", "安装状态"));
        data->horizontalHeaderItem(3)->setText(metric + QStringLiteral(" (%1)").arg(plot->unit));
        legend->setText(nodeTarget ? QCoreApplication::translate("CGCS", "点击曲线可定位绘图区中的施工帧")
            : QCoreApplication::translate("CGCS", "绿虚线：安装   红虚线：拆除   点击曲线可定位绘图区中的施工帧"));
        bool prior = false;
        for (int frameIndex = 0; frameIndex < static_cast<int>(result.frames.size()); ++frameIndex) {
            const auto& frame = result.frames[frameIndex];
            const bool active = !nodeTarget && installed(frame, key);
            double value = missing;
            if (!displacement) value = forceValue(frame, key, force->currentData().toInt());
            else if (nodeTarget || active) for (int node : nodes) {
                if (!nodeTarget && !maximum && node != location->currentData().toInt()) continue;
                const auto solved = frame.result.solvedSubnodeCoords.find(node);
                const auto* reference = baseline.findSubnode(node);
                if (solved == frame.result.solvedSubnodeCoords.end() || !reference) continue;
                const auto delta = solved->second - reference->preciseLocalCoord;
                const double response = component->currentIndex() == 0 ? delta.norm() : delta[component->currentIndex() - 1];
                if (nodeTarget || !maximum) { value = response; break; }
                if (!std::isfinite(value) || response > value) value = response;
            }
            plot->values.push_back(value);
            plot->labels.push_back(frameName(frame));
            plot->ticks.push_back(frame.stageIndex < 0 ? QStringLiteral("初始") : frame.substepCount > 1
                ? QStringLiteral("%1 / %2").arg(frame.stageIndex + 1).arg(frame.substepIndex) : QString::number(frame.stageIndex + 1));
            plot->events.push_back(!nodeTarget && frameIndex > 0 && active != prior ? (active ? QStringLiteral("安装") : QStringLiteral("拆除")) : QString());
            prior = active;
            const QString status = nodeTarget ? (std::isfinite(value) ? QStringLiteral("有结果") : QStringLiteral("无结果"))
                : active ? QStringLiteral("已安装") : QStringLiteral("未安装 / 已拆除");
            const QStringList cells{QString::number(frameIndex + 1), frameName(frame), status, std::isfinite(value) ? number(value) : QStringLiteral("—")};
            for (int column = 0; column < cells.size(); ++column) data->setItem(frameIndex, column, new QTableWidgetItem(cells[column]));
        }
        plot->update();
    };
    auto memberChanged = [=, &baseline]() {
        const QString key = members->currentData().toString();
        const int id = key.section(':', 1).toInt();
        const QSignalBlocker quantityBlocker(quantity), forceBlocker(force), locationBlocker(location), componentBlocker(component);
        quantity->clear(); force->clear(); location->clear();
        location->addItem(QCoreApplication::translate("CGCS", "最大节点位移"), -1);
        component->setCurrentIndex(0);
        std::vector<int> nodes;
        if (key.startsWith(QStringLiteral("beam:"))) {
            force->addItems({QStringLiteral("轴力 N"), QStringLiteral("起点 My"), QStringLiteral("终点 My"), QStringLiteral("起点 Mz"), QStringLiteral("终点 Mz")});
            for (int i = 0; i < force->count(); ++i) force->setItemData(i, i);
            if (const auto* element = baseline.findBeamElement(id)) nodes = {element->startSubnodeId, element->endSubnodeId};
        } else if (key.startsWith(QStringLiteral("element:"))) {
            if (const auto* element = baseline.findElement(id)) {
                nodes = element->subnodeIds;
                if (gt::model::isLineElement(*element)) {
                    force->addItem(QCoreApplication::translate("CGCS", "轴力 N"), 0);
                    if (nodes.size() > 2) for (size_t segment = 1; segment < nodes.size(); ++segment)
                        force->addItem(QCoreApplication::translate("CGCS", "分段 %1 轴力").arg(segment), static_cast<int>(segment));
                }
            }
        }
        if (force->count() > 0) quantity->addItem(QCoreApplication::translate("CGCS", "内力"), 0);
        quantity->addItem(QCoreApplication::translate("CGCS", "位移"), 1);
        for (int node : nodes) location->addItem(QCoreApplication::translate("CGCS", "节点 %1").arg(node), node);
        refresh();
    };
    connect(members, &QComboBox::currentIndexChanged, this, memberChanged);
    for (auto* selector : {quantity, force, location, component})
        connect(selector, &QComboBox::currentIndexChanged, this, refresh);
    connect(dataButton, &QPushButton::toggled, this, [=](bool show) { plot->setVisible(!show); data->setVisible(show); });
    plot->selectedFrame = selectedFrame;
    plot->navigate = [=](int frame) { plot->selectedFrame = frame; plot->update(); if (navigate) navigate(frame); };
    memberChanged();
}
}
