#include "dialogs/ForceDisplacementDialog.h"

#include "analysis/ForceDisplacement.h"
#include "ui/UiLanguage.h"
#include "ui/UiScale.h"

#include <QCheckBox>
#include <QComboBox>
#include <QCompleter>
#include <QDialog>
#include <QDialogButtonBox>
#include <QListWidget>
#include <QFileDialog>
#include <QFormLayout>
#include <QJsonArray>
#include <QLabel>
#include <QLineEdit>
#include <QMessageBox>
#include <QMouseEvent>
#include <QPainter>
#include <QPushButton>
#include <QSaveFile>
#include <QScreen>
#include <QScrollArea>
#include <QSignalBlocker>
#include <QSlider>
#include <QSpinBox>
#include <QVBoxLayout>
#include <QWheelEvent>

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>

namespace gt::ui {
namespace {

QString trText(const char* zh, const char* en) {
    return QString::fromUtf8(isEnglish() ? en : zh);
}
QString translated(const QJsonObject& object, const QString& field) {
    auto label = object[field].toString();
    return isEnglish() ? object[field + "En"].toString(label) : label;
}
QStringList warnings(const QJsonObject& object) {
    auto list = object[isEnglish() ? "warningsEn" : "warnings"].toArray();
    if (list.isEmpty()) list = object["warnings"].toArray();
    QStringList messages;
    for (const auto& item : list) messages.append(item.toString());
    return messages;
}
QString valueText(double x) { return QString::number(x, 'g', 7); }

// Ticks use round numbers, re-evaluated after every zoom. The curve always
// follows the original history, even on a non-monotone displacement axis.
struct Tick { double value; QString label; };
QVector<Tick> ticks(double minimum, double length, int number) {
    double approx = length / std::max(2, number);
    double scale = std::pow(10., std::floor(std::log10(approx)));
    double q = approx / scale;
    double step = scale * (q <= 1. ? 1. : q <= 2. ? 2. : q <= 5. ? 5. : 10.);
    double start = std::ceil(minimum / step) * step;
    QVector<Tick> result;
    const int precision = std::clamp(int(std::log10(1. + std::abs(minimum) / step)) + 3, 4, 14);
    for (int i = 0; i <= std::max(2, number) + 1; ++i) {
        double value = start + i * step;
        if (value > minimum + length + 1.e-9 * step) break;
        if (std::abs(value) < 1.e-10 * step) value = 0.;
        result.push_back({value, QString::number(value, 'g', precision)});
    }
    return result;
}

class Plot final : public QWidget {
public:
    std::function<void(int)> pick;
    Plot() {
        setObjectName("fdPlot");
        setMinimumSize(dps(320, 210));
        setMouseTracking(true);
        setCursor(Qt::CrossCursor);
        setToolTip(trText("移动指针查看最近帧，滚轮缩放，拖动平移，双击复位",
                          "Move to inspect frames, scroll to zoom, drag to pan and double-click to fit"));
    }
    void replace(QPolygonF points, QString horizontal, QString vertical) {
        series = std::move(points);
        xAxis = horizontal;
        yAxis = vertical;
        home = series.boundingRect();
        auto margin = [](double a, double width) {
            return width > 0. ? .075 * width : .1 * std::max(std::abs(a), 1.);
        };
        double mx = margin(home.left(), home.width()), my = margin(home.top(), home.height());
        home.adjust(-mx, -my, mx, my);
        setFrame(std::min(selected, int(series.size()) - 1));
        reset();
    }
    void reset() {
        view = home;
        zoom = 1.;
        invalidate();
    }
    void setFrame(int i) { selected = std::max(0, i); update(); }
    const QPolygonF& values() const { return series; }

private:
    QString xAxis, yAxis;
    QPolygonF series, mapped;
    int selected = 0;
    QRectF home, view, area, panStart;
    QPointF press;
    double zoom = 1.;
    QPixmap cache;

    void invalidate() { cache = QPixmap(); mapped.clear(); update(); }
    void resizeEvent(QResizeEvent*) override { invalidate(); }
    void changeEvent(QEvent* e) override {
        QWidget::changeEvent(e);
        if (e->type() == QEvent::PaletteChange || e->type() == QEvent::FontChange) invalidate();
    }
    QPointF map(const QPointF& v) const {
        return {area.left() + (v.x() - view.left()) / view.width() * area.width(),
                area.bottom() - (v.y() - view.top()) / view.height() * area.height()};
    }
    void drawAxes() {
        cache = QPixmap((size() * devicePixelRatioF()));
        cache.setDevicePixelRatio(devicePixelRatioF());
        const bool dark = palette().color(QPalette::Window).lightness() < 128;
        cache.fill(dark ? QColor("#161f2a") : QColor("#f7f9fc"));
        QPainter p(&cache);
        p.setFont(font());
        const QFontMetricsF fm(p.font());
        const QColor text(dark ? "#dce6ef" : "#253c54"), grid(dark ? "#314151" : "#dde5ef"),
            origin(dark ? "#5f7188" : "#9cb1c5"), ink(dark ? "#51d6c5" : "#007c75");
        const double line = fm.height(), pad = dp(8);
        const auto ys = ticks(view.top(), view.height(), int((height() - 4*line) / (2*line)));
        double left = 0.;
        for (const auto& tick : ys) left = std::max(left, fm.horizontalAdvance(tick.label));
        auto xs = ticks(view.left(), view.width(), int((width() - left - 5*pad) / dp(70)));
        double labelWidth = 0.;
        for (const auto& tick : xs) labelWidth = std::max(labelWidth, fm.horizontalAdvance(tick.label));
        left = std::max(left, labelWidth * .5);
        area = QRectF(rect()).adjusted(left+2*pad, line+3*pad, -2*pad-labelWidth*.5, -2*line-3*pad);
        if (area.width() < dp(40) || area.height() < dp(40)) return;
        if (labelWidth + pad > dp(70))
            xs = ticks(view.left(), view.width(), int(area.width() / (labelWidth + pad)));
        p.setPen(text);
        p.drawText(QRectF(pad, pad, width()-2*pad, line), Qt::AlignLeft, yAxis);
        p.drawText(QRectF(area.left(), height()-line-pad, area.width(), line), Qt::AlignCenter, xAxis);
        for (const auto& tick : xs) {
            double x = map({tick.value, view.top()}).x();
            p.setPen(tick.value == 0. ? origin : grid);
            p.drawLine(QPointF(x, area.top()), QPointF(x, area.bottom()));
            p.setPen(text);
            p.drawText(QRectF(x-labelWidth, area.bottom()+pad, 2*labelWidth, line), Qt::AlignCenter, tick.label);
        }
        for (const auto& tick : ys) {
            double y = map({view.left(), tick.value}).y();
            p.setPen(tick.value == 0. ? origin : grid);
            p.drawLine(QPointF(area.left(), y), QPointF(area.right(), y));
            p.setPen(text);
            p.drawText(QRectF(pad, y-line*.5, left, line), Qt::AlignRight|Qt::AlignVCenter, tick.label);
        }
        p.setPen(grid);
        p.drawRect(area);
        p.setClipRect(area);
        p.setRenderHint(QPainter::Antialiasing);
        p.setPen(QPen(ink, dp(2), Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
        mapped.clear();
        mapped.reserve(series.size());
        for (const auto& pt : series) mapped.append(map(pt));
        p.drawPolyline(mapped);
        if (mapped.size() == 1 || mapped.boundingRect().size().isNull()) {
            p.setBrush(ink);
            p.drawEllipse(mapped.front(), dp(3), dp(3));
        }
    }

    void paintEvent(QPaintEvent*) override {
        QPainter p(this);
        if (series.isEmpty()) {
            p.setPen(palette().color(QPalette::WindowText));
            p.drawText(rect(), Qt::AlignCenter, trText("暂无可用数据", "No data"));
            return;
        }
        if (cache.isNull()) drawAxes();
        p.drawPixmap(0, 0, cache);
        if (selected >= mapped.size() || !area.contains(mapped.at(selected))) return;
        QPointF point = mapped.at(selected);
        const QColor marker = palette().color(QPalette::Window).lightness() < 128 ?
            QColor("#ffbc68") : QColor("#bf510e");
        p.setPen(QPen(marker, 1, Qt::DashLine));
        p.drawLine(QPointF(area.left(), point.y()), QPointF(area.right(), point.y()));
        p.drawLine(QPointF(point.x(), area.top()), QPointF(point.x(), area.bottom()));
        p.setRenderHint(QPainter::Antialiasing);
        p.setBrush(marker);
        p.setPen(QPen(Qt::white, dp(1)));
        p.drawEllipse(point, dp(4), dp(4));
    }

    void wheelEvent(QWheelEvent* e) override {
        if (series.isEmpty() || !area.contains(e->position())) return;
        double factor = std::clamp(zoom * std::pow(1.22, e->angleDelta().y()/120.), 1., 256.);
        if (factor == 1.) { reset(); return; }
        QPointF ratio((e->position().x() - area.left()) / area.width(),
                      (area.bottom() - e->position().y()) / area.height());
        QSizeF diff = view.size()*(1.-zoom/factor);
        view = QRectF(view.topLeft() + QPointF(diff.width()*ratio.x(), diff.height()*ratio.y()),
                      view.size()-diff);
        zoom = factor;
        invalidate();
    }
    void mouseDoubleClickEvent(QMouseEvent*) override { panStart = {}; reset(); }
    void mousePressEvent(QMouseEvent* e) override {
        if (series.isEmpty() || e->button() != Qt::LeftButton || !area.contains(e->position())) return;
        panStart = view;
        press = e->position();
        setCursor(Qt::ClosedHandCursor);
    }
    void mouseReleaseEvent(QMouseEvent*) override { panStart = {}; setCursor(Qt::CrossCursor); }
    void mouseMoveEvent(QMouseEvent* e) override {
        if (!panStart.isEmpty() && (e->buttons() & Qt::LeftButton)) {
            auto delta = e->position() - press;
            view = panStart.translated(-delta.x()/area.width()*panStart.width(),
                                        delta.y()/area.height()*panStart.height());
            invalidate();
        } else if (pick && area.contains(e->position())) {
            // Picking is in screen space. A given X may have several Y values
            // from different phases of a loading cycle.
            int best = -1;
            double closest = std::numeric_limits<double>::infinity();
            for (int i = 0; i < mapped.size(); ++i) {
                if (!area.contains(mapped[i])) continue;
                QPointF d = mapped[i] - e->position();
                double dist = QPointF::dotProduct(d,d);
                if (dist < closest) { best = i; closest = dist; }
            }
            if (best >= 0 && selected != best) pick(best);
        }
    }
};


QComboBox* selector(const char* name, bool searchable = false) {
    auto* box = new QComboBox();
    box->setObjectName(name);
    box->setSizePolicy(QSizePolicy::Expanding,QSizePolicy::Fixed);
    box->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
    box->setMinimumContentsLength(3);
    if (searchable) {
        box->setEditable(true);
        box->setInsertPolicy(QComboBox::NoInsert);
        box->lineEdit()->setClearButtonEnabled(true);
        box->completer()->setCaseSensitivity(Qt::CaseInsensitive);
        box->completer()->setFilterMode(Qt::MatchContains);
        box->lineEdit()->setPlaceholderText(trText("搜索名称或编号", "Search name or ID"));
        QObject::connect(box->lineEdit(), &QLineEdit::editingFinished, box, [box] {
            // A typed filter is not a new object. Restore the last valid
            // selection if the user leaves without choosing a match.
            const auto match = box->findText(box->currentText());
            if (match >= 0) box->setCurrentIndex(match);
            else box->setEditText(box->itemText(box->currentIndex()));
            box->lineEdit()->setCursorPosition(0);
        });
        QObject::connect(box, &QComboBox::currentIndexChanged, box, [box] {
            box->lineEdit()->setCursorPosition(0);
            box->setToolTip(box->currentText());
        });
    }
    return box;
}
void choose(QComboBox* box, const QVariant& value) {
    int index = box->findData(value);
    if (index >= 0) box->setCurrentIndex(index);
    if (box->isEditable()) box->lineEdit()->setCursorPosition(0);
    box->setToolTip(box->currentText());
}
QString component(const QString& key, const QString& symbol) {
    if (key == "norm") return "|" + symbol + "|";
    if (key == "scalar") return trText("标量","Scalar");
    return symbol + key;
}

class ForceDisplacementDialog final : public QDialog {
    const analysis::AnalysisTask& task;
    const model::GuiModel& baseline;
    QHash<QString, QJsonObject> forces;
    QHash<QString, QStringList> forceGroups;
    QComboBox *spring = selector("fdSpring"), *node = selector("fdNode",true), *reference = selector("fdReference",true),
              *ux = selector("fdDisplacementComponent"), *xUnit = selector("fdXUnit"),
              *kind = selector("fdForceKind"), *source = selector("fdForce",true),
              *fy = selector("fdForceComponent"), *yUnit = selector("fdYUnit");
    QPushButton* sumButton = new QPushButton(trText("求和…","Sum…"));
    QStringList sumKeys;
    QCheckBox *flipX = new QCheckBox, *flipY = new QCheckBox;
    Plot* plot = new Plot;
    QSlider* slider = new QSlider(Qt::Horizontal);
    QSpinBox* frame = new QSpinBox;
    QLabel *message = new QLabel, *readout = new QLabel;
    QPushButton* pin = new QPushButton(trText("同步到动画","Show in animation"));
    QPushButton* csv = new QPushButton(trText("导出 CSV","Export CSV"));
    QJsonArray rows;
    QStringList headers, notices;
    QString third, fourth;
    int previousSpring=0;

public:
    ForceDisplacementDialog(QWidget* parent, const analysis::AnalysisTask& analysisTask,
                            const model::GuiModel& model)
        : QDialog(parent), task(analysisTask), baseline(model) {
        setObjectName("forceDisplacementDialog");
        setWindowFlag(Qt::WindowMaximizeButtonHint);
        setWindowTitle(trText("荷载–位移曲线","Force–displacement curve")+"  ·  "+task.name);
        auto* root = new QHBoxLayout(this);
        auto* formPane = new QWidget;
        auto* settings = new QVBoxLayout(formPane);
        settings->setContentsMargins(0,0,dp(8),0);
        auto title = [settings](const QString& text) {
            auto* heading = new QLabel(text);
            QFont font = heading->font();
            font.setBold(true);
            heading->setFont(font);
            settings->addWidget(heading);
        };
        auto form = [settings]() {
            auto* f = new QFormLayout;
            f->setFieldGrowthPolicy(QFormLayout::AllNonFixedFieldsGrow);
            settings->addLayout(f);
            return f;
        };
        title(trText("横轴　位移","X · Displacement"));
        auto* x = form();
        x->addRow(trText("来源","Source"), spring);
        x->addRow(trText("子节点","Subnode"), node);
        x->addRow(trText("参考点","Reference"), reference);
        auto components = [](QComboBox* axis,QComboBox* units) {
            auto* row = new QHBoxLayout;
            row->addWidget(axis,1);
            row->addWidget(units,1);
            return row;
        };
        x->addRow(trText("分量","Component"),components(ux,xUnit));
        for (auto key : {"x","y","z","norm"}) ux->addItem(component(key,"U"), key);
        xUnit->addItems({"mm","m"});
        flipX->setObjectName("fdFlipX");
        flipX->setText(trText("位移反号","Negate displacement"));
        x->addRow(QString(),flipX);
        settings->addSpacing(dp(12));
        title(trText("纵轴　响应量","Y · Response"));
        auto* y = form();
        y->addRow(trText("来源","Source"),kind);
        y->labelForField(kind)->setMinimumWidth(x->labelForField(reference)->sizeHint().width());
        auto* objectRow = new QHBoxLayout;
        sumButton->setObjectName("fdSum");
        sumButton->setAutoDefault(false);
        sumButton->setToolTip(trText("逐帧求和，再取所选分量或模长","Add the vectors before taking a component or magnitude"));
        objectRow->addWidget(source,1);
        objectRow->addWidget(sumButton);
        y->addRow(trText("对象","Object"),objectRow);
        connect(sumButton,&QPushButton::clicked,this,[this]{ selectSum(); });
        y->addRow(trText("分量","Component"),components(fy,yUnit));
        flipY->setObjectName("fdFlipY");
        flipY->setText(trText("纵轴反号","Negate response"));
        y->addRow(QString(),flipY);
        settings->addStretch();
        auto* scroll = new QScrollArea;
        scroll->setFrameShape(QFrame::NoFrame);
        scroll->setWidgetResizable(true);
        scroll->setWidget(formPane);
        scroll->setFixedWidth(std::max(dp(isEnglish()?336:300), formPane->minimumSizeHint().width()+dp(24)));
        root->addWidget(scroll);

        auto* display = new QVBoxLayout;
        root->addLayout(display,1);
        display->addWidget(plot,1);
        readout->setObjectName("fdReadout");
        readout->setTextFormat(Qt::PlainText);
        readout->setWordWrap(true);
        readout->setTextInteractionFlags(Qt::TextSelectableByMouse);
        display->addWidget(readout);
        auto* playback = new QHBoxLayout;
        playback->addWidget(new QLabel(trText("数据点","Sample")));
        slider->setObjectName("fdSlider");
        frame->setObjectName("fdSample");
        frame->setKeyboardTracking(false);
        playback->addWidget(frame);
        playback->addWidget(slider,1);
        display->addLayout(playback);

        message->setObjectName("fdMessage");
        message->setWordWrap(true);
        message->setTextFormat(Qt::PlainText);
        message->setTextInteractionFlags(Qt::TextSelectableByMouse);
        display->addWidget(message);
        auto* footer = new QHBoxLayout;
        display->addLayout(footer);
        auto* fit = new QPushButton(trText("复位视图","Fit curve"));
        auto* close = new QPushButton(trText("关闭","Close"));
        csv->setObjectName("fdExport");
        footer->addWidget(fit);
        footer->addStretch();
        pin->setObjectName("pinPlaybackCurve");
        pin->setAutoDefault(false);
        const bool hasAnimation = task.typeKey=="drivensimulation" ? !task.drivenResult.steps.empty()
                                  : !task.staticResult.steps.empty() &&
                                    (task.typeKey=="dynamic" || task.staticResult.loadSteppingEnabled);
        pin->setVisible(hasAnimation);
        connect(pin, &QPushButton::clicked, this, &QDialog::accept);
        footer->addWidget(pin);
        footer->addWidget(csv);
        footer->addWidget(close);
        for (auto* button : {fit,csv,close}) button->setAutoDefault(false);
        connect(close, &QPushButton::clicked, this, &QDialog::reject);
        connect(fit, &QPushButton::clicked, plot, &Plot::reset);
        connect(csv, &QPushButton::clicked, this, [this] { save(); });
        connect(slider, &QSlider::valueChanged, this, [this](int i) { inspect(i); });
        connect(frame, &QSpinBox::valueChanged, slider, &QSlider::setValue);
        plot->pick = [this](int i) { slider->setValue(i+1); };

        const auto catalog = analysis::fd::catalog(task, baseline);
        const auto defaults = catalog["defaults"].toObject();
        notices = warnings(catalog);
        spring->addItem(trText("节点位移","Nodal displacement"),0);
        for(auto entry:catalog["springs"].toArray()) {
            const auto item=entry.toObject();
            spring->addItem(trText("弹簧 ","Spring ")+translated(item,"label"),item["id"].toInt());
        }
        x->setRowVisible(spring,spring->count()>1);
        reference->addItem(trText("固定参考系","Fixed frame"),0);
        for (auto entry : catalog["nodes"].toArray()) {
            const auto item = entry.toObject();
            for (auto* box : {node,reference})
                box->addItem(translated(item,"label"),item["id"].toInt());
        }
        choose(node,defaults["nodeId"].toInt());
        choose(reference,defaults["referenceId"].toInt());
        choose(ux,defaults["component"].toString());
        flipX->setChecked(defaults["xSign"].toInt() == -1);
        flipY->setChecked(defaults["ySign"].toInt() == -1);
        for (auto entry : catalog["forces"].toArray()) {
            const auto obj = entry.toObject();
            const auto group = obj["kind"].toString(), key = obj["key"].toString();
            if (!forceGroups.contains(group)) kind->addItem(translated(obj,"kindLabel"),group);
            forceGroups[group].append(key);
            forces.insert(key,obj);
        }
        const auto key = defaults["forceKey"].toString();
        choose(kind,forces.value(key)["kind"].toString());
        fillSources(key);
        fillComponents(defaults["forceComponent"].toString());
        connect(spring,&QComboBox::currentIndexChanged,this,[this,x] {
            const auto id=spring->currentData().toInt();
            x->setRowVisible(node,!id);
            x->setRowVisible(reference,!id);
            const QSignalBlocker block(ux);
            const auto previous=ux->currentData();
            ux->clear();
            if(id) {
                ux->addItem(trText("伸长量","Extension"),"extension");
                ux->addItem(trText("压缩量","Compression"),"compression");
                ux->addItem(trText("长度","Length"),"length");
                const auto current=source->currentData().toString();
                const bool linked=previousSpring && current.endsWith(":"+QString::number(previousSpring))
                    && (current.startsWith("element:") || current.startsWith("spring"));
                const auto key=(linked?current.section(':',0,0):QString("element"))+":"+QString::number(id);
                if(forces.contains(key) && (!previousSpring || linked)) {
                    const QSignalBlocker blockKind(kind);
                    sumKeys.clear();
                    choose(kind,forces.value(key)["kind"].toString());
                    fillSources(key);
                    fillComponents("scalar");
                }
            } else {
                for(auto key:{"x","y","z","norm"}) ux->addItem(component(key,"U"),key);
            }
            previousSpring=id;
            choose(ux,previous);
            refresh();
        });
        connect(kind,&QComboBox::currentIndexChanged,this,[this] {
            sumKeys.clear();
            fillSources({});
            fillComponents(fy->currentData().toString());
            refresh();
        });
        connect(source,&QComboBox::currentIndexChanged,this,[this] {
            fillComponents(fy->currentData().toString());
            refresh();
        });
        for (auto* box : {node,reference,ux,fy})
            connect(box,&QComboBox::currentIndexChanged,this,[this] {refresh();});
        for (auto* check : {flipX,flipY})
            connect(check,&QCheckBox::toggled,this,[this] {refresh();});
        for (auto* unit : {xUnit,yUnit})
            connect(unit,&QComboBox::currentIndexChanged,this,[this] {redraw();});
        refresh();
        resize(dps(1090,645).boundedTo(screen()->availableGeometry().size() * .94));
    }

    PlaybackCurve playbackCurve() const {
        const QJsonObject data{{"rows",rows},{"columns",QJsonArray{headers.value(0).section(" · ",0,0),
                                 headers.value(1).section(" · ",0,0),third}}};
        auto result = forcePlaybackCurve(task,data,kind->currentText()+" · "+sourceTitle());
        // Preserve the dialog's mm / m, N / kN and moment display choices.
        int row=0;
        for (auto& point : result.points)
            if (PlaybackCurve::valid(point)) point=plot->values().at(row++);
        return result;
    }

private:
    void fillSources(const QString& key) {
        const QSignalBlocker block(source);
        source->clear();
        const auto options = forceGroups.value(kind->currentData().toString());
        QHash<QString,int> counts;
        bool canSum=false;
        for (const auto& id : options) {
            const auto f=forces.value(id);
            source->addItem(translated(f,"label"),id);
            if(f["summable"].toBool() && ++counts[f["unit"].toString()]>=2) canSum=true;
        }
        sumButton->setVisible(canSum);
        if(sumKeys.size()>1) source->addItem(trText("合计 · %1 项","Sum · %1 items").arg(sumKeys.size()),"@sum");
        choose(source,key);
        if(key=="@sum") source->setToolTip(sourceTitle());
        kind->setToolTip(kind->currentText());
    }
    QString sourceTitle() const {
        if(source->currentData()!="@sum") return source->itemText(source->currentIndex());
        QStringList names;
        for(const auto& key:sumKeys) names.append(translated(forces.value(key),"label"));
        return names.join(" + ");
    }
    void selectSum() {
        QDialog dialog(this);
        dialog.setObjectName("fdSumDialog");
        dialog.setWindowTitle(trText("选择求和对象","Select sources to sum")+" · "+kind->currentText());
        auto* layout=new QVBoxLayout(&dialog);
        auto* filter=new QLineEdit;
        filter->setPlaceholderText(trText("搜索名称或编号","Search name or ID"));
        filter->setClearButtonEnabled(true);
        layout->addWidget(filter);
        auto* list=new QListWidget;
        list->setObjectName("fdSumList");
        layout->addWidget(list);
        auto* actions=new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel);
        auto* clear=actions->addButton(trText("清空","Clear"),QDialogButtonBox::ResetRole);
        layout->addWidget(actions);
        auto* ok=actions->button(QDialogButtonBox::Ok);
        const auto current=source->currentData().toString();
        const auto selected=current=="@sum"?sumKeys:QStringList{current};
        const auto base=forces.value(selected.first());
        for(const auto& key:forceGroups.value(kind->currentData().toString())) {
            const auto item=forces.value(key);
            if(!item["summable"].toBool() || item["unit"]!=base["unit"] ||
               item["components"]!=base["components"]) continue;
            auto* row=new QListWidgetItem(translated(item,"label"),list);
            row->setData(Qt::UserRole,key);
            row->setCheckState(selected.contains(key)?Qt::Checked:Qt::Unchecked);
        }
        auto checked=[list]{
            QStringList result;
            for(int i=0;i<list->count();++i) if(list->item(i)->checkState()==Qt::Checked)
                result.append(list->item(i)->data(Qt::UserRole).toString());
            return result;
        };
        auto update=[&]{
            const auto n=checked().size();
            ok->setEnabled(n>0);
            ok->setText(trText("确定 (%1)","OK (%1)").arg(n));
        };
        connect(list,&QListWidget::itemChanged,&dialog,update);
        connect(filter,&QLineEdit::textChanged,&dialog,[list](const QString& text){
            for(int i=0;i<list->count();++i)
                list->item(i)->setHidden(!list->item(i)->text().contains(text,Qt::CaseInsensitive));
        });
        connect(clear,&QPushButton::clicked,&dialog,[&]{
            const QSignalBlocker guard(list);
            for(int i=0;i<list->count();++i) list->item(i)->setCheckState(Qt::Unchecked);
            update();
        });
        connect(actions,&QDialogButtonBox::accepted,&dialog,&QDialog::accept);
        connect(actions,&QDialogButtonBox::rejected,&dialog,&QDialog::reject);
        update();
        dialog.resize(dps(420,370).boundedTo(screen()->availableGeometry().size()*.9));
        if(!dialog.exec()) return;
        sumKeys=checked();
        if(sumKeys.empty()) return;
        fillSources(sumKeys.size()>1?QString("@sum"):sumKeys.first());
        fillComponents(fy->currentData().toString());
        refresh();
    }
    void fillComponents(const QString& selected) {
        const QSignalBlocker block(fy), blockUnit(yUnit);
        auto key=source->currentData().toString();
        if(key=="@sum") key=sumKeys.value(0);
        auto item = forces.value(key);
        source->setToolTip(sourceTitle());
        const auto unit = item["unit"].toString("N");
        fy->clear();
        for (const auto& c : item["components"].toArray())
            fy->addItem(component(c.toString(),unit == "N·m" ? "M" : "F"),c.toString());
        choose(fy,fy->findData(selected)<0?ux->currentData().toString():selected);
        fy->setEnabled(fy->count()>1);
        int unitIndex = std::max(0,yUnit->currentIndex());
        yUnit->clear();
        yUnit->addItem(unit,1.);
        if(unit=="m" || unit=="m/s") yUnit->addItem("m"+unit,1000.);
        else yUnit->addItem("k"+unit,.001);
        yUnit->setCurrentIndex(unitIndex);
    }
    void refresh() {
        auto messages = notices;
        rows = {};
        if (node->currentIndex() >= 0 && source->currentIndex() >= 0) {
            try {
                QJsonObject selection{
                    {"nodeId",node->currentData().toInt()}, {"referenceId",reference->currentData().toInt()},
                    {"component",ux->currentData().toString()},
                    {"forceComponent",fy->currentData().toString()},
                    {"xSign",flipX->isChecked()?-1:1}, {"ySign",flipY->isChecked()?-1:1}};
                if(spring->currentData().toInt()) {
                    selection.remove("nodeId");
                    selection.remove("referenceId");
                    selection["springMeasure"]=selection.take("component");
                    selection["springId"]=spring->currentData().toInt();
                }
                if(source->currentData()=="@sum") selection["forceKeys"]=QJsonArray::fromStringList(sumKeys);
                else selection["forceKey"]=source->currentData().toString();
                const auto result = analysis::fd::curve(task,baseline,selection);
                rows = result["rows"].toArray();
                auto columns = result[isEnglish() ? "columnsEn" : "columns"].toArray();
                if (columns.isEmpty()) columns = result["columns"].toArray();
                third = columns.at(2).toString();
                fourth = columns.at(3).toString();
                messages.append(warnings(result));
            } catch (const std::exception& e) {
                messages.append(QString::fromUtf8(e.what()));
            }
        }
        if (rows.isEmpty() && messages.isEmpty())
            messages.append(trText("此结果没有可配对的力和位移数据。","No paired force and displacement data available."));
        messages.removeDuplicates();
        message->setText(messages.join('\n'));
        message->setVisible(!messages.isEmpty());
        redraw();
    }

    void redraw() {
        const double xScale = xUnit->currentIndex()==0 ? 1000. : 1.;
        const double yScale = yUnit->currentData().toDouble();
        QPolygonF points;
        points.reserve(rows.size());
        for (const auto& row : std::as_const(rows)) {
            const auto values = row.toArray();
            points.append({values.at(0).toDouble()*xScale,values.at(1).toDouble()*yScale});
        }
        QString xLabel = ux->currentText();
        const bool springX=spring->currentData().toInt()>0;
        if (!springX && reference->currentData().toInt()>0) xLabel = "Δ" + xLabel;
        if (flipX->isChecked()) xLabel.prepend("−");
        xLabel += " (" + xUnit->currentText() + ")";
        const bool springY=kind->currentData().toString().startsWith("spring");
        QString yLabel = springY?kind->currentText():fy->currentData().toString()=="scalar"
            ? (yUnit->currentText().contains("m") ? trText("力矩","Moment") : trText("力","Force"))
            : fy->currentText();
        if (flipY->isChecked()) yLabel.prepend("−");
        yLabel += " (" + yUnit->currentText() + ")";
        QString xTitle = xLabel+" · "+(springX?spring->currentText():node->itemText(node->currentIndex()));
        if (!springX && reference->currentData().toInt()>0)
            xTitle += " − " + reference->itemText(reference->currentIndex());
        QString yTitle = yLabel+" · "+(springY?QString():kind->currentText()+" · ")+sourceTitle();
        headers = {xTitle,yTitle,third,fourth};
        plot->replace(std::move(points),xLabel,yLabel);

        const QSignalBlocker b(slider), c(frame);
        const int count = int(rows.size());
        slider->setRange(count > 0 ? 1 : 0, count);
        frame->setRange(slider->minimum(), count);
        frame->setSuffix(" / "+QString::number(count));
        frame->setEnabled(count>1);
        slider->setEnabled(count>1);
        pin->setEnabled(count>0);
        csv->setEnabled(count>0);
        inspect(slider->value());
    }

    void inspect(int sample) {
        const QSignalBlocker b(frame);
        frame->setValue(sample);
        plot->setFrame(sample-1);
        if (sample<1 || sample>rows.size()) {readout->clear();return;}
        const auto& point = plot->values().at(sample-1);
        auto row = rows.at(sample-1).toArray();
        readout->setText(QString("%1 %2　·　%3 %4　·　%5 %6　·　%7 %8")
            .arg(fourth, QString::number(row.at(3).toInt()), third, valueText(row.at(2).toDouble()),
                 valueText(point.x()),xUnit->currentText(),valueText(point.y()),yUnit->currentText()));
    }

    void save() {
        if (rows.isEmpty()) return;
        QFileDialog files(this,trText("导出荷载–位移曲线","Export force–displacement curve"));
        files.setAcceptMode(QFileDialog::AcceptSave);
        files.setNameFilter("CSV (*.csv)");
        files.setDefaultSuffix("csv");
        files.selectFile("force-displacement.csv");
        if (!files.exec() || files.selectedFiles().isEmpty()) return;
        QSaveFile file(files.selectedFiles().front());
        const auto fail = [this,&file] { QMessageBox::warning(this,"CGCS",file.errorString()); };
        if (!file.open(QIODevice::WriteOnly)) {fail();return;}
        QStringList columns = headers;
        for (auto& col : columns) col = '"' + col.replace("\"","\"\"") + '"';
        QByteArray buffer = QByteArray::fromHex("efbbbf") + columns.join(',').toUtf8() + "\r\n";
        const auto& points = plot->values();
        for (int i=0;i<points.size();++i) {
            const auto row = rows.at(i).toArray();
            buffer += QByteArray::number(points[i].x(),'g',17) + ','
                    + QByteArray::number(points[i].y(),'g',17) + ','
                    + QByteArray::number(row.at(2).toDouble(),'g',17) + ','
                    + QByteArray::number(row.at(3).toInt()) + "\r\n";
            if (buffer.size()>65536) {
                if (file.write(buffer)!=buffer.size()) {fail();return;}
                buffer.clear();
            }
        }
        if (file.write(buffer)!=buffer.size() || !file.commit()) fail();
    }
};

} // namespace

PlaybackCurve showForceDisplacementDialog(QWidget* parent, const analysis::AnalysisTask& task,
                                 const model::GuiModel& baseline) {
    try {
        ForceDisplacementDialog dialog(parent,task,baseline);
        if (dialog.exec()==QDialog::Accepted) return dialog.playbackCurve();
    } catch (const std::exception& e) {
        QMessageBox::warning(parent,"CGCS",QString::fromUtf8(e.what()));
    }
    return {};
}
} // namespace gt::ui
