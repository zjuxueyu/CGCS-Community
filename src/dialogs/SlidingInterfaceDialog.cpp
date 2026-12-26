#include "dialogs/SlidingInterfaceDialog.h"
#include "analysis/SlidingInterface.h"
#include "ui/UiScale.h"

#include <QAbstractTableModel>
#include <QApplication>
#include <QClipboard>
#include <QComboBox>
#include <QDialog>
#include <QDoubleSpinBox>
#include <QFileDialog>
#include <QFormLayout>
#include <QHeaderView>
#include <QJsonArray>
#include <QLabel>
#include <QMouseEvent>
#include <QPainter>
#include <QPainterPath>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QRegularExpression>
#include <QSaveFile>
#include <QScreen>
#include <QScrollArea>
#include <QShortcut>
#include <QSignalBlocker>
#include <QSlider>
#include <QSplitter>
#include <QTabWidget>
#include <QTableWidget>
#include <QTimer>
#include <QVBoxLayout>

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <numbers>
#include <stdexcept>

namespace gt::ui {
namespace {
using namespace gt::analysis::sliding;

QString num(double x, int precision = 7) { return QString::number(x, 'g', precision); }

// Display the entered precision without filling each control with trailing zeroes.
class NumberBox final : public QDoubleSpinBox {
    QString textFromValue(double value) const override {
        auto s = QDoubleSpinBox::textFromValue(value);
        if (decimals() && s.contains(locale().decimalPoint())) {
            while (s.endsWith('0')) s.chop(1);
            if (s.endsWith(locale().decimalPoint())) s.chop(locale().decimalPoint().size());
        }
        return s;
    }
};

struct Ink {
    QColor paper, text, grid, blue, orange, teal, muted;
    explicit Ink(bool dark)
        : paper(dark ? "#161f2a" : "#f4f7fb"), text(dark ? "#dce6ef" : "#24374a"),
          grid(dark ? "#2b3b4c" : "#d9e2ed"), blue(dark ? "#68baff" : "#2367ac"),
          orange(dark ? "#ffb468" : "#ba5b10"), teal(dark ? "#4fd7bd" : "#007d6f"),
          muted(dark ? "#96adbf" : "#526679") {}
};

QPolygonF xy(const QJsonArray& rows, int x = 0, int y = 1) {
    QPolygonF points;
    points.reserve(rows.size());
    for (const auto& row : rows) {
        const auto a = row.toArray();
        if (a.at(x).isDouble() && a.at(y).isDouble())
            points.append(QPointF(a.at(x).toDouble(), a.at(y).toDouble()));
    }
    return points;
}

// Orthographic view in millimetres. The cable follows both tangents and the
// top arc of the pulley. The coaxial roller touches the offset guide below.
class Mechanism final : public QWidget {
public:
    QPolygonF center, surface;
    double halfSpan = 135., pulley = 12., roller = 6.5;
    bool assembly = false;
    double dx = 82., dy = 45.;
    int index = 0;

    void paintEvent(QPaintEvent*) override {
        QPainter p(this);
        p.setRenderHint(QPainter::Antialiasing);
        const Ink ink(palette().color(QPalette::Window).lightness() < 128);
        p.fillRect(rect(), ink.paper);
        if (center.isEmpty() || surface.isEmpty()) return;
        const auto point = center[std::clamp(index, 0, int(center.size()) - 1)];
        const QRectF header = QRectF(rect()).adjusted(dp(14), dp(8), -dp(14), 0);
        p.setPen(ink.text);
        p.drawText(header, Qt::AlignTop | Qt::AlignLeft, "机构预览");
        p.setPen(ink.muted);
        p.drawText(header, Qt::AlignTop | Qt::AlignRight, "轮心高度  " + num(point.y(), 6) + " mm");
        const double r = std::max(pulley, roller);
        const auto bounds = center.boundingRect().adjusted(-r, -r, r, r).united(surface.boundingRect());
        const double mid = center.last().x() * .5;
        const double half = std::max({halfSpan, mid - bounds.left(), bounds.right() - mid}) + (assembly ? dx : 0.);
        const double maxY = std::max(1., bounds.bottom());
        const double top = dp(20) + fontMetrics().height();
        const double scale = std::min((width() - dp(50)) / (2. * half), (height() - top - dp(28)) / maxY);
        if (scale <= 0.) return;
        const auto map = [&](QPointF q) {
            return QPointF(width() * .5 + (q.x() - mid) * scale,
                           top + (maxY - q.y()) * scale);
        };
        const auto left = map({mid - halfSpan, 0.}), right = map({mid + halfSpan, 0.});
        const auto c = map(point);
        const auto line = [&](QColor color, double w, Qt::PenStyle style = Qt::SolidLine) {
            p.setPen(QPen(color, dp(w), style, Qt::RoundCap, Qt::RoundJoin));
        };
        line(ink.grid, 1.);
        p.drawLine(left, right);
        p.drawLine(map({mid, maxY}), map({mid, 0.}));
        for (double offset : (assembly ? std::vector<double>{-dx,dx} : std::vector<double>{0.})) {
            QPolygonF contour;
            for (const auto& q : surface) contour << map(q + QPointF(offset, assembly ? -dy : 0.));
            QPainterPath plate;
            plate.addPolygon(contour);
            const double bottom = contour.boundingRect().bottom() + dp(9);
            plate.lineTo(contour.last().x(), bottom);
            plate.lineTo(contour.first().x(), bottom);
            plate.closeSubpath();
            auto fill = ink.teal;
            fill.setAlpha(48);
            p.fillPath(plate, fill);
            line(ink.teal, 2.);
            p.drawPolyline(contour);
        }
        QPolygonF path;
        for (const auto& q : center) path << map(q);
        line(ink.muted, 1., Qt::DashLine);
        p.drawPolyline(path);

        const double radius = pulley * scale;
        const auto tangent = [&](QPointF anchor, int side) {
            const auto d = anchor - c;
            const double s2 = QPointF::dotProduct(d, d);
            if (s2 <= radius * radius) return c;
            return c + (d * radius + QPointF(d.y(), -d.x()) * (side * std::sqrt(s2 - radius * radius)))
                           * (radius / s2);
        };
        const auto a = tangent(left, -1), b = tangent(right, 1);
        const QRectF pulleyBox(c.x() - radius, c.y() - radius, 2 * radius, 2 * radius);
        line(ink.muted, 1.);
        p.setBrush(ink.grid);
        p.drawEllipse(pulleyBox);
        line(ink.blue, 2.);
        p.drawLine(left, a);
        p.drawLine(right, b);
        const auto angle = [&](QPointF q) {
            return std::atan2(c.y() - q.y(), q.x() - c.x()) * (180. / std::numbers::pi);
        };
        p.drawArc(pulleyBox, qRound(angle(b) * 16.), qRound((angle(a) - angle(b)) * 16.));
        p.setBrush(ink.paper);
        for (const auto& anchor : {left, right}) {
            p.drawEllipse(anchor, dp(4), dp(4));
            line(ink.muted, 1.);
            for (int x = -8; x <= 8; x += 4)
                p.drawLine(anchor + QPointF(dp(x), dp(6)), anchor + QPointF(dp(x - 4), dp(10)));
            line(ink.blue, 2.);
        }
        line(ink.orange, 2.);
        p.setBrush(ink.paper);
        if (assembly) {
            for(double sign : {-1.,1.}) {
                QPointF follower=map(point+QPointF(dx*sign,-dy));
                line(ink.muted, 1.5, Qt::DashLine);
                p.drawLine(c, follower);
                line(ink.orange, 2.);
                p.drawEllipse(follower, roller*scale, roller*scale);
            }
        } else {
            p.drawEllipse(c, roller * scale, roller * scale);
        }
        p.setBrush(ink.orange);
        p.drawEllipse(c, dp(2), dp(2));
        p.setPen(ink.blue);
        p.drawText(QRectF(rect()).adjusted(dp(14), 0, 0, -dp(7)), Qt::AlignBottom | Qt::AlignLeft, "连续索");
        p.setPen(ink.teal);
        p.drawText(QRectF(rect()).adjusted(0, 0, -dp(14), -dp(7)), Qt::AlignBottom | Qt::AlignRight, "工作面");
    }
};

class Trace final : public QWidget {
public:
    QPolygonF first, second;
    QString xLabel, yLabel, y2Label;
    std::function<void(double)> seek;
    double cursor = 0.;
    QPointF hover{-1., -1.};
    QRectF box, range;

    Trace() {
        setMouseTracking(true);
        setMinimumHeight(dp(156));
        setCursor(Qt::CrossCursor);
    }
    void mousePressEvent(QMouseEvent* e) override { mouseMoveEvent(e); }
    void mouseMoveEvent(QMouseEvent* e) override {
        hover = e->position();
        if (seek && (e->buttons() & Qt::LeftButton) && box.width() > 0.)
            seek(range.left() + (hover.x() - box.left()) * range.width() / box.width());
        update();
    }
    void leaveEvent(QEvent*) override {
        hover = {-1., -1.};
        update();
    }
    void paintEvent(QPaintEvent*) override {
        QPainter p(this);
        p.setRenderHint(QPainter::Antialiasing);
        const Ink ink(palette().color(QPalette::Window).lightness() < 128);
        p.fillRect(rect(), ink.paper);
        if (first.isEmpty()) return;
        range = first.boundingRect();
        if (!second.isEmpty()) range = range.united(second.boundingRect());
        if (range.width() < 1.e-12) range.adjust(-.5, 0., .5, 0.);
        if (range.height() < 1.e-12) range.adjust(0., -.5, 0., .5);
        const double roughStep = range.height() / (height() < dp(198) ? 2.5 : 4.5);
        const double unit = std::pow(10., std::floor(std::log10(roughStep)));
        double step = unit;
        for (const double f : {1., 2., 2.5, 4., 5., 10.}) {
            step = f * unit;
            if (step >= roughStep) break;
        }
        const double start = std::floor(range.top() / step);
        const double stop = std::ceil(range.bottom() / step);
        const int rows = std::max(1, qRound(stop - start));
        range.setTop(start * step);
        range.setBottom(stop * step);
        const auto fm = fontMetrics();
        const int h = fm.height();
        int left = dp(40);
        for (int i = 0; i <= 4; ++i)
            left = std::max(left, fm.horizontalAdvance(num(range.top() + i * range.height() / 4., 5)) + dp(15));
        box = QRectF(rect()).adjusted(left, h + dp(17), -dp(32), -h * 2 - dp(13));
        if (!box.isValid()) return;
        const auto map = [&](QPointF q) {
            return QPointF(box.left() + (q.x() - range.left()) * box.width() / range.width(),
                           box.bottom() - (q.y() - range.top()) * box.height() / range.height());
        };
        const auto tick = [&](double value, double x, double y, bool horizontal) {
            p.setPen(ink.muted);
            const auto label = num(value, 5);
            const double w = fm.horizontalAdvance(label);
            p.drawText(QPointF(x - (horizontal ? w * .5 : w), y + fm.ascent() * .5), label);
        };
        const bool fullTravel = std::abs(range.width() - 140.) < 1.e-8;
        const int cols = fullTravel ? (box.width() >= dp(460) ? 7 : 4)
                                    : std::clamp(int(box.width() / dp(88)), 2, 8);
        for (int i = 0; i <= cols; ++i) {
            const double x = box.left() + i * box.width() / cols;
            p.setPen(ink.grid);
            p.drawLine(QPointF(x, box.top()), QPointF(x, box.bottom()));
            tick(range.left() + i * range.width() / cols, x, box.bottom() + h * .65, true);
        }
        for (int i = 0; i <= rows; ++i) {
            const double y = box.bottom() - i * box.height() / rows;
            p.setPen(ink.grid);
            p.drawLine(QPointF(box.left(), y), QPointF(box.right(), y));
            tick((start + i) * step, box.left() - dp(7), y, false);
        }
        if (range.top() < 0. && range.bottom() > 0.) {
            p.setPen(QPen(ink.muted, 1., Qt::DashLine));
            p.drawLine(map({range.left(), 0.}), map({range.right(), 0.}));
        }
        p.setPen(ink.muted);
        p.drawText(QRectF(box.left(), height() - h - dp(5), box.width(), h), Qt::AlignCenter, xLabel);
        if (seek) {
            const double x = map({cursor, 0.}).x();
            p.setPen(QPen(ink.orange, dp(1), Qt::DashLine));
            p.drawLine(QPointF(x, box.top()), QPointF(x, box.bottom()));
        }
        double minDistance = std::numeric_limits<double>::infinity();
        QPointF nearest, marker;
        QColor markerColor;
        const bool tracking = box.contains(hover);
        int labelX = dp(13);
        auto draw = [&](const QPolygonF& samples, const QColor& color, const QString& name) {
            QPolygonF trace;
            trace.reserve(samples.size());
            for (const auto& q : samples) {
                const auto pixel = map(q);
                trace.append(pixel);
                const auto d = pixel - hover;
                const auto distance = tracking ? QPointF::dotProduct(d, d) : std::abs(cursor - q.x());
                if (distance < minDistance) {
                    minDistance = distance;
                    nearest = q;
                    marker = pixel;
                    markerColor = color;
                }
            }
            p.setPen(QPen(color, dp(2), Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
            if (trace.size() == 1) p.drawPoint(trace.front());
            else p.drawPolyline(trace);
            p.drawText(QPointF(labelX, fm.ascent() + dp(6)), name);
            labelX += fm.horizontalAdvance(name) + dp(22);
        };
        draw(first, ink.blue, yLabel);
        if (!second.isEmpty()) draw(second, ink.teal, y2Label);
        if (tracking || seek) {
            p.setPen(QPen(ink.paper, dp(1)));
            p.setBrush(markerColor);
            p.drawEllipse(marker, dp(4), dp(4));
            const QString value = num(nearest.x(), 6) + "  ·  " + num(nearest.y(), 7);
            const int w = width() - labelX - dp(12);
            p.setPen(markerColor);
            p.drawText(QRectF(labelX, dp(5), w, h), Qt::AlignVCenter | Qt::AlignRight,
                       fm.elidedText(value, Qt::ElideRight, w));
        }
    }
};

class OutputModel final : public QAbstractTableModel {
public:
    QStringList titles;
    QJsonArray rows;
    explicit OutputModel(QObject* parent) : QAbstractTableModel(parent) {}
    int rowCount(const QModelIndex& parent) const override { return parent.isValid() ? 0 : int(rows.size()); }
    int columnCount(const QModelIndex& parent) const override { return parent.isValid() ? 0 : int(titles.size()); }
    QVariant data(const QModelIndex& idx, int role) const override {
        if (role == Qt::TextAlignmentRole) return int(Qt::AlignRight | Qt::AlignVCenter);
        if (role != Qt::DisplayRole || !idx.isValid()) return {};
        const auto value = rows.at(idx.row()).toArray().at(idx.column());
        return value.isDouble() ? num(value.toDouble(), 10) : QString{};
    }
    QVariant headerData(int section, Qt::Orientation orientation, int role) const override {
        if (role != Qt::DisplayRole) return {};
        return orientation == Qt::Horizontal ? titles.value(section) : QString::number(section + 1);
    }
};

QString exportCsv(QWidget* owner, const QString& name, QStringList titles, const QJsonArray& rows) {
    QFileDialog dialog(owner, "导出 CSV", name + ".csv", "CSV (*.csv)");
    dialog.setAcceptMode(QFileDialog::AcceptSave);
    dialog.setDefaultSuffix("csv");
    if (dialog.exec() != QDialog::Accepted || dialog.selectedFiles().isEmpty()) return {};
    const auto path = dialog.selectedFiles().front();
    QSaveFile file(path);
    if (!file.open(QIODevice::WriteOnly)) return file.errorString();
    for (auto& s : titles) s = '"' + s.replace("\"", "\"\"") + '"';
    QByteArray buffer = QByteArray::fromHex("efbbbf") + titles.join(',').toUtf8() + "\r\n";
    for (const auto& row : rows) {
        const auto a = row.toArray();
        for (int j = 0; j < titles.size(); ++j) {
            if (j) buffer += ',';
            if (a.at(j).isDouble()) buffer += QByteArray::number(a.at(j).toDouble(), 'g', 17);
        }
        buffer += "\r\n";
        if (buffer.size() > 65536) {
            if (file.write(buffer) != buffer.size()) return file.errorString();
            buffer.clear();
        }
    }
    if (file.write(buffer) != buffer.size() || !file.commit()) return file.errorString();
    return {};
}

QPushButton* action(const QString& text, QHBoxLayout* row, const std::function<void()>& callback) {
    auto* button = new QPushButton(text);
    button->setAutoDefault(false);
    QObject::connect(button, &QPushButton::clicked, button, callback);
    row->addWidget(button);
    return button;
}

class InterfaceDialog final : public QDialog {
public:
    QJsonObject draft;
    explicit InterfaceDialog(QWidget* parent, const QJsonObject& config, const QJsonObject& result)
        : QDialog(parent) {
        setObjectName("slidingInterfaceDialog");
        setWindowTitle("滑动界面机构");
        setWindowFlag(Qt::WindowMaximizeButtonHint);
        auto* root = new QVBoxLayout(this);
        root->addWidget(pages, 1);
        pages->addTab(designPage(), "设计与分析");
        const bool hasResults = !result["rows"].toArray().isEmpty() && result["columns"].toArray().size() >= 2;
        if (hasResults) {
            pages->addTab(resultsPage(result), "计算结果");
            pages->setCurrentIndex(1);
        }
        auto* footer = new QHBoxLayout;
        root->addLayout(footer);
        message->setWordWrap(true);
        message->setTextInteractionFlags(Qt::TextSelectableByMouse);
        message->setStyleSheet(palette().color(QPalette::Window).lightness() < 128 ?
                               "color:#ffad8c;" : "color:#a63212;");
        footer->addWidget(message, 1);
        run = action("新建并计算", footer, [this] {
            if (refresh()) accept();
        });
        run->setObjectName("runSlidingInterface");
        run->setToolTip("使用当前设计参数新建工程并计算");
        run->setDefault(true);
        action("关闭", footer, [this] { reject(); });
        debounce.setSingleShot(true);
        debounce.setInterval(120);
        connect(&debounce, &QTimer::timeout, this, [this] { refresh(); });
        connect(preset, &QComboBox::currentIndexChanged, this, [this] {
            if (loading) return;
            if (pages->count() > 1) pages->setTabText(1, "上次计算结果");
            if (preset->currentData() == "custom") {
                editor->setCurrentWidget(dataPage);
                changed();
            } else {
                applyPreset(preset->currentData().toString(), {});
            }
        });
        connect(mode, &QComboBox::currentIndexChanged, this, [this] {
            updateFields();
            if (!loading && mode->currentData() == "drop")
                seekPosition(numbers["startMm"]->value());
            changed();
        });
        connect(input, &QComboBox::currentIndexChanged, this, [this] {
            updateFields();
            changed(true);
        });
        connect(interpolation, &QComboBox::currentIndexChanged, this, [this] { changed(true); });
        connect(points, &QTableWidget::cellChanged, this, [this] { changed(true); });
        applyPreset(config["preset"].toString("trilinear"), config);
        resize(dps(1130, 755).boundedTo(screen()->availableGeometry().size() - dps(38, 70)));
    }

private:
    QJsonObject base, preview;
    QHash<QString, QDoubleSpinBox*> numbers;
    QComboBox *preset = new QComboBox, *mode = new QComboBox, *input = new QComboBox;
    QComboBox *interpolation = new QComboBox, *curve = new QComboBox, *assembly = new QComboBox;
    QTabWidget *pages = new QTabWidget, *editor = new QTabWidget;
    QTableWidget* points = new QTableWidget(0, 2);
    QWidget* dataPage = new QWidget;
    Mechanism* mechanism = new Mechanism;
    Trace* diagram = new Trace;
    QSlider* slider = new QSlider(Qt::Horizontal);
    QLabel *position = new QLabel, *message = new QLabel;
    QPushButton *run = nullptr, *saveDesign = nullptr;
    QFormLayout *geometry = nullptr, *analysis = nullptr;
    QLabel* designNote = new QLabel;
    QTimer debounce;
    bool loading = true;

    QFormLayout* form(const QString& title) {
        auto* scroll = new QScrollArea;
        scroll->setWidgetResizable(true);
        scroll->setFrameShape(QFrame::NoFrame);
        auto* body = new QWidget;
        auto* layout = new QFormLayout(body);
        layout->setFieldGrowthPolicy(QFormLayout::AllNonFixedFieldsGrow);
        layout->setLabelAlignment(Qt::AlignLeft | Qt::AlignVCenter);
        layout->setVerticalSpacing(dp(9));
        scroll->setWidget(body);
        editor->addTab(scroll, title);
        return layout;
    }

    void field(QFormLayout* layout, const QString& key, const QString& title, const QString& unit,
               double minimum, double maximum, int digits, double step = 1.) {
        auto* box = new NumberBox;
        box->setObjectName("sliding_" + key);
        box->setDecimals(digits);
        box->setRange(minimum, maximum);
        box->setSingleStep(step);
        box->setKeyboardTracking(false);
        box->setGroupSeparatorShown(false);
        box->setMinimumWidth(dp(145));
        box->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Fixed);
        numbers.insert(key, box);
        const auto label = unit.isEmpty() ? title : title + " (" + unit + ")";
        if (key == "designTension") {
            auto* row = new QHBoxLayout;
            row->addWidget(box);
            row->addWidget(designNote);
            layout->addRow(label, row);
        } else {
            layout->addRow(label, box);
        }
        connect(box, &QDoubleSpinBox::valueChanged, this, [this, key] {
            if (loading) return;
            if (key == "speed") updateFields();
            if (key == "startMm") seekPosition(numbers[key]->value());
            changed();
        });
    }

    void addControls() {
        geometry = form("机构");
        assembly->addItem("双滑板 · 论文装配","paper");
        assembly->addItem("单轨 · 简化模型","simple");
        assembly->setObjectName("sliding_assembly");
        geometry->addRow("模型",assembly);
        field(geometry,"offsetXMm","滚轮轴半间距","mm",.01,1.e4,3);
        field(geometry,"offsetYMm","滚轮横向偏距","mm",.01,1.e4,3);
        for (auto key:{"offsetXMm","offsetYMm"})
            numbers[key]->setToolTip("按图 1 与补充图 3 估算，可填入实际尺寸。上下滑板厚度各 5 mm。");
        connect(assembly,&QComboBox::currentIndexChanged,this,[this] {
            if(!loading) { updateFields(); changed(true); }
        });
        field(geometry, "halfSpanMm", "锚点半间距", "mm", .001, 1.e5, 3);
        field(geometry, "referenceMm", "中位轮心高度", "mm", .001, 1.e5, 3);
        field(geometry, "pulleyMm", "滑轮半径", "mm", .001, 1.e4, 3, .5);
        field(geometry, "rollerMm", "滚轮半径", "mm", .001, 1.e4, 3, .5);
        field(geometry, "stiffness", "索簧刚度", "N/m", .001, 1.e10, 3, 100.);
        field(geometry, "designTension", "设计预拉力", "N", 0., 1.e7, 4, 5.);
        field(geometry, "tension", "工作预拉力", "N", 0., 1.e7, 4, 5.);
        field(geometry, "mu", "单界面摩擦系数 μ", {}, 0., .999999, 6, .001);
        numbers["designTension"]->setToolTip("按目标载荷反解轮廓时采用的中位索力");
        numbers["tension"]->setToolTip("计算时使用的实际预拉力。三折线取中位，两种落锤预设取能量最低点。");
        numbers["mu"]->setToolTip("输入每个界面的摩擦系数。两处界面等效阻力采用 2μ，设为 0 可关闭摩擦。");
        addPointsPage();
        analysis = form("分析");
        field(analysis, "samples", "采样点数", {}, 3, 10001, 0, 2.);
        field(analysis, "startMm", "起始位置", "mm", 0., 2.e5, 5);
        field(analysis, "duration", "持续时间", "s", .000001, 1.e4, 6, .1);
        field(analysis, "timeStep", "时间步长", "ms", .000001, 1.e4, 6, .01);
        field(analysis, "carriageMass", "滑座等效质量", "kg", .000001, 1.e6, 6, .01);
        numbers["carriageMass"]->setToolTip("落锤模式下为平面滑座总质量，预设值为试算参数，需按实物标定。位移时程的横向导向座和滚轮各取此数值。");
        field(analysis, "contactStiffness", "接触刚度", "N/m", .001, 1.e12, 2, 1.e5);
        field(analysis, "contactDamping", "接触阻尼比", {}, 0., 5., 5, .05);
        field(analysis, "hammerMass", "落锤质量", "kg", .000001, 1.e6, 6, .1);
        field(analysis, "heightMm", "落锤高度", "mm", 0., 1.e6, 3, 10.);
        field(analysis, "speed", "冲击初速度", "m/s", 0., 1.e5, 5, .1);
        numbers["speed"]->setSpecialValueText("按落高计算");
        numbers["speed"]->setToolTip("沿 +X 方向冲击。初速度为 0 时按落高折算，填正值可直接指定速度。");
        numbers["startMm"]->setToolTip("从工作面起点计量。图 4 双稳态从第一势阱开始，多稳态从第二势阱开始。");
        field(analysis, "impactStiffness", "冲击刚度", "N/m", .001, 1.e12, 2, 1.e4);
        field(analysis, "impactDamping", "冲击阻尼比", {}, 0., 5., 5, .05);
    }

    void updateFields() {
        const auto type = input->currentData().toString();
        points->setHorizontalHeaderLabels({"位移 (mm)", type == "energy" ? "能量 (J)" :
                                           type == "center" ? "轮心高度 (mm)" : "载荷 (N)"});
        numbers["designTension"]->setVisible(type == "force");
        designNote->setVisible(type != "force");
        designNote->setText(type == "energy" ? "由目标能量确定" : "按输入轨迹建模");
        const bool drop = mode->currentData() == "drop";
        const bool cycle = mode->currentData() == "cycle";
        for(auto key:{"offsetXMm","offsetYMm"}) geometry->setRowVisible(numbers[key],assembly->currentData()=="paper");
        for (auto key : {"startMm", "hammerMass", "heightMm", "speed", "impactStiffness", "impactDamping"})
            analysis->setRowVisible(numbers[key], drop);
        numbers["heightMm"]->setEnabled(numbers["speed"]->value() == 0.);
        auto* duration = numbers["duration"];
        auto* durationLabel = qobject_cast<QLabel*>(analysis->labelForField(duration));
        durationLabel->setText(cycle ? "循环伪时间 (s)" : "持续时间 (s)");
        duration->setToolTip(cycle ? "准静态伪时间标记加载进度，不计惯性。"
                                   : drop ? "从冲击开始计时。" : "往返加载的总时长，前半程加载，后半程卸载。");
        for (auto key : {"timeStep", "carriageMass", "contactDamping"})
            analysis->setRowVisible(numbers[key], !cycle);
    }

    void setPoints(const QJsonArray& values) {
        const QSignalBlocker block(points);
        points->setRowCount(int(values.size()));
        for (int i = 0; i < values.size(); ++i) {
            const auto row = values[i].toArray();
            for (int j = 0; j < 2; ++j) {
                auto* cell = new QTableWidgetItem(row.at(j).isDouble() ? num(row.at(j).toDouble(), 12) : QString{});
                if (row.at(j).isDouble()) cell->setData(Qt::UserRole, row.at(j).toDouble());
                cell->setTextAlignment(Qt::AlignCenter);
                points->setItem(i, j, cell);
            }
        }
    }

    void pastePoints() {
        const auto lines = QApplication::clipboard()->text().split(QRegularExpression("[\\r\\n]+"), Qt::SkipEmptyParts);
        const QRegularExpression delim("[\\s,，;；]+");
        QJsonArray values;
        for (int i = 0; i < lines.size(); ++i) {
            const auto text = lines[i].trimmed();
            if (text.isEmpty()) continue;
            const auto tokens = text.split(delim, Qt::SkipEmptyParts);
            bool okX = false, okY = false;
            const auto x = tokens.value(0).toDouble(&okX), y = tokens.value(1).toDouble(&okY);
            if (!i && !okX && !okY && text.contains(QRegularExpression("\\p{L}"))) continue;
            if (tokens.size() != 2 || !okX || !okY || !std::isfinite(x) || !std::isfinite(y)) {
                message->setText(QStringLiteral("剪贴板第 %1 行需要两列数值。").arg(i + 1));
                return;
            }
            values.push_back(QJsonArray{x, y});
        }
        if (values.size() < 2) {
            message->setText("请复制两列数据，至少两行。");
            return;
        }
        setPoints(values);
        changed(true);
    }

    void addPointsPage() {
        editor->addTab(dataPage, "目标曲线");
        auto* column = new QVBoxLayout(dataPage);
        auto* form = new QFormLayout;
        form->setFieldGrowthPolicy(QFormLayout::AllNonFixedFieldsGrow);
        input->setObjectName("sliding_input");
        input->addItem("载荷 · 位移", "force");
        input->addItem("能量 · 位移", "energy");
        input->addItem("轮心轨迹", "center");
        interpolation->setObjectName("sliding_interpolation");
        interpolation->addItem("线性", "linear");
        interpolation->addItem("保形三次 Hermite", "pchip");
        interpolation->addItem("三次样条", "spline");
        form->addRow("输入", input);
        form->addRow("插值", interpolation);
        column->addLayout(form);
        points->setObjectName("sliding_points");
        points->setSelectionBehavior(QAbstractItemView::SelectRows);
        points->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
        points->verticalHeader()->setDefaultSectionSize(dp(30));
        points->setToolTip("位移从 0 开始并严格递增，最后一点决定总行程。可从表格中复制两列数据后粘贴。");
        column->addWidget(points, 1);
        auto* row = new QHBoxLayout;
        column->addLayout(row);
        action("插入", row, [this] {
            const int index = std::clamp(points->currentRow() + 1, 0, std::max(0, points->rowCount() - 1));
            const int target = index == 0 && points->rowCount() >= 2 ? 1 : index;
            points->insertRow(target);
            for (int i = 0; i < 2; ++i) {
                const auto* a = points->item(target - 1, i);
                const auto* b = points->item(target + 1, i);
                auto* item = new QTableWidgetItem;
                if (a && b) item->setText(num((a->text().toDouble() + b->text().toDouble()) * .5, 12));
                item->setTextAlignment(Qt::AlignCenter);
                points->setItem(target, i, item);
            }
            points->setCurrentCell(target, 0);
            points->editItem(points->item(target, 0));
            changed(true);
        });
        action("删除", row, [this] {
            auto rows = points->selectionModel()->selectedRows();
            std::sort(rows.begin(), rows.end(), [](const auto& a, const auto& b) { return a.row() > b.row(); });
            for (const auto& idx : rows) points->removeRow(idx.row());
            if (!rows.empty()) changed(true);
        });
        action("粘贴两列", row, [this] { pastePoints(); })->setToolTip("用剪贴板中的两列数据替换目标曲线");
        auto* paste = new QShortcut(QKeySequence::Paste, points);
        paste->setContext(Qt::WidgetShortcut);
        connect(paste, &QShortcut::activated, this, &InterfaceDialog::pastePoints);
    }

    QWidget* designPage() {
        auto* page = new QWidget;
        auto* layout = new QVBoxLayout(page);
        auto* row = new QHBoxLayout;
        preset->setObjectName("sliding_preset");
        preset->addItem("三折线", "trilinear");
        preset->addItem("双稳态 · 图 2", "bistable");
        preset->addItem("双稳态 · 图 4", "drop_bistable");
        preset->addItem("多稳态 · 图 4", "multistable");
        preset->addItem("自定义", "custom");
        mode->setObjectName("sliding_mode");
        mode->addItem("准静态加载与卸载", "cycle");
        mode->addItem("动力位移加载", "drive");
        mode->addItem("落锤冲击", "drop");
        row->addWidget(new QLabel("机构预设"));
        row->addWidget(preset, 1);
        row->addSpacing(dp(16));
        row->addWidget(new QLabel("分析方式"));
        row->addWidget(mode, 1);
        layout->addLayout(row);
        auto* splitter = new QSplitter;
        splitter->setChildrenCollapsible(false);
        layout->addWidget(splitter, 1);
        editor->setMinimumWidth(dp(320));
        addControls();
        splitter->addWidget(editor);
        auto* right = new QWidget;
        right->setMinimumWidth(dp(400));
        auto* previewLayout = new QVBoxLayout(right);
        previewLayout->setContentsMargins(dp(9), 0, 0, 0);
        mechanism->setMinimumHeight(dp(185));
        previewLayout->addWidget(mechanism, 6);
        auto* sliderBar = new QHBoxLayout;
        sliderBar->addWidget(new QLabel("位移"));
        slider->setObjectName("sliding_position");
        sliderBar->addWidget(slider, 1);
        position->setMinimumWidth(dp(82));
        position->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
        sliderBar->addWidget(position);
        previewLayout->addLayout(sliderBar);
        auto* traceBar = new QHBoxLayout;
        curve->addItem("目标载荷");
        curve->addItem("轮心与工作面");
        curve->setObjectName("sliding_curve");
        traceBar->addWidget(curve);
        traceBar->addStretch();
        saveDesign = action("导出轮廓 CSV", traceBar, [this] { exportProfile(); });
        previewLayout->addLayout(traceBar);
        previewLayout->addWidget(diagram, 5);
        splitter->addWidget(right);
        splitter->setSizes({dp(342), dp(700)});
        splitter->setStretchFactor(1, 1);
        slider->setRange(0, 10000);
        slider->setValue(slider->maximum() / 2);
        connect(slider, &QSlider::valueChanged, this, [this] { moveRoller(); });
        connect(curve, &QComboBox::currentIndexChanged, this, [this] { drawTrace(); });
        diagram->seek = [this](double x) { seekPosition(x); };
        return page;
    }

    void exportProfile() {
        const auto a = preview["centerMm"].toArray(), b = preview["surfaceMm"].toArray(),
                   c = preview["target"].toArray();
        QJsonArray rows;
        for (int i = 0; i < std::max({a.size(), b.size(), c.size()}); ++i) {
            QJsonArray row;
            for (const auto* columns : {&a, &b, &c}) {
                const auto pair = columns->at(i).toArray();
                row.append(pair.at(0));
                row.append(pair.at(1));
            }
            rows.append(row);
        }
        message->setText(exportCsv(this, "滑动界面轮廓", {"轮心 X (mm)", "轮心 Y (mm)", "工作面 X (mm)",
                                                    "工作面 Y (mm)", "位移 (mm)", "目标载荷 (N)"}, rows));
    }

    void seekPosition(double x) {
        if (mechanism->center.isEmpty()) return;
        const auto fraction = std::clamp(x / mechanism->center.last().x(), 0., 1.);
        slider->setValue(qRound(fraction * slider->maximum()));
    }

    void moveRoller() {
        const auto& path = mechanism->center;
        if (path.isEmpty()) {
            position->clear();
            return;
        }
        const double x = slider->value() * path.last().x() / slider->maximum();
        auto it = std::lower_bound(path.cbegin(), path.cend(), x, [](const auto& q, double u) { return q.x() < u; });
        if (it == path.cend() || (it != path.cbegin() && x - (it - 1)->x() < it->x() - x)) --it;
        mechanism->index = int(it - path.cbegin());
        diagram->cursor = it->x();
        position->setText(num(it->x(), 6) + " mm");
        mechanism->update();
        diagram->update();
    }

    void drawTrace() {
        if (curve->currentIndex() == 0) {
            diagram->first = xy(preview["target"].toArray());
            diagram->second.clear();
            diagram->yLabel = "载荷 (N)";
        } else {
            diagram->first = mechanism->center;
            diagram->second = mechanism->surface;
            diagram->yLabel = "轮心 (mm)";
            diagram->y2Label = "工作面 (mm)";
        }
        diagram->xLabel = "位移 (mm)";
        diagram->update();
    }

    void applyPreset(const QString& name, const QJsonObject& initial) {
        loading = true;
        try {
            const auto values = defaults(name);
            // Keep extension fields that the editor does not own.
            for (auto it = values.begin(); it != values.end(); ++it) base[it.key()] = it.value();
            for (auto it = initial.begin(); it != initial.end(); ++it) base[it.key()] = it.value();
            const auto select = [&](QComboBox* box, const char* key) {
                const int i = box->findData(base[key].toString());
                if (i < 0) throw std::runtime_error(QStringLiteral("无法识别 %1。").arg(key).toStdString());
                box->setCurrentIndex(i);
            };
            select(preset, "preset");
            select(assembly, "assembly");
            select(input, "input");
            select(interpolation, "interpolation");
            select(mode, "mode");
            for (auto it = numbers.begin(); it != numbers.end(); ++it) {
                auto* box = it.value();
                box->setValue(base[it.key()].toDouble() * (it.key() == "timeStep" ? 1000. : 1.));
                // Do not round an unedited physical parameter to the spin box precision.
                box->setProperty("initial", box->value());
            }
            setPoints(base["points"].toArray());
            updateFields();
            loading = false;
            if (refresh()) {
                if (mode->currentData() == "drop") seekPosition(base["startMm"].toDouble());
                else slider->setValue(slider->maximum() / 2);
            }
        } catch (const std::exception& e) {
            loading = false;
            invalidate(QString::fromUtf8(e.what()));
        }
    }

    QJsonObject collect() const {
        auto config = base;
        config["preset"] = preset->currentData().toString();
        config["assembly"] = assembly->currentData().toString();
        config["mode"] = mode->currentData().toString();
        config["input"] = input->currentData().toString();
        config["interpolation"] = interpolation->currentData().toString();
        for (auto it = numbers.cbegin(); it != numbers.cend(); ++it) {
            const double value = it.value()->value();
            if (it.value()->property("initial").toDouble() != value)
                config[it.key()] = value / (it.key() == "timeStep" ? 1000. : 1.);
        }
        QJsonArray data;
        double previous = -1.;
        for (int i = 0; i < points->rowCount(); ++i) {
            QJsonArray row;
            for (int j = 0; j < 2; ++j) {
                bool ok = false;
                const auto* item = points->item(i, j);
                const double value = item ? item->text().trimmed().toDouble(&ok) : 0.;
                if (!ok || !std::isfinite(value))
                    throw std::runtime_error(QStringLiteral("目标曲线第 %1 行需要两列数值。").arg(i + 1).toStdString());
                const auto original = item->data(Qt::UserRole);
                row.append(original.isValid() && item->text() == num(original.toDouble(), 12)
                               ? original.toDouble() : value);
            }
            const double x = row.at(0).toDouble();
            if (i && x <= previous)
                throw std::runtime_error(QStringLiteral("第 %1 行的位移须大于前一行。").arg(i + 1).toStdString());
            previous = x;
            data.append(row);
        }
        if (data.size() < 2 || data.at(0).toArray().at(0).toDouble() != 0.)
            throw std::runtime_error("目标曲线须有至少两行，位移从 0 mm 开始并严格递增。");
        if (config["mode"] == "drop" && config["startMm"].toDouble() > previous)
            throw std::runtime_error("落锤起始位置超出目标曲线行程。");
        config["points"] = data;
        if (config["mode"] != "cycle") {
            const double dt = config["timeStep"].toDouble();
            const double t = config["duration"].toDouble();
            if (dt <= 0. || t < dt || t / dt > 2.e6)
                throw std::runtime_error("请将时间步数设置为 1 至 2000000。");
        }
        if (config["mode"] == "drop" && config["speed"].toDouble() == 0. && config["heightMm"].toDouble() <= 0.)
            throw std::runtime_error("请指定正的冲击初速度或落锤高度。");
        return config;
    }

    void changed(bool custom = false) {
        if (loading) return;
        if (pages->count() > 1) pages->setTabText(1, "上次计算结果");
        if (custom) {
            const QSignalBlocker block(preset);
            preset->setCurrentIndex(preset->findData("custom"));
        }
        saveDesign->setEnabled(false);
        debounce.start();
    }

    void invalidate(const QString& reason) {
        message->setText(reason);
        preview = {};
        mechanism->center.clear();
        mechanism->surface.clear();
        mechanism->update();
        drawTrace();
        position->clear();
        slider->setEnabled(false);
        saveDesign->setEnabled(false);
        run->setEnabled(false);
    }

    bool refresh() {
        debounce.stop();
        try {
            draft = collect();
            preview = profile(draft);
            mechanism->center = xy(preview["centerMm"].toArray());
            mechanism->surface = xy(preview["surfaceMm"].toArray());
            if (mechanism->center.isEmpty() || mechanism->surface.isEmpty())
                throw std::runtime_error("未生成有效轮廓。");
            mechanism->assembly = draft["assembly"]=="paper";
            mechanism->dx = draft["offsetXMm"].toDouble();
            mechanism->dy = draft["offsetYMm"].toDouble();
            mechanism->halfSpan = draft["halfSpanMm"].toDouble();
            mechanism->pulley = draft["pulleyMm"].toDouble();
            mechanism->roller = draft["rollerMm"].toDouble();
            drawTrace();
            moveRoller();
            message->setText(preview["warning"].toString());
            slider->setEnabled(true);
            run->setEnabled(true);
            saveDesign->setEnabled(true);
            return true;
        } catch (const std::exception& e) {
            invalidate(QString::fromUtf8(e.what()));
            return false;
        }
    }

    QWidget* resultsPage(const QJsonObject& result) {
        auto* page = new QWidget;
        auto* layout = new QVBoxLayout(page);
        auto* model = new OutputModel(page);
        for (const auto& col : result["columns"].toArray()) model->titles.append(col.toString());
        model->rows = result["rows"].toArray();
        QString summary = result["summary"].toString().trimmed();
        if (!result["completed"].toBool(true))
            summary.prepend("计算未完成，以下为已求解区间。\n");
        if (!summary.isEmpty()) {
            auto* report = new QPlainTextEdit(summary);
            report->setReadOnly(true);
            const auto lines = std::clamp(1 + int(summary.count('\n')), 2, 5);
            report->setMaximumHeight(lines * report->fontMetrics().lineSpacing() + dp(19));
            report->setObjectName("sliding_summary");
            layout->addWidget(report);
        }
        auto* fields = new QHBoxLayout;
        layout->addLayout(fields);
        auto* x = new QComboBox;
        auto* y = new QComboBox;
        auto* compare = new QComboBox;
        compare->setObjectName("sliding_compare");
        compare->setToolTip("在同一坐标轴上叠加相同单位的曲线");
        x->setObjectName("sliding_x");
        y->setObjectName("sliding_y");
        x->addItems(model->titles);
        y->addItems(model->titles);
        y->setCurrentIndex(1);
        fields->addWidget(new QLabel("横坐标"));
        fields->addWidget(x, 1);
        fields->addSpacing(dp(10));
        fields->addWidget(new QLabel("纵坐标"));
        fields->addWidget(y, 1);
        fields->addSpacing(dp(10));
        fields->addWidget(new QLabel("对比"));
        fields->addWidget(compare, 1);
        action("导出结果 CSV", fields, [this, model] {
            message->setText(exportCsv(this, "滑动界面计算结果", model->titles, model->rows));
        });
        auto* split = new QSplitter(Qt::Vertical);
        auto* chart = new Trace;
        split->addWidget(chart);
        auto* table = new QTableView;
        table->setModel(model);
        table->setAlternatingRowColors(true);
        table->verticalHeader()->setDefaultSectionSize(dp(27));
        table->horizontalHeader()->setDefaultSectionSize(dp(139));
        if (model->titles.size() <= 5) table->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
        split->addWidget(table);
        split->setSizes({dp(320), dp(175)});
        layout->addWidget(split, 1);
        const auto redraw = [chart, x, y, compare, model] {
            chart->xLabel = x->currentText();
            chart->yLabel = y->currentText();
            chart->first = xy(model->rows, x->currentIndex(), y->currentIndex());
            chart->y2Label = compare->currentText();
            const int second = compare->currentData().toInt();
            chart->second = second < 0 ? QPolygonF{} : xy(model->rows, x->currentIndex(), second);
            chart->update();
        };
        connect(x, &QComboBox::currentIndexChanged, this, redraw);
        const auto rebuildChoices = [model, y, compare, redraw] {
            QSignalBlocker block(compare);
            compare->clear();
            compare->addItem("无", -1);
            const QString label = y->currentText();
            const int unit = int(label.lastIndexOf('('));
            if (unit >= 0) {
                for (int i = 0; i < model->titles.size(); ++i)
                    if (i != y->currentIndex() && model->titles[i].endsWith(label.mid(unit)))
                        compare->addItem(model->titles[i], i);
            }
            if (label == "轴向反力 (N)") compare->setCurrentText("目标力 (N)");
            if (label == "落锤位移 (mm)") compare->setCurrentText("滑座位移 (mm)");
            compare->setEnabled(compare->count() > 1);
            redraw();
        };
        connect(y, &QComboBox::currentIndexChanged, this, rebuildChoices);
        connect(compare, &QComboBox::currentIndexChanged, this, redraw);
        rebuildChoices();
        return page;
    }
};
} // namespace

bool editSlidingInterface(QWidget* parent, QJsonObject& config, const QJsonObject& result) {
    InterfaceDialog dialog(parent, config, result);
    if (dialog.exec() != QDialog::Accepted) return false;
    config = dialog.draft;
    return true;
}

} // namespace gt::ui
