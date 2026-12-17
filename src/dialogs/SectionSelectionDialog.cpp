#include <QCoreApplication>
#include "dialogs/SectionSelectionDialog.h"
#include "model/SectionGeometry.h"

#include <QComboBox>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QMessageBox>
#include <QPainter>
#include <QPainterPath>
#include <QPaintEvent>
#include <QStackedWidget>
#include <QStandardItemModel>
#include <QVBoxLayout>

#include <algorithm>
#include <cmath>
#include <vector>

#include "ui/UiHelpers.h"
#include "ui/UiScale.h"
#include "ui/UnitValueWidget.h"

namespace {

constexpr double kPi = 3.141592653589793238462643383279502884;
constexpr double kDefaultElasticModulus = 2.06e11;
constexpr double kDefaultCableElasticModulus = 1.95e11;
constexpr double kDefaultCableFillRatio = 0.75;
constexpr int kCustomCatalogEntry = -1;
constexpr int kCatalogHeaderEntry = -2;

struct GeometryField {
    QString key;
    QString label;
    double defaultValue = 0.0;
};

// Editable dimensions per shape, in the order they appear in the form and in
// generated section names.
struct ShapeForm {
    QString namePrefix;
    std::vector<GeometryField> fields;
};

const ShapeForm& shapeForm(const QString& shape) {
    static const QHash<QString, ShapeForm> forms = {
        {"circular", {"", {{"outerDiameter", "外径 D", 0.1}, {"innerDiameter", "内径 d", 0.0}}}},
        {"rectangular",
         {"",
          {{"outerWidth", "外宽 B", 0.1},
           {"outerHeight", "外高 H", 0.1},
           {"innerWidth", "内宽 b", 0.0},
           {"innerHeight", "内高 h", 0.0}}}},
        {"box",
         {"箱形",
          {{"outerHeight", "高度 H", 0.3},
           {"outerWidth", "宽度 B", 0.2},
           {"webThickness", "腹板厚 tw", 0.01},
           {"flangeThickness", "翼缘厚 tf", 0.012}}}},
        {"h",
         {"H",
          {{"height", "高度 H", 0.3},
           {"flangeWidth", "翼缘宽 B", 0.15},
           {"webThickness", "腹板厚 tw", 0.008},
           {"flangeThickness", "翼缘厚 tf", 0.012}}}},
        {"mono_i",
         {"不等工",
          {{"height", "高度 H", 0.5},
           {"topFlangeWidth", "上翼缘宽 B1", 0.2},
           {"topFlangeThickness", "上翼缘厚 t1", 0.012},
           {"bottomFlangeWidth", "下翼缘宽 B2", 0.3},
           {"bottomFlangeThickness", "下翼缘厚 t2", 0.016},
           {"webThickness", "腹板厚 tw", 0.008}}}},
        {"channel",
         {"槽",
          {{"height", "高度 H", 0.2},
           {"flangeWidth", "翼缘宽 B", 0.075},
           {"webThickness", "腹板厚 tw", 0.009},
           {"flangeThickness", "翼缘厚 tf", 0.011}}}},
        {"lipped_channel",
         {"C",
          {{"height", "高度 H", 0.16},
           {"flangeWidth", "翼缘宽 B", 0.06},
           {"lipLength", "卷边 C", 0.02},
           {"thickness", "壁厚 t", 0.0025}}}},
        {"t",
         {"T",
          {{"height", "高度 H", 0.2},
           {"flangeWidth", "翼缘宽 B", 0.2},
           {"webThickness", "腹板厚 tw", 0.008},
           {"flangeThickness", "翼缘厚 tf", 0.012}}}},
        {"l", {"L", {{"width", "肢宽 B", 0.075}, {"height", "肢高 H", 0.075}, {"thickness", "厚度 t", 0.006}}}},
        {"double_angle",
         {"2L",
          {{"width", "单肢宽 B", 0.075},
           {"height", "肢高 H", 0.075},
           {"thickness", "厚度 t", 0.006},
           {"gap", "间距 s", 0.01}}}},
        {"cross",
         {"十字",
          {{"height", "竖板高 H", 0.3},
           {"width", "横板宽 B", 0.3},
           {"webThickness", "竖板厚 tw", 0.012},
           {"flangeThickness", "横板厚 tf", 0.012}}}},
    };
    static const ShapeForm empty;
    const auto it = forms.constFind(shape);
    return it != forms.constEnd() ? it.value() : empty;
}

// Catalog shape whose records feed a dialog shape (double angles reuse angles).
QString catalogShapeFor(const QString& shape) {
    return shape == QStringLiteral("double_angle") ? QStringLiteral("l") : shape;
}

// Parameters copied from a catalog record on top of the editable fields.
const QStringList& catalogExtraKeys() {
    static const QStringList keys = {QStringLiteral("rootRadius"),
                                     QStringLiteral("toeRadius"),
                                     QStringLiteral("flangeSlope"),
                                     QStringLiteral("cornerRadius"),
                                     QStringLiteral("standard")};
    return keys;
}

double positiveOr(double value, double fallback) {
    return std::isfinite(value) && value > 0.0 ? value : fallback;
}

double nonNegativeOr(double value, double fallback) {
    return std::isfinite(value) && value >= 0.0 ? value : fallback;
}

gt::ui::UnitValueWidget* makeLengthSpin(QWidget* parent, double value) {
    auto* spin = new gt::ui::UnitValueWidget(gt::units::Quantity::Length, parent);
    spin->setRange(0.0, 1.0e6);
    spin->setDecimals(6);
    spin->setSiValue(value, QStringLiteral("mm"));
    return spin;
}

QString mmText(double value) {
    return QString::number(value * 1000.0, 'g', 6);
}

double jsonLength(const QJsonObject& object, const QString& key, double fallback) {
    const QJsonValue value = object.value(key);
    if (!value.isDouble()) {
        return fallback;
    }
    const double length = value.toDouble();
    return std::isfinite(length) && length >= 0.0 ? length : fallback;
}

} // namespace

class SectionDiagramWidget : public QWidget {
public:
    explicit SectionDiagramWidget(QWidget* parent = nullptr)
        : QWidget(parent) {
        setMinimumSize(gt::ui::dp(260), gt::ui::dp(250));
        setSizePolicy(QSizePolicy::Preferred, QSizePolicy::Expanding);
    }

    void setSectionKind(const QString& kind) {
        const QString normalized = kind.trimmed().toLower();
        if (sectionKind_ == normalized) {
            return;
        }
        sectionKind_ = normalized;
        update();
    }

protected:
    void paintEvent(QPaintEvent*) override {
        QPainter painter(this);
        painter.setRenderHint(QPainter::Antialiasing, true);
        painter.fillRect(rect(), palette().base());

        const QRectF panel = QRectF(rect()).adjusted(0.5, 0.5, -0.5, -0.5);
        painter.setPen(QPen(QColor(58, 69, 80), 1.0));
        painter.setBrush(Qt::NoBrush);
        painter.drawRoundedRect(panel, gt::ui::dp(6), gt::ui::dp(6));

        painter.setPen(QPen(QColor(176, 188, 200), gt::ui::dp(2)));
        painter.setBrush(QColor(86, 100, 114));

        const QRectF area = panel.adjusted(gt::ui::dp(28), gt::ui::dp(22), -gt::ui::dp(28), -gt::ui::dp(24));
        if (sectionKind_ == QStringLiteral("rectangular")) {
            drawRectangular(painter, area);
        } else if (sectionKind_ == QStringLiteral("box")) {
            drawBox(painter, area);
        } else if (sectionKind_ == QStringLiteral("h")) {
            drawH(painter, area);
        } else if (sectionKind_ == QStringLiteral("mono_i")) {
            drawMonoI(painter, area);
        } else if (sectionKind_ == QStringLiteral("channel")) {
            drawChannel(painter, area);
        } else if (sectionKind_ == QStringLiteral("lipped_channel")) {
            drawLippedChannel(painter, area);
        } else if (sectionKind_ == QStringLiteral("t")) {
            drawTee(painter, area);
        } else if (sectionKind_ == QStringLiteral("l")) {
            drawL(painter, area);
        } else if (sectionKind_ == QStringLiteral("double_angle")) {
            drawDoubleAngle(painter, area);
        } else if (sectionKind_ == QStringLiteral("cross")) {
            drawCross(painter, area);
        } else if (sectionKind_ == QStringLiteral("cable")) {
            drawCable(painter, area);
        } else {
            drawCircular(painter, area);
        }
    }

private:
    void drawLabel(QPainter& painter, const QPointF& pos, const QString& text) const {
        painter.save();
        QFont font = painter.font();
        font.setBold(true);
        painter.setFont(font);
        painter.setPen(QColor(201, 211, 220));
        const QRectF textRect(pos.x() - gt::ui::dp(18), pos.y() - gt::ui::dp(10), gt::ui::dp(36), gt::ui::dp(20));
        painter.drawText(textRect, Qt::AlignCenter, text);
        painter.restore();
    }

    void drawArrow(QPainter& painter, const QPointF& from, const QPointF& to, const QString& label) const {
        painter.save();
        QPen pen(QColor(154, 166, 178), 1.2);
        painter.setPen(pen);
        painter.setBrush(QColor(154, 166, 178));
        painter.drawLine(from, to);

        const auto drawHead = [&](const QPointF& tip, const QPointF& tail) {
            const double angle = std::atan2(tip.y() - tail.y(), tip.x() - tail.x());
            constexpr double headLength = 8.0;
            constexpr double headAngle = 0.55;
            const QPointF p1(tip.x() - headLength * std::cos(angle - headAngle),
                             tip.y() - headLength * std::sin(angle - headAngle));
            const QPointF p2(tip.x() - headLength * std::cos(angle + headAngle),
                             tip.y() - headLength * std::sin(angle + headAngle));
            QPolygonF head;
            head << tip << p1 << p2;
            painter.drawPolygon(head);
        };
        drawHead(from, to);
        drawHead(to, from);

        drawLabel(painter, QPointF((from.x() + to.x()) * 0.5, (from.y() + to.y()) * 0.5), label);
        painter.restore();
    }

    void drawWidthArrow(QPainter& painter, const QRectF& outer, const QString& label) const {
        drawArrow(painter,
                  QPointF(outer.left(), outer.bottom() + gt::ui::dp(18)),
                  QPointF(outer.right(), outer.bottom() + gt::ui::dp(18)),
                  label);
    }

    void drawHeightArrow(QPainter& painter, const QRectF& outer, const QString& label) const {
        drawArrow(painter,
                  QPointF(outer.right() + gt::ui::dp(18), outer.top()),
                  QPointF(outer.right() + gt::ui::dp(18), outer.bottom()),
                  label);
    }

    // Fills and outlines the union of overlapping pieces.
    void drawUnion(QPainter& painter, QPainterPath path) const {
        path.setFillRule(Qt::WindingFill);
        painter.drawPath(path.simplified());
    }

    static QRectF centeredRect(const QRectF& area, double widthRatio, double heightRatio) {
        return QRectF(area.center().x() - area.width() * widthRatio * 0.5,
                      area.center().y() - area.height() * heightRatio * 0.5,
                      area.width() * widthRatio,
                      area.height() * heightRatio);
    }

    void drawCircular(QPainter& painter, const QRectF& area) const {
        const qreal diameter = std::min(area.width(), area.height()) * 0.66;
        const QRectF outer(area.center().x() - diameter / 2.0,
                           area.center().y() - diameter / 2.0,
                           diameter,
                           diameter);
        painter.drawEllipse(outer);

        const QRectF inner = outer.adjusted(diameter * 0.22, diameter * 0.22, -diameter * 0.22, -diameter * 0.22);
        painter.save();
        painter.setBrush(palette().base());
        painter.setPen(QPen(QColor(120, 134, 148), 1.5, Qt::DashLine));
        painter.drawEllipse(inner);
        painter.restore();

        const qreal y = outer.bottom() + gt::ui::dp(18);
        drawArrow(painter, QPointF(outer.left(), y), QPointF(outer.right(), y), QStringLiteral("D"));
        drawLabel(painter, QPointF(inner.center().x(), inner.center().y()), QStringLiteral("d"));
    }

    void drawCable(QPainter& painter, const QRectF& area) const {
        const qreal diameter = std::min(area.width(), area.height()) * 0.72;
        const QPointF center = area.center();
        const qreal outerRadius = diameter / 2.0;
        const QRectF outer(center.x() - outerRadius,
                           center.y() - outerRadius,
                           diameter,
                           diameter);
        painter.save();
        painter.setBrush(Qt::NoBrush);
        painter.setPen(QPen(QColor(176, 188, 200), gt::ui::dp(2)));
        painter.drawEllipse(outer);

        const qreal strandRadius = outerRadius / 7.2;
        const qreal spacing = strandRadius * 2.0;
        painter.setBrush(QColor(230, 218, 174));
        painter.setPen(QPen(QColor(94, 82, 52), 1.0));
        for (int q = -3; q <= 3; ++q) {
            for (int r = -3; r <= 3; ++r) {
                const int s = -q - r;
                if (std::max({std::abs(q), std::abs(r), std::abs(s)}) > 3) {
                    continue;
                }
                const qreal x = center.x() + spacing * (static_cast<qreal>(q) + static_cast<qreal>(r) * 0.5);
                const qreal y = center.y() + spacing * (std::sqrt(3.0) * 0.5 * static_cast<qreal>(r));
                painter.drawEllipse(QPointF(x, y), strandRadius * 0.84, strandRadius * 0.84);
            }
        }
        painter.restore();

        const qreal y = outer.bottom() + gt::ui::dp(18);
        drawArrow(painter, QPointF(outer.left(), y), QPointF(outer.right(), y), QStringLiteral("D"));
        drawLabel(painter, QPointF(center.x(), outer.top() - gt::ui::dp(12)), QStringLiteral("1×37"));
    }

    void drawRectangular(QPainter& painter, const QRectF& area) const {
        const QRectF outer = centeredRect(area, 0.64, 0.64);
        painter.drawRect(outer);

        const QRectF inner = outer.adjusted(outer.width() * 0.22, outer.height() * 0.22,
                                            -outer.width() * 0.22, -outer.height() * 0.22);
        painter.save();
        painter.setBrush(palette().base());
        painter.setPen(QPen(QColor(120, 134, 148), 1.5, Qt::DashLine));
        painter.drawRect(inner);
        painter.restore();

        drawWidthArrow(painter, outer, QStringLiteral("B"));
        drawHeightArrow(painter, outer, QStringLiteral("H"));
        drawLabel(painter, QPointF(inner.center().x(), inner.bottom() + gt::ui::dp(13)), QStringLiteral("b"));
        drawLabel(painter, QPointF(inner.right() + gt::ui::dp(14), inner.center().y()), QStringLiteral("h"));
    }

    void drawBox(QPainter& painter, const QRectF& area) const {
        const QRectF outer = centeredRect(area, 0.54, 0.72);
        const qreal tw = outer.width() * 0.13;
        const qreal tf = outer.height() * 0.11;
        QPainterPath path;
        path.addRect(outer);
        path.addRect(outer.adjusted(tw, tf, -tw, -tf));
        painter.drawPath(path);

        drawWidthArrow(painter, outer, QStringLiteral("B"));
        drawHeightArrow(painter, outer, QStringLiteral("H"));
        drawLabel(painter, QPointF(outer.left() + tw + gt::ui::dp(16), outer.center().y()), QStringLiteral("tw"));
        drawLabel(painter, QPointF(outer.center().x(), outer.top() + tf + gt::ui::dp(12)), QStringLiteral("tf"));
    }

    void drawH(QPainter& painter, const QRectF& area) const {
        const QRectF outer = centeredRect(area, 0.56, 0.72);
        const qreal tf = outer.height() * 0.16;
        const qreal tw = outer.width() * 0.18;
        QPainterPath path;
        path.addRect(QRectF(outer.left(), outer.top(), outer.width(), tf));
        path.addRect(QRectF(outer.center().x() - tw / 2.0, outer.top(), tw, outer.height()));
        path.addRect(QRectF(outer.left(), outer.bottom() - tf, outer.width(), tf));
        drawUnion(painter, path);

        drawWidthArrow(painter, outer, QStringLiteral("B"));
        drawHeightArrow(painter, outer, QStringLiteral("H"));
        drawLabel(painter, QPointF(outer.center().x() + gt::ui::dp(24), outer.center().y()), QStringLiteral("tw"));
        drawLabel(painter, QPointF(outer.left() + gt::ui::dp(20), outer.top() + tf / 2.0), QStringLiteral("tf"));
    }

    void drawMonoI(QPainter& painter, const QRectF& area) const {
        QRectF outer = centeredRect(area, 0.6, 0.66);
        outer.translate(0.0, area.height() * 0.04);
        const qreal topWidth = outer.width() * 0.6;
        const qreal t1 = outer.height() * 0.12;
        const qreal t2 = outer.height() * 0.16;
        const qreal tw = outer.width() * 0.14;
        const QRectF top(outer.center().x() - topWidth / 2.0, outer.top(), topWidth, t1);
        QPainterPath path;
        path.addRect(top);
        path.addRect(QRectF(outer.center().x() - tw / 2.0, outer.top(), tw, outer.height()));
        path.addRect(QRectF(outer.left(), outer.bottom() - t2, outer.width(), t2));
        drawUnion(painter, path);

        drawArrow(painter,
                  QPointF(top.left(), top.top() - gt::ui::dp(14)),
                  QPointF(top.right(), top.top() - gt::ui::dp(14)),
                  QStringLiteral("B1"));
        drawWidthArrow(painter, outer, QStringLiteral("B2"));
        drawHeightArrow(painter, outer, QStringLiteral("H"));
        drawLabel(painter, QPointF(outer.center().x() + gt::ui::dp(24), outer.center().y()), QStringLiteral("tw"));
        drawLabel(painter, QPointF(top.left() - gt::ui::dp(16), top.center().y()), QStringLiteral("t1"));
        drawLabel(painter, QPointF(outer.left() + gt::ui::dp(18), outer.bottom() - t2 - gt::ui::dp(10)), QStringLiteral("t2"));
    }

    void drawChannel(QPainter& painter, const QRectF& area) const {
        const QRectF outer = centeredRect(area, 0.46, 0.72);
        const qreal tw = outer.width() * 0.2;
        const qreal tf = outer.height() * 0.13;
        QPainterPath path;
        path.addRect(QRectF(outer.left(), outer.top(), tw, outer.height()));
        path.addRect(QRectF(outer.left(), outer.top(), outer.width(), tf));
        path.addRect(QRectF(outer.left(), outer.bottom() - tf, outer.width(), tf));
        drawUnion(painter, path);

        drawWidthArrow(painter, outer, QStringLiteral("B"));
        drawHeightArrow(painter, outer, QStringLiteral("H"));
        drawLabel(painter, QPointF(outer.left() + tw + gt::ui::dp(18), outer.center().y()), QStringLiteral("tw"));
        drawLabel(painter, QPointF(outer.right() - gt::ui::dp(16), outer.top() + tf + gt::ui::dp(12)), QStringLiteral("tf"));
    }

    void drawLippedChannel(QPainter& painter, const QRectF& area) const {
        const QRectF outer = centeredRect(area, 0.46, 0.72);
        const qreal t = std::max<qreal>(outer.width() * 0.08, gt::ui::dp(4));
        const qreal lip = outer.height() * 0.22;
        QPainterPath path;
        path.addRect(QRectF(outer.left(), outer.top(), t, outer.height()));
        path.addRect(QRectF(outer.left(), outer.top(), outer.width(), t));
        path.addRect(QRectF(outer.left(), outer.bottom() - t, outer.width(), t));
        path.addRect(QRectF(outer.right() - t, outer.top(), t, lip));
        path.addRect(QRectF(outer.right() - t, outer.bottom() - lip, t, lip));
        drawUnion(painter, path);

        drawWidthArrow(painter, outer, QStringLiteral("B"));
        drawHeightArrow(painter, outer, QStringLiteral("H"));
        drawLabel(painter, QPointF(outer.right() - t - gt::ui::dp(14), outer.top() + lip * 0.6), QStringLiteral("C"));
        drawLabel(painter, QPointF(outer.left() + t + gt::ui::dp(14), outer.center().y()), QStringLiteral("t"));
    }

    void drawTee(QPainter& painter, const QRectF& area) const {
        QRectF outer = centeredRect(area, 0.6, 0.64);
        outer.translate(0.0, area.height() * 0.04);
        const qreal tf = outer.height() * 0.16;
        const qreal tw = outer.width() * 0.16;
        QPainterPath path;
        path.addRect(QRectF(outer.left(), outer.top(), outer.width(), tf));
        path.addRect(QRectF(outer.center().x() - tw / 2.0, outer.top(), tw, outer.height()));
        drawUnion(painter, path);

        drawArrow(painter,
                  QPointF(outer.left(), outer.top() - gt::ui::dp(14)),
                  QPointF(outer.right(), outer.top() - gt::ui::dp(14)),
                  QStringLiteral("B"));
        drawHeightArrow(painter, outer, QStringLiteral("H"));
        drawLabel(painter, QPointF(outer.center().x() + gt::ui::dp(24), outer.center().y() + tf), QStringLiteral("tw"));
        drawLabel(painter, QPointF(outer.left() + gt::ui::dp(18), outer.top() + tf + gt::ui::dp(12)), QStringLiteral("tf"));
    }

    void drawL(QPainter& painter, const QRectF& area) const {
        const QRectF outer = centeredRect(area, 0.6, 0.68);
        const qreal t = std::min(outer.width(), outer.height()) * 0.24;
        QPainterPath path;
        path.moveTo(outer.left(), outer.top());
        path.lineTo(outer.left() + t, outer.top());
        path.lineTo(outer.left() + t, outer.bottom() - t);
        path.lineTo(outer.right(), outer.bottom() - t);
        path.lineTo(outer.right(), outer.bottom());
        path.lineTo(outer.left(), outer.bottom());
        path.closeSubpath();
        painter.drawPath(path);

        drawWidthArrow(painter, outer, QStringLiteral("B"));
        drawHeightArrow(painter, outer, QStringLiteral("H"));
        drawLabel(painter, QPointF(outer.left() + t + gt::ui::dp(18), outer.bottom() - t / 2.0), QStringLiteral("t"));
    }

    void drawDoubleAngle(QPainter& painter, const QRectF& area) const {
        QRectF outer = centeredRect(area, 0.72, 0.6);
        outer.translate(0.0, area.height() * 0.04);
        const qreal gap = outer.width() * 0.08;
        const qreal t = std::min(outer.width(), outer.height()) * 0.12;
        const qreal cx = outer.center().x();
        QPainterPath path;
        path.addRect(QRectF(outer.left(), outer.top(), cx - gap / 2.0 - outer.left(), t));
        path.addRect(QRectF(cx - gap / 2.0 - t, outer.top(), t, outer.height()));
        path.addRect(QRectF(cx + gap / 2.0, outer.top(), outer.right() - cx - gap / 2.0, t));
        path.addRect(QRectF(cx + gap / 2.0, outer.top(), t, outer.height()));
        drawUnion(painter, path);

        drawArrow(painter,
                  QPointF(cx + gap / 2.0, outer.top() - gt::ui::dp(14)),
                  QPointF(outer.right(), outer.top() - gt::ui::dp(14)),
                  QStringLiteral("B"));
        drawHeightArrow(painter, outer, QStringLiteral("H"));
        drawLabel(painter, QPointF(cx, outer.bottom() + gt::ui::dp(14)), QStringLiteral("s"));
        drawLabel(painter, QPointF(cx + gap / 2.0 + t + gt::ui::dp(14), outer.center().y()), QStringLiteral("t"));
    }

    void drawCross(QPainter& painter, const QRectF& area) const {
        const QRectF outer = centeredRect(area, 0.6, 0.7);
        const qreal tw = outer.width() * 0.14;
        const qreal tf = outer.height() * 0.13;
        QPainterPath path;
        path.addRect(QRectF(outer.center().x() - tw / 2.0, outer.top(), tw, outer.height()));
        path.addRect(QRectF(outer.left(), outer.center().y() - tf / 2.0, outer.width(), tf));
        drawUnion(painter, path);

        drawWidthArrow(painter, outer, QStringLiteral("B"));
        drawHeightArrow(painter, outer, QStringLiteral("H"));
        drawLabel(painter, QPointF(outer.center().x() + tw / 2.0 + gt::ui::dp(16), outer.top() + gt::ui::dp(16)), QStringLiteral("tw"));
        drawLabel(painter, QPointF(outer.left() + gt::ui::dp(18), outer.center().y() - tf / 2.0 - gt::ui::dp(10)), QStringLiteral("tf"));
    }

    QString sectionKind_ = QStringLiteral("circular");
};

SectionSelectionDialog::SectionSelectionDialog(QWidget* parent)
    : QDialog(parent) {
    buildUi();
    updateComputedProperties();
}

SectionSelectionDialog::SectionSelectionDialog(const Result& initialValue, QWidget* parent)
    : QDialog(parent) {
    buildUi();
    setInitialValue(initialValue);
    updateComputedProperties();
}

void SectionSelectionDialog::buildUi() {
    setWindowTitle(QCoreApplication::translate("CGCS", "选择截面"));
    setModal(true);
    catalog_ = gt::sections::steelProfileLibrary();

    auto* rootLayout = new QVBoxLayout(this);
    rootLayout->setContentsMargins(gt::ui::dp(16), gt::ui::dp(16), gt::ui::dp(16), gt::ui::dp(16));
    rootLayout->setSpacing(gt::ui::dp(10));

    auto* titleLabel = new QLabel(QCoreApplication::translate("CGCS", "选择截面"), this);
    QFont titleFont = titleLabel->font();
    titleFont.setPointSizeF(13.0 * gt::ui::UiScale::instance().fontScale());
    titleFont.setBold(true);
    titleLabel->setFont(titleFont);
    rootLayout->addWidget(titleLabel);

    auto* baseGroup = new QGroupBox(QCoreApplication::translate("CGCS", "基本信息"), this);
    auto* baseLayout = new QFormLayout(baseGroup);
    baseLayout->setHorizontalSpacing(gt::ui::dp(12));
    baseLayout->setVerticalSpacing(gt::ui::dp(8));

    sectionTypeCombo_ = new QComboBox(baseGroup);
    for (const gt::sections::SectionShapeInfo& shape : gt::sections::parametricSectionShapes()) {
        sectionTypeCombo_->addItem(shape.label, shape.key);
    }
    sectionTypeCombo_->addItem(gt::sections::sectionShapeLabel(QStringLiteral("cable")), QStringLiteral("cable"));
    sectionTypeCombo_->setMaxVisibleItems(16);
    baseLayout->addRow(QCoreApplication::translate("CGCS", "截面类型"), sectionTypeCombo_);

    catalogCombo_ = new QComboBox(baseGroup);
    catalogCombo_->setMaxVisibleItems(24);
    catalogCombo_->setToolTip(QCoreApplication::translate("CGCS", "从标准型钢规格库选取尺寸；手动修改尺寸后自动切换为自定义。"));
    baseLayout->addRow(QCoreApplication::translate("CGCS", "标准规格"), catalogCombo_);

    elasticModulusSpin_ = new gt::ui::UnitValueWidget(gt::units::Quantity::ElasticModulus, baseGroup);
    elasticModulusSpin_->setRange(1.0e-12, 1.0e15);
    elasticModulusSpin_->setDecimals(6);
    elasticModulusSpin_->setSiValue(kDefaultElasticModulus, QStringLiteral("GPa"));
    baseLayout->addRow(QStringLiteral("E"), elasticModulusSpin_);

    densitySpin_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Density, baseGroup);
    densitySpin_->setRange(0.0, 1.0e12);
    densitySpin_->setDecimals(6);
    densitySpin_->setSiValue(7850.0, QStringLiteral("kg/m3"));
    baseLayout->addRow(QCoreApplication::translate("CGCS", "密度"), densitySpin_);
    rootLayout->addWidget(baseGroup);

    auto* geometryRow = new QHBoxLayout;
    geometryRow->setSpacing(gt::ui::dp(12));

    diagramWidget_ = new SectionDiagramWidget(this);
    geometryRow->addWidget(diagramWidget_, 1);

    auto* geometryGroup = new QGroupBox(QCoreApplication::translate("CGCS", "几何参数"), this);
    auto* geometryGroupLayout = new QVBoxLayout(geometryGroup);
    geometryGroupLayout->setContentsMargins(gt::ui::dp(12), gt::ui::dp(12), gt::ui::dp(12), gt::ui::dp(12));
    geometryGroupLayout->setSpacing(gt::ui::dp(8));

    geometryStack_ = new QStackedWidget(geometryGroup);
    geometryGroupLayout->addWidget(geometryStack_);

    for (const gt::sections::SectionShapeInfo& shape : gt::sections::parametricSectionShapes()) {
        auto* page = new QWidget(geometryStack_);
        auto* layout = new QFormLayout(page);
        layout->setHorizontalSpacing(gt::ui::dp(12));
        layout->setVerticalSpacing(gt::ui::dp(8));
        QHash<QString, gt::ui::UnitValueWidget*>& spins = geometrySpins_[shape.key];
        for (const GeometryField& field : shapeForm(shape.key).fields) {
            auto* spin = makeLengthSpin(page, field.defaultValue);
            spins.insert(field.key, spin);
            layout->addRow(field.label, spin);
            connect(spin, &gt::ui::UnitValueWidget::valueChanged, this, [this](double) {
                handleGeometryEdited();
            });
        }
        geometryPageIndex_.insert(shape.key, geometryStack_->addWidget(page));
    }

    auto* cablePage = new QWidget(geometryStack_);
    auto* cableLayout = new QFormLayout(cablePage);
    cableLayout->setHorizontalSpacing(gt::ui::dp(12));
    cableLayout->setVerticalSpacing(gt::ui::dp(8));
    cableDiameterSpin_ = makeLengthSpin(cablePage, 0.0152);
    cableFillRatioSpin_ = new QDoubleSpinBox(cablePage);
    cableFillRatioSpin_->setRange(0.01, 1.0);
    cableFillRatioSpin_->setDecimals(4);
    cableFillRatioSpin_->setSingleStep(0.01);
    cableFillRatioSpin_->setValue(kDefaultCableFillRatio);
    cableLayout->addRow(QCoreApplication::translate("CGCS", "名义外径 D"), cableDiameterSpin_);
    cableLayout->addRow(QCoreApplication::translate("CGCS", "有效面积系数 η"), cableFillRatioSpin_);
    geometryPageIndex_.insert(QStringLiteral("cable"), geometryStack_->addWidget(cablePage));

    geometryRow->addWidget(geometryGroup, 1);
    rootLayout->addLayout(geometryRow);

    computedLabel_ = new QLabel(this);
    computedLabel_->setWordWrap(true);
    computedLabel_->setStyleSheet(QStringLiteral("color:#8a97a4;"));
    rootLayout->addWidget(computedLabel_);

    buttonBox_ = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, this);
    connect(buttonBox_, &QDialogButtonBox::accepted, this, [this]() {
        const Result value = result();
        if (!(value.area > 0.0)
            || !(value.elasticModulus > 0.0)
            || !(value.inertiaY > 0.0)
            || !(value.inertiaZ > 0.0)
            || !(value.torsionConstant > 0.0)
            || value.density < 0.0) {
            QMessageBox::warning(this,
                                 QCoreApplication::translate("CGCS", "选择截面"),
                                 QCoreApplication::translate("CGCS", "截面参数无效，请检查尺寸、材料和密度。"));
            return;
        }
        accept();
    });
    connect(buttonBox_, &QDialogButtonBox::rejected, this, &QDialog::reject);
    rootLayout->addWidget(buttonBox_);

    for (gt::ui::UnitValueWidget* spin : {elasticModulusSpin_, densitySpin_, cableDiameterSpin_}) {
        connect(spin, &gt::ui::UnitValueWidget::valueChanged, this, [this](double) {
            updateComputedProperties();
        });
    }
    connect(cableFillRatioSpin_, &QDoubleSpinBox::valueChanged, this, [this](double) {
        updateComputedProperties();
    });
    connect(sectionTypeCombo_, &QComboBox::currentIndexChanged, this, [this]() {
        rebuildCatalogCombo();
        updateVisibleFields();
        updateComputedProperties();
    });
    connect(catalogCombo_, &QComboBox::currentIndexChanged, this, [this]() {
        if (!applyingCatalog_) {
            applyCatalogSelection();
        }
    });
    rebuildCatalogCombo();
    updateVisibleFields();
    gt::ui::finalizeDialogWindow(this, parentWidget(), QSize(760, 540));
}

QString SectionSelectionDialog::currentKind() const {
    return sectionTypeCombo_ != nullptr ? sectionTypeCombo_->currentData().toString() : QStringLiteral("circular");
}

void SectionSelectionDialog::rebuildCatalogCombo() {
    if (catalogCombo_ == nullptr) {
        return;
    }
    const bool previous = applyingCatalog_;
    applyingCatalog_ = true;
    catalogCombo_->clear();
    catalogCombo_->addItem(QCoreApplication::translate("CGCS", "自定义尺寸"), kCustomCatalogEntry);
    auto* model = qobject_cast<QStandardItemModel*>(catalogCombo_->model());
    const QString catalogShape = catalogShapeFor(currentKind());
    QString currentSeries;
    for (int index = 0; index < catalog_.size(); ++index) {
        const gt::sections::SteelProfileRecord& record = catalog_.at(index);
        if (record.shape != catalogShape) {
            continue;
        }
        if (record.series != currentSeries) {
            currentSeries = record.series;
            const QString header = record.standard.isEmpty()
                                       ? QStringLiteral("—— %1 ——").arg(record.seriesLabel)
                                       : QStringLiteral("—— %1  %2 ——").arg(record.seriesLabel, record.standard);
            catalogCombo_->addItem(header, kCatalogHeaderEntry);
            if (model != nullptr) {
                if (QStandardItem* item = model->item(catalogCombo_->count() - 1)) {
                    item->setEnabled(false);
                }
            }
        }
        catalogCombo_->addItem(record.name, index);
    }
    catalogCombo_->setEnabled(catalogCombo_->count() > 1);
    catalogCombo_->setCurrentIndex(0);
    applyingCatalog_ = previous;
}

const gt::sections::SteelProfileRecord* SectionSelectionDialog::activeCatalogRecord() const {
    if (catalogCombo_ == nullptr) {
        return nullptr;
    }
    const int index = catalogCombo_->currentData().toInt();
    return index >= 0 && index < catalog_.size() ? &catalog_.at(index) : nullptr;
}

bool SectionSelectionDialog::catalogRecordMatchesFields(const gt::sections::SteelProfileRecord& record) const {
    const QHash<QString, gt::ui::UnitValueWidget*> spins = geometrySpins_.value(currentKind());
    for (auto it = spins.constBegin(); it != spins.constEnd(); ++it) {
        const QJsonValue value = record.sectionParameters.value(it.key());
        if (value.isDouble() && std::abs(value.toDouble() - it.value()->siValue()) > 1.0e-9) {
            return false;
        }
    }
    return true;
}

void SectionSelectionDialog::applyCatalogSelection() {
    const gt::sections::SteelProfileRecord* record = activeCatalogRecord();
    if (record != nullptr) {
        applyingCatalog_ = true;
        const QHash<QString, gt::ui::UnitValueWidget*> spins = geometrySpins_.value(currentKind());
        for (auto it = spins.constBegin(); it != spins.constEnd(); ++it) {
            const QJsonValue value = record->sectionParameters.value(it.key());
            if (value.isDouble()) {
                it.value()->setSiValue(value.toDouble(), QStringLiteral("mm"));
            }
        }
        applyingCatalog_ = false;
    }
    updateComputedProperties();
}

void SectionSelectionDialog::handleGeometryEdited() {
    if (!applyingCatalog_) {
        const gt::sections::SteelProfileRecord* record = activeCatalogRecord();
        if (record != nullptr && !catalogRecordMatchesFields(*record)) {
            applyingCatalog_ = true;
            catalogCombo_->setCurrentIndex(0);
            applyingCatalog_ = false;
        }
    }
    updateComputedProperties();
}

bool SectionSelectionDialog::selectCatalogEntry(const QString& designation) {
    if (catalogCombo_ == nullptr || designation.trimmed().isEmpty()) {
        return false;
    }
    QString name = designation.trimmed();
    if (currentKind() == QStringLiteral("double_angle") && name.startsWith(QLatin1Char('2'))) {
        name.remove(0, 1);
    }
    for (int comboIndex = 0; comboIndex < catalogCombo_->count(); ++comboIndex) {
        const int recordIndex = catalogCombo_->itemData(comboIndex).toInt();
        if (recordIndex < 0 || recordIndex >= catalog_.size() || catalog_.at(recordIndex).name != name) {
            continue;
        }
        if (!catalogRecordMatchesFields(catalog_.at(recordIndex))) {
            return false;
        }
        applyingCatalog_ = true;
        catalogCombo_->setCurrentIndex(comboIndex);
        applyingCatalog_ = false;
        return true;
    }
    return false;
}

void SectionSelectionDialog::setInitialValue(const Result& initialValue) {
    QString initialKind = initialValue.sectionLibraryKind.trimmed().toLower();
    const QString parameterShape =
        initialValue.sectionParameters.value(QStringLiteral("shape")).toString().trimmed().toLower();
    if (initialKind != QStringLiteral("cable") && !parameterShape.isEmpty()) {
        initialKind = parameterShape;
    }
    const int typeIndex = sectionTypeCombo_->findData(initialKind);
    if (typeIndex >= 0) {
        sectionTypeCombo_->setCurrentIndex(typeIndex);
    }
    applyInitialSectionParameters(currentKind(), initialValue.sectionParameters);
    selectCatalogEntry(initialValue.sectionParameters.value(QStringLiteral("designation")).toString());
    elasticModulusSpin_->setSiValue(positiveOr(initialValue.elasticModulus, kDefaultElasticModulus),
                                    QStringLiteral("GPa"));
    densitySpin_->setSiValue(nonNegativeOr(initialValue.density, 7850.0), QStringLiteral("kg/m3"));
}

void SectionSelectionDialog::applyInitialSectionParameters(const QString& kind, const QJsonObject& sectionParameters) {
    if (sectionParameters.isEmpty()) {
        return;
    }
    if (kind == QStringLiteral("cable")) {
        cableDiameterSpin_->setSiValue(jsonLength(sectionParameters,
                                                  QStringLiteral("outerDiameter"),
                                                  cableDiameterSpin_->siValue()),
                                       QStringLiteral("mm"));
        const double fillRatio = sectionParameters.value(QStringLiteral("cableFillRatio"))
                                     .toDouble(kDefaultCableFillRatio);
        cableFillRatioSpin_->setValue(std::clamp(std::isfinite(fillRatio) ? fillRatio : kDefaultCableFillRatio,
                                                 0.01,
                                                 1.0));
        return;
    }
    QJsonObject parameters = sectionParameters;
    if (kind == QStringLiteral("box")) {
        // Older box parameters may only carry the inner dimensions.
        const double width = jsonLength(parameters, QStringLiteral("outerWidth"), 0.0);
        const double height = jsonLength(parameters, QStringLiteral("outerHeight"), 0.0);
        if (!parameters.contains(QStringLiteral("webThickness")) && parameters.contains(QStringLiteral("innerWidth"))) {
            parameters.insert(QStringLiteral("webThickness"),
                              0.5 * (width - jsonLength(parameters, QStringLiteral("innerWidth"), width)));
        }
        if (!parameters.contains(QStringLiteral("flangeThickness")) && parameters.contains(QStringLiteral("innerHeight"))) {
            parameters.insert(QStringLiteral("flangeThickness"),
                              0.5 * (height - jsonLength(parameters, QStringLiteral("innerHeight"), height)));
        }
    }
    const QHash<QString, gt::ui::UnitValueWidget*> spins = geometrySpins_.value(kind);
    for (auto it = spins.constBegin(); it != spins.constEnd(); ++it) {
        it.value()->setSiValue(jsonLength(parameters, it.key(), it.value()->siValue()), QStringLiteral("mm"));
    }
}

QJsonObject SectionSelectionDialog::geometryParameters() const {
    const QString kind = currentKind();
    QJsonObject parameters;
    parameters.insert(QStringLiteral("shape"), kind);
    const QHash<QString, gt::ui::UnitValueWidget*> spins = geometrySpins_.value(kind);
    const auto length = [&spins](const QString& key) {
        const gt::ui::UnitValueWidget* spin = spins.value(key);
        return spin != nullptr ? std::max(0.0, spin->siValue()) : 0.0;
    };
    for (const GeometryField& field : shapeForm(kind).fields) {
        parameters.insert(field.key, length(field.key));
    }
    if (kind == QStringLiteral("circular")) {
        parameters.insert(QStringLiteral("innerDiameter"),
                          std::min(length(QStringLiteral("innerDiameter")), length(QStringLiteral("outerDiameter"))));
    } else if (kind == QStringLiteral("rectangular")) {
        parameters.insert(QStringLiteral("innerWidth"),
                          std::min(length(QStringLiteral("innerWidth")), length(QStringLiteral("outerWidth"))));
        parameters.insert(QStringLiteral("innerHeight"),
                          std::min(length(QStringLiteral("innerHeight")), length(QStringLiteral("outerHeight"))));
    } else if (kind == QStringLiteral("box")) {
        // Inner dimensions keep box sections readable by rectangular-tube consumers.
        parameters.insert(QStringLiteral("innerWidth"),
                          std::max(0.0, length(QStringLiteral("outerWidth")) - 2.0 * length(QStringLiteral("webThickness"))));
        parameters.insert(QStringLiteral("innerHeight"),
                          std::max(0.0, length(QStringLiteral("outerHeight")) - 2.0 * length(QStringLiteral("flangeThickness"))));
    }
    if (const gt::sections::SteelProfileRecord* record = activeCatalogRecord()) {
        for (const QString& key : catalogExtraKeys()) {
            if (record->sectionParameters.contains(key)) {
                parameters.insert(key, record->sectionParameters.value(key));
            }
        }
        parameters.insert(QStringLiteral("designation"),
                          kind == QStringLiteral("double_angle") ? QStringLiteral("2") + record->name : record->name);
    }
    return parameters;
}

SectionSelectionDialog::Result SectionSelectionDialog::result() const {
    Result value;
    value.sectionLibraryKind = currentKind();
    value.sectionName = generatedSectionName();
    value.elasticModulus = positiveOr(elasticModulusSpin_ != nullptr ? elasticModulusSpin_->siValue() : kDefaultElasticModulus,
                                      kDefaultElasticModulus);
    value.density = nonNegativeOr(densitySpin_ != nullptr ? densitySpin_->siValue() : 0.0, 0.0);
    value.poissonRatio = 0.3;

    if (value.sectionLibraryKind == QStringLiteral("cable")) {
        value.elasticModulus =
            positiveOr(elasticModulusSpin_ != nullptr ? elasticModulusSpin_->siValue() : kDefaultCableElasticModulus,
                       kDefaultCableElasticModulus);
        const double dOuter = std::max(0.0, cableDiameterSpin_->siValue());
        const double fillRatio = std::clamp(cableFillRatioSpin_ != nullptr
                                                ? cableFillRatioSpin_->value()
                                                : kDefaultCableFillRatio,
                                            0.01,
                                            1.0);
        value.sectionParameters.insert(QStringLiteral("shape"), QStringLiteral("circular"));
        value.sectionParameters.insert(QStringLiteral("outerDiameter"), dOuter);
        value.sectionParameters.insert(QStringLiteral("innerDiameter"), 0.0);
        value.sectionParameters.insert(QStringLiteral("cableFillRatio"), fillRatio);
        value.area = fillRatio * kPi / 4.0 * std::pow(dOuter, 2.0);
        const double equivalentDiameter = value.area > 0.0 ? std::sqrt(4.0 * value.area / kPi) : 0.0;
        value.sectionParameters.insert(QStringLiteral("equivalentDiameter"), equivalentDiameter);
        value.inertiaY = kPi / 64.0 * std::pow(equivalentDiameter, 4.0);
        value.inertiaZ = value.inertiaY;
        value.torsionConstant = kPi / 32.0 * std::pow(equivalentDiameter, 4.0);
        return value;
    }

    value.sectionParameters = geometryParameters();
    const gt::sections::SectionGeometry geometry = gt::sections::computeSectionGeometry(value.sectionParameters);
    value.area = geometry.area;
    value.inertiaY = geometry.inertiaY;
    value.inertiaZ = geometry.inertiaZ;
    value.torsionConstant = geometry.valid ? std::max(1.0e-18, geometry.torsionConstant) : 0.0;
    return value;
}

void SectionSelectionDialog::updateVisibleFields() {
    const QString kind = currentKind();
    if (diagramWidget_ != nullptr) {
        diagramWidget_->setSectionKind(kind);
    }
    if (geometryStack_ != nullptr) {
        geometryStack_->setCurrentIndex(geometryPageIndex_.value(kind, 0));
    }
}

void SectionSelectionDialog::updateComputedProperties() {
    if (computedLabel_ == nullptr) {
        return;
    }
    const Result value = result();
    if (value.sectionLibraryKind == QStringLiteral("cable")) {
        const double fillRatio =
            value.sectionParameters.value(QStringLiteral("cableFillRatio")).toDouble(kDefaultCableFillRatio);
        const double equivalentDiameter =
            value.sectionParameters.value(QStringLiteral("equivalentDiameter")).toDouble(0.0);
        computedLabel_->setText(QCoreApplication::translate("CGCS", "A = %1 m^2, η = %2, 等效实心直径 = %3 mm")
                                    .arg(value.area, 0, 'g', 6)
                                    .arg(fillRatio, 0, 'g', 4)
                                    .arg(equivalentDiameter * 1000.0, 0, 'g', 6));
        return;
    }
    if (!(value.area > 0.0) || !(value.torsionConstant > 0.0)) {
        computedLabel_->setText(QCoreApplication::translate("CGCS", "尺寸无效：请检查板厚是否小于对应的宽度/高度。"));
        return;
    }
    QString text = QCoreApplication::translate("CGCS", "A = %1 m^2, Iy = %2 m^4, Iz = %3 m^4, J = %4 m^4, 线质量 = %5 kg/m")
                       .arg(value.area, 0, 'g', 6)
                       .arg(value.inertiaY, 0, 'g', 6)
                       .arg(value.inertiaZ, 0, 'g', 6)
                       .arg(value.torsionConstant, 0, 'g', 6)
                       .arg(value.area * value.density, 0, 'f', 2);
    const QString standard = value.sectionParameters.value(QStringLiteral("standard")).toString();
    if (!standard.isEmpty()) {
        const bool rounded = value.sectionParameters.contains(QStringLiteral("rootRadius"))
                             || value.sectionParameters.contains(QStringLiteral("cornerRadius"));
        text += rounded ? QCoreApplication::translate("CGCS", "（%1，含圆角）").arg(standard) : QStringLiteral("（%1）").arg(standard);
    }
    computedLabel_->setText(text);
}

QString SectionSelectionDialog::generatedSectionName() const {
    const QString kind = currentKind();
    const QHash<QString, gt::ui::UnitValueWidget*> spins = geometrySpins_.value(kind);
    const auto mm = [&spins](const QString& key) {
        const gt::ui::UnitValueWidget* spin = spins.value(key);
        return mmText(spin != nullptr ? spin->siValue() : 0.0);
    };
    if (kind == QStringLiteral("cable")) {
        return QCoreApplication::translate("CGCS", "索 D%1").arg(mmText(cableDiameterSpin_ != nullptr ? cableDiameterSpin_->siValue() : 0.0));
    }
    if (const gt::sections::SteelProfileRecord* record = activeCatalogRecord()) {
        return kind == QStringLiteral("double_angle")
                   ? QCoreApplication::translate("CGCS", "2%1 间距%2").arg(record->name, mm(QStringLiteral("gap")))
                   : record->name;
    }
    if (kind == QStringLiteral("circular")) {
        const bool hollow = spins.value(QStringLiteral("innerDiameter")) != nullptr
                            && spins.value(QStringLiteral("innerDiameter"))->siValue() > 0.0;
        return hollow ? QCoreApplication::translate("CGCS", "圆管 D%1-d%2").arg(mm(QStringLiteral("outerDiameter")), mm(QStringLiteral("innerDiameter")))
                      : QCoreApplication::translate("CGCS", "圆 D%1").arg(mm(QStringLiteral("outerDiameter")));
    }
    if (kind == QStringLiteral("rectangular")) {
        const auto positive = [&spins](const QString& key) {
            return spins.value(key) != nullptr && spins.value(key)->siValue() > 0.0;
        };
        return positive(QStringLiteral("innerWidth")) && positive(QStringLiteral("innerHeight"))
                   ? QCoreApplication::translate("CGCS", "矩形管 B%1-H%2-b%3-h%4")
                         .arg(mm(QStringLiteral("outerWidth")), mm(QStringLiteral("outerHeight")),
                              mm(QStringLiteral("innerWidth")), mm(QStringLiteral("innerHeight")))
                   : QCoreApplication::translate("CGCS", "矩形 B%1-H%2").arg(mm(QStringLiteral("outerWidth")), mm(QStringLiteral("outerHeight")));
    }
    if (kind == QStringLiteral("double_angle")) {
        return QCoreApplication::translate("CGCS", "2L%1x%2x%3 间距%4")
            .arg(mm(QStringLiteral("width")), mm(QStringLiteral("height")), mm(QStringLiteral("thickness")),
                 mm(QStringLiteral("gap")));
    }
    const ShapeForm& form = shapeForm(kind);
    QStringList dimensions;
    for (const GeometryField& field : form.fields) {
        dimensions.push_back(mm(field.key));
    }
    return form.namePrefix + dimensions.join(QLatin1Char('x'));
}
