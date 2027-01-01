#include "rendering/StudioRenderer.h"
#include "SceneViewportWidget.h"

#include <array>
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <map>
#include <memory>
#include <set>
#include <unordered_set>
#include <vector>
#include <QCoreApplication>
#include <QCursor>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDoubleValidator>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QLocale>
#include <QPushButton>
#include <QSlider>
#include <QVBoxLayout>
#include <QDir>
#include <QFile>
#include <QFont>
#include <QFontMetricsF>
#include <QGuiApplication>
#include <QIcon>
#include <QJsonObject>
#include <QJsonDocument>
#include <QKeyEvent>
#include <QLineF>
#include <QMouseEvent>
#include <QOpenGLContext>
#include <QOpenGLFramebufferObject>
#include <QOpenGLPaintDevice>
#include <QOpenGLShaderProgram>
#include <QPainter>
#include <QPainterPath>
#include <QPen>
#include <QPixmap>
#include <QPolygonF>
#include <QStandardPaths>
#include <QStringList>
#include <QTimer>
#include <QTextOption>
#include <QVariantAnimation>
#include <QWheelEvent>
#include <cstddef>
#include <unordered_map>

#include "AppVersion.h"
#include "model/SectionGeometry.h"
#include "modelling/TypedPointInput.h"
#include "ui/CgcsIcon.h"
#include "ui/UiScale.h"
#include "rendering/MeshShading.h"
#include "rendering/SurfaceAppearance.h"
#include "rendering/CompoundMesh.h"
#include "rendering/AxialSpringGeometry.h"

namespace {

constexpr QColor kMeasurementColor(255, 112, 255);
constexpr double kMeasurementPointDiameter = 12.0;

QCursor makeRotateCursor() {
    return gt::ui::cgcsRotateCursor();
}

bool isCrossingSelection(const QPoint& pressPos, const QPoint& currentPos) {
    const QPoint delta = currentPos - pressPos;
    if (std::abs(delta.x()) >= std::abs(delta.y())) {
        return delta.x() < 0;
    }
    // MATLAB selection uses an upward dominant drag for crossing mode.
    // Qt screen coordinates grow downward, so the sign is inverted here.
    return delta.y() < 0;
}

void drawSelectionBox(QPainter& painter, const QRectF& box, bool crossing, double uiScale) {
    if (box.isEmpty()) return;
    const QColor fill = crossing ? QColor(50, 170, 110, 36) : QColor(80, 180, 255, 36);
    const QColor stroke = crossing ? QColor(72, 190, 126, 220) : QColor(124, 208, 255, 220);
    painter.setBrush(fill);
    painter.setPen(QPen(stroke, 1.5 * uiScale, Qt::DashLine));
    painter.drawRect(box);
}

// Explicit modelling tools can still request nodes and constraints. For ordinary
// selection match only the visible objects when the studio hides annotations.
bool presentationPicking(const SceneViewportWidget& view) {
    return view.studioRendered() && view.renderSettings().mode == gt::rendering::RenderMode::Presentation
           && view.pickMode() == SceneViewportWidget::PickMode::None;
}

bool shapedMember(const gt::model::GuiModel& m,const gt::model::Element& e) {
    return gt::model::isAxialSpring(e) || ((e.subnodeIds.size()==3 || e.subnodeIds.size()==5)
        && gt::model::linePulleySettings(m,e).value("radius").toDouble()>0.);
}

std::vector<gt::rendering::MemberLine> memberLines(const gt::model::GuiModel& model,
                                                  const gt::model::Element& e,bool solidPick=false) {
    auto point=[&](int id,QVector3D* out) {
        const auto* node=model.findSubnode(id);
        if(!node) return false;
        *out=node->localCoord;
        return true;
    };
    QVector3D a,b;
    if(gt::model::isAxialSpring(e)) {
        if(e.subnodeIds.size()!=2 || !point(e.subnodeIds[0],&a) || !point(e.subnodeIds[1],&b)) return {};
        return gt::rendering::springGeometry(e,a,b,false,solidPick).edges;
    }
    std::vector<gt::rendering::MemberLine> lines;
    const auto path=gt::rendering::compound::route(model,e,point);
    for(size_t j=1;j<path.size();++j)
        lines.push_back({path[j-1],path[j],0.f,gt::rendering::compound::routeSegment(e,j,path.size())});
    if(path.empty()) for(size_t j=1;j<e.subnodeIds.size();++j)
        if(point(e.subnodeIds[j-1],&a) && point(e.subnodeIds[j],&b)) lines.push_back({a,b,0.f,j-1});
    return lines;
}

struct ElementVisualStyle {
    QColor color;
    float lineWidth = 2.4f;
};

QColor defaultCableElementColor(int analysisType) {
    switch (analysisType) {
    case 0:
        return QColor::fromRgbF(0.38, 0.58, 0.70);
    case 1:
        return QColor::fromRgbF(0.18, 0.36, 0.58);
    default:
        return QColor::fromRgbF(0.44, 0.44, 0.44);
    }
}

QColor defaultRodElementColor(int analysisType) {
    switch (analysisType) {
    case 0:
        return QColor::fromRgbF(0.92, 0.58, 0.58);
    case 1:
        return QColor::fromRgbF(0.75, 0.16, 0.16);
    default:
        return QColor::fromRgbF(0.70, 0.40, 0.40);
    }
}

QColor defaultMembraneMaterialColor() {
    return QColor(216, 216, 209, 255);
}

QColor membraneFabricColor(const gt::model::Element& element,
                           float shade,
                           bool emphasized,
                           bool scalarColorEnabled,
                           const QColor& scalarColor = QColor()) {
    QColor base = scalarColorEnabled
                      ? scalarColor
                      : (emphasized ? QColor(255, 248, 196, 255) : defaultMembraneMaterialColor());
    base.setAlpha(255);

    if (!scalarColorEnabled) {
        const float typeTint = element.analysisType == 0 ? 1.0f : 0.965f;
        const float factor = std::clamp(shade * typeTint, 0.78f, emphasized ? 1.02f : 1.0f);
        base.setRedF(std::clamp(static_cast<float>(base.redF()) * factor, 0.0f, 1.0f));
        base.setGreenF(std::clamp(static_cast<float>(base.greenF()) * factor, 0.0f, 1.0f));
        base.setBlueF(std::clamp(static_cast<float>(base.blueF()) * factor, 0.0f, 1.0f));
        base.setAlpha(255);
    }
    return base;
}

bool shouldDrawElementLinework(const gt::model::Element& element) {
    return !gt::model::isMembraneElement(element);
}

QColor defaultMembraneLineColor(int analysisType) {
    switch (analysisType) {
    case 0:
        return QColor::fromRgbF(0.58, 0.62, 0.64);
    case 1:
        return QColor::fromRgbF(0.48, 0.58, 0.66);
    default:
        return QColor::fromRgbF(0.38, 0.50, 0.56);
    }
}

QColor defaultRigidBodyVisualColor(bool solid) {
    return solid ? QColor(245, 136, 36, 220)
                 : QColor(224, 166, 82, 150);
}

QColor defaultRigidBodyActualSectionColor(bool solid) {
    return solid ? QColor(238, 118, 34, 255)
                 : QColor(218, 150, 76, 230);
}

QColor opaqueColor(QColor color) {
    color.setAlpha(255);
    return color;
}

bool isLightBackgroundStyle(const SceneViewportWidget::DisplayStyle& displayStyle) {
    return displayStyle.backgroundMode == SceneViewportWidget::BackgroundMode::SolidColor
           && displayStyle.backgroundColor.lightnessF() > 0.62;
}

// 白底/浅色背景对比度补偿：压低过高明度并适度提饱和，避免深色主题下的亮色在白底上发淡发飘。
QColor adaptColorForLightBackground(const QColor& color, double maxLightness = 0.44) {
    if (!color.isValid()) {
        return color;
    }
    const QColor hsl = color.toHsl();
    const double l = hsl.lightnessF();
    if (l <= maxLightness) {
        return color;
    }
    const double h = hsl.hslHueF();
    const double s = hsl.hslSaturationF();
    const double newL = std::clamp(std::min(l * 0.72, maxLightness), 0.16, maxLightness);
    const double newS = (h < 0.0) ? s : std::clamp(std::max(s, 0.35) * 1.15, 0.0, 1.0);
    QColor out;
    out.setHslF(h < 0.0 ? 0.0 : h, h < 0.0 ? 0.0 : newS, newL, color.alphaF());
    return out.toRgb();
}

ElementVisualStyle elementVisualStyle(const gt::model::Element& element,
                                      const SceneViewportWidget::DisplayStyle& displayStyle) {
    const bool lightBg = isLightBackgroundStyle(displayStyle);
    if (gt::model::isMembraneElement(element)) {
        const QColor c = defaultMembraneLineColor(element.analysisType);
        return {lightBg ? adaptColorForLightBackground(c, 0.42) : c, 1.4f};
    }
    if (gt::model::isContactElement(element)) {
        const QColor c(255, 138, 40, 235);
        return {lightBg ? adaptColorForLightBackground(c, 0.44) : c, 2.0f};
    }
    const bool isStrut = element.role.compare(QStringLiteral("Strut"), Qt::CaseInsensitive) == 0;
    if (isStrut) {
        QColor color = displayStyle.useDefaultRodColor
                           ? defaultRodElementColor(element.analysisType)
                           : displayStyle.rodColor;
        if (lightBg) {
            color = adaptColorForLightBackground(color, 0.44);
        }
        return {color, static_cast<float>(std::max(0.1, displayStyle.rodWidth))};
    }

    QColor color = displayStyle.useDefaultCableColor
                       ? defaultCableElementColor(element.analysisType)
                       : displayStyle.cableColor;
    if (lightBg) {
        color = adaptColorForLightBackground(color, 0.42);
    }
    return {color, static_cast<float>(std::max(0.1, displayStyle.cableWidth))};
}

QColor superElementVisualColor() {
    return QColor(238, 0, 226, 245);
}

float superElementLineWidth() {
    return 9.2f;
}

QColor beamElementVisualColor() {
    return QColor(50, 170, 245, 245);
}

double positiveJsonNumber(const QJsonObject& object, const QString& key) {
    const double value = object.value(key).toDouble(0.0);
    return std::isfinite(value) && value > 0.0 ? value : 0.0;
}

double equivalentCircularDiameterFromArea(double area) {
    return std::isfinite(area) && area > 0.0
               ? std::sqrt(4.0 * area / 3.14159265358979323846)
               : 0.0;
}

double sectionDisplayDiameter(const QJsonObject& sectionParameters, double area) {
    const QString shape = sectionParameters.value(QStringLiteral("shape")).toString().trimmed().toLower();
    if (shape == QStringLiteral("circular")) {
        const double outerDiameter = positiveJsonNumber(sectionParameters, QStringLiteral("outerDiameter"));
        return outerDiameter > 0.0 ? outerDiameter : equivalentCircularDiameterFromArea(area);
    }
    const gt::sections::SectionGeometry geometry = gt::sections::computeSectionGeometry(sectionParameters);
    if (geometry.valid) {
        return std::max(geometry.width, geometry.height);
    }
    return equivalentCircularDiameterFromArea(area);
}

QColor metalBaseColor(const QColor& source, bool selected) {
    if (selected) {
        // 饱和琥珀色：淡黄在金属着色下与钢材银灰难区分，选中必须一眼可辨。
        return QColor(255, 170, 26, 255);
    }
    return QColor(std::clamp(source.red() + 18, 0, 255),
                  std::clamp(source.green() + 20, 0, 255),
                  std::clamp(source.blue() + 22, 0, 255),
                  255);
}

QColor metalShadeColor(const QColor& baseColor, float shade, bool selected) {
    const float highlightBoost = selected ? 1.28f : 1.0f;
    // 选中件抬高暗部下限，背光面仍保持琥珀色可辨。
    const float minFactor = selected ? 0.5f : 0.24f;
    const float factor = std::clamp(shade * highlightBoost, minFactor, 1.42f);
    return QColor(std::clamp(static_cast<int>(std::lround(baseColor.red() * factor)), 0, 255),
                  std::clamp(static_cast<int>(std::lround(baseColor.green() * factor)), 0, 255),
                  std::clamp(static_cast<int>(std::lround(baseColor.blue() * factor)), 0, 255),
                  255);
}

void glSetColor(const QColor& color) {
    glColor4f(static_cast<float>(color.redF()),
              static_cast<float>(color.greenF()),
              static_cast<float>(color.blueF()),
              static_cast<float>(color.alphaF()));
}

QVector3D stablePerpendicular(const QVector3D& axis) {
    QVector3D reference(0.0f, 0.0f, 1.0f);
    if (std::abs(QVector3D::dotProduct(axis.normalized(), reference)) > 0.86f) {
        reference = QVector3D(0.0f, 1.0f, 0.0f);
    }
    QVector3D perpendicular = QVector3D::crossProduct(reference, axis);
    if (perpendicular.lengthSquared() <= 1.0e-14f) {
        perpendicular = QVector3D(1.0f, 0.0f, 0.0f);
    }
    return perpendicular.normalized();
}

QColor selectedGlowColor() {
    return QColor::fromRgbF(1.00, 0.94, 0.58, 0.22);
}

QColor selectedCoreColor() {
    return QColor::fromRgbF(1.00, 0.99, 0.86, 1.00);
}

// Structural support symbols: a block for fully fixed, a triangle for pinned
// and a triangle on rollers when a translation stays free.
enum class SupportGlyph {
    Fixed,
    Pinned,
    Roller
};

SupportGlyph supportGlyphFor(const gt::model::Constraint& constraint) {
    const auto all = [](const std::array<bool, 3>& flags) { return flags[0] && flags[1] && flags[2]; };
    if (!all(constraint.fixedTranslations)) {
        return SupportGlyph::Roller;
    }
    return all(constraint.fixedRotations) ? SupportGlyph::Fixed : SupportGlyph::Pinned;
}

// World direction the support pushes against: the ground (-Z) when Z is
// restrained, otherwise the restrained horizontal axis (a wall).
QVector3D supportGroundDirection(const gt::model::Constraint& constraint) {
    if (constraint.fixedTranslations[2]) {
        return QVector3D(0.0f, 0.0f, -1.0f);
    }
    if (constraint.fixedTranslations[0]) {
        return QVector3D(-1.0f, 0.0f, 0.0f);
    }
    if (constraint.fixedTranslations[1]) {
        return QVector3D(0.0f, -1.0f, 0.0f);
    }
    return QVector3D(0.0f, 0.0f, -1.0f);
}

// Supports, loads and reaction arrows follow the adaptive node rule
// (nodeCorePixelSize: 30 % of the typical node spacing on screen, capped at the
// configured size), but keep shrinking past the 3 px node floor when zoomed far out.
double symbolZoomFactor(double typicalSpacingPixels, double configuredNodeSize) {
    if (!(typicalSpacingPixels > 0.0)) {
        return 1.0;
    }
    return std::clamp(typicalSpacingPixels * 0.3 / std::max(1.0, configuredNodeSize), 0.25, 1.0);
}

QPointF supportScreenDirection(const QVector3D& rotated) {
    const QPointF projected(rotated.x(), -rotated.z());
    const double length = std::hypot(projected.x(), projected.y());
    return length > 0.2 ? projected / length : QPointF(0.0, 1.0);
}

double supportGroundV(SupportGlyph glyph) {
    return glyph==SupportGlyph::Fixed ? 10. : glyph==SupportGlyph::Pinned ? 11.5 : 13.6;
}

// A support's foot and hatching sit away from its anchor. Include them when
// picking a support drive, even when the ground direction projects sideways.
QRectF supportPickBounds(QPointF anchor, QPointF down, SupportGlyph glyph, double zoom) {
    const double ui=std::max(0.75,double(gt::ui::UiScale::instance().scale()));
    const double size=.85*ui*zoom;
    const QPointF side(-down.y(),down.x());
    const QPointF halfWidth=side*(11.5*size);
    const QPointF foot=anchor+down*(2.4*ui*std::max(zoom,.4)
                              +size*(supportGroundV(glyph)+(zoom>.75 ? 4.2 : 0.)));
    const QPolygonF box{anchor-halfWidth,anchor+halfWidth,foot+halfWidth,foot-halfWidth};
    return box.boundingRect();
}

// zoomFactor follows the node size; crowdFactor < 1 shrinks crowded symbols.
// Small symbols drop the hatching so a dense row reads as one ground line.
void drawSupportMarker(QPainter& painter,
                       const QPointF& anchor,
                       const QPointF& groundDirection,
                       SupportGlyph glyph,
                       double uiScale,
                       double zoomFactor,
                       double crowdFactor,
                       bool selected) {
    const double ui = std::max(uiScale, 0.75);
    const double sizeFactor = std::max(zoomFactor * crowdFactor, 0.2);
    const double s = 0.85 * ui * sizeFactor;
    const QPointF down = groundDirection;
    const QPointF side(-down.y(), down.x());
    // Start just below the node dot instead of covering it; the dot scales like
    // zoomFactor but stops at its 3 px floor.
    const QPointF origin = anchor + down * (2.4 * ui * std::max(zoomFactor, 0.4));
    const auto at = [&](double u, double v) { return origin + side * (u * s) + down * (v * s); };

    // Glyph in local units: u across, v from the node toward the ground.
    QPainterPath body;
    QVector<QPair<QPointF, double>> rollers;
    const double groundV = supportGroundV(glyph);
    switch (glyph) {
    case SupportGlyph::Fixed:
        body.addPolygon(QPolygonF{at(-6.0, 0.0), at(6.0, 0.0), at(6.0, 10.0), at(-6.0, 10.0)});
        body.closeSubpath();
        break;
    case SupportGlyph::Pinned:
        body.addPolygon(QPolygonF{at(0.0, 0.0), at(7.0, 11.5), at(-7.0, 11.5)});
        body.closeSubpath();
        break;
    case SupportGlyph::Roller:
        body.addPolygon(QPolygonF{at(0.0, 0.0), at(7.0, 9.0), at(-7.0, 9.0)});
        body.closeSubpath();
        rollers.push_back({at(-3.9, 11.3), 2.3 * s});
        rollers.push_back({at(3.9, 11.3), 2.3 * s});
        break;
    }

    QPainterPath ground;
    ground.moveTo(at(-10.0, groundV));
    ground.lineTo(at(10.0, groundV));
    QPainterPath hatch;
    if (sizeFactor > 0.75) {
        for (double u = -8.5; u <= 10.0; u += 3.4) {
            hatch.moveTo(at(u, groundV));
            hatch.lineTo(at(u - 3.0, groundV + 4.2));
        }
    }

    const QColor stroke = selected ? QColor(255, 226, 64) : QColor(102, 218, 140);
    const QColor fill = selected ? QColor(148, 116, 18, 235) : QColor(36, 104, 66, 235);
    const QColor hatchColor = selected ? QColor(255, 226, 64, 210) : QColor(102, 218, 140, 185);
    const QColor halo(8, 12, 16, selected ? 200 : 165);
    // Strokes keep a minimum width so small symbols don't fade; halos follow the size.
    const double strokeScale = std::max(s, 0.65 * ui);
    const auto pen = [strokeScale](const QColor& color, double width) {
        return QPen(color, width * strokeScale, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin);
    };
    const auto haloPen = [&](double strokeWidth) {
        return QPen(halo, strokeWidth * strokeScale + 2.5 * s, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin);
    };

    painter.save();
    painter.setRenderHint(QPainter::Antialiasing, true);
    painter.setBrush(Qt::NoBrush);
    if (selected) {
        painter.setPen(pen(QColor(255, 236, 120, 80), 7.5));
        painter.drawPath(body);
        painter.drawPath(ground);
    }
    // A dark halo keeps the symbol legible over dense meshes and bright members.
    painter.setPen(haloPen(1.6));
    painter.drawPath(body);
    painter.drawPath(ground);
    painter.setPen(haloPen(1.1));
    painter.drawPath(hatch);
    for (const auto& roller : rollers) {
        painter.drawEllipse(roller.first, roller.second, roller.second);
    }

    painter.setPen(pen(hatchColor, 1.1));
    painter.drawPath(hatch);
    painter.setPen(pen(stroke, 1.7));
    painter.drawPath(ground);
    painter.setPen(pen(stroke, 1.5));
    painter.setBrush(fill);
    painter.drawPath(body);
    for (const auto& roller : rollers) {
        painter.drawEllipse(roller.first, roller.second, roller.second);
    }
    painter.restore();
}

void drawScreenArrow(QPainter& painter,
                     const QPointF& tail,
                     const QPointF& tip,
                     const QColor& color,
                     double uiScale,
                     double lineWidth = 2.0,
                     double sizeFactor = 1.0) {
    const double base = std::max(uiScale, 0.75);
    const double s = base * sizeFactor;
    const QPointF vector = tip - tail;
    const double length = std::hypot(vector.x(), vector.y());
    if (!(length > 1.0e-8)) {
        return;
    }
    const QPointF direction = vector / length;
    const QPointF normal(-direction.y(), direction.x());
    const double headScale = std::max(s, 0.45 * base);
    const double headLength = std::min(12.0 * headScale, std::max(7.0 * headScale, length * 0.32));
    const double headWidth = 5.0 * headScale;

    painter.setRenderHint(QPainter::Antialiasing, true);
    painter.setPen(QPen(color, lineWidth * std::max(s, 0.6 * base), Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
    painter.setBrush(color);
    painter.drawLine(tail, tip);

    QPolygonF head;
    head << tip
         << tip - direction * headLength + normal * headWidth
         << tip - direction * headLength - normal * headWidth;
    painter.drawPolygon(head);
}

QColor annotationFillColor(const QColor& color) {
    return QColor(color.red(), color.green(), color.blue(), 38);
}

QColor annotationBorderColor(const QColor& color) {
    return QColor(color.red(), color.green(), color.blue(), 224);
}

// 标签相对锚点的 8 个方位（屏幕坐标，y 向下）：右、左、上、下、右上、左上、右下、左下。
constexpr std::array<QPointF, 8> kAnnotationDirections = {
    QPointF(1.0, 0.0), QPointF(-1.0, 0.0), QPointF(0.0, -1.0), QPointF(0.0, 1.0),
    QPointF(0.72, -0.72), QPointF(-0.72, -0.72), QPointF(0.72, 0.72), QPointF(-0.72, 0.72)};

// 显式 placement 对应的首选方位下标；auto 或无法识别时返回 -1。
int annotationPlacementDirection(const QString& placement) {
    QString key = placement.trimmed().toLower();
    key.remove(QLatin1Char('_'));
    key.remove(QLatin1Char('-'));
    if (key == QStringLiteral("right")) return 0;
    if (key == QStringLiteral("left")) return 1;
    if (key == QStringLiteral("top") || key == QStringLiteral("above") || key == QStringLiteral("up")) return 2;
    if (key == QStringLiteral("bottom") || key == QStringLiteral("below") || key == QStringLiteral("down")) return 3;
    if (key == QStringLiteral("topright") || key == QStringLiteral("righttop")) return 4;
    if (key == QStringLiteral("topleft") || key == QStringLiteral("lefttop")) return 5;
    if (key == QStringLiteral("bottomright") || key == QStringLiteral("rightbottom")) return 6;
    if (key == QStringLiteral("bottomleft") || key == QStringLiteral("leftbottom")) return 7;
    return -1;
}

QColor scalarColorMap(double value, double maxAbsValue) {
    if (!(maxAbsValue > 1.0e-12)) {
        return QColor::fromRgbF(0.76, 0.76, 0.76, 0.98);
    }
    const double t = std::clamp(value / maxAbsValue, -1.0, 1.0);
    const struct Stop {
        double x;
        QColor color;
    } stops[] = {
        {-1.00, QColor(0, 0, 180, 250)},
        {-0.66, QColor(0, 82, 255, 250)},
        {-0.33, QColor(0, 205, 255, 250)},
        { 0.00, QColor(38, 190, 82, 250)},
        { 0.33, QColor(245, 235, 48, 250)},
        { 0.66, QColor(255, 138, 20, 250)},
        { 1.00, QColor(220, 0, 0, 250)}
    };

    for (std::size_t idx = 1; idx < std::size(stops); ++idx) {
        if (t > stops[idx].x) {
            continue;
        }
        const Stop& a = stops[idx - 1];
        const Stop& b = stops[idx];
        const double span = std::max(1.0e-12, b.x - a.x);
        const double u = std::clamp((t - a.x) / span, 0.0, 1.0);
        return QColor::fromRgbF(a.color.redF() + (b.color.redF() - a.color.redF()) * u,
                                a.color.greenF() + (b.color.greenF() - a.color.greenF()) * u,
                                a.color.blueF() + (b.color.blueF() - a.color.blueF()) * u,
                                a.color.alphaF() + (b.color.alphaF() - a.color.alphaF()) * u);
    }

    return stops[std::size(stops) - 1].color;
}

QColor displacementColorMap(double value, double maxValue) {
    if (!(maxValue > 1.0e-12)) {
        return QColor::fromRgbF(0.76, 0.76, 0.76, 0.98);
    }
    return scalarColorMap(std::clamp(value, 0.0, maxValue), maxValue);
}

QColor signedDisplacementColorMap(double value, double maxAbsValue) {
    return scalarColorMap(value, maxAbsValue);
}

QColor scaledColor(const QColor& color, float factor, float alphaScale = 1.0f) {
    QColor scaled = color;
    scaled.setRedF(std::clamp(static_cast<float>(color.redF()) * factor, 0.0f, 1.0f));
    scaled.setGreenF(std::clamp(static_cast<float>(color.greenF()) * factor, 0.0f, 1.0f));
    scaled.setBlueF(std::clamp(static_cast<float>(color.blueF()) * factor, 0.0f, 1.0f));
    scaled.setAlphaF(std::clamp(static_cast<float>(color.alphaF()) * alphaScale, 0.0f, 1.0f));
    return scaled;
}

struct InflationDisplayTriangle {
    std::array<int, 3> subnodeIds = {0, 0, 0};
    bool cap = false;
};

std::vector<InflationDisplayTriangle> inflationDisplayTriangles(
    const gt::model::GuiModel& model,
    const std::vector<int>& targetMembraneElementIds,
    gt::model::InflationClosureMode closureMode) {
    std::vector<InflationDisplayTriangle> triangles;
    triangles.reserve(targetMembraneElementIds.size() + 8);

    std::map<std::pair<int, int>, std::vector<std::array<int, 2>>> edgeUses;
    std::unordered_set<int> seenElements;
    for (int elementId : targetMembraneElementIds) {
        if (elementId <= 0 || !seenElements.insert(elementId).second) {
            continue;
        }
        const gt::model::Element* element = model.findElement(elementId);
        if (element == nullptr
            || !gt::model::isMembraneElement(*element)
            || element->subnodeIds.size() != 3) {
            continue;
        }
        const std::array<int, 3> ids = {
            element->subnodeIds[0],
            element->subnodeIds[1],
            element->subnodeIds[2]
        };
        triangles.push_back({ids, false});
        for (int idx = 0; idx < 3; ++idx) {
            const int a = ids[static_cast<std::size_t>(idx)];
            const int b = ids[static_cast<std::size_t>((idx + 1) % 3)];
            if (a > 0 && b > 0 && a != b) {
                edgeUses[std::minmax(a, b)].push_back({a, b});
            }
        }
    }

    if (closureMode != gt::model::InflationClosureMode::AutoPlanarCap) {
        return triangles;
    }

    std::vector<std::array<int, 2>> openEdges;
    for (const auto& [edge, uses] : edgeUses) {
        if (uses.size() == 1) {
            openEdges.push_back(uses.front());
        }
    }
    if (openEdges.size() < 3) {
        return triangles;
    }

    std::unordered_map<int, int> nextByNode;
    std::unordered_map<int, int> incomingCount;
    for (const auto& edge : openEdges) {
        if (!nextByNode.emplace(edge[0], edge[1]).second) {
            return triangles;
        }
        ++incomingCount[edge[1]];
    }
    for (const auto& [nodeId, nextNode] : nextByNode) {
        Q_UNUSED(nextNode);
        if (incomingCount[nodeId] != 1) {
            return triangles;
        }
    }

    std::vector<int> loop;
    const int start = openEdges.front()[0];
    int current = start;
    std::unordered_set<int> visited;
    while (current > 0 && visited.insert(current).second) {
        loop.push_back(current);
        const auto nextIt = nextByNode.find(current);
        if (nextIt == nextByNode.end()) {
            return triangles;
        }
        current = nextIt->second;
        if (current == start) {
            break;
        }
    }
    if (loop.size() < 3 || current != start || loop.size() != nextByNode.size()) {
        return triangles;
    }
    for (std::size_t idx = 1; idx + 1 < loop.size(); ++idx) {
        triangles.push_back({{loop[0], loop[idx + 1], loop[idx]}, true});
    }
    return triangles;
}

std::vector<InflationDisplayTriangle> inflationDisplayTriangles(
    const gt::model::GuiModel& model,
    const gt::model::InflationLoad& load) {
    return inflationDisplayTriangles(model, load.targetMembraneElementIds, load.closureMode);
}

QVector3D inflationDisplayCentroid(const gt::model::GuiModel& model,
                                   const gt::model::InflationLoad& load,
                                   bool* okOut = nullptr) {
    QVector3D centroid(0.0f, 0.0f, 0.0f);
    int count = 0;
    std::unordered_set<int> seenSubnodes;
    for (int elementId : load.targetMembraneElementIds) {
        const gt::model::Element* element = model.findElement(elementId);
        if (element == nullptr) {
            continue;
        }
        for (int subnodeId : element->subnodeIds) {
            if (subnodeId <= 0 || !seenSubnodes.insert(subnodeId).second) {
                continue;
            }
            const gt::model::Subnode* subnode = model.findSubnode(subnodeId);
            if (subnode == nullptr) {
                continue;
            }
            centroid += subnode->localCoord;
            ++count;
        }
    }
    if (okOut != nullptr) {
        *okOut = count > 0;
    }
    return count > 0 ? centroid / static_cast<float>(count) : QVector3D(0.0f, 0.0f, 0.0f);
}

struct RuntimeNodeTopology {
    std::vector<QVector3D> vertices;
    std::vector<std::array<int, 3>> faces;
    std::vector<std::array<int, 2>> edges;
    // 与 faces 对应的逐角法向（世界坐标，平滑着色用）；为空时按三角形平面着色。
    std::vector<std::array<QVector3D, 3>> cornerNormals;
    // 网格实体的平滑结构（edges 就是它的棱线）：选中时据此按视线补画轮廓线。
    std::shared_ptr<const gt::rendering::MeshSmoothing> smoothing;

    bool hasSurface() const noexcept {
        return vertices.size() >= 3 && !faces.empty();
    }

    bool hasWireframe() const noexcept {
        return vertices.size() >= 2 && !edges.empty();
    }

    bool hasRenderableEntity() const noexcept {
        return hasSurface() || hasWireframe();
    }
};

bool isSingleNode(const gt::model::GeneralizedNode& node) {
    return node.kind.trimmed().compare(QStringLiteral("Single node"), Qt::CaseInsensitive) == 0;
}

bool isRealJointBody(const gt::model::GeneralizedNode& node) {
    const QString kind = node.kind.trimmed();
    return kind.compare(QStringLiteral("Real Joint"), Qt::CaseInsensitive) == 0
           || kind.compare(QStringLiteral("Real Joint Connector"), Qt::CaseInsensitive) == 0;
}

bool shouldDrawMeshWireframeForNode(const gt::model::GeneralizedNode& node) {
    const QString kind = node.kind.trimmed();
    if (isRealJointBody(node)
        || kind.compare(QStringLiteral("STL"), Qt::CaseInsensitive) == 0
        || kind.compare(QStringLiteral("Rigid body"), Qt::CaseInsensitive) == 0
        || kind.compare(QStringLiteral("Merged Rigid Body"), Qt::CaseInsensitive) == 0) {
        return false;
    }
    return true;
}

struct RuntimeTopologyCacheKey {
    const gt::model::GuiModel* model = nullptr;
    int nodeId = 0;
    bool showSolidEdges = false;

    bool operator==(const RuntimeTopologyCacheKey& other) const noexcept {
        return model == other.model
               && nodeId == other.nodeId
               && showSolidEdges == other.showSolidEdges;
    }
};

struct RuntimeTopologyCacheKeyHash {
    std::size_t operator()(const RuntimeTopologyCacheKey& key) const noexcept {
        const std::size_t modelHash = std::hash<const void*>{}(static_cast<const void*>(key.model));
        const std::size_t nodeHash = std::hash<int>{}(key.nodeId);
        const std::size_t modeHash = std::hash<bool>{}(key.showSolidEdges);
        return modelHash ^ (nodeHash << 1) ^ (modeHash << 2);
    }
};

std::unordered_map<RuntimeTopologyCacheKey, RuntimeNodeTopology, RuntimeTopologyCacheKeyHash>& runtimeTopologyCache() {
    static std::unordered_map<RuntimeTopologyCacheKey, RuntimeNodeTopology, RuntimeTopologyCacheKeyHash> cache;
    return cache;
}

void invalidateRuntimeTopologyCache(const gt::model::GuiModel* model) {
    if (model == nullptr) {
        return;
    }
    auto& cache = runtimeTopologyCache();
    std::erase_if(cache, [model](const auto& entry) {
        return entry.first.model == model;
    });
}

double geometryScale(const std::vector<QVector3D>& points) {
    if (points.empty()) {
        return 1.0;
    }

    QVector3D minPoint = points.front();
    QVector3D maxPoint = points.front();
    for (const QVector3D& point : points) {
        minPoint.setX(std::min(minPoint.x(), point.x()));
        minPoint.setY(std::min(minPoint.y(), point.y()));
        minPoint.setZ(std::min(minPoint.z(), point.z()));
        maxPoint.setX(std::max(maxPoint.x(), point.x()));
        maxPoint.setY(std::max(maxPoint.y(), point.y()));
        maxPoint.setZ(std::max(maxPoint.z(), point.z()));
    }

    return std::max({1.0,
                     static_cast<double>(std::abs(maxPoint.x() - minPoint.x())),
                     static_cast<double>(std::abs(maxPoint.y() - minPoint.y())),
                     static_cast<double>(std::abs(maxPoint.z() - minPoint.z()))});
}

double geometryTolerance(const std::vector<QVector3D>& points) {
    return std::max(1.0e-6, geometryScale(points) * 1.0e-5);
}

bool nearlySamePoint(const QVector3D& a, const QVector3D& b, double tol) {
    return static_cast<double>((a - b).length()) <= tol;
}

std::vector<QVector3D> deduplicatePoints(const std::vector<QVector3D>& points, double tol) {
    std::vector<QVector3D> uniquePoints;
    uniquePoints.reserve(points.size());
    for (const QVector3D& point : points) {
        const auto it = std::find_if(uniquePoints.begin(),
                                     uniquePoints.end(),
                                     [&](const QVector3D& existing) {
                                         return nearlySamePoint(point, existing, tol);
                                     });
        if (it == uniquePoints.end()) {
            uniquePoints.push_back(point);
        }
    }
    return uniquePoints;
}

// 简化刚体外形取全部子节点：启用/停用只决定能否连单元、参加拓扑，不改变刚体形状。
std::vector<QVector3D> nodePointsForDisplay(const gt::model::GeneralizedNode& node) {
    std::vector<QVector3D> points;
    points.reserve(node.subnodes.size());
    for (const auto& subnode : node.subnodes) {
        points.push_back(subnode.localCoord);
    }
    return points.empty() ? std::vector<QVector3D>{} : deduplicatePoints(points, geometryTolerance(points));
}

void addUniqueEdge(std::set<std::pair<int, int>>& edgeSet, int a, int b) {
    if (a == b || a < 0 || b < 0) {
        return;
    }
    if (a > b) {
        std::swap(a, b);
    }
    edgeSet.insert({a, b});
}

std::vector<std::array<int, 2>> edgesFromFaces(const std::vector<std::array<int, 3>>& faces) {
    std::set<std::pair<int, int>> edgeSet;
    for (const auto& face : faces) {
        addUniqueEdge(edgeSet, face[0], face[1]);
        addUniqueEdge(edgeSet, face[1], face[2]);
        addUniqueEdge(edgeSet, face[2], face[0]);
    }

    std::vector<std::array<int, 2>> edges;
    edges.reserve(edgeSet.size());
    for (const auto& entry : edgeSet) {
        edges.push_back({entry.first, entry.second});
    }
    return edges;
}

QVector3D averagePoint(const std::vector<QVector3D>& points) {
    if (points.empty()) {
        return QVector3D(0.0f, 0.0f, 0.0f);
    }

    QVector3D center(0.0f, 0.0f, 0.0f);
    for (const QVector3D& point : points) {
        center += point;
    }
    return center / static_cast<float>(points.size());
}

QVector3D chooseOrthogonalAxis(const QVector3D& normal) {
    if (std::abs(normal.x()) < 0.8f) {
        return QVector3D(1.0f, 0.0f, 0.0f);
    }
    if (std::abs(normal.y()) < 0.8f) {
        return QVector3D(0.0f, 1.0f, 0.0f);
    }
    return QVector3D(0.0f, 0.0f, 1.0f);
}

bool findLineDirection(const std::vector<QVector3D>& points,
                       double tol,
                       QVector3D* originOut,
                       QVector3D* directionOut) {
    if (points.size() < 2 || originOut == nullptr || directionOut == nullptr) {
        return false;
    }

    const QVector3D origin = points.front();
    for (std::size_t idx = 1; idx < points.size(); ++idx) {
        QVector3D direction = points[idx] - origin;
        if (static_cast<double>(direction.length()) <= tol) {
            continue;
        }
        direction.normalize();
        *originOut = origin;
        *directionOut = direction;
        return true;
    }
    return false;
}

bool pointsAreCollinear(const std::vector<QVector3D>& points,
                        const QVector3D& origin,
                        const QVector3D& direction,
                        double tol) {
    for (const QVector3D& point : points) {
        const QVector3D delta = point - origin;
        if (static_cast<double>(QVector3D::crossProduct(delta, direction).length()) > tol) {
            return false;
        }
    }
    return true;
}

bool findPlaneNormal(const std::vector<QVector3D>& points,
                     const QVector3D& origin,
                     const QVector3D& direction,
                     double tol,
                     QVector3D* normalOut) {
    if (normalOut == nullptr) {
        return false;
    }

    for (std::size_t idx = 1; idx < points.size(); ++idx) {
        const QVector3D candidate = points[idx] - origin;
        const QVector3D normal = QVector3D::crossProduct(direction, candidate);
        if (static_cast<double>(normal.length()) <= tol) {
            continue;
        }
        *normalOut = normal.normalized();
        return true;
    }
    return false;
}

bool pointsAreCoplanar(const std::vector<QVector3D>& points,
                       const QVector3D& origin,
                       const QVector3D& normal,
                       double tol) {
    for (const QVector3D& point : points) {
        const double signedDistance = static_cast<double>(QVector3D::dotProduct(point - origin, normal));
        if (std::abs(signedDistance) > tol) {
            return false;
        }
    }
    return true;
}

std::vector<int> sortAlongDirection(const std::vector<QVector3D>& points,
                                    const QVector3D& origin,
                                    const QVector3D& direction) {
    std::vector<int> indices;
    indices.reserve(points.size());
    for (int idx = 0; idx < static_cast<int>(points.size()); ++idx) {
        indices.push_back(idx);
    }

    std::sort(indices.begin(),
              indices.end(),
              [&](int lhs, int rhs) {
                  const double lhsProj = static_cast<double>(QVector3D::dotProduct(points[static_cast<std::size_t>(lhs)] - origin, direction));
                  const double rhsProj = static_cast<double>(QVector3D::dotProduct(points[static_cast<std::size_t>(rhs)] - origin, direction));
                  if (std::abs(lhsProj - rhsProj) > 1.0e-9) {
                      return lhsProj < rhsProj;
                  }
                  return lhs < rhs;
              });
    return indices;
}

struct ProjectedHullPoint {
    QPointF point;
    int index = 0;
};

double cross2D(const QPointF& a, const QPointF& b, const QPointF& c) {
    const QPointF ab = b - a;
    const QPointF ac = c - a;
    return ab.x() * ac.y() - ab.y() * ac.x();
}

std::vector<int> convexHull2DIndices(std::vector<ProjectedHullPoint> points, double tol) {
    if (points.size() <= 1) {
        std::vector<int> indices;
        indices.reserve(points.size());
        for (const auto& point : points) {
            indices.push_back(point.index);
        }
        return indices;
    }

    std::sort(points.begin(),
              points.end(),
              [tol](const ProjectedHullPoint& lhs, const ProjectedHullPoint& rhs) {
                  if (std::abs(lhs.point.x() - rhs.point.x()) > tol) {
                      return lhs.point.x() < rhs.point.x();
                  }
                  if (std::abs(lhs.point.y() - rhs.point.y()) > tol) {
                      return lhs.point.y() < rhs.point.y();
                  }
                  return lhs.index < rhs.index;
              });

    std::vector<ProjectedHullPoint> uniquePoints;
    uniquePoints.reserve(points.size());
    for (const auto& point : points) {
        if (uniquePoints.empty()) {
            uniquePoints.push_back(point);
            continue;
        }

        const QPointF delta = point.point - uniquePoints.back().point;
        if (std::hypot(delta.x(), delta.y()) > tol) {
            uniquePoints.push_back(point);
        }
    }

    if (uniquePoints.size() <= 2) {
        std::vector<int> indices;
        indices.reserve(uniquePoints.size());
        for (const auto& point : uniquePoints) {
            indices.push_back(point.index);
        }
        return indices;
    }

    std::vector<ProjectedHullPoint> hull;
    hull.reserve(uniquePoints.size() * 2);

    for (const auto& point : uniquePoints) {
        while (hull.size() >= 2
               && cross2D(hull[hull.size() - 2].point, hull.back().point, point.point) <= tol) {
            hull.pop_back();
        }
        hull.push_back(point);
    }

    const std::size_t lowerSize = hull.size();
    for (std::size_t idx = uniquePoints.size(); idx-- > 0;) {
        const auto& point = uniquePoints[idx];
        while (hull.size() > lowerSize
               && cross2D(hull[hull.size() - 2].point, hull.back().point, point.point) <= tol) {
            hull.pop_back();
        }
        hull.push_back(point);
    }

    if (!hull.empty()) {
        hull.pop_back();
    }

    std::vector<int> indices;
    indices.reserve(hull.size());
    for (const auto& point : hull) {
        indices.push_back(point.index);
    }
    return indices;
}

std::vector<int> buildPlanarHullOrder(const std::vector<QVector3D>& points,
                                      const std::vector<int>& pointIndices,
                                      const QVector3D& planeNormal,
                                      double tol) {
    if (pointIndices.size() <= 2) {
        return pointIndices;
    }

    const QVector3D origin = points[static_cast<std::size_t>(pointIndices.front())];
    QVector3D axisU;
    for (std::size_t idx = 1; idx < pointIndices.size(); ++idx) {
        axisU = points[static_cast<std::size_t>(pointIndices[idx])] - origin;
        axisU -= planeNormal * QVector3D::dotProduct(axisU, planeNormal);
        if (static_cast<double>(axisU.length()) > tol) {
            break;
        }
    }

    if (static_cast<double>(axisU.length()) <= tol) {
        axisU = QVector3D::crossProduct(planeNormal, chooseOrthogonalAxis(planeNormal));
    }
    if (static_cast<double>(axisU.length()) <= tol) {
        return pointIndices;
    }
    axisU.normalize();
    QVector3D axisV = QVector3D::crossProduct(planeNormal, axisU);
    if (static_cast<double>(axisV.length()) <= tol) {
        return pointIndices;
    }
    axisV.normalize();

    std::vector<ProjectedHullPoint> projectedPoints;
    projectedPoints.reserve(pointIndices.size());
    for (int pointIndex : pointIndices) {
        const QVector3D delta = points[static_cast<std::size_t>(pointIndex)] - origin;
        projectedPoints.push_back(ProjectedHullPoint{
            QPointF(static_cast<double>(QVector3D::dotProduct(delta, axisU)),
                    static_cast<double>(QVector3D::dotProduct(delta, axisV))),
            pointIndex
        });
    }

    return convexHull2DIndices(std::move(projectedPoints), tol);
}

RuntimeNodeTopology buildFallbackNodeTopology(const std::vector<QVector3D>& points) {
    RuntimeNodeTopology topology;
    topology.vertices = points;
    if (points.size() <= 1) {
        return topology;
    }

    if (points.size() == 2) {
        topology.edges.push_back({0, 1});
        return topology;
    }

    if (points.size() == 3) {
        topology.faces.push_back({0, 1, 2});
        topology.edges = {{ {0, 1}, {1, 2}, {0, 2} }};
        return topology;
    }

    const double tol = geometryTolerance(points);
    QVector3D origin;
    QVector3D lineDirection;
    if (!findLineDirection(points, tol, &origin, &lineDirection)) {
        topology.vertices.resize(1);
        return topology;
    }

    if (pointsAreCollinear(points, origin, lineDirection, tol)) {
        const std::vector<int> sortedIndices = sortAlongDirection(points, origin, lineDirection);
        for (std::size_t idx = 1; idx < sortedIndices.size(); ++idx) {
            topology.edges.push_back({
                sortedIndices[idx - 1],
                sortedIndices[idx]
            });
        }
        return topology;
    }

    QVector3D planeNormal;
    const bool hasPlaneNormal = findPlaneNormal(points, origin, lineDirection, tol, &planeNormal);
    if (!hasPlaneNormal) {
        planeNormal = QVector3D::crossProduct(lineDirection, chooseOrthogonalAxis(lineDirection));
        if (static_cast<double>(planeNormal.length()) > tol) {
            planeNormal.normalize();
        }
    }
    if (!hasPlaneNormal || pointsAreCoplanar(points, origin, planeNormal, tol * 2.0)) {
        std::vector<int> allIndices;
        allIndices.reserve(points.size());
        for (int idx = 0; idx < static_cast<int>(points.size()); ++idx) {
            allIndices.push_back(idx);
        }

        const std::vector<int> hullOrder = buildPlanarHullOrder(points, allIndices, planeNormal, tol);
        if (hullOrder.size() >= 3) {
            for (std::size_t idx = 1; idx + 1 < hullOrder.size(); ++idx) {
                topology.faces.push_back({hullOrder[0], hullOrder[idx], hullOrder[idx + 1]});
            }
            std::set<std::pair<int, int>> edgeSet;
            for (std::size_t idx = 0; idx < hullOrder.size(); ++idx) {
                addUniqueEdge(edgeSet,
                              hullOrder[idx],
                              hullOrder[(idx + 1) % hullOrder.size()]);
            }
            for (const auto& edge : edgeSet) {
                topology.edges.push_back({edge.first, edge.second});
            }
            return topology;
        }

        const std::vector<int> sortedIndices = sortAlongDirection(points, origin, lineDirection);
        for (std::size_t idx = 1; idx < sortedIndices.size(); ++idx) {
            topology.edges.push_back({
                sortedIndices[idx - 1],
                sortedIndices[idx]
            });
        }
        return topology;
    }

    struct HullPlane {
        QVector3D normal = QVector3D(0.0f, 0.0f, 1.0f);
        double offset = 0.0;
        std::vector<int> pointIndices;
    };

    const QVector3D centroid = averagePoint(points);
    std::vector<HullPlane> planes;
    for (int i = 0; i < static_cast<int>(points.size()) - 2; ++i) {
        for (int j = i + 1; j < static_cast<int>(points.size()) - 1; ++j) {
            for (int k = j + 1; k < static_cast<int>(points.size()); ++k) {
                QVector3D normal = QVector3D::crossProduct(points[static_cast<std::size_t>(j)] - points[static_cast<std::size_t>(i)],
                                                           points[static_cast<std::size_t>(k)] - points[static_cast<std::size_t>(i)]);
                if (static_cast<double>(normal.length()) <= tol) {
                    continue;
                }
                normal.normalize();
                double offset = -static_cast<double>(QVector3D::dotProduct(normal, points[static_cast<std::size_t>(i)]));

                double minSignedDistance = std::numeric_limits<double>::infinity();
                double maxSignedDistance = -std::numeric_limits<double>::infinity();
                for (const QVector3D& point : points) {
                    const double signedDistance = static_cast<double>(QVector3D::dotProduct(normal, point)) + offset;
                    minSignedDistance = std::min(minSignedDistance, signedDistance);
                    maxSignedDistance = std::max(maxSignedDistance, signedDistance);
                }

                if (maxSignedDistance > tol && minSignedDistance < -tol) {
                    continue;
                }
                if (maxSignedDistance > tol) {
                    normal = -normal;
                    offset = -offset;
                }
                if (static_cast<double>(QVector3D::dotProduct(normal, centroid)) + offset > tol) {
                    normal = -normal;
                    offset = -offset;
                }

                std::vector<int> pointIndices;
                pointIndices.reserve(points.size());
                for (int pointIdx = 0; pointIdx < static_cast<int>(points.size()); ++pointIdx) {
                    const double signedDistance = static_cast<double>(QVector3D::dotProduct(
                                                     normal,
                                                     points[static_cast<std::size_t>(pointIdx)]))
                                                 + offset;
                    if (std::abs(signedDistance) <= tol * 2.0) {
                        pointIndices.push_back(pointIdx);
                    }
                }
                if (pointIndices.size() < 3) {
                    continue;
                }

                std::sort(pointIndices.begin(), pointIndices.end());
                pointIndices.erase(std::unique(pointIndices.begin(), pointIndices.end()), pointIndices.end());

                bool merged = false;
                for (auto& plane : planes) {
                    const double alignment = static_cast<double>(QVector3D::dotProduct(plane.normal, normal));
                    if (alignment < 1.0 - 1.0e-4 || std::abs(plane.offset - offset) > tol * 4.0) {
                        continue;
                    }
                    plane.pointIndices.insert(plane.pointIndices.end(), pointIndices.begin(), pointIndices.end());
                    std::sort(plane.pointIndices.begin(), plane.pointIndices.end());
                    plane.pointIndices.erase(std::unique(plane.pointIndices.begin(), plane.pointIndices.end()),
                                             plane.pointIndices.end());
                    merged = true;
                    break;
                }

                if (!merged) {
                    planes.push_back(HullPlane{normal, offset, std::move(pointIndices)});
                }
            }
        }
    }

    std::set<std::pair<int, int>> edgeSet;
    for (const auto& plane : planes) {
        const std::vector<int> hullOrder = buildPlanarHullOrder(points, plane.pointIndices, plane.normal, tol);
        if (hullOrder.size() < 3) {
            continue;
        }

        for (std::size_t idx = 1; idx + 1 < hullOrder.size(); ++idx) {
            topology.faces.push_back({hullOrder[0], hullOrder[idx], hullOrder[idx + 1]});
        }
        for (std::size_t idx = 0; idx < hullOrder.size(); ++idx) {
            addUniqueEdge(edgeSet,
                          hullOrder[idx],
                          hullOrder[(idx + 1) % hullOrder.size()]);
        }
    }

    if (!topology.faces.empty()) {
        topology.edges.reserve(edgeSet.size());
        for (const auto& edge : edgeSet) {
            topology.edges.push_back({edge.first, edge.second});
        }
        return topology;
    }

    const std::vector<int> sortedIndices = sortAlongDirection(points, origin, lineDirection);
    for (std::size_t idx = 1; idx < sortedIndices.size(); ++idx) {
        topology.edges.push_back({
            sortedIndices[idx - 1],
            sortedIndices[idx]
        });
    }
    return topology;
}

// 网格的平滑结构（角点分组、棱线）只取决于网格拓扑与形状，刚体运动不改变它：按面表、面分组与
// 刚体不变的边长签名缓存，动画逐帧只按新坐标重算法向（线性）。网格实体（圆环体、实体建模结果等）
// 只画其中的棱线：B-rep 面交界或明显的折边，曲面内部与共面三角化的对角线不画。
std::shared_ptr<const gt::rendering::MeshSmoothing> meshSmoothingFor(const std::vector<QVector3D>& vertices,
                                                                     const std::vector<std::array<int, 3>>& faces,
                                                                     const std::vector<int>& faceGroups) {
    static std::unordered_map<quint64, std::shared_ptr<const gt::rendering::MeshSmoothing>> cache;
    quint64 key = 1469598103934665603ULL ^ static_cast<quint64>(vertices.size());
    const auto mix = [&key](quint64 value) {
        key = (key ^ value) * 1099511628211ULL;
    };
    double edgeLengthSum = 0.0;
    for (const auto& face : faces) {
        for (int index : face) {
            mix(static_cast<quint64>(static_cast<unsigned int>(index)));
        }
        if (face[0] >= 0 && face[1] >= 0 && face[2] >= 0 && face[0] < static_cast<int>(vertices.size())
            && face[1] < static_cast<int>(vertices.size()) && face[2] < static_cast<int>(vertices.size())) {
            const QVector3D& a = vertices[static_cast<std::size_t>(face[0])];
            const QVector3D& b = vertices[static_cast<std::size_t>(face[1])];
            const QVector3D& c = vertices[static_cast<std::size_t>(face[2])];
            edgeLengthSum += static_cast<double>((b - a).lengthSquared() + (c - b).lengthSquared() + (a - c).lengthSquared());
        }
    }
    const bool grouped = faceGroups.size() == faces.size();
    mix(grouped ? 1ULL : 2ULL);
    if (grouped) {
        for (int group : faceGroups) {
            mix(static_cast<quint64>(static_cast<unsigned int>(group)));
        }
    }
    // 边长平方和取 4 位有效数字：刚体运动下不变（浮点误差偶尔跨档只会多算一次），缩放、变形后会变。
    mix(edgeLengthSum > 0.0 ? static_cast<quint64>(std::llround(std::log10(edgeLengthSum) * 1.0e4)) : 0ULL);
    const auto it = cache.find(key);
    if (it != cache.end()) {
        return it->second;
    }
    if (cache.size() > 512) {
        cache.clear();
    }
    auto smoothing = std::make_shared<const gt::rendering::MeshSmoothing>(
        gt::rendering::buildMeshSmoothing(vertices, faces, grouped ? faceGroups : std::vector<int>{}));
    cache.emplace(key, smoothing);
    return smoothing;
}

RuntimeNodeTopology buildRuntimeNodeTopologyUncached(const gt::model::GeneralizedNode& node, bool showSolidEdges, const gt::model::GuiModel& source) {
    RuntimeNodeTopology topology;
    if (showSolidEdges && !node.meshVertices.empty() && !node.meshFaces.empty()) {
        topology.vertices = node.meshVertices;
        gt::rendering::compound::springs(node, source, topology.vertices);
        topology.faces = node.meshFaces;
        const auto smoothing = meshSmoothingFor(node.meshVertices, node.meshFaces, node.meshFaceGroups);
        topology.cornerNormals = gt::rendering::evaluateCornerNormals(*smoothing, topology.vertices, node.meshFaces);
        // Keep feature edges and face adjacency even when the unselected
        // body has no visible wires. Selection never needs triangulation seams.
        topology.smoothing = smoothing;
        if (gt::model::isMeshSolidKind(node.kind) || isRealJointBody(node)) {
            topology.edges = smoothing->edges;
        } else if (shouldDrawMeshWireframeForNode(node)) {
            topology.edges = edgesFromFaces(node.meshFaces);
        }
        return topology;
    }

    const std::vector<QVector3D> displayPoints = nodePointsForDisplay(node);
    if (displayPoints.empty()) {
        return topology;
    }
    return buildFallbackNodeTopology(displayPoints);
}

bool usesGeometryEdges(const gt::model::GeneralizedNode& node) {
    return !node.geometryLink.isEmpty() && !node.geometryLink.value(QStringLiteral("preserveAnchors")).toBool();
}

const RuntimeNodeTopology& runtimeNodeTopology(const gt::model::GeneralizedNode& node,
                                               const gt::model::GuiModel* model,
                                               bool showSolidEdges) {
    static const RuntimeNodeTopology emptyTopology;
    if (model == nullptr) {
        return emptyTopology;
    }
    // 几何生成的实体按实际外形画。结构区接入的网格仍遵循原来的线框设置。
    showSolidEdges = showSolidEdges || usesGeometryEdges(node);

    auto& cache = runtimeTopologyCache();
    const RuntimeTopologyCacheKey key{model, node.id, showSolidEdges};
    const auto existingIt = cache.find(key);
    if (existingIt != cache.end()) {
        return existingIt->second;
    }

    auto [insertedIt, inserted] = cache.emplace(key, buildRuntimeNodeTopologyUncached(node, showSolidEdges, *model));
    Q_UNUSED(inserted);
    return insertedIt->second;
}

// 选中刚体发光的线：棱线，加上网格实体沿视线 viewDirection 的外轮廓（球面这类没有棱的曲面靠它显出选中）。
std::vector<std::array<int, 2>> selectionGlowEdges(const RuntimeNodeTopology& topology, const QVector3D& viewDirection) {
    std::vector<std::array<int, 2>> edges = topology.smoothing ? topology.smoothing->edges : topology.edges;
    if (topology.smoothing != nullptr) {
        const std::vector<std::array<int, 2>> outline =
            gt::rendering::silhouetteEdges(*topology.smoothing, topology.vertices, topology.faces, viewDirection);
        edges.insert(edges.end(), outline.begin(), outline.end());
    }
    return edges;
}

}

std::vector<std::pair<int, int>> elementEdgePairs(const gt::model::Element& element);
long long elementSegmentScalarKey(int elementId, std::size_t segmentIndex);
std::vector<std::pair<int, int>> superElementEdgePairs(const gt::model::SuperElement& superElement);
QVector<int> beamElementSubnodeIds(const gt::model::BeamElement& beamElement);

// 几何层的 GPU 缓冲：不透明实体面、半透明轮廓面、虚影面（逐角法向的光照顶点）与扩展好的棱线顶点。
struct SceneViewportWidget::GeometryLayerGpuCache {
    quint64 displayRevision = 0;
    QString styleKey;  // 刚体颜色等显示设置，变了要重建
    bool valid = false;
    bool uploadPending = true;
    std::vector<SceneLitVertex> opaque;
    struct SurfaceBatch {
        std::size_t first;
        int owner;
        gt::rendering::AssetAppearance appearance;
    };
    std::vector<SurfaceBatch> surfaces;
    std::vector<SceneLitVertex> translucent;
    std::vector<SceneLitVertex> ghost;
    QOpenGLBuffer opaqueBuffer{QOpenGLBuffer::VertexBuffer};
    QOpenGLBuffer translucentBuffer{QOpenGLBuffer::VertexBuffer};
    QOpenGLBuffer ghostBuffer{QOpenGLBuffer::VertexBuffer};
    QOpenGLBuffer edgeBuffer{QOpenGLBuffer::VertexBuffer};
    std::vector<WireframeCacheRange> edgeRanges;
    std::vector<WireframeCacheRange> ghostEdgeRanges;
};

namespace {

QColor surfaceTint(QColor fill, const gt::rendering::AssetAppearance& appearance) {
    if (!appearance.color.isValid() && appearance.material.isEmpty()) return fill;
    const auto c = gt::rendering::StudioMaterial(fill, .34f, .32f, appearance).base;
    return QColor::fromRgbF(c.x(), c.y(), c.z(), fill.alphaF());
}

// 刚体表面颜色（选中/悬停不改表面颜色，只靠棱线发光表示）。
QColor rigidSurfaceFill(const SceneViewportWidget::DisplayStyle& style,
                        bool actualSections,
                        const QColor& preview,
                        bool renderable,
                        const gt::rendering::AssetAppearance& appearance) {
    QColor fill = preview.isValid()
                      ? QColor(preview.red(), preview.green(), preview.blue(), renderable ? 112 : 96)
                      : (style.useDefaultRigidColor
                             ? (renderable ? (actualSections ? defaultRigidBodyActualSectionColor(true)
                                                             : defaultRigidBodyVisualColor(true))
                                           : (actualSections ? defaultRigidBodyActualSectionColor(false)
                                                             : defaultRigidBodyVisualColor(false)))
                             : QColor(style.rigidColor.red(), style.rigidColor.green(), style.rigidColor.blue(),
                                      std::clamp(static_cast<int>(std::lround(
                                                     std::clamp(style.rigidOpacity, 0.0, 1.0) * 255.0)),
                                                 0, 255)));
    if (actualSections) {
        fill.setAlpha(255);
    }
    return preview.isValid() ? fill : surfaceTint(fill, appearance);
}

// 未选中刚体的棱线颜色。
QColor rigidEdgeColor(bool actualSections, const QColor& preview, bool renderable) {
    QColor wire;
    if (preview.isValid()) {
        wire = preview;
        wire.setAlphaF(actualSections ? 1.0 : (renderable ? 0.86 : 0.96));
    } else if (renderable) {
        wire = QColor(18, 92, 98);
        wire.setAlphaF(actualSections ? 1.0 : 0.58);
    } else {
        wire = QColor(143, 148, 153);
        wire.setAlphaF(0.95);
    }
    return wire;
}

} // namespace

// 刚体表面（按是否剔除背面分两块，带索引：平滑面上的角点共用顶点）与棱线（按线宽分区）。
struct SceneViewportWidget::RigidBodyGpuCache {
    quint64 signature = 0;
    bool valid = false;
    std::unordered_set<int> ownerIds; // 由缓存画的刚体；其余（选中/悬停）逐帧画
    std::array<QOpenGLBuffer, 2> surfaceVertices{QOpenGLBuffer(QOpenGLBuffer::VertexBuffer),
                                                 QOpenGLBuffer(QOpenGLBuffer::VertexBuffer)};
    std::array<QOpenGLBuffer, 2> surfaceIndices{QOpenGLBuffer(QOpenGLBuffer::IndexBuffer),
                                                QOpenGLBuffer(QOpenGLBuffer::IndexBuffer)};
    std::array<int, 2> indexCounts{0, 0};
    QOpenGLBuffer edges{QOpenGLBuffer::VertexBuffer};
    std::vector<WireframeCacheRange> edgeRanges;
    // 每个刚体在各块里的区间（按缓冲顺序）。选中/悬停的刚体画时跳过，由逐帧路径发光重画，
    // 所以悬停不触发重建。
    struct OwnerRun {
        int owner = 0;
        int first = 0;
        int count = 0;
    };
    std::array<std::vector<OwnerRun>, 2> surfaceRuns;
    std::vector<std::vector<OwnerRun>> edgeRuns; // 与 edgeRanges 一一对应，单位为扩展后的顶点

    void destroy() {
        for (auto* buffer : {&surfaceVertices[0], &surfaceVertices[1], &surfaceIndices[0], &surfaceIndices[1], &edges}) {
            if (buffer->isCreated()) {
                buffer->destroy();
            }
        }
        valid = false;
        ownerIds.clear();
        surfaceRuns = {};
        edgeRuns.clear();
        edgeRanges.clear();
    }
};

SceneViewportWidget::SceneViewportWidget(QWidget* parent)
    : QOpenGLWidget(parent)
    , geometryLayerGpu_(std::make_unique<GeometryLayerGpuCache>())
    , rigidBodyGpu_(std::make_unique<RigidBodyGpuCache>()) {
    setMinimumSize(gt::ui::dps(640, 420));
    setAutoFillBackground(false);
    setMouseTracking(true);
    // 点击视口获得键盘焦点，使拾取过程中的回车快捷键（如应用单元）可用。
    setFocusPolicy(Qt::ClickFocus);
    setUpdateBehavior(QOpenGLWidget::PartialUpdate);
    updateCursorForMode();
}

SceneViewportWidget::~SceneViewportWidget() {
    if (context() != nullptr) {
        makeCurrent();
    }
    studio_.reset();
    destroySectionGpuResources();
    destroyGeometryLayerGpuResources();
    rigidBodyGpu_->destroy();
    delete sectionShaderProgram_;
    sectionShaderProgram_ = nullptr;
    delete sectionGpuShaderProgram_;
    sectionGpuShaderProgram_ = nullptr;
    if (context() != nullptr) {
        doneCurrent();
    }
}

SceneViewportWidget::DisplayStyle SceneViewportWidget::defaultDisplayStyle() {
    return DisplayStyle{};
}

void SceneViewportWidget::invalidateModelCache() {
    membraneSurfaceValid_ = false;
    modelCache_ = CachedModelData{};
    modelCache_.model = projectionAnchorModel_ != nullptr ? projectionAnchorModel_ : guiModel_;
    modelCache_.showSolidEdges = displayOptions_.showSolidEdges;
    invalidateSectionGpuCache();
    invalidateBeamLineCache();
}

void SceneViewportWidget::ensureModelCache() const {
    const gt::model::GuiModel* projectionModel =
        projectionAnchorModel_ != nullptr ? projectionAnchorModel_ : guiModel_;
    if (modelCache_.valid
        && modelCache_.model == projectionModel
        && modelCache_.showSolidEdges == displayOptions_.showSolidEdges) {
        return;
    }

    modelCache_ = CachedModelData{};
    modelCache_.valid = true;
    modelCache_.model = projectionModel;
    modelCache_.showSolidEdges = displayOptions_.showSolidEdges;
    // 每次真正重建缓存都 +1：几何/坐标/拓扑/动画帧变化的可靠信号，供线框 VBO 缓存签名使用。
    ++modelCacheBuildId_;

    if (projectionModel == nullptr) {
        return;
    }

    bool hasBounds = false;
    auto accumulateBounds = [&](const QVector3D& point) {
        if (!hasBounds) {
            modelCache_.minPoint = point;
            modelCache_.maxPoint = point;
            hasBounds = true;
            return;
        }
        modelCache_.minPoint.setX(std::min(modelCache_.minPoint.x(), point.x()));
        modelCache_.minPoint.setY(std::min(modelCache_.minPoint.y(), point.y()));
        modelCache_.minPoint.setZ(std::min(modelCache_.minPoint.z(), point.z()));
        modelCache_.maxPoint.setX(std::max(modelCache_.maxPoint.x(), point.x()));
        modelCache_.maxPoint.setY(std::max(modelCache_.maxPoint.y(), point.y()));
        modelCache_.maxPoint.setZ(std::max(modelCache_.maxPoint.z(), point.z()));
    };

    for (const auto& node : projectionModel->generalizedNodes()) {
        const RuntimeNodeTopology& topology = runtimeNodeTopology(node, projectionModel, displayOptions_.showSolidEdges);
        QVector3D representative(0.0f, 0.0f, 0.0f);
        int representativeCount = 0;

        for (const QVector3D& vertex : topology.vertices) {
            accumulateBounds(vertex);
            representative += vertex;
            ++representativeCount;
        }

        if (representativeCount > 0) {
            modelCache_.representativePoints[node.id] =
                representative / static_cast<float>(representativeCount);
        }
    }

    modelCache_.hasContentBounds = hasBounds;
    modelCache_.contentMinPoint = modelCache_.minPoint;
    modelCache_.contentMaxPoint = modelCache_.maxPoint;
    modelCache_.hasGeometry = hasBounds;
    const gt::model::GuiModel* groundModel = guiModel_ != nullptr ? guiModel_ : projectionModel;
    if (groundModel != nullptr
        && groundModel->groundContactOptions().enabled
        && displayOptions_.showGround) {
        const gt::model::GroundContactOptions& ground = groundModel->groundContactOptions();
        const auto corners = groundPlaneCorners(ground.groundZ);
        for (const QVector3D& corner : corners) {
            accumulateBounds(corner);
        }
    }

    if (guiModel_ != nullptr) {
        for (const auto& node : guiModel_->generalizedNodes()) {
            QVector3D representative(0.0f, 0.0f, 0.0f);
            int representativeCount = 0;

            QVector<int> activeIds;
            QVector<int> interactiveIds;
            activeIds.reserve(static_cast<qsizetype>(node.subnodes.size()));
            interactiveIds.reserve(static_cast<qsizetype>(node.subnodes.size()));
            for (const auto& subnode : node.subnodes) {
                modelCache_.subnodeCoords[subnode.id] = subnode.localCoord;
                modelCache_.subnodeOwners[subnode.id] = node.id;
                const bool interactive = guiModel_->isInteractiveSubnode(subnode.id);
                if (interactive) {
                    interactiveIds.push_back(subnode.id);
                    modelCache_.activeSubnodes.push_back(ProjectedSubnode{
                        subnode.id,
                        QPointF(),
                        subnode.localCoord
                    });
                }
                if (!subnode.active) {
                    continue;
                }

                activeIds.push_back(subnode.id);
                representative += subnode.localCoord;
                ++representativeCount;
            }

            if (!activeIds.isEmpty()) {
                modelCache_.ownerActiveSubnodeIds[node.id] = activeIds;
            }
            if (!interactiveIds.isEmpty()) {
                modelCache_.ownerInteractiveSubnodeIds[node.id] = interactiveIds;
            }
            if (representativeCount > 0
                && modelCache_.representativePoints.find(node.id) == modelCache_.representativePoints.end()) {
                modelCache_.representativePoints[node.id] =
                    representative / static_cast<float>(representativeCount);
            }
        }
    }

    modelCache_.hasGeometry = hasBounds;
}

std::array<QVector3D, 4> SceneViewportWidget::groundPlaneCorners(double z) const {
    ensureModelCache();
    double minX = -1.0;
    double maxX = 1.0;
    double minY = -1.0;
    double maxY = 1.0;
    if (modelCache_.hasContentBounds) {
        minX = static_cast<double>(modelCache_.contentMinPoint.x());
        maxX = static_cast<double>(modelCache_.contentMaxPoint.x());
        minY = static_cast<double>(modelCache_.contentMinPoint.y());
        maxY = static_cast<double>(modelCache_.contentMaxPoint.y());
    }
    const double spanX = std::max(1.0, maxX - minX);
    const double spanY = std::max(1.0, maxY - minY);
    const double margin = std::max({0.15 * spanX, 0.15 * spanY, 0.5});
    minX -= margin;
    maxX += margin;
    minY -= margin;
    maxY += margin;

    return {
        QVector3D(static_cast<float>(minX), static_cast<float>(minY), static_cast<float>(z)),
        QVector3D(static_cast<float>(maxX), static_cast<float>(minY), static_cast<float>(z)),
        QVector3D(static_cast<float>(maxX), static_cast<float>(maxY), static_cast<float>(z)),
        QVector3D(static_cast<float>(minX), static_cast<float>(maxY), static_cast<float>(z))
    };
}

int SceneViewportWidget::cachedOwnerIdForSubnode(int subnodeId) const {
    if (subnodeId <= 0) {
        return 0;
    }
    ensureModelCache();
    const auto it = modelCache_.subnodeOwners.find(subnodeId);
    return it == modelCache_.subnodeOwners.end() ? 0 : it->second;
}

void SceneViewportWidget::setGuiModel(const gt::model::GuiModel* guiModel) {
    // Even an in-place edit can move/delete measured nodes. Never retain stale dimensions.
    if (pickMode_ == PickMode::Measurement) endPickMode();
    invalidateRuntimeTopologyCache(guiModel_);
    if (guiModel_ != guiModel) {
        aiAnnotations_.clear();
        // 聚光灯目标 id 属于旧模型，换模型即退出，与其他 AI 视觉共享退出路径。
        if (aiSpotlightActive_) {
            aiSpotlightActive_ = false;
            if (!displayOptions_.showOnlySelection) {
                clearSelectionOnlyFilter();
            }
        }
    }
    guiModel_ = guiModel;
    invalidateRuntimeTopologyCache(guiModel_);
    invalidateModelCache();
    rebuildSelectionFilterCache();
    refreshRetainedMeshPicking();
    update();
}

void SceneViewportWidget::setAnimationPlaybackActive(bool active) {
    if (animationPlaybackActive_ == active) {
        return;
    }
    animationPlaybackActive_ = active;
    update();
}

void SceneViewportWidget::setProjectionAnchorModel(const gt::model::GuiModel* guiModel) {
    if (projectionAnchorModel_ == guiModel) {
        return;
    }
    projectionAnchorModel_ = guiModel;
    invalidateModelCache();
    update();
}

void SceneViewportWidget::setReferenceModel(const gt::model::GuiModel* guiModel) {
    referenceModel_ = guiModel;
    update();
}

void SceneViewportWidget::setSelectedSubnodeIds(const QVector<int>& selectedSubnodeIds) {
    if (selectedSubnodeIds_ == selectedSubnodeIds) {
        return;
    }
    selectedSubnodeIds_ = selectedSubnodeIds;
    rebuildSelectionFilterCache();
    update();
}

void SceneViewportWidget::setDisplaySelection(const QVector<int>& selectedOwnerIds,
                                              const QVector<int>& selectedElementIds,
                                              const QVector<int>& selectedSubnodeIds,
                                              const QVector<int>& selectedConstraintIds,
                                              const QVector<int>& selectedSuperElementIds,
                                              const QVector<int>& selectedBeamElementIds,
                                              const QVector<int>& selectedPointLoadIds,
                                              const QVector<int>& selectedLineLoadIds,
                                              const QVector<int>& selectedSurfaceLoadIds,
                                              const QVector<int>& selectedInflationLoadIds) {
    auto lineSectionSelectionSet = [this](const QVector<int>& elementIds) {
        QSet<int> ids;
        ids.reserve(elementIds.size());
        if (guiModel_ == nullptr) {
            return ids;
        }
        for (int elementId : elementIds) {
            const gt::model::Element* element = guiModel_->findElement(elementId);
            if (element != nullptr && gt::model::isLineElement(*element)) {
                ids.insert(elementId);
            }
        }
        return ids;
    };
    const bool sectionSelectionChanged =
        selectedBeamElementIds_ != selectedBeamElementIds
        || lineSectionSelectionSet(selectedElementIds_) != lineSectionSelectionSet(selectedElementIds);

    if (selectedOwnerIds_ == selectedOwnerIds
        && selectedElementIds_ == selectedElementIds
        && selectedDisplaySubnodeIds_ == selectedSubnodeIds
        && selectedConstraintIds_ == selectedConstraintIds
        && selectedSuperElementIds_ == selectedSuperElementIds
        && selectedBeamElementIds_ == selectedBeamElementIds
        && selectedPointLoadIds_ == selectedPointLoadIds
        && selectedLineLoadIds_ == selectedLineLoadIds
        && selectedSurfaceLoadIds_ == selectedSurfaceLoadIds
        && selectedInflationLoadIds_ == selectedInflationLoadIds) {
        return;
    }
    selectedOwnerIds_ = selectedOwnerIds;
    selectedElementIds_ = selectedElementIds;
    selectedDisplaySubnodeIds_ = selectedSubnodeIds;
    selectedConstraintIds_ = selectedConstraintIds;
    selectedSuperElementIds_ = selectedSuperElementIds;
    selectedBeamElementIds_ = selectedBeamElementIds;
    selectedPointLoadIds_ = selectedPointLoadIds;
    selectedLineLoadIds_ = selectedLineLoadIds;
    selectedSurfaceLoadIds_ = selectedSurfaceLoadIds;
    selectedInflationLoadIds_ = selectedInflationLoadIds;
    selectedOwnerIdSet_ = QSet<int>(selectedOwnerIds_.begin(), selectedOwnerIds_.end());
    selectedElementIdSet_ = QSet<int>(selectedElementIds_.begin(), selectedElementIds_.end());
    selectedDisplaySubnodeIdSet_ = QSet<int>(selectedDisplaySubnodeIds_.begin(), selectedDisplaySubnodeIds_.end());
    selectedConstraintIdSet_ = QSet<int>(selectedConstraintIds_.begin(), selectedConstraintIds_.end());
    selectedSuperElementIdSet_ = QSet<int>(selectedSuperElementIds_.begin(), selectedSuperElementIds_.end());
    selectedBeamElementIdSet_ = QSet<int>(selectedBeamElementIds_.begin(), selectedBeamElementIds_.end());
    selectedPointLoadIdSet_ = QSet<int>(selectedPointLoadIds_.begin(), selectedPointLoadIds_.end());
    selectedLineLoadIdSet_ = QSet<int>(selectedLineLoadIds_.begin(), selectedLineLoadIds_.end());
    selectedSurfaceLoadIdSet_ = QSet<int>(selectedSurfaceLoadIds_.begin(), selectedSurfaceLoadIds_.end());
    selectedInflationLoadIdSet_ = QSet<int>(selectedInflationLoadIds_.begin(), selectedInflationLoadIds_.end());
    rebuildSelectionFilterCache();
    if (sectionSelectionChanged) {
        invalidateSectionGpuCache();
    }
    invalidateBeamLineCache();
    update();
}

QVector<int> SceneViewportWidget::selectedSubnodeIds() const {
    return selectedSubnodeIds_;
}

void SceneViewportWidget::clearSelection() {
    clearSelectionInternal(true);
}

void SceneViewportWidget::setInteractionMode(InteractionMode mode) {
    if (pickMode_ == PickMode::Measurement) endPickMode();
    if (interactionMode_ == mode) {
        return;
    }
    interactionMode_ = mode;
    updateCursorForMode();
}

SceneViewportWidget::InteractionMode SceneViewportWidget::interactionMode() const noexcept {
    return interactionMode_;
}

void SceneViewportWidget::fitView() {
    if (geometryLayerActive() && layerFrameFrozen_) {
        // 几何工作区：按结构模型与几何对象的合包围盒重定冻结基准，再铺满视图（不受缩放倍数上限限制）。
        QVector3D minPoint;
        QVector3D maxPoint;
        const QRectF safeRect = currentSafeRect();
        if (!combinedSceneBounds(&minPoint, &maxPoint) || safeRect.width() <= 1.0 || safeRect.height() <= 1.0) {
            placementFrameCenter_ = QVector3D(0.0f, 0.0f, 0.0f);
            placementFrameExtent_ = 10.0f;
            zoomScale_ = 1.0f;
            panOffset_ = QPointF(0.0, 0.0);
            update();
            return;
        }
        const QVector3D span = maxPoint - minPoint;
        placementFrameCenter_ = 0.5f * (minPoint + maxPoint);
        placementFrameExtent_ = std::max({std::abs(span.x()), std::abs(span.y()), std::abs(span.z()), 1.0e-3f});
        const ProjectionFrame frame = computeProjectionFrame(safeRect);
        float minX = 0.0f;
        float maxX = 0.0f;
        float minZ = 0.0f;
        float maxZ = 0.0f;
        for (int corner = 0; corner < 8; ++corner) {
            const QVector3D point((corner & 1) ? maxPoint.x() : minPoint.x(),
                                  (corner & 2) ? maxPoint.y() : minPoint.y(),
                                  (corner & 4) ? maxPoint.z() : minPoint.z());
            const QVector3D rotated = applyViewRotation(point, frame.center);
            if (corner == 0) {
                minX = maxX = rotated.x();
                minZ = maxZ = rotated.z();
            } else {
                minX = std::min(minX, rotated.x());
                maxX = std::max(maxX, rotated.x());
                minZ = std::min(minZ, rotated.z());
                maxZ = std::max(maxZ, rotated.z());
            }
        }
        const double projectedWidth = std::max(1.0e-6, static_cast<double>(maxX - minX) * frame.scale);
        const double projectedHeight = std::max(1.0e-6, static_cast<double>(maxZ - minZ) * frame.scale);
        constexpr double kLayerFitFillRatio = 0.86;
        zoomScale_ = static_cast<float>(std::clamp(std::min(kLayerFitFillRatio * safeRect.width() / projectedWidth,
                                                            kLayerFitFillRatio * safeRect.height() / projectedHeight),
                                                   1.0e-3, 1.0e3));
        const QPointF projectedCenterWithoutPan(
            safeRect.center().x() + static_cast<double>(0.5f * (minX + maxX) * frame.scale * zoomScale_),
            safeRect.center().y() - static_cast<double>(0.5f * (minZ + maxZ) * frame.scale * zoomScale_));
        panOffset_ = safeRect.center() - projectedCenterWithoutPan;
        update();
        return;
    }
    const QRectF safeRect = currentSafeRect();
    const ProjectionFrame frame = computeProjectionFrame(safeRect);
    if (!frame.hasGeometry || safeRect.width() <= 1.0 || safeRect.height() <= 1.0) {
        zoomScale_ = 1.0f;
        panOffset_ = QPointF(0.0, 0.0);
        update();
        return;
    }

    bool hasProjectedPoint = false;
    float minX = 0.0f;
    float maxX = 0.0f;
    float minZ = 0.0f;
    float maxZ = 0.0f;
    auto accumulateRotatedPoint = [&](const QVector3D& rotatedPoint) {
        if (!hasProjectedPoint) {
            minX = maxX = rotatedPoint.x();
            minZ = maxZ = rotatedPoint.z();
            hasProjectedPoint = true;
            return;
        }
        minX = std::min(minX, rotatedPoint.x());
        maxX = std::max(maxX, rotatedPoint.x());
        minZ = std::min(minZ, rotatedPoint.z());
        maxZ = std::max(maxZ, rotatedPoint.z());
    };

    for (const auto& node : guiModel_->generalizedNodes()) {
        const RuntimeNodeTopology& topology = runtimeNodeTopology(node, guiModel_, displayOptions_.showSolidEdges);
        for (const QVector3D& vertex : topology.vertices) {
            accumulateRotatedPoint(applyViewRotation(vertex, frame.center));
        }
    }

    if (!hasProjectedPoint) {
        zoomScale_ = 1.0f;
        panOffset_ = QPointF(0.0, 0.0);
        update();
        return;
    }

    const double projectedWidth = std::max(1.0e-6, static_cast<double>(maxX - minX) * frame.scale);
    const double projectedHeight = std::max(1.0e-6, static_cast<double>(maxZ - minZ) * frame.scale);
    constexpr double kFitFillRatio = 0.96;
    const double zoomX = kFitFillRatio * safeRect.width() / projectedWidth;
    const double zoomY = kFitFillRatio * safeRect.height() / projectedHeight;
    zoomScale_ = std::clamp(static_cast<float>(std::min(zoomX, zoomY)), 0.15f, 50.0f);

    const QPointF projectedCenterWithoutPan(
        safeRect.center().x() + static_cast<double>(0.5f * (minX + maxX) * frame.scale * zoomScale_),
        safeRect.center().y() - static_cast<double>(0.5f * (minZ + maxZ) * frame.scale * zoomScale_));
    panOffset_ = safeRect.center() - projectedCenterWithoutPan;
    update();
}

void SceneViewportWidget::focusOnModelPoints(const QVector<QVector3D>& points,
                                             double fillRatio,
                                             int animationMs,
                                             bool hasViewAngles,
                                             float targetYawDeg,
                                             float targetPitchDeg) {
    if (points.isEmpty()) {
        return;
    }
    const QRectF safeRect = currentSafeRect();
    const ProjectionFrame frame = computeProjectionFrame(safeRect);
    if (!frame.hasGeometry || safeRect.width() <= 1.0 || safeRect.height() <= 1.0) {
        fitView();
        return;
    }

    const float yawDeg = hasViewAngles ? targetYawDeg : yawDeg_;
    const float pitchDeg = hasViewAngles ? targetPitchDeg : pitchDeg_;
    bool hasProjectedPoint = false;
    float minX = 0.0f;
    float maxX = 0.0f;
    float minZ = 0.0f;
    float maxZ = 0.0f;
    for (const QVector3D& point : points) {
        const QVector3D rotated = applyViewRotationWithAngles(point, frame.center, yawDeg, pitchDeg);
        if (!hasProjectedPoint) {
            minX = maxX = rotated.x();
            minZ = maxZ = rotated.z();
            hasProjectedPoint = true;
            continue;
        }
        minX = std::min(minX, rotated.x());
        maxX = std::max(maxX, rotated.x());
        minZ = std::min(minZ, rotated.z());
        maxZ = std::max(maxZ, rotated.z());
    }
    if (!hasProjectedPoint) {
        return;
    }

    const double safeFillRatio = std::clamp(fillRatio, 0.05, 0.95);
    const double projectedWidth = std::max(1.0e-6, static_cast<double>(maxX - minX) * frame.scale);
    const double projectedHeight = std::max(1.0e-6, static_cast<double>(maxZ - minZ) * frame.scale);
    const double zoomX = safeFillRatio * safeRect.width() / projectedWidth;
    const double zoomY = safeFillRatio * safeRect.height() / projectedHeight;
    const float targetZoom = std::clamp(static_cast<float>(std::min(zoomX, zoomY)), 0.15f, 50.0f);
    const QPointF projectedCenterWithoutPan(
        safeRect.center().x() + static_cast<double>(0.5f * (minX + maxX) * frame.scale * targetZoom),
        safeRect.center().y() - static_cast<double>(0.5f * (minZ + maxZ) * frame.scale * targetZoom));
    const QPointF targetPan = safeRect.center() - projectedCenterWithoutPan;

    if (animationMs > 0) {
        startCameraAnimation(yawDeg, pitchDeg, targetZoom, targetPan, animationMs);
    } else {
        if (cameraAnimation_ != nullptr) {
            cameraAnimation_->stop();
        }
        yawDeg_ = yawDeg;
        pitchDeg_ = pitchDeg;
        zoomScale_ = targetZoom;
        panOffset_ = targetPan;
        update();
    }
}

void SceneViewportWidget::startCameraAnimation(float targetYawDeg,
                                               float targetPitchDeg,
                                               float targetZoomScale,
                                               const QPointF& targetPanOffset,
                                               int durationMs) {
    if (cameraAnimation_ == nullptr) {
        cameraAnimation_ = new QVariantAnimation(this);
        cameraAnimation_->setEasingCurve(QEasingCurve::InOutCubic);
    }
    cameraAnimation_->stop();

    const float startYaw = yawDeg_;
    const float startPitch = pitchDeg_;
    const float startZoom = zoomScale_;
    const QPointF startPan = panOffset_;
    // 偏航角走最短路径，避免相机绕远路旋转一整圈。
    float yawDelta = std::fmod(targetYawDeg - startYaw, 360.0f);
    if (yawDelta > 180.0f) {
        yawDelta -= 360.0f;
    } else if (yawDelta < -180.0f) {
        yawDelta += 360.0f;
    }
    const float pitchDelta = targetPitchDeg - startPitch;

    cameraAnimation_->disconnect();
    cameraAnimation_->setDuration(std::clamp(durationMs, 50, 2000));
    cameraAnimation_->setStartValue(0.0);
    cameraAnimation_->setEndValue(1.0);
    connect(cameraAnimation_, &QVariantAnimation::valueChanged, this,
            [this, startYaw, startPitch, startZoom, startPan, yawDelta, pitchDelta,
             targetZoomScale, targetPanOffset](const QVariant& value) {
                const double t = value.toDouble();
                yawDeg_ = startYaw + yawDelta * static_cast<float>(t);
                pitchDeg_ = startPitch + pitchDelta * static_cast<float>(t);
                zoomScale_ = startZoom + (targetZoomScale - startZoom) * static_cast<float>(t);
                panOffset_ = startPan + (targetPanOffset - startPan) * t;
                update();
            });
    cameraAnimation_->start();
}

void SceneViewportWidget::setViewPreset(ViewPreset preset) {
    switch (preset) {
    case ViewPreset::Isometric:
        yawDeg_ = 34.0f;
        pitchDeg_ = 24.0f;
        break;
    case ViewPreset::Top:
        yawDeg_ = 0.0f;
        pitchDeg_ = 89.0f;
        break;
    case ViewPreset::Front:
        yawDeg_ = 0.0f;
        pitchDeg_ = 0.0f;
        break;
    case ViewPreset::Right:
        yawDeg_ = 90.0f;
        pitchDeg_ = 0.0f;
        break;
    }
    fitView();
}

SceneViewportWidget::CameraState SceneViewportWidget::cameraState() const {
    return CameraState{yawDeg_, pitchDeg_, zoomScale_, panOffset_};
}

void SceneViewportWidget::setCameraState(const CameraState& state) {
    if (state == cameraState()) {
        return;
    }
    yawDeg_ = state.yawDeg;
    pitchDeg_ = std::clamp(state.pitchDeg, -89.0f, 89.0f);
    zoomScale_ = state.zoomScale;
    panOffset_ = state.panOffset;
    update();
}

void SceneViewportWidget::setViewAngles(float yawDeg, float pitchDeg) {
    yawDeg_ = yawDeg;
    pitchDeg_ = std::clamp(pitchDeg, -89.0f, 89.0f);
    fitView();
}

void SceneViewportWidget::setDisplayOptions(const DisplayOptions& options) {
    const bool wasSelectionOnly = displayOptions_.showOnlySelection;
    const bool modelCacheNeedsRefresh = displayOptions_.showSolidEdges != options.showSolidEdges;
    const bool meshPickingChanged = modelCacheNeedsRefresh || displayOptions_.showEntities != options.showEntities
        || wasSelectionOnly != options.showOnlySelection;
    displayOptions_ = options;
    if (displayOptions_.showOnlySelection && !wasSelectionOnly) {
        captureSelectionOnlyFilter();
    } else if (!displayOptions_.showOnlySelection && wasSelectionOnly) {
        clearSelectionOnlyFilter();
    }
    if (modelCacheNeedsRefresh) {
        invalidateModelCache();
    } else {
        invalidateSectionGpuCache();
        invalidateBeamLineCache();
    }
    if (meshPickingChanged) refreshRetainedMeshPicking();
    update();
}

SceneViewportWidget::DisplayOptions SceneViewportWidget::displayOptions() const noexcept {
    return displayOptions_;
}

void SceneViewportWidget::setNodePickIsolationEnabled(bool enabled) {
    if (nodePickIsolationEnabled_ == enabled) {
        return;
    }
    nodePickIsolationEnabled_ = enabled;
    update();
}

QVector<int> SceneViewportWidget::scalarRangeElementIds() const {
    const QSet<int>& ids =
        displayOptions_.showOnlySelection && selectionOnlyFilterCaptured_
            ? selectionOnlyElementIdSet_
            : selectedElementIdSet_;
    QVector<int> result;
    result.reserve(ids.size());
    for (int id : ids) {
        result.push_back(id);
    }
    return result;
}

QVector<int> SceneViewportWidget::scalarRangeBeamElementIds() const {
    const QSet<int>& ids =
        displayOptions_.showOnlySelection && selectionOnlyFilterCaptured_
            ? selectionOnlyBeamElementIdSet_
            : selectedBeamElementIdSet_;
    QVector<int> result;
    result.reserve(ids.size());
    for (int id : ids) {
        result.push_back(id);
    }
    return result;
}

void SceneViewportWidget::beginOwnerPick(const QString& prompt) {
    if (pickMode_ == PickMode::Measurement || pickMode_ == PickMode::Placement) endPickMode();
    pickMode_ = PickMode::Owner;
    operationHint_ = prompt;
    invalidateBeamLineCache();
    updateCursorForMode();
    update();
}

void SceneViewportWidget::beginSubnodePick(const QString& prompt) {
    if (pickMode_ == PickMode::Measurement || pickMode_ == PickMode::Placement) endPickMode();
    pickMode_ = PickMode::Subnode;
    operationHint_ = prompt;
    subnodePickPrompt_.clear();
    subnodePickAnchorId_ = 0;
    subnodePickOwnerFallback_ = false;
    const QPoint cursorPos = mapFromGlobal(QCursor::pos());
    pickCursorInside_ = rect().contains(cursorPos);
    pickCursorPos_ = QPointF(cursorPos);
    invalidateBeamLineCache();
    updateCursorForMode();
    update();
}

void SceneViewportWidget::setSubnodePickGuide(const QString& prompt, int anchorSubnodeId) {
    if (subnodePickPrompt_ == prompt && subnodePickAnchorId_ == anchorSubnodeId) {
        return;
    }
    subnodePickPrompt_ = prompt;
    subnodePickAnchorId_ = anchorSubnodeId;
    update();
}

void SceneViewportWidget::setSubnodePickOwnerFallback(bool enabled) {
    subnodePickOwnerFallback_ = enabled;
}

void SceneViewportWidget::beginElementPick(const QString& prompt) {
    if (pickMode_ == PickMode::Measurement || pickMode_ == PickMode::Placement) endPickMode();
    pickMode_ = PickMode::Element;
    operationHint_ = prompt;
    invalidateBeamLineCache();
    updateCursorForMode();
    update();
}

void SceneViewportWidget::beginConstraintPick(const QString& prompt) {
    if (pickMode_ == PickMode::Measurement || pickMode_ == PickMode::Placement) endPickMode();
    pickMode_ = PickMode::Constraint;
    operationHint_ = prompt;
    invalidateBeamLineCache();
    updateCursorForMode();
    update();
}

void SceneViewportWidget::beginBoundaryPick(const QString& prompt) {
    if (pickMode_ == PickMode::Measurement || pickMode_ == PickMode::Placement) endPickMode();
    pickMode_ = PickMode::Boundary;
    operationHint_ = prompt;
    invalidateBeamLineCache();
    updateCursorForMode();
    update();
}

bool SceneViewportWidget::beginMeasurement() {
    if (pickMode_ != PickMode::None || guiModel_ == nullptr) return false;
    clearMeasurement();
    pickMode_ = PickMode::Measurement;
    operationHint_ = QCoreApplication::translate("CGCS", "尺寸测量（m）：点击线/梁单元，或依次点击两个节点；Esc 退出。");
    mousePressed_ = false;
    dragSelecting_ = false;
    invalidateBeamLineCache();
    updateCursorForMode();
    update();
    emit measurementActiveChanged(true);
    return true;
}

void SceneViewportWidget::beginPlacement(const PlacementSettings& settings, const QString& prompt) {
    if (pickMode_ != PickMode::Placement) {
        if (pickMode_ != PickMode::None) {
            endPickMode();
        }
        // 冻结当前投影基准：放置新对象会改变模型包围盒，若仍按包围盒实时定中心/比例，
        // 每点一次视图就会跳动。空模型时给一个以原点为中心、10 m 范围的默认基准。
        const ProjectionFrame natural = computeProjectionFrame(currentSafeRect());
        if (natural.hasGeometry) {
            placementFrameCenter_ = natural.center;
            placementFrameExtent_ = natural.extent;
        } else {
            placementFrameCenter_ = QVector3D(0.0f, 0.0f, 0.0f);
            placementFrameExtent_ = 10.0f;
            zoomScale_ = 1.0f;
            panOffset_ = QPointF(0.0, 0.0);
        }
        placementFrameFrozen_ = true;
        pickMode_ = PickMode::Placement;
        mousePressed_ = false;
        dragSelecting_ = false;
        placementHover_ = PlacementHoverState{};
        placementInputText_.clear();
        placementInputError_.clear();
        invalidateBeamLineCache();
    }
    placementSettings_ = settings;
    if (!settings.typedInput) {
        setPlacementInputText(QString());
    }
    operationHint_ = prompt;
    updateCursorForMode();
    const QPoint cursorPos = mapFromGlobal(QCursor::pos());
    if (rect().contains(cursorPos)) {
        updatePlacementHover(QPointF(cursorPos), QGuiApplication::keyboardModifiers(), true);
    }
    update();
}

void SceneViewportWidget::setPlacementSettings(const PlacementSettings& settings) {
    placementSettings_ = settings;
    if (!settings.typedInput) {
        setPlacementInputText(QString());
    }
    if (pickMode_ == PickMode::Placement && placementHover_.valid) {
        updatePlacementHover(placementHover_.screenPoint, QGuiApplication::keyboardModifiers(), true);
    }
    update();
}

void SceneViewportWidget::setPlacementPreview(const PlacementPreview& preview) {
    placementPreview_ = preview;
    update();
}

void SceneViewportWidget::releasePlacementFrame() {
    if (!placementFrameFrozen_) {
        return;
    }
    const QRectF safeRect = currentSafeRect();
    const ProjectionFrame frozen = computeProjectionFrame(safeRect);
    placementFrameFrozen_ = false;
    const ProjectionFrame natural = computeProjectionFrame(safeRect);
    if (!natural.hasGeometry || !frozen.hasGeometry || natural.scale <= 0.0f || safeRect.isEmpty()) {
        zoomScale_ = 1.0f;
        panOffset_ = QPointF(0.0, 0.0);
        return;
    }
    // 换算 zoom/pan，使常规基准下屏幕映射与冻结基准完全一致（视图不动）：
    // 屏幕 = 中心 + pan + R(p - c)·(scale·zoom)，保持 scale·zoom 不变并补偿中心差。
    const float pixelsPerUnit = frozen.scale * zoomScale_;
    const QVector3D centerShift = applyViewRotation(natural.center, frozen.center);
    const float targetZoom = pixelsPerUnit / natural.scale;
    const QPointF targetPan = panOffset_
                              + QPointF(static_cast<double>(centerShift.x() * pixelsPerUnit),
                                        -static_cast<double>(centerShift.z() * pixelsPerUnit));
    // 交互缩放对越界值只防继续越界（clampInteractiveZoom），这里只拦明显失真的比例。
    if (!std::isfinite(targetZoom) || targetZoom < 1.0e-3f || targetZoom > 1.0e3f) {
        fitView();
        return;
    }
    zoomScale_ = targetZoom;
    panOffset_ = targetPan;
}

void SceneViewportWidget::clearMeasurement() {
    measurementStartSubnodeId_ = 0;
    measurementAnnotations_.clear();
    measurementMarkers_.clear();
    measurementSegments_.clear();
}

void SceneViewportWidget::measureSubnode(int subnodeId) {
    if (pickMode_ != PickMode::Measurement || guiModel_ == nullptr) return;
    const auto* node = guiModel_->findSubnode(subnodeId);
    if (node == nullptr) return;
    if (measurementStartSubnodeId_ == subnodeId) {
        operationHint_ = QCoreApplication::translate("CGCS", "已选择节点 %1，请选择另一个节点；Esc 退出。").arg(subnodeId);
    } else if (measurementStartSubnodeId_ > 0) {
        showMeasuredPath({measurementStartSubnodeId_, subnodeId},
                         QCoreApplication::translate("CGCS", "节点 %1 → %2 · 距离").arg(measurementStartSubnodeId_).arg(subnodeId));
    } else {
        clearMeasurement();
        measurementStartSubnodeId_ = subnodeId;
        measurementMarkers_.append({subnodeId, {}, kMeasurementColor});
        operationHint_ = QCoreApplication::translate("CGCS", "起点：节点 %1。请点击第二个节点，或点击线/梁单元测长；Esc 退出。").arg(subnodeId);
    }
    update();
}

void SceneViewportWidget::measureElement(int elementId, bool beam) {
    if (pickMode_ != PickMode::Measurement || guiModel_ == nullptr) return;
    if (beam) {
        const auto* element = guiModel_->findBeamElement(elementId);
        if (element == nullptr || !element->enabled) return;
        showMeasuredPath({element->startSubnodeId, element->endSubnodeId},
                         QCoreApplication::translate("CGCS", "梁单元 %1 · 长度").arg(elementId));
    } else {
        const auto* element = guiModel_->findElement(elementId);
        if (element == nullptr) return;
        if (gt::model::isMembraneElement(*element)) {
            operationHint_ = QCoreApplication::translate("CGCS", "膜单元请选两个节点测量边长或距离；Esc 退出。");
            update();
            return;
        }
        showMeasuredPath(QVector<int>(element->subnodeIds.begin(), element->subnodeIds.end()),
                         QCoreApplication::translate("CGCS", "单元 %1 · %2").arg(elementId).arg(
                             element->subnodeIds.size() > 2 ? QCoreApplication::translate("CGCS", "各段总长") : QCoreApplication::translate("CGCS", "长度")));
    }
}

void SceneViewportWidget::showMeasuredPath(const QVector<int>& ids, const QString& title) {
    clearMeasurement();
    if (guiModel_ == nullptr || ids.size() < 2) return;
    double length = 0.0;
    QVector<QVector3D> points;
    const gt::model::Subnode* previous = nullptr;
    for (int id : ids) {
        const auto* node = guiModel_->findSubnode(id);
        if (node == nullptr || !node->preciseLocalCoord.allFinite()) {
            operationHint_ = QCoreApplication::translate("CGCS", "测量失败：节点不存在或坐标无效，请重新选择。");
            update();
            return;
        }
        if (previous != nullptr) length += (node->preciseLocalCoord - previous->preciseLocalCoord).norm();
        points.append(node->localCoord);
        previous = node;
    }
    if (!std::isfinite(length)) {
        operationHint_ = QCoreApplication::translate("CGCS", "测量失败：长度超出有效数值范围。");
        update();
        return;
    }
    for (int i = 1; i < ids.size(); ++i)
        measurementSegments_.append({ids[i-1], ids[i], kMeasurementColor, Qt::DashLine});
    measurementMarkers_.append({ids.front(), {}, kMeasurementColor});
    measurementMarkers_.append({ids.back(), {}, kMeasurementColor});
    AiAnnotation dimension;
    dimension.text = title + QStringLiteral("\n%1 m").arg(QString::number(length, 'g', 10));
    dimension.color = kMeasurementColor;
    dimension.modelPoint = points.front();
    dimension.isDimension = ids.size() == 2;
    dimension.dimensionEndPoint = points.back();
    if (!dimension.isDimension) dimension.modelPoint = points[points.size()/2];
    measurementAnnotations_.append(dimension);
    operationHint_ = QCoreApplication::translate("CGCS", "测量当前显示几何（m）。可继续点击单元或选择两个节点；Esc 退出。");
    update();
}

void SceneViewportWidget::endPickMode() {
    const bool hadActivePick = pickMode_ != PickMode::None;
    const bool wasMeasuring = pickMode_ == PickMode::Measurement;
    if (wasMeasuring) clearMeasurement();
    if (pickMode_ == PickMode::Placement) {
        placementHover_ = PlacementHoverState{};
        placementPreview_ = PlacementPreview{};
        setPlacementInputText(QString());
        placementSnapCandidates_.clear();
        placementSnapCacheValid_ = false;
        releasePlacementFrame();
    }
    pickMode_ = PickMode::None;
    operationHint_.clear();
    subnodePickPrompt_.clear();
    subnodePickAnchorId_ = 0;
    subnodePickOwnerFallback_ = false;
    invalidateBeamLineCache();
    updateCursorForMode();
    update();
    if (wasMeasuring) emit measurementActiveChanged(false);
    if (hadActivePick) {
        emit pickModeEnded();
    }
}

SceneViewportWidget::PickMode SceneViewportWidget::pickMode() const noexcept {
    return pickMode_;
}

QString SceneViewportWidget::placementInputText() const {
    return placementInputText_;
}

void SceneViewportWidget::setPlacementInputText(const QString& text) {
    placementInputError_.clear();
    if (placementInputText_ == text) {
        update();
        return;
    }
    placementInputText_ = text;
    update();
    emit placementInputChanged(placementInputText_);
}

bool SceneViewportWidget::resolvePlacementInput(QVector3D* point, QString* error) const {
    gt::modelling::TypedPointContext context;
    context.planeAxis = placementPlaneAxis();
    context.planeOffset = placementSettings_.planeOffsets[static_cast<std::size_t>(std::clamp(context.planeAxis, 0, 2))];
    context.hasBasePoint = placementSettings_.hasBasePoint;
    context.basePoint = placementSettings_.basePoint;
    context.hasCursorPoint = placementHover_.valid;
    context.cursorPoint = placementHover_.point;
    return gt::modelling::parseTypedPoint(placementInputText_, context, point, error);
}

bool SceneViewportWidget::handlePlacementKey(QKeyEvent* event) {
    if (event == nullptr || pickMode_ != PickMode::Placement || !placementSettings_.typedInput) {
        return false;
    }
    // Ctrl/Alt 组合留给快捷键（按住 Ctrl 还表示暂时关闭捕捉）；Shift 用于输入 @ # < +。
    if ((event->modifiers() & (Qt::ControlModifier | Qt::AltModifier | Qt::MetaModifier)) != 0) {
        return false;
    }
    const bool hasText = !placementInputText_.isEmpty();
    switch (event->key()) {
    case Qt::Key_Escape:
        if (!hasText) {
            return false;
        }
        setPlacementInputText(QString());
        return true;
    case Qt::Key_Backspace:
        if (!hasText) {
            return false;
        }
        setPlacementInputText(placementInputText_.left(placementInputText_.size() - 1));
        return true;
    case Qt::Key_Return:
    case Qt::Key_Enter: {
        if (!hasText) {
            return false;
        }
        QVector3D point;
        QString error;
        if (!resolvePlacementInput(&point, &error)) {
            placementInputError_ = error;
            update();
            return true;
        }
        const int axis = placementPlaneAxis();
        setPlacementInputText(QString());
        // 与单击同一路径：使用方无需区分点是点选还是键入的。
        emit placementClicked(point, static_cast<int>(gt::modelling::SnapKind::None), axis);
        return true;
    }
    default:
        break;
    }
    const QString text = event->text();
    if (text.isEmpty()) {
        return false;
    }
    for (const QChar character : text) {
        if (!gt::modelling::isTypedPointCharacter(character)) {
            return false;
        }
    }
    // 只有数字、正负号、小数点与 @ # 能开始一次输入；空输入时的空格、逗号等不拦截。
    if (!hasText) {
        const QChar first = text.front();
        if (!(first >= QLatin1Char('0') && first <= QLatin1Char('9')) && !QStringLiteral("+-.@#").contains(first)) {
            return false;
        }
    }
    setPlacementInputText(placementInputText_ + text);
    return true;
}

void SceneViewportWidget::keyPressEvent(QKeyEvent* event) {
    if (handlePlacementKey(event)) {
        event->accept();
        return;
    }
    if (event != nullptr && galleryGridActive() && pickMode_ == PickMode::None) {
        const GalleryLayout layout = galleryLayout();
        const double row = layout.cellHeight + layout.gap;
        const double page = std::max(row, std::floor(std::max(1, height()) / row) * row);
        const double before = galleryScroll_;
        switch (event->key()) {
        case Qt::Key_PageDown: galleryScroll_ += page; break;
        case Qt::Key_PageUp: galleryScroll_ -= page; break;
        case Qt::Key_Down: galleryScroll_ += row; break;
        case Qt::Key_Up: galleryScroll_ -= row; break;
        case Qt::Key_Home: galleryScroll_ = 0.0; break;
        case Qt::Key_End: galleryScroll_ = layout.contentHeight; break;
        default: QOpenGLWidget::keyPressEvent(event); return;
        }
        clampGalleryScroll();
        if (galleryScroll_ != before) {
            update();
        }
        event->accept();
        return;
    }
    QOpenGLWidget::keyPressEvent(event);
}

void SceneViewportWidget::setElementPickFilter(const QVector<int>& elementIds) {
    elementPickFilterActive_ = true;
    elementPickFilterIdSet_ = QSet<int>(elementIds.begin(), elementIds.end());
    invalidateSectionGpuCache();
    invalidateBeamLineCache();
    update();
}

void SceneViewportWidget::clearElementPickFilter() {
    if (!elementPickFilterActive_ && elementPickFilterIdSet_.isEmpty()) {
        return;
    }
    elementPickFilterActive_ = false;
    elementPickFilterIdSet_.clear();
    invalidateSectionGpuCache();
    invalidateBeamLineCache();
    update();
}

void SceneViewportWidget::setHighlightedOwnerIds(const QVector<int>& ownerIds) {
    highlightedOwnerIds_ = ownerIds;
    invalidateSectionGpuCache();
    update();
}

bool SceneViewportWidget::isOwnerFlashing(int ownerId) const {
    return ownerId > 0 && flashingOwnerIds_.contains(ownerId);
}

bool SceneViewportWidget::isBeamElementFlashing(int beamElementId) const {
    return beamElementId > 0 && flashingBeamElementIds_.contains(beamElementId);
}

double SceneViewportWidget::flashPulseFactor() const {
    if (flashPulseTimer_ == nullptr || !flashPulseTimer_->isActive()) {
        return 1.0;
    }
    constexpr double kPulsePeriodMs = 600.0;
    const double phase =
        std::fmod(static_cast<double>(flashPulseClock_.elapsed()), kPulsePeriodMs) / kPulsePeriodMs;
    // 呼吸曲线：0.25~1.0 平滑起伏，不完全熄灭，避免闪烁生硬。
    return 0.25 + 0.375 * (1.0 + std::sin(phase * 2.0 * 3.14159265358979323846));
}

void SceneViewportWidget::ensureFlashPulseTimer() {
    if (flashPulseTimer_ == nullptr) {
        flashPulseTimer_ = new QTimer(this);
        flashPulseTimer_->setInterval(33);
        connect(flashPulseTimer_, &QTimer::timeout, this, [this]() {
            if (flashingOwnerIds_.isEmpty()
                && flashingElementIds_.isEmpty()
                && flashingBeamElementIds_.isEmpty()
                && flashingElementSegmentElementId_ <= 0) {
                flashPulseTimer_->stop();
            }
            update();
        });
    }
    if (!flashPulseTimer_->isActive()) {
        flashPulseClock_.start();
        flashPulseTimer_->start();
    }
}

void SceneViewportWidget::flashHighlightedOwnerIds(const QVector<int>& ownerIds, int durationMs) {
    flashingOwnerIds_.clear();
    for (int ownerId : ownerIds) {
        if (ownerId > 0 && !flashingOwnerIds_.contains(ownerId)) {
            flashingOwnerIds_.push_back(ownerId);
        }
    }
    ++ownerFlashSerial_;
    const int flashSerial = ownerFlashSerial_;
    update();

    if (flashingOwnerIds_.isEmpty()) {
        return;
    }
    ensureFlashPulseTimer();

    QTimer::singleShot(std::max(40, durationMs), this, [this, flashSerial]() {
        if (flashSerial != ownerFlashSerial_) {
            return;
        }
        flashingOwnerIds_.clear();
        update();
    });
}

void SceneViewportWidget::flashHighlightedElementIds(const QVector<int>& elementIds, int durationMs) {
    flashingElementSegmentElementId_ = 0;
    flashingElementSegmentIndex_ = 0;
    flashingElementIds_.clear();
    for (int elementId : elementIds) {
        if (elementId > 0 && !flashingElementIds_.contains(elementId)) {
            flashingElementIds_.push_back(elementId);
        }
    }
    ++elementFlashSerial_;
    const int flashSerial = elementFlashSerial_;
    invalidateSectionGpuCache();
    update();

    if (flashingElementIds_.isEmpty()) {
        return;
    }
    ensureFlashPulseTimer();

    QTimer::singleShot(std::max(40, durationMs), this, [this, flashSerial]() {
        if (flashSerial != elementFlashSerial_) {
            return;
        }
        flashingElementIds_.clear();
        invalidateSectionGpuCache();
        update();
    });
}

void SceneViewportWidget::flashHighlightedBeamElementIds(const QVector<int>& beamElementIds, int durationMs) {
    flashingBeamElementIds_.clear();
    for (int beamElementId : beamElementIds) {
        if (beamElementId > 0 && !flashingBeamElementIds_.contains(beamElementId)) {
            flashingBeamElementIds_.push_back(beamElementId);
        }
    }
    ++beamFlashSerial_;
    const int flashSerial = beamFlashSerial_;
    invalidateSectionGpuCache();
    invalidateBeamLineCache();
    update();

    if (flashingBeamElementIds_.isEmpty()) {
        return;
    }
    ensureFlashPulseTimer();

    QTimer::singleShot(std::max(40, durationMs), this, [this, flashSerial]() {
        if (flashSerial != beamFlashSerial_) {
            return;
        }
        flashingBeamElementIds_.clear();
        invalidateSectionGpuCache();
        invalidateBeamLineCache();
        update();
    });
}

void SceneViewportWidget::flashHighlightedElementSegment(int elementId, int segmentIndex, int durationMs) {
    flashingElementIds_.clear();
    flashingElementSegmentElementId_ = elementId > 0 ? elementId : 0;
    flashingElementSegmentIndex_ = std::max(0, segmentIndex);
    ++elementFlashSerial_;
    const int flashSerial = elementFlashSerial_;
    invalidateSectionGpuCache();
    update();

    if (flashingElementSegmentElementId_ <= 0 || flashingElementSegmentIndex_ <= 0) {
        return;
    }
    ensureFlashPulseTimer();

    QTimer::singleShot(std::max(40, durationMs), this, [this, flashSerial]() {
        if (flashSerial != elementFlashSerial_) {
            return;
        }
        flashingElementSegmentElementId_ = 0;
        flashingElementSegmentIndex_ = 0;
        invalidateSectionGpuCache();
        update();
    });
}

void SceneViewportWidget::setConstraintPreview(const QVector<PreviewMarker>& markers,
                                               const QVector<PreviewSegment>& segments) {
    previewMarkers_ = markers;
    previewSegments_ = segments;
    update();
}

void SceneViewportWidget::setGalleryPanels(const QVector<GalleryPanel>& panels) {
    bool samePanels = panels.size() == galleryPanels_.size();
    for (int i = 0; samePanels && i < panels.size(); ++i) {
        samePanels = panels[i].title == galleryPanels_[i].title && panels[i].badge == galleryPanels_[i].badge;
    }
    if (!samePanels) {
        galleryScroll_ = 0.0;
        galleryFocusIndex_ = -1;
        galleryHoverIndex_ = -1;
    }
    galleryPanels_ = panels;
    update();
}

void SceneViewportWidget::setGalleryFocus(int index) {
    const int focus = index >= 0 && index < galleryPanels_.size() ? index : -1;
    if (focus == galleryFocusIndex_) {
        return;
    }
    cancelMouseInteraction();
    galleryFocusIndex_ = focus;
    galleryHoverIndex_ = -1;
    update();
}

bool SceneViewportWidget::handleGalleryEscape() {
    if (galleryPanels_.isEmpty() || galleryFocusIndex_ < 0 || pickMode_ != PickMode::None) {
        return false;
    }
    setGalleryFocus(-1);
    return true;
}

const QVector<SceneViewportWidget::PreviewSegment>& SceneViewportWidget::activePreviewSegments() const {
    const int index = galleryCellIndex_ >= 0 ? galleryCellIndex_ : galleryFocusIndex_;
    if (index >= 0 && index < galleryPanels_.size()) {
        return galleryPanels_[index].segments;
    }
    return previewSegments_;
}

void SceneViewportWidget::setInflationChamberPreview(const QVector<InflationChamberPreview>& chambers) {
    previewInflationChambers_ = chambers;
    update();
}

void SceneViewportWidget::setPreviewTexts(const QVector<PreviewText>& texts) {
    previewTexts_ = texts;
    update();
}

void SceneViewportWidget::setAiAnnotations(const QVector<AiAnnotation>& annotations) {
    aiAnnotations_ = annotations;
    update();
}

void SceneViewportWidget::addAiAnnotations(const QVector<AiAnnotation>& annotations) {
    for (const AiAnnotation& annotation : annotations) {
        aiAnnotations_.push_back(annotation);
    }
    update();
}

void SceneViewportWidget::clearAiAnnotations() {
    aiAnnotations_.clear();
    update();
}

void SceneViewportWidget::setAiLegend(const QVector<AiLegendEntry>& entries) {
    aiLegend_ = entries;
    update();
}

void SceneViewportWidget::clearAiLegend() {
    aiLegend_.clear();
    update();
}

void SceneViewportWidget::setElementScalarStyle(const ElementScalarStyle& style) {
    elementScalarStyle_ = style;
    refreshScalarColorRange();
}

void SceneViewportWidget::setNodalScalarStyle(const NodalScalarStyle& style) {
    nodalScalarStyle_ = style;
    refreshScalarColorRange();
}

QString SceneViewportWidget::scalarColorRangeKey() const {
    if (nodalScalarStyle_.enabled) {
        return QStringLiteral("nodal:%1:%2").arg(nodalScalarStyle_.signedValues).arg(nodalScalarStyle_.label);
    }
    return elementScalarStyle_.enabled ? QStringLiteral("element:") + elementScalarStyle_.label : QString();
}

void SceneViewportWidget::refreshScalarColorRange() {
    const auto it = scalarColorRanges_.constFind(scalarColorRangeKey());
    customScalarColorRange_.reset();
    if (it != scalarColorRanges_.cend()) {
        customScalarColorRange_ = it.value();
    }
    invalidateSectionGpuCache();
    invalidateWireframeCache();
    invalidateBeamLineCache();
    rigidBodyGpu_->valid = false; // 刚体表面的节点云图颜色
    update();
}

QColor SceneViewportWidget::elementScalarColor(double value) const {
    auto finalize = [this](const QColor& c) {
        return isLightBackgroundStyle(displayStyle_) ? adaptColorForLightBackground(c, 0.43) : c;
    };
    if (customScalarColorRange_) {
        const auto& range = *customScalarColorRange_;
        const double t = (std::clamp(value, range[0], range[1]) - range[0]) / (range[1] - range[0]);
        return finalize(scalarColorMap(2.0 * t - 1.0, 1.0));
    }
    if (elementScalarStyle_.unsignedValues) {
        if (!(elementScalarStyle_.maxAbsValue > 1.0e-12)) {
            return finalize(QColor::fromRgbF(0.76, 0.76, 0.76, 0.98));
        }
        const double u = std::clamp(value / elementScalarStyle_.maxAbsValue, 0.0, 1.0);
        return finalize(scalarColorMap(2.0 * u - 1.0, 1.0));
    }
    return finalize(scalarColorMap(value, elementScalarStyle_.maxAbsValue));
}

QColor SceneViewportWidget::nodalScalarColor(double value) const {
    if (customScalarColorRange_) {
        return elementScalarColor(value);
    }
    const QColor c = nodalScalarStyle_.signedValues
                         ? signedDisplacementColorMap(value, nodalScalarStyle_.maxValue)
                         : displacementColorMap(value, nodalScalarStyle_.maxValue);
    return isLightBackgroundStyle(displayStyle_) ? adaptColorForLightBackground(c, 0.43) : c;
}

std::array<double, 2> SceneViewportWidget::scalarLegendRange() const {
    if (customScalarColorRange_) {
        return *customScalarColorRange_;
    }
    return automaticScalarLegendRange();
}

std::array<double, 2> SceneViewportWidget::automaticScalarLegendRange() const {
    if (nodalScalarStyle_.enabled) {
        return {nodalScalarStyle_.signedValues ? -nodalScalarStyle_.maxValue : 0.0,
                nodalScalarStyle_.maxValue};
    }
    if (elementScalarStyle_.unsignedValues) {
        return {0.0, elementScalarStyle_.maxAbsValue};
    }
    // The automatic palette is symmetric, even for data entirely above/below
    // zero. Both legend ticks and the editor must show that mapping range.
    return {-elementScalarStyle_.maxAbsValue, elementScalarStyle_.maxAbsValue};
}

QRectF SceneViewportWidget::scalarLegendRect(const QRectF& safeRect, double overlayScale) const {
    const double scale = gt::ui::UiScale::instance().scale() * std::max(1.0, overlayScale);
    // 避开绘图区右上角的视角立方体与右侧视角工具条。
    return QRectF(safeRect.right() - 80.0 * scale,
                  safeRect.top() + 44.0 * scale,
                  18.0 * scale,
                  164.0 * scale);
}

bool SceneViewportWidget::hitScalarLegend(const QPointF& position) const {
    if (!nodalScalarStyle_.enabled && !elementScalarStyle_.enabled) {
        return false;
    }
    const double scale = gt::ui::UiScale::instance().scale();
    return scalarLegendRect(currentSafeRect()).adjusted(-104.0 * scale, -16.0 * scale,
                                                        8.0 * scale, 8.0 * scale).contains(position);
}

void SceneViewportWidget::editScalarColorRange() {
    const QString key = scalarColorRangeKey();
    if (key.isEmpty()) {
        return;
    }
    const auto range = scalarLegendRange();
    std::optional<std::array<double, 2>> storedRange;
    if (const auto it = scalarColorRanges_.constFind(key); it != scalarColorRanges_.cend()) {
        storedRange = it.value();
    }

    // 滑块覆盖实际数据范围，便于在数据内部收窄色标找层次；数据退化（常值/未知）时
    // 退回当前色标范围。超出滑块的数值仍可在输入框里直接键入，此时滑块停在端点。
    const double dataMin = nodalScalarStyle_.enabled ? nodalScalarStyle_.displayMinValue
                                                     : elementScalarStyle_.displayMinValue;
    const double dataMax = nodalScalarStyle_.enabled ? nodalScalarStyle_.displayMaxValue
                                                     : elementScalarStyle_.displayMaxValue;
    const bool hasDataRange = std::isfinite(dataMin) && std::isfinite(dataMax) && dataMin <= dataMax
                              && (dataMin != 0.0 || dataMax != 0.0);
    double sliderMin = hasDataRange ? dataMin : range[0];
    double sliderMax = hasDataRange ? dataMax : range[1];
    if (!(sliderMax > sliderMin)) {
        sliderMin = std::min(sliderMin, range[0]);
        sliderMax = std::max(sliderMax, range[1]);
    }
    if (!std::isfinite(sliderMin) || !std::isfinite(sliderMax) || !std::isfinite(sliderMax - sliderMin)
        || !(sliderMax > sliderMin)) {
        const double center = std::isfinite(range[0]) ? range[0] : 0.0;
        const double pad = std::max(1.0, std::abs(center));
        sliderMin = center - pad;
        sliderMax = center + pad;
    }
    constexpr int kSliderSteps = 1000;
    // 中间档位取整到步长的数量级，输入框里显示干净的数值；两端保留精确的数据极值。
    const double sliderStep = (sliderMax - sliderMin) / kSliderSteps;
    const double sliderUnit = std::pow(10.0, std::floor(std::log10(sliderStep)));
    const auto sliderValue = [&](int position) {
        if (position <= 0) {
            return sliderMin;
        }
        if (position >= kSliderSteps) {
            return sliderMax;
        }
        return std::round((sliderMin + sliderStep * position) / sliderUnit) * sliderUnit;
    };
    const auto sliderPosition = [&](double value) {
        const double t = std::clamp((value - sliderMin) / (sliderMax - sliderMin), 0.0, 1.0);
        return static_cast<int>(std::lround(t * kSliderSteps));
    };
    const auto formatValue = [](double value) { return QString::number(value, 'g', 15); };

    QDialog dialog(this);
    dialog.setObjectName(QStringLiteral("scalarColorRangeDialog"));
    dialog.setWindowTitle(QCoreApplication::translate("CGCS", "云图色标范围"));
    auto* layout = new QVBoxLayout(&dialog);
    auto* form = new QFormLayout;
    form->addRow(QCoreApplication::translate("CGCS", "云图"), new QLabel(nodalScalarStyle_.enabled
                                                      ? nodalScalarStyle_.label : elementScalarStyle_.label, &dialog));
    if (hasDataRange) {
        form->addRow(QCoreApplication::translate("CGCS", "数据范围"),
                     new QLabel(QStringLiteral("%1 ~ %2").arg(formatValue(dataMin), formatValue(dataMax)), &dialog));
    }
    const auto makeEdit = [&](double value, const QString& name) {
        auto* edit = new QLineEdit(formatValue(value), &dialog);
        edit->setObjectName(name);
        auto* validator = new QDoubleValidator(edit);
        validator->setLocale(QLocale::c());
        validator->setNotation(QDoubleValidator::ScientificNotation);
        edit->setValidator(validator);
        return edit;
    };
    const auto makeSlider = [&](double value, const QString& name) {
        auto* slider = new QSlider(Qt::Horizontal, &dialog);
        slider->setObjectName(name);
        slider->setRange(0, kSliderSteps);
        slider->setPageStep(kSliderSteps / 20);
        slider->setValue(sliderPosition(value));
        slider->setMinimumWidth(qRound(260.0 * gt::ui::UiScale::instance().scale()));
        return slider;
    };
    const auto makeRow = [&](QSlider* slider, QLineEdit* edit) {
        auto* row = new QHBoxLayout;
        row->addWidget(slider, 1);
        row->addWidget(edit);
        return row;
    };
    auto* minEdit = makeEdit(range[0], QStringLiteral("scalarMinimum"));
    auto* maxEdit = makeEdit(range[1], QStringLiteral("scalarMaximum"));
    auto* minSlider = makeSlider(range[0], QStringLiteral("scalarMinimumSlider"));
    auto* maxSlider = makeSlider(range[1], QStringLiteral("scalarMaximumSlider"));
    form->addRow(QCoreApplication::translate("CGCS", "最小值"), makeRow(minSlider, minEdit));
    form->addRow(QCoreApplication::translate("CGCS", "最大值"), makeRow(maxSlider, maxEdit));
    layout->addLayout(form);
    auto* hint = new QLabel(QCoreApplication::translate("CGCS", "拖动滑块或输入数值即时预览云图；取消将恢复原范围。"), &dialog);
    hint->setForegroundRole(QPalette::PlaceholderText);
    hint->setWordWrap(true);
    layout->addWidget(hint);
    auto* error = new QLabel(&dialog);
    error->setStyleSheet(QStringLiteral("color: #e87979;"));
    error->hide();
    layout->addWidget(error);
    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dialog);
    buttons->button(QDialogButtonBox::Ok)->setText(QCoreApplication::translate("CGCS", "确定"));
    buttons->button(QDialogButtonBox::Cancel)->setText(QCoreApplication::translate("CGCS", "取消"));
    auto* automatic = buttons->addButton(QCoreApplication::translate("CGCS", "恢复自动"), QDialogButtonBox::ResetRole);
    automatic->setObjectName(QStringLiteral("scalarAutomatic"));
    layout->addWidget(buttons);

    // 预览直接写入 scalarColorRanges_：动画逐帧刷新标量样式时预览范围依然生效；
    // 对话框未确认关闭时再还原为打开前的状态。
    double currentMin = range[0];
    double currentMax = range[1];
    bool previewed = false;
    const auto preview = [&] {
        previewed = true;
        error->hide();
        scalarColorRanges_.insert(key, {currentMin, currentMax});
        refreshScalarColorRange();
    };
    const auto onSliderChanged = [&](bool isMinimum) {
        QSlider* slider = isMinimum ? minSlider : maxSlider;
        const auto ordered = [&](double value) { return isMinimum ? value < currentMax : value > currentMin; };
        // 拖过另一端时停在紧邻的档位，始终保持最小值小于最大值。
        const int direction = isMinimum ? -1 : 1;
        int position = slider->value();
        double value = sliderValue(position);
        while (!ordered(value) && position + direction >= 0 && position + direction <= kSliderSteps) {
            position += direction;
            value = sliderValue(position);
        }
        const QSignalBlocker blocker(slider);
        if (!ordered(value)) {
            slider->setValue(sliderPosition(isMinimum ? currentMin : currentMax));
            return;
        }
        slider->setValue(position);
        (isMinimum ? currentMin : currentMax) = value;
        (isMinimum ? minEdit : maxEdit)->setText(formatValue(value));
        preview();
    };
    const auto onTextEdited = [&] {
        bool minOk = false;
        bool maxOk = false;
        const double minimum = QLocale::c().toDouble(minEdit->text().trimmed(), &minOk);
        const double maximum = QLocale::c().toDouble(maxEdit->text().trimmed(), &maxOk);
        if (!minOk || !maxOk || !std::isfinite(minimum) || !std::isfinite(maximum)
            || !(minimum < maximum) || !std::isfinite(maximum - minimum)) {
            return;
        }
        currentMin = minimum;
        currentMax = maximum;
        const QSignalBlocker minBlocker(minSlider);
        const QSignalBlocker maxBlocker(maxSlider);
        minSlider->setValue(sliderPosition(minimum));
        maxSlider->setValue(sliderPosition(maximum));
        preview();
    };
    connect(minSlider, &QSlider::valueChanged, &dialog, [&] { onSliderChanged(true); });
    connect(maxSlider, &QSlider::valueChanged, &dialog, [&] { onSliderChanged(false); });
    connect(minEdit, &QLineEdit::textEdited, &dialog, onTextEdited);
    connect(maxEdit, &QLineEdit::textEdited, &dialog, onTextEdited);
    connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
    connect(automatic, &QPushButton::clicked, &dialog, [&] {
        scalarColorRanges_.remove(key);
        refreshScalarColorRange();
        dialog.accept();
    });
    connect(buttons, &QDialogButtonBox::accepted, &dialog, [&] {
        bool minOk = false;
        bool maxOk = false;
        const double minimum = QLocale::c().toDouble(minEdit->text().trimmed(), &minOk);
        const double maximum = QLocale::c().toDouble(maxEdit->text().trimmed(), &maxOk);
        if (!minOk || !maxOk || !std::isfinite(minimum) || !std::isfinite(maximum)
            || !(minimum < maximum) || !std::isfinite(maximum - minimum)) {
            error->setText(QCoreApplication::translate("CGCS", "请输入有效数值，且最小值小于最大值。"));
            error->show();
            return;
        }
        scalarColorRanges_.insert(key, {minimum, maximum});
        refreshScalarColorRange();
        dialog.accept();
    });
    minEdit->setFocus();
    minEdit->selectAll();
    if (dialog.exec() != QDialog::Accepted && previewed) {
        if (storedRange) {
            scalarColorRanges_.insert(key, *storedRange);
        } else {
            scalarColorRanges_.remove(key);
        }
        refreshScalarColorRange();
    }
}

void SceneViewportWidget::setGroupPreviewStyle(const GroupPreviewStyle& style) {
    // 线单元线框与实际截面网格的颜色也取自分组着色（colorForElement）：颜色真变了才让这两份缓存失效，
    // 每次刷新都传来同一份（多半是空的）样式时不必重建。
    const bool colorsChanged = groupPreviewStyle_.ownerColors != style.ownerColors
                               || groupPreviewStyle_.elementColors != style.elementColors
                               || groupPreviewStyle_.beamColors != style.beamColors
                               || groupPreviewStyle_.subnodeColors != style.subnodeColors;
    if (colorsChanged) {
        invalidateSectionGpuCache();
        invalidateWireframeCache();
    }
    groupPreviewStyle_ = style;
    // 图例描述的就是颜色组：组样式被清空时图例一并消失，
    // 与其他 AI 高亮/标注共用同一批退出路径（切工作区、模型重绑定、清除高亮等）。
    if (style.isEmpty()) {
        aiLegend_.clear();
    }
    invalidateBeamLineCache();
    update();
}

void SceneViewportWidget::setGroundPlaneDisplay(const GroundPlaneDisplay& ground) {
    groundPlaneDisplay_ = ground;
    update();
}

void SceneViewportWidget::setAiSpotlight(bool enabled) {
    spotlightAccent_ = QColor();
    if (enabled) {
        captureSelectionOnlyFilter();
        aiSpotlightActive_ = true;
    } else {
        aiSpotlightActive_ = false;
        if (!displayOptions_.showOnlySelection) {
            clearSelectionOnlyFilter();
        }
    }
    invalidateSectionGpuCache();
    invalidateWireframeCache();
    invalidateBeamLineCache();
    update();
}

bool SceneViewportWidget::isElementGhostedBySpotlight(int elementId) const {
    return aiSpotlightActive_
           && selectionOnlyFilterCaptured_
           && !selectionOnlyElementIdSet_.contains(elementId);
}

bool SceneViewportWidget::isBeamGhostedBySpotlight(int beamElementId) const {
    return aiSpotlightActive_
           && selectionOnlyFilterCaptured_
           && !selectionOnlyBeamElementIdSet_.contains(beamElementId);
}

bool SceneViewportWidget::isSubnodeGhostedBySpotlight(int subnodeId) const {
    return aiSpotlightActive_
           && selectionOnlyFilterCaptured_
           && !selectionOnlySubnodeIdSet_.contains(subnodeId);
}

bool SceneViewportWidget::isOwnerGhostedBySpotlight(const gt::model::GeneralizedNode& node) const {
    if (!aiSpotlightActive_ || !selectionOnlyFilterCaptured_) {
        return false;
    }
    if (selectionOnlyOwnerIdSet_.contains(node.id)) {
        return false;
    }
    for (const auto& subnode : node.subnodes) {
        if (selectionOnlySubnodeIdSet_.contains(subnode.id)) {
            return false;
        }
    }
    return true;
}

QColor SceneViewportWidget::spotlightGhostColor(const QColor& baseColor) {
    // 保留少量原色明度差异，整体压成低透明度冷灰，形成“舞台聚光灯”背景。
    const int gray = qGray(baseColor.rgb());
    const int level = 110 + gray / 4;
    return QColor(level, level + 3, level + 8, 46);
}

void SceneViewportWidget::setSpotlightThinGhosts(bool thin) {
    if (spotlightThinGhosts_ == thin) {
        return;
    }
    spotlightThinGhosts_ = thin;
    invalidateSectionGpuCache();
    invalidateWireframeCache();
    invalidateBeamLineCache();
    update();
}

void SceneViewportWidget::setSpotlightFocus(const QVector<int>& elementIds,
                                            const QVector<int>& beamElementIds,
                                            const QVector<int>& subnodeIds,
                                            const QColor& accent,
                                            const QColor& nodeAccent) {
    clearSelectionOnlyFilter();
    selectionOnlyFilterCaptured_ = true;
    selectionOnlyElementIdSet_ = QSet<int>(elementIds.begin(), elementIds.end());
    selectionOnlyBeamElementIdSet_ = QSet<int>(beamElementIds.begin(), beamElementIds.end());
    selectionOnlySubnodeIdSet_ = QSet<int>(subnodeIds.begin(), subnodeIds.end());
    aiSpotlightActive_ = true;
    spotlightAccent_ = accent;
    spotlightNodeAccent_ = nodeAccent.isValid() ? nodeAccent : accent;
    invalidateSectionGpuCache();
    invalidateWireframeCache();
    invalidateBeamLineCache();
    update();
}

bool SceneViewportWidget::spotlightAccentActive() const noexcept {
    return aiSpotlightActive_ && selectionOnlyFilterCaptured_ && spotlightAccent_.isValid();
}

QColor SceneViewportWidget::spotlightGhostNodeColor() const {
    if (!spotlightThinGhosts_) {
        return spotlightGhostColor(QColor(54, 211, 255));
    }
    // 弱化节点为暗色小点：深色背景上近黑，浅色背景上为半透明深灰。
    const bool lightBackground = displayStyle_.backgroundMode == BackgroundMode::SolidColor
                                 && qGray(displayStyle_.backgroundColor.rgb()) > 150;
    return lightBackground ? QColor(34, 38, 44, 150) : QColor(6, 8, 11, 235);
}

QColor SceneViewportWidget::spotlightGhostColorFor(const QColor& baseColor) const {
    return spotlightThinGhosts_ ? QColor(128, 134, 143, 175) : spotlightGhostColor(baseColor);
}

float SceneViewportWidget::spotlightBeamWidth(int beamElementId) const {
    const float width = lineWidthForBeamElement();
    return isBeamGhostedBySpotlight(beamElementId) ? spotlightGhostWidth(width) : width;
}

float SceneViewportWidget::spotlightGhostWidth(float width) const {
    return spotlightThinGhosts_ ? std::min(width, 1.2f) : width;
}

void SceneViewportWidget::setOperationHint(const QString& text) {
    operationHint_ = text;
    update();
}

void SceneViewportWidget::setDisplayStyle(const DisplayStyle& style) {
    DisplayStyle previous = displayStyle_;
    previous.membraneOpacity = style.membraneOpacity;
    displayStyle_ = style;
    if (previous == style) {
        update();
        return;
    }
    invalidateSectionGpuCache();
    invalidateBeamLineCache();
    update();
}

SceneViewportWidget::DisplayStyle SceneViewportWidget::displayStyle() const noexcept {
    return displayStyle_;
}

void SceneViewportWidget::initializeGL() {
    studioRendered_ = false;
    studio_.reset();
    initializeOpenGLFunctions();
    // 诊断：把实际拿到的 GL 渲染器/版本写到 exe 目录下 gl_info.txt，便于判断是否退化到
    // 软件渲染（如 GDI Generic / llvmpipe / opengl32sw），从而解释固定管线渲染异常。
    // 每个进程只写一次（模板预览等对话框里的视口不再各写一遍）；exe 目录不可写（装在
    // Program Files）时改写到用户数据目录。
    static bool glInfoWritten = false;
    if (!glInfoWritten) {
        glInfoWritten = true;
        const char* renderer = reinterpret_cast<const char*>(glGetString(GL_RENDERER));
        const char* version = reinterpret_cast<const char*>(glGetString(GL_VERSION));
        const char* vendor = reinterpret_cast<const char*>(glGetString(GL_VENDOR));
        const QByteArray text = QByteArrayLiteral("RENDERER=") + (renderer ? renderer : "?") + "\n"
                                + QByteArrayLiteral("VERSION=") + (version ? version : "?") + "\n"
                                + QByteArrayLiteral("VENDOR=") + (vendor ? vendor : "?") + "\n";
        QFile info(QCoreApplication::applicationDirPath() + QStringLiteral("/gl_info.txt"));
        if (info.open(QIODevice::WriteOnly | QIODevice::Text)) {
            info.write(text);
        } else {
            const QString fallbackDir = QStandardPaths::writableLocation(QStandardPaths::AppLocalDataLocation);
            if (!fallbackDir.isEmpty() && QDir().mkpath(fallbackDir)) {
                QFile fallback(fallbackDir + QStringLiteral("/gl_info.txt"));
                if (fallback.open(QIODevice::WriteOnly | QIODevice::Text)) {
                    fallback.write(text);
                }
            }
        }
    }
    glEnable(GL_DEPTH_TEST);
    glDepthFunc(GL_LEQUAL);
    glClearDepth(1.0);
    glDisable(GL_CULL_FACE);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    const QColor clearColor = displayStyle_.backgroundMode == BackgroundMode::SolidColor
                                  ? displayStyle_.backgroundColor
                                  : QColor(15, 19, 24);
    glClearColor(static_cast<float>(clearColor.redF()),
                 static_cast<float>(clearColor.greenF()),
                 static_cast<float>(clearColor.blueF()),
                 1.0f);
    initializeSectionShader();
    initializeSectionGpuShader();
    initializeSceneBatchShader();
    // 上下文（重）初始化：线框缓存的 VBO 句柄可能已失效，强制下帧重建。
    if (wireframeCacheBuffer_.isCreated()) {
        wireframeCacheBuffer_.destroy();
    }
    wireframeCacheValid_ = false;
    wireframeCacheRanges_.clear();
    if (beamLineCacheBuffer_.isCreated()) {
        beamLineCacheBuffer_.destroy();
    }
    beamLineCacheValid_ = false;
    beamLineCacheRanges_.clear();
    rigidBodyGpu_->destroy();
    destroyGeometryLayerGpuResources();
    // 现代 GL 场景渲染（方案B）：默认启用（着色器编译成功时）。设 GT_LEGACY_GL=1 可强制回退
    // 旧固定管线路径（调试/对照/兜底用）。GT_MODERN_GL=0 亦可强制关闭。
    const bool forceLegacy =
        (qEnvironmentVariableIsSet("GT_LEGACY_GL") && qgetenv("GT_LEGACY_GL") != QByteArray("0"))
        || (qEnvironmentVariableIsSet("GT_MODERN_GL") && qgetenv("GT_MODERN_GL") == QByteArray("0"));
    modernSceneGlEnabled_ = sceneBatchShaderProgram_ != nullptr && !forceLegacy;
}

void SceneViewportWidget::resizeGL(int w, int h) {
    glViewport(0, 0, std::max(1, w), std::max(1, h));
}

bool SceneViewportWidget::event(QEvent* event) {
    if (event != nullptr) {
        switch (event->type()) {
        case QEvent::UngrabMouse:
        case QEvent::FocusOut:
        case QEvent::WindowDeactivate:
        case QEvent::Hide:
            if (mousePressed_ || rightMousePressed_ || middleMousePressed_ || dragSelecting_) {
                cancelMouseInteraction();
            }
            break;
        default:
            break;
        }
    }
    return QOpenGLWidget::event(event);
}

void SceneViewportWidget::cancelMouseInteraction() {
    const bool hadSelectionRect = dragSelecting_;
    mousePressed_ = false;
    rightMousePressed_ = false;
    middleMousePressed_ = false;
    dragSelecting_ = false;
    orbitAnchorActive_ = false;
    updateCursorForMode();
    if (hadSelectionRect) {
        update();
    }
}

void SceneViewportWidget::mousePressEvent(QMouseEvent* event) {
    if (event == nullptr) {
        QOpenGLWidget::mousePressEvent(event);
        return;
    }

    if (event->button() == Qt::LeftButton && hitScalarLegend(event->position())) {
        cancelMouseInteraction();
        event->accept();
        return;
    }
    if (event->button() == Qt::LeftButton && galleryFocusIndex_ >= 0 && pickMode_ == PickMode::None) {
        QRectF backButton;
        if (!galleryFocusBanner(&backButton).isEmpty() && backButton.contains(event->position())) {
            setGalleryFocus(-1);
            event->accept();
            return;
        }
    }
    if (event->button() == Qt::MiddleButton) {
        // Navigation is temporary: changing the interaction tool would end
        // measurement mode and interrupt in-progress modelling picks.
        cancelMouseInteraction();
        if (cameraAnimation_ != nullptr) {
            cameraAnimation_->stop();
        }
        middleMousePressed_ = true;
        lastPanMousePos_ = event->position();
        updateCursorForMode();
        event->accept();
        return;
    }
    if (middleMousePressed_) {
        event->accept();
        return;
    }

    if (event->button() == Qt::RightButton) {
        rightMousePressed_ = true;
        rightPressPos_ = event->position();
        rightDragged_ = false;
        lastMousePos_ = event->position().toPoint();
        orbitAnchorActive_ = tryBuildOrbitAnchor(event->position(), &orbitAnchorModelPoint_);
        orbitAnchorScreenPos_ = event->position();
        if (orbitAnchorActive_) {
            const QRectF safeRect = currentSafeRect();
            const ProjectionFrame frame = computeProjectionFrame(safeRect);
            if (frame.hasGeometry && !safeRect.isEmpty()) {
                orbitAnchorScreenPos_ = projectPoint(orbitAnchorModelPoint_, safeRect, frame.scale, frame.center);
            }
        }
        setCursor(makeRotateCursor());
        event->accept();
        return;
    }

    if (event->button() != Qt::LeftButton) {
        QOpenGLWidget::mousePressEvent(event);
        return;
    }

    mousePressed_ = true;
    dragSelecting_ = false;
    pressPos_ = event->position().toPoint();
    currentPos_ = pressPos_;
    lastMousePos_ = currentPos_;
    if (interactionMode_ == InteractionMode::Rotate) {
        orbitAnchorActive_ = tryBuildOrbitAnchor(event->position(), &orbitAnchorModelPoint_);
        orbitAnchorScreenPos_ = event->position();
        if (orbitAnchorActive_) {
            const QRectF safeRect = currentSafeRect();
            const ProjectionFrame frame = computeProjectionFrame(safeRect);
            if (frame.hasGeometry && !safeRect.isEmpty()) {
                orbitAnchorScreenPos_ = projectPoint(orbitAnchorModelPoint_, safeRect, frame.scale, frame.center);
            }
        }
    } else {
        orbitAnchorActive_ = false;
    }
    if (interactionMode_ == InteractionMode::Pan) {
        setCursor(Qt::ClosedHandCursor);
    }
    event->accept();
}

void SceneViewportWidget::mouseDoubleClickEvent(QMouseEvent* event) {
    if (event->button() == Qt::MiddleButton && geometryLayerActive()) {
        // AutoCAD：中键双击 = 范围缩放。
        cancelMouseInteraction();
        fitView();
        event->accept();
        return;
    }
    if (event->button() == Qt::LeftButton && hitScalarLegend(event->position())) {
        cancelMouseInteraction();
        event->accept();
        editScalarColorRange();
        return;
    }
    // 多格视图：双击一格单独放大，放大时双击回到多格。
    if (event->button() == Qt::LeftButton && galleryActive() && pickMode_ == PickMode::None) {
        setGalleryFocus(galleryFocusIndex_ >= 0 ? -1 : galleryCellAt(event->position()));
        cancelMouseInteraction();
        event->accept();
        return;
    }
    QOpenGLWidget::mouseDoubleClickEvent(event);
}

void SceneViewportWidget::mouseMoveEvent(QMouseEvent* event) {
    if (event == nullptr) {
        QOpenGLWidget::mouseMoveEvent(event);
        return;
    }
    if (pickMode_ == PickMode::Subnode) {
        pickCursorPos_ = event->position();
        pickCursorInside_ = true;
    }

    if (middleMousePressed_) {
        if (!event->buttons().testFlag(Qt::MiddleButton)) {
            // Recover if a release was consumed outside this viewport.
            cancelMouseInteraction();
        } else {
            panOffset_ += event->position() - lastPanMousePos_;
            lastPanMousePos_ = event->position();
            if (pickMode_ == PickMode::Placement) {
                updatePlacementHover(event->position(), event->modifiers(), true);
            }
            if (geometryLayerInteractive()) {
                geometryLayer_->handleCursorMoved(event->position());
            }
            update();
        }
        event->accept();
        return;
    }

    if (rightMousePressed_) {
        currentPos_ = event->position().toPoint();
        if (!rightDragged_ && (event->position() - rightPressPos_).manhattanLength() > 3.0) {
            rightDragged_ = true;
        }
        if (geometryLayerInteractive() && !rightDragged_) {
            // 几何工作区：右键单击（未拖动）= 回车，小抖动不转动视图。
            lastMousePos_ = currentPos_;
            event->accept();
            return;
        }
        const QPoint delta = currentPos_ - lastMousePos_;
        lastMousePos_ = currentPos_;
        yawDeg_ += static_cast<float>(delta.x()) * 0.55f;
        pitchDeg_ += static_cast<float>(delta.y()) * 0.40f;
        pitchDeg_ = std::clamp(pitchDeg_, -89.0f, 89.0f);
        if (orbitAnchorActive_) {
            updatePanForOrbitAnchor(orbitAnchorScreenPos_, orbitAnchorModelPoint_);
        }
        if (pickMode_ == PickMode::Placement) {
            updatePlacementHover(event->position(), event->modifiers(), true);
        }
        if (geometryLayerInteractive()) {
            geometryLayer_->handleCursorMoved(event->position());
        }
        update();
        event->accept();
        return;
    }

    if (mousePressed_) {
        currentPos_ = event->position().toPoint();
        if (pickMode_ == PickMode::Placement) {
            updatePlacementHover(event->position(), event->modifiers(), true);
        }
            if (pickMode_ != PickMode::None) {
            if (pickMode_ == PickMode::Boundary
                || pickMode_ == PickMode::Subnode
                || pickMode_ == PickMode::Element
                || pickMode_ == PickMode::Constraint) {
                const QPoint delta = currentPos_ - pressPos_;
                if (!dragSelecting_ && (std::abs(delta.x()) >= 6 || std::abs(delta.y()) >= 6)) {
                    dragSelecting_ = true;
                }
                if (dragSelecting_) {
                    update();
                }
            }
            event->accept();
            return;
        }
        if (interactionMode_ == InteractionMode::Rotate
            || (galleryGridActive() && interactionMode_ != InteractionMode::Pan)) {
            const QPoint delta = currentPos_ - lastMousePos_;
            lastMousePos_ = currentPos_;
            yawDeg_ += static_cast<float>(delta.x()) * 0.55f;
            pitchDeg_ += static_cast<float>(delta.y()) * 0.40f;
            pitchDeg_ = std::clamp(pitchDeg_, -89.0f, 89.0f);
            if (orbitAnchorActive_) {
                updatePanForOrbitAnchor(orbitAnchorScreenPos_, orbitAnchorModelPoint_);
            }
            update();
            event->accept();
            return;
        }
        if (interactionMode_ == InteractionMode::Pan) {
            const QPoint delta = currentPos_ - lastMousePos_;
            lastMousePos_ = currentPos_;
            panOffset_ += QPointF(static_cast<double>(delta.x()), static_cast<double>(delta.y()));
            update();
            event->accept();
            return;
        }

        const QPoint delta = currentPos_ - pressPos_;
        if (!dragSelecting_ && (std::abs(delta.x()) >= 6 || std::abs(delta.y()) >= 6)) {
            dragSelecting_ = true;
        }
        if (dragSelecting_) {
            update();
        }
        event->accept();
        return;
    }

    if (pickMode_ == PickMode::Placement) {
        updatePlacementHover(event->position(), event->modifiers(), true);
        event->accept();
        return;
    }

    if (pickMode_ == PickMode::Subnode) {
        // 节点方框、提示框与虚线跟随光标。
        update();
        event->accept();
        return;
    }

    if (geometryLayerInteractive()) {
        geometryLayer_->handleCursorMoved(event->position());
        event->accept();
        return;
    }

    if (galleryGridActive()) {
        const int hover = galleryCellAt(event->position());
        if (hover != galleryHoverIndex_) {
            galleryHoverIndex_ = hover;
            update();
        }
    }

    QOpenGLWidget::mouseMoveEvent(event);
}

void SceneViewportWidget::leaveEvent(QEvent* event) {
    if (galleryHoverIndex_ >= 0) {
        galleryHoverIndex_ = -1;
        update();
    }
    if (pickMode_ == PickMode::Placement && placementHover_.valid
        && !mousePressed_ && !rightMousePressed_ && !middleMousePressed_) {
        placementHover_ = PlacementHoverState{};
        update();
        emit placementHoverLeft();
    }
    if (pickMode_ == PickMode::Subnode && pickCursorInside_
        && !mousePressed_ && !rightMousePressed_ && !middleMousePressed_) {
        pickCursorInside_ = false;
        update();
    }
    if (geometryLayerActive() && !mousePressed_ && !rightMousePressed_ && !middleMousePressed_) {
        geometryLayer_->handleCursorLeft();
    }
    QOpenGLWidget::leaveEvent(event);
}

void SceneViewportWidget::mouseReleaseEvent(QMouseEvent* event) {
    if (event == nullptr) {
        QOpenGLWidget::mouseReleaseEvent(event);
        return;
    }

    if (event->button() == Qt::MiddleButton) {
        if (middleMousePressed_) {
            cancelMouseInteraction();
        }
        event->accept();
        return;
    }
    if (middleMousePressed_) {
        event->accept();
        return;
    }

    if (event->button() == Qt::RightButton && rightMousePressed_) {
        rightMousePressed_ = false;
        orbitAnchorActive_ = false;
        updateCursorForMode();
        if (geometryLayerInteractive() && !rightDragged_) {
            geometryLayer_->handleRightClick();
        } else if (!rightDragged_ && pickMode_ == PickMode::None && !galleryGridActive()) {
            emit contextClickRequested(event->globalPosition().toPoint(), event->position());
        }
        event->accept();
        return;
    }

    if (event->button() != Qt::LeftButton || !mousePressed_) {
        QOpenGLWidget::mouseReleaseEvent(event);
        return;
    }

    mousePressed_ = false;
    orbitAnchorActive_ = false;
    currentPos_ = event->position().toPoint();

    if (geometryLayerInteractive() && interactionMode_ == InteractionMode::Selection) {
        if (dragSelecting_) {
            dragSelecting_ = false;
            geometryLayer_->handleBoxSelection(selectionRect(), isCrossingSelection(pressPos_, currentPos_), event->modifiers());
            update();
        } else {
            geometryLayer_->handleClick(event->position(), event->modifiers());
        }
        event->accept();
        return;
    }

    if (pickMode_ == PickMode::Placement) {
        const QPoint delta = currentPos_ - pressPos_;
        if (std::abs(delta.x()) <= 6 && std::abs(delta.y()) <= 6) {
            updatePlacementHover(event->position(), event->modifiers(), false);
            if (placementHover_.valid) {
                const PlacementHoverState clicked = placementHover_;
                emit placementClicked(clicked.point, static_cast<int>(clicked.snapKind), clicked.planeAxis);
            }
        }
        event->accept();
        return;
    }

    if (pickMode_ != PickMode::None) {
        const QPoint delta = currentPos_ - pressPos_;
        if ((pickMode_ == PickMode::Boundary
             || pickMode_ == PickMode::Subnode
             || pickMode_ == PickMode::Element
             || pickMode_ == PickMode::Constraint)
            && dragSelecting_) {
            dragSelecting_ = false;
            updateSelectionFromRect(event->modifiers());
            update();
            event->accept();
            return;
        }
        if (std::abs(delta.x()) <= 6 && std::abs(delta.y()) <= 6) {
            const QRectF safeRect = currentSafeRect();
            const ProjectionFrame frame = computeProjectionFrame(safeRect);
            const std::vector<ProjectedSubnode> points = projectedSubnodes(safeRect, frame);
            if (pickMode_ == PickMode::Owner) {
                const int ownerId = ownerAt(event->position(), safeRect, frame, points);
                if (ownerId > 0) {
                    emit ownerPicked(ownerId);
                }
            } else if (pickMode_ == PickMode::Subnode) {
                const int subnodeId = nearestSubnodeAt(event->position(), points);
                if (subnodeId > 0) {
                    emit subnodePicked(subnodeId);
                } else if (subnodePickOwnerFallback_ && displayOptions_.showEntities) {
                    const int ownerId = entityOwnerAt(event->position(), safeRect, frame);
                    if (ownerId > 0) {
                        emit ownerPicked(ownerId);
                    }
                }
            } else if (pickMode_ == PickMode::Element) {
                std::unordered_map<int, QPointF> pointMap;
                pointMap.reserve(points.size());
                for (const ProjectedSubnode& point : points) {
                    pointMap[point.id] = point.screenPoint;
                }
                const PickedElement picked = nearestElementAt(event->position(), pointMap);
                if (picked.beamElementId > 0 && picked.distance <= 10.0) {
                    emit beamElementPicked(picked.beamElementId);
                } else if (picked.elementId > 0 && picked.distance <= 10.0) {
                    emit elementSegmentPicked(picked.elementId, picked.segmentIndex);
                    emit elementPicked(picked.elementId);
                }
            } else if (pickMode_ == PickMode::Constraint) {
                std::unordered_map<int, QPointF> pointMap;
                pointMap.reserve(points.size());
                for (const ProjectedSubnode& point : points) {
                    pointMap[point.id] = point.screenPoint;
                }
                double distance = 1.0e100;
                const int constraintId = nearestConstraintAt(event->position(), pointMap, &distance);
                if (constraintId > 0 && distance <= 12.0) {
                    emit constraintPicked(constraintId);
                }
            } else if (pickMode_ == PickMode::Boundary || pickMode_ == PickMode::Measurement) {
                double subnodeDistance = 1.0e100;
                const int subnodeId = nearestSubnodeAt(event->position(), points, &subnodeDistance);
                std::unordered_map<int, QPointF> pointMap;
                pointMap.reserve(points.size());
                for (const ProjectedSubnode& point : points) {
                    pointMap[point.id] = point.screenPoint;
                }
                const PickedElement picked = nearestElementAt(event->position(), pointMap, true);
                if (pickMode_ == PickMode::Measurement) {
                    // Measurement owns its clicks: do not emit modelling/selection signals.
                    if (subnodeId > 0 && subnodeDistance <= std::max(8.0, picked.distance + 2.0))
                        measureSubnode(subnodeId);
                    else if (picked.beamElementId > 0 && picked.distance <= 10.0)
                        measureElement(picked.beamElementId, true);
                    else if (picked.elementId > 0 && picked.distance <= 10.0)
                        measureElement(picked.elementId, false);
                    else if (subnodeId > 0) measureSubnode(subnodeId);
                } else if (subnodeId > 0 && subnodeDistance <= std::max(8.0, picked.distance + 2.0)) {
                    emit subnodePicked(subnodeId);
                } else if (picked.beamElementId > 0 && picked.distance <= 10.0) {
                    emit beamElementPicked(picked.beamElementId);
                } else if (picked.elementId > 0 && picked.distance <= 10.0) {
                    emit elementSegmentPicked(picked.elementId, picked.segmentIndex);
                    emit elementPicked(picked.elementId);
                } else if (subnodeId > 0) {
                    emit subnodePicked(subnodeId);
                }
            }
        }
        event->accept();
        return;
    }

    if (interactionMode_ == InteractionMode::Pan || interactionMode_ == InteractionMode::Rotate
        || galleryGridActive()) {
        dragSelecting_ = false;
        updateCursorForMode();
        event->accept();
        return;
    }

    if (dragSelecting_) {
        dragSelecting_ = false;
        if (interactionMode_ == InteractionMode::ZoomBox) {
            zoomToSelectionRect();
        } else {
            updateSelectionFromRect(event->modifiers());
        }
        update();
        event->accept();
        return;
    }

    if (interactionMode_ == InteractionMode::ZoomBox) {
        updateCursorForMode();
        event->accept();
        return;
    }

    const QRectF safeRect = currentSafeRect();
    const ProjectionFrame frame = computeProjectionFrame(safeRect);
    const std::vector<ProjectedSubnode> points = projectedSubnodes(safeRect, frame);
    std::unordered_map<int, QPointF> pointMap;
    pointMap.reserve(points.size());
    for (const ProjectedSubnode& point : points) {
        pointMap[point.id] = point.screenPoint;
    }

    const int ownerId = ownerAt(event->position(), safeRect, frame, points);
    QVector<int> ownerSubnodeIds;
    if (ownerId > 0) {
        ownerSubnodeIds = interactiveSubnodeIdsForOwner(ownerId);
    }

    constexpr qreal pointPickHalfSize = 8.0;
    const QPointF clickPos = event->position();
    const QRectF pointRect(clickPos.x() - pointPickHalfSize,
                           clickPos.y() - pointPickHalfSize,
                           pointPickHalfSize * 2.0,
                           pointPickHalfSize * 2.0);
    const BoxSelectionHits hitItems =
        collectSelectionHits(pointRect.intersected(safeRect), safeRect, frame, points, true);

    if (!ownerSubnodeIds.isEmpty()
        || !hitItems.elementIds.isEmpty()
        || !hitItems.loadIds.isEmpty()
        || !hitItems.constraintIds.isEmpty()
        || !hitItems.superElementIds.isEmpty()
        || !hitItems.beamElementIds.isEmpty()) {
        emit boxSelectionRequested(ownerSubnodeIds,
                                   hitItems.elementIds,
                                   hitItems.loadIds,
                                   hitItems.constraintIds,
                                   hitItems.superElementIds,
                                   hitItems.beamElementIds,
                                   event->modifiers(),
                                   true);
        event->accept();
        return;
    }

    if (!selectedSubnodeIds_.isEmpty()) {
        if (!event->modifiers().testFlag(Qt::ShiftModifier)
            && !event->modifiers().testFlag(Qt::ControlModifier)) {
            clearSelectionInternal(true);
        }
    }
    event->accept();
}

namespace {
float clampInteractiveZoom(float currentZoom, float targetZoom);
} // namespace

void SceneViewportWidget::wheelEvent(QWheelEvent* event) {
    if (event == nullptr) {
        return;
    }
    const QPoint angleDelta = event->angleDelta();
    if (angleDelta.y() == 0) {
        QOpenGLWidget::wheelEvent(event);
        return;
    }
    if (galleryGridActive()) {
        const GalleryLayout layout = galleryLayout();
        if (event->modifiers().testFlag(Qt::ControlModifier)) {
            // 以光标为中心缩放（各格共用缩放与平移，按光标所在格换算）。
            const float oldZoom = zoomScale_;
            zoomScale_ = clampInteractiveZoom(zoomScale_, zoomScale_ * (angleDelta.y() > 0 ? 1.12f : (1.0f / 1.12f)));
            const int index = galleryCellAt(event->position());
            if (index >= 0 && oldZoom > 1.0e-6f) {
                const QRectF scene = galleryCellRect(layout, index).adjusted(0.0, layout.header, 0.0, 0.0);
                const QPointF center =
                    scene.topLeft() + safeRectForCanvas(QRectF(0.0, 0.0, scene.width(), scene.height())).center();
                const QPointF offset = event->position() - center;
                panOffset_ = offset - (offset - panOffset_) * static_cast<double>(zoomScale_ / oldZoom);
            }
        } else {
            const double row = layout.cellHeight + layout.gap;
            galleryScroll_ -= event->pixelDelta().y() != 0 ? static_cast<double>(event->pixelDelta().y())
                                                           : angleDelta.y() / 120.0 * 0.5 * row;
            clampGalleryScroll();
            galleryHoverIndex_ = galleryCellAt(event->position());
        }
        update();
        event->accept();
        return;
    }
    const float factor = angleDelta.y() > 0 ? 1.12f : (1.0f / 1.12f);
    applyZoomFactorAt(factor, event->position());
    if (pickMode_ == PickMode::Placement) {
        updatePlacementHover(event->position(), event->modifiers(), true);
    }
    if (geometryLayerInteractive()) {
        geometryLayer_->handleCursorMoved(event->position());
    }
    event->accept();
}

void SceneViewportWidget::paintGL() {
    studioRendered_ = false;
    if (const CameraState camera = cameraState(); !(camera == lastPaintedCamera_)) {
        lastPaintedCamera_ = camera;
        emit cameraChanged();
    }
    if (galleryGridActive()) {
        paintGallery();
        return;
    }
    glDepthFunc(GL_LEQUAL);
    glClearDepth(1.0);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    const QRectF canvasRect(0.0, 0.0, static_cast<qreal>(width()), static_cast<qreal>(height()));
    const QRectF safeRect = safeRectForCanvas(canvasRect);
    const ProjectionFrame frame = computeProjectionFrame(safeRect);
    const std::vector<ProjectedSubnode> projectedPoints = projectedSubnodes(safeRect, frame);
    renderBackgroundGL(canvasRect, safeRect);
    // 方案B：默认走现代 GL 场景渲染；GT_LEGACY_GL=1 或现代路径失败时回退旧固定管线。
    bool modernRendered = modernSceneGlEnabled_ && renderSceneModernGL(canvasRect, safeRect, frame, projectedPoints);
    if (!modernRendered) {
        renderGeometryGL(canvasRect, safeRect, frame, projectedPoints);
    }
    if (studioRendered_ && renderSettings_.transparentBackground) return;
    if (studioRendered_ && renderSettings_.mode == gt::rendering::RenderMode::Presentation) {
        if (dragSelecting_ || geometryLayerActive()) {
            QPainter painter(this);
            painter.setRenderHint(QPainter::Antialiasing, true);
            if (geometryLayerActive()) {
                // 曲线、轮廓与命令预览只属于编辑视图，不写入展示导出。
                for (const auto& item : geometryLayer_->items()) {
                    if (item.kind == gt::geometry::GeometryViewLayer::ItemKind::RetainedMesh
                        || (!item.ghost && item.kind == gt::geometry::GeometryViewLayer::ItemKind::Solid)
                        || geometryLayer_->selectedIds().contains(item.id)) continue;
                    const QColor color = item.ghost ? geometryLayer_->itemEdgeColor(item) : item.color.lighter(125);
                    painter.setPen(QPen(color, geometryLayer_->itemEdgeWidth(item)));
                    for (const auto& line : item.edges)
                        for (std::size_t i = 1; i < line.size(); ++i)
                            painter.drawLine(layerProjectToScreen(line[i-1]), layerProjectToScreen(line[i]));
                }
                geometryLayer_->paintOverlay(painter, QRectF(rect()));
            }
            if (dragSelecting_)
                drawSelectionBox(painter, selectionRect().intersected(safeRect),
                                 isCrossingSelection(pressPos_, currentPos_), gt::ui::UiScale::instance().scale());
        }
        return;
    }

    {
        QPainter painter(this);
        painter.setRenderHint(QPainter::Antialiasing, true);
        if (geometryLayerActive()) {
            // 着色器不可用时几何对象改用软件绘制（叠在结构模型之上）。
            renderGeometryLayerPainter(painter, safeRect, !modernRendered);
        } else if (!modernRendered && !referenceLines_.empty()) {
            renderReferenceLinesPainter(painter);
        }
        renderForegroundOverlay(painter, safeRect, frame, projectedPoints, 1.0);
        renderPlacementOverlay(painter, safeRect, frame);
        renderSubnodePickOverlay(painter, safeRect, frame, projectedPoints);
        if (geometryLayerActive()) {
            geometryLayer_->paintOverlay(painter, QRectF(rect()));
        }
        drawGalleryFocusBanner(painter);
    }
}

SceneViewportWidget::GalleryLayout SceneViewportWidget::galleryLayout() const {
    // 场景区高宽比；格子能在一屏内全部放下时取格子最大的列数并铺满，
    // 放不下时按最小格宽排列，纵向滚动。
    constexpr double kSceneAspect = 0.72;
    const double ui = gt::ui::UiScale::instance().scale();
    GalleryLayout layout;
    layout.gap = 8.0 * ui;
    layout.header = 26.0 * ui;
    const double w = std::max(1, width());
    const double h = std::max(1, height());
    const int count = std::max(1, static_cast<int>(galleryPanels_.size()));
    const double minCellWidth = 300.0 * ui;
    const auto rowsFor = [count](int columns) { return (count + columns - 1) / columns; };

    int bestColumns = 1;
    double bestSceneWidth = 0.0;
    for (int columns = 1; columns <= count; ++columns) {
        const double cellWidth = (w - layout.gap * (columns + 1)) / columns;
        const double cellHeight = (h - layout.gap * (rowsFor(columns) + 1)) / rowsFor(columns);
        const double sceneWidth = std::min(cellWidth, (cellHeight - layout.header) / kSceneAspect);
        if (sceneWidth > bestSceneWidth) {
            bestSceneWidth = sceneWidth;
            bestColumns = columns;
        }
    }
    if (bestSceneWidth >= minCellWidth) {
        layout.columns = bestColumns;
        layout.cellWidth = (w - layout.gap * (layout.columns + 1)) / layout.columns;
        layout.cellHeight = (h - layout.gap * (rowsFor(layout.columns) + 1)) / rowsFor(layout.columns);
    } else {
        layout.columns = std::clamp(static_cast<int>((w - layout.gap) / (minCellWidth + layout.gap)), 1, count);
        layout.cellWidth = (w - layout.gap * (layout.columns + 1)) / layout.columns;
        layout.cellHeight = layout.cellWidth * kSceneAspect + layout.header;
    }
    layout.cellWidth = std::max(1.0, layout.cellWidth);
    layout.cellHeight = std::max(layout.header + 1.0, layout.cellHeight);
    layout.contentHeight = rowsFor(layout.columns) * (layout.cellHeight + layout.gap) + layout.gap;
    return layout;
}

QRectF SceneViewportWidget::galleryCellRect(const GalleryLayout& layout, int index) const {
    const int column = index % layout.columns;
    const int row = index / layout.columns;
    return QRectF(layout.gap + column * (layout.cellWidth + layout.gap),
                  layout.gap + row * (layout.cellHeight + layout.gap) - galleryScroll_,
                  layout.cellWidth,
                  layout.cellHeight);
}

int SceneViewportWidget::galleryCellAt(const QPointF& position) const {
    if (!galleryGridActive()) {
        return -1;
    }
    const GalleryLayout layout = galleryLayout();
    for (int i = 0; i < galleryPanels_.size(); ++i) {
        if (galleryCellRect(layout, i).contains(position)) {
            return i;
        }
    }
    return -1;
}

void SceneViewportWidget::clampGalleryScroll() {
    const GalleryLayout layout = galleryLayout();
    galleryScroll_ = std::clamp(galleryScroll_, 0.0, std::max(0.0, layout.contentHeight - std::max(1, height())));
}

void SceneViewportWidget::paintGallery() {
    clampGalleryScroll();
    const GalleryLayout layout = galleryLayout();
    const qreal dpr = devicePixelRatioF();
    const double viewHeight = static_cast<double>(height());

    struct VisibleCell {
        int index = 0;
        QRectF cell;
        QRectF scene;
    };
    std::vector<VisibleCell> visible;
    for (int i = 0; i < galleryPanels_.size(); ++i) {
        const QRectF cell = galleryCellRect(layout, i);
        if (cell.bottom() > 0.0 && cell.top() < viewHeight) {
            visible.push_back({i, cell, cell.adjusted(0.0, layout.header, 0.0, 0.0)});
        }
    }

    glDisable(GL_SCISSOR_TEST);
    glClearColor(10.0f / 255.0f, 13.0f / 255.0f, 17.0f / 255.0f, 1.0f);
    glDepthFunc(GL_LEQUAL);
    glClearDepth(1.0);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    // 每格一个 GL 视口：画布为格子场景区（本地坐标），平移/缩放/旋转与其他格共用。
    glEnable(GL_SCISSOR_TEST);
    for (const VisibleCell& cell : visible) {
        const GLint x = static_cast<GLint>(std::lround(cell.scene.left() * dpr));
        const GLint y = static_cast<GLint>(std::lround((viewHeight - cell.scene.bottom()) * dpr));
        const GLsizei w = std::max<GLsizei>(1, static_cast<GLsizei>(std::lround(cell.scene.width() * dpr)));
        const GLsizei h = std::max<GLsizei>(1, static_cast<GLsizei>(std::lround(cell.scene.height() * dpr)));
        glViewport(x, y, w, h);
        glScissor(x, y, w, h);
        glClear(GL_DEPTH_BUFFER_BIT);
        const QRectF canvasRect(0.0, 0.0, cell.scene.width(), cell.scene.height());
        const QRectF safeRect = safeRectForCanvas(canvasRect);
        const ProjectionFrame frame = computeProjectionFrame(safeRect);
        const std::vector<ProjectedSubnode> projectedPoints = projectedSubnodes(safeRect, frame);
        galleryCellIndex_ = cell.index;
        renderBackgroundGL(canvasRect, safeRect);
        if (!modernSceneGlEnabled_ || !renderSceneModernGL(canvasRect, safeRect, frame, projectedPoints)) {
            renderGeometryGL(canvasRect, safeRect, frame, projectedPoints);
        }
    }
    galleryCellIndex_ = -1;
    glDisable(GL_SCISSOR_TEST);
    glViewport(0, 0, static_cast<GLsizei>(std::lround(width() * dpr)), static_cast<GLsizei>(std::lround(height() * dpr)));

    QPainter painter(this);
    painter.setRenderHint(QPainter::Antialiasing, true);
    for (const VisibleCell& cell : visible) {
        const QRectF canvasRect(0.0, 0.0, cell.scene.width(), cell.scene.height());
        const QRectF safeRect = safeRectForCanvas(canvasRect);
        const ProjectionFrame frame = computeProjectionFrame(safeRect);
        const std::vector<ProjectedSubnode> projectedPoints = projectedSubnodes(safeRect, frame);
        painter.save();
        painter.translate(cell.scene.topLeft());
        painter.setClipRect(canvasRect);
        galleryCellIndex_ = cell.index;
        renderForegroundOverlay(painter, safeRect, frame, projectedPoints, 1.0);
        galleryCellIndex_ = -1;
        painter.restore();
        drawGalleryCellChrome(painter, galleryPanels_[cell.index], cell.cell, layout.header, cell.index == galleryHoverIndex_);
    }
    if (displayOptions_.showAxis) {
        const double ui = gt::ui::UiScale::instance().scale();
        renderAxisOverlay(painter,
                          QPointF(58.0 * ui, viewHeight - 54.0 * ui),
                          ui,
                          gt::ui::UiScale::instance().fontScale());
    }
    drawGalleryScrollBar(painter, layout);
}

void SceneViewportWidget::drawGalleryCellChrome(QPainter& painter,
                                                const GalleryPanel& panel,
                                                const QRectF& cell,
                                                double header,
                                                bool hovered) {
    const double ui = gt::ui::UiScale::instance().scale();
    const QColor accent(255, 190, 84);
    painter.save();
    if (panel.dimmed) {
        painter.fillRect(cell.adjusted(0.0, header, 0.0, 0.0), QColor(10, 13, 17, 120));
    }
    const QRectF band(cell.left(), cell.top(), cell.width(), header);
    painter.fillRect(band, panel.emphasized ? QColor(64, 50, 24) : QColor(28, 34, 42));

    QFont font(QStringLiteral("Microsoft YaHei"));
    font.setPointSizeF(9.0 * gt::ui::UiScale::instance().fontScale());
    double titleRight = band.right() - 8.0 * ui;
    if (!panel.badge.isEmpty()) {
        QFont badgeFont = font;
        badgeFont.setBold(true);
        const QFontMetricsF metrics(badgeFont);
        const double pillHeight = std::min(header - 6.0 * ui, metrics.height() + 4.0 * ui);
        const double pillWidth = metrics.horizontalAdvance(panel.badge) + 14.0 * ui;
        const QRectF pill(titleRight - pillWidth, band.center().y() - pillHeight / 2.0, pillWidth, pillHeight);
        painter.setPen(Qt::NoPen);
        painter.setBrush(accent);
        painter.drawRoundedRect(pill, pillHeight / 2.0, pillHeight / 2.0);
        painter.setFont(badgeFont);
        painter.setPen(QColor(40, 28, 6));
        painter.drawText(pill, Qt::AlignCenter, panel.badge);
        titleRight = pill.left() - 6.0 * ui;
    }
    painter.setFont(font);
    const QRectF titleRect(band.left() + 8.0 * ui, band.top(), std::max(0.0, titleRight - band.left() - 8.0 * ui), band.height());
    painter.setPen(panel.dimmed ? QColor(140, 148, 158) : QColor(226, 232, 238));
    painter.drawText(titleRect,
                     Qt::AlignLeft | Qt::AlignVCenter,
                     QFontMetricsF(font).elidedText(panel.title, Qt::ElideRight, titleRect.width()));

    painter.setBrush(Qt::NoBrush);
    if (panel.emphasized) {
        painter.setPen(QPen(accent, 2.0 * ui));
        painter.drawRect(cell.adjusted(1.0 * ui, 1.0 * ui, -1.0 * ui, -1.0 * ui));
    } else {
        painter.setPen(QPen(hovered ? QColor(255, 255, 255, 110) : QColor(255, 255, 255, 34), 1.0));
        painter.drawRect(cell.adjusted(0.5, 0.5, -0.5, -0.5));
    }
    painter.restore();
}

void SceneViewportWidget::drawGalleryScrollBar(QPainter& painter, const GalleryLayout& layout) {
    const double viewHeight = static_cast<double>(height());
    if (layout.contentHeight <= viewHeight + 0.5) {
        return;
    }
    const double ui = gt::ui::UiScale::instance().scale();
    const double trackHeight = viewHeight - 2.0 * layout.gap;
    const double thumbHeight = std::max(24.0 * ui, trackHeight * viewHeight / layout.contentHeight);
    const double travel = std::max(0.0, layout.contentHeight - viewHeight);
    const double thumbTop = layout.gap + (trackHeight - thumbHeight) * (travel > 0.0 ? galleryScroll_ / travel : 0.0);
    const QRectF thumb(width() - 6.0 * ui, thumbTop, 4.0 * ui, thumbHeight);
    painter.save();
    painter.setPen(Qt::NoPen);
    painter.setBrush(QColor(255, 255, 255, 90));
    painter.drawRoundedRect(thumb, 2.0 * ui, 2.0 * ui);
    painter.restore();
}

QRectF SceneViewportWidget::galleryFocusBanner(QRectF* backButton) const {
    if (galleryFocusIndex_ < 0 || galleryFocusIndex_ >= galleryPanels_.size()) {
        return {};
    }
    const double ui = gt::ui::UiScale::instance().scale();
    const GalleryPanel& panel = galleryPanels_[galleryFocusIndex_];
    QFont font(QStringLiteral("Microsoft YaHei"));
    font.setPointSizeF(9.0 * gt::ui::UiScale::instance().fontScale());
    QFont badgeFont = font;
    badgeFont.setBold(true);
    const double bannerHeight = 30.0 * ui;
    const double buttonWidth = 28.0 * ui;
    double bannerWidth = buttonWidth + 10.0 * ui + QFontMetricsF(font).horizontalAdvance(panel.title) + 12.0 * ui;
    if (!panel.badge.isEmpty()) {
        bannerWidth += QFontMetricsF(badgeFont).horizontalAdvance(panel.badge) + 20.0 * ui;
    }
    bannerWidth = std::min(bannerWidth, std::max(1.0, width() - 24.0 * ui));
    const QRectF banner((width() - bannerWidth) / 2.0, 10.0 * ui, bannerWidth, bannerHeight);
    if (backButton != nullptr) {
        *backButton = QRectF(banner.left() + 3.0 * ui, banner.top() + 3.0 * ui, buttonWidth, bannerHeight - 6.0 * ui);
    }
    return banner;
}

void SceneViewportWidget::drawGalleryFocusBanner(QPainter& painter) {
    QRectF backButton;
    const QRectF banner = galleryFocusBanner(&backButton);
    if (banner.isEmpty()) {
        return;
    }
    const double ui = gt::ui::UiScale::instance().scale();
    const GalleryPanel& panel = galleryPanels_[galleryFocusIndex_];
    const QColor accent(255, 190, 84);
    painter.save();
    painter.setRenderHint(QPainter::Antialiasing, true);
    painter.setPen(QPen(panel.emphasized ? accent : QColor(255, 255, 255, 60), 1.0 * ui));
    painter.setBrush(QColor(22, 28, 35, 235));
    painter.drawRoundedRect(banner, 6.0 * ui, 6.0 * ui);

    // 返回按钮：左指 V 形。
    painter.setPen(Qt::NoPen);
    painter.setBrush(QColor(255, 255, 255, 26));
    painter.drawRoundedRect(backButton, 4.0 * ui, 4.0 * ui);
    const QPointF c = backButton.center();
    QPainterPath chevron;
    chevron.moveTo(c + QPointF(3.0 * ui, -6.0 * ui));
    chevron.lineTo(c + QPointF(-3.0 * ui, 0.0));
    chevron.lineTo(c + QPointF(3.0 * ui, 6.0 * ui));
    painter.setBrush(Qt::NoBrush);
    painter.setPen(QPen(QColor(226, 232, 238), 2.0 * ui, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
    painter.drawPath(chevron);

    QFont font(QStringLiteral("Microsoft YaHei"));
    font.setPointSizeF(9.0 * gt::ui::UiScale::instance().fontScale());
    double right = banner.right() - 8.0 * ui;
    if (!panel.badge.isEmpty()) {
        QFont badgeFont = font;
        badgeFont.setBold(true);
        const QFontMetricsF metrics(badgeFont);
        const double pillHeight = metrics.height() + 4.0 * ui;
        const double pillWidth = metrics.horizontalAdvance(panel.badge) + 14.0 * ui;
        const QRectF pill(right - pillWidth, banner.center().y() - pillHeight / 2.0, pillWidth, pillHeight);
        painter.setPen(Qt::NoPen);
        painter.setBrush(accent);
        painter.drawRoundedRect(pill, pillHeight / 2.0, pillHeight / 2.0);
        painter.setFont(badgeFont);
        painter.setPen(QColor(40, 28, 6));
        painter.drawText(pill, Qt::AlignCenter, panel.badge);
        right = pill.left() - 6.0 * ui;
    }
    painter.setFont(font);
    painter.setPen(QColor(226, 232, 238));
    const QRectF titleRect(backButton.right() + 8.0 * ui, banner.top(), std::max(0.0, right - backButton.right() - 8.0 * ui), banner.height());
    painter.drawText(titleRect,
                     Qt::AlignLeft | Qt::AlignVCenter,
                     QFontMetricsF(font).elidedText(panel.title, Qt::ElideRight, titleRect.width()));
    painter.restore();
}

QImage SceneViewportWidget::renderToImage(const QSize& imageSize) {
    studioRendered_ = false;
    if (!imageSize.isValid() || imageSize.width() <= 0 || imageSize.height() <= 0) {
        return QImage();
    }

    makeCurrent();

    QOpenGLFramebufferObjectFormat format;
    format.setAttachment(QOpenGLFramebufferObject::CombinedDepthStencil);
    format.setTextureTarget(GL_TEXTURE_2D);
    format.setInternalTextureFormat(GL_RGBA8);
    // 与屏幕一样做多重采样，导出图里实体、截面、膜的边缘才不比屏幕上更锯齿（toImage 会先解析再读回）。
    // 4K 以上的图不开：多重采样缓冲的显存随像素数成倍增长，而这样的图本来也是缩小了看。
    constexpr qint64 kMaxMultisamplePixels = 3840LL * 2160LL;
    const int screenSamples = this->format().samples();
    const bool multisample =
        static_cast<qint64>(imageSize.width()) * static_cast<qint64>(imageSize.height()) <= kMaxMultisamplePixels;
    format.setSamples(multisample ? std::max(4, screenSamples) : 0);

    auto framebufferHolder = std::make_unique<QOpenGLFramebufferObject>(imageSize, format);
    if (!framebufferHolder->isValid() && format.samples() > 0) {
        // 显存不够或驱动不支持多重采样帧缓冲时退回原来的单采样导出。
        format.setSamples(0);
        framebufferHolder = std::make_unique<QOpenGLFramebufferObject>(imageSize, format);
    }
    QOpenGLFramebufferObject& framebuffer = *framebufferHolder;
    if (!framebuffer.isValid()) {
        doneCurrent();
        return QImage();
    }

    GLint previousViewport[4] = {0, 0, 0, 0};
    glGetIntegerv(GL_VIEWPORT, previousViewport);

    framebuffer.bind();
    glViewport(0, 0, imageSize.width(), imageSize.height());
    glDepthFunc(GL_LEQUAL);
    glClearDepth(1.0);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

    const QRectF canvasRect(0.0, 0.0,
                            static_cast<qreal>(imageSize.width()),
                            static_cast<qreal>(imageSize.height()));
    const QRectF safeRect = safeRectForCanvas(canvasRect);
    const ProjectionFrame frame = computeProjectionFrame(safeRect);
    const std::vector<ProjectedSubnode> projectedPoints = projectedSubnodes(safeRect, frame);
    const double overlayScaleX =
        width() > 0 ? static_cast<double>(imageSize.width()) / static_cast<double>(width()) : 1.0;
    const double overlayScaleY =
        height() > 0 ? static_cast<double>(imageSize.height()) / static_cast<double>(height()) : 1.0;
    const double exportMinScale = static_cast<double>(imageSize.height()) / 600.0;
    const double overlayScale = std::clamp(std::max(std::min(overlayScaleX, overlayScaleY), exportMinScale), 1.0, 4.0);

    renderBackgroundGL(canvasRect, safeRect);
    // 导出与实时视口一致：默认现代路径，回退旧固定管线。
    if (!modernSceneGlEnabled_ || !renderSceneModernGL(canvasRect, safeRect, frame, projectedPoints, true)) {
        renderGeometryGL(canvasRect, safeRect, frame, projectedPoints);
    }

    QOpenGLPaintDevice device(imageSize);
    if (!(studioRendered_ && (renderSettings_.mode == gt::rendering::RenderMode::Presentation || renderSettings_.transparentBackground))) {
        QPainter painter(&device);
        painter.setRenderHint(QPainter::Antialiasing, true);
        renderForegroundOverlay(painter, safeRect, frame, projectedPoints, overlayScale);
    }

    glFlush();
    const QImage image = framebuffer.toImage();
    framebuffer.release();
    glViewport(previousViewport[0], previousViewport[1], previousViewport[2], previousViewport[3]);
    doneCurrent();
    return image;
}

QPointF SceneViewportWidget::scaledPanOffsetForCanvas(const QRectF& canvasRect) const {
    if (galleryCellIndex_ >= 0 || !canvasRect.isValid() || width() <= 0 || height() <= 0) {
        return panOffset_;
    }
    const double scaleX = canvasRect.width() / static_cast<double>(width());
    const double scaleY = canvasRect.height() / static_cast<double>(height());
    return QPointF(panOffset_.x() * scaleX, panOffset_.y() * scaleY);
}

void SceneViewportWidget::renderBackgroundPainter(QPainter& painter, const QRectF& safeRect) {
    painter.save();
    const QRectF fillRect = rect().isValid() ? QRectF(rect()) : safeRect;
    if (displayStyle_.backgroundMode == BackgroundMode::SolidColor) {
        painter.fillRect(fillRect, displayStyle_.backgroundColor);
    } else {
        QLinearGradient gradient(fillRect.bottomLeft(), fillRect.topLeft());
        gradient.setColorAt(0.0, QColor(40, 46, 54));
        gradient.setColorAt(0.42, QColor(23, 28, 34));
        gradient.setColorAt(1.0, QColor(15, 19, 24));
        painter.fillRect(fillRect, gradient);
    }
    painter.restore();
}

void SceneViewportWidget::renderGeometryPainter(QPainter& painter,
                                                const QRectF& safeRect,
                                                const ProjectionFrame& frame,
                                                const std::vector<ProjectedSubnode>& projectedPoints) {
    if (!frame.hasGeometry || guiModel_ == nullptr) {
        return;
    }

    painter.save();
    painter.setRenderHint(QPainter::Antialiasing, true);

    std::unordered_map<int, QPointF> projectedPointMap;
    projectedPointMap.reserve(projectedPoints.size());
    for (const ProjectedSubnode& point : projectedPoints) {
        projectedPointMap[point.id] = point.screenPoint;
    }

    auto projectedEndpoint = [&](int subnodeId, QPointF* screenPointOut, QVector3D* rotatedPointOut = nullptr) {
        return tryScreenPointForSubnode(subnodeId,
                                        safeRect,
                                        frame,
                                        projectedPointMap,
                                        screenPointOut,
                                        nullptr,
                                        rotatedPointOut);
    };

    if (!selectionOnlyActive() && displayOptions_.showGround && groundPlaneDisplay_.enabled) {
        const std::array<QVector3D, 4> corners = groundPlaneCorners(groundPlaneDisplay_.z);
        QPolygonF polygon;
        for (const QVector3D& corner : corners) {
            polygon << projectPoint(corner, safeRect, frame.scale, frame.center);
        }
        painter.setPen(QPen(QColor(178, 193, 205, 145), 1.0, Qt::SolidLine));
        painter.setBrush(QColor(102, 121, 137, 116));
        painter.drawPolygon(polygon);
    }

    if (!selectionOnlyActive() && displayOptions_.showReference && referenceModel_ != nullptr) {
        painter.setPen(QPen(QColor(255, 255, 255, 90), 1.0, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
        for (const auto& element : referenceModel_->elements()) {
            for (const auto& edge : elementEdgePairs(element)) {
                const gt::model::Subnode* subnodeA = referenceModel_->findSubnode(edge.first);
                const gt::model::Subnode* subnodeB = referenceModel_->findSubnode(edge.second);
                if (subnodeA == nullptr || subnodeB == nullptr) {
                    continue;
                }
                if(shapedMember(*referenceModel_,element)) {
                    for(const auto& line:memberLines(*referenceModel_,element))
                        painter.drawLine(projectPoint(line.a,safeRect,frame.scale,frame.center),
                                         projectPoint(line.b,safeRect,frame.scale,frame.center));
                    continue;
                }
                const QPointF a = projectPoint(subnodeA->localCoord, safeRect, frame.scale, frame.center);
                const QPointF b = projectPoint(subnodeB->localCoord, safeRect, frame.scale, frame.center);
                painter.drawLine(a, b);
            }
        }
    }

    if (displayOptions_.showEntities) {
        for (const auto& node : guiModel_->generalizedNodes()) {
            if (!shouldRenderOwnerBySelection(node)) {
                continue;
            }
            const RuntimeNodeTopology& topology = runtimeNodeTopology(node, guiModel_, displayOptions_.showSolidEdges);
            if (!topology.hasRenderableEntity()) {
                continue;
            }

            std::vector<QPointF> projectedMesh;
            projectedMesh.reserve(topology.vertices.size());
            for (const QVector3D& vertex : topology.vertices) {
                projectedMesh.push_back(projectPoint(vertex, safeRect, frame.scale, frame.center));
            }

            const bool highlightedOwner = isOwnerHighlighted(node.id) || isOwnerSelected(node.id);
            const bool ghostedOwner = !highlightedOwner && isOwnerGhostedBySpotlight(node);
            const QColor previewOwnerColor = previewColorForOwner(node.id);
            const bool useRenderableGeometry = displayOptions_.showSolidEdges || usesGeometryEdges(node);
            QColor fillColor = ghostedOwner
                                   ? QColor(150, 155, 162, 26)
                                   : previewOwnerColor.isValid()
                                         ? QColor(previewOwnerColor.red(),
                                                  previewOwnerColor.green(),
                                                  previewOwnerColor.blue(),
                                                  useRenderableGeometry ? 112 : 96)
                                         : (displayStyle_.useDefaultRigidColor
                                                ? (useRenderableGeometry
                                                       ? QColor(46, 209, 209, 122)
                                                       : QColor(209, 214, 219, 87))
                                                : QColor(displayStyle_.rigidColor.red(),
                                                         displayStyle_.rigidColor.green(),
                                                         displayStyle_.rigidColor.blue(),
                                                         std::clamp(static_cast<int>(std::lround(std::clamp(displayStyle_.rigidOpacity,
                                                                                                             0.0,
                                                                                                             1.0)
                                                                                                * 255.0)),
                                                                    0,
                                                                    255)));
            if (!ghostedOwner && !previewOwnerColor.isValid()) fillColor = surfaceTint(fillColor, node.appearance);
            QColor nodalOwnerColor;
            if (tryNodalScalarColorForOwner(node, useRenderableGeometry ? 0.82f : 0.70f, &nodalOwnerColor)) {
                fillColor = nodalOwnerColor;
            }

            if (topology.hasSurface()) {
                painter.setPen(Qt::NoPen);
                painter.setBrush(fillColor);
                for (const auto& face : topology.faces) {
                    if (face[0] < 0 || face[1] < 0 || face[2] < 0
                        || face[0] >= static_cast<int>(projectedMesh.size())
                        || face[1] >= static_cast<int>(projectedMesh.size())
                        || face[2] >= static_cast<int>(projectedMesh.size())) {
                        continue;
                    }
                    QPolygonF polygon;
                    polygon << projectedMesh[static_cast<std::size_t>(face[0])]
                            << projectedMesh[static_cast<std::size_t>(face[1])]
                            << projectedMesh[static_cast<std::size_t>(face[2])];
                    painter.drawPolygon(polygon);
                }
            }

            // 选中时发光的是棱线加视线下的外轮廓，不选中只画棱线。
            std::vector<std::array<int, 2>> glowEdges;
            if (highlightedOwner) {
                glowEdges = selectionGlowEdges(
                    topology, applyInverseViewRotation(QVector3D(0.0f, 1.0f, 0.0f), QVector3D(0.0f, 0.0f, 0.0f)));
            }
            const std::vector<std::array<int, 2>>& lineEdges = highlightedOwner ? glowEdges : topology.edges;
            if (!lineEdges.empty()) {
                if (highlightedOwner) {
                    // 选中只让棱线发光：先画一道宽的半透明光晕，再画亮色细芯线。
                    QColor glowColor = selectedGlowColor();
                    glowColor.setAlpha(isOwnerFlashing(node.id) ? static_cast<int>(61 * flashPulseFactor()) : 61);
                    painter.setPen(QPen(glowColor, 6.2, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
                    painter.setBrush(Qt::NoBrush);
                    for (const auto& edge : glowEdges) {
                        if (edge[0] < 0 || edge[1] < 0
                            || edge[0] >= static_cast<int>(projectedMesh.size())
                            || edge[1] >= static_cast<int>(projectedMesh.size())) {
                            continue;
                        }
                        painter.drawLine(projectedMesh[static_cast<std::size_t>(edge[0])],
                                         projectedMesh[static_cast<std::size_t>(edge[1])]);
                    }
                    painter.setPen(QPen(selectedCoreColor(), 1.8, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
                } else if (previewOwnerColor.isValid()) {
                    painter.setPen(QPen(previewOwnerColor, useRenderableGeometry ? 1.5 : 1.2, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
                } else if (useRenderableGeometry) {
                    painter.setPen(QPen(QColor(18, 92, 98, 165), 1.2, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
                } else {
                    painter.setPen(QPen(QColor(143, 148, 153, 230), 1.0, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
                }
                painter.setBrush(Qt::NoBrush);
                for (const auto& edge : lineEdges) {
                    if (edge[0] < 0 || edge[1] < 0
                        || edge[0] >= static_cast<int>(projectedMesh.size())
                        || edge[1] >= static_cast<int>(projectedMesh.size())) {
                        continue;
                    }
                    painter.drawLine(projectedMesh[static_cast<std::size_t>(edge[0])],
                                     projectedMesh[static_cast<std::size_t>(edge[1])]);
                }
            }
        }
    }

    if (displayOptions_.showMembranes) {
        for (const auto& element : guiModel_->elements()) {
            if (!shouldRenderElementBySelection(element)) {
                continue;
            }
            if (!gt::model::isMembraneElement(element) || element.subnodeIds.size() != 3) {
                continue;
            }
            QPointF a;
            QPointF b;
            QPointF c;
            if (!projectedEndpoint(element.subnodeIds[0], &a)
                || !projectedEndpoint(element.subnodeIds[1], &b)
                || !projectedEndpoint(element.subnodeIds[2], &c)) {
                continue;
            }
            const bool emphasized = isElementSelected(element.id) || isElementHighlighted(element.id);
            QColor fillColor = colorForElement(element);
            fillColor.setAlphaF(displayStyle_.membraneOpacity.value_or(emphasized ? 0.46 : 0.32));
            painter.setPen(Qt::NoPen);
            painter.setBrush(fillColor);
            QPolygonF polygon;
            polygon << a << b << c;
            painter.drawPolygon(polygon);
        }
    }

    const bool largeElementSelection = selectedElementIds_.size() > 300;
    for (const auto& element : guiModel_->elements()) {
        if (!shouldRenderElementBySelection(element)) {
            continue;
        }
        if (gt::model::isMembraneElement(element) && !displayOptions_.showMembranes) {
            continue;
        }
        const auto edges = elementEdgePairs(element);
        if (edges.empty()) {
            continue;
        }
        ElementVisualStyle style = elementVisualStyle(element, displayStyle_);
        style.color = colorForElement(element);
        if (isElementGhostedBySpotlight(element.id)) {
            style.lineWidth = spotlightGhostWidth(style.lineWidth);
        }
        if (largeElementSelection && isElementSelected(element.id)) {
            style.color = QColor(255, 245, 80, 255);
            style.lineWidth = std::max(style.lineWidth, 2.8f);
        }

        const bool emphasized = isElementSelected(element.id) || isElementHighlighted(element.id);
        const bool hasSegmentHighlight =
            std::any_of(edges.begin(),
                        edges.end(),
                        [this, &element, edgeIndex = std::size_t{0}](const auto&) mutable {
                            const bool highlighted = isElementSegmentHighlighted(element.id, edgeIndex);
                            ++edgeIndex;
                            return highlighted;
                        });
        if(shapedMember(*guiModel_,element)) {
            const bool highlighted=emphasized || hasSegmentHighlight;
            painter.setPen(QPen(highlighted?QColor(255,245,80):style.color,
                                style.lineWidth+(highlighted?2.f:0.f),Qt::SolidLine,Qt::RoundCap));
            for(const auto& edge:memberLines(*guiModel_,element))
                painter.drawLine(projectPoint(edge.a,safeRect,frame.scale,frame.center),
                                 projectPoint(edge.b,safeRect,frame.scale,frame.center));
            continue;
        }
        if ((emphasized || hasSegmentHighlight) && !largeElementSelection) {
            // 闪烁高亮用呼吸脉冲光晕；普通选中保持常亮。
            const bool pulsing = isElementHighlighted(element.id) || hasSegmentHighlight;
            const double pulse = pulsing ? flashPulseFactor() : 1.0;
            painter.setPen(QPen(QColor(255, 245, 66, static_cast<int>(132 * pulse)),
                                style.lineWidth
                                    + (style.lineWidth >= 6.0f ? 5.0f : 4.2f)
                                    + static_cast<float>(pulsing ? 2.0 * pulse : 0.0),
                                Qt::SolidLine,
                                Qt::RoundCap,
                                Qt::RoundJoin));
            for (std::size_t edgeIndex = 0; edgeIndex < edges.size(); ++edgeIndex) {
                if (!emphasized && !isElementSegmentHighlighted(element.id, edgeIndex)) {
                    continue;
                }
                const auto& edge = edges[edgeIndex];
                QPointF a;
                QPointF b;
                if (projectedEndpoint(edge.first, &a) && projectedEndpoint(edge.second, &b)) {
                    painter.drawLine(a, b);
                }
            }
        }

        for (const auto& edge : edges) {
            QPointF a;
            QPointF b;
            if (!projectedEndpoint(edge.first, &a) || !projectedEndpoint(edge.second, &b)) {
                continue;
            }
            QColor aColor = style.color;
            QColor bColor = style.color;
            QColor scalarColorValue;
            if (tryNodalScalarColorForSubnode(edge.first, 0.98f, &scalarColorValue)) {
                aColor = scalarColorValue;
            }
            if (tryNodalScalarColorForSubnode(edge.second, 0.98f, &scalarColorValue)) {
                bColor = scalarColorValue;
            }

            QPen pen;
            pen.setWidthF(style.lineWidth);
            pen.setCapStyle(Qt::RoundCap);
            pen.setJoinStyle(Qt::RoundJoin);
            if (aColor == bColor) {
                pen.setColor(aColor);
            } else {
                QLinearGradient lineGradient(a, b);
                lineGradient.setColorAt(0.0, aColor);
                lineGradient.setColorAt(1.0, bColor);
                pen.setBrush(lineGradient);
            }
            painter.setPen(pen);
            painter.drawLine(a, b);

            if (emphasized && !largeElementSelection) {
                painter.setPen(QPen(QColor(255, 255, 250, 245),
                                    std::max(2.1f, style.lineWidth * 0.58f),
                                    Qt::SolidLine,
                                    Qt::RoundCap,
                                    Qt::RoundJoin));
                painter.drawLine(a, b);
            }
        }
    }

    const QColor superColor = superElementVisualColor();
    painter.setBrush(Qt::NoBrush);
    for (const auto& superElement : guiModel_->superElements()) {
        if (!superElement.enabled) {
            continue;
        }
        if (!shouldRenderSuperElementBySelection(superElement)) {
            continue;
        }
        const bool selected = isSuperElementSelected(superElement.id);
        painter.setPen(QPen(selected ? QColor(255, 238, 70, 255) : superColor,
                            selected ? superElementLineWidth() + 2.4f : superElementLineWidth(),
                            Qt::SolidLine,
                            Qt::RoundCap,
                            Qt::RoundJoin));
        for (const auto& edge : superElementEdgePairs(superElement)) {
            QPointF a;
            QPointF b;
            if (projectedEndpoint(edge.first, &a) && projectedEndpoint(edge.second, &b)) {
                painter.drawLine(a, b);
            }
        }
    }

    painter.setBrush(Qt::NoBrush);
    for (const auto& beamElement : guiModel_->beamElements()) {
        if (!beamElement.enabled) {
            continue;
        }
        if (!shouldRenderBeamElementBySelection(beamElement)) {
            continue;
        }
        const bool selected = isBeamElementSelected(beamElement.id);
        QPointF a;
        QPointF b;
        if (!projectedEndpoint(beamElement.startSubnodeId, &a)
            || !projectedEndpoint(beamElement.endSubnodeId, &b)) {
            continue;
        }
        if (isBeamElementFlashing(beamElement.id)) {
            const double pulse = flashPulseFactor();
            painter.setPen(QPen(QColor(255, 245, 66, static_cast<int>(132 * pulse)),
                                lineWidthForBeamElement() + 4.2f + static_cast<float>(2.0 * pulse),
                                Qt::SolidLine,
                                Qt::RoundCap,
                                Qt::RoundJoin));
            painter.drawLine(a, b);
        }
        painter.setPen(QPen(selected ? QColor(255, 238, 70, 255) : colorForBeamElement(beamElement),
                            selected ? lineWidthForBeamElement() + 2.4f : spotlightBeamWidth(beamElement.id),
                            Qt::SolidLine,
                            Qt::RoundCap,
                            Qt::RoundJoin));
        painter.drawLine(a, b);
    }

    auto drawNodePoint = [&](const QPointF& point, const QColor& color, double radius) {
        painter.setPen(QPen(QColor(12, 25, 35, 150), 0.8));
        painter.setBrush(color);
        painter.drawEllipse(point, radius, radius);
    };

    if (shouldRenderSubnodes()) {
        for (const ProjectedSubnode& point : projectedPoints) {
            if (!displayOptions_.showNodes && !isDisplaySubnodeSelected(point.id)) continue;
            if (selectionOnlyActive() && !selectionFilterHasSubnode(point.id)) {
                continue;
            }
            const int ownerId = cachedOwnerIdForSubnode(point.id);
            if (!isDisplaySubnodeSelected(point.id) && isSubnodeGhostedBySpotlight(point.id)) {
                drawNodePoint(point.screenPoint, spotlightGhostNodeColor(), spotlightThinGhosts_ ? 2.0 : 3.0);
                continue;
            }
            const QColor previewSubnodeColor = previewColorForSubnode(point.id);
            QColor pointColor;
            if (isDisplaySubnodeSelected(point.id)) {
                pointColor = selectedCoreColor();
            } else if (spotlightAccentActive()) {
                pointColor = spotlightNodeAccent_;
                QColor halo = spotlightNodeAccent_;
                halo.setAlpha(90);
                drawNodePoint(point.screenPoint, halo, 7.5);
            } else if (previewSubnodeColor.isValid()) {
                pointColor = previewSubnodeColor;
            } else if (isOwnerHighlighted(ownerId)) {
                pointColor = QColor(255, 244, 138);
            } else if (!tryNodalScalarColorForSubnode(point.id, 1.0f, &pointColor)) {
                pointColor = QColor(54, 211, 255);
            }
            if (isDisplaySubnodeSelected(point.id) || isOwnerHighlighted(ownerId)) {
                const double pulse = isOwnerFlashing(ownerId) ? flashPulseFactor() : 1.0;
                drawNodePoint(point.screenPoint,
                              QColor(255, 244, 138, static_cast<int>(85 * pulse)),
                              8.0 + (isOwnerFlashing(ownerId) ? 2.5 * pulse : 0.0));
            }
            drawNodePoint(point.screenPoint, pointColor, 3.8);
        }
    } else {
        for (const auto& node : guiModel_->generalizedNodes()) {
            if (!shouldRenderOwnerBySelection(node)) {
                continue;
            }
            if (!displayOptions_.showNodes && isSingleNode(node)) {
                continue;
            }
            if (runtimeNodeTopology(node, guiModel_, displayOptions_.showSolidEdges).hasRenderableEntity()) {
                continue;
            }
            const QPointF screenPoint = projectPoint(representativePointForNode(node), safeRect, frame.scale, frame.center);
            const QColor previewOwnerColor = previewColorForOwner(node.id);
            QColor pointColor;
            if (isOwnerSelected(node.id)) {
                pointColor = selectedCoreColor();
            } else if (previewOwnerColor.isValid()) {
                pointColor = previewOwnerColor;
            } else if (isOwnerHighlighted(node.id)) {
                pointColor = QColor(255, 244, 138);
            } else if (!tryNodalScalarColorForOwner(node, 0.95f, &pointColor)) {
                pointColor = QColor(54, 211, 255, 242);
            }
            if (isOwnerSelected(node.id) || isOwnerHighlighted(node.id)) {
                drawNodePoint(screenPoint, QColor(255, 244, 138, 85), 8.5);
            }
            drawNodePoint(screenPoint, pointColor, 4.2);
        }
    }

    painter.restore();
}

QPointF SceneViewportWidget::screenPointForRotatedPoint(const QVector3D& rotatedPoint,
                                                        const QRectF& safeRect,
                                                        const ProjectionFrame& frame,
                                                        const QPointF& effectivePanOffset) const {
    return rotatedPointToScreenWithPan(rotatedPoint, safeRect, frame.scale, effectivePanOffset);
}

void SceneViewportWidget::initializeSectionShader() {
    if (sectionShaderTried_) {
        return;
    }
    sectionShaderTried_ = true;

    auto* program = new QOpenGLShaderProgram(this);
    static constexpr const char* kVertexShader = R"(
        varying vec3 vNormal;
        varying vec4 vColor;
        varying vec3 vViewPosition;
        varying vec3 vCableCoord;

        void main() {
            vec4 viewPosition = gl_ModelViewMatrix * gl_Vertex;
            vViewPosition = viewPosition.xyz;
            vNormal = normalize(gl_NormalMatrix * gl_Normal);
            vColor = gl_Color;
            vCableCoord = gl_MultiTexCoord0.xyz;
            gl_Position = gl_ModelViewProjectionMatrix * gl_Vertex;
        }
    )";
    static constexpr const char* kFragmentShader = R"(
        varying vec3 vNormal;
        varying vec4 vColor;
        varying vec3 vViewPosition;
        varying vec3 vCableCoord;

        void main() {
            vec3 n = normalize(vNormal);
            vec3 light0 = normalize(vec3(-0.35, 0.42, 0.84));
            vec3 light1 = normalize(vec3(0.55, -0.20, 0.62));
            vec3 viewDir = vec3(0.0, 0.0, 1.0);
            vec3 half0 = normalize(light0 + viewDir);
            vec3 half1 = normalize(light1 + viewDir);

            float diffuse0 = max(dot(n, light0), 0.0);
            float diffuse1 = max(dot(n, light1), 0.0);
            float rim = pow(1.0 - max(dot(n, viewDir), 0.0), 1.9);
            float spec0 = pow(max(dot(n, half0), 0.0), 42.0) * 1.45;
            float spec1 = pow(max(dot(n, half1), 0.0), 20.0) * 0.78;

            vec3 base = vColor.rgb;
            float cableMask = step(0.5, vCableCoord.z) * step(vCableCoord.z, 1.5);
            float strandPhase = vCableCoord.y * 7.0 + vCableCoord.x * 6.28318530718;
            // Fade only strand detail; material identity is independent of pixel footprint.
            float cableDetail = 1.0 - smoothstep(0.6, 2.4, fwidth(strandPhase));
            float strandWave = sin(strandPhase);
            float secondaryWave = sin(vCableCoord.y * 14.0 - vCableCoord.x * 3.14159265359);
            float groove = smoothstep(0.42, 0.98, strandWave);
            float valley = smoothstep(-0.94, -0.34, -strandWave);
            float fineWire = 0.5 + 0.5 * secondaryWave;
            vec3 lit;
            if (cableMask > 0.5) {
                // Texture LOD must not change the material. Use tinted, bounded
                // highlights so rotating a yellow cable cannot turn it silver.
                float shade = (0.42 + 0.50 * diffuse0 + 0.18 * diffuse1)
                            * (1.0 - cableDetail * (0.22 * valley + 0.04 * fineWire));
                shade += 0.10 * spec0 + 0.055 * spec1 + 0.025 * rim
                       + cableDetail * (0.055 * groove + 0.01 * fineWire);
                float maxChannel = max(max(base.r, base.g), max(base.b, 0.0001));
                lit = base * min(shade, 1.0 / maxChannel);
            } else {
                vec3 coolAmbient = vec3(0.15, 0.17, 0.19);
                // 主光正对观察者一侧：漫反射/高光取适中权重，正面不过曝，应力云图颜色不被冲白。
                lit = base * (coolAmbient + (0.44 * diffuse0 + 0.16 * diffuse1));
                lit += vec3(0.92, 0.96, 0.98) * spec0 * 0.55;
                lit += vec3(0.66, 0.72, 0.76) * spec1 * 0.5;
                lit += vec3(0.32, 0.38, 0.42) * rim;
                vec3 envColor = mix(vec3(0.16, 0.20, 0.28), vec3(0.86, 0.91, 0.99),
                                    clamp(n.y * 0.5 + 0.5, 0.0, 1.0));
                float fresEnv = pow(1.0 - max(dot(n, viewDir), 0.0), 2.5);
                lit += envColor * (0.08 + 0.32 * fresEnv);
            }
            gl_FragColor = vec4(clamp(lit, 0.0, 1.0), 1.0);
        }
    )";

    if (!program->addShaderFromSourceCode(QOpenGLShader::Vertex, kVertexShader)
        || !program->addShaderFromSourceCode(QOpenGLShader::Fragment, kFragmentShader)
        || !program->link()) {
        delete program;
        return;
    }
    sectionShaderProgram_ = program;
}

bool SceneViewportWidget::bindSectionShader(const QRectF& safeRect,
                                            const ProjectionFrame& frame,
                                            const QPointF& effectivePanOffset) {
    Q_UNUSED(frame);
    Q_UNUSED(effectivePanOffset);
    if (sectionShaderProgram_ == nullptr) {
        initializeSectionShader();
    }
    if (sectionShaderProgram_ == nullptr || !sectionShaderProgram_->bind()) {
        return false;
    }

    glMatrixMode(GL_PROJECTION);
    glPushMatrix();
    glLoadIdentity();
    glOrtho(safeRect.left() - 24.0,
            safeRect.right() + 24.0,
            safeRect.bottom() + 24.0,
            safeRect.top() - 24.0,
            -1.0,
            1.0);

    glMatrixMode(GL_MODELVIEW);
    glPushMatrix();
    glLoadIdentity();
    return true;
}

void SceneViewportWidget::releaseSectionShader() {
    glMatrixMode(GL_MODELVIEW);
    glPopMatrix();
    glMatrixMode(GL_PROJECTION);
    glPopMatrix();
    if (sectionShaderProgram_ != nullptr) {
        sectionShaderProgram_->release();
    }
}

void SceneViewportWidget::invalidateSectionGpuCache() {
    sectionGpuCache_ = GpuSectionMeshCache{};
    ++sectionGpuRevision_;
    if (sectionGpuRevision_ <= 0) {
        sectionGpuRevision_ = 1;
    }
}

void SceneViewportWidget::destroySectionGpuResources() {
    membraneSurfaceValid_ = false;
    if (membraneSurfaceBuffer_.isCreated()) {
        membraneSurfaceBuffer_.destroy();
    }
    sectionGpuCache_ = GpuSectionMeshCache{};
    if (sectionVertexArray_.isCreated()) {
        sectionVertexArray_.destroy();
    }
    if (sectionVertexBuffer_.isCreated()) {
        sectionVertexBuffer_.destroy();
    }
    if (sectionIndexBuffer_.isCreated()) {
        sectionIndexBuffer_.destroy();
    }
    if (beamLineCacheBuffer_.isCreated()) {
        beamLineCacheBuffer_.destroy();
    }
    beamLineCacheValid_ = false;
    beamLineCacheRanges_.clear();
}

namespace {
// 真实感光照（片元着色器公用段）：实际截面显示且没有云图时启用，膜/实体着色器与索杆梁截面着色器共用。
// 全部在观察坐标里算（x 右、y 上、z 指向观察者）：
//  - 太阳方向固定在世界坐标（由顶点着色器转到观察坐标传进来），转动模型时明暗跟着模型走；
//  - 环境光取天空/地面两色，金属面再按反射方向取一次，圆管上出现地平线反光带；
//  - transmission > 0 的面（膜）在太阳位于另一侧时透过偏暖的光；
//  - 颜色在线性空间合成，0.6 以下原样输出（朝向太阳的面保持设定的颜色），以上平滑收敛到 1，不硬截断。
constexpr const char* kRealisticLightGlsl = R"(
    vec3 gtSrgbToLinear(vec3 c) { return pow(max(c, vec3(0.0)), vec3(2.2)); }
    vec3 gtLinearToDisplay(vec3 c) {
        const float knee = 0.6;
        vec3 over = max(c - vec3(knee), vec3(0.0)) / (1.0 - knee);
        c = min(c, vec3(knee)) + (1.0 - knee) * over / (vec3(1.0) + over);
        return pow(clamp(c, 0.0, 1.0), vec3(1.0 / 2.2));
    }
    vec3 gtSkyLight(vec3 dir, vec3 up, float blur) {
        float t = smoothstep(-blur, blur, dot(dir, up));
        return mix(vec3(0.13, 0.12, 0.11), vec3(0.30, 0.34, 0.42), t);
    }
    // occlusion：细小凹槽里的遮蔽（1 = 无遮蔽）。天空光和反射按它衰减，太阳直射只衰减一部分。
    vec3 gtRealisticShade(vec3 baseColor, vec3 N, vec3 sun, vec3 up,
                          float metalness, float roughness, float transmission, float occlusion) {
        vec3 V = vec3(0.0, 0.0, 1.0);
        vec3 base = gtSrgbToLinear(baseColor);
        vec3 sunColor = vec3(1.0, 0.96, 0.88) * (0.35 + 0.65 * occlusion);
        float rough = clamp(roughness, 0.0, 1.0);
        float ndl = dot(N, sun);
        vec3 light = sunColor * max(ndl, 0.0)
                   + (gtSkyLight(N, up, 1.0) + vec3(0.08 * max(N.z, 0.0))) * occlusion;
        light += vec3(1.0, 0.93, 0.80) * (transmission * max(-ndl, 0.0));
        vec3 color = base * light * (1.0 - 0.55 * metalness);

        vec3 H = normalize(sun + V);
        float spec = pow(max(dot(N, H), 0.0), mix(120.0, 8.0, rough)) * step(0.0, ndl) * (1.0 - 0.8 * rough);
        color += sunColor * mix(vec3(1.0), base, metalness) * (spec * mix(0.25, 1.6, metalness));

        float fresnel = pow(1.0 - max(N.z, 0.0), 5.0) * (1.0 - rough);
        vec3 f0 = mix(vec3(0.04), base, metalness);
        vec3 reflectance = f0 + (vec3(1.0) - f0) * fresnel;
        color += reflectance * gtSkyLight(reflect(-V, N), up, 0.08 + 0.9 * rough) * occlusion;
        return gtLinearToDisplay(color);
    }

    // u 每增加 1 跨过一根真实外层钢丝。近景逐根起伏，中景保留六条较宽的
    // 螺旋明暗（外观 LOD，不改变钢丝根数/捻距），避免钢丝一淡出就变成光杆。
    // 两层分别按屏幕频率淡出；中景层只在细钢丝消退时接入，避免近景叠加双重沟槽。
    void gtStrandSurface(float u, float wires, inout vec3 N, out float occlusion,
                         out float tone, out float roughness) {
        float footprint = fwidth(u);
        float detail = 1.0 - smoothstep(0.20, 0.48, footprint);
        float coarseU = u * (6.0 / wires);
        float coarseDetail = (1.0 - detail)
                           * (1.0 - smoothstep(0.20, 0.48, fwidth(coarseU)));
        float coarsePhase = 6.28318530718 * coarseU;
        float coarseSlope = sin(coarsePhase);
        float coarseGroove = pow(0.5 + 0.5 * cos(coarsePhase), 6.0);
        float s = 2.0 * fract(u) - 1.0;
        vec3 gradient = vec3(dFdx(u), dFdy(u), 0.0);
        vec3 across = gradient - N * dot(N, gradient);
        float acrossLength = length(across);
        float tilt = acrossLength > 1.0e-9
                   ? 0.94 * s * detail + 0.46 * coarseSlope * coarseDetail : 0.0;
        N = normalize(N * sqrt(max(0.0, 1.0 - tilt * tilt))
                    + across * (tilt / max(acrossLength, 1.0e-9)));
        float s2 = s * s;
        // 六槽层的平均遮蔽接近远景的 0.80，缩放时不会整根忽明忽暗。
        occlusion = mix(0.80, 0.88 - 0.35 * coarseGroove, coarseDetail);
        occlusion = mix(occlusion, 1.0 - 0.85 * s2 * s2 * s2, detail);
        float wire = floor(mod(floor(u) + 0.5, floor(wires + 0.5)));
        tone = 1.0 + detail * 0.08 * (fract(sin(wire * 12.9898 + 4.1) * 43758.5453) - 0.5);
        roughness = mix(0.62, 0.48, coarseDetail);
        roughness = mix(roughness, 0.40, detail);
    }

)";

// 太阳方向（世界坐标，z 向上）：高度角约 43°，默认视角下位于左前上方。太阳再高，平缓的膜面
// 各处受光几乎一样，曲面起伏读不出来。
const QVector3D kRealisticSunWorld = QVector3D(-0.62f, -0.30f, 0.64f).normalized();
} // namespace

bool SceneViewportWidget::realisticLightingActive() const {
    // 云图颜色必须和图例一致，所以有云图时沿用原来的光照。
    return displayOptions_.showActualSections && !nodalScalarStyle_.enabled && !elementScalarStyle_.enabled;
}

void SceneViewportWidget::initializeSectionGpuShader() {
    if (sectionGpuShaderTried_) {
        return;
    }
    sectionGpuShaderTried_ = true;

    auto* program = new QOpenGLShaderProgram(this);
    static constexpr const char* kVertexShader = R"(
        attribute vec3 aBasePosition;
        attribute vec3 aSectionOffset;
        attribute vec3 aNormal;
        attribute vec4 aColor;
        attribute vec2 aSectionCoord;
        attribute vec4 aStress0;
        attribute vec4 aStress1;
        attribute vec4 aRenderFlags;
        attribute vec4 aCableCoord;

        uniform vec3 uCenter;
        uniform vec4 uSafeRect;
        uniform vec2 uCanvasSize;
        uniform vec2 uPan;
        uniform float uScale;
        uniform float uZoom;
        uniform float uYawRad;
        uniform float uPitchRad;
        uniform float uExtent;
        uniform float uMinPixelDiameter;
        uniform float uMaxVisualScale;
        uniform float uMaxAbsStress;
        uniform bool uCustomStressRange;
        uniform bool uStressEnabled;
        uniform vec3 uSunWorld;

        varying vec3 vNormal;
        varying vec4 vColor;
        varying vec4 vCableCoord;
        varying float vStress;
        varying float vUseStress;
        varying float vSelected;
        varying vec3 vSunEye;
        varying vec3 vUpEye;

        vec3 rotateView(vec3 point) {
            vec3 relative = point - uCenter;
            float cy = cos(uYawRad);
            float sy = sin(uYawRad);
            float cp = cos(uPitchRad);
            float sp = sin(uPitchRad);
            vec3 yawed = vec3(relative.x * cy - relative.y * sy,
                              relative.x * sy + relative.y * cy,
                              relative.z);
            return vec3(yawed.x,
                        yawed.y * cp - yawed.z * sp,
                        yawed.y * sp + yawed.z * cp);
        }

        vec3 rotateDirection(vec3 direction) {
            float cy = cos(uYawRad);
            float sy = sin(uYawRad);
            float cp = cos(uPitchRad);
            float sp = sin(uPitchRad);
            vec3 yawed = vec3(direction.x * cy - direction.y * sy,
                              direction.x * sy + direction.y * cy,
                              direction.z);
            return normalize(vec3(yawed.x,
                                  yawed.y * cp - yawed.z * sp,
                                  yawed.y * sp + yawed.z * cp));
        }

        void main() {
            float basePixelDiameter = aRenderFlags.y * uScale * uZoom;
            float visualScale = 1.0;
            if (basePixelDiameter > 1.0e-6) {
                visualScale = clamp(uMinPixelDiameter / basePixelDiameter, 1.0, uMaxVisualScale);
            }
            vec3 worldPosition = aBasePosition + aSectionOffset * visualScale;
            vec3 rotated = rotateView(worldPosition);
            float safeExtent = max(uExtent, 1.0);
            float depth = clamp(rotated.y / safeExtent, -0.95, 0.95);
            float sx = uSafeRect.x + uSafeRect.z * 0.5 + uPan.x + rotated.x * uScale * uZoom;
            float sy = uSafeRect.y + uSafeRect.w * 0.5 + uPan.y - rotated.z * uScale * uZoom;
            float ndcX = (sx / max(uCanvasSize.x, 1.0)) * 2.0 - 1.0;
            float ndcY = 1.0 - (sy / max(uCanvasSize.y, 1.0)) * 2.0;
            gl_Position = vec4(ndcX, ndcY, depth, 1.0);

            // 片元光照在观察坐标里算（x 右、y 上、z 指向观察者）；rotateDirection 给的是 (x 右, 深度, 上)。
            vec3 viewNormal = rotateDirection(aNormal);
            vNormal = vec3(viewNormal.x, viewNormal.z, -viewNormal.y);
            vec3 viewSun = rotateDirection(uSunWorld);
            vSunEye = vec3(viewSun.x, viewSun.z, -viewSun.y);
            vec3 viewUp = rotateDirection(vec3(0.0, 0.0, 1.0));
            vUpEye = vec3(viewUp.x, viewUp.z, -viewUp.y);
            vColor = aColor;
            vCableCoord = aCableCoord;
            vUseStress =(uStressEnabled && aRenderFlags.x > 0.5 && (uCustomStressRange || uMaxAbsStress > 1.0e-12)) ? 1.0 : 0.0;
            vSelected = aRenderFlags.w;
            if (aRenderFlags.x > 1.5) {
                float station = clamp(aRenderFlags.z, 0.0, 1.0);
                float my = mix(aStress0.y, aStress1.y, station);
                float mz = mix(aStress0.z, aStress1.z, station);
                float axialStress = aStress0.x / max(aStress0.w, 1.0e-18);
                vStress = (axialStress + my * aSectionCoord.y / max(aStress1.w, 1.0e-18)
                                      - mz * aSectionCoord.x / max(aStress1.x, 1.0e-18)) * 1.0e-6;
            } else {
                vStress = aStress0.x;
            }
        }
    )";
    static constexpr const char* kFragmentShader = R"(
        varying vec3 vNormal;
        varying vec4 vColor;
        varying vec4 vCableCoord;
        varying float vStress;
        varying float vUseStress;
        varying float vSelected;
        varying vec3 vSunEye;
        varying vec3 vUpEye;

        uniform float uMaxAbsStress;
        uniform bool uCustomStressRange;
        uniform float uRealistic;

        uniform vec2 uStressRange;

        vec3 stressColor(float value) {
            float t = uCustomStressRange
                ? 2.0 * clamp((value - uStressRange.x) / max(uStressRange.y - uStressRange.x, 1.0e-30), 0.0, 1.0) - 1.0
                : clamp(value / max(uMaxAbsStress, 1.0e-12), -1.0, 1.0);
            vec3 c0 = vec3(0.0, 0.0, 180.0) / 255.0;
            vec3 c1 = vec3(0.0, 82.0, 255.0) / 255.0;
            vec3 c2 = vec3(0.0, 205.0, 255.0) / 255.0;
            vec3 c3 = vec3(38.0, 190.0, 82.0) / 255.0;
            vec3 c4 = vec3(245.0, 235.0, 48.0) / 255.0;
            vec3 c5 = vec3(255.0, 138.0, 20.0) / 255.0;
            vec3 c6 = vec3(220.0, 0.0, 0.0) / 255.0;
            if (t <= -0.66) return mix(c0, c1, (t + 1.0) / 0.34);
            if (t <= -0.33) return mix(c1, c2, (t + 0.66) / 0.33);
            if (t <= 0.0) return mix(c2, c3, (t + 0.33) / 0.33);
            if (t <= 0.33) return mix(c3, c4, t / 0.33);
            if (t <= 0.66) return mix(c4, c5, (t - 0.33) / 0.33);
            return mix(c5, c6, (t - 0.66) / 0.34);
        }

        void main() {
            vec3 n = normalize(vNormal);
            vec3 light0 = normalize(vec3(-0.35, 0.42, 0.84));
            vec3 light1 = normalize(vec3(0.55, -0.20, 0.62));
            vec3 viewDir = vec3(0.0, 0.0, 1.0);
            vec3 half0 = normalize(light0 + viewDir);
            vec3 half1 = normalize(light1 + viewDir);

            float diffuse0 = max(dot(n, light0), 0.0);
            float diffuse1 = max(dot(n, light1), 0.0);
            float rim = pow(1.0 - max(dot(n, viewDir), 0.0), 1.9);
            float spec0 = pow(max(dot(n, half0), 0.0), 42.0) * 1.45;
            float spec1 = pow(max(dot(n, half1), 0.0), 20.0) * 0.78;

            vec3 base = mix(vColor.rgb, stressColor(vStress), vUseStress);
            base = mix(base, clamp(base + vec3(0.11, 0.09, 0.04), 0.0, 1.0), vSelected);
            float cableMask = step(0.5, vCableCoord.z) * step(vCableCoord.z, 1.5);
            float strandPhase = vCableCoord.y * 7.0 + vCableCoord.x * 6.28318530718;
            float cableDetail = (1.0 - vUseStress)
                              * (1.0 - smoothstep(0.6, 2.4, fwidth(strandPhase)));
            float strandWave = sin(strandPhase);
            float secondaryWave = sin(vCableCoord.y * 14.0 - vCableCoord.x * 3.14159265359);
            float groove = smoothstep(0.42, 0.98, strandWave);
            float valley = smoothstep(-0.94, -0.34, -strandWave);
            float fineWire = 0.5 + 0.5 * secondaryWave;
            vec3 lit;
            if (uRealistic > 0.5) {
                // 索：镀锌钢绞线，外层钢丝逐根起伏（端面 w = 0，不画钢丝）；杆、梁：更亮更光滑的钢材。
                if (cableMask > 0.5 && vCableCoord.w > 0.5) {
                    float occlusion;
                    float tone;
                    float strandRoughness;
                    gtStrandSurface(vCableCoord.w * (vCableCoord.y / 6.28318530718 + vCableCoord.x),
                                    vCableCoord.w, n, occlusion, tone, strandRoughness);
                    lit = gtRealisticShade(base * tone, n, normalize(vSunEye), normalize(vUpEye),
                                           0.80, strandRoughness, 0.0, occlusion);
                } else {
                    bool cable = cableMask > 0.5;
                    lit = gtRealisticShade(base, n, normalize(vSunEye), normalize(vUpEye),
                                           cable ? 0.80 : 0.75, cable ? 0.62 : 0.38, 0.0, cable ? 0.8 : 1.0);
                }
            } else if (cableMask > 0.5) {
                // Texture LOD must not change the material. Use tinted, bounded
                // highlights so rotating a yellow cable cannot turn it silver.
                float shade = (0.42 + 0.50 * diffuse0 + 0.18 * diffuse1)
                            * (1.0 - cableDetail * (0.22 * valley + 0.04 * fineWire));
                shade += 0.10 * spec0 + 0.055 * spec1 + 0.025 * rim
                       + cableDetail * (0.055 * groove + 0.01 * fineWire);
                float maxChannel = max(max(base.r, base.g), max(base.b, 0.0001));
                lit = base * min(shade, 1.0 / maxChannel);
            } else {
                vec3 coolAmbient = vec3(0.15, 0.17, 0.19);
                // 主光正对观察者一侧：漫反射/高光取适中权重，正面不过曝，应力云图颜色不被冲白。
                lit = base * (coolAmbient + (0.44 * diffuse0 + 0.16 * diffuse1));
                lit += vec3(0.92, 0.96, 0.98) * spec0 * 0.55;
                lit += vec3(0.66, 0.72, 0.76) * spec1 * 0.5;
                lit += vec3(0.32, 0.38, 0.42) * rim;
                vec3 envColor = mix(vec3(0.16, 0.20, 0.28), vec3(0.86, 0.91, 0.99),
                                    clamp(n.y * 0.5 + 0.5, 0.0, 1.0));
                float fresEnv = pow(1.0 - max(dot(n, viewDir), 0.0), 2.5);
                lit += envColor * (0.08 + 0.32 * fresEnv);
            }
            gl_FragColor = vec4(clamp(lit, 0.0, 1.0), 1.0);
        }
    )";

    if (!program->addShaderFromSourceCode(QOpenGLShader::Vertex, kVertexShader)
        || !program->addShaderFromSourceCode(QOpenGLShader::Fragment,
                                             QString::fromUtf8(kRealisticLightGlsl)
                                                 + QString::fromUtf8(kFragmentShader))
        || !program->link()) {
        delete program;
        sectionGpuSupported_ = false;
        return;
    }
    sectionGpuShaderProgram_ = program;
}

// —— 现代 GL 场景渲染（方案B）——
// 世界坐标 + 颜色的批量渲染。三个着色器共用同一投影公式（与 CPU 投影/深度一致，见
// initializeSceneBatchShader 内注释与 [[modern-opengl-rewrite]] 深度符号坑）：
//  - 三角面：位置+颜色直画；
//  - 线：顶点着色器把每段扩成屏幕像素宽的三角带（不依赖 glLineWidth）；
//  - 点：扩成屏幕像素大小的四边形（不依赖 glPointSize）。核心模式弃了这两个固定管线特性。
namespace {
// SceneLineVertex 定义已移到头文件（缓存与绘制共用）。
// 点扩展顶点：中心世界坐标 + 角号(±1,±1) + 颜色。
struct ScenePointVertex {
    float position[3];
    float corner[2];
    float color[4];
};

// 共用 GLSL：视图旋转 + 世界→屏幕像素投影（与 CPU applyViewRotation/rotatedPointToScreen/
// normalizedDepth 一致；depth 用 +rotated.y 因旧路径经 glOrtho 取负）。
constexpr const char* kSceneProjectGlsl = R"(
    uniform vec3 uCenter;
    uniform vec4 uSafeRect;
    uniform vec2 uCanvasSize;
    uniform vec2 uPan;
    uniform float uScale;
    uniform float uZoom;
    uniform float uYawRad;
    uniform float uPitchRad;
    uniform float uExtent;
    uniform float uDepthBias;
    uniform float uScreenSpace; // >0.5：aPosition.xy 已是屏幕像素、aPosition.z 是深度（背景/箭头等）
    vec3 rotateView(vec3 point) {
        vec3 relative = point - uCenter;
        float cy = cos(uYawRad); float sy = sin(uYawRad);
        float cp = cos(uPitchRad); float sp = sin(uPitchRad);
        vec3 yawed = vec3(relative.x * cy - relative.y * sy,
                          relative.x * sy + relative.y * cy, relative.z);
        return vec3(yawed.x, yawed.y * cp - yawed.z * sp, yawed.y * sp + yawed.z * cp);
    }
    // 世界方向 → 观察坐标（x 右、y 上、z 指向观察者）。rotateView 的结果是 (x 右, 深度, 上)，
    // 深度越大越远，所以指向观察者是 -深度；光照一律在观察坐标里算。
    vec3 eyeNormal(vec3 direction) {
        vec3 r = rotateView(uCenter + direction);
        return vec3(r.x, r.z, -r.y);
    }
    vec2 projectPixel(vec3 world, out float depth) {
        if (uScreenSpace > 0.5) {
            // 屏幕空间：world.z 为旧路径传给 glVertex 的深度，经 glOrtho 取负 → NDC z=-world.z。
            depth = -world.z;
            return world.xy;
        }
        vec3 r = rotateView(world);
        float safeExtent = max(uExtent, 1.0);
        depth = clamp(r.y / safeExtent, -0.95, 0.95) - uDepthBias;
        float sx = uSafeRect.x + uSafeRect.z * 0.5 + uPan.x + r.x * uScale * uZoom;
        float sy = uSafeRect.y + uSafeRect.w * 0.5 + uPan.y - r.z * uScale * uZoom;
        return vec2(sx, sy);
    }
    vec4 pixelToClip(vec2 px, float depth) {
        float ndcX = (px.x / max(uCanvasSize.x, 1.0)) * 2.0 - 1.0;
        float ndcY = 1.0 - (px.y / max(uCanvasSize.y, 1.0)) * 2.0;
        return vec4(ndcX, ndcY, depth, 1.0);
    }
)";

QString makeSceneShader(const char* body) {
    return QString::fromUtf8(kSceneProjectGlsl) + QString::fromUtf8(body);
}
} // namespace

void SceneViewportWidget::initializeSceneBatchShader() {
    if (sceneBatchShaderTried_) {
        return;
    }
    sceneBatchShaderTried_ = true;

    const auto buildProgram = [this](const QString& vertexSrc,
                                     const QString& fragmentSrc) -> QOpenGLShaderProgram* {
        auto* program = new QOpenGLShaderProgram(this);
        if (!program->addShaderFromSourceCode(QOpenGLShader::Vertex, vertexSrc)
            || !program->addShaderFromSourceCode(QOpenGLShader::Fragment, fragmentSrc)
            || !program->link()) {
            delete program;
            return nullptr;
        }
        return program;
    };

    // 三角面着色器：位置 + 颜色。
    sceneBatchShaderProgram_ = buildProgram(
        makeSceneShader(R"(
            attribute vec3 aPosition;
            attribute vec4 aColor;
            varying vec4 vColor;
            void main() {
                float depth;
                vec2 px = projectPixel(aPosition, depth);
                gl_Position = pixelToClip(px, depth);
                vColor = aColor;
            }
        )"),
        QStringLiteral("varying vec4 vColor;\n"
                       "void main() { gl_FragColor = vColor; }\n"));

    // 逐像素光照三角面着色器：法线随相机旋转，片元做 Blinn-Phong + 环境 + 菲涅尔边缘光。
    // 金属度 uMetalness（杆高/索中/膜低/刚体中）、粗糙度 uRoughness 控制高光强度与锐度。
    sceneLitShaderProgram_ = buildProgram(
        makeSceneShader(R"(
            attribute vec3 aPosition;
            attribute vec3 aNormal;
            attribute vec4 aColor;
            uniform vec3 uSunWorld;
            varying vec4 vColor;
            varying vec3 vViewNormal;
            varying vec3 vSunEye;
            varying vec3 vUpEye;
            void main() {
                float depth;
                vec2 px = projectPixel(aPosition, depth);
                gl_Position = pixelToClip(px, depth);
                vViewNormal = eyeNormal(aNormal);
                vSunEye = eyeNormal(uSunWorld);
                vUpEye = eyeNormal(vec3(0.0, 0.0, 1.0));
                vColor = aColor;
            }
        )"),
        QString::fromUtf8(kRealisticLightGlsl) + QStringLiteral(R"(
            varying vec4 vColor;
            varying vec3 vViewNormal;
            varying vec3 vSunEye;
            varying vec3 vUpEye;
            uniform float uMetalness;
            uniform float uRoughness;
            uniform float uRealistic;
            uniform float uTransmission;
            uniform float uOpacity;
            void main() {
                // 零法向（退化三角形）按正对观察者处理：normalize(0) 是 NaN，会把整块画成黑色。
                vec3 N = dot(vViewNormal, vViewNormal) > 0.0 ? normalize(vViewNormal) : vec3(0.0, 0.0, 1.0);
                // 观察坐标（x 右、y 上、z 指向观察者），与截面着色器一致的“摄影棚”光照：主光左上前方。
                vec3 V = vec3(0.0, 0.0, 1.0);
                if (N.z < 0.0) { N = -N; }              // 双面：法线朝观察者
                if (uRealistic > 0.5) {
                    // 真实感光照：N 已朝向观察者，太阳在面的另一侧时由 uTransmission 决定透过多少。
                    gl_FragColor = vec4(gtRealisticShade(vColor.rgb, N, normalize(vSunEye), normalize(vUpEye),
                                                         uMetalness, uRoughness, uTransmission, 1.0), vColor.a * uOpacity);
                    return;
                }
                vec3 L0 = normalize(vec3(-0.35, 0.42, 0.84));
                vec3 L1 = normalize(vec3(0.55, -0.20, 0.62));
                float diff0 = max(dot(N, L0), 0.0);
                float diff1 = max(dot(N, L1), 0.0);
                float specPow = mix(10.0, 90.0, 1.0 - clamp(uRoughness, 0.0, 1.0));
                vec3 H0 = normalize(L0 + V);
                vec3 H1 = normalize(L1 + V);
                float spec0 = pow(max(dot(N, H0), 0.0), specPow);
                float spec1 = pow(max(dot(N, H1), 0.0), specPow * 0.5) * 0.6;
                float fres = pow(1.0 - max(dot(N, V), 0.0), 3.0);     // 边缘菲涅尔
                float env = 0.5 + 0.5 * N.y;                          // 顶部略亮的环境梯度
                vec3 base = vColor.rgb;
                float rough = clamp(uRoughness, 0.0, 1.0);
                vec3 ambient = base * (0.18 + 0.10 * env);
                vec3 diffuse = base * (0.62 * diff0 + 0.20 * diff1);
                // 金属高光取基色调，非金属取白色；粗糙度越大高光越弱越散（织物→柔和）。
                vec3 specTint = mix(vec3(1.0), base, uMetalness);
                float specStrength = mix(0.16, 0.75, uMetalness) * (1.0 - 0.84 * rough);
                vec3 specular = specTint * (spec0 + spec1) * specStrength;
                vec3 rim = mix(vec3(0.35, 0.42, 0.5), base, uMetalness) * fres
                           * (0.18 + 0.38 * uMetalness) * (1.0 - 0.70 * rough);
                vec3 lit = ambient + diffuse * (1.0 - 0.25 * uMetalness) + specular + rim;
                gl_FragColor = vec4(clamp(lit, 0.0, 1.0), vColor.a * uOpacity);
            }
        )"));

    // 线着色器：每段扩成屏幕像素宽的三角带，边缘按 ~1px 羽化做抗锯齿。
    sceneLineShaderProgram_ = buildProgram(
        makeSceneShader(R"(
            attribute vec3 aPosA;
            attribute vec3 aPosB;
            attribute vec4 aColor;
            attribute float aEndFlag;
            attribute float aSide;
            uniform float uHalfWidth;
            varying vec4 vColor;
            varying float vSide;
            void main() {
                float dA; vec2 pA = projectPixel(aPosA, dA);
                float dB; vec2 pB = projectPixel(aPosB, dB);
                vec2 seg = pB - pA;
                float len = length(seg);
                vec2 dir = len > 1.0e-5 ? seg / len : vec2(1.0, 0.0);
                vec2 perp = vec2(-dir.y, dir.x); // A→B 统一方向，四角一致
                bool atB = aEndFlag > 0.5;
                vec2 base = atB ? pB : pA;
                float depth = atB ? dB : dA;
                vec2 px = base + perp * (uHalfWidth * aSide);
                gl_Position = pixelToClip(px, depth);
                vColor = aColor;
                vSide = aSide; // 物理侧号沿边恒定 → AA 均匀
            }
        )"),
        QStringLiteral("varying vec4 vColor;\n"
                       "varying float vSide;\n"
                       "uniform float uHalfWidth;\n"
                       "void main() {\n"
                       "    float alpha = clamp((1.0 - abs(vSide)) * uHalfWidth, 0.0, 1.0);\n"
                       "    gl_FragColor = vec4(vColor.rgb, vColor.a * alpha);\n"
                       "}\n"));

    // 点着色器：扩成屏幕像素大小的四边形，圆形柔化边。
    scenePointShaderProgram_ = buildProgram(
        makeSceneShader(R"(
            attribute vec3 aPosition;
            attribute vec2 aCorner;
            attribute vec4 aColor;
            uniform float uHalfSize;
            varying vec4 vColor;
            varying vec2 vCorner;
            void main() {
                float d; vec2 center = projectPixel(aPosition, d);
                vec2 px = center + aCorner * uHalfSize;
                gl_Position = pixelToClip(px, d);
                vColor = aColor;
                vCorner = aCorner;
            }
        )"),
        QStringLiteral("varying vec4 vColor;\n"
                       "varying vec2 vCorner;\n"
                       "uniform float uHalfSize;\n"
                       "void main() {\n"
                       "    float r = length(vCorner);\n"
                       "    float alpha = clamp((1.0 - r) * uHalfSize, 0.0, 1.0);\n"
                       "    gl_FragColor = vec4(vColor.rgb, vColor.a * alpha);\n"
                       "}\n"));

    if (sceneBatchShaderProgram_ == nullptr || sceneLitShaderProgram_ == nullptr
        || sceneLineShaderProgram_ == nullptr || scenePointShaderProgram_ == nullptr) {
        return;
    }
    if (!sceneBatchVertexArray_.isCreated()) {
        sceneBatchVertexArray_.create();
    }
    if (!sceneBatchVertexBuffer_.isCreated()) {
        sceneBatchVertexBuffer_.create();
        sceneBatchVertexBuffer_.setUsagePattern(QOpenGLBuffer::DynamicDraw);
    }
}

void SceneViewportWidget::setSceneProjectionUniforms(QOpenGLShaderProgram* program,
                                                     const QRectF& safeRect,
                                                     const ProjectionFrame& frame,
                                                     const QPointF& effectivePanOffset,
                                                     float depthBias,
                                                     bool screenSpace) {
    const float yawRad = yawDeg_ * static_cast<float>(3.14159265358979323846 / 180.0);
    const float pitchRad = pitchDeg_ * static_cast<float>(3.14159265358979323846 / 180.0);
    const double canvasW = sceneRenderCanvasSize_.width() > 0.0 ? sceneRenderCanvasSize_.width()
                                                                : std::max(1, width());
    const double canvasH = sceneRenderCanvasSize_.height() > 0.0 ? sceneRenderCanvasSize_.height()
                                                                 : std::max(1, height());
    program->setUniformValue("uCenter", frame.center);
    program->setUniformValue("uSafeRect", QVector4D(static_cast<float>(safeRect.left()),
                                                    static_cast<float>(safeRect.top()),
                                                    static_cast<float>(safeRect.width()),
                                                    static_cast<float>(safeRect.height())));
    program->setUniformValue("uCanvasSize", QVector2D(static_cast<float>(canvasW),
                                                      static_cast<float>(canvasH)));
    program->setUniformValue("uPan", QVector2D(static_cast<float>(effectivePanOffset.x()),
                                               static_cast<float>(effectivePanOffset.y())));
    program->setUniformValue("uScale", frame.scale);
    program->setUniformValue("uZoom", zoomScale_);
    program->setUniformValue("uYawRad", yawRad);
    program->setUniformValue("uPitchRad", pitchRad);
    program->setUniformValue("uExtent", frame.extent);
    program->setUniformValue("uDepthBias", depthBias);
    program->setUniformValue("uScreenSpace", screenSpace ? 1.0f : 0.0f);
}

void SceneViewportWidget::expandLineBatch(const std::vector<SceneBatchVertex>& vertices,
                                          std::vector<SceneLineVertex>& out) {
    out.clear();
    if (vertices.size() < 2) {
        return;
    }
    out.reserve((vertices.size() / 2) * 6);
    // 每段(A,B)扩成四角：着色器从 A→B 统一方向算法向；endFlag 选端点、side 选物理侧(±1)。
    const auto make = [](const SceneBatchVertex& a, const SceneBatchVertex& b,
                         float endFlag, float side) {
        const SceneBatchVertex& self = endFlag > 0.5f ? b : a;
        SceneLineVertex v;
        v.posA[0] = a.position[0]; v.posA[1] = a.position[1]; v.posA[2] = a.position[2];
        v.posB[0] = b.position[0]; v.posB[1] = b.position[1]; v.posB[2] = b.position[2];
        v.color[0] = self.color[0]; v.color[1] = self.color[1]; v.color[2] = self.color[2]; v.color[3] = self.color[3];
        v.endFlag = endFlag;
        v.side = side;
        return v;
    };
    for (std::size_t i = 0; i + 1 < vertices.size(); i += 2) {
        const SceneBatchVertex& a = vertices[i];
        const SceneBatchVertex& b = vertices[i + 1];
        const SceneLineVertex aPos = make(a, b, 0.0f, 1.0f);
        const SceneLineVertex aNeg = make(a, b, 0.0f, -1.0f);
        const SceneLineVertex bPos = make(a, b, 1.0f, 1.0f);
        const SceneLineVertex bNeg = make(a, b, 1.0f, -1.0f);
        out.push_back(aPos); out.push_back(aNeg); out.push_back(bNeg);
        out.push_back(aPos); out.push_back(bNeg); out.push_back(bPos);
    }
}

void SceneViewportWidget::drawSceneLitBatch(const QRectF& safeRect,
                                            const ProjectionFrame& frame,
                                            const QPointF& effectivePanOffset,
                                            float depthBias,
                                            const std::vector<SceneLitVertex>& vertices,
                                            float metalness,
                                            float roughness,
                                            QOpenGLBuffer* cachedBuffer,
                                            bool upload,
                                            float transmission,
                                            float opacity) {
    if (sceneLitShaderProgram_ == nullptr || vertices.empty() || !sceneLitShaderProgram_->bind()) {
        return;
    }
    setSceneProjectionUniforms(sceneLitShaderProgram_, safeRect, frame, effectivePanOffset, depthBias, false);
    sceneLitShaderProgram_->setUniformValue("uMetalness", metalness);
    sceneLitShaderProgram_->setUniformValue("uRoughness", roughness);
    sceneLitShaderProgram_->setUniformValue("uRealistic", realisticLightingActive() ? 1.0f : 0.0f);
    sceneLitShaderProgram_->setUniformValue("uTransmission", transmission);
    sceneLitShaderProgram_->setUniformValue("uOpacity", opacity);
    sceneLitShaderProgram_->setUniformValue("uSunWorld", kRealisticSunWorld);
    if (sceneBatchVertexArray_.isCreated()) {
        sceneBatchVertexArray_.bind();
    }
    QOpenGLBuffer& buffer = cachedBuffer != nullptr ? *cachedBuffer : sceneBatchVertexBuffer_;
    buffer.bind();
    if (cachedBuffer == nullptr || upload) {
        buffer.allocate(vertices.data(), static_cast<int>(vertices.size() * sizeof(SceneLitVertex)));
    }
    const int stride = static_cast<int>(sizeof(SceneLitVertex));
    const int posLoc = sceneLitShaderProgram_->attributeLocation("aPosition");
    const int normLoc = sceneLitShaderProgram_->attributeLocation("aNormal");
    const int colLoc = sceneLitShaderProgram_->attributeLocation("aColor");
    if (posLoc >= 0) {
        sceneLitShaderProgram_->enableAttributeArray(posLoc);
        sceneLitShaderProgram_->setAttributeBuffer(
            posLoc, GL_FLOAT, static_cast<int>(offsetof(SceneLitVertex, position)), 3, stride);
    }
    if (normLoc >= 0) {
        sceneLitShaderProgram_->enableAttributeArray(normLoc);
        sceneLitShaderProgram_->setAttributeBuffer(
            normLoc, GL_FLOAT, static_cast<int>(offsetof(SceneLitVertex, normal)), 3, stride);
    }
    if (colLoc >= 0) {
        sceneLitShaderProgram_->enableAttributeArray(colLoc);
        sceneLitShaderProgram_->setAttributeBuffer(
            colLoc, GL_FLOAT, static_cast<int>(offsetof(SceneLitVertex, color)), 4, stride);
    }
    glDrawArrays(GL_TRIANGLES, 0, static_cast<int>(vertices.size()));
    for (int loc : {posLoc, normLoc, colLoc}) {
        if (loc >= 0) {
            sceneLitShaderProgram_->disableAttributeArray(loc);
        }
    }
    buffer.release();
    if (sceneBatchVertexArray_.isCreated()) {
        sceneBatchVertexArray_.release();
    }
    sceneLitShaderProgram_->release();
}

void SceneViewportWidget::drawSceneLitIndexed(const QRectF& safeRect,
                                              const ProjectionFrame& frame,
                                              const QPointF& effectivePanOffset,
                                              QOpenGLBuffer& vertices,
                                              QOpenGLBuffer& indices,
                                              const std::vector<std::pair<int, int>>& runs,
                                              float metalness,
                                              float roughness) {
    if (sceneLitShaderProgram_ == nullptr || runs.empty() || !vertices.isCreated() || !indices.isCreated()
        || !sceneLitShaderProgram_->bind()) {
        return;
    }
    setSceneProjectionUniforms(sceneLitShaderProgram_, safeRect, frame, effectivePanOffset, 0.0f, false);
    sceneLitShaderProgram_->setUniformValue("uMetalness", metalness);
    sceneLitShaderProgram_->setUniformValue("uRoughness", roughness);
    sceneLitShaderProgram_->setUniformValue("uRealistic", realisticLightingActive() ? 1.0f : 0.0f);
    sceneLitShaderProgram_->setUniformValue("uTransmission", 0.0f);
    sceneLitShaderProgram_->setUniformValue("uOpacity", 1.0f);
    sceneLitShaderProgram_->setUniformValue("uSunWorld", kRealisticSunWorld);
    if (sceneBatchVertexArray_.isCreated()) {
        sceneBatchVertexArray_.bind();
    }
    vertices.bind();
    indices.bind();
    const int stride = static_cast<int>(sizeof(SceneLitVertex));
    const int posLoc = sceneLitShaderProgram_->attributeLocation("aPosition");
    const int normLoc = sceneLitShaderProgram_->attributeLocation("aNormal");
    const int colLoc = sceneLitShaderProgram_->attributeLocation("aColor");
    if (posLoc >= 0) {
        sceneLitShaderProgram_->enableAttributeArray(posLoc);
        sceneLitShaderProgram_->setAttributeBuffer(
            posLoc, GL_FLOAT, static_cast<int>(offsetof(SceneLitVertex, position)), 3, stride);
    }
    if (normLoc >= 0) {
        sceneLitShaderProgram_->enableAttributeArray(normLoc);
        sceneLitShaderProgram_->setAttributeBuffer(
            normLoc, GL_FLOAT, static_cast<int>(offsetof(SceneLitVertex, normal)), 3, stride);
    }
    if (colLoc >= 0) {
        sceneLitShaderProgram_->enableAttributeArray(colLoc);
        sceneLitShaderProgram_->setAttributeBuffer(
            colLoc, GL_FLOAT, static_cast<int>(offsetof(SceneLitVertex, color)), 4, stride);
    }
    for (const auto& [first, count] : runs) {
        glDrawElements(GL_TRIANGLES, count, GL_UNSIGNED_INT,
                       reinterpret_cast<const void*>(static_cast<std::uintptr_t>(first) * sizeof(GLuint)));
    }
    for (int loc : {posLoc, normLoc, colLoc}) {
        if (loc >= 0) {
            sceneLitShaderProgram_->disableAttributeArray(loc);
        }
    }
    indices.release();
    vertices.release();
    if (sceneBatchVertexArray_.isCreated()) {
        sceneBatchVertexArray_.release();
    }
    sceneLitShaderProgram_->release();
}

// 由缓存画出的刚体（选中/悬停的虽在缓存里，也交给逐帧路径画）。
bool SceneViewportWidget::rigidBodyCachedOwner(int ownerId) const {
    return rigidBodyGpu_->valid && rigidBodyGpu_->ownerIds.count(ownerId) > 0 && !isOwnerHighlighted(ownerId)
           && !isOwnerSelected(ownerId);
}

quint64 SceneViewportWidget::computeRigidBodyCacheSignature() const {
    // 与相机无关的输入：模型与其重建计数、标量/显示修订、显示开关与刚体样式，
    // 以及每个刚体的网格规模与分组预览色。选中/悬停不在内：画时跳过那几个刚体即可。
    quint64 h = 1469598103934665603ULL;
    const auto mix = [&h](quint64 v) {
        h ^= v;
        h *= 1099511628211ULL;
    };
    const auto mixColor = [&mix](const QColor& c) { mix(c.isValid() ? static_cast<quint64>(c.rgba()) + 1 : 0); };
    // 不含 sectionGpuRevision_：悬停/选中也会推进它。云图配色变化由 refreshScalarColorRange 直接作废缓存。
    mix(reinterpret_cast<quintptr>(guiModel_));
    mix(modelCacheBuildId_);
    mix((displayOptions_.showActualSections ? 1u : 0u) | (displayOptions_.showSolidEdges ? 2u : 0u)
        | (nodalScalarStyle_.enabled ? 4u : 0u) | (displayStyle_.useDefaultRigidColor ? 8u : 0u));
    mixColor(displayStyle_.rigidColor);
    mix(static_cast<quint64>(std::llround(displayStyle_.rigidOpacity * 1000.0)));
    if (guiModel_ != nullptr) {
        for (const auto& node : guiModel_->generalizedNodes()) {
            if (!shouldRenderOwnerBySelection(node)) {
                continue;
            }
            mix(static_cast<quint64>(static_cast<unsigned int>(node.id)));
            mix(node.meshFaces.size() * 1000003ULL + node.meshVertices.size());
            mixColor(previewColorForOwner(node.id));
        }
    }
    return h;
}

void SceneViewportWidget::ensureRigidBodyCache() {
    RigidBodyGpuCache& cache = *rigidBodyGpu_;
    const quint64 signature = computeRigidBodyCacheSignature();
    if (cache.valid && cache.signature == signature) {
        return;
    }
    cache.ownerIds.clear();
    const auto colorOf = [](const QColor& c, float* out) {
        out[0] = static_cast<float>(c.redF());
        out[1] = static_cast<float>(c.greenF());
        out[2] = static_cast<float>(c.blueF());
        out[3] = static_cast<float>(c.alphaF());
    };
    struct CornerKey {
        int index;
        float nx, ny, nz;
        bool operator==(const CornerKey& o) const {
            return index == o.index && nx == o.nx && ny == o.ny && nz == o.nz;
        }
    };
    struct CornerKeyHash {
        std::size_t operator()(const CornerKey& k) const {
            std::size_t h = std::hash<int>{}(k.index);
            for (float f : {k.nx, k.ny, k.nz}) {
                h = h * 1099511628211ULL ^ std::hash<float>{}(f);
            }
            return h;
        }
    };
    std::array<std::vector<SceneLitVertex>, 2> vertices;
    std::array<std::vector<GLuint>, 2> indices;
    std::map<int, std::vector<SceneBatchVertex>> edgesByWidth;
    std::map<int, std::vector<RigidBodyGpuCache::OwnerRun>> edgeRunsByWidth; // 单位：线段端点
    cache.surfaceRuns = {};
    const bool actual = displayOptions_.showActualSections;
    if (guiModel_ != nullptr && displayOptions_.showEntities) {
        std::unordered_map<CornerKey, GLuint, CornerKeyHash> corners;
        std::vector<QColor> vertexColors;
        for (const auto& node : guiModel_->generalizedNodes()) {
            if (!shouldRenderOwnerBySelection(node)) {
                continue;
            }
            const RuntimeNodeTopology& topology = runtimeNodeTopology(node, guiModel_, displayOptions_.showSolidEdges);
            if (!topology.hasRenderableEntity()) {
                continue;
            }
            cache.ownerIds.insert(node.id);
            const QColor preview = previewColorForOwner(node.id);
            const bool renderable = displayOptions_.showSolidEdges || usesGeometryEdges(node);
            const int meshVertexCount = static_cast<int>(topology.vertices.size());
            if (topology.hasSurface()) {
                const QColor fill = rigidSurfaceFill(displayStyle_, actual, preview, renderable, node.appearance);
                const float contourAlpha = actual ? 1.0f : (renderable ? 0.82f : 0.70f);
                // 云图颜色只随网格顶点变，每个顶点求一次。
                vertexColors.assign(topology.vertices.size(), fill);
                if (!preview.isValid()) gt::rendering::compound::paint(node, vertexColors);
                if (nodalScalarStyle_.enabled) {
                    QColor contour;
                    for (std::size_t i = 0; i < topology.vertices.size(); ++i) {
                        if (tryNodalScalarColorForNodePoint(node, topology.vertices[i], contourAlpha, &contour)) {
                            vertexColors[i] = contour;
                        }
                    }
                }
                const int bucket = gt::model::isMeshSolidKind(node.kind) ? 0 : 1;
                auto& outVertices = vertices[static_cast<std::size_t>(bucket)];
                auto& outIndices = indices[static_cast<std::size_t>(bucket)];
                const bool smoothNormals = topology.cornerNormals.size() == topology.faces.size();
                const int firstIndex = static_cast<int>(outIndices.size());
                corners.clear();
                const auto push = [&](int index, const QVector3D& normal) {
                    SceneLitVertex v;
                    const QVector3D& p = topology.vertices[static_cast<std::size_t>(index)];
                    v.position[0] = p.x(); v.position[1] = p.y(); v.position[2] = p.z();
                    v.normal[0] = normal.x(); v.normal[1] = normal.y(); v.normal[2] = normal.z();
                    colorOf(vertexColors[static_cast<std::size_t>(index)], v.color);
                    outVertices.push_back(v);
                    return static_cast<GLuint>(outVertices.size() - 1);
                };
                for (std::size_t faceIndex = 0; faceIndex < topology.faces.size(); ++faceIndex) {
                    const auto& face = topology.faces[faceIndex];
                    if (face[0] < 0 || face[1] < 0 || face[2] < 0 || face[0] >= meshVertexCount
                        || face[1] >= meshVertexCount || face[2] >= meshVertexCount) {
                        continue;
                    }
                    if (!smoothNormals) {
                        QVector3D flat(0.0f, 0.0f, 1.0f);
                        const QVector3D cross = QVector3D::crossProduct(
                            topology.vertices[static_cast<std::size_t>(face[1])] - topology.vertices[static_cast<std::size_t>(face[0])],
                            topology.vertices[static_cast<std::size_t>(face[2])] - topology.vertices[static_cast<std::size_t>(face[0])]);
                        if (cross.lengthSquared() > 1.0e-20f) {
                            flat = gt::rendering::unitVector(cross);
                        }
                        for (int k = 0; k < 3; ++k) {
                            outIndices.push_back(push(face[k], flat));
                        }
                        continue;
                    }
                    for (int k = 0; k < 3; ++k) {
                        const QVector3D& n = topology.cornerNormals[faceIndex][static_cast<std::size_t>(k)];
                        const CornerKey key{face[k], n.x(), n.y(), n.z()};
                        const auto found = corners.find(key);
                        if (found != corners.end()) {
                            outIndices.push_back(found->second);
                        } else {
                            const GLuint index = push(face[k], n);
                            corners.emplace(key, index);
                            outIndices.push_back(index);
                        }
                    }
                }
                const int count = static_cast<int>(outIndices.size()) - firstIndex;
                if (count > 0) {
                    cache.surfaceRuns[static_cast<std::size_t>(bucket)].push_back({node.id, firstIndex, count});
                }
            }
            if (!topology.edges.empty()) {
                const QColor wire = rigidEdgeColor(actual, preview, renderable);
                const int widthKey = renderable ? 120 : 100;
                auto& batch = edgesByWidth[widthKey];
                const int firstEnd = static_cast<int>(batch.size());
                for (const auto& edge : topology.edges) {
                    if (edge[0] < 0 || edge[1] < 0 || edge[0] >= meshVertexCount || edge[1] >= meshVertexCount) {
                        continue;
                    }
                    for (int end : {edge[0], edge[1]}) {
                        SceneBatchVertex v;
                        const QVector3D& p = topology.vertices[static_cast<std::size_t>(end)];
                        v.position[0] = p.x(); v.position[1] = p.y(); v.position[2] = p.z();
                        colorOf(wire, v.color);
                        batch.push_back(v);
                    }
                }
                const int ends = static_cast<int>(batch.size()) - firstEnd;
                if (ends > 0) {
                    edgeRunsByWidth[widthKey].push_back({node.id, firstEnd, ends});
                }
            }
        }
    }
    for (std::size_t bucket = 0; bucket < 2; ++bucket) {
        QOpenGLBuffer& vbo = cache.surfaceVertices[bucket];
        QOpenGLBuffer& ibo = cache.surfaceIndices[bucket];
        for (QOpenGLBuffer* buffer : {&vbo, &ibo}) {
            if (!buffer->isCreated()) {
                buffer->create();
                buffer->setUsagePattern(QOpenGLBuffer::StaticDraw);
            }
        }
        vbo.bind();
        vbo.allocate(vertices[bucket].data(), static_cast<int>(vertices[bucket].size() * sizeof(SceneLitVertex)));
        vbo.release();
        ibo.bind();
        ibo.allocate(indices[bucket].data(), static_cast<int>(indices[bucket].size() * sizeof(GLuint)));
        ibo.release();
        cache.indexCounts[bucket] = static_cast<int>(indices[bucket].size());
    }
    std::vector<SceneLineVertex> all;
    std::vector<SceneLineVertex> expanded;
    cache.edgeRanges.clear();
    cache.edgeRuns.clear();
    for (auto& [widthKey, batch] : edgesByWidth) {
        expandLineBatch(batch, expanded);
        if (expanded.empty()) {
            continue;
        }
        WireframeCacheRange range;
        range.width = static_cast<float>(widthKey) / 100.0f;
        range.first = static_cast<int>(all.size());
        range.count = static_cast<int>(expanded.size());
        // 每段两个端点扩成六个顶点：端点区间 ×3 即扩展后的区间。
        std::vector<RigidBodyGpuCache::OwnerRun> runs = edgeRunsByWidth[widthKey];
        for (auto& run : runs) {
            run.first = range.first + run.first * 3;
            run.count *= 3;
        }
        all.insert(all.end(), expanded.begin(), expanded.end());
        cache.edgeRanges.push_back(range);
        cache.edgeRuns.push_back(std::move(runs));
    }
    if (!cache.edges.isCreated()) {
        cache.edges.create();
        cache.edges.setUsagePattern(QOpenGLBuffer::StaticDraw);
    }
    cache.edges.bind();
    cache.edges.allocate(all.data(), static_cast<int>(all.size() * sizeof(SceneLineVertex)));
    cache.edges.release();
    cache.signature = signature;
    cache.valid = true;
}

void SceneViewportWidget::drawRigidBodyCache(const QRectF& safeRect,
                                             const ProjectionFrame& frame,
                                             const QPointF& effectivePanOffset) {
    RigidBodyGpuCache& cache = *rigidBodyGpu_;
    if (!cache.valid) {
        return;
    }
    const bool actual = displayOptions_.showActualSections;
    // 连续的未选中刚体合成一次绘制；选中/悬停的跳过，由逐帧路径画。
    const auto drawable = [this](int owner) { return !isOwnerHighlighted(owner) && !isOwnerSelected(owner); };
    const auto merge = [&drawable](const std::vector<RigidBodyGpuCache::OwnerRun>& runs) {
        std::vector<std::pair<int, int>> merged;
        for (const auto& run : runs) {
            if (!drawable(run.owner)) {
                continue;
            }
            if (!merged.empty() && merged.back().first + merged.back().second == run.first) {
                merged.back().second += run.count;
            } else {
                merged.emplace_back(run.first, run.count);
            }
        }
        return merged;
    };
    // 与逐帧路径同样的状态：实际截面不透明写深度，默认显示半透明不写深度。
    glDepthMask(actual ? GL_TRUE : GL_FALSE);
    if (actual) {
        glDisable(GL_BLEND);
    }
    for (std::size_t bucket = 0; bucket < 2; ++bucket) {
        const std::vector<std::pair<int, int>> runs = merge(cache.surfaceRuns[bucket]);
        if (cache.indexCounts[bucket] <= 0 || runs.empty()) {
            continue;
        }
        // 网格实体是法向朝外的闭合面：剔除背面。
        if (bucket == 0) {
            glEnable(GL_CULL_FACE);
            glFrontFace(GL_CCW);
            glCullFace(GL_BACK);
        }
        drawSceneLitIndexed(safeRect, frame, effectivePanOffset, cache.surfaceVertices[bucket],
                            cache.surfaceIndices[bucket], runs, 0.18f, 0.55f);
        if (bucket == 0) {
            glDisable(GL_CULL_FACE);
        }
    }
    glDepthMask(GL_TRUE);
    std::vector<WireframeCacheRange> edgeRanges;
    for (std::size_t i = 0; i < cache.edgeRanges.size() && i < cache.edgeRuns.size(); ++i) {
        for (const auto& [first, count] : merge(cache.edgeRuns[i])) {
            edgeRanges.push_back({cache.edgeRanges[i].width, first, count});
        }
    }
    drawLineBuffer(cache.edges, edgeRanges, safeRect, frame, effectivePanOffset, 1.0e-4f);
    if (actual) {
        glEnable(GL_BLEND);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    }
}

void SceneViewportWidget::invalidateWireframeCache() {
    wireframeCacheValid_ = false;
}

quint64 SceneViewportWidget::computeWireframeCacheSignature() const {
    // 与相机无关的输入才纳入：模型重建计数(几何/动画)、section 修订(标量/显示/section选择)、
    // 元素选择集(线框大选择黄色覆盖)、标量样式启用/幅值、显示项门控。相机(yaw/pitch/zoom/pan)不纳入。
    quint64 h = 1469598103934665603ULL;
    const auto mix = [&h](quint64 v) {
        h ^= v;
        h *= 1099511628211ULL;
    };
    mix(modelCacheBuildId_);
    mix(static_cast<quint64>(sectionGpuRevision_));
    mix(static_cast<quint64>(displayOptions_.showActualSections ? 1u : 0u));
    mix(static_cast<quint64>(displayOptions_.showMembranes ? 2u : 0u));
    mix(static_cast<quint64>(elementScalarStyle_.enabled ? 1u : 0u));
    mix(static_cast<quint64>(std::llround(elementScalarStyle_.maxAbsValue * 1000.0)));
    mix(static_cast<quint64>(nodalScalarStyle_.enabled ? 1u : 0u));
    mix(static_cast<quint64>(selectedElementIdSet_.size()));
    for (int id : selectedElementIdSet_) {
        mix(static_cast<quint64>(static_cast<unsigned int>(id)) * 2654435761ULL);
    }
    return h;
}

void SceneViewportWidget::ensureWireframeCache() {
    const quint64 signature = computeWireframeCacheSignature();
    if (wireframeCacheValid_ && signature == wireframeCacheSignature_) {
        return; // 命中缓存：几何/颜色未变，跨帧复用（旋转/缩放/平移不重建）。
    }

    const auto worldOf = [this](int subnodeId, QVector3D* out) -> bool {
        const auto it = modelCache_.subnodeCoords.find(subnodeId);
        if (it != modelCache_.subnodeCoords.end()) {
            *out = it->second;
            return true;
        }
        const gt::model::Subnode* s = guiModel_->findSubnode(subnodeId);
        if (s != nullptr) {
            *out = s->localCoord;
            return true;
        }
        return false;
    };
    const auto makeVertex = [](const QVector3D& p, const QColor& c) {
        SceneBatchVertex v;
        v.position[0] = p.x(); v.position[1] = p.y(); v.position[2] = p.z();
        v.color[0] = static_cast<float>(c.redF());
        v.color[1] = static_cast<float>(c.greenF());
        v.color[2] = static_cast<float>(c.blueF());
        v.color[3] = static_cast<float>(c.alphaF());
        return v;
    };

    const bool largeElementSelection = selectedElementIds_.size() > 300;
    std::map<int, std::vector<SceneBatchVertex>> byWidth; // key = round(width*100)
    if (guiModel_ != nullptr) {
        for (const auto& element : guiModel_->elements()) {
            if (!shouldRenderElementBySelection(element)) {
                continue;
            }
            if (displayOptions_.showActualSections && gt::model::isLineElement(element)) {
                continue;
            }
            if (gt::model::isMembraneElement(element) && !displayOptions_.showMembranes) {
                continue;
            }
            if (displayOptions_.showActualSections
                && (gt::model::isLineElement(element) || !shouldDrawElementLinework(element))) {
                continue;
            }
            const auto edges = elementEdgePairs(element);
            if (edges.empty()) {
                continue;
            }
            ElementVisualStyle style = elementVisualStyle(element, displayStyle_);
            style.color = colorForElement(element);
            if (isElementGhostedBySpotlight(element.id)) {
                style.lineWidth = spotlightGhostWidth(style.lineWidth);
            }
            if (largeElementSelection && isElementSelected(element.id)) {
                style.color = QColor(255, 245, 80, 255);
                style.lineWidth = std::max(style.lineWidth, 2.8f);
            }
            std::vector<SceneBatchVertex>& batch =
                byWidth[static_cast<int>(std::lround(style.lineWidth * 100.0f))];
            if (gt::model::isAxialSpring(element)) {
                for(const auto& segment:memberLines(*guiModel_,element)) {
                    batch.push_back(makeVertex(segment.a,style.color));
                    batch.push_back(makeVertex(segment.b,style.color));
                }
                continue;
            }
            if (const auto path=gt::rendering::compound::route(*guiModel_,element,worldOf); !path.empty()) {
                for (size_t i=1;i<path.size();++i) {
                    batch.push_back(makeVertex(path[i-1],style.color));
                    batch.push_back(makeVertex(path[i],style.color));
                }
                continue;
            }
            for (std::size_t edgeIdx = 0; edgeIdx < edges.size(); ++edgeIdx) {
                QVector3D wa;
                QVector3D wb;
                if (!worldOf(edges[edgeIdx].first, &wa) || !worldOf(edges[edgeIdx].second, &wb)) {
                    continue;
                }
                QColor aColor = style.color;
                QColor bColor = style.color;
                const auto segmentScalarIt =
                    elementScalarStyle_.valuesByElementSegmentKey.find(elementSegmentScalarKey(element.id, edgeIdx));
                if (elementScalarStyle_.enabled
                    && segmentScalarIt != elementScalarStyle_.valuesByElementSegmentKey.end()) {
                    aColor = elementScalarColor(segmentScalarIt->second);
                    bColor = aColor;
                }
                QColor contourColor;
                if (tryNodalScalarColorForSubnode(edges[edgeIdx].first, 0.98f, &contourColor)) {
                    aColor = contourColor;
                }
                if (tryNodalScalarColorForSubnode(edges[edgeIdx].second, 0.98f, &contourColor)) {
                    bColor = contourColor;
                }
                batch.push_back(makeVertex(wa, aColor));
                batch.push_back(makeVertex(wb, bColor));
            }
        }
    }

    // 各桶扩成三角带顶点，拼进一块大缓冲；记录每桶(线宽,起始,数量)。
    std::vector<SceneLineVertex> all;
    wireframeCacheRanges_.clear();
    std::vector<SceneLineVertex> expanded;
    for (auto& [widthKey, batch] : byWidth) {
        if (batch.empty()) {
            continue;
        }
        expandLineBatch(batch, expanded);
        if (expanded.empty()) {
            continue;
        }
        WireframeCacheRange range;
        range.width = static_cast<float>(widthKey) / 100.0f;
        range.first = static_cast<int>(all.size());
        range.count = static_cast<int>(expanded.size());
        all.insert(all.end(), expanded.begin(), expanded.end());
        wireframeCacheRanges_.push_back(range);
    }

    if (!wireframeCacheBuffer_.isCreated()) {
        wireframeCacheBuffer_.create();
        wireframeCacheBuffer_.setUsagePattern(QOpenGLBuffer::StaticDraw);
    }
    wireframeCacheBuffer_.bind();
    wireframeCacheBuffer_.allocate(all.data(), static_cast<int>(all.size() * sizeof(SceneLineVertex)));
    wireframeCacheBuffer_.release();
    wireframeCacheSignature_ = signature;
    wireframeCacheValid_ = true;
}

void SceneViewportWidget::drawWireframeCache(const QRectF& safeRect,
                                             const ProjectionFrame& frame,
                                             const QPointF& effectivePanOffset) {
    if (!wireframeCacheValid_) {
        return;
    }
    drawLineBuffer(wireframeCacheBuffer_, wireframeCacheRanges_, safeRect, frame, effectivePanOffset, 0.0f);
}

void SceneViewportWidget::drawLineBuffer(QOpenGLBuffer& buffer,
                                         const std::vector<WireframeCacheRange>& ranges,
                                         const QRectF& safeRect,
                                         const ProjectionFrame& frame,
                                         const QPointF& effectivePanOffset,
                                         float depthBias) {
    if (ranges.empty() || sceneLineShaderProgram_ == nullptr || !buffer.isCreated()) {
        return;
    }
    if (!sceneLineShaderProgram_->bind()) {
        return;
    }
    setSceneProjectionUniforms(sceneLineShaderProgram_, safeRect, frame, effectivePanOffset, depthBias, false);
    if (sceneBatchVertexArray_.isCreated()) {
        sceneBatchVertexArray_.bind();
    }
    buffer.bind();
    const int stride = static_cast<int>(sizeof(SceneLineVertex));
    const int posALoc = sceneLineShaderProgram_->attributeLocation("aPosA");
    const int posBLoc = sceneLineShaderProgram_->attributeLocation("aPosB");
    const int colLoc = sceneLineShaderProgram_->attributeLocation("aColor");
    const int endLoc = sceneLineShaderProgram_->attributeLocation("aEndFlag");
    const int sideLoc = sceneLineShaderProgram_->attributeLocation("aSide");
    if (posALoc >= 0) {
        sceneLineShaderProgram_->enableAttributeArray(posALoc);
        sceneLineShaderProgram_->setAttributeBuffer(
            posALoc, GL_FLOAT, static_cast<int>(offsetof(SceneLineVertex, posA)), 3, stride);
    }
    if (posBLoc >= 0) {
        sceneLineShaderProgram_->enableAttributeArray(posBLoc);
        sceneLineShaderProgram_->setAttributeBuffer(
            posBLoc, GL_FLOAT, static_cast<int>(offsetof(SceneLineVertex, posB)), 3, stride);
    }
    if (colLoc >= 0) {
        sceneLineShaderProgram_->enableAttributeArray(colLoc);
        sceneLineShaderProgram_->setAttributeBuffer(
            colLoc, GL_FLOAT, static_cast<int>(offsetof(SceneLineVertex, color)), 4, stride);
    }
    if (endLoc >= 0) {
        sceneLineShaderProgram_->enableAttributeArray(endLoc);
        sceneLineShaderProgram_->setAttributeBuffer(
            endLoc, GL_FLOAT, static_cast<int>(offsetof(SceneLineVertex, endFlag)), 1, stride);
    }
    if (sideLoc >= 0) {
        sceneLineShaderProgram_->enableAttributeArray(sideLoc);
        sceneLineShaderProgram_->setAttributeBuffer(
            sideLoc, GL_FLOAT, static_cast<int>(offsetof(SceneLineVertex, side)), 1, stride);
    }
    for (const WireframeCacheRange& range : ranges) {
        if (range.count <= 0) {
            continue;
        }
        sceneLineShaderProgram_->setUniformValue("uHalfWidth", std::max(0.5f, range.width) * 0.5f);
        glDrawArrays(GL_TRIANGLES, range.first, range.count);
    }
    for (int loc : {posALoc, posBLoc, colLoc, endLoc, sideLoc}) {
        if (loc >= 0) {
            sceneLineShaderProgram_->disableAttributeArray(loc);
        }
    }
    buffer.release();
    if (sceneBatchVertexArray_.isCreated()) {
        sceneBatchVertexArray_.release();
    }
    sceneLineShaderProgram_->release();
}

void SceneViewportWidget::invalidateBeamLineCache() {
    beamLineCacheValid_ = false;
}

quint64 SceneViewportWidget::computeBeamLineCacheSignature() const {
    quint64 h = 1469598103934665603ULL;
    const auto mix = [&h](quint64 v) {
        h ^= v;
        h *= 1099511628211ULL;
    };
    const auto mixColor = [&mix](const QColor& c) {
        mix(static_cast<quint64>(static_cast<unsigned int>(c.rgba())));
    };
    mix(modelCacheBuildId_);
    mix(static_cast<quint64>(displayOptions_.showActualSections ? 1u : 0u));
    mix(static_cast<quint64>(displayOptions_.showOnlySelection ? 1u : 0u));
    mix(static_cast<quint64>(selectionOnlyFilterCaptured_ ? 1u : 0u));
    mix(static_cast<quint64>(elementPickFilterActive_ ? 1u : 0u));
    mix(static_cast<quint64>(pickMode_ == PickMode::Element ? 1u : 0u));
    mix(static_cast<quint64>(displayStyle_.useDefaultBeamColor ? 1u : 0u));
    mixColor(displayStyle_.beamColor);
    mix(static_cast<quint64>(std::llround(displayStyle_.beamWidth * 1000.0)));
    mix(static_cast<quint64>(elementScalarStyle_.enabled ? 1u : 0u));
    mix(static_cast<quint64>(elementScalarStyle_.grayUnvalued ? 1u : 0u));
    mix(static_cast<quint64>(std::llround(elementScalarStyle_.maxAbsValue * 1000.0)));
    mix(static_cast<quint64>(nodalScalarStyle_.enabled ? 1u : 0u));
    mix(static_cast<quint64>(nodalScalarStyle_.signedValues ? 1u : 0u));
    mix(static_cast<quint64>(nodalScalarStyle_.grayUnvalued ? 1u : 0u));
    mix(static_cast<quint64>(std::llround(nodalScalarStyle_.maxValue * 1000.0)));
    mix(static_cast<quint64>(groupPreviewStyle_.beamColors.size()));
    mix(static_cast<quint64>(selectedBeamElementIds_.size()));
    for (int id : selectedBeamElementIds_) {
        mix(static_cast<quint64>(static_cast<unsigned int>(id)) * 2654435761ULL);
    }
    if (guiModel_ != nullptr) {
        mix(static_cast<quint64>(guiModel_->beamElements().size()));
        for (const gt::model::BeamElement& beamElement : guiModel_->beamElements()) {
            mix(static_cast<quint64>(static_cast<unsigned int>(beamElement.id)));
            mix(static_cast<quint64>(beamElement.enabled ? 1u : 0u));
            mix(static_cast<quint64>(static_cast<unsigned int>(beamElement.startSubnodeId)));
            mix(static_cast<quint64>(static_cast<unsigned int>(beamElement.endSubnodeId)));
        }
    }
    return h;
}

void SceneViewportWidget::ensureBeamLineCache() {
    const quint64 signature = computeBeamLineCacheSignature();
    if (beamLineCacheValid_ && signature == beamLineCacheSignature_) {
        return;
    }

    std::map<int, std::vector<SceneBatchVertex>> byWidth;
    if (guiModel_ != nullptr && !displayOptions_.showActualSections) {
        const auto worldOf = [this](int subnodeId, QVector3D* out) -> bool {
            const auto it = modelCache_.subnodeCoords.find(subnodeId);
            if (it != modelCache_.subnodeCoords.end()) {
                *out = it->second;
                return true;
            }
            const gt::model::Subnode* subnode = guiModel_->findSubnode(subnodeId);
            if (subnode != nullptr) {
                *out = subnode->localCoord;
                return true;
            }
            return false;
        };
        const auto makeVertex = [](const QVector3D& p, const QColor& c) {
            SceneBatchVertex v;
            v.position[0] = p.x(); v.position[1] = p.y(); v.position[2] = p.z();
            v.color[0] = static_cast<float>(c.redF());
            v.color[1] = static_cast<float>(c.greenF());
            v.color[2] = static_cast<float>(c.blueF());
            v.color[3] = static_cast<float>(c.alphaF());
            return v;
        };

        for (const gt::model::BeamElement& beamElement : guiModel_->beamElements()) {
            if (!beamElement.enabled || !shouldRenderBeamElementBySelection(beamElement)) {
                continue;
            }
            const bool beamEmphasized = isBeamElementSelected(beamElement.id) || isBeamElementFlashing(beamElement.id);
            QColor beamColor = beamEmphasized ? QColor(255, 238, 70, 255)
                                              : colorForBeamElement(beamElement);
            QColor startColor = beamColor;
            QColor endColor = beamColor;
            QColor nodal;
            if (!beamEmphasized
                && tryNodalScalarColorForSubnode(beamElement.startSubnodeId, 0.98f, &nodal)) {
                startColor = nodal;
            }
            if (!beamEmphasized
                && tryNodalScalarColorForSubnode(beamElement.endSubnodeId, 0.98f, &nodal)) {
                endColor = nodal;
            }
            QVector3D start;
            QVector3D end;
            if (!worldOf(beamElement.startSubnodeId, &start) || !worldOf(beamElement.endSubnodeId, &end)) {
                continue;
            }
            const float width = beamEmphasized
                                    ? lineWidthForBeamElement() + 2.4f
                                    : spotlightBeamWidth(beamElement.id);
            std::vector<SceneBatchVertex>& batch =
                byWidth[static_cast<int>(std::lround(width * 100.0f))];
            batch.push_back(makeVertex(start, startColor));
            batch.push_back(makeVertex(end, endColor));
        }
    }

    std::vector<SceneLineVertex> all;
    std::vector<SceneLineVertex> expanded;
    beamLineCacheRanges_.clear();
    for (auto& [widthKey, batch] : byWidth) {
        if (batch.empty()) {
            continue;
        }
        expanded.clear();
        expandLineBatch(batch, expanded);
        if (expanded.empty()) {
            continue;
        }
        WireframeCacheRange range;
        range.width = static_cast<float>(widthKey) / 100.0f;
        range.first = static_cast<int>(all.size());
        range.count = static_cast<int>(expanded.size());
        all.insert(all.end(), expanded.begin(), expanded.end());
        beamLineCacheRanges_.push_back(range);
    }

    if (!beamLineCacheBuffer_.isCreated()) {
        beamLineCacheBuffer_.create();
        beamLineCacheBuffer_.setUsagePattern(QOpenGLBuffer::StaticDraw);
    }
    if (!all.empty()) {
        beamLineCacheBuffer_.bind();
        beamLineCacheBuffer_.allocate(all.data(), static_cast<int>(all.size() * sizeof(SceneLineVertex)));
        beamLineCacheBuffer_.release();
    }
    beamLineCacheSignature_ = signature;
    beamLineCacheValid_ = true;
}

void SceneViewportWidget::drawBeamLineCache(const QRectF& safeRect,
                                            const ProjectionFrame& frame,
                                            const QPointF& effectivePanOffset) {
    if (!beamLineCacheValid_ || beamLineCacheRanges_.empty()
        || sceneLineShaderProgram_ == nullptr || !beamLineCacheBuffer_.isCreated()) {
        return;
    }
    if (!sceneLineShaderProgram_->bind()) {
        return;
    }
    setSceneProjectionUniforms(sceneLineShaderProgram_, safeRect, frame, effectivePanOffset, 4.5e-4f, false);
    if (sceneBatchVertexArray_.isCreated()) {
        sceneBatchVertexArray_.bind();
    }
    beamLineCacheBuffer_.bind();
    const int stride = static_cast<int>(sizeof(SceneLineVertex));
    const int posALoc = sceneLineShaderProgram_->attributeLocation("aPosA");
    const int posBLoc = sceneLineShaderProgram_->attributeLocation("aPosB");
    const int colLoc = sceneLineShaderProgram_->attributeLocation("aColor");
    const int endLoc = sceneLineShaderProgram_->attributeLocation("aEndFlag");
    const int sideLoc = sceneLineShaderProgram_->attributeLocation("aSide");
    if (posALoc >= 0) {
        sceneLineShaderProgram_->enableAttributeArray(posALoc);
        sceneLineShaderProgram_->setAttributeBuffer(
            posALoc, GL_FLOAT, static_cast<int>(offsetof(SceneLineVertex, posA)), 3, stride);
    }
    if (posBLoc >= 0) {
        sceneLineShaderProgram_->enableAttributeArray(posBLoc);
        sceneLineShaderProgram_->setAttributeBuffer(
            posBLoc, GL_FLOAT, static_cast<int>(offsetof(SceneLineVertex, posB)), 3, stride);
    }
    if (colLoc >= 0) {
        sceneLineShaderProgram_->enableAttributeArray(colLoc);
        sceneLineShaderProgram_->setAttributeBuffer(
            colLoc, GL_FLOAT, static_cast<int>(offsetof(SceneLineVertex, color)), 4, stride);
    }
    if (endLoc >= 0) {
        sceneLineShaderProgram_->enableAttributeArray(endLoc);
        sceneLineShaderProgram_->setAttributeBuffer(
            endLoc, GL_FLOAT, static_cast<int>(offsetof(SceneLineVertex, endFlag)), 1, stride);
    }
    if (sideLoc >= 0) {
        sceneLineShaderProgram_->enableAttributeArray(sideLoc);
        sceneLineShaderProgram_->setAttributeBuffer(
            sideLoc, GL_FLOAT, static_cast<int>(offsetof(SceneLineVertex, side)), 1, stride);
    }
    for (const WireframeCacheRange& range : beamLineCacheRanges_) {
        sceneLineShaderProgram_->setUniformValue("uHalfWidth", std::max(0.5f, range.width) * 0.5f);
        glDrawArrays(GL_TRIANGLES, range.first, range.count);
    }
    for (int loc : {posALoc, posBLoc, colLoc, endLoc, sideLoc}) {
        if (loc >= 0) {
            sceneLineShaderProgram_->disableAttributeArray(loc);
        }
    }
    beamLineCacheBuffer_.release();
    if (sceneBatchVertexArray_.isCreated()) {
        sceneBatchVertexArray_.release();
    }
    sceneLineShaderProgram_->release();
}

void SceneViewportWidget::drawSceneBatch(GLenum mode,
                                         const QRectF& safeRect,
                                         const ProjectionFrame& frame,
                                         const QPointF& effectivePanOffset,
                                         float depthBias,
                                         const std::vector<SceneBatchVertex>& vertices,
                                         float pixelSize,
                                         bool screenSpace) {
    if (vertices.empty()) {
        return;
    }

    if (mode == GL_TRIANGLES) {
        if (sceneBatchShaderProgram_ == nullptr || !sceneBatchShaderProgram_->bind()) {
            return;
        }
        setSceneProjectionUniforms(sceneBatchShaderProgram_, safeRect, frame, effectivePanOffset, depthBias, screenSpace);
        if (sceneBatchVertexArray_.isCreated()) {
            sceneBatchVertexArray_.bind();
        }
        sceneBatchVertexBuffer_.bind();
        sceneBatchVertexBuffer_.allocate(
            vertices.data(), static_cast<int>(vertices.size() * sizeof(SceneBatchVertex)));
        const int stride = static_cast<int>(sizeof(SceneBatchVertex));
        const int posLoc = sceneBatchShaderProgram_->attributeLocation("aPosition");
        const int colLoc = sceneBatchShaderProgram_->attributeLocation("aColor");
        if (posLoc >= 0) {
            sceneBatchShaderProgram_->enableAttributeArray(posLoc);
            sceneBatchShaderProgram_->setAttributeBuffer(
                posLoc, GL_FLOAT, static_cast<int>(offsetof(SceneBatchVertex, position)), 3, stride);
        }
        if (colLoc >= 0) {
            sceneBatchShaderProgram_->enableAttributeArray(colLoc);
            sceneBatchShaderProgram_->setAttributeBuffer(
                colLoc, GL_FLOAT, static_cast<int>(offsetof(SceneBatchVertex, color)), 4, stride);
        }
        glDrawArrays(GL_TRIANGLES, 0, static_cast<int>(vertices.size()));
        if (posLoc >= 0) {
            sceneBatchShaderProgram_->disableAttributeArray(posLoc);
        }
        if (colLoc >= 0) {
            sceneBatchShaderProgram_->disableAttributeArray(colLoc);
        }
        sceneBatchVertexBuffer_.release();
        if (sceneBatchVertexArray_.isCreated()) {
            sceneBatchVertexArray_.release();
        }
        sceneBatchShaderProgram_->release();
        return;
    }

    if (mode == GL_LINES) {
        if (sceneLineShaderProgram_ == nullptr || vertices.size() < 2) {
            return;
        }
        std::vector<SceneLineVertex> expanded;
        expandLineBatch(vertices, expanded);
        if (!sceneLineShaderProgram_->bind()) {
            return;
        }
        setSceneProjectionUniforms(sceneLineShaderProgram_, safeRect, frame, effectivePanOffset, depthBias, screenSpace);
        sceneLineShaderProgram_->setUniformValue("uHalfWidth", std::max(0.5f, pixelSize) * 0.5f);
        if (sceneBatchVertexArray_.isCreated()) {
            sceneBatchVertexArray_.bind();
        }
        sceneBatchVertexBuffer_.bind();
        sceneBatchVertexBuffer_.allocate(
            expanded.data(), static_cast<int>(expanded.size() * sizeof(SceneLineVertex)));
        const int stride = static_cast<int>(sizeof(SceneLineVertex));
        const int posALoc = sceneLineShaderProgram_->attributeLocation("aPosA");
        const int posBLoc = sceneLineShaderProgram_->attributeLocation("aPosB");
        const int colLoc = sceneLineShaderProgram_->attributeLocation("aColor");
        const int endLoc = sceneLineShaderProgram_->attributeLocation("aEndFlag");
        const int sideLoc = sceneLineShaderProgram_->attributeLocation("aSide");
        if (posALoc >= 0) {
            sceneLineShaderProgram_->enableAttributeArray(posALoc);
            sceneLineShaderProgram_->setAttributeBuffer(
                posALoc, GL_FLOAT, static_cast<int>(offsetof(SceneLineVertex, posA)), 3, stride);
        }
        if (posBLoc >= 0) {
            sceneLineShaderProgram_->enableAttributeArray(posBLoc);
            sceneLineShaderProgram_->setAttributeBuffer(
                posBLoc, GL_FLOAT, static_cast<int>(offsetof(SceneLineVertex, posB)), 3, stride);
        }
        if (colLoc >= 0) {
            sceneLineShaderProgram_->enableAttributeArray(colLoc);
            sceneLineShaderProgram_->setAttributeBuffer(
                colLoc, GL_FLOAT, static_cast<int>(offsetof(SceneLineVertex, color)), 4, stride);
        }
        if (endLoc >= 0) {
            sceneLineShaderProgram_->enableAttributeArray(endLoc);
            sceneLineShaderProgram_->setAttributeBuffer(
                endLoc, GL_FLOAT, static_cast<int>(offsetof(SceneLineVertex, endFlag)), 1, stride);
        }
        if (sideLoc >= 0) {
            sceneLineShaderProgram_->enableAttributeArray(sideLoc);
            sceneLineShaderProgram_->setAttributeBuffer(
                sideLoc, GL_FLOAT, static_cast<int>(offsetof(SceneLineVertex, side)), 1, stride);
        }
        glDrawArrays(GL_TRIANGLES, 0, static_cast<int>(expanded.size()));
        for (int loc : {posALoc, posBLoc, colLoc, endLoc, sideLoc}) {
            if (loc >= 0) {
                sceneLineShaderProgram_->disableAttributeArray(loc);
            }
        }
        sceneBatchVertexBuffer_.release();
        if (sceneBatchVertexArray_.isCreated()) {
            sceneBatchVertexArray_.release();
        }
        sceneLineShaderProgram_->release();
        return;
    }

    if (mode == GL_POINTS) {
        if (scenePointShaderProgram_ == nullptr) {
            return;
        }
        static const float kCorners[6][2] = {
            {-1.0f, -1.0f}, {1.0f, -1.0f}, {1.0f, 1.0f},
            {-1.0f, -1.0f}, {1.0f, 1.0f}, {-1.0f, 1.0f}};
        std::vector<ScenePointVertex> expanded;
        expanded.reserve(vertices.size() * 6);
        for (const SceneBatchVertex& p : vertices) {
            for (int c = 0; c < 6; ++c) {
                ScenePointVertex v;
                v.position[0] = p.position[0]; v.position[1] = p.position[1]; v.position[2] = p.position[2];
                v.corner[0] = kCorners[c][0]; v.corner[1] = kCorners[c][1];
                v.color[0] = p.color[0]; v.color[1] = p.color[1]; v.color[2] = p.color[2]; v.color[3] = p.color[3];
                expanded.push_back(v);
            }
        }
        if (!scenePointShaderProgram_->bind()) {
            return;
        }
        setSceneProjectionUniforms(scenePointShaderProgram_, safeRect, frame, effectivePanOffset, depthBias, screenSpace);
        scenePointShaderProgram_->setUniformValue("uHalfSize", std::max(1.0f, pixelSize) * 0.5f);
        if (sceneBatchVertexArray_.isCreated()) {
            sceneBatchVertexArray_.bind();
        }
        sceneBatchVertexBuffer_.bind();
        sceneBatchVertexBuffer_.allocate(
            expanded.data(), static_cast<int>(expanded.size() * sizeof(ScenePointVertex)));
        const int stride = static_cast<int>(sizeof(ScenePointVertex));
        const int posLoc = scenePointShaderProgram_->attributeLocation("aPosition");
        const int cornerLoc = scenePointShaderProgram_->attributeLocation("aCorner");
        const int colLoc = scenePointShaderProgram_->attributeLocation("aColor");
        if (posLoc >= 0) {
            scenePointShaderProgram_->enableAttributeArray(posLoc);
            scenePointShaderProgram_->setAttributeBuffer(
                posLoc, GL_FLOAT, static_cast<int>(offsetof(ScenePointVertex, position)), 3, stride);
        }
        if (cornerLoc >= 0) {
            scenePointShaderProgram_->enableAttributeArray(cornerLoc);
            scenePointShaderProgram_->setAttributeBuffer(
                cornerLoc, GL_FLOAT, static_cast<int>(offsetof(ScenePointVertex, corner)), 2, stride);
        }
        if (colLoc >= 0) {
            scenePointShaderProgram_->enableAttributeArray(colLoc);
            scenePointShaderProgram_->setAttributeBuffer(
                colLoc, GL_FLOAT, static_cast<int>(offsetof(ScenePointVertex, color)), 4, stride);
        }
        glDrawArrays(GL_TRIANGLES, 0, static_cast<int>(expanded.size()));
        for (int loc : {posLoc, cornerLoc, colLoc}) {
            if (loc >= 0) {
                scenePointShaderProgram_->disableAttributeArray(loc);
            }
        }
        sceneBatchVertexBuffer_.release();
        if (sceneBatchVertexArray_.isCreated()) {
            sceneBatchVertexArray_.release();
        }
        scenePointShaderProgram_->release();
        return;
    }
}

void SceneViewportWidget::setRenderSettings(const gt::rendering::RenderSettings& settings) {
    if (settings == renderSettings_) return;
    if (renderSettings_.mode != settings.mode && geometryLayerGpu_) {
        geometryLayerGpu_->uploadPending = true;
    }
    const bool meshPickingChanged = renderSettings_.studio() != settings.studio();
    renderSettings_ = settings;
    if (meshPickingChanged) refreshRetainedMeshPicking();
    update();
}

bool SceneViewportWidget::renderStudio(const QRectF& canvas, const QRectF& safeRect,
                                      const ProjectionFrame& frame, const QPointF& pan, bool imageExport) {
    using namespace gt::rendering;
    // Contour colors represent analysis values and must never be tone-mapped.
    if (!renderSettings_.studio() || nodalScalarStyle_.enabled || elementScalarStyle_.enabled
        || galleryCellIndex_ >= 0 || !canvas.isValid()) return false;

    const float scale = frame.scale * zoomScale_;
    if (!(scale > 0)) return false;
    const float yaw = yawDeg_ * .01745329252f, pitch = pitchDeg_ * .01745329252f;
    const float cy=std::cos(yaw), sy=std::sin(yaw), cp=std::cos(pitch), sp=std::sin(pitch);
    const QVector3D right(cy,-sy,0), up(sy*sp,cy*sp,cp), forward(sy*cp,cy*cp,-sp);
    const QPointF center = safeRect.center() + pan;
    StudioView view;
    view.eye = -forward;
    view.center = frame.center;
    view.width = float(canvas.width()) / scale;
    view.depthRange = 2.f * std::max(1.f,frame.extent);
    // Same orthographic projection as kSceneProjectGlsl. All annotations and picking
    // remain in the engineering viewport's world coordinate system.
    auto row = [&](int i, QVector3D v, float offset) {
        view.camera.setRow(i,QVector4D(v,offset-QVector3D::dotProduct(v,frame.center)));
    };
    row(0,right*(2.f/view.width),float(2.*center.x()/canvas.width()-1.));
    row(1,up*float(2.*scale/canvas.height()),float(1.-2.*center.y()/canvas.height()));
    row(2,forward*(2.f/view.depthRange),0);
    view.floor = renderSettings_.ground && !selectionOnlyActive()
                 && (!groundPlaneDisplay_.enabled || displayOptions_.showGround);
    view.floorZ = groundPlaneDisplay_.enabled ? float(groundPlaneDisplay_.z) : 0.f;

    StudioMesh mesh;
    const bool interactive = renderSettings_.mode == RenderMode::Realistic && !renderSettings_.transparentBackground;
    // Use the actual section surfaces, so thicker members and custom finishes
    // can be highlighted without drawing through the front of other objects.
    const bool highlightElements = interactive || (!imageExport && !renderSettings_.transparentBackground);
    const StudioMaterial highlightMaterial(QColor("#ffdc53"),.15f,.42f);
    const auto minSize = float(renderSettings_.minDiameter * canvas.height() / std::max(1,height())) / scale;
    view.autoFloor = !groundPlaneDisplay_.enabled;
    if (!studio_) studio_=std::make_unique<StudioRenderer>();
    // Reuse the uploaded mesh and depth map on camera or lighting-only changes.
    // Layers with independent editable geometry have their own invalidation rules.
    const quint64 key = geometryLayerActive() ? 0 : qHashMulti(size_t(0),computeWireframeCacheSignature(),
        displayOptions_.showEntities, interactive, minSize, renderSettings_.edgeRadius,
        displayStyle_.membraneOpacity.value_or(1.),flashingOwnerIds_,flashingBeamElementIds_,
        highlightElements,selectedSuperElementIds_,flashingElementIds_,
        flashingElementSegmentElementId_,flashingElementSegmentIndex_);
    if (studio_->cached(key)) return studio_->draw(mesh,view,renderSettings_,key);
    const auto world = [this](int id, QVector3D* p) {
        const auto it = modelCache_.subnodeCoords.find(id);
        if (it == modelCache_.subnodeCoords.end()) return false;
        *p = it->second;
        return true;
    };
    struct Shaft { QVector3D end,axis; bool piston; };
    std::unordered_map<int,Shaft> shafts;
    for (const auto& c : guiModel_->constraints()) {
        if (c.type == QStringLiteral("Prismatic") && c.subnodeIds.size() >= 4) {
            const auto& ids=c.subnodeIds;
            for (int side=0;side<2;++side) {
                const int endId=ids[side?3:0];
                const auto owner=modelCache_.subnodeOwners.find(endId);
                QVector3D end,guide;
                if (owner!=modelCache_.subnodeOwners.end() && world(endId,&end) &&
                    world(ids[side?2:1],&guide) && (guide-end).lengthSquared()>1.e-12f) {
                    shafts.emplace(owner->second,Shaft{end,(guide-end).normalized(),side==1});
                }
            }
        }
    }
    const auto bodyMaterial = [&](bool slide, bool box, const AssetAppearance& appearance) {
        const QColor base = !displayStyle_.useDefaultRigidColor ? displayStyle_.rigidColor
            : slide ? QColor("#c1cede") : box ? QColor("#ff8b14") : QColor("#126ee8");
        return StudioMaterial(base, slide ? .85f : .34f, slide ? .26f : .32f, appearance);
    };
    if (geometryLayerActive()) {
        ensureGeometryLayerGpuCache();
        const auto& gpu = *geometryLayerGpu_;
        for (std::size_t i = 0; i < gpu.surfaces.size(); ++i) {
            const auto& surface = gpu.surfaces[i];
            const auto shaft = shafts.find(surface.owner);
            const auto* body = guiModel_->findGeneralizedNode(surface.owner);
            const auto mat = bodyMaterial(shaft != shafts.end() && shaft->second.piston,
                                          body && body->meshVertices.size() == 8, surface.appearance);
            const auto end = i + 1 < gpu.surfaces.size() ? gpu.surfaces[i + 1].first : gpu.opaque.size();
            for (std::size_t j = surface.first; j < end; ++j) {
                const auto& v = gpu.opaque[j];
                const auto* p = v.position;
                const auto* n = v.normal;
                mesh.indices.push_back(unsigned(mesh.vertices.size()));
                mesh.vertices.push_back({{p[0],p[1],p[2]}, {n[0],n[1],n[2]}, mat});
            }
        }
    }
    if (displayOptions_.showEntities) {
        for (const auto& node : guiModel_->generalizedNodes()) {
            if (!shouldRenderOwnerBySelection(node)) continue;
            const auto& t = runtimeNodeTopology(node,guiModel_,true);
            if (!t.hasRenderableEntity()) continue;
            const auto shaft=shafts.find(node.id);
            const bool slide=shaft!=shafts.end() && shaft->second.piston;
            const bool box = t.vertices.size() == 8;
            StudioMaterial mat = bodyMaterial(slide, box, node.appearance);
            if (interactive) {
                const QColor preview=previewColorForOwner(node.id);
                if (preview.isValid()) mat=StudioMaterial(preview,.15f,.44f);
            }
            auto valid = [&](int i){return i>=0 && size_t(i)<t.vertices.size();};
            if (!t.hasSurface()) {
                for (const auto& e:t.edges) if (valid(e[0]) && valid(e[1])) {
                    const float d=node.appearance.diameter>0?float(node.appearance.diameter):minSize;
                    mesh.tube(t.vertices[e[0]],t.vertices[e[1]],d,mat);
                }
                continue;
            }
            if (t.faces.size()==12 && mesh.roundedBox(t.vertices,float(renderSettings_.edgeRadius),mat)) continue;
            // Only accent existing steps on a slender, coaxial prismatic shaft.
            // Explicit finishes, arbitrary guide blocks and selection colors take precedence.
            bool stepped=shaft!=shafts.end() && displayStyle_.useDefaultRigidColor
                && node.appearance==AssetAppearance{} && t.vertices.size()>=48
                && !(interactive && previewColorForOwner(node.id).isValid());
            float length=0, radius=0;
            if (stepped) {
                for (const auto& v:t.vertices) {
                    const auto d=v-shaft->second.end;
                    const float x=QVector3D::dotProduct(d,shaft->second.axis);
                    length=std::max(length,x);
                    radius=std::max(radius,(d-shaft->second.axis*x).length());
                    if (x < -1.e-5f) {stepped=false;break;}
                }
                stepped=stepped && radius>0 && length>10*radius;
            }
            std::vector<QColor> partColors;
            if (!node.meshParts.isEmpty() && !(interactive && previewColorForOwner(node.id).isValid())) {
                partColors.resize(t.vertices.size());
                gt::rendering::compound::paint(node,partColors);
            }
            const StudioMaterial cap(QColor("#126ee8"),.32f,.28f);
            const StudioMaterial collar(QColor("#cad9ed"),.77f,.29f);
            const StudioMaterial seal(QColor("#293b55"),.53f,.38f);
            for (size_t i=0;i<t.faces.size();++i) {
                const auto& f=t.faces[i];
                if (!valid(f[0]) || !valid(f[1]) || !valid(f[2])) continue;
                const auto &a=t.vertices[f[0]], &b=t.vertices[f[1]], &c=t.vertices[f[2]];
                auto finish=mat;
                if (!partColors.empty() && partColors[f[0]].isValid())
                    finish=StudioMaterial(partColors[f[0]],.48f,.32f);
                if (stepped) {
                    const auto d=(a+b+c)/3.f-shaft->second.end;
                    const float x=QVector3D::dotProduct(d,shaft->second.axis);
                    const float r=(d-shaft->second.axis*x).length()/radius;
                    if (x<1.44f*radius) finish=cap;
                    else if (x<2.46f*radius || length-x<.8f*radius) finish=seal;
                    else if (!slide && r>.785f) finish=collar;
                }
                if (i<t.cornerNormals.size()) {
                    const auto& n=t.cornerNormals[i];
                    mesh.triangle(a,b,c,n[0],n[1],n[2],finish);
                } else {
                    const auto n=QVector3D::normal(a,b,c);
                    mesh.triangle(a,b,c,n,n,n,finish);
                }
            }
        }
    }
    std::vector<GpuSectionVertex> vertices;
    std::vector<unsigned> indices;
    auto section = [&](const QVector3D& a,const QVector3D& b,const auto& e,SectionRenderMaterial type,
                       const QVector3D& y, QColor color,bool highlight) {
        const bool cable=type==SectionRenderMaterial::Cable;
        StudioMaterial mat(color,cable?.14f:.58f,cable?.46f:.33f,e.appearance);
        if (highlightElements && highlight) mat=highlightMaterial;
        const double physical=sectionDisplayDiameter(e.sectionParameters,e.area);
        const double visible=e.appearance.diameter>0?e.appearance.diameter:std::max(physical,double(minSize));
        if (!(visible>0)) return;
        vertices.clear();
        indices.clear();
        if (physical>0) appendSectionSegmentGpuMesh(a,b,e.sectionParameters,e.area,color,type,
                                                  y,nullptr,0.,false,&vertices,&indices);
        if (indices.empty()) {
            mesh.tube(a,b,float(visible),mat);
            return;
        }
        const float ratio=float(visible/physical);
        const unsigned base=unsigned(mesh.vertices.size());
        for (const auto& v:vertices)
            mesh.vertices.push_back({v.basePosition+v.sectionOffset*ratio,v.normal,mat});
        for (unsigned index:indices) mesh.indices.push_back(base+index);
    };
    std::vector<SurfaceTriangle> surfaces;
    std::vector<StudioMaterial> materials;
    std::unordered_set<quint64> hardEdges;
    for (const auto& e:guiModel_->elements()) {
        if (!shouldRenderElementBySelection(e)) continue;
        const bool selected=highlightElements && (isElementSelected(e.id) || isElementHighlighted(e.id));
        if (gt::model::isMembraneElement(e)) {
            if (!displayOptions_.showMembranes || displayStyle_.membraneOpacity==0. || e.subnodeIds.size()!=3) continue;
            SurfaceTriangle tri;
            bool ok=true;
            for (int k=0;k<3;++k) {
                tri.nodes[k]=e.subnodeIds[k];
                ok=world(tri.nodes[k],&tri.points[k]) && ok;
            }
            if (!ok) continue;
            tri.material=qHashMulti(size_t(0),e.analysisType,e.stiffness,e.thickness,e.poissonRatio,
                e.membraneMaterialModel,e.membraneE1,e.membraneE2,e.membraneG12,e.membraneNu12,e.membraneMaterialAngle);
            surfaces.push_back(tri);
            if (selected) materials.push_back(highlightMaterial);
            else materials.emplace_back(membraneFabricColor(e,1.f,false,false),.03f,.72f,e.appearance);
            continue;
        }
        if (!gt::model::isLineElement(e) && !gt::model::isContactElement(e)) continue;
        const bool cable=gt::model::isCableRole(e.role);
        QColor color = cable ? (displayStyle_.useDefaultCableColor ? QColor("#16f5df") : displayStyle_.cableColor)
                             : (displayStyle_.useDefaultRodColor ? QColor("#829fcb") : displayStyle_.rodColor);
        if (interactive && groupPreviewStyle_.elementColors.count(e.id)) color=colorForElement(e);
        if (gt::model::isAxialSpring(e)) {
            QVector3D a,b;
            if(e.subnodeIds.size()!=2 || !world(e.subnodeIds[0],&a) || !world(e.subnodeIds[1],&b)) continue;
            auto shape=gt::rendering::springGeometry(e,a,b,true);
            StudioMaterial material(interactive?colorForElement(e):baseColorForElement(e),.62f,.33f,e.appearance);
            if(selected || (highlightElements && isElementSegmentHighlighted(e.id,0))) material=highlightMaterial;
            const unsigned base=unsigned(mesh.vertices.size());
            for(const auto& v:shape.vertices) mesh.vertices.push_back({v.centre+v.offset,v.normal,material});
            for(unsigned i:shape.indices) mesh.indices.push_back(base+i);
            continue;
        }
        if (const auto path=gt::rendering::compound::route(*guiModel_,e,world); !path.empty()) {
            for (size_t i=1;i<path.size();++i)
                section(path[i-1],path[i],e,SectionRenderMaterial::Cable,{},color,selected ||
                        isElementSegmentHighlighted(e.id,gt::rendering::compound::routeSegment(e,i,path.size())));
            continue;
        }
        size_t segmentIndex=0;
        for (const auto& edge:elementEdgePairs(e)) {
            const bool highlighted=selected || isElementSegmentHighlighted(e.id,segmentIndex);
            ++segmentIndex;
            hardEdges.insert(surfaceEdgeKey(edge.first,edge.second));
            QVector3D a,b;
            if (world(edge.first,&a) && world(edge.second,&b))
                section(a,b,e,cable?SectionRenderMaterial::Cable:SectionRenderMaterial::Rod,{},color,highlighted);
        }
    }
    const auto normals=smoothSurfaceNormals(surfaces,hardEdges);
    for (size_t i=0;i<surfaces.size();++i) {
        const auto& p=surfaces[i].points;
        const auto& n=normals[i];
        mesh.triangle(p[0],p[1],p[2],n[0],n[1],n[2],materials[i]);
    }
    for (const auto& beam:guiModel_->beamElements()) {
        if (!beam.enabled || !shouldRenderBeamElementBySelection(beam)) continue;
        QVector3D a,b;
        if (!world(beam.startSubnodeId,&a) || !world(beam.endSubnodeId,&b)) continue;
        const auto& y=beam.localYHint;
        const auto color=interactive && previewColorForBeamElement(beam.id).isValid()
            ? previewColorForBeamElement(beam.id) : displayStyle_.beamColor;
        section(a,b,beam,SectionRenderMaterial::Beam,{float(y(0)),float(y(1)),float(y(2))},
                color,isBeamElementSelected(beam.id)||isBeamElementFlashing(beam.id));
    }
    for (const auto& e:guiModel_->superElements()) {
        if (!e.enabled || !shouldRenderSuperElementBySelection(e)) continue;
        const StudioMaterial mat=highlightElements && isSuperElementSelected(e.id)
            ? highlightMaterial : StudioMaterial(superElementVisualColor(),.25f,.45f);
        for (const auto& edge:superElementEdgePairs(e)) {
            QVector3D a,b;
            if (world(edge.first,&a) && world(edge.second,&b)) mesh.tube(a,b,minSize,mat);
        }
    }
    return studio_->draw(mesh,view,renderSettings_,key);
}


bool SceneViewportWidget::renderSceneModernGL(const QRectF& canvasRect,
                                              const QRectF& safeRect,
                                              const ProjectionFrame& projection,
                                              const std::vector<ProjectedSubnode>& projectedPoints,
                                              bool imageExport) {
    if (sceneBatchShaderProgram_ == nullptr || guiModel_ == nullptr || !projection.hasGeometry) {
        return false;
    }
    ensureModelCache();
    sceneRenderCanvasSize_ = canvasRect.size();
    const QPointF effectivePanOffset = scaledPanOffsetForCanvas(canvasRect);

    ProjectionFrame frame=projection;
    // The anchor fixes framing for playback. A robot can leave its initial
    // bounds even while perfectly centered by a following camera. Enlarge
    // only the Z range, preserving pixel placement for picking and overlays.
    if (renderSettings_.studio() && projectionAnchorModel_ && projectionAnchorModel_!=guiModel_) {
        float reach2=0.f;
        for (const auto& node:guiModel_->generalizedNodes()) {
            for (const auto& v:node.meshVertices) reach2=std::max(reach2,(v-frame.center).lengthSquared());
            for (const auto& v:node.subnodes) reach2=std::max(reach2,(v.localCoord-frame.center).lengthSquared());
        }
        frame.extent=std::max(frame.extent,1.15f*std::sqrt(reach2));
    }
    studioRendered_ = renderStudio(canvasRect, safeRect, frame, effectivePanOffset, imageExport);

    glEnable(GL_DEPTH_TEST);
    glDepthFunc(GL_LEQUAL);
    glDepthMask(GL_TRUE);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    if (animationPlaybackActive_) {
        glDisable(GL_LINE_SMOOTH);
    } else {
        glEnable(GL_LINE_SMOOTH);
        glHint(GL_LINE_SMOOTH_HINT, GL_NICEST);
    }

    // —— 顶点世界坐标来源：模型缓存（projectedPoints 的 modelPoint 就取自这里），回退模型 ——
    const auto worldOf = [&](int subnodeId, QVector3D* out) -> bool {
        const auto it2 = modelCache_.subnodeCoords.find(subnodeId);
        if (it2 != modelCache_.subnodeCoords.end()) {
            *out = it2->second;
            return true;
        }
        const gt::model::Subnode* s = guiModel_->findSubnode(subnodeId);
        if (s != nullptr) {
            *out = s->localCoord;
            return true;
        }
        return false;
    };
    // 投影点图（供仍走旧路径的截面/主方向渲染复用）。
    const std::unordered_map<int, QPointF>& projectedPointMap = framePointMap(projectedPoints);

    const auto makeVertex = [](const QVector3D& p, const QColor& c) {
        SceneBatchVertex v;
        v.position[0] = p.x();
        v.position[1] = p.y();
        v.position[2] = p.z();
        v.color[0] = static_cast<float>(c.redF());
        v.color[1] = static_cast<float>(c.greenF());
        v.color[2] = static_cast<float>(c.blueF());
        v.color[3] = static_cast<float>(c.alphaF());
        return v;
    };
    // Selection lives above the cached lighting pass. It can change while the
    // model, shadow map and camera stay fixed. Keep presentation exports clean.
    if (studioRendered_) {
        const bool presentation = renderSettings_.mode == gt::rendering::RenderMode::Presentation;
        if (renderSettings_.transparentBackground || (presentation && imageExport)) return true;

        const bool geometrySelection = geometryLayerActive() && !geometryLayer_->selectedIds().isEmpty();
        const bool showOwners = displayOptions_.showEntities &&
            (geometrySelection || !selectedOwnerIds_.isEmpty() || !highlightedOwnerIds_.isEmpty() || !flashingOwnerIds_.isEmpty());
        const bool showSolids = presentation && geometrySelection;
        if (showOwners || showSolids) {
            const QColor tint(255, 197, 42, 61);
            const QColor halo(255, 180, 18, 144);
            const QColor line(255, 252, 192);
            std::vector<SceneBatchVertex> fills, glow, outlines;
            const auto edge = [&](const QVector3D& a, const QVector3D& b) {
                glow.push_back(makeVertex(a, halo));
                glow.push_back(makeVertex(b, halo));
                outlines.push_back(makeVertex(a, line));
                outlines.push_back(makeVertex(b, line));
            };
            if (showOwners) {
                const auto direction = applyInverseViewRotation(QVector3D(0, 1, 0), QVector3D());
                for (const auto& node : guiModel_->generalizedNodes()) {
                    if (!(isOwnerSelected(node.id) || isOwnerHighlighted(node.id))
                        || !shouldRenderOwnerBySelection(node)) continue;
                    const auto& topology = runtimeNodeTopology(node, guiModel_, true);
                    const auto& points = topology.vertices;
                    const auto valid = [&](int id) { return id >= 0 && size_t(id) < points.size(); };
                    for (const auto& face : topology.faces) {
                        if (!valid(face[0]) || !valid(face[1]) || !valid(face[2])) continue;
                        for (int id : face) fills.push_back(makeVertex(points[id], tint));
                    }
                    for (const auto& e : selectionGlowEdges(topology, direction)) {
                        if (valid(e[0]) && valid(e[1])) edge(points[e[0]], points[e[1]]);
                    }
                }
            }
            // The normal geometry overlay is hidden in presentation mode.
            if (showSolids) {
                for (const auto& item : geometryLayer_->items()) {
                    if (item.kind == gt::geometry::GeometryViewLayer::ItemKind::RetainedMesh
                        || item.ghost || !geometryLayer_->selectedIds().contains(item.id)) continue;
                    for (const auto& polyline : item.edges) {
                        for (size_t i = 1; i < polyline.size(); ++i) edge(polyline[i - 1], polyline[i]);
                    }
                    for (const auto& segment : geometryLayer_->selectionOutline(item)) edge(segment[0], segment[1]);
                }
            }
            glDepthMask(GL_FALSE);
            glBlendFuncSeparate(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA, GL_ONE, GL_ONE_MINUS_SRC_ALPHA);
            drawSceneBatch(GL_TRIANGLES, safeRect, frame, effectivePanOffset, 1.0e-5f, fills);
            drawSceneBatch(GL_LINES, safeRect, frame, effectivePanOffset, 0.001f, glow, 6.2f);
            drawSceneBatch(GL_LINES, safeRect, frame, effectivePanOffset, 0.001f, outlines, 2.2f);
            glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
            glDepthMask(GL_TRUE);
        }
        if (presentation) return true;
    }

    const auto makeLit = [](const QVector3D& p, const QVector3D& n, const QColor& c) {
        SceneLitVertex v;
        v.position[0] = p.x(); v.position[1] = p.y(); v.position[2] = p.z();
        v.normal[0] = n.x(); v.normal[1] = n.y(); v.normal[2] = n.z();
        v.color[0] = static_cast<float>(c.redF());
        v.color[1] = static_cast<float>(c.greenF());
        v.color[2] = static_cast<float>(c.blueF());
        v.color[3] = static_cast<float>(c.alphaF());
        return v;
    };

    const bool largeElementSelection = selectedElementIds_.size() > 300;

    // —— 1) 棋盘格地面 ——
    if (!studioRendered_ && !selectionOnlyActive() && displayOptions_.showGround && groundPlaneDisplay_.enabled) {
        const double groundZ = groundPlaneDisplay_.z;
        const double cx = static_cast<double>(frame.center.x());
        const double cy = static_cast<double>(frame.center.y());
        const double pixelToWorld =
            (frame.scale * zoomScale_) > 1.0e-6 ? 1.0 / static_cast<double>(frame.scale * zoomScale_) : 1.0;
        const double screenDiag = std::hypot(safeRect.width(), safeRect.height());
        const double panWorld = std::hypot(effectivePanOffset.x(), effectivePanOffset.y()) * pixelToWorld;
        const double coverHalf = screenDiag * pixelToWorld + panWorld + static_cast<double>(frame.extent);
        auto niceNumber = [](double value) {
            if (!(value > 0.0) || !std::isfinite(value)) {
                return 1.0;
            }
            const double base = std::pow(10.0, std::floor(std::log10(value)));
            const double frac = value / base;
            return (frac >= 5.0 ? 5.0 : (frac >= 2.0 ? 2.0 : 1.0)) * base;
        };
        auto nextNice = [](double c) {
            const double base = std::pow(10.0, std::floor(std::log10(c) + 1.0e-9));
            const double frac = c / base;
            return (frac < 1.5 ? 2.0 : (frac < 3.5 ? 5.0 : 10.0)) * base;
        };
        double cell = niceNumber(std::max(1.0, static_cast<double>(frame.extent)) / 10.0);
        constexpr int kMaxCellsPerSide = 34;
        int cells = static_cast<int>(std::ceil(coverHalf / std::max(cell, 1.0e-6)));
        for (int guard = 0; cells > kMaxCellsPerSide && guard < 14; ++guard) {
            cell = nextNice(cell);
            cells = static_cast<int>(std::ceil(coverHalf / std::max(cell, 1.0e-6)));
        }
        cells = std::clamp(cells, 2, kMaxCellsPerSide);
        const double gridHalf = std::max(1.0e-6, cells * cell);
        const QColor lightTile(110, 128, 144);
        const QColor darkTile(84, 100, 115);
        constexpr double kTileAlpha = 0.34;
        std::vector<SceneBatchVertex> ground;
        ground.reserve(static_cast<std::size_t>((2 * cells) * (2 * cells)) * 6);
        auto groundVertex = [&](double wx, double wy, QColor tile) {
            const double distFrac = std::hypot(wx - cx, wy - cy) / gridHalf;
            const double fade = std::clamp(1.15 - 0.55 * distFrac, 0.0, 1.0);
            tile.setAlphaF(kTileAlpha * fade);
            return makeVertex(QVector3D(static_cast<float>(wx), static_cast<float>(wy),
                                        static_cast<float>(groundZ)),
                              tile);
        };
        for (int ix = -cells; ix < cells; ++ix) {
            const double x0 = cx + ix * cell;
            const double x1 = x0 + cell;
            for (int iy = -cells; iy < cells; ++iy) {
                const double y0 = cy + iy * cell;
                const double y1 = y0 + cell;
                const QColor tile = (((ix + iy) & 1) == 0) ? lightTile : darkTile;
                const SceneBatchVertex v00 = groundVertex(x0, y0, tile);
                const SceneBatchVertex v10 = groundVertex(x1, y0, tile);
                const SceneBatchVertex v11 = groundVertex(x1, y1, tile);
                const SceneBatchVertex v01 = groundVertex(x0, y1, tile);
                ground.push_back(v00);
                ground.push_back(v10);
                ground.push_back(v11);
                ground.push_back(v00);
                ground.push_back(v11);
                ground.push_back(v01);
            }
        }
        glDepthMask(GL_FALSE);
        drawSceneBatch(GL_TRIANGLES, safeRect, frame, effectivePanOffset, -1.0e-4f, ground);
        glDepthMask(GL_TRUE);
    }

    // —— 1b) 几何工作区的工作平面网格（最底层）——
    if (!studioRendered_ && geometryLayerActive()) {
        renderGeometryLayerGridGL(safeRect, frame, effectivePanOffset);
    }

    // —— 2) 广义节点实体（表面 + 高亮线框 + 基础线框）——
    if (!studioRendered_ && displayOptions_.showEntities) {
        // 世界坐标下的视线方向（指向场景内），选中刚体的外轮廓按它求。
        const QVector3D viewDirection = applyInverseViewRotation(QVector3D(0.0f, 1.0f, 0.0f), QVector3D(0.0f, 0.0f, 0.0f));
        // 未选中的刚体一次性进缓存（缩放/旋转只改 uniform）；下面只逐帧画选中/悬停的。
        ensureRigidBodyCache();
        drawRigidBodyCache(safeRect, frame, effectivePanOffset);
        for (const auto& node : guiModel_->generalizedNodes()) {
            if (!shouldRenderOwnerBySelection(node) || rigidBodyCachedOwner(node.id)) {
                continue;
            }
            const RuntimeNodeTopology& topology = runtimeNodeTopology(node, guiModel_, displayOptions_.showSolidEdges);
            if (!topology.hasRenderableEntity()) {
                continue;
            }
            const bool highlightedOwner = isOwnerHighlighted(node.id) || isOwnerSelected(node.id);
            const QColor previewOwnerColor = previewColorForOwner(node.id);
            const bool useRenderableGeometry = displayOptions_.showSolidEdges || usesGeometryEdges(node);

            if (topology.hasSurface()) {
                // 选中/悬停不改表面颜色，只靠下面的棱线发光表示。
                const QColor baseFillColor = rigidSurfaceFill(displayStyle_, displayOptions_.showActualSections,
                                                              previewOwnerColor, useRenderableGeometry, node.appearance);
                std::vector<QColor> componentColors;
                if (!node.meshParts.isEmpty() && !previewOwnerColor.isValid()) {
                    componentColors.assign(topology.vertices.size(), baseFillColor);
                    gt::rendering::compound::paint(node, componentColors);
                }
                // 刚体表面：逐角法向（B-rep 面内平滑、折边处分开）+ 逐像素光照，曲面上看不到三角形。
                // 顶点数据与相机无关，旋转/缩放时不必在 CPU 上逐顶点重算明暗。
                const float contourAlpha =
                    displayOptions_.showActualSections ? 1.0f : (useRenderableGeometry ? 0.82f : 0.70f);
                const bool smoothNormals = topology.cornerNormals.size() == topology.faces.size();
                const int meshVertexCount = static_cast<int>(topology.vertices.size());
                std::vector<SceneLitVertex> surface;
                surface.reserve(topology.faces.size() * 3);
                for (std::size_t faceIndex = 0; faceIndex < topology.faces.size(); ++faceIndex) {
                    const auto& face = topology.faces[faceIndex];
                    if (face[0] < 0 || face[1] < 0 || face[2] < 0 || face[0] >= meshVertexCount
                        || face[1] >= meshVertexCount || face[2] >= meshVertexCount) {
                        continue;
                    }
                    QVector3D flatNormal(0.0f, 0.0f, 1.0f);
                    if (!smoothNormals) {
                        const QVector3D cross = QVector3D::crossProduct(
                            topology.vertices[static_cast<std::size_t>(face[1])] - topology.vertices[static_cast<std::size_t>(face[0])],
                            topology.vertices[static_cast<std::size_t>(face[2])] - topology.vertices[static_cast<std::size_t>(face[0])]);
                        if (cross.lengthSquared() > 1.0e-20f) {
                            flatNormal = gt::rendering::unitVector(cross);
                        }
                    }
                    for (int vertexIdx = 0; vertexIdx < 3; ++vertexIdx) {
                        const std::size_t index = static_cast<std::size_t>(face[vertexIdx]);
                        QColor vertexColor = componentColors.empty() ? baseFillColor : componentColors[index];
                        QColor contourColor;
                        if (tryNodalScalarColorForNodePoint(node, topology.vertices[index], contourAlpha,
                                                            &contourColor)) {
                            vertexColor = contourColor;
                        }
                        surface.push_back(makeLit(topology.vertices[index],
                                                  smoothNormals ? topology.cornerNormals[faceIndex][static_cast<std::size_t>(vertexIdx)]
                                                                : flatNormal,
                                                  vertexColor));
                    }
                }
                glDepthMask(displayOptions_.showActualSections ? GL_TRUE : GL_FALSE);
                if (displayOptions_.showActualSections) {
                    glDisable(GL_BLEND);
                }
                // 网格实体是法向朝外的闭合面：剔除背面。默认显示下刚体半透明且不写深度，不剔除时
                // 后画的背面三角形会按网格顺序盖在正面上，逐像素光照下成一块块暗斑。
                const bool cullBackFaces = gt::model::isMeshSolidKind(node.kind);
                if (cullBackFaces) {
                    glEnable(GL_CULL_FACE);
                    glFrontFace(GL_CCW);
                    glCullFace(GL_BACK);
                }
                // 刚体：中等金属感、偏哑光；光源相对视点固定（主光左上前方）。
                drawSceneLitBatch(safeRect, frame, effectivePanOffset, 0.0f, surface, 0.18f, 0.55f);
                if (cullBackFaces) {
                    glDisable(GL_CULL_FACE);
                }
                if (displayOptions_.showActualSections) {
                    glEnable(GL_BLEND);
                    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
                }
                glDepthMask(GL_TRUE);
            }

            // 选中时发光的是棱线加视线下的外轮廓，不选中只画棱线。
            std::vector<std::array<int, 2>> glowEdges;
            if (highlightedOwner) {
                glowEdges = selectionGlowEdges(topology, viewDirection);
            }
            const std::vector<std::array<int, 2>>& lineEdges = highlightedOwner ? glowEdges : topology.edges;

            if (highlightedOwner && !glowEdges.empty()) {
                std::vector<SceneBatchVertex> glow;
                const QColor glowColor = displayOptions_.showSolidEdges
                    ? QColor(255, 180, 18, 144)
                    : QColor(selectedGlowColor().red(), selectedGlowColor().green(), selectedGlowColor().blue(), 61);
                for (const auto& edge : glowEdges) {
                    if (edge[0] < 0 || edge[1] < 0
                        || edge[0] >= static_cast<int>(topology.vertices.size())
                        || edge[1] >= static_cast<int>(topology.vertices.size())) {
                        continue;
                    }
                    glow.push_back(makeVertex(topology.vertices[static_cast<std::size_t>(edge[0])], glowColor));
                    glow.push_back(makeVertex(topology.vertices[static_cast<std::size_t>(edge[1])], glowColor));
                }
                // 光晕不写深度：宽条插值出的深度比芯线略近，写了会把芯线挡成一段段的虚线。
                glDepthMask(GL_FALSE);
                drawSceneBatch(GL_LINES, safeRect, frame, effectivePanOffset, 1.0e-4f, glow, 6.2f);
                glDepthMask(GL_TRUE);
            }

            if (!lineEdges.empty()) {
                QColor wireColor;
                if (highlightedOwner) {
                    wireColor = QColor(selectedCoreColor().red(), selectedCoreColor().green(),
                                       selectedCoreColor().blue(), 255);
                } else {
                    wireColor = rigidEdgeColor(displayOptions_.showActualSections, previewOwnerColor,
                                               useRenderableGeometry);
                }
                std::vector<SceneBatchVertex> wire;
                for (const auto& edge : lineEdges) {
                    if (edge[0] < 0 || edge[1] < 0
                        || edge[0] >= static_cast<int>(topology.vertices.size())
                        || edge[1] >= static_cast<int>(topology.vertices.size())) {
                        continue;
                    }
                    wire.push_back(makeVertex(topology.vertices[static_cast<std::size_t>(edge[0])], wireColor));
                    wire.push_back(makeVertex(topology.vertices[static_cast<std::size_t>(edge[1])], wireColor));
                }
                if (displayOptions_.showActualSections) {
                    glDisable(GL_BLEND);
                }
                drawSceneBatch(GL_LINES, safeRect, frame, effectivePanOffset, 1.0e-4f, wire,
                               highlightedOwner ? (displayOptions_.showSolidEdges ? 2.2f : 1.8f)
                                                : (useRenderableGeometry ? 1.2f : 1.0f));
                if (displayOptions_.showActualSections) {
                    glEnable(GL_BLEND);
                    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
                }
            }
        }
    }

    // —— 3) 参考模型线框 ——
    if (!selectionOnlyActive() && displayOptions_.showReference && referenceModel_ != nullptr) {
        std::vector<SceneBatchVertex> refWire;
        const QColor refColor = isLightBackgroundStyle(displayStyle_)
                                    ? QColor(115, 128, 144, 135)
                                    : QColor(255, 255, 255, 90);
        for (const auto& element : referenceModel_->elements()) {
            for (const auto& edge : elementEdgePairs(element)) {
                const gt::model::Subnode* sa = referenceModel_->findSubnode(edge.first);
                const gt::model::Subnode* sb = referenceModel_->findSubnode(edge.second);
                if (sa == nullptr || sb == nullptr) {
                    continue;
                }
                if(shapedMember(*referenceModel_,element)) {
                    for(const auto& line:memberLines(*referenceModel_,element)) {
                        refWire.push_back(makeVertex(line.a,refColor));
                        refWire.push_back(makeVertex(line.b,refColor));
                    }
                    continue;
                }
                refWire.push_back(makeVertex(sa->localCoord, refColor));
                refWire.push_back(makeVertex(sb->localCoord, refColor));
            }
        }
        drawSceneBatch(GL_LINES, safeRect, frame, effectivePanOffset, 0.0f, refWire, 1.0f);
    }

    // —— 4) 膜（平铺半透明，逐像素织物光照）——
    if (!studioRendered_ && displayOptions_.showMembranes && displayStyle_.membraneOpacity != 0.0 && !displayOptions_.showActualSections) {
        std::vector<SceneLitVertex> membrane;
        for (const auto& element : guiModel_->elements()) {
            if (!shouldRenderElementBySelection(element)) {
                continue;
            }
            if (!gt::model::isMembraneElement(element) || element.subnodeIds.size() != 3) {
                continue;
            }
            QVector3D wa;
            QVector3D wb;
            QVector3D wc;
            if (!worldOf(element.subnodeIds[0], &wa) || !worldOf(element.subnodeIds[1], &wb)
                || !worldOf(element.subnodeIds[2], &wc)) {
                continue;
            }
            QVector3D normal = QVector3D::crossProduct(wb - wa, wc - wa); // 世界面法线
            if (normal.lengthSquared() > 1.0e-12f) {
                normal.normalize();
            } else {
                normal = QVector3D(0.0f, 0.0f, 1.0f);
            }
            const bool emphasized = isElementSelected(element.id) || isElementHighlighted(element.id);
            const float membraneAlpha = static_cast<float>(displayStyle_.membraneOpacity.value_or(emphasized ? 0.56 : 0.36));
            QColor fillColor = colorForElement(element);
            fillColor.setAlphaF(membraneAlpha);
            const int subIds[3] = {element.subnodeIds[0], element.subnodeIds[1], element.subnodeIds[2]};
            const QVector3D worlds[3] = {wa, wb, wc};
            for (int i = 0; i < 3; ++i) {
                QColor vertexColor;
                if (!tryNodalScalarColorForSubnode(subIds[i], membraneAlpha, &vertexColor)) {
                    vertexColor = fillColor;
                }
                membrane.push_back(makeLit(worlds[i], normal, vertexColor));
            }
        }
        glEnable(GL_BLEND);
        glBlendFuncSeparate(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA, GL_ONE, GL_ONE_MINUS_SRC_ALPHA);
        glDepthMask(displayStyle_.membraneOpacity == 1.0 ? GL_TRUE : GL_FALSE);
        // 膜：非金属织物，高粗糙（弱而柔的高光）。
        drawSceneLitBatch(safeRect, frame, effectivePanOffset, 0.0f, membrane, 0.0f, 0.94f);
        glDepthMask(GL_TRUE);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    }

    // —— 5) 实际截面（复用已有 GPU 截面渲染路径）——
    if (!studioRendered_) renderActualSectionsGL(safeRect, frame, projectedPointMap, effectivePanOffset);

    // —— 6) 膜（实际截面模式：不透明布面，逐像素织物光照）——
    if (!studioRendered_ && displayOptions_.showMembranes && displayStyle_.membraneOpacity != 0.0 && displayOptions_.showActualSections) {
        const quint64 signature = computeWireframeCacheSignature();
        bool upload = !membraneSurfaceValid_ || membraneSurfaceSignature_ != signature;
        if (upload) {
            std::vector<gt::rendering::SurfaceTriangle> triangles;
            std::vector<QColor> colors;
            std::unordered_set<quint64> hardEdges;
            triangles.reserve(guiModel_->elements().size());
            colors.reserve(guiModel_->elements().size());
            for (const auto& element : guiModel_->elements()) {
                if (gt::model::isLineElement(element)) {
                    for (const auto& edge : elementEdgePairs(element)) {
                        hardEdges.insert(gt::rendering::surfaceEdgeKey(edge.first, edge.second));
                    }
                }
                if (!gt::model::isMembraneElement(element) || element.subnodeIds.size() != 3
                    || !shouldRenderElementBySelection(element)) continue;
                gt::rendering::SurfaceTriangle triangle;
                bool valid = true;
                for (int k = 0; k < 3; ++k) {
                    triangle.nodes[k] = element.subnodeIds[k];
                    valid = worldOf(triangle.nodes[k], &triangle.points[k]) && valid;
                }
                if (!valid) continue;
                triangle.material = qHashMulti(size_t(0), element.analysisType, element.stiffness,
                    element.thickness, element.poissonRatio, element.membraneMaterialModel,
                    element.membraneE1, element.membraneE2, element.membraneG12,
                    element.membraneNu12, element.membraneMaterialAngle);
                triangles.push_back(triangle);
                colors.push_back(membraneFabricColor(element, 1.0f,
                    isElementSelected(element.id) || isElementHighlighted(element.id), false));
            }
            const auto normals = gt::rendering::smoothSurfaceNormals(triangles, hardEdges);
            membraneSurfaceVertices_.clear();
            membraneSurfaceVertices_.reserve(triangles.size() * 3);
            for (size_t i = 0; i < triangles.size(); ++i) for (int k = 0; k < 3; ++k) {
                membraneSurfaceVertices_.push_back(makeLit(triangles[i].points[k], normals[i][k], colors[i]));
            }
            membraneSurfaceSignature_ = signature;
            membraneSurfaceValid_ = true;
        }
        if (!membraneSurfaceBuffer_.isCreated() && membraneSurfaceBuffer_.create()) {
            membraneSurfaceBuffer_.setUsagePattern(QOpenGLBuffer::DynamicDraw);
            upload = true;
        }
        QOpenGLBuffer* surfaceBuffer = membraneSurfaceBuffer_.isCreated() ? &membraneSurfaceBuffer_ : nullptr;
        const float opacity = static_cast<float>(displayStyle_.membraneOpacity.value_or(1.0));
        glEnable(GL_BLEND);
        glBlendFuncSeparate(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA, GL_ONE, GL_ONE_MINUS_SRC_ALPHA);
        glDepthMask(opacity >= 1.0f ? GL_TRUE : GL_FALSE);
        // 膜材透光：太阳在另一侧时透过约 60% 的光（真实感光照下才起作用）。实际膜材透光率只有
        // 一到两成，但背光面的环境光这里给得很低，按真实比例膜底会发灰。
        drawSceneLitBatch(safeRect, frame, effectivePanOffset, 0.0f,
                          membraneSurfaceVertices_, 0.0f, 0.88f, surfaceBuffer, upload, 0.6f, opacity);
        glDepthMask(GL_TRUE);
        glEnable(GL_BLEND);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    }

    // —— 7) 膜主应力方向（沿用现有绘制）——
    renderMembranePrincipalDirectionsGL(safeRect, frame, effectivePanOffset);

    // —— 8) 选中/高亮单元的外发光描边 ——
    // 选中与闪烁的线段按线宽分桶收集一次：只查这些 id（走到这里时至多三百来个），不遍历全部单元；
    // 发光在主线框之前画，强调线与芯线在其后画，每桶各一次绘制调用。
    struct EmphasisBucket {
        float lineWidth = 1.0f;
        std::vector<SceneBatchVertex> glow;
        std::vector<SceneBatchVertex> accent;
        std::vector<SceneBatchVertex> core;
    };
    std::map<int, EmphasisBucket> emphasisByWidth; // key = round(线宽*100)
    if (!largeElementSelection
        && (!selectedElementIds_.isEmpty() || !flashingElementIds_.isEmpty() || flashingElementSegmentElementId_ > 0)) {
        std::vector<int> emphasizedIds(selectedElementIds_.begin(), selectedElementIds_.end());
        emphasizedIds.insert(emphasizedIds.end(), flashingElementIds_.begin(), flashingElementIds_.end());
        if (flashingElementSegmentElementId_ > 0) {
            emphasizedIds.push_back(flashingElementSegmentElementId_);
        }
        std::sort(emphasizedIds.begin(), emphasizedIds.end());
        emphasizedIds.erase(std::unique(emphasizedIds.begin(), emphasizedIds.end()), emphasizedIds.end());
        const QColor glowColor = QColor::fromRgbF(1.0, 0.96, 0.22, 0.52);
        const QColor accentColor = QColor::fromRgbF(1.0, 0.98, 0.40, 0.96);
        const QColor coreColor = QColor::fromRgbF(1.0, 1.0, 0.98, 1.0);
        for (int elementId : emphasizedIds) {
            const gt::model::Element* elementPtr = guiModel_->findElement(elementId);
            if (elementPtr == nullptr) {
                continue;
            }
            const gt::model::Element& element = *elementPtr;
            if (!shouldRenderElementBySelection(element)) {
                continue;
            }
            if (gt::model::isMembraneElement(element) && !displayOptions_.showMembranes) {
                continue;
            }
            if (displayOptions_.showActualSections
                && (gt::model::isLineElement(element) || !shouldDrawElementLinework(element))) {
                continue;
            }
            const auto edges = elementEdgePairs(element);
            if (edges.empty()) {
                continue;
            }
            const bool wholeElement = isElementSelected(element.id) || isElementHighlighted(element.id);
            const ElementVisualStyle style = elementVisualStyle(element, displayStyle_);
            EmphasisBucket* bucket = nullptr;
            for (std::size_t edgeIndex = 0; edgeIndex < edges.size(); ++edgeIndex) {
                if (!wholeElement && !isElementSegmentHighlighted(element.id, edgeIndex)) {
                    continue;
                }
                QVector3D wa;
                QVector3D wb;
                if (!worldOf(edges[edgeIndex].first, &wa) || !worldOf(edges[edgeIndex].second, &wb)) {
                    continue;
                }
                if (bucket == nullptr) {
                    bucket = &emphasisByWidth[static_cast<int>(std::lround(style.lineWidth * 100.0f))];
                    bucket->lineWidth = style.lineWidth;
                }
                auto emphasize=[&](const QVector3D& p) {
                    bucket->glow.push_back(makeVertex(p,glowColor));
                    bucket->accent.push_back(makeVertex(p,accentColor));
                    bucket->core.push_back(makeVertex(p,coreColor));
                };
                if (shapedMember(*guiModel_,element)) {
                    for(const auto& segment:memberLines(*guiModel_,element)) if(segment.segment==edgeIndex) {
                        emphasize(segment.a);
                        emphasize(segment.b);
                    }
                } else {
                    emphasize(wa);
                    emphasize(wb);
                }
            }
        }
    }
    for (const auto& [widthKey, bucket] : emphasisByWidth) {
        Q_UNUSED(widthKey);
        drawSceneBatch(GL_LINES, safeRect, frame, effectivePanOffset, 0.0f, bucket.glow,
                       bucket.lineWidth + (bucket.lineWidth >= 6.0f ? 5.0f : 4.2f));
    }

    // —— 9) 线单元主线框：VBO 缓存（几何/颜色与相机无关，签名不变时跨帧复用，旋转/缩放/平移零重建）——
    if (!studioRendered_) {
        ensureWireframeCache();
        drawWireframeCache(safeRect, frame, effectivePanOffset);
    }

    // —— 10) 选中/高亮单元的强调线 + 芯线 ——
    for (const auto& [widthKey, bucket] : emphasisByWidth) {
        Q_UNUSED(widthKey);
        drawSceneBatch(GL_LINES, safeRect, frame, effectivePanOffset, 2.0e-4f, bucket.accent,
                       std::max(2.8f, bucket.lineWidth * 0.72f));
    }
    for (const auto& [widthKey, bucket] : emphasisByWidth) {
        Q_UNUSED(widthKey);
        drawSceneBatch(GL_LINES, safeRect, frame, effectivePanOffset, 3.0e-4f, bucket.core,
                       std::max(2.1f, bucket.lineWidth * 0.58f));
    }

    // —— 11) 超级单元 ——
    if (!studioRendered_) {
        for (const auto& superElement : guiModel_->superElements()) {
            if (!superElement.enabled || !shouldRenderSuperElementBySelection(superElement)) {
                continue;
            }
            QColor superColor = isSuperElementSelected(superElement.id) ? QColor(255, 238, 70, 255)
                                                                        : superElementVisualColor();
            if (displayOptions_.showActualSections) {
                superColor = opaqueColor(superColor);
            }
            std::vector<SceneBatchVertex> superBatch;
            for (const auto& edge : superElementEdgePairs(superElement)) {
                QVector3D wa;
                QVector3D wb;
                if (!worldOf(edge.first, &wa) || !worldOf(edge.second, &wb)) {
                    continue;
                }
                superBatch.push_back(makeVertex(wa, superColor));
                superBatch.push_back(makeVertex(wb, superColor));
            }
            drawSceneBatch(GL_LINES, safeRect, frame, effectivePanOffset, 4.0e-4f, superBatch,
                           isSuperElementSelected(superElement.id) ? superElementLineWidth() + 2.4f
                                                                   : superElementLineWidth());
        }
    }

    // —— 12) 梁单元 ——
    if (!studioRendered_) {
        ensureBeamLineCache();
        drawBeamLineCache(safeRect, frame, effectivePanOffset);
    }

    // —— 13) 子节点/节点（无深度测试，发光 + 芯点）——
    glDisable(GL_DEPTH_TEST);
    const QColor glowColor(selectedGlowColor().red(), selectedGlowColor().green(),
                           selectedGlowColor().blue(), 61);
    const float nodeCorePixels = nodeCorePixelSize(frame);
    const float nodeGlowPixels = nodeGlowPixelSize(nodeCorePixels);
    if (shouldRenderSubnodes()) {
        std::vector<SceneBatchVertex> ghostPoints;
        std::vector<SceneBatchVertex> glowPoints;
        std::vector<SceneBatchVertex> corePoints;
        QColor accentGlow = spotlightNodeAccent_;
        accentGlow.setAlpha(80);
        for (const ProjectedSubnode& point : projectedPoints) {
            if (!displayOptions_.showNodes && !isDisplaySubnodeSelected(point.id)) continue;
            if (selectionOnlyActive() && !selectionFilterHasSubnode(point.id)) {
                continue;
            }
            const int ownerId = cachedOwnerIdForSubnode(point.id);
            if (!hiddenSubnodeOwnerIds_.isEmpty() && hiddenSubnodeOwnerIds_.contains(ownerId)) {
                continue;
            }
            if (spotlightThinGhosts_ && !isDisplaySubnodeSelected(point.id) && isSubnodeGhostedBySpotlight(point.id)) {
                ghostPoints.push_back(makeVertex(point.modelPoint, spotlightGhostNodeColor()));
                continue;
            }
            if (isDisplaySubnodeSelected(point.id) || isOwnerHighlighted(ownerId)) {
                glowPoints.push_back(makeVertex(point.modelPoint, glowColor));
            } else if (spotlightAccentActive()) {
                glowPoints.push_back(makeVertex(point.modelPoint, accentGlow));
            }
            const QColor previewSubnodeColor = previewColorForSubnode(point.id);
            QColor coreColor;
            if (isDisplaySubnodeSelected(point.id)) {
                coreColor = selectedCoreColor();
            } else if (spotlightAccentActive()) {
                coreColor = spotlightNodeAccent_;
            } else if (previewSubnodeColor.isValid()) {
                coreColor = previewSubnodeColor;
            } else if (isOwnerHighlighted(ownerId)) {
                coreColor = QColor(255, 244, 138);
            } else {
                QColor nodalColor;
                coreColor = tryNodalScalarColorForSubnode(point.id, 1.0f, &nodalColor)
                                ? nodalColor
                                : QColor(54, 211, 255);
            }
            corePoints.push_back(makeVertex(point.modelPoint, coreColor));
        }
        if (!ghostPoints.empty()) {
            drawSceneBatch(GL_POINTS, safeRect, frame, effectivePanOffset, 0.0f, ghostPoints,
                           std::max(2.5f, nodeCorePixels * 0.5f));
        }
        if (!glowPoints.empty()) {
            drawSceneBatch(GL_POINTS, safeRect, frame, effectivePanOffset, 0.0f, glowPoints, nodeGlowPixels);
        }
        if (!corePoints.empty()) {
            drawSceneBatch(GL_POINTS, safeRect, frame, effectivePanOffset, 0.0f, corePoints, nodeCorePixels);
        }
    } else {
        std::vector<SceneBatchVertex> glowPoints;
        std::vector<SceneBatchVertex> corePoints;
        for (const auto& node : guiModel_->generalizedNodes()) {
            if (!shouldRenderOwnerBySelection(node)) {
                continue;
            }
            if (!displayOptions_.showNodes && isSingleNode(node)) {
                continue;
            }
            if (runtimeNodeTopology(node, guiModel_, displayOptions_.showSolidEdges).hasRenderableEntity()) {
                continue;
            }
            const QVector3D repPoint = representativePointForNode(node);
            if (isOwnerSelected(node.id) || isOwnerHighlighted(node.id)) {
                glowPoints.push_back(makeVertex(repPoint, glowColor));
            }
            const QColor previewOwnerColor = previewColorForOwner(node.id);
            QColor coreColor;
            if (isOwnerSelected(node.id)) {
                coreColor = selectedCoreColor();
            } else if (previewOwnerColor.isValid()) {
                coreColor = previewOwnerColor;
            } else if (isOwnerHighlighted(node.id)) {
                coreColor = QColor(255, 244, 138);
            } else {
                QColor nodalColor;
                coreColor = tryNodalScalarColorForOwner(node, 0.95f, &nodalColor)
                                ? nodalColor
                                : QColor(54, 211, 255);
            }
            corePoints.push_back(makeVertex(repPoint, coreColor));
        }
        if (!glowPoints.empty()) {
            drawSceneBatch(GL_POINTS, safeRect, frame, effectivePanOffset, 0.0f, glowPoints, nodeGlowPixels);
        }
        if (!corePoints.empty()) {
            drawSceneBatch(GL_POINTS, safeRect, frame, effectivePanOffset, 0.0f, corePoints, nodeCorePixels);
        }
    }
    glEnable(GL_DEPTH_TEST);

    // —— 14) 几何工作区：几何对象（按深度与结构互相遮挡）；其他工作区：几何的线画成参考虚线 ——
    if (geometryLayerActive()) {
        renderGeometryLayerGL(canvasRect, safeRect, frame, effectivePanOffset);
    } else if (!referenceLines_.empty()) {
        renderReferenceLinesGL(safeRect, frame, effectivePanOffset);
    }

    return true;
}

bool SceneViewportWidget::buildSectionProfiles(const QJsonObject& sectionParameters,
                                               double area,
                                               std::vector<SectionMeshProfile>* profilesOut) const {
    if (profilesOut == nullptr) {
        return false;
    }
    profilesOut->clear();

    auto addPoint = [](SectionMeshProfile* profile, double x, double y) {
        profile->points.push_back(SectionMeshProfilePoint{
            QVector2D(static_cast<float>(x), static_cast<float>(y)),
            QVector2D(0.0f, 1.0f)
        });
    };
    auto makeRect = [&](double width, double height, bool clockwise) {
        SectionMeshProfile profile;
        const double hw = width * 0.5;
        const double hh = height * 0.5;
        if (!clockwise) {
            addPoint(&profile, -hw, -hh);
            addPoint(&profile, hw, -hh);
            addPoint(&profile, hw, hh);
            addPoint(&profile, -hw, hh);
        } else {
            addPoint(&profile, -hw, -hh);
            addPoint(&profile, -hw, hh);
            addPoint(&profile, hw, hh);
            addPoint(&profile, hw, -hh);
        }
        return profile;
    };
    auto addRectanglePiece = [&](double centerX, double centerY, double width, double height) {
        if (!(width > 0.0) || !(height > 0.0)) {
            return;
        }
        SectionMeshProfile profile = makeRect(width, height, false);
        for (SectionMeshProfilePoint& point : profile.points) {
            point.position += QVector2D(static_cast<float>(centerX), static_cast<float>(centerY));
        }
        profilesOut->push_back(std::move(profile));
    };

    const QString shape = sectionParameters.value(QStringLiteral("shape")).toString().trimmed().toLower();
    if (!shape.isEmpty() && shape != QStringLiteral("circular")) {
        // Plate-assembled shapes are drawn about their centroid, which is where
        // the beam axis and the stress recovery place them.
        const gt::sections::SectionGeometry geometry = gt::sections::computeSectionGeometry(sectionParameters);
        if (geometry.valid && !geometry.round) {
            for (const gt::sections::SectionPlate& plate : geometry.plates) {
                addRectanglePiece(plate.centerY, plate.centerZ, plate.width, plate.height);
            }
            if (!profilesOut->empty()) {
                return true;
            }
        }
    }

    double outerDiameter = shape == QStringLiteral("circular")
                               ? positiveJsonNumber(sectionParameters, QStringLiteral("outerDiameter"))
                               : 0.0;
    if (!(outerDiameter > 0.0)) {
        outerDiameter = equivalentCircularDiameterFromArea(area);
    }
    if (!(outerDiameter > 0.0)) {
        return false;
    }

    const int segmentCount = outerDiameter < 0.04 ? 24 : (outerDiameter < 0.18 ? 36 : 48);
    const double outerRadius = outerDiameter * 0.5;
    SectionMeshProfile outer;
    outer.smoothNormals = true;
    outer.points.reserve(static_cast<std::size_t>(segmentCount));
    for (int idx = 0; idx < segmentCount; ++idx) {
        const double angle = 2.0 * 3.14159265358979323846 * static_cast<double>(idx)
                             / static_cast<double>(segmentCount);
        const float x = static_cast<float>(std::cos(angle) * outerRadius);
        const float y = static_cast<float>(std::sin(angle) * outerRadius);
        outer.points.push_back(SectionMeshProfilePoint{QVector2D(x, y), QVector2D(x, y).normalized()});
    }
    profilesOut->push_back(std::move(outer));

    const double innerDiameter = shape == QStringLiteral("circular")
                                     ? positiveJsonNumber(sectionParameters, QStringLiteral("innerDiameter"))
                                     : 0.0;
    if (innerDiameter > 0.0 && innerDiameter < outerDiameter) {
        const double innerRadius = innerDiameter * 0.5;
        SectionMeshProfile inner;
        inner.smoothNormals = true;
        inner.points.reserve(static_cast<std::size_t>(segmentCount));
        for (int idx = segmentCount - 1; idx >= 0; --idx) {
            const double angle = 2.0 * 3.14159265358979323846 * static_cast<double>(idx)
                                 / static_cast<double>(segmentCount);
            const float x = static_cast<float>(std::cos(angle) * innerRadius);
            const float y = static_cast<float>(std::sin(angle) * innerRadius);
            inner.points.push_back(SectionMeshProfilePoint{QVector2D(x, y), -QVector2D(x, y).normalized()});
        }
        profilesOut->push_back(std::move(inner));
    }

    return true;
}

QColor SceneViewportWidget::materialColorForSection(SectionRenderMaterial material) const {
    switch (material) {
    case SectionRenderMaterial::Cable:
        // 镀锌钢绞线的银灰色，比杆件的亮钢色深一档，远看仍能分开。
        return QColor(158, 162, 167, 255);
    case SectionRenderMaterial::Rod:
        return QColor(228, 232, 229, 255);
    case SectionRenderMaterial::Beam:
        return QColor(214, 202, 172, 255);
    }
    return QColor(168, 174, 178, 255);
}

void SceneViewportWidget::appendSectionSegmentGpuMesh(const QVector3D& start,
                                                      const QVector3D& end,
                                                      const QJsonObject& sectionParameters,
                                                      double area,
                                                      const QColor& sourceColor,
                                                      SectionRenderMaterial material,
                                                      const QVector3D& localYHint,
                                                      const ElementScalarStyle::BeamStressState* beamStressState,
                                                      double uniformStressMpa,
                                                      bool selected,
                                                      std::vector<GpuSectionVertex>* verticesOut,
                                                      std::vector<unsigned int>* indicesOut,
                                                      double cablePhase,
                                                      const QVector3D& startMiter,
                                                      const QVector3D& endMiter) const {
    if (verticesOut == nullptr || indicesOut == nullptr) {
        return;
    }
    const QVector3D axis = end - start;
    const float length = axis.length();
    if (!(length > 1.0e-6f)) {
        return;
    }

    std::vector<SectionMeshProfile> profiles;
    if (!buildSectionProfiles(sectionParameters, area, &profiles) || profiles.empty()) {
        return;
    }

    const QVector3D ex = axis.normalized();
    QVector3D ey = localYHint - ex * QVector3D::dotProduct(localYHint, ex);
    if (ey.lengthSquared() <= 1.0e-14f) {
        ey = stablePerpendicular(ex);
    } else {
        ey.normalize();
    }
    const QVector3D ez = QVector3D::crossProduct(ex, ey).normalized();
    ey = QVector3D::crossProduct(ez, ex).normalized();

    Q_UNUSED(sourceColor);
    const QColor baseColor = metalBaseColor(materialColorForSection(material), selected);
    const QVector4D color(static_cast<float>(baseColor.redF()),
                          static_cast<float>(baseColor.greenF()),
                          static_cast<float>(baseColor.blueF()),
                          static_cast<float>(baseColor.alphaF()));
    const float materialCode = material == SectionRenderMaterial::Cable ? 1.0f
                              : material == SectionRenderMaterial::Rod ? 2.0f
                                                                        : 3.0f;
    const double displayDiameter = sectionDisplayDiameter(sectionParameters, area);
    const gt::rendering::StrandLay strandLay = gt::rendering::strandLayForDiameter(displayDiameter);
    const double cablePitch = strandLay.layLength;
    const float strandWires = material == SectionRenderMaterial::Cable
                                  ? static_cast<float>(strandLay.outerWires)
                                  : 0.0f;
    const bool stressContour =
        displayOptions_.showActualSections
        && elementScalarStyle_.enabled
        && (customScalarColorRange_.has_value() || elementScalarStyle_.maxAbsValue > 1.0e-12)
        && elementScalarStyle_.label.contains(QStringLiteral("MPa"), Qt::CaseInsensitive);
    const bool beamStress =
        stressContour
        && beamStressState != nullptr
        && beamStressState->area > 0.0
        && beamStressState->inertiaY > 0.0
        && beamStressState->inertiaZ > 0.0;
    const float stressMode = beamStress ? 2.0f : (stressContour ? 1.0f : 0.0f);
    const QVector4D stress0 = beamStress
                                  ? QVector4D(static_cast<float>(beamStressState->axialForce),
                                              static_cast<float>(beamStressState->startMy),
                                              static_cast<float>(beamStressState->startMz),
                                              static_cast<float>(beamStressState->area))
                                  : QVector4D(static_cast<float>(uniformStressMpa), 0.0f, 0.0f, 0.0f);
    const QVector4D stress1 = beamStress
                                  ? QVector4D(static_cast<float>(beamStressState->inertiaZ),
                                              static_cast<float>(beamStressState->endMy),
                                              static_cast<float>(beamStressState->endMz),
                                              static_cast<float>(beamStressState->inertiaY))
                                  : QVector4D();

    auto appendVertex = [&](const QVector3D& base,
                            const QVector3D& offset,
                            const QVector3D& normal,
                            const SectionMeshProfilePoint& sectionPoint,
                            double station,
                            double theta,
                            bool endCap = false) {
        QVector3D safeNormal = normal;
        if (safeNormal.lengthSquared() <= 1.0e-16f) {
            safeNormal = ey * sectionPoint.normal.x() + ez * sectionPoint.normal.y();
        }
        safeNormal.normalize();
        // 与相邻索段相接的一端切到两段的平分面上：截面点沿轴线挪 axialShift，侧面法线投到平分面内
        // （两段在接头处取到同一个法线，折线索的明暗像一根连续的曲线）。捻转圈数不跟着挪：
        // 接头圈上两段的圈数必须相同，钢丝才能接上，弯折外侧的纹理相当于被拉长了一点。
        const QVector3D& miter = station < 0.5 ? startMiter : endMiter;
        float axialShift = 0.0f;
        const float miterAlongAxis = QVector3D::dotProduct(ex, miter);
        if (miterAlongAxis > 0.5f) {
            axialShift = -QVector3D::dotProduct(offset, miter) / miterAlongAxis;
            if (!endCap) {
                const QVector3D inPlane = safeNormal - miter * QVector3D::dotProduct(safeNormal, miter);
                if (inPlane.lengthSquared() > 1.0e-8f) {
                    safeNormal = gt::rendering::unitVector(inPlane);
                }
            }
        }
        GpuSectionVertex vertex;
        vertex.basePosition = base;
        vertex.sectionOffset = offset + ex * axialShift;
        vertex.normal = safeNormal;
        vertex.color = color;
        vertex.sectionCoord = sectionPoint.position;
        vertex.stress0 = stress0;
        vertex.stress1 = stress1;
        vertex.renderFlags = QVector4D(stressMode,
                                       static_cast<float>(displayDiameter),
                                       static_cast<float>(station),
                                       selected ? 1.0f : 0.0f);
        vertex.cableCoord = QVector4D(static_cast<float>(cablePhase + length / cablePitch * station),
                                      static_cast<float>(theta),
                                      materialCode,
                                      endCap ? 0.0f : strandWires);
        verticesOut->push_back(vertex);
    };
    auto addTriangle = [&](unsigned int a, unsigned int b, unsigned int c) {
        indicesOut->push_back(a);
        indicesOut->push_back(b);
        indicesOut->push_back(c);
    };

    for (const SectionMeshProfile& profile : profiles) {
        const std::size_t count = profile.points.size();
        if (count < 3) {
            continue;
        }

        for (std::size_t idx = 0; idx < count; ++idx) {
            const SectionMeshProfilePoint& p0 = profile.points[idx];
            const SectionMeshProfilePoint& p1 = profile.points[(idx + 1) % count];
            const QVector3D offset0 = ey * p0.position.x() + ez * p0.position.y();
            const QVector3D offset1 = ey * p1.position.x() + ez * p1.position.y();
            QVector3D normal = QVector3D::crossProduct(offset1 - offset0, axis);
            if (normal.lengthSquared() <= 1.0e-16f) {
                normal = ey * p0.normal.x() + ez * p0.normal.y();
            }
            normal.normalize();
            const double theta0 = std::atan2(static_cast<double>(p0.position.y()),
                                             static_cast<double>(p0.position.x()));
            double theta1 = std::atan2(static_cast<double>(p1.position.y()),
                                             static_cast<double>(p1.position.x()));
            // Unwrap the angular seam before interpolation around a round section.
            if (theta1 - theta0 > 3.141592653589793) theta1 -= 6.283185307179586;
            if (theta1 - theta0 < -3.141592653589793) theta1 += 6.283185307179586;
            const QVector3D n0 = profile.smoothNormals ? ey * p0.normal.x() + ez * p0.normal.y() : normal;
            const QVector3D n1 = profile.smoothNormals ? ey * p1.normal.x() + ez * p1.normal.y() : normal;
            const unsigned int baseIndex = static_cast<unsigned int>(verticesOut->size());
            appendVertex(start, offset0, n0, p0, 0.0, theta0);
            appendVertex(start, offset1, n1, p1, 0.0, theta1);
            appendVertex(end, offset1, n1, p1, 1.0, theta1);
            appendVertex(end, offset0, n0, p0, 1.0, theta0);
            addTriangle(baseIndex, baseIndex + 1, baseIndex + 2);
            addTriangle(baseIndex, baseIndex + 2, baseIndex + 3);
        }

        // Fan the end caps from the profile's own centre: plate pieces sit off
        // the beam axis, and a fan from the axis would smear across the gap.
        QVector2D centerPosition(0.0f, 0.0f);
        for (const SectionMeshProfilePoint& point : profile.points) {
            centerPosition += point.position;
        }
        centerPosition /= static_cast<float>(count);
        const SectionMeshProfilePoint centerPoint{centerPosition, QVector2D(0.0f, 1.0f)};
        const QVector3D centerOffset = ey * centerPosition.x() + ez * centerPosition.y();
        const unsigned int startCenterIndex = static_cast<unsigned int>(verticesOut->size());
        appendVertex(start, centerOffset, -ex, centerPoint, 0.0, 0.0, true);
        for (std::size_t idx = 0; idx < count; ++idx) {
            const SectionMeshProfilePoint& profilePoint = profile.points[count - idx - 1];
            const QVector3D offset = ey * profilePoint.position.x() + ez * profilePoint.position.y();
            const double theta = std::atan2(static_cast<double>(profilePoint.position.y()),
                                            static_cast<double>(profilePoint.position.x()));
            appendVertex(start, offset, -ex, profilePoint, 0.0, theta, true);
        }
        for (std::size_t idx = 0; idx < count; ++idx) {
            addTriangle(startCenterIndex,
                        startCenterIndex + 1 + static_cast<unsigned int>(idx),
                        startCenterIndex + 1 + static_cast<unsigned int>((idx + 1) % count));
        }

        const unsigned int endCenterIndex = static_cast<unsigned int>(verticesOut->size());
        appendVertex(end, centerOffset, ex, centerPoint, 1.0, 0.0, true);
        for (std::size_t idx = 0; idx < count; ++idx) {
            const SectionMeshProfilePoint& profilePoint = profile.points[idx];
            const QVector3D offset = ey * profilePoint.position.x() + ez * profilePoint.position.y();
            const double theta = std::atan2(static_cast<double>(profilePoint.position.y()),
                                            static_cast<double>(profilePoint.position.x()));
            appendVertex(end, offset, ex, profilePoint, 1.0, theta, true);
        }
        for (std::size_t idx = 0; idx < count; ++idx) {
            addTriangle(endCenterIndex,
                        endCenterIndex + 1 + static_cast<unsigned int>(idx),
                        endCenterIndex + 1 + static_cast<unsigned int>((idx + 1) % count));
        }
    }
}

bool SceneViewportWidget::buildSectionGpuMesh(const QRectF& safeRect,
                                              const ProjectionFrame& frame,
                                              const std::unordered_map<int, QPointF>& projectedPointMap,
                                              std::vector<GpuSectionVertex>* verticesOut,
                                              std::vector<unsigned int>* indicesOut) {
    if (guiModel_ == nullptr || verticesOut == nullptr || indicesOut == nullptr) {
        return false;
    }
    verticesOut->clear();
    indicesOut->clear();

    auto subnodePoint = [&](int subnodeId, QVector3D* pointOut) {
        QPointF unused;
        return tryScreenPointForSubnode(subnodeId,
                                        safeRect,
                                        frame,
                                        projectedPointMap,
                                        &unused,
                                        pointOut,
                                        nullptr);
    };

    struct CableDraw {
        const gt::model::Element* element;
        double stress;
        bool selected;
    };
    std::vector<gt::rendering::CableSurfaceSegment> cableSegments;
    std::vector<CableDraw> cableDraws;
    // Reserve the complete mesh once. Repeated growth/copying of these relatively
    // large vertices costs more than the appearance calculations during animation.
    // Count actual profiles so membrane-only models do not reserve section memory.
    size_t vertexCapacity = 0, indexCapacity = 0, segmentCapacity = 0;
    std::vector<SectionMeshProfile> capacityProfiles;
    const auto countSection = [&](const QJsonObject& parameters, double area, size_t segments) {
        if (!buildSectionProfiles(parameters, area, &capacityProfiles)) return;
        for (const auto& profile : capacityProfiles) {
            const size_t points = profile.points.size();
            if (points < 3) continue;
            vertexCapacity += segments * (6 * points + 2);
            indexCapacity += segments * (12 * points);
        }
        segmentCapacity += segments;
    };
    for (const auto& element : guiModel_->elements()) {
        if ((gt::model::isLineElement(element) || gt::model::isContactElement(element))
            && shouldRenderElementBySelection(element)) {
            countSection(element.sectionParameters, element.area, elementEdgePairs(element).size());
        }
    }
    for (const auto& beam : guiModel_->beamElements()) {
        if (beam.enabled && shouldRenderBeamElementBySelection(beam)) {
            countSection(beam.sectionParameters, beam.area, 1);
        }
    }
    verticesOut->reserve(vertexCapacity);
    indicesOut->reserve(indexCapacity);
    cableSegments.reserve(segmentCapacity);
    cableDraws.reserve(segmentCapacity);

    for (const gt::model::Element& element : guiModel_->elements()) {
        if (!(gt::model::isLineElement(element) || gt::model::isContactElement(element))
            || !shouldRenderElementBySelection(element)) {
            continue;
        }
        const bool selected = isElementSelected(element.id) || isElementHighlighted(element.id);
        const QColor color = colorForElement(element);
        const auto edges = elementEdgePairs(element);
        for (std::size_t edgeIndex = 0; edgeIndex < edges.size(); ++edgeIndex) {
            const auto& edge = edges[edgeIndex];
            QVector3D start;
            QVector3D end;
            if (!subnodePoint(edge.first, &start) || !subnodePoint(edge.second, &end)) {
                continue;
            }
            double stressMpa = 0.0;
            const auto segmentStressIt =
                elementScalarStyle_.valuesByElementSegmentKey.find(elementSegmentScalarKey(element.id, edgeIndex));
            if (elementScalarStyle_.enabled
                && segmentStressIt != elementScalarStyle_.valuesByElementSegmentKey.end()) {
                stressMpa = segmentStressIt->second;
            } else {
                const auto stressIt = elementScalarStyle_.valuesByElementId.find(element.id);
                if (elementScalarStyle_.enabled && stressIt != elementScalarStyle_.valuesByElementId.end()) {
                    stressMpa = stressIt->second;
                }
            }
            if(gt::model::isAxialSpring(element)) {
                auto shape=gt::rendering::springGeometry(element,start,end,true);
                const auto base=unsigned(verticesOut->size());
                const auto tint=selected?metalBaseColor(color,true):color;
                GpuSectionVertex vertex;
                vertex.color={tint.redF(),tint.greenF(),tint.blueF(),tint.alphaF()};
                vertex.cableCoord.setZ(2.f);
                vertex.renderFlags.setY(float(element.sectionParameters["wireDiameter"].toDouble()));
                vertex.renderFlags.setW(selected?1.f:0.f);
                for(const auto& v:shape.vertices) {
                    vertex.basePosition=v.centre;
                    vertex.sectionOffset=v.offset;
                    vertex.normal=v.normal;
                    verticesOut->push_back(vertex);
                }
                for(unsigned i:shape.indices) indicesOut->push_back(base+i);
                continue;
            }
            if (gt::model::isLineElement(element) && gt::model::isCableRole(element.role)) {
                if (const auto path=gt::rendering::compound::route(*guiModel_,element,subnodePoint); !path.empty()) {
                    for (size_t j=1;j<path.size();++j) {
                        if(gt::rendering::compound::routeSegment(element,j,path.size())!=edgeIndex) continue;
                        appendSectionSegmentGpuMesh(path[j-1],path[j],element.sectionParameters,element.area,
                            color,SectionRenderMaterial::Cable,QVector3D(),nullptr,stressMpa,
                            selected || isElementSegmentHighlighted(element.id,edgeIndex),verticesOut,indicesOut);
                    }
                    continue;
                }
                const double diameter = sectionDisplayDiameter(element.sectionParameters, element.area);
                const quint64 sectionKey = qHashMulti(size_t(0), element.area,
                    QJsonDocument(element.sectionParameters).toJson(QJsonDocument::Compact));
                cableSegments.push_back({edge.first, edge.second, start, end, sectionKey,
                    gt::rendering::strandLayForDiameter(diameter).layLength});
                cableDraws.push_back({&element, stressMpa, selected});
                continue;
            }
            appendSectionSegmentGpuMesh(start,
                                        end,
                                        element.sectionParameters,
                                        element.area,
                                        color,
                                        element.role.compare(QStringLiteral("Strut"), Qt::CaseInsensitive) == 0
                                            ? SectionRenderMaterial::Rod
                                            : SectionRenderMaterial::Cable,
                                        QVector3D(),
                                        nullptr,
                                        stressMpa,
                                        selected,
                                        verticesOut,
                                        indicesOut);
        }
    }

    const auto cableFrames = gt::rendering::continuousCableFrames(cableSegments);
    for (size_t i = 0; i < cableSegments.size(); ++i) {
        const auto& segment = cableSegments[i];
        const auto& frame = cableFrames[i];
        const auto& draw = cableDraws[i];
        const auto& element = *draw.element;
        appendSectionSegmentGpuMesh(frame.forward ? segment.a : segment.b,
                                    frame.forward ? segment.b : segment.a,
                                    element.sectionParameters, element.area, colorForElement(element),
                                    SectionRenderMaterial::Cable, frame.localY, nullptr, draw.stress,
                                    draw.selected, verticesOut, indicesOut, frame.phase,
                                    frame.startMiter, frame.endMiter);
    }

    for (const gt::model::BeamElement& beamElement : guiModel_->beamElements()) {
        if (!beamElement.enabled || !shouldRenderBeamElementBySelection(beamElement)) {
            continue;
        }
        QVector3D start;
        QVector3D end;
        if (!subnodePoint(beamElement.startSubnodeId, &start)
            || !subnodePoint(beamElement.endSubnodeId, &end)) {
            continue;
        }
        const auto stressIt = elementScalarStyle_.beamStressById.find(beamElement.id);
        const ElementScalarStyle::BeamStressState* beamStress =
            stressIt != elementScalarStyle_.beamStressById.end() ? &stressIt->second : nullptr;
        const auto uniformStressIt = elementScalarStyle_.valuesByElementId.find(-beamElement.id);
        const double uniformStress = uniformStressIt != elementScalarStyle_.valuesByElementId.end()
                                         ? uniformStressIt->second
                                         : 0.0;
        appendSectionSegmentGpuMesh(start,
                                    end,
                                    beamElement.sectionParameters,
                                    beamElement.area,
                                    colorForBeamElement(beamElement),
                                    SectionRenderMaterial::Beam,
                                    QVector3D(static_cast<float>(beamElement.localYHint(0)),
                                              static_cast<float>(beamElement.localYHint(1)),
                                              static_cast<float>(beamElement.localYHint(2))),
                                    beamStress,
                                    uniformStress,
                                    isBeamElementSelected(beamElement.id) || isBeamElementFlashing(beamElement.id),
                                    verticesOut,
                                    indicesOut);
    }

    return !verticesOut->empty() && !indicesOut->empty();
}

bool SceneViewportWidget::ensureSectionGpuCache(const QRectF& safeRect,
                                                const ProjectionFrame& frame,
                                                const std::unordered_map<int, QPointF>& projectedPointMap) {
    if (!sectionGpuSupported_) {
        return false;
    }
    if (customScalarColorRange_) {
        // The shader uses floats. Keep very narrow/extreme ranges on the double
        // precision CPU path rather than collapsing two distinct bounds in GL.
        const float minimum = static_cast<float>((*customScalarColorRange_)[0]);
        const float maximum = static_cast<float>((*customScalarColorRange_)[1]);
        if (!std::isfinite(minimum) || !std::isfinite(maximum)
            || !std::isfinite(maximum - minimum) || maximum - minimum < 1.0e-30f) {
            return false;
        }
    }
    if (sectionGpuShaderProgram_ == nullptr) {
        initializeSectionGpuShader();
    }
    if (sectionGpuShaderProgram_ == nullptr) {
        return false;
    }
    const bool stressEnabled =
        elementScalarStyle_.enabled
        && (customScalarColorRange_.has_value() || elementScalarStyle_.maxAbsValue > 1.0e-12)
        && elementScalarStyle_.label.contains(QStringLiteral("MPa"), Qt::CaseInsensitive);
    if (sectionGpuCache_.valid
        && sectionGpuCache_.model == guiModel_
        && sectionGpuCache_.selectionOnly == displayOptions_.showOnlySelection
        && sectionGpuCache_.showSolidEdges == displayOptions_.showSolidEdges
        && sectionGpuCache_.stressEnabled == stressEnabled
        && std::abs(sectionGpuCache_.stressMaxAbs - elementScalarStyle_.maxAbsValue) <= 1.0e-12
        && sectionGpuCache_.revision == sectionGpuRevision_
        && sectionVertexBuffer_.isCreated()
        && sectionIndexBuffer_.isCreated()) {
        return sectionGpuCache_.indexCount > 0;
    }

    std::vector<GpuSectionVertex> vertices;
    std::vector<unsigned int> indices;
    if (!buildSectionGpuMesh(safeRect, frame, projectedPointMap, &vertices, &indices)) {
        sectionGpuCache_ = GpuSectionMeshCache{};
        return false;
    }
    if (!sectionVertexBuffer_.isCreated() && !sectionVertexBuffer_.create()) {
        sectionGpuSupported_ = false;
        return false;
    }
    if (!sectionIndexBuffer_.isCreated() && !sectionIndexBuffer_.create()) {
        sectionGpuSupported_ = false;
        return false;
    }
    if (sectionVaoSupported_ && !sectionVertexArray_.isCreated() && !sectionVertexArray_.create()) {
        sectionVaoSupported_ = false;
    }
    sectionVertexBuffer_.bind();
    sectionVertexBuffer_.setUsagePattern(QOpenGLBuffer::StaticDraw);
    sectionVertexBuffer_.allocate(vertices.data(),
                                  static_cast<int>(vertices.size() * sizeof(GpuSectionVertex)));
    sectionVertexBuffer_.release();
    sectionIndexBuffer_.bind();
    sectionIndexBuffer_.setUsagePattern(QOpenGLBuffer::StaticDraw);
    sectionIndexBuffer_.allocate(indices.data(),
                                 static_cast<int>(indices.size() * sizeof(unsigned int)));
    sectionIndexBuffer_.release();

    sectionGpuCache_.valid = true;
    sectionGpuCache_.model = guiModel_;
    sectionGpuCache_.selectionOnly = displayOptions_.showOnlySelection;
    sectionGpuCache_.showSolidEdges = displayOptions_.showSolidEdges;
    sectionGpuCache_.stressEnabled = stressEnabled;
    sectionGpuCache_.stressMaxAbs = elementScalarStyle_.maxAbsValue;
    sectionGpuCache_.revision = sectionGpuRevision_;
    sectionGpuCache_.vertexCount = static_cast<int>(vertices.size());
    sectionGpuCache_.indexCount = static_cast<int>(indices.size());
    return true;
}

bool SceneViewportWidget::renderActualSectionsGpuGL(const QRectF& safeRect,
                                                    const ProjectionFrame& frame,
                                                    const std::unordered_map<int, QPointF>& projectedPointMap,
                                                    const QPointF& effectivePanOffset) {
    if (!ensureSectionGpuCache(safeRect, frame, projectedPointMap)
        || sectionGpuShaderProgram_ == nullptr
        || sectionGpuCache_.indexCount <= 0) {
        return false;
    }
    if (!sectionGpuShaderProgram_->bind()) {
        return false;
    }
    glEnable(GL_DEPTH_TEST);
    glDepthFunc(GL_LEQUAL);
    glDepthMask(GL_TRUE);
    glDisable(GL_BLEND);

    const float yawRad = yawDeg_ * static_cast<float>(3.14159265358979323846 / 180.0);
    const float pitchRad = pitchDeg_ * static_cast<float>(3.14159265358979323846 / 180.0);
    sectionGpuShaderProgram_->setUniformValue("uCenter", frame.center);
    sectionGpuShaderProgram_->setUniformValue("uSafeRect", QVector4D(static_cast<float>(safeRect.left()),
                                                                     static_cast<float>(safeRect.top()),
                                                                     static_cast<float>(safeRect.width()),
                                                                     static_cast<float>(safeRect.height())));
    const double canvasW = sceneRenderCanvasSize_.width() > 0.0 ? sceneRenderCanvasSize_.width() : std::max(1, width());
    const double canvasH = sceneRenderCanvasSize_.height() > 0.0 ? sceneRenderCanvasSize_.height() : std::max(1, height());
    sectionGpuShaderProgram_->setUniformValue("uCanvasSize", QVector2D(static_cast<float>(canvasW),
                                                                       static_cast<float>(canvasH)));
    sectionGpuShaderProgram_->setUniformValue("uPan", QVector2D(static_cast<float>(effectivePanOffset.x()),
                                                                static_cast<float>(effectivePanOffset.y())));
    sectionGpuShaderProgram_->setUniformValue("uScale", frame.scale);
    sectionGpuShaderProgram_->setUniformValue("uZoom", zoomScale_);
    sectionGpuShaderProgram_->setUniformValue("uYawRad", yawRad);
    sectionGpuShaderProgram_->setUniformValue("uPitchRad", pitchRad);
    sectionGpuShaderProgram_->setUniformValue("uExtent", frame.extent);
    sectionGpuShaderProgram_->setUniformValue("uMinPixelDiameter", 2.0f);
    sectionGpuShaderProgram_->setUniformValue("uMaxVisualScale", 32.0f);
    sectionGpuShaderProgram_->setUniformValue("uMaxAbsStress", static_cast<float>(elementScalarStyle_.maxAbsValue));
    sectionGpuShaderProgram_->setUniformValue("uCustomStressRange", customScalarColorRange_.has_value());
    const auto stressRange = customScalarColorRange_.value_or(std::array<double, 2>{0.0, 1.0});
    sectionGpuShaderProgram_->setUniformValue("uStressRange", QVector2D(static_cast<float>(stressRange[0]),
                                                                     static_cast<float>(stressRange[1])));
    sectionGpuShaderProgram_->setUniformValue("uStressEnabled", sectionGpuCache_.stressEnabled);
    sectionGpuShaderProgram_->setUniformValue("uRealistic", realisticLightingActive() ? 1.0f : 0.0f);
    sectionGpuShaderProgram_->setUniformValue("uSunWorld", kRealisticSunWorld);

    if (sectionVertexArray_.isCreated()) {
        sectionVertexArray_.bind();
    }
    sectionVertexBuffer_.bind();
    sectionIndexBuffer_.bind();
    const int stride = static_cast<int>(sizeof(GpuSectionVertex));
    auto bindAttribute = [&](const char* name, int tupleSize, int offset) {
        const int location = sectionGpuShaderProgram_->attributeLocation(name);
        if (location < 0) {
            return;
        }
        sectionGpuShaderProgram_->enableAttributeArray(location);
        sectionGpuShaderProgram_->setAttributeBuffer(location, GL_FLOAT, offset, tupleSize, stride);
    };
    bindAttribute("aBasePosition", 3, static_cast<int>(offsetof(GpuSectionVertex, basePosition)));
    bindAttribute("aSectionOffset", 3, static_cast<int>(offsetof(GpuSectionVertex, sectionOffset)));
    bindAttribute("aNormal", 3, static_cast<int>(offsetof(GpuSectionVertex, normal)));
    bindAttribute("aColor", 4, static_cast<int>(offsetof(GpuSectionVertex, color)));
    bindAttribute("aSectionCoord", 2, static_cast<int>(offsetof(GpuSectionVertex, sectionCoord)));
    bindAttribute("aStress0", 4, static_cast<int>(offsetof(GpuSectionVertex, stress0)));
    bindAttribute("aStress1", 4, static_cast<int>(offsetof(GpuSectionVertex, stress1)));
    bindAttribute("aRenderFlags", 4, static_cast<int>(offsetof(GpuSectionVertex, renderFlags)));
    bindAttribute("aCableCoord", 4, static_cast<int>(offsetof(GpuSectionVertex, cableCoord)));

    glDrawElements(GL_TRIANGLES, sectionGpuCache_.indexCount, GL_UNSIGNED_INT, nullptr);

    sectionIndexBuffer_.release();
    sectionVertexBuffer_.release();
    if (sectionVertexArray_.isCreated()) {
        sectionVertexArray_.release();
    }
    sectionGpuShaderProgram_->release();
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    return true;
}

void SceneViewportWidget::renderActualSectionSegmentGL(const QVector3D& start,
                                                       const QVector3D& end,
                                                       const QJsonObject& sectionParameters,
                                                       double area,
                                                       const QColor& sourceColor,
                                                       SectionRenderMaterial material,
                                                       const QVector3D& localYHint,
                                                       const ElementScalarStyle::BeamStressState* beamStressState,
                                                       double uniformStressMpa,
                                                       bool selected,
                                                       const QRectF& safeRect,
                                                       const ProjectionFrame& frame,
                                                       const QPointF& effectivePanOffset) {
    const QVector3D axis = end - start;
    const float length = axis.length();
    if (!(length > 1.0e-6f)) {
        return;
    }

    std::vector<SectionMeshProfile> profiles;
    if (!buildSectionProfiles(sectionParameters, area, &profiles) || profiles.empty()) {
        return;
    }

    const QVector3D ex = axis.normalized();
    QVector3D ey = localYHint - ex * QVector3D::dotProduct(localYHint, ex);
    if (ey.lengthSquared() <= 1.0e-14f) {
        ey = stablePerpendicular(ex);
    } else {
        ey.normalize();
    }
    const QVector3D ez = QVector3D::crossProduct(ex, ey).normalized();
    ey = QVector3D::crossProduct(ez, ex).normalized();

    Q_UNUSED(sourceColor);
    const QColor baseColor = metalBaseColor(materialColorForSection(material), selected);
    const QVector3D lightDirection = QVector3D(-0.25f, -0.56f, 0.79f).normalized();
    const float materialCode = material == SectionRenderMaterial::Cable ? 1.0f
                              : material == SectionRenderMaterial::Rod ? 2.0f
                                                                        : 3.0f;
    const double displayDiameter = sectionDisplayDiameter(sectionParameters, area);
    const double cablePitch = gt::rendering::strandLayForDiameter(displayDiameter).layLength;
    constexpr double kMinActualSectionPixelDiameter = 2.0;
    constexpr double kMaxActualSectionVisualScale = 32.0;
    const double basePixelDiameter = displayDiameter * static_cast<double>(frame.scale);
    const double visualScale = (std::isfinite(basePixelDiameter) && basePixelDiameter > 1.0e-9)
                                   ? std::clamp(kMinActualSectionPixelDiameter / basePixelDiameter,
                                                1.0,
                                                kMaxActualSectionVisualScale)
                                   : 1.0;

    auto worldPoint = [&](const SectionMeshProfilePoint& point, const QVector3D& origin) {
        return origin
               + ey * point.position.x() * static_cast<float>(visualScale)
               + ez * point.position.y() * static_cast<float>(visualScale);
    };
    const bool stressContour =
        displayOptions_.showActualSections
        && elementScalarStyle_.enabled
        && (customScalarColorRange_.has_value() || elementScalarStyle_.maxAbsValue > 1.0e-12)
        && elementScalarStyle_.label.contains(QStringLiteral("MPa"), Qt::CaseInsensitive);
    auto stressAt = [&](const SectionMeshProfilePoint& point, double station) {
        if (beamStressState != nullptr
            && beamStressState->area > 0.0
            && beamStressState->inertiaY > 0.0
            && beamStressState->inertiaZ > 0.0) {
            const double t = std::clamp(station, 0.0, 1.0);
            const double my = beamStressState->startMy
                              + (beamStressState->endMy - beamStressState->startMy) * t;
            const double mz = beamStressState->startMz
                              + (beamStressState->endMz - beamStressState->startMz) * t;
            const double axialStress = beamStressState->axialForce / beamStressState->area;
            const double y = static_cast<double>(point.position.x());
            const double z = static_cast<double>(point.position.y());
            const double stressPa =
                axialStress
                + my * z / beamStressState->inertiaY
                - mz * y / beamStressState->inertiaZ;
            return stressPa * 1.0e-6;
        }
        return uniformStressMpa;
    };
    auto setStressOrMaterialColor = [&](const SectionMeshProfilePoint& point, double station, float shade) {
        if (stressContour) {
            QColor stressColor = elementScalarColor(stressAt(point, station));
            if (selected) {
                stressColor = QColor(std::clamp(stressColor.red() + 28, 0, 255),
                                     std::clamp(stressColor.green() + 24, 0, 255),
                                     std::clamp(stressColor.blue() + 10, 0, 255),
                                     255);
            }
            glSetColor(metalShadeColor(stressColor, std::clamp(shade, 0.62f, 1.18f), selected));
            return;
        }
        glSetColor(metalShadeColor(baseColor, shade, selected));
    };
    auto rotatedToScreen = [&](const QVector3D& point) {
        const QVector3D rotated = applyViewRotation(point, frame.center);
        return std::pair<QPointF, double>{
            screenPointForRotatedPoint(rotated, safeRect, frame, effectivePanOffset),
            normalizedDepth(rotated, frame.extent)
        };
    };
    auto rotatedNormal = [&](const QVector3D& normal) {
        QVector3D rotated = applyViewRotation(frame.center + normal, frame.center);
        if (rotated.lengthSquared() <= 1.0e-16f) {
            return QVector3D(0.0f, 0.0f, 1.0f);
        }
        return rotated.normalized();
    };

    for (const SectionMeshProfile& profile : profiles) {
        const std::size_t count = profile.points.size();
        if (count < 3) {
            continue;
        }

        glBegin(GL_QUADS);
        for (std::size_t idx = 0; idx < count; ++idx) {
            const SectionMeshProfilePoint& p0 = profile.points[idx];
            const SectionMeshProfilePoint& p1 = profile.points[(idx + 1) % count];
            const QVector3D worldA0 = worldPoint(p0, start);
            const QVector3D worldA1 = worldPoint(p1, start);
            const QVector3D worldB1 = worldPoint(p1, end);
            const QVector3D worldB0 = worldPoint(p0, end);

            QVector3D normal = QVector3D::crossProduct(worldA1 - worldA0, worldB0 - worldA0);
            if (normal.lengthSquared() <= 1.0e-16f) {
                normal = ey * p0.normal.x() + ez * p0.normal.y();
            }
            normal.normalize();
            const QVector3D viewNormal = rotatedNormal(normal);
            const float diffuse = std::max(0.0f, QVector3D::dotProduct(viewNormal, lightDirection));
            const float viewTerm = std::abs(viewNormal.y());
            const float shade = sectionShaderProgram_ == nullptr
                                    ? std::clamp(0.38f + 0.52f * diffuse + 0.22f * viewTerm, 0.28f, 1.25f)
                                    : 1.0f;
            glNormal3f(viewNormal.x(), viewNormal.z(), -viewNormal.y()); // 观察坐标：x 右、y 上、z 指向观察者

            const auto [a0, zA0] = rotatedToScreen(worldA0);
            const auto [a1, zA1] = rotatedToScreen(worldA1);
            const auto [b1, zB1] = rotatedToScreen(worldB1);
            const auto [b0, zB0] = rotatedToScreen(worldB0);
            const double theta0 = std::atan2(static_cast<double>(p0.position.y()),
                                             static_cast<double>(p0.position.x()));
            const double theta1 = std::atan2(static_cast<double>(p1.position.y()),
                                             static_cast<double>(p1.position.x()));
            glTexCoord3f(0.0f, static_cast<float>(theta0), materialCode);
            setStressOrMaterialColor(p0, 0.0, shade);
            glVertex3d(a0.x(), a0.y(), zA0);
            glTexCoord3f(0.0f, static_cast<float>(theta1), materialCode);
            setStressOrMaterialColor(p1, 0.0, shade);
            glVertex3d(a1.x(), a1.y(), zA1);
            glTexCoord3f(static_cast<float>(length / cablePitch), static_cast<float>(theta1), materialCode);
            setStressOrMaterialColor(p1, 1.0, shade);
            glVertex3d(b1.x(), b1.y(), zB1);
            glTexCoord3f(static_cast<float>(length / cablePitch), static_cast<float>(theta0), materialCode);
            setStressOrMaterialColor(p0, 1.0, shade);
            glVertex3d(b0.x(), b0.y(), zB0);
        }
        glEnd();

        glBegin(GL_TRIANGLE_FAN);
        {
            const QVector3D viewNormal = rotatedNormal(-ex);
            glNormal3f(viewNormal.x(), viewNormal.z(), -viewNormal.y()); // 观察坐标：x 右、y 上、z 指向观察者
        }
        QVector2D centerPosition(0.0f, 0.0f);
        for (const SectionMeshProfilePoint& point : profile.points) {
            centerPosition += point.position;
        }
        centerPosition /= static_cast<float>(count);
        const SectionMeshProfilePoint centerPoint{centerPosition, QVector2D(0.0f, 1.0f)};
        const QVector3D startCenterRotated = applyViewRotation(worldPoint(centerPoint, start), frame.center);
        const QPointF startCenter = screenPointForRotatedPoint(startCenterRotated, safeRect, frame, effectivePanOffset);
        glTexCoord3f(0.0f, 0.0f, 0.0f);
        setStressOrMaterialColor(centerPoint, 0.0, 0.64f);
        glVertex3d(startCenter.x(), startCenter.y(), normalizedDepth(startCenterRotated, frame.extent));
        for (std::size_t idx = 0; idx <= count; ++idx) {
            const SectionMeshProfilePoint& profilePoint = profile.points[count - (idx % count) - 1];
            const QVector3D world = worldPoint(profilePoint, start);
            const auto [point, z] = rotatedToScreen(world);
            glTexCoord3f(0.0f,
                         static_cast<float>(std::atan2(static_cast<double>(profilePoint.position.y()),
                                                        static_cast<double>(profilePoint.position.x()))),
                         0.0f);
            setStressOrMaterialColor(profilePoint, 0.0, 0.64f);
            glVertex3d(point.x(), point.y(), z);
        }
        glEnd();

        glBegin(GL_TRIANGLE_FAN);
        {
            const QVector3D viewNormal = rotatedNormal(ex);
            glNormal3f(viewNormal.x(), viewNormal.z(), -viewNormal.y()); // 观察坐标：x 右、y 上、z 指向观察者
        }
        const QVector3D endCenterRotated = applyViewRotation(worldPoint(centerPoint, end), frame.center);
        const QPointF endCenter = screenPointForRotatedPoint(endCenterRotated, safeRect, frame, effectivePanOffset);
        glTexCoord3f(0.0f, 0.0f, 0.0f);
        setStressOrMaterialColor(centerPoint, 1.0, 0.88f);
        glVertex3d(endCenter.x(), endCenter.y(), normalizedDepth(endCenterRotated, frame.extent));
        for (std::size_t idx = 0; idx <= count; ++idx) {
            const SectionMeshProfilePoint& profilePoint = profile.points[idx % count];
            const QVector3D world = worldPoint(profilePoint, end);
            const auto [point, z] = rotatedToScreen(world);
            glTexCoord3f(static_cast<float>(length / cablePitch),
                         static_cast<float>(std::atan2(static_cast<double>(profilePoint.position.y()),
                                                        static_cast<double>(profilePoint.position.x()))),
                         0.0f);
            setStressOrMaterialColor(profilePoint, 1.0, 0.88f);
            glVertex3d(point.x(), point.y(), z);
        }
        glEnd();
    }
}

void SceneViewportWidget::renderActualSectionsGL(const QRectF& safeRect,
                                                 const ProjectionFrame& frame,
                                                 const std::unordered_map<int, QPointF>& projectedPointMap,
                                                 const QPointF& effectivePanOffset) {
    if (!displayOptions_.showActualSections || !frame.hasGeometry || guiModel_ == nullptr) {
        return;
    }

    glEnable(GL_DEPTH_TEST);
    glDisable(GL_BLEND);
    glDepthMask(GL_TRUE);
    if (renderActualSectionsGpuGL(safeRect, frame, projectedPointMap, effectivePanOffset)) {
        glEnable(GL_BLEND);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        return;
    }
    const bool shaderBound = bindSectionShader(safeRect, frame, effectivePanOffset);

    auto subnodePoint = [&](int subnodeId, QVector3D* pointOut) {
        QPointF unused;
        return tryScreenPointForSubnode(subnodeId,
                                        safeRect,
                                        frame,
                                        projectedPointMap,
                                        &unused,
                                        pointOut,
                                        nullptr);
    };

    for (const gt::model::Element& element : guiModel_->elements()) {
        if (!(gt::model::isLineElement(element) || gt::model::isContactElement(element))
            || !shouldRenderElementBySelection(element)) {
            continue;
        }
        const bool selected = isElementSelected(element.id) || isElementHighlighted(element.id);
        const QColor color = colorForElement(element);
        const auto edges = elementEdgePairs(element);
        for (std::size_t edgeIndex = 0; edgeIndex < edges.size(); ++edgeIndex) {
            const auto& edge = edges[edgeIndex];
            QVector3D start;
            QVector3D end;
            if (!subnodePoint(edge.first, &start) || !subnodePoint(edge.second, &end)) {
                continue;
            }
            double stressMpa = 0.0;
            const auto segmentStressIt =
                elementScalarStyle_.valuesByElementSegmentKey.find(elementSegmentScalarKey(element.id, edgeIndex));
            if (elementScalarStyle_.enabled
                && segmentStressIt != elementScalarStyle_.valuesByElementSegmentKey.end()) {
                stressMpa = segmentStressIt->second;
            } else {
                const auto stressIt = elementScalarStyle_.valuesByElementId.find(element.id);
                if (elementScalarStyle_.enabled && stressIt != elementScalarStyle_.valuesByElementId.end()) {
                    stressMpa = stressIt->second;
                }
            }
            if(gt::model::isAxialSpring(element)) {
                auto shape=gt::rendering::springGeometry(element,start,end,true);
                const auto tint=selected?metalBaseColor(color,true):color;
                glColor4f(tint.redF(),tint.greenF(),tint.blueF(),tint.alphaF());
                glTexCoord3f(0,0,2);
                glBegin(GL_TRIANGLES);
                for(unsigned i:shape.indices) {
                    const auto& vertex=shape.vertices[i];
                    const auto normal=applyViewRotation(vertex.normal,{});
                    const auto p=applyViewRotation(vertex.centre+vertex.offset,frame.center);
                    const auto screen=rotatedPointToScreenWithPan(p,safeRect,frame.scale,effectivePanOffset);
                    glNormal3f(normal.x(),normal.z(),-normal.y());
                    glVertex3d(screen.x(),screen.y(),normalizedDepth(p,frame.extent));
                }
                glEnd();
                continue;
            }
            if(const auto path=gt::rendering::compound::route(*guiModel_,element,subnodePoint);!path.empty()) {
                for(size_t j=1;j<path.size();++j) {
                    if(gt::rendering::compound::routeSegment(element,j,path.size())!=edgeIndex) continue;
                    renderActualSectionSegmentGL(path[j-1],path[j],element.sectionParameters,element.area,color,
                        SectionRenderMaterial::Cable,QVector3D(),nullptr,stressMpa,
                        selected || isElementSegmentHighlighted(element.id,edgeIndex),safeRect,frame,effectivePanOffset);
                }
                continue;
            }
            renderActualSectionSegmentGL(start,
                                         end,
                                         element.sectionParameters,
                                         element.area,
                                         color,
                                         element.role.compare(QStringLiteral("Strut"), Qt::CaseInsensitive) == 0
                                             ? SectionRenderMaterial::Rod
                                             : SectionRenderMaterial::Cable,
                                         QVector3D(),
                                         nullptr,
                                         stressMpa,
                                         selected,
                                         safeRect,
                                         frame,
                                         effectivePanOffset);
        }
    }

    for (const gt::model::BeamElement& beamElement : guiModel_->beamElements()) {
        if (!beamElement.enabled || !shouldRenderBeamElementBySelection(beamElement)) {
            continue;
        }
        QVector3D start;
        QVector3D end;
        if (!subnodePoint(beamElement.startSubnodeId, &start)
            || !subnodePoint(beamElement.endSubnodeId, &end)) {
            continue;
        }
        renderActualSectionSegmentGL(start,
                                     end,
                                     beamElement.sectionParameters,
                                     beamElement.area,
                                     colorForBeamElement(beamElement),
                                     SectionRenderMaterial::Beam,
                                     QVector3D(static_cast<float>(beamElement.localYHint(0)),
                                               static_cast<float>(beamElement.localYHint(1)),
                                               static_cast<float>(beamElement.localYHint(2))),
                                     [&]() -> const ElementScalarStyle::BeamStressState* {
                                         const auto it = elementScalarStyle_.beamStressById.find(beamElement.id);
                                         return it != elementScalarStyle_.beamStressById.end() ? &it->second : nullptr;
                                     }(),
                                     [&]() {
                                         const auto it = elementScalarStyle_.valuesByElementId.find(-beamElement.id);
                                         return it != elementScalarStyle_.valuesByElementId.end() ? it->second : 0.0;
                                     }(),
                                     isBeamElementSelected(beamElement.id) || isBeamElementFlashing(beamElement.id),
                                     safeRect,
                                     frame,
                                     effectivePanOffset);
    }

    if (shaderBound) {
        releaseSectionShader();
    }
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
}

void SceneViewportWidget::renderBackgroundModern(const QRectF& canvasRect) {
    sceneRenderCanvasSize_ = canvasRect.size();
    const float w = static_cast<float>(canvasRect.width());
    const float h = static_cast<float>(canvasRect.height());

    std::vector<SceneBatchVertex> verts;
    verts.reserve(12);
    const auto vertex = [](float x, float y, const QColor& c) {
        SceneBatchVertex v;
        v.position[0] = x; v.position[1] = y; v.position[2] = 0.0f;
        v.color[0] = static_cast<float>(c.redF());
        v.color[1] = static_cast<float>(c.greenF());
        v.color[2] = static_cast<float>(c.blueF());
        v.color[3] = 1.0f;
        return v;
    };
    const auto quad = [&](float x0, float y0, float x1, float y1,
                          const QColor& top, const QColor& bottom) {
        const SceneBatchVertex tl = vertex(x0, y0, top);
        const SceneBatchVertex tr = vertex(x1, y0, top);
        const SceneBatchVertex br = vertex(x1, y1, bottom);
        const SceneBatchVertex bl = vertex(x0, y1, bottom);
        verts.push_back(tl); verts.push_back(tr); verts.push_back(br);
        verts.push_back(tl); verts.push_back(br); verts.push_back(bl);
    };

    if (displayStyle_.backgroundMode == BackgroundMode::SolidColor) {
        quad(0.0f, 0.0f, w, h, displayStyle_.backgroundColor, displayStyle_.backgroundColor);
    } else {
        const float upperBand = h * 0.58f;
        quad(0.0f, 0.0f, w, upperBand, QColor(15, 19, 24), QColor(23, 28, 34));
        quad(0.0f, upperBand, w, h, QColor(23, 28, 34), QColor(40, 46, 54));
    }

    glDisable(GL_DEPTH_TEST);
    drawSceneBatch(GL_TRIANGLES, QRectF(), ProjectionFrame(), QPointF(), 0.0f, verts, 1.0f, true);
    glEnable(GL_DEPTH_TEST);
    glDepthFunc(GL_LEQUAL);
}

void SceneViewportWidget::renderBackgroundGL(const QRectF& canvasRect, const QRectF& safeRect) {
    Q_UNUSED(safeRect);
    if (canvasRect.width() <= 0.0 || canvasRect.height() <= 0.0) {
        return;
    }

    // 现代路径：着色器可用时用屏幕空间三角面画渐变（不依赖固定管线，核心模式可用）。
    if (sceneBatchShaderProgram_ != nullptr) {
        renderBackgroundModern(canvasRect);
        return;
    }

    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    glOrtho(0.0, canvasRect.width(), canvasRect.height(), 0.0, -1.0, 1.0);

    glMatrixMode(GL_MODELVIEW);
    glLoadIdentity();
    glDisable(GL_DEPTH_TEST);

    const double w = canvasRect.width();
    const double h = canvasRect.height();

    if (displayStyle_.backgroundMode == BackgroundMode::SolidColor) {
        const QColor color = displayStyle_.backgroundColor;
        glBegin(GL_QUADS);
        glColor4f(static_cast<float>(color.redF()),
                  static_cast<float>(color.greenF()),
                  static_cast<float>(color.blueF()),
                  1.0f);
        glVertex3d(0.0, 0.0, 0.0);
        glVertex3d(w, 0.0, 0.0);
        glVertex3d(w, h, 0.0);
        glVertex3d(0.0, h, 0.0);
        glEnd();
    } else {
        const double upperBand = h * 0.58;

        glBegin(GL_QUADS);
        glColor4f(15.0f / 255.0f, 19.0f / 255.0f, 24.0f / 255.0f, 1.0f);
        glVertex3d(0.0, 0.0, 0.0);
        glVertex3d(w, 0.0, 0.0);
        glColor4f(23.0f / 255.0f, 28.0f / 255.0f, 34.0f / 255.0f, 1.0f);
        glVertex3d(w, upperBand, 0.0);
        glVertex3d(0.0, upperBand, 0.0);

        glColor4f(23.0f / 255.0f, 28.0f / 255.0f, 34.0f / 255.0f, 1.0f);
        glVertex3d(0.0, upperBand, 0.0);
        glVertex3d(w, upperBand, 0.0);
        glColor4f(40.0f / 255.0f, 46.0f / 255.0f, 54.0f / 255.0f, 1.0f);
        glVertex3d(w, h, 0.0);
        glVertex3d(0.0, h, 0.0);
        glEnd();
    }

    glEnable(GL_DEPTH_TEST);
    glDepthFunc(GL_LEQUAL);
}

void SceneViewportWidget::renderGeometryGL(const QRectF& canvasRect,
                                           const QRectF& safeRect,
                                           const ProjectionFrame& frame,
                                           const std::vector<ProjectedSubnode>& projectedPoints) {
    if (canvasRect.width() <= 0.0 || canvasRect.height() <= 0.0) {
        return;
    }

    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    glOrtho(0.0, canvasRect.width(), canvasRect.height(), 0.0, -1.0, 1.0);

    glMatrixMode(GL_MODELVIEW);
    glLoadIdentity();

    if (!frame.hasGeometry || guiModel_ == nullptr) {
        return;
    }

    std::unordered_map<int, QPointF> projectedPointMap;
    projectedPointMap.reserve(projectedPoints.size());
    for (const ProjectedSubnode& point : projectedPoints) {
        projectedPointMap[point.id] = point.screenPoint;
    }
    const QPointF effectivePanOffset = scaledPanOffsetForCanvas(canvasRect);

    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    // 动画播放期关闭线条抗锯齿：核显上"平滑线+混合"按覆盖率叠加，fill 开销大；
    // 播放追求流畅，静止时再恢复高质量。
    if (animationPlaybackActive_) {
        glDisable(GL_LINE_SMOOTH);
    } else {
        glEnable(GL_LINE_SMOOTH);
        glHint(GL_LINE_SMOOTH_HINT, GL_NICEST);
    }

    const auto tryProjectEndpoint =
        [&](int subnodeId, QPointF* screenPointOut, QVector3D* rotatedPointOut) -> bool {
            return tryScreenPointForSubnode(subnodeId,
                                            safeRect,
                                            frame,
                                            projectedPointMap,
                                            screenPointOut,
                                            nullptr,
                                            rotatedPointOut);
        };

    if (!selectionOnlyActive() && displayOptions_.showGround && groundPlaneDisplay_.enabled) {
        // 柔和棋盘格地面：以模型水平中心为基准铺满画布，用两种相近色调交替填充每块格子，
        // 营造地面纵深感；边缘做柔和淡出，避免硬矩形边。
        const double groundZ = groundPlaneDisplay_.z;
        const double cx = static_cast<double>(frame.center.x());
        const double cy = static_cast<double>(frame.center.y());

        // 覆盖整幅画布所需的世界半跨（含缩放/平移/视角倾斜余量）。
        const double pixelToWorld =
            (frame.scale * zoomScale_) > 1.0e-6 ? 1.0 / static_cast<double>(frame.scale * zoomScale_) : 1.0;
        const double screenDiag = std::hypot(safeRect.width(), safeRect.height());
        const double panWorld = std::hypot(effectivePanOffset.x(), effectivePanOffset.y()) * pixelToWorld;
        const double coverHalf = screenDiag * pixelToWorld + panWorld + static_cast<double>(frame.extent);

        // “漂亮”的格子边长：按模型尺度取，再归整到 1/2/5×10^k。
        auto niceNumber = [](double value) {
            if (!(value > 0.0) || !std::isfinite(value)) {
                return 1.0;
            }
            const double base = std::pow(10.0, std::floor(std::log10(value)));
            const double frac = value / base;
            return (frac >= 5.0 ? 5.0 : (frac >= 2.0 ? 2.0 : 1.0)) * base;
        };
        auto nextNice = [](double c) {
            const double base = std::pow(10.0, std::floor(std::log10(c) + 1.0e-9));
            const double frac = c / base;
            return (frac < 1.5 ? 2.0 : (frac < 3.5 ? 5.0 : 10.0)) * base;
        };
        double cell = niceNumber(std::max(1.0, static_cast<double>(frame.extent)) / 10.0);

        // 棋盘格数限幅（兼顾密度与批量绘制开销）；超限则加粗格子换更大 nice 档。
        constexpr int kMaxCellsPerSide = 34;
        int cells = static_cast<int>(std::ceil(coverHalf / std::max(cell, 1.0e-6)));
        for (int guard = 0; cells > kMaxCellsPerSide && guard < 14; ++guard) {
            cell = nextNice(cell);
            cells = static_cast<int>(std::ceil(coverHalf / std::max(cell, 1.0e-6)));
        }
        cells = std::clamp(cells, 2, kMaxCellsPerSide);
        const double gridHalf = std::max(1.0e-6, cells * cell);

        auto groundScreen = [&](double wx, double wy, double* rawDepthOut) {
            const QVector3D rotated = applyViewRotation(
                QVector3D(static_cast<float>(wx), static_cast<float>(wy), static_cast<float>(groundZ)),
                frame.center);
            if (rawDepthOut != nullptr) {
                *rawDepthOut = normalizedDepth(rotated, frame.extent);
            }
            return rotatedPointToScreenWithPan(rotated, safeRect, frame.scale, effectivePanOffset);
        };

        // 两种相近色调（柔和对比），均半透明让背景透出。
        const float lightRGB[3] = {110.0f / 255.0f, 128.0f / 255.0f, 144.0f / 255.0f};
        const float darkRGB[3] = {84.0f / 255.0f, 100.0f / 255.0f, 115.0f / 255.0f};
        constexpr float kTileAlpha = 0.34f;

        groundVertexScratch_.clear();
        groundColorScratch_.clear();
        const std::size_t quadCount = static_cast<std::size_t>((2 * cells) * (2 * cells));
        groundVertexScratch_.reserve(quadCount * 12);
        groundColorScratch_.reserve(quadCount * 16);

        auto pushGroundVertex = [&](double wx, double wy, const float* rgb) {
            double raw = 0.0;
            const QPointF p = groundScreen(wx, wy, &raw);
            // 距中心越远越淡，柔和淡出边缘避免硬矩形；可视区内基本不淡。
            const double distFrac = std::hypot(wx - cx, wy - cy) / gridHalf;
            const float fade = static_cast<float>(std::clamp(1.15 - 0.55 * distFrac, 0.0, 1.0));
            groundVertexScratch_.push_back(static_cast<float>(p.x()));
            groundVertexScratch_.push_back(static_cast<float>(p.y()));
            groundVertexScratch_.push_back(static_cast<float>(raw - 1.0e-4));
            groundColorScratch_.push_back(rgb[0]);
            groundColorScratch_.push_back(rgb[1]);
            groundColorScratch_.push_back(rgb[2]);
            groundColorScratch_.push_back(kTileAlpha * fade);
        };

        for (int ix = -cells; ix < cells; ++ix) {
            const double x0 = cx + ix * cell;
            const double x1 = x0 + cell;
            for (int iy = -cells; iy < cells; ++iy) {
                const double y0 = cy + iy * cell;
                const double y1 = y0 + cell;
                const float* rgb = (((ix + iy) & 1) == 0) ? lightRGB : darkRGB;
                pushGroundVertex(x0, y0, rgb);
                pushGroundVertex(x1, y0, rgb);
                pushGroundVertex(x1, y1, rgb);
                pushGroundVertex(x0, y1, rgb);
            }
        }

        glDepthMask(GL_FALSE);
        if (!groundVertexScratch_.empty()) {
            glEnableClientState(GL_VERTEX_ARRAY);
            glEnableClientState(GL_COLOR_ARRAY);
            glVertexPointer(3, GL_FLOAT, 0, groundVertexScratch_.data());
            glColorPointer(4, GL_FLOAT, 0, groundColorScratch_.data());
            glDrawArrays(GL_QUADS, 0, static_cast<GLsizei>(groundVertexScratch_.size() / 3));
            glDisableClientState(GL_COLOR_ARRAY);
            glDisableClientState(GL_VERTEX_ARRAY);
        }
        glDepthMask(GL_TRUE);
    }

    const bool largeElementSelection = selectedElementIds_.size() > 300;

    if (displayOptions_.showEntities) {
        const QVector3D viewDirection = applyInverseViewRotation(QVector3D(0.0f, 1.0f, 0.0f), QVector3D(0.0f, 0.0f, 0.0f));
        for (const auto& node : guiModel_->generalizedNodes()) {
            if (!shouldRenderOwnerBySelection(node)) {
                continue;
            }
            const RuntimeNodeTopology& topology = runtimeNodeTopology(node, guiModel_, displayOptions_.showSolidEdges);
            if (!topology.hasRenderableEntity()) {
                continue;
            }
            const bool highlightedOwner = isOwnerHighlighted(node.id) || isOwnerSelected(node.id);
            const QColor previewOwnerColor = previewColorForOwner(node.id);
            const bool hasPreviewOwnerColor = previewOwnerColor.isValid();
            const bool useRenderableGeometry = displayOptions_.showSolidEdges || usesGeometryEdges(node);

            std::vector<QPointF> projectedMesh;
            std::vector<QVector3D> rotatedMesh;
            projectedMesh.reserve(topology.vertices.size());
            rotatedMesh.reserve(topology.vertices.size());
            for (const QVector3D& vertex : topology.vertices) {
                const QVector3D rotated = applyViewRotation(vertex, frame.center);
                rotatedMesh.push_back(rotated);
                projectedMesh.push_back(rotatedPointToScreenWithPan(rotated, safeRect, frame.scale, effectivePanOffset));
            }

            if (topology.hasSurface()) {
                QColor baseFillColor = rigidSurfaceFill(displayStyle_, displayOptions_.showActualSections,
                                                         previewOwnerColor, useRenderableGeometry, node.appearance);
                std::vector<QColor> componentColors;
                if (!node.meshParts.isEmpty() && !previewOwnerColor.isValid()) {
                    componentColors.assign(topology.vertices.size(), baseFillColor);
                    gt::rendering::compound::paint(node, componentColors);
                }
                if (displayOptions_.showActualSections) {
                    baseFillColor.setAlpha(255);
                    glDisable(GL_BLEND);
                }
                const QVector3D lightDir = QVector3D(-0.30f, -0.42f, 0.86f).normalized();
                glDepthMask(displayOptions_.showActualSections ? GL_TRUE : GL_FALSE);
                glBegin(GL_TRIANGLES);
                for (const auto& face : topology.faces) {
                    if (face[0] < 0 || face[1] < 0 || face[2] < 0
                        || face[0] >= static_cast<int>(projectedMesh.size())
                        || face[1] >= static_cast<int>(projectedMesh.size())
                        || face[2] >= static_cast<int>(projectedMesh.size())) {
                        continue;
                    }
                    const QVector3D& ra = rotatedMesh[static_cast<std::size_t>(face[0])];
                    const QVector3D& rb = rotatedMesh[static_cast<std::size_t>(face[1])];
                    const QVector3D& rc = rotatedMesh[static_cast<std::size_t>(face[2])];
                    QVector3D normal = QVector3D::crossProduct(rb - ra, rc - ra);
                    float shade = 0.78f;
                    if (normal.lengthSquared() > 1.0e-10f) {
                        normal.normalize();
                        shade = std::clamp(0.48f + 0.52f * std::abs(QVector3D::dotProduct(normal, lightDir)),
                                           0.36f,
                                           1.0f);
                    }
                    for (int vertexIdx = 0; vertexIdx < 3; ++vertexIdx) {
                        const std::size_t index = static_cast<std::size_t>(face[vertexIdx]);
                        QColor vertexColor = componentColors.empty() ? baseFillColor : componentColors[index];
                        QColor contourColor;
                        if (tryNodalScalarColorForNodePoint(node,
                                                            topology.vertices[index],
                                                            displayOptions_.showActualSections ? 1.0f : (useRenderableGeometry ? 0.82f : 0.70f),
                                                            &contourColor)) {
                            vertexColor = contourColor;
                        }
                        const QColor shadedColor = scaledColor(vertexColor, shade);
                        glColor4f(static_cast<float>(shadedColor.redF()),
                                  static_cast<float>(shadedColor.greenF()),
                                  static_cast<float>(shadedColor.blueF()),
                                  static_cast<float>(shadedColor.alphaF()));
                        const QPointF& p = projectedMesh[index];
                        glVertex3d(p.x(), p.y(), normalizedDepth(rotatedMesh[index], frame.extent));
                    }
                }
                glEnd();
                glDepthMask(GL_TRUE);
                if (displayOptions_.showActualSections) {
                    glEnable(GL_BLEND);
                    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
                }
            }

            std::vector<std::array<int, 2>> glowEdges;
            if (highlightedOwner) {
                glowEdges = selectionGlowEdges(topology, viewDirection);
            }
            const std::vector<std::array<int, 2>>& lineEdges = highlightedOwner ? glowEdges : topology.edges;

            if (highlightedOwner && !glowEdges.empty()) {
                glLineWidth(6.2f);
                glColor4f(static_cast<float>(selectedGlowColor().redF()),
                          static_cast<float>(selectedGlowColor().greenF()),
                          static_cast<float>(selectedGlowColor().blueF()),
                          0.24f);
                glDepthMask(GL_FALSE);  // 光晕不写深度，免得挡住芯线
                glBegin(GL_LINES);
                for (const auto& edge : glowEdges) {
                    if (edge[0] < 0 || edge[1] < 0
                        || edge[0] >= static_cast<int>(projectedMesh.size())
                        || edge[1] >= static_cast<int>(projectedMesh.size())) {
                        continue;
                    }
                    const std::size_t indexA = static_cast<std::size_t>(edge[0]);
                    const std::size_t indexB = static_cast<std::size_t>(edge[1]);
                    const QPointF& a = projectedMesh[indexA];
                    const QPointF& b = projectedMesh[indexB];
                    glVertex3d(a.x(), a.y(), normalizedDepth(rotatedMesh[indexA], frame.extent) + 1.0e-4);
                    glVertex3d(b.x(), b.y(), normalizedDepth(rotatedMesh[indexB], frame.extent) + 1.0e-4);
                }
                glEnd();
                glDepthMask(GL_TRUE);
            }

            if (!lineEdges.empty()) {
                glLineWidth(highlightedOwner ? 1.8f : (useRenderableGeometry ? 1.2f : 1.0f));
                if (displayOptions_.showActualSections) {
                    glDisable(GL_BLEND);
                }
                if (highlightedOwner) {
                    glColor4f(static_cast<float>(selectedCoreColor().redF()),
                              static_cast<float>(selectedCoreColor().greenF()),
                              static_cast<float>(selectedCoreColor().blueF()),
                              1.0f);
                } else if (hasPreviewOwnerColor) {
                    glColor4f(static_cast<float>(previewOwnerColor.redF()),
                              static_cast<float>(previewOwnerColor.greenF()),
                              static_cast<float>(previewOwnerColor.blueF()),
                              displayOptions_.showActualSections ? 1.0f : (useRenderableGeometry ? 0.86f : 0.96f));
                } else if (useRenderableGeometry) {
                    glColor4f(18.0f / 255.0f,
                              92.0f / 255.0f,
                              98.0f / 255.0f,
                              displayOptions_.showActualSections ? 1.0f : 0.58f);
                } else {
                    glColor4f(143.0f / 255.0f, 148.0f / 255.0f, 153.0f / 255.0f, 0.95f);
                }
                glBegin(GL_LINES);
                for (const auto& edge : lineEdges) {
                    if (edge[0] < 0 || edge[1] < 0
                        || edge[0] >= static_cast<int>(projectedMesh.size())
                        || edge[1] >= static_cast<int>(projectedMesh.size())) {
                        continue;
                    }
                    const std::size_t indexA = static_cast<std::size_t>(edge[0]);
                    const std::size_t indexB = static_cast<std::size_t>(edge[1]);
                    const QPointF& a = projectedMesh[indexA];
                    const QPointF& b = projectedMesh[indexB];
                    glVertex3d(a.x(), a.y(), normalizedDepth(rotatedMesh[indexA], frame.extent) + 1.0e-4);
                    glVertex3d(b.x(), b.y(), normalizedDepth(rotatedMesh[indexB], frame.extent) + 1.0e-4);
                }
                glEnd();
                if (displayOptions_.showActualSections) {
                    glEnable(GL_BLEND);
                    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
                }
            }
        }
    }

    auto memberVertices=[&](const gt::model::GuiModel& m,const gt::model::Element& e,auto submit) {
        auto point=[&](const QVector3D& p) {
            const auto r=applyViewRotation(p,frame.center);
            submit(rotatedPointToScreenWithPan(r,safeRect,frame.scale,effectivePanOffset),normalizedDepth(r,frame.extent));
        };
        for(const auto& line:memberLines(m,e)) {
            point(line.a);
            point(line.b);
        }
    };
    if (!selectionOnlyActive() && displayOptions_.showReference && referenceModel_ != nullptr) {
        glLineWidth(1.0f);
        glColor4f(255.0f / 255.0f, 255.0f / 255.0f, 255.0f / 255.0f, 90.0f / 255.0f);
        glBegin(GL_LINES);
        for (const auto& element : referenceModel_->elements()) {
            const auto edgePairs = elementEdgePairs(element);
            if (edgePairs.empty()) {
                continue;
            }
            for (const auto& edge : edgePairs) {
                QPointF aPoint;
                QPointF bPoint;
                QVector3D rotatedA;
                QVector3D rotatedB;
                QPointF unusedA;
                QPointF unusedB;
                const gt::model::Subnode* subnodeA = referenceModel_->findSubnode(edge.first);
                const gt::model::Subnode* subnodeB = referenceModel_->findSubnode(edge.second);
                if (subnodeA == nullptr || subnodeB == nullptr) {
                    continue;
                }
                if(shapedMember(*referenceModel_,element)) {
                    memberVertices(*referenceModel_,element,[&](const QPointF& p,double z){glVertex3d(p.x(),p.y(),z);});
                    continue;
                }
                rotatedA = applyViewRotation(subnodeA->localCoord, frame.center);
                rotatedB = applyViewRotation(subnodeB->localCoord, frame.center);
                aPoint = rotatedPointToScreenWithPan(rotatedA, safeRect, frame.scale, effectivePanOffset);
                bPoint = rotatedPointToScreenWithPan(rotatedB, safeRect, frame.scale, effectivePanOffset);
                glVertex3d(aPoint.x(), aPoint.y(), normalizedDepth(rotatedA, frame.extent));
                glVertex3d(bPoint.x(), bPoint.y(), normalizedDepth(rotatedB, frame.extent));
            }
        }
        glEnd();
    }

    if (displayOptions_.showMembranes && displayStyle_.membraneOpacity != 0.0 && !displayOptions_.showActualSections) {
        const bool use3dMembraneStyle = false;
        const QVector3D membraneLightDir = QVector3D(-0.28f, -0.36f, 0.89f).normalized();
        if (use3dMembraneStyle) {
            glDisable(GL_BLEND);
            glDepthMask(GL_TRUE);
        } else {
            glEnable(GL_BLEND);
            glBlendFuncSeparate(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA, GL_ONE, GL_ONE_MINUS_SRC_ALPHA);
            glDepthMask(displayStyle_.membraneOpacity == 1.0 ? GL_TRUE : GL_FALSE);
        }
        glBegin(GL_TRIANGLES);
        for (const auto& element : guiModel_->elements()) {
            if (!shouldRenderElementBySelection(element)) {
                continue;
            }
            if (!gt::model::isMembraneElement(element) || element.subnodeIds.size() != 3) {
                continue;
            }
            QPointF aPoint;
            QPointF bPoint;
            QPointF cPoint;
            QVector3D rotatedA;
            QVector3D rotatedB;
            QVector3D rotatedC;
            if (!tryProjectEndpoint(element.subnodeIds[0], &aPoint, &rotatedA)
                || !tryProjectEndpoint(element.subnodeIds[1], &bPoint, &rotatedB)
                || !tryProjectEndpoint(element.subnodeIds[2], &cPoint, &rotatedC)) {
                continue;
            }
            const bool emphasized = isElementSelected(element.id) || isElementHighlighted(element.id);
            QVector3D normal = QVector3D::crossProduct(rotatedB - rotatedA, rotatedC - rotatedA);
            float shade = emphasized ? 1.03f : 0.94f;
            if (normal.lengthSquared() > 1.0e-12f) {
                normal.normalize();
                const float diffuse = std::abs(QVector3D::dotProduct(normal, membraneLightDir));
                const QVector3D viewDir(0.0f, -1.0f, 0.0f);
                const float facing = std::abs(QVector3D::dotProduct(normal, viewDir));
                shade = std::clamp(0.82f + 0.14f * diffuse + 0.04f * facing,
                                   0.78f,
                                   emphasized ? 1.02f : 1.0f);
            }
            QColor vertexColor;
            const float membraneAlpha = static_cast<float>(displayStyle_.membraneOpacity.value_or(emphasized ? 0.56 : 0.36));
            QColor fillColor = colorForElement(element);
            fillColor.setAlphaF(membraneAlpha);
            if (tryNodalScalarColorForSubnode(element.subnodeIds[0], use3dMembraneStyle ? 1.0f : membraneAlpha, &vertexColor)) {
                if (use3dMembraneStyle) {
                    vertexColor.setAlpha(255);
                }
                glColor4f(static_cast<float>(vertexColor.redF()),
                          static_cast<float>(vertexColor.greenF()),
                          static_cast<float>(vertexColor.blueF()),
                          static_cast<float>(vertexColor.alphaF()));
            } else {
                if (use3dMembraneStyle) {
                    fillColor = membraneFabricColor(element, shade, emphasized, false);
                }
                glColor4f(static_cast<float>(fillColor.redF()),
                          static_cast<float>(fillColor.greenF()),
                          static_cast<float>(fillColor.blueF()),
                          static_cast<float>(fillColor.alphaF()));
            }
            glVertex3d(aPoint.x(), aPoint.y(), normalizedDepth(rotatedA, frame.extent));
            if (tryNodalScalarColorForSubnode(element.subnodeIds[1], use3dMembraneStyle ? 1.0f : membraneAlpha, &vertexColor)) {
                if (use3dMembraneStyle) {
                    vertexColor.setAlpha(255);
                }
                glColor4f(static_cast<float>(vertexColor.redF()),
                          static_cast<float>(vertexColor.greenF()),
                          static_cast<float>(vertexColor.blueF()),
                          static_cast<float>(vertexColor.alphaF()));
            } else {
                if (use3dMembraneStyle) {
                    fillColor = membraneFabricColor(element, shade, emphasized, false);
                }
                glColor4f(static_cast<float>(fillColor.redF()),
                          static_cast<float>(fillColor.greenF()),
                          static_cast<float>(fillColor.blueF()),
                          static_cast<float>(fillColor.alphaF()));
            }
            glVertex3d(bPoint.x(), bPoint.y(), normalizedDepth(rotatedB, frame.extent));
            if (tryNodalScalarColorForSubnode(element.subnodeIds[2], use3dMembraneStyle ? 1.0f : membraneAlpha, &vertexColor)) {
                if (use3dMembraneStyle) {
                    vertexColor.setAlpha(255);
                }
                glColor4f(static_cast<float>(vertexColor.redF()),
                          static_cast<float>(vertexColor.greenF()),
                          static_cast<float>(vertexColor.blueF()),
                          static_cast<float>(vertexColor.alphaF()));
            } else {
                if (use3dMembraneStyle) {
                    fillColor = membraneFabricColor(element, shade, emphasized, false);
                }
                glColor4f(static_cast<float>(fillColor.redF()),
                          static_cast<float>(fillColor.greenF()),
                          static_cast<float>(fillColor.blueF()),
                          static_cast<float>(fillColor.alphaF()));
            }
            glVertex3d(cPoint.x(), cPoint.y(), normalizedDepth(rotatedC, frame.extent));
        }
        glEnd();
        glDepthMask(GL_TRUE);
        glEnable(GL_BLEND);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    }

    renderActualSectionsGL(safeRect, frame, projectedPointMap, effectivePanOffset);

    if (displayOptions_.showMembranes && displayStyle_.membraneOpacity != 0.0 && displayOptions_.showActualSections) {
        const QVector3D membraneLightDir = QVector3D(-0.28f, -0.36f, 0.89f).normalized();
        glEnable(GL_DEPTH_TEST);
        glDepthFunc(GL_LEQUAL);
        const float opacity = static_cast<float>(displayStyle_.membraneOpacity.value_or(1.0));
        glEnable(GL_BLEND);
        glBlendFuncSeparate(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA, GL_ONE, GL_ONE_MINUS_SRC_ALPHA);
        glDepthMask(opacity >= 1.0f ? GL_TRUE : GL_FALSE);
        glBegin(GL_TRIANGLES);
        for (const auto& element : guiModel_->elements()) {
            if (!shouldRenderElementBySelection(element)) {
                continue;
            }
            if (!gt::model::isMembraneElement(element) || element.subnodeIds.size() != 3) {
                continue;
            }
            QPointF aPoint;
            QPointF bPoint;
            QPointF cPoint;
            QVector3D rotatedA;
            QVector3D rotatedB;
            QVector3D rotatedC;
            if (!tryProjectEndpoint(element.subnodeIds[0], &aPoint, &rotatedA)
                || !tryProjectEndpoint(element.subnodeIds[1], &bPoint, &rotatedB)
                || !tryProjectEndpoint(element.subnodeIds[2], &cPoint, &rotatedC)) {
                continue;
            }
            const bool emphasized = isElementSelected(element.id) || isElementHighlighted(element.id);
            QVector3D normal = QVector3D::crossProduct(rotatedB - rotatedA, rotatedC - rotatedA);
            float shade = emphasized ? 1.02f : 0.94f;
            if (normal.lengthSquared() > 1.0e-12f) {
                normal.normalize();
                const float diffuse = std::abs(QVector3D::dotProduct(normal, membraneLightDir));
                const QVector3D viewDir(0.0f, -1.0f, 0.0f);
                const float facing = std::abs(QVector3D::dotProduct(normal, viewDir));
                shade = std::clamp(0.84f + 0.12f * diffuse + 0.04f * facing,
                                   0.80f,
                                   emphasized ? 1.02f : 1.0f);
            }

            const QColor fillColor = membraneFabricColor(element, shade, emphasized, false);
            glColor4f(static_cast<float>(fillColor.redF()),
                      static_cast<float>(fillColor.greenF()),
                      static_cast<float>(fillColor.blueF()),
                      opacity);
            glVertex3d(aPoint.x(), aPoint.y(), normalizedDepth(rotatedA, frame.extent));
            glVertex3d(bPoint.x(), bPoint.y(), normalizedDepth(rotatedB, frame.extent));
            glVertex3d(cPoint.x(), cPoint.y(), normalizedDepth(rotatedC, frame.extent));
        }
        glEnd();
        glDepthMask(GL_TRUE);
        glEnable(GL_BLEND);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    }

    const bool hasSelectedInflationLoads = !selectedInflationLoadIdSet_.isEmpty();
    const bool hasInflationPreview = !previewInflationChambers_.isEmpty();
    if (((displayOptions_.showLoads || hasSelectedInflationLoads) && !guiModel_->inflationLoads().empty())
        || hasInflationPreview) {
        const QVector3D airLightDir = QVector3D(-0.24f, -0.38f, 0.89f).normalized();
        glEnable(GL_DEPTH_TEST);
        glDepthFunc(GL_LEQUAL);
        glEnable(GL_BLEND);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        glDepthMask(GL_FALSE);

        glBegin(GL_TRIANGLES);
        for (const gt::model::InflationLoad& load : guiModel_->inflationLoads()) {
            if (!shouldRenderInflationLoadBySelection(load.id)) {
                continue;
            }
            const bool selectedLoad = selectedInflationLoadIdSet_.contains(load.id);
            if (!displayOptions_.visibleLoadGroupIds.isEmpty()
                && !displayOptions_.visibleLoadGroupIds.contains(load.groupId)
                && !selectedLoad) {
                continue;
            }

            const QColor baseColor = selectedLoad ? QColor(255, 198, 226, 126)
                                                  : QColor(255, 105, 190, 72);
            const std::vector<InflationDisplayTriangle> triangles = inflationDisplayTriangles(*guiModel_, load);
            for (const InflationDisplayTriangle& triangle : triangles) {
                QPointF points[3];
                QVector3D rotated[3];
                bool valid = true;
                for (int idx = 0; idx < 3; ++idx) {
                    if (!tryProjectEndpoint(triangle.subnodeIds[static_cast<std::size_t>(idx)],
                                            &points[idx],
                                            &rotated[idx])) {
                        valid = false;
                        break;
                    }
                }
                if (!valid) {
                    continue;
                }

                QVector3D normal = QVector3D::crossProduct(rotated[1] - rotated[0], rotated[2] - rotated[0]);
                float shade = triangle.cap ? 0.86f : 0.96f;
                if (normal.lengthSquared() > 1.0e-12f) {
                    normal.normalize();
                    shade = std::clamp(0.74f + 0.22f * std::abs(QVector3D::dotProduct(normal, airLightDir)),
                                       0.68f,
                                       selectedLoad ? 1.05f : 1.0f);
                }
                QColor color = scaledColor(baseColor, shade);
                if (triangle.cap) {
                    color.setAlphaF(std::clamp(color.alphaF() * 0.82, 0.0, 1.0));
                }
                glColor4f(static_cast<float>(color.redF()),
                          static_cast<float>(color.greenF()),
                          static_cast<float>(color.blueF()),
                          static_cast<float>(color.alphaF()));
                for (int idx = 0; idx < 3; ++idx) {
                    glVertex3d(points[idx].x(), points[idx].y(), normalizedDepth(rotated[idx], frame.extent) - 2.0e-5);
                }
            }
        }
        for (const InflationChamberPreview& chamber : previewInflationChambers_) {
            const QColor baseColor(255, 122, 205, 118);
            const std::vector<InflationDisplayTriangle> triangles =
                inflationDisplayTriangles(*guiModel_, chamber.targetMembraneElementIds, chamber.closureMode);
            for (const InflationDisplayTriangle& triangle : triangles) {
                QPointF points[3];
                QVector3D rotated[3];
                bool valid = true;
                for (int idx = 0; idx < 3; ++idx) {
                    if (!tryProjectEndpoint(triangle.subnodeIds[static_cast<std::size_t>(idx)],
                                            &points[idx],
                                            &rotated[idx])) {
                        valid = false;
                        break;
                    }
                }
                if (!valid) {
                    continue;
                }
                QVector3D normal = QVector3D::crossProduct(rotated[1] - rotated[0], rotated[2] - rotated[0]);
                float shade = triangle.cap ? 0.86f : 1.0f;
                if (normal.lengthSquared() > 1.0e-12f) {
                    normal.normalize();
                    shade = std::clamp(0.76f + 0.24f * std::abs(QVector3D::dotProduct(normal, airLightDir)),
                                       0.70f,
                                       1.08f);
                }
                QColor color = scaledColor(baseColor, shade);
                glColor4f(static_cast<float>(color.redF()),
                          static_cast<float>(color.greenF()),
                          static_cast<float>(color.blueF()),
                          static_cast<float>(color.alphaF()));
                for (int idx = 0; idx < 3; ++idx) {
                    glVertex3d(points[idx].x(), points[idx].y(), normalizedDepth(rotated[idx], frame.extent) - 3.0e-5);
                }
            }
        }
        glEnd();

        glLineWidth(1.2f);
        glBegin(GL_LINES);
        for (const gt::model::InflationLoad& load : guiModel_->inflationLoads()) {
            if (!shouldRenderInflationLoadBySelection(load.id)) {
                continue;
            }
            const bool selectedLoad = selectedInflationLoadIdSet_.contains(load.id);
            if (!displayOptions_.visibleLoadGroupIds.isEmpty()
                && !displayOptions_.visibleLoadGroupIds.contains(load.groupId)
                && !selectedLoad) {
                continue;
            }
            const QColor edgeColor = selectedLoad ? QColor(255, 235, 90, 220)
                                                  : QColor(255, 120, 200, 150);
            glColor4f(static_cast<float>(edgeColor.redF()),
                      static_cast<float>(edgeColor.greenF()),
                      static_cast<float>(edgeColor.blueF()),
                      static_cast<float>(edgeColor.alphaF()));
            const std::vector<InflationDisplayTriangle> triangles = inflationDisplayTriangles(*guiModel_, load);
            for (const InflationDisplayTriangle& triangle : triangles) {
                for (int edgeIdx = 0; edgeIdx < 3; ++edgeIdx) {
                    QPointF aPoint;
                    QPointF bPoint;
                    QVector3D rotatedA;
                    QVector3D rotatedB;
                    const int aId = triangle.subnodeIds[static_cast<std::size_t>(edgeIdx)];
                    const int bId = triangle.subnodeIds[static_cast<std::size_t>((edgeIdx + 1) % 3)];
                    if (!tryProjectEndpoint(aId, &aPoint, &rotatedA)
                        || !tryProjectEndpoint(bId, &bPoint, &rotatedB)) {
                        continue;
                    }
                    glVertex3d(aPoint.x(), aPoint.y(), normalizedDepth(rotatedA, frame.extent) - 1.0e-5);
                    glVertex3d(bPoint.x(), bPoint.y(), normalizedDepth(rotatedB, frame.extent) - 1.0e-5);
                }
            }
        }
        for (const InflationChamberPreview& chamber : previewInflationChambers_) {
            const QColor edgeColor(255, 235, 90, 230);
            glColor4f(static_cast<float>(edgeColor.redF()),
                      static_cast<float>(edgeColor.greenF()),
                      static_cast<float>(edgeColor.blueF()),
                      static_cast<float>(edgeColor.alphaF()));
            const std::vector<InflationDisplayTriangle> triangles =
                inflationDisplayTriangles(*guiModel_, chamber.targetMembraneElementIds, chamber.closureMode);
            for (const InflationDisplayTriangle& triangle : triangles) {
                for (int edgeIdx = 0; edgeIdx < 3; ++edgeIdx) {
                    QPointF aPoint;
                    QPointF bPoint;
                    QVector3D rotatedA;
                    QVector3D rotatedB;
                    const int aId = triangle.subnodeIds[static_cast<std::size_t>(edgeIdx)];
                    const int bId = triangle.subnodeIds[static_cast<std::size_t>((edgeIdx + 1) % 3)];
                    if (!tryProjectEndpoint(aId, &aPoint, &rotatedA)
                        || !tryProjectEndpoint(bId, &bPoint, &rotatedB)) {
                        continue;
                    }
                    glVertex3d(aPoint.x(), aPoint.y(), normalizedDepth(rotatedA, frame.extent) - 2.0e-5);
                    glVertex3d(bPoint.x(), bPoint.y(), normalizedDepth(rotatedB, frame.extent) - 2.0e-5);
                }
            }
        }
        glEnd();

        glDepthMask(GL_TRUE);
        glEnable(GL_BLEND);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    }

    renderMembranePrincipalDirectionsGL(safeRect, frame, effectivePanOffset);

    if (!largeElementSelection) {
        for (const auto& element : guiModel_->elements()) {
            if (!shouldRenderElementBySelection(element)) {
                continue;
            }
            if (gt::model::isMembraneElement(element) && !displayOptions_.showMembranes) {
                continue;
            }
            if (displayOptions_.showActualSections
                && (gt::model::isLineElement(element) || !shouldDrawElementLinework(element))) {
                continue;
            }
            if(shapedMember(*guiModel_,element)) continue;
            const auto edges = elementEdgePairs(element);
            const bool segmentHighlighted =
                std::any_of(edges.begin(),
                            edges.end(),
                            [this, &element, edgeIndex = std::size_t{0}](const auto&) mutable {
                                const bool highlighted = isElementSegmentHighlighted(element.id, edgeIndex);
                                ++edgeIndex;
                                return highlighted;
                            });
            if ((!isElementSelected(element.id) && !isElementHighlighted(element.id) && !segmentHighlighted)
                || edges.empty()) {
                continue;
            }
            const ElementVisualStyle style = elementVisualStyle(element, displayStyle_);
            const float glowWidth = style.lineWidth + (style.lineWidth >= 6.0f ? 5.0f : 4.2f);
            glLineWidth(glowWidth);
            glBegin(GL_LINES);
            glColor4f(1.0f, 0.96f, 0.22f, 0.52f);
            for (std::size_t edgeIndex = 0; edgeIndex < edges.size(); ++edgeIndex) {
                if (!isElementSelected(element.id)
                    && !isElementHighlighted(element.id)
                    && !isElementSegmentHighlighted(element.id, edgeIndex)) {
                    continue;
                }
                const auto& edge = edges[edgeIndex];
                QPointF aPoint;
                QPointF bPoint;
                QVector3D rotatedA;
                QVector3D rotatedB;
                if (!tryProjectEndpoint(edge.first, &aPoint, &rotatedA)
                    || !tryProjectEndpoint(edge.second, &bPoint, &rotatedB)) {
                    continue;
                }
                glVertex3d(aPoint.x(), aPoint.y(), normalizedDepth(rotatedA, frame.extent));
                glVertex3d(bPoint.x(), bPoint.y(), normalizedDepth(rotatedB, frame.extent));
            }
            glEnd();
        }
    }
    // 线单元批量绘制：按线宽分桶累积已投影顶点，最后每桶一次 glDrawArrays，
    // 取代逐单元 glBegin/glEnd（大模型/动画的主要提交开销）。
    std::size_t lineBatchUsed = 0;
    auto acquireLineBatch = [&](float width) -> BatchedLineGroup& {
        for (std::size_t i = 0; i < lineBatchUsed; ++i) {
            if (std::abs(lineBatchScratch_[i].width - width) < 1.0e-3f) {
                return lineBatchScratch_[i];
            }
        }
        if (lineBatchUsed >= lineBatchScratch_.size()) {
            lineBatchScratch_.emplace_back();
        }
        BatchedLineGroup& group = lineBatchScratch_[lineBatchUsed++];
        group.width = width;
        group.vertices.clear();
        group.colors.clear();
        return group;
    };
    auto pushLineVertex = [](BatchedLineGroup& group,
                             const QPointF& screenPoint,
                             double depth,
                             const QColor& color) {
        group.vertices.push_back(static_cast<float>(screenPoint.x()));
        group.vertices.push_back(static_cast<float>(screenPoint.y()));
        group.vertices.push_back(static_cast<float>(depth));
        group.colors.push_back(static_cast<float>(color.redF()));
        group.colors.push_back(static_cast<float>(color.greenF()));
        group.colors.push_back(static_cast<float>(color.blueF()));
        group.colors.push_back(static_cast<float>(color.alphaF()));
    };

    for (const auto& element : guiModel_->elements()) {
        if (!shouldRenderElementBySelection(element)) {
            continue;
        }
        if (displayOptions_.showActualSections && gt::model::isLineElement(element)) {
            continue;
        }
        if (gt::model::isMembraneElement(element) && !displayOptions_.showMembranes) {
            continue;
        }
        if (displayOptions_.showActualSections
            && (gt::model::isLineElement(element) || !shouldDrawElementLinework(element))) {
            continue;
        }
        const auto edges = elementEdgePairs(element);
        if (edges.empty()) {
            continue;
        }
        ElementVisualStyle style = elementVisualStyle(element, displayStyle_);
        style.color = colorForElement(element);
        if (isElementGhostedBySpotlight(element.id)) {
            style.lineWidth = spotlightGhostWidth(style.lineWidth);
        }
        if (largeElementSelection && isElementSelected(element.id)) {
            style.color = QColor(255, 245, 80, 255);
            style.lineWidth = std::max(style.lineWidth, 2.8f);
        }
        if(shapedMember(*guiModel_,element)) {
            const bool active=isElementSelected(element.id) || isElementHighlighted(element.id)
                              || isElementSegmentHighlighted(element.id,0);
            auto& springBatch=acquireLineBatch(style.lineWidth+(active?2.f:0.f));
            memberVertices(*guiModel_,element,[&](const QPointF& p,double z){
                pushLineVertex(springBatch,p,z,active?QColor(255,245,80):style.color);
            });
            continue;
        }
        BatchedLineGroup& batch = acquireLineBatch(style.lineWidth);
        for (std::size_t edgeIdx = 0; edgeIdx < edges.size(); ++edgeIdx) {
            const auto& edge = edges[edgeIdx];
            QPointF aPoint;
            QPointF bPoint;
            QVector3D rotatedA;
            QVector3D rotatedB;
            if (!tryProjectEndpoint(edge.first, &aPoint, &rotatedA)
                || !tryProjectEndpoint(edge.second, &bPoint, &rotatedB)) {
                continue;
            }
            QColor aColor = style.color;
            QColor bColor = style.color;
            const auto segmentScalarIt =
                elementScalarStyle_.valuesByElementSegmentKey.find(elementSegmentScalarKey(element.id, edgeIdx));
            if (elementScalarStyle_.enabled
                && segmentScalarIt != elementScalarStyle_.valuesByElementSegmentKey.end()) {
                aColor = elementScalarColor(segmentScalarIt->second);
                bColor = aColor;
            }
            QColor contourColor;
            if (tryNodalScalarColorForSubnode(edge.first, 0.98f, &contourColor)) {
                aColor = contourColor;
            }
            if (tryNodalScalarColorForSubnode(edge.second, 0.98f, &contourColor)) {
                bColor = contourColor;
            }
            pushLineVertex(batch, aPoint, normalizedDepth(rotatedA, frame.extent), aColor);
            pushLineVertex(batch, bPoint, normalizedDepth(rotatedB, frame.extent), bColor);
        }
    }

    if (lineBatchUsed > 0) {
        glEnableClientState(GL_VERTEX_ARRAY);
        glEnableClientState(GL_COLOR_ARRAY);
        for (std::size_t i = 0; i < lineBatchUsed; ++i) {
            const BatchedLineGroup& group = lineBatchScratch_[i];
            if (group.vertices.empty()) {
                continue;
            }
            glLineWidth(group.width);
            glVertexPointer(3, GL_FLOAT, 0, group.vertices.data());
            glColorPointer(4, GL_FLOAT, 0, group.colors.data());
            glDrawArrays(GL_LINES, 0, static_cast<GLsizei>(group.vertices.size() / 3));
        }
        glDisableClientState(GL_COLOR_ARRAY);
        glDisableClientState(GL_VERTEX_ARRAY);
    }
    if (!largeElementSelection) {
        for (const auto& element : guiModel_->elements()) {
            if (!shouldRenderElementBySelection(element)) {
                continue;
            }
            if (gt::model::isMembraneElement(element) && !displayOptions_.showMembranes) {
                continue;
            }
            if (displayOptions_.showActualSections
                && (gt::model::isLineElement(element) || !shouldDrawElementLinework(element))) {
                continue;
            }
            if(shapedMember(*guiModel_,element)) continue;
            const auto edges = elementEdgePairs(element);
            const bool segmentHighlighted =
                std::any_of(edges.begin(),
                            edges.end(),
                            [this, &element, edgeIndex = std::size_t{0}](const auto&) mutable {
                                const bool highlighted = isElementSegmentHighlighted(element.id, edgeIndex);
                                ++edgeIndex;
                                return highlighted;
                            });
            if ((!isElementSelected(element.id) && !isElementHighlighted(element.id) && !segmentHighlighted)
                || edges.empty()) {
                continue;
            }
            const ElementVisualStyle style = elementVisualStyle(element, displayStyle_);
            const float accentWidth = std::max(2.8f, style.lineWidth * 0.72f);
            glLineWidth(accentWidth);
            glBegin(GL_LINES);
            glColor4f(1.0f, 0.98f, 0.40f, 0.96f);
            for (std::size_t edgeIndex = 0; edgeIndex < edges.size(); ++edgeIndex) {
                if (!isElementSelected(element.id)
                    && !isElementHighlighted(element.id)
                    && !isElementSegmentHighlighted(element.id, edgeIndex)) {
                    continue;
                }
                const auto& edge = edges[edgeIndex];
                QPointF aPoint;
                QPointF bPoint;
                QVector3D rotatedA;
                QVector3D rotatedB;
                if (!tryProjectEndpoint(edge.first, &aPoint, &rotatedA)
                    || !tryProjectEndpoint(edge.second, &bPoint, &rotatedB)) {
                    continue;
                }
                glVertex3d(aPoint.x(), aPoint.y(), normalizedDepth(rotatedA, frame.extent) + 2.0e-4);
                glVertex3d(bPoint.x(), bPoint.y(), normalizedDepth(rotatedB, frame.extent) + 2.0e-4);
            }
            glEnd();

            const float coreWidth = std::max(2.1f, style.lineWidth * 0.58f);
            glLineWidth(coreWidth);
            glBegin(GL_LINES);
            glColor4f(1.0f, 1.0f, 0.98f, 1.0f);
            for (std::size_t edgeIndex = 0; edgeIndex < edges.size(); ++edgeIndex) {
                if (!isElementSelected(element.id)
                    && !isElementHighlighted(element.id)
                    && !isElementSegmentHighlighted(element.id, edgeIndex)) {
                    continue;
                }
                const auto& edge = edges[edgeIndex];
                QPointF aPoint;
                QPointF bPoint;
                QVector3D rotatedA;
                QVector3D rotatedB;
                if (!tryProjectEndpoint(edge.first, &aPoint, &rotatedA)
                    || !tryProjectEndpoint(edge.second, &bPoint, &rotatedB)) {
                    continue;
                }
                glVertex3d(aPoint.x(), aPoint.y(), normalizedDepth(rotatedA, frame.extent) + 3.0e-4);
                glVertex3d(bPoint.x(), bPoint.y(), normalizedDepth(rotatedB, frame.extent) + 3.0e-4);
            }
            glEnd();
        }
    }

    for (const auto& superElement : guiModel_->superElements()) {
        if (!superElement.enabled) {
            continue;
        }
        if (!shouldRenderSuperElementBySelection(superElement)) {
            continue;
        }
        const QColor superColor = displayOptions_.showActualSections
                                      ? opaqueColor(isSuperElementSelected(superElement.id)
                                                        ? QColor(255, 238, 70, 255)
                                                        : superElementVisualColor())
                                      : (isSuperElementSelected(superElement.id)
                                             ? QColor(255, 238, 70, 255)
                                             : superElementVisualColor());
        glLineWidth(isSuperElementSelected(superElement.id)
                        ? superElementLineWidth() + 2.4f
                        : superElementLineWidth());
        glBegin(GL_LINES);
        glColor4f(static_cast<float>(superColor.redF()),
                  static_cast<float>(superColor.greenF()),
                  static_cast<float>(superColor.blueF()),
                  static_cast<float>(superColor.alphaF()));
        for (const auto& edge : superElementEdgePairs(superElement)) {
            QPointF aPoint;
            QPointF bPoint;
            QVector3D rotatedA;
            QVector3D rotatedB;
            if (!tryProjectEndpoint(edge.first, &aPoint, &rotatedA)
                || !tryProjectEndpoint(edge.second, &bPoint, &rotatedB)) {
                continue;
            }
            glVertex3d(aPoint.x(), aPoint.y(), normalizedDepth(rotatedA, frame.extent) + 4.0e-4);
            glVertex3d(bPoint.x(), bPoint.y(), normalizedDepth(rotatedB, frame.extent) + 4.0e-4);
        }
        glEnd();
    }

    for (const auto& beamElement : guiModel_->beamElements()) {
        if (!beamElement.enabled) {
            continue;
        }
        if (displayOptions_.showActualSections) {
            continue;
        }
        if (!shouldRenderBeamElementBySelection(beamElement)) {
            continue;
        }
        const bool beamEmphasized = isBeamElementSelected(beamElement.id) || isBeamElementFlashing(beamElement.id);
        const QColor beamColor = displayOptions_.showActualSections
                                     ? opaqueColor(beamEmphasized
                                                       ? QColor(255, 238, 70, 255)
                                                       : colorForBeamElement(beamElement))
                                     : (beamEmphasized
                                            ? QColor(255, 238, 70, 255)
                                            : colorForBeamElement(beamElement));
        QColor startBeamColor = beamColor;
        QColor endBeamColor = beamColor;
        QColor nodalBeamColor;
        if (!beamEmphasized
            && tryNodalScalarColorForSubnode(beamElement.startSubnodeId, 0.98f, &nodalBeamColor)) {
            startBeamColor = nodalBeamColor;
        }
        if (!beamEmphasized
            && tryNodalScalarColorForSubnode(beamElement.endSubnodeId, 0.98f, &nodalBeamColor)) {
            endBeamColor = nodalBeamColor;
        }
        glLineWidth(beamEmphasized
                        ? lineWidthForBeamElement() + 2.4f
                        : spotlightBeamWidth(beamElement.id));
        glBegin(GL_LINES);
        QPointF aPoint;
        QPointF bPoint;
        QVector3D rotatedA;
        QVector3D rotatedB;
        if (tryProjectEndpoint(beamElement.startSubnodeId, &aPoint, &rotatedA)
            && tryProjectEndpoint(beamElement.endSubnodeId, &bPoint, &rotatedB)) {
            glColor4f(static_cast<float>(startBeamColor.redF()),
                      static_cast<float>(startBeamColor.greenF()),
                      static_cast<float>(startBeamColor.blueF()),
                      static_cast<float>(startBeamColor.alphaF()));
            glVertex3d(aPoint.x(), aPoint.y(), normalizedDepth(rotatedA, frame.extent) + 4.5e-4);
            glColor4f(static_cast<float>(endBeamColor.redF()),
                      static_cast<float>(endBeamColor.greenF()),
                      static_cast<float>(endBeamColor.blueF()),
                      static_cast<float>(endBeamColor.alphaF()));
            glVertex3d(bPoint.x(), bPoint.y(), normalizedDepth(rotatedB, frame.extent) + 4.5e-4);
        }
        glEnd();
    }

    glDisable(GL_DEPTH_TEST);
    const float nodeCorePixels = nodeCorePixelSize(frame);
    const float nodeGlowPixels = nodeGlowPixelSize(nodeCorePixels);
    if (shouldRenderSubnodes()) {
        const auto ghostNode = [this](int subnodeId) {
            return spotlightThinGhosts_ && !isDisplaySubnodeSelected(subnodeId) && isSubnodeGhostedBySpotlight(subnodeId);
        };
        glPointSize(std::max(2.5f, nodeCorePixels * 0.5f));
        glBegin(GL_POINTS);
        glSetColor(spotlightGhostNodeColor());
        for (const ProjectedSubnode& point : projectedPoints) {
            if (!displayOptions_.showNodes || !ghostNode(point.id)) continue;
            if (selectionOnlyActive() && !selectionFilterHasSubnode(point.id)) {
                continue;
            }
            glVertex2d(point.screenPoint.x(), point.screenPoint.y());
        }
        glEnd();

        glPointSize(nodeGlowPixels);
        glBegin(GL_POINTS);
        for (const ProjectedSubnode& point : projectedPoints) {
            if (!displayOptions_.showNodes && !isDisplaySubnodeSelected(point.id)) continue;
            if (selectionOnlyActive() && !selectionFilterHasSubnode(point.id)) {
                continue;
            }
            if (ghostNode(point.id)) {
                continue;
            }
            const int ownerId = cachedOwnerIdForSubnode(point.id);
            if (isDisplaySubnodeSelected(point.id) || isOwnerHighlighted(ownerId)) {
                glColor4f(static_cast<float>(selectedGlowColor().redF()),
                          static_cast<float>(selectedGlowColor().greenF()),
                          static_cast<float>(selectedGlowColor().blueF()),
                          0.24f);
                glVertex2d(point.screenPoint.x(), point.screenPoint.y());
            } else if (spotlightAccentActive()) {
                glColor4f(static_cast<float>(spotlightNodeAccent_.redF()),
                          static_cast<float>(spotlightNodeAccent_.greenF()),
                          static_cast<float>(spotlightNodeAccent_.blueF()),
                          0.31f);
                glVertex2d(point.screenPoint.x(), point.screenPoint.y());
            }
        }
        glEnd();

        glPointSize(nodeCorePixels);
        glBegin(GL_POINTS);
        for (const ProjectedSubnode& point : projectedPoints) {
            if (!displayOptions_.showNodes && !isDisplaySubnodeSelected(point.id)) continue;
            if (selectionOnlyActive() && !selectionFilterHasSubnode(point.id)) {
                continue;
            }
            if (ghostNode(point.id)) {
                continue;
            }
            const int ownerId = cachedOwnerIdForSubnode(point.id);
            const QColor previewSubnodeColor = previewColorForSubnode(point.id);
            if (isDisplaySubnodeSelected(point.id)) {
                glColor4f(static_cast<float>(selectedCoreColor().redF()),
                          static_cast<float>(selectedCoreColor().greenF()),
                          static_cast<float>(selectedCoreColor().blueF()),
                          1.0f);
            } else if (spotlightAccentActive()) {
                glSetColor(spotlightNodeAccent_);
            } else if (previewSubnodeColor.isValid()) {
                glColor4f(static_cast<float>(previewSubnodeColor.redF()),
                          static_cast<float>(previewSubnodeColor.greenF()),
                          static_cast<float>(previewSubnodeColor.blueF()),
                          1.0f);
            } else if (isOwnerHighlighted(ownerId)) {
                glColor4f(255.0f / 255.0f, 244.0f / 255.0f, 138.0f / 255.0f, 1.0f);
            } else {
                QColor nodalColor;
                if (tryNodalScalarColorForSubnode(point.id, 1.0f, &nodalColor)) {
                    glColor4f(static_cast<float>(nodalColor.redF()),
                              static_cast<float>(nodalColor.greenF()),
                              static_cast<float>(nodalColor.blueF()),
                              1.0f);
                } else {
                    glColor4f(54.0f / 255.0f, 211.0f / 255.0f, 255.0f / 255.0f, 1.0f);
                }
            }
            glVertex2d(point.screenPoint.x(), point.screenPoint.y());
        }
        glEnd();
    } else {
        glPointSize(nodeGlowPixels);
        glBegin(GL_POINTS);
        for (const auto& node : guiModel_->generalizedNodes()) {
            if (!shouldRenderOwnerBySelection(node)) {
                continue;
            }
            if (!displayOptions_.showNodes && isSingleNode(node)) {
                continue;
            }
            if (runtimeNodeTopology(node, guiModel_, displayOptions_.showSolidEdges).hasRenderableEntity()) {
                continue;
            }
            if (!isOwnerSelected(node.id) && !isOwnerHighlighted(node.id)) {
                continue;
            }
            const QVector3D repPoint = representativePointForNode(node);
            const QPointF screenPoint = projectPoint(repPoint, safeRect, frame.scale, frame.center);
            glColor4f(static_cast<float>(selectedGlowColor().redF()),
                      static_cast<float>(selectedGlowColor().greenF()),
                      static_cast<float>(selectedGlowColor().blueF()),
                      0.24f);
            glVertex2d(screenPoint.x(), screenPoint.y());
        }
        glEnd();

        glPointSize(nodeCorePixels);
        glBegin(GL_POINTS);
        for (const auto& node : guiModel_->generalizedNodes()) {
            if (!shouldRenderOwnerBySelection(node)) {
                continue;
            }
            if (!displayOptions_.showNodes && isSingleNode(node)) {
                continue;
            }
            if (runtimeNodeTopology(node, guiModel_, displayOptions_.showSolidEdges).hasRenderableEntity()) {
                continue;
            }
            const QVector3D repPoint = representativePointForNode(node);
            const QPointF screenPoint = projectPoint(repPoint, safeRect, frame.scale, frame.center);
            const QColor previewOwnerColor = previewColorForOwner(node.id);
            if (isOwnerSelected(node.id)) {
                glColor4f(static_cast<float>(selectedCoreColor().redF()),
                          static_cast<float>(selectedCoreColor().greenF()),
                          static_cast<float>(selectedCoreColor().blueF()),
                          1.0f);
            } else if (previewOwnerColor.isValid()) {
                glColor4f(static_cast<float>(previewOwnerColor.redF()),
                          static_cast<float>(previewOwnerColor.greenF()),
                          static_cast<float>(previewOwnerColor.blueF()),
                          0.98f);
            } else if (isOwnerHighlighted(node.id)) {
                glColor4f(255.0f / 255.0f, 244.0f / 255.0f, 138.0f / 255.0f, 1.0f);
            } else {
                QColor nodalColor;
                if (tryNodalScalarColorForOwner(node, 0.95f, &nodalColor)) {
                    glColor4f(static_cast<float>(nodalColor.redF()),
                              static_cast<float>(nodalColor.greenF()),
                              static_cast<float>(nodalColor.blueF()),
                              static_cast<float>(nodalColor.alphaF()));
                } else {
                    glColor4f(54.0f / 255.0f, 211.0f / 255.0f, 255.0f / 255.0f, 0.95f);
                }
            }
            glVertex2d(screenPoint.x(), screenPoint.y());
        }
        glEnd();
    }
    glEnable(GL_DEPTH_TEST);
}

void SceneViewportWidget::renderMembranePrincipalDirectionsGL(const QRectF& safeRect,
                                                              const ProjectionFrame& frame,
                                                              const QPointF& effectivePanOffset) {
    if (!displayOptions_.showMembranes
        || !displayOptions_.showMembranePrincipalDirections
        || guiModel_ == nullptr
        || !frame.hasGeometry) {
        return;
    }

    struct Arrow {
        QPointF tail;
        QPointF tip;
        QPointF headLeft;
        QPointF headRight;
        double depth = 0.0;
    };

    std::vector<Arrow> arrows;
    arrows.reserve(guiModel_->elements().size());

    for (const auto& element : guiModel_->elements()) {
        if (!shouldRenderElementBySelection(element)) {
            continue;
        }
        if (!gt::model::isOrthotropicMembraneElement(element) || element.subnodeIds.size() != 3) {
            continue;
        }

        const gt::model::Subnode* subnodeA = guiModel_->findSubnode(element.subnodeIds[0]);
        const gt::model::Subnode* subnodeB = guiModel_->findSubnode(element.subnodeIds[1]);
        const gt::model::Subnode* subnodeC = guiModel_->findSubnode(element.subnodeIds[2]);
        if (subnodeA == nullptr || subnodeB == nullptr || subnodeC == nullptr) {
            continue;
        }

        const QVector3D p0 = subnodeA->localCoord;
        const QVector3D p1 = subnodeB->localCoord;
        const QVector3D p2 = subnodeC->localCoord;
        QVector3D u = p1 - p0;
        if (u.lengthSquared() <= 1.0e-14f) {
            continue;
        }
        const float edge01 = u.length();
        u.normalize();

        QVector3D normal = QVector3D::crossProduct(p1 - p0, p2 - p0);
        if (normal.lengthSquared() <= 1.0e-14f) {
            continue;
        }
        normal.normalize();
        QVector3D v = QVector3D::crossProduct(normal, u);
        if (v.lengthSquared() <= 1.0e-14f) {
            continue;
        }
        v.normalize();

        const double theta = std::isfinite(element.membraneMaterialAngle)
                                 ? element.membraneMaterialAngle
                                 : 0.0;
        QVector3D direction =
            u * static_cast<float>(std::cos(theta))
            + v * static_cast<float>(std::sin(theta));
        if (direction.lengthSquared() <= 1.0e-14f) {
            continue;
        }
        direction.normalize();

        const float edge12 = (p2 - p1).length();
        const float edge20 = (p0 - p2).length();
        const float minEdge = std::min({edge01, edge12, edge20});
        if (!(minEdge > 1.0e-8f)) {
            continue;
        }
        const float arrowLength = minEdge * 0.34f;
        const QVector3D centroid = (p0 + p1 + p2) / 3.0f;
        const QVector3D offset = normal * (std::max(minEdge, 1.0f) * 1.0e-4f);
        const QVector3D tailModel = centroid - direction * (arrowLength * 0.42f) + offset;
        const QVector3D tipModel = centroid + direction * (arrowLength * 0.58f) + offset;

        const QVector3D tailRotated = applyViewRotation(tailModel, frame.center);
        const QVector3D tipRotated = applyViewRotation(tipModel, frame.center);
        const QPointF tail =
            rotatedPointToScreenWithPan(tailRotated, safeRect, frame.scale, effectivePanOffset);
        const QPointF tip =
            rotatedPointToScreenWithPan(tipRotated, safeRect, frame.scale, effectivePanOffset);
        const QPointF screenVector = tip - tail;
        const double screenLength = std::hypot(screenVector.x(), screenVector.y());
        if (!(screenLength > 4.0)) {
            continue;
        }

        const QPointF screenDir = screenVector / screenLength;
        const QPointF screenNormal(-screenDir.y(), screenDir.x());
        const double headLength = std::clamp(screenLength * 0.30, 4.0, 8.0);
        const double headWidth = std::clamp(screenLength * 0.13, 2.2, 4.4);

        Arrow arrow;
        arrow.tail = tail;
        arrow.tip = tip;
        arrow.headLeft = tip - screenDir * headLength + screenNormal * headWidth;
        arrow.headRight = tip - screenDir * headLength - screenNormal * headWidth;
        arrow.depth = normalizedDepth((tailRotated + tipRotated) * 0.5f, frame.extent) + 8.0e-4;
        arrows.push_back(arrow);
    }

    if (arrows.empty()) {
        return;
    }

    glEnable(GL_DEPTH_TEST);
    glDepthFunc(GL_LEQUAL);
    glDisable(GL_BLEND);
    glDepthMask(GL_FALSE);
    if (sceneLineShaderProgram_ != nullptr) {
        // 现代路径：箭头已是屏幕坐标，走屏幕空间线批量（着色器扩三角带；混合关，实心细线）。
        std::vector<SceneBatchVertex> verts;
        verts.reserve(arrows.size() * 6);
        const auto sv = [](const QPointF& p, double depth) {
            SceneBatchVertex v;
            v.position[0] = static_cast<float>(p.x());
            v.position[1] = static_cast<float>(p.y());
            v.position[2] = static_cast<float>(depth);
            v.color[0] = 0.95f; v.color[1] = 0.05f; v.color[2] = 0.03f; v.color[3] = 1.0f;
            return v;
        };
        for (const Arrow& arrow : arrows) {
            verts.push_back(sv(arrow.tail, arrow.depth)); verts.push_back(sv(arrow.tip, arrow.depth));
            verts.push_back(sv(arrow.tip, arrow.depth)); verts.push_back(sv(arrow.headLeft, arrow.depth));
            verts.push_back(sv(arrow.tip, arrow.depth)); verts.push_back(sv(arrow.headRight, arrow.depth));
        }
        drawSceneBatch(GL_LINES, QRectF(), ProjectionFrame(), QPointF(), 0.0f, verts, 1.35f, true);
    } else {
        glLineWidth(1.35f);
        glBegin(GL_LINES);
        glColor4f(0.95f, 0.05f, 0.03f, 1.0f);
        for (const Arrow& arrow : arrows) {
            glVertex3d(arrow.tail.x(), arrow.tail.y(), arrow.depth);
            glVertex3d(arrow.tip.x(), arrow.tip.y(), arrow.depth);
            glVertex3d(arrow.tip.x(), arrow.tip.y(), arrow.depth);
            glVertex3d(arrow.headLeft.x(), arrow.headLeft.y(), arrow.depth);
            glVertex3d(arrow.tip.x(), arrow.tip.y(), arrow.depth);
            glVertex3d(arrow.headRight.x(), arrow.headRight.y(), arrow.depth);
        }
        glEnd();
    }
    glDepthMask(GL_TRUE);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
}

void SceneViewportWidget::renderAxisOverlay(QPainter& painter,
                                            const QPointF& axisOrigin,
                                            double overlayUi,
                                            double overlayFontScale) {
    auto sp = [overlayUi](double value) { return value * overlayUi; };
    const double axisLength = sp(42.0);
    struct AxisOverlayItem {
        QString label;
        QColor color;
        QVector3D direction;
        double depth = 0.0;
    };
    const bool lightBg = (displayStyle_.backgroundMode == BackgroundMode::SolidColor
                          && displayStyle_.backgroundColor.lightnessF() > 0.62);
    std::vector<AxisOverlayItem> axes = {
        {QStringLiteral("X"), lightBg ? QColor(220, 38, 38) : QColor(255, 109, 106), QVector3D(1.0f, 0.0f, 0.0f), 0.0},
        {QStringLiteral("Y"), lightBg ? QColor(21, 128, 61) : QColor(101, 214, 127), QVector3D(0.0f, 1.0f, 0.0f), 0.0},
        {QStringLiteral("Z"), lightBg ? QColor(29, 78, 216) : QColor(120, 172, 255), QVector3D(0.0f, 0.0f, 1.0f), 0.0}
    };
    for (AxisOverlayItem& axis : axes) {
        axis.direction = applyViewRotation(axis.direction, QVector3D(0.0f, 0.0f, 0.0f));
        axis.depth = axis.direction.y();
    }
    std::sort(axes.begin(), axes.end(), [](const AxisOverlayItem& a, const AxisOverlayItem& b) {
        return a.depth < b.depth;
    });

    QFont axisFont = painter.font();
    axisFont.setFamily(QStringLiteral("Microsoft YaHei"));
    axisFont.setPointSizeF((lightBg ? 9.5 : 8.5) * overlayFontScale);
    axisFont.setBold(true);
    painter.setFont(axisFont);
    for (const AxisOverlayItem& axis : axes) {
        const QPointF tip = axisOrigin + QPointF(axis.direction.x() * axisLength,
                                                 -axis.direction.z() * axisLength);
        const double projectedLength = std::hypot(tip.x() - axisOrigin.x(), tip.y() - axisOrigin.y());
        if (projectedLength <= sp(3.0)) {
            painter.setPen(QPen(axis.color, sp(1.8)));
            painter.setBrush(axis.color);
            painter.drawEllipse(axisOrigin, sp(3.2), sp(3.2));
            painter.drawText(axisOrigin + QPointF(sp(6.0), -sp(5.0)), axis.label);
            continue;
        }
        drawScreenArrow(painter, axisOrigin, tip, axis.color, overlayUi, lightBg ? 2.4 : 2.0);
        const QPointF labelOffset = (tip - axisOrigin) / projectedLength * sp(11.0);
        painter.setPen(axis.color);
        painter.drawText(tip + labelOffset + QPointF(-sp(4.0), sp(4.5)), axis.label);
    }
}

void SceneViewportWidget::renderForegroundOverlay(QPainter& painter,
                                                  const QRectF& safeRect,
                                                  const ProjectionFrame& frame,
                                                  const std::vector<ProjectedSubnode>& projectedPoints,
                                                  double overlayScale) {
    const double ui = gt::ui::UiScale::instance().scale();
    const double overlayFactor = std::max(1.0, overlayScale);
    const double overlayUi = ui * overlayFactor;
    const double overlayFontScale = gt::ui::UiScale::instance().fontScale() * overlayFactor;
    auto sp = [overlayUi](double value) { return value * overlayUi; };

    if ((pickMode_ == PickMode::Measurement || pickMode_ == PickMode::Placement) && !operationHint_.isEmpty()) {
        painter.save();
        QFont hintFont(QStringLiteral("Microsoft YaHei"));
        hintFont.setPointSizeF(9.0 * overlayFontScale);
        painter.setFont(hintFont);
        const double boxWidth = std::max(sp(80.0), std::min(sp(560.0), safeRect.width() - sp(32.0)));
        const QFontMetricsF metrics(hintFont);
        const auto bounds = metrics.boundingRect(QRectF(0, 0, boxWidth - sp(20.0), sp(100.0)),
                                                Qt::TextWordWrap, operationHint_);
        const QRectF box(safeRect.left() + sp(12.0),
                         safeRect.top() + sp(displayOptions_.showBrandOverlay ? 48.0 : 8.0),
                         boxWidth, bounds.height() + sp(16.0));
        painter.setPen(QPen(QColor(67, 225, 201, 160), sp(1.0)));
        painter.setBrush(QColor(17, 35, 39, 235));
        painter.drawRoundedRect(box, sp(5.0), sp(5.0));
        painter.setPen(QColor(226, 250, 246));
        painter.drawText(box.adjusted(sp(10.0), sp(8.0), -sp(10.0), -sp(8.0)), Qt::TextWordWrap, operationHint_);
        painter.restore();
    }

    // 多格视图的格子里只画模型相关内容；坐标轴由多格视图统一画一次。
    const bool galleryCell = galleryCellIndex_ >= 0;
    if (displayOptions_.showBrandOverlay && !galleryCell) {
        const QRectF logoRect(safeRect.left() + sp(7.0), safeRect.top() + sp(0.0), sp(34.0), sp(34.0));
        static const QIcon brandIcon(QStringLiteral(":/symbols/logo_cropped.png"));
        brandIcon.paint(&painter, logoRect.toRect(), Qt::AlignCenter, QIcon::Normal, QIcon::Off);

        painter.setPen(QColor(194, 201, 208, 170));
        QFont brandFont = painter.font();
        brandFont.setFamily(QStringLiteral("Microsoft YaHei"));
        brandFont.setPointSizeF(15.0 * overlayFontScale);
        brandFont.setWeight(QFont::DemiBold);
        brandFont.setItalic(false);
        brandFont.setLetterSpacing(QFont::AbsoluteSpacing, sp(1.0));
        painter.setFont(brandFont);
        painter.drawText(QRectF(safeRect.left() + sp(48.0), safeRect.top() - sp(2.0), sp(180.0), sp(25.0)),
                         Qt::AlignLeft | Qt::AlignVCenter,
                         QStringLiteral("CGCS"));

        painter.setPen(QColor(194, 201, 208, 135));
        QFont versionFont = painter.font();
        versionFont.setFamily(QStringLiteral("Microsoft YaHei"));
        versionFont.setPointSizeF(7.5 * overlayFontScale);
        versionFont.setWeight(QFont::Medium);
        versionFont.setItalic(false);
        versionFont.setLetterSpacing(QFont::AbsoluteSpacing, sp(0.2));
        painter.setFont(versionFont);
        painter.drawText(QRectF(safeRect.left() + sp(49.0), safeRect.top() + sp(22.0), sp(180.0), sp(14.0)),
                         Qt::AlignLeft | Qt::AlignVCenter,
                         QStringLiteral("%1 %2").arg(QString::fromLatin1(gt::app::kDisplayVersion),
                                                     QString::fromLatin1(gt::app::kReleaseChannel)));
    }

    if (displayOptions_.showAxis && !galleryCell) {
        renderAxisOverlay(painter,
                          QPointF(safeRect.left() + sp(58.0), safeRect.bottom() - sp(54.0)),
                          overlayUi,
                          overlayFontScale);
    }

    if (guiModel_ != nullptr && frame.hasGeometry) {
        const QRectF viewRect = safeRect;
        const std::unordered_map<int, QPointF>& pointMap = framePointMap(projectedPoints);

        // Supports, loads and reaction arrows scale with the nodes (see symbolZoomFactor);
        // gp() sizes such a symbol, gw() its stroke width (kept at least 1px). Text stays fixed.
        const double symbolZoom =
            displayStyle_.adaptiveNodeSize
                ? symbolZoomFactor(typicalNodeSpacing() * frame.scale * zoomScale_, displayStyle_.nodeSize)
                : 1.0;
        const auto gp = [&](double value) { return sp(value) * symbolZoom; };
        const auto gw = [&](double value) { return std::max(sp(value) * symbolZoom, sp(std::min(value, 1.0))); };
        // Arrowheads keep a minimum size so short arrows still read as arrows.
        const auto gh = [&](double value) { return std::max(gp(value), sp(value * 0.45)); };

        const bool hasSelectedLoads = !selectedPointLoadIdSet_.isEmpty()
                                      || !selectedLineLoadIdSet_.isEmpty()
                                      || !selectedSurfaceLoadIdSet_.isEmpty()
                                      || !selectedInflationLoadIdSet_.isEmpty();
        if (displayOptions_.showLoads || hasSelectedLoads) {
            painter.setPen(QPen(QColor(255, 210, 86), sp(2.0)));
            painter.setBrush(QColor(255, 210, 86, 180));
            QFont loadValueFont = painter.font();
            loadValueFont.setFamily(QStringLiteral("Microsoft YaHei"));
            loadValueFont.setPointSizeF(8.0 * overlayFontScale);
            loadValueFont.setBold(true);
            const int selfWeightGroupId = guiModel_->selfWeightGroupId();
            for (const auto& load : guiModel_->loads()) {
                if (!shouldRenderPointLoadBySelection(load.id)) {
                    continue;
                }
                const bool selectedLoad = selectedPointLoadIdSet_.contains(load.id);
                if (selfWeightGroupId > 0 && load.groupId == selfWeightGroupId) {
                    // Self-weight arrows have their own switch instead of the group filter.
                    if (!selectedLoad && !(displayOptions_.showLoads && displayOptions_.showSelfWeightLoads)) {
                        continue;
                    }
                } else if (!displayOptions_.visibleLoadGroupIds.isEmpty()
                           && !displayOptions_.visibleLoadGroupIds.contains(load.groupId)
                           && !selectedLoad) {
                    continue;
                }
                QPointF target;
                if (!tryScreenPointForSubnode(load.targetSubnodeId, viewRect, frame, pointMap, &target)) {
                    continue;
                }
                const QVector3D force = load.force;
                QPointF direction = projectDirectionVector(force, frame.scale);
                if (std::hypot(direction.x(), direction.y()) <= 1.0e-8) {
                    direction = QPointF(0.0, -1.0);
                }
                const double length = std::hypot(direction.x(), direction.y());
                direction /= length;
                const QPointF tail = target - direction * gp(36.0);
                const QColor loadColor = selectedLoad ? QColor(255, 242, 64, 255) : QColor(255, 210, 86, 255);
                const QColor loadFill = selectedLoad ? QColor(255, 242, 64, 230) : QColor(255, 210, 86, 180);
                painter.setPen(QPen(loadColor, selectedLoad ? gw(4.0) : gw(2.0)));
                painter.setBrush(loadFill);
                painter.drawLine(tail, target);
                const QPointF normal(-direction.y(), direction.x());
                QPolygonF head;
                head << target
                     << target - direction * gh(9.0) + normal * gh(4.5)
                     << target - direction * gh(9.0) - normal * gh(4.5);
                painter.drawPolygon(head);

                if (displayOptions_.showValues) {
                    const double fx = load.preciseForce(0);
                    const double fy = load.preciseForce(1);
                    const double fz = load.preciseForce(2);
                    const double magnitude = std::sqrt(fx * fx + fy * fy + fz * fz);
                    painter.setFont(loadValueFont);
                    painter.setPen(QColor(255, 235, 166, 230));
                    const QString label = QString::number(magnitude, 'g', 4);
                    const QPointF labelPoint = target + normal * gp(8.0) - direction * gp(12.0);
                    painter.drawText(labelPoint, label);
                    painter.setPen(QPen(loadColor, selectedLoad ? gw(4.0) : gw(2.0)));
                    painter.setBrush(loadFill);
                }
            }
            for (const auto& load : guiModel_->lineLoads()) {
                if (!shouldRenderLineLoadBySelection(load.id)) {
                    continue;
                }
                const bool selectedLoad = selectedLineLoadIdSet_.contains(load.id);
                if (!displayOptions_.visibleLoadGroupIds.isEmpty()
                    && !displayOptions_.visibleLoadGroupIds.contains(load.groupId)
                    && !selectedLoad) {
                    continue;
                }
                QVector<QPointF> targetPoints;
                if (load.targetKind == gt::model::LineLoadTargetKind::BeamElement) {
                    const auto* beam = guiModel_->findBeamElement(load.targetElementId);
                    if (beam != nullptr) {
                        QPointF a;
                        QPointF b;
                        if (tryScreenPointForSubnode(beam->startSubnodeId, viewRect, frame, pointMap, &a)
                            && tryScreenPointForSubnode(beam->endSubnodeId, viewRect, frame, pointMap, &b)) {
                            targetPoints.push_back((a + b) / 2.0);
                        }
                    }
                } else {
                    const auto* element = guiModel_->findElement(load.targetElementId);
                    if (element != nullptr && element->subnodeIds.size() >= 2) {
                        for (std::size_t i = 0; i + 1 < element->subnodeIds.size(); ++i) {
                            QPointF a;
                            QPointF b;
                            if (tryScreenPointForSubnode(element->subnodeIds[i], viewRect, frame, pointMap, &a)
                                && tryScreenPointForSubnode(element->subnodeIds[i + 1], viewRect, frame, pointMap, &b)) {
                                targetPoints.push_back((a + b) / 2.0);
                            }
                        }
                    }
                }
                for (const QPointF& target : targetPoints) {
                    QPointF direction = projectDirectionVector(load.load, frame.scale);
                    if (std::hypot(direction.x(), direction.y()) <= 1.0e-8) {
                        direction = QPointF(0.0, -1.0);
                    }
                    direction /= std::hypot(direction.x(), direction.y());
                    const QPointF tail = target - direction * gp(30.0);
                    painter.setPen(QPen(selectedLoad ? QColor(255, 242, 64, 255) : QColor(255, 210, 86, 255),
                                        selectedLoad ? gw(3.8) : gw(1.8)));
                    painter.setBrush(selectedLoad ? QColor(255, 242, 64, 225) : QColor(255, 210, 86, 170));
                    painter.drawLine(tail, target);
                    const QPointF normal(-direction.y(), direction.x());
                    QPolygonF head;
                    head << target
                         << target - direction * gh(8.0) + normal * gh(4.0)
                         << target - direction * gh(8.0) - normal * gh(4.0);
                    painter.drawPolygon(head);
                }
            }
            for (const auto& load : guiModel_->surfaceLoads()) {
                if (!shouldRenderSurfaceLoadBySelection(load.id)) {
                    continue;
                }
                const bool selectedLoad = selectedSurfaceLoadIdSet_.contains(load.id);
                if (!displayOptions_.visibleLoadGroupIds.isEmpty()
                    && !displayOptions_.visibleLoadGroupIds.contains(load.groupId)
                    && !selectedLoad) {
                    continue;
                }
                const std::vector<int>& hullIds =
                    load.projectedHullSubnodeIds.empty() ? load.targetSubnodeIds : load.projectedHullSubnodeIds;
                if (hullIds.size() < 3) {
                    continue;
                }
                QPolygonF hull;
                QVector<QPointF> hullPoints;
                hullPoints.reserve(static_cast<qsizetype>(hullIds.size()));
                for (int subnodeId : hullIds) {
                    QPointF point;
                    if (tryScreenPointForSubnode(subnodeId, viewRect, frame, pointMap, &point)) {
                        hull << point;
                        hullPoints.push_back(point);
                    }
                }
                if (hullPoints.size() < 3) {
                    continue;
                }
                painter.setPen(QPen(selectedLoad ? QColor(255, 242, 64, 255) : QColor(255, 180, 74, 210),
                                    selectedLoad ? sp(4.0) : sp(1.6),
                                    Qt::DashLine));
                painter.setBrush(selectedLoad ? QColor(255, 242, 64, 70) : QColor(255, 180, 74, 45));
                painter.drawPolygon(hull);

                QPointF centroid(0.0, 0.0);
                for (const QPointF& point : hullPoints) {
                    centroid += point;
                }
                centroid /= static_cast<double>(hullPoints.size());
                QPointF direction = projectDirectionVector(load.load, frame.scale);
                if (std::hypot(direction.x(), direction.y()) <= 1.0e-8) {
                    direction = QPointF(0.0, -1.0);
                }
                direction /= std::hypot(direction.x(), direction.y());
                const QPointF tail = centroid - direction * gp(42.0);
                const QColor loadColor = selectedLoad ? QColor(255, 242, 64, 255) : QColor(255, 210, 86, 255);
                const QColor loadFill = selectedLoad ? QColor(255, 242, 64, 230) : QColor(255, 210, 86, 180);
                painter.setPen(QPen(loadColor, selectedLoad ? gw(4.0) : gw(2.0)));
                painter.setBrush(loadFill);
                painter.drawLine(tail, centroid);
                const QPointF normal(-direction.y(), direction.x());
                QPolygonF head;
                head << centroid
                     << centroid - direction * gh(9.0) + normal * gh(4.5)
                     << centroid - direction * gh(9.0) - normal * gh(4.5);
                painter.drawPolygon(head);
                if (displayOptions_.showValues) {
                    const double magnitude = load.preciseLoad.norm();
                    painter.setFont(loadValueFont);
                    painter.setPen(QColor(255, 235, 166, 230));
                    painter.drawText(centroid + normal * gp(8.0) - direction * gp(12.0),
                                     QString::number(magnitude, 'g', 4));
                    painter.setPen(QPen(loadColor, selectedLoad ? gw(4.0) : gw(2.0)));
                    painter.setBrush(loadFill);
                }
            }
            for (const auto& load : guiModel_->inflationLoads()) {
                if (!shouldRenderInflationLoadBySelection(load.id)) {
                    continue;
                }
                const bool selectedLoad = selectedInflationLoadIdSet_.contains(load.id);
                if (!displayOptions_.visibleLoadGroupIds.isEmpty()
                    && !displayOptions_.visibleLoadGroupIds.contains(load.groupId)
                    && !selectedLoad) {
                    continue;
                }
                bool hasCentroid = false;
                const QVector3D centroid = inflationDisplayCentroid(*guiModel_, load, &hasCentroid);
                if (!hasCentroid) {
                    continue;
                }
                const QPointF center = projectPoint(centroid, viewRect, frame.scale, frame.center);
                double currentVolume = 0.0;
                const bool hasVolume =
                    guiModel_->inflationCavityVolume(load.targetMembraneElementIds,
                                                     load.closureMode,
                                                     &currentVolume,
                                                     nullptr);

                QStringList lines;
                if (load.pressureMode == gt::model::InflationPressureMode::SealedGas) {
                    lines << QCoreApplication::translate("CGCS", "封闭气体");
                    lines << QStringLiteral("Δp0=%1 kPa").arg(load.initialGaugePressure / 1000.0, 0, 'g', 4);
                    if (hasVolume) {
                        lines << QStringLiteral("ΔV=%1 m3").arg(load.referenceVolume - currentVolume, 0, 'g', 4);
                    } else {
                        lines << QStringLiteral("ΔV=--");
                    }
                } else {
                    lines << QCoreApplication::translate("CGCS", "恒定压差");
                    lines << QStringLiteral("Δp=%1 kPa").arg(load.initialGaugePressure / 1000.0, 0, 'g', 4);
                }
                const QString label = lines.join(QLatin1Char('\n'));

                QFont inflationFont = loadValueFont;
                inflationFont.setPointSizeF(8.5 * overlayFontScale);
                inflationFont.setBold(true);
                painter.setFont(inflationFont);
                const QFontMetricsF metrics(inflationFont);
                const QRectF textRect = metrics.boundingRect(QRectF(0.0, 0.0, sp(180.0), sp(80.0)),
                                                             Qt::AlignCenter,
                                                             label)
                                            .adjusted(-sp(8.0), -sp(5.0), sp(8.0), sp(5.0));
                QRectF labelRect(center.x() - textRect.width() * 0.5,
                                 center.y() - textRect.height() * 0.5,
                                 textRect.width(),
                                 textRect.height());
                labelRect = labelRect.translated(sp(0.0), -sp(4.0));

                const QColor fillColor = selectedLoad ? QColor(255, 235, 90, 220)
                                                      : QColor(255, 116, 200, 190);
                const QColor strokeColor = selectedLoad ? QColor(255, 246, 150, 245)
                                                        : QColor(255, 158, 218, 235);
                painter.setPen(QPen(strokeColor, selectedLoad ? gw(2.2) : gw(1.4)));
                painter.setBrush(fillColor);
                painter.drawEllipse(center, selectedLoad ? gp(5.8) : gp(4.2), selectedLoad ? gp(5.8) : gp(4.2));
                painter.setBrush(selectedLoad ? QColor(58, 38, 52, 222) : QColor(60, 30, 48, 190));
                painter.drawRoundedRect(labelRect, sp(5.0), sp(5.0));
                painter.setPen(QColor(255, 230, 245, 245));
                painter.drawText(labelRect, Qt::AlignCenter, label);
            }
        }

        // Shrink each support symbol toward its nearest 3D neighbour (converted to pixels
        // via frame.scale * zoomScale_) so a dense boundary row stays readable while keeping
        // symbol sizes invariant under view rotation.
        const double supportGlyphWidth = gp(18.0);
        const double pixelsPerWorld = static_cast<double>(frame.scale) * static_cast<double>(zoomScale_);
        const double supportCellWorld = pixelsPerWorld > 1.0e-9 ? (supportGlyphWidth / pixelsPerWorld) : 0.0;
        struct SupportCellKey {
            int x = 0;
            int y = 0;
            int z = 0;
            bool operator==(const SupportCellKey&) const = default;
        };
        struct SupportCellHash {
            std::size_t operator()(const SupportCellKey& k) const noexcept {
                std::size_t h = static_cast<std::size_t>(k.x) * 73856093u;
                h ^= static_cast<std::size_t>(k.y) * 19349663u;
                h ^= static_cast<std::size_t>(k.z) * 83492791u;
                return h;
            }
        };
        std::unordered_map<SupportCellKey, std::vector<QVector3D>, SupportCellHash> supportGrid;
        const auto supportCell = [supportCellWorld](const QVector3D& wp) {
            return SupportCellKey{static_cast<int>(std::floor(wp.x() / supportCellWorld)),
                                  static_cast<int>(std::floor(wp.y() / supportCellWorld)),
                                  static_cast<int>(std::floor(wp.z() / supportCellWorld))};
        };
        if (displayOptions_.showConstraints && supportCellWorld > 1.0e-9) {
            for (const auto& constraint : guiModel_->constraints()) {
                if (constraint.type.trimmed().toLower() != QStringLiteral("support")
                    || !shouldRenderConstraintBySelection(constraint.id)) {
                    continue;
                }
                for (int subnodeId : constraint.subnodeIds) {
                    QPointF p;
                    QVector3D wp;
                    if (tryScreenPointForSubnode(subnodeId, viewRect, frame, pointMap, &p, &wp)) {
                        supportGrid[supportCell(wp)].push_back(wp);
                    }
                }
            }
        }
        const auto supportSizeFactor = [&](const QVector3D& wp) {
            if (supportCellWorld <= 1.0e-9 || supportGrid.empty()) {
                return 1.0;
            }
            double nearestWorld = supportCellWorld;
            const SupportCellKey cell = supportCell(wp);
            for (int dx = -1; dx <= 1; ++dx) {
                for (int dy = -1; dy <= 1; ++dy) {
                    for (int dz = -1; dz <= 1; ++dz) {
                        const auto it = supportGrid.find(SupportCellKey{cell.x + dx, cell.y + dy, cell.z + dz});
                        if (it == supportGrid.end()) {
                            continue;
                        }
                        for (const QVector3D& q : it->second) {
                            const double distance = static_cast<double>((q - wp).length());
                            if (distance > 1.0e-6) {
                                nearestWorld = std::min(nearestWorld, distance);
                            }
                        }
                    }
                }
            }
            return std::clamp((nearestWorld * pixelsPerWorld) / supportGlyphWidth, 0.55, 1.0);
        };

        if (displayOptions_.showConstraints) {
            for (const auto& constraint : guiModel_->constraints()) {
                if (!shouldRenderConstraintBySelection(constraint.id)) {
                    continue;
                }
                const QString typeKey = constraint.type.trimmed().toLower();
                if (typeKey == QStringLiteral("support")) {
                    const QPointF groundDirection = supportScreenDirection(applyViewRotation(supportGroundDirection(constraint), {}));
                    const SupportGlyph glyph = supportGlyphFor(constraint);
                    for (int subnodeId : constraint.subnodeIds) {
                        QPointF p;
                        QVector3D wp;
                        if (!tryScreenPointForSubnode(subnodeId, viewRect, frame, pointMap, &p, &wp)) {
                            continue;
                        }
                        drawSupportMarker(painter, p, groundDirection, glyph, overlayUi, symbolZoom,
                                          supportSizeFactor(wp), false);
                    }
                    continue;
                }

                painter.setPen(QPen(QColor(244, 126, 255), gw(1.8)));
                painter.setBrush(QColor(244, 126, 255, 140));
                QVector<QPointF> anchors;
                for (int subnodeId : constraint.subnodeIds) {
                    QPointF p;
                    if (!tryScreenPointForSubnode(subnodeId, viewRect, frame, pointMap, &p)) {
                        continue;
                    }
                    anchors.push_back(p);
                }
                for (const QPointF& p : anchors) {
                    painter.drawEllipse(p, gp(4.0), gp(4.0));
                }
                if (anchors.size() >= 2) {
                    painter.drawLine(anchors[0], anchors[1]);
                }
                if (anchors.size() >= 4) {
                    painter.drawLine(anchors[2], anchors[3]);
                }
                if (typeKey == QStringLiteral("prismatic") && anchors.size() >= 7) {
                    QPen guidePen(QColor(244, 126, 255, 180), gw(1.2), Qt::DashLine);
                    painter.setPen(guidePen);
                    painter.drawLine(anchors[5], anchors[6]);
                }
            }
        }

        for (const auto& constraint : guiModel_->constraints()) {
            if (selectionOnlyActive() && !shouldRenderConstraintBySelection(constraint.id)) {
                continue;
            }
            if (!selectedConstraintIdSet_.contains(constraint.id)) {
                continue;
            }

            const QString typeKey = constraint.type.trimmed().toLower();
            QVector<QPointF> anchors;
            QVector<QVector3D> worldAnchors;
            for (int subnodeId : constraint.subnodeIds) {
                QPointF p;
                QVector3D wp;
                if (!tryScreenPointForSubnode(subnodeId, viewRect, frame, pointMap, &p, &wp)) {
                    continue;
                }
                anchors.push_back(p);
                worldAnchors.push_back(wp);
            }

            painter.setRenderHint(QPainter::Antialiasing, true);
            if (typeKey == QStringLiteral("support")) {
                const QPointF groundDirection = supportScreenDirection(applyViewRotation(supportGroundDirection(constraint), {}));
                const SupportGlyph glyph = supportGlyphFor(constraint);
                for (int i = 0; i < anchors.size(); ++i) {
                    drawSupportMarker(painter, anchors[i], groundDirection, glyph, overlayUi, symbolZoom,
                                      supportSizeFactor(worldAnchors[i]), true);
                }
                continue;
            }

            painter.setBrush(Qt::NoBrush);
            painter.setPen(QPen(QColor(255, 242, 64), gw(4.5), Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
            if (anchors.size() >= 2) {
                painter.drawLine(anchors[0], anchors[1]);
            }
            if (anchors.size() >= 4) {
                painter.drawLine(anchors[2], anchors[3]);
            }

            if (typeKey == QStringLiteral("revolute") && anchors.size() >= 4) {
                painter.setPen(QPen(QColor(255, 242, 64), gw(2.0), Qt::DashLine, Qt::RoundCap, Qt::RoundJoin));
                painter.drawLine(anchors[0], anchors[2]);
                painter.drawLine(anchors[1], anchors[3]);
            } else if (typeKey == QStringLiteral("prismatic") && anchors.size() >= 7) {
                painter.setPen(QPen(QColor(255, 242, 64), gw(2.0), Qt::DashLine, Qt::RoundCap, Qt::RoundJoin));
                painter.drawLine(anchors[5], anchors[6]);
            }

            painter.setPen(QPen(QColor(255, 242, 64), gw(2.5), Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
            for (const QPointF& p : anchors) {
                painter.drawEllipse(p, gp(6.5), gp(6.5));
            }
        }

        if (displayOptions_.showIds) {
            QFont idFont = painter.font();
            idFont.setFamily(QStringLiteral("Microsoft YaHei"));
            idFont.setPointSizeF(8.0 * overlayFontScale);
            idFont.setBold(true);
            painter.setFont(idFont);
            // 编号只画看得见、读得清的：画布之外的不画；画布分成小格，一个编号占住它盖到的格子，
            // 后来的编号碰到已占的格子就不画。密集处因此只留下一部分编号，放大后逐步全部出现；
            // 选中的对象先占位，其余节点与单元分块轮流占位。
            const QFontMetricsF idMetrics(idFont);
            const double idCharWidth = std::max(1.0, idMetrics.horizontalAdvance(QLatin1Char('8')));
            const double idAscent = idMetrics.ascent();
            const double idLineHeight = std::max(1.0, idMetrics.height());
            const QRectF idCanvas = safeRect.adjusted(-24.0, -24.0, 24.0, 24.0);
            const double idCellWidth = idCharWidth * 2.0;
            const int idColumns = static_cast<int>(std::ceil(idCanvas.width() / idCellWidth)) + 1;
            const int idRows = static_cast<int>(std::ceil(idCanvas.height() / idLineHeight)) + 1;
            std::vector<unsigned char> idOccupied(static_cast<std::size_t>(std::max(1, idColumns))
                                                  * static_cast<std::size_t>(std::max(1, idRows)), 0);
            const auto decimalDigits = [](int value) {
                int digits = value < 0 ? 2 : 1;
                for (unsigned int rest = static_cast<unsigned int>(std::abs(value)); rest >= 10u; rest /= 10u) {
                    ++digits;
                }
                return digits;
            };
            // baseline 为文字基线左端；占位成功返回 true（调用方随后画字）。
            const auto reserveIdLabel = [&](const QPointF& baseline, int characters) {
                const double left = baseline.x() - idCanvas.left();
                const double top = baseline.y() - idAscent - idCanvas.top();
                // 右边多占一个字宽，相邻两个编号之间留出空隙，不会首尾相接读成一串。
                const double right = left + idCharWidth * (characters + 1);
                const double bottom = top + idLineHeight;
                if (right < 0.0 || bottom < 0.0 || left > idCanvas.width() || top > idCanvas.height()) {
                    return false;
                }
                const int column0 = std::clamp(static_cast<int>(std::floor(left / idCellWidth)), 0, idColumns - 1);
                const int column1 = std::clamp(static_cast<int>(std::floor(right / idCellWidth)), 0, idColumns - 1);
                const int row0 = std::clamp(static_cast<int>(std::floor(top / idLineHeight)), 0, idRows - 1);
                const int row1 = std::clamp(static_cast<int>(std::floor(bottom / idLineHeight)), 0, idRows - 1);
                for (int row = row0; row <= row1; ++row) {
                    for (int column = column0; column <= column1; ++column) {
                        if (idOccupied[static_cast<std::size_t>(row) * idColumns + column] != 0) {
                            return false;
                        }
                    }
                }
                for (int row = row0; row <= row1; ++row) {
                    for (int column = column0; column <= column1; ++column) {
                        idOccupied[static_cast<std::size_t>(row) * idColumns + column] = 1;
                    }
                }
                return true;
            };
            // 先收集候选（基线位置 + 编号），再按“选中的节点、选中的单元、其余节点与单元分块轮流”的次序占位，
            // 这样密集处节点编号与单元编号各留下一部分，不会一类把另一类全部挤掉。
            struct IdLabel {
                QPointF baseline;
                int id = 0;
                bool selected = false;
            };
            std::vector<IdLabel> nodeLabels;
            std::vector<IdLabel> elementLabels;
            const bool subnodeLabels = shouldRenderSubnodes();
            if (subnodeLabels) {
                nodeLabels.reserve(projectedPoints.size());
                for (const ProjectedSubnode& point : projectedPoints) {
                    const bool selected = isDisplaySubnodeSelected(point.id);
                    if (!displayOptions_.showNodes && !selected) continue;
                    if (selectionOnlyActive() && !selectionFilterHasSubnode(point.id)) {
                        continue;
                    }
                    nodeLabels.push_back({point.screenPoint + QPointF(sp(6.0), -sp(6.0)), point.id, selected});
                }
            } else {
                for (const auto& node : guiModel_->generalizedNodes()) {
                    if (!shouldRenderOwnerBySelection(node)) {
                        continue;
                    }
                    if (!displayOptions_.showNodes && isSingleNode(node)) {
                        continue;
                    }
                    const QPointF screenPoint = projectPoint(representativePointForNode(node), viewRect, frame.scale, frame.center);
                    nodeLabels.push_back({screenPoint + QPointF(sp(6.0), -sp(6.0)), node.id, isOwnerSelected(node.id)});
                }
            }
            elementLabels.reserve(guiModel_->elements().size());
            for (const auto& element : guiModel_->elements()) {
                if (!shouldRenderElementBySelection(element)) {
                    continue;
                }
                if (element.subnodeIds.size() < 2) {
                    continue;
                }
                if (gt::model::isMembraneElement(element) && !displayOptions_.showMembranes) {
                    continue;
                }
                QPointF centerPoint(0.0, 0.0);
                int pointCount = 0;
                for (int subnodeId : element.subnodeIds) {
                    const QPointF p = screenPointForSubnode(subnodeId, viewRect, frame, pointMap);
                    if (p.isNull()) {
                        continue;
                    }
                    centerPoint += p;
                    ++pointCount;
                }
                if (pointCount <= 0) {
                    continue;
                }
                centerPoint /= static_cast<qreal>(pointCount);
                elementLabels.push_back({centerPoint + QPointF(sp(4.0), sp(4.0)), element.id, isElementSelected(element.id)});
            }

            std::vector<const IdLabel*> placedNodes;
            std::vector<const IdLabel*> placedElements;
            const auto tryNode = [&](const IdLabel& label) {
                if (reserveIdLabel(label.baseline, decimalDigits(label.id))) {
                    placedNodes.push_back(&label);
                }
            };
            const auto tryElement = [&](const IdLabel& label) {
                if (reserveIdLabel(label.baseline, 1 + decimalDigits(label.id))) {
                    placedElements.push_back(&label);
                }
            };
            for (const IdLabel& label : nodeLabels) {
                if (label.selected) {
                    tryNode(label);
                }
            }
            for (const IdLabel& label : elementLabels) {
                if (label.selected) {
                    tryElement(label);
                }
            }
            // 节点与它相连的单元在屏幕上挨着，谁先试谁占住位置。把画布按棋盘分块：一种颜色的块里节点
            // 先占位，另一种颜色的块里单元先占位，剩下的再去填空，两类编号才各留下一部分。
            const auto nodeBlock = [&](const QPointF& baseline) {
                const int column = static_cast<int>(std::floor((baseline.x() - idCanvas.left()) / (idCharWidth * 8.0)));
                const int row = static_cast<int>(std::floor((baseline.y() - idCanvas.top()) / (idLineHeight * 2.0)));
                return ((column + row) & 1) == 0;
            };
            for (int round = 0; round < 2; ++round) {
                const bool ownBlocks = round == 0;
                for (const IdLabel& label : nodeLabels) {
                    if (!label.selected && nodeBlock(label.baseline) == ownBlocks) {
                        tryNode(label);
                    }
                }
                for (const IdLabel& label : elementLabels) {
                    if (!label.selected && nodeBlock(label.baseline) != ownBlocks) {
                        tryElement(label);
                    }
                }
            }
            painter.setPen(QColor(235, 241, 247, 220));
            for (const IdLabel* label : placedNodes) {
                painter.drawText(label->baseline, QString::number(label->id));
            }
            painter.setPen(QColor(255, 255, 255, 190));
            for (const IdLabel* label : placedElements) {
                painter.drawText(label->baseline, QStringLiteral("E%1").arg(label->id));
            }
        }

        const bool hasPreviewArrows =
            std::any_of(previewTexts_.begin(), previewTexts_.end(), [](const PreviewText& previewText) {
                return previewText.showArrow && previewText.arrowVector.lengthSquared() > 1.0e-16f;
            });
        if (displayOptions_.showValues
            || hasPreviewArrows
            || (displayOptions_.showGround
                && displayOptions_.showGroundReactions
                && groundPlaneDisplay_.enabled)) {
            QFont valueFont = painter.font();
            valueFont.setFamily(QStringLiteral("Microsoft YaHei"));
            valueFont.setPointSizeF(8.0 * overlayFontScale);
            valueFont.setBold(true);
            painter.setFont(valueFont);
            for (const PreviewText& previewText : previewTexts_) {
                if (!shouldRenderPreviewTextBySelection(previewText)) {
                    continue;
                }
                if (previewText.showWithGround) {
                    if (!(displayOptions_.showGround
                          && displayOptions_.showGroundReactions
                          && groundPlaneDisplay_.enabled)) {
                        continue;
                    }
                } else if (!displayOptions_.showValues && !previewText.showArrow) {
                    continue;
                }
                if (!displayOptions_.showMembranes && previewText.elementId > 0 && guiModel_ != nullptr) {
                    const gt::model::Element* element = guiModel_->findElement(previewText.elementId);
                    if (element != nullptr && gt::model::isMembraneElement(*element)) {
                        continue;
                    }
                }
                const QPointF screenPoint = projectPoint(previewText.modelPoint, viewRect, frame.scale, frame.center);
                if (previewText.showArrow && previewText.arrowVector.lengthSquared() > 1.0e-16f) {
                    const QVector3D arrowEndPoint = previewText.modelPoint + previewText.arrowVector;
                    QPointF arrowEnd = projectPoint(arrowEndPoint, viewRect, frame.scale, frame.center);
                    QPointF vector = arrowEnd - screenPoint;
                    double vectorLength = std::hypot(vector.x(), vector.y());
                    if (vectorLength > 1.0e-8) {
                        vector /= vectorLength;
                        const double arrowLength = gp(38.0);
                        const QPointF tip = screenPoint - vector * gp(4.0);
                        const QPointF tail = tip - vector * arrowLength;
                        const QColor arrowColor =
                            previewText.arrowColor.isValid() ? previewText.arrowColor : previewText.color;
                        drawScreenArrow(painter, tail, tip, arrowColor, overlayUi, 2.1, symbolZoom);
                    }
                }
                if (!previewText.label.isEmpty()
                    && (displayOptions_.showValues
                        || previewText.showWithGround
                        || previewText.showArrow)) {
                    painter.setPen(previewText.color);
                    painter.drawText(screenPoint + QPointF(sp(6.0), -sp(6.0)), previewText.label);
                }
            }
        }

        if ((nodalScalarStyle_.enabled || elementScalarStyle_.enabled) && !galleryCell) {
            const bool lightBg = (displayStyle_.backgroundMode == BackgroundMode::SolidColor
                                  && displayStyle_.backgroundColor.lightnessF() > 0.62);
            const QRectF legendRect = scalarLegendRect(safeRect, overlayScale);
            const auto range = scalarLegendRange();
            const double displayMin = range[0];
            const double displayMax = range[1];
            const QString label = nodalScalarStyle_.enabled ? nodalScalarStyle_.label : elementScalarStyle_.label;

            QFont titleFont = painter.font();
            titleFont.setFamily(QStringLiteral("Microsoft YaHei"));
            titleFont.setPointSizeF(9.5 * overlayFontScale);
            titleFont.setBold(true);

            QFont tickFont = painter.font();
            tickFont.setFamily(QStringLiteral("Microsoft YaHei"));
            tickFont.setPointSizeF(8.8 * overlayFontScale);
            tickFont.setBold(false);

            const QFontMetricsF titleFm(titleFont);
            const QFontMetricsF tickFm(tickFont);

            auto fmtLegendTick = [](double value) -> QString {
                if (!std::isfinite(value) || std::abs(value) < 1.0e-12) {
                    return QStringLiteral("0");
                }
                const double av = std::abs(value);
                if (av >= 1.0e5 || av < 1.0e-3) {
                    return QString::number(value, 'e', 2);
                }
                if (av >= 100.0) {
                    return QString::number(value, 'f', 1);
                }
                if (av >= 1.0) {
                    return QString::number(value, 'f', 2);
                }
                return QString::number(value, 'f', 3);
            };

            constexpr int kTickCount = 5;
            QStringList tickLabels;
            double maxTickW = 0.0;
            for (int i = 0; i < kTickCount; ++i) {
                const double frac = static_cast<double>(i) / (kTickCount - 1);
                const double val = (1.0 - frac) * displayMax + frac * displayMin;
                const QString text = fmtLegendTick(val);
                tickLabels.push_back(text);
                maxTickW = std::max(maxTickW, tickFm.horizontalAdvance(text));
            }

            const double titleW = titleFm.horizontalAdvance(label);
            const double titleH = titleFm.height();
            const double tickH = tickFm.height();
            const double cardPadX = sp(12.0);
            const double cardPadY = sp(10.0);
            const double tickGap = sp(8.0);
            const double contentW = std::max(titleW, maxTickW + tickGap + legendRect.width());
            const double cardW = contentW + cardPadX * 2.0;
            const double cardRight = std::min(safeRect.right() - sp(10.0), legendRect.right() + cardPadX);
            const double cardLeft = cardRight - cardW;
            const double cardTop = legendRect.top() - titleH - sp(12.0) - cardPadY;
            const double cardBottom = legendRect.bottom() + cardPadY + tickH * 0.25;
            const QRectF cardRect(cardLeft, cardTop, cardW, cardBottom - cardTop);

            // 背景卡片：浅色底白底卡片+深色字，深色底半透明深卡片+浅色字
            painter.save();
            if (lightBg) {
                painter.setBrush(QColor(255, 255, 255, 238));
                painter.setPen(QPen(QColor(180, 194, 210, 230), sp(1.2)));
            } else {
                painter.setBrush(QColor(18, 24, 32, 196));
                painter.setPen(QPen(QColor(100, 116, 139, 150), sp(1.0)));
            }
            painter.drawRoundedRect(cardRect, sp(5.0), sp(5.0));

            // 渐变色带
            QLinearGradient gradient(legendRect.topLeft(), legendRect.bottomLeft());
            for (int stop = 0; stop <= 100; ++stop) {
                const double t = static_cast<double>(stop) / 100.0;
                const double value = (1.0 - t) * displayMax + t * displayMin;
                gradient.setColorAt(t, nodalScalarStyle_.enabled ? nodalScalarColor(value) : elementScalarColor(value));
            }
            painter.setPen(QPen(lightBg ? QColor(71, 85, 105, 220) : QColor(230, 235, 240, 210), sp(1.1)));
            painter.setBrush(gradient);
            painter.drawRect(legendRect);

            // 图例标题
            painter.setFont(titleFont);
            painter.setPen(lightBg ? QColor(27, 54, 93) : QColor(240, 244, 248, 235));
            painter.drawText(QRectF(cardRect.left() + cardPadX,
                                    cardRect.top() + cardPadY * 0.6,
                                    cardRect.width() - cardPadX * 2.0,
                                    titleH + sp(4.0)),
                             Qt::AlignCenter,
                             label);

            // 5 档刻度线与刻度值
            painter.setFont(tickFont);
            const QColor tickTextColor = lightBg ? QColor(30, 41, 59) : QColor(235, 240, 246, 225);
            const QColor tickLineColor = lightBg ? QColor(71, 85, 105) : QColor(220, 228, 236, 200);
            for (int i = 0; i < kTickCount; ++i) {
                const double frac = static_cast<double>(i) / (kTickCount - 1);
                const double y = legendRect.top() + frac * legendRect.height();
                painter.setPen(QPen(tickLineColor, sp(1.0)));
                painter.drawLine(QPointF(legendRect.left() - sp(4.0), y), QPointF(legendRect.left(), y));
                painter.setPen(tickTextColor);
                painter.drawText(QRectF(cardRect.left() + cardPadX,
                                        y - tickH * 0.55,
                                        legendRect.left() - cardRect.left() - cardPadX - tickGap,
                                        tickH * 1.1),
                                 Qt::AlignRight | Qt::AlignVCenter,
                                 tickLabels[i]);
            }
            painter.restore();
        }

        // 只有参考模型才会带来显示模型之外的子节点；没有参考模型时本帧的表就是完整的，不必再抄一份。
        std::unordered_map<int, QPointF> referencePointMap;
        if (referenceModel_ != nullptr) {
            referencePointMap = annotationPointMap(viewRect, frame, projectedPoints);
        }
        const std::unordered_map<int, QPointF>& previewPointMap = referenceModel_ != nullptr ? referencePointMap : pointMap;
        auto previewScreenPoint = [&](int id, QPointF* point) {
            const auto found = previewPointMap.find(id);
            if (found != previewPointMap.end()) { *point = found->second; return true; }
            return tryScreenPointForSubnode(id, viewRect, frame, previewPointMap, point);
        };
        const bool drivePick=property("driveSelectionActive").toBool();
        const auto visiblePreviewSegments = activePreviewSegments() + measurementSegments_;
        for (const PreviewSegment& segment : visiblePreviewSegments) {
            QPointF a;
            QPointF b;
            if (!previewScreenPoint(segment.startSubnodeId, &a)
                || !previewScreenPoint(segment.endSubnodeId, &b)) {
                continue;
            }
            if (drivePick) {
                painter.setPen(QPen(QColor(20,25,32,215),sp(6.5),Qt::SolidLine,Qt::RoundCap));
                painter.drawLine(a,b);
            }
            painter.setPen(QPen(segment.color, sp(drivePick ? 4. : 2.2), segment.style, Qt::RoundCap, Qt::RoundJoin));
            painter.drawLine(a, b);
        }
        for (const PreviewMarker& marker : previewMarkers_) {
            if (marker.showWithGround
                && !(displayOptions_.showGround
                     && displayOptions_.showGroundReactions
                     && groundPlaneDisplay_.enabled)) {
                continue;
            }
            QPointF p;
            if (!tryScreenPointForSubnode(marker.subnodeId, viewRect, frame, previewPointMap, &p)) {
                continue;
            }
            QFont markerFont = painter.font();
            markerFont.setFamily(QStringLiteral("Microsoft YaHei"));
            markerFont.setPointSizeF((marker.emphasis ? 10.5 : 8.0) * overlayFontScale);
            markerFont.setBold(marker.emphasis);
            painter.setFont(markerFont);
            if (drivePick && marker.emphasis && !marker.label.isEmpty()) {
                // Keep the focused joint readable over nearby constraints and body faces.
                painter.save();
                painter.setPen(QPen(QColor("#111b27"),sp(4.0)));
                painter.setBrush(marker.color);
                painter.drawEllipse(p,sp(8.0),sp(8.0));
                painter.setPen(QPen(marker.color,sp(2.0)));
                painter.setBrush(Qt::NoBrush);
                painter.drawEllipse(p,sp(12.0),sp(12.0));
                const QFontMetricsF fm(markerFont);
                const QSizeF size(fm.horizontalAdvance(marker.label)+sp(10.),fm.height()+sp(3.));
                QRectF badge(p+QPointF(sp(14.),-size.height()-sp(4.)),size);
                if (badge.right()>safeRect.right()-sp(8.)) badge.moveRight(p.x()-sp(14.));
                if (badge.top()<safeRect.top()) badge.moveTop(p.y()+sp(4.));
                painter.setPen(Qt::NoPen);
                painter.setBrush(QColor("#101924"));
                painter.drawRoundedRect(badge,sp(4.),sp(4.));
                painter.setPen(marker.color);
                painter.drawText(badge,Qt::AlignCenter,marker.label);
                painter.restore();
                continue;
            }
            if (marker.emphasis) {
                painter.setPen(QPen(QColor(255, 255, 255, 245), sp(2.4)));
                painter.setBrush(QColor(marker.color.red(), marker.color.green(), marker.color.blue(), 72));
                painter.drawEllipse(p, sp(12.0), sp(12.0));
                painter.setPen(QPen(marker.color, sp(3.0)));
                painter.setBrush(QColor(255, 255, 255, 245));
                painter.drawEllipse(p, sp(7.0), sp(7.0));
                painter.setPen(Qt::NoPen);
                painter.setBrush(marker.color);
                painter.drawEllipse(p, sp(3.3), sp(3.3));
                painter.setPen(QPen(QColor(255, 255, 255, 250), sp(1.4)));
                painter.drawText(p + QPointF(sp(12.0), -sp(12.0)), marker.label);
            } else {
                painter.setPen(Qt::NoPen);
                painter.setBrush(marker.color);
                painter.drawEllipse(p, sp(5.0), sp(5.0));
                painter.setPen(QPen(QColor(248, 244, 250), sp(1.0)));
                painter.drawText(p + QPointF(sp(8.0), -sp(8.0)), marker.label);
            }
        }

        for (const PreviewMarker& marker : measurementMarkers_) {
            QPointF center;
            if (previewScreenPoint(marker.subnodeId, &center)) {
                const double radius = sp(kMeasurementPointDiameter / 2.0);
                painter.setPen(Qt::NoPen);
                painter.setBrush(marker.color);
                painter.drawEllipse(center, radius, radius);
            }
        }

        if (!aiAnnotations_.isEmpty() || !measurementAnnotations_.isEmpty()) {
            AiAnnotationLayoutStats layoutStats;
            const QVector<AnnotationPlacement> placements =
                layoutAnnotations(safeRect, frame, previewPointMap, overlayScale, &layoutStats);
            const QFont fullFont = annotationFont(overlayFontScale, false);
            const QFont compactFont = annotationFont(overlayFontScale, true);
            QTextOption textOption;
            textOption.setWrapMode(QTextOption::WordWrap);
            textOption.setAlignment(Qt::AlignLeft | Qt::AlignVCenter);
            const auto drawScreenArrow = [&painter, &sp](const QPointF& from,
                                                         const QPointF& to,
                                                         const QColor& color) {
                const QLineF line(from, to);
                if (line.length() < 1.0) {
                    return;
                }
                painter.setPen(QPen(color, sp(2.2), Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
                painter.setBrush(Qt::NoBrush);
                painter.drawLine(line);
                const double angle = std::atan2(line.dy(), line.dx());
                const double headLength = sp(9.0);
                const QPointF headLeft =
                    to - QPointF(std::cos(angle - 0.45) * headLength, std::sin(angle - 0.45) * headLength);
                const QPointF headRight =
                    to - QPointF(std::cos(angle + 0.45) * headLength, std::sin(angle + 0.45) * headLength);
                QPolygonF head;
                head << to << headLeft << headRight;
                painter.setPen(Qt::NoPen);
                painter.setBrush(color);
                painter.drawPolygon(head);
            };
            painter.setRenderHint(QPainter::Antialiasing, true);
            // 尺寸线与方向箭头先画，标签压在上面。
            for (const AnnotationPlacement& item : placements) {
                const AiAnnotation& annotation = *item.annotation;
                if (annotation.isDimension) {
                    drawScreenArrow(item.dimensionStart, item.dimensionEnd, annotation.color);
                    drawScreenArrow(item.dimensionEnd, item.dimensionStart, annotation.color);
                }
                if (!item.offscreen && annotation.showArrow && annotation.arrowVector.lengthSquared() > 1.0e-12f) {
                    const QPointF arrowDelta = projectDirectionVector(annotation.arrowVector, frame.scale);
                    drawScreenArrow(item.anchor, item.anchor + arrowDelta, annotation.color);
                }
            }
            const auto nearestBoxPoint = [](const QRectF& box, const QPointF& point) {
                return QPointF(std::clamp(point.x(), box.left(), box.right()),
                               std::clamp(point.y(), box.top(), box.bottom()));
            };
            for (const AnnotationPlacement& item : placements) {
                const AiAnnotation& annotation = *item.annotation;
                const QColor textColor = item.ai ? QColor(248, 250, 252) : annotation.color;
                if (item.offscreen) {
                    if (!item.placed) {
                        continue;
                    }
                    // 锚点在视野外：贴边画一个指向锚点方向的小三角和简短文字。
                    const QPointF center = safeRect.center();
                    const double angle = std::atan2(item.anchor.y() - center.y(), item.anchor.x() - center.x());
                    const QPointF tip = nearestBoxPoint(safeRect.adjusted(sp(4.0), sp(4.0), -sp(4.0), -sp(4.0)),
                                                        item.box.center() + QPointF(std::cos(angle), std::sin(angle))
                                                                                * (0.5 * item.box.width() + sp(10.0)));
                    QPolygonF head;
                    head << tip
                         << tip - QPointF(std::cos(angle - 0.55), std::sin(angle - 0.55)) * sp(9.0)
                         << tip - QPointF(std::cos(angle + 0.55), std::sin(angle + 0.55)) * sp(9.0);
                    painter.setPen(Qt::NoPen);
                    painter.setBrush(annotation.color);
                    painter.drawPolygon(head);
                    painter.setPen(QPen(annotationBorderColor(annotation.color), sp(1.0)));
                    painter.setBrush(annotationFillColor(annotation.color));
                    painter.drawRoundedRect(item.box, sp(4.0), sp(4.0));
                    painter.setFont(compactFont);
                    painter.setPen(textColor);
                    painter.drawText(item.box, Qt::AlignCenter, item.text);
                    continue;
                }
                if (!item.placed) {
                    // 拥挤被隐藏的数值标签只留锚点小圆点，表示此处有值。
                    painter.setPen(Qt::NoPen);
                    painter.setBrush(annotation.color);
                    painter.drawEllipse(item.anchor, sp(2.2), sp(2.2));
                    continue;
                }
                if (annotation.compact) {
                    if (item.leader) {
                        painter.setPen(QPen(annotationBorderColor(annotation.color), sp(1.0)));
                        painter.drawLine(nearestBoxPoint(item.box, item.anchor), item.anchor);
                    }
                    painter.setPen(Qt::NoPen);
                    painter.setBrush(annotation.color);
                    painter.drawEllipse(item.anchor, sp(2.6), sp(2.6));
                    painter.setPen(QPen(annotationBorderColor(annotation.color), sp(1.0)));
                    painter.setBrush(annotationFillColor(annotation.color));
                    painter.drawRoundedRect(item.box, sp(3.0), sp(3.0));
                    painter.setFont(compactFont);
                    painter.setPen(textColor);
                    painter.drawText(item.box, Qt::AlignCenter, item.text);
                    continue;
                }
                const QPointF attachPoint = nearestBoxPoint(item.box, item.anchor);
                painter.setPen(QPen(annotationBorderColor(annotation.color), sp(1.4), Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
                painter.drawLine(attachPoint, item.anchor);
                painter.setBrush(annotation.color);
                painter.drawEllipse(item.anchor, sp(3.8), sp(3.8));
                painter.setBrush(annotationFillColor(annotation.color));
                painter.drawRoundedRect(item.box, sp(5.0), sp(5.0));
                painter.setFont(fullFont);
                painter.setPen(textColor);
                painter.drawText(item.box.adjusted(sp(10.0), sp(6.0), -sp(10.0), -sp(6.0)), item.text, textOption);
            }
        }
    }

    if (!aiLegend_.isEmpty() && !galleryCell) {
        QFont legendFont = painter.font();
        legendFont.setFamily(QStringLiteral("Microsoft YaHei"));
        legendFont.setPointSizeF(9.0 * overlayFontScale);
        legendFont.setBold(false);
        painter.setFont(legendFont);
        const QFontMetricsF legendMetrics(legendFont);
        const double swatchSize = sp(11.0);
        const double rowHeight = std::max(swatchSize + sp(4.0), legendMetrics.height() + sp(3.0));
        const QRectF legendBox = aiLegendRect(safeRect, overlayScale);
        painter.setRenderHint(QPainter::Antialiasing, true);
        painter.setPen(QPen(QColor(148, 163, 184, 200), sp(1.0)));
        painter.setBrush(QColor(15, 23, 42, 190));
        painter.drawRoundedRect(legendBox, sp(6.0), sp(6.0));
        double rowY = legendBox.top() + sp(7.0);
        for (const AiLegendEntry& entry : aiLegend_) {
            const QRectF swatch(legendBox.left() + sp(8.0),
                                rowY + (rowHeight - swatchSize) * 0.5,
                                swatchSize,
                                swatchSize);
            painter.setPen(QPen(QColor(255, 255, 255, 120), sp(0.8)));
            painter.setBrush(entry.color);
            painter.drawRoundedRect(swatch, sp(2.0), sp(2.0));
            painter.setPen(QColor(241, 245, 249));
            painter.drawText(QRectF(swatch.right() + sp(7.0),
                                    rowY,
                                    legendBox.right() - swatch.right() - sp(12.0),
                                    rowHeight),
                             Qt::AlignLeft | Qt::AlignVCenter,
                             legendMetrics.elidedText(entry.label, Qt::ElideRight,
                                                      legendBox.right() - swatch.right() - sp(14.0)));
            rowY += rowHeight;
        }
    }

    if (dragSelecting_ && !galleryCell) {
        drawSelectionBox(painter, selectionRect().intersected(safeRect),
                         isCrossingSelection(pressPos_, currentPos_), overlayUi);
    }
}

QPointF SceneViewportWidget::projectPoint(const QVector3D& point,
                                          const QRectF& viewRect,
                                          float scale,
                                          const QVector3D& center) const {
    const QVector3D relative = applyViewRotation(point, center);
    return rotatedPointToScreen(relative, viewRect, scale);
}

QPointF SceneViewportWidget::projectDirectionVector(const QVector3D& vector, float scale) const {
    if (vector.lengthSquared() <= 1.0e-16f) {
        return QPointF(0.0, 0.0);
    }
    const QVector3D rotated = applyViewRotation(vector, QVector3D(0.0f, 0.0f, 0.0f));
    return QPointF(static_cast<double>(rotated.x() * scale * zoomScale_),
                   -static_cast<double>(rotated.z() * scale * zoomScale_));
}

QPointF SceneViewportWidget::rotatedPointToScreen(const QVector3D& rotatedPoint,
                                                  const QRectF& viewRect,
                                                  float scale) const {
    return rotatedPointToScreenWithPan(rotatedPoint, viewRect, scale, panOffset_);
}

QPointF SceneViewportWidget::rotatedPointToScreenWithPan(const QVector3D& rotatedPoint,
                                                         const QRectF& viewRect,
                                                         float scale,
                                                         const QPointF& panOffset) const {
    const double screenX = viewRect.center().x()
                           + panOffset.x()
                           + static_cast<double>(rotatedPoint.x() * scale * zoomScale_);
    const double screenY = viewRect.center().y()
                           + panOffset.y()
                           - static_cast<double>(rotatedPoint.z() * scale * zoomScale_);
    return QPointF(screenX, screenY);
}

double SceneViewportWidget::normalizedDepth(const QVector3D& rotatedPoint, float extent) const {
    const double safeExtent = std::max(1.0, static_cast<double>(extent));
    return std::clamp(-static_cast<double>(rotatedPoint.y()) / safeExtent, -0.95, 0.95);
}

QVector3D SceneViewportWidget::applyViewRotation(const QVector3D& point, const QVector3D& center) const {
    return applyViewRotationWithAngles(point, center, yawDeg_, pitchDeg_);
}

QVector3D SceneViewportWidget::applyViewRotationWithAngles(const QVector3D& point,
                                                           const QVector3D& center,
                                                           float yawDeg,
                                                           float pitchDeg) {
    QVector3D relative = point - center;

    const float yawRad = yawDeg * static_cast<float>(3.14159265358979323846 / 180.0);
    const float pitchRad = pitchDeg * static_cast<float>(3.14159265358979323846 / 180.0);

    const float cosYaw = std::cos(yawRad);
    const float sinYaw = std::sin(yawRad);
    const float cosPitch = std::cos(pitchRad);
    const float sinPitch = std::sin(pitchRad);

    const QVector3D yawRotated(
        relative.x() * cosYaw - relative.y() * sinYaw,
        relative.x() * sinYaw + relative.y() * cosYaw,
        relative.z());

    return QVector3D(
        yawRotated.x(),
        yawRotated.y() * cosPitch - yawRotated.z() * sinPitch,
        yawRotated.y() * sinPitch + yawRotated.z() * cosPitch);
}

QVector3D SceneViewportWidget::applyInverseViewRotation(const QVector3D& rotatedPoint,
                                                        const QVector3D& center) const {
    const float yawRad = yawDeg_ * static_cast<float>(3.14159265358979323846 / 180.0);
    const float pitchRad = pitchDeg_ * static_cast<float>(3.14159265358979323846 / 180.0);

    const float cosYaw = std::cos(yawRad);
    const float sinYaw = std::sin(yawRad);
    const float cosPitch = std::cos(pitchRad);
    const float sinPitch = std::sin(pitchRad);

    const QVector3D pitchRestored(
        rotatedPoint.x(),
        rotatedPoint.y() * cosPitch + rotatedPoint.z() * sinPitch,
        -rotatedPoint.y() * sinPitch + rotatedPoint.z() * cosPitch);

    const QVector3D yawRestored(
        pitchRestored.x() * cosYaw + pitchRestored.y() * sinYaw,
        -pitchRestored.x() * sinYaw + pitchRestored.y() * cosYaw,
        pitchRestored.z());

    return center + yawRestored;
}

SceneViewportWidget::ProjectionFrame SceneViewportWidget::computeProjectionFrame(const QRectF& viewRect) const {
    ProjectionFrame frame;
    if (placementFrameFrozen_ || layerFrameFrozen_) {
        // 放置期间：中心与比例沿用冻结值；深度归一化范围需覆盖全部（含新建）几何，
        // 否则远离冻结中心的新对象深度被截断。
        frame.hasGeometry = true;
        frame.center = placementFrameCenter_;
        const float scaleExtent = std::max(placementFrameExtent_, 1.0e-3f);
        float depthExtent = scaleExtent;
        ensureModelCache();
        const auto coverBox = [&](const QVector3D& minPoint, const QVector3D& maxPoint) {
            for (int corner = 0; corner < 8; ++corner) {
                const QVector3D point((corner & 1) ? maxPoint.x() : minPoint.x(),
                                      (corner & 2) ? maxPoint.y() : minPoint.y(),
                                      (corner & 4) ? maxPoint.z() : minPoint.z());
                depthExtent = std::max(depthExtent, 2.0f * (point - frame.center).length());
            }
        };
        if (modelCache_.hasGeometry) {
            coverBox(modelCache_.minPoint, modelCache_.maxPoint);
        }
        if (geometryLayerActive()) {
            QVector3D layerMin;
            QVector3D layerMax;
            bool layerValid = false;
            geometryLayer_->bounds(&layerMin, &layerMax, &layerValid);
            if (layerValid) {
                coverBox(layerMin, layerMax);
            }
        }
        frame.extent = std::max(depthExtent, 1.0f);
        frame.scale = static_cast<float>(0.72 * std::min(viewRect.width(), viewRect.height()) / scaleExtent);
        return frame;
    }
    if (guiModel_ == nullptr && projectionAnchorModel_ == nullptr) {
        return frame;
    }
    ensureModelCache();
    if (!modelCache_.hasGeometry) {
        return frame;
    }

    frame.hasGeometry = true;
    frame.center = 0.5f * (modelCache_.minPoint + modelCache_.maxPoint);
    const QVector3D span = modelCache_.maxPoint - modelCache_.minPoint;
    frame.extent = std::max({std::abs(span.x()), std::abs(span.y()), std::abs(span.z()), 1.0f});
    frame.scale = static_cast<float>(0.72 * std::min(viewRect.width(), viewRect.height()) / frame.extent);
    return frame;
}

std::vector<SceneViewportWidget::ProjectedSubnode> SceneViewportWidget::projectedSubnodes(const QRectF& viewRect,
                                                                                           const ProjectionFrame& frame) const {
    std::vector<ProjectedSubnode> projected;
    if (guiModel_ == nullptr || !frame.hasGeometry) {
        return projected;
    }

    ensureModelCache();
    const std::vector<ProjectedSubnode>& seeds = modelCache_.activeSubnodes;
    const std::size_t count = seeds.size();
    projected.resize(count);

    // 视角的三角函数一帧只算一次；逐点只剩几次乘加，几万个节点也远不到 1 ms，不必开线程。
    // 各步的浮点运算次序与 applyViewRotationWithAngles + rotatedPointToScreenWithPan 相同，结果逐位一致。
    const float yawRad = yawDeg_ * static_cast<float>(3.14159265358979323846 / 180.0);
    const float pitchRad = pitchDeg_ * static_cast<float>(3.14159265358979323846 / 180.0);
    const float cosYaw = std::cos(yawRad);
    const float sinYaw = std::sin(yawRad);
    const float cosPitch = std::cos(pitchRad);
    const float sinPitch = std::sin(pitchRad);
    const QVector3D center = frame.center;
    const float scale = frame.scale;
    const float zoom = zoomScale_;
    const double originX = viewRect.center().x() + panOffset_.x();
    const double originY = viewRect.center().y() + panOffset_.y();
    for (std::size_t i = 0; i < count; ++i) {
        const ProjectedSubnode& seed = seeds[i];
        const QVector3D relative = seed.modelPoint - center;
        const float rotatedX = relative.x() * cosYaw - relative.y() * sinYaw;
        const float yawedY = relative.x() * sinYaw + relative.y() * cosYaw;
        const float rotatedZ = yawedY * sinPitch + relative.z() * cosPitch;
        projected[i] = ProjectedSubnode{
            seed.id,
            QPointF(originX + static_cast<double>(rotatedX * scale * zoom),
                    originY - static_cast<double>(rotatedZ * scale * zoom)),
            seed.modelPoint
        };
    }
    return projected;
}

const std::unordered_map<int, QPointF>& SceneViewportWidget::framePointMap(
    const std::vector<ProjectedSubnode>& projectedPoints) const {
    const std::size_t count = projectedPoints.size();
    bool reuse = framePointMapBuildId_ == modelCacheBuildId_ && framePointSlots_.size() == count
                 && framePointMap_.size() == count;
    if (reuse && count > 0) {
        // 同一次模型缓存下 id 的次序不变；首尾各核对一个，防止传入的不是本模型的投影。
        const auto first = framePointMap_.find(projectedPoints.front().id);
        const auto last = framePointMap_.find(projectedPoints.back().id);
        reuse = first != framePointMap_.end() && &first->second == framePointSlots_.front()
                && last != framePointMap_.end() && &last->second == framePointSlots_.back();
    }
    if (reuse) {
        for (std::size_t i = 0; i < count; ++i) {
            *framePointSlots_[i] = projectedPoints[i].screenPoint;
        }
        return framePointMap_;
    }

    framePointMap_.clear();
    framePointMap_.reserve(count);
    for (const ProjectedSubnode& point : projectedPoints) {
        framePointMap_[point.id] = point.screenPoint;
    }
    // 表建好后结点地址不再变动。id 有重复时结点数少于点数，上面的 size 核对不过，每帧走这条慢路径。
    framePointSlots_.clear();
    framePointSlots_.reserve(count);
    for (const ProjectedSubnode& point : projectedPoints) {
        framePointSlots_.push_back(&framePointMap_.find(point.id)->second);
    }
    framePointMapBuildId_ = modelCacheBuildId_;
    return framePointMap_;
}

bool SceneViewportWidget::shouldRenderSubnodes() const noexcept {
    if (elementPickFilterActiveForElementPick()) {
        return false;
    }
    // 广义节点拾取显示每个节点的代表点和刚体整体，避免把刚体的所有子节点误当作目标。
    return (displayOptions_.showNodes || !selectedDisplaySubnodeIdSet_.isEmpty()) && pickMode_ != PickMode::Owner;
}

bool SceneViewportWidget::isDisplaySubnodeSelected(int subnodeId) const {
    return selectedDisplaySubnodeIdSet_.contains(subnodeId);
}

bool SceneViewportWidget::isElementSelected(int elementId) const {
    return selectedElementIdSet_.contains(elementId);
}

bool SceneViewportWidget::isSuperElementSelected(int superElementId) const {
    return selectedSuperElementIdSet_.contains(superElementId);
}

bool SceneViewportWidget::isBeamElementSelected(int beamElementId) const {
    return selectedBeamElementIdSet_.contains(beamElementId);
}

bool SceneViewportWidget::selectionOnlyActive() const noexcept {
    return displayOptions_.showOnlySelection;
}

bool SceneViewportWidget::selectionFilterHasSubnode(int subnodeId) const {
    return subnodeId > 0
           && (hasFrozenSelectionOnlyFilter()
                   ? selectionOnlySubnodeIdSet_.contains(subnodeId)
                   : selectionFilterSubnodeIdSet_.contains(subnodeId));
}

bool SceneViewportWidget::shouldRenderOwnerBySelection(const gt::model::GeneralizedNode& node) const {
    if (!hiddenOwnerIds_.isEmpty() && hiddenOwnerIds_.contains(node.id)) {
        return false;
    }
    const auto previewColor = groupPreviewStyle_.ownerColors.find(node.id);
    if (previewColor != groupPreviewStyle_.ownerColors.end() && previewColor->second.alpha() == 0) return false;
    if (nodePickIsolationEnabled_) {
        return true;
    }
    if (elementPickFilterActiveForElementPick()) {
        return false;
    }
    if (!selectionOnlyActive()) {
        return true;
    }
    const bool frozen = hasFrozenSelectionOnlyFilter();
    if (frozen ? selectionOnlyOwnerIdSet_.contains(node.id)
               : (isOwnerSelected(node.id) || isOwnerHighlighted(node.id))) {
        return true;
    }

    // Endpoints, guides and pulley centres define the isolated element's path.
    // Keep those points available without bringing their parent solids into view.
    const bool hasElements = frozen
        ? !selectionOnlyElementIdSet_.isEmpty() || !selectionOnlyBeamElementIdSet_.isEmpty()
              || !selectionOnlySuperElementIdSet_.isEmpty()
        : !selectedElementIdSet_.isEmpty() || !selectedBeamElementIdSet_.isEmpty()
              || !selectedSuperElementIdSet_.isEmpty();
    if (hasElements) {
        return false;
    }
    for (const auto& subnode : node.subnodes) {
        if (selectionFilterHasSubnode(subnode.id)) {
            return true;
        }
    }
    return false;
}

bool SceneViewportWidget::elementPickFilterActiveForElementPick() const noexcept {
    return elementPickFilterActive_ && pickMode_ == PickMode::Element;
}

bool SceneViewportWidget::elementPassesPickFilter(int elementId) const noexcept {
    return !elementPickFilterActive_
           || pickMode_ != PickMode::Element
           || elementPickFilterIdSet_.contains(elementId);
}

bool SceneViewportWidget::shouldRenderElementBySelection(const gt::model::Element& element) const {
    if (nodePickIsolationEnabled_) {
        return false;
    }
    if (!elementPassesPickFilter(element.id)) {
        return false;
    }
    if (selectionOnlyActive() && hasFrozenSelectionOnlyFilter()) {
        return selectionOnlyElementIdSet_.contains(element.id);
    }
    return !selectionOnlyActive()
           || isElementSelected(element.id)
           || isElementHighlighted(element.id)
           || element.id == flashingElementSegmentElementId_;
}

bool SceneViewportWidget::shouldRenderSuperElementBySelection(const gt::model::SuperElement& superElement) const {
    if (nodePickIsolationEnabled_) {
        return false;
    }
    if (elementPickFilterActiveForElementPick()) {
        return false;
    }
    if (selectionOnlyActive() && hasFrozenSelectionOnlyFilter()) {
        return selectionOnlySuperElementIdSet_.contains(superElement.id);
    }
    return !selectionOnlyActive() || isSuperElementSelected(superElement.id);
}

bool SceneViewportWidget::shouldRenderBeamElementBySelection(const gt::model::BeamElement& beamElement) const {
    if (nodePickIsolationEnabled_) {
        return false;
    }
    if (elementPickFilterActiveForElementPick()) {
        return false;
    }
    if (selectionOnlyActive() && hasFrozenSelectionOnlyFilter()) {
        return selectionOnlyBeamElementIdSet_.contains(beamElement.id);
    }
    return !selectionOnlyActive() || isBeamElementSelected(beamElement.id);
}

bool SceneViewportWidget::shouldRenderPointLoadBySelection(int loadId) const {
    if (elementPickFilterActiveForElementPick()) {
        return false;
    }
    return !selectionOnlyActive()
           || !hasFrozenSelectionOnlyFilter()
           || selectionOnlyPointLoadIdSet_.contains(loadId);
}

bool SceneViewportWidget::shouldRenderLineLoadBySelection(int loadId) const {
    if (elementPickFilterActiveForElementPick()) {
        return false;
    }
    return !selectionOnlyActive()
           || !hasFrozenSelectionOnlyFilter()
           || selectionOnlyLineLoadIdSet_.contains(loadId);
}

bool SceneViewportWidget::shouldRenderSurfaceLoadBySelection(int loadId) const {
    if (elementPickFilterActiveForElementPick()) {
        return false;
    }
    return !selectionOnlyActive()
           || !hasFrozenSelectionOnlyFilter()
           || selectionOnlySurfaceLoadIdSet_.contains(loadId);
}

bool SceneViewportWidget::shouldRenderInflationLoadBySelection(int loadId) const {
    if (elementPickFilterActiveForElementPick()) {
        return false;
    }
    return !selectionOnlyActive()
           || !hasFrozenSelectionOnlyFilter()
           || selectionOnlyInflationLoadIdSet_.contains(loadId);
}

bool SceneViewportWidget::shouldRenderConstraintBySelection(int constraintId) const {
    if (pickMode_ == PickMode::Constraint && elementPickFilterActive_
        && !elementPickFilterIdSet_.contains(constraintId)) {
        return false;
    }
    if (elementPickFilterActiveForElementPick()) {
        return false;
    }
    return !selectionOnlyActive()
           || !hasFrozenSelectionOnlyFilter()
           || selectionOnlyConstraintIdSet_.contains(constraintId);
}

bool SceneViewportWidget::shouldRenderPreviewTextBySelection(const PreviewText& previewText) const {
    if (!selectionOnlyActive() || !hasFrozenSelectionOnlyFilter()) {
        return true;
    }
    if (previewText.showWithGround) {
        return selectionFilterHasSubnode(previewText.elementId);
    }
    if (previewText.elementId > 0) {
        return selectionOnlyElementIdSet_.contains(previewText.elementId);
    }
    if (previewText.elementId < 0) {
        return selectionOnlyBeamElementIdSet_.contains(-previewText.elementId);
    }

    for (const ProjectedSubnode& point : modelCache_.activeSubnodes) {
        if (!selectionOnlySubnodeIdSet_.contains(point.id)) {
            continue;
        }
        const QVector3D delta = point.modelPoint - previewText.modelPoint;
        if (delta.lengthSquared() <= 1.0e-6f) {
            return true;
        }
    }
    return false;
}

bool SceneViewportWidget::tryAiAnnotationAnchor(const AiAnnotation& annotation,
                                                const QRectF& safeRect,
                                                const ProjectionFrame& frame,
                                                const std::unordered_map<int, QPointF>& projectedPointMap,
                                                QPointF* screenPointOut) const {
    if (screenPointOut == nullptr || guiModel_ == nullptr) {
        return false;
    }
    const QString kind = annotation.targetKind.trimmed().toLower();
    if (kind == QStringLiteral("point")) {
        *screenPointOut = projectPoint(annotation.modelPoint, safeRect, frame.scale, frame.center);
        return true;
    }
    if (kind == QStringLiteral("subnode")) {
        return tryScreenPointForSubnode(annotation.targetId, safeRect, frame, projectedPointMap, screenPointOut);
    }
    if (kind == QStringLiteral("ownernode") || kind == QStringLiteral("owner")) {
        const gt::model::GeneralizedNode* node = guiModel_->findGeneralizedNode(annotation.targetId);
        if (node == nullptr) {
            return false;
        }
        *screenPointOut = projectPoint(representativePointForNode(*node), safeRect, frame.scale, frame.center);
        return true;
    }
    if (kind == QStringLiteral("lineelement") || kind == QStringLiteral("element")) {
        const gt::model::Element* element = guiModel_->findElement(annotation.targetId);
        if (element == nullptr || element->subnodeIds.empty()) {
            return false;
        }
        QPointF center(0.0, 0.0);
        int count = 0;
        for (int subnodeId : element->subnodeIds) {
            QPointF point;
            if (tryScreenPointForSubnode(subnodeId, safeRect, frame, projectedPointMap, &point)) {
                center += point;
                ++count;
            }
        }
        if (count <= 0) {
            return false;
        }
        *screenPointOut = center / static_cast<qreal>(count);
        return true;
    }
    if (kind == QStringLiteral("beamelement") || kind == QStringLiteral("beam")) {
        const gt::model::BeamElement* beam = guiModel_->findBeamElement(annotation.targetId);
        if (beam == nullptr) {
            return false;
        }
        QPointF a;
        QPointF b;
        if (!tryScreenPointForSubnode(beam->startSubnodeId, safeRect, frame, projectedPointMap, &a)
            || !tryScreenPointForSubnode(beam->endSubnodeId, safeRect, frame, projectedPointMap, &b)) {
            return false;
        }
        *screenPointOut = 0.5 * (a + b);
        return true;
    }
    if (kind == QStringLiteral("constraint")) {
        const gt::model::Constraint* constraint = guiModel_->findConstraint(annotation.targetId);
        if (constraint == nullptr || constraint->subnodeIds.empty()) {
            return false;
        }
        QPointF center(0.0, 0.0);
        int count = 0;
        for (int subnodeId : constraint->subnodeIds) {
            QPointF point;
            if (tryScreenPointForSubnode(subnodeId, safeRect, frame, projectedPointMap, &point)) {
                center += point;
                ++count;
            }
        }
        if (count <= 0) {
            return false;
        }
        *screenPointOut = center / static_cast<qreal>(count);
        return true;
    }
    if (kind == QStringLiteral("pointload") || kind == QStringLiteral("load")) {
        const gt::model::PointLoad* load = guiModel_->findLoad(annotation.targetId);
        return load != nullptr
                   && tryScreenPointForSubnode(load->targetSubnodeId, safeRect, frame, projectedPointMap, screenPointOut);
    }
    if (kind == QStringLiteral("lineload")) {
        const gt::model::LineLoad* load = guiModel_->findLineLoad(annotation.targetId);
        if (load == nullptr) {
            return false;
        }
        AiAnnotation targetAnnotation = annotation;
        targetAnnotation.targetKind =
            load->targetKind == gt::model::LineLoadTargetKind::BeamElement
                ? QStringLiteral("beamElement")
                : QStringLiteral("lineElement");
        targetAnnotation.targetId = load->targetElementId;
        return tryAiAnnotationAnchor(targetAnnotation, safeRect, frame, projectedPointMap, screenPointOut);
    }
    if (kind == QStringLiteral("surfaceload")) {
        const gt::model::SurfaceLoad* load = guiModel_->findSurfaceLoad(annotation.targetId);
        if (load == nullptr) {
            return false;
        }
        const std::vector<int>& ids = load->projectedHullSubnodeIds.empty()
                                          ? load->targetSubnodeIds
                                          : load->projectedHullSubnodeIds;
        QPointF center(0.0, 0.0);
        int count = 0;
        for (int subnodeId : ids) {
            QPointF point;
            if (tryScreenPointForSubnode(subnodeId, safeRect, frame, projectedPointMap, &point)) {
                center += point;
                ++count;
            }
        }
        if (count <= 0) {
            return false;
        }
        *screenPointOut = center / static_cast<qreal>(count);
        return true;
    }
    if (kind == QStringLiteral("inflationload")) {
        const gt::model::InflationLoad* load = guiModel_->findInflationLoad(annotation.targetId);
        if (load == nullptr) {
            return false;
        }
        bool ok = false;
        const QVector3D centroid = inflationDisplayCentroid(*guiModel_, *load, &ok);
        if (!ok) {
            return false;
        }
        *screenPointOut = projectPoint(centroid, safeRect, frame.scale, frame.center);
        return true;
    }
    return false;
}

QFont SceneViewportWidget::annotationFont(double overlayFontScale, bool compact) {
    QFont font(QStringLiteral("Microsoft YaHei"));
    font.setPointSizeF((compact ? 8.0 : 9.0) * overlayFontScale);
    font.setBold(true);
    return font;
}

QRectF SceneViewportWidget::aiLegendRect(const QRectF& safeRect, double overlayScale) const {
    if (aiLegend_.isEmpty() || galleryCellIndex_ >= 0) {
        return {};
    }
    const double overlayFactor = std::max(1.0, overlayScale);
    const double overlayUi = gt::ui::UiScale::instance().scale() * overlayFactor;
    const double overlayFontScale = gt::ui::UiScale::instance().fontScale() * overlayFactor;
    const auto sp = [overlayUi](double value) { return value * overlayUi; };
    QFont legendFont(QStringLiteral("Microsoft YaHei"));
    legendFont.setPointSizeF(9.0 * overlayFontScale);
    const QFontMetricsF legendMetrics(legendFont);
    const double swatchSize = sp(11.0);
    const double rowHeight = std::max(swatchSize + sp(4.0), legendMetrics.height() + sp(3.0));
    double maxLabelWidth = 0.0;
    for (const AiLegendEntry& entry : aiLegend_) {
        maxLabelWidth = std::max(maxLabelWidth, legendMetrics.horizontalAdvance(entry.label));
    }
    const double boxWidth = std::min(swatchSize + maxLabelWidth + sp(26.0), safeRect.width() * 0.45);
    const double boxHeight = rowHeight * aiLegend_.size() + sp(14.0);
    return QRectF(safeRect.right() - boxWidth - sp(12.0), safeRect.top() + sp(46.0), boxWidth, boxHeight);
}

QVector<QRectF> SceneViewportWidget::overlayObstacleRects(const QRectF& safeRect, double overlayScale) const {
    const double overlayUi = gt::ui::UiScale::instance().scale() * std::max(1.0, overlayScale);
    const auto sp = [overlayUi](double value) { return value * overlayUi; };
    const bool galleryCell = galleryCellIndex_ >= 0;
    QVector<QRectF> rects;
    if ((nodalScalarStyle_.enabled || elementScalarStyle_.enabled) && !galleryCell) {
        rects.push_back(scalarLegendRect(safeRect, overlayScale).adjusted(-sp(104.0), -sp(18.0), sp(4.0), sp(4.0)));
    }
    const QRectF legend = aiLegendRect(safeRect, overlayScale);
    if (!legend.isEmpty()) {
        rects.push_back(legend.adjusted(-sp(4.0), -sp(4.0), sp(4.0), sp(4.0)));
    }
    if (displayOptions_.showAxis && !galleryCell) {
        rects.push_back(QRectF(safeRect.left(), safeRect.bottom() - sp(112.0), sp(118.0), sp(112.0)));
    }
    if (displayOptions_.showBrandOverlay && !galleryCell) {
        rects.push_back(QRectF(safeRect.left(), safeRect.top(), sp(232.0), sp(40.0)));
    }
    return rects;
}

QVector<SceneViewportWidget::AnnotationPlacement> SceneViewportWidget::layoutAnnotations(
    const QRectF& safeRect,
    const ProjectionFrame& frame,
    const std::unordered_map<int, QPointF>& projectedPointMap,
    double overlayScale,
    AiAnnotationLayoutStats* statsOut) const {
    const double overlayFactor = std::max(1.0, overlayScale);
    const double overlayUi = gt::ui::UiScale::instance().scale() * overlayFactor;
    const double overlayFontScale = gt::ui::UiScale::instance().fontScale() * overlayFactor;
    const auto sp = [overlayUi](double value) { return value * overlayUi; };
    AiAnnotationLayoutStats stats;
    stats.total = aiAnnotations_.size();
    QVector<AnnotationPlacement> items;
    if ((aiAnnotations_.isEmpty() && measurementAnnotations_.isEmpty()) || safeRect.width() < 2.0
        || safeRect.height() < 2.0) {
        if (statsOut != nullptr) {
            *statsOut = stats;
        }
        return items;
    }
    items.reserve(aiAnnotations_.size() + measurementAnnotations_.size());

    // 被标注线/梁单元的屏幕线段：标签不压在这些构件上，并优先放在构件的垂直方向。
    std::vector<QPointF> memberDirection;
    std::vector<QLineF> annotatedSegments;
    const auto screenPolyline = [&](const AiAnnotation& annotation) {
        std::vector<QPointF> polyline;
        const QString kind = annotation.targetKind.trimmed().toLower();
        std::vector<int> subnodeIds;
        if (kind == QStringLiteral("lineelement") || kind == QStringLiteral("element")) {
            if (const gt::model::Element* element = guiModel_->findElement(annotation.targetId)) {
                subnodeIds = element->subnodeIds;
            }
        } else if (kind == QStringLiteral("beamelement") || kind == QStringLiteral("beam")) {
            if (const gt::model::BeamElement* beam = guiModel_->findBeamElement(annotation.targetId)) {
                subnodeIds = {beam->startSubnodeId, beam->endSubnodeId};
            }
        }
        for (int subnodeId : subnodeIds) {
            const auto found = projectedPointMap.find(subnodeId);
            if (found != projectedPointMap.end()) {
                polyline.push_back(found->second);
            }
        }
        return polyline;
    };

    // 1) 求锚点。文字说明类先排，紧凑数值标签后排：拥挤时先保住说明。
    const auto collect = [&](const QVector<AiAnnotation>& source, bool ai, bool compactPass) {
        for (const AiAnnotation& annotation : source) {
            if (annotation.compact != compactPass) {
                continue;
            }
            const QString text = annotation.text.trimmed();
            if (text.isEmpty()) {
                continue;
            }
            QPointF anchor;
            if (!tryAiAnnotationAnchor(annotation, safeRect, frame, projectedPointMap, &anchor)) {
                if (ai) {
                    ++stats.missingTarget;
                }
                continue;
            }
            AnnotationPlacement item;
            item.annotation = &annotation;
            item.ai = ai;
            item.text = text;
            item.anchor = anchor;
            if (annotation.isDimension) {
                item.dimensionStart = anchor;
                item.dimensionEnd = projectPoint(annotation.dimensionEndPoint, safeRect, frame.scale, frame.center);
                item.anchor = 0.5 * (item.dimensionStart + item.dimensionEnd);
            }
            item.offscreen = !safeRect.adjusted(-1.0, -1.0, 1.0, 1.0).contains(item.anchor);
            items.push_back(item);
            QPointF direction(0.0, 0.0);
            const std::vector<QPointF> polyline = annotation.isDimension ? std::vector<QPointF>{} : screenPolyline(annotation);
            if (polyline.size() >= 2) {
                for (std::size_t index = 1; index < polyline.size(); ++index) {
                    annotatedSegments.emplace_back(polyline[index - 1], polyline[index]);
                }
                const QPointF span = polyline.back() - polyline.front();
                const double length = std::hypot(span.x(), span.y());
                if (length > 1.0) {
                    direction = span / length;
                }
            }
            memberDirection.push_back(direction);
        }
    };
    collect(aiAnnotations_, true, false);
    collect(measurementAnnotations_, false, false);
    collect(aiAnnotations_, true, true);
    collect(measurementAnnotations_, false, true);

    // 2) 已占区域的网格索引：图例、坐标轴、各锚点小圆点，以及已放下的标签。
    const double cell = std::max(24.0, sp(48.0));
    std::vector<QRectF> occupied;
    std::unordered_map<long long, std::vector<int>> grid;
    std::vector<unsigned int> seen;
    unsigned int stamp = 0;
    const auto cellKey = [](int cx, int cy) {
        return (static_cast<long long>(cx) << 32) ^ static_cast<long long>(static_cast<unsigned int>(cy));
    };
    const auto addOccupied = [&](const QRectF& rect) {
        const int index = static_cast<int>(occupied.size());
        occupied.push_back(rect);
        const int cx0 = static_cast<int>(std::floor(rect.left() / cell));
        const int cx1 = static_cast<int>(std::floor(rect.right() / cell));
        const int cy0 = static_cast<int>(std::floor(rect.top() / cell));
        const int cy1 = static_cast<int>(std::floor(rect.bottom() / cell));
        for (int cx = cx0; cx <= cx1; ++cx) {
            for (int cy = cy0; cy <= cy1; ++cy) {
                grid[cellKey(cx, cy)].push_back(index);
            }
        }
        return index;
    };
    const auto overlapArea = [&](const QRectF& rect, int ignoreIndex) {
        ++stamp;
        if (seen.size() < occupied.size()) {
            seen.resize(occupied.size(), 0u);
        }
        double total = 0.0;
        const int cx0 = static_cast<int>(std::floor(rect.left() / cell));
        const int cx1 = static_cast<int>(std::floor(rect.right() / cell));
        const int cy0 = static_cast<int>(std::floor(rect.top() / cell));
        const int cy1 = static_cast<int>(std::floor(rect.bottom() / cell));
        for (int cx = cx0; cx <= cx1; ++cx) {
            for (int cy = cy0; cy <= cy1; ++cy) {
                const auto found = grid.find(cellKey(cx, cy));
                if (found == grid.end()) {
                    continue;
                }
                for (int index : found->second) {
                    if (index == ignoreIndex || seen[static_cast<std::size_t>(index)] == stamp) {
                        continue;
                    }
                    seen[static_cast<std::size_t>(index)] = stamp;
                    const QRectF intersection = rect.intersected(occupied[static_cast<std::size_t>(index)]);
                    if (!intersection.isEmpty()) {
                        total += intersection.width() * intersection.height();
                    }
                }
            }
        }
        return total;
    };
    for (const QRectF& rect : overlayObstacleRects(safeRect, overlayScale)) {
        addOccupied(rect);
    }
    std::vector<int> anchorIndex(static_cast<std::size_t>(items.size()), -1);
    QPointF anchorsCenter(0.0, 0.0);
    int onscreenCount = 0;
    for (int i = 0; i < items.size(); ++i) {
        const AnnotationPlacement& item = items[i];
        if (item.offscreen) {
            continue;
        }
        const double radius = sp(item.annotation->compact ? 3.5 : 5.0);
        anchorIndex[static_cast<std::size_t>(i)] =
            addOccupied(QRectF(item.anchor - QPointF(radius, radius), QSizeF(2.0 * radius, 2.0 * radius)));
        anchorsCenter += item.anchor;
        ++onscreenCount;
    }
    anchorsCenter = onscreenCount > 0 ? anchorsCenter / static_cast<double>(onscreenCount) : safeRect.center();

    // 被标注构件线段的网格索引（只登记安全区内的部分）：候选标签压到这些线段时降级。
    std::unordered_map<long long, std::vector<int>> segmentGrid;
    std::vector<unsigned int> segmentSeen(annotatedSegments.size(), 0u);
    unsigned int segmentStamp = 0;
    for (int index = 0; index < static_cast<int>(annotatedSegments.size()); ++index) {
        const QLineF& segment = annotatedSegments[static_cast<std::size_t>(index)];
        const QRectF bounds = QRectF(segment.p1(), segment.p2()).normalized().adjusted(-1.0, -1.0, 1.0, 1.0).intersected(safeRect);
        if (bounds.isEmpty()) {
            continue;
        }
        const int cx0 = static_cast<int>(std::floor(bounds.left() / cell));
        const int cx1 = static_cast<int>(std::floor(bounds.right() / cell));
        const int cy0 = static_cast<int>(std::floor(bounds.top() / cell));
        const int cy1 = static_cast<int>(std::floor(bounds.bottom() / cell));
        for (int cx = cx0; cx <= cx1; ++cx) {
            for (int cy = cy0; cy <= cy1; ++cy) {
                segmentGrid[cellKey(cx, cy)].push_back(index);
            }
        }
    }
    const auto segmentCrossings = [&](const QRectF& rect) {
        ++segmentStamp;
        int crossings = 0;
        const int cx0 = static_cast<int>(std::floor(rect.left() / cell));
        const int cx1 = static_cast<int>(std::floor(rect.right() / cell));
        const int cy0 = static_cast<int>(std::floor(rect.top() / cell));
        const int cy1 = static_cast<int>(std::floor(rect.bottom() / cell));
        for (int cx = cx0; cx <= cx1; ++cx) {
            for (int cy = cy0; cy <= cy1; ++cy) {
                const auto found = segmentGrid.find(cellKey(cx, cy));
                if (found == segmentGrid.end()) {
                    continue;
                }
                for (int index : found->second) {
                    if (segmentSeen[static_cast<std::size_t>(index)] == segmentStamp) {
                        continue;
                    }
                    segmentSeen[static_cast<std::size_t>(index)] = segmentStamp;
                    const QLineF& segment = annotatedSegments[static_cast<std::size_t>(index)];
                    if (segmentHitsRect(segment.p1(), segment.p2(), rect)) {
                        ++crossings;
                    }
                }
            }
        }
        return crossings;
    };

    // 标签只放在安全区内，顶部让出工具条高度（与旧版夹取范围一致）。
    const QRectF area(safeRect.left() + sp(8.0),
                      safeRect.top() + sp(42.0),
                      std::max(1.0, safeRect.width() - sp(16.0)),
                      std::max(1.0, safeRect.height() - sp(50.0)));
    const QFontMetricsF fullMetrics(annotationFont(overlayFontScale, false));
    const QFontMetricsF compactMetrics(annotationFont(overlayFontScale, true));
    const std::array<double, 4> fullRadii = {sp(16.0), sp(36.0), sp(64.0), sp(100.0)};
    const std::array<double, 3> compactRadii = {sp(4.0), sp(14.0), sp(30.0)};

    // 3) 逐个放置。
    for (int i = 0; i < items.size(); ++i) {
        AnnotationPlacement& item = items[i];
        const bool compact = item.annotation->compact;
        if (item.offscreen) {
            if (item.ai) {
                ++stats.offscreen;
            }
            if (compact) {
                continue;
            }
            // 视野外的说明：在锚点方向的边缘放一个简短签条（绘制时加指向三角）。
            const QString shortText = compactMetrics.elidedText(item.text, Qt::ElideRight, sp(120.0));
            const double w = compactMetrics.horizontalAdvance(shortText) + sp(12.0);
            const double h = compactMetrics.height() + sp(6.0);
            const QPointF center = area.center();
            QPointF direction = item.anchor - center;
            const double length = std::hypot(direction.x(), direction.y());
            direction = length > 1.0e-9 ? direction / length : QPointF(1.0, 0.0);
            const QRectF inner = area.adjusted(0.5 * w + sp(14.0), 0.5 * h + sp(4.0),
                                               -(0.5 * w + sp(14.0)), -(0.5 * h + sp(4.0)));
            double t = 0.0;
            if (inner.isValid()) {
                t = std::numeric_limits<double>::max();
                if (direction.x() > 1.0e-9) t = std::min(t, (inner.right() - center.x()) / direction.x());
                if (direction.x() < -1.0e-9) t = std::min(t, (inner.left() - center.x()) / direction.x());
                if (direction.y() > 1.0e-9) t = std::min(t, (inner.bottom() - center.y()) / direction.y());
                if (direction.y() < -1.0e-9) t = std::min(t, (inner.top() - center.y()) / direction.y());
                t = std::max(0.0, t);
            }
            const QPointF boxCenter = center + direction * t;
            item.text = shortText;
            item.box = QRectF(boxCenter.x() - 0.5 * w, boxCenter.y() - 0.5 * h, w, h);
            item.placed = true;
            item.leader = false;
            addOccupied(item.box);
            continue;
        }

        double w = 0.0;
        double h = 0.0;
        if (compact) {
            w = compactMetrics.horizontalAdvance(item.text) + sp(10.0);
            h = compactMetrics.height() + sp(4.0);
        } else {
            const QRectF measured =
                fullMetrics.boundingRect(QRectF(0.0, 0.0, sp(190.0), sp(180.0)), Qt::TextWordWrap, item.text);
            w = std::clamp(measured.width() + sp(20.0), sp(84.0), sp(210.0));
            h = std::clamp(measured.height() + sp(14.0), sp(30.0), sp(130.0));
        }

        // 方位顺序：显式 placement 优先；线/梁单元先取与构件垂直的方位（标签放在构件旁而不是压在构件上），
        // 同等时按“背离各标注锚点中心”，标签尽量放在结构外侧。
        std::array<int, 8> order = {0, 1, 2, 3, 4, 5, 6, 7};
        QPointF outward = item.anchor - anchorsCenter;
        const double outwardLength = std::hypot(outward.x(), outward.y());
        outward = outwardLength > 1.0 ? outward / outwardLength : QPointF(0.7, -0.7);
        const QPointF member = memberDirection[static_cast<std::size_t>(i)];
        const auto directionKey = [&outward, &member](int index) {
            const QPointF& raw = kAnnotationDirections[static_cast<std::size_t>(index)];
            const double length = std::hypot(raw.x(), raw.y());
            const QPointF d = raw / length;
            const double along = std::abs(d.x() * member.x() + d.y() * member.y());
            return std::make_pair(std::round(along * 10.0) / 10.0, -(d.x() * outward.x() + d.y() * outward.y()));
        };
        std::stable_sort(order.begin(), order.end(),
                         [&directionKey](int a, int b) { return directionKey(a) < directionKey(b); });
        const int preferred = annotationPlacementDirection(item.annotation->placement);
        if (preferred >= 0) {
            std::rotate(order.begin(), std::find(order.begin(), order.end(), preferred),
                        std::find(order.begin(), order.end(), preferred) + 1);
        }
        const auto candidateBox = [&](int direction, double radius) {
            const QPointF& d = kAnnotationDirections[static_cast<std::size_t>(direction)];
            const QPointF center = item.anchor + QPointF(d.x() * (radius + 0.5 * w), d.y() * (radius + 0.5 * h));
            return QRectF(center.x() - 0.5 * w, center.y() - 0.5 * h, w, h);
        };

        const int radiusCount = compact ? static_cast<int>(compactRadii.size()) : static_cast<int>(fullRadii.size());
        // 首选既不压其他标签/图例、也不压被标注构件的位置；没有时退而求只压构件线的位置
        // （clean），再没有：数值签条隐藏，说明标注取重叠最少处。
        bool found = false;
        QRectF best;
        int bestRadius = 0;
        double bestScore = std::numeric_limits<double>::max();
        bool hasClean = false;
        QRectF clean;
        int cleanRadius = 0;
        int cleanCrossings = std::numeric_limits<int>::max();
        for (int r = 0; r < radiusCount && !found; ++r) {
            const double radius = compact ? compactRadii[static_cast<std::size_t>(r)] : fullRadii[static_cast<std::size_t>(r)];
            for (int direction : order) {
                const QRectF box = candidateBox(direction, radius);
                if (!area.contains(box)) {
                    continue;
                }
                const double overlap = overlapArea(box, anchorIndex[static_cast<std::size_t>(i)]);
                const int crossings = annotatedSegments.empty() ? 0 : segmentCrossings(box);
                if (overlap <= 0.0 && crossings == 0) {
                    best = box;
                    bestRadius = r;
                    found = true;
                    break;
                }
                if (overlap <= 0.0 && crossings < cleanCrossings) {
                    hasClean = true;
                    clean = box;
                    cleanRadius = r;
                    cleanCrossings = crossings;
                }
                const double score = overlap + 0.25 * crossings * w * h + 0.02 * r * w * h;
                if (score < bestScore) {
                    bestScore = score;
                    best = box;
                    bestRadius = r;
                }
            }
        }
        if (!found && hasClean) {
            found = true;
            best = clean;
            bestRadius = cleanRadius;
        }
        if (!found) {
            if (compact) {
                if (item.ai) {
                    ++stats.hiddenCrowded;
                }
                continue;
            }
            if (bestScore == std::numeric_limits<double>::max()) {
                // 没有完全落在安全区内的位置（锚点贴边）：沿首选方位放置后夹回安全区。
                QRectF box = candidateBox(order[0], fullRadii[0]);
                box.moveLeft(std::clamp(box.left(), area.left(), std::max(area.left(), area.right() - w)));
                box.moveTop(std::clamp(box.top(), area.top(), std::max(area.top(), area.bottom() - h)));
                best = box;
                bestRadius = 0;
            }
        }
        item.box = best;
        item.placed = true;
        item.leader = !compact || bestRadius > 0;
        addOccupied(best);
        if (item.ai) {
            ++stats.placed;
        }
    }
    if (statsOut != nullptr) {
        *statsOut = stats;
    }
    return items;
}

QVector3D SceneViewportWidget::viewDirectionForAngles(float yawDeg, float pitchDeg) {
    constexpr double kDegToRad = 3.14159265358979323846 / 180.0;
    const double yaw = static_cast<double>(yawDeg) * kDegToRad;
    const double pitch = static_cast<double>(pitchDeg) * kDegToRad;
    return QVector3D(static_cast<float>(std::sin(yaw) * std::cos(pitch)),
                     static_cast<float>(std::cos(yaw) * std::cos(pitch)),
                     static_cast<float>(-std::sin(pitch)));
}

void SceneViewportWidget::viewAnglesForDirection(const QVector3D& viewDirection, float* yawDeg, float* pitchDeg) {
    constexpr double kRadToDeg = 180.0 / 3.14159265358979323846;
    double x = viewDirection.x();
    double y = viewDirection.y();
    double z = viewDirection.z();
    const double length = std::sqrt(x * x + y * y + z * z);
    if (!(length > 1.0e-12)) {
        x = 0.0;
        y = 1.0;
        z = 0.0;
    } else {
        x /= length;
        y /= length;
        z /= length;
    }
    const double pitch = std::clamp(std::asin(std::clamp(-z, -1.0, 1.0)) * kRadToDeg, -89.0, 89.0);
    const double horizontal = std::hypot(x, y);
    // 竖直视线（俯视/仰视）偏航角任意，取 0：屏幕上方为 +Y。
    const double yaw = horizontal > 1.0e-6 ? std::atan2(x, y) * kRadToDeg : 0.0;
    if (yawDeg != nullptr) {
        *yawDeg = static_cast<float>(yaw);
    }
    if (pitchDeg != nullptr) {
        *pitchDeg = static_cast<float>(pitch);
    }
}

bool SceneViewportWidget::hasAiDecorations() const noexcept {
    return !aiAnnotations_.isEmpty() || !aiLegend_.isEmpty() || aiSpotlightActive_ || !groupPreviewStyle_.isEmpty();
}

SceneViewportWidget::ViewDescription SceneViewportWidget::describeView() const {
    ViewDescription description;
    constexpr double kDegToRad = 3.14159265358979323846 / 180.0;
    const double yaw = static_cast<double>(yawDeg_) * kDegToRad;
    const double pitch = static_cast<double>(pitchDeg_) * kDegToRad;
    description.yawDeg = yawDeg_;
    description.pitchDeg = pitchDeg_;
    description.zoomScale = zoomScale_;
    description.viewDirection = viewDirectionForAngles(yawDeg_, pitchDeg_);
    description.screenRight = QVector3D(static_cast<float>(std::cos(yaw)), static_cast<float>(-std::sin(yaw)), 0.0f);
    description.screenUp = QVector3D(static_cast<float>(std::sin(yaw) * std::sin(pitch)),
                                     static_cast<float>(std::cos(yaw) * std::sin(pitch)),
                                     static_cast<float>(std::cos(pitch)));
    description.spotlight = aiSpotlightActive_;
    description.selectionOnly = displayOptions_.showOnlySelection;
    description.gallery = galleryActive();
    description.elementScalar = elementScalarStyle_.enabled;
    description.elementScalarLabel = elementScalarStyle_.label;
    description.nodalScalar = nodalScalarStyle_.enabled;
    description.nodalScalarLabel = nodalScalarStyle_.label;
    if (elementScalarStyle_.enabled || nodalScalarStyle_.enabled) {
        const auto range = scalarLegendRange();
        description.scalarMin = range[0];
        description.scalarMax = range[1];
    }
    description.aiLegendEntries = aiLegend_.size();
    description.aiHighlights = !groupPreviewStyle_.isEmpty();
    if (guiModel_ == nullptr) {
        return description;
    }
    const QRectF safeRect = currentSafeRect();
    const ProjectionFrame frame = computeProjectionFrame(safeRect);
    description.hasGeometry = frame.hasGeometry && safeRect.width() > 1.0 && safeRect.height() > 1.0;
    if (!description.hasGeometry) {
        return description;
    }
    ensureModelCache();
    description.modelMin = modelCache_.minPoint;
    description.modelMax = modelCache_.maxPoint;
    const std::vector<ProjectedSubnode> points = projectedSubnodes(safeRect, frame);
    std::unordered_map<int, QPointF> pointMap;
    pointMap.reserve(points.size());
    const bool filtered = selectionOnlyActive();
    for (const ProjectedSubnode& point : points) {
        pointMap[point.id] = point.screenPoint;
        if (filtered && !selectionFilterHasSubnode(point.id)) {
            continue;
        }
        ++description.totalSubnodes;
        if (!safeRect.contains(point.screenPoint)) {
            continue;
        }
        if (description.visibleSubnodes == 0) {
            description.visibleMin = description.visibleMax = point.modelPoint;
        } else {
            description.visibleMin = QVector3D(std::min(description.visibleMin.x(), point.modelPoint.x()),
                                               std::min(description.visibleMin.y(), point.modelPoint.y()),
                                               std::min(description.visibleMin.z(), point.modelPoint.z()));
            description.visibleMax = QVector3D(std::max(description.visibleMax.x(), point.modelPoint.x()),
                                               std::max(description.visibleMax.y(), point.modelPoint.y()),
                                               std::max(description.visibleMax.z(), point.modelPoint.z()));
        }
        ++description.visibleSubnodes;
    }
    description.hasVisibleBounds = description.visibleSubnodes > 0;
    const auto midpointOnScreen = [&](const std::vector<int>& subnodeIds) {
        QPointF sum(0.0, 0.0);
        int count = 0;
        for (int subnodeId : subnodeIds) {
            const auto found = pointMap.find(subnodeId);
            if (found != pointMap.end()) {
                sum += found->second;
                ++count;
            }
        }
        return count > 0 && safeRect.contains(sum / static_cast<double>(count));
    };
    for (const gt::model::Element& element : guiModel_->elements()) {
        if (filtered && !shouldRenderElementBySelection(element)) {
            continue;
        }
        ++description.totalElements;
        if (midpointOnScreen(element.subnodeIds)) {
            ++description.visibleElements;
        }
    }
    for (const gt::model::BeamElement& beam : guiModel_->beamElements()) {
        if (filtered && !shouldRenderBeamElementBySelection(beam)) {
            continue;
        }
        ++description.totalBeams;
        if (midpointOnScreen({beam.startSubnodeId, beam.endSubnodeId})) {
            ++description.visibleBeams;
        }
    }
    layoutAnnotations(safeRect, frame, annotationPointMap(safeRect, frame, points), 1.0, &description.annotations);
    return description;
}

std::unordered_map<int, QPointF> SceneViewportWidget::annotationPointMap(
    const QRectF& safeRect,
    const ProjectionFrame& frame,
    const std::vector<ProjectedSubnode>& projectedPoints) const {
    std::unordered_map<int, QPointF> pointMap;
    pointMap.reserve(projectedPoints.size());
    for (const ProjectedSubnode& point : projectedPoints) {
        pointMap[point.id] = point.screenPoint;
    }
    if (referenceModel_ != nullptr && guiModel_ != nullptr) {
        for (const auto& node : referenceModel_->generalizedNodes()) {
            for (const auto& point : node.subnodes) {
                if (guiModel_->findSubnode(point.id) == nullptr) {
                    pointMap[point.id] = projectPoint(point.localCoord, safeRect, frame.scale, frame.center);
                }
            }
        }
    }
    return pointMap;
}

QVector<SceneViewportWidget::VisibleItem> SceneViewportWidget::visibleItemsInRegion(const QRectF& region,
                                                                                    const QStringList& kinds,
                                                                                    int limit,
                                                                                    int* totalOut) const {
    QVector<VisibleItem> items;
    if (totalOut != nullptr) {
        *totalOut = 0;
    }
    if (guiModel_ == nullptr) {
        return items;
    }
    const QRectF safeRect = currentSafeRect();
    const ProjectionFrame frame = computeProjectionFrame(safeRect);
    if (!frame.hasGeometry || safeRect.width() <= 1.0 || safeRect.height() <= 1.0) {
        return items;
    }
    const QRectF target(safeRect.left() + region.left() * safeRect.width(),
                        safeRect.top() + region.top() * safeRect.height(),
                        region.width() * safeRect.width(),
                        region.height() * safeRect.height());
    const auto wants = [&kinds](const QString& kind) { return kinds.isEmpty() || kinds.contains(kind); };
    const auto normalized = [&safeRect](const QPointF& point) {
        return QPointF((point.x() - safeRect.left()) / safeRect.width(), (point.y() - safeRect.top()) / safeRect.height());
    };
    const std::vector<ProjectedSubnode> points = projectedSubnodes(safeRect, frame);
    std::unordered_map<int, QPointF> pointMap;
    pointMap.reserve(points.size());
    for (const ProjectedSubnode& point : points) {
        pointMap[point.id] = point.screenPoint;
    }
    const bool filtered = selectionOnlyActive();
    if (wants(QStringLiteral("ownerNode"))) {
        for (const gt::model::GeneralizedNode& node : guiModel_->generalizedNodes()) {
            if (filtered && !shouldRenderOwnerBySelection(node)) {
                continue;
            }
            const QPointF screen = projectPoint(representativePointForNode(node), safeRect, frame.scale, frame.center);
            if (target.contains(screen)) {
                items.push_back({QStringLiteral("ownerNode"), node.id, normalized(screen)});
            }
        }
    }
    const auto midpoint = [&pointMap](const std::vector<int>& subnodeIds, QPointF* out) {
        QPointF sum(0.0, 0.0);
        int count = 0;
        for (int subnodeId : subnodeIds) {
            const auto found = pointMap.find(subnodeId);
            if (found != pointMap.end()) {
                sum += found->second;
                ++count;
            }
        }
        if (count == 0) {
            return false;
        }
        *out = sum / static_cast<double>(count);
        return true;
    };
    if (wants(QStringLiteral("lineElement"))) {
        for (const gt::model::Element& element : guiModel_->elements()) {
            if (filtered && !shouldRenderElementBySelection(element)) {
                continue;
            }
            QPointF screen;
            if (midpoint(element.subnodeIds, &screen) && target.contains(screen)) {
                items.push_back({QStringLiteral("lineElement"), element.id, normalized(screen)});
            }
        }
    }
    if (wants(QStringLiteral("beamElement"))) {
        for (const gt::model::BeamElement& beam : guiModel_->beamElements()) {
            if (filtered && !shouldRenderBeamElementBySelection(beam)) {
                continue;
            }
            QPointF screen;
            if (midpoint({beam.startSubnodeId, beam.endSubnodeId}, &screen) && target.contains(screen)) {
                items.push_back({QStringLiteral("beamElement"), beam.id, normalized(screen)});
            }
        }
    }
    std::stable_sort(items.begin(), items.end(), [](const VisibleItem& a, const VisibleItem& b) {
        if (std::abs(a.normalizedPosition.x() - b.normalizedPosition.x()) > 1.0e-4) {
            return a.normalizedPosition.x() < b.normalizedPosition.x();
        }
        return a.normalizedPosition.y() < b.normalizedPosition.y();
    });
    if (totalOut != nullptr) {
        *totalOut = items.size();
    }
    if (limit >= 0 && items.size() > limit) {
        items.resize(limit);
    }
    return items;
}

QVector<QRectF> SceneViewportWidget::aiAnnotationLabelRects() const {
    QVector<QRectF> rects;
    if (guiModel_ == nullptr || aiAnnotations_.isEmpty()) {
        return rects;
    }
    const QRectF safeRect = currentSafeRect();
    const ProjectionFrame frame = computeProjectionFrame(safeRect);
    if (!frame.hasGeometry) {
        return rects;
    }
    const std::unordered_map<int, QPointF> pointMap = annotationPointMap(safeRect, frame, projectedSubnodes(safeRect, frame));
    for (const AnnotationPlacement& item : layoutAnnotations(safeRect, frame, pointMap, 1.0, nullptr)) {
        if (item.ai && item.placed && !item.offscreen) {
            rects.push_back(item.box);
        }
    }
    return rects;
}

bool SceneViewportWidget::modelPointsOnScreen(const QVector<QVector3D>& points, double margin) const {
    if (points.isEmpty()) {
        return false;
    }
    const QRectF safeRect = currentSafeRect();
    const ProjectionFrame frame = computeProjectionFrame(safeRect);
    if (!frame.hasGeometry || safeRect.width() <= 2.0 * margin || safeRect.height() <= 2.0 * margin) {
        return false;
    }
    const QRectF inner = safeRect.adjusted(margin, margin, -margin, -margin);
    for (const QVector3D& point : points) {
        if (!inner.contains(projectPoint(point, safeRect, frame.scale, frame.center))) {
            return false;
        }
    }
    return true;
}

SceneViewportWidget::ViewportHit SceneViewportWidget::hitTestAt(const QPointF& position) const {
    ViewportHit hit;
    if (guiModel_ == nullptr) {
        return hit;
    }
    const QRectF safeRect = currentSafeRect();
    const ProjectionFrame frame = computeProjectionFrame(safeRect);
    if (!frame.hasGeometry || !safeRect.contains(position)) {
        return hit;
    }
    const std::vector<ProjectedSubnode> points = projectedSubnodes(safeRect, frame);
    std::unordered_map<int, QPointF> pointMap;
    pointMap.reserve(points.size());
    for (const ProjectedSubnode& point : points) {
        pointMap[point.id] = point.screenPoint;
    }
    double subnodeDistance = 1.0e100;
    const bool presentation = presentationPicking(*this);
    const int subnodeId = !presentation && shouldRenderSubnodes()
        ? nearestSubnodeAt(position, points, &subnodeDistance) : 0;
    const PickedElement picked = nearestElementAt(position, pointMap);
    if (subnodeId > 0 && subnodeDistance <= std::max(8.0, picked.distance + 2.0)) {
        const int ownerId = guiModel_->ownerNodeIdForSubnode(subnodeId);
        const gt::model::GeneralizedNode* owner = ownerId > 0 ? guiModel_->findGeneralizedNode(ownerId) : nullptr;
        if (owner != nullptr && owner->subnodes.size() <= 1
            && (!selectionOnlyActive() || shouldRenderOwnerBySelection(*owner))) {
            hit.kind = QStringLiteral("ownerNode");
            hit.id = ownerId;
        } else {
            hit.kind = QStringLiteral("subnode");
            hit.id = subnodeId;
        }
        hit.ownerId = ownerId;
        return hit;
    }
    if (picked.beamElementId > 0 && picked.distance <= 10.0) {
        hit.kind = QStringLiteral("beamElement");
        hit.id = picked.beamElementId;
        return hit;
    }
    if (picked.elementId > 0 && picked.distance <= 10.0) {
        hit.kind = QStringLiteral("lineElement");
        hit.id = picked.elementId;
        return hit;
    }
    if (!presentation && displayOptions_.showConstraints) {
        double constraintDistance = 1.0e100;
        const int constraintId = nearestConstraintAt(position, pointMap, &constraintDistance);
        if (constraintId > 0 && constraintDistance <= 12.0) {
            hit.kind = QStringLiteral("constraint");
            hit.id = constraintId;
            return hit;
        }
    }
    const int ownerId = ownerAt(position, safeRect, frame, points);
    if (ownerId > 0) {
        hit.kind = QStringLiteral("ownerNode");
        hit.id = ownerId;
        hit.ownerId = ownerId;
    }
    return hit;
}

bool SceneViewportWidget::hasFrozenSelectionOnlyFilter() const noexcept {
    return selectionOnlyFilterCaptured_;
}

void SceneViewportWidget::captureSelectionOnlyFilter() {
    rebuildSelectionFilterCache();
    selectionOnlyFilterCaptured_ = true;
    selectionOnlyOwnerIdSet_ = selectedOwnerIdSet_;
    selectionOnlyElementIdSet_ = selectedElementIdSet_;
    selectionOnlySubnodeIdSet_ = selectionFilterSubnodeIdSet_;
    selectionOnlyConstraintIdSet_ = selectedConstraintIdSet_;
    selectionOnlySuperElementIdSet_ = selectedSuperElementIdSet_;
    selectionOnlyBeamElementIdSet_ = selectedBeamElementIdSet_;
    selectionOnlyPointLoadIdSet_ = selectedPointLoadIdSet_;
    selectionOnlyLineLoadIdSet_ = selectedLineLoadIdSet_;
    selectionOnlySurfaceLoadIdSet_ = selectedSurfaceLoadIdSet_;
    selectionOnlyInflationLoadIdSet_ = selectedInflationLoadIdSet_;
}

void SceneViewportWidget::clearSelectionOnlyFilter() {
    selectionOnlyFilterCaptured_ = false;
    selectionOnlyOwnerIdSet_.clear();
    selectionOnlyElementIdSet_.clear();
    selectionOnlySubnodeIdSet_.clear();
    selectionOnlyConstraintIdSet_.clear();
    selectionOnlySuperElementIdSet_.clear();
    selectionOnlyBeamElementIdSet_.clear();
    selectionOnlyPointLoadIdSet_.clear();
    selectionOnlyLineLoadIdSet_.clear();
    selectionOnlySurfaceLoadIdSet_.clear();
    selectionOnlyInflationLoadIdSet_.clear();
}

void SceneViewportWidget::rebuildSelectionFilterCache() {
    selectionFilterSubnodeIdSet_.clear();
    auto addSubnode = [this](int subnodeId) {
        if (subnodeId > 0) {
            selectionFilterSubnodeIdSet_.insert(subnodeId);
        }
    };

    for (int subnodeId : selectedSubnodeIds_) {
        addSubnode(subnodeId);
    }
    for (int subnodeId : selectedDisplaySubnodeIds_) {
        addSubnode(subnodeId);
    }

    if (guiModel_ == nullptr) {
        return;
    }

    for (int ownerId : selectedOwnerIds_) {
        for (int subnodeId : activeSubnodeIdsForOwner(ownerId)) {
            addSubnode(subnodeId);
        }
        for (int subnodeId : interactiveSubnodeIdsForOwner(ownerId)) {
            addSubnode(subnodeId);
        }
    }

    if (!selectedElementIdSet_.isEmpty()) {
        for (const auto& element : guiModel_->elements()) {
            if (!selectedElementIdSet_.contains(element.id)) {
                continue;
            }
            for (int subnodeId : element.subnodeIds) {
                addSubnode(subnodeId);
            }
        }
    }

    if (!selectedInflationLoadIdSet_.isEmpty()) {
        for (const auto& load : guiModel_->inflationLoads()) {
            if (!selectedInflationLoadIdSet_.contains(load.id)) {
                continue;
            }
            for (int elementId : load.targetMembraneElementIds) {
                const gt::model::Element* element = guiModel_->findElement(elementId);
                if (element == nullptr) {
                    continue;
                }
                for (int subnodeId : element->subnodeIds) {
                    addSubnode(subnodeId);
                }
            }
        }
    }

    if (!selectedSuperElementIdSet_.isEmpty()) {
        for (const auto& superElement : guiModel_->superElements()) {
            if (!selectedSuperElementIdSet_.contains(superElement.id)) {
                continue;
            }
            for (int subnodeId : superElement.subnodeIds) {
                addSubnode(subnodeId);
            }
        }
    }

    if (!selectedBeamElementIdSet_.isEmpty()) {
        for (const auto& beamElement : guiModel_->beamElements()) {
            if (!selectedBeamElementIdSet_.contains(beamElement.id)) {
                continue;
            }
            addSubnode(beamElement.startSubnodeId);
            addSubnode(beamElement.endSubnodeId);
        }
    }

}

bool SceneViewportWidget::isElementHighlighted(int elementId) const {
    return elementId > 0 && flashingElementIds_.contains(elementId);
}

bool SceneViewportWidget::isElementSegmentHighlighted(int elementId, std::size_t segmentIndex) const {
    return elementId > 0
           && elementId == flashingElementSegmentElementId_
           && flashingElementSegmentIndex_ > 0
           && static_cast<int>(segmentIndex) == flashingElementSegmentIndex_ - 1;
}

bool SceneViewportWidget::isOwnerSelected(int ownerId) const {
    // 原网格沿用结构层的分件材质和选中轮廓，几何选择不写回结构区。
    if (ownerId <= 0) return false;
    if (geometryLayerInteractive()) {
        return geometryLayer_->selectedIds().contains(gt::geometry::GeometryViewLayer::retainedMeshId(ownerId));
    }
    return selectedOwnerIdSet_.contains(ownerId);
}

QVector<int> SceneViewportWidget::selectedOwnerIds() const {
    return selectedOwnerIds_;
}

QVector<int> SceneViewportWidget::activeSubnodeIdsForOwner(int ownerId) const {
    if (guiModel_ == nullptr || ownerId <= 0) {
        return {};
    }
    ensureModelCache();
    const auto it = modelCache_.ownerActiveSubnodeIds.find(ownerId);
    return it == modelCache_.ownerActiveSubnodeIds.end() ? QVector<int>{} : it->second;
}

QVector<int> SceneViewportWidget::interactiveSubnodeIdsForOwner(int ownerId) const {
    if (guiModel_ == nullptr || ownerId <= 0) {
        return {};
    }
    ensureModelCache();
    const auto it = modelCache_.ownerInteractiveSubnodeIds.find(ownerId);
    return it == modelCache_.ownerInteractiveSubnodeIds.end() ? QVector<int>{} : it->second;
}

QVector3D SceneViewportWidget::representativePointForNode(const gt::model::GeneralizedNode& node) const {
    ensureModelCache();
    const auto it = modelCache_.representativePoints.find(node.id);
    return it == modelCache_.representativePoints.end()
               ? QVector3D(0.0f, 0.0f, 0.0f)
               : it->second;
}

SceneViewportWidget::PickedElement SceneViewportWidget::nearestElementAt(
    const QPointF& screenPoint,
    const std::unordered_map<int, QPointF>& projectedPointMap,
    bool lineOnly) const {
    PickedElement best;
    if (guiModel_ == nullptr) {
        return best;
    }

    const QRectF safeRect = currentSafeRect();
    const ProjectionFrame frame = computeProjectionFrame(safeRect);
    if (!frame.hasGeometry) {
        return best;
    }

    for (const auto& element : guiModel_->elements()) {
        if (!shouldRenderElementBySelection(element)) {
            continue;
        }
        if (element.subnodeIds.size() < 2) {
            continue;
        }
        if (element.analysisType != 0 && element.analysisType != 1) {
            continue;
        }
        if (gt::model::isMembraneElement(element)
            && (!displayOptions_.showMembranes || (presentationPicking(*this) && displayStyle_.membraneOpacity == 0.0))) {
            continue;
        }
        if (lineOnly && gt::model::isMembraneElement(element)) {
            continue;
        }

        if (!lineOnly && gt::model::isMembraneElement(element) && element.subnodeIds.size() == 3) {
            QPointF aPoint;
            QPointF bPoint;
            QPointF cPoint;
            if (tryScreenPointForSubnode(element.subnodeIds[0], safeRect, frame, projectedPointMap, &aPoint)
                && tryScreenPointForSubnode(element.subnodeIds[1], safeRect, frame, projectedPointMap, &bPoint)
                && tryScreenPointForSubnode(element.subnodeIds[2], safeRect, frame, projectedPointMap, &cPoint)
                && pointInTriangle(screenPoint, aPoint, bPoint, cPoint)) {
                best.elementId = element.id;
                best.subnodeIds = QVector<int>(element.subnodeIds.begin(), element.subnodeIds.end());
                best.distance = 0.0;
                return best;
            }
        }

        if(shapedMember(*guiModel_,element)) {
            const bool solid=studioRendered_ || displayOptions_.showActualSections;
            for(const auto& edge:memberLines(*guiModel_,element,solid)) {
                const auto a=projectPoint(edge.a,safeRect,frame.scale,frame.center);
                const auto b=projectPoint(edge.b,safeRect,frame.scale,frame.center);
                const double radius=solid?edge.radius*frame.scale*zoomScale_:0.;
                const double distance=std::max(0.,pointToSegmentDistance(screenPoint,a,b)-radius);
                if(distance<best.distance) {
                    best.elementId=element.id;
                    best.segmentIndex=element.subnodeIds.size()==2?0:int(edge.segment)+1;
                    best.subnodeIds=QVector<int>(element.subnodeIds.begin(),element.subnodeIds.end());
                    best.distance=distance;
                }
            }
            continue;
        }

        int edgeIndex = 0;
        for (const auto& edge : elementEdgePairs(element)) {
            ++edgeIndex;
            QPointF aPoint;
            QPointF bPoint;
            if (!tryScreenPointForSubnode(edge.first, safeRect, frame, projectedPointMap, &aPoint)
                || !tryScreenPointForSubnode(edge.second, safeRect, frame, projectedPointMap, &bPoint)) {
                continue;
            }
            const double distance = pointToSegmentDistance(screenPoint, aPoint, bPoint);
            if (distance < best.distance) {
                best.elementId = element.id;
                best.segmentIndex =
                    gt::model::isMembraneElement(element) || element.subnodeIds.size() <= 2 ? 0 : edgeIndex;
                best.subnodeIds = QVector<int>(element.subnodeIds.begin(), element.subnodeIds.end());
                best.distance = distance;
            }
        }
    }
    if (!lineOnly) {
        for (const auto& superElement : guiModel_->superElements()) {
            if (!superElement.enabled || superElement.subnodeIds.size() < 2) {
                continue;
            }
            if (!shouldRenderSuperElementBySelection(superElement)) {
                continue;
            }
            for (const auto& edge : superElementEdgePairs(superElement)) {
                QPointF aPoint;
                QPointF bPoint;
                if (!tryScreenPointForSubnode(edge.first, safeRect, frame, projectedPointMap, &aPoint)
                    || !tryScreenPointForSubnode(edge.second, safeRect, frame, projectedPointMap, &bPoint)) {
                    continue;
                }
                const double distance = pointToSegmentDistance(screenPoint, aPoint, bPoint);
                if (distance < best.distance) {
                    best.elementId = 0;
                    best.superElementId = superElement.id;
                    best.subnodeIds = QVector<int>(superElement.subnodeIds.begin(), superElement.subnodeIds.end());
                    best.distance = distance;
                }
            }
        }
    }
    for (const auto& beamElement : guiModel_->beamElements()) {
        if (!beamElement.enabled) {
            continue;
        }
        if (!shouldRenderBeamElementBySelection(beamElement)) {
            continue;
        }
        QPointF aPoint;
        QPointF bPoint;
        if (!tryScreenPointForSubnode(beamElement.startSubnodeId, safeRect, frame, projectedPointMap, &aPoint)
            || !tryScreenPointForSubnode(beamElement.endSubnodeId, safeRect, frame, projectedPointMap, &bPoint)) {
            continue;
        }
        const double distance = pointToSegmentDistance(screenPoint, aPoint, bPoint);
        if (distance < best.distance) {
            best.elementId = 0;
            best.superElementId = 0;
            best.beamElementId = beamElement.id;
            best.subnodeIds = beamElementSubnodeIds(beamElement);
            best.distance = distance;
        }
    }
    return best;
}

int SceneViewportWidget::nearestConstraintAt(const QPointF& screenPoint,
                                             const std::unordered_map<int, QPointF>& projectedPointMap,
                                             double* distanceOut) const {
    int bestConstraintId = 0;
    double bestDistance = 1.0e100;
    if (guiModel_ == nullptr || !displayOptions_.showConstraints) {
        if (distanceOut != nullptr) {
            *distanceOut = bestDistance;
        }
        return 0;
    }

    const QRectF safeRect = currentSafeRect();
    const ProjectionFrame frame = computeProjectionFrame(safeRect);
    if (!frame.hasGeometry) {
        if (distanceOut != nullptr) {
            *distanceOut = bestDistance;
        }
        return 0;
    }

    const bool drivePick=pickMode_==PickMode::Constraint && property("driveSelectionActive").toBool();
    const double supportZoom=drivePick && displayStyle_.adaptiveNodeSize
        ? symbolZoomFactor(typicalNodeSpacing()*frame.scale*zoomScale_,displayStyle_.nodeSize) : 1.;
    auto considerPoint = [&](int constraintId, const QPointF& point) {
        const QPointF delta = point - screenPoint;
        const double distance = std::hypot(delta.x(), delta.y());
        if (distance < bestDistance) {
            bestDistance = distance;
            bestConstraintId = constraintId;
        }
    };
    auto considerSegment = [&](int constraintId, const QVector<QPointF>& anchors, int idxA, int idxB) {
        if (idxA < 0 || idxB < 0 || idxA >= anchors.size() || idxB >= anchors.size()) {
            return;
        }
        const double distance = pointToSegmentDistance(screenPoint, anchors[idxA], anchors[idxB]);
        if (distance < bestDistance) {
            bestDistance = distance;
            bestConstraintId = constraintId;
        }
    };

    for (const gt::model::Constraint& constraint : guiModel_->constraints()) {
        if (!shouldRenderConstraintBySelection(constraint.id)) {
            continue;
        }
        const QString typeKey = constraint.type.trimmed().toLower();
        QVector<QPointF> anchors;
        anchors.reserve(static_cast<qsizetype>(constraint.subnodeIds.size()));
        for (int subnodeId : constraint.subnodeIds) {
            QPointF point;
            if (!tryScreenPointForSubnode(subnodeId, safeRect, frame, projectedPointMap, &point)) {
                continue;
            }
            anchors.push_back(point);
            considerPoint(constraint.id, point);
            if (drivePick && typeKey==QStringLiteral("support")) {
                const auto down=supportScreenDirection(applyViewRotation(supportGroundDirection(constraint), {}));
                const auto bounds=supportPickBounds(point,down,supportGlyphFor(constraint),supportZoom);
                if (bounds.adjusted(-2,-2,2,2).contains(screenPoint)) {
                    const QPointF nearest(std::clamp(screenPoint.x(),bounds.left(),bounds.right()),
                                          std::clamp(screenPoint.y(),bounds.top(),bounds.bottom()));
                    considerPoint(constraint.id,nearest);
                }
            }
        }

        considerSegment(constraint.id, anchors, 0, 1);
        considerSegment(constraint.id, anchors, 2, 3);
        if (typeKey == QStringLiteral("revolute")) {
            considerSegment(constraint.id, anchors, 0, 2);
            considerSegment(constraint.id, anchors, 1, 3);
        } else if (typeKey == QStringLiteral("prismatic")) {
            considerSegment(constraint.id, anchors, 5, 6);
        }
    }

    if (distanceOut != nullptr) {
        *distanceOut = bestDistance;
    }
    return bestDistance <= 12.0 ? bestConstraintId : 0;
}

int SceneViewportWidget::nearestSubnodeAt(const QPointF& screenPoint,
                                          const std::vector<ProjectedSubnode>& points,
                                          double* distanceOut) const {
    int nearestId = 0;
    double nearestDistance = 1.0e100;
    for (const ProjectedSubnode& point : points) {
        if (selectionOnlyActive() && !selectionFilterHasSubnode(point.id)) {
            continue;
        }
        const QPointF delta = point.screenPoint - screenPoint;
        const double distance = std::hypot(delta.x(), delta.y());
        if (distance < nearestDistance) {
            nearestDistance = distance;
            nearestId = point.id;
        }
    }
    if (distanceOut != nullptr) {
        *distanceOut = nearestDistance;
    }
    return nearestDistance <= 12.0 ? nearestId : 0;
}

int SceneViewportWidget::ownerAt(const QPointF& screenPoint,
                                 const QRectF& safeRect,
                                 const ProjectionFrame& frame,
                                 const std::vector<ProjectedSubnode>& points) const {
    if (guiModel_ != nullptr && displayOptions_.showEntities && frame.hasGeometry) {
        const int hitOwnerId = entityOwnerAt(screenPoint, safeRect, frame);
        if (hitOwnerId > 0) {
            return hitOwnerId;
        }
    }
    if (presentationPicking(*this)) return 0;

    double nearestDistance = 1.0e100;
    const int nearestSubnodeId = nearestSubnodeAt(screenPoint, points, &nearestDistance);
    if (nearestSubnodeId > 0 && guiModel_ != nullptr) {
        const int ownerId = cachedOwnerIdForSubnode(nearestSubnodeId);
        if (ownerId > 0) {
            if (selectionOnlyActive()) {
                const auto* owner = guiModel_->findGeneralizedNode(ownerId);
                if (!owner || !shouldRenderOwnerBySelection(*owner)) return 0;
            }
            return ownerId;
        }
    }
    return 0;
}

int SceneViewportWidget::entityOwnerAt(const QPointF& screenPoint,
                                       const QRectF& safeRect,
                                       const ProjectionFrame& frame) const {
    if (guiModel_ == nullptr || !frame.hasGeometry) {
        return 0;
    }

    int hitOwnerId = 0;
    double bestDepth = 1.0e100;
    for (const auto& node : guiModel_->generalizedNodes()) {
        if (!shouldRenderOwnerBySelection(node)) {
            continue;
        }
        const RuntimeNodeTopology& topology = runtimeNodeTopology(node, guiModel_, studioRendered_ || displayOptions_.showSolidEdges);
        if (!topology.hasRenderableEntity()) {
            continue;
        }

        std::vector<QPointF> projectedMesh;
        std::vector<QVector3D> rotatedMesh;
        projectedMesh.reserve(topology.vertices.size());
        rotatedMesh.reserve(topology.vertices.size());
        for (const QVector3D& vertex : topology.vertices) {
            const QVector3D rotated = applyViewRotation(vertex, frame.center);
            rotatedMesh.push_back(rotated);
            projectedMesh.push_back(rotatedPointToScreen(rotated, safeRect, frame.scale));
        }

        if (topology.hasSurface()) {
            for (const auto& face : topology.faces) {
                if (face[0] < 0 || face[1] < 0 || face[2] < 0
                    || face[0] >= static_cast<int>(projectedMesh.size())
                    || face[1] >= static_cast<int>(projectedMesh.size())
                    || face[2] >= static_cast<int>(projectedMesh.size())) {
                    continue;
                }
                const QPointF& a = projectedMesh[static_cast<std::size_t>(face[0])];
                const QPointF& b = projectedMesh[static_cast<std::size_t>(face[1])];
                const QPointF& c = projectedMesh[static_cast<std::size_t>(face[2])];
                // Orthographic picking uses the same depth as the GL projection:
                // smaller rotated Y is nearer. Evaluate at the click, not the centroid.
                const auto cross = [](QPointF u, QPointF v) { return u.x()*v.y() - u.y()*v.x(); };
                const double area = cross(b - a, c - a);
                if (std::abs(area) < 1.e-12) continue;
                const double u = cross(screenPoint - a, c - a) / area;
                const double v = cross(b - a, screenPoint - a) / area;
                if (u < 0.0 || v < 0.0 || u + v > 1.0) continue;
                const double depth = (1.0 - u - v) * rotatedMesh[face[0]].y()
                                     + u * rotatedMesh[face[1]].y() + v * rotatedMesh[face[2]].y();
                if (depth < bestDepth) {
                    bestDepth = depth;
                    hitOwnerId = node.id;
                }
            }
        }

        if (topology.hasWireframe()) {
            for (const auto& edge : topology.edges) {
                if (edge[0] < 0 || edge[1] < 0
                    || edge[0] >= static_cast<int>(projectedMesh.size())
                    || edge[1] >= static_cast<int>(projectedMesh.size())) {
                    continue;
                }
                const QPointF& a = projectedMesh[static_cast<std::size_t>(edge[0])];
                const QPointF& b = projectedMesh[static_cast<std::size_t>(edge[1])];
                if (pointToSegmentDistance(screenPoint, a, b) > 6.0) {
                    continue;
                }
                const QPointF ab = b - a;
                const double length2 = QPointF::dotProduct(ab, ab);
                const double t = length2 > 1.e-12
                    ? std::clamp(QPointF::dotProduct(screenPoint - a, ab) / length2, 0.0, 1.0) : 0.0;
                const double depth = std::lerp(double(rotatedMesh[edge[0]].y()), double(rotatedMesh[edge[1]].y()), t);
                if (depth < bestDepth) {
                    bestDepth = depth;
                    hitOwnerId = node.id;
                }
            }
        }
    }
    return hitOwnerId;
}

double SceneViewportWidget::pointToSegmentDistance(const QPointF& point, const QPointF& a, const QPointF& b) const {
    const QPointF ab = b - a;
    const QPointF ap = point - a;
    const double abLengthSquared = ab.x() * ab.x() + ab.y() * ab.y();
    if (abLengthSquared <= 1.0e-12) {
        return std::hypot(ap.x(), ap.y());
    }
    const double t = std::clamp((ap.x() * ab.x() + ap.y() * ab.y()) / abLengthSquared, 0.0, 1.0);
    const QPointF closest = a + ab * t;
    const QPointF delta = point - closest;
    return std::hypot(delta.x(), delta.y());
}

bool SceneViewportWidget::pointInTriangle(const QPointF& point,
                                          const QPointF& a,
                                          const QPointF& b,
                                          const QPointF& c) const {
    const auto sign = [](const QPointF& p1, const QPointF& p2, const QPointF& p3) {
        return (p1.x() - p3.x()) * (p2.y() - p3.y()) - (p2.x() - p3.x()) * (p1.y() - p3.y());
    };

    const double d1 = sign(point, a, b);
    const double d2 = sign(point, b, c);
    const double d3 = sign(point, c, a);
    const bool hasNeg = (d1 < 0.0) || (d2 < 0.0) || (d3 < 0.0);
    const bool hasPos = (d1 > 0.0) || (d2 > 0.0) || (d3 > 0.0);
    return !(hasNeg && hasPos);
}

QColor SceneViewportWidget::baseColorForElement(const gt::model::Element& element) const {
    if (gt::model::isAxialSpring(element))
        return element.appearance.color.isValid()?element.appearance.color:QColor("#eab142");
    return elementVisualStyle(element, displayStyle_).color;
}

float SceneViewportWidget::lineWidthForElement(const gt::model::Element& element) const {
    return elementVisualStyle(element, displayStyle_).lineWidth;
}

QColor SceneViewportWidget::colorForElement(const gt::model::Element& element) const {
    if (isElementGhostedBySpotlight(element.id)) {
        return spotlightGhostColorFor(baseColorForElement(element));
    }
    if (spotlightAccentActive()) {
        return spotlightAccent_;
    }
    QColor nodalColor;
    if (tryNodalScalarColorForElement(element, 0.98f, &nodalColor)) {
        return nodalColor;
    }
    if (elementScalarStyle_.enabled) {
        const auto it = elementScalarStyle_.valuesByElementId.find(element.id);
        if (it != elementScalarStyle_.valuesByElementId.end()) {
            return elementScalarColor(it->second);
        }
    }
    if (nodalScalarStyle_.enabled && nodalScalarStyle_.grayUnvalued
        && !nodalScalarStyle_.valuesBySubnodeId.empty()) {
        QColor gray(160, 160, 160);
        gray.setAlpha(170);
        return gray;
    }
    if (elementScalarStyle_.enabled) {
        if (elementScalarStyle_.grayUnvalued && !elementScalarStyle_.valuesByElementId.empty()) {
            QColor gray(160, 160, 160);
            gray.setAlpha(170);
            return gray;
        }
    }
    if (!groupPreviewStyle_.elementColors.empty()) {
        const auto previewIt = groupPreviewStyle_.elementColors.find(element.id);
        if (previewIt != groupPreviewStyle_.elementColors.end()) {
            return previewIt->second;
        }
    }
    return baseColorForElement(element);
}

float SceneViewportWidget::lineWidthForBeamElement() const {
    return static_cast<float>(std::max(0.1, displayStyle_.beamWidth));
}

// 节点典型间距：显示点最近邻距离的中位数（哈希网格近似，最多抽样约 2000 点）。
// 随模型缓存重建重算；动画播放期沿用上次结果，避免逐帧开销。
float SceneViewportWidget::typicalNodeSpacing() const {
    ensureModelCache();
    if (nodeSpacingCacheValid_
        && (nodeSpacingCacheBuildId_ == modelCacheBuildId_ || animationPlaybackActive_)) {
        return nodeSpacingCache_;
    }
    nodeSpacingCacheValid_ = true;
    nodeSpacingCacheBuildId_ = modelCacheBuildId_;
    nodeSpacingCache_ = 0.0f;

    std::vector<QVector3D> points;
    points.reserve(modelCache_.activeSubnodes.size());
    for (const ProjectedSubnode& subnode : modelCache_.activeSubnodes) {
        points.push_back(subnode.modelPoint);
    }
    if (points.size() < 2) {
        points.clear();
        for (const auto& entry : modelCache_.representativePoints) {
            points.push_back(entry.second);
        }
    }
    if (points.size() < 2) {
        return 0.0f;
    }

    QVector3D minPoint = points.front();
    QVector3D maxPoint = points.front();
    for (const QVector3D& point : points) {
        minPoint = QVector3D(std::min(minPoint.x(), point.x()), std::min(minPoint.y(), point.y()),
                             std::min(minPoint.z(), point.z()));
        maxPoint = QVector3D(std::max(maxPoint.x(), point.x()), std::max(maxPoint.y(), point.y()),
                             std::max(maxPoint.z(), point.z()));
    }
    const QVector3D span = maxPoint - minPoint;
    const float extent = std::max({span.x(), span.y(), span.z()});
    if (!(extent > 0.0f)) {
        return 0.0f;
    }

    // 网格边长 extent/∛N：立体点阵每格约一点，平面/细长结构每格稍多，邻域扫描量仍很小。
    const float cbrtCount = std::cbrt(static_cast<float>(points.size()));
    const float cell = extent / cbrtCount;
    const long long dim = static_cast<long long>(cbrtCount) + 3;
    const auto cellIndex = [&](float value, float origin) {
        return static_cast<long long>((value - origin) / cell);
    };
    const auto cellKey = [dim](long long ix, long long iy, long long iz) {
        return (ix * dim + iy) * dim + iz;
    };
    std::unordered_map<long long, std::vector<int>> grid;
    grid.reserve(points.size());
    for (int i = 0; i < static_cast<int>(points.size()); ++i) {
        const QVector3D& p = points[static_cast<size_t>(i)];
        grid[cellKey(cellIndex(p.x(), minPoint.x()), cellIndex(p.y(), minPoint.y()),
                     cellIndex(p.z(), minPoint.z()))]
            .push_back(i);
    }

    // 重合点（同位子节点等）不计，否则中位数会塌到 0。
    const float coincidentSq = (extent * 1.0e-6f) * (extent * 1.0e-6f);
    const size_t sampleStride = std::max<size_t>(1, points.size() / 2000);
    std::vector<float> nearest;
    nearest.reserve(points.size() / sampleStride + 1);
    for (size_t i = 0; i < points.size(); i += sampleStride) {
        const QVector3D& p = points[i];
        const long long cx = cellIndex(p.x(), minPoint.x());
        const long long cy = cellIndex(p.y(), minPoint.y());
        const long long cz = cellIndex(p.z(), minPoint.z());
        float bestSq = std::numeric_limits<float>::max();
        for (long long dx = -1; dx <= 1; ++dx) {
            for (long long dy = -1; dy <= 1; ++dy) {
                for (long long dz = -1; dz <= 1; ++dz) {
                    const auto it = grid.find(cellKey(cx + dx, cy + dy, cz + dz));
                    if (it == grid.end()) {
                        continue;
                    }
                    for (int j : it->second) {
                        const float distSq = (points[static_cast<size_t>(j)] - p).lengthSquared();
                        if (distSq > coincidentSq && distSq < bestSq) {
                            bestSq = distSq;
                        }
                    }
                }
            }
        }
        if (bestSq < std::numeric_limits<float>::max()) {
            nearest.push_back(std::sqrt(bestSq));
        }
    }
    if (nearest.empty()) {
        return 0.0f;
    }
    const auto middle = nearest.begin() + static_cast<std::ptrdiff_t>(nearest.size() / 2);
    std::nth_element(nearest.begin(), middle, nearest.end());
    nodeSpacingCache_ = *middle;
    return nodeSpacingCache_;
}

// 节点芯点像素直径。自适应：典型间距在屏幕上的像素 × 比例，夹在 [下限, 设定值]——
// 缩小看全局时节点随之变小、不再糊成一片；放大到稀疏处时停在设定值，不会变成大球。
float SceneViewportWidget::nodeCorePixelSize(const ProjectionFrame& frame) const {
    const float configured = static_cast<float>(std::max(1.0, displayStyle_.nodeSize));
    if (!displayStyle_.adaptiveNodeSize) {
        return configured;
    }
    const float spacing = typicalNodeSpacing();
    if (!(spacing > 0.0f)) {
        return configured;
    }
    constexpr float kSpacingFraction = 0.3f;
    constexpr float kMinPixels = 3.0f;
    const float spacingPixels = spacing * frame.scale * zoomScale_;
    return std::clamp(spacingPixels * kSpacingFraction, std::min(kMinPixels, configured), configured);
}

// 选中/高亮光晕：芯点两倍且不小于 10px，节点缩小时选中仍醒目。
float SceneViewportWidget::nodeGlowPixelSize(float corePixels) {
    return std::max(corePixels * 2.0f, 10.0f);
}

QColor SceneViewportWidget::colorForBeamElement(const gt::model::BeamElement& beamElement) const {
    if (isBeamGhostedBySpotlight(beamElement.id)) {
        return spotlightGhostColorFor(displayStyle_.useDefaultBeamColor ? beamElementVisualColor()
                                                                        : displayStyle_.beamColor);
    }
    if (spotlightAccentActive()) {
        return spotlightAccent_;
    }
    QColor nodalColor;
    if (tryNodalScalarColorForBeamElement(beamElement, 0.98f, &nodalColor)) {
        return nodalColor;
    }
    if (elementScalarStyle_.enabled) {
        const auto it = elementScalarStyle_.valuesByElementId.find(-beamElement.id);
        if (it != elementScalarStyle_.valuesByElementId.end()) {
            return elementScalarColor(it->second);
        }
    }
    if (nodalScalarStyle_.enabled && nodalScalarStyle_.grayUnvalued
        && !nodalScalarStyle_.valuesBySubnodeId.empty()) {
        QColor gray(160, 160, 160);
        gray.setAlpha(170);
        return gray;
    }
    if (elementScalarStyle_.enabled) {
        if (elementScalarStyle_.grayUnvalued && !elementScalarStyle_.valuesByElementId.empty()) {
            QColor gray(160, 160, 160);
            gray.setAlpha(170);
            return gray;
        }
    }
    if (!groupPreviewStyle_.beamColors.empty()) {
        const auto previewIt = groupPreviewStyle_.beamColors.find(beamElement.id);
        if (previewIt != groupPreviewStyle_.beamColors.end()) {
            return previewIt->second;
        }
    }
    QColor color = displayStyle_.useDefaultBeamColor
                       ? beamElementVisualColor()
                       : displayStyle_.beamColor;
    if (isLightBackgroundStyle(displayStyle_)) {
        color = adaptColorForLightBackground(color, 0.42);
    }
    return color;
}

bool SceneViewportWidget::tryNodalScalarValueForSubnode(int subnodeId, double* valueOut) const {
    if (valueOut == nullptr
        || !nodalScalarStyle_.enabled
        || subnodeId <= 0) {
        return false;
    }
    const auto it = nodalScalarStyle_.valuesBySubnodeId.find(subnodeId);
    if (it == nodalScalarStyle_.valuesBySubnodeId.end() || !std::isfinite(it->second)) {
        return false;
    }
    *valueOut = nodalScalarStyle_.signedValues ? it->second : std::max(0.0, it->second);
    return true;
}

bool SceneViewportWidget::tryNodalScalarColorForSubnode(int subnodeId, float alpha, QColor* colorOut) const {
    double value = 0.0;
    if (colorOut == nullptr || !tryNodalScalarValueForSubnode(subnodeId, &value)) {
        return false;
    }
    QColor color = nodalScalarColor(value);
    color.setAlphaF(std::clamp(alpha, 0.0f, 1.0f));
    *colorOut = color;
    return true;
}

bool SceneViewportWidget::tryNodalScalarColorForElement(const gt::model::Element& element,
                                                        float alpha,
                                                        QColor* colorOut) const {
    if (colorOut == nullptr || !nodalScalarStyle_.enabled || element.subnodeIds.empty()) {
        return false;
    }
    double sum = 0.0;
    int count = 0;
    for (int subnodeId : element.subnodeIds) {
        double value = 0.0;
        if (!tryNodalScalarValueForSubnode(subnodeId, &value)) {
            continue;
        }
        sum += value;
        ++count;
    }
    if (count <= 0) {
        return false;
    }
    const double averageValue = sum / static_cast<double>(count);
    QColor color = nodalScalarColor(averageValue);
    color.setAlphaF(std::clamp(alpha, 0.0f, 1.0f));
    *colorOut = color;
    return true;
}

bool SceneViewportWidget::tryNodalScalarColorForBeamElement(const gt::model::BeamElement& beamElement,
                                                            float alpha,
                                                            QColor* colorOut) const {
    if (colorOut == nullptr || !nodalScalarStyle_.enabled) {
        return false;
    }
    double sum = 0.0;
    int count = 0;
    for (int subnodeId : beamElementSubnodeIds(beamElement)) {
        double value = 0.0;
        if (!tryNodalScalarValueForSubnode(subnodeId, &value)) {
            continue;
        }
        sum += value;
        ++count;
    }
    if (count <= 0) {
        return false;
    }
    const double averageValue = sum / static_cast<double>(count);
    QColor color = nodalScalarColor(averageValue);
    color.setAlphaF(std::clamp(alpha, 0.0f, 1.0f));
    *colorOut = color;
    return true;
}

bool SceneViewportWidget::tryNodalScalarColorForOwner(const gt::model::GeneralizedNode& node,
                                                      float alpha,
                                                      QColor* colorOut) const {
    if (colorOut == nullptr || !nodalScalarStyle_.enabled || node.subnodes.empty()) {
        return false;
    }

    double sum = 0.0;
    int count = 0;
    for (const auto& subnode : node.subnodes) {
        if (!subnode.active) {
            continue;
        }
        double value = 0.0;
        if (!tryNodalScalarValueForSubnode(subnode.id, &value)) {
            continue;
        }
        sum += value;
        ++count;
    }
    if (count <= 0) {
        for (const auto& subnode : node.subnodes) {
            double value = 0.0;
            if (!tryNodalScalarValueForSubnode(subnode.id, &value)) {
                continue;
            }
            sum += value;
            ++count;
        }
    }
    if (count <= 0) {
        return false;
    }
    const double averageValue = sum / static_cast<double>(count);
    QColor color = nodalScalarColor(averageValue);
    color.setAlphaF(std::clamp(alpha, 0.0f, 1.0f));
    *colorOut = color;
    return true;
}

bool SceneViewportWidget::tryNodalScalarColorForNodePoint(const gt::model::GeneralizedNode& node,
                                                          const QVector3D& point,
                                                          float alpha,
                                                          QColor* colorOut) const {
    if (colorOut == nullptr || !nodalScalarStyle_.enabled || node.subnodes.empty()) {
        return false;
    }

    double weightedSum = 0.0;
    double weightTotal = 0.0;
    auto accumulateSubnodes = [&](bool activeOnly) {
        weightedSum = 0.0;
        weightTotal = 0.0;
        for (const auto& subnode : node.subnodes) {
            if (activeOnly && !subnode.active) {
                continue;
            }
            double value = 0.0;
            if (!tryNodalScalarValueForSubnode(subnode.id, &value)) {
                continue;
            }
            const QVector3D delta = subnode.localCoord - point;
            const double dist2 = static_cast<double>(delta.lengthSquared());
            if (dist2 <= 1.0e-18) {
                weightedSum = value;
                weightTotal = 1.0;
                return;
            }
            const double weight = 1.0 / std::max(dist2, 1.0e-18);
            weightedSum += weight * value;
            weightTotal += weight;
        }
    };

    accumulateSubnodes(true);
    if (!(weightTotal > 0.0)) {
        accumulateSubnodes(false);
    }
    if (!(weightTotal > 0.0)) {
        return tryNodalScalarColorForOwner(node, alpha, colorOut);
    }
    const double weightedValue = weightedSum / weightTotal;
    QColor color = nodalScalarColor(weightedValue);
    color.setAlphaF(std::clamp(alpha, 0.0f, 1.0f));
    *colorOut = color;
    return true;
}

QColor SceneViewportWidget::previewColorForOwner(int ownerId) const {
    if (ownerId <= 0 || groupPreviewStyle_.ownerColors.empty()) {
        return QColor();
    }
    const auto it = groupPreviewStyle_.ownerColors.find(ownerId);
    return it == groupPreviewStyle_.ownerColors.end() ? QColor() : it->second;
}

QColor SceneViewportWidget::previewColorForSubnode(int subnodeId) const {
    if (subnodeId <= 0 || groupPreviewStyle_.subnodeColors.empty()) {
        return QColor();
    }
    const auto it = groupPreviewStyle_.subnodeColors.find(subnodeId);
    return it == groupPreviewStyle_.subnodeColors.end() ? QColor() : it->second;
}

QColor SceneViewportWidget::previewColorForBeamElement(int beamElementId) const {
    if (beamElementId <= 0 || groupPreviewStyle_.beamColors.empty()) {
        return QColor();
    }
    const auto it = groupPreviewStyle_.beamColors.find(beamElementId);
    return it == groupPreviewStyle_.beamColors.end() ? QColor() : it->second;
}

std::vector<std::pair<int, int>> elementEdgePairs(const gt::model::Element& element) {
    std::vector<std::pair<int, int>> edges;
    if (gt::model::isMembraneElement(element) && element.subnodeIds.size() == 3) {
        edges.push_back({element.subnodeIds[0], element.subnodeIds[1]});
        edges.push_back({element.subnodeIds[1], element.subnodeIds[2]});
        edges.push_back({element.subnodeIds[2], element.subnodeIds[0]});
        return edges;
    }

    for (std::size_t idx = 1; idx < element.subnodeIds.size(); ++idx) {
        edges.push_back({element.subnodeIds[idx - 1], element.subnodeIds[idx]});
    }
    return edges;
}

long long elementSegmentScalarKey(int elementId, std::size_t segmentIndex) {
    return (static_cast<long long>(elementId) << 32)
           ^ static_cast<long long>(static_cast<unsigned int>(segmentIndex));
}

std::vector<std::pair<int, int>> superElementEdgePairs(const gt::model::SuperElement& superElement) {
    std::vector<std::pair<int, int>> edges;
    if (!superElement.enabled || superElement.subnodeIds.size() < 2) {
        return edges;
    }
    edges.reserve(superElement.subnodeIds.size() - 1);
    for (std::size_t idx = 1; idx < superElement.subnodeIds.size(); ++idx) {
        const int a = superElement.subnodeIds[idx - 1];
        const int b = superElement.subnodeIds[idx];
        if (a > 0 && b > 0 && a != b) {
            edges.push_back({a, b});
        }
    }
    return edges;
}

QVector<int> beamElementSubnodeIds(const gt::model::BeamElement& beamElement) {
    QVector<int> ids;
    if (beamElement.startSubnodeId > 0) {
        ids.push_back(beamElement.startSubnodeId);
    }
    if (beamElement.endSubnodeId > 0 && beamElement.endSubnodeId != beamElement.startSubnodeId) {
        ids.push_back(beamElement.endSubnodeId);
    }
    return ids;
}

bool SceneViewportWidget::tryScreenPointForSubnode(
    int subnodeId,
    const QRectF& safeRect,
    const ProjectionFrame& frame,
    const std::unordered_map<int, QPointF>& projectedPointMap,
    QPointF* screenPointOut,
    QVector3D* modelPointOut,
    QVector3D* rotatedPointOut) const {
    if (screenPointOut == nullptr || guiModel_ == nullptr || !frame.hasGeometry || subnodeId <= 0) {
        return false;
    }

    ensureModelCache();
    const auto subnodeIt = modelCache_.subnodeCoords.find(subnodeId);
    if (subnodeIt == modelCache_.subnodeCoords.end()) {
        return false;
    }
    const QVector3D modelPoint = subnodeIt->second;

    if (modelPointOut != nullptr) {
        *modelPointOut = modelPoint;
    }

    QVector3D rotatedPoint;
    if (rotatedPointOut != nullptr) {
        rotatedPoint = applyViewRotation(modelPoint, frame.center);
        *rotatedPointOut = rotatedPoint;
    }

    const auto existing = projectedPointMap.find(subnodeId);
    if (existing != projectedPointMap.end()) {
        *screenPointOut = existing->second;
        return true;
    }

    *screenPointOut = projectPoint(modelPoint, safeRect, frame.scale, frame.center);
    return true;
}

QPointF SceneViewportWidget::screenPointForSubnode(
    int subnodeId,
    const QRectF& safeRect,
    const ProjectionFrame& frame,
    const std::unordered_map<int, QPointF>& projectedPointMap) const {
    QPointF screenPoint;
    if (!tryScreenPointForSubnode(subnodeId, safeRect, frame, projectedPointMap, &screenPoint)) {
        return {};
    }
    return screenPoint;
}

QRectF SceneViewportWidget::currentSafeRect() const {
    return safeRectForCanvas(QRectF(rect()));
}

QRectF SceneViewportWidget::safeRectForCanvas(const QRectF& canvasRect) const {
    return canvasRect.adjusted(24, 24, -24, -24);
}

QRectF SceneViewportWidget::selectionRect() const {
    const int left = std::min(pressPos_.x(), currentPos_.x());
    const int right = std::max(pressPos_.x(), currentPos_.x());
    const int top = std::min(pressPos_.y(), currentPos_.y());
    const int bottom = std::max(pressPos_.y(), currentPos_.y());
    return QRectF(QPointF(left, top), QPointF(right, bottom));
}

void SceneViewportWidget::updateSelectionFromRect(Qt::KeyboardModifiers modifiers) {
    const QRectF safeRect = currentSafeRect();
    const QRectF box = selectionRect().intersected(safeRect);
    if (box.width() <= 0.0 || box.height() <= 0.0) {
        return;
    }

    const ProjectionFrame frame = computeProjectionFrame(safeRect);
    const std::vector<ProjectedSubnode> points = projectedSubnodes(safeRect, frame);
    const bool useCrossing = isCrossingSelection(pressPos_, currentPos_);
    const QVector<int> ownerIds = collectOwnerHits(box, safeRect, frame, points, useCrossing);
    const BoxSelectionHits hitItems = collectSelectionHits(box, safeRect, frame, points, useCrossing);

    QVector<int> ownerSubnodeIds;
    QSet<int> ownerSubnodeIdSet;
    ownerSubnodeIdSet.reserve(ownerIds.size());
    for (int ownerId : ownerIds) {
        for (int subnodeId : interactiveSubnodeIdsForOwner(ownerId)) {
            if (subnodeId > 0 && !ownerSubnodeIdSet.contains(subnodeId)) {
                ownerSubnodeIdSet.insert(subnodeId);
                ownerSubnodeIds.push_back(subnodeId);
            }
        }
    }

    // Element/boundary pickers can own their member lists outside this viewport. Deliver
    // empty boxes too, so an unmodified box can clear those pending targets.
    if (ownerSubnodeIds.isEmpty() && hitItems.isEmpty()
        && !(pickMode_ == PickMode::Constraint && elementPickFilterActive_)
        && pickMode_ != PickMode::Element && pickMode_ != PickMode::Boundary) {
        if (!modifiers.testFlag(Qt::ShiftModifier) && !modifiers.testFlag(Qt::ControlModifier)) {
            clearSelectionInternal(true);
        }
        return;
    }

    if (!hitItems.elementSegments.isEmpty()) emit elementSegmentsBoxPicked(hitItems.elementSegments);
    emit boxSelectionRequested(ownerSubnodeIds,
                               hitItems.elementIds,
                               hitItems.loadIds,
                               hitItems.constraintIds,
                               hitItems.superElementIds,
                               hitItems.beamElementIds,
                               modifiers,
                               false);
}

QVector<int> SceneViewportWidget::collectOwnerHits(const QRectF& box,
                                                   const QRectF& safeRect,
                                                   const ProjectionFrame& frame,
                                                   const std::vector<ProjectedSubnode>& points,
                                                   bool useCrossing) const {
    QVector<int> ownerIds;
    if (guiModel_ == nullptr || !frame.hasGeometry || box.isEmpty()) {
        return ownerIds;
    }

    std::unordered_map<int, QPointF> pointMap;
    pointMap.reserve(points.size());
    for (const ProjectedSubnode& point : points) {
        pointMap[point.id] = point.screenPoint;
    }

    for (const auto& node : guiModel_->generalizedNodes()) {
        if (ownerHitsRect(node, box, safeRect, frame, pointMap, useCrossing)) {
            ownerIds.push_back(node.id);
        }
    }
    return ownerIds;
}

bool SceneViewportWidget::ownerHitsRect(const gt::model::GeneralizedNode& node,
                                        const QRectF& box,
                                        const QRectF& safeRect,
                                        const ProjectionFrame& frame,
                                        const std::unordered_map<int, QPointF>& pointMap,
                                        bool useCrossing) const {
    if (box.isEmpty()) {
        return false;
    }

    const bool presentation = presentationPicking(*this);
    if ((presentation || selectionOnlyActive()) && !shouldRenderOwnerBySelection(node)) return false;
    const RuntimeNodeTopology& topology = runtimeNodeTopology(node, guiModel_, studioRendered_ || displayOptions_.showSolidEdges);
    if (presentation && (!displayOptions_.showEntities || !topology.hasRenderableEntity())) return false;
    if (topology.hasRenderableEntity()) {
        std::vector<QPointF> projectedMesh;
        projectedMesh.reserve(topology.vertices.size());
        for (const QVector3D& vertex : topology.vertices) {
            const QVector3D rotated = applyViewRotation(vertex, frame.center);
            projectedMesh.push_back(rotatedPointToScreen(rotated, safeRect, frame.scale));
        }

        if (useCrossing) {
            for (const QPointF& p : projectedMesh) {
                if (box.contains(p)) {
                    return true;
                }
            }

            for (const auto& edge : topology.edges) {
                if (edge[0] < 0 || edge[1] < 0
                    || edge[0] >= static_cast<int>(projectedMesh.size())
                    || edge[1] >= static_cast<int>(projectedMesh.size())) {
                    continue;
                }
                const QPointF& a = projectedMesh[static_cast<std::size_t>(edge[0])];
                const QPointF& b = projectedMesh[static_cast<std::size_t>(edge[1])];
                if (segmentHitsRect(a, b, box)) {
                    return true;
                }
            }

            for (const auto& face : topology.faces) {
                if (face[0] < 0 || face[1] < 0 || face[2] < 0
                    || face[0] >= static_cast<int>(projectedMesh.size())
                    || face[1] >= static_cast<int>(projectedMesh.size())
                    || face[2] >= static_cast<int>(projectedMesh.size())) {
                    continue;
                }
                const QPointF& a = projectedMesh[static_cast<std::size_t>(face[0])];
                const QPointF& b = projectedMesh[static_cast<std::size_t>(face[1])];
                const QPointF& c = projectedMesh[static_cast<std::size_t>(face[2])];
                for (const QPointF& corner : {box.topLeft(), box.topRight(), box.bottomLeft(), box.bottomRight()}) {
                    if (pointInTriangle(corner, a, b, c)) {
                        return true;
                    }
                }
            }
        } else if (!projectedMesh.empty()) {
            const bool allVerticesInside = std::all_of(
                projectedMesh.begin(),
                projectedMesh.end(),
                [&box](const QPointF& p) { return box.contains(p); });
            if (allVerticesInside) {
                return true;
            }
            return false;
        }
    }

    if (presentation) return false;
    bool foundActiveSubnode = false;
    bool allActiveSubnodesInside = true;
    for (const auto& subnode : node.subnodes) {
        if (!subnode.active) {
            continue;
        }
        foundActiveSubnode = true;
        const auto it = pointMap.find(subnode.id);
        if (it == pointMap.end()) {
            allActiveSubnodesInside = false;
            continue;
        }
        if (useCrossing) {
            if (box.contains(it->second)) {
                return true;
            }
        } else if (!box.contains(it->second)) {
            allActiveSubnodesInside = false;
        }
    }

    if (!useCrossing && foundActiveSubnode && allActiveSubnodesInside) {
        return true;
    }

    if (topology.hasRenderableEntity() && !useCrossing) {
        return false;
    }

    return box.contains(projectPoint(representativePointForNode(node), safeRect, frame.scale, frame.center));
}

SceneViewportWidget::BoxSelectionHits SceneViewportWidget::collectSelectionHits(
    const QRectF& box,
    const QRectF& safeRect,
    const ProjectionFrame& frame,
    const std::vector<ProjectedSubnode>& points,
    bool useCrossing) const {
    BoxSelectionHits hits;
    if (guiModel_ == nullptr || !frame.hasGeometry || box.isEmpty()) {
        return hits;
    }

    std::unordered_map<int, QPointF> pointMap;
    pointMap.reserve(points.size());
    const bool presentation = presentationPicking(*this);
    const bool collectSubnodeHits = !presentation && !elementPickFilterActiveForElementPick();
    for (const ProjectedSubnode& point : points) {
        if (selectionOnlyActive() && !selectionFilterHasSubnode(point.id)) {
            continue;
        }
        pointMap[point.id] = point.screenPoint;
        if (collectSubnodeHits && box.contains(point.screenPoint)) {
            hits.subnodeIds.push_back(point.id);
        }
    }

    const bool scanElements = (presentation || displayOptions_.showEntities)
                              && (displayOptions_.showMembranes || !guiModel_->elements().empty());
    const bool pickDriveSpans = pickMode_ == PickMode::Element && property("driveSelectionActive").toBool();
    if (scanElements) {
    for (const auto& element : guiModel_->elements()) {
        if (!shouldRenderElementBySelection(element)) {
            continue;
        }
        if (element.subnodeIds.size() < 2) {
            continue;
        }
        const bool isMembrane = gt::model::isMembraneElement(element);
        if (isMembrane && (!displayOptions_.showMembranes || (presentation && displayStyle_.membraneOpacity == 0.0))) {
            continue;
        }
        bool hitElement = false;
        bool allPointsInside = !element.subnodeIds.empty();

        if (isMembrane && element.subnodeIds.size() == 3) {
            QPointF aPoint;
            QPointF bPoint;
            QPointF cPoint;
            if (tryScreenPointForSubnode(element.subnodeIds[0], safeRect, frame, pointMap, &aPoint)
                && tryScreenPointForSubnode(element.subnodeIds[1], safeRect, frame, pointMap, &bPoint)
                && tryScreenPointForSubnode(element.subnodeIds[2], safeRect, frame, pointMap, &cPoint)) {
                const double minX = std::min({aPoint.x(), bPoint.x(), cPoint.x()});
                const double maxX = std::max({aPoint.x(), bPoint.x(), cPoint.x()});
                const double minY = std::min({aPoint.y(), bPoint.y(), cPoint.y()});
                const double maxY = std::max({aPoint.y(), bPoint.y(), cPoint.y()});
                const QRectF triangleBounds(QPointF(minX, minY), QPointF(maxX, maxY));
                if (useCrossing) {
                    if (!box.intersects(triangleBounds)) {
                        continue;
                    }
                    if (box.contains(aPoint) || box.contains(bPoint) || box.contains(cPoint)) {
                        hitElement = true;
                    } else {
                        for (const QPointF& corner : {box.topLeft(), box.topRight(), box.bottomLeft(), box.bottomRight()}) {
                            if (pointInTriangle(corner, aPoint, bPoint, cPoint)) {
                                hitElement = true;
                                break;
                            }
                        }
                        if (!hitElement
                            && (segmentHitsRect(aPoint, bPoint, box)
                                || segmentHitsRect(bPoint, cPoint, box)
                                || segmentHitsRect(cPoint, aPoint, box))) {
                            hitElement = true;
                        }
                    }
                    if (hitElement) {
                        hits.elementIds.push_back(element.id);
                    }
                    continue;
                } else {
                    allPointsInside = box.contains(aPoint) && box.contains(bPoint) && box.contains(cPoint);
                    if (allPointsInside) {
                        hits.elementIds.push_back(element.id);
                    }
                    continue;
                }
            } else {
                continue;
            }
        }

        const bool collectSpans = pickDriveSpans && !isMembrane && element.subnodeIds.size() > 2;
        if(shapedMember(*guiModel_,element)) {
            const bool solid=studioRendered_ || displayOptions_.showActualSections;
            const auto shape=memberLines(*guiModel_,element,solid);
            // A pulley arc can have several rendered edges per physical span.
            QSet<int> inside, outside;
            allPointsInside=!shape.empty();
            for(const auto& edge:shape) {
                const auto a=projectPoint(edge.a,safeRect,frame.scale,frame.center);
                const auto b=projectPoint(edge.b,safeRect,frame.scale,frame.center);
                const double radius=solid?edge.radius*frame.scale*zoomScale_:0.;
                const auto inner=box.adjusted(radius,radius,-radius,-radius);
                const bool hit = useCrossing ? segmentHitsRect(a,b,box.adjusted(-radius,-radius,radius,radius))
                                             : !inner.isEmpty() && inner.contains(a) && inner.contains(b);
                if (collectSpans) (hit ? inside : outside).insert(int(edge.segment) + 1);
                hitElement |= hit;
                allPointsInside &= hit;
                if (!collectSpans && (useCrossing ? hitElement : !allPointsInside)) break;
            }
            if (!useCrossing) inside.subtract(outside);
            for (int span : inside) hits.elementSegments.append({element.id, span});
            if(useCrossing?hitElement:allPointsInside) hits.elementIds.push_back(element.id);
            continue;
        }

        int segmentIndex = 0;
        for (const auto& edge : elementEdgePairs(element)) {
            ++segmentIndex;
            QPointF aPoint;
            QPointF bPoint;
            if (!tryScreenPointForSubnode(edge.first, safeRect, frame, pointMap, &aPoint)
                || !tryScreenPointForSubnode(edge.second, safeRect, frame, pointMap, &bPoint)) {
                allPointsInside = false;
                continue;
            }
            const bool hit = useCrossing ? segmentHitsRect(aPoint, bPoint, box)
                                         : box.contains(aPoint) && box.contains(bPoint);
            if (collectSpans && hit) hits.elementSegments.append({element.id, segmentIndex});
            hitElement |= hit;
            allPointsInside &= hit;
            if (useCrossing && hit && !collectSpans) break;
        }
        if ((!useCrossing && allPointsInside) || (useCrossing && hitElement)) {
            hits.elementIds.push_back(element.id);
        }
    }
    }

    if (presentation || displayOptions_.showEntities) {
    for (const auto& superElement : guiModel_->superElements()) {
        if (!superElement.enabled || superElement.subnodeIds.size() < 2) {
            continue;
        }
        if (!shouldRenderSuperElementBySelection(superElement)) {
            continue;
        }
        bool hitSuperElement = false;
        bool allPointsInside = !superElement.subnodeIds.empty();
        for (const auto& edge : superElementEdgePairs(superElement)) {
            QPointF aPoint;
            QPointF bPoint;
            if (!tryScreenPointForSubnode(edge.first, safeRect, frame, pointMap, &aPoint)
                || !tryScreenPointForSubnode(edge.second, safeRect, frame, pointMap, &bPoint)) {
                allPointsInside = false;
                continue;
            }
            if (useCrossing && segmentHitsRect(aPoint, bPoint, box)) {
                hitSuperElement = true;
                break;
            }
            if (!box.contains(aPoint) || !box.contains(bPoint)) {
                allPointsInside = false;
            }
        }
        if ((!useCrossing && allPointsInside) || (useCrossing && hitSuperElement)) {
            hits.superElementIds.push_back(superElement.id);
        }
    }

    for (const auto& beamElement : guiModel_->beamElements()) {
        if (!beamElement.enabled) {
            continue;
        }
        if (!shouldRenderBeamElementBySelection(beamElement)) {
            continue;
        }
        QPointF aPoint;
        QPointF bPoint;
        if (!tryScreenPointForSubnode(beamElement.startSubnodeId, safeRect, frame, pointMap, &aPoint)
            || !tryScreenPointForSubnode(beamElement.endSubnodeId, safeRect, frame, pointMap, &bPoint)) {
            continue;
        }
        const bool hitBeam = useCrossing
                                 ? segmentHitsRect(aPoint, bPoint, box)
                                 : (box.contains(aPoint) && box.contains(bPoint));
        if (hitBeam) {
            hits.beamElementIds.push_back(beamElement.id);
        }
    }
    }

    if (presentation) return hits;
    if (displayOptions_.showLoads) {
        // Same arrow length the overlay draws.
        const double pointLoadArrowLength =
            36.0 * gt::ui::UiScale::instance().scale()
            * (displayStyle_.adaptiveNodeSize
                   ? symbolZoomFactor(typicalNodeSpacing() * frame.scale * zoomScale_, displayStyle_.nodeSize)
                   : 1.0);
        const int selfWeightGroupId = guiModel_->selfWeightGroupId();
        for (const auto& load : guiModel_->loads()) {
            if (!shouldRenderPointLoadBySelection(load.id)) {
                continue;
            }
            if (selfWeightGroupId > 0 && load.groupId == selfWeightGroupId) {
                if (!displayOptions_.showSelfWeightLoads) {
                    continue;
                }
            } else if (!displayOptions_.visibleLoadGroupIds.isEmpty()
                       && !displayOptions_.visibleLoadGroupIds.contains(load.groupId)) {
                continue;
            }
            QPointF target;
            if (!tryScreenPointForSubnode(load.targetSubnodeId, safeRect, frame, pointMap, &target)) {
                continue;
            }
            const QVector3D force = load.force;
            QPointF direction = projectDirectionVector(force, frame.scale);
            if (std::hypot(direction.x(), direction.y()) <= 1.0e-8) {
                direction = QPointF(0.0, -1.0);
            }
            const double length = std::hypot(direction.x(), direction.y());
            direction /= length;
            const QPointF tail = target - direction * pointLoadArrowLength;
            const bool hitLoad = useCrossing
                                     ? (segmentHitsRect(tail, target, box) || box.contains(target) || box.contains(tail))
                                     : (box.contains(tail) && box.contains(target));
            if (hitLoad) {
                hits.loadIds.push_back(load.id);
            }
        }
        constexpr int kLineLoadSelectionOffset = 100000000;
        for (const auto& load : guiModel_->lineLoads()) {
            if (!shouldRenderLineLoadBySelection(load.id)) {
                continue;
            }
            if (!displayOptions_.visibleLoadGroupIds.isEmpty()
                && !displayOptions_.visibleLoadGroupIds.contains(load.groupId)) {
                continue;
            }
            bool hitLoad = false;
            auto testSegment = [&](int aId, int bId) {
                QPointF a;
                QPointF b;
                if (!tryScreenPointForSubnode(aId, safeRect, frame, pointMap, &a)
                    || !tryScreenPointForSubnode(bId, safeRect, frame, pointMap, &b)) {
                    return;
                }
                if (useCrossing ? segmentHitsRect(a, b, box) : (box.contains(a) && box.contains(b))) {
                    hitLoad = true;
                }
            };
            if (load.targetKind == gt::model::LineLoadTargetKind::BeamElement) {
                const auto* beam = guiModel_->findBeamElement(load.targetElementId);
                if (beam != nullptr) {
                    testSegment(beam->startSubnodeId, beam->endSubnodeId);
                }
            } else {
                const auto* element = guiModel_->findElement(load.targetElementId);
                if (element != nullptr) {
                    for (std::size_t i = 0; i + 1 < element->subnodeIds.size() && !hitLoad; ++i) {
                        testSegment(element->subnodeIds[i], element->subnodeIds[i + 1]);
                    }
                }
            }
            if (hitLoad) {
                hits.loadIds.push_back(-(kLineLoadSelectionOffset + load.id));
            }
        }
        for (const auto& load : guiModel_->surfaceLoads()) {
            if (!shouldRenderSurfaceLoadBySelection(load.id)) {
                continue;
            }
            if (!displayOptions_.visibleLoadGroupIds.isEmpty()
                && !displayOptions_.visibleLoadGroupIds.contains(load.groupId)) {
                continue;
            }
            const std::vector<int>& hullIds =
                load.projectedHullSubnodeIds.empty() ? load.targetSubnodeIds : load.projectedHullSubnodeIds;
            if (hullIds.size() < 3) {
                continue;
            }
            QVector<QPointF> hull;
            hull.reserve(static_cast<qsizetype>(hullIds.size()));
            for (int subnodeId : hullIds) {
                QPointF point;
                if (tryScreenPointForSubnode(subnodeId, safeRect, frame, pointMap, &point)) {
                    hull.push_back(point);
                }
            }
            if (hull.size() < 3) {
                continue;
            }
            bool hitLoad = false;
            bool allInside = true;
            for (const QPointF& point : hull) {
                if (box.contains(point)) {
                    hitLoad = useCrossing;
                } else {
                    allInside = false;
                }
            }
            if (useCrossing && !hitLoad) {
                for (int i = 0; i < hull.size(); ++i) {
                    if (segmentHitsRect(hull[i], hull[(i + 1) % hull.size()], box)) {
                        hitLoad = true;
                        break;
                    }
                }
            }
            if ((!useCrossing && allInside) || (useCrossing && hitLoad)) {
                hits.loadIds.push_back(-load.id);
            }
        }
    }

    if (displayOptions_.showConstraints) {
        const bool drivePick=pickMode_==PickMode::Constraint && property("driveSelectionActive").toBool();
        const double supportZoom=drivePick && displayStyle_.adaptiveNodeSize
            ? symbolZoomFactor(typicalNodeSpacing()*frame.scale*zoomScale_,displayStyle_.nodeSize) : 1.;
        for (const auto& constraint : guiModel_->constraints()) {
            if (!shouldRenderConstraintBySelection(constraint.id)) {
                continue;
            }
            bool hitConstraint = false;
            bool allMarkersInside = !constraint.subnodeIds.empty();
            QVector<QPointF> anchors;
            for (int subnodeId : constraint.subnodeIds) {
                QPointF p;
                if (!tryScreenPointForSubnode(subnodeId, safeRect, frame, pointMap, &p)) {
                    allMarkersInside = false;
                    continue;
                }
                anchors.push_back(p);
                QRectF markerRect(p.x() - 8.0, p.y() + 4.0, 16.0, 11.0);
                if (drivePick && constraint.type.trimmed().compare("support",Qt::CaseInsensitive)==0) {
                    const auto down=supportScreenDirection(applyViewRotation(supportGroundDirection(constraint), {}));
                    markerRect=supportPickBounds(p,down,supportGlyphFor(constraint),supportZoom);
                }
                if (useCrossing && (box.intersects(markerRect) || box.contains(p))) {
                    hitConstraint = true;
                    break;
                }
                if (!box.contains(markerRect)) {
                    allMarkersInside = false;
                }
            }

            if (useCrossing && !hitConstraint) {
                const QString typeKey = constraint.type.trimmed().toLower();
                auto segmentHit = [&](int idxA, int idxB) {
                    if (idxA < 0 || idxB < 0 || idxA >= anchors.size() || idxB >= anchors.size()) {
                        return false;
                    }
                    return segmentHitsRect(anchors[idxA], anchors[idxB], box);
                };

                if (segmentHit(0, 1) || segmentHit(2, 3)) {
                    hitConstraint = true;
                } else if (typeKey == QStringLiteral("revolute") && (segmentHit(0, 2) || segmentHit(1, 3))) {
                    hitConstraint = true;
                } else if (typeKey == QStringLiteral("prismatic") && segmentHit(5, 6)) {
                    hitConstraint = true;
                }
            }

            if ((useCrossing && hitConstraint) || (!useCrossing && allMarkersInside)) {
                hits.constraintIds.push_back(constraint.id);
            }
        }
    }

    return hits;
}

bool SceneViewportWidget::segmentHitsRect(const QPointF& a, const QPointF& b, const QRectF& rect) const {
    if (rect.isEmpty()) {
        return false;
    }
    if (rect.contains(a) || rect.contains(b)) {
        return true;
    }

    const QLineF segment(a, b);
    const QPointF topLeft = rect.topLeft();
    const QPointF topRight = rect.topRight();
    const QPointF bottomLeft = rect.bottomLeft();
    const QPointF bottomRight = rect.bottomRight();
    QLineF edge;
    QPointF intersection;
    for (const QLineF& rectEdge : {QLineF(topLeft, topRight),
                                   QLineF(topRight, bottomRight),
                                   QLineF(bottomRight, bottomLeft),
                                   QLineF(bottomLeft, topLeft)}) {
        edge = rectEdge;
        if (segment.intersects(edge, &intersection) == QLineF::BoundedIntersection) {
            return true;
        }
    }
    return false;
}

void SceneViewportWidget::setSingleSelection(int subnodeId) {
    if (selectedSubnodeIds_.size() == 1 && selectedSubnodeIds_.first() == subnodeId) {
        return;
    }
    selectedSubnodeIds_ = {subnodeId};
}

void SceneViewportWidget::toggleSelection(int subnodeId) {
    const qsizetype index = selectedSubnodeIds_.indexOf(subnodeId);
    if (index >= 0) {
        selectedSubnodeIds_.removeAt(index);
        return;
    }
    selectedSubnodeIds_.push_back(subnodeId);
}

void SceneViewportWidget::addSelection(int subnodeId) {
    if (!selectedSubnodeIds_.contains(subnodeId)) {
        selectedSubnodeIds_.push_back(subnodeId);
    }
}

void SceneViewportWidget::setSingleOwnerSelection(int ownerId) {
    const QVector<int> ownerSubnodeIds = interactiveSubnodeIdsForOwner(ownerId);
    if (ownerSubnodeIds == selectedSubnodeIds_) {
        return;
    }
    selectedSubnodeIds_ = ownerSubnodeIds;
}

void SceneViewportWidget::toggleOwnerSelection(int ownerId) {
    const QVector<int> ownerSubnodeIds = interactiveSubnodeIdsForOwner(ownerId);
    if (ownerSubnodeIds.isEmpty()) {
        return;
    }
    const bool alreadySelected = isOwnerSelected(ownerId);
    if (alreadySelected) {
        for (int subnodeId : ownerSubnodeIds) {
            const qsizetype index = selectedSubnodeIds_.indexOf(subnodeId);
            if (index >= 0) {
                selectedSubnodeIds_.removeAt(index);
            }
        }
        return;
    }
    for (int subnodeId : ownerSubnodeIds) {
        if (!selectedSubnodeIds_.contains(subnodeId)) {
            selectedSubnodeIds_.push_back(subnodeId);
        }
    }
}

void SceneViewportWidget::addOwnerSelection(int ownerId) {
    const QVector<int> ownerSubnodeIds = interactiveSubnodeIdsForOwner(ownerId);
    for (int subnodeId : ownerSubnodeIds) {
        if (!selectedSubnodeIds_.contains(subnodeId)) {
            selectedSubnodeIds_.push_back(subnodeId);
        }
    }
}

void SceneViewportWidget::clearSelectionInternal(bool emitSignal) {
    if (selectedSubnodeIds_.isEmpty()) {
        return;
    }
    selectedSubnodeIds_.clear();
    if (emitSignal) {
        emit selectedSubnodeIdsChanged(selectedSubnodeIds_);
    }
    update();
}

void SceneViewportWidget::updateCursorForMode() {
    if (middleMousePressed_) {
        setCursor(Qt::ClosedHandCursor);
        return;
    }
    if (rightMousePressed_) {
        setCursor(makeRotateCursor());
        return;
    }

    if (pickMode_ != PickMode::None) {
        setCursor(Qt::CrossCursor);
        return;
    }
    if (geometryLayerInteractive() && interactionMode_ == InteractionMode::Selection
        && geometryLayer_->overlay().hasCursorPoint) {
        setCursor(Qt::CrossCursor);
        return;
    }

    switch (interactionMode_) {
    case InteractionMode::Selection:
        setCursor(Qt::ArrowCursor);
        break;
    case InteractionMode::Pan:
        setCursor(mousePressed_ ? Qt::ClosedHandCursor : Qt::OpenHandCursor);
        break;
    case InteractionMode::Rotate:
        setCursor(makeRotateCursor());
        break;
    case InteractionMode::ZoomBox:
        setCursor(Qt::CrossCursor);
        break;
    }
}

namespace {

// 交互缩放的范围限制只阻止“继续越界”：放置结束换算基准后 zoom 可能落在 [0.15, 50] 之外，
// 硬夹紧会让下一次滚轮把视图猛地拉回（缩小反而变大），这里保留当前值作为边界。
float clampInteractiveZoom(float currentZoom, float targetZoom) {
    return std::clamp(targetZoom, std::min(0.15f, currentZoom), std::max(50.0f, currentZoom));
}

} // namespace

void SceneViewportWidget::applyZoomFactor(float factor) {
    zoomScale_ = clampInteractiveZoom(zoomScale_, zoomScale_ * factor);
    update();
}

void SceneViewportWidget::applyZoomFactorAt(float factor, const QPointF& screenPoint) {
    QVector3D anchorModelPoint;
    bool hasAnchor = tryBuildOrbitAnchor(screenPoint, &anchorModelPoint);
    if (!hasAnchor && pickMode_ == PickMode::Placement) {
        // 放置时光标下没有实体，以工作平面上的光标点为缩放中心（空模型也能按光标缩放）。
        PlacementHoverState state;
        if (computePlacementPoint(screenPoint, false, &state)) {
            anchorModelPoint = state.point;
            hasAnchor = true;
        }
    }
    QPointF anchorScreenPoint = screenPoint;
    if (hasAnchor) {
        const QRectF safeRect = currentSafeRect();
        const ProjectionFrame frame = computeProjectionFrame(safeRect);
        if (frame.hasGeometry && !safeRect.isEmpty()) {
            anchorScreenPoint = projectPoint(anchorModelPoint, safeRect, frame.scale, frame.center);
        }
    }
    const float oldZoomScale = zoomScale_;
    zoomScale_ = clampInteractiveZoom(zoomScale_, zoomScale_ * factor);
    if (hasAnchor && std::abs(zoomScale_ - oldZoomScale) > 1.0e-6f) {
        updatePanForOrbitAnchor(anchorScreenPoint, anchorModelPoint);
    }
    update();
}

void SceneViewportWidget::zoomToSelectionRect() {
    const QRectF safeRect = currentSafeRect();
    const QRectF box = selectionRect().intersected(safeRect);
    if (box.width() < 8.0 || box.height() < 8.0) {
        return;
    }

    const QPointF safeCenter = safeRect.center();
    const QPointF boxCenter = box.center();
    const double scaleX = safeRect.width() / box.width();
    const double scaleY = safeRect.height() / box.height();
    const double requestedFactor = std::clamp(std::min(scaleX, scaleY), 1.0, 20.0);

    const float oldZoomScale = zoomScale_;
    const float newZoomScale = clampInteractiveZoom(zoomScale_, static_cast<float>(zoomScale_ * requestedFactor));
    if (oldZoomScale <= 1.0e-6f) {
        zoomScale_ = newZoomScale;
        return;
    }

    const double actualFactor = static_cast<double>(newZoomScale) / static_cast<double>(oldZoomScale);
    const QPointF centerDelta = safeCenter - boxCenter;
    panOffset_ = QPointF((panOffset_.x() + centerDelta.x()) * actualFactor,
                         (panOffset_.y() + centerDelta.y()) * actualFactor);
    zoomScale_ = newZoomScale;
}

bool SceneViewportWidget::isOwnerHighlighted(int ownerId) const {
    return ownerId > 0
           && (highlightedOwnerIds_.contains(ownerId) || flashingOwnerIds_.contains(ownerId));
}

bool SceneViewportWidget::tryBuildOrbitAnchor(const QPointF& screenPoint, QVector3D* modelPointOut) const {
    if (galleryGridActive()) {
        return false;
    }
    if (modelPointOut == nullptr) {
        return false;
    }

    const QRectF safeRect = currentSafeRect();
    const ProjectionFrame frame = computeProjectionFrame(safeRect);
    if (!frame.hasGeometry || safeRect.isEmpty()) {
        return false;
    }
    if (geometryLayerActive() && geometryLayer_->orbitAnchorAt(screenPoint, modelPointOut)) {
        return true;
    }

    const std::vector<ProjectedSubnode> points = projectedSubnodes(safeRect, frame);
    std::unordered_map<int, QPointF> pointMap;
    pointMap.reserve(points.size());
    for (const ProjectedSubnode& point : points) {
        pointMap[point.id] = point.screenPoint;
    }

    if (tryOrbitAnchorFromNode(screenPoint, safeRect, frame, modelPointOut)) {
        return true;
    }
    if (tryOrbitAnchorFromLineElement(screenPoint, safeRect, frame, pointMap, modelPointOut)) {
        return true;
    }
    if (tryOrbitAnchorFromMembrane(screenPoint, safeRect, frame, pointMap, modelPointOut)) {
        return true;
    }

    const double scaleValue = static_cast<double>(frame.scale) * static_cast<double>(zoomScale_);
    if (!(scaleValue > 1.0e-8)) {
        return false;
    }

    const QPointF screenDelta = screenPoint - safeRect.center() - panOffset_;
    const QVector3D rotatedAnchor(static_cast<float>(screenDelta.x() / scaleValue),
                                  0.0f,
                                  static_cast<float>(-screenDelta.y() / scaleValue));
    *modelPointOut = applyInverseViewRotation(rotatedAnchor, frame.center);
    return true;
}

bool SceneViewportWidget::tryOrbitAnchorFromNode(const QPointF& screenPoint,
                                                 const QRectF& safeRect,
                                                 const ProjectionFrame& frame,
                                                 QVector3D* modelPointOut) const {
    if (modelPointOut == nullptr || guiModel_ == nullptr || !frame.hasGeometry) {
        return false;
    }
    ensureModelCache();
    int bestOwnerId = 0;
    double bestDistance = 1.0e100;
    double bestDepth = 1.0e100;
    constexpr double kNodePickRadius = 18.0;

    if (displayOptions_.showEntities) {
        const int hitOwnerId = entityOwnerAt(screenPoint, safeRect, frame);
        if (hitOwnerId > 0) {
            const gt::model::GeneralizedNode* node = guiModel_->findGeneralizedNode(hitOwnerId);
            if (node != nullptr) {
                *modelPointOut = representativePointForNode(*node);
                return true;
            }
        }
    }

    for (const gt::model::GeneralizedNode& node : guiModel_->generalizedNodes()) {
        if (!shouldRenderOwnerBySelection(node)) {
            continue;
        }
        const QVector3D representative = representativePointForNode(node);
        const QPointF projected = projectPoint(representative, safeRect, frame.scale, frame.center);
        const QPointF delta = projected - screenPoint;
        const double distance = std::hypot(delta.x(), delta.y());
        if (distance > kNodePickRadius) {
            continue;
        }
        const double depth = normalizedDepth(applyViewRotation(representative, frame.center), frame.extent);
        if (distance < bestDistance - 1.0e-6
            || (std::abs(distance - bestDistance) <= 1.0e-6 && depth < bestDepth)) {
            bestDistance = distance;
            bestDepth = depth;
            bestOwnerId = node.id;
        }
    }

    if (bestOwnerId <= 0) {
        return false;
    }
    const gt::model::GeneralizedNode* node = guiModel_->findGeneralizedNode(bestOwnerId);
    if (node == nullptr) {
        return false;
    }
    *modelPointOut = representativePointForNode(*node);
    return true;
}

bool SceneViewportWidget::tryOrbitAnchorFromLineElement(
    const QPointF& screenPoint,
    const QRectF& safeRect,
    const ProjectionFrame& frame,
    const std::unordered_map<int, QPointF>& projectedPointMap,
    QVector3D* modelPointOut) const {
    if (modelPointOut == nullptr || guiModel_ == nullptr || !frame.hasGeometry) {
        return false;
    }
    ensureModelCache();
    QVector3D bestPoint(0.0f, 0.0f, 0.0f);
    double bestDistance = 1.0e100;
    double bestDepth = 1.0e100;
    constexpr double kLinePickRadius = 10.0;

    auto subnodeCoord = [this](int subnodeId, QVector3D* coordOut) {
        if (coordOut == nullptr) {
            return false;
        }
        const auto it = modelCache_.subnodeCoords.find(subnodeId);
        if (it == modelCache_.subnodeCoords.end()) {
            return false;
        }
        *coordOut = it->second;
        return true;
    };
    auto considerSegment = [&](int startSubnodeId, int endSubnodeId) {
        QPointF aPoint;
        QPointF bPoint;
        QVector3D aCoord;
        QVector3D bCoord;
        if (!tryScreenPointForSubnode(startSubnodeId, safeRect, frame, projectedPointMap, &aPoint)
            || !tryScreenPointForSubnode(endSubnodeId, safeRect, frame, projectedPointMap, &bPoint)
            || !subnodeCoord(startSubnodeId, &aCoord)
            || !subnodeCoord(endSubnodeId, &bCoord)) {
            return;
        }
        const double distance = pointToSegmentDistance(screenPoint, aPoint, bPoint);
        if (distance > kLinePickRadius) {
            return;
        }
        const QPointF ab = bPoint - aPoint;
        const QPointF ap = screenPoint - aPoint;
        const double abLengthSquared = ab.x() * ab.x() + ab.y() * ab.y();
        const double t = abLengthSquared > 1.0e-12
                             ? std::clamp((ap.x() * ab.x() + ap.y() * ab.y()) / abLengthSquared, 0.0, 1.0)
                             : 0.0;
        const QVector3D anchorPoint = aCoord + static_cast<float>(t) * (bCoord - aCoord);
        const double depth = normalizedDepth(applyViewRotation(anchorPoint, frame.center), frame.extent);
        if (distance < bestDistance - 1.0e-6
            || (std::abs(distance - bestDistance) <= 1.0e-6 && depth < bestDepth)) {
            bestDistance = distance;
            bestDepth = depth;
            bestPoint = anchorPoint;
        }
    };

    for (const gt::model::Element& element : guiModel_->elements()) {
        if (!shouldRenderElementBySelection(element)
            || gt::model::isMembraneElement(element)
            || element.subnodeIds.size() < 2
            || (element.analysisType != 0 && element.analysisType != 1)) {
            continue;
        }
        for (const auto& edge : elementEdgePairs(element)) {
            considerSegment(edge.first, edge.second);
        }
    }

    for (const gt::model::SuperElement& superElement : guiModel_->superElements()) {
        if (!superElement.enabled || !shouldRenderSuperElementBySelection(superElement)) {
            continue;
        }
        for (const auto& edge : superElementEdgePairs(superElement)) {
            considerSegment(edge.first, edge.second);
        }
    }

    for (const gt::model::BeamElement& beamElement : guiModel_->beamElements()) {
        if (!beamElement.enabled || !shouldRenderBeamElementBySelection(beamElement)) {
            continue;
        }
        considerSegment(beamElement.startSubnodeId, beamElement.endSubnodeId);
    }

    if (!(bestDistance <= kLinePickRadius)) {
        return false;
    }
    *modelPointOut = bestPoint;
    return true;
}

bool SceneViewportWidget::tryOrbitAnchorFromMembrane(
    const QPointF& screenPoint,
    const QRectF& safeRect,
    const ProjectionFrame& frame,
    const std::unordered_map<int, QPointF>& projectedPointMap,
    QVector3D* modelPointOut) const {
    if (modelPointOut == nullptr || guiModel_ == nullptr || !frame.hasGeometry || !displayOptions_.showMembranes) {
        return false;
    }
    ensureModelCache();
    QVector3D bestCenter(0.0f, 0.0f, 0.0f);
    double bestDepth = 1.0e100;
    bool found = false;

    for (const gt::model::Element& element : guiModel_->elements()) {
        if (!shouldRenderElementBySelection(element)
            || !gt::model::isMembraneElement(element)
            || element.subnodeIds.size() != 3) {
            continue;
        }
        QPointF aPoint;
        QPointF bPoint;
        QPointF cPoint;
        QVector3D aCoord;
        QVector3D bCoord;
        QVector3D cCoord;
        if (!tryScreenPointForSubnode(element.subnodeIds[0], safeRect, frame, projectedPointMap, &aPoint, &aCoord)
            || !tryScreenPointForSubnode(element.subnodeIds[1], safeRect, frame, projectedPointMap, &bPoint, &bCoord)
            || !tryScreenPointForSubnode(element.subnodeIds[2], safeRect, frame, projectedPointMap, &cPoint, &cCoord)
            || !pointInTriangle(screenPoint, aPoint, bPoint, cPoint)) {
            continue;
        }
        const QVector3D center = (aCoord + bCoord + cCoord) / 3.0f;
        const double depth = normalizedDepth(applyViewRotation(center, frame.center), frame.extent);
        if (!found || depth < bestDepth) {
            found = true;
            bestDepth = depth;
            bestCenter = center;
        }
    }

    if (!found) {
        return false;
    }
    *modelPointOut = bestCenter;
    return true;
}

void SceneViewportWidget::updatePanForOrbitAnchor(const QPointF& screenPoint, const QVector3D& modelPoint) {
    const QRectF safeRect = currentSafeRect();
    const ProjectionFrame frame = computeProjectionFrame(safeRect);
    if (!frame.hasGeometry || safeRect.isEmpty()) {
        return;
    }

    const QVector3D rotatedAnchor = applyViewRotation(modelPoint, frame.center);
    const QPointF projectedWithoutPan(
        safeRect.center().x() + static_cast<double>(rotatedAnchor.x() * frame.scale * zoomScale_),
        safeRect.center().y() - static_cast<double>(rotatedAnchor.z() * frame.scale * zoomScale_));
    panOffset_ = screenPoint - projectedWithoutPan;
}

int SceneViewportWidget::placementPlaneAxis() const {
    switch (placementSettings_.workPlane) {
    case PlacementWorkPlane::XY:
        return 2;
    case PlacementWorkPlane::XZ:
        return 1;
    case PlacementWorkPlane::YZ:
        return 0;
    case PlacementWorkPlane::Auto:
        break;
    }
    // 视线（相机→场景）在旋转坐标系中沿 +y。结构多在水平面上搭建，只要不是接近平视
    // （俯仰 < 约 15°）就用 XY 平面；平视时取更正对视线的 XZ 或 YZ 平面。
    const QVector3D viewDirection =
        applyInverseViewRotation(QVector3D(0.0f, 1.0f, 0.0f), QVector3D(0.0f, 0.0f, 0.0f));
    if (std::abs(viewDirection.z()) >= 0.26f) {
        return 2;
    }
    return std::abs(viewDirection.y()) >= std::abs(viewDirection.x()) ? 1 : 0;
}

bool SceneViewportWidget::computePlacementPoint(const QPointF& screenPoint,
                                                bool allowSnap,
                                                PlacementHoverState* stateOut) const {
    if (stateOut == nullptr) {
        return false;
    }
    const QRectF safeRect = currentSafeRect();
    const ProjectionFrame frame = computeProjectionFrame(safeRect);
    const double pixelsPerUnit = static_cast<double>(frame.scale) * static_cast<double>(zoomScale_);
    if (!frame.hasGeometry || safeRect.isEmpty() || !(pixelsPerUnit > 1.0e-12)) {
        return false;
    }

    PlacementHoverState state;
    state.screenPoint = screenPoint;
    state.planeAxis = placementPlaneAxis();

    // —— 自动捕捉：屏幕距离最近者；重合（差 1.5 px 内）时按类型优先级，再取离相机近者 ——
    const gt::modelling::SnapFilter& filter = placementSettings_.snapFilter;
    if (allowSnap && filter.anyEnabled() && guiModel_ != nullptr) {
        if (!placementSettings_.useCustomSnapCandidates) {
            ensurePlacementSnapCandidates();
        }
        const std::vector<gt::modelling::SnapCandidate>& candidates =
            placementSettings_.useCustomSnapCandidates ? placementSettings_.customSnapCandidates
                                                       : placementSnapCandidates_;
        const double radius = std::max(4.0, placementSettings_.snapRadiusPixels);
        // 面心在面的中间：被刚体挡住的面心（如长方体背面的）不参与捕捉，免得光标在正面上却吸到背面中心。
        const QVector3D viewDirection =
            applyInverseViewRotation(QVector3D(0.0f, 1.0f, 0.0f), QVector3D(0.0f, 0.0f, 0.0f));
        const float hiddenTolerance = 1.0e-4f * std::max(frame.extent, 1.0f);
        const auto hiddenBySolid = [&](const QVector3D& point) {
            for (const gt::model::GeneralizedNode& node : guiModel_->generalizedNodes()) {
                QVector3D hit;
                if (!node.meshFaces.empty() && intersectOwnerMesh(node.id, point, viewDirection, &hit)
                    && QVector3D::dotProduct(hit - point, viewDirection) < -hiddenTolerance) {
                    return true;
                }
            }
            return false;
        };
        const gt::modelling::SnapCandidate* best = nullptr;
        double bestDistance = 0.0;
        float bestDepth = 0.0f;
        QPointF bestScreen;
        for (const gt::modelling::SnapCandidate& candidate : candidates) {
            if (!filter.accepts(candidate.kind)) {
                continue;
            }
            const QVector3D rotated = applyViewRotation(candidate.point, frame.center);
            const QPointF screen = rotatedPointToScreen(rotated, safeRect, frame.scale);
            const double distance = std::hypot(screen.x() - screenPoint.x(), screen.y() - screenPoint.y());
            if (distance > radius) {
                continue;
            }
            if (candidate.kind == gt::modelling::SnapKind::FaceCenter && hiddenBySolid(candidate.point)) {
                continue;
            }
            bool better = best == nullptr || distance < bestDistance - 1.5;
            if (!better && std::abs(distance - bestDistance) <= 1.5) {
                better = static_cast<int>(candidate.kind) < static_cast<int>(best->kind)
                         || (candidate.kind == best->kind && rotated.y() < bestDepth);
            }
            if (better) {
                best = &candidate;
                bestDistance = distance;
                bestDepth = rotated.y();
                bestScreen = screen;
            }
        }
        if (best != nullptr) {
            state.valid = true;
            state.point = best->point;
            state.snapKind = best->kind;
            state.screenPoint = bestScreen;
            *stateOut = state;
            return true;
        }
    }

    // —— 工作平面：屏幕点对应一条平行于视线的射线（正交投影），与坐标平面求交 ——
    const QVector3D rotatedOnScreenPlane(
        static_cast<float>((screenPoint.x() - safeRect.center().x() - panOffset_.x()) / pixelsPerUnit),
        0.0f,
        static_cast<float>(-(screenPoint.y() - safeRect.center().y() - panOffset_.y()) / pixelsPerUnit));
    const QVector3D origin = applyInverseViewRotation(rotatedOnScreenPlane, frame.center);
    const QVector3D direction =
        applyInverseViewRotation(QVector3D(0.0f, 1.0f, 0.0f), QVector3D(0.0f, 0.0f, 0.0f));
    // —— 刚体表面：视线与指定广义节点网格的最近交点 ——
    if (placementSettings_.surfaceOwnerId > 0 && filter.surfacePoint) {
        QVector3D hit;
        if (intersectOwnerMesh(placementSettings_.surfaceOwnerId, origin, direction, &hit)) {
            state.valid = true;
            state.point = hit;
            state.snapKind = gt::modelling::SnapKind::SurfacePoint;
            *stateOut = state;
            return true;
        }
    }
    if (placementSettings_.requireSnap) {
        return false;
    }
    const int axis = state.planeAxis;
    const double directionComponent = static_cast<double>(direction[axis]);
    if (std::abs(directionComponent) < 1.0e-4) {
        return false; // 视线与工作平面平行
    }
    const double planeValue = placementSettings_.planeOffsets[static_cast<std::size_t>(axis)];
    const double t = (planeValue - static_cast<double>(origin[axis])) / directionComponent;
    // 平面内坐标按约 1 像素对应的 10 的整数次幂取整，避免鼠标坐标带一串无意义小数。
    const double step = std::pow(10.0, std::floor(std::log10(1.0 / pixelsPerUnit)));
    QVector3D point;
    for (int component = 0; component < 3; ++component) {
        double value = static_cast<double>(origin[component]) + t * static_cast<double>(direction[component]);
        if (component == axis) {
            value = planeValue;
        } else if (step > 0.0 && std::isfinite(step)) {
            value = std::round(value / step) * step;
        }
        if (!std::isfinite(value)) {
            return false;
        }
        point[component] = static_cast<float>(value);
    }
    state.valid = true;
    state.point = point;
    state.snapKind = gt::modelling::SnapKind::None;
    *stateOut = state;
    return true;
}

bool SceneViewportWidget::intersectOwnerMesh(int ownerId,
                                             const QVector3D& origin,
                                             const QVector3D& direction,
                                             QVector3D* hitOut) const {
    if (guiModel_ == nullptr || hitOut == nullptr) {
        return false;
    }
    const gt::model::GeneralizedNode* node = guiModel_->findGeneralizedNode(ownerId);
    if (node == nullptr || node->meshVertices.size() < 3 || node->meshFaces.empty()) {
        return false;
    }
    // Moller-Trumbore；视线沿 +direction 由近及远，取 t 最小的交点。
    const gt::math::Vector3 o(origin.x(), origin.y(), origin.z());
    const gt::math::Vector3 d(direction.x(), direction.y(), direction.z());
    const auto vertex = [node](int index) {
        const QVector3D& v = node->meshVertices[static_cast<std::size_t>(index)];
        return gt::math::Vector3(v.x(), v.y(), v.z());
    };
    const int vertexCount = static_cast<int>(node->meshVertices.size());
    bool found = false;
    double bestT = 0.0;
    for (const auto& face : node->meshFaces) {
        if (face[0] < 0 || face[1] < 0 || face[2] < 0
            || face[0] >= vertexCount || face[1] >= vertexCount || face[2] >= vertexCount) {
            continue;
        }
        const gt::math::Vector3 a = vertex(face[0]);
        const gt::math::Vector3 e1 = vertex(face[1]) - a;
        const gt::math::Vector3 e2 = vertex(face[2]) - a;
        const gt::math::Vector3 p = d.cross(e2);
        const double det = e1.dot(p);
        if (std::abs(det) < 1.0e-14) {
            continue;
        }
        const double inv = 1.0 / det;
        const gt::math::Vector3 s = o - a;
        const double u = s.dot(p) * inv;
        if (u < -1.0e-9 || u > 1.0 + 1.0e-9) {
            continue;
        }
        const gt::math::Vector3 q = s.cross(e1);
        const double v = d.dot(q) * inv;
        if (v < -1.0e-9 || u + v > 1.0 + 1.0e-9) {
            continue;
        }
        const double t = e2.dot(q) * inv;
        if (!found || t < bestT) {
            found = true;
            bestT = t;
        }
    }
    if (!found) {
        return false;
    }
    const gt::math::Vector3 hit = o + bestT * d;
    *hitOut = QVector3D(static_cast<float>(hit.x()), static_cast<float>(hit.y()), static_cast<float>(hit.z()));
    return true;
}

void SceneViewportWidget::updatePlacementHover(const QPointF& screenPoint,
                                               Qt::KeyboardModifiers modifiers,
                                               bool notify) {
    if (pickMode_ != PickMode::Placement) {
        return;
    }
    PlacementHoverState state;
    const bool allowSnap = !modifiers.testFlag(Qt::ControlModifier);
    if (!computePlacementPoint(screenPoint, allowSnap, &state)) {
        state = PlacementHoverState{};
    }
    placementHover_ = state;
    update();
    if (notify && state.valid) {
        emit placementHovered(state.point, static_cast<int>(state.snapKind), state.planeAxis);
    }
}

void SceneViewportWidget::ensurePlacementSnapCandidates() const {
    ensureModelCache();
    if (placementSnapCacheValid_
        && placementSnapCacheModel_ == guiModel_
        && placementSnapCacheBuildId_ == modelCacheBuildId_) {
        return;
    }
    placementSnapCandidates_.clear();
    if (guiModel_ != nullptr) {
        placementSnapCandidates_ = gt::modelling::collectModelSnapCandidates(*guiModel_);
    }
    placementSnapCacheModel_ = guiModel_;
    placementSnapCacheBuildId_ = modelCacheBuildId_;
    placementSnapCacheValid_ = true;
}

void SceneViewportWidget::renderPlacementOverlay(QPainter& painter,
                                                 const QRectF& safeRect,
                                                 const ProjectionFrame& frame) {
    if (pickMode_ != PickMode::Placement || !frame.hasGeometry) {
        return;
    }
    const double ui = gt::ui::UiScale::instance().scale();
    if (!placementPreview_.staticMarkers.empty()) {
        // 固定标记：启用子节点实心、停用子节点空心、选中者外加黄圈。
        painter.save();
        painter.setRenderHint(QPainter::Antialiasing, true);
        const double radius = 3.4 * ui;
        // 深度提示：远侧（视线后方）的标记淡化，近侧不透明，避免背面子节点喧宾夺主。
        float nearDepth = std::numeric_limits<float>::max();
        float farDepth = std::numeric_limits<float>::lowest();
        for (const PlacementMarker& marker : placementPreview_.staticMarkers) {
            const float depth = applyViewRotation(marker.point, frame.center).y();
            nearDepth = std::min(nearDepth, depth);
            farDepth = std::max(farDepth, depth);
        }
        const float depthSpan = std::max(farDepth - nearDepth, 1.0e-6f);
        for (const PlacementMarker& marker : placementPreview_.staticMarkers) {
            const QPointF center = projectPoint(marker.point, safeRect, frame.scale, frame.center);
            const float t = (applyViewRotation(marker.point, frame.center).y() - nearDepth) / depthSpan;
            const bool selected = marker.style == PlacementMarker::Style::Selected
                                  || marker.style == PlacementMarker::Style::SelectedInactive;
            const int alpha = selected ? 255
                                       : static_cast<int>(std::lround(255.0f - 175.0f * std::clamp((t - 0.35f) / 0.65f, 0.0f, 1.0f)));
            if (marker.style == PlacementMarker::Style::Inactive
                || marker.style == PlacementMarker::Style::SelectedInactive) {
                painter.setBrush(QColor(28, 34, 40, 200 * alpha / 255));
                painter.setPen(QPen(QColor(150, 162, 174, alpha), 1.4 * ui));
                painter.drawEllipse(center, radius, radius);
                if (marker.style == PlacementMarker::Style::SelectedInactive) {
                    painter.setBrush(Qt::NoBrush);
                    painter.setPen(QPen(QColor(255, 206, 84), 2.0 * ui));
                    painter.drawEllipse(center, radius + 3.0 * ui, radius + 3.0 * ui);
                }
                continue;
            }
            painter.setPen(QPen(QColor(16, 24, 30, alpha), 1.0 * ui));
            painter.setBrush(QColor(88, 220, 130, alpha));
            painter.drawEllipse(center, radius, radius);
            if (marker.style == PlacementMarker::Style::Selected) {
                painter.setBrush(Qt::NoBrush);
                painter.setPen(QPen(QColor(255, 206, 84), 2.0 * ui));
                painter.drawEllipse(center, radius + 3.0 * ui, radius + 3.0 * ui);
            }
        }
        painter.restore();
    }
    if (!placementHover_.valid) {
        renderPlacementInputOverlay(painter, safeRect, frame, QRectF());
        return;
    }
    const double pixelsPerUnit = static_cast<double>(frame.scale) * static_cast<double>(zoomScale_);
    const QVector3D anchor = placementHover_.point;
    const bool snapped = placementHover_.snapKind != gt::modelling::SnapKind::None;
    auto toScreen = [&](const QVector3D& point) {
        return projectPoint(point, safeRect, frame.scale, frame.center);
    };
    const QColor ghostColor(98, 196, 255);
    const QColor snapColor(255, 206, 84);

    painter.save();
    painter.setRenderHint(QPainter::Antialiasing, true);

    // —— 工作平面局部网格：未捕捉时提示当前点落在哪个平面 ——
    if (!snapped && pixelsPerUnit > 1.0e-12) {
        const int axis = std::clamp(placementHover_.planeAxis, 0, 2);
        const int axisU = (axis + 1) % 3;
        const int axisV = (axis + 2) % 3;
        const double rawCell = 48.0 * ui / pixelsPerUnit;
        const double base = std::pow(10.0, std::floor(std::log10(rawCell)));
        const double fraction = rawCell / base;
        const double cell = (fraction >= 5.0 ? 5.0 : (fraction >= 2.0 ? 2.0 : 1.0)) * base;
        constexpr int kHalfCells = 4;
        const double originU = std::round(static_cast<double>(anchor[axisU]) / cell) * cell;
        const double originV = std::round(static_cast<double>(anchor[axisV]) / cell) * cell;
        auto planePoint = [&](double u, double v) {
            QVector3D point = anchor;
            point[axisU] = static_cast<float>(u);
            point[axisV] = static_cast<float>(v);
            return toScreen(point);
        };
        for (int index = -kHalfCells; index <= kHalfCells; ++index) {
            const int alpha = std::max(18, 90 - 16 * std::abs(index));
            painter.setPen(QPen(QColor(150, 170, 190, alpha), 1.0));
            const double u = originU + index * cell;
            const double v = originV + index * cell;
            painter.drawLine(planePoint(u, originV - kHalfCells * cell), planePoint(u, originV + kHalfCells * cell));
            painter.drawLine(planePoint(originU - kHalfCells * cell, v), planePoint(originU + kHalfCells * cell, v));
        }
        const QColor axisColors[3] = {QColor(232, 96, 96), QColor(112, 204, 112), QColor(96, 152, 240)};
        const double axisHalf = 1.5 * cell;
        const double anchorU = static_cast<double>(anchor[axisU]);
        const double anchorV = static_cast<double>(anchor[axisV]);
        painter.setPen(QPen(axisColors[axisU], 1.4 * ui));
        painter.drawLine(planePoint(anchorU - axisHalf, anchorV), planePoint(anchorU + axisHalf, anchorV));
        painter.setPen(QPen(axisColors[axisV], 1.4 * ui));
        painter.drawLine(planePoint(anchorU, anchorV - axisHalf), planePoint(anchorU, anchorV + axisHalf));
    }

    // —— 实体虚影：面按深度由远到近绘制并按朝向做简单明暗，再叠加棱线与子节点 ——
    // 键入的坐标能解析时虚影放到键入的目标点（即回车后的结果），否则跟随鼠标。
    QVector3D ghostAnchor = anchor;
    if (placementSettings_.typedInput && !placementInputText_.isEmpty()) {
        QVector3D typedTarget;
        QString typedError;
        if (resolvePlacementInput(&typedTarget, &typedError)) {
            ghostAnchor = typedTarget;
        }
    }
    const PlacementPreview& preview = placementPreview_;
    if (!preview.vertices.empty()) {
        std::vector<QPointF> screenVertices;
        std::vector<float> depths;
        screenVertices.reserve(preview.vertices.size());
        depths.reserve(preview.vertices.size());
        for (const QVector3D& vertex : preview.vertices) {
            const QVector3D rotated = applyViewRotation(ghostAnchor + vertex, frame.center);
            screenVertices.push_back(rotatedPointToScreen(rotated, safeRect, frame.scale));
            depths.push_back(rotated.y());
        }
        const auto validIndex = [&](int index) {
            return index >= 0 && index < static_cast<int>(screenVertices.size());
        };
        std::vector<std::pair<float, std::size_t>> faceOrder;
        faceOrder.reserve(preview.faces.size());
        for (std::size_t faceIndex = 0; faceIndex < preview.faces.size(); ++faceIndex) {
            const auto& face = preview.faces[faceIndex];
            if (!validIndex(face[0]) || !validIndex(face[1]) || !validIndex(face[2])) {
                continue;
            }
            const float depth = depths[static_cast<std::size_t>(face[0])]
                                + depths[static_cast<std::size_t>(face[1])]
                                + depths[static_cast<std::size_t>(face[2])];
            faceOrder.emplace_back(depth, faceIndex);
        }
        std::sort(faceOrder.begin(), faceOrder.end(), [](const auto& a, const auto& b) { return a.first > b.first; });
        painter.setPen(Qt::NoPen);
        for (const auto& entry : faceOrder) {
            const auto& face = preview.faces[entry.second];
            const QVector3D& a = preview.vertices[static_cast<std::size_t>(face[0])];
            const QVector3D& b = preview.vertices[static_cast<std::size_t>(face[1])];
            const QVector3D& c = preview.vertices[static_cast<std::size_t>(face[2])];
            QVector3D normal = QVector3D::crossProduct(b - a, c - a);
            double facing = 0.6;
            if (normal.lengthSquared() > 1.0e-20f) {
                normal.normalize();
                facing = std::abs(static_cast<double>(applyViewRotation(normal, QVector3D(0.0f, 0.0f, 0.0f)).y()));
            }
            const double shade = 0.45 + 0.55 * facing;
            painter.setBrush(QColor(static_cast<int>(ghostColor.red() * shade),
                                    static_cast<int>(ghostColor.green() * shade),
                                    static_cast<int>(ghostColor.blue() * shade),
                                    62));
            const QPointF triangle[3] = {screenVertices[static_cast<std::size_t>(face[0])],
                                         screenVertices[static_cast<std::size_t>(face[1])],
                                         screenVertices[static_cast<std::size_t>(face[2])]};
            painter.drawPolygon(triangle, 3);
        }
        painter.setBrush(Qt::NoBrush);
        painter.setPen(QPen(QColor(ghostColor.red(), ghostColor.green(), ghostColor.blue(), 225),
                            1.4 * ui, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
        for (const auto& edge : preview.edges) {
            if (validIndex(edge[0]) && validIndex(edge[1])) {
                painter.drawLine(screenVertices[static_cast<std::size_t>(edge[0])],
                                 screenVertices[static_cast<std::size_t>(edge[1])]);
            }
        }
        if (!preview.anchoredEdges.empty()) {
            painter.setPen(QPen(QColor(ghostColor.red(), ghostColor.green(), ghostColor.blue(), 170),
                                1.1 * ui, Qt::DashLine, Qt::RoundCap, Qt::RoundJoin));
            for (const auto& [fixedPoint, index] : preview.anchoredEdges) {
                if (validIndex(index)) {
                    painter.drawLine(toScreen(fixedPoint), screenVertices[static_cast<std::size_t>(index)]);
                }
            }
        }
    }
    painter.setPen(Qt::NoPen);
    painter.setBrush(QColor(196, 232, 255, 230));
    for (const QVector3D& marker : preview.markerPoints) {
        painter.drawEllipse(toScreen(ghostAnchor + marker), 2.6 * ui, 2.6 * ui);
    }

    // —— 逐点放置（三角板）：已定点与当前点连线，满三点时填充 ——
    if (!preview.fixedPoints.empty()) {
        QPolygonF polyline;
        for (const QVector3D& point : preview.fixedPoints) {
            polyline << toScreen(point);
        }
        polyline << placementHover_.screenPoint;
        if (preview.closeFixedPolygon && polyline.size() >= 3) {
            painter.setPen(Qt::NoPen);
            painter.setBrush(QColor(ghostColor.red(), ghostColor.green(), ghostColor.blue(), 54));
            painter.drawPolygon(polyline);
        }
        painter.setBrush(Qt::NoBrush);
        painter.setPen(QPen(QColor(ghostColor.red(), ghostColor.green(), ghostColor.blue(), 225),
                            1.4 * ui, Qt::DashLine, Qt::RoundCap, Qt::RoundJoin));
        painter.drawPolyline(polyline);
        if (preview.closeFixedPolygon && polyline.size() >= 3) {
            painter.drawLine(polyline.back(), polyline.front());
        }
        painter.setPen(Qt::NoPen);
        painter.setBrush(QColor(196, 232, 255, 240));
        for (int index = 0; index + 1 < polyline.size(); ++index) {
            painter.drawEllipse(polyline[index], 3.2 * ui, 3.2 * ui);
        }
    }

    // —— 捕捉标记（沿用 CAD 惯例：角点方框、中点三角、圆心圆、节点圆叉、面心菱形）——
    const QPointF center = placementHover_.screenPoint;
    const double r = 6.5 * ui;
    if (snapped) {
        painter.setBrush(Qt::NoBrush);
        painter.setPen(QPen(snapColor, 1.8 * ui));
        switch (placementHover_.snapKind) {
        case gt::modelling::SnapKind::Corner:
            painter.drawRect(QRectF(center.x() - r, center.y() - r, 2.0 * r, 2.0 * r));
            break;
        case gt::modelling::SnapKind::EdgeMidpoint:
        case gt::modelling::SnapKind::MemberMidpoint: {
            const QPointF triangle[3] = {center + QPointF(0.0, -r * 1.1),
                                         center + QPointF(r, r * 0.75),
                                         center + QPointF(-r, r * 0.75)};
            if (placementHover_.snapKind == gt::modelling::SnapKind::MemberMidpoint) {
                painter.setBrush(QColor(snapColor.red(), snapColor.green(), snapColor.blue(), 90));
            }
            painter.drawPolygon(triangle, 3);
            break;
        }
        case gt::modelling::SnapKind::CircleCenter:
            painter.drawEllipse(center, r, r);
            painter.setBrush(snapColor);
            painter.drawEllipse(center, 1.6 * ui, 1.6 * ui);
            break;
        case gt::modelling::SnapKind::Node:
            painter.drawEllipse(center, r, r);
            painter.drawLine(center + QPointF(-r * 0.7, -r * 0.7), center + QPointF(r * 0.7, r * 0.7));
            painter.drawLine(center + QPointF(-r * 0.7, r * 0.7), center + QPointF(r * 0.7, -r * 0.7));
            break;
        case gt::modelling::SnapKind::FaceCenter: {
            const QPointF diamond[4] = {center + QPointF(0.0, -r), center + QPointF(r, 0.0),
                                        center + QPointF(0.0, r), center + QPointF(-r, 0.0)};
            painter.drawPolygon(diamond, 4);
            break;
        }
        case gt::modelling::SnapKind::MeshVertex:
            painter.drawRect(QRectF(center.x() - 0.7 * r, center.y() - 0.7 * r, 1.4 * r, 1.4 * r));
            painter.setBrush(snapColor);
            painter.drawEllipse(center, 1.6 * ui, 1.6 * ui);
            break;
        case gt::modelling::SnapKind::SurfacePoint:
            painter.drawEllipse(center, 0.55 * r, 0.55 * r);
            painter.drawLine(center + QPointF(-r, 0.0), center + QPointF(-0.55 * r, 0.0));
            painter.drawLine(center + QPointF(r, 0.0), center + QPointF(0.55 * r, 0.0));
            painter.drawLine(center + QPointF(0.0, -r), center + QPointF(0.0, -0.55 * r));
            painter.drawLine(center + QPointF(0.0, r), center + QPointF(0.0, 0.55 * r));
            break;
        case gt::modelling::SnapKind::None:
            break;
        }
    } else {
        painter.setPen(QPen(QColor(236, 244, 250, 235), 1.2 * ui));
        painter.drawLine(center + QPointF(-r, 0.0), center + QPointF(r, 0.0));
        painter.drawLine(center + QPointF(0.0, -r), center + QPointF(0.0, r));
    }

    // —— 坐标读数 ——
    auto formatCoordinate = [](float value) {
        const double clean = std::abs(static_cast<double>(value)) < 5.0e-7 ? 0.0 : static_cast<double>(value);
        return QString::number(clean, 'g', 7);
    };
    const QString planeNames[3] = {QCoreApplication::translate("CGCS", "YZ 平面"), QCoreApplication::translate("CGCS", "XZ 平面"), QCoreApplication::translate("CGCS", "XY 平面")};
    const QString title = snapped ? gt::modelling::snapKindLabel(placementHover_.snapKind)
                                  : planeNames[std::clamp(placementHover_.planeAxis, 0, 2)];
    const QString text = QStringLiteral("%1  (%2, %3, %4)")
                             .arg(title, formatCoordinate(anchor.x()), formatCoordinate(anchor.y()),
                                  formatCoordinate(anchor.z()));
    QFont labelFont(QStringLiteral("Microsoft YaHei"));
    labelFont.setPointSizeF(8.5 * gt::ui::UiScale::instance().fontScale());
    painter.setFont(labelFont);
    const QFontMetricsF metrics(labelFont);
    const QSizeF textSize(metrics.horizontalAdvance(text), metrics.height());
    QRectF box(center + QPointF(14.0 * ui, 12.0 * ui), textSize + QSizeF(12.0 * ui, 6.0 * ui));
    if (box.right() > safeRect.right()) {
        box.moveRight(center.x() - 14.0 * ui);
    }
    if (box.bottom() > safeRect.bottom()) {
        box.moveBottom(center.y() - 12.0 * ui);
    }
    painter.setPen(QPen(snapped ? QColor(snapColor.red(), snapColor.green(), snapColor.blue(), 170)
                                : QColor(120, 140, 160, 150),
                        1.0));
    painter.setBrush(QColor(18, 24, 30, 225));
    painter.drawRoundedRect(box, 4.0 * ui, 4.0 * ui);
    painter.setPen(snapped ? snapColor : QColor(226, 236, 244));
    painter.drawText(box, Qt::AlignCenter, text);
    painter.restore();
    renderPlacementInputOverlay(painter, safeRect, frame, box);
}

void SceneViewportWidget::renderSubnodePickOverlay(QPainter& painter,
                                                   const QRectF& safeRect,
                                                   const ProjectionFrame& frame,
                                                   const std::vector<ProjectedSubnode>& projectedPoints) {
    if (pickMode_ != PickMode::Subnode || !pickCursorInside_ || dragSelecting_ || guiModel_ == nullptr
        || !frame.hasGeometry) {
        return;
    }
    using Layer = gt::geometry::GeometryViewLayer;
    // 与单击同一判据：方框落在此刻单击会拾取的节点上。
    const int hoveredId = nearestSubnodeAt(pickCursorPos_, projectedPoints);
    const std::unordered_map<int, QPointF> noProjected;
    const auto screenPointOf = [&](int subnodeId, QPointF* point) {
        for (const ProjectedSubnode& projected : projectedPoints) {
            if (projected.id == subnodeId) {
                *point = projected.screenPoint;
                return true;
            }
        }
        return tryScreenPointForSubnode(subnodeId, safeRect, frame, noProjected, point);
    };
    QPointF target = pickCursorPos_;
    const bool snapped = hoveredId > 0 && screenPointOf(hoveredId, &target);
    QPointF anchor;
    if (subnodePickAnchorId_ > 0 && subnodePickAnchorId_ != hoveredId && screenPointOf(subnodePickAnchorId_, &anchor)) {
        Layer::paintGuideLine(painter, anchor, target);
    }
    Layer::paintCursorMarker(painter, target, snapped);

    QStringList lines;
    if (!subnodePickPrompt_.isEmpty()) {
        lines.push_back(subnodePickPrompt_);
    }
    if (const gt::model::Subnode* subnode = snapped ? guiModel_->findSubnode(hoveredId) : nullptr) {
        const auto format = [](float value) {
            return QString::number(std::abs(value) < 5.0e-10f ? 0.0 : static_cast<double>(value), 'g', 6);
        };
        const QVector3D& point = subnode->localCoord;
        lines.push_back(QStringLiteral("(%1, %2, %3)").arg(format(point.x()), format(point.y()), format(point.z())));
        const gt::model::GeneralizedNode* owner = guiModel_->findGeneralizedNode(cachedOwnerIdForSubnode(hoveredId));
        // 单节点显示节点名；多子节点（刚体等）显示“节点 / 子节点”。
        QString name = subnode->name;
        if (owner != nullptr && !owner->name.isEmpty()) {
            name = owner->subnodes.size() > 1 && !subnode->name.isEmpty() && subnode->name != owner->name
                       ? QStringLiteral("%1 / %2").arg(owner->name, subnode->name)
                       : owner->name;
        }
        lines.push_back(name.isEmpty() ? QCoreApplication::translate("CGCS", "节点") : QCoreApplication::translate("CGCS", "节点 %1").arg(name));
    }
    Layer::paintCursorBox(painter, pickCursorPos_, lines, QRectF(rect()));
}

void SceneViewportWidget::renderPlacementInputOverlay(QPainter& painter,
                                                      const QRectF& safeRect,
                                                      const ProjectionFrame& frame,
                                                      const QRectF& readoutBox) {
    if (placementInputText_.isEmpty() || !placementSettings_.typedInput) {
        return;
    }
    const double ui = gt::ui::UiScale::instance().scale();
    const QColor accent(120, 230, 160);
    QVector3D target;
    QString parseError;
    const bool resolved = resolvePlacementInput(&target, &parseError);

    painter.save();
    painter.setRenderHint(QPainter::Antialiasing, true);
    // —— 目标点预览：基点到目标的橡皮筋虚线 + 目标十字 ——
    if (resolved) {
        const QPointF targetScreen = projectPoint(target, safeRect, frame.scale, frame.center);
        if (placementSettings_.hasBasePoint) {
            painter.setPen(QPen(QColor(accent.red(), accent.green(), accent.blue(), 190), 1.2 * ui, Qt::DashLine));
            painter.drawLine(projectPoint(placementSettings_.basePoint, safeRect, frame.scale, frame.center), targetScreen);
        }
        const double r = 6.5 * ui;
        painter.setBrush(Qt::NoBrush);
        painter.setPen(QPen(accent, 1.8 * ui));
        painter.drawEllipse(targetScreen, 0.5 * r, 0.5 * r);
        painter.drawLine(targetScreen + QPointF(-r, 0.0), targetScreen + QPointF(r, 0.0));
        painter.drawLine(targetScreen + QPointF(0.0, -r), targetScreen + QPointF(0.0, r));
    }

    // —— 输入框：第一行键入内容，第二行解析结果或错误 ——
    auto formatCoordinate = [](float value) {
        const double clean = std::abs(static_cast<double>(value)) < 5.0e-7 ? 0.0 : static_cast<double>(value);
        return QString::number(clean, 'g', 7);
    };
    const QString inputLine = QCoreApplication::translate("CGCS", "键入坐标: %1").arg(placementInputText_);
    QString detailLine;
    QColor detailColor;
    if (!placementInputError_.isEmpty()) {
        detailLine = placementInputError_;
        detailColor = QColor(255, 128, 112);
    } else if (resolved) {
        detailLine = QCoreApplication::translate("CGCS", "回车确定 (%1, %2, %3)")
                         .arg(formatCoordinate(target.x()), formatCoordinate(target.y()), formatCoordinate(target.z()));
        detailColor = accent;
    } else {
        detailLine = parseError;
        detailColor = QColor(170, 184, 198);
    }
    QFont labelFont(QStringLiteral("Microsoft YaHei"));
    labelFont.setPointSizeF(8.5 * gt::ui::UiScale::instance().fontScale());
    painter.setFont(labelFont);
    const QFontMetricsF metrics(labelFont);
    const double padX = 7.0 * ui;
    const double padY = 4.0 * ui;
    const double caretGap = 3.0 * ui;
    const double width = std::max(metrics.horizontalAdvance(inputLine) + caretGap + 2.0 * ui,
                                  metrics.horizontalAdvance(detailLine))
                         + 2.0 * padX;
    const double height = 2.0 * metrics.height() + 2.0 * padY;
    QRectF box;
    if (readoutBox.isValid()) {
        box = QRectF(readoutBox.left(), readoutBox.bottom() + 4.0 * ui, width, height);
        if (box.bottom() > safeRect.bottom()) {
            box.moveBottom(readoutBox.top() - 4.0 * ui);
        }
        if (box.right() > safeRect.right()) {
            box.moveRight(safeRect.right());
        }
    } else {
        box = QRectF(safeRect.center().x() - 0.5 * width, safeRect.bottom() - height - 16.0 * ui, width, height);
    }
    painter.setPen(QPen(QColor(accent.red(), accent.green(), accent.blue(), 170), 1.0));
    painter.setBrush(QColor(18, 24, 30, 235));
    painter.drawRoundedRect(box, 4.0 * ui, 4.0 * ui);
    const QRectF inner = box.adjusted(padX, padY, -padX, -padY);
    const QRectF inputRect(inner.left(), inner.top(), inner.width(), metrics.height());
    painter.setPen(QColor(236, 244, 250));
    painter.drawText(inputRect, Qt::AlignLeft | Qt::AlignVCenter, inputLine);
    const double caretX = inner.left() + metrics.horizontalAdvance(inputLine) + caretGap;
    painter.setPen(QPen(QColor(236, 244, 250), 1.2 * ui));
    painter.drawLine(QPointF(caretX, inputRect.top() + 2.0 * ui), QPointF(caretX, inputRect.bottom() - 2.0 * ui));
    painter.setPen(detailColor);
    painter.drawText(QRectF(inner.left(), inner.top() + metrics.height(), inner.width(), metrics.height()),
                     Qt::AlignLeft | Qt::AlignVCenter, detailLine);
    painter.restore();
}

// ===================== 几何模块显示层 =====================

void SceneViewportWidget::setGeometryLayer(gt::geometry::GeometryViewLayer* layer) {
    if (geometryLayer_ == layer) {
        return;
    }
    if (geometryLayer_ != nullptr) {
        disconnect(geometryLayer_, nullptr, this, nullptr);
        geometryLayer_->setHost(nullptr);
    }
    geometryLayer_ = layer;
    if (geometryLayer_ != nullptr) {
        geometryLayer_->setHost(this);
        connect(geometryLayer_, &gt::geometry::GeometryViewLayer::activeChanged, this,
                &SceneViewportWidget::handleGeometryLayerActiveChanged);
        connect(geometryLayer_, &QObject::destroyed, this, [this]() {
            geometryLayer_ = nullptr;
            layerFrameFrozen_ = false;
            update();
        });
        if (geometryLayer_->isActive()) {
            handleGeometryLayerActiveChanged(true);
        }
    }
    if (geometryLayerGpu_ != nullptr) {
        geometryLayerGpu_->valid = false;
    }
    update();
}

void SceneViewportWidget::setHiddenOwnerIds(const QSet<int>& ownerIds, const QSet<int>& subnodeOwnerIds) {
    if (hiddenOwnerIds_ == ownerIds && hiddenSubnodeOwnerIds_ == subnodeOwnerIds) {
        return;
    }
    hiddenOwnerIds_ = ownerIds;
    hiddenSubnodeOwnerIds_ = subnodeOwnerIds;
    refreshRetainedMeshPicking();
    update();
}

void SceneViewportWidget::setReferenceLines(std::vector<std::vector<QVector3D>> polylines) {
    if (referenceLines_ == polylines) {
        return;
    }
    referenceLines_ = std::move(polylines);
    update();
}

QColor SceneViewportWidget::rigidBodyFillColor() const {
    // 几何实体与它对应的刚体（总按实际外形画）同色；选中时也不变色。
    const bool solidEdges = true;
    QColor color = displayStyle_.useDefaultRigidColor
                       ? (displayOptions_.showActualSections ? defaultRigidBodyActualSectionColor(solidEdges)
                                                             : defaultRigidBodyVisualColor(solidEdges))
                       : QColor(displayStyle_.rigidColor.red(), displayStyle_.rigidColor.green(), displayStyle_.rigidColor.blue(),
                                std::clamp(static_cast<int>(std::lround(std::clamp(displayStyle_.rigidOpacity, 0.0, 1.0) * 255.0)), 0, 255));
    if (displayOptions_.showActualSections) {
        color.setAlpha(255);
    }
    return color;
}

QColor SceneViewportWidget::rigidBodyWireColor(bool highlighted) const {
    if (highlighted) {
        return QColor(selectedCoreColor().red(), selectedCoreColor().green(), selectedCoreColor().blue(), 255);
    }
    QColor color(18, 92, 98);
    color.setAlphaF(displayOptions_.showActualSections ? 1.0 : 0.58);
    return color;
}

void SceneViewportWidget::renderReferenceLinesGL(const QRectF& safeRect, const ProjectionFrame& frame, const QPointF& effectivePanOffset) {
    // 虚线按屏幕长度分段（正交投影下屏幕长度沿线段线性变化），缩放后虚线间距不变。
    const double ui = gt::ui::UiScale::instance().scale();
    const double dash = 8.0 * ui;
    const double gap = 5.0 * ui;
    const double pixelsPerUnit = static_cast<double>(frame.scale) * static_cast<double>(zoomScale_);
    if (!(pixelsPerUnit > 0.0)) {
        return;
    }
    const QColor color(236, 204, 96, 215);
    const auto vertex = [&color](const QVector3D& p) {
        SceneBatchVertex v;
        v.position[0] = p.x();
        v.position[1] = p.y();
        v.position[2] = p.z();
        v.color[0] = static_cast<float>(color.redF());
        v.color[1] = static_cast<float>(color.greenF());
        v.color[2] = static_cast<float>(color.blueF());
        v.color[3] = static_cast<float>(color.alphaF());
        return v;
    };
    std::vector<SceneBatchVertex> lines;
    for (const std::vector<QVector3D>& polyline : referenceLines_) {
        double phase = 0.0;  // 当前位置在“划+空”周期里的屏幕长度
        for (std::size_t index = 1; index < polyline.size(); ++index) {
            const QVector3D& a = polyline[index - 1];
            const QVector3D& b = polyline[index];
            const QVector3D delta = applyViewRotation(b, frame.center) - applyViewRotation(a, frame.center);
            const double length = std::hypot(static_cast<double>(delta.x()), static_cast<double>(delta.z())) * pixelsPerUnit;
            if (!(length > 1.0e-9)) {
                continue;
            }
            double position = 0.0;
            while (position < length) {
                const double inPeriod = std::fmod(phase, dash + gap);
                const double step = inPeriod < dash ? dash - inPeriod : dash + gap - inPeriod;
                const double next = std::min(length, position + step);
                if (inPeriod < dash) {
                    lines.push_back(vertex(a + (b - a) * static_cast<float>(position / length)));
                    lines.push_back(vertex(a + (b - a) * static_cast<float>(next / length)));
                }
                phase += next - position;
                position = next;
            }
        }
    }
    if (lines.empty()) {
        return;
    }
    glDepthMask(GL_FALSE);
    drawSceneBatch(GL_LINES, safeRect, frame, effectivePanOffset, 0.002f, lines, static_cast<float>(1.5 * ui));
    glDepthMask(GL_TRUE);
}

void SceneViewportWidget::renderReferenceLinesPainter(QPainter& painter) {
    painter.save();
    painter.setRenderHint(QPainter::Antialiasing, true);
    painter.setPen(QPen(QColor(236, 204, 96, 215), 1.5 * gt::ui::UiScale::instance().scale(), Qt::DashLine, Qt::FlatCap, Qt::RoundJoin));
    for (const std::vector<QVector3D>& polyline : referenceLines_) {
        QPolygonF screen;
        for (const QVector3D& point : polyline) {
            screen << layerProjectToScreen(point);
        }
        painter.drawPolyline(screen);
    }
    painter.restore();
}

bool SceneViewportWidget::geometryLayerActive() const noexcept {
    return geometryLayer_ != nullptr && geometryLayer_->isActive() && !galleryActive();
}

bool SceneViewportWidget::geometryLayerInteractive() const noexcept {
    return geometryLayerActive() && pickMode_ == PickMode::None;
}

void SceneViewportWidget::refreshRetainedMeshPicking() {
    if (!geometryLayer_ || !geometryLayer_->isActive()) return;
    using Layer = gt::geometry::GeometryViewLayer;
    std::vector<Layer::Item> meshes;
    // 与结构绘制共用坐标、可见性和简化拓扑。关闭刚体 3D 时，连杆可能只显示为线段。
    const bool fullMesh = displayOptions_.showSolidEdges || renderSettings_.studio();
    if (guiModel_ && displayOptions_.showEntities) {
        for (const auto& node : guiModel_->generalizedNodes()) {
            if (node.id <= 0 || !node.geometryLink.isEmpty() || node.meshVertices.empty() || node.meshFaces.empty()
                || !shouldRenderOwnerBySelection(node)) continue;
            const auto& topology = runtimeNodeTopology(node, guiModel_, fullMesh);
            if (std::any_of(topology.vertices.begin(), topology.vertices.end(), [](const QVector3D& v) {
                    return !std::isfinite(v.x()) || !std::isfinite(v.y()) || !std::isfinite(v.z());
                })) continue;
            auto& item = meshes.emplace_back();
            item.id = Layer::retainedMeshId(node.id);
            item.kind = Layer::ItemKind::RetainedMesh;
            item.bodyNodeId = node.id;
            if (!topology.hasRenderableEntity()) {
                const auto point = representativePointForNode(node);
                item.edges.push_back({point, point});
                continue;
            }
            item.vertices = topology.vertices;
            item.faces = topology.faces;
            if (!fullMesh) {
                for (const auto& edge : topology.edges) {
                    item.edges.push_back({topology.vertices[edge[0]], topology.vertices[edge[1]]});
                }
            }
        }
    }
    geometryLayer_->setRetainedMeshes(std::move(meshes));
}

void SceneViewportWidget::handleGeometryLayerActiveChanged(bool active) {
    cancelMouseInteraction();
    if (active) {
        refreshRetainedMeshPicking();
        freezeLayerFrame();
    } else {
        geometryLayer_->setRetainedMeshes({});
        releaseLayerFrame();
    }
    if (geometryLayerGpu_ != nullptr) {
        geometryLayerGpu_->valid = false;
    }
    updateCursorForMode();
    update();
}

void SceneViewportWidget::freezeLayerFrame() {
    if (layerFrameFrozen_) {
        return;
    }
    // 几何工作区里新建对象会改变场景包围盒：与放置一样冻结投影基准，视图才不会随每个命令跳动。
    if (!placementFrameFrozen_) {
        const ProjectionFrame natural = computeProjectionFrame(currentSafeRect());
        if (natural.hasGeometry) {
            placementFrameCenter_ = natural.center;
            placementFrameExtent_ = natural.extent;
        } else {
            placementFrameCenter_ = QVector3D(0.0f, 0.0f, 0.0f);
            placementFrameExtent_ = 10.0f;
            zoomScale_ = 1.0f;
            panOffset_ = QPointF(0.0, 0.0);
        }
    }
    layerFrameFrozen_ = true;
}

void SceneViewportWidget::releaseLayerFrame() {
    if (!layerFrameFrozen_) {
        return;
    }
    const QRectF safeRect = currentSafeRect();
    const ProjectionFrame frozen = computeProjectionFrame(safeRect);
    layerFrameFrozen_ = false;
    if (placementFrameFrozen_) {
        return;
    }
    const ProjectionFrame natural = computeProjectionFrame(safeRect);
    if (!natural.hasGeometry || !frozen.hasGeometry || natural.scale <= 0.0f || safeRect.isEmpty()) {
        zoomScale_ = 1.0f;
        panOffset_ = QPointF(0.0, 0.0);
        return;
    }
    // 与 releasePlacementFrame 相同：换算 zoom/pan，使常规基准下屏幕映射与冻结基准一致（视图不动）。
    const float pixelsPerUnit = frozen.scale * zoomScale_;
    const QVector3D centerShift = applyViewRotation(natural.center, frozen.center);
    const float targetZoom = pixelsPerUnit / natural.scale;
    const QPointF targetPan = panOffset_
                              + QPointF(static_cast<double>(centerShift.x() * pixelsPerUnit),
                                        -static_cast<double>(centerShift.z() * pixelsPerUnit));
    if (!std::isfinite(targetZoom) || targetZoom < 1.0e-3f || targetZoom > 1.0e3f) {
        fitView();
        return;
    }
    zoomScale_ = targetZoom;
    panOffset_ = targetPan;
}

bool SceneViewportWidget::combinedSceneBounds(QVector3D* minPoint, QVector3D* maxPoint) const {
    bool valid = layerSceneBounds(minPoint, maxPoint);
    if (geometryLayer_ != nullptr) {
        QVector3D layerMin;
        QVector3D layerMax;
        bool layerValid = false;
        geometryLayer_->bounds(&layerMin, &layerMax, &layerValid);
        if (layerValid) {
            if (!valid) {
                *minPoint = layerMin;
                *maxPoint = layerMax;
                valid = true;
            } else {
                for (int axis = 0; axis < 3; ++axis) {
                    (*minPoint)[axis] = std::min((*minPoint)[axis], layerMin[axis]);
                    (*maxPoint)[axis] = std::max((*maxPoint)[axis], layerMax[axis]);
                }
            }
        }
    }
    return valid;
}

QPointF SceneViewportWidget::layerProjectToScreen(const QVector3D& world, double* depth) const {
    const QRectF safeRect = currentSafeRect();
    const ProjectionFrame frame = computeProjectionFrame(safeRect);
    const QVector3D rotated = applyViewRotation(world, frame.center);
    if (depth != nullptr) {
        *depth = static_cast<double>(rotated.y());
    }
    return rotatedPointToScreen(rotated, safeRect, frame.scale);
}

QVector3D SceneViewportWidget::layerUnproject(const QPointF& screen, double depth) const {
    const QRectF safeRect = currentSafeRect();
    const ProjectionFrame frame = computeProjectionFrame(safeRect);
    const double scale = static_cast<double>(frame.scale) * static_cast<double>(zoomScale_);
    if (!(scale > 1.0e-12)) {
        return frame.center;
    }
    const QPointF delta = screen - safeRect.center() - panOffset_;
    return applyInverseViewRotation(QVector3D(static_cast<float>(delta.x() / scale), static_cast<float>(depth),
                                              static_cast<float>(-delta.y() / scale)),
                                    frame.center);
}

double SceneViewportWidget::layerPixelsPerUnit() const {
    const ProjectionFrame frame = computeProjectionFrame(currentSafeRect());
    return static_cast<double>(frame.scale) * static_cast<double>(zoomScale_);
}

quint64 SceneViewportWidget::layerViewRevision() const {
    const ProjectionFrame frame = computeProjectionFrame(currentSafeRect());
    quint64 hash = 1469598103934665603ULL;
    const auto mix = [&hash](float value) {
        quint32 bits = 0;
        std::memcpy(&bits, &value, sizeof(bits));
        hash ^= bits;
        hash *= 1099511628211ULL;
    };
    for (float value : {yawDeg_, pitchDeg_, zoomScale_, static_cast<float>(panOffset_.x()), static_cast<float>(panOffset_.y()),
                        frame.center.x(), frame.center.y(), frame.center.z(), frame.scale, static_cast<float>(width()),
                        static_cast<float>(height())}) {
        mix(value);
    }
    return hash;
}

QSize SceneViewportWidget::layerViewSize() const {
    return size();
}

bool SceneViewportWidget::layerSceneBounds(QVector3D* minPoint, QVector3D* maxPoint) const {
    if (minPoint == nullptr || maxPoint == nullptr || (guiModel_ == nullptr && projectionAnchorModel_ == nullptr)) {
        return false;
    }
    ensureModelCache();
    if (!modelCache_.hasContentBounds) {
        return false;
    }
    *minPoint = modelCache_.contentMinPoint;
    *maxPoint = modelCache_.contentMaxPoint;
    return true;
}

void SceneViewportWidget::layerFitAll() {
    if (cameraAnimation_ != nullptr) {
        cameraAnimation_->stop();
    }
    fitView();
}

void SceneViewportWidget::layerSetViewAngles(double yawDeg, double pitchDeg) {
    if (cameraAnimation_ != nullptr) {
        cameraAnimation_->stop();
    }
    // 几何工作区的俯视取正 90°（工作平面正对屏幕）；交互旋转仍限在 ±89°。
    yawDeg_ = static_cast<float>(yawDeg);
    pitchDeg_ = static_cast<float>(std::clamp(pitchDeg, -90.0, 90.0));
    fitView();
}

void SceneViewportWidget::layerRepaint() {
    updateCursorForMode();
    update();
}

void SceneViewportWidget::destroyGeometryLayerGpuResources() {
    if (geometryLayerGpu_ == nullptr) {
        return;
    }
    for (QOpenGLBuffer* buffer : {&geometryLayerGpu_->opaqueBuffer, &geometryLayerGpu_->translucentBuffer,
                                  &geometryLayerGpu_->ghostBuffer, &geometryLayerGpu_->edgeBuffer}) {
        if (buffer->isCreated()) {
            buffer->destroy();
        }
    }
    geometryLayerGpu_->valid = false;
}

void SceneViewportWidget::ensureGeometryLayerGpuCache() {
    GeometryLayerGpuCache& gpu = *geometryLayerGpu_;
    const QColor solidFill = rigidBodyFillColor();
    const QColor solidWire = rigidBodyWireColor(false);
    const QString styleKey = QStringLiteral("%1/%2").arg(solidFill.rgba()).arg(solidWire.rgba());
    if (gpu.valid && gpu.displayRevision == geometryLayer_->displayRevision() && gpu.styleKey == styleKey && gpu.edgeBuffer.isCreated()) {
        return;
    }
    using Layer = gt::geometry::GeometryViewLayer;
    const auto lit = [](const QVector3D& p, const QVector3D& n, const QColor& c) {
        SceneLitVertex v;
        v.position[0] = p.x(); v.position[1] = p.y(); v.position[2] = p.z();
        v.normal[0] = n.x(); v.normal[1] = n.y(); v.normal[2] = n.z();
        v.color[0] = static_cast<float>(c.redF());
        v.color[1] = static_cast<float>(c.greenF());
        v.color[2] = static_cast<float>(c.blueF());
        v.color[3] = static_cast<float>(c.alphaF());
        return v;
    };
    const auto point = [](const QVector3D& p, const QColor& c) {
        SceneBatchVertex v;
        v.position[0] = p.x(); v.position[1] = p.y(); v.position[2] = p.z();
        v.color[0] = static_cast<float>(c.redF());
        v.color[1] = static_cast<float>(c.greenF());
        v.color[2] = static_cast<float>(c.blueF());
        v.color[3] = static_cast<float>(c.alphaF());
        return v;
    };
    gpu.opaque.clear();
    gpu.surfaces.clear();
    gpu.translucent.clear();
    gpu.ghost.clear();
    // 棱线按线宽分组，按下标顺序绘制：选中图元的光晕、实体/轮廓棱边、路径、选中图元的芯线；
    // 虚影棱边单独一组。
    enum EdgeGroup { SelectedGlow, SolidEdges, PathEdges, SelectedCore, GhostEdges, EdgeGroupCount };
    std::vector<SceneBatchVertex> edgeGroups[EdgeGroupCount];
    float edgeWidths[EdgeGroupCount] = {6.2f, 1.0f, 1.0f, 1.8f, 1.0f};
    const QColor glowColor(selectedGlowColor().red(), selectedGlowColor().green(), selectedGlowColor().blue(), 61);
    const QSet<int>& selected = geometryLayer_->selectedIds();
    for (const Layer::Item& item : geometryLayer_->items()) {
        if (item.kind == Layer::ItemKind::RetainedMesh) continue;
        // 实体就是刚体：颜色、透明度与建模中的刚体一致；选中时（实体、面域、路径）同刚体一样不变色，
        // 只让棱线发光。
        const bool solidBody = item.kind == Layer::ItemKind::Solid && !item.ghost;
        const bool highlighted = !item.ghost && selected.contains(item.id);
        const QColor faceColor = solidBody ? surfaceTint(rigidBodyFillColor(), item.appearance) : geometryLayer_->itemFaceColor(item);
        if (solidBody) gpu.surfaces.push_back({gpu.opaque.size(), item.bodyNodeId, item.appearance});
        std::vector<SceneLitVertex>& target = item.ghost ? gpu.ghost : (item.kind == Layer::ItemKind::Solid ? gpu.opaque : gpu.translucent);
        const int vertexCount = static_cast<int>(item.vertices.size());
        const bool smooth = item.normals.size() == item.faces.size();
        for (std::size_t faceIndex = 0; faceIndex < item.faces.size(); ++faceIndex) {
            const auto& face = item.faces[faceIndex];
            if (face[0] < 0 || face[1] < 0 || face[2] < 0 || face[0] >= vertexCount || face[1] >= vertexCount
                || face[2] >= vertexCount) {
                continue;
            }
            QVector3D flat(0.0f, 0.0f, 1.0f);
            if (!smooth) {
                const QVector3D cross = QVector3D::crossProduct(item.vertices[static_cast<std::size_t>(face[1])] - item.vertices[static_cast<std::size_t>(face[0])],
                                                                item.vertices[static_cast<std::size_t>(face[2])] - item.vertices[static_cast<std::size_t>(face[0])]);
                if (cross.lengthSquared() > 0.0f) {
                    flat = gt::rendering::unitVector(cross);
                }
            }
            for (std::size_t corner = 0; corner < 3; ++corner) {
                target.push_back(lit(item.vertices[static_cast<std::size_t>(face[corner])],
                                     smooth ? item.normals[faceIndex][corner] : flat, faceColor));
            }
        }
        const int group = highlighted ? SelectedCore
                          : item.ghost ? GhostEdges
                                       : (item.kind == Layer::ItemKind::Path ? PathEdges : SolidEdges);
        if (!highlighted) {
            edgeWidths[group] = geometryLayer_->itemEdgeWidth(item);
        }
        const QColor edgeColor = highlighted || solidBody ? rigidBodyWireColor(highlighted) : geometryLayer_->itemEdgeColor(item);
        for (const auto& polyline : item.edges) {
            for (std::size_t idx = 1; idx < polyline.size(); ++idx) {
                edgeGroups[group].push_back(point(polyline[idx - 1], edgeColor));
                edgeGroups[group].push_back(point(polyline[idx], edgeColor));
                if (highlighted) {
                    edgeGroups[SelectedGlow].push_back(point(polyline[idx - 1], glowColor));
                    edgeGroups[SelectedGlow].push_back(point(polyline[idx], glowColor));
                }
            }
        }
    }
    std::vector<SceneLineVertex> edges;
    gpu.edgeRanges.clear();
    gpu.ghostEdgeRanges.clear();
    for (int group = 0; group < EdgeGroupCount; ++group) {
        std::vector<SceneLineVertex> expanded;
        expandLineBatch(edgeGroups[group], expanded);
        WireframeCacheRange range;
        range.width = edgeWidths[group];
        range.first = static_cast<int>(edges.size());
        range.count = static_cast<int>(expanded.size());
        edges.insert(edges.end(), expanded.begin(), expanded.end());
        (group == GhostEdges ? gpu.ghostEdgeRanges : gpu.edgeRanges).push_back(range);
    }
    for (QOpenGLBuffer* buffer : {&gpu.opaqueBuffer, &gpu.translucentBuffer, &gpu.ghostBuffer, &gpu.edgeBuffer}) {
        if (!buffer->isCreated() && buffer->create()) {
            buffer->setUsagePattern(QOpenGLBuffer::DynamicDraw);
        }
    }
    if (gpu.edgeBuffer.isCreated()) {
        gpu.edgeBuffer.bind();
        gpu.edgeBuffer.allocate(edges.empty() ? nullptr : edges.data(), static_cast<int>(edges.size() * sizeof(SceneLineVertex)));
        gpu.edgeBuffer.release();
    }
    gpu.displayRevision = geometryLayer_->displayRevision();
    gpu.styleKey = styleKey;
    gpu.valid = true;
    gpu.uploadPending = true;
}

void SceneViewportWidget::renderGeometryLayerGridGL(const QRectF& safeRect,
                                                    const ProjectionFrame& frame,
                                                    const QPointF& effectivePanOffset) {
    const auto colorVertex = [](const QVector3D& p, const QColor& c) {
        SceneBatchVertex v;
        v.position[0] = p.x(); v.position[1] = p.y(); v.position[2] = p.z();
        v.color[0] = static_cast<float>(c.redF());
        v.color[1] = static_cast<float>(c.greenF());
        v.color[2] = static_cast<float>(c.blueF());
        v.color[3] = static_cast<float>(c.alphaF());
        return v;
    };
    std::vector<SceneBatchVertex> minor;
    std::vector<SceneBatchVertex> axes;
    for (const gt::geometry::GeometryViewLayer::GridLine& line : geometryLayer_->workPlaneGrid()) {
        std::vector<SceneBatchVertex>& target = line.width > 1.2f ? axes : minor;
        target.push_back(colorVertex(line.from, line.color));
        target.push_back(colorVertex(line.to, line.color));
    }
    // 网格在最底层：不做深度测试、不写深度，后面的结构与几何对象都盖在上面。
    glDisable(GL_DEPTH_TEST);
    glDepthMask(GL_FALSE);
    drawSceneBatch(GL_LINES, safeRect, frame, effectivePanOffset, 0.0f, minor, 1.0f);
    drawSceneBatch(GL_LINES, safeRect, frame, effectivePanOffset, 0.0f, axes, 1.4f);
    glDepthMask(GL_TRUE);
    glEnable(GL_DEPTH_TEST);
}

void SceneViewportWidget::renderGeometryLayerGL(const QRectF& canvasRect,
                                                const QRectF& safeRect,
                                                const ProjectionFrame& frame,
                                                const QPointF& effectivePanOffset) {
    Q_UNUSED(canvasRect);
    if (geometryLayer_->items().empty()) {
        return;
    }
    ensureGeometryLayerGpuCache();
    GeometryLayerGpuCache& gpu = *geometryLayerGpu_;
    const bool upload = gpu.uploadPending;
    glEnable(GL_DEPTH_TEST);
    glDepthFunc(GL_LEQUAL);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    // 1) 实体面：与建模中的刚体一样（闭合网格剔除背面；默认半透明、不写深度，实际截面显示时不透明）。
    const bool opaqueSolids = displayOptions_.showActualSections;
    glDepthMask(opaqueSolids ? GL_TRUE : GL_FALSE);
    glEnable(GL_POLYGON_OFFSET_FILL);
    glPolygonOffset(1.0f, 1.0f);
    glEnable(GL_CULL_FACE);
    glFrontFace(GL_CCW);
    glCullFace(GL_BACK);
    if (!studioRendered_) {
        drawSceneLitBatch(safeRect, frame, effectivePanOffset, 0.0f, gpu.opaque, 0.18f, 0.55f,
                          gpu.opaqueBuffer.isCreated() ? &gpu.opaqueBuffer : nullptr, upload);
    }
    glDisable(GL_CULL_FACE);
    // 2) 半透明轮廓面（不写深度）。
    glDepthMask(GL_FALSE);
    drawSceneLitBatch(safeRect, frame, effectivePanOffset, 0.0f, gpu.translucent, 0.0f, 0.8f,
                      gpu.translucentBuffer.isCreated() ? &gpu.translucentBuffer : nullptr, upload);
    glDisable(GL_POLYGON_OFFSET_FILL);
    // 3) 棱线（被前面的实体遮住的部分不画）。选中实体沿视线的外轮廓随视角变，逐帧求：它的光晕接在
    //    缓存的光晕组后面、芯线最后画，所有光晕都压在线条下面。
    std::vector<SceneBatchVertex> outlineGlow;
    std::vector<SceneBatchVertex> outlineCore;
    {
        const QColor glowColor(selectedGlowColor().red(), selectedGlowColor().green(), selectedGlowColor().blue(), 61);
        const QColor coreColor = rigidBodyWireColor(true);
        const auto vertex = [](const QVector3D& p, const QColor& c) {
            SceneBatchVertex v;
            v.position[0] = p.x(); v.position[1] = p.y(); v.position[2] = p.z();
            v.color[0] = static_cast<float>(c.redF());
            v.color[1] = static_cast<float>(c.greenF());
            v.color[2] = static_cast<float>(c.blueF());
            v.color[3] = static_cast<float>(c.alphaF());
            return v;
        };
        for (const gt::geometry::GeometryViewLayer::Item& item : geometryLayer_->items()) {
            for (const auto& segment : geometryLayer_->selectionOutline(item)) {
                outlineGlow.push_back(vertex(segment[0], glowColor));
                outlineGlow.push_back(vertex(segment[1], glowColor));
                outlineCore.push_back(vertex(segment[0], coreColor));
                outlineCore.push_back(vertex(segment[1], coreColor));
            }
        }
    }
    if (outlineGlow.empty() || gpu.edgeRanges.empty()) {
        drawLineBuffer(gpu.edgeBuffer, gpu.edgeRanges, safeRect, frame, effectivePanOffset, 0.003f);
    } else {
        drawLineBuffer(gpu.edgeBuffer, {gpu.edgeRanges.front()}, safeRect, frame, effectivePanOffset, 0.003f);
        drawSceneBatch(GL_LINES, safeRect, frame, effectivePanOffset, 0.003f, outlineGlow, 6.2f);
        drawLineBuffer(gpu.edgeBuffer, std::vector<WireframeCacheRange>(gpu.edgeRanges.begin() + 1, gpu.edgeRanges.end()),
                       safeRect, frame, effectivePanOffset, 0.003f);
        drawSceneBatch(GL_LINES, safeRect, frame, effectivePanOffset, 0.003f, outlineCore, 1.8f);
    }
    // 4) 虚影（剖切将去掉的一侧）：半透明面与淡色棱线。
    drawSceneLitBatch(safeRect, frame, effectivePanOffset, 0.0f, gpu.ghost, 0.0f, 0.8f,
                      gpu.ghostBuffer.isCreated() ? &gpu.ghostBuffer : nullptr, upload);
    drawLineBuffer(gpu.edgeBuffer, gpu.ghostEdgeRanges, safeRect, frame, effectivePanOffset, 0.003f);
    glDepthMask(GL_TRUE);
    gpu.uploadPending = false;
}

void SceneViewportWidget::renderGeometryLayerPainter(QPainter& painter, const QRectF& safeRect, bool includeItems) {
    Q_UNUSED(safeRect);
    if (!includeItems) {
        return;
    }
    painter.save();
    painter.setRenderHint(QPainter::Antialiasing, true);
    for (const gt::geometry::GeometryViewLayer::GridLine& line : geometryLayer_->workPlaneGrid()) {
        painter.setPen(QPen(line.color, line.width));
        painter.drawLine(layerProjectToScreen(line.from), layerProjectToScreen(line.to));
    }
    painter.restore();
    geometryLayer_->paintItemsSoftware(painter);
}
