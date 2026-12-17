#include <QCoreApplication>
#include "dialogs/GradientAnalysisDialog.h"

#include "model/GuiModel.h"
#include "ui/UiHelpers.h"
#include "ui/UiScale.h"

#include <QAbstractItemView>
#include <QApplication>
#include <QClipboard>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QEvent>
#include <QFile>
#include <QFileDialog>
#include <QFontMetricsF>
#include <QFrame>
#include <QGroupBox>
#include <QGuiApplication>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QHelpEvent>
#include <QItemSelection>
#include <QItemSelectionModel>
#include <QKeyEvent>
#include <QLabel>
#include <QPainter>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QScreen>
#include <QScrollArea>
#include <QShortcut>
#include <QSignalBlocker>
#include <QTabWidget>
#include <QTableWidget>
#include <QTableWidgetItem>
#include <QTextStream>
#include <QToolButton>
#include <QToolTip>
#include <QVBoxLayout>

#include <algorithm>
#include <cmath>
#include <iterator>
#include <limits>
#include <map>
#include <numeric>

namespace {

constexpr int kLoadGroupIdRole = Qt::UserRole + 4;
constexpr int kRankingMaxItemsPerGroup = 40;
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
// 工程扰动口径：刚度类参数 +1%，初应变 +1e-4，坐标 +1 mm。
constexpr double kStiffnessPerturbationRatio = 0.01;
constexpr double kInitialStrainPerturbation = 1.0e-4;
constexpr double kCoordinatePerturbationMeters = 1.0e-3;
// 相对灵敏度要除以响应基准值，基准值低于此量级时视为 0，不给出相对值。
constexpr double kRelativeDisplacementFloorMeters = 1.0e-7;
constexpr double kRelativeForceFloorNewtons = 1.0e-3;

const char* const kStatusInfoColor = "#8a97a4";
const char* const kStatusReadyColor = "#7fc79a";
const char* const kStatusErrorColor = "#ef8a80";

enum class ParameterFamily { Stiffness, InitialStrain, Coordinate, Unknown };
enum class ResponseFamily { Displacement, Force, Unknown };

QString canonicalKind(const QString& kind) {
    return kind.trimmed().toLower();
}

ParameterFamily parameterFamily(const QString& kind) {
    const QString k = canonicalKind(kind);
    if (k == QStringLiteral("lineea") || k == QStringLiteral("line_axial_rigidity")
        || k == QStringLiteral("beamea") || k == QStringLiteral("beameiy")
        || k == QStringLiteral("beameiz") || k == QStringLiteral("beamgj")) {
        return ParameterFamily::Stiffness;
    }
    if (k == QStringLiteral("lineinitialstrain") || k == QStringLiteral("line_initial_strain")) {
        return ParameterFamily::InitialStrain;
    }
    if (k == QStringLiteral("subnodecoordinate") || k == QStringLiteral("subnode_coordinate")
        || k == QStringLiteral("supportsubnodecoordinate")
        || k == QStringLiteral("support_subnode_coordinate")) {
        return ParameterFamily::Coordinate;
    }
    return ParameterFamily::Unknown;
}

bool isLineParameterKind(const QString& kind) {
    const QString k = canonicalKind(kind);
    return k == QStringLiteral("lineea") || k == QStringLiteral("line_axial_rigidity")
           || k == QStringLiteral("lineinitialstrain") || k == QStringLiteral("line_initial_strain");
}

bool isBeamParameterKind(const QString& kind) {
    const QString k = canonicalKind(kind);
    return k == QStringLiteral("beamea") || k == QStringLiteral("beameiy")
           || k == QStringLiteral("beameiz") || k == QStringLiteral("beamgj");
}

bool isNodeParameterKind(const QString& kind) {
    return parameterFamily(kind) == ParameterFamily::Coordinate;
}

bool isSupportCoordinateKind(const QString& kind) {
    const QString k = canonicalKind(kind);
    return k == QStringLiteral("supportsubnodecoordinate") || k == QStringLiteral("support_subnode_coordinate");
}

ResponseFamily responseFamily(const QString& kind) {
    const QString k = canonicalKind(kind);
    if (k == QStringLiteral("subnodedisplacement") || k == QStringLiteral("subnode_displacement")) {
        return ResponseFamily::Displacement;
    }
    if (k == QStringLiteral("internalforce") || k == QStringLiteral("lineinternalforce")
        || k == QStringLiteral("line_internal_force") || k == QStringLiteral("beaminternalforce")
        || k == QStringLiteral("beam_internal_force")) {
        return ResponseFamily::Force;
    }
    return ResponseFamily::Unknown;
}

bool isNodeResponseKind(const QString& kind) {
    return responseFamily(kind) == ResponseFamily::Displacement;
}

bool isBeamResponseKind(const QString& kind) {
    const QString k = canonicalKind(kind);
    return k == QStringLiteral("beaminternalforce") || k == QStringLiteral("beam_internal_force");
}

bool isLineResponseKind(const QString& kind) {
    const QString k = canonicalKind(kind);
    return k == QStringLiteral("internalforce") || k == QStringLiteral("lineinternalforce")
           || k == QStringLiteral("line_internal_force");
}

QString normalizedComponent(const QString& component) {
    const QString c = component.trimmed().toLower();
    if (c == QStringLiteral("x") || c == QStringLiteral("y") || c == QStringLiteral("z")) {
        return c;
    }
    return QString();
}

int componentIndex(const QString& component) {
    const QString c = normalizedComponent(component);
    if (c == QStringLiteral("x")) return 0;
    if (c == QStringLiteral("y")) return 1;
    if (c == QStringLiteral("z")) return 2;
    return -1;
}

QString componentText(const QString& component) {
    return normalizedComponent(component).toUpper();
}

QStringList expandComponents(bool usesComponent, const QString& component) {
    if (usesComponent && component.trimmed().compare(QStringLiteral("xyz"), Qt::CaseInsensitive) == 0) {
        return {QStringLiteral("x"), QStringLiteral("y"), QStringLiteral("z")};
    }
    return {component};
}

QString parameterKindText(const QString& kind) {
    const QString k = canonicalKind(kind);
    if (k == QStringLiteral("lineea") || k == QStringLiteral("line_axial_rigidity")) return QStringLiteral("线单元 EA");
    if (k == QStringLiteral("lineinitialstrain") || k == QStringLiteral("line_initial_strain")) {
        return QStringLiteral("线单元初应变");
    }
    if (k == QStringLiteral("beamea")) return QStringLiteral("梁 EA");
    if (k == QStringLiteral("beameiy")) return QStringLiteral("梁 EIy");
    if (k == QStringLiteral("beameiz")) return QStringLiteral("梁 EIz");
    if (k == QStringLiteral("beamgj")) return QStringLiteral("梁 GJ");
    if (k == QStringLiteral("subnodecoordinate") || k == QStringLiteral("subnode_coordinate")) {
        return QStringLiteral("子节点坐标");
    }
    if (isSupportCoordinateKind(k)) return QStringLiteral("支座坐标");
    return kind;
}

// 绘图区标签用的短名。
QString parameterKindTag(const gt::analysis::SensitivityParameter& parameter) {
    const QString k = canonicalKind(parameter.kind);
    if (k == QStringLiteral("lineea") || k == QStringLiteral("line_axial_rigidity") || k == QStringLiteral("beamea")) {
        return QStringLiteral("EA");
    }
    if (k == QStringLiteral("lineinitialstrain") || k == QStringLiteral("line_initial_strain")) {
        return QStringLiteral("ε₀");
    }
    if (k == QStringLiteral("beameiy")) return QStringLiteral("EIy");
    if (k == QStringLiteral("beameiz")) return QStringLiteral("EIz");
    if (k == QStringLiteral("beamgj")) return QStringLiteral("GJ");
    if (isSupportCoordinateKind(k)) return QCoreApplication::translate("CGCS", "支座%1").arg(componentText(parameter.component));
    if (isNodeParameterKind(k)) return QCoreApplication::translate("CGCS", "坐标%1").arg(componentText(parameter.component));
    return parameter.kind;
}

QString responseKindText(const QString& kind) {
    switch (responseFamily(kind)) {
    case ResponseFamily::Displacement:
        return QStringLiteral("子节点位移");
    case ResponseFamily::Force:
        return isBeamResponseKind(kind) ? QCoreApplication::translate("CGCS", "梁轴力") : QCoreApplication::translate("CGCS", "线单元轴力");
    case ResponseFamily::Unknown:
        break;
    }
    return kind;
}

QString parameterSiUnit(const QString& kind) {
    const QString k = canonicalKind(kind);
    if (k == QStringLiteral("lineea") || k == QStringLiteral("line_axial_rigidity") || k == QStringLiteral("beamea")) {
        return QStringLiteral("N");
    }
    if (k == QStringLiteral("beameiy") || k == QStringLiteral("beameiz") || k == QStringLiteral("beamgj")) {
        return QStringLiteral("N·m²");
    }
    if (isNodeParameterKind(k)) {
        return QStringLiteral("m");
    }
    return QString();
}

QString responseSiUnit(ResponseFamily family) {
    switch (family) {
    case ResponseFamily::Displacement: return QStringLiteral("m");
    case ResponseFamily::Force: return QStringLiteral("N");
    case ResponseFamily::Unknown: break;
    }
    return QString();
}

QString responseDisplayUnit(ResponseFamily family) {
    switch (family) {
    case ResponseFamily::Displacement: return QStringLiteral("mm");
    case ResponseFamily::Force: return QStringLiteral("kN");
    case ResponseFamily::Unknown: break;
    }
    return QString();
}

double responseDisplayScale(ResponseFamily family) {
    switch (family) {
    case ResponseFamily::Displacement: return 1000.0;
    case ResponseFamily::Force: return 1.0e-3;
    case ResponseFamily::Unknown: break;
    }
    return 1.0;
}

QString rawUnit(ResponseFamily family, const QString& parameterKind) {
    const QString numerator = responseSiUnit(family);
    const QString denominator = parameterSiUnit(parameterKind);
    if (denominator.isEmpty()) {
        return numerator;
    }
    if (denominator.contains(QChar(0x00B7))) {
        return QStringLiteral("%1/(%2)").arg(numerator, denominator);
    }
    return QStringLiteral("%1/%2").arg(numerator, denominator);
}

QString perturbationShortText(const gt::analysis::SensitivityParameter& parameter) {
    switch (parameterFamily(parameter.kind)) {
    case ParameterFamily::Stiffness: return QStringLiteral("+1%");
    case ParameterFamily::InitialStrain: return QStringLiteral("+1×10⁻⁴");
    case ParameterFamily::Coordinate: return QStringLiteral("+1 mm");
    case ParameterFamily::Unknown: break;
    }
    return QString();
}

QString perturbationVerb(const gt::analysis::SensitivityParameter& parameter) {
    switch (parameterFamily(parameter.kind)) {
    case ParameterFamily::Stiffness: return QCoreApplication::translate("CGCS", "增加 1%");
    case ParameterFamily::InitialStrain: return QStringLiteral("增加 1×10⁻⁴");
    case ParameterFamily::Coordinate:
        return QCoreApplication::translate("CGCS", "沿 %1 向移动 +1 mm").arg(componentText(parameter.component));
    case ParameterFamily::Unknown: break;
    }
    return QStringLiteral("变化");
}

QString formatNumber(double value, int precision = 4) {
    if (!std::isfinite(value)) {
        return QStringLiteral("—");
    }
    if (value == 0.0) {
        return QStringLiteral("0");
    }
    return QString::number(value, 'g', precision);
}

QString baseValueText(const QString& kind, double value) {
    if (!std::isfinite(value)) {
        return QStringLiteral("—");
    }
    const QString k = canonicalKind(kind);
    if (k == QStringLiteral("lineea") || k == QStringLiteral("line_axial_rigidity") || k == QStringLiteral("beamea")) {
        return QStringLiteral("%1 kN").arg(formatNumber(value * 1.0e-3, 4));
    }
    if (k == QStringLiteral("beameiy") || k == QStringLiteral("beameiz") || k == QStringLiteral("beamgj")) {
        return QStringLiteral("%1 kN·m²").arg(formatNumber(value * 1.0e-3, 4));
    }
    if (isNodeParameterKind(k)) {
        return QStringLiteral("%1 m").arg(QString::number(value, 'f', 4));
    }
    return formatNumber(value, 4);
}

// 与 SceneViewportWidget 的 scalarColorMap 相同的色带，保证条形颜色与绘图区云图一致。
QColor cloudColor(double value, double maxAbsValue) {
    if (!(maxAbsValue > 1.0e-300) || !std::isfinite(value)) {
        return QColor(194, 194, 194);
    }
    const double t = std::clamp(value / maxAbsValue, -1.0, 1.0);
    const struct Stop {
        double x;
        QColor color;
    } stops[] = {
        {-1.00, QColor(0, 0, 180)},
        {-0.66, QColor(0, 82, 255)},
        {-0.33, QColor(0, 205, 255)},
        {0.00, QColor(38, 190, 82)},
        {0.33, QColor(245, 235, 48)},
        {0.66, QColor(255, 138, 20)},
        {1.00, QColor(220, 0, 0)},
    };
    for (std::size_t idx = 1; idx < std::size(stops); ++idx) {
        if (t > stops[idx].x) {
            continue;
        }
        const Stop& a = stops[idx - 1];
        const Stop& b = stops[idx];
        const double u = std::clamp((t - a.x) / std::max(1.0e-12, b.x - a.x), 0.0, 1.0);
        return QColor::fromRgbF(a.color.redF() + (b.color.redF() - a.color.redF()) * u,
                                a.color.greenF() + (b.color.greenF() - a.color.greenF()) * u,
                                a.color.blueF() + (b.color.blueF() - a.color.blueF()) * u);
    }
    return stops[std::size(stops) - 1].color;
}

// 矩阵表底色：红正蓝负，颜色深浅表示该值相对本行最大绝对值的大小。
QColor heatColor(double t) {
    const QColor base(28, 33, 39);
    const QColor target = t >= 0.0 ? QColor(196, 72, 60) : QColor(48, 118, 200);
    const double a = std::pow(std::clamp(std::abs(t), 0.0, 1.0), 0.75) * 0.85;
    return QColor::fromRgbF(base.redF() + (target.redF() - base.redF()) * a,
                            base.greenF() + (target.greenF() - base.greenF()) * a,
                            base.blueF() + (target.blueF() - base.blueF()) * a);
}

QString csvQuote(QString value) {
    value.replace(QStringLiteral("\""), QStringLiteral("\"\""));
    return QStringLiteral("\"%1\"").arg(value);
}

QTableWidgetItem* checkItem(bool checked) {
    auto* item = new QTableWidgetItem();
    item->setFlags(Qt::ItemIsEnabled | Qt::ItemIsUserCheckable | Qt::ItemIsSelectable);
    item->setCheckState(checked ? Qt::Checked : Qt::Unchecked);
    return item;
}

QTableWidgetItem* readOnlyItem(const QString& text, Qt::Alignment alignment = Qt::AlignLeft | Qt::AlignVCenter) {
    auto* item = new QTableWidgetItem(text);
    item->setFlags(Qt::ItemIsEnabled | Qt::ItemIsSelectable);
    item->setTextAlignment(alignment);
    return item;
}

QDoubleSpinBox* createFactorSpin(QWidget* parent) {
    auto* spin = new gt::ui::SmartDoubleSpinBox(parent);
    spin->setRange(-1000.0, 1000.0);
    spin->setDecimals(4);
    spin->setSingleStep(0.1);
    spin->setValue(1.0);
    spin->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
    return spin;
}

void setStatusText(QLabel* label, const QString& text, const char* color) {
    if (label == nullptr) {
        return;
    }
    label->setStyleSheet(QStringLiteral("QLabel{color:%1;}").arg(QLatin1String(color)));
    label->setText(text);
}

bool isSupportSubnode(const gt::model::GuiModel& model, int subnodeId) {
    for (const gt::model::Constraint& constraint : model.constraints()) {
        if (constraint.type.trimmed().compare(QStringLiteral("support"), Qt::CaseInsensitive) != 0) {
            continue;
        }
        if (std::find(constraint.subnodeIds.begin(), constraint.subnodeIds.end(), subnodeId)
            != constraint.subnodeIds.end()) {
            return true;
        }
    }
    return false;
}

QString pickButtonStyle() {
    return QStringLiteral(
        "QPushButton:checked{background:#2f6fed;color:#ffffff;border-color:#2f6fed;font-weight:600;}"
        "QPushButton:checked:hover{background:#4b83f0;}");
}

} // namespace

struct GradientAnalysisDialog::RankGroupData {
    struct Item {
        QString label;
        double value = 0.0;
        QString valueText;
        QString toolTip;
    };
    QString title;
    QString note;
    double maxAbs = 0.0;
    int totalCount = 0;
    std::vector<Item> items;
};

// 排序条形图：每组按绝对值从大到小排列，正值向右、负值向左，颜色与绘图区云图色带一致。
class GradientRankingCanvas : public QWidget {
public:
    using Group = GradientAnalysisDialog::RankGroupData;

    explicit GradientRankingCanvas(QWidget* parent = nullptr)
        : QWidget(parent) {
        setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Preferred);
    }

    void setContent(const QString& caption, std::vector<Group> groups, const QString& emptyText) {
        caption_ = caption;
        groups_ = std::move(groups);
        emptyText_ = emptyText;
        setMinimumHeight(contentHeight());
        updateGeometry();
        update();
    }

    QSize sizeHint() const override {
        return QSize(gt::ui::dp(460), contentHeight());
    }

protected:
    bool event(QEvent* event) override {
        if (event->type() == QEvent::ToolTip) {
            const auto* help = static_cast<QHelpEvent*>(event);
            for (const RowHit& hit : hits_) {
                if (hit.rect.contains(help->pos()) && !hit.toolTip.isEmpty()) {
                    QToolTip::showText(help->globalPos(), hit.toolTip, this);
                    return true;
                }
            }
            QToolTip::hideText();
            event->ignore();
            return true;
        }
        return QWidget::event(event);
    }

    void paintEvent(QPaintEvent* event) override {
        QWidget::paintEvent(event);
        QPainter painter(this);
        painter.setRenderHint(QPainter::Antialiasing, true);
        painter.fillRect(rect(), QColor(28, 33, 39));
        hits_.clear();

        const qreal w = width();
        const qreal pad = padding();
        qreal y = pad;
        const QFont baseFont = font();
        QFont boldFont = baseFont;
        boldFont.setBold(true);
        const QFontMetricsF metrics(baseFont);

        if (!caption_.isEmpty()) {
            painter.setFont(boldFont);
            painter.setPen(QColor(221, 229, 236));
            const QFontMetricsF boldMetrics(boldFont);
            painter.drawText(QRectF(pad, y, w - 2.0 * pad, captionHeight()),
                             Qt::AlignLeft | Qt::AlignVCenter,
                             boldMetrics.elidedText(caption_, Qt::ElideRight, w - 2.0 * pad));
            y += captionHeight();
            painter.setFont(baseFont);
        }

        if (groups_.empty()) {
            painter.setPen(QColor(138, 151, 164));
            painter.drawText(QRectF(pad, y, w - 2.0 * pad, std::max<qreal>(gt::ui::dp(60), height() - y - pad)),
                             Qt::AlignCenter | Qt::TextWordWrap,
                             emptyText_);
            return;
        }

        qreal labelWidth = 0.0;
        qreal valueWidth = 0.0;
        for (const Group& group : groups_) {
            for (const Group::Item& item : group.items) {
                labelWidth = std::max(labelWidth, metrics.horizontalAdvance(item.label));
                valueWidth = std::max(valueWidth, metrics.horizontalAdvance(item.valueText));
            }
        }
        labelWidth = std::clamp<qreal>(labelWidth + gt::ui::dp(10), gt::ui::dp(80), std::max<qreal>(gt::ui::dp(80), w * 0.42));
        valueWidth = std::clamp<qreal>(valueWidth + gt::ui::dp(10), gt::ui::dp(56), std::max<qreal>(gt::ui::dp(56), w * 0.28));
        const qreal barLeft = pad + labelWidth + gt::ui::dp(6);
        const qreal barRight = w - pad - valueWidth - gt::ui::dp(6);
        const qreal barSpan = std::max<qreal>(gt::ui::dp(40), barRight - barLeft);
        const qreal row = rowHeight();

        for (const Group& group : groups_) {
            const QRectF headerRect(pad, y, w - 2.0 * pad, headerHeight());
            painter.setFont(boldFont);
            painter.setPen(QColor(150, 163, 176));
            painter.drawText(headerRect, Qt::AlignLeft | Qt::AlignVCenter, group.title);
            painter.setFont(baseFont);
            painter.setPen(QColor(110, 122, 134));
            painter.drawText(headerRect, Qt::AlignRight | Qt::AlignVCenter, QCoreApplication::translate("CGCS", "共 %1 项").arg(group.totalCount));
            painter.setPen(QPen(QColor(44, 51, 59), 1.0));
            painter.drawLine(QPointF(pad, y + headerHeight() - 1.0), QPointF(w - pad, y + headerHeight() - 1.0));
            y += headerHeight();

            bool hasPositive = false;
            bool hasNegative = false;
            for (const Group::Item& item : group.items) {
                hasPositive = hasPositive || item.value > 0.0;
                hasNegative = hasNegative || item.value < 0.0;
            }
            // 同号时零线贴边，整条宽度都用来画；异号时零线居中。
            qreal zeroX = barLeft;
            qreal positiveSpan = barSpan;
            qreal negativeSpan = 0.0;
            if (hasPositive && hasNegative) {
                zeroX = barLeft + barSpan * 0.5;
                positiveSpan = negativeSpan = barSpan * 0.5;
            } else if (hasNegative) {
                zeroX = barLeft + barSpan;
                positiveSpan = 0.0;
                negativeSpan = barSpan;
            }

            const qreal groupTop = y;
            for (std::size_t idx = 0; idx < group.items.size(); ++idx) {
                const Group::Item& item = group.items[idx];
                const QRectF rowRect(0.0, y, w, row);
                if (idx % 2 == 1) {
                    painter.fillRect(rowRect, QColor(32, 38, 45));
                }
                painter.setPen(QColor(201, 211, 220));
                painter.drawText(QRectF(pad, y, labelWidth, row),
                                 Qt::AlignRight | Qt::AlignVCenter,
                                 metrics.elidedText(item.label, Qt::ElideMiddle, labelWidth - gt::ui::dp(4)));

                const double ratio = group.maxAbs > 0.0
                                         ? std::clamp(std::abs(item.value) / group.maxAbs, 0.0, 1.0)
                                         : 0.0;
                const qreal span = item.value >= 0.0 ? positiveSpan : negativeSpan;
                const qreal length = std::max<qreal>(item.value != 0.0 ? 1.5 : 0.0, ratio * span);
                const qreal barHeight = row * 0.58;
                const qreal barTop = y + (row - barHeight) * 0.5;
                const QRectF bar = item.value >= 0.0 ? QRectF(zeroX, barTop, length, barHeight)
                                                     : QRectF(zeroX - length, barTop, length, barHeight);
                painter.setPen(Qt::NoPen);
                painter.setBrush(cloudColor(item.value, group.maxAbs));
                painter.drawRoundedRect(bar, 2.0, 2.0);
                painter.setBrush(Qt::NoBrush);

                painter.setPen(QColor(221, 229, 236));
                painter.drawText(QRectF(barRight + gt::ui::dp(6), y, valueWidth, row),
                                 Qt::AlignLeft | Qt::AlignVCenter,
                                 item.valueText);
                hits_.push_back({rowRect, item.toolTip});
                y += row;
            }
            painter.setPen(QPen(QColor(110, 122, 134), 1.0));
            painter.drawLine(QPointF(zeroX, groupTop), QPointF(zeroX, y));

            painter.setPen(QColor(110, 122, 134));
            if (group.totalCount > static_cast<int>(group.items.size())) {
                painter.drawText(QRectF(pad, y, w - 2.0 * pad, noteHeight()),
                                 Qt::AlignLeft | Qt::AlignVCenter,
                                 QCoreApplication::translate("CGCS", "仅显示绝对值最大的前 %1 项，完整数据见「矩阵表」。")
                                     .arg(static_cast<int>(group.items.size())));
                y += noteHeight();
            }
            if (!group.note.isEmpty()) {
                painter.drawText(QRectF(pad, y, w - 2.0 * pad, noteHeight()),
                                 Qt::AlignLeft | Qt::AlignVCenter,
                                 group.note);
                y += noteHeight();
            }
            y += groupGap();
        }
    }

private:
    struct RowHit {
        QRectF rect;
        QString toolTip;
    };

    int rowHeight() const { return gt::ui::dp(22); }
    int headerHeight() const { return gt::ui::dp(24); }
    int captionHeight() const { return caption_.isEmpty() ? 0 : gt::ui::dp(26); }
    int noteHeight() const { return gt::ui::dp(18); }
    int groupGap() const { return gt::ui::dp(10); }
    int padding() const { return gt::ui::dp(8); }

    int contentHeight() const {
        int height = padding() * 2 + captionHeight();
        if (groups_.empty()) {
            return std::max(height + gt::ui::dp(80), gt::ui::dp(140));
        }
        for (const Group& group : groups_) {
            height += headerHeight() + static_cast<int>(group.items.size()) * rowHeight() + groupGap();
            if (group.totalCount > static_cast<int>(group.items.size())) {
                height += noteHeight();
            }
            if (!group.note.isEmpty()) {
                height += noteHeight();
            }
        }
        return height;
    }

    QString caption_;
    std::vector<Group> groups_;
    QString emptyText_;
    std::vector<RowHit> hits_;
};

GradientAnalysisDialog::GradientAnalysisDialog(QWidget* parent)
    : QDialog(parent) {
    setWindowTitle(QCoreApplication::translate("CGCS", "灵敏度分析（梯度矩阵）"));
    setModal(false);
    buildUi();

    const QScreen* screen = parent != nullptr && parent->screen() != nullptr
                                ? parent->screen()
                                : QApplication::primaryScreen();
    const int availableHeight = screen != nullptr ? screen->availableGeometry().height() : gt::ui::dp(820);
    const int availableWidth = screen != nullptr ? screen->availableGeometry().width() : gt::ui::dp(1280);
    resize(std::max(gt::ui::dp(520), std::min(gt::ui::dp(620), availableWidth - gt::ui::dp(140))),
           std::max(gt::ui::dp(520), std::min(gt::ui::dp(700), availableHeight - gt::ui::dp(120))));
    setMinimumSize(gt::ui::dps(500, 480));
}

void GradientAnalysisDialog::buildUi() {
    auto* root = new QVBoxLayout(this);
    root->setContentsMargins(gt::ui::dp(12), gt::ui::dp(10), gt::ui::dp(12), gt::ui::dp(10));
    root->setSpacing(gt::ui::dp(8));

    pageTabs_ = new QTabWidget(this);
    pageTabs_->setDocumentMode(true);
    setupPage_ = buildSetupPage();
    resultPage_ = buildResultPage();
    pageTabs_->addTab(setupPage_, QCoreApplication::translate("CGCS", "① 分析设置"));
    pageTabs_->addTab(resultPage_, QCoreApplication::translate("CGCS", "② 计算结果"));
    root->addWidget(pageTabs_, 1);
    connect(pageTabs_, &QTabWidget::currentChanged, this, [this](int) {
        if (isResultPageActive()) {
            stopPick(true);
            emit resultCloudChanged();
        } else {
            emit selectionsChanged();
        }
    });

    auto* footer = new QHBoxLayout();
    footer->setSpacing(gt::ui::dp(8));
    statusLabel_ = new QLabel(this);
    statusLabel_->setWordWrap(true);
    statusLabel_->setMinimumWidth(gt::ui::dp(160));
    computeButton_ = new QPushButton(QCoreApplication::translate("CGCS", "计算灵敏度"), this);
    computeButton_->setAutoDefault(false);
    computeButton_->setMinimumWidth(gt::ui::dp(108));
    computeButton_->setStyleSheet(QStringLiteral(
        "QPushButton{background:#2f6fed;color:#ffffff;border:1px solid #2f6fed;font-weight:600;}"
        "QPushButton:hover{background:#4b83f0;}"
        "QPushButton:pressed{background:#2a5fcc;}"
        "QPushButton:disabled{background:#1c2127;color:#5c6873;border-color:#2c333b;font-weight:400;}"));
    auto* closeButton = new QPushButton(QCoreApplication::translate("CGCS", "关闭"), this);
    closeButton->setAutoDefault(false);
    connect(computeButton_, &QPushButton::clicked, this, [this]() {
        stopPick(true);
        emit computeRequested();
    });
    connect(closeButton, &QPushButton::clicked, this, &QDialog::reject);
    footer->addWidget(statusLabel_, 1);
    footer->addWidget(computeButton_);
    footer->addWidget(closeButton);
    root->addLayout(footer);

    updateComponentVisibility();
    updateSelectionSummary();
    rebuildResultViews();
}

QWidget* GradientAnalysisDialog::buildSetupPage() {
    auto* page = new QWidget(this);
    auto* layout = new QVBoxLayout(page);
    layout->setContentsMargins(gt::ui::dp(4), gt::ui::dp(8), gt::ui::dp(4), gt::ui::dp(4));
    layout->setSpacing(gt::ui::dp(8));

    auto* intro = new QLabel(QCoreApplication::translate("CGCS", "按顺序完成：勾选荷载工况 → 拾取变化参数 → 拾取目标响应 → 点击「计算灵敏度」。"),
                             page);
    intro->setWordWrap(true);
    intro->setStyleSheet(QStringLiteral("QLabel{color:#8a97a4;}"));
    layout->addWidget(intro);

    pickBanner_ = new QLabel(page);
    pickBanner_->setWordWrap(true);
    pickBanner_->setTextFormat(Qt::RichText);
    pickBanner_->setStyleSheet(QStringLiteral(
        "QLabel{background:#1d3354;color:#dbe7f4;border:1px solid #2f6fed;border-radius:4px;padding:6px 8px;}"));
    pickBanner_->setVisible(false);
    layout->addWidget(pickBanner_);

    auto* loadBox = new QGroupBox(QCoreApplication::translate("CGCS", "荷载工况"), page);
    auto* loadLayout = new QVBoxLayout(loadBox);
    loadLayout->setContentsMargins(gt::ui::dp(8), gt::ui::dp(8), gt::ui::dp(8), gt::ui::dp(8));
    loadLayout->setSpacing(gt::ui::dp(4));
    loadGroupTable_ = new QTableWidget(loadBox);
    loadGroupTable_->setColumnCount(4);
    loadGroupTable_->setHorizontalHeaderLabels(
        {QString(), QStringLiteral("荷载组"), QStringLiteral("荷载数"), QStringLiteral("系数")});
    loadGroupTable_->verticalHeader()->setVisible(false);
    loadGroupTable_->setEditTriggers(QAbstractItemView::NoEditTriggers);
    loadGroupTable_->setSelectionMode(QAbstractItemView::NoSelection);
    loadGroupTable_->setAlternatingRowColors(true);
    loadGroupTable_->horizontalHeader()->setSectionResizeMode(0, QHeaderView::Fixed);
    loadGroupTable_->horizontalHeader()->setSectionResizeMode(1, QHeaderView::Stretch);
    loadGroupTable_->horizontalHeader()->setSectionResizeMode(2, QHeaderView::ResizeToContents);
    loadGroupTable_->horizontalHeader()->setSectionResizeMode(3, QHeaderView::Fixed);
    loadGroupTable_->setColumnWidth(0, gt::ui::dp(34));
    loadGroupTable_->setColumnWidth(3, gt::ui::dp(96));
    loadGroupTable_->verticalHeader()->setDefaultSectionSize(gt::ui::dp(30));
    loadLayout->addWidget(loadGroupTable_);
    loadGroupEmptyLabel_ = new QLabel(QCoreApplication::translate("CGCS", "模型中没有荷载组。请先创建荷载组并施加荷载，再进行灵敏度分析。"),
                                      loadBox);
    loadGroupEmptyLabel_->setWordWrap(true);
    loadGroupEmptyLabel_->setStyleSheet(QStringLiteral("QLabel{color:#e8c886;}"));
    loadGroupEmptyLabel_->setVisible(false);
    loadLayout->addWidget(loadGroupEmptyLabel_);
    connect(loadGroupTable_, &QTableWidget::itemChanged, this, [this](QTableWidgetItem*) {
        if (!rebuildingTables_) {
            updateReadiness();
        }
    });
    // 点整行即可切换勾选，不必瞄准小方框。
    connect(loadGroupTable_, &QTableWidget::cellClicked, this, [this](int row, int column) {
        if (column == 0 || column == 3) {
            return;
        }
        if (QTableWidgetItem* select = loadGroupTable_->item(row, 0)) {
            select->setCheckState(select->checkState() == Qt::Checked ? Qt::Unchecked : Qt::Checked);
        }
    });
    layout->addWidget(loadBox);

    parameterGroup_ = buildPickGroup(true);
    responseGroup_ = buildPickGroup(false);
    layout->addWidget(parameterGroup_, 1);
    layout->addWidget(responseGroup_, 1);
    return page;
}

QGroupBox* GradientAnalysisDialog::buildPickGroup(bool parameterGroup) {
    auto* group = new QGroupBox(parameterGroup ? QCoreApplication::translate("CGCS", "变化参数") : QCoreApplication::translate("CGCS", "目标响应"), this);
    auto* layout = new QVBoxLayout(group);
    layout->setContentsMargins(gt::ui::dp(8), gt::ui::dp(8), gt::ui::dp(8), gt::ui::dp(8));
    layout->setSpacing(gt::ui::dp(6));

    auto* controls = new QHBoxLayout();
    controls->setSpacing(gt::ui::dp(6));
    auto* kindCombo = new gt::ui::SmartComboBox(group);
    if (parameterGroup) {
        kindCombo->addItem(QCoreApplication::translate("CGCS", "线单元 EA（轴向刚度）"), QStringLiteral("lineEA"));
        kindCombo->addItem(QCoreApplication::translate("CGCS", "线单元初应变（预应力）"), QStringLiteral("lineInitialStrain"));
        kindCombo->addItem(QCoreApplication::translate("CGCS", "梁 EA"), QStringLiteral("beamEA"));
        kindCombo->addItem(QCoreApplication::translate("CGCS", "梁 EIy"), QStringLiteral("beamEIy"));
        kindCombo->addItem(QCoreApplication::translate("CGCS", "梁 EIz"), QStringLiteral("beamEIz"));
        kindCombo->addItem(QCoreApplication::translate("CGCS", "梁 GJ"), QStringLiteral("beamGJ"));
        kindCombo->addItem(QCoreApplication::translate("CGCS", "子节点坐标"), QStringLiteral("subnodeCoordinate"));
        kindCombo->addItem(QCoreApplication::translate("CGCS", "支座坐标"), QStringLiteral("supportSubnodeCoordinate"));
        kindCombo->setToolTip(QCoreApplication::translate("CGCS", "选择要变化的设计参数类型，然后点「拾取」在绘图区选择对象。"));
    } else {
        kindCombo->addItem(QCoreApplication::translate("CGCS", "子节点位移"), QStringLiteral("subnodeDisplacement"));
        kindCombo->addItem(QCoreApplication::translate("CGCS", "线单元轴力"), QStringLiteral("internalForce"));
        kindCombo->addItem(QCoreApplication::translate("CGCS", "梁轴力"), QStringLiteral("beamInternalForce"));
        kindCombo->setToolTip(QCoreApplication::translate("CGCS", "选择要观察的结构响应类型，然后点「拾取」在绘图区选择对象。"));
    }
    auto* componentCombo = new gt::ui::SmartComboBox(group);
    componentCombo->addItem(QCoreApplication::translate("CGCS", "X 向"), QStringLiteral("x"));
    componentCombo->addItem(QCoreApplication::translate("CGCS", "Y 向"), QStringLiteral("y"));
    componentCombo->addItem(QCoreApplication::translate("CGCS", "Z 向"), QStringLiteral("z"));
    componentCombo->addItem(QCoreApplication::translate("CGCS", "XYZ 全部"), QStringLiteral("xyz"));
    componentCombo->setCurrentIndex(2);
    componentCombo->setToolTip(QCoreApplication::translate("CGCS", "节点类对象的方向分量；选「XYZ 全部」时一次加入三个分量。"));
    auto* pickButton = new QPushButton(QCoreApplication::translate("CGCS", "拾取"), group);
    pickButton->setCheckable(true);
    pickButton->setAutoDefault(false);
    pickButton->setMinimumWidth(gt::ui::dp(84));
    pickButton->setStyleSheet(pickButtonStyle());
    pickButton->setToolTip(QCoreApplication::translate("CGCS", "开始/停止在绘图区拾取。拾取期间可连续单击或框选。"));
    controls->addWidget(kindCombo, 1);
    controls->addWidget(componentCombo);
    controls->addWidget(pickButton);
    layout->addLayout(controls);

    auto* table = new QTableWidget(group);
    if (parameterGroup) {
        table->setColumnCount(4);
        table->setHorizontalHeaderLabels(
            {QStringLiteral("类型"), QStringLiteral("编号"), QStringLiteral("分量"), QStringLiteral("基准值")});
        table->horizontalHeader()->setSectionResizeMode(3, QHeaderView::ResizeToContents);
    } else {
        table->setColumnCount(3);
        table->setHorizontalHeaderLabels({QCoreApplication::translate("CGCS", "类型"), QCoreApplication::translate("CGCS", "编号"), QCoreApplication::translate("CGCS", "分量")});
    }
    table->horizontalHeader()->setSectionResizeMode(0, QHeaderView::Stretch);
    table->horizontalHeader()->setSectionResizeMode(1, QHeaderView::ResizeToContents);
    table->horizontalHeader()->setSectionResizeMode(2, QHeaderView::ResizeToContents);
    table->verticalHeader()->setVisible(false);
    table->verticalHeader()->setDefaultSectionSize(gt::ui::dp(24));
    table->setSelectionBehavior(QAbstractItemView::SelectRows);
    table->setSelectionMode(QAbstractItemView::ExtendedSelection);
    table->setEditTriggers(QAbstractItemView::NoEditTriggers);
    table->setAlternatingRowColors(true);
    table->setMinimumHeight(gt::ui::dp(84));
    layout->addWidget(table, 1);

    auto* actions = new QHBoxLayout();
    actions->setSpacing(gt::ui::dp(6));
    auto* hint = new QLabel(QCoreApplication::translate("CGCS", "选中行可在绘图区定位，按 Delete 移除。"), group);
    hint->setWordWrap(true);
    hint->setStyleSheet(QStringLiteral("QLabel{color:#6f7d8a;}"));
    auto* removeButton = new QPushButton(QCoreApplication::translate("CGCS", "移除所选"), group);
    removeButton->setAutoDefault(false);
    removeButton->setEnabled(false);
    auto* clearButton = new QPushButton(QCoreApplication::translate("CGCS", "清空"), group);
    clearButton->setAutoDefault(false);
    actions->addWidget(hint, 1);
    actions->addWidget(removeButton);
    actions->addWidget(clearButton);
    layout->addLayout(actions);

    auto* deleteShortcut = new QShortcut(QKeySequence::Delete, table);
    deleteShortcut->setContext(Qt::WidgetShortcut);
    connect(deleteShortcut, &QShortcut::activated, this, [this, parameterGroup]() {
        removeSelectedRows(parameterGroup);
    });
    connect(pickButton, &QPushButton::toggled, this, [this, parameterGroup](bool checked) {
        if (checked) {
            startPick(parameterGroup);
        } else {
            stopPick(true);
        }
    });
    connect(kindCombo, &QComboBox::currentIndexChanged, this, [this, parameterGroup](int) {
        updateComponentVisibility();
        if (pickActive_ && pickingParameter_ == parameterGroup) {
            startPick(parameterGroup);
        }
    });
    connect(componentCombo, &QComboBox::currentIndexChanged, this, [this, parameterGroup](int) {
        if (pickActive_ && pickingParameter_ == parameterGroup) {
            startPick(parameterGroup);
        }
    });
    connect(removeButton, &QPushButton::clicked, this, [this, parameterGroup]() {
        removeSelectedRows(parameterGroup);
    });
    connect(clearButton, &QPushButton::clicked, this, [this, parameterGroup]() {
        if (parameterGroup) {
            pickedParameters_.clear();
        } else {
            pickedResponses_.clear();
        }
        updateSelectionSummary();
    });
    connect(table, &QTableWidget::itemSelectionChanged, this, [this, parameterGroup, table, removeButton]() {
        if (rebuildingTables_) {
            return;
        }
        removeButton->setEnabled(table->selectionModel() != nullptr && table->selectionModel()->hasSelection());
        emitPickedFocus(parameterGroup);
    });

    if (parameterGroup) {
        parameterKindCombo_ = kindCombo;
        parameterComponentCombo_ = componentCombo;
        pickParameterButton_ = pickButton;
        parameterTable_ = table;
        removeParameterButton_ = removeButton;
        clearParameterButton_ = clearButton;
    } else {
        responseKindCombo_ = kindCombo;
        responseComponentCombo_ = componentCombo;
        pickResponseButton_ = pickButton;
        responseTable_ = table;
        removeResponseButton_ = removeButton;
        clearResponseButton_ = clearButton;
    }
    return group;
}

QWidget* GradientAnalysisDialog::buildResultPage() {
    auto* page = new QWidget(this);
    auto* layout = new QVBoxLayout(page);
    layout->setContentsMargins(gt::ui::dp(4), gt::ui::dp(8), gt::ui::dp(4), gt::ui::dp(4));
    layout->setSpacing(gt::ui::dp(8));

    resultSummaryLabel_ = new QLabel(page);
    resultSummaryLabel_->setWordWrap(true);
    resultSummaryLabel_->setTextFormat(Qt::RichText);
    resultSummaryLabel_->setStyleSheet(QStringLiteral(
        "QLabel{background:#232a32;border:1px solid #2f3841;border-radius:6px;padding:8px 10px;color:#c9d3dc;}"));
    layout->addWidget(resultSummaryLabel_);

    warningToggle_ = new QToolButton(page);
    warningToggle_->setCheckable(true);
    warningToggle_->setAutoRaise(true);
    warningToggle_->setToolButtonStyle(Qt::ToolButtonTextOnly);
    warningToggle_->setStyleSheet(QStringLiteral("QToolButton{color:#e8c886;border:none;padding:0;}"));
    warningToggle_->setVisible(false);
    layout->addWidget(warningToggle_, 0, Qt::AlignLeft);

    diagnosticText_ = new QPlainTextEdit(page);
    diagnosticText_->setReadOnly(true);
    diagnosticText_->setMaximumHeight(gt::ui::dp(96));
    diagnosticText_->setStyleSheet(QStringLiteral(
        "QPlainTextEdit{background:#2e2a1c;color:#e8c886;border:1px solid #6b5a2a;border-radius:4px;padding:4px;}"));
    diagnosticText_->setVisible(false);
    layout->addWidget(diagnosticText_);
    connect(warningToggle_, &QToolButton::toggled, diagnosticText_, &QWidget::setVisible);

    resultEmptyLabel_ = new QLabel(page);
    resultEmptyLabel_->setWordWrap(true);
    resultEmptyLabel_->setAlignment(Qt::AlignCenter);
    resultEmptyLabel_->setStyleSheet(QStringLiteral("QLabel{color:#8a97a4;padding:24px;}"));
    layout->addWidget(resultEmptyLabel_, 1);

    resultContent_ = new QWidget(page);
    auto* contentLayout = new QVBoxLayout(resultContent_);
    contentLayout->setContentsMargins(0, 0, 0, 0);
    contentLayout->setSpacing(gt::ui::dp(6));

    auto* modeRow = new QHBoxLayout();
    modeRow->setSpacing(gt::ui::dp(6));
    auto* modeLabel = new QLabel(QCoreApplication::translate("CGCS", "数值口径"), resultContent_);
    valueModeCombo_ = new gt::ui::SmartComboBox(resultContent_);
    valueModeCombo_->addItem(QCoreApplication::translate("CGCS", "响应变化量（按工程扰动）"), static_cast<int>(ValueMode::Perturbation));
    valueModeCombo_->addItem(QCoreApplication::translate("CGCS", "相对灵敏度（%/%）"), static_cast<int>(ValueMode::Relative));
    valueModeCombo_->addItem(QCoreApplication::translate("CGCS", "原始梯度 ∂R/∂p（国际单位）"), static_cast<int>(ValueMode::Raw));
    modeRow->addWidget(modeLabel);
    modeRow->addWidget(valueModeCombo_, 1);
    contentLayout->addLayout(modeRow);

    modeHintLabel_ = new QLabel(resultContent_);
    modeHintLabel_->setWordWrap(true);
    modeHintLabel_->setStyleSheet(QStringLiteral("QLabel{color:#8a97a4;}"));
    contentLayout->addWidget(modeHintLabel_);

    auto* focusRow = new QHBoxLayout();
    focusRow->setSpacing(0);
    auto* focusLabel = new QLabel(QCoreApplication::translate("CGCS", "查看方式"), resultContent_);
    focusParameterButton_ = new QPushButton(QCoreApplication::translate("CGCS", "按变化参数"), resultContent_);
    focusResponseButton_ = new QPushButton(QCoreApplication::translate("CGCS", "按目标响应"), resultContent_);
    focusParameterButton_->setToolTip(QCoreApplication::translate("CGCS", "选一个变化参数，看它影响了哪些响应、影响多大。"));
    focusResponseButton_->setToolTip(QCoreApplication::translate("CGCS", "选一个目标响应，看它对哪些参数最敏感。"));
    for (QPushButton* button : {focusParameterButton_, focusResponseButton_}) {
        button->setCheckable(true);
        button->setAutoDefault(false);
        button->setStyleSheet(pickButtonStyle());
    }
    focusCombo_ = new gt::ui::SmartComboBox(resultContent_);
    focusRow->addWidget(focusLabel);
    focusRow->addSpacing(gt::ui::dp(6));
    focusRow->addWidget(focusParameterButton_);
    focusRow->addWidget(focusResponseButton_);
    focusRow->addSpacing(gt::ui::dp(6));
    focusRow->addWidget(focusCombo_, 1);
    contentLayout->addLayout(focusRow);

    resultViewTabs_ = new QTabWidget(resultContent_);
    rankingScroll_ = new QScrollArea(resultViewTabs_);
    rankingScroll_->setWidgetResizable(true);
    rankingScroll_->setFrameShape(QFrame::NoFrame);
    rankingCanvas_ = new GradientRankingCanvas(rankingScroll_);
    rankingScroll_->setWidget(rankingCanvas_);
    resultViewTabs_->addTab(rankingScroll_, QCoreApplication::translate("CGCS", "排序图"));

    resultTable_ = new QTableWidget(resultViewTabs_);
    resultTable_->setEditTriggers(QAbstractItemView::NoEditTriggers);
    resultTable_->setSelectionBehavior(QAbstractItemView::SelectItems);
    resultTable_->setSelectionMode(QAbstractItemView::SingleSelection);
    resultTable_->horizontalHeader()->setSectionsClickable(true);
    resultTable_->verticalHeader()->setSectionsClickable(true);
    resultTable_->horizontalHeader()->setDefaultAlignment(Qt::AlignCenter);
    resultTable_->setWordWrap(false);
    resultViewTabs_->addTab(resultTable_, QCoreApplication::translate("CGCS", "矩阵表"));

    auto* corner = new QWidget(resultViewTabs_);
    auto* cornerLayout = new QHBoxLayout(corner);
    cornerLayout->setContentsMargins(0, 0, 0, gt::ui::dp(2));
    cornerLayout->setSpacing(gt::ui::dp(6));
    copyButton_ = new QPushButton(QCoreApplication::translate("CGCS", "复制表格"), corner);
    copyButton_->setAutoDefault(false);
    copyButton_->setToolTip(QCoreApplication::translate("CGCS", "按当前数值口径复制矩阵，可直接粘贴到 Excel。"));
    exportButton_ = new QPushButton(QCoreApplication::translate("CGCS", "导出 CSV"), corner);
    exportButton_->setAutoDefault(false);
    cornerLayout->addWidget(copyButton_);
    cornerLayout->addWidget(exportButton_);
    resultViewTabs_->setCornerWidget(corner, Qt::TopRightCorner);
    contentLayout->addWidget(resultViewTabs_, 1);

    auto* legend = new QLabel(QCoreApplication::translate("CGCS", "条形颜色与绘图区云图色带一致；悬停条形或表格单元可查看含义说明。"),
                              resultContent_);
    legend->setWordWrap(true);
    legend->setStyleSheet(QStringLiteral("QLabel{color:#6f7d8a;}"));
    contentLayout->addWidget(legend);
    layout->addWidget(resultContent_, 1);

    connect(valueModeCombo_, &QComboBox::currentIndexChanged, this, [this](int) {
        if (!hasResult_) {
            return;
        }
        updateModeHint();
        rebuildFocusCombo();
        rebuildResultTable();
        rebuildRanking();
        emit resultCloudChanged();
    });
    connect(focusParameterButton_, &QPushButton::clicked, this, [this]() {
        const int column = focusKind_ == FocusKind::Parameter ? focusIndex_ : 0;
        setResultFocus(FocusKind::Parameter, column);
    });
    connect(focusResponseButton_, &QPushButton::clicked, this, [this]() {
        const int row = focusKind_ == FocusKind::Response ? focusIndex_ : 0;
        setResultFocus(FocusKind::Response, row);
    });
    connect(focusCombo_, &QComboBox::currentIndexChanged, this, [this](int index) {
        if (index >= 0) {
            setResultFocus(focusKind_, index);
        }
    });
    connect(resultTable_->horizontalHeader(), &QHeaderView::sectionClicked, this, [this](int section) {
        if (section >= 1) {
            setResultFocus(FocusKind::Parameter, section - 1);
        }
    });
    connect(resultTable_->verticalHeader(), &QHeaderView::sectionClicked, this, [this](int section) {
        if (section >= 0) {
            setResultFocus(FocusKind::Response, section);
        }
    });
    connect(resultTable_, &QTableWidget::cellClicked, this, [this](int row, int column) {
        if (column <= 0 || focusKind_ == FocusKind::Response) {
            setResultFocus(FocusKind::Response, row);
        } else {
            setResultFocus(FocusKind::Parameter, column - 1);
        }
    });
    connect(copyButton_, &QPushButton::clicked, this, &GradientAnalysisDialog::copyResultTable);
    connect(exportButton_, &QPushButton::clicked, this, &GradientAnalysisDialog::exportResultCsv);
    return page;
}

void GradientAnalysisDialog::setModel(const gt::model::GuiModel* model) {
    model_ = model;
    pickedParameters_.clear();
    pickedResponses_.clear();
    updateSelectionSummary();
}

void GradientAnalysisDialog::setLoadGroupOptions(const std::vector<LoadGroupOption>& groups) {
    loadGroups_ = groups;
    rebuildLoadGroupTable();
    updateReadiness();
}

void GradientAnalysisDialog::rebuildLoadGroupTable() {
    if (loadGroupTable_ == nullptr) {
        return;
    }
    rebuildingTables_ = true;
    loadGroupTable_->setRowCount(static_cast<int>(loadGroups_.size()));
    for (int row = 0; row < static_cast<int>(loadGroups_.size()); ++row) {
        const LoadGroupOption& group = loadGroups_[static_cast<std::size_t>(row)];
        auto* select = checkItem(true);
        select->setData(kLoadGroupIdRole, group.id);
        loadGroupTable_->setItem(row, 0, select);
        auto* name = readOnlyItem(group.name.trimmed().isEmpty() ? QCoreApplication::translate("CGCS", "荷载组 %1").arg(group.id)
                                                                  : QStringLiteral("%1  %2").arg(group.id).arg(group.name));
        name->setData(kLoadGroupIdRole, group.id);
        loadGroupTable_->setItem(row, 1, name);
        loadGroupTable_->setItem(row, 2, readOnlyItem(QString::number(group.loadCount), Qt::AlignCenter));
        auto* spin = createFactorSpin(loadGroupTable_);
        connect(spin, &QDoubleSpinBox::valueChanged, this, [this](double) {
            updateReadiness();
        });
        loadGroupTable_->setCellWidget(row, 3, spin);
    }
    rebuildingTables_ = false;
    // 按行数定高（最多 4 行，其余滚动），避免被下面两个可伸缩分组挤得只剩一行。
    const int visibleRows = std::clamp(static_cast<int>(loadGroups_.size()), 1, 4);
    int tableHeight = loadGroupTable_->horizontalHeader()->sizeHint().height() + 2 * loadGroupTable_->frameWidth();
    for (int row = 0; row < visibleRows; ++row) {
        tableHeight += row < loadGroupTable_->rowCount() ? loadGroupTable_->rowHeight(row)
                                                         : loadGroupTable_->verticalHeader()->defaultSectionSize();
    }
    loadGroupTable_->setFixedHeight(tableHeight + gt::ui::dp(2));
    loadGroupTable_->setVisible(!loadGroups_.empty());
    if (loadGroupEmptyLabel_ != nullptr) {
        loadGroupEmptyLabel_->setVisible(loadGroups_.empty());
    }
}

void GradientAnalysisDialog::rebuildParameterTable() {
    if (parameterTable_ == nullptr) {
        return;
    }
    rebuildingTables_ = true;
    parameterTable_->clearSelection();
    parameterTable_->setRowCount(static_cast<int>(pickedParameters_.size()));
    for (int row = 0; row < static_cast<int>(pickedParameters_.size()); ++row) {
        const gt::analysis::SensitivityParameter& parameter = pickedParameters_[static_cast<std::size_t>(row)];
        const QString component = componentText(parameter.component);
        parameterTable_->setItem(row, 0, readOnlyItem(parameterKindText(parameter.kind)));
        parameterTable_->setItem(row, 1, readOnlyItem(QString::number(parameter.targetId), Qt::AlignRight | Qt::AlignVCenter));
        parameterTable_->setItem(row, 2, readOnlyItem(component.isEmpty() ? QStringLiteral("—") : component, Qt::AlignCenter));
        parameterTable_->setItem(row,
                                 3,
                                 readOnlyItem(baseValueText(parameter.kind, parameter.baseValue),
                                              Qt::AlignRight | Qt::AlignVCenter));
    }
    rebuildingTables_ = false;
    if (removeParameterButton_ != nullptr) {
        removeParameterButton_->setEnabled(false);
    }
    if (!pickedParameters_.empty()) {
        parameterTable_->scrollToBottom();
    }
}

void GradientAnalysisDialog::rebuildResponseTable() {
    if (responseTable_ == nullptr) {
        return;
    }
    rebuildingTables_ = true;
    responseTable_->clearSelection();
    responseTable_->setRowCount(static_cast<int>(pickedResponses_.size()));
    for (int row = 0; row < static_cast<int>(pickedResponses_.size()); ++row) {
        const gt::analysis::SensitivityResponse& response = pickedResponses_[static_cast<std::size_t>(row)];
        const QString component = componentText(response.component);
        responseTable_->setItem(row, 0, readOnlyItem(responseKindText(response.kind)));
        responseTable_->setItem(row, 1, readOnlyItem(QString::number(response.targetId), Qt::AlignRight | Qt::AlignVCenter));
        responseTable_->setItem(row, 2, readOnlyItem(component.isEmpty() ? QStringLiteral("—") : component, Qt::AlignCenter));
    }
    rebuildingTables_ = false;
    if (removeResponseButton_ != nullptr) {
        removeResponseButton_->setEnabled(false);
    }
    if (!pickedResponses_.empty()) {
        responseTable_->scrollToBottom();
    }
}

std::vector<gt::analysis::FormFindingOptions::LoadGroupFactor>
GradientAnalysisDialog::selectedLoadGroupFactors() const {
    std::vector<gt::analysis::FormFindingOptions::LoadGroupFactor> factors;
    if (loadGroupTable_ == nullptr) {
        return factors;
    }
    for (int row = 0; row < loadGroupTable_->rowCount(); ++row) {
        const QTableWidgetItem* select = loadGroupTable_->item(row, 0);
        if (select == nullptr || select->checkState() != Qt::Checked) {
            continue;
        }
        const int groupId = select->data(kLoadGroupIdRole).toInt();
        const auto* spin = qobject_cast<QDoubleSpinBox*>(loadGroupTable_->cellWidget(row, 3));
        const double factor = spin != nullptr ? spin->value() : 1.0;
        if (groupId > 0 && std::abs(factor) > 1.0e-12) {
            factors.push_back({groupId, factor});
        }
    }
    return factors;
}

std::vector<gt::analysis::SensitivityParameter> GradientAnalysisDialog::selectedParameters() const {
    return pickedParameters_;
}

std::vector<gt::analysis::SensitivityResponse> GradientAnalysisDialog::selectedResponses() const {
    return pickedResponses_;
}

QVector<int> GradientAnalysisDialog::previewLineElementIds() const {
    QVector<int> ids;
    for (const auto& parameter : pickedParameters_) {
        if (isLineParameterKind(parameter.kind) && !ids.contains(parameter.targetId)) {
            ids.push_back(parameter.targetId);
        }
    }
    for (const auto& response : pickedResponses_) {
        if (isLineResponseKind(response.kind) && !ids.contains(response.targetId)) {
            ids.push_back(response.targetId);
        }
    }
    return ids;
}

QVector<int> GradientAnalysisDialog::previewBeamElementIds() const {
    QVector<int> ids;
    for (const auto& parameter : pickedParameters_) {
        if (isBeamParameterKind(parameter.kind) && !ids.contains(parameter.targetId)) {
            ids.push_back(parameter.targetId);
        }
    }
    for (const auto& response : pickedResponses_) {
        if (isBeamResponseKind(response.kind) && !ids.contains(response.targetId)) {
            ids.push_back(response.targetId);
        }
    }
    return ids;
}

QVector<int> GradientAnalysisDialog::previewSubnodeIds() const {
    QVector<int> ids;
    for (const auto& parameter : pickedParameters_) {
        if (isNodeParameterKind(parameter.kind) && !ids.contains(parameter.targetId)) {
            ids.push_back(parameter.targetId);
        }
    }
    for (const auto& response : pickedResponses_) {
        if (isNodeResponseKind(response.kind) && !ids.contains(response.targetId)) {
            ids.push_back(response.targetId);
        }
    }
    return ids;
}

bool GradientAnalysisDialog::appendParameter(const QString& kind, int targetId, const QString& component) {
    if (model_ == nullptr || targetId <= 0) {
        return false;
    }
    const QString k = kind.trimmed();
    const QString c = isNodeParameterKind(k) ? normalizedComponent(component) : QString();
    if (isNodeParameterKind(k) && c.isEmpty()) {
        return false;
    }
    if (isLineParameterKind(k)) {
        const gt::model::Element* element = model_->findElement(targetId);
        if (element == nullptr || !gt::model::isLineElement(*element)) {
            return false;
        }
        if (parameterFamily(k) == ParameterFamily::InitialStrain && element->analysisType != 1) {
            return false;
        }
    } else if (isBeamParameterKind(k)) {
        if (model_->findBeamElement(targetId) == nullptr) {
            return false;
        }
    } else if (isNodeParameterKind(k)) {
        if (model_->findSubnode(targetId) == nullptr) {
            return false;
        }
        if (isSupportCoordinateKind(k) && !isSupportSubnode(*model_, targetId)) {
            return false;
        }
    } else {
        return false;
    }
    const auto duplicate = std::find_if(pickedParameters_.begin(),
                                        pickedParameters_.end(),
                                        [&](const gt::analysis::SensitivityParameter& existing) {
                                            return existing.kind.compare(k, Qt::CaseInsensitive) == 0
                                                   && existing.targetId == targetId
                                                   && existing.component.compare(c, Qt::CaseInsensitive) == 0;
                                        });
    if (duplicate == pickedParameters_.end()) {
        pickedParameters_.push_back({k, targetId, c, parameterBaseValue(k, targetId, c)});
    }
    return true;
}

bool GradientAnalysisDialog::appendResponse(const QString& kind, int targetId, const QString& component) {
    if (model_ == nullptr || targetId <= 0) {
        return false;
    }
    const QString k = kind.trimmed();
    const QString c = isNodeResponseKind(k) ? normalizedComponent(component) : QString();
    if (isNodeResponseKind(k)) {
        if (c.isEmpty() || model_->findSubnode(targetId) == nullptr) {
            return false;
        }
    } else if (isLineResponseKind(k)) {
        const gt::model::Element* element = model_->findElement(targetId);
        if (element == nullptr || !gt::model::isLineElement(*element)) {
            return false;
        }
    } else if (isBeamResponseKind(k)) {
        if (model_->findBeamElement(targetId) == nullptr) {
            return false;
        }
    } else {
        return false;
    }
    const auto duplicate = std::find_if(pickedResponses_.begin(),
                                        pickedResponses_.end(),
                                        [&](const gt::analysis::SensitivityResponse& existing) {
                                            return existing.kind.compare(k, Qt::CaseInsensitive) == 0
                                                   && existing.targetId == targetId
                                                   && existing.component.compare(c, Qt::CaseInsensitive) == 0;
                                        });
    if (duplicate == pickedResponses_.end()) {
        pickedResponses_.push_back({k, targetId, c});
    }
    return true;
}

bool GradientAnalysisDialog::addPickedParameter(const QString& kind, int targetId, const QString& component) {
    return addPickedParameters(kind, QVector<int>{targetId}, component) > 0;
}

bool GradientAnalysisDialog::addPickedResponse(const QString& kind, int targetId, const QString& component) {
    return addPickedResponses(kind, QVector<int>{targetId}, component) > 0;
}

int GradientAnalysisDialog::addPickedParameters(const QString& kind,
                                                const QVector<int>& targetIds,
                                                const QString& component) {
    const std::size_t before = pickedParameters_.size();
    const QStringList components = expandComponents(isNodeParameterKind(kind), component);
    int accepted = 0;
    for (int targetId : targetIds) {
        bool any = false;
        for (const QString& c : components) {
            any = appendParameter(kind, targetId, c) || any;
        }
        if (any) {
            ++accepted;
        }
    }
    if (pickedParameters_.size() != before) {
        updateSelectionSummary();
    }
    return accepted;
}

int GradientAnalysisDialog::addPickedResponses(const QString& kind,
                                               const QVector<int>& targetIds,
                                               const QString& component) {
    const std::size_t before = pickedResponses_.size();
    const QStringList components = expandComponents(isNodeResponseKind(kind), component);
    int accepted = 0;
    for (int targetId : targetIds) {
        bool any = false;
        for (const QString& c : components) {
            any = appendResponse(kind, targetId, c) || any;
        }
        if (any) {
            ++accepted;
        }
    }
    if (pickedResponses_.size() != before) {
        updateSelectionSummary();
    }
    return accepted;
}

void GradientAnalysisDialog::clearPickedSelections() {
    pickedParameters_.clear();
    pickedResponses_.clear();
    updateSelectionSummary();
}

void GradientAnalysisDialog::restoreSelections(const std::vector<gt::analysis::SensitivityParameter>& parameters,
                                               const std::vector<gt::analysis::SensitivityResponse>& responses) {
    for (const auto& parameter : parameters) {
        appendParameter(parameter.kind, parameter.targetId, parameter.component);
    }
    for (const auto& response : responses) {
        appendResponse(response.kind, response.targetId, response.component);
    }
    updateSelectionSummary();
}

void GradientAnalysisDialog::removeSelectedRows(bool parameterTable) {
    QTableWidget* table = parameterTable ? parameterTable_ : responseTable_;
    if (table == nullptr || table->selectionModel() == nullptr) {
        return;
    }
    std::vector<int> rows;
    for (const QModelIndex& index : table->selectionModel()->selectedRows()) {
        rows.push_back(index.row());
    }
    if (rows.empty()) {
        return;
    }
    std::sort(rows.begin(), rows.end(), std::greater<int>());
    rows.erase(std::unique(rows.begin(), rows.end()), rows.end());
    for (int row : rows) {
        if (parameterTable && row < static_cast<int>(pickedParameters_.size())) {
            pickedParameters_.erase(pickedParameters_.begin() + row);
        } else if (!parameterTable && row < static_cast<int>(pickedResponses_.size())) {
            pickedResponses_.erase(pickedResponses_.begin() + row);
        }
    }
    updateSelectionSummary();
}

void GradientAnalysisDialog::emitPickedFocus(bool parameterTable) {
    QTableWidget* table = parameterTable ? parameterTable_ : responseTable_;
    if (table == nullptr || table->selectionModel() == nullptr) {
        return;
    }
    QVector<int> lineIds;
    QVector<int> beamIds;
    QVector<int> subnodeIds;
    for (const QModelIndex& index : table->selectionModel()->selectedRows()) {
        const int row = index.row();
        if (parameterTable && row < static_cast<int>(pickedParameters_.size())) {
            const auto& parameter = pickedParameters_[static_cast<std::size_t>(row)];
            if (isLineParameterKind(parameter.kind)) {
                lineIds.push_back(parameter.targetId);
            } else if (isBeamParameterKind(parameter.kind)) {
                beamIds.push_back(parameter.targetId);
            } else if (isNodeParameterKind(parameter.kind)) {
                subnodeIds.push_back(parameter.targetId);
            }
        } else if (!parameterTable && row < static_cast<int>(pickedResponses_.size())) {
            const auto& response = pickedResponses_[static_cast<std::size_t>(row)];
            if (isLineResponseKind(response.kind)) {
                lineIds.push_back(response.targetId);
            } else if (isBeamResponseKind(response.kind)) {
                beamIds.push_back(response.targetId);
            } else if (isNodeResponseKind(response.kind)) {
                subnodeIds.push_back(response.targetId);
            }
        }
    }
    if (!lineIds.isEmpty() || !beamIds.isEmpty() || !subnodeIds.isEmpty()) {
        emit pickedItemsFocused(lineIds, beamIds, subnodeIds);
    }
}

void GradientAnalysisDialog::updateSelectionSummary() {
    rebuildParameterTable();
    rebuildResponseTable();
    const int parameterCount = static_cast<int>(pickedParameters_.size());
    const int responseCount = static_cast<int>(pickedResponses_.size());
    if (parameterGroup_ != nullptr) {
        parameterGroup_->setTitle(QCoreApplication::translate("CGCS", "变化参数（%1）").arg(parameterCount));
    }
    if (responseGroup_ != nullptr) {
        responseGroup_->setTitle(QCoreApplication::translate("CGCS", "目标响应（%1）").arg(responseCount));
    }
    if (clearParameterButton_ != nullptr) {
        clearParameterButton_->setEnabled(parameterCount > 0);
    }
    if (clearResponseButton_ != nullptr) {
        clearResponseButton_->setEnabled(responseCount > 0);
    }
    updateReadiness();
    if (!isResultPageActive()) {
        emit selectionsChanged();
    }
}

void GradientAnalysisDialog::updateReadiness() {
    if (computeButton_ == nullptr || running_) {
        return;
    }
    const int loadCount = static_cast<int>(selectedLoadGroupFactors().size());
    const int parameterCount = static_cast<int>(pickedParameters_.size());
    const int responseCount = static_cast<int>(pickedResponses_.size());
    QString reason;
    if (loadGroups_.empty()) {
        reason = QStringLiteral("模型中没有荷载组，无法计算。");
    } else if (loadCount == 0) {
        reason = QStringLiteral("请至少勾选一个荷载组（系数不为 0）。");
    } else if (parameterCount == 0) {
        reason = QStringLiteral("请拾取至少一个变化参数。");
    } else if (responseCount == 0) {
        reason = QStringLiteral("请拾取至少一个目标响应。");
    }
    computeButton_->setEnabled(reason.isEmpty());
    if (reason.isEmpty()) {
        setStatusText(statusLabel_,
                      QCoreApplication::translate("CGCS", "就绪：%1 个荷载组，%2 个变化参数 × %3 个目标响应。")
                          .arg(loadCount)
                          .arg(parameterCount)
                          .arg(responseCount),
                      kStatusReadyColor);
    } else {
        setStatusText(statusLabel_, reason, kStatusInfoColor);
    }
}

void GradientAnalysisDialog::updateComponentVisibility() {
    if (parameterComponentCombo_ != nullptr && parameterKindCombo_ != nullptr) {
        parameterComponentCombo_->setVisible(isNodeParameterKind(parameterKindCombo_->currentData().toString()));
    }
    if (responseComponentCombo_ != nullptr && responseKindCombo_ != nullptr) {
        responseComponentCombo_->setVisible(isNodeResponseKind(responseKindCombo_->currentData().toString()));
    }
}

void GradientAnalysisDialog::startPick(bool parameter) {
    if (running_) {
        stopPick(false);
        return;
    }
    pickActive_ = true;
    pickingParameter_ = parameter;
    {
        const QSignalBlocker parameterBlocker(pickParameterButton_);
        const QSignalBlocker responseBlocker(pickResponseButton_);
        pickParameterButton_->setChecked(parameter);
        pickResponseButton_->setChecked(!parameter);
    }
    pickParameterButton_->setText(parameter ? QCoreApplication::translate("CGCS", "停止拾取") : QCoreApplication::translate("CGCS", "拾取"));
    pickResponseButton_->setText(parameter ? QCoreApplication::translate("CGCS", "拾取") : QCoreApplication::translate("CGCS", "停止拾取"));
    updatePickBanner();

    const QComboBox* kindCombo = parameter ? parameterKindCombo_ : responseKindCombo_;
    const QComboBox* componentCombo = parameter ? parameterComponentCombo_ : responseComponentCombo_;
    const QString kind = kindCombo->currentData().toString();
    const bool usesComponent = parameter ? isNodeParameterKind(kind) : isNodeResponseKind(kind);
    const QString component = usesComponent ? componentCombo->currentData().toString() : QString();
    if (parameter) {
        emit pickParameterRequested(kind, component);
    } else {
        emit pickResponseRequested(kind, component);
    }
}

void GradientAnalysisDialog::stopPick(bool notify) {
    const bool wasActive = pickActive_;
    pickActive_ = false;
    if (pickParameterButton_ != nullptr && pickResponseButton_ != nullptr) {
        const QSignalBlocker parameterBlocker(pickParameterButton_);
        const QSignalBlocker responseBlocker(pickResponseButton_);
        pickParameterButton_->setChecked(false);
        pickResponseButton_->setChecked(false);
        pickParameterButton_->setText(QCoreApplication::translate("CGCS", "拾取"));
        pickResponseButton_->setText(QCoreApplication::translate("CGCS", "拾取"));
    }
    updatePickBanner();
    if (notify && wasActive) {
        emit stopPickRequested();
    }
}

void GradientAnalysisDialog::setPickActive(bool active) {
    if (!active) {
        stopPick(false);
    }
}

void GradientAnalysisDialog::updatePickBanner() {
    if (pickBanner_ == nullptr) {
        return;
    }
    if (!pickActive_) {
        pickBanner_->setVisible(false);
        return;
    }
    const QComboBox* kindCombo = pickingParameter_ ? parameterKindCombo_ : responseKindCombo_;
    const QComboBox* componentCombo = pickingParameter_ ? parameterComponentCombo_ : responseComponentCombo_;
    const QString kind = kindCombo->currentData().toString();
    const bool nodeTarget = pickingParameter_ ? isNodeParameterKind(kind) : isNodeResponseKind(kind);
    QString what = kindCombo->currentText().toHtmlEscaped();
    if (nodeTarget) {
        what += QStringLiteral(" · %1").arg(componentCombo->currentText().toHtmlEscaped());
    }
    pickBanner_->setText(QCoreApplication::translate("CGCS", "<b>正在拾取%1：</b>%2<br>在绘图区单击%3，或拖动框选批量加入；按 Esc 或点「停止拾取」结束。")
                             .arg(pickingParameter_ ? QCoreApplication::translate("CGCS", "变化参数") : QCoreApplication::translate("CGCS", "目标响应"))
                             .arg(what)
                             .arg(nodeTarget ? QCoreApplication::translate("CGCS", "节点") : QCoreApplication::translate("CGCS", "单元")));
    pickBanner_->setVisible(true);
}

bool GradientAnalysisDialog::isResultPageActive() const {
    return pageTabs_ != nullptr && resultPage_ != nullptr && pageTabs_->currentWidget() == resultPage_;
}

void GradientAnalysisDialog::keyPressEvent(QKeyEvent* event) {
    if (event != nullptr && event->key() == Qt::Key_Escape && pickActive_) {
        stopPick(true);
        event->accept();
        return;
    }
    QDialog::keyPressEvent(event);
}

void GradientAnalysisDialog::setRunning(bool running, const QString& message) {
    running_ = running;
    if (running) {
        stopPick(true);
    }
    if (pickParameterButton_ != nullptr) {
        pickParameterButton_->setEnabled(!running);
    }
    if (pickResponseButton_ != nullptr) {
        pickResponseButton_->setEnabled(!running);
    }
    if (running) {
        computeButton_->setEnabled(false);
        setStatusText(statusLabel_, message.isEmpty() ? QCoreApplication::translate("CGCS", "正在计算…") : message, kStatusInfoColor);
    } else {
        updateReadiness();
    }
    if (exportButton_ != nullptr) {
        exportButton_->setEnabled(!running && hasResult_);
    }
    if (copyButton_ != nullptr) {
        copyButton_->setEnabled(!running && hasResult_);
    }
}

void GradientAnalysisDialog::setResult(const gt::analysis::SensitivityResult& result, const QString& loadCaseName) {
    result_ = result;
    resultLoadCaseName_ = loadCaseName;
    const int rows = result.responseSensitivity.rows();
    const int cols = result.responseSensitivity.cols();
    hasResult_ = result.success && rows > 0 && cols > 0
                 && rows == static_cast<int>(result.responses.size())
                 && cols == static_cast<int>(result.parameters.size());
    // 单个响应、多个参数时直接看“这个响应对谁敏感”更有用。
    focusKind_ = rows == 1 && cols > 1 ? FocusKind::Response : FocusKind::Parameter;
    focusIndex_ = 0;
    rebuildResultViews();

    if (hasResult_) {
        setStatusText(statusLabel_,
                      QCoreApplication::translate("CGCS", "计算完成：%1 个目标响应 × %2 个变化参数。").arg(rows).arg(cols),
                      kStatusReadyColor);
    } else {
        setStatusText(statusLabel_, QCoreApplication::translate("CGCS", "灵敏度计算未成功，请查看结果页提示。"), kStatusErrorColor);
    }
    if (hasResult_ || !result.warnings.empty()) {
        if (!isResultPageActive()) {
            pageTabs_->setCurrentWidget(resultPage_);
            return; // currentChanged 已发出 resultCloudChanged。
        }
    }
    if (isResultPageActive()) {
        emit resultCloudChanged();
    }
}

void GradientAnalysisDialog::setFailure(const QString& message) {
    // 保留上一次有效结果（摘要中写明了它对应的工况），只在状态栏报告本次失败。
    setStatusText(statusLabel_, message, kStatusErrorColor);
}

void GradientAnalysisDialog::rebuildResultViews() {
    const bool hasDiagnostics = !result_.warnings.empty() || !result_.parameters.empty();
    if (resultEmptyLabel_ != nullptr) {
        resultEmptyLabel_->setVisible(!hasResult_);
        resultEmptyLabel_->setText(
            hasDiagnostics
                ? QCoreApplication::translate("CGCS", "本次计算没有得到有效的灵敏度矩阵。\n请查看上方提示，调整荷载工况或选择后重新计算。")
                : QCoreApplication::translate("CGCS", "尚无计算结果。\n请在「分析设置」页勾选荷载工况、拾取变化参数和目标响应，然后点击「计算灵敏度」。"));
    }
    if (resultContent_ != nullptr) {
        resultContent_->setVisible(hasResult_);
    }
    rebuildResultSummary();
    if (hasResult_) {
        updateModeHint();
        rebuildFocusCombo();
        rebuildResultTable();
        rebuildRanking();
    }
    if (exportButton_ != nullptr) {
        exportButton_->setEnabled(hasResult_ && !running_);
    }
    if (copyButton_ != nullptr) {
        copyButton_->setEnabled(hasResult_ && !running_);
    }
    if (pageTabs_ != nullptr && resultPage_ != nullptr) {
        pageTabs_->setTabText(pageTabs_->indexOf(resultPage_),
                              hasResult_ ? QCoreApplication::translate("CGCS", "② 计算结果（%1×%2）")
                                               .arg(result_.responseSensitivity.rows())
                                               .arg(result_.responseSensitivity.cols())
                                         : QCoreApplication::translate("CGCS", "② 计算结果"));
    }
}

void GradientAnalysisDialog::rebuildResultSummary() {
    if (resultSummaryLabel_ == nullptr) {
        return;
    }
    const bool show = hasResult_ || !result_.warnings.empty() || !result_.parameters.empty();
    resultSummaryLabel_->setVisible(show);
    if (show) {
        QString html = QCoreApplication::translate("CGCS", "<b>荷载工况</b>&nbsp;&nbsp;%1<br><b>规模</b>&nbsp;&nbsp;%2 个目标响应 × %3 个变化参数")
                           .arg(resultLoadCaseName_.isEmpty() ? QStringLiteral("—") : resultLoadCaseName_.toHtmlEscaped())
                           .arg(static_cast<int>(result_.responses.size()))
                           .arg(static_cast<int>(result_.parameters.size()));
        QStringList details;
        if (!result_.linearSolveMethod.isEmpty()) {
            details << QCoreApplication::translate("CGCS", "线性求解 %1").arg(result_.linearSolveMethod.toHtmlEscaped());
        }
        if (result_.baseResidualNorm > 0.0) {
            details << QCoreApplication::translate("CGCS", "基准残差 %1").arg(formatNumber(result_.baseResidualNorm, 3));
        }
        if (result_.unknownNumber > 0) {
            details << QCoreApplication::translate("CGCS", "未知量 %1").arg(result_.unknownNumber);
        }
        if (!details.isEmpty()) {
            html += QStringLiteral("<br><span style=\"color:#8a97a4\">%1</span>")
                        .arg(details.join(QStringLiteral("&nbsp;&nbsp;·&nbsp;&nbsp;")));
        }
        if (!result_.success) {
            html += QStringLiteral("<br><span style=\"color:#ef8a80\">灵敏度计算未成功。</span>");
        }
        resultSummaryLabel_->setText(html);
    }

    QStringList warnings;
    for (const QString& warning : result_.warnings) {
        warnings << warning;
    }
    const bool hasWarnings = !warnings.isEmpty();
    const bool expand = hasWarnings && !result_.success;
    warningToggle_->setVisible(hasWarnings);
    warningToggle_->setText(QCoreApplication::translate("CGCS", "⚠ %1 条计算提示（点击展开/收起）").arg(warnings.size()));
    diagnosticText_->setPlainText(warnings.join(QLatin1Char('\n')));
    {
        const QSignalBlocker blocker(warningToggle_);
        warningToggle_->setChecked(expand);
    }
    diagnosticText_->setVisible(expand);
}

GradientAnalysisDialog::ValueMode GradientAnalysisDialog::valueMode() const {
    if (valueModeCombo_ == nullptr) {
        return ValueMode::Perturbation;
    }
    return static_cast<ValueMode>(valueModeCombo_->currentData().toInt());
}

void GradientAnalysisDialog::updateModeHint() {
    if (modeHintLabel_ == nullptr) {
        return;
    }
    switch (valueMode()) {
    case ValueMode::Perturbation:
        modeHintLabel_->setText(QStringLiteral("每个参数施加一个工程扰动后响应的线性化变化量：EA / EI / GJ 增加 1%，"
                                               "初应变增加 1×10⁻⁴，坐标沿所选方向移动 1 mm。位移单位 mm，轴力单位 kN。"));
        break;
    case ValueMode::Relative:
        modeHintLabel_->setText(QStringLiteral("(∂R/∂p)·p₀/R₀：参数增加 1% 时响应变化的百分数，无量纲，可跨参数、跨响应比较。"
                                               "坐标参数和基准值接近 0 的响应不适用，显示为 —。"));
        break;
    case ValueMode::Raw:
        modeHintLabel_->setText(QStringLiteral("∂响应/∂参数，国际单位（位移 m、力 N、EA N、EI/GJ N·m²、坐标 m）。"
                                               "不同类型参数量纲不同，不宜直接比较大小，矩阵表也不着色。"));
        break;
    }
}

void GradientAnalysisDialog::rebuildFocusCombo() {
    if (focusCombo_ == nullptr) {
        return;
    }
    {
        const QSignalBlocker blocker(focusCombo_);
        focusCombo_->clear();
        if (focusKind_ == FocusKind::Parameter) {
            for (int column = 0; column < static_cast<int>(result_.parameters.size()); ++column) {
                QString text = parameterLabel(result_.parameters[static_cast<std::size_t>(column)]);
                if (valueMode() == ValueMode::Perturbation) {
                    text += QStringLiteral("（%1）").arg(perturbationText(column));
                }
                focusCombo_->addItem(text);
            }
        } else {
            for (const auto& response : result_.responses) {
                focusCombo_->addItem(responseLabel(response));
            }
        }
        focusCombo_->setCurrentIndex(std::clamp(focusIndex_, 0, std::max(0, focusCombo_->count() - 1)));
    }
    const QSignalBlocker parameterBlocker(focusParameterButton_);
    const QSignalBlocker responseBlocker(focusResponseButton_);
    focusParameterButton_->setChecked(focusKind_ == FocusKind::Parameter);
    focusResponseButton_->setChecked(focusKind_ == FocusKind::Response);
}

void GradientAnalysisDialog::setResultFocus(FocusKind kind, int index, bool syncTable) {
    if (!hasResult_) {
        return;
    }
    const int count = kind == FocusKind::Parameter ? result_.responseSensitivity.cols()
                                                   : result_.responseSensitivity.rows();
    if (count <= 0) {
        return;
    }
    const bool kindChanged = kind != focusKind_;
    focusKind_ = kind;
    focusIndex_ = std::clamp(index, 0, count - 1);
    if (kindChanged) {
        rebuildFocusCombo();
    } else {
        const QSignalBlocker blocker(focusCombo_);
        focusCombo_->setCurrentIndex(focusIndex_);
        const QSignalBlocker parameterBlocker(focusParameterButton_);
        const QSignalBlocker responseBlocker(focusResponseButton_);
        focusParameterButton_->setChecked(focusKind_ == FocusKind::Parameter);
        focusResponseButton_->setChecked(focusKind_ == FocusKind::Response);
    }
    if (syncTable) {
        applyTableFocusSelection();
    }
    rebuildRanking();
    emit resultCloudChanged();
}

double GradientAnalysisDialog::parameterNominalValue(int column) const {
    if (column < 0 || column >= static_cast<int>(result_.parameters.size())) {
        return kNaN;
    }
    if (column < result_.parameterValues.size() && std::isfinite(result_.parameterValues(column))) {
        return result_.parameterValues(column);
    }
    return result_.parameters[static_cast<std::size_t>(column)].baseValue;
}

double GradientAnalysisDialog::perturbationDelta(int column) const {
    if (column < 0 || column >= static_cast<int>(result_.parameters.size())) {
        return kNaN;
    }
    switch (parameterFamily(result_.parameters[static_cast<std::size_t>(column)].kind)) {
    case ParameterFamily::Stiffness: {
        const double nominal = parameterNominalValue(column);
        return std::isfinite(nominal) && std::abs(nominal) > 0.0 ? kStiffnessPerturbationRatio * std::abs(nominal)
                                                                 : kNaN;
    }
    case ParameterFamily::InitialStrain:
        return kInitialStrainPerturbation;
    case ParameterFamily::Coordinate:
        return kCoordinatePerturbationMeters;
    case ParameterFamily::Unknown:
        break;
    }
    return kNaN;
}

QString GradientAnalysisDialog::perturbationText(int column) const {
    if (column < 0 || column >= static_cast<int>(result_.parameters.size())) {
        return QString();
    }
    return perturbationShortText(result_.parameters[static_cast<std::size_t>(column)]);
}

double GradientAnalysisDialog::displayValue(int row, int column) const {
    return displayValue(row, column, valueMode());
}

double GradientAnalysisDialog::displayValue(int row, int column, ValueMode mode) const {
    if (!hasResult_ || row < 0 || column < 0 || row >= result_.responseSensitivity.rows()
        || column >= result_.responseSensitivity.cols()) {
        return kNaN;
    }
    const double raw = result_.responseSensitivity(row, column);
    if (!std::isfinite(raw)) {
        return kNaN;
    }
    const ResponseFamily family = responseFamily(result_.responses[static_cast<std::size_t>(row)].kind);
    switch (mode) {
    case ValueMode::Raw:
        return raw;
    case ValueMode::Perturbation: {
        const double delta = perturbationDelta(column);
        return std::isfinite(delta) ? raw * delta * responseDisplayScale(family) : kNaN;
    }
    case ValueMode::Relative: {
        if (isNodeParameterKind(result_.parameters[static_cast<std::size_t>(column)].kind)) {
            return kNaN;
        }
        const double nominal = parameterNominalValue(column);
        const double base = row < result_.baseResponses.size() ? result_.baseResponses(row) : kNaN;
        const double floor = family == ResponseFamily::Displacement ? kRelativeDisplacementFloorMeters
                                                                    : kRelativeForceFloorNewtons;
        if (!std::isfinite(nominal) || !std::isfinite(base) || std::abs(base) < floor) {
            return kNaN;
        }
        return raw * nominal / base;
    }
    }
    return kNaN;
}

QString GradientAnalysisDialog::displayUnit(int row, int column) const {
    if (row < 0 || row >= static_cast<int>(result_.responses.size())) {
        return QString();
    }
    const ResponseFamily family = responseFamily(result_.responses[static_cast<std::size_t>(row)].kind);
    switch (valueMode()) {
    case ValueMode::Perturbation:
        return responseDisplayUnit(family);
    case ValueMode::Raw:
        return column >= 0 && column < static_cast<int>(result_.parameters.size())
                   ? rawUnit(family, result_.parameters[static_cast<std::size_t>(column)].kind)
                   : responseSiUnit(family);
    case ValueMode::Relative:
        break;
    }
    return QString();
}

QString GradientAnalysisDialog::formatDisplayValue(int row, int column, bool withUnit) const {
    const double value = displayValue(row, column);
    QString text = formatNumber(value, 4);
    if (withUnit && std::isfinite(value)) {
        const QString unit = displayUnit(row, column);
        if (!unit.isEmpty()) {
            text += QStringLiteral(" ") + unit;
        }
    }
    return text;
}

QString GradientAnalysisDialog::cellToolTip(int row, int column) const {
    if (row < 0 || column < 0 || row >= static_cast<int>(result_.responses.size())
        || column >= static_cast<int>(result_.parameters.size())) {
        return QString();
    }
    const auto& parameter = result_.parameters[static_cast<std::size_t>(column)];
    const auto& response = result_.responses[static_cast<std::size_t>(row)];
    const ResponseFamily family = responseFamily(response.kind);
    const QString parameterText = parameterLabel(parameter);
    const QString responseText = responseLabel(response);
    QStringList lines;
    const double perturbation = displayValue(row, column, ValueMode::Perturbation);
    if (std::isfinite(perturbation)) {
        lines << QCoreApplication::translate("CGCS", "若「%1」%2，「%3」约变化 %4 %5（线性估计）")
                     .arg(parameterText, perturbationVerb(parameter), responseText, formatNumber(perturbation, 4),
                          responseDisplayUnit(family));
    }
    const double relative = displayValue(row, column, ValueMode::Relative);
    if (std::isfinite(relative)) {
        lines << QCoreApplication::translate("CGCS", "相对灵敏度 %1：参数 +1% → 响应 %2%")
                     .arg(formatNumber(relative, 4))
                     .arg(relative >= 0.0 ? QStringLiteral("+") + formatNumber(relative, 3) : formatNumber(relative, 3));
    }
    lines << QCoreApplication::translate("CGCS", "原始梯度 ∂R/∂p = %1 %2")
                 .arg(formatNumber(result_.responseSensitivity(row, column), 6), rawUnit(family, parameter.kind));
    if (row < result_.baseResponses.size()) {
        lines << QCoreApplication::translate("CGCS", "响应基准值 %1 %2")
                     .arg(formatNumber(result_.baseResponses(row) * responseDisplayScale(family), 5),
                          responseDisplayUnit(family));
    }
    return lines.join(QLatin1Char('\n'));
}

void GradientAnalysisDialog::rebuildResultTable() {
    if (resultTable_ == nullptr) {
        return;
    }
    const int rows = result_.responseSensitivity.rows();
    const int cols = result_.responseSensitivity.cols();
    const ValueMode mode = valueMode();
    const QSignalBlocker blocker(resultTable_);
    resultTable_->clear();
    resultTable_->setRowCount(rows);
    resultTable_->setColumnCount(cols + 1);

    QStringList horizontalHeaders;
    horizontalHeaders << QStringLiteral("基准值");
    for (int column = 0; column < cols; ++column) {
        QString header = parameterLabel(result_.parameters[static_cast<std::size_t>(column)]);
        if (mode == ValueMode::Perturbation) {
            header += QStringLiteral("\n%1").arg(perturbationText(column));
        }
        horizontalHeaders << header;
    }
    resultTable_->setHorizontalHeaderLabels(horizontalHeaders);

    QStringList verticalHeaders;
    for (int row = 0; row < rows; ++row) {
        QString header = responseLabel(result_.responses[static_cast<std::size_t>(row)]);
        if (mode == ValueMode::Perturbation) {
            header += QStringLiteral(" [%1]").arg(displayUnit(row, 0));
        }
        verticalHeaders << header;
    }
    resultTable_->setVerticalHeaderLabels(verticalHeaders);

    const QColor lightText(240, 244, 248);
    for (int row = 0; row < rows; ++row) {
        const ResponseFamily family = responseFamily(result_.responses[static_cast<std::size_t>(row)].kind);
        const double base = row < result_.baseResponses.size() ? result_.baseResponses(row) : kNaN;
        auto* baseItem = readOnlyItem(std::isfinite(base)
                                          ? QStringLiteral("%1 %2")
                                                .arg(formatNumber(base * responseDisplayScale(family), 4),
                                                     responseDisplayUnit(family))
                                          : QStringLiteral("—"),
                                      Qt::AlignRight | Qt::AlignVCenter);
        baseItem->setForeground(QColor(138, 151, 164));
        baseItem->setToolTip(QCoreApplication::translate("CGCS", "所选荷载工况下该响应的基准值"));
        resultTable_->setItem(row, 0, baseItem);

        double rowMaxAbs = 0.0;
        for (int column = 0; column < cols; ++column) {
            const double value = displayValue(row, column, mode);
            if (std::isfinite(value)) {
                rowMaxAbs = std::max(rowMaxAbs, std::abs(value));
            }
        }
        for (int column = 0; column < cols; ++column) {
            const double value = displayValue(row, column, mode);
            auto* item = readOnlyItem(formatNumber(value, 4), Qt::AlignRight | Qt::AlignVCenter);
            if (mode != ValueMode::Raw && std::isfinite(value) && rowMaxAbs > 0.0) {
                item->setBackground(heatColor(value / rowMaxAbs));
                item->setForeground(lightText);
            } else if (!std::isfinite(value)) {
                item->setForeground(QColor(92, 104, 115));
            }
            item->setToolTip(cellToolTip(row, column));
            resultTable_->setItem(row, column + 1, item);
        }
    }

    resultTable_->resizeColumnsToContents();
    for (int column = 0; column <= cols; ++column) {
        resultTable_->setColumnWidth(column,
                                     std::clamp(resultTable_->columnWidth(column), gt::ui::dp(64), gt::ui::dp(150)));
    }
    applyTableFocusSelection();
}

void GradientAnalysisDialog::applyTableFocusSelection() {
    if (resultTable_ == nullptr || !hasResult_ || resultTable_->model() == nullptr
        || resultTable_->selectionModel() == nullptr) {
        return;
    }
    const int rows = resultTable_->rowCount();
    const int cols = resultTable_->columnCount();
    if (rows <= 0 || cols <= 1) {
        return;
    }
    QAbstractItemModel* model = resultTable_->model();
    QModelIndex topLeft;
    QModelIndex bottomRight;
    if (focusKind_ == FocusKind::Parameter) {
        const int column = std::clamp(focusIndex_ + 1, 1, cols - 1);
        topLeft = model->index(0, column);
        bottomRight = model->index(rows - 1, column);
    } else {
        const int row = std::clamp(focusIndex_, 0, rows - 1);
        topLeft = model->index(row, 0);
        bottomRight = model->index(row, cols - 1);
    }
    resultTable_->selectionModel()->select(QItemSelection(topLeft, bottomRight), QItemSelectionModel::ClearAndSelect);
    resultTable_->selectionModel()->setCurrentIndex(topLeft, QItemSelectionModel::NoUpdate);
    // 按参数查看时只横向滚到该列，保持当前纵向位置。
    const int visibleRow = std::max(0, resultTable_->rowAt(0));
    resultTable_->scrollTo(focusKind_ == FocusKind::Parameter ? model->index(visibleRow, topLeft.column()) : topLeft);
}

std::vector<GradientAnalysisDialog::RankGroupData> GradientAnalysisDialog::rankingGroups() const {
    std::vector<RankGroupData> groups;
    if (!hasResult_) {
        return groups;
    }
    const ValueMode mode = valueMode();
    const int rows = result_.responseSensitivity.rows();
    const int cols = result_.responseSensitivity.cols();
    auto unitSuffix = [](const QString& unit) {
        return unit.isEmpty() ? QString() : QStringLiteral(" · %1").arg(unit);
    };

    if (focusKind_ == FocusKind::Parameter) {
        const int column = std::clamp(focusIndex_, 0, cols - 1);
        std::map<int, RankGroupData> byFamily;
        for (int row = 0; row < rows; ++row) {
            const double value = displayValue(row, column, mode);
            if (!std::isfinite(value)) {
                continue;
            }
            const ResponseFamily family = responseFamily(result_.responses[static_cast<std::size_t>(row)].kind);
            RankGroupData& group = byFamily[static_cast<int>(family)];
            if (group.title.isEmpty()) {
                const QString familyText = family == ResponseFamily::Displacement
                                               ? QStringLiteral("位移响应")
                                               : (family == ResponseFamily::Force ? QStringLiteral("轴力响应")
                                                                                  : QStringLiteral("其他响应"));
                const QString unit = mode == ValueMode::Relative ? QStringLiteral("无量纲") : displayUnit(row, column);
                group.title = familyText + unitSuffix(unit);
            }
            group.items.push_back({responseLabel(result_.responses[static_cast<std::size_t>(row)]),
                                   value,
                                   formatDisplayValue(row, column, true),
                                   cellToolTip(row, column)});
        }
        const int skipped = rows - std::accumulate(byFamily.begin(), byFamily.end(), 0, [](int sum, const auto& entry) {
                                return sum + static_cast<int>(entry.second.items.size());
                            });
        for (auto& entry : byFamily) {
            groups.push_back(std::move(entry.second));
        }
        if (skipped > 0 && !groups.empty()) {
            groups.back().note = mode == ValueMode::Relative
                                     ? QCoreApplication::translate("CGCS", "另有 %1 个响应基准值接近 0 或参数为坐标，不适用相对灵敏度。").arg(skipped)
                                     : QCoreApplication::translate("CGCS", "另有 %1 个响应没有有效数值。").arg(skipped);
        }
    } else {
        const int row = std::clamp(focusIndex_, 0, rows - 1);
        std::map<QString, RankGroupData> byUnit;
        int skipped = 0;
        for (int column = 0; column < cols; ++column) {
            const double value = displayValue(row, column, mode);
            if (!std::isfinite(value)) {
                ++skipped;
                continue;
            }
            const QString unit = displayUnit(row, column);
            const QString key = mode == ValueMode::Raw ? unit : QString();
            RankGroupData& group = byUnit[key];
            if (group.title.isEmpty()) {
                group.title = mode == ValueMode::Raw
                                  ? QStringLiteral("∂R/∂p") + unitSuffix(unit)
                                  : QStringLiteral("各变化参数")
                                        + unitSuffix(mode == ValueMode::Relative ? QStringLiteral("无量纲") : unit);
            }
            QString label = parameterLabel(result_.parameters[static_cast<std::size_t>(column)]);
            if (mode == ValueMode::Perturbation) {
                label += QStringLiteral(" %1").arg(perturbationText(column));
            }
            group.items.push_back({label, value, formatDisplayValue(row, column, true), cellToolTip(row, column)});
        }
        for (auto& entry : byUnit) {
            groups.push_back(std::move(entry.second));
        }
        if (skipped > 0) {
            if (groups.empty()) {
                groups.push_back(RankGroupData{});
                groups.back().title = QCoreApplication::translate("CGCS", "各变化参数");
            }
            groups.back().note = mode == ValueMode::Relative
                                     ? QCoreApplication::translate("CGCS", "另有 %1 个参数不适用相对灵敏度（坐标参数或响应基准值接近 0）。").arg(skipped)
                                     : QCoreApplication::translate("CGCS", "另有 %1 个参数没有有效数值。").arg(skipped);
        }
    }

    for (RankGroupData& group : groups) {
        std::stable_sort(group.items.begin(), group.items.end(), [](const auto& a, const auto& b) {
            return std::abs(a.value) > std::abs(b.value);
        });
        group.totalCount = static_cast<int>(group.items.size());
        group.maxAbs = 0.0;
        for (const auto& item : group.items) {
            group.maxAbs = std::max(group.maxAbs, std::abs(item.value));
        }
        if (static_cast<int>(group.items.size()) > kRankingMaxItemsPerGroup) {
            group.items.resize(static_cast<std::size_t>(kRankingMaxItemsPerGroup));
        }
    }
    return groups;
}

void GradientAnalysisDialog::rebuildRanking() {
    if (rankingCanvas_ == nullptr) {
        return;
    }
    if (!hasResult_) {
        rankingCanvas_->setContent(QString(), {}, QStringLiteral("尚无结果。"));
        return;
    }
    const ValueMode mode = valueMode();
    QString caption;
    if (focusKind_ == FocusKind::Parameter) {
        const int column = std::clamp(focusIndex_, 0, static_cast<int>(result_.responseSensitivity.cols()) - 1);
        const auto& parameter = result_.parameters[static_cast<std::size_t>(column)];
        const QString name = parameterLabel(parameter);
        if (mode == ValueMode::Perturbation) {
            caption = QCoreApplication::translate("CGCS", "「%1」%2 时各目标响应的变化").arg(name, perturbationVerb(parameter));
        } else if (mode == ValueMode::Relative) {
            caption = QCoreApplication::translate("CGCS", "「%1」增加 1% 时各目标响应变化的百分数").arg(name);
        } else {
            caption = QCoreApplication::translate("CGCS", "各目标响应对「%1」的偏导数").arg(name);
        }
    } else {
        const int row = std::clamp(focusIndex_, 0, static_cast<int>(result_.responseSensitivity.rows()) - 1);
        const QString name = responseLabel(result_.responses[static_cast<std::size_t>(row)]);
        if (mode == ValueMode::Perturbation) {
            caption = QCoreApplication::translate("CGCS", "各参数扰动引起的「%1」变化（按影响大小排序）").arg(name);
        } else if (mode == ValueMode::Relative) {
            caption = QCoreApplication::translate("CGCS", "「%1」对各参数的相对灵敏度（按影响大小排序）").arg(name);
        } else {
            caption = QCoreApplication::translate("CGCS", "「%1」对各参数的偏导数").arg(name);
        }
    }
    rankingCanvas_->setContent(caption, rankingGroups(), QStringLiteral("当前口径下没有可显示的数值。"));
}

GradientAnalysisDialog::ViewportCloud GradientAnalysisDialog::currentCloud() const {
    ViewportCloud cloud;
    if (!hasResult_) {
        return cloud;
    }
    const ValueMode mode = valueMode();
    const int rows = result_.responseSensitivity.rows();
    const int cols = result_.responseSensitivity.cols();
    auto merge = [](std::unordered_map<int, double>& values,
                    std::unordered_map<int, QString>& texts,
                    int id,
                    double value,
                    const QString& text) {
        const auto it = values.find(id);
        if (it == values.end() || std::abs(value) > std::abs(it->second)) {
            values[id] = value;
        }
        QString& label = texts[id];
        label = label.isEmpty() ? text : label + QStringLiteral("  ") + text;
    };
    // 标注点若与数值标签重合，就并入该标签，避免两段文字叠在同一位置。
    auto addMarker = [&cloud](CloudMarker marker) {
        auto prepend = [&marker](std::unordered_map<int, QString>& texts, int id) {
            const auto it = texts.find(id);
            if (id > 0 && it != texts.end()) {
                it->second = marker.text + QStringLiteral("  ") + it->second;
                return true;
            }
            return false;
        };
        if (prepend(cloud.subnodeTexts, marker.subnodeId) || prepend(cloud.lineElementTexts, marker.lineElementId)
            || prepend(cloud.beamElementTexts, marker.beamElementId)) {
            return;
        }
        cloud.markers.push_back(std::move(marker));
    };

    if (focusKind_ == FocusKind::Parameter) {
        const int column = std::clamp(focusIndex_, 0, cols - 1);
        const auto& parameter = result_.parameters[static_cast<std::size_t>(column)];
        cloud.title = QCoreApplication::translate("CGCS", "灵敏度云图：%1").arg(parameterLabel(parameter));
        if (mode == ValueMode::Perturbation) {
            cloud.title += QStringLiteral("（%1）").arg(perturbationText(column));
        }
        for (int row = 0; row < rows; ++row) {
            const double value = displayValue(row, column, mode);
            if (!std::isfinite(value)) {
                continue;
            }
            const auto& response = result_.responses[static_cast<std::size_t>(row)];
            const QString valueText = formatNumber(value, 3);
            if (isNodeResponseKind(response.kind)) {
                const QString component = componentText(response.component);
                merge(cloud.subnodeValues,
                      cloud.subnodeTexts,
                      response.targetId,
                      value,
                      component.isEmpty() ? valueText : component + QStringLiteral(" ") + valueText);
                cloud.nodalMaxAbs = std::max(cloud.nodalMaxAbs, std::abs(value));
            } else if (isBeamResponseKind(response.kind)) {
                merge(cloud.beamElementValues, cloud.beamElementTexts, response.targetId, value, valueText);
                cloud.elementMaxAbs = std::max(cloud.elementMaxAbs, std::abs(value));
            } else if (isLineResponseKind(response.kind)) {
                merge(cloud.lineElementValues, cloud.lineElementTexts, response.targetId, value, valueText);
                cloud.elementMaxAbs = std::max(cloud.elementMaxAbs, std::abs(value));
            }
        }
        switch (mode) {
        case ValueMode::Perturbation:
            cloud.nodalLabel = QCoreApplication::translate("CGCS", "位移变化 (mm)");
            cloud.elementLabel = QCoreApplication::translate("CGCS", "轴力变化 (kN)");
            break;
        case ValueMode::Relative:
            cloud.nodalLabel = QCoreApplication::translate("CGCS", "位移相对灵敏度");
            cloud.elementLabel = QCoreApplication::translate("CGCS", "轴力相对灵敏度");
            break;
        case ValueMode::Raw:
            cloud.nodalLabel = QCoreApplication::translate("CGCS", "∂位移/∂p (%1)").arg(rawUnit(ResponseFamily::Displacement, parameter.kind));
            cloud.elementLabel = QCoreApplication::translate("CGCS", "∂轴力/∂p (%1)").arg(rawUnit(ResponseFamily::Force, parameter.kind));
            break;
        }
        CloudMarker marker;
        marker.text = QStringLiteral("◆ %1").arg(parameterKindTag(parameter));
        if (mode == ValueMode::Perturbation) {
            marker.text += QStringLiteral(" %1").arg(perturbationText(column));
        }
        if (isLineParameterKind(parameter.kind)) {
            marker.lineElementId = parameter.targetId;
        } else if (isBeamParameterKind(parameter.kind)) {
            marker.beamElementId = parameter.targetId;
        } else if (isNodeParameterKind(parameter.kind)) {
            marker.subnodeId = parameter.targetId;
        }
        addMarker(std::move(marker));
    } else {
        const int row = std::clamp(focusIndex_, 0, rows - 1);
        const auto& response = result_.responses[static_cast<std::size_t>(row)];
        cloud.title = QCoreApplication::translate("CGCS", "敏感来源：%1").arg(responseLabel(response));
        double sharedMaxAbs = 0.0;
        for (int column = 0; column < cols; ++column) {
            const double value = displayValue(row, column, mode);
            if (!std::isfinite(value)) {
                continue;
            }
            const auto& parameter = result_.parameters[static_cast<std::size_t>(column)];
            const QString text = QStringLiteral("%1 %2").arg(parameterKindTag(parameter), formatNumber(value, 3));
            if (isNodeParameterKind(parameter.kind)) {
                merge(cloud.subnodeValues, cloud.subnodeTexts, parameter.targetId, value, text);
                cloud.nodalMaxAbs = std::max(cloud.nodalMaxAbs, std::abs(value));
            } else if (isBeamParameterKind(parameter.kind)) {
                merge(cloud.beamElementValues, cloud.beamElementTexts, parameter.targetId, value, text);
                cloud.elementMaxAbs = std::max(cloud.elementMaxAbs, std::abs(value));
            } else if (isLineParameterKind(parameter.kind)) {
                merge(cloud.lineElementValues, cloud.lineElementTexts, parameter.targetId, value, text);
                cloud.elementMaxAbs = std::max(cloud.elementMaxAbs, std::abs(value));
            } else {
                continue;
            }
            sharedMaxAbs = std::max(sharedMaxAbs, std::abs(value));
        }
        // 工程扰动/相对口径下所有参数同量纲，节点和单元共用一个色标才可比。
        if (mode != ValueMode::Raw) {
            cloud.nodalMaxAbs = sharedMaxAbs;
            cloud.elementMaxAbs = sharedMaxAbs;
        }
        const QString unit = displayUnit(row, 0);
        switch (mode) {
        case ValueMode::Perturbation:
            cloud.nodalLabel = cloud.elementLabel = QCoreApplication::translate("CGCS", "响应变化 (%1)").arg(unit);
            break;
        case ValueMode::Relative:
            cloud.nodalLabel = cloud.elementLabel = QCoreApplication::translate("CGCS", "相对灵敏度");
            break;
        case ValueMode::Raw:
            cloud.nodalLabel = cloud.elementLabel = QStringLiteral("∂R/∂p");
            break;
        }
        CloudMarker marker;
        marker.text = QStringLiteral("◎ 目标响应");
        if (isNodeResponseKind(response.kind)) {
            marker.subnodeId = response.targetId;
            marker.text += QStringLiteral(" %1").arg(componentText(response.component));
        } else if (isBeamResponseKind(response.kind)) {
            marker.beamElementId = response.targetId;
        } else if (isLineResponseKind(response.kind)) {
            marker.lineElementId = response.targetId;
        }
        addMarker(std::move(marker));
    }
    cloud.valid = !cloud.subnodeValues.empty() || !cloud.lineElementValues.empty() || !cloud.beamElementValues.empty();
    return cloud;
}

QString GradientAnalysisDialog::parameterLabel(const gt::analysis::SensitivityParameter& parameter) {
    QString text = QStringLiteral("%1 #%2").arg(parameterKindText(parameter.kind)).arg(parameter.targetId);
    const QString component = componentText(parameter.component);
    if (!component.isEmpty()) {
        text += QStringLiteral(" %1").arg(component);
    }
    return text;
}

QString GradientAnalysisDialog::responseLabel(const gt::analysis::SensitivityResponse& response) {
    QString text = QStringLiteral("%1 #%2").arg(responseKindText(response.kind)).arg(response.targetId);
    const QString component = componentText(response.component);
    if (!component.isEmpty()) {
        text += QStringLiteral(" %1").arg(component);
    }
    return text;
}

double GradientAnalysisDialog::parameterBaseValue(const QString& kind, int targetId, const QString& component) const {
    if (model_ == nullptr) {
        return kNaN;
    }
    const QString k = canonicalKind(kind);
    if (k == QStringLiteral("lineea") || k == QStringLiteral("line_axial_rigidity")) {
        const gt::model::Element* element = model_->findElement(targetId);
        return element != nullptr ? element->elasticModulus * element->area : kNaN;
    }
    if (k == QStringLiteral("lineinitialstrain") || k == QStringLiteral("line_initial_strain")) {
        const gt::model::Element* element = model_->findElement(targetId);
        if (element == nullptr) {
            return kNaN;
        }
        const double currentLength = model_->sequenceLengthPrecise(element->subnodeIds);
        return gt::model::initialStrainFromRestLength(currentLength, element->restLength);
    }
    if (isBeamParameterKind(k)) {
        const gt::model::BeamElement* beam = model_->findBeamElement(targetId);
        if (beam == nullptr) {
            return kNaN;
        }
        if (k == QStringLiteral("beamea")) return beam->elasticModulus * beam->area;
        if (k == QStringLiteral("beameiy")) return beam->elasticModulus * beam->inertiaY;
        if (k == QStringLiteral("beameiz")) return beam->elasticModulus * beam->inertiaZ;
        return beam->torsionConstant * beam->elasticModulus / (2.0 * (1.0 + beam->poissonRatio));
    }
    const int comp = componentIndex(component);
    const gt::model::Subnode* subnode = model_->findSubnode(targetId);
    if (subnode != nullptr && comp >= 0) {
        return subnode->preciseLocalCoord(comp);
    }
    return kNaN;
}

void GradientAnalysisDialog::exportResultCsv() {
    if (!hasResult_) {
        return;
    }
    const QString filePath = QFileDialog::getSaveFileName(this,
                                                          QCoreApplication::translate("CGCS", "导出灵敏度矩阵 CSV"),
                                                          QStringLiteral("sensitivity_matrix.csv"),
                                                          QStringLiteral("CSV (*.csv)"));
    if (filePath.isEmpty()) {
        return;
    }
    QFile file(filePath);
    if (!file.open(QIODevice::WriteOnly | QIODevice::Truncate | QIODevice::Text)) {
        setStatusText(statusLabel_, QCoreApplication::translate("CGCS", "无法写入 CSV 文件：%1").arg(filePath), kStatusErrorColor);
        return;
    }
    const ValueMode mode = valueMode();
    const int precision = mode == ValueMode::Raw ? 16 : 10;
    QTextStream stream(&file);
    stream.setEncoding(QStringConverter::Utf8);
    // Excel 依赖 BOM 识别 UTF-8，否则中文表头会乱码。
    stream.setGenerateByteOrderMark(true);
    stream << "load_case," << csvQuote(resultLoadCaseName_) << '\n';
    stream << "value_mode," << csvQuote(valueModeCombo_->currentText()) << '\n';
    stream << "linear_solve_method," << csvQuote(result_.linearSolveMethod) << '\n';
    stream << "response,unit,base_value,base_unit";
    for (int column = 0; column < static_cast<int>(result_.parameters.size()); ++column) {
        QString header = parameterLabel(result_.parameters[static_cast<std::size_t>(column)]);
        if (mode == ValueMode::Perturbation) {
            header += QStringLiteral(" (%1)").arg(perturbationText(column));
        }
        stream << ',' << csvQuote(header);
    }
    stream << '\n';
    for (int row = 0; row < result_.responseSensitivity.rows(); ++row) {
        const auto& response = result_.responses[static_cast<std::size_t>(row)];
        const ResponseFamily family = responseFamily(response.kind);
        const QString unit = mode == ValueMode::Raw
                                 ? QStringLiteral("SI (%1/parameter)").arg(responseSiUnit(family))
                                 : displayUnit(row, 0);
        const double base = row < result_.baseResponses.size() ? result_.baseResponses(row) : kNaN;
        stream << csvQuote(responseLabel(response)) << ',' << csvQuote(unit) << ','
               << (std::isfinite(base) ? QString::number(base * responseDisplayScale(family), 'g', precision) : QString())
               << ',' << csvQuote(responseDisplayUnit(family));
        for (int column = 0; column < result_.responseSensitivity.cols(); ++column) {
            const double value = displayValue(row, column, mode);
            stream << ',' << (std::isfinite(value) ? QString::number(value, 'g', precision) : QString());
        }
        stream << '\n';
    }
    stream.flush();
    setStatusText(statusLabel_, QCoreApplication::translate("CGCS", "已导出：%1").arg(filePath), kStatusReadyColor);
}

void GradientAnalysisDialog::copyResultTable() {
    if (!hasResult_ || resultTable_ == nullptr) {
        return;
    }
    QStringList lines;
    QStringList header;
    header << QStringLiteral("响应") << QStringLiteral("基准值");
    for (int column = 0; column < static_cast<int>(result_.parameters.size()); ++column) {
        QString text = parameterLabel(result_.parameters[static_cast<std::size_t>(column)]);
        if (valueMode() == ValueMode::Perturbation) {
            text += QStringLiteral(" (%1)").arg(perturbationText(column));
        }
        header << text;
    }
    lines << header.join(QLatin1Char('\t'));
    for (int row = 0; row < result_.responseSensitivity.rows(); ++row) {
        const auto& response = result_.responses[static_cast<std::size_t>(row)];
        const ResponseFamily family = responseFamily(response.kind);
        const QString unit = displayUnit(row, 0);
        QStringList cells;
        cells << (unit.isEmpty() || valueMode() == ValueMode::Raw ? responseLabel(response)
                                                                  : QStringLiteral("%1 [%2]").arg(responseLabel(response), unit));
        const double base = row < result_.baseResponses.size() ? result_.baseResponses(row) : kNaN;
        cells << (std::isfinite(base) ? QStringLiteral("%1 %2")
                                            .arg(QString::number(base * responseDisplayScale(family), 'g', 8),
                                                 responseDisplayUnit(family))
                                      : QString());
        for (int column = 0; column < result_.responseSensitivity.cols(); ++column) {
            const double value = displayValue(row, column);
            cells << (std::isfinite(value) ? QString::number(value, 'g', 8) : QString());
        }
        lines << cells.join(QLatin1Char('\t'));
    }
    if (QClipboard* clipboard = QGuiApplication::clipboard()) {
        clipboard->setText(lines.join(QLatin1Char('\n')));
        setStatusText(statusLabel_, QCoreApplication::translate("CGCS", "矩阵已复制到剪贴板，可直接粘贴到 Excel。"), kStatusReadyColor);
    }
}
