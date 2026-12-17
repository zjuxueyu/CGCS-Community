#include <QCoreApplication>
#include "templates/StringTrussTemplateService.h"

#include "templates/TemplateMemberGroups.h"

#include <QJsonArray>
#include <QStringList>
#include <QVector3D>

#include <algorithm>
#include <array>
#include <cmath>
#include <set>
#include <utility>
#include <vector>

namespace gt::templates {
namespace {

using Vec3 = gt::math::Vector3;

constexpr double kMinPositive = 1.0e-9;

QJsonArray idsToJson(const std::vector<int>& ids) {
    QJsonArray array;
    for (int id : ids) {
        array.push_back(id);
    }
    return array;
}

double jsonDouble(const QJsonObject& object,
                  const QString& primaryKey,
                  double fallback,
                  std::initializer_list<QString> aliases = {}) {
    auto readValue = [fallback](const QJsonValue& value) {
        if (value.isDouble()) {
            return value.toDouble(fallback);
        }
        if (value.isString()) {
            bool ok = false;
            const double parsed = value.toString().trimmed().toDouble(&ok);
            if (ok) {
                return parsed;
            }
        }
        return fallback;
    };
    if (object.contains(primaryKey)) {
        return readValue(object.value(primaryKey));
    }
    for (const QString& alias : aliases) {
        if (object.contains(alias)) {
            return readValue(object.value(alias));
        }
    }
    return fallback;
}

int jsonInt(const QJsonObject& object,
            const QString& primaryKey,
            int fallback,
            std::initializer_list<QString> aliases = {}) {
    const double value = jsonDouble(object, primaryKey, static_cast<double>(fallback), aliases);
    return std::isfinite(value) ? static_cast<int>(std::llround(value)) : fallback;
}

bool jsonBool(const QJsonObject& object,
              const QString& primaryKey,
              bool fallback,
              std::initializer_list<QString> aliases = {}) {
    if (object.contains(primaryKey)) {
        return object.value(primaryKey).toBool(fallback);
    }
    for (const QString& alias : aliases) {
        if (object.contains(alias)) {
            return object.value(alias).toBool(fallback);
        }
    }
    return fallback;
}

QString jsonString(const QJsonObject& object,
                   const QString& primaryKey,
                   const QString& fallback,
                   std::initializer_list<QString> aliases = {}) {
    if (object.value(primaryKey).isString()) {
        return object.value(primaryKey).toString();
    }
    for (const QString& alias : aliases) {
        if (object.value(alias).isString()) {
            return object.value(alias).toString();
        }
    }
    return fallback;
}

double positiveOr(double value, double fallback) {
    return value > 0.0 && std::isfinite(value) ? value : fallback;
}

double finiteOr(double value, double fallback) {
    return std::isfinite(value) ? value : fallback;
}

struct StrutUnit {
    int kLeft = 0;
    int kRight = 0;
    double tMid = 0.0;
};

// 对称生成撑杆单元：
// - vertical：竖向直撑杆（kLeft == kRight），按 strutInterval 从两端对称排布；
// - v_shape：面内 V 字型斜撑，上端张开 vStrutSpanPanels 个节间，下端索夹在跨向中点，
//            相邻 V 撑不交叉且关于跨中严格镜像对称，至少保留 1 组 V 撑。
std::vector<StrutUnit> computeStrutUnits(int divisions,
                                         int strutInterval,
                                         bool vShape,
                                         int vStrutSpanPanels) {
    std::vector<StrutUnit> units;
    if (divisions < 2) {
        return units;
    }
    if (!vShape) {
        const int step = std::clamp(strutInterval, 1, divisions);
        std::set<int> stations;
        for (int d = step; 2 * d <= divisions; d += step) {
            if (d > 0 && d < divisions) {
                stations.insert(d);
                stations.insert(divisions - d);
            }
        }
        if (stations.empty()) {
            stations.insert(divisions / 2);
            if (divisions % 2 != 0) {
                stations.insert(divisions / 2 + 1);
            }
        }
        units.reserve(stations.size());
        for (int k : stations) {
            units.push_back({k, k, static_cast<double>(k) / static_cast<double>(divisions)});
        }
        return units;
    }

    const int w = std::clamp(vStrutSpanPanels, 1, divisions);
    const int effStep = std::max(std::clamp(strutInterval, 1, divisions), w);
    std::set<std::pair<int, int>> pairs;

    auto addSymmetricByC2 = [&](int c2) {
        if (c2 != divisions && (divisions - c2) < w) {
            return;
        }
        const int left = (c2 - w) / 2;
        const int right = (c2 + w) / 2;
        if (left >= 0 && right <= divisions && right - left == w) {
            pairs.insert({left, right});
        }
        const int mirrorC2 = 2 * divisions - c2;
        const int mirrorLeft = (mirrorC2 - w) / 2;
        const int mirrorRight = (mirrorC2 + w) / 2;
        if (mirrorLeft >= 0 && mirrorRight <= divisions && mirrorRight - mirrorLeft == w) {
            pairs.insert({mirrorLeft, mirrorRight});
        }
    };

    int firstC2 = 0;
    if (w % 2 == 0) {
        const int minCenter = (divisions >= w + 2) ? (w / 2 + 1) : (w / 2);
        const int firstCenter = std::max(effStep, minCenter);
        firstC2 = 2 * firstCenter;
    } else {
        int firstLeft = (divisions >= w + 2) ? 1 : 0;
        if (effStep > w && divisions >= w + 2) {
            const int candidate = std::max(1, effStep - w / 2);
            if (2 * candidate + w <= divisions) {
                firstLeft = candidate;
            }
        }
        firstC2 = 2 * firstLeft + w;
    }

    for (int c2 = firstC2; c2 <= divisions; c2 += 2 * effStep) {
        addSymmetricByC2(c2);
    }
    if (pairs.empty()) {
        const int left = std::max(0, (divisions - w) / 2);
        const int right = std::min(divisions, left + w);
        pairs.insert({left, right});
    }

    units.reserve(pairs.size());
    for (const auto& [kLeft, kRight] : pairs) {
        units.push_back({kLeft, kRight, 0.5 * static_cast<double>(kLeft + kRight) / static_cast<double>(divisions)});
    }
    return units;
}

// 跨中对称的 Warren 交替方向：偶数跨时左右严格镜像对称，端节间斜腹杆从支座下弦斜向上弦。
bool warrenRising(int bayIndex, int divisions) {
    if (bayIndex < divisions / 2) {
        return (bayIndex % 2) == 0;
    }
    return ((divisions - 1 - bayIndex) % 2) != 0;
}

} // namespace

QString normalizedStringTrussSectionShape(const QString& value) {
    const QString key = value.trimmed().toLower();
    if (key == QStringLiteral("rectangle") || key == QStringLiteral("rect")
        || key == QStringLiteral("box") || key == QStringLiteral("quad")
        || key == QStringLiteral("four_chord") || key.contains(QStringLiteral("矩形"))
        || key.contains(QStringLiteral("四角")) || key.contains(QStringLiteral("方管桁架"))) {
        return QStringLiteral("rectangle");
    }
    if (key == QStringLiteral("upright_triangle") || key == QStringLiteral("upright")
        || key == QStringLiteral("triangle_up") || key == QStringLiteral("positive_triangle")
        || key.contains(QStringLiteral("正三角"))) {
        return QStringLiteral("upright_triangle");
    }
    return QStringLiteral("inverted_triangle");
}

QString normalizedStringTrussCableLayout(const QString& value) {
    const QString key = value.trimmed().toLower();
    if (key == QStringLiteral("double") || key == QStringLiteral("twin")
        || key == QStringLiteral("dual") || key == QStringLiteral("two")
        || key == QStringLiteral("2") || key.contains(QStringLiteral("双索"))) {
        return QStringLiteral("double");
    }
    return QStringLiteral("single");
}

QString normalizedStringTrussStrutStyle(const QString& value) {
    const QString key = value.trimmed().toLower();
    if (key == QStringLiteral("v_shape") || key == QStringLiteral("v")
        || key == QStringLiteral("v_strut") || key == QStringLiteral("v-shape")
        || key == QStringLiteral("inclined") || key == QStringLiteral("w_shape")
        || key.contains(QStringLiteral("v形")) || key.contains(QStringLiteral("v字"))
        || key.contains(QStringLiteral("斜撑"))) {
        return QStringLiteral("v_shape");
    }
    return QStringLiteral("vertical");
}

QString normalizedStringTrussRoofBracingMode(const QString& value) {
    const QString key = value.trimmed().toLower();
    if (key == QStringLiteral("all_bays") || key == QStringLiteral("all")
        || key == QStringLiteral("full") || key.contains(QStringLiteral("全开间"))
        || key.contains(QStringLiteral("全部"))) {
        return QStringLiteral("all_bays");
    }
    if (key == QStringLiteral("none") || key == QStringLiteral("off")
        || key == QStringLiteral("false") || key.contains(QStringLiteral("无"))
        || key.contains(QStringLiteral("不设"))) {
        return QStringLiteral("none");
    }
    return QStringLiteral("end_bays");
}

QString normalizedStringTrussSupportMode(const QString& value) {
    const QString key = value.trimmed().toLower();
    if (key == QStringLiteral("pinned") || key == QStringLiteral("both_pinned")
        || key == QStringLiteral("hinged") || key.contains(QStringLiteral("两端固定铰"))) {
        return QStringLiteral("pinned");
    }
    if (key == QStringLiteral("fixed") || key == QStringLiteral("clamped")
        || key.contains(QStringLiteral("固结")) || key.contains(QStringLiteral("刚接"))) {
        return QStringLiteral("fixed");
    }
    if (key == QStringLiteral("none") || key == QStringLiteral("free")
        || key.contains(QStringLiteral("不设")) || key.contains(QStringLiteral("无"))) {
        return QStringLiteral("none");
    }
    return QStringLiteral("pinned_roller");
}

StringTrussTemplateOptions stringTrussTemplateOptionsFromJson(const QJsonObject& parameters) {
    StringTrussTemplateOptions options;
    options.name = parameters.value(QStringLiteral("name")).toString(options.name).trimmed();
    if (options.name.isEmpty()) {
        options.name = QStringLiteral("String Truss");
    }

    options.sectionShape = normalizedStringTrussSectionShape(
        jsonString(parameters, QStringLiteral("sectionShape"), options.sectionShape,
                   {QStringLiteral("trussType"), QStringLiteral("crossSection"), QStringLiteral("type")}));
    options.cableLayout = normalizedStringTrussCableLayout(
        jsonString(parameters, QStringLiteral("cableLayout"), options.cableLayout,
                   {QStringLiteral("cableMode"), QStringLiteral("cables")}));
    if (parameters.contains(QStringLiteral("cableCount")) && jsonInt(parameters, QStringLiteral("cableCount"), 1) >= 2) {
        options.cableLayout = QStringLiteral("double");
    }

    options.span = jsonDouble(parameters, QStringLiteral("span"), options.span,
                              {QStringLiteral("spanX"), QStringLiteral("length")});
    options.divisions = jsonInt(parameters, QStringLiteral("divisions"), options.divisions,
                                {QStringLiteral("panels"), QStringLiteral("panelCount"), QStringLiteral("divisionsX")});
    options.archRise = jsonDouble(parameters, QStringLiteral("archRise"), options.archRise,
                                  {QStringLiteral("rise"), QStringLiteral("upperRise"), QStringLiteral("f1")});
    options.trussDepth = jsonDouble(parameters, QStringLiteral("trussDepth"), options.trussDepth,
                                    {QStringLiteral("depth"), QStringLiteral("height"), QStringLiteral("trussHeight")});
    options.endTrussDepth = jsonDouble(parameters, QStringLiteral("endTrussDepth"), options.endTrussDepth,
                                       {QStringLiteral("endDepth"), QStringLiteral("endHeight")});
    options.trussWidth = jsonDouble(parameters, QStringLiteral("trussWidth"), options.trussWidth,
                                    {QStringLiteral("width"), QStringLiteral("sectionWidth")});
    options.cableSag = jsonDouble(parameters, QStringLiteral("cableSag"), options.cableSag,
                                  {QStringLiteral("sag"), QStringLiteral("lowerSag"), QStringLiteral("f2")});
    options.supportHeight = jsonDouble(parameters, QStringLiteral("supportHeight"), options.supportHeight,
                                       {QStringLiteral("baseHeight"), QStringLiteral("elevation")});
    options.strutInterval = jsonInt(parameters, QStringLiteral("strutInterval"), options.strutInterval,
                                    {QStringLiteral("strutStep"), QStringLiteral("strutPanelStep")});
    options.strutStyle = normalizedStringTrussStrutStyle(
        jsonString(parameters, QStringLiteral("strutStyle"), options.strutStyle,
                   {QStringLiteral("strutType"), QStringLiteral("strutForm")}));
    options.vStrutSpanPanels = jsonInt(parameters, QStringLiteral("vStrutSpanPanels"), options.vStrutSpanPanels,
                                       {QStringLiteral("vStrutSpan"), QStringLiteral("vSpanPanels")});
    options.includeFrames = jsonBool(parameters, QStringLiteral("includeFrames"), options.includeFrames,
                                     {QStringLiteral("frames")});
    options.includeDiagonals = jsonBool(parameters, QStringLiteral("includeDiagonals"), options.includeDiagonals,
                                        {QStringLiteral("diagonals")});

    options.trussCount = jsonInt(parameters, QStringLiteral("trussCount"), options.trussCount,
                                 {QStringLiteral("count"), QStringLiteral("baysY")});
    options.trussSpacing = jsonDouble(parameters, QStringLiteral("trussSpacing"), options.trussSpacing,
                                      {QStringLiteral("spacing"), QStringLiteral("baySpacing"), QStringLiteral("spacingY")});
    options.includeLongitudinalTies = jsonBool(parameters, QStringLiteral("includeLongitudinalTies"),
                                               options.includeLongitudinalTies,
                                               {QStringLiteral("longitudinalTies"), QStringLiteral("purlins")});
    options.includeLowerTies = jsonBool(parameters, QStringLiteral("includeLowerTies"),
                                        options.includeLowerTies,
                                        {QStringLiteral("lowerTies")});
    if (parameters.contains(QStringLiteral("includeRoofBracing"))
        && !parameters.contains(QStringLiteral("roofBracingMode"))) {
        options.roofBracingMode = jsonBool(parameters, QStringLiteral("includeRoofBracing"), true)
                                      ? QStringLiteral("end_bays")
                                      : QStringLiteral("none");
    } else {
        options.roofBracingMode = normalizedStringTrussRoofBracingMode(
            jsonString(parameters, QStringLiteral("roofBracingMode"), options.roofBracingMode,
                       {QStringLiteral("roofBracing"), QStringLiteral("bracingMode")}));
    }

    options.includeSupports = jsonBool(parameters, QStringLiteral("includeSupports"), options.includeSupports,
                                       {QStringLiteral("supports")});
    options.supportMode = normalizedStringTrussSupportMode(
        jsonString(parameters, QStringLiteral("supportMode"), options.supportMode));

    options.continuousSlidingCable = jsonBool(parameters, QStringLiteral("continuousSlidingCable"),
                                              options.continuousSlidingCable,
                                              {QStringLiteral("slidingCable"), QStringLiteral("continuousCable")});
    options.cableAnalysisType = jsonInt(parameters, QStringLiteral("cableAnalysisType"), options.cableAnalysisType,
                                        {QStringLiteral("analysisType")}) == 0
                                    ? 0
                                    : 1;
    options.cablePrestress = jsonDouble(parameters, QStringLiteral("cablePrestress"), options.cablePrestress,
                                        {QStringLiteral("prestress"), QStringLiteral("initialForce"),
                                         QStringLiteral("cableForce"), QStringLiteral("cableTension")});
    options.cableElasticModulus = jsonDouble(parameters, QStringLiteral("cableE"), options.cableElasticModulus,
                                             {QStringLiteral("cableElasticModulus")});
    options.cableArea = jsonDouble(parameters, QStringLiteral("cableA"), options.cableArea,
                                   {QStringLiteral("cableArea")});
    options.cableDensity = jsonDouble(parameters, QStringLiteral("cableDensity"), options.cableDensity);
    options.cableSectionLibraryKind =
        jsonString(parameters, QStringLiteral("cableSectionLibraryKind"), options.cableSectionLibraryKind,
                   {QStringLiteral("cableSectionKind")}).trimmed().toLower();
    options.cableSectionName = jsonString(parameters, QStringLiteral("cableSectionName"), options.cableSectionName).trimmed();
    options.cableSectionParameters = parameters.value(QStringLiteral("cableSectionParameters")).toObject();

    options.strutElasticModulus = jsonDouble(parameters, QStringLiteral("strutE"), options.strutElasticModulus,
                                             {QStringLiteral("strutElasticModulus")});
    options.strutArea = jsonDouble(parameters, QStringLiteral("strutA"), options.strutArea,
                                   {QStringLiteral("strutArea")});
    options.strutDensity = jsonDouble(parameters, QStringLiteral("strutDensity"), options.strutDensity);
    options.strutSectionLibraryKind =
        jsonString(parameters, QStringLiteral("strutSectionLibraryKind"), options.strutSectionLibraryKind,
                   {QStringLiteral("strutSectionKind")}).trimmed().toLower();
    options.strutSectionName = jsonString(parameters, QStringLiteral("strutSectionName"), options.strutSectionName).trimmed();
    options.strutSectionParameters = parameters.value(QStringLiteral("strutSectionParameters")).toObject();

    options.chordElasticModulus = jsonDouble(parameters, QStringLiteral("chordE"), options.chordElasticModulus,
                                             {QStringLiteral("chordElasticModulus"), QStringLiteral("E")});
    options.chordArea = jsonDouble(parameters, QStringLiteral("chordA"), options.chordArea,
                                   {QStringLiteral("chordArea"), QStringLiteral("A")});
    options.chordInertiaY = jsonDouble(parameters, QStringLiteral("chordIy"), options.chordInertiaY,
                                       {QStringLiteral("chordInertiaY"), QStringLiteral("Iy")});
    options.chordInertiaZ = jsonDouble(parameters, QStringLiteral("chordIz"), options.chordInertiaZ,
                                       {QStringLiteral("chordInertiaZ"), QStringLiteral("Iz")});
    options.chordTorsionConstant = jsonDouble(parameters, QStringLiteral("chordJ"), options.chordTorsionConstant,
                                              {QStringLiteral("chordTorsionConstant"), QStringLiteral("J")});
    options.chordDensity = jsonDouble(parameters, QStringLiteral("chordDensity"), options.chordDensity,
                                      {QStringLiteral("density")});
    options.chordPoissonRatio = jsonDouble(parameters, QStringLiteral("chordPoissonRatio"), options.chordPoissonRatio,
                                           {QStringLiteral("poissonRatio")});
    options.chordSectionLibraryKind =
        jsonString(parameters, QStringLiteral("chordSectionLibraryKind"), options.chordSectionLibraryKind,
                   {QStringLiteral("chordSectionKind")}).trimmed().toLower();
    options.chordSectionName = jsonString(parameters, QStringLiteral("chordSectionName"), options.chordSectionName).trimmed();
    options.chordSectionParameters = parameters.value(QStringLiteral("chordSectionParameters")).toObject();

    options.webElasticModulus = jsonDouble(parameters, QStringLiteral("webE"), options.webElasticModulus,
                                           {QStringLiteral("webElasticModulus"), QStringLiteral("braceE")});
    options.webArea = jsonDouble(parameters, QStringLiteral("webA"), options.webArea,
                                 {QStringLiteral("webArea"), QStringLiteral("braceA")});
    options.webInertiaY = jsonDouble(parameters, QStringLiteral("webIy"), options.webInertiaY,
                                     {QStringLiteral("webInertiaY"), QStringLiteral("braceIy")});
    options.webInertiaZ = jsonDouble(parameters, QStringLiteral("webIz"), options.webInertiaZ,
                                     {QStringLiteral("webInertiaZ"), QStringLiteral("braceIz")});
    options.webTorsionConstant = jsonDouble(parameters, QStringLiteral("webJ"), options.webTorsionConstant,
                                            {QStringLiteral("webTorsionConstant"), QStringLiteral("braceJ")});
    options.webDensity = jsonDouble(parameters, QStringLiteral("webDensity"), options.webDensity,
                                    {QStringLiteral("braceDensity")});
    options.webPoissonRatio = jsonDouble(parameters, QStringLiteral("webPoissonRatio"), options.webPoissonRatio,
                                         {QStringLiteral("bracePoissonRatio")});
    options.webSectionLibraryKind =
        jsonString(parameters, QStringLiteral("webSectionLibraryKind"), options.webSectionLibraryKind,
                   {QStringLiteral("webSectionKind"), QStringLiteral("braceSectionLibraryKind")}).trimmed().toLower();
    options.webSectionName = jsonString(parameters, QStringLiteral("webSectionName"), options.webSectionName,
                                        {QStringLiteral("braceSectionName")}).trimmed();
    options.webSectionParameters = parameters.contains(QStringLiteral("webSectionParameters"))
                                       ? parameters.value(QStringLiteral("webSectionParameters")).toObject()
                                       : parameters.value(QStringLiteral("braceSectionParameters")).toObject();

    return options;
}

StringTrussTemplateResult createStringTruss(gt::model::GuiModel& model,
                                            const StringTrussTemplateOptions& inputOptions) {
    StringTrussTemplateResult result;
    StringTrussTemplateOptions options = inputOptions;

    if (options.name.trimmed().isEmpty()) {
        options.name = QStringLiteral("String Truss");
    }
    options.sectionShape = normalizedStringTrussSectionShape(options.sectionShape);
    options.cableLayout = normalizedStringTrussCableLayout(options.cableLayout);
    options.strutStyle = normalizedStringTrussStrutStyle(options.strutStyle);
    options.roofBracingMode = normalizedStringTrussRoofBracingMode(options.roofBracingMode);
    options.supportMode = normalizedStringTrussSupportMode(options.supportMode);
    options.cableAnalysisType = options.cableAnalysisType == 0 ? 0 : 1;

    // 倒三角形仅 1 根下弦，采用单下弦索保证横向平衡。
    if (options.sectionShape == QStringLiteral("inverted_triangle")) {
        options.cableLayout = QStringLiteral("single");
    }

    if (!std::isfinite(options.span) || options.span <= 0.1) {
        result.message = QStringLiteral("跨度必须大于 0.1 m。");
        return result;
    }
    if (options.divisions < 2 || options.divisions > 200) {
        result.message = QStringLiteral("跨向节间数必须在 2 到 200 之间。");
        return result;
    }
    if (!std::isfinite(options.trussDepth) || options.trussDepth <= 1.0e-3) {
        result.message = QStringLiteral("桁架截面高度必须大于 0。");
        return result;
    }
    if (!std::isfinite(options.trussWidth) || options.trussWidth <= 1.0e-3) {
        result.message = QStringLiteral("桁架截面宽度必须大于 0。");
        return result;
    }
    options.archRise = finiteOr(options.archRise, 3.0);
    options.cableSag = finiteOr(options.cableSag, 4.0);
    options.supportHeight = finiteOr(options.supportHeight, 0.0);
    if (options.archRise + options.cableSag <= 1.0e-3) {
        result.message = QStringLiteral("上弦起拱矢高与下弦索垂度之和必须大于 0，以保证撑杆长度有效。");
        return result;
    }
    const double midDepth = options.trussDepth;
    const double endDepth = (std::isfinite(options.endTrussDepth) && options.endTrussDepth > 1.0e-3)
                                ? options.endTrussDepth
                                : midDepth;
    options.endTrussDepth = endDepth;

    if (options.trussCount < 1 || options.trussCount > 50) {
        result.message = QStringLiteral("桁架榀数必须在 1 到 50 之间。");
        return result;
    }
    if (options.trussCount > 1 && (!std::isfinite(options.trussSpacing) || options.trussSpacing <= options.trussWidth + 1.0e-3)) {
        result.message = QStringLiteral("多榀布置时，相邻榀中心距必须大于桁架截面宽度。");
        return result;
    }

    options.strutInterval = std::clamp(options.strutInterval, 1, options.divisions);
    options.vStrutSpanPanels = std::clamp(options.vStrutSpanPanels, 1, options.divisions);
    options.cablePrestress = std::max(0.0, finiteOr(options.cablePrestress, 600000.0));
    if (options.cableAnalysisType == 0 && options.cablePrestress <= 0.0) {
        result.message = QStringLiteral("初始力模式（type0）下，下弦索预拉力必须大于 0。");
        return result;
    }

    options.cableElasticModulus = positiveOr(options.cableElasticModulus, 1.95e11);
    options.cableArea = positiveOr(options.cableArea, 2.5e-3);
    options.cableDensity = std::max(0.0, finiteOr(options.cableDensity, 7850.0));

    options.strutElasticModulus = positiveOr(options.strutElasticModulus, 2.06e11);
    options.strutArea = positiveOr(options.strutArea, 4.0e-3);
    options.strutDensity = std::max(0.0, finiteOr(options.strutDensity, 7850.0));

    options.chordElasticModulus = positiveOr(options.chordElasticModulus, 2.06e11);
    options.chordArea = std::max(options.chordArea, kMinPositive);
    options.chordInertiaY = std::max(options.chordInertiaY, kMinPositive);
    options.chordInertiaZ = std::max(options.chordInertiaZ, kMinPositive);
    options.chordTorsionConstant = std::max(options.chordTorsionConstant, kMinPositive);
    options.chordDensity = std::max(0.0, finiteOr(options.chordDensity, 7850.0));
    options.chordPoissonRatio = std::clamp(finiteOr(options.chordPoissonRatio, 0.3), 0.0, 0.49);

    options.webElasticModulus = positiveOr(options.webElasticModulus, 2.06e11);
    options.webArea = std::max(options.webArea, kMinPositive);
    options.webInertiaY = std::max(options.webInertiaY, kMinPositive);
    options.webInertiaZ = std::max(options.webInertiaZ, kMinPositive);
    options.webTorsionConstant = std::max(options.webTorsionConstant, kMinPositive);
    options.webDensity = std::max(0.0, finiteOr(options.webDensity, 7850.0));
    options.webPoissonRatio = std::clamp(finiteOr(options.webPoissonRatio, 0.3), 0.0, 0.49);

    const bool isInverted = options.sectionShape == QStringLiteral("inverted_triangle");
    const bool isUpright = options.sectionShape == QStringLiteral("upright_triangle");
    const bool isRectangle = options.sectionShape == QStringLiteral("rectangle");
    const bool doubleCable = options.cableLayout == QStringLiteral("double") && !isInverted;
    const bool vShapeStruts = options.strutStyle == QStringLiteral("v_shape");
    const std::vector<StrutUnit> strutUnits =
        computeStrutUnits(options.divisions, options.strutInterval, vShapeStruts, options.vStrutSpanPanels);

    const int chordsPerTruss = isRectangle ? 4 : 3;
    const int nodesPerTruss = (options.divisions + 1) * chordsPerTruss
                              + static_cast<int>(strutUnits.size()) * (doubleCable ? 2 : 1) + 2;
    const int bracingBays = (options.trussCount > 1 && options.roofBracingMode != QStringLiteral("none"))
                                ? (options.roofBracingMode == QStringLiteral("all_bays")
                                       ? (options.trussCount - 1)
                                       : std::min(2, options.trussCount - 1))
                                : 0;
    const int estimatedNodes = options.trussCount * nodesPerTruss + bracingBays * options.divisions;
    if (estimatedNodes <= 0 || estimatedNodes > 120000) {
        result.message = QCoreApplication::translate("CGCS", "模板节点规模超出支持上限（约 %1 个节点）。").arg(estimatedNodes);
        return result;
    }

    auto bulkMutation = model.beginBulkMutation();

    QStringList creationErrors;
    auto appendError = [&creationErrors](const QString& message) {
        if (creationErrors.size() < 20) {
            creationErrors.push_back(message);
        }
    };

    auto addNode = [&](const QString& label, const Vec3& point) {
        const QVector3D qpt(static_cast<float>(point.x()),
                            static_cast<float>(point.y()),
                            static_cast<float>(point.z()));
        const int nodeId = model.addSingleNode(label, qpt, 0.0f);
        if (nodeId <= 0) {
            appendError(QCoreApplication::translate("CGCS", "无法创建节点 %1。").arg(label));
            return 0;
        }
        result.nodeIds.push_back(nodeId);
        const gt::model::GeneralizedNode* node = model.findGeneralizedNode(nodeId);
        if (node == nullptr || node->subnodes.empty()) {
            return 0;
        }
        const int subnodeId = node->subnodes.front().id;
        result.subnodeIds.push_back(subnodeId);
        return subnodeId;
    };

    auto positionOf = [&](int subnodeId) -> Vec3 {
        const gt::model::Subnode* subnode = model.findSubnode(subnodeId);
        return subnode != nullptr ? subnode->preciseLocalCoord : Vec3::Zero();
    };

    std::set<std::pair<int, int>> usedEdges;

    auto addBeam = [&](const QString& label,
                       int a,
                       int b,
                       bool isChord,
                       std::vector<int>* ids) {
        if (ids == nullptr || a <= 0 || b <= 0 || a == b) {
            return 0;
        }
        if ((positionOf(b) - positionOf(a)).norm() <= 1.0e-5) {
            return 0;
        }
        if (!usedEdges.insert(std::minmax(a, b)).second) {
            return 0;
        }
        const int id = model.addBeamElement(label,
                                            a,
                                            b,
                                            isChord ? options.chordElasticModulus : options.webElasticModulus,
                                            isChord ? options.chordArea : options.webArea,
                                            isChord ? options.chordInertiaY : options.webInertiaY,
                                            isChord ? options.chordInertiaZ : options.webInertiaZ,
                                            isChord ? options.chordTorsionConstant : options.webTorsionConstant,
                                            isChord ? options.chordDensity : options.webDensity,
                                            isChord ? options.chordPoissonRatio : options.webPoissonRatio,
                                            true);
        if (id > 0) {
            const QString& secKind = isChord ? options.chordSectionLibraryKind : options.webSectionLibraryKind;
            const QString& secName = isChord ? options.chordSectionName : options.webSectionName;
            const QJsonObject& secParams = isChord ? options.chordSectionParameters : options.webSectionParameters;
            if (!secKind.trimmed().isEmpty() || !secName.trimmed().isEmpty() || !secParams.isEmpty()) {
                model.setBeamElementSection(id, secKind, secName, secParams);
            }
            ids->push_back(id);
        } else {
            appendError(QCoreApplication::translate("CGCS", "无法创建梁单元 %1。").arg(label));
        }
        return id;
    };

    const double cableStiffness = options.cableElasticModulus * options.cableArea;
    const double cableRhoOverE = options.cableElasticModulus > 0.0
                                     ? options.cableDensity / options.cableElasticModulus
                                     : 0.0;
    const double strutStiffness = options.strutElasticModulus * options.strutArea;
    const double strutRhoOverE = options.strutElasticModulus > 0.0
                                     ? options.strutDensity / options.strutElasticModulus
                                     : 0.0;

    double maxCableSegmentForce = 0.0;
    int totalCableSegmentCount = 0;

    auto addCableSegment = [&](const QString& label, int a, int b) {
        if (a <= 0 || b <= 0 || a == b) {
            return 0;
        }
        const Vec3 delta = positionOf(b) - positionOf(a);
        const double length = delta.norm();
        if (!(length > 1.0e-5)) {
            return 0;
        }
        if (!usedEdges.insert(std::minmax(a, b)).second) {
            return 0;
        }
        const double horizontal = std::hypot(delta.x(), delta.y());
        const double force = horizontal > kMinPositive
                                 ? options.cablePrestress * length / horizontal
                                 : options.cablePrestress;
        maxCableSegmentForce = std::max(maxCableSegmentForce, force);

        QString error;
        int id = 0;
        if (options.cableAnalysisType == 1) {
            // 弹性原长：L0 = L / (1 + N/EA)，初始状态下轴力即等于 N。
            const double restLength = cableStiffness > 0.0 ? length / (1.0 + force / cableStiffness) : length;
            id = model.addElement(label, a, b, 1, QStringLiteral("Cable"),
                                  cableStiffness, restLength, 0.0, cableRhoOverE, &error);
        } else {
            id = model.addElement(label, a, b, 0, QStringLiteral("Cable"),
                                  cableStiffness, 0.0, force, cableRhoOverE, &error);
        }
        if (id > 0) {
            model.updateElementMaterial(id, options.cableElasticModulus, options.cableArea, options.cableDensity);
            if (!options.cableSectionLibraryKind.trimmed().isEmpty()
                || !options.cableSectionName.trimmed().isEmpty()
                || !options.cableSectionParameters.isEmpty()) {
                model.setLineElementSection(id,
                                            options.cableSectionLibraryKind,
                                            options.cableSectionName,
                                            options.cableSectionParameters);
            }
            result.cableElementIds.push_back(id);
            ++totalCableSegmentCount;
        } else {
            appendError(error.isEmpty() ? QCoreApplication::translate("CGCS", "无法创建拉索单元 %1。").arg(label) : error);
        }
        return id;
    };

    auto addContinuousSlidingCable = [&](const QString& label, const std::vector<int>& chainNodes) {
        if (chainNodes.size() < 2) {
            return 0;
        }
        double totalLength = 0.0;
        for (std::size_t idx = 1; idx < chainNodes.size(); ++idx) {
            const int a = chainNodes[idx - 1];
            const int b = chainNodes[idx];
            if (a <= 0 || b <= 0 || a == b) {
                appendError(QCoreApplication::translate("CGCS", "无法创建滑动连续索 %1：节点序列无效。").arg(label));
                return 0;
            }
            const double segLen = (positionOf(b) - positionOf(a)).norm();
            if (!(segLen > 1.0e-5)) {
                appendError(QCoreApplication::translate("CGCS", "无法创建滑动连续索 %1：存在零长索段。").arg(label));
                return 0;
            }
            if (!usedEdges.insert(std::minmax(a, b)).second) {
                appendError(QCoreApplication::translate("CGCS", "无法创建滑动连续索 %1：索段与已有杆件重合。").arg(label));
                return 0;
            }
            totalLength += segLen;
        }

        const double tension = options.cablePrestress;
        maxCableSegmentForce = std::max(maxCableSegmentForce, tension);

        QString error;
        int id = 0;
        if (options.cableAnalysisType == 1) {
            // 滑动连续索整根拉索轴力统一：L0 = L_total / (1 + T/EA)。
            const double restLength = cableStiffness > 0.0 ? totalLength / (1.0 + tension / cableStiffness) : totalLength;
            id = model.addElement(label, chainNodes, 1, QStringLiteral("Cable"),
                                  cableStiffness, restLength, 0.0, cableRhoOverE, &error);
        } else {
            id = model.addElement(label, chainNodes, 0, QStringLiteral("Cable"),
                                  cableStiffness, 0.0, tension, cableRhoOverE, &error);
        }
        if (id > 0) {
            model.updateElementMaterial(id, options.cableElasticModulus, options.cableArea, options.cableDensity);
            if (!options.cableSectionLibraryKind.trimmed().isEmpty()
                || !options.cableSectionName.trimmed().isEmpty()
                || !options.cableSectionParameters.isEmpty()) {
                model.setLineElementSection(id,
                                            options.cableSectionLibraryKind,
                                            options.cableSectionName,
                                            options.cableSectionParameters);
            }
            result.cableElementIds.push_back(id);
            totalCableSegmentCount += static_cast<int>(chainNodes.size() - 1);
        } else {
            appendError(error.isEmpty() ? QCoreApplication::translate("CGCS", "无法创建滑动连续索 %1。").arg(label) : error);
        }
        return id;
    };

    auto addStrut = [&](const QString& label, int a, int b) {
        if (a <= 0 || b <= 0 || a == b) {
            return 0;
        }
        const double length = (positionOf(b) - positionOf(a)).norm();
        if (!(length > 1.0e-5)) {
            return 0;
        }
        if (!usedEdges.insert(std::minmax(a, b)).second) {
            return 0;
        }
        QString error;
        const int id = model.addElement(label, a, b, 1, QStringLiteral("Strut"),
                                        strutStiffness, length, 0.0, strutRhoOverE, &error);
        if (id > 0) {
            model.updateElementMaterial(id, options.strutElasticModulus, options.strutArea, options.strutDensity);
            if (!options.strutSectionLibraryKind.trimmed().isEmpty()
                || !options.strutSectionName.trimmed().isEmpty()
                || !options.strutSectionParameters.isEmpty()) {
                model.setLineElementSection(id,
                                            options.strutSectionLibraryKind,
                                            options.strutSectionName,
                                            options.strutSectionParameters);
            }
            result.strutElementIds.push_back(id);
        } else {
            appendError(error.isEmpty() ? QCoreApplication::translate("CGCS", "无法创建撑杆单元 %1。").arg(label) : error);
        }
        return id;
    };

    const int n = options.divisions;
    const double halfSpan = 0.5 * options.span;
    const double halfWidth = 0.5 * options.trussWidth;

    auto stationXAtT = [&](double t) {
        return -halfSpan + options.span * t;
    };
    auto parabolaAtT = [&](double t) {
        return 4.0 * t * (1.0 - t);
    };
    auto stationX = [&](int k) {
        return stationXAtT(static_cast<double>(k) / static_cast<double>(n));
    };
    auto parabola = [&](int k) {
        return parabolaAtT(static_cast<double>(k) / static_cast<double>(n));
    };
    auto bottomZ = [&](int k) {
        return options.supportHeight + options.archRise * parabola(k);
    };
    auto topZ = [&](int k) {
        const double depth = endDepth + (midDepth - endDepth) * parabola(k);
        return bottomZ(k) + depth;
    };
    auto cableZAtT = [&](double t) {
        return options.supportHeight - options.cableSag * parabolaAtT(t);
    };

    struct TrussNodes {
        std::vector<int> ul; // 左上弦（倒三角/矩形）
        std::vector<int> ur; // 右上弦（倒三角/矩形）
        std::vector<int> uc; // 中上弦（正三角）
        std::vector<int> ll; // 左下弦（矩形/正三角）
        std::vector<int> lr; // 右下弦（矩形/正三角）
        std::vector<int> lc; // 中下弦（倒三角）
        int leftAnchor = 0;  // 单索时双下弦截面的左端中锚固点
        int rightAnchor = 0; // 单索时双下弦截面的右端中锚固点
    };

    std::vector<TrussNodes> trusses(static_cast<std::size_t>(options.trussCount));

    int upperChordSerial = 1;
    int lowerChordSerial = 1;
    int frameSerial = 1;
    int webSerial = 1;
    int cableSerial = 1;
    int strutSerial = 1;
    int supportSerial = 1;

    for (int m = 0; m < options.trussCount; ++m) {
        const double yc = (static_cast<double>(m) - 0.5 * static_cast<double>(options.trussCount - 1)) * options.trussSpacing;
        const QString prefix = options.trussCount > 1
                                   ? QStringLiteral("%1 T%2").arg(options.name).arg(m + 1)
                                   : options.name;

        TrussNodes& truss = trusses[static_cast<std::size_t>(m)];
        if (isInverted) {
            truss.ul.resize(static_cast<std::size_t>(n + 1), 0);
            truss.ur.resize(static_cast<std::size_t>(n + 1), 0);
            truss.lc.resize(static_cast<std::size_t>(n + 1), 0);
        } else if (isUpright) {
            truss.uc.resize(static_cast<std::size_t>(n + 1), 0);
            truss.ll.resize(static_cast<std::size_t>(n + 1), 0);
            truss.lr.resize(static_cast<std::size_t>(n + 1), 0);
        } else {
            truss.ul.resize(static_cast<std::size_t>(n + 1), 0);
            truss.ur.resize(static_cast<std::size_t>(n + 1), 0);
            truss.ll.resize(static_cast<std::size_t>(n + 1), 0);
            truss.lr.resize(static_cast<std::size_t>(n + 1), 0);
        }

        // 1. 生成上弦空间桁架节点。
        for (int k = 0; k <= n; ++k) {
            const double x = stationX(k);
            const double zBot = bottomZ(k);
            const double zTop = topZ(k);
            if (isInverted) {
                truss.ul[static_cast<std::size_t>(k)] =
                    addNode(QStringLiteral("%1 UL %2").arg(prefix).arg(k), Vec3(x, yc - halfWidth, zTop));
                truss.ur[static_cast<std::size_t>(k)] =
                    addNode(QStringLiteral("%1 UR %2").arg(prefix).arg(k), Vec3(x, yc + halfWidth, zTop));
                truss.lc[static_cast<std::size_t>(k)] =
                    addNode(QStringLiteral("%1 LC %2").arg(prefix).arg(k), Vec3(x, yc, zBot));
            } else if (isUpright) {
                truss.uc[static_cast<std::size_t>(k)] =
                    addNode(QStringLiteral("%1 UC %2").arg(prefix).arg(k), Vec3(x, yc, zTop));
                truss.ll[static_cast<std::size_t>(k)] =
                    addNode(QStringLiteral("%1 LL %2").arg(prefix).arg(k), Vec3(x, yc - halfWidth, zBot));
                truss.lr[static_cast<std::size_t>(k)] =
                    addNode(QStringLiteral("%1 LR %2").arg(prefix).arg(k), Vec3(x, yc + halfWidth, zBot));
            } else {
                truss.ul[static_cast<std::size_t>(k)] =
                    addNode(QStringLiteral("%1 UL %2").arg(prefix).arg(k), Vec3(x, yc - halfWidth, zTop));
                truss.ur[static_cast<std::size_t>(k)] =
                    addNode(QStringLiteral("%1 UR %2").arg(prefix).arg(k), Vec3(x, yc + halfWidth, zTop));
                truss.ll[static_cast<std::size_t>(k)] =
                    addNode(QStringLiteral("%1 LL %2").arg(prefix).arg(k), Vec3(x, yc - halfWidth, zBot));
                truss.lr[static_cast<std::size_t>(k)] =
                    addNode(QStringLiteral("%1 LR %2").arg(prefix).arg(k), Vec3(x, yc + halfWidth, zBot));
            }
        }

        // 双下弦截面配单下弦索时，在两端下弦中点建锚固节点。
        if (!isInverted && !doubleCable) {
            truss.leftAnchor = addNode(QStringLiteral("%1 Anchor L").arg(prefix),
                                       Vec3(stationX(0), yc, bottomZ(0)));
            truss.rightAnchor = addNode(QStringLiteral("%1 Anchor R").arg(prefix),
                                        Vec3(stationX(n), yc, bottomZ(n)));
        }

        // 2. 生成上弦杆与下弦杆。
        for (int k = 0; k < n; ++k) {
            const auto i0 = static_cast<std::size_t>(k);
            const auto i1 = static_cast<std::size_t>(k + 1);
            if (isInverted) {
                addBeam(QStringLiteral("%1 Upper Chord %2").arg(prefix).arg(upperChordSerial++),
                        truss.ul[i0], truss.ul[i1], true, &result.upperChordBeamElementIds);
                addBeam(QStringLiteral("%1 Upper Chord %2").arg(prefix).arg(upperChordSerial++),
                        truss.ur[i0], truss.ur[i1], true, &result.upperChordBeamElementIds);
                addBeam(QStringLiteral("%1 Lower Chord %2").arg(prefix).arg(lowerChordSerial++),
                        truss.lc[i0], truss.lc[i1], true, &result.lowerChordBeamElementIds);
            } else if (isUpright) {
                addBeam(QStringLiteral("%1 Upper Chord %2").arg(prefix).arg(upperChordSerial++),
                        truss.uc[i0], truss.uc[i1], true, &result.upperChordBeamElementIds);
                addBeam(QStringLiteral("%1 Lower Chord %2").arg(prefix).arg(lowerChordSerial++),
                        truss.ll[i0], truss.ll[i1], true, &result.lowerChordBeamElementIds);
                addBeam(QStringLiteral("%1 Lower Chord %2").arg(prefix).arg(lowerChordSerial++),
                        truss.lr[i0], truss.lr[i1], true, &result.lowerChordBeamElementIds);
            } else {
                addBeam(QStringLiteral("%1 Upper Chord %2").arg(prefix).arg(upperChordSerial++),
                        truss.ul[i0], truss.ul[i1], true, &result.upperChordBeamElementIds);
                addBeam(QStringLiteral("%1 Upper Chord %2").arg(prefix).arg(upperChordSerial++),
                        truss.ur[i0], truss.ur[i1], true, &result.upperChordBeamElementIds);
                addBeam(QStringLiteral("%1 Lower Chord %2").arg(prefix).arg(lowerChordSerial++),
                        truss.ll[i0], truss.ll[i1], true, &result.lowerChordBeamElementIds);
                addBeam(QStringLiteral("%1 Lower Chord %2").arg(prefix).arg(lowerChordSerial++),
                        truss.lr[i0], truss.lr[i1], true, &result.lowerChordBeamElementIds);
            }
        }

        // 3. 生成截面横隔框（两端单索锚固横隔必建，以保证拉索锚固传力）。
        for (int k = 0; k <= n; ++k) {
            const auto idx = static_cast<std::size_t>(k);
            const bool isEnd = (k == 0 || k == n);
            const int endAnchor = (k == 0) ? truss.leftAnchor : (k == n ? truss.rightAnchor : 0);
            if (!options.includeFrames && !(isEnd && endAnchor > 0)) {
                continue;
            }
            if (isInverted) {
                addBeam(QStringLiteral("%1 Frame %2").arg(prefix).arg(frameSerial++),
                        truss.ul[idx], truss.ur[idx], false, &result.frameBeamElementIds);
                addBeam(QStringLiteral("%1 Frame %2").arg(prefix).arg(frameSerial++),
                        truss.ul[idx], truss.lc[idx], false, &result.frameBeamElementIds);
                addBeam(QStringLiteral("%1 Frame %2").arg(prefix).arg(frameSerial++),
                        truss.ur[idx], truss.lc[idx], false, &result.frameBeamElementIds);
            } else if (isUpright) {
                if (endAnchor > 0) {
                    // 下弦横杆在锚固点处一分为二，并设竖向传力杆直连上弦。
                    addBeam(QStringLiteral("%1 Frame %2").arg(prefix).arg(frameSerial++),
                            truss.ll[idx], endAnchor, false, &result.frameBeamElementIds);
                    addBeam(QStringLiteral("%1 Frame %2").arg(prefix).arg(frameSerial++),
                            endAnchor, truss.lr[idx], false, &result.frameBeamElementIds);
                    addBeam(QStringLiteral("%1 Frame %2").arg(prefix).arg(frameSerial++),
                            endAnchor, truss.uc[idx], false, &result.frameBeamElementIds);
                } else {
                    addBeam(QStringLiteral("%1 Frame %2").arg(prefix).arg(frameSerial++),
                            truss.ll[idx], truss.lr[idx], false, &result.frameBeamElementIds);
                }
                if (options.includeFrames || isEnd) {
                    addBeam(QStringLiteral("%1 Frame %2").arg(prefix).arg(frameSerial++),
                            truss.ll[idx], truss.uc[idx], false, &result.frameBeamElementIds);
                    addBeam(QStringLiteral("%1 Frame %2").arg(prefix).arg(frameSerial++),
                            truss.lr[idx], truss.uc[idx], false, &result.frameBeamElementIds);
                }
            } else {
                if (endAnchor > 0) {
                    // 端横隔底横杆经锚固点分两段，锚固点斜连两上弦形成稳定端隔。
                    addBeam(QStringLiteral("%1 Frame %2").arg(prefix).arg(frameSerial++),
                            truss.ll[idx], endAnchor, false, &result.frameBeamElementIds);
                    addBeam(QStringLiteral("%1 Frame %2").arg(prefix).arg(frameSerial++),
                            endAnchor, truss.lr[idx], false, &result.frameBeamElementIds);
                    addBeam(QStringLiteral("%1 Frame %2").arg(prefix).arg(frameSerial++),
                            endAnchor, truss.ul[idx], false, &result.frameBeamElementIds);
                    addBeam(QStringLiteral("%1 Frame %2").arg(prefix).arg(frameSerial++),
                            endAnchor, truss.ur[idx], false, &result.frameBeamElementIds);
                } else {
                    addBeam(QStringLiteral("%1 Frame %2").arg(prefix).arg(frameSerial++),
                            truss.ll[idx], truss.lr[idx], false, &result.frameBeamElementIds);
                }
                if (options.includeFrames || isEnd) {
                    addBeam(QStringLiteral("%1 Frame %2").arg(prefix).arg(frameSerial++),
                            truss.ul[idx], truss.ur[idx], false, &result.frameBeamElementIds);
                    addBeam(QStringLiteral("%1 Frame %2").arg(prefix).arg(frameSerial++),
                            truss.ll[idx], truss.ul[idx], false, &result.frameBeamElementIds);
                    addBeam(QStringLiteral("%1 Frame %2").arg(prefix).arg(frameSerial++),
                            truss.lr[idx], truss.ur[idx], false, &result.frameBeamElementIds);
                    if (endAnchor <= 0) {
                        // 矩形截面加一根截面斜撑，防止横截面剪切变形。
                        addBeam(QStringLiteral("%1 Frame %2").arg(prefix).arg(frameSerial++),
                                truss.ll[idx], truss.ur[idx], false, &result.frameBeamElementIds);
                    }
                }
            }
        }

        // 4. 生成侧面及顶/底面 Warren 斜腹杆（跨中对称）。
        if (options.includeDiagonals) {
            auto addFaceDiagonal = [&](const std::vector<int>& chordA,
                                       const std::vector<int>& chordB,
                                       int k,
                                       bool rising) {
                const auto i0 = static_cast<std::size_t>(k);
                const auto i1 = static_cast<std::size_t>(k + 1);
                const int from = rising ? chordA[i0] : chordB[i0];
                const int to = rising ? chordB[i1] : chordA[i1];
                addBeam(QStringLiteral("%1 Web %2").arg(prefix).arg(webSerial++),
                        from, to, false, &result.webBeamElementIds);
            };
            for (int k = 0; k < n; ++k) {
                const bool rising = warrenRising(k, n);
                if (isInverted) {
                    addFaceDiagonal(truss.lc, truss.ul, k, rising);
                    addFaceDiagonal(truss.lc, truss.ur, k, rising);
                    addFaceDiagonal(truss.ul, truss.ur, k, rising);
                } else if (isUpright) {
                    addFaceDiagonal(truss.ll, truss.uc, k, rising);
                    addFaceDiagonal(truss.lr, truss.uc, k, rising);
                    addFaceDiagonal(truss.ll, truss.lr, k, rising);
                } else {
                    addFaceDiagonal(truss.ll, truss.ul, k, rising);
                    addFaceDiagonal(truss.lr, truss.ur, k, rising);
                    addFaceDiagonal(truss.ul, truss.ur, k, rising);
                    addFaceDiagonal(truss.ll, truss.lr, k, rising);
                }
            }
        }

        // 5. 生成下弦拉索与二力杆撑杆（支持竖向直撑杆 / 面内 V 形斜撑、分段普通索 / 滑动连续索）。
        auto emitCableChain = [&](const QString& chainLabelPrefix, const std::vector<int>& cableNodes) {
            if (options.continuousSlidingCable) {
                addContinuousSlidingCable(QStringLiteral("%1 Sliding Cable %2").arg(chainLabelPrefix).arg(cableSerial++),
                                          cableNodes);
            } else {
                for (std::size_t idx = 1; idx < cableNodes.size(); ++idx) {
                    addCableSegment(QStringLiteral("%1 Cable %2").arg(chainLabelPrefix).arg(cableSerial++),
                                    cableNodes[idx - 1], cableNodes[idx]);
                }
            }
        };

        if (!doubleCable) {
            const int startAnchor = isInverted ? truss.lc[0] : truss.leftAnchor;
            const int endAnchor = isInverted ? truss.lc[static_cast<std::size_t>(n)] : truss.rightAnchor;
            std::vector<int> cableNodes;
            cableNodes.reserve(strutUnits.size() + 2);
            cableNodes.push_back(startAnchor);
            for (std::size_t uIdx = 0; uIdx < strutUnits.size(); ++uIdx) {
                const StrutUnit& unit = strutUnits[uIdx];
                const int cabNode = addNode(QStringLiteral("%1 Cable N%2").arg(prefix).arg(uIdx + 1),
                                            Vec3(stationXAtT(unit.tMid), yc, cableZAtT(unit.tMid)));
                cableNodes.push_back(cabNode);
                const auto iL = static_cast<std::size_t>(unit.kLeft);
                const auto iR = static_cast<std::size_t>(unit.kRight);
                if (isInverted) {
                    addStrut(QStringLiteral("%1 Strut %2").arg(prefix).arg(strutSerial++), truss.lc[iL], cabNode);
                    if (vShapeStruts && iR != iL) {
                        addStrut(QStringLiteral("%1 Strut %2").arg(prefix).arg(strutSerial++), truss.lc[iR], cabNode);
                    }
                } else {
                    // 双下弦截面 + 单下弦索：横截面 V 形双撑杆（面内 V 撑时呈四肢倒棱锥斜撑）。
                    addStrut(QStringLiteral("%1 Strut %2").arg(prefix).arg(strutSerial++), truss.ll[iL], cabNode);
                    addStrut(QStringLiteral("%1 Strut %2").arg(prefix).arg(strutSerial++), truss.lr[iL], cabNode);
                    if (vShapeStruts && iR != iL) {
                        addStrut(QStringLiteral("%1 Strut %2").arg(prefix).arg(strutSerial++), truss.ll[iR], cabNode);
                        addStrut(QStringLiteral("%1 Strut %2").arg(prefix).arg(strutSerial++), truss.lr[iR], cabNode);
                    }
                }
            }
            cableNodes.push_back(endAnchor);
            emitCableChain(prefix, cableNodes);
        } else {
            // 双下弦索（矩形/正三角）：左右下弦正下方各布置一根平行拉索与竖向/面内 V 形撑杆。
            for (int side = 0; side < 2; ++side) {
                const bool isLeft = (side == 0);
                const double ySide = isLeft ? (yc - halfWidth) : (yc + halfWidth);
                const std::vector<int>& lowerChord = isLeft ? truss.ll : truss.lr;
                const QString sideTag = isLeft ? QStringLiteral("L") : QStringLiteral("R");

                std::vector<int> cableNodes;
                cableNodes.reserve(strutUnits.size() + 2);
                cableNodes.push_back(lowerChord[0]);
                for (std::size_t uIdx = 0; uIdx < strutUnits.size(); ++uIdx) {
                    const StrutUnit& unit = strutUnits[uIdx];
                    const int cabNode = addNode(QStringLiteral("%1 Cable %2 N%3").arg(prefix, sideTag).arg(uIdx + 1),
                                                Vec3(stationXAtT(unit.tMid), ySide, cableZAtT(unit.tMid)));
                    cableNodes.push_back(cabNode);
                    const auto iL = static_cast<std::size_t>(unit.kLeft);
                    const auto iR = static_cast<std::size_t>(unit.kRight);
                    addStrut(QStringLiteral("%1 Strut %2").arg(prefix).arg(strutSerial++), lowerChord[iL], cabNode);
                    if (vShapeStruts && iR != iL) {
                        addStrut(QStringLiteral("%1 Strut %2").arg(prefix).arg(strutSerial++), lowerChord[iR], cabNode);
                    }
                }
                cableNodes.push_back(lowerChord[static_cast<std::size_t>(n)]);
                emitCableChain(QStringLiteral("%1 %2").arg(prefix, sideTag), cableNodes);
            }
        }

        // 6. 生成支座约束。
        if (options.includeSupports && options.supportMode != QStringLiteral("none")) {
            const bool fixedRotAll = (options.supportMode == QStringLiteral("fixed"));
            const bool rightSlideX = (options.supportMode == QStringLiteral("pinned_roller"));
            // 倒三角形仅单下弦支承，约束绕 X 轴转动 rx 以防止单榀侧倾机构，同时保持面内绕 Y 轴自由转动。
            const std::array<bool, 3> rotMask = fixedRotAll
                                                    ? std::array<bool, 3>{true, true, true}
                                                    : (isInverted ? std::array<bool, 3>{true, false, false}
                                                                  : std::array<bool, 3>{false, false, false});
            auto addSupport = [&](int subnodeId, bool fixX) {
                if (subnodeId <= 0) {
                    return;
                }
                const int constraintId = model.addSupportConstraint(
                    QStringLiteral("%1 Support %2").arg(prefix).arg(supportSerial++),
                    subnodeId,
                    {fixX, true, true},
                    QVector3D(0.0f, 0.0f, 0.0f),
                    rotMask,
                    QVector3D(0.0f, 0.0f, 0.0f));
                if (constraintId > 0) {
                    result.supportConstraintIds.push_back(constraintId);
                }
            };
            if (isInverted) {
                addSupport(truss.lc[0], true);
                addSupport(truss.lc[static_cast<std::size_t>(n)], !rightSlideX);
            } else {
                addSupport(truss.ll[0], true);
                addSupport(truss.lr[0], true);
                addSupport(truss.ll[static_cast<std::size_t>(n)], !rightSlideX);
                addSupport(truss.lr[static_cast<std::size_t>(n)], !rightSlideX);
            }
        }
    }

    // 7. 多榀并列时生成纵向系杆与屋面水平交叉支撑。
    if (options.trussCount > 1) {
        int tieSerial = 1;
        int bracingSerial = 1;
        std::set<int> lowerTieStations;
        for (const StrutUnit& unit : strutUnits) {
            lowerTieStations.insert(unit.kLeft);
            lowerTieStations.insert(unit.kRight);
        }
        lowerTieStations.insert(0);
        lowerTieStations.insert(n);

        for (int m = 0; m + 1 < options.trussCount; ++m) {
            const TrussNodes& leftTruss = trusses[static_cast<std::size_t>(m)];
            const TrussNodes& rightTruss = trusses[static_cast<std::size_t>(m + 1)];
            const std::vector<int>& upperFrom = isUpright ? leftTruss.uc : leftTruss.ur;
            const std::vector<int>& upperTo = isUpright ? rightTruss.uc : rightTruss.ul;
            const std::vector<int>& lowerFrom = isInverted ? leftTruss.lc : leftTruss.lr;
            const std::vector<int>& lowerTo = isInverted ? rightTruss.lc : rightTruss.ll;

            if (options.includeLongitudinalTies) {
                for (int k = 0; k <= n; ++k) {
                    addBeam(QStringLiteral("%1 Longitudinal Tie %2").arg(options.name).arg(tieSerial++),
                            upperFrom[static_cast<std::size_t>(k)],
                            upperTo[static_cast<std::size_t>(k)],
                            false,
                            &result.longitudinalTieBeamElementIds);
                }
            }
            if (options.includeLowerTies) {
                for (int k : lowerTieStations) {
                    addBeam(QStringLiteral("%1 Lower Tie %2").arg(options.name).arg(tieSerial++),
                            lowerFrom[static_cast<std::size_t>(k)],
                            lowerTo[static_cast<std::size_t>(k)],
                            false,
                            &result.longitudinalTieBeamElementIds);
                }
            }

            const bool braceThisBay =
                (options.roofBracingMode == QStringLiteral("all_bays"))
                || (options.roofBracingMode == QStringLiteral("end_bays")
                    && (m == 0 || m == options.trussCount - 2));
            if (braceThisBay) {
                for (int k = 0; k < n; ++k) {
                    const int a = upperFrom[static_cast<std::size_t>(k)];
                    const int b = upperTo[static_cast<std::size_t>(k)];
                    const int c = upperTo[static_cast<std::size_t>(k + 1)];
                    const int d = upperFrom[static_cast<std::size_t>(k + 1)];
                    if (a <= 0 || b <= 0 || c <= 0 || d <= 0) {
                        continue;
                    }
                    const Vec3 mid = 0.25 * (positionOf(a) + positionOf(b) + positionOf(c) + positionOf(d));
                    const int center = addNode(QStringLiteral("%1 Bracing B%2-K%3").arg(options.name).arg(m + 1).arg(k),
                                               mid);
                    addBeam(QStringLiteral("%1 Roof Bracing %2").arg(options.name).arg(bracingSerial++),
                            a, center, false, &result.roofBracingBeamElementIds);
                    addBeam(QStringLiteral("%1 Roof Bracing %2").arg(options.name).arg(bracingSerial++),
                            center, c, false, &result.roofBracingBeamElementIds);
                    addBeam(QStringLiteral("%1 Roof Bracing %2").arg(options.name).arg(bracingSerial++),
                            b, center, false, &result.roofBracingBeamElementIds);
                    addBeam(QStringLiteral("%1 Roof Bracing %2").arg(options.name).arg(bracingSerial++),
                            center, d, false, &result.roofBracingBeamElementIds);
                }
            }
        }
    }

    // 8. 按构件类型写入中文分组。
    QJsonArray groupSummary;
    TemplateMemberGroups beamGroups(QStringLiteral("beams"));
    beamGroups.add(QStringLiteral("上弦"), result.upperChordBeamElementIds);
    beamGroups.add(QStringLiteral("下弦"), result.lowerChordBeamElementIds);
    beamGroups.add(QStringLiteral("横隔"), result.frameBeamElementIds);
    beamGroups.add(QStringLiteral("腹杆"), result.webBeamElementIds);
    beamGroups.add(QStringLiteral("纵向系杆"), result.longitudinalTieBeamElementIds);
    beamGroups.add(QStringLiteral("屋面支撑"), result.roofBracingBeamElementIds);
    beamGroups.apply(model, &groupSummary);

    TemplateMemberGroups elementGroups(QStringLiteral("elements"));
    elementGroups.add(QStringLiteral("下弦索"), result.cableElementIds);
    elementGroups.add(QStringLiteral("撑杆"), result.strutElementIds);
    elementGroups.apply(model, &groupSummary);

    std::vector<int> allBeamIds;
    allBeamIds.reserve(result.upperChordBeamElementIds.size() + result.lowerChordBeamElementIds.size()
                       + result.frameBeamElementIds.size() + result.webBeamElementIds.size()
                       + result.longitudinalTieBeamElementIds.size() + result.roofBracingBeamElementIds.size());
    for (const std::vector<int>* bucket : {&result.upperChordBeamElementIds,
                                           &result.lowerChordBeamElementIds,
                                           &result.frameBeamElementIds,
                                           &result.webBeamElementIds,
                                           &result.longitudinalTieBeamElementIds,
                                           &result.roofBracingBeamElementIds}) {
        allBeamIds.insert(allBeamIds.end(), bucket->begin(), bucket->end());
    }

    const double totalWidthY = static_cast<double>(options.trussCount - 1) * options.trussSpacing + options.trussWidth;
    result.data.insert(QStringLiteral("template"), QStringLiteral("string_truss"));
    result.data.insert(QStringLiteral("name"), options.name);
    result.data.insert(QStringLiteral("sectionShape"), options.sectionShape);
    result.data.insert(QStringLiteral("cableLayout"), doubleCable ? QStringLiteral("double") : QStringLiteral("single"));
    result.data.insert(QStringLiteral("span"), options.span);
    result.data.insert(QStringLiteral("spanX"), options.span);
    result.data.insert(QStringLiteral("spanY"), totalWidthY);
    result.data.insert(QStringLiteral("divisions"), options.divisions);
    result.data.insert(QStringLiteral("archRise"), options.archRise);
    result.data.insert(QStringLiteral("trussDepth"), options.trussDepth);
    result.data.insert(QStringLiteral("endTrussDepth"), options.endTrussDepth);
    result.data.insert(QStringLiteral("trussWidth"), options.trussWidth);
    result.data.insert(QStringLiteral("cableSag"), options.cableSag);
    result.data.insert(QStringLiteral("supportHeight"), options.supportHeight);
    result.data.insert(QStringLiteral("strutInterval"), options.strutInterval);
    result.data.insert(QStringLiteral("strutStyle"), options.strutStyle);
    result.data.insert(QStringLiteral("vStrutSpanPanels"), options.vStrutSpanPanels);
    result.data.insert(QStringLiteral("strutStationCount"), static_cast<int>(strutUnits.size()));
    result.data.insert(QStringLiteral("trussCount"), options.trussCount);
    result.data.insert(QStringLiteral("trussSpacing"), options.trussSpacing);
    result.data.insert(QStringLiteral("includeLongitudinalTies"), options.includeLongitudinalTies);
    result.data.insert(QStringLiteral("includeLowerTies"), options.includeLowerTies);
    result.data.insert(QStringLiteral("roofBracingMode"), options.roofBracingMode);
    result.data.insert(QStringLiteral("includeSupports"), options.includeSupports);
    result.data.insert(QStringLiteral("supportMode"), options.supportMode);
    result.data.insert(QStringLiteral("continuousSlidingCable"), options.continuousSlidingCable);
    result.data.insert(QStringLiteral("cableAnalysisType"), options.cableAnalysisType);
    result.data.insert(QStringLiteral("cablePrestress"), options.cablePrestress);
    result.data.insert(QStringLiteral("maxCableSegmentForce"), maxCableSegmentForce);
    result.data.insert(QStringLiteral("cableSegmentCount"), totalCableSegmentCount);
    result.data.insert(QStringLiteral("nodeCount"), static_cast<int>(result.nodeIds.size()));
    result.data.insert(QStringLiteral("subnodeCount"), static_cast<int>(result.subnodeIds.size()));
    result.data.insert(QStringLiteral("beamElementCount"), static_cast<int>(allBeamIds.size()));
    result.data.insert(QStringLiteral("upperChordBeamCount"), static_cast<int>(result.upperChordBeamElementIds.size()));
    result.data.insert(QStringLiteral("lowerChordBeamCount"), static_cast<int>(result.lowerChordBeamElementIds.size()));
    result.data.insert(QStringLiteral("frameBeamCount"), static_cast<int>(result.frameBeamElementIds.size()));
    result.data.insert(QStringLiteral("webBeamCount"), static_cast<int>(result.webBeamElementIds.size()));
    result.data.insert(QStringLiteral("longitudinalTieBeamCount"),
                       static_cast<int>(result.longitudinalTieBeamElementIds.size()));
    result.data.insert(QStringLiteral("roofBracingBeamCount"), static_cast<int>(result.roofBracingBeamElementIds.size()));
    result.data.insert(QStringLiteral("cableElementCount"), static_cast<int>(result.cableElementIds.size()));
    result.data.insert(QStringLiteral("strutElementCount"), static_cast<int>(result.strutElementIds.size()));
    result.data.insert(QStringLiteral("supportCount"), static_cast<int>(result.supportConstraintIds.size()));
    result.data.insert(QStringLiteral("createdNodeIds"), idsToJson(result.nodeIds));
    result.data.insert(QStringLiteral("createdSubnodeIds"), idsToJson(result.subnodeIds));
    result.data.insert(QStringLiteral("createdBeamElementIds"), idsToJson(allBeamIds));
    result.data.insert(QStringLiteral("createdCableElementIds"), idsToJson(result.cableElementIds));
    result.data.insert(QStringLiteral("createdStrutElementIds"), idsToJson(result.strutElementIds));
    result.data.insert(QStringLiteral("createdSupportIds"), idsToJson(result.supportConstraintIds));
    result.data.insert(QStringLiteral("groups"), groupSummary);

    if (!creationErrors.isEmpty()) {
        result.message = creationErrors.join(QStringLiteral(" "));
        result.ok = false;
        return result;
    }

    result.ok = !allBeamIds.empty() && !result.cableElementIds.empty() && !result.strutElementIds.empty();
    result.message = result.ok
                         ? QCoreApplication::translate("CGCS", "已创建张弦桁架模板：%1 榀，节点 %2，桁架梁 %3，下弦索 %4，撑杆 %5，支座 %6。")
                               .arg(options.trussCount)
                               .arg(result.nodeIds.size())
                               .arg(allBeamIds.size())
                               .arg(result.cableElementIds.size())
                               .arg(result.strutElementIds.size())
                               .arg(result.supportConstraintIds.size())
                         : QStringLiteral("未能生成有效的张弦桁架模型。");
    return result;
}

} // namespace gt::templates
