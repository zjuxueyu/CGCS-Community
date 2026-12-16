#pragma once

#include <QJsonObject>
#include <QString>

#include <vector>

#include "model/GuiModel.h"

namespace gt::templates {

// 张弦桁架（Truss String Structure / Beam String Structure）模板：
// 上部为空间管桁架（梁单元），下部为预应力拉索（索单元），中间以二力杆撑杆（杆单元）连接。
// 坐标约定：z 向上，跨度沿 X 方向（-span/2 ~ +span/2），多榀并列沿 Y 方向对称布置。
//
// 桁架截面形式（sectionShape）：
//   inverted_triangle  倒三角形空间桁架（2 上弦 + 1 下弦；单下弦索 + 竖向撑杆）
//   rectangle          矩形空间桁架（2 上弦 + 2 下弦；单索 + V 形双撑杆，或双索 + 竖向双撑杆）
//   upright_triangle   正三角形空间桁架（1 上弦 + 2 下弦；单索 + V 形双撑杆，或双索 + 竖向双撑杆）
struct StringTrussTemplateOptions {
    QString name = QStringLiteral("String Truss");
    QString sectionShape = QStringLiteral("inverted_triangle"); // inverted_triangle | rectangle | upright_triangle
    QString cableLayout = QStringLiteral("single");             // single | double（倒三角形自动采用单索）

    // 单榀几何
    double span = 60.0;           // 跨度（沿 X）
    int divisions = 12;           // 跨向节间数（>=2，建议偶数）
    double archRise = 3.0;        // 上弦桁架起拱矢高（跨中相对端部）
    double trussDepth = 2.5;      // 跨中桁架截面高度
    double endTrussDepth = 0.0;   // 端部桁架截面高度（<=0 时与 trussDepth 相同，即等高桁架）
    double trussWidth = 2.4;      // 空间桁架截面宽度（双弦 Y 向间距）
    double cableSag = 4.0;        // 下弦索垂度（跨中相对两端锚固点连线的下垂矢高）
    double supportHeight = 0.0;   // 支座与下弦端部标高
    int strutInterval = 2;        // 撑杆步距（每隔几个节间设一道撑杆，从两端对称布置）
    QString strutStyle = QStringLiteral("vertical"); // vertical（竖向直撑杆）| v_shape（面内 V 字型斜撑）
    int vStrutSpanPanels = 2;     // V 形斜撑上端张开的节间数（>=1；2=左右各1节间，1=单节间中点下垂 V 撑）
    bool includeFrames = true;    // 截面横隔框（横杆/竖腹杆）
    bool includeDiagonals = true; // 侧面及顶/底面 Warren 斜腹杆

    // 多榀并列布置
    int trussCount = 1;                                    // 桁架榀数（1=单榀，>1=多榀沿 Y 并列）
    double trussSpacing = 9.0;                             // 相邻榀中心距（沿 Y）
    bool includeLongitudinalTies = true;                   // 多榀时生成上弦纵向系杆/檩条
    bool includeLowerTies = true;                          // 多榀时在端部与撑杆节点生成下弦纵向系杆
    QString roofBracingMode = QStringLiteral("end_bays");  // end_bays | all_bays | none

    // 支座
    bool includeSupports = true;
    QString supportMode = QStringLiteral("pinned_roller"); // pinned_roller | pinned | fixed | none

    // 下弦拉索（索单元）
    bool continuousSlidingCable = false; // true: 整根下弦索采用多节点滑动连续索；false: 分段普通索
    int cableAnalysisType = 1;           // 1（默认）: 弹性原长，按预拉力反算 L0；0: 初始力（恒力单元）
    double cablePrestress = 600000.0;    // 分段索为单索水平预拉力 H（N）；滑动连续索为整索统一预拉力 T（N）
    double cableElasticModulus = 1.95e11;
    double cableArea = 2.5e-3;
    double cableDensity = 7850.0;
    QString cableSectionLibraryKind;
    QString cableSectionName;
    QJsonObject cableSectionParameters;

    // 撑杆（二力杆，type1 弹性杆单元）
    double strutElasticModulus = 2.06e11;
    double strutArea = 4.0e-3;
    double strutDensity = 7850.0;
    QString strutSectionLibraryKind;
    QString strutSectionName;
    QJsonObject strutSectionParameters;

    // 桁架弦杆（梁单元，默认 Φ245x10 圆管等效参数）
    double chordElasticModulus = 2.06e11;
    double chordArea = 7.383e-3;
    double chordInertiaY = 5.107e-5;
    double chordInertiaZ = 5.107e-5;
    double chordTorsionConstant = 1.021e-4;
    double chordDensity = 7850.0;
    double chordPoissonRatio = 0.3;
    QString chordSectionLibraryKind;
    QString chordSectionName;
    QJsonObject chordSectionParameters;

    // 桁架腹杆、横隔、纵向系杆与屋面支撑（梁单元，默认 Φ140x6 圆管等效参数）
    double webElasticModulus = 2.06e11;
    double webArea = 2.526e-3;
    double webInertiaY = 5.676e-6;
    double webInertiaZ = 5.676e-6;
    double webTorsionConstant = 1.135e-5;
    double webDensity = 7850.0;
    double webPoissonRatio = 0.3;
    QString webSectionLibraryKind;
    QString webSectionName;
    QJsonObject webSectionParameters;
};

struct StringTrussTemplateResult {
    bool ok = false;
    QString message;
    QJsonObject data;
    std::vector<int> nodeIds;
    std::vector<int> subnodeIds;
    std::vector<int> upperChordBeamElementIds;
    std::vector<int> lowerChordBeamElementIds;
    std::vector<int> frameBeamElementIds;
    std::vector<int> webBeamElementIds;
    std::vector<int> longitudinalTieBeamElementIds;
    std::vector<int> roofBracingBeamElementIds;
    std::vector<int> cableElementIds;
    std::vector<int> strutElementIds;
    std::vector<int> supportConstraintIds;
};

// 规范化截面形式（支持中文名与常见别名），未知值回退为 inverted_triangle。
QString normalizedStringTrussSectionShape(const QString& value);

// 规范化下弦索布置（single|double），未知值回退为 single。
QString normalizedStringTrussCableLayout(const QString& value);

// 规范化撑杆形式（vertical|v_shape），未知值回退为 vertical。
QString normalizedStringTrussStrutStyle(const QString& value);

// 规范化屋面水平支撑模式（end_bays|all_bays|none），未知值回退为 end_bays。
QString normalizedStringTrussRoofBracingMode(const QString& value);

// 规范化支座模式（pinned_roller|pinned|fixed|none），未知值回退为 pinned_roller。
QString normalizedStringTrussSupportMode(const QString& value);

StringTrussTemplateOptions stringTrussTemplateOptionsFromJson(const QJsonObject& parameters);

StringTrussTemplateResult createStringTruss(gt::model::GuiModel& model,
                                            const StringTrussTemplateOptions& options);

} // namespace gt::templates
