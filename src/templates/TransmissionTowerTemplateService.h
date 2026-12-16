#pragma once

#include <QJsonObject>
#include <QString>

#include <vector>

#include "model/GuiModel.h"

namespace gt::templates {

// 输电线路模板：沿 X 轴等档距布置若干基角钢格构塔，塔间按悬链线连导线与地线。
// 坐标约定：z 向上，线路方向 +X，第 i 基塔中心在 (i·档距, 0, i·高差)。
//
// 塔型：
//   cup      酒杯型（单回路，三相水平排列，上曲臂 + 顶横担，中相挂在两曲臂之间的窗口内）
//   cat_head 猫头型（单回路，三角排列：下横担两边相 + 塔头窗口内中相）
//   drum     鼓型（双回路，每侧上/中/下三相，中横担最长；顶部地线横担）
// 塔身、曲臂、横担、地线支架均为四棱格构（主材 + 横材 + 交叉/单斜材），全部为梁单元；
// 导线、地线为索单元，节点取离散悬链线（集中自重下的索多边形），初始即与自重精确平衡；
// 悬垂绝缘子串为 V 串（两根二力杆），首末两基塔导线以耐张串锚固，串力与方向均按平衡预设。
struct TransmissionTowerTemplateOptions {
    QString name = QStringLiteral("Transmission Line");
    QString towerType = QStringLiteral("cup"); // cup | cat_head | drum
    int towerCount = 3;
    double spanLength = 300.0;    // 档距（相邻塔中心水平距离）
    double elevationStep = 0.0;   // 相邻塔基高差（后一基减前一基）

    // 塔身
    double nominalHeight = 30.0;  // 呼高：塔基到最下层导线横担下平面
    double baseWidth = 8.0;       // 根开（塔腿底部正方形边长）
    double waistWidth = 2.4;      // 塔身上口（腰部/瓶口）宽度
    double panelHeight = 3.0;     // 塔身目标节间高度
    QString bracing = QStringLiteral("x"); // x: 交叉斜材（交点设节点）| single: 单斜材（Z 形交替）

    // 塔头（<=0 时按塔型取默认值）
    double crossarmLength = 0.0;  // 导线横担半长：塔中心线到边相挂点（鼓型为中横担）
    double headHeight = 0.0;      // 酒杯/猫头：曲臂高度（腰部到顶横担）；鼓型：导线层间距
    double crossarmDepth = 2.0;   // 横担高度（根部）
    double groundWireHeight = 5.0; // 地线支架高度（顶横担上平面到地线挂点）

    // 绝缘子串（二力杆，type1 弹性）
    double insulatorLength = 4.0;
    double insulatorElasticModulus = 4.5e10;
    double insulatorArea = 4.0e-4;
    double insulatorDensity = 2100.0;

    // 导线 / 地线（索单元）
    bool includeConductors = true;
    bool includeGroundWires = true;
    double cableSegmentLength = 5.0; // 索单元目标长度：每档分段数 = ceil(弦长 / 目标长度)
    int cableSegments = 0;           // >0 时强制每档分段数（覆盖目标长度）
    // 1（默认）: 弹性原长，按目标张力反算原长，初始形状即自重平衡形状，可直接做静力/动力分析；
    // 0: 初始力（恒力单元，仅用于找形）。
    // 塔（梁）与长索刚度相差悬殊，静力求解建议用阻尼牛顿（界面“快速”）；默认 LM 收敛很慢。
    int cableAnalysisType = 1;
    double conductorSag = 9.0;     // 标准档距下的导线弧垂（档中弦线到索的竖向距离）
    double conductorTension = 0.0; // 导线水平张力；<=0 时按标准档悬链线弧垂与自重反算（a(cosh(L/2a)-1)=f，H=w·a）
    double conductorElasticModulus = 6.5e10; // 默认 JL/G1A-400/35 钢芯铝绞线
    double conductorArea = 4.2524e-4;
    double conductorDensity = 3172.0;
    double groundWireSag = 7.5;
    double groundWireTension = 0.0;
    double groundWireElasticModulus = 1.47e11; // 默认 JLB20A-80 铝包钢绞线
    double groundWireArea = 7.939e-5;
    double groundWireDensity = 6670.0;

    // 塔材：主材（塔腿、曲臂/横担弦杆、地线支架主材）
    double legElasticModulus = 2.06e11;  // 默认 L125x10
    double legArea = 2.437e-3;
    double legInertiaY = 3.617e-6;
    double legInertiaZ = 3.617e-6;
    double legTorsionConstant = 8.0e-8;
    double legDensity = 7850.0;
    double legPoissonRatio = 0.3;
    QString legSectionLibraryKind;
    QString legSectionName;
    QJsonObject legSectionParameters;
    // 塔材：辅材（横材、斜材、横隔面）
    double braceElasticModulus = 2.06e11; // 默认 L63x5
    double braceArea = 6.143e-4;
    double braceInertiaY = 2.317e-7;
    double braceInertiaZ = 2.317e-7;
    double braceTorsionConstant = 5.0e-9;
    double braceDensity = 7850.0;
    double bracePoissonRatio = 0.3;
    QString braceSectionLibraryKind;
    QString braceSectionName;
    QJsonObject braceSectionParameters;

    QString supportMode = QStringLiteral("pinned"); // pinned（固定铰）| fixed（固结）| none
};

struct TransmissionTowerTemplateResult {
    bool ok = false;
    QString message;
    QJsonObject data;
    std::vector<int> nodeIds;
    std::vector<int> subnodeIds;
    std::vector<int> legBeamElementIds;
    std::vector<int> braceBeamElementIds;
    std::vector<int> conductorElementIds;
    std::vector<int> groundWireElementIds;
    std::vector<int> insulatorElementIds;
    std::vector<int> supportConstraintIds;
};

// 规范化塔型字符串（支持中文名与常见别名），未知值回退为 cup。
QString normalizedTransmissionTowerType(const QString& value);

// 某塔型的推荐参数（塔头尺寸、呼高等）；其余字段取结构体默认值。
TransmissionTowerTemplateOptions transmissionTowerTypeDefaults(const QString& towerType);

TransmissionTowerTemplateOptions transmissionTowerTemplateOptionsFromJson(const QJsonObject& parameters);

TransmissionTowerTemplateResult createTransmissionLine(gt::model::GuiModel& model,
                                                       const TransmissionTowerTemplateOptions& options);

} // namespace gt::templates
