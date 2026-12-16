#pragma once

#include <QString>

namespace gt::analysis {

// 满应力优化的规范校核参数。codeKey 取值：
//   "none"    —— 名义应力比（默认，与历史行为一致）：(|N|/A + |M|/W)/[σ]。
//   "gb50017" —— 中国规范：杆/梁按《钢结构设计标准》GB 50017-2017（《空间网格结构技术规程》
//                JGJ 7 引用的同一套公式：截面强度 8.1.1、轴心受压稳定 N/(φAf)、圆管压弯 8.2.4、
//                圆管径厚比 7.3.1/表 3.5.1、容许长细比），索按《索结构技术规程》JGJ 257 的
//                破断力/抗力分项系数（沿用 cableSafetyFactor，规范开关不改变索的计算）。
// 预留扩展：新增欧标/美标时增加键位（如 "eurocode3"/"aisc360"）并在
// evaluateDesignMember 中扩展分支即可，调用方按字符串透传、无需改动。
struct DesignCodeParameters {
    QString codeKey = QStringLiteral("none");
    double effectiveLengthFactor = 1.0;           // 压杆计算长度系数 μ（JGJ 7 表 5.1.2 按节点形式取值）
    QString stabilityCurve = QStringLiteral("b"); // GB 50017 柱曲线 a/b/c/d（焊接圆管 b 类，热轧无缝管可选 a 类）
    double steelYieldStrength = 0.0;              // Pa；<=0 时按 1.1×强度设计值近似（Q235/Q355 的 fy/f 约 1.09~1.16）
    // 钢材牌号（GB 50017-2017 表 4.4.1）。空或 "custom" 时 f 取 designStrength、fy 取 steelYieldStrength；
    // "Q235"/"Q345"/"Q355"/"Q390"/"Q420"/"Q460" 时 f、fy 按截面壁厚分档自动取值（覆盖 designStrength）。
    QString steelGrade;
    // 容许长细比（JGJ 7-2010 表 5.1.3：网架/双层网壳压杆 180、拉杆 300；单层网壳压杆 150、拉杆 250；
    // GB 50017 表 7.4.6 桁架/柱 150）。λ 超限时按 λ/[λ] 计入利用率（>1 视为不满足，驱动优化加大截面）；
    // <=0 表示不校核。
    double compressionSlendernessLimit = 180.0;
    double tensionSlendernessLimit = 300.0;
    // 圆管径厚比（局部稳定）：受压/压弯构件 D/t ≤ 100εk²（GB 50017 7.3.1、表 3.5.1 S4），
    // 超限按 (D/t)/限值 计入利用率；有弯矩时 D/t ≤ 90εk²（S3）取 γm=1.15，否则 γm=1.0。
    bool checkLocalBuckling = true;
};

// 是否启用了规范校核（codeKey 非空且非 "none"）。
bool designCodeActive(const DesignCodeParameters& params);

// 钢构件校核输入（单一荷载工况或包络）。拉、压分别给出非负幅值，分别校核后取利用率较大者。
struct DesignMemberCheck {
    double axialTension = 0.0;      // 拉力（>=0，N）
    double axialCompression = 0.0;  // 压力幅值（>=0，N）
    double bendingMoment = 0.0;     // 合成弯矩幅值 √(My²+Mz²)（N·m），杆件为 0
    double area = 0.0;              // m²
    double sectionModulus = 0.0;    // W（m³），<=0 时忽略弯矩项
    double gyrationRadius = 0.0;    // 回转半径 i（m），<=0 时按实心圆截面近似 sqrt(A/(4π))（偏安全）
    double length = 0.0;            // 构件几何长度 l（m，节点间无支撑长度）
    double effectiveLengthFactor = 0.0; // 本构件 μ；<=0 时取 params.effectiveLengthFactor
    double designStrength = 0.0;    // 强度设计值 f（Pa，即优化选项里的允许应力；指定钢材牌号时被覆盖）
    double elasticModulus = 2.06e11;
    double outerDiameter = 0.0;     // 圆管外径 D（m）；<=0 时不做径厚比校核
    double wallThickness = 0.0;     // 壁厚 t（m）；用于径厚比与牌号强度分档
};

// 校核明细：利用率与控制项，供设计报告输出。
struct DesignCheckDetail {
    double utilization = 0.0;
    // 控制项："nominal"（名义应力比）、"strength"（截面强度）、"stability"（受压/压弯稳定）、
    // "slenderness"（长细比超限）、"local_buckling"（径厚比超限）。
    QString governing;
    double strengthRatio = 0.0;
    double stabilityRatio = 0.0;
    double slenderness = 0.0;           // λ = μl/i
    double slendernessLimit = 0.0;      // [λ]
    double phi = 1.0;                   // 轴心受压稳定系数 φ（无压力时为 1）
    double diameterThicknessRatio = 0.0;
    double diameterThicknessLimit = 0.0;
    double designStrength = 0.0;        // 实际采用的 f（Pa）
    double yieldStrength = 0.0;         // 实际采用的 fy（Pa）
    double gammaM = 1.0;                // 截面塑性发展系数 γm
};

// GB 50017-2017 附录 D 轴心受压稳定系数 φ（a/b/c/d 柱曲线，Perry 公式）。
double gbStabilityFactorPhi(double slenderness,
                            double yieldStrength,
                            double elasticModulus,
                            const QString& curve);

// GB 50017-2017 表 4.4.1：按牌号与厚度（m）取强度设计值 f 与屈服强度 fy（Pa）。
// 牌号未知返回 false。
bool gbSteelStrength(const QString& grade, double thickness, double* designStrength, double* yieldStrength);

// 按 params.codeKey 计算钢构件利用率与控制项；codeKey 为 "none" 或未知时退回名义应力比。
DesignCheckDetail evaluateDesignMember(const DesignCodeParameters& params, const DesignMemberCheck& check);

// evaluateDesignMember(...).utilization 的便捷写法。
double designMemberUtilization(const DesignCodeParameters& params, const DesignMemberCheck& check);

} // namespace gt::analysis
