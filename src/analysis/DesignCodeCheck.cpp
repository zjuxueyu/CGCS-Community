#include "analysis/DesignCodeCheck.h"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <limits>

namespace gt::analysis {

namespace {

constexpr double kEpsilon = 1.0e-12;
constexpr double kPi = 3.14159265358979323846;

struct CurveCoefficients {
    double alpha1 = 0.0;
    double alpha2 = 0.0;
    double alpha3 = 0.0;
};

// GB 50017-2017 附录 D 表 D.0.5 柱曲线系数（c/d 类在 λn>1.05 时换第二组 α2/α3）。
CurveCoefficients curveCoefficients(const QString& curve, double lambdaN) {
    const QString key = curve.trimmed().toLower();
    if (key == QStringLiteral("a")) {
        return {0.41, 0.986, 0.152};
    }
    if (key == QStringLiteral("c")) {
        return lambdaN <= 1.05 ? CurveCoefficients{0.73, 0.906, 0.595}
                               : CurveCoefficients{0.73, 1.216, 0.302};
    }
    if (key == QStringLiteral("d")) {
        return lambdaN <= 1.05 ? CurveCoefficients{1.35, 0.868, 0.915}
                               : CurveCoefficients{1.35, 1.375, 0.432};
    }
    return {0.65, 0.965, 0.300}; // b 类（默认）
}

struct GradeRow {
    double maxThicknessMm;
    double designStrengthMPa;
    double yieldStrengthMPa;
};

// 名义应力比：与历史行为一致的 (|N|/A + |M|/W)/f。
double nominalUtilization(const DesignMemberCheck& check) {
    double stress = 0.0;
    const double axial = std::max(check.axialTension, check.axialCompression);
    if (check.area > kEpsilon) {
        stress += axial / check.area;
    }
    if (check.sectionModulus > kEpsilon) {
        stress += std::abs(check.bendingMoment) / check.sectionModulus;
    }
    return check.designStrength > kEpsilon ? stress / check.designStrength : 0.0;
}

// GB 50017-2017：
//   截面强度 8.1.1    N/(Af) + M/(γm·W·f)，M 为两主平面合成弯矩（圆管 8.1.1-2）；
//   压弯稳定 8.2.1/8.2.4  N/(φAf) + βm·M/(γm·W·(1−0.8N/N'Ex)·f)，βm 偏安全取 1.0；
//   径厚比 7.3.1/表 3.5.1 受压/压弯 D/t ≤ 100εk²，有弯矩时 D/t ≤ 90εk² 取 γm=1.15 否则 1.0；
//   容许长细比 JGJ 7 表 5.1.3 / GB 50017 表 7.4.6（超限才计入）。
DesignCheckDetail gb50017Detail(const DesignCodeParameters& params, const DesignMemberCheck& check) {
    DesignCheckDetail detail;
    detail.governing = QStringLiteral("strength");
    if (!(check.area > kEpsilon)) {
        return detail;
    }
    double f = check.designStrength;
    double fy = params.steelYieldStrength > kEpsilon ? params.steelYieldStrength : 1.1 * f;
    const QString grade = params.steelGrade.trimmed();
    if (!grade.isEmpty() && grade.compare(QStringLiteral("custom"), Qt::CaseInsensitive) != 0) {
        double gradeF = 0.0;
        double gradeFy = 0.0;
        if (gbSteelStrength(grade, check.wallThickness, &gradeF, &gradeFy)) {
            f = gradeF;
            fy = gradeFy;
        }
    }
    if (!(f > kEpsilon) || !(fy > kEpsilon)) {
        return detail;
    }
    detail.designStrength = f;
    detail.yieldStrength = fy;

    const double area = check.area;
    const double moment = std::abs(check.bendingMoment);
    const bool hasMoment = moment > kEpsilon && check.sectionModulus > kEpsilon;
    const bool compressed = check.axialCompression > kEpsilon;
    const double elasticModulus =
        check.elasticModulus > kEpsilon ? check.elasticModulus : 2.06e11;

    // 径厚比与 γm。εk² = 235/fy。
    const double epsK2 = 235.0e6 / fy;
    double gammaM = 1.15;
    double localBucklingRatio = 0.0;
    if (check.outerDiameter > kEpsilon && check.wallThickness > kEpsilon) {
        const double ratio = check.outerDiameter / check.wallThickness;
        detail.diameterThicknessRatio = ratio;
        if (hasMoment && ratio > 90.0 * epsK2 + 1.0e-9) {
            gammaM = 1.0;
        }
        if (params.checkLocalBuckling && (compressed || hasMoment)) {
            const double limit = 100.0 * epsK2;
            detail.diameterThicknessLimit = limit;
            if (ratio > limit) {
                localBucklingRatio = ratio / limit;
            }
        }
    }
    detail.gammaM = gammaM;

    // 长细比 λ = μl/i。无截面惯性信息时按等面积实心圆估算 i（偏安全）。
    const double mu = check.effectiveLengthFactor > kEpsilon
                          ? check.effectiveLengthFactor
                          : (params.effectiveLengthFactor > kEpsilon ? params.effectiveLengthFactor : 1.0);
    const double gyration =
        check.gyrationRadius > kEpsilon ? check.gyrationRadius : std::sqrt(area / (4.0 * kPi));
    const double slenderness =
        check.length > kEpsilon && gyration > kEpsilon ? mu * check.length / gyration : 0.0;
    detail.slenderness = slenderness;

    // 截面强度（拉、压、纯弯通用）。
    const double axial = std::max(check.axialTension, check.axialCompression);
    double strength = axial / (area * f);
    if (hasMoment) {
        strength += moment / (gammaM * check.sectionModulus * f);
    }
    detail.strengthRatio = strength;
    detail.utilization = strength;

    // 受压/压弯稳定。
    if (compressed) {
        const double phi =
            gbStabilityFactorPhi(slenderness, fy, elasticModulus, params.stabilityCurve);
        detail.phi = phi;
        double value = check.axialCompression / (std::max(phi, 1.0e-3) * area * f);
        if (hasMoment) {
            const double eulerLoad =
                slenderness > kEpsilon
                    ? kPi * kPi * elasticModulus * area / (1.1 * slenderness * slenderness)
                    : std::numeric_limits<double>::infinity();
            const double amplification =
                std::max(0.05, 1.0 - 0.8 * check.axialCompression / eulerLoad);
            value += moment / (gammaM * check.sectionModulus * amplification * f);
        }
        detail.stabilityRatio = value;
        if (value > detail.utilization) {
            detail.utilization = value;
            detail.governing = QStringLiteral("stability");
        }
    }

    // 容许长细比：仅在超限时计入，λ/[λ]>1 迫使优化加大截面；未超限时不干预强度/稳定利用率，
    // 避免把构造限值当成强度目标过度约束。无轴力的纯弯构件不校核长细比。
    const double slendernessLimit = compressed
                                        ? params.compressionSlendernessLimit
                                        : (check.axialTension > kEpsilon ? params.tensionSlendernessLimit : 0.0);
    if (slendernessLimit > kEpsilon) {
        detail.slendernessLimit = slendernessLimit;
        if (slenderness > slendernessLimit) {
            const double ratio = slenderness / slendernessLimit;
            if (ratio > detail.utilization) {
                detail.utilization = ratio;
                detail.governing = QStringLiteral("slenderness");
            }
        }
    }
    if (localBucklingRatio > detail.utilization) {
        detail.utilization = localBucklingRatio;
        detail.governing = QStringLiteral("local_buckling");
    }
    return detail;
}

} // namespace

bool designCodeActive(const DesignCodeParameters& params) {
    const QString key = params.codeKey.trimmed().toLower();
    return !key.isEmpty() && key != QStringLiteral("none");
}

double gbStabilityFactorPhi(double slenderness,
                            double yieldStrength,
                            double elasticModulus,
                            const QString& curve) {
    if (!(slenderness > 0.0) || !(yieldStrength > 0.0) || !(elasticModulus > 0.0)) {
        return 1.0;
    }
    const double lambdaN = slenderness / kPi * std::sqrt(yieldStrength / elasticModulus);
    const CurveCoefficients c = curveCoefficients(curve, lambdaN);
    if (lambdaN <= 0.215) {
        return std::clamp(1.0 - c.alpha1 * lambdaN * lambdaN, 0.0, 1.0);
    }
    const double b = c.alpha2 + c.alpha3 * lambdaN + lambdaN * lambdaN;
    const double phi =
        (b - std::sqrt(std::max(0.0, b * b - 4.0 * lambdaN * lambdaN)))
        / (2.0 * lambdaN * lambdaN);
    return std::clamp(phi, 1.0e-3, 1.0);
}

bool gbSteelStrength(const QString& grade, double thickness, double* designStrength, double* yieldStrength) {
    // GB 50017-2017 表 4.4.1（Q355 按 GB/T 1591-2018 屈服强度，f 与原 Q345 相同）。
    static const GradeRow kQ235[] = {{16.0, 215.0, 235.0}, {40.0, 205.0, 225.0}, {100.0, 200.0, 215.0}};
    static const GradeRow kQ345[] = {{16.0, 305.0, 345.0}, {40.0, 295.0, 335.0}, {63.0, 290.0, 325.0},
                                     {80.0, 280.0, 315.0}, {100.0, 270.0, 305.0}};
    static const GradeRow kQ355[] = {{16.0, 305.0, 355.0}, {40.0, 295.0, 345.0}, {63.0, 290.0, 335.0},
                                     {80.0, 280.0, 325.0}, {100.0, 270.0, 315.0}};
    static const GradeRow kQ390[] = {{16.0, 345.0, 390.0}, {40.0, 330.0, 370.0}, {63.0, 310.0, 350.0},
                                     {100.0, 295.0, 330.0}};
    static const GradeRow kQ420[] = {{16.0, 375.0, 420.0}, {40.0, 355.0, 400.0}, {63.0, 320.0, 380.0},
                                     {100.0, 305.0, 360.0}};
    static const GradeRow kQ460[] = {{16.0, 410.0, 460.0}, {40.0, 390.0, 440.0}, {63.0, 355.0, 420.0},
                                     {100.0, 340.0, 400.0}};
    const QString key = grade.trimmed().toUpper();
    const GradeRow* rows = nullptr;
    std::size_t count = 0;
    auto pick = [&](const auto& table) {
        rows = table;
        count = std::size(table);
    };
    if (key == QStringLiteral("Q235")) {
        pick(kQ235);
    } else if (key == QStringLiteral("Q345")) {
        pick(kQ345);
    } else if (key == QStringLiteral("Q355")) {
        pick(kQ355);
    } else if (key == QStringLiteral("Q390")) {
        pick(kQ390);
    } else if (key == QStringLiteral("Q420")) {
        pick(kQ420);
    } else if (key == QStringLiteral("Q460")) {
        pick(kQ460);
    } else {
        return false;
    }
    const double thicknessMm = thickness > 0.0 ? thickness * 1.0e3 : 0.0;
    const GradeRow* row = &rows[count - 1];
    for (std::size_t index = 0; index < count; ++index) {
        if (thicknessMm <= rows[index].maxThicknessMm + 1.0e-9) {
            row = &rows[index];
            break;
        }
    }
    if (designStrength != nullptr) {
        *designStrength = row->designStrengthMPa * 1.0e6;
    }
    if (yieldStrength != nullptr) {
        *yieldStrength = row->yieldStrengthMPa * 1.0e6;
    }
    return true;
}

DesignCheckDetail evaluateDesignMember(const DesignCodeParameters& params, const DesignMemberCheck& check) {
    const QString key = params.codeKey.trimmed().toLower();
    if (key == QStringLiteral("gb50017")) {
        return gb50017Detail(params, check);
    }
    // 未知键位（含预留的欧标/美标）退回名义应力比，保证行为可预测。
    DesignCheckDetail detail;
    detail.governing = QStringLiteral("nominal");
    detail.utilization = nominalUtilization(check);
    detail.strengthRatio = detail.utilization;
    detail.designStrength = check.designStrength;
    return detail;
}

double designMemberUtilization(const DesignCodeParameters& params, const DesignMemberCheck& check) {
    return evaluateDesignMember(params, check).utilization;
}

} // namespace gt::analysis
