// 截面选配规范校核回归测试：GB 50017 公式、钢材强度分档、径厚比，以及在小模型上
// 端到端运行 SectionOptimizationService（索按破断力选型、压杆按稳定选最轻截面、
// 细分梁按整根构件长度算长细比、双向弯矩取合成值、超出截面库与索松弛的报告）。
// 需要可执行文件旁有 sections/ 截面库目录。
#include "analysis/AnalysisTaskTypes.h"
#include "analysis/DesignCodeCheck.h"
#include "analysis/SectionOptimizationService.h"
#include "model/GuiModel.h"
#include "model/SectionLibraryService.h"

#include <QCoreApplication>
#include <QJsonArray>
#include <QTextStream>

#include <cmath>
#include <limits>
#include <stdexcept>

namespace {
using namespace gt::analysis;
using namespace gt::model;
using gt::math::Vector3;
using Service = SectionOptimizationService;

int checks = 0;
void require(bool ok, const QString& message) {
    ++checks;
    if (!ok) {
        throw std::runtime_error(message.toStdString());
    }
}
bool near(double a, double b, double tolerance) { return std::abs(a - b) <= tolerance; }

int addNode(GuiModel& model, const Vector3& coordinate) {
    const int owner = model.addSingleNodePrecise(QStringLiteral("n"), coordinate);
    return model.findGeneralizedNode(owner)->subnodes.front().id;
}

void support(GuiModel& model, int subnodeId, std::array<bool, 3> translations, std::array<bool, 3> rotations = {}) {
    const Subnode* subnode = model.findSubnode(subnodeId);
    require(model.addSupportConstraint(QStringLiteral("s"), subnodeId, translations, subnode->localCoord, rotations) > 0,
            QStringLiteral("support"));
}

int addLine(GuiModel& model, int a, int b, const QString& role, double area) {
    const double length = model.sequenceLengthPrecise({a, b});
    const int id = model.addElement(QStringLiteral("line"), std::vector<int>{a, b}, 1, role, 2.06e11 * area / length, length);
    require(id > 0 && model.updateElementMaterial(id, 2.06e11, area, 0.0), QStringLiteral("line element"));
    return id;
}

const Service::MemberDesignCheck& checkFor(const Service::Result& result, const QString& kind, int id) {
    for (const auto& check : result.designChecks) {
        if (check.targetKind == kind && check.targetId == id) {
            return check;
        }
    }
    throw std::runtime_error(QStringLiteral("no design check for %1 %2").arg(kind).arg(id).toStdString());
}

Service::Options baseOptions(int loadGroupId) {
    Service::Options options;
    Service::LoadCase loadCase;
    loadCase.name = QStringLiteral("P");
    loadCase.loadFactors.push_back({loadGroupId, 1.0});
    options.loadCases.push_back(loadCase);
    options.designCode = QStringLiteral("gb50017");
    options.steelGrade = QStringLiteral("Q235");
    options.beamAllowableStress = 215.0e6;
    options.lineAllowableStress = 215.0e6;
    options.targetUtilization = 0.85;
    options.applyFinalSections = true;
    options.solverOptions = defaultStaticOptions();
    options.solverOptions.solverAlgorithm = QStringLiteral("damped_newton");
    return options;
}

// 墙上托架：水平压杆 B–C（4 m）+ 斜拉索 A–C（5 m），C 点竖向荷载 P。
// 小变形下 T = 5P/3，压杆 N = −4P/3。
struct Bracket {
    GuiModel model;
    int cableId = 0;
    int strutId = 0;
    int groupId = 0;
};

Bracket makeBracket(double loadZ, double initialArea) {
    Bracket bracket;
    GuiModel& model = bracket.model;
    const int a = addNode(model, {0.0, 0.0, 3.0});
    const int b = addNode(model, {0.0, 0.0, 0.0});
    const int c = addNode(model, {4.0, 0.0, 0.0});
    support(model, a, {true, true, true});
    support(model, b, {true, true, true});
    support(model, c, {false, true, false});
    bracket.cableId = addLine(model, a, c, QStringLiteral("Cable"), initialArea);
    bracket.strutId = addLine(model, b, c, QStringLiteral("Strut"), initialArea);
    bracket.groupId = model.addLoadGroup(QStringLiteral("P"));
    require(model.addPointLoad(QStringLiteral("P"), c, bracket.groupId, QVector3D(0.0f, 0.0f, static_cast<float>(loadZ))) > 0,
            QStringLiteral("point load"));
    return bracket;
}

double gradeStrength(double thickness, double* fy) {
    double f = 0.0;
    gbSteelStrength(QStringLiteral("Q235"), thickness, &f, fy);
    return f;
}

// 独立按 GB 50017 轴压稳定 + JGJ 7 长细比 + 径厚比求最轻的 CHS（Q235，b 类，μ=1）。
QString expectedLightestStrut(double compression, double length, double target) {
    QString best;
    double bestMass = std::numeric_limits<double>::infinity();
    for (const QJsonValue& value : gt::sections::circularTubeLibraryItems()) {
        const QJsonObject item = value.toObject();
        const double area = item.value(QStringLiteral("area_m2")).toDouble();
        const double i = item.value(QStringLiteral("radiusOfGyration_m")).toDouble();
        const double t = item.value(QStringLiteral("thickness_m")).toDouble();
        const double d = item.value(QStringLiteral("outerDiameter_m")).toDouble();
        double fy = 0.0;
        const double f = gradeStrength(t, &fy);
        const double lambda = length / i;
        const double phi = gbStabilityFactorPhi(lambda, fy, 2.06e11, QStringLiteral("b"));
        const double utilization = compression / (phi * area * f);
        const bool ok = utilization <= target + 1e-9 && lambda <= 180.0 && d / t <= 100.0 * 235.0e6 / fy;
        const double mass = item.value(QStringLiteral("massPerLength_kg_per_m")).toDouble();
        if (ok && mass < bestMass) {
            bestMass = mass;
            best = item.value(QStringLiteral("name")).toString();
        }
    }
    return best;
}

QString expectedLightestCable(double tension, double resistanceFactor, double target) {
    QString best;
    double bestMass = std::numeric_limits<double>::infinity();
    for (const QJsonValue& value : gt::sections::cableLibraryItems()) {
        const QJsonObject item = value.toObject();
        const double breaking = item.value(QStringLiteral("breakingForce_N")).toDouble();
        const double mass = item.value(QStringLiteral("massPerLength_kg_per_m")).toDouble();
        if (tension * resistanceFactor / breaking <= target + 1e-9 && mass < bestMass) {
            bestMass = mass;
            best = item.value(QStringLiteral("name")).toString();
        }
    }
    return best;
}

void testCodeFormulas() {
    // GB 50017-2017 附录 D 表 D.0.2（b 类）/D.0.1（a 类）/D.0.3（c 类）：Q235，λ=100 → 0.555 / 0.638 / 0.463。
    require(near(gbStabilityFactorPhi(100.0, 235e6, 2.06e11, "b"), 0.555, 0.002), "phi b-curve lambda 100");
    require(near(gbStabilityFactorPhi(100.0, 235e6, 2.06e11, "a"), 0.638, 0.002), "phi a-curve lambda 100");
    require(near(gbStabilityFactorPhi(100.0, 235e6, 2.06e11, "c"), 0.463, 0.002), "phi c-curve lambda 100");
    require(near(gbStabilityFactorPhi(150.0, 235e6, 2.06e11, "b"), 0.308, 0.002), "phi b-curve lambda 150");

    double f = 0.0;
    double fy = 0.0;
    require(gbSteelStrength("Q355", 0.010, &f, &fy) && near(f, 305e6, 1) && near(fy, 355e6, 1), "Q355 t<=16");
    require(gbSteelStrength("q355", 0.020, &f, &fy) && near(f, 295e6, 1) && near(fy, 345e6, 1), "Q355 16<t<=40");
    require(gbSteelStrength("Q235", 0.050, &f, &fy) && near(f, 200e6, 1) && near(fy, 215e6, 1), "Q235 t>40");
    require(!gbSteelStrength("S355", 0.010, &f, &fy), "unknown grade rejected");

    DesignCodeParameters code;
    code.codeKey = "gb50017";
    code.steelGrade = "Q355";
    // 薄壁管 Φ500×5（D/t=100 > 100εk²=66.2）受压：径厚比控制。
    DesignMemberCheck thin;
    thin.axialCompression = 1.0e5;
    thin.outerDiameter = 0.5;
    thin.wallThickness = 0.005;
    thin.area = 3.14159265358979323846 / 4.0 * (0.5 * 0.5 - 0.49 * 0.49);
    thin.gyrationRadius = std::sqrt(0.5 * 0.5 + 0.49 * 0.49) / 4.0;
    thin.length = 3.0;
    thin.designStrength = 215e6;
    DesignCheckDetail detail = evaluateDesignMember(code, thin);
    require(detail.governing == "local_buckling", "thin tube governed by D/t, got " + detail.governing);
    require(near(detail.utilization, 100.0 / (100.0 * 235.0 / 355.0), 1e-6), "D/t utilization");
    require(near(detail.designStrength, 305e6, 1), "grade overrides allowable stress");
    code.checkLocalBuckling = false;
    require(evaluateDesignMember(code, thin).governing != "local_buckling", "D/t check can be disabled");

    // 压弯构件 90εk² < D/t ≤ 100εk²：γm 取 1.0；D/t 小时 γm 取 1.15。
    code.checkLocalBuckling = true;
    DesignMemberCheck bending;
    bending.bendingMoment = 1.0e4;
    bending.area = 0.002;
    bending.sectionModulus = 1.0e-4;
    bending.designStrength = 215e6;
    bending.outerDiameter = 0.3;
    bending.wallThickness = 0.3 / 63.0; // Q355: 90εk²=59.6 < 63 < 66.2
    require(near(evaluateDesignMember(code, bending).gammaM, 1.0, 1e-12), "gammaM 1.0 beyond S3");
    bending.wallThickness = 0.3 / 40.0;
    require(near(evaluateDesignMember(code, bending).gammaM, 1.15, 1e-12), "gammaM 1.15 within S3");
    bending.axialTension = 0.0;
    require(evaluateDesignMember(code, bending).slendernessLimit == 0.0, "pure bending skips slenderness limit");

    // 长细比超限：λ/[λ] 控制。
    DesignMemberCheck slender;
    slender.axialTension = 1.0;
    slender.area = 1e-3;
    slender.gyrationRadius = 0.01;
    slender.length = 4.0;
    slender.designStrength = 215e6;
    detail = evaluateDesignMember(code, slender);
    require(detail.governing == "slenderness" && near(detail.utilization, 400.0 / 300.0, 1e-9), "tension slenderness limit");

    // "none" 保持名义应力比。
    DesignCodeParameters none;
    DesignMemberCheck nominal;
    nominal.axialCompression = 1.0e5;
    nominal.area = 1e-3;
    nominal.designStrength = 200e6;
    require(near(designMemberUtilization(none, nominal), 0.5, 1e-12), "nominal utilization unchanged");
}

void testBracketSizing() {
    const double load = -300.0e3;
    Bracket bracket = makeBracket(load, 1.0e-3);
    GuiModel optimized;
    const Service::Result result = Service::run(bracket.model, baseOptions(bracket.groupId), &optimized);
    require(result.ok, "bracket optimization ok: " + result.message);
    require(result.designSatisfied, "bracket design satisfied: " + result.message);
    require(result.finalVerificationAnalyzed, "bracket design verified on final forces");

    const auto& cable = checkFor(result, "line", bracket.cableId);
    require(cable.memberType == "cable" && cable.governing == "cable_breaking", "cable check type");
    require(near(cable.axialForce, 500.0e3, 15.0e3), QStringLiteral("cable tension ~500 kN, got %1").arg(cable.axialForce));
    // 由大往小减截面时按减小目标 0.75（= 0.85 − 0.1）选，由小往大时按 0.85 选：两端都是合法终点。
    const QString expectedCable = expectedLightestCable(cable.axialForce, 2.0, 0.85);
    const QString expectedCableFromAbove = expectedLightestCable(cable.axialForce, 2.0, 0.75);
    require(cable.sectionName == expectedCable || cable.sectionName == expectedCableFromAbove,
            QStringLiteral("cable sized by breaking force only: got %1 expected %2 or %3")
                .arg(cable.sectionName, expectedCable, expectedCableFromAbove));
    // 旧实现把杆的允许应力也加给索（σ ≤ 160/2 MPa），会选到 Ftk 十几 MN 的索。
    require(cable.breakingForce < 2.0e6, "cable not oversized by strut allowable stress");

    const auto& strut = checkFor(result, "line", bracket.strutId);
    require(strut.memberType == "strut" && strut.governing == "stability", "strut governed by stability, got " + strut.governing);
    require(strut.axialForce < 0.0 && near(strut.axialForce, -400.0e3, 15.0e3), "strut compression ~400 kN");
    require(strut.phi < 1.0 && strut.slenderness > 0.0 && near(strut.length, 4.0, 0.05), "strut phi and slenderness reported");
    const QString expectedStrut = expectedLightestStrut(-strut.axialForce, 4.0, 0.85);
    require(strut.sectionName == expectedStrut,
            QStringLiteral("strut is lightest code-satisfying tube: got %1 expected %2").arg(strut.sectionName, expectedStrut));
    require(strut.utilization <= 0.85 + 1e-6, "strut within target utilization");

    const Element* written = optimized.findElement(bracket.cableId);
    require(written != nullptr && written->sectionName == cable.sectionName, "final cable section written to model");

    // 名义应力比模式下索同样只按破断力选型（初始截面很小，由小往大选到 0.85 端）。
    Bracket small = makeBracket(load, 1.0e-4);
    Service::Options none = baseOptions(small.groupId);
    none.designCode = "none";
    const Service::Result nominal = Service::run(small.model, none, nullptr);
    require(nominal.ok, "nominal run ok: " + nominal.message);
    const auto& nominalCable = checkFor(nominal, "line", small.cableId);
    require(nominalCable.sectionName == expectedLightestCable(nominalCable.axialForce, 2.0, 0.85),
            "nominal mode cable sized up by breaking force, got " + nominalCable.sectionName);
}

void testCapacityExceededAndSlack() {
    // 压杆 8 MN 远超库内最大钢管承载力：流程完成但验算不通过，并标记超出截面库。
    Bracket heavy = makeBracket(-6.0e6, 1.0e-2);
    const Service::Result result = Service::run(heavy.model, baseOptions(heavy.groupId), nullptr);
    require(result.ok, "heavy run completes: " + result.message);
    require(!result.designSatisfied && result.failedMemberCount >= 1, "heavy design reported as failing");
    const auto& strut = checkFor(result, "line", heavy.strutId);
    require(!strut.passed && strut.capacityExceeded && strut.utilization > 1.0, "strut capacity exceeded flagged");
    require(result.capacityExceededCount >= 1 && result.message.contains("FAIL"), "summary reports failure");

    // 荷载反向：索受压即松弛。
    Bracket uplift = makeBracket(+100.0e3, 1.0e-3);
    const Service::Result slack = Service::run(uplift.model, baseOptions(uplift.groupId), nullptr);
    require(slack.ok, "uplift run ok: " + slack.message);
    const auto& cable = checkFor(slack, "line", uplift.cableId);
    require(cable.slack && !cable.passed && cable.slackLoadCase == "P", "compressed cable reported slack");
    require(slack.slackCableCount == 1 && !slack.designSatisfied, "slack cable fails the design");
}

// 竖向柱拆成 4 段共线梁单元：长细比必须按 8 m 整根构件计算。
void testSubdividedColumnLength(bool bracedAtMid) {
    GuiModel model;
    std::vector<int> nodes;
    for (int index = 0; index <= 4; ++index) {
        nodes.push_back(addNode(model, {0.0, 0.0, 2.0 * index}));
    }
    support(model, nodes.front(), {true, true, true}, {true, true, true});
    support(model, nodes.back(), {true, true, false});
    std::vector<int> beams;
    for (int index = 0; index < 4; ++index) {
        const int id = model.addBeamElement(QStringLiteral("b"), nodes[index], nodes[index + 1],
                                            2.06e11, 2.4e-3, 7.0e-6, 7.0e-6, 1.4e-5, 0.0, 0.3);
        require(id > 0, "beam element");
        beams.push_back(id);
    }
    if (bracedAtMid) {
        const int anchor = addNode(model, {3.0, 0.0, 4.0});
        support(model, anchor, {true, true, true});
        addLine(model, nodes[2], anchor, QStringLiteral("Strut"), 1e-3);
    }
    const int group = model.addLoadGroup(QStringLiteral("P"));
    model.addPointLoad(QStringLiteral("P"), nodes.back(), group, QVector3D(0.0f, 0.0f, -200.0e3f));
    Service::Options options = baseOptions(group);
    options.optimizeLineElements = false;
    options.beamElementIds = beams;
    const Service::Result result = Service::run(model, options, nullptr);
    require(result.ok, "column run ok: " + result.message);
    for (int id : beams) {
        const auto& check = checkFor(result, "beam", id);
        const double expected = bracedAtMid ? 4.0 : 8.0;
        require(near(check.length, expected, 1e-6),
                QStringLiteral("beam %1 member length %2, expected %3").arg(id).arg(check.length).arg(expected));
        require(check.governing == "stability", "column governed by stability");
    }
}

// 悬臂梁端部同时受 y、z 向荷载：根部弯矩应取合成值 P·L·√2，而非分量最大值 P·L。
void testBiaxialMomentResultant() {
    GuiModel model;
    const int base = addNode(model, {0.0, 0.0, 0.0});
    const int tip = addNode(model, {2.0, 0.0, 0.0});
    support(model, base, {true, true, true}, {true, true, true});
    const int beam = model.addBeamElement(QStringLiteral("b"), base, tip, 2.06e11, 4.0e-3, 2.0e-5, 2.0e-5, 4.0e-5, 0.0, 0.3);
    const int group = model.addLoadGroup(QStringLiteral("P"));
    model.addPointLoad(QStringLiteral("P"), tip, group, QVector3D(0.0f, 1.0e3f, 1.0e3f));
    Service::Options options = baseOptions(group);
    options.optimizeLineElements = false;
    options.maxIterations = 1;
    const Service::Result result = Service::run(model, options, nullptr);
    require(result.ok, "cantilever run ok: " + result.message);
    const auto& check = checkFor(result, "beam", beam);
    require(near(check.bendingMoment, 2.0e3 * std::sqrt(2.0), 0.03 * 2.0e3 * std::sqrt(2.0)),
            QStringLiteral("resultant moment %1, expected %2").arg(check.bendingMoment).arg(2.0e3 * std::sqrt(2.0)));
}

} // namespace

int main(int argc, char** argv) {
    QCoreApplication app(argc, argv);
    QTextStream out(stdout);
    try {
        testCodeFormulas();
        testBracketSizing();
        testCapacityExceededAndSlack();
        testSubdividedColumnLength(false);
        testSubdividedColumnLength(true);
        testBiaxialMomentResultant();
    } catch (const std::exception& error) {
        out << "FAILED after " << checks << " checks: " << QString::fromUtf8(error.what()) << "\n";
        return 1;
    }
    out << "section design check tests passed (" << checks << " checks)\n";
    return 0;
}
