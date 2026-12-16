// 整体稳定系数端到端测试：真实建模 + 真实静力求解器，与解析解对比。
// 需要链接完整求解器（CasADi/MKL 等），因此不在 tests/CMakeLists.txt 的轻量目标里。
#include "analysis/FormFindingModelBuilder.h"
#include "analysis/FormFindingService.h"
#include "analysis/GlobalStabilityAnalysisService.h"
#include "postprocessing/MainWindowPostProcessingHelpers.h"

#include <QCoreApplication>
#include <QTextStream>
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

namespace {
using namespace gt::model;
using namespace gt::analysis;
using gt::math::Matrix;
using gt::math::Vector;
using gt::math::Vector3;

int failures = 0;

void check(bool ok, const std::string& message) {
    if (!ok) {
        ++failures;
        QTextStream(stdout) << "    FAIL: " << QString::fromStdString(message) << "\n";
    }
}

int addNode(GuiModel& model, const Vector3& coordinate) {
    const int owner = model.addSingleNodePrecise(QStringLiteral("n"), coordinate);
    return model.findGeneralizedNode(owner)->subnodes.front().id;
}

void fix(GuiModel& model, int subnodeId, std::array<bool, 3> t, std::array<bool, 3> r = {false, false, false}) {
    model.addSupportConstraint(QStringLiteral("s"), subnodeId, t, model.findSubnode(subnodeId)->localCoord, r);
}

GlobalStabilityResult analyze(const GuiModel& model, int group, GlobalStabilityOptions options) {
    FormFindingOptions design;
    design.solverAlgorithm = QStringLiteral("improved_lm");
    design.stepTolerance = 1.0e-8;
    design.considerLoads = true;
    design.activeLoadGroupIds = {group};
    options.geometryUpdater = [](const GuiModel& source, const Matrix& table, GuiModel* out) {
        return gt::mainwindow_post::buildStabilityPreviewModel(source, table, out);
    };
    return GlobalStabilityAnalysisService::analyze(model, design, Vector(), options);
}

void print(const char* name, const GlobalStabilityResult& r) {
    QTextStream out(stdout);
    out << name << ": lambda1=" << r.linearFactor << " K=" << r.nonlinearFactor
        << (r.nonlinearIsLowerBound ? " (lower bound)" : "") << " designDisp=" << r.designMaxDisplacement << "\n";
    for (const auto& run : r.nonlinearRuns) {
        out << "    sign " << run.imperfectionSign << " K=" << run.criticalFactor << " " << run.terminationReason
            << " solves=" << run.solveCount << " accepted=" << run.acceptedLoadFactors.size() << "\n";
    }
    for (const QString& w : r.warnings) {
        out << "    warning: " << w << "\n";
    }
}

// 两杆浅拱（杆件为线单元，工程应变）。restScale 为原长与几何长之比：不等于 1 时模型几何不是平衡几何。
struct Truss {
    GuiModel model;
    int group = 0;
};

Truss vonMises(double h, double ea, double p, double restScale) {
    Truss t;
    const int a = addNode(t.model, {-10, 0, 0});
    const int b = addNode(t.model, {10, 0, 0});
    const int c = addNode(t.model, {0, 0, h});
    fix(t.model, a, {true, true, true});
    fix(t.model, b, {true, true, true});
    fix(t.model, c, {false, true, false});
    const double l0 = std::hypot(10.0, h) * restScale;
    t.model.addElement(QStringLiteral("e1"), a, c, 1, QStringLiteral("Strut"), ea, l0);
    t.model.addElement(QStringLiteral("e2"), b, c, 1, QStringLiteral("Strut"), ea, l0);
    t.group = t.model.addLoadGroup(QStringLiteral("design"));
    t.model.addPointLoad(QStringLiteral("p"), c, t.group, QVector3D(0, 0, static_cast<float>(-p)));
    return t;
}

double vonMisesLimit(double h, double ea, double p, double restScale) {
    const double l0 = std::hypot(10.0, h) * restScale;
    double best = 0.0;
    for (double z = 0.0; z < 2.0 * h; z += h * 1.0e-5) {
        const double l = std::hypot(10.0, z);
        best = std::max(best, 2.0 * ea * (l0 - l) / l0 * z / l);
    }
    return best / p;
}

void runVonMises(const char* name, double p, double restScale) {
    const double ea = 1.0e7;
    const Truss t = vonMises(1.0, ea, p, restScale);
    const double exact = vonMisesLimit(1.0, ea, p, restScale);
    GlobalStabilityOptions options;
    options.imperfectionMode = QStringLiteral("none");
    options.maxLoadFactor = 3.0 * exact;
    const auto r = analyze(t.model, t.group, options);
    print(name, r);
    QTextStream(stdout) << "    exact limit " << exact << "\n";
    check(std::abs(r.nonlinearFactor / exact - 1.0) < options.loadFactorTolerance,
          std::string(name) + ": sampled peak is within requested load tolerance");
    const auto& run = r.nonlinearRuns.at(0);
    check(run.terminationReason == QStringLiteral("arc_peak"), std::string(name) + ": detected fold");
    check(!run.acceptedLoadFactors.empty() && run.acceptedLoadFactors.back() < 0.7 * exact,
          std::string(name) + ": converged path extends past the peak");
    check(run.acceptedNodeTables.size() == run.acceptedLoadFactors.size(),
          std::string(name) + ": geometry stored for each accepted point");
}

void testVonMises() { runVonMises("Von Mises", 500.0, 1.0); }

// 模型几何远离无荷载平衡（原长偏长 0.3%，拱自行抬高）：首级位移里不能混入预应力引起的位移。
void testPrestressOffset() { runVonMises("Von Mises, geometry off equilibrium", 5.0, 1.003); }

struct Column {
    GuiModel model;
    int group = 0;
    std::vector<int> beams;
    double euler = 0.0;
};

Column column(double length, double radius, int n, double p, bool restrained) {
    Column c;
    const double e = 2.06e11;
    const double area = 4.0e-3;
    const double iw = area * radius * radius;
    std::vector<int> nodes;
    for (int i = 0; i <= n; ++i) {
        nodes.push_back(addNode(c.model, {0, 0, length * i / n}));
    }
    fix(c.model, nodes.front(), {true, true, true}, {false, false, true});
    fix(c.model, nodes.back(), {true, true, restrained});
    for (int i = 0; i < n; ++i) {
        c.beams.push_back(c.model.addBeamElement(QStringLiteral("b"), nodes[i], nodes[i + 1], e, area, iw, 4.0 * iw,
                                                 2.0 * iw, 0.0, 0.3, true, Vector3(1, 0, 0)));
    }
    c.group = c.model.addLoadGroup(QStringLiteral("design"));
    if (p > 0.0) {
        c.model.addPointLoad(QStringLiteral("p"), nodes.back(), c.group, QVector3D(0, 0, static_cast<float>(-p)));
    }
    const double pi = std::acos(-1.0);
    c.euler = pi * pi * e * iw / (length * length);
    return c;
}

void testPerfectColumn() {
    const double euler = column(10.0, 0.1, 10, 0.0, false).euler;
    const Column c = column(10.0, 0.1, 10, euler / 5.0, false);
    GlobalStabilityOptions options;
    options.imperfectionMode = QStringLiteral("none");
    const auto r = analyze(c.model, c.group, options);
    print("Perfect column (L/r=100)", r);
    check(std::abs(r.linearFactor / 5.0 - 1.0) < 0.03, "perfect column linear factor");
    check(std::abs(r.nonlinearFactor / 5.0 - 1.0) < 0.03, "perfect column nonlinear factor");
}

// 细长压杆加 L/300 弯曲缺陷：完善结构只有轴向压缩位移，缺陷结构是弯曲位移，两者量级相差很大。
// 弹性压杆过欧拉荷载后仍稳定（后屈曲硬化），K 至少应接近欧拉荷载，不能在首级就被当成突跳。
void testSlenderColumn() {
    const double euler = column(10.0, 0.04, 10, 0.0, false).euler;
    const Column c = column(10.0, 0.04, 10, euler / 5.0, false);
    const auto r = analyze(c.model, c.group, GlobalStabilityOptions());
    print("Slender column (L/r=250, imperfection L/300)", r);
    check(std::abs(r.linearFactor / 5.0 - 1.0) < 0.02, "slender column linear factor");
    check(r.nonlinearFactor > 4.0, "imperfect slender column must not be rejected at the first step");
    check(r.nonlinearRuns.size() == 2, "both imperfection directions were analyzed");
    Matrix firstOffsets;
    for (const auto& run : r.nonlinearRuns) {
        if (run.acceptedLoadFactors.empty() || run.acceptedLoadFactors.front() != 0.0
            || run.acceptedNodeTables.empty()) {
            check(false, "missing unloaded equilibrium for imperfect column");
            continue;
        }
        // The perfect column lies on the z axis. Its stress-free, imperfect shape
        // must still have the prescribed lateral offset after the zero-load solve.
        const Matrix offsets = run.acceptedNodeTables.front().middleCols(1, 2);
        const double amplitude = 10.0 / 300.0;
        check(std::abs(offsets.rowwise().norm().maxCoeff() - amplitude) < 0.01 * amplitude,
              "unloaded beam retains L/300 lateral imperfection");
        if (firstOffsets.size() == 0) firstOffsets = offsets;
        else check((firstOffsets + offsets).rowwise().norm().maxCoeff() < 0.01 * amplitude,
                   "positive and negative imperfections are opposite shapes");
    }
}

// 两端不可伸缩的直杆升温：轴压力 EAαΔT，临界 ΔT = π²/(α (L/r)²)。切线刚度随温度荷载系数变化。
void testThermalColumn() {
    Column c = column(10.0, 0.1, 10, 0.0, true);
    std::vector<TemperatureLoadTarget> targets;
    for (int id : c.beams) {
        targets.push_back({TemperatureLoadTargetKind::BeamElement, id});
    }
    const double alpha = 1.2e-5;
    const double pi = std::acos(-1.0);
    const double critical = pi * pi / (alpha * 100.0 * 100.0);
    c.model.addTemperatureLoad(QStringLiteral("t"), targets, c.group, critical / 5.0, alpha);
    GlobalStabilityOptions options;
    options.imperfectionMode = QStringLiteral("none");
    options.maxLoadFactor = 10.0;
    const auto r = analyze(c.model, c.group, options);
    print("Thermal column", r);
    check(std::abs(r.linearFactor / 5.0 - 1.0) < 0.03, "thermal column linear factor");
    check(std::abs(r.nonlinearFactor / 5.0 - 1.0) < 0.03, "thermal column nonlinear factor");
}

} // namespace

int main(int argc, char** argv) {
    QCoreApplication app(argc, argv);
    for (void (*test)() : {testVonMises, testPrestressOffset, testPerfectColumn, testSlenderColumn, testThermalColumn}) {
        try {
            test();
        } catch (const std::exception& ex) {
            ++failures;
            QTextStream(stdout) << "    EXCEPTION: " << ex.what() << "\n";
        }
    }
    QTextStream(stdout) << (failures == 0 ? "global stability service tests passed\n"
                                          : "global stability service tests FAILED\n");
    return failures == 0 ? 0 : 1;
}
