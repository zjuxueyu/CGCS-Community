// tests/run_solid_modeling_integration_tests.py --source tests/SealedGasPerformanceTests.cpp
// Optional executable arguments: --benchmark (450 faces), --baseline or --optimized
// (one path only), --dump (all components), --fine (9,960 faces, optimized only).
#include "analysis/FormFindingService.h"
#include "templates/InflatableCapsuleTemplateService.h"

#include <Eigen/Geometry>
#include <QCoreApplication>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <map>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

namespace {
using namespace gt::analysis;
using gt::math::Vector3;
using gt::model::GuiModel;
using Values = std::map<std::string, std::vector<double>>;

void check(bool ok, const std::string& message) {
    if (!ok) throw std::runtime_error(message);
}

int cable(GuiModel& model) {
    model.addSingleNode("A", {});
    model.addSingleNode("B", {1, 0, 0});
    model.addSupportConstraint("Fixed", 1, {true, true, true}, {});
    model.addSupportConstraint("Guide", 2, {false, true, true}, {1, 0, 0});
    const int group = model.addLoadGroup("External");
    check(model.addElement("Tie", 1, 2, 1, "Cable", 10000., 1.) > 0 &&
              model.addPointLoad("Pull", 2, group, {25, 0, 0}) > 0,
          "Cable setup failed");
    return group;
}

// Two tetrahedra share a mobile apex. Their volume gradients overlap, which
// exercises the cross terms in the normal equations for several chambers.
int doubleChamber(GuiModel& model) {
    const int group = model.addLoadGroup("Chambers");
    model.addSingleNode("Apex", {0, 0, 1});
    model.addSupportConstraint("Vertical", 1, {true, true, false}, {0, 0, 1});
    for (int i = 0; i < 2; ++i) {
        const float z = 2.f * i;
        const int a = 2 + 3 * i;
        for (QVector3D p : {QVector3D(0, 0, z), QVector3D(1, 0, z), QVector3D(0, 1, z)}) {
            const int id = model.addSingleNode("Base", p);
            model.addSupportConstraint("Fixed", id, {true, true, true}, p);
        }
        std::vector<int> faces;
        for (const auto& face :
             std::vector<std::vector<int>>{{a, a + 2, a + 1}, {a, a + 1, 1}, {a, 1, a + 2}, {a + 1, a + 2, 1}}) {
            faces.push_back(model.addMembraneElement("Face", face, 1, 50000., 0., .3, {}, 0., 5.e7, .001, 0.));
            check(faces.back() > 0, "Cannot create tetrahedron");
        }
        const int id = model.addInflationLoad("Gas", faces, group, gt::model::InflationPressureMode::SealedGas,
                                              i ? 600. : 1500., 101325., 1. / 6., 293.15, i ? 1.e-4 : 1.e-6,
                                              gt::model::InflationClosureMode::ClosedSurface, false);
        check(id > 0, "Cannot create inflation load");
    }
    return group;
}

int capsule(GuiModel& model, bool gas, int mesh) {
    gt::templates::InflatableCapsuleTemplateOptions opts;
    if (gas) opts.pressureMode = "sealed_gas";
    if (mesh) {
        opts.meshDensity.clear();
        opts.explicitAxialDivisions = opts.explicitCapDivisions = opts.explicitCircumferentialDivisions = true;
        opts.axialDivisions = 2 * mesh;
        opts.capDivisions = mesh;
        opts.circumferentialDivisions = std::max(8, 3 * mesh);
        opts.cutAwareCapMesh = false;
    }
    const auto result = gt::templates::createInflatableCapsule(model, opts);
    check(result.ok && result.inflationLoadId > 0, "Capsule creation failed");
    return result.loadGroupId;
}

Values collect(const FormFindingResult& result) {
    const auto& t = result.tables;
    Values out;
    check(result.dofNumber == 3 * t.nodeTable.rows() && result.constraintNumber == t.constraintTable.rows() &&
              result.solution.size() == result.dofNumber + result.constraintNumber &&
              result.residual.size() == result.solution.size(),
          "Unexpected auxiliary DOFs in physical result");
    for (int i = 0; i < t.nodeTable.rows(); ++i) {
        const Vector3 p = result.solvedSubnodeCoords.at(t.solverNodeToSubnodeId.at(i));
        for (int j = 0; j < 3; ++j) {
            out["xyz"].push_back(p[j]);
            out["displacement"].push_back(p[j] - t.nodeTable(i, j + 1));
        }
    }
    // All constraints in these fixtures are single-axis supports.
    for (int j = 0; j < result.constraintNumber; ++j)
        out["reaction"].push_back(-result.solution[result.dofNumber + j]);
    const std::set<int> membrane(t.membraneElementIds.begin(), t.membraneElementIds.end());
    for (size_t j = 0; j < t.modelElementIds.size(); ++j)
        out[membrane.count(t.modelElementIds[j]) ? "membrane" : "cable"].push_back(result.elementForces.at(j));
    for (const auto& load : t.inflationLoadRecords) {
        double volume = 0.;
        for (const auto* mesh : {&load.membraneTriangles, &load.capTriangles}) {
            for (const auto& tri : *mesh) {
                const auto point = [&](int i) {
                    return result.solvedSubnodeCoords.at(t.solverNodeToSubnodeId.at(tri[i] - 1));
                };
                volume += point(0).dot(point(1).cross(point(2))) / 6.;
            }
        }
        check(volume > 0., "Nonpositive final volume");
        out["volume"].push_back(volume);
        const bool gas = load.pressureMode == InflationPressureMode::SealedGas;
        out["gauge"].push_back(gas ? (load.externalPressure + load.initialGaugePressure) * load.referenceVolume /
                                             std::hypot(volume, load.volumeRegularization) -
                                         load.externalPressure
                                   : load.initialGaugePressure);
    }
    for (double r : result.residual)
        out["residual"].push_back(r);
    out["rms"].push_back(convergenceResidualRmsNorm(result));
    return out;
}

Values solve(const GuiModel& model, int group, const QString& algorithm, bool optimized, int gasCount,
             const QStringList& flags) {
    check(qputenv("GT_DISABLE_SEALED_GAS_LOW_RANK", optimized ? "0" : "1"), "Cannot set gas switch");
    FormFindingOptions opts;
    opts.solverAlgorithm = algorithm;
    opts.considerLoads = true;
    opts.activeLoadGroupIds = {group};
    opts.maxIterations = 60;
    double build = 0.;
    opts.stageCallback = [&](const QString& stage, double ms) {
        if (stage == "build_casadi_system") build += ms;
    };
    const auto start = std::chrono::steady_clock::now();
    const auto result = FormFindingService::run(model, opts);
    const double elapsed =
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
    const auto& o = result.output;
    std::cout << "path=" << (optimized ? "optimized" : "baseline")
              << " method=" << o.linearSolveMethod.toStdString() << " ms=" << elapsed << " build=" << build
              << " normal=" << o.normalEquationTimeMs << " linear=" << o.linearSolveTimeMs
              << " iter=" << o.iterations << " exit=" << result.exitFlag
              << " rms=" << convergenceResidualRmsNorm(result) << '\n';
    check(result.exitFlag > 0 && convergenceResidualRmsNorm(result) <= 1.e-5, "Did not reach tolerance");
    const auto& loads = result.tables.inflationLoadRecords;
    check(loads.size() == model.inflationLoads().size(), "Missing pressure load");
    check(std::count_if(loads.begin(), loads.end(),
                        [](const auto& load) { return load.pressureMode == InflationPressureMode::SealedGas; }) ==
              gasCount,
          "Unexpected number of sealed chambers");
    check(o.linearSolveMethod.contains("low_rank") == (optimized && gasCount > 0), "Wrong linear solve path");
    auto values = collect(result);
    const bool dump = flags.contains("--dump");
    for (const auto& [key, v] : values) {
        if (dump) std::cout << "DATA " << key;
        for (double x : v) {
            check(std::isfinite(x), "Nonfinite " + key);
            if (dump) std::cout << ' ' << x;
        }
        if (dump) std::cout << '\n';
    }
    return values;
}

void compare(const Values& ref, const Values& actual, bool gas) {
    const std::map<std::string, double> tolerances{{"xyz", 1.e-8},      {"displacement", 1.e-8}, {"cable", 1.e-3},
                                                   {"membrane", 1.e-3}, {"reaction", 1.e-3},     {"volume", 1.e-7},
                                                   {"gauge", 1.e-4},    {"residual", 1.e-4},     {"rms", 1.e-5}};
    check(ref.size() == actual.size(), "Field layout changed");
    std::cout << "maxDiff";
    for (const auto& [key, v] : ref) {
        const auto& w = actual.at(key);
        check(v.size() == w.size(), "Mismatched " + key);
        double error = 0.;
        for (size_t i = 0; i < v.size(); ++i)
            error = std::max(error, std::abs(v[i] - w[i]));
        std::cout << ' ' << key << '=' << error;
        check(error <= (gas ? tolerances.at(key) : 0.), "Changed " + key);
    }
    std::cout << '\n';
}
} // namespace

int main(int argc, char** argv) try {
    QCoreApplication app(argc, argv);
    const QStringList flags = app.arguments();
    const bool fine = flags.contains("--fine");
    check(!(flags.contains("--baseline") && (fine || flags.contains("--optimized"))), "Conflicting modes");
    check(!fine || qEnvironmentVariableIsEmpty("GT_DISABLE_ELEMENT_AD"), "Fine mesh requires local AD");
    std::cout << std::unitbuf << std::setprecision(17);
    for (const QString& algorithm : {QString("improved_lm"), QString("damped_newton")}) {
        const auto run = [&](const char* name, int gasCount, const auto& setup) {
            GuiModel model;
            const int group = setup(model);
            std::cout << "case=" << name << " algorithm=" << algorithm.toStdString() << '\n';
            Values ref;
            if (!fine && !flags.contains("--optimized"))
                ref = solve(model, group, algorithm, false, gasCount, flags);
            if (!flags.contains("--baseline")) {
                const auto actual = solve(model, group, algorithm, true, gasCount, flags);
                if (!ref.empty()) compare(ref, actual, gasCount > 0);
            }
        };
        if (!fine && !flags.contains("--benchmark")) {
            run("cable", 0, cable);
            run("constant", 0, [](GuiModel& m) { return capsule(m, false, 2); });
            run("double", 2, doubleChamber);
            run("small", 1, [](GuiModel& m) { return capsule(m, true, 2); });
        } else {
            run(fine ? "fine" : "benchmark", 1, [=](GuiModel& m) { return capsule(m, true, fine ? 0 : 5); });
        }
    }
    return 0;
} catch (const std::exception& e) {
    std::cerr << "FAILED: " << e.what() << '\n';
    return 1;
}
