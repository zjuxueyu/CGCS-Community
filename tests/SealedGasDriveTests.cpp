// Exercise the legacy volume-delta driver, including compact output frames.
#include "analysis/DrivenSimulationService.h"
#include <QCoreApplication>
#include <algorithm>
#include <array>
#include <cmath>
#include <iostream>
#include <stdexcept>

namespace {
using namespace gt::analysis;

void check(bool ok, const char* why) {
    if (!ok) throw std::runtime_error(why);
}

void compareHistory(const QString& algorithm, bool duplicate, bool timed) {
    gt::model::GuiModel model;
    const std::array<QVector3D, 4> points = {
        QVector3D(), QVector3D(1,0,0), QVector3D(0,1,0), QVector3D(0,0,1)};
    for (int i = 0; i < 4; ++i) {
        model.addSingleNode("Node", points[i], 1.);
        model.addSupportConstraint("Base", i + 1, {true,true,i < 3}, points[i]);
    }
    if (duplicate) model.addSupportConstraint("Duplicate X", 2, {true,false,false}, points[1]);

    DrivenInflationDriveRange chamber;
    chamber.chamberId = 17;
    chamber.endVolumeDelta = .0001;
    chamber.endStep = 4;
    for (const auto& face : std::vector<std::vector<int>>{{1,3,2},{1,2,4},{1,4,3},{2,3,4}}) {
        const int id = model.addMembraneElement("Face", face, 1, 50000., 0., .3, {}, 0., 5.e7, .001, 0.);
        check(id > 0, "Cannot create membrane");
        chamber.targetMembraneElementIds.push_back(id);
    }
    DrivenSimulationOptions options;
    options.driverMode = "air";
    options.airDriveMode = "volume_delta";
    options.drivenInflationRanges = {chamber};
    options.stepCount = 4;
    options.solverAlgorithm = algorithm;
    options.autoResidualTolerance = false;
    options.residualTolerance = 1.e-7;
    options.stepTolerance = 1.e-12;
    options.maxIterations = 80;
    if (timed)
        options.dynamicDrive = {{"enabled",true},{"duration",.006},{"timeStep",.001},
                                {"outputEveryNSteps",2},{"smooth",true},{"massDamping",.05}};
    const auto run = [&](bool optimized) {
        check(qputenv("GT_DISABLE_SEALED_GAS_LOW_RANK", optimized ? "0" : "1"), "Gas switch failed");
        auto result = DrivenSimulationService::run(model, {}, options);
        check(result.completedStepCount == 4 && result.steps.size() == 4, "Incomplete history");
        return result;
    };
    const auto ref = run(false), actual = run(true);
    double dx = 0., df = 0.;
    for (int i = 0; i < 4; ++i) {
        const auto& a = ref.steps[i].formFindingResult;
        const auto& b = actual.steps[i].formFindingResult;
        check(a.dofNumber == 12 && a.solution.size() == b.solution.size()
              && a.solution.allFinite() && b.solution.allFinite(), "Invalid physical state");
        // Timed output stores translations in the state and reactions only
        // in frameForces. Quasi-static output retains the multipliers too.
        const int constraints = timed ? 0 : (duplicate ? 12 : 11);
        check(a.constraintNumber == constraints && b.constraintNumber == constraints
              && a.solution.size() == 12 + constraints, "Unexpected support layout");
        dx = std::max(dx, (a.solution - b.solution).head(12).cwiseAbs().maxCoeff());
        check(a.frameForces.size() == b.frameForces.size(), "Missing force channels");
        int pressures = 0;
        for (size_t j = 0; j < a.frameForces.size(); ++j) {
            const auto& f = a.frameForces[j];
            const auto& g = b.frameForces[j];
            check(f.kind == g.kind && f.a == g.a && f.b == g.b
                  && f.value.allFinite() && g.value.allFinite(), "Invalid force channel");
            if (f.kind == FrameForce::Kind::Pressure) ++pressures;
            df = std::max(df, (f.value - g.value).cwiseAbs().maxCoeff());
        }
        if (i > 0) {
            check(pressures == 4 && b.solvedSubnodeCoords.at(4).z() > 1., "Stale chamber target");
            if (!timed) check(b.output.linearSolveMethod.contains("low_rank"), "Missing gas update");
        }
    }
    std::cout << algorithm.toStdString() << " redundant=" << duplicate << " timed=" << timed
              << " maxDx=" << dx << " maxDf=" << df << std::endl;
    check(dx < 1.e-9 && df < 1.e-5, "Volume drive results changed");
}
} // namespace

int main(int argc, char** argv) try {
    QCoreApplication app(argc, argv);
    for (const auto& algorithm : {QString("improved_lm"), QString("damped_newton")}) {
        compareHistory(algorithm, false, false);
        compareHistory(algorithm, true, false);
    }
    compareHistory("damped_newton", false, true);
    return 0;
} catch (const std::exception& e) {
    std::cerr << e.what() << std::endl;
    return 1;
}
