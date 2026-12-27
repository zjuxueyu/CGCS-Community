// Run via tests/run_solid_modeling_integration_tests.py --source tests/PressureFrameForcesTests.cpp
#include "analysis/CasadiEquilibriumSystemBuilder.h"
#include "analysis/PressureFrameForces.h"
#include "analysis/DrivenSimulationService.h"
#include "analysis/ForceDisplacement.h"
#include "io/ProjectFileService.h"

#include <QCoreApplication>
#include <QTemporaryDir>

#include <algorithm>
#include <array>
#include <iostream>
#include <set>
#include <stdexcept>

namespace {
using namespace gt::analysis;
using Vec = gt::math::Vector3;

void check(bool condition, const char* message) {
    if (!condition) throw std::runtime_error(message);
}

// A closed, off-origin chamber with a cap, non-contiguous model subnode IDs
// and a deformation that changes the gas volume and all four area normals.
FormFindingResult fixture() {
    FormFindingResult frame;
    auto& t = frame.tables;
    t.solverNodeToSubnodeId = {12, 8, 33, 64};
    const std::array<Vec,4> initial = {
        Vec(.3,.4,.2), Vec(1.3,.4,.2), Vec(.3,1.4,.2), Vec(.3,.4,1.2)};
    t.nodeTable.resize(4,4);
    for (int i = 0; i < 4; ++i) {
        const int site = t.solverNodeToSubnodeId.at(i);
        t.nodeTable(i,0) = i+1;
        t.nodeTable.block<1,3>(i,1) = initial[i].transpose();
        BodyRecord body;
        body.nodeId = 101+i;
        body.solverType = 4;
        body.baseIndex = 3*i;
        body.solverNodeIds = {i+1};
        body.activeSubnodeIds = {site};
        body.initialActiveCoords = {initial[i]};
        t.bodyRecords.push_back(body);
        frame.solvedSubnodeCoords[site] = initial[i] + Vec(.8,.2,.5);
    }
    frame.solvedSubnodeCoords[64] += Vec(-.06,.08,.23);

    InflationLoadRecord load;
    load.id = 15;
    load.initialGaugePressure = 3500.;
    load.externalPressure = 101325.;
    load.referenceVolume = 1./6.;
    load.membraneTriangles = {{1,2,4},{1,4,3},{2,3,4}};
    load.capTriangles = {{1,3,2}};
    t.inflationLoadRecords = {load};
    return frame;
}

void verify(const FormFindingResult& frame) {
    const auto& t = frame.tables;
    const auto sys = CasadiEquilibriumSystemBuilder::build(t);
    auto state = sys.initialGuess;
    for (int i = 0; i < 4; ++i)
        state.segment<3>(3*i) = frame.solvedSubnodeCoords.at(t.solverNodeToSubnodeId.at(i));
    // With no other potentials, the physical nodal force equals -dU/dq.
    const auto residual = sys.residualFunction(state);
    std::vector<FrameForce> rows{{FrameForce::Kind::Support, 12}};
    appendPressureFrameForces(frame, rows);
    check(rows.front().kind == FrameForce::Kind::Support, "Lost existing reaction");
    std::set<std::pair<int,int>> pairs;
    std::set<int> loads;
    for (const auto& load : t.inflationLoadRecords) loads.insert(load.id);
    gt::math::Vector forces = gt::math::Vector::Zero(12);
    Vec resultant = Vec::Zero();
    for (std::size_t i = 1; i < rows.size(); ++i) {
        const auto& row = rows.at(i);
        check(row.kind == FrameForce::Kind::Pressure && row.pairIndex == -1 && row.normal == 0.,
              "Invalid pressure channel metadata");
        check(loads.contains(row.b) && pairs.emplace(row.b,row.a).second, "Unmerged or unknown load");
        const auto& ids = t.solverNodeToSubnodeId;
        const auto pos = std::find(ids.begin(),ids.end(),row.a);
        check(pos != ids.end(), "Pressure site mapping");
        forces.segment<3>(3*(pos-ids.begin())) += row.value;
        resultant += row.value;
    }
    check(rows.size() == 1+4*loads.size(), "Expected one value per load and site");
    check((forces+residual).norm() < 1.e-8, "Pressure force disagrees with production AD residual");
    check(resultant.norm() < 1.e-8, "Unbalanced pressure force for closed chamber");
}

void verifyCurve(const AnalysisTask& task) {
    const gt::model::GuiModel empty;
    const auto catalog = fd::catalog(task, empty);
    int pressureChannels = 0;
    for (const auto& item : catalog["forces"].toArray()) {
        const auto source = item.toObject();
        if (source["kind"] == "pressure" && source["key"].toString().startsWith("pressure:17:"))
            ++pressureChannels;
    }
    check(pressureChannels >= 4, "Missing chamber pressure channels");
    const auto read = [&](QJsonObject select) {
        select["nodeId"] = 4;
        select["component"] = "z";
        select["forceComponent"] = "z";
        return fd::curve(task,empty,select)["rows"].toArray();
    };
    const auto top = read({{"forceKey","pressure:17:4"}});
    const auto pair = read({{"forceKeys",QJsonArray{"pressure:17:4","pressure:17:1"}}});
    check(top.size() == 3 && pair.size() == 3, "Missing samples in pressure curve");
    for (int i = 0; i < 3; ++i) {
        // Fixed base has area 1/2. Each upward apex force is p*(1/2)/3.
        check(std::abs(top.at(i).toArray().at(1).toDouble()-i) < 1.e-6, "Incorrect apex force");
        check(std::abs(pair.at(i).toArray().at(1).toDouble()) < 1.e-6, "Incorrect summed pressure");
    }
    check(top.at(2).toArray().at(0).toDouble() > 0., "Pressure did not raise the apex");
}

void drivenRoundTrip(bool dynamic) {
    gt::io::ProjectWorkspace workspace, opened;
    auto& model = workspace.modellingModel;
    const std::array<QVector3D,4> points = {
        QVector3D(), QVector3D(1,0,0), QVector3D(0,1,0), QVector3D(0,0,1)};
    for (int i = 0; i < 4; ++i) {
        model.addSingleNode("Site",points[i],1.);
        model.addSupportConstraint("Support",i+1,{true,true,i<3},points[i]);
    }
    DrivenInflationDriveRange chamber;
    chamber.chamberId = 17;
    chamber.endGaugePressure = 12.;
    chamber.endStep = 3;
    for (auto face : std::vector<std::vector<int>>{{1,3,2},{1,2,4},{1,4,3},{2,3,4}}) {
        const int id = model.addMembraneElement("Face",face,1,1000.,0.,.3,{},0.,1000.,1.,0.);
        check(id > 0, "Cannot create membrane");
        chamber.targetMembraneElementIds.push_back(id);
    }
    auto task = makeDrivenSimulationTask(1,"Air");
    auto& opts = task.drivenOptions;
    opts.driverMode = "air";
    opts.airDriveMode = "pressure";
    opts.drivenInflationRanges = {chamber};
    opts.stepCount = 3;
    if (dynamic)
        opts.dynamicDrive = {{"enabled",true},{"duration",.004},{"timeStep",.001},
                             {"outputEveryNSteps",2},{"smooth",true},{"massDamping",.05}};
    opts.solverAlgorithm = "damped_newton";
    opts.autoResidualTolerance = false;
    opts.residualTolerance = 1.e-7;
    opts.stepTolerance = 1.e-12;
    opts.maxIterations = 80;
    task.drivenResult = DrivenSimulationService::run(model,{},opts);
    check(task.drivenResult.completedStepCount == 3, "Pressure drive convergence");
    task.hasResult = true;
    task.runtimeStatus = "completed";
    task.result = task.drivenResult.steps.back().formFindingResult;
    verifyCurve(task);
    workspace.analysisTaskState.tasks.append(task);
    QTemporaryDir temp;
    check(temp.isValid(), "Cannot create project directory");
    const auto path = temp.filePath("pressure.cgcs");
    QString error;
    if (!gt::io::ProjectFileService::saveProjectWorkspace(path,workspace,&error) ||
        !gt::io::ProjectFileService::loadProjectWorkspace(path,opened,&error))
        throw std::runtime_error(error.toStdString());
    check(opened.analysisTaskState.tasks.size() == 1, "Lost pressure task");
    const auto& saved = opened.analysisTaskState.tasks.front();
    verifyCurve(saved);
    for (int i = 0; i < 3; ++i) {
        const double expected = dynamic ? .002*i : -1.;
        check(std::abs(saved.drivenResult.steps.at(i).time-expected)<1.e-12,
              "Pressure timeline did not survive reopen");
    }
    if (dynamic) check(saved.drivenResult.steps[1].kineticEnergy > 0., "Expected moving apex");
    std::cout << (dynamic ? "Timed" : "Static") << " pressure drive: 0, 1, 2 N at apex, round-trip passed.\n";
}

void test() {
    auto frame = fixture();
    verify(frame);
    auto gas = frame.tables.inflationLoadRecords.front();
    gas.id = 81;
    gas.directionSign = -1.;
    gas.pressureMode = InflationPressureMode::SealedGas;
    frame.tables.inflationLoadRecords = {gas};
    verify(frame);
    frame.tables.inflationLoadRecords.front().volumeRegularization = .025;
    verify(frame);
    frame.tables.inflationLoadRecords.push_back(fixture().tables.inflationLoadRecords.front());
    verify(frame);
    frame.solvedSubnodeCoords.erase(8);
    std::vector<FrameForce> rows;
    appendPressureFrameForces(frame, rows);
    check(rows.empty(), "Incomplete chamber produced a partial force");
}
} // namespace

int main(int argc,char** argv) {
    QCoreApplication app(argc,argv);
    try {
        test();
        drivenRoundTrip(false);
        drivenRoundTrip(true);
        std::cout << "Pressure frame forces agree with the equilibrium AD residual.\n";
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
