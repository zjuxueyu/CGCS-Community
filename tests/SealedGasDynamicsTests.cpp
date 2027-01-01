// tests/run_solid_modeling_integration_tests.py --source tests/SealedGasDynamicsTests.cpp
#include "analysis/DriveTimePath.h"
#include "analysis/DynamicAnalysisService.h"
#include "analysis/FormFindingModelBuilder.h"
#include "analysis/SealedGas.h"

#include <QCoreApplication>
#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>

namespace {
using namespace gt::analysis;
namespace m = gt::model;

void check(bool ok, const char* message) {
    if (!ok) throw std::runtime_error(message);
}

// Moving the shared apex inflates one chamber and compresses the other.
SolverTables chambers() {
    m::GuiModel model;
    const int group = model.addLoadGroup("Air");
    model.addSingleNode("Apex", {0,0,1}, 1.f);
    model.addSupportConstraint("Guide", 1, {true,true,false}, {0,0,1});
    for (int i = 0; i < 2; ++i) {
        const float z = 2.f*i;
        const int a = 2+3*i;
        for (auto p : {QVector3D(0,0,z), QVector3D(1,0,z), QVector3D(0,1,z)}) {
            const int id = model.addSingleNode("Anchor", p, 1.f);
            model.addSupportConstraint("Fixed", id, {true,true,true}, p);
        }
        std::vector<int> faces;
        for (const auto& face : std::vector<std::vector<int>>{
                 {a,a+2,a+1}, {a,a+1,1}, {a,1,a+2}, {a+1,a+2,1}})
            faces.push_back(model.addMembraneElement("Face", face, 1, 50000., 0., .3, {}, 0., 5.e7, .001, 0.));
        check(model.addInflationLoad("Air", faces, group, m::InflationPressureMode::SealedGas,
              50., 101325., 1./6., 293.15, 1.e-6, m::InflationClosureMode::ClosedSurface, false) > 0,
              "Cannot construct chamber");
    }
    FormFindingOptions options;
    options.considerLoads = true;
    options.activeLoadGroupIds = {group};
    return FormFindingModelBuilder::build(model, options);
}

void compare(const SolverTables& t, bool scheduled, bool hht=false) {
    DynamicAnalysisOptions o;
    o.analysisType = "driven";
    o.useJointMotors = false;
    o.timeStep = .001;
    o.totalTime = .008;
    o.autoResidualTolerance = false;
    if (hht) {
        o.integrator = DynamicIntegrator::HHTAlpha;
        o.hhtAlpha = -.12;
    }
    o.initialCondition.nodalVelocities.push_back({1.,0.,0.,.02});
    DriveTimePath path;
    if (scheduled) {
        o.modifiedNewton = true;
        o.linearSolver = "damped_lm";
        path.inflationOnly = true;
        path.updatePotential = [](SolverTables& tables, double time) {
            tables.inflationLoadRecords[0].referenceVolume = 1./6. + .05 * std::min(.004,time);
        };
    } else {
        // The gas component of beta_K K0 stays frozen while Vref varies.
        o.rayleighAlphaM = .12;
        o.rayleighBetaK = .002;
        o.robotDynamics["inflationDrives"] = QJsonArray{QJsonObject{
            {"loadId", t.inflationLoadRecords[0].id}, {"mode","volume_delta"},
            {"points",QJsonArray{QJsonArray{0.,0.},QJsonArray{.004,2.e-4},QJsonArray{.008,0.}}}}};
    }
    const auto solve = [&](bool split) {
        check(qputenv("GT_DISABLE_SEALED_GAS_LOW_RANK", split ? "0" : "1"), "Cannot set sealed-gas switch");
        check(bool(SealedGas::prepare(t)) == split, "Unexpected gas path");
        const auto result = scheduled ? DynamicAnalysisService::analyze(t, {}, o, path)
                                      : DynamicAnalysisService::analyze(t, {}, o);
        check(result.completed && result.steps.size()==9, "Incomplete dynamic gas history");
        check(!hht || result.integratorUsed=="hht_alpha", "HHT integrator not used");
        check(result.dofNumber==21 && result.constraintNumber==20 && result.unknownNumber==41,
              "Auxiliary coordinates escaped the linear solver");
        return result;
    };
    const auto old = solve(false), now = solve(true);
    double dx=0., dv=0., da=0., df=0.;
    int pressureCount=0;
    for (std::size_t i=0; i<now.steps.size(); ++i) {
        const auto& a=old.steps[i];
        const auto& b=now.steps[i];
        check(a.converged && b.converged && b.displacement.size()==21 && b.velocity.size()==21 &&
              b.acceleration.size()==21 && b.frameForces.size()==a.frameForces.size(),
              "Bad dynamic frame");
        for (auto* frame : {&a, &b})
            check(frame->displacement.allFinite() && frame->velocity.allFinite() && frame->acceleration.allFinite(),
                  "Non-finite dynamic solution");
        dx=std::max(dx,(a.displacement-b.displacement).norm());
        dv=std::max(dv,(a.velocity-b.velocity).norm());
        da=std::max(da,(a.acceleration-b.acceleration).norm());
        for (std::size_t j=0; j<b.frameForces.size(); ++j) {
            const auto& f=a.frameForces[j];
            const auto& g=b.frameForces[j];
            check(f.a==g.a && f.b==g.b && f.kind==g.kind, "Frame reaction layout changed");
            check(f.value.allFinite() && g.value.allFinite(), "Non-finite frame force");
            if (f.kind==FrameForce::Kind::Pressure) ++pressureCount;
            df=std::max(df,(f.value-g.value).norm());
        }
    }
    std::cout << (scheduled ? "scheduled" : hht ? "HHT" : "driven") << " max norms dx=" << dx << " dv=" << dv
              << " da=" << da << " dF=" << df << '\n';
    check(scheduled || pressureCount>0, "Missing frame pressures");
    check(dx<1.e-10 && dv<1.e-8 && da<1.e-6 && df<1.e-5, "Sealed-gas dynamics changed");
}
} // namespace

int main(int argc, char** argv) try {
    QCoreApplication app(argc, argv);
    const auto t=chambers();
    check(t.inflationLoadRecords.size()==2, "Missing gas chambers");
    compare(t,false);
    compare(t,false,true);
    compare(t,true);
    return 0;
} catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
}
