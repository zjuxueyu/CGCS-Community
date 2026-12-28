#include "analysis/FormFindingService.h"
#include "analysis/InitialLagrangeEstimator.h"
#include "analysis/StaticEquilibriumSolve.h"
#include <QCoreApplication>
#include <cmath>
#include <iostream>
#include <stdexcept>

using namespace gt::analysis;
using namespace gt::math;
using namespace gt::model;

namespace {
void require(bool passed, const char* what) {
    if (!passed) throw std::runtime_error(what);
}

FormFindingOptions settings() {
    FormFindingOptions o;
    o.autoResidualTolerance = false;
    o.residualTolerance = 1.e-8;
    o.maxIterations = 100;
    o.dofCountHint = 1;
    return o;
}

// The final unknown is a material transfer, not a redundant support. Both
// paths must leave this nonsymmetric constitutive equation in the solve.
void augmented(bool sparse, const QString& algorithm) {
    CasadiEquilibriumSystem system;
    system.dofNumber = 1;
    system.constraintNumber = 3;
    system.unknownNumber = 4;
    Matrix k(4, 4);
    k << 2., 1., 1., 1.,
         1., 0., 0., 0.,
         1., 0., 0., 0.,
         3., 0., 0., 2.;
    Vector load(4);
    load << 11., 0., 0., 6.;
    system.residualFunction = [&](const Vector& x) -> Vector { return k * x - load; };
    system.jacobianFunction = [&](const Vector&) { return k; };
    if (sparse)
        system.sparseJacobianFunction = [&](const Vector&) -> SparseMatrix { return k.sparseView(); };

    auto o = settings();
    o.solverAlgorithm = algorithm;
    Vector seed(4), scale(4);
    seed << 0., 2., -2., 0.;
    scale << 1., 50., 50., 1.;
    const auto result = solveStaticEquilibrium(system, 2, scale, seed, o);
    Vector expected(4);
    expected << 0., 6., 2., 3.;
    require(result.exitFlag > 0 && (result.x - expected).norm() < 1.e-7,
            "lost initial self-stress or changed slip equation");
    require(system.residualFunction(result.x).norm() < 1.e-7, "unbalanced original equations");

    // Equal and opposite prescribed displacements: the best displacement
    // correction is zero. Neither precision-limit nor loose RMS may accept it.
    load[1] = .0001;
    load[2] = -.0001;
    for (double tolerance : {1.e-9, .01}) {
        o.residualTolerance = tolerance;
        const auto conflict = solveStaticEquilibrium(system, 2, scale, expected, o);
        require(conflict.exitFlag <= 0 && !conflict.output.convergedAtPrecisionLimit,
                "accepted inconsistent constraints as precision-limited convergence");
    }
}

void rigidSupports(bool hinge) {
    std::vector<GeneralizedNode> bodies(hinge ? 2 : 1);
    int point = 0;
    for (auto& body : bodies) {
        body.kind = "Rigid body";
        body.id = point / 3 + 1;
        for (const auto& p : std::vector<Vector3>{{0,0,0}, {1,0,0}, {0,1,0}}) {
            Subnode s;
            s.id = ++point;
            s.preciseLocalCoord = p;
            s.localCoord = QVector3D(p.x(), p.y(), p.z());
            body.subnodes.push_back(s);
        }
    }
    GuiModel m;
    m.replaceData(bodies, {}, {}, {}, {}, {}, {});
    for (int i = 1; i <= point; ++i)
        require(m.addSupportConstraint("fixed", i, {true,true,true}, m.findSubnode(i)->localCoord) > 0,
                "could not add support");
    if (hinge)
        require(m.addRevoluteConstraint("hinge", {1,2,4,5}) > 0, "could not add redundant hinge");
    auto o = settings();
    o.residualTolerance = 1.e-10;
    o.considerLoads = true;
    const int group = m.addLoadGroup("weight");
    o.activeLoadGroupIds = {group};
    require(m.addPointLoad("load", point, group, QVector3D(0.,0.,-60.)) > 0, "load rejected");
    const auto estimate = InitialLagrangeEstimator::estimate(m, o);
    require(estimate.success && estimate.constraintRank == (hinge ? 12 : 6)
            && estimate.constraintNullity == (hinge ? 12 : 3) && estimate.relativeResidual < 1.e-10,
            "incorrect minimum-norm initial reaction or numerical rank");
    const auto f = FormFindingService::run(m, o);
    require(f.exitFlag > 0 && f.residual.lpNorm<Eigen::Infinity>() < 1.e-7, "real KKT did not converge");
    require((f.solution.tail(f.constraintNumber) - estimate.lambda).norm() < 1.e-6,
            "static response differs from minimum-norm support reactions");

    // An old form-finding cache can carry arbitrary self-equilibrated
    // reactions. Explicit force optimization, by contrast, retains its preload.
    auto cached = m;
    Vector preload = estimate.initialState;
    preload[estimate.dofNumber] += 1.e5;
    preload[estimate.dofNumber + 3] -= 1.e5;
    for (const auto& source : {"formfinding", "force_optimization"}) {
        cached.setSolutionGuess(std::vector<double>(preload.data(), preload.data() + preload.size()),
                                estimate.dofNumber, estimate.constraintNumber, estimate.unknownNumber, source);
        const auto restarted = FormFindingService::run(cached, o);
        const auto& target = QString(source) == "formfinding" ? estimate.initialState : preload;
        require(restarted.exitFlag > 0 && (restarted.solution - target).norm() < 1.e-6
                && restarted.residual.norm() < 1.e-7, "incorrect treatment of cached reactions");
    }

    o.transientSupportDriveConstraints = {{2,0,1.01}};
    require(FormFindingService::run(m, o).exitFlag <= 0, "stretched a fully restrained rigid body");
    o.transientSupportDriveConstraints = {{2,0,1.}, {2,0,1.}};
    require(FormFindingService::run(m, o).exitFlag > 0, "repeated identical target rejected");
    o.transientSupportDriveConstraints.back().targetCoordinate = .99;
    bool rejected = false;
    try { FormFindingModelBuilder::build(m, o); }
    catch (const std::invalid_argument&) { rejected = true; }
    require(rejected, "one conflicting drive silently overwrote another");
}
}

int main(int argc, char** argv) {
    QCoreApplication app(argc, argv);
    try {
        for (bool sparse : {false,true})
            for (const auto& algorithm : {"improved_lm", "lm_x"}) augmented(sparse, algorithm);
        std::cout << "PASS independent slip rows, self-stress and incompatible targets" << std::endl;
        rigidSupports(false);
        rigidSupports(true);
        std::cout << "PASS static support and joint redundancy, SVD and prescribed offsets" << std::endl;
        return 0;
    } catch (const std::exception& ex) {
        std::cerr << "FAIL " << ex.what() << std::endl;
        return 1;
    }
}
