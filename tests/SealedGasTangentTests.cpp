// tests/run_solid_modeling_integration_tests.py --source tests/SealedGasTangentTests.cpp
#include "analysis/SealedGasSystem.h"
#include "analysis/LowRankSystem.h"

#include <QCoreApplication>
#include <array>
#include <iostream>
#include <stdexcept>

namespace {
using namespace gt::analysis;
using gt::math::Matrix;
using gt::math::Vector;
using gt::math::Vector3;

void check(bool ok, const char* message) {
    if (!ok) throw std::runtime_error(message);
}

// Two chambers share a cap with opposite orientations and a six-DOF site.
// A simultaneous constant-pressure load must stay in the ordinary system.
SolverTables fixture() {
    SolverTables t;
    const std::array<Vector3,5> points = {
        Vector3(.123,.413,-.12), Vector3(1.315,.493,-.12), Vector3(.146,1.388,-.12),
        Vector3(.123,.413,.88), Vector3(.123,.413,-1.15)};
    t.nodeTable.resize(5,4);
    for (int i = 0; i < 5; ++i) {
        t.nodeTable.row(i) << i+1, points[i].transpose();
        BodyRecord b;
        b.nodeId = i+1;
        b.solverType = i ? 4 : 6;
        b.baseIndex = i ? 3*i+3 : 0;
        b.solverNodeIds = {i+1};
        b.initialActiveCoords = {points[i]};
        t.bodyRecords.push_back(b);
    }
    t.constraintTable = Matrix::Zero(2,10);
    t.constraintTable.block<2,5>(0,0) << 1,1,1,1,.123, 2,1,2,2,.493;
    InflationLoadRecord a;
    a.id = 17;
    a.externalPressure = 1300.;
    a.initialGaugePressure = 5000.;
    a.referenceVolume = .21;
    a.pressureMode = InflationPressureMode::SealedGas;
    a.membraneTriangles = {{1,2,4},{1,4,3},{2,3,4}};
    a.capTriangles = {{1,3,2}};
    auto b = a;
    b.id = 22;
    b.directionSign = -1.;
    b.volumeRegularization = .025;
    b.initialGaugePressure = 500.;
    b.membraneTriangles = {{1,5,2},{1,3,5},{2,5,3}};
    b.capTriangles = {{1,2,3}};
    auto constant = a;
    constant.id = 34;
    constant.pressureMode = InflationPressureMode::ConstantPressure;
    t.inflationLoadRecords = {a, b, constant};
    return t;
}

void compare(const SolverTables& t, const CasadiEquilibriumSystem& split, const SealedGas& gas,
             const Vector& x) {
    const auto reference = CasadiEquilibriumSystemBuilder::build(t);
    const Vector r = reference.residualFunction(x);
    const Matrix k = reference.jacobianFunction(x);
    const Matrix u = gas.columns(x);
    check(u.cols() == 2 && u.rows() == x.size(), "Expected one column per sealed chamber");
    check(u.middleRows(3,3).isZero() && u.bottomRows(2).isZero(), "Gas entered rotations or multipliers");
    const auto local = split.sparseJacobianFunction(x);
    LowRankUpdate update{u, u * gas.signs(x).asDiagonal()};
    const Matrix assembled = Matrix(local) + update.left * update.right.transpose();
    check(split.residualFunction(x).isApprox(r, 1.e-11), "Pressure residual changed");
    check(assembled.isApprox(k, 1.e-11), "Factored tangent differs from the original AD Hessian");
    check(split.jacobianFunction(x).isApprox(k, 1.e-11), "Incomplete dense tangent");
    const auto squared = lowRankRowSquaredNorms(local, update.left, update.right);
    check(squared.isApprox(k.rowwise().squaredNorm(), 1.e-11), "Incorrect force row norms");
    // Diagonal scaling is asymmetric even for a symmetric physical tangent.
    const Vector rows = Vector::LinSpaced(x.size(), .2, 3.);
    const Vector cols = Vector::LinSpaced(x.size(), 5., .1);
    const Matrix scaled = (rows.asDiagonal() * k * cols.asDiagonal()).cwiseAbs();
    Vector rowMax = Vector::Zero(x.size()), colMax = rowMax;
    update.measureMaxima(local, rows, cols, rowMax, colMax);
    check(rowMax.isApprox(scaled.rowwise().maxCoeff(), 1.e-11)
          && colMax.isApprox(scaled.colwise().maxCoeff().transpose(), 1.e-11), "Incorrect Ruiz scaling");
    std::cout << "Relative tangent error " << (assembled-k).norm()/k.norm() << '\n';
}
} // namespace

int main(int argc, char** argv) try {
    QCoreApplication app(argc,argv);
    auto t = fixture();
    std::shared_ptr<SealedGas> gas;
    check(qputenv("GT_DISABLE_SEALED_GAS_LOW_RANK","0"), "Cannot set gas switch");
    check(qputenv("GT_DISABLE_ELEMENT_AD","0"), "Cannot set AD switch");
    const auto split = buildSplitSystem(t,gas);
    check(gas && split.unknownNumber == 20, "Wrong split layout");
    Vector x = split.initialGuess;
    x.tail(2) << -.11,.35;
    compare(t,split,*gas,x);
    t.inflationLoadRecords[1].referenceVolume = .33;
    t.inflationLoadRecords[0].volumeRegularization = .02;
    check(gas->update(t), "Cannot update reference volume and regularization");
    compare(t,split,*gas,x);
    x[14] = -.12; // A trial on the shared cap, then through it.
    compare(t,split,*gas,x);
    x[14] = -.8;
    compare(t,split,*gas,x);

    auto bad = t;
    bad.inflationLoadRecords[0].referenceVolume = .334;
    bad.inflationLoadRecords.back().initialGaugePressure = 2.;
    check(!gas->update(bad), "Changed constant pressure requires a rebuild");
    compare(t,split,*gas,x); // A rejected update must not modify any channel.
    bad = t;
    bad.inflationLoadRecords[1].capTriangles = {{1,3,2}};
    check(!gas->update(bad), "Changed cap orientation requires a rebuild");
    bad = t;
    bad.bodyRecords[0].solverType = 3;
    check(!SealedGas::prepare(bad), "Rigid chamber should use global AD");
    check(qputenv("GT_DISABLE_ELEMENT_AD","1") && !SealedGas::prepare(t), "AD override ignored");
    check(qputenv("GT_DISABLE_ELEMENT_AD","0"), "Cannot restore AD switch");
    check(qputenv("GT_DISABLE_SEALED_GAS_LOW_RANK","1"), "Cannot disable split");
    const auto original = buildSplitSystem(t,gas);
    check(!gas && original.unknownNumber == split.unknownNumber, "Global fallback did not reset gas");
    check(split.jacobianFunction(x).isApprox(original.jacobianFunction(x), 1.e-11), "Lost gas lifetime");
    return 0;
} catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
}
