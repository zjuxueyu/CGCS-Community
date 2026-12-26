#include "analysis/CasadiEquilibriumSystemBuilder.h"
#include "analysis/FormFindingResultFrame.h"
#include "analysis/PulleyCableTables.h"

#include <cmath>
#include <iostream>
#include <stdexcept>

namespace {
using namespace gt::analysis;
using gt::math::Vector;
using Point = std::array<double, 3>;
constexpr Point a{-.135, 0., 0.}, c{0., .1335, 0.}, b{.135, 0., 0.};
constexpr double radius = .012, k = 19931., length = .3991964478883917;
constexpr double rest = length - 400. / k;

void check(bool ok, const char* what) {
    if (!ok) throw std::runtime_error(what);
}

void reject(auto f) {
    try { f(); } catch (const std::invalid_argument&) { return; }
    throw std::runtime_error("Invalid pulley input was silently accepted.");
}

SolverTables example() {
    SolverTables t;
    t.nodeTable.resize(3, 4);
    t.nodeTable << 1, a[0], a[1], a[2], 2, c[0], c[1], c[2], 3, b[0], b[1], b[2];
    t.solverNodeToSubnodeId = {11, 22, 33};
    for (int i = 0; i < 3; ++i) {
        BodyRecord r;
        r.nodeId = i + 1;
        r.baseIndex = 3 * i;
        r.solverType = 4;
        r.solverNodeIds = {i + 1};
        r.initialActiveCoords.push_back(t.nodeTable.block<1,3>(i, 1).transpose());
        t.bodyRecords.push_back(r);
    }
    t.modelElementIds = {42};
    t.lineElementIds = {42};
    // The first row is deliberately not a line. Use the element id, not the row id.
    t.elementTable = gt::math::Matrix::Zero(2, 9);
    t.elementTable.row(1) << 2, 1, k * rest, 0, rest, 3, 1, 2, 3;
    applyPulleyOptions(t, {{"pulleys", QJsonArray{QJsonObject{
        {"elementId", 42}, {"radius", radius}, {"side", 1}}}}});
    return t;
}

void geometry() {
    check(std::abs(pulleyCableLength(a, c, b, radius) - length) < 1.e-14, "Reference length");
    check(std::abs(pulleyCableLength(b, c, a, radius, -1) - length) < 1.e-14, "Anchor reversal");
    check(std::abs(pulleyCableLength(a, Point{0., -c[1], 0.}, b, radius, -1) - length) < 1.e-14,
          "Mirror symmetry");
    check(std::abs(pulleyCableLength(Point{2., 1.-.135, 3.}, Point{2.-.1335, 1., 3.},
                                      Point{2., 1.+.135, 3.}, radius) - length) < 1.e-14,
          "Common rigid motion in plane");
    reject([] { pulleyCableLength(a, c, b, 0.); });
    reject([] { pulleyCableLength(a, c, b, radius, 0); });
    reject([] { pulleyCableLength(a, c, b, radius, -1); });
    reject([] { pulleyCableLength(a, a, b, radius); });
    reject([] { pulleyCableLength(a, Point{0., .1335, .001}, b, radius); });
    auto t = example();
    reject([&] { applyPulleyOptions(t, {{"pulleys", 13}}); });
    t.elementTable(1, 5) = 2.;
    reject([&] { CasadiEquilibriumSystemBuilder::build(t); });
    t = example();
    t.pulleys.append(t.pulleys.first());
    reject([&] { CasadiEquilibriumSystemBuilder::build(t); });
}

void equilibriumAndFrame() {
    auto t = example();
    auto system = CasadiEquilibriumSystemBuilder::build(t);
    Vector x = system.initialGuess;
    const auto frame = [&]() { return buildResultFrame(t, system.coordinateFunction, x, system.dofNumber); };
    check(std::abs(frame().elementForces.at(0) - 400.) < 1.e-9, "Prestress in result frame");
    check(std::abs(pulleyCableLengthAt(makeRuntimeResultFrame(frame()), 42) - length) < 1.e-14,
          "Actual length in runtime frame");
    x[3] += .014;
    const auto energy = [](const Vector& q) {
        const auto point = [&](int i) { return Point{q[i], q[i+1], q[i+2]}; };
        const double extension = pulleyCableLength(point(0), point(3), point(6), radius) - rest;
        return .5 * k * extension * extension;
    };
    const auto force = system.residualFunction(x);
    const auto jac = system.jacobianFunction(x);
    check((jac - gt::math::Matrix(system.sparseJacobianFunction(x))).norm() < 1.e-8, "Sparse AD");
    check((force.segment<3>(0) + force.segment<3>(3) + force.segment<3>(6)).norm() < 1.e-9,
          "Reaction balance");
    constexpr double h = 1.e-7;
    for (int i : {0, 1, 3, 4, 6, 7}) {
        Vector plus = x, minus = x;
        plus[i] += h;
        minus[i] -= h;
        check(std::abs((energy(plus) - energy(minus))/(2*h) - force[i]) < 1.e-5, "AD residual");
        const Vector fd = (system.residualFunction(plus) - system.residualFunction(minus))/(2*h);
        check((fd - jac.col(i)).norm() < 1.e-4, "AD tangent");
    }
    check(system.setLineRestLength(1, .45), "Driven cable rest-length parameter");
    t.elementTable(1, 4) = .45;
    check(system.residualFunction(x).norm() < 1.e-10 && frame().elementForces.at(0) == 0.,
          "No compressive force in a slack cable");

    t = example();
    t.pulleys = {};
    system = CasadiEquilibriumSystemBuilder::build(t);
    x = system.initialGuess;
    const double polyline = 2 * std::hypot(.135, .1335);
    check(std::abs(frame().elementForces.at(0) - k*(polyline-rest)) < 1.e-9, "Unconfigured polyline");
}
} // namespace

int main() {
    try {
        geometry();
        equilibriumAndFrame();
        std::cout << "Pulley cable tests passed.\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
