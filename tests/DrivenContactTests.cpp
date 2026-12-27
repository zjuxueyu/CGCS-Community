// tests/run_solid_modeling_integration_tests.py --source tests/DrivenContactTests.cpp
#include "analysis/CasadiEquilibriumSystemBuilder.h"
#include "analysis/DrivenContact.h"

#include <Eigen/Geometry>
#include <cmath>
#include <iostream>
#include <stdexcept>

namespace {
using namespace gt::analysis;
using namespace gt::math;
using A = QJsonArray;
using O = QJsonObject;
constexpr double stiffness = 2.e5;

void check(bool ok, const char* message) {
    if (!ok) throw std::runtime_error(message);
}

O surface() {
    const O master{{"kind", "plane"}, {"triangles", A{A{-.1, 0., -.1}, A{0., 0., .2}, A{.1, 0., -.1}}}};
    const O slave{{"kind", "sphere"}, {"center", A{.02, -.015, .011}}, {"radius", .01}};
    return {{"slaveBody", 12}, {"masterBody", 8}, {"stiffness", stiffness}, {"mu", .09},
            {"surfacePair", O{{"master", master}, {"slave", slave}}}};
}

void validate() {
    const auto valid = [](const O& spec) {
        try {
            validateDrivenContactOptions({{"surfaceContacts", A{spec}}});
            return true;
        } catch (const std::invalid_argument&) {
            return false;
        }
    };
    check(valid(surface()), "valid surface pair rejected");
    const O invalid{{"stiffness", -1.}, {"dampingRatio", 5.01}, {"mu", -.1},
                    {"slaveBody", 8}, {"masterBody", -1}, {"_previousMap", A{0., 0.}},
                    {"surfacePair", O{}}, {"facePair", O{}}, {"pick", false}};
    for (auto it = invalid.begin(); it != invalid.end(); ++it) {
        auto p = surface();
        p[it.key()] = it.value();
        check(!valid(p), "invalid or internal contact setting accepted");
    }
    auto spec = surface();
    const auto master = spec.take("surfacePair").toObject()["master"].toObject()["triangles"].toArray();
    const A slave{A{-.01, -.002, 0.}, A{.01, -.002, 0.}, A{0., -.002, .01}};
    spec["facePair"] = O{{"master", master}, {"slave", slave}};
    check(valid(spec), "valid finite plane pair rejected");
    spec["dampingRatio"] = .1;
    check(!valid(spec), "unsupported finite plane damping silently ignored");
}

Eigen::Matrix3d rotation(const Vector& q, int start) {
    return (Eigen::AngleAxisd(q[start], Vector3::UnitX()) *
            Eigen::AngleAxisd(q[start + 1], Vector3::UnitY()) *
            Eigen::AngleAxisd(q[start + 2], Vector3::UnitZ())).toRotationMatrix();
}

Vector3 testPatch(int direction) {
    const Vector3 arm(.02, -.015, .011), origin(.015, -.021, .04);
    BodyRecord master, slave;
    master.nodeId = 8;
    master.solverType = 3;
    master.baseIndex = 0;
    const Vector3 side(0., .013, 0.);
    master.initialActiveCoords = {origin + arm, origin + side, origin - arm - side};
    master.activeSubnodeIds = {11, 12, 13};
    slave.nodeId = 12;
    slave.solverType = 3;
    slave.baseIndex = 6;
    slave.initialActiveCoords = {arm, side, -arm - side};
    slave.activeSubnodeIds = {31, 32, 33};
    SolverTables tables;
    tables.bodyRecords = {master, slave};
    auto p = surface();
    p["mu"] = direction ? .09 : 0.;

    // Off-centre sphere on a tilted plane. Include two extra rows and a
    // nonzero background tangent to check additive assembly into a KKT system.
    Vector q(14);
    q << .1, .2, -.1, .035, -.062, .011, 0., 0., 0., -.07, .05, .03, .3, -.8;
    const auto R = rotation(q, 3);
    q.segment<3>(6) = q.head<3>() + R * (Vector3(.022, .008, .04) - origin) - rotation(q, 9) * arm;
    const Vector3 increment = .001 * direction * R.col(2);
    p["_increment"] = A{increment.x(), increment.y(), increment.z()};
    O options{{"surfaceContacts", A{p}}};
    setDrivenContactReference(options, tables, q);
    tables.surfaceContacts = options["surfaceContacts"].toArray();
    const auto last = tables.surfaceContacts[0].toObject()["_previousMap"].toArray();
    check(last.size() == 12, "missing moving face reference");
    const Vector3 reference = R.transpose() * (q.segment<3>(6) - q.head<3>());
    for (int i = 0; i < 3; ++i)
        check(std::abs(last[i].toDouble() - reference[i]) < 1.e-12, "incorrect moving face reference");

    CasadiEquilibriumSystem system;
    system.residualFunction = [](const Vector& x) { return x; };
    system.jacobianFunction = [](const Vector& x) { return Matrix::Identity(x.size(), x.size()); };
    system.sparseJacobianFunction = [](const Vector& x) {
        SparseMatrix m(x.size(), x.size());
        m.setIdentity();
        return m;
    };
    addDrivenContact(system, tables);

    const Vector residual = system.residualFunction(q) - q;
    const auto reactions = surfaceReactions(tables, q);
    check(reactions.size() == 1, "wrong number of reactions");
    const auto& f = reactions.front();
    check(f.kind == FrameForce::Kind::Surface && f.a == 12 && f.b == 8 && f.pairIndex == 0,
          "incorrect post-processing contact identifiers");
    check(f.normal > 300. && f.normal < 500., "expected compressed contact");
    check((residual.head<3>() - f.value).norm() < 1.e-9 &&
          (residual.segment<3>(6) + f.value).norm() < 1.e-9, "unbalanced reaction or frame mismatch");
    check(residual.segment<3>(3).norm() > 1. && residual.segment<3>(9).norm() > 1., "missing moment arms");
    check(residual.tail<2>().isZero(), "contact leaked into multiplier rows");
    const Vector3 local = R.transpose() * f.value;
    check(std::abs(local.x()) < 1.e-9, "spurious out-of-plane force");

    const Matrix J = system.jacobianFunction(q);
    check((J - Matrix(system.sparseJacobianFunction(q))).norm() < 1.e-9, "sparse/dense tangent mismatch");
    if (!direction) check((J - J.transpose()).norm() < 1.e-8, "asymmetric normal energy Hessian");
    constexpr double h = 1.e-7;
    const auto energy = [&](const Vector& x) {
        const double N = surfaceReactions(tables, x).at(0).normal;
        return N * N / (2. * stiffness);
    };
    double worst = 0.;
    for (int j = 0; j < q.size(); ++j) {
        Vector plus = q, minus = q;
        plus[j] += h;
        minus[j] -= h;
        const Vector column = (system.residualFunction(plus) - system.residualFunction(minus)) / (2. * h);
        const double error = (column - J.col(j)).norm() / std::max(1., column.norm());
        worst = std::max(worst, error);
        check(error < 2.e-6, "contact tangent differs from central difference");
        if (!direction)
            check(std::abs((energy(plus) - energy(minus)) / (2. * h) - residual[j]) < 1.e-5,
                  "normal reaction differs from energy gradient");
    }
    std::cout << "direction " << direction << ", worst column error " << worst << '\n';
    q.segment<3>(6) += .02 * R.col(1);
    check((system.residualFunction(q) - q).isZero() && surfaceReactions(tables, q).at(0).normal == 0.,
          "contact persisted after separation");
    return local;
}
} // namespace

int main() {
    try {
        validate();
        const auto normal = testPatch(0), forward = testPatch(1), reverse = testPatch(-1);
        check((forward + reverse - 2. * normal).norm() < 1.e-9, "normal changed on reversal");
        check(std::abs((forward - normal).norm() - .09 * normal.norm()) < 1.e-9 &&
              forward.z() < normal.z(), "incorrect Coulomb limit or sign");
        std::cout << "Driven contact tests passed.\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
