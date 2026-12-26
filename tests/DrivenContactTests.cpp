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

O profile() {
    return {{"roller", 12}, {"rail", 8}, {"rollerSite", 31}, {"plane", "ZY"},
            {"points", A{A{-.04, .0032}, A{0., -.0024}, A{.04, 0.}, A{.08, .0104}, A{.12, .0288}}},
            {"side", 1}, {"stiffness", stiffness}, {"radius", .01}, {"mu", .09}};
}

void validate() {
    const auto valid = [](const O& spec) {
        try {
            validateDrivenContactOptions({{"profileContacts", A{spec}}});
            return true;
        } catch (const std::invalid_argument&) {
            return false;
        }
    };
    check(valid(profile()), "valid profile rejected");
    const O invalid{{"plane", "YY"}, {"radius", 0.}, {"side", 0}, {"stiffness", -1.},
                    {"mu", -.1}, {"roller", 8}, {"points", A{A{0., 0.}, A{0., 0.}}},
                    {"_previous", A{0., 0.}}};
    for (auto it = invalid.begin(); it != invalid.end(); ++it) {
        auto p = profile();
        p[it.key()] = it.value();
        check(!valid(p), "invalid or internal contact setting accepted");
    }
}

Eigen::Matrix3d rotation(const Vector& q, int start) {
    return (Eigen::AngleAxisd(q[start], Vector3::UnitX()) *
            Eigen::AngleAxisd(q[start + 1], Vector3::UnitY()) *
            Eigen::AngleAxisd(q[start + 2], Vector3::UnitZ())).toRotationMatrix();
}

Vector3 testPatch(int direction) {
    const Vector3 arm(.02, -.015, .011), origin(.015, -.021, .04);
    BodyRecord rail, roller;
    rail.nodeId = 8;
    rail.solverType = 3;
    rail.baseIndex = 0;
    rail.initialActiveCoords = {origin + arm, origin - arm};
    rail.activeSubnodeIds = {11, 12};
    roller.nodeId = 12;
    roller.solverType = 3;
    roller.baseIndex = 6;
    roller.initialActiveCoords = {arm, -arm};
    roller.activeSubnodeIds = {31, 32};
    SolverTables tables;
    tables.bodyRecords = {rail, roller};
    auto p = profile();
    p["mu"] = direction ? .09 : 0.;


    // Off-centre roller on a tilted rail. Include two extra rows and a
    // nonzero background tangent to check additive assembly into a KKT system.
    Vector q(14);
    q << .1, .2, -.1, .035, -.062, .011, 0., 0., 0., -.07, .05, .03, .3, -.8;
    const auto R = rotation(q, 3);
    q.segment<3>(6) = q.head<3>() + R * (Vector3(.022, .008, .04) - origin) - rotation(q, 9) * arm;
    const Vector3 increment = .001 * direction * R.col(2);
    p["_increment"] = A{increment.x(), increment.y(), increment.z()};
    O options{{"profileContacts", A{p}}};
    setDrivenContactReference(options, tables, q);
    tables.profileContacts = options["profileContacts"].toArray();
    const auto last = tables.profileContacts[0].toObject()["_previous"].toArray();
    check(last.size() == 2 && std::abs(last[0].toDouble() - .04) < 1.e-12 &&
          std::abs(last[1].toDouble() - .008) < 1.e-12, "incorrect moving rail reference");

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
    const auto reactions = profileReactions(tables, q);
    check(reactions.size() == 1, "wrong number of reactions");
    const auto& f = reactions.front();
    check(f.kind == FrameForce::Kind::Surface && f.a == 12 && f.b == 8 && f.profile == 0,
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
        const double N = profileReactions(tables, x).at(0).normal;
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
    check((system.residualFunction(q) - q).isZero() && profileReactions(tables, q).at(0).normal == 0.,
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
