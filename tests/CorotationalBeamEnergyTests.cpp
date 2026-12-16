#include "analysis/CasadiEquilibriumSystemBuilder.h"
#include "analysis/CorotationalBeamEnergy.h"
#include "analysis/FormFindingResultFrame.h"
#include "analysis/FormFindingModelBuilder.h"
#include "io/ProjectFileService.h"
#include "io/TxtModelFileService.h"
#include "model/GuiModel.h"

#include <QCoreApplication>
#include <QJsonArray>
#include <QTemporaryDir>
#include <QTextStream>
#include <cmath>
#include <cstdlib>
#include <functional>
#include <random>
#include <stdexcept>
#include <string>

namespace {
using namespace gt::model;
using namespace gt::analysis;
using gt::math::Matrix;
using gt::math::Matrix3;
using gt::math::Vector;
using gt::math::Vector3;

int checks = 0;
void require(bool ok, const std::string& message) {
    ++checks;
    if (!ok) throw std::runtime_error(message);
}

struct BeamCase {
    const char* name;
    Vector3 start, end, hint;
    double area, inertiaY, inertiaZ, torsion;
    double factorY = 1.0;
    double factorZ = 1.0;
};

const std::vector<BeamCase> kCases = {
    {"axis-aligned", {0, 0, 0}, {4, 0, 0}, {0, 0, 1}, 3e-3, 5e-6, 2e-6, 1e-6},
    {"skew", {1, -2, 0.5}, {3.5, 1, 4}, {0.3, 0.4, 0.8}, 2e-3, 3e-6, 7e-6, 2e-6},
    {"near-vertical", {0, 0, 0}, {0.05, -0.02, 5}, {1, 0, 0}, 4e-3, 8e-6, 1e-6, 5e-7},
    {"unequal shear", {0, 0, 0}, {0.28, 0, 0}, {0, 1, 0}, 2e-3, 2e-6, 5e-6, 1e-6, 0.35, 0.65},
};

struct BeamSystem {
    SolverTables tables;
    CasadiEquilibriumSystem system;
    std::array<int, 12> dofs{};
};

BeamSystem build(const BeamCase& c, bool elementAd) {
    GuiModel model;
    auto node = [&](const Vector3& p) {
        const int owner = model.addSingleNodePrecise("node", p);
        return model.findGeneralizedNode(owner)->subnodes.front().id;
    };
    const int start = node(c.start);
    const int end = node(c.end);
    const int beamId = model.addBeamElement("beam", start, end, 2.06e11, c.area, c.inertiaY, c.inertiaZ,
                                            c.torsion, 0.0, 0.3, true, c.hint);
    require(beamId > 0, "create beam");
    if (c.factorY != 1.0 || c.factorZ != 1.0) {
        require(model.setBeamElementSection(beamId, {}, {}, {{"shearFactorY", c.factorY}, {"shearFactorZ", c.factorZ}}),
                "set shear factors");
    }
    FormFindingOptions options;
    options.considerLoads = false;
    options.considerSelfWeight = false;
    BeamSystem result;
    result.tables = FormFindingModelBuilder::build(model, options);
    require(result.tables.beamElementRecords.size() == 1, "one beam record");
    _putenv_s("GT_DISABLE_ELEMENT_AD", elementAd ? "" : "1");
    result.system = CasadiEquilibriumSystemBuilder::build(result.tables);
    _putenv_s("GT_DISABLE_ELEMENT_AD", "");
    require((result.system.derivativeBackend == QStringLiteral("casadi_global")) != elementAd,
            std::string("assembly path ") + (elementAd ? "element AD" : "global"));
    const BeamElementRecord& beam = result.tables.beamElementRecords.front();
    for (int i = 0; i < 6; ++i) {
        result.dofs[static_cast<std::size_t>(i)] = beam.startBaseIndex + i;
        result.dofs[static_cast<std::size_t>(6 + i)] = beam.endBaseIndex + i;
    }
    return result;
}

Vector referenceState(const BeamSystem& beam) {
    Vector x = Vector::Zero(beam.system.unknownNumber);
    x.head(beam.system.initialGuess.size()) = beam.system.initialGuess;
    return x;
}

Matrix beamBlock(const BeamSystem& beam, const gt::math::SparseMatrix& jacobian) {
    const Matrix dense = Matrix(jacobian);
    Matrix block(12, 12);
    for (int r = 0; r < 12; ++r)
        for (int c = 0; c < 12; ++c) block(r, c) = dense(beam.dofs[r], beam.dofs[c]);
    return block;
}

Matrix classicalStiffness(const BeamElementRecord& beam, const BeamCase& section) {
    const double L = beam.referenceLength;
    const double EA = beam.axialRigidity / L;
    const double GJ = beam.torsionalRigidity / L;
    Matrix k = Matrix::Zero(12, 12);
    auto axial = [&](int a, int b, double value) {
        k(a, a) += value; k(b, b) += value; k(a, b) -= value; k(b, a) -= value;
    };
    axial(0, 6, EA);
    axial(3, 9, GJ);
    // Bending in the local x-y plane (v, θz) and the x-z plane (w, θy; opposite coupling sign).
    auto bending = [&](int v1, int t1, int v2, int t2, double EI, double sign, double factor) {
        const double shear = beam.elasticModulus * beam.area * factor / (2.0 * (1.0 + beam.poissonRatio));
        const double phi = 12.0 * EI / (shear * L * L);
        const double scale = EI / (L * (1.0 + phi));
        const double a = 12.0 * scale / (L * L), b = 6.0 * scale / L * sign;
        const double c = (4.0 + phi) * scale, d = (2.0 - phi) * scale;
        const int dofs[4] = {v1, t1, v2, t2};
        const double values[4][4] = {{a, b, -a, b}, {b, c, -b, d}, {-a, -b, a, -b}, {b, d, -b, c}};
        for (int r = 0; r < 4; ++r)
            for (int s = 0; s < 4; ++s) k(dofs[r], dofs[s]) += values[r][s];
    };
    bending(1, 5, 7, 11, beam.elasticModulus * beam.inertiaZ, 1.0, section.factorY);
    bending(2, 4, 8, 10, beam.elasticModulus * beam.inertiaY, -1.0, section.factorZ);
    const Matrix3 triad = beamReferenceTriad(beam);
    Matrix transform = Matrix::Zero(12, 12);
    for (int block = 0; block < 4; ++block) transform.block(3 * block, 3 * block, 3, 3) = triad.transpose();
    return transform.transpose() * k * transform;
}

void referenceTangent(const BeamCase& c, bool elementAd) {
    const BeamSystem beam = build(c, elementAd);
    const Matrix tangent = beamBlock(beam, beam.system.sparseJacobianFunction(referenceState(beam)));
    const Matrix expected = classicalStiffness(beam.tables.beamElementRecords.front(), c);
    double worst = 0.0;
    for (int r = 0; r < 12; ++r)
        for (int s = 0; s < 12; ++s) {
            const double scale = std::sqrt(std::abs(expected(r, r) * expected(s, s)));
            worst = std::max(worst, std::abs(tangent(r, s) - expected(r, s)) / scale);
        }
    require(worst < 1e-9, std::string(c.name) + ": reference tangent equals Timoshenko stiffness (worst "
                              + std::to_string(worst) + ")");
}

Matrix3 cardan(double a, double b, double c) {
    const Matrix3 rx = (Matrix3() << 1, 0, 0, 0, std::cos(a), -std::sin(a), 0, std::sin(a), std::cos(a)).finished();
    const Matrix3 ry = (Matrix3() << std::cos(b), 0, std::sin(b), 0, 1, 0, -std::sin(b), 0, std::cos(b)).finished();
    const Matrix3 rz = (Matrix3() << std::cos(c), -std::sin(c), 0, std::sin(c), std::cos(c), 0, 0, 0, 1).finished();
    return rx * ry * rz;
}

void rigidMotionAndStretch(const BeamCase& c, bool elementAd) {
    const BeamSystem beam = build(c, elementAd);
    const BeamElementRecord& record = beam.tables.beamElementRecords.front();
    const double angles[3] = {0.7, -0.4, 1.1};
    const Matrix3 rotation = cardan(angles[0], angles[1], angles[2]);
    const Vector3 shift(0.3, -1.2, 2.0);
    Vector x = referenceState(beam);
    const Vector3 ends[2] = {record.referenceStart, record.referenceEnd};
    for (int node = 0; node < 2; ++node) {
        const Vector3 moved = rotation * (ends[node] - record.referenceStart) + record.referenceStart + shift;
        for (int i = 0; i < 3; ++i) {
            x(beam.dofs[6 * node + i]) = moved(i);
            x(beam.dofs[6 * node + 3 + i]) = angles[i];
        }
    }
    double rigidForce = 0.0;
    const Vector rigid = beam.system.residualFunction(x);
    for (int dof : beam.dofs) rigidForce = std::max(rigidForce, std::abs(rigid(dof)));
    require(rigidForce < 1e-10 * record.axialRigidity,
            std::string(c.name) + ": large rigid motion is stress-free (" + std::to_string(rigidForce) + ")");

    // Stretch the rotated beam by 1 mm along its chord: end force = EA/L·δ along the chord (to O(δ/L)).
    const double delta = 1e-3;
    const Vector3 chord = rotation * (record.referenceEnd - record.referenceStart).normalized();
    for (int i = 0; i < 3; ++i) x(beam.dofs[6 + i]) += delta * chord(i);
    const Vector stretched = beam.system.residualFunction(x);
    const Vector3 endForce(stretched(beam.dofs[6]), stretched(beam.dofs[7]), stretched(beam.dofs[8]));
    const double expected = record.axialRigidity / record.referenceLength * delta;
    require(std::abs(endForce.dot(chord) - expected) < 1e-3 * expected
                && (endForce - endForce.dot(chord) * chord).norm() < 1e-6 * expected,
            std::string(c.name) + ": stretched beam carries EA/L*delta along its chord");
}

void momentRecovery(bool elementAd) {
    const BeamSystem beam = build(kCases.back(), elementAd);
    for (int axis : {4, 5}) {
        FormFindingResult result;
        result.tables = beam.tables;
        result.solvedNodeTable = beam.tables.nodeTable;
        result.solution = referenceState(beam);
        result.solution(beam.dofs[axis]) = 0.023;
        result.solution(beam.dofs[axis + 6]) = 0.007;
        const Vector residual = beam.system.residualFunction(result.solution);
        const auto moments = computeBeamEndMoments(result);
        require(moments.size() == 1, "one pair of beam moments");
        const double start = axis == 4 ? moments.front().startMy : moments.front().startMz;
        const double end = axis == 4 ? moments.front().endMy : moments.front().endMz;
        require(std::abs(start - residual(beam.dofs[axis])) < 1.0e-7, "start moment matches energy derivative");
        require(std::abs(end - residual(beam.dofs[axis + 6])) < 1.0e-7, "end moment matches energy derivative");
    }
}

void distributedLoading(bool elementAd) {
    GuiModel model;
    auto node = [&](Vector3 x) {
        const int id = model.addSingleNodePrecise("node", x);
        return model.findGeneralizedNode(id)->subnodes.front().id;
    };
    auto member = [&](int a, int b) {
        return model.addBeamElement("beam", a, b, 2.06e11, 0.1, 1e-5, 2e-5, 1e-5, 1000.0, 0.3, true, {0, 1, 0});
    };
    const int a = node({0, 0, 0}), b = node({4, 0, 0});
    const int first = member(a, b);
    const int weight = model.selfWeightGroupId(), manual = model.addLoadGroup("manual");
    require(first > 0 && weight > 0 && manual != weight, "create beam with self-weight");
    require(model.addLineLoad("uniform", LineLoadTargetKind::BeamElement, first, manual, {0, 0, -981}) > 0,
            "create matching line load");
    FormFindingOptions options;
    const auto off = FormFindingModelBuilder::build(model, options);
    require(off.loadTable.rows() == 0 && off.momentLoadTable.rows() == 0, "loads off");
    options.considerSelfWeight = true;
    const auto loaded = FormFindingModelBuilder::build(model, options);
    const auto& beam = loaded.beamElementRecords.front();
    const double m = 981.0 * 16.0 / 12.0;
    auto value = [](const Matrix& table, int id) -> Vector3 {
        for (int i = 0; i < table.rows(); ++i)
            if (table(i, 0) == id) return table.block<1, 3>(i, 1).transpose();
        return Vector3::Zero();
    };
    for (int id : {beam.startSolverNodeId, beam.endSolverNodeId}) {
        require(value(loaded.loadTable, id).isApprox(Vector3(0, 0, -1962)), "half weight per end");
        require(value(loaded.momentLoadTable, id).isApprox(Vector3(0, id == beam.startSolverNodeId ? m : -m, 0)),
                "opposite uniform-load end moments");
    }
    options.considerLoads = true;
    options.considerSelfWeight = false;
    options.activeLoadGroupIds = {manual};
    auto line = FormFindingModelBuilder::build(model, options);
    require(line.loadTable.isApprox(loaded.loadTable) && line.momentLoadTable.isApprox(loaded.momentLoadTable),
            "automatic and explicit uniform loads agree");
    options.considerSelfWeight = true;
    options.activeLoadGroupIds = {manual, weight};
    options.loadGroupFactors = {{weight, 1.5}, {manual, -0.25}};
    const auto combined = FormFindingModelBuilder::build(model, options);
    require(value(combined.loadTable, beam.startSolverNodeId).isApprox(Vector3(0, 0, -1962 * 1.25))
            && value(combined.momentLoadTable, beam.endSolverNodeId).isApprox(Vector3(0, -m * 1.25, 0)),
            "signed factors and duplicate group selection");

    _putenv_s("GT_DISABLE_ELEMENT_AD", elementAd ? "" : "1");
    const auto withLoad = CasadiEquilibriumSystemBuilder::build(loaded);
    const auto bare = CasadiEquilibriumSystemBuilder::build(off);
    _putenv_s("GT_DISABLE_ELEMENT_AD", "");
    require((withLoad.derivativeBackend == QStringLiteral("casadi_global")) != elementAd, "loaded assembly path");
    const int ry = beam.startBaseIndex + 4;
    const double angle = 0.6;
    Vector x = withLoad.initialGuess;
    x(ry) = angle;
    const Vector delta = withLoad.residualFunction(x) - bare.residualFunction(x);
    require(std::abs(delta(ry) + m * std::cos(angle)) < 1e-7, "gravity moment follows rotated section");
    const double k = withLoad.sparseJacobianFunction(x).coeff(ry, ry) - bare.sparseJacobianFunction(x).coeff(ry, ry);
    require(std::abs(k - m * std::sin(angle)) < 1e-7, "consistent external tangent");
    options.considerLoads = false;
    options.loadGroupFactors.clear();
    const int c = node({8, 0, 0}), d = node({8, 0, 4});
    require(member(b, c) > 0 && member(c, d) > 0, "continuous and vertical members");
    FormFindingResult result;
    result.tables = FormFindingModelBuilder::build(model, options);
    result.solvedNodeTable = result.tables.nodeTable;
    result.solution = CasadiEquilibriumSystemBuilder::build(result.tables).initialGuess;
    require(value(result.tables.momentLoadTable, result.tables.subnodeIdToSolverId.at(b)).isZero(1e-9),
            "shared nodal moments cancel");
    const auto restored = gt::io::ProjectFileService::loadFormFindingResultObject(
        gt::io::ProjectFileService::formFindingResultObject(result));
    const auto moments = computeBeamEndMoments(restored);
    require(moments.size() == 3, "saved beam loads restored");
    for (int i : {0, 1}) {
        require(std::abs(moments[i].startMy + m) < 1e-9 && std::abs(moments[i].endMy - m) < 1e-9,
                "individual fixed-end moments survive nodal cancellation");
    }
    require(std::abs(moments[2].startMy) + std::abs(moments[2].endMy)
            + std::abs(moments[2].startMz) + std::abs(moments[2].endMz) < 1e-9, "axial weight has no bending");
}

void shortTube() {
    GuiModel model;
    const int first = model.addSingleNodePrecise("105", {0, 0, 0});
    const int second = model.addSingleNodePrecise("106", {0.0005441810360526149, 0, 0});
    const int member = model.addBeamElement("897", model.findGeneralizedNode(first)->subnodes.front().id,
        model.findGeneralizedNode(second)->subnodes.front().id, 2.06e11, 0.0017465291658550783,
        4.801235966453825e-6, 4.801235966453825e-6, 9.60247193290765e-6, 7850, 0.3);
    require(member > 0 && model.setBeamElementSection(member, "circular", "tube",
        {{"outerDiameter", 0.152}, {"innerDiameter", 0.1445}}), "short tube section");
    auto object = gt::io::ProjectFileService::modelObject(model);
    auto stored = object.value("beamElements").toArray().first().toObject();
    stored.insert("formulation", "corotational_straight");
    object.insert("beamElements", QJsonArray{stored});
    GuiModel loaded;
    QString error;
    require(gt::io::ProjectFileService::loadModelObject(object, loaded, &error), "old native model load");
    require(loaded.beamElements().front().formulation == timoshenkoBeam, "old beam upgraded on load");
    QTemporaryDir dir;
    const auto path = dir.filePath("beam.txt");
    GuiModel fromText;
    require(dir.isValid() && gt::io::TxtModelFileService::saveGuiModel(path, loaded, &error)
            && gt::io::TxtModelFileService::loadGuiModel(path, fromText, &error), "text round-trip");
    for (const auto* source : {&model, &loaded, &fromText}) {
        const auto tables = FormFindingModelBuilder::build(*source, FormFindingOptions{});
        require(tables.beamElementRecords.size() == 1, "short tube imported");
        const auto& record = tables.beamElementRecords.front();
        const auto system = CasadiEquilibriumSystemBuilder::build(tables);
        require(system.dofNumber == 12, "no extra shear DOFs");
        const auto tangent = system.sparseJacobianFunction(system.initialGuess);
        const double stiffness = tangent.coeff(record.endBaseIndex + 1, record.endBaseIndex + 1);
        require(std::abs(stiffness / 1.27143910977e11 - 1.0) < 1.0e-6, "897 transverse stiffness");
    }
}

void pathsAgree(const BeamCase& c) {
    const BeamSystem global = build(c, false);
    const BeamSystem element = build(c, true);
    require(global.dofs == element.dofs && global.system.unknownNumber == element.system.unknownNumber,
            std::string(c.name) + ": same unknown layout on both paths");
    std::mt19937 rng(7);
    std::uniform_real_distribution<double> small(-0.05, 0.05), angle(-0.3, 0.3);
    Vector x = referenceState(global);
    for (int node = 0; node < 2; ++node)
        for (int i = 0; i < 3; ++i) {
            x(global.dofs[6 * node + i]) += small(rng);
            x(global.dofs[6 * node + 3 + i]) = angle(rng);
        }
    const Vector rg = global.system.residualFunction(x), re = element.system.residualFunction(x);
    const Matrix jg = Matrix(global.system.sparseJacobianFunction(x));
    const Matrix je = Matrix(element.system.sparseJacobianFunction(x));
    require((rg - re).cwiseAbs().maxCoeff() <= 1e-10 * rg.cwiseAbs().maxCoeff(),
            std::string(c.name) + ": residuals agree");
    require((jg - je).cwiseAbs().maxCoeff() <= 1e-10 * jg.cwiseAbs().maxCoeff(),
            std::string(c.name) + ": tangents agree");
}
} // namespace

int main(int argc, char** argv) {
    QCoreApplication app(argc, argv);
    QTextStream out(stdout);
    int failures = 0;
    auto run = [&](const std::string& name, const std::function<void()>& test) {
        try {
            test();
        } catch (const std::exception& error) {
            ++failures;
            out << "FAIL " << QString::fromStdString(name) << ": " << error.what() << Qt::endl;
        }
    };
    run("short tube", shortTube);
    for (bool elementAd : {true, false}) {
        run("moment recovery", [&] { momentRecovery(elementAd); });
        run("distributed loading", [&] { distributedLoading(elementAd); });
    }
    for (const BeamCase& c : kCases) {
        for (bool elementAd : {true, false}) {
            const std::string path = elementAd ? " (element AD)" : " (global)";
            run(std::string("reference tangent ") + c.name + path, [&] { referenceTangent(c, elementAd); });
            run(std::string("rigid motion ") + c.name + path, [&] { rigidMotionAndStretch(c, elementAd); });
        }
        run(std::string("paths agree ") + c.name, [&] { pathsAgree(c); });
    }
    out << (failures ? "FAIL " : "PASS ") << checks << " co-rotational beam checks, " << failures << " failed cases"
        << Qt::endl;
    return failures ? 1 : 0;
}
