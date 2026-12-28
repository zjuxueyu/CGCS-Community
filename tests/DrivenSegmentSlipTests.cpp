// 驱动模拟（摩擦模式）的索段驱动：ΔL 作用在选定的那一段，|ΔL| 可以超过这一段的初始原长，
// 缺的材料由相邻段经摩擦接触点滑进来。
//
// 模型：三个固定节点 1(0,0,0)、2(0.5,0,0)、3(0.5,3,0)，一根连续索 1-2-3 在节点 2 处折 90°。
// 驱动第 1 段（初始原长约 0.493 m）ΔL = -0.7 m。滑移状态下两段满足 T1 = e^{μθ}·T2，
// 总原长 = R0 + ΔL，可解析求出两段原长与张力。
//
// 另测：考虑摩擦时整根驱动连续索被拒绝（要求改选具体段）。
//
// python tests/run_solid_modeling_integration_tests.py --source tests/DrivenSegmentSlipTests.cpp --work-dir <dir>
#include "analysis/DrivenSimulationService.h"
#include "analysis/FormFindingService.h"

#include <QCoreApplication>
#include <QTextStream>

#include <cmath>
#include <numbers>
#include <stdexcept>
#include <string>

using namespace gt::model;
using namespace gt::analysis;

namespace {

constexpr double kG1 = 0.5;
constexpr double kG2 = 3.0;
constexpr double kAxialRigidity = 1.0e4;
constexpr double kBaseRestLength = 3.45;

void check(bool value, const std::string& message) {
    if (!value) {
        throw std::runtime_error(message);
    }
}

GuiModel bentCable() {
    std::vector<GeneralizedNode> nodes;
    for (const auto& p : std::vector<gt::math::Vector3>{{0, 0, 0}, {kG1, 0, 0}, {kG1, kG2, 0}}) {
        GeneralizedNode node;
        node.id = static_cast<int>(nodes.size()) + 1;
        node.kind = "Single node";
        Subnode subnode;
        subnode.id = node.id;
        subnode.preciseLocalCoord = p;
        subnode.localCoord = QVector3D(p.x(), p.y(), p.z());
        node.subnodes = {subnode};
        nodes.push_back(node);
    }
    Element cable;
    cable.id = 1;
    cable.role = "Cable";
    cable.analysisType = 1;
    cable.subnodeIds = {1, 2, 3};
    cable.elasticModulus = 1.0e8;
    cable.area = 1.0e-4;
    cable.stiffness = kAxialRigidity;
    cable.restLength = kBaseRestLength;
    GuiModel model;
    model.replaceData(nodes, {cable}, {}, {}, {}, {}, {});
    for (int id : {1, 2, 3}) {
        const Subnode subnode = model.findGeneralizedNode(id)->subnodes.front();
        check(model.addSupportConstraint("fixed", subnode.id, {true, true, true}, subnode.localCoord) > 0,
              "support fixture");
    }
    return model;
}

DrivenSimulationOptions segmentDrive(double mu, double delta, int steps) {
    DrivenSimulationOptions options;
    options.frictionMode = "enabled";
    options.globalFrictionMu = mu;
    options.targetElementIds = {1};
    DrivenElementDriveRange range;
    range.elementId = 1;
    range.segmentIndex = 1;
    range.startDelta = 0.0;
    range.endDelta = delta;
    range.startStep = 1;
    range.endStep = steps;
    options.drivenElementRanges = {range};
    options.stepCount = steps;
    options.maxIterations = 2000;
    options.autoResidualTolerance = false;
    options.residualTolerance = 1.0e-10;
    options.considerSelfWeight = false;
    return options;
}

// 第 1 段被收短 → T1 > T2，滑移极限 T1 = k·T2，r1 + r2 = R。f(r1) 单调递减，二分求根。
double limitSegment1RestLength(double totalRestLength, double k) {
    auto f = [&](double r1) {
        const double r2 = totalRestLength - r1;
        return (kG1 / r1 - 1.0) - k * (kG2 / r2 - 1.0);
    };
    double lo = 1.0e-9;
    double hi = totalRestLength - 1.0e-9;
    for (int iter = 0; iter < 200; ++iter) {
        const double mid = 0.5 * (lo + hi);
        (f(mid) > 0.0 ? lo : hi) = mid;
    }
    return 0.5 * (lo + hi);
}

FormFindingResult baseline(const GuiModel& model) {
    FormFindingOptions options;
    options.considerLoads = false;
    options.considerSelfWeight = false;
    options.residualTolerance = 1.0e-10;
    options.maxIterations = 1000;
    const FormFindingResult base = FormFindingService::run(model, options);
    check(base.exitFlag > 0, "baseline equilibrium did not converge");
    return base;
}

} // namespace

int main(int argc, char** argv) {
    QCoreApplication app(argc, argv);
    QTextStream out(stdout);
    int passed = 0;
    try {
        const GuiModel model = bentCable();
        const FormFindingResult base = baseline(model);
        const double initialSegment1 = kBaseRestLength * kG1 / (kG1 + kG2);

        // 1) |ΔL| 超过第 1 段初始原长：以前在开算前就报 non-positive target length。
        {
            constexpr double mu = 0.2;
            constexpr double delta = -0.7;
            check(-delta > initialSegment1, "fixture: drive must exceed the segment's initial rest length");
            const DrivenSimulationResult driven = DrivenSimulationService::run(model, base, segmentDrive(mu, delta, 8));
            check(driven.completedStepCount == 8 && driven.steps.size() == 8,
                  "segment drive beyond its initial length did not complete all steps ("
                      + std::to_string(driven.completedStepCount) + "/8)");
            const DrivenSimulationStepResult& last = driven.steps.back();
            check(last.frictionContacts.size() == 1, "expected one friction contact");
            const DrivenFrictionContactStepResult& contact = last.frictionContacts.front();

            const double totalRestLength = kBaseRestLength + delta;
            const double k = std::exp(mu * std::numbers::pi / 2.0);
            const double r1 = limitSegment1RestLength(totalRestLength, k);
            const double r2 = totalRestLength - r1;
            const double t1 = kAxialRigidity * (kG1 / r1 - 1.0);
            const double t2 = kAxialRigidity * (kG2 / r2 - 1.0);
            out << "  segment rest lengths " << contact.leftRestLength << " / " << contact.rightRestLength
                << " (analytic " << r1 << " / " << r2 << "), forces " << contact.leftForce << " / "
                << contact.rightForce << " (analytic " << t1 << " / " << t2 << "), state " << contact.state
                << Qt::endl;
            check(contact.leftRestLength > 0.0, "driven segment rest length must stay positive");
            check(std::abs(contact.leftRestLength + contact.rightRestLength - totalRestLength) < 1.0e-8,
                  "segment drive changed the cable's total rest length by something other than delta L");
            check(std::abs(contact.leftRestLength - r1) < 1.0e-6 && std::abs(contact.rightRestLength - r2) < 1.0e-6,
                  "segment rest lengths do not match the capstan slip limit");
            check(std::abs(contact.leftForce - t1) < 1.0e-3 * t1 && std::abs(contact.rightForce - t2) < 1.0e-3 * t2,
                  "segment forces do not match the capstan slip limit");
            out << "PASS segment delta L larger than the segment's own initial rest length" << Qt::endl;
            ++passed;

            // 2) 写回结果模型的是整根索原长：基准原长 + 该段 ΔL，不是该段的参考原长。
            const auto restLengths = drivenElementRestLengthsAtStep(model, driven, last);
            check(restLengths.size() == 1 && restLengths.front().first == 1, "expected one written-back element");
            check(std::abs(restLengths.front().second - totalRestLength) < 1.0e-12,
                  "written-back element rest length is not base + delta L ("
                      + std::to_string(restLengths.front().second) + ")");
            check(last.targetLengths.size() == 1 && last.targetLengths.front() < 0.0,
                  "fixture: the segment's reference length should have gone below zero");
            out << "PASS written-back rest length is the whole cable's base + delta L" << Qt::endl;
            ++passed;
        }

        // 3) 接触点卡住（μ 极大，不会滑移）时，这一段的实际原长会被收到 ≤0：
        //    该步要报可恢复失败并说明原因，不能拿负原长当结果。
        {
            std::vector<QString> messages;
            DrivenSimulationOptions options = segmentDrive(50.0, -0.7, 8);
            options.stepResultCallback = [&messages](const DrivenSimulationStepResult& step) {
                messages.push_back(step.message);
            };
            const DrivenSimulationResult driven = DrivenSimulationService::run(model, base, options);
            check(messages.size() == 8, "expected a message for every step");
            int firstFailure = -1;
            for (int idx = 0; idx < 8; ++idx) {
                const double reference = initialSegment1 - 0.7 * idx / 7.0;
                if (reference > 0.0) {
                    check(!messages[static_cast<std::size_t>(idx)].startsWith("Skipped"),
                          "a stuck step with a positive segment rest length failed");
                } else if (firstFailure < 0) {
                    firstFailure = idx;
                }
            }
            check(firstFailure > 0, "fixture: some step should push the stuck segment below zero");
            const QString& failure = messages[static_cast<std::size_t>(firstFailure)];
            out << "  step " << firstFailure + 1 << ": " << failure << Qt::endl;
            check(failure.startsWith("Skipped") && failure.contains(QStringLiteral("不为正")),
                  "stuck segment pushed below zero was not reported as a non-positive rest length");
            check(driven.completedStepCount == firstFailure,
                  "only the steps before the stuck segment ran out of material should converge");
            out << "PASS stuck contact: non-positive segment rest length is reported, not returned" << Qt::endl;
            ++passed;
        }

        // 4) An omitted inlet defaults to span 1 (docs/SLIDING_CABLES.md).
        // Without friction the same input still drives the whole cable.
        {
            DrivenSimulationOptions options = segmentDrive(0.2, -0.3, 4);
            const auto explicitFirst = DrivenSimulationService::run(model, base, options);
            options.drivenElementRanges.front().segmentIndex = 0;
            const auto implicitFirst = DrivenSimulationService::run(model, base, options);
            check(implicitFirst.completedStepCount == 4 && explicitFirst.completedStepCount == 4,
                  "default and explicit span 1 must both complete");
            for (int i = 0; i < 4; ++i) {
                const auto& a = explicitFirst.steps.at(i).frictionContacts.at(0);
                const auto& b = implicitFirst.steps.at(i).frictionContacts.at(0);
                check(std::abs(a.slip - b.slip) < 1.e-10 &&
                      std::abs(a.leftForce - b.leftForce) < 1.e-6 &&
                      std::abs(a.rightForce - b.rightForce) < 1.e-6,
                      "omitted inlet differs from span 1");
            }

            options.frictionMode = "disabled";
            const DrivenSimulationResult frictionless = DrivenSimulationService::run(model, base, options);
            check(frictionless.completedStepCount == 4, "frictionless whole-cable drive did not complete");
            const FormFindingResult& last = frictionless.steps.back().formFindingResult;
            double force = 0.0;
            for (std::size_t idx = 0; idx < last.tables.modelElementIds.size() && idx < last.elementForces.size(); ++idx) {
                if (last.tables.modelElementIds[idx] == 1) {
                    force = last.elementForces[idx];
                }
            }
            const double expected = kAxialRigidity * ((kG1 + kG2) / (kBaseRestLength - 0.3) - 1.0);
            check(std::abs(force - expected) < 1.0e-6 * expected,
                  "frictionless whole-cable force " + std::to_string(force) + " != " + std::to_string(expected));
            out << "PASS default inlet is span 1; frictionless whole-cable drive still works"
                << Qt::endl;
            ++passed;
        }

        out << passed << " passed, 0 failed" << Qt::endl;
        return 0;
    } catch (const std::exception& error) {
        out << "FAIL " << error.what() << Qt::endl;
        out << passed << " passed, 1 failed" << Qt::endl;
        return 1;
    }
}
