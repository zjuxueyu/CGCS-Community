#include "analysis/DrivenSimulationService.h"
#include "analysis/FormFindingService.h"
#include "analysis/StaticFrictionAnalysisService.h"
#include "model/RealJointBuilder.h"

#include <QCoreApplication>
#include <QTextStream>
#include <algorithm>
#include <cmath>
#include <stdexcept>

using namespace gt::model;
using namespace gt::analysis;

namespace {
void check(bool value, const char *message) {
    if (!value)
        throw std::runtime_error(message);
}
GuiModel mixedCable() {
    std::vector<GeneralizedNode> nodes;
    for (const auto &p : std::vector<gt::math::Vector3>{{-2, 0, 0}, {0, 0, 0}, {0, 2, 0}, {2, 2, 0}}) {
        GeneralizedNode n;
        n.id = int(nodes.size()) + 1;
        n.kind = "Single node";
        Subnode s;
        s.id = n.id;
        s.preciseLocalCoord = p;
        s.localCoord = QVector3D(p.x(), p.y(), p.z());
        n.subnodes = {s};
        nodes.push_back(n);
    }
    Element e;
    e.id = 1;
    e.role = "Cable";
    e.subnodeIds = {1, 2, 3, 4};
    e.elasticModulus = 1e8;
    e.area = 1e-4;
    e.stiffness = 1e4;
    e.restLength = 5.94;
    GuiModel m;
    m.replaceData(nodes, {e}, {}, {}, {}, {}, {});
    RealJointOptions o;
    o.jointType = "spherical_hub";
    o.cableConnection = "sliding";
    o.lightweightPreview = true;
    auto result = createBasicRealJoints(&m, {2}, {}, o);
    if (!result.success)
        throw std::runtime_error(result.message.toStdString());
    o.cableConnection = "friction";
    result = createBasicRealJoints(&m, {3}, {}, o);
    if (!result.success)
        throw std::runtime_error(result.message.toStdString());
    for (int id : {1, 2, 3, 4}) {
        const auto *n = m.findGeneralizedNode(id);
        const auto center = n->subnodes.front();
        check(m.addSupportConstraint("fixed", center.id, {true, true, true}, center.localCoord,
                                     {id == 2 || id == 3, id == 2 || id == 3, id == 2 || id == 3}) > 0,
              "support fixture");
    }
    return m;
}
void changingWrap(bool reverse, bool decreasingAngle) {
    const double x = decreasingAngle ? -1. : 1.;
    std::vector<GeneralizedNode> nodes;
    for (const auto& p : std::vector<gt::math::Vector3>{{-2,0,0}, {0,0,0}, {x,1,0}}) {
        GeneralizedNode n;
        n.id = int(nodes.size()) + 1;
        n.kind = "Single node";
        Subnode a;
        a.id = n.id;
        a.preciseLocalCoord = p;
        a.localCoord = QVector3D(p.x(), p.y(), p.z());
        n.subnodes = {a};
        nodes.push_back(n);
    }
    Element cable;
    cable.id = 1;
    cable.role = "Cable";
    cable.analysisType = 1;
    cable.subnodeIds = reverse ? std::vector<int>{3,2,1} : std::vector<int>{1,2,3};
    cable.elasticModulus = 1.e8;
    cable.area = 1.e-4;
    cable.stiffness = 1.e4;
    cable.restLength = (2. + std::sqrt(2.)) / 1.01;
    GuiModel model;
    model.replaceData(nodes, {cable}, {}, {}, {}, {}, {});
    for (int id : {1,2,3})
        check(model.addSupportConstraint("guide", id, {true, id != 3, true},
                                         model.findSubnode(id)->localCoord) > 0, "wrap test supports");
    const int base = model.addLoadGroup("base");
    const int pull = model.addLoadGroup("pull");
    check(model.addPointLoad("base", 3, base, {0,70,0}) > 0 &&
          model.addPointLoad("ramp", 3, pull, {0,60,0}) > 0, "wrap test loads");
    StaticFrictionAnalysisService::Options o;
    o.baselineModel = model;
    o.formFindingOptions.considerLoads = true;
    o.formFindingOptions.activeLoadGroupIds = {base,pull};
    o.formFindingOptions.autoResidualTolerance = false;
    o.formFindingOptions.residualTolerance = 1.e-8;
    o.formFindingOptions.maxIterations = 250;
    o.globalFrictionMu = .05;
    o.loadSteppingEnabled = o.autoSubsteppingEnabled = true;
    o.stepCount = 5;
    o.steppedLoadGroupIds = {pull};
    const auto r = StaticFrictionAnalysisService::run(makeStaticTask(1, "changing angle"), o);
    if (!r.ok) throw std::runtime_error(r.errorMessage.toStdString());
    const auto& history = r.staticResult.frictionSteps;
    check(history.size() >= 5 && history.size() == r.staticResult.steps.size(), "incomplete wrap history");
    bool sliding = false;
    double energy = 0.;
    for (const auto& f : history) {
        check(f.contacts.size() == 1, "missing guide");
        const auto& c = f.contacts.front();
        const double scale = std::exp(o.globalFrictionMu * c.wrapAngle);
        const double large = std::max(c.leftForce, c.rightForce);
        const double small = std::min(c.leftForce, c.rightForce);
        check(large - scale * small < 1.e-5, "capstan excess using the converged wrap angle");
        if (c.state != "stick") {
            sliding = true;
            check((reverse ? c.leftForce : c.rightForce) == large &&
                  std::abs(large - scale * small) < 1.e-5, "sliding at stale wrap angle");
        }
        check(c.dissipatedEnergy + 1.e-10 >= energy, "lost work on replay");
        energy = c.dissipatedEnergy;
    }
    check(sliding && energy > 0., "no sliding in changing-angle fixture");
}
void checkDefinitions(const GuiModel &model, const std::vector<FrictionalCableDefinition> &cables) {
    bool sliding = false, friction = false;
    for (const auto &cable : cables)
        for (size_t i = 0; i < cable.contacts.size(); ++i) {
            const auto *owner = model.findGeneralizedNode(model.ownerNodeIdForSubnode(cable.subnodeIds[i + 1]));
            const bool free = owner->realJoint["options"].toObject()["cableConnection"].toString() == "sliding";
            if (free) {
                check(cable.contacts[i].wrapAngle == 0, "sliding contact received a capstan limit");
                sliding = true;
            } else {
                check(cable.contacts[i].wrapAngle > 0, "friction contact lost its angle");
                friction = true;
            }
        }
    check(sliding && friction, "mixed contacts missing");
}
} // namespace

int main(int argc, char **argv) {
    QCoreApplication app(argc, argv);
    QTextStream out(stdout);
    try {
        auto model = mixedCable();
        GuiModel segmented;
        std::vector<FrictionalCableDefinition> cables;
        QString error;
        check(StaticFrictionAnalysisService::prepareDynamicFrictionModel(model, .4, &segmented, &cables, &error),
              "dynamic preparation failed");
        checkDefinitions(model, cables);
        out << "PASS mixed sliding/friction dynamic preparation" << Qt::endl;
        check(StaticFrictionAnalysisService::bakeDynamicFrictionRestLengthsAtEquilibrium(&segmented, &cables, nullptr,
                                                                                         nullptr, &error),
              "equilibrium baking failed");
        checkDefinitions(model, cables);
        out << "PASS equilibrium baking preserves local friction modes" << Qt::endl;

        FormFindingOptions baselineOptions;
        baselineOptions.considerLoads = false;
        baselineOptions.considerSelfWeight = false;
        baselineOptions.residualTolerance = 1e-6;
        baselineOptions.maxIterations = 1000;
        const auto base = FormFindingService::run(model, baselineOptions);
        check(base.exitFlag > 0, "fixed cable baseline did not converge");
        DrivenSimulationOptions options;
        options.frictionMode = "enabled";
        options.globalFrictionMu = .4;
        options.targetElementIds = {1};
        options.drivenElementRanges = {{1, 1, 0, -.01, 1, 2}};
        options.stepCount = 2;
        options.maxIterations = 1000;
        options.autoResidualTolerance = false;
        options.residualTolerance = 1e-6;
        options.considerSelfWeight = false;
        const auto driven = DrivenSimulationService::run(model, base, options);
        check(driven.completedStepCount == 2 && !driven.steps.empty(), "mixed friction drive did not complete");
        bool freeChecked = false, frictionChecked = false;
        for (const auto &contact : driven.steps.back().frictionContacts) {
            const auto *owner = model.findGeneralizedNode(model.ownerNodeIdForSubnode(contact.subnodeId));
            if (owner->realJoint["options"].toObject()["cableConnection"].toString() == "sliding") {
                check(contact.capstanLimit == 0, "driven sliding contact had nonzero friction");
                check(std::abs(contact.leftForce - contact.rightForce) < 1e-3, "sliding contact forces differ");
                freeChecked = true;
            } else {
                check(contact.capstanLimit > 0, "driven friction contact lost resistance");
                frictionChecked = true;
            }
        }
        check(freeChecked && frictionChecked, "driven contact results missing");
        out << "PASS driven mixed contacts: sliding equalizes tension, friction retains its limit" << Qt::endl;
        auto loaded = model;
        check(loaded.removeConstraint(4), "end support fixture");
        check(loaded.addSupportConstraint("end guide", 4, {false, true, true}, {2, 2, 0}) > 0, "end guide fixture");
        const int group = loaded.addLoadGroup("pull");
        loaded.addPointLoad("pull", 4, group, {200, 0, 0});
        StaticFrictionAnalysisService::Options staticOptions;
        staticOptions.baselineModel = loaded;
        staticOptions.baseResult = base;
        staticOptions.globalFrictionMu = .4;
        staticOptions.formFindingOptions = baselineOptions;
        staticOptions.formFindingOptions.considerLoads = true;
        staticOptions.formFindingOptions.activeLoadGroupIds = {group};
        auto task = makeStaticTask(1, "mixed joints");
        const auto solved = StaticFrictionAnalysisService::run(task, staticOptions);
        if (!solved.ok)
            throw std::runtime_error(solved.errorMessage.toStdString());
        check(!solved.staticResult.frictionSteps.empty(), "static contacts missing");
        freeChecked = false;
        for (const auto &contact : solved.staticResult.frictionSteps.back().contacts) {
            const auto *owner = model.findGeneralizedNode(model.ownerNodeIdForSubnode(contact.subnodeId));
            if (owner->realJoint["options"].toObject()["cableConnection"].toString() == "sliding") {
                check(contact.utilization == 0 && std::abs(contact.leftForce - contact.rightForce) < 1e-3,
                      "static sliding contact did not equalize tension");
                freeChecked = true;
            }
        }
        check(freeChecked, "static sliding contacts missing");
        out << "PASS loaded static mixed contacts equalize sliding tension" << Qt::endl;
        for (bool reverse : {false, true})
            for (bool decreasing : {false, true})
                changingWrap(reverse, decreasing);
        out << "PASS changing wrap angles and both sliding directions" << Qt::endl;
        out << "8 passed, 0 failed" << Qt::endl;
        return 0;
    } catch (const std::exception &e) {
        out << "FAIL " << e.what() << Qt::endl;
        return 1;
    }
}
