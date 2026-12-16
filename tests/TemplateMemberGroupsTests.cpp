// Every structure template groups the members it creates by member family, named in Chinese
// (rings numbered from the inside out): 网架 上弦/下弦/腹杆, 球面网壳 环向杆k + 径/斜杆k (or 杆件k
// bands), 索穹顶 脊索k/斜索k/环索k/撑杆k/中心撑杆, and so on. Each member lands in exactly one
// group of its kind, a second template of the same kind gets "名称 (2)", and result.data["groups"]
// lists what was written.
// Build and run (rebuild general_tensegrity_native first):
//   python tests/run_solid_modeling_integration_tests.py --source tests/TemplateMemberGroupsTests.cpp
//          --work-dir <dir>
#include "model/GroupingService.h"
#include "model/GuiModel.h"
#include "templates/CableDomeTemplateService.h"
#include "templates/CableNetTemplateService.h"
#include "templates/CableTrussTemplateService.h"
#include "templates/CurveGridFrameTemplateService.h"
#include "templates/InflatableCapsuleTemplateService.h"
#include "templates/RingTrussTemplateService.h"
#include "templates/SpaceFrameTemplateService.h"
#include "templates/SphericalShellTemplateService.h"
#include "templates/StringTrussTemplateService.h"
#include "templates/TransmissionTowerTemplateService.h"

#include <QCoreApplication>
#include <QElapsedTimer>
#include <QJsonArray>
#include <QJsonObject>
#include <QStringList>

#include <cmath>
#include <iostream>
#include <map>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

namespace {
using namespace gt::model;
using namespace gt::templates;

int checks = 0;
void check(bool ok, const std::string& message) {
    ++checks;
    if (!ok) {
        throw std::runtime_error(message);
    }
}

std::string str(const QString& text) {
    return text.toStdString();
}

const ItemGroup* findGroup(const GuiModel& model, const QString& objectType, const QString& name) {
    const std::vector<ItemGroup>& groups = objectType == QStringLiteral("node") ? model.nodeGroups() : model.elementGroups();
    for (const ItemGroup& group : groups) {
        if (group.objectType == objectType && group.name == name) {
            return &group;
        }
    }
    return nullptr;
}

// Names of the groups of one kind in model order.
QStringList groupNames(const GuiModel& model, const QString& objectType) {
    QStringList names;
    for (const ItemGroup& group : model.elementGroups()) {
        if (group.objectType == objectType) {
            names << group.name;
        }
    }
    return names;
}

// The groups named in `expected` hold exactly these members, and no member of `members`
// sits outside them or in two groups.
void checkGroups(const GuiModel& model,
                 const QString& objectType,
                 const std::map<QString, std::vector<int>>& expected,
                 const std::vector<int>& members,
                 const std::string& label) {
    std::map<int, int> hits;
    for (const auto& [name, ids] : expected) {
        const ItemGroup* group = findGroup(model, objectType, name);
        check(group != nullptr, label + ": group " + str(name) + " exists");
        check(std::set<int>(group->memberIds.begin(), group->memberIds.end()) == std::set<int>(ids.begin(), ids.end()),
              label + ": group " + str(name) + " holds its members (" + std::to_string(group->memberIds.size()) + " vs "
                  + std::to_string(ids.size()) + ")");
    }
    for (const ItemGroup& group : model.elementGroups()) {
        if (group.objectType != objectType) {
            continue;
        }
        for (int id : group.memberIds) {
            ++hits[id];
        }
    }
    for (int id : members) {
        check(hits[id] == 1, label + ": member " + std::to_string(id) + " is in exactly one group");
    }
}

void checkSummary(const QJsonObject& data, int expectedGroups, const std::string& label) {
    const QJsonArray groups = data.value(QStringLiteral("groups")).toArray();
    check(groups.size() == expectedGroups,
          label + ": data.groups lists " + std::to_string(expectedGroups) + " groups (got " + std::to_string(groups.size()) + ")");
}

// Groups whose name is family + number, in numeric order.
std::vector<const ItemGroup*> numbered(const GuiModel& model, const QString& objectType, const QString& family) {
    std::vector<const ItemGroup*> found;
    for (int index = 1;; ++index) {
        const ItemGroup* group = findGroup(model, objectType, QStringLiteral("%1%2").arg(family).arg(index));
        if (group == nullptr) {
            break;
        }
        found.push_back(group);
    }
    return found;
}

void spaceFrames() {
    GuiModel model;
    SpaceFrameTemplateOptions options;
    const auto first = createSpaceFrame(model, options);
    check(first.ok, "space frame is created");
    std::vector<int> upper;
    std::vector<int> lower;
    std::vector<int> web;
    for (int id : first.beamElementIds) {
        const QString name = model.findBeamElement(id)->name;
        (name.contains(QStringLiteral("Upper")) ? upper : name.contains(QStringLiteral("Lower")) ? lower : web).push_back(id);
    }
    checkGroups(model, QStringLiteral("beam"),
                {{QStringLiteral("上弦"), upper}, {QStringLiteral("下弦"), lower}, {QStringLiteral("腹杆"), web}},
                first.beamElementIds, "space frame");
    checkSummary(first.data, 3, "space frame");
    check(groupNames(model, QStringLiteral("beam")) == QStringList({QStringLiteral("上弦"), QStringLiteral("下弦"), QStringLiteral("腹杆")}),
          "space frame groups are ordered 上弦/下弦/腹杆");

    // A second frame in the same model gets numbered copies of the names.
    options.name = QStringLiteral("Second Frame");
    const auto second = createSpaceFrame(model, options);
    check(second.ok && findGroup(model, QStringLiteral("beam"), QStringLiteral("上弦 (2)")) != nullptr
              && findGroup(model, QStringLiteral("beam"), QStringLiteral("腹杆 (2)")) != nullptr,
          "a second space frame gets 上弦 (2) / 腹杆 (2)");
    check(second.data.value(QStringLiteral("groups")).toArray().first().toObject().value(QStringLiteral("name")).toString()
              == QStringLiteral("上弦 (2)"),
          "data.groups reports the renamed group");
    check(findGroup(model, QStringLiteral("beam"), QStringLiteral("上弦"))->memberIds.size() == upper.size(),
          "the first frame's groups are untouched");

    GuiModel single;
    SpaceFrameTemplateOptions singleOptions;
    singleOptions.doubleLayer = false;
    const auto grid = createSpaceFrame(single, singleOptions);
    checkGroups(single, QStringLiteral("beam"), {{QStringLiteral("网格杆"), grid.beamElementIds}}, grid.beamElementIds,
                "single-layer frame");
}

void curveGridFrame() {
    GuiModel model;
    CurveGridFrameTemplateOptions options;
    for (int i = 0; i <= 20; ++i) {
        const double t = 3.14159265358979 * i / 20.0;
        options.curvePoints.emplace_back(static_cast<float>(-40.0 * std::cos(t)), 0.0f, static_cast<float>(15.0 * std::sin(t)));
    }
    const auto result = createCurveGridFrame(model, options);
    check(result.ok, "curve grid frame is created");
    std::vector<int> upper;
    std::vector<int> lower;
    std::vector<int> web;
    for (int id : result.beamElementIds) {
        const QString name = model.findBeamElement(id)->name;
        (name.contains(QStringLiteral("Upper")) ? upper : name.contains(QStringLiteral("Lower")) ? lower : web).push_back(id);
    }
    checkGroups(model, QStringLiteral("beam"),
                {{QStringLiteral("上弦"), upper}, {QStringLiteral("下弦"), lower}, {QStringLiteral("腹杆"), web}},
                result.beamElementIds, "curve grid frame");
}

double planeRadius(const GuiModel& model, int subnodeId) {
    const auto& p = model.findSubnode(subnodeId)->preciseLocalCoord;
    return std::hypot(p.x(), p.y());
}

void ringedShell(const QString& type) {
    GuiModel model;
    SphericalShellTemplateOptions options;
    options.type = type;
    const auto result = createSphericalShell(model, options);
    const std::string label = "shell " + str(type);
    check(result.ok, label + " is created");
    const auto hoops = numbered(model, QStringLiteral("beam"), QStringLiteral("环向杆"));
    const auto crosses = numbered(model, QStringLiteral("beam"), QStringLiteral("径/斜杆"));
    check(!hoops.empty() && hoops.size() == crosses.size(), label + ": as many 环向杆 as 径/斜杆 groups");
    std::vector<int> grouped;
    double previousRadius = -1.0;
    for (std::size_t ring = 0; ring < hoops.size(); ++ring) {
        // Every hoop member of ring k sits at the same plane radius, rings grow outwards.
        double radius = -1.0;
        for (int id : hoops[ring]->memberIds) {
            const BeamElement* beam = model.findBeamElement(id);
            const double a = planeRadius(model, beam->startSubnodeId);
            const double b = planeRadius(model, beam->endSubnodeId);
            check(std::abs(a - b) < 1.0e-4, label + ": 环向杆 members join nodes of one ring");
            check(radius < 0.0 || std::abs(a - radius) < 1.0e-4, label + ": one 环向杆 group is one ring");
            radius = a;
        }
        check(radius > previousRadius, label + ": 环向杆 groups are numbered from the crown outwards");
        previousRadius = radius;
        grouped.insert(grouped.end(), hoops[ring]->memberIds.begin(), hoops[ring]->memberIds.end());
        grouped.insert(grouped.end(), crosses[ring]->memberIds.begin(), crosses[ring]->memberIds.end());
    }
    check(std::set<int>(grouped.begin(), grouped.end()) == std::set<int>(result.beamElementIds.begin(), result.beamElementIds.end()),
          label + ": the ring groups cover every member");
    checkSummary(result.data, static_cast<int>(2 * hoops.size()), label);
}

void bandedShell(const QString& type, int frequency) {
    GuiModel model;
    SphericalShellTemplateOptions options;
    options.type = type;
    options.frequency = frequency;
    const auto result = createSphericalShell(model, options);
    const std::string label = "shell " + str(type);
    check(result.ok, label + " is created");
    const auto bands = numbered(model, QStringLiteral("beam"), QStringLiteral("杆件"));
    check(!bands.empty() && static_cast<int>(bands.size()) <= frequency, label + ": at most frequency 杆件 bands");
    std::vector<int> grouped;
    double previousMax = 0.0;
    for (const ItemGroup* band : bands) {
        double maxRadius = 0.0;
        for (int id : band->memberIds) {
            const BeamElement* beam = model.findBeamElement(id);
            maxRadius = std::max(maxRadius, 0.5 * (planeRadius(model, beam->startSubnodeId)
                                                   + planeRadius(model, beam->endSubnodeId)));
        }
        check(maxRadius >= previousMax, label + ": bands are numbered outwards");
        previousMax = maxRadius;
        grouped.insert(grouped.end(), band->memberIds.begin(), band->memberIds.end());
    }
    checkGroups(model, QStringLiteral("beam"), {}, result.beamElementIds, label);
    check(grouped.size() == result.beamElementIds.size(), label + ": the bands cover every member");
}

void ringTruss() {
    GuiModel model;
    RingTrussTemplateOptions options;
    const auto result = createRingTruss(model, options);
    check(result.ok, "ring truss is created");
    std::vector<int> all = result.chordBeamElementIds;
    all.insert(all.end(), result.frameBeamElementIds.begin(), result.frameBeamElementIds.end());
    all.insert(all.end(), result.webBeamElementIds.begin(), result.webBeamElementIds.end());
    checkGroups(model, QStringLiteral("beam"),
                {{QStringLiteral("弦杆"), result.chordBeamElementIds},
                 {QStringLiteral("横隔"), result.frameBeamElementIds},
                 {QStringLiteral("腹杆"), result.webBeamElementIds}},
                all, "ring truss");
}

void cableNet() {
    GuiModel model;
    CableNetTemplateOptions options;
    options.equilibriumMode = CableEquilibriumMode::None;
    options.includeRingBeam = true;
    const auto result = createCableNet(model, options);
    check(result.ok && !result.ringBeamBeamElementIds.empty(), "cable net with ring beam is created");
    std::vector<int> cables = result.carryingCableElementIds;
    cables.insert(cables.end(), result.stabilizingCableElementIds.begin(), result.stabilizingCableElementIds.end());
    checkGroups(model, QStringLiteral("element"),
                {{QStringLiteral("承重索"), result.carryingCableElementIds},
                 {QStringLiteral("稳定索"), result.stabilizingCableElementIds}},
                cables, "cable net");
    const auto chords = findGroup(model, QStringLiteral("beam"), QStringLiteral("环梁弦杆"));
    const auto frames = findGroup(model, QStringLiteral("beam"), QStringLiteral("环梁横隔"));
    const auto webs = findGroup(model, QStringLiteral("beam"), QStringLiteral("环梁腹杆"));
    check(chords != nullptr && frames != nullptr && webs != nullptr, "ring beam groups exist");
    checkGroups(model, QStringLiteral("beam"), {}, result.ringBeamBeamElementIds, "cable net ring beam");
    checkSummary(result.data, 5, "cable net");
}

void cableDome(const QString& type, int ridgeAndDiagonalPerSector) {
    GuiModel model;
    CableDomeTemplateOptions options;
    options.type = type;
    options.equilibriumMode = CableEquilibriumMode::None;
    const auto result = createCableDome(model, options);
    const std::string label = "dome " + str(type);
    check(result.ok, label + " is created");
    std::vector<int> members = result.ridgeCableElementIds;
    for (const auto* ids : {&result.hoopCableElementIds, &result.diagonalCableElementIds, &result.strutElementIds}) {
        members.insert(members.end(), ids->begin(), ids->end());
    }
    checkGroups(model, QStringLiteral("element"), {}, members, label);
    const auto ridges = numbered(model, QStringLiteral("element"), QStringLiteral("脊索"));
    const auto diagonals = numbered(model, QStringLiteral("element"), QStringLiteral("斜索"));
    const auto hoops = numbered(model, QStringLiteral("element"), QStringLiteral("环索"));
    const auto struts = numbered(model, QStringLiteral("element"), QStringLiteral("撑杆"));
    const ItemGroup* center = findGroup(model, QStringLiteral("element"), QStringLiteral("中心撑杆"));
    check(!ridges.empty() && !diagonals.empty() && !hoops.empty() && !struts.empty() && center != nullptr
              && center->memberIds.size() == 1,
          label + ": 脊索k/斜索k/环索k/撑杆k/中心撑杆 groups exist");
    // Ring 1 fans out from the crown (one cable per upper node); outer rings carry
    // ridgeAndDiagonalPerSector cables per sector.
    for (const auto& family : {ridges, diagonals}) {
        check(static_cast<int>(family.front()->memberIds.size()) <= options.sectorCount,
              label + ": " + str(family.front()->name) + " is the crown fan");
        for (std::size_t ring = 1; ring < family.size(); ++ring) {
            check(static_cast<int>(family[ring]->memberIds.size()) == ridgeAndDiagonalPerSector * options.sectorCount,
                  label + ": " + str(family[ring]->name) + " is one ring of cables");
        }
    }
    for (const auto& family : {hoops, struts}) {
        for (const ItemGroup* group : family) {
            check(static_cast<int>(group->memberIds.size()) == options.sectorCount,
                  label + ": " + str(group->name) + " is one ring");
        }
    }
    // Ring 1 is the innermost: its hoop is shorter than the next one.
    if (hoops.size() >= 2) {
        auto hoopRadius = [&](const ItemGroup* group) {
            const Element* element = model.findElement(group->memberIds.front());
            return planeRadius(model, element->subnodeIds.front());
        };
        check(hoopRadius(hoops[0]) < hoopRadius(hoops[1]), label + ": 环索1 is the innermost ring");
    }
    const QStringList order = groupNames(model, QStringLiteral("element"));
    check(order.front() == QStringLiteral("脊索1") && order.back() == QStringLiteral("中心撑杆"),
          label + ": groups run 脊索 … 中心撑杆");
}

void cableTruss() {
    GuiModel model;
    CableTrussTemplateOptions options;
    options.equilibriumMode = CableEquilibriumMode::None;
    options.includeRingBeam = true;
    const auto result = createCableTruss(model, options);
    check(result.ok, "spoke truss is created");
    const ItemGroup* upperRing = findGroup(model, QStringLiteral("element"), QStringLiteral("上内环索"));
    const ItemGroup* lowerRing = findGroup(model, QStringLiteral("element"), QStringLiteral("下内环索"));
    check(upperRing != nullptr && lowerRing != nullptr
              && static_cast<int>(upperRing->memberIds.size()) == options.sectorCount
              && static_cast<int>(lowerRing->memberIds.size()) == options.sectorCount,
          "spoke truss splits the inner ring cables into 上内环索/下内环索");
    std::vector<int> ringCables = upperRing->memberIds;
    ringCables.insert(ringCables.end(), lowerRing->memberIds.begin(), lowerRing->memberIds.end());
    checkGroups(model, QStringLiteral("element"),
                {{QStringLiteral("上径向索"), result.upperRadialCableElementIds},
                 {QStringLiteral("下径向索"), result.lowerRadialCableElementIds},
                 {QStringLiteral("上内环索"), upperRing->memberIds},
                 {QStringLiteral("下内环索"), lowerRing->memberIds},
                 {QStringLiteral("撑杆"), result.strutElementIds}},
                result.ringCableElementIds, "spoke truss");
    check(std::set<int>(ringCables.begin(), ringCables.end())
              == std::set<int>(result.ringCableElementIds.begin(), result.ringCableElementIds.end()),
          "上内环索 + 下内环索 are all the inner ring cables");
    checkGroups(model, QStringLiteral("beam"), {}, result.ringBeamBeamElementIds, "spoke truss ring beam");
    checkSummary(result.data, 8, "spoke truss");
}

void capsule() {
    GuiModel model;
    InflatableCapsuleTemplateOptions options;
    options.includeLongitudinalCables = true;
    const auto result = createInflatableCapsule(model, options);
    check(result.ok && !result.membraneElementIds.empty() && !result.hoopCableElementIds.empty(),
          "capsule is created with membranes and hoop cables");
    std::map<QString, std::vector<int>> expected = {
        {QStringLiteral("膜面"), result.membraneElementIds},
        {options.halfCapsule ? QStringLiteral("跨向覆盖索") : QStringLiteral("环向覆盖索"), result.hoopCableElementIds}};
    if (!result.longitudinalCableElementIds.empty()) {
        expected.emplace(QStringLiteral("纵向覆盖索"), result.longitudinalCableElementIds);
    }
    std::vector<int> members;
    for (const auto& [name, ids] : expected) {
        members.insert(members.end(), ids.begin(), ids.end());
    }
    checkGroups(model, QStringLiteral("element"), expected, members, "capsule");
}

void stringTruss() {
    GuiModel model;
    StringTrussTemplateOptions options;
    options.trussCount = 3;
    options.roofBracingMode = QStringLiteral("end_bays");
    const auto result = createStringTruss(model, options);
    check(result.ok, "string truss is created");
    std::vector<int> beams = result.upperChordBeamElementIds;
    beams.insert(beams.end(), result.lowerChordBeamElementIds.begin(), result.lowerChordBeamElementIds.end());
    beams.insert(beams.end(), result.frameBeamElementIds.begin(), result.frameBeamElementIds.end());
    beams.insert(beams.end(), result.webBeamElementIds.begin(), result.webBeamElementIds.end());
    beams.insert(beams.end(), result.longitudinalTieBeamElementIds.begin(), result.longitudinalTieBeamElementIds.end());
    beams.insert(beams.end(), result.roofBracingBeamElementIds.begin(), result.roofBracingBeamElementIds.end());
    checkGroups(model, QStringLiteral("beam"),
                {{QStringLiteral("上弦"), result.upperChordBeamElementIds},
                 {QStringLiteral("下弦"), result.lowerChordBeamElementIds},
                 {QStringLiteral("横隔"), result.frameBeamElementIds},
                 {QStringLiteral("腹杆"), result.webBeamElementIds},
                 {QStringLiteral("纵向系杆"), result.longitudinalTieBeamElementIds},
                 {QStringLiteral("屋面支撑"), result.roofBracingBeamElementIds}},
                beams, "string truss beams");
    std::vector<int> lines = result.cableElementIds;
    lines.insert(lines.end(), result.strutElementIds.begin(), result.strutElementIds.end());
    checkGroups(model, QStringLiteral("element"),
                {{QStringLiteral("下弦索"), result.cableElementIds},
                 {QStringLiteral("撑杆"), result.strutElementIds}},
                lines, "string truss lines");
    checkSummary(result.data, 8, "string truss");
}

void tower() {
    GuiModel model;
    const TransmissionTowerTemplateOptions options = transmissionTowerTypeDefaults(QStringLiteral("cup"));
    const auto result = createTransmissionLine(model, options);
    check(result.ok, "transmission line is created");
    check(static_cast<int>(numbered(model, QStringLiteral("beam"), QStringLiteral("铁塔")).size()) == options.towerCount,
          "one 铁塔k group per tower");
    std::vector<int> beams = result.legBeamElementIds;
    beams.insert(beams.end(), result.braceBeamElementIds.begin(), result.braceBeamElementIds.end());
    checkGroups(model, QStringLiteral("beam"), {}, beams, "tower beams");
    std::vector<int> cables = result.conductorElementIds;
    cables.insert(cables.end(), result.groundWireElementIds.begin(), result.groundWireElementIds.end());
    cables.insert(cables.end(), result.insulatorElementIds.begin(), result.insulatorElementIds.end());
    checkGroups(model, QStringLiteral("element"),
                {{QStringLiteral("导线"), result.conductorElementIds},
                 {QStringLiteral("地线"), result.groundWireElementIds},
                 {QStringLiteral("绝缘子串"), result.insulatorElementIds}},
                cables, "tower cables");
}

void largeGroupsStayLinear() {
    // A 100x100 frame puts ~20000 beams in each chord group; every later edit re-checks all
    // group members, which used to be quadratic.
    GuiModel model;
    SpaceFrameTemplateOptions options;
    options.divisionsX = 100;
    options.divisionsY = 100;
    QElapsedTimer timer;
    timer.start();
    const auto result = createSpaceFrame(model, options);
    const qint64 buildMs = timer.elapsed();
    check(result.ok && findGroup(model, QStringLiteral("beam"), QStringLiteral("上弦"))->memberIds.size() > 15000,
          "100x100 frame has a large 上弦 group");
    // Renaming stores every beam group back, which re-checks all their members.
    timer.restart();
    QString error;
    check(GroupingService::renameGroup(model, QStringLiteral("beams"),
                                       findGroup(model, QStringLiteral("beam"), QStringLiteral("上弦"))->id,
                                       QStringLiteral("上弦杆"), &error),
          "the 上弦 group can be renamed");
    const qint64 editMs = timer.elapsed();
    std::cout << "100x100 frame with groups: build " << buildMs << " ms, group rename " << editMs << " ms\n";
    check(buildMs < 5000 && editMs < 1000, "large groups do not slow down building or editing");
}

} // namespace

int main(int argc, char** argv) {
    QCoreApplication app(argc, argv);
    std::cout << std::unitbuf;
    try {
        spaceFrames();
        curveGridFrame();
        ringedShell(QStringLiteral("kiewitt"));
        ringedShell(QStringLiteral("schwedler"));
        bandedShell(QStringLiteral("three_way"), 8);
        bandedShell(QStringLiteral("geodesic"), 4);
        ringTruss();
        cableNet();
        cableDome(QStringLiteral("rib_ring"), 1);
        cableDome(QStringLiteral("sunflower"), 2);
        cableTruss();
        capsule();
        stringTruss();
        tower();
        largeGroupsStayLinear();
    } catch (const std::exception& exception) {
        std::cerr << "FAILED: " << exception.what() << '\n';
        return 1;
    }
    std::cout << "template member group tests passed (" << checks << " checks)\n";
    return 0;
}
