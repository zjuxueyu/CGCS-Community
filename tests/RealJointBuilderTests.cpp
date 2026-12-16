#include "model/RealJointBuilder.h"
#include "model/SectionTorsion.h"
#include "model/ConstraintValidationService.h"
#include "io/ProjectFileService.h"
#include "dialogs/RealJointOptionsWidget.h"
#include "ui/UnitValueWidget.h"
#include "analysis/FormFindingModelBuilder.h"
#include <QApplication>
#include <QCheckBox>
#include <QComboBox>
#include <QGroupBox>
#include <QFontDatabase>
#include <QJsonDocument>
#include <QTextStream>
#include <functional>
#include <stdexcept>
#include <set>
#include <limits>
#include <map>
#include <numeric>
using namespace gt::model;
using gt::math::Vector3;
namespace {
void require(bool ok, const char *message) {
    if (!ok)
        throw std::runtime_error(message);
}
GeneralizedNode node(int id, Vector3 p, float mass = 0) {
    GeneralizedNode n;
    n.id = id;
    n.name = QString::number(id);
    n.kind = "Single node";
    n.mass = mass;
    Subnode s;
    s.id = id;
    s.name = "P1";
    s.preciseLocalCoord = p;
    s.localCoord = QVector3D(p.x(), p.y(), p.z());
    n.subnodes = {s};
    return n;
}
Element line(int id, std::vector<int> ids, QString role = "Cable", double rest = 2) {
    Element e;
    e.id = id;
    e.name = role;
    e.subnodeIds = ids;
    e.role = role;
    e.area = 1e-4;
    e.elasticModulus = 2e11;
    e.stiffness = e.area * e.elasticModulus;
    e.restLength = rest;
    return e;
}
void seed(GuiModel &m, std::vector<GeneralizedNode> ns, std::vector<Element> es) {
    m.replaceData(ns, es, {}, {}, {}, {}, {});
}
GuiModel cross(bool continuous = false, double angle = std::numbers::pi / 2) {
    GuiModel m;
    Vector3 p(2 * std::cos(angle), 2 * std::sin(angle), 0);
    seed(m, {node(1, {0, 0, 0}), node(2, {2, 0, 0}), node(3, {-2, 0, 0}), node(4, p), node(5, -p)},
         continuous ? std::vector<Element>{line(1, {2, 1, 3}, "Cable", 3.96), line(2, {4, 1, 5}, "Cable", 3.96)}
                    : std::vector<Element>{line(1, {1, 2}), line(2, {1, 3}), line(3, {1, 4}), line(4, {1, 5})});
    return m;
}
RealJointBuildResult build(GuiModel &m, RealJointOptions o = {}, std::vector<int> ids = {1}) {
    o.lightweightPreview = true;
    return createBasicRealJoints(&m, ids, {}, o);
}
void success(const RealJointBuildResult &r) {
    if (!r.success)
        throw std::runtime_error(r.message.toStdString());
}
double strain(const GuiModel &m, const Element &e) {
    return initialStrainFromRestLength(m.sequenceLengthPrecise(e.subnodeIds), e.restLength);
}
void closed(const GeneralizedNode &n) {
    require(!n.meshFaces.empty(), "mesh missing");
    std::map<std::pair<int, int>, int> edges;
    for (const auto &f : n.meshFaces)
        for (int i = 0; i < 3; ++i) {
            int a = f[i], b = f[(i + 1) % 3];
            require(a >= 0 && b >= 0 && a < int(n.meshVertices.size()) && b < int(n.meshVertices.size()), "mesh index");
            if (a > b)
                std::swap(a, b);
            ++edges[{a, b}];
        }
    for (auto [edge, count] : edges)
        require(count == 2, "open or nonmanifold mesh");
    require(generalizedNodeMeshVolume(n) > 0, "mesh volume");
}
struct Part {
    QVector3D low, high;
    QVector3D size() const { return high - low; }
};
// Separate closed bodies of a joint mesh, as bounding boxes.
std::vector<Part> parts(const GeneralizedNode &n) {
    std::vector<int> root(n.meshVertices.size());
    std::iota(root.begin(), root.end(), 0);
    std::function<int(int)> find = [&](int i) { return root[i] == i ? i : root[i] = find(root[i]); };
    for (const auto &f : n.meshFaces)
        for (int i = 0; i < 3; ++i)
            root[find(f[i])] = find(f[(i + 1) % 3]);
    std::map<int, Part> bodies;
    for (const auto &f : n.meshFaces)
        for (int index : f) {
            const QVector3D p = n.meshVertices[index];
            auto [it, fresh] = bodies.try_emplace(find(index), Part{p, p});
            for (int axis = 0; axis < 3; ++axis) {
                it->second.low[axis] = std::min(it->second.low[axis], p[axis]);
                it->second.high[axis] = std::max(it->second.high[axis], p[axis]);
            }
        }
    std::vector<Part> list;
    for (const auto &[id, part] : bodies)
        list.push_back(part);
    return list;
}
// Every body must touch the rest: a nut in the air or a wheel without a bracket fails.
void assembled(const GeneralizedNode &n) {
    const auto list = parts(n);
    std::vector<bool> reached(list.size(), false);
    std::vector<size_t> open{0};
    reached[0] = true;
    constexpr float gap = 1e-4f;
    while (!open.empty()) {
        const size_t i = open.back();
        open.pop_back();
        for (size_t j = 0; j < list.size(); ++j) {
            bool touches = !reached[j];
            for (int axis = 0; axis < 3; ++axis)
                touches = touches && list[i].low[axis] <= list[j].high[axis] + gap &&
                          list[j].low[axis] <= list[i].high[axis] + gap;
            if (touches) {
                reached[j] = true;
                open.push_back(j);
            }
        }
    }
    require(std::all_of(reached.begin(), reached.end(), [](bool ok) { return ok; }), "floating part");
}
// Hexagons of the bolt size: a nut or a bolt head, narrower than its washer.
std::vector<Part> fasteners(const GeneralizedNode &n, double bolt) {
    std::vector<Part> list;
    for (const auto &part : parts(n)) {
        const auto s = part.size();
        const float width = std::max({s.x(), s.y(), s.z()}), height = std::min({s.x(), s.y(), s.z()});
        if (width > bolt * 1.5 && width < bolt * 1.95 && height > bolt * .5 && height < bolt)
            list.push_back(part);
    }
    return list;
}
GuiModel member(int kind, Vector3 direction, QJsonObject section, GuiModel m = {}) {
    auto nodes = m.generalizedNodes().empty() ? std::vector<GeneralizedNode>{node(1, {0, 0, 0})} : m.generalizedNodes();
    const int id = int(nodes.size()) + 1;
    nodes.push_back(node(id, direction * 2));
    auto elements = m.elements();
    auto beams = m.beamElements();
    if (kind == 0) {
        BeamElement b;
        b.id = int(beams.size()) + 1;
        b.name = "beam";
        b.startSubnodeId = 1;
        b.endSubnodeId = id;
        b.referenceEnd = direction * 2;
        b.sectionLibraryKind = section["shape"].toString();
        b.sectionParameters = section;
        beams.push_back(b);
    } else {
        auto e = line(int(elements.size()) + 1, {1, id}, kind == 1 ? "Strut" : "Cable");
        e.sectionLibraryKind = section["shape"].toString();
        e.sectionParameters = section;
        elements.push_back(e);
    }
    GuiModel next;
    next.replaceData(std::move(nodes), std::move(elements), {}, {}, {}, {}, {}, {}, {}, {}, std::move(beams));
    return next;
}
} // namespace
int main(int argc, char **argv) {
    QApplication app(argc, argv);
    QTextStream out(stdout);
    int passed = 0, failed = 0;
#ifdef Q_OS_WIN
    const int fontId = QFontDatabase::addApplicationFont(QStringLiteral("C:/Windows/Fonts/msyh.ttc"));
    if (fontId >= 0)
        app.setFont(QFont(QFontDatabase::applicationFontFamilies(fontId).front(), 10));
#endif
    auto test = [&](const char *name, std::function<void()> f) {
        try {
            f();
            ++passed;
            out << "PASS " << name << Qt::endl;
        } catch (const std::exception &e) {
            ++failed;
            out << "FAIL " << name << ": " << e.what() << Qt::endl;
        }
    };
    test("all load families, mass, source IDs and groups survive", [] {
        GuiModel m;
        auto membrane = line(2, {3, 4, 5});
        membrane.family = "membrane";
        membrane.thickness = .001;
        InflationLoad pressure;
        pressure.id = 1;
        pressure.targetMembraneElementIds = {2};
        pressure.initialGaugePressure = 1000;
        TemperatureLoad temperature;
        temperature.id = 1;
        temperature.targets = {{TemperatureLoadTargetKind::LineElement, 1}};
        temperature.deltaTemperature = 20;
        PointLoad p;
        p.id = 1;
        p.targetSubnodeId = 1;
        p.preciseForce = {0, 0, -10};
        Constraint c;
        c.id = 1;
        c.type = "Support";
        c.subnodeIds = {1};
        c.fixedTranslations = {true, true, true};
        m.replaceData(
            {node(1, {0, 0, 0}, 25), node(2, {2, 0, 0}), node(3, {0, 0, 2}), node(4, {1, 0, 2}), node(5, {0, 1, 2})},
            {line(1, {1, 2}), membrane}, {}, {p}, {}, {}, {c}, {}, {{1, "nodes", "node", {1}, {}}},
            {{1, "lines", "element", {1}, {}}}, {}, {temperature}, {pressure});
        success(build(m));
        require(m.inflationLoads().size() == 1 && m.temperatureLoads().size() == 1, "load loss");
        require(m.findGeneralizedNode(1) && m.findSubnode(1), "source IDs changed");
        require(m.findGeneralizedNode(1)->mass == 25, "point mass lost");
        require(m.nodeGroups().size() == 1 && m.nodeGroups()[0].memberIds[0] == 1, "node group lost");
        require(m.loads().front().targetSubnodeId == 1 && m.constraints().front().subnodeIds[0] == 1,
                "point/support moved");
    });
    test("membrane and contact keep same body", [] {
        GuiModel m;
        auto membrane = line(2, {1, 3, 4});
        membrane.family = "membrane";
        membrane.thickness = .001;
        auto contact = line(3, {1, 3});
        contact.family = "contact";
        seed(m, {node(1, {0, 0, 0}), node(2, {2, 0, 0}), node(3, {0, 2, 0}), node(4, {0, 0, 2})},
             {line(1, {1, 2}), membrane, contact});
        success(build(m));
        require(m.ownerNodeIdForSubnode(m.findElement(1)->subnodeIds[0]) ==
                    m.ownerNodeIdForSubnode(m.findElement(2)->subnodeIds[0]),
                "membrane disconnected");
        require(m.findElement(3)->subnodeIds[0] == 1, "contact moved");
    });
    test("automatic prestressed strut conversion unchanged by request", [] {
        GuiModel m;
        seed(m, {node(1, {0, 0, 0}), node(2, {2, 0, 0})}, {line(1, {1, 2}, "Strut", 2.02)});
        success(build(m));
        require(m.elements().empty() && m.beamElements().size() == 1, "strut policy changed");
    });
    test("short spans fail atomically", [] {
        GuiModel m;
        seed(m, {node(1, {0, 0, 0}), node(2, {.08, 0, 0})}, {line(1, {1, 2}, "Strut", .08)});
        auto r = build(m, {}, {1, 2});
        require(!r.success, "reversed span accepted");
        require(m.elements().size() == 1 && m.beamElements().empty() && m.generalizedNodes().size() == 2,
                "partial mutation");
    });
    test("same-direction clamp rejected", [] {
        GuiModel m;
        seed(m, {node(1, {0, 0, 0}), node(2, {2, 0, 0}), node(3, {3, 0, 0}), node(4, {0, 2, 0}), node(5, {0, 3, 0})},
             {line(1, {1, 2}), line(2, {1, 3}), line(3, {1, 4}), line(4, {1, 5})});
        RealJointOptions o;
        o.jointType = "orthogonal_cable_clamp";
        require(!build(m, o).success, "bad pairing accepted");
    });
    test("orthogonal and angled clamps", [] {
        for (const auto &type : QStringList{"orthogonal_cable_clamp", "angled_cable_clamp"}) {
            auto m = cross(false, type.startsWith("orthogonal") ? std::numbers::pi / 2 : std::numbers::pi / 3);
            RealJointOptions o;
            o.jointType = type;
            success(build(m, o));
            closed(*m.findGeneralizedNode(1));
        }
    });
    test("fixed continuous clamp splits and preserves initial strain", [] {
        auto m = cross(true);
        RealJointOptions o;
        o.jointType = "orthogonal_cable_clamp";
        success(build(m, o));
        require(m.elements().size() == 4, "continuous fixed cable not split");
        for (const auto &e : m.elements()) {
            require(e.subnodeIds.size() == 2, "not independent spans");
            require(std::abs(strain(m, e) - (4 / 3.96 - 1)) < 1e-12, "strain changed");
        }
    });
    test("sliding continuous clamp keeps cable", [] {
        auto m = cross(true);
        RealJointOptions o;
        o.jointType = "orthogonal_cable_clamp";
        o.cableConnection = "sliding";
        success(build(m, o));
        require(m.elements().size() == 2, "sliding cable split");
        for (const auto &e : m.elements()) {
            require(e.subnodeIds.size() == 4, "clamp path missing");
            require(std::abs(strain(m, e) - (4 / 3.96 - 1)) < 1e-12, "sliding strain changed");
        }
    });
    test("template generation and parameter rebuild", [] {
        for (const auto &type : QStringList{"ear_plate", "fork_pin", "spherical_hub", "gusset_plate", "star_plate",
                                            "anchor_base", "flange"}) {
            GuiModel m;
            seed(m, {node(1, {0, 0, 0}), node(2, {2, 0, 0})}, {line(1, {1, 2})});
            RealJointOptions o;
            o.jointType = type;
            success(build(m, o));
            closed(*m.findGeneralizedNode(1));
            int port = m.elements()[0].subnodeIds[0];
            auto before = m.generalizedNodes().size();
            o.connectionLength *= 1.2;
            auto r = build(m, o);
            success(r);
            require(r.updatedNodeIds == std::vector<int>{1}, "edit created new root");
            require(m.generalizedNodes().size() == before && m.elements()[0].subnodeIds[0] == port,
                    "port IDs unstable");
            closed(*m.findGeneralizedNode(1));
        }
    });
    test("thin cables fit default pin and hole", [] {
        // Cable diameters 1.1-4.2 mm used to size the pin larger than hole - clearance.
        for (const auto &type : QStringList{"ear_plate", "fork_pin"})
            for (double area : {1e-6, 3e-6, 1e-5, 1.2e-5, 1.4e-5}) {
                GuiModel m;
                auto cable = line(1, {1, 2});
                cable.area = area;
                seed(m, {node(1, {0, 0, 0}), node(2, {2, 0, 0})}, {cable});
                RealJointOptions o;
                o.jointType = type;
                success(build(m, o));
                closed(*m.findGeneralizedNode(1));
            }
    });
    test("conflicting pin and hole ratios name the parameters", [] {
        GuiModel m;
        seed(m, {node(1, {0, 0, 0}), node(2, {2, 0, 0})}, {line(1, {1, 2})});
        RealJointOptions o;
        o.cableHeadPinDiameterRatio = 1.3;
        auto r = build(m, o);
        require(!r.success, "pin larger than hole accepted");
        require(r.message.contains(QStringLiteral("销轴直径 / 索径")), "message does not name the ratio");
    });
    test("small beam pin hole fits fork pin", [] {
        GuiModel m;
        seed(m, {node(1, {0, 0, 0}), node(2, {2, 0, 0})}, {});
        require(m.addBeamElement("beam", 1, 2, 2e11, 1e-4, 1e-8, 1e-8, 1e-8, 0, .3) > 0, "beam fixture");
        RealJointOptions o;
        o.jointType = "fork_pin";
        o.holeDiameter = .006;
        success(build(m, o));
    });
    test("existing beam spherical and revolute releases", [] {
        for (const auto &mode : QStringList{"spherical", "revolute"}) {
            GuiModel m;
            seed(m, {node(1, {0, 0, 0}), node(2, {2, 0, 0})}, {});
            require(m.addBeamElement("beam", 1, 2, 2e11, 1e-4, 1e-8, 1e-8, 1e-8, 0, .3) > 0, "beam fixture");
            RealJointOptions o;
            o.jointType = "fork_pin";
            o.beamConnection = mode;
            success(build(m, o));
            require(m.constraints().size() == 1, "hinge not added");
            require(m.constraints()[0].type.compare(mode, Qt::CaseInsensitive) == 0, "wrong hinge");
            require(m.ownerNodeIdForSubnode(m.beamElements()[0].startSubnodeId) != 1, "beam still rigid");
            const auto previous = m.constraints()[0];
            const int child = m.ownerNodeIdForSubnode(m.beamElements()[0].startSubnodeId);
            success(build(m, o));
            require(m.constraints().size() == 1 && m.generalizedNodes().size() == 3, "regeneration duplicated hinge");
            require(m.constraints()[0].id == previous.id && m.constraints()[0].subnodeIds == previous.subnodeIds,
                    "hinge IDs changed on edit");
            require(m.ownerNodeIdForSubnode(m.beamElements()[0].startSubnodeId) == child,
                    "connector owner changed on edit");
            o.beamConnection = "rigid";
            success(build(m, o));
            require(m.constraints().empty() && m.generalizedNodes().size() == 2, "owned hinge not removed");
        }
    });
    test("anchor support generation update removal", [] {
        GuiModel m;
        seed(m, {node(1, {0, 0, 0}), node(2, {2, 0, 0})}, {line(1, {1, 2})});
        RealJointOptions o;
        o.jointType = "anchor_base";
        o.supportMode = "fixed";
        success(build(m, o));
        require(m.constraints().size() == 1 && m.constraints()[0].fixedRotations[0], "support absent");
        o.supportMode = "pinned";
        success(build(m, o));
        require(m.constraints().size() == 1 && !m.constraints()[0].fixedRotations[0], "support update");
        o.supportMode = "none";
        success(build(m, o));
        require(m.constraints().empty(), "generated support retained");
    });
    test("saddle path friction metadata", [] {
        GuiModel m;
        seed(m, {node(1, {0, 0, 0}), node(2, {2, 0, 0}), node(3, {0, 2, 0})}, {line(1, {2, 1, 3}, "Cable", 3.96)});
        RealJointOptions o;
        o.jointType = "cable_saddle";
        o.cableConnection = "friction";
        success(build(m, o));
        const auto &e = m.elements()[0];
        require(e.subnodeIds.size() == size_t(o.saddleSegments + 3), "saddle path size");
        require(e.frictionEnabled && e.frictionWrapAngles.size() == e.subnodeIds.size() - 2, "friction lost");
        require(std::abs(strain(m, e) - (4 / 3.96 - 1)) < 1e-12, "saddle strain");
        closed(*m.findGeneralizedNode(1));
        success(build(m, o));
    });
    test("options roundtrip", [] {
        RealJointOptions o;
        o.jointType = "spherical_hub";
        o.bodyDiameter = .32;
        o.localAxis = {1, 2, 3};
        o.beamConnection = "spherical";
        auto json = realJointOptionsToJson(o);
        auto copy = realJointOptionsFromJson(QJsonDocument::fromJson(QJsonDocument(json).toJson()).object());
        require(realJointOptionsToJson(copy) == json, "options changed");
    });
    test("invalid dimensions and nonfinite inputs rejected", [] {
        for (int i = 0; i < 4; ++i) {
            auto m = cross();
            RealJointOptions o;
            if (i == 0)
                o.stubLength = std::numeric_limits<double>::infinity();
            if (i == 1)
                o.localAxis.setZero();
            if (i == 2)
                o.cableHeadPinDiameterRatio = 10;
            if (i == 3) {
                o.jointType = "flange";
                o.boltCircleDiameter = 1;
            }
            require(!build(m, o).success, "invalid dimensions accepted");
            require(m.findGeneralizedNode(1)->kind == "Single node", "invalid mutation");
        }
    });
    test("square and box torsion", [] {
        require(std::abs(solidRectangleTorsion(.1, .1) / 1.40577e-5 - 1) < 1e-4, "square torsion");
        require(rectangularSectionTorsion(.1, .1, .096, .096) > 0, "box torsion");
        GuiModel m;
        auto e = line(1, {1, 2}, "Strut");
        e.area = .01;
        e.stiffness = e.area * e.elasticModulus;
        e.sectionLibraryKind = "rectangular";
        e.sectionParameters = {{"shape", "rectangular"}, {"outerWidth", .1}, {"outerHeight", .1}};
        seed(m, {node(1, {0, 0, 0}), node(2, {2, 0, 0})}, {e});
        success(build(m));
        require(std::abs(m.beamElements()[0].torsionConstant - solidRectangleTorsion(.1, .1)) < 1e-15,
                "conversion torsion");
    });
    test("batch order independent", [] {
        auto a = cross(), b = a;
        RealJointOptions o;
        o.jointType = "spherical_hub";
        success(build(a, o, {1, 2}));
        success(build(b, o, {2, 1}));
        require(a.generalizedNodes().size() == b.generalizedNodes().size(), "order changes nodes");
        for (size_t i = 0; i < a.elements().size(); ++i)
            require(a.elements()[i].subnodeIds == b.elements()[i].subnodeIds, "order changes topology");
    });
    test("project model persistence and rebuild", [] {
        auto original = cross(true);
        RealJointOptions o;
        o.jointType = "angled_cable_clamp";
        o.cableConnection = "sliding";
        success(build(original, o));
        GuiModel loaded;
        QString error;
        const auto json = gt::io::ProjectFileService::modelObject(original);
        require(gt::io::ProjectFileService::loadModelObject(
                    QJsonDocument::fromJson(QJsonDocument(json).toJson()).object(), loaded, &error),
                "project load failed");
        require(loaded.findGeneralizedNode(1)->realJoint == original.findGeneralizedNode(1)->realJoint,
                "template metadata changed");
        require(loaded.elements()[0].subnodeIds == original.elements()[0].subnodeIds, "connection IDs changed");
        success(
            build(loaded, realJointOptionsFromJson(loaded.findGeneralizedNode(1)->realJoint["options"].toObject())));
    });
    test("copy hinges remaps metadata and delete removes connectors", [] {
        GuiModel m;
        seed(m, {node(1, {0, 0, 0}), node(2, {2, 0, 0})}, {});
        int beam = m.addBeamElement("beam", 1, 2, 2e11, 1e-4, 1e-8, 1e-8, 1e-8, 0, .3);
        RealJointOptions o;
        o.jointType = "fork_pin";
        o.beamConnection = "revolute";
        success(build(m, o));
        const int originalConstraint = m.constraints()[0].id;
        CopySelectionSpec selection;
        selection.generalizedNodeIds = {1};
        selection.beamElementIds = {beam};
        CopySelectionResult copied;
        QString error;
        require(m.duplicateSelectionTranslated(selection, {0, 3, 0}, {}, &copied, &error) > 0, "copy failed");
        int root = 0;
        for (int id : copied.generalizedNodeIds)
            if (isEditableRealJoint(*m.findGeneralizedNode(id)))
                root = id;
        require(root > 0 && root != 1, "copied root missing");
        require(m.findGeneralizedNode(root)->realJoint["constraintIds"].toArray()[0].toInt() != originalConstraint,
                "copied constraint not remapped");
        require(m.constraints().size() == 2, "copy hinge missing");
        for (const auto &c : m.constraints())
            require(
                ConstraintValidationService::validate(m, c.type, c.subnodeIds, c.fixedTranslations, c.fixedRotations)
                    .success,
                "invalid solver hinge");
        for (const auto &n : m.generalizedNodes())
            if (n.realJoint["parentNodeId"].toInt() > 0)
                closed(n);
        success(build(m, o, {root}));
        require(m.constraints().size() == 2 && m.findGeneralizedNode(1), "copy edit damaged source");
        require(m.removeGeneralizedNode(root), "delete failed");
        require(m.constraints().size() == 1 && m.findGeneralizedNode(1), "delete damaged source");
        for (const auto &n : m.generalizedNodes())
            require(n.realJoint["parentNodeId"].toInt() != root, "orphan connector");
    });
    test("single node copy and rotated template axis", [] {
        GuiModel m;
        seed(m, {node(1, {0, 0, 0}), node(2, {2, 0, 0})}, {line(1, {1, 2})});
        RealJointOptions o;
        o.jointType = "gusset_plate";
        success(build(m, o));
        const int copy = m.duplicateGeneralizedNodeTranslated(1, {0, 2, 0});
        require(copy > 1, "single copy failed");
        require(m.findGeneralizedNode(copy)->realJoint["ports"].toArray().isEmpty(),
                "uncopied element metadata retained");
        require(m.rotateGeneralizedNode(copy, {0, 0, 0}, {1, 0, 0}, std::numbers::pi / 2), "rotation failed");
        const auto axis =
            realJointOptionsFromJson(m.findGeneralizedNode(copy)->realJoint["options"].toObject()).localAxis;
        require(std::abs(axis.y() + 1) < 1e-6 && std::abs(axis.z()) < 1e-6, "saved axis did not rotate");
    });
    test("split loads and element group associations", [] {
        auto m = cross(true);
        LineLoad load;
        load.id = 1;
        load.targetElementId = 1;
        load.referenceLength = 4;
        load.preciseLoad = {0, 0, -10};
        TemperatureLoad temperature;
        temperature.id = 1;
        temperature.targets = {{TemperatureLoadTargetKind::LineElement, 1}};
        temperature.deltaTemperature = 20;
        m.replaceData(m.generalizedNodes(), m.elements(), m.loadGroups(), m.loads(), {load}, {}, {}, {}, {},
                      {{1, "cable", "element", {1}, {}}}, {}, {temperature});
        RealJointOptions o;
        o.jointType = "orthogonal_cable_clamp";
        success(build(m, o));
        require(m.lineLoads().size() == 2, "line load split missing");
        double length = 0;
        for (const auto &l : m.lineLoads()) {
            require(m.findElement(l.targetElementId) != nullptr, "load target missing");
            length += l.referenceLength;
        }
        require(std::abs(length - 4) < 1e-12, "line load total reference length changed");
        require(m.temperatureLoads()[0].targets.size() == 2, "temperature target missing");
        require(m.elementGroups()[0].memberIds.size() == 2, "split group member missing");
        for (const auto &value : m.findGeneralizedNode(1)->realJoint["ports"].toArray()) {
            const auto port = value.toObject();
            const auto *e = m.findElement(port["elementId"].toInt());
            require(e && std::find(e->subnodeIds.begin(), e->subnodeIds.end(), port["subnodeId"].toInt()) !=
                             e->subnodeIds.end(),
                    "split port metadata points to wrong element");
        }
    });
    test("final and preview geometry share ports and assembly parts", [] {
        for (const auto &type : realJointTypes()) {
            GuiModel source;
            if (type.contains("cable_clamp"))
                source = cross(true, type == "angled_cable_clamp" ? std::numbers::pi / 3 : std::numbers::pi / 2);
            else if (type == "cable_saddle")
                seed(source, {node(1, {0, 0, 0}), node(2, {2, 0, 0}), node(3, {0, 2, 0})},
                     {line(1, {2, 1, 3}, "Cable", 3.96)});
            else if (type == "bolt_ball")
                seed(source, {node(1, {0, 0, 0}), node(2, {2, 0, 0}), node(3, {0, 2, 0})},
                     {line(1, {1, 2}, "Strut"), line(2, {1, 3}, "Strut")});
            else
                seed(source, {node(1, {0, 0, 0}), node(2, {2, 0, 0})}, {line(1, {1, 2})});
            auto preview = source, final = source;
            RealJointOptions o;
            o.jointType = type;
            if (type == "cable_saddle")
                o.cableConnection = "sliding";
            success(build(preview, o));
            success(createBasicRealJoints(&final, {1}, {}, o));
            const auto &a = *preview.findGeneralizedNode(1);
            const auto &b = *final.findGeneralizedNode(1);
            closed(b);
            require(a.subnodes.size() == b.subnodes.size(), "preview lacks assembly ports");
            for (size_t i = 0; i < a.subnodes.size(); ++i)
                require((a.subnodes[i].preciseLocalCoord - b.subnodes[i].preciseLocalCoord).norm() < 1e-12,
                        "preview port moved");
            for (const auto &f : b.meshFaces)
                require(QVector3D::crossProduct(b.meshVertices[f[1]] - b.meshVertices[f[0]],
                                                b.meshVertices[f[2]] - b.meshVertices[f[0]])
                                .lengthSquared() > 1e-20,
                        "degenerate face");
        }
    });
    test("fixed anchor retains six constrained degrees in solver", [] {
        GuiModel m;
        seed(m, {node(1, {0, 0, 0}), node(2, {2, 0, 0})}, {line(1, {1, 2})});
        RealJointOptions o;
        o.jointType = "anchor_base";
        o.supportMode = "fixed";
        success(build(m, o));
        auto tables = gt::analysis::FormFindingModelBuilder::build(m);
        require(tables.constraintTable.rows() == 6, "fixed anchor rotations omitted by solver");
    });
    const QJsonObject pipe{{"shape", "circular"}, {"outerDiameter", .14}, {"innerDiameter", .124}};
    const QJsonObject box{{"shape", "box"},           {"outerWidth", .2},       {"outerHeight", .3},
                          {"webThickness", .01},      {"flangeThickness", .01}};
    const QJsonObject chordSection{{"shape", "h"},          {"height", .2},           {"flangeWidth", .2},
                                   {"webThickness", .008},  {"flangeThickness", .012}};
    test("every template is one assembly with nothing floating", [&] {
        for (const auto &type : realJointTypes()) {
            GuiModel m;
            RealJointOptions o;
            o.jointType = type;
            if (type.contains("cable_clamp"))
                m = cross(false, type == "angled_cable_clamp" ? std::numbers::pi / 3 : std::numbers::pi / 2);
            else if (type == "cable_saddle") {
                seed(m, {node(1, {0, 0, 0}), node(2, {2, 0, -1}), node(3, {-2, 0, -1})},
                     {line(1, {2, 1, 3}, "Cable", 4.4)});
                o.cableConnection = "sliding";
            } else if (type == "flange")
                m = member(1, {-1, 0, 0}, pipe, member(1, {1, 0, 0}, pipe));
            else {
                m = member(1, {0, 0, 1}, pipe);
                if (type == "gusset_plate")
                    o.localAxis = {0, 1, 0};
            }
            if (type == "flange" || type == "anchor_base") {
                o.bodyDiameter = .36;
                o.boltCircleDiameter = .28;
                o.boltCount = 8;
                o.boltDiameter = .02;
                o.plateThickness = .02;
            }
            success(build(m, o));
            for (const auto &n : m.generalizedNodes())
                if (isEditableRealJoint(n)) {
                    closed(n);
                    assembled(n);
                }
        }
    });
    test("nuts and bolt heads sit on the plates", [&] {
        RealJointOptions o;
        o.bodyDiameter = .36;
        o.boltCircleDiameter = .28;
        o.boltCount = 8;
        o.boltDiameter = .02;
        o.plateThickness = .02;
        const float washer = float(o.boltDiameter * .14), tolerance = 1e-4f;
        o.jointType = "anchor_base";
        auto anchor = member(1, {0, 0, 1}, pipe);
        success(build(anchor, o));
        const auto nuts = fasteners(*anchor.findGeneralizedNode(1), o.boltDiameter);
        require(int(nuts.size()) == o.boltCount, "anchor nut count");
        for (const auto &nut : nuts)
            require(std::abs(nut.low.z() - washer) < tolerance, "anchor nut not seated on its washer");
        o.jointType = "flange";
        auto flange = member(1, {-1, 0, 0}, pipe, member(1, {1, 0, 0}, pipe));
        success(build(flange, o));
        const auto bolts = fasteners(*flange.findGeneralizedNode(1), o.boltDiameter);
        require(int(bolts.size()) == 2 * o.boltCount, "flange head and nut count");
        const float seat = float(o.plateThickness + o.flangeGap / 2) + washer;
        for (const auto &bolt : bolts)
            require(std::abs(std::min(std::abs(bolt.low.x()), std::abs(bolt.high.x())) - seat) < tolerance,
                    "flange fastener not seated on its washer");
    });
    test("clamp is three plates with bolts through both covers", [] {
        for (const double angle : {std::numbers::pi / 2, std::numbers::pi / 3, std::numbers::pi / 6}) {
            auto m = cross(false, angle);
            RealJointOptions o;
            o.jointType = "angled_cable_clamp";
            success(build(m, o));
            const auto &joint = *m.findGeneralizedNode(1);
            const auto ports = joint.realJoint["ports"].toArray();
            const double half = ports[0].toObject()["dimensions"].toObject()["clampLength"].toDouble() / 2;
            for (const auto &s : joint.subnodes)
                if (s.name != "C")
                    require(std::abs(Vector3(s.preciseLocalCoord.x(), s.preciseLocalCoord.y(), 0).norm() - half) < 1e-9,
                            "cable does not leave through the plate edge");
            float top = -1e9f, bottom = 1e9f;
            for (const auto &part : parts(joint)) {
                top = std::max(top, part.high.z());
                bottom = std::min(bottom, part.low.z());
            }
            require(top > 0 && bottom < 0 && parts(joint).size() >= 3 + 2 + 4 * 5, "clamp parts missing");
        }
    });
    test("gusset plate stays within the chord on its free side", [&] {
        auto m = member(0, {1, 0, 0}, chordSection);
        m = member(0, {-1, 0, 0}, chordSection, m);
        m = member(1, {.7, 0, .7}, pipe, m);
        m = member(1, {-.7, 0, .7}, pipe, m);
        RealJointOptions o;
        o.jointType = "gusset_plate";
        o.bodyDiameter = .5;
        o.localAxis = {0, 1, 0};
        success(build(m, o));
        const auto &joint = *m.findGeneralizedNode(1);
        closed(joint);
        assembled(joint);
        for (const auto &v : joint.meshVertices)
            require(v.z() > -.1001f, "gusset plate drops below the chord");
        // Branch members stop short of the chord instead of meeting at the node.
        for (const auto &b : m.beamElements())
            if (std::abs(b.referenceEnd.z()) > 1 || std::abs(b.referenceStart.z()) > 1) {
                const Vector3 near = std::abs(b.referenceEnd.z()) > 1 ? b.referenceStart : b.referenceEnd;
                require(near.z() > .1, "branch runs into the chord");
            }
    });
    test("star members stop at knife plates around a visible hub", [&] {
        auto m = member(1, {1, 0, .2}, pipe);
        m = member(1, {-.5, .86, .2}, pipe, m);
        m = member(1, {-.5, -.86, .2}, pipe, m);
        RealJointOptions o;
        o.jointType = "star_plate";
        o.bodyDiameter = .3;
        success(build(m, o));
        const auto &joint = *m.findGeneralizedNode(1);
        closed(joint);
        assembled(joint);
        for (const auto &s : joint.subnodes)
            if (s.name != "C")
                require(s.preciseLocalCoord.norm() > o.bodyDiameter / 2, "member attaches inside the hub");
    });
    test("cable lug stands up from the anchor plate", [] {
        GuiModel m;
        seed(m, {node(1, {0, 0, 0}), node(2, {2, 0, 2})}, {line(1, {1, 2})});
        RealJointOptions o;
        o.jointType = "anchor_base";
        o.bodyDiameter = .4;
        o.boltCircleDiameter = .3;
        o.earPlateWidthDiameterRatio = 8;
        success(build(m, o));
        const auto &joint = *m.findGeneralizedNode(1);
        closed(joint);
        assembled(joint);
        const auto ports = joint.realJoint["ports"].toArray();
        const double width = ports[0].toObject()["dimensions"].toObject()["plateWidth"].toDouble();
        for (const auto &v : joint.meshVertices)
            if (v.z() > .05)
                require(std::abs(v.y()) < width * .4, "lug lies flat instead of standing in the cable plane");
    });
    test("hinged beam end stays inside its section and clears the release", [&] {
        for (const auto &mode : QStringList{"spherical", "revolute"}) {
            auto m = member(0, {1, 0, 0}, box);
            RealJointOptions o;
            o.jointType = "spherical_hub";
            o.bodyDiameter = .4;
            o.beamConnection = mode;
            success(build(m, o));
            const auto &beam = m.beamElements()[0];
            const int link = m.ownerNodeIdForSubnode(beam.startSubnodeId);
            require(link != 1, "beam not on connector");
            const auto *connector = m.findGeneralizedNode(link);
            closed(*connector);
            for (const auto &v : connector->meshVertices)
                require(std::max(std::abs(v.y()), std::abs(v.z())) <= .1501f, "connector bulges out of the section");
            const auto &hinge = m.constraints()[0];
            const auto *free = m.findSubnode(hinge.subnodeIds[mode == "revolute" ? 2 : 1]);
            const auto *fixed = m.findSubnode(hinge.subnodeIds[0]);
            require(free && fixed && (free->preciseLocalCoord - fixed->preciseLocalCoord).norm() < 1e-12,
                    "hinge anchors apart");
            require(beam.referenceStart.x() > free->preciseLocalCoord.x() + .05, "beam starts on top of the hinge");
            require(ConstraintValidationService::validate(m, hinge.type, hinge.subnodeIds, hinge.fixedTranslations,
                                                           hinge.fixedRotations)
                        .success,
                    "invalid hinge");
            const auto previous = hinge.subnodeIds;
            success(build(m, o));
            require(m.constraints()[0].subnodeIds == previous, "hinge anchors changed on edit");
        }
    });
    test("fork on a member ends clear of the fork and carries the section", [&] {
        auto m = member(1, {0, 0, -1}, pipe);
        RealJointOptions o;
        o.jointType = "fork_pin";
        o.holeDiameter = .036;
        o.earPlateWidth = .09;
        o.earPlateThickness = .016;
        success(build(m, o));
        const auto &joint = *m.findGeneralizedNode(1);
        closed(joint);
        assembled(joint);
        const auto &beam = m.beamElements()[0];
        const double start = std::min(beam.referenceStart.z(), beam.referenceEnd.z()) > -1
                                 ? std::min(beam.referenceStart.z(), beam.referenceEnd.z())
                                 : std::max(beam.referenceStart.z(), beam.referenceEnd.z());
        require(start < -o.connectionLength - .1, "tube still swallows the fork");
    });
    test("member through the node keeps plates on the node", [&] {
        auto m = member(0, {1, 0, 0}, box);
        m = member(0, {-1, 0, 0}, box, m);
        m = member(2, {0, 1, 0}, {}, m);
        RealJointOptions o;
        success(build(m, o));
        const auto &joint = *m.findGeneralizedNode(1);
        closed(joint);
        double ends[2] = {0, 0};
        for (const auto &b : m.beamElements())
            ends[b.referenceEnd.x() > 0 || b.referenceStart.x() > 0] =
                std::abs(b.referenceEnd.x()) < 1 ? b.referenceEnd.x() : b.referenceStart.x();
        require(std::abs(ends[0] + ends[1]) < 1e-9, "stubs differ across the node");
        for (const auto &e : m.elements())
            for (int id : e.subnodeIds)
                if (m.ownerNodeIdForSubnode(id) == 1)
                    require(std::abs(m.findSubnode(id)->preciseLocalCoord.x()) < 1e-9, "cable offset along the member");
    });
    test("rectangular tube stub is closed", [&] {
        auto m = member(1, {0, 0, -1}, box);
        m = member(2, {1, 0, 0}, {}, m);
        success(build(m));
        closed(*m.findGeneralizedNode(1));
    });
    // Grid members as round tubes ending at node 1 (origin).
    auto tubes = [](const std::vector<std::pair<Vector3, std::array<double, 2>>> &members, QString role = "Strut") {
        GuiModel m;
        std::vector<GeneralizedNode> ns{node(1, {0, 0, 0})};
        std::vector<Element> es;
        for (const auto &[direction, size] : members) {
            const int id = int(ns.size()) + 1;
            ns.push_back(node(id, direction.normalized() * 2));
            auto e = line(id - 1, {1, id}, role);
            e.sectionParameters = {{"shape", "circular"}, {"outerDiameter", size[0]}, {"innerDiameter", size[1]}};
            e.area = std::numbers::pi / 4 * (size[0] * size[0] - size[1] * size[1]);
            es.push_back(e);
        }
        seed(m, ns, es);
        return m;
    };
    auto ballOf = [](const GuiModel &m) {
        return m.findGeneralizedNode(1)->realJoint.value("boltBall").toObject().value("ballDiameter").toDouble();
    };
    auto portSizes = [](const GuiModel &m) {
        std::vector<QJsonObject> sizes;
        for (const auto &port : m.findGeneralizedNode(1)->realJoint.value("ports").toArray())
            sizes.push_back(port.toObject().value("dimensions").toObject());
        return sizes;
    };
    test("bolt ball sized per JGJ 7 for two tubes at 45 degrees", [&] {
        // Phi48x3.5 Q235: A f = 105.2 kN -> M20 10.9 (table 5.3.4: 105.3 kN). Sleeve corners
        // >= 1.8 d = 36 mm -> S32. Ball by 5.3.3-1: hypot(20/sin45 + 20 cot45 + 2 x 1.1 x 20, 1.8 x 20)
        // = 99.1 mm (5.3.3-2 gives 94.1) -> D100.
        const double angle = std::numbers::pi / 4;
        auto m = tubes({{{1, 0, 0}, {.048, .041}}, {{std::cos(angle), std::sin(angle), 0}, {.048, .041}}});
        RealJointOptions o;
        o.jointType = "bolt_ball";
        success(build(m, o));
        const auto &joint = *m.findGeneralizedNode(1);
        closed(joint);
        assembled(joint);
        require(std::abs(ballOf(m) - .1) < 1e-9, "ball diameter");
        const double formula = m.findGeneralizedNode(1)->realJoint.value("boltBall").toObject()["formulaDiameter"].toDouble();
        require(std::abs(formula - std::hypot(.02 / std::sin(angle) + .02 + 2 * 1.1 * .02, 1.8 * .02)) < 1e-12,
                "formula 5.3.3-1");
        for (const auto &d : portSizes(m)) {
            require(d.value("boltSize").toInt() == 20 && d.value("boltGrade").toString() == "10.9", "bolt");
            require(std::abs(d.value("boltCapacity").toDouble() - 105300) < 1e-6, "bolt capacity");
            require(std::abs(d.value("sleeveAcrossFlats").toDouble() - .032) < 1e-9, "sleeve size");
            require(std::abs(d.value("sleeveLength").toDouble() - .032) < 1e-9, "sleeve length");
            require(d.value("endType").toString() == "sealing_plate", "tube under 76 mm takes a sealing plate");
            require(std::abs(d.value("endPlateThickness").toDouble() - .016) < 1e-9, "plate thickness");
            require(d.value("screwSize").toInt() == 5, "set screw");
        }
        // Members now start beyond ball + sleeve + plate.
        for (const auto &e : m.beamElements())
            require((e.referenceStart.norm() > .05 + .032 + .016), "member starts inside the joint");
    });
    test("bolt ball grid node: bolts follow member size, cones on large tubes", [&] {
        // Upper-chord node of a square pyramid grid: four chords and four webs.
        auto m = tubes({{{1, 0, 0}, {.114, .106}},
                        {{-1, 0, 0}, {.114, .106}},
                        {{0, 1, 0}, {.06, .053}},
                        {{0, -1, 0}, {.06, .053}},
                        {{1, 1, -1}, {.048, .041}},
                        {{-1, 1, -1}, {.048, .041}},
                        {{1, -1, -1}, {.048, .041}},
                        {{-1, -1, -1}, {.048, .041}}});
        RealJointOptions o;
        o.jointType = "bolt_ball";
        success(build(m, o));
        closed(*m.findGeneralizedNode(1));
        assembled(*m.findGeneralizedNode(1));
        const auto sizes = portSizes(m);
        require(sizes.size() == 8, "ports");
        for (const auto &d : sizes) {
            const double tube = d.value("tubeDiameter").toDouble();
            require(d.value("boltCapacity").toDouble() >= d.value("designForce").toDouble(), "bolt too small");
            require((d.value("endType").toString() == "cone") == (tube >= .076), "cone / sealing plate choice");
            if (tube > .1)
                require(d.value("boltSize").toInt() == 33 &&
                            std::abs(d.value("endPlateThickness").toDouble() - .02) < 1e-9,
                        "Phi114x4 (1382 mm2 x 215 = 297 kN) needs M33, cone base 20 mm");
            else if (tube > .05)
                require(d.value("boltSize").toInt() == 24, "Phi60x3.5 needs M24");
            else
                require(d.value("boltSize").toInt() == 20, "Phi48x3.5 needs M20");
        }
        const double ball = ballOf(m);
        require(ball >= .1 && std::abs(ball * 100 - std::round(ball * 100)) < 1e-9, "ball not on 10 mm series");
        // A fixed ball smaller than the code minimum is refused, a larger one is kept.
        o.boltBallAutoDiameter = false;
        o.bodyDiameter = ball - .01;
        auto refused = build(m, o);
        require(!refused.success && refused.message.contains(QStringLiteral("至少需要")), "small ball accepted");
        o.bodyDiameter = ball + .04;
        success(build(m, o));
        require(std::abs(ballOf(m) - (ball + .04)) < 1e-9, "fixed ball diameter ignored");
        closed(*m.findGeneralizedNode(1));
    });
    test("bolt ball from M36 takes a cone even on a tube under 76 mm", [&] {
        // Phi70x8: 1558 mm2 x 215 = 335 kN -> M36 (351.3 kN); table 5.3.7 has only a 30 mm cone base.
        auto m = tubes({{{1, 0, 0}, {.07, .054}}, {{0, 1, 0}, {.07, .054}}});
        RealJointOptions o;
        o.jointType = "bolt_ball";
        success(build(m, o));
        closed(*m.findGeneralizedNode(1));
        for (const auto &d : portSizes(m))
            require(d.value("boltSize").toInt() == 36 && d.value("endType").toString() == "cone" &&
                        std::abs(d.value("endPlateThickness").toDouble() - .03) < 1e-9,
                    "M36 end piece");
    });
    test("bolt ball refuses cables, non-round sections and forces beyond M64", [&] {
        auto cable = tubes({{{1, 0, 0}, {.048, .041}}}, "Cable");
        RealJointOptions o;
        o.jointType = "bolt_ball";
        require(!build(cable, o).success, "cable accepted");
        auto box = member(1, {1, 0, 0}, QJsonObject{{"shape", "rectangular"}, {"width", .1}, {"height", .1}});
        require(!build(box, o).success, "box section accepted");
        auto huge = tubes({{{1, 0, 0}, {.4, .3}}});
        auto r = build(huge, o);
        require(!r.success && r.message.contains("M64"), "force beyond M64 accepted");
    });
    test("options widget values visibility and units", [] {
        gt::ui::RealJointOptionsWidget widget;
        widget.resize(500, 850);
        widget.show();
        for (const auto &type : realJointTypes()) {
            RealJointOptions o;
            o.jointType = type;
            o.bodyDiameter = .32;
            o.beamConnection = "spherical";
            widget.setOptions(o);
            require(realJointOptionsToJson(widget.options()) == realJointOptionsToJson(o),
                    "widget changes stored values");
        }
        auto *types = widget.findChild<QComboBox *>("realJoint_jointType");
        require(types && types->count() == 11, "missing template choices");
        types->setCurrentIndex(types->findData("bolt_ball"));
        require(widget.findChild<QWidget *>("realJoint_boltBallForceRatio")->isVisible() &&
                    !widget.findChild<QWidget *>("realJoint_bodyDiameter")->isVisible() &&
                    !widget.findChild<QWidget *>("realJoint_beamConnection")->isVisible(),
                "bolt ball fields");
        widget.findChild<QCheckBox *>("realJoint_boltBallAutoDiameter")->setChecked(false);
        require(widget.findChild<QWidget *>("realJoint_bodyDiameter")->isVisible(), "fixed ball diameter hidden");
        types->setCurrentIndex(types->findData("fork_pin"));
        require(widget.findChild<QWidget *>("realJoint_connectionLength")->isVisible(), "fork extension hidden");
        types->setCurrentIndex(types->findData("cable_saddle"));
        require(widget.options().cableConnection == "sliding", "saddle fixed by default");
        types->setCurrentIndex(types->findData("spherical_hub"));
        auto *field = widget.findChild<gt::ui::UnitValueWidget *>("realJoint_bodyDiameter");
        field->setUnitId("m");
        require(std::abs(widget.options().bodyDiameter - .32) < 1e-12, "unit switch changes length");
        QApplication::processEvents();
        if (!qEnvironmentVariableIsEmpty("REAL_JOINT_WIDGET_SCREENSHOT"))
            widget.grab().save(qEnvironmentVariable("REAL_JOINT_WIDGET_SCREENSHOT"));
    });
    out << passed << " passed, " << failed << " failed" << Qt::endl;
    return failed ? 1 : 0;
}
