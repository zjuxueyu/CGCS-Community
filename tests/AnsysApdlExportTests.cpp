// CGCS → ANSYS APDL exporter tests (AnsysApdlExportService).
// The exported command stream is read back with the CGCS APDL importer, which runs the form-finding
// loop body once (SOLVE is skipped), so numbering, sections, supports, loads and the initial-state
// formulas evaluated by the APDL code are all checked. Membrane stresses and beam pre-strains computed
// by the APDL code are captured by rewriting INISTATE/BFE into helper nodes; the membrane stresses
// must reproduce the gradient of the CGCS membrane energy, and at a CGCS form-finding equilibrium the
// exported initial state must be self-equilibrated (the fixed point of the ANSYS UPCOORD loop).
// Optional argument: <ANSYS sample> [more samples...] are imported, exported and imported again.
#include "analysis/FormFindingService.h"
#include "analysis/MembraneConstitutive.h"
#include "analysis/MembraneMaterial.h"
#include "io/AnsysApdlExportService.h"
#include "io/AnsysApdlFileService.h"
#include "model/FormFindingResultApplier.h"

#include <QCoreApplication>
#include <QElapsedTimer>
#include <QFile>
#include <QFileInfo>
#include <QRegularExpression>
#include <QTemporaryDir>

#include <cmath>
#include <iostream>
#include <map>
#include <set>
#include <stdexcept>

namespace {

using Vec3 = gt::math::Vector3;
using gt::model::GuiModel;

int checks = 0;

void check(bool value, const std::string& text) {
    ++checks;
    if (!value) throw std::runtime_error(text);
}

bool near(double a, double b, double tolerance = 1.0e-9) {
    return std::abs(a - b) <= tolerance * std::max({1.0, std::abs(a), std::abs(b)});
}

constexpr int kStressNodeBase = 900000;
constexpr int kBeamNodeBase = 800000;
constexpr int kAnchorNode = 700000;

QString exportModel(const GuiModel& model, QString* log = nullptr) {
    QString text, message;
    const bool ok = gt::io::AnsysApdlExportService::exportText(model, &text, &message);
    if (!ok) std::cerr << message.toLocal8Bit().constData() << std::endl;
    check(ok, "export succeeds");
    if (log != nullptr) *log = message;
    return text;
}

GuiModel importText(const QTemporaryDir& temp, const QString& name, const QString& text, QString* log = nullptr) {
    const QString path = temp.filePath(name);
    QFile file(path);
    check(file.open(QIODevice::WriteOnly) && file.write(text.toUtf8()) == text.toUtf8().size(), "write exported file");
    file.close();
    GuiModel model;
    QString message;
    const bool ok = gt::io::AnsysApdlFileService::loadGuiModel(path, model, &message);
    if (!ok) std::cerr << message.toLocal8Bit().constData() << std::endl;
    check(ok, "exported file imports");
    if (log != nullptr) *log = message;
    return model;
}

// Membrane INISTATE and beam BFE become helper nodes whose coordinates are the computed values.
QString captureInitialState(QString text) {
    text.replace(QStringLiteral("INISTATE,DEFINE,CG_E,,,,CG_SX,CG_SY,0,CG_SXY"),
                 QStringLiteral("N,CG_E+%1,CG_SX,CG_SY,CG_SXY").arg(kStressNodeBase));
    text.replace(QStringLiteral("BFE,CG_E,TEMP,1,CG_T,CG_T,CG_T,CG_T"), QStringLiteral("N,CG_E+%1,CG_T,0,0").arg(kBeamNodeBase));
    text.replace(QStringLiteral("BFE,CG_E,TEMP,5,CG_T,CG_T"), QString());
    // Helper LINK elements to an anchor node keep the helper nodes in the imported model.
    QStringList helpers{QStringLiteral("TYPE,1"), QStringLiteral("MAT,1"), QStringLiteral("SECNUM,1"),
                        QStringLiteral("N,%1,1,2,3").arg(kAnchorNode)};
    if (text.contains(QStringLiteral("CG_NM="))) {
        helpers << QStringLiteral("*DO,CG_K,1,CG_NM") << QStringLiteral("CG_E=CGM(1,CG_K)")
                << QStringLiteral("EN,CG_E+%1,CG_E+%1,%2").arg(kStressNodeBase).arg(kAnchorNode) << QStringLiteral("*ENDDO");
    }
    if (text.contains(QStringLiteral("CG_NB="))) {
        helpers << QStringLiteral("*DO,CG_K,1,CG_NB") << QStringLiteral("CG_E=CGB(1,CG_K)")
                << QStringLiteral("EN,CG_E+%1,CG_E+%1,%2").arg(kBeamNodeBase).arg(kAnchorNode) << QStringLiteral("*ENDDO");
    }
    return text + helpers.join(QStringLiteral("\r\n")) + QStringLiteral("\r\n");
}

QString enableLoads(QString text) {
    static const QRegularExpression re(QStringLiteral("^(CG_LOAD\\d+)=0"), QRegularExpression::MultilineOption);
    return text.replace(re, QStringLiteral("\\1=1"));
}

// Eigen vectors are not zero-initialised by std::map::operator[].
Vec3& at(std::map<int, Vec3>& map, int id) {
    return map.try_emplace(id, Vec3::Zero()).first->second;
}

Vec3 coord(const GuiModel& model, int subnodeId) {
    const gt::model::Subnode* s = model.findSubnode(subnodeId);
    check(s != nullptr, "subnode " + std::to_string(subnodeId) + " exists");
    return s->preciseLocalCoord;
}

// ---------------------------------------------------------------------------------------------
// Test model: hypar membrane patch with edge cables, a mast beam with a back stay and a strut.

struct Fixture {
    GuiModel model;
    std::vector<int> grid;  // subnode ids, 3 x 3
    int mastTop = 0;
    int ground = 0;
};

gt::model::Element lineElement(int id, std::vector<int> nodes, int type, const QString& role, double E, double area, double restLength, double force) {
    gt::model::Element e;
    e.id = id;
    e.name = QStringLiteral("L%1").arg(id);
    e.family = QStringLiteral("line");
    e.analysisType = type;
    e.role = role;
    e.subnodeIds = std::move(nodes);
    e.elasticModulus = E;
    e.area = area;
    e.stiffness = E * area;
    e.restLength = restLength;
    e.forceValue = force;
    e.density = 7850.0;
    e.rhoOverE = e.density / E;
    return e;
}

Fixture makeFixture(bool withBeam, bool withLoads) {
    Fixture f;
    std::vector<gt::model::GeneralizedNode> nodes;
    std::map<int, Vec3> x;
    auto addNode = [&](int subnodeId, const Vec3& p) {
        gt::model::GeneralizedNode node;
        node.id = static_cast<int>(nodes.size()) + 1;
        node.name = QStringLiteral("N%1").arg(node.id);
        node.kind = QStringLiteral("Single node");
        gt::model::Subnode s;
        s.id = subnodeId;
        s.name = QStringLiteral("P1");
        s.preciseLocalCoord = p;
        s.localCoord = QVector3D(static_cast<float>(p(0)), static_cast<float>(p(1)), static_cast<float>(p(2)));
        node.subnodes.push_back(s);
        nodes.push_back(node);
        x[subnodeId] = p;
        return subnodeId;
    };
    for (int j = 0; j < 3; ++j) {
        for (int i = 0; i < 3; ++i) {
            const double dz = (i == 1 && j == 1) ? 0.07 : 0.0;  // off-equilibrium start for form finding
            f.grid.push_back(addNode(101 + 3 * j + i, Vec3(2.0 * i + 0.05 * j, 2.0 * j, 0.4 * (i - 1) * (j - 1) + dz)));
        }
    }
    auto g = [&](int i, int j) { return f.grid[static_cast<std::size_t>(3 * j + i)]; };
    if (withBeam) {
        f.mastTop = addNode(120, Vec3(-0.5, -0.5, 3.0));
        f.ground = addNode(121, Vec3(-2.0, -2.0, 0.0));
    }

    std::vector<gt::model::Element> elements;
    // membranes: 8 triangles; type 1 isotropic (2 kN/m), one orthotropic, one type 0
    const double t = 1.0e-3, E = 8.0e8, nu = 0.35;
    int membraneId = 1;
    for (int j = 0; j < 2; ++j) {
        for (int i = 0; i < 2; ++i) {
            for (const auto& tri : {std::array<int, 3>{g(i, j), g(i + 1, j), g(i + 1, j + 1)}, std::array<int, 3>{g(i, j), g(i + 1, j + 1), g(i, j + 1)}}) {
                gt::model::Element m;
                m.id = membraneId++;
                m.name = QStringLiteral("M%1").arg(m.id);
                m.family = QStringLiteral("membrane");
                m.analysisType = 1;
                m.subnodeIds = {tri[0], tri[1], tri[2]};
                m.elasticModulus = E;
                m.thickness = t;
                m.stiffness = E * t;
                m.poissonRatio = nu;
                m.density = 1200.0;
                m.rhoOverE = m.density / E;
                const Vec3 p1 = x[tri[0]], p2 = x[tri[1]], p3 = x[tri[2]];
                if (m.id == 3) {
                    m.membraneMaterialModel = QStringLiteral("orthotropic");
                    m.membraneE1 = 1.2e9;
                    m.membraneE2 = 6.0e8;
                    m.membraneG12 = 5.0e7;
                    m.membraneNu12 = 0.4;
                    m.membraneMaterialAngle = 0.3;
                    check(gt::analysis::computeOrthotropicReferenceMetricFromTargetStress(p1, p2, p3, 3000.0, 1500.0, 200.0, 1.2e9, 6.0e8, 5.0e7, 0.4, t, 0.3, &m.referenceMetric),
                          "orthotropic reference metric");
                } else if (m.id == 6) {
                    m.analysisType = 0;
                    m.forceValue = 1500.0;
                } else {
                    check(gt::analysis::computeOrthotropicReferenceMetricFromIsotropicTension(p1, p2, p3, 2000.0, E, E, E / (2.0 * (1.0 + nu)), nu, t, 0.0, &m.referenceMetric),
                          "isotropic reference metric");
                }
                elements.push_back(m);
            }
        }
    }
    // edge cables (type 1, 0.2 % shorter), one continuous 3-node cable, one type 0 cable
    const double Ec = 1.6e11, Ac = 2.0e-4;
    auto length = [&](int a, int b) { return (x[b] - x[a]).norm(); };
    int lineId = 20;
    for (const auto& [a, b] : std::vector<std::pair<int, int>>{{g(0, 0), g(1, 0)}, {g(1, 0), g(2, 0)}, {g(2, 0), g(2, 1)}, {g(2, 1), g(2, 2)}, {g(2, 2), g(1, 2)}}) {
        elements.push_back(lineElement(lineId++, {a, b}, 1, QStringLiteral("Cable"), Ec, Ac, length(a, b) * 0.998, 0.0));
    }
    elements.push_back(lineElement(lineId++, {g(1, 2), g(0, 2)}, 0, QStringLiteral("Cable"), Ec, Ac, 0.0, 9000.0));
    elements.push_back(lineElement(lineId++, {g(0, 2), g(0, 1), g(0, 0)}, 1, QStringLiteral("Cable"), Ec, Ac, (length(g(0, 2), g(0, 1)) + length(g(0, 1), g(0, 0))) * 0.997, 0.0));

    std::vector<gt::model::BeamElement> beams;
    if (withBeam) {
        // mast from corner g(0,0) to the top, back stay to ground, strut from top to g(2,0)
        gt::model::BeamElement beam;
        beam.id = 1;  // collides with membrane 1 -> renumbered in ANSYS
        beam.name = QStringLiteral("Mast");
        beam.startSubnodeId = g(0, 0);
        beam.endSubnodeId = f.mastTop;
        beam.referenceStart = x[g(0, 0)];
        beam.referenceEnd = x[g(0, 0)] + (x[f.mastTop] - x[g(0, 0)]) * 0.9995;
        beam.localYHint = Vec3(1.0, 0.3, 0.2);
        beam.elasticModulus = 2.06e11;
        beam.area = 3.0e-3;
        beam.inertiaY = 8.0e-6;
        beam.inertiaZ = 3.0e-6;
        beam.torsionConstant = 5.0e-6;
        beam.density = 7850.0;
        beam.poissonRatio = 0.3;
        beam.formulation = QStringLiteral("corotational_straight");
        beam.sectionParameters = {{"shearFactorY", 0.62}, {"shearFactorZ", 0.37}};
        beams.push_back(beam);
        elements.push_back(lineElement(40, {f.mastTop, f.ground}, 1, QStringLiteral("Cable"), Ec, Ac, length(f.mastTop, f.ground) * 0.999, 0.0));
        elements.push_back(lineElement(41, {f.mastTop, g(2, 0)}, 1, QStringLiteral("Strut"), 2.06e11, 1.0e-3, length(f.mastTop, g(2, 0)) * 1.0002, 0.0));
    }

    std::vector<gt::model::Constraint> constraints;
    auto support = [&](int subnode, bool rotations, const Vec3& shift = Vec3::Zero()) {
        gt::model::Constraint c;
        c.id = static_cast<int>(constraints.size()) + 1;
        c.name = QStringLiteral("S%1").arg(c.id);
        c.type = QStringLiteral("Support");
        c.subnodeIds = {subnode};
        c.fixedTranslations = {true, true, true};
        c.precisePrescribedTranslation = x[subnode] + shift;
        c.fixedRotations = {rotations, rotations, rotations};
        constraints.push_back(c);
    };
    support(g(0, 0), withBeam);
    support(g(2, 0), false);
    support(g(2, 2), false, Vec3(0.0, 0.0, 0.01));
    support(g(0, 2), false);
    if (withBeam) support(f.ground, false);

    std::vector<gt::model::LoadGroup> groups;
    std::vector<gt::model::PointLoad> pointLoads;
    std::vector<gt::model::LineLoad> lineLoads;
    std::vector<gt::model::SurfaceLoad> surfaceLoads;
    if (withLoads) {
        groups.push_back({1, QStringLiteral("活荷载"), false});
        groups.push_back({2, QStringLiteral("风荷载"), false});
        gt::model::PointLoad p;
        p.id = 1;
        p.groupId = 1;
        p.targetSubnodeId = g(1, 1);
        p.preciseForce = Vec3(0.0, 0.0, -1500.0);
        pointLoads.push_back(p);
        gt::model::LineLoad q;
        q.id = 1;
        q.groupId = 2;
        q.targetKind = gt::model::LineLoadTargetKind::LineElement;
        q.targetElementId = 26;  // continuous cable
        q.preciseLoad = Vec3(0.0, 120.0, -60.0);
        lineLoads.push_back(q);
        if (withBeam) {
            gt::model::LineLoad b;
            b.id = 2;
            b.groupId = 2;
            b.targetKind = gt::model::LineLoadTargetKind::BeamElement;
            b.targetElementId = 1;
            b.preciseLoad = Vec3(300.0, 0.0, 0.0);
            lineLoads.push_back(b);
        }
        gt::model::SurfaceLoad s;
        s.id = 1;
        s.groupId = 2;
        s.targetSubnodeIds = {g(0, 1), g(1, 1), g(2, 1)};
        s.preciseLoad = Vec3(0.0, 0.0, 400.0);
        s.referenceArea = 6.0;
        surfaceLoads.push_back(s);
    }
    f.model.replaceData(std::move(nodes), std::move(elements), std::move(groups), std::move(pointLoads), std::move(lineLoads),
                        std::move(surfaceLoads), std::move(constraints), {}, {}, {}, std::move(beams));
    return f;
}

// ---------------------------------------------------------------------------------------------

Vec3 cstForce(const Vec3& p1, const Vec3& p2, const Vec3& p3, int vertex, double thickness, const Vec3& stress) {
    const Vec3 d1 = p2 - p1, d2 = p3 - p1;
    const Vec3 cross = d1.cross(d2);
    const double area = 0.5 * cross.norm();
    const Vec3 n = cross.normalized();
    const Vec3 ex = d1.normalized();
    const Vec3 ey = n.cross(ex);
    const std::array<Vec3, 3> p{p1, p2, p3};
    const Vec3 opposite = p[static_cast<std::size_t>((vertex + 2) % 3)] - p[static_cast<std::size_t>((vertex + 1) % 3)];
    const Vec3 gradN = n.cross(opposite) / (2.0 * area);
    const double gx = gradN.dot(ex), gy = gradN.dot(ey);
    // sigma . gradN with sigma = sx ex ex + sy ey ey + sxy (ex ey + ey ex)
    return thickness * area * (ex * (stress(0) * gx + stress(2) * gy) + ey * (stress(2) * gx + stress(1) * gy));
}

double membraneEnergy(const gt::model::Element& m, const std::array<Vec3, 3>& p) {
    const Vec3 d1 = p[1] - p[0], d2 = p[2] - p[0];
    if (m.analysisType == 0) return m.forceValue * 0.5 * d1.cross(d2).norm();
    const auto params = gt::analysis::membraneParametersFromElement(m);
    const std::array<double, 3> g{d1.dot(d1), d1.dot(d2), d2.dot(d2)};
    if (params.orthotropic) {
        return gt::analysis::membraneMaterialEnergy<double>(g, m.referenceMetric, params.E1 * params.thickness, params.E2 * params.thickness,
                                                            params.G12 * params.thickness, params.nu12, params.angle);
    }
    return gt::analysis::membraneMaterialEnergy<double>(g, m.referenceMetric, m.stiffness, m.stiffness, m.stiffness / (2.0 * (1.0 + m.poissonRatio)),
                                                        m.poissonRatio, 0.0);
}

Vec3 energyGradient(const gt::model::Element& m, std::array<Vec3, 3> p, int vertex) {
    Vec3 gradient;
    const double h = 1.0e-6 * (p[1] - p[0]).norm();
    for (int d = 0; d < 3; ++d) {
        std::array<Vec3, 3> plus = p, minus = p;
        plus[static_cast<std::size_t>(vertex)](d) += h;
        minus[static_cast<std::size_t>(vertex)](d) -= h;
        gradient(d) = (membraneEnergy(m, plus) - membraneEnergy(m, minus)) / (2.0 * h);
    }
    return gradient;
}

// Nodal forces exerted by the exported initial state on the nodes (lines from the imported rest
// lengths/forces, membranes from the captured APDL stresses).
std::map<int, Vec3> initialStateForces(const GuiModel& source, const GuiModel& imported, double* scale) {
    std::map<int, Vec3> forces;
    *scale = 0.0;
    for (const auto& element : imported.elements()) {
        if (!gt::model::isLineElement(element) || element.subnodeIds.size() != 2) continue;
        if (element.subnodeIds[0] >= kAnchorNode) continue;
        const Vec3 a = coord(imported, element.subnodeIds[0]), b = coord(imported, element.subnodeIds[1]);
        const double L = (b - a).norm();
        const double N = element.stiffness * (L / element.restLength - 1.0);
        at(forces, element.subnodeIds[0]) += N * (b - a) / L;
        at(forces, element.subnodeIds[1]) -= N * (b - a) / L;
        *scale = std::max(*scale, std::abs(N));
    }
    for (const auto& m : source.elements()) {
        if (!gt::model::isMembraneElement(m)) continue;
        const Vec3 stress = coord(imported, kStressNodeBase + m.id);
        const std::array<Vec3, 3> p{coord(source, m.subnodeIds[0]), coord(source, m.subnodeIds[1]), coord(source, m.subnodeIds[2])};
        for (int v = 0; v < 3; ++v) {
            at(forces, m.subnodeIds[static_cast<std::size_t>(v)]) -= cstForce(p[0], p[1], p[2], v, m.thickness, stress);
        }
    }
    return forces;
}

// ---------------------------------------------------------------------------------------------

void beamGravity() {
    GuiModel model;
    const auto node = [&](double x) {
        const int owner = model.addSingleNodePrecise("node", Vec3(x, 0, 0));
        return model.findGeneralizedNode(owner)->subnodes.front().id;
    };
    const int first = node(0), last = node(4);
    check(model.addBeamElement("beam", first, last, 2.06e11, 0.1, 1e-5, 2e-5, 1e-5, 1000, 0.3, true,
                               Vec3(0, 1, 0)) > 0, "create gravity-only beam");
    const QString text = exportModel(model);
    int count = 0;
    for (const auto& line : text.split(QLatin1Char('\n'))) {
        if (!line.startsWith("F,")) continue;
        const auto fields = line.split(QLatin1Char(','));
        check(fields.size() == 4 && fields[3].trimmed().endsWith("*CG_LOAD1"), "self-weight group multiplier");
        const int nodeId = fields[1].toInt();
        const double load = fields[3].section('*', 0, 0).toDouble();
        check(nodeId == first || nodeId == last, "gravity load on beam end");
        check((fields[2] == "FZ" && near(load, -1962.0, 1e-12))
              || (fields[2] == "MY" && near(load, nodeId == first ? 1308.0 : -1308.0, 1e-12)),
              "distributed beam weight and opposite moments");
        ++count;
    }
    check(count == 4, "one force and one moment per end");
}

void roundTrip(const QTemporaryDir& temp) {
    Fixture f = makeFixture(true, true);
    const GuiModel& model = f.model;
    QString log;
    const QString text = exportModel(model, &log);
    check(text.contains(QStringLiteral("ET,1,LINK180")) && text.contains(QStringLiteral("ET,2,BEAM188")) && text.contains(QStringLiteral("ET,3,SHELL181")),
          "element types");
    check(text.contains(QStringLiteral("CG_MAXIT=30")), "fixed-force elements need the full form-finding loop");
    check(text.contains(QStringLiteral("SECCONTROL,,CG_CABLE_TENSKEY")) && text.contains(QStringLiteral("SECCONTROL,,0")), "cable and strut sections");
    check(text.contains(QStringLiteral("SECTYPE,")) && text.contains(QStringLiteral(",BEAM,ASEC")), "beam section");
    // node 101 also carries membranes, so the beam end there is a private node holding the support rotations
    static const QRegularExpression rotationSupport(QStringLiteral("^D,\\d+,ROTX,"), QRegularExpression::MultilineOption);
    check(text.contains(rotationSupport), "beam node rotations fixed");
    check(text.contains(QStringLiteral("PSCONTROL,ALL,OFF")), "serial element formation");
    check(text.contains(QStringLiteral("KEYOPT,2,3,3")), "cubic beams");
    {
        // Timoshenko beams with the real shear modulus and torsion constant
        static const QRegularExpression gxy(QStringLiteral("^MP,GXY,\\d+,(\\S+)"), QRegularExpression::MultilineOption);
        bool realShear = false;  // membranes write their own GXY
        for (QRegularExpressionMatchIterator it = gxy.globalMatch(text); it.hasNext();) {
            realShear = realShear || near(it.next().captured(1).toDouble(), 2.06e11 / 2.6);
        }
        check(realShear, "real beam shear modulus");
        check(text.contains(QStringLiteral("SECDATA,0.003,8e-06,0,3e-06,0,5e-06")), "real beam torsion constant");
    }
    check(text.contains(QStringLiteral("CP,NEXT,UX,101,")) && !text.contains(QStringLiteral("CE,NEXT,0,")), "beam end tied to the membrane node");
    check(text.contains(QStringLiteral("D,109,UZ,0.01")), "prescribed support displacement");
    check(text.contains(QStringLiteral("CG_LOAD1=0")) && text.contains(QStringLiteral("CG_LOAD2=0")), "load groups off by default");
    check(text.contains(QStringLiteral("UPCOORD,1,ON")) && text.contains(QStringLiteral("*IF,CG_UMAX,GE,CG_TOL,CYCLE")), "form-finding loop");
    for (const QString& lineText : text.split(QStringLiteral("\r\n"))) {
        check(lineText.size() <= 300, "APDL line length");
        static const QRegularExpression assignment(QStringLiteral("^CG[LMB]\\(\\d+,\\d+\\)=(.*)$"));
        const auto match = assignment.match(lineText);
        if (match.hasMatch()) check(match.captured(1).split(QLatin1Char(',')).size() <= 10, "at most ten values per assignment");
    }

    const QString saved = temp.filePath(QStringLiteral("saved.txt"));
    check(gt::io::AnsysApdlExportService::saveGuiModel(saved, model), "save as .txt");
    check(gt::io::AnsysApdlFileService::isApdlFile(saved), "exported .txt is recognised as APDL by content");

    QString importLog;
    const GuiModel imported = importText(temp, QStringLiteral("roundtrip.txt"), enableLoads(text), &importLog);
    check(!importLog.contains(QStringLiteral("执行出错")), "no interpreter errors: " + importLog.toStdString());
    // nodes keep their numbers and coordinates (orientation nodes are not imported)
    for (int id : f.grid) check((coord(imported, id) - coord(model, id)).norm() < 1.0e-12, "node coordinates");
    check((coord(imported, f.mastTop) - coord(model, f.mastTop)).norm() < 1.0e-12, "mast node");

    std::map<int, const gt::model::Element*> importedById;
    for (const auto& e : imported.elements()) importedById[e.id] = &e;
    // single-segment type 1 lines: same id, EA, rest length and role
    for (const auto& e : model.elements()) {
        if (!gt::model::isLineElement(e) || e.subnodeIds.size() != 2) continue;
        const auto it = importedById.find(e.id);
        check(it != importedById.end(), "line element keeps its id");
        const gt::model::Element& r = *it->second;
        check(r.subnodeIds == e.subnodeIds, "line connectivity");
        if (e.analysisType == 1) {
            check(near(r.stiffness, e.stiffness, 1.0e-12), "EA");
            check(near(r.restLength, e.restLength, 1.0e-12), "rest length from INISTATE");
            check((r.role == QStringLiteral("Cable")) == gt::model::isCableRole(e.role), "role");
        } else {
            check(near(r.forceValue, e.forceValue, 1.0e-9), "fixed force from INISTATE on the small modulus");
        }
    }
    // continuous cable: two segments with the same strain, rest lengths summing to L0
    {
        const gt::model::Element* cable = model.findElement(26);
        double restSum = 0.0;
        int segments = 0;
        for (const auto& e : imported.elements()) {
            if (!gt::model::isLineElement(e) || e.id <= 41) continue;
            if (e.subnodeIds[0] >= kBeamNodeBase || e.subnodeIds[0] >= kStressNodeBase) continue;
            restSum += e.restLength;
            ++segments;
        }
        check(segments == 2, "continuous cable exported as two segments");
        check(near(restSum, cable->restLength, 1.0e-12), "continuous cable rest length");
    }
    // membranes: isotropic prestress reproduces the reference metric
    for (const auto& e : model.elements()) {
        if (!gt::model::isMembraneElement(e)) continue;
        const auto it = importedById.find(e.id);
        check(it != importedById.end(), "membrane keeps its id");
        const gt::model::Element& r = *it->second;
        check(r.subnodeIds == e.subnodeIds, "membrane connectivity");
        check(near(r.thickness, e.thickness, 1.0e-12), "membrane thickness");
        if (e.analysisType == 1 && !gt::model::isOrthotropicMembraneElement(e)) {
            check(near(r.stiffness, e.stiffness, 1.0e-12), "membrane E*t");
            for (int k = 0; k < 3; ++k) check(near(r.referenceMetric[static_cast<std::size_t>(k)], e.referenceMetric[static_cast<std::size_t>(k)], 1.0e-10), "reference metric");
        }
    }
    // beam: renumbered past the elements, same section and orientation
    {
        check(imported.beamElements().size() == 1, "one beam");
        const auto& r = imported.beamElements().front();
        const auto& b = model.beamElements().front();
        check(r.id != b.id && importedById.count(r.id) == 0, "beam renumbered");
        check(r.startSubnodeId == b.startSubnodeId && r.endSubnodeId == b.endSubnodeId, "beam nodes");
        check(near(r.area, b.area) && near(r.inertiaY, b.inertiaY) && near(r.inertiaZ, b.inertiaZ) && near(r.torsionConstant, b.torsionConstant), "beam section");
        check(near(r.sectionParameters.value("shearFactorY").toDouble(), 0.62)
              && near(r.sectionParameters.value("shearFactorZ").toDouble(), 0.37), "directional shear factors");
        const Vec3 ex = (coord(model, b.endSubnodeId) - coord(model, b.startSubnodeId)).normalized();
        const Vec3 ey = (b.localYHint - ex * ex.dot(b.localYHint)).normalized();
        check((r.localYHint.normalized() - ey).norm() < 1.0e-9, "beam orientation through node K");
    }
    // supports: fixed DOFs and target positions
    {
        std::map<int, const gt::model::Constraint*> byNode;
        for (const auto& c : imported.constraints()) byNode[c.subnodeIds.front()] = &c;
        for (const auto& c : model.constraints()) {
            const auto it = byNode.find(c.subnodeIds.front());
            check(it != byNode.end(), "support exported");
            check(it->second->fixedTranslations == c.fixedTranslations, "support DOFs");
            check((it->second->precisePrescribedTranslation - c.precisePrescribedTranslation).norm() < 1.0e-12, "support target");
            check(it->second->fixedRotations == c.fixedRotations, "support rotations");
        }
    }
    // loads: all groups switched on add up per node
    {
        std::map<int, Vec3> expected, actual;
        for (const auto& load : model.loads()) at(expected, load.targetSubnodeId) += load.preciseForce;  // incl. self-weight
        const Vec3 a = coord(model, f.grid[6]), b = coord(model, f.grid[3]), c = coord(model, f.grid[0]);
        const double l1 = (b - a).norm(), l2 = (c - b).norm();
        const Vec3 q(0.0, 120.0, -60.0);
        at(expected, f.grid[6]) += q * 0.5 * l1;
        at(expected, f.grid[3]) += q * 0.5 * (l1 + l2);
        at(expected, f.grid[0]) += q * 0.5 * l2;
        const auto& beam = model.beamElements().front();
        const double lb = (beam.referenceEnd - beam.referenceStart).norm();
        at(expected, beam.startSubnodeId) += Vec3(300.0, 0.0, 0.0) * 0.5 * lb;
        at(expected, beam.endSubnodeId) += Vec3(300.0, 0.0, 0.0) * 0.5 * lb;
        for (int id : {f.grid[3], f.grid[4], f.grid[5]}) at(expected, id) += Vec3(0.0, 0.0, 400.0 * 6.0 / 3.0);
        for (const auto& load : imported.loads()) {
            if (load.groupId == imported.selfWeightGroupId()) continue;
            at(actual, load.targetSubnodeId) += load.preciseForce;
        }
        check(expected.size() == actual.size(), "loaded nodes");
        for (const auto& [id, force] : expected) check((at(actual, id) - force).norm() < 1.0e-9 * force.norm() + 1.0e-12, "nodal load sum");
        check(text.contains(QStringLiteral(",MX,")) || text.contains(QStringLiteral(",MY,")) || text.contains(QStringLiteral(",MZ,")), "beam line load end moments");
    }
    std::cout << "round trip: " << log.section(QLatin1Char('\n'), 0, 0).toLocal8Bit().constData() << std::endl;
}

void apdlStressMatchesCgcsEnergy(const QTemporaryDir& temp) {
    Fixture f = makeFixture(true, false);
    const GuiModel& model = f.model;
    const GuiModel imported = importText(temp, QStringLiteral("stress.mac"), captureInitialState(exportModel(model)));
    double maxForce = 0.0, maxError = 0.0;
    for (const auto& m : model.elements()) {
        if (!gt::model::isMembraneElement(m)) continue;
        const Vec3 stress = coord(imported, kStressNodeBase + m.id);
        const std::array<Vec3, 3> p{coord(model, m.subnodeIds[0]), coord(model, m.subnodeIds[1]), coord(model, m.subnodeIds[2])};
        for (int v = 0; v < 3; ++v) {
            const Vec3 expected = energyGradient(m, p, v);
            const Vec3 actual = cstForce(p[0], p[1], p[2], v, m.thickness, stress);
            maxForce = std::max(maxForce, expected.norm());
            maxError = std::max(maxError, (actual - expected).norm());
        }
        if (gt::model::isOrthotropicMembraneElement(m)) check(std::abs(stress(0) - stress(1)) > 1.0e5, "orthotropic prestress is anisotropic");
    }
    check(maxForce > 100.0, "membrane forces present");
    check(maxError < 1.0e-6 * maxForce, "APDL membrane stress reproduces the CGCS energy gradient");
    const auto& beam = model.beamElements().front();
    const double L = (coord(model, beam.endSubnodeId) - coord(model, beam.startSubnodeId)).norm();
    const double L0 = (beam.referenceEnd - beam.referenceStart).norm();
    int beamElement = 0;
    for (const auto& b : imported.beamElements()) beamElement = b.id;
    const double T = coord(imported, kBeamNodeBase + beamElement)(0);
    // thermal pre-strain = 1 - L/L0 plus the bowing strain of the bent axis (third CGB column)
    static const QRegularExpression cgb(QStringLiteral("^CGB\\(1,1\\)=(.*)$"), QRegularExpression::MultilineOption);
    const auto row = cgb.match(exportModel(model)).captured(1).split(QLatin1Char(','));
    check(row.size() == 3 && row[2].toDouble() > 0.0, "bowing strain column");
    check(near(T * 1.2e-5, 1.0 - L / L0 + row[2].toDouble(), 1.0e-12), "beam thermal pre-strain");
    std::cout << "membrane stress: max |f| " << maxForce << " N, max error " << maxError << " N" << std::endl;
}

void equilibriumIsFixedPoint(const QTemporaryDir& temp) {
    Fixture f = makeFixture(false, false);
    gt::analysis::FormFindingOptions options;
    options.solverAlgorithm = QStringLiteral("damped_newton");
    const gt::analysis::FormFindingResult result = gt::analysis::FormFindingService::run(f.model, options);
    check(!result.solvedSubnodeCoords.empty(), "CGCS form finding solves");
    GuiModel equilibrium = f.model;
    QString message;
    check(gt::model::FormFindingResultApplier::apply(equilibrium, result, &message), "apply form-finding result");
    double moved = 0.0;
    for (int id : f.grid) moved = std::max(moved, (coord(equilibrium, id) - coord(f.model, id)).norm());
    check(moved > 1.0e-3, "form finding moved the nodes");

    std::set<int> supported;
    for (const auto& c : equilibrium.constraints()) supported.insert(c.subnodeIds.front());
    auto residual = [&](const GuiModel& model, const char* name) {
        const GuiModel imported = importText(temp, QString::fromLatin1(name) + QStringLiteral(".mac"), captureInitialState(exportModel(model)));
        double scale = 0.0;
        const std::map<int, Vec3> forces = initialStateForces(model, imported, &scale);
        double worst = 0.0;
        for (const auto& [id, force] : forces) {
            if (supported.count(id) == 0 && id < kAnchorNode) worst = std::max(worst, force.norm());
        }
        return worst / scale;
    };
    const double before = residual(f.model, "start");
    const double after = residual(equilibrium, "equilibrium");
    std::cout << "initial-state residual / max force: start " << before << ", CGCS equilibrium " << after << std::endl;
    check(before > 1.0e-2, "start geometry is out of balance");
    check(after < 1.0e-6, "CGCS equilibrium is a fixed point of the exported form-finding loop");
}

void warningsAndLimits(const QTemporaryDir& temp) {
    (void)temp;
    GuiModel empty;
    QString text, log;
    check(!gt::io::AnsysApdlExportService::exportText(empty, &text, &log), "empty model is rejected");
    Fixture f = makeFixture(false, false);
    GuiModel model = f.model;
    const int body = model.addCuboidNode(QStringLiteral("Box"), QVector3D(1.0f, 1.0f, -2.0f), 0.5, 0.5, 0.5);
    const auto* node = model.findGeneralizedNode(body);
    check(node != nullptr && node->subnodes.size() >= 2, "rigid body");
    model.addElement(QStringLiteral("hang1"), f.grid[4], node->subnodes[0].id, 1, QStringLiteral("Cable"), 3.2e7, 2.0);
    model.addElement(QStringLiteral("hang2"), f.grid[3], node->subnodes[1].id, 1, QStringLiteral("Cable"), 3.2e7, 2.0);
    model.addSphericalConstraint(QStringLiteral("joint"), f.grid[1], f.grid[2]);
    exportModel(model, &log);
    check(log.contains(QStringLiteral("刚体")), "rigid body warning");
    check(log.contains(QStringLiteral("铰接约束未导出")), "joint warning");
    // Type 1 only, no beams: full loop for exactness
    Fixture plain = makeFixture(false, false);
    GuiModel type1 = plain.model;
    std::vector<gt::model::Element> elements = type1.elements();
    std::erase_if(elements, [](const gt::model::Element& e) { return e.analysisType == 0; });
    type1.replaceData(type1.generalizedNodes(), elements, type1.loadGroups(), type1.loads(), {}, {}, type1.constraints());
    check(exportModel(type1).contains(QStringLiteral("CG_MAXIT=30")), "cable-membrane model iterates");
    // beams without fixed-force elements: one elastic solve
    Fixture beamOnly = makeFixture(true, false);
    GuiModel beamType1 = beamOnly.model;
    elements = beamType1.elements();
    std::erase_if(elements, [](const gt::model::Element& e) { return e.analysisType == 0; });
    beamType1.replaceData(beamType1.generalizedNodes(), elements, beamType1.loadGroups(), beamType1.loads(), {}, {}, beamType1.constraints(),
                          {}, {}, {}, beamType1.beamElements());
    check(exportModel(beamType1).contains(QStringLiteral("CG_MAXIT=1 ")), "beam model without fixed-force elements solves once");
}

void sampleRoundTrip(const QTemporaryDir& temp, const QString& path) {
    GuiModel source;
    QString message;
    QElapsedTimer timer;
    timer.start();
    check(gt::io::AnsysApdlFileService::loadGuiModel(path, source, &message), "sample imports");
    const qint64 importMs = timer.restart();
    QString log;
    const QString text = exportModel(source, &log);
    const qint64 exportMs = timer.restart();
    QString reimportLog;
    const GuiModel again = importText(temp, QStringLiteral("sample-export.mac"), text, &reimportLog);
    const qint64 reimportMs = timer.elapsed();
    check(again.elements().size() == source.elements().size(), "sample element count");
    check(again.beamElements().size() == source.beamElements().size(), "sample beam count");
    std::map<int, const gt::model::Element*> byId;
    for (const auto& e : again.elements()) byId[e.id] = &e;
    int compared = 0;
    double worstRest = 0.0, worstMetric = 0.0;
    for (const auto& e : source.elements()) {
        const auto it = byId.find(e.id);
        check(it != byId.end(), "sample element id");
        check(it->second->subnodeIds == e.subnodeIds, "sample connectivity");
        if (gt::model::isLineElement(e)) {
            worstRest = std::max(worstRest, std::abs(it->second->restLength - e.restLength) / e.restLength);
        } else {
            for (int k = 0; k < 3; ++k) {
                worstMetric = std::max(worstMetric, std::abs(it->second->referenceMetric[static_cast<std::size_t>(k)] - e.referenceMetric[static_cast<std::size_t>(k)])
                                                        / std::max(e.referenceMetric[0], e.referenceMetric[2]));
            }
        }
        ++compared;
    }
    for (const auto& node : source.generalizedNodes()) {
        for (const auto& s : node.subnodes) check((coord(again, s.id) - s.preciseLocalCoord).norm() <= 1.0e-12 * std::max(1.0, s.preciseLocalCoord.norm()), "sample node");
    }
    check(worstRest < 1.0e-12, "sample rest lengths");
    check(worstMetric < 1.0e-9, "sample membrane reference metrics");
    std::cout << QFileInfo(path).fileName().toLocal8Bit().constData() << ": " << compared << " elements, " << text.size() / 1024 << " KiB; import "
              << importMs << " ms, export " << exportMs << " ms, re-import " << reimportMs << " ms" << std::endl;
}

} // namespace

int main(int argc, char** argv) {
    QCoreApplication app(argc, argv);
    QTemporaryDir temp;
    try {
        check(temp.isValid(), "temporary directory");
        beamGravity();
        roundTrip(temp);
        apdlStressMatchesCgcsEnergy(temp);
        equilibriumIsFixedPoint(temp);
        warningsAndLimits(temp);
        for (int i = 1; i < argc; ++i) sampleRoundTrip(temp, QString::fromLocal8Bit(argv[i]));
    } catch (const std::exception& error) {
        std::cerr << "FAILED: " << error.what() << " (after " << checks << " checks)" << std::endl;
        return 1;
    }
    std::cout << "ANSYS APDL export tests passed: " << checks << " checks" << std::endl;
    return 0;
}
