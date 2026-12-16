#include "io/AnsysApdlExportService.h"

#include "analysis/FormFindingResultFrame.h"
#include "analysis/BeamDistributedLoad.h"
#include "analysis/BeamBending.h"
#include "analysis/MembraneMaterial.h"

#include <QFileInfo>
#include <QHash>
#include <QSaveFile>
#include <QStringList>

#include <Eigen/Dense>

#include <algorithm>
#include <array>
#include <charconv>
#include <cmath>
#include <limits>
#include <map>
#include <numbers>
#include <optional>
#include <set>
#include <tuple>
#include <unordered_map>
#include <vector>

namespace {

using Vec3 = gt::math::Vector3;
using gt::model::BeamElement;
using gt::model::Element;
using gt::model::GuiModel;

// Beam rest lengths are written as a uniform thermal pre-strain T = (1 - L/L0) / alpha.
constexpr double kBeamAlpha = 1.2e-5;
// Beam end rotations relative to the chord beyond this are outside the small-rotation range in which the
// CGCS beam (corotational, linear local law) and BEAM188 (geometrically exact) agree; such beams get
// their axial prestress only.
constexpr double kMaxBendingRotation = 0.1;
// Values per APDL array assignment (ANSYS accepts at most ten).
constexpr int kValuesPerAssignment = 6;

QString num(double value) {
    if (!std::isfinite(value) || value == 0.0) {
        return QStringLiteral("0");
    }
    char buffer[64];
    const auto result = std::to_chars(buffer, buffer + sizeof(buffer), value);
    return QString::fromLatin1(buffer, static_cast<qsizetype>(result.ptr - buffer));
}

// Same fallback as the solver (FormFindingModelBuilder normalizedBeamAxisY).
Vec3 beamAxisY(const Vec3& axisX, const Vec3& localYHint) {
    Vec3 hint = localYHint;
    if (hint.squaredNorm() <= 1.0e-12 || std::abs(axisX.dot(hint.normalized())) > 0.98) {
        hint = std::abs(axisX.dot(Vec3(0.0, 0.0, 1.0))) > 0.98 ? Vec3(0.0, 1.0, 0.0) : Vec3(0.0, 0.0, 1.0);
    }
    Vec3 axisY = hint - axisX * axisX.dot(hint);
    if (axisY.squaredNorm() <= 1.0e-12) {
        axisY = Vec3(0.0, 1.0, 0.0) - axisX * axisX.dot(Vec3(0.0, 1.0, 0.0));
    }
    if (axisY.squaredNorm() <= 1.0e-12) {
        return Vec3(0.0, 1.0, 0.0);
    }
    return axisY.normalized();
}

double beamShearModulus(const BeamElement& beam) {
    return beam.elasticModulus / (2.0 * (1.0 + std::clamp(beam.poissonRatio, -0.49, 0.49)));
}

struct BeamColumnBending {
    double startMoment = 0.0;  // EI/L (s a + c b)
    double endMoment = 0.0;    // EI/L (c a + s b)
    double axialStrain = 0.0;  // chord strain taken up by the bent axis
};

// Bending of one BEAM188 element about one axis under NLGEOM, linearised about the straight state with axial
// force N (tension positive): Timoshenko beam-column with EI theta'' + Q - N w' = 0, constant transverse force
// Q = N theta + S gamma, w' = theta + gamma, shear stiffness S = GA, w(0) = w(L) = 0 and end rotations a, b of
// the cross sections relative to the chord. The axis takes up the chord strain mean(w'^2/2) + S/EA mean(gamma^2).
// Checked against BEAM188 (KEYOPT(3)=3, ASEC) for L/r 8..95: end moments within 1e-3 while |N| L^2/EI <= 2;
// at |N| L^2/EI ~ 18 one cubic element itself departs ~10 % from the beam-column solution.
BeamColumnBending beamColumnBending(double axialForce, double bendingStiffness, double shearStiffness, double axialStiffness,
                                    double length, double a, double b) {
    const double rho = axialForce * length * length / bendingStiffness;
    const double psi = shearStiffness > 0.0 ? bendingStiffness / (shearStiffness * length * length) : 0.0;
    const double beta = 1.0 - rho * psi;
    // In s = x/L: theta'' - k2 theta = -beta q with q = Q L^2/EI, theta = q p(s) + c1 f(s) + c2 g(s): f, g =
    // cosh/sinh (tension) or cos/sin (compression) of u s, p = 1/rho; 1, s and p = -beta s^2/2 for small k2.
    const double k2 = rho * beta;
    const double u = std::sqrt(std::abs(k2));
    const int kind = std::abs(k2) < 1.0e-3 ? 0 : (k2 < 0.0 ? -1 : 1);
    auto basis = [&](double t, Eigen::Vector3d* v, Eigen::Vector3d* dv) {
        if (kind == 0) {
            *v << -beta * t * t / 2.0, 1.0, t;
            *dv << -beta * t, 0.0, 1.0;
        } else if (kind < 0) {
            *v << 1.0 / rho, std::cos(u * t), std::sin(u * t);
            *dv << 0.0, -u * std::sin(u * t), u * std::cos(u * t);
        } else {
            *v << 1.0 / rho, std::cosh(u * t), std::sinh(u * t);
            *dv << 0.0, u * std::sinh(u * t), u * std::cosh(u * t);
        }
    };
    Eigen::Vector3d mean;  // integrals of p, f, g over s in [0, 1]
    if (kind == 0) {
        mean << -beta / 6.0, 1.0, 0.5;
    } else if (kind < 0) {
        mean << 1.0 / rho, std::sin(u) / u, (1.0 - std::cos(u)) / u;
    } else {
        mean << 1.0 / rho, std::sinh(u) / u, (std::cosh(u) - 1.0) / u;
    }
    Eigen::Vector3d v0, dv0, v1, dv1;
    basis(0.0, &v0, &dv0);
    basis(1.0, &v1, &dv1);
    Eigen::Matrix3d m;
    m.row(0) = v0.transpose();
    m.row(1) = v1.transpose();
    m.row(2) = beta * mean.transpose();  // mean of w' = beta theta + psi q is zero
    m(2, 0) += psi;
    const Eigen::Vector3d c = m.fullPivLu().solve(Eigen::Vector3d(a, b, 0.0));
    const double scale = bendingStiffness / length;
    if (!c.allFinite()) return {scale * (4.0 * a + 2.0 * b), scale * (2.0 * a + 4.0 * b), (2.0 * a * a - a * b + 2.0 * b * b) / 30.0};
    BeamColumnBending result;
    result.startMoment = -scale * c.dot(dv0);
    result.endMoment = scale * c.dot(dv1);
    constexpr int kIntervals = 64;  // Simpson
    const double shearWeight = axialStiffness > 0.0 ? shearStiffness / axialStiffness : 0.0;
    double sum = 0.0;
    for (int i = 0; i <= kIntervals; ++i) {
        Eigen::Vector3d v, dv;
        basis(static_cast<double>(i) / kIntervals, &v, &dv);
        const double theta = c.dot(v);
        const double slope = beta * theta + psi * c(0);
        const double gamma = slope - theta;
        const double weight = (i == 0 || i == kIntervals) ? 1.0 : (i % 2 == 1 ? 4.0 : 2.0);
        sum += weight * (0.5 * slope * slope + shearWeight * gamma * gamma);
    }
    result.axialStrain = sum / (3.0 * kIntervals);
    return result;
}

std::array<double, 3> metricOf(const Vec3& p1, const Vec3& p2, const Vec3& p3) {
    const Vec3 a = p2 - p1;
    const Vec3 b = p3 - p1;
    return {a.dot(a), a.dot(b), b.dot(b)};
}

bool validMetric(const std::array<double, 3>& m) {
    return std::isfinite(m[0]) && std::isfinite(m[1]) && std::isfinite(m[2]) && m[0] > 0.0
           && m[0] * m[2] - m[1] * m[1] > 1.0e-14 * m[0] * m[2];
}

struct Material {
    QString ex;  // APDL expression; small-modulus materials read CG_FF*E
    double prxy = 0.3;
    double dens = 0.0;
    bool orthotropic = false;
    double ey = 0.0;
    double gxy = 0.0;
    bool thermal = false;
};

QString materialKey(const Material& m) {
    return QStringLiteral("%1|%2|%3|%4|%5|%6|%7")
        .arg(m.ex, num(m.prxy), num(m.dens))
        .arg(m.orthotropic ? 1 : 0)
        .arg(num(m.ey), num(m.gxy))
        .arg(m.thermal ? 1 : 0);
}

struct Section {
    enum class Kind { Link, Beam, Shell } kind = Kind::Link;
    std::vector<double> data;
    bool cable = false;
    int material = 0;
    double theta = 0.0;
};

QString sectionKey(const Section& s) {
    QStringList parts{QString::number(static_cast<int>(s.kind)), QString::number(s.cable ? 1 : 0),
                      QString::number(s.material), num(s.theta)};
    for (double v : s.data) parts << num(v);
    return parts.join(QLatin1Char('|'));
}

struct LineChain {
    const Element* element = nullptr;
    std::vector<int> nodes;
    bool type0 = false;
    bool cable = false;
    double restLength = 1.0;
    double coefficient = 0.0;  // sigma = sigma0 + coefficient * (L / L0 - 1)
    double sigma0 = 0.0;
    int material = 0;
    int section = 0;
    int firstElement = 0;
};

struct MembraneRec {
    const Element* element = nullptr;
    bool type0 = false;
    int material = 0;
    int section = 0;
    std::array<double, 12> data{};  // elem, G11, G12, G22, cos, sin, D11, D22, D12, G12h, 1/t, sigma0
};

struct BeamRec {
    const BeamElement* beam = nullptr;
    int element = 0;
    int material = 0;
    int section = 0;
    int orientationNode = 0;
    Vec3 orientation = Vec3::Zero();
    double restLength = 0.0;
    // Axial strain of the bent axis ("bowing") that BEAM188 under NLGEOM adds for these end rotations;
    // the CGCS corotational beam measures axial strain along the chord only.
    double bowingStrain = 0.0;
    int startNode = 0;  // ANSYS end nodes: the subnode, or a private node tied to it
    int endNode = 0;
    // Rotation of each end relative to the chord in the CGCS state (global rotation vector);
    // it carries the beam's end moments and torsion.
    Vec3 startRotation = Vec3::Zero();
    Vec3 endRotation = Vec3::Zero();
};

// Beam ends meeting at one subnode. Private end nodes share the subnode's translations (one CP set per
// direction); their rotations are tied to the reference end by CE: rotation(p) - rotation(reference) =
// offset. The reference is the subnode itself, or a private node where membranes also use the subnode,
// so beam rotations never reach SHELL181 (whose drilling stiffness would turn them into membrane stress).
struct BeamJoint {
    int node = 0;
    int reference = 0;
    std::vector<int> privateNodes;
    std::vector<std::pair<int, Vec3>> rotationOffsets;
};

class Exporter {
public:
    explicit Exporter(const GuiModel& model) : model_(model) {}

    bool run(QString* text, QString* log);

private:
    const GuiModel& model_;
    std::map<int, Vec3> nodeCoords_;
    std::vector<Material> materials_;
    QHash<QString, int> materialIds_;
    std::vector<Section> sections_;
    QHash<QString, int> sectionIds_;
    std::vector<LineChain> lines_;
    std::vector<MembraneRec> membranes_;
    std::vector<BeamRec> beams_;
    QStringList warnings_;
    QStringList out_;

    const gt::model::Subnode* subnode(int id) const {
        const gt::model::Subnode* s = model_.findSubnode(id);
        return s != nullptr && s->active ? s : nullptr;
    }
    int material(const Material& m) {
        const QString key = materialKey(m);
        const auto it = materialIds_.constFind(key);
        if (it != materialIds_.constEnd()) return it.value();
        materials_.push_back(m);
        const int id = static_cast<int>(materials_.size());
        materialIds_.insert(key, id);
        return id;
    }
    int section(const Section& s) {
        const QString key = sectionKey(s);
        const auto it = sectionIds_.constFind(key);
        if (it != sectionIds_.constEnd()) return it.value();
        sections_.push_back(s);
        const int id = static_cast<int>(sections_.size());
        sectionIds_.insert(key, id);
        return id;
    }
    void line(const QString& text) { out_ << text; }

    void collectLines();
    void collectMembranes();
    void collectBeams();
    void writePrestress();
    void writeArray(const QString& name, int rows, const std::vector<std::vector<double>>& columns);
};

void Exporter::collectLines() {
    int skippedNoStiffness = 0, defaultRestLength = 0, invalid = 0;
    for (const Element& element : model_.elements()) {
        if (!gt::model::isLineElement(element)) continue;
        LineChain chain;
        chain.element = &element;
        for (int id : element.subnodeIds) {
            if (subnode(id) == nullptr) {
                chain.nodes.clear();
                break;
            }
            if (chain.nodes.empty() || chain.nodes.back() != id) chain.nodes.push_back(id);
        }
        if (chain.nodes.size() < 2) {
            ++invalid;
            continue;
        }
        double length = 0.0;
        for (std::size_t i = 0; i + 1 < chain.nodes.size(); ++i) {
            length += (subnode(chain.nodes[i + 1])->preciseLocalCoord - subnode(chain.nodes[i])->preciseLocalCoord).norm();
        }
        if (!(length > 0.0)) {
            ++invalid;
            continue;
        }
        chain.type0 = element.analysisType == 0;
        chain.cable = gt::model::isCableRole(element.role);
        const double E = element.elasticModulus > 0.0 ? element.elasticModulus : 2.06e11;
        double area = 0.0;
        Material m;
        m.prxy = std::clamp(element.poissonRatio, 0.0, 0.49);
        if (chain.type0) {
            // Fixed force: any area works (sigma0 * A = F); a small modulus keeps it nearly constant
            // within a pass and the loop re-applies it exactly.
            area = element.area > 0.0 ? element.area : (element.stiffness > 0.0 ? element.stiffness / E : 1.0e-4);
            chain.sigma0 = element.forceValue / area;
            chain.coefficient = 0.0;
            chain.restLength = 1.0;
            m.ex = QStringLiteral("CG_FF*") + num(E);
        } else {
            const double ea = element.stiffness > 0.0 ? element.stiffness : E * element.area;
            if (!(ea > 0.0)) {
                ++skippedNoStiffness;
                continue;
            }
            area = ea / E;
            chain.coefficient = E;
            chain.restLength = element.restLength > 0.0 ? element.restLength : length;
            if (!(element.restLength > 0.0)) ++defaultRestLength;
            m.ex = num(E);
        }
        const double massPerLength = element.density > 0.0 && element.area > 0.0
                                         ? element.density * element.area
                                         : (element.rhoOverE > 0.0 && element.stiffness > 0.0 ? element.rhoOverE * element.stiffness : 0.0);
        m.dens = massPerLength / area;
        chain.material = material(m);
        Section s;
        s.kind = Section::Kind::Link;
        s.data = {area};
        s.cable = chain.cable;
        chain.section = section(s);
        lines_.push_back(std::move(chain));
    }
    if (invalid > 0) warnings_ << QStringLiteral("%1 个索/杆单元节点缺失、停用或长度为零，未导出。").arg(invalid);
    if (skippedNoStiffness > 0) {
        warnings_ << QStringLiteral("%1 个弹性（Type 1）索/杆单元没有轴向刚度，CGCS 求解时不起作用，未导出。").arg(skippedNoStiffness);
    }
    if (defaultRestLength > 0) {
        warnings_ << QStringLiteral("%1 个弹性索/杆单元没有无应力长度，按当前长度（无预应力）导出。").arg(defaultRestLength);
    }
}

void Exporter::collectMembranes() {
    int invalid = 0, noStiffness = 0;
    for (const Element& element : model_.elements()) {
        if (!gt::model::isMembraneElement(element)) continue;
        if (element.subnodeIds.size() != 3 || subnode(element.subnodeIds[0]) == nullptr
            || subnode(element.subnodeIds[1]) == nullptr || subnode(element.subnodeIds[2]) == nullptr) {
            ++invalid;
            continue;
        }
        const Vec3 p1 = subnode(element.subnodeIds[0])->preciseLocalCoord;
        const Vec3 p2 = subnode(element.subnodeIds[1])->preciseLocalCoord;
        const Vec3 p3 = subnode(element.subnodeIds[2])->preciseLocalCoord;
        const std::array<double, 3> current = metricOf(p1, p2, p3);
        if (!validMetric(current)) {
            ++invalid;
            continue;
        }
        MembraneRec rec;
        rec.element = &element;
        rec.type0 = element.analysisType == 0;
        const gt::analysis::MembraneOrthotropicParameters params = gt::analysis::membraneParametersFromElement(element);
        const double nu = element.poissonRatio;
        double surfaceStiffness = element.stiffness > 0.0 ? element.stiffness : element.elasticModulus * element.thickness;
        double thickness = element.thickness > 0.0
                               ? element.thickness
                               : (element.elasticModulus > 0.0 && surfaceStiffness > 0.0 ? surfaceStiffness / element.elasticModulus : 1.0e-3);
        Material m;
        m.prxy = std::clamp(nu, 0.0, 0.49);
        // CGCS membrane mass per area is rhoOverE * stiffness (see GuiModel::syncSelfWeightLoads).
        m.dens = element.rhoOverE > 0.0 && element.stiffness > 0.0 ? element.rhoOverE * element.stiffness / thickness : 0.0;
        double theta = 0.0;
        std::array<double, 12>& d = rec.data;
        d[0] = 0.0;
        if (rec.type0) {
            const double E = surfaceStiffness > 0.0 ? surfaceStiffness / thickness : (element.elasticModulus > 0.0 ? element.elasticModulus : 1.0e9);
            m.ex = QStringLiteral("CG_FF*") + num(E);
            d[1] = current[0];
            d[2] = current[1];
            d[3] = current[2];
            d[4] = 1.0;
            d[11] = element.forceValue / thickness;
        } else {
            double E1h = surfaceStiffness, E2h = surfaceStiffness, G12h = surfaceStiffness / (2.0 * (1.0 + nu)), nu12 = nu, angle = 0.0;
            if (params.orthotropic) {
                E1h = params.E1 * params.thickness;
                E2h = params.E2 * params.thickness;
                G12h = params.G12 * params.thickness;
                nu12 = params.nu12;
                angle = params.angle;
                m.orthotropic = true;
                m.ex = num(params.E1);
                m.ey = params.E2;
                m.gxy = params.G12;
                m.prxy = std::clamp(params.nu12, 0.0, 0.49);
                theta = std::round(angle * 180.0 / std::numbers::pi * 1000.0) / 1000.0;
            } else {
                m.ex = num(surfaceStiffness / thickness);
            }
            const double denom = 1.0 - nu12 * nu12 * E2h / E1h;
            if (!(E1h > 0.0) || !(E2h > 0.0) || !(denom > 0.0) || !validMetric(element.referenceMetric)) {
                ++noStiffness;
                continue;
            }
            d[1] = element.referenceMetric[0];
            d[2] = element.referenceMetric[1];
            d[3] = element.referenceMetric[2];
            d[4] = std::cos(angle);
            d[5] = std::sin(angle);
            d[6] = E1h / denom;
            d[7] = E2h / denom;
            d[8] = nu12 * E2h / denom;
            d[9] = G12h;
        }
        d[10] = 1.0 / thickness;
        rec.material = material(m);
        Section s;
        s.kind = Section::Kind::Shell;
        s.data = {thickness};
        s.material = rec.material;
        s.theta = theta;
        rec.section = section(s);
        membranes_.push_back(rec);
    }
    if (invalid > 0) warnings_ << QStringLiteral("%1 个膜单元节点缺失、停用或退化，未导出。").arg(invalid);
    if (noStiffness > 0) {
        warnings_ << QStringLiteral("%1 个弹性（Type 1）膜单元刚度或参考度量无效，CGCS 求解时不起作用，未导出。").arg(noStiffness);
    }
}

void Exporter::collectBeams() {
    int invalid = 0;
    for (const BeamElement& beam : model_.beamElements()) {
        if (!beam.enabled) continue;
        const gt::model::Subnode* a = subnode(beam.startSubnodeId);
        const gt::model::Subnode* b = subnode(beam.endSubnodeId);
        if (a == nullptr || b == nullptr || beam.startSubnodeId == beam.endSubnodeId) {
            ++invalid;
            continue;
        }
        const Vec3 chord = b->preciseLocalCoord - a->preciseLocalCoord;
        const double length = chord.norm();
        if (!(length > 0.0) || !(beam.area > 0.0) || !(beam.elasticModulus > 0.0)) {
            ++invalid;
            continue;
        }
        BeamRec rec;
        rec.beam = &beam;
        const double referenceLength = (beam.referenceEnd - beam.referenceStart).norm();
        rec.restLength = referenceLength > 0.0 ? referenceLength : length;
        const Vec3 ex = chord / length;
        const Vec3 ey = beamAxisY(ex, beam.localYHint);
        // BEAM188 node K lies in the local x-z plane.
        rec.orientation = a->preciseLocalCoord + ex.cross(ey).normalized() * length;
        Material m;
        m.ex = num(beam.elasticModulus);
        m.prxy = std::clamp(beam.poissonRatio, 0.0, 0.49);
        m.dens = std::max(0.0, beam.density);
        m.thermal = true;
        m.gxy = beamShearModulus(beam);
        rec.material = material(m);
        Section s;
        s.kind = Section::Kind::Beam;
        const double torsion = beam.torsionConstant > 0.0 ? beam.torsionConstant : beam.inertiaY + beam.inertiaZ;
        s.data = {beam.area, beam.inertiaY, beam.inertiaZ, torsion};
        if (beam.formulation == gt::model::timoshenkoBeam) {
            const auto factors = gt::analysis::beamShearFactors(beam);
            s.data.push_back(factors.alongZ);
            s.data.push_back(factors.alongY);
        }
        rec.section = section(s);
        beams_.push_back(rec);
    }
    if (invalid > 0) warnings_ << QStringLiteral("%1 个梁单元节点缺失、退化或截面无效，未导出。").arg(invalid);
}

void Exporter::writeArray(const QString& name, int rows, const std::vector<std::vector<double>>& columns) {
    line(QStringLiteral("*DIM,%1,ARRAY,%2,%3").arg(name).arg(rows).arg(columns.size()));
    for (std::size_t c = 0; c < columns.size(); ++c) {
        for (int r = 0; r < rows; r += kValuesPerAssignment) {
            QStringList values;
            for (int k = r; k < std::min(rows, r + kValuesPerAssignment); ++k) values << num(columns[c][static_cast<std::size_t>(k)]);
            line(QStringLiteral("%1(%2,%3)=%4").arg(name).arg(r + 1).arg(c + 1).arg(values.join(QLatin1Char(','))));
        }
    }
}

// Re-applies the initial state at the current node coordinates from the CGL/CGM/CGB arrays.
void Exporter::writePrestress() {
    line(QStringLiteral("ALLSEL,ALL"));
    if (!lines_.empty() || !membranes_.empty()) {
        line(QStringLiteral("INISTATE,DELE,ALL"));
        line(QStringLiteral("INISTATE,SET,CSYS,-2"));
        line(QStringLiteral("INISTATE,SET,DTYP,STRE"));
    }
    if (!lines_.empty()) {
        out_ << QStringLiteral("*DO,CG_K,1,CG_NL")
             << QStringLiteral("CG_E0=CGL(1,CG_K)")
             << QStringLiteral("CG_NS=CGL(2,CG_K)")
             << QStringLiteral("CG_LEN=0")
             << QStringLiteral("*DO,CG_J,1,CG_NS")
             << QStringLiteral("CG_EE=CG_E0+CG_J-1")
             << QStringLiteral("CG_LEN=CG_LEN+DISTND(NELEM(CG_EE,1),NELEM(CG_EE,2))")
             << QStringLiteral("*ENDDO")
             << QStringLiteral("CG_S=CGL(5,CG_K)+CGL(4,CG_K)*(CG_LEN/CGL(3,CG_K)-1)")
             << QStringLiteral("*DO,CG_J,1,CG_NS")
             << QStringLiteral("CG_EE=CG_E0+CG_J-1")
             << QStringLiteral("INISTATE,DEFINE,CG_EE,,,,CG_S")
             << QStringLiteral("*ENDDO")
             << QStringLiteral("*ENDDO");
    }
    if (!membranes_.empty()) {
        // Green strain in the CGCS material axes (edge I-J turned by the material angle), PK2
        // resultants, then the Cauchy stress in the element x (I-J) / y axes of the current shape.
        out_ << QStringLiteral("*DO,CG_K,1,CG_NM")
             << QStringLiteral("CG_E=CGM(1,CG_K)")
             << QStringLiteral("CG_N1=NELEM(CG_E,1)")
             << QStringLiteral("CG_N2=NELEM(CG_E,2)")
             << QStringLiteral("CG_N3=NELEM(CG_E,3)")
             << QStringLiteral("CG_AX=NX(CG_N2)-NX(CG_N1)")
             << QStringLiteral("CG_AY=NY(CG_N2)-NY(CG_N1)")
             << QStringLiteral("CG_AZ=NZ(CG_N2)-NZ(CG_N1)")
             << QStringLiteral("CG_BX=NX(CG_N3)-NX(CG_N1)")
             << QStringLiteral("CG_BY=NY(CG_N3)-NY(CG_N1)")
             << QStringLiteral("CG_BZ=NZ(CG_N3)-NZ(CG_N1)")
             << QStringLiteral("CG_G11=CG_AX*CG_AX+CG_AY*CG_AY+CG_AZ*CG_AZ")
             << QStringLiteral("CG_G12=CG_AX*CG_BX+CG_AY*CG_BY+CG_AZ*CG_BZ")
             << QStringLiteral("CG_G22=CG_BX*CG_BX+CG_BY*CG_BY+CG_BZ*CG_BZ")
             << QStringLiteral("CG_R11=CGM(2,CG_K)")
             << QStringLiteral("CG_R12=CGM(3,CG_K)")
             << QStringLiteral("CG_RD=CG_R11*CGM(4,CG_K)-CG_R12*CG_R12")
             << QStringLiteral("CG_L22=SQRT(CG_RD/CG_R11)")
             << QStringLiteral("CG_U1=1/SQRT(CG_R11)")
             << QStringLiteral("CG_W1=CG_R12/(CG_R11*CG_L22)")
             << QStringLiteral("CG_V2=1/CG_L22")
             << QStringLiteral("CG_A1=CGM(5,CG_K)*CG_U1-CGM(6,CG_K)*CG_W1")
             << QStringLiteral("CG_A2=CGM(6,CG_K)*CG_V2")
             << QStringLiteral("CG_B1=0-CGM(6,CG_K)*CG_U1-CGM(5,CG_K)*CG_W1")
             << QStringLiteral("CG_B2=CGM(5,CG_K)*CG_V2")
             << QStringLiteral("CG_C11=CG_A1*(CG_G11*CG_A1+CG_G12*CG_A2)+CG_A2*(CG_G12*CG_A1+CG_G22*CG_A2)")
             << QStringLiteral("CG_C22=CG_B1*(CG_G11*CG_B1+CG_G12*CG_B2)+CG_B2*(CG_G12*CG_B1+CG_G22*CG_B2)")
             << QStringLiteral("CG_C12=CG_A1*(CG_G11*CG_B1+CG_G12*CG_B2)+CG_A2*(CG_G12*CG_B1+CG_G22*CG_B2)")
             << QStringLiteral("CG_S11=0.5*(CGM(7,CG_K)*(CG_C11-1)+CGM(9,CG_K)*(CG_C22-1))")
             << QStringLiteral("CG_S22=0.5*(CGM(9,CG_K)*(CG_C11-1)+CGM(8,CG_K)*(CG_C22-1))")
             << QStringLiteral("CG_S12=CGM(10,CG_K)*CG_C12")
             << QStringLiteral("CG_L1=SQRT(CG_G11)")
             << QStringLiteral("CG_H=SQRT(CG_G11*CG_G22-CG_G12*CG_G12)/CG_L1")
             << QStringLiteral("CG_FAX=CG_A1*CG_L1+CG_A2*CG_G12/CG_L1")
             << QStringLiteral("CG_FAY=CG_A2*CG_H")
             << QStringLiteral("CG_FBX=CG_B1*CG_L1+CG_B2*CG_G12/CG_L1")
             << QStringLiteral("CG_FBY=CG_B2*CG_H")
             << QStringLiteral("CG_Q=CGM(11,CG_K)*SQRT(CG_RD)/(CG_L1*CG_H)")
             << QStringLiteral("CG_SX=CG_Q*(CG_S11*CG_FAX*CG_FAX+CG_S22*CG_FBX*CG_FBX+2*CG_S12*CG_FAX*CG_FBX)+CGM(12,CG_K)")
             << QStringLiteral("CG_SY=CG_Q*(CG_S11*CG_FAY*CG_FAY+CG_S22*CG_FBY*CG_FBY+2*CG_S12*CG_FAY*CG_FBY)+CGM(12,CG_K)")
             << QStringLiteral("CG_SXY=CG_Q*(CG_S11*CG_FAX*CG_FAY+CG_S22*CG_FBX*CG_FBY+CG_S12*(CG_FAX*CG_FBY+CG_FBX*CG_FAY))")
             << QStringLiteral("INISTATE,DEFINE,CG_E,,,,CG_SX,CG_SY,0,CG_SXY")
             << QStringLiteral("*ENDDO");
    }
    if (!beams_.empty()) {
        out_ << QStringLiteral("*DO,CG_K,1,CG_NB")
             << QStringLiteral("CG_E=CGB(1,CG_K)")
             << QStringLiteral("CG_T=(1-DISTND(NELEM(CG_E,1),NELEM(CG_E,2))/CGB(2,CG_K)+CGB(3,CG_K))/%1").arg(num(kBeamAlpha))
             << QStringLiteral("BFE,CG_E,TEMP,1,CG_T,CG_T,CG_T,CG_T")
             << QStringLiteral("BFE,CG_E,TEMP,5,CG_T,CG_T")
             << QStringLiteral("*ENDDO");
    }
}

bool Exporter::run(QString* text, QString* log) {
    collectLines();
    collectMembranes();
    collectBeams();
    if (lines_.empty() && membranes_.empty() && beams_.empty()) {
        if (log != nullptr) {
            *log = (QStringList{QStringLiteral("模型中没有可导出的索、杆、梁或膜单元。")} + warnings_).join(QLatin1Char('\n'));
        }
        return false;
    }

    // ---- nodes: subnode ids, plus one orientation node per beam above the largest id
    std::set<int> usedNodes;
    std::set<int> rotationalNodes;
    for (const LineChain& chain : lines_) usedNodes.insert(chain.nodes.begin(), chain.nodes.end());
    for (const MembraneRec& rec : membranes_) usedNodes.insert(rec.element->subnodeIds.begin(), rec.element->subnodeIds.end());
    for (const BeamRec& rec : beams_) {
        usedNodes.insert({rec.beam->startSubnodeId, rec.beam->endSubnodeId});
        rotationalNodes.insert({rec.beam->startSubnodeId, rec.beam->endSubnodeId});
    }
    Vec3 low = Vec3::Constant(std::numeric_limits<double>::max());
    Vec3 high = Vec3::Constant(std::numeric_limits<double>::lowest());
    for (int id : usedNodes) {
        const Vec3 x = subnode(id)->preciseLocalCoord;
        nodeCoords_[id] = x;
        low = low.cwiseMin(x);
        high = high.cwiseMax(x);
    }
    const double modelSize = std::max((high - low).norm(), 1.0e-3);
    int nextNode = usedNodes.empty() ? 1 : *usedNodes.rbegin() + 1;
    for (BeamRec& rec : beams_) rec.orientationNode = nextNode++;

    // Beam end moments/torsion of the CGCS state, as end rotations relative to the chord: the reference
    // end (lowest beam id) settles at its CGCS end rotation and the other ends follow with the CE offsets.
    bool storedState = false;
    std::unordered_map<int, gt::analysis::BeamEndRotationRecord> endRotations;
    if (!beams_.empty()) {
        for (const auto& record : gt::analysis::computeStoredBeamEndRotations(model_, &storedState)) endRotations[record.id] = record;
    }
    std::map<int, std::vector<std::pair<BeamRec*, bool>>> beamEnds;
    std::vector<int> largeRotationBeams;
    double largestRotation = 0.0;
    for (BeamRec& rec : beams_) {
        const auto it = endRotations.find(rec.beam->id);
        double bending = 0.0;
        if (it != endRotations.end()) {
            for (int d = 0; d < 3; ++d) bending = std::max({bending, std::abs(it->second.startOmega(d)), std::abs(it->second.endOmega(d))});
        }
        if (bending > kMaxBendingRotation) {
            largeRotationBeams.push_back(rec.beam->id);
            largestRotation = std::max(largestRotation, bending);
        } else if (it != endRotations.end()) {
            // BEAM188 under NLGEOM is a Timoshenko beam-column, so its end rotations are solved from that
            // stiffness for the same moments, and the chord strain taken up by the bent axis is pre-subtracted.
            const BeamElement& beam = *rec.beam;
            const double length = (nodeCoords_.at(beam.endSubnodeId) - nodeCoords_.at(beam.startSubnodeId)).norm();
            const double axialStiffness = beam.elasticModulus * beam.area;
            const double axialForce = axialStiffness * (length / rec.restLength - 1.0);
            const bool shearFlexible = beam.formulation == gt::model::timoshenkoBeam;
            const auto factors = shearFlexible ? gt::analysis::beamShearFactors(beam) : gt::analysis::BeamShearFactors{};
            Vec3 start = it->second.startOmega;
            Vec3 end = it->second.endOmega;
            for (int d = 1; d <= 2; ++d) {
                const double ei = beam.elasticModulus * (d == 1 ? beam.inertiaY : beam.inertiaZ);
                const double shearStiffness = beamShearModulus(beam) * beam.area * (d == 1 ? factors.alongZ : factors.alongY);
                const double bending = ei / rec.restLength;
                const double factor = gt::analysis::beamBendingFactor(bending, rec.restLength, shearFlexible ? 1.0 / shearStiffness : 0.0);
                const double m1 = gt::analysis::beamEndMoment(bending, factor, start(d), end(d));
                const double m2 = gt::analysis::beamEndMoment(bending, factor, end(d), start(d));
                const BeamColumnBending unit = beamColumnBending(axialForce, ei, shearStiffness, axialStiffness, length, 1.0, 0.0);
                const double sc = unit.startMoment * length / ei;
                const double cc = unit.endMoment * length / ei;
                const double det = sc * sc - cc * cc;
                if (std::isfinite(det) && det > 1.0e-3) {  // far enough from buckling of the member
                    start(d) = length / ei * (sc * m1 - cc * m2) / det;
                    end(d) = length / ei * (sc * m2 - cc * m1) / det;
                }
                rec.bowingStrain += beamColumnBending(axialForce, ei, shearStiffness, axialStiffness, length, start(d), end(d)).axialStrain;
            }
            rec.startRotation = it->second.frame * start;
            rec.endRotation = it->second.frame * end;
        }
        rec.startNode = rec.beam->startSubnodeId;
        rec.endNode = rec.beam->endSubnodeId;
        beamEnds[rec.beam->startSubnodeId].emplace_back(&rec, true);
        beamEnds[rec.beam->endSubnodeId].emplace_back(&rec, false);
    }
    std::set<int> membraneNodes;
    for (const MembraneRec& rec : membranes_) membraneNodes.insert(rec.element->subnodeIds.begin(), rec.element->subnodeIds.end());
    std::vector<BeamJoint> joints;
    std::map<int, int> rotationReference;  // subnode -> node carrying the beam rotations there
    std::map<int, Vec3> nodeRotation;      // CGCS end rotation of the reference beam end
    int privateEnds = 0;
    for (auto& [nodeId, ends] : beamEnds) {
        std::sort(ends.begin(), ends.end(), [](const auto& a, const auto& b) { return a.first->beam->id < b.first->beam->id; });
        BeamJoint joint;
        joint.node = nodeId;
        const bool separate = membraneNodes.count(nodeId) > 0;
        const Vec3 first = ends.front().second ? ends.front().first->startRotation : ends.front().first->endRotation;
        for (std::size_t k = 0; k < ends.size(); ++k) {
            BeamRec* rec = ends[k].first;
            int endNode = nodeId;
            if (k > 0 || separate) {
                endNode = nextNode++;
                joint.privateNodes.push_back(endNode);
                (ends[k].second ? rec->startNode : rec->endNode) = endNode;
            }
            if (k == 0) {
                joint.reference = endNode;
            } else {
                joint.rotationOffsets.emplace_back(endNode, (ends[k].second ? rec->startRotation : rec->endRotation) - first);
            }
        }
        rotationReference[nodeId] = joint.reference;
        nodeRotation[nodeId] = first;
        privateEnds += static_cast<int>(joint.privateNodes.size());
        if (!joint.privateNodes.empty()) joints.push_back(std::move(joint));
    }
    double maxEndRotation = 0.0;
    for (const BeamRec& rec : beams_) maxEndRotation = std::max({maxEndRotation, rec.startRotation.norm(), rec.endRotation.norm()});
    if (!largeRotationBeams.empty()) {
        std::sort(largeRotationBeams.begin(), largeRotationBeams.end());
        QStringList ids;
        for (std::size_t k = 0; k < std::min<std::size_t>(30, largeRotationBeams.size()); ++k) ids << QString::number(largeRotationBeams[k]);
        if (largeRotationBeams.size() > 30) ids << QStringLiteral("…");
        warnings_ << QStringLiteral("%1 根梁在 CGCS 平衡态下梁端相对弦线的转角超过 %2 rad（最大 %3 rad），超出小转角范围，ANSYS 的梁单元无法复现其弯曲状态，"
                                    "只导出轴力预应力，这些梁附近 ANSYS 找形会与 CGCS 不同。请在 CGCS 中检查其截面与连接（CGCS 梁 id：%4）。")
                         .arg(largeRotationBeams.size())
                         .arg(kMaxBendingRotation)
                         .arg(largestRotation, 0, 'g', 3)
                         .arg(ids.join(QStringLiteral("、")));
    }

    // Rigid bodies are not exported: their subnodes become independent nodes.
    int rigidBodies = 0;
    for (const auto& node : model_.generalizedNodes()) {
        if (node.kind.trimmed().compare(QStringLiteral("Single node"), Qt::CaseInsensitive) == 0) continue;
        int attached = 0;
        for (const auto& s : node.subnodes) attached += usedNodes.count(s.id) > 0 ? 1 : 0;
        if (attached >= 2) ++rigidBodies;
    }

    // ---- element numbers: CGCS ids for single-segment lines and membranes; beams keep theirs unless
    // they collide; segments of continuous cables get consecutive new numbers at the end.
    std::set<int> elementIds;
    int maxElement = 0;
    for (const LineChain& chain : lines_) {
        if (chain.nodes.size() == 2) elementIds.insert(chain.element->id);
        maxElement = std::max(maxElement, chain.element->id);
    }
    for (const MembraneRec& rec : membranes_) {
        elementIds.insert(rec.element->id);
        maxElement = std::max(maxElement, rec.element->id);
    }
    bool beamCollision = false;
    for (const BeamRec& rec : beams_) beamCollision = beamCollision || elementIds.count(rec.beam->id) > 0 || rec.beam->id <= 0;
    const int beamOffset = beamCollision ? maxElement : 0;
    int nextElement = maxElement + 1;
    for (BeamRec& rec : beams_) {
        rec.element = rec.beam->id + beamOffset;
        nextElement = std::max(nextElement, rec.element + 1);
    }
    int continuousCables = 0;
    for (LineChain& chain : lines_) {
        if (chain.nodes.size() == 2) {
            chain.firstElement = chain.element->id;
        } else {
            chain.firstElement = nextElement;
            nextElement += static_cast<int>(chain.nodes.size()) - 1;
            ++continuousCables;
        }
    }
    for (MembraneRec& rec : membranes_) rec.data[0] = rec.element->id;

    // ---- supports on exported nodes
    std::map<int, std::array<std::optional<double>, 6>> supports;
    int unattachedSupports = 0, droppedRotations = 0;
    QHash<QString, int> skippedConstraints;
    for (const gt::model::Constraint& constraint : model_.constraints()) {
        const QString type = constraint.type.trimmed().toLower();
        if (type != QStringLiteral("support")) {
            ++skippedConstraints[constraint.type.trimmed()];
            continue;
        }
        if (constraint.subnodeIds.empty() || usedNodes.count(constraint.subnodeIds.front()) == 0) {
            ++unattachedSupports;
            continue;
        }
        const int nodeId = constraint.subnodeIds.front();
        auto& dofs = supports[nodeId];
        const Vec3 x = nodeCoords_.at(nodeId);
        for (int d = 0; d < 3; ++d) {
            if (constraint.fixedTranslations[static_cast<std::size_t>(d)]) {
                double value = constraint.precisePrescribedTranslation(d) - x(d);
                if (std::abs(value) <= 1.0e-12 * modelSize) value = 0.0;
                dofs[static_cast<std::size_t>(d)] = value;
            }
            if (constraint.fixedRotations[static_cast<std::size_t>(d)]) {
                if (rotationalNodes.count(nodeId) > 0) {
                    dofs[static_cast<std::size_t>(d + 3)] = nodeRotation[nodeId](d);
                } else {
                    ++droppedRotations;
                }
            }
        }
    }

    // ---- loads: equivalent nodal forces per group, lumped as in FormFindingModelBuilder::buildLoadTable
    struct GroupLoads {
        const gt::model::LoadGroup* group = nullptr;
        std::map<int, Vec3> force;
        std::map<int, Vec3> moment;
    };
    std::vector<GroupLoads> groups;
    QHash<int, std::size_t> groupIndex;
    for (const gt::model::LoadGroup& group : model_.loadGroups()) {
        groupIndex.insert(group.id, groups.size());
        groups.push_back({&group, {}, {}});
    }
    int unattachedLoads = 0;
    auto addForce = [&](int groupId, int nodeId, const Vec3& f, bool moment = false) {
        const auto it = groupIndex.constFind(groupId);
        if (it == groupIndex.constEnd()) return;
        if (usedNodes.count(nodeId) == 0 || (moment && rotationalNodes.count(nodeId) == 0)) {
            ++unattachedLoads;
            return;
        }
        auto& map = moment ? groups[it.value()].moment : groups[it.value()].force;
        auto [entry, inserted] = map.emplace(nodeId, Vec3::Zero());
        (void)inserted;
        entry->second += f;
    };
    for (const gt::model::PointLoad& load : model_.loads()) addForce(load.groupId, load.targetSubnodeId, load.preciseForce);
    auto addBeamMoment = [&](int group, const BeamElement& beam, const Vec3& intensity, double length) {
        const Vec3 moment = gt::analysis::beamStartLoadMoment(
            beam.referenceEnd - beam.referenceStart, gt::analysis::distributedLoadWeight(intensity, length));
        if (moment.isZero(0.0)) return;
        addForce(group, beam.startSubnodeId, moment, true);
        addForce(group, beam.endSubnodeId, -moment, true);
    };
    const int weightGroup = model_.selfWeightGroupId();
    if (weightGroup > 0) {
        for (const BeamRec& rec : beams_) {
            addBeamMoment(weightGroup, *rec.beam, gt::analysis::beamWeightPerLength(*rec.beam), rec.restLength);
        }
    }
    for (const gt::model::LineLoad& load : model_.lineLoads()) {
        if (load.targetKind == gt::model::LineLoadTargetKind::BeamElement) {
            const BeamElement* beam = model_.findBeamElement(load.targetElementId);
            if (beam == nullptr || !beam->enabled) continue;
            const Vec3 axis = beam->referenceEnd - beam->referenceStart;
            const double length = load.referenceLength > 0.0 ? load.referenceLength : axis.norm();
            if (!(length > 0.0)) continue;
            addForce(load.groupId, beam->startSubnodeId, load.preciseLoad * (0.5 * length));
            addForce(load.groupId, beam->endSubnodeId, load.preciseLoad * (0.5 * length));
            addBeamMoment(load.groupId, *beam, load.preciseLoad, length);
            continue;
        }
        const Element* element = model_.findElement(load.targetElementId);
        if (element == nullptr || !gt::model::isLineElement(*element) || element->subnodeIds.size() < 2) continue;
        std::vector<double> segments;
        double sum = 0.0;
        for (std::size_t i = 0; i + 1 < element->subnodeIds.size(); ++i) {
            const gt::model::Subnode* a = model_.findSubnode(element->subnodeIds[i]);
            const gt::model::Subnode* b = model_.findSubnode(element->subnodeIds[i + 1]);
            const double length = a != nullptr && b != nullptr ? (b->preciseLocalCoord - a->preciseLocalCoord).norm() : 0.0;
            segments.push_back(length);
            sum += length;
        }
        if (!(sum > 0.0)) continue;
        const double target = load.referenceLength > 0.0 ? load.referenceLength : sum;
        for (std::size_t i = 0; i < segments.size(); ++i) {
            const Vec3 f = load.preciseLoad * (0.5 * segments[i] / sum * target);
            addForce(load.groupId, element->subnodeIds[i], f);
            addForce(load.groupId, element->subnodeIds[i + 1], f);
        }
    }
    for (const gt::model::SurfaceLoad& load : model_.surfaceLoads()) {
        std::vector<int> ids = load.targetSubnodeIds;
        std::sort(ids.begin(), ids.end());
        ids.erase(std::unique(ids.begin(), ids.end()), ids.end());
        ids.erase(std::remove_if(ids.begin(), ids.end(), [&](int id) { return model_.findSubnode(id) == nullptr; }), ids.end());
        if (ids.empty() || !(load.referenceArea > 0.0)) continue;
        const Vec3 f = load.preciseLoad * (load.referenceArea / static_cast<double>(ids.size()));
        for (int id : ids) addForce(load.groupId, id, f);
    }
    std::erase_if(groups, [](const GroupLoads& g) { return g.force.empty() && g.moment.empty(); });

    const bool hasType0 = std::any_of(lines_.begin(), lines_.end(), [](const LineChain& c) { return c.type0; })
                          || std::any_of(membranes_.begin(), membranes_.end(), [](const MembraneRec& r) { return r.type0; });
    // Every pass resets beam bending to the updated geometry, so a beam model without fixed-force
    // elements stops after one elastic solve instead of creeping.
    const int maxIterations = (!hasType0 && !beams_.empty()) ? 1 : 30;

    int cables = 0, struts = 0, type0Lines = 0, type0Membranes = 0, orthotropic = 0;
    for (const LineChain& chain : lines_) {
        (chain.cable ? cables : struts) += 1;
        type0Lines += chain.type0 ? 1 : 0;
    }
    for (const MembraneRec& rec : membranes_) {
        type0Membranes += rec.type0 ? 1 : 0;
        orthotropic += materials_[static_cast<std::size_t>(rec.material - 1)].orthotropic ? 1 : 0;
    }
    int lineSegments = 0;
    for (const LineChain& chain : lines_) lineSegments += static_cast<int>(chain.nodes.size()) - 1;

    // ---- skipped content
    int contacts = 0;
    for (const Element& element : model_.elements()) contacts += gt::model::isContactElement(element) ? 1 : 0;
    if (rigidBodies > 0) {
        warnings_ << QStringLiteral("%1 个刚体（多子节点广义节点）未导出，其上的子节点按互不相连的独立节点导出，ANSYS 结果会与 CGCS 不同。").arg(rigidBodies);
    }
    if (!skippedConstraints.isEmpty()) {
        QStringList parts;
        for (auto it = skippedConstraints.constBegin(); it != skippedConstraints.constEnd(); ++it) parts << QStringLiteral("%1 ×%2").arg(it.key()).arg(it.value());
        parts.sort();
        warnings_ << QStringLiteral("铰接约束未导出：%1。").arg(parts.join(QStringLiteral("，")));
    }
    if (unattachedSupports > 0) warnings_ << QStringLiteral("%1 个支座所在节点没有导出的单元，未导出。").arg(unattachedSupports);
    if (droppedRotations > 0) warnings_ << QStringLiteral("%1 个转角约束作用在没有梁的节点上（ANSYS 中无转动自由度），未导出。").arg(droppedRotations);
    if (unattachedLoads > 0) warnings_ << QStringLiteral("%1 项节点荷载作用在未导出的节点上，已跳过。").arg(unattachedLoads);
    if (contacts > 0) warnings_ << QStringLiteral("接触单元 %1 个未导出。").arg(contacts);
    if (!model_.superElements().empty()) warnings_ << QStringLiteral("超单元 %1 个未导出。").arg(model_.superElements().size());
    if (!model_.temperatureLoads().empty()) warnings_ << QStringLiteral("温度荷载 %1 个未导出。").arg(model_.temperatureLoads().size());
    if (!model_.inflationLoads().empty()) warnings_ << QStringLiteral("充气荷载 %1 个未导出。").arg(model_.inflationLoads().size());
    int massNodes = 0;
    for (const auto& node : model_.generalizedNodes()) massNodes += gt::model::generalizedNodeEffectiveMass(node) > 0.0 ? 1 : 0;
    if (massNodes > 0) warnings_ << QStringLiteral("%1 个节点的集中质量未导出（自重荷载组中的节点力仍导出）。").arg(massNodes);
    if (continuousCables > 0) {
        warnings_ << QStringLiteral("%1 根连续索按段导出为 LINK180；找形中各段按整根索的总长度取同一应力（与 CGCS 的无摩擦滑移一致）。").arg(continuousCables);
        const auto frictional = std::count_if(lines_.begin(), lines_.end(), [](const LineChain& c) {
            return c.nodes.size() > 2 && c.element->frictionEnabled;
        });
        if (frictional > 0) warnings_ << QStringLiteral("其中 %1 根设置了滑移摩擦，导出时按无摩擦处理。").arg(frictional);
    }

    // ---- header
    line(QStringLiteral("! ANSYS Mechanical APDL 命令流，由 CGCS 导出（单位 m、N、kg、Pa）"));
    line(QStringLiteral("! 节点 %1；LINK180 索 %2、杆 %3（%4 段）；BEAM188 梁 %5；SHELL181 膜 %6")
             .arg(usedNodes.size()).arg(cables).arg(struts).arg(lineSegments).arg(beams_.size()).arg(membranes_.size()));
    line(QStringLiteral("! 节点号 = CGCS 子节点号，单元号 = CGCS 单元号（连续索的各段与编号冲突的梁另行编号）。"));
    line(QStringLiteral("! 预应力：文件末尾的找形循环每轮按 CGCS 单元定义重新施加初始状态，再 SOLVE + UPCOORD，"));
    line(QStringLiteral("!   弹性单元（Type 1）按无应力长度/参考度量在当前几何上计算 INISTATE，"));
    line(QStringLiteral("!   找形单元（Type 0）保持给定的轴力/膜张力（材料弹性模量 = CG_FF × E），"));
    line(QStringLiteral("!   CGCS 共旋梁与 BEAM188 三次单元均计入剪切变形。ASEC 的 TSxz、TSxy 分别用于局部 z、y 向剪切。"));
    line(QStringLiteral("!   梁的无应力长度以温度预应变施加（BFE，ALPX=%1）；梁端弯矩、扭矩以梁端相对转角施加：").arg(num(kBeamAlpha)));
    line(QStringLiteral("!   一个节点连多根梁或同时连膜时，梁端用独立节点，CP 耦合平动，CE 给定转角差（膜单元不承受梁的转动）；"));
    line(QStringLiteral("!   转角固定的支座约束在基准梁端上，取其 CGCS 梁端转角。"));
    line(QStringLiteral("!   梁端转角已按 NLGEOM 下的梁柱效应（轴力对弯曲刚度的影响）、剪切变形与轴线伸长修正，使初始梁端力与 CGCS 相同；"));
    line(QStringLiteral("!   梁端转角每轮相同，梁的弯曲状态不随找形更新。"));
    line(QStringLiteral("!   膜的初应力按单元坐标系（x 轴沿 I-J 边）给出。"));
    line(QStringLiteral("! 收敛后节点坐标即 CGCS 找形结果，模型停在 /PREP7，初始状态已按最终几何重新施加。"));
    for (const QString& warning : warnings_) line(QStringLiteral("! 注意：") + warning);
    line(QString());
    line(QStringLiteral("FINISH"));
    // With shared-memory parallel element formation ANSYS 2026 R1 applies the INISTATE of some SHELL181
    // elements in a rotated frame (non-deterministic); serial element work keeps it exact.
    line(QStringLiteral("PSCONTROL,ALL,OFF          ! 单元计算串行（多核并行时部分膜单元的初应力方向会出错），方程求解仍并行"));
    line(QStringLiteral("/PREP7"));
    line(QStringLiteral("/UNITS,SI"));
    line(QString());
    line(QStringLiteral("! ---- 控制参数"));
    line(QStringLiteral("CG_FF=1e-3                ! 找形单元的小弹性模量系数"));
    line(QStringLiteral("CG_CABLE_TENSKEY=1        ! 索：1 只受拉，0 可受压（CGCS 找形不区分）"));
    line(QStringLiteral("CG_MAXIT=%1                ! 找形循环上限（每轮：施加初始状态、SOLVE、UPCOORD）").arg(maxIterations));
    line(QStringLiteral("CG_TOL=%1          ! 收敛：本轮最大节点位移").arg(num(1.0e-6 * modelSize)));
    for (std::size_t g = 0; g < groups.size(); ++g) {
        line(QStringLiteral("CG_LOAD%1=0                ! 荷载组「%2」系数，0 = 不施加").arg(g + 1).arg(groups[g].group->name));
    }
    line(QString());

    // ---- element types, materials, sections
    line(QStringLiteral("! ---- 单元类型"));
    if (!lines_.empty()) {
        line(QStringLiteral("ET,1,LINK180"));
        line(QStringLiteral("KEYOPT,1,2,1               ! 截面不随伸长变化"));
    }
    if (!beams_.empty()) {
        line(QStringLiteral("ET,2,BEAM188"));
        line(QStringLiteral("KEYOPT,2,2,1"));
        line(QStringLiteral("KEYOPT,2,3,3               ! 三次形函数，梁内弯矩线性分布"));
    }
    if (!membranes_.empty()) {
        line(QStringLiteral("ET,3,SHELL181"));
        line(QStringLiteral("KEYOPT,3,1,1               ! 仅膜刚度"));
        line(QStringLiteral("KEYOPT,3,3,0"));
    }
    line(QString());
    line(QStringLiteral("! ---- 材料"));
    for (std::size_t i = 0; i < materials_.size(); ++i) {
        const Material& m = materials_[i];
        const int id = static_cast<int>(i) + 1;
        line(QStringLiteral("MP,EX,%1,%2").arg(id).arg(m.ex));
        if (m.gxy > 0.0 && !m.orthotropic) line(QStringLiteral("MP,GXY,%1,%2").arg(id).arg(num(m.gxy)));
        if (m.orthotropic) {
            line(QStringLiteral("MP,EY,%1,%2").arg(id).arg(num(m.ey)));
            line(QStringLiteral("MP,GXY,%1,%2").arg(id).arg(num(m.gxy)));
            line(QStringLiteral("MP,GYZ,%1,%2").arg(id).arg(num(m.gxy)));
            line(QStringLiteral("MP,GXZ,%1,%2").arg(id).arg(num(m.gxy)));
        }
        line(QStringLiteral("MP,PRXY,%1,%2").arg(id).arg(num(m.prxy)));
        if (m.dens > 0.0) line(QStringLiteral("MP,DENS,%1,%2").arg(id).arg(num(m.dens)));
        if (m.thermal) line(QStringLiteral("MP,ALPX,%1,%2").arg(id).arg(num(kBeamAlpha)));
    }
    if (!beams_.empty()) line(QStringLiteral("TREF,0"));
    line(QString());
    line(QStringLiteral("! ---- 截面"));
    for (std::size_t i = 0; i < sections_.size(); ++i) {
        const Section& s = sections_[i];
        const int id = static_cast<int>(i) + 1;
        if (s.kind == Section::Kind::Link) {
            line(QStringLiteral("SECTYPE,%1,LINK").arg(id));
            line(QStringLiteral("SECDATA,%1").arg(num(s.data[0])));
            line(s.cable ? QStringLiteral("SECCONTROL,,CG_CABLE_TENSKEY") : QStringLiteral("SECCONTROL,,0"));
        } else if (s.kind == Section::Kind::Beam) {
            line(QStringLiteral("SECTYPE,%1,BEAM,ASEC").arg(id));
            QString sectionData = QStringLiteral("SECDATA,%1,%2,0,%3,0,%4").arg(num(s.data[0]), num(s.data[1]), num(s.data[2]), num(s.data[3]));
            if (s.data.size() == 6) {
                sectionData += QStringLiteral(",0,0,0,0,0,0,%1,%2").arg(num(s.data[4]), num(s.data[5]));
            }
            line(sectionData);
        } else {
            line(QStringLiteral("SECTYPE,%1,SHELL").arg(id));
            line(QStringLiteral("SECDATA,%1,%2,%3").arg(num(s.data[0])).arg(s.material).arg(num(s.theta)));
        }
    }
    line(QString());

    // ---- nodes and elements
    line(QStringLiteral("! ---- 节点"));
    for (const auto& [id, x] : nodeCoords_) line(QStringLiteral("N,%1,%2,%3,%4").arg(id).arg(num(x(0)), num(x(1)), num(x(2))));
    if (!beams_.empty()) {
        line(QStringLiteral("! 梁方向节点 K（与 I、J 确定局部 x-z 平面，不参与计算）"));
        for (const BeamRec& rec : beams_) {
            line(QStringLiteral("N,%1,%2,%3,%4").arg(rec.orientationNode).arg(num(rec.orientation(0)), num(rec.orientation(1)), num(rec.orientation(2))));
        }
    }
    if (!joints.empty()) {
        line(QStringLiteral("! 梁端独立节点（与所在节点重合，见后面的 CP/CE）"));
        for (const BeamJoint& joint : joints) {
            const Vec3& x = nodeCoords_.at(joint.node);
            for (int privateNode : joint.privateNodes) {
                line(QStringLiteral("N,%1,%2,%3,%4").arg(privateNode).arg(num(x(0)), num(x(1)), num(x(2))));
            }
        }
    }
    line(QString());
    line(QStringLiteral("! ---- 单元"));
    int currentType = 0, currentMat = 0, currentSec = 0;
    auto attributes = [&](int type, int mat, int sec) {
        if (type != currentType) line(QStringLiteral("TYPE,%1").arg(type));
        if (mat != currentMat) line(QStringLiteral("MAT,%1").arg(mat));
        if (sec != currentSec) line(QStringLiteral("SECNUM,%1").arg(sec));
        currentType = type;
        currentMat = mat;
        currentSec = sec;
    };
    {
        std::vector<const LineChain*> order;
        for (const LineChain& chain : lines_) order.push_back(&chain);
        std::stable_sort(order.begin(), order.end(), [](const LineChain* a, const LineChain* b) {
            return std::tie(a->material, a->section) < std::tie(b->material, b->section);
        });
        for (const LineChain* chain : order) {
            attributes(1, chain->material, chain->section);
            for (std::size_t i = 0; i + 1 < chain->nodes.size(); ++i) {
                line(QStringLiteral("EN,%1,%2,%3").arg(chain->firstElement + static_cast<int>(i)).arg(chain->nodes[i]).arg(chain->nodes[i + 1]));
            }
        }
    }
    {
        std::vector<const BeamRec*> order;
        for (const BeamRec& rec : beams_) order.push_back(&rec);
        std::stable_sort(order.begin(), order.end(), [](const BeamRec* a, const BeamRec* b) {
            return std::tie(a->material, a->section) < std::tie(b->material, b->section);
        });
        for (const BeamRec* rec : order) {
            attributes(2, rec->material, rec->section);
            line(QStringLiteral("EN,%1,%2,%3,%4").arg(rec->element).arg(rec->startNode).arg(rec->endNode).arg(rec->orientationNode));
        }
    }
    {
        std::vector<const MembraneRec*> order;
        for (const MembraneRec& rec : membranes_) order.push_back(&rec);
        std::stable_sort(order.begin(), order.end(), [](const MembraneRec* a, const MembraneRec* b) {
            return std::tie(a->material, a->section) < std::tie(b->material, b->section);
        });
        for (const MembraneRec* rec : order) {
            attributes(3, rec->material, rec->section);
            const auto& n = rec->element->subnodeIds;
            line(QStringLiteral("EN,%1,%2,%3,%4,%4").arg(rec->element->id).arg(n[0]).arg(n[1]).arg(n[2]));
        }
    }
    line(QString());
    if (!joints.empty()) {
        line(QStringLiteral("! ---- 梁端连接：平动耦合；转角差 = CGCS 状态下梁端相对转角之差（梁端弯矩、扭矩）"));
        static const std::array<const char*, 3> translations = {"UX", "UY", "UZ"};
        static const std::array<const char*, 3> rotations = {"ROTX", "ROTY", "ROTZ"};
        for (const BeamJoint& joint : joints) {
            for (const char* lab : translations) {
                // CP takes at most 17 nodes; HIGH appends to the set just created.
                QStringList nodes{QString::number(joint.node)};
                bool firstChunk = true;
                for (std::size_t k = 0; k <= joint.privateNodes.size(); ++k) {
                    if (k < joint.privateNodes.size()) nodes << QString::number(joint.privateNodes[k]);
                    if (nodes.size() == 17 || (k == joint.privateNodes.size() && !nodes.isEmpty())) {
                        line(QStringLiteral("CP,%1,%2,%3").arg(firstChunk ? QStringLiteral("NEXT") : QStringLiteral("HIGH")).arg(QLatin1String(lab)).arg(nodes.join(QLatin1Char(','))));
                        nodes.clear();
                        firstChunk = false;
                    }
                }
            }
            for (const auto& [privateNode, offset] : joint.rotationOffsets) {
                for (int d = 0; d < 3; ++d) {
                    line(QStringLiteral("CE,NEXT,%1,%2,%3,1,%4,%3,-1")
                             .arg(num(offset(d)))
                             .arg(privateNode)
                             .arg(QLatin1String(rotations[static_cast<std::size_t>(d)]))
                             .arg(joint.reference));
                }
            }
        }
        line(QString());
    }

    // ---- supports and loads
    if (!supports.empty()) {
        line(QStringLiteral("! ---- 支座（数值为相对当前坐标的强制位移）"));
        static const std::array<const char*, 6> labels = {"UX", "UY", "UZ", "ROTX", "ROTY", "ROTZ"};
        for (const auto& [nodeId, dofs] : supports) {
            const auto reference = rotationReference.find(nodeId);
            for (std::size_t d = 0; d < 6; ++d) {
                const int target = d >= 3 && reference != rotationReference.end() ? reference->second : nodeId;
                if (dofs[d]) line(QStringLiteral("D,%1,%2,%3").arg(target).arg(QLatin1String(labels[d])).arg(num(*dofs[d])));
            }
        }
        line(QString());
    }
    if (!groups.empty()) {
        line(QStringLiteral("! ---- 荷载组（等效节点力，按 CG_LOADn 系数叠加施加）"));
        line(QStringLiteral("FCUM,ADD"));
        for (std::size_t g = 0; g < groups.size(); ++g) {
            const QString factor = QStringLiteral("CG_LOAD%1").arg(g + 1);
            line(QStringLiteral("! 荷载组 %1：%2").arg(g + 1).arg(groups[g].group->name));
            line(QStringLiteral("*IF,%1,NE,0,THEN").arg(factor));
            static const std::array<const char*, 3> forceLabels = {"FX", "FY", "FZ"};
            static const std::array<const char*, 3> momentLabels = {"MX", "MY", "MZ"};
            for (const auto& [nodeId, f] : groups[g].force) {
                for (int d = 0; d < 3; ++d) {
                    if (f(d) != 0.0) line(QStringLiteral("F,%1,%2,%3*%4").arg(nodeId).arg(QLatin1String(forceLabels[static_cast<std::size_t>(d)])).arg(num(f(d)), factor));
                }
            }
            for (const auto& [nodeId, m] : groups[g].moment) {
                for (int d = 0; d < 3; ++d) {
                    if (m(d) != 0.0) line(QStringLiteral("F,%1,%2,%3*%4").arg(rotationReference.at(nodeId)).arg(QLatin1String(momentLabels[static_cast<std::size_t>(d)])).arg(num(m(d)), factor));
                }
            }
            line(QStringLiteral("*ENDIF"));
        }
        line(QStringLiteral("FCUM,REPL"));
        line(QString());
    }

    // ---- prestress data
    line(QStringLiteral("! ---- 预应力数据"));
    if (!lines_.empty()) {
        line(QStringLiteral("! CGL：首段单元号、段数、无应力长度 L0、系数 E、定值应力 S0；应力 = S0 + E*(L/L0-1)"));
        line(QStringLiteral("CG_NL=%1").arg(lines_.size()));
        std::vector<std::vector<double>> columns;
        columns.reserve(lines_.size());
        for (const LineChain& chain : lines_) {
            columns.push_back({static_cast<double>(chain.firstElement), static_cast<double>(chain.nodes.size() - 1),
                               chain.restLength, chain.coefficient, chain.sigma0});
        }
        writeArray(QStringLiteral("CGL"), 5, columns);
    }
    if (!membranes_.empty()) {
        line(QStringLiteral("! CGM：单元号、参考度量 G11 G12 G22、材料方向 cos sin、D11 D22 D12 G12（乘厚度）、1/厚度、定值应力 S0"));
        line(QStringLiteral("CG_NM=%1").arg(membranes_.size()));
        std::vector<std::vector<double>> columns;
        columns.reserve(membranes_.size());
        for (const MembraneRec& rec : membranes_) columns.emplace_back(rec.data.begin(), rec.data.end());
        writeArray(QStringLiteral("CGM"), 12, columns);
    }
    if (!beams_.empty()) {
        line(QStringLiteral("! CGB：单元号、无应力长度 L0、梁端转角引起的轴线伸长应变（NLGEOM 下 BEAM188 计入，CGCS 共旋梁不计，预先扣除）"));
        line(QStringLiteral("CG_NB=%1").arg(beams_.size()));
        std::vector<std::vector<double>> columns;
        columns.reserve(beams_.size());
        for (const BeamRec& rec : beams_) columns.push_back({static_cast<double>(rec.element), rec.restLength, rec.bowingStrain});
        writeArray(QStringLiteral("CGB"), 3, columns);
    }
    line(QStringLiteral("FINISH"));
    line(QString());

    // ---- form finding
    line(QStringLiteral("! ---- 找形：施加初始状态 → SOLVE → UPCOORD，直到本轮最大位移小于 CG_TOL"));
    line(QStringLiteral("*DO,CG_IT,1,CG_MAXIT"));
    line(QStringLiteral("/PREP7"));
    writePrestress();
    line(QStringLiteral("ALLSEL,ALL"));
    line(QStringLiteral("FINISH"));
    line(QStringLiteral("/SOLU"));
    line(QStringLiteral("ANTYPE,STATIC"));
    line(QStringLiteral("NLGEOM,ON"));
    line(QStringLiteral("NSUBST,20,1000,2"));
    line(QStringLiteral("AUTOTS,ON"));
    line(QStringLiteral("NEQIT,50"));
    line(QStringLiteral("LNSRCH,ON"));
    line(QStringLiteral("PRED,ON"));
    line(QStringLiteral("EQSLV,SPARSE"));
    line(QStringLiteral("OUTRES,ALL,LAST"));
    line(QStringLiteral("SOLVE"));
    line(QStringLiteral("FINISH"));
    line(QStringLiteral("/POST1"));
    line(QStringLiteral("SET,LAST"));
    line(QStringLiteral("NSORT,U,SUM"));
    line(QStringLiteral("*GET,CG_UMAX,SORT,0,MAX"));
    line(QStringLiteral("FINISH"));
    line(QStringLiteral("/PREP7"));
    line(QStringLiteral("UPCOORD,1,ON"));
    line(QStringLiteral("FINISH"));
    line(QStringLiteral("/COM,CGCS FORM-FINDING PASS %CG_IT%: MAX U = %CG_UMAX%"));
    line(QStringLiteral("*IF,CG_UMAX,GE,CG_TOL,CYCLE"));
    line(QStringLiteral("*EXIT"));
    line(QStringLiteral("*ENDDO"));
    line(QStringLiteral("/PREP7"));
    writePrestress();
    line(QStringLiteral("ALLSEL,ALL"));
    out_ << QString();

    if (text != nullptr) *text = out_.join(QStringLiteral("\r\n"));
    if (log != nullptr) {
        QStringList summary;
        summary << QStringLiteral("ANSYS APDL 导出：节点 %1，索 %2，杆 %3（LINK180 %4 段），梁 %5，膜 %6（正交异性 %7）。")
                       .arg(usedNodes.size()).arg(cables).arg(struts).arg(lineSegments).arg(beams_.size()).arg(membranes_.size()).arg(orthotropic);
        summary << QStringLiteral("找形单元（Type 0）：索/杆 %1，膜 %2；找形循环上限 %3 轮。").arg(type0Lines).arg(type0Membranes).arg(maxIterations);
        if (!beams_.empty()) {
            summary << QStringLiteral("梁端弯矩、扭矩：按%1计算梁端转角（最大 %2 rad），%3 个梁端用独立节点 + CP/CE 连接。")
                           .arg(storedState ? QStringLiteral("模型保存的平衡解") : QStringLiteral("节点转角为 0"))
                           .arg(maxEndRotation, 0, 'g', 3)
                           .arg(privateEnds);
        }
        summary << QStringLiteral("支座 %1 个节点；荷载组 %2 个（默认系数 0，即不施加）。").arg(supports.size()).arg(groups.size());
        summary << warnings_;
        *log = summary.join(QLatin1Char('\n'));
    }
    return true;
}

} // namespace

namespace gt::io {

bool AnsysApdlExportService::exportText(const GuiModel& guiModel, QString* text, QString* log) {
    Exporter exporter(guiModel);
    return exporter.run(text, log);
}

bool AnsysApdlExportService::saveGuiModel(const QString& filePath, const GuiModel& guiModel, QString* log) {
    QString text;
    if (!exportText(guiModel, &text, log)) return false;
    QSaveFile file(filePath);
    const QByteArray bytes = text.toUtf8();
    if (!file.open(QIODevice::WriteOnly) || file.write(bytes) != bytes.size() || !file.commit()) {
        if (log != nullptr) *log = QStringLiteral("无法写入 %1：%2").arg(QFileInfo(filePath).fileName(), file.errorString());
        return false;
    }
    return true;
}

} // namespace gt::io
