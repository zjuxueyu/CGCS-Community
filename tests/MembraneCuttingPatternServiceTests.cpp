#include "analysis/MembraneMaterial.h"
#include "model/GuiModel.h"
#include "model/MembraneCuttingPatternService.h"
#include "templates/InflatableCapsuleTemplateService.h"

#include <QJsonObject>
#include <QString>

#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <iostream>
#include <map>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace {

using gt::math::Vector3;
using gt::model::GuiModel;
using gt::model::MembraneCuttingPatternOptions;
using gt::model::MembraneCuttingPatternResult;
using gt::model::MembraneCuttingPatternService;

int checks = 0;

void require(bool condition, const std::string& message) {
    ++checks;
    if (!condition) {
        throw std::runtime_error(message);
    }
}

std::string utf8(const QString& text) {
    return text.toUtf8().toStdString();
}

std::vector<int> membraneIds(const GuiModel& model) {
    std::vector<int> ids;
    for (const auto& element : model.elements()) {
        if (gt::model::isMembraneElement(element)) {
            ids.push_back(element.id);
        }
    }
    return ids;
}

int subnodeOf(GuiModel& model, int nodeId) {
    return model.findGeneralizedNode(nodeId)->subnodes.front().id;
}

enum class HyparMaterial { Orthotropic, IsotropicAnisotropicStress, ZeroPrestress };

struct HyparSpec {
    int grid = 24;
    double length = 12.0;
    double sag = 2.4;
    double stiffnessScale = 1.0;
    HyparMaterial material = HyparMaterial::Orthotropic;
    bool flipEveryOtherTriangle = false;
};

// 四点马鞍（双曲抛物面）。Orthotropic：经向沿全局 X，3 kN/m 等双轴预张力；
// IsotropicAnisotropicStress：type-1 各向同性，全局 Nx=4、Ny=2 kN/m，按单元自身
// 第一条边框架反求参考度量（物理状态与绕向无关）；ZeroPrestress：无预张力。
GuiModel makeHypar(const HyparSpec& spec) {
    GuiModel model;
    const int n = spec.grid;
    std::vector<int> sub((n + 1) * (n + 1));
    std::vector<Vector3> pos(sub.size());
    for (int j = 0; j <= n; ++j) {
        for (int i = 0; i <= n; ++i) {
            const double s = static_cast<double>(i) / n;
            const double t = static_cast<double>(j) / n;
            const Vector3 p(spec.length * s, spec.length * t, spec.sag * (2.0 * s - 1.0) * (2.0 * t - 1.0));
            const int k = j * (n + 1) + i;
            sub[static_cast<std::size_t>(k)] =
                subnodeOf(model, model.addSingleNodePrecise(QStringLiteral("N%1").arg(k), p));
            pos[static_cast<std::size_t>(k)] = p;
        }
    }
    const double thickness = 0.001;
    const double modulus = 1.2e9 * spec.stiffnessScale;
    const double nu = 0.3;
    int triangleCounter = 0;
    const auto addTriangle = [&](int a, int b, int c) {
        if (spec.flipEveryOtherTriangle && (triangleCounter++ % 2 == 1)) {
            std::swap(b, c);
        }
        const Vector3& pa = pos[static_cast<std::size_t>(a)];
        const Vector3& pb = pos[static_cast<std::size_t>(b)];
        const Vector3& pc = pos[static_cast<std::size_t>(c)];
        const std::vector<int> nodes = {sub[static_cast<std::size_t>(a)], sub[static_cast<std::size_t>(b)],
                                        sub[static_cast<std::size_t>(c)]};
        if (spec.material == HyparMaterial::IsotropicAnisotropicStress) {
            const Vector3 u = (pb - pa).normalized();
            const Vector3 normal = (pb - pa).cross(pc - pa).normalized();
            const Vector3 v = normal.cross(u);
            const auto stress = [](const Vector3& p, const Vector3& q) {
                return 4000.0 * p.x() * q.x() + 2000.0 * p.y() * q.y();
            };
            std::array<double, 3> metric{};
            gt::analysis::computeOrthotropicReferenceMetricFromTargetStress(
                pa, pb, pc, stress(u, u), stress(v, v), stress(u, v), modulus, modulus,
                modulus / (2.0 * (1.0 + nu)), nu, thickness, 0.0, &metric);
            model.addMembraneElement(QStringLiteral("M"), nodes, 1, modulus * thickness, 3000.0, nu, metric, 0.0,
                                     modulus, thickness, 0.0);
            return;
        }
        const double force = spec.material == HyparMaterial::ZeroPrestress ? 0.0 : 3000.0;
        const int id = model.addMembraneElement(QStringLiteral("M"), nodes, 0, modulus * thickness, force, nu,
                                                {0.0, 0.0, 0.0}, 0.0, modulus, thickness, 0.0);
        if (spec.material == HyparMaterial::Orthotropic) {
            const Vector3 e1 = pb - pa;
            const Vector3 normal = e1.cross(pc - pa).normalized();
            const Vector3 u = e1.normalized();
            const Vector3 v = normal.cross(u);
            const Vector3 warp = Vector3::UnitX() - normal * normal.dot(Vector3::UnitX());
            model.updateMembraneMaterialModel(id, QStringLiteral("orthotropic"), 1.4e9 * spec.stiffnessScale,
                                              0.9e9 * spec.stiffnessScale, 0.05e9 * spec.stiffnessScale, 0.3,
                                              std::atan2(warp.dot(v), warp.dot(u)));
        }
    };
    for (int j = 0; j < n; ++j) {
        for (int i = 0; i < n; ++i) {
            const int a = j * (n + 1) + i;
            const int b = a + 1;
            const int c = a + n + 2;
            const int d = a + n + 1;
            if ((i + j) % 2 == 0) {
                addTriangle(a, b, c);
                addTriangle(a, c, d);
            } else {
                addTriangle(a, b, d);
                addTriangle(b, c, d);
            }
        }
    }
    return model;
}

MembraneCuttingPatternResult cut(const GuiModel& model, double stripWidth, QString* errorOut = nullptr,
                                 bool expectSuccess = true) {
    const std::vector<int> ids = membraneIds(model);
    MembraneCuttingPatternOptions options = MembraneCuttingPatternService::estimateDefaultOptions(model, ids).options;
    options.stripWidth = stripWidth;
    MembraneCuttingPatternResult result;
    QString error;
    const bool ok = MembraneCuttingPatternService::build(model, ids, options, &result, &error);
    if (errorOut != nullptr) {
        *errorOut = error;
    }
    if (expectSuccess) {
        require(ok, "cutting succeeds: " + utf8(error));
    } else {
        require(!ok, "cutting is expected to fail");
    }
    return result;
}

// 面积加权的全张量相对误差 |N - N_t| / |N_t|。
double tensorErrorRms(const gt::model::MembranePatternPanel& panel) {
    double sum = 0.0;
    double weight = 0.0;
    for (const auto& triangle : panel.triangles) {
        const double targetNorm = std::sqrt(triangle.targetN1 * triangle.targetN1 + triangle.targetN2 * triangle.targetN2
                                            + 2.0 * triangle.targetN12 * triangle.targetN12);
        if (!(targetNorm > 0.0)) {
            continue;
        }
        const double d1 = triangle.actualN1 - triangle.targetN1;
        const double d2 = triangle.actualN2 - triangle.targetN2;
        const double d12 = triangle.actualN12 - triangle.targetN12;
        const double relative = std::sqrt(d1 * d1 + d2 * d2 + 2.0 * d12 * d12) / targetNorm;
        sum += relative * relative;
        weight += 1.0;
    }
    return weight > 0.0 ? std::sqrt(sum / weight) : 0.0;
}

bool anyWarningContains(const MembraneCuttingPatternResult& result, const QString& text) {
    return std::any_of(result.warnings.begin(), result.warnings.end(),
                       [&text](const QString& warning) { return warning.contains(text); });
}

void testWindingIndependence() {
    HyparSpec spec;
    spec.material = HyparMaterial::IsotropicAnisotropicStress;
    spec.stiffnessScale = 0.1;
    const MembraneCuttingPatternResult consistent = cut(makeHypar(spec), 2.5);
    spec.flipEveryOtherTriangle = true;
    const MembraneCuttingPatternResult mixed = cut(makeHypar(spec), 2.5);
    require(consistent.panels.size() == mixed.panels.size(), "same panel count regardless of winding");
    for (std::size_t p = 0; p < consistent.panels.size(); ++p) {
        const double a = tensorErrorRms(consistent.panels[p]);
        const double b = tensorErrorRms(mixed.panels[p]);
        require(a < 0.10, "anisotropic target is met with consistent winding (" + std::to_string(a) + ")");
        require(std::abs(a - b) < 0.02,
                "mixed winding gives the same stress error (" + std::to_string(a) + " vs " + std::to_string(b) + ")");
        require(std::abs(consistent.panels[p].stressErrorRms - tensorErrorRms(consistent.panels[p])) < 0.03,
                "reported stress error is the tensor error");
    }
}

void testQualityLabels() {
    // 刚性膜 + 2.5 m 条宽：展平应变与预张力应变同量级，张量误差 ~15%，不能评 OK。
    HyparSpec stiff;
    const MembraneCuttingPatternResult stiffResult = cut(makeHypar(stiff), 2.5);
    for (const auto& panel : stiffResult.panels) {
        require(panel.stressErrorRms > 0.10, "stiff strips report a realistic stress error");
        require(panel.qualityStatus != QStringLiteral("OK"), "stiff strips are not labelled OK");
    }
    // 软材料补偿 ~4% 面积、应力误差 ~1%：应评 OK（面积比偏离 1 是补偿本身）。
    HyparSpec soft;
    soft.stiffnessScale = 0.1;
    const MembraneCuttingPatternResult softResult = cut(makeHypar(soft), 2.5);
    for (const auto& panel : softResult.panels) {
        require(panel.areaRatio < 0.97, "soft material is visibly compensated");
        require(panel.qualityStatus == QStringLiteral("OK"),
                "well-compensated panel is OK, got " + utf8(panel.qualityStatus));
    }
}

void testZeroPrestress() {
    HyparSpec spec;
    spec.material = HyparMaterial::ZeroPrestress;
    const MembraneCuttingPatternResult result = cut(makeHypar(spec), 2.5);
    require(anyWarningContains(result, QStringLiteral("没有预张力目标")), "zero prestress is reported");
    for (const auto& panel : result.panels) {
        require(!panel.hasStressTarget, "panel knows it has no stress target");
        require(panel.qualityStatus == QStringLiteral("NO_STRESS_TARGET"), "status NO_STRESS_TARGET");
        require(std::isfinite(panel.stressErrorRms) && panel.stressErrorRms == 0.0, "no astronomical stress errors");
    }
}

void testHalfCapsuleShortcut() {
    GuiModel model;
    QJsonObject parameters;
    parameters.insert(QStringLiteral("targetMeshLength"), 0.6);
    const auto created = gt::templates::createInflatableCapsule(
        model, gt::templates::inflatableCapsuleTemplateOptionsFromJson(parameters));
    require(created.ok, "half capsule template builds");
    const MembraneCuttingPatternResult result = cut(model, 2.0);
    std::size_t total = 0;
    std::size_t largest = 0;
    for (const auto& panel : result.panels) {
        total += panel.triangles.size();
        largest = std::max(largest, panel.triangles.size());
    }
    require(result.panels.size() >= 3, "half capsule is cut into strips");
    require(static_cast<double>(largest) < 0.6 * static_cast<double>(total),
            "no panel swallows the membrane (largest " + std::to_string(largest) + " of " + std::to_string(total) + ")");
    require(anyWarningContains(result, QStringLiteral("抄了近路")), "geodesic shortcut is reported");
}

void testClosedCushion() {
    GuiModel model;
    const int n = 12;
    const double length = 4.0;
    const double rise = 0.4;
    const auto height = [&](double x, double y) {
        return rise * (1.0 - std::pow(2.0 * x / length, 2)) * (1.0 - std::pow(2.0 * y / length, 2));
    };
    std::vector<int> top((n + 1) * (n + 1));
    std::vector<int> bottom(top.size());
    for (int j = 0; j <= n; ++j) {
        for (int i = 0; i <= n; ++i) {
            const double x = -0.5 * length + length * i / n;
            const double y = -0.5 * length + length * j / n;
            const std::size_t k = static_cast<std::size_t>(j * (n + 1) + i);
            top[k] = subnodeOf(model, model.addSingleNodePrecise(QStringLiteral("T"), Vector3(x, y, height(x, y))));
            const bool rim = i == 0 || j == 0 || i == n || j == n;
            bottom[k] = rim ? top[k]
                            : subnodeOf(model, model.addSingleNodePrecise(QStringLiteral("B"),
                                                                          Vector3(x, y, -height(x, y))));
        }
    }
    for (int j = 0; j < n; ++j) {
        for (int i = 0; i < n; ++i) {
            const std::size_t a = static_cast<std::size_t>(j * (n + 1) + i);
            const std::size_t b = a + 1;
            const std::size_t c = a + static_cast<std::size_t>(n) + 2;
            const std::size_t d = a + static_cast<std::size_t>(n) + 1;
            // 交替对角线：角部格子不出现三点全在边缘（上下层重合）的三角形。
            const std::array<std::array<std::size_t, 3>, 2> cell =
                (i + j) % 2 == 0 ? std::array<std::array<std::size_t, 3>, 2>{{{a, b, c}, {a, c, d}}}
                                 : std::array<std::array<std::size_t, 3>, 2>{{{a, b, d}, {b, c, d}}};
            for (const auto& tri : std::vector<std::array<int, 3>>{{top[cell[0][0]], top[cell[0][1]], top[cell[0][2]]},
                                                                   {top[cell[1][0]], top[cell[1][1]], top[cell[1][2]]},
                                                                   {bottom[cell[0][0]], bottom[cell[0][2]], bottom[cell[0][1]]},
                                                                   {bottom[cell[1][0]], bottom[cell[1][2]], bottom[cell[1][1]]}}) {
                model.addMembraneElement(QStringLiteral("M"), {tri[0], tri[1], tri[2]}, 0, 2.0e5, 1000.0, 0.4,
                                         {0.0, 0.0, 0.0}, 0.0, 8.0e8, 0.00025, 0.0);
            }
        }
    }
    {
        std::map<std::pair<int, int>, int> edgeUse;
        int elements = 0;
        for (const auto& element : model.elements()) {
            if (!gt::model::isMembraneElement(element)) continue;
            ++elements;
            for (std::size_t k = 0; k < 3; ++k) {
                int a = element.subnodeIds[k], b = element.subnodeIds[(k + 1) % 3];
                if (a > b) std::swap(a, b);
                ++edgeUse[{a, b}];
            }
        }
        int free = 0, multi = 0;
        for (const auto& e : edgeUse) { if (e.second == 1) ++free; if (e.second > 2) ++multi; }
        require(elements == 4 * n * n && free == 0 && multi == 0, "cushion fixture is closed and manifold");
    }
    QString error;
    cut(model, 1.0, &error, false);
    require(error.contains(QStringLiteral("闭合曲面")), "closed cushion gets an actionable message: " + utf8(error));
}

void testCoarseMeshGuard() {
    HyparSpec spec;
    spec.grid = 4; // 3 m 网格
    const GuiModel model = makeHypar(spec);
    QString error;
    cut(model, 2.0, &error, false);
    require(error.contains(QStringLiteral("条宽")), "narrow strip on coarse mesh is rejected: " + utf8(error));

    const std::vector<int> ids = membraneIds(model);
    const auto estimate = MembraneCuttingPatternService::estimateDefaultOptions(model, ids, 2.0);
    require(estimate.meanEdgeLength > 2.5, "mean edge length is measured");
    require(estimate.options.stripWidth >= 2.9 * estimate.meanEdgeLength, "default strip width follows the mesh");

    std::vector<gt::model::MembraneCuttingManualLineSeed> seeds;
    MembraneCuttingPatternOptions options = estimate.options;
    options.stripWidth = 2.0;
    QString seedError;
    require(!MembraneCuttingPatternService::materializeAutoCutLineSeeds(model, ids, options, &seeds, &seedError),
            "GUI auto cut lines are refused too");
    require(seedError.contains(QStringLiteral("条宽")), "GUI path explains the strip width");
}

void testBaselineHypar() {
    const MembraneCuttingPatternResult result = cut(makeHypar(HyparSpec{}), 2.5);
    require(result.panels.size() == 5, "12 m hypar with 2.5 m strips gives 5 panels");
    require(!anyWarningContains(result, QStringLiteral("抄了近路")), "no false shortcut on a smooth saddle");
    for (const auto& panel : result.panels) {
        require(panel.outline.size() >= 4, "outline is populated");
        require(panel.warpFromMaterial, "orthotropic warp direction is picked up");
    }
}

} // namespace

int main() {
    int failures = 0;
    const std::vector<std::pair<const char*, std::function<void()>>> cases = {
        {"winding independence", testWindingIndependence},
        {"quality labels", testQualityLabels},
        {"zero prestress", testZeroPrestress},
        {"half capsule shortcut", testHalfCapsuleShortcut},
        {"closed cushion", testClosedCushion},
        {"coarse mesh guard", testCoarseMeshGuard},
        {"baseline hypar", testBaselineHypar},
    };
    for (const auto& [name, test] : cases) {
        try {
            test();
            std::cout << "[PASS] " << name << std::endl;
        } catch (const std::exception& error) {
            ++failures;
            std::cout << "[FAIL] " << name << ": " << error.what() << std::endl;
        }
    }
    std::cout << checks << " checks, " << failures << " failed cases" << std::endl;
    return failures == 0 ? 0 : 1;
}
