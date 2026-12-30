#include "export/MembraneCuttingDxfExporter.h"
#include "model/MembranePatternGeometry.h"

#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QString>
#include <QTemporaryDir>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <map>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace {

using gt::model::MembraneCuttingPatternResult;
using gt::model::MembranePatternPanel;
using gt::model::MembranePatternTriangle;
using gt::model::MembranePatternVertex;

int checks = 0;

void require(bool condition, const std::string& message) {
    ++checks;
    if (!condition) {
        throw std::runtime_error(message);
    }
}

void requireNear(double actual, double expected, double tolerance, const std::string& message) {
    require(std::abs(actual - expected) <= tolerance,
            message + " (actual " + std::to_string(actual) + ", expected " + std::to_string(expected) + ")");
}

constexpr double kPi = 3.14159265358979323846;
constexpr double kShrink = 0.99;

gt::math::Vector3 surfacePoint(double x, double y) {
    return gt::math::Vector3(x, y, 0.1 * x * y);
}

// 3D 膜面 x∈[x0, x0+2]、y∈[0, 3] 的规则网格片（0.5 m 间距），展平坐标为 3D 平面
// 坐标按 kShrink 缩小后旋转 angle、平移 offset。skipCell 为挖掉的网格单元（开孔）。
MembranePatternPanel makePanel(const QString& name,
                               double x0,
                               double angle,
                               double offsetX,
                               double offsetY,
                               std::pair<int, int> skipCell) {
    constexpr int nx = 4;
    constexpr int ny = 6;
    MembranePatternPanel panel;
    panel.name = name;
    for (int j = 0; j <= ny; ++j) {
        for (int i = 0; i <= nx; ++i) {
            const double x = x0 + 0.5 * i;
            const double y = 0.5 * j;
            MembranePatternVertex vertex;
            vertex.xyz = surfacePoint(x, y);
            const double fx = kShrink * (x - x0);
            const double fy = kShrink * y;
            vertex.x = offsetX + std::cos(angle) * fx - std::sin(angle) * fy;
            vertex.y = offsetY + std::sin(angle) * fx + std::cos(angle) * fy;
            vertex.u = x;
            vertex.v = y;
            panel.vertices.push_back(vertex);
        }
    }
    const auto index = [](int i, int j) { return j * (nx + 1) + i; };
    for (int j = 0; j < ny; ++j) {
        for (int i = 0; i < nx; ++i) {
            if (std::make_pair(i, j) == skipCell) {
                continue;
            }
            MembranePatternTriangle lower;
            lower.vertexIndices = {index(i, j), index(i + 1, j), index(i + 1, j + 1)};
            MembranePatternTriangle upper;
            upper.vertexIndices = {index(i, j), index(i + 1, j + 1), index(i, j + 1)};
            panel.triangles.push_back(lower);
            panel.triangles.push_back(upper);
        }
    }
    panel.warpAngle = angle;
    panel.warpFromMaterial = std::abs(angle) > 0.0;
    panel.area3d = 6.0;
    panel.area2d = 6.0 * kShrink * kShrink;
    panel.qualityStatus = QStringLiteral("ok");
    return panel;
}

struct DxfEntity {
    std::string type;
    std::string layer;
    std::vector<std::pair<int, std::string>> groups;
    std::vector<std::pair<double, double>> vertices; // POLYLINE
    bool closed = false;

    double number(int code, int occurrence = 0) const {
        for (const auto& [c, v] : groups) {
            if (c == code && occurrence-- == 0) {
                return std::stod(v);
            }
        }
        throw std::runtime_error("missing group " + std::to_string(code) + " in " + type);
    }
    std::string text(int code) const {
        for (const auto& [c, v] : groups) {
            if (c == code) {
                return v;
            }
        }
        return {};
    }
};

struct DxfFile {
    std::vector<std::string> layers;
    std::vector<DxfEntity> entities;
};

DxfFile readDxf(const QString& path) {
    QFile file(path);
    require(file.open(QIODevice::ReadOnly), "DXF file opens");
    const QByteArray bytes = file.readAll();
    for (char ch : bytes) {
        require(static_cast<unsigned char>(ch) < 128, "DXF is pure ASCII");
    }
    const QList<QByteArray> lines = bytes.split('\n');
    std::vector<std::pair<int, std::string>> pairs;
    for (int i = 0; i + 1 < lines.size(); i += 2) {
        const int code = lines[i].trimmed().toInt();
        std::string value = lines[i + 1].toStdString();
        if (!value.empty() && value.back() == '\r') {
            value.pop_back();
        }
        pairs.push_back({code, value});
    }
    require(!pairs.empty() && pairs.front() == std::make_pair(0, std::string("SECTION")), "DXF starts with SECTION");
    require(pairs.back() == std::make_pair(0, std::string("EOF")), "DXF ends with EOF");

    DxfFile dxf;
    bool inEntities = false;
    bool inLayerTable = false;
    DxfEntity* polyline = nullptr;
    for (std::size_t i = 0; i < pairs.size(); ++i) {
        const auto& [code, value] = pairs[i];
        if (code == 2 && value == "ENTITIES") {
            inEntities = true;
            continue;
        }
        if (code == 2 && value == "LAYER" && i > 0 && pairs[i - 1].second == "TABLE") {
            inLayerTable = true;
            continue;
        }
        if (inLayerTable) {
            if (code == 0 && value == "ENDTAB") {
                inLayerTable = false;
            } else if (code == 2) {
                dxf.layers.push_back(value);
            }
            continue;
        }
        if (!inEntities) {
            continue;
        }
        if (code == 0) {
            if (value == "ENDSEC") {
                inEntities = false;
                continue;
            }
            if (value == "VERTEX" && polyline != nullptr) {
                double x = 0.0;
                double y = 0.0;
                for (std::size_t k = i + 1; k < pairs.size() && pairs[k].first != 0; ++k) {
                    if (pairs[k].first == 10) x = std::stod(pairs[k].second);
                    if (pairs[k].first == 20) y = std::stod(pairs[k].second);
                }
                polyline->vertices.push_back({x, y});
                continue;
            }
            if (value == "SEQEND") {
                polyline = nullptr;
                continue;
            }
            DxfEntity entity;
            entity.type = value;
            for (std::size_t k = i + 1; k < pairs.size() && pairs[k].first != 0; ++k) {
                entity.groups.push_back(pairs[k]);
                if (pairs[k].first == 8) entity.layer = pairs[k].second;
                if (pairs[k].first == 70 && value == "POLYLINE") entity.closed = (std::stoi(pairs[k].second) & 1) != 0;
            }
            dxf.entities.push_back(entity);
            if (value == "POLYLINE") {
                polyline = &dxf.entities.back();
            }
        }
    }
    return dxf;
}

std::vector<const DxfEntity*> entities(const DxfFile& dxf, const std::string& type, const std::string& layer) {
    std::vector<const DxfEntity*> out;
    for (const DxfEntity& entity : dxf.entities) {
        if (entity.type == type && entity.layer == layer) {
            out.push_back(&entity);
        }
    }
    return out;
}

double polygonArea(const std::vector<std::pair<double, double>>& points) {
    double twice = 0.0;
    for (std::size_t i = 0; i < points.size(); ++i) {
        const auto& a = points[i];
        const auto& b = points[(i + 1) % points.size()];
        twice += a.first * b.second - b.first * a.second;
    }
    return 0.5 * twice;
}

// 两片共缝 x=2（3D），P001 带一个 0.5 m 方孔；P002 的展平图旋转 30° 且经向随之旋转。
MembraneCuttingPatternResult makeResult() {
    MembraneCuttingPatternResult result;
    result.seamAllowance = 0.02;
    result.panels.push_back(makePanel(QStringLiteral("P001"), 0.0, 0.0, 0.0, 0.0, {1, 2}));
    result.panels.push_back(makePanel(QStringLiteral("P002"), 2.0, 30.0 * kPi / 180.0, 5.0, 1.0, {-1, -1}));
    for (MembranePatternPanel& panel : result.panels) {
        gt::model::rebuildMembranePatternOutline(&panel);
    }
    result.axisN = gt::math::Vector3::UnitZ();
    return result;
}

void testOutlineRebuild() {
    const MembraneCuttingPatternResult result = makeResult();
    const MembranePatternPanel& holed = result.panels[0];
    require(holed.outline.size() == 20, "outer outline has every boundary node of the 4x6 grid");
    require(holed.outlineIndices.size() == holed.outline.size(), "outline indices match outline");
    require(holed.holes.size() == 1 && holed.holes[0].size() == 4, "removed cell becomes one 4-node hole");
    requireNear(gt::model::membranePatternLoopSignedArea(holed, holed.outlineIndices), 1.98 * 2.97, 1.0e-9,
                "outer loop is counter-clockwise with the flat area");
    requireNear(gt::model::membranePatternLoopSignedArea(holed, holed.holeIndices[0]), -0.495 * 0.495, 1.0e-9,
                "hole loop is clockwise");
    require(result.panels[1].holes.empty(), "panel without removed cell has no hole");
}

void testSheetExport(const QDir& dir) {
    const MembraneCuttingPatternResult result = makeResult();
    gt::exporting::MembraneCuttingDrawingOptions options;
    options.seamAllowance = 0.02;
    options.boundaryAllowance = 0.05;
    options.matchMarkSpacing = 0.75;
    options.fabricWidth = 3.0;
    options.projectName = QStringLiteral("测试工程");
    options.dateText = QStringLiteral("2026-10-01");
    const QString path = dir.filePath(QStringLiteral("sheet.dxf"));
    gt::exporting::MembraneCuttingDrawingSummary summary;
    QString error;
    require(gt::exporting::exportMembraneCuttingDxf(result, options, path, &summary, &error),
            "sheet export succeeds: " + error.toStdString());

    require(summary.seamCount == 1, "one seam between the two panels");
    // 缝 3D 长 3 m、间距 0.75 m → 4 等分 5 个站点，两侧各一组。
    require(summary.matchMarkCount == 10, "five match marks per side");
    require(summary.panels.size() == 2, "two panel summaries");
    const auto& a = summary.panels[0];
    const auto& b = summary.panels[1];
    require(a.neighbours == QStringList{QStringLiteral("P002")} && b.neighbours == QStringList{QStringLiteral("P001")},
            "neighbours point at each other");
    requireNear(a.netArea, 1.98 * 2.97 - 0.495 * 0.495, 1.0e-6, "P001 net area excludes the hole");
    // 外环：缝边 +20，其余三边 +50；孔边按膜边界向孔内 +50。
    requireNear(a.cutArea, (1.98 + 0.07) * (2.97 + 0.10) - 0.395 * 0.395, 1.0e-6, "P001 cut area");
    requireNear(b.netArea, 1.98 * 2.97, 1.0e-6, "P002 net area");
    requireNear(b.cutArea, (1.98 + 0.07) * (2.97 + 0.10), 1.0e-6, "P002 cut area");
    requireNear(b.length, 1.98, 1.0e-6, "P002 rotated back so warp is horizontal (length along warp)");
    requireNear(b.width, 2.97, 1.0e-6, "P002 width across warp");
    requireNear(b.cutWidth, 3.07, 1.0e-6, "P002 cut width includes both boundary allowances");
    require(b.exceedsFabricWidth && a.exceedsFabricWidth, "3.07 m cut width exceeds a 3.0 m roll");
    require(a.cutLineSelfIntersections == 0 && b.cutLineSelfIntersections == 0, "cut lines are simple");

    const DxfFile dxf = readDxf(path);
    for (const char* layer : {"CUT", "NET", "MARK", "TEXT", "DIM", "GRAIN", "TABLE", "KEYPLAN", "FRAME"}) {
        require(std::find(dxf.layers.begin(), dxf.layers.end(), layer) != dxf.layers.end(),
                std::string("layer table has ") + layer);
    }
    const auto netLoops = entities(dxf, "POLYLINE", "NET");
    const auto cutLoops = entities(dxf, "POLYLINE", "CUT");
    require(netLoops.size() == 3 && cutLoops.size() == 3, "two outer loops and one hole on NET and CUT");
    double netArea = 0.0;
    double cutArea = 0.0;
    for (const DxfEntity* loop : netLoops) {
        require(loop->closed, "NET polylines are closed");
        netArea += polygonArea(loop->vertices);
    }
    for (const DxfEntity* loop : cutLoops) {
        require(loop->closed, "CUT polylines are closed");
        cutArea += polygonArea(loop->vertices);
    }
    requireNear(netArea * 1.0e-6, a.netArea + b.netArea, 1.0e-6, "NET geometry is 1:1 in mm");
    requireNear(cutArea * 1.0e-6, a.cutArea + b.cutArea, 1.0e-6, "CUT geometry is 1:1 in mm");

    const auto marks = entities(dxf, "LINE", "MARK");
    require(marks.size() == 10, "ten MARK ticks");
    for (const DxfEntity* mark : marks) {
        const double length = std::hypot(mark->number(11) - mark->number(10), mark->number(21) - mark->number(20));
        requireNear(length, 20.0, 1.0e-6, "match mark spans the 20 mm seam allowance");
    }
    std::map<std::string, int> markLabels;
    for (const DxfEntity* text : entities(dxf, "TEXT", "TEXT")) {
        const std::string value = text->text(1);
        if (value.rfind("S01-", 0) == 0) {
            ++markLabels[value];
        }
    }
    require(markLabels.size() == 5, "five distinct mark labels");
    for (const auto& [label, count] : markLabels) {
        require(count == 2, "mark " + label + " appears on both panels");
    }
    bool projectInTitle = false;
    for (const DxfEntity* text : entities(dxf, "TEXT", "FRAME")) {
        projectInTitle = projectInTitle || text->text(1) == "\\U+6D4B\\U+8BD5\\U+5DE5\\U+7A0B";
    }
    require(projectInTitle, "Chinese project name is written as \\U+ escapes in the title block");
}

void testPanelFiles(const QDir& dir) {
    const MembraneCuttingPatternResult result = makeResult();
    gt::exporting::MembraneCuttingDrawingOptions options;
    options.seamAllowance = 0.02;
    options.boundaryAllowance = 0.05;
    options.matchMarkSpacing = 0.75;
    QStringList files;
    QString error;
    require(gt::exporting::exportMembraneCuttingPanelDxfs(result, options, dir.filePath(QStringLiteral("panels")),
                                                          QStringLiteral("job"), &files, &error),
            "per-panel export succeeds: " + error.toStdString());
    require(files.size() == 2 && QFileInfo(files[0]).fileName() == QStringLiteral("job_P001.dxf"),
            "one file per panel named after the panel");

    // 局部坐标原点为净尺寸外包矩形左下角：P001 的缝在 x=1980，P002（转回经向水平后）
    // 的缝在 x=0；两侧同号标记的 y 必须相同（对应同一材料点）。
    std::map<std::string, std::vector<double>> labelY;
    for (int f = 0; f < 2; ++f) {
        const DxfFile dxf = readDxf(files[f]);
        const double seamX = f == 0 ? 1980.0 : 0.0;
        const auto marks = entities(dxf, "LINE", "MARK");
        require(marks.size() == 5, "five marks per panel file");
        for (const DxfEntity* mark : marks) {
            requireNear(mark->number(10), seamX, 1.0e-6, "mark starts on the seam net line");
        }
        for (const DxfEntity* text : entities(dxf, "TEXT", "TEXT")) {
            const std::string value = text->text(1);
            if (value.rfind("S01-", 0) == 0) {
                labelY[value].push_back(text->number(21));
            }
        }
    }
    require(labelY.size() == 5, "five labels across both files");
    for (const auto& [label, ys] : labelY) {
        require(ys.size() == 2, label + " present in both panel files");
        requireNear(ys[0], ys[1], 1.0e-6, label + " sits at the same station on both panels");
    }
    requireNear(labelY["S01-2"][0], 0.5 * 2970.0, 1.0e-6, "middle mark at half the seam");
}

void testWarpDimensionsAndWidthGate(const QDir& dir) {
    auto result = makeResult();
    gt::exporting::MembraneCuttingDrawingOptions options;
    options.alignWarpHorizontal = false;
    options.fabricWidth = 3.3;
    gt::exporting::MembraneCuttingDrawingSummary preflight;
    QString error;
    require(gt::exporting::preflightMembraneCuttingDxf(result, options, true, &preflight, &error),
            "rotated panel fits a 3.3 m roll");
    require(preflight.warnings.isEmpty() && preflight.panels.size() == 2, "no false width warning");
    const auto& b = preflight.panels[1];
    requireNear(b.length, 1.98, 1.0e-6, "warp length independent of drawing angle");
    requireNear(b.width, 2.97, 1.0e-6, "weft width independent of drawing angle");
    requireNear(b.cutWidth, 3.07, 1.0e-6, "weft cut width independent of drawing angle");
    gt::exporting::MembraneCuttingDrawingSummary exported;
    const QString path = dir.filePath(QStringLiteral("rotated.dxf"));
    require(gt::exporting::exportMembraneCuttingDxf(result, options, path, &exported, &error), "rotated sheet exported");
    require(exported.warnings == preflight.warnings && exported.matchMarkCount == preflight.matchMarkCount
                && exported.panels[1].corners == preflight.panels[1].corners,
            "sheet summary agrees with preflight");
    const auto drawing = readDxf(path);
    const auto loops = entities(drawing, "POLYLINE", "CUT");
    require(loops.size() == 3 && !loops.back()->vertices.empty(), "rotated CUT geometry is present");
    const auto& points = loops.back()->vertices;
    auto range = std::minmax_element(points.begin(), points.end(), [](auto a, auto b) { return a.second < b.second; });
    requireNear(range.second->second - range.first->second, 2050.0 * 0.5 + 3070.0 * std::cos(kPi / 6.0),
                0.001, "sheet keeps the requested rotation");
    options.fabricWidth = 3.0;
    require(!gt::exporting::preflightMembraneCuttingDxf(result, options, true, nullptr, &error)
                && error.contains(QStringLiteral("P002")), "CNC preflight catches overwidth before writing");
    const QString target = dir.filePath(QStringLiteral("too-wide"));
    require(!gt::exporting::exportMembraneCuttingPanelDxfs(result, options, target, QStringLiteral("job"), nullptr, &error)
                && !QDir(target).exists(), "no CNC file created when too wide");
}

void testInvalidContours(const QDir& dir) {
    gt::exporting::MembraneCuttingDrawingOptions options;
    QString error;
    auto result = makeResult();
    const QString sheet = dir.filePath(QStringLiteral("preserved.dxf"));
    const QString directory = dir.filePath(QStringLiteral("never-written"));
    QFile existing(sheet);
    require(existing.open(QIODevice::WriteOnly) && existing.write("original") == 8, "seed previous drawing");
    existing.close();
    const auto reject = [&](const QString& detail) {
        require(!gt::exporting::preflightMembraneCuttingDxf(result, options, false, nullptr, &error)
                    && error.contains(detail), "preflight identifies " + detail.toStdString());
        require(!gt::exporting::exportMembraneCuttingDxf(result, options, sheet, nullptr, &error),
                "reject invalid sheet before saving");
        require(!gt::exporting::exportMembraneCuttingPanelDxfs(result, options, directory, QStringLiteral("job"),
                                                               nullptr, &error), "reject entire CNC batch");
        require(!QDir(directory).exists(), "does not write good panels before checking the last one");
    };
    options.boundaryAllowance = 0.30; // 495 mm 方孔两边各放 300 mm，不得出现 105 mm 假孔。
    reject(QStringLiteral("孔 1"));
    options.boundaryAllowance = 0.2475;
    reject(QStringLiteral("孔 1"));
    options.boundaryAllowance = 0.05;
    result.panels[1].flippedTriangleCount = 1;
    reject(QStringLiteral("翻转"));
    result = makeResult();
    std::swap(result.panels[1].triangles[0].vertexIndices[0], result.panels[1].triangles[0].vertexIndices[1]);
    reject(QStringLiteral("翻转"));
    result = makeResult();
    result.panels[1].boundarySelfIntersectionCount = 1;
    reject(QStringLiteral("自交"));
    result = makeResult();
    std::swap(result.panels[1].outlineIndices[0], result.panels[1].outlineIndices[8]);
    reject(QStringLiteral("自交"));
    result = makeResult();
    result.panels[0].holeIndices.front()[0] = -1;
    reject(QStringLiteral("孔洞"));
    result = makeResult();
    result.panels[0].holeIndices.push_back(result.panels[0].holeIndices.front());
    reject(QStringLiteral("孔 2"));
    result = makeResult();
    result.panels[0].holeIndices[0] = {0, 1, 6, 5};
    reject(QStringLiteral("外轮廓"));
    result = makeResult();
    result.panels.push_back(result.panels.front());
    reject(QStringLiteral("共用"));
    result = makeResult();
    result.panels[1].vertices[0].x = std::numeric_limits<double>::quiet_NaN();
    reject(QStringLiteral("坐标"));
    result = makeResult();
    options.seamAllowance = -0.01;
    reject(QStringLiteral("外放量"));
    require(existing.open(QIODevice::ReadOnly) && existing.readAll() == "original",
            "invalid batch never truncates a previous drawing");
}

void testUncompensatedAndConflictingPanels(const QDir& dir) {
    auto result = makeResult();
    result.panels[0].hasStressTarget = false;
    result.panels[0].qualityStatus = QStringLiteral("NO_STRESS_TARGET");
    gt::exporting::MembraneCuttingDrawingOptions options;
    gt::exporting::MembraneCuttingDrawingSummary summary;
    QString error;
    const QString path = dir.filePath(QStringLiteral("mixed.dxf"));
    require(gt::exporting::exportMembraneCuttingDxf(result, options, path, &summary, &error), "mixed drawing exported");
    require(summary.warnings.size() == 1 && summary.warnings.front().contains(QStringLiteral("P001")),
            "geometry-only panel identified");
    QFile file(path);
    require(file.open(QIODevice::ReadOnly), "mixed drawing readable");
    const auto data = file.readAll();
    require(data.contains("\\U+4EC5\\U+51E0\\U+4F55\\U+5C55\\U+5E73"), "table identifies geometry-only panel");
    require(!data.contains("\\U+5DF2\\U+6309\\U+8BBE\\U+8BA1\\U+9884\\U+5F20\\U+529B"),
            "no blanket claim that all panels were compensated");
    QStringList individual;
    require(gt::exporting::exportMembraneCuttingPanelDxfs(result, options, dir.filePath(QStringLiteral("mixed")),
                                                         QStringLiteral("job"), &individual, &error)
                && individual.size() == 2, "uncompensated panels explicitly labeled in per-panel drawings");
    QFile flatPanel(individual[0]);
    require(flatPanel.open(QIODevice::ReadOnly)
                && flatPanel.readAll().contains("\\U+4EC5\\U+51E0\\U+4F55\\U+5C55\\U+5E73"),
            "individual drawing identifies geometry-only panel");
    result.panels[1].qualityStatus = QStringLiteral("STRESS_CONFLICT");
    require(gt::exporting::preflightMembraneCuttingDxf(result, options, false, &summary, &error)
                && summary.warnings.size() == 2, "sheet can be reviewed with notices");
    require(!gt::exporting::preflightMembraneCuttingDxf(result, options, true, nullptr, &error)
                && error.contains(QStringLiteral("P002")), "CNC requires reviewed stress targets");
    result.panels[1].qualityStatus = QStringLiteral("OK");
    result.panels[1].invalidStressTargetCount = 1;
    require(!gt::exporting::preflightMembraneCuttingDxf(result, options, true, nullptr, &error),
            "invalid stress targets cannot pass as OK");
}

void testCoincidentIndependentEdges(const QDir&) {
    auto result = makeResult();
    std::uint64_t key = 0;
    for (auto& panel : result.panels) {
        for (auto& v : panel.vertices) {
            v.anchorKey = ++key;
        }
    }
    gt::exporting::MembraneCuttingDrawingSummary summary;
    QString error;
    require(gt::exporting::preflightMembraneCuttingDxf(result, {}, false, &summary, &error),
            "independent panels preflight");
    require(summary.seamCount == 0 && summary.matchMarkCount == 0,
            "coincident 3D coordinates alone do not join distinct mesh anchors");
    requireNear(summary.panels[1].cutArea, 2.08 * 3.07, 1.0e-6, "independent edge uses boundary allowance");
}

} // namespace

int main() {
    QTemporaryDir temp;
    if (!temp.isValid()) {
        std::cerr << "cannot create temp dir\n";
        return 1;
    }
    const QDir dir(temp.path());
    int failures = 0;
    const std::vector<std::pair<const char*, void (*)(const QDir&)>> cases = {
        {"outline rebuild", [](const QDir&) { testOutlineRebuild(); }},
        {"sheet export", testSheetExport},
        {"per-panel files", testPanelFiles},
        {"warp dimensions and width gate", testWarpDimensionsAndWidthGate},
        {"invalid contours", testInvalidContours},
        {"uncompensated and conflicting panels", testUncompensatedAndConflictingPanels},
        {"coincident independent edges", testCoincidentIndependentEdges},
    };
    for (const auto& [name, test] : cases) {
        try {
            test(dir);
            std::cout << "[PASS] " << name << '\n';
        } catch (const std::exception& error) {
            ++failures;
            std::cout << "[FAIL] " << name << ": " << error.what() << '\n';
        }
    }
    std::cout << checks << " checks, " << failures << " failed cases\n";
    return failures == 0 ? 0 : 1;
}
