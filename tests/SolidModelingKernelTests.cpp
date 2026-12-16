// 三维实体建模内核与形状库的回归测试（不依赖 MainWindow）。
// 构建：python tests/run_solid_modeling_kernel_tests.py
#include <QCoreApplication>
#include <QString>
#include <QVector3D>
#include <cmath>
#include <cstdio>
#include <map>
#include <numbers>

#include "modelling/ShapeLibraryService.h"
#include "modelling/SolidModelingKernel.h"
#include "rendering/MeshShading.h"

namespace solid = gt::modelling::solid;

namespace {

int failures = 0;

void check(bool condition, const char* label) {
    std::printf("[%s] %s\n", condition ? "PASS" : "FAIL", label);
    if (!condition) {
        ++failures;
    }
}

bool near(double value, double expected, double relative) {
    return std::abs(value - expected) <= relative * std::max(1.0, std::abs(expected));
}

double meshSignedVolume(const std::vector<QVector3D>& vertices, const std::vector<std::array<int, 3>>& faces) {
    double volume = 0.0;
    for (const auto& face : faces) {
        const QVector3D& a = vertices[static_cast<std::size_t>(face[0])];
        const QVector3D& b = vertices[static_cast<std::size_t>(face[1])];
        const QVector3D& c = vertices[static_cast<std::size_t>(face[2])];
        volume += static_cast<double>(QVector3D::dotProduct(a, QVector3D::crossProduct(b, c))) / 6.0;
    }
    return volume;
}

// 闭合流形：每条无向边恰被两个三角形共用，且两次方向相反。
bool isClosedOrientedManifold(const std::vector<std::array<int, 3>>& faces) {
    std::map<std::pair<int, int>, int> directed;
    for (const auto& face : faces) {
        for (int k = 0; k < 3; ++k) {
            ++directed[{face[static_cast<std::size_t>(k)], face[static_cast<std::size_t>((k + 1) % 3)]}];
        }
    }
    for (const auto& [edge, count] : directed) {
        if (count != 1) {
            return false;
        }
        const auto reverse = directed.find({edge.second, edge.first});
        if (reverse == directed.end() || reverse->second != 1) {
            return false;
        }
    }
    return true;
}

void checkSolid(const solid::Result& result, double expectedVolume, double tolerance, const char* label) {
    if (!result.ok()) {
        std::printf("  %s error: %s\n", label, qPrintable(result.error));
        check(false, label);
        return;
    }
    const solid::Properties props = solid::properties(result.shape);
    const solid::Tessellation mesh = solid::tessellate(result.shape, 0.001, 8.0);
    const double meshVolume = meshSignedVolume(mesh.vertices, mesh.faces);
    std::printf("  %s: volume=%.6f expected=%.6f mesh=%.6f faces=%zu edges=%zu\n",
                label, props.volume, expectedVolume, meshVolume, mesh.faces.size(), mesh.edgePolylines.size());
    check(result.shape.kind() == solid::ShapeKind::Solid, (QByteArray(label) + " is solid").constData());
    if (expectedVolume > 0.0) {
        check(near(props.volume, expectedVolume, tolerance), (QByteArray(label) + " volume").constData());
    }
    check(meshVolume > 0.0 && near(meshVolume, props.volume, 0.03), (QByteArray(label) + " mesh outward & closed volume").constData());
    check(isClosedOrientedManifold(mesh.faces), (QByteArray(label) + " mesh closed manifold").constData());
}

void testLibrary() {
    using namespace gt::modelling;
    struct Case {
        const char* key;
        std::vector<double> params;
        double expectedVolume;
        double tolerance;
    };
    const double pi = std::numbers::pi;
    const std::vector<Case> cases = {
        {"torus", {0, 0, 0, 3.0, 0.5, 48, 24}, 2.0 * pi * pi * 3.0 * 0.25, 0.03},
        {"tube", {0, 0, 0, 1.0, 0.8, 3.0, 64}, pi * (1.0 - 0.64) * 3.0, 0.01},
        {"tube", {0, 0, 0, 1.0, 0.0, 3.0, 64}, pi * 3.0, 0.01},
        {"wedge", {0, 0, 0, 2.0, 1.5, 1.0}, 0.5 * 2.0 * 1.5 * 1.0, 1e-6},
        {"ellipsoid", {0, 0, 0, 2.0, 1.5, 1.0, 24, 48}, 4.0 / 3.0 * pi * 2.0 * 1.5 * 1.0, 0.02},
        {"hemisphere", {0, 0, 0, 2.0, 16, 48}, 2.0 / 3.0 * pi * 8.0, 0.02},
        {"capsule", {0, 0, 0, 0.5, 2.0, 16, 48}, pi * 0.25 * 2.0 + 4.0 / 3.0 * pi * 0.125, 0.02},
        {"polyhedron", {0, 0, 0, 4, 1.0}, 8.0 / (9.0 * std::sqrt(3.0)), 1e-4},
        {"polyhedron", {0, 0, 0, 6, 1.0}, std::pow(2.0 / std::sqrt(3.0), 3), 1e-4},
        {"polyhedron", {0, 0, 0, 8, 1.0}, 4.0 / 3.0, 1e-4},
        {"polyhedron", {0, 0, 0, 12, 1.0}, 2.785163863, 1e-4},
        {"polyhedron", {0, 0, 0, 20, 1.0}, 2.536150710, 1e-4},
    };
    for (const Case& item : cases) {
        MeshSolid shape;
        QString error;
        const bool ok = buildLibraryShape(QString::fromLatin1(item.key), item.params, QVector3D(1.0f, -2.0f, 0.5f), &shape, &error);
        const double volume = ok ? meshSignedVolume(shape.vertices, shape.faces) : 0.0;
        const QByteArray label = QByteArray("library ") + item.key + " " + QByteArray::number(item.params[3]);
        std::printf("  %s: volume=%.6f expected=%.6f faces=%zu anchors=%zu %s\n", label.constData(), volume,
                    item.expectedVolume, shape.faces.size(), shape.anchors.size(), qPrintable(error));
        check(ok && near(volume, item.expectedVolume, item.tolerance), (label + " volume/orientation").constData());
        check(ok && isClosedOrientedManifold(shape.faces), (label + " closed manifold").constData());
    }
    MeshSolid icosahedron;
    buildLibraryShape(QStringLiteral("polyhedron"), {0, 0, 0, 20, 1.0}, QVector3D(), &icosahedron);
    check(icosahedron.vertices.size() == 12 && icosahedron.faces.size() == 20, "icosahedron has 12 vertices / 20 faces");
    MeshSolid dodecahedron;
    buildLibraryShape(QStringLiteral("polyhedron"), {0, 0, 0, 12, 1.0}, QVector3D(), &dodecahedron);
    check(dodecahedron.vertices.size() == 20 && dodecahedron.faces.size() == 36, "dodecahedron has 20 vertices / 12 pentagons");
}

void testKernel() {
    check(solid::kernelAvailable(), "OpenCASCADE kernel available");
    if (!solid::kernelAvailable()) {
        return;
    }
    const double pi = std::numbers::pi;
    solid::Placement base;
    checkSolid(solid::makeBox(base, 2.0, 1.0, 3.0), 6.0, 1e-9, "box");
    checkSolid(solid::makeCylinder(base, 1.0, 2.0), pi * 2.0, 1e-9, "cylinder");
    checkSolid(solid::makeCone(base, 1.0, 0.5, 2.0), pi * 2.0 / 3.0 * (1.0 + 0.5 + 0.25), 1e-9, "frustum");
    checkSolid(solid::makeSphere(base, 1.5), 4.0 / 3.0 * pi * 3.375, 1e-6, "sphere");
    checkSolid(solid::makeEllipsoid(base, 2.0, 1.0, 0.5), 4.0 / 3.0 * pi, 1e-3, "ellipsoid");
    checkSolid(solid::makeTorus(base, 3.0, 0.5), 2.0 * pi * pi * 3.0 * 0.25, 1e-6, "torus");
    checkSolid(solid::makeWedge(base, 2.0, 1.5, 1.0), 1.5, 1e-9, "wedge");
    checkSolid(solid::makePyramid(base, 4, 1.0, 0.0, 3.0), 2.0 * 3.0 / 3.0, 1e-6, "pyramid");
    checkSolid(solid::makeTube(base, 1.0, 0.8, 3.0), pi * 0.36 * 3.0, 1e-6, "tube");

    // 楔体方向：-X 端竖直（高度 1），+X 端落到底面。
    {
        const solid::Properties props = solid::properties(solid::makeWedge(base, 2.0, 1.5, 1.0).shape);
        check(near(props.boundsMin.x(), -1.0, 1e-6) && near(props.boundsMax.x(), 1.0, 1e-6)
                  && near(props.boundsMin.y(), -0.75, 1e-6) && near(props.boundsMax.z(), 1.0, 1e-6)
                  && near(props.centroid.x(), -1.0 / 3.0, 1e-4),
              "wedge orientation (vertical face at -X, base centred)");
    }

    // 定位：轴沿 +X、基点 (1,2,3) 的圆柱。
    {
        solid::Placement placement;
        placement.origin = QVector3D(1.0f, 2.0f, 3.0f);
        placement.axis = QVector3D(1.0f, 0.0f, 0.0f);
        const solid::Properties props = solid::properties(solid::makeCylinder(placement, 0.5, 4.0).shape);
        check(near(props.centroid.x(), 3.0, 1e-6) && near(props.centroid.y(), 2.0, 1e-6) && near(props.centroid.z(), 3.0, 1e-6),
              "placement rotates Z to axis and moves to origin");
    }

    // 拉伸：矩形 2×1 拉伸 3。
    const solid::Result rectangle = solid::makeRectangleProfile(base, 2.0, 1.0);
    check(rectangle.ok() && rectangle.shape.kind() == solid::ShapeKind::Profile, "rectangle profile");
    checkSolid(solid::extrude(rectangle.shape, 3.0), 6.0, 1e-9, "extrude rectangle");
    // 倾斜拉伸：正方形 2×2、高 1、倾斜角 atan(0.5) → 顶面 1×1 的棱台。
    {
        const solid::Result square = solid::makeRectangleProfile(base, 2.0, 2.0);
        const double taper = std::atan(0.5) * 180.0 / pi;
        checkSolid(solid::extrude(square.shape, 1.0, taper), (4.0 + 1.0 + 2.0) / 3.0, 1e-6, "tapered extrude");
    }
    // 倾斜拉伸的正六棱台再倒圆角（ThruSections 生成的实体）。
    {
        const solid::Result hexagon = solid::makePolygonProfile(base, 6, 1.0);
        const solid::Result frustum = solid::extrude(hexagon.shape, 1.5, 10.0);
        checkSolid(frustum, 0.0, 0.0, "tapered hexagon");
        checkSolid(solid::fillet(frustum.shape, 0.05), 0.0, 0.0, "fillet tapered hexagon");
        checkSolid(solid::chamfer(frustum.shape, 0.05), 0.0, 0.0, "chamfer tapered hexagon");
    }
    // 带孔轮廓拉伸 = 圆管。
    checkSolid(solid::extrude(solid::makeAnnulusProfile(base, 1.0, 0.6).shape, 2.0), pi * (1.0 - 0.36) * 2.0, 1e-6,
               "extrude annulus");
    checkSolid(solid::extrude(solid::makeISectionProfile(base, 0.4, 0.2, 0.01, 0.02).shape, 5.0),
               (0.2 * 0.02 * 2 + 0.01 * 0.36) * 5.0, 1e-6, "extrude I-section");
    checkSolid(solid::extrude(solid::makeHollowRectangleProfile(base, 1.0, 0.6, 0.05).shape, 2.0),
               (0.6 - 0.9 * 0.5) * 2.0, 1e-6, "extrude hollow rectangle");

    // 旋转：在 XZ 平面、x∈[2,3] 的矩形绕 Z 轴转一周 = 圆管。
    {
        const solid::Result profile = solid::makePolylineProfile(
            {QVector3D(2, 0, 0), QVector3D(3, 0, 0), QVector3D(3, 0, 1), QVector3D(2, 0, 1)});
        checkSolid(solid::revolve(profile.shape, QVector3D(0, 0, 0), QVector3D(0, 0, 1), 360.0), pi * (9.0 - 4.0), 1e-6,
                   "revolve rectangle");
        checkSolid(solid::revolve(profile.shape, QVector3D(0, 0, 0), QVector3D(0, 0, 1), 90.0), pi * 5.0 / 4.0, 1e-6,
                   "revolve quarter");
    }

    // 扫掠：半径 0.1 的圆沿直线 (0,0,0)→(0,0,5)。
    {
        const solid::Result circle = solid::makeCircleProfile(base, 0.1);
        const solid::Result line = solid::makeLinePath(QVector3D(1, 1, 0), QVector3D(1, 1, 5));
        checkSolid(solid::sweep(circle.shape, line.shape), pi * 0.01 * 5.0, 1e-6, "sweep circle along line");
        // 沿多段线（直角折线），轮廓自动对齐到路径起点。
        const solid::Result polyline =
            solid::makePolylinePath({QVector3D(0, 0, 0), QVector3D(4, 0, 0), QVector3D(4, 3, 0)}, false);
        checkSolid(solid::sweep(solid::makeRectangleProfile(base, 0.2, 0.2).shape, polyline.shape),
                   0.04 * 7.0, 0.03, "sweep square along polyline");
        // 螺旋弹簧。
        solid::Placement helixPlacement;
        const solid::Result helix = solid::makeHelixPath(helixPlacement, 1.0, 0.5, 3.0);
        check(helix.ok(), "helix path");
        const double helixLength = 3.0 * std::sqrt(4.0 * pi * pi + 0.25);
        checkSolid(solid::sweep(solid::makeCircleProfile(base, 0.05).shape, helix.shape, true, true),
                   pi * 0.0025 * helixLength, 0.03, "sweep circle along helix (spring)");
        // 圆弧路径 + 环面截面。
        const solid::Result arc = solid::makeArcPath(QVector3D(2, 0, 0), QVector3D(0, 2, 0), QVector3D(-2, 0, 0));
        checkSolid(solid::sweep(solid::makeAnnulusProfile(base, 0.2, 0.1).shape, arc.shape),
                   pi * (0.04 - 0.01) * pi * 2.0, 0.01, "sweep annulus along arc");
    }

    // 放样：底 2×2 正方形 → 高 2 处半径 0.5 的圆。
    {
        solid::Placement top;
        top.origin = QVector3D(0, 0, 2);
        const solid::Result result = solid::loft({solid::makeRectangleProfile(base, 2.0, 2.0).shape,
                                                  solid::makeCircleProfile(top, 0.5).shape});
        checkSolid(result, 0.0, 0.0, "loft square to circle");
    }

    // 布尔：两个 2×2×2 立方体错开 1。
    {
        const solid::Result a = solid::makeBox(base, 2.0, 2.0, 2.0);
        solid::Placement shifted;
        shifted.origin = QVector3D(1, 0, 0);
        const solid::Result b = solid::makeBox(shifted, 2.0, 2.0, 2.0);
        checkSolid(solid::booleanUnion({a.shape, b.shape}), 12.0, 1e-9, "union");
        checkSolid(solid::booleanSubtract(a.shape, {b.shape}), 4.0, 1e-9, "subtract");
        checkSolid(solid::booleanIntersect({a.shape, b.shape}), 4.0, 1e-9, "intersect");
        const solid::Properties props = solid::properties(solid::booleanUnion({a.shape, b.shape}).shape);
        check(props.faceCount == 6, "union faces unified to 6");
        solid::Placement far;
        far.origin = QVector3D(10, 0, 0);
        const solid::Result empty = solid::booleanIntersect({a.shape, solid::makeBox(far, 1.0, 1.0, 1.0).shape});
        check(!empty.ok() && !empty.error.isEmpty(), "disjoint intersect reports error");
        // 板上开孔。
        const solid::Result plate = solid::makeBox(base, 4.0, 4.0, 0.5);
        solid::Placement holeAt;
        holeAt.origin = QVector3D(0, 0, -1);
        checkSolid(solid::booleanSubtract(plate.shape, {solid::makeCylinder(holeAt, 0.5, 3.0).shape}),
                   8.0 - pi * 0.25 * 0.5, 1e-6, "plate with hole");
    }

    // 圆角/倒角/抽壳/剖切。
    {
        const solid::Result box = solid::makeBox(base, 2.0, 2.0, 2.0);
        const double r = 0.2;
        const double filletVolume = 8.0 - (12.0 * (4.0 - pi) * r * r * (2.0 - 2.0 * r) / 4.0)
                                    - 8.0 * (r * r * r - pi * r * r * r / 6.0) - 0.0;
        checkSolid(solid::fillet(box.shape, r), 0.0, 0.0, "fillet box");
        const solid::Properties filleted = solid::properties(solid::fillet(box.shape, r).shape);
        std::printf("  fillet volume %.6f (rough expectation %.6f)\n", filleted.volume, filletVolume);
        check(filleted.volume < 8.0 && filleted.volume > 7.5, "fillet removes material");
        const solid::Result chamfered = solid::chamfer(box.shape, 0.1);
        checkSolid(chamfered, 0.0, 0.0, "chamfer box");
        checkSolid(solid::shell(box.shape, 0.1, 1), 8.0 - 1.8 * 1.8 * 1.9, 1e-6, "shell open top");
        checkSolid(solid::shell(box.shape, 0.1, 0), 8.0 - 1.8 * 1.8 * 1.8, 1e-6, "shell closed cavity");
        checkSolid(solid::slice(box.shape, QVector3D(0, 0, 0.5), QVector3D(0, 0, 1), true), 6.0, 1e-9, "slice keep upper");
        checkSolid(solid::slice(box.shape, QVector3D(0, 0, 0.5), QVector3D(0, 0, 1), false), 2.0, 1e-9, "slice keep lower");
    }

    // 变换。
    {
        const solid::Result box = solid::makeBox(base, 2.0, 1.0, 1.0);
        const solid::Properties moved = solid::properties(solid::translated(box.shape, QVector3D(5, 0, 0)).shape);
        check(near(moved.centroid.x(), 5.0, 1e-6), "translate");
        const solid::Properties rotated =
            solid::properties(solid::rotated(box.shape, QVector3D(0, 0, 0), QVector3D(0, 0, 1), 90.0).shape);
        check(near(rotated.boundsMax.y(), 1.0, 1e-6) && near(rotated.boundsMax.x(), 0.5, 1e-6), "rotate 90 about Z");
        const solid::Result mirroredBox = solid::mirrored(box.shape, QVector3D(3, 0, 0), QVector3D(1, 0, 0));
        checkSolid(mirroredBox, 2.0, 1e-9, "mirror keeps outward solid");
        check(near(solid::properties(mirroredBox.shape).centroid.x(), 6.0, 1e-6), "mirror position");
        checkSolid(solid::scaled(box.shape, QVector3D(0, 0, 0), 2.0), 16.0, 1e-9, "scale x2");
    }

    // 子节点候选点。
    {
        solid::AnchorOptions options;
        const std::vector<solid::Anchor> boxAnchors = solid::extractAnchors(solid::makeBox(base, 1, 1, 1).shape, options);
        check(boxAnchors.size() == 8, "box anchors = 8 vertices");
        options.straightEdgeDivisions = 2;
        options.planarFaceCenters = true;
        options.centroid = true;
        check(solid::extractAnchors(solid::makeBox(base, 1, 1, 1).shape, options).size() == 8 + 12 + 6 + 1,
              "box anchors with edge midpoints, face centres and centroid");
        solid::AnchorOptions defaults;
        const auto cylinderAnchors = solid::extractAnchors(solid::makeCylinder(base, 1.0, 2.0).shape, defaults);
        std::printf("  cylinder anchors: %zu\n", cylinderAnchors.size());
        check(cylinderAnchors.size() == 2 * 12 + 2, "cylinder anchors = 2 rings x 12 + 2 circle centres");
        const auto sphereAnchors = solid::extractAnchors(solid::makeSphere(base, 1.0).shape, defaults);
        std::printf("  sphere anchors: %zu\n", sphereAnchors.size());
        check(sphereAnchors.size() == 12 * 5 + 2, "sphere anchors from surface grid (auto)");
        const auto torusAnchors = solid::extractAnchors(solid::makeTorus(base, 3.0, 0.5).shape, defaults);
        std::printf("  torus anchors: %zu\n", torusAnchors.size());
        check(torusAnchors.size() == 12 * 6, "torus anchors from surface grid (auto)");
    }
}

double volumeOf(const solid::Shape& shape) {
    return shape.isNull() ? 0.0 : solid::properties(shape).volume;
}

// AutoCAD 式剖切：平面/曲面一次切开，两侧体积守恒；点的侧别；平面对象取平面。
void testSlice() {
    if (!solid::kernelAvailable()) {
        return;
    }
    const double pi = std::numbers::pi;
    solid::Placement corner;
    corner.origin = QVector3D(2.0f, 1.0f, 0.0f);
    const solid::Shape box = solid::makeBox(corner, 4.0, 2.0, 1.0).shape;  // x∈[0,4] y∈[0,2] z∈[0,1]
    const auto report = [](const solid::SliceParts& parts, const char* label) {
        std::printf("  %s: +%.6f -%.6f %s\n", label, volumeOf(parts.positive), volumeOf(parts.negative), qPrintable(parts.error));
    };

    solid::SliceTool horizontal;
    horizontal.point = QVector3D(0.0f, 0.0f, 0.25f);
    horizontal.normal = QVector3D(0.0f, 0.0f, 1.0f);
    const solid::SliceParts flat = solid::slice(box, horizontal);
    report(flat, "plane z=0.25");
    check(flat.ok() && near(volumeOf(flat.positive), 6.0, 1e-9) && near(volumeOf(flat.negative), 2.0, 1e-9),
          "plane slice gives both halves");
    checkSolid(solid::Result{flat.positive, QString()}, 6.0, 1e-9, "plane slice upper half");
    check(near(solid::properties(flat.positive).boundsMin.z(), 0.25, 1e-6), "upper half starts at the plane");

    solid::SliceTool oblique;
    oblique.point = QVector3D(2.0f, 1.0f, 0.5f);
    oblique.normal = QVector3D(1.0f, 1.0f, 1.0f);
    const solid::SliceParts diagonal = solid::slice(box, oblique);
    report(diagonal, "oblique plane through centre");
    check(diagonal.ok() && near(volumeOf(diagonal.positive), 4.0, 1e-6) && near(volumeOf(diagonal.negative), 4.0, 1e-6),
          "oblique plane through the centre halves the box");

    solid::SliceTool above = horizontal;
    above.point = QVector3D(0.0f, 0.0f, 5.0f);
    const solid::SliceParts missed = solid::slice(box, above);
    check(missed.ok() && missed.positive.isNull() && near(volumeOf(missed.negative), 8.0, 1e-9),
          "plane above the solid leaves it whole on the negative side");
    solid::SliceTool onFace = horizontal;
    onFace.point = QVector3D(0.0f, 0.0f, 0.0f);
    const solid::SliceParts touching = solid::slice(box, onFace);
    report(touching, "plane on the bottom face");
    check(touching.ok() && touching.negative.isNull() && near(volumeOf(touching.positive), 8.0, 1e-9),
          "plane on a face does not split");

    check(solid::sliceSide(horizontal, QVector3D(1, 1, 0.9f), 1e-9) == 1 && solid::sliceSide(horizontal, QVector3D(1, 1, 0.1f), 1e-9) == -1
              && solid::sliceSide(horizontal, QVector3D(7, -3, 0.25f), 1e-6) == 0,
          "plane side of points");

    // 曲面：XY 平面上的 V 形多段线沿 +Z 扫成剖切面，V 口里的三角柱（面积 0.5 × 高 1）在右侧（负侧）。
    solid::SliceTool vee;
    vee.surface = true;
    vee.path = solid::makePolylinePath({QVector3D(1, -1, 0), QVector3D(2, 1, 0), QVector3D(3, -1, 0)}, false).shape;
    vee.direction = QVector3D(0.0f, 0.0f, 1.0f);
    const solid::SliceParts notch = solid::slice(box, vee);
    report(notch, "V polyline surface");
    check(notch.ok() && near(volumeOf(notch.negative), 0.5, 1e-6) && near(volumeOf(notch.positive), 7.5, 1e-6),
          "V-shaped cutting surface splits off the notch prism");
    checkSolid(solid::Result{notch.negative, QString()}, 0.5, 1e-6, "notch prism");
    check(solid::sliceSide(vee, QVector3D(2.0f, 0.3f, 0.5f), 1e-9) == -1 && solid::sliceSide(vee, QVector3D(0.5f, 1.0f, 0.5f), 1e-9) == 1
              && solid::sliceSide(vee, QVector3D(2.0f, 5.0f, -3.0f), 1e-9) == 1,
          "surface side of points (inside the V is negative, height along the sweep does not matter)");

    // 曲线端点在实体内部：两端沿切线延长后仍切穿（等同平面 x = 2），沿 +Y 前进的左侧（x<2）为正侧。
    solid::SliceTool shortLine;
    shortLine.surface = true;
    shortLine.path = solid::makeLinePath(QVector3D(2.0f, 0.5f, 3.0f), QVector3D(2.0f, 1.5f, 3.0f)).shape;
    const solid::SliceParts extended = solid::slice(box, shortLine);
    report(extended, "short line extended through the solid");
    check(extended.ok() && near(volumeOf(extended.positive), 4.0, 1e-6) && near(volumeOf(extended.negative), 4.0, 1e-6)
              && solid::properties(extended.positive).boundsMax.x() < 2.0001f,
          "open curve is extended along its end tangents");

    // 闭合圆路径：在长方体上切出圆柱（逆时针前进的左侧 = 圆内 = 正侧）。
    solid::SliceTool ring;
    ring.surface = true;
    solid::Placement ringCenter;
    ringCenter.origin = QVector3D(2.0f, 1.0f, 0.0f);
    ring.path = solid::makeCirclePath(ringCenter, 0.5).shape;
    const solid::SliceParts core = solid::slice(box, ring);
    report(core, "closed circle surface");
    check(core.ok() && near(volumeOf(core.positive), pi * 0.25, 1e-6) && near(volumeOf(core.negative), 8.0 - pi * 0.25, 1e-6),
          "closed circle cuts a cylinder core");

    // 圆弧：体积守恒，两侧都有。
    solid::SliceTool bow;
    bow.surface = true;
    bow.path = solid::makeArcPath(QVector3D(0.5f, -0.5f, 0.0f), QVector3D(2.0f, 1.2f, 0.0f), QVector3D(3.5f, -0.5f, 0.0f)).shape;
    const solid::SliceParts arcParts = solid::slice(box, bow);
    report(arcParts, "arc surface");
    check(arcParts.ok() && !arcParts.positive.isNull() && !arcParts.negative.isNull()
              && near(volumeOf(arcParts.positive) + volumeOf(arcParts.negative), 8.0, 1e-6),
          "arc cutting surface conserves volume");
    const std::vector<QVector3D> guide = solid::sliceGuide(bow, 1.0);
    check(guide.size() > 4, "surface guide polyline for drawing");

    // 平面对象：轮廓、平面曲线可以；直线、空间曲线不行。
    QVector3D planePoint;
    QVector3D planeNormal;
    solid::Placement lifted;
    lifted.origin = QVector3D(1.0f, 1.0f, 0.3f);
    check(solid::objectPlane(solid::makeCircleProfile(lifted, 0.4).shape, &planePoint, &planeNormal)
              && near(planePoint.z(), 0.3, 1e-6) && near(std::abs(planeNormal.z()), 1.0, 1e-6),
          "profile defines its plane");
    solid::Placement upright;
    upright.origin = QVector3D(0.0f, 0.7f, 0.0f);
    upright.axis = QVector3D(0.0f, 1.0f, 0.0f);
    check(solid::objectPlane(solid::makeCirclePath(upright, 1.0).shape, &planePoint, &planeNormal)
              && near(planePoint.y(), 0.7, 1e-6) && near(std::abs(planeNormal.y()), 1.0, 1e-6),
          "planar circle path defines its plane");
    QString planeError;
    check(!solid::objectPlane(solid::makeLinePath(QVector3D(0, 0, 0), QVector3D(1, 1, 1)).shape, &planePoint, &planeNormal, &planeError)
              && !planeError.isEmpty(),
          "a straight line cannot define a plane");
    check(!solid::objectPlane(solid::makePolylinePath({QVector3D(0, 0, 0), QVector3D(1, 0, 0), QVector3D(1, 1, 0), QVector3D(1, 1, 1)}, false).shape,
                              &planePoint, &planeNormal),
          "a non-planar polyline cannot define a plane");

    // 球被平面切成两个半球。
    const solid::Shape ball = solid::makeSphere(solid::Placement{}, 1.0).shape;
    solid::SliceTool equator;
    const solid::SliceParts hemispheres = solid::slice(ball, equator);
    report(hemispheres, "sphere at the equator");
    check(hemispheres.ok() && near(volumeOf(hemispheres.positive), 2.0 / 3.0 * pi, 1e-6)
              && near(volumeOf(hemispheres.negative), 2.0 / 3.0 * pi, 1e-6),
          "sphere sliced into hemispheres");
}

// 修剪：路径在剪切边交点处断开、去掉若干段后重连。
void testTrim() {
    if (!solid::kernelAvailable()) {
        return;
    }
    const auto line = [](QVector3D a, QVector3D b) { return solid::makeLinePath(a, b).shape; };
    const auto bounds = [](const solid::Shape& shape) { return solid::properties(shape); };
    const auto nearPoint = [](const QVector3D& a, const QVector3D& b) { return (a - b).length() < 1e-5f; };
    solid::TrimOptions ucs;  // 沿 Z 投影（工作平面 XY）

    const solid::Shape target = line(QVector3D(0, 0, 0), QVector3D(10, 0, 0));
    const std::vector<solid::Shape> twoCutters = {line(QVector3D(3, -1, 0), QVector3D(3, 1, 0)), line(QVector3D(7, -1, 0), QVector3D(7, 1, 0))};
    const solid::PathPieces pieces = solid::splitPath(target, twoCutters, ucs);
    std::printf("  line split: %zu pieces, %d cuts %s\n", pieces.pieces.size(), pieces.cutCount, qPrintable(pieces.error));
    check(pieces.ok() && pieces.pieces.size() == 3 && pieces.cutCount == 2 && !pieces.closed, "line crossed by two cutters splits into three pieces");
    check(pieces.pieces.size() == 3 && nearPoint(bounds(pieces.pieces[1]).boundsMin, QVector3D(3, 0, 0))
              && nearPoint(bounds(pieces.pieces[1]).boundsMax, QVector3D(7, 0, 0)),
          "middle piece runs between the two cuts");
    const std::vector<solid::Shape> withoutMiddle = solid::joinPieces(pieces, {true, false, true});
    check(withoutMiddle.size() == 2 && nearPoint(bounds(withoutMiddle[0]).boundsMax, QVector3D(3, 0, 0))
              && nearPoint(bounds(withoutMiddle[1]).boundsMin, QVector3D(7, 0, 0)),
          "removing the middle leaves two lines");
    const std::vector<solid::Shape> withoutStart = solid::joinPieces(pieces, {false, true, true});
    check(withoutStart.size() == 1 && nearPoint(bounds(withoutStart[0]).boundsMin, QVector3D(3, 0, 0))
              && nearPoint(bounds(withoutStart[0]).boundsMax, QVector3D(10, 0, 0)),
          "adjacent kept pieces join into one path");
    check(solid::joinPieces(pieces, {false, false, false}).empty(), "removing every piece leaves nothing");

    // 投影：高处的剪切线在 XY 投影中相交（UCS），三维中不相交（投影=无）；真实相交的线两种方式都算。
    const solid::Shape high = line(QVector3D(5, -1, 5), QVector3D(5, 1, 5));
    check(solid::splitPath(target, {high}, ucs).cutCount == 1, "projected crossing cuts in UCS mode");
    solid::TrimOptions none;
    none.projection = QVector3D(0, 0, 0);
    check(solid::splitPath(target, {high}, none).cutCount == 0, "no projection: lines at different heights do not cut");
    check(solid::splitPath(target, {line(QVector3D(5, -1, 0), QVector3D(5, 1, 0))}, none).cutCount == 1,
          "no projection: real 3D crossing cuts");

    // 边=延伸：够不着的短剪切线按无限长求交。
    const solid::Shape shortCutter = line(QVector3D(5, 1, 0), QVector3D(5, 2, 0));
    solid::TrimOptions extend;
    extend.extendEdges = true;
    check(solid::splitPath(target, {shortCutter}, ucs).cutCount == 0 && solid::splitPath(target, {shortCutter}, extend).cutCount == 1,
          "extend mode lengthens straight cutting edges");

    // 端点上的交点不断开；多段线顶点上的交点断开一次。
    check(solid::splitPath(target, {line(QVector3D(0, -1, 0), QVector3D(0, 1, 0))}, ucs).cutCount == 0, "a cut at an end point is ignored");
    const solid::Shape corner = solid::makePolylinePath({QVector3D(0, 0, 0), QVector3D(4, 0, 0), QVector3D(4, 4, 0)}, false).shape;
    const solid::PathPieces atVertex = solid::splitPath(corner, {line(QVector3D(3, -1, 0), QVector3D(5, 1, 0))}, ucs);
    check(atVertex.cutCount == 1 && atVertex.pieces.size() == 2, "a cut through a polyline vertex splits there once");
    const solid::PathPieces bent = solid::splitPath(corner, {line(QVector3D(3, 2, 0), QVector3D(5, 2, 0))}, ucs);
    const std::vector<solid::Shape> shortened = solid::joinPieces(bent, {true, false});
    check(shortened.size() == 1 && nearPoint(bounds(shortened[0]).boundsMax, QVector3D(4, 2, 0)), "open polyline trimmed back to the cut");

    // 圆：两个交点切成两段圆弧；保留跨过参数起点的一段时仍是一条弧。
    solid::Placement origin;
    const solid::Shape circle = solid::makeCirclePath(origin, 2.0).shape;
    const solid::PathPieces halves = solid::splitPath(circle, {line(QVector3D(0, -3, 0), QVector3D(0, 3, 0))}, ucs);
    std::printf("  circle split: %zu pieces, %d cuts closed=%d\n", halves.pieces.size(), halves.cutCount, halves.closed ? 1 : 0);
    check(halves.closed && halves.cutCount == 2 && halves.pieces.size() == 2, "circle cut twice gives two arcs");
    for (std::size_t keepIndex = 0; keepIndex < 2 && halves.pieces.size() == 2; ++keepIndex) {
        const std::vector<solid::Shape> arc = solid::joinPieces(halves, {keepIndex == 0, keepIndex == 1});
        const solid::Properties props = arc.size() == 1 ? bounds(arc[0]) : solid::Properties{};
        std::printf("  kept arc %zu: x %.4f..%.4f edges=%d\n", keepIndex, props.boundsMin.x(), props.boundsMax.x(), props.edgeCount);
        check(arc.size() == 1 && props.edgeCount == 1 && std::abs(props.boundsMax.x() - props.boundsMin.x() - 2.0f) < 1e-4f,
              keepIndex == 0 ? "left half-circle kept as one arc" : "right half-circle across the seam kept as one arc");
    }
    check(solid::splitPath(circle, {line(QVector3D(2, -3, 0), QVector3D(2, 3, 0))}, ucs).pieces.size() == 1,
          "a closed curve touched once stays whole");

    // 闭合多段线（正方形）被竖线切成两半，保留右边的 U 形开口多段线。
    const solid::Shape square =
        solid::makePolylinePath({QVector3D(0, 0, 0), QVector3D(4, 0, 0), QVector3D(4, 4, 0), QVector3D(0, 4, 0)}, true).shape;
    const solid::PathPieces squareParts = solid::splitPath(square, {line(QVector3D(2, -1, 0), QVector3D(2, 5, 0))}, ucs);
    check(squareParts.closed && squareParts.pieces.size() == 2, "closed square cut twice");
    bool rightHalf = false;
    for (std::size_t index = 0; index < squareParts.pieces.size(); ++index) {
        std::vector<bool> keep(squareParts.pieces.size(), false);
        keep[index] = true;
        const std::vector<solid::Shape> kept = solid::joinPieces(squareParts, keep);
        if (kept.size() == 1 && bounds(kept[0]).boundsMin.x() > 1.999f && bounds(kept[0]).edgeCount == 3) {
            rightHalf = true;
        }
    }
    check(rightHalf, "one half of the square is a three-edge U shape");

    // 轮廓边界也可作剪切边。
    const solid::Shape rectangle = solid::makeRectangleProfile(origin, 2.0, 2.0).shape;
    check(solid::splitPath(line(QVector3D(-5, 0, 0), QVector3D(5, 0, 0)), {rectangle}, ucs).cutCount == 2, "profile boundary cuts a line twice");

    // 样条与圆弧。
    const solid::Shape spline = solid::makeSplinePath({QVector3D(0, -2, 0), QVector3D(2, 2, 0), QVector3D(4, -2, 0), QVector3D(6, 2, 0)}).shape;
    const solid::PathPieces splineParts = solid::splitPath(spline, {line(QVector3D(-1, 0, 0), QVector3D(7, 0, 0))}, ucs);
    std::printf("  spline cuts: %d\n", splineParts.cutCount);
    check(splineParts.cutCount == 3 && splineParts.pieces.size() == 4, "spline crossing a line three times splits into four");
    const solid::Shape arcPath = solid::makeArcPath(QVector3D(2, 0, 0), QVector3D(0, 2, 0), QVector3D(-2, 0, 0)).shape;
    check(solid::splitPath(arcPath, {line(QVector3D(0, 0, 0), QVector3D(0, 3, 0))}, ucs).cutCount == 1, "arc cut once at its apex");
    check(!solid::splitPath(rectangle, {target}, ucs).ok(), "profiles cannot be trimmed");
}

// —— 面域（AutoCAD REGION）与面域布尔 ——
void testRegion() {
    if (!solid::kernelAvailable()) {
        return;
    }
    const auto line = [](QVector3D a, QVector3D b) { return solid::makeLinePath(a, b).shape; };
    const auto areaOf = [](const solid::Shape& shape) { return solid::properties(shape).area; };
    const auto normalOf = [](const solid::Shape& shape) {
        QVector3D center;
        QVector3D normal;
        solid::profilePlane(shape, &center, &normal);
        return normal;
    };
    const QVector3D up(0, 0, 1);

    // 四条直线首尾相连 → 一个正方形面域；法向朝 +Z（与工作平面同侧），可以拉伸。
    const std::vector<solid::Shape> square = {line(QVector3D(0, 0, 0), QVector3D(2, 0, 0)), line(QVector3D(2, 0, 0), QVector3D(2, 2, 0)),
                                              line(QVector3D(0, 2, 0), QVector3D(2, 2, 0)), line(QVector3D(0, 0, 0), QVector3D(0, 2, 0))};
    const solid::RegionResult one = solid::makeRegions(square, up);
    std::printf("  square: %zu region(s), rejected %d %s\n", one.regions.size(), one.rejected, qPrintable(one.error));
    check(one.ok() && one.regions.size() == 1 && one.rejected == 0, "four connected lines make one region");
    if (one.regions.size() == 1) {
        check(one.regions[0].kind() == solid::ShapeKind::Profile && near(areaOf(one.regions[0]), 4.0, 1e-9), "square region area 4");
        check(one.sources[0] == std::vector<int>({0, 1, 2, 3}), "the region records all four source lines");
        check((normalOf(one.regions[0]) - up).length() < 1e-6f, "region normal follows the work plane normal");
        checkSolid(solid::extrude(one.regions[0], 3.0), 12.0, 1e-9, "extruded region");
        const solid::RegionResult down = solid::makeRegions(square, QVector3D(0, 0, -1));
        check(down.regions.size() == 1 && (normalOf(down.regions[0]) + up).length() < 1e-6f, "preferred normal -Z flips the region");
    }

    // 对角线把正方形分成两个三角形（三条以上交于一点时取最小区域）；悬挂的线不参与。
    std::vector<solid::Shape> split = square;
    split.push_back(line(QVector3D(0, 0, 0), QVector3D(2, 2, 0)));
    split.push_back(line(QVector3D(2, 2, 0), QVector3D(4, 3, 0)));  // 悬挂
    const solid::RegionResult two = solid::makeRegions(split, up);
    std::printf("  split square: %zu region(s) areas %.4f %.4f\n", two.regions.size(), two.regions.size() > 0 ? areaOf(two.regions[0]) : 0.0,
                two.regions.size() > 1 ? areaOf(two.regions[1]) : 0.0);
    check(two.regions.size() == 2 && near(areaOf(two.regions[0]), 2.0, 1e-9) && near(areaOf(two.regions[1]), 2.0, 1e-9),
          "a diagonal splits the square into two triangles");
    bool danglingUnused = true;
    for (const auto& sources : two.sources) {
        danglingUnused = danglingUnused && std::find(sources.begin(), sources.end(), 5) == sources.end();
    }
    check(danglingUnused, "a dangling line is not part of any region");

    // 直线 + 圆弧围成 D 形；闭合圆、闭合多段线各自成面域；嵌套的圆另成面域（不自动挖孔）。
    const solid::Shape arc = solid::makeArcPath(QVector3D(10, 0, 0), QVector3D(11, 1, 0), QVector3D(10, 2, 0)).shape;
    solid::Placement center;
    center.origin = QVector3D(20, 0, 0);
    const solid::Shape outer = solid::makeCirclePath(center, 2.0).shape;
    const solid::Shape inner = solid::makeCirclePath(center, 1.0).shape;
    const solid::Shape triangle =
        solid::makePolylinePath({QVector3D(30, 0, 0), QVector3D(33, 0, 0), QVector3D(30, 4, 0)}, true).shape;
    const solid::RegionResult mixed =
        solid::makeRegions({line(QVector3D(10, 0, 0), QVector3D(10, 2, 0)), arc, outer, inner, triangle}, up);
    std::vector<double> areas;
    for (const auto& region : mixed.regions) {
        areas.push_back(areaOf(region));
    }
    std::sort(areas.begin(), areas.end());
    std::printf("  mixed: %zu regions\n", mixed.regions.size());
    check(mixed.regions.size() == 4 && areas.size() == 4 && near(areas[0], std::numbers::pi * 0.5, 1e-3) && near(areas[1], std::numbers::pi, 1e-6)
              && near(areas[2], 6.0, 1e-9) && near(areas[3], 4.0 * std::numbers::pi, 1e-6),
          "line+arc D shape, two separate circles and a closed triangle each become a region");
    for (const auto& region : mixed.regions) {
        check((normalOf(region) - up).length() < 1e-6f, "every region faces +Z");
    }

    // 端点只差舍入误差也算相连；开口的路径、不共面的环、自交的环不生成面域。
    const solid::RegionResult gap = solid::makeRegions({line(QVector3D(0, 0, 0), QVector3D(1, 0, 0)), line(QVector3D(1, 0, 0), QVector3D(0, 1, 0)),
                                                        line(QVector3D(0, 1.0000001f, 0), QVector3D(0, 0, 0))},
                                                       up);
    check(gap.regions.size() == 1, "end points within rounding error still connect");
    const solid::RegionResult open = solid::makeRegions({line(QVector3D(0, 0, 0), QVector3D(1, 0, 0)), line(QVector3D(1, 0, 0), QVector3D(1, 1, 0))}, up);
    check(open.ok() && open.regions.empty() && open.rejected == 0, "an open chain makes no region");
    const solid::RegionResult skew = solid::makeRegions(
        {solid::makePolylinePath({QVector3D(0, 0, 0), QVector3D(1, 0, 0), QVector3D(1, 1, 1), QVector3D(0, 1, 0)}, true).shape}, up);
    check(skew.regions.empty() && skew.rejected == 1, "a non-planar loop is rejected");
    const solid::RegionResult bowtie = solid::makeRegions(
        {solid::makePolylinePath({QVector3D(0, 0, 0), QVector3D(3, 2, 0), QVector3D(3, 0, 0), QVector3D(0, 3, 0)}, true).shape}, up);
    std::printf("  bow tie: %zu regions rejected %d\n", bowtie.regions.size(), bowtie.rejected);
    check(bowtie.regions.empty() && bowtie.rejected == 1, "a self-intersecting loop is rejected");
    check(!solid::makeRegions({solid::makeRectangleProfile(center, 1, 1).shape}, up).ok(), "profiles are not paths");

    // 竖直平面（XZ）里的环：法向取与工作平面同侧（前视 -Y），垂直时取最大分量为正。
    const solid::RegionResult vertical =
        solid::makeRegions({solid::makePolylinePath({QVector3D(0, 5, 0), QVector3D(2, 5, 0), QVector3D(2, 5, 1), QVector3D(0, 5, 1)}, true).shape},
                           QVector3D(0, -1, 0));
    check(vertical.regions.size() == 1 && (normalOf(vertical.regions[0]) - QVector3D(0, -1, 0)).length() < 1e-6f,
          "a vertical region faces the front work plane");
    const solid::RegionResult perpendicular =
        solid::makeRegions({solid::makePolylinePath({QVector3D(0, 5, 0), QVector3D(2, 5, 0), QVector3D(2, 5, 1), QVector3D(0, 5, 1)}, true).shape}, up);
    check(perpendicular.regions.size() == 1 && (normalOf(perpendicular.regions[0]) - QVector3D(0, 1, 0)).length() < 1e-6f,
          "perpendicular to the work plane: the largest normal component is positive");

    // 面域布尔：大圆减小圆 → 带孔圆环（拉伸成圆管）；两个重叠正方形并成一个；交集；不相连的结果拆成几块。
    const solid::RegionResult discs = solid::makeRegions({outer, inner}, up);
    if (discs.regions.size() == 2) {
        const bool firstIsOuter = areaOf(discs.regions[0]) > areaOf(discs.regions[1]);
        const solid::Shape big = discs.regions[firstIsOuter ? 0 : 1];
        const solid::Shape small = discs.regions[firstIsOuter ? 1 : 0];
        const solid::Result ring = solid::booleanSubtract(big, {small});
        std::printf("  ring: %s area %.5f\n", qPrintable(ring.error), ring.ok() ? areaOf(ring.shape) : 0.0);
        check(ring.ok() && ring.shape.kind() == solid::ShapeKind::Profile && near(areaOf(ring.shape), 3.0 * std::numbers::pi, 1e-6),
              "subtracting the inner circle leaves an annulus region");
        check(ring.ok() && (normalOf(ring.shape) - up).length() < 1e-6f, "the annulus keeps the base normal");
        if (ring.ok()) {
            checkSolid(solid::extrude(ring.shape, 2.0), 6.0 * std::numbers::pi, 1e-6, "extruded annulus region");
        }
        check(!solid::booleanSubtract(small, {big}).ok(), "subtracting everything fails");
    } else {
        check(false, "two discs for the boolean tests");
    }
    const solid::Shape a = solid::makeRegions({solid::makePolylinePath({QVector3D(0, 0, 0), QVector3D(2, 0, 0), QVector3D(2, 2, 0), QVector3D(0, 2, 0)}, true).shape},
                                              up).regions.front();
    const solid::Shape b = solid::makeRegions({solid::makePolylinePath({QVector3D(1, 1, 0), QVector3D(3, 1, 0), QVector3D(3, 3, 0), QVector3D(1, 3, 0)}, true).shape},
                                              up).regions.front();
    const solid::Result merged = solid::booleanUnion({a, b});
    std::printf("  union: area %.5f faces %d\n", merged.ok() ? areaOf(merged.shape) : 0.0, merged.ok() ? solid::properties(merged.shape).faceCount : 0);
    check(merged.ok() && near(areaOf(merged.shape), 7.0, 1e-9) && solid::profileParts(merged.shape).size() == 1, "overlapping squares unite into one region");
    const solid::Result common = solid::booleanIntersect({a, b});
    check(common.ok() && near(areaOf(common.shape), 1.0, 1e-9), "intersection of the squares is the unit overlap");
    const solid::Shape far = solid::makeRegions({solid::makePolylinePath({QVector3D(5, 0, 0), QVector3D(6, 0, 0), QVector3D(6, 1, 0)}, true).shape},
                                                up).regions.front();
    const solid::Result apart = solid::booleanUnion({a, far});
    check(apart.ok() && solid::profileParts(apart.shape).size() == 2, "disjoint regions stay as two parts");
    const solid::Shape cutter = solid::makeRegions({solid::makePolylinePath({QVector3D(0.9f, -1, 0), QVector3D(1.1f, -1, 0), QVector3D(1.1f, 3, 0), QVector3D(0.9f, 3, 0)}, true).shape},
                                                   up).regions.front();
    const solid::Result halves = solid::booleanSubtract(a, {cutter});
    check(halves.ok() && solid::profileParts(halves.shape).size() == 2 && near(areaOf(halves.shape), 3.6, 1e-6),
          "a strip cut through a region leaves two parts");
    const solid::Shape lifted = solid::translated(b, QVector3D(0, 0, 1)).shape;
    check(!solid::booleanUnion({a, lifted}).ok(), "regions on different planes cannot be combined");
    check(!solid::booleanUnion({a, solid::makeBox(center, 1, 1, 1).shape}).ok(), "a region and a solid cannot be combined");
}

// —— 显示着色：B-rep 面分组 → 曲面内平滑、只在面交界画棱线 ——
QVector3D triangleNormal(const std::vector<QVector3D>& vertices, const std::array<int, 3>& face) {
    return QVector3D::crossProduct(vertices[static_cast<std::size_t>(face[1])] - vertices[static_cast<std::size_t>(face[0])],
                                   vertices[static_cast<std::size_t>(face[2])] - vertices[static_cast<std::size_t>(face[0])])
        .normalized();
}

// 动态工作平面用的内核接口：按显示网格的面序号取平面面；定位的局部 X（xDir）。
void testFacePlacement() {
    if (!solid::kernelAvailable()) {
        return;
    }
    solid::Placement base;
    const solid::Result box = solid::makeBox(base, 2.0, 2.0, 2.0);
    const solid::Tessellation mesh = solid::tessellate(box.shape);
    int maxGroup = -1;
    for (int group : mesh.faceGroups) {
        maxGroup = std::max(maxGroup, group);
    }
    check(maxGroup == 5, "box tessellation has six face groups");
    bool allPlanar = true;
    bool outward = true;
    bool foundTop = false;
    for (int faceIndex = 0; faceIndex <= maxGroup; ++faceIndex) {
        solid::PlanarFace face;
        if (!solid::planarFace(box.shape, faceIndex, &face)) {
            allPlanar = false;
            continue;
        }
        outward = outward && QVector3D::dotProduct(face.normal, face.centroid - QVector3D(0.0f, 0.0f, 1.0f)) > 0.5f;
        if (face.normal.z() > 0.999f) {
            foundTop = std::abs(face.centroid.z() - 2.0f) < 1e-5f && face.lineDirections.size() == 4;
        }
    }
    // 网格三角形所属的面与内核按序号取到的面一致：顶面三角形的面序号给出 +Z 法向。
    bool groupsMatch = true;
    for (std::size_t index = 0; index < mesh.faces.size(); ++index) {
        const auto& triangle = mesh.faces[index];
        const QVector3D normal = QVector3D::crossProduct(mesh.vertices[static_cast<std::size_t>(triangle[1])] - mesh.vertices[static_cast<std::size_t>(triangle[0])],
                                                         mesh.vertices[static_cast<std::size_t>(triangle[2])] - mesh.vertices[static_cast<std::size_t>(triangle[0])])
                                     .normalized();
        solid::PlanarFace face;
        groupsMatch = groupsMatch && solid::planarFace(box.shape, mesh.faceGroups[index], &face)
                      && QVector3D::dotProduct(face.normal, normal) > 0.999f;
    }
    check(allPlanar && outward && foundTop, "box faces are planar with outward normals and four straight edges");
    check(groupsMatch, "tessellation face groups index the same B-rep faces");
    {
        const solid::Result cylinder = solid::makeCylinder(base, 1.0, 2.0);
        int planar = 0;
        for (int faceIndex = 0; faceIndex < 8; ++faceIndex) {
            solid::PlanarFace face;
            if (solid::planarFace(cylinder.shape, faceIndex, &face)) {
                ++planar;
                check(face.lineDirections.empty(), "cylinder cap has no straight edges");
            }
        }
        check(planar == 2, "cylinder: only the two caps are planar");
    }
    {
        solid::PlanarFace face;
        check(!solid::planarFace(box.shape, 6, &face) && !solid::planarFace(box.shape, -1, &face), "face index out of range");
    }

    // xDir：局部 X 转 45° 的 2×1 矩形；xDir 与默认方向一致时形体不变。
    {
        solid::Placement rotated;
        rotated.xDir = QVector3D(1.0f, 1.0f, 0.0f);
        const solid::Properties props = solid::properties(solid::makeRectangleProfile(rotated, 2.0, 1.0).shape);
        const double half = (2.0 + 1.0) * std::sqrt(0.5) / 2.0;
        check(near(props.boundsMax.x(), half, 1e-6) && near(props.boundsMax.y(), half, 1e-6) && near(props.area, 2.0, 1e-9),
              "rectangle local X follows xDir");
        solid::Placement same;
        same.axis = QVector3D(1.0f, 0.0f, 0.0f);
        same.xDir = QVector3D(0.0f, 0.0f, -1.0f);
        solid::Placement plain;
        plain.axis = same.axis;
        const solid::Properties a = solid::properties(solid::makeWedge(same, 2.0, 1.5, 1.0).shape);
        const solid::Properties b = solid::properties(solid::makeWedge(plain, 2.0, 1.5, 1.0).shape);
        check((a.centroid - b.centroid).length() < 1e-6f && (a.boundsMax - b.boundsMax).length() < 1e-6f,
              "xDir equal to the default axis changes nothing");
        solid::Placement sideways;
        sideways.axis = QVector3D(1.0f, 0.0f, 0.0f);
        sideways.xDir = QVector3D(0.0f, 1.0f, 0.0f);
        const solid::Properties c = solid::properties(solid::makeWedge(sideways, 2.0, 1.5, 1.0).shape);
        check(near(c.centroid.x(), 1.0 / 3.0, 1e-4) && near(c.centroid.y(), -1.0 / 3.0, 1e-4) && std::abs(c.centroid.z()) < 1e-4,
              "wedge on +X axis with local X along +Y");
        solid::Placement parallel;
        parallel.xDir = QVector3D(0.0f, 0.0f, 3.0f);  // 与轴平行：退回默认方向
        const solid::Properties d = solid::properties(solid::makeRectangleProfile(parallel, 2.0, 1.0).shape);
        check(near(d.boundsMax.x(), 1.0, 1e-6) && near(d.boundsMax.y(), 0.5, 1e-6), "xDir parallel to the axis is ignored");
    }
}

void testShading() {
    if (!solid::kernelAvailable()) {
        return;
    }
    solid::Placement base;
    {
        const solid::Tessellation mesh = solid::tessellate(solid::makeBox(base, 2.0, 1.0, 3.0).shape);
        check(!mesh.faces.empty() && mesh.faceGroups.size() == mesh.faces.size(), "box tessellation carries face groups");
        const auto shading = gt::rendering::computeMeshShading(mesh.vertices, mesh.faces, mesh.faceGroups);
        bool flat = shading.cornerNormals.size() == mesh.faces.size();
        for (std::size_t face = 0; flat && face < mesh.faces.size(); ++face) {
            const QVector3D normal = triangleNormal(mesh.vertices, mesh.faces[face]);
            for (const QVector3D& corner : shading.cornerNormals[face]) {
                flat = flat && QVector3D::dotProduct(corner, normal) > 0.9999f;
            }
        }
        std::printf("  box: %zu triangles, %zu edges\n", mesh.faces.size(), shading.edges.size());
        check(shading.edges.size() == 12 && flat, "box: 12 edges (no triangulation diagonals), flat faces stay flat");
    }
    {
        const solid::Tessellation mesh = solid::tessellate(solid::makeCylinder(base, 1.0, 2.0).shape, 0.004, 12.0);
        const auto shading = gt::rendering::computeMeshShading(mesh.vertices, mesh.faces, mesh.faceGroups);
        float zMin = 1.0e9f;
        float zMax = -1.0e9f;
        for (const QVector3D& vertex : mesh.vertices) {
            zMin = std::min(zMin, vertex.z());
            zMax = std::max(zMax, vertex.z());
        }
        double minRadialDot = 1.0;
        for (std::size_t face = 0; face < mesh.faces.size(); ++face) {
            for (int corner = 0; corner < 3; ++corner) {
                const QVector3D& normal = shading.cornerNormals[face][static_cast<std::size_t>(corner)];
                if (std::abs(normal.z()) > 0.5f) {
                    continue; // 端面
                }
                const QVector3D& point = mesh.vertices[static_cast<std::size_t>(mesh.faces[face][static_cast<std::size_t>(corner)])];
                const QVector3D radial = QVector3D(point.x(), point.y(), 0.0f).normalized();
                minRadialDot = std::min(minRadialDot, static_cast<double>(QVector3D::dotProduct(normal, radial)));
            }
        }
        bool rimsOnly = !shading.edges.empty();
        for (const auto& edge : shading.edges) {
            const float za = mesh.vertices[static_cast<std::size_t>(edge[0])].z();
            const float zb = mesh.vertices[static_cast<std::size_t>(edge[1])].z();
            const bool bottom = std::abs(za - zMin) < 1e-4f && std::abs(zb - zMin) < 1e-4f;
            const bool top = std::abs(za - zMax) < 1e-4f && std::abs(zb - zMax) < 1e-4f;
            rimsOnly = rimsOnly && (bottom || top);
        }
        std::printf("  cylinder: %zu triangles, %zu edges, min radial dot %.6f\n", mesh.faces.size(), shading.edges.size(), minRadialDot);
        check(minRadialDot > 0.999, "cylinder side: smooth radial normals");
        check(rimsOnly, "cylinder: edges only on the two rims (no lines along the side, no seam)");
    }
    {
        // 圆截面沿螺旋线扫掠（用户反馈的“扫掠复杂曲面”）：曲面内部没有棱线。
        const solid::Result circle = solid::makeCircleProfile(base, 0.3);
        const solid::Result helix = solid::makeHelixPath(base, 2.0, 1.5, 3.0);
        const solid::Result spring = solid::sweep(circle.shape, helix.shape, true, true);
        check(spring.ok(), "helix sweep builds");
        if (spring.ok()) {
            const solid::Tessellation mesh = solid::tessellate(spring.shape, 0.003, 12.0, 40000);
            const auto shading = gt::rendering::computeMeshShading(mesh.vertices, mesh.faces, mesh.faceGroups);
            std::size_t polylineSegments = 0;
            for (const auto& polyline : mesh.edgePolylines) {
                polylineSegments += polyline.size() - 1;
            }
            std::size_t meshEdges = 0;
            std::size_t oldRuleEdges = 0;  // 旧显示规则：相邻三角形夹角 > 10° 即画线
            {
                std::map<std::pair<int, int>, std::vector<std::size_t>> undirected;
                for (std::size_t faceIndex = 0; faceIndex < mesh.faces.size(); ++faceIndex) {
                    const auto& face = mesh.faces[faceIndex];
                    for (int k = 0; k < 3; ++k) {
                        const int a = face[static_cast<std::size_t>(k)];
                        const int b = face[static_cast<std::size_t>((k + 1) % 3)];
                        undirected[{std::min(a, b), std::max(a, b)}].push_back(faceIndex);
                    }
                }
                meshEdges = undirected.size();
                const float cos10 = std::cos(10.0f * static_cast<float>(std::numbers::pi) / 180.0f);
                for (const auto& [edge, faces] : undirected) {
                    if (faces.size() != 2
                        || std::abs(QVector3D::dotProduct(triangleNormal(mesh.vertices, mesh.faces[faces[0]]),
                                                          triangleNormal(mesh.vertices, mesh.faces[faces[1]]))) < cos10) {
                        ++oldRuleEdges;
                    }
                }
            }
            std::printf("  helix sweep: %zu triangles, %zu mesh edges, %zu display edges (old 10-degree rule: %zu), %zu B-rep edge segments\n",
                        mesh.faces.size(), meshEdges, shading.edges.size(), oldRuleEdges, polylineSegments);
            check(shading.edges.size() <= 2 * polylineSegments + 8 && shading.edges.size() * 20 < meshEdges,
                  "helix sweep: display edges follow the B-rep edges only");
        }
    }
    {
        // 厘米级小零件（用户机器人模型的天线球、胸前圆环）：几何工作区显示网格的三角形叉积低于
        // QVector3D::normalized() 的 1e-5 阈值，法向曾被归零，着色器里成 NaN，整块画成黑色。
        int bad = 0;
        std::size_t triangles = 0;
        for (const solid::Shape& shape : {solid::makeSphere(base, 0.02).shape, solid::makeTorus(base, 0.06, 0.012).shape}) {
            const solid::Tessellation mesh = solid::tessellate(shape, 0.003, 12.0, 40000);
            const auto shading = gt::rendering::computeMeshShading(mesh.vertices, mesh.faces, mesh.faceGroups);
            triangles += mesh.faces.size();
            for (std::size_t face = 0; face < mesh.faces.size(); ++face) {
                const auto& f = mesh.faces[face];
                const QVector3D side = QVector3D::crossProduct(mesh.vertices[static_cast<std::size_t>(f[1])] - mesh.vertices[static_cast<std::size_t>(f[0])],
                                                               mesh.vertices[static_cast<std::size_t>(f[2])] - mesh.vertices[static_cast<std::size_t>(f[0])]);
                for (const QVector3D& corner : shading.cornerNormals[face]) {
                    bad += std::abs(corner.length() - 1.0f) < 1.0e-3f && QVector3D::dotProduct(corner, side) > 0.0f ? 0 : 1;
                }
            }
        }
        std::printf("  small sphere + torus: %zu triangles, %d bad corner normals\n", triangles, bad);
        check(triangles > 0 && bad == 0, "centimetre-sized sphere and torus: every corner normal is a unit vector on the outer side");
    }
    {
        gt::modelling::MeshSolid torus;
        QString error;
        gt::modelling::buildLibraryShape(QStringLiteral("torus"), {0, 0, 0, 3.0, 0.5, 48, 24}, QVector3D(0, 0, 0), &torus, &error);
        const auto shading = gt::rendering::computeMeshShading(torus.vertices, torus.faces);
        check(!torus.faces.empty() && shading.edges.empty(), "library torus without face groups: smooth, no crease edges");
    }
    {
        // 刚体运动后复用平滑结构：只按新坐标重算法向，结果等于旋转后的原法向。
        const solid::Tessellation mesh = solid::tessellate(solid::makeCylinder(base, 1.0, 2.0).shape, 0.004, 12.0);
        const auto smoothing = gt::rendering::buildMeshSmoothing(mesh.vertices, mesh.faces, mesh.faceGroups);
        const auto before = gt::rendering::evaluateCornerNormals(smoothing, mesh.vertices, mesh.faces);
        const float c = std::cos(0.7f);
        const float s = std::sin(0.7f);
        const auto rotate = [c, s](const QVector3D& p) { return QVector3D(c * p.x() - s * p.z(), p.y(), s * p.x() + c * p.z()); };
        std::vector<QVector3D> moved;
        for (const QVector3D& vertex : mesh.vertices) {
            moved.push_back(rotate(vertex) + QVector3D(5.0f, -3.0f, 1.0f));
        }
        const auto after = gt::rendering::evaluateCornerNormals(smoothing, moved, mesh.faces);
        double worst = 1.0;
        for (std::size_t face = 0; face < before.size(); ++face) {
            for (std::size_t corner = 0; corner < 3; ++corner) {
                worst = std::min(worst, static_cast<double>(QVector3D::dotProduct(rotate(before[face][corner]), after[face][corner])));
            }
        }
        check(worst > 0.99999, "smoothing structure reused after a rigid motion");
    }
    {
        // 选中高亮的外轮廓：球面没有棱，靠视线下朝前/朝后三角形的交界画出轮廓。
        const solid::Tessellation sphere = solid::tessellate(solid::makeSphere(base, 1.0).shape, 0.004, 12.0);
        const auto smoothing = gt::rendering::buildMeshSmoothing(sphere.vertices, sphere.faces, sphere.faceGroups);
        const auto outlineOf = [&sphere](const gt::rendering::MeshSmoothing& structure, const std::vector<std::array<int, 3>>& faces,
                                         const QVector3D& view, const auto& offAxis) {
            const auto edges = gt::rendering::silhouetteEdges(structure, sphere.vertices, faces, view);
            double worst = 0.0;
            for (const auto& edge : edges) {
                for (const int index : edge) {
                    worst = std::max(worst, static_cast<double>(std::abs(offAxis(sphere.vertices[static_cast<std::size_t>(index)]))));
                }
            }
            return std::make_pair(edges.size(), worst);
        };
        const auto [topCount, topWorst] = outlineOf(smoothing, sphere.faces, QVector3D(0, 0, -1), [](const QVector3D& p) { return p.z(); });
        const auto [sideCount, sideWorst] = outlineOf(smoothing, sphere.faces, QVector3D(0, 1, 0), [](const QVector3D& p) { return p.y(); });
        std::printf("  sphere outline: %zu edges from the top (max |z| %.3f), %zu from the side (max |y| %.3f), %zu crease edges\n",
                    topCount, topWorst, sideCount, sideWorst, smoothing.edges.size());
        check(topCount >= 24 && topWorst < 0.25 && sideCount >= 24 && sideWorst < 0.25,
              "sphere: outline runs along the great circle perpendicular to the view");
        // 绕序不一致的网格（STL 常见）：翻转一半三角形，轮廓不变。
        std::vector<std::array<int, 3>> mixed = sphere.faces;
        for (std::size_t face = 0; face < mixed.size(); face += 2) {
            std::swap(mixed[face][1], mixed[face][2]);
        }
        const auto mixedSmoothing = gt::rendering::buildMeshSmoothing(sphere.vertices, mixed, sphere.faceGroups);
        const auto [mixedCount, mixedWorst] = outlineOf(mixedSmoothing, mixed, QVector3D(0, 0, -1), [](const QVector3D& p) { return p.z(); });
        check(mixedCount == topCount && mixedWorst < 0.25, "sphere with mixed winding: same outline");

        const solid::Tessellation box = solid::tessellate(solid::makeBox(base, 2.0, 1.0, 3.0).shape);
        const auto boxSmoothing = gt::rendering::buildMeshSmoothing(box.vertices, box.faces, box.faceGroups);
        check(gt::rendering::silhouetteEdges(boxSmoothing, box.vertices, box.faces, QVector3D(0.3f, 0.5f, -0.8f).normalized()).empty(),
              "box: outline adds nothing (every outline edge is already a crease edge)");
    }
}

// 几何模块：形体随工程保存（BRep 文本）、拓扑签名、子节点附着位置在修改后的形体上重新求点。
void testPersistenceAndAttachment() {
    const solid::Placement base{QVector3D(0, 0, 0), QVector3D(0, 0, 1)};
    const solid::Result box = solid::makeBox(base, 2.0, 1.0, 1.0);
    {
        const QByteArray data = solid::serializeShape(box.shape);
        const solid::Result back = solid::deserializeShape(data, solid::ShapeKind::Solid);
        check(!data.isEmpty() && back.ok() && back.shape.kind() == solid::ShapeKind::Solid, "box survives BRep text round trip");
        check(near(solid::properties(back.shape).volume, 2.0, 1e-9), "round-tripped box keeps its volume");
        check(solid::topologySignature(back.shape) == solid::topologySignature(box.shape), "round trip keeps the topology");
        const solid::Result helix = solid::makeHelixPath(base, 1.0, 0.4, 3.0);
        const solid::Result helixBack = solid::deserializeShape(solid::serializeShape(helix.shape), solid::ShapeKind::Path);
        check(helixBack.ok() && helixBack.shape.kind() == solid::ShapeKind::Path
                  && solid::topologySignature(helixBack.shape) == solid::topologySignature(helix.shape),
              "path round trip");
        check(!solid::deserializeShape(QByteArray("not a shape"), solid::ShapeKind::Solid).ok(), "garbage is rejected");
    }
    const solid::Result bigBox = solid::makeBox(base, 4.0, 2.0, 2.0);
    const solid::Result filleted = solid::fillet(box.shape, 0.1);
    check(solid::topologySignature(box.shape) == solid::topologySignature(bigBox.shape), "resized box: same topology");
    check(filleted.ok() && solid::topologySignature(box.shape) != solid::topologySignature(filleted.shape), "fillet changes the topology");
    {
        // 顶面上的点（顶面 z = 1，box 底面中心在原点）：附着在面上，换到 4×2×2 的长方体上按面参数对应。
        double distance = -1.0;
        const solid::PointAttachment onTop = solid::attachPoint(box.shape, QVector3D(0.5f, 0.25f, 1.0f), &distance);
        check(onTop.type == solid::PointAttachment::Type::Face && distance < 1e-9, "point on the top face attaches to a face");
        QVector3D mapped;
        check(solid::evaluateAttachment(bigBox.shape, onTop, &mapped), "attachment evaluates on the resized box");
        std::printf("  mapped top-face point (%.4f, %.4f, %.4f)\n", mapped.x(), mapped.y(), mapped.z());
        check((mapped - QVector3D(1.0f, 0.5f, 2.0f)).length() < 1e-5f, "face parameters scale with the face");
        const solid::PointAttachment corner = solid::attachPoint(box.shape, QVector3D(1.0f, 0.5f, 1.0f), &distance);
        check(corner.type == solid::PointAttachment::Type::Vertex, "corner attaches to a vertex");
        check(solid::evaluateAttachment(bigBox.shape, corner, &mapped) && (mapped - QVector3D(2.0f, 1.0f, 2.0f)).length() < 1e-5f,
              "vertex maps to the same vertex of the resized box");
        const solid::PointAttachment edge = solid::attachPoint(box.shape, QVector3D(0.0f, 0.5f, 1.0f), &distance);
        check(edge.type == solid::PointAttachment::Type::Edge && solid::evaluateAttachment(bigBox.shape, edge, &mapped)
                  && (mapped - QVector3D(0.0f, 1.0f, 2.0f)).length() < 1e-5f,
              "edge midpoint maps to the edge midpoint");
        QVector3D nearest;
        check(solid::closestPoint(bigBox.shape, QVector3D(0.0f, 0.0f, 5.0f), &nearest, &distance)
                  && (nearest - QVector3D(0.0f, 0.0f, 2.0f)).length() < 1e-5f && near(distance, 3.0, 1e-9),
              "closest point on the shape");
    }
    {
        // 实体即刚体：点在实体内/上的判断、开口路径端点、按刚体位姿（含镜像）变换实体。
        check(solid::containsPoint(box.shape, QVector3D(0.0f, 0.0f, 0.5f), 1e-6) && solid::containsPoint(box.shape, QVector3D(1.0f, 0.5f, 1.0f), 1e-6)
                  && !solid::containsPoint(box.shape, QVector3D(2.0f, 0.0f, 0.5f), 1e-6),
              "containsPoint: inside and on the surface, not outside");
        QVector3D start;
        QVector3D end;
        const solid::Result line = solid::makeLinePath(QVector3D(0, 0, 0), QVector3D(0, 0, 3));
        check(solid::pathEnds(line.shape, &start, &end) && (start - QVector3D(0, 0, 0)).length() < 1e-6f && (end - QVector3D(0, 0, 3)).length() < 1e-6f,
              "line ends");
        const solid::Result open = solid::makePolylinePath({QVector3D(0, 0, 0), QVector3D(1, 0, 0), QVector3D(1, 1, 0)}, false);
        const solid::Result closed = solid::makePolylinePath({QVector3D(0, 0, 0), QVector3D(1, 0, 0), QVector3D(1, 1, 0)}, true);
        check(solid::pathEnds(open.shape, &start, &end) && (start - QVector3D(0, 0, 0)).length() < 1e-6f && (end - QVector3D(1, 1, 0)).length() < 1e-6f,
              "open polyline ends");
        check(!solid::pathEnds(closed.shape, &start, &end) && !solid::pathEnds(solid::makeCirclePath(base, 1.0).shape, &start, &end),
              "closed paths have no ends");
        const solid::Result mirrored = solid::transformedRigid(box.shape, {-1, 0, 0, 0, 1, 0, 0, 0, 1}, {4, 0, 0});
        const solid::Properties props = solid::properties(mirrored.shape);
        check(mirrored.ok() && near(props.volume, 2.0, 1e-9) && near(props.boundsMin.x(), 3.0, 1e-6) && near(props.boundsMax.x(), 5.0, 1e-6),
              "rigid transform with a mirror keeps an outward solid");
    }
}

} // namespace

int main(int argc, char** argv) {
    QCoreApplication app(argc, argv);
    testLibrary();
    testKernel();
    testSlice();
    testTrim();
    testRegion();
    testFacePlacement();
    testShading();
    testPersistenceAndAttachment();
    std::printf("\n%s: %d failure(s)\n", failures == 0 ? "ALL PASSED" : "FAILED", failures);
    return failures == 0 ? 0 : 1;
}
