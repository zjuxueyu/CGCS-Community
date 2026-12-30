#include "model/GuiModel.h"
#include "model/MembraneCuttingPatternService.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <iostream>
#include <set>
#include <stdexcept>
#include <vector>

namespace {
using namespace gt::model;
using Service = MembraneCuttingPatternService;
using Mode = MembraneCuttingLineMode;
using gt::math::Vector3;

void check(bool ok, const QString& message) {
    if (!ok) {
        throw std::runtime_error(message.toStdString());
    }
}

struct Fixture {
    GuiModel model;
    int n;
    std::vector<int> nodes, all, lower;

    int node(int i, int j) const {
        return nodes[static_cast<std::size_t>(j * (n + 1) + i)];
    }

    Fixture(int count, double sag) : n(count) {
        auto guard = model.beginBulkMutation();
        for (int j = 0; j <= n; ++j) {
            for (int i = 0; i <= n; ++i) {
                const double u = double(i) / n, v = double(j) / n;
                Vector3 p(12 * u, 12 * v, sag * (2 * u - 1) * (2 * v - 1));
                const int id = model.addSingleNodePrecise("N", p);
                nodes.push_back(model.findGeneralizedNode(id)->subnodes.front().id);
            }
        }
        for (int j = 0; j < n; ++j) {
            for (int i = 0; i < n; ++i) {
                const int a = node(i, j), b = node(i + 1, j);
                const int c = node(i + 1, j + 1), d = node(i, j + 1);
                const auto add = [&](int p, int q, int r) {
                    const int id = model.addMembraneElement("M", {p, q, r}, 0, 120000, 3000,
                                                           0.3, {}, 0.0, 1.2e8, 0.001, 0.0);
                    check(id > 0, "triangle creation");
                    all.push_back(id);
                    if (j < n / 2) {
                        lower.push_back(id);
                    }
                };
                if ((i + j) % 2 == 0) {
                    add(a, b, c);
                    add(a, c, d);
                } else {
                    add(a, b, d);
                    add(b, c, d);
                }
            }
        }
    }
};

void checkCoverage(const MembraneCuttingPatternResult& result, std::vector<int> expected) {
    std::vector<int> ids;
    std::set<QString> names;
    for (const auto& panel : result.panels) {
        check(names.insert(panel.name).second, "panel names are unique");
        for (const auto& tri : panel.triangles) {
            ids.push_back(tri.sourceElementId);
        }
    }
    std::sort(ids.begin(), ids.end());
    std::sort(expected.begin(), expected.end());
    check(ids == expected, "each source triangle appears once");
}

void addCable(Fixture& f, int x, int last) {
    std::vector<int> path;
    for (int j = 0; j <= last; ++j) path.push_back(f.node(x, j));
    QString error;
    check(f.model.addElement("Ridge", path, 1, "Cable", 100000., 0., 0., 0., &error) > 0, error);
}

void addBeamRow(Fixture& f, int y, bool enabled) {
    for (int i = 0; i < f.n; ++i) {
        // Alternating element orientation must not split the continuous path.
        int a = f.node(i, y), b = f.node(i + 1, y);
        if (i % 2) std::swap(a, b);
        check(f.model.addBeamElement("Beam", a, b, 2.e11, .01, 1.e-5, 1.e-5, 2.e-5, 7850., .3, enabled) > 0,
              "beam creation");
    }
}

void checkPartitions(const Fixture& f, const MembraneCuttingPatternResult& result, bool vertical, bool horizontal) {
    // Each cell contributes its two source triangles, indexed in row-major order.
    const int lines = int(vertical) + int(horizontal);
    const int edges = f.n * lines;
    const int pieces = (vertical ? 2 : 1) * (horizontal ? 2 : 1);
    check(result.partitionCount == pieces && int(result.panels.size()) == pieces, "one panel per region");
    check(result.cutLineCount == lines, "count continuous internal paths rather than individual edges");
    check(result.partitionBoundaryEdges == edges && result.seamMatchedEdges == edges &&
          result.sharedBoundaryUndirectedEdges == edges, "only internal structural edges are paired");
    check(result.sharedBoundaryDirectedEdges == 2 * edges && result.sharedBoundaryTotalEdges == 4*f.n + 2*edges,
          "each seam contributes two boundary sides");
    checkCoverage(result, f.all);
    std::vector<std::set<int>> expected(pieces), actual;
    for (int j = 0; j < f.n; ++j) {
        for (int i = 0; i < f.n; ++i) {
            const int col = vertical && i >= f.n / 2;
            const int row = horizontal && j >= f.n / 2;
            auto& ids = expected[row * (vertical ? 2 : 1) + col];
            const int start = 2 * (j * f.n + i);
            ids.insert(f.all[start]);
            ids.insert(f.all[start + 1]);
        }
    }
    for (const auto& panel : result.panels) {
        auto& ids = actual.emplace_back();
        for (const auto& tri : panel.triangles) ids.insert(tri.sourceElementId);
    }
    std::sort(expected.begin(), expected.end());
    std::sort(actual.begin(), actual.end());
    check(actual == expected, "each panel follows its exact structural boundaries");
}

void checkPreview(const Fixture& f, const MembraneCuttingPatternOptions& options, bool vertical, bool horizontal) {
    QString error;
    MembraneCuttingPatternPreview preview;
    check(Service::buildPreview(f.model, f.all, options, &preview, &error), error);
    std::set<std::array<int, 4>> expected;
    const int mid = f.n / 2;
    for (int i = 0; i < f.n; ++i) {
        if (vertical) expected.insert({mid, i, mid, i + 1});
        if (horizontal) expected.insert({i, mid, i + 1, mid});
    }
    for (const auto& plane : preview.planes) {
        for (const auto& edge : plane.intersectionSegments) {
            auto a = edge[0], b = edge[1];
            if (a.x() > b.x() || a.y() > b.y()) std::swap(a, b);
            const std::array<int, 4> key{int(a.x()), int(a.y()), int(b.x()), int(b.y())};
            check(a == Vector3(key[0], key[1], 0.) && b == Vector3(key[2], key[3], 0.) &&
                  expected.erase(key) == 1, "preview contains only original shared edges, once each");
        }
    }
    check(expected.empty(), "preview includes every internal structural edge");
}

void testStructuralPartitions(bool cable, bool beams) {
    Fixture f(12, 0.);
    if (cable) addCable(f, 6, f.n);
    if (beams) addBeamRow(f, 6, true);
    QString error;
    MembraneCuttingPatternOptions options;
    options.stripWidth = 20.;
    options.relaxationIterations = 30;
    MembraneCuttingPatternResult full;
    check(Service::build(f.model, f.all, options, &full, &error), error);
    check(full.panels.size() == 1, "unchecked mode retains one connected membrane");
    options.partitionByStructure = true;
    MembraneCuttingPatternResult result;
    check(Service::build(f.model, f.all, options, &result, &error), error);
    checkPartitions(f, result, cable, beams);
    GuiModel draft;
    MembraneCuttingCutBackModelSummary summary;
    check(Service::buildCutBackDraftModel(f.model, f.all, result, &draft, &summary, &error), error);
    check(summary.membraneElements == 288 && summary.staleSourceMembranes == 0, "complete cut-back");
    for (int id : f.nodes) {
        check((draft.findSubnode(id)->preciseLocalCoord - f.model.findSubnode(id)->preciseLocalCoord).norm()
                  < 1.0e-12, "structural seams stay fixed");
    }

    // The group border crosses a sheet with no structural lines and the cable-only case.
    f.model.setElementGroups({{1, "All", "element", f.all, {}}, {2, "Lower", "element", f.lower, {}}});
    for (const auto mode : {Mode::Planar, Mode::Geodesic}) {
        options.lineMode = mode;
        options.stripWidth = mode == Mode::Planar ? .01 : 3.2;
        options.directionAngle = mode == Mode::Planar ? 1.183 : -.732;
        MembraneCuttingInteractiveOptions interactive;
        interactive.lineMode = mode;
        interactive.directionAngle = options.directionAngle;
        check(Service::materializeAutoCutLineSeeds(f.model, f.all, options, &interactive.manualLines, &error), error);
        check(int(interactive.manualLines.size()) == int(cable) + int(beams), "editable paths match automatic cuts");
        MembraneCuttingPatternResult changed;
        check(Service::buildInteractive(f.model, f.all, options, interactive, &changed, &error), error);
        checkPartitions(f, changed, cable, beams);
        check(std::abs(changed.totalArea2d - result.totalArea2d) < 1.e-7, "net cut area is independent of strip settings");
        GuiModel variant;
        check(Service::buildCutBackDraftModel(f.model, f.all, changed, &variant, nullptr, &error), error);
        for (int id : f.all) {
            const auto& expected = draft.findElement(id)->referenceMetric;
            const auto& actual = variant.findElement(id)->referenceMetric;
            for (int k = 0; k < 3; ++k) {
                check(std::abs(expected[k] - actual[k]) < 1.e-7, "every cut-back triangle retains the same dimensions");
            }
        }
        checkPreview(f, options, cable, beams);
        MembraneCuttingDebugStepResult debug;
        check(Service::buildDebugStep(f.model, f.all, options, &interactive, MembraneCuttingDebugStep::PanelMeshing,
                                      &debug, &error), error);
        checkPartitions(f, debug.previewResult, cable, beams);
    }
}

void testExcludedEdges() {
    Fixture f(12, 0.);
    addCable(f, 0, f.n); // outer edge
    addCable(f, 3, 4);   // ends inside the sheet without separating any panels
    addBeamRow(f, 6, false);
    check(f.model.addElement("Unconnected span", f.node(8, 0), f.node(8, f.n), 1, "Cable", 100000., 12.) > 0,
          "cable spans the membrane without sharing whole mesh edges");
    for (int j = 0; j < f.n; ++j) {
        check(f.model.addElement("Strut", f.node(9, j), f.node(9, j+1), 1, "Strut", 100000., 1.) > 0,
              "strut creation");
    }
    MembraneCuttingPatternOptions options;
    options.partitionByStructure = true;
    options.stripWidth = .2;
    options.relaxationIterations = 30;
    QString error;
    MembraneCuttingPatternResult result;
    check(Service::build(f.model, f.all, options, &result, &error), error);
    checkPartitions(f, result, false, false);
    checkPreview(f, options, false, false);
}

MembraneCuttingManualLineSeed line(double u0, double v0, double u1, double v1) {
    MembraneCuttingManualLineSeed seed;
    seed.lineMode = Mode::Planar;
    seed.hasUv = true;
    seed.startU = u0;
    seed.startV = v0;
    seed.endU = u1;
    seed.endV = v1;
    return seed;
}

// Both endpoints are on a cable which takes a two-metre detour across a flat sheet.
void testTwoPicksOnBentCable() {
    Fixture f(12, 0.);
    std::vector<int> cable;
    for (int j = 0; j <= 4; ++j) cable.push_back(f.node(6, j));
    cable.push_back(f.node(7, 4));
    for (int j = 4; j <= 8; ++j) cable.push_back(f.node(8, j));
    cable.push_back(f.node(7, 8));
    for (int j = 8; j <= 12; ++j) cable.push_back(f.node(6, j));
    QString error;
    check(f.model.addElement("Bent", cable, 1, "Cable", 100000., 0., 0., 0., &error) > 0, error);
    MembraneCuttingPatternOptions op;
    MembraneCuttingInteractiveOptions io;
    MembraneCuttingInteractivePreview preview;
    check(Service::buildInteractivePreview(f.model, f.all, io, &preview, &error), error);
    MembraneCuttingManualLineSeed seed;
    for (const auto& point : preview.boundaryPoints) {
        if (point.xyz.isApprox(Vector3(6, 0, 0))) seed.startPointId = point.id;
        if (point.xyz.isApprox(Vector3(6, 12, 0))) seed.endPointId = point.id;
    }
    check(seed.startPointId && seed.endPointId, "both cable endpoints are pickable");
    MembraneCuttingDebugStepResult debug;
    for (auto mode : {Mode::Geodesic, Mode::Planar}) {
        op.lineMode = io.lineMode = seed.lineMode = mode;
        io.manualLines = {seed};
        check(Service::buildDebugStep(f.model, f.all, op, &io, MembraneCuttingDebugStep::PanelMeshing,
                                      &debug, &error), error);
        const auto& r = debug.previewResult;
        check(r.panels.size() == 2 && r.cutLineCount == 1 && r.seamMatchedEdges == 12,
              "manual line follows the selected line type between the two cable endpoints");
        for (const auto& panel : r.panels)
            check(panel.triangles.size() == 144, "manual cut halves the sheet along the straight path");
    }
    op.partitionByStructure = true;
    check(Service::buildDebugStep(f.model, f.all, op, nullptr, MembraneCuttingDebugStep::PanelMeshing,
                                  &debug, &error), error);
    const auto& r = debug.previewResult;
    check(r.panels.size() == 2 && r.cutLineCount == 1 && r.seamMatchedEdges == 16,
          "structural partition follows all 16 cable segments instead of the 12-edge shortcut");

    // Add an independent beam, delete it from the editable list, and use the
    // *bend* of the remaining cable as a host for a new hand-drawn branch.
    addBeamRow(f, 2, true);
    op.relaxationIterations = 20;
    auto& lines = io.manualLines;
    check(Service::materializeAutoCutLineSeeds(f.model, f.all, op, &lines, &error), error);
    check(lines.size() == 2, "one cable and one continuous beam replace the old seed list");
    MembraneCuttingInteractivePreviewCache cache;
    const auto refresh = [&] {
        check(Service::buildInteractivePreview(f.model, f.all, io, &preview, &error, false, 0, &cache), error);
        check(preview.manualLines.size() == lines.size(), "preview reflects edited list");
        for (std::size_t i = 0; i < lines.size(); ++i)
            check(preview.manualLines[i].seedIndex == int(i), "pick indices follow the edited list");
    };
    refresh();
    const auto beam = std::find_if(lines.begin(), lines.end(), [&](const auto& s) {
        return std::find(s.structuralSubnodes.begin(), s.structuralSubnodes.end(), f.node(0, 2))
            != s.structuralSubnodes.end();
    });
    check(beam != lines.end(), "beam is selectable");
    const auto savedBeam = *beam;
    lines.erase(beam);
    refresh();
    const auto& path = lines.front().structuralSubnodes;
    check(lines.front().hasUv && lines.front().lineMode == Mode::Custom &&
              (path == cable || std::equal(path.begin(), path.end(), cable.rbegin(), cable.rend())),
          "cable seed retains the entire ordered chain");
    const auto& host = preview.manualLines.front();
    check(host.polyline.size() == path.size(), "cable preview has every original vertex");
    for (std::size_t i = 0; i < path.size(); ++i)
        check(host.polyline[i].isApprox(f.model.findSubnode(path[i])->preciseLocalCoord), "preview follows bends");
    const auto pick = [](const auto& points, const Vector3& target) {
        const auto it = std::find_if(points.begin(), points.end(), [&](const auto& p) { return p.xyz.isApprox(target); });
        check(it != points.end(), "expected selectable control point");
        return *it;
    };
    const auto left = pick(preview.boundaryPoints, Vector3(0, 6, 0));
    const auto middle = pick(host.controlPoints, Vector3(8, 6, 0));
    const auto right = pick(preview.boundaryPoints, Vector3(12, 6, 0));
    check(!middle.onBoundary && middle.ownerLineId == host.id, "bend is a branch target");

    const auto verifyEdit = [&](int seams, const std::vector<int>& triangleCounts) {
        refresh();
        check(Service::buildDebugStep(f.model, f.all, op, &io, MembraneCuttingDebugStep::PanelMeshing,
                                      &debug, &error), error);
        MembraneCuttingPatternResult result;
        check(Service::buildInteractive(f.model, f.all, op, io, &result, &error), error);
        for (const auto* edit : {&debug.previewResult, &result}) {
            checkCoverage(*edit, f.all);
            check(edit->cutLineCount == int(lines.size()) && edit->seamMatchedEdges == seams,
                  QStringLiteral("expected %1 lines and %2 seam edges, got %3 and %4")
                      .arg(lines.size()).arg(seams).arg(edit->cutLineCount).arg(edit->seamMatchedEdges));
            std::vector<int> sizes;
            for (const auto& p : edit->panels) sizes.push_back(int(p.triangles.size()));
            std::sort(sizes.begin(), sizes.end());
            check(sizes == triangleCounts, QStringLiteral("wrong panel sizes for %1 seam edges").arg(seams));
        }
    };
    verifyEdit(16, {128, 160});
    lines.push_back(line(left.u, left.v, middle.u, middle.v));
    lines.back().endOnBoundary = false;
    verifyEdit(24, {80, 80, 128});
    // Deleting the host must not extend a dangling branch across the sheet,
    // or move its end to a different cable on the far side.
    const auto savedCable = lines.front();
    lines.erase(lines.begin());
    verifyEdit(0, {288});
    lines.insert(lines.begin(), savedBeam);
    verifyEdit(12, {48, 240});
    lines.front() = savedCable;
    lines.back() = line(left.u, left.v, right.u, right.v);
    lines.back().lineMode = Mode::Geodesic;
    verifyEdit(28, {64, 64, 80, 80});
    lines.clear();
    verifyEdit(0, {288}); // An explicit empty list must not regenerate either structural path.
}

void testPlanarBranch() {
    Fixture f(24, 2.4);
    MembraneCuttingPatternOptions op;
    op.lineMode = Mode::Planar;
    op.stripWidth = 5.0;
    op.relaxationIterations = 10;
    QString error;
    for (bool reverse : {false, true}) {
        MembraneCuttingInteractiveOptions io;
        io.lineMode = Mode::Planar;
        auto branch = reverse ? line(0, 0, -1, 6) : line(-1, 6, 0, 0);
        branch.startOnBoundary = !reverse;
        branch.endOnBoundary = reverse;
        io.manualLines = {line(-6, -1, 6, 1), branch};
        MembraneCuttingInteractivePreview preview;
        check(Service::buildInteractivePreview(f.model, f.all, io, &preview, &error), error);
        check(preview.manualLines.size() == 2, "T preview has two lines");
        const auto& path = preview.manualLines[1].polyline;
        check(((reverse ? path.front() : path.back()) - Vector3(6, 6, 0)).norm() < 1.0e-6,
              "T preview ends on host");
        MembraneCuttingDebugStepResult debug;
        check(Service::buildDebugStep(f.model, f.all, op, &io, MembraneCuttingDebugStep::PanelMeshing,
                                      &debug, &error), error);
        MembraneCuttingPatternResult result;
        check(Service::buildInteractive(f.model, f.all, op, io, &result, &error), error);
        check(result.panels.size() == 3 && result.cutLineCount == 2, "plane branch must not cut through host");
        check(debug.previewResult.panels.size() == result.panels.size(), "debug matches panel count");
        for (std::size_t i = 0; i < result.panels.size(); ++i) {
            check(debug.previewResult.panels[i].sourceElementIds == result.panels[i].sourceElementIds,
                  "debug uses the same split topology");
        }
        checkCoverage(result, f.all);
    }
}

void testProtectedSnapNodes() {
    Fixture f(12, 0.);
    for (int i = 0; i <= f.n; ++i) {
        check(f.model.addSupportConstraint("Support", f.node(i, 0), {true, true, true},
                                           QVector3D(float(i), 0, 0)) > 0, "fixed lower edge");
    }
    MembraneCuttingPatternOptions op;
    op.lineMode = Mode::Planar;
    op.directionAngle = .7;
    op.stripWidth = 3.2;
    MembraneCuttingDebugStepResult debug;
    QString error;
    check(Service::buildDebugStep(f.model, f.lower, op, nullptr, MembraneCuttingDebugStep::PanelMeshing,
                                  &debug, &error), error);
    bool support = false, unselected = false, snapped = false;
    for (const auto& move : debug.previewResult.debugSnapMoves) {
        const auto& point = move[0];
        const double length = (point - move[1]).norm();
        if (point.y() == 0. || point.y() == 6.) {
            check(length < 1.e-12, "support and unselected shared nodes cannot move during splitting");
            support |= point.y() == 0.;
            unselected |= point.y() == 6.;
        } else {
            snapped |= length > 1.e-6;
        }
    }
    check(support && unselected && snapped, "oblique cuts encounter both locked edges and snap free nodes");
    checkCoverage(debug.previewResult, f.lower);
}
} // namespace

int main() {
    try {
        testStructuralPartitions(false, false);
        testStructuralPartitions(true, false);
        testStructuralPartitions(false, true);
        testStructuralPartitions(true, true);
        testExcludedEdges();
        testTwoPicksOnBentCable();
        testPlanarBranch();
        testProtectedSnapNodes();
        std::cout << "PASS membrane partitions and planar branches\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "FAIL " << error.what() << '\n';
        return 1;
    }
}
