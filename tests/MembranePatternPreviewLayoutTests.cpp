#include "dialogs/MembranePatternPreviewLayout.h"
#include "model/MembraneCuttingPatternService.h"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <vector>

namespace {
using namespace gt::model;
using gt::ui::layoutMembranePatterns;
using Result = MembraneCuttingPatternResult;
using Polygon = std::vector<QPointF>;

void check(bool pass, const char* msg) {
    if (!pass) throw std::runtime_error(msg);
}

void addPanel(Result& r, int id, double degrees, const Polygon& shape, bool reverseFrame = false) {
    auto& p = r.panels.emplace_back();
    p.index = id;
    p.partitionIndex = ++r.partitionCount;
    p.name = QString::number(id);
    QTransform local;
    local.translate(-.81 * id, 1.4 * id);
    local.rotate(degrees);
    if (reverseFrame) local.scale(1., -1.);
    for (const auto& point : shape) {
        auto& v = p.vertices.emplace_back();
        v.xyz = r.origin + point.x() * r.axisU + point.y() * r.axisV;
        const auto q = local.map(point);
        v.x = v.u = q.x();
        v.y = v.v = q.y();
        v.anchorKey = 1 + int(point.x()) + 10 * int(point.y());
        p.outlineIndices.push_back(int(p.outline.size()));
        p.outline.push_back(v);
    }
    for (int i = 2; i < int(shape.size()); ++i) {
        p.triangles.emplace_back().vertexIndices = {0, i - 1, i};
    }
}

// A strictly separating edge normal demonstrates a gap even between triangles
// whose bounding boxes overlap.
bool separated(const Polygon& a, const Polygon& b) {
    for (std::size_t i = 0; i < a.size(); ++i) {
        const auto edge = a[(i + 1) % a.size()] - a[i];
        if (std::all_of(b.begin(), b.end(), [&](QPointF p) {
                const auto d = p - a[i];
                return edge.x()*d.y() - edge.y()*d.x() < -1.e-7;
            })) return true;
    }
    return false;
}

void verify(const Result& r) {
    const auto layout = layoutMembranePatterns(r);
    const auto repeat = layoutMembranePatterns(r);
    check(layout.placements.size() == r.panels.size() && repeat.placements.size() == r.panels.size(), "panel count");
    const auto bounds = layout.bounds.adjusted(-1.e-8, -1.e-8, 1.e-8, 1.e-8);
    std::vector<Polygon> placed;
    std::vector<QPointF> centers, original;
    for (std::size_t i = 0; i < r.panels.size(); ++i) {
        const auto& slot = layout.placements[i];
        check(slot.transform == repeat.placements[i].transform && slot.labelCenter == repeat.placements[i].labelCenter,
              "layout changes on repaint");
        check(std::abs(std::abs(slot.transform.determinant()) - 1.) < 1.e-8, "scaled");
        check(bounds.contains(slot.labelCenter), "label outside layout");
        auto& points = placed.emplace_back();
        QPointF sum, source;
        for (const auto& v : r.panels[i].vertices) {
            const auto d = (v.xyz - r.origin).eval();
            const QPointF ref(d.dot(r.axisU), d.dot(r.axisV));
            const auto point = slot.transform.map(QPointF(v.x, v.y));
            check(bounds.contains(point), "cropped vertex");
            if (!points.empty()) {
                const auto error = (point - ref) - (sum - source) / double(points.size());
                check(error.manhattanLength() < 1.e-7, "wrong orientation or distortion");
            }
            points.push_back(point);
            sum += point;
            source += ref;
        }
        centers.push_back(sum / double(points.size()));
        original.push_back(source / double(points.size()));
        for (std::size_t j = 0; j < i; ++j) {
            check(separated(points, placed[j]) || separated(placed[j], points), "touching or overlapping pieces");
            const auto before = original[i] - original[j], after = centers[i] - centers[j];
            if (std::abs(before.x()) > 1.e-6) check(before.x()*after.x() > 0., "wrong left/right order");
            if (std::abs(before.y()) > 1.e-6) check(before.y()*after.y() > 0., "wrong top/bottom order");
        }
    }
}
} // namespace

int main() {
    try {
        Result r;
        r.partitionCount = 0;
        r.origin = gt::math::Vector3(13., -20., 8.);
        r.axisU = gt::math::Vector3::UnitY();
        r.axisV = gt::math::Vector3::UnitZ();
        r.axisN = gt::math::Vector3::UnitX();
        verify(r);
        addPanel(r, 17, 31., {{2,2},{4,2},{4,4},{2,4}});
        verify(r);
        addPanel(r, 3, -90., {{0,0},{2,0},{2,2},{0,2}});
        // Independently unfolded patches can use opposite local normals.
        addPanel(r, 51, 175., {{2,0},{4,0},{4,2},{2,2}}, true);
        addPanel(r, 2, -62., {{0,2},{2,2},{0,4}});
        addPanel(r, 9, 87., {{2,2},{2,4},{0,4}}, true);
        verify(r);
        std::reverse(r.panels.begin(), r.panels.end());
        for (auto& p : r.panels) p.index = p.partitionIndex = 100 - p.index;
        verify(r);
        std::cout << "PASS membrane preview layout\n";
        return 0;
    } catch (const std::exception& ex) {
        std::cerr << "FAIL " << ex.what() << '\n';
        return 1;
    }
}
