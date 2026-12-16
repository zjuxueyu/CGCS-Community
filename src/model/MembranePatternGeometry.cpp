#include "model/MembranePatternGeometry.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <map>
#include <set>
#include <utility>

namespace gt::model {

namespace {

std::pair<double, double> vertexPosition(const MembranePatternPanel& panel, int index, bool flat) {
    const MembranePatternVertex& vertex = panel.vertices[static_cast<std::size_t>(index)];
    return flat ? std::pair<double, double>{vertex.x, vertex.y}
                : std::pair<double, double>{vertex.u, vertex.v};
}

bool pointInLoop(const MembranePatternPanel& panel,
                 const std::vector<int>& loop,
                 std::pair<double, double> point,
                 bool flat) {
    bool inside = false;
    const std::size_t count = loop.size();
    for (std::size_t i = 0, j = count - 1; i < count; j = i++) {
        const auto [xi, yi] = vertexPosition(panel, loop[i], flat);
        const auto [xj, yj] = vertexPosition(panel, loop[j], flat);
        if ((yi > point.second) != (yj > point.second)) {
            const double xCross = xj + (point.second - yj) * (xi - xj) / (yi - yj);
            if (point.first < xCross) {
                inside = !inside;
            }
        }
    }
    return inside;
}

} // namespace

double membranePatternLoopSignedArea(const MembranePatternPanel& panel,
                                     const std::vector<int>& loop,
                                     bool flat) {
    double twiceArea = 0.0;
    const std::size_t count = loop.size();
    for (std::size_t i = 0; i < count; ++i) {
        const auto [x0, y0] = vertexPosition(panel, loop[i], flat);
        const auto [x1, y1] = vertexPosition(panel, loop[(i + 1) % count], flat);
        twiceArea += x0 * y1 - x1 * y0;
    }
    return 0.5 * twiceArea;
}

std::vector<std::vector<int>> membranePatternBoundaryLoops(const MembranePatternPanel& panel,
                                                           bool flat) {
    const int vertexCount = static_cast<int>(panel.vertices.size());
    std::map<std::pair<int, int>, int> edgeUseCount;
    for (const MembranePatternTriangle& triangle : panel.triangles) {
        for (int local = 0; local < 3; ++local) {
            int a = triangle.vertexIndices[static_cast<std::size_t>(local)];
            int b = triangle.vertexIndices[static_cast<std::size_t>((local + 1) % 3)];
            if (a == b || a < 0 || b < 0 || a >= vertexCount || b >= vertexCount) {
                continue;
            }
            if (a > b) {
                std::swap(a, b);
            }
            ++edgeUseCount[{a, b}];
        }
    }
    std::map<int, std::vector<int>> adjacency;
    for (const auto& [edge, count] : edgeUseCount) {
        if (count == 1) {
            adjacency[edge.first].push_back(edge.second);
            adjacency[edge.second].push_back(edge.first);
        }
    }

    // 沿未用过的边界边走环。非流形顶点（两环相切）处任取一条未用边即可。
    std::set<std::pair<int, int>> usedEdges;
    const auto edgeKey = [](int a, int b) {
        return a < b ? std::pair<int, int>{a, b} : std::pair<int, int>{b, a};
    };
    std::vector<std::vector<int>> loops;
    for (const auto& [start, neighbours] : adjacency) {
        for (int first : neighbours) {
            if (usedEdges.count(edgeKey(start, first)) != 0) {
                continue;
            }
            std::vector<int> loop{start};
            usedEdges.insert(edgeKey(start, first));
            int current = first;
            bool closed = false;
            while (loop.size() <= adjacency.size() + 1) {
                if (current == start) {
                    closed = true;
                    break;
                }
                loop.push_back(current);
                int next = -1;
                for (int candidate : adjacency[current]) {
                    if (usedEdges.count(edgeKey(current, candidate)) == 0) {
                        next = candidate;
                        break;
                    }
                }
                if (next < 0) {
                    break;
                }
                usedEdges.insert(edgeKey(current, next));
                current = next;
            }
            if (closed && loop.size() >= 3) {
                loops.push_back(std::move(loop));
            }
        }
    }
    if (loops.empty()) {
        return loops;
    }

    std::stable_sort(loops.begin(), loops.end(), [&](const auto& a, const auto& b) {
        return std::abs(membranePatternLoopSignedArea(panel, a, flat))
               > std::abs(membranePatternLoopSignedArea(panel, b, flat));
    });
    for (std::size_t idx = 0; idx < loops.size(); ++idx) {
        std::vector<int>& loop = loops[idx];
        const bool isHole =
            idx > 0 && pointInLoop(panel, loops.front(), vertexPosition(panel, loop.front(), flat), flat);
        const double area = membranePatternLoopSignedArea(panel, loop, flat);
        if ((isHole && area > 0.0) || (!isHole && area < 0.0)) {
            std::reverse(loop.begin() + 1, loop.end());
        }
    }
    return loops;
}

void rebuildMembranePatternOutline(MembranePatternPanel* panel) {
    if (panel == nullptr) {
        return;
    }
    panel->outline.clear();
    panel->outlineIndices.clear();
    panel->holes.clear();
    panel->holeIndices.clear();
    const std::vector<std::vector<int>> loops = membranePatternBoundaryLoops(*panel, true);
    for (std::size_t idx = 0; idx < loops.size(); ++idx) {
        std::vector<MembranePatternVertex> points;
        points.reserve(loops[idx].size());
        for (int vertexIndex : loops[idx]) {
            points.push_back(panel->vertices[static_cast<std::size_t>(vertexIndex)]);
        }
        if (idx == 0) {
            panel->outline = std::move(points);
            panel->outlineIndices = loops[idx];
        } else {
            panel->holes.push_back(std::move(points));
            panel->holeIndices.push_back(loops[idx]);
        }
    }
}

} // namespace gt::model
