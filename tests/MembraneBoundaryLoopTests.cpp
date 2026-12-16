#include "model/MembraneBoundaryLoopService.h"

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <iostream>
#include <map>
#include <random>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace {
using namespace gt::model;
using Edge = MembraneBoundaryGraphEdge;
using EdgeKey = std::pair<int, int>;
using LoopKey = std::vector<EdgeKey>;
using LoopSet = std::set<LoopKey>;
std::size_t checks = 0;
int failedCases = 0;

void require(bool condition, const std::string& message) {
    ++checks;
    if (!condition) throw std::runtime_error(message);
}

EdgeKey key(int a, int b) { return std::minmax(a, b); }
LoopKey cycleKey(const std::vector<int>& nodes) {
    LoopKey result;
    for (std::size_t i = 0; i < nodes.size(); ++i)
        result.push_back(key(nodes[i], nodes[(i + 1) % nodes.size()]));
    std::sort(result.begin(), result.end());
    return result;
}

LoopSet validate(const std::vector<Edge>& edges, const MembraneBoundaryLoopResult& result) {
    LoopSet found;
    for (const auto& loop : result.loops) {
        require(loop.edgeIndices.size() >= 3, "a candidate needs at least three original edges");
        require(loop.edgeIndices.size() == loop.subnodeIds.size(), "edge/node order has matching lengths");
        const std::set<int> vertices(loop.subnodeIds.begin(), loop.subnodeIds.end());
        require(vertices.size() == loop.subnodeIds.size(), "candidate is simple and omits repeated closing node");
        std::set<int> usedEdges;
        for (std::size_t i = 0; i < loop.edgeIndices.size(); ++i) {
            const int edgeIndex = loop.edgeIndices[i];
            require(edgeIndex >= 0 && edgeIndex < static_cast<int>(edges.size()), "candidate points to original input edge");
            require(usedEdges.insert(edgeIndex).second, "candidate does not repeat an edge");
            const auto& edge = edges[static_cast<std::size_t>(edgeIndex)];
            require(key(edge.firstSubnodeId, edge.secondSubnodeId)
                        == key(loop.subnodeIds[i], loop.subnodeIds[(i + 1) % loop.subnodeIds.size()]),
                    "original edge orientation is consistent with returned node sequence");
        }
        require(found.insert(cycleKey(loop.subnodeIds)).second, "candidate set does not repeat a cycle");
    }
    return found;
}

MembraneBoundaryLoopResult expectLoops(const std::string& label, const std::vector<Edge>& edges,
                                      const LoopSet& expected,
                                      const MembraneBoundaryLoopOptions& options = {}) {
    const auto start = std::chrono::steady_clock::now();
    auto result = MembraneBoundaryLoopService::find(edges, options);
    const double elapsedMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
    std::cout << label << ": edges=" << edges.size() << " loops=" << result.loops.size()
              << " work=" << result.searchWork << " searches=" << result.pathSearches
              << " wedges=" << result.wedgePairs << " elapsed_ms=" << elapsedMs
              << " truncated=" << result.truncated << '\n';
    const auto actual = validate(edges, result);
    require(!result.truncated, label + " must complete within its declared budget");
    require(actual == expected, label + " must return exactly the elementary faces, without combined outer cycles");
    return result;
}

std::vector<Edge> ring(int count, int firstId = 1) {
    std::vector<Edge> result;
    for (int i = 0; i < count; ++i) result.push_back({firstId + i, firstId + (i + 1) % count});
    return result;
}
LoopKey ringKey(int count, int firstId = 1) {
    std::vector<int> nodes;
    for (int i = 0; i < count; ++i) nodes.push_back(firstId + i);
    return cycleKey(nodes);
}

struct Fixture {
    std::vector<Edge> edges;
    LoopSet expected;
};

Fixture decoratedSquare() {
    Fixture fixture{ring(4), {ringKey(4)}};
    for (int i = 0; i < 4; ++i) {
        const int a = i + 1, b = (i + 1) % 4 + 1, outside = i + 5;
        fixture.edges.push_back({a, outside});
        fixture.edges.push_back({outside, b});
        fixture.expected.insert(cycleKey({a, outside, b}));
    }
    return fixture;
}

Fixture grid(int width, int height, bool triangular) {
    Fixture fixture;
    const auto node = [width](int x, int y) { return y * (width + 1) + x + 1; };
    for (int y = 0; y <= height; ++y)
        for (int x = 0; x < width; ++x) fixture.edges.push_back({node(x, y), node(x + 1, y)});
    for (int y = 0; y < height; ++y)
        for (int x = 0; x <= width; ++x) fixture.edges.push_back({node(x, y), node(x, y + 1)});
    for (int y = 0; y < height; ++y) for (int x = 0; x < width; ++x) {
        const int a = node(x, y), b = node(x + 1, y), c = node(x + 1, y + 1), d = node(x, y + 1);
        if (triangular) {
            fixture.edges.push_back({a, c});
            fixture.expected.insert(cycleKey({a, b, c}));
            fixture.expected.insert(cycleKey({a, c, d}));
        } else fixture.expected.insert(cycleKey({a, b, c, d}));
    }
    return fixture;
}

Fixture subdivide(const Fixture& input, int pieces) {
    Fixture result;
    int nextId = 0;
    for (const auto& edge : input.edges) nextId = std::max({nextId, edge.firstSubnodeId, edge.secondSubnodeId});
    std::map<EdgeKey, LoopKey> replacement;
    for (const auto& edge : input.edges) {
        const EdgeKey original = key(edge.firstSubnodeId, edge.secondSubnodeId);
        auto& path = replacement[original];
        int previous = original.first;
        for (int piece = 0; piece < pieces; ++piece) {
            const int next = piece + 1 == pieces ? original.second : ++nextId;
            result.edges.push_back({previous, next});
            path.push_back(key(previous, next));
            previous = next;
        }
    }
    for (const auto& face : input.expected) {
        LoopKey expanded;
        for (const auto& edge : face) {
            const auto& path = replacement.at(edge);
            expanded.insert(expanded.end(), path.begin(), path.end());
        }
        std::sort(expanded.begin(), expanded.end());
        result.expected.insert(std::move(expanded));
    }
    return result;
}

void longClosedBoundaries() {
    for (int count : {3, 4, 24, 25, 28, 35, 200, 5000})
        expectLoops("ring-" + std::to_string(count), ring(count), {ringKey(count)});
    const auto segmented = subdivide(grid(1, 1, false), 7);
    expectLoops("four-boundaries-seven-segments-each", segmented.edges, segmented.expected);
}

void elementaryFaces() {
    const auto decorated = decoratedSquare();
    expectLoops("central-square-and-four-exterior-triangles", decorated.edges, decorated.expected);
    for (bool triangular : {false, true}) {
        const auto fixture = grid(5, 4, triangular);
        expectLoops(triangular ? "triangle-grid" : "square-grid", fixture.edges, fixture.expected);
    }
    const auto splitGrid = subdivide(grid(3, 2, false), 7);
    expectLoops("square-grid-with-long-subdivided-boundaries", splitGrid.edges, splitGrid.expected);
}

void inputOrderAndDirection() {
    const std::vector<Fixture> fixtures{decoratedSquare(), grid(5, 4, false), grid(5, 4, true)};
    for (std::size_t fixtureIndex = 0; fixtureIndex < fixtures.size(); ++fixtureIndex) {
        const auto& fixture = fixtures[fixtureIndex];
        for (std::uint32_t seed = 0; seed < 8; ++seed) {
            auto edges = fixture.edges;
            std::mt19937 random(seed + 8137);
            std::shuffle(edges.begin(), edges.end(), random);
            for (auto& edge : edges) if ((random() & 1) != 0)
                std::swap(edge.firstSubnodeId, edge.secondSubnodeId);
            expectLoops("shuffle-" + std::to_string(fixtureIndex) + "-" + std::to_string(seed), edges, fixture.expected);
        }
    }
}

void bridgesBranchesAndComponents() {
    auto edges = ring(35);
    const auto second = ring(28, 101);
    edges.insert(edges.end(), second.begin(), second.end());
    expectLoops("disconnected-rings", edges, {ringKey(35), ringKey(28, 101)});
    edges.push_back({1, 1000});
    edges.push_back({1000, 101}); // A bridge between two closed components.
    edges.push_back({1000, 1001});
    edges.push_back({1001, 1002});
    edges.push_back({2000, 2001}); // Entirely disconnected tree.
    edges.push_back({2001, 2002});
    expectLoops("rings-with-bridges-and-branches", edges, {ringKey(35), ringKey(28, 101)});
    auto broken = ring(35);
    broken.erase(broken.begin() + 17);
    expectLoops("broken-ring", broken, {});
    expectLoops("empty-graph", {}, {});
    expectLoops("one-open-edge", {{1, 2}}, {});
}

void budgetsAreExplicit() {
    const auto fixture = decoratedSquare();
    {
        MembraneBoundaryLoopOptions options;
        options.maximumEdges = 5;
        const auto result = MembraneBoundaryLoopService::find(fixture.edges, options);
        validate(fixture.edges, result);
        require(result.truncated, "input-edge budget reports incomplete search");
    }
    {
        MembraneBoundaryLoopOptions options;
        options.maximumCandidates = 2;
        const auto result = MembraneBoundaryLoopService::find(fixture.edges, options);
        const auto found = validate(fixture.edges, result);
        require(result.truncated && result.loops.size() <= 2, "candidate budget bounds output and reports incomplete search");
        for (const auto& candidate : found) require(fixture.expected.count(candidate) != 0, "budgeted candidates remain elementary faces");
    }
    {
        MembraneBoundaryLoopOptions options;
        options.maximumSearchWork = 1;
        const auto result = MembraneBoundaryLoopService::find(fixture.edges, options);
        validate(fixture.edges, result);
        require(result.truncated && result.searchWork <= options.maximumSearchWork,
                "search work is bounded and incomplete search is reported");
    }
    {
        MembraneBoundaryLoopOptions options;
        options.maximumCandidateEdges = 3;
        const auto result = MembraneBoundaryLoopService::find(fixture.edges, options);
        validate(fixture.edges, result);
        std::size_t totalEdges = 0;
        for (const auto& loop : result.loops) totalEdges += loop.edgeIndices.size();
        require(result.truncated && totalEdges <= options.maximumCandidateEdges,
                "candidate-edge budget also bounds long output cycles");
    }
    {
        MembraneBoundaryLoopOptions options;
        options.maximumWedgePairs = 0;
        const auto result = MembraneBoundaryLoopService::find(fixture.edges, options);
        validate(fixture.edges, result);
        require(result.truncated && result.wedgePairs == 0 && result.loops.size() == 4,
                "disabled supplemental search must not silently claim complete recognition");
    }
    for (std::size_t wedgeLimit : {std::size_t{1}, std::size_t{2}}) {
        MembraneBoundaryLoopOptions options;
        options.maximumWedgePairs = wedgeLimit;
        const auto result = MembraneBoundaryLoopService::find(fixture.edges, options);
        const auto found = validate(fixture.edges, result);
        require(result.truncated && result.wedgePairs <= wedgeLimit,
                "partial supplemental search reports its exhausted collection budget");
        require(result.loops.size() == 5 && found == fixture.expected,
                "collection budget preserves already discovered independent central frame");
    }
}

void largeAndDenseGraphsStayBounded() {
    const auto square = grid(60, 60, false);
    expectLoops("large-square-grid-3600-faces", square.edges, square.expected);
    const auto triangular = grid(40, 40, true);
    expectLoops("large-triangle-grid-3200-faces", triangular.edges, triangular.expected);
    std::vector<Edge> dense;
    for (int a = 1; a <= 40; ++a) for (int b = a + 1; b <= 40; ++b) dense.push_back({a, b});
    MembraneBoundaryLoopOptions options;
    options.maximumCandidates = 20;
    options.maximumSearchWork = 10000;
    options.maximumWedgePairs = 50;
    const auto start = std::chrono::steady_clock::now();
    const auto result = MembraneBoundaryLoopService::find(dense, options);
    const double elapsedMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
    std::cout << "dense-budgeted: edges=" << dense.size() << " loops=" << result.loops.size()
              << " work=" << result.searchWork << " elapsed_ms=" << elapsedMs << '\n';
    validate(dense, result);
    require(result.truncated, "dense candidate family is explicitly truncated");
    require(result.loops.size() <= options.maximumCandidates && result.searchWork <= options.maximumSearchWork
                && result.wedgePairs <= options.maximumWedgePairs,
            "dense graph respects all configured budgets");
    for (const auto& loop : result.loops) require(loop.edgeIndices.size() == 3, "dense graph only returns shortest triangle cycles");
}

template <typename Function>
void runCase(const char* name, Function&& test) {
    try { test(); }
    catch (const std::exception& error) {
        ++failedCases;
        std::cerr << "FAIL " << name << ": " << error.what() << '\n';
    }
}
} // namespace

int main() {
    runCase("long closed boundaries", longClosedBoundaries);
    runCase("elementary faces", elementaryFaces);
    runCase("input order and direction", inputOrderAndDirection);
    runCase("bridges branches and components", bridgesBranchesAndComponents);
    runCase("explicit budgets", budgetsAreExplicit);
    runCase("large and dense graphs", largeAndDenseGraphsStayBounded);
    std::cout << (failedCases == 0 ? "PASS " : "FAIL ") << checks
              << " boundary-loop checks; failed cases=" << failedCases << '\n';
    return failedCases == 0 ? 0 : 1;
}
