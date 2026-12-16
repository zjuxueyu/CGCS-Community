#include "model/MembraneBoundaryLoopService.h"

#include <algorithm>
#include <iterator>
#include <map>
#include <numeric>
#include <set>
#include <utility>

namespace gt::model {
namespace {
struct Edge { int a, b, input; };
struct Cycle {
    std::vector<int> edges;
    std::vector<int> vertices;
    std::vector<int> key;
};
}

MembraneBoundaryLoopResult MembraneBoundaryLoopService::find(
    const std::vector<MembraneBoundaryGraphEdge>& input,
    const MembraneBoundaryLoopOptions& options) {
    MembraneBoundaryLoopResult result;
    // Canonical ordering also makes equal-length shortest paths independent of
    // selection direction/order. Parallel copies retain the first source edge.
    std::map<std::pair<int, int>, int> unique;
    for (std::size_t i = 0; i < input.size(); ++i) {
        const auto& e = input[i];
        if (e.firstSubnodeId <= 0 || e.secondSubnodeId <= 0
            || e.firstSubnodeId == e.secondSubnodeId) continue;
        const auto key = std::minmax(e.firstSubnodeId, e.secondSubnodeId);
        if (unique.count(key)) continue;
        if (unique.size() >= options.maximumEdges) {
            result.truncated = true;
            break;
        }
        unique.emplace(key, static_cast<int>(i));
    }
    if (unique.size() < 3) return result;
    std::map<int, int> vertices;
    for (const auto& [pair, index] : unique) {
        vertices.emplace(pair.first, 0);
        vertices.emplace(pair.second, 0);
    }
    std::vector<int> nodeIds;
    for (auto& [id, vertex] : vertices) {
        vertex = static_cast<int>(nodeIds.size());
        nodeIds.push_back(id);
    }
    std::vector<Edge> edges;
    std::vector<std::vector<int>> adjacency(nodeIds.size());
    for (const auto& [pair, index] : unique) {
        const int a = vertices.at(pair.first), b = vertices.at(pair.second);
        const int edge = static_cast<int>(edges.size());
        edges.push_back({a, b, index});
        adjacency[a].push_back(edge);
        adjacency[b].push_back(edge);
    }
    const auto other = [&](int e, int v) { return edges[e].a == v ? edges[e].b : edges[e].a; };

    // Remove dangling trees before searching. They cannot belong to any cycle.
    std::vector<bool> active(edges.size(), true);
    std::vector<int> degree(nodeIds.size()), queue;
    for (int v = 0; v < static_cast<int>(degree.size()); ++v) {
        degree[v] = static_cast<int>(adjacency[v].size());
        if (degree[v] < 2) queue.push_back(v);
    }
    for (std::size_t head = 0; head < queue.size(); ++head) {
        const int v = queue[head];
        for (int e : adjacency[v]) if (active[e]) {
            active[e] = false;
            --degree[v];
            const int next = other(e, v);
            if (--degree[next] == 1) queue.push_back(next);
        }
    }
    for (auto& neighbors : adjacency) {
        neighbors.erase(std::remove_if(neighbors.begin(), neighbors.end(),
                                      [&](int e) { return !active[e]; }), neighbors.end());
    }
    int rank = 0;
    std::vector<bool> componentSeen(nodeIds.size(), false);
    for (int start = 0; start < static_cast<int>(nodeIds.size()); ++start) {
        if (degree[start] < 2 || componentSeen[start]) continue;
        queue = {start};
        componentSeen[start] = true;
        int vertexCount = 0, edgeTwiceCount = 0;
        for (std::size_t head = 0; head < queue.size(); ++head) {
            const int v = queue[head];
            ++vertexCount;
            edgeTwiceCount += degree[v];
            for (int e : adjacency[v]) {
                const int next = other(e, v);
                if (!componentSeen[next]) { componentSeen[next] = true; queue.push_back(next); }
            }
        }
        rank += edgeTwiceCount / 2 - vertexCount + 1;
    }
    if (rank == 0) return result;

    bool searchStopped = false;
    bool budgetExhausted = false;
    const auto spend = [&](std::size_t work) {
        if (budgetExhausted || work > options.maximumSearchWork - result.searchWork) {
            result.truncated = true;
            searchStopped = true;
            budgetExhausted = true;
            return false;
        }
        result.searchWork += work;
        return true;
    };
    std::vector<int> visited(nodeIds.size(), 0), parentEdge(nodeIds.size(), -1);
    int stamp = 0;
    const auto shortestPath = [&](int start, int goal, int excludedEdge, int excludedVertex,
                                  Cycle* cycle) {
        ++result.pathSearches;
        ++stamp;
        queue.clear();
        queue.push_back(start);
        visited[start] = stamp;
        bool found = false;
        for (std::size_t head = 0; head < queue.size() && !found; ++head) {
            const int current = queue[head];
            for (int e : adjacency[current]) {
                if (!spend(1)) return false;
                if (e == excludedEdge) continue;
                const int next = other(e, current);
                if (next == excludedVertex || visited[next] == stamp) continue;
                visited[next] = stamp;
                parentEdge[next] = e;
                if (next == goal) { found = true; break; }
                queue.push_back(next);
            }
        }
        if (!found) return false;
        cycle->vertices.push_back(goal);
        for (int v = goal; v != start;) {
            const int e = parentEdge[v];
            cycle->edges.push_back(e);
            v = other(e, v);
            cycle->vertices.push_back(v);
        }
        std::reverse(cycle->edges.begin(), cycle->edges.end());
        std::reverse(cycle->vertices.begin(), cycle->vertices.end());
        return true;
    };

    std::vector<int> position(nodeIds.size(), -1);
    std::set<std::vector<int>> seenCycles;
    std::set<std::pair<int, int>> coveredWedges;
    std::size_t storedCandidateEdges = 0, storedBasisEdges = 0;
    std::map<int, std::vector<int>> basis;
    const auto insertBasis = [&](std::vector<int> row) {
        while (!row.empty()) {
            const auto found = basis.find(row.back());
            if (found == basis.end()) {
                if (row.size() > options.maximumCandidateEdges - storedBasisEdges) {
                    result.truncated = true;
                    searchStopped = true;
                    budgetExhausted = true;
                    return false;
                }
                storedBasisEdges += row.size();
                basis.emplace(row.back(), std::move(row));
                return true;
            }
            if (!spend(row.size() + found->second.size())) return false;
            std::vector<int> reduced;
            std::set_symmetric_difference(row.begin(), row.end(), found->second.begin(),
                                          found->second.end(), std::back_inserter(reduced));
            row = std::move(reduced);
        }
        return false;
    };
    const auto prepare = [&](Cycle* cycle) {
        if (cycle->edges.size() < 3) return false;
        cycle->key = cycle->edges;
        std::sort(cycle->key.begin(), cycle->key.end());
        if (seenCycles.count(cycle->key)) return false;
        for (int i = 0; i < static_cast<int>(cycle->vertices.size()); ++i)
            position[cycle->vertices[i]] = i;
        bool chord = false;
        const int count = static_cast<int>(cycle->vertices.size());
        for (int i = 0; i < count && !chord && !searchStopped; ++i) {
            for (int e : adjacency[cycle->vertices[i]]) {
                if (!spend(1)) break;
                const int j = position[other(e, cycle->vertices[i])];
                if (j >= 0 && j != (i + 1) % count && j != (i + count - 1) % count) {
                    chord = true;
                    break;
                }
            }
        }
        for (int v : cycle->vertices) position[v] = -1;
        if (chord || searchStopped) return false;
        if (seenCycles.size() >= options.maximumCandidates
            || cycle->edges.size() > options.maximumCandidateEdges - storedCandidateEdges) {
            result.truncated = true;
            searchStopped = true;
            return false;
        }
        storedCandidateEdges += cycle->edges.size();
        seenCycles.insert(cycle->key);
        return true;
    };
    const auto append = [&](const Cycle& cycle) {
        MembraneBoundaryLoop output;
        for (int e : cycle.edges) output.edgeIndices.push_back(edges[e].input);
        for (int v : cycle.vertices) output.subnodeIds.push_back(nodeIds[v]);
        for (std::size_t i = 0; i < cycle.edges.size(); ++i)
            coveredWedges.insert(std::minmax(cycle.edges[i], cycle.edges[(i + cycle.edges.size() - 1) % cycle.edges.size()]));
        result.loops.push_back(std::move(output));
    };

    // Every edge of a degree-two chain belongs to exactly the same cycles.
    // Search only one representative; keep the full original chain in output.
    std::vector<bool> searchedChain(edges.size(), false);
    for (int e = 0; e < static_cast<int>(edges.size()) && !searchStopped; ++e) {
        if (!active[e] || searchedChain[e]) continue;
        searchedChain[e] = true;
        for (int endpoint : {edges[e].a, edges[e].b}) {
            int v = endpoint, previous = e;
            while (degree[v] == 2) {
                const int nextEdge = adjacency[v][0] == previous ? adjacency[v][1] : adjacency[v][0];
                if (searchedChain[nextEdge]) break;
                searchedChain[nextEdge] = true;
                v = other(nextEdge, v);
                previous = nextEdge;
            }
        }
        Cycle cycle;
        if (!shortestPath(edges[e].a, edges[e].b, e, -1, &cycle)) continue;
        cycle.edges.push_back(e);
        if (!prepare(&cycle)) continue;
        // Preserve existing shortest-ring candidates, including equal-length
        // dependent rings. Independence is required only for supplementation.
        insertBasis(cycle.key);
        append(cycle);
    }

    if (static_cast<int>(basis.size()) < rank && !searchStopped) {
        std::vector<Cycle> supplements;
        for (int center = 0; center < static_cast<int>(nodeIds.size()) && !searchStopped; ++center) {
            if (degree[center] < 3) continue;
            const auto& adjacent = adjacency[center];
            for (std::size_t a = 0; a < adjacent.size() && !searchStopped; ++a) {
                for (std::size_t b = a + 1; b < adjacent.size() && !searchStopped; ++b) {
                    if (result.wedgePairs >= options.maximumWedgePairs) {
                        result.truncated = true; searchStopped = true; break;
                    }
                    ++result.wedgePairs;
                    const int first = adjacent[a], second = adjacent[b];
                    if (coveredWedges.count(std::minmax(first, second))) continue;
                    Cycle cycle;
                    // Block only the center. If the shortest path forms a
                    // chord, reject it instead of searching a longer detour.
                    if (!shortestPath(other(first, center), other(second, center), -1, center, &cycle)) continue;
                    cycle.edges.push_back(second);
                    cycle.edges.push_back(first);
                    cycle.vertices.push_back(center);
                    if (prepare(&cycle)) supplements.push_back(std::move(cycle));
                }
            }
        }
        std::sort(supplements.begin(), supplements.end(), [](const Cycle& a, const Cycle& b) {
            if (a.edges.size() != b.edges.size()) return a.edges.size() < b.edges.size();
            return a.key < b.key;
        });
        for (const auto& cycle : supplements) {
            // Collection limits stop discovery, but already found candidates
            // can still be validated with the remaining algebra budget.
            if (budgetExhausted || static_cast<int>(basis.size()) >= rank) break;
            // XOR-combinations of already found smaller rings are not new
            // membrane frames. This bounds supplementation by the cycle rank.
            if (insertBasis(cycle.key)) append(cycle);
        }
    }
    return result;
}

} // namespace gt::model
