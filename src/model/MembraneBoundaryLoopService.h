#pragma once

#include <cstddef>
#include <vector>

namespace gt::model {

struct MembraneBoundaryGraphEdge {
    int firstSubnodeId = 0;
    int secondSubnodeId = 0;
};

struct MembraneBoundaryLoop {
    // Each edge joins subnodeIds[i] to subnodeIds[(i + 1) % size].
    // Indices refer to the original input; the first node is not repeated.
    std::vector<int> edgeIndices;
    std::vector<int> subnodeIds;
};

struct MembraneBoundaryLoopOptions {
    std::size_t maximumEdges = 20000;
    std::size_t maximumCandidates = 20000;
    std::size_t maximumSearchWork = 20000000;
    std::size_t maximumCandidateEdges = 500000;
    std::size_t maximumWedgePairs = 100000;
};

struct MembraneBoundaryLoopResult {
    std::vector<MembraneBoundaryLoop> loops;
    bool truncated = false;
    std::size_t searchWork = 0;
    std::size_t pathSearches = 0;
    std::size_t wedgePairs = 0;
};

class MembraneBoundaryLoopService {
public:
    // Keeps one shortest cycle per degree-two chain, then conservatively fills
    // missing cycle-space directions using shortest paths around branch nodes.
    // This is a bounded set of minimal candidates, not all simple cycles or all
    // possible faces of an arbitrary spatial graph. Coordinates are not welded.
    static MembraneBoundaryLoopResult find(
        const std::vector<MembraneBoundaryGraphEdge>& edges,
        const MembraneBoundaryLoopOptions& options = {});
};

} // namespace gt::model
