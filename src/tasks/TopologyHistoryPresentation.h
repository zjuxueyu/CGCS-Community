#pragma once

#include <QString>

#include <vector>

#include "analysis/TopologyFindingTypes.h"

namespace gt::mainwindow_tasks {

// Post-processing of a topology search in its four stages. Each stage lists its layouts as
// panels side by side in the viewport; the layouts handed on to the next stage come first.
enum class TopologyGalleryStage {
    GroundStructure = 1,
    SparseLp = 2,
    Prune = 3,
    Milp = 4
};

struct TopologyGalleryPanel {
    // History record shown; -1 for the ground structure.
    int historyIndex = -1;
    QString title;
    // What became of the layout ("→ 剪枝 1", "→ MILP", "最终采用"); empty when it went no further.
    QString badge;
    bool adopted = false;
    // Unstable layout (rejected by the stability check).
    bool dimmed = false;
    // Ground structure: every candidate, drawn as such.
    bool groundStructure = false;
    std::vector<int> memberCandidateIndices;
    std::vector<int> compressedCandidateIndices;
    // Members the pruning removed.
    std::vector<int> removedCandidateIndices;
};

struct TopologyGallerySection {
    TopologyGalleryStage stage = TopologyGalleryStage::GroundStructure;
    // Task-tree label of the stage.
    QString title;
    std::vector<TopologyGalleryPanel> panels;
};

TopologyGallerySection topologyGallerySection(const gt::analysis::TopologyFindingResult& result,
                                              TopologyGalleryStage stage);

} // namespace gt::mainwindow_tasks
