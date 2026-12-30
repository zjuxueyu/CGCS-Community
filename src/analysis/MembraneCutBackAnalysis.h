#pragma once

#include "math/LinearAlgebra.h"
#include <QString>
#include <QStringList>
#include <array>
#include <functional>
#include <vector>

namespace gt::model { class GuiModel; struct MembraneCuttingPatternResult; }

namespace gt::analysis {

struct CutBackSolveOptions {
    std::vector<int> loadGroups;
    bool selfWeight = false;
    int maxIterations = 500;
    // Return true to cancel at the next iteration. Called on the solver thread.
    std::function<bool(bool, int, double)> stopRequested;
};

struct MembraneCutBackComparison {
    struct State {
        int iterations = 0;
        double residual = 0.0;
        bool precisionLimited = false;
    };
    struct Node {
        int id;
        gt::math::Vector3 design, baseline, solved;
    };
    struct Face {
        int id;
        QString panel;
        std::array<int, 3> nodes;
        // Material PK2 resultants (N/m). Isotropic axes start on edge 1.
        gt::math::Vector3 baseline, solved;
        double minPrincipal;
    };
    struct Line { int id; double baseline, solved; };
    struct Reaction { int subnodeId; gt::math::Vector3 baseline, solved; };
    State baseline, solved;
    std::vector<Node> nodes;
    std::vector<Face> faces;
    std::vector<Line> lines;
    std::vector<Reaction> reactions;
    double maxDeviation = 0.0;
    double rmsDeviation = 0.0;
    double baselineDrift = 0.0;
    double maxLineChange = 0.0;
    double maxReactionChange = 0.0;
    gt::math::Vector3 maxMembraneChange = gt::math::Vector3::Zero();
    int compressed = 0;
    int slack = 0;
    QStringList warnings;
};

class MembraneCutBackAnalysis {
public:
    // Both equilibrium runs use the same load selection, with no remeshing.
    // On failure neither the assembly nor the caller's output is modified.
    static bool run(const gt::model::GuiModel& design, const gt::model::GuiModel& assembled,
                    const gt::model::MembraneCuttingPatternResult& pattern,
                    const CutBackSolveOptions& options, gt::model::GuiModel* solved,
                    MembraneCutBackComparison* comparison, QString* error);
};

} // namespace gt::analysis
