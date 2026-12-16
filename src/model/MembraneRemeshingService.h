#pragma once

#include "model/GuiModel.h"

#include <QStringList>
#include <array>
#include <unordered_map>
#include <vector>

namespace gt::model {

class IMembraneMesher;

struct MembraneRemeshingOptions {
    // Positive values force one 3D spacing for every region. Zero derives the
    // spacing from each region's median edge length (clamped by referenceSpacing).
    double targetSpacing = 0.0;
    // When positive and targetSpacing is zero, a region median is clamped to
    // [0.5, 2] times this value so repeated passes cannot drift coarser/finer.
    double referenceSpacing = 0.0;
    double maxSurfaceDeviationRatio = 0.05;
    double minimumQuality = 1.0e-4;
    // Zero remeshes every eligible region. A positive value only remeshes
    // regions whose worst current triangle quality is below it, or whose
    // surface contains a fold/degenerate face; well-shaped regions keep their
    // user mesh (and its local grading) exactly.
    double qualityTrigger = 0.0;
    // Optional desired spacing per current element ID. A region uses the median
    // over its faces, which preserves the caller's grading and cannot drift over
    // repeated passes (a mesher's edges come out slightly below target).
    std::unordered_map<int, double> elementSpacing;
    // Optional worst quality each element's region had right after it was last
    // generated. A region is only re-triggered when it also fell below 80% of
    // this, so a region whose best achievable mesh is poor is not rebuilt at
    // every call. Folded regions always trigger.
    std::unordered_map<int, double> elementQualityBaseline;
    // Counts regions actually attempted; untriggered well-shaped regions are free.
    int maximumRegions = 256;
    // Explicitly enabled by a form-finding caller only when rebuilding a free
    // interior initial guess is permitted (in particular, no active self-weight).
    bool allowFreeInteriorRecovery = false;
    // When the planar projection is not single-valued (steep or wrapped but
    // unfolded surfaces), fall back to a convex mean-value parameterization.
    bool allowIntrinsicChart = true;
    // Split two-loop (annular) regions into two disks along fixed cut paths.
    bool splitAnnularRegions = true;
};

struct MembraneNodeInterpolation {
    std::array<int, 3> sourceSubnodeIds = {};
    std::array<double, 3> weights = {};
};

struct MembraneRemeshingResult {
    GuiModel model;
    bool changed = false;
    int remeshedRegionCount = 0;
    // Attempted regions kept unchanged because a check failed (see diagnostics).
    int retainedRegionCount = 0;
    // Regions not attempted because their mesh already met qualityTrigger.
    int untriggeredRegionCount = 0;
    int intrinsicChartRegionCount = 0;
    int splitAnnularRegionCount = 0;
    int recoveredRegionCount = 0;
    std::vector<int> replacedElementIds;
    std::vector<int> createdElementIds;
    std::vector<int> removedSubnodeIds;
    std::vector<int> createdSubnodeIds;
    // Output free interior nodes of regions rebuilt from a recovered chart.
    // Their initial positions intentionally differ from the old PL surface;
    // continuation must re-anchor only these nodes before solving again.
    std::vector<int> recoveredSubnodeIds;
    std::unordered_map<int, int> newElementSourceId;
    // Worst new-triangle quality of the region that produced each created element.
    std::unordered_map<int, double> createdElementRegionQuality;
    // Sources always refer to the input model, including sources removed by remeshing.
    std::unordered_map<int, MembraneNodeInterpolation> newNodeInterpolation;
    QStringList diagnostics;
};

class MembraneRemeshingService {
public:
    // Remesh complete type-0 regions on their current PL surface. Structural
    // edges and material/group boundaries split regions; local material angles
    // do not. Orthotropic fiber directions are mapped from source triangles to
    // the new edge frames, while elastic constants remain unchanged.
    // Boundary/attached nodes retain their IDs and positions. The region chart
    // is the planar projection when single-valued, otherwise a convex
    // mean-value parameterization of the unfolded source mesh. Two-loop regions
    // are cut into two disks; more loops, nonseparating internal edges and
    // nonmanifold regions are explicitly skipped. An explicitly enabled
    // folded-chart recovery rebuilds only unreferenced type-0 interior nodes as
    // an initial guess, with boundary/attached nodes fixed and all meshing checks
    // repeated. A region is retained if its original material direction cannot
    // be reconstructed or projected reliably onto the new triangles.
    // The optional mesher supports deterministic tests; ownership stays with caller.
    static MembraneRemeshingResult remesh(
        const GuiModel& currentSurfaceModel,
        const MembraneRemeshingOptions& options = {},
        IMembraneMesher* mesher = nullptr);
};

} // namespace gt::model
