#pragma once

#include <functional>
#include <memory>
#include <unordered_map>
#include <vector>
#include <QJsonObject>
#include <QString>

#include "analysis/FormFindingTypes.h"

namespace gt::construction {

struct ConstructionProgress {
    int stageIndex = -1;
    int substepIndex = 0;
    int substepCount = 1;
    int completedSteps = 0;
    int totalSteps = 1;
    QString stageName;
    QString message;
    int iteration = 0;
    double residualNorm = 0.0;
};

struct ConstructionFrame {
    int stageIndex = -1;
    int substepIndex = 0;
    int substepCount = 1;
    QString stageName;
    double residualNorm = 0.0;
    // Shared by all substeps of a stage. Geometry always remains the original
    // reference configuration; use preview() to obtain the deformed model.
    std::shared_ptr<const gt::model::GuiModel> inputModel;
    // One shared load baseline for the entire run, plus the actual interpolated
    // state, lets preview reconstruct loads without copying meshes per frame.
    // Both are empty for archives written before stage loads were introduced.
    std::shared_ptr<const gt::model::GuiModel> loadReferenceModel;
    QJsonObject loadState;
    gt::analysis::FormFindingResult result;
    // Unheated construction lengths (table lengths can include temperature).
    std::unordered_map<int, double> lineRestLengths;
    std::vector<gt::analysis::TransientSupportDriveConstraint> supportTargets;
};

struct ConstructionRunResult {
    std::vector<ConstructionFrame> frames;
    bool success = false;
    bool cancelled = false;
    QString message;
};

using ConstructionProgressCallback = std::function<bool(const ConstructionProgress&)>;
using ConstructionFrameCallback = std::function<void(const ConstructionFrame&)>;

} // namespace gt::construction
