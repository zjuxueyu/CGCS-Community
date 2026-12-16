#pragma once

#include <QString>
#include <array>
#include <memory>
#include <vector>

#include "math/LinearAlgebra.h"

namespace gt::model {

class GuiModel;

struct MembraneBoundaryEdgeInput {
    int startSubnodeId = 0;
    int endSubnodeId = 0;
    int sourceElementId = 0;
    int sourceBeamElementId = 0;
    std::vector<int> chainSubnodeIds;
    bool preserveSourceElement = false;
};

struct MembranePatchOptions {
    int divisionCount = 2;
};

struct MembranePatchMesh {
    struct NodeRecord {
        gt::math::Vector3 coord = gt::math::Vector3::Zero();
        int existingSubnodeId = 0;
        bool boundary = false;
    };

    struct BoundaryPolyline {
        int startSubnodeId = 0;
        int endSubnodeId = 0;
        int sourceElementId = 0;
        int sourceBeamElementId = 0;
        bool preserveSourceElement = false;
        std::vector<int> meshNodeIndices;
    };

    std::vector<NodeRecord> nodes;
    std::vector<std::array<int, 3>> triangles;
    std::vector<BoundaryPolyline> boundaryPolylines;
};

struct MembranePatchCreateResult {
    std::vector<int> createdNodeIds;
    std::vector<int> createdMembraneElementIds;
    std::vector<int> createdBoundaryElementIds;
    std::vector<int> createdBoundaryBeamElementIds;
    std::vector<int> replacedBoundaryElementIds;
    std::vector<int> replacedBoundaryBeamElementIds;
};

// State shared by consecutive patches on one model (creating membranes over many closed loops).
// The model's subnodes, membrane edges and names are indexed once and kept current, so each
// patch only looks at its own neighbourhood instead of rescanning the whole model. finishBatch()
// adds the patch groups and removes the boundary sources the patches replaced; until then those
// sources stay in the model, and later loops must use their segments instead (each patch lists
// them in MembranePatchCreateResult::replacedBoundaryElementIds/replacedBoundaryBeamElementIds).
// Between the batch's buildMesh/createPatch calls, nothing else may add or move nodes or add
// membranes.
class MembranePatchBatch {
public:
    MembranePatchBatch();
    ~MembranePatchBatch();
    MembranePatchBatch(const MembranePatchBatch&) = delete;
    MembranePatchBatch& operator=(const MembranePatchBatch&) = delete;

private:
    friend class MembranePatchBuilder;
    struct State;
    std::unique_ptr<State> state_;
};

class MembranePatchBuilder {
public:
    static bool buildMesh(const GuiModel& guiModel,
                          const std::vector<MembraneBoundaryEdgeInput>& boundaryEdges,
                          const MembranePatchOptions& options,
                          MembranePatchMesh* meshOut,
                          QString* errorMessage = nullptr,
                          MembranePatchBatch* batch = nullptr);

    static bool createPatch(GuiModel& guiModel,
                            const MembranePatchMesh& mesh,
                            int analysisType,
                            double stiffness,
                            double forceValue,
                            double poissonRatio,
                            bool useCurrentSurfaceAsReference,
                            double rhoOverE,
                            double elasticModulus,
                            double thickness,
                            double density,
                            const QString& patchBaseName,
                            MembranePatchCreateResult* createResult = nullptr,
                            QString* errorMessage = nullptr,
                            MembranePatchBatch* batch = nullptr);

    // Adds the node and element groups of every patch created through the batch.
    static void finishBatch(GuiModel& guiModel, MembranePatchBatch* batch);
};

} // namespace gt::model
