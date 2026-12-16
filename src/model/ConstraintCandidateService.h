#pragma once

#include <QString>
#include <vector>

#include "model/GuiModel.h"

namespace gt::model {

struct SphericalConstraintCandidate {
    int baseSubnodeId = 0;
    int connectedSubnodeId = 0;
    int baseLocalIndex = 0;
    int connectedLocalIndex = 0;
    double distance = 0.0;
    QString summary;
};

struct RevoluteConstraintCandidate {
    std::vector<int> baseSubnodeIds;
    std::vector<int> connectedSubnodeIds;
    std::vector<int> baseLocalIndices;
    std::vector<int> connectedLocalIndices;
    double maxDistance = 0.0;
    QString summary;
};

struct CylindricalConstraintCandidate {
    std::vector<int> baseSubnodeIds;
    std::vector<int> connectedSubnodeIds;
    std::vector<int> baseLocalIndices;
    std::vector<int> connectedLocalIndices;
    double ratioA = 0.0;
    double maxError = 0.0;
    QString summary;
};

struct PrismaticConstraintCandidate {
    std::vector<int> baseSubnodeIds;
    std::vector<int> connectedSubnodeIds;
    std::vector<int> baseLocalIndices;
    std::vector<int> connectedLocalIndices;
    double ratioA = 0.0;
    double maxError = 0.0;
    QString summary;
};

class ConstraintCandidateService {
public:
    static std::vector<SphericalConstraintCandidate> findSphericalCandidates(const GuiModel& guiModel,
                                                                             int baseOwnerId,
                                                                             int connectedOwnerId,
                                                                             double toleranceValue = 0.0);
    static std::vector<RevoluteConstraintCandidate> findRevoluteCandidates(const GuiModel& guiModel,
                                                                           int baseOwnerId,
                                                                           int connectedOwnerId,
                                                                           double toleranceValue = 0.0);
    static std::vector<CylindricalConstraintCandidate> findCylindricalCandidates(const GuiModel& guiModel,
                                                                                 int baseOwnerId,
                                                                                 int connectedOwnerId,
                                                                                 double toleranceValue = 0.0);
    static std::vector<PrismaticConstraintCandidate> findPrismaticCandidates(const GuiModel& guiModel,
                                                                             int baseOwnerId,
                                                                             int connectedOwnerId,
                                                                             double toleranceValue = 0.0);
};

} // namespace gt::model
