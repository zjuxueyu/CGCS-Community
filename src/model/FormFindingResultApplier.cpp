#include "model/FormFindingResultApplier.h"

#include "util/ExceptionText.h"

namespace gt::model {

bool FormFindingResultApplier::apply(GuiModel& guiModel,
                                     const gt::analysis::FormFindingResult& result,
                                     QString* errorMessage) {
    if (result.remeshedModel) {
        // Solved coordinates refer to the mesh used by the solver, which may
        // contain different nodes and element connectivity from the input.
        guiModel = *result.remeshedModel;
    }
    if (!result.solvedSubnodeCoords.empty()) {
        if (guiModel.applySolvedSubnodeCoords(result.solvedSubnodeCoords, true)) {
            return true;
        }
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("Failed to apply solved subnode coordinates.");
        }
        return false;
    }

    for (const gt::analysis::BodyRecord& record : result.tables.bodyRecords) {
        if (record.nodeId <= 0 || record.ownedSubnodeIds.empty()) {
            continue;
        }

        try {
            constexpr std::size_t kMaxReasonableOwnedSubnodeCount = 1000000;
            if (record.ownedSubnodeIds.size() > kMaxReasonableOwnedSubnodeCount) {
                if (errorMessage != nullptr) {
                    *errorMessage = QStringLiteral(
                                        "Node %1 owns an unreasonable number of subnodes (%2).")
                                        .arg(record.nodeId)
                                        .arg(record.ownedSubnodeIds.size());
                }
                return false;
            }

            std::vector<gt::math::Vector3> coords;
            coords.reserve(record.ownedSubnodeIds.size());
            for (std::size_t idx = 0; idx < record.ownedSubnodeIds.size(); ++idx) {
                const int subnodeId = record.ownedSubnodeIds[idx];
                const auto solvedIt = result.solvedSubnodeCoords.find(subnodeId);
                if (solvedIt != result.solvedSubnodeCoords.end()) {
                    coords.push_back(solvedIt->second);
                } else if (idx < record.initialOwnedCoords.size()) {
                    coords.push_back(record.initialOwnedCoords[idx]);
                } else {
                    if (errorMessage != nullptr) {
                        *errorMessage = QStringLiteral("Missing solved coordinate for node %1 subnode %2.")
                                            .arg(record.nodeId)
                                            .arg(subnodeId);
                    }
                    return false;
                }
            }

            if (!guiModel.setGeneralizedNodeWorldCoordsPrecise(record.nodeId, coords)) {
                if (errorMessage != nullptr) {
                    *errorMessage = QStringLiteral(
                                        "Failed to update node %1 from form-finding result."
                                        " owned=%2 initial=%3 coords=%4")
                                        .arg(record.nodeId)
                                        .arg(record.ownedSubnodeIds.size())
                                        .arg(record.initialOwnedCoords.size())
                                        .arg(coords.size());
                }
                return false;
            }
        } catch (const std::exception& ex) {
            if (errorMessage != nullptr) {
                *errorMessage = QStringLiteral(
                                    "Applying node %1 failed: %2"
                                    " | owned=%3 initial=%4 solved=%5")
                                    .arg(record.nodeId)
                                    .arg(gt::util::decodeExceptionText(ex.what()))
                                    .arg(record.ownedSubnodeIds.size())
                                    .arg(record.initialOwnedCoords.size())
                                    .arg(result.solvedSubnodeCoords.size());
            }
            return false;
        } catch (...) {
            if (errorMessage != nullptr) {
                *errorMessage = QStringLiteral(
                                    "Applying node %1 failed with an unknown exception."
                                    " | owned=%2 initial=%3 solved=%4")
                                    .arg(record.nodeId)
                                    .arg(record.ownedSubnodeIds.size())
                                    .arg(record.initialOwnedCoords.size())
                                    .arg(result.solvedSubnodeCoords.size());
            }
            return false;
        }
    }

    return true;
}

} // namespace gt::model
