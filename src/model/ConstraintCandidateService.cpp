#include "model/ConstraintCandidateService.h"

#include <array>
#include <QStringList>
#include <QVector3D>
#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <set>

namespace {

struct OwnedSubnodeView {
    int id = 0;
    int localIndex = 0;
    QVector3D point = QVector3D(0.0f, 0.0f, 0.0f);
};

std::vector<OwnedSubnodeView> activeOwnedSubnodes(const gt::model::GuiModel& guiModel, int ownerId) {
    std::vector<OwnedSubnodeView> views;
    const gt::model::GeneralizedNode* owner = guiModel.findGeneralizedNode(ownerId);
    if (owner == nullptr) {
        return views;
    }

    int localIndex = 0;
    for (const gt::model::Subnode& subnode : owner->subnodes) {
        ++localIndex;
        if (!subnode.active) {
            continue;
        }
        views.push_back(OwnedSubnodeView{subnode.id, localIndex, subnode.localCoord});
    }
    return views;
}

double computeDefaultTolerance(const gt::model::GuiModel& guiModel, int baseOwnerId, int connectedOwnerId) {
    std::vector<QVector3D> points;
    for (int ownerId : {baseOwnerId, connectedOwnerId}) {
        const auto owned = activeOwnedSubnodes(guiModel, ownerId);
        for (const OwnedSubnodeView& item : owned) {
            points.push_back(item.point);
        }
    }

    if (points.empty()) {
        return 1.0e-6;
    }

    QVector3D minPoint = points.front();
    QVector3D maxPoint = points.front();
    for (const QVector3D& point : points) {
        minPoint.setX(std::min(minPoint.x(), point.x()));
        minPoint.setY(std::min(minPoint.y(), point.y()));
        minPoint.setZ(std::min(minPoint.z(), point.z()));
        maxPoint.setX(std::max(maxPoint.x(), point.x()));
        maxPoint.setY(std::max(maxPoint.y(), point.y()));
        maxPoint.setZ(std::max(maxPoint.z(), point.z()));
    }

    const QVector3D span = maxPoint - minPoint;
    const double spanValue = std::max({static_cast<double>(span.x()),
                                       static_cast<double>(span.y()),
                                       static_cast<double>(span.z()),
                                       1.0});
    return std::max(1.0e-6, 1.0e-6 * spanValue);
}

double distanceOf(const QVector3D& a, const QVector3D& b) {
    return static_cast<double>((a - b).length());
}

double pointLineError(const QVector3D& point, const QVector3D& lineA, const QVector3D& lineB) {
    const QVector3D lineVec = lineB - lineA;
    const double lineLen = static_cast<double>(lineVec.length());
    if (lineLen <= 1.0e-12) {
        return std::numeric_limits<double>::infinity();
    }
    return static_cast<double>(QVector3D::crossProduct(lineVec, point - lineA).length()) / lineLen;
}

double parallelAxisError(const QVector3D& baseA,
                         const QVector3D& baseB,
                         const QVector3D& guideA,
                         const QVector3D& guideB) {
    const QVector3D axisVec = baseA - baseB;
    const QVector3D guideVec = guideA - guideB;
    const double axisLen = static_cast<double>(axisVec.length());
    const double guideLen = static_cast<double>(guideVec.length());
    if (axisLen <= 1.0e-12 || guideLen <= 1.0e-12) {
        return std::numeric_limits<double>::infinity();
    }
    return static_cast<double>(QVector3D::crossProduct(axisVec / axisLen, guideVec / guideLen).length());
}

QString buildLineKey(const QVector3D& point1, const QVector3D& point2, double toleranceValue) {
    QVector3D dirVec = point2 - point1;
    const double dirLen = static_cast<double>(dirVec.length());
    if (dirLen <= 1.0e-12) {
        return QStringLiteral("degenerate");
    }

    QVector3D dirUnit = dirVec / dirLen;
    const std::array<float, 3> dirArray = {dirUnit.x(), dirUnit.y(), dirUnit.z()};
    for (int idx = 0; idx < 3; ++idx) {
        if (std::abs(dirArray[static_cast<std::size_t>(idx)]) <= 1.0e-12f) {
            continue;
        }
        if (dirArray[static_cast<std::size_t>(idx)] < 0.0f) {
            dirUnit = -dirUnit;
        }
        break;
    }

    const QVector3D refPoint = point1 - QVector3D::dotProduct(point1, dirUnit) * dirUnit;
    const std::array<double, 6> values = {
        std::round(refPoint.x() / toleranceValue),
        std::round(refPoint.y() / toleranceValue),
        std::round(refPoint.z() / toleranceValue),
        std::round(dirUnit.x() / toleranceValue),
        std::round(dirUnit.y() / toleranceValue),
        std::round(dirUnit.z() / toleranceValue)
    };

    QStringList parts;
    parts.reserve(6);
    for (double value : values) {
        parts.push_back(QString::number(static_cast<qlonglong>(value)));
    }
    return parts.join(QLatin1Char('_'));
}

} // namespace

namespace gt::model {

std::vector<SphericalConstraintCandidate> ConstraintCandidateService::findSphericalCandidates(const GuiModel& guiModel,
                                                                                              int baseOwnerId,
                                                                                              int connectedOwnerId,
                                                                                              double toleranceValue) {
    std::vector<SphericalConstraintCandidate> candidates;
    if (baseOwnerId <= 0 || connectedOwnerId <= 0 || baseOwnerId == connectedOwnerId) {
        return candidates;
    }
    if (!(std::isfinite(toleranceValue) && toleranceValue > 0.0)) {
        toleranceValue = computeDefaultTolerance(guiModel, baseOwnerId, connectedOwnerId);
    }

    const auto baseSubnodes = activeOwnedSubnodes(guiModel, baseOwnerId);
    const auto connectedSubnodes = activeOwnedSubnodes(guiModel, connectedOwnerId);
    if (baseSubnodes.empty() || connectedSubnodes.empty()) {
        return candidates;
    }

    for (const OwnedSubnodeView& baseItem : baseSubnodes) {
        for (const OwnedSubnodeView& connectedItem : connectedSubnodes) {
            const double distanceValue = distanceOf(baseItem.point, connectedItem.point);
            if (distanceValue > toleranceValue) {
                continue;
            }
            SphericalConstraintCandidate candidate;
            candidate.baseSubnodeId = baseItem.id;
            candidate.connectedSubnodeId = connectedItem.id;
            candidate.baseLocalIndex = baseItem.localIndex;
            candidate.connectedLocalIndex = connectedItem.localIndex;
            candidate.distance = distanceValue;
            candidate.summary =
                QStringLiteral("Base subnode %1 <-> Connected subnode %2  |  distance %3")
                    .arg(baseItem.localIndex)
                    .arg(connectedItem.localIndex)
                    .arg(distanceValue, 0, 'g', 3);
            candidates.push_back(candidate);
        }
    }

    std::sort(candidates.begin(), candidates.end(), [](const auto& a, const auto& b) {
        return a.distance < b.distance;
    });
    return candidates;
}

std::vector<RevoluteConstraintCandidate> ConstraintCandidateService::findRevoluteCandidates(const GuiModel& guiModel,
                                                                                            int baseOwnerId,
                                                                                            int connectedOwnerId,
                                                                                            double toleranceValue) {
    std::vector<RevoluteConstraintCandidate> candidates;
    if (baseOwnerId <= 0 || connectedOwnerId <= 0 || baseOwnerId == connectedOwnerId) {
        return candidates;
    }
    if (!(std::isfinite(toleranceValue) && toleranceValue > 0.0)) {
        toleranceValue = computeDefaultTolerance(guiModel, baseOwnerId, connectedOwnerId);
    }

    const auto baseSubnodes = activeOwnedSubnodes(guiModel, baseOwnerId);
    const auto connectedSubnodes = activeOwnedSubnodes(guiModel, connectedOwnerId);
    if (baseSubnodes.size() < 2 || connectedSubnodes.size() < 2) {
        return candidates;
    }

    std::set<QString> seenKeys;
    for (std::size_t baseIdx1 = 0; baseIdx1 + 1 < baseSubnodes.size(); ++baseIdx1) {
        for (std::size_t baseIdx2 = baseIdx1 + 1; baseIdx2 < baseSubnodes.size(); ++baseIdx2) {
            const QVector3D pointA1 = baseSubnodes[baseIdx1].point;
            const QVector3D pointA2 = baseSubnodes[baseIdx2].point;
            if (distanceOf(pointA1, pointA2) <= toleranceValue) {
                continue;
            }

            for (std::size_t connectedIdx1 = 0; connectedIdx1 + 1 < connectedSubnodes.size(); ++connectedIdx1) {
                for (std::size_t connectedIdx2 = connectedIdx1 + 1; connectedIdx2 < connectedSubnodes.size(); ++connectedIdx2) {
                    for (const auto& orderedPair : {std::pair{connectedIdx1, connectedIdx2},
                                                   std::pair{connectedIdx2, connectedIdx1}}) {
                        const QVector3D pointB1 = connectedSubnodes[orderedPair.first].point;
                        const QVector3D pointB2 = connectedSubnodes[orderedPair.second].point;
                        const double distance1 = distanceOf(pointA1, pointB1);
                        const double distance2 = distanceOf(pointA2, pointB2);
                        if (distance1 > toleranceValue || distance2 > toleranceValue) {
                            continue;
                        }

                        const QString key = QStringLiteral("%1_%2|%3_%4")
                                                .arg(baseSubnodes[baseIdx1].id)
                                                .arg(baseSubnodes[baseIdx2].id)
                                                .arg(connectedSubnodes[orderedPair.first].id)
                                                .arg(connectedSubnodes[orderedPair.second].id);
                        if (!seenKeys.insert(key).second) {
                            continue;
                        }

                        RevoluteConstraintCandidate candidate;
                        candidate.baseSubnodeIds = {baseSubnodes[baseIdx1].id, baseSubnodes[baseIdx2].id};
                        candidate.connectedSubnodeIds = {connectedSubnodes[orderedPair.first].id,
                                                         connectedSubnodes[orderedPair.second].id};
                        candidate.baseLocalIndices = {baseSubnodes[baseIdx1].localIndex, baseSubnodes[baseIdx2].localIndex};
                        candidate.connectedLocalIndices = {connectedSubnodes[orderedPair.first].localIndex,
                                                           connectedSubnodes[orderedPair.second].localIndex};
                        candidate.maxDistance = std::max(distance1, distance2);
                        candidate.summary =
                            QStringLiteral("A[%1,%2] <-> B[%3,%4]  |  max mismatch %5")
                                .arg(candidate.baseLocalIndices[0])
                                .arg(candidate.baseLocalIndices[1])
                                .arg(candidate.connectedLocalIndices[0])
                                .arg(candidate.connectedLocalIndices[1])
                                .arg(candidate.maxDistance, 0, 'g', 3);
                        candidates.push_back(candidate);
                    }
                }
            }
        }
    }

    std::sort(candidates.begin(), candidates.end(), [](const auto& a, const auto& b) {
        return a.maxDistance < b.maxDistance;
    });
    return candidates;
}

std::vector<CylindricalConstraintCandidate> ConstraintCandidateService::findCylindricalCandidates(const GuiModel& guiModel,
                                                                                                  int baseOwnerId,
                                                                                                  int connectedOwnerId,
                                                                                                  double toleranceValue) {
    std::vector<CylindricalConstraintCandidate> candidates;
    if (baseOwnerId <= 0 || connectedOwnerId <= 0 || baseOwnerId == connectedOwnerId) {
        return candidates;
    }
    if (!(std::isfinite(toleranceValue) && toleranceValue > 0.0)) {
        toleranceValue = computeDefaultTolerance(guiModel, baseOwnerId, connectedOwnerId);
    }

    const auto baseSubnodes = activeOwnedSubnodes(guiModel, baseOwnerId);
    const auto connectedSubnodes = activeOwnedSubnodes(guiModel, connectedOwnerId);
    if (baseSubnodes.size() < 2 || connectedSubnodes.size() < 2) {
        return candidates;
    }

    std::set<QString> seenKeys;
    for (std::size_t baseIdx1 = 0; baseIdx1 + 1 < baseSubnodes.size(); ++baseIdx1) {
        for (std::size_t baseIdx2 = baseIdx1 + 1; baseIdx2 < baseSubnodes.size(); ++baseIdx2) {
            const QVector3D pointA1 = baseSubnodes[baseIdx1].point;
            const QVector3D pointA2 = baseSubnodes[baseIdx2].point;
            const QVector3D vecA = pointA1 - pointA2;
            const double lenA = static_cast<double>(vecA.length());
            if (lenA <= toleranceValue) {
                continue;
            }

            for (std::size_t connectedIdx1 = 0; connectedIdx1 + 1 < connectedSubnodes.size(); ++connectedIdx1) {
                for (std::size_t connectedIdx2 = connectedIdx1 + 1; connectedIdx2 < connectedSubnodes.size(); ++connectedIdx2) {
                    for (const auto& orderedPair : {std::pair{connectedIdx1, connectedIdx2},
                                                   std::pair{connectedIdx2, connectedIdx1}}) {
                        const QVector3D pointB1 = connectedSubnodes[orderedPair.first].point;
                        const QVector3D pointB2 = connectedSubnodes[orderedPair.second].point;
                        const QVector3D vecB = pointB1 - pointB2;
                        const double lenB = static_cast<double>(vecB.length());
                        if (lenB <= toleranceValue) {
                            continue;
                        }

                        const double ratioA = lenA / lenB;
                        const double ratioError = static_cast<double>((vecA - static_cast<float>(ratioA) * vecB).length());
                        const double colError1 = pointLineError(pointB1, pointA1, pointA2);
                        const double colError2 = pointLineError(pointB2, pointA1, pointA2);
                        const double maxError = std::max({ratioError, colError1, colError2});
                        if (maxError > toleranceValue) {
                            continue;
                        }

                        const QString key = QStringLiteral("%1_%2|%3_%4")
                                                .arg(baseSubnodes[baseIdx1].id)
                                                .arg(baseSubnodes[baseIdx2].id)
                                                .arg(connectedSubnodes[orderedPair.first].id)
                                                .arg(connectedSubnodes[orderedPair.second].id);
                        if (!seenKeys.insert(key).second) {
                            continue;
                        }

                        CylindricalConstraintCandidate candidate;
                        candidate.baseSubnodeIds = {baseSubnodes[baseIdx1].id, baseSubnodes[baseIdx2].id};
                        candidate.connectedSubnodeIds = {connectedSubnodes[orderedPair.first].id,
                                                         connectedSubnodes[orderedPair.second].id};
                        candidate.baseLocalIndices = {baseSubnodes[baseIdx1].localIndex, baseSubnodes[baseIdx2].localIndex};
                        candidate.connectedLocalIndices = {connectedSubnodes[orderedPair.first].localIndex,
                                                           connectedSubnodes[orderedPair.second].localIndex};
                        candidate.ratioA = ratioA;
                        candidate.maxError = maxError;
                        candidate.summary =
                            QStringLiteral("A[%1,%2] <-> B[%3,%4]  |  a = %5  |  mismatch %6")
                                .arg(candidate.baseLocalIndices[0])
                                .arg(candidate.baseLocalIndices[1])
                                .arg(candidate.connectedLocalIndices[0])
                                .arg(candidate.connectedLocalIndices[1])
                                .arg(candidate.ratioA, 0, 'g', 4)
                                .arg(candidate.maxError, 0, 'g', 3);
                        candidates.push_back(candidate);
                    }
                }
            }
        }
    }

    std::sort(candidates.begin(), candidates.end(), [](const auto& a, const auto& b) {
        return a.maxError < b.maxError;
    });
    return candidates;
}

std::vector<PrismaticConstraintCandidate> ConstraintCandidateService::findPrismaticCandidates(const GuiModel& guiModel,
                                                                                              int baseOwnerId,
                                                                                              int connectedOwnerId,
                                                                                              double toleranceValue) {
    std::vector<PrismaticConstraintCandidate> candidates;
    if (baseOwnerId <= 0 || connectedOwnerId <= 0 || baseOwnerId == connectedOwnerId) {
        return candidates;
    }
    if (!(std::isfinite(toleranceValue) && toleranceValue > 0.0)) {
        toleranceValue = computeDefaultTolerance(guiModel, baseOwnerId, connectedOwnerId);
    }

    const auto baseSubnodes = activeOwnedSubnodes(guiModel, baseOwnerId);
    const auto connectedSubnodes = activeOwnedSubnodes(guiModel, connectedOwnerId);
    if (baseSubnodes.size() < 3 || connectedSubnodes.size() < 4) {
        return candidates;
    }

    std::vector<PrismaticConstraintCandidate> rawCandidates;
    std::set<QString> seenKeys;
    for (std::size_t baseIdx1 = 0; baseIdx1 + 1 < baseSubnodes.size(); ++baseIdx1) {
        for (std::size_t baseIdx2 = baseIdx1 + 1; baseIdx2 < baseSubnodes.size(); ++baseIdx2) {
            const QVector3D pointA1 = baseSubnodes[baseIdx1].point;
            const QVector3D pointA2 = baseSubnodes[baseIdx2].point;
            const QVector3D vecA = pointA1 - pointA2;
            const double lenA = static_cast<double>(vecA.length());
            if (lenA <= toleranceValue) {
                continue;
            }

            for (std::size_t connectedIdx1 = 0; connectedIdx1 + 1 < connectedSubnodes.size(); ++connectedIdx1) {
                for (std::size_t connectedIdx2 = connectedIdx1 + 1; connectedIdx2 < connectedSubnodes.size(); ++connectedIdx2) {
                    for (const auto& orderedPair : {std::pair{connectedIdx1, connectedIdx2},
                                                   std::pair{connectedIdx2, connectedIdx1}}) {
                        const QVector3D pointB1 = connectedSubnodes[orderedPair.first].point;
                        const QVector3D pointB2 = connectedSubnodes[orderedPair.second].point;
                        const QVector3D vecB = pointB1 - pointB2;
                        const double lenB = static_cast<double>(vecB.length());
                        if (lenB <= toleranceValue) {
                            continue;
                        }

                        const double ratioA = lenA / lenB;
                        const double ratioError = static_cast<double>((vecA - static_cast<float>(ratioA) * vecB).length());
                        const double colError1 = pointLineError(pointB1, pointA1, pointA2);
                        const double colError2 = pointLineError(pointB2, pointA1, pointA2);
                        const double primaryError = std::max({ratioError, colError1, colError2});
                        if (primaryError > toleranceValue) {
                            continue;
                        }

                        std::vector<std::size_t> remainingConnected;
                        for (std::size_t idx = 0; idx < connectedSubnodes.size(); ++idx) {
                            if (idx != orderedPair.first && idx != orderedPair.second) {
                                remainingConnected.push_back(idx);
                            }
                        }

                        for (std::size_t baseIdx3 = 0; baseIdx3 < baseSubnodes.size(); ++baseIdx3) {
                            if (baseIdx3 == baseIdx1 || baseIdx3 == baseIdx2) {
                                continue;
                            }
                            const QVector3D pointA3 = baseSubnodes[baseIdx3].point;
                            for (std::size_t pairStart = 0; pairStart + 1 < remainingConnected.size(); ++pairStart) {
                                const std::size_t connIdx3 = remainingConnected[pairStart];
                                for (std::size_t pairEnd = pairStart + 1; pairEnd < remainingConnected.size(); ++pairEnd) {
                                    const std::size_t connIdx4 = remainingConnected[pairEnd];
                                    const QVector3D pointB3 = connectedSubnodes[connIdx3].point;
                                    const QVector3D pointB4 = connectedSubnodes[connIdx4].point;
                                    const double guideError = pointLineError(pointA3, pointB3, pointB4);
                                    const double directionError = parallelAxisError(pointA1, pointA2, pointB3, pointB4);
                                    const double maxError = std::max({primaryError, guideError, directionError});
                                    if (maxError > toleranceValue) {
                                        continue;
                                    }

                                    const QString key = QStringLiteral("%1_%2_%3|%4_%5_%6_%7")
                                                            .arg(baseSubnodes[baseIdx1].id)
                                                            .arg(baseSubnodes[baseIdx2].id)
                                                            .arg(baseSubnodes[baseIdx3].id)
                                                            .arg(connectedSubnodes[orderedPair.first].id)
                                                            .arg(connectedSubnodes[orderedPair.second].id)
                                                            .arg(connectedSubnodes[connIdx3].id)
                                                            .arg(connectedSubnodes[connIdx4].id);
                                    if (!seenKeys.insert(key).second) {
                                        continue;
                                    }

                                    PrismaticConstraintCandidate candidate;
                                    candidate.baseSubnodeIds = {baseSubnodes[baseIdx1].id,
                                                                baseSubnodes[baseIdx2].id,
                                                                baseSubnodes[baseIdx3].id};
                                    candidate.connectedSubnodeIds = {connectedSubnodes[orderedPair.first].id,
                                                                     connectedSubnodes[orderedPair.second].id,
                                                                     connectedSubnodes[connIdx3].id,
                                                                     connectedSubnodes[connIdx4].id};
                                    candidate.baseLocalIndices = {baseSubnodes[baseIdx1].localIndex,
                                                                  baseSubnodes[baseIdx2].localIndex,
                                                                  baseSubnodes[baseIdx3].localIndex};
                                    candidate.connectedLocalIndices = {connectedSubnodes[orderedPair.first].localIndex,
                                                                       connectedSubnodes[orderedPair.second].localIndex,
                                                                       connectedSubnodes[connIdx3].localIndex,
                                                                       connectedSubnodes[connIdx4].localIndex};
                                    candidate.ratioA = ratioA;
                                    candidate.maxError = maxError;
                                    candidate.summary =
                                        QStringLiteral("A[%1,%2,%3] <-> B[%4,%5,%6,%7]  |  a = %8  |  mismatch %9")
                                            .arg(candidate.baseLocalIndices[0])
                                            .arg(candidate.baseLocalIndices[1])
                                            .arg(candidate.baseLocalIndices[2])
                                            .arg(candidate.connectedLocalIndices[0])
                                            .arg(candidate.connectedLocalIndices[1])
                                            .arg(candidate.connectedLocalIndices[2])
                                            .arg(candidate.connectedLocalIndices[3])
                                            .arg(candidate.ratioA, 0, 'g', 4)
                                            .arg(candidate.maxError, 0, 'g', 3);
                                    rawCandidates.push_back(candidate);
                                }
                            }
                        }
                    }
                }
            }
        }
    }

    std::sort(rawCandidates.begin(), rawCandidates.end(), [](const auto& a, const auto& b) {
        return a.maxError < b.maxError;
    });

    if (rawCandidates.size() <= 1) {
        return rawCandidates;
    }

    const double keyTolerance = std::max(toleranceValue, 1.0e-5);
    std::map<QString, PrismaticConstraintCandidate> bestByKey;
    for (const PrismaticConstraintCandidate& candidate : rawCandidates) {
        const gt::model::Subnode* a1 = guiModel.findSubnode(candidate.baseSubnodeIds[0]);
        const gt::model::Subnode* a2 = guiModel.findSubnode(candidate.baseSubnodeIds[1]);
        const gt::model::Subnode* a3 = guiModel.findSubnode(candidate.baseSubnodeIds[2]);
        const gt::model::Subnode* b1 = guiModel.findSubnode(candidate.connectedSubnodeIds[0]);
        const gt::model::Subnode* b2 = guiModel.findSubnode(candidate.connectedSubnodeIds[1]);
        const gt::model::Subnode* b3 = guiModel.findSubnode(candidate.connectedSubnodeIds[2]);
        const gt::model::Subnode* b4 = guiModel.findSubnode(candidate.connectedSubnodeIds[3]);
        if (a1 == nullptr || a2 == nullptr || a3 == nullptr || b1 == nullptr || b2 == nullptr || b3 == nullptr || b4 == nullptr) {
            continue;
        }

        const QString primaryKey = buildLineKey(a1->localCoord, a2->localCoord, keyTolerance);
        const QString secondaryKey = buildLineKey(b3->localCoord, b4->localCoord, keyTolerance);
        QStringList keys = {primaryKey, secondaryKey};
        keys.sort();
        const QString candidateKey = keys.join(QStringLiteral("|"));

        const auto existing = bestByKey.find(candidateKey);
        if (existing == bestByKey.end() || candidate.maxError < existing->second.maxError - toleranceValue) {
            bestByKey[candidateKey] = candidate;
        }
    }

    std::vector<PrismaticConstraintCandidate> deduplicated;
    deduplicated.reserve(bestByKey.size());
    for (const auto& entry : bestByKey) {
        deduplicated.push_back(entry.second);
    }
    std::sort(deduplicated.begin(), deduplicated.end(), [](const auto& a, const auto& b) {
        return a.maxError < b.maxError;
    });
    return deduplicated;
}

} // namespace gt::model
