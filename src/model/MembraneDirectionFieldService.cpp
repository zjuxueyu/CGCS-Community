#include "model/MembraneDirectionFieldService.h"

#include "model/GuiModel.h"

#include <algorithm>
#include <cmath>
#include <unordered_map>
#include <unordered_set>

namespace {

using gt::math::Vector3;

constexpr double kEpsilon = 1.0e-12;

struct EdgeKey {
    int a = 0;
    int b = 0;

    bool operator==(const EdgeKey& other) const {
        return a == other.a && b == other.b;
    }
};

struct EdgeKeyHash {
    std::size_t operator()(const EdgeKey& key) const {
        return (static_cast<std::size_t>(key.a) << 32U) ^ static_cast<std::size_t>(key.b);
    }
};

EdgeKey makeEdgeKey(int a, int b) {
    return {std::min(a, b), std::max(a, b)};
}

struct FaceRecord {
    int elementId = 0;
    std::array<int, 3> subnodeIds{};
    std::array<Vector3, 3> points{};
    Vector3 normal = Vector3(0.0, 0.0, 1.0);
    Vector3 u = Vector3(1.0, 0.0, 0.0);
    Vector3 v = Vector3(0.0, 1.0, 0.0);
    Vector3 direction = Vector3(1.0, 0.0, 0.0);
    bool locked = false;
};

Vector3 projectedUnit(const Vector3& direction,
                      const Vector3& normal,
                      const Vector3& fallback,
                      bool* lowProjection = nullptr) {
    Vector3 projected = direction - normal * direction.dot(normal);
    if (projected.squaredNorm() <= 1.0e-14) {
        if (lowProjection != nullptr) {
            *lowProjection = true;
        }
        projected = fallback - normal * fallback.dot(normal);
    }
    if (projected.squaredNorm() <= 1.0e-14) {
        projected = std::abs(normal.dot(Vector3(1.0, 0.0, 0.0))) < 0.9
                        ? normal.cross(Vector3(1.0, 0.0, 0.0))
                        : normal.cross(Vector3(0.0, 1.0, 0.0));
    }
    return projected.normalized();
}

Vector3 rodrigues(const Vector3& value, const Vector3& axis, double angle) {
    const double c = std::cos(angle);
    const double s = std::sin(angle);
    return value * c + axis.cross(value) * s + axis * (axis.dot(value)) * (1.0 - c);
}

Vector3 transportDirection(const Vector3& direction,
                           const Vector3& fromNormal,
                           const Vector3& toNormal,
                           const Vector3& edgeAxis) {
    Vector3 axis = edgeAxis;
    if (axis.squaredNorm() <= kEpsilon) {
        axis = fromNormal.cross(toNormal);
    }
    if (axis.squaredNorm() <= kEpsilon) {
        return projectedUnit(direction, toNormal, direction);
    }
    axis.normalize();
    const double sinAngle = axis.dot(fromNormal.cross(toNormal));
    const double cosAngle = std::clamp(fromNormal.dot(toNormal), -1.0, 1.0);
    return projectedUnit(rodrigues(direction, axis, std::atan2(sinAngle, cosAngle)),
                         toNormal,
                         direction);
}

bool buildFace(const gt::model::GuiModel& guiModel,
               const gt::model::Element& element,
               FaceRecord* faceOut) {
    if (faceOut == nullptr || !gt::model::isMembraneElement(element) || element.subnodeIds.size() != 3) {
        return false;
    }
    FaceRecord face;
    face.elementId = element.id;
    for (int idx = 0; idx < 3; ++idx) {
        const int subnodeId = element.subnodeIds[static_cast<std::size_t>(idx)];
        const gt::model::Subnode* subnode = guiModel.findSubnode(subnodeId);
        if (subnode == nullptr) {
            return false;
        }
        face.subnodeIds[static_cast<std::size_t>(idx)] = subnodeId;
        face.points[static_cast<std::size_t>(idx)] = subnode->preciseLocalCoord;
    }
    const Vector3 d1 = face.points[1] - face.points[0];
    const Vector3 d2 = face.points[2] - face.points[0];
    const Vector3 normalRaw = d1.cross(d2);
    if (normalRaw.squaredNorm() <= kEpsilon || d1.squaredNorm() <= kEpsilon) {
        return false;
    }
    face.normal = normalRaw.normalized();
    face.u = d1.normalized();
    face.v = face.normal.cross(face.u).normalized();
    face.direction = face.u;
    *faceOut = face;
    return true;
}

} // namespace

namespace gt::model {

MembraneDirectionResult MembraneDirectionFieldService::assign(const GuiModel& guiModel,
                                                              const MembraneDirectionOptions& options) {
    MembraneDirectionResult result;

    std::unordered_set<int> targetIds(options.elementIds.begin(), options.elementIds.end());
    std::vector<FaceRecord> faces;
    faces.reserve(guiModel.elements().size());
    for (const Element& element : guiModel.elements()) {
        if (!isMembraneElement(element)) {
            continue;
        }
        if (!targetIds.empty() && targetIds.find(element.id) == targetIds.end()) {
            continue;
        }
        FaceRecord face;
        if (buildFace(guiModel, element, &face)) {
            faces.push_back(face);
        }
    }
    if (faces.empty()) {
        result.message = QStringLiteral("No valid membrane triangles were found.");
        return result;
    }

    std::unordered_map<int, int> faceIndexByElementId;
    std::unordered_map<int, std::vector<int>> facesBySubnode;
    std::unordered_map<EdgeKey, std::vector<int>, EdgeKeyHash> facesByEdge;
    for (int idx = 0; idx < static_cast<int>(faces.size()); ++idx) {
        faceIndexByElementId[faces[static_cast<std::size_t>(idx)].elementId] = idx;
        for (int corner = 0; corner < 3; ++corner) {
            facesBySubnode[faces[static_cast<std::size_t>(idx)].subnodeIds[corner]].push_back(idx);
            const int a = faces[static_cast<std::size_t>(idx)].subnodeIds[corner];
            const int b = faces[static_cast<std::size_t>(idx)].subnodeIds[(corner + 1) % 3];
            facesByEdge[makeEdgeKey(a, b)].push_back(idx);
        }
    }

    std::vector<std::vector<std::pair<int, EdgeKey>>> neighbors(faces.size());
    for (const auto& [edge, owners] : facesByEdge) {
        if (owners.size() != 2) {
            continue;
        }
        neighbors[static_cast<std::size_t>(owners[0])].push_back({owners[1], edge});
        neighbors[static_cast<std::size_t>(owners[1])].push_back({owners[0], edge});
    }

    Vector3 globalDirection = Vector3(1.0, 0.0, 0.0);
    if (options.direction.squaredNorm() > kEpsilon) {
        globalDirection = options.direction.normalized();
    }
    for (FaceRecord& face : faces) {
        bool lowProjection = false;
        face.direction = projectedUnit(globalDirection, face.normal, face.u, &lowProjection);
        if (lowProjection) {
            ++result.lowProjectionCount;
        }
    }

    auto lockFaceDirection = [&](int faceIdx, const Vector3& direction) {
        if (faceIdx < 0 || faceIdx >= static_cast<int>(faces.size())) {
            return;
        }
        FaceRecord& face = faces[static_cast<std::size_t>(faceIdx)];
        face.direction = projectedUnit(direction, face.normal, face.u);
        face.locked = true;
    };

    if (options.mode == MembraneDirectionOptions::Mode::BoundaryTangent
        || options.mode == MembraneDirectionOptions::Mode::BoundaryNormal) {
        std::unordered_set<int> boundarySubnodes(options.boundarySubnodeIds.begin(),
                                                 options.boundarySubnodeIds.end());
        std::unordered_set<int> boundaryElements(options.boundaryElementIds.begin(),
                                                 options.boundaryElementIds.end());
        for (const auto& [edge, owners] : facesByEdge) {
            const bool selectedEdge =
                (!boundarySubnodes.empty()
                 && boundarySubnodes.find(edge.a) != boundarySubnodes.end()
                 && boundarySubnodes.find(edge.b) != boundarySubnodes.end())
                || owners.size() == 1
                || std::any_of(owners.begin(), owners.end(), [&](int idx) {
                       return boundaryElements.find(faces[static_cast<std::size_t>(idx)].elementId) != boundaryElements.end();
                   });
            if (!selectedEdge) {
                continue;
            }
            const Subnode* a = guiModel.findSubnode(edge.a);
            const Subnode* b = guiModel.findSubnode(edge.b);
            if (a == nullptr || b == nullptr) {
                continue;
            }
            Vector3 tangent = b->preciseLocalCoord - a->preciseLocalCoord;
            if (tangent.squaredNorm() <= kEpsilon) {
                continue;
            }
            tangent.normalize();
            for (int owner : owners) {
                const FaceRecord& face = faces[static_cast<std::size_t>(owner)];
                Vector3 direction = tangent;
                if (options.mode == MembraneDirectionOptions::Mode::BoundaryNormal) {
                    direction = face.normal.cross(tangent);
                }
                lockFaceDirection(owner, direction);
            }
        }
    }

    const int iterations = std::clamp(options.smoothingIterations, 0, 200);
    for (int iter = 0; iter < iterations; ++iter) {
        std::vector<Vector3> nextDirections;
        nextDirections.reserve(faces.size());
        for (int idx = 0; idx < static_cast<int>(faces.size()); ++idx) {
            const FaceRecord& face = faces[static_cast<std::size_t>(idx)];
            if (face.locked) {
                nextDirections.push_back(face.direction);
                continue;
            }
            Vector3 sum = face.direction;
            for (const auto& [neighborIdx, edge] : neighbors[static_cast<std::size_t>(idx)]) {
                const FaceRecord& neighbor = faces[static_cast<std::size_t>(neighborIdx)];
                const Subnode* a = guiModel.findSubnode(edge.a);
                const Subnode* b = guiModel.findSubnode(edge.b);
                if (a == nullptr || b == nullptr) {
                    continue;
                }
                Vector3 transported = transportDirection(neighbor.direction,
                                                         neighbor.normal,
                                                         face.normal,
                                                         b->preciseLocalCoord - a->preciseLocalCoord);
                if (transported.dot(sum) < 0.0) {
                    transported = -transported;
                }
                sum += transported;
            }
            nextDirections.push_back(projectedUnit(sum, face.normal, face.u));
        }
        for (int idx = 0; idx < static_cast<int>(faces.size()); ++idx) {
            faces[static_cast<std::size_t>(idx)].direction = nextDirections[static_cast<std::size_t>(idx)];
        }
    }

    for (const FaceRecord& face : faces) {
        const double theta = std::atan2(face.direction.dot(face.v), face.direction.dot(face.u));
        result.materialAngles[face.elementId] = theta;
        ++result.assignedCount;
    }

    for (int idx = 0; idx < static_cast<int>(faces.size()); ++idx) {
        const FaceRecord& face = faces[static_cast<std::size_t>(idx)];
        for (const auto& [neighborIdx, edge] : neighbors[static_cast<std::size_t>(idx)]) {
            if (neighborIdx <= idx) {
                continue;
            }
            const FaceRecord& neighbor = faces[static_cast<std::size_t>(neighborIdx)];
            const Subnode* a = guiModel.findSubnode(edge.a);
            const Subnode* b = guiModel.findSubnode(edge.b);
            if (a == nullptr || b == nullptr) {
                continue;
            }
            Vector3 transported = transportDirection(neighbor.direction,
                                                     neighbor.normal,
                                                     face.normal,
                                                     b->preciseLocalCoord - a->preciseLocalCoord);
            const double dot = std::clamp(std::abs(face.direction.dot(transported)), 0.0, 1.0);
            result.maxNeighborAngleJump = std::max(result.maxNeighborAngleJump, std::acos(dot));
        }
    }

    result.success = result.assignedCount > 0;
    result.message = result.success
                         ? QStringLiteral("Assigned membrane material directions.")
                         : QStringLiteral("No membrane material directions were assigned.");
    return result;
}

} // namespace gt::model
