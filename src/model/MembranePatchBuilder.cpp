#include "model/MembranePatchBuilder.h"

#include <QDir>
#include <QFile>
#include <QHash>
#include <QSet>
#include <QStringList>
#include <QTextStream>
#include <QVector3D>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <map>
#include <memory>
#include <numbers>
#include <numeric>
#include <set>
#include <unordered_map>
#include <unordered_set>
#include <utility>

#include "model/GuiModel.h"
#include "model/MembraneMesher.h"

namespace {

using gt::math::ConjugateGradientSolver;
using gt::math::Index;
using gt::math::Matrix;
using gt::math::SparseLLTSolver;
using gt::math::SparseLUSolver;
using gt::math::SparseMatrix;
using gt::math::Triplet;
using gt::math::Vector;
using gt::math::Vector3;
using gt::model::Element;
using gt::model::GuiModel;
using gt::model::BeamElement;
using gt::model::IMembraneMesher;
using gt::model::MembraneBoundaryEdgeInput;
using gt::model::MembranePatchCreateResult;
using gt::model::MembranePatchMesh;
using gt::model::MembranePatchOptions;
using gt::model::MembraneMesherInput;
using gt::model::MembraneMesherOutput;
using gt::model::MembraneMesherPoint2;
using gt::model::createDefaultMembraneMesher;

constexpr double kEpsilon = 1.0e-9;

struct OrientedBoundaryEdge {
    int startSubnodeId = 0;
    int endSubnodeId = 0;
    int sourceElementId = 0;
    int sourceBeamElementId = 0;
    bool preserveSourceElement = false;
    std::vector<int> chainSubnodeIds;
};

struct PlaneFrame {
    Vector3 origin = Vector3::Zero();
    Vector3 axisU = Vector3::UnitX();
    Vector3 axisV = Vector3::UnitY();
    Vector3 axisN = Vector3::UnitZ();
};

struct Point2 {
    double x = 0.0;
    double y = 0.0;
};

struct MeshPoint2 {
    Point2 uv;
    bool boundary = false;
    int sourceBoundarySubnodeId = 0;
    int boundarySegmentOrder = -1;
    double boundarySegmentT = 0.0;
    Vector3 boundaryCoord = Vector3::Zero();
    bool hasBoundaryCoord = false;
};

struct BoundaryProjection {
    int segmentStartOrder = -1;
    int segmentEndOrder = -1;
    double t = 0.0;
    double distance2 = std::numeric_limits<double>::max();
};

struct SegmentReusePoint {
    int subnodeId = 0;
    double t = 0.0;
    bool connectedToMembrane = false;
};

// Spatial lookups over the model's subnodes and membrane edges for a patch batch. Built once and
// extended with every created patch, so the per-segment boundary queries visit nearby items
// only; without it each query scans the whole model, which made creating membranes over a few
// hundred loops take minutes.
class PatchModelIndex {
public:
    struct MembraneEdge {
        int firstId = 0; // subnode order and element of the first membrane with this edge
        int lastId = 0;
        int elementId = 0;
        bool hasCoords = false;
        Vector3 first = Vector3::Zero();
        Vector3 last = Vector3::Zero();
    };

    void build(const GuiModel& guiModel) {
        // About one cell per existing subnode across the model's extent: batch loops are
        // usually bounded by those subnodes, so a boundary segment spans only a few cells.
        Vector3 lower = Vector3::Constant(std::numeric_limits<double>::max());
        Vector3 upper = Vector3::Constant(std::numeric_limits<double>::lowest());
        std::size_t count = 0;
        for (const auto& node : guiModel.generalizedNodes()) {
            for (const auto& subnode : node.subnodes) {
                lower = lower.cwiseMin(subnode.preciseLocalCoord);
                upper = upper.cwiseMax(subnode.preciseLocalCoord);
                ++count;
            }
        }
        const double diagonal = count > 0 ? (upper - lower).norm() : 0.0;
        cellSize_ = diagonal > kEpsilon ? diagonal / std::sqrt(static_cast<double>(count)) : 1.0;
        for (const auto& node : guiModel.generalizedNodes()) {
            for (const auto& subnode : node.subnodes) {
                addSubnode(subnode.id, subnode.preciseLocalCoord);
            }
        }
        for (const Element& element : guiModel.elements()) {
            addMembrane(guiModel, element);
        }
    }

    void addSubnode(int subnodeId, const Vector3& coord) {
        subnodeCells_[cellOf(coord)].push_back({subnodeId, coord});
    }

    // Same edge set, orientation and owning element as a scan over guiModel.elements() in order.
    void addMembrane(const GuiModel& guiModel, const Element& element) {
        if (!gt::model::isMembraneElement(element)) {
            return;
        }
        membraneSubnodes_.insert(element.subnodeIds.begin(), element.subnodeIds.end());
        if (element.subnodeIds.size() < 3) {
            return;
        }
        for (std::size_t i = 0; i < element.subnodeIds.size(); ++i) {
            MembraneEdge edge;
            edge.firstId = element.subnodeIds[i];
            edge.lastId = element.subnodeIds[(i + 1) % element.subnodeIds.size()];
            edge.elementId = element.id;
            const std::size_t edgeIndex = membraneEdges_.size();
            if (!edgeIndexByKey_.emplace(edgeKey(edge.firstId, edge.lastId), edgeIndex).second) {
                continue;
            }
            const auto* first = guiModel.findSubnode(edge.firstId);
            const auto* last = guiModel.findSubnode(edge.lastId);
            if (first != nullptr && last != nullptr) {
                edge.hasCoords = true;
                edge.first = first->preciseLocalCoord;
                edge.last = last->preciseLocalCoord;
                const CellKey low = cellOf(edge.first.cwiseMin(edge.last));
                const CellKey high = cellOf(edge.first.cwiseMax(edge.last));
                if (cellCount(low, high) > kMaxEdgeCells) {
                    largeEdges_.push_back(edgeIndex);
                } else {
                    for (long long x = low.x; x <= high.x; ++x)
                        for (long long y = low.y; y <= high.y; ++y)
                            for (long long z = low.z; z <= high.z; ++z) edgeCells_[{x, y, z}].push_back(edgeIndex);
                }
            }
            membraneEdges_.push_back(edge);
        }
    }

    // Visits (id, coord) of every subnode in the cells touching the box around a and b grown by
    // margin: a superset of the subnodes within margin of segment ab.
    template<class Visit>
    void forEachSubnodeNear(const Vector3& a, const Vector3& b, double margin, Visit&& visit) const {
        forEachCellNear(subnodeCells_, a, b, margin, [&](const std::vector<SubnodeEntry>& entries) {
            for (const SubnodeEntry& entry : entries) visit(entry.id, entry.coord);
        });
    }

    // Membrane edges whose box touches the box around a and b grown by margin, in the order a
    // scan over the model's membranes meets them.
    std::vector<std::size_t> membraneEdgesNear(const Vector3& a, const Vector3& b, double margin) const {
        std::vector<std::size_t> found = largeEdges_;
        forEachCellNear(edgeCells_, a, b, margin, [&](const std::vector<std::size_t>& entries) {
            found.insert(found.end(), entries.begin(), entries.end());
        });
        std::sort(found.begin(), found.end());
        found.erase(std::unique(found.begin(), found.end()), found.end());
        return found;
    }

    const MembraneEdge& membraneEdge(std::size_t index) const { return membraneEdges_[index]; }
    bool isMembraneSubnode(int subnodeId) const { return membraneSubnodes_.contains(subnodeId); }
    bool hasMembraneEdge(int a, int b) const { return edgeIndexByKey_.contains(edgeKey(a, b)); }

private:
    struct CellKey {
        long long x = 0;
        long long y = 0;
        long long z = 0;
        bool operator==(const CellKey&) const = default;
    };
    struct CellKeyHash {
        std::size_t operator()(const CellKey& key) const noexcept {
            std::size_t hash = std::hash<long long>{}(key.x);
            hash = hash * 1000003u ^ std::hash<long long>{}(key.y);
            return hash * 1000003u ^ std::hash<long long>{}(key.z);
        }
    };
    struct SubnodeEntry {
        int id = 0;
        Vector3 coord = Vector3::Zero();
    };
    static constexpr double kMaxEdgeCells = 4096.0;

    static std::uint64_t edgeKey(int a, int b) {
        const auto [low, high] = std::minmax(a, b);
        return (static_cast<std::uint64_t>(static_cast<std::uint32_t>(low)) << 32)
               | static_cast<std::uint32_t>(high);
    }
    static double cellCount(const CellKey& low, const CellKey& high) {
        return static_cast<double>(high.x - low.x + 1) * static_cast<double>(high.y - low.y + 1)
               * static_cast<double>(high.z - low.z + 1);
    }
    CellKey cellOf(const Vector3& point) const {
        return {static_cast<long long>(std::floor(point.x() / cellSize_)),
                static_cast<long long>(std::floor(point.y() / cellSize_)),
                static_cast<long long>(std::floor(point.z() / cellSize_))};
    }

    template<class Cells, class Visit>
    void forEachCellNear(const Cells& cells, const Vector3& a, const Vector3& b, double margin, Visit&& visit) const {
        const Vector3 grow = Vector3::Constant(margin);
        const CellKey low = cellOf(a.cwiseMin(b) - grow);
        const CellKey high = cellOf(a.cwiseMax(b) + grow);
        if (cellCount(low, high) > static_cast<double>(cells.size())) {
            for (const auto& [key, entries] : cells) {
                if (key.x >= low.x && key.x <= high.x && key.y >= low.y && key.y <= high.y
                    && key.z >= low.z && key.z <= high.z) {
                    visit(entries);
                }
            }
            return;
        }
        for (long long x = low.x; x <= high.x; ++x) {
            for (long long y = low.y; y <= high.y; ++y) {
                for (long long z = low.z; z <= high.z; ++z) {
                    const auto it = cells.find(CellKey{x, y, z});
                    if (it != cells.end()) visit(it->second);
                }
            }
        }
    }

    double cellSize_ = 1.0;
    std::unordered_map<CellKey, std::vector<SubnodeEntry>, CellKeyHash> subnodeCells_;
    std::unordered_set<int> membraneSubnodes_;
    std::vector<MembraneEdge> membraneEdges_;
    std::unordered_map<std::uint64_t, std::size_t> edgeIndexByKey_;
    std::unordered_map<CellKey, std::vector<std::size_t>, CellKeyHash> edgeCells_;
    std::vector<std::size_t> largeEdges_;
};

std::vector<SegmentReusePoint> collectExistingSubnodesOnSegment(const GuiModel& guiModel,
                                                                int startSubnodeId,
                                                                int endSubnodeId,
                                                                QString* errorMessage = nullptr,
                                                                const PatchModelIndex* index = nullptr);
int uniformDivisionCountForSegmentPoints(const std::vector<SegmentReusePoint>& points);
bool subnodeIsConnectedToMembrane(const GuiModel& guiModel, int subnodeId);

double cross2(const Point2& a, const Point2& b, const Point2& c) {
    return (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
}

double dist2(const Point2& a, const Point2& b) {
    const double dx = a.x - b.x;
    const double dy = a.y - b.y;
    return dx * dx + dy * dy;
}

double pointSegmentDistance2(const Point2& p, const Point2& a, const Point2& b) {
    const double abx = b.x - a.x;
    const double aby = b.y - a.y;
    const double apx = p.x - a.x;
    const double apy = p.y - a.y;
    const double ab2 = abx * abx + aby * aby;
    if (ab2 <= kEpsilon) {
        return dist2(p, a);
    }
    const double t = std::clamp((apx * abx + apy * aby) / ab2, 0.0, 1.0);
    const Point2 projection{a.x + t * abx, a.y + t * aby};
    return dist2(p, projection);
}

bool pointInTriangle2(const Point2& p, const Point2& a, const Point2& b, const Point2& c) {
    const double c1 = cross2(a, b, p);
    const double c2 = cross2(b, c, p);
    const double c3 = cross2(c, a, p);
    const bool hasNeg = (c1 < -kEpsilon) || (c2 < -kEpsilon) || (c3 < -kEpsilon);
    const bool hasPos = (c1 > kEpsilon) || (c2 > kEpsilon) || (c3 > kEpsilon);
    return !(hasNeg && hasPos);
}

bool pointInPolygon2(const Point2& p, const std::vector<Point2>& polygon) {
    if (polygon.size() < 3) {
        return false;
    }

    for (std::size_t idx = 0; idx < polygon.size(); ++idx) {
        const Point2& a = polygon[idx];
        const Point2& b = polygon[(idx + 1) % polygon.size()];
        if (pointSegmentDistance2(p, a, b) <= 1.0e-18) {
            return true;
        }
    }

    bool inside = false;
    for (std::size_t i = 0, j = polygon.size() - 1; i < polygon.size(); j = i++) {
        const Point2& pi = polygon[i];
        const Point2& pj = polygon[j];
        if ((pi.y > p.y) == (pj.y > p.y)) {
            continue;
        }

        const double dy = pj.y - pi.y;
        if (std::abs(dy) <= kEpsilon) {
            continue;
        }

        const double xIntersect = pi.x + (p.y - pi.y) * (pj.x - pi.x) / dy;
        if (p.x < xIntersect) {
            inside = !inside;
        }
    }
    return inside;
}

Vector3 coordForSubnode(const GuiModel& guiModel, int subnodeId) {
    const gt::model::Subnode* subnode = guiModel.findSubnode(subnodeId);
    return subnode == nullptr ? Vector3::Zero() : subnode->preciseLocalCoord;
}

QString subnodeNameForPatch(int index) {
    return QStringLiteral("P%1").arg(index + 1);
}

bool collectElementChain(const GuiModel& guiModel,
                         int elementId,
                         std::vector<int>* chainOut,
                         QString* errorMessage) {
    if (chainOut == nullptr) {
        return false;
    }
    chainOut->clear();
    const Element* element = guiModel.findElement(elementId);
    if (element == nullptr) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("Boundary element %1 does not exist.").arg(elementId);
        }
        return false;
    }
    if (gt::model::isMembraneElement(*element) || element->subnodeIds.size() < 2) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("Boundary element %1 is not a valid line element.").arg(elementId);
        }
        return false;
    }
    *chainOut = element->subnodeIds;
    return chainOut->size() >= 2;
}

bool collectBeamElementChain(const GuiModel& guiModel,
                             int beamElementId,
                             std::vector<int>* chainOut,
                             QString* errorMessage) {
    if (chainOut == nullptr) {
        return false;
    }
    chainOut->clear();
    const BeamElement* beam = guiModel.findBeamElement(beamElementId);
    if (beam == nullptr) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("Boundary beam %1 does not exist.").arg(beamElementId);
        }
        return false;
    }
    if (beam->startSubnodeId <= 0
        || beam->endSubnodeId <= 0
        || beam->startSubnodeId == beam->endSubnodeId) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("Boundary beam %1 is not valid.").arg(beamElementId);
        }
        return false;
    }
    *chainOut = {beam->startSubnodeId, beam->endSubnodeId};
    return true;
}

bool orientBoundaryEdges(const GuiModel& guiModel,
                         const std::vector<MembraneBoundaryEdgeInput>& inputs,
                         std::vector<OrientedBoundaryEdge>* edgesOut,
                         QString* errorMessage) {
    if (edgesOut == nullptr) {
        return false;
    }
    edgesOut->clear();
    if (inputs.size() < 3) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("At least three boundary segments are required.");
        }
        return false;
    }

    std::vector<OrientedBoundaryEdge> remaining;
    remaining.reserve(inputs.size());
    for (const MembraneBoundaryEdgeInput& input : inputs) {
        OrientedBoundaryEdge edge;
        edge.startSubnodeId = input.startSubnodeId;
        edge.endSubnodeId = input.endSubnodeId;
        edge.sourceElementId = input.sourceElementId;
        edge.sourceBeamElementId = input.sourceBeamElementId;
        edge.preserveSourceElement = input.preserveSourceElement;
        if (edge.sourceElementId > 0 && edge.sourceBeamElementId > 0) {
            if (errorMessage != nullptr) {
                *errorMessage = QStringLiteral("A boundary segment cannot reference both a line and a beam.");
            }
            return false;
        }
        if (input.chainSubnodeIds.size() >= 2) {
            edge.chainSubnodeIds = input.chainSubnodeIds;
        } else if (edge.sourceElementId > 0) {
            if (!collectElementChain(guiModel, edge.sourceElementId, &edge.chainSubnodeIds, errorMessage)) {
                return false;
            }
        } else if (edge.sourceBeamElementId > 0) {
            if (!collectBeamElementChain(guiModel, edge.sourceBeamElementId, &edge.chainSubnodeIds, errorMessage)) {
                return false;
            }
        } else {
            if (edge.startSubnodeId <= 0 || edge.endSubnodeId <= 0 || edge.startSubnodeId == edge.endSubnodeId) {
                if (errorMessage != nullptr) {
                    *errorMessage = QStringLiteral("A boundary segment is not valid.");
                }
                return false;
            }
            edge.chainSubnodeIds = {edge.startSubnodeId, edge.endSubnodeId};
        }
        if (edge.chainSubnodeIds.size() < 2) {
            if (errorMessage != nullptr) {
                *errorMessage = QStringLiteral("A boundary segment contains fewer than two points.");
            }
            return false;
        }
        edge.startSubnodeId = edge.chainSubnodeIds.front();
        edge.endSubnodeId = edge.chainSubnodeIds.back();
        remaining.push_back(edge);
    }

    std::vector<OrientedBoundaryEdge> ordered;
    ordered.reserve(remaining.size());
    ordered.push_back(remaining.front());
    remaining.erase(remaining.begin());

    while (!remaining.empty()) {
        const int tailId = ordered.back().endSubnodeId;
        bool matched = false;
        for (std::size_t idx = 0; idx < remaining.size(); ++idx) {
            OrientedBoundaryEdge candidate = remaining[idx];
            if (candidate.startSubnodeId == tailId) {
                ordered.push_back(candidate);
                remaining.erase(remaining.begin() + static_cast<std::ptrdiff_t>(idx));
                matched = true;
                break;
            }
            if (candidate.endSubnodeId == tailId) {
                std::reverse(candidate.chainSubnodeIds.begin(), candidate.chainSubnodeIds.end());
                candidate.startSubnodeId = candidate.chainSubnodeIds.front();
                candidate.endSubnodeId = candidate.chainSubnodeIds.back();
                ordered.push_back(candidate);
                remaining.erase(remaining.begin() + static_cast<std::ptrdiff_t>(idx));
                matched = true;
                break;
            }
        }
        if (!matched) {
            if (errorMessage != nullptr) {
                *errorMessage = QStringLiteral("Boundary segments do not form a continuous closed loop.");
            }
            return false;
        }
    }

    if (ordered.front().startSubnodeId != ordered.back().endSubnodeId) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("Boundary loop is not closed.");
        }
        return false;
    }

    *edgesOut = std::move(ordered);
    return true;
}

PlaneFrame buildPlaneFrame(const std::vector<Vector3>& boundaryCoords) {
    PlaneFrame frame;
    if (boundaryCoords.empty()) {
        return frame;
    }

    Vector3 centroid = Vector3::Zero();
    for (const Vector3& coord : boundaryCoords) {
        centroid += coord;
    }
    centroid /= static_cast<double>(boundaryCoords.size());
    frame.origin = centroid;

    Matrix covariance = Matrix::Zero(3, 3);
    for (const Vector3& coord : boundaryCoords) {
        const Vector3 diff = coord - centroid;
        covariance += diff * diff.transpose();
    }

    gt::math::Vector eigenvalues;
    gt::math::Matrix eigenvectors;
    if (gt::math::denseSelfAdjointEigenSolve(covariance, &eigenvalues, &eigenvectors)) {
        frame.axisN = eigenvectors.col(0).normalized();
        frame.axisU = eigenvectors.col(2).normalized();
        frame.axisV = frame.axisN.cross(frame.axisU).normalized();
        if (frame.axisV.squaredNorm() <= kEpsilon) {
            frame.axisV = eigenvectors.col(1).normalized();
        }
        if (frame.axisU.squaredNorm() <= kEpsilon || frame.axisV.squaredNorm() <= kEpsilon) {
            frame.axisU = Vector3::UnitX();
            frame.axisV = Vector3::UnitY();
            frame.axisN = Vector3::UnitZ();
        }
    }
    return frame;
}

Point2 projectPointToPlane(const PlaneFrame& frame, const Vector3& point) {
    const Vector3 diff = point - frame.origin;
    return Point2{diff.dot(frame.axisU), diff.dot(frame.axisV)};
}

Vector3 liftPointFromPlane(const PlaneFrame& frame, const Point2& uv, double offset = 0.0) {
    return frame.origin + uv.x * frame.axisU + uv.y * frame.axisV + offset * frame.axisN;
}

double polygonSignedArea(const std::vector<Point2>& polygon) {
    if (polygon.size() < 3) {
        return 0.0;
    }
    double area = 0.0;
    for (std::size_t idx = 0; idx < polygon.size(); ++idx) {
        const Point2& a = polygon[idx];
        const Point2& b = polygon[(idx + 1) % polygon.size()];
        area += a.x * b.y - b.x * a.y;
    }
    return 0.5 * area;
}

double dotPoint2(const Point2& a, const Point2& b) {
    return a.x * b.x + a.y * b.y;
}

Point2 addPoint2(const Point2& a, const Point2& b) {
    return Point2{a.x + b.x, a.y + b.y};
}

Point2 subtractPoint2(const Point2& a, const Point2& b) {
    return Point2{a.x - b.x, a.y - b.y};
}

Point2 scalePoint2(const Point2& value, double scale) {
    return Point2{value.x * scale, value.y * scale};
}

double pointNorm2(const Point2& value) {
    return dotPoint2(value, value);
}

double pointNorm(const Point2& value) {
    return std::sqrt(std::max(0.0, pointNorm2(value)));
}

Point2 normalizePoint2(const Point2& value, const Point2& fallback = Point2{1.0, 0.0}) {
    const double length = pointNorm(value);
    if (length <= kEpsilon) {
        return fallback;
    }
    return Point2{value.x / length, value.y / length};
}

Point2 polygonCentroid2(const std::vector<Point2>& polygon) {
    if (polygon.empty()) {
        return Point2{};
    }

    double twiceArea = 0.0;
    Point2 centroid{};
    for (std::size_t idx = 0; idx < polygon.size(); ++idx) {
        const Point2& a = polygon[idx];
        const Point2& b = polygon[(idx + 1) % polygon.size()];
        const double cross = a.x * b.y - b.x * a.y;
        twiceArea += cross;
        centroid.x += (a.x + b.x) * cross;
        centroid.y += (a.y + b.y) * cross;
    }

    if (std::abs(twiceArea) <= kEpsilon) {
        Point2 average{};
        for (const Point2& point : polygon) {
            average.x += point.x;
            average.y += point.y;
        }
        const double count = static_cast<double>(polygon.size());
        return Point2{average.x / count, average.y / count};
    }

    return Point2{
        centroid.x / (3.0 * twiceArea),
        centroid.y / (3.0 * twiceArea)
    };
}

double pointBoundaryDistance2(const Point2& point, const std::vector<Point2>& polygon) {
    double distance2 = std::numeric_limits<double>::max();
    for (std::size_t idx = 0; idx < polygon.size(); ++idx) {
        const Point2& a = polygon[idx];
        const Point2& b = polygon[(idx + 1) % polygon.size()];
        distance2 = std::min(distance2, pointSegmentDistance2(point, a, b));
    }
    return distance2;
}

double nearestPointDistance2(const Point2& point,
                             const std::vector<Point2>& points,
                             int skipIndex = -1) {
    double distance2 = std::numeric_limits<double>::max();
    for (int idx = 0; idx < static_cast<int>(points.size()); ++idx) {
        if (idx == skipIndex) {
            continue;
        }
        distance2 = std::min(distance2, dist2(point, points[static_cast<std::size_t>(idx)]));
    }
    return distance2;
}

int estimateInteriorPointCount(const std::vector<Point2>& polygon,
                               std::size_t boundaryCount,
                               double spacing) {
    if (polygon.size() < 3 || spacing <= kEpsilon) {
        return 0;
    }
    const double targetTriangleArea2 = 0.5 * std::sqrt(3.0) * spacing * spacing;
    if (targetTriangleArea2 <= kEpsilon) {
        return 0;
    }
    const double area2 = std::abs(2.0 * polygonSignedArea(polygon));
    const double triangleCount = area2 / std::max(targetTriangleArea2, kEpsilon);
    const double estimate =
        0.5 * triangleCount - 0.5 * static_cast<double>(boundaryCount) + 1.0;
    return std::max(0, static_cast<int>(std::lround(estimate)));
}

void makeTriangleCCW(std::array<int, 3>* tri,
                     const std::vector<MeshPoint2>& points);

void refineInteriorSamples(std::vector<MeshPoint2>* points,
                           std::vector<std::array<int, 3>>* triangles,
                           const std::vector<Point2>& boundaryPolygon,
                           const std::vector<int>& boundaryIndices,
                           double spacing);

void smoothInteriorSamples(std::vector<MeshPoint2>* points,
                           const std::vector<std::array<int, 3>>& triangles,
                           const std::vector<Point2>& boundaryPolygon,
                           double spacing);

void optimizeTriangulationByEdgeFlips(std::vector<std::array<int, 3>>* triangles,
                                      const std::vector<MeshPoint2>& points,
                                      const std::vector<int>& boundaryIndices);

void rebuildCoordsFromUv(const PlaneFrame& frame,
                         const std::vector<MeshPoint2>& meshPoints,
                         std::vector<Vector3>* coords);

bool insertPointIntoTriangulation(std::vector<std::array<int, 3>>* triangles,
                                  const std::vector<MeshPoint2>& points,
                                  int pointIndex);

std::uint64_t canonicalEdgeKey(int a, int b);

void computePolygonPrincipalAxes(const std::vector<Point2>& polygon,
                                 Point2* originOut,
                                 Point2* axisUOut,
                                 Point2* axisVOut) {
    if (originOut == nullptr || axisUOut == nullptr || axisVOut == nullptr) {
        return;
    }

    const Point2 centroid = polygonCentroid2(polygon);
    double xx = 0.0;
    double xy = 0.0;
    double yy = 0.0;
    for (const Point2& point : polygon) {
        const Point2 diff = subtractPoint2(point, centroid);
        xx += diff.x * diff.x;
        xy += diff.x * diff.y;
        yy += diff.y * diff.y;
    }

    const double angle = 0.5 * std::atan2(2.0 * xy, xx - yy);
    const Point2 axisU = normalizePoint2(Point2{std::cos(angle), std::sin(angle)});
    const Point2 axisV = Point2{-axisU.y, axisU.x};

    *originOut = centroid;
    *axisUOut = axisU;
    *axisVOut = axisV;
}

Point2 projectToLocalFrame2(const Point2& point,
                            const Point2& origin,
                            const Point2& axisU,
                            const Point2& axisV) {
    const Point2 diff = subtractPoint2(point, origin);
    return Point2{dotPoint2(diff, axisU), dotPoint2(diff, axisV)};
}

Point2 projectFromLocalFrame2(const Point2& point,
                              const Point2& origin,
                              const Point2& axisU,
                              const Point2& axisV) {
    return Point2{
        origin.x + point.x * axisU.x + point.y * axisV.x,
        origin.y + point.x * axisU.y + point.y * axisV.y
    };
}

std::vector<Point2> generateHexLatticeInteriorSamples(const std::vector<Point2>& polygon,
                                                      const Point2& origin,
                                                      const Point2& axisU,
                                                      const Point2& axisV,
                                                      double spacing,
                                                      double phaseU,
                                                      double phaseV) {
    std::vector<Point2> samples;
    if (polygon.size() < 3 || spacing <= kEpsilon) {
        return samples;
    }

    std::vector<Point2> localPolygon;
    localPolygon.reserve(polygon.size());
    double minU = std::numeric_limits<double>::max();
    double maxU = std::numeric_limits<double>::lowest();
    double minV = std::numeric_limits<double>::max();
    double maxV = std::numeric_limits<double>::lowest();
    for (const Point2& point : polygon) {
        const Point2 local = projectToLocalFrame2(point, origin, axisU, axisV);
        localPolygon.push_back(local);
        minU = std::min(minU, local.x);
        maxU = std::max(maxU, local.x);
        minV = std::min(minV, local.y);
        maxV = std::max(maxV, local.y);
    }

    const double rowHeight = spacing * std::sqrt(3.0) * 0.5;
    const double boundaryClearance2 = 0.18 * spacing * spacing;
    const double minimumPointDistance2 = 0.36 * spacing * spacing;

    const int rowMin = static_cast<int>(std::floor((minV - phaseV) / std::max(rowHeight, kEpsilon))) - 1;
    const int rowMax = static_cast<int>(std::ceil((maxV - phaseV) / std::max(rowHeight, kEpsilon))) + 1;

    for (int row = rowMin; row <= rowMax; ++row) {
        const double v = phaseV + static_cast<double>(row) * rowHeight;
        const bool oddRow = (std::abs(row) % 2) == 1;
        const double latticeOffsetU = phaseU + (oddRow ? 0.5 * spacing : 0.0);
        const int colMin = static_cast<int>(std::floor((minU - latticeOffsetU) / std::max(spacing, kEpsilon))) - 1;
        const int colMax = static_cast<int>(std::ceil((maxU - latticeOffsetU) / std::max(spacing, kEpsilon))) + 1;
        for (int col = colMin; col <= colMax; ++col) {
            const Point2 localCandidate{
                latticeOffsetU + static_cast<double>(col) * spacing,
                v
            };
            const Point2 candidate = projectFromLocalFrame2(localCandidate, origin, axisU, axisV);
            if (!pointInPolygon2(candidate, polygon)) {
                continue;
            }
            if (pointBoundaryDistance2(candidate, polygon) <= boundaryClearance2) {
                continue;
            }
            bool tooClose = false;
            for (const Point2& existing : samples) {
                if (dist2(existing, candidate) <= minimumPointDistance2) {
                    tooClose = true;
                    break;
                }
            }
            if (!tooClose) {
                samples.push_back(candidate);
            }
        }
    }

    return samples;
}

double scoreInteriorSampleSet(const std::vector<Point2>& samples,
                              const std::vector<Point2>& boundaryPolygon,
                              double spacing,
                              int targetCount) {
    const double countError =
        static_cast<double>(samples.size()) - static_cast<double>(targetCount);
    if (samples.empty()) {
        return targetCount <= 0 ? 0.0 : 5.0 + 0.4 * countError * countError;
    }

    double penalty = 0.10 * countError * countError;
    for (int idx = 0; idx < static_cast<int>(samples.size()); ++idx) {
        const Point2& point = samples[static_cast<std::size_t>(idx)];
        double nearestDistance2Value = nearestPointDistance2(point, samples, idx);
        for (const Point2& boundaryPoint : boundaryPolygon) {
            nearestDistance2Value = std::min(nearestDistance2Value, dist2(point, boundaryPoint));
        }

        const double nearestDistance = std::sqrt(std::max(kEpsilon, nearestDistance2Value));
        const double boundaryDistance =
            std::sqrt(std::max(kEpsilon, pointBoundaryDistance2(point, boundaryPolygon)));
        const double normalizedNeighborError = (nearestDistance - spacing) / std::max(spacing, kEpsilon);
        penalty += normalizedNeighborError * normalizedNeighborError;

        if (boundaryDistance < 0.55 * spacing) {
            const double ratio = (0.55 * spacing - boundaryDistance) / std::max(spacing, kEpsilon);
            penalty += 3.0 * ratio * ratio;
        } else if (boundaryDistance > 1.35 * spacing) {
            const double ratio = (boundaryDistance - 1.35 * spacing) / std::max(spacing, kEpsilon);
            penalty += 0.2 * ratio * ratio;
        }
    }

    return penalty / static_cast<double>(samples.size());
}

bool nearlySamePoint2(const Point2& a, const Point2& b, double tol = 1.0e-8) {
    return dist2(a, b) <= tol * tol;
}

struct BoundarySpacingKey {
    int sourceElementId = 0;
    int sourceStartSubnodeId = 0;
    int sourceEndSubnodeId = 0;
};

struct BoundarySpacingUnit {
    double length = 0.0;
    bool preservedMembraneBoundary = false;
    BoundarySpacingKey key;
};

bool sameBoundarySpacingKey(const BoundarySpacingKey& lhs, const BoundarySpacingKey& rhs) {
    return lhs.sourceElementId == rhs.sourceElementId
           && lhs.sourceStartSubnodeId == rhs.sourceStartSubnodeId
           && lhs.sourceEndSubnodeId == rhs.sourceEndSubnodeId;
}

bool canMergeBoundarySpacingUnits(const BoundarySpacingUnit& lhs, const BoundarySpacingUnit& rhs) {
    return lhs.preservedMembraneBoundary
           && rhs.preservedMembraneBoundary
           && sameBoundarySpacingKey(lhs.key, rhs.key);
}

bool preservedBoundarySpacingKey(const GuiModel& guiModel,
                                 const OrientedBoundaryEdge& edge,
                                 BoundarySpacingKey* keyOut) {
    if (keyOut == nullptr || edge.sourceElementId <= 0) {
        return false;
    }
    const Element* element = guiModel.findElement(edge.sourceElementId);
    if (element == nullptr || !element->membraneBoundarySegment) {
        return false;
    }

    BoundarySpacingKey key;
    key.sourceElementId = element->membraneBoundarySourceElementId > 0
                              ? element->membraneBoundarySourceElementId
                              : element->id;
    key.sourceStartSubnodeId = element->membraneBoundarySourceStartSubnodeId;
    key.sourceEndSubnodeId = element->membraneBoundarySourceEndSubnodeId;
    if (key.sourceStartSubnodeId > key.sourceEndSubnodeId) {
        std::swap(key.sourceStartSubnodeId, key.sourceEndSubnodeId);
    }
    *keyOut = key;
    return true;
}

double subnodeSegmentLength(const GuiModel& guiModel, int startSubnodeId, int endSubnodeId) {
    const Vector3 a = coordForSubnode(guiModel, startSubnodeId);
    const Vector3 b = coordForSubnode(guiModel, endSubnodeId);
    return (b - a).norm();
}

double boundaryChainLength(const GuiModel& guiModel, const std::vector<int>& subnodeIds) {
    double length = 0.0;
    for (std::size_t idx = 0; idx + 1 < subnodeIds.size(); ++idx) {
        length += subnodeSegmentLength(guiModel, subnodeIds[idx], subnodeIds[idx + 1]);
    }
    return length;
}

double boundaryAverageSegmentLength(const GuiModel& guiModel,
                                    const std::vector<OrientedBoundaryEdge>& boundaryEdges) {
    std::vector<BoundarySpacingUnit> units;
    for (const OrientedBoundaryEdge& edge : boundaryEdges) {
        BoundarySpacingKey preservedKey;
        if (preservedBoundarySpacingKey(guiModel, edge, &preservedKey)) {
            BoundarySpacingUnit unit;
            unit.length = boundaryChainLength(guiModel, edge.chainSubnodeIds);
            unit.preservedMembraneBoundary = true;
            unit.key = preservedKey;
            if (unit.length > kEpsilon) {
                units.push_back(unit);
            }
            continue;
        }

        for (std::size_t idx = 0; idx + 1 < edge.chainSubnodeIds.size(); ++idx) {
            BoundarySpacingUnit unit;
            unit.length = subnodeSegmentLength(guiModel, edge.chainSubnodeIds[idx], edge.chainSubnodeIds[idx + 1]);
            if (unit.length > kEpsilon) {
                units.push_back(unit);
            }
        }
    }

    if (units.empty()) {
        return 1.0;
    }

    int startIndex = 0;
    for (int idx = 0; idx < static_cast<int>(units.size()); ++idx) {
        const int previousIndex = (idx + static_cast<int>(units.size()) - 1) % static_cast<int>(units.size());
        if (!canMergeBoundarySpacingUnits(units[static_cast<std::size_t>(previousIndex)],
                                          units[static_cast<std::size_t>(idx)])) {
            startIndex = idx;
            break;
        }
    }

    double totalLength = 0.0;
    int logicalSegmentCount = 0;
    int offset = 0;
    while (offset < static_cast<int>(units.size())) {
        const int idx = (startIndex + offset) % static_cast<int>(units.size());
        BoundarySpacingUnit current = units[static_cast<std::size_t>(idx)];
        ++offset;

        while (offset < static_cast<int>(units.size())) {
            const int nextIdx = (startIndex + offset) % static_cast<int>(units.size());
            const BoundarySpacingUnit& next = units[static_cast<std::size_t>(nextIdx)];
            if (!canMergeBoundarySpacingUnits(current, next)) {
                break;
            }
            current.length += next.length;
            ++offset;
        }

        totalLength += current.length;
        ++logicalSegmentCount;
    }

    return logicalSegmentCount > 0 ? totalLength / static_cast<double>(logicalSegmentCount) : 1.0;
}

std::vector<Vector3> collectBoundaryCoordsForFrame(const GuiModel& guiModel,
                                                   const std::vector<OrientedBoundaryEdge>& boundaryEdges) {
    std::vector<Vector3> coords;
    coords.reserve(boundaryEdges.size() * 2);
    int lastSubnodeId = 0;
    for (const OrientedBoundaryEdge& edge : boundaryEdges) {
        for (int subnodeId : edge.chainSubnodeIds) {
            if (subnodeId <= 0 || subnodeId == lastSubnodeId) {
                continue;
            }
            coords.push_back(coordForSubnode(guiModel, subnodeId));
            lastSubnodeId = subnodeId;
        }
    }
    return coords;
}

struct ProtectedBoundarySpan {
    double first = 0.0;
    double last = 1.0;
};

bool collectProtectedBoundarySpans(const GuiModel& guiModel,
                                   int startSubnodeId,
                                   int endSubnodeId,
                                   const std::vector<SegmentReusePoint>& points,
                                   std::vector<ProtectedBoundarySpan>* spans,
                                   QString* errorMessage,
                                   const PatchModelIndex* index) {
    spans->clear();
    const Vector3 a = coordForSubnode(guiModel, startSubnodeId);
    const Vector3 ab = coordForSubnode(guiModel, endSubnodeId) - a;
    const double length2 = ab.squaredNorm();
    if (length2 <= kEpsilon * kEpsilon) return false;
    const double length = std::sqrt(length2);
    const double distanceTolerance = std::max(1.0e-8, length * 1.0e-7);
    const double parameterTolerance = std::max(1.0e-9, distanceTolerance / length);
    // Each unique membrane edge, oriented as in the first membrane that has it.
    const auto visitEdge = [&](int firstId, int lastId, int elementId, const Vector3& firstCoord, const Vector3& lastCoord) {
        double first = (firstCoord - a).dot(ab) / length2;
        double last = (lastCoord - a).dot(ab) / length2;
        if ((firstCoord - (a + first * ab)).norm() > distanceTolerance
            || (lastCoord - (a + last * ab)).norm() > distanceTolerance) return true;
        if (first > last) { std::swap(first, last); std::swap(firstId, lastId); }
        if (last - first <= parameterTolerance || last <= parameterTolerance || first >= 1.0 - parameterTolerance) return true;

        // A point merely touching another membrane is not a shared edge.
        // An actual overlapping edge must retain its node IDs and segmentation.
        for (const auto& point : points) {
            if (point.t < first - parameterTolerance || point.t > last + parameterTolerance) continue;
            const bool atFirst = std::abs(point.t - first) <= parameterTolerance && point.subnodeId == firstId;
            const bool atLast = std::abs(point.t - last) <= parameterTolerance && point.subnodeId == lastId;
            if (atFirst || atLast) continue;
            if (errorMessage != nullptr) {
                *errorMessage = QStringLiteral("节点 %1 位于已有膜单元 %2 的边 %3–%4 上，但该膜边没有连接此节点。请先同步细分或重新生成原膜，再创建相邻膜，避免产生未连接的 T 结点。")
                    .arg(point.subnodeId).arg(elementId).arg(firstId).arg(lastId);
            }
            return false;
        }
        spans->push_back({std::clamp(first, 0.0, 1.0), std::clamp(last, 0.0, 1.0)});
        return true;
    };
    if (index != nullptr) {
        // An edge that counts lies within the tolerance of the segment somewhere, so its box
        // touches the segment's box grown by the tolerance.
        const double margin = distanceTolerance * (1.0 + 1.0e-6) + 1.0e-12;
        for (std::size_t edgeIndex : index->membraneEdgesNear(a, a + ab, margin)) {
            const PatchModelIndex::MembraneEdge& edge = index->membraneEdge(edgeIndex);
            if (edge.hasCoords && !visitEdge(edge.firstId, edge.lastId, edge.elementId, edge.first, edge.last)) {
                return false;
            }
        }
        return true;
    }
    std::set<std::pair<int, int>> visited;
    for (const Element& element : guiModel.elements()) {
        if (!gt::model::isMembraneElement(element) || element.subnodeIds.size() < 3) continue;
        for (std::size_t i = 0; i < element.subnodeIds.size(); ++i) {
            const int firstId = element.subnodeIds[i];
            const int lastId = element.subnodeIds[(i + 1) % element.subnodeIds.size()];
            if (!visited.insert(std::minmax(firstId, lastId)).second) continue;
            const auto* firstNode = guiModel.findSubnode(firstId);
            const auto* lastNode = guiModel.findSubnode(lastId);
            if (firstNode == nullptr || lastNode == nullptr) continue;
            if (!visitEdge(firstId, lastId, element.id, firstNode->preciseLocalCoord, lastNode->preciseLocalCoord)) {
                return false;
            }
        }
    }
    return true;
}

bool buildBoundarySamples(const PlaneFrame& frame,
                          const GuiModel& guiModel,
                          const std::vector<OrientedBoundaryEdge>& boundaryEdges,
                          double targetSpacing,
                          std::vector<MeshPoint2>* meshPointsOut,
                          std::vector<Vector3>* coordsOut,
                          std::vector<int>* boundaryIndicesOut,
                          std::vector<MembranePatchMesh::BoundaryPolyline>* polylinesOut,
                          QString* errorMessage,
                          const PatchModelIndex* index) {
    if (meshPointsOut == nullptr || coordsOut == nullptr || boundaryIndicesOut == nullptr || polylinesOut == nullptr) {
        return false;
    }

    meshPointsOut->clear();
    coordsOut->clear();
    boundaryIndicesOut->clear();
    polylinesOut->clear();

    if (boundaryEdges.empty()) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("The membrane boundary is empty.");
        }
        return false;
    }

    const int firstBoundarySubnodeId = boundaryEdges.front().startSubnodeId;
    if (firstBoundarySubnodeId <= 0) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("The membrane boundary start point is invalid.");
        }
        return false;
    }

    auto appendBoundaryNode =
        [&](const Vector3& coord,
            int existingSubnodeId,
            int boundarySegmentOrder,
            double boundarySegmentT) -> int {
            const Point2 uv = projectPointToPlane(frame, coord);
            if (!meshPointsOut->empty()) {
                const MeshPoint2& lastPoint = meshPointsOut->back();
                const Vector3& lastCoord = coordsOut->back();
                if ((lastCoord - coord).norm() <= 1.0e-9
                    && ((existingSubnodeId > 0 && lastPoint.sourceBoundarySubnodeId == existingSubnodeId)
                        || existingSubnodeId <= 0
                        || lastPoint.sourceBoundarySubnodeId <= 0)) {
                    return static_cast<int>(meshPointsOut->size()) - 1;
                }
            }
            MeshPoint2 point;
            point.uv = uv;
            point.boundary = true;
            point.sourceBoundarySubnodeId = existingSubnodeId;
            point.boundarySegmentOrder = boundarySegmentOrder;
            point.boundarySegmentT = boundarySegmentT;
            point.boundaryCoord = coord;
            point.hasBoundaryCoord = true;
            meshPointsOut->push_back(point);
            coordsOut->push_back(coord);
            boundaryIndicesOut->push_back(static_cast<int>(meshPointsOut->size()) - 1);
            return static_cast<int>(meshPointsOut->size()) - 1;
        };

    const double spacing = std::max(targetSpacing, 1.0e-6);
    int firstBoundaryIndex = -1;

    for (std::size_t edgeIdx = 0; edgeIdx < boundaryEdges.size(); ++edgeIdx) {
        const OrientedBoundaryEdge& edge = boundaryEdges[edgeIdx];
        if (edge.chainSubnodeIds.size() < 2) {
            if (errorMessage != nullptr) {
                *errorMessage = QStringLiteral("A boundary segment contains fewer than two points.");
            }
            return false;
        }

        MembranePatchMesh::BoundaryPolyline polyline;
        polyline.startSubnodeId = edge.startSubnodeId;
        polyline.endSubnodeId = edge.endSubnodeId;
        polyline.sourceElementId = edge.sourceElementId;
        polyline.sourceBeamElementId = edge.sourceBeamElementId;
        polyline.preserveSourceElement = edge.preserveSourceElement;
        if (edge.sourceElementId > 0) {
            const Element* sourceElement = guiModel.findElement(edge.sourceElementId);
            polyline.preserveSourceElement =
                polyline.preserveSourceElement
                || (sourceElement != nullptr && sourceElement->membraneBoundarySegment);
        }

        for (std::size_t segIdx = 0; segIdx + 1 < edge.chainSubnodeIds.size(); ++segIdx) {
            const int startSubnodeId = edge.chainSubnodeIds[segIdx];
            const int endSubnodeId = edge.chainSubnodeIds[segIdx + 1];
            const Vector3 startCoord = coordForSubnode(guiModel, startSubnodeId);
            const Vector3 endCoord = coordForSubnode(guiModel, endSubnodeId);

            if (polyline.meshNodeIndices.empty()) {
                int startIndex = -1;
                if (meshPointsOut->empty()) {
                    startIndex = appendBoundaryNode(startCoord, startSubnodeId, static_cast<int>(edgeIdx), 0.0);
                    firstBoundaryIndex = startIndex;
                } else {
                    startIndex = boundaryIndicesOut->back();
                }
                polyline.meshNodeIndices.push_back(startIndex);
            }

            const double segmentLength = (endCoord - startCoord).norm();
            const std::vector<SegmentReusePoint> reusePoints =
                collectExistingSubnodesOnSegment(guiModel, startSubnodeId, endSubnodeId, errorMessage, index);
            if (reusePoints.empty()) return false;
            std::vector<ProtectedBoundarySpan> protectedSpans;
            if (!collectProtectedBoundarySpans(guiModel, startSubnodeId, endSubnodeId,
                                               reusePoints, &protectedSpans, errorMessage, index)) return false;
            if (polyline.preserveSourceElement && reusePoints.size() > 2) {
                if (errorMessage != nullptr) {
                    *errorMessage = QStringLiteral("边界 %1–%2 被要求保持原分段，但其内部存在切分点 %3。请先同步细分原边界，再创建膜。")
                        .arg(startSubnodeId).arg(endSubnodeId).arg(reusePoints[1].subnodeId);
                }
                return false;
            }

            // Existing nodes are mandatory anchors, not replaceable sampling slots.
            // Fill the gaps between anchors without overwriting or skipping IDs.
            std::vector<SegmentReusePoint> segmentSamples;
            for (std::size_t anchor = 1; anchor < reusePoints.size(); ++anchor) {
                const auto& left = reusePoints[anchor - 1];
                const auto& right = reusePoints[anchor];
                const double midpoint = 0.5 * (left.t + right.t);
                const bool sharedEdge = std::any_of(protectedSpans.begin(), protectedSpans.end(),
                    [midpoint](const ProtectedBoundarySpan& span) {
                        return midpoint > span.first && midpoint < span.last;
                    });
                // Nearest piece count, not ceil: spacing is the loop's average segment length over the
                // division count, so ceil gave every segment slightly longer than average one extra
                // piece (division 1 → 2 on a few-percent-longer cable).
                const int divisions = (polyline.preserveSourceElement || sharedEdge) ? 1
                    : std::max(1, static_cast<int>(std::lround((right.t - left.t) * segmentLength / spacing)));
                for (int step = 1; step < divisions; ++step) {
                    const double t = left.t + (right.t - left.t) * static_cast<double>(step) / divisions;
                    segmentSamples.push_back({0, t});
                }
                segmentSamples.push_back(right);
            }

            std::sort(segmentSamples.begin(), segmentSamples.end(), [](const SegmentReusePoint& lhs,
                                                                       const SegmentReusePoint& rhs) {
                if (lhs.t != rhs.t) {
                    return lhs.t < rhs.t;
                }
                return lhs.subnodeId < rhs.subnodeId;
            });

            std::vector<SegmentReusePoint> orderedSamples;
            orderedSamples.reserve(segmentSamples.size());
            for (SegmentReusePoint sample : segmentSamples) {
                sample.t = std::clamp(sample.t, 0.0, 1.0);
                if (sample.t <= 1.0e-8) {
                    continue;
                }
                if (sample.t >= 1.0 - 1.0e-8 && sample.subnodeId <= 0) {
                    sample.subnodeId = endSubnodeId;
                }
                if (!orderedSamples.empty() && std::abs(orderedSamples.back().t - sample.t) <= 1.0e-8) {
                    if (sample.subnodeId > 0
                        && (orderedSamples.back().subnodeId <= 0
                            || sample.subnodeId == endSubnodeId)) {
                        orderedSamples.back().subnodeId = sample.subnodeId;
                    }
                    continue;
                }
                orderedSamples.push_back(sample);
            }

            for (const SegmentReusePoint& sample : orderedSamples) {
                const double t = sample.t;
                const bool lastStep = t >= 1.0 - 1.0e-8;
                const bool closesLoop =
                    edgeIdx + 1 == boundaryEdges.size()
                    && segIdx + 1 == edge.chainSubnodeIds.size() - 1
                    && endSubnodeId == firstBoundarySubnodeId
                    && firstBoundaryIndex >= 0;

                int meshNodeIndex = -1;
                if (lastStep && closesLoop) {
                    meshNodeIndex = firstBoundaryIndex;
                } else {
                    const int existingSubnodeId = sample.subnodeId > 0
                                                      ? sample.subnodeId
                                                      : (lastStep ? endSubnodeId : 0);
                    const Vector3 coord = existingSubnodeId > 0
                                              ? coordForSubnode(guiModel, existingSubnodeId)
                                              : (1.0 - t) * startCoord + t * endCoord;
                    meshNodeIndex = appendBoundaryNode(coord,
                                                       existingSubnodeId,
                                                       static_cast<int>(edgeIdx),
                                                       t);
                }

                if (polyline.meshNodeIndices.empty() || polyline.meshNodeIndices.back() != meshNodeIndex) {
                    polyline.meshNodeIndices.push_back(meshNodeIndex);
                }
            }
        }

        if (polyline.meshNodeIndices.size() < 2) {
            if (errorMessage != nullptr) {
                *errorMessage = QStringLiteral("Failed to generate a usable membrane boundary polyline.");
            }
            return false;
        }
        polylinesOut->push_back(std::move(polyline));
    }

    if (boundaryIndicesOut->size() < 3) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("The membrane boundary has too few points after subdivision.");
        }
        return false;
    }
    return true;
}

std::vector<Point2> buildInteriorSamples(const std::vector<Point2>& polygon,
                                         const MembranePatchOptions& options,
                                         double spacing) {
    std::vector<Point2> points;
    if (polygon.size() < 3 || spacing <= kEpsilon) {
        return points;
    }

    Point2 origin{};
    Point2 axisU{};
    Point2 axisV{};
    computePolygonPrincipalAxes(polygon, &origin, &axisU, &axisV);

    const int targetCount = estimateInteriorPointCount(polygon, polygon.size(), spacing);
    const double rowHeight = spacing * std::sqrt(3.0) * 0.5;
    const std::array<double, 2> angleOffsets = {
        0.0,
        std::numbers::pi / 6.0
    };
    const std::array<double, 3> phaseRatios = {
        0.0,
        1.0 / 3.0,
        2.0 / 3.0
    };

    double bestScore = std::numeric_limits<double>::max();
    std::vector<Point2> bestSamples;
    for (double angleOffset : angleOffsets) {
        const double cosValue = std::cos(angleOffset);
        const double sinValue = std::sin(angleOffset);
        const Point2 rotatedAxisU = normalizePoint2(
            addPoint2(scalePoint2(axisU, cosValue), scalePoint2(axisV, sinValue)),
            axisU);
        const Point2 rotatedAxisV = normalizePoint2(
            addPoint2(scalePoint2(axisV, cosValue), scalePoint2(axisU, -sinValue)),
            axisV);

        for (double phaseURatio : phaseRatios) {
            for (double phaseVRatio : phaseRatios) {
                std::vector<Point2> candidateSamples = generateHexLatticeInteriorSamples(
                    polygon,
                    origin,
                    rotatedAxisU,
                    rotatedAxisV,
                    spacing,
                    phaseURatio * spacing,
                    phaseVRatio * rowHeight);
                const double candidateScore =
                    scoreInteriorSampleSet(candidateSamples, polygon, spacing, targetCount);
                if (candidateScore + 1.0e-12 < bestScore) {
                    bestScore = candidateScore;
                    bestSamples = std::move(candidateSamples);
                }
            }
        }
    }

    Q_UNUSED(options);
    return bestSamples;
}

std::vector<std::array<int, 3>> triangulateByFan(const std::vector<MeshPoint2>& points,
                                                 const std::vector<int>& boundaryIndices) {
    std::vector<std::array<int, 3>> triangles;
    if (boundaryIndices.size() < 3) {
        return triangles;
    }

    std::vector<int> polygon = boundaryIndices;
    double signedArea = 0.0;
    for (std::size_t idx = 0; idx < polygon.size(); ++idx) {
        const Point2& a = points[static_cast<std::size_t>(polygon[idx])].uv;
        const Point2& b = points[static_cast<std::size_t>(polygon[(idx + 1) % polygon.size()])].uv;
        signedArea += a.x * b.y - b.x * a.y;
    }
    if (signedArea < 0.0) {
        std::reverse(polygon.begin(), polygon.end());
    }

    while (polygon.size() > 2) {
        bool earFound = false;
        for (std::size_t idx = 0; idx < polygon.size(); ++idx) {
            const int i0 = polygon[(idx + polygon.size() - 1) % polygon.size()];
            const int i1 = polygon[idx];
            const int i2 = polygon[(idx + 1) % polygon.size()];
            const Point2& a = points[static_cast<std::size_t>(i0)].uv;
            const Point2& b = points[static_cast<std::size_t>(i1)].uv;
            const Point2& c = points[static_cast<std::size_t>(i2)].uv;
            if (cross2(a, b, c) <= kEpsilon) {
                continue;
            }

            bool containsOther = false;
            for (int candidate : polygon) {
                if (candidate == i0 || candidate == i1 || candidate == i2) {
                    continue;
                }
                if (pointInTriangle2(points[static_cast<std::size_t>(candidate)].uv, a, b, c)) {
                    containsOther = true;
                    break;
                }
            }
            if (containsOther) {
                continue;
            }

            triangles.push_back({i0, i1, i2});
            polygon.erase(polygon.begin() + static_cast<std::ptrdiff_t>(idx));
            earFound = true;
            break;
        }

        if (!earFound) {
            break;
        }
    }
    return triangles;
}

void rebuildCoordsFromUv(const PlaneFrame& frame,
                         const std::vector<MeshPoint2>& meshPoints,
                         std::vector<Vector3>* coords) {
    if (coords == nullptr) {
        return;
    }
    coords->resize(meshPoints.size());
    for (std::size_t idx = 0; idx < meshPoints.size(); ++idx) {
        const MeshPoint2& meshPoint = meshPoints[idx];
        (*coords)[idx] = meshPoint.hasBoundaryCoord
                             ? meshPoint.boundaryCoord
                             : liftPointFromPlane(frame, meshPoint.uv, 0.0);
    }
}

bool buildBoundaryIndexMap(const std::vector<MeshPoint2>& originalBoundaryPoints,
                           const std::vector<MeshPoint2>& finalMeshPoints,
                           double spacing,
                           std::vector<int>* oldToNew,
                           QString* errorMessage) {
    if (oldToNew == nullptr) {
        return false;
    }

    oldToNew->assign(originalBoundaryPoints.size(), -1);
    const double tolerance2 = std::max(1.0e-12, spacing * spacing * 1.0e-8);
    const double tolerance3d = std::max(1.0e-9, spacing * 1.0e-4);

    for (std::size_t oldIndex = 0; oldIndex < originalBoundaryPoints.size(); ++oldIndex) {
        const MeshPoint2& source = originalBoundaryPoints[oldIndex];
        if (!source.boundary) {
            continue;
        }

        int bestIndex = -1;
        double bestDistance2 = std::numeric_limits<double>::max();
        for (int candidate = 0; candidate < static_cast<int>(finalMeshPoints.size()); ++candidate) {
            const MeshPoint2& target = finalMeshPoints[static_cast<std::size_t>(candidate)];
            if (!target.boundary) {
                continue;
            }
            if (source.sourceBoundarySubnodeId > 0
                && target.sourceBoundarySubnodeId > 0
                && source.sourceBoundarySubnodeId != target.sourceBoundarySubnodeId) {
                continue;
            }
            double distance2 = std::numeric_limits<double>::max();
            if (source.hasBoundaryCoord && target.hasBoundaryCoord) {
                const double distance3d = (target.boundaryCoord - source.boundaryCoord).norm();
                distance2 = distance3d * distance3d;
            } else {
                const double dx = target.uv.x - source.uv.x;
                const double dy = target.uv.y - source.uv.y;
                distance2 = dx * dx + dy * dy;
            }
            if (distance2 < bestDistance2) {
                bestDistance2 = distance2;
                bestIndex = candidate;
            }
        }
        const bool sourceHas3d = source.hasBoundaryCoord;
        const double maxDistance2 = sourceHas3d ? tolerance3d * tolerance3d : tolerance2;
        if (bestIndex < 0 || bestDistance2 > maxDistance2) {
            if (errorMessage != nullptr) {
                *errorMessage = QStringLiteral("Failed to remap the membrane boundary polyline after meshing.");
            }
            return false;
        }
        (*oldToNew)[oldIndex] = bestIndex;
    }

    return true;
}

BoundaryProjection closestBoundaryProjection(const Point2& point,
                                             const std::vector<MeshPoint2>& boundaryMeshPoints,
                                             const std::vector<int>& boundaryIndices) {
    BoundaryProjection best;
    if (boundaryIndices.size() < 2) {
        return best;
    }

    for (int order = 0; order < static_cast<int>(boundaryIndices.size()); ++order) {
        const int startIndex = boundaryIndices[static_cast<std::size_t>(order)];
        const int endIndex = boundaryIndices[static_cast<std::size_t>((order + 1) % boundaryIndices.size())];
        if (startIndex < 0 || endIndex < 0
            || startIndex >= static_cast<int>(boundaryMeshPoints.size())
            || endIndex >= static_cast<int>(boundaryMeshPoints.size())) {
            continue;
        }

        const Point2& start = boundaryMeshPoints[static_cast<std::size_t>(startIndex)].uv;
        const Point2& end = boundaryMeshPoints[static_cast<std::size_t>(endIndex)].uv;
        const double dx = end.x - start.x;
        const double dy = end.y - start.y;
        const double length2 = dx * dx + dy * dy;
        double t = 0.0;
        if (length2 > kEpsilon) {
            t = std::clamp(((point.x - start.x) * dx + (point.y - start.y) * dy) / length2, 0.0, 1.0);
        }
        const Point2 projected{start.x + t * dx, start.y + t * dy};
        const double distanceSquared = dist2(point, projected);
        if (distanceSquared < best.distance2) {
            best.segmentStartOrder = order;
            best.segmentEndOrder = (order + 1) % static_cast<int>(boundaryIndices.size());
            best.t = t;
            best.distance2 = distanceSquared;
        }
    }

    return best;
}

Vector3 boundaryCoordAtProjection(const BoundaryProjection& projection,
                                  const std::vector<MeshPoint2>& boundaryMeshPoints,
                                  const std::vector<int>& boundaryIndices,
                                  const PlaneFrame& frame,
                                  const Point2& fallbackUv) {
    if (projection.segmentStartOrder < 0 || projection.segmentEndOrder < 0
        || projection.segmentStartOrder >= static_cast<int>(boundaryIndices.size())
        || projection.segmentEndOrder >= static_cast<int>(boundaryIndices.size())) {
        return liftPointFromPlane(frame, fallbackUv, 0.0);
    }

    const int startIndex = boundaryIndices[static_cast<std::size_t>(projection.segmentStartOrder)];
    const int endIndex = boundaryIndices[static_cast<std::size_t>(projection.segmentEndOrder)];
    if (startIndex < 0 || endIndex < 0
        || startIndex >= static_cast<int>(boundaryMeshPoints.size())
        || endIndex >= static_cast<int>(boundaryMeshPoints.size())) {
        return liftPointFromPlane(frame, fallbackUv, 0.0);
    }

    const MeshPoint2& startPoint = boundaryMeshPoints[static_cast<std::size_t>(startIndex)];
    const MeshPoint2& endPoint = boundaryMeshPoints[static_cast<std::size_t>(endIndex)];
    const Vector3 startCoord =
        startPoint.hasBoundaryCoord ? startPoint.boundaryCoord : liftPointFromPlane(frame, startPoint.uv, 0.0);
    const Vector3 endCoord =
        endPoint.hasBoundaryCoord ? endPoint.boundaryCoord : liftPointFromPlane(frame, endPoint.uv, 0.0);
    return (1.0 - projection.t) * startCoord + projection.t * endCoord;
}

double boundarySegmentTAtProjection(const BoundaryProjection& projection,
                                    const std::vector<MeshPoint2>& boundaryMeshPoints,
                                    const std::vector<int>& boundaryIndices) {
    if (projection.segmentStartOrder < 0 || projection.segmentEndOrder < 0
        || projection.segmentStartOrder >= static_cast<int>(boundaryIndices.size())
        || projection.segmentEndOrder >= static_cast<int>(boundaryIndices.size())) {
        return 0.0;
    }

    const int startIndex = boundaryIndices[static_cast<std::size_t>(projection.segmentStartOrder)];
    const int endIndex = boundaryIndices[static_cast<std::size_t>(projection.segmentEndOrder)];
    if (startIndex < 0 || endIndex < 0
        || startIndex >= static_cast<int>(boundaryMeshPoints.size())
        || endIndex >= static_cast<int>(boundaryMeshPoints.size())) {
        return 0.0;
    }

    const MeshPoint2& startPoint = boundaryMeshPoints[static_cast<std::size_t>(startIndex)];
    const MeshPoint2& endPoint = boundaryMeshPoints[static_cast<std::size_t>(endIndex)];
    const double startT = startPoint.boundarySegmentT;
    const double endT = endPoint.boundarySegmentT;
    if (endT + kEpsilon < startT) {
        return projection.t >= 0.5 ? 1.0 : 0.0;
    }
    return std::clamp((1.0 - projection.t) * startT + projection.t * endT, 0.0, 1.0);
}

int sourceSubnodeAtProjectionEndpoint(const BoundaryProjection& projection,
                                      const Point2& point,
                                      const std::vector<MeshPoint2>& boundaryMeshPoints,
                                      const std::vector<int>& boundaryIndices,
                                      double spacing) {
    if (projection.segmentStartOrder < 0 || projection.segmentEndOrder < 0
        || projection.segmentStartOrder >= static_cast<int>(boundaryIndices.size())
        || projection.segmentEndOrder >= static_cast<int>(boundaryIndices.size())) {
        return 0;
    }

    const int startIndex = boundaryIndices[static_cast<std::size_t>(projection.segmentStartOrder)];
    const int endIndex = boundaryIndices[static_cast<std::size_t>(projection.segmentEndOrder)];
    if (startIndex < 0 || endIndex < 0
        || startIndex >= static_cast<int>(boundaryMeshPoints.size())
        || endIndex >= static_cast<int>(boundaryMeshPoints.size())) {
        return 0;
    }

    const double endpointTolerance2 = std::max(1.0e-16, spacing * spacing * 1.0e-10);
    const MeshPoint2& startPoint = boundaryMeshPoints[static_cast<std::size_t>(startIndex)];
    if (startPoint.sourceBoundarySubnodeId > 0 && dist2(point, startPoint.uv) <= endpointTolerance2) {
        return startPoint.sourceBoundarySubnodeId;
    }

    const MeshPoint2& endPoint = boundaryMeshPoints[static_cast<std::size_t>(endIndex)];
    if (endPoint.sourceBoundarySubnodeId > 0 && dist2(point, endPoint.uv) <= endpointTolerance2) {
        return endPoint.sourceBoundarySubnodeId;
    }

    return 0;
}

bool buildBoundaryLoopFromEdges(const std::vector<std::array<int, 2>>& boundaryEdges,
                                int vertexCount,
                                std::vector<int>* loopOut) {
    if (loopOut == nullptr) {
        return false;
    }
    loopOut->clear();
    if (boundaryEdges.empty() || vertexCount <= 0) {
        return false;
    }

    std::vector<std::vector<int>> adjacency(static_cast<std::size_t>(vertexCount));
    std::unordered_set<std::uint64_t> seenEdges;
    seenEdges.reserve(boundaryEdges.size() * 2);
    for (const std::array<int, 2>& edge : boundaryEdges) {
        const int a = edge[0];
        const int b = edge[1];
        if (a < 0 || b < 0 || a >= vertexCount || b >= vertexCount || a == b) {
            continue;
        }
        const std::uint64_t key = canonicalEdgeKey(a, b);
        if (!seenEdges.insert(key).second) {
            continue;
        }
        adjacency[static_cast<std::size_t>(a)].push_back(b);
        adjacency[static_cast<std::size_t>(b)].push_back(a);
    }

    int start = -1;
    for (int idx = 0; idx < vertexCount; ++idx) {
        if (!adjacency[static_cast<std::size_t>(idx)].empty()) {
            start = idx;
            break;
        }
    }
    if (start < 0) {
        return false;
    }

    int previous = -1;
    int current = start;
    for (int step = 0; step <= vertexCount + 1; ++step) {
        loopOut->push_back(current);
        const std::vector<int>& neighbors = adjacency[static_cast<std::size_t>(current)];
        if (neighbors.empty()) {
            return false;
        }

        int next = -1;
        if (previous < 0) {
            next = neighbors.front();
        } else {
            for (int neighbor : neighbors) {
                if (neighbor != previous) {
                    next = neighbor;
                    break;
                }
            }
        }

        if (next < 0) {
            return false;
        }
        if (next == start) {
            return loopOut->size() >= 3;
        }

        previous = current;
        current = next;
    }

    return false;
}

double polygonSignedAreaForLoop(const std::vector<int>& loop,
                                const std::vector<MeshPoint2>& meshPoints) {
    if (loop.size() < 3) {
        return 0.0;
    }

    double area = 0.0;
    for (std::size_t idx = 0; idx < loop.size(); ++idx) {
        const int aIndex = loop[idx];
        const int bIndex = loop[(idx + 1) % loop.size()];
        if (aIndex < 0 || bIndex < 0
            || aIndex >= static_cast<int>(meshPoints.size())
            || bIndex >= static_cast<int>(meshPoints.size())) {
            continue;
        }
        const Point2& a = meshPoints[static_cast<std::size_t>(aIndex)].uv;
        const Point2& b = meshPoints[static_cast<std::size_t>(bIndex)].uv;
        area += a.x * b.y - b.x * a.y;
    }
    return 0.5 * area;
}

bool appendBoundaryLoopPath(const std::vector<int>& boundaryLoop,
                            const std::unordered_map<int, int>& loopPositionByNode,
                            int startNode,
                            int endNode,
                            std::vector<int>* pathOut) {
    if (pathOut == nullptr || boundaryLoop.empty()) {
        return false;
    }

    const auto startIt = loopPositionByNode.find(startNode);
    const auto endIt = loopPositionByNode.find(endNode);
    if (startIt == loopPositionByNode.end() || endIt == loopPositionByNode.end()) {
        return false;
    }

    if (pathOut->empty() || pathOut->back() != startNode) {
        pathOut->push_back(startNode);
    }
    if (startNode == endNode) {
        return true;
    }

    const int count = static_cast<int>(boundaryLoop.size());
    const int startPos = startIt->second;
    const int endPos = endIt->second;
    const int forwardSteps = (endPos - startPos + count) % count;
    const int backwardSteps = (startPos - endPos + count) % count;
    const bool goForward = forwardSteps <= backwardSteps;
    const int stepCount = goForward ? forwardSteps : backwardSteps;
    const int direction = goForward ? 1 : -1;

    for (int step = 1; step <= stepCount; ++step) {
        const int pos = (startPos + direction * step + count) % count;
        const int node = boundaryLoop[static_cast<std::size_t>(pos)];
        if (pathOut->empty() || pathOut->back() != node) {
            pathOut->push_back(node);
        }
    }
    return true;
}

bool remapBoundaryPolylines(const std::vector<int>& oldToNew,
                            const std::vector<int>& finalBoundaryLoop,
                            const std::vector<MeshPoint2>& finalMeshPoints,
                            const std::vector<MembranePatchMesh::BoundaryPolyline>& originalPolylines,
                            std::vector<MembranePatchMesh::BoundaryPolyline>* remappedPolylines,
                            QString* errorMessage) {
    if (remappedPolylines == nullptr) {
        return false;
    }

    remappedPolylines->clear();
    remappedPolylines->reserve(originalPolylines.size());

    std::unordered_map<int, int> loopPositionByNode;
    loopPositionByNode.reserve(finalBoundaryLoop.size() * 2);
    for (int idx = 0; idx < static_cast<int>(finalBoundaryLoop.size()); ++idx) {
        loopPositionByNode[finalBoundaryLoop[static_cast<std::size_t>(idx)]] = idx;
    }

    for (const MembranePatchMesh::BoundaryPolyline& originalPolyline : originalPolylines) {
        MembranePatchMesh::BoundaryPolyline remapped = originalPolyline;
        remapped.meshNodeIndices.clear();
        remapped.meshNodeIndices.reserve(originalPolyline.meshNodeIndices.size() + 4);
        for (std::size_t idx = 0; idx < originalPolyline.meshNodeIndices.size(); ++idx) {
            const int oldIndex = originalPolyline.meshNodeIndices[idx];
            if (oldIndex < 0 || oldIndex >= static_cast<int>(oldToNew.size()) || oldToNew[static_cast<std::size_t>(oldIndex)] < 0) {
                if (errorMessage != nullptr) {
                    *errorMessage = QStringLiteral("Failed to rebuild the membrane boundary segmentation after meshing.");
                }
                return false;
            }
            const int newIndex = oldToNew[static_cast<std::size_t>(oldIndex)];
            if (idx == 0) {
                remapped.meshNodeIndices.push_back(newIndex);
                continue;
            }
            if (!appendBoundaryLoopPath(finalBoundaryLoop,
                                        loopPositionByNode,
                                        remapped.meshNodeIndices.back(),
                                        newIndex,
                                        &remapped.meshNodeIndices)) {
                if (errorMessage != nullptr) {
                    *errorMessage = QStringLiteral("Failed to insert generated membrane boundary nodes into a boundary segment.");
                }
                return false;
            }
        }
        remappedPolylines->push_back(std::move(remapped));
    }

    return true;
}

// 拒绝 gmsh 结果时把 mesher 的输入输出落盘，便于离线复现定位；
// 临时排障代码，问题定位后可移除。
void dumpRejectedGmshMesh(const MembraneMesherInput& input,
                          const MembraneMesherOutput& output,
                          const QString& reason) {
    QFile file(QDir::tempPath() + QStringLiteral("/cgcs_gmsh_membrane_reject.txt"));
    if (!file.open(QIODevice::WriteOnly | QIODevice::Text)) {
        return;
    }
    QTextStream stream(&file);
    stream.setRealNumberPrecision(17);
    stream << "reason," << reason << "\n";
    stream << "mesher," << output.mesherName << "\n";
    stream << "targetSpacing," << input.targetSpacing << "\n";
    stream << "boundary," << input.boundary.size() << "\n";
    for (const MembraneMesherPoint2& point : input.boundary) {
        stream << point.x << "," << point.y << "\n";
    }
    stream << "interiorHints," << input.interiorHints.size() << "\n";
    for (const MembraneMesherPoint2& point : input.interiorHints) {
        stream << point.x << "," << point.y << "\n";
    }
    stream << "vertices," << output.vertices.size() << "\n";
    const bool hasMask = output.boundaryVertexMask.size() == output.vertices.size();
    for (std::size_t idx = 0; idx < output.vertices.size(); ++idx) {
        stream << output.vertices[idx].x << "," << output.vertices[idx].y << ","
               << (hasMask && output.boundaryVertexMask[idx] ? 1 : 0) << "\n";
    }
    stream << "boundaryEdges," << output.boundaryEdges.size() << "\n";
    for (const std::array<int, 2>& edge : output.boundaryEdges) {
        stream << edge[0] << "," << edge[1] << "\n";
    }
    stream << "triangles," << output.triangles.size() << "\n";
    for (const std::array<int, 3>& triangle : output.triangles) {
        stream << triangle[0] << "," << triangle[1] << "," << triangle[2] << "\n";
    }
}

bool buildPolygonMeshWithGmsh(const GuiModel& guiModel,
                              const PlaneFrame& frame,
                              const std::vector<MeshPoint2>& boundaryMeshPoints,
                              const std::vector<Vector3>& boundaryCoords,
                              const std::vector<int>& boundaryIndices,
                              const std::vector<bool>& preservedBoundarySegments,
                              const std::vector<Point2>& boundaryPolygon,
                              const std::vector<Point2>& interiorSamples,
                              double spacing,
                              std::vector<MeshPoint2>* meshPointsOut,
                              std::vector<Vector3>* coordsOut,
                              std::vector<int>* boundaryIndicesOut,
                              std::vector<std::array<int, 3>>* trianglesOut,
                              std::vector<int>* boundaryIndexMapOut,
                              QString* errorMessage) {
    if (meshPointsOut == nullptr
        || coordsOut == nullptr
        || boundaryIndicesOut == nullptr
        || trianglesOut == nullptr
        || boundaryIndexMapOut == nullptr) {
        return false;
    }

    // 调用方把 meshPoints 同时作为 boundaryMeshPoints（输入）和 meshPointsOut
    // （输出）传入，下面清空并重填输出后引用参数就指向 gmsh 顶点了；边界采样
    // 匹配必须读这份进入函数时的副本。
    const std::vector<MeshPoint2> sourceBoundaryMeshPoints = boundaryMeshPoints;

    *meshPointsOut = boundaryMeshPoints;
    *coordsOut = boundaryCoords;
    *boundaryIndicesOut = boundaryIndices;
    trianglesOut->clear();
    boundaryIndexMapOut->assign(sourceBoundaryMeshPoints.size(), -1);

    bool gmshOutputRejected = false;
    QString mesherError;

    const std::unique_ptr<IMembraneMesher> mesher = createDefaultMembraneMesher();
    if (mesher != nullptr) {
        MembraneMesherInput input;
        input.targetSpacing = spacing;
        input.parametricSurfaceExpressions = {"u", "v", "0"};
        input.boundary.reserve(boundaryPolygon.size());
        for (const Point2& point : boundaryPolygon) {
            input.boundary.push_back(MembraneMesherPoint2{point.x, point.y});
        }
        input.interiorHints.reserve(interiorSamples.size());
        for (const Point2& point : interiorSamples) {
            input.interiorHints.push_back(MembraneMesherPoint2{point.x, point.y});
        }

        MembraneMesherOutput output;
        if (mesher->build(input, &output, &mesherError)) {
            const bool hasBoundaryVertexMask = output.boundaryVertexMask.size() == output.vertices.size();
            meshPointsOut->clear();
            coordsOut->clear();
            meshPointsOut->reserve(output.vertices.size());
            coordsOut->reserve(output.vertices.size());

            for (std::size_t idx = 0; idx < output.vertices.size(); ++idx) {
                const MembraneMesherPoint2& vertex = output.vertices[idx];
                MeshPoint2 meshPoint;
                meshPoint.uv = Point2{vertex.x, vertex.y};
                meshPoint.boundary = false;
                meshPoint.sourceBoundarySubnodeId = 0;
                meshPoint.boundarySegmentOrder = -1;
                meshPoint.boundarySegmentT = 0.0;
                meshPoint.boundaryCoord = Vector3::Zero();
                meshPoint.hasBoundaryCoord = false;
                meshPointsOut->push_back(meshPoint);
                coordsOut->push_back(liftPointFromPlane(frame, meshPoint.uv, 0.0));
            }

            std::vector<bool> candidateClaimed(output.vertices.size(), false);
            const bool hasExplicitBoundaryMap = !output.boundaryPointVertexIndices.empty();
            if (hasExplicitBoundaryMap && output.boundaryPointVertexIndices.size() != boundaryIndices.size()) {
                gmshOutputRejected = true;
                mesherError = QStringLiteral("Mesh generator returned an incomplete boundary point mapping.");
            }
            if (hasBoundaryVertexMask) {
                const int boundaryCandidateCount = static_cast<int>(std::count(output.boundaryVertexMask.begin(),
                                                                               output.boundaryVertexMask.end(),
                                                                               true));
                if (boundaryCandidateCount < static_cast<int>(boundaryIndices.size())) {
                    gmshOutputRejected = true;
                    mesherError = QStringLiteral("Gmsh mesh rejected: %1 boundary vertex candidates for %2 boundary samples.")
                                      .arg(boundaryCandidateCount)
                                      .arg(boundaryIndices.size());
                }
            }
            for (int boundaryOrder = 0; boundaryOrder < static_cast<int>(boundaryIndices.size()); ++boundaryOrder) {
                if (gmshOutputRejected) {
                    break;
                }
                const int sourceIndex = boundaryIndices[static_cast<std::size_t>(boundaryOrder)];
                const MeshPoint2& sourcePoint = sourceBoundaryMeshPoints[static_cast<std::size_t>(sourceIndex)];
                int bestIndex = -1;
                double bestDistance2 = std::numeric_limits<double>::max();
                if (hasExplicitBoundaryMap) {
                    const int mapped = output.boundaryPointVertexIndices[static_cast<std::size_t>(boundaryOrder)];
                    if (mapped < 0 || mapped >= static_cast<int>(meshPointsOut->size())
                        || candidateClaimed[static_cast<std::size_t>(mapped)]
                        || (hasBoundaryVertexMask && !output.boundaryVertexMask[static_cast<std::size_t>(mapped)])) {
                        gmshOutputRejected = true;
                        mesherError = QStringLiteral("Mesh generator returned an invalid or duplicate boundary point mapping.");
                        break;
                    }
                    bestIndex = mapped;
                    bestDistance2 = dist2((*meshPointsOut)[static_cast<std::size_t>(mapped)].uv, sourcePoint.uv);
                }
                for (int candidate = 0; !hasExplicitBoundaryMap && candidate < static_cast<int>(meshPointsOut->size()); ++candidate) {
                    if (hasBoundaryVertexMask && !output.boundaryVertexMask[static_cast<std::size_t>(candidate)]) {
                        continue;
                    }
                    if (candidateClaimed[static_cast<std::size_t>(candidate)]) {
                        continue;
                    }
                    const double dx = (*meshPointsOut)[static_cast<std::size_t>(candidate)].uv.x - sourcePoint.uv.x;
                    const double dy = (*meshPointsOut)[static_cast<std::size_t>(candidate)].uv.y - sourcePoint.uv.y;
                    const double candidateDistance2 = dx * dx + dy * dy;
                    if (candidateDistance2 < bestDistance2) {
                        bestDistance2 = candidateDistance2;
                        bestIndex = candidate;
                    }
                }
                if (bestIndex < 0 || bestDistance2 > std::max(1.0e-12, spacing * spacing * 1.0e-8)) {
                    gmshOutputRejected = true;
                    mesherError = QStringLiteral("Gmsh mesh rejected: boundary sample %1 of %2 at uv=(%3, %4) has no matching mesh vertex (nearest distance %5, tolerance %6).")
                                      .arg(boundaryOrder)
                                      .arg(boundaryIndices.size())
                                      .arg(sourcePoint.uv.x)
                                      .arg(sourcePoint.uv.y)
                                      .arg(bestIndex >= 0 ? std::sqrt(bestDistance2) : -1.0)
                                      .arg(std::sqrt(std::max(1.0e-12, spacing * spacing * 1.0e-8)));
                    break;
                }

                candidateClaimed[static_cast<std::size_t>(bestIndex)] = true;
                (*boundaryIndexMapOut)[static_cast<std::size_t>(sourceIndex)] = bestIndex;
                (*meshPointsOut)[static_cast<std::size_t>(bestIndex)].boundary = true;
                (*meshPointsOut)[static_cast<std::size_t>(bestIndex)].sourceBoundarySubnodeId =
                    sourcePoint.sourceBoundarySubnodeId;
                (*meshPointsOut)[static_cast<std::size_t>(bestIndex)].boundarySegmentOrder =
                    sourcePoint.boundarySegmentOrder;
                (*meshPointsOut)[static_cast<std::size_t>(bestIndex)].boundarySegmentT =
                    sourcePoint.boundarySegmentT;
                (*meshPointsOut)[static_cast<std::size_t>(bestIndex)].boundaryCoord =
                    sourcePoint.hasBoundaryCoord
                        ? sourcePoint.boundaryCoord
                        : (sourcePoint.sourceBoundarySubnodeId > 0
                               ? coordForSubnode(guiModel, sourcePoint.sourceBoundarySubnodeId)
                               : liftPointFromPlane(frame, sourcePoint.uv, 0.0));
                (*meshPointsOut)[static_cast<std::size_t>(bestIndex)].hasBoundaryCoord = true;
                (*coordsOut)[static_cast<std::size_t>(bestIndex)] =
                    (*meshPointsOut)[static_cast<std::size_t>(bestIndex)].boundaryCoord;
            }

            if (!gmshOutputRejected) {
                if (hasBoundaryVertexMask) {
                    const double boundaryTolerance2 = std::max(1.0e-12, spacing * spacing * 1.0e-4);
                    for (int candidate = 0; candidate < static_cast<int>(meshPointsOut->size()); ++candidate) {
                        if (!output.boundaryVertexMask[static_cast<std::size_t>(candidate)]) {
                            continue;
                        }
                        MeshPoint2& meshPoint = (*meshPointsOut)[static_cast<std::size_t>(candidate)];
                        const BoundaryProjection projection =
                            closestBoundaryProjection(meshPoint.uv, sourceBoundaryMeshPoints, boundaryIndices);
                        if (projection.segmentStartOrder < 0 || projection.distance2 > boundaryTolerance2) {
                            gmshOutputRejected = true;
                            mesherError = QStringLiteral("Gmsh mesh rejected: boundary-flagged vertex at uv=(%1, %2) is %3 from the boundary (tolerance %4).")
                                              .arg(meshPoint.uv.x)
                                              .arg(meshPoint.uv.y)
                                              .arg(std::sqrt(std::max(0.0, projection.distance2)))
                                              .arg(std::sqrt(boundaryTolerance2));
                            break;
                        }
                        if (!candidateClaimed[static_cast<std::size_t>(candidate)]
                            && projection.segmentStartOrder
                                   < static_cast<int>(preservedBoundarySegments.size())
                            && preservedBoundarySegments[static_cast<std::size_t>(projection.segmentStartOrder)]) {
                            gmshOutputRejected = true;
                            mesherError = QStringLiteral("Gmsh mesh rejected: extra vertex at uv=(%1, %2) was inserted on preserved boundary segment %3.")
                                              .arg(meshPoint.uv.x)
                                              .arg(meshPoint.uv.y)
                                              .arg(projection.segmentStartOrder);
                            break;
                        }

                        meshPoint.boundary = true;
                        meshPoint.boundarySegmentOrder = projection.segmentStartOrder;
                        meshPoint.boundarySegmentT =
                            boundarySegmentTAtProjection(projection, sourceBoundaryMeshPoints, boundaryIndices);
                        meshPoint.boundaryCoord =
                            boundaryCoordAtProjection(projection,
                                                      sourceBoundaryMeshPoints,
                                                      boundaryIndices,
                                                      frame,
                                                      meshPoint.uv);
                        meshPoint.hasBoundaryCoord = true;
                        if (meshPoint.sourceBoundarySubnodeId <= 0) {
                            meshPoint.sourceBoundarySubnodeId =
                                sourceSubnodeAtProjectionEndpoint(projection,
                                                                  meshPoint.uv,
                                                                  sourceBoundaryMeshPoints,
                                                                  boundaryIndices,
                                                                  spacing);
                        }
                        (*coordsOut)[static_cast<std::size_t>(candidate)] = meshPoint.boundaryCoord;
                    }
                }

                std::vector<int> boundaryLoop;
                if (!gmshOutputRejected) {
                    if (!buildBoundaryLoopFromEdges(output.boundaryEdges,
                                                    static_cast<int>(output.vertices.size()),
                                                    &boundaryLoop)) {
                        gmshOutputRejected = true;
                        mesherError = QStringLiteral("Gmsh mesh rejected: %1 boundary edges do not form a single closed loop.")
                                          .arg(output.boundaryEdges.size());
                    } else if (polygonSignedAreaForLoop(boundaryLoop, *meshPointsOut) < 0.0) {
                        std::reverse(boundaryLoop.begin(), boundaryLoop.end());
                    }
                }

                if (!gmshOutputRejected) {
                    boundaryIndicesOut->clear();
                    boundaryIndicesOut->reserve(boundaryLoop.size());
                    for (int boundaryNode : boundaryLoop) {
                        if (boundaryNode < 0
                            || boundaryNode >= static_cast<int>(meshPointsOut->size())
                            || !(*meshPointsOut)[static_cast<std::size_t>(boundaryNode)].boundary) {
                            gmshOutputRejected = true;
                            mesherError = QStringLiteral("Gmsh mesh rejected: boundary loop vertex %1 is not flagged as a boundary node.")
                                              .arg(boundaryNode);
                            break;
                        }
                        boundaryIndicesOut->push_back(boundaryNode);
                    }
                }
            }

            if (!gmshOutputRejected) {
                *trianglesOut = output.triangles;
                for (std::array<int, 3>& tri : *trianglesOut) {
                    makeTriangleCCW(&tri, *meshPointsOut);
                }
                refineInteriorSamples(meshPointsOut, trianglesOut, boundaryPolygon, *boundaryIndicesOut, spacing);
                smoothInteriorSamples(meshPointsOut, *trianglesOut, boundaryPolygon, spacing);
                optimizeTriangulationByEdgeFlips(trianglesOut, *meshPointsOut, *boundaryIndicesOut);
                refineInteriorSamples(meshPointsOut, trianglesOut, boundaryPolygon, *boundaryIndicesOut, spacing);
                smoothInteriorSamples(meshPointsOut, *trianglesOut, boundaryPolygon, spacing);
                optimizeTriangulationByEdgeFlips(trianglesOut, *meshPointsOut, *boundaryIndicesOut);
                smoothInteriorSamples(meshPointsOut, *trianglesOut, boundaryPolygon, spacing);
                optimizeTriangulationByEdgeFlips(trianglesOut, *meshPointsOut, *boundaryIndicesOut);
                rebuildCoordsFromUv(frame, *meshPointsOut, coordsOut);
                return !trianglesOut->empty();
            }
            dumpRejectedGmshMesh(input, output, mesherError);
        } else {
            gmshOutputRejected = true;
        }
    } else {
        gmshOutputRejected = true;
        mesherError = QStringLiteral("Gmsh membrane mesher is not available.");
    }

    if (errorMessage != nullptr) {
        *errorMessage = mesherError.isEmpty()
                            ? QStringLiteral("Gmsh membrane meshing did not produce a usable boundary-preserving mesh.")
                            : mesherError;
    }
    return false;
}

bool pointInTriangleStrict2(const Point2& p, const Point2& a, const Point2& b, const Point2& c) {
    const double c1 = cross2(a, b, p);
    const double c2 = cross2(b, c, p);
    const double c3 = cross2(c, a, p);
    return c1 > 1.0e-10 && c2 > 1.0e-10 && c3 > 1.0e-10;
}

bool insertPointIntoTriangulation(std::vector<std::array<int, 3>>* triangles,
                                  const std::vector<MeshPoint2>& points,
                                  int pointIndex) {
    if (triangles == nullptr || pointIndex < 0 || pointIndex >= static_cast<int>(points.size())) {
        return false;
    }

    const Point2 sample = points[static_cast<std::size_t>(pointIndex)].uv;
    int containerIndex = -1;
    for (int triIdx = 0; triIdx < static_cast<int>(triangles->size()); ++triIdx) {
        const std::array<int, 3>& tri = (*triangles)[static_cast<std::size_t>(triIdx)];
        const Point2& a = points[static_cast<std::size_t>(tri[0])].uv;
        const Point2& b = points[static_cast<std::size_t>(tri[1])].uv;
        const Point2& c = points[static_cast<std::size_t>(tri[2])].uv;
        if (pointInTriangleStrict2(sample, a, b, c)) {
            containerIndex = triIdx;
            break;
        }
    }

    if (containerIndex < 0) {
        return false;
    }

    const std::array<int, 3> tri = (*triangles)[static_cast<std::size_t>(containerIndex)];
    (*triangles)[static_cast<std::size_t>(containerIndex)] = {tri[0], tri[1], pointIndex};
    triangles->push_back({tri[1], tri[2], pointIndex});
    triangles->push_back({tri[2], tri[0], pointIndex});
    return true;
}

double triangleQuality2(const Point2& a, const Point2& b, const Point2& c) {
    const double area2 = std::abs(cross2(a, b, c));
    const double edgeNorm =
        dist2(a, b) + dist2(b, c) + dist2(c, a);
    if (edgeNorm <= kEpsilon) {
        return 0.0;
    }
    return 2.0 * std::sqrt(3.0) * area2 / edgeNorm;
}

double triangleArea2(const Point2& a, const Point2& b, const Point2& c) {
    return std::abs(cross2(a, b, c));
}

double triangleMaxEdge2(const Point2& a, const Point2& b, const Point2& c) {
    return std::max({dist2(a, b), dist2(b, c), dist2(c, a)});
}

Point2 triangleCentroid2(const Point2& a, const Point2& b, const Point2& c) {
    return Point2{
        (a.x + b.x + c.x) / 3.0,
        (a.y + b.y + c.y) / 3.0
    };
}

bool triangleCircumcenter2(const Point2& a,
                           const Point2& b,
                           const Point2& c,
                           Point2* centerOut) {
    if (centerOut == nullptr) {
        return false;
    }
    const double determinant =
        2.0 * (a.x * (b.y - c.y) + b.x * (c.y - a.y) + c.x * (a.y - b.y));
    if (std::abs(determinant) <= kEpsilon) {
        return false;
    }

    const double a2 = a.x * a.x + a.y * a.y;
    const double b2 = b.x * b.x + b.y * b.y;
    const double c2 = c.x * c.x + c.y * c.y;
    centerOut->x =
        (a2 * (b.y - c.y) + b2 * (c.y - a.y) + c2 * (a.y - b.y)) / determinant;
    centerOut->y =
        (a2 * (c.x - b.x) + b2 * (a.x - c.x) + c2 * (b.x - a.x)) / determinant;
    return true;
}

void makeTriangleCCW(std::array<int, 3>* tri,
                     const std::vector<MeshPoint2>& points) {
    if (tri == nullptr) {
        return;
    }
    const Point2& a = points[static_cast<std::size_t>((*tri)[0])].uv;
    const Point2& b = points[static_cast<std::size_t>((*tri)[1])].uv;
    const Point2& c = points[static_cast<std::size_t>((*tri)[2])].uv;
    if (cross2(a, b, c) < 0.0) {
        std::swap((*tri)[1], (*tri)[2]);
    }
}

bool isPointWellInsidePolygon(const Point2& point,
                              const std::vector<Point2>& boundaryPolygon,
                              double clearance2) {
    if (!pointInPolygon2(point, boundaryPolygon)) {
        return false;
    }
    for (std::size_t edgeIdx = 0; edgeIdx < boundaryPolygon.size(); ++edgeIdx) {
        const Point2& a = boundaryPolygon[edgeIdx];
        const Point2& b = boundaryPolygon[(edgeIdx + 1) % boundaryPolygon.size()];
        if (pointSegmentDistance2(point, a, b) <= clearance2) {
            return false;
        }
    }
    return true;
}

std::uint64_t canonicalEdgeKey(int a, int b) {
    const std::uint32_t v0 = static_cast<std::uint32_t>(std::min(a, b));
    const std::uint32_t v1 = static_cast<std::uint32_t>(std::max(a, b));
    return (static_cast<std::uint64_t>(v0) << 32) | static_cast<std::uint64_t>(v1);
}

std::unordered_set<std::uint64_t> buildFrozenBoundaryEdges(const std::vector<int>& boundaryIndices) {
    std::unordered_set<std::uint64_t> frozenEdges;
    if (boundaryIndices.size() < 2) {
        return frozenEdges;
    }
    frozenEdges.reserve(boundaryIndices.size() * 2);
    for (std::size_t idx = 0; idx < boundaryIndices.size(); ++idx) {
        const int a = boundaryIndices[idx];
        const int b = boundaryIndices[(idx + 1) % boundaryIndices.size()];
        frozenEdges.insert(canonicalEdgeKey(a, b));
    }
    return frozenEdges;
}

double inCircleDeterminant(const Point2& a,
                           const Point2& b,
                           const Point2& c,
                           const Point2& d) {
    const double ax = a.x - d.x;
    const double ay = a.y - d.y;
    const double bx = b.x - d.x;
    const double by = b.y - d.y;
    const double cx = c.x - d.x;
    const double cy = c.y - d.y;

    const double a2 = ax * ax + ay * ay;
    const double b2 = bx * bx + by * by;
    const double c2 = cx * cx + cy * cy;

    return a2 * (bx * cy - by * cx)
           - b2 * (ax * cy - ay * cx)
           + c2 * (ax * by - ay * bx);
}

bool shouldFlipEdge(const std::vector<MeshPoint2>& points,
                    int edgeNode0,
                    int edgeNode1,
                    int opposite0,
                    int opposite1) {
    if (edgeNode0 == edgeNode1 || opposite0 == opposite1
        || edgeNode0 == opposite0 || edgeNode0 == opposite1
        || edgeNode1 == opposite0 || edgeNode1 == opposite1) {
        return false;
    }

    Point2 a = points[static_cast<std::size_t>(edgeNode0)].uv;
    Point2 b = points[static_cast<std::size_t>(edgeNode1)].uv;
    Point2 c = points[static_cast<std::size_t>(opposite0)].uv;
    Point2 d = points[static_cast<std::size_t>(opposite1)].uv;

    if (cross2(a, b, c) < 0.0) {
        std::swap(a, b);
    }

    if (!(cross2(a, b, c) > 1.0e-10) || !(cross2(a, b, d) < -1.0e-10)) {
        return false;
    }

    const double beforeQuality =
        std::min(triangleQuality2(a, b, c), triangleQuality2(a, d, b));
    const double afterQuality =
        std::min(triangleQuality2(c, d, b), triangleQuality2(d, c, a));
    if (!(afterQuality > beforeQuality + 1.0e-8)) {
        return false;
    }

    return inCircleDeterminant(a, b, c, d) > 1.0e-10;
}

void optimizeTriangulationByEdgeFlips(std::vector<std::array<int, 3>>* triangles,
                                      const std::vector<MeshPoint2>& points,
                                      const std::vector<int>& boundaryIndices) {
    if (triangles == nullptr || triangles->empty()) {
        return;
    }

    struct EdgeAdjacency {
        int tri0 = -1;
        int tri1 = -1;
        int opposite0 = -1;
        int opposite1 = -1;
        int node0 = -1;
        int node1 = -1;
    };

    const std::unordered_set<std::uint64_t> frozenEdges = buildFrozenBoundaryEdges(boundaryIndices);
    for (std::array<int, 3>& tri : *triangles) {
        makeTriangleCCW(&tri, points);
    }

    const int maxPasses = std::max(32, static_cast<int>(triangles->size()) * 12);
    for (int pass = 0; pass < maxPasses; ++pass) {
        std::unordered_map<std::uint64_t, EdgeAdjacency> adjacency;
        adjacency.reserve(triangles->size() * 3);
        for (int triIdx = 0; triIdx < static_cast<int>(triangles->size()); ++triIdx) {
            const std::array<int, 3>& tri = (*triangles)[static_cast<std::size_t>(triIdx)];
            for (int edgeIdx = 0; edgeIdx < 3; ++edgeIdx) {
                const int a = tri[edgeIdx];
                const int b = tri[(edgeIdx + 1) % 3];
                const int opposite = tri[(edgeIdx + 2) % 3];
                const std::uint64_t key = canonicalEdgeKey(a, b);
                EdgeAdjacency& edge = adjacency[key];
                edge.node0 = std::min(a, b);
                edge.node1 = std::max(a, b);
                if (edge.tri0 < 0) {
                    edge.tri0 = triIdx;
                    edge.opposite0 = opposite;
                } else if (edge.tri1 < 0) {
                    edge.tri1 = triIdx;
                    edge.opposite1 = opposite;
                }
            }
        }

        bool flipped = false;
        for (const auto& entry : adjacency) {
            const std::uint64_t key = entry.first;
            const EdgeAdjacency& edge = entry.second;
            if (edge.tri0 < 0 || edge.tri1 < 0 || frozenEdges.find(key) != frozenEdges.end()) {
                continue;
            }
            if (!shouldFlipEdge(points, edge.node0, edge.node1, edge.opposite0, edge.opposite1)) {
                continue;
            }

            std::array<int, 3> triA = {edge.opposite0, edge.opposite1, edge.node1};
            std::array<int, 3> triB = {edge.opposite1, edge.opposite0, edge.node0};
            makeTriangleCCW(&triA, points);
            makeTriangleCCW(&triB, points);
            (*triangles)[static_cast<std::size_t>(edge.tri0)] = triA;
            (*triangles)[static_cast<std::size_t>(edge.tri1)] = triB;
            flipped = true;
            break;
        }

        if (!flipped) {
            break;
        }
    }
}

void appendUniqueInt(std::vector<int>* values, int value) {
    if (values == nullptr) {
        return;
    }
    if (std::find(values->begin(), values->end(), value) == values->end()) {
        values->push_back(value);
    }
}

void buildPointConnectivity(const std::vector<std::array<int, 3>>& triangles,
                            int pointCount,
                            std::vector<std::vector<int>>* neighborsOut,
                            std::vector<std::vector<int>>* incidentTrianglesOut) {
    if (neighborsOut != nullptr) {
        neighborsOut->assign(static_cast<std::size_t>(pointCount), {});
    }
    if (incidentTrianglesOut != nullptr) {
        incidentTrianglesOut->assign(static_cast<std::size_t>(pointCount), {});
    }

    for (int triIdx = 0; triIdx < static_cast<int>(triangles.size()); ++triIdx) {
        const std::array<int, 3>& tri = triangles[static_cast<std::size_t>(triIdx)];
        for (int localIdx = 0; localIdx < 3; ++localIdx) {
            const int node = tri[localIdx];
            if (node < 0 || node >= pointCount) {
                continue;
            }
            if (incidentTrianglesOut != nullptr) {
                (*incidentTrianglesOut)[static_cast<std::size_t>(node)].push_back(triIdx);
            }
            if (neighborsOut != nullptr) {
                appendUniqueInt(&(*neighborsOut)[static_cast<std::size_t>(node)], tri[(localIdx + 1) % 3]);
                appendUniqueInt(&(*neighborsOut)[static_cast<std::size_t>(node)], tri[(localIdx + 2) % 3]);
            }
        }
    }
}

bool tryInsertInteriorPoint(std::vector<MeshPoint2>* points,
                            std::vector<std::array<int, 3>>* triangles,
                            const Point2& candidate,
                            const std::vector<Point2>& boundaryPolygon,
                            double spacing) {
    if (points == nullptr || triangles == nullptr) {
        return false;
    }

    const double boundaryClearance2 = 0.04 * spacing * spacing;
    if (!isPointWellInsidePolygon(candidate, boundaryPolygon, boundaryClearance2)) {
        return false;
    }

    const double minimumPointDistance2 = 0.34 * spacing * spacing;
    for (const MeshPoint2& existing : *points) {
        if (dist2(existing.uv, candidate) <= minimumPointDistance2) {
            return false;
        }
    }

    const int pointIndex = static_cast<int>(points->size());
    MeshPoint2 meshPoint;
    meshPoint.uv = candidate;
    meshPoint.boundary = false;
    meshPoint.sourceBoundarySubnodeId = 0;
    points->push_back(meshPoint);
    if (!insertPointIntoTriangulation(triangles, *points, pointIndex)) {
        points->pop_back();
        return false;
    }
    return true;
}

void refineInteriorSamples(std::vector<MeshPoint2>* points,
                           std::vector<std::array<int, 3>>* triangles,
                           const std::vector<Point2>& boundaryPolygon,
                           const std::vector<int>& boundaryIndices,
                           double spacing) {
    if (points == nullptr || triangles == nullptr || triangles->empty()) {
        return;
    }

    const double targetArea2 = 0.5 * std::sqrt(3.0) * spacing * spacing;
    const double maximumArea2 = 1.25 * targetArea2;
    const double maximumEdge2 = 1.45 * spacing * spacing;
    const double minimumQuality = 0.62;
    const int maxPasses = 8;
    const int maxInsertionsPerPass = 320;

    for (int pass = 0; pass < maxPasses; ++pass) {
        std::vector<int> triangleOrder(triangles->size());
        for (int idx = 0; idx < static_cast<int>(triangleOrder.size()); ++idx) {
            triangleOrder[static_cast<std::size_t>(idx)] = idx;
        }
        std::sort(triangleOrder.begin(), triangleOrder.end(), [&](int lhs, int rhs) {
            const std::array<int, 3>& triL = (*triangles)[static_cast<std::size_t>(lhs)];
            const std::array<int, 3>& triR = (*triangles)[static_cast<std::size_t>(rhs)];
            const Point2& aL = (*points)[static_cast<std::size_t>(triL[0])].uv;
            const Point2& bL = (*points)[static_cast<std::size_t>(triL[1])].uv;
            const Point2& cL = (*points)[static_cast<std::size_t>(triL[2])].uv;
            const Point2& aR = (*points)[static_cast<std::size_t>(triR[0])].uv;
            const Point2& bR = (*points)[static_cast<std::size_t>(triR[1])].uv;
            const Point2& cR = (*points)[static_cast<std::size_t>(triR[2])].uv;
            const double scoreL =
                triangleArea2(aL, bL, cL) / std::max(targetArea2, kEpsilon)
                + triangleMaxEdge2(aL, bL, cL) / std::max(spacing * spacing, kEpsilon)
                + 2.0 * (1.0 - triangleQuality2(aL, bL, cL));
            const double scoreR =
                triangleArea2(aR, bR, cR) / std::max(targetArea2, kEpsilon)
                + triangleMaxEdge2(aR, bR, cR) / std::max(spacing * spacing, kEpsilon)
                + 2.0 * (1.0 - triangleQuality2(aR, bR, cR));
            return scoreL > scoreR;
        });

        bool inserted = false;
        int insertedCount = 0;
        for (int triIndex : triangleOrder) {
            if (triIndex < 0 || triIndex >= static_cast<int>(triangles->size())) {
                continue;
            }
            const std::array<int, 3> tri = (*triangles)[static_cast<std::size_t>(triIndex)];
            const Point2& a = (*points)[static_cast<std::size_t>(tri[0])].uv;
            const Point2& b = (*points)[static_cast<std::size_t>(tri[1])].uv;
            const Point2& c = (*points)[static_cast<std::size_t>(tri[2])].uv;

            const double area2 = triangleArea2(a, b, c);
            const double maxEdgeSq = triangleMaxEdge2(a, b, c);
            const double quality = triangleQuality2(a, b, c);
            if (!(area2 > maximumArea2 || maxEdgeSq > maximumEdge2 || quality < minimumQuality)) {
                continue;
            }

            bool insertedThisTriangle = false;

            Point2 circumcenter{};
            if (triangleCircumcenter2(a, b, c, &circumcenter)
                && isPointWellInsidePolygon(circumcenter, boundaryPolygon, 0.03 * spacing * spacing)) {
                insertedThisTriangle =
                    tryInsertInteriorPoint(points, triangles, circumcenter, boundaryPolygon, spacing);
            }

            if (!insertedThisTriangle) {
                Point2 edgeMidpoint{};
                Point2 opposite{};
                const double edge01 = dist2(a, b);
                const double edge12 = dist2(b, c);
                const double edge20 = dist2(c, a);
                if (edge01 >= edge12 && edge01 >= edge20) {
                    edgeMidpoint = Point2{0.5 * (a.x + b.x), 0.5 * (a.y + b.y)};
                    opposite = c;
                } else if (edge12 >= edge01 && edge12 >= edge20) {
                    edgeMidpoint = Point2{0.5 * (b.x + c.x), 0.5 * (b.y + c.y)};
                    opposite = a;
                } else {
                    edgeMidpoint = Point2{0.5 * (c.x + a.x), 0.5 * (c.y + a.y)};
                    opposite = b;
                }
                const Point2 offCenter{
                    0.72 * edgeMidpoint.x + 0.28 * opposite.x,
                    0.72 * edgeMidpoint.y + 0.28 * opposite.y
                };
                insertedThisTriangle =
                    tryInsertInteriorPoint(points, triangles, offCenter, boundaryPolygon, spacing);
            }

            if (!insertedThisTriangle) {
                insertedThisTriangle =
                    tryInsertInteriorPoint(points,
                                           triangles,
                                           triangleCentroid2(a, b, c),
                                           boundaryPolygon,
                                           spacing);
            }

            if (insertedThisTriangle) {
                inserted = true;
                ++insertedCount;
            }
            if (insertedCount >= maxInsertionsPerPass) {
                break;
            }
        }

        if (!inserted) {
            break;
        }
        optimizeTriangulationByEdgeFlips(triangles, *points, boundaryIndices);
    }
}

void smoothInteriorSamples(std::vector<MeshPoint2>* points,
                           const std::vector<std::array<int, 3>>& triangles,
                           const std::vector<Point2>& boundaryPolygon,
                           double spacing) {
    if (points == nullptr || points->empty() || triangles.empty() || boundaryPolygon.size() < 3) {
        return;
    }

    const double boundaryClearance2 = 0.05 * spacing * spacing;
    const double minimumArea2 = 0.02 * spacing * spacing;
    const double minimumNeighborDistance2 = 0.28 * spacing * spacing;
    const double targetArea2 = 0.5 * std::sqrt(3.0) * spacing * spacing;
    const double repulsionRange = 0.92 * spacing;

    for (int iter = 0; iter < 24; ++iter) {
        std::vector<std::vector<int>> neighbors;
        std::vector<std::vector<int>> incidentTriangles;
        buildPointConnectivity(triangles,
                               static_cast<int>(points->size()),
                               &neighbors,
                               &incidentTriangles);

        std::vector<Point2> updated(points->size());
        bool anyUpdate = false;
        for (std::size_t idx = 0; idx < points->size(); ++idx) {
            updated[idx] = (*points)[idx].uv;
        }

        for (int pointIdx = 0; pointIdx < static_cast<int>(points->size()); ++pointIdx) {
            const MeshPoint2& point = (*points)[static_cast<std::size_t>(pointIdx)];
            if (point.boundary || neighbors[static_cast<std::size_t>(pointIdx)].size() < 3) {
                continue;
            }

            Point2 centroid{};
            Point2 springForce{};
            Point2 repulsionForce{};
            Point2 areaForce{};
            Point2 centroidalAccumulator{};
            double centroidalWeight = 0.0;
            for (int neighborIndex : neighbors[static_cast<std::size_t>(pointIdx)]) {
                const Point2& neighbor = (*points)[static_cast<std::size_t>(neighborIndex)].uv;
                centroid.x += neighbor.x;
                centroid.y += neighbor.y;

                const double dx = neighbor.x - point.uv.x;
                const double dy = neighbor.y - point.uv.y;
                const double length = std::sqrt(std::max(kEpsilon, dx * dx + dy * dy));
                const double scale = (length - spacing) / length;
                springForce.x += scale * dx;
                springForce.y += scale * dy;
                if (length < repulsionRange) {
                    const double repulsionScale =
                        (repulsionRange - length) / std::max(repulsionRange * length, kEpsilon);
                    repulsionForce.x -= repulsionScale * dx;
                    repulsionForce.y -= repulsionScale * dy;
                }
            }
            const double neighborCount =
                static_cast<double>(neighbors[static_cast<std::size_t>(pointIdx)].size());
            centroid.x /= neighborCount;
            centroid.y /= neighborCount;

            for (int triIdx : incidentTriangles[static_cast<std::size_t>(pointIdx)]) {
                const std::array<int, 3>& tri = triangles[static_cast<std::size_t>(triIdx)];
                int otherA = -1;
                int otherB = -1;
                for (int localIdx = 0; localIdx < 3; ++localIdx) {
                    if (tri[localIdx] == pointIdx) {
                        otherA = tri[(localIdx + 1) % 3];
                        otherB = tri[(localIdx + 2) % 3];
                        break;
                    }
                }
                if (otherA < 0 || otherB < 0) {
                    continue;
                }

                const Point2& pA = (*points)[static_cast<std::size_t>(otherA)].uv;
                const Point2& pB = (*points)[static_cast<std::size_t>(otherB)].uv;
                const double currentArea2 = std::abs(cross2(pA, pB, point.uv));
                const Point2 triCenter = triangleCentroid2(pA, pB, point.uv);
                const double areaScale = (targetArea2 - currentArea2) / std::max(targetArea2, kEpsilon);
                areaForce.x += areaScale * (triCenter.x - point.uv.x);
                areaForce.y += areaScale * (triCenter.y - point.uv.y);
                centroidalAccumulator.x += currentArea2 * triCenter.x;
                centroidalAccumulator.y += currentArea2 * triCenter.y;
                centroidalWeight += currentArea2;
            }

            const Point2 current = point.uv;
            const Point2 centroidalTarget = centroidalWeight > kEpsilon
                                                ? Point2{
                                                      centroidalAccumulator.x / centroidalWeight,
                                                      centroidalAccumulator.y / centroidalWeight}
                                                : centroid;
            const Point2 centroidalForce{
                centroidalTarget.x - current.x,
                centroidalTarget.y - current.y
            };
            const Point2 candidateBase{
                current.x
                    + 0.42 * (0.34 * springForce.x / std::max(1.0, neighborCount)
                              + 0.20 * (centroid.x - current.x)
                              + 0.24 * centroidalForce.x
                              + 0.14 * repulsionForce.x
                              + 0.08 * areaForce.x),
                current.y
                    + 0.42 * (0.34 * springForce.y / std::max(1.0, neighborCount)
                              + 0.20 * (centroid.y - current.y)
                              + 0.24 * centroidalForce.y
                              + 0.14 * repulsionForce.y
                              + 0.08 * areaForce.y)
            };

            Point2 candidate = candidateBase;
            bool accepted = false;
            for (int attempt = 0; attempt < 6; ++attempt) {
                if (!isPointWellInsidePolygon(candidate, boundaryPolygon, boundaryClearance2)) {
                    candidate.x = 0.5 * (candidate.x + current.x);
                    candidate.y = 0.5 * (candidate.y + current.y);
                    continue;
                }

                bool tooCloseToNeighbors = false;
                for (int neighborIndex : neighbors[static_cast<std::size_t>(pointIdx)]) {
                    if (dist2(candidate, (*points)[static_cast<std::size_t>(neighborIndex)].uv)
                        <= minimumNeighborDistance2) {
                        tooCloseToNeighbors = true;
                        break;
                    }
                }
                if (tooCloseToNeighbors) {
                    candidate.x = 0.5 * (candidate.x + current.x);
                    candidate.y = 0.5 * (candidate.y + current.y);
                    continue;
                }

                bool validMove = true;
                for (int triIdx : incidentTriangles[static_cast<std::size_t>(pointIdx)]) {
                    const std::array<int, 3>& tri = triangles[static_cast<std::size_t>(triIdx)];
                    int otherA = -1;
                    int otherB = -1;
                    for (int localIdx = 0; localIdx < 3; ++localIdx) {
                        if (tri[localIdx] == pointIdx) {
                            otherA = tri[(localIdx + 1) % 3];
                            otherB = tri[(localIdx + 2) % 3];
                            break;
                        }
                    }
                    if (otherA < 0 || otherB < 0) {
                        continue;
                    }

                    const Point2& pA = (*points)[static_cast<std::size_t>(otherA)].uv;
                    const Point2& pB = (*points)[static_cast<std::size_t>(otherB)].uv;
                    const double originalArea2 = cross2(pA, pB, current);
                    const double candidateArea2 = cross2(pA, pB, candidate);
                    if (std::abs(candidateArea2) <= minimumArea2 || originalArea2 * candidateArea2 <= 0.0) {
                        validMove = false;
                        break;
                    }
                }

                if (validMove) {
                    accepted = true;
                    break;
                }

                candidate.x = 0.5 * (candidate.x + current.x);
                candidate.y = 0.5 * (candidate.y + current.y);
            }

            if (accepted && dist2(candidate, current) > 1.0e-8 * spacing * spacing) {
                updated[static_cast<std::size_t>(pointIdx)] = candidate;
                anyUpdate = true;
            }
        }

        if (!anyUpdate) {
            break;
        }

        for (int pointIdx = 0; pointIdx < static_cast<int>(points->size()); ++pointIdx) {
            if (!(*points)[static_cast<std::size_t>(pointIdx)].boundary) {
                (*points)[static_cast<std::size_t>(pointIdx)].uv =
                    updated[static_cast<std::size_t>(pointIdx)];
            }
        }
    }
}

bool solveHarmonicSurface(std::vector<Vector3>* coords,
                          const std::vector<std::array<int, 3>>& triangles,
                          const std::vector<bool>& boundaryMask) {
    if (coords == nullptr || coords->empty() || coords->size() != boundaryMask.size()) {
        return false;
    }

    std::vector<std::vector<int>> adjacency(coords->size());
    for (const std::array<int, 3>& tri : triangles) {
        const std::array<std::pair<int, int>, 6> edges = {{
            {tri[0], tri[1]}, {tri[1], tri[0]},
            {tri[1], tri[2]}, {tri[2], tri[1]},
            {tri[2], tri[0]}, {tri[0], tri[2]}
        }};
        for (const auto& edge : edges) {
            std::vector<int>& list = adjacency[static_cast<std::size_t>(edge.first)];
            if (std::find(list.begin(), list.end(), edge.second) == list.end()) {
                list.push_back(edge.second);
            }
        }
    }

    std::vector<int> interiorIndices;
    interiorIndices.reserve(coords->size());
    std::vector<int> equationIndex(coords->size(), -1);
    for (int idx = 0; idx < static_cast<int>(coords->size()); ++idx) {
        if (!boundaryMask[static_cast<std::size_t>(idx)]) {
            equationIndex[static_cast<std::size_t>(idx)] = static_cast<int>(interiorIndices.size());
            interiorIndices.push_back(idx);
        }
    }
    if (interiorIndices.empty()) {
        return true;
    }

    std::vector<Triplet> triplets;
    triplets.reserve(interiorIndices.size() * 8);
    Vector rhsX = Vector::Zero(static_cast<Index>(interiorIndices.size()));
    Vector rhsY = Vector::Zero(static_cast<Index>(interiorIndices.size()));
    Vector rhsZ = Vector::Zero(static_cast<Index>(interiorIndices.size()));

    for (int row = 0; row < static_cast<int>(interiorIndices.size()); ++row) {
        const int nodeIndex = interiorIndices[static_cast<std::size_t>(row)];
        const std::vector<int>& neighbors = adjacency[static_cast<std::size_t>(nodeIndex)];
        if (neighbors.empty()) {
            triplets.emplace_back(row, row, 1.0);
            continue;
        }
        triplets.emplace_back(row, row, static_cast<double>(neighbors.size()));
        for (int neighbor : neighbors) {
            if (boundaryMask[static_cast<std::size_t>(neighbor)]) {
                rhsX(row) += (*coords)[static_cast<std::size_t>(neighbor)](0);
                rhsY(row) += (*coords)[static_cast<std::size_t>(neighbor)](1);
                rhsZ(row) += (*coords)[static_cast<std::size_t>(neighbor)](2);
            } else {
                const int col = equationIndex[static_cast<std::size_t>(neighbor)];
                if (col >= 0) {
                    triplets.emplace_back(row, col, -1.0);
                }
            }
        }
    }

    const SparseMatrix laplace = gt::math::buildSparseMatrix(static_cast<Index>(interiorIndices.size()),
                                                             static_cast<Index>(interiorIndices.size()),
                                                             triplets);
    Vector solX;
    Vector solY;
    Vector solZ;

    ConjugateGradientSolver solver;
    solver.compute(laplace);
    if (solver.info() == Eigen::Success) {
        solX = solver.solve(rhsX);
        solY = solver.solve(rhsY);
        solZ = solver.solve(rhsZ);
    }

    if (solver.info() != Eigen::Success
        || solX.size() != rhsX.size()
        || solY.size() != rhsY.size()
        || solZ.size() != rhsZ.size()
        || !solX.allFinite()
        || !solY.allFinite()
        || !solZ.allFinite()) {
        SparseLLTSolver llt;
        llt.compute(laplace);
        if (llt.info() == Eigen::Success) {
            solX = llt.solve(rhsX);
            solY = llt.solve(rhsY);
            solZ = llt.solve(rhsZ);
        }
    }

    if (solX.size() != rhsX.size()
        || solY.size() != rhsY.size()
        || solZ.size() != rhsZ.size()
        || !solX.allFinite()
        || !solY.allFinite()
        || !solZ.allFinite()) {
        SparseLUSolver lu;
        lu.compute(laplace);
        if (lu.info() != Eigen::Success) {
            return false;
        }
        solX = lu.solve(rhsX);
        solY = lu.solve(rhsY);
        solZ = lu.solve(rhsZ);
        if (lu.info() != Eigen::Success) {
            return false;
        }
    }

    if (solX.size() != rhsX.size()
        || solY.size() != rhsY.size()
        || solZ.size() != rhsZ.size()
        || !solX.allFinite()
        || !solY.allFinite()
        || !solZ.allFinite()) {
        return false;
    }

    for (int row = 0; row < static_cast<int>(interiorIndices.size()); ++row) {
        Vector3& coord = (*coords)[static_cast<std::size_t>(interiorIndices[static_cast<std::size_t>(row)])];
        coord(0) = solX(row);
        coord(1) = solY(row);
        coord(2) = solZ(row);
    }
    return true;
}

bool isSimpleTriangleBoundary(const std::vector<OrientedBoundaryEdge>& boundaryEdges) {
    if (boundaryEdges.size() != 3) {
        return false;
    }
    for (const OrientedBoundaryEdge& edge : boundaryEdges) {
        if (edge.chainSubnodeIds.size() != 2) {
            return false;
        }
    }
    const int a = boundaryEdges[0].startSubnodeId;
    const int b = boundaryEdges[0].endSubnodeId;
    const int c = boundaryEdges[1].endSubnodeId;
    return a > 0
           && b > 0
           && c > 0
           && boundaryEdges[1].startSubnodeId == b
           && boundaryEdges[2].startSubnodeId == c
           && boundaryEdges[2].endSubnodeId == a
           && a != b
           && b != c
           && c != a;
}

bool hasPreservedMembraneBoundarySegment(const GuiModel& guiModel,
                                         const std::vector<OrientedBoundaryEdge>& boundaryEdges) {
    for (const OrientedBoundaryEdge& edge : boundaryEdges) {
        if (edge.sourceElementId <= 0) {
            continue;
        }
        const Element* element = guiModel.findElement(edge.sourceElementId);
        if (element != nullptr && element->membraneBoundarySegment) {
            return true;
        }
    }
    return false;
}

bool subnodeIsConnectedToMembrane(const GuiModel& guiModel, int subnodeId) {
    if (subnodeId <= 0) {
        return false;
    }
    for (const Element& element : guiModel.elements()) {
        if (!gt::model::isMembraneElement(element)) {
            continue;
        }
        if (std::find(element.subnodeIds.begin(), element.subnodeIds.end(), subnodeId)
            != element.subnodeIds.end()) {
            return true;
        }
    }
    return false;
}

bool hasMembraneConnectedReusePointOnBoundary(const GuiModel& guiModel,
                                              const std::vector<OrientedBoundaryEdge>& boundaryEdges) {
    for (const OrientedBoundaryEdge& edge : boundaryEdges) {
        for (std::size_t idx = 0; idx + 1 < edge.chainSubnodeIds.size(); ++idx) {
            const std::vector<SegmentReusePoint> points =
                collectExistingSubnodesOnSegment(guiModel,
                                                 edge.chainSubnodeIds[idx],
                                                 edge.chainSubnodeIds[idx + 1]);
            if (std::any_of(points.begin(), points.end(), [](const SegmentReusePoint& point) {
                    return point.connectedToMembrane
                           && point.t > 1.0e-8
                           && point.t < 1.0 - 1.0e-8;
                })) {
                return true;
            }
        }
    }
    return false;
}

std::vector<SegmentReusePoint> collectExistingSubnodesOnSegment(const GuiModel& guiModel,
                                                                int startSubnodeId,
                                                                int endSubnodeId,
                                                                QString* errorMessage,
                                                                const PatchModelIndex* index) {
    std::vector<SegmentReusePoint> points;
    const gt::model::Subnode* start = guiModel.findSubnode(startSubnodeId);
    const gt::model::Subnode* end = guiModel.findSubnode(endSubnodeId);
    if (start == nullptr || end == nullptr) {
        return points;
    }

    const Vector3 a = start->preciseLocalCoord;
    const Vector3 b = end->preciseLocalCoord;
    const Vector3 ab = b - a;
    const double length2 = ab.squaredNorm();
    if (length2 <= kEpsilon * kEpsilon) {
        return points;
    }
    const double length = std::sqrt(length2);
    const double distanceTolerance = std::max(1.0e-8, length * 1.0e-7);
    const double parameterTolerance = std::max(1.0e-9, distanceTolerance / length);
    const auto connectedToMembrane = [&](int subnodeId) {
        return index != nullptr ? index->isMembraneSubnode(subnodeId) : subnodeIsConnectedToMembrane(guiModel, subnodeId);
    };
    const auto addIfOnSegment = [&](int subnodeId, const Vector3& coord) {
        const Vector3 ap = coord - a;
        const double t = ap.dot(ab) / length2;
        if (t < -parameterTolerance || t > 1.0 + parameterTolerance) {
            return;
        }
        const Vector3 projection = a + std::clamp(t, 0.0, 1.0) * ab;
        if ((coord - projection).norm() > distanceTolerance || !guiModel.isInteractiveSubnode(subnodeId)) {
            return;
        }
        points.push_back({subnodeId, std::clamp(t, 0.0, 1.0), connectedToMembrane(subnodeId)});
    };

    if (index != nullptr) {
        index->forEachSubnodeNear(a, b, distanceTolerance * (1.0 + 1.0e-6) + 1.0e-12, addIfOnSegment);
    } else {
        for (const gt::model::GeneralizedNode& node : guiModel.generalizedNodes()) {
            for (const gt::model::Subnode& subnode : node.subnodes) {
                addIfOnSegment(subnode.id, subnode.preciseLocalCoord);
            }
        }
    }

    points.push_back({startSubnodeId, 0.0, connectedToMembrane(startSubnodeId)});
    points.push_back({endSubnodeId, 1.0, connectedToMembrane(endSubnodeId)});
    std::sort(points.begin(), points.end(), [](const SegmentReusePoint& lhs, const SegmentReusePoint& rhs) {
        if (lhs.t != rhs.t) {
            return lhs.t < rhs.t;
        }
        return lhs.subnodeId < rhs.subnodeId;
    });

    std::vector<SegmentReusePoint> unique;
    unique.reserve(points.size());
    for (std::size_t first = 0; first < points.size();) {
        std::size_t last = first + 1;
        while (last < points.size() && std::abs(points[last].t - points[first].t) <= 1.0e-8) ++last;
        SegmentReusePoint chosen = points[first];
        const int endpointId = points[first].t <= 1.0e-8 ? startSubnodeId
                             : points[first].t >= 1.0 - 1.0e-8 ? endSubnodeId : 0;
        for (std::size_t i = first; i < last; ++i) {
            if (points[i].subnodeId == endpointId) chosen = points[i];
        }
        if (endpointId == 0) {
            for (std::size_t i = first + 1; i < last; ++i) {
                if (points[i].subnodeId != chosen.subnodeId) {
                    if (errorMessage != nullptr) {
                        *errorMessage = QStringLiteral("边界 %1–%2 内部的节点 %3 与 %4 位置重合或过近，但编号不同，不能自动判断连接关系。请在边界链中明确选择要连接的节点。")
                            .arg(startSubnodeId).arg(endSubnodeId).arg(chosen.subnodeId).arg(points[i].subnodeId);
                    }
                    return {};
                }
            }
        }
        unique.push_back(chosen);
        first = last;
    }
    return unique;
}

int uniformDivisionCountForSegmentPoints(const std::vector<SegmentReusePoint>& points) {
    if (points.size() < 3) {
        return 0;
    }
    const int divisions = static_cast<int>(points.size()) - 1;
    for (int idx = 0; idx <= divisions; ++idx) {
        const double expected = static_cast<double>(idx) / static_cast<double>(divisions);
        if (std::abs(points[static_cast<std::size_t>(idx)].t - expected) > 1.0e-6) {
            return 0;
        }
    }
    return divisions;
}

int boundedLcm(int a, int b) {
    if (a <= 0) {
        return std::max(1, b);
    }
    if (b <= 0) {
        return std::max(1, a);
    }
    const int gcd = std::gcd(a, b);
    const long long value = static_cast<long long>(a / gcd) * static_cast<long long>(b);
    return value > 1000 ? 0 : static_cast<int>(value);
}

int structuredDivisionCountFromExistingBoundary(int requestedDivisionCount,
                                                const std::array<std::vector<SegmentReusePoint>, 3>& edgePoints) {
    int existingLcm = 1;
    bool hasExistingSubdivision = false;
    for (const auto& points : edgePoints) {
        const int edgeDivisions = uniformDivisionCountForSegmentPoints(points);
        if (edgeDivisions <= 1) {
            continue;
        }
        hasExistingSubdivision = true;
        existingLcm = boundedLcm(existingLcm, edgeDivisions);
        if (existingLcm <= 0) {
            return std::max(requestedDivisionCount, edgeDivisions);
        }
    }
    if (!hasExistingSubdivision) {
        return std::max(1, requestedDivisionCount);
    }
    int divisionCount = std::max(1, existingLcm);
    while (divisionCount < requestedDivisionCount) {
        divisionCount += existingLcm;
    }
    return divisionCount;
}

int reusableSubnodeAtGridParameter(const std::vector<SegmentReusePoint>& points,
                                   int gridIndex,
                                   int divisionCount) {
    if (divisionCount <= 0) {
        return 0;
    }
    const double target = static_cast<double>(gridIndex) / static_cast<double>(divisionCount);
    for (const SegmentReusePoint& point : points) {
        if (std::abs(point.t - target) <= 1.0e-6) {
            return point.subnodeId;
        }
    }
    return 0;
}

bool buildStructuredTriangleMesh(const GuiModel& guiModel,
                                 const std::vector<OrientedBoundaryEdge>& boundaryEdges,
                                 const MembranePatchOptions& options,
                                 MembranePatchMesh* meshOut,
                                 QString* errorMessage) {
    if (meshOut == nullptr) {
        return false;
    }
    if (!isSimpleTriangleBoundary(boundaryEdges)) {
        return false;
    }

    const int aSubnodeId = boundaryEdges[0].startSubnodeId;
    const int bSubnodeId = boundaryEdges[0].endSubnodeId;
    const int cSubnodeId = boundaryEdges[1].endSubnodeId;

    const Vector3 aCoord = coordForSubnode(guiModel, aSubnodeId);
    const Vector3 bCoord = coordForSubnode(guiModel, bSubnodeId);
    const Vector3 cCoord = coordForSubnode(guiModel, cSubnodeId);
    if ((bCoord - aCoord).norm() <= kEpsilon
        || (cCoord - bCoord).norm() <= kEpsilon
        || (aCoord - cCoord).norm() <= kEpsilon) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("The membrane triangle contains coincident boundary points.");
        }
        return false;
    }
    if ((bCoord - aCoord).cross(cCoord - aCoord).norm() <= kEpsilon) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("The membrane triangle is degenerate.");
        }
        return false;
    }

    const std::array<std::vector<SegmentReusePoint>, 3> edgeReusePoints = {
        collectExistingSubnodesOnSegment(guiModel, aSubnodeId, bSubnodeId),
        collectExistingSubnodesOnSegment(guiModel, bSubnodeId, cSubnodeId),
        collectExistingSubnodesOnSegment(guiModel, cSubnodeId, aSubnodeId)
    };
    const int divisionCount =
        structuredDivisionCountFromExistingBoundary(std::max(1, options.divisionCount), edgeReusePoints);

    meshOut->nodes.clear();
    meshOut->triangles.clear();
    meshOut->boundaryPolylines.clear();
    meshOut->nodes.reserve(static_cast<std::size_t>((divisionCount + 1) * (divisionCount + 2) / 2));
    meshOut->triangles.reserve(static_cast<std::size_t>(divisionCount * divisionCount));
    meshOut->boundaryPolylines.reserve(3);

    std::vector<Vector3> coords;
    std::vector<bool> boundaryMask;
    coords.reserve(meshOut->nodes.capacity());
    boundaryMask.reserve(meshOut->nodes.capacity());

    std::vector<std::vector<int>> rowNodeIndices(static_cast<std::size_t>(divisionCount + 1));
    auto addNode = [&](const Vector3& coord, bool boundary, int existingSubnodeId) -> int {
        MembranePatchMesh::NodeRecord record;
        record.coord = coord;
        record.boundary = boundary;
        record.existingSubnodeId = existingSubnodeId;
        meshOut->nodes.push_back(record);
        coords.push_back(coord);
        boundaryMask.push_back(boundary);
        return static_cast<int>(meshOut->nodes.size()) - 1;
    };

    for (int row = 0; row <= divisionCount; ++row) {
        std::vector<int>& rowIndices = rowNodeIndices[static_cast<std::size_t>(row)];
        rowIndices.reserve(static_cast<std::size_t>(divisionCount - row + 1));
        for (int col = 0; col <= divisionCount - row; ++col) {
            const int remaining = divisionCount - row - col;
            const double wA = static_cast<double>(remaining) / static_cast<double>(divisionCount);
            const double wB = static_cast<double>(col) / static_cast<double>(divisionCount);
            const double wC = static_cast<double>(row) / static_cast<double>(divisionCount);
            const Vector3 coord = wA * aCoord + wB * bCoord + wC * cCoord;
            const bool boundary = (row == 0) || (col == 0) || (remaining == 0);

            int existingSubnodeId = 0;
            if (row == 0 && col == 0) {
                existingSubnodeId = aSubnodeId;
            } else if (row == 0 && col == divisionCount) {
                existingSubnodeId = bSubnodeId;
            } else if (row == divisionCount && col == 0) {
                existingSubnodeId = cSubnodeId;
            } else if (row == 0) {
                existingSubnodeId = reusableSubnodeAtGridParameter(edgeReusePoints[0], col, divisionCount);
            } else if (remaining == 0) {
                existingSubnodeId = reusableSubnodeAtGridParameter(edgeReusePoints[1], row, divisionCount);
            } else if (col == 0) {
                existingSubnodeId =
                    reusableSubnodeAtGridParameter(edgeReusePoints[2], divisionCount - row, divisionCount);
            }

            rowIndices.push_back(addNode(coord, boundary, existingSubnodeId));
        }
    }

    for (int row = 0; row < divisionCount; ++row) {
        const std::vector<int>& currentRow = rowNodeIndices[static_cast<std::size_t>(row)];
        const std::vector<int>& nextRow = rowNodeIndices[static_cast<std::size_t>(row + 1)];
        for (int col = 0; col + 1 < static_cast<int>(currentRow.size()); ++col) {
            const int p0 = currentRow[static_cast<std::size_t>(col)];
            const int p1 = currentRow[static_cast<std::size_t>(col + 1)];
            const int p2 = nextRow[static_cast<std::size_t>(col)];
            meshOut->triangles.push_back({p0, p1, p2});
            if (col + 1 < static_cast<int>(nextRow.size())) {
                const int p3 = nextRow[static_cast<std::size_t>(col + 1)];
                meshOut->triangles.push_back({p1, p3, p2});
            }
        }
    }

    if (!solveHarmonicSurface(&coords, meshOut->triangles, boundaryMask)) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("Failed to compute a smooth membrane initial surface.");
        }
        return false;
    }

    for (int idx = 0; idx < static_cast<int>(meshOut->nodes.size()); ++idx) {
        meshOut->nodes[static_cast<std::size_t>(idx)].coord = coords[static_cast<std::size_t>(idx)];
    }

    MembranePatchMesh::BoundaryPolyline edgeAB;
    edgeAB.startSubnodeId = boundaryEdges[0].startSubnodeId;
    edgeAB.endSubnodeId = boundaryEdges[0].endSubnodeId;
    edgeAB.sourceElementId = boundaryEdges[0].sourceElementId;
    edgeAB.sourceBeamElementId = boundaryEdges[0].sourceBeamElementId;
    edgeAB.meshNodeIndices = rowNodeIndices.front();
    meshOut->boundaryPolylines.push_back(std::move(edgeAB));

    MembranePatchMesh::BoundaryPolyline edgeBC;
    edgeBC.startSubnodeId = boundaryEdges[1].startSubnodeId;
    edgeBC.endSubnodeId = boundaryEdges[1].endSubnodeId;
    edgeBC.sourceElementId = boundaryEdges[1].sourceElementId;
    edgeBC.sourceBeamElementId = boundaryEdges[1].sourceBeamElementId;
    edgeBC.meshNodeIndices.reserve(static_cast<std::size_t>(divisionCount + 1));
    for (int row = 0; row <= divisionCount; ++row) {
        const std::vector<int>& rowIndices = rowNodeIndices[static_cast<std::size_t>(row)];
        edgeBC.meshNodeIndices.push_back(rowIndices.back());
    }
    meshOut->boundaryPolylines.push_back(std::move(edgeBC));

    MembranePatchMesh::BoundaryPolyline edgeCA;
    edgeCA.startSubnodeId = boundaryEdges[2].startSubnodeId;
    edgeCA.endSubnodeId = boundaryEdges[2].endSubnodeId;
    edgeCA.sourceElementId = boundaryEdges[2].sourceElementId;
    edgeCA.sourceBeamElementId = boundaryEdges[2].sourceBeamElementId;
    edgeCA.meshNodeIndices.reserve(static_cast<std::size_t>(divisionCount + 1));
    for (int row = divisionCount; row >= 0; --row) {
        const std::vector<int>& rowIndices = rowNodeIndices[static_cast<std::size_t>(row)];
        edgeCA.meshNodeIndices.push_back(rowIndices.front());
    }
    meshOut->boundaryPolylines.push_back(std::move(edgeCA));

    return true;
}

QString nameKey(const QString& name) {
    return name.trimmed().toCaseFolded();
}

// Names in use (counted, so removing one of two equal names keeps it taken) and, per base name,
// the first index that may still be free for "<base> <index>".
struct NameRegistry {
    QHash<QString, int> counts;
    QHash<QString, int> nextIndexByBase;

    void add(const QString& name) { ++counts[nameKey(name)]; }

    // A freed "<base> <n>" becomes available again, as a fresh scan of the model would find.
    void release(const QString& name) {
        const QString key = nameKey(name);
        const auto it = counts.find(key);
        if (it == counts.end() || --it.value() > 0) {
            return;
        }
        counts.erase(it);
        for (auto next = nextIndexByBase.begin(); next != nextIndexByBase.end(); ++next) {
            const QString prefix = next.key() + QLatin1Char(' ');
            if (!key.startsWith(prefix)) {
                continue;
            }
            const QStringView digits = QStringView(key).mid(prefix.size());
            bool ok = false;
            const int number = digits.toInt(&ok);
            if (ok && number >= 1 && QString::number(number) == digits) {
                next.value() = std::min(next.value(), number);
            }
        }
    }
};

NameRegistry existingNodeNames(const GuiModel& guiModel) {
    NameRegistry names;
    names.counts.reserve(static_cast<qsizetype>(guiModel.generalizedNodes().size()));
    for (const auto& node : guiModel.generalizedNodes()) {
        names.add(node.name);
    }
    return names;
}

NameRegistry existingElementNames(const GuiModel& guiModel) {
    NameRegistry names;
    names.counts.reserve(static_cast<qsizetype>(guiModel.elements().size() + guiModel.beamElements().size()));
    for (const Element& element : guiModel.elements()) {
        names.add(element.name);
    }
    for (const BeamElement& beam : guiModel.beamElements()) {
        names.add(beam.name);
    }
    return names;
}

// The first free "<base> <index>", searching from 1 as the names were used so far.
QString takeUniqueIndexedName(NameRegistry* usedNames, const QString& baseName) {
    const QString safeBase = baseName.trimmed().isEmpty() ? QStringLiteral("Item") : baseName.trimmed();
    int& nextIndex = usedNames->nextIndexByBase[nameKey(safeBase)];
    int index = std::max(1, nextIndex);
    while (true) {
        const QString name = QStringLiteral("%1 %2").arg(safeBase).arg(index++);
        const QString key = nameKey(name);
        if (!usedNames->counts.contains(key)) {
            usedNames->counts.insert(key, 1);
            nextIndex = index;
            return name;
        }
    }
}

bool isBeamGroup(const gt::model::ItemGroup& group) {
    return group.objectType.trimmed().compare(QStringLiteral("beam"), Qt::CaseInsensitive) == 0;
}

void appendPatchGroups(GuiModel& guiModel,
                       const std::vector<gt::model::ItemGroup>& nodeGroups,
                       const std::vector<gt::model::ItemGroup>& elementGroups,
                       const std::vector<gt::model::ItemGroup>& beamGroups) {
    if (!nodeGroups.empty()) {
        std::vector<gt::model::ItemGroup> groups = guiModel.nodeGroups();
        groups.insert(groups.end(), nodeGroups.begin(), nodeGroups.end());
        guiModel.setNodeGroups(std::move(groups));
    }
    // Element and beam groups share one container. Each setter takes only its own kind: beam
    // groups handed to setElementGroups() were re-read as element groups (their beam ids
    // pointing at unrelated elements), one bogus copy per created patch.
    if (!elementGroups.empty()) {
        std::vector<gt::model::ItemGroup> groups;
        for (const gt::model::ItemGroup& group : guiModel.elementGroups()) {
            if (!isBeamGroup(group)) groups.push_back(group);
        }
        groups.insert(groups.end(), elementGroups.begin(), elementGroups.end());
        guiModel.setElementGroups(std::move(groups));
    }
    if (!beamGroups.empty()) {
        std::vector<gt::model::ItemGroup> groups;
        for (const gt::model::ItemGroup& group : guiModel.elementGroups()) {
            if (isBeamGroup(group)) groups.push_back(group);
        }
        groups.insert(groups.end(), beamGroups.begin(), beamGroups.end());
        guiModel.setBeamElementGroups(std::move(groups));
    }
}

} // namespace

namespace gt::model {

struct MembranePatchBatch::State {
    bool indexBuilt = false;
    PatchModelIndex index;
    bool namesCollected = false;
    NameRegistry nodeNames;
    NameRegistry elementNames;
    std::vector<ItemGroup> nodeGroups;
    std::vector<ItemGroup> elementGroups;
    std::vector<ItemGroup> beamGroups;
    // Boundary sources replaced by a patch, removed by finishBatch(): every removal reindexes
    // the whole model, which was the remaining per-loop cost.
    std::vector<int> replacedElementIds;
    std::vector<int> replacedBeamElementIds;
    std::unordered_set<int> replacedElements;
    std::unordered_set<int> replacedBeamElements;
};

MembranePatchBatch::MembranePatchBatch() : state_(std::make_unique<State>()) {}

MembranePatchBatch::~MembranePatchBatch() = default;

namespace {
using PatchEdge = std::pair<int, int>;

// A loop made entirely of old mesh edges may still bound an unfilled hole.
// Cut adjacency along the candidate rim and look for a connected sheet whose
// only open edges are exactly that rim. Shared sides alone are not duplicates.
bool alreadyMeshed(const GuiModel& model, const std::set<PatchEdge>& rim, const PlaneFrame& frame) {
    // A shell with one face missing has the same topological rim as its cap.
    // The interpolated patch lies in the height range of its boundary.
    double low = std::numeric_limits<double>::max();
    double high = std::numeric_limits<double>::lowest();
    const auto height = [&](int id) {
        const auto* node = model.findSubnode(id);
        return node ? frame.axisN.dot(node->preciseLocalCoord - frame.origin)
                    : std::numeric_limits<double>::quiet_NaN();
    };
    for (const auto& edge : rim) {
        for (int id : {edge.first, edge.second}) {
            const double h = height(id);
            if (!std::isfinite(h)) return false;
            low = std::min(low, h);
            high = std::max(high, h);
        }
    }
    const double tolerance = 1e-8 * std::max(1.0, high - low);
    std::map<PatchEdge, std::vector<const Element*>> adjacent;
    for (const auto& e : model.elements()) {
        if (!isMembraneElement(e) || e.subnodeIds.size() != 3) continue;
        for (int i = 0; i < 3; ++i)
            adjacent[std::minmax(e.subnodeIds[i], e.subnodeIds[(i+1)%3])].push_back(&e);
    }
    if (rim.empty() || !adjacent.contains(*rim.begin())) return false;
    for (const Element* seed : adjacent.at(*rim.begin())) {
        std::vector<const Element*> stack{seed};
        std::set<PatchEdge> covered;
        std::unordered_set<int> visited;
        bool open = false;
        while (!stack.empty() && !open) {
            const auto* face = stack.back();
            stack.pop_back();
            if (!visited.insert(face->id).second) continue;
            const auto& ids = face->subnodeIds;
            for (int i = 0; i < 3; ++i) {
                const double h = height(ids[i]);
                if (!std::isfinite(h) || h < low - tolerance || h > high + tolerance) {
                    open = true;
                    break;
                }
                const PatchEdge edge = std::minmax(ids[i], ids[(i+1)%3]);
                if (rim.contains(edge)) {
                    covered.insert(edge);
                    continue;
                }
                const auto& neighbors = adjacent.at(edge);
                if (neighbors.size() == 1) {
                    open = true;
                    break;
                }
                for (auto* next : neighbors)
                    if (next != face) stack.push_back(next);
            }
        }
        if (!open && covered == rim) return true;
    }
    return false;
}
} // namespace

bool MembranePatchBuilder::buildMesh(const GuiModel& guiModel,
                                     const std::vector<MembraneBoundaryEdgeInput>& boundaryEdges,
                                     const MembranePatchOptions& options,
                                     MembranePatchMesh* meshOut,
                                     QString* errorMessage,
                                     MembranePatchBatch* batch) {
    if (meshOut == nullptr) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("Mesh output is null.");
        }
        return false;
    }
    meshOut->nodes.clear();
    meshOut->triangles.clear();
    meshOut->boundaryPolylines.clear();

    const PatchModelIndex* index = nullptr;
    if (batch != nullptr) {
        MembranePatchBatch::State& state = *batch->state_;
        if (!state.indexBuilt) {
            state.index.build(guiModel);
            state.indexBuilt = true;
        }
        index = &state.index;
    }

    std::vector<OrientedBoundaryEdge> orientedEdges;
    if (!orientBoundaryEdges(guiModel, boundaryEdges, &orientedEdges, errorMessage)) {
        return false;
    }

    const std::vector<Vector3> boundaryCoords = collectBoundaryCoordsForFrame(guiModel, orientedEdges);
    if (boundaryCoords.size() < 3) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("The membrane boundary is invalid.");
        }
        return false;
    }

    const PlaneFrame frame = buildPlaneFrame(boundaryCoords);

    const double averageEdgeLength = boundaryAverageSegmentLength(guiModel, orientedEdges);
    const double spacing =
        std::max(kEpsilon, averageEdgeLength / static_cast<double>(std::max(1, options.divisionCount)));

    std::vector<MeshPoint2> meshPoints;
    std::vector<Vector3> coords;
    std::vector<int> boundaryIndices;
    std::vector<MembranePatchMesh::BoundaryPolyline> boundaryPolylines;
    if (!buildBoundarySamples(frame,
                              guiModel,
                              orientedEdges,
                              spacing,
                              &meshPoints,
                              &coords,
                              &boundaryIndices,
                              &boundaryPolylines,
                              errorMessage,
                              index)) {
        return false;
    }

    const std::vector<MeshPoint2> originalBoundaryMeshPoints = meshPoints;
    const std::vector<MembranePatchMesh::BoundaryPolyline> originalBoundaryPolylines = boundaryPolylines;

    if (boundaryIndices.size() < 3) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("The boundary loop is invalid.");
        }
        return false;
    }

    std::vector<Point2> boundaryPolygon;
    boundaryPolygon.reserve(boundaryIndices.size());
    for (int boundaryIndex : boundaryIndices) {
        boundaryPolygon.push_back(meshPoints[static_cast<std::size_t>(boundaryIndex)].uv);
    }
    // Lock outgoing edges by endpoint pairs. A vertex's segmentOrder describes
    // its incoming edge and cannot reliably identify the outgoing edge at corners.
    std::set<std::pair<int, int>> preservedMeshEdges;
    for (const auto& polyline : boundaryPolylines) {
        if (!polyline.preserveSourceElement) continue;
        for (std::size_t i = 1; i < polyline.meshNodeIndices.size(); ++i)
            preservedMeshEdges.insert(std::minmax(polyline.meshNodeIndices[i-1], polyline.meshNodeIndices[i]));
    }
    std::set<std::pair<int, int>> existingMembraneEdges;
    if (index == nullptr) {
        for (const auto& element : guiModel.elements()) {
            if (!gt::model::isMembraneElement(element) || element.subnodeIds.size() < 3) continue;
            for (std::size_t i = 0; i < element.subnodeIds.size(); ++i)
                existingMembraneEdges.insert(std::minmax(element.subnodeIds[i], element.subnodeIds[(i+1)%element.subnodeIds.size()]));
        }
    }
    const auto isExistingMembraneEdge = [&](int firstId, int lastId) {
        return index != nullptr ? index->hasMembraneEdge(firstId, lastId)
                                : existingMembraneEdges.contains(std::minmax(firstId, lastId));
    };
    std::set<PatchEdge> existingRim;
    std::vector<bool> preservedBoundarySegments(boundaryIndices.size(), false);
    for (int boundaryOrder = 0; boundaryOrder < static_cast<int>(boundaryIndices.size()); ++boundaryOrder) {
        const int first = boundaryIndices[static_cast<std::size_t>(boundaryOrder)];
        const int last = boundaryIndices[(static_cast<std::size_t>(boundaryOrder)+1)%boundaryIndices.size()];
        const int firstId = meshPoints[static_cast<std::size_t>(first)].sourceBoundarySubnodeId;
        const int lastId = meshPoints[static_cast<std::size_t>(last)].sourceBoundarySubnodeId;
        const bool existing = firstId > 0 && lastId > 0 && isExistingMembraneEdge(firstId, lastId);
        if (existing) existingRim.insert(std::minmax(firstId, lastId));
        preservedBoundarySegments[static_cast<std::size_t>(boundaryOrder)] =
            preservedMeshEdges.contains(std::minmax(first, last)) || existing;
    }
    if (existingRim.size() == boundaryIndices.size() && alreadyMeshed(guiModel, existingRim, frame)) {
        if (errorMessage) *errorMessage = QStringLiteral("该闭合边界已铺膜，请勿重复创建。");
        return false;
    }
    if (polygonSignedArea(boundaryPolygon) < 0.0) {
        if (!preservedBoundarySegments.empty()) {
            std::vector<bool> reversedPreservedSegments(preservedBoundarySegments.size(), false);
            const int count = static_cast<int>(preservedBoundarySegments.size());
            for (int idx = 0; idx < count; ++idx) {
                const int sourceIndex = (count - 2 - idx + count) % count;
                reversedPreservedSegments[static_cast<std::size_t>(idx)] =
                    preservedBoundarySegments[static_cast<std::size_t>(sourceIndex)];
            }
            preservedBoundarySegments = std::move(reversedPreservedSegments);
        }
        std::reverse(boundaryPolygon.begin(), boundaryPolygon.end());
        std::reverse(boundaryIndices.begin(), boundaryIndices.end());
    }

    const std::vector<Point2> interiorSamples = buildInteriorSamples(boundaryPolygon, options, spacing);

    std::vector<std::array<int, 3>> triangles;
    std::vector<int> remappedBoundaryIndices;
    std::vector<int> oldToNewBoundaryIndexMap;
    if (!buildPolygonMeshWithGmsh(guiModel,
                                  frame,
                                  meshPoints,
                                  coords,
                                  boundaryIndices,
                                  preservedBoundarySegments,
                                  boundaryPolygon,
                                  interiorSamples,
                                  spacing,
                                  &meshPoints,
                                  &coords,
                                  &remappedBoundaryIndices,
                                  &triangles,
                                  &oldToNewBoundaryIndexMap,
                                  errorMessage)) {
        if (errorMessage != nullptr && errorMessage->isEmpty()) {
            *errorMessage = QStringLiteral("The membrane boundary cannot be triangulated.");
        }
        return false;
    }

    std::vector<MembranePatchMesh::BoundaryPolyline> remappedBoundaryPolylines;
    if (!remapBoundaryPolylines(oldToNewBoundaryIndexMap,
                                remappedBoundaryIndices,
                                meshPoints,
                                originalBoundaryPolylines,
                                &remappedBoundaryPolylines,
                                errorMessage)) {
        return false;
    }

    std::vector<bool> boundaryMask(meshPoints.size(), false);
    for (int idx = 0; idx < static_cast<int>(meshPoints.size()); ++idx) {
        if (meshPoints[static_cast<std::size_t>(idx)].boundary) {
            if (idx >= static_cast<int>(coords.size())) {
                coords.resize(static_cast<std::size_t>(idx) + 1, Vector3::Zero());
            }
            coords[static_cast<std::size_t>(idx)] =
                meshPoints[static_cast<std::size_t>(idx)].hasBoundaryCoord
                    ? meshPoints[static_cast<std::size_t>(idx)].boundaryCoord
                    : (meshPoints[static_cast<std::size_t>(idx)].sourceBoundarySubnodeId > 0
                           ? coordForSubnode(guiModel, meshPoints[static_cast<std::size_t>(idx)].sourceBoundarySubnodeId)
                           : liftPointFromPlane(frame, meshPoints[static_cast<std::size_t>(idx)].uv, 0.0));
            boundaryMask[static_cast<std::size_t>(idx)] = true;
        }
    }
    if (!solveHarmonicSurface(&coords, triangles, boundaryMask)) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("Failed to compute a smooth membrane initial surface.");
        }
        return false;
    }

    meshOut->nodes.reserve(meshPoints.size());
    for (int idx = 0; idx < static_cast<int>(meshPoints.size()); ++idx) {
        MembranePatchMesh::NodeRecord record;
        record.coord = coords[static_cast<std::size_t>(idx)];
        record.boundary = boundaryMask[static_cast<std::size_t>(idx)];
        record.existingSubnodeId = meshPoints[static_cast<std::size_t>(idx)].sourceBoundarySubnodeId;
        meshOut->nodes.push_back(record);
    }
    meshOut->triangles = std::move(triangles);
    meshOut->boundaryPolylines = std::move(remappedBoundaryPolylines);
    return true;
}

namespace {

// Line and beam ids occupy separate namespaces. Transfer the loads before
// removeElements/removeBeamElements remove the old targets and their loads.
using SplitTargets = std::map<std::pair<bool, int>, std::vector<int>>;

bool transferBoundaryLoads(GuiModel& model, const SplitTargets& split, QString* error) {
    if (split.empty() || (model.lineLoads().empty() && model.temperatureLoads().empty())) return true;
    std::vector<LineLoad> lines;
    int lastId = 0;
    for (const auto& load : model.lineLoads()) lastId = std::max(lastId, load.id);
    bool changed = false;
    for (const auto& load : model.lineLoads()) {
        const bool beam = load.targetKind == LineLoadTargetKind::BeamElement;
        const auto it = split.find({beam, load.targetElementId});
        if (it == split.end()) {
            lines.push_back(load);
            continue;
        }
        changed = true;
        std::vector<double> lengths;
        double total = 0;
        for (int id : it->second) {
            double length = 0;
            if (beam) {
                if (const auto* segment = model.findBeamElement(id))
                    length = (segment->referenceEnd - segment->referenceStart).norm();
            } else if (const auto* segment = model.findElement(id)) {
                length = model.sequenceLengthPrecise(segment->subnodeIds);
            }
            if (!std::isfinite(length) || length <= kEpsilon) {
                if (error) *error = QStringLiteral("线荷载 #%1 的新边界段长度无效，无法迁移。").arg(load.id);
                return false;
            }
            lengths.push_back(length);
            total += length;
        }
        const double reference = load.referenceLength > 0 ? load.referenceLength : total;
        for (std::size_t i = 0; i < lengths.size(); ++i) {
            LineLoad copy = load;
            if (i > 0) {
                if (lastId == std::numeric_limits<int>::max()) {
                    if (error) *error = QStringLiteral("线荷载 ID 已用尽，无法迁移。");
                    return false;
                }
                copy.id = ++lastId;
            }
            copy.targetElementId = it->second[i];
            copy.referenceLength = reference * (lengths[i] / total);
            if (!(copy.referenceLength > 0) || !std::isfinite(copy.referenceLength)) {
                if (error) *error = QStringLiteral("线荷载 #%1 的参考长度无效。").arg(load.id);
                return false;
            }
            lines.push_back(copy);
        }
    }
    auto thermal = model.temperatureLoads();
    for (auto& load : thermal) {
        std::vector<TemperatureLoadTarget> targets;
        for (const auto& target : load.targets) {
            const bool beam = target.kind == TemperatureLoadTargetKind::BeamElement;
            const auto it = split.find({beam, target.elementId});
            if (it == split.end()) {
                targets.push_back(target);
            } else {
                changed = true;
                for (int id : it->second) targets.push_back({target.kind, id});
            }
        }
        load.targets = std::move(targets);
    }
    if (changed) {
        model.replaceLoadData(model.loadGroups(), model.loads(), lines, model.surfaceLoads(), true,
                              thermal, model.inflationLoads());
    }
    return true;
}

} // namespace

bool MembranePatchBuilder::createPatch(GuiModel& guiModel,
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
                                       MembranePatchCreateResult* createResult,
                                       QString* errorMessage,
                                       MembranePatchBatch* batch) {
    MembranePatchBatch::State* state = batch != nullptr ? batch->state_.get() : nullptr;
    // A batch keeps the names in use across patches; a single patch collects them here.
    NameRegistry localNodeNames;
    NameRegistry localElementNames;
    if (state == nullptr) {
        localNodeNames = existingNodeNames(guiModel);
        localElementNames = existingElementNames(guiModel);
    } else if (!state->namesCollected) {
        state->nodeNames = existingNodeNames(guiModel);
        state->elementNames = existingElementNames(guiModel);
        state->namesCollected = true;
    }
    NameRegistry& usedNodeNames = state != nullptr ? state->nodeNames : localNodeNames;
    NameRegistry& usedElementNames = state != nullptr ? state->elementNames : localElementNames;

    MembranePatchCreateResult localResult;
    std::vector<int> nodeIds(mesh.nodes.size(), 0);
    std::vector<int> subnodeIds(mesh.nodes.size(), 0);

    {
        auto nodeBulkMutation = guiModel.beginBulkMutation();
        const QString nodeBaseName =
            patchBaseName.trimmed().isEmpty() ? QStringLiteral("Membrane Patch Node") : patchBaseName;
        for (int idx = 0; idx < static_cast<int>(mesh.nodes.size()); ++idx) {
            const MembranePatchMesh::NodeRecord& node = mesh.nodes[static_cast<std::size_t>(idx)];
            if (node.existingSubnodeId > 0) {
                subnodeIds[static_cast<std::size_t>(idx)] = node.existingSubnodeId;
                continue;
            }

            const QString nodeName = takeUniqueIndexedName(&usedNodeNames, nodeBaseName + QStringLiteral(" Node"));
            const int nodeId = guiModel.addSingleNodePrecise(nodeName, node.coord, 0.0f);
            const std::vector<GeneralizedNode>& allNodes = guiModel.generalizedNodes();
            const GeneralizedNode* createdNode =
                (!allNodes.empty() && allNodes.back().id == nodeId) ? &allNodes.back() : nullptr;
            if (createdNode == nullptr || createdNode->subnodes.empty()) {
                if (errorMessage != nullptr) {
                    *errorMessage = QStringLiteral("Failed to create a membrane mesh node.");
                }
                return false;
            }
            nodeIds[static_cast<std::size_t>(idx)] = nodeId;
            subnodeIds[static_cast<std::size_t>(idx)] = createdNode->subnodes.front().id;
            localResult.createdNodeIds.push_back(nodeId);
        }
    }

    {
        auto membraneBulkMutation = guiModel.beginBulkMutation();
        const QString membraneBaseName =
            patchBaseName.trimmed().isEmpty() ? QStringLiteral("Membrane Patch") : patchBaseName;
        for (std::size_t triIndex = 0; triIndex < mesh.triangles.size(); ++triIndex) {
            const std::array<int, 3>& tri = mesh.triangles[triIndex];
            std::vector<int> triangleSubnodeIds = {
                subnodeIds[static_cast<std::size_t>(tri[0])],
                subnodeIds[static_cast<std::size_t>(tri[1])],
                subnodeIds[static_cast<std::size_t>(tri[2])]
            };
            std::array<double, 3> referenceMetric = {0.0, 0.0, 0.0};
            if (analysisType == 1 && useCurrentSurfaceAsReference
                && !guiModel.membraneReferenceMetricFromCurrent(triangleSubnodeIds, &referenceMetric)) {
                if (errorMessage != nullptr) {
                    *errorMessage = QStringLiteral("A generated membrane triangle is degenerate.");
                }
                return false;
            }

            const QString membraneName = takeUniqueIndexedName(&usedElementNames, membraneBaseName + QStringLiteral(" Tri"));
            const int elementId = guiModel.addMembraneElement(membraneName,
                                                              triangleSubnodeIds,
                                                              analysisType,
                                                              stiffness,
                                                              forceValue,
                                                              poissonRatio,
                                                              referenceMetric,
                                                              rhoOverE,
                                                              elasticModulus,
                                                              thickness,
                                                              density);
            if (elementId <= 0) {
                if (errorMessage != nullptr) {
                    *errorMessage = QStringLiteral("Failed to create membrane triangle %1.")
                                        .arg(static_cast<int>(triIndex) + 1);
                }
                return false;
            }
            localResult.createdMembraneElementIds.push_back(elementId);
        }
    }

    // Replaced sources are removed together after the loop (in a batch, by finishBatch()): each
    // removal reindexes the model. A source that is already replaced counts as gone, as it did
    // when it was removed straight away.
    std::vector<int> replacedBoundaryElementIds;
    std::vector<int> replacedBoundaryBeamElementIds;
    SplitTargets splitTargets;
    QStringList replacedNames;
    const auto alreadyReplaced = [&](int sourceId, const std::vector<int>& thisPatch, bool beam) {
        if (std::find(thisPatch.begin(), thisPatch.end(), sourceId) != thisPatch.end()) return true;
        return state != nullptr && (beam ? state->replacedBeamElements : state->replacedElements).contains(sourceId);
    };
    for (const MembranePatchMesh::BoundaryPolyline& polyline : mesh.boundaryPolylines) {
        if (polyline.meshNodeIndices.size() < 2) {
            continue;
        }
        if (polyline.sourceElementId > 0 && polyline.preserveSourceElement) {
            continue;
        }

        std::vector<int> boundarySubnodes;
        boundarySubnodes.reserve(polyline.meshNodeIndices.size());
        for (int meshIndex : polyline.meshNodeIndices) {
            if (meshIndex >= 0 && meshIndex < static_cast<int>(subnodeIds.size())) {
                boundarySubnodes.push_back(subnodeIds[static_cast<std::size_t>(meshIndex)]);
            }
        }
        if (boundarySubnodes.size() < 2) {
            continue;
        }

        if (polyline.sourceElementId > 0) {
            const Element* sourceElement = guiModel.findElement(polyline.sourceElementId);
            if (sourceElement == nullptr || gt::model::isMembraneElement(*sourceElement)
                || alreadyReplaced(polyline.sourceElementId, replacedBoundaryElementIds, false)) {
                continue;
            }
            const std::vector<int> originalSubnodeIds = sourceElement->subnodeIds;
            const int analysisTypeLine = sourceElement->analysisType;
            const QString role = sourceElement->role;
            const double sourceStiffness = sourceElement->stiffness;
            const double sourceRestLength = sourceElement->restLength;
            const double sourceForce = sourceElement->forceValue;
            const double sourceRhoOverE = sourceElement->rhoOverE;
            const double sourceElasticModulus = sourceElement->elasticModulus;
            const double sourceArea = sourceElement->area;
            const double sourceDensity = sourceElement->density;
            const QString sourceSectionLibraryKind = sourceElement->sectionLibraryKind;
            const QString sourceSectionName = sourceElement->sectionName;
            const QJsonObject sourceSectionParameters = sourceElement->sectionParameters;
            const QString baseLineName = sourceElement->name.trimmed().isEmpty()
                                             ? QStringLiteral("Boundary Cable")
                                             : sourceElement->name;
            const int sourceStartSubnodeId = originalSubnodeIds.empty() ? 0 : originalSubnodeIds.front();
            const int sourceEndSubnodeId = originalSubnodeIds.empty() ? 0 : originalSubnodeIds.back();

            replacedNames.push_back(sourceElement->name);
            replacedBoundaryElementIds.push_back(polyline.sourceElementId);
            for (std::size_t segIdx = 0; segIdx + 1 < boundarySubnodes.size(); ++segIdx) {
                const int startId = boundarySubnodes[segIdx];
                const int endId = boundarySubnodes[segIdx + 1];
                const double currentLength = guiModel.sequenceLength(std::vector<int>{startId, endId});
                double segmentRestLength = 0.0;
                if (analysisTypeLine == 1) {
                    const double totalOriginalLength = guiModel.sequenceLength(originalSubnodeIds);
                    if (totalOriginalLength > kEpsilon && sourceRestLength > 0.0) {
                        segmentRestLength = sourceRestLength * currentLength / totalOriginalLength;
                    } else {
                        segmentRestLength = currentLength;
                    }
                }
                const QString segmentName =
                    QStringLiteral("%1 Seg %2").arg(baseLineName).arg(static_cast<int>(segIdx) + 1);
                const int newElementId = guiModel.addElement(segmentName,
                                                             std::vector<int>{startId, endId},
                                                             analysisTypeLine,
                                                             role,
                                                             sourceStiffness,
                                                             segmentRestLength,
                                                             sourceForce,
                                                             sourceRhoOverE);
                if (newElementId > 0) {
                    // EA and rho/E alone cannot preserve the source section and material.
                    // Restore these before the section metadata, which material updates can clear.
                    guiModel.updateElementMaterial(newElementId,
                                                   sourceElasticModulus,
                                                   sourceArea,
                                                   sourceDensity);
                    guiModel.setLineElementSection(newElementId,
                                                   sourceSectionLibraryKind,
                                                   sourceSectionName,
                                                   sourceSectionParameters);
                    guiModel.markMembraneBoundarySegment(newElementId,
                                                         polyline.sourceElementId,
                                                         sourceStartSubnodeId,
                                                         sourceEndSubnodeId);
                    usedElementNames.add(segmentName);
                    localResult.createdBoundaryElementIds.push_back(newElementId);
                    splitTargets[{false, polyline.sourceElementId}].push_back(newElementId);
                } else {
                    if (errorMessage) *errorMessage = QStringLiteral("边界构件 #%1 分段失败，未替换原构件。").arg(polyline.sourceElementId);
                    return false;
                }
            }
            continue;
        }

        if (polyline.sourceBeamElementId > 0) {
            const BeamElement* sourceBeam = guiModel.findBeamElement(polyline.sourceBeamElementId);
            if (sourceBeam == nullptr || alreadyReplaced(polyline.sourceBeamElementId, replacedBoundaryBeamElementIds, true)) {
                continue;
            }
            const BeamElement beamCopy = *sourceBeam;
            const QString baseBeamName = beamCopy.name.trimmed().isEmpty()
                                             ? QStringLiteral("Boundary Beam")
                                             : beamCopy.name;

            replacedNames.push_back(beamCopy.name);
            replacedBoundaryBeamElementIds.push_back(polyline.sourceBeamElementId);
            for (std::size_t segIdx = 0; segIdx + 1 < boundarySubnodes.size(); ++segIdx) {
                const int startId = boundarySubnodes[segIdx];
                const int endId = boundarySubnodes[segIdx + 1];
                const QString segmentName =
                    QStringLiteral("%1 Seg %2").arg(baseBeamName).arg(static_cast<int>(segIdx) + 1);
                const int newBeamId = guiModel.addBeamElement(segmentName,
                                                              startId,
                                                              endId,
                                                              beamCopy.elasticModulus,
                                                              beamCopy.area,
                                                              beamCopy.inertiaY,
                                                              beamCopy.inertiaZ,
                                                              beamCopy.torsionConstant,
                                                              beamCopy.density,
                                                              beamCopy.poissonRatio,
                                                              beamCopy.enabled,
                                                              beamCopy.localYHint);
                if (newBeamId > 0) {
                    guiModel.setBeamElementSection(newBeamId,
                                                   beamCopy.sectionLibraryKind,
                                                   beamCopy.sectionName,
                                                   beamCopy.sectionParameters);
                    usedElementNames.add(segmentName);
                    localResult.createdBoundaryBeamElementIds.push_back(newBeamId);
                    splitTargets[{true, polyline.sourceBeamElementId}].push_back(newBeamId);
                } else {
                    if (errorMessage) *errorMessage = QStringLiteral("边界构件 #%1 分段失败，未替换原构件。").arg(polyline.sourceBeamElementId);
                    return false;
                }
            }
        }
    }
    if (!transferBoundaryLoads(guiModel, splitTargets, errorMessage)) return false;
    if (state != nullptr) {
        state->replacedElementIds.insert(state->replacedElementIds.end(),
                                         replacedBoundaryElementIds.begin(), replacedBoundaryElementIds.end());
        state->replacedElements.insert(replacedBoundaryElementIds.begin(), replacedBoundaryElementIds.end());
        state->replacedBeamElementIds.insert(state->replacedBeamElementIds.end(),
                                             replacedBoundaryBeamElementIds.begin(), replacedBoundaryBeamElementIds.end());
        state->replacedBeamElements.insert(replacedBoundaryBeamElementIds.begin(), replacedBoundaryBeamElementIds.end());
    } else {
        if (!replacedBoundaryElementIds.empty()) {
            guiModel.removeElements(QVector<int>(replacedBoundaryElementIds.begin(), replacedBoundaryElementIds.end()));
        }
        if (!replacedBoundaryBeamElementIds.empty()) {
            guiModel.removeBeamElements(
                QVector<int>(replacedBoundaryBeamElementIds.begin(), replacedBoundaryBeamElementIds.end()));
        }
    }
    for (const QString& name : replacedNames) {
        usedElementNames.release(name);
    }
    localResult.replacedBoundaryElementIds = std::move(replacedBoundaryElementIds);
    localResult.replacedBoundaryBeamElementIds = std::move(replacedBoundaryBeamElementIds);

    std::vector<ItemGroup> nodeGroups;
    std::vector<ItemGroup> elementGroups;
    std::vector<ItemGroup> beamGroups;
    if (!localResult.createdNodeIds.empty()) {
        ItemGroup group;
        group.name = patchBaseName.trimmed().isEmpty()
                         ? QStringLiteral("Membrane Patch Nodes")
                         : QStringLiteral("%1 Nodes").arg(patchBaseName);
        group.memberIds = localResult.createdNodeIds;
        nodeGroups.push_back(group);
    }
    if (!localResult.createdMembraneElementIds.empty()) {
        ItemGroup membraneGroup;
        membraneGroup.name = patchBaseName.trimmed().isEmpty()
                                 ? QStringLiteral("Membrane Patch Membranes")
                                 : QStringLiteral("%1 Membranes").arg(patchBaseName);
        membraneGroup.memberIds = localResult.createdMembraneElementIds;
        elementGroups.push_back(membraneGroup);
    }
    if (!localResult.createdBoundaryElementIds.empty()) {
        ItemGroup boundaryGroup;
        boundaryGroup.name = patchBaseName.trimmed().isEmpty()
                                 ? QStringLiteral("Membrane Patch Boundary")
                                 : QStringLiteral("%1 Boundary").arg(patchBaseName);
        boundaryGroup.memberIds = localResult.createdBoundaryElementIds;
        elementGroups.push_back(boundaryGroup);
    }
    if (!localResult.createdBoundaryBeamElementIds.empty()) {
        ItemGroup boundaryBeamGroup;
        boundaryBeamGroup.name = patchBaseName.trimmed().isEmpty()
                                     ? QStringLiteral("Membrane Patch Boundary Beams")
                                     : QStringLiteral("%1 Boundary Beams").arg(patchBaseName);
        boundaryBeamGroup.memberIds = localResult.createdBoundaryBeamElementIds;
        beamGroups.push_back(boundaryBeamGroup);
    }
    if (state != nullptr) {
        // Re-normalizing every group per patch grew with the number of patches.
        state->nodeGroups.insert(state->nodeGroups.end(), nodeGroups.begin(), nodeGroups.end());
        state->elementGroups.insert(state->elementGroups.end(), elementGroups.begin(), elementGroups.end());
        state->beamGroups.insert(state->beamGroups.end(), beamGroups.begin(), beamGroups.end());
        if (state->indexBuilt) {
            for (int nodeId : localResult.createdNodeIds) {
                if (const GeneralizedNode* node = guiModel.findGeneralizedNode(nodeId)) {
                    for (const Subnode& subnode : node->subnodes) {
                        state->index.addSubnode(subnode.id, subnode.preciseLocalCoord);
                    }
                }
            }
            for (int elementId : localResult.createdMembraneElementIds) {
                if (const Element* element = guiModel.findElement(elementId)) {
                    state->index.addMembrane(guiModel, *element);
                }
            }
        }
    } else {
        appendPatchGroups(guiModel, nodeGroups, elementGroups, beamGroups);
    }

    if (createResult != nullptr) {
        *createResult = std::move(localResult);
    }
    return true;
}

void MembranePatchBuilder::finishBatch(GuiModel& guiModel, MembranePatchBatch* batch) {
    if (batch == nullptr) {
        return;
    }
    MembranePatchBatch::State& state = *batch->state_;
    if (!state.replacedElementIds.empty()) {
        guiModel.removeElements(QVector<int>(state.replacedElementIds.begin(), state.replacedElementIds.end()));
    }
    if (!state.replacedBeamElementIds.empty()) {
        guiModel.removeBeamElements(QVector<int>(state.replacedBeamElementIds.begin(), state.replacedBeamElementIds.end()));
    }
    appendPatchGroups(guiModel, state.nodeGroups, state.elementGroups, state.beamGroups);
    state.replacedElementIds.clear();
    state.replacedBeamElementIds.clear();
    state.replacedElements.clear();
    state.replacedBeamElements.clear();
    state.nodeGroups.clear();
    state.elementGroups.clear();
    state.beamGroups.clear();
}

} // namespace gt::model
