#include "model/StlAnchorService.h"

#include <numeric>
#include <algorithm>
#include <cmath>
#include <limits>
#include <unordered_map>
#include <unordered_set>

namespace {

struct VecKey {
    long long x = 0;
    long long y = 0;
    long long z = 0;

    bool operator==(const VecKey& other) const noexcept {
        return x == other.x && y == other.y && z == other.z;
    }
};

struct VecKeyHasher {
    std::size_t operator()(const VecKey& key) const noexcept {
        const std::size_t h1 = std::hash<long long>{}(key.x);
        const std::size_t h2 = std::hash<long long>{}(key.y);
        const std::size_t h3 = std::hash<long long>{}(key.z);
        return h1 ^ (h2 << 1U) ^ (h3 << 2U);
    }
};

VecKey quantizePoint(const QVector3D& point, double tol) {
    const double safeTol = std::max(tol, 1.0e-12);
    return VecKey{
        static_cast<long long>(std::llround(static_cast<double>(point.x()) / safeTol)),
        static_cast<long long>(std::llround(static_cast<double>(point.y()) / safeTol)),
        static_cast<long long>(std::llround(static_cast<double>(point.z()) / safeTol))
    };
}

double distanceSquared(const QVector3D& a, const QVector3D& b) {
    return static_cast<double>((a - b).lengthSquared());
}

double triangleArea(const QVector3D& a, const QVector3D& b, const QVector3D& c) {
    return 0.5 * static_cast<double>(QVector3D::crossProduct(b - a, c - a).length());
}

double normalizedDot(const QVector3D& a, const QVector3D& b) {
    const double la = static_cast<double>(a.length());
    const double lb = static_cast<double>(b.length());
    if (la <= 1.0e-12 || lb <= 1.0e-12) {
        return 0.0;
    }
    return static_cast<double>(QVector3D::dotProduct(a, b)) / (la * lb);
}

} // namespace

namespace gt::model {

StlImportData StlAnchorService::prepareImportData(const std::vector<QVector3D>& vertices,
                                                  const std::vector<std::array<int, 3>>& faces,
                                                  const Options& options) {
    StlImportData importData;
    importData.meshVertices = vertices;
    importData.meshFaces = faces;
    if (vertices.empty()) {
        return importData;
    }

    QVector3D bboxMin = vertices.front();
    QVector3D bboxMax = vertices.front();
    for (const QVector3D& vertex : vertices) {
        bboxMin.setX(std::min(bboxMin.x(), vertex.x()));
        bboxMin.setY(std::min(bboxMin.y(), vertex.y()));
        bboxMin.setZ(std::min(bboxMin.z(), vertex.z()));
        bboxMax.setX(std::max(bboxMax.x(), vertex.x()));
        bboxMax.setY(std::max(bboxMax.y(), vertex.y()));
        bboxMax.setZ(std::max(bboxMax.z(), vertex.z()));
    }
    const double bboxDiag = static_cast<double>((bboxMax - bboxMin).length());
    const double mergeTol = std::max(1.0e-8, bboxDiag * 1.0e-6);

    std::vector<QVector3D> featurePoints = uniqueRowsTol(vertices, mergeTol);
    if (options.includeEdgeMidpoints) {
        featurePoints = appendUniqueRowsTol(featurePoints,
                                           detectFeatureEdgeMidpoints(vertices, faces, bboxDiag, mergeTol),
                                           mergeTol);
    }
    if (options.includeFaceCenters) {
        featurePoints = appendUniqueRowsTol(featurePoints,
                                           detectPlanarPatchCenters(vertices, faces, bboxDiag, mergeTol),
                                           mergeTol);
    }
    if (options.includeCircleCenters) {
        featurePoints = appendUniqueRowsTol(featurePoints,
                                           detectCircleCenters(vertices, faces, bboxDiag, mergeTol),
                                           mergeTol);
    }

    const int maxCandidateCount = std::max(8, options.maxCandidateCount);
    if (static_cast<int>(featurePoints.size()) <= maxCandidateCount) {
        importData.candidatePoints = featurePoints;
    } else {
        std::vector<int> selectedIndices = collectExtremePointIndices(featurePoints);
        selectedIndices = farthestPointSample(featurePoints, maxCandidateCount, selectedIndices);
        importData.candidatePoints.reserve(selectedIndices.size());
        for (int index : selectedIndices) {
            if (index >= 0 && index < static_cast<int>(featurePoints.size())) {
                importData.candidatePoints.push_back(featurePoints[static_cast<std::size_t>(index)]);
            }
        }
    }

    importData.selectedMask = buildAutoSelection(importData.candidatePoints, options.defaultSelectedCount);

    return importData;
}

std::vector<bool> StlAnchorService::buildAutoSelection(const std::vector<QVector3D>& candidatePoints,
                                                       int defaultSelectedCount) {
    const int pointCount = static_cast<int>(candidatePoints.size());
    std::vector<bool> selectedMask(static_cast<std::size_t>(pointCount), false);
    if (pointCount <= 0) {
        return selectedMask;
    }

    const int keepCount = std::min(pointCount, std::max(1, defaultSelectedCount));
    std::vector<int> autoIndices = collectExtremePointIndices(candidatePoints);
    autoIndices = farthestPointSample(candidatePoints, keepCount, autoIndices);
    for (int idx = 0; idx < std::min(keepCount, static_cast<int>(autoIndices.size())); ++idx) {
        const int pointIndex = autoIndices[static_cast<std::size_t>(idx)];
        if (pointIndex >= 0 && pointIndex < pointCount) {
            selectedMask[static_cast<std::size_t>(pointIndex)] = true;
        }
    }
    return selectedMask;
}

std::vector<QVector3D> StlAnchorService::uniqueRowsTol(const std::vector<QVector3D>& points, double tol) {
    std::vector<QVector3D> uniquePoints;
    std::unordered_map<VecKey, int, VecKeyHasher> indexMap;
    uniquePoints.reserve(points.size());
    for (const QVector3D& point : points) {
        const VecKey key = quantizePoint(point, tol);
        if (indexMap.contains(key)) {
            continue;
        }
        indexMap.emplace(key, static_cast<int>(uniquePoints.size()));
        uniquePoints.push_back(point);
    }
    return uniquePoints;
}

std::vector<QVector3D> StlAnchorService::appendUniqueRowsTol(const std::vector<QVector3D>& points,
                                                             const std::vector<QVector3D>& newPoints,
                                                             double tol) {
    std::vector<QVector3D> result = points;
    std::unordered_map<VecKey, int, VecKeyHasher> indexMap;
    indexMap.reserve(result.size() + newPoints.size());
    for (const QVector3D& point : result) {
        indexMap.emplace(quantizePoint(point, tol), 1);
    }
    for (const QVector3D& point : newPoints) {
        const VecKey key = quantizePoint(point, tol);
        if (indexMap.contains(key)) {
            continue;
        }
        indexMap.emplace(key, 1);
        result.push_back(point);
    }
    return result;
}

std::vector<QVector3D> StlAnchorService::detectFeatureEdgeMidpoints(const std::vector<QVector3D>& vertices,
                                                                    const std::vector<std::array<int, 3>>& faces,
                                                                    double bboxDiag,
                                                                    double mergeTol) {
    struct EdgeInfo {
        int a = 0;
        int b = 0;
        int count = 0;
        std::array<int, 2> faceIndices = {-1, -1};
    };

    std::unordered_map<long long, EdgeInfo> edgeMap;
    auto edgeKey = [](int a, int b) -> long long {
        const int i = std::min(a, b);
        const int j = std::max(a, b);
        return (static_cast<long long>(i) << 32) | static_cast<unsigned int>(j);
    };

    std::vector<QVector3D> faceNormals = computeFaceNormals(vertices, faces);
    for (int faceIndex = 0; faceIndex < static_cast<int>(faces.size()); ++faceIndex) {
        const auto& face = faces[static_cast<std::size_t>(faceIndex)];
        const int ids[3] = {face[0], face[1], face[2]};
        for (int edgeIdx = 0; edgeIdx < 3; ++edgeIdx) {
            const int a = ids[edgeIdx];
            const int b = ids[(edgeIdx + 1) % 3];
            if (a < 0 || b < 0
                || a >= static_cast<int>(vertices.size())
                || b >= static_cast<int>(vertices.size())
                || a == b) {
                continue;
            }
            const long long key = edgeKey(a, b);
            auto& edge = edgeMap[key];
            edge.a = std::min(a, b);
            edge.b = std::max(a, b);
            if (edge.count < 2) {
                edge.faceIndices[static_cast<std::size_t>(edge.count)] = faceIndex;
            }
            edge.count += 1;
        }
    }

    const double minLength = std::max(mergeTol * 10.0, bboxDiag * 1.0e-5);
    const double sharpCosLimit = std::cos(35.0 * 3.14159265358979323846 / 180.0);
    std::vector<QVector3D> midpoints;
    for (const auto& [key, edge] : edgeMap) {
        Q_UNUSED(key);
        bool keep = edge.count == 1;
        if (!keep && edge.count == 2) {
            const int faceA = edge.faceIndices[0];
            const int faceB = edge.faceIndices[1];
            if (faceA >= 0 && faceB >= 0
                && faceA < static_cast<int>(faceNormals.size())
                && faceB < static_cast<int>(faceNormals.size())) {
                keep = normalizedDot(faceNormals[static_cast<std::size_t>(faceA)],
                                     faceNormals[static_cast<std::size_t>(faceB)]) < sharpCosLimit;
            }
        }
        if (!keep) {
            continue;
        }
        const QVector3D& v1 = vertices[static_cast<std::size_t>(edge.a)];
        const QVector3D& v2 = vertices[static_cast<std::size_t>(edge.b)];
        if (static_cast<double>((v2 - v1).length()) <= minLength) {
            continue;
        }
        midpoints.push_back(0.5f * (v1 + v2));
    }

    return uniqueRowsTol(midpoints, mergeTol);
}

std::vector<QVector3D> StlAnchorService::detectPlanarPatchCenters(const std::vector<QVector3D>& vertices,
                                                                  const std::vector<std::array<int, 3>>& faces,
                                                                  double bboxDiag,
                                                                  double mergeTol) {
    struct Patch {
        QVector3D normal;
        double planeOffset = 0.0;
        double area = 0.0;
        QVector3D weightedCenter;
        int faceCount = 0;
    };

    std::vector<QVector3D> centers;
    if (vertices.size() < 3 || faces.empty()) {
        return centers;
    }

    const std::vector<QVector3D> normals = computeFaceNormals(vertices, faces);
    const double normalCosLimit = std::cos(5.0 * 3.14159265358979323846 / 180.0);
    const double planeTol = std::max(mergeTol * 20.0, bboxDiag * 1.0e-5);
    const double minPatchArea = std::max(mergeTol * mergeTol * 100.0, bboxDiag * bboxDiag * 1.0e-5);
    std::vector<Patch> patches;

    for (int faceIndex = 0; faceIndex < static_cast<int>(faces.size()); ++faceIndex) {
        const auto& face = faces[static_cast<std::size_t>(faceIndex)];
        if (face[0] < 0 || face[1] < 0 || face[2] < 0
            || face[0] >= static_cast<int>(vertices.size())
            || face[1] >= static_cast<int>(vertices.size())
            || face[2] >= static_cast<int>(vertices.size())) {
            continue;
        }
        QVector3D normal = normals[static_cast<std::size_t>(faceIndex)];
        if (normal.lengthSquared() <= 1.0e-20f) {
            continue;
        }
        const QVector3D a = vertices[static_cast<std::size_t>(face[0])];
        const QVector3D b = vertices[static_cast<std::size_t>(face[1])];
        const QVector3D c = vertices[static_cast<std::size_t>(face[2])];
        const double area = triangleArea(a, b, c);
        if (area <= minPatchArea * 1.0e-6) {
            continue;
        }
        const QVector3D center = (a + b + c) / 3.0f;
        double offset = static_cast<double>(QVector3D::dotProduct(normal, center));
        if (offset < 0.0) {
            normal = -normal;
            offset = -offset;
        }

        int bestPatch = -1;
        for (int patchIndex = 0; patchIndex < static_cast<int>(patches.size()); ++patchIndex) {
            const Patch& patch = patches[static_cast<std::size_t>(patchIndex)];
            if (normalizedDot(normal, patch.normal) >= normalCosLimit
                && std::abs(offset - patch.planeOffset) <= planeTol) {
                bestPatch = patchIndex;
                break;
            }
        }

        if (bestPatch < 0) {
            Patch patch;
            patch.normal = normal;
            patch.planeOffset = offset;
            patch.area = area;
            patch.weightedCenter = center * static_cast<float>(area);
            patch.faceCount = 1;
            patches.push_back(patch);
        } else {
            Patch& patch = patches[static_cast<std::size_t>(bestPatch)];
            patch.weightedCenter += center * static_cast<float>(area);
            patch.planeOffset = (patch.planeOffset * patch.area + offset * area) / (patch.area + area);
            patch.area += area;
            patch.faceCount += 1;
        }
    }

    for (const Patch& patch : patches) {
        if (patch.area < minPatchArea || patch.faceCount < 1) {
            continue;
        }
        centers.push_back(patch.weightedCenter / static_cast<float>(patch.area));
    }

    return uniqueRowsTol(centers, mergeTol);
}

std::vector<QVector3D> StlAnchorService::detectCircleCenters(const std::vector<QVector3D>& vertices,
                                                             const std::vector<std::array<int, 3>>& faces,
                                                             double bboxDiag,
                                                             double mergeTol) {
    std::vector<QVector3D> centers;
    if (vertices.size() < 8 || faces.empty()) {
        return centers;
    }

    std::vector<std::array<int, 2>> boundaryEdges;
    std::unordered_map<long long, int> edgeCounts;
    auto edgeKey = [](int a, int b) -> long long {
        const int i = std::min(a, b);
        const int j = std::max(a, b);
        return (static_cast<long long>(i) << 32) | static_cast<unsigned int>(j);
    };

    for (const auto& face : faces) {
        const int ids[3] = {face[0], face[1], face[2]};
        for (int edgeIdx = 0; edgeIdx < 3; ++edgeIdx) {
            const int a = ids[edgeIdx];
            const int b = ids[(edgeIdx + 1) % 3];
            if (a < 0 || b < 0
                || a >= static_cast<int>(vertices.size())
                || b >= static_cast<int>(vertices.size())
                || a == b) {
                continue;
            }
            edgeCounts[edgeKey(a, b)] += 1;
        }
    }

    for (const auto& [key, count] : edgeCounts) {
        if (count != 1) {
            continue;
        }
        const int a = static_cast<int>(key >> 32);
        const int b = static_cast<int>(key & 0xffffffff);
        boundaryEdges.push_back({a, b});
    }

    if (boundaryEdges.empty()) {
        return centers;
    }

    const std::vector<std::vector<int>> loops = buildBoundaryLoops(boundaryEdges);
    const double minRadius = std::max(mergeTol * 20.0, bboxDiag * 0.01);
    const double planeTol = std::max(mergeTol * 10.0, bboxDiag * 1.0e-3);
    const double fitTol = std::max(mergeTol * 10.0, bboxDiag * 2.0e-3);

    for (const auto& loop : loops) {
        if (loop.size() < 6) {
            continue;
        }
        std::vector<QVector3D> loopPoints;
        loopPoints.reserve(loop.size());
        for (int index : loop) {
            if (index >= 0 && index < static_cast<int>(vertices.size())) {
                loopPoints.push_back(vertices[static_cast<std::size_t>(index)]);
            }
        }
        QVector3D centerPoint;
        double radiusValue = std::numeric_limits<double>::quiet_NaN();
        double maxPlaneDist = std::numeric_limits<double>::infinity();
        double rmsResidual = std::numeric_limits<double>::infinity();
        double coverageRatio = 0.0;
        if (!fitCircleToLoop(loopPoints, centerPoint, radiusValue, maxPlaneDist, rmsResidual, coverageRatio)) {
            continue;
        }
        if (radiusValue < minRadius || maxPlaneDist > planeTol || rmsResidual > fitTol || coverageRatio < 0.80) {
            continue;
        }
        centers.push_back(centerPoint);
    }

    return uniqueRowsTol(centers, mergeTol);
}

std::vector<QVector3D> StlAnchorService::computeFaceNormals(const std::vector<QVector3D>& vertices,
                                                            const std::vector<std::array<int, 3>>& faces) {
    std::vector<QVector3D> normals;
    normals.reserve(faces.size());
    for (const auto& face : faces) {
        if (face[0] < 0 || face[1] < 0 || face[2] < 0
            || face[0] >= static_cast<int>(vertices.size())
            || face[1] >= static_cast<int>(vertices.size())
            || face[2] >= static_cast<int>(vertices.size())) {
            normals.push_back(QVector3D(0.0f, 0.0f, 0.0f));
            continue;
        }
        const QVector3D p1 = vertices[static_cast<std::size_t>(face[0])];
        const QVector3D p2 = vertices[static_cast<std::size_t>(face[1])];
        const QVector3D p3 = vertices[static_cast<std::size_t>(face[2])];
        QVector3D normal = QVector3D::crossProduct(p2 - p1, p3 - p1);
        if (normal.lengthSquared() > 1.0e-20f) {
            normal.normalize();
        }
        normals.push_back(normal);
    }
    return normals;
}

std::vector<std::vector<int>> StlAnchorService::buildBoundaryLoops(const std::vector<std::array<int, 2>>& boundaryEdges) {
    std::vector<std::vector<int>> loops;
    std::vector<std::array<int, 2>> edgePool = boundaryEdges;
    while (!edgePool.empty()) {
        const std::array<int, 2> currentEdge = edgePool.front();
        edgePool.erase(edgePool.begin());
        std::vector<int> loop = {currentEdge[0], currentEdge[1]};
        int currentVertex = currentEdge[1];
        const int startVertex = currentEdge[0];
        bool closed = false;
        while (true) {
            auto it = std::find_if(edgePool.begin(), edgePool.end(), [&](const std::array<int, 2>& edge) {
                return edge[0] == currentVertex || edge[1] == currentVertex;
            });
            if (it == edgePool.end()) {
                break;
            }
            const std::array<int, 2> nextEdge = *it;
            edgePool.erase(it);
            const int nextVertex = nextEdge[0] == currentVertex ? nextEdge[1] : nextEdge[0];
            if (nextVertex == startVertex) {
                closed = true;
                break;
            }
            if (std::find(loop.begin(), loop.end(), nextVertex) != loop.end()) {
                break;
            }
            loop.push_back(nextVertex);
            currentVertex = nextVertex;
        }
        if (closed) {
            loops.push_back(loop);
        }
    }
    return loops;
}

bool StlAnchorService::fitCircleToLoop(const std::vector<QVector3D>& points,
                                       QVector3D& centerPoint,
                                       double& radiusValue,
                                       double& maxPlaneDist,
                                       double& rmsResidual,
                                       double& coverageRatio) {
    centerPoint = QVector3D(std::numeric_limits<float>::quiet_NaN(),
                            std::numeric_limits<float>::quiet_NaN(),
                            std::numeric_limits<float>::quiet_NaN());
    radiusValue = std::numeric_limits<double>::quiet_NaN();
    maxPlaneDist = std::numeric_limits<double>::infinity();
    rmsResidual = std::numeric_limits<double>::infinity();
    coverageRatio = 0.0;
    if (points.size() < 3) {
        return false;
    }

    QVector3D centroid(0.0f, 0.0f, 0.0f);
    for (const QVector3D& point : points) {
        centroid += point;
    }
    centroid /= static_cast<float>(points.size());

    QVector3D normal(0.0f, 0.0f, 0.0f);
    for (std::size_t idx = 1; idx + 1 < points.size(); ++idx) {
        normal += QVector3D::crossProduct(points[idx] - points[0], points[idx + 1] - points[0]);
    }
    if (normal.lengthSquared() <= 1.0e-16f) {
        return false;
    }
    normal.normalize();

    QVector3D tangent = QVector3D::crossProduct(normal, std::abs(normal.z()) > 0.9f ? QVector3D(1.0f, 0.0f, 0.0f)
                                                                                     : QVector3D(0.0f, 0.0f, 1.0f));
    if (tangent.lengthSquared() <= 1.0e-16f) {
        return false;
    }
    tangent.normalize();
    QVector3D bitangent = QVector3D::crossProduct(normal, tangent).normalized();

    std::vector<QVector2D> planeCoords;
    planeCoords.reserve(points.size());
    maxPlaneDist = 0.0;
    for (const QVector3D& point : points) {
        const QVector3D relative = point - centroid;
        planeCoords.emplace_back(QVector2D(QVector3D::dotProduct(relative, tangent),
                                           QVector3D::dotProduct(relative, bitangent)));
        maxPlaneDist = std::max(maxPlaneDist, static_cast<double>(std::abs(QVector3D::dotProduct(relative, normal))));
    }

    double sxx = 0.0;
    double syy = 0.0;
    double sxy = 0.0;
    double sx = 0.0;
    double sy = 0.0;
    double bx = 0.0;
    double by = 0.0;
    double bc = 0.0;
    for (const QVector2D& p : planeCoords) {
        const double x = p.x();
        const double y = p.y();
        const double b = x * x + y * y;
        sxx += 2.0 * x * 2.0 * x;
        syy += 2.0 * y * 2.0 * y;
        sxy += 4.0 * x * y;
        sx += 2.0 * x;
        sy += 2.0 * y;
        bx += 2.0 * x * b;
        by += 2.0 * y * b;
        bc += b;
    }

    const double n = static_cast<double>(planeCoords.size());
    const double det =
        sxx * (syy * n - sy * sy)
        - sxy * (sxy * n - sy * sx)
        + sx * (sxy * sy - syy * sx);
    if (std::abs(det) <= 1.0e-12) {
        return false;
    }

    const double detX =
        bx * (syy * n - sy * sy)
        - sxy * (by * n - sy * bc)
        + sx * (by * sy - syy * bc);
    const double detY =
        sxx * (by * n - sy * bc)
        - bx * (sxy * n - sy * sx)
        + sx * (sxy * bc - by * sx);
    const double detC =
        sxx * (syy * bc - by * sy)
        - sxy * (sxy * bc - by * sx)
        + bx * (sxy * sy - syy * sx);

    const double cx = detX / det;
    const double cy = detY / det;
    const double c = detC / det;
    const double radiusSq = c + cx * cx + cy * cy;
    if (radiusSq <= 0.0) {
        return false;
    }

    radiusValue = std::sqrt(radiusSq);
    rmsResidual = 0.0;
    std::vector<double> angles;
    angles.reserve(planeCoords.size());
    for (const QVector2D& p : planeCoords) {
        const double dx = p.x() - cx;
        const double dy = p.y() - cy;
        const double radius = std::sqrt(dx * dx + dy * dy);
        const double error = radius - radiusValue;
        rmsResidual += error * error;
        angles.push_back(std::atan2(dy, dx));
    }
    rmsResidual = std::sqrt(rmsResidual / static_cast<double>(planeCoords.size()));

    std::sort(angles.begin(), angles.end());
    if (angles.size() >= 2) {
        double maxGap = 0.0;
        for (std::size_t idx = 0; idx + 1 < angles.size(); ++idx) {
            maxGap = std::max(maxGap, angles[idx + 1] - angles[idx]);
        }
        maxGap = std::max(maxGap, angles.front() + 2.0 * 3.14159265358979323846 - angles.back());
        coverageRatio = std::max(0.0, 1.0 - maxGap / (2.0 * 3.14159265358979323846));
    }

    centerPoint = centroid + tangent * static_cast<float>(cx) + bitangent * static_cast<float>(cy);
    return true;
}

std::vector<int> StlAnchorService::collectExtremePointIndices(const std::vector<QVector3D>& points) {
    std::vector<int> indices;
    if (points.empty()) {
        return indices;
    }

    const std::vector<QVector3D> directions = {
        {1.0f, 0.0f, 0.0f}, {-1.0f, 0.0f, 0.0f},
        {0.0f, 1.0f, 0.0f}, {0.0f, -1.0f, 0.0f},
        {0.0f, 0.0f, 1.0f}, {0.0f, 0.0f, -1.0f},
        {1.0f, 1.0f, 1.0f}, {1.0f, 1.0f, -1.0f},
        {1.0f, -1.0f, 1.0f}, {-1.0f, 1.0f, 1.0f},
        {-1.0f, -1.0f, 1.0f}, {-1.0f, 1.0f, -1.0f},
        {1.0f, -1.0f, -1.0f}, {-1.0f, -1.0f, -1.0f}
    };

    for (const QVector3D& directionValue : directions) {
        const QVector3D direction = directionValue.normalized();
        int bestIndex = 0;
        double bestScore = -std::numeric_limits<double>::infinity();
        for (int idx = 0; idx < static_cast<int>(points.size()); ++idx) {
            const double score = QVector3D::dotProduct(points[static_cast<std::size_t>(idx)], direction);
            if (score > bestScore) {
                bestScore = score;
                bestIndex = idx;
            }
        }
        if (std::find(indices.begin(), indices.end(), bestIndex) == indices.end()) {
            indices.push_back(bestIndex);
        }
    }

    return indices;
}

std::vector<int> StlAnchorService::farthestPointSample(const std::vector<QVector3D>& points,
                                                       int targetCount,
                                                       const std::vector<int>& seedIndices) {
    std::vector<int> indices;
    if (points.empty()) {
        return indices;
    }

    const int count = std::min(targetCount, static_cast<int>(points.size()));
    indices = seedIndices;
    indices.erase(std::remove_if(indices.begin(), indices.end(), [&](int idx) {
        return idx < 0 || idx >= static_cast<int>(points.size());
    }), indices.end());
    std::sort(indices.begin(), indices.end());
    indices.erase(std::unique(indices.begin(), indices.end()), indices.end());

    if (indices.empty()) {
        indices.push_back(0);
    }

    std::vector<double> minDistSq(points.size(), std::numeric_limits<double>::infinity());
    for (int seedIndex : indices) {
        for (int idx = 0; idx < static_cast<int>(points.size()); ++idx) {
            minDistSq[static_cast<std::size_t>(idx)] =
                std::min(minDistSq[static_cast<std::size_t>(idx)],
                         distanceSquared(points[static_cast<std::size_t>(idx)],
                                         points[static_cast<std::size_t>(seedIndex)]));
        }
    }

    while (static_cast<int>(indices.size()) < count) {
        int nextIndex = -1;
        double bestDist = -1.0;
        for (int idx = 0; idx < static_cast<int>(points.size()); ++idx) {
            if (std::find(indices.begin(), indices.end(), idx) != indices.end()) {
                continue;
            }
            if (minDistSq[static_cast<std::size_t>(idx)] > bestDist) {
                bestDist = minDistSq[static_cast<std::size_t>(idx)];
                nextIndex = idx;
            }
        }
        if (nextIndex < 0) {
            break;
        }
        indices.push_back(nextIndex);
        for (int idx = 0; idx < static_cast<int>(points.size()); ++idx) {
            minDistSq[static_cast<std::size_t>(idx)] =
                std::min(minDistSq[static_cast<std::size_t>(idx)],
                         distanceSquared(points[static_cast<std::size_t>(idx)],
                                         points[static_cast<std::size_t>(nextIndex)]));
        }
    }

    return indices;
}

} // namespace gt::model
