#pragma once

#include <QVector2D>
#include <QVector3D>
#include <array>
#include <vector>

namespace gt::model {

struct StlImportData {
    std::vector<QVector3D> meshVertices;
    std::vector<std::array<int, 3>> meshFaces;
    std::vector<QVector3D> candidatePoints;
    std::vector<bool> selectedMask;
};

class StlAnchorService {
public:
    struct Options {
        int maxCandidateCount = 120;
        int defaultSelectedCount = 16;
        bool includeEdgeMidpoints = true;
        bool includeFaceCenters = true;
        bool includeCircleCenters = true;
    };

    static StlImportData prepareImportData(const std::vector<QVector3D>& vertices,
                                           const std::vector<std::array<int, 3>>& faces,
                                           const Options& options = Options{});
    static std::vector<bool> buildAutoSelection(const std::vector<QVector3D>& candidatePoints,
                                                int defaultSelectedCount);

private:
    static std::vector<QVector3D> uniqueRowsTol(const std::vector<QVector3D>& points, double tol);
    static std::vector<QVector3D> appendUniqueRowsTol(const std::vector<QVector3D>& points,
                                                      const std::vector<QVector3D>& newPoints,
                                                      double tol);
    static std::vector<QVector3D> detectFeatureEdgeMidpoints(const std::vector<QVector3D>& vertices,
                                                             const std::vector<std::array<int, 3>>& faces,
                                                             double bboxDiag,
                                                             double mergeTol);
    static std::vector<QVector3D> detectPlanarPatchCenters(const std::vector<QVector3D>& vertices,
                                                           const std::vector<std::array<int, 3>>& faces,
                                                           double bboxDiag,
                                                           double mergeTol);
    static std::vector<QVector3D> detectCircleCenters(const std::vector<QVector3D>& vertices,
                                                      const std::vector<std::array<int, 3>>& faces,
                                                      double bboxDiag,
                                                      double mergeTol);
    static std::vector<QVector3D> computeFaceNormals(const std::vector<QVector3D>& vertices,
                                                     const std::vector<std::array<int, 3>>& faces);
    static std::vector<std::vector<int>> buildBoundaryLoops(const std::vector<std::array<int, 2>>& boundaryEdges);
    static bool fitCircleToLoop(const std::vector<QVector3D>& points,
                                QVector3D& centerPoint,
                                double& radiusValue,
                                double& maxPlaneDist,
                                double& rmsResidual,
                                double& coverageRatio);
    static std::vector<int> collectExtremePointIndices(const std::vector<QVector3D>& points);
    static std::vector<int> farthestPointSample(const std::vector<QVector3D>& points,
                                                int targetCount,
                                                const std::vector<int>& seedIndices);
};

} // namespace gt::model
