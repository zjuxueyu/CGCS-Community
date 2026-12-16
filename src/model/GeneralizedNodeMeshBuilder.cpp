#include "model/GeneralizedNodeMeshBuilder.h"

#include <QPointF>

#include <algorithm>
#include <cmath>
#include <limits>
#include <set>

namespace {

constexpr double kDirectionTolerance = 1.0e-12;

bool nearlySamePoint(const QVector3D& a, const QVector3D& b, double tol) {
    return static_cast<double>((a - b).length()) <= tol;
}

double geometryScale(const std::vector<QVector3D>& points) {
    if (points.empty()) {
        return 1.0;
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

    return std::max({1.0,
                     static_cast<double>(std::abs(maxPoint.x() - minPoint.x())),
                     static_cast<double>(std::abs(maxPoint.y() - minPoint.y())),
                     static_cast<double>(std::abs(maxPoint.z() - minPoint.z()))});
}

double geometryTolerance(const std::vector<QVector3D>& points) {
    return std::max(1.0e-6, geometryScale(points) * 1.0e-5);
}

std::vector<QVector3D> deduplicatePoints(const std::vector<QVector3D>& points, double tol) {
    std::vector<QVector3D> uniquePoints;
    uniquePoints.reserve(points.size());
    for (const QVector3D& point : points) {
        const auto it = std::find_if(uniquePoints.begin(),
                                     uniquePoints.end(),
                                     [&](const QVector3D& existing) {
                                         return nearlySamePoint(point, existing, tol);
                                     });
        if (it == uniquePoints.end()) {
            uniquePoints.push_back(point);
        }
    }
    return uniquePoints;
}

QVector3D averagePoint(const std::vector<QVector3D>& points) {
    if (points.empty()) {
        return QVector3D(0.0f, 0.0f, 0.0f);
    }

    QVector3D center(0.0f, 0.0f, 0.0f);
    for (const QVector3D& point : points) {
        center += point;
    }
    return center / static_cast<float>(points.size());
}

QVector3D chooseOrthogonalAxis(const QVector3D& normal) {
    if (std::abs(normal.x()) < 0.8f) {
        return QVector3D(1.0f, 0.0f, 0.0f);
    }
    if (std::abs(normal.y()) < 0.8f) {
        return QVector3D(0.0f, 1.0f, 0.0f);
    }
    return QVector3D(0.0f, 0.0f, 1.0f);
}

bool findLineDirection(const std::vector<QVector3D>& points,
                       double tol,
                       QVector3D* originOut,
                       QVector3D* directionOut) {
    if (points.size() < 2 || originOut == nullptr || directionOut == nullptr) {
        return false;
    }

    const QVector3D origin = points.front();
    for (std::size_t idx = 1; idx < points.size(); ++idx) {
        QVector3D direction = points[idx] - origin;
        if (static_cast<double>(direction.length()) <= tol) {
            continue;
        }
        direction.normalize();
        *originOut = origin;
        *directionOut = direction;
        return true;
    }
    return false;
}

bool pointsAreCollinear(const std::vector<QVector3D>& points,
                        const QVector3D& origin,
                        const QVector3D& direction,
                        double tol) {
    for (const QVector3D& point : points) {
        const QVector3D delta = point - origin;
        if (static_cast<double>(QVector3D::crossProduct(delta, direction).length()) > tol) {
            return false;
        }
    }
    return true;
}

bool findPlaneNormal(const std::vector<QVector3D>& points,
                     const QVector3D& origin,
                     const QVector3D& direction,
                     double tol,
                     QVector3D* normalOut) {
    if (normalOut == nullptr) {
        return false;
    }

    for (std::size_t idx = 1; idx < points.size(); ++idx) {
        const QVector3D candidate = points[idx] - origin;
        const QVector3D normal = QVector3D::crossProduct(direction, candidate);
        if (static_cast<double>(normal.length()) <= tol) {
            continue;
        }
        *normalOut = normal.normalized();
        return true;
    }
    return false;
}

bool pointsAreCoplanar(const std::vector<QVector3D>& points,
                       const QVector3D& origin,
                       const QVector3D& normal,
                       double tol) {
    for (const QVector3D& point : points) {
        const double signedDistance = static_cast<double>(QVector3D::dotProduct(point - origin, normal));
        if (std::abs(signedDistance) > tol) {
            return false;
        }
    }
    return true;
}

std::vector<int> sortAlongDirection(const std::vector<QVector3D>& points,
                                    const QVector3D& origin,
                                    const QVector3D& direction) {
    std::vector<int> indices;
    indices.reserve(points.size());
    for (int idx = 0; idx < static_cast<int>(points.size()); ++idx) {
        indices.push_back(idx);
    }

    std::sort(indices.begin(),
              indices.end(),
              [&](int lhs, int rhs) {
                  const double lhsProj = static_cast<double>(QVector3D::dotProduct(points[static_cast<std::size_t>(lhs)] - origin, direction));
                  const double rhsProj = static_cast<double>(QVector3D::dotProduct(points[static_cast<std::size_t>(rhs)] - origin, direction));
                  if (std::abs(lhsProj - rhsProj) > 1.0e-9) {
                      return lhsProj < rhsProj;
                  }
                  return lhs < rhs;
              });
    return indices;
}

struct ProjectedHullPoint {
    QPointF point;
    int index = 0;
};

double cross2D(const QPointF& a, const QPointF& b, const QPointF& c) {
    const QPointF ab = b - a;
    const QPointF ac = c - a;
    return ab.x() * ac.y() - ab.y() * ac.x();
}

std::vector<int> convexHull2DIndices(std::vector<ProjectedHullPoint> points, double tol) {
    if (points.size() <= 1) {
        std::vector<int> indices;
        indices.reserve(points.size());
        for (const auto& point : points) {
            indices.push_back(point.index);
        }
        return indices;
    }

    std::sort(points.begin(),
              points.end(),
              [tol](const ProjectedHullPoint& lhs, const ProjectedHullPoint& rhs) {
                  if (std::abs(lhs.point.x() - rhs.point.x()) > tol) {
                      return lhs.point.x() < rhs.point.x();
                  }
                  if (std::abs(lhs.point.y() - rhs.point.y()) > tol) {
                      return lhs.point.y() < rhs.point.y();
                  }
                  return lhs.index < rhs.index;
              });

    std::vector<ProjectedHullPoint> uniquePoints;
    uniquePoints.reserve(points.size());
    for (const auto& point : points) {
        if (uniquePoints.empty()) {
            uniquePoints.push_back(point);
            continue;
        }

        const QPointF delta = point.point - uniquePoints.back().point;
        if (std::hypot(delta.x(), delta.y()) > tol) {
            uniquePoints.push_back(point);
        }
    }

    if (uniquePoints.size() <= 2) {
        std::vector<int> indices;
        indices.reserve(uniquePoints.size());
        for (const auto& point : uniquePoints) {
            indices.push_back(point.index);
        }
        return indices;
    }

    std::vector<ProjectedHullPoint> hull;
    hull.reserve(uniquePoints.size() * 2);

    for (const auto& point : uniquePoints) {
        while (hull.size() >= 2
               && cross2D(hull[hull.size() - 2].point, hull.back().point, point.point) <= tol) {
            hull.pop_back();
        }
        hull.push_back(point);
    }

    const std::size_t lowerSize = hull.size();
    for (std::size_t idx = uniquePoints.size(); idx-- > 0;) {
        const auto& point = uniquePoints[idx];
        while (hull.size() > lowerSize
               && cross2D(hull[hull.size() - 2].point, hull.back().point, point.point) <= tol) {
            hull.pop_back();
        }
        hull.push_back(point);
    }

    if (!hull.empty()) {
        hull.pop_back();
    }

    std::vector<int> indices;
    indices.reserve(hull.size());
    for (const auto& point : hull) {
        indices.push_back(point.index);
    }
    return indices;
}

std::vector<int> buildPlanarHullOrder(const std::vector<QVector3D>& points,
                                      const std::vector<int>& pointIndices,
                                      const QVector3D& planeNormal,
                                      double tol) {
    if (pointIndices.size() <= 2) {
        return pointIndices;
    }

    const QVector3D origin = points[static_cast<std::size_t>(pointIndices.front())];
    QVector3D axisU;
    for (std::size_t idx = 1; idx < pointIndices.size(); ++idx) {
        axisU = points[static_cast<std::size_t>(pointIndices[idx])] - origin;
        axisU -= planeNormal * QVector3D::dotProduct(axisU, planeNormal);
        if (static_cast<double>(axisU.length()) > tol) {
            break;
        }
    }

    if (static_cast<double>(axisU.length()) <= tol) {
        axisU = QVector3D::crossProduct(planeNormal, chooseOrthogonalAxis(planeNormal));
    }
    if (static_cast<double>(axisU.length()) <= tol) {
        return pointIndices;
    }
    axisU.normalize();
    QVector3D axisV = QVector3D::crossProduct(planeNormal, axisU);
    if (static_cast<double>(axisV.length()) <= tol) {
        return pointIndices;
    }
    axisV.normalize();

    std::vector<ProjectedHullPoint> projectedPoints;
    projectedPoints.reserve(pointIndices.size());
    for (int pointIndex : pointIndices) {
        const QVector3D delta = points[static_cast<std::size_t>(pointIndex)] - origin;
        projectedPoints.push_back(ProjectedHullPoint{
            QPointF(static_cast<double>(QVector3D::dotProduct(delta, axisU)),
                    static_cast<double>(QVector3D::dotProduct(delta, axisV))),
            pointIndex
        });
    }

    return convexHull2DIndices(std::move(projectedPoints), tol);
}

bool isTriangleDegenerate(const std::vector<QVector3D>& points,
                          const std::array<int, 3>& face,
                          double tol) {
    const QVector3D& a = points[static_cast<std::size_t>(face[0])];
    const QVector3D& b = points[static_cast<std::size_t>(face[1])];
    const QVector3D& c = points[static_cast<std::size_t>(face[2])];
    return static_cast<double>(QVector3D::crossProduct(b - a, c - a).length()) <= tol;
}

} // namespace

namespace gt::model {

bool buildFallbackMeshFromSubnodes(const GeneralizedNode& node,
                                   std::vector<QVector3D>* verticesOut,
                                   std::vector<std::array<int, 3>>* facesOut) {
    if (verticesOut == nullptr || facesOut == nullptr) {
        return false;
    }

    std::vector<QVector3D> points;
    points.reserve(node.subnodes.size());
    for (const auto& subnode : node.subnodes) {
        points.push_back(QVector3D(static_cast<float>(subnode.preciseLocalCoord(0)),
                                   static_cast<float>(subnode.preciseLocalCoord(1)),
                                   static_cast<float>(subnode.preciseLocalCoord(2))));
    }

    const double tol = geometryTolerance(points);
    points = deduplicatePoints(points, tol);
    verticesOut->clear();
    facesOut->clear();
    if (points.size() < 3) {
        return false;
    }

    *verticesOut = points;
    if (points.size() == 3) {
        facesOut->push_back({0, 1, 2});
        return !isTriangleDegenerate(*verticesOut, facesOut->front(), tol);
    }

    QVector3D origin;
    QVector3D lineDirection;
    if (!findLineDirection(points, tol, &origin, &lineDirection)) {
        verticesOut->clear();
        return false;
    }

    if (pointsAreCollinear(points, origin, lineDirection, tol)) {
        facesOut->clear();
        return false;
    }

    QVector3D planeNormal;
    const bool hasPlaneNormal = findPlaneNormal(points, origin, lineDirection, tol, &planeNormal);
    if (!hasPlaneNormal) {
        verticesOut->clear();
        return false;
    }

    if (pointsAreCoplanar(points, origin, planeNormal, tol * 2.0)) {
        std::vector<int> allIndices;
        allIndices.reserve(points.size());
        for (int idx = 0; idx < static_cast<int>(points.size()); ++idx) {
            allIndices.push_back(idx);
        }

        const std::vector<int> hullOrder = buildPlanarHullOrder(points, allIndices, planeNormal, tol);
        if (hullOrder.size() < 3) {
            facesOut->clear();
            return false;
        }
        for (std::size_t idx = 1; idx + 1 < hullOrder.size(); ++idx) {
            const std::array<int, 3> face = {hullOrder[0], hullOrder[idx], hullOrder[idx + 1]};
            if (!isTriangleDegenerate(points, face, tol)) {
                facesOut->push_back(face);
            }
        }
        return !facesOut->empty();
    }

    struct HullPlane {
        QVector3D normal = QVector3D(0.0f, 0.0f, 1.0f);
        double offset = 0.0;
        std::vector<int> pointIndices;
    };

    const QVector3D centroid = averagePoint(points);
    std::vector<HullPlane> planes;
    for (int i = 0; i < static_cast<int>(points.size()) - 2; ++i) {
        for (int j = i + 1; j < static_cast<int>(points.size()) - 1; ++j) {
            for (int k = j + 1; k < static_cast<int>(points.size()); ++k) {
                QVector3D normal = QVector3D::crossProduct(points[static_cast<std::size_t>(j)] - points[static_cast<std::size_t>(i)],
                                                           points[static_cast<std::size_t>(k)] - points[static_cast<std::size_t>(i)]);
                if (static_cast<double>(normal.length()) <= tol) {
                    continue;
                }
                normal.normalize();
                double offset = -static_cast<double>(QVector3D::dotProduct(normal, points[static_cast<std::size_t>(i)]));

                double minSignedDistance = std::numeric_limits<double>::infinity();
                double maxSignedDistance = -std::numeric_limits<double>::infinity();
                for (const QVector3D& point : points) {
                    const double signedDistance = static_cast<double>(QVector3D::dotProduct(normal, point)) + offset;
                    minSignedDistance = std::min(minSignedDistance, signedDistance);
                    maxSignedDistance = std::max(maxSignedDistance, signedDistance);
                }

                if (maxSignedDistance > tol && minSignedDistance < -tol) {
                    continue;
                }
                if (maxSignedDistance > tol) {
                    normal = -normal;
                    offset = -offset;
                }
                if (static_cast<double>(QVector3D::dotProduct(normal, centroid)) + offset > tol) {
                    normal = -normal;
                    offset = -offset;
                }

                std::vector<int> pointIndices;
                pointIndices.reserve(points.size());
                for (int pointIdx = 0; pointIdx < static_cast<int>(points.size()); ++pointIdx) {
                    const double signedDistance = static_cast<double>(QVector3D::dotProduct(
                                                     normal,
                                                     points[static_cast<std::size_t>(pointIdx)]))
                                                 + offset;
                    if (std::abs(signedDistance) <= tol * 2.0) {
                        pointIndices.push_back(pointIdx);
                    }
                }
                if (pointIndices.size() < 3) {
                    continue;
                }

                std::sort(pointIndices.begin(), pointIndices.end());
                pointIndices.erase(std::unique(pointIndices.begin(), pointIndices.end()), pointIndices.end());

                bool merged = false;
                for (auto& plane : planes) {
                    const double alignment = static_cast<double>(QVector3D::dotProduct(plane.normal, normal));
                    if (alignment < 1.0 - 1.0e-4 || std::abs(plane.offset - offset) > tol * 4.0) {
                        continue;
                    }
                    plane.pointIndices.insert(plane.pointIndices.end(), pointIndices.begin(), pointIndices.end());
                    std::sort(plane.pointIndices.begin(), plane.pointIndices.end());
                    plane.pointIndices.erase(std::unique(plane.pointIndices.begin(), plane.pointIndices.end()),
                                             plane.pointIndices.end());
                    merged = true;
                    break;
                }

                if (!merged) {
                    planes.push_back(HullPlane{normal, offset, std::move(pointIndices)});
                }
            }
        }
    }

    std::set<std::array<int, 3>> uniqueFaces;
    for (const auto& plane : planes) {
        const std::vector<int> hullOrder = buildPlanarHullOrder(points, plane.pointIndices, plane.normal, tol);
        if (hullOrder.size() < 3) {
            continue;
        }

        for (std::size_t idx = 1; idx + 1 < hullOrder.size(); ++idx) {
            std::array<int, 3> face = {hullOrder[0], hullOrder[idx], hullOrder[idx + 1]};
            if (isTriangleDegenerate(points, face, tol)) {
                continue;
            }
            std::array<int, 3> sortedFace = face;
            std::sort(sortedFace.begin(), sortedFace.end());
            uniqueFaces.insert(sortedFace);
        }
    }

    facesOut->reserve(uniqueFaces.size());
    for (const auto& face : uniqueFaces) {
        facesOut->push_back(face);
    }
    return !facesOut->empty();
}

} // namespace gt::model
