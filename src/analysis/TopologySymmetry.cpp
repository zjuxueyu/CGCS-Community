#include "analysis/TopologySymmetry.h"

#include <Eigen/Eigenvalues>
#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>
#include <memory>
#include <set>
#include <unordered_map>
#include <unordered_set>

namespace {

using gt::analysis::TopologySymmetryGroup;
using gt::analysis::TopologySymmetryMode;
using gt::analysis::TopologySymmetryPoint;
using gt::math::Vector3;
using Matrix3 = Eigen::Matrix3d;

constexpr int kMaxAxisOrder = 12;
constexpr int kMaxGroupOrder = 480;
constexpr std::size_t kMaxCandidatePairs = 20000;

// Points hashed on a grid of cell size >= tolerance, so a match lies in the 27 neighbours.
class PointLookup {
public:
    PointLookup(const std::vector<TopologySymmetryPoint>& points, double tolerance)
        : points_(points)
        , tolerance_(tolerance)
        , cell_(std::max(tolerance, 1.0e-12) * 2.0) {
        for (int i = 0; i < static_cast<int>(points.size()); ++i) {
            cells_[key(cellOf(points[static_cast<std::size_t>(i)].position))].push_back(i);
        }
    }

    int find(const Vector3& position, int label) const {
        const Eigen::Vector3i base = cellOf(position);
        int best = -1;
        double bestDistance = tolerance_;
        for (int dx = -1; dx <= 1; ++dx) {
            for (int dy = -1; dy <= 1; ++dy) {
                for (int dz = -1; dz <= 1; ++dz) {
                    const auto it = cells_.find(key(base + Eigen::Vector3i(dx, dy, dz)));
                    if (it == cells_.end()) {
                        continue;
                    }
                    for (int index : it->second) {
                        const auto& point = points_[static_cast<std::size_t>(index)];
                        const double distance = (point.position - position).norm();
                        if (point.label == label && distance <= bestDistance) {
                            bestDistance = distance;
                            best = index;
                        }
                    }
                }
            }
        }
        return best;
    }

private:
    Eigen::Vector3i cellOf(const Vector3& position) const {
        return Eigen::Vector3i(static_cast<int>(std::floor(position(0) / cell_)),
                               static_cast<int>(std::floor(position(1) / cell_)),
                               static_cast<int>(std::floor(position(2) / cell_)));
    }

    static long long key(const Eigen::Vector3i& cell) {
        constexpr long long span = 2097152;  // 2^21 per axis
        return ((static_cast<long long>(cell(0)) + span / 2) * span + (static_cast<long long>(cell(1)) + span / 2)) * span
               + (static_cast<long long>(cell(2)) + span / 2);
    }

    const std::vector<TopologySymmetryPoint>& points_;
    double tolerance_;
    double cell_;
    std::unordered_map<long long, std::vector<int>> cells_;
};

struct Element {
    std::vector<int> permutation;
    int determinant = 1;
    int axisOrder = 1;
    Matrix3 transform = Matrix3::Identity();
};

std::uint64_t edgeKey(int first, int second, int label) {
    const auto [low, high] = std::minmax(first, second);
    return (static_cast<std::uint64_t>(static_cast<std::uint32_t>(label)) << 42)
           | (static_cast<std::uint64_t>(static_cast<std::uint32_t>(low)) << 21) | static_cast<std::uint32_t>(high);
}

class SymmetrySearch {
public:
    SymmetrySearch(const std::vector<TopologySymmetryPoint>& points,
                   double relativeTolerance,
                   const std::vector<gt::analysis::TopologySymmetryEdge>& edges)
        : points_(points)
        , edges_(edges) {
        for (const auto& edge : edges_) {
            edgeKeys_.insert(edgeKey(edge.first, edge.second, edge.label));
        }
        centroid_ = Vector3::Zero();
        for (const auto& point : points_) {
            centroid_ += point.position;
        }
        centroid_ /= static_cast<double>(std::max<std::size_t>(1, points_.size()));
        double radius = 0.0;
        for (const auto& point : points_) {
            radius = std::max(radius, (point.position - centroid_).norm());
        }
        radius_ = radius;
        tolerance_ = std::max(relativeTolerance, 1.0e-12) * std::max(radius, 1.0e-12);
        lookup_ = std::make_unique<PointLookup>(points_, tolerance_);
    }

    bool degenerate() const {
        return points_.size() < 2 || radius_ <= 1.0e-12;
    }

    // Permutation induced by x -> c + M (x - c), or empty when M is not a symmetry.
    std::vector<int> map(const Matrix3& transform) const {
        const int count = static_cast<int>(points_.size());
        std::vector<int> permutation(static_cast<std::size_t>(count), -1);
        std::vector<char> used(static_cast<std::size_t>(count), 0);
        std::unordered_map<int, int> bodyMap;
        std::unordered_map<int, int> bodyInverse;
        for (int i = 0; i < count; ++i) {
            const auto& point = points_[static_cast<std::size_t>(i)];
            const Vector3 image = centroid_ + transform * (point.position - centroid_);
            const int j = lookup_->find(image, point.label);
            if (j < 0 || used[static_cast<std::size_t>(j)]) {
                return {};
            }
            const int targetBody = points_[static_cast<std::size_t>(j)].bodyId;
            const auto [forward, insertedForward] = bodyMap.emplace(point.bodyId, targetBody);
            const auto [backward, insertedBackward] = bodyInverse.emplace(targetBody, point.bodyId);
            if (forward->second != targetBody || backward->second != point.bodyId) {
                return {};
            }
            used[static_cast<std::size_t>(j)] = 1;
            permutation[static_cast<std::size_t>(i)] = j;
        }
        for (const auto& edge : edges_) {
            const int first = permutation[static_cast<std::size_t>(edge.first)];
            const int second = permutation[static_cast<std::size_t>(edge.second)];
            if (!edgeKeys_.contains(edgeKey(first, second, edge.label))) {
                return {};
            }
        }
        return permutation;
    }

    std::vector<Vector3> axisCandidates() const {
        std::vector<Vector3> axes = basicDirections();
        const auto references = referencePoints();
        if (references.size() >= 2) {
            const int i0 = references[0];
            const int i1 = references[1];
            const auto same0 = sameRadius(i0);
            const auto same1 = sameRadius(i1);
            // Any rotation moves points perpendicular to its axis: two displacements fix it.
            std::size_t pairs = 0;
            for (int j : same0) {
                for (int k : same1) {
                    if (++pairs > kMaxCandidatePairs) {
                        break;
                    }
                    addUnique(axes, (position(i0) - position(j)).cross(position(i1) - position(k)));
                }
            }
            for (int i : {i0, i1}) {
                // Points on the axis, and the half-turn axes through midpoints of image pairs.
                addUnique(axes, position(i) - centroid_);
                for (int j : sameRadius(i)) {
                    addUnique(axes, 0.5 * (position(i) + position(j)) - centroid_);
                }
            }
        }
        return axes;
    }

    std::vector<Vector3> normalCandidates(const std::vector<Vector3>& axes) const {
        std::vector<Vector3> normals = basicDirections();
        for (const Vector3& axis : axes) {
            addUnique(normals, axis);
        }
        // A reflection maps each reference point onto a point at the same radius; the normal
        // is their difference. Three non-coplanar references cannot all lie on the plane.
        for (int i : referencePoints()) {
            for (int j : sameRadius(i)) {
                if (j != i) {
                    addUnique(normals, position(i) - position(j));
                }
            }
        }
        return normals;
    }

    double tolerance() const {
        return tolerance_;
    }

    const Vector3& centroid() const {
        return centroid_;
    }

private:
    Vector3 position(int index) const {
        return points_[static_cast<std::size_t>(index)].position;
    }

    std::vector<Vector3> basicDirections() const {
        std::vector<Vector3> directions;
        addUnique(directions, Vector3::UnitX());
        addUnique(directions, Vector3::UnitY());
        addUnique(directions, Vector3::UnitZ());
        Matrix3 covariance = Matrix3::Zero();
        for (const auto& point : points_) {
            const Vector3 d = point.position - centroid_;
            covariance += d * d.transpose();
        }
        Eigen::SelfAdjointEigenSolver<Matrix3> eigen(covariance);
        for (int c = 0; c < 3; ++c) {
            addUnique(directions, eigen.eigenvectors().col(c));
        }
        return directions;
    }

    static void addUnique(std::vector<Vector3>& directions, const Vector3& direction) {
        const double norm = direction.norm();
        if (!(norm > 1.0e-9)) {
            return;
        }
        const Vector3 unit = direction / norm;
        for (const Vector3& existing : directions) {
            if (std::abs(existing.dot(unit)) > 1.0 - 1.0e-9) {
                return;
            }
        }
        directions.push_back(unit);
    }

    std::vector<int> sameRadius(int index) const {
        const double radius = (position(index) - centroid_).norm();
        std::vector<int> same;
        for (int j = 0; j < static_cast<int>(points_.size()); ++j) {
            if (points_[static_cast<std::size_t>(j)].label == points_[static_cast<std::size_t>(index)].label
                && std::abs((position(j) - centroid_).norm() - radius) <= 2.0 * tolerance_) {
                same.push_back(j);
            }
        }
        return same;
    }

    // Up to three points away from the centroid, not collinear / coplanar with it, preferring
    // points with few others at the same radius (fewer candidate images).
    std::vector<int> referencePoints() const {
        std::vector<std::pair<std::size_t, int>> ranked;
        for (int i = 0; i < static_cast<int>(points_.size()); ++i) {
            if ((position(i) - centroid_).norm() > 10.0 * tolerance_) {
                ranked.push_back({sameRadius(i).size(), i});
            }
        }
        std::sort(ranked.begin(), ranked.end());
        std::vector<int> references;
        for (const auto& [count, i] : ranked) {
            const Vector3 d = position(i) - centroid_;
            if (references.size() == 1
                && d.normalized().cross((position(references[0]) - centroid_).normalized()).norm() < 1.0e-6) {
                continue;
            }
            if (references.size() == 2) {
                const Vector3 normal = (position(references[0]) - centroid_).cross(position(references[1]) - centroid_);
                if (std::abs(normal.normalized().dot(d.normalized())) < 1.0e-6) {
                    continue;
                }
            }
            references.push_back(i);
            if (references.size() == 3) {
                break;
            }
        }
        return references;
    }

    const std::vector<TopologySymmetryPoint>& points_;
    const std::vector<gt::analysis::TopologySymmetryEdge>& edges_;
    std::unordered_set<std::uint64_t> edgeKeys_;
    Vector3 centroid_ = Vector3::Zero();
    double radius_ = 0.0;
    double tolerance_ = 0.0;
    std::unique_ptr<PointLookup> lookup_;
};

std::vector<int> compose(const std::vector<int>& outer, const std::vector<int>& inner) {
    std::vector<int> result(inner.size());
    for (std::size_t i = 0; i < inner.size(); ++i) {
        result[i] = outer[static_cast<std::size_t>(inner[i])];
    }
    return result;
}

} // namespace

namespace gt::analysis {

TopologySymmetryMode topologySymmetryModeFromKey(const QString& key) {
    const QString normalized = key.trimmed().toLower();
    if (normalized == QStringLiteral("rotation")) {
        return TopologySymmetryMode::Rotation;
    }
    if (normalized == QStringLiteral("mirror")) {
        return TopologySymmetryMode::Mirror;
    }
    if (normalized == QStringLiteral("all")) {
        return TopologySymmetryMode::All;
    }
    return TopologySymmetryMode::None;
}

QString TopologySymmetryGroup::description() const {
    if (order() <= 1) {
        return QStringLiteral("none");
    }
    QString text = QStringLiteral("order %1: %2 rotations, %3 reflections").arg(order()).arg(rotationCount).arg(reflectionCount);
    if (maxAxisOrder >= 2) {
        text += QStringLiteral(", main axis C%1").arg(maxAxisOrder);
    }
    return text;
}

TopologySymmetryGroup detectTopologySymmetry(const std::vector<TopologySymmetryPoint>& points,
                                             TopologySymmetryMode mode,
                                             double relativeTolerance,
                                             const std::vector<TopologySymmetryEdge>& edges) {
    TopologySymmetryGroup group;
    std::vector<int> identity(points.size());
    for (std::size_t i = 0; i < points.size(); ++i) {
        identity[i] = static_cast<int>(i);
    }
    group.permutations.push_back(identity);
    group.transforms.push_back(Matrix3::Identity());
    if (mode == TopologySymmetryMode::None) {
        return group;
    }
    SymmetrySearch search(points, relativeTolerance, edges);
    if (search.degenerate()) {
        return group;
    }

    std::vector<Element> generators;
    std::vector<Element> rotations;
    std::vector<Vector3> symmetryAxes;
    for (const Vector3& axis : search.axisCandidates()) {
        for (int n = kMaxAxisOrder; n >= 2; --n) {
            const Matrix3 rotation = Eigen::AngleAxisd(2.0 * M_PI / n, axis).toRotationMatrix();
            std::vector<int> permutation = search.map(rotation);
            if (!permutation.empty()) {
                rotations.push_back({std::move(permutation), 1, n, rotation});
                symmetryAxes.push_back(axis);
                break;
            }
        }
    }
    if (mode == TopologySymmetryMode::Rotation || mode == TopologySymmetryMode::All) {
        generators = rotations;
    }
    if (mode == TopologySymmetryMode::Mirror || mode == TopologySymmetryMode::All) {
        for (const Vector3& normal : search.normalCandidates(symmetryAxes)) {
            const Matrix3 reflection = Matrix3::Identity() - 2.0 * normal * normal.transpose();
            std::vector<int> permutation = search.map(reflection);
            if (!permutation.empty()) {
                generators.push_back({std::move(permutation), -1, 1, reflection});
            }
        }
    }

    // Close the generators under composition.
    std::set<std::vector<int>> seen{identity};
    std::vector<Element> elements{{identity, 1, 1, Matrix3::Identity()}};
    std::deque<std::size_t> queue{0};
    while (!queue.empty() && static_cast<int>(elements.size()) < kMaxGroupOrder) {
        const Element current = elements[queue.front()];
        queue.pop_front();
        for (const Element& generator : generators) {
            Element product{compose(generator.permutation, current.permutation),
                            generator.determinant * current.determinant,
                            1,
                            generator.transform * current.transform};
            if (seen.insert(product.permutation).second) {
                elements.push_back(std::move(product));
                queue.push_back(elements.size() - 1);
            }
        }
    }
    // Mirror pairs generate rotations too: report the largest axis contained in the group.
    for (const Element& rotation : rotations) {
        if (seen.contains(rotation.permutation)) {
            group.maxAxisOrder = std::max(group.maxAxisOrder, rotation.axisOrder);
        }
    }
    group.permutations.clear();
    group.transforms.clear();
    group.centroid = search.centroid();
    for (const Element& element : elements) {
        group.permutations.push_back(element.permutation);
        group.transforms.push_back(element.transform);
        if (element.permutation == identity) {
            continue;
        }
        if (element.determinant > 0) {
            ++group.rotationCount;
        } else {
            ++group.reflectionCount;
        }
    }
    return group;
}

std::vector<Vector3> symmetrizedPositions(const std::vector<TopologySymmetryPoint>& points,
                                          const TopologySymmetryGroup& group) {
    std::vector<Vector3> positions;
    positions.reserve(points.size());
    for (std::size_t i = 0; i < points.size(); ++i) {
        // Average of the pre-images: c + 1/|G| sum_e M_e^T (p_{e(i)} - c).
        Vector3 sum = Vector3::Zero();
        for (std::size_t e = 0; e < group.permutations.size(); ++e) {
            const Vector3& image = points[static_cast<std::size_t>(group.permutations[e][i])].position;
            sum += group.transforms[e].transpose() * (image - group.centroid);
        }
        positions.push_back(group.centroid + sum / static_cast<double>(group.permutations.size()));
    }
    return positions;
}

} // namespace gt::analysis
