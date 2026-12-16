#include "analysis/TopologyGroundStructure.h"

#include <Eigen/Eigenvalues>

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <unordered_map>

namespace {

using gt::analysis::TopologyGroundStructure;
using gt::math::Matrix;
using gt::math::Vector;
using gt::math::Vector3;

bool isSingleNodeKind(const QString& kind) {
    return kind.trimmed().compare(QStringLiteral("Single node"), Qt::CaseInsensitive) == 0;
}

Eigen::Matrix3d skew(const Vector3& v) {
    Eigen::Matrix3d m;
    m << 0.0, -v(2), v(1),
        v(2), 0.0, -v(0),
        -v(1), v(0), 0.0;
    return m;
}

// Subspaces come from symmetric Gram matrices: with EIGEN_USE_MKL_ALL the rectangular SVDs
// dispatch to LAPACKE gesvd, whose Eigen 3.4 binding corrupts memory for some full/thin U/V
// shapes. Squared singular values are compared against the squared relative tolerance.
struct GramSpectrum {
    Vector values;   // ascending
    Matrix vectors;
    double cutoff = 0.0;
};

GramSpectrum gramSpectrum(const Matrix& gram, double relativeTolerance) {
    Eigen::SelfAdjointEigenSolver<Matrix> eigen(0.5 * (gram + gram.transpose()));
    if (eigen.info() != Eigen::Success) {
        throw std::runtime_error("Subspace eigenvalue solve failed.");
    }
    GramSpectrum spectrum;
    spectrum.values = eigen.eigenvalues();
    spectrum.vectors = eigen.eigenvectors();
    const double largest = spectrum.values.size() > 0 ? spectrum.values(spectrum.values.size() - 1) : 0.0;
    // Gram eigenvalues carry round-off of order eps * largest.
    const double squaredTolerance = std::max(relativeTolerance * relativeTolerance, 64.0 * std::numeric_limits<double>::epsilon());
    spectrum.cutoff = squaredTolerance * std::max(1.0, largest);
    return spectrum;
}

// Orthonormal basis of the null space of `rows` (r x n).
Matrix nullSpace(const Matrix& rows, int n, double relativeTolerance) {
    if (n <= 0) {
        return Matrix::Zero(0, 0);
    }
    if (rows.rows() == 0) {
        return Matrix::Identity(n, n);
    }
    const GramSpectrum spectrum = gramSpectrum(rows.transpose() * rows, relativeTolerance);
    int nullity = 0;
    while (nullity < n && spectrum.values(nullity) <= spectrum.cutoff) {
        ++nullity;
    }
    return spectrum.vectors.leftCols(nullity);
}

// Orthonormal basis of the column span of `columns`.
Matrix columnSpan(const Matrix& columns, double relativeTolerance) {
    if (columns.cols() == 0 || columns.rows() == 0) {
        return Matrix::Zero(columns.rows(), 0);
    }
    const GramSpectrum spectrum = gramSpectrum(columns.transpose() * columns, relativeTolerance);
    std::vector<Vector> basis;
    for (int i = static_cast<int>(spectrum.values.size()) - 1; i >= 0; --i) {
        if (spectrum.values(i) <= spectrum.cutoff) {
            break;
        }
        basis.push_back(columns * spectrum.vectors.col(i) / std::sqrt(spectrum.values(i)));
    }
    Matrix span(columns.rows(), static_cast<int>(basis.size()));
    for (int c = 0; c < span.cols(); ++c) {
        span.col(c) = basis[static_cast<std::size_t>(c)];
    }
    // Re-orthonormalize against round-off (modified Gram-Schmidt; the basis is nearly orthonormal).
    for (int c = 0; c < span.cols(); ++c) {
        for (int p = 0; p < c; ++p) {
            span.col(c) -= span.col(p).dot(span.col(c)) * span.col(p);
        }
        span.col(c).normalize();
    }
    return span;
}

int matrixRank(const Matrix& matrix, double relativeTolerance) {
    if (matrix.rows() == 0 || matrix.cols() == 0) {
        return 0;
    }
    const Matrix gram = matrix.rows() < matrix.cols() ? Matrix(matrix * matrix.transpose())
                                                      : Matrix(matrix.transpose() * matrix);
    const GramSpectrum spectrum = gramSpectrum(gram, relativeTolerance);
    return static_cast<int>((spectrum.values.array() > spectrum.cutoff).count());
}

Vector localValues(const TopologyGroundStructure::Stencil& stencil, const Vector& full) {
    Vector local(stencil.size);
    for (int i = 0; i < stencil.size; ++i) {
        local(i) = full(stencil.dofs[static_cast<std::size_t>(i)]);
    }
    return local;
}

Matrix localRows(const TopologyGroundStructure::Stencil& stencil, const Matrix& full) {
    Matrix local(stencil.size, full.cols());
    for (int i = 0; i < stencil.size; ++i) {
        local.row(i) = full.row(stencil.dofs[static_cast<std::size_t>(i)]);
    }
    return local;
}

// Rigid motions allowed by the supports and spins of line-shaped bodies.
Matrix trivialMotionBasis(const TopologyGroundStructure& structure,
                          const Matrix& supportColumns,
                          double rankTolerance) {
    const int dofCount = structure.dofCount();
    Matrix rigid = structure.rigidMotions();
    if (supportColumns.cols() > 0) {
        const Matrix allowed = nullSpace(supportColumns.transpose() * rigid, static_cast<int>(rigid.cols()), 1.0e-9);
        rigid = rigid * allowed;
    }
    const Matrix invisible = structure.invisibleBodyMotions();
    Matrix combined(dofCount, rigid.cols() + invisible.cols());
    combined << rigid, invisible;
    return columnSpan(combined, rankTolerance);
}

Matrix supportColumnMatrix(const TopologyGroundStructure& structure) {
    const int supportCount = static_cast<int>(structure.supports().size());
    Matrix columns = Matrix::Zero(structure.dofCount(), supportCount);
    for (int c = 0; c < supportCount; ++c) {
        const auto stencil = structure.supportStencil(c);
        for (int i = 0; i < stencil.size; ++i) {
            columns(stencil.dofs[static_cast<std::size_t>(i)], c) = stencil.gradient[static_cast<std::size_t>(i)];
        }
    }
    return columns;
}

Matrix memberColumnMatrix(const TopologyGroundStructure& structure, const std::vector<int>& memberIndices) {
    Matrix columns = Matrix::Zero(structure.dofCount(), static_cast<int>(memberIndices.size()));
    for (int j = 0; j < static_cast<int>(memberIndices.size()); ++j) {
        const auto stencil = structure.memberStencil(memberIndices[static_cast<std::size_t>(j)]);
        for (int i = 0; i < stencil.size; ++i) {
            columns(stencil.dofs[static_cast<std::size_t>(i)], j) = stencil.gradient[static_cast<std::size_t>(i)];
        }
    }
    return columns;
}

} // namespace

namespace gt::analysis {

TopologyGroundStructure TopologyGroundStructure::build(const gt::model::GuiModel& baseModel,
                                                       bool includeSupports,
                                                       const std::unordered_map<int, Vector3>& positionOverrides) {
    for (const auto& beam : baseModel.beamElements()) {
        if (beam.enabled) {
            throw std::runtime_error(
                "Topology finding treats generalized nodes as rigid bodies; remove or disable beam elements first.");
        }
    }
    for (const auto& superElement : baseModel.superElements()) {
        if (superElement.enabled) {
            throw std::runtime_error(
                "Topology finding treats generalized nodes as rigid bodies; remove or disable super elements first.");
        }
    }

    TopologyGroundStructure structure;
    std::unordered_map<int, int> bodyForSubnode;
    for (const auto& node : baseModel.generalizedNodes()) {
        if (node.subnodes.empty()) {
            continue;
        }
        // Overridden (symmetrized) anchors keep the body description consistent with members.
        const auto position = [&positionOverrides](const gt::model::Subnode& subnode) {
            const auto it = positionOverrides.find(subnode.id);
            return it != positionOverrides.end() ? it->second : subnode.preciseLocalCoord;
        };
        Body body;
        body.nodeId = node.id;
        for (const auto& subnode : node.subnodes) {
            body.center += position(subnode);
        }
        body.center /= static_cast<double>(node.subnodes.size());
        double radius = 0.0;
        for (const auto& subnode : node.subnodes) {
            radius = std::max(radius, (position(subnode) - body.center).norm());
        }
        const bool pointBody = isSingleNodeKind(node.kind) || node.subnodes.size() == 1 || radius <= 1.0e-12;
        body.dofCount = pointBody ? 3 : 6;
        body.radius = pointBody ? 1.0 : radius;
        if (pointBody) {
            body.center = position(node.subnodes.front());
        }
        if (!pointBody) {
            // Shape of the whole body: subnodes plus mesh vertices.
            std::vector<Vector3> shape;
            for (const auto& subnode : node.subnodes) {
                shape.push_back(position(subnode));
            }
            for (const QVector3D& vertex : node.meshVertices) {
                shape.push_back(Vector3(vertex.x(), vertex.y(), vertex.z()));
            }
            Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
            for (const Vector3& point : shape) {
                covariance += (point - body.center) * (point - body.center).transpose();
            }
            Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eigen(covariance);
            body.axis = eigen.eigenvectors().col(2);
            double offAxis = 0.0;
            for (const Vector3& point : shape) {
                const Vector3 d = point - body.center;
                offAxis = std::max(offAxis, (d - d.dot(body.axis) * body.axis).norm());
            }
            body.lineShaped = offAxis <= 1.0e-6 * radius;
        }
        body.dofOffset = structure.dofCount_;
        structure.dofCount_ += body.dofCount;
        const int bodyIndex = static_cast<int>(structure.bodies_.size());
        for (const auto& subnode : node.subnodes) {
            bodyForSubnode[subnode.id] = bodyIndex;
        }
        structure.bodies_.push_back(body);
    }

    for (const auto& constraint : baseModel.constraints()) {
        if (!includeSupports) {
            break;
        }
        const QString type = constraint.type.trimmed().toLower();
        if (type != QStringLiteral("support")) {
            throw std::runtime_error(
                QStringLiteral("Topology finding supports only Support constraints; constraint %1 is of type %2.")
                    .arg(constraint.id)
                    .arg(constraint.type)
                    .toStdString());
        }
        // Same rule as the solver model: a support acts on its first subnode.
        if (constraint.subnodeIds.empty()) {
            continue;
        }
        const int subnodeId = constraint.subnodeIds.front();
        const auto bodyIt = bodyForSubnode.find(subnodeId);
        const gt::model::Subnode* subnode = baseModel.findSubnode(subnodeId);
        if (bodyIt == bodyForSubnode.end() || subnode == nullptr) {
            continue;
        }
        Body& body = structure.bodies_[static_cast<std::size_t>(bodyIt->second)];
        const auto overridden = positionOverrides.find(subnodeId);
        const Vector3 point = overridden != positionOverrides.end() ? overridden->second : subnode->preciseLocalCoord;
        for (int dof = 0; dof < 3; ++dof) {
            if (constraint.fixedTranslations[static_cast<std::size_t>(dof)]) {
                structure.supports_.push_back({bodyIt->second, subnodeId, dof, point});
                body.supported = true;
            }
        }
        if (body.dofCount == 6) {
            for (int dof = 0; dof < 3; ++dof) {
                if (constraint.fixedRotations[static_cast<std::size_t>(dof)]) {
                    structure.supports_.push_back({bodyIt->second, subnodeId, 3 + dof, point});
                    body.supported = true;
                }
            }
        }
    }
    return structure;
}

int TopologyGroundStructure::addMember(const Member& member) {
    members_.push_back(member);
    return static_cast<int>(members_.size()) - 1;
}

int TopologyGroundStructure::bodyIndexForNode(int nodeId) const {
    for (int i = 0; i < static_cast<int>(bodies_.size()); ++i) {
        if (bodies_[static_cast<std::size_t>(i)].nodeId == nodeId) {
            return i;
        }
    }
    return -1;
}

Matrix TopologyGroundStructure::pointJacobian(int bodyIndex, const Vector3& point) const {
    const Body& body = bodies_[static_cast<std::size_t>(bodyIndex)];
    Matrix jacobian = Matrix::Zero(3, body.dofCount);
    jacobian.leftCols(3).setIdentity();
    if (body.dofCount == 6) {
        jacobian.rightCols(3) = -skew(point - body.center) / body.radius;
    }
    return jacobian;
}

Matrix TopologyGroundStructure::pointCurvature(int bodyIndex, const Vector3& point, const Vector3& dir) const {
    const Body& body = bodies_[static_cast<std::size_t>(bodyIndex)];
    Matrix curvature = Matrix::Zero(body.dofCount, body.dofCount);
    if (body.dofCount == 6) {
        // dir . d2(R(theta) d)/dtheta_i dtheta_j at theta = 0 (symmetric rotation-vector map).
        const Vector3 d = point - body.center;
        const Eigen::Matrix3d block =
            0.5 * (d * dir.transpose() + dir * d.transpose()) - dir.dot(d) * Eigen::Matrix3d::Identity();
        curvature.bottomRightCorner(3, 3) = block / (body.radius * body.radius);
    }
    return curvature;
}

void TopologyGroundStructure::removeSpin(int bodyIndex, Vector* gradient) const {
    const Body& body = bodies_[static_cast<std::size_t>(bodyIndex)];
    if (body.dofCount == 6 && body.lineShaped) {
        // Anchors of a line-shaped body sit on its axis up to round-off: the moment about the
        // axis is not an equation of the body (its spin is a trivial motion).
        gradient->tail(3) -= gradient->tail(3).dot(body.axis) * body.axis;
    }
}

TopologyGroundStructure::Stencil TopologyGroundStructure::memberStencil(int memberIndex) const {
    const Member& member = members_[static_cast<std::size_t>(memberIndex)];
    const Vector3 u = (member.points[1] - member.points[0]) / member.length;
    Stencil stencil;
    for (int end = 0; end < 2; ++end) {
        const int bodyIndex = member.bodies[static_cast<std::size_t>(end)];
        const Body& body = bodies_[static_cast<std::size_t>(bodyIndex)];
        Vector gradient = (end == 0 ? -1.0 : 1.0) * pointJacobian(bodyIndex, member.points[static_cast<std::size_t>(end)]).transpose() * u;
        removeSpin(bodyIndex, &gradient);
        for (int i = 0; i < body.dofCount; ++i) {
            stencil.dofs[static_cast<std::size_t>(stencil.size)] = body.dofOffset + i;
            stencil.gradient[static_cast<std::size_t>(stencil.size)] = gradient(i);
            ++stencil.size;
        }
    }
    return stencil;
}

Matrix TopologyGroundStructure::memberHessian(int memberIndex) const {
    const Member& member = members_[static_cast<std::size_t>(memberIndex)];
    const Vector3 u = (member.points[1] - member.points[0]) / member.length;
    const Body& bodyA = bodies_[static_cast<std::size_t>(member.bodies[0])];
    const Body& bodyB = bodies_[static_cast<std::size_t>(member.bodies[1])];
    const int na = bodyA.dofCount;
    const int nb = bodyB.dofCount;
    Matrix g(3, na + nb);
    g.leftCols(na) = -pointJacobian(member.bodies[0], member.points[0]);
    g.rightCols(nb) = pointJacobian(member.bodies[1], member.points[1]);
    const Eigen::Matrix3d projector = (Eigen::Matrix3d::Identity() - u * u.transpose()) / member.length;
    Matrix hessian = g.transpose() * projector * g;
    hessian.topLeftCorner(na, na) -= pointCurvature(member.bodies[0], member.points[0], u);
    hessian.bottomRightCorner(nb, nb) += pointCurvature(member.bodies[1], member.points[1], u);
    return hessian;
}

double TopologyGroundStructure::memberProjection(int memberIndex, const Vector& mode) const {
    const auto stencil = memberStencil(memberIndex);
    double value = 0.0;
    for (int i = 0; i < stencil.size; ++i) {
        value += stencil.gradient[static_cast<std::size_t>(i)] * mode(stencil.dofs[static_cast<std::size_t>(i)]);
    }
    return value;
}

double TopologyGroundStructure::memberCurvature(int memberIndex, const Vector& mode) const {
    const auto stencil = memberStencil(memberIndex);
    const Vector local = localValues(stencil, mode);
    return local.dot(memberHessian(memberIndex) * local);
}

TopologyGroundStructure::Stencil TopologyGroundStructure::supportStencil(int supportIndex) const {
    const Support& support = supports_[static_cast<std::size_t>(supportIndex)];
    const Body& body = bodies_[static_cast<std::size_t>(support.body)];
    Stencil stencil;
    Vector gradient = Vector::Zero(body.dofCount);
    if (support.dof < 3) {
        gradient = pointJacobian(support.body, support.point).row(support.dof).transpose();
    } else {
        gradient(support.dof) = 1.0;
    }
    removeSpin(support.body, &gradient);
    for (int i = 0; i < body.dofCount; ++i) {
        stencil.dofs[static_cast<std::size_t>(i)] = body.dofOffset + i;
        stencil.gradient[static_cast<std::size_t>(i)] = gradient(i);
    }
    stencil.size = body.dofCount;
    return stencil;
}

Matrix TopologyGroundStructure::supportHessian(int supportIndex) const {
    const Support& support = supports_[static_cast<std::size_t>(supportIndex)];
    if (support.dof >= 3) {
        const int n = bodies_[static_cast<std::size_t>(support.body)].dofCount;
        return Matrix::Zero(n, n);
    }
    return pointCurvature(support.body, support.point, Vector3::Unit(support.dof));
}

double TopologyGroundStructure::supportCurvature(int supportIndex, const Vector& mode) const {
    const auto stencil = supportStencil(supportIndex);
    const Vector local = localValues(stencil, mode);
    return local.dot(supportHessian(supportIndex) * local);
}

Matrix TopologyGroundStructure::rigidMotions() const {
    Matrix motions = Matrix::Zero(dofCount_, 6);
    if (bodies_.empty()) {
        return motions;
    }
    Vector3 centroid = Vector3::Zero();
    for (const auto& body : bodies_) {
        centroid += body.center;
    }
    centroid /= static_cast<double>(bodies_.size());
    for (const auto& body : bodies_) {
        for (int axis = 0; axis < 3; ++axis) {
            motions(body.dofOffset + axis, axis) = 1.0;
            const Vector3 velocity = Vector3::Unit(axis).cross(body.center - centroid);
            motions.block(body.dofOffset, 3 + axis, 3, 1) = velocity;
            if (body.dofCount == 6) {
                motions(body.dofOffset + 3 + axis, 3 + axis) = body.radius;
            }
        }
    }
    return motions;
}

Matrix TopologyGroundStructure::invisibleBodyMotions() const {
    std::vector<Vector> motions;
    for (const Body& body : bodies_) {
        if (body.dofCount == 6 && body.lineShaped) {
            // Spin about the body line (the center lies on it): rotation dofs only.
            Vector motion = Vector::Zero(dofCount_);
            motion.segment(body.dofOffset + 3, 3) = body.radius * body.axis;
            motions.push_back(motion);
        }
    }
    Matrix result(dofCount_, static_cast<int>(motions.size()));
    for (int c = 0; c < static_cast<int>(motions.size()); ++c) {
        result.col(c) = motions[static_cast<std::size_t>(c)];
    }
    return result;
}

TopologyStabilityAssessment assessTopologyPrestressStability(const TopologyGroundStructure& structure,
                                                             const std::vector<int>& memberIndices,
                                                             const std::vector<double>& forces,
                                                             const std::vector<double>& reactions,
                                                             double threshold,
                                                             double rankTolerance,
                                                             int maxWeakModes) {
    TopologyStabilityAssessment assessment;
    const int dofCount = structure.dofCount();
    const Matrix supportColumns = supportColumnMatrix(structure);
    const Matrix trivial = trivialMotionBasis(structure, supportColumns, rankTolerance);
    const Matrix memberColumns = memberColumnMatrix(structure, memberIndices);

    Matrix compatibility(memberColumns.cols() + supportColumns.cols() + trivial.cols(), dofCount);
    compatibility << memberColumns.transpose(), supportColumns.transpose(), trivial.transpose();
    const Matrix mechanisms = nullSpace(compatibility, dofCount, rankTolerance);
    assessment.mechanismCount = static_cast<int>(mechanisms.cols());
    if (assessment.mechanismCount == 0) {
        assessment.stable = true;
        return assessment;
    }

    // Prestress (geometric) stiffness restricted to the mechanism space.
    Matrix reduced = Matrix::Zero(mechanisms.cols(), mechanisms.cols());
    for (int j = 0; j < static_cast<int>(memberIndices.size()); ++j) {
        const double force = forces[static_cast<std::size_t>(j)];
        if (force == 0.0) {
            continue;
        }
        const int memberIndex = memberIndices[static_cast<std::size_t>(j)];
        const Matrix local = localRows(structure.memberStencil(memberIndex), mechanisms);
        reduced.noalias() += force * (local.transpose() * structure.memberHessian(memberIndex) * local);
    }
    for (int c = 0; c < static_cast<int>(reactions.size()) && c < static_cast<int>(structure.supports().size()); ++c) {
        if (reactions[static_cast<std::size_t>(c)] == 0.0) {
            continue;
        }
        const Matrix local = localRows(structure.supportStencil(c), mechanisms);
        reduced.noalias() += reactions[static_cast<std::size_t>(c)] * (local.transpose() * structure.supportHessian(c) * local);
    }
    reduced = 0.5 * (reduced + reduced.transpose());

    Eigen::SelfAdjointEigenSolver<Matrix> eigen(reduced);
    if (eigen.info() != Eigen::Success) {
        throw std::runtime_error("Prestress stability eigenvalue solve failed.");
    }
    const Vector& values = eigen.eigenvalues();
    assessment.minPrestressEigenvalue = values(0);
    assessment.stable = values(0) >= threshold;
    for (int i = 0; i < values.size() && static_cast<int>(assessment.weakModes.size()) < maxWeakModes; ++i) {
        if (values(i) >= threshold) {
            break;
        }
        Vector mode = mechanisms * eigen.eigenvectors().col(i);
        mode.normalize();
        assessment.weakModes.push_back(mode);
        assessment.weakEigenvalues.push_back(values(i));
    }
    return assessment;
}

TopologyTangentStiffnessSummary topologyTangentStiffness(const TopologyGroundStructure& structure,
                                                         const std::vector<int>& memberIndices,
                                                         const std::vector<double>& forces,
                                                         const std::vector<double>& reactions,
                                                         const std::vector<double>& axialRigidities,
                                                         double zeroTolerance,
                                                         double rankTolerance) {
    TopologyTangentStiffnessSummary summary;
    const int dofCount = structure.dofCount();
    Matrix stiffness = Matrix::Zero(dofCount, dofCount);
    for (int j = 0; j < static_cast<int>(memberIndices.size()); ++j) {
        const int memberIndex = memberIndices[static_cast<std::size_t>(j)];
        const auto stencil = structure.memberStencil(memberIndex);
        const Matrix hessian = structure.memberHessian(memberIndex);
        const double force = forces[static_cast<std::size_t>(j)];
        const double axialRigidity = axialRigidities[static_cast<std::size_t>(j)];
        // Rest length from the member force so that EA (L - L0) / L0 = force.
        const double length = structure.members()[static_cast<std::size_t>(memberIndex)].length;
        const double restLength = axialRigidity * length / (axialRigidity + force);
        const double axial = axialRigidity / restLength;
        for (int a = 0; a < stencil.size; ++a) {
            for (int b = 0; b < stencil.size; ++b) {
                stiffness(stencil.dofs[static_cast<std::size_t>(a)], stencil.dofs[static_cast<std::size_t>(b)]) +=
                    axial * stencil.gradient[static_cast<std::size_t>(a)] * stencil.gradient[static_cast<std::size_t>(b)]
                    + force * hessian(a, b);
            }
        }
    }
    for (int c = 0; c < static_cast<int>(reactions.size()) && c < static_cast<int>(structure.supports().size()); ++c) {
        const auto stencil = structure.supportStencil(c);
        const Matrix hessian = structure.supportHessian(c);
        for (int a = 0; a < stencil.size; ++a) {
            for (int b = 0; b < stencil.size; ++b) {
                stiffness(stencil.dofs[static_cast<std::size_t>(a)], stencil.dofs[static_cast<std::size_t>(b)]) +=
                    reactions[static_cast<std::size_t>(c)] * hessian(a, b);
            }
        }
    }
    const Matrix supportColumns = supportColumnMatrix(structure);
    const Matrix trivial = trivialMotionBasis(structure, supportColumns, rankTolerance);
    Matrix blocked(supportColumns.cols() + trivial.cols(), dofCount);
    blocked << supportColumns.transpose(), trivial.transpose();
    const Matrix admissible = nullSpace(blocked, dofCount, rankTolerance);
    if (admissible.cols() == 0) {
        return summary;
    }
    Matrix reduced = admissible.transpose() * stiffness * admissible;
    reduced = 0.5 * (reduced + reduced.transpose());
    Eigen::SelfAdjointEigenSolver<Matrix> eigen(reduced, Eigen::EigenvaluesOnly);
    if (eigen.info() != Eigen::Success) {
        return summary;
    }
    const Vector& values = eigen.eigenvalues();
    summary.minEigenvalue = values(0);
    summary.eigenvalueSum = values.sum();
    summary.zeroCount = static_cast<int>((values.array().abs() <= zeroTolerance).count());
    return summary;
}

int topologySelfStressCount(const TopologyGroundStructure& structure,
                            const std::vector<int>& memberIndices,
                            double rankTolerance) {
    const Matrix supportColumns = supportColumnMatrix(structure);
    const Matrix memberColumns = memberColumnMatrix(structure, memberIndices);
    Matrix combined(structure.dofCount(), memberColumns.cols() + supportColumns.cols());
    combined << memberColumns, supportColumns;
    const int combinedNullity = static_cast<int>(combined.cols()) - matrixRank(combined, rankTolerance);
    const int supportNullity = static_cast<int>(supportColumns.cols()) - matrixRank(supportColumns, rankTolerance);
    return std::max(0, combinedNullity - supportNullity);
}

} // namespace gt::analysis
