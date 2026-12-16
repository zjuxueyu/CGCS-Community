#include "model/MembraneMesher.h"

#include <algorithm>
#include <cmath>
#include <exception>
#include <limits>
#include <string>
#include <utility>
#include <vector>

#include "TQMesh.h"

namespace {

using gt::model::IMembraneMesher;
using gt::model::MembraneMesherInput;
using gt::model::MembraneMesherOutput;
using gt::model::MembraneMesherPoint2;

constexpr double kMesherEpsilon = 1.0e-9;

double polygonSignedArea(const std::vector<MembraneMesherPoint2>& polygon) {
    if (polygon.size() < 3) {
        return 0.0;
    }

    double area = 0.0;
    for (std::size_t idx = 0; idx < polygon.size(); ++idx) {
        const MembraneMesherPoint2& a = polygon[idx];
        const MembraneMesherPoint2& b = polygon[(idx + 1) % polygon.size()];
        area += a.x * b.y - b.x * a.y;
    }
    return 0.5 * area;
}

double computeQuadtreeScale(const std::vector<MembraneMesherPoint2>& boundary,
                            const std::vector<MembraneMesherPoint2>& interiorHints,
                            double spacing) {
    double maxAbsCoord = 1.0;
    auto accumulatePoint = [&](const MembraneMesherPoint2& point) {
        maxAbsCoord = std::max(maxAbsCoord, std::abs(point.x));
        maxAbsCoord = std::max(maxAbsCoord, std::abs(point.y));
    };

    for (const MembraneMesherPoint2& point : boundary) {
        accumulatePoint(point);
    }
    for (const MembraneMesherPoint2& point : interiorHints) {
        accumulatePoint(point);
    }

    const double spacingGuard = std::max(1.0, std::abs(spacing));
    return std::max(10.0, 4.0 * maxAbsCoord + 10.0 * spacingGuard);
}

TQMesh::Vec2d toVec2(const MembraneMesherPoint2& point) {
    return TQMesh::Vec2d{point.x, point.y};
}

class TQMeshMembraneMesher final : public IMembraneMesher {
public:
    bool build(const MembraneMesherInput& input,
               MembraneMesherOutput* output,
               QString* errorMessage) override {
        if (output == nullptr) {
            if (errorMessage != nullptr) {
                *errorMessage = QStringLiteral("Membrane mesher output is null.");
            }
            return false;
        }

        output->vertices.clear();
        output->boundaryVertexMask.clear();
        output->boundaryEdges.clear();
        output->triangles.clear();

        std::vector<MembraneMesherPoint2> boundary = input.boundary;
        if (boundary.size() >= 2) {
            const MembraneMesherPoint2& first = boundary.front();
            const MembraneMesherPoint2& last = boundary.back();
            const double dx = first.x - last.x;
            const double dy = first.y - last.y;
            if (dx * dx + dy * dy <= kMesherEpsilon * kMesherEpsilon) {
                boundary.pop_back();
            }
        }

        if (boundary.size() < 3) {
            if (errorMessage != nullptr) {
                *errorMessage = QStringLiteral("The polygon boundary has too few points for TQMesh.");
            }
            return false;
        }

        if (std::abs(polygonSignedArea(boundary)) <= kMesherEpsilon) {
            if (errorMessage != nullptr) {
                *errorMessage = QStringLiteral("The polygon boundary is degenerate.");
            }
            return false;
        }

        if (polygonSignedArea(boundary) < 0.0) {
            std::reverse(boundary.begin(), boundary.end());
        }

        std::vector<TQMesh::Vec2d> boundaryCoords;
        boundaryCoords.reserve(boundary.size());
        for (const MembraneMesherPoint2& point : boundary) {
            boundaryCoords.push_back(toVec2(point));
        }

        const double spacing = std::max(input.targetSpacing, 1.0e-6);
        const double fixedRange = 0.75 * spacing;
        std::vector<int> edgeColors(boundaryCoords.size(), 1);

        try {
            auto& logProperties = CppUtils::LogProperties::get_instance();
            logProperties.use_color(false);
            logProperties.set_level(CppUtils::WARNING);

            TQMesh::TQMeshSetup::get_instance().set_quadtree_scale(
                computeQuadtreeScale(boundary, input.interiorHints, spacing));

            TQMesh::Domain domain{
                [spacing](const TQMesh::Vec2d&) {
                    return spacing;
                }
            };

            std::vector<TQMesh::Vec2d> boundaryProperties(boundaryCoords.size(),
                                                          TQMesh::Vec2d{spacing, fixedRange});
            TQMesh::Boundary& exteriorBoundary = domain.add_exterior_boundary();
            exteriorBoundary.set_shape_from_coordinates(boundaryCoords,
                                                        edgeColors,
                                                        boundaryProperties);

            for (const MembraneMesherPoint2& hint : input.interiorHints) {
                domain.add_fixed_vertex(hint.x, hint.y, spacing, fixedRange);
            }

            TQMesh::MeshGenerator generator{};
            TQMesh::Mesh& mesh = generator.new_mesh(domain);

            auto& triangulation = generator.triangulation(mesh);
            triangulation.show_progress(false);
            if (!triangulation.generate_elements()) {
                if (errorMessage != nullptr) {
                    *errorMessage = QStringLiteral("TQMesh failed to generate a complete polygon triangulation.");
                }
                return false;
            }

            if (mesh.n_vertices() > 0 && mesh.n_triangles() > 0) {
                generator.mixed_smoothing(mesh).smooth(2);
            }

            TQMesh::MeshChecker checker{mesh, domain};
            if (!checker.check_completeness(true)) {
                if (errorMessage != nullptr) {
                    *errorMessage = QStringLiteral("TQMesh generated an incomplete mesh for the polygon boundary.");
                }
                return false;
            }

            TQMesh::MeshCleanup::assign_mesh_indices(mesh);

            output->vertices.resize(mesh.n_vertices());
            output->boundaryVertexMask.assign(mesh.n_vertices(), false);
            for (const auto& vertexPtr : mesh.vertices()) {
                const unsigned int index = vertexPtr->index();
                if (index >= output->vertices.size()) {
                    if (errorMessage != nullptr) {
                        *errorMessage = QStringLiteral("TQMesh returned an invalid vertex index.");
                    }
                    return false;
                }
                output->vertices[index] = MembraneMesherPoint2{
                    vertexPtr->xy().x,
                    vertexPtr->xy().y
                };
                if (vertexPtr->on_boundary()) {
                    output->boundaryVertexMask[index] = true;
                }
            }

            output->boundaryEdges.clear();
            for (const auto& edgePtr : mesh.boundary_edges()) {
                const unsigned int index1 = edgePtr->v1().index();
                const unsigned int index2 = edgePtr->v2().index();
                if (index1 < output->boundaryVertexMask.size()) {
                    output->boundaryVertexMask[index1] = true;
                }
                if (index2 < output->boundaryVertexMask.size()) {
                    output->boundaryVertexMask[index2] = true;
                }
                if (index1 < output->vertices.size() && index2 < output->vertices.size()) {
                    output->boundaryEdges.push_back({
                        static_cast<int>(index1),
                        static_cast<int>(index2)
                    });
                }
            }

            output->triangles.reserve(mesh.n_triangles());
            for (const auto& trianglePtr : mesh.triangles()) {
                output->triangles.push_back({
                    static_cast<int>(trianglePtr->v1().index()),
                    static_cast<int>(trianglePtr->v2().index()),
                    static_cast<int>(trianglePtr->v3().index())
                });
            }

            if (output->vertices.empty() || output->triangles.empty()) {
                if (errorMessage != nullptr) {
                    *errorMessage = QStringLiteral("TQMesh produced an empty mesh.");
                }
                return false;
            }

            output->mesherName = QStringLiteral("tqmesh");
            return true;
        } catch (const TQMesh::Error& error) {
            if (errorMessage != nullptr) {
                *errorMessage = QString::fromStdString(error.what());
            }
            return false;
        } catch (const std::exception& error) {
            if (errorMessage != nullptr) {
                *errorMessage = QString::fromStdString(error.what());
            }
            return false;
        } catch (...) {
            if (errorMessage != nullptr) {
                *errorMessage = QStringLiteral("TQMesh raised an unknown exception.");
            }
            return false;
        }
    }
};

} // namespace

namespace gt::model {

std::unique_ptr<IMembraneMesher> createTQMeshMembraneMesher() {
    return std::make_unique<TQMeshMembraneMesher>();
}

std::unique_ptr<IMembraneMesher> createDefaultMembraneMesher() {
#ifdef CGCS_ENABLE_GMSH
    return createGmshMembraneMesher();
#else
    return createTQMeshMembraneMesher();
#endif
}

} // namespace gt::model
