#pragma once

#include <QJsonObject>
#include <QString>
#include <vector>

namespace gt::model {
struct GeneralizedNode;

// Initial world coordinates (m). Indices refer to the original triangle
// buffer, including for a mesh with split normals or several rigid parts.
QJsonObject contactMesh(const GeneralizedNode& body);

// Select the connected patch containing triangle. A rail has ordered 2D
// points and side in the requested axis order. A wheel has a 3D center
// and outer radius. Non-extruded faces can still be highlighted.
QJsonObject contactFace(const GeneralizedNode& body, int triangle, const QString& plane,
                        QString* error = nullptr);

// A connected CAD face, or a smooth patch bounded by sharp/open edges.
std::vector<int> contactSurfaceGroups(const GeneralizedNode& body);
QJsonArray contactSurfaceTriangles(const GeneralizedNode& body, int triangle);

// Restrict a contact pair to the connected coplanar region. When reversed
// is true, swap triangle vertices 1 and 2 for an outward-oriented surface.
QJsonObject contactPlanarFace(const GeneralizedNode& body, int triangle, QString* error = nullptr);

} // namespace gt::model
