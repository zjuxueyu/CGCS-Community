#pragma once

#include "math/LinearAlgebra.h"

namespace gt::model {
struct CollisionProxy;
struct GeneralizedNode;
}

namespace gt::analysis {

struct ContactMesh;
struct RigidContactShape;

// Write the undeformed proxy in coordinates relative to origin.
void prepareCollisionMesh(const gt::model::GeneralizedNode& body,
                          const gt::model::CollisionProxy& proxy,
                          const gt::math::Vector3& origin, ContactMesh& mesh);

// Resolve a draft proxy in initial world coordinates, without editing the model.
// Disabled, invalid or volumeless shapes return false and clear result.
bool previewCollisionShape(const gt::model::GeneralizedNode& body,
                           const gt::model::CollisionProxy& proxy,
                           RigidContactShape& result);

} // namespace gt::analysis
