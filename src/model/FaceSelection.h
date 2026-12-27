#pragma once
#include "model/GuiModel.h"

namespace gt::model {
// The face indices are local to each initial mesh. The contact itself is
// stored as ordinary SI solver data, so results do not depend on a view.
QString faceGeometryKey(const GeneralizedNode& node);
QJsonObject selectedContactFace(const GeneralizedNode& body, int triangle,
                                const QString& plane, bool planar=false);
QJsonObject contactFromFaces(const GuiModel& m, int master, int first, int slave, int second,
                             const QString& plane, bool planar, double stiffness, double mu,
                             bool reverse=false);
// Finite surfaces in initial world coordinates. No section plane is needed.
QJsonObject surfaceFromFaces(const GuiModel& m, int master, int first, int slave, int second,
                             double stiffness, double mu, bool reverse=false);
QString checkFaceReferences(const GuiModel& m, const QJsonObject& options);
}
