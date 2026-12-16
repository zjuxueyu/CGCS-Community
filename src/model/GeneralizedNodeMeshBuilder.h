#pragma once

#include <array>
#include <vector>

#include <QVector3D>

#include "model/GuiModel.h"

namespace gt::model {

bool buildFallbackMeshFromSubnodes(const GeneralizedNode& node,
                                   std::vector<QVector3D>* verticesOut,
                                   std::vector<std::array<int, 3>>* facesOut);

} // namespace gt::model
