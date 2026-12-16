#pragma once

#include <vector>

#include "model/MembraneCuttingPatternService.h"

namespace gt::model {

// 裁剪片网格的边界环（vertices 下标，首尾不重复）。按"材料在左侧"定向：
// 外环（面积最大者，排在第一个）逆时针，被外环包含的孔顺时针。flat=true
// 用展平坐标 (x, y)，否则用参数坐标 (u, v)。
std::vector<std::vector<int>> membranePatternBoundaryLoops(const MembranePatternPanel& panel,
                                                           bool flat = true);

// 环的有向面积（逆时针为正）。
double membranePatternLoopSignedArea(const MembranePatternPanel& panel,
                                     const std::vector<int>& loop,
                                     bool flat = true);

// 按网格边界重建 outline / outlineIndices / holes / holeIndices（展平坐标）。
void rebuildMembranePatternOutline(MembranePatternPanel* panel);

} // namespace gt::model
