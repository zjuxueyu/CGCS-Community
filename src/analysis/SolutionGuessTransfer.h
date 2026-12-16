#pragma once

#include <QString>

#include "analysis/FormFindingTypes.h"
#include "model/GuiModel.h"

namespace gt::analysis {

// 拓扑变化（如膜网格加密）后，把已求解状态的求解初值迁移到新模型，使后续计算
// 从平衡态热启动：
//  · 位移自由度取新模型几何（原节点位置不变，新节点在原平面上）；
//  · 单梁节点转角只存在于求解状态里，按节点 id 从旧初值继承；
//  · 拉格朗日乘子（支反力、约束力）在该状态下按稀疏最小二乘重估——加密后支座
//    受力会重新分配，直接沿用旧乘子不对。
// solveOptions 取后续平衡求解要用的选项：乘子按其中的荷载（如充气压力）一起重估，
// 否则荷载引起的支反力会全部留在初始残差里。
// 旧模型没有与其几何一致的求解初值（即不是已求解状态）时不做任何事，返回 false。
bool transferSolutionGuessAfterTopologyChange(const gt::model::GuiModel& before,
                                              gt::model::GuiModel* after,
                                              const FormFindingOptions& solveOptions,
                                              QString* note = nullptr);

} // namespace gt::analysis
