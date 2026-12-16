#pragma once

#include <functional>

#include "analysis/FormFindingTypes.h"
#include "model/GuiModel.h"

namespace gt::analysis {

std::vector<BeamEndMomentRecord> computeBeamEndMoments(const FormFindingResult& result);

struct BeamEndRotationRecord {
    int id = 0;
    gt::math::Matrix3 frame = gt::math::Matrix3::Identity();
    gt::math::Vector3 startOmega = gt::math::Vector3::Zero();
    gt::math::Vector3 endOmega = gt::math::Vector3::Zero();
};

// 模型当前几何下各梁的端部转角：节点转角取模型保存的平衡解（SolutionGuess）；保存的解与
// 当前几何不符或没有保存时，节点转角增量按 0 处理。storedStateUsed 返回用了哪一种。
std::vector<BeamEndRotationRecord> computeStoredBeamEndRotations(const gt::model::GuiModel& model,
                                                                 bool* storedStateUsed = nullptr);
FormFindingResult makeRuntimeResultFrame(const FormFindingResult& result);
bool buildPreviewModelFromResultFrame(const gt::model::GuiModel& referenceModel,
                                      const FormFindingResult& result,
                                      gt::model::GuiModel* previewModel,
                                      QString* errorMessage = nullptr);

// 从平衡求解器的解向量重建一个完整的 FormFindingResult 帧（变形坐标 + 单元内力），
// 供动力时程逐帧后处理（动画/响应曲线）复用驱动模拟的预览管线。solution 至少含前
// dofNumber 个广义坐标分量（其后的约束乘子可有可无，不参与坐标/内力计算）。
FormFindingResult buildResultFrame(
    const SolverTables& tables,
    const std::function<gt::math::Matrix(const gt::math::Vector&)>& coordinateFunction,
    const gt::math::Vector& solution,
    int dofNumber);

} // namespace gt::analysis
