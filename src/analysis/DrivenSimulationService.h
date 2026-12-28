#pragma once

#include "analysis/DrivenSimulationTypes.h"

#include <utility>
#include <vector>

namespace gt::analysis {

class DrivenSimulationService {
public:
    static DrivenSimulationResult run(const gt::model::GuiModel& baseModel,
                                      const FormFindingResult& baseResult,
                                      const DrivenSimulationOptions& options = DrivenSimulationOptions());
};

// 可按段收放的连续索（type1 索、≥3 个子节点）。摩擦模式保留原单元，
// segmentIndex 从 1 起算，未指定时由第 1 段收放。关闭摩擦时按整根驱动。
bool isDrivenFrictionSegmentCable(const gt::model::Element& element);

// 某一驱动步结束时各被驱动单元的整根原长 (elementId, restLength)，用于把结果写回模型。
// 索段驱动（摩擦模式）的 ΔL 只作用在那一段，整根原长 = 基准原长 + 各段 ΔL。
std::vector<std::pair<int, double>> drivenElementRestLengthsAtStep(const gt::model::GuiModel& baseModel,
                                                                   const DrivenSimulationResult& result,
                                                                   const DrivenSimulationStepResult& step);

} // namespace gt::analysis
