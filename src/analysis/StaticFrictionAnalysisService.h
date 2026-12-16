#pragma once

#include <functional>

#include <QString>

#include "analysis/AnalysisTaskTypes.h"
#include "analysis/FormFindingTypes.h"
#include "analysis/FrictionalCasadiEquilibriumSystemBuilder.h"
#include "model/GuiModel.h"

namespace gt::analysis {

class StaticFrictionAnalysisService {
public:
    struct Options {
        FormFindingOptions formFindingOptions;
        FormFindingResult baseResult;
        gt::model::GuiModel baselineModel;
        bool loadSteppingEnabled = false;
        int stepCount = 1;
        int steppedLoadGroupId = 0;
        std::vector<int> steppedLoadGroupIds;
        double globalFrictionMu = 0.0;
        bool autoSubsteppingEnabled = false;
        bool inheritStateAcrossLoadSteps = true;
        DrivenResponseCurveConfig responseCurveConfig;
        std::function<bool(const FormFindingIteration&)> iterationCallbackFactory;
        std::function<bool(int parentStepIndex,
                           int totalStepCount,
                           double loadFactor,
                           const FormFindingIteration&)> stepIterationCallback;
        std::function<void(int parentStepIndex,
                           int totalStepCount,
                           double loadFactor,
                           const QString& stage,
                           double elapsedMs)> stepStageCallback;
    };

    struct Result {
        bool ok = false;
        bool stoppedByUser = false;
        QString errorMessage;
        FormFindingResult finalResult;
        gt::model::GuiModel finalModel;
        AnalysisTask::StaticResult staticResult;
    };

    static bool isEnabledForTask(const AnalysisTask& task);
    static bool validate(const gt::model::GuiModel& model,
                         QString* errorMessage = nullptr);
    static Result run(const AnalysisTask& task,
                      const Options& options);

    // 动力连续索摩擦的模型准备：把 baselineModel 里的连续 type1 索拆段（返回分段模型，
    // 节点集不变，找形/静力解的向量尺寸不受影响），并输出每根索的摩擦定义
    // （初始几何包角、EA、μ；slip=0，state 由动力服务统一置滑移未知量）。
    static bool prepareDynamicFrictionModel(const gt::model::GuiModel& baselineModel,
                                             double mu,
                                             gt::model::GuiModel* segmentedModelOut,
                                             std::vector<FrictionalCableDefinition>* cablesOut,
                                             QString* errorMessage = nullptr);

    // 动力连续索摩擦以分段索 + 零 slip 起步。调用方须先把静力平衡坐标应用到
    // segmentedModel：
    //  - 无摩擦静力基准：按平衡态各段当前长度重新分配整根索总原长，使各段继承
    //    连续索的同一轴力；
    //  - 摩擦静力基准：把最终 contact slip 烘焙进相邻段原长，再把 slip 清零。
    // 两种路径都会把平衡态包角写入动力摩擦定义，避免用未变形几何的包角起步。
    // 摩擦基准在平衡坐标应用后拆段时，应通过 frictionRestLengthReferenceModel 传入
    // 应用平衡坐标前的连续索模型；保存的 slip 是相对于该模型的初始段原长定义的。
    static bool bakeDynamicFrictionRestLengthsAtEquilibrium(
        gt::model::GuiModel* segmentedModel,
        std::vector<FrictionalCableDefinition>* cables,
        const AnalysisTask::StaticFrictionStepResult* frictionState = nullptr,
        int* bakedSegmentCount = nullptr,
        QString* errorMessage = nullptr,
        const gt::model::GuiModel* frictionRestLengthReferenceModel = nullptr);
};

} // namespace gt::analysis
