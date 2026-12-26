#include "MainWindow.h"

void MainWindow::registerAiTools() {
    aiToolRegistry_.clear();

    // Task plan / notes: program-owned long-task state, not a model mutation.
    aiToolRegistry_.registerTool(gt::ai::AgentTask::planToolSpec(), [this](const QJsonObject& parameters) {
        return aiAgentTask_.applyPlanTool(parameters);
    });
    aiToolRegistry_.registerTool(gt::ai::AgentTask::askUserToolSpec(), [this](const QJsonObject& parameters) {
        return aiAgentTask_.applyAskUserTool(parameters);
    });
    registerAiCacheTools();
    registerAiQueryTools();
    registerAiDiagnosticTools();
    registerAiModelTools();
    registerAiGuideTools();
    registerAiTemplateTools();
    registerAiGeometryTools();
    registerAiDesignWorkflowTools();
    registerAiViewTools();
    registerAiAssetTools();
    registerSlidingTools();
    registerAiTurnedPartTools(aiToolRegistry_);
    registerAiProjectTools();
    registerAiSelectionTools();
    registerAiAdvancedModelTools();
    registerAiSectionTools();
    registerAiOptimizationTools();
    registerAiLoadTools();
    registerAiAnalysisTools();
    registerAiAnalysisCreationTools();
    registerAiPostTools();
    registerAiConstructionTools();
}
