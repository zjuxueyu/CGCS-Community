#pragma once

#include <QString>
#include <QJsonObject>

#include "analysis/AnalysisTaskTypes.h"
#include "design/ParameterDesignWorkflow.h"
#include "io/LoadProgress.h"
#include "model/GuiModel.h"

namespace gt::io {

using ProjectLoadProgressCallback = LoadProgressCallback;

struct ProjectWorkspace {
    gt::model::GuiModel modellingModel;
    gt::model::GuiModel designedModel;
    bool hasDesignedModel = false;
    QString designedModelWorkflowKey;
    QString designedModelStageKey;
    gt::design::ParameterDesignState parameterDesignState;
    gt::design::ParameterDesignState shapeDesignState;
    gt::design::ParameterDesignState topologyDesignState;
    gt::analysis::AnalysisTaskState analysisTaskState;
    QJsonObject constructionSimulationState;
    // 工程结构优化模块的存档（基准、设置、结果），见 gt::optimization::StructuralOptimizationStorage。
    QJsonObject structuralOptimizationState;
    // Keep the retired workspace payload opaque when re-saving an existing file.
    QJsonObject legacyRobotWorkspace;
    // 几何工作区（几何对象、设置），见 gt::geometry::GeometryWorkbench::saveState。
    QJsonObject geometryState;
};

class ProjectFileService {
public:
    static QJsonObject modelObject(const gt::model::GuiModel& model);
    static QJsonObject formFindingResultObject(const gt::analysis::FormFindingResult& result);
    static gt::analysis::FormFindingResult loadFormFindingResultObject(const QJsonObject& object);
    static bool loadModelObject(const QJsonObject& object, gt::model::GuiModel& model, QString* error);
    static bool loadProjectWorkspaceObject(const QJsonObject& root,
                                          ProjectWorkspace& workspace,
                                          QString* errorMessage = nullptr,
                                          ProjectLoadProgressCallback progressCallback = {});
    static bool saveGuiModel(const QString& filePath,
                             const gt::model::GuiModel& guiModel,
                             QString* errorMessage = nullptr);
    static bool loadGuiModel(const QString& filePath,
                             gt::model::GuiModel& guiModel,
                             QString* errorMessage = nullptr);
    static bool loadGuiModel(const QString& filePath,
                             gt::model::GuiModel& guiModel,
                             QString* errorMessage,
                             ProjectLoadProgressCallback progressCallback);
    static bool saveProjectWorkspace(const QString& filePath,
                                     const ProjectWorkspace& workspace,
                                     QString* errorMessage = nullptr);
    static bool loadProjectWorkspace(const QString& filePath,
                                     ProjectWorkspace& workspace,
                                     QString* errorMessage = nullptr);
    static bool loadProjectWorkspace(const QString& filePath,
                                     ProjectWorkspace& workspace,
                                     QString* errorMessage,
                                     ProjectLoadProgressCallback progressCallback);
};

} // namespace gt::io
