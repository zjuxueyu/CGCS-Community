#pragma once

#include <functional>

#include <QImage>
#include <QJsonObject>
#include <QString>
#include <QVector>

#include "SceneViewportWidget.h"
#include "analysis/AnalysisTaskTypes.h"
#include "analysis/DesignCodeCheck.h"
#include "design/ParameterDesignWorkflow.h"
#include "model/GuiModel.h"

namespace gt::exporting {

// 3D 视口离屏截图请求（由 MainWindow 注入回调执行，执行完毕自动恢复用户原视口状态）。
struct ViewportCaptureRequest {
    const gt::model::GuiModel* model = nullptr;
    const gt::model::GuiModel* referenceModel = nullptr;
    SceneViewportWidget::ViewPreset viewPreset = SceneViewportWidget::ViewPreset::Isometric;
    bool showLoads = false;
    bool showConstraints = true;
    bool showReference = false;
    bool showActualSections = false;
    bool whiteBackground = true;
    int width = 1440;
    int height = 900;
    SceneViewportWidget::ElementScalarStyle elementScalar;
    SceneViewportWidget::NodalScalarStyle nodalScalar;
    QString overlayTitle;
};

using ViewportCaptureCallback = std::function<QImage(const ViewportCaptureRequest&)>;
// 返回 false 表示用户取消生成。
using ReportProgressCallback = std::function<bool(int percent, const QString& stageText)>;

struct CalculationReportConfig {
    // ---- 封面与项目信息 ----
    QString projectName = QStringLiteral("大型空间结构工程");
    QString projectCode;
    QString structureType = QStringLiteral("大型空间钢结构 / 索杆张力结构");
    QString designStage = QStringLiteral("施工图设计");
    QString designUnit;
    QString designer;
    QString checker;
    QString approver;
    QString dateText;

    // ---- 规范验算与控制指标 ----
    gt::analysis::DesignCodeParameters designCode = [] {
        gt::analysis::DesignCodeParameters p;
        p.codeKey = QStringLiteral("gb50017");
        p.steelGrade = QStringLiteral("Q355");
        p.effectiveLengthFactor = 1.0;
        p.stabilityCurve = QStringLiteral("b");
        p.compressionSlendernessLimit = 180.0;
        p.tensionSlendernessLimit = 300.0;
        p.checkLocalBuckling = true;
        return p;
    }();
    double cableBreakingStrengthMpa = 1670.0; // 拉索公称抗拉强度（MPa，JGJ 257）
    double cableSafetyFactor = 2.0;           // 拉索抗力分项/安全系数（JGJ 257）
    double deflectionSpanDivisor = 250.0;     // 屋盖挠度限值 L/250（JGJ 7）
    double requiredStabilityFactor = 4.2;     // 弹性全过程整体稳定系数限值 K≥4.2（JGJ 7）

    // ---- 章节可选模块开关 ----
    bool includeOverview = true;                // 第1章 工程概况与设计依据
    bool includeModelInfo = true;               // 第2章 结构计算模型与几何信息
    bool includeLoads = true;                   // 第3章 边界条件与荷载工况
    bool includeFormForceFinding = true;        // 可选：找形与找力分析
    bool includeStaticAnalysis = true;          // 可选：静力分析
    bool includeModalAnalysis = true;           // 可选：模态分析
    bool includeStabilityAnalysis = true;       // 可选：整体稳定分析
    bool includeDynamicAnalysis = false;        // 可选：动力时程分析
    bool includeConstructionSimulation = false; // 可选：施工过程模拟
    bool includeDesignCodeCheck = true;         // 可选：构件规范验算（GB 50017 / JGJ 7 / JGJ 257）
    bool includeConclusion = true;              // 末章 计算结论与建议

    // ---- 指定任务过滤（为空时自动纳入该类型全部已完成任务） ----
    QVector<int> selectedStaticTaskIds;
    QVector<int> selectedModalTaskIds;
    QVector<int> selectedStabilityTaskIds;
    QVector<int> selectedDynamicTaskIds;

    // ---- 图表与出图设置 ----
    bool include3DFigures = true;
    bool whiteBackground = true;
    int imageWidth = 1440;
    int imageHeight = 900;
    int modalFigureCount = 4;      // 模态分析最多出图阶数
    int topMemberTableLimit = 20;  // 构件最不利明细表最大行数
};

struct CalculationReportInput {
    const gt::model::GuiModel* model = nullptr;
    const gt::design::ParameterDesignState* parameterDesign = nullptr;
    const gt::design::ParameterDesignState* shapeDesign = nullptr;
    const gt::design::ParameterDesignState* topologyDesign = nullptr;
    const gt::analysis::AnalysisTaskState* analysisTasks = nullptr;
    QJsonObject constructionSimulationState;
    QString projectFilePath;
};

class CalculationReportGenerator {
public:
    static bool generate(const QString& outputDocxPath,
                         const CalculationReportInput& input,
                         const CalculationReportConfig& config,
                         const ViewportCaptureCallback& capture3D = {},
                         const ReportProgressCallback& progress = {},
                         QString* errorMessage = nullptr);
};

} // namespace gt::exporting
