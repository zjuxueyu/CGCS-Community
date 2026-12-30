#pragma once

#include <QMainWindow>
#include <QColor>
#include <QImage>
#include <QString>
#include <QStringList>
#include <QVector>
#include <QVector3D>
#include <QCloseEvent>
#include <QMetaObject>
#include <QPointer>
#include <QSet>
#include <QJsonArray>
#include <QJsonObject>
#include <QDateTime>
#include <QTextCursor>
#include <QElapsedTimer>
#include <limits>
#include <map>
#include <memory>
#include <unordered_map>
#include <utility>
#include <atomic>
#include <vector>

#include "design/ParameterDesignWorkflow.h"
#include "analysis/AnalysisTaskTypes.h"
#include "analysis/StructuralOptimizationService.h"
#include "ai/AiToolRegistry.h"
#include "ai/AiStatus.h"
#include "ai/AiImportTask.h"
#include "ai/AiAgentTask.h"
#include "ai/AiNativeTools.h"
#include "model/GuiModel.h"
#include "SceneViewportWidget.h"
#include "geometry/GeometryWorkbench.h"
#include "tree/ModelTreeModel.h"

class QLabel;
class QButtonGroup;
class QComboBox;
class QDialog;
class QDockWidget;
class QDoubleSpinBox;
class QEvent;
class QFormLayout;
class QLineEdit;
class QCheckBox;
class QListWidget;
class QModelIndex;
class QItemSelection;
class QPlainTextEdit;
class QProgressBar;
class QTextEdit;
class QTableWidget;
class QSlider;
class QTimer;
class QPushButton;
class QStackedWidget;
class QHBoxLayout;
class QVBoxLayout;
class QToolButton;
class QSplitter;
class QAction;
class QNetworkAccessManager;
class QNetworkReply;
class QTreeView;
class QTreeWidget;
class QTreeWidgetItem;
class QMenu;
class QAbstractButton;
class QMouseEvent;
class QUrl;
class ConstraintCreationManager;
class ElementCreationManager;
class LoadCreationManager;
class MembraneCreationManager;
class NodePlacementManager;
class SubnodeEditManager;
struct ViewportExportSettings;
class DrivenResponseCurveDialog;
class GlobalStabilityWindow;
class DynamicResponseCurveDialog;
class NodeCreationDialog;
class BodyAppearanceEditor;
class SectionOptimizationMonitorDialog;
class SolveMonitorDialog;
class StructuralOptimizationWindow;
class TopologyFindingTaskDialog;

namespace gt::ui {
class UnitValueWidget;
class RealJointOptionsWidget;
}

namespace gt::io {
struct ProjectWorkspace;
}

namespace gt::exporting {
struct CalculationReportConfig;
}

class MainWindow : public QMainWindow {
    Q_OBJECT

public:
    explicit MainWindow(QWidget* parent = nullptr);
    ~MainWindow() override;
    bool loadDriveExample(const QString& example, QString* errorMessage);
    bool loadProjectFromPath(const QString& filePath, QString* errorMessage = nullptr);
    bool exportCalculationReportWithConfig(const QString& outputPath,
                                           const gt::exporting::CalculationReportConfig& config,
                                           bool showProgressDialog,
                                           QString* errorMessage = nullptr);
    // Open command without blocking: the file is read on a worker thread (status-bar progress and
    // Cancel) and the project is swapped in when the read finishes.
    void openModelFileInBackground(const QString& filePath, bool forceApdl = false);
    bool modelFileOpenRunning() const { return backgroundModelOpen_ != nullptr; }

    struct DrivenBaseTaskRef {
        QString sourceKey = QStringLiteral("parameter");
        int taskId = 0;
        QString label;
        QString name;
        bool valid() const noexcept { return taskId > 0 && !label.isEmpty(); }
    };

    struct DrivenElementOption {
        int id = 0;
        int segmentIndex = 0;
        QString label;
        QString shortLabel;
        double defaultLength = 0.0;
    };

protected:
    bool eventFilter(QObject* watched, QEvent* event) override;
    void closeEvent(QCloseEvent* event) override;
    void mousePressEvent(QMouseEvent* event) override;
    void mouseMoveEvent(QMouseEvent* event) override;
    void mouseReleaseEvent(QMouseEvent* event) override;

private slots:
    void handleWorkspaceTabChanged(int tabIndex);
    void handleUtilityAction();
    void handleDesignTreeModeChanged(int modeIndex);
    void handleDesignModeChanged(int modeIndex);
    void handleTaskTreeSelectionChanged();
    void handleNewProject();
    bool prepareToOpenProject();
    void handleOpenProject();
    void handleSaveProject();
    void handleSaveProjectAs();
    void handleInterfaceScaleSettings();
    void handleViewportStyleSettings();
    void handleAddNode();
    void applyNodeCreation(NodeCreationDialog& dialog);
    // 从坐标文件批量创建单节点（创建节点对话框的“批量导入”），返回新建节点数。
    int importNodesFromFile(NodeCreationDialog& dialog);
    // 几何对象与结构模型的对应：几何实体 ↔ 刚体（实体改了重建刚体，刚体在建模中被移动/镜像/复制/删除
    // 后实体随之改变），路径端点 ↔ 单节点，结构工作区里的参考虚线。几何或结构模型改动后排队执行一次，
    // 切换工作区与保存前立即执行；改动属于引起它的那次操作（已记撤销），不另记撤销。
    void scheduleGeometryReconcile();
    void reconcileGeometry();
    // 路径端点的单节点：端点处没有别的节点或刚体子节点时自动加上，路径改了跟着移动，路径删了（未连接时）删除。
    bool reconcileGeometryPathNodes();
    // 结构工作区里的参考虚线：几何的线（路径与轮廓边界），已有单元沿着它时不画。
    void computeGeometryReferenceLines();
    // 刚体子节点编辑：新增、停用（删除）、启用。
    void handleEditRigidSubnodes();
    void handleAddElement();
    void handleDivideCable();
    void handleRefineMembrane();
    void handleMergeContinuousCable();
    void handleMergeRigidNodes();
    void handleCreateRealJoint();
    void handleRealJointDialogSelectionChanged();
    void handleRealJointDialogGenerate();
    void scheduleRealJointPreviewRefresh();
    void refreshRealJointPreviewNow();
    void refreshRealJointPreview();
    void updateRealJointTypeFields();
    void handleAddMembrane();
    void handleAddLoad();
    void handleAddConstraint();
    void handleAddAxialSpring();
    void openAxialSpringDialog(int editId);
    void handleAddContactElement();
    void openContactElementDialog(int editContactElementId);
    void updateContactElementDialogSelection(const QVector<int>& preferredSubnodeIds);
    void addContactElementPickedSubnode(int subnodeId);
    void startContactElementSubnodePick();
    void acceptContactElementDialog();
    void clearContactElementDialogState();
    void updateContactElementPreview();
    void handleAddGroundContact();
    void handleAddSuperElement();
    void handleAddBeamElement();
    void handleClearModel();
    void handleMembraneCuttingPattern();
    void handleAutoGroup();
    // 模型树分组右键“重命名分组…”/F2。只改名称，不清除计算结果。
    void renameModelTreeGroup(const ModelTreeModel::ItemRef& itemRef);
    void handleMoveSelection();
    void handleCopySelection();
    void handleEditSelection();
    void handleDeleteSelection();
    void handleDeleteUnusedNodes();
    void handleFormatBrush();
    void handleUndoModelling();
    void handleRedoModelling();
    // 撤销/重做一步（几何与结构模型共用一条撤销链）。
    bool undoModellingStep();
    bool redoModellingStep();
    void handleViewportSelectionChanged(const QVector<int>& selectedSubnodeIds);
    void handleViewportBoxSelectionRequested(const QVector<int>& subnodeIds,
                                             const QVector<int>& elementIds,
                                             const QVector<int>& loadIds,
                                             const QVector<int>& constraintIds,
                                             const QVector<int>& superElementIds,
                                             const QVector<int>& beamElementIds,
                                             Qt::KeyboardModifiers modifiers,
                                             bool pointPick);
    void handleModelTreeSelectionChanged(const QModelIndex& current, const QModelIndex& previous);
    void handleModelTreeSelectionChanged(const QItemSelection& selected, const QItemSelection& deselected);
    void handleViewportToolClicked();
    void handleViewportOverlayClicked();
    void handleEditDesignTask();
    void handleRunDesignTask();
    void handleClearDesignState();
    void handleApplyDesignedModel();
    void handleAddAnalysisTask();
    void handleEditAnalysisTask();
    void handleRunAnalysisTask();
    void handleDrivenAnimationStepChanged(int value);
    void handleDrivenAnimationPlayPause();
    void advanceDrivenAnimationFrame();
    void handleExportContourImage();
    void handleExportContourMp4();
    void handleExportCalculationReport();

private:
    // 编号沿用旧的三个工作区（工具条页、AI 状态等按编号存取）；几何工作区在标签栏中排在最前。
    enum WorkspaceTab {
        ModellingTab = 0,
        DesignTab = 1,
        AnalysisTab = 2,
        GeometryTab = 3
    };

    enum DesignTreeMode {
        DesignTaskMode = 0,
        DesignedModelMode = 1
    };

    enum DesignMode {
        TopologyMode = 0,
        ParameterMode = 1,
        ShapeMode = 2
    };

    struct ListOptions {
        bool modelNodes = true;
        bool modelElements = true;
        bool designNodeCoordinates = false;
        bool designElementForces = false;
        bool analysisNodeDisplacements = false;
        bool analysisElementForces = false;
        bool analysisAllSteps = true;
    };

    void buildUi();
    QWidget* buildTopWorkspaceArea();
    QWidget* buildWorkspaceTabBar();
    QWidget* buildToolbarPages();
    QWidget* buildModellingToolbarPage();
    QWidget* buildGeometryToolbarPage();
    QWidget* buildDesignToolbarPage();
    // —— 几何工作区 ——
    void setupGeometryWorkbench();
    // 几何工作区里由实体原位代表（不画外形）的刚体；结构工作区里的参考虚线。
    void refreshGeometryDisplayState();
    // 在几何工作区中编辑刚体对应的实体。
    void editBodyInGeometry(int nodeId);
    void ensureRigidBodyGeometry();
    void createTurnedPart();
    std::vector<std::pair<QVector3D, QString>> geometrySnapCandidates() const;
    // 导入的模型里的关联指向别的工程的几何对象：去掉。
    static void stripGeometryLinks(gt::model::GuiModel& model);
    // 结构模型整体换掉后（导入模型），几何实体重新生成刚体。
    void detachGeometryBodies();
    QWidget* buildAnalysisToolbarPage();
    QWidget* buildAiToolbarPage();
    QWidget* buildAiChatPanel(QWidget* parent);
    void buildAiDockWindow();
    QWidget* buildAiDockContent(QWidget* parent);
    void toggleAiDockWindow();
    void buildToolboxDockWindow();
    QWidget* buildToolboxDockContent(QWidget* parent);
    QWidget* createToolboxToolCard(QWidget* parent,
                                   const QString& toolId,
                                   const QString& category,
                                   const QString& title,
                                   const QString& description,
                                   const QString& keywords);
    void toggleToolboxDockWindow();
    void updateToolboxToolFilter();
    void openSpaceFrameTemplateTool();
    void openCurveGridFrameTemplateTool();
    void openSphericalShellTemplateTool();
    void openCableNetTemplateTool();
    void openCableDomeTemplateTool();
    void openCableTrussTemplateTool();
    void openRingTrussTemplateTool();
    void openStringTrussTemplateTool();
    void openTransmissionTowerTemplateTool();
    void openInflatableCapsuleTemplateTool();
    void openFullStressSectionOptimizationTool();
    // 工程结构优化: an APP window with its own baseline, like construction simulation.
    void openStructuralOptimizationTool();
    // Creates the window when needed and brings it to the front.
    StructuralOptimizationWindow* showStructuralOptimizationWindow();
    // The AI's run: runs `options` on the current modelling model in the
    // window, as its 运行 button does, and waits for the end. False with the
    // reason when no run starts.
    bool runStructuralOptimizationInWindow(const gt::analysis::StructuralOptimizationService::Options& options,
                                           gt::analysis::StructuralOptimizationService::Result* result,
                                           bool* stopped,
                                           QString* error);
    // 应用到模型 of the window's result (the AI's applyBest).
    bool applyStructuralOptimizationInWindow(QString* message);
    bool structuralOptimizationRunning() const;
    bool closeStructuralOptimizationForProjectChange(QString* errorMessage = nullptr);
    void disposeStructuralOptimization();
    // The module archive, taken from the open window when there is one.
    QJsonObject currentStructuralOptimizationState() const;
    // Writes an optimized model (built on `baseline`) into the project model;
    // refuses when the variables' nodes or elements changed and asks when
    // anything else did.
    bool applyStructuralOptimization(const gt::model::GuiModel& baseline,
                                     const gt::model::GuiModel& optimized,
                                     const gt::analysis::StructuralOptimizationService::Options& options,
                                     QString* message);
    void openGradientAnalysisTool();
    void openConstructionSimulationTool();
    bool constructionSimulationRunning() const;
    bool closeConstructionSimulationForProjectChange(QString* errorMessage = nullptr);
    void disposeConstructionSimulation();
    // 施工 APP 与主窗口同时存在：APP 计算时拒绝主窗口求解（返回 true 表示已拒绝）。
    bool refuseSolveWhileConstructionRunning();
    QString constructionBaselineName() const;
    // AI 读写施工方案：APP 打开时直接读写窗口，关闭时读写工程里保存的施工状态。
    struct ConstructionPlanContext {
        gt::model::GuiModel baseline;
        QString baselineName;
        QJsonObject settings;
        int frameCount = 0;
        bool appOpen = false;
        bool running = false;
    };
    bool constructionPlanContext(ConstructionPlanContext* context, QString* errorMessage);
    bool storeConstructionPlan(const ConstructionPlanContext& context,
                               const QJsonObject& settings,
                               int focusStage,
                               QString* errorMessage);
    void openModelHealthCheckTool();
    void openCableRuptureDynamicTool();
    void openGlobalStabilityTool(int taskId = 0);
    gt::analysis::AnalysisTask& ensureSingleGlobalStabilityTask(int preferredId = 0);
    void syncGlobalStabilityWindow(int preferredId = 0);
    void updateGlobalStabilityProgress();
    QPointer<GlobalStabilityWindow> globalStabilityWindow_;
    void openDrivenDynamicTool();
    void launchDriveExample(const QString& example);
    void openCableJumpTool();
    QString currentWorkspaceContextText() const;
    // —— AI 与绘图区互动 ——
    // 当前视图（视角、视野范围、可见数量、云图、AI 高亮/标注统计），view.describe 返回与每轮上下文共用。
    QJsonObject aiViewDescriptionJson() const;
    QString aiViewContextText() const;
    // 绘图区右键“问 AI”：把光标处对象/当前选择/当前视图写成引用插入 AI 输入框。
    void handleViewportContextClick(const QPoint& globalPosition, const QPointF& localPosition);
    void insertAiReference(const QString& text);
    // 聊天里的 cgcs: 链接：cgcs:item/<kind>/<id> 定位对象，cgcs:view/<n> 还原该条回复时的视图。
    void handleAiConversationLink(const QUrl& url);
    void hoverAiConversationLink(const QUrl& url);
    void focusAiReference(const QString& kind, const QVector<int>& ids);
    static QString linkifyAiReferences(const QString& escapedText);
    // 聊天消息正文 HTML：Markdown 管道表格画成表格，**粗体**，对象引用变成链接，换行为 <br>。
    static QString aiChatMessageBodyHtml(const QString& text);
    // 顶部可折叠任务计划进度条（绑定 agent.plan）。
    void refreshAiPlanPanel();
    // agent.ask_user 带选项时在输入框上方显示可点选的选项（多选时加“确定”）；回答、清空对话后隐藏。
    void showAiChoices();
    void hideAiChoices();
    // 任务完成后在输入框上方显示本地推断的“下一步快捷按钮”（0 token）。
    void refreshAiFollowUpActions();
    void hideAiFollowUpActions();
    void triggerAiFollowUpPrompt(const QString& prompt);
    // AI 运行期间输入补充指令排队，下一轮自动注入。
    void queueAiSteerMessage();
    QString consumeQueuedAiSteerText(QStringList* extraGuidePacks = nullptr);
    void dispatchQueuedAiSteerIfIdle();
    // Images waiting to go out with the next message (pasted or dropped).
    void addAiPendingImages(const QList<QImage>& images);
    void removeAiPendingImage(int index);
    void refreshAiAttachmentPanel();
    void appendAiChatImages(const QList<QImage>& previews);
    void answerAiChoice(const QString& answer);
    // 记录 AI 改变显示的工具调用（view.* / post.show_result / post.annotate_result），用于按回复还原视图。
    void recordAiViewToolCall(const gt::ai::ToolCall& call);
    QString captureAiViewSnapshotLinkHtml();
    void restoreAiViewSnapshot(int snapshotId);
    QWidget* buildSolverControlPanel();
    void attachSolverControlPanelToCurrentToolbar();
    QWidget* buildLeftInfoPanel();
    QWidget* buildUtilityRail();
    QWidget* buildContextInspectorPanel();
    // 几何工作区左侧的命令栏（代替项目浏览器，宽度为它的 1.5 倍）。
    QWidget* buildGeometryCommandPanel();
    QWidget* buildViewportPanel();
    QWidget* buildStatusBarPanel();
    void refreshContextInspector();
    QPushButton* createTabButton(const QString& text, bool checked = false);
    QToolButton* createUtilityRailButton(const QString& actionKey,
                                         const QString& iconKey,
                                         const QString& toolTip,
                                         QWidget* parent);
    void updateUtilityRailUi();
    void triggerUtilityAction(const QString& actionKey);
    void handleListOutput();
    QString buildListOutputText(const ListOptions& options) const;
    void showListOutputText(const QString& text);
    SceneViewportWidget::DisplayStyle loadViewportDisplayStyleSettings() const;
    void saveViewportDisplayStyleSettings(const SceneViewportWidget::DisplayStyle& style) const;
    void applyViewportDisplayStyleSettings();
    void populateModelTree();
    void populateTaskTree();
    void updateWorkspaceUi();
    void updateDesignTreeUi();
    void updateDesignModeUi();
    void updateTopSolverControls();
    void applyTopSolverControlsToCurrentTask();
    bool currentTaskSupportsTopSolverControls() const;
    void handleTopSolverAdvancedSettings();
    void resetTopSolverAdvancedOverrides();
    void applyTopSolverAdvancedOverrides(gt::analysis::FormFindingOptions* options) const;
    void applyTopSolverAdvancedOverrides(gt::analysis::DrivenSimulationOptions* options) const;
    // Solver settings of the design equilibrium task, for the optimizers' form
    // finding and static solves; loads are left to the caller.
    gt::analysis::FormFindingOptions optimizationSolverOptions() const;
    void handleTopSolverControlsChanged();
    void handleTopRunTask();
    QVector<int> selectedAnalysisTaskIdsForRun() const;
    QVector<int> selectedDesignTaskIdsForRun() const;
    bool startSelectedAnalysisTasksInBackground(const QVector<int>& taskIds);
    bool startSelectedDesignTasksInBackground(const QVector<int>& taskIds);
    void handleBackgroundSolveProgress(int jobId,
                                       const QString& statusText,
                                       const QString& summaryText,
                                       int stepIndex,
                                       int totalSteps,
                                       double xValue,
                                       double yValue,
                                       bool hasPoint,
                                       bool resetCurveBeforePoint = false,
                                       double rightYValue = std::numeric_limits<double>::quiet_NaN());
    void showBackgroundSolveMonitor();
    void updateBackgroundSolveStatusButton();
    void updateMembraneBackgroundProgress(bool running, int loopsDone, int loopCount);
    void requestBackgroundSolvesStop();
    void handleSolveMonitorStopRequested();
    void showSectionOptimizationMonitor();
    void updateWorkspaceChrome();
    void refreshSceneModelBindings(bool updateTreeModel = true);
    void refreshViewportPreviewOnly();
    void updateViewportOverlayLayout();
    void applyPostImportViewportDefaults();
    void refreshModelTreeView();
    void refreshTaskTreeView();
    void updateViewportExportButtonsUi();
    void updateAiConnectionStatus(const QString& text, const QColor& color);
    void updateAiTokenUsageLabel();
    void setAiActivity(const QString& title, const QString& detail, bool busy = true,
                       const QColor& color = QColor(101, 167, 244));
    void finishAiRequestStatus(QNetworkReply* reply, bool success, const gt::ai::TokenUsage& usage);
    void clearAiConversationHistory();
    void exportAiTrace();
    void recordAiTraceEvent(const QString& type, const QJsonObject& payload);
    void loadAiConnectionSettings();
    void saveAiConnectionSettings() const;
    void scheduleAiAutoConnect();
    void appendAiChatMessage(const QString& speaker, const QString& message);
    // running=true draws the "running" line of a command; the next line for
    // the same command replaces it while it is still the last thing shown.
    void appendAiToolStatusMessage(const QString& toolName,
                                   const QString& statusText,
                                   const QColor& accentColor,
                                   bool running = false);
    // Live preview of the reply being received (native tool calling): the
    // text so far, redrawn in place until the finished message replaces it.
    void showAiReplyStream(const QString& text);
    void discardAiReplyStream();
    void renderAiReplyStream();
    void removeAiReplyStreamBlock();
    void appendAiThinkingDelta(const QString& message);
    // Streamed model reasoning (a few characters per chunk) grows one block.
    void appendAiReasoningStream(const QString& delta, bool startNewBlock);
    void closeAiReasoningStream();
    QString aiEndpointUrl() const;
    QString aiModelsEndpointUrl() const;
    QString aiModelName() const;
    QString aiApiKey() const;
    bool aiUsesChatCompletionsEndpoint() const;
    QJsonObject buildAiRequestPayload(const QString& userMessage,
                                      const QStringList& guidePackHints = {},
                                      bool nativeTools = false) const;
    void sendAiRequest(const QString& userMessage,
                       bool connectionTest,
                       int agentLoopDepth = 0,
                       int networkRetry = 0,
                       const QStringList& guidePackHints = {});
    void processAiStreamChunk(QNetworkReply* reply, const QByteArray& chunk);
    void handleAiStreamReadyRead(QNetworkReply* reply);
    bool finalizeAiStreamIfComplete(QNetworkReply* reply, bool connectionTest, int agentLoopDepth);
    void scheduleAiResponseTextHandling(const QString& responseText,
                                        bool connectionTest,
                                        int agentLoopDepth,
                                        const QStringList& guidePackHints = {});
    void handleAiResponseText(const QString& responseText,
                              bool connectionTest,
                              int agentLoopDepth,
                              const QStringList& guidePackHints = {});
    void requestAiModelList(bool connectAfterLoad = false, int networkRetry = 0);
    void registerAiTools();
    void registerAiAssetTools();
    void registerAiTurnedPartTools(gt::ai::ToolRegistry& registry);
    void registerAiGeometryBridge();
    void registerAiAdvancedModelTools();
    void registerAiAnalysisTools();
    void registerAiAnalysisCreationTools();
    void registerAiCacheTools();
    void registerAiDiagnosticTools();
    void registerAiDesignWorkflowTools();
    void registerAiGeometryTools();
    void registerAiGuideTools();
    void registerAiLoadTools();
    void registerAiModelTools();
    void registerAiOptimizationTools();
    void registerAiPostTools();
    void registerAiConstructionTools();
    void registerAiProjectTools();
    void registerAiQueryTools();
    void registerAiSectionTools();
    void registerAiSelectionTools();
    void registerAiTemplateTools();
    void registerAiViewTools();
    QString aiToolPromptText() const;
    QString aiCapabilityGuideText() const;
    // Guide text of the given packs (optionally with the always-loaded files).
    QString aiGuideTextForPacks(const QStringList& packs, bool includeAlwaysLoad,
                                const QStringList& alreadyLoadedPacks = {}) const;
    QStringList aiKnownGuidePacks() const;
    QString aiCapabilityGuideExcerpt(const QString& query, int maxChars = 6000) const;
    // Guide packs suggested by the user's own words (never by program prompts).
    QStringList aiGuidePacksForRequest(const QString& userMessage,
                                       const QStringList& guidePackHints = {}) const;
    QStringList aiGuidePacksForTool(const QString& toolName) const;
    // Loads packs for the rest of the session. Packs are only ever added, in
    // a fixed order; a pack loaded mid-conversation is appended as a guide
    // message at the end, so the cached prompt prefix never changes.
    QStringList loadAiGuidePacks(const QStringList& packs);
    // Before each task request: budget, guide packs and history trimming.
    void prepareAiRequestContext(const QStringList& guidePackHints);
    int aiContextWindowTokens() const;
    void trimAiConversationMemory(qsizetype budgetChars);
    void appendAiConversationMemory(const QString& role, const QString& content,
                                    const std::vector<gt::ai::ImageAttachment>& images = {});
    void appendAiToolMemory(const QString& toolName, const gt::ai::ToolResult& result,
                            const QJsonObject& parameters = {});
    gt::ai::ToolResult cacheAiToolResultIfNeeded(const QString& toolName, const gt::ai::ToolResult& result,
                                                 const QJsonObject& parameters = {});
    void pruneAiToolCache(qint64 nowMsecs);
    void clearAiToolCache();
    void invalidateAiToolCache(const QString& reason = QString());
    QJsonObject aiToolCacheOverviewJson() const;
    gt::ai::ToolResult readAiToolCacheForTool(const QJsonObject& parameters);
    gt::ai::ToolResult clearAiToolCacheForTool(const QJsonObject& parameters);
    using AiTokenUsage = gt::ai::TokenUsage;
    AiTokenUsage extractAiTokenUsage(const QJsonObject& object) const;
    AiTokenUsage extractAiTokenUsageFromStream(const QByteArray& rawStream) const;
    bool continueAiImportIfNeeded(int agentLoopDepth, const QStringList& guidePackHints,
                                  const QString& toolResults = {});
    bool handleAiToolEnvelope(const QString& responseText,
                              int agentLoopDepth,
                              const QStringList& guidePackHints = {});
    void handleAiSettingsClicked();
    void handleAiConnectClicked();
    void handleAiSendClicked();
    // Stop the running agent loop: abort the request in flight and skip any
    // remaining tool calls. The task plan is kept so "继续" can resume it.
    void requestAiStop();
    // True (and the stop is reported once) when the user asked to stop.
    bool consumeAiStopRequest();
    bool isReadOnlyAiTool(const QString& toolName) const;
    // Guide contracts are required before a write tool runs only when the
    // tool has no declared parameter schema.
    bool aiToolNeedsGuideContract(const QString& toolName) const;
    // Native tool calls for ordinary tasks; smart import keeps the JSON envelope.
    bool aiNativeToolsActive() const;
    QString aiToolNameForWire(const QString& wireName) const;
    void resetAiProviderAdaptations();
    void handleAiReplyFinished(QNetworkReply* reply, bool connectionTest, int agentLoopDepth, int networkRetry);
    void handleAiModelListFinished(QNetworkReply* reply, bool connectAfterLoad = false, int networkRetry = 0);
    QImage captureViewportImageForExport(const SceneViewportWidget::DisplayStyle& style,
                                         const QSize& outputSize,
                                         const ViewportExportSettings* settings = nullptr);
    bool exportViewportAnimationMp4(const QString& filePath,
                                    const ViewportExportSettings& settings,
                                    QString* errorMessage,
                                    bool showProgress = true);
    void displayDynamicFrame(int sliderValue, double fraction);
    QImage renderMovieFrame(const ViewportExportSettings& settings, const QSize& size,
                            double progress);
    bool saveProjectToPath(const QString& filePath);
    // 打开 MGT/IGES/APDL 时的转换结果：title 是日志窗口标题（.cgcs/TXT 为空），log 是转换日志。
    struct ModelFileConversion {
        QString title;
        QString log;
    };
    // 打开任意支持的文件：.cgcs 是完整工程；TXT/MGT/IGES/ANSYS APDL 读成只含结构模型的新工程，
    // 保存时再选 .cgcs。forceApdl：非 .cgcs 文件一律按 APDL 读（打开对话框选了 ANSYS 类型）。
    bool openModelFile(const QString& filePath, bool forceApdl, QString* errorMessage, ModelFileConversion* conversion);
    struct BackgroundModelOpen;
    void finishBackgroundModelOpen(const std::shared_ptr<BackgroundModelOpen>& job);
    void cancelBackgroundModelOpen();
    void updateBackgroundModelOpenProgress();
    // Installs a read workspace as the current project; false (project unchanged) if the
    // construction APP refuses to close. workspace then holds the previous project.
    bool installProjectWorkspace(gt::io::ProjectWorkspace& workspace, const QString& filePath, QString* errorMessage);
    void exchangeProjectWorkspace(gt::io::ProjectWorkspace& workspace);
    // A replaced or abandoned project can take seconds to free (big result sets): free it on a
    // pool thread. QCoreApplication waits for the pool on exit.
    static void releaseWorkspaceInBackground(gt::io::ProjectWorkspace&& workspace);
    void closeModellingCreationManagers();
    void pushModellingUndoSnapshot();
    void discardLatestModellingUndoSnapshot();
    void clearModellingUndoHistory();
    enum class ModellingMutationImpact {
        StructuralInvalidating,
        AnalysisInputOnly,
        GroundEnvironment,
        DisplayOnly
    };
    bool confirmAndPrepareModellingMutation(const QString& title = QString(),
                                            bool skipConfirmation = false);
    bool prepareNonInvalidatingModellingMutation();
    bool prepareModellingMutation(ModellingMutationImpact impact,
                                  const QString& title = QString(),
                                  bool skipConfirmation = false);
    // The checks and the result-clearing question of a structural edit, without starting it:
    // for background edits that are written back later with prepareModellingMutation(…, true).
    bool confirmStructuralModellingChange(const QString& title);
    bool confirmAndPrepareDesignMutation(const QString& title = QString(),
                                         bool skipConfirmation = false);
    void clearDesignAndAnalysisResultsAfterModellingMutation();
    void clearAnalysisResultsAfterDesignMutation();
    void syncAnalysisInputsAfterLoadMutation();
    void ensureDesignedModelAnalysisInputsSynchronized();
    void synchronizeDesignedModelAfterModellingMutation(ModellingMutationImpact impact);
    void completeModellingMutation(ModellingMutationImpact impact);
    bool hasAnyDesignResultData() const;
    bool hasAnyAnalysisResultData() const;
    void updateProjectFileLabel();
    void updateTopContextBar();
    QString currentModelSourceText() const;
    QString currentAnalysisBaselineSourceText() const;
    void markProjectDirty();
    bool confirmDiscardUnsavedChanges(const QString& title, const QString& message);
    bool createProjectFromImport(const QJsonObject& model, QString* errorMessage, bool* cancelled);
    void updateSelectionStatusText();
    void setStatusOverrideText(const QString& text);
    void clearStatusOverrideText();
    // 关闭所有监听绘图区单击的建模工具（创建节点/单元/约束/荷载/膜、实体建模、子节点编辑），
    // 新的绘图区点选命令开始前调用，免得一次单击被两个工具处理。
    void closeViewportPickTools();
    void clearViewportSelection();
    void refreshViewportSelectionVisuals();
    void clearLargeViewportElementSelection();
    void setLargeViewportSelection(const QVector<int>& ownerIds,
                                   const QVector<int>& elementIds,
                                   const QVector<int>& beamElementIds,
                                   const QVector<int>& subnodeIds,
                                   const QVector<int>& constraintIds = {});
    void setLargeViewportLineSelection(const QVector<int>& elementIds,
                                       const QVector<int>& subnodeIds);
    void setLargeViewportBeamSelection(const QVector<int>& beamElementIds,
                                       const QVector<int>& subnodeIds);
    void syncModelTreeSelectionFromSubnodes(const QVector<int>& subnodeIds);
    void selectModelTreeItems(const QVector<ModelTreeModel::ItemRef>& itemRefs,
                              bool clearExisting = true,
                              bool scrollToFirst = true);
    QVector<ModelTreeModel::ItemRef> currentSelectedItemRefs() const;
    void updateViewportDisplayOptions();
    void applyViewportRenderSettings(const gt::rendering::RenderSettings& settings,
                                     bool persist, bool initializing = false);
    void editViewportRenderSettings();
    bool assetEditingBusy() const;
    void editAssetAppearance();
    void applyBodyAppearance(const BodyAppearanceEditor& editor);
    void finishAssetChanges(bool physicsChanged);
    void synchronizeAssetAppearances(const gt::model::GuiModel& previous, const gt::model::GuiModel& next);
    QVector<int> selectedTreeSubnodeIds() const;
    QVector<int> currentValidSuperElementSubnodeSelection() const;
    void openSuperElementDialog(int editSuperElementId = 0);
    void updateSuperElementDialogSelection(const QVector<int>& preferredSubnodeIds = {});
    void addSuperElementPickedSubnodes(const QVector<int>& subnodeIds,
                                       Qt::KeyboardModifiers modifiers = Qt::NoModifier);
    void removeSelectedSuperElementDialogSubnodes();
    void highlightSuperElementDialogListSelection();
    void startSuperElementSubnodePick();
    void acceptSuperElementDialog();
    void clearSuperElementDialogState();
    QVector<int> currentValidBeamEndpointSelection() const;
    void openBeamElementDialog(int editBeamElementId = 0);
    void updateBeamElementDialogSelection(const QVector<int>& preferredSubnodeIds = {});
    void addBeamElementPickedSubnode(int subnodeId);
    void startBeamElementSubnodePick();
    void acceptBeamElementDialog();
    void clearBeamElementDialogState();
    QVector<int> selectedElementIds() const;
    QVector<int> selectedBeamElementIds() const;
    void deactivateFormatBrush(bool announce = true);
    void applyFormatBrushToPicked(const QVector<int>& elementIds,
                                  const QVector<int>& beamElementIds);
    // AI 读取选择集用：混合选择（节点+单元等）时 selectedElementIds() 整体返回空，
    // 这两个版本改为跳过非单元行、容忍混合选择。
    QVector<int> aiSelectedLineElementIds() const;
    QVector<int> aiSelectedBeamElementIds() const;
    QVector<int> selectedElementGroupIds() const;
    QVector<int> selectedLoadIds() const;
    QVector<int> selectedConstraintIds() const;
    std::pair<int, int> preferredElementSubnodes() const;
    ModelTreeModel::ItemRef currentModelTreeItemRef() const;
    QVector<int> selectedOwnerNodeIds() const;
    void rebuildLoadDisplayMenu();
    void rebuildGroundDisplayMenu();
    void rebuildMembraneDisplayMenu();
    QString describeOwnerSelection(const QVector<int>& ownerIds) const;
    const gt::model::GuiModel* activeSceneModel() const;
    const gt::model::GuiModel* activeTreeModel() const;
    bool hasAvailableDesignedModel() const;
    bool applyDesignedModelToModelling();
    const gt::model::GuiModel* designedModel();
    const gt::model::GuiModel* designedModel() const;
    bool isDesignedModelModellingBaseline() const;
    void resetDesignedModelToModellingBaseline();
    void ensureDesignedModelBaseline();
    QString currentDesignWorkflowKey() const;
    bool hasDesignedModelForWorkflow(const QString& workflowKey) const;
    bool hasAnalysisReadyDesignedModel() const;
    const gt::model::GuiModel* analysisBaselineModel();
    const gt::model::GuiModel* analysisBaselineModel() const;
    const gt::design::ParameterDesignState* designedModelOwnerState() const;
    gt::design::ParameterDesignState* designStateForWorkflow(const QString& workflowKey);
    const gt::design::ParameterDesignState* designStateForWorkflow(const QString& workflowKey) const;
    void syncWorkflowDesignModelState(const QString& workflowKey,
                                      const gt::model::GuiModel* model,
                                      bool hasModel);
    bool ensureAnalysisPrerequisite(const QString& title);
    void setDesignedModel(const gt::model::GuiModel& model,
                          const QString& workflowKey,
                          const QString& stageKey);
    void setDesignedModel(gt::model::GuiModel&& model,
                          const QString& workflowKey,
                          const QString& stageKey);
    void clearDesignedModel();
    void clearDesignedModelOwnedBy(const QString& workflowKey);
    static void clearDesignTaskRuntimeData(gt::design::ParameterDesignTask& task);
    static bool designTaskHasRuntimeData(const gt::design::ParameterDesignTask& task);
    bool prepareDesignTaskExecution(gt::design::ParameterDesignTask& task,
                                    const QString& workflowKey,
                                    bool resetDesignedModelToModelling,
                                    bool clearAnalysisResults,
                                    const QString& confirmationTitle = QString(),
                                    const QString& confirmationMessage = QString());
    const gt::design::ParameterDesignState& currentDesignState() const;
    gt::design::ParameterDesignState& currentDesignState();
    void ensureTopologyWorkflow();
    void ensureParameterWorkflow();
    void ensureShapeWorkflow();
    void resetTopologyDesignState(bool clearDesignModel = true);
    void resetParameterDesignState(bool clearDesignModel = true);
    void resetShapeDesignState(bool clearDesignModel = true);
    gt::design::ParameterDesignTask* findParameterDesignTask(int taskId);
    const gt::design::ParameterDesignTask* findParameterDesignTask(int taskId) const;
    gt::design::ParameterDesignTask* selectedParameterDesignTask();
    const gt::design::ParameterDesignTask* selectedParameterDesignTask() const;
    bool executeTopologyFindingTask(gt::design::ParameterDesignTask& task);
    bool startBackgroundTopologyFindingTask(gt::design::ParameterDesignTask& task);
    bool applyTopologyFindingResult(int taskId,
                                    gt::analysis::TopologyFindingResult&& result,
                                    gt::model::GuiModel&& designedModel);
    bool executeTopologyForceFindingTask(gt::design::ParameterDesignTask& task);
    bool executeTopologyForceOptimizationTask(gt::design::ParameterDesignTask& task);
    bool executeTopologyFormFindingTask(gt::design::ParameterDesignTask& task);
    bool executeTopologyStabilityTask(gt::design::ParameterDesignTask& task);
    bool executeDesignStabilityTask(gt::design::ParameterDesignTask& task,
                                    const QString& workflowKey,
                                    gt::design::ParameterDesignState& designState,
                                    const QString& monitorTitle,
                                    const QString& statusPrefix);
    bool startBackgroundDesignFormFindingTask(gt::design::ParameterDesignTask& task,
                                              const QString& workflowKey,
                                              gt::design::ParameterDesignState& designState,
                                              const QString& monitorTitle,
                                              const QString& statusPrefix);
    bool executeParameterInitialLagrangeTask(gt::design::ParameterDesignTask& task);
    bool executeParameterFormFindingTask(gt::design::ParameterDesignTask& task);
    bool executeParameterStabilityTask(gt::design::ParameterDesignTask& task);
    bool executeShapeForceFindingTask(gt::design::ParameterDesignTask& task);
    bool executeShapeForceOptimizationTask(gt::design::ParameterDesignTask& task);
    bool executeShapeFormFindingTask(gt::design::ParameterDesignTask& task);
    bool executeShapeStabilityTask(gt::design::ParameterDesignTask& task);
    gt::analysis::AnalysisTask* findAnalysisTask(int taskId);
    const gt::analysis::AnalysisTask* findAnalysisTask(int taskId) const;
    gt::analysis::AnalysisTask* selectedAnalysisTask();
    const gt::analysis::AnalysisTask* selectedAnalysisTask() const;
    bool executeStaticAnalysisTask(gt::analysis::AnalysisTask& task);
    bool startBackgroundStaticAnalysisTask(gt::analysis::AnalysisTask& task);
    bool startBackgroundDynamicAnalysisTask(gt::analysis::AnalysisTask& task, QString* launchError = nullptr);
    bool startBackgroundModalAnalysisTask(gt::analysis::AnalysisTask& task);
    bool startBackgroundGlobalStabilityTask(gt::analysis::AnalysisTask& task);
    bool startBackgroundDesignStabilityTask(gt::design::ParameterDesignTask& task,
                                            const QString& workflowKey,
                                            gt::design::ParameterDesignState& designState,
                                            const QString& monitorTitle,
                                            const QString& statusPrefix);
    bool startBackgroundDrivenSimulationTask(gt::analysis::AnalysisTask& task);
    bool executeDrivenSimulationTask(gt::analysis::AnalysisTask& task);
    bool executeModalAnalysisTask(gt::analysis::AnalysisTask& task);
    bool executeDynamicAnalysisTask(gt::analysis::AnalysisTask& task);
    bool editDrivenSimulationTask(gt::analysis::AnalysisTask& task);
    bool editModalAnalysisTask(gt::analysis::AnalysisTask& task);
    bool editDynamicAnalysisTask(gt::analysis::AnalysisTask& task,
                                 bool useAutomaticOutputStrideDefault = false);
    bool openDrivenResponseCurveDialog(gt::analysis::AnalysisTask& task);
    bool openDynamicResponseCurveDialog(gt::analysis::AnalysisTask& task);
    bool openStaticFrictionTableDialog(gt::analysis::AnalysisTask& task);
    void ensureDefaultAnalysisTasks();
    void resetAnalysisTaskState(bool clearTasks = false);
    QVector<DrivenBaseTaskRef> availableDrivenBaseTasks() const;
    QVector<DrivenElementOption> availableDrivenElements() const;
    DrivenElementOption drivenElementOptionForId(int elementId) const;
    DrivenElementOption drivenElementOptionForSegment(int elementId, int segmentIndex) const;
    bool resolveDrivenBaseTaskSource(const gt::analysis::DrivenSimulationOptions& options,
                                     gt::analysis::FormFindingResult* resultOut,
                                     gt::model::GuiModel* modelOut,
                                     QString* errorMessage = nullptr) const;
    bool resolveStaticBaseResult(gt::analysis::FormFindingResult* resultOut,
                                 gt::model::GuiModel* modelOut,
                                 QString* errorMessage = nullptr) const;
    const gt::analysis::DrivenSimulationStepResult* selectedDrivenPreviewStep(const gt::analysis::AnalysisTask& task) const;
    int selectedDrivenPreviewStepIndex(const gt::analysis::AnalysisTask& task,
                                       bool preferSliderOverride = true) const;
    const gt::analysis::AnalysisTask::StaticStepResult* selectedStaticPreviewStep(const gt::analysis::AnalysisTask& task) const;
    int selectedStaticPreviewStepIndex(const gt::analysis::AnalysisTask& task,
                                       bool preferSliderOverride = true) const;
    const gt::model::GuiModel* previewModelForDrivenStep(const gt::analysis::AnalysisTask& task,
                                                         const gt::analysis::DrivenSimulationStepResult& step) const;
    const gt::model::GuiModel* previewModelForStaticStep(const gt::analysis::AnalysisTask& task,
                                                         const gt::analysis::AnalysisTask::StaticStepResult& step) const;
    void clearAnalysisPreviewCache() const;
    void resetDrivenPreviewRangeCache() const;
    double cachedMaxAbsElementForceForDrivenSteps(const gt::analysis::AnalysisTask& task) const;
    double cachedMaxAbsStressForDrivenSteps(const gt::analysis::AnalysisTask& task) const;
    double cachedMaxAbsBeamMomentForDrivenSteps(const gt::analysis::AnalysisTask& task,
                                                const QString& component) const;
    double cachedMaxDisplacementForDrivenSteps(const gt::analysis::AnalysisTask& task,
                                               const gt::model::GuiModel* referenceModel) const;
    void updateDrivenAnimationUi();
    void stopDrivenAnimation();
    double viewportAnimationSpeedMultiplier() const;
    bool viewportAnimationReverseEnabled() const;
    void updateViewportAnimationTimerInterval();
    SolveMonitorDialog* ensureSolveMonitorDialog();
    void beginSolveMonitorSession(const QString& title,
                                  const QString& statusText,
                                  const QString& summaryText,
                                  const QString& xLabel,
                                  const QString& yLabel,
                                  bool logScale,
                                  bool multiSeries = false);
    void finishSolveMonitorSession(const QString& statusText,
                                   const QString& summaryText);
    struct AnalysisPreviewText {
        QVector3D modelPoint = QVector3D(0.0f, 0.0f, 0.0f);
        QString label;
        QColor color = QColor(248, 244, 250);
        int elementId = 0;
        bool showWithGround = false;
        bool showArrow = false;
        QVector3D arrowVector = QVector3D(0.0f, 0.0f, 0.0f);
        QColor arrowColor = QColor();
    };
    struct AnalysisPreviewMarker {
        int subnodeId = 0;
        QString label;
        QColor color = QColor(244, 126, 255);
    };
    struct AnalysisPreviewSegment {
        int startSubnodeId = 0;
        int endSubnodeId = 0;
        QColor color = QColor(244, 126, 255);
        Qt::PenStyle style = Qt::SolidLine;
    };
    struct AnalysisGroundReaction {
        int subnodeId = 0;
        QVector3D point = QVector3D(0.0f, 0.0f, 0.0f);
        double force = 0.0;
    };
    struct AnalysisScalarStyle {
        using BeamStressState = SceneViewportWidget::ElementScalarStyle::BeamStressState;
        bool enabled = false;
        double maxAbsValue = 0.0;
        double displayMinValue = 0.0;
        double displayMaxValue = 0.0;
        std::unordered_map<int, double> valuesByElementId;
        std::unordered_map<long long, double> valuesByElementSegmentKey;
        std::unordered_map<int, BeamStressState> beamStressById;
        QString label = QStringLiteral("Value");
    };
    struct AnalysisNodalScalarStyle {
        bool enabled = false;
        bool signedValues = false;
        double maxValue = 0.0;
        double displayMinValue = 0.0;
        double displayMaxValue = 0.0;
        std::unordered_map<int, double> valuesBySubnodeId;
        QString label = QStringLiteral("位移");
    };
    struct AnalysisPreviewConfig {
        const gt::model::GuiModel* sceneModel = nullptr;
        const gt::model::GuiModel* treeModel = nullptr;
        const gt::model::GuiModel* referenceModel = nullptr;
        const gt::model::GuiModel* projectionAnchorModel = nullptr;
        QVector<AnalysisPreviewText> previewTexts;
        AnalysisScalarStyle scalarStyle;
        AnalysisNodalScalarStyle nodalScalarStyle;
        QVector<AnalysisPreviewMarker> previewMarkers;
        QVector<AnalysisPreviewSegment> previewSegments;
        QVector<AnalysisGroundReaction> groundReactions;
        // Several layouts side by side (topology post-processing); empty for a single view.
        QVector<SceneViewportWidget::GalleryPanel> galleryPanels;
    };
    AnalysisPreviewConfig buildAnalysisPreviewConfig() const;
    void applySelectedElementScalarRange(AnalysisPreviewConfig* config) const;
    void refreshPreviewForSelectionScalarRange();
    AnalysisNodalScalarStyle buildDisplacementScalarStyle(const gt::model::GuiModel& deformedModel,
                                                          const gt::model::GuiModel* referenceModel,
                                                          const QString& component,
                                                          double maxOverride = 0.0) const;
    void appendLineElementForcePreview(const gt::model::GuiModel& sceneModel,
                                       const gt::model::Element& element,
                                       const gt::analysis::FormFindingResult& result,
                                       std::size_t fallbackIndex,
                                       AnalysisPreviewConfig* config) const;
    void appendStressPreview(const gt::model::GuiModel& sceneModel,
                             const gt::analysis::FormFindingResult& result,
                             AnalysisPreviewConfig* config,
                             double maxOverride = 0.0) const;
    void appendDisplacementPreviewTexts(const gt::model::GuiModel& deformedModel,
                                        const gt::model::GuiModel* referenceModel,
                                        const QString& component,
                                        QVector<AnalysisPreviewText>* previewTexts) const;
    void appendNodalScalarPreviewTexts(
        const gt::model::GuiModel& sceneModel,
        const std::unordered_map<int, double>& valuesBySubnodeId,
        QVector<AnalysisPreviewText>* previewTexts) const;
    void appendElementScalarPreviewTexts(
        const gt::model::GuiModel& sceneModel,
        const std::unordered_map<int, double>& valuesByElementId,
        QVector<AnalysisPreviewText>* previewTexts) const;
    void appendSlidingDirectionPreview(const gt::analysis::AnalysisTask& task,
                                       const gt::model::GuiModel& sceneModel,
                                       int stepIndex,
                                       AnalysisPreviewConfig* config) const;
    bool selectedAnalysisTaskHasSlidingResults() const;
    void applyBeamMomentPreview(const gt::model::GuiModel& model,
                                const gt::analysis::FormFindingResult& result,
                                const QString& component,
                                AnalysisPreviewConfig* config,
                                double maxOverride = 0.0) const;
    QVector<AnalysisGroundReaction> groundReactionsForResult(
        const gt::model::GuiModel& model,
        const gt::analysis::FormFindingResult& result,
        bool groundContactConsidered) const;

    QWidget* centralRoot_ = nullptr;
    QWidget* titleDragBar_ = nullptr;
    QStackedWidget* topToolbarStack_ = nullptr;
    QWidget* leftInfoPanel_ = nullptr;
    QWidget* utilityRail_ = nullptr;
    QWidget* contextInspectorPanel_ = nullptr;
    QVBoxLayout* utilityRailLayout_ = nullptr;
    QButtonGroup* workspaceTabGroup_ = nullptr;
    QButtonGroup* designTreeModeGroup_ = nullptr;
    QButtonGroup* designModeGroup_ = nullptr;
    QLabel* projectFileLabel_ = nullptr;
    QLabel* leftPanelTitleLabel_ = nullptr;
    QLineEdit* projectSearchEdit_ = nullptr;
    QLabel* inspectorContextLabel_ = nullptr;
    QWidget* inspectorPropertyCard_ = nullptr;
    BodyAppearanceEditor* inspectorBodyAppearance_ = nullptr;
    QLabel* inspectorEmptyLabel_ = nullptr;
    QVector<QLabel*> inspectorPropertyNameLabels_;
    QVector<QLabel*> inspectorPropertyValueLabels_;
    QPushButton* inspectorEditButton_ = nullptr;
    QWidget* designTreeToggleBar_ = nullptr;
    QToolButton* designTaskTreeToggleBtn_ = nullptr;
    QToolButton* designModelTreeToggleBtn_ = nullptr;
    QLabel* statusTextLabel_ = nullptr;
    QToolButton* designTopologyBtn_ = nullptr;
    QToolButton* designParameterModeBtn_ = nullptr;
    QToolButton* designShapeModeBtn_ = nullptr;
    QToolButton* utilityNewBtn_ = nullptr;
    QToolButton* utilityOpenBtn_ = nullptr;
    QToolButton* utilitySaveBtn_ = nullptr;
    QToolButton* utilitySaveAsBtn_ = nullptr;
    QToolButton* utilityListBtn_ = nullptr;
    // 格式刷：source 参数在激活时快照进 batch update，之后每次点选/框选即应用。
    QToolButton* formatBrushBtn_ = nullptr;
    bool formatBrushActive_ = false;
    bool formatBrushBeamSource_ = false;
    int formatBrushSourceId_ = 0;
    gt::model::LineElementBatchUpdate formatBrushLineUpdate_;
    gt::model::BeamElementBatchUpdate formatBrushBeamUpdate_;
    QToolButton* utilityViewSettingsBtn_ = nullptr;
    QToolButton* utilityToolboxBtn_ = nullptr;
    QToolButton* utilityMoveBtn_ = nullptr;
    QToolButton* utilityMeasureBtn_ = nullptr;
    QToolButton* utilityCopyBtn_ = nullptr;
    QToolButton* utilityGroupBtn_ = nullptr;
    QToolButton* utilityEditBtn_ = nullptr;
    QToolButton* utilityDeleteBtn_ = nullptr;
    QToolButton* utilityDeleteUnusedNodesBtn_ = nullptr;
    QToolButton* utilityClearBtn_ = nullptr;
    QWidget* solverControlPanel_ = nullptr;
    QComboBox* topSolverAlgorithmCombo_ = nullptr;
    QLineEdit* topSolverToleranceEdit_ = nullptr;
    QCheckBox* topSolverAutoToleranceCheck_ = nullptr;
    QToolButton* topSolverAdvancedBtn_ = nullptr;
    bool topSolverToleranceEdited_ = false;
    QToolButton* topRunBtn_ = nullptr;
    QHBoxLayout* modellingToolbarLayout_ = nullptr;
    QHBoxLayout* designToolbarLayout_ = nullptr;
    QHBoxLayout* analysisToolbarLayout_ = nullptr;
    QHBoxLayout* aiToolbarLayout_ = nullptr;
    QHBoxLayout* solverControlHostLayout_ = nullptr;
    QTreeView* modelTree_ = nullptr;
    QTreeWidget* taskTree_ = nullptr;
    QLabel* statusIconLabel_ = nullptr;
    QLabel* statusSelectionLabel_ = nullptr;
    QLabel* statusUnitsLabel_ = nullptr;
    QLabel* statusSourceLabel_ = nullptr;
    QToolButton* aiDockToggleBtn_ = nullptr;
    QToolButton* backgroundSolveStatusBtn_ = nullptr;
    QProgressBar* membraneProgressBar_ = nullptr;
    QToolButton* membraneCancelBtn_ = nullptr;
    QProgressBar* modelOpenProgressBar_ = nullptr;
    QToolButton* modelOpenCancelBtn_ = nullptr;
    QTimer* modelOpenProgressTimer_ = nullptr;
    std::shared_ptr<BackgroundModelOpen> backgroundModelOpen_;
    QDockWidget* aiDock_ = nullptr;
    QDockWidget* toolboxDock_ = nullptr;
    QLineEdit* toolboxSearchEdit_ = nullptr;
    QButtonGroup* toolboxCategoryGroup_ = nullptr;
    QVector<QWidget*> toolboxToolCards_;
    QWidget* aiChatPanel_ = nullptr;
    QWidget* aiPlanPanel_ = nullptr;
    QToolButton* aiPlanToggleBtn_ = nullptr;
    QLabel* aiPlanStepsLabel_ = nullptr;
    bool aiPlanCollapsed_ = false;
    // 实际是 QTextBrowser（cgcs: 链接可点），按 QTextEdit 使用。
    QTextEdit* aiConversationEdit_ = nullptr;
    QWidget* aiFollowUpPanel_ = nullptr;
    QStringList aiLastTurnTools_;
    bool aiLastTurnHadNonConverged_ = false;
    QWidget* aiChoicePanel_ = nullptr;
    struct AiPendingImage {
        gt::ai::ImageAttachment attachment;
        QImage preview; // small copy for the strip above the input and the chat
    };
    std::vector<AiPendingImage> aiPendingImages_;
    QWidget* aiAttachmentPanel_ = nullptr;
    int aiNextChatImageId_ = 1;
    struct AiViewSnapshot {
        std::vector<gt::ai::ToolCall> calls;
        SceneViewportWidget::CameraState camera;
    };
    // 自上次 view.clear_highlights 以来 AI 的显示调用；有变化时下一条 AI 回复记一份快照并附“还原视图”链接。
    std::vector<gt::ai::ToolCall> aiViewReplayLog_;
    bool aiViewLogChanged_ = false;
    std::map<int, AiViewSnapshot> aiViewSnapshots_;
    int aiNextViewSnapshotId_ = 1;
    QToolButton* aiCameraLockBtn_ = nullptr;
    bool aiAllowCameraControl_ = true;
    QToolButton* aiExportTraceBtn_ = nullptr;
    QToolButton* aiClearHistoryBtn_ = nullptr;
    QString aiDisplayedThinkingText_;
    int aiReasoningStreamEnd_ = -1; // document length right after the last reasoning chunk
    // Live reply preview: where its block starts, and the document length
    // right after it was drawn.
    int aiReplyStreamStart_ = -1;
    int aiReplyStreamEnd_ = -1;
    QString aiReplyStreamText_;
    bool aiReplyStreamPending_ = false;
    bool aiReplyStreamTimerArmed_ = false;
    qint64 aiReplyStreamRenderedMs_ = 0;
    // The "running" line of the command in progress, same convention.
    int aiToolStatusStart_ = -1;
    int aiToolStatusEnd_ = -1;
    QString aiToolStatusTool_;
    QPlainTextEdit* aiInputEdit_ = nullptr;
    QLineEdit* aiUrlEdit_ = nullptr;
    QLineEdit* aiApiKeyEdit_ = nullptr;
    QComboBox* aiModelCombo_ = nullptr;
    QPushButton* aiSettingsBtn_ = nullptr;
    QPushButton* aiConnectBtn_ = nullptr;
    QPushButton* aiSendBtn_ = nullptr;
    gt::ai::StatusState aiStatus_;
    gt::ai::ImportTask aiImportTask_;
    gt::ai::AgentTask aiAgentTask_;
    // The request currently in flight, so a user stop can abort it.
    QPointer<QObject> aiActiveReply_;
    bool aiStopRequested_ = false;
    QStringList aiQueuedSteerMessages_;
    // Adaptive request budgets: the history budget follows the model's
    // context window and shrinks when a provider rejects the request as too
    // long (for that model only); max_tokens adopts the provider limit.
    qsizetype aiHistoryBudgetChars_ = 300000;
    bool aiHistoryBudgetReduced_ = false;
    QString aiHistoryBudgetModel_;
    int aiContextWindowTokensK_ = 0;         // user setting; 0 = from the model name
    int aiMaxOutputTokens_ = 100000;
    // Native function calling: structured transcript (assistant tool calls
    // paired with tool results) and the turn parsed from the last reply.
    gt::ai::NativeTranscript aiNativeTranscript_;
    gt::ai::NativeTurn aiPendingNativeTurn_;
    bool aiNativeToolCallsEnabled_ = true;   // user setting
    // Stream the model's full chain of thought into the chat (off: status line only).
    bool aiShowReasoning_ = false;
    bool aiNativeToolsUnsupported_ = false;  // server rejected tools: text protocol
    // Parameter adaptations learned from provider errors (reset on model change).
    bool aiUseMaxCompletionTokens_ = false;
    bool aiOmitTemperature_ = false;
    // The model rejected image input: images stay in the conversation but
    // are replaced by a note when sending, until the model changes.
    bool aiImageInputUnsupported_ = false;
    gt::ai::StatusWidget* aiStatusWidget_ = nullptr;
    QNetworkAccessManager* aiNetworkManager_ = nullptr;
    gt::ai::ToolRegistry aiToolRegistry_;
    struct AiConversationMemoryTurn {
        QString role;
        QString content;
        QStringList guidePacks; // role "guide"
        std::vector<gt::ai::ImageAttachment> images; // role "user"
    };
    struct AiToolCacheEntry {
        QString id;
        QString toolName;
        QJsonObject parameters; // the original call, re-run when a query entry is stale or evicted
        QString message;
        QJsonObject data;
        QJsonObject summary;
        qsizetype approxBytes = 0;
        int modelRevision = 0;
        qint64 createdMsecs = 0;
        qint64 lastAccessMsecs = 0;
    };
    QVector<AiConversationMemoryTurn> aiConversationMemory_;
    QVector<AiToolCacheEntry> aiToolCache_;
    // Entries evicted for capacity or age, without their data: a later
    // cache.read re-runs a query, or reports which call the record came from.
    QVector<AiToolCacheEntry> aiToolCacheEvicted_;
    QString aiSessionSummary_;
    QDateTime aiTraceSessionStartedAt_;
    QJsonArray aiTraceEvents_;
    // Guide packs loaded in this conversation, in load order (append-only).
    QStringList aiLoadedGuidePacks_;

    int aiConsecutiveToolFailureRetries_ = 0;
    int aiToolCacheSequence_ = 0;
    int aiToolCacheClearedThrough_ = 0; // ids up to this sequence were cleared
    int aiToolCacheModelRevision_ = 0;
    ModelTreeModel* modelTreeModel_ = nullptr;
    QWidget* viewportHost_ = nullptr;
    QWidget* viewportAnimationPanel_ = nullptr;
    QWidget* viewportExportPanel_ = nullptr;
    QWidget* viewportViewCube_ = nullptr;
    QToolButton* viewportExportImageButton_ = nullptr;
    QToolButton* viewportExportMp4Button_ = nullptr;
    QLabel* viewportAnimationLabel_ = nullptr;
    QLabel* viewportMetaLabel_ = nullptr;
    QSlider* viewportAnimationSlider_ = nullptr;
    QToolButton* viewportAnimationPlayButton_ = nullptr;
    QToolButton* viewportAnimationReverseButton_ = nullptr;
    QComboBox* viewportAnimationSpeedCombo_ = nullptr;
    QComboBox* viewportAnimationResultCombo_ = nullptr; // 动力动画：位移/内力/原色
    QComboBox* viewportAnimationScaleCombo_ = nullptr; // 动力动画位移放大倍数
    double dynamicAnimationScale_ = 1.0;
    QElapsedTimer dynamicPlaybackClock_;
    QList<double> drivenPlaybackTimes_;
    double drivenPlaybackFraction_ = 0.;
    void setPlaybackSpeed(double speed);
    QTimer* viewportAnimationTimer_ = nullptr;
    QWidget* viewportViewToolRail_ = nullptr;
    QButtonGroup* viewportToolGroup_ = nullptr;
    QVector<QToolButton*> viewportOverlayButtons_;
    QToolButton* viewportActualSectionButton_ = nullptr;
    QToolButton* viewportLoadDisplayButton_ = nullptr;
    QMenu* viewportLoadDisplayMenu_ = nullptr;
    QToolButton* viewportMembraneDisplayButton_ = nullptr;
    QMenu* viewportMembraneDisplayMenu_ = nullptr;
    QToolButton* viewportGroundDisplayButton_ = nullptr;
    QMenu* viewportGroundDisplayMenu_ = nullptr;
    QToolButton* viewportSlidingDisplayButton_ = nullptr;
    QSet<int> visibleViewportLoadGroupIds_;
    bool showViewportGroundReactions_ = true;
    bool showViewportMembranePrincipalDirections_ = false;
    QString viewportMembraneContourComponentKey_ = QStringLiteral("N1");
    SceneViewportWidget* viewport_ = nullptr;
    ConstraintCreationManager* constraintCreationManager_ = nullptr;
    ElementCreationManager* elementCreationManager_ = nullptr;
    LoadCreationManager* loadCreationManager_ = nullptr;
    MembraneCreationManager* membraneCreationManager_ = nullptr;
    NodePlacementManager* nodePlacementManager_ = nullptr;
    gt::geometry::GeometryViewLayer* geometryLayer_ = nullptr;
    gt::geometry::GeometryWorkbench* geometryWorkbench_ = nullptr;
    QWidget* geometryCommandPanel_ = nullptr;
    QHash<QString, QToolButton*> geometryCommandButtons_;
    QSet<int> geometryHiddenOwnerIds_;
    QSet<int> geometryHiddenSubnodeOwnerIds_;
    std::vector<std::vector<QVector3D>> geometryReferenceLines_;
    bool geometryStateLoading_ = false;
    bool geometryReconciling_ = false;
    bool geometryReconcileQueued_ = false;
    // 生成刚体失败的实体（版本 + 设置）：同一版本不反复重试、不反复报错。
    QHash<int, QString> geometryBodyFailureKeys_;
    QHash<int, size_t> geometryMeshFailures_;
    // 线对象的折线（按对象与版本缓存）。
    QHash<QPair<int, qint64>, std::vector<std::vector<QVector3D>>> geometryWireCache_;
    SubnodeEditManager* subnodeEditManager_ = nullptr;
    QPointer<QDialog> superElementDialog_;
    QPointer<QLineEdit> superElementNameEdit_;
    QPointer<QLabel> superElementInfoLabel_;
    QPointer<QListWidget> superElementSubnodeList_;
    QPointer<QPlainTextEdit> superElementMatrixEdit_;
    QPointer<QPushButton> superElementImportButton_;
    QPointer<QPushButton> superElementResetButton_;
    QPointer<QPushButton> superElementRemoveSubnodesButton_;
    QPointer<QPushButton> superElementOkButton_;
    QMetaObject::Connection superElementSubnodePickConnection_;
    QVector<int> superElementDialogSubnodeIds_;
    QVector<int> superElementHighlightedSubnodeIds_;
    int superElementDialogDofCount_ = 0;
    int editingSuperElementId_ = 0;
    QPointer<QDialog> realJointDialog_;
    QPointer<QLabel> realJointSelectionLabel_;
    QPointer<QLabel> realJointPreviewLabel_;
    QPointer<SceneViewportWidget> realJointPreviewViewport_;
    QPointer<gt::ui::RealJointOptionsWidget> realJointOptionsWidget_;
    int realJointLoadedOwnerId_ = 0;
    QPointer<QTimer> realJointPreviewTimer_;
    std::unique_ptr<gt::model::GuiModel> realJointPreviewModel_;
    QString realJointPreviewSignature_;
    QPointer<QDialog> beamElementDialog_;
    QPointer<QLabel> beamElementInfoLabel_;
    QPointer<QLineEdit> beamElementNameEdit_;
    QPointer<QLineEdit> beamElementStartEdit_;
    QPointer<QLineEdit> beamElementEndEdit_;
    QPointer<gt::ui::UnitValueWidget> beamElementElasticModulusEdit_;
    QPointer<gt::ui::UnitValueWidget> beamElementAreaEdit_;
    QPointer<gt::ui::UnitValueWidget> beamElementInertiaYEdit_;
    QPointer<gt::ui::UnitValueWidget> beamElementInertiaZEdit_;
    QPointer<gt::ui::UnitValueWidget> beamElementTorsionEdit_;
    QPointer<gt::ui::UnitValueWidget> beamElementDensityEdit_;
    QPointer<QLineEdit> beamElementPoissonEdit_;
    QPointer<QLineEdit> beamElementSectionRotationEdit_;
    QPointer<QPushButton> beamElementSectionButton_;
    QPointer<QLabel> beamElementSectionLabel_;
    QPointer<QPushButton> beamElementOkButton_;
    QMetaObject::Connection beamElementSubnodePickConnection_;
    QVector<int> beamElementDialogSubnodeIds_;
    QPointer<QDialog> axialSpringDialog_;
    QPointer<QDialog> contactElementDialog_;
    QPointer<QLabel> contactElementInfoLabel_;
    QPointer<QComboBox> contactElementModeCombo_;
    QPointer<gt::ui::UnitValueWidget> contactElementDistanceEdit_;
    QPointer<gt::ui::UnitValueWidget> contactElementStiffnessEdit_;
    QPointer<QDoubleSpinBox> contactElementDampingRatioSpin_;
    QPointer<gt::ui::UnitValueWidget> contactElementActivationEdit_;
    QPointer<gt::ui::UnitValueWidget> contactElementSmoothEdit_;
    QPointer<QLabel> contactElementPreviewLabel_;
    QPointer<QPushButton> contactElementOkButton_;
    QMetaObject::Connection contactElementSubnodePickConnection_;
    QVector<int> contactElementDialogSubnodeIds_;
    bool contactElementDistanceEdited_ = false;
    bool contactElementUpdatingDistance_ = false;
    int editingContactElementId_ = 0;
    int editingBeamElementId_ = 0;
    QString beamElementSectionLibraryKind_;
    QString beamElementSectionName_;
    QJsonObject beamElementSectionParameters_;
    gt::model::GuiModel guiModel_;
    // 撤销记录：结构模型与几何工作区一起记（几何实体就是刚体，两边一起恢复才对得上）。
    struct ModellingUndoEntry {
        gt::model::GuiModel model;
        gt::geometry::GeometryWorkbench::Snapshot geometry;
        bool appearanceOnly = false;
    };
    ModellingUndoEntry currentModellingUndoEntry() const;
    void restoreModellingUndoEntry(ModellingUndoEntry&& entry);
    std::vector<ModellingUndoEntry> modellingUndoStack_;
    std::vector<ModellingUndoEntry> modellingRedoStack_;
    QString currentProjectPath_;
    QString statusOverrideText_;
    QVector<int> selectedSubnodeIds_;
    QVector<int> largeSelectedElementIds_;
    QVector<int> largeSelectedBeamElementIds_;
    QVector<int> largeSelectedConstraintIds_;
    // 大选择集中要高亮的节点：所选节点、支座节点；不含单元/梁的端节点。
    QVector<int> largeSelectedHighlightSubnodeIds_;
    int currentWorkspaceTab_ = ModellingTab;
    int currentDesignTreeMode_ = DesignTaskMode;
    int currentDesignMode_ = ParameterMode;
    bool syncingSelection_ = false;
    bool syncingTopSolverControls_ = false;
    struct SolverAdvancedOverrides {
        double initialLambda = 1.0e-3;
        double minLambda = gt::analysis::defaultLmMinLambda();
        std::vector<double> membraneHomotopyFactors;
        bool custom = false;
    };
    SolverAdvancedOverrides topSolverAdvancedOverrides_;
    bool projectDirty_ = false;
    QJsonObject constructionSimulationState_;
    QPointer<QDialog> constructionSimulationDialog_;
    bool projectSaveInProgress_ = false;
    bool pendingModellingMutationResultClear_ = false;
    ModellingMutationImpact pendingModellingMutationImpact_ = ModellingMutationImpact::StructuralInvalidating;
    quint64 modellingModelVersion_ = 0;
    quint64 designedModelSourceVersion_ = 0;
    gt::model::GuiModel designedModel_;
    bool hasDesignedModel_ = false;
    QString designedModelWorkflowKey_;
    QString designedModelStageKey_;
    int drivenAnimationStepIndex_ = -1;
    int staticAnimationStepIndex_ = -1;
    double dynamicFrameFraction_ = 0.0;
    mutable double cachedStaticPreviewFraction_ = 0.0;
    mutable int cachedDrivenPreviewTaskId_ = 0;
    mutable int cachedDrivenPreviewStepIndex_ = -1;
    mutable gt::model::GuiModel cachedDrivenPreviewModel_;
    // Topology post-processing panels draw the designed model without the generated members.
    mutable QString cachedTopologyGalleryKey_;
    mutable gt::model::GuiModel cachedTopologyGalleryModel_;
    mutable int cachedStaticPreviewTaskId_ = 0;
    mutable int cachedStaticPreviewStepIndex_ = -1;
    mutable double cachedStaticPreviewScale_ = 1.0;
    mutable gt::model::GuiModel cachedStaticPreviewModel_;
    // 动力动画位移放大坐标的复用缓冲：放大只改坐标，快路径用它承接，
    // 避免每帧深拷贝整个结果帧（含 tables/内力）。
    mutable std::unordered_map<int, gt::math::Vector3> amplifiedPreviewCoordsScratch_;
    mutable int cachedDrivenRangeTaskId_ = 0;
    mutable int cachedDrivenRangeStepCount_ = -1;
    mutable double cachedDrivenRangeForceMax_ = -1.0;
    mutable double cachedDrivenRangeStressMax_ = -1.0;
    mutable double cachedDrivenRangeMomentYMax_ = -1.0;
    mutable double cachedDrivenRangeMomentZMax_ = -1.0;
    mutable double cachedDrivenRangeDisplacementMax_ = -1.0;
    gt::design::ParameterDesignState parameterDesignState_;
    gt::design::ParameterDesignState shapeDesignState_;
    gt::design::ParameterDesignState topologyDesignState_;
    gt::analysis::AnalysisTaskState analysisTaskState_;
    mutable std::unique_ptr<gt::model::GuiModel> transientPreviewModel_;
    std::unique_ptr<DrivenResponseCurveDialog> drivenResponseCurveDialog_;
    std::unique_ptr<DynamicResponseCurveDialog> dynamicResponseCurveDialog_;
    std::unique_ptr<SolveMonitorDialog> solveMonitorDialog_;
    std::atomic_bool solveStopRequested_{false};
    bool solveInProgress_ = false;
    struct BackgroundCurvePoint {
        int stepIndex = 0;
        int totalSteps = 0;
        double x = 0.0;
        double y = 0.0;
        double rightY = std::numeric_limits<double>::quiet_NaN();
    };
    struct BackgroundSolveJobUi {
        int jobId = 0;
        int taskId = 0;
        QString jobKind;
        QString taskName;
        QString monitorTitle;
        QString statusText;
        QString summaryText;
        QString xLabel = QStringLiteral("Iteration");
        QString yLabel = QStringLiteral("RMS residual");
        // Non-empty: dual-axis plot, y on the left axis and rightY on this right axis.
        QString rightYLabel;
        bool logScale = true;
        bool multiSeries = true;
        bool running = true;
        bool failed = false;
        bool stopped = false;
        bool monitorOpened = false;
        std::shared_ptr<std::atomic_bool> stopRequested;
        QVector<BackgroundCurvePoint> points;
    };
    QVector<BackgroundSolveJobUi> backgroundSolveJobs_;
    int nextBackgroundSolveJobId_ = 1;
    int activeBackgroundSolveMonitorJobId_ = 0;
    QPointer<SectionOptimizationMonitorDialog> sectionOptimizationMonitorDialog_;
    std::shared_ptr<std::atomic_bool> sectionOptimizationStopRequested_;
    bool sectionOptimizationRunning_ = false;
    QString sectionOptimizationStatusText_;
    QJsonObject structuralOptimizationState_;
    QJsonObject legacyRobotWorkspace_;
    QPointer<QDialog> structuralOptimizationWindow_;
    bool windowDragActive_ = false;
    QPoint windowDragOffset_;
};
