#pragma once

#include <QHash>
#include <QJsonArray>
#include <QJsonObject>
#include <QList>
#include <QObject>
#include <QPair>
#include <QPointer>
#include <QSet>
#include <QString>
#include <QVariant>
#include <QVector3D>
#include <array>
#include <functional>
#include <utility>
#include <vector>

#include "ai/SolidModelingAgent.h"
#include "ai/StructureReadTool.h"
#include "geometry/GeometryBodyLink.h"
#include "geometry/GeometryViewLayer.h"
#include "modelling/SolidModelingKernel.h"

class QCheckBox;
class QComboBox;
class QDialog;
class QDoubleSpinBox;
class QKeyEvent;
class QLabel;
class QLineEdit;
class QPlainTextEdit;
class QSpinBox;
class QToolButton;
class QWidget;

namespace gt::modelling::interaction {
struct PlaneFrame;
struct Script;
struct Step;
struct StepOption;
}

namespace gt::geometry {

// 几何模块（与建模、设计、分析并列的工作区）：AutoCAD 式三维实体建模。基本实体、二维轮廓与路径，
// 经拉伸、旋转、扫掠、放样、布尔、圆角/倒角/抽壳/剖切/修剪、移动/旋转/镜像/阵列等命令组合出实体；
// 对象随工程保存。实体就是结构模型中的刚体，路径在建模中作为建单元的参考线、端点带单节点，
// 二者由主窗口随时对应（见 MainWindow::reconcileGeometry）。
// 命令全部以交互方式执行：工具条图标或命令行启动命令，命令行按顺序提示每一步，在主绘图区拾取点
// （对象捕捉含结构模型节点/栅格捕捉）、拖动取值，或输入坐标/数值/选项字母，回车取默认值，Esc 取消。
// 命令行也接受自然语言（中文或多词句子，或按下 AI 按钮后的任意输入），交给建模专用的内置 AI：
// 它与主界面 AI 隔离（独立对话、只有建模工具），只共用接口地址、密钥与模型。
// 显示与拾取走主绘图区里的 GeometryViewLayer；命令栏与工作平面工具条由本类创建，
// 主窗口负责布局（工具条、左侧命令栏）。
class GeometryWorkbench : public QObject {
    Q_OBJECT

public:
    struct WorkspaceObject {
        int id = 0;
        QString name;
        gt::modelling::solid::Shape shape;
        bool visible = true;
        // 形体版本：新建或修改对象时取全局递增的新值（撤销连同版本一起恢复），刚体据此判断是否需要重建。
        qint64 revision = 0;
        // 实体对应的结构模型刚体（0 = 尚未生成）。刚体在建模中被删除后，实体随之删除。
        int bodyNodeId = 0;
        // 以结构节点为准。副本在新刚体生成前借此继承源实体的属性。
        gt::rendering::AssetAppearance appearance;
        gt::model::CollisionProxy collision;
        double density = -1.0;
    };

    // 撤销快照（几何部分）。
    struct Snapshot {
        std::vector<WorkspaceObject> objects;
        int nextId = 1;
    };

    struct CommandInfo {
        QString key;
        QString title;
        QString group;
        QString iconKey;
        QString toolTip;
    };

    explicit GeometryWorkbench(GeometryViewLayer* layer, QObject* parent = nullptr);
    ~GeometryWorkbench() override;

    // —— 主窗口布局用的部件（本类创建；放进主窗口后随主窗口销毁，未放置的由本类销毁）——
    QWidget* commandBar();
    // 工作平面 + 捕捉开关（工具条中的一组）。视图方向用主绘图区的视图立方体。
    QWidget* workPlaneBar();
    // 工具条命令：分组、图标与说明。
    static std::vector<CommandInfo> ribbonCommands();
    static QStringList ribbonGroups();
    // 消息框/设置窗口的父窗口。
    void setDialogParent(QWidget* parent);
    GeometryViewLayer* layer() const noexcept { return layer_; }
    // 命令输入框（多行、自动换行，回车提交）。
    QPlainTextEdit* commandInput() const noexcept { return commandLine_; }
    void focusCommandLine();

    // 进入/离开几何工作区（离开时结束进行中的命令）。
    void setActive(bool active);
    bool isActive() const noexcept { return active_; }

    // —— 与结构模型的协作（由主窗口提供）——
    // 对象捕捉的附加候选点（结构模型节点）：点与标签。
    void setExternalSnapProvider(std::function<std::vector<std::pair<QVector3D, QString>>()> provider);
    void invalidateExternalSnaps();
    // 内置 AI 只读查询用的结构模型（模型与结构页签中的选择）；未设置时 AI 读不到结构模型。
    void setStructureProvider(std::function<gt::ai::StructureView()> provider);
    gt::ai::StructureView structureView() const;
    gt::modelling::solid::Shape shapeAtRevision(int objectId, qint64 revision) const;
    RigidBodySettings rigidBodySettings() const;
    void openRigidBodySettings();

    // 撤销：几何与结构模型共用一条撤销链，由主窗口保管——push 在修改前记下两边的现状，undo/redo
    // 恢复两边（几何部分经 restoreSnapshot）。未设置时用本类自己的撤销栈。
    void setUndoHandlers(std::function<void()> push, std::function<bool()> undo, std::function<bool()> redo);
    Snapshot snapshot() const;
    // 恢复到快照（不记撤销）。
    void restoreSnapshot(const Snapshot& snapshot);

    // —— 结构模型带来的修改（刚体在建模中被移动、镜像、复制、删除或改名）：不记撤销 ——
    // 改完调用 finishExternalChanges 刷新显示并发出 objectsChanged。
    int addLinkedObject(const gt::modelling::solid::Shape& shape, const QString& name);
    // 换上新形体，返回新版本（对象不存在时返回 0）。
    qint64 replaceObjectShape(int id, const gt::modelling::solid::Shape& shape);
    void removeObjectsExternally(const QList<int>& ids);
    void renameObject(int id, const QString& name);
    void setObjectBodyNode(int id, int nodeId);
    void finishExternalChanges();
    void refreshBodyProperties(const gt::model::GuiModel& model);
    void refreshRetainedMeshes(const gt::model::GuiModel* model);

    // —— 随工程保存 ——
    QJsonObject saveState() const;
    bool loadState(const QJsonObject& state, QString* error = nullptr);
    // 新建/打开工程：清空对象、撤销记录与命令历史。
    void resetWorkspace();
    bool isEmpty() const noexcept { return objects_.empty(); }

    // —— 属性面板 ——
    QString selectionContext() const;
    QList<QPair<QString, QString>> selectionProperties() const;
    void renameSelected();
    // 焦点不在输入框时的按键（Esc 取消命令/AI/选择，Delete 删除所选，Ctrl+A 全选）；返回 true 表示已处理。
    bool handleKeyPress(QKeyEvent* event);
    // 清空工作区（可撤销，先询问）。
    void clearWorkspace();

    // 按命令键与参数执行一次建模命令（交互会话与测试共用）。参数键见各命令定义；
    // 对象参数为 QList<int>（对象 id），点/向量为 QVector3D，点列为 QList<QVector3D>。
    bool executeCommand(const QString& commandKey, const QHash<QString, QVariant>& values, QString* message = nullptr);
    // 命令行：空闲时命令名/别名启动交互命令、空行重复上一命令、U/REDO 撤销/重做；
    // 命令进行中则作为当前步骤的输入（坐标、数值、选项字母，空行取默认/结束选择）。
    void submitCommandLine(const QString& text);
    // 选中命令并开始交互（按钮、别名）。
    bool activateCommand(const QString& commandKey);
    QString currentCommand() const { return currentCommand_; }
    bool sessionActive() const noexcept;
    QString currentPrompt() const;
    // 以世界坐标点模拟在视图中单击（与鼠标走同一取值逻辑，供测试/自动化）。
    void sessionPickPoint(const QVector3D& point);
    void sessionClickObject(int id);
    void cancelSession();
    // 工作平面：0 = XY 1 = XZ 2 = YZ；elevation 为沿法向轴的坐标。
    void setWorkPlane(int planeIndex, double elevation);
    // 只换工作平面的方向（视图立方体切到正视面时随之切换），标高不变。
    void setWorkPlaneOrientation(int planeIndex);
    void setSnapModes(bool gridSnap, bool objectSnap);
    // 动态工作平面（AutoCAD 的动态 UCS）：新建形体时光标下的实体平面临时作为工作平面。
    void setDynamicPlaneEnabled(bool enabled);
    bool dynamicPlaneEnabled() const;
    // 进行中的命令当前所在的实体平面（没有时返回 false，取点仍在工作平面上）。
    bool sessionFacePlane(QVector3D* origin, QVector3D* normal, QVector3D* u = nullptr) const;

    const std::vector<WorkspaceObject>& objects() const noexcept { return objects_; }
    const WorkspaceObject* findObject(int id) const;
    QList<int> selectedObjectIds() const { return selection_; }
    void setSelectedObjectIds(const QList<int>& ids);
    bool undo();
    bool redo();

    // —— 供内置 AI / 脚本使用 ——
    // 命令目录：每个命令的 key、名称、分组、别名、说明与参数（key、名称、类型、默认值、范围、选项、可接受的对象类型）。
    static QJsonArray commandCatalog();
    // 以 JSON 参数执行命令：点/向量为 [x,y,z]，点列为 [[x,y,z],...]，选项为序号或选项文字，对象参数为 id 或 id 数组。
    // 未给出的数值参数取命令默认值（不沿用上次的值）；对象参数与点列必须给出；未知参数报错。
    // 成功时 resultIds 为结果对象（新建或被修改的对象）。
    bool executeJsonCommand(const QString& commandKey, const QJsonObject& params, QString* message = nullptr,
                            QList<int>* resultIds = nullptr);
    // 撤销分组：组内的多条命令只占一个撤销步（AI 的一批命令一次撤销）。可嵌套。
    void beginUndoGroup();
    void endUndoGroup();
    // 批量执行期间视图与状态的刷新推迟合并（每步都重画是白费工夫），flushDeferredRefresh 立即补上。可嵌套。
    void beginDeferredRefresh();
    void endDeferredRefresh();
    void flushDeferredRefresh();
    // 命令日志前缀（AI 批量执行时为“AI ▸ 2/5 ”），加在命令执行写入命令历史的行前。
    void setCommandLogPrefix(const QString& prefix);
    void appendCommandLog(const QString& text, bool error = false);
    // 清空命令栏里的对话记录（命令历史与 AI 消息）；AI 对之前指令的记忆不受影响（用 AI 菜单“新对话”）。
    void clearCommandLog();
    // 视图：iso / top / front / right（同时切换工作平面）/ fit。
    bool applyViewPreset(const QString& preset);
    gt::ai::SolidModelingAgent* aiAgent() const { return aiAgent_; }
    // 内置 AI 的连接（主界面 AI 的接口地址、密钥与模型）；不设置时读取主界面保存的连接设置。
    void setAiConnectionProvider(std::function<gt::ai::ConnectionConfig()> provider);
    bool aiMode() const;
    void setAiMode(bool enabled);

signals:
    // 正在执行的交互命令（空 = 无），工具条据此保持按钮按下。
    void activeCommandChanged(const QString& commandKey);
    void selectionChanged();
    // 对象增删改（含撤销/重做/读入），主窗口据此标记工程已修改、更新刚体与参考线。
    void objectsChanged();
    // 刚体设置改变（设置窗口关闭时），主窗口据此按新设置重建各刚体。
    void rigidBodySettingsChanged();

protected:
    bool eventFilter(QObject* watched, QEvent* event) override;

private:
    struct SnapPoint {
        QVector3D point;
        QString label;
    };

    struct Session {
        bool active = false;
        bool executing = false;
        QString command;
        const gt::modelling::interaction::Script* script = nullptr;
        int stepIndex = -1;
        int subStepIndex = -1;
        // 选项触发的子步骤链：执行到 subStepLast 为止，完成后按 chainOption->complete 提交本步。
        int subStepLast = -1;
        const gt::modelling::interaction::StepOption* chainOption = nullptr;
        int preselectedStep = -1;
        QHash<QString, QVariant> values;
        QList<int> selection;
        QList<QVector3D> sequence;
        bool hasLastPoint = false;
        QVector3D lastPoint;
        bool cursorValid = false;
        QVector3D cursorPoint;
        QString snapLabel;
        QVariant cursorValue;
        int hoveredAxis = -1;  // 轴向步骤：光标下的轴向指示线（0/1/2 = X/Y/Z）
        // 动态工作平面：本命令当前所在的实体平面（active 时取代工作平面）。
        struct FacePlane {
            bool active = false;
            int objectId = 0;
            int faceIndex = -1;
            QVector3D origin;
            QVector3D normal;
            QVector3D u;
            QVector3D v;
        };
        FacePlane face;
    };

    // 实体的一个平面（按形体与面序号缓存）：动态工作平面的平面与高亮用的三角形、边界。
    struct FaceInfo {
        bool planar = false;
        gt::modelling::solid::PlanarFace face;
        std::vector<std::array<QVector3D, 3>> triangles;
        std::vector<std::array<QVector3D, 2>> boundary;
    };

    void selectCommand(const QString& commandKey);
    void beginSession(const QString& commandKey);
    void advanceSession();
    void finishSession();
    void endSession();
    bool acceptSessionInput(const QString& text);
    void commitStepValue(const QVariant& value);
    void appendSequencePoint(const QVector3D& point);
    void handlePreviewClick(const QPointF& position, int itemId, Qt::KeyboardModifiers modifiers);
    void handlePreviewBoxSelect(const QList<int>& ids, Qt::KeyboardModifiers modifiers);
    // 拖框：对象上取点的步骤（修剪）把屏幕框作为本步的值。
    void handlePreviewBoxDrag(const QRectF& rect, bool crossing);
    // 选项触发的子步骤链中，from 起第一个满足条件（when）的子步骤；没有返回 -1。
    int nextSubStep(int from) const;
    // 光标附近（屏幕容差内）类型符合 mask 的对象，以及对象棱线/曲线上离光标最近的点。
    bool pickObjectAt(const QPointF& position, int mask, int* id, QVector3D* point) const;
    void updateSessionCursor(const QPointF& position);
    void refreshSessionPrompt();
    void refreshSessionOverlay();
    const gt::modelling::interaction::Step* currentStep() const;
    gt::modelling::interaction::PlaneFrame workPlane() const;
    // 交互取点用的平面：动态工作平面所在的实体平面，没有时为工作平面。
    gt::modelling::interaction::PlaneFrame sessionPlane() const;
    // 对象的第 faceIndex 个 B-rep 面（非平面时 planar 为 false）；对象不存在返回空。
    const FaceInfo* faceInfo(int objectId, int faceIndex) const;
    // 光标下最前面的面（被挡住的面不算）；没有对象的面时返回空。
    const FaceInfo* faceInfoAt(const QPointF& position, int* objectId, int* faceIndex) const;
    // 本命令已取的点不全在动态工作平面上时（输入坐标、捕捉到面外的点）退回工作平面。
    void keepFacePlaneThrough(const QVector3D& point);
    // 取点/拖半径时按光标下的实体平面更新动态工作平面（须含本命令已取的点）。
    void updateFacePlane(const QPointF& position);
    QHash<QString, QVariant> tentativeParams(bool includeCursor) const;
    QVariant stepDefault(const gt::modelling::interaction::Step& step) const;
    QString stepValueText(const gt::modelling::interaction::Step& step, const QVariant& value) const;
    bool stepReference(const gt::modelling::interaction::Step& step, QVector3D* point, QVector3D* axis) const;
    QVariant valueFromPoint(const gt::modelling::interaction::Step& step,
                            const QVector3D& point,
                            bool snapped,
                            const QVector3D* rayOrigin,
                            const QVector3D* rayDirection) const;
    // plane 非空时在该平面上取点（角度步骤用垂直于旋转轴的平面），且不做栅格取整。
    bool resolveCursorPoint(const QPointF& position,
                            QVector3D* point,
                            QString* snapLabel,
                            const gt::modelling::interaction::PlaneFrame* plane = nullptr) const;
    // 轴向步骤：光标附近的 X/Y/Z 指示线（屏幕像素容差内），没有则返回 -1。
    int axisAt(const QPointF& position, const QVector3D& reference) const;
    double axisGizmoLength() const;
    bool parsePointInput(const QString& text, QVector3D* point, QString* error) const;
    double snapIncrement() const;
    const std::vector<SnapPoint>& snapPoints() const;
    void setParameterValues(const QHash<QString, QVariant>& params);
    // 剖切：由命令参数得到剖切工具（平面 / 平面对象 / 剖切曲线）。
    bool sliceToolFromParams(const QHash<QString, QVariant>& params, gt::modelling::solid::SliceTool* tool, QString* error) const;
    // 剖切命令的叠加层：剖切面（半透明）与“保留哪一侧”的预览。
    void addSliceOverlay(const gt::modelling::interaction::Step& step, GeometryViewLayer::Overlay* overlay);
    void resetSlicePreview();
    // 修剪：路径在剪切边交点处断开的各段（按对象、剪切边与设置缓存）。
    struct TrimSplit {
        gt::modelling::solid::PathPieces pieces;
        std::vector<std::vector<std::vector<QVector3D>>> polylines;  // 各段的折线
    };
    QList<int> trimCutterIds(const QHash<QString, QVariant>& params, int targetId) const;
    gt::modelling::solid::TrimOptions trimOptions(const QHash<QString, QVariant>& params) const;
    TrimSplit trimSplit(int id, const QHash<QString, QVariant>& params) const;
    static int nearestTrimPiece(const TrimSplit& split, const QVector3D& point);
    // 修剪命令的叠加层：光标下将被剪掉的一段画成红色虚线。
    void addTrimOverlay(const gt::modelling::interaction::Step& step, GeometryViewLayer::Overlay* overlay);
    void rememberValues(const QHash<QString, QVariant>& values);

    void buildCommandBar();
    void buildWorkPlaneBar();
    void buildRigidBodySettings();
    QHash<QString, QVariant> collectParameterValues() const;

    int addObject(const gt::modelling::solid::Shape& shape, const QString& baseName);
    void replaceObject(int id, const gt::modelling::solid::Shape& shape);
    void removeObjects(const QList<int>& ids);
    qint64 nextRevision();
    void rememberShape(const WorkspaceObject& object);
    void pushUndo();
    void appendLog(const QString& text, bool error = false);
    void appendLogLine(const QString& text, const QString& color);

    // 内置 AI：命令行输入交给 AI 的判断、显示 AI 消息与执行状态。
    bool routesToAi(const QString& input) const;
    bool sessionAcceptsKeyword(const QString& input) const;
    void sendToAi(const QString& instruction);
    void appendAiMessage(gt::ai::SolidModelingAgent::Role role, const QString& text);
    void refreshAiState();
    // 命令历史末尾实时更新的一行（AI 思考/编写命令的进度），其他行写入时保持在最后；空串去掉。
    void setAiLiveLine(const QString& text);
    void removeAiLiveLine();
    void writeAiLiveLine();
    void appendAiThought(const QString& reasoning, double seconds);
    static QString logHtml(const QString& text);

    void refreshAll();
    void refreshPreview();
    void refreshStatus();
    // 预览用网格、逐角法向与平滑结构（按形体缓存，形体不变就不重划、不重算）。
    struct DisplayMesh {
        gt::modelling::solid::Tessellation mesh;
        std::vector<std::array<QVector3D, 3>> normals;
        std::shared_ptr<const gt::rendering::MeshSmoothing> smoothing;
    };
    const DisplayMesh& displayMeshEntry(const gt::modelling::solid::Shape& shape) const;
    const gt::modelling::solid::Tessellation& displayMesh(const gt::modelling::solid::Shape& shape) const;
    gt::modelling::solid::AnchorOptions anchorOptions() const;

    QPointer<GeometryViewLayer> layer_;
    bool active_ = false;
    QPointer<QWidget> dialogParent_;
    std::function<std::vector<std::pair<QVector3D, QString>>()> externalSnapProvider_;
    std::function<gt::ai::StructureView()> structureProvider_;
    std::function<void()> undoPushHandler_;
    std::function<bool()> undoHandler_;
    std::function<bool()> redoHandler_;

    std::vector<WorkspaceObject> objects_;
    // 无法转成封闭实体的结构网格只参与选择，不进入 CAD 对象、撤销快照或工程文件。
    QHash<int, WorkspaceObject> retainedMeshes_;
    int nextId_ = 1;
    qint64 revisionCounter_ = 0;
    // 本次会话中出现过的各对象版本的形体（重建刚体时按旧外形映射子节点）。
    QHash<QPair<int, qint64>, gt::modelling::solid::Shape> shapeHistory_;
    std::vector<Snapshot> undoStack_;
    std::vector<Snapshot> redoStack_;
    int undoGroupDepth_ = 0;
    bool undoGroupPushed_ = false;
    // 最近一次成功执行的命令的结果对象。
    QList<int> lastResultIds_;
    mutable QHash<quintptr, DisplayMesh> displayMeshCache_;
    QString currentCommand_;
    // 当前命令的参数（不含对象参数）：命令定义的默认值，被上次执行的值与交互取值覆盖。
    QHash<QString, QVariant> params_;
    // 各命令上次执行时的参数（不含对象参数），再次选用该命令时沿用。
    QHash<QString, QHash<QString, QVariant>> lastValues_;
    QList<int> selection_;
    Session session_;
    QString lastSessionCommand_;
    // 剖切预览：剖切面定下后把被剖实体换成两侧显示，要去掉的一侧画成虚影。
    struct SlicePreview {
        struct Part {
            int id = 0;
            gt::modelling::solid::Shape positive;
            gt::modelling::solid::Shape negative;
        };
        QString key;  // 剖切面与对象的签名，变了就重算
        QString error;
        std::vector<Part> parts;
        int side = 0;  // 1 保留正侧、-1 保留负侧、2 两侧都保留；0 = 不替换显示
    };
    SlicePreview slicePreview_;
    mutable QHash<QString, TrimSplit> trimCache_;
    mutable QHash<quintptr, std::vector<SnapPoint>> snapCache_;
    mutable std::vector<SnapPoint> snapPointsCache_;
    mutable bool snapPointsValid_ = false;
    mutable std::vector<SnapPoint> externalSnapCache_;
    mutable bool externalSnapsValid_ = false;
    mutable QHash<QPair<quintptr, int>, FaceInfo> faceCache_;

    // —— 部件 ——
    QPointer<QWidget> commandBar_;
    QPointer<QWidget> workPlaneBar_;
    QLabel* promptLabel_ = nullptr;
    QPlainTextEdit* commandLine_ = nullptr;
    QPlainTextEdit* logView_ = nullptr;
    QToolButton* aiButton_ = nullptr;
    QToolButton* aiStopButton_ = nullptr;
    QComboBox* planeCombo_ = nullptr;
    QDoubleSpinBox* elevationSpin_ = nullptr;
    QToolButton* gridSnapButton_ = nullptr;
    QToolButton* objectSnapButton_ = nullptr;
    QToolButton* dynamicPlaneButton_ = nullptr;
    QToolButton* deleteSourcesButton_ = nullptr;

    gt::ai::SolidModelingAgent* aiAgent_ = nullptr;
    QString aiActivity_;
    QString aiLiveText_;
    bool aiShowFullReasoning_ = false;
    QString commandLogPrefix_;
    int refreshDeferDepth_ = 0;
    bool previewRefreshPending_ = false;
    bool statusRefreshPending_ = false;

    // 刚体设置（二级窗口）：网格精度、密度与子节点生成规则。
    QPointer<QDialog> rigidSettings_;
    // 打开设置窗口时的设置，关闭时比较，变了才通知重建。
    QJsonObject rigidSettingsBaseline_;
    QComboBox* meshQualityCombo_ = nullptr;
    QDoubleSpinBox* densitySpin_ = nullptr;
    QCheckBox* anchorVerticesCheck_ = nullptr;
    QCheckBox* anchorEdgePointsCheck_ = nullptr;
    QSpinBox* straightDivisionsSpin_ = nullptr;
    QSpinBox* curvedDivisionsSpin_ = nullptr;
    QCheckBox* anchorCircleCentersCheck_ = nullptr;
    QCheckBox* anchorFaceCentersCheck_ = nullptr;
    QCheckBox* anchorCentroidCheck_ = nullptr;
    QComboBox* surfaceGridCombo_ = nullptr;
    QSpinBox* surfaceGridUSpin_ = nullptr;
    QSpinBox* surfaceGridVSpin_ = nullptr;
    QLabel* anchorSummaryLabel_ = nullptr;
};

} // namespace gt::geometry
