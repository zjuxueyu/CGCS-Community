#pragma once

#include <QOpenGLFunctions>
#include <QOpenGLBuffer>
#include <QOpenGLVertexArrayObject>
#include <QOpenGLWidget>
#include <QImage>
#include <QHash>
#include <QColor>
#include <QElapsedTimer>
#include <QFont>
#include <QMatrix4x4>
#include <QPointF>
#include <QPoint>
#include <QRectF>
#include <QSet>
#include <QString>
#include <QStringList>
#include <QVector>
#include <QVector2D>
#include <QVector3D>
#include <QVector4D>
#include <array>
#include <memory>
#include <optional>
#include <unordered_map>
#include <utility>
#include <vector>

#include "rendering/RenderSettings.h"
#include "geometry/GeometryViewLayer.h"

namespace gt::rendering { class StudioRenderer; }
#include "model/GuiModel.h"
#include "modelling/PlacementSnapService.h"

class QPainter;
class QOpenGLShaderProgram;
class QTimer;
class QVariantAnimation;

class SceneViewportWidget : public QOpenGLWidget, protected QOpenGLFunctions, public gt::geometry::GeometryViewLayer::Host {
    Q_OBJECT

public:
    enum class InteractionMode {
        Selection = 0,
        Pan,
        Rotate,
        ZoomBox
    };

    enum class PickMode {
        None = 0,
        Owner,
        Subnode,
        Element,
        Constraint,
        Boundary,
        Measurement,
        Placement
    };

    enum class PlacementWorkPlane {
        Auto = 0,
        XY,
        XZ,
        YZ
    };

    struct PlacementSettings {
        PlacementWorkPlane workPlane = PlacementWorkPlane::Auto;
        // 各坐标平面位置：[0]=YZ 平面的 X，[1]=XZ 平面的 Y，[2]=XY 平面的 Z。
        std::array<double, 3> planeOffsets = {0.0, 0.0, 0.0};
        gt::modelling::SnapFilter snapFilter;
        double snapRadiusPixels = 14.0;
        // 为 true 时只在 customSnapCandidates 中捕捉（不用模型捕捉候选），如编辑刚体子节点时
        // 只捕捉该刚体的特征点与子节点。
        bool useCustomSnapCandidates = false;
        std::vector<gt::modelling::SnapCandidate> customSnapCandidates;
        // >0 且 snapFilter.surfacePoint 时，没有捕捉到候选点就把鼠标视线投到该广义节点的
        // 网格表面上取点（SnapKind::SurfacePoint）。
        int surfaceOwnerId = 0;
        // 为 true 时没有捕捉/表面命中就不给点，不退回工作平面。
        bool requireSnap = false;
        // 为 true 时可不点任何输入框直接键入坐标（类似 AutoCAD 动态输入，见 handlePlacementKey）；
        // basePoint 为 @dx,dy,dz 相对坐标与直接距离输入的基点（上一点）。
        bool typedInput = false;
        bool hasBasePoint = false;
        QVector3D basePoint = QVector3D(0.0f, 0.0f, 0.0f);
    };

    // 绝对坐标的固定标记，不随鼠标移动、鼠标离开绘图区也显示（如子节点编辑时的子节点状态）。
    struct PlacementMarker {
        enum class Style {
            Active = 0,
            Inactive,
            Selected,
            SelectedInactive
        };
        QVector3D point = QVector3D(0.0f, 0.0f, 0.0f);
        Style style = Style::Active;
    };

    // 放置预览。实体几何以放置锚点为原点给出，随鼠标点平移；fixedPoints 为已确定的
    // 绝对坐标点（三角板逐点放置），与当前鼠标点依次连线，closeFixedPolygon 时闭合填充。
    struct PlacementPreview {
        std::vector<QVector3D> vertices;
        std::vector<std::array<int, 3>> faces;
        std::vector<std::array<int, 2>> edges;
        // 一端固定、一端随锚点平移的连线（移动时连接移动部分与不动部分的单元）：
        // first 为固定端的绝对坐标，second 为 vertices 下标。
        std::vector<std::pair<QVector3D, int>> anchoredEdges;
        std::vector<QVector3D> markerPoints;
        std::vector<QVector3D> fixedPoints;
        bool closeFixedPolygon = false;
        std::vector<PlacementMarker> staticMarkers;
    };

    enum class ViewPreset {
        Isometric = 0,
        Top,
        Front,
        Right
    };

    enum class BackgroundMode {
        DefaultGradient = 0,
        SolidColor
    };

    struct DisplayOptions {
        bool showEntities = true;
        bool showSolidEdges = true;
        bool showNodes = true;
        bool showReference = false;
        bool showValues = false;
        bool showConstraints = true;
        bool showLoads = true;
        QSet<int> visibleLoadGroupIds;
        // Auto-generated self-weight arrows sit on every weighted node; hidden unless asked for.
        bool showSelfWeightLoads = false;
        bool showMembranes = true;
        bool showMembranePrincipalDirections = false;
        bool showGround = true;
        bool showGroundReactions = true;
        bool showAxis = true;
        bool showBrandOverlay = false;
        bool showIds = false;
        bool showOnlySelection = false;
        bool showActualSections = false;
    };

    struct GroundPlaneDisplay {
        bool enabled = false;
        double z = 0.0;
    };

    struct PreviewMarker {
        int subnodeId = 0;
        QString label;
        QColor color = QColor(244, 126, 255);
        bool showWithGround = false;
        bool emphasis = false;
    };

    struct PreviewSegment {
        int startSubnodeId = 0;
        int endSubnodeId = 0;
        QColor color = QColor(244, 126, 255);
        Qt::PenStyle style = Qt::SolidLine;
    };

    // 多格视图的一格：同一模型 + 本格的预览线段，抬头一行数据和一个去向标签。
    struct GalleryPanel {
        QString title;
        QString badge;
        bool emphasized = false;
        bool dimmed = false;
        QVector<PreviewSegment> segments;
    };

    struct PreviewText {
        QVector3D modelPoint = QVector3D(0.0f, 0.0f, 0.0f);
        QString label;
        QColor color = QColor(248, 244, 250);
        int elementId = 0;
        bool showWithGround = false;
        bool showArrow = false;
        QVector3D arrowVector = QVector3D(0.0f, 0.0f, 0.0f);
        QColor arrowColor = QColor();
    };

    struct DrivePreview {
        enum class Kind { Length, Rotation, Translation };
        Kind kind = Kind::Length;
        std::vector<int> subnodeIds;
        QString label;
        double delta = 0.0;
    };

    struct InflationChamberPreview {
        int id = 0;
        std::vector<int> targetMembraneElementIds;
        gt::model::InflationClosureMode closureMode = gt::model::InflationClosureMode::ClosedSurface;
        QString label;
    };

    struct AiAnnotation {
        QString text;
        QString targetKind = QStringLiteral("point");
        int targetId = 0;
        QVector3D modelPoint = QVector3D(0.0f, 0.0f, 0.0f);
        QColor color = QColor(59, 130, 246);
        QString placement = QStringLiteral("auto");
        bool showArrow = false;
        QVector3D arrowVector = QVector3D(0.0f, 0.0f, 0.0f);
        bool isDimension = false;
        QVector3D dimensionEndPoint = QVector3D(0.0f, 0.0f, 0.0f);
        // 紧凑数值标签：无大框的小签条，排版拥挤时可被隐藏（文字说明类标注不会被隐藏）。
        bool compact = false;
    };

    // AI 标注最近一次排版的统计（绘制与 describeView 共用同一排版）。
    struct AiAnnotationLayoutStats {
        int total = 0;
        int placed = 0;
        int hiddenCrowded = 0;
        int offscreen = 0;
        int missingTarget = 0;
    };

    // 当前视图的描述，供 AI 理解用户正在看什么。viewDirection 为视线方向（相机看向场景），
    // screenRight/screenUp 为屏幕右、上方向在模型坐标中的单位向量。
    struct ViewDescription {
        bool hasGeometry = false;
        float yawDeg = 0.0f;
        float pitchDeg = 0.0f;
        float zoomScale = 1.0f;
        QVector3D viewDirection;
        QVector3D screenRight;
        QVector3D screenUp;
        bool hasVisibleBounds = false;
        QVector3D visibleMin;
        QVector3D visibleMax;
        QVector3D modelMin;
        QVector3D modelMax;
        int visibleSubnodes = 0;
        int totalSubnodes = 0;
        int visibleElements = 0;
        int totalElements = 0;
        int visibleBeams = 0;
        int totalBeams = 0;
        bool spotlight = false;
        bool selectionOnly = false;
        bool gallery = false;
        bool elementScalar = false;
        QString elementScalarLabel;
        bool nodalScalar = false;
        QString nodalScalarLabel;
        double scalarMin = 0.0;
        double scalarMax = 0.0;
        int aiLegendEntries = 0;
        bool aiHighlights = false;
        AiAnnotationLayoutStats annotations;
    };

    // 视图中某类对象在屏幕上的位置（归一化到绘图安全区：x 向右、y 向下，0~1）。
    struct VisibleItem {
        QString kind;  // subnode | lineElement | beamElement
        int id = 0;
        QPointF normalizedPosition;
    };

    // 光标处的对象（绘图区右键“问 AI”用）。kind 为空表示没有命中。
    struct ViewportHit {
        QString kind;  // ownerNode | subnode | lineElement | beamElement | constraint | pointLoad
        int id = 0;
        int ownerId = 0;
    };

    struct AiLegendEntry {
        QString label;
        QColor color = QColor(59, 130, 246);
    };

    struct ElementScalarStyle {
        struct BeamStressState {
            double axialForce = 0.0;
            double startMy = 0.0;
            double endMy = 0.0;
            double startMz = 0.0;
            double endMz = 0.0;
            double area = 0.0;
            double inertiaY = 0.0;
            double inertiaZ = 0.0;
        };
        bool enabled = false;
        bool unsignedValues = false;
        double maxAbsValue = 0.0;
        double displayMinValue = 0.0;
        double displayMaxValue = 0.0;
        bool grayUnvalued = false;
        std::unordered_map<int, double> valuesByElementId;
        std::unordered_map<long long, double> valuesByElementSegmentKey;
        std::unordered_map<int, BeamStressState> beamStressById;
        QString label = QStringLiteral("Value");
    };

    struct NodalScalarStyle {
        bool enabled = false;
        bool signedValues = false;
        double maxValue = 0.0;
        double displayMinValue = 0.0;
        double displayMaxValue = 0.0;
        bool grayUnvalued = false;
        std::unordered_map<int, double> valuesBySubnodeId;
        QString label = QStringLiteral("位移");
    };

    struct GroupPreviewStyle {
        std::unordered_map<int, QColor> ownerColors;
        std::unordered_map<int, QColor> elementColors;
        std::unordered_map<int, QColor> beamColors;
        std::unordered_map<int, QColor> subnodeColors;

        bool isEmpty() const noexcept {
            return ownerColors.empty() && elementColors.empty() && beamColors.empty() && subnodeColors.empty();
        }
    };

    struct DisplayStyle {
        BackgroundMode backgroundMode = BackgroundMode::DefaultGradient;
        QColor backgroundColor = QColor(23, 28, 34);
        bool useDefaultCableColor = true;
        QColor cableColor = QColor(67, 173, 222);
        double cableWidth = 3.2;
        bool useDefaultRodColor = true;
        QColor rodColor = QColor(132, 157, 180);
        double rodWidth = 5.0;
        bool useDefaultBeamColor = true;
        QColor beamColor = QColor(87, 143, 190, 245);
        double beamWidth = 5.2;
        bool useDefaultRigidColor = true;
        QColor rigidColor = QColor(206, 151, 77);
        double rigidOpacity = 0.76;
        // An unset value preserves each rendering mode's original membrane appearance.
        std::optional<double> membraneOpacity;
        bool operator==(const DisplayStyle&) const = default;
        // 节点像素直径。自适应时随缩放按节点典型间距变化，此值为上限（放大时的大小）。
        bool adaptiveNodeSize = true;
        double nodeSize = 8.0;
    };

    // 相机：视角、缩放与平移（平移为像素，尺寸相同的两个视图可共用）。
    struct CameraState {
        float yawDeg = 0.0f;
        float pitchDeg = 0.0f;
        float zoomScale = 1.0f;
        QPointF panOffset;

        bool operator==(const CameraState& other) const {
            return yawDeg == other.yawDeg && pitchDeg == other.pitchDeg && zoomScale == other.zoomScale
                   && panOffset == other.panOffset;
        }
    };

    explicit SceneViewportWidget(QWidget* parent = nullptr);
    ~SceneViewportWidget() override;
    static DisplayStyle defaultDisplayStyle();

    void setGuiModel(const gt::model::GuiModel* guiModel);
    // 动画播放期开启后关闭线条抗锯齿等高开销效果以提速；停止后恢复。
    void setAnimationPlaybackActive(bool active);
    void setProjectionAnchorModel(const gt::model::GuiModel* guiModel);
    void setReferenceModel(const gt::model::GuiModel* guiModel);
    void setSelectedSubnodeIds(const QVector<int>& selectedSubnodeIds);
    void setDisplaySelection(const QVector<int>& selectedOwnerIds,
                             const QVector<int>& selectedElementIds,
                             const QVector<int>& selectedSubnodeIds = {},
                             const QVector<int>& selectedConstraintIds = {},
                             const QVector<int>& selectedSuperElementIds = {},
                             const QVector<int>& selectedBeamElementIds = {},
                             const QVector<int>& selectedPointLoadIds = {},
                             const QVector<int>& selectedLineLoadIds = {},
                             const QVector<int>& selectedSurfaceLoadIds = {},
                             const QVector<int>& selectedInflationLoadIds = {});
    QVector<int> selectedSubnodeIds() const;
    void clearSelection();
    void setInteractionMode(InteractionMode mode);
    InteractionMode interactionMode() const noexcept;
    void fitView();
    void setViewAngles(float yawDeg, float pitchDeg);
    // 把相机聚焦到给定模型点集的包围范围。fillRatio 是目标在视野中的填充比例，
    // animationMs>0 时从当前相机平滑插值过去；hasViewAngles 为 true 时同时转到指定视角。
    void focusOnModelPoints(const QVector<QVector3D>& points,
                            double fillRatio,
                            int animationMs,
                            bool hasViewAngles = false,
                            float targetYawDeg = 0.0f,
                            float targetPitchDeg = 0.0f);
    void setViewPreset(ViewPreset preset);
    // 视角与视线方向互换（与 applyViewRotationWithAngles 的约定一致）：视线方向是相机看向场景的方向。
    static QVector3D viewDirectionForAngles(float yawDeg, float pitchDeg);
    static void viewAnglesForDirection(const QVector3D& viewDirection, float* yawDeg, float* pitchDeg);
    ViewDescription describeView() const;
    // 落在安全区归一化矩形 region 内的可见对象（kinds 为空表示全部类型），按屏幕从左到右、从上到下排序，
    // 最多 limit 个；totalOut 返回不受 limit 限制的个数。
    QVector<VisibleItem> visibleItemsInRegion(const QRectF& region,
                                              const QStringList& kinds,
                                              int limit,
                                              int* totalOut = nullptr) const;
    ViewportHit hitTestAt(const QPointF& position) const;
    // 这些模型点是否都已落在绘图安全区内（四周留 margin 像素）。
    bool modelPointsOnScreen(const QVector<QVector3D>& points, double margin = 24.0) const;
    // 当前视图中已显示的 AI 标注签条矩形（与绘制同一排版），供检查与测试。
    QVector<QRectF> aiAnnotationLabelRects() const;
    int aiAnnotationCount() const noexcept { return aiAnnotations_.size(); }
    bool hasAiDecorations() const noexcept;
    CameraState cameraState() const;
    void setCameraState(const CameraState& state);
    void setDisplayOptions(const DisplayOptions& options);
    DisplayOptions displayOptions() const noexcept;
    // 节点拾取的临时隔离显示：保留所有广义节点，隐藏普通/超级/梁单元。
    // 调用方负责在拾取结束时关闭，以免改变普通建模视图。
    void setNodePickIsolationEnabled(bool enabled);
    QVector<int> scalarRangeElementIds() const;
    QVector<int> scalarRangeBeamElementIds() const;
    void beginOwnerPick(const QString& prompt = QString());
    void beginSubnodePick(const QString& prompt = QString());
    // 子节点拾取的光标预览（与几何模块画线一致）：光标下可拾取的节点画方框，光标旁的提示框显示
    // prompt、节点坐标与名称；anchorSubnodeId > 0 时从该节点到光标画虚线（下一段单元）。
    // beginSubnodePick 会清空，调用方在其后设置；prompt 为空时提示框只显示节点读数。
    void setSubnodePickGuide(const QString& prompt, int anchorSubnodeId = 0);
    // 子节点拾取中单击未落在子节点附近时，改拾取光标下的刚体实体（发 ownerPicked）。
    // beginSubnodePick 会关闭，调用方在其后打开。
    void setSubnodePickOwnerFallback(bool enabled);
    void beginElementPick(const QString& prompt = QString());
    void beginConstraintPick(const QString& prompt = QString());
    void beginBoundaryPick(const QString& prompt = QString());
    bool beginMeasurement();
    // 绘图区放置：悬停时按自动捕捉或工作平面求三维点（placementHovered），单击发 placementClicked。
    // 放置期间冻结投影基准，新建对象改变模型包围盒时视图不跳动；结束时换算回常规基准。
    void beginPlacement(const PlacementSettings& settings, const QString& prompt = QString());
    void setPlacementSettings(const PlacementSettings& settings);
    void setPlacementPreview(const PlacementPreview& preview);
    // 放置模式的键盘坐标输入（PlacementSettings::typedInput 时有效）：坐标字符累积到光标旁的
    // 输入框并实时预览目标点，回车解析后按 placementClicked 发出（与单击同一路径），
    // Backspace 删字、Esc 清空。返回 true 表示按键已处理。主窗口在焦点不在输入框时转发按键。
    bool handlePlacementKey(QKeyEvent* event);
    QString placementInputText() const;
    void endPickMode();
    PickMode pickMode() const noexcept;
    void setElementPickFilter(const QVector<int>& elementIds);
    void clearElementPickFilter();
    void setHighlightedOwnerIds(const QVector<int>& ownerIds);
    void flashHighlightedOwnerIds(const QVector<int>& ownerIds, int durationMs = 180);
    void flashHighlightedElementIds(const QVector<int>& elementIds, int durationMs = 180);
    void flashHighlightedBeamElementIds(const QVector<int>& beamElementIds, int durationMs = 180);
    void flashHighlightedElementSegment(int elementId, int segmentIndex, int durationMs = 180);
    void setConstraintPreview(const QVector<PreviewMarker>& markers,
                              const QVector<PreviewSegment>& segments);
    // 多格视图：绘图区按行排列多格，每格画同一模型和本格线段，共用相机（任一格旋转/平移/缩放，
    // 各格同步）。滚轮上下翻页，Ctrl+滚轮缩放；双击一格单独放大，Esc 或再双击回到多格。
    // 空列表恢复普通视图；格子标题不变时保留滚动位置和放大的格子。
    void setGalleryPanels(const QVector<GalleryPanel>& panels);
    bool galleryActive() const noexcept { return !galleryPanels_.isEmpty(); }
    int galleryFocusIndex() const noexcept { return galleryFocusIndex_; }
    void setGalleryFocus(int index);
    // 放大单格时 Esc 回到多格；返回 true 表示已处理。
    bool handleGalleryEscape();
    void setInflationChamberPreview(const QVector<InflationChamberPreview>& chambers);
    void setDrivePreview(const QVector<DrivePreview>& drives);
    void setPreviewTexts(const QVector<PreviewText>& texts);
    void setAiAnnotations(const QVector<AiAnnotation>& annotations);
    void addAiAnnotations(const QVector<AiAnnotation>& annotations);
    void clearAiAnnotations();
    void setAiLegend(const QVector<AiLegendEntry>& entries);
    void clearAiLegend();
    // 聚光灯模式：以当前显示选择集为目标，目标全彩、其余对象灰化半透明；
    // 与 showOnlySelection 的硬隐藏互斥使用，模型重绑定时自动退出。
    void setAiSpotlight(bool enabled);
    bool aiSpotlightActive() const noexcept { return aiSpotlightActive_; }
    // 聚光灯背景画法：默认为原线宽的半透明冷灰；开启后为可辨认的灰色细线、暗色小节点（如工程结构优化窗口）。
    void setSpotlightThinGhosts(bool thin);
    // 聚光灯直接给定亮显的单元、梁单元与节点（不经过选择集，因而不带选中光晕），亮显的单元画成
    // accent、节点画成 nodeAccent（无效时同 accent）；setAiSpotlight(false) 退出。
    void setSpotlightFocus(const QVector<int>& elementIds,
                           const QVector<int>& beamElementIds,
                           const QVector<int>& subnodeIds,
                           const QColor& accent,
                           const QColor& nodeAccent = QColor());
    QColor spotlightAccent() const { return spotlightAccentActive() ? spotlightAccent_ : QColor(); }
    QColor spotlightNodeAccent() const { return spotlightAccentActive() ? spotlightNodeAccent_ : QColor(); }
    void setElementScalarStyle(const ElementScalarStyle& style);
    void setNodalScalarStyle(const NodalScalarStyle& style);
    void setGroupPreviewStyle(const GroupPreviewStyle& style);
    void setGroundPlaneDisplay(const GroundPlaneDisplay& ground);
    void setOperationHint(const QString& text);
    void setDisplayStyle(const DisplayStyle& style);
    DisplayStyle displayStyle() const noexcept;
    QImage renderToImage(const QSize& imageSize);
    const gt::model::GuiModel* displayedModel() const noexcept { return guiModel_; }
    const gt::rendering::RenderSettings& renderSettings() const noexcept { return renderSettings_; }
    void setRenderSettings(const gt::rendering::RenderSettings& settings);
    bool studioRendered() const noexcept { return studioRendered_; }
    QPointF scaledPanOffsetForCanvas(const QRectF& canvasRect) const;

    // 几何模块显示层：层激活时（几何工作区）本视图冻结投影基准、画出几何对象与工作平面网格，
    // 结构模型照常显示，左键单击/框选、右键单击、光标移动交给该层；导航（右键拖动旋转、中键平移、
    // 滚轮缩放、中键双击全部显示）不变。
    void setGeometryLayer(gt::geometry::GeometryViewLayer* layer);
    gt::geometry::GeometryViewLayer* geometryLayer() const noexcept { return geometryLayer_; }
    // 不画外形的广义节点（几何工作区里由几何实体原位代表的刚体）；subnodeOwnerIds 中的连子节点也不画。
    void setHiddenOwnerIds(const QSet<int>& ownerIds, const QSet<int>& subnodeOwnerIds = {});
    // 参考线（结构工作区里几何模块的线）：画成虚线，被前面的实体遮住的部分不画。
    void setReferenceLines(std::vector<std::vector<QVector3D>> polylines);
    const std::vector<std::vector<QVector3D>>& referenceLines() const noexcept { return referenceLines_; }

    // —— GeometryViewLayer::Host ——
    QPointF layerProjectToScreen(const QVector3D& world, double* depth = nullptr) const override;
    QVector3D layerUnproject(const QPointF& screen, double depth) const override;
    double layerPixelsPerUnit() const override;
    quint64 layerViewRevision() const override;
    QSize layerViewSize() const override;
    bool layerSceneBounds(QVector3D* minPoint, QVector3D* maxPoint) const override;
    void layerFitAll() override;
    void layerSetViewAngles(double yawDeg, double pitchDeg) override;
    void layerRepaint() override;

signals:
    void selectedSubnodeIdsChanged(const QVector<int>& selectedSubnodeIds);
    void boxSelectionRequested(const QVector<int>& subnodeIds,
                               const QVector<int>& elementIds,
                               const QVector<int>& loadIds,
                               const QVector<int>& constraintIds,
                               const QVector<int>& superElementIds,
                               const QVector<int>& beamElementIds,
                               Qt::KeyboardModifiers modifiers,
                               bool pointPick);
    void ownerPicked(int ownerId);
    void subnodePicked(int subnodeId);
    void elementPicked(int elementId);
    void elementSegmentPicked(int elementId, int segmentIndex);
    void constraintPicked(int constraintId);
    void beamElementPicked(int beamElementId);
    void pickModeEnded();
    // 相机在两次绘制之间变了（旋转、平移、缩放、全部显示）；联动视图据此同步。
    void cameraChanged();
    void measurementActiveChanged(bool active);
    // snapKind 为 gt::modelling::SnapKind 的整数值；workPlaneAxis 为工作平面法向轴（0=X 1=Y 2=Z）。
    void placementHovered(const QVector3D& point, int snapKind, int workPlaneAxis);
    void placementClicked(const QVector3D& point, int snapKind, int workPlaneAxis);
    void placementHoverLeft();
    // 键入坐标的输入框内容变化（回车成功后为空）。
    void placementInputChanged(const QString& text);
    // 结构/分析视图里右键单击（未拖动、不在拾取模式）：主窗口据此弹出“问 AI”菜单。
    void contextClickRequested(const QPoint& globalPosition, const QPointF& localPosition);

protected:
    bool event(QEvent* event) override;
    void keyPressEvent(QKeyEvent* event) override;
    void leaveEvent(QEvent* event) override;
    void initializeGL() override;
    void resizeGL(int w, int h) override;
    void mousePressEvent(QMouseEvent* event) override;
    void mouseDoubleClickEvent(QMouseEvent* event) override;
    void mouseMoveEvent(QMouseEvent* event) override;
    void mouseReleaseEvent(QMouseEvent* event) override;
    void wheelEvent(QWheelEvent* event) override;
    void paintGL() override;

private:
    QString scalarColorRangeKey() const;
    void refreshScalarColorRange();
    std::array<double, 2> scalarLegendRange() const;
    std::array<double, 2> automaticScalarLegendRange() const;
    QRectF scalarLegendRect(const QRectF& safeRect, double overlayScale = 1.0) const;
    bool hitScalarLegend(const QPointF& position) const;
    void editScalarColorRange();
    QColor elementScalarColor(double value) const;
    QColor nodalScalarColor(double value) const;
    void cancelMouseInteraction();
    void clearMeasurement();
    void measureSubnode(int subnodeId);
    void measureElement(int elementId, bool beam);
    void showMeasuredPath(const QVector<int>& subnodeIds, const QString& title);
    struct ProjectionFrame {
        QVector3D center = QVector3D(0.0f, 0.0f, 0.0f);
        float scale = 1.0f;
        float extent = 1.0f;
        bool hasGeometry = false;
    };

    struct ProjectedSubnode {
        int id = 0;
        QPointF screenPoint;
        QVector3D modelPoint = QVector3D(0.0f, 0.0f, 0.0f);
    };

    struct CachedModelData {
        bool valid = false;
        bool hasGeometry = false;
        bool showSolidEdges = false;
        const gt::model::GuiModel* model = nullptr;
        QVector3D minPoint = QVector3D(0.0f, 0.0f, 0.0f);
        QVector3D maxPoint = QVector3D(0.0f, 0.0f, 0.0f);
        bool hasContentBounds = false;
        QVector3D contentMinPoint = QVector3D(0.0f, 0.0f, 0.0f);
        QVector3D contentMaxPoint = QVector3D(0.0f, 0.0f, 0.0f);
        std::vector<ProjectedSubnode> activeSubnodes;
        std::unordered_map<int, QVector3D> subnodeCoords;
        std::unordered_map<int, int> subnodeOwners;
        std::unordered_map<int, QVector<int>> ownerActiveSubnodeIds;
        std::unordered_map<int, QVector<int>> ownerInteractiveSubnodeIds;
        std::unordered_map<int, QVector3D> representativePoints;
    };

    struct PickedElement {
        int elementId = 0;
        int superElementId = 0;
        int beamElementId = 0;
        int segmentIndex = 0;
        QVector<int> subnodeIds;
        double distance = 1.0e100;
    };

    struct BoxSelectionHits {
        QVector<int> subnodeIds;
        QVector<int> elementIds;
        QVector<int> loadIds;
        QVector<int> constraintIds;
        QVector<int> superElementIds;
        QVector<int> beamElementIds;

        bool isEmpty() const noexcept {
            return subnodeIds.isEmpty()
                   && elementIds.isEmpty()
                   && loadIds.isEmpty()
                   && constraintIds.isEmpty()
                   && superElementIds.isEmpty()
                   && beamElementIds.isEmpty();
        }
    };

    struct SectionMeshProfilePoint {
        QVector2D position = QVector2D(0.0f, 0.0f);
        QVector2D normal = QVector2D(0.0f, 1.0f);
    };

    struct SectionMeshProfile {
        std::vector<SectionMeshProfilePoint> points;
        bool closed = true;
        bool smoothNormals = false;
    };

    // 现代 GL 通用批量顶点：世界坐标位置 + RGBA 颜色。投影/深度在顶点着色器里算。
    struct SceneBatchVertex {
        float position[3] = {0.0f, 0.0f, 0.0f};
        float color[4] = {1.0f, 1.0f, 1.0f, 1.0f};
    };
    // 线扩展顶点：段两端世界坐标(A/B) + 本顶点颜色 + 端标志(0=A,1=B) + 物理侧号(±1)。
    // 着色器统一从 A→B 方向算法向偏移，侧号沿边恒定 → AA 羽化均匀（避免斜向暗纹）。
    struct SceneLineVertex {
        float posA[3];
        float posB[3];
        float color[4];
        float endFlag;
        float side;
    };
    // 逐像素光照三角面顶点：世界坐标 + 世界法线 + 基色。法线在着色器里随相机旋转，
    // 片元做 Blinn-Phong + 环境/菲涅尔（金属度/粗糙度由 uniform 控制）。
    struct SceneLitVertex {
        float position[3];
        float normal[3];
        float color[4];
    };

    struct GpuSectionVertex {
        QVector3D basePosition = QVector3D(0.0f, 0.0f, 0.0f);
        QVector3D sectionOffset = QVector3D(0.0f, 0.0f, 0.0f);
        QVector3D normal = QVector3D(0.0f, 0.0f, 1.0f);
        QVector4D color = QVector4D(0.7f, 0.7f, 0.7f, 1.0f);
        QVector2D sectionCoord = QVector2D(0.0f, 0.0f);
        QVector4D stress0 = QVector4D(0.0f, 0.0f, 0.0f, 0.0f);
        QVector4D stress1 = QVector4D(0.0f, 0.0f, 0.0f, 0.0f);
        QVector4D renderFlags = QVector4D(0.0f, 0.0f, 0.0f, 0.0f);
        // x = 沿索轴的捻转圈数，y = 绕截面的角度，z = 材质代号（1 索、2 杆、3 梁），
        // w = 外层钢丝根数（端面和非索构件为 0，不画钢丝）。
        QVector4D cableCoord = QVector4D(0.0f, 0.0f, 0.0f, 0.0f);
    };

    struct GpuSectionMeshCache {
        bool valid = false;
        const gt::model::GuiModel* model = nullptr;
        bool selectionOnly = false;
        bool showSolidEdges = false;
        bool stressEnabled = false;
        double stressMaxAbs = 0.0;
        int revision = 0;
        int vertexCount = 0;
        int indexCount = 0;
    };

    enum class SectionRenderMaterial {
        Cable = 0,
        Rod,
        Beam
    };

    void renderBackgroundGL(const QRectF& canvasRect, const QRectF& safeRect);
    void renderBackgroundPainter(QPainter& painter, const QRectF& safeRect);
    void renderDrivePreview(QPainter& painter, const QRectF& viewRect, const ProjectionFrame& frame,
                            const std::unordered_map<int, QPointF>& pointMap, double ui, double fontScale) const;
    void renderForegroundOverlay(QPainter& painter,
                                 const QRectF& safeRect,
                                 const ProjectionFrame& frame,
                                 const std::vector<ProjectedSubnode>& projectedPoints,
                                 double overlayScale = 1.0);
    void renderGeometryPainter(QPainter& painter,
                               const QRectF& safeRect,
                               const ProjectionFrame& frame,
                               const std::vector<ProjectedSubnode>& projectedPoints);
    void renderGeometryGL(const QRectF& canvasRect,
                          const QRectF& safeRect,
                          const ProjectionFrame& frame,
                          const std::vector<ProjectedSubnode>& projectedPoints);
    void renderActualSectionsGL(const QRectF& safeRect,
                                const ProjectionFrame& frame,
                                const std::unordered_map<int, QPointF>& projectedPointMap,
                                const QPointF& effectivePanOffset);
    void renderMembranePrincipalDirectionsGL(const QRectF& safeRect,
                                             const ProjectionFrame& frame,
                                             const QPointF& effectivePanOffset);
    void invalidateSectionGpuCache();
    void destroySectionGpuResources();
    void initializeSectionShader();
    void initializeSectionGpuShader();
    // —— 现代 GL 场景渲染（方案B，逐 pass 迁移，GT_MODERN_GL 开关）——
    void initializeSceneBatchShader();
    bool renderSceneModernGL(const QRectF& canvasRect,
                             const QRectF& safeRect,
                             const ProjectionFrame& frame,
                             const std::vector<ProjectedSubnode>& projectedPoints,
                             bool imageExport = false);
    void setSceneProjectionUniforms(QOpenGLShaderProgram* program,
                                    const QRectF& safeRect,
                                    const ProjectionFrame& frame,
                                    const QPointF& effectivePanOffset,
                                    float depthBias,
                                    bool screenSpace);
    // mode=GL_TRIANGLES 直接画；GL_LINES/GL_POINTS 在着色器里按屏幕像素扩成三角带
    // （pixelSize=线宽/点直径，像素），从而不依赖 glLineWidth>1 / glPointSize（核心模式已弃）。
    // screenSpace=true 时 vertices.position 已是屏幕像素(xy)+深度(z)，跳过世界投影（背景/箭头）。
    void drawSceneBatch(GLenum mode,
                        const QRectF& safeRect,
                        const ProjectionFrame& frame,
                        const QPointF& effectivePanOffset,
                        float depthBias,
                        const std::vector<SceneBatchVertex>& vertices,
                        float pixelSize = 1.0f,
                        bool screenSpace = false);
    // 把 GL_LINES 顶点对扩成三角带顶点（每段 6 个），供即时绘制与缓存共用。
    static void expandLineBatch(const std::vector<SceneBatchVertex>& vertices,
                                std::vector<SceneLineVertex>& out);
    // 逐像素光照三角面绘制（金属度/粗糙度控制材质：杆金属、索半金属、膜织物、刚体）。
    void drawSceneLitBatch(const QRectF& safeRect,
                           const ProjectionFrame& frame,
                           const QPointF& effectivePanOffset,
                           float depthBias,
                            const std::vector<SceneLitVertex>& vertices,
                            float metalness,
                            float roughness,
                            QOpenGLBuffer* cachedBuffer = nullptr,
                            bool upload = true,
                            float transmission = 0.0f,
                            float opacity = 1.0f);
    // 真实感光照（世界坐标太阳 + 天空/地面环境光 + 膜透光）：实际截面显示且没有云图时启用。
    bool realisticLightingActive() const;
    // 现代 GL 背景渐变（屏幕空间三角面）；着色器不可用时回退固定管线。
    void renderBackgroundModern(const QRectF& canvasRect);
    // 线单元主线框 VBO 缓存：几何/颜色与相机无关，签名不变时跨帧复用（旋转/缩放/平移零重建）。
    quint64 computeWireframeCacheSignature() const;
    void ensureWireframeCache();
    void drawWireframeCache(const QRectF& safeRect,
                            const ProjectionFrame& frame,
                            const QPointF& effectivePanOffset);
    struct WireframeCacheRange;
    // 按区间画一块已扩展好的线顶点缓冲（每区间一个线宽）。
    void drawLineBuffer(QOpenGLBuffer& buffer,
                        const std::vector<WireframeCacheRange>& ranges,
                        const QRectF& safeRect,
                        const ProjectionFrame& frame,
                        const QPointF& effectivePanOffset,
                        float depthBias);
    void invalidateWireframeCache();
    quint64 computeBeamLineCacheSignature() const;
    void ensureBeamLineCache();
    void drawBeamLineCache(const QRectF& safeRect,
                           const ProjectionFrame& frame,
                           const QPointF& effectivePanOffset);
    void invalidateBeamLineCache();
    bool bindSectionShader(const QRectF& safeRect,
                           const ProjectionFrame& frame,
                           const QPointF& effectivePanOffset);
    void releaseSectionShader();
    bool renderActualSectionsGpuGL(const QRectF& safeRect,
                                   const ProjectionFrame& frame,
                                   const std::unordered_map<int, QPointF>& projectedPointMap,
                                   const QPointF& effectivePanOffset);
    bool ensureSectionGpuCache(const QRectF& safeRect,
                               const ProjectionFrame& frame,
                               const std::unordered_map<int, QPointF>& projectedPointMap);
    bool buildSectionGpuMesh(const QRectF& safeRect,
                             const ProjectionFrame& frame,
                             const std::unordered_map<int, QPointF>& projectedPointMap,
                             std::vector<GpuSectionVertex>* verticesOut,
                             std::vector<unsigned int>* indicesOut);
    void appendSectionSegmentGpuMesh(const QVector3D& start,
                                     const QVector3D& end,
                                     const QJsonObject& sectionParameters,
                                     double area,
                                     const QColor& sourceColor,
                                     SectionRenderMaterial material,
                                     const QVector3D& localYHint,
                                     const ElementScalarStyle::BeamStressState* beamStressState,
                                     double uniformStressMpa,
                                     bool selected,
                                     std::vector<GpuSectionVertex>* verticesOut,
                                     std::vector<unsigned int>* indicesOut,
                                     double cablePhase = 0.0,
                                     const QVector3D& startMiter = QVector3D(),
                                     const QVector3D& endMiter = QVector3D()) const;
    void renderActualSectionSegmentGL(const QVector3D& start,
                                      const QVector3D& end,
                                      const QJsonObject& sectionParameters,
                                      double area,
                                      const QColor& sourceColor,
                                      SectionRenderMaterial material,
                                      const QVector3D& localYHint,
                                      const ElementScalarStyle::BeamStressState* beamStressState,
                                      double uniformStressMpa,
                                      bool selected,
                                      const QRectF& safeRect,
                                      const ProjectionFrame& frame,
                                      const QPointF& effectivePanOffset);
    bool buildSectionProfiles(const QJsonObject& sectionParameters,
                              double area,
                              std::vector<SectionMeshProfile>* profilesOut) const;
    QColor materialColorForSection(SectionRenderMaterial material) const;
    QPointF screenPointForRotatedPoint(const QVector3D& rotatedPoint,
                                       const QRectF& safeRect,
                                       const ProjectionFrame& frame,
                                       const QPointF& effectivePanOffset) const;
    ProjectionFrame computeProjectionFrame(const QRectF& viewRect) const;
    bool isElementGhostedBySpotlight(int elementId) const;
    bool isBeamGhostedBySpotlight(int beamElementId) const;
    bool isSubnodeGhostedBySpotlight(int subnodeId) const;
    bool isOwnerGhostedBySpotlight(const gt::model::GeneralizedNode& node) const;
    static QColor spotlightGhostColor(const QColor& baseColor);
    bool isOwnerFlashing(int ownerId) const;
    bool isBeamElementFlashing(int beamElementId) const;
    double flashPulseFactor() const;
    void ensureFlashPulseTimer();
    QVector3D applyViewRotation(const QVector3D& point, const QVector3D& center) const;
    static QVector3D applyViewRotationWithAngles(const QVector3D& point,
                                                 const QVector3D& center,
                                                 float yawDeg,
                                                 float pitchDeg);
    void startCameraAnimation(float targetYawDeg,
                              float targetPitchDeg,
                              float targetZoomScale,
                              const QPointF& targetPanOffset,
                              int durationMs);
    QVector3D applyInverseViewRotation(const QVector3D& rotatedPoint, const QVector3D& center) const;
    QPointF rotatedPointToScreen(const QVector3D& rotatedPoint, const QRectF& viewRect, float scale) const;
    QPointF rotatedPointToScreenWithPan(const QVector3D& rotatedPoint,
                                        const QRectF& viewRect,
                                        float scale,
                                        const QPointF& panOffset) const;
    double normalizedDepth(const QVector3D& rotatedPoint, float extent) const;
    QPointF projectPoint(const QVector3D& point, const QRectF& viewRect, float scale, const QVector3D& center) const;
    QPointF projectDirectionVector(const QVector3D& vector, float scale) const;
    std::vector<ProjectedSubnode> projectedSubnodes(const QRectF& viewRect, const ProjectionFrame& frame) const;
    // 一帧绘制共用的“子节点 id → 屏幕点”表，projectedPoints 须是本帧 projectedSubnodes 的结果。
    // 返回的引用到下一次调用为止有效：只给场景绘制与前景叠加层这两个顶层绘制函数用，
    // 拾取、视图描述等仍各建各的表。
    const std::unordered_map<int, QPointF>& framePointMap(const std::vector<ProjectedSubnode>& projectedPoints) const;
    bool shouldRenderSubnodes() const noexcept;
    bool isDisplaySubnodeSelected(int subnodeId) const;
    bool isElementSelected(int elementId) const;
    bool isSuperElementSelected(int superElementId) const;
    bool isBeamElementSelected(int beamElementId) const;
    bool selectionOnlyActive() const noexcept;
    bool selectionFilterHasSubnode(int subnodeId) const;
    bool shouldRenderOwnerBySelection(const gt::model::GeneralizedNode& node) const;
    bool elementPickFilterActiveForElementPick() const noexcept;
    bool elementPassesPickFilter(int elementId) const noexcept;
    bool shouldRenderElementBySelection(const gt::model::Element& element) const;
    bool shouldRenderSuperElementBySelection(const gt::model::SuperElement& superElement) const;
    bool shouldRenderBeamElementBySelection(const gt::model::BeamElement& beamElement) const;
    bool shouldRenderPointLoadBySelection(int loadId) const;
    bool shouldRenderLineLoadBySelection(int loadId) const;
    bool shouldRenderSurfaceLoadBySelection(int loadId) const;
    bool shouldRenderInflationLoadBySelection(int loadId) const;
    bool shouldRenderConstraintBySelection(int constraintId) const;
    bool shouldRenderPreviewTextBySelection(const PreviewText& previewText) const;
    bool tryAiAnnotationAnchor(const AiAnnotation& annotation,
                               const QRectF& safeRect,
                               const ProjectionFrame& frame,
                               const std::unordered_map<int, QPointF>& projectedPointMap,
                               QPointF* screenPointOut) const;
    // 标注排版：逐个在锚点周围找不与已放标签、图例重叠的位置；紧凑数值标签放不下就隐藏，
    // 锚点在视野外的只在边缘画指示。绘制与 describeView 共用，保证 AI 读到的统计与屏幕一致。
    struct AnnotationPlacement {
        const AiAnnotation* annotation = nullptr;
        bool ai = false;
        QString text;
        QPointF anchor;
        QPointF dimensionStart;
        QPointF dimensionEnd;
        QRectF box;
        bool placed = false;
        bool offscreen = false;
        bool leader = true;
    };
    QVector<AnnotationPlacement> layoutAnnotations(const QRectF& safeRect,
                                                   const ProjectionFrame& frame,
                                                   const std::unordered_map<int, QPointF>& projectedPointMap,
                                                   double overlayScale,
                                                   AiAnnotationLayoutStats* statsOut) const;
    QVector<QRectF> overlayObstacleRects(const QRectF& safeRect, double overlayScale) const;
    // 标注锚点用的子节点屏幕坐标：显示模型的投影，加上只在参考模型里有的子节点（与绘制一致）。
    std::unordered_map<int, QPointF> annotationPointMap(const QRectF& safeRect,
                                                        const ProjectionFrame& frame,
                                                        const std::vector<ProjectedSubnode>& projectedPoints) const;
    QRectF aiLegendRect(const QRectF& safeRect, double overlayScale) const;
    static QFont annotationFont(double overlayFontScale, bool compact);
    bool hasFrozenSelectionOnlyFilter() const noexcept;
    void captureSelectionOnlyFilter();
    void clearSelectionOnlyFilter();
    void rebuildSelectionFilterCache();
    bool isElementHighlighted(int elementId) const;
    bool isElementSegmentHighlighted(int elementId, std::size_t segmentIndex) const;
    bool isOwnerSelected(int ownerId) const;
    QVector<int> selectedOwnerIds() const;
    QVector<int> activeSubnodeIdsForOwner(int ownerId) const;
    QVector<int> interactiveSubnodeIdsForOwner(int ownerId) const;
    QVector3D representativePointForNode(const gt::model::GeneralizedNode& node) const;
    PickedElement nearestElementAt(const QPointF& screenPoint,
                                   const std::unordered_map<int, QPointF>& projectedPointMap,
                                   bool lineOnly = false) const;
    int nearestConstraintAt(const QPointF& screenPoint,
                            const std::unordered_map<int, QPointF>& projectedPointMap,
                            double* distanceOut = nullptr) const;
    int nearestSubnodeAt(const QPointF& screenPoint,
                         const std::vector<ProjectedSubnode>& points,
                         double* distanceOut = nullptr) const;
    int ownerAt(const QPointF& screenPoint,
                const QRectF& safeRect,
                const ProjectionFrame& frame,
                const std::vector<ProjectedSubnode>& points) const;
    int entityOwnerAt(const QPointF& screenPoint,
                      const QRectF& safeRect,
                      const ProjectionFrame& frame) const;
    double pointToSegmentDistance(const QPointF& point, const QPointF& a, const QPointF& b) const;
    bool pointInTriangle(const QPointF& point, const QPointF& a, const QPointF& b, const QPointF& c) const;
    QColor baseColorForElement(const gt::model::Element& element) const;
    float lineWidthForElement(const gt::model::Element& element) const;
    QColor colorForElement(const gt::model::Element& element) const;
    float lineWidthForBeamElement() const;
    float typicalNodeSpacing() const;
    float nodeCorePixelSize(const ProjectionFrame& frame) const;
    static float nodeGlowPixelSize(float corePixels);
    QColor colorForBeamElement(const gt::model::BeamElement& beamElement) const;
    QColor previewColorForOwner(int ownerId) const;
    QColor previewColorForSubnode(int subnodeId) const;
    QPointF screenPointForSubnode(int subnodeId,
                                  const QRectF& safeRect,
                                  const ProjectionFrame& frame,
                                  const std::unordered_map<int, QPointF>& projectedPointMap) const;
    bool tryScreenPointForSubnode(int subnodeId,
                                  const QRectF& safeRect,
                                  const ProjectionFrame& frame,
                                  const std::unordered_map<int, QPointF>& projectedPointMap,
                                  QPointF* screenPointOut,
                                  QVector3D* modelPointOut = nullptr,
                                  QVector3D* rotatedPointOut = nullptr) const;
    QRectF currentSafeRect() const;
    QRectF safeRectForCanvas(const QRectF& canvasRect) const;
    // 多格视图：格子排布（列数、格子尺寸、内容总高），格子矩形（含抬头，已扣滚动）。
    struct GalleryLayout {
        int columns = 1;
        double gap = 0.0;
        double header = 0.0;
        double cellWidth = 1.0;
        double cellHeight = 1.0;
        double contentHeight = 0.0;
    };
    bool galleryGridActive() const noexcept { return !galleryPanels_.isEmpty() && galleryFocusIndex_ < 0; }
    GalleryLayout galleryLayout() const;
    QRectF galleryCellRect(const GalleryLayout& layout, int index) const;
    int galleryCellAt(const QPointF& position) const;
    void clampGalleryScroll();
    void paintGallery();
    void drawGalleryCellChrome(QPainter& painter, const GalleryPanel& panel, const QRectF& cell, double header, bool hovered);
    void drawGalleryScrollBar(QPainter& painter, const GalleryLayout& layout);
    // 放大单格时视口顶部的抬头条（返回按钮 + 标题 + 标签）；backButton 为返回按钮区域。
    QRectF galleryFocusBanner(QRectF* backButton) const;
    void drawGalleryFocusBanner(QPainter& painter);
    const QVector<PreviewSegment>& activePreviewSegments() const;
    void renderAxisOverlay(QPainter& painter, const QPointF& origin, double overlayUi, double overlayFontScale);
    QRectF selectionRect() const;
    QVector<int> collectOwnerHits(const QRectF& box,
                                  const QRectF& safeRect,
                                  const ProjectionFrame& frame,
                                  const std::vector<ProjectedSubnode>& points,
                                  bool useCrossing) const;
    bool ownerHitsRect(const gt::model::GeneralizedNode& node,
                       const QRectF& box,
                       const QRectF& safeRect,
                       const ProjectionFrame& frame,
                       const std::unordered_map<int, QPointF>& pointMap,
                       bool useCrossing) const;
    void updateSelectionFromRect(Qt::KeyboardModifiers modifiers);
    BoxSelectionHits collectSelectionHits(const QRectF& box,
                                          const QRectF& safeRect,
                                          const ProjectionFrame& frame,
                                          const std::vector<ProjectedSubnode>& points,
                                          bool useCrossing) const;
    bool segmentHitsRect(const QPointF& a, const QPointF& b, const QRectF& rect) const;
    void setSingleSelection(int subnodeId);
    void toggleSelection(int subnodeId);
    void addSelection(int subnodeId);
    void setSingleOwnerSelection(int ownerId);
    void toggleOwnerSelection(int ownerId);
    void addOwnerSelection(int ownerId);
    void clearSelectionInternal(bool emitSignal);
    void updateCursorForMode();
    void applyZoomFactor(float factor);
    void applyZoomFactorAt(float factor, const QPointF& screenPoint);
    void zoomToSelectionRect();
    bool isOwnerHighlighted(int ownerId) const;
    QColor previewColorForBeamElement(int beamElementId) const;
    bool tryBuildOrbitAnchor(const QPointF& screenPoint, QVector3D* modelPointOut) const;
    bool tryOrbitAnchorFromNode(const QPointF& screenPoint,
                                const QRectF& safeRect,
                                const ProjectionFrame& frame,
                                QVector3D* modelPointOut) const;
    bool tryOrbitAnchorFromLineElement(const QPointF& screenPoint,
                                       const QRectF& safeRect,
                                       const ProjectionFrame& frame,
                                       const std::unordered_map<int, QPointF>& projectedPointMap,
                                       QVector3D* modelPointOut) const;
    bool tryOrbitAnchorFromMembrane(const QPointF& screenPoint,
                                    const QRectF& safeRect,
                                    const ProjectionFrame& frame,
                                    const std::unordered_map<int, QPointF>& projectedPointMap,
                                    QVector3D* modelPointOut) const;
    void updatePanForOrbitAnchor(const QPointF& screenPoint, const QVector3D& modelPoint);
    struct PlacementHoverState {
        bool valid = false;
        QPointF screenPoint;
        QVector3D point = QVector3D(0.0f, 0.0f, 0.0f);
        gt::modelling::SnapKind snapKind = gt::modelling::SnapKind::None;
        int planeAxis = 2;
    };
    int placementPlaneAxis() const;
    bool computePlacementPoint(const QPointF& screenPoint, bool allowSnap, PlacementHoverState* stateOut) const;
    // 视线（正交投影，origin + t·direction）与某广义节点网格的最近交点。
    bool intersectOwnerMesh(int ownerId, const QVector3D& origin, const QVector3D& direction, QVector3D* hitOut) const;
    void updatePlacementHover(const QPointF& screenPoint, Qt::KeyboardModifiers modifiers, bool notify);
    void ensurePlacementSnapCandidates() const;
    void renderPlacementOverlay(QPainter& painter, const QRectF& safeRect, const ProjectionFrame& frame);
    void renderSubnodePickOverlay(QPainter& painter,
                                  const QRectF& safeRect,
                                  const ProjectionFrame& frame,
                                  const std::vector<ProjectedSubnode>& projectedPoints);
    // —— 几何模块显示层 ——
    bool geometryLayerActive() const noexcept;
    // 层激活且没有其他拾取模式：左键/右键单击与光标移动交给层。
    bool geometryLayerInteractive() const noexcept;
    void handleGeometryLayerActiveChanged(bool active);
    void refreshRetainedMeshPicking();
    void freezeLayerFrame();
    void releaseLayerFrame();
    // 结构模型与几何对象合起来的包围盒。
    bool combinedSceneBounds(QVector3D* minPoint, QVector3D* maxPoint) const;
    void renderGeometryLayerGridGL(const QRectF& safeRect, const ProjectionFrame& frame, const QPointF& effectivePanOffset);
    void renderGeometryLayerGL(const QRectF& canvasRect,
                               const QRectF& safeRect,
                               const ProjectionFrame& frame,
                               const QPointF& effectivePanOffset);
    void renderGeometryLayerPainter(QPainter& painter, const QRectF& safeRect, bool includeItems);
    void renderReferenceLinesGL(const QRectF& safeRect, const ProjectionFrame& frame, const QPointF& effectivePanOffset);
    void renderReferenceLinesPainter(QPainter& painter);
    // 刚体表面与棱线的颜色（几何工作区的实体与建模中的刚体画法一致）。
    QColor rigidBodyFillColor() const;
    QColor rigidBodyWireColor(bool highlighted) const;
    void ensureGeometryLayerGpuCache();
    void destroyGeometryLayerGpuResources();
    // 键入坐标的输入框与目标点预览；readoutBox 为光标旁坐标读数框（无效时输入框放在视图底部）。
    void renderPlacementInputOverlay(QPainter& painter,
                                     const QRectF& safeRect,
                                     const ProjectionFrame& frame,
                                     const QRectF& readoutBox);
    bool resolvePlacementInput(QVector3D* point, QString* error) const;
    void setPlacementInputText(const QString& text);
    void releasePlacementFrame();
    void invalidateModelCache();
    void ensureModelCache() const;
    int cachedOwnerIdForSubnode(int subnodeId) const;
    bool tryNodalScalarValueForSubnode(int subnodeId, double* valueOut) const;
    bool tryNodalScalarColorForSubnode(int subnodeId, float alpha, QColor* colorOut) const;
    bool tryNodalScalarColorForElement(const gt::model::Element& element, float alpha, QColor* colorOut) const;
    bool tryNodalScalarColorForBeamElement(const gt::model::BeamElement& beamElement, float alpha, QColor* colorOut) const;
    bool tryNodalScalarColorForOwner(const gt::model::GeneralizedNode& node, float alpha, QColor* colorOut) const;
    bool tryNodalScalarColorForNodePoint(const gt::model::GeneralizedNode& node,
                                         const QVector3D& point,
                                         float alpha,
                                         QColor* colorOut) const;
    std::array<QVector3D, 4> groundPlaneCorners(double z) const;

    const gt::model::GuiModel* guiModel_ = nullptr;
    const gt::model::GuiModel* projectionAnchorModel_ = nullptr;
    const gt::model::GuiModel* referenceModel_ = nullptr;
    QVector<int> selectedSubnodeIds_;
    QVector<int> selectedDisplaySubnodeIds_;
    QVector<int> selectedOwnerIds_;
    QVector<int> selectedElementIds_;
    QVector<int> selectedConstraintIds_;
    QVector<int> selectedSuperElementIds_;
    QVector<int> selectedBeamElementIds_;
    QVector<int> selectedPointLoadIds_;
    QVector<int> selectedLineLoadIds_;
    QVector<int> selectedSurfaceLoadIds_;
    QVector<int> selectedInflationLoadIds_;
    bool selectionOnlyFilterCaptured_ = false;
    QSet<int> selectedDisplaySubnodeIdSet_;
    QSet<int> selectedOwnerIdSet_;
    QSet<int> selectedElementIdSet_;
    QSet<int> selectedConstraintIdSet_;
    QSet<int> selectedSuperElementIdSet_;
    QSet<int> selectedBeamElementIdSet_;
    QSet<int> selectedPointLoadIdSet_;
    QSet<int> selectedLineLoadIdSet_;
    QSet<int> selectedSurfaceLoadIdSet_;
    QSet<int> selectedInflationLoadIdSet_;
    QSet<int> selectionFilterSubnodeIdSet_;
    QSet<int> selectionOnlyOwnerIdSet_;
    QSet<int> selectionOnlyElementIdSet_;
    QSet<int> selectionOnlySubnodeIdSet_;
    QSet<int> selectionOnlyConstraintIdSet_;
    QSet<int> selectionOnlySuperElementIdSet_;
    QSet<int> selectionOnlyBeamElementIdSet_;
    QSet<int> selectionOnlyPointLoadIdSet_;
    QSet<int> selectionOnlyLineLoadIdSet_;
    QSet<int> selectionOnlySurfaceLoadIdSet_;
    QSet<int> selectionOnlyInflationLoadIdSet_;
    bool elementPickFilterActive_ = false;
    QSet<int> elementPickFilterIdSet_;
    QVector<int> highlightedOwnerIds_;
    QVector<int> flashingOwnerIds_;
    QVector<int> flashingElementIds_;
    QVector<int> flashingBeamElementIds_;
    int flashingElementSegmentElementId_ = 0;
    int flashingElementSegmentIndex_ = 0;
    QVector<PreviewMarker> previewMarkers_;
    QVector<PreviewSegment> previewSegments_;
    QVector<GalleryPanel> galleryPanels_;
    int galleryFocusIndex_ = -1;
    int galleryHoverIndex_ = -1;
    // 正在绘制的格子（-1：不在多格绘制中）。
    int galleryCellIndex_ = -1;
    double galleryScroll_ = 0.0;
    QVector<InflationChamberPreview> previewInflationChambers_;
    QVector<PreviewText> previewTexts_;
    QVector<DrivePreview> drivePreviews_;
    QVector<AiAnnotation> aiAnnotations_;
    QVector<AiAnnotation> measurementAnnotations_;
    QVector<PreviewMarker> measurementMarkers_;
    QVector<PreviewSegment> measurementSegments_;
    int measurementStartSubnodeId_ = 0;
    QVector<AiLegendEntry> aiLegend_;
    QVariantAnimation* cameraAnimation_ = nullptr;
    bool aiSpotlightActive_ = false;
    bool spotlightThinGhosts_ = false;
    QColor spotlightAccent_;
    QColor spotlightNodeAccent_;
    bool spotlightAccentActive() const noexcept;
    QColor spotlightGhostNodeColor() const;
    QColor spotlightGhostColorFor(const QColor& baseColor) const;
    float spotlightGhostWidth(float width) const;
    float spotlightBeamWidth(int beamElementId) const;
    QTimer* flashPulseTimer_ = nullptr;
    QElapsedTimer flashPulseClock_;
    GroundPlaneDisplay groundPlaneDisplay_;
    ElementScalarStyle elementScalarStyle_;
    NodalScalarStyle nodalScalarStyle_;
    // View-only overrides survive frame/style refreshes, separately for each quantity.
    QHash<QString, std::array<double, 2>> scalarColorRanges_;
    std::optional<std::array<double, 2>> customScalarColorRange_;
    GroupPreviewStyle groupPreviewStyle_;
    gt::rendering::RenderSettings renderSettings_;
    std::unique_ptr<gt::rendering::StudioRenderer> studio_;
    bool studioRendered_ = false;
    bool renderStudio(const QRectF& canvas, const QRectF& safeRect, const ProjectionFrame& frame,
                      const QPointF& pan, bool imageExport);
    DisplayStyle displayStyle_ = defaultDisplayStyle();
    QOpenGLShaderProgram* sectionShaderProgram_ = nullptr;
    bool sectionShaderTried_ = false;
    QOpenGLShaderProgram* sectionGpuShaderProgram_ = nullptr;
    bool sectionGpuShaderTried_ = false;
    bool sectionGpuSupported_ = true;
    bool sectionVaoSupported_ = true;
    QOpenGLVertexArrayObject sectionVertexArray_;
    QOpenGLBuffer sectionVertexBuffer_{QOpenGLBuffer::VertexBuffer};
    QOpenGLBuffer sectionIndexBuffer_{QOpenGLBuffer::IndexBuffer};
    GpuSectionMeshCache sectionGpuCache_;
    int sectionGpuRevision_ = 1;
    // —— 现代 GL 场景渲染（方案B）——世界坐标 VBO + 着色器，投影/深度在 GPU 上算。
    // GT_MODERN_GL 环境变量开启（逐 pass 迁移期的对照开关）。
    QOpenGLShaderProgram* sceneBatchShaderProgram_ = nullptr;   // 三角面：位置+颜色（无光照）
    QOpenGLShaderProgram* sceneLitShaderProgram_ = nullptr;     // 三角面：逐像素光照（法线+材质）
    QOpenGLShaderProgram* sceneLineShaderProgram_ = nullptr;    // 线：屏幕像素扩三角带
    QOpenGLShaderProgram* scenePointShaderProgram_ = nullptr;   // 点：屏幕像素扩四边形
    bool sceneBatchShaderTried_ = false;
    QOpenGLVertexArrayObject sceneBatchVertexArray_;
    QOpenGLBuffer sceneBatchVertexBuffer_{QOpenGLBuffer::VertexBuffer};
    bool modernSceneGlEnabled_ = false;
    // 当前渲染目标的画布像素尺寸（实时=控件尺寸，导出=图像尺寸）。用于像素→NDC 映射，
    // 避免导出时误用控件尺寸。每帧在 renderBackgroundModern/renderSceneModernGL 起始设置。
    QSizeF sceneRenderCanvasSize_;
    // 线单元主线框缓存：一整块持久 VBO 存所有桶的扩展三角带顶点，按线宽分区分次绘制。
    // 签名(computeWireframeCacheSignature)基于模型/选择/标量/显示项(与相机无关)，变了才重建。
    struct WireframeCacheRange {
        float width = 1.0f;
        int first = 0;
        int count = 0;
    };
    QOpenGLBuffer wireframeCacheBuffer_{QOpenGLBuffer::VertexBuffer};
    std::vector<WireframeCacheRange> wireframeCacheRanges_;
    quint64 wireframeCacheSignature_ = 0;
    bool wireframeCacheValid_ = false;
    QOpenGLBuffer beamLineCacheBuffer_{QOpenGLBuffer::VertexBuffer};
    std::vector<WireframeCacheRange> beamLineCacheRanges_;
    quint64 beamLineCacheSignature_ = 0;
    bool beamLineCacheValid_ = false;
    // Opaque membrane geometry and lighting normals are independent of the camera.
    QOpenGLBuffer membraneSurfaceBuffer_{QOpenGLBuffer::VertexBuffer};
    std::vector<SceneLitVertex> membraneSurfaceVertices_;
    quint64 membraneSurfaceSignature_ = 0;
    bool membraneSurfaceValid_ = false;
    // 模型缓存重建计数（几何/坐标/动画变化信号），ensureModelCache 每次重建 +1。
    mutable quint64 modelCacheBuildId_ = 0;
    // 节点典型间距缓存（随 modelCacheBuildId_ 失效），供自适应节点尺寸使用。
    mutable bool nodeSpacingCacheValid_ = false;
    mutable quint64 nodeSpacingCacheBuildId_ = 0;
    mutable float nodeSpacingCache_ = 0.0f;
    QString operationHint_;
    // —— 子节点拾取的光标预览（setSubnodePickGuide）——
    QString subnodePickPrompt_;
    int subnodePickAnchorId_ = 0;
    bool subnodePickOwnerFallback_ = false;
    QPointF pickCursorPos_;
    bool pickCursorInside_ = false;
    // —— 绘图区放置模式 ——
    PlacementSettings placementSettings_;
    PlacementPreview placementPreview_;
    PlacementHoverState placementHover_;
    // 键入坐标的缓冲；placementInputError_ 为上次回车解析失败的原因（继续键入即清除）。
    QString placementInputText_;
    QString placementInputError_;
    mutable std::vector<gt::modelling::SnapCandidate> placementSnapCandidates_;
    mutable bool placementSnapCacheValid_ = false;
    mutable quint64 placementSnapCacheBuildId_ = 0;
    mutable const gt::model::GuiModel* placementSnapCacheModel_ = nullptr;
    // 放置期间冻结的投影基准（中心 + 定比例用的范围），见 computeProjectionFrame。
    // 几何模块显示层激活时同样冻结（layerFrameFrozen_），共用中心与范围。
    bool placementFrameFrozen_ = false;
    bool layerFrameFrozen_ = false;
    QVector3D placementFrameCenter_ = QVector3D(0.0f, 0.0f, 0.0f);
    float placementFrameExtent_ = 10.0f;
    DisplayOptions displayOptions_;
    bool nodePickIsolationEnabled_ = false;
    InteractionMode interactionMode_ = InteractionMode::Selection;
    PickMode pickMode_ = PickMode::None;
    bool mousePressed_ = false;
    bool rightMousePressed_ = false;
    bool middleMousePressed_ = false;
    QPointF lastPanMousePos_;
    bool dragSelecting_ = false;
    QPoint pressPos_;
    QPoint currentPos_;
    QPoint lastMousePos_;
    float yawDeg_ = 34.0f;
    float pitchDeg_ = 24.0f;
    float zoomScale_ = 1.0f;
    QPointF panOffset_;
    CameraState lastPaintedCamera_;
    bool orbitAnchorActive_ = false;
    QPointF orbitAnchorScreenPos_;
    QVector3D orbitAnchorModelPoint_ = QVector3D(0.0f, 0.0f, 0.0f);
    // 右键按下位置与是否已拖动：几何工作区里右键单击（未拖动）= 回车。
    QPointF rightPressPos_;
    bool rightDragged_ = false;
    gt::geometry::GeometryViewLayer* geometryLayer_ = nullptr;
    QSet<int> hiddenOwnerIds_;
    QSet<int> hiddenSubnodeOwnerIds_;
    std::vector<std::vector<QVector3D>> referenceLines_;
    // 几何层的 GPU 缓冲：图元或选中状态变化时重建，旋转/缩放只改 uniform。
    struct GeometryLayerGpuCache;
    std::unique_ptr<GeometryLayerGpuCache> geometryLayerGpu_;
    // 刚体（真实节点、实体）的表面与棱线与相机无关：签名不变时跨帧复用，缩放/旋转不重建。
    // 选中/悬停的刚体不进缓存，仍逐帧画（要发光）。
    struct RigidBodyGpuCache;
    std::unique_ptr<RigidBodyGpuCache> rigidBodyGpu_;
    quint64 computeRigidBodyCacheSignature() const;
    void ensureRigidBodyCache();
    void drawRigidBodyCache(const QRectF& safeRect, const ProjectionFrame& frame, const QPointF& effectivePanOffset);
    bool rigidBodyCachedOwner(int ownerId) const;
    void drawSceneLitIndexed(const QRectF& safeRect,
                             const ProjectionFrame& frame,
                             const QPointF& effectivePanOffset,
                             QOpenGLBuffer& vertices,
                             QOpenGLBuffer& indices,
                             const std::vector<std::pair<int, int>>& runs, // (first index, count)
                             float metalness,
                             float roughness);
    int ownerFlashSerial_ = 0;
    int elementFlashSerial_ = 0;
    int beamFlashSerial_ = 0;
    bool animationPlaybackActive_ = false;
    mutable CachedModelData modelCache_;
    // 绘制用的“子节点 id → 屏幕点”表（framePointMap）：表结点随模型缓存建一次，之后每帧只改写数值。
    mutable std::unordered_map<int, QPointF> framePointMap_;
    mutable std::vector<QPointF*> framePointSlots_;
    mutable quint64 framePointMapBuildId_ = 0;

    // 线单元批量绘制缓冲：按线宽分桶累积已投影的屏幕坐标+逐顶点颜色，
    // 用 glDrawArrays 一桶一次提交，替代逐单元 glBegin/glEnd（动画掉帧主因之一）。
    // 作为成员跨帧复用，避免每帧堆分配。
    struct BatchedLineGroup {
        float width = 1.0f;
        std::vector<float> vertices; // 每顶点 x,y,z
        std::vector<float> colors;   // 每顶点 r,g,b,a
    };
    std::vector<BatchedLineGroup> lineBatchScratch_;

    // 棋盘格地面顶点/颜色复用缓冲：批量成一次 glDrawArrays(GL_QUADS)，免逐帧堆分配。
    std::vector<float> groundVertexScratch_;
    std::vector<float> groundColorScratch_;
};
