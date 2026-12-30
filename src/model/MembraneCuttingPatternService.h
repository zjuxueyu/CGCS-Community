#pragma once

#include <QString>
#include <QStringList>
#include <array>
#include <cstdint>
#include <functional>
#include <vector>

#include "math/LinearAlgebra.h"

namespace gt::model {

class GuiModel;

enum class MembraneCuttingLineMode {
    Geodesic = 0,
    Planar = 1,
    Custom = 2
};

struct MembraneCuttingPatternOptions {
    MembraneCuttingLineMode lineMode = MembraneCuttingLineMode::Geodesic;
    double stripWidth = 2.0;
    double directionAngle = 0.0;
    double seamAllowance = 0.02;
    int relaxationIterations = 1200;
    double meshTargetSpacing = 0.0;
    bool enableSeamCouplingRefinement = true;
    // 跨片缝长耦合 LM 中缝长相等残差的权重。
    double seamCouplingWeight = 10.0;
    // 从索、启用梁与膜的共边生成初始裁剪线。交互划分只使用编辑后的列表（允许空列表）。
    bool partitionByStructure = false;
};

struct MembraneCuttingManualLineSeed {
    int startPointId = 0;
    int endPointId = 0;
    MembraneCuttingLineMode lineMode = MembraneCuttingLineMode::Geodesic;
    // 显式 uv 端点（拟合面参数域坐标）。hasUv 为 true 时不再按点 id 解析，
    // 自动线物化与平移/旋转/复制后的线都用这种形式。uv 与拟合方向角绑定，
    // 方向角变化后必须重新生成。
    bool hasUv = false;
    double startU = 0.0;
    double startV = 0.0;
    double endU = 0.0;
    double endV = 0.0;
    // 端点意图：true=膜边界端点；false=终止在另一条已有裁剪线上（T 形分支）。默认两端
    // 在边界。取点时若某端点落在已有裁剪线上则置 false，引擎据此判 T，不靠几何猜。
    bool startOnBoundary = true;
    bool endOnBoundary = true;
    // 索梁线按原网格共边的有序子节点链精确切分。首尾 UV 仅供平移、旋转等操作使用。
    std::vector<int> structuralSubnodes;
};

struct MembraneCuttingInteractiveOptions {
    MembraneCuttingLineMode lineMode = MembraneCuttingLineMode::Geodesic;
    double directionAngle = 0.0;
    int boundaryPointCount = 48;
    int linePointCount = 24;
    std::vector<MembraneCuttingManualLineSeed> manualLines;
};

struct MembraneCuttingPatternEstimate {
    MembraneCuttingPatternOptions options;
    QString note;
    double averageMembraneForce = 0.0;
    double maxMembraneForce = 0.0;
    // 源膜网格平均边长（m）。条宽需为其数倍，否则裁剪线沿网格边会把膜面切碎。
    double meanEdgeLength = 0.0;
};

struct MembraneCuttingPreviewPlane {
    double offset = 0.0;
    bool showPlane = true;
    std::array<gt::math::Vector3, 4> corners = {
        gt::math::Vector3::Zero(),
        gt::math::Vector3::Zero(),
        gt::math::Vector3::Zero(),
        gt::math::Vector3::Zero()
    };
    std::vector<std::array<gt::math::Vector3, 2>> intersectionSegments;
};

struct MembraneCuttingPatternPreview {
    std::vector<int> sourceMembraneElementIds;
    gt::math::Vector3 origin = gt::math::Vector3::Zero();
    gt::math::Vector3 axisU = gt::math::Vector3::UnitX();
    gt::math::Vector3 axisV = gt::math::Vector3::UnitY();
    gt::math::Vector3 axisN = gt::math::Vector3::UnitZ();
    std::vector<double> cutOffsets;
    std::vector<MembraneCuttingPreviewPlane> planes;
    QString note;
};

struct MembraneCuttingControlPoint {
    int id = 0;
    QString label;
    bool onBoundary = true;
    int ownerLineId = 0;
    gt::math::Vector3 xyz = gt::math::Vector3::Zero();
    double u = 0.0;
    double v = 0.0;
};

struct MembraneCuttingInteractiveLine {
    int id = 0;
    int startPointId = 0;
    int endPointId = 0;
    // 对应 MembraneCuttingInteractiveOptions::manualLines 的下标；无效种子被
    // 跳过时预览线与种子列表顺序不一致，靠它对齐。
    int seedIndex = -1;
    double length3d = 0.0;
    std::vector<MembraneCuttingControlPoint> controlPoints;
    std::vector<gt::math::Vector3> polyline;
    bool structural = false;
};

struct MembraneCuttingInteractivePreview {
    std::vector<int> sourceMembraneElementIds;
    gt::math::Vector3 origin = gt::math::Vector3::Zero();
    gt::math::Vector3 axisU = gt::math::Vector3::UnitX();
    gt::math::Vector3 axisV = gt::math::Vector3::UnitY();
    gt::math::Vector3 axisN = gt::math::Vector3::UnitZ();
    std::vector<MembraneCuttingControlPoint> boundaryPoints;
    std::vector<MembraneCuttingInteractiveLine> manualLines;
    QString note;
};

struct MembraneCuttingInteractiveLineCacheEntry {
    bool valid = false;
    MembraneCuttingManualLineSeed seed;
    int linePointCount = 0;
    MembraneCuttingInteractiveLine line;
};

struct MembraneCuttingInteractivePreviewCache {
    std::vector<int> sourceMembraneElementIds;
    double directionAngle = 0.0;
    int boundaryPointCount = 0;
    int linePointCount = 0;
    std::vector<MembraneCuttingInteractiveLineCacheEntry> lines;
};

struct MembranePatternVertex {
    gt::math::Vector3 xyz = gt::math::Vector3::Zero();
    double u = 0.0;
    double v = 0.0;
    double x = 0.0;
    double y = 0.0;
    std::uint64_t anchorKey = 0;
};

struct MembranePatternTriangle {
    std::array<int, 3> vertexIndices = {0, 0, 0};
    int sourceElementId = 0;
    double actualN1 = 0.0;
    double actualN2 = 0.0;
    double actualN12 = 0.0;
    double targetN1 = 0.0;
    double targetN2 = 0.0;
    double targetN12 = 0.0;
    double stressMagnitude = 0.0;
    double stressCloudValue = 0.0;
    double stressError = 0.0;
};

struct MembranePatternPanel {
    int index = 0;
    QString name;
    double bandMin = 0.0;
    double bandMax = 0.0;
    std::vector<MembranePatternVertex> vertices;
    std::vector<MembranePatternTriangle> triangles;
    // 外轮廓（净尺寸线）。由网格边界重建时按"材料在左侧"走向：外环逆时针，孔顺时针。
    std::vector<MembranePatternVertex> outline;
    // outline 各点对应的 vertices 下标；由网格边界重建时填写，旧数据可能为空。
    std::vector<int> outlineIndices;
    // 膜面开孔的内轮廓及其 vertices 下标。
    std::vector<std::vector<MembranePatternVertex>> holes;
    std::vector<std::vector<int>> holeIndices;
    // 织物经向在展平坐标 (x, y) 中的方向角（弧度，轴向，无正负）。材料无显式
    // 主方向时取裁剪方向（u 轴，对齐后即 +x），warpFromMaterial 为 false。
    double warpAngle = 0.0;
    bool warpFromMaterial = false;
    std::vector<int> sourceElementIds;
    double area3d = 0.0;
    double area2d = 0.0;
    double targetArea2d = 0.0;
    double areaRatio = 1.0;
    double areaError = 0.0;
    double edgeErrorRms = 0.0;
    double edgeErrorMax = 0.0;
    double stressErrorRms = 0.0;
    double stressErrorMax = 0.0;
    double stressMin = 0.0;
    double stressMax = 0.0;
    double stressCloudMin = 0.0;
    double stressCloudMax = 0.0;
    double qualityScore = 0.0;
    QString qualityStatus;
    QString qualityNote;
    int flippedTriangleCount = 0;
    int boundarySelfIntersectionCount = 0;
    // 片内有无预张力目标；全为 0（如充气膜未做充气分析）时按无应力几何展平，
    // 应力误差不可评，质量状态为 NO_STRESS_TARGET。
    bool hasStressTarget = true;
    // 主膜力受压或无法由材料与参考度量恢复的目标。仅供诊断，不能判为合格。
    int invalidStressTargetCount = 0;
    // Mesh generator status, including Gmsh failure details when meshing fails.
    QString mesherNote;
    int partitionIndex = 1; // 1 起始，按各区最小源单元 ID 排序。
};

struct MembraneCuttingPatternResult {
    struct PanelSeam {
        QString firstPanel, secondPanel;
        int edges = 0;
        double firstLength = 0., secondLength = 0., maxRelative = 0.;
    };
    std::vector<int> sourceMembraneElementIds;
    gt::math::Vector3 origin = gt::math::Vector3::Zero();
    gt::math::Vector3 axisU = gt::math::Vector3::UnitX();
    gt::math::Vector3 axisV = gt::math::Vector3::UnitY();
    gt::math::Vector3 axisN = gt::math::Vector3::UnitZ();
    double stripWidth = 0.0;
    double seamAllowance = 0.0;
    std::vector<double> cutOffsets;
    std::vector<MembranePatternPanel> panels;
    double totalArea3d = 0.0;
    double totalArea2d = 0.0;
    int sharedBoundaryTotalEdges = 0;
    int sharedBoundaryDirectedEdges = 0;
    int sharedBoundaryUndirectedEdges = 0;
    int seamMatchedEdges = 0;
    int partitionCount = 1;
    int partitionBoundaryEdges = 0; // 两个分区共用的原网格边数，按子节点对统计。
    int cutLineCount = 0; // 实际送入网格切分的线数，不含原边界。
    double seamLengthMismatchRms = 0.0;
    double seamLengthMismatchMax = 0.0;
    QString seamCouplingNote;
    std::vector<PanelSeam> panelSeams; // 按相邻片对汇总，长度单位 m。
    QString surfaceDescription;
    QString parameterNote;
    QString stressEvaluationMode;
    // 需要用户注意的情况（裁剪线被替换/丢弃、网格过粗、碎片、投影折叠、无预张力等）。
    QStringList warnings;
    // 调试可视化（仅 PanelMeshing 调试步填充）：缝节点「原网格点→吸附目标」线段、交叉点。
    std::vector<std::array<gt::math::Vector3, 2>> debugSnapMoves;
    std::vector<gt::math::Vector3> debugSnapCrossings;
};

struct MembraneCuttingProgress {
    QString stage;
    QString panelName;
    int currentPanel = 0;
    int totalPanels = 0;
    int phase = 0;
    int totalPhases = 0;
    int iteration = 0;
    int totalIterations = 0;
    double supportWeight = 0.0;
    double energy = 0.0;
    double stepNorm = 0.0;
    double damping = 0.0;
};

using MembraneCuttingProgressCallback = std::function<void(const MembraneCuttingProgress&)>;

struct MembraneCuttingCutBackModelSummary {
    int nodes = 0;
    int membraneElements = 0;
    int lineElements = 0;
    int beamElements = 0;
    int supportConstraints = 0;
    int removedOrphanNodes = 0;
    // 缝合/组装环节被丢弃的三角形数（材料缺失/焊接塌角/展平度量退化/建元失败）。
    int droppedTriangles = 0;
    // 集成模式下参考度量没被更新的待替换原膜单元数——节点已移到 as-cut 位置而
    // 度量还是旧的，装配应变错误。非零必须提示用户。
    int staleSourceMembranes = 0;
};

enum class MembraneCuttingDebugStep {
    PanelMeshing = 0
};

struct MembraneCuttingDebugStepResult {
    MembraneCuttingDebugStep step = MembraneCuttingDebugStep::PanelMeshing;
    QString title;
    QString summary;
    MembraneCuttingPatternResult previewResult;
};

class MembraneCuttingPatternService {
public:
    static MembraneCuttingPatternEstimate estimateDefaultOptions(
        const GuiModel& guiModel,
        const std::vector<int>& membraneElementIds,
        double fallbackStripWidth = 2.0);

    static bool buildPreview(const GuiModel& guiModel,
                             const std::vector<int>& membraneElementIds,
                             const MembraneCuttingPatternOptions& options,
                             MembraneCuttingPatternPreview* previewOut,
                             QString* errorMessage = nullptr);

    static bool buildInteractivePreview(const GuiModel& guiModel,
                                        const std::vector<int>& membraneElementIds,
                                        const MembraneCuttingInteractiveOptions& options,
                                        MembraneCuttingInteractivePreview* previewOut,
                                        QString* errorMessage = nullptr,
                                        bool lightweightLines = false,
                                        int lightweightLineStartIndex = 0,
                                        MembraneCuttingInteractivePreviewCache* previewCache = nullptr);

    // 将索梁共边、测地线或等距平面生成的线放入同一可编辑列表。
    static bool materializeAutoCutLineSeeds(const GuiModel& guiModel,
                                            const std::vector<int>& membraneElementIds,
                                            const MembraneCuttingPatternOptions& options,
                                            std::vector<MembraneCuttingManualLineSeed>* seedsOut,
                                            QString* errorMessage = nullptr);

    // 对种子列表中第 seedIndex 条裁剪线做平移（沿线的 uv 法向，单位与模型长度
    // 一致）和/或绕 uv 中点旋转（度），端点重新延伸裁剪到膜边界后以 uv 种子
    // 形式写入 seedOut（不修改输入列表，复制操作直接把结果追加即可）。
    static bool transformCutLineSeed(const GuiModel& guiModel,
                                     const std::vector<int>& membraneElementIds,
                                     const MembraneCuttingInteractiveOptions& interactiveOptions,
                                     int seedIndex,
                                     double offsetDistance,
                                     double rotateDegrees,
                                     MembraneCuttingManualLineSeed* seedOut,
                                     QString* errorMessage = nullptr);

    static bool build(const GuiModel& guiModel,
                      const std::vector<int>& membraneElementIds,
                      const MembraneCuttingPatternOptions& options,
                      MembraneCuttingPatternResult* resultOut,
                      QString* errorMessage = nullptr,
                      MembraneCuttingProgressCallback progressCallback = {});

    static bool buildInteractive(const GuiModel& guiModel,
                                 const std::vector<int>& membraneElementIds,
                                 const MembraneCuttingPatternOptions& patternOptions,
                                 const MembraneCuttingInteractiveOptions& interactiveOptions,
                                 MembraneCuttingPatternResult* resultOut,
                                 QString* errorMessage = nullptr,
                                 MembraneCuttingProgressCallback progressCallback = {});

    static bool buildCutBackDraftModel(const GuiModel& guiModel,
                                       const std::vector<int>& membraneElementIds,
                                       const MembraneCuttingPatternResult& cuttingResult,
                                       GuiModel* draftModelOut,
                                       MembraneCuttingCutBackModelSummary* summaryOut = nullptr,
                                       QString* errorMessage = nullptr,
                                       MembraneCuttingProgressCallback progressCallback = {});

    static bool buildDebugStep(const GuiModel& guiModel,
                               const std::vector<int>& membraneElementIds,
                               const MembraneCuttingPatternOptions& patternOptions,
                               const MembraneCuttingInteractiveOptions* interactiveOptions,
                               MembraneCuttingDebugStep step,
                               MembraneCuttingDebugStepResult* resultOut,
                               QString* errorMessage = nullptr);

    static bool exportCsv(const MembraneCuttingPatternResult& result,
                          const QString& filePath,
                          QString* errorMessage = nullptr);
};

} // namespace gt::model
