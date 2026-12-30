#pragma once

#include <QColor>
#include <QObject>
#include <QPointF>
#include <QRectF>
#include <QSet>
#include <QSize>
#include <QStringList>
#include <QVector3D>
#include <array>
#include <memory>
#include <vector>

#include "rendering/MeshShading.h"
#include "rendering/AssetAppearance.h"

class QPainter;

namespace gt::geometry {

// 几何模块在主绘图区里的显示层：几何对象（实体/轮廓/路径）的网格与棱线、选择高亮、子节点候选点、
// 交互命令的叠加层（橡皮筋、轴向指示、捕捉标记、光标旁输入框）与工作平面网格。
// 相机、导航与绘制管线属于宿主（主绘图区）；本层按宿主的投影在 CPU 上做拾取，与绘制无关。
class GeometryViewLayer : public QObject {
    Q_OBJECT

public:
    enum class ItemKind {
        Solid = 0,
        Profile,
        Path,
        RetainedMesh  // 结构层负责绘制，几何层按双面三角形拾取。
    };

    struct Item {
        int id = 0;
        ItemKind kind = ItemKind::Solid;
        std::vector<QVector3D> vertices;
        std::vector<std::array<int, 3>> faces;
        // 可选：与 faces 等长的逐角法向（平滑着色）；为空时按三角形平面着色。
        std::vector<std::array<QVector3D, 3>> normals;
        std::vector<std::vector<QVector3D>> edges;
        // 可选：网格的平滑结构，选中时据此按视线补画外轮廓（球面这类没有棱的实体）。
        std::shared_ptr<const gt::rendering::MeshSmoothing> smoothing;
        QColor color = QColor(120, 170, 210);
        // 虚影：半透明面、淡色棱线（剖切时将被去掉的部分）。
        bool ghost = false;
        int bodyNodeId = 0;
        gt::rendering::AssetAppearance appearance;
    };

    enum class ViewPreset {
        Isometric = 0,
        Top,
        Front,
        Right
    };

    // 带颜色与标签的轴线（轴向指示、旋转轴）。
    struct AxisLine {
        QVector3D from;
        QVector3D to;
        QColor color;
        bool highlighted = false;
        bool dashed = false;
        QString label;  // 画在 to 端
    };

    // 交互命令的叠加层（世界坐标）。
    struct Overlay {
        std::vector<std::vector<QVector3D>> previewLines;   // 橡皮筋虚影
        std::vector<std::array<QVector3D, 2>> guideLines;   // 参考点到光标的虚线
        std::vector<AxisLine> axisLines;
        std::vector<QVector3D> markers;                     // 已拾取的点
        std::vector<std::vector<QVector3D>> fills;          // 半透明面（剖切平面/曲面），画在最底层
        std::vector<std::vector<QVector3D>> outlines;       // 虚线轮廓（剖切面边界）
        std::vector<std::vector<QVector3D>> removedLines;   // 将被修剪掉的线段（红色虚线）
        // 动态工作平面所在的实体面：半透明填充（三角形）与边界线。
        std::vector<std::array<QVector3D, 3>> faceTriangles;
        std::vector<std::array<QVector3D, 2>> faceBoundary;
        bool hasCursorPoint = false;
        QVector3D cursorPoint = QVector3D(0.0f, 0.0f, 0.0f);
        bool snapped = false;
        QString snapLabel;
        QStringList cursorText;                             // 光标旁的动态输入框
    };

    struct GridLine {
        QVector3D from;
        QVector3D to;
        QColor color;
        float width = 1.0f;
    };

    // 宿主：主绘图区的投影与视图操作。
    class Host {
    public:
        virtual ~Host() = default;
        // 世界点 → 屏幕像素；depth 为视图深度（世界长度，越大越远）。
        virtual QPointF layerProjectToScreen(const QVector3D& world, double* depth = nullptr) const = 0;
        // 屏幕像素 + 视图深度 → 世界点。
        virtual QVector3D layerUnproject(const QPointF& screen, double depth) const = 0;
        virtual double layerPixelsPerUnit() const = 0;
        // 相机或视图尺寸每变化一次加一：拾取用的投影缓存据此失效。
        virtual quint64 layerViewRevision() const = 0;
        virtual QSize layerViewSize() const = 0;
        // 宿主场景（结构模型）的包围盒：栅格范围与间距随之自适应。没有内容时返回 false。
        virtual bool layerSceneBounds(QVector3D* minPoint, QVector3D* maxPoint) const = 0;
        // 全部显示（结构模型与本层对象）。
        virtual void layerFitAll() = 0;
        virtual void layerSetViewAngles(double yawDeg, double pitchDeg) = 0;
        virtual void layerRepaint() = 0;
    };

    explicit GeometryViewLayer(QObject* parent = nullptr);

    void setHost(Host* host);
    Host* host() const noexcept { return host_; }
    // 几何模块当前是否显示（只在几何工作区显示本层并接管左键/右键单击）。
    void setActive(bool active);
    bool isActive() const noexcept { return active_; }

    // CAD 对象为正，0 表示背景或虚影，原网格用结构节点 ID 的相反数。
    static int retainedMeshId(int bodyNodeId) noexcept { return -bodyNodeId; }
    void setItems(std::vector<Item> items);
    void setRetainedMeshes(std::vector<Item> meshes);
    const std::vector<Item>& items() const noexcept { return items_; }
    quint64 itemsRevision() const noexcept { return itemsRevision_; }
    // 图元或选中状态（颜色）每变化一次加一，宿主据此重建显示缓冲。
    quint64 displayRevision() const noexcept { return displayRevision_; }
    void setSelectedIds(const QSet<int>& ids);
    const QSet<int>& selectedIds() const noexcept { return selectedIds_; }
    void setOverlay(const Overlay& overlay);
    void clearOverlay();
    const Overlay& overlay() const noexcept { return overlay_; }
    // 工作平面网格：origin 为平面原点，u/v 为平面内两轴。
    void setWorkPlane(const QVector3D& origin, const QVector3D& u, const QVector3D& v);
    // 对象包围盒（无对象时 valid 为 false）。
    void bounds(QVector3D* minPoint, QVector3D* maxPoint, bool* valid) const;

    // —— 视图（委托宿主）——
    void fitAll();
    // 包围盒有角点落在视图外时全部显示。
    void ensureVisible(const QVector3D& minPoint, const QVector3D& maxPoint);
    void setViewPreset(ViewPreset preset);
    bool viewRay(const QPointF& position, QVector3D* origin, QVector3D* direction) const;
    QVector3D viewDirection() const;
    QPointF worldToScreen(const QVector3D& point) const;
    double pixelsPerUnit() const;
    // 当前网格间距（随场景尺寸自适应），交互取值按其 1/10 取整。
    double gridStep() const;

    // —— 拾取 ——
    // 光标下最前面的面片上的点（只认面片，不认棱线）。
    bool surfacePointAt(const QPointF& position, QVector3D* point) const;
    // 光标下最前面的面片（不含虚影）：对象 id、三角形序号（Item::faces 中）与面片上的点。
    bool faceAt(const QPointF& position, int* itemId, int* triangle, QVector3D* point) const;
    // 右键旋转的锚点：光标下最前面的面片/棱线上的点。
    bool orbitAnchorAt(const QPointF& position, QVector3D* point) const;
    int pickAt(const QPointF& position) const;
    // 屏幕矩形内的对象：crossing = false 时对象须完全在框内，true 时与框相交即可。
    QList<int> itemsInRect(const QRectF& rect, bool crossing) const;

    // —— 宿主绘制 ——
    // 工作平面网格（世界坐标线段，画在场景最底层）。
    std::vector<GridLine> workPlaneGrid() const;
    QColor itemFaceColor(const Item& item) const;
    QColor itemEdgeColor(const Item& item) const;
    float itemEdgeWidth(const Item& item) const;
    // 选中实体沿当前视线的外轮廓线段（世界坐标，不含已画的棱线）；未选中或没有平滑结构时为空。
    std::vector<std::array<QVector3D, 2>> selectionOutline(const Item& item) const;
    // 子节点候选点、叠加层、光标旁输入框（宿主场景画完之后调用）。
    void paintOverlay(QPainter& painter, const QRectF& viewRect) const;
    // 着色器不可用时的软件绘制（按深度由远到近）。
    void paintItemsSoftware(QPainter& painter) const;
    // 光标处的拾取标记（捕捉到点时画方框，否则画十字）、参考点到光标的虚线与光标旁的提示框
    // （首行白色，其余黄色）。结构模块的节点拾取也用它们，两边外观一致。
    static void paintCursorMarker(QPainter& painter, const QPointF& point, bool snapped);
    static void paintGuideLine(QPainter& painter, const QPointF& from, const QPointF& to);
    static void paintCursorBox(QPainter& painter, const QPointF& cursor, const QStringList& lines, const QRectF& viewRect);

    // —— 宿主转发的鼠标事件（几何工作区、没有其他拾取模式时）——
    void handleClick(const QPointF& position, Qt::KeyboardModifiers modifiers);
    void handleBoxSelection(const QRectF& rect, bool crossing, Qt::KeyboardModifiers modifiers);
    void handleRightClick();
    void handleCursorMoved(const QPointF& position);
    void handleCursorLeft();

signals:
    // 左键单击（未拖动）；itemId 为拾取到的对象，0 表示空白处。
    void clicked(const QPointF& position, int itemId, Qt::KeyboardModifiers modifiers);
    void boxSelected(const QList<int>& itemIds, Qt::KeyboardModifiers modifiers);
    // 同一次拖框的屏幕矩形（修剪时按框去掉线段用）；crossing 为交叉框。
    void boxDragged(const QRectF& rect, bool crossing, Qt::KeyboardModifiers modifiers);
    void rightClicked();
    void cursorMoved(const QPointF& position);
    void cursorLeft();
    void activeChanged(bool active);

private:
    void itemsChanged();
    struct ProjectedItem {
        std::vector<QPointF> points;
        std::vector<float> depths;
        std::vector<char> pickableFaces;  // 闭合实体的背面与退化三角形不参与拾取
        std::vector<std::vector<QPointF>> edgePoints;
        std::vector<std::vector<float>> edgeDepths;
        QRectF bounds;
    };

    const std::vector<ProjectedItem>& projection() const;
    // triangle：命中面片时为其序号，命中棱线时为 -1。
    bool hitAt(const QPointF& position, bool trianglesOnly, double* depth, int* itemIndex, int* triangle = nullptr) const;
    void updateBounds();
    void repaint();

    Host* host_ = nullptr;
    bool active_ = false;
    std::vector<Item> items_;
    quint64 itemsRevision_ = 1;
    quint64 displayRevision_ = 1;
    QVector3D boundsMin_ = QVector3D(0.0f, 0.0f, 0.0f);
    QVector3D boundsMax_ = QVector3D(0.0f, 0.0f, 0.0f);
    bool boundsValid_ = false;
    QSet<int> selectedIds_;
    Overlay overlay_;
    QVector3D planeOrigin_ = QVector3D(0.0f, 0.0f, 0.0f);
    QVector3D planeU_ = QVector3D(1.0f, 0.0f, 0.0f);
    QVector3D planeV_ = QVector3D(0.0f, 1.0f, 0.0f);
    QPointF cursorPosition_;
    bool cursorInside_ = false;
    mutable std::vector<ProjectedItem> projected_;
    mutable quint64 projectedViewRevision_ = 0;
    mutable quint64 projectedItemsRevision_ = 0;
    mutable bool projectedValid_ = false;
};

} // namespace gt::geometry
