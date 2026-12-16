#pragma once

#include <QByteArray>
#include <QString>
#include <QVector3D>
#include <array>
#include <memory>
#include <vector>

// 三维实体建模内核：对 OpenCASCADE 的薄封装，供“三维实体建模”对话框使用。
// 头文件不暴露 OCC 类型；未启用 OpenCASCADE 的构建中所有操作返回错误信息。
namespace gt::modelling::solid {

bool kernelAvailable();

enum class ShapeKind {
    Empty = 0,
    Solid,    // 三维实体（可为多个不相连实体的组合）
    Profile,  // 闭合平面区域（可带孔），用于拉伸/旋转/扫掠/放样
    Path      // 曲线路径（开或闭），用于扫掠
};

// 不可变几何句柄，复制只增加引用计数。
class Shape {
public:
    struct Data;

    Shape() = default;
    explicit Shape(std::shared_ptr<const Data> data);

    ShapeKind kind() const noexcept;
    bool isNull() const noexcept { return data_ == nullptr; }
    const std::shared_ptr<const Data>& data() const noexcept { return data_; }

private:
    std::shared_ptr<const Data> data_;
};

struct Result {
    Shape shape;
    QString error;

    bool ok() const noexcept { return !shape.isNull(); }
};

// 定位：origin 为基点，axis 为形体轴（拉伸、柱体高度方向）/ 平面图形所在平面的法向。
// 形体先在 Z 轴向上的标准位置生成，再整体转到该定位。
// xDir 为零时局部 X/Y 取 Z 轴最短弧转到 axis 后的方向；否则局部 X 取 xDir 在垂直于 axis 的平面内的投影
// （在实体斜面上画图时与面的边对齐）。
struct Placement {
    QVector3D origin = QVector3D(0.0f, 0.0f, 0.0f);
    QVector3D axis = QVector3D(0.0f, 0.0f, 1.0f);
    QVector3D xDir = QVector3D(0.0f, 0.0f, 0.0f);
};

// —— 基本实体（基点：长方体/圆柱/圆锥/棱锥/楔体/圆管为底面中心，球/椭球/圆环为中心）——
Result makeBox(const Placement& placement, double lengthX, double widthY, double height);
Result makeCylinder(const Placement& placement, double radius, double height);
Result makeCone(const Placement& placement, double bottomRadius, double topRadius, double height);
Result makeSphere(const Placement& placement, double radius);
Result makeEllipsoid(const Placement& placement, double semiAxisX, double semiAxisY, double semiAxisZ);
Result makeTorus(const Placement& placement, double majorRadius, double minorRadius);
Result makeWedge(const Placement& placement, double lengthX, double widthY, double height);
Result makePyramid(const Placement& placement, int sides, double bottomRadius, double topRadius, double height);
Result makeTube(const Placement& placement, double outerRadius, double innerRadius, double height);

// —— 二维轮廓（平面区域；基点为图形中心）——
Result makeRectangleProfile(const Placement& placement, double width, double height);
Result makeCircleProfile(const Placement& placement, double radius);
Result makeEllipseProfile(const Placement& placement, double semiAxisX, double semiAxisY);
Result makePolygonProfile(const Placement& placement, int sides, double circumradius);
Result makeAnnulusProfile(const Placement& placement, double outerRadius, double innerRadius);
Result makeHollowRectangleProfile(const Placement& placement, double width, double height, double thickness);
Result makeISectionProfile(const Placement& placement, double depth, double flangeWidth, double webThickness, double flangeThickness);
// 按顺序连接的闭合多边形，点须共面。
Result makePolylineProfile(const std::vector<QVector3D>& points);

// —— 路径 ——
Result makeLinePath(const QVector3D& start, const QVector3D& end);
Result makePolylinePath(const std::vector<QVector3D>& points, bool closed);
// 三点圆弧：起点、弧上一点、终点。
Result makeArcPath(const QVector3D& start, const QVector3D& middle, const QVector3D& end);
Result makeCirclePath(const Placement& placement, double radius);
// 螺旋线：绕 placement.axis，起点位于基点沿 +X 偏移 radius 处。
Result makeHelixPath(const Placement& placement, double radius, double pitch, double turns);
// 过给定点的样条曲线。
Result makeSplinePath(const std::vector<QVector3D>& points);

// —— 由轮廓生成实体 ——
// 沿轮廓法向（direction 非空时沿该方向）拉伸 distance；taperDeg>0 时向内收缩（AutoCAD 拉伸倾斜角）。
Result extrude(const Shape& profile, double distance, double taperDeg = 0.0, const QVector3D* direction = nullptr);
Result revolve(const Shape& profile, const QVector3D& axisOrigin, const QVector3D& axisDirection, double angleDeg);
// alignProfile：先把轮廓移到路径起点并垂直于路径（AutoCAD 扫掠的默认对齐）。
Result sweep(const Shape& profile, const Shape& path, bool alignProfile = true, bool frenet = false);
Result loft(const std::vector<Shape>& profiles, bool ruled = false);

// —— 面域（AutoCAD REGION）——
// 由路径围成的闭合环生成平面轮廓，每个环一个面域：闭合路径（圆、闭合多段线等）自成一环；开口路径首尾相连
// （端点重合）围成环，三条以上交于一点时取被这些路径分隔出的最小区域；环中嵌套的环另成面域，不自动挖孔。
// 不在任何闭合环上的路径不用。面域法向取与 preferredNormal 同侧的一面（与之垂直时取最大分量为正的一面）。
struct RegionResult {
    std::vector<Shape> regions;
    std::vector<std::vector<int>> sources;  // 各面域用到的路径（paths 中的序号）
    int rejected = 0;                       // 找到了闭合环，但不共面、自交或面积为零，未生成面域
    QString error;

    bool ok() const noexcept { return error.isEmpty(); }
};
RegionResult makeRegions(const std::vector<Shape>& paths, const QVector3D& preferredNormal = QVector3D(0.0f, 0.0f, 1.0f));
// 轮廓的各个独立部分（面域布尔后可能分成几块），每块一个轮廓。
std::vector<Shape> profileParts(const Shape& profile);

// —— 布尔与修改 ——
// 参与运算的须同为实体，或同为共面的面域（轮廓）；面域的结果可能有几块，用 profileParts 拆开。
Result booleanUnion(const std::vector<Shape>& solids);
Result booleanSubtract(const Shape& base, const std::vector<Shape>& tools);
Result booleanIntersect(const std::vector<Shape>& solids);
// 对所有尖锐棱边倒圆角/倒角。
Result fillet(const Shape& solid, double radius);
Result chamfer(const Shape& solid, double distance);
// 抽壳：openFace 0=封闭空腔 1=去掉顶面（沿 +Z 最高的平面）2=去掉底面。
Result shell(const Shape& solid, double thickness, int openFace);
// 剖切：保留平面法向一侧（keepPositive）或另一侧。
Result slice(const Shape& solid, const QVector3D& planePoint, const QVector3D& planeNormal, bool keepPositive);

// 剖切工具（AutoCAD SLICE）：平面（point + normal），或曲面 = 路径沿 direction 扫成的柱面；
// 开口路径两端沿切线延长，保证曲面穿过整个实体。
struct SliceTool {
    bool surface = false;
    QVector3D point = QVector3D(0.0f, 0.0f, 0.0f);
    QVector3D normal = QVector3D(0.0f, 0.0f, 1.0f);
    Shape path;
    QVector3D direction = QVector3D(0.0f, 0.0f, 1.0f);
};

// 剖切后的两侧：positive 在平面法向一侧（曲面：以 direction 为上、沿路径前进方向的左侧）。
// 剖切面没有穿过实体时，没有实体的那一侧为空。
struct SliceParts {
    Shape positive;
    Shape negative;
    QString error;

    bool ok() const noexcept { return error.isEmpty(); }
};
SliceParts slice(const Shape& solid, const SliceTool& tool);
// 点相对剖切面的一侧：1 正侧、-1 负侧、0 在剖切面上（距离不超过 tolerance）。
int sliceSide(const SliceTool& tool, const QVector3D& point, double tolerance);
// 曲面剖切面的准线：路径沿 direction 投影到过 tool.point、垂直于 direction 的平面上的折线，
// 开口路径两端沿切线各延长 extension（与剖切时用的曲面一致）；平面工具返回空。
std::vector<QVector3D> sliceGuide(const SliceTool& tool, double extension);
// 平面对象（轮廓，或圆、圆弧、平面多段线等平面曲线）所在的平面。
bool objectPlane(const Shape& shape, QVector3D* point, QVector3D* normal, QString* error = nullptr);

// —— 修剪（AutoCAD TRIM）——
// projection 非零时沿该方向投影后求交（AutoCAD 投影=UCS/视图），为零向量时只认三维中真正相交的点（投影=无）。
// extendEdges：剪切边是直线时按无限长、是圆弧/椭圆弧时按整圆求交（AutoCAD 边=延伸）。
struct TrimOptions {
    QVector3D projection = QVector3D(0.0f, 0.0f, 1.0f);
    bool extendEdges = false;
};
// 路径在与剪切边（路径、轮廓边界）的交点处断开后的各段，按路径前进次序排列；闭合路径的段首尾相接。
// ranges 为各段沿路径的位置（第 k 条边上为 k~k+1，闭合路径跨过起点的段终点大于边数）。
struct PathPieces {
    Shape path;
    std::vector<Shape> pieces;
    std::vector<std::array<double, 2>> ranges;
    bool closed = false;
    int cutCount = 0;
    QString error;

    bool ok() const noexcept { return error.isEmpty(); }
};
PathPieces splitPath(const Shape& path, const std::vector<Shape>& cutters, const TrimOptions& options);
// 去掉 keep[i] 为 false 的段，其余相邻的段连成新路径（全部去掉时返回空）。
std::vector<Shape> joinPieces(const PathPieces& pieces, const std::vector<bool>& keep);

Result translated(const Shape& shape, const QVector3D& delta);
Result rotated(const Shape& shape, const QVector3D& origin, const QVector3D& axis, double angleDeg);
Result mirrored(const Shape& shape, const QVector3D& planePoint, const QVector3D& planeNormal);
Result scaled(const Shape& shape, const QVector3D& center, double factor);
// 正交变换 p' = R·p + t（R 行优先，可含镜像，不含缩放）。
Result transformedRigid(const Shape& shape, const std::array<double, 9>& rotation, const std::array<double, 3>& translation);

struct Properties {
    double volume = 0.0;
    double area = 0.0;
    QVector3D centroid = QVector3D(0.0f, 0.0f, 0.0f);
    QVector3D boundsMin = QVector3D(0.0f, 0.0f, 0.0f);
    QVector3D boundsMax = QVector3D(0.0f, 0.0f, 0.0f);
    int solidCount = 0;
    int faceCount = 0;
    int edgeCount = 0;
    int vertexCount = 0;
};
Properties properties(const Shape& shape);

// 显示/建模用三角化。实体：闭合网格、外法向；轮廓：平面三角形；路径：无面。
// faceGroups 与 faces 等长，为三角形所属 B-rep 面的序号（显示时同一面内平滑着色、面与面交界画棱线）。
// edgePolylines 为 B-rep 棱边（不含曲面缝合边与退化边）的折线。
struct Tessellation {
    std::vector<QVector3D> vertices;
    std::vector<std::array<int, 3>> faces;
    std::vector<int> faceGroups;
    std::vector<std::vector<QVector3D>> edgePolylines;
};
// relativeDeflection：弦高误差占包围盒对角线的比例；maxTriangles>0 时三角形超出该数量就逐级放粗重划。
Tessellation tessellate(const Shape& shape,
                        double relativeDeflection = 0.002,
                        double angularDeflectionDeg = 12.0,
                        std::size_t maxTriangles = 0);
// 只离散棱边（不划三角网格），交互拖动时的橡皮筋预览用。
std::vector<std::vector<QVector3D>> wireframe(const Shape& shape, double relativeDeflection = 0.004);
// 平面轮廓的形心与（按面朝向的）法向。
bool profilePlane(const Shape& profile, QVector3D* centroid, QVector3D* normal);
// 形体的第 faceIndex 个面（与 Tessellation::faceGroups 同序）若为平面：面的形心、按面朝向的法向
// （实体为外法向）与直线边的单位方向。曲面或序号越界返回 false。
struct PlanarFace {
    QVector3D centroid;
    QVector3D normal;
    std::vector<QVector3D> lineDirections;
};
bool planarFace(const Shape& shape, int faceIndex, PlanarFace* face);

// 刚体子节点候选点。
struct AnchorOptions {
    bool vertices = true;
    bool edgePoints = true;
    int straightEdgeDivisions = 1;  // 直线边等分数，1 表示只取端点
    int curvedEdgeDivisions = 12;   // 圆、样条等曲线边等分数
    bool circleCenters = true;
    bool planarFaceCenters = false;
    bool centroid = false;
    // 曲面网格点：0=关闭 1=自动（只给没有真实棱边的曲面，如球、圆环、椭球）2=全部曲面
    int surfaceGridMode = 1;
    int surfaceGridU = 12;
    int surfaceGridV = 6;
};

struct Anchor {
    QString name;
    QVector3D point = QVector3D(0.0f, 0.0f, 0.0f);
};
std::vector<Anchor> extractAnchors(const Shape& shape, const AnchorOptions& options);

// —— 保存与关联（几何模块）——
// OCC BRep 文本格式（不含三角网格），几何对象随工程文件保存。
QByteArray serializeShape(const Shape& shape);
Result deserializeShape(const QByteArray& data, ShapeKind kind);
// 拓扑签名：顶点/棱边/面的数量与各面的曲面类型。签名相同的两个形体（如只改了尺寸）
// 可以按子形体序号一一对应。
QString topologySignature(const Shape& shape);
// 点在形体上的附着位置：所在顶点、棱边（归一化参数 u）或面（按面参数范围归一化的 u、v），
// 序号与 TopExp::MapShapes 的次序一致。
struct PointAttachment {
    enum class Type {
        None = 0,
        Vertex,
        Edge,
        Face
    };
    Type type = Type::None;
    int index = 0;
    double u = 0.0;
    double v = 0.0;
};
// 离 point 最近的附着位置；distance 为点到形体的距离。
PointAttachment attachPoint(const Shape& shape, const QVector3D& point, double* distance = nullptr);
// 在拓扑相同的形体上按附着位置求点；序号越界或附着无效时返回 false。
bool evaluateAttachment(const Shape& shape, const PointAttachment& attachment, QVector3D* point);
// 形体上离 point 最近的点。
bool closestPoint(const Shape& shape, const QVector3D& point, QVector3D* result, double* distance = nullptr);
// 点在实体内或表面上（容差 tolerance）。
bool containsPoint(const Shape& solid, const QVector3D& point, double tolerance);
// 开口路径的两个端点（只连一条棱边的顶点）；闭合或分叉的路径返回 false。
bool pathEnds(const Shape& path, QVector3D* start, QVector3D* end);

QString kindLabel(ShapeKind kind);

} // namespace gt::modelling::solid
