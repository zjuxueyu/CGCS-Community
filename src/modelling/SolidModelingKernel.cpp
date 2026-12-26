#include <QCoreApplication>
#include "modelling/SolidModelingKernel.h"
#include "modelling/SolidFromMesh.h"
#include "modelling/TurnedSection.h"

#include <QHash>
#include <QStringList>
#include <algorithm>
#include <cmath>
#include <exception>
#include <functional>
#include <limits>
#include <map>
#include <numbers>
#include <sstream>
#include <unordered_map>

#ifdef GT_HAS_OPENCASCADE
#include <BRepAdaptor_CompCurve.hxx>
#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepAlgoAPI_Check.hxx>
#include <BRepAlgoAPI_Common.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepAlgoAPI_Splitter.hxx>
#include <BRepBndLib.hxx>
#include <BRepBuilderAPI_GTransform.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepClass3d_SolidClassifier.hxx>
#include <BRepExtrema_DistShapeShape.hxx>
#include <BRepFilletAPI_MakeChamfer.hxx>
#include <BRepFilletAPI_MakeFillet.hxx>
#include <BRepGProp.hxx>
#include <BRepLib.hxx>
#include <BRepLib_FindSurface.hxx>
#include <BRepMesh_IncrementalMesh.hxx>
#include <BRepOffsetAPI_DraftAngle.hxx>
#include <BRepOffsetAPI_MakeOffset.hxx>
#include <BRepOffsetAPI_MakeOffsetShape.hxx>
#include <BRepOffsetAPI_MakePipeShell.hxx>
#include <BRepOffsetAPI_MakeThickSolid.hxx>
#include <BRepOffsetAPI_ThruSections.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCone.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakeHalfSpace.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <BRepPrimAPI_MakeRevol.hxx>
#include <BRepPrimAPI_MakeSphere.hxx>
#include <BRepPrimAPI_MakeTorus.hxx>
#include <BRepPrimAPI_MakeWedge.hxx>
#include <BRepTools.hxx>
#include <BRepTools_WireExplorer.hxx>
#include <BRepTopAdaptor_FClass2d.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <Bnd_Box.hxx>
#include <GCPnts_TangentialDeflection.hxx>
#include <GCPnts_UniformAbscissa.hxx>
#include <GC_MakeArcOfCircle.hxx>
#include <GProp_GProps.hxx>
#include <IntRes2d_IntersectionPoint.hxx>
#include <IntRes2d_IntersectionSegment.hxx>
#include <Geom2d_Line.hxx>
#include <Geom2dAPI_InterCurveCurve.hxx>
#include <Geom2d_Curve.hxx>
#include <GeomAPI.hxx>
#include <GeomAPI_Interpolate.hxx>
#include <GeomAdaptor_Curve.hxx>
#include <GeomProjLib.hxx>
#include <Geom_Conic.hxx>
#include <Geom_CylindricalSurface.hxx>
#include <Geom_Line.hxx>
#include <Geom_Plane.hxx>
#include <Geom_TrimmedCurve.hxx>
#include <Poly_Triangulation.hxx>
#include <Precision.hxx>
#include <ShapeFix_Face.hxx>
#include <ShapeFix_Shell.hxx>
#include <ShapeUpgrade_UnifySameDomain.hxx>
#include <Standard_Failure.hxx>
#include <TColgp_HArray1OfPnt.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopLoc_Location.hxx>
#include <TopTools_IndexedDataMapOfShapeListOfShape.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopTools_ListOfShape.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Shape.hxx>
#include <TopoDS_Shell.hxx>
#include <TopoDS_Solid.hxx>
#include <TopoDS_Vertex.hxx>
#include <TopoDS_Wire.hxx>
#include <gp.hxx>
#include <gp_Ax1.hxx>
#include <gp_Ax2.hxx>
#include <gp_Ax3.hxx>
#include <gp_Circ.hxx>
#include <gp_Dir.hxx>
#include <gp_Dir2d.hxx>
#include <gp_Elips.hxx>
#include <gp_GTrsf.hxx>
#include <gp_Pln.hxx>
#include <gp_Pnt.hxx>
#include <gp_Pnt2d.hxx>
#include <gp_Quaternion.hxx>
#include <gp_Trsf.hxx>
#include <gp_Vec.hxx>
#include <gp_XY.hxx>
#endif

namespace gt::modelling::solid {

struct Shape::Data {
    TurnedSection section;
    ShapeKind kind = ShapeKind::Empty;
#ifdef GT_HAS_OPENCASCADE
    TopoDS_Shape shape;
    // 变换副本共享一个标识，不保留源实体和中间副本。
    struct Reference {};
    std::shared_ptr<const Reference> reference;
    gp_Trsf placement;
#endif
};

Shape::Shape(std::shared_ptr<const Data> data)
    : data_(std::move(data)) {
}

TurnedSection turnedSection(const Shape& shape) {
    return shape.isNull() ? TurnedSection{} : shape.data()->section;
}

Shape withTurnedSection(const Shape& shape, const TurnedSection& section) {
    if (shape.isNull() || section.points.empty()) return shape;
    auto data = std::make_shared<Shape::Data>(*shape.data());
    data->section = section;
    return Shape(std::move(data));
}

ShapeKind Shape::kind() const noexcept {
    return data_ != nullptr ? data_->kind : ShapeKind::Empty;
}

QString kindLabel(ShapeKind kind) {
    switch (kind) {
    case ShapeKind::Solid:
        return QStringLiteral("实体");
    case ShapeKind::Profile:
        return QStringLiteral("轮廓");
    case ShapeKind::Path:
        return QStringLiteral("路径");
    case ShapeKind::Empty:
        break;
    }
    return QStringLiteral("空");
}

namespace {

constexpr double kPi = std::numbers::pi;

Result failure(const QString& message) {
    Result result;
    result.error = message;
    return result;
}

} // namespace

#ifndef GT_HAS_OPENCASCADE

namespace {
Result unavailable() {
    return failure(QStringLiteral("当前构建未启用 OpenCASCADE，三维实体建模不可用。"));
}
} // namespace

bool kernelAvailable() { return false; }
Result solidFromMesh(const std::vector<QVector3D>&, const std::vector<std::array<int, 3>>&) { return unavailable(); }
bool placementChange(const Shape&, const Shape&, std::array<double, 12>*) { return false; }
Result makeBox(const Placement&, double, double, double) { return unavailable(); }
Result makeCylinder(const Placement&, double, double) { return unavailable(); }
Result makeCone(const Placement&, double, double, double) { return unavailable(); }
Result makeSphere(const Placement&, double) { return unavailable(); }
Result makeEllipsoid(const Placement&, double, double, double) { return unavailable(); }
Result makeTorus(const Placement&, double, double) { return unavailable(); }
Result makeWedge(const Placement&, double, double, double) { return unavailable(); }
Result makePyramid(const Placement&, int, double, double, double) { return unavailable(); }
Result makeTube(const Placement&, double, double, double) { return unavailable(); }
Result makeRectangleProfile(const Placement&, double, double) { return unavailable(); }
Result makeCircleProfile(const Placement&, double) { return unavailable(); }
Result makeEllipseProfile(const Placement&, double, double) { return unavailable(); }
Result makePolygonProfile(const Placement&, int, double) { return unavailable(); }
Result makeAnnulusProfile(const Placement&, double, double) { return unavailable(); }
Result makeHollowRectangleProfile(const Placement&, double, double, double) { return unavailable(); }
Result makeISectionProfile(const Placement&, double, double, double, double) { return unavailable(); }
Result makePolylineProfile(const std::vector<QVector3D>&) { return unavailable(); }
Result makeLinePath(const QVector3D&, const QVector3D&) { return unavailable(); }
Result makePolylinePath(const std::vector<QVector3D>&, bool) { return unavailable(); }
Result makeArcPath(const QVector3D&, const QVector3D&, const QVector3D&) { return unavailable(); }
Result makeCirclePath(const Placement&, double) { return unavailable(); }
Result makeHelixPath(const Placement&, double, double, double) { return unavailable(); }
Result makeSplinePath(const std::vector<QVector3D>&) { return unavailable(); }
Result extrude(const Shape&, double, double, const QVector3D*) { return unavailable(); }
Result revolve(const Shape&, const QVector3D&, const QVector3D&, double) { return unavailable(); }
Result sweep(const Shape&, const Shape&, bool, bool) { return unavailable(); }
Result loft(const std::vector<Shape>&, bool) { return unavailable(); }
RegionResult makeRegions(const std::vector<Shape>&, const QVector3D&) { return RegionResult{{}, {}, 0, unavailable().error}; }
std::vector<Shape> profileParts(const Shape&) { return {}; }
Result booleanUnion(const std::vector<Shape>&) { return unavailable(); }
Result booleanSubtract(const Shape&, const std::vector<Shape>&) { return unavailable(); }
Result booleanIntersect(const std::vector<Shape>&) { return unavailable(); }
Result fillet(const Shape&, double) { return unavailable(); }
Result chamfer(const Shape&, double) { return unavailable(); }
Result shell(const Shape&, double, int) { return unavailable(); }
Result slice(const Shape&, const QVector3D&, const QVector3D&, bool) { return unavailable(); }
SliceParts slice(const Shape&, const SliceTool&) { return SliceParts{Shape(), Shape(), unavailable().error}; }
int sliceSide(const SliceTool&, const QVector3D&, double) { return 0; }
std::vector<QVector3D> sliceGuide(const SliceTool&, double) { return {}; }
bool objectPlane(const Shape&, QVector3D*, QVector3D*, QString* error) {
    if (error != nullptr) {
        *error = unavailable().error;
    }
    return false;
}
PathPieces splitPath(const Shape& path, const std::vector<Shape>&, const TrimOptions&) {
    PathPieces result;
    result.path = path;
    result.error = unavailable().error;
    return result;
}
std::vector<Shape> joinPieces(const PathPieces&, const std::vector<bool>&) { return {}; }
Result translated(const Shape&, const QVector3D&) { return unavailable(); }
Result rotated(const Shape&, const QVector3D&, const QVector3D&, double) { return unavailable(); }
Result mirrored(const Shape&, const QVector3D&, const QVector3D&) { return unavailable(); }
Result scaled(const Shape&, const QVector3D&, double) { return unavailable(); }
Properties properties(const Shape&) { return {}; }
Tessellation tessellate(const Shape&, double, double, std::size_t) { return {}; }
std::vector<std::vector<QVector3D>> wireframe(const Shape&, double) { return {}; }
bool profilePlane(const Shape&, QVector3D*, QVector3D*) { return false; }
std::vector<Anchor> extractAnchors(const Shape&, const AnchorOptions&) { return {}; }
QByteArray serializeShape(const Shape&) { return {}; }
Result deserializeShape(const QByteArray&, ShapeKind) { return unavailable(); }
QString topologySignature(const Shape&) { return {}; }
PointAttachment attachPoint(const Shape&, const QVector3D&, double* distance) {
    if (distance != nullptr) {
        *distance = 0.0;
    }
    return {};
}
bool evaluateAttachment(const Shape&, const PointAttachment&, QVector3D*) { return false; }
bool closestPoint(const Shape&, const QVector3D&, QVector3D*, double*) { return false; }
Result transformedRigid(const Shape&, const std::array<double, 9>&, const std::array<double, 3>&) { return unavailable(); }
bool pathEnds(const Shape&, QVector3D*, QVector3D*) { return false; }
bool containsPoint(const Shape&, const QVector3D&, double) { return false; }

#else

namespace {

gp_Pnt toPnt(const QVector3D& point) {
    return gp_Pnt(static_cast<double>(point.x()), static_cast<double>(point.y()), static_cast<double>(point.z()));
}

gp_Vec toVec(const QVector3D& vector) {
    return gp_Vec(static_cast<double>(vector.x()), static_cast<double>(vector.y()), static_cast<double>(vector.z()));
}

bool toDir(const QVector3D& vector, gp_Dir* out) {
    const gp_Vec v = toVec(vector);
    if (v.Magnitude() <= 1.0e-12) {
        return false;
    }
    *out = gp_Dir(v);
    return true;
}

QVector3D toQ(const gp_Pnt& point) {
    return QVector3D(static_cast<float>(point.X()), static_cast<float>(point.Y()), static_cast<float>(point.Z()));
}

Result makeResult(const TopoDS_Shape& shape, ShapeKind kind,
                  const Shape::Data* source = nullptr, const gp_Trsf& transform = gp_Trsf()) {
    if (shape.IsNull()) {
        return failure(QStringLiteral("几何运算没有生成结果。"));
    }
    auto data = std::make_shared<Shape::Data>();
    data->kind = kind;
    data->shape = shape;
    data->reference = source ? source->reference : std::make_shared<Shape::Data::Reference>();
    if (source) {
        data->placement = transform * source->placement;
        // 纯变换带走截面；布尔、倒角等改变拓扑的操作不沿用旧母线。
        if (!source->section.points.empty()) {
            auto& section = data->section;
            section = source->section;
            const auto& o = source->section.origin;
            const auto& a = source->section.axis;
            const auto point = gp_Pnt(o.x(),o.y(),o.z()).Transformed(transform);
            const auto axis = gp_Vec(a.x(),a.y(),a.z()).Transformed(transform);
            section.origin = QVector3D(float(point.X()), float(point.Y()), float(point.Z()));
            section.axis = QVector3D(float(axis.X()), float(axis.Y()), float(axis.Z())).normalized();
            for (auto& p : section.points) p *= std::abs(transform.ScaleFactor());
        }
    }
    Result result;
    result.shape = Shape(std::move(data));
    return result;
}

const TopoDS_Shape& occShape(const Shape& shape) {
    static const TopoDS_Shape empty;
    return shape.data() != nullptr ? shape.data()->shape : empty;
}

QString failureText(const Standard_Failure& failure) {
    const char* message = failure.GetMessageString();
    return message != nullptr && *message != '\0' ? QString::fromLocal8Bit(message)
                                                   : QString::fromLatin1(failure.DynamicType()->Name());
}

// OCC 运算全部包在这里：异常转成可读的错误信息，不让建模对话框崩溃。
template <typename Function>
Result guarded(const QString& operation, Function&& function) {
    try {
        return function();
    } catch (const Standard_Failure& error) {
        return failure(QCoreApplication::translate("CGCS", "%1失败：%2").arg(operation, failureText(error)));
    } catch (const std::exception& error) {
        return failure(QCoreApplication::translate("CGCS", "%1失败：%2").arg(operation, QString::fromLocal8Bit(error.what())));
    } catch (...) {
        return failure(QCoreApplication::translate("CGCS", "%1失败：几何内核异常。").arg(operation));
    }
}

double boundingDiagonal(const TopoDS_Shape& shape) {
    Bnd_Box box;
    BRepBndLib::Add(shape, box);
    if (box.IsVoid()) {
        return 1.0;
    }
    double x0 = 0.0;
    double y0 = 0.0;
    double z0 = 0.0;
    double x1 = 0.0;
    double y1 = 0.0;
    double z1 = 0.0;
    box.Get(x0, y0, z0, x1, y1, z1);
    const double diagonal = std::sqrt((x1 - x0) * (x1 - x0) + (y1 - y0) * (y1 - y0) + (z1 - z0) * (z1 - z0));
    return diagonal > 1.0e-12 ? diagonal : 1.0;
}

int countSubShapes(const TopoDS_Shape& shape, TopAbs_ShapeEnum type) {
    TopTools_IndexedMapOfShape map;
    TopExp::MapShapes(shape, type, map);
    return map.Extent();
}

// Z 轴向上的标准位置 → placement（先转轴，再平移到基点）。
gp_Trsf placementTransform(const Placement& placement) {
    gp_Dir axis(0.0, 0.0, 1.0);
    toDir(placement.axis, &axis);
    // 指定了局部 X：标准坐标系直接对到 (基点, axis, xDir 在垂直面内的投影)。
    const gp_Vec xVector = toVec(placement.xDir);
    const gp_Vec inPlane = xVector - gp_Vec(axis) * xVector.Dot(gp_Vec(axis));
    if (xVector.Magnitude() > 1.0e-12 && inPlane.Magnitude() > 1.0e-6 * xVector.Magnitude()) {
        gp_Trsf displacement;
        displacement.SetDisplacement(gp_Ax3(), gp_Ax3(toPnt(placement.origin), axis, gp_Dir(inPlane)));
        return displacement;
    }
    gp_Trsf rotation;
    const gp_Vec from(0.0, 0.0, 1.0);
    const gp_Vec to(axis);
    if (from.Dot(to) < -0.999999) {
        rotation.SetRotation(gp_Ax1(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(1.0, 0.0, 0.0)), kPi);
    } else {
        rotation.SetRotation(gp_Quaternion(from, to));
    }
    gp_Trsf translation;
    translation.SetTranslation(gp_Vec(toPnt(placement.origin).XYZ()));
    return translation * rotation;
}

TopoDS_Shape transformed(const TopoDS_Shape& shape, const gp_Trsf& transform) {
    BRepBuilderAPI_Transform builder(shape, transform, Standard_True);
    return builder.Shape();
}

TopoDS_Shape placed(const TopoDS_Shape& shape, const Placement& placement) {
    return transformed(shape, placementTransform(placement));
}

// 各实体外法向朝外（镜像、布尔后偶有反向）。
TopoDS_Shape orientSolids(const TopoDS_Shape& shape) {
    if (shape.ShapeType() == TopAbs_SOLID) {
        TopoDS_Solid solid = TopoDS::Solid(shape);
        BRepLib::OrientClosedSolid(solid);
        return solid;
    }
    BRep_Builder builder;
    TopoDS_Compound compound;
    builder.MakeCompound(compound);
    int solids = 0;
    for (TopExp_Explorer explorer(shape, TopAbs_SOLID); explorer.More(); explorer.Next()) {
        TopoDS_Solid solid = TopoDS::Solid(explorer.Current());
        BRepLib::OrientClosedSolid(solid);
        builder.Add(compound, solid);
        ++solids;
    }
    return solids > 0 ? TopoDS_Shape(compound) : shape;
}

// 布尔结果合并共面/同曲面的碎面与碎边，让棱线干净。
TopoDS_Shape unified(const TopoDS_Shape& shape) {
    try {
        ShapeUpgrade_UnifySameDomain unify(shape, Standard_True, Standard_True, Standard_False);
        unify.Build();
        const TopoDS_Shape result = unify.Shape();
        return result.IsNull() ? shape : result;
    } catch (const Standard_Failure&) {
        return shape;
    }
}

Result solidResult(const TopoDS_Shape& shape, const QString& emptyMessage) {
    if (shape.IsNull() || countSubShapes(shape, TopAbs_SOLID) == 0) {
        return failure(emptyMessage);
    }
    TopoDS_Shape result = orientSolids(unified(shape));
    // 只有一个实体时去掉外层组合，便于后续运算。
    if (countSubShapes(result, TopAbs_SOLID) == 1 && result.ShapeType() != TopAbs_SOLID) {
        TopExp_Explorer explorer(result, TopAbs_SOLID);
        const TopoDS_Shape single = explorer.Current();
        result = single;
    }
    return makeResult(result, ShapeKind::Solid);
}

bool requireKind(const Shape& shape, ShapeKind kind) {
    return shape.data() != nullptr && shape.kind() == kind && !shape.data()->shape.IsNull();
}

TopoDS_Face profileFace(const Shape& profile) {
    const TopoDS_Shape& shape = occShape(profile);
    if (shape.ShapeType() == TopAbs_FACE) {
        return TopoDS::Face(shape);
    }
    TopExp_Explorer explorer(shape, TopAbs_FACE);
    return explorer.More() ? TopoDS::Face(explorer.Current()) : TopoDS_Face();
}

TopoDS_Wire pathWire(const Shape& path) {
    const TopoDS_Shape& shape = occShape(path);
    if (shape.ShapeType() == TopAbs_WIRE) {
        return TopoDS::Wire(shape);
    }
    TopExp_Explorer explorer(shape, TopAbs_WIRE);
    return explorer.More() ? TopoDS::Wire(explorer.Current()) : TopoDS_Wire();
}

bool faceNormal(const TopoDS_Face& face, gp_Dir* normal, gp_Pnt* centroid) {
    BRepAdaptor_Surface surface(face);
    if (surface.GetType() != GeomAbs_Plane) {
        return false;
    }
    gp_Dir n = surface.Plane().Axis().Direction();
    if (face.Orientation() == TopAbs_REVERSED) {
        n.Reverse();
    }
    *normal = n;
    if (centroid != nullptr) {
        GProp_GProps props;
        BRepGProp::SurfaceProperties(face, props);
        *centroid = props.CentreOfMass();
    }
    return true;
}

double faceArea(const TopoDS_Face& face) {
    GProp_GProps props;
    BRepGProp::SurfaceProperties(face, props);
    return std::abs(props.Mass());
}

TopoDS_Face faceFromWires(const TopoDS_Wire& outer, const std::vector<TopoDS_Wire>& holes) {
    BRepBuilderAPI_MakeFace maker(outer, Standard_True);
    if (!maker.IsDone()) {
        return TopoDS_Face();
    }
    for (const TopoDS_Wire& hole : holes) {
        maker.Add(TopoDS::Wire(hole.Reversed()));
    }
    ShapeFix_Face fix(maker.Face());
    fix.FixOrientation();
    fix.Perform();
    return fix.Face();
}

TopoDS_Wire polygonWire(const std::vector<gp_Pnt>& points, bool closed) {
    BRepBuilderAPI_MakePolygon polygon;
    for (const gp_Pnt& point : points) {
        polygon.Add(point);
    }
    if (closed) {
        polygon.Close();
    }
    return polygon.IsDone() ? polygon.Wire() : TopoDS_Wire();
}

TopoDS_Wire circleWire(const gp_Ax2& axes, double radius) {
    BRepBuilderAPI_MakeEdge edge(gp_Circ(axes, radius));
    return BRepBuilderAPI_MakeWire(edge.Edge()).Wire();
}

Result profileResult(const TopoDS_Face& face, const Placement& placement) {
    if (face.IsNull()) {
        return failure(QStringLiteral("无法生成平面轮廓。"));
    }
    return makeResult(placed(face, placement), ShapeKind::Profile);
}

std::vector<gp_Pnt> rectanglePoints(double width, double height) {
    const double hx = 0.5 * width;
    const double hy = 0.5 * height;
    return {gp_Pnt(-hx, -hy, 0.0), gp_Pnt(hx, -hy, 0.0), gp_Pnt(hx, hy, 0.0), gp_Pnt(-hx, hy, 0.0)};
}

std::vector<gp_Pnt> regularPolygonPoints(int sides, double circumradius, double z = 0.0) {
    std::vector<gp_Pnt> points;
    // 底边水平（正方形与坐标轴对齐）。
    const double offset = -0.5 * kPi + kPi / static_cast<double>(sides);
    for (int k = 0; k < sides; ++k) {
        const double angle = offset + 2.0 * kPi * static_cast<double>(k) / static_cast<double>(sides);
        points.emplace_back(circumradius * std::cos(angle), circumradius * std::sin(angle), z);
    }
    return points;
}

// 向区域外（delta>0）或区域内（delta<0）偏移闭合线框；以面积变化校正 OCC 的偏移方向约定。
bool offsetClosedWire(const TopoDS_Wire& wire, double delta, TopoDS_Wire* result) {
    BRepBuilderAPI_MakeFace faceMaker(wire, Standard_True);
    if (!faceMaker.IsDone()) {
        return false;
    }
    const TopoDS_Face face = faceMaker.Face();
    const double baseArea = faceArea(face);
    auto attempt = [&face](double value, TopoDS_Wire* out, double* area) {
        BRepOffsetAPI_MakeOffset offset(face, GeomAbs_Intersection);
        offset.Perform(value);
        if (!offset.IsDone()) {
            return false;
        }
        TopExp_Explorer explorer(offset.Shape(), TopAbs_WIRE);
        if (!explorer.More()) {
            return false;
        }
        *out = TopoDS::Wire(explorer.Current());
        BRepBuilderAPI_MakeFace check(*out, Standard_True);
        if (!check.IsDone()) {
            return false;
        }
        *area = faceArea(check.Face());
        return *area > 1.0e-14;
    };
    TopoDS_Wire candidate;
    double area = 0.0;
    if (attempt(delta, &candidate, &area) && ((delta > 0.0) == (area > baseArea))) {
        *result = candidate;
        return true;
    }
    if (attempt(-delta, &candidate, &area) && ((delta > 0.0) == (area > baseArea))) {
        *result = candidate;
        return true;
    }
    return false;
}

TopoDS_Shape taperedPrism(const TopoDS_Wire& wire, double regionDelta, const gp_Vec& translation) {
    TopoDS_Wire top;
    if (!offsetClosedWire(wire, regionDelta, &top)) {
        return TopoDS_Shape();
    }
    gp_Trsf move;
    move.SetTranslation(translation);
    const TopoDS_Wire movedTop = TopoDS::Wire(transformed(top, move));
    BRepOffsetAPI_ThruSections loft(Standard_True, Standard_True, 1.0e-6);
    loft.AddWire(wire);
    loft.AddWire(movedTop);
    loft.Build();
    return loft.IsDone() ? loft.Shape() : TopoDS_Shape();
}

TopoDS_Shape pipeAlong(const TopoDS_Wire& spine, const TopoDS_Wire& section, bool frenet) {
    BRepOffsetAPI_MakePipeShell pipe(spine);
    pipe.SetMode(frenet ? Standard_True : Standard_False);
    pipe.SetTransitionMode(BRepBuilderAPI_RightCorner);
    pipe.Add(section, Standard_False, Standard_False);
    pipe.Build();
    if (!pipe.IsDone()) {
        return TopoDS_Shape();
    }
    pipe.MakeSolid();
    return pipe.Shape();
}

std::vector<TopoDS_Wire> innerWires(const TopoDS_Face& face) {
    std::vector<TopoDS_Wire> wires;
    const TopoDS_Wire outer = BRepTools::OuterWire(face);
    for (TopExp_Explorer explorer(face, TopAbs_WIRE); explorer.More(); explorer.Next()) {
        const TopoDS_Wire wire = TopoDS::Wire(explorer.Current());
        if (!wire.IsSame(outer)) {
            wires.push_back(wire);
        }
    }
    return wires;
}

// 剖切/抽壳挑面：法向接近 direction、且沿 direction 最远的平面。
TopoDS_Face extremePlanarFace(const TopoDS_Shape& shape, const gp_Dir& direction) {
    TopoDS_Face best;
    double bestLevel = -1.0e300;
    for (TopExp_Explorer explorer(shape, TopAbs_FACE); explorer.More(); explorer.Next()) {
        const TopoDS_Face face = TopoDS::Face(explorer.Current());
        gp_Dir normal;
        gp_Pnt centroid;
        if (!faceNormal(face, &normal, &centroid) || normal.Dot(direction) < 0.999) {
            continue;
        }
        const double level = gp_Vec(centroid.XYZ()).Dot(gp_Vec(direction));
        if (level > bestLevel) {
            bestLevel = level;
            best = face;
        }
    }
    return best;
}

std::vector<TopoDS_Edge> sharpEdges(const TopoDS_Shape& shape) {
    BRepLib::EncodeRegularity(shape, 1.0e-3);
    TopTools_IndexedDataMapOfShapeListOfShape edgeFaces;
    TopExp::MapShapesAndAncestors(shape, TopAbs_EDGE, TopAbs_FACE, edgeFaces);
    std::vector<TopoDS_Edge> edges;
    for (int index = 1; index <= edgeFaces.Extent(); ++index) {
        const TopoDS_Edge edge = TopoDS::Edge(edgeFaces.FindKey(index));
        if (BRep_Tool::Degenerated(edge)) {
            continue;
        }
        const TopTools_ListOfShape& faces = edgeFaces.FindFromIndex(index);
        if (faces.Extent() < 2) {
            continue;
        }
        const TopoDS_Face first = TopoDS::Face(faces.First());
        const TopoDS_Face last = TopoDS::Face(faces.Last());
        if (first.IsSame(last)) {
            continue; // 缝合边
        }
        if (BRep_Tool::HasContinuity(edge, first, last) && BRep_Tool::Continuity(edge, first, last) >= GeomAbs_G1) {
            continue; // 光滑过渡
        }
        edges.push_back(edge);
    }
    return edges;
}

bool isSeamOrDegenerated(const TopoDS_Edge& edge, const TopTools_ListOfShape* faces) {
    if (BRep_Tool::Degenerated(edge)) {
        return true;
    }
    if (faces != nullptr) {
        for (TopTools_ListOfShape::Iterator it(*faces); it.More(); it.Next()) {
            if (BRep_Tool::IsClosed(edge, TopoDS::Face(it.Value()))) {
                return true;
            }
        }
    }
    return false;
}

struct PointKey {
    long long x = 0;
    long long y = 0;
    long long z = 0;
    bool operator==(const PointKey& other) const noexcept { return x == other.x && y == other.y && z == other.z; }
};

struct PointKeyHash {
    std::size_t operator()(const PointKey& key) const noexcept {
        std::size_t h = std::hash<long long>{}(key.x);
        h ^= std::hash<long long>{}(key.y) + 0x9e3779b97f4a7c15ULL + (h << 6) + (h >> 2);
        h ^= std::hash<long long>{}(key.z) + 0x9e3779b97f4a7c15ULL + (h << 6) + (h >> 2);
        return h;
    }
};

PointKey keyFor(const gp_Pnt& point, double tolerance) {
    return PointKey{std::llround(point.X() / tolerance), std::llround(point.Y() / tolerance),
                    std::llround(point.Z() / tolerance)};
}

bool validMeshSolid(const TopoDS_Shape& shape) {
    // 除拓扑外还要检查自交和微小边，否则显示正常的实体可能无法布尔运算。
    BRepAlgoAPI_Check check(shape);
    return !check.HasErrors() && check.IsValid();
}

TopoDS_Shape mergeMeshFaces(const TopoDS_Solid& solid, double volume) {
    try {
        // 仅合并内核默认公差内的共面碎面，不把网格拟合成近似的圆柱或其他基本体。
        const TopoDS_Shape result = unified(solid);
        if (result.IsSame(solid) || result.ShapeType() != TopAbs_SOLID) {
            return {};
        }
        GProp_GProps props;
        BRepGProp::VolumeProperties(result, props);
        if (std::abs(props.Mass() - volume) <= 1.0e-9 * volume && validMeshSolid(result)) {
            return result;
        }
    } catch (const Standard_Failure&) {
        // 合并只是简化编辑界面，失败时仍可使用原始的三角面实体。
    }
    return {};
}

} // namespace

bool kernelAvailable() {
    return true;
}

Result solidFromMesh(const std::vector<QVector3D>& vertices,
                     const std::vector<std::array<int, 3>>& faces) {
    if (vertices.size() < 4 || faces.size() < 4) {
        return failure(QStringLiteral("封闭实体至少需要 4 个顶点、4 个三角面。"));
    }
    return guarded(QStringLiteral("网格转实体"), [&]() {
        // STL 等网格按面重复顶点。仅去重坐标相同的点，不自动缝合孔洞或薄壁。
        std::map<std::array<float, 3>, int> index;
        std::vector<int> ids;
        std::vector<TopoDS_Vertex> points;
        ids.reserve(vertices.size());
        for (const auto& p : vertices) {
            if (!std::isfinite(p.x()) || !std::isfinite(p.y()) || !std::isfinite(p.z())) {
                return failure(QStringLiteral("网格顶点坐标无效。"));
            }
            const auto [it, added] = index.emplace(std::array{p.x(), p.y(), p.z()}, int(points.size()));
            if (added) {
                points.push_back(BRepBuilderAPI_MakeVertex(toPnt(p)).Vertex());
            }
            ids.push_back(it->second);
        }

        struct Edge {
            TopoDS_Edge shape;
            int uses = 0;
        };
        std::map<std::pair<int, int>, Edge> edges;
        BRep_Builder builder;
        TopoDS_Shell shell;
        builder.MakeShell(shell);
        for (const auto& f : faces) {
            for (int i : f) {
                if (i < 0 || std::size_t(i) >= vertices.size()) {
                    return failure(QStringLiteral("网格三角面的顶点索引越界。"));
                }
            }
            const gp_Pnt a = toPnt(vertices[f[0]]), b = toPnt(vertices[f[1]]), c = toPnt(vertices[f[2]]);
            const gp_Vec normal = gp_Vec(a, b).Crossed(gp_Vec(a, c));
            const auto lengths = {a.Distance(b), b.Distance(c), c.Distance(a)};
            if (normal.Magnitude() <= Precision::Confusion() * std::max(lengths)) {
                return failure(QStringLiteral("网格中存在退化或过小的三角面。"));
            }
            BRepBuilderAPI_MakeWire wire;
            for (int k = 0; k < 3; ++k) {
                const int u = ids[f[k]], v = ids[f[(k + 1) % 3]];
                auto& edge = edges[std::minmax(u, v)];
                if (++edge.uses > 2) {
                    return failure(QStringLiteral("网格中存在超过两个三角面共用的非流形边。"));
                }
                if (edge.shape.IsNull()) {
                    edge.shape = BRepBuilderAPI_MakeEdge(points[std::min(u, v)], points[std::max(u, v)]).Edge();
                }
                wire.Add(u < v ? edge.shape : TopoDS::Edge(edge.shape.Reversed()));
            }
            builder.Add(shell, BRepBuilderAPI_MakeFace(gp_Pln(a, gp_Dir(normal)), wire.Wire()).Face());
        }
        for (const auto& [key, edge] : edges) {
            if (edge.uses != 2) {
                return failure(QStringLiteral("网格有开放边，无法生成封闭实体。"));
            }
        }

        // 允许输入三角面绕序不一致，拒绝丢面或把多层壳体误作同一个实体。
        ShapeFix_Shell fix;
        fix.FixFaceOrientation(shell);
        if (fix.NbShells() != 1) {
            return failure(QStringLiteral("网格必须为单一连通的封闭外壳，请先拆分独立部件。"));
        }
        shell = fix.Shell();
        if (!BRep_Tool::IsClosed(shell) || countSubShapes(shell, TopAbs_FACE) != int(faces.size())) {
            return failure(QStringLiteral("网格面方向冲突或无法闭合。"));
        }
        shell.Closed(Standard_True);
        TopoDS_Solid solid;
        builder.MakeSolid(solid);
        builder.Add(solid, shell);
        if (!BRepLib::OrientClosedSolid(solid)) {
            return failure(QStringLiteral("无法确定网格实体的内外方向。"));
        }

        GProp_GProps props;
        BRepGProp::VolumeProperties(solid, props);
        if (!std::isfinite(props.Mass()) || props.Mass() <= 0.0) {
            return failure(QStringLiteral("网格未围成有效体积。"));
        }
        const TopoDS_Shape merged = mergeMeshFaces(solid, props.Mass());
        if (!merged.IsNull()) {
            return makeResult(merged, ShapeKind::Solid);
        }
        if (!validMeshSolid(solid)) {
            return failure(QStringLiteral("网格存在自交、过短边或无效拓扑，无法生成可编辑实体。"));
        }
        return makeResult(solid, ShapeKind::Solid);
    });
}

// —— 基本实体 ——

Result makeBox(const Placement& placement, double lengthX, double widthY, double height) {
    if (!(lengthX > 0.0) || !(widthY > 0.0) || !(height > 0.0)) {
        return failure(QStringLiteral("长方体的长、宽、高必须大于 0。"));
    }
    return guarded(QStringLiteral("长方体"), [&]() {
        BRepPrimAPI_MakeBox box(gp_Pnt(-0.5 * lengthX, -0.5 * widthY, 0.0), lengthX, widthY, height);
        return makeResult(placed(box.Shape(), placement), ShapeKind::Solid);
    });
}

Result makeCylinder(const Placement& placement, double radius, double height) {
    if (!(radius > 0.0) || !(height > 0.0)) {
        return failure(QStringLiteral("圆柱的半径和高度必须大于 0。"));
    }
    return guarded(QStringLiteral("圆柱"), [&]() {
        BRepPrimAPI_MakeCylinder cylinder(radius, height);
        return makeResult(placed(cylinder.Shape(), placement), ShapeKind::Solid);
    });
}

Result makeCone(const Placement& placement, double bottomRadius, double topRadius, double height) {
    if (bottomRadius < 0.0 || topRadius < 0.0 || !(bottomRadius + topRadius > 0.0) || !(height > 0.0)
        || std::abs(bottomRadius - topRadius) <= 1.0e-12) {
        return failure(QStringLiteral("圆锥/圆台要求半径不小于 0、上下半径不等且高度大于 0（上下半径相等请用圆柱）。"));
    }
    return guarded(QStringLiteral("圆锥"), [&]() {
        BRepPrimAPI_MakeCone cone(bottomRadius, topRadius, height);
        return makeResult(placed(cone.Shape(), placement), ShapeKind::Solid);
    });
}

Result makeSphere(const Placement& placement, double radius) {
    if (!(radius > 0.0)) {
        return failure(QStringLiteral("球的半径必须大于 0。"));
    }
    return guarded(QStringLiteral("球"), [&]() {
        BRepPrimAPI_MakeSphere sphere(radius);
        return makeResult(placed(sphere.Shape(), placement), ShapeKind::Solid);
    });
}

Result makeEllipsoid(const Placement& placement, double semiAxisX, double semiAxisY, double semiAxisZ) {
    if (!(semiAxisX > 0.0) || !(semiAxisY > 0.0) || !(semiAxisZ > 0.0)) {
        return failure(QStringLiteral("椭球的三个半轴必须大于 0。"));
    }
    return guarded(QStringLiteral("椭球"), [&]() {
        BRepPrimAPI_MakeSphere sphere(1.0);
        gp_GTrsf scale;
        scale.SetValue(1, 1, semiAxisX);
        scale.SetValue(2, 2, semiAxisY);
        scale.SetValue(3, 3, semiAxisZ);
        BRepBuilderAPI_GTransform builder(sphere.Shape(), scale, Standard_True);
        return makeResult(placed(builder.Shape(), placement), ShapeKind::Solid);
    });
}

Result makeTorus(const Placement& placement, double majorRadius, double minorRadius) {
    if (!(minorRadius > 0.0) || !(majorRadius > minorRadius)) {
        return failure(QStringLiteral("圆环体要求 0 < 管半径 < 主半径。"));
    }
    return guarded(QStringLiteral("圆环体"), [&]() {
        BRepPrimAPI_MakeTorus torus(majorRadius, minorRadius);
        return makeResult(placed(torus.Shape(), placement), ShapeKind::Solid);
    });
}

Result makeWedge(const Placement& placement, double lengthX, double widthY, double height) {
    if (!(lengthX > 0.0) || !(widthY > 0.0) || !(height > 0.0)) {
        return failure(QStringLiteral("楔体的长、宽、高必须大于 0。"));
    }
    return guarded(QStringLiteral("楔体"), [&]() {
        // OCC 楔体以局部 Y 为高度：底面 dx×dz、顶面收成 x=0 处的一条棱。局部 Z 取全局 -Y，
        // 使局部 Y 指向全局 +Z，得到 -X 端竖直、向 +X 端斜降的 AutoCAD 楔体。
        const gp_Ax2 axes(gp_Pnt(-0.5 * lengthX, 0.5 * widthY, 0.0), gp_Dir(0.0, -1.0, 0.0), gp_Dir(1.0, 0.0, 0.0));
        BRepPrimAPI_MakeWedge wedge(axes, lengthX, height, widthY, 0.0);
        return makeResult(placed(wedge.Shape(), placement), ShapeKind::Solid);
    });
}

Result makePyramid(const Placement& placement, int sides, double bottomRadius, double topRadius, double height) {
    if (sides < 3 || !(bottomRadius > 0.0) || topRadius < 0.0 || !(height > 0.0)) {
        return failure(QStringLiteral("棱锥/棱台要求边数 ≥ 3、底面半径与高度大于 0。"));
    }
    return guarded(QStringLiteral("棱锥"), [&]() {
        BRepOffsetAPI_ThruSections loft(Standard_True, Standard_True, 1.0e-6);
        loft.AddWire(polygonWire(regularPolygonPoints(sides, bottomRadius), true));
        if (topRadius > 1.0e-12) {
            loft.AddWire(polygonWire(regularPolygonPoints(sides, topRadius, height), true));
        } else {
            loft.AddVertex(BRepBuilderAPI_MakeVertex(gp_Pnt(0.0, 0.0, height)).Vertex());
        }
        loft.Build();
        if (!loft.IsDone()) {
            return failure(QStringLiteral("棱锥生成失败。"));
        }
        return solidResult(placed(loft.Shape(), placement), QStringLiteral("棱锥生成失败。"));
    });
}

Result makeTube(const Placement& placement, double outerRadius, double innerRadius, double height) {
    if (!(outerRadius > 0.0) || !(innerRadius > 0.0) || !(innerRadius < outerRadius) || !(height > 0.0)) {
        return failure(QStringLiteral("圆管要求 0 < 内半径 < 外半径，且高度大于 0。"));
    }
    return guarded(QStringLiteral("圆管"), [&]() {
        const gp_Ax2 axes(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(0.0, 0.0, 1.0));
        const TopoDS_Face face = faceFromWires(circleWire(axes, outerRadius), {circleWire(axes, innerRadius)});
        BRepPrimAPI_MakePrism prism(face, gp_Vec(0.0, 0.0, height));
        return makeResult(placed(prism.Shape(), placement), ShapeKind::Solid);
    });
}

// —— 二维轮廓 ——

Result makeRectangleProfile(const Placement& placement, double width, double height) {
    if (!(width > 0.0) || !(height > 0.0)) {
        return failure(QStringLiteral("矩形的宽、高必须大于 0。"));
    }
    return guarded(QStringLiteral("矩形"), [&]() {
        return profileResult(faceFromWires(polygonWire(rectanglePoints(width, height), true), {}), placement);
    });
}

Result makeCircleProfile(const Placement& placement, double radius) {
    if (!(radius > 0.0)) {
        return failure(QStringLiteral("圆的半径必须大于 0。"));
    }
    return guarded(QStringLiteral("圆"), [&]() {
        return profileResult(faceFromWires(circleWire(gp_Ax2(), radius), {}), placement);
    });
}

Result makeEllipseProfile(const Placement& placement, double semiAxisX, double semiAxisY) {
    if (!(semiAxisX > 0.0) || !(semiAxisY > 0.0)) {
        return failure(QStringLiteral("椭圆的两个半轴必须大于 0。"));
    }
    return guarded(QStringLiteral("椭圆"), [&]() {
        // gp_Elips 要求长半轴沿局部 X。
        const bool alongX = semiAxisX >= semiAxisY;
        const gp_Ax2 axes(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(0.0, 0.0, 1.0),
                          alongX ? gp_Dir(1.0, 0.0, 0.0) : gp_Dir(0.0, 1.0, 0.0));
        const gp_Elips ellipse(axes, std::max(semiAxisX, semiAxisY), std::min(semiAxisX, semiAxisY));
        const TopoDS_Wire wire = BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(ellipse).Edge()).Wire();
        return profileResult(faceFromWires(wire, {}), placement);
    });
}

Result makePolygonProfile(const Placement& placement, int sides, double circumradius) {
    if (sides < 3 || !(circumradius > 0.0)) {
        return failure(QStringLiteral("正多边形要求边数 ≥ 3、外接圆半径大于 0。"));
    }
    return guarded(QStringLiteral("正多边形"), [&]() {
        return profileResult(faceFromWires(polygonWire(regularPolygonPoints(sides, circumradius), true), {}), placement);
    });
}

Result makeAnnulusProfile(const Placement& placement, double outerRadius, double innerRadius) {
    if (!(innerRadius > 0.0) || !(outerRadius > innerRadius)) {
        return failure(QStringLiteral("圆环面要求 0 < 内半径 < 外半径。"));
    }
    return guarded(QStringLiteral("圆环面"), [&]() {
        const gp_Ax2 axes;
        return profileResult(faceFromWires(circleWire(axes, outerRadius), {circleWire(axes, innerRadius)}), placement);
    });
}

Result makeHollowRectangleProfile(const Placement& placement, double width, double height, double thickness) {
    if (!(width > 0.0) || !(height > 0.0) || !(thickness > 0.0) || !(2.0 * thickness < std::min(width, height))) {
        return failure(QStringLiteral("矩形管截面要求壁厚大于 0 且小于宽、高的一半。"));
    }
    return guarded(QStringLiteral("矩形管截面"), [&]() {
        return profileResult(faceFromWires(polygonWire(rectanglePoints(width, height), true),
                                           {polygonWire(rectanglePoints(width - 2.0 * thickness, height - 2.0 * thickness), true)}),
                             placement);
    });
}

Result makeISectionProfile(const Placement& placement,
                           double depth,
                           double flangeWidth,
                           double webThickness,
                           double flangeThickness) {
    if (!(depth > 0.0) || !(flangeWidth > 0.0) || !(webThickness > 0.0) || !(flangeThickness > 0.0)
        || !(webThickness < flangeWidth) || !(2.0 * flangeThickness < depth)) {
        return failure(QStringLiteral("工字形截面尺寸无效：须腹板厚 < 翼缘宽、2×翼缘厚 < 截面高。"));
    }
    return guarded(QStringLiteral("工字形截面"), [&]() {
        const double hb = 0.5 * flangeWidth;
        const double hd = 0.5 * depth;
        const double hw = 0.5 * webThickness;
        const double tf = flangeThickness;
        const std::vector<gp_Pnt> points = {
            gp_Pnt(-hb, -hd, 0.0),      gp_Pnt(hb, -hd, 0.0),      gp_Pnt(hb, -hd + tf, 0.0),
            gp_Pnt(hw, -hd + tf, 0.0),  gp_Pnt(hw, hd - tf, 0.0),  gp_Pnt(hb, hd - tf, 0.0),
            gp_Pnt(hb, hd, 0.0),        gp_Pnt(-hb, hd, 0.0),      gp_Pnt(-hb, hd - tf, 0.0),
            gp_Pnt(-hw, hd - tf, 0.0),  gp_Pnt(-hw, -hd + tf, 0.0), gp_Pnt(-hb, -hd + tf, 0.0)};
        return profileResult(faceFromWires(polygonWire(points, true), {}), placement);
    });
}

Result makePolylineProfile(const std::vector<QVector3D>& points) {
    if (points.size() < 3) {
        return failure(QStringLiteral("多段线轮廓至少需要 3 个点。"));
    }
    return guarded(QStringLiteral("多段线轮廓"), [&]() {
        std::vector<gp_Pnt> occPoints;
        for (const QVector3D& point : points) {
            occPoints.push_back(toPnt(point));
        }
        const TopoDS_Wire wire = polygonWire(occPoints, true);
        if (wire.IsNull()) {
            return failure(QStringLiteral("多段线点无效（存在重合点？）。"));
        }
        const TopoDS_Face face = faceFromWires(wire, {});
        if (face.IsNull()) {
            return failure(QStringLiteral("多段线轮廓的点不共面。"));
        }
        return makeResult(face, ShapeKind::Profile);
    });
}

// —— 路径 ——

Result makeLinePath(const QVector3D& start, const QVector3D& end) {
    if ((start - end).length() <= 1.0e-9f) {
        return failure(QStringLiteral("直线起点与终点重合。"));
    }
    return guarded(QStringLiteral("直线"), [&]() {
        const TopoDS_Edge edge = BRepBuilderAPI_MakeEdge(toPnt(start), toPnt(end)).Edge();
        return makeResult(BRepBuilderAPI_MakeWire(edge).Wire(), ShapeKind::Path);
    });
}

Result makePolylinePath(const std::vector<QVector3D>& points, bool closed) {
    if (points.size() < (closed ? 3u : 2u)) {
        return failure(QCoreApplication::translate("CGCS", "多段线路径至少需要 %1 个点。").arg(closed ? 3 : 2));
    }
    return guarded(QStringLiteral("多段线路径"), [&]() {
        std::vector<gp_Pnt> occPoints;
        for (const QVector3D& point : points) {
            occPoints.push_back(toPnt(point));
        }
        const TopoDS_Wire wire = polygonWire(occPoints, closed);
        if (wire.IsNull()) {
            return failure(QStringLiteral("多段线点无效（存在重合点？）。"));
        }
        return makeResult(wire, ShapeKind::Path);
    });
}

Result makeArcPath(const QVector3D& start, const QVector3D& middle, const QVector3D& end) {
    return guarded(QStringLiteral("圆弧"), [&]() {
        GC_MakeArcOfCircle arc(toPnt(start), toPnt(middle), toPnt(end));
        if (!arc.IsDone()) {
            return failure(QStringLiteral("三点共线或重合，无法生成圆弧。"));
        }
        const TopoDS_Edge edge = BRepBuilderAPI_MakeEdge(arc.Value()).Edge();
        return makeResult(BRepBuilderAPI_MakeWire(edge).Wire(), ShapeKind::Path);
    });
}

Result makeCirclePath(const Placement& placement, double radius) {
    if (!(radius > 0.0)) {
        return failure(QStringLiteral("圆路径半径必须大于 0。"));
    }
    return guarded(QStringLiteral("圆路径"), [&]() {
        return makeResult(placed(circleWire(gp_Ax2(), radius), placement), ShapeKind::Path);
    });
}

Result makeHelixPath(const Placement& placement, double radius, double pitch, double turns) {
    if (!(radius > 0.0) || !(std::abs(pitch) > 0.0) || !(turns > 0.0)) {
        return failure(QStringLiteral("螺旋线要求半径、螺距、圈数均大于 0。"));
    }
    return guarded(QStringLiteral("螺旋线"), [&]() {
        // 圆柱面参数域 (u=角度, v=高度) 上的斜直线即螺旋线。
        Handle(Geom_CylindricalSurface) cylinder = new Geom_CylindricalSurface(gp_Ax3(gp::XOY()), radius);
        const gp_Dir2d direction(2.0 * kPi, pitch);
        Handle(Geom2d_Line) line = new Geom2d_Line(gp_Pnt2d(0.0, 0.0), direction);
        const double length = turns * std::sqrt(4.0 * kPi * kPi + pitch * pitch);
        TopoDS_Edge edge = BRepBuilderAPI_MakeEdge(line, cylinder, 0.0, length).Edge();
        BRepLib::BuildCurves3d(edge);
        return makeResult(placed(BRepBuilderAPI_MakeWire(edge).Wire(), placement), ShapeKind::Path);
    });
}

Result makeSplinePath(const std::vector<QVector3D>& points) {
    if (points.size() < 2) {
        return failure(QStringLiteral("样条曲线至少需要 2 个点。"));
    }
    return guarded(QStringLiteral("样条曲线"), [&]() {
        Handle(TColgp_HArray1OfPnt) array = new TColgp_HArray1OfPnt(1, static_cast<int>(points.size()));
        for (std::size_t idx = 0; idx < points.size(); ++idx) {
            array->SetValue(static_cast<int>(idx) + 1, toPnt(points[idx]));
        }
        GeomAPI_Interpolate interpolate(array, Standard_False, 1.0e-7);
        interpolate.Perform();
        if (!interpolate.IsDone()) {
            return failure(QStringLiteral("样条插值失败（存在重合点？）。"));
        }
        const TopoDS_Edge edge = BRepBuilderAPI_MakeEdge(interpolate.Curve()).Edge();
        return makeResult(BRepBuilderAPI_MakeWire(edge).Wire(), ShapeKind::Path);
    });
}

// —— 由轮廓生成实体 ——

Result extrude(const Shape& profile, double distance, double taperDeg, const QVector3D* direction) {
    if (!requireKind(profile, ShapeKind::Profile)) {
        return failure(QStringLiteral("拉伸需要一个闭合平面轮廓。"));
    }
    if (std::abs(distance) <= 1.0e-12) {
        return failure(QStringLiteral("拉伸高度不能为 0。"));
    }
    if (!(std::abs(taperDeg) < 89.0)) {
        return failure(QStringLiteral("倾斜角必须在 -89°～89° 之间。"));
    }
    return guarded(QStringLiteral("拉伸"), [&]() {
        const TopoDS_Face face = profileFace(profile);
        gp_Dir normal;
        if (!faceNormal(face, &normal, nullptr)) {
            return failure(QStringLiteral("轮廓不是平面。"));
        }
        gp_Dir extrudeDirection = normal;
        if (direction != nullptr && !toDir(*direction, &extrudeDirection)) {
            return failure(QStringLiteral("拉伸方向无效。"));
        }
        const gp_Vec translation = gp_Vec(extrudeDirection) * distance;
        if (std::abs(taperDeg) <= 1.0e-9) {
            BRepPrimAPI_MakePrism prism(face, translation);
            return solidResult(prism.Shape(), QStringLiteral("拉伸没有生成实体。"));
        }
        if (std::abs(gp_Vec(extrudeDirection).Dot(gp_Vec(normal))) < 0.999) {
            return failure(QStringLiteral("带倾斜角的拉伸只支持沿轮廓法向。"));
        }
        // 首选拔模：直棱柱的侧面绕底面（中性面）倾斜，平面仍是平面、圆柱面变圆锥面，
        // 解析曲面便于后续圆角/布尔。正倾斜角向内收（体积变小），据此校正 OCC 的角度符号。
        {
            BRepPrimAPI_MakePrism prism(face, translation);
            const TopoDS_Shape straight = prism.Shape();
            const TopoDS_Shape bottom = prism.FirstShape();
            const TopoDS_Shape top = prism.LastShape();
            GProp_GProps straightProps;
            BRepGProp::VolumeProperties(straight, straightProps);
            const double straightVolume = std::abs(straightProps.Mass());
            gp_Pnt centroid;
            gp_Dir unused;
            faceNormal(face, &unused, &centroid);
            const gp_Dir pull(translation);
            const gp_Pln neutral(centroid, pull);
            const auto drafted = [&](double angleRad) -> TopoDS_Shape {
                try {
                    BRepOffsetAPI_DraftAngle draft(straight);
                    for (TopExp_Explorer explorer(straight, TopAbs_FACE); explorer.More(); explorer.Next()) {
                        const TopoDS_Face side = TopoDS::Face(explorer.Current());
                        if (side.IsSame(bottom) || side.IsSame(top)) {
                            continue;
                        }
                        draft.Add(side, pull, angleRad, neutral);
                        if (!draft.AddDone()) {
                            return TopoDS_Shape();
                        }
                    }
                    draft.Build();
                    return draft.IsDone() && BRepCheck_Analyzer(draft.Shape()).IsValid() ? draft.Shape() : TopoDS_Shape();
                } catch (const Standard_Failure&) {
                    return TopoDS_Shape();
                }
            };
            const double angle = std::abs(taperDeg) * kPi / 180.0;
            for (const double candidate : {angle, -angle}) {
                const TopoDS_Shape shape = drafted(candidate);
                if (shape.IsNull()) {
                    continue;
                }
                GProp_GProps props;
                BRepGProp::VolumeProperties(shape, props);
                const double volume = std::abs(props.Mass());
                if (volume > 1.0e-12 && ((taperDeg > 0.0) == (volume < straightVolume))) {
                    return solidResult(shape, QStringLiteral("拉伸没有生成实体。"));
                }
            }
        }
        // 退路：顶面轮廓偏移后与底面直纹放样。正倾斜角向内收：外轮廓缩小、孔放大。
        const double inset = std::abs(distance) * std::tan(taperDeg * kPi / 180.0);
        TopoDS_Shape result = taperedPrism(BRepTools::OuterWire(face), -inset, translation);
        if (result.IsNull()) {
            return failure(QStringLiteral("倾斜角过大，顶面轮廓收缩为零或自交。"));
        }
        for (const TopoDS_Wire& hole : innerWires(face)) {
            const TopoDS_Shape holeSolid = taperedPrism(hole, inset, translation);
            if (holeSolid.IsNull()) {
                return failure(QStringLiteral("倾斜角过大，孔的顶面轮廓无效。"));
            }
            BRepAlgoAPI_Cut cut(result, holeSolid);
            if (!cut.IsDone()) {
                return failure(QStringLiteral("带孔轮廓的倾斜拉伸失败。"));
            }
            result = cut.Shape();
        }
        return solidResult(result, QStringLiteral("拉伸没有生成实体。"));
    });
}

Result revolve(const Shape& profile, const QVector3D& axisOrigin, const QVector3D& axisDirection, double angleDeg) {
    if (!requireKind(profile, ShapeKind::Profile)) {
        return failure(QStringLiteral("旋转需要一个闭合平面轮廓。"));
    }
    gp_Dir axis;
    if (!toDir(axisDirection, &axis)) {
        return failure(QStringLiteral("旋转轴方向无效。"));
    }
    if (!(std::abs(angleDeg) > 1.0e-6)) {
        return failure(QStringLiteral("旋转角度不能为 0。"));
    }
    return guarded(QStringLiteral("旋转"), [&]() {
        const gp_Ax1 ax(toPnt(axisOrigin), axis);
        const TopoDS_Face face = profileFace(profile);
        TopoDS_Shape shape;
        if (std::abs(angleDeg) >= 360.0 - 1.0e-9) {
            BRepPrimAPI_MakeRevol revol(face, ax);
            shape = revol.Shape();
        } else {
            BRepPrimAPI_MakeRevol revol(face, ax, angleDeg * kPi / 180.0);
            shape = revol.Shape();
        }
        if (!BRepCheck_Analyzer(shape).IsValid()) {
            return failure(QStringLiteral("旋转结果无效：轮廓不能跨越旋转轴。"));
        }
        return solidResult(shape, QStringLiteral("旋转没有生成实体。"));
    });
}

Result sweep(const Shape& profile, const Shape& path, bool alignProfile, bool frenet) {
    if (!requireKind(profile, ShapeKind::Profile)) {
        return failure(QStringLiteral("扫掠需要一个闭合平面轮廓。"));
    }
    if (!requireKind(path, ShapeKind::Path)) {
        return failure(QStringLiteral("扫掠需要一条路径。"));
    }
    return guarded(QStringLiteral("扫掠"), [&]() {
        TopoDS_Face face = profileFace(profile);
        const TopoDS_Wire spine = pathWire(path);
        if (alignProfile) {
            // 轮廓形心移到路径起点，法向转到路径起点切向。
            gp_Dir normal;
            gp_Pnt centroid;
            if (!faceNormal(face, &normal, &centroid)) {
                return failure(QStringLiteral("轮廓不是平面。"));
            }
            BRepAdaptor_CompCurve curve(spine);
            gp_Pnt start;
            gp_Vec tangent;
            curve.D1(curve.FirstParameter(), start, tangent);
            if (tangent.Magnitude() <= 1.0e-12) {
                return failure(QStringLiteral("路径起点切向无效。"));
            }
            gp_Trsf toOrigin;
            toOrigin.SetTranslation(gp_Vec(centroid.XYZ()).Reversed());
            gp_Trsf rotation;
            if (gp_Vec(normal).Dot(tangent.Normalized()) < -0.999999) {
                gp_Dir perpendicular = std::abs(normal.X()) < 0.9 ? gp_Dir(1.0, 0.0, 0.0) : gp_Dir(0.0, 1.0, 0.0);
                perpendicular = gp_Dir(gp_Vec(normal).Crossed(gp_Vec(perpendicular)));
                rotation.SetRotation(gp_Ax1(gp_Pnt(0.0, 0.0, 0.0), perpendicular), kPi);
            } else {
                rotation.SetRotation(gp_Quaternion(gp_Vec(normal), tangent.Normalized()));
            }
            gp_Trsf toStart;
            toStart.SetTranslation(gp_Vec(start.XYZ()));
            face = TopoDS::Face(transformed(face, toStart * rotation * toOrigin));
        }
        TopoDS_Shape result = pipeAlong(spine, BRepTools::OuterWire(face), frenet);
        if (result.IsNull()) {
            return failure(QStringLiteral("扫掠失败：路径曲率过大或轮廓与路径自交。"));
        }
        for (const TopoDS_Wire& hole : innerWires(face)) {
            const TopoDS_Shape holeSolid = pipeAlong(spine, hole, frenet);
            if (holeSolid.IsNull()) {
                return failure(QStringLiteral("扫掠带孔轮廓时内孔扫掠失败。"));
            }
            BRepAlgoAPI_Cut cut(result, holeSolid);
            if (!cut.IsDone()) {
                return failure(QStringLiteral("扫掠带孔轮廓时挖孔失败。"));
            }
            result = cut.Shape();
        }
        return solidResult(result, QStringLiteral("扫掠没有生成闭合实体（路径首尾闭合时轮廓须垂直于路径）。"));
    });
}

Result loft(const std::vector<Shape>& profiles, bool ruled) {
    if (profiles.size() < 2) {
        return failure(QStringLiteral("放样至少需要 2 个轮廓。"));
    }
    for (const Shape& profile : profiles) {
        if (!requireKind(profile, ShapeKind::Profile)) {
            return failure(QStringLiteral("放样的每个截面都必须是闭合平面轮廓。"));
        }
    }
    return guarded(QStringLiteral("放样"), [&]() {
        BRepOffsetAPI_ThruSections sections(Standard_True, ruled ? Standard_True : Standard_False, 1.0e-6);
        for (const Shape& profile : profiles) {
            sections.AddWire(BRepTools::OuterWire(profileFace(profile)));
        }
        sections.CheckCompatibility(Standard_True);
        sections.Build();
        if (!sections.IsDone()) {
            return failure(QStringLiteral("放样失败：截面顺序或朝向不一致。"));
        }
        return solidResult(sections.Shape(), QStringLiteral("放样没有生成实体。"));
    });
}

// —— 布尔与修改 ——

namespace {

enum class RegionOperation {
    Fuse,
    Cut,
    Common
};

bool allRegions(const std::vector<Shape>& shapes) {
    return std::all_of(shapes.begin(), shapes.end(), [](const Shape& shape) { return requireKind(shape, ShapeKind::Profile); });
}

// 共面面域的平面布尔（AutoCAD 对面域的 UNION/SUBTRACT/INTERSECT）：先把各面转成与第一个面域同向，
// 运算后合并同平面的碎面；结果不相连时为几个面的组合。
Result regionBoolean(const std::vector<Shape>& regions, RegionOperation operation, const QString& emptyMessage) {
    gp_Dir normal;
    gp_Pnt origin;
    if (!faceNormal(profileFace(regions.front()), &normal, &origin)) {
        return failure(QStringLiteral("面域不是平面。"));
    }
    double size = 0.0;
    for (const Shape& region : regions) {
        size = std::max(size, boundingDiagonal(occShape(region)));
    }
    const double tolerance = std::max(Precision::Confusion(), size * 1.0e-6);
    std::vector<TopoDS_Face> faces;
    for (const Shape& region : regions) {
        TopoDS_Face face = profileFace(region);
        gp_Dir other;
        gp_Pnt point;
        if (!faceNormal(face, &other, &point) || !other.IsParallel(normal, 1.0e-6)
            || std::abs(gp_Vec(origin, point).Dot(gp_Vec(normal))) > tolerance) {
            return failure(QStringLiteral("面域不共面，不能做布尔运算。"));
        }
        if (other.Dot(normal) < 0.0) {
            face.Reverse();
        }
        faces.push_back(face);
    }
    TopoDS_Shape result = faces.front();
    for (std::size_t index = 1; index < faces.size(); ++index) {
        TopoDS_Shape next;
        if (operation == RegionOperation::Fuse) {
            BRepAlgoAPI_Fuse fuse(result, faces[index]);
            next = fuse.IsDone() ? fuse.Shape() : TopoDS_Shape();
        } else if (operation == RegionOperation::Cut) {
            BRepAlgoAPI_Cut cut(result, faces[index]);
            next = cut.IsDone() ? cut.Shape() : TopoDS_Shape();
        } else {
            BRepAlgoAPI_Common common(result, faces[index]);
            next = common.IsDone() ? common.Shape() : TopoDS_Shape();
        }
        if (next.IsNull()) {
            return failure(QStringLiteral("面域布尔运算失败。"));
        }
        result = next;
    }
    BRep_Builder builder;
    TopoDS_Compound compound;
    builder.MakeCompound(compound);
    TopoDS_Face single;
    int count = 0;
    for (TopExp_Explorer explorer(unified(result), TopAbs_FACE); explorer.More(); explorer.Next()) {
        TopoDS_Face face = TopoDS::Face(explorer.Current());
        if (faceArea(face) <= tolerance * tolerance) {
            continue;
        }
        gp_Dir faceDirection;
        if (faceNormal(face, &faceDirection, nullptr) && faceDirection.Dot(normal) < 0.0) {
            face.Reverse();
        }
        builder.Add(compound, face);
        single = face;
        ++count;
    }
    if (count == 0) {
        return failure(emptyMessage);
    }
    return makeResult(count == 1 ? TopoDS_Shape(single) : TopoDS_Shape(compound), ShapeKind::Profile);
}

const QString kMixedBoolean = QStringLiteral("布尔运算的对象须同为实体，或同为面域。");

} // namespace

std::vector<Shape> profileParts(const Shape& profile) {
    std::vector<Shape> parts;
    if (!requireKind(profile, ShapeKind::Profile)) {
        return parts;
    }
    const TopoDS_Shape& shape = occShape(profile);
    if (shape.ShapeType() == TopAbs_FACE) {
        parts.push_back(profile);
        return parts;
    }
    for (TopExp_Explorer explorer(shape, TopAbs_FACE); explorer.More(); explorer.Next()) {
        parts.push_back(makeResult(explorer.Current(), ShapeKind::Profile).shape);
    }
    return parts;
}

Result booleanUnion(const std::vector<Shape>& solids) {
    if (solids.size() < 2) {
        return failure(QStringLiteral("并集至少需要 2 个实体或面域。"));
    }
    if (allRegions(solids)) {
        return guarded(QStringLiteral("并集"), [&]() { return regionBoolean(solids, RegionOperation::Fuse, QStringLiteral("并集结果为空。")); });
    }
    for (const Shape& solid : solids) {
        if (!requireKind(solid, ShapeKind::Solid)) {
            return failure(kMixedBoolean);
        }
    }
    return guarded(QStringLiteral("并集"), [&]() {
        TopoDS_Shape result = occShape(solids.front());
        for (std::size_t idx = 1; idx < solids.size(); ++idx) {
            BRepAlgoAPI_Fuse fuse(result, occShape(solids[idx]));
            if (!fuse.IsDone()) {
                return failure(QStringLiteral("并集运算失败。"));
            }
            result = fuse.Shape();
        }
        return solidResult(result, QStringLiteral("并集结果为空。"));
    });
}

Result booleanSubtract(const Shape& base, const std::vector<Shape>& tools) {
    if (tools.empty() || (!requireKind(base, ShapeKind::Solid) && !requireKind(base, ShapeKind::Profile))) {
        return failure(QStringLiteral("差集需要一个被减对象和至少一个减去的对象。"));
    }
    if (requireKind(base, ShapeKind::Profile)) {
        std::vector<Shape> regions{base};
        regions.insert(regions.end(), tools.begin(), tools.end());
        if (!allRegions(regions)) {
            return failure(kMixedBoolean);
        }
        return guarded(QStringLiteral("差集"), [&]() {
            return regionBoolean(regions, RegionOperation::Cut, QStringLiteral("差集结果为空：被减面域被完全减去。"));
        });
    }
    for (const Shape& tool : tools) {
        if (!requireKind(tool, ShapeKind::Solid)) {
            return failure(kMixedBoolean);
        }
    }
    return guarded(QStringLiteral("差集"), [&]() {
        TopoDS_Shape result = occShape(base);
        for (const Shape& tool : tools) {
            BRepAlgoAPI_Cut cut(result, occShape(tool));
            if (!cut.IsDone()) {
                return failure(QStringLiteral("差集运算失败。"));
            }
            result = cut.Shape();
        }
        return solidResult(result, QStringLiteral("差集结果为空：被减实体被完全减去。"));
    });
}

Result booleanIntersect(const std::vector<Shape>& solids) {
    if (solids.size() < 2) {
        return failure(QStringLiteral("交集至少需要 2 个实体或面域。"));
    }
    if (allRegions(solids)) {
        return guarded(QStringLiteral("交集"), [&]() {
            return regionBoolean(solids, RegionOperation::Common, QStringLiteral("交集结果为空：面域互不重叠。"));
        });
    }
    for (const Shape& solid : solids) {
        if (!requireKind(solid, ShapeKind::Solid)) {
            return failure(kMixedBoolean);
        }
    }
    return guarded(QStringLiteral("交集"), [&]() {
        TopoDS_Shape result = occShape(solids.front());
        for (std::size_t idx = 1; idx < solids.size(); ++idx) {
            BRepAlgoAPI_Common common(result, occShape(solids[idx]));
            if (!common.IsDone()) {
                return failure(QStringLiteral("交集运算失败。"));
            }
            result = common.Shape();
        }
        return solidResult(result, QStringLiteral("交集结果为空：实体互不重叠。"));
    });
}

Result fillet(const Shape& solid, double radius) {
    if (!requireKind(solid, ShapeKind::Solid) || !(radius > 0.0)) {
        return failure(QStringLiteral("圆角需要一个实体和大于 0 的半径。"));
    }
    return guarded(QStringLiteral("圆角"), [&]() {
        const TopoDS_Shape shape = occShape(solid);
        const std::vector<TopoDS_Edge> edges = sharpEdges(shape);
        if (edges.empty()) {
            return failure(QStringLiteral("该实体没有尖锐棱边。"));
        }
        BRepFilletAPI_MakeFillet maker(shape);
        for (const TopoDS_Edge& edge : edges) {
            maker.Add(radius, edge);
        }
        maker.Build();
        if (!maker.IsDone()) {
            return failure(QStringLiteral("圆角失败：半径过大或棱边过短。"));
        }
        return solidResult(maker.Shape(), QStringLiteral("圆角没有生成实体。"));
    });
}

Result chamfer(const Shape& solid, double distance) {
    if (!requireKind(solid, ShapeKind::Solid) || !(distance > 0.0)) {
        return failure(QStringLiteral("倒角需要一个实体和大于 0 的距离。"));
    }
    return guarded(QStringLiteral("倒角"), [&]() {
        const TopoDS_Shape shape = occShape(solid);
        const std::vector<TopoDS_Edge> edges = sharpEdges(shape);
        if (edges.empty()) {
            return failure(QStringLiteral("该实体没有尖锐棱边。"));
        }
        BRepFilletAPI_MakeChamfer maker(shape);
        for (const TopoDS_Edge& edge : edges) {
            maker.Add(distance, edge);
        }
        maker.Build();
        if (!maker.IsDone()) {
            return failure(QStringLiteral("倒角失败：距离过大或棱边过短。"));
        }
        return solidResult(maker.Shape(), QStringLiteral("倒角没有生成实体。"));
    });
}

Result shell(const Shape& solid, double thickness, int openFace) {
    if (!requireKind(solid, ShapeKind::Solid) || !(thickness > 0.0)) {
        return failure(QStringLiteral("抽壳需要一个实体和大于 0 的壁厚。"));
    }
    return guarded(QStringLiteral("抽壳"), [&]() {
        const TopoDS_Shape shape = occShape(solid);
        const double tolerance = std::max(1.0e-7, boundingDiagonal(shape) * 1.0e-5);
        if (openFace == 1 || openFace == 2) {
            const TopoDS_Face face = extremePlanarFace(shape, openFace == 1 ? gp_Dir(0.0, 0.0, 1.0) : gp_Dir(0.0, 0.0, -1.0));
            if (face.IsNull()) {
                return failure(QCoreApplication::translate("CGCS", "找不到朝%1的平面可以去掉。").arg(openFace == 1 ? QStringLiteral("上") : QStringLiteral("下")));
            }
            TopTools_ListOfShape removed;
            removed.Append(face);
            BRepOffsetAPI_MakeThickSolid maker;
            maker.MakeThickSolidByJoin(shape, removed, -thickness, tolerance);
            maker.Build();
            if (!maker.IsDone()) {
                return failure(QStringLiteral("抽壳失败：壁厚过大或几何过于复杂。"));
            }
            return solidResult(maker.Shape(), QStringLiteral("抽壳没有生成实体。"));
        }
        BRepOffsetAPI_MakeOffsetShape inner;
        inner.PerformByJoin(shape, -thickness, tolerance);
        if (!inner.IsDone()) {
            return failure(QStringLiteral("抽壳失败：壁厚过大或几何过于复杂。"));
        }
        TopoDS_Shape cavity = inner.Shape();
        if (countSubShapes(cavity, TopAbs_SOLID) == 0) {
            BRep_Builder builder;
            TopoDS_Solid cavitySolid;
            builder.MakeSolid(cavitySolid);
            for (TopExp_Explorer explorer(cavity, TopAbs_SHELL); explorer.More(); explorer.Next()) {
                builder.Add(cavitySolid, explorer.Current());
            }
            BRepLib::OrientClosedSolid(cavitySolid);
            cavity = cavitySolid;
        }
        BRepAlgoAPI_Cut cut(shape, cavity);
        if (!cut.IsDone()) {
            return failure(QStringLiteral("抽壳失败：无法挖出内腔。"));
        }
        return solidResult(cut.Shape(), QStringLiteral("抽壳没有生成实体。"));
    });
}

Result slice(const Shape& solid, const QVector3D& planePoint, const QVector3D& planeNormal, bool keepPositive) {
    if (!requireKind(solid, ShapeKind::Solid)) {
        return failure(QStringLiteral("剖切需要一个实体。"));
    }
    gp_Dir normal;
    if (!toDir(planeNormal, &normal)) {
        return failure(QStringLiteral("剖切平面法向无效。"));
    }
    return guarded(QStringLiteral("剖切"), [&]() {
        const TopoDS_Shape shape = occShape(solid);
        const gp_Pnt origin = toPnt(planePoint);
        const TopoDS_Face plane = BRepBuilderAPI_MakeFace(gp_Pln(origin, normal)).Face();
        const double reach = boundingDiagonal(shape) + gp_Vec(origin.XYZ()).Magnitude() + 1.0;
        const gp_Pnt reference = origin.Translated(gp_Vec(normal) * (keepPositive ? reach : -reach));
        BRepPrimAPI_MakeHalfSpace halfSpace(plane, reference);
        BRepAlgoAPI_Common common(shape, halfSpace.Solid());
        if (!common.IsDone()) {
            return failure(QStringLiteral("剖切运算失败。"));
        }
        return solidResult(common.Shape(), QStringLiteral("剖切结果为空：平面这一侧没有实体。"));
    });
}

// —— AutoCAD 式剖切：平面或曲面一次切开，两侧都给出 ——

namespace {

// 曲面剖切面的准线：路径投影到垂直于扫掠方向的平面上的折线（平面坐标取 frame 的 X/Y 轴），
// 正侧法向 = 扫掠方向 × 切线（沿路径前进方向的左侧）。
struct SweepGuide {
    gp_Ax3 frame;
    std::vector<gp_XY> points;
    bool closed = false;
};

bool wireClosed(const TopoDS_Wire& wire) {
    if (BRep_Tool::IsClosed(wire)) {
        return true;
    }
    TopoDS_Vertex first;
    TopoDS_Vertex last;
    TopExp::Vertices(wire, first, last);
    return !first.IsNull() && !last.IsNull()
           && BRep_Tool::Pnt(first).Distance(BRep_Tool::Pnt(last)) <= boundingDiagonal(wire) * 1.0e-9;
}

// 开口路径两端的切线（投影到垂直于 direction 的平面上，都指向路径前进方向）；退化时为零向量。
void pathEndTangents(const TopoDS_Wire& wire, const gp_Dir& direction, gp_Vec* start, gp_Vec* end) {
    const gp_Vec axis(direction);
    const auto projected = [&axis](const gp_Vec& vector) {
        const gp_Vec result = vector - axis * vector.Dot(axis);
        return result.Magnitude() > 1.0e-12 ? result.Normalized() : gp_Vec(0.0, 0.0, 0.0);
    };
    BRepAdaptor_CompCurve curve(wire);
    gp_Pnt point;
    gp_Vec tangent;
    curve.D1(curve.FirstParameter(), point, tangent);
    *start = projected(tangent);
    curve.D1(curve.LastParameter(), point, tangent);
    *end = projected(tangent);
}

bool buildSweepGuide(const TopoDS_Wire& wire, const gp_Dir& direction, const gp_Pnt& origin, double extension, SweepGuide* guide) {
    guide->frame = gp_Ax3(origin, direction);
    guide->points.clear();
    const gp_Vec xAxis(guide->frame.XDirection());
    const gp_Vec yAxis(guide->frame.YDirection());
    const auto toPlane = [&](const gp_Pnt& point) {
        const gp_Vec offset(origin, point);
        return gp_XY(offset.Dot(xAxis), offset.Dot(yAxis));
    };
    const double size = boundingDiagonal(wire);
    const double merge = size * 1.0e-9;
    const auto add = [&](const gp_XY& point) {
        if (guide->points.empty() || (guide->points.back() - point).Modulus() > merge) {
            guide->points.push_back(point);
        }
    };
    for (BRepTools_WireExplorer explorer(wire); explorer.More(); explorer.Next()) {
        const TopoDS_Edge& edge = explorer.Current();
        if (BRep_Tool::Degenerated(edge)) {
            continue;
        }
        BRepAdaptor_Curve curve(edge);
        GCPnts_TangentialDeflection sample(curve, 3.0 * kPi / 180.0, size * 2.0e-4, 2);
        std::vector<gp_XY> edgePoints;
        for (int index = 1; index <= sample.NbPoints(); ++index) {
            edgePoints.push_back(toPlane(sample.Value(index)));
        }
        if (edge.Orientation() == TopAbs_REVERSED) {
            std::reverse(edgePoints.begin(), edgePoints.end());
        }
        for (const gp_XY& point : edgePoints) {
            add(point);
        }
    }
    guide->closed = wireClosed(wire);
    if (guide->closed && guide->points.size() > 2 && (guide->points.front() - guide->points.back()).Modulus() <= size * 1.0e-6) {
        guide->points.pop_back();
    }
    if (guide->points.size() < 2) {
        return false;
    }
    if (!guide->closed && extension > 0.0) {
        gp_Vec start;
        gp_Vec end;
        pathEndTangents(wire, direction, &start, &end);
        if (start.Magnitude() > 0.5) {
            guide->points.insert(guide->points.begin(), guide->points.front() - gp_XY(start.Dot(xAxis), start.Dot(yAxis)) * extension);
        }
        if (end.Magnitude() > 0.5) {
            guide->points.push_back(guide->points.back() + gp_XY(end.Dot(xAxis), end.Dot(yAxis)) * extension);
        }
    }
    return true;
}

// 点到准线扫成的柱面的有向距离（正侧为正）。
double guideSignedDistance(const SweepGuide& guide, const gp_Pnt& point) {
    const gp_Vec offset(guide.frame.Location(), point);
    const gp_XY p(offset.Dot(gp_Vec(guide.frame.XDirection())), offset.Dot(gp_Vec(guide.frame.YDirection())));
    const std::vector<gp_XY>& points = guide.points;
    const int count = static_cast<int>(points.size());
    const int segments = guide.closed ? count : count - 1;
    double best = std::numeric_limits<double>::max();
    int bestSegment = -1;
    double bestT = 0.0;
    for (int index = 0; index < segments; ++index) {
        const gp_XY& a = points[static_cast<std::size_t>(index)];
        const gp_XY ab = points[static_cast<std::size_t>((index + 1) % count)] - a;
        const double lengthSquared = ab.SquareModulus();
        const double t = lengthSquared > 0.0 ? std::clamp((p - a).Dot(ab) / lengthSquared, 0.0, 1.0) : 0.0;
        const double distance = (p - (a + ab * t)).Modulus();
        if (distance < best) {
            best = distance;
            bestSegment = index;
            bestT = t;
        }
    }
    if (bestSegment < 0) {
        return 0.0;
    }
    const auto segmentNormal = [&](int index) {
        const gp_XY ab = points[static_cast<std::size_t>((index + 1) % count)] - points[static_cast<std::size_t>(index)];
        const double length = ab.Modulus();
        return length > 0.0 ? gp_XY(-ab.Y() / length, ab.X() / length) : gp_XY(0.0, 0.0);
    };
    gp_XY normal = segmentNormal(bestSegment);
    // 最近点落在折线顶点上：取相邻两段法向之和（伪法向），凸角外侧的点也能判对。
    if (bestT <= 0.0 && (guide.closed || bestSegment > 0)) {
        normal += segmentNormal((bestSegment - 1 + segments) % segments);
    } else if (bestT >= 1.0 && (guide.closed || bestSegment + 1 < segments)) {
        normal += segmentNormal((bestSegment + 1) % segments);
    }
    const gp_XY& a = points[static_cast<std::size_t>(bestSegment)];
    const gp_XY closest = a + (points[static_cast<std::size_t>((bestSegment + 1) % count)] - a) * bestT;
    return (p - closest).Dot(normal) >= 0.0 ? best : -best;
}

// 剖切曲面：路径（开口时两端沿切线延长 extension）沿 direction 向两边各扫 halfHeight。
TopoDS_Shape sweptCutter(const TopoDS_Wire& wire, const gp_Dir& direction, double extension, double halfHeight) {
    TopoDS_Wire cutterWire = wire;
    if (!wireClosed(wire)) {
        gp_Vec start;
        gp_Vec end;
        pathEndTangents(wire, direction, &start, &end);
        TopoDS_Vertex first;
        TopoDS_Vertex last;
        TopExp::Vertices(wire, first, last);
        BRepBuilderAPI_MakeWire builder;
        if (start.Magnitude() > 0.5 && !first.IsNull()) {
            const gp_Pnt from = BRep_Tool::Pnt(first).Translated(start * -extension);
            builder.Add(BRepBuilderAPI_MakeEdge(BRepBuilderAPI_MakeVertex(from).Vertex(), first).Edge());
        }
        builder.Add(wire);
        if (end.Magnitude() > 0.5 && !last.IsNull()) {
            const gp_Pnt to = BRep_Tool::Pnt(last).Translated(end * extension);
            builder.Add(BRepBuilderAPI_MakeEdge(last, BRepBuilderAPI_MakeVertex(to).Vertex()).Edge());
        }
        if (builder.IsDone()) {
            cutterWire = builder.Wire();
        }
    }
    gp_Trsf shift;
    shift.SetTranslation(gp_Vec(direction) * -halfHeight);
    const TopoDS_Shape lowered = transformed(cutterWire, shift);
    return BRepPrimAPI_MakePrism(lowered, gp_Vec(direction) * (2.0 * halfHeight), Standard_True).Shape();
}

// 碎块在曲面哪一侧：在各面内取样，取离剖切面最远的样点的符号（切口面上的样点距离为 0，自然不起作用）。
double fragmentSide(const TopoDS_Shape& fragment, const SweepGuide& guide) {
    double best = 0.0;
    for (TopExp_Explorer explorer(fragment, TopAbs_FACE); explorer.More(); explorer.Next()) {
        const TopoDS_Face face = TopoDS::Face(explorer.Current());
        double u0 = 0.0;
        double u1 = 0.0;
        double v0 = 0.0;
        double v1 = 0.0;
        BRepTools::UVBounds(face, u0, u1, v0, v1);
        const BRepAdaptor_Surface surface(face, Standard_False);
        const BRepTopAdaptor_FClass2d classifier(face, 1.0e-7);
        constexpr int kSamples = 4;
        for (int i = 0; i < kSamples; ++i) {
            for (int j = 0; j < kSamples; ++j) {
                const double u = u0 + (u1 - u0) * (i + 0.5) / kSamples;
                const double v = v0 + (v1 - v0) * (j + 0.5) / kSamples;
                if (classifier.Perform(gp_Pnt2d(u, v)) != TopAbs_IN) {
                    continue;
                }
                const double distance = guideSignedDistance(guide, surface.Value(u, v));
                if (std::abs(distance) > std::abs(best)) {
                    best = distance;
                }
            }
        }
    }
    if (best == 0.0) {
        GProp_GProps props;
        BRepGProp::VolumeProperties(fragment, props);
        best = guideSignedDistance(guide, props.CentreOfMass());
    }
    return best;
}

} // namespace

SliceParts slice(const Shape& solid, const SliceTool& tool) {
    SliceParts parts;
    if (!requireKind(solid, ShapeKind::Solid)) {
        parts.error = QStringLiteral("剖切需要一个实体。");
        return parts;
    }
    try {
        const TopoDS_Shape shape = occShape(solid);
        TopoDS_Shape cutter;
        SweepGuide guide;
        gp_Pnt planePoint = toPnt(tool.point);
        gp_Dir planeNormal(0.0, 0.0, 1.0);
        if (tool.surface) {
            gp_Dir direction;
            if (!requireKind(tool.path, ShapeKind::Path) || !toDir(tool.direction, &direction)) {
                parts.error = QStringLiteral("曲面剖切需要一条剖切曲线和扫掠方向。");
                return parts;
            }
            const TopoDS_Wire wire = pathWire(tool.path);
            if (wire.IsNull()) {
                parts.error = QStringLiteral("剖切曲线无效。");
                return parts;
            }
            Bnd_Box box;
            BRepBndLib::Add(shape, box);
            BRepBndLib::Add(wire, box);
            double x0 = 0.0;
            double y0 = 0.0;
            double z0 = 0.0;
            double x1 = 0.0;
            double y1 = 0.0;
            double z1 = 0.0;
            box.Get(x0, y0, z0, x1, y1, z1);
            const double reach = 2.0 * std::max(std::hypot(x1 - x0, y1 - y0, z1 - z0), 1.0e-6) + 1.0e-6;
            if (!buildSweepGuide(wire, direction, planePoint, reach, &guide)) {
                parts.error = QStringLiteral("剖切曲线沿扫掠方向投影后退化（例如与工作平面垂直的直线），无法形成剖切曲面。");
                return parts;
            }
            cutter = sweptCutter(wire, direction, reach, reach);
        } else {
            if (!toDir(tool.normal, &planeNormal)) {
                parts.error = QStringLiteral("剖切平面法向无效。");
                return parts;
            }
            // 以实体包围盒中心在平面上的投影为中心、足以盖住整个实体的有限平面。
            Bnd_Box box;
            BRepBndLib::Add(shape, box);
            const gp_Pnt center = box.IsVoid() ? planePoint : gp_Pnt((box.CornerMin().XYZ() + box.CornerMax().XYZ()) * 0.5);
            const gp_Pnt projected = center.Translated(gp_Vec(planeNormal) * -gp_Vec(planePoint, center).Dot(gp_Vec(planeNormal)));
            const double half = boundingDiagonal(shape) + 1.0e-6;
            cutter = BRepBuilderAPI_MakeFace(gp_Pln(gp_Ax3(projected, planeNormal)), -half, half, -half, half).Face();
        }
        BRepAlgoAPI_Splitter splitter;
        TopTools_ListOfShape arguments;
        arguments.Append(shape);
        TopTools_ListOfShape tools;
        tools.Append(cutter);
        splitter.SetArguments(arguments);
        splitter.SetTools(tools);
        splitter.SetNonDestructive(Standard_True);
        splitter.Build();
        if (!splitter.IsDone() || splitter.HasErrors()) {
            parts.error = QStringLiteral("剖切运算失败。");
            return parts;
        }
        BRep_Builder builder;
        TopoDS_Compound positive;
        TopoDS_Compound negative;
        builder.MakeCompound(positive);
        builder.MakeCompound(negative);
        int positiveCount = 0;
        int negativeCount = 0;
        for (TopExp_Explorer explorer(splitter.Shape(), TopAbs_SOLID); explorer.More(); explorer.Next()) {
            const TopoDS_Shape& fragment = explorer.Current();
            double side = 0.0;
            if (tool.surface) {
                side = fragmentSide(fragment, guide);
            } else {
                // 碎块整个落在平面一侧（半空间是凸的），其质心也在这一侧。
                GProp_GProps props;
                BRepGProp::VolumeProperties(fragment, props);
                side = gp_Vec(planePoint, props.CentreOfMass()).Dot(gp_Vec(planeNormal));
            }
            if (side >= 0.0) {
                builder.Add(positive, fragment);
                ++positiveCount;
            } else {
                builder.Add(negative, fragment);
                ++negativeCount;
            }
        }
        if (positiveCount + negativeCount == 0) {
            parts.error = QStringLiteral("剖切没有生成实体。");
            return parts;
        }
        const auto collect = [&parts](const TopoDS_Compound& compound, int count, Shape* target) {
            if (count == 0) {
                return;
            }
            const Result result = solidResult(compound, QStringLiteral("剖切结果为空。"));
            if (!result.ok()) {
                parts.error = result.error;
                return;
            }
            *target = result.shape;
        };
        collect(positive, positiveCount, &parts.positive);
        collect(negative, negativeCount, &parts.negative);
    } catch (const Standard_Failure& error) {
        parts = SliceParts{};
        parts.error = QCoreApplication::translate("CGCS", "剖切失败：%1").arg(failureText(error));
    } catch (const std::exception& error) {
        parts = SliceParts{};
        parts.error = QCoreApplication::translate("CGCS", "剖切失败：%1").arg(QString::fromLocal8Bit(error.what()));
    } catch (...) {
        parts = SliceParts{};
        parts.error = QStringLiteral("剖切失败：几何内核异常。");
    }
    return parts;
}

int sliceSide(const SliceTool& tool, const QVector3D& point, double tolerance) {
    try {
        const gp_Pnt p = toPnt(point);
        double distance = 0.0;
        if (tool.surface) {
            gp_Dir direction;
            if (!requireKind(tool.path, ShapeKind::Path) || !toDir(tool.direction, &direction)) {
                return 0;
            }
            const TopoDS_Wire wire = pathWire(tool.path);
            Bnd_Box box;
            BRepBndLib::Add(wire, box);
            box.Add(p);
            const double reach = 2.0 * std::sqrt(box.SquareExtent()) + 1.0;
            SweepGuide guide;
            if (!buildSweepGuide(wire, direction, toPnt(tool.point), reach, &guide)) {
                return 0;
            }
            distance = guideSignedDistance(guide, p);
        } else {
            gp_Dir normal;
            if (!toDir(tool.normal, &normal)) {
                return 0;
            }
            distance = gp_Vec(toPnt(tool.point), p).Dot(gp_Vec(normal));
        }
        if (std::abs(distance) <= std::max(tolerance, 0.0)) {
            return 0;
        }
        return distance > 0.0 ? 1 : -1;
    } catch (...) {
        return 0;
    }
}

std::vector<QVector3D> sliceGuide(const SliceTool& tool, double extension) {
    std::vector<QVector3D> result;
    gp_Dir direction;
    if (!tool.surface || !requireKind(tool.path, ShapeKind::Path) || !toDir(tool.direction, &direction)) {
        return result;
    }
    try {
        SweepGuide guide;
        if (!buildSweepGuide(pathWire(tool.path), direction, toPnt(tool.point), std::max(0.0, extension), &guide)) {
            return result;
        }
        const gp_Pnt origin = guide.frame.Location();
        const gp_Vec xAxis(guide.frame.XDirection());
        const gp_Vec yAxis(guide.frame.YDirection());
        for (const gp_XY& point : guide.points) {
            result.push_back(toQ(origin.Translated(xAxis * point.X() + yAxis * point.Y())));
        }
        if (guide.closed && !result.empty()) {
            result.push_back(result.front());
        }
    } catch (...) {
        result.clear();
    }
    return result;
}

bool objectPlane(const Shape& shape, QVector3D* point, QVector3D* normal, QString* error) {
    const auto fail = [error](const QString& text) {
        if (error != nullptr) {
            *error = text;
        }
        return false;
    };
    if (point == nullptr || normal == nullptr) {
        return false;
    }
    if (shape.kind() == ShapeKind::Profile) {
        return profilePlane(shape, point, normal) || fail(QStringLiteral("所选轮廓不是平面。"));
    }
    if (!requireKind(shape, ShapeKind::Path)) {
        return fail(QStringLiteral("请选择轮廓，或圆、圆弧、平面多段线等平面曲线。"));
    }
    try {
        const TopoDS_Shape& occ = occShape(shape);
        const double size = boundingDiagonal(occ);
        // 曲线上的点全部共线（直线）时不能确定平面。
        std::vector<gp_Pnt> samples;
        for (TopExp_Explorer explorer(occ, TopAbs_EDGE); explorer.More(); explorer.Next()) {
            const TopoDS_Edge edge = TopoDS::Edge(explorer.Current());
            if (BRep_Tool::Degenerated(edge)) {
                continue;
            }
            BRepAdaptor_Curve curve(edge);
            GCPnts_TangentialDeflection sample(curve, 10.0 * kPi / 180.0, size * 1.0e-3, 2);
            for (int index = 1; index <= sample.NbPoints(); ++index) {
                samples.push_back(sample.Value(index));
            }
        }
        if (samples.size() < 2) {
            return fail(QStringLiteral("所选曲线无效。"));
        }
        gp_Pnt farthest = samples.front();
        for (const gp_Pnt& sample : samples) {
            if (sample.SquareDistance(samples.front()) > farthest.SquareDistance(samples.front())) {
                farthest = sample;
            }
        }
        const gp_Vec chord(samples.front(), farthest);
        double offLine = 0.0;
        if (chord.Magnitude() > 1.0e-12) {
            const gp_Dir lineDirection(chord);
            for (const gp_Pnt& sample : samples) {
                offLine = std::max(offLine, gp_Vec(samples.front(), sample).Crossed(gp_Vec(lineDirection)).Magnitude());
            }
        }
        if (offLine <= size * 1.0e-6) {
            return fail(QStringLiteral("直线不能确定剖切平面，请改用两点、三点或 Z 轴方式。"));
        }
        BRepLib_FindSurface finder(occ, std::max(size * 1.0e-6, 1.0e-7), Standard_True);
        const Handle(Geom_Plane) plane = finder.Found() ? Handle(Geom_Plane)::DownCast(finder.Surface()) : Handle(Geom_Plane)();
        if (plane.IsNull()) {
            return fail(QStringLiteral("所选曲线不在同一平面内，无法确定剖切平面。"));
        }
        const gp_Dir direction = plane->Pln().Axis().Direction();
        GProp_GProps props;
        BRepGProp::LinearProperties(occ, props);
        const gp_Pnt center = props.CentreOfMass();
        const gp_Pnt onPlane = center.Translated(gp_Vec(direction) * -gp_Vec(plane->Pln().Location(), center).Dot(gp_Vec(direction)));
        *point = toQ(onPlane);
        *normal = QVector3D(static_cast<float>(direction.X()), static_cast<float>(direction.Y()), static_cast<float>(direction.Z()));
        return true;
    } catch (...) {
        return fail(QStringLiteral("无法确定所选曲线所在的平面。"));
    }
}

// —— 修剪：路径在剪切边交点处断开、去掉若干段后重新连接 ——

namespace {

// 路径沿前进方向的一条边：curve 已按前进方向取向（原边反向时用反向曲线），参数 first→last 即前进方向。
struct PathSegment {
    Handle(Geom_Curve) curve;
    double first = 0.0;
    double last = 0.0;
    TopoDS_Edge edge;
};

std::vector<PathSegment> pathSegments(const TopoDS_Wire& wire) {
    std::vector<PathSegment> segments;
    for (BRepTools_WireExplorer explorer(wire); explorer.More(); explorer.Next()) {
        const TopoDS_Edge& edge = explorer.Current();
        if (BRep_Tool::Degenerated(edge)) {
            continue;
        }
        PathSegment segment;
        double first = 0.0;
        double last = 0.0;
        const Handle(Geom_Curve) curve = BRep_Tool::Curve(edge, first, last);
        if (curve.IsNull() || !(last > first)) {
            continue;
        }
        segment.edge = edge;
        if (edge.Orientation() == TopAbs_REVERSED) {
            segment.curve = curve->Reversed();
            segment.first = curve->ReversedParameter(last);
            segment.last = curve->ReversedParameter(first);
        } else {
            segment.curve = curve;
            segment.first = first;
            segment.last = last;
        }
        segments.push_back(segment);
    }
    return segments;
}

double segmentParameter(const PathSegment& segment, double fraction) {
    return segment.first + fraction * (segment.last - segment.first);
}

gp_Pnt pathPoint(const std::vector<PathSegment>& segments, double position) {
    const int count = static_cast<int>(segments.size());
    int index = std::clamp(static_cast<int>(std::floor(position)), 0, count - 1);
    double fraction = position - index;
    if (position >= count) {
        index = count - 1;
        fraction = 1.0;
    }
    const PathSegment& segment = segments[static_cast<std::size_t>(index)];
    return segment.curve->Value(segmentParameter(segment, std::clamp(fraction, 0.0, 1.0)));
}

// 路径上 [from, to] 一段（to 可超过边数，表示闭合路径绕过起点）。
TopoDS_Wire extractWire(const std::vector<PathSegment>& segments, double from, double to) {
    const int count = static_cast<int>(segments.size());
    BRepBuilderAPI_MakeWire builder;
    // 只有一条周期边（整圆、整椭圆）时，跨过起点的一段做成一条边。
    if (count == 1 && to > 1.0 + 1.0e-12 && segments.front().curve->IsPeriodic()) {
        const PathSegment& segment = segments.front();
        const double start = segmentParameter(segment, from);
        const double end = segmentParameter(segment, to - 1.0) + segment.curve->Period();
        builder.Add(BRepBuilderAPI_MakeEdge(segment.curve, start, end).Edge());
        return builder.IsDone() ? builder.Wire() : TopoDS_Wire();
    }
    for (int k = static_cast<int>(std::floor(from)); k < to - 1.0e-12; ++k) {
        const PathSegment& segment = segments[static_cast<std::size_t>(((k % count) + count) % count)];
        const double a = std::max(from, static_cast<double>(k)) - k;
        const double b = std::min(to, static_cast<double>(k + 1)) - k;
        if (b - a <= 1.0e-12) {
            continue;
        }
        builder.Add(BRepBuilderAPI_MakeEdge(segment.curve, segmentParameter(segment, a), segmentParameter(segment, b)).Edge());
        if (!builder.IsDone()) {
            return TopoDS_Wire();
        }
    }
    return builder.IsDone() ? builder.Wire() : TopoDS_Wire();
}

// 剪切边：参与求交的曲线与参数范围（边=延伸时直线放长、圆弧取整圆）。
struct CutterCurve {
    Handle(Geom_Curve) curve;
    double first = 0.0;
    double last = 0.0;
    TopoDS_Edge edge;
};

std::vector<CutterCurve> cutterCurves(const std::vector<Shape>& cutters, bool extend, double reach) {
    std::vector<CutterCurve> curves;
    for (const Shape& cutter : cutters) {
        if (cutter.kind() != ShapeKind::Path && cutter.kind() != ShapeKind::Profile) {
            continue;
        }
        for (TopExp_Explorer explorer(occShape(cutter), TopAbs_EDGE); explorer.More(); explorer.Next()) {
            const TopoDS_Edge edge = TopoDS::Edge(explorer.Current());
            if (BRep_Tool::Degenerated(edge)) {
                continue;
            }
            CutterCurve cut;
            cut.edge = edge;
            cut.curve = BRep_Tool::Curve(edge, cut.first, cut.last);
            if (cut.curve.IsNull()) {
                continue;
            }
            if (extend) {
                Handle(Geom_Curve) basis = cut.curve;
                if (const Handle(Geom_TrimmedCurve) trimmed = Handle(Geom_TrimmedCurve)::DownCast(basis); !trimmed.IsNull()) {
                    basis = trimmed->BasisCurve();
                }
                if (basis->IsKind(STANDARD_TYPE(Geom_Line))) {
                    cut.curve = basis;
                    cut.first -= reach;
                    cut.last += reach;
                } else if (basis->IsKind(STANDARD_TYPE(Geom_Conic)) && basis->IsPeriodic()) {
                    cut.curve = basis;
                    cut.first = basis->FirstParameter();
                    cut.last = basis->LastParameter();
                }
            }
            curves.push_back(cut);
        }
    }
    return curves;
}

// 一条路径边与一条剪切边的交点（取路径边上的参数）。
void segmentCuts(const PathSegment& segment,
                 const CutterCurve& cutter,
                 const TrimOptions& options,
                 double tolerance,
                 std::vector<double>* parameters) {
    gp_Dir direction;
    if (toDir(options.projection, &direction)) {
        // 沿投影方向压到同一平面上求二维交点；保持参数化，二维参数即原曲线参数。
        const gp_Pln plane(gp_Pnt(0.0, 0.0, 0.0), direction);
        const Handle(Geom_Plane) geomPlane = new Geom_Plane(plane);
        const Handle(Geom_Curve) target =
            GeomProjLib::ProjectOnPlane(new Geom_TrimmedCurve(segment.curve, segment.first, segment.last), geomPlane, direction, Standard_True);
        const Handle(Geom_Curve) tool =
            GeomProjLib::ProjectOnPlane(new Geom_TrimmedCurve(cutter.curve, cutter.first, cutter.last), geomPlane, direction, Standard_True);
        if (target.IsNull() || tool.IsNull()) {
            return;
        }
        const Handle(Geom2d_Curve) target2d = GeomAPI::To2d(target, plane);
        const Handle(Geom2d_Curve) tool2d = GeomAPI::To2d(tool, plane);
        if (target2d.IsNull() || tool2d.IsNull()) {
            return;
        }
        Geom2dAPI_InterCurveCurve intersection(target2d, tool2d, tolerance);
        for (int index = 1; index <= intersection.NbPoints(); ++index) {
            parameters->push_back(intersection.Intersector().Point(index).ParamOnFirst());
        }
        // 重叠（共线）部分：取两端。
        for (int index = 1; index <= intersection.NbSegments(); ++index) {
            const IntRes2d_IntersectionSegment& overlap = intersection.Intersector().Segment(index);
            if (overlap.HasFirstPoint()) {
                parameters->push_back(overlap.FirstPoint().ParamOnFirst());
            }
            if (overlap.HasLastPoint()) {
                parameters->push_back(overlap.LastPoint().ParamOnFirst());
            }
        }
        return;
    }
    // 投影=无：只认三维中真正相交的点。
    const TopoDS_Edge targetEdge = BRepBuilderAPI_MakeEdge(segment.curve, segment.first, segment.last).Edge();
    const TopoDS_Edge toolEdge = BRepBuilderAPI_MakeEdge(cutter.curve, cutter.first, cutter.last).Edge();
    BRepExtrema_DistShapeShape distance(targetEdge, toolEdge);
    if (!distance.IsDone() || distance.Value() > tolerance) {
        return;
    }
    for (int index = 1; index <= distance.NbSolution(); ++index) {
        if (distance.SupportTypeShape1(index) == BRepExtrema_IsOnEdge) {
            double parameter = 0.0;
            distance.ParOnEdgeS1(index, parameter);
            parameters->push_back(parameter);
        } else if (distance.SupportTypeShape1(index) == BRepExtrema_IsVertex) {
            parameters->push_back(BRep_Tool::Parameter(TopoDS::Vertex(distance.SupportOnShape1(index)), targetEdge));
        }
    }
}

} // namespace

PathPieces splitPath(const Shape& path, const std::vector<Shape>& cutters, const TrimOptions& options) {
    PathPieces result;
    result.path = path;
    if (!requireKind(path, ShapeKind::Path)) {
        result.error = QStringLiteral("只能修剪路径（直线、多段线、圆弧、圆、样条）。");
        return result;
    }
    try {
        const TopoDS_Wire wire = pathWire(path);
        const std::vector<PathSegment> segments = pathSegments(wire);
        if (segments.empty()) {
            result.error = QStringLiteral("路径无效。");
            return result;
        }
        const int count = static_cast<int>(segments.size());
        result.closed = wireClosed(wire);
        Bnd_Box box;
        BRepBndLib::Add(wire, box);
        for (const Shape& cutter : cutters) {
            if (!cutter.isNull()) {
                BRepBndLib::Add(occShape(cutter), box);
            }
        }
        const double size = std::max(std::sqrt(box.SquareExtent()), 1.0e-9);
        const double tolerance = std::max(size * 1.0e-7, 1.0e-9);
        const std::vector<CutterCurve> tools = cutterCurves(cutters, options.extendEdges, 10.0 * size);

        // 交点沿路径的位置：第 k 条边上参数 u 处为 k + (u - first) / (last - first)。
        std::vector<double> positions;
        for (int index = 0; index < count; ++index) {
            const PathSegment& segment = segments[static_cast<std::size_t>(index)];
            for (const CutterCurve& tool : tools) {
                std::vector<double> parameters;
                try {
                    segmentCuts(segment, tool, options, tolerance, &parameters);
                } catch (const Standard_Failure&) {
                    continue;  // 例如投影后退化成点的边
                }
                const double span = segment.last - segment.first;
                for (double parameter : parameters) {
                    const double fraction = (parameter - segment.first) / span;
                    if (fraction > -1.0e-9 && fraction < 1.0 + 1.0e-9) {
                        positions.push_back(index + std::clamp(fraction, 0.0, 1.0));
                    }
                }
            }
        }
        std::sort(positions.begin(), positions.end());
        // 去掉重合的交点与开口路径的端点（端点上的交点不断开路径）。
        const gp_Pnt startPoint = pathPoint(segments, 0.0);
        const gp_Pnt endPoint = pathPoint(segments, count);
        std::vector<double> cuts;
        for (double position : positions) {
            if (result.closed && position >= count - 1.0e-12) {
                position = 0.0;
            }
            const gp_Pnt point = pathPoint(segments, position);
            if (!result.closed && (point.Distance(startPoint) <= tolerance * 10.0 || point.Distance(endPoint) <= tolerance * 10.0)) {
                continue;
            }
            bool duplicate = false;
            for (double existing : cuts) {
                duplicate = duplicate || std::abs(existing - position) <= 1.0e-12
                            || pathPoint(segments, existing).Distance(point) <= tolerance * 10.0;
            }
            if (!duplicate) {
                cuts.push_back(position);
            }
        }
        std::sort(cuts.begin(), cuts.end());
        result.cutCount = static_cast<int>(cuts.size());
        if (result.closed) {
            // 闭合路径至少要两个交点才能剪下一段。
            if (cuts.size() >= 2) {
                for (std::size_t index = 0; index < cuts.size(); ++index) {
                    const double from = cuts[index];
                    const double to = index + 1 < cuts.size() ? cuts[index + 1] : cuts.front() + count;
                    result.ranges.push_back({from, to});
                }
            } else {
                result.ranges.push_back({0.0, static_cast<double>(count)});
            }
        } else {
            double from = 0.0;
            for (double cut : cuts) {
                result.ranges.push_back({from, cut});
                from = cut;
            }
            result.ranges.push_back({from, static_cast<double>(count)});
        }
        for (const auto& range : result.ranges) {
            const bool whole = result.ranges.size() == 1;
            const TopoDS_Wire piece = whole ? wire : extractWire(segments, range[0], range[1]);
            if (piece.IsNull()) {
                result.error = QStringLiteral("路径分段失败。");
                result.pieces.clear();
                result.ranges.clear();
                return result;
            }
            result.pieces.push_back(whole ? path : makeResult(piece, ShapeKind::Path).shape);
        }
    } catch (const Standard_Failure& error) {
        result.pieces.clear();
        result.ranges.clear();
        result.error = QCoreApplication::translate("CGCS", "求交点失败：%1").arg(failureText(error));
    } catch (...) {
        result.pieces.clear();
        result.ranges.clear();
        result.error = QStringLiteral("求交点失败：几何内核异常。");
    }
    return result;
}

std::vector<Shape> joinPieces(const PathPieces& pieces, const std::vector<bool>& keep) {
    std::vector<Shape> result;
    const std::size_t count = pieces.ranges.size();
    if (count == 0 || keep.size() != count || !requireKind(pieces.path, ShapeKind::Path)) {
        return result;
    }
    if (std::all_of(keep.begin(), keep.end(), [](bool kept) { return kept; })) {
        result.push_back(pieces.path);
        return result;
    }
    try {
        const std::vector<PathSegment> segments = pathSegments(pathWire(pieces.path));
        const double edgeCount = static_cast<double>(segments.size());
        // 相邻保留段合成一段；闭合路径末尾一段与开头一段首尾相接。
        std::vector<std::array<double, 2>> runs;
        for (std::size_t index = 0; index < count; ++index) {
            if (!keep[index]) {
                continue;
            }
            if (index > 0 && keep[index - 1] && !runs.empty()) {
                runs.back()[1] = pieces.ranges[index][1];
            } else {
                runs.push_back(pieces.ranges[index]);
            }
        }
        if (pieces.closed && runs.size() >= 2 && keep.front() && keep.back()) {
            runs.front() = {runs.back()[0], runs.front()[1] + edgeCount};
            runs.pop_back();
        }
        for (const auto& run : runs) {
            const TopoDS_Wire wire = extractWire(segments, run[0], run[1]);
            if (!wire.IsNull()) {
                result.push_back(makeResult(wire, ShapeKind::Path).shape);
            }
        }
    } catch (...) {
        result.clear();
    }
    return result;
}

// —— 面域：路径围成的闭合环 → 平面轮廓 ——

namespace {

// 一个路径对象：沿前进方向从 startNode 走到 endNode（闭合路径两端为同一个独占的节点）。
struct RegionCurve {
    int source = -1;
    std::vector<PathSegment> segments;
    std::vector<gp_Pnt> samples;  // 前进方向的折线，含两端
    int startNode = -1;
    int endNode = -1;
    bool closed = false;
};

struct RegionNode {
    gp_Pnt point;
    double gap = 0.0;  // 归到本节点的各端点离 point 的最远距离
};

// 环上的一段：路径序号与走向。
struct LoopStep {
    int curve = -1;
    bool forward = true;
};

std::vector<gp_Pnt> sampleSegments(const std::vector<PathSegment>& segments, double deflection) {
    std::vector<gp_Pnt> points;
    for (const PathSegment& segment : segments) {
        GeomAdaptor_Curve adaptor(segment.curve, segment.first, segment.last);
        GCPnts_TangentialDeflection sample(adaptor, 5.0 * kPi / 180.0, deflection, 2);
        for (int index = 1; index <= sample.NbPoints(); ++index) {
            if (index > 1 || points.empty()) {
                points.push_back(sample.Value(index));
            }
        }
    }
    return points;
}

// 路径所在平面（右手系，原点任取平面上一点）；不共面或全部共线时返回 false。
bool fitRegionPlane(const std::vector<int>& curveIds, const std::vector<RegionCurve>& curves, double tolerance, gp_Ax3* frame) {
    BRep_Builder builder;
    TopoDS_Compound compound;
    builder.MakeCompound(compound);
    for (int id : curveIds) {
        for (const PathSegment& segment : curves[static_cast<std::size_t>(id)].segments) {
            builder.Add(compound, segment.edge);
        }
    }
    BRepLib_FindSurface finder(compound, tolerance, Standard_True);
    const Handle(Geom_Plane) plane = finder.Found() ? Handle(Geom_Plane)::DownCast(finder.Surface()) : Handle(Geom_Plane)();
    if (plane.IsNull()) {
        return false;
    }
    gp_Pln pln = plane->Pln();
    pln.Transform(finder.Location().Transformation());
    *frame = gp_Ax3(pln.Location(), pln.Axis().Direction());
    return true;
}

gp_XY planeCoordinates(const gp_Ax3& frame, const gp_Pnt& point) {
    const gp_Vec offset(frame.Location(), point);
    return gp_XY(offset.Dot(gp_Vec(frame.XDirection())), offset.Dot(gp_Vec(frame.YDirection())));
}

// 环在平面坐标中的有向面积（绕法向逆时针为正）。
double loopArea(const std::vector<LoopStep>& loop, const std::vector<RegionCurve>& curves, const gp_Ax3& frame) {
    std::vector<gp_XY> polygon;
    for (const LoopStep& step : loop) {
        const std::vector<gp_Pnt>& samples = curves[static_cast<std::size_t>(step.curve)].samples;
        for (std::size_t k = 0; k < samples.size(); ++k) {
            polygon.push_back(planeCoordinates(frame, samples[step.forward ? k : samples.size() - 1 - k]));
        }
    }
    double area = 0.0;
    for (std::size_t k = 0; k < polygon.size(); ++k) {
        const gp_XY& a = polygon[k];
        const gp_XY& b = polygon[(k + 1) % polygon.size()];
        area += a.X() * b.Y() - b.X() * a.Y();
    }
    return 0.5 * area;
}

// 由环建平面面域：同一节点上的端点共用一个顶点（容差盖住端点间的实际间隙），环须绕 frame 法向逆时针。
TopoDS_Face regionFace(const std::vector<LoopStep>& loop,
                       const std::vector<RegionCurve>& curves,
                       const std::vector<RegionNode>& nodes,
                       const gp_Ax3& frame) {
    BRep_Builder builder;
    const auto vertexAt = [&builder](const gp_Pnt& point, double gap) {
        TopoDS_Vertex vertex;
        builder.MakeVertex(vertex, point, std::max(Precision::Confusion(), 1.01 * gap));
        return vertex;
    };
    std::unordered_map<int, TopoDS_Vertex> nodeVertices;
    const auto nodeVertex = [&](int node) {
        auto it = nodeVertices.find(node);
        if (it == nodeVertices.end()) {
            const RegionNode& data = nodes[static_cast<std::size_t>(node)];
            it = nodeVertices.emplace(node, vertexAt(data.point, data.gap)).first;
        }
        return it->second;
    };
    BRepBuilderAPI_MakeWire wire;
    for (const LoopStep& step : loop) {
        const RegionCurve& curve = curves[static_cast<std::size_t>(step.curve)];
        std::vector<TopoDS_Edge> edges;
        TopoDS_Vertex previous = nodeVertex(curve.startNode);
        for (std::size_t k = 0; k < curve.segments.size(); ++k) {
            const PathSegment& segment = curve.segments[k];
            TopoDS_Vertex next;
            if (k + 1 == curve.segments.size()) {
                next = nodeVertex(curve.endNode);
            } else {
                const PathSegment& following = curve.segments[k + 1];
                const gp_Pnt end = segment.curve->Value(segment.last);
                next = vertexAt(end, end.Distance(following.curve->Value(following.first)));
            }
            BRepBuilderAPI_MakeEdge edge(segment.curve, previous, next, segment.first, segment.last);
            if (!edge.IsDone()) {
                return TopoDS_Face();
            }
            edges.push_back(edge.Edge());
            previous = next;
        }
        if (!step.forward) {
            std::reverse(edges.begin(), edges.end());
        }
        for (const TopoDS_Edge& edge : edges) {
            wire.Add(step.forward ? edge : TopoDS::Edge(edge.Reversed()));
            if (!wire.IsDone()) {
                return TopoDS_Face();
            }
        }
    }
    BRepBuilderAPI_MakeFace face(gp_Pln(frame), wire.Wire(), Standard_True);
    if (!face.IsDone() || !BRepCheck_Analyzer(face.Face()).IsValid()) {
        return TopoDS_Face();
    }
    return face.Face();
}

// 平面图中的有向边：沿路径 curve 正走（forward）或反走，from → to。
struct HalfEdge {
    int curve = -1;
    bool forward = true;
    int from = -1;
    int to = -1;
    double angle = 0.0;  // 离开 from 时切线的方向角
    double bend = 0.0;   // 切线相同的几条按第一段弦相对切线的偏角排开
};

// 一个连通的路径网（已去掉不在任何环上的路径）里被路径分隔出的有界区域：
// 各节点处的出边按方向角逆时针排好，沿每条有向边进入下一节点后取顺时针方向紧挨着的出边，
// 走出的每个闭合回路围住左侧一块区域；绕法向逆时针（面积为正）的是有界区域，顺时针的一个是外边界。
std::vector<std::vector<LoopStep>> boundedLoops(const std::vector<int>& curveIds,
                                                const std::vector<RegionCurve>& curves,
                                                std::size_t nodeCount,
                                                const gp_Ax3& frame,
                                                double minimumArea) {
    const gp_Vec xAxis(frame.XDirection());
    const gp_Vec yAxis(frame.YDirection());
    const auto angleOf = [&](const gp_Vec& vector) { return std::atan2(vector.Dot(yAxis), vector.Dot(xAxis)); };
    std::vector<HalfEdge> halfEdges;
    for (int id : curveIds) {
        const RegionCurve& curve = curves[static_cast<std::size_t>(id)];
        const std::vector<gp_Pnt>& samples = curve.samples;
        for (const bool forward : {true, false}) {
            const PathSegment& segment = forward ? curve.segments.front() : curve.segments.back();
            gp_Pnt point;
            gp_Vec tangent;
            segment.curve->D1(forward ? segment.first : segment.last, point, tangent);
            const gp_Vec chord = forward ? gp_Vec(samples[0], samples[1]) : gp_Vec(samples[samples.size() - 1], samples[samples.size() - 2]);
            if (!forward) {
                tangent.Reverse();
            }
            if (tangent.Magnitude() <= 1.0e-12) {
                tangent = chord;
            }
            HalfEdge half;
            half.curve = id;
            half.forward = forward;
            half.from = forward ? curve.startNode : curve.endNode;
            half.to = forward ? curve.endNode : curve.startNode;
            half.angle = angleOf(tangent);
            half.bend = std::remainder(angleOf(chord) - half.angle, 2.0 * kPi);
            halfEdges.push_back(half);
        }
    }
    // halfEdges[2i] 与 [2i+1] 互为反向。
    std::vector<std::vector<int>> outgoing(nodeCount);
    for (std::size_t id = 0; id < halfEdges.size(); ++id) {
        outgoing[static_cast<std::size_t>(halfEdges[id].from)].push_back(static_cast<int>(id));
    }
    std::vector<std::size_t> position(halfEdges.size(), 0);
    for (std::vector<int>& list : outgoing) {
        std::sort(list.begin(), list.end(), [&halfEdges](int a, int b) {
            const HalfEdge& first = halfEdges[static_cast<std::size_t>(a)];
            const HalfEdge& second = halfEdges[static_cast<std::size_t>(b)];
            if (std::abs(first.angle - second.angle) > 1.0e-9) {
                return first.angle < second.angle;
            }
            return first.bend < second.bend;
        });
        for (std::size_t index = 0; index < list.size(); ++index) {
            position[static_cast<std::size_t>(list[index])] = index;
        }
    }
    std::vector<std::vector<LoopStep>> loops;
    std::vector<bool> visited(halfEdges.size(), false);
    for (std::size_t start = 0; start < halfEdges.size(); ++start) {
        if (visited[start]) {
            continue;
        }
        std::vector<LoopStep> loop;
        std::size_t current = start;
        do {
            visited[current] = true;
            loop.push_back({halfEdges[current].curve, halfEdges[current].forward});
            const std::size_t twin = current ^ 1u;
            const std::vector<int>& around = outgoing[static_cast<std::size_t>(halfEdges[current].to)];
            current = static_cast<std::size_t>(around[(position[twin] + around.size() - 1) % around.size()]);
        } while (current != start && loop.size() <= halfEdges.size());
        if (current == start && loopArea(loop, curves, frame) > minimumArea) {
            loops.push_back(std::move(loop));
        }
    }
    return loops;
}

} // namespace

RegionResult makeRegions(const std::vector<Shape>& paths, const QVector3D& preferredNormal) {
    RegionResult result;
    try {
        Bnd_Box box;
        for (const Shape& path : paths) {
            if (requireKind(path, ShapeKind::Path)) {
                BRepBndLib::Add(occShape(path), box);
            }
        }
        if (box.IsVoid()) {
            result.error = QStringLiteral("没有选择路径（直线、圆弧、多段线、样条或圆）。");
            return result;
        }
        double x0 = 0.0;
        double y0 = 0.0;
        double z0 = 0.0;
        double x1 = 0.0;
        double y1 = 0.0;
        double z1 = 0.0;
        box.SetGap(0.0);
        box.Get(x0, y0, z0, x1, y1, z1);
        const double size = std::max(1.0e-9, std::sqrt((x1 - x0) * (x1 - x0) + (y1 - y0) * (y1 - y0) + (z1 - z0) * (z1 - z0)));
        // 端点重合的判断：浮点坐标画出的点精确相同，修剪算出的交点也只差舍入误差。
        const double tolerance = std::max(Precision::Confusion(), size * 1.0e-6);
        const double minimumArea = size * size * 1.0e-10;

        std::vector<RegionCurve> curves;
        std::vector<RegionNode> nodes;
        std::vector<int> sharedNodes;  // 开口路径的端点节点（闭合路径的节点独占，不与别的端点合并）
        const auto sharedNode = [&](const gp_Pnt& point) {
            for (int id : sharedNodes) {
                RegionNode& node = nodes[static_cast<std::size_t>(id)];
                const double distance = node.point.Distance(point);
                if (distance <= tolerance) {
                    node.gap = std::max(node.gap, distance);
                    return id;
                }
            }
            nodes.push_back({point, 0.0});
            sharedNodes.push_back(static_cast<int>(nodes.size()) - 1);
            return sharedNodes.back();
        };
        for (std::size_t index = 0; index < paths.size(); ++index) {
            if (!requireKind(paths[index], ShapeKind::Path)) {
                continue;
            }
            RegionCurve curve;
            curve.source = static_cast<int>(index);
            curve.segments = pathSegments(pathWire(paths[index]));
            if (curve.segments.empty()) {
                continue;
            }
            curve.samples = sampleSegments(curve.segments, size * 1.0e-4);
            if (curve.samples.size() < 2) {
                continue;
            }
            const gp_Pnt& start = curve.samples.front();
            const gp_Pnt& end = curve.samples.back();
            if (start.Distance(end) <= tolerance) {
                curve.closed = true;
                nodes.push_back({start, start.Distance(end)});
                curve.startNode = curve.endNode = static_cast<int>(nodes.size()) - 1;
            } else {
                curve.startNode = sharedNode(start);
                curve.endNode = sharedNode(end);
            }
            curves.push_back(std::move(curve));
        }

        // 不在任何环上的开口路径（悬挂的、或只连接两组环的）是桥，先去掉。
        std::vector<std::vector<int>> incident(nodes.size());
        for (std::size_t id = 0; id < curves.size(); ++id) {
            if (!curves[id].closed) {
                incident[static_cast<std::size_t>(curves[id].startNode)].push_back(static_cast<int>(id));
                incident[static_cast<std::size_t>(curves[id].endNode)].push_back(static_cast<int>(id));
            }
        }
        std::vector<int> discovered(nodes.size(), 0);
        std::vector<int> low(nodes.size(), 0);
        std::vector<bool> bridge(curves.size(), false);
        int timer = 0;
        std::function<void(int, int)> visit = [&](int node, int parentCurve) {
            discovered[static_cast<std::size_t>(node)] = low[static_cast<std::size_t>(node)] = ++timer;
            for (int id : incident[static_cast<std::size_t>(node)]) {
                if (id == parentCurve) {
                    continue;
                }
                const RegionCurve& curve = curves[static_cast<std::size_t>(id)];
                const int other = curve.startNode == node ? curve.endNode : curve.startNode;
                if (discovered[static_cast<std::size_t>(other)] == 0) {
                    visit(other, id);
                    low[static_cast<std::size_t>(node)] = std::min(low[static_cast<std::size_t>(node)], low[static_cast<std::size_t>(other)]);
                    if (low[static_cast<std::size_t>(other)] > discovered[static_cast<std::size_t>(node)]) {
                        bridge[static_cast<std::size_t>(id)] = true;
                    }
                } else {
                    low[static_cast<std::size_t>(node)] = std::min(low[static_cast<std::size_t>(node)], discovered[static_cast<std::size_t>(other)]);
                }
            }
        };
        for (std::size_t node = 0; node < nodes.size(); ++node) {
            if (discovered[node] == 0 && !incident[node].empty()) {
                visit(static_cast<int>(node), -1);
            }
        }

        // 余下的开口路径按连通分组；闭合路径各自一组。
        std::vector<int> parent(nodes.size());
        for (std::size_t node = 0; node < nodes.size(); ++node) {
            parent[node] = static_cast<int>(node);
        }
        const std::function<int(int)> root = [&](int node) {
            while (parent[static_cast<std::size_t>(node)] != node) {
                node = parent[static_cast<std::size_t>(node)] = parent[static_cast<std::size_t>(parent[static_cast<std::size_t>(node)])];
            }
            return node;
        };
        for (std::size_t id = 0; id < curves.size(); ++id) {
            if (!curves[id].closed && !bridge[id]) {
                parent[static_cast<std::size_t>(root(curves[id].startNode))] = root(curves[id].endNode);
            }
        }
        std::vector<std::vector<int>> groups;
        std::unordered_map<int, std::size_t> groupOfRoot;
        for (std::size_t id = 0; id < curves.size(); ++id) {
            if (curves[id].closed) {
                groups.push_back({static_cast<int>(id)});
            } else if (!bridge[id]) {
                const int key = root(curves[id].startNode);
                auto it = groupOfRoot.find(key);
                if (it == groupOfRoot.end()) {
                    it = groupOfRoot.emplace(key, groups.size()).first;
                    groups.emplace_back();
                }
                groups[it->second].push_back(static_cast<int>(id));
            }
        }

        gp_Dir reference(0.0, 0.0, 1.0);
        toDir(preferredNormal, &reference);
        for (const std::vector<int>& group : groups) {
            gp_Ax3 frame;
            if (!fitRegionPlane(group, curves, tolerance, &frame)) {
                ++result.rejected;
                continue;
            }
            std::vector<std::vector<LoopStep>> loops;
            if (curves[static_cast<std::size_t>(group.front())].closed) {
                std::vector<LoopStep> loop{{group.front(), true}};
                const double area = loopArea(loop, curves, frame);
                loop.front().forward = area > 0.0;
                if (std::abs(area) > minimumArea) {
                    loops.push_back(loop);
                }
            } else {
                loops = boundedLoops(group, curves, nodes.size(), frame, minimumArea);
            }
            if (loops.empty()) {
                ++result.rejected;  // 环的面积为零（如自交成 8 字的对称环）
                continue;
            }
            // 面域法向：与 preferredNormal 同侧；二者垂直时取法向最大分量为正的一侧。
            const gp_Dir normal = frame.Direction();
            double side = normal.Dot(reference);
            if (std::abs(side) <= 1.0e-6) {
                side = std::abs(normal.X()) >= std::abs(normal.Y()) && std::abs(normal.X()) >= std::abs(normal.Z()) ? normal.X()
                       : std::abs(normal.Y()) >= std::abs(normal.Z())                                            ? normal.Y()
                                                                                                                 : normal.Z();
            }
            for (const std::vector<LoopStep>& loop : loops) {
                TopoDS_Face face = regionFace(loop, curves, nodes, frame);
                if (face.IsNull() || faceArea(face) <= minimumArea) {
                    ++result.rejected;
                    continue;
                }
                if (side < 0.0) {
                    face.Reverse();
                }
                std::vector<int> sources;
                for (const LoopStep& step : loop) {
                    sources.push_back(curves[static_cast<std::size_t>(step.curve)].source);
                }
                std::sort(sources.begin(), sources.end());
                sources.erase(std::unique(sources.begin(), sources.end()), sources.end());
                result.regions.push_back(makeResult(face, ShapeKind::Profile).shape);
                result.sources.push_back(std::move(sources));
            }
        }
    } catch (const Standard_Failure& error) {
        result.regions.clear();
        result.sources.clear();
        result.error = QCoreApplication::translate("CGCS", "面域失败：%1").arg(failureText(error));
    } catch (...) {
        result.regions.clear();
        result.sources.clear();
        result.error = QStringLiteral("面域失败：几何内核异常。");
    }
    return result;
}

namespace {

Result transformedShape(const Shape& shape, const gp_Trsf& transform, const QString& operation) {
    if (shape.isNull()) {
        return failure(QCoreApplication::translate("CGCS", "没有可%1的对象。").arg(operation));
    }
    return guarded(operation, [&]() {
        TopoDS_Shape result = transformed(occShape(shape), transform);
        if (shape.kind() == ShapeKind::Solid) {
            result = orientSolids(result);
        }
        return makeResult(result, shape.kind(), shape.data().get(), transform);
    });
}

} // namespace

bool placementChange(const Shape& from, const Shape& to, std::array<double, 12>* affine) {
    if (!affine || from.isNull() || to.isNull() || from.data()->reference != to.data()->reference) {
        return false;
    }
    try {
        const gp_Trsf delta = to.data()->placement * from.data()->placement.Inverted();
        for (int row = 0; row < 3; ++row) {
            for (int col = 0; col < 4; ++col) {
                (*affine)[4 * row + col] = delta.Value(row + 1, col + 1);
            }
        }
        return true;
    } catch (const Standard_Failure&) {
        return false;
    }
}

Result translated(const Shape& shape, const QVector3D& delta) {
    gp_Trsf transform;
    transform.SetTranslation(toVec(delta));
    return transformedShape(shape, transform, QStringLiteral("移动"));
}

Result rotated(const Shape& shape, const QVector3D& origin, const QVector3D& axis, double angleDeg) {
    gp_Dir direction;
    if (!toDir(axis, &direction)) {
        return failure(QStringLiteral("旋转轴方向无效。"));
    }
    gp_Trsf transform;
    transform.SetRotation(gp_Ax1(toPnt(origin), direction), angleDeg * kPi / 180.0);
    return transformedShape(shape, transform, QStringLiteral("旋转"));
}

Result mirrored(const Shape& shape, const QVector3D& planePoint, const QVector3D& planeNormal) {
    gp_Dir normal;
    if (!toDir(planeNormal, &normal)) {
        return failure(QStringLiteral("镜像平面法向无效。"));
    }
    gp_Trsf transform;
    transform.SetMirror(gp_Ax2(toPnt(planePoint), normal));
    return transformedShape(shape, transform, QStringLiteral("镜像"));
}

Result scaled(const Shape& shape, const QVector3D& center, double factor) {
    if (!(factor > 0.0)) {
        return failure(QStringLiteral("缩放比例必须大于 0。"));
    }
    gp_Trsf transform;
    transform.SetScale(toPnt(center), factor);
    return transformedShape(shape, transform, QStringLiteral("缩放"));
}

Result transformedRigid(const Shape& shape, const std::array<double, 9>& r, const std::array<double, 3>& t) {
    return guarded(QStringLiteral("变换"), [&]() {
        gp_Trsf transform;
        // SetValues 对行列式为 -1 的正交阵给出负比例（镜像），先正交化再用。
        transform.SetValues(r[0], r[1], r[2], t[0], r[3], r[4], r[5], t[1], r[6], r[7], r[8], t[2]);
        return transformedShape(shape, transform, QStringLiteral("变换"));
    });
}

Properties properties(const Shape& shape) {
    Properties result;
    if (shape.isNull()) {
        return result;
    }
    try {
        const TopoDS_Shape& occ = occShape(shape);
        Bnd_Box box;
        BRepBndLib::Add(occ, box);
        if (!box.IsVoid()) {
            double x0 = 0.0;
            double y0 = 0.0;
            double z0 = 0.0;
            double x1 = 0.0;
            double y1 = 0.0;
            double z1 = 0.0;
            box.SetGap(0.0);
            box.Get(x0, y0, z0, x1, y1, z1);
            result.boundsMin = QVector3D(static_cast<float>(x0), static_cast<float>(y0), static_cast<float>(z0));
            result.boundsMax = QVector3D(static_cast<float>(x1), static_cast<float>(y1), static_cast<float>(z1));
        }
        GProp_GProps surfaceProps;
        BRepGProp::SurfaceProperties(occ, surfaceProps);
        result.area = std::abs(surfaceProps.Mass());
        if (shape.kind() == ShapeKind::Solid) {
            GProp_GProps volumeProps;
            BRepGProp::VolumeProperties(occ, volumeProps);
            result.volume = std::abs(volumeProps.Mass());
            result.centroid = toQ(volumeProps.CentreOfMass());
        } else if (shape.kind() == ShapeKind::Profile) {
            result.centroid = toQ(surfaceProps.CentreOfMass());
        } else {
            GProp_GProps lineProps;
            BRepGProp::LinearProperties(occ, lineProps);
            result.centroid = toQ(lineProps.CentreOfMass());
        }
        result.solidCount = countSubShapes(occ, TopAbs_SOLID);
        result.faceCount = countSubShapes(occ, TopAbs_FACE);
        result.edgeCount = countSubShapes(occ, TopAbs_EDGE);
        result.vertexCount = countSubShapes(occ, TopAbs_VERTEX);
    } catch (...) {
    }
    return result;
}

namespace {

Tessellation tessellateOnce(const Shape& shape, double relativeDeflection, double angularDeflectionDeg) {
    Tessellation result;
    try {
        const TopoDS_Shape& occ = occShape(shape);
        const double diagonal = boundingDiagonal(occ);
        const double linear = std::max(diagonal * std::clamp(relativeDeflection, 1.0e-5, 0.2), 1.0e-7);
        const double angular = std::clamp(angularDeflectionDeg, 1.0, 60.0) * kPi / 180.0;
        const double weldTolerance = std::max(diagonal * 1.0e-9, 1.0e-12);

        if (shape.kind() != ShapeKind::Path) {
            // 网格存放在共享的拓扑数据里；先清掉旧网格，保证按本次精度重划（含放粗）。
            BRepTools::Clean(occ, Standard_True);
            BRepMesh_IncrementalMesh mesher(occ, linear, Standard_False, angular, Standard_True);
            std::unordered_map<PointKey, int, PointKeyHash> vertexIndex;
            const auto addVertex = [&](const gp_Pnt& point) {
                const PointKey key = keyFor(point, weldTolerance);
                const auto it = vertexIndex.find(key);
                if (it != vertexIndex.end()) {
                    return it->second;
                }
                const int index = static_cast<int>(result.vertices.size());
                result.vertices.push_back(toQ(point));
                vertexIndex.emplace(key, index);
                return index;
            };
            int faceIndex = -1;
            for (TopExp_Explorer explorer(occ, TopAbs_FACE); explorer.More(); explorer.Next()) {
                const TopoDS_Face face = TopoDS::Face(explorer.Current());
                ++faceIndex;
                TopLoc_Location location;
                const Handle(Poly_Triangulation) triangulation = BRep_Tool::Triangulation(face, location);
                if (triangulation.IsNull()) {
                    continue;
                }
                const gp_Trsf transform = location.Transformation();
                const bool reversed = face.Orientation() == TopAbs_REVERSED;
                std::vector<int> nodeMap(static_cast<std::size_t>(triangulation->NbNodes()) + 1, -1);
                for (int node = 1; node <= triangulation->NbNodes(); ++node) {
                    nodeMap[static_cast<std::size_t>(node)] = addVertex(triangulation->Node(node).Transformed(transform));
                }
                for (int triangle = 1; triangle <= triangulation->NbTriangles(); ++triangle) {
                    int n1 = 0;
                    int n2 = 0;
                    int n3 = 0;
                    triangulation->Triangle(triangle).Get(n1, n2, n3);
                    const int i1 = nodeMap[static_cast<std::size_t>(n1)];
                    const int i2 = nodeMap[static_cast<std::size_t>(n2)];
                    const int i3 = nodeMap[static_cast<std::size_t>(n3)];
                    if (i1 == i2 || i2 == i3 || i3 == i1) {
                        continue;
                    }
                    result.faces.push_back(reversed ? std::array<int, 3>{i1, i3, i2} : std::array<int, 3>{i1, i2, i3});
                    result.faceGroups.push_back(faceIndex);
                }
            }
        }

        TopTools_IndexedDataMapOfShapeListOfShape edgeFaces;
        TopExp::MapShapesAndAncestors(occ, TopAbs_EDGE, TopAbs_FACE, edgeFaces);
        for (int index = 1; index <= edgeFaces.Extent(); ++index) {
            const TopoDS_Edge edge = TopoDS::Edge(edgeFaces.FindKey(index));
            const TopTools_ListOfShape& faces = edgeFaces.FindFromIndex(index);
            if (isSeamOrDegenerated(edge, &faces)) {
                continue;
            }
            BRepAdaptor_Curve curve(edge);
            GCPnts_TangentialDeflection points(curve, angular, linear, 2);
            std::vector<QVector3D> polyline;
            polyline.reserve(static_cast<std::size_t>(points.NbPoints()));
            for (int point = 1; point <= points.NbPoints(); ++point) {
                polyline.push_back(toQ(points.Value(point)));
            }
            if (polyline.size() >= 2) {
                result.edgePolylines.push_back(std::move(polyline));
            }
        }
    } catch (...) {
    }
    return result;
}

} // namespace

Tessellation tessellate(const Shape& shape,
                        double relativeDeflection,
                        double angularDeflectionDeg,
                        std::size_t maxTriangles) {
    if (shape.isNull()) {
        return {};
    }
    Tessellation result = tessellateOnce(shape, relativeDeflection, angularDeflectionDeg);
    for (int attempt = 0; maxTriangles > 0 && result.faces.size() > maxTriangles && attempt < 6; ++attempt) {
        // 曲面三角形数大致与弦高误差（及角度误差的平方）成反比：按超出比例放粗，
        // 不再每次成倍放粗，以免复杂形体一路粗化到 45° 的折线外形。
        const double factor = std::clamp(1.1 * static_cast<double>(result.faces.size()) / static_cast<double>(maxTriangles), 1.25, 4.0);
        relativeDeflection *= factor;
        angularDeflectionDeg = std::min(angularDeflectionDeg * std::sqrt(factor), 45.0);
        result = tessellateOnce(shape, relativeDeflection, angularDeflectionDeg);
    }
    return result;
}

std::vector<std::vector<QVector3D>> wireframe(const Shape& shape, double relativeDeflection) {
    std::vector<std::vector<QVector3D>> polylines;
    if (shape.isNull()) {
        return polylines;
    }
    try {
        const TopoDS_Shape& occ = occShape(shape);
        const double linear = std::max(boundingDiagonal(occ) * std::clamp(relativeDeflection, 1.0e-5, 0.2), 1.0e-7);
        const double angular = 15.0 * kPi / 180.0;
        TopTools_IndexedDataMapOfShapeListOfShape edgeFaces;
        TopExp::MapShapesAndAncestors(occ, TopAbs_EDGE, TopAbs_FACE, edgeFaces);
        for (int index = 1; index <= edgeFaces.Extent(); ++index) {
            const TopoDS_Edge edge = TopoDS::Edge(edgeFaces.FindKey(index));
            if (isSeamOrDegenerated(edge, &edgeFaces.FindFromIndex(index))) {
                continue;
            }
            BRepAdaptor_Curve curve(edge);
            GCPnts_TangentialDeflection points(curve, angular, linear, 2);
            std::vector<QVector3D> polyline;
            for (int point = 1; point <= points.NbPoints(); ++point) {
                polyline.push_back(toQ(points.Value(point)));
            }
            if (polyline.size() >= 2) {
                polylines.push_back(std::move(polyline));
            }
        }
    } catch (...) {
    }
    return polylines;
}

bool profilePlane(const Shape& profile, QVector3D* centroid, QVector3D* normal) {
    if (!requireKind(profile, ShapeKind::Profile) || centroid == nullptr || normal == nullptr) {
        return false;
    }
    try {
        gp_Dir direction;
        gp_Pnt center;
        if (!faceNormal(profileFace(profile), &direction, &center)) {
            return false;
        }
        *centroid = toQ(center);
        *normal = QVector3D(static_cast<float>(direction.X()), static_cast<float>(direction.Y()), static_cast<float>(direction.Z()));
        return true;
    } catch (...) {
        return false;
    }
}

bool planarFace(const Shape& shape, int faceIndex, PlanarFace* face) {
    if (shape.isNull() || face == nullptr || faceIndex < 0) {
        return false;
    }
    try {
        // 与 tessellateOnce 同样按 TopExp_Explorer 次序数面。
        int index = -1;
        for (TopExp_Explorer explorer(occShape(shape), TopAbs_FACE); explorer.More(); explorer.Next()) {
            if (++index != faceIndex) {
                continue;
            }
            const TopoDS_Face occFace = TopoDS::Face(explorer.Current());
            gp_Dir direction;
            gp_Pnt center;
            if (!faceNormal(occFace, &direction, &center)) {
                return false;
            }
            face->centroid = toQ(center);
            face->normal = QVector3D(static_cast<float>(direction.X()), static_cast<float>(direction.Y()), static_cast<float>(direction.Z()));
            face->lineDirections.clear();
            for (TopExp_Explorer edges(occFace, TopAbs_EDGE); edges.More(); edges.Next()) {
                const TopoDS_Edge edge = TopoDS::Edge(edges.Current());
                if (BRep_Tool::Degenerated(edge)) {
                    continue;
                }
                BRepAdaptor_Curve curve(edge);
                if (curve.GetType() != GeomAbs_Line) {
                    continue;
                }
                const gp_Dir line = curve.Line().Direction();
                face->lineDirections.push_back(
                    QVector3D(static_cast<float>(line.X()), static_cast<float>(line.Y()), static_cast<float>(line.Z())));
            }
            return true;
        }
    } catch (...) {
    }
    return false;
}

std::vector<Anchor> extractAnchors(const Shape& shape, const AnchorOptions& options) {
    std::vector<Anchor> anchors;
    if (shape.isNull()) {
        return anchors;
    }
    try {
        const TopoDS_Shape& occ = occShape(shape);
        const double diagonal = boundingDiagonal(occ);
        const double tolerance = std::max(diagonal * 1.0e-6, 1.0e-10);
        std::vector<gp_Pnt> accepted;
        const auto addAnchor = [&](const gp_Pnt& point, const QString& name) {
            for (const gp_Pnt& existing : accepted) {
                if (existing.Distance(point) <= tolerance) {
                    return;
                }
            }
            accepted.push_back(point);
            anchors.push_back({name, toQ(point)});
        };

        if (options.vertices) {
            TopTools_IndexedMapOfShape vertices;
            TopExp::MapShapes(occ, TopAbs_VERTEX, vertices);
            for (int index = 1; index <= vertices.Extent(); ++index) {
                addAnchor(BRep_Tool::Pnt(TopoDS::Vertex(vertices(index))), QStringLiteral("V%1").arg(index));
            }
        }

        TopTools_IndexedDataMapOfShapeListOfShape edgeFaces;
        TopExp::MapShapesAndAncestors(occ, TopAbs_EDGE, TopAbs_FACE, edgeFaces);
        int circleCount = 0;
        for (int index = 1; index <= edgeFaces.Extent(); ++index) {
            const TopoDS_Edge edge = TopoDS::Edge(edgeFaces.FindKey(index));
            const TopTools_ListOfShape& faces = edgeFaces.FindFromIndex(index);
            if (isSeamOrDegenerated(edge, &faces)) {
                continue;
            }
            BRepAdaptor_Curve curve(edge);
            const bool straight = curve.GetType() == GeomAbs_Line;
            if (options.circleCenters && curve.GetType() == GeomAbs_Circle) {
                addAnchor(curve.Circle().Location(), QStringLiteral("O%1").arg(++circleCount));
            }
            const int divisions = std::max(1, straight ? options.straightEdgeDivisions : options.curvedEdgeDivisions);
            if (!options.edgePoints || divisions <= 1) {
                continue;
            }
            const bool closed = BRep_Tool::IsClosed(edge);
            GCPnts_UniformAbscissa sampler(curve, divisions + 1, curve.FirstParameter(), curve.LastParameter());
            if (!sampler.IsDone()) {
                continue;
            }
            const int first = closed ? 1 : 2;
            const int last = closed ? sampler.NbPoints() - 1 : sampler.NbPoints() - 1;
            for (int point = first; point <= last; ++point) {
                addAnchor(curve.Value(sampler.Parameter(point)), QStringLiteral("E%1-%2").arg(index).arg(point));
            }
        }

        int faceIndex = 0;
        int gridIndex = 0;
        for (TopExp_Explorer explorer(occ, TopAbs_FACE); explorer.More(); explorer.Next()) {
            const TopoDS_Face face = TopoDS::Face(explorer.Current());
            ++faceIndex;
            BRepAdaptor_Surface surface(face);
            if (surface.GetType() == GeomAbs_Plane) {
                if (options.planarFaceCenters) {
                    GProp_GProps props;
                    BRepGProp::SurfaceProperties(face, props);
                    addAnchor(props.CentreOfMass(), QStringLiteral("F%1").arg(faceIndex));
                }
                continue;
            }
            if (options.surfaceGridMode == 0) {
                continue;
            }
            bool hasRealEdge = false;
            for (TopExp_Explorer edges(face, TopAbs_EDGE); edges.More() && !hasRealEdge; edges.Next()) {
                const TopoDS_Edge edge = TopoDS::Edge(edges.Current());
                hasRealEdge = !BRep_Tool::Degenerated(edge) && !BRep_Tool::IsClosed(edge, face);
            }
            if (options.surfaceGridMode == 1 && hasRealEdge) {
                continue;
            }
            double u0 = 0.0;
            double u1 = 0.0;
            double v0 = 0.0;
            double v1 = 0.0;
            BRepTools::UVBounds(face, u0, u1, v0, v1);
            const int nu = std::max(2, options.surfaceGridU);
            const int nv = std::max(1, options.surfaceGridV);
            const bool uClosed = surface.IsUPeriodic() || surface.IsUClosed();
            const bool vClosed = surface.IsVPeriodic() || surface.IsVClosed();
            const BRepTopAdaptor_FClass2d classifier(face, 1.0e-7);
            for (int i = 0; i < (uClosed ? nu : nu + 1); ++i) {
                const double u = u0 + (u1 - u0) * static_cast<double>(i) / static_cast<double>(nu);
                for (int j = 0; j < (vClosed ? nv : nv + 1); ++j) {
                    const double v = v0 + (v1 - v0) * static_cast<double>(j) / static_cast<double>(nv);
                    if (hasRealEdge) {
                        const TopAbs_State state = classifier.Perform(gp_Pnt2d(u, v));
                        if (state != TopAbs_IN && state != TopAbs_ON) {
                            continue;
                        }
                    }
                    addAnchor(surface.Value(u, v), QStringLiteral("S%1").arg(++gridIndex));
                }
            }
        }

        if (options.centroid && shape.kind() == ShapeKind::Solid) {
            GProp_GProps props;
            BRepGProp::VolumeProperties(occ, props);
            addAnchor(props.CentreOfMass(), QStringLiteral("C"));
        }
    } catch (...) {
    }
    return anchors;
}

QByteArray serializeShape(const Shape& shape) {
    if (shape.isNull()) {
        return {};
    }
    try {
        std::ostringstream stream;
        BRepTools::Write(occShape(shape), stream, Standard_False, Standard_False, TopTools_FormatVersion_CURRENT);
        return QByteArray::fromStdString(stream.str());
    } catch (...) {
        return {};
    }
}

Result deserializeShape(const QByteArray& data, ShapeKind kind) {
    if (data.isEmpty() || kind == ShapeKind::Empty) {
        return failure(QStringLiteral("几何数据为空。"));
    }
    return guarded(QStringLiteral("读取几何"), [&]() {
        std::istringstream stream(data.toStdString());
        TopoDS_Shape shape;
        BRep_Builder builder;
        BRepTools::Read(shape, stream, builder);
        return makeResult(shape, kind);
    });
}

QString topologySignature(const Shape& shape) {
    if (shape.isNull()) {
        return {};
    }
    try {
        const TopoDS_Shape& occ = occShape(shape);
        TopTools_IndexedMapOfShape faces;
        TopExp::MapShapes(occ, TopAbs_FACE, faces);
        QString surfaces;
        for (int index = 1; index <= faces.Extent(); ++index) {
            surfaces += QChar(QLatin1Char('A' + static_cast<int>(BRepAdaptor_Surface(TopoDS::Face(faces(index))).GetType())));
        }
        TopTools_IndexedMapOfShape edges;
        TopExp::MapShapes(occ, TopAbs_EDGE, edges);
        QString curves;
        for (int index = 1; index <= edges.Extent(); ++index) {
            const TopoDS_Edge edge = TopoDS::Edge(edges(index));
            curves += BRep_Tool::Degenerated(edge) ? QChar(QLatin1Char('-'))
                                                   : QChar(QLatin1Char('a' + static_cast<int>(BRepAdaptor_Curve(edge).GetType())));
        }
        return QStringLiteral("V%1E%2F%3:%4:%5")
            .arg(countSubShapes(occ, TopAbs_VERTEX))
            .arg(edges.Extent())
            .arg(faces.Extent())
            .arg(surfaces, curves);
    } catch (...) {
        return {};
    }
}

PointAttachment attachPoint(const Shape& shape, const QVector3D& point, double* distance) {
    PointAttachment attachment;
    if (distance != nullptr) {
        *distance = 0.0;
    }
    if (shape.isNull()) {
        return attachment;
    }
    try {
        const TopoDS_Shape& occ = occShape(shape);
        BRepExtrema_DistShapeShape extrema(BRepBuilderAPI_MakeVertex(toPnt(point)).Vertex(), occ);
        if (!extrema.IsDone() || extrema.NbSolution() < 1) {
            return attachment;
        }
        if (distance != nullptr) {
            *distance = extrema.Value();
        }
        const TopoDS_Shape support = extrema.SupportOnShape2(1);
        switch (extrema.SupportTypeShape2(1)) {
        case BRepExtrema_IsVertex: {
            TopTools_IndexedMapOfShape vertices;
            TopExp::MapShapes(occ, TopAbs_VERTEX, vertices);
            attachment.index = vertices.FindIndex(support);
            attachment.type = attachment.index > 0 ? PointAttachment::Type::Vertex : PointAttachment::Type::None;
            break;
        }
        case BRepExtrema_IsOnEdge: {
            TopTools_IndexedMapOfShape edges;
            TopExp::MapShapes(occ, TopAbs_EDGE, edges);
            attachment.index = edges.FindIndex(support);
            if (attachment.index > 0) {
                double t = 0.0;
                extrema.ParOnEdgeS2(1, t);
                BRepAdaptor_Curve curve(TopoDS::Edge(support));
                const double span = curve.LastParameter() - curve.FirstParameter();
                attachment.type = PointAttachment::Type::Edge;
                attachment.u = std::abs(span) > 1.0e-15 ? (t - curve.FirstParameter()) / span : 0.0;
            }
            break;
        }
        case BRepExtrema_IsInFace: {
            TopTools_IndexedMapOfShape faces;
            TopExp::MapShapes(occ, TopAbs_FACE, faces);
            attachment.index = faces.FindIndex(support);
            if (attachment.index > 0) {
                double u = 0.0;
                double v = 0.0;
                extrema.ParOnFaceS2(1, u, v);
                double u0 = 0.0;
                double u1 = 0.0;
                double v0 = 0.0;
                double v1 = 0.0;
                BRepTools::UVBounds(TopoDS::Face(support), u0, u1, v0, v1);
                attachment.type = PointAttachment::Type::Face;
                attachment.u = std::abs(u1 - u0) > 1.0e-15 ? (u - u0) / (u1 - u0) : 0.0;
                attachment.v = std::abs(v1 - v0) > 1.0e-15 ? (v - v0) / (v1 - v0) : 0.0;
            }
            break;
        }
        }
    } catch (...) {
        attachment = PointAttachment{};
    }
    return attachment;
}

bool evaluateAttachment(const Shape& shape, const PointAttachment& attachment, QVector3D* point) {
    if (shape.isNull() || point == nullptr || attachment.type == PointAttachment::Type::None || attachment.index <= 0) {
        return false;
    }
    try {
        const TopoDS_Shape& occ = occShape(shape);
        const TopAbs_ShapeEnum type = attachment.type == PointAttachment::Type::Vertex ? TopAbs_VERTEX
                                      : attachment.type == PointAttachment::Type::Edge ? TopAbs_EDGE
                                                                                       : TopAbs_FACE;
        TopTools_IndexedMapOfShape map;
        TopExp::MapShapes(occ, type, map);
        if (attachment.index > map.Extent()) {
            return false;
        }
        const TopoDS_Shape& sub = map(attachment.index);
        if (type == TopAbs_VERTEX) {
            *point = toQ(BRep_Tool::Pnt(TopoDS::Vertex(sub)));
        } else if (type == TopAbs_EDGE) {
            BRepAdaptor_Curve curve(TopoDS::Edge(sub));
            *point = toQ(curve.Value(curve.FirstParameter() + attachment.u * (curve.LastParameter() - curve.FirstParameter())));
        } else {
            const TopoDS_Face face = TopoDS::Face(sub);
            double u0 = 0.0;
            double u1 = 0.0;
            double v0 = 0.0;
            double v1 = 0.0;
            BRepTools::UVBounds(face, u0, u1, v0, v1);
            *point = toQ(BRepAdaptor_Surface(face).Value(u0 + attachment.u * (u1 - u0), v0 + attachment.v * (v1 - v0)));
        }
        return std::isfinite(point->x()) && std::isfinite(point->y()) && std::isfinite(point->z());
    } catch (...) {
        return false;
    }
}

bool closestPoint(const Shape& shape, const QVector3D& point, QVector3D* result, double* distance) {
    if (shape.isNull() || result == nullptr) {
        return false;
    }
    try {
        BRepExtrema_DistShapeShape extrema(BRepBuilderAPI_MakeVertex(toPnt(point)).Vertex(), occShape(shape));
        if (!extrema.IsDone() || extrema.NbSolution() < 1) {
            return false;
        }
        *result = toQ(extrema.PointOnShape2(1));
        if (distance != nullptr) {
            *distance = extrema.Value();
        }
        return true;
    } catch (...) {
        return false;
    }
}

bool containsPoint(const Shape& solid, const QVector3D& point, double tolerance) {
    if (solid.isNull() || solid.kind() != ShapeKind::Solid) {
        return false;
    }
    try {
        BRepClass3d_SolidClassifier classifier(occShape(solid), toPnt(point), std::max(tolerance, Precision::Confusion()));
        const TopAbs_State state = classifier.State();
        return state == TopAbs_IN || state == TopAbs_ON;
    } catch (...) {
        return false;
    }
}

bool pathEnds(const Shape& path, QVector3D* start, QVector3D* end) {
    if (path.isNull() || path.kind() != ShapeKind::Path || start == nullptr || end == nullptr) {
        return false;
    }
    try {
        // 每条棱边的两个端点各记一次（闭合棱边的同一顶点记两次）；只出现一次的顶点是路径端点。
        TopTools_IndexedMapOfShape vertices;
        std::vector<int> uses;
        std::vector<TopoDS_Vertex> order;
        for (TopExp_Explorer explorer(occShape(path), TopAbs_EDGE); explorer.More(); explorer.Next()) {
            const TopoDS_Edge& edge = TopoDS::Edge(explorer.Current());
            if (BRep_Tool::Degenerated(edge)) {
                continue;
            }
            TopoDS_Vertex first;
            TopoDS_Vertex last;
            TopExp::Vertices(edge, first, last);
            for (const TopoDS_Vertex& vertex : {first, last}) {
                if (vertex.IsNull()) {
                    return false;
                }
                const int index = vertices.Add(vertex);
                if (index > static_cast<int>(uses.size())) {
                    uses.push_back(0);
                    order.push_back(vertex);
                }
                ++uses[static_cast<std::size_t>(index - 1)];
            }
        }
        std::vector<QVector3D> ends;
        for (std::size_t index = 0; index < uses.size(); ++index) {
            if (uses[index] == 1) {
                ends.push_back(toQ(BRep_Tool::Pnt(order[index])));
            } else if (uses[index] > 2) {
                return false;
            }
        }
        if (ends.size() != 2) {
            return false;
        }
        *start = ends[0];
        *end = ends[1];
        return true;
    } catch (...) {
        return false;
    }
}

#endif

} // namespace gt::modelling::solid
