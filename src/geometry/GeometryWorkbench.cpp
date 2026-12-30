#include "ui/UiLanguage.h"
#include <QCoreApplication>
#include "geometry/GeometryWorkbench.h"
#include "modelling/TurnedSection.h"

#include <QAbstractItemView>
#include <QApplication>
#include <QCheckBox>
#include <QDialog>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QFrame>
#include <QGridLayout>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QInputDialog>
#include <QJsonArray>
#include <QJsonObject>
#include <QKeyEvent>
#include <QKeySequence>
#include <QMatrix4x4>
#include <QLabel>
#include <QLineEdit>
#include <QMap>
#include <QMenu>
#include <QMessageBox>
#include <QPlainTextEdit>
#include <QPolygonF>
#include <QPushButton>
#include <QRegularExpression>
#include <QSettings>
#include <QShortcut>
#include <QSpinBox>
#include <QSplitter>
#include <QTextBlock>
#include <QTextCursor>
#include <QTextDocument>
#include <QTime>
#include <QToolButton>
#include <QAbstractTextDocumentLayout>
#include <QTextLayout>
#include <QVBoxLayout>
#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>

#include "ai/SolidModelingAiTools.h"
#include "geometry/GeometryInteraction.h"
#include "rendering/MeshShading.h"
#include "ui/CgcsIcon.h"
#include "ui/UiHelpers.h"
#include "ui/UiScale.h"

namespace gt::geometry {

namespace solid = gt::modelling::solid;
namespace ix = gt::modelling::interaction;

namespace {

enum class ParamType {
    Length,
    Number,
    Angle,
    Integer,
    Bool,
    Choice,
    Point,
    Vector,
    Object,
    Objects,
    PointList
};

// 对象参数可接受的对象类型（位掩码）。
constexpr int kSolidMask = 1;
constexpr int kProfileMask = 2;
constexpr int kPathMask = 4;
constexpr int kAnyMask = kSolidMask | kProfileMask | kPathMask;

struct ParamSpec {
    QString key;
    QString label;
    ParamType type = ParamType::Length;
    QVariant defaultValue;
    double minimum = -1.0e6;
    double maximum = 1.0e6;
    QStringList choices;
    int objectMask = kAnyMask;
};

struct CommandSpec {
    QString key;
    QString title;
    QString group;
    QStringList aliases;
    QString hint;
    std::vector<ParamSpec> params;
};

ParamSpec length(const QString& key, const QString& label, double value, double minimum = 0.0) {
    return ParamSpec{key, label, ParamType::Length, value, minimum, 1.0e6, {}, kAnyMask};
}
ParamSpec number(const QString& key, const QString& label, double value, double minimum, double maximum) {
    return ParamSpec{key, label, ParamType::Number, value, minimum, maximum, {}, kAnyMask};
}
ParamSpec angle(const QString& key, const QString& label, double value, double minimum = -360.0, double maximum = 360.0) {
    return ParamSpec{key, label, ParamType::Angle, value, minimum, maximum, {}, kAnyMask};
}
ParamSpec integer(const QString& key, const QString& label, int value, int minimum, int maximum) {
    return ParamSpec{key, label, ParamType::Integer, value, static_cast<double>(minimum), static_cast<double>(maximum), {}, kAnyMask};
}
ParamSpec boolean(const QString& key, const QString& label, bool value) {
    return ParamSpec{key, label, ParamType::Bool, value, 0.0, 1.0, {}, kAnyMask};
}
ParamSpec choice(const QString& key, const QString& label, const QStringList& choices, int value = 0) {
    return ParamSpec{key, label, ParamType::Choice, value, 0.0, 0.0, choices, kAnyMask};
}
ParamSpec point(const QString& key, const QString& label, const QVector3D& value = QVector3D(0.0f, 0.0f, 0.0f)) {
    return ParamSpec{key, label, ParamType::Point, QVariant::fromValue(value), -1.0e6, 1.0e6, {}, kAnyMask};
}
ParamSpec vector(const QString& key, const QString& label, const QVector3D& value) {
    return ParamSpec{key, label, ParamType::Vector, QVariant::fromValue(value), -1.0e6, 1.0e6, {}, kAnyMask};
}
ParamSpec object(const QString& key, const QString& label, int mask) {
    return ParamSpec{key, label, ParamType::Object, QVariant(), 0.0, 0.0, {}, mask};
}
ParamSpec objects(const QString& key, const QString& label, int mask) {
    return ParamSpec{key, label, ParamType::Objects, QVariant(), 0.0, 0.0, {}, mask};
}
ParamSpec pointList(const QString& key, const QString& label, const QString& text) {
    return ParamSpec{key, label, ParamType::PointList, text, 0.0, 0.0, {}, kAnyMask};
}

const QVector3D kUp(0.0f, 0.0f, 1.0f);
const QString kSolidGroup = QStringLiteral("基本实体");
const QString kProfileGroup = QStringLiteral("二维轮廓");
const QString kPathGroup = QStringLiteral("路径");
const QString kCreateGroup = QStringLiteral("由轮廓生成");
const QString kBooleanGroup = QStringLiteral("布尔运算");
const QString kModifyGroup = QStringLiteral("修改");

const std::vector<CommandSpec>& commandSpecs() {
    static const std::vector<CommandSpec> specs = {
        // —— 基本实体 ——
        {QStringLiteral("box"), QStringLiteral("长方体"), kSolidGroup, {QStringLiteral("BOX")},
         QStringLiteral("基点为底面中心，沿轴向拉高。"),
         {point(QStringLiteral("base"), QStringLiteral("基点")), vector(QStringLiteral("axis"), QStringLiteral("轴向"), kUp),
          length(QStringLiteral("lx"), QStringLiteral("长 X"), 2.0), length(QStringLiteral("ly"), QStringLiteral("宽 Y"), 1.0),
          length(QStringLiteral("h"), QStringLiteral("高"), 1.0)}},
        {QStringLiteral("cylinder"), QStringLiteral("圆柱"), kSolidGroup, {QStringLiteral("CYL"), QStringLiteral("CYLINDER")},
         QStringLiteral("基点为底面圆心。"),
         {point(QStringLiteral("base"), QStringLiteral("基点")), vector(QStringLiteral("axis"), QStringLiteral("轴向"), kUp),
          length(QStringLiteral("r"), QStringLiteral("半径"), 0.5), length(QStringLiteral("h"), QStringLiteral("高度"), 2.0)}},
        {QStringLiteral("cone"), QStringLiteral("圆锥/圆台"), kSolidGroup, {QStringLiteral("CONE")},
         QStringLiteral("顶面半径为 0 时为圆锥。"),
         {point(QStringLiteral("base"), QStringLiteral("基点")), vector(QStringLiteral("axis"), QStringLiteral("轴向"), kUp),
          length(QStringLiteral("r1"), QStringLiteral("底面半径"), 1.0), length(QStringLiteral("r2"), QStringLiteral("顶面半径"), 0.0),
          length(QStringLiteral("h"), QStringLiteral("高度"), 2.0)}},
        {QStringLiteral("sphere"), QStringLiteral("球体"), kSolidGroup, {QStringLiteral("SPH"), QStringLiteral("SPHERE")},
         QStringLiteral("基点为球心。"),
         {point(QStringLiteral("base"), QStringLiteral("球心")), length(QStringLiteral("r"), QStringLiteral("半径"), 1.0)}},
        {QStringLiteral("torus"), QStringLiteral("圆环体"), kSolidGroup, {QStringLiteral("TOR"), QStringLiteral("TORUS")},
         QStringLiteral("基点为环心，轴向为圆环的对称轴。"),
         {point(QStringLiteral("base"), QStringLiteral("环心")), vector(QStringLiteral("axis"), QStringLiteral("轴向"), kUp),
          length(QStringLiteral("R"), QStringLiteral("主半径"), 2.0), length(QStringLiteral("r"), QStringLiteral("管半径"), 0.4)}},
        {QStringLiteral("wedge"), QStringLiteral("楔体"), kSolidGroup, {QStringLiteral("WE"), QStringLiteral("WEDGE")},
         QStringLiteral("底面中心为基点；-X 端竖直，向 +X 端斜降。"),
         {point(QStringLiteral("base"), QStringLiteral("基点")), vector(QStringLiteral("axis"), QStringLiteral("轴向"), kUp),
          length(QStringLiteral("lx"), QStringLiteral("长 X"), 2.0), length(QStringLiteral("ly"), QStringLiteral("宽 Y"), 1.0),
          length(QStringLiteral("h"), QStringLiteral("高"), 1.0)}},
        {QStringLiteral("pyramid"), QStringLiteral("棱锥/棱台"), kSolidGroup, {QStringLiteral("PYR"), QStringLiteral("PYRAMID")},
         QStringLiteral("顶面外接半径为 0 时为棱锥。"),
         {point(QStringLiteral("base"), QStringLiteral("基点")), vector(QStringLiteral("axis"), QStringLiteral("轴向"), kUp),
          integer(QStringLiteral("n"), QStringLiteral("边数"), 4, 3, 64),
          length(QStringLiteral("r1"), QStringLiteral("底面外接半径"), 1.0), length(QStringLiteral("r2"), QStringLiteral("顶面外接半径"), 0.0),
          length(QStringLiteral("h"), QStringLiteral("高度"), 1.5)}},
        {QStringLiteral("tube"), QStringLiteral("圆管"), kSolidGroup, {QStringLiteral("TUBE"), QStringLiteral("PIPE")},
         QStringLiteral("空心圆柱，基点为底面圆心。"),
         {point(QStringLiteral("base"), QStringLiteral("基点")), vector(QStringLiteral("axis"), QStringLiteral("轴向"), kUp),
          length(QStringLiteral("ro"), QStringLiteral("外半径"), 0.5), length(QStringLiteral("ri"), QStringLiteral("内半径"), 0.4),
          length(QStringLiteral("h"), QStringLiteral("高度"), 2.0)}},
        {QStringLiteral("ellipsoid"), QStringLiteral("椭球"), kSolidGroup, {QStringLiteral("ELLIPSOID")},
         QStringLiteral("基点为中心；a/b/c 沿局部 X/Y/轴向。"),
         {point(QStringLiteral("base"), QStringLiteral("中心")), vector(QStringLiteral("axis"), QStringLiteral("轴向"), kUp),
          length(QStringLiteral("a"), QStringLiteral("半轴 a"), 1.5), length(QStringLiteral("b"), QStringLiteral("半轴 b"), 1.0),
          length(QStringLiteral("c"), QStringLiteral("半轴 c"), 0.6)}},
        // —— 二维轮廓 ——
        {QStringLiteral("rect"), QStringLiteral("矩形"), kProfileGroup, {QStringLiteral("REC"), QStringLiteral("RECTANG")},
         QStringLiteral("中心为基点，位于法向所定平面内。"),
         {point(QStringLiteral("base"), QStringLiteral("中心")), vector(QStringLiteral("axis"), QStringLiteral("平面法向"), kUp),
          length(QStringLiteral("w"), QStringLiteral("宽"), 1.0), length(QStringLiteral("h"), QStringLiteral("高"), 0.5)}},
        {QStringLiteral("circle"), QStringLiteral("圆"), kProfileGroup, {QStringLiteral("C"), QStringLiteral("CIRCLE")},
         QString(),
         {point(QStringLiteral("base"), QStringLiteral("圆心")), vector(QStringLiteral("axis"), QStringLiteral("平面法向"), kUp),
          length(QStringLiteral("r"), QStringLiteral("半径"), 0.5)}},
        {QStringLiteral("ellipse"), QStringLiteral("椭圆"), kProfileGroup, {QStringLiteral("EL"), QStringLiteral("ELLIPSE")},
         QString(),
         {point(QStringLiteral("base"), QStringLiteral("中心")), vector(QStringLiteral("axis"), QStringLiteral("平面法向"), kUp),
          length(QStringLiteral("a"), QStringLiteral("半轴 a"), 1.0), length(QStringLiteral("b"), QStringLiteral("半轴 b"), 0.5)}},
        {QStringLiteral("polygon"), QStringLiteral("正多边形"), kProfileGroup, {QStringLiteral("POL"), QStringLiteral("POLYGON")},
         QString(),
         {point(QStringLiteral("base"), QStringLiteral("中心")), vector(QStringLiteral("axis"), QStringLiteral("平面法向"), kUp),
          integer(QStringLiteral("n"), QStringLiteral("边数"), 6, 3, 64), length(QStringLiteral("r"), QStringLiteral("外接圆半径"), 0.5)}},
        {QStringLiteral("annulus"), QStringLiteral("圆环面"), kProfileGroup, {QStringLiteral("DONUT"), QStringLiteral("DO")},
         QStringLiteral("带孔圆面，拉伸/扫掠得到圆管。"),
         {point(QStringLiteral("base"), QStringLiteral("圆心")), vector(QStringLiteral("axis"), QStringLiteral("平面法向"), kUp),
          length(QStringLiteral("ro"), QStringLiteral("外半径"), 0.5), length(QStringLiteral("ri"), QStringLiteral("内半径"), 0.4)}},
        {QStringLiteral("hollowrect"), QStringLiteral("矩形管截面"), kProfileGroup, {QStringLiteral("RHS")},
         QString(),
         {point(QStringLiteral("base"), QStringLiteral("中心")), vector(QStringLiteral("axis"), QStringLiteral("平面法向"), kUp),
          length(QStringLiteral("w"), QStringLiteral("宽"), 0.4), length(QStringLiteral("h"), QStringLiteral("高"), 0.3),
          length(QStringLiteral("t"), QStringLiteral("壁厚"), 0.02)}},
        {QStringLiteral("isection"), QStringLiteral("工字形截面"), kProfileGroup, {QStringLiteral("ISEC"), QStringLiteral("IBEAM")},
         QString(),
         {point(QStringLiteral("base"), QStringLiteral("中心")), vector(QStringLiteral("axis"), QStringLiteral("平面法向"), kUp),
          length(QStringLiteral("d"), QStringLiteral("截面高"), 0.4), length(QStringLiteral("b"), QStringLiteral("翼缘宽"), 0.2),
          length(QStringLiteral("tw"), QStringLiteral("腹板厚"), 0.01), length(QStringLiteral("tf"), QStringLiteral("翼缘厚"), 0.016)}},
        {QStringLiteral("pline"), QStringLiteral("多段线轮廓"), kProfileGroup, {QStringLiteral("PL"), QStringLiteral("PLINE")},
         QStringLiteral("按顺序给出顶点（自动闭合），各点须共面。每行一个点：x, y, z"),
         {pointList(QStringLiteral("points"), QStringLiteral("顶点"), QStringLiteral("0, 0, 0\n2, 0, 0\n2, 1, 0\n1, 1.6, 0\n0, 1, 0"))}},
        {QStringLiteral("region"), QStringLiteral("面域"), kProfileGroup, {QStringLiteral("REG"), QStringLiteral("REGION")},
         QStringLiteral("把首尾相连围成闭合区域的路径（直线、圆弧、多段线、样条、圆）转成平面轮廓，每个闭合环一个面域；\n面域可用并集/差集/交集组合（如差集挖孔），再拉伸、旋转或扫掠。"),
         {objects(QStringLiteral("paths"), QStringLiteral("路径"), kPathMask), boolean(QStringLiteral("delete"), QStringLiteral("删除源路径"), true)}},
        // —— 路径 ——
        {QStringLiteral("line"), QStringLiteral("直线"), kPathGroup, {QStringLiteral("L"), QStringLiteral("LINE")},
         QString(),
         {point(QStringLiteral("p1"), QStringLiteral("起点")), point(QStringLiteral("p2"), QStringLiteral("终点"), QVector3D(0.0f, 0.0f, 3.0f))}},
        {QStringLiteral("polypath"), QStringLiteral("多段线路径"), kPathGroup, {QStringLiteral("3DPOLY"), QStringLiteral("3P")},
         QStringLiteral("每行一个点：x, y, z"),
         {pointList(QStringLiteral("points"), QStringLiteral("顶点"), QStringLiteral("0, 0, 0\n3, 0, 0\n3, 2, 0\n3, 2, 2")),
          boolean(QStringLiteral("closed"), QStringLiteral("闭合"), false)}},
        {QStringLiteral("arc"), QStringLiteral("三点圆弧"), kPathGroup, {QStringLiteral("A"), QStringLiteral("ARC")},
         QString(),
         {point(QStringLiteral("p1"), QStringLiteral("起点"), QVector3D(2.0f, 0.0f, 0.0f)),
          point(QStringLiteral("p2"), QStringLiteral("弧上一点"), QVector3D(0.0f, 2.0f, 0.0f)),
          point(QStringLiteral("p3"), QStringLiteral("终点"), QVector3D(-2.0f, 0.0f, 0.0f))}},
        {QStringLiteral("circlepath"), QStringLiteral("圆路径"), kPathGroup, {QStringLiteral("CP")},
         QStringLiteral("闭合圆，可作扫掠路径。"),
         {point(QStringLiteral("base"), QStringLiteral("圆心")), vector(QStringLiteral("axis"), QStringLiteral("平面法向"), kUp),
          length(QStringLiteral("r"), QStringLiteral("半径"), 2.0)}},
        {QStringLiteral("helix"), QStringLiteral("螺旋线"), kPathGroup, {QStringLiteral("HELIX")},
         QStringLiteral("绕轴向上升；扫掠螺旋线时建议勾选 Frenet。"),
         {point(QStringLiteral("base"), QStringLiteral("底面中心")), vector(QStringLiteral("axis"), QStringLiteral("轴向"), kUp),
          length(QStringLiteral("r"), QStringLiteral("半径"), 1.0), length(QStringLiteral("pitch"), QStringLiteral("螺距"), 0.4),
          number(QStringLiteral("turns"), QStringLiteral("圈数"), 4.0, 0.05, 1000.0)}},
        {QStringLiteral("spline"), QStringLiteral("样条曲线"), kPathGroup, {QStringLiteral("SPL"), QStringLiteral("SPLINE")},
         QStringLiteral("光滑通过给定点。每行一个点：x, y, z"),
         {pointList(QStringLiteral("points"), QStringLiteral("通过点"), QStringLiteral("0, 0, 0\n2, 1, 1\n4, 0, 2\n6, -1, 2"))}},
        // —— 由轮廓生成 ——
        {QStringLiteral("extrude"), QStringLiteral("拉伸"), kCreateGroup, {QStringLiteral("EXT"), QStringLiteral("EXTRUDE")},
         QStringLiteral("把选中的二维轮廓拉成实体；正倾斜角向内收。"),
         {objects(QStringLiteral("profiles"), QStringLiteral("轮廓"), kProfileMask), length(QStringLiteral("h"), QStringLiteral("高度"), 2.0, -1.0e6),
          angle(QStringLiteral("taper"), QStringLiteral("倾斜角"), 0.0, -89.0, 89.0),
          choice(QStringLiteral("dirMode"), QStringLiteral("方向"), {QStringLiteral("轮廓法向"), QStringLiteral("自定义方向")}),
          vector(QStringLiteral("dir"), QStringLiteral("自定义方向"), kUp),
          boolean(QStringLiteral("delete"), QStringLiteral("删除源轮廓"), true)}},
        {QStringLiteral("revolve"), QStringLiteral("旋转"), kCreateGroup, {QStringLiteral("REV"), QStringLiteral("REVOLVE")},
         QStringLiteral("轮廓绕轴旋转成实体；轮廓不能跨越旋转轴。"),
         {objects(QStringLiteral("profiles"), QStringLiteral("轮廓"), kProfileMask),
          point(QStringLiteral("axisPoint"), QStringLiteral("轴上一点")), vector(QStringLiteral("axisDir"), QStringLiteral("轴方向"), kUp),
          angle(QStringLiteral("angle"), QStringLiteral("角度"), 360.0), boolean(QStringLiteral("delete"), QStringLiteral("删除源轮廓"), true)}},
        {QStringLiteral("sweep"), QStringLiteral("扫掠"), kCreateGroup, {QStringLiteral("SWEEP")},
         QStringLiteral("轮廓沿路径扫成实体；默认先把轮廓移到路径起点并垂直于路径。"),
         {object(QStringLiteral("profile"), QStringLiteral("轮廓"), kProfileMask), object(QStringLiteral("path"), QStringLiteral("路径"), kPathMask),
          boolean(QStringLiteral("align"), QStringLiteral("轮廓对齐到路径"), true),
          boolean(QStringLiteral("frenet"), QStringLiteral("Frenet 标架（螺旋线）"), false),
          boolean(QStringLiteral("delete"), QStringLiteral("删除源轮廓与路径"), true)}},
        {QStringLiteral("loft"), QStringLiteral("放样"), kCreateGroup, {QStringLiteral("LOFT")},
         QStringLiteral("按列表顺序连接各截面轮廓成实体。"),
         {objects(QStringLiteral("profiles"), QStringLiteral("截面（按列表顺序）"), kProfileMask),
          boolean(QStringLiteral("ruled"), QStringLiteral("直纹（分段直连）"), false),
          boolean(QStringLiteral("delete"), QStringLiteral("删除源轮廓"), true)}},
        // —— 布尔 ——
        // 实体与实体、共面的面域与面域之间运算。
        {QStringLiteral("union"), QStringLiteral("并集"), kBooleanGroup, {QStringLiteral("UNI"), QStringLiteral("UNION")},
         QStringLiteral("合并为一个实体；共面的面域合并为一个面域。"),
         {objects(QStringLiteral("solids"), QStringLiteral("实体或面域"), kSolidMask | kProfileMask)}},
        {QStringLiteral("subtract"), QStringLiteral("差集"), kBooleanGroup, {QStringLiteral("SU"), QStringLiteral("SUBTRACT")},
         QStringLiteral("从被减实体中减去其余实体；面域减去共面的面域（挖孔）。"),
         {object(QStringLiteral("base"), QStringLiteral("被减对象"), kSolidMask | kProfileMask),
          objects(QStringLiteral("tools"), QStringLiteral("减去的对象"), kSolidMask | kProfileMask)}},
        {QStringLiteral("intersect"), QStringLiteral("交集"), kBooleanGroup, {QStringLiteral("IN"), QStringLiteral("INTERSECT")},
         QStringLiteral("保留各实体（或共面面域）的公共部分。"),
         {objects(QStringLiteral("solids"), QStringLiteral("实体或面域"), kSolidMask | kProfileMask)}},
        // —— 修改 ——
        {QStringLiteral("move"), QStringLiteral("移动"), kModifyGroup, {QStringLiteral("M"), QStringLiteral("MOVE")},
         QString(),
         {objects(QStringLiteral("objects"), QStringLiteral("对象"), kAnyMask), vector(QStringLiteral("delta"), QStringLiteral("位移"), QVector3D(1.0f, 0.0f, 0.0f))}},
        {QStringLiteral("copy"), QStringLiteral("复制"), kModifyGroup, {QStringLiteral("CO"), QStringLiteral("COPY")},
         QString(),
         {objects(QStringLiteral("objects"), QStringLiteral("对象"), kAnyMask), vector(QStringLiteral("delta"), QStringLiteral("位移"), QVector3D(1.0f, 0.0f, 0.0f))}},
        {QStringLiteral("rotate"), QStringLiteral("旋转对象"), kModifyGroup, {QStringLiteral("RO"), QStringLiteral("ROTATE"), QStringLiteral("ROTATE3D")},
         QString(),
         {objects(QStringLiteral("objects"), QStringLiteral("对象"), kAnyMask), point(QStringLiteral("point"), QStringLiteral("轴上一点")),
          vector(QStringLiteral("axis"), QStringLiteral("轴方向"), kUp), angle(QStringLiteral("angle"), QStringLiteral("角度"), 90.0),
          boolean(QStringLiteral("copy"), QStringLiteral("保留原对象（复制）"), false)}},
        {QStringLiteral("mirror"), QStringLiteral("镜像"), kModifyGroup, {QStringLiteral("MI"), QStringLiteral("MIRROR"), QStringLiteral("MIRROR3D")},
         QString(),
         {objects(QStringLiteral("objects"), QStringLiteral("对象"), kAnyMask), point(QStringLiteral("point"), QStringLiteral("镜面上一点")),
          vector(QStringLiteral("normal"), QStringLiteral("镜面法向"), QVector3D(1.0f, 0.0f, 0.0f)),
          boolean(QStringLiteral("keep"), QStringLiteral("保留原对象"), true)}},
        {QStringLiteral("scale"), QStringLiteral("缩放"), kModifyGroup, {QStringLiteral("SC"), QStringLiteral("SCALE")},
         QString(),
         {objects(QStringLiteral("objects"), QStringLiteral("对象"), kAnyMask), point(QStringLiteral("point"), QStringLiteral("基点")),
          number(QStringLiteral("factor"), QStringLiteral("比例"), 2.0, 1.0e-6, 1.0e6)}},
        {QStringLiteral("array"), QStringLiteral("阵列"), kModifyGroup, {QStringLiteral("AR"), QStringLiteral("ARRAY")},
         QStringLiteral("矩形阵列按间距逐个平移；环形阵列绕轴均布在总角度内。"),
         {objects(QStringLiteral("objects"), QStringLiteral("对象"), kAnyMask),
          choice(QStringLiteral("mode"), QStringLiteral("类型"), {QStringLiteral("矩形（直线）阵列"), QStringLiteral("环形阵列")}),
          integer(QStringLiteral("count"), QStringLiteral("总数（含原对象）"), 4, 2, 500),
          vector(QStringLiteral("delta"), QStringLiteral("间距（矩形）"), QVector3D(1.5f, 0.0f, 0.0f)),
          point(QStringLiteral("center"), QStringLiteral("环形中心")), vector(QStringLiteral("axis"), QStringLiteral("环形轴"), kUp),
          angle(QStringLiteral("angle"), QStringLiteral("总角度（环形）"), 360.0),
          boolean(QStringLiteral("fuse"), QStringLiteral("实体合并为一个"), false)}},
        {QStringLiteral("fillet"), QStringLiteral("圆角"), kModifyGroup, {QStringLiteral("F"), QStringLiteral("FILLET")},
         QStringLiteral("对实体的全部尖锐棱边倒圆角。"),
         {objects(QStringLiteral("solids"), QStringLiteral("实体"), kSolidMask), length(QStringLiteral("r"), QStringLiteral("半径"), 0.1)}},
        {QStringLiteral("chamfer"), QStringLiteral("倒角"), kModifyGroup, {QStringLiteral("CHA"), QStringLiteral("CHAMFER")},
         QStringLiteral("对实体的全部尖锐棱边倒角。"),
         {objects(QStringLiteral("solids"), QStringLiteral("实体"), kSolidMask), length(QStringLiteral("d"), QStringLiteral("距离"), 0.1)}},
        {QStringLiteral("shell"), QStringLiteral("抽壳"), kModifyGroup, {QStringLiteral("SHELL")},
         QStringLiteral("向内偏移壁厚，挖空实体。"),
         {object(QStringLiteral("solid"), QStringLiteral("实体"), kSolidMask), length(QStringLiteral("t"), QStringLiteral("壁厚"), 0.05),
          choice(QStringLiteral("open"), QStringLiteral("开口"),
                 {QStringLiteral("不开口（封闭空腔）"), QStringLiteral("去掉顶面（+Z 最高平面）"), QStringLiteral("去掉底面（-Z 最低平面）")}, 1)}},
        // 参数之外，交互脚本还给出 planeMode（0 平面 1 平面对象 2 剖切曲线）、planeObject、surface、dir、sidePoint。
        {QStringLiteral("slice"), QStringLiteral("剖切"), kModifyGroup, {QStringLiteral("SL"), QStringLiteral("SLICE"), QStringLiteral("裁剪")},
         QStringLiteral("用平面或曲面裁剪实体：切面由两点、三点、Z 轴、视图、XY/YZ/ZX、平面对象或剖切曲线确定；\n单击要保留的部分，或回车两侧都保留（切成两个实体）。"),
         {objects(QStringLiteral("solids"), QStringLiteral("实体"), kSolidMask), point(QStringLiteral("point"), QStringLiteral("平面上一点")),
          vector(QStringLiteral("normal"), QStringLiteral("平面法向"), kUp),
          choice(QStringLiteral("keep"), QStringLiteral("保留"),
                 {QStringLiteral("法向正侧"), QStringLiteral("法向负侧"), QStringLiteral("两侧都保留"), QStringLiteral("指定点所在一侧")})}},
        // 交互脚本另给出 target（{id, point} / {fence} / {corners} / {rect, crossing} / {erase} / "undo"）、cutters、workNormal、viewDir。
        {QStringLiteral("trim"), QStringLiteral("修剪"), kModifyGroup, {QStringLiteral("TR"), QStringLiteral("TRIM")},
         QStringLiteral("修剪路径（直线、多段线、圆弧、圆、样条）：单击要剪掉的那一段，可连续修剪；\n快速模式以全部路径和轮廓边界为剪切边，标准模式先选剪切边；拖框或栏选一次剪多段。"),
         {choice(QStringLiteral("mode"), QStringLiteral("模式"), {QStringLiteral("快速"), QStringLiteral("标准")}, 0),
          choice(QStringLiteral("projection"), QStringLiteral("投影"), {QStringLiteral("无"), QStringLiteral("UCS（工作平面）"), QStringLiteral("视图")}, 1),
          boolean(QStringLiteral("extend"), QStringLiteral("剪切边延伸"), false)}},
        {QStringLiteral("erase"), QStringLiteral("删除"), kModifyGroup, {QStringLiteral("E"), QStringLiteral("ERASE"), QStringLiteral("DEL")},
         QString(),
         {objects(QStringLiteral("objects"), QStringLiteral("对象"), kAnyMask)}},
    };
    return specs;
}

const CommandSpec* findCommand(const QString& keyOrAlias) {
    const QString needle = keyOrAlias.trimmed();
    for (const CommandSpec& spec : commandSpecs()) {
        if (spec.key.compare(needle, Qt::CaseInsensitive) == 0 || spec.title == needle) {
            return &spec;
        }
        for (const QString& alias : spec.aliases) {
            if (alias.compare(needle, Qt::CaseInsensitive) == 0) {
                return &spec;
            }
        }
    }
    return nullptr;
}

int maskOf(solid::ShapeKind kind) {
    switch (kind) {
    case solid::ShapeKind::Solid:
        return kSolidMask;
    case solid::ShapeKind::Profile:
        return kProfileMask;
    case solid::ShapeKind::Path:
        return kPathMask;
    case solid::ShapeKind::Empty:
        break;
    }
    return 0;
}

QString formatNumber(double value) {
    return QString::number(std::abs(value) < 5.0e-10 ? 0.0 : value, 'g', 6);
}

QString formatPoint(const QVector3D& point) {
    return QStringLiteral("(%1, %2, %3)").arg(formatNumber(point.x()), formatNumber(point.y()), formatNumber(point.z()));
}

bool parsePointList(const QString& text, QList<QVector3D>* points, QString* error) {
    points->clear();
    const QStringList lines = text.split(QRegularExpression(QStringLiteral("[\\r\\n;]+")), Qt::SkipEmptyParts);
    for (const QString& rawLine : lines) {
        const QString line = rawLine.trimmed();
        if (line.isEmpty()) {
            continue;
        }
        const QStringList parts = line.split(QRegularExpression(QStringLiteral("[,\\s，]+")), Qt::SkipEmptyParts);
        if (parts.size() < 2 || parts.size() > 3) {
            *error = QCoreApplication::translate("CGCS", "无法解析点“%1”，格式应为 x, y, z").arg(line);
            return false;
        }
        double values[3] = {0.0, 0.0, 0.0};
        for (int idx = 0; idx < parts.size(); ++idx) {
            bool ok = false;
            values[idx] = parts[idx].toDouble(&ok);
            if (!ok) {
                *error = QCoreApplication::translate("CGCS", "无法解析数值“%1”").arg(parts[idx]);
                return false;
            }
        }
        points->push_back(QVector3D(static_cast<float>(values[0]), static_cast<float>(values[1]), static_cast<float>(values[2])));
    }
    return true;
}

QWidget* makeVectorEditor(const QVector3D& value, QWidget* parent) {
    auto* host = new QWidget(parent);
    auto* layout = new QHBoxLayout(host);
    layout->setContentsMargins(0, 0, 0, 0);
    layout->setSpacing(gt::ui::dp(3));
    for (int axis = 0; axis < 3; ++axis) {
        auto* spin = new gt::ui::SmartDoubleSpinBox(host);
        spin->setRange(-1.0e6, 1.0e6);
        spin->setDecimals(4);
        spin->setSingleStep(0.1);
        spin->setValue(static_cast<double>(value[axis]));
        spin->setObjectName(QStringLiteral("axis%1").arg(axis));
        // 坐标三联框省掉上下箭头，窄栏里三个数都能完整显示。
        spin->setButtonSymbols(QAbstractSpinBox::NoButtons);
        spin->setMinimumWidth(gt::ui::dp(44));
        spin->setToolTip(QStringList{QStringLiteral("X"), QStringLiteral("Y"), QStringLiteral("Z")}[axis]);
        layout->addWidget(spin, 1);
    }
    return host;
}

QVector3D vectorEditorValue(const QWidget* editor) {
    QVector3D value;
    for (int axis = 0; axis < 3; ++axis) {
        if (const auto* spin = editor->findChild<QDoubleSpinBox*>(QStringLiteral("axis%1").arg(axis))) {
            value[axis] = static_cast<float>(spin->value());
        }
    }
    return value;
}

QVector3D variantVector(const QHash<QString, QVariant>& values, const QString& key, const QVector3D& fallback) {
    const auto it = values.constFind(key);
    return it != values.constEnd() && it->canConvert<QVector3D>() ? it->value<QVector3D>() : fallback;
}

double variantDouble(const QHash<QString, QVariant>& values, const QString& key, double fallback) {
    const auto it = values.constFind(key);
    bool ok = false;
    const double value = it != values.constEnd() ? it->toDouble(&ok) : fallback;
    return ok ? value : fallback;
}

int variantInt(const QHash<QString, QVariant>& values, const QString& key, int fallback) {
    const auto it = values.constFind(key);
    bool ok = false;
    const int value = it != values.constEnd() ? it->toInt(&ok) : fallback;
    return ok ? value : fallback;
}

bool variantBool(const QHash<QString, QVariant>& values, const QString& key, bool fallback) {
    const auto it = values.constFind(key);
    return it != values.constEnd() ? it->toBool() : fallback;
}

QList<int> variantIds(const QHash<QString, QVariant>& values, const QString& key) {
    const auto it = values.constFind(key);
    if (it == values.constEnd()) {
        return {};
    }
    if (it->canConvert<QList<int>>()) {
        return it->value<QList<int>>();
    }
    bool ok = false;
    const int single = it->toInt(&ok);
    return ok && single > 0 ? QList<int>{single} : QList<int>{};
}

QList<QVector3D> variantPoints(const QHash<QString, QVariant>& values, const QString& key) {
    const auto it = values.constFind(key);
    return it != values.constEnd() && it->canConvert<QList<QVector3D>>() ? it->value<QList<QVector3D>>() : QList<QVector3D>{};
}

QString shapeKindKey(solid::ShapeKind kind) {
    switch (kind) {
    case solid::ShapeKind::Solid:
        return QStringLiteral("solid");
    case solid::ShapeKind::Profile:
        return QStringLiteral("profile");
    case solid::ShapeKind::Path:
        return QStringLiteral("path");
    case solid::ShapeKind::Empty:
        break;
    }
    return QString();
}

solid::ShapeKind shapeKindFromKey(const QString& key) {
    if (key == QStringLiteral("solid")) {
        return solid::ShapeKind::Solid;
    }
    if (key == QStringLiteral("profile")) {
        return solid::ShapeKind::Profile;
    }
    if (key == QStringLiteral("path")) {
        return solid::ShapeKind::Path;
    }
    return solid::ShapeKind::Empty;
}

bool isSessionPoint(const ix::Script* script, const QString& key) {
    if (script == nullptr) {
        return false;
    }
    for (const auto* steps : {&script->steps, &script->subSteps}) {
        for (const ix::Step& step : *steps) {
            if (step.key == key) {
                return step.kind == ix::StepKind::Point;
            }
        }
    }
    return false;
}

// 本命令已取的点（取点步骤的值与点序列）。
std::vector<QVector3D> pickedPoints(const ix::Script* script, const QHash<QString, QVariant>& values, const QList<QVector3D>& sequence) {
    std::vector<QVector3D> points;
    for (auto it = values.constBegin(); it != values.constEnd(); ++it) {
        if (isSessionPoint(script, it.key()) && it.value().typeId() == QMetaType::QVector3D) {
            points.push_back(it.value().value<QVector3D>());
        }
    }
    points.insert(points.end(), sequence.begin(), sequence.end());
    return points;
}

double cross2(const QPointF& a, const QPointF& b, const QPointF& c) {
    return (b.x() - a.x()) * (c.y() - a.y()) - (b.y() - a.y()) * (c.x() - a.x());
}

bool segmentsCross(const QPointF& a, const QPointF& b, const QPointF& c, const QPointF& d) {
    const double d1 = cross2(c, d, a);
    const double d2 = cross2(c, d, b);
    const double d3 = cross2(a, b, c);
    const double d4 = cross2(a, b, d);
    return ((d1 > 0.0) != (d2 > 0.0)) && ((d3 > 0.0) != (d4 > 0.0));
}

bool segmentTouchesRect(const QPointF& a, const QPointF& b, const QRectF& rect) {
    if (rect.contains(a) || rect.contains(b)) {
        return true;
    }
    const QPointF corners[4] = {rect.topLeft(), rect.topRight(), rect.bottomRight(), rect.bottomLeft()};
    for (int edge = 0; edge < 4; ++edge) {
        if (segmentsCross(a, b, corners[edge], corners[(edge + 1) % 4])) {
            return true;
        }
    }
    return false;
}

QColor colorForKind(solid::ShapeKind kind) {
    switch (kind) {
    case solid::ShapeKind::Profile:
        return QColor(86, 196, 168);
    case solid::ShapeKind::Path:
        return QColor(236, 204, 96);
    default:
        break;
    }
    return QColor(118, 168, 214);
}

// 生成新对象的命令（基本实体、轮廓、路径）；其他命令 isCreation=false。
solid::Result createShapeFromValues(const QString& key, const QHash<QString, QVariant>& values, bool* isCreation) {
    const solid::Placement placement{variantVector(values, QStringLiteral("base"), QVector3D()),
                                     variantVector(values, QStringLiteral("axis"), kUp),
                                     variantVector(values, QStringLiteral("xdir"), QVector3D())};
    const auto d = [&values](const QString& name, double fallback = 0.0) { return variantDouble(values, name, fallback); };
    *isCreation = true;
    if (key == QStringLiteral("box")) {
        return solid::makeBox(placement, d(QStringLiteral("lx")), d(QStringLiteral("ly")), d(QStringLiteral("h")));
    }
    if (key == QStringLiteral("cylinder")) {
        return solid::makeCylinder(placement, d(QStringLiteral("r")), d(QStringLiteral("h")));
    }
    if (key == QStringLiteral("cone")) {
        const double r1 = d(QStringLiteral("r1"));
        const double r2 = d(QStringLiteral("r2"));
        return std::abs(r1 - r2) <= 1.0e-12 ? solid::makeCylinder(placement, r1, d(QStringLiteral("h")))
                                            : solid::makeCone(placement, r1, r2, d(QStringLiteral("h")));
    }
    if (key == QStringLiteral("sphere")) {
        return solid::makeSphere(placement, d(QStringLiteral("r")));
    }
    if (key == QStringLiteral("torus")) {
        return solid::makeTorus(placement, d(QStringLiteral("R")), d(QStringLiteral("r")));
    }
    if (key == QStringLiteral("wedge")) {
        return solid::makeWedge(placement, d(QStringLiteral("lx")), d(QStringLiteral("ly")), d(QStringLiteral("h")));
    }
    if (key == QStringLiteral("pyramid")) {
        return solid::makePyramid(placement, variantInt(values, QStringLiteral("n"), 4), d(QStringLiteral("r1")), d(QStringLiteral("r2")),
                                  d(QStringLiteral("h")));
    }
    if (key == QStringLiteral("tube")) {
        return solid::makeTube(placement, d(QStringLiteral("ro")), d(QStringLiteral("ri")), d(QStringLiteral("h")));
    }
    if (key == QStringLiteral("ellipsoid")) {
        return solid::makeEllipsoid(placement, d(QStringLiteral("a")), d(QStringLiteral("b")), d(QStringLiteral("c")));
    }
    if (key == QStringLiteral("rect")) {
        return solid::makeRectangleProfile(placement, d(QStringLiteral("w")), d(QStringLiteral("h")));
    }
    if (key == QStringLiteral("circle")) {
        return solid::makeCircleProfile(placement, d(QStringLiteral("r")));
    }
    if (key == QStringLiteral("ellipse")) {
        return solid::makeEllipseProfile(placement, d(QStringLiteral("a")), d(QStringLiteral("b")));
    }
    if (key == QStringLiteral("polygon")) {
        return solid::makePolygonProfile(placement, variantInt(values, QStringLiteral("n"), 6), d(QStringLiteral("r")));
    }
    if (key == QStringLiteral("annulus")) {
        return solid::makeAnnulusProfile(placement, d(QStringLiteral("ro")), d(QStringLiteral("ri")));
    }
    if (key == QStringLiteral("hollowrect")) {
        return solid::makeHollowRectangleProfile(placement, d(QStringLiteral("w")), d(QStringLiteral("h")), d(QStringLiteral("t")));
    }
    if (key == QStringLiteral("isection")) {
        return solid::makeISectionProfile(placement, d(QStringLiteral("d")), d(QStringLiteral("b")), d(QStringLiteral("tw")),
                                          d(QStringLiteral("tf")));
    }
    if (key == QStringLiteral("pline") || key == QStringLiteral("polypath") || key == QStringLiteral("spline")) {
        const QList<QVector3D> points = variantPoints(values, QStringLiteral("points"));
        const std::vector<QVector3D> list(points.begin(), points.end());
        if (key == QStringLiteral("pline")) {
            return solid::makePolylineProfile(list);
        }
        if (key == QStringLiteral("polypath")) {
            return solid::makePolylinePath(list, variantBool(values, QStringLiteral("closed"), false));
        }
        return solid::makeSplinePath(list);
    }
    if (key == QStringLiteral("line")) {
        return solid::makeLinePath(variantVector(values, QStringLiteral("p1"), QVector3D()), variantVector(values, QStringLiteral("p2"), QVector3D()));
    }
    if (key == QStringLiteral("arc")) {
        return solid::makeArcPath(variantVector(values, QStringLiteral("p1"), QVector3D()), variantVector(values, QStringLiteral("p2"), QVector3D()),
                                  variantVector(values, QStringLiteral("p3"), QVector3D()));
    }
    if (key == QStringLiteral("circlepath")) {
        return solid::makeCirclePath(placement, d(QStringLiteral("r")));
    }
    if (key == QStringLiteral("helix")) {
        return solid::makeHelixPath(placement, d(QStringLiteral("r")), d(QStringLiteral("pitch")), d(QStringLiteral("turns")));
    }
    *isCreation = false;
    return solid::Result{};
}

struct MeshQuality {
    double relative = 0.004;
    double angularDeg = 12.0;
    std::size_t maxTriangles = 20000;
};

MeshQuality meshQualityForIndex(int index) {
    switch (index) {
    case 0:
        return {0.01, 20.0, 6000};
    case 2:
        return {0.0015, 8.0, 60000};
    default:
        return {0.004, 12.0, 20000};
    }
}

// —— AI / 脚本接口：命令目录与 JSON 参数 ——

QString paramTypeKey(ParamType type) {
    switch (type) {
    case ParamType::Length:
        return QStringLiteral("length");
    case ParamType::Number:
        return QStringLiteral("number");
    case ParamType::Angle:
        return QStringLiteral("angle");
    case ParamType::Integer:
        return QStringLiteral("integer");
    case ParamType::Bool:
        return QStringLiteral("bool");
    case ParamType::Choice:
        return QStringLiteral("choice");
    case ParamType::Point:
        return QStringLiteral("point");
    case ParamType::Vector:
        return QStringLiteral("vector");
    case ParamType::Object:
        return QStringLiteral("object");
    case ParamType::Objects:
        return QStringLiteral("objects");
    case ParamType::PointList:
        return QStringLiteral("points");
    }
    return QString();
}

// 命令说明里面向交互操作的部分（单击、每行一个点）对 AI 没用，这些命令另给说明。
QString aiHintFor(const QString& key) {
    static const QHash<QString, QString> hints = {
        {QStringLiteral("pline"), QStringLiteral("按顺序给出共面的顶点，自动闭合成平面轮廓。")},
        {QStringLiteral("region"), QStringLiteral("把 paths 中首尾相连围成闭合区域的路径变成平面轮廓（每个闭合环一个，嵌套的环另成面域，不自动挖孔）；"
                                                  "结果可再并集/差集/交集（须共面）或拉伸。")},
        {QStringLiteral("polypath"), QStringLiteral("按顺序连接各点的折线路径，closed=true 时闭合。")},
        {QStringLiteral("spline"), QStringLiteral("光滑通过给定点的样条路径。")},
        {QStringLiteral("extrude"), QStringLiteral("把轮廓拉成实体：h 沿轮廓法向（可为负）；taper 正值向内收；dirMode=1 时沿 dir 方向拉伸。")},
        {QStringLiteral("revolve"), QStringLiteral("轮廓绕过 axisPoint、方向 axisDir 的轴旋转 angle 度成实体；轮廓不能跨越旋转轴。")},
        {QStringLiteral("loft"), QStringLiteral("按 profiles 列表顺序连接位于不同平面的截面轮廓成实体。")},
        {QStringLiteral("move"), QStringLiteral("按位移 delta 平移对象。")},
        {QStringLiteral("copy"), QStringLiteral("按位移 delta 复制出新对象，原对象不动。")},
        {QStringLiteral("rotate"), QStringLiteral("绕过 point、方向 axis 的轴转 angle 度（右手定则）；copy=true 时保留原对象。")},
        {QStringLiteral("mirror"), QStringLiteral("关于过 point、法向 normal 的平面镜像；keep=true 时保留原对象。")},
        {QStringLiteral("scale"), QStringLiteral("以 point 为基点按 factor 等比缩放。")},
        {QStringLiteral("slice"), QStringLiteral("用过 point、法向 normal 的平面剖切实体：keep=0 保留法向正侧，1 保留负侧，2 两侧都保留（切成两个实体），"
                                                 "3 保留 sidePoint（[x,y,z]，额外参数）所在一侧。")},
        {QStringLiteral("erase"), QStringLiteral("删除对象。")},
    };
    return hints.value(key);
}

bool jsonNumber(const QJsonValue& value, double* out) {
    if (value.isDouble()) {
        *out = value.toDouble();
        return true;
    }
    if (value.isString()) {
        bool ok = false;
        const double parsed = value.toString().trimmed().toDouble(&ok);
        if (ok) {
            *out = parsed;
        }
        return ok;
    }
    return false;
}

bool jsonVector(const QJsonValue& value, QVector3D* out) {
    double xyz[3] = {0.0, 0.0, 0.0};
    if (value.isArray()) {
        const QJsonArray array = value.toArray();
        if (array.size() < 2 || array.size() > 3) {
            return false;
        }
        for (int axis = 0; axis < array.size(); ++axis) {
            if (!jsonNumber(array.at(axis), &xyz[axis])) {
                return false;
            }
        }
    } else if (value.isObject()) {
        const QJsonObject object = value.toObject();
        const char* names[3] = {"x", "y", "z"};
        for (int axis = 0; axis < 3; ++axis) {
            const QJsonValue component = object.value(QLatin1String(names[axis]));
            if (!component.isUndefined() && !jsonNumber(component, &xyz[axis])) {
                return false;
            }
        }
    } else if (value.isString()) {
        const QStringList parts = value.toString().split(QRegularExpression(QStringLiteral("[,\\s，]+")), Qt::SkipEmptyParts);
        if (parts.size() < 2 || parts.size() > 3) {
            return false;
        }
        for (int axis = 0; axis < parts.size(); ++axis) {
            bool ok = false;
            xyz[axis] = parts[axis].toDouble(&ok);
            if (!ok) {
                return false;
            }
        }
    } else {
        return false;
    }
    *out = QVector3D(static_cast<float>(xyz[0]), static_cast<float>(xyz[1]), static_cast<float>(xyz[2]));
    return true;
}

bool jsonBool(const QJsonValue& value, bool* out) {
    if (value.isBool()) {
        *out = value.toBool();
        return true;
    }
    if (value.isDouble()) {
        *out = value.toDouble() != 0.0;
        return true;
    }
    const QString text = value.toString().trimmed().toLower();
    if (text == QStringLiteral("true") || text == QStringLiteral("1") || text == QStringLiteral("是")) {
        *out = true;
        return true;
    }
    if (text == QStringLiteral("false") || text == QStringLiteral("0") || text == QStringLiteral("否")) {
        *out = false;
        return true;
    }
    return false;
}

QJsonArray vectorJson(const QVector3D& value) {
    return QJsonArray{static_cast<double>(value.x()), static_cast<double>(value.y()), static_cast<double>(value.z())};
}

} // namespace

QJsonArray GeometryWorkbench::commandCatalog() {
    QJsonArray catalog;
    for (const CommandSpec& spec : commandSpecs()) {
        QJsonArray params;
        for (const ParamSpec& param : spec.params) {
            QJsonObject json{{QStringLiteral("key"), param.key},
                             {QStringLiteral("label"), param.label},
                             {QStringLiteral("type"), paramTypeKey(param.type)}};
            switch (param.type) {
            case ParamType::Length:
            case ParamType::Number:
            case ParamType::Angle:
                json.insert(QStringLiteral("default"), param.defaultValue.toDouble());
                json.insert(QStringLiteral("min"), param.minimum);
                json.insert(QStringLiteral("max"), param.maximum);
                break;
            case ParamType::Integer:
                json.insert(QStringLiteral("default"), param.defaultValue.toInt());
                json.insert(QStringLiteral("min"), static_cast<int>(param.minimum));
                json.insert(QStringLiteral("max"), static_cast<int>(param.maximum));
                break;
            case ParamType::Bool:
                json.insert(QStringLiteral("default"), param.defaultValue.toBool());
                break;
            case ParamType::Choice:
                json.insert(QStringLiteral("default"), param.defaultValue.toInt());
                json.insert(QStringLiteral("choices"), QJsonArray::fromStringList(param.choices));
                break;
            case ParamType::Point:
            case ParamType::Vector:
                json.insert(QStringLiteral("default"), vectorJson(param.defaultValue.value<QVector3D>()));
                break;
            case ParamType::Object:
            case ParamType::Objects: {
                QJsonArray accepts;
                if (param.objectMask & kSolidMask) {
                    accepts.append(QStringLiteral("solid"));
                }
                if (param.objectMask & kProfileMask) {
                    accepts.append(QStringLiteral("profile"));
                }
                if (param.objectMask & kPathMask) {
                    accepts.append(QStringLiteral("path"));
                }
                json.insert(QStringLiteral("accepts"), accepts);
                break;
            }
            case ParamType::PointList:
                break;
            }
            params.append(json);
        }
        QJsonObject command{{QStringLiteral("key"), spec.key},
                            {QStringLiteral("title"), spec.title},
                            {QStringLiteral("group"), spec.group},
                            {QStringLiteral("aliases"), QJsonArray::fromStringList(spec.aliases)},
                            {QStringLiteral("hint"), spec.hint},
                            {QStringLiteral("params"), params},
                            // 修剪要在视图中单击要剪掉的段，不由 AI 执行。
                            {QStringLiteral("ai"), spec.key != QStringLiteral("trim")}};
        if (const QString hint = aiHintFor(spec.key); !hint.isEmpty()) {
            command.insert(QStringLiteral("aiHint"), hint);
        }
        catalog.append(command);
    }
    return catalog;
}

bool GeometryWorkbench::executeJsonCommand(const QString& commandKey, const QJsonObject& params, QString* message,
                                             QList<int>* resultIds) {
    const CommandSpec* spec = findCommand(commandKey);
    const auto fail = [this, message, spec, &commandKey](const QString& text) {
        appendLog(QStringLiteral("%1：%2").arg(spec != nullptr ? spec->title : commandKey, text), true);
        if (message != nullptr) {
            *message = text;
        }
        return false;
    };
    if (spec == nullptr) {
        return fail(QCoreApplication::translate("CGCS", "未知命令“%1”").arg(commandKey));
    }
    if (spec->key == QStringLiteral("trim")) {
        return fail(QStringLiteral("修剪需要在视图中单击要剪掉的段，AI 无法执行；可删除后重建路径，或用 slice 剖切实体"));
    }
    QStringList known;
    for (const ParamSpec& param : spec->params) {
        known.push_back(param.key);
    }
    const QStringList extras = spec->key == QStringLiteral("slice") ? QStringList{QStringLiteral("sidePoint")} : QStringList{};
    for (auto it = params.constBegin(); it != params.constEnd(); ++it) {
        if (!known.contains(it.key()) && !extras.contains(it.key())) {
            return fail(QCoreApplication::translate("CGCS", "%1 没有参数“%2”；可用参数：%3").arg(spec->key, it.key(), (known + extras).join(QStringLiteral(", "))));
        }
    }

    QHash<QString, QVariant> values;
    for (const ParamSpec& param : spec->params) {
        const QJsonValue value = params.value(param.key);
        const bool given = !value.isUndefined() && !value.isNull();
        const QString name = QStringLiteral("%1（%2）").arg(param.key, param.label);
        if (!given) {
            if (param.type == ParamType::Object || param.type == ParamType::Objects || param.type == ParamType::PointList) {
                return fail(QCoreApplication::translate("CGCS", "缺少参数 %1").arg(name));
            }
            if (param.key == QStringLiteral("delete")) {
                // 与交互命令一致：取工具条“删除源对象”开关。
                values.insert(param.key, deleteSourcesButton_ == nullptr || deleteSourcesButton_->isChecked());
            } else {
                values.insert(param.key, param.defaultValue);
            }
            continue;
        }
        switch (param.type) {
        case ParamType::Length:
        case ParamType::Number:
        case ParamType::Angle:
        case ParamType::Integer: {
            double number = 0.0;
            if (!jsonNumber(value, &number) || !std::isfinite(number)) {
                return fail(QCoreApplication::translate("CGCS", "参数 %1 应为数值").arg(name));
            }
            if (param.type == ParamType::Integer) {
                if (std::abs(number - std::round(number)) > 1.0e-9) {
                    return fail(QCoreApplication::translate("CGCS", "参数 %1 应为整数").arg(name));
                }
                number = std::round(number);
            }
            if (number < param.minimum - 1.0e-12 || number > param.maximum + 1.0e-12) {
                return fail(QCoreApplication::translate("CGCS", "参数 %1 = %2 超出范围 [%3, %4]")
                                .arg(name, formatNumber(number), formatNumber(param.minimum), formatNumber(param.maximum)));
            }
            values.insert(param.key, param.type == ParamType::Integer ? QVariant(static_cast<int>(number)) : QVariant(number));
            break;
        }
        case ParamType::Bool: {
            bool flag = false;
            if (!jsonBool(value, &flag)) {
                return fail(QCoreApplication::translate("CGCS", "参数 %1 应为 true/false").arg(name));
            }
            values.insert(param.key, flag);
            break;
        }
        case ParamType::Choice: {
            int index = -1;
            double number = 0.0;
            if (jsonNumber(value, &number) && std::abs(number - std::round(number)) < 1.0e-9) {
                index = static_cast<int>(std::round(number));
            } else if (value.isString()) {
                const QString text = value.toString().trimmed();
                for (int candidate = 0; candidate < param.choices.size() && index < 0; ++candidate) {
                    if (param.choices[candidate] == text || (!text.isEmpty() && param.choices[candidate].contains(text))) {
                        index = candidate;
                    }
                }
            }
            if (index < 0 || index >= param.choices.size()) {
                QStringList options;
                for (int candidate = 0; candidate < param.choices.size(); ++candidate) {
                    options.push_back(QStringLiteral("%1=%2").arg(candidate).arg(param.choices[candidate]));
                }
                return fail(QCoreApplication::translate("CGCS", "参数 %1 应为选项序号：%2").arg(name, options.join(QStringLiteral("，"))));
            }
            values.insert(param.key, index);
            break;
        }
        case ParamType::Point:
        case ParamType::Vector: {
            QVector3D vector;
            if (!jsonVector(value, &vector)) {
                return fail(QCoreApplication::translate("CGCS", "参数 %1 应为 [x, y, z]").arg(name));
            }
            if (param.type == ParamType::Vector && param.key != QStringLiteral("delta") && vector.lengthSquared() < 1.0e-18f) {
                return fail(QCoreApplication::translate("CGCS", "参数 %1 不能是零向量").arg(name));
            }
            values.insert(param.key, QVariant::fromValue(vector));
            break;
        }
        case ParamType::Object:
        case ParamType::Objects: {
            QList<int> ids;
            const QJsonArray array = value.isArray() ? value.toArray() : QJsonArray{value};
            for (const QJsonValue& item : array) {
                double number = 0.0;
                if (!jsonNumber(item, &number)) {
                    return fail(QCoreApplication::translate("CGCS", "参数 %1 应为对象 id").arg(name));
                }
                const int id = static_cast<int>(std::round(number));
                const WorkspaceObject* object = findObject(id);
                if (object == nullptr) {
                    return fail(QCoreApplication::translate("CGCS", "参数 %1：对象 #%2 不存在").arg(name).arg(id));
                }
                if (!(maskOf(object->shape.kind()) & param.objectMask)) {
                    return fail(QCoreApplication::translate("CGCS", "参数 %1：%2 是%3，不符合要求")
                                    .arg(name, object->name, solid::kindLabel(object->shape.kind())));
                }
                if (!ids.contains(id)) {
                    ids.push_back(id);
                }
            }
            if (ids.isEmpty()) {
                return fail(QCoreApplication::translate("CGCS", "参数 %1 没有给出对象").arg(name));
            }
            if (param.type == ParamType::Object && ids.size() > 1) {
                return fail(QCoreApplication::translate("CGCS", "参数 %1 只接受一个对象，却给了 %2 个").arg(name).arg(ids.size()));
            }
            values.insert(param.key, QVariant::fromValue(ids));
            break;
        }
        case ParamType::PointList: {
            QList<QVector3D> points;
            for (const QJsonValue& item : value.toArray()) {
                QVector3D point;
                if (!jsonVector(item, &point)) {
                    return fail(QCoreApplication::translate("CGCS", "参数 %1 应为点列 [[x, y, z], ...]").arg(name));
                }
                points.push_back(point);
            }
            if (points.size() < 2) {
                return fail(QCoreApplication::translate("CGCS", "参数 %1 至少需要 2 个点").arg(name));
            }
            values.insert(param.key, QVariant::fromValue(points));
            break;
        }
        }
    }
    if (params.contains(QStringLiteral("sidePoint"))) {
        QVector3D point;
        if (!jsonVector(params.value(QStringLiteral("sidePoint")), &point)) {
            return fail(QStringLiteral("参数 sidePoint 应为 [x, y, z]"));
        }
        values.insert(QStringLiteral("sidePoint"), QVariant::fromValue(point));
    }
    lastResultIds_.clear();
    if (!executeCommand(spec->key, values, message)) {
        return false;
    }
    if (resultIds != nullptr) {
        *resultIds = lastResultIds_;
    }
    return true;
}

void GeometryWorkbench::beginUndoGroup() {
    if (undoGroupDepth_++ == 0) {
        undoGroupPushed_ = false;
    }
}

void GeometryWorkbench::endUndoGroup() {
    if (undoGroupDepth_ > 0 && --undoGroupDepth_ == 0) {
        undoGroupPushed_ = false;
    }
}

void GeometryWorkbench::beginDeferredRefresh() {
    ++refreshDeferDepth_;
}

void GeometryWorkbench::endDeferredRefresh() {
    if (refreshDeferDepth_ > 0 && --refreshDeferDepth_ == 0) {
        flushDeferredRefresh();
    }
}

void GeometryWorkbench::flushDeferredRefresh() {
    const int depth = refreshDeferDepth_;
    refreshDeferDepth_ = 0;
    if (statusRefreshPending_) {
        statusRefreshPending_ = false;
        refreshStatus();
    }
    if (previewRefreshPending_) {
        previewRefreshPending_ = false;
        refreshPreview();
    }
    refreshDeferDepth_ = depth;
}

bool GeometryWorkbench::applyViewPreset(const QString& preset) {
    const QString name = preset.trimmed().toLower();
    if (name == QStringLiteral("fit")) {
        if (layer_ != nullptr) {
            layer_->fitAll();
        }
        return true;
    }
    struct Entry {
        const char* name;
        GeometryViewLayer::ViewPreset preset;
        int plane;
    };
    static const Entry entries[] = {{"iso", GeometryViewLayer::ViewPreset::Isometric, -1},
                                    {"top", GeometryViewLayer::ViewPreset::Top, 0},
                                    {"front", GeometryViewLayer::ViewPreset::Front, 1},
                                    {"right", GeometryViewLayer::ViewPreset::Right, 2}};
    for (const Entry& entry : entries) {
        if (name == QLatin1String(entry.name)) {
            if (layer_ != nullptr) {
                layer_->setViewPreset(entry.preset);
            }
            if (entry.plane >= 0 && planeCombo_ != nullptr) {
                planeCombo_->setCurrentIndex(entry.plane);
            }
            return true;
        }
    }
    return false;
}

void GeometryWorkbench::setAiConnectionProvider(std::function<gt::ai::ConnectionConfig()> provider) {
    aiAgent_->setConnectionProvider(std::move(provider));
}

bool GeometryWorkbench::aiMode() const {
    return aiButton_ != nullptr && aiButton_->isChecked();
}

void GeometryWorkbench::setAiMode(bool enabled) {
    if (aiButton_ != nullptr) {
        aiButton_->setChecked(enabled);
    }
}

GeometryWorkbench::GeometryWorkbench(GeometryViewLayer* layer, QObject* parent)
    : QObject(parent)
    , layer_(layer) {
    // 建模专用 AI：独立的对话与工具表，只操作本工作区。
    aiAgent_ = new gt::ai::SolidModelingAgent(this);
    gt::ai::registerSolidModelingTools(aiAgent_->tools(), this);
    aiAgent_->setCommandReference(gt::ai::solidCommandReference());
    aiAgent_->setCommandTitles(gt::ai::solidCommandTitles());
    aiAgent_->setContextProvider([this]() { return gt::ai::solidWorkspaceContext(*this); });
    connect(aiAgent_, &gt::ai::SolidModelingAgent::message, this, &GeometryWorkbench::appendAiMessage);
    connect(aiAgent_, &gt::ai::SolidModelingAgent::busyChanged, this, [this]() { refreshAiState(); });
    connect(aiAgent_, &gt::ai::SolidModelingAgent::activity, this, [this](const QString& text) {
        aiActivity_ = text;
        refreshAiState();
    });
    connect(aiAgent_, &gt::ai::SolidModelingAgent::liveProgress, this, &GeometryWorkbench::setAiLiveLine);
    connect(aiAgent_, &gt::ai::SolidModelingAgent::thought, this, &GeometryWorkbench::appendAiThought);
    aiShowFullReasoning_ = QSettings().value(QStringLiteral("solidModeling/aiShowFullReasoning"), false).toBool();
    if (layer_ != nullptr) {
        connect(layer_, &GeometryViewLayer::clicked, this, &GeometryWorkbench::handlePreviewClick);
        connect(layer_, &GeometryViewLayer::boxSelected, this, &GeometryWorkbench::handlePreviewBoxSelect);
        connect(layer_, &GeometryViewLayer::boxDragged, this,
                [this](const QRectF& rect, bool crossing, Qt::KeyboardModifiers) { handlePreviewBoxDrag(rect, crossing); });
        connect(layer_, &GeometryViewLayer::cursorMoved, this, &GeometryWorkbench::updateSessionCursor);
        connect(layer_, &GeometryViewLayer::cursorLeft, this, [this]() {
            session_.cursorValid = false;
            session_.cursorValue = QVariant();
            session_.hoveredAxis = -1;
            // 还没取点时光标移出绘图区（去命令行键入坐标）：不再停留在刚经过的实体面上。
            if (pickedPoints(session_.script, session_.values, session_.sequence).empty()) {
                session_.face = Session::FacePlane{};
            }
            refreshSessionOverlay();
        });
        // 右键单击 = 回车：命令中结束当前步骤/取默认值，空闲时重复上一命令。
        connect(layer_, &GeometryViewLayer::rightClicked, this, [this]() {
            if (session_.active || !lastSessionCommand_.isEmpty()) {
                submitCommandLine(QString());
            }
        });
    }
    buildCommandBar();
    buildWorkPlaneBar();
    buildRigidBodySettings();
    selectCommand(QStringLiteral("box"));
    refreshAll();
    refreshSessionPrompt();
    if (!solid::kernelAvailable()) {
        appendLog(QCoreApplication::translate("CGCS", "当前构建未启用 OpenCASCADE，几何建模命令不可用。"), true);
    }
}

GeometryWorkbench::~GeometryWorkbench() {
    // 没有放进主窗口的部件由本类销毁（放进去的随主窗口销毁）。
    for (QPointer<QWidget>* widget : {&commandBar_, &workPlaneBar_}) {
        if (!widget->isNull() && (*widget)->parentWidget() == nullptr) {
            delete widget->data();
        }
    }
    if (!rigidSettings_.isNull() && rigidSettings_->parentWidget() == nullptr) {
        delete rigidSettings_.data();
    }
}

namespace {

QString iconKeyForCommand(const QString& key) {
    if (key == QStringLiteral("move") || key == QStringLiteral("copy")) {
        return key;
    }
    if (key == QStringLiteral("erase")) {
        return QStringLiteral("delete");
    }
    return QStringLiteral("solid.") + key;
}

QToolButton* makeIconButton(QWidget* parent, const QString& iconKey, const QString& toolTip, bool checkable = false) {
    auto* button = new QToolButton(parent);
    button->setIcon(gt::ui::cgcsIcon(iconKey));
    button->setIconSize(gt::ui::dps(22, 22));
    button->setFixedSize(gt::ui::dps(30, 30));
    button->setAutoRaise(true);
    button->setToolButtonStyle(Qt::ToolButtonIconOnly);
    button->setToolTip(toolTip);
    button->setCheckable(checkable);
    button->setFocusPolicy(Qt::NoFocus);
    return button;
}

QFrame* makeToolSeparator(QWidget* parent) {
    auto* line = new QFrame(parent);
    line->setFrameShape(QFrame::VLine);
    line->setFixedWidth(gt::ui::dp(9));
    line->setFixedHeight(gt::ui::dp(24));
    line->setStyleSheet(QStringLiteral("color:#3a4652;"));
    return line;
}

const char* kToolButtonStyle =
    "QToolButton{border:1px solid transparent;border-radius:4px;padding:2px;}"
    "QToolButton:hover{background:#2a3644;border-color:#3a4a5c;}"
    "QToolButton:checked{background:#2d5d7c;border-color:#3f7aa3;}";

// 主窗口深色主题下的输入框（命令行、工作平面、标高）：与工具条上其他下拉框一致。
QString inputStyleSheet() {
    const QString radius = QString::number(gt::ui::dp(4));
    const QString padding = QString::number(gt::ui::dp(6));
    return QStringLiteral(
               "QComboBox#geometryPlaneCombo, QDoubleSpinBox#geometryElevationSpin {"
               "background:#232a32;border:1px solid #2f3841;border-radius:%1px;color:#d5dde5;padding:0px %2px;"
               "selection-background-color:#2f6fed;}"
               "QPlainTextEdit#geometryCommandLine {"
               "background:#232a32;border:1px solid #2f3841;border-radius:%1px;color:#d5dde5;padding:%3px %4px;"
               "selection-background-color:#2f6fed;}"
               "QPlainTextEdit#geometryCommandLine:focus, QComboBox#geometryPlaneCombo:focus, QDoubleSpinBox#geometryElevationSpin:focus {"
               "border-color:#2f6fed;}"
               "QComboBox#geometryPlaneCombo:hover, QDoubleSpinBox#geometryElevationSpin:hover {"
               "background:#262d35;}"
               "QComboBox#geometryPlaneCombo::drop-down{border:none;width:%2px;}"
               "QComboBox#geometryPlaneCombo QAbstractItemView{background:#232a32;color:#d5dde5;selection-background-color:#2f6fed;"
               "border:1px solid #3a4550;}"
               "QLabel#promptLabel{color:#c9d3dc;background:transparent;}")
        .arg(radius, padding, QString::number(gt::ui::dp(2)), QString::number(gt::ui::dp(4)));
}

// 命令输入框：自动换行（输入自然语言时整句可见），高度随内容在 2～6 行之间变化。
// 回车提交、Shift+回车换行（由 GeometryWorkbench::eventFilter 处理）。
class CommandInput : public QPlainTextEdit {
public:
    explicit CommandInput(QWidget* parent) : QPlainTextEdit(parent) {
        setLineWrapMode(QPlainTextEdit::WidgetWidth);
        setWordWrapMode(QTextOption::WrapAtWordBoundaryOrAnywhere);
        setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
        setVerticalScrollBarPolicy(Qt::ScrollBarAsNeeded);
        setTabChangesFocus(true);
        connect(this, &QPlainTextEdit::textChanged, this, [this]() { updateHeight(); });
        connect(document()->documentLayout(), &QAbstractTextDocumentLayout::documentSizeChanged, this, [this]() { updateHeight(); });
        updateHeight();
    }

protected:
    void resizeEvent(QResizeEvent* event) override {
        QPlainTextEdit::resizeEvent(event);
        updateHeight();
    }

private:
    void updateHeight() {
        // 折行后的可见行数：逐段累加文本布局的行数（宽度变化后布局会重排）。
        int lines = 0;
        for (QTextBlock block = document()->begin(); block.isValid(); block = block.next()) {
            lines += block.layout() != nullptr ? std::max(1, block.layout()->lineCount()) : 1;
        }
        const int shown = std::clamp(lines, 2, 6);
        const QMargins margins = contentsMargins();
        const int height = shown * fontMetrics().lineSpacing() + static_cast<int>(2 * document()->documentMargin()) + margins.top()
                           + margins.bottom() + 2 * frameWidth() + gt::ui::dp(4);
        if (height != this->height()) {
            setFixedHeight(height);
        }
    }
};

} // namespace

QWidget* GeometryWorkbench::commandBar() {
    return commandBar_;
}

QWidget* GeometryWorkbench::workPlaneBar() {
    return workPlaneBar_;
}

void GeometryWorkbench::setDialogParent(QWidget* parent) {
    dialogParent_ = parent;
    if (!rigidSettings_.isNull() && parent != nullptr) {
        const Qt::WindowFlags flags = rigidSettings_->windowFlags();
        rigidSettings_->setParent(parent, flags | Qt::Dialog);
    }
}

void GeometryWorkbench::focusCommandLine() {
    if (commandLine_ != nullptr) {
        commandLine_->setFocus();
    }
}

void GeometryWorkbench::setActive(bool active) {
    if (active_ == active) {
        return;
    }
    active_ = active;
    if (!active_) {
        cancelSession();
    } else {
        invalidateExternalSnaps();
    }
    if (layer_ != nullptr) {
        layer_->setActive(active_);
    }
    if (active_) {
        refreshPreview();
    }
}

void GeometryWorkbench::setExternalSnapProvider(std::function<std::vector<std::pair<QVector3D, QString>>()> provider) {
    externalSnapProvider_ = std::move(provider);
    externalSnapsValid_ = false;
}

void GeometryWorkbench::invalidateExternalSnaps() {
    externalSnapsValid_ = false;
}

void GeometryWorkbench::setStructureProvider(std::function<gt::ai::StructureView()> provider) {
    structureProvider_ = std::move(provider);
}

gt::ai::StructureView GeometryWorkbench::structureView() const {
    return structureProvider_ ? structureProvider_() : gt::ai::StructureView{};
}

// 命令栏（几何工作区左侧）：命令历史，当前提示，AI 按钮与命令输入框。
void GeometryWorkbench::buildCommandBar() {
    auto* bar = new QWidget();
    bar->setObjectName(QStringLiteral("geometryCommandBar"));
    bar->setStyleSheet(QString::fromLatin1(kToolButtonStyle) + inputStyleSheet()
                       + QStringLiteral("QWidget#geometryCommandBar{background:#151a1f;}"
                                        "QPlainTextEdit#geometryCommandLog{background:#12171c;color:#b9c6d2;border:1px solid #262d35;}"));
    commandBar_ = bar;
    auto* layout = new QVBoxLayout(bar);
    layout->setContentsMargins(0, 0, 0, 0);
    layout->setSpacing(gt::ui::dp(4));
    logView_ = new QPlainTextEdit(bar);
    logView_->setObjectName(QStringLiteral("geometryCommandLog"));
    logView_->setReadOnly(true);
    logView_->setMaximumBlockCount(1000);
    logView_->setMinimumHeight(gt::ui::dp(60));
    logView_->setFocusPolicy(Qt::NoFocus);
    layout->addWidget(logView_, 1);

    promptLabel_ = new QLabel(QCoreApplication::translate("CGCS", "命令:"), bar);
    promptLabel_->setObjectName(QStringLiteral("promptLabel"));
    promptLabel_->setTextFormat(Qt::RichText);
    promptLabel_->setWordWrap(true);
    layout->addWidget(promptLabel_);

    auto* commandRow = new QHBoxLayout();
    commandRow->setSpacing(gt::ui::dp(4));
    commandRow->setAlignment(Qt::AlignTop);
    // AI 按钮：按下后命令行输入全部交给建模 AI（不按也可直接输入中文描述）；下拉菜单开始新对话。
    aiButton_ = makeIconButton(bar, QStringLiteral("ai"),
                               gt::ui::isEnglish()
                                   ? QStringLiteral("Geometry AI: press AI or prefix a design request with AI or ?.\n"
                                                    "The assistant edits geometry only. Press Esc to stop.")
                                   : QStringLiteral("建模 AI：命令行可直接输入中文描述（或加前缀 AI / ?）由 AI 建模；\n"
                                              "按下后所有输入都交给 AI。AI 只操作几何工作区，与主界面 AI 互不影响。\n"
                                              "Esc 停止；下拉菜单可开始新对话。"),
                               true);
    aiButton_->setObjectName(QStringLiteral("aiButton"));
    aiButton_->setPopupMode(QToolButton::MenuButtonPopup);
    aiButton_->setFixedSize(gt::ui::dps(44, 28));
    aiButton_->setStyleSheet(QString::fromLatin1(kToolButtonStyle)
                             + QStringLiteral("QToolButton{padding-right:12px;}QToolButton::menu-button{border:none;width:12px;}"));
    auto* aiMenu = new QMenu(aiButton_);
    QAction* newConversation = aiMenu->addAction(QCoreApplication::translate("CGCS", "新对话（清除 AI 对之前指令的记忆）"));
    QAction* stopAi = aiMenu->addAction(QCoreApplication::translate("CGCS", "停止 AI（Esc）"));
    aiMenu->addSeparator();
    QAction* fullReasoning = aiMenu->addAction(QCoreApplication::translate("CGCS", "显示完整思考过程（默认只显示一行摘要）"));
    fullReasoning->setObjectName(QStringLiteral("aiFullReasoning"));
    fullReasoning->setCheckable(true);
    fullReasoning->setChecked(aiShowFullReasoning_);
    connect(fullReasoning, &QAction::toggled, this, [this](bool enabled) {
        aiShowFullReasoning_ = enabled;
        QSettings().setValue(QStringLiteral("solidModeling/aiShowFullReasoning"), enabled);
    });
    connect(aiMenu, &QMenu::aboutToShow, this, [this, stopAi]() { stopAi->setEnabled(aiAgent_->busy()); });
    connect(newConversation, &QAction::triggered, this, [this]() {
        aiAgent_->clearConversation();
        appendAiMessage(gt::ai::SolidModelingAgent::Role::Progress, QStringLiteral("已开始新对话。"));
    });
    connect(stopAi, &QAction::triggered, this, [this]() { aiAgent_->stop(); });
    aiButton_->setMenu(aiMenu);
    connect(aiButton_, &QToolButton::toggled, this, [this]() {
        refreshAiState();
        commandLine_->setFocus();
    });
    commandRow->addWidget(aiButton_, 0, Qt::AlignTop);
    commandLine_ = new CommandInput(bar);
    commandLine_->setObjectName(QStringLiteral("geometryCommandLine"));
    commandLine_->setMinimumWidth(gt::ui::dp(80));
    commandLine_->installEventFilter(this);
    commandRow->addWidget(commandLine_, 1);
    aiStopButton_ = makeIconButton(bar, QStringLiteral("stop"), QStringLiteral("停止 AI（Esc）"));
    aiStopButton_->setObjectName(QStringLiteral("aiStopButton"));
    aiStopButton_->setVisible(false);
    connect(aiStopButton_, &QToolButton::clicked, this, [this]() { aiAgent_->stop(); });
    commandRow->addWidget(aiStopButton_, 0, Qt::AlignTop);
    layout->addLayout(commandRow);
}

// 工作平面工具条（几何工具条的一组）：左列工作平面与标高，右侧捕捉与“删除源对象”开关。
void GeometryWorkbench::buildWorkPlaneBar() {
    auto* bar = new QWidget();
    bar->setObjectName(QStringLiteral("geometryWorkPlaneBar"));
    bar->setStyleSheet(QString::fromLatin1(kToolButtonStyle) + inputStyleSheet());
    workPlaneBar_ = bar;
    auto* grid = new QGridLayout(bar);
    grid->setContentsMargins(0, 0, 0, 0);
    grid->setHorizontalSpacing(gt::ui::dp(2));
    grid->setVerticalSpacing(gt::ui::dp(2));
    planeCombo_ = new gt::ui::SmartComboBox(bar);
    planeCombo_->setObjectName(QStringLiteral("geometryPlaneCombo"));
    planeCombo_->addItems({QStringLiteral("XY"), QStringLiteral("XZ"), QStringLiteral("YZ")});
    planeCombo_->setToolTip(QCoreApplication::translate("CGCS", "工作平面：交互取点所在的平面"));
    planeCombo_->setFixedSize(gt::ui::dps(120, 24));
    grid->addWidget(planeCombo_, 0, 0);
    elevationSpin_ = new gt::ui::SmartDoubleSpinBox(bar);
    elevationSpin_->setObjectName(QStringLiteral("geometryElevationSpin"));
    elevationSpin_->setRange(-1.0e6, 1.0e6);
    elevationSpin_->setDecimals(3);
    elevationSpin_->setSingleStep(0.1);
    elevationSpin_->setPrefix(QCoreApplication::translate("CGCS", "标高 "));
    elevationSpin_->setSuffix(QStringLiteral(" m"));
    elevationSpin_->setFixedSize(gt::ui::dps(120, 24));
    elevationSpin_->setToolTip(QCoreApplication::translate("CGCS", "工作平面沿法向轴的坐标（XY 平面为 Z，XZ 平面为 Y，YZ 平面为 X）"));
    grid->addWidget(elevationSpin_, 1, 0);

    gridSnapButton_ = makeIconButton(bar, QStringLiteral("solid.snap.grid"), QStringLiteral("栅格捕捉：取点与拖动取值按网格取整"), true);
    gridSnapButton_->setObjectName(QStringLiteral("gridSnap"));
    gridSnapButton_->setChecked(true);
    objectSnapButton_ = makeIconButton(bar, QStringLiteral("solid.snap.object"),
                                       QStringLiteral("对象捕捉：吸附端点、中点、圆心、面心与结构模型节点"), true);
    objectSnapButton_->setObjectName(QStringLiteral("objectSnap"));
    objectSnapButton_->setChecked(true);
    dynamicPlaneButton_ = makeIconButton(bar, QStringLiteral("solid.snap.face"),
                                         QStringLiteral("动态工作平面：画图时光标下的实体平面临时作为工作平面"), true);
    dynamicPlaneButton_->setObjectName(QStringLiteral("dynamicPlane"));
    dynamicPlaneButton_->setChecked(true);
    connect(dynamicPlaneButton_, &QToolButton::toggled, this, [this](bool enabled) {
        if (!enabled) {
            session_.face = Session::FacePlane{};
            refreshSessionOverlay();
        }
    });
    deleteSourcesButton_ = makeIconButton(bar, QStringLiteral("solid.delete_source"),
                                          QStringLiteral("拉伸/旋转/扫掠/放样/面域后删除源轮廓与路径"), true);
    deleteSourcesButton_->setChecked(true);
    const QToolButton* toggles[4] = {gridSnapButton_, objectSnapButton_, dynamicPlaneButton_, deleteSourcesButton_};
    for (int index = 0; index < 4; ++index) {
        auto* button = const_cast<QToolButton*>(toggles[index]);
        button->setFixedSize(gt::ui::dps(26, 24));
        button->setIconSize(gt::ui::dps(19, 19));
        grid->addWidget(button, index / 2, 2 + index % 2);
    }
    grid->setColumnMinimumWidth(1, gt::ui::dp(6));
    const auto workPlaneChanged = [this]() {
        const ix::PlaneFrame plane = workPlane();
        if (layer_ != nullptr) {
            layer_->setWorkPlane(plane.origin, plane.u, plane.v);
        }
        refreshSessionOverlay();
    };
    connect(planeCombo_, &QComboBox::currentIndexChanged, this, workPlaneChanged);
    connect(elevationSpin_, qOverload<double>(&QDoubleSpinBox::valueChanged), this, workPlaneChanged);
    if (layer_ != nullptr) {
        const ix::PlaneFrame plane = ix::planeFrame(0, 0.0);
        layer_->setWorkPlane(plane.origin, plane.u, plane.v);
    }
}

QStringList GeometryWorkbench::ribbonGroups() {
    return {kSolidGroup, kProfileGroup, kPathGroup, kCreateGroup, kBooleanGroup, kModifyGroup};
}

std::vector<GeometryWorkbench::CommandInfo> GeometryWorkbench::ribbonCommands() {
    std::vector<CommandInfo> commands;
    for (const CommandSpec& spec : commandSpecs()) {
        QStringList aliases = spec.aliases;
        if (gt::ui::isEnglish()) {
            aliases.removeIf([](const QString& alias) { return QString::fromLatin1(alias.toLatin1()) != alias; });
        }
        QString toolTip = (gt::ui::isEnglish() ? QStringLiteral("%1 (%2)") : QStringLiteral("%1（%2）"))
                              .arg(gt::ui::displayText(spec.title), aliases.join(QStringLiteral(" / ")));
        if (!spec.hint.isEmpty()) {
            toolTip += QStringLiteral("\n") + gt::ui::displayText(spec.hint);
        }
        commands.push_back({spec.key, spec.title, spec.group, iconKeyForCommand(spec.key), toolTip});
    }
    return commands;
}

void GeometryWorkbench::clearWorkspace() {
    if (objects_.empty()) {
        return;
    }
    if (QMessageBox::question(dialogParent_, QCoreApplication::translate("CGCS", "几何"), QCoreApplication::translate("CGCS", "清空全部几何对象及对应的结构刚体和连接？（可撤销）"))
        != QMessageBox::Yes) {
        return;
    }
    cancelSession();
    pushUndo();
    objects_.clear();
    appendLog(QCoreApplication::translate("CGCS", "已清空工作区。"));
    refreshAll();
    emit objectsChanged();
}

void GeometryWorkbench::buildRigidBodySettings() {
    auto* dialog = new QDialog();
    rigidSettings_ = dialog;
    dialog->setObjectName(QStringLiteral("rigidBodySettings"));
    dialog->setWindowTitle(QCoreApplication::translate("CGCS", "刚体设置"));
    dialog->setModal(false);
    auto* layout = new QVBoxLayout(dialog);
    layout->setContentsMargins(gt::ui::dp(12), gt::ui::dp(10), gt::ui::dp(12), gt::ui::dp(10));
    layout->setSpacing(gt::ui::dp(8));
    auto* form = new QFormLayout();
    form->setHorizontalSpacing(gt::ui::dp(8));
    form->setVerticalSpacing(gt::ui::dp(5));
    meshQualityCombo_ = new gt::ui::SmartComboBox(dialog);
    meshQualityCombo_->addItems({QStringLiteral("粗"), QStringLiteral("中"), QStringLiteral("细")});
    meshQualityCombo_->setCurrentIndex(1);
    form->addRow(QCoreApplication::translate("CGCS", "网格精度"), meshQualityCombo_);
    densitySpin_ = new gt::ui::SmartDoubleSpinBox(dialog);
    densitySpin_->setRange(0.0, 1.0e6);
    densitySpin_->setDecimals(2);
    densitySpin_->setValue(0.0);
    densitySpin_->setSuffix(QStringLiteral(" kg/m³"));
    densitySpin_->setToolTip(QCoreApplication::translate("CGCS", "新刚体的密度；0 表示不计质量，质量按网格体积 × 密度"));
    form->addRow(QCoreApplication::translate("CGCS", "密度"), densitySpin_);

    auto* anchorsHost = new QWidget(dialog);
    auto* anchorsGrid = new QGridLayout(anchorsHost);
    anchorsGrid->setContentsMargins(0, 0, 0, 0);
    anchorsGrid->setHorizontalSpacing(gt::ui::dp(6));
    anchorsGrid->setVerticalSpacing(gt::ui::dp(2));
    anchorVerticesCheck_ = new QCheckBox(QCoreApplication::translate("CGCS", "顶点"), anchorsHost);
    anchorVerticesCheck_->setChecked(true);
    anchorCircleCentersCheck_ = new QCheckBox(QCoreApplication::translate("CGCS", "圆心"), anchorsHost);
    anchorCircleCentersCheck_->setChecked(true);
    anchorEdgePointsCheck_ = new QCheckBox(QCoreApplication::translate("CGCS", "棱边等分点"), anchorsHost);
    anchorEdgePointsCheck_->setChecked(true);
    anchorFaceCentersCheck_ = new QCheckBox(QCoreApplication::translate("CGCS", "平面面心"), anchorsHost);
    anchorCentroidCheck_ = new QCheckBox(QCoreApplication::translate("CGCS", "质心"), anchorsHost);
    straightDivisionsSpin_ = new gt::ui::SmartSpinBox(anchorsHost);
    straightDivisionsSpin_->setRange(1, 50);
    straightDivisionsSpin_->setValue(1);
    straightDivisionsSpin_->setPrefix(QCoreApplication::translate("CGCS", "直边 "));
    straightDivisionsSpin_->setToolTip(QCoreApplication::translate("CGCS", "直线棱边等分数（1 = 只取端点）"));
    curvedDivisionsSpin_ = new gt::ui::SmartSpinBox(anchorsHost);
    curvedDivisionsSpin_->setRange(2, 144);
    curvedDivisionsSpin_->setValue(12);
    curvedDivisionsSpin_->setPrefix(QCoreApplication::translate("CGCS", "曲边 "));
    curvedDivisionsSpin_->setToolTip(QCoreApplication::translate("CGCS", "圆、样条等曲线棱边的等分数"));
    surfaceGridCombo_ = new gt::ui::SmartComboBox(anchorsHost);
    surfaceGridCombo_->addItems({QStringLiteral("曲面网格：关"), QStringLiteral("曲面网格：自动"), QStringLiteral("曲面网格：全部曲面")});
    surfaceGridCombo_->setCurrentIndex(1);
    surfaceGridCombo_->setToolTip(QCoreApplication::translate("CGCS", "自动：只对没有真实棱边的曲面（球、圆环、椭球）按 U×V 取点"));
    surfaceGridUSpin_ = new gt::ui::SmartSpinBox(anchorsHost);
    surfaceGridUSpin_->setRange(3, 144);
    surfaceGridUSpin_->setValue(12);
    surfaceGridUSpin_->setPrefix(QStringLiteral("U "));
    surfaceGridVSpin_ = new gt::ui::SmartSpinBox(anchorsHost);
    surfaceGridVSpin_->setRange(1, 72);
    surfaceGridVSpin_->setValue(6);
    surfaceGridVSpin_->setPrefix(QStringLiteral("V "));
    anchorsGrid->addWidget(anchorVerticesCheck_, 0, 0);
    anchorsGrid->addWidget(anchorCircleCentersCheck_, 0, 1);
    anchorsGrid->addWidget(anchorCentroidCheck_, 1, 0);
    anchorsGrid->addWidget(anchorFaceCentersCheck_, 1, 1);
    anchorsGrid->addWidget(anchorEdgePointsCheck_, 2, 0, 1, 2);
    anchorsGrid->addWidget(straightDivisionsSpin_, 3, 0);
    anchorsGrid->addWidget(curvedDivisionsSpin_, 3, 1);
    anchorsGrid->addWidget(surfaceGridCombo_, 4, 0, 1, 2);
    anchorsGrid->addWidget(surfaceGridUSpin_, 5, 0);
    anchorsGrid->addWidget(surfaceGridVSpin_, 5, 1);
    form->addRow(QCoreApplication::translate("CGCS", "子节点"), anchorsHost);
    layout->addLayout(form);
    anchorSummaryLabel_ = new QLabel(dialog);
    anchorSummaryLabel_->setWordWrap(true);
    anchorSummaryLabel_->setStyleSheet(QStringLiteral("color:#9fb3c4;"));
    layout->addWidget(anchorSummaryLabel_);
    auto* buttons = new QHBoxLayout();
    buttons->addStretch(1);
    auto* doneButton = new QPushButton(QCoreApplication::translate("CGCS", "完成"), dialog);
    doneButton->setAutoDefault(false);
    connect(doneButton, &QPushButton::clicked, dialog, &QDialog::accept);
    buttons->addWidget(doneButton);
    layout->addLayout(buttons);

    const auto anchorsChanged = [this]() {
        refreshStatus();
        refreshPreview();
    };
    for (QCheckBox* check : {anchorVerticesCheck_, anchorCircleCentersCheck_, anchorEdgePointsCheck_,
                             anchorFaceCentersCheck_, anchorCentroidCheck_}) {
        connect(check, &QCheckBox::toggled, this, anchorsChanged);
    }
    for (QSpinBox* spin : {straightDivisionsSpin_, curvedDivisionsSpin_, surfaceGridUSpin_, surfaceGridVSpin_}) {
        connect(spin, qOverload<int>(&QSpinBox::valueChanged), this, anchorsChanged);
    }
    connect(surfaceGridCombo_, &QComboBox::currentIndexChanged, this, anchorsChanged);
    connect(dialog, &QDialog::finished, this, [this]() {
        if (rigidBodySettings().toJson() != rigidSettingsBaseline_) {
            rigidSettingsBaseline_ = rigidBodySettings().toJson();
            emit rigidBodySettingsChanged();
        }
    });
    gt::ui::finalizeDialogWindow(dialog, dialogParent_, QSize(300, 0), 18, false);
    dialog->hide();
}

RigidBodySettings GeometryWorkbench::rigidBodySettings() const {
    RigidBodySettings settings;
    settings.meshQuality = meshQualityCombo_ != nullptr ? meshQualityCombo_->currentIndex() : 1;
    settings.density = densitySpin_ != nullptr ? densitySpin_->value() : 0.0;
    settings.anchors = anchorOptions();
    return settings;
}

void GeometryWorkbench::openRigidBodySettings() {
    if (rigidSettings_ == nullptr) {
        return;
    }
    rigidSettingsBaseline_ = rigidBodySettings().toJson();
    refreshStatus();
    rigidSettings_->show();
    rigidSettings_->raise();
    rigidSettings_->activateWindow();
}

void GeometryWorkbench::setWorkPlaneOrientation(int planeIndex) {
    if (planeCombo_ != nullptr && planeIndex >= 0 && planeIndex < planeCombo_->count()) {
        planeCombo_->setCurrentIndex(planeIndex);
    }
}

void GeometryWorkbench::setSnapModes(bool gridSnap, bool objectSnap) {
    gridSnapButton_->setChecked(gridSnap);
    objectSnapButton_->setChecked(objectSnap);
}

void GeometryWorkbench::setDynamicPlaneEnabled(bool enabled) {
    if (dynamicPlaneButton_ != nullptr) {
        dynamicPlaneButton_->setChecked(enabled);
    }
}

bool GeometryWorkbench::dynamicPlaneEnabled() const {
    return dynamicPlaneButton_ != nullptr && dynamicPlaneButton_->isChecked();
}

bool GeometryWorkbench::sessionFacePlane(QVector3D* origin, QVector3D* normal, QVector3D* u) const {
    if (!session_.active || !session_.face.active) {
        return false;
    }
    if (origin != nullptr) {
        *origin = session_.face.origin;
    }
    if (normal != nullptr) {
        *normal = session_.face.normal;
    }
    if (u != nullptr) {
        *u = session_.face.u;
    }
    return true;
}

void GeometryWorkbench::selectCommand(const QString& commandKey) {
    const CommandSpec* spec = findCommand(commandKey);
    if (spec == nullptr) {
        return;
    }
    currentCommand_ = spec->key;
    params_.clear();
    const QHash<QString, QVariant> remembered = lastValues_.value(spec->key);
    for (const ParamSpec& param : spec->params) {
        if (param.type != ParamType::Object && param.type != ParamType::Objects) {
            params_.insert(param.key, remembered.value(param.key, param.defaultValue));
        }
    }
}

// 当前命令的完整参数：数值类取 params_，对象类默认取已选对象（AutoCAD“先选后命令”），
// “删除源对象”取工具条开关。
QHash<QString, QVariant> GeometryWorkbench::collectParameterValues() const {
    QHash<QString, QVariant> values = params_;
    const CommandSpec* spec = findCommand(currentCommand_);
    if (spec == nullptr) {
        return values;
    }
    QList<int> usedBySingle;
    for (const ParamSpec& param : spec->params) {
        if (param.type == ParamType::PointList) {
            const QVariant value = values.value(param.key);
            if (value.typeId() == QMetaType::QString) {
                QList<QVector3D> points;
                QString error;
                if (parsePointList(value.toString(), &points, &error)) {
                    values.insert(param.key, QVariant::fromValue(points));
                } else {
                    values.insert(QStringLiteral("__error"), error);
                }
            }
        } else if (param.type == ParamType::Bool && param.key == QStringLiteral("delete")) {
            values.insert(param.key, deleteSourcesButton_ == nullptr || deleteSourcesButton_->isChecked());
        } else if (param.type == ParamType::Object || param.type == ParamType::Objects) {
            QList<int> ids;
            for (int id : selection_) {
                const WorkspaceObject* object = findObject(id);
                if (object == nullptr || !(maskOf(object->shape.kind()) & param.objectMask) || usedBySingle.contains(id)) {
                    continue;
                }
                ids.push_back(id);
                if (param.type == ParamType::Object) {
                    usedBySingle.push_back(id);
                    break;
                }
            }
            values.insert(param.key, QVariant::fromValue(ids));
        }
    }
    return values;
}

void GeometryWorkbench::submitCommandLine(const QString& text) {
    const QString command = text.trimmed();
    // 内置 AI：“AI”切换 AI 模式；“AI …”或“? …”强制交给 AI；AI 模式下（没有进行中的命令时）所有输入都交给 AI。
    if (command.compare(QStringLiteral("AI"), Qt::CaseInsensitive) == 0) {
        setAiMode(!aiMode());
        return;
    }
    static const QRegularExpression aiPrefix(QStringLiteral("^(?:AI[\\s:：]+|[?？]\\s*)"), QRegularExpression::CaseInsensitiveOption);
    if (const QRegularExpressionMatch match = aiPrefix.match(command); match.hasMatch() && command.size() > match.capturedLength()) {
        sendToAi(command.mid(match.capturedLength()));
        return;
    }
    if (aiMode() && !session_.active && !command.isEmpty()) {
        sendToAi(command);
        return;
    }
    if (session_.active) {
        // 命令进行中输入自然语言：结束当前命令，交给 AI。
        if (!sessionAcceptsKeyword(command) && routesToAi(command)) {
            sendToAi(command);
            return;
        }
        if (acceptSessionInput(command)) {
            return;
        }
        // 不是当前步骤的有效输入、却是命令名：切换到该命令。
        activateCommand(command);
        return;
    }
    if (command.isEmpty()) {
        if (aiMode()) {
            return;
        }
        const QString last = lastSessionCommand_.isEmpty() ? currentCommand_ : lastSessionCommand_;
        beginSession(last);
        return;
    }
    const QString upper = command.toUpper();
    if (upper == QStringLiteral("U") || upper == QStringLiteral("UNDO")) {
        undo();
        return;
    }
    if (upper == QStringLiteral("REDO")) {
        redo();
        return;
    }
    if (upper == QStringLiteral("Z") || upper == QStringLiteral("ZOOM")) {
        if (layer_ != nullptr) {
            layer_->fitAll();
        }
        return;
    }
    if (activateCommand(command)) {
        return;
    }
    if (routesToAi(command)) {
        sendToAi(command);
        return;
    }
    appendLog(QCoreApplication::translate("CGCS", "未知命令“%1”（自然语言描述可加前缀 AI 或 ? 交给 AI）。").arg(command), true);
}

const GeometryWorkbench::WorkspaceObject* GeometryWorkbench::findObject(int id) const {
    if (id < 0) {
        const auto it = retainedMeshes_.constFind(id);
        return it == retainedMeshes_.cend() ? nullptr : &it.value();
    }
    for (const WorkspaceObject& object : objects_) {
        if (object.id == id) {
            return &object;
        }
    }
    return nullptr;
}

qint64 GeometryWorkbench::nextRevision() {
    return ++revisionCounter_;
}

void GeometryWorkbench::rememberShape(const WorkspaceObject& object) {
    if (shapeHistory_.size() > 4000) {
        // 极少见：只留当前对象的版本。
        shapeHistory_.clear();
        for (const WorkspaceObject& current : objects_) {
            shapeHistory_.insert({current.id, current.revision}, current.shape);
        }
    }
    shapeHistory_.insert({object.id, object.revision}, object.shape);
}

solid::Shape GeometryWorkbench::shapeAtRevision(int objectId, qint64 revision) const {
    const auto it = shapeHistory_.constFind({objectId, revision});
    if (it != shapeHistory_.constEnd()) {
        return it.value();
    }
    const WorkspaceObject* object = findObject(objectId);
    return object != nullptr && object->revision == revision ? object->shape : solid::Shape();
}

int GeometryWorkbench::addObject(const solid::Shape& shape, const QString& baseName) {
    WorkspaceObject object;
    object.id = nextId_++;
    object.name = QStringLiteral("%1%2").arg(baseName).arg(object.id);
    object.shape = shape;
    object.revision = nextRevision();
    objects_.push_back(object);
    rememberShape(object);
    return object.id;
}

void GeometryWorkbench::replaceObject(int id, const solid::Shape& shape) {
    for (WorkspaceObject& object : objects_) {
        if (object.id == id) {
            object.shape = shape;
            object.revision = nextRevision();
            rememberShape(object);
        }
    }
}

void GeometryWorkbench::removeObjects(const QList<int>& ids) {
    std::erase_if(objects_, [&ids](const WorkspaceObject& object) { return ids.contains(object.id); });
}

void GeometryWorkbench::pushUndo() {
    // 撤销分组内只记第一次修改前的状态。
    if (undoGroupDepth_ > 0) {
        if (undoGroupPushed_) {
            return;
        }
        undoGroupPushed_ = true;
    }
    if (undoPushHandler_) {
        undoPushHandler_();
        return;
    }
    undoStack_.push_back(Snapshot{objects_, nextId_});
    if (undoStack_.size() > 60) {
        undoStack_.erase(undoStack_.begin());
    }
    redoStack_.clear();
}

bool GeometryWorkbench::undo() {
    if (undoHandler_) {
        cancelSession();
        return undoHandler_();
    }
    if (undoStack_.empty()) {
        appendLog(QCoreApplication::translate("CGCS", "没有可撤销的操作。"));
        return false;
    }
    redoStack_.push_back(Snapshot{objects_, nextId_});
    objects_ = undoStack_.back().objects;
    nextId_ = undoStack_.back().nextId;
    undoStack_.pop_back();
    appendLog(QCoreApplication::translate("CGCS", "已撤销。"));
    refreshAll();
    emit objectsChanged();
    return true;
}

bool GeometryWorkbench::redo() {
    if (redoHandler_) {
        cancelSession();
        return redoHandler_();
    }
    if (redoStack_.empty()) {
        appendLog(QCoreApplication::translate("CGCS", "没有可重做的操作。"));
        return false;
    }
    undoStack_.push_back(Snapshot{objects_, nextId_});
    objects_ = redoStack_.back().objects;
    nextId_ = redoStack_.back().nextId;
    redoStack_.pop_back();
    appendLog(QCoreApplication::translate("CGCS", "已重做。"));
    refreshAll();
    emit objectsChanged();
    return true;
}

void GeometryWorkbench::setUndoHandlers(std::function<void()> push, std::function<bool()> undo, std::function<bool()> redo) {
    undoPushHandler_ = std::move(push);
    undoHandler_ = std::move(undo);
    redoHandler_ = std::move(redo);
    undoStack_.clear();
    redoStack_.clear();
}

GeometryWorkbench::Snapshot GeometryWorkbench::snapshot() const {
    return Snapshot{objects_, nextId_};
}

void GeometryWorkbench::restoreSnapshot(const Snapshot& snapshot) {
    cancelSession();
    objects_ = snapshot.objects;
    nextId_ = snapshot.nextId;
    for (const WorkspaceObject& object : objects_) {
        rememberShape(object);
    }
    refreshAll();
    emit objectsChanged();
}

int GeometryWorkbench::addLinkedObject(const solid::Shape& shape, const QString& name) {
    WorkspaceObject object;
    object.id = nextId_++;
    object.name = name;
    object.shape = shape;
    object.revision = nextRevision();
    objects_.push_back(object);
    rememberShape(object);
    return object.id;
}

qint64 GeometryWorkbench::replaceObjectShape(int id, const solid::Shape& shape) {
    for (WorkspaceObject& object : objects_) {
        if (object.id == id) {
            object.shape = shape;
            object.revision = nextRevision();
            rememberShape(object);
            return object.revision;
        }
    }
    return 0;
}

void GeometryWorkbench::removeObjectsExternally(const QList<int>& ids) {
    if (session_.active) {
        cancelSession();
    }
    removeObjects(ids);
}

void GeometryWorkbench::renameObject(int id, const QString& name) {
    for (WorkspaceObject& object : objects_) {
        if (object.id == id) {
            object.name = name;
        }
    }
}

void GeometryWorkbench::setObjectBodyNode(int id, int nodeId) {
    for (WorkspaceObject& object : objects_) {
        if (object.id == id) {
            object.bodyNodeId = nodeId;
        }
    }
}

void GeometryWorkbench::refreshRetainedMeshes(const gt::model::GuiModel* model) {
    // 在关联同步和网格转实体之后调用。临时对象没有 CAD 形体，只把选择映射回结构刚体。
    retainedMeshes_.clear();
    if (model) {
        for (const auto& body : model->generalizedNodes()) {
            if (body.id <= 0 || !body.geometryLink.isEmpty() || body.meshVertices.empty() || body.meshFaces.empty()) continue;
            const int id = GeometryViewLayer::retainedMeshId(body.id);
            auto& object = retainedMeshes_[id];
            object.id = id;
            object.name = body.name;
            object.bodyNodeId = body.id;
        }
    }
    // 删除、重载或成功转成实体后，不保留已经失效的临时选择。
    if (std::any_of(selection_.cbegin(), selection_.cend(), [this](int id) {
            return id < 0 && !retainedMeshes_.contains(id);
        })) refreshAll();
}

void GeometryWorkbench::refreshBodyProperties(const gt::model::GuiModel& model) {
    bool redraw = false;
    for (WorkspaceObject& object : objects_) {
        if (object.bodyNodeId <= 0) continue;
        const auto* body = model.findGeneralizedNode(object.bodyNodeId);
        if (!body) continue;
        redraw |= object.appearance != body->appearance || object.density < 0.;
        object.appearance = body->appearance;
        object.collision = body->collision;
        object.density = body->density;
    }
    for (auto& object : retainedMeshes_) {
        if (const auto* body = model.findGeneralizedNode(object.bodyNodeId)) {
            object.appearance = body->appearance;
            object.collision = body->collision;
            object.density = body->density;
        }
    }
    // 显示缓存不参与形体版本管理，不应触发重建或使分析结果失效。
    if (redraw) refreshPreview();
}

void GeometryWorkbench::finishExternalChanges() {
    snapPointsValid_ = false;
    refreshAll();
    emit objectsChanged();
}

void GeometryWorkbench::appendLog(const QString& text, bool error) {
    appendLogLine(commandLogPrefix_ + text, error ? QStringLiteral("#ff8a7a") : QStringLiteral("#b9c6d2"));
}

void GeometryWorkbench::clearCommandLog() {
    if (logView_ == nullptr) {
        return;
    }
    logView_->clear();
    // AI 正在执行：实时行照常留在最后。
    if (aiAgent_ != nullptr && aiAgent_->busy() && !aiLiveText_.isEmpty()) {
        writeAiLiveLine();
    }
}

void GeometryWorkbench::appendCommandLog(const QString& text, bool error) {
    appendLog(text, error);
}

void GeometryWorkbench::setCommandLogPrefix(const QString& prefix) {
    commandLogPrefix_ = prefix;
}

void GeometryWorkbench::appendLogLine(const QString& text, const QString& color) {
    if (logView_ == nullptr) {
        return;
    }
    // 实时行始终留在最后：先拿掉，写完新行再放回。
    const bool live = !aiLiveText_.isEmpty();
    if (live) {
        removeAiLiveLine();
    }
    const QString stamp = QTime::currentTime().toString(QStringLiteral("HH:mm:ss"));
    logView_->appendHtml(QStringLiteral("<span style='color:%1'>%2 %3</span>").arg(color, stamp, logHtml(text)));
    if (live) {
        writeAiLiveLine();
    }
}

namespace {
constexpr int kLiveLineState = 7;  // 命令历史中实时行所在块的 userState

}

// 命令历史一条记录的 HTML：多行内容在同一块里换行，后续行缩进。
QString GeometryWorkbench::logHtml(const QString& text) {
    QString html = text.toHtmlEscaped();
    html.replace(QStringLiteral("\r\n"), QStringLiteral("\n"));
    html.replace(QLatin1Char('\n'), QStringLiteral("<br>&nbsp;&nbsp;&nbsp;&nbsp;"));
    return html;
}

void GeometryWorkbench::removeAiLiveLine() {
    if (logView_ == nullptr) {
        return;
    }
    QTextDocument* document = logView_->document();
    const QTextBlock last = document->lastBlock();
    if (!last.isValid() || last.userState() != kLiveLineState) {
        return;
    }
    const QTextBlock previous = last.previous();
    QTextCursor cursor(document);
    cursor.setPosition(previous.isValid() ? previous.position() + previous.length() - 1 : last.position());
    cursor.movePosition(QTextCursor::End, QTextCursor::KeepAnchor);
    cursor.removeSelectedText();
    document->lastBlock().setUserState(-1);
}

void GeometryWorkbench::writeAiLiveLine() {
    const QString stamp = QTime::currentTime().toString(QStringLiteral("HH:mm:ss"));
    logView_->appendHtml(QStringLiteral("<span style='color:#7d8b98'>%1 AI · %2</span>").arg(stamp, logHtml(aiLiveText_)));
    logView_->document()->lastBlock().setUserState(kLiveLineState);
}

void GeometryWorkbench::setAiLiveLine(const QString& text) {
    if (logView_ == nullptr) {
        return;
    }
    removeAiLiveLine();
    aiLiveText_ = text;
    if (!aiLiveText_.isEmpty()) {
        writeAiLiveLine();
    }
}

// 每轮的思考，按句分行：默认只留开头 2 句与结尾 3 句（中间注明略去几句），菜单可改为显示全部。
void GeometryWorkbench::appendAiThought(const QString& reasoning, double seconds) {
    constexpr qsizetype kHead = 2;
    constexpr qsizetype kTail = 3;
    const QString duration = seconds < 10.0 ? QString::number(seconds, 'f', 1) : QString::number(qRound(seconds));
    QStringList lines = gt::ai::thinkingLines(reasoning);
    if (!aiShowFullReasoning_) {
        for (QString& line : lines) {
            line = gt::ai::briefLine(line, 100);
        }
        if (lines.size() > kHead + kTail) {
            const qsizetype omitted = lines.size() - kHead - kTail;
            lines = lines.mid(0, kHead) + QStringList{QCoreApplication::translate("CGCS", "……（略去 %1 句，AI 按钮菜单可显示完整思考过程）").arg(omitted)}
                    + lines.mid(lines.size() - kTail);
        }
    }
    appendLogLine(QCoreApplication::translate("CGCS", "AI 思考 %1 s：\n%2").arg(duration, lines.join(QLatin1Char('\n'))), QStringLiteral("#8fa0ae"));
}

// —— 内置 AI ——

// 交给 AI 的输入：不是命令名，含汉字，或是至少三个词的句子（英文描述）。
bool GeometryWorkbench::routesToAi(const QString& input) const {
    if (input.isEmpty() || findCommand(input) != nullptr) {
        return false;
    }
    for (const QChar ch : input) {
        if (ch.unicode() >= 0x4E00 && ch.unicode() <= 0x9FFF) {
            return true;
        }
    }
    int words = 0;
    for (const QString& word : input.split(QRegularExpression(QStringLiteral("\\s+")), Qt::SkipEmptyParts)) {
        if (word.size() >= 2 && std::any_of(word.begin(), word.end(), [](QChar ch) { return ch.isLetter(); })) {
            ++words;
        }
    }
    return words >= 3;
}

// 当前步骤认得的选项（字母或选项名、“全部”），这些输入不能交给 AI。
bool GeometryWorkbench::sessionAcceptsKeyword(const QString& input) const {
    const ix::Step* step = currentStep();
    if (step == nullptr) {
        return false;
    }
    const QString upper = input.toUpper();
    for (const ix::StepOption& option : step->options) {
        if (upper == option.letter.toUpper() || input == option.label || input.compare(gt::ui::displayText(option.label), Qt::CaseInsensitive) == 0) {
            return true;
        }
    }
    return (step->kind == ix::StepKind::SelectOne || step->kind == ix::StepKind::SelectMany)
           && (upper == QStringLiteral("ALL") || input == QStringLiteral("全部"));
}

void GeometryWorkbench::sendToAi(const QString& instruction) {
    const QString text = instruction.trimmed();
    if (text.isEmpty()) {
        return;
    }
    if (aiAgent_->busy()) {
        appendAiMessage(gt::ai::SolidModelingAgent::Role::Error, QStringLiteral("正在执行上一条指令，请稍候，或按 Esc 停止。"));
        return;
    }
    if (session_.active) {
        cancelSession();
    }
    if (!solid::kernelAvailable()) {
        appendAiMessage(gt::ai::SolidModelingAgent::Role::Error, QStringLiteral("当前构建未启用 OpenCASCADE，无法建模。"));
        return;
    }
    aiAgent_->send(text);
}

void GeometryWorkbench::appendAiMessage(gt::ai::SolidModelingAgent::Role role, const QString& text) {
    using Role = gt::ai::SolidModelingAgent::Role;
    switch (role) {
    case Role::User:
        appendLogLine(QCoreApplication::translate("CGCS", "AI 指令 › %1").arg(text), QStringLiteral("#8fc1ff"));
        break;
    case Role::Assistant:
        appendLogLine(QStringLiteral("AI：%1").arg(text), QStringLiteral("#a6e3b8"));
        break;
    case Role::Progress:
        appendLogLine(QStringLiteral("AI · %1").arg(text), QStringLiteral("#d9a441"));
        break;
    case Role::Error:
        appendLogLine(QStringLiteral("AI：%1").arg(text), QStringLiteral("#ff8a7a"));
        break;
    }
}

void GeometryWorkbench::refreshAiState() {
    const bool busy = aiAgent_ != nullptr && aiAgent_->busy();
    if (aiStopButton_ != nullptr) {
        aiStopButton_->setVisible(busy);
    }
    refreshSessionPrompt();
}

void GeometryWorkbench::setSelectedObjectIds(const QList<int>& ids) {
    selection_.clear();
    for (int id : ids) {
        if (findObject(id) != nullptr && !selection_.contains(id)) {
            selection_.push_back(id);
        }
    }
    if (!session_.active && layer_ != nullptr) {
        QSet<int> idSet;
        for (int id : selection_) {
            idSet.insert(id);
        }
        layer_->setSelectedIds(idSet);
    }
    refreshStatus();
    refreshPreview();
}

bool GeometryWorkbench::executeCommand(const QString& commandKey, const QHash<QString, QVariant>& values, QString* message) {
    const CommandSpec* spec = findCommand(commandKey);
    QString note;
    const auto fail = [&](const QString& text) {
        appendLog(QStringLiteral("%1：%2").arg(spec != nullptr ? spec->title : commandKey, text), true);
        if (message != nullptr) {
            *message = text;
        }
        return false;
    };
    if (spec == nullptr) {
        return fail(QStringLiteral("未知命令。"));
    }
    for (const auto& param : spec->params) {
        if (param.type != ParamType::Object && param.type != ParamType::Objects) continue;
        for (int id : variantIds(values, param.key)) {
            if (id < 0) return fail(gt::ui::isEnglish() ? QStringLiteral("Edit retained meshes in Structure.")
                                                       : QStringLiteral("请在结构区编辑保留原网格的刚体。"));
        }
    }
    if (!solid::kernelAvailable()) {
        return fail(QStringLiteral("当前构建未启用 OpenCASCADE。"));
    }
    if (session_.active && !session_.executing) {
        // 外部直接执行命令（参数面板“执行”、脚本）时结束进行中的交互。
        endSession();
    }
    const QString key = spec->key;
    const auto d = [&values](const QString& name, double fallback = 0.0) { return variantDouble(values, name, fallback); };
    const auto shapesOf = [this](const QList<int>& ids, std::vector<solid::Shape>* shapes) {
        for (int id : ids) {
            if (const WorkspaceObject* object = findObject(id)) {
                shapes->push_back(object->shape);
            }
        }
    };

    // —— 生成新对象的命令（基本实体、轮廓、路径）——
    bool isCreation = false;
    const solid::Result created = createShapeFromValues(key, values, &isCreation);
    if (isCreation) {
        if (!created.ok()) {
            return fail(created.error);
        }
        pushUndo();
        const int id = addObject(created.shape, spec->title);
        const solid::Properties props = solid::properties(created.shape);
        note = created.shape.kind() == solid::ShapeKind::Solid
                   ? QCoreApplication::translate("CGCS", "已创建 %1（体积 %2 m³）").arg(findObject(id)->name, formatNumber(props.volume))
                   : QCoreApplication::translate("CGCS", "已创建%1 %2").arg(solid::kindLabel(created.shape.kind()), findObject(id)->name);
        setSelectedObjectIds({id});
        lastResultIds_ = {id};
        if (layer_ != nullptr) {
            layer_->ensureVisible(props.boundsMin, props.boundsMax);
        }
        appendLog(QStringLiteral("%1：%2").arg(spec->title, note));
        if (message != nullptr) {
            *message = note;
        }
        emit objectsChanged();
        return true;
    }

    // —— 作用于已有对象的命令 ——
    struct Change {
        QList<int> removed;
        std::vector<std::pair<int, solid::Shape>> replaced;
        struct NewObject {
            solid::Shape shape;
            QString name;
            gt::rendering::AssetAppearance appearance;
            gt::model::CollisionProxy collision;
            double density = -1.;
            NewObject(const solid::Shape& value, const QString& label, const WorkspaceObject* source = nullptr)
                : shape(value), name(label) {
                if (source) {
                    appearance = source->appearance;
                    collision = source->collision;
                    density = source->density;
                }
            }
        };
        std::vector<NewObject> added;
    } change;
    const bool deleteSources = variantBool(values, QStringLiteral("delete"), true);
    QString regionNote;

    if (key == QStringLiteral("extrude") || key == QStringLiteral("revolve")) {
        const QList<int> ids = variantIds(values, QStringLiteral("profiles"));
        if (ids.isEmpty()) {
            return fail(QCoreApplication::translate("CGCS", "请先勾选要%1的轮廓。").arg(spec->title));
        }
        for (int id : ids) {
            const WorkspaceObject* object = findObject(id);
            if (object == nullptr) {
                continue;
            }
            solid::Result result;
            if (key == QStringLiteral("extrude")) {
                const bool custom = variantInt(values, QStringLiteral("dirMode"), 0) == 1;
                const QVector3D direction = variantVector(values, QStringLiteral("dir"), kUp);
                result = solid::extrude(object->shape, d(QStringLiteral("h")), d(QStringLiteral("taper")), custom ? &direction : nullptr);
            } else {
                result = solid::revolve(object->shape, variantVector(values, QStringLiteral("axisPoint"), QVector3D()),
                                        variantVector(values, QStringLiteral("axisDir"), kUp), d(QStringLiteral("angle"), 360.0));
            }
            if (!result.ok()) {
                return fail(QStringLiteral("%1：%2").arg(object->name, result.error));
            }
            change.added.emplace_back(result.shape, spec->title);
            if (deleteSources) {
                change.removed.push_back(id);
            }
        }
    } else if (key == QStringLiteral("sweep")) {
        const QList<int> profile = variantIds(values, QStringLiteral("profile"));
        const QList<int> path = variantIds(values, QStringLiteral("path"));
        const WorkspaceObject* profileObject = profile.isEmpty() ? nullptr : findObject(profile.front());
        const WorkspaceObject* pathObject = path.isEmpty() ? nullptr : findObject(path.front());
        if (profileObject == nullptr || pathObject == nullptr) {
            return fail(QStringLiteral("扫掠需要选择一个轮廓和一条路径。"));
        }
        const solid::Result result = solid::sweep(profileObject->shape, pathObject->shape, variantBool(values, QStringLiteral("align"), true),
                                                  variantBool(values, QStringLiteral("frenet"), false));
        if (!result.ok()) {
            return fail(result.error);
        }
        change.added.emplace_back(result.shape, spec->title);
        if (deleteSources) {
            change.removed = {profileObject->id, pathObject->id};
        }
    } else if (key == QStringLiteral("loft")) {
        const QList<int> ids = variantIds(values, QStringLiteral("profiles"));
        std::vector<solid::Shape> profiles;
        shapesOf(ids, &profiles);
        const solid::Result result = solid::loft(profiles, variantBool(values, QStringLiteral("ruled"), false));
        if (!result.ok()) {
            return fail(result.error);
        }
        change.added.emplace_back(result.shape, spec->title);
        if (deleteSources) {
            change.removed = ids;
        }
    } else if (key == QStringLiteral("union") || key == QStringLiteral("intersect")) {
        const QList<int> ids = variantIds(values, QStringLiteral("solids"));
        std::vector<solid::Shape> shapes;
        shapesOf(ids, &shapes);
        if (ids.size() < 2 || shapes.size() != std::size_t(ids.size()) || QSet<int>(ids.begin(),ids.end()).size() != ids.size())
            return fail(QStringLiteral("请选择至少两个不同的有效对象。"));
        const solid::Result result = key == QStringLiteral("union") ? solid::booleanUnion(shapes) : solid::booleanIntersect(shapes);
        if (!result.ok()) {
            return fail(result.error);
        }
        if (result.shape.kind() == solid::ShapeKind::Profile) {
            // 面域的结果可能不相连，每块一个面域。
            for (const solid::Shape& part : solid::profileParts(result.shape)) {
                change.added.emplace_back(part, QStringLiteral("面域"));
            }
        } else {
            // 保留第一实体的身份、外观及其关联节点。
            change.replaced.emplace_back(ids.front(), result.shape);
        }
        change.removed = ids;
        if (!change.replaced.empty()) change.removed.removeAll(ids.front());
    } else if (key == QStringLiteral("subtract")) {
        const QList<int> baseIds = variantIds(values, QStringLiteral("base"));
        QList<int> toolIds = variantIds(values, QStringLiteral("tools"));
        if (baseIds.isEmpty()) {
            return fail(QStringLiteral("请选择被减实体。"));
        }
        toolIds.removeAll(baseIds.front());
        std::vector<solid::Shape> tools;
        shapesOf(toolIds, &tools);
        const WorkspaceObject* base = findObject(baseIds.front());
        if (base == nullptr || tools.empty()) {
            return fail(QStringLiteral("请勾选至少一个要减去的对象（不能是被减对象本身）。"));
        }
        const solid::Result result = solid::booleanSubtract(base->shape, tools);
        if (!result.ok()) {
            return fail(result.error);
        }
        const std::vector<solid::Shape> parts =
            result.shape.kind() == solid::ShapeKind::Profile ? solid::profileParts(result.shape) : std::vector<solid::Shape>{result.shape};
        change.replaced.emplace_back(base->id, parts.front());
        for (std::size_t index = 1; index < parts.size(); ++index) {
            change.added.emplace_back(parts[index], base->name + QStringLiteral("-"), base);
        }
        change.removed = toolIds;
    } else if (key == QStringLiteral("move") || key == QStringLiteral("copy") || key == QStringLiteral("rotate")
               || key == QStringLiteral("mirror") || key == QStringLiteral("scale")) {
        const QList<int> ids = variantIds(values, QStringLiteral("objects"));
        if (ids.isEmpty()) {
            return fail(QStringLiteral("请先勾选对象。"));
        }
        for (int id : ids) {
            const WorkspaceObject* object = findObject(id);
            if (object == nullptr) {
                continue;
            }
            solid::Result result;
            bool keepOriginal = false;
            if (key == QStringLiteral("move") || key == QStringLiteral("copy")) {
                result = solid::translated(object->shape, variantVector(values, QStringLiteral("delta"), QVector3D()));
                keepOriginal = key == QStringLiteral("copy");
            } else if (key == QStringLiteral("rotate")) {
                result = solid::rotated(object->shape, variantVector(values, QStringLiteral("point"), QVector3D()),
                                        variantVector(values, QStringLiteral("axis"), kUp), d(QStringLiteral("angle")));
                keepOriginal = variantBool(values, QStringLiteral("copy"), false);
            } else if (key == QStringLiteral("mirror")) {
                result = solid::mirrored(object->shape, variantVector(values, QStringLiteral("point"), QVector3D()),
                                         variantVector(values, QStringLiteral("normal"), QVector3D(1.0f, 0.0f, 0.0f)));
                keepOriginal = variantBool(values, QStringLiteral("keep"), true);
            } else {
                result = solid::scaled(object->shape, variantVector(values, QStringLiteral("point"), QVector3D()), d(QStringLiteral("factor"), 1.0));
            }
            if (!result.ok()) {
                return fail(QStringLiteral("%1：%2").arg(object->name, result.error));
            }
            if (keepOriginal) {
                change.added.emplace_back(result.shape, object->name + QStringLiteral("-"), object);
            } else {
                change.replaced.emplace_back(id, result.shape);
            }
        }
    } else if (key == QStringLiteral("array")) {
        const QList<int> ids = variantIds(values, QStringLiteral("objects"));
        if (ids.isEmpty()) {
            return fail(QStringLiteral("请先勾选要阵列的对象。"));
        }
        if (QSet<int>(ids.begin(),ids.end()).size() != ids.size())
            return fail(QStringLiteral("阵列对象不能重复。"));
        const int count = std::max(2, variantInt(values, QStringLiteral("count"), 4));
        const bool polar = variantInt(values, QStringLiteral("mode"), 0) == 1;
        const double totalAngle = d(QStringLiteral("angle"), 360.0);
        const double stepAngle = std::abs(std::abs(totalAngle) - 360.0) < 1.0e-9 ? totalAngle / count : totalAngle / (count - 1);
        std::vector<solid::Shape> fuseShapes;
        for (int id : ids) {
            const WorkspaceObject* object = findObject(id);
            if (object == nullptr) {
                continue;
            }
            if (object->shape.kind() == solid::ShapeKind::Solid) {
                fuseShapes.push_back(object->shape);
            }
            for (int k = 1; k < count; ++k) {
                const solid::Result result =
                    polar ? solid::rotated(object->shape, variantVector(values, QStringLiteral("center"), QVector3D()),
                                           variantVector(values, QStringLiteral("axis"), kUp), stepAngle * k)
                          : solid::translated(object->shape, variantVector(values, QStringLiteral("delta"), QVector3D()) * static_cast<float>(k));
                if (!result.ok()) {
                    return fail(result.error);
                }
                if (object->shape.kind() == solid::ShapeKind::Solid) {
                    fuseShapes.push_back(result.shape);
                }
                change.added.emplace_back(result.shape, object->name + QStringLiteral("-"), object);
            }
        }
        if (variantBool(values, QStringLiteral("fuse"), false) && fuseShapes.size() >= 2) {
            const solid::Result fused = solid::booleanUnion(fuseShapes);
            if (!fused.ok()) {
                return fail(fused.error);
            }
            std::erase_if(change.added, [](const auto& entry) { return entry.shape.kind() == solid::ShapeKind::Solid; });
            for (int id : ids) {
                if (const WorkspaceObject* object = findObject(id); object != nullptr && object->shape.kind() == solid::ShapeKind::Solid) {
                    if (change.replaced.empty()) change.replaced.emplace_back(id, fused.shape);
                    else change.removed.push_back(id);
                }
            }
        }
    } else if (key == QStringLiteral("fillet") || key == QStringLiteral("chamfer")) {
        const QList<int> ids = variantIds(values, QStringLiteral("solids"));
        if (ids.isEmpty()) {
            return fail(QStringLiteral("请先勾选实体。"));
        }
        for (int id : ids) {
            const WorkspaceObject* object = findObject(id);
            if (object == nullptr) {
                continue;
            }
            const solid::Result result = key == QStringLiteral("fillet") ? solid::fillet(object->shape, d(QStringLiteral("r")))
                                                                        : solid::chamfer(object->shape, d(QStringLiteral("d")));
            if (!result.ok()) {
                return fail(QStringLiteral("%1：%2").arg(object->name, result.error));
            }
            change.replaced.emplace_back(id, result.shape);
        }
    } else if (key == QStringLiteral("shell")) {
        const QList<int> ids = variantIds(values, QStringLiteral("solid"));
        const WorkspaceObject* object = ids.isEmpty() ? nullptr : findObject(ids.front());
        if (object == nullptr) {
            return fail(QStringLiteral("请选择要抽壳的实体。"));
        }
        const solid::Result result = solid::shell(object->shape, d(QStringLiteral("t")), variantInt(values, QStringLiteral("open"), 1));
        if (!result.ok()) {
            return fail(result.error);
        }
        change.replaced.emplace_back(object->id, result.shape);
    } else if (key == QStringLiteral("slice")) {
        const QList<int> ids = variantIds(values, QStringLiteral("solids"));
        if (ids.isEmpty()) {
            return fail(QStringLiteral("请先选择要剖切的实体。"));
        }
        solid::SliceTool tool;
        QString toolError;
        if (!sliceToolFromParams(values, &tool, &toolError)) {
            return fail(toolError);
        }
        // keep：0 正侧 1 负侧 2 两侧都保留 3 保留 sidePoint 所在一侧（AutoCAD“在所需的侧面上指定点”）。
        int keep = variantInt(values, QStringLiteral("keep"), 0);
        if (keep == 3) {
            if (!values.contains(QStringLiteral("sidePoint"))) {
                return fail(QStringLiteral("没有指定要保留的一侧。"));
            }
            const int side = solid::sliceSide(tool, variantVector(values, QStringLiteral("sidePoint"), QVector3D()), 1.0e-7);
            if (side == 0) {
                return fail(QStringLiteral("指定的点在剖切面上，无法判断要保留哪一侧。"));
            }
            keep = side > 0 ? 0 : 1;
        }
        QStringList untouched;
        for (int id : ids) {
            const WorkspaceObject* object = findObject(id);
            if (object == nullptr || object->shape.kind() != solid::ShapeKind::Solid) {
                continue;
            }
            const solid::SliceParts parts = solid::slice(object->shape, tool);
            if (!parts.ok()) {
                return fail(QStringLiteral("%1：%2").arg(object->name, parts.error));
            }
            if (parts.positive.isNull() || parts.negative.isNull()) {
                // 剖切面没有穿过：AutoCAD 同样保留原实体不动。
                untouched.push_back(object->name);
                continue;
            }
            if (keep == 2) {
                change.replaced.emplace_back(id, parts.positive);
                change.added.emplace_back(parts.negative, object->name + QStringLiteral("-"), object);
            } else {
                change.replaced.emplace_back(id, keep == 0 ? parts.positive : parts.negative);
            }
        }
        if (change.replaced.empty()) {
            return fail(QStringLiteral("剖切面没有穿过所选实体。"));
        }
        if (!untouched.isEmpty()) {
            appendLog(QCoreApplication::translate("CGCS", "剖切：%1 与剖切面不相交，保持不变。").arg(untouched.join(QStringLiteral("、"))));
        }
    } else if (key == QStringLiteral("trim")) {
        // 修剪（AutoCAD TRIM）：target 为单击 {id, point}、栏选 {fence}、窗交 {corners}、拖框 {rect, crossing}、
        // 删除 {erase} 或 "undo"（放弃本命令中的上一次修剪）。不改动时仍返回成功，命令继续。
        const auto noChange = [&](const QString& text) {
            appendLog(QStringLiteral("%1：%2").arg(spec->title, text));
            if (message != nullptr) {
                *message = text;
            }
            return true;
        };
        const QVariant target = values.value(QStringLiteral("target"));
        if (target.typeId() == QMetaType::QString && target.toString() == QStringLiteral("undo")) {
            const int done = session_.values.value(QStringLiteral("__trims")).toInt();
            if (done <= 0) {
                return noChange(QStringLiteral("没有可放弃的修剪。"));
            }
            session_.values.insert(QStringLiteral("__trims"), done - 1);
            undo();
            return true;
        }
        const QVariantMap request = target.toMap();
        if (request.contains(QStringLiteral("erase"))) {
            change.removed = request.value(QStringLiteral("erase")).value<QList<int>>();
            if (change.removed.isEmpty()) {
                return noChange(QStringLiteral("没有选择要删除的对象。"));
            }
        } else {
            // 快速模式：与任何边都不相交的对象整条删掉（AutoCAD 快速模式）；标准模式：与剪切边不相交的对象不动。
            const bool standard = variantInt(values, QStringLiteral("mode"), 0) == 1;
            const auto trimmable = [standard](const TrimSplit& split) {
                return split.pieces.ok() && !split.pieces.pieces.empty() && (!standard || split.pieces.pieces.size() > 1);
            };
            QMap<int, std::vector<bool>> keep;
            QMap<int, TrimSplit> splits;
            if (request.contains(QStringLiteral("id"))) {
                const int id = request.value(QStringLiteral("id")).toInt();
                const WorkspaceObject* object = findObject(id);
                if (object == nullptr || object->shape.kind() != solid::ShapeKind::Path) {
                    return fail(QStringLiteral("只能修剪路径（直线、多段线、圆弧、圆、样条）。"));
                }
                const TrimSplit split = trimSplit(id, values);
                if (!split.pieces.ok()) {
                    return fail(QStringLiteral("%1：%2").arg(object->name, split.pieces.error));
                }
                if (!trimmable(split)) {
                    return noChange(QCoreApplication::translate("CGCS", "%1 与剪切边不相交。").arg(object->name));
                }
                std::vector<bool> flags(split.pieces.pieces.size(), true);
                flags[static_cast<std::size_t>(nearestTrimPiece(split, request.value(QStringLiteral("point")).value<QVector3D>()))] = false;
                keep.insert(id, flags);
                splits.insert(id, split);
            } else {
                // 栏选：与栏选线相交的段；窗交：与框相交的段；窗口（从左向右拖）：完全在框内的段。均按屏幕判断。
                QPolygonF fence;
                QRectF box;
                bool crossingBox = true;
                if (request.contains(QStringLiteral("fence"))) {
                    for (const QVector3D& point : request.value(QStringLiteral("fence")).value<QList<QVector3D>>()) {
                        fence << layer_->worldToScreen(point);
                    }
                } else if (request.contains(QStringLiteral("corners"))) {
                    const QList<QVector3D> corners = request.value(QStringLiteral("corners")).value<QList<QVector3D>>();
                    if (corners.size() == 2) {
                        box = QRectF(layer_->worldToScreen(corners[0]), layer_->worldToScreen(corners[1])).normalized();
                    }
                } else if (request.contains(QStringLiteral("rect"))) {
                    box = request.value(QStringLiteral("rect")).toRectF();
                    crossingBox = request.value(QStringLiteral("crossing")).toBool();
                }
                if ((fence.size() < 2 && box.isEmpty()) || layer_ == nullptr) {
                    return fail(QStringLiteral("没有指定要修剪的对象。"));
                }
                for (const WorkspaceObject& object : objects_) {
                    if (!object.visible || object.shape.kind() != solid::ShapeKind::Path) {
                        continue;
                    }
                    const TrimSplit split = trimSplit(object.id, values);
                    if (!trimmable(split)) {
                        continue;
                    }
                    std::vector<bool> flags(split.pieces.pieces.size(), true);
                    bool any = false;
                    for (std::size_t piece = 0; piece < split.polylines.size() && piece < flags.size(); ++piece) {
                        bool hit = false;
                        bool inside = true;
                        bool hasPoints = false;
                        for (const auto& polyline : split.polylines[piece]) {
                            for (std::size_t index = 0; index < polyline.size(); ++index) {
                                const QPointF b = layer_->worldToScreen(polyline[index]);
                                hasPoints = true;
                                inside = inside && box.contains(b);
                                if (index == 0) {
                                    continue;
                                }
                                const QPointF a = layer_->worldToScreen(polyline[index - 1]);
                                if (fence.size() >= 2) {
                                    for (int edge = 1; edge < fence.size() && !hit; ++edge) {
                                        hit = segmentsCross(a, b, fence[edge - 1], fence[edge]);
                                    }
                                } else if (crossingBox) {
                                    hit = hit || segmentTouchesRect(a, b, box);
                                }
                            }
                        }
                        if (fence.size() < 2 && !crossingBox) {
                            hit = hasPoints && inside;
                        }
                        if (hit) {
                            flags[piece] = false;
                            any = true;
                        }
                    }
                    if (any) {
                        keep.insert(object.id, flags);
                        splits.insert(object.id, split);
                    }
                }
                if (keep.isEmpty()) {
                    return noChange(QStringLiteral("没有可修剪的线段。"));
                }
            }
            for (auto it = keep.constBegin(); it != keep.constEnd(); ++it) {
                const WorkspaceObject* object = findObject(it.key());
                const std::vector<solid::Shape> parts = solid::joinPieces(splits.value(it.key()).pieces, it.value());
                if (parts.empty()) {
                    change.removed.push_back(it.key());
                    continue;
                }
                change.replaced.emplace_back(it.key(), parts.front());
                for (std::size_t index = 1; index < parts.size(); ++index) {
                    change.added.emplace_back(parts[index], object->name + QStringLiteral("-"), object);
                }
            }
        }
    } else if (key == QStringLiteral("region")) {
        // 面域（AutoCAD REGION）：每个闭合环一个面域，面朝工作平面法向一侧；围成面域的路径按“删除源对象”删除，
        // 没围成环的路径不动。
        QList<int> pathIds;
        std::vector<solid::Shape> paths;
        for (int id : variantIds(values, QStringLiteral("paths"))) {
            const WorkspaceObject* object = findObject(id);
            if (object != nullptr && object->shape.kind() == solid::ShapeKind::Path && !pathIds.contains(id)) {
                pathIds.push_back(id);
                paths.push_back(object->shape);
            }
        }
        if (paths.empty()) {
            return fail(QStringLiteral("请选择围成闭合区域的路径（直线、圆弧、多段线、样条或圆）。"));
        }
        const solid::RegionResult regions = solid::makeRegions(paths, workPlane().normal);
        if (!regions.ok()) {
            return fail(regions.error);
        }
        if (regions.regions.empty()) {
            return fail(regions.rejected > 0
                            ? QCoreApplication::translate("CGCS", "已提取 %1 个环，但都不共面、自交或面积为零，未创建面域。").arg(regions.rejected)
                            : QStringLiteral("所选路径没有首尾相连围成闭合区域，未创建面域。"));
        }
        for (std::size_t index = 0; index < regions.regions.size(); ++index) {
            change.added.emplace_back(regions.regions[index], spec->title);
            if (deleteSources) {
                for (int source : regions.sources[index]) {
                    const int id = pathIds[source];
                    if (!change.removed.contains(id)) {
                        change.removed.push_back(id);
                    }
                }
            }
        }
        regionNote = QCoreApplication::translate("CGCS", "已提取 %1 个环，已创建 %2 个面域").arg(regions.regions.size() + regions.rejected).arg(regions.regions.size());
        if (regions.rejected > 0) {
            regionNote += QCoreApplication::translate("CGCS", "（%1 个环不共面、自交或面积为零）").arg(regions.rejected);
        }
    } else if (key == QStringLiteral("erase")) {
        const QList<int> ids = variantIds(values, QStringLiteral("objects"));
        if (ids.isEmpty()) {
            return fail(QStringLiteral("请先勾选要删除的对象。"));
        }
        change.removed = ids;
    } else {
        return fail(QStringLiteral("命令未实现。"));
    }

    // —— 一次性提交，便于整体撤销 ——
    pushUndo();
    QList<int> resultIds;
    for (const auto& [id, shape] : change.replaced) {
        replaceObject(id, shape);
        resultIds.push_back(id);
    }
    removeObjects(change.removed);
    for (const auto& entry : change.added) {
        resultIds.push_back(addObject(entry.shape, entry.name));
        objects_.back().appearance = entry.appearance;
        objects_.back().collision = entry.collision;
        objects_.back().density = entry.density;
    }
    resultIds.erase(std::remove_if(resultIds.begin(), resultIds.end(), [this](int id) { return findObject(id) == nullptr; }),
                    resultIds.end());
    QStringList names;
    double volume = 0.0;
    for (int id : resultIds) {
        const WorkspaceObject* object = findObject(id);
        names.push_back(object->name);
        if (object->shape.kind() == solid::ShapeKind::Solid) {
            volume += solid::properties(object->shape).volume;
        }
    }
    if (key == QStringLiteral("trim") && session_.active) {
        // 本命令中做过几次修剪：放弃(U) 只撤销这些。
        session_.values.insert(QStringLiteral("__trims"), session_.values.value(QStringLiteral("__trims")).toInt() + 1);
    }
    if (key == QStringLiteral("erase")) {
        note = QCoreApplication::translate("CGCS", "已删除 %1 个对象").arg(change.removed.size());
    } else if (key == QStringLiteral("trim") && names.isEmpty()) {
        note = QCoreApplication::translate("CGCS", "已删除 %1 个对象").arg(change.removed.size());
    } else if (key == QStringLiteral("region")) {
        note = QStringLiteral("%1：%2").arg(regionNote, names.join(QStringLiteral("、")));
    } else if (names.isEmpty()) {
        note = QStringLiteral("完成");
    } else {
        note = QCoreApplication::translate("CGCS", "结果 %1").arg(names.join(QStringLiteral("、")));
        if (volume > 0.0) {
            note += QCoreApplication::translate("CGCS", "（实体体积合计 %1 m³）").arg(formatNumber(volume));
        }
    }
    setSelectedObjectIds(resultIds);
    lastResultIds_ = resultIds;
    for (int id : resultIds) {
        const solid::Properties props = solid::properties(findObject(id)->shape);
        if (layer_ != nullptr) {
            layer_->ensureVisible(props.boundsMin, props.boundsMax);
        }
    }
    appendLog(QStringLiteral("%1：%2").arg(spec->title, note));
    if (message != nullptr) {
        *message = note;
    }
    emit objectsChanged();
    return true;
}

void GeometryWorkbench::refreshAll() {
    // 撤销/删除后去掉已不存在的对象。
    selection_.erase(std::remove_if(selection_.begin(), selection_.end(), [this](int id) { return findObject(id) == nullptr; }),
                     selection_.end());
    if (!session_.active && layer_ != nullptr) {
        QSet<int> ids;
        for (int id : selection_) {
            ids.insert(id);
        }
        layer_->setSelectedIds(ids);
    }
    refreshStatus();
    refreshPreview();
}

const GeometryWorkbench::DisplayMesh& GeometryWorkbench::displayMeshEntry(const solid::Shape& shape) const {
    const quintptr key = reinterpret_cast<quintptr>(shape.data().get());
    auto it = displayMeshCache_.find(key);
    if (it == displayMeshCache_.end()) {
        if (displayMeshCache_.size() > 400) {
            displayMeshCache_.clear();
        }
        // 预览走 GPU 绘制，三角形预算比旧的软件绘制宽松；法向在 B-rep 面内平滑，曲面看不到三角形。
        DisplayMesh entry;
        entry.mesh = solid::tessellate(shape, 0.003, 12.0, 40000);
        if (!entry.mesh.faces.empty()) {
            entry.smoothing = std::make_shared<const gt::rendering::MeshSmoothing>(
                gt::rendering::buildMeshSmoothing(entry.mesh.vertices, entry.mesh.faces, entry.mesh.faceGroups));
            entry.normals = gt::rendering::evaluateCornerNormals(*entry.smoothing, entry.mesh.vertices, entry.mesh.faces);
        }
        it = displayMeshCache_.insert(key, std::move(entry));
    }
    return it.value();
}

const solid::Tessellation& GeometryWorkbench::displayMesh(const solid::Shape& shape) const {
    return displayMeshEntry(shape).mesh;
}

void GeometryWorkbench::refreshPreview() {
    if (layer_ == nullptr) {
        return;
    }
    snapPointsValid_ = false;
    if (refreshDeferDepth_ > 0) {
        previewRefreshPending_ = true;
        return;
    }
    std::vector<GeometryViewLayer::Item> items;
    for (const WorkspaceObject& object : objects_) {
        if (!object.visible) {
            continue;
        }
        // 剖切预览：被剖实体换成两侧，保留的一侧照常显示（高亮），去掉的一侧画成虚影。
        const auto part = std::find_if(slicePreview_.parts.begin(), slicePreview_.parts.end(),
                                       [&object](const SlicePreview::Part& candidate) { return candidate.id == object.id; });
        if (slicePreview_.side != 0 && part != slicePreview_.parts.end()) {
            for (int half = 0; half < 2; ++half) {
                const solid::Shape& shape = half == 0 ? part->positive : part->negative;
                const bool kept = slicePreview_.side == 2 || (slicePreview_.side == 1) == (half == 0);
                const DisplayMesh& halfEntry = displayMeshEntry(shape);
                const solid::Tessellation& halfMesh = halfEntry.mesh;
                GeometryViewLayer::Item item;
                item.id = kept ? object.id : 0;
                item.kind = GeometryViewLayer::ItemKind::Solid;
                item.vertices = halfMesh.vertices;
                item.faces = halfMesh.faces;
                item.normals = halfEntry.normals;
                item.smoothing = halfEntry.smoothing;
                item.edges = halfMesh.edgePolylines;
                item.color = colorForKind(solid::ShapeKind::Solid);
                item.ghost = !kept;
                item.appearance = object.appearance;
                item.bodyNodeId = object.bodyNodeId;
                items.push_back(std::move(item));
            }
            continue;
        }
        const DisplayMesh& entry = displayMeshEntry(object.shape);
        const solid::Tessellation& mesh = entry.mesh;
        GeometryViewLayer::Item item;
        item.id = object.id;
        item.appearance = object.appearance;
        item.bodyNodeId = object.bodyNodeId;
        item.kind = object.shape.kind() == solid::ShapeKind::Profile ? GeometryViewLayer::ItemKind::Profile
                    : object.shape.kind() == solid::ShapeKind::Path  ? GeometryViewLayer::ItemKind::Path
                                                                     : GeometryViewLayer::ItemKind::Solid;
        item.vertices = mesh.vertices;
        item.faces = mesh.faces;
        item.normals = entry.normals;
        item.smoothing = entry.smoothing;
        item.edges = mesh.edgePolylines;
        item.color = colorForKind(object.shape.kind());
        items.push_back(std::move(item));
    }
    layer_->setItems(std::move(items));
    if (session_.active) {
        refreshSessionOverlay();
    }
}

solid::AnchorOptions GeometryWorkbench::anchorOptions() const {
    solid::AnchorOptions options;
    if (anchorVerticesCheck_ == nullptr) {
        return options;
    }
    options.vertices = anchorVerticesCheck_->isChecked();
    options.edgePoints = anchorEdgePointsCheck_->isChecked();
    options.straightEdgeDivisions = straightDivisionsSpin_->value();
    options.curvedEdgeDivisions = curvedDivisionsSpin_->value();
    options.circleCenters = anchorCircleCentersCheck_->isChecked();
    options.planarFaceCenters = anchorFaceCentersCheck_->isChecked();
    options.centroid = anchorCentroidCheck_->isChecked();
    options.surfaceGridMode = surfaceGridCombo_->currentIndex();
    options.surfaceGridU = surfaceGridUSpin_->value();
    options.surfaceGridV = surfaceGridVSpin_->value();
    return options;
}

// 所选对象变化：属性与浏览器同步；刚体设置窗口里显示所选实体按当前设置的子节点数。
void GeometryWorkbench::refreshStatus() {
    if (refreshDeferDepth_ > 0) {
        statusRefreshPending_ = true;
        return;
    }
    if (anchorSummaryLabel_ != nullptr && rigidSettings_ != nullptr && rigidSettings_->isVisible()) {
        const solid::AnchorOptions options = anchorOptions();
        int solids = 0;
        std::size_t anchors = 0;
        for (int id : selection_) {
            const WorkspaceObject* object = findObject(id);
            if (object != nullptr && object->shape.kind() == solid::ShapeKind::Solid) {
                ++solids;
                anchors += solid::extractAnchors(object->shape, options).size();
            }
        }
        anchorSummaryLabel_->setText(solids == 0 ? QString() : QCoreApplication::translate("CGCS", "所选：%1 个刚体 · %2 个子节点").arg(solids).arg(anchors));
    }
    emit selectionChanged();
}

QString GeometryWorkbench::selectionContext() const {
    if (selection_.isEmpty()) {
        return QString();
    }
    if (selection_.size() == 1) {
        const WorkspaceObject* object = findObject(selection_.front());
        if (!object) return {};
        const QString type = object->id < 0 ? (gt::ui::isEnglish() ? QStringLiteral("Mesh") : QStringLiteral("原网格"))
                                            : solid::kindLabel(object->shape.kind());
        return QStringLiteral("%1 · %2").arg(type, object->name);
    }
    return QCoreApplication::translate("CGCS", "已选 %1 个几何对象").arg(selection_.size());
}

QList<QPair<QString, QString>> GeometryWorkbench::selectionProperties() const {
    QList<QPair<QString, QString>> properties;
    if (selection_.size() == 1) {
        const WorkspaceObject* object = findObject(selection_.front());
        if (object == nullptr) {
            return properties;
        }
        properties.push_back({QStringLiteral("名称"), object->name});
        if (object->id < 0) {
            properties.push_back({QStringLiteral("类型"), gt::ui::isEnglish() ? QStringLiteral("Mesh") : QStringLiteral("原网格")});
            properties.push_back({QStringLiteral("刚体"), QString::number(object->bodyNodeId)});
            return properties;
        }
        const solid::Properties props = solid::properties(object->shape);
        const QVector3D size = props.boundsMax - props.boundsMin;
        properties.push_back({QStringLiteral("类型"), solid::kindLabel(object->shape.kind())});
        if (object->shape.kind() == solid::ShapeKind::Solid) {
            properties.push_back({QStringLiteral("体积"), QStringLiteral("%1 m³").arg(formatNumber(props.volume))});
            properties.push_back({QStringLiteral("质心"), formatPoint(props.centroid)});
        } else if (object->shape.kind() == solid::ShapeKind::Profile) {
            properties.push_back({QStringLiteral("面积"), QStringLiteral("%1 m²").arg(formatNumber(props.area))});
            properties.push_back({QStringLiteral("形心"), formatPoint(props.centroid)});
        }
        properties.push_back({QStringLiteral("尺寸"), QStringLiteral("%1 × %2 × %3 m")
                                                      .arg(formatNumber(size.x()), formatNumber(size.y()), formatNumber(size.z()))});
        return properties;
    }
    int counts[3] = {0, 0, 0};
    int meshCount = 0;
    double volume = 0.0;
    for (int id : selection_) {
        const WorkspaceObject* object = findObject(id);
        if (object == nullptr) {
            continue;
        }
        switch (object->shape.kind()) {
        case solid::ShapeKind::Solid:
            ++counts[0];
            volume += solid::properties(object->shape).volume;
            break;
        case solid::ShapeKind::Profile:
            ++counts[1];
            break;
        case solid::ShapeKind::Path:
            ++counts[2];
            break;
        case solid::ShapeKind::Empty:
            ++meshCount;
            break;
        }
    }
    if (meshCount > 0) properties.push_back({gt::ui::isEnglish() ? QStringLiteral("Mesh") : QStringLiteral("原网格"), QString::number(meshCount)});
    properties.push_back({QStringLiteral("实体"), QString::number(counts[0])});
    properties.push_back({QStringLiteral("轮廓"), QString::number(counts[1])});
    properties.push_back({QStringLiteral("路径"), QString::number(counts[2])});
    if (counts[0] > 0) {
        properties.push_back({QStringLiteral("体积合计"), QStringLiteral("%1 m³").arg(formatNumber(volume))});
    }
    return properties;
}

void GeometryWorkbench::renameSelected() {
    if (selection_.size() != 1) {
        return;
    }
    const WorkspaceObject* object = findObject(selection_.front());
    if (object == nullptr) return;
    if (object->id < 0) {
        appendLog(gt::ui::isEnglish() ? QStringLiteral("Rename retained meshes in Structure.")
                                     : QStringLiteral("请在结构区重命名保留原网格的刚体。"), true);
        return;
    }
    bool ok = false;
    const QString name = QInputDialog::getText(dialogParent_, QCoreApplication::translate("CGCS", "重命名"), QCoreApplication::translate("CGCS", "名称"), QLineEdit::Normal,
                                               object->name, &ok)
                             .trimmed();
    if (!ok || name.isEmpty() || name == object->name) {
        return;
    }
    pushUndo();
    for (WorkspaceObject& candidate : objects_) {
        if (candidate.id == object->id) {
            candidate.name = name;
        }
    }
    emit selectionChanged();
    emit objectsChanged();
}

// ===================== 保存 =====================

QJsonObject GeometryWorkbench::saveState() const {
    QJsonArray objects;
    for (const WorkspaceObject& object : objects_) {
        const QByteArray data = solid::serializeShape(object.shape);
        if (data.isEmpty()) {
            continue;
        }
        objects.append(QJsonObject{{QStringLiteral("id"), object.id},
                                   {QStringLiteral("name"), object.name},
                                   {QStringLiteral("kind"), shapeKindKey(object.shape.kind())},
                                   {QStringLiteral("visible"), object.visible},
                                   {QStringLiteral("revision"), static_cast<double>(object.revision)},
                                   {QStringLiteral("body"), object.bodyNodeId},
                                   {QStringLiteral("turnedSection"), solid::turnedSection(object.shape).toJson()},
                                   {QStringLiteral("brep"), QString::fromLatin1(qCompress(data, 9).toBase64())}});
    }
    QJsonObject state{{QStringLiteral("version"), 1},
                      {QStringLiteral("nextId"), nextId_},
                      {QStringLiteral("revision"), static_cast<double>(revisionCounter_)},
                      {QStringLiteral("objects"), objects},
                      {QStringLiteral("rigidBody"), rigidBodySettings().toJson()}};
    if (planeCombo_ != nullptr && elevationSpin_ != nullptr) {
        state.insert(QStringLiteral("workPlane"),
                     QJsonObject{{QStringLiteral("plane"), planeCombo_->currentIndex()}, {QStringLiteral("elevation"), elevationSpin_->value()}});
    }
    if (gridSnapButton_ != nullptr) {
        state.insert(QStringLiteral("toggles"), QJsonObject{{QStringLiteral("gridSnap"), gridSnapButton_->isChecked()},
                                                            {QStringLiteral("objectSnap"), objectSnapButton_->isChecked()},
                                                            {QStringLiteral("deleteSources"), deleteSourcesButton_->isChecked()}});
    }
    return state;
}

bool GeometryWorkbench::loadState(const QJsonObject& state, QString* error) {
    resetWorkspace();
    if (state.isEmpty()) {
        return true;
    }
    QStringList failures;
    qint64 maxRevision = static_cast<qint64>(state.value(QStringLiteral("revision")).toDouble());
    int maxId = 0;
    for (const QJsonValue& value : state.value(QStringLiteral("objects")).toArray()) {
        const QJsonObject json = value.toObject();
        WorkspaceObject object;
        object.id = json.value(QStringLiteral("id")).toInt();
        object.name = json.value(QStringLiteral("name")).toString();
        object.visible = json.value(QStringLiteral("visible")).toBool(true);
        object.revision = static_cast<qint64>(json.value(QStringLiteral("revision")).toDouble());
        object.bodyNodeId = json.value(QStringLiteral("body")).toInt();
        const QByteArray data = qUncompress(QByteArray::fromBase64(json.value(QStringLiteral("brep")).toString().toLatin1()));
        const solid::Result shape = solid::deserializeShape(data, shapeKindFromKey(json.value(QStringLiteral("kind")).toString()));
        if (object.id <= 0 || !shape.ok()) {
            failures.push_back(object.name.isEmpty() ? QStringLiteral("#%1").arg(object.id) : object.name);
            continue;
        }
        object.shape = solid::withTurnedSection(shape.shape, solid::TurnedSection::fromJson(json["turnedSection"].toObject()));
        objects_.push_back(object);
        rememberShape(object);
        maxId = std::max(maxId, object.id);
        maxRevision = std::max(maxRevision, object.revision);
    }
    nextId_ = std::max(state.value(QStringLiteral("nextId")).toInt(1), maxId + 1);
    revisionCounter_ = maxRevision;
    const RigidBodySettings settings = RigidBodySettings::fromJson(state.value(QStringLiteral("rigidBody")).toObject());
    if (meshQualityCombo_ != nullptr) {
        meshQualityCombo_->setCurrentIndex(settings.meshQuality);
        densitySpin_->setValue(settings.density);
        anchorVerticesCheck_->setChecked(settings.anchors.vertices);
        anchorEdgePointsCheck_->setChecked(settings.anchors.edgePoints);
        straightDivisionsSpin_->setValue(settings.anchors.straightEdgeDivisions);
        curvedDivisionsSpin_->setValue(settings.anchors.curvedEdgeDivisions);
        anchorCircleCentersCheck_->setChecked(settings.anchors.circleCenters);
        anchorFaceCentersCheck_->setChecked(settings.anchors.planarFaceCenters);
        anchorCentroidCheck_->setChecked(settings.anchors.centroid);
        surfaceGridCombo_->setCurrentIndex(settings.anchors.surfaceGridMode);
        surfaceGridUSpin_->setValue(settings.anchors.surfaceGridU);
        surfaceGridVSpin_->setValue(settings.anchors.surfaceGridV);
    }
    const QJsonObject plane = state.value(QStringLiteral("workPlane")).toObject();
    if (!plane.isEmpty()) {
        setWorkPlane(plane.value(QStringLiteral("plane")).toInt(0), plane.value(QStringLiteral("elevation")).toDouble(0.0));
    }
    const QJsonObject toggles = state.value(QStringLiteral("toggles")).toObject();
    if (!toggles.isEmpty() && gridSnapButton_ != nullptr) {
        gridSnapButton_->setChecked(toggles.value(QStringLiteral("gridSnap")).toBool(true));
        objectSnapButton_->setChecked(toggles.value(QStringLiteral("objectSnap")).toBool(true));
        deleteSourcesButton_->setChecked(toggles.value(QStringLiteral("deleteSources")).toBool(true));
    }
    refreshAll();
    if (!failures.isEmpty()) {
        const QString text = QCoreApplication::translate("CGCS", "以下几何对象无法读取，已跳过：%1").arg(failures.join(QStringLiteral("、")));
        appendLog(text, true);
        if (error != nullptr) {
            *error = text;
        }
        return false;
    }
    return true;
}

void GeometryWorkbench::resetWorkspace() {
    cancelSession();
    if (aiAgent_ != nullptr && aiAgent_->busy()) {
        aiAgent_->stop();
    }
    objects_.clear();
    selection_.clear();
    undoStack_.clear();
    redoStack_.clear();
    shapeHistory_.clear();
    displayMeshCache_.clear();
    snapCache_.clear();
    trimCache_.clear();
    snapPointsValid_ = false;
    externalSnapsValid_ = false;
    lastResultIds_.clear();
    nextId_ = 1;
    revisionCounter_ = 0;
    if (logView_ != nullptr) {
        logView_->clear();
        aiLiveText_.clear();
    }
    refreshAll();
}

// ===================== 交互式命令 =====================

bool GeometryWorkbench::sessionActive() const noexcept {
    return session_.active;
}

const ix::Step* GeometryWorkbench::currentStep() const {
    if (!session_.active || session_.script == nullptr) {
        return nullptr;
    }
    if (session_.subStepIndex >= 0 && session_.subStepIndex < static_cast<int>(session_.script->subSteps.size())) {
        return &session_.script->subSteps[static_cast<std::size_t>(session_.subStepIndex)];
    }
    if (session_.stepIndex >= 0 && session_.stepIndex < static_cast<int>(session_.script->steps.size())) {
        return &session_.script->steps[static_cast<std::size_t>(session_.stepIndex)];
    }
    return nullptr;
}

ix::PlaneFrame GeometryWorkbench::workPlane() const {
    return ix::planeFrame(planeCombo_ != nullptr ? planeCombo_->currentIndex() : 0,
                          elevationSpin_ != nullptr ? elevationSpin_->value() : 0.0);
}

ix::PlaneFrame GeometryWorkbench::sessionPlane() const {
    if (!session_.active || !session_.face.active) {
        return workPlane();
    }
    ix::PlaneFrame plane;
    plane.origin = session_.face.origin;
    plane.normal = session_.face.normal;
    plane.u = session_.face.u;
    plane.v = session_.face.v;
    return plane;
}

const GeometryWorkbench::FaceInfo* GeometryWorkbench::faceInfo(int objectId, int faceIndex) const {
    const WorkspaceObject* object = findObject(objectId);
    if (object == nullptr || object->shape.kind() == solid::ShapeKind::Path || faceIndex < 0) {
        return nullptr;
    }
    const QPair<quintptr, int> key(reinterpret_cast<quintptr>(object->shape.data().get()), faceIndex);
    auto it = faceCache_.find(key);
    if (it == faceCache_.end()) {
        if (faceCache_.size() > 2000) {
            faceCache_.clear();
        }
        FaceInfo info;
        info.planar = solid::planarFace(object->shape, faceIndex, &info.face);
        if (info.planar) {
            // 高亮：该面的显示三角形；边界为面内只属于一个三角形的边。
            const solid::Tessellation& mesh = displayMesh(object->shape);
            QHash<QPair<int, int>, int> edgeUse;
            for (std::size_t index = 0; index < mesh.faces.size() && index < mesh.faceGroups.size(); ++index) {
                if (mesh.faceGroups[index] != faceIndex) {
                    continue;
                }
                const auto& triangle = mesh.faces[index];
                info.triangles.push_back({mesh.vertices[static_cast<std::size_t>(triangle[0])],
                                          mesh.vertices[static_cast<std::size_t>(triangle[1])],
                                          mesh.vertices[static_cast<std::size_t>(triangle[2])]});
                for (int corner = 0; corner < 3; ++corner) {
                    const int a = triangle[static_cast<std::size_t>(corner)];
                    const int b = triangle[static_cast<std::size_t>((corner + 1) % 3)];
                    ++edgeUse[qMakePair(std::min(a, b), std::max(a, b))];
                }
            }
            for (auto edge = edgeUse.constBegin(); edge != edgeUse.constEnd(); ++edge) {
                if (edge.value() == 1) {
                    info.boundary.push_back({mesh.vertices[static_cast<std::size_t>(edge.key().first)],
                                             mesh.vertices[static_cast<std::size_t>(edge.key().second)]});
                }
            }
        }
        it = faceCache_.insert(key, std::move(info));
    }
    return &it.value();
}

const GeometryWorkbench::FaceInfo* GeometryWorkbench::faceInfoAt(const QPointF& position, int* objectId, int* faceIndex) const {
    int triangle = -1;
    QVector3D hit;
    if (layer_ == nullptr || !layer_->faceAt(position, objectId, &triangle, &hit)) {
        return nullptr;
    }
    const WorkspaceObject* object = findObject(*objectId);
    const solid::Tessellation* mesh = object != nullptr ? &displayMesh(object->shape) : nullptr;
    *faceIndex = mesh != nullptr && triangle < static_cast<int>(mesh->faceGroups.size())
                     ? mesh->faceGroups[static_cast<std::size_t>(triangle)]
                     : -1;
    return faceInfo(*objectId, *faceIndex);
}

namespace {

// 点是否在平面上（容差随坐标量级放宽，捕捉到的角点是 float 坐标）。
bool onPlane(const QVector3D& point, const QVector3D& planePoint, const QVector3D& normal) {
    const float tolerance = 1.0e-5f * (1.0f + std::max(point.length(), planePoint.length()));
    return std::abs(QVector3D::dotProduct(point - planePoint, normal)) <= tolerance;
}

} // namespace

void GeometryWorkbench::updateFacePlane(const QPointF& position) {
    if (session_.script == nullptr || !session_.script->dynamicPlane || !dynamicPlaneEnabled() || layer_ == nullptr) {
        session_.face = Session::FacePlane{};
        return;
    }
    // 本命令已取的点：新的面须含这些点（角点为圆心时，第二点落在哪个面上就画在哪个面上）。
    const std::vector<QVector3D> picked = pickedPoints(session_.script, session_.values, session_.sequence);
    int objectId = 0;
    int faceIndex = -1;
    if (const FaceInfo* info = faceInfoAt(position, &objectId, &faceIndex)) {
        if (info->planar && info->face.normal.lengthSquared() > 1.0e-12f) {
            QVector3D normal = info->face.normal.normalized();
            // 轮廓（单面）从背面看时法向朝向观察者，在面上建的形体朝外长出来。
            if (QVector3D::dotProduct(normal, layer_->viewDirection()) > 0.0f) {
                normal = -normal;
            }
            const bool containsPicked = std::all_of(picked.begin(), picked.end(), [&](const QVector3D& point) {
                return onPlane(point, info->face.centroid, normal);
            });
            if (containsPicked) {
                if (!session_.face.active || session_.face.objectId != objectId || session_.face.faceIndex != faceIndex
                    || QVector3D::dotProduct(session_.face.normal, normal) < 0.0f) {
                    const ix::PlaneFrame frame = ix::facePlaneFrame(info->face.centroid, normal, info->face.lineDirections);
                    session_.face = Session::FacePlane{true, objectId, faceIndex, frame.origin, frame.normal, frame.u, frame.v};
                }
                return;
            }
        }
    }
    // 光标不在合适的面上：还没取点时回到工作平面，取过点后留在当前的面上（与 AutoCAD 一致）。
    if (picked.empty()) {
        session_.face = Session::FacePlane{};
    }
}

void GeometryWorkbench::keepFacePlaneThrough(const QVector3D& point) {
    if (session_.face.active && !onPlane(point, session_.face.origin, session_.face.normal)) {
        session_.face = Session::FacePlane{};
    }
}

void GeometryWorkbench::setWorkPlane(int planeIndex, double elevation) {
    if (planeCombo_ != nullptr) {
        planeCombo_->setCurrentIndex(std::clamp(planeIndex, 0, 2));
    }
    if (elevationSpin_ != nullptr) {
        elevationSpin_->setValue(elevation);
    }
}

void GeometryWorkbench::beginSession(const QString& commandKey) {
    const CommandSpec* spec = findCommand(commandKey);
    if (spec == nullptr) {
        return;
    }
    if (session_.active) {
        endSession();
    }
    selectCommand(spec->key);
    lastSessionCommand_ = spec->key;
    const ix::Script* script = ix::scriptFor(spec->key);
    if (script == nullptr) {
        refreshSessionPrompt();
        return;
    }
    session_ = Session{};
    session_.active = true;
    session_.command = spec->key;
    session_.script = script;
    for (const QString& key : script->sessionParams) {
        session_.values.insert(key, params_.value(key));
    }
    // 先选后命令：开头的选择步骤直接取用列表中已选的对象。
    QList<int> remaining = selection_;
    for (std::size_t index = 0; index < script->steps.size() && !remaining.isEmpty(); ++index) {
        const ix::Step& step = script->steps[index];
        if (step.when && !step.when(session_.values)) {
            continue;
        }
        if (step.kind != ix::StepKind::SelectOne && step.kind != ix::StepKind::SelectMany) {
            break;
        }
        QList<int> matching;
        for (int id : remaining) {
            const WorkspaceObject* object = findObject(id);
            if (object != nullptr && (maskOf(object->shape.kind()) & step.objectMask)) {
                matching.push_back(id);
            }
        }
        if (matching.isEmpty()) {
            break;
        }
        if (step.kind == ix::StepKind::SelectOne) {
            session_.values.insert(step.key, QVariant::fromValue(QList<int>{matching.front()}));
            remaining.removeAll(matching.front());
            continue;
        }
        if (matching.size() >= step.minCount) {
            session_.values.insert(step.key, QVariant::fromValue(matching));
            for (int id : matching) {
                remaining.removeAll(id);
            }
            continue;
        }
        session_.selection = matching;
        session_.preselectedStep = static_cast<int>(index);
        break;
    }
    appendLog(QCoreApplication::translate("CGCS", "命令：%1").arg(spec->title));
    if (script->banner) {
        appendLog(script->banner(tentativeParams(false)));
    }
    advanceSession();
    if (commandLine_ != nullptr) {
        commandLine_->setFocus();
    }
}

bool GeometryWorkbench::activateCommand(const QString& commandKey) {
    const CommandSpec* spec = findCommand(commandKey);
    if (spec == nullptr) {
        return false;
    }
    beginSession(spec->key);
    return true;
}

void GeometryWorkbench::advanceSession() {
    if (!session_.active || session_.script == nullptr) {
        return;
    }
    if (session_.subStepIndex >= 0) {
        if (const int next = nextSubStep(session_.subStepIndex + 1); next >= 0) {
            // 选项触发的下一个子步骤（跳过不满足条件的）。
            session_.subStepIndex = next;
            session_.cursorValue = QVariant();
            refreshSessionPrompt();
            refreshSessionOverlay();
            return;
        }
        // 子步骤链完成：由选项换算出本步的值并提交，否则回到原步骤。
        const ix::StepOption* option = session_.chainOption;
        session_.subStepIndex = -1;
        session_.subStepLast = -1;
        session_.chainOption = nullptr;
        if (option != nullptr && option->complete) {
            const QVariant value = option->complete(session_.values);
            if (value.isValid()) {
                commitStepValue(value);
                return;
            }
            const auto& subSteps = session_.script->subSteps;
            for (int index = option->subStep; index < option->subStep + std::max(1, option->subStepCount); ++index) {
                if (index >= 0 && index < static_cast<int>(subSteps.size())) {
                    session_.values.remove(subSteps[static_cast<std::size_t>(index)].key);
                }
            }
            appendLog(QCoreApplication::translate("CGCS", "%1：输入无效，请重新指定").arg(option->label), true);
        }
    } else {
        const auto& steps = session_.script->steps;
        int index = session_.stepIndex + 1;
        while (index < static_cast<int>(steps.size())) {
            const ix::Step& step = steps[static_cast<std::size_t>(index)];
            if ((step.when && !step.when(session_.values)) || session_.values.contains(step.key)) {
                ++index;
                continue;
            }
            break;
        }
        session_.stepIndex = index;
        if (index >= static_cast<int>(steps.size())) {
            finishSession();
            return;
        }
        if (index != session_.preselectedStep) {
            session_.selection.clear();
        }
        session_.sequence.clear();
    }
    session_.cursorValue = QVariant();
    refreshSessionPrompt();
    refreshSessionOverlay();
}

void GeometryWorkbench::commitStepValue(const QVariant& value) {
    const ix::Step* step = currentStep();
    if (step == nullptr) {
        return;
    }
    session_.values.insert(step->key, value);
    if (step->captureView && layer_ != nullptr) {
        session_.values.insert(QStringLiteral("viewDir"), QVariant::fromValue(layer_->viewDirection()));
    }
    if (step->kind == ix::StepKind::Point && value.typeId() == QMetaType::QVector3D) {
        session_.lastPoint = value.value<QVector3D>();
        session_.hasLastPoint = true;
        keepFacePlaneThrough(session_.lastPoint);
    } else if (step->kind == ix::StepKind::PointSequence) {
        const QList<QVector3D> points = value.value<QList<QVector3D>>();
        if (!points.isEmpty()) {
            session_.lastPoint = points.back();
            session_.hasLastPoint = true;
        }
    }
    setParameterValues(tentativeParams(false));
    advanceSession();
}

void GeometryWorkbench::appendSequencePoint(const QVector3D& point) {
    session_.sequence.push_back(point);
    session_.lastPoint = point;
    session_.hasLastPoint = true;
    keepFacePlaneThrough(point);
    refreshSessionPrompt();
    refreshSessionOverlay();
}

void GeometryWorkbench::finishSession() {
    const QHash<QString, QVariant> params = tentativeParams(false);
    // 剖切预览引用的是剖切前的对象，执行前清掉，执行后照常显示结果。
    resetSlicePreview();
    setParameterValues(params);
    const QString command = session_.command;
    const ix::Script* script = session_.script;
    session_.executing = true;
    QString message;
    const bool ok = executeCommand(command, params, &message);
    session_.executing = false;
    if (ok) {
        rememberValues(params);
    }
    if (ok && session_.active && script != nullptr && !script->repeatStep.isEmpty()) {
        for (std::size_t index = 0; index < script->steps.size(); ++index) {
            if (script->steps[index].key == script->repeatStep) {
                session_.values.remove(script->repeatStep);
                for (const ix::StepOption& option : script->steps[index].options) {
                    for (int sub = option.subStep; option.complete && sub >= 0 && sub < option.subStep + std::max(1, option.subStepCount)
                                                    && sub < static_cast<int>(script->subSteps.size());
                         ++sub) {
                        session_.values.remove(script->subSteps[static_cast<std::size_t>(sub)].key);
                    }
                }
                session_.stepIndex = static_cast<int>(index) - 1;
                advanceSession();
                return;
            }
        }
    }
    endSession();
}

void GeometryWorkbench::endSession() {
    // 选项改过的模式类设置（如修剪的模式、投影、边延伸）即使没有执行也记住，与 AutoCAD 一致。
    if (session_.script != nullptr && !session_.script->sessionParams.isEmpty()) {
        QHash<QString, QVariant> remembered = lastValues_.value(session_.command);
        for (const QString& key : session_.script->sessionParams) {
            if (session_.values.contains(key)) {
                remembered.insert(key, session_.values.value(key));
            }
        }
        lastValues_.insert(session_.command, remembered);
    }
    session_ = Session{};
    const bool restoreItems = slicePreview_.side != 0;
    resetSlicePreview();
    if (restoreItems) {
        refreshPreview();
    }
    if (layer_ != nullptr) {
        layer_->clearOverlay();
        QSet<int> ids;
        for (int id : selection_) {
            ids.insert(id);
        }
        layer_->setSelectedIds(ids);
    }
    refreshSessionPrompt();
}

void GeometryWorkbench::cancelSession() {
    if (!session_.active) {
        return;
    }
    appendLog(QCoreApplication::translate("CGCS", "*取消*"));
    endSession();
}

QHash<QString, QVariant> GeometryWorkbench::tentativeParams(bool includeCursor) const {
    QHash<QString, QVariant> params = collectParameterValues();
    params.remove(QStringLiteral("__error"));
    if (!session_.active || session_.script == nullptr || !session_.script->apply) {
        return params;
    }
    QHash<QString, QVariant> values = session_.values;
    if (!values.contains(QStringLiteral("viewDir")) && layer_ != nullptr) {
        values.insert(QStringLiteral("viewDir"), QVariant::fromValue(layer_->viewDirection()));
    }
    if (const ix::Step* step = currentStep()) {
        if (step->kind == ix::StepKind::SelectOne || step->kind == ix::StepKind::SelectMany) {
            if (!session_.selection.isEmpty()) {
                values.insert(step->key, QVariant::fromValue(session_.selection));
            }
        } else if (step->kind == ix::StepKind::PointSequence) {
            QList<QVector3D> points = session_.sequence;
            if (includeCursor && session_.cursorValid) {
                points.push_back(session_.cursorPoint);
            }
            if (!points.isEmpty()) {
                values.insert(step->key, QVariant::fromValue(points));
            }
        } else if (includeCursor && session_.cursorValue.isValid()) {
            values.insert(step->key, session_.cursorValue);
        }
    }
    session_.script->apply(values, sessionPlane(), &params);
    return params;
}

QVariant GeometryWorkbench::stepDefault(const ix::Step& step) const {
    if (step.defaultParam.isEmpty()) {
        return QVariant();
    }
    return tentativeParams(false).value(step.defaultParam);
}

QString GeometryWorkbench::stepValueText(const ix::Step& step, const QVariant& value) const {
    if (!value.isValid()) {
        return QString();
    }
    switch (step.kind) {
    case ix::StepKind::Point:
    case ix::StepKind::PointSequence:
        return formatPoint(value.value<QVector3D>());
    case ix::StepKind::Angle:
        return formatNumber(value.toDouble()) + QStringLiteral("°");
    case ix::StepKind::Axis: {
        const QVector3D axis = value.value<QVector3D>();
        const QString name = ix::axisName(axis);
        return name.isEmpty() ? QCoreApplication::translate("CGCS", "方向 %1").arg(formatPoint(axis.normalized())) : name;
    }
    case ix::StepKind::Integer:
        return QString::number(value.toInt());
    case ix::StepKind::PickObject:
        return QString();
    case ix::StepKind::Keyword:
        for (const ix::StepOption& option : step.options) {
            const bool same = option.value.typeId() == QMetaType::Bool ? option.value.toBool() == value.toBool()
                                                                       : option.value.toInt() == value.toInt();
            if (same) {
                return option.label;
            }
        }
        return value.toString();
    default:
        return formatNumber(value.toDouble());
    }
}

bool GeometryWorkbench::stepReference(const ix::Step& step, QVector3D* point, QVector3D* axis) const {
    *axis = sessionPlane().normal;
    if (step.frame) {
        return step.frame(session_.values, sessionPlane(), point, axis) && axis->lengthSquared() > 1.0e-18f;
    }
    if (step.profileAxis) {
        const QList<int> ids = session_.values.value(QStringLiteral("profiles")).value<QList<int>>();
        const WorkspaceObject* object = ids.isEmpty() ? nullptr : findObject(ids.front());
        QVector3D centroid;
        QVector3D normal;
        if (object != nullptr && solid::profilePlane(object->shape, &centroid, &normal)) {
            *point = centroid;
            *axis = normal;
            return true;
        }
        return false;
    }
    if (step.reference.isEmpty()) {
        return false;
    }
    const QVariant value = session_.values.value(step.reference);
    if (!value.isValid()) {
        return false;
    }
    *point = value.value<QVector3D>();
    return true;
}

double GeometryWorkbench::snapIncrement() const {
    if (gridSnapButton_ == nullptr || !gridSnapButton_->isChecked() || layer_ == nullptr) {
        return 0.0;
    }
    return layer_->gridStep() / 10.0;
}

QVariant GeometryWorkbench::valueFromPoint(const ix::Step& step,
                                             const QVector3D& point,
                                             bool snapped,
                                             const QVector3D* rayOrigin,
                                             const QVector3D* rayDirection) const {
    const double increment = snapped ? 0.0 : snapIncrement();
    const auto rounded = [increment](double value) {
        return increment > 0.0 ? std::round(value / increment) * increment : value;
    };
    QVector3D reference;
    QVector3D axis;
    switch (step.kind) {
    case ix::StepKind::Point:
    case ix::StepKind::PointSequence:
        return QVariant::fromValue(point);
    case ix::StepKind::Distance: {
        if (!stepReference(step, &reference, &axis)) {
            return QVariant();
        }
        double value = static_cast<double>((point - reference).length());
        if (!step.ringKey.isEmpty()) {
            value = std::abs(value - session_.values.value(step.ringKey).toDouble());
        }
        return rounded(value);
    }
    case ix::StepKind::Height: {
        if (!stepReference(step, &reference, &axis)) {
            return QVariant();
        }
        const QVector3D a = axis.normalized();
        double value = QVector3D::dotProduct(point - reference, a);
        if (!snapped && rayOrigin != nullptr && rayDirection != nullptr) {
            // 视线与轴线的公垂线：取轴线上离视线最近的点作为高度。
            const QVector3D d = rayDirection->normalized();
            const double b = QVector3D::dotProduct(a, d);
            const double denominator = 1.0 - b * b;
            if (denominator > 1.0e-6) {
                const QVector3D w0 = *rayOrigin - reference;
                value = (QVector3D::dotProduct(a, w0) - b * QVector3D::dotProduct(d, w0)) / denominator;
            }
        }
        return rounded(value);
    }
    case ix::StepKind::Angle: {
        if (!stepReference(step, &reference, &axis)) {
            return QVariant();
        }
        // 在垂直于旋转轴的平面内量角，正角按右手定则。
        QVector3D u;
        QVector3D v;
        ix::angleBasis(axis, sessionPlane(), &u, &v);
        const QVector3D delta = point - reference;
        const double a = QVector3D::dotProduct(delta, u);
        const double b = QVector3D::dotProduct(delta, v);
        if (std::hypot(a, b) < 1.0e-9) {
            return QVariant();
        }
        double degrees = std::atan2(b, a) * 180.0 / std::numbers::pi;
        if (!snapped) {
            degrees = std::round(degrees);
        }
        return degrees;
    }
    case ix::StepKind::Axis: {
        if (!stepReference(step, &reference, &axis)) {
            return QVariant();
        }
        const QVector3D direction = point - reference;
        return direction.lengthSquared() > 1.0e-18f ? QVariant::fromValue(direction) : QVariant();
    }
    default:
        return QVariant();
    }
}

const std::vector<GeometryWorkbench::SnapPoint>& GeometryWorkbench::snapPoints() const {
    if (snapPointsValid_) {
        return snapPointsCache_;
    }
    snapPointsCache_.clear();
    solid::AnchorOptions options;
    options.vertices = true;
    options.edgePoints = true;
    options.straightEdgeDivisions = 2;
    options.curvedEdgeDivisions = 4;
    options.circleCenters = true;
    // 面心不在这里：只捕捉光标下那个面的面心（resolveCursorPoint），被挡住的面不参与。
    options.planarFaceCenters = false;
    options.centroid = false;
    options.surfaceGridMode = 0;
    for (const WorkspaceObject& object : objects_) {
        if (!object.visible) {
            continue;
        }
        const quintptr key = reinterpret_cast<quintptr>(object.shape.data().get());
        auto it = snapCache_.find(key);
        if (it == snapCache_.end()) {
            if (snapCache_.size() > 400) {
                snapCache_.clear();
            }
            std::vector<SnapPoint> points;
            for (const solid::Anchor& anchor : solid::extractAnchors(object.shape, options)) {
                const QChar prefix = anchor.name.isEmpty() ? QChar() : anchor.name.front();
                points.push_back({anchor.point, prefix == QLatin1Char('O')   ? QStringLiteral("圆心")
                                                : prefix == QLatin1Char('E') ? QStringLiteral("中点")
                                                                             : QStringLiteral("端点")});
            }
            it = snapCache_.insert(key, points);
        }
        snapPointsCache_.insert(snapPointsCache_.end(), it->begin(), it->end());
    }
    snapPointsValid_ = true;
    return snapPointsCache_;
}

bool GeometryWorkbench::resolveCursorPoint(const QPointF& position,
                                             QVector3D* point,
                                             QString* snapLabel,
                                             const ix::PlaneFrame* planeOverride) const {
    QVector3D origin;
    QVector3D direction;
    if (layer_ == nullptr || !layer_->viewRay(position, &origin, &direction)) {
        return false;
    }
    snapLabel->clear();
    if (objectSnapButton_ != nullptr && objectSnapButton_->isChecked()) {
        // 本步的参考点（及点序列的上一点）不作捕捉目标：吸到它上面只会得到零距离或退化形体。
        std::vector<QVector3D> excluded;
        if (const ix::Step* step = currentStep()) {
            QVector3D reference;
            QVector3D axis;
            if (stepReference(*step, &reference, &axis)) {
                excluded.push_back(reference);
            }
        }
        if (!session_.sequence.isEmpty()) {
            excluded.push_back(session_.sequence.back());
        }
        const auto isExcluded = [&excluded](const QVector3D& candidate) {
            for (const QVector3D& point : excluded) {
                if ((candidate - point).lengthSquared() <= 1.0e-12f) {
                    return true;
                }
            }
            return false;
        };
        const double radius = 10.0 * gt::ui::UiScale::instance().scale();
        double best = radius;
        const SnapPoint* bestPoint = nullptr;
        std::vector<SnapPoint> sessionPoints;
        for (auto it = session_.values.constBegin(); it != session_.values.constEnd(); ++it) {
            if (isSessionPoint(session_.script, it.key()) && it.value().typeId() == QMetaType::QVector3D) {
                sessionPoints.push_back({it.value().value<QVector3D>(), QStringLiteral("已选点")});
            }
        }
        for (const QVector3D& sequencePoint : session_.sequence) {
            sessionPoints.push_back({sequencePoint, QStringLiteral("已选点")});
        }
        // 面心：只取光标下最前面那个平面的面心，背后被挡住的面不会抢走捕捉。
        std::vector<SnapPoint> faceCentre;
        int faceObjectId = 0;
        int faceIndex = -1;
        if (const FaceInfo* info = faceInfoAt(position, &faceObjectId, &faceIndex); info != nullptr && info->planar) {
            faceCentre.push_back({info->face.centroid, QStringLiteral("面心")});
        }
        // 结构模型的节点（几何与结构对齐用）。
        if (externalSnapProvider_ && !externalSnapsValid_) {
            externalSnapCache_.clear();
            for (const auto& [point, label] : externalSnapProvider_()) {
                externalSnapCache_.push_back({point, label});
            }
            externalSnapsValid_ = true;
        }
        for (const auto* list : {&snapPoints(), static_cast<const std::vector<SnapPoint>*>(&faceCentre),
                                 static_cast<const std::vector<SnapPoint>*>(&sessionPoints),
                                 static_cast<const std::vector<SnapPoint>*>(&externalSnapCache_)}) {
            for (const SnapPoint& candidate : *list) {
                if (isExcluded(candidate.point)) {
                    continue;
                }
                const QPointF screen = layer_->worldToScreen(candidate.point);
                const double distance = std::hypot(screen.x() - position.x(), screen.y() - position.y());
                if (distance < best) {
                    best = distance;
                    bestPoint = &candidate;
                }
            }
            if (bestPoint != nullptr) {
                *point = bestPoint->point;
                *snapLabel = bestPoint->label;
                return true;
            }
        }
    }
    const ix::PlaneFrame plane = planeOverride != nullptr ? *planeOverride : sessionPlane();
    const double denominator = QVector3D::dotProduct(direction, plane.normal);
    QVector3D hit;
    if (std::abs(denominator) > 1.0e-4) {
        const double t = QVector3D::dotProduct(plane.origin - origin, plane.normal) / denominator;
        hit = origin + direction * static_cast<float>(t);
    } else {
        // 平面与视线平行：退回到过平面原点、垂直视线的平面。
        const double t = QVector3D::dotProduct(plane.origin - origin, direction);
        hit = origin + direction * static_cast<float>(t);
    }
    const double increment = planeOverride != nullptr ? 0.0 : snapIncrement();
    if (increment > 0.0) {
        const QVector3D offset = hit - plane.origin;
        const double a = std::round(QVector3D::dotProduct(offset, plane.u) / increment) * increment;
        const double b = std::round(QVector3D::dotProduct(offset, plane.v) / increment) * increment;
        const double c = QVector3D::dotProduct(offset, plane.normal);
        hit = plane.toWorld(a, b) + plane.normal * static_cast<float>(c);
    }
    *point = hit;
    return true;
}

bool GeometryWorkbench::parsePointInput(const QString& text, QVector3D* point, QString* error) const {
    QString body = text.trimmed();
    const bool relative = body.startsWith(QLatin1Char('@'));
    if (relative) {
        body = body.mid(1);
    }
    const QStringList parts = body.split(QRegularExpression(QStringLiteral("[,\\s，]+")), Qt::SkipEmptyParts);
    if (parts.isEmpty() || parts.size() > 3) {
        *error = QStringLiteral("坐标格式为 x,y,z、x,y 或 @dx,dy");
        return false;
    }
    double numbers[3] = {0.0, 0.0, 0.0};
    for (int index = 0; index < parts.size(); ++index) {
        bool ok = false;
        numbers[index] = parts[index].toDouble(&ok);
        if (!ok) {
            *error = QCoreApplication::translate("CGCS", "无法识别的数值“%1”").arg(parts[index]);
            return false;
        }
    }
    // 相对坐标/直接距离的基点：点序列的上一点 > 本步参考点 > 上一个拾取点。
    QVector3D base;
    bool hasBase = false;
    if (!session_.sequence.isEmpty()) {
        base = session_.sequence.back();
        hasBase = true;
    } else if (const ix::Step* step = currentStep()) {
        QVector3D axis;
        hasBase = stepReference(*step, &base, &axis);
    }
    if (!hasBase && session_.hasLastPoint) {
        base = session_.lastPoint;
        hasBase = true;
    }
    const ix::PlaneFrame plane = sessionPlane();
    if (parts.size() == 1) {
        if (relative || !hasBase || !session_.cursorValid || (session_.cursorPoint - base).lengthSquared() < 1.0e-18f) {
            *error = QStringLiteral("请输入坐标 x,y,z；或先移动鼠标指定方向后输入距离");
            return false;
        }
        *point = base + (session_.cursorPoint - base).normalized() * static_cast<float>(numbers[0]);
        return true;
    }
    if (parts.size() == 2) {
        const QVector3D offset = plane.u * static_cast<float>(numbers[0]) + plane.v * static_cast<float>(numbers[1]);
        *point = relative ? (hasBase ? base : plane.origin) + offset : plane.origin + offset;
        return true;
    }
    const QVector3D value(static_cast<float>(numbers[0]), static_cast<float>(numbers[1]), static_cast<float>(numbers[2]));
    *point = relative ? (hasBase ? base : QVector3D()) + value : value;
    return true;
}

bool GeometryWorkbench::acceptSessionInput(const QString& text) {
    const ix::Step* step = currentStep();
    if (step == nullptr) {
        return true;
    }
    const QString input = text.trimmed();
    const QString upper = input.toUpper();
    if (input.isEmpty() && !step->defaultOption.isEmpty()) {
        // AutoCAD 式默认选项（如剖切的 <三点>、<保留两个侧面>）：回车等同输入该选项。
        return acceptSessionInput(step->defaultOption);
    }
    if (!input.isEmpty()) {
        for (const ix::StepOption& option : step->options) {
            if (upper != option.letter.toUpper() && input != option.label && input.compare(gt::ui::displayText(option.label), Qt::CaseInsensitive) != 0) {
                continue;
            }
            if (!option.setKey.isEmpty()) {
                session_.values.insert(option.setKey, option.setValue);
            }
            if (!option.toggleKey.isEmpty()) {
                const bool enabled = !tentativeParams(false).value(option.toggleKey).toBool();
                session_.values.insert(option.toggleKey, enabled);
                appendLog(QStringLiteral("%1：%2").arg(option.label, enabled ? QCoreApplication::translate("CGCS", "开") : QCoreApplication::translate("CGCS", "关")));
                refreshSessionPrompt();
                refreshSessionOverlay();
                return true;
            }
            if (step->kind == ix::StepKind::Keyword || (step->kind == ix::StepKind::Axis && option.subStep < 0)
                || ((step->kind == ix::StepKind::Point || step->kind == ix::StepKind::PickObject) && option.subStep < 0
                    && option.value.isValid())) {
                commitStepValue(option.value);
                return true;
            }
            if (step->kind == ix::StepKind::PointSequence && option.letter == QStringLiteral("U")) {
                if (!session_.sequence.isEmpty()) {
                    session_.sequence.removeLast();
                }
                refreshSessionPrompt();
                refreshSessionOverlay();
                return true;
            }
            if (option.finish) {
                if (session_.sequence.size() < step->minCount) {
                    appendLog(QCoreApplication::translate("CGCS", "至少需要 %1 个点").arg(step->minCount), true);
                    return true;
                }
                session_.values.insert(QStringLiteral("closed"), option.value);
                commitStepValue(QVariant::fromValue(session_.sequence));
                return true;
            }
            if (option.subStep >= 0) {
                session_.subStepLast = option.subStep + std::max(1, option.subStepCount) - 1;
                session_.chainOption = &option;
                session_.cursorValue = QVariant();
                const int first = nextSubStep(option.subStep);
                if (first < 0) {
                    // 子步骤都不需要：直接按链结束处理。
                    session_.subStepIndex = session_.subStepLast;
                    advanceSession();
                    return true;
                }
                session_.subStepIndex = first;
                refreshSessionPrompt();
                refreshSessionOverlay();
                return true;
            }
        }
    }
    const auto candidates = [this, step]() {
        QList<int> ids;
        for (const WorkspaceObject& object : objects_) {
            if (object.visible && (maskOf(object.shape.kind()) & step->objectMask)) {
                ids.push_back(object.id);
            }
        }
        return ids;
    };
    if (input.isEmpty()) {
        switch (step->kind) {
        case ix::StepKind::SelectOne:
        case ix::StepKind::SelectMany:
            if (session_.selection.size() >= (step->kind == ix::StepKind::SelectMany ? step->minCount : 1)) {
                commitStepValue(QVariant::fromValue(step->kind == ix::StepKind::SelectOne ? session_.selection.mid(0, 1)
                                                                                         : session_.selection));
            } else {
                appendLog(QCoreApplication::translate("CGCS", "请至少选择 %1 个对象").arg(std::max(1, step->minCount)), true);
            }
            return true;
        case ix::StepKind::PointSequence:
            if (session_.sequence.size() >= step->minCount) {
                commitStepValue(QVariant::fromValue(session_.sequence));
            } else {
                appendLog(QCoreApplication::translate("CGCS", "至少需要 %1 个点").arg(step->minCount), true);
            }
            return true;
        default: {
            if (session_.script != nullptr && step->key == session_.script->repeatStep) {
                // 连续操作（如复制的第二点）中回车结束命令。
                endSession();
                return true;
            }
            const QVariant fallback = stepDefault(*step);
            if (fallback.isValid()) {
                commitStepValue(fallback);
            } else {
                appendLog(QCoreApplication::translate("CGCS", "请在视图中拾取或输入值"), true);
            }
            return true;
        }
        }
    }
    bool ok = false;
    QString error;
    switch (step->kind) {
    case ix::StepKind::Point:
    case ix::StepKind::PointSequence: {
        QVector3D point;
        if (parsePointInput(input, &point, &error)) {
            if (step->kind == ix::StepKind::Point) {
                commitStepValue(QVariant::fromValue(point));
            } else {
                appendSequencePoint(point);
            }
            return true;
        }
        break;
    }
    case ix::StepKind::Axis: {
        QVector3D point;
        if (parsePointInput(input, &point, &error)) {
            const QVariant value = valueFromPoint(*step, point, true, nullptr, nullptr);
            if (value.isValid()) {
                commitStepValue(value);
                return true;
            }
            error = QStringLiteral("轴上的点不能与基点重合");
        }
        break;
    }
    case ix::StepKind::Distance:
    case ix::StepKind::Height:
    case ix::StepKind::Number:
    case ix::StepKind::Angle: {
        const double value = input.toDouble(&ok);
        if (ok) {
            commitStepValue(value);
            return true;
        }
        error = QStringLiteral("请输入数值");
        break;
    }
    case ix::StepKind::Integer: {
        const int value = input.toInt(&ok);
        if (ok) {
            commitStepValue(value);
            return true;
        }
        error = QStringLiteral("请输入整数");
        break;
    }
    case ix::StepKind::SelectOne:
    case ix::StepKind::SelectMany:
        if (upper == QStringLiteral("ALL") || input == QStringLiteral("全部")) {
            const QList<int> ids = candidates();
            if (ids.size() >= std::max(1, step->minCount)) {
                commitStepValue(QVariant::fromValue(step->kind == ix::StepKind::SelectOne ? ids.mid(0, 1) : ids));
                return true;
            }
            error = QStringLiteral("可选对象不足");
        } else {
            error = QStringLiteral("请在视图中单击选择对象，回车结束");
        }
        break;
    case ix::StepKind::Keyword:
        error = QStringLiteral("无效选项");
        break;
    case ix::StepKind::PickObject:
        error = QStringLiteral("请在视图中单击对象上要处理的那一段（拖框可一次处理多段）");
        break;
    }
    if (findCommand(input) != nullptr && step->kind != ix::StepKind::Keyword) {
        return false;
    }
    appendLog(QStringLiteral("“%1”：%2").arg(input, error), true);
    return true;
}

void GeometryWorkbench::sessionPickPoint(const QVector3D& point) {
    const ix::Step* step = currentStep();
    if (step == nullptr) {
        return;
    }
    session_.cursorValid = true;
    session_.cursorPoint = point;
    if (step->kind == ix::StepKind::PointSequence) {
        appendSequencePoint(point);
        return;
    }
    const QVariant value = valueFromPoint(*step, point, true, nullptr, nullptr);
    if (value.isValid()) {
        commitStepValue(value);
    }
}

void GeometryWorkbench::sessionClickObject(int id) {
    const ix::Step* step = currentStep();
    if (step == nullptr || id <= 0
        || (step->kind != ix::StepKind::SelectOne && step->kind != ix::StepKind::SelectMany)) {
        return;
    }
    const WorkspaceObject* object = findObject(id);
    if (object == nullptr || !(maskOf(object->shape.kind()) & step->objectMask)) {
        appendLog(QCoreApplication::translate("CGCS", "对象类型不符"), true);
        return;
    }
    if (step->kind == ix::StepKind::SelectOne) {
        commitStepValue(QVariant::fromValue(QList<int>{id}));
        return;
    }
    if (session_.selection.contains(id)) {
        session_.selection.removeAll(id);
    } else {
        session_.selection.push_back(id);
    }
    refreshSessionPrompt();
    refreshSessionOverlay();
}

void GeometryWorkbench::handlePreviewClick(const QPointF& position, int itemId, Qt::KeyboardModifiers modifiers) {
    if (!session_.active) {
        QList<int> ids = selectedObjectIds();
        const bool additive = modifiers & (Qt::ControlModifier | Qt::ShiftModifier);
        if (!additive) {
            ids.clear();
            if (itemId != 0) {
                ids.push_back(itemId);
            }
        } else if (itemId != 0) {
            if (ids.contains(itemId)) {
                ids.removeAll(itemId);
            } else {
                ids.push_back(itemId);
            }
        }
        setSelectedObjectIds(ids);
        return;
    }
    const ix::Step* step = currentStep();
    if (step == nullptr) {
        return;
    }
    switch (step->kind) {
    case ix::StepKind::SelectOne:
    case ix::StepKind::SelectMany:
        sessionClickObject(itemId);
        break;
    case ix::StepKind::Point:
    case ix::StepKind::Distance:
    case ix::StepKind::Height:
    case ix::StepKind::Angle:
    case ix::StepKind::Axis:
        updateSessionCursor(position);
        if (session_.cursorValue.isValid()) {
            commitStepValue(session_.cursorValue);
        }
        break;
    case ix::StepKind::PointSequence:
        updateSessionCursor(position);
        if (session_.cursorValid) {
            appendSequencePoint(session_.cursorPoint);
        }
        break;
    case ix::StepKind::PickObject:
        updateSessionCursor(position);
        if (session_.cursorValue.isValid()) {
            commitStepValue(session_.cursorValue);
        }
        break;
    default:
        break;
    }
}

void GeometryWorkbench::handlePreviewBoxDrag(const QRectF& rect, bool crossing) {
    const ix::Step* step = currentStep();
    if (step == nullptr || step->kind != ix::StepKind::PickObject || rect.width() < 2.0 || rect.height() < 2.0) {
        return;
    }
    commitStepValue(QVariantMap{{QStringLiteral("rect"), rect}, {QStringLiteral("crossing"), crossing}});
}

int GeometryWorkbench::nextSubStep(int from) const {
    if (session_.script == nullptr) {
        return -1;
    }
    const auto& subSteps = session_.script->subSteps;
    for (int index = std::max(0, from); index <= session_.subStepLast && index < static_cast<int>(subSteps.size()); ++index) {
        const ix::Step& candidate = subSteps[static_cast<std::size_t>(index)];
        if (!candidate.when || candidate.when(session_.values)) {
            return index;
        }
    }
    return -1;
}

bool GeometryWorkbench::pickObjectAt(const QPointF& position, int mask, int* id, QVector3D* point) const {
    if (layer_ == nullptr) {
        return false;
    }
    double best = 8.0 * gt::ui::UiScale::instance().scale();
    bool found = false;
    for (const WorkspaceObject& object : objects_) {
        if (!object.visible || !(maskOf(object.shape.kind()) & mask)) {
            continue;
        }
        for (const auto& polyline : displayMesh(object.shape).edgePolylines) {
            for (std::size_t index = 1; index < polyline.size(); ++index) {
                const QPointF a = layer_->worldToScreen(polyline[index - 1]);
                const QPointF b = layer_->worldToScreen(polyline[index]);
                const QPointF ab = b - a;
                const double lengthSquared = ab.x() * ab.x() + ab.y() * ab.y();
                const double t = lengthSquared > 1.0e-12
                                     ? std::clamp(((position.x() - a.x()) * ab.x() + (position.y() - a.y()) * ab.y()) / lengthSquared, 0.0, 1.0)
                                     : 0.0;
                const QPointF closest = a + t * ab;
                const double distance = std::hypot(position.x() - closest.x(), position.y() - closest.y());
                if (distance < best) {
                    best = distance;
                    found = true;
                    *id = object.id;
                    // 正交投影：屏幕上的线性插值就是空间中的线性插值。
                    *point = polyline[index - 1] + (polyline[index] - polyline[index - 1]) * static_cast<float>(t);
                }
            }
        }
    }
    return found;
}

// 左键框选：空闲时改变选择集（Ctrl/Shift 加选），选择步骤中加入当前选择。
void GeometryWorkbench::handlePreviewBoxSelect(const QList<int>& ids, Qt::KeyboardModifiers modifiers) {
    if (!session_.active) {
        QList<int> selection = (modifiers & (Qt::ControlModifier | Qt::ShiftModifier)) ? selection_ : QList<int>{};
        for (int id : ids) {
            if (!selection.contains(id)) {
                selection.push_back(id);
            }
        }
        setSelectedObjectIds(selection);
        return;
    }
    const ix::Step* step = currentStep();
    if (step == nullptr || (step->kind != ix::StepKind::SelectOne && step->kind != ix::StepKind::SelectMany)) {
        return;
    }
    QList<int> matching;
    for (int id : ids) {
        const WorkspaceObject* object = findObject(id);
        if (object != nullptr && (maskOf(object->shape.kind()) & step->objectMask)) {
            matching.push_back(id);
        }
    }
    if (matching.isEmpty()) {
        return;
    }
    if (step->kind == ix::StepKind::SelectOne) {
        commitStepValue(QVariant::fromValue(QList<int>{matching.front()}));
        return;
    }
    for (int id : matching) {
        if (!session_.selection.contains(id)) {
            session_.selection.push_back(id);
        }
    }
    refreshSessionPrompt();
    refreshSessionOverlay();
}

double GeometryWorkbench::axisGizmoLength() const {
    const double pixels = layer_ != nullptr ? layer_->pixelsPerUnit() : 0.0;
    return pixels > 0.0 ? gt::ui::dp(84) / pixels : 1.0;
}

int GeometryWorkbench::axisAt(const QPointF& position, const QVector3D& reference) const {
    if (layer_ == nullptr) {
        return -1;
    }
    const double scale = gt::ui::UiScale::instance().scale();
    const QPointF center = layer_->worldToScreen(reference);
    // 交点附近三条线挤在一起，留给“拾取第二点”。
    if (std::hypot(position.x() - center.x(), position.y() - center.y()) < 12.0 * scale) {
        return -1;
    }
    const float length = static_cast<float>(axisGizmoLength());
    double best = 8.0 * scale;
    int bestAxis = -1;
    for (int axis = 0; axis < 3; ++axis) {
        QVector3D direction(0.0f, 0.0f, 0.0f);
        direction[axis] = 1.0f;
        const QPointF a = layer_->worldToScreen(reference - direction * length);
        const QPointF b = layer_->worldToScreen(reference + direction * length);
        const QPointF ab = b - a;
        const double lengthSquared = ab.x() * ab.x() + ab.y() * ab.y();
        if (lengthSquared < 4.0) {
            continue; // 轴线正对视线
        }
        const double t = std::clamp(((position.x() - a.x()) * ab.x() + (position.y() - a.y()) * ab.y()) / lengthSquared, 0.0, 1.0);
        const QPointF closest = a + t * ab;
        const double distance = std::hypot(position.x() - closest.x(), position.y() - closest.y());
        if (distance < best) {
            best = distance;
            bestAxis = axis;
        }
    }
    return bestAxis;
}

void GeometryWorkbench::updateSessionCursor(const QPointF& position) {
    if (!session_.active) {
        return;
    }
    const ix::Step* step = currentStep();
    if (step == nullptr) {
        return;
    }
    const bool pointLike = step->kind == ix::StepKind::Point || step->kind == ix::StepKind::PointSequence
                           || step->kind == ix::StepKind::Distance || step->kind == ix::StepKind::Height
                           || step->kind == ix::StepKind::Angle || step->kind == ix::StepKind::Axis;
    session_.hoveredAxis = -1;
    if (step->kind == ix::StepKind::PickObject) {
        int id = 0;
        QVector3D point;
        session_.snapLabel.clear();
        if (pickObjectAt(position, step->objectMask, &id, &point)) {
            session_.cursorValid = true;
            session_.cursorPoint = point;
            session_.cursorValue = QVariantMap{{QStringLiteral("id"), id}, {QStringLiteral("point"), QVariant::fromValue(point)}};
        } else {
            session_.cursorValid = false;
            session_.cursorValue = QVariant();
        }
        refreshSessionOverlay();
        return;
    }
    if (!pointLike) {
        session_.cursorValid = false;
        refreshSessionOverlay();
        return;
    }
    if (step->kind == ix::StepKind::Point && step->surfacePick) {
        // 取光标下的对象表面，并沿视线往里推一个像素：点落在被单击的那部分实体内，
        // 单击切口面也能分出是哪一侧；光标下没有对象时取工作平面上的点（不捕捉、不取整）。
        QVector3D origin;
        QVector3D direction;
        if (layer_ == nullptr || !layer_->viewRay(position, &origin, &direction)) {
            session_.cursorValid = false;
            session_.cursorValue = QVariant();
            refreshSessionOverlay();
            return;
        }
        direction.normalize();
        QVector3D point;
        if (layer_->surfacePointAt(position, &point)) {
            point += direction * static_cast<float>(1.0 / std::max(layer_->pixelsPerUnit(), 1.0e-9));
        } else {
            const ix::PlaneFrame plane = sessionPlane();
            const double denominator = QVector3D::dotProduct(direction, plane.normal);
            const double t = std::abs(denominator) > 1.0e-4 ? QVector3D::dotProduct(plane.origin - origin, plane.normal) / denominator
                                                             : QVector3D::dotProduct(plane.origin - origin, direction);
            point = origin + direction * static_cast<float>(t);
        }
        session_.cursorValid = true;
        session_.cursorPoint = point;
        session_.snapLabel.clear();
        session_.cursorValue = QVariant::fromValue(point);
        refreshSessionOverlay();
        return;
    }
    // 动态工作平面：取点与拖动半径时跟随光标下的实体平面；高度、角度等步骤沿用已定的面。
    if (step->kind == ix::StepKind::Point || step->kind == ix::StepKind::PointSequence || step->kind == ix::StepKind::Distance) {
        updateFacePlane(position);
    }
    QVector3D reference;
    QVector3D axis;
    const bool hasReference = stepReference(*step, &reference, &axis);
    // 轴向步骤：光标靠近 X/Y/Z 指示线时直接取该轴。
    if (step->kind == ix::StepKind::Axis && hasReference) {
        const int hovered = axisAt(position, reference);
        if (hovered >= 0) {
            QVector3D direction(0.0f, 0.0f, 0.0f);
            direction[hovered] = 1.0f;
            session_.hoveredAxis = hovered;
            session_.cursorValid = true;
            session_.cursorPoint = reference + direction * static_cast<float>(axisGizmoLength());
            session_.snapLabel.clear();
            session_.cursorValue = QVariant::fromValue(direction);
            refreshSessionOverlay();
            return;
        }
    }
    // 角度步骤：在过旋转中心、垂直于旋转轴的平面上取点。
    ix::PlaneFrame anglePlane;
    const ix::PlaneFrame* planeOverride = nullptr;
    if (step->kind == ix::StepKind::Angle && hasReference) {
        anglePlane.origin = reference;
        anglePlane.normal = axis.normalized();
        ix::angleBasis(axis, sessionPlane(), &anglePlane.u, &anglePlane.v);
        planeOverride = &anglePlane;
    }
    QVector3D point;
    QString label;
    QVector3D origin;
    QVector3D direction;
    if (!resolveCursorPoint(position, &point, &label, planeOverride) || !layer_->viewRay(position, &origin, &direction)) {
        session_.cursorValid = false;
        refreshSessionOverlay();
        return;
    }
    session_.cursorValid = true;
    session_.cursorPoint = point;
    session_.snapLabel = label;
    session_.cursorValue = valueFromPoint(*step, point, !label.isEmpty(), &origin, &direction);
    refreshSessionOverlay();
}

QString GeometryWorkbench::currentPrompt() const {
    const ix::Step* step = currentStep();
    if (step == nullptr) {
        return gt::ui::isEnglish() ? QStringLiteral("Command:") : QStringLiteral("命令:");
    }
    const CommandSpec* spec = findCommand(session_.command);
    QString text = QStringLiteral("%1 %2").arg(spec != nullptr ? gt::ui::displayText(spec->title) : session_.command, gt::ui::displayText(step->prompt));
    if (!step->options.empty()) {
        QStringList labels;
        const QHash<QString, QVariant> params = step->options.size() > 0 ? tentativeParams(false) : QHash<QString, QVariant>{};
        for (const ix::StepOption& option : step->options) {
            QString label = gt::ui::displayText(option.label);
            if (!option.toggleKey.isEmpty()) {
                label += params.value(option.toggleKey).toBool() ? (gt::ui::isEnglish() ? ":On" : QStringLiteral(":开")) : (gt::ui::isEnglish() ? ":Off" : QStringLiteral(":关"));
            }
            labels.push_back(QStringLiteral("%1(%2)").arg(label, option.letter));
        }
        text += QStringLiteral(" [%1]").arg(labels.join(QLatin1Char('/')));
    }
    if (step->kind == ix::StepKind::SelectMany) {
        text += QCoreApplication::translate("CGCS", "（已选 %1 个，回车结束）").arg(session_.selection.size());
    } else if (step->kind == ix::StepKind::PointSequence) {
        text += QCoreApplication::translate("CGCS", "（已有 %1 点，回车结束）").arg(session_.sequence.size());
    }
    if (!step->defaultOption.isEmpty()) {
        for (const ix::StepOption& option : step->options) {
            if (option.letter == step->defaultOption) {
                text += QStringLiteral(" <%1>").arg(gt::ui::displayText(option.label));
            }
        }
    } else if (const QVariant fallback = stepDefault(*step); fallback.isValid()) {
        text += QStringLiteral(" <%1>").arg(stepValueText(*step, fallback));
    }
    return text + QStringLiteral(":");
}

void GeometryWorkbench::refreshSessionPrompt() {
    // 正在执行的命令在工具条中保持按下。
    emit activeCommandChanged(session_.active ? session_.command : QString());
    if (promptLabel_ == nullptr || commandLine_ == nullptr) {
        return;
    }
    const ix::Step* step = currentStep();
    if (step == nullptr) {
        if (aiAgent_ != nullptr && aiAgent_->busy()) {
            const QString activity = aiActivity_.isEmpty() ? QStringLiteral("执行中…") : aiActivity_;
            promptLabel_->setText(QStringLiteral("<b>AI</b> %1").arg(activity.toHtmlEscaped()));
            commandLine_->setPlaceholderText(QCoreApplication::translate("CGCS", "AI 执行中，Esc 或右侧按钮停止"));
        } else if (aiMode()) {
            promptLabel_->setText(QStringLiteral("<b>AI:</b>"));
            commandLine_->setPlaceholderText(
                QCoreApplication::translate("CGCS", "描述要建的模型"));
        } else {
            promptLabel_->setText(QCoreApplication::translate("CGCS", "命令:"));
            commandLine_->setPlaceholderText(
                (gt::ui::isEnglish() ? QStringLiteral("Command or AI request") : QStringLiteral("命令或中文描述")));
        }
        return;
    }
    const QString text = currentPrompt();
    const int split = text.indexOf(QLatin1Char(' '));
    promptLabel_->setText(QStringLiteral("<b>%1</b>%2").arg(text.left(split).toHtmlEscaped(), text.mid(split).toHtmlEscaped()));
    QString hint;
    switch (step->kind) {
    case ix::StepKind::Point:
        hint = QStringLiteral("单击拾取，或输入 x,y,z ／ x,y ／ @dx,dy ／ 距离");
        break;
    case ix::StepKind::PointSequence:
        hint = QStringLiteral("单击拾取，或输入坐标；回车结束");
        break;
    case ix::StepKind::Distance:
    case ix::StepKind::Height:
        hint = QStringLiteral("拖动鼠标单击，或输入数值；回车取默认值");
        break;
    case ix::StepKind::Angle:
        hint = QStringLiteral("绕轴拖动鼠标单击，或输入角度（右手定则为正）；回车取默认值");
        break;
    case ix::StepKind::Axis:
        hint = QStringLiteral("输入 X/Y/Z，单击彩色轴线，或拾取/输入轴上第二点；回车取默认轴");
        break;
    case ix::StepKind::SelectOne:
    case ix::StepKind::SelectMany:
        hint = QStringLiteral("在视图中单击或框选对象；回车结束");
        break;
    default:
        hint = QStringLiteral("输入后回车；空回车取默认值");
        break;
    }
    if (!step->hint.isEmpty()) {
        hint = step->hint;
    }
    commandLine_->setPlaceholderText(hint);
}

void GeometryWorkbench::refreshSessionOverlay() {
    if (layer_ == nullptr) {
        return;
    }
    if (!session_.active) {
        layer_->clearOverlay();
        return;
    }
    GeometryViewLayer::Overlay overlay;
    const ix::Step* step = currentStep();
    QSet<int> highlighted;
    for (auto it = session_.values.constBegin(); it != session_.values.constEnd(); ++it) {
        if (isSessionPoint(session_.script, it.key()) && it.value().typeId() == QMetaType::QVector3D) {
            overlay.markers.push_back(it.value().value<QVector3D>());
        } else if (it.value().typeId() == qMetaTypeId<QList<int>>()) {
            for (int id : it.value().value<QList<int>>()) {
                highlighted.insert(id);
            }
        }
    }
    for (const QVector3D& point : session_.sequence) {
        overlay.markers.push_back(point);
    }
    for (int id : session_.selection) {
        highlighted.insert(id);
    }
    layer_->setSelectedIds(highlighted);
    if (session_.face.active) {
        if (const FaceInfo* info = faceInfo(session_.face.objectId, session_.face.faceIndex)) {
            overlay.faceTriangles = info->triangles;
            overlay.faceBoundary = info->boundary;
        }
    }
    if (step == nullptr) {
        layer_->setOverlay(overlay);
        return;
    }
    overlay.cursorText.push_back(step->prompt);
    if (step->kind == ix::StepKind::SelectMany) {
        overlay.cursorText.push_back(QCoreApplication::translate("CGCS", "已选 %1 个").arg(session_.selection.size()));
    } else if (session_.cursorValue.isValid()) {
        overlay.cursorText.push_back(stepValueText(*step, session_.cursorValue));
    }
    QVector3D reference;
    QVector3D axis;
    const bool hasReference = stepReference(*step, &reference, &axis);
    static const QColor axisColors[3] = {QColor(232, 96, 96), QColor(112, 204, 112), QColor(96, 152, 240)};
    if (step->kind == ix::StepKind::Axis && hasReference) {
        // 轴向指示：过参考点的 X/Y/Z 三条彩色线，光标下的一条加粗。
        const float length = static_cast<float>(axisGizmoLength());
        for (int index = 0; index < 3; ++index) {
            QVector3D direction(0.0f, 0.0f, 0.0f);
            direction[index] = 1.0f;
            GeometryViewLayer::AxisLine line;
            line.from = reference - direction * length;
            line.to = reference + direction * length;
            line.color = axisColors[index];
            line.highlighted = session_.hoveredAxis == index;
            line.label = QString(QLatin1Char("XYZ"[index]));
            overlay.axisLines.push_back(line);
        }
    } else if (step->kind == ix::StepKind::Angle && hasReference) {
        // 旋转轴：过旋转中心的虚线，与坐标轴平行时取该轴颜色。
        const QVector3D n = axis.normalized();
        QColor color(110, 224, 255);
        for (int index = 0; index < 3; ++index) {
            if (std::abs(n[index]) > 0.99999f) {
                color = axisColors[index];
            }
        }
        const float length = static_cast<float>(axisGizmoLength()) * 1.6f;
        GeometryViewLayer::AxisLine line;
        line.from = reference - n * length;
        line.to = reference + n * length;
        line.color = color;
        line.dashed = true;
        line.label = ix::axisName(n).remove(QStringLiteral(" 轴"));
        overlay.axisLines.push_back(line);
    }
    if (session_.cursorValid) {
        overlay.hasCursorPoint = true;
        overlay.cursorPoint = session_.cursorPoint;
        overlay.snapped = !session_.snapLabel.isEmpty();
        overlay.snapLabel = session_.snapLabel;
        if (step->kind == ix::StepKind::Height && hasReference && session_.cursorValue.isValid()) {
            const QVector3D tip = reference + axis.normalized() * static_cast<float>(session_.cursorValue.toDouble());
            overlay.guideLines.push_back({reference, tip});
            overlay.cursorPoint = tip;
        } else if (step->kind == ix::StepKind::Axis && session_.hoveredAxis >= 0) {
            overlay.hasCursorPoint = false; // 高亮的轴线本身就是反馈
        } else if (hasReference) {
            overlay.guideLines.push_back({reference, session_.cursorPoint});
        }
    }
    if (step->kind == ix::StepKind::PointSequence) {
        std::vector<QVector3D> polyline(session_.sequence.begin(), session_.sequence.end());
        if (session_.cursorValid) {
            polyline.push_back(session_.cursorPoint);
        }
        if (polyline.size() >= 2) {
            overlay.previewLines.push_back(polyline);
        }
    }
    // 橡皮筋虚影：有参考点、正在拖动取值时才画，避免第一点之前就显示默认尺寸的形体。
    const bool dragging = session_.cursorValue.isValid() && (hasReference || step->profileAxis);
    if (dragging) {
        const QHash<QString, QVariant> params = tentativeParams(true);
        const ix::Script* script = session_.script;
        if (script->transforms && !script->selectionKey.isEmpty()) {
            const std::vector<QMatrix4x4> matrices = script->transforms(params);
            for (int id : variantIds(params, script->selectionKey)) {
                const WorkspaceObject* object = findObject(id);
                if (object == nullptr) {
                    continue;
                }
                for (const auto& polyline : displayMesh(object->shape).edgePolylines) {
                    for (const QMatrix4x4& matrix : matrices) {
                        std::vector<QVector3D> moved;
                        moved.reserve(polyline.size());
                        for (const QVector3D& point : polyline) {
                            moved.push_back(matrix.map(point));
                        }
                        overlay.previewLines.push_back(std::move(moved));
                    }
                }
            }
        } else if (session_.command == QStringLiteral("extrude")) {
            int count = 0;
            const bool custom = variantInt(params, QStringLiteral("dirMode"), 0) == 1;
            const QVector3D direction = variantVector(params, QStringLiteral("dir"), kUp);
            for (int id : variantIds(params, QStringLiteral("profiles"))) {
                const WorkspaceObject* object = findObject(id);
                if (object == nullptr || ++count > 4) {
                    continue;
                }
                const solid::Result result = solid::extrude(object->shape, params.value(QStringLiteral("h")).toDouble(),
                                                            params.value(QStringLiteral("taper")).toDouble(), custom ? &direction : nullptr);
                for (auto& polyline : solid::wireframe(result.shape)) {
                    overlay.previewLines.push_back(std::move(polyline));
                }
            }
        } else if (session_.command == QStringLiteral("revolve")) {
            int count = 0;
            for (int id : variantIds(params, QStringLiteral("profiles"))) {
                const WorkspaceObject* object = findObject(id);
                if (object == nullptr || ++count > 4) {
                    continue;
                }
                const solid::Result result = solid::revolve(object->shape, variantVector(params, QStringLiteral("axisPoint"), QVector3D()),
                                                            variantVector(params, QStringLiteral("axisDir"), kUp),
                                                            params.value(QStringLiteral("angle"), 360.0).toDouble());
                for (auto& polyline : solid::wireframe(result.shape)) {
                    overlay.previewLines.push_back(std::move(polyline));
                }
            }
        } else if (step->kind != ix::StepKind::PointSequence) {
            bool isCreation = false;
            const solid::Result shape = createShapeFromValues(session_.command, params, &isCreation);
            if (isCreation && shape.ok()) {
                for (auto& polyline : solid::wireframe(shape.shape)) {
                    overlay.previewLines.push_back(std::move(polyline));
                }
            }
        }
    }
    if (session_.command == QStringLiteral("slice")) {
        addSliceOverlay(*step, &overlay);
    } else if (session_.command == QStringLiteral("trim")) {
        addTrimOverlay(*step, &overlay);
    }
    layer_->setOverlay(overlay);
}

bool GeometryWorkbench::sliceToolFromParams(const QHash<QString, QVariant>& params, solid::SliceTool* tool, QString* error) const {
    const auto fail = [error](const QString& text) {
        if (error != nullptr) {
            *error = text;
        }
        return false;
    };
    *tool = solid::SliceTool{};
    const auto objectOf = [this, &params](const QString& key) {
        const QList<int> ids = variantIds(params, key);
        return ids.isEmpty() ? nullptr : findObject(ids.front());
    };
    switch (variantInt(params, QStringLiteral("planeMode"), 0)) {
    case 1: {
        const WorkspaceObject* object = objectOf(QStringLiteral("planeObject"));
        if (object == nullptr) {
            return fail(QStringLiteral("请选择用于定义剖切平面的对象。"));
        }
        QString planeError;
        return solid::objectPlane(object->shape, &tool->point, &tool->normal, &planeError)
               || fail(QStringLiteral("%1：%2").arg(object->name, planeError));
    }
    case 2: {
        const WorkspaceObject* object = objectOf(QStringLiteral("surface"));
        if (object == nullptr || object->shape.kind() != solid::ShapeKind::Path) {
            return fail(QStringLiteral("请选择剖切曲线（路径）。"));
        }
        tool->surface = true;
        tool->path = object->shape;
        tool->direction = variantVector(params, QStringLiteral("dir"), kUp);
        return tool->direction.lengthSquared() > 1.0e-18f || fail(QStringLiteral("剖切曲面的扫掠方向无效。"));
    }
    default:
        tool->point = variantVector(params, QStringLiteral("point"), QVector3D());
        tool->normal = variantVector(params, QStringLiteral("normal"), kUp);
        return tool->normal.lengthSquared() > 1.0e-18f || fail(QStringLiteral("剖切平面法向无效。"));
    }
}

void GeometryWorkbench::resetSlicePreview() {
    slicePreview_ = SlicePreview{};
}

void GeometryWorkbench::addSliceOverlay(const ix::Step& step, GeometryViewLayer::Overlay* overlay) {
    const QHash<QString, QVariant> params = tentativeParams(true);
    const QList<int> ids = variantIds(params, QStringLiteral("solids"));
    // 被剖实体的包围盒（取显示网格的顶点，免得每次移动鼠标都算体积属性）。
    bool hasBounds = false;
    QVector3D minPoint;
    QVector3D maxPoint;
    for (int id : ids) {
        const WorkspaceObject* object = findObject(id);
        if (object == nullptr) {
            continue;
        }
        for (const QVector3D& vertex : displayMesh(object->shape).vertices) {
            if (!hasBounds) {
                minPoint = maxPoint = vertex;
                hasBounds = true;
                continue;
            }
            for (int axis = 0; axis < 3; ++axis) {
                minPoint[axis] = std::min(minPoint[axis], vertex[axis]);
                maxPoint[axis] = std::max(maxPoint[axis], vertex[axis]);
            }
        }
    }
    const bool sideStep = step.key == QStringLiteral("side") && currentStep() == &step;
    solid::SliceTool tool;
    QString toolError;
    const bool ready = hasBounds && params.value(QStringLiteral("planeReady")).toBool() && sliceToolFromParams(params, &tool, &toolError);
    if (!ready) {
        if (!toolError.isEmpty() && overlay->cursorText.size() < 3) {
            overlay->cursorText.push_back(toolError);
        }
        if (slicePreview_.side != 0) {
            resetSlicePreview();
            refreshPreview();
        }
        return;
    }
    const float diagonal = std::max((maxPoint - minPoint).length(), 1.0e-6f);
    const float margin = 0.12f * diagonal;
    std::array<QVector3D, 8> corners;
    for (int corner = 0; corner < 8; ++corner) {
        corners[static_cast<std::size_t>(corner)] = QVector3D((corner & 1) ? maxPoint.x() : minPoint.x(), (corner & 2) ? maxPoint.y() : minPoint.y(),
                                                              (corner & 4) ? maxPoint.z() : minPoint.z());
    }
    if (!tool.surface) {
        // 剖切平面：盖住被剖实体包围盒投影的矩形。
        const QVector3D normal = tool.normal.normalized();
        const QVector3D center = 0.5f * (minPoint + maxPoint);
        const QVector3D origin = center - normal * QVector3D::dotProduct(center - tool.point, normal);
        QVector3D u;
        QVector3D v;
        ix::placementAxes(normal, &u, &v);
        float a0 = std::numeric_limits<float>::max();
        float a1 = -a0;
        float b0 = a0;
        float b1 = -a0;
        for (const QVector3D& corner : corners) {
            const float a = QVector3D::dotProduct(corner - origin, u);
            const float b = QVector3D::dotProduct(corner - origin, v);
            a0 = std::min(a0, a);
            a1 = std::max(a1, a);
            b0 = std::min(b0, b);
            b1 = std::max(b1, b);
        }
        a0 -= margin;
        a1 += margin;
        b0 -= margin;
        b1 += margin;
        std::vector<QVector3D> rectangle = {origin + u * a0 + v * b0, origin + u * a1 + v * b0, origin + u * a1 + v * b1, origin + u * a0 + v * b1};
        if (!sideStep) {
            overlay->fills.push_back(rectangle);  // 选侧面时两侧已分开显示，只留虚线边界
        }
        rectangle.push_back(rectangle.front());
        overlay->outlines.push_back(std::move(rectangle));
    } else {
        // 剖切曲面：准线（含两端延长段）沿扫掠方向拉过包围盒的高度范围。
        const QVector3D direction = tool.direction.normalized();
        float h0 = std::numeric_limits<float>::max();
        float h1 = -h0;
        for (const QVector3D& corner : corners) {
            const float h = QVector3D::dotProduct(corner, direction);
            h0 = std::min(h0, h);
            h1 = std::max(h1, h);
        }
        h0 -= margin;
        h1 += margin;
        const std::vector<QVector3D> guide = solid::sliceGuide(tool, 0.6 * diagonal);
        const auto at = [&direction](const QVector3D& point, float height) {
            return point + direction * (height - QVector3D::dotProduct(point, direction));
        };
        std::vector<QVector3D> bottom;
        std::vector<QVector3D> top;
        for (std::size_t index = 0; index < guide.size(); ++index) {
            bottom.push_back(at(guide[index], h0));
            top.push_back(at(guide[index], h1));
            if (index + 1 < guide.size() && !sideStep) {
                overlay->fills.push_back({at(guide[index], h0), at(guide[index + 1], h0), at(guide[index + 1], h1), at(guide[index], h1)});
            }
        }
        if (guide.size() >= 2) {
            overlay->outlines.push_back({bottom.front(), top.front()});
            overlay->outlines.push_back({bottom.back(), top.back()});
            overlay->outlines.push_back(std::move(bottom));
            overlay->outlines.push_back(std::move(top));
        }
    }
    if (!sideStep) {
        if (slicePreview_.side != 0) {
            resetSlicePreview();
            refreshPreview();
        }
        return;
    }

    // —— 在所需的侧面上指定点：剖切面定下后算一次两侧（按剖切面与对象签名缓存），随光标切换保留哪侧 ——
    const auto vectorText = [](const QVector3D& value) {
        return QStringLiteral("%1,%2,%3").arg(value.x(), 0, 'g', 9).arg(value.y(), 0, 'g', 9).arg(value.z(), 0, 'g', 9);
    };
    QString key = tool.surface ? QStringLiteral("S|%1|%2|%3")
                                     .arg(reinterpret_cast<quintptr>(tool.path.data().get()))
                                     .arg(vectorText(tool.direction), vectorText(tool.point))
                               : QStringLiteral("P|%1|%2").arg(vectorText(tool.point), vectorText(tool.normal));
    for (int id : ids) {
        if (const WorkspaceObject* object = findObject(id)) {
            key += QStringLiteral("|%1:%2").arg(id).arg(reinterpret_cast<quintptr>(object->shape.data().get()));
        }
    }
    bool rebuild = false;
    if (slicePreview_.key != key) {
        SlicePreview preview;
        preview.key = key;
        for (int id : ids) {
            const WorkspaceObject* object = findObject(id);
            if (object == nullptr || object->shape.kind() != solid::ShapeKind::Solid) {
                continue;
            }
            const solid::SliceParts parts = solid::slice(object->shape, tool);
            if (!parts.ok()) {
                preview.error = QStringLiteral("%1：%2").arg(object->name, parts.error);
                continue;
            }
            if (!parts.positive.isNull() && !parts.negative.isNull()) {
                preview.parts.push_back({id, parts.positive, parts.negative});
            }
        }
        if (preview.parts.empty() && preview.error.isEmpty()) {
            preview.error = QStringLiteral("剖切面没有穿过所选实体");
        }
        slicePreview_ = std::move(preview);
        rebuild = true;
    }
    // 光标所在一侧；光标离开视图时按默认（回车）两侧都保留；光标恰在剖切面上时保持当前预览。
    int side = 2;
    if (session_.cursorValid && session_.cursorValue.typeId() == QMetaType::QVector3D) {
        const int cursorSide = solid::sliceSide(tool, session_.cursorValue.value<QVector3D>(), 1.0e-7);
        side = cursorSide != 0 ? cursorSide : (slicePreview_.side != 0 ? slicePreview_.side : 2);
    }
    if (slicePreview_.parts.empty()) {
        side = 0;
    }
    if (overlay->cursorText.size() > 1) {
        overlay->cursorText.resize(1);
    }
    overlay->cursorText.push_back(side == 2   ? QStringLiteral("保留两个侧面（切成两个实体）")
                                  : side != 0 ? QStringLiteral("保留光标所在一侧")
                                              : QString());
    if (!slicePreview_.error.isEmpty()) {
        overlay->cursorText.push_back(slicePreview_.error);
    }
    overlay->cursorText.removeAll(QString());
    if (rebuild || side != slicePreview_.side) {
        slicePreview_.side = side;
        refreshPreview();
    }
}

// 剪切边：标准模式取所选剪切边（回车选“全部”时为空 = 全部），快速模式取全部可见的路径与轮廓；不含被修剪的对象本身。
QList<int> GeometryWorkbench::trimCutterIds(const QHash<QString, QVariant>& params, int targetId) const {
    const QList<int> chosen =
        variantInt(params, QStringLiteral("mode"), 0) == 1 ? variantIds(params, QStringLiteral("cutters")) : QList<int>{};
    QList<int> ids;
    for (const WorkspaceObject& object : objects_) {
        const solid::ShapeKind kind = object.shape.kind();
        if (object.id == targetId || !object.visible || (kind != solid::ShapeKind::Path && kind != solid::ShapeKind::Profile)) {
            continue;
        }
        if (chosen.isEmpty() || chosen.contains(object.id)) {
            ids.push_back(object.id);
        }
    }
    return ids;
}

solid::TrimOptions GeometryWorkbench::trimOptions(const QHash<QString, QVariant>& params) const {
    solid::TrimOptions options;
    switch (variantInt(params, QStringLiteral("projection"), 1)) {
    case 0:
        options.projection = QVector3D(0.0f, 0.0f, 0.0f);
        break;
    case 2:
        options.projection = variantVector(params, QStringLiteral("viewDir"),
                                           layer_ != nullptr ? layer_->viewDirection() : kUp);
        break;
    default:
        options.projection = variantVector(params, QStringLiteral("workNormal"), workPlane().normal);
        break;
    }
    options.extendEdges = variantBool(params, QStringLiteral("extend"), false);
    return options;
}

GeometryWorkbench::TrimSplit GeometryWorkbench::trimSplit(int id, const QHash<QString, QVariant>& params) const {
    const WorkspaceObject* object = findObject(id);
    if (object == nullptr) {
        TrimSplit missing;
        missing.pieces.error = QStringLiteral("对象不存在。");
        return missing;
    }
    const solid::TrimOptions options = trimOptions(params);
    const QVector3D& p = options.projection;
    QString key = QStringLiteral("%1:%2|%3,%4,%5|%6")
                      .arg(id)
                      .arg(reinterpret_cast<quintptr>(object->shape.data().get()))
                      .arg(p.x(), 0, 'g', 9)
                      .arg(p.y(), 0, 'g', 9)
                      .arg(p.z(), 0, 'g', 9)
                      .arg(options.extendEdges ? 1 : 0);
    std::vector<solid::Shape> cutters;
    for (int cutterId : trimCutterIds(params, id)) {
        const WorkspaceObject* cutter = findObject(cutterId);
        key += QStringLiteral("|%1:%2").arg(cutterId).arg(reinterpret_cast<quintptr>(cutter->shape.data().get()));
        cutters.push_back(cutter->shape);
    }
    auto it = trimCache_.constFind(key);
    if (it == trimCache_.constEnd()) {
        if (trimCache_.size() > 64) {
            trimCache_.clear();
        }
        TrimSplit split;
        split.pieces = solid::splitPath(object->shape, cutters, options);
        for (const solid::Shape& piece : split.pieces.pieces) {
            split.polylines.push_back(solid::wireframe(piece, 0.002));
        }
        it = trimCache_.insert(key, split);
    }
    return it.value();
}

int GeometryWorkbench::nearestTrimPiece(const TrimSplit& split, const QVector3D& point) {
    int best = 0;
    double bestDistance = std::numeric_limits<double>::max();
    for (std::size_t piece = 0; piece < split.polylines.size(); ++piece) {
        for (const auto& polyline : split.polylines[piece]) {
            for (std::size_t index = 1; index < polyline.size(); ++index) {
                const QVector3D a = polyline[index - 1];
                const QVector3D ab = polyline[index] - a;
                const double lengthSquared = QVector3D::dotProduct(ab, ab);
                const double t = lengthSquared > 0.0 ? std::clamp(QVector3D::dotProduct(point - a, ab) / lengthSquared, 0.0, 1.0) : 0.0;
                const double distance = (point - (a + ab * static_cast<float>(t))).length();
                if (distance < bestDistance) {
                    bestDistance = distance;
                    best = static_cast<int>(piece);
                }
            }
        }
    }
    return best;
}

void GeometryWorkbench::addTrimOverlay(const ix::Step& step, GeometryViewLayer::Overlay* overlay) {
    if (step.kind != ix::StepKind::PickObject || currentStep() != &step) {
        return;
    }
    const QVariantMap pick = session_.cursorValue.toMap();
    if (!pick.contains(QStringLiteral("id"))) {
        return;
    }
    const QHash<QString, QVariant> params = tentativeParams(false);
    const TrimSplit split = trimSplit(pick.value(QStringLiteral("id")).toInt(), params);
    const bool standard = variantInt(params, QStringLiteral("mode"), 0) == 1;
    QString text;
    if (!split.pieces.ok()) {
        text = split.pieces.error;
    } else if (split.pieces.pieces.size() <= 1 && standard) {
        text = QStringLiteral("与剪切边不相交");
    } else if (!split.polylines.empty()) {
        overlay->removedLines = split.polylines[static_cast<std::size_t>(nearestTrimPiece(split, pick.value(QStringLiteral("point")).value<QVector3D>()))];
        text = split.pieces.pieces.size() <= 1 ? QStringLiteral("没有交点：删除整条") : QStringLiteral("剪掉这一段");
    }
    overlay->cursorText = QStringList{step.prompt};
    if (!text.isEmpty()) {
        overlay->cursorText.push_back(text);
    }
}

void GeometryWorkbench::setParameterValues(const QHash<QString, QVariant>& params) {
    const CommandSpec* spec = findCommand(currentCommand_);
    if (spec == nullptr) {
        return;
    }
    for (const ParamSpec& param : spec->params) {
        const auto it = params.constFind(param.key);
        if (it == params.constEnd() || param.type == ParamType::Object || param.type == ParamType::Objects) {
            continue;
        }
        if (param.type == ParamType::PointList && it.value().value<QList<QVector3D>>().isEmpty()) {
            continue;
        }
        params_.insert(param.key, it.value());
    }
}

void GeometryWorkbench::rememberValues(const QHash<QString, QVariant>& values) {
    QHash<QString, QVariant> remembered;
    if (const CommandSpec* spec = findCommand(currentCommand_)) {
        for (const ParamSpec& param : spec->params) {
            // 对象参数随选择而定；“删除源对象”是工具条上的全局开关。
            if (param.type == ParamType::Object || param.type == ParamType::Objects || param.key == QStringLiteral("delete")) {
                continue;
            }
            if (values.contains(param.key)) {
                remembered.insert(param.key, values.value(param.key));
            }
        }
    }
    lastValues_.insert(currentCommand_, remembered);
}

bool GeometryWorkbench::handleKeyPress(QKeyEvent* event) {
    if (event->key() == Qt::Key_Escape) {
        // Esc 只取消命令/停止 AI/清除选择。
        if (session_.active) {
            cancelSession();
        } else if (aiAgent_ != nullptr && aiAgent_->busy()) {
            aiAgent_->stop();
        } else if (!selection_.isEmpty()) {
            setSelectedObjectIds({});
        } else {
            return false;
        }
        return true;
    }
    if (!session_.active && event->key() == Qt::Key_Delete && !selection_.isEmpty()) {
        executeCommand(QStringLiteral("erase"), {{QStringLiteral("objects"), QVariant::fromValue(selection_)}});
        return true;
    }
    if (!session_.active && event->matches(QKeySequence::SelectAll)) {
        QList<int> all;
        for (const WorkspaceObject& object : objects_) {
            if (object.visible) {
                all.push_back(object.id);
            }
        }
        if (layer_) {
            for (const auto& item : layer_->items()) {
                if (item.kind == GeometryViewLayer::ItemKind::RetainedMesh) all.push_back(item.id);
            }
        }
        setSelectedObjectIds(all);
        return true;
    }
    return false;
}

bool GeometryWorkbench::eventFilter(QObject* watched, QEvent* event) {
    if (watched == commandLine_ && event->type() == QEvent::KeyPress) {
        auto* keyEvent = static_cast<QKeyEvent*>(event);
        // 回车提交（Shift+回车换行）。
        if ((keyEvent->key() == Qt::Key_Return || keyEvent->key() == Qt::Key_Enter) && !(keyEvent->modifiers() & Qt::ShiftModifier)) {
            const QString text = commandLine_->toPlainText();
            commandLine_->clear();
            submitCommandLine(text);
            return true;
        }
        // AutoCAD 习惯：命令行为空时空格等同回车。
        if (keyEvent->key() == Qt::Key_Space && commandLine_->toPlainText().isEmpty()) {
            submitCommandLine(QString());
            return true;
        }
        if (keyEvent->key() == Qt::Key_Escape) {
            commandLine_->clear();
            handleKeyPress(keyEvent);
            return true;
        }
        // 命令行为空时 Delete / Ctrl+A 作用于工作区对象，Ctrl+Z / Ctrl+Y 撤销/重做几何操作。
        if (commandLine_->toPlainText().isEmpty()) {
            if (keyEvent->key() == Qt::Key_Delete || keyEvent->matches(QKeySequence::SelectAll)) {
                handleKeyPress(keyEvent);
                return true;
            }
            if (keyEvent->matches(QKeySequence::Undo)) {
                undo();
                return true;
            }
            if (keyEvent->matches(QKeySequence::Redo)) {
                redo();
                return true;
            }
        }
    }
    return QObject::eventFilter(watched, event);
}

} // namespace gt::geometry
