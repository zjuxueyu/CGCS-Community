#pragma once

#include <QString>
#include <QVector3D>

namespace gt::modelling {

// 绘图区键入坐标（类似 AutoCAD 动态输入）的上下文：当前工作平面、基点（上一点）与光标点。
struct TypedPointContext {
    // 工作平面法向轴（0=X 1=Y 2=Z）与平面位置（该轴坐标）。
    int planeAxis = 2;
    double planeOffset = 0.0;
    bool hasBasePoint = false;
    QVector3D basePoint = QVector3D(0.0f, 0.0f, 0.0f);
    bool hasCursorPoint = false;
    QVector3D cursorPoint = QVector3D(0.0f, 0.0f, 0.0f);
};

// 解析键入的点坐标（单位 m）：
//   x,y,z        绝对坐标（# 前缀同义）
//   x,y          工作平面内坐标（XY 面为 x,y；XZ 面为 x,z；YZ 面为 y,z），法向坐标取平面位置
//   @dx,dy,dz    相对基点；@dx,dy 为工作平面内相对
//   d            直接距离：自基点沿光标方向 d
//   d<a  @d<a    工作平面内极坐标，a 为度（自平面第一轴转向第二轴），@ 表示相对基点
// 分隔符可用英文/中文逗号、分号或空格。相对输入没有基点时以原点为基点。
bool parseTypedPoint(const QString& text, const TypedPointContext& context, QVector3D* point, QString* error);

// 坐标输入的字符集：数字、小数点、正负号、指数、分隔符与 @ # < 前缀。
bool isTypedPointCharacter(QChar character);

} // namespace gt::modelling
