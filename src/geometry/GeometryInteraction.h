#pragma once

#include <QHash>
#include <QMatrix4x4>
#include <QString>
#include <QStringList>
#include <QVariant>
#include <QVector3D>
#include <functional>
#include <vector>

// 三维实体建模的交互式命令脚本（AutoCAD 式）：每个命令按顺序提示若干步骤，每步可在视图中
// 拾取点/拖动取值，或在命令行输入数值、坐标、选项字母，回车取默认值。脚本只描述步骤与
// “会话值 → 命令参数”的换算，执行仍走 GeometryWorkbench::executeCommand。
namespace gt::modelling::interaction {

using Values = QHash<QString, QVariant>;

constexpr int kSolidMask = 1;
constexpr int kProfileMask = 2;
constexpr int kPathMask = 4;
constexpr int kAnyMask = kSolidMask | kProfileMask | kPathMask;

// 工作平面：normal·x = elevation；u/v 与几何内核把 Z 轴转到 normal 时的局部 X/Y 一致。
struct PlaneFrame {
    QVector3D origin = QVector3D(0.0f, 0.0f, 0.0f);
    QVector3D normal = QVector3D(0.0f, 0.0f, 1.0f);
    QVector3D u = QVector3D(1.0f, 0.0f, 0.0f);
    QVector3D v = QVector3D(0.0f, 1.0f, 0.0f);

    QVector3D toWorld(double a, double b) const {
        return origin + u * static_cast<float>(a) + v * static_cast<float>(b);
    }
};

// planeIndex：0 = XY（法向 +Z）1 = XZ（法向 -Y，前视）2 = YZ（法向 +X，右视）。
PlaneFrame planeFrame(int planeIndex, double elevation);
// 实体平面上的工作平面（动态工作平面）：法向取面的法向；u 取与默认局部 X 最接近的直线边方向
// （面与坐标轴对齐时就是默认方向，与同向的标准工作平面一致）；原点为世界原点在面上的投影，栅格取整与世界栅格对齐。
PlaneFrame facePlaneFrame(const QVector3D& pointOnFace, const QVector3D& normal, const std::vector<QVector3D>& lineDirections);
// 与内核 placement 一致的局部轴：Z 轴最短弧转到 axis 后的 X/Y。
void placementAxes(const QVector3D& axis, QVector3D* u, QVector3D* v);
// 绕 axis 量角的基准：u 为零度方向（优先取工作平面 u，其次世界 X/Y/Z 在垂直面上的投影），
// v = axis × u，正角按右手定则（与 QMatrix4x4::rotate、内核 rotated 一致）。
void angleBasis(const QVector3D& axis, const PlaneFrame& plane, QVector3D* u, QVector3D* v);
// 轴向名称：与坐标轴平行时为“X 轴”“-Z 轴”等，否则为空。
QString axisName(const QVector3D& axis);

enum class StepKind {
    Point,          // 拾取点 / 输入坐标
    Distance,       // 到参考点的距离（鼠标拖动或输入）
    Height,         // 沿轴向的高度（可为负）
    Angle,          // 绕参考点、在垂直于轴的平面内的角度（度）
    Axis,           // 过参考点的轴向：X/Y/Z 选项、单击轴向指示线，或拾取轴上第二点
    Number,         // 只能输入的数值
    Integer,        // 只能输入的整数
    Keyword,        // 选项（输入选项字母）
    SelectOne,      // 单击选一个对象
    SelectMany,     // 单击选多个对象，回车结束（minCount 为 0 时可直接回车，值为空列表）
    PointSequence,  // 依次拾取多个点，回车结束
    PickObject      // 单击对象上的某处：值为 {id, point}（point 为对象上离光标最近的点）；拖框为 {rect, crossing}
};

struct StepOption {
    QString letter;
    QString label;
    // Keyword/Axis 步：存入的值；Point 步：不带子步骤的选项直接以此为本步的值；PointSequence 的“闭合”：存入 closed=true 并结束
    QVariant value;
    int subStep = -1;   // 其他步骤：先依次执行 Script::subSteps[subStep, subStep + subStepCount)，再回到本步
    int subStepCount = 1;
    // 子步骤全部完成后由会话值算出本步的值并提交（不设则回到本步继续提示）。
    std::function<QVariant(const Values& session)> complete;
    QString toggleKey;  // 开关选项：翻转会话值[toggleKey]（布尔），仍停留在本步
    // 选中选项时先写入会话值[setKey] = setValue（如修剪的“剪切边”切到标准模式）。
    QString setKey;
    QVariant setValue;
    bool finish = false;
};

struct Step {
    QString key;
    StepKind kind = StepKind::Point;
    QString prompt;
    QString reference;     // 参考点（会话值键）：拖动距离/高度/角度的起点，相对坐标的基点
    QString defaultParam;  // 回车默认值取自该命令参数（参数当前值）
    int objectMask = 0;
    int minCount = 1;
    QString ringKey;       // Distance：取 | |p - ref| - 会话值[ringKey] |（圆环体管半径）
    bool profileAxis = false;  // Height：轴取会话值 profiles 中第一个轮廓的法向，参考点取其形心
    // Angle：旋转中心与旋转轴（不设则为参考点与工作平面法向）。
    std::function<bool(const Values& session, const PlaneFrame& plane, QVector3D* center, QVector3D* axis)> frame;
    std::vector<StepOption> options;
    // 回车时按此选项字母处理（提示里显示为 <选项名>，如剖切的 <三点>）。
    QString defaultOption;
    QString hint;              // 命令行占位提示（不设则按步骤类型给出）
    bool captureView = false;  // 取值时记下当前视线方向（会话值 viewDir，指向屏幕里）
    // Point：取光标下对象表面稍靠里的点（单击要保留的部分），没有对象时取工作平面上的点；不做捕捉与取整。
    bool surfacePick = false;
    // 不满足时跳过本步（主步骤与选项触发的子步骤都适用）。
    std::function<bool(const Values& session)> when;
};

struct Script {
    std::vector<Step> steps;
    std::vector<Step> subSteps;
    // 会话值 → 命令参数（params 预先填好参数面板的当前值，脚本只覆盖已取得的键）。
    std::function<void(const Values& session, const PlaneFrame& plane, Values* params)> apply;
    // 执行后回到此步继续（如复制可连续指定第二点），回车结束。
    QString repeatStep;
    // 修改类命令：拖动时对所选对象施加的变换（用于虚影）。
    std::function<std::vector<QMatrix4x4>(const Values& params)> transforms;
    QString selectionKey;  // transforms 作用的对象参数键
    // 开始时从命令参数抄进会话的键（模式类设置：步骤的 when 与选项可读写，apply 再抄回参数以便记住）。
    QStringList sessionParams;
    // 开始时在命令历史里显示的当前设置（如修剪的“当前设置：投影=UCS，边=不延伸，模式=快速”）。
    std::function<QString(const Values& params)> banner;
    // 动态工作平面：取点/拖动半径时光标下的实体平面（须含已取的点）临时作为本命令的工作平面（新建形体的命令）。
    bool dynamicPlane = false;
};

const Script* scriptFor(const QString& commandKey);

} // namespace gt::modelling::interaction
