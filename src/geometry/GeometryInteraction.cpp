#include <QCoreApplication>
#include "geometry/GeometryInteraction.h"

#include <QHash>
#include <QList>
#include <QQuaternion>
#include <cmath>

namespace gt::modelling::interaction {

namespace {

QVector3D pt(const Values& values, const QString& key) {
    return values.value(key).value<QVector3D>();
}

double num(const Values& values, const QString& key) {
    return values.value(key).toDouble();
}

bool has(const Values& values, const QString& key) {
    return values.contains(key);
}

Step point(const QString& key, const QString& prompt, const QString& reference = QString()) {
    Step step;
    step.key = key;
    step.kind = StepKind::Point;
    step.prompt = prompt;
    step.reference = reference;
    return step;
}

Step distance(const QString& key, const QString& prompt, const QString& reference, const QString& defaultParam) {
    Step step;
    step.key = key;
    step.kind = StepKind::Distance;
    step.prompt = prompt;
    step.reference = reference;
    step.defaultParam = defaultParam;
    return step;
}

Step height(const QString& key, const QString& prompt, const QString& reference, const QString& defaultParam) {
    Step step = distance(key, prompt, reference, defaultParam);
    step.kind = StepKind::Height;
    return step;
}

Step angle(const QString& key, const QString& prompt, const QString& reference, const QString& defaultParam) {
    Step step = distance(key, prompt, reference, defaultParam);
    step.kind = StepKind::Angle;
    return step;
}

Step number(const QString& key, const QString& prompt, const QString& defaultParam) {
    Step step;
    step.key = key;
    step.kind = StepKind::Number;
    step.prompt = prompt;
    step.defaultParam = defaultParam;
    return step;
}

Step integer(const QString& key, const QString& prompt, const QString& defaultParam) {
    Step step = number(key, prompt, defaultParam);
    step.kind = StepKind::Integer;
    return step;
}

Step keyword(const QString& key, const QString& prompt, const QString& defaultParam, std::vector<StepOption> options) {
    Step step = number(key, prompt, defaultParam);
    step.kind = StepKind::Keyword;
    step.options = std::move(options);
    return step;
}

Step selectMany(const QString& key, const QString& prompt, int mask, int minCount = 1) {
    Step step;
    step.key = key;
    step.kind = StepKind::SelectMany;
    step.prompt = prompt;
    step.objectMask = mask;
    step.minCount = minCount;
    return step;
}

Step selectOne(const QString& key, const QString& prompt, int mask) {
    Step step = selectMany(key, prompt, mask, 1);
    step.kind = StepKind::SelectOne;
    return step;
}

Step sequence(const QString& key, const QString& prompt, int minCount, std::vector<StepOption> options) {
    Step step;
    step.key = key;
    step.kind = StepKind::PointSequence;
    step.prompt = prompt;
    step.minCount = minCount;
    step.options = std::move(options);
    return step;
}

StepOption option(const QString& letter, const QString& label, const QVariant& value = QVariant(), int subStep = -1) {
    StepOption result;
    result.letter = letter;
    result.label = label;
    result.value = value;
    result.subStep = subStep;
    return result;
}

StepOption toggle(const QString& letter, const QString& label, const QString& key) {
    StepOption result = option(letter, label);
    result.toggleKey = key;
    return result;
}

const StepOption kUndoOption = option(QStringLiteral("U"), QStringLiteral("放弃"));

// 轴向步骤：X/Y/Z 选项直接给出方向；单击指示线或拾取第二点由对话框换算。
Step axisStep(const QString& key, const QString& prompt, const QString& reference, const QString& defaultParam) {
    Step step;
    step.key = key;
    step.kind = StepKind::Axis;
    step.prompt = prompt;
    step.reference = reference;
    step.defaultParam = defaultParam;
    step.options = {option(QStringLiteral("X"), QStringLiteral("X轴"), QVariant::fromValue(QVector3D(1.0f, 0.0f, 0.0f))),
                    option(QStringLiteral("Y"), QStringLiteral("Y轴"), QVariant::fromValue(QVector3D(0.0f, 1.0f, 0.0f))),
                    option(QStringLiteral("Z"), QStringLiteral("Z轴"), QVariant::fromValue(QVector3D(0.0f, 0.0f, 1.0f)))};
    return step;
}

QVector3D sessionAxis(const Values& session, const QString& key, const QVector3D& fallback) {
    const QVariant value = session.value(key);
    if (value.typeId() == QMetaType::QVector3D) {
        const QVector3D axis = value.value<QVector3D>();
        if (axis.lengthSquared() > 1.0e-18f) {
            return axis.normalized();
        }
    }
    return fallback;
}

// 旋转对象的旋转中心：基点；用“两点”另定轴线时取基点在轴线上的投影（绕直线旋转与轴上取哪点无关）。
QVector3D rotateCenter(const Values& session) {
    const QVector3D base = pt(session, QStringLiteral("point"));
    if (!has(session, QStringLiteral("a1")) || !has(session, QStringLiteral("a2"))) {
        return base;
    }
    const QVector3D a1 = pt(session, QStringLiteral("a1"));
    const QVector3D direction = pt(session, QStringLiteral("a2")) - a1;
    if (direction.lengthSquared() <= 1.0e-18f) {
        return a1;
    }
    const QVector3D d = direction.normalized();
    return a1 + d * QVector3D::dotProduct(base - a1, d);
}

// 基本实体/平面图形：轴向取工作平面法向；高度为负时朝反向生成。
// 工作平面的 u 不是默认局部 X 时（斜面上的动态工作平面）给出 xdir，形体与面的边对齐。
void applyAxis(const Values& session, const PlaneFrame& plane, Values* params, const QString& heightKey,
               const QString& heightParam) {
    QVector3D axis = plane.normal;
    if (!heightKey.isEmpty() && has(session, heightKey)) {
        const double value = num(session, heightKey);
        if (value < 0.0) {
            axis = -axis;
        }
        params->insert(heightParam, std::abs(value));
    }
    params->insert(QStringLiteral("axis"), QVariant::fromValue(axis));
    QVector3D defaultU;
    QVector3D defaultV;
    placementAxes(plane.normal, &defaultU, &defaultV);
    if ((plane.u - defaultU).lengthSquared() > 1.0e-10f) {
        params->insert(QStringLiteral("xdir"), QVariant::fromValue(plane.u));
    } else {
        params->remove(QStringLiteral("xdir"));
    }
}

void copyNumber(const Values& session, Values* params, const QString& key, const QString& param = QString()) {
    if (has(session, key)) {
        params->insert(param.isEmpty() ? key : param, num(session, key));
    }
}

void copyValue(const Values& session, Values* params, const QString& key, const QString& param = QString()) {
    if (has(session, key)) {
        params->insert(param.isEmpty() ? key : param, session.value(key));
    }
}

// 两角点 → 中心与在平面内的两边长。
void applyCorners(const Values& session, const PlaneFrame& plane, Values* params, const QString& widthParam,
                  const QString& depthParam) {
    if (!has(session, QStringLiteral("c1"))) {
        return;
    }
    const QVector3D c1 = pt(session, QStringLiteral("c1"));
    if (!has(session, QStringLiteral("c2"))) {
        params->insert(QStringLiteral("base"), QVariant::fromValue(c1));
        return;
    }
    const QVector3D c2 = pt(session, QStringLiteral("c2"));
    const QVector3D delta = c2 - c1;
    const double width = std::abs(QVector3D::dotProduct(delta, plane.u));
    const double depth = std::abs(QVector3D::dotProduct(delta, plane.v));
    params->insert(QStringLiteral("base"), QVariant::fromValue(c1 + 0.5f * delta));
    if (width > 1.0e-9) {
        params->insert(widthParam, width);
    }
    if (depth > 1.0e-9) {
        params->insert(depthParam, depth);
    }
}

QList<QVector3D> sequencePoints(const Values& session, const QString& key) {
    return session.value(key).value<QList<QVector3D>>();
}

QMatrix4x4 aboutPoint(const QVector3D& origin, const QMatrix4x4& linear) {
    QMatrix4x4 matrix;
    matrix.translate(origin);
    matrix *= linear;
    matrix.translate(-origin);
    return matrix;
}

QMatrix4x4 rotation(const QVector3D& origin, const QVector3D& axis, double degrees) {
    QMatrix4x4 linear;
    linear.rotate(static_cast<float>(degrees), axis.normalized());
    return aboutPoint(origin, linear);
}

double polarStep(double totalAngle, int count) {
    return std::abs(std::abs(totalAngle) - 360.0) < 1.0e-9 ? totalAngle / count : totalAngle / std::max(1, count - 1);
}

Values params0;

QHash<QString, Script> buildScripts() {
    QHash<QString, Script> scripts;
    const QString base = QStringLiteral("base");

    // —— 基本实体 ——
    for (const QString& key : {QStringLiteral("box"), QStringLiteral("wedge")}) {
        Script script;
        script.steps = {point(QStringLiteral("c1"), QStringLiteral("指定第一个角点")),
                        point(QStringLiteral("c2"), QStringLiteral("指定其他角点"), QStringLiteral("c1")),
                        height(QStringLiteral("h"), QStringLiteral("指定高度"), QStringLiteral("c1"), QStringLiteral("h"))};
        script.apply = [](const Values& s, const PlaneFrame& plane, Values* p) {
            applyCorners(s, plane, p, QStringLiteral("lx"), QStringLiteral("ly"));
            applyAxis(s, plane, p, QStringLiteral("h"), QStringLiteral("h"));
        };
        scripts.insert(key, script);
    }
    {
        Script script;
        script.steps = {point(base, QStringLiteral("指定底面中心点")),
                        distance(QStringLiteral("r"), QStringLiteral("指定底面半径"), base, QStringLiteral("r")),
                        height(QStringLiteral("h"), QStringLiteral("指定高度"), base, QStringLiteral("h"))};
        script.apply = [](const Values& s, const PlaneFrame& plane, Values* p) {
            copyValue(s, p, QStringLiteral("base"));
            copyNumber(s, p, QStringLiteral("r"));
            applyAxis(s, plane, p, QStringLiteral("h"), QStringLiteral("h"));
        };
        scripts.insert(QStringLiteral("cylinder"), script);
    }
    {
        Script script;
        script.steps = {point(base, QStringLiteral("指定底面中心点")),
                        distance(QStringLiteral("r1"), QStringLiteral("指定底面半径"), base, QStringLiteral("r1")),
                        distance(QStringLiteral("r2"), QStringLiteral("指定顶面半径"), base, QStringLiteral("r2")),
                        height(QStringLiteral("h"), QStringLiteral("指定高度"), base, QStringLiteral("h"))};
        script.apply = [](const Values& s, const PlaneFrame& plane, Values* p) {
            copyValue(s, p, QStringLiteral("base"));
            copyNumber(s, p, QStringLiteral("r1"));
            copyNumber(s, p, QStringLiteral("r2"));
            applyAxis(s, plane, p, QStringLiteral("h"), QStringLiteral("h"));
        };
        scripts.insert(QStringLiteral("cone"), script);
    }
    {
        Script script;
        script.steps = {point(base, QStringLiteral("指定球心")),
                        distance(QStringLiteral("r"), QStringLiteral("指定半径"), base, QStringLiteral("r"))};
        script.apply = [](const Values& s, const PlaneFrame&, Values* p) {
            copyValue(s, p, QStringLiteral("base"));
            copyNumber(s, p, QStringLiteral("r"));
        };
        scripts.insert(QStringLiteral("sphere"), script);
    }
    {
        Script script;
        Step tube = distance(QStringLiteral("r"), QStringLiteral("指定圆管半径"), base, QStringLiteral("r"));
        tube.ringKey = QStringLiteral("R");
        script.steps = {point(base, QStringLiteral("指定圆环中心点")),
                        distance(QStringLiteral("R"), QStringLiteral("指定圆环半径"), base, QStringLiteral("R")), tube};
        script.apply = [](const Values& s, const PlaneFrame& plane, Values* p) {
            copyValue(s, p, QStringLiteral("base"));
            copyNumber(s, p, QStringLiteral("R"));
            copyNumber(s, p, QStringLiteral("r"));
            applyAxis(s, plane, p, QString(), QString());
        };
        scripts.insert(QStringLiteral("torus"), script);
    }
    {
        Script script;
        Step center = point(base, QStringLiteral("指定底面中心点"));
        center.options = {option(QStringLiteral("S"), QStringLiteral("侧面数"), QVariant(), 0)};
        script.subSteps = {integer(QStringLiteral("n"), QStringLiteral("输入侧面数"), QStringLiteral("n"))};
        script.steps = {center,
                        distance(QStringLiteral("r1"), QStringLiteral("指定底面外接半径"), base, QStringLiteral("r1")),
                        distance(QStringLiteral("r2"), QStringLiteral("指定顶面外接半径"), base, QStringLiteral("r2")),
                        height(QStringLiteral("h"), QStringLiteral("指定高度"), base, QStringLiteral("h"))};
        script.apply = [](const Values& s, const PlaneFrame& plane, Values* p) {
            copyValue(s, p, QStringLiteral("base"));
            copyValue(s, p, QStringLiteral("n"));
            copyNumber(s, p, QStringLiteral("r1"));
            copyNumber(s, p, QStringLiteral("r2"));
            applyAxis(s, plane, p, QStringLiteral("h"), QStringLiteral("h"));
        };
        scripts.insert(QStringLiteral("pyramid"), script);
    }
    {
        Script script;
        script.steps = {point(base, QStringLiteral("指定底面中心点")),
                        distance(QStringLiteral("ro"), QStringLiteral("指定外半径"), base, QStringLiteral("ro")),
                        distance(QStringLiteral("ri"), QStringLiteral("指定内半径"), base, QStringLiteral("ri")),
                        height(QStringLiteral("h"), QStringLiteral("指定高度"), base, QStringLiteral("h"))};
        script.apply = [](const Values& s, const PlaneFrame& plane, Values* p) {
            copyValue(s, p, QStringLiteral("base"));
            copyNumber(s, p, QStringLiteral("ro"));
            copyNumber(s, p, QStringLiteral("ri"));
            applyAxis(s, plane, p, QStringLiteral("h"), QStringLiteral("h"));
        };
        scripts.insert(QStringLiteral("tube"), script);
    }
    {
        Script script;
        script.steps = {point(base, QStringLiteral("指定中心点")),
                        distance(QStringLiteral("a"), QStringLiteral("指定第一半轴"), base, QStringLiteral("a")),
                        distance(QStringLiteral("b"), QStringLiteral("指定第二半轴"), base, QStringLiteral("b")),
                        height(QStringLiteral("c"), QStringLiteral("指定轴向半轴"), base, QStringLiteral("c"))};
        script.apply = [](const Values& s, const PlaneFrame& plane, Values* p) {
            copyValue(s, p, QStringLiteral("base"));
            copyNumber(s, p, QStringLiteral("a"));
            copyNumber(s, p, QStringLiteral("b"));
            applyAxis(s, plane, p, QStringLiteral("c"), QStringLiteral("c"));
        };
        scripts.insert(QStringLiteral("ellipsoid"), script);
    }

    // —— 二维轮廓 ——
    {
        Script script;
        script.steps = {point(QStringLiteral("c1"), QStringLiteral("指定第一个角点")),
                        point(QStringLiteral("c2"), QStringLiteral("指定另一个角点"), QStringLiteral("c1"))};
        script.apply = [](const Values& s, const PlaneFrame& plane, Values* p) {
            applyCorners(s, plane, p, QStringLiteral("w"), QStringLiteral("h"));
            applyAxis(s, plane, p, QString(), QString());
        };
        scripts.insert(QStringLiteral("rect"), script);
        Script hollow = script;
        hollow.steps.push_back(number(QStringLiteral("t"), QStringLiteral("指定壁厚"), QStringLiteral("t")));
        hollow.apply = [](const Values& s, const PlaneFrame& plane, Values* p) {
            applyCorners(s, plane, p, QStringLiteral("w"), QStringLiteral("h"));
            copyNumber(s, p, QStringLiteral("t"));
            applyAxis(s, plane, p, QString(), QString());
        };
        scripts.insert(QStringLiteral("hollowrect"), hollow);
    }
    {
        Script script;
        script.steps = {point(base, QStringLiteral("指定圆心")),
                        distance(QStringLiteral("r"), QStringLiteral("指定半径"), base, QStringLiteral("r"))};
        script.apply = [](const Values& s, const PlaneFrame& plane, Values* p) {
            copyValue(s, p, QStringLiteral("base"));
            copyNumber(s, p, QStringLiteral("r"));
            applyAxis(s, plane, p, QString(), QString());
        };
        scripts.insert(QStringLiteral("circle"), script);
        scripts.insert(QStringLiteral("circlepath"), script);
    }
    {
        Script script;
        script.steps = {point(base, QStringLiteral("指定中心点")),
                        distance(QStringLiteral("a"), QStringLiteral("指定第一半轴"), base, QStringLiteral("a")),
                        distance(QStringLiteral("b"), QStringLiteral("指定第二半轴"), base, QStringLiteral("b"))};
        script.apply = [](const Values& s, const PlaneFrame& plane, Values* p) {
            copyValue(s, p, QStringLiteral("base"));
            copyNumber(s, p, QStringLiteral("a"));
            copyNumber(s, p, QStringLiteral("b"));
            applyAxis(s, plane, p, QString(), QString());
        };
        scripts.insert(QStringLiteral("ellipse"), script);
    }
    {
        Script script;
        script.steps = {integer(QStringLiteral("n"), QStringLiteral("输入侧面数"), QStringLiteral("n")),
                        point(base, QStringLiteral("指定正多边形的中心点")),
                        distance(QStringLiteral("r"), QStringLiteral("指定外接圆半径"), base, QStringLiteral("r"))};
        script.apply = [](const Values& s, const PlaneFrame& plane, Values* p) {
            copyValue(s, p, QStringLiteral("n"));
            copyValue(s, p, QStringLiteral("base"));
            copyNumber(s, p, QStringLiteral("r"));
            applyAxis(s, plane, p, QString(), QString());
        };
        scripts.insert(QStringLiteral("polygon"), script);
    }
    {
        Script script;
        script.steps = {point(base, QStringLiteral("指定圆心")),
                        distance(QStringLiteral("ro"), QStringLiteral("指定外半径"), base, QStringLiteral("ro")),
                        distance(QStringLiteral("ri"), QStringLiteral("指定内半径"), base, QStringLiteral("ri"))};
        script.apply = [](const Values& s, const PlaneFrame& plane, Values* p) {
            copyValue(s, p, QStringLiteral("base"));
            copyNumber(s, p, QStringLiteral("ro"));
            copyNumber(s, p, QStringLiteral("ri"));
            applyAxis(s, plane, p, QString(), QString());
        };
        scripts.insert(QStringLiteral("annulus"), script);
    }
    {
        Script script;
        script.steps = {point(base, QStringLiteral("指定截面中心点")),
                        number(QStringLiteral("d"), QStringLiteral("指定截面高"), QStringLiteral("d")),
                        number(QStringLiteral("b"), QStringLiteral("指定翼缘宽"), QStringLiteral("b")),
                        number(QStringLiteral("tw"), QStringLiteral("指定腹板厚"), QStringLiteral("tw")),
                        number(QStringLiteral("tf"), QStringLiteral("指定翼缘厚"), QStringLiteral("tf"))};
        script.apply = [](const Values& s, const PlaneFrame& plane, Values* p) {
            copyValue(s, p, QStringLiteral("base"));
            for (const QString& key : {QStringLiteral("d"), QStringLiteral("b"), QStringLiteral("tw"), QStringLiteral("tf")}) {
                copyNumber(s, p, key);
            }
            applyAxis(s, plane, p, QString(), QString());
        };
        scripts.insert(QStringLiteral("isection"), script);
    }
    {
        Script script;
        script.steps = {sequence(QStringLiteral("points"), QStringLiteral("指定下一点"), 3, {kUndoOption})};
        script.apply = [](const Values& s, const PlaneFrame&, Values* p) { copyValue(s, p, QStringLiteral("points")); };
        scripts.insert(QStringLiteral("pline"), script);
    }
    {
        // AutoCAD REGION：选择对象（可框选），回车把其中首尾相连的闭合环各变成一个面域。
        Script script;
        script.steps = {selectMany(QStringLiteral("paths"), QStringLiteral("选择对象"), kPathMask)};
        script.apply = [](const Values& s, const PlaneFrame&, Values* p) { copyValue(s, p, QStringLiteral("paths")); };
        scripts.insert(QStringLiteral("region"), script);
    }

    // —— 路径 ——
    {
        Script script;
        script.steps = {point(QStringLiteral("p1"), QStringLiteral("指定起点")),
                        point(QStringLiteral("p2"), QStringLiteral("指定终点"), QStringLiteral("p1"))};
        script.apply = [](const Values& s, const PlaneFrame&, Values* p) {
            copyValue(s, p, QStringLiteral("p1"));
            copyValue(s, p, QStringLiteral("p2"));
        };
        scripts.insert(QStringLiteral("line"), script);
    }
    {
        Script script;
        StepOption close = option(QStringLiteral("C"), QStringLiteral("闭合"), true);
        close.finish = true;
        script.steps = {sequence(QStringLiteral("points"), QStringLiteral("指定下一点"), 2, {close, kUndoOption})};
        script.apply = [](const Values& s, const PlaneFrame&, Values* p) {
            copyValue(s, p, QStringLiteral("points"));
            p->insert(QStringLiteral("closed"), s.value(QStringLiteral("closed"), false).toBool());
        };
        scripts.insert(QStringLiteral("polypath"), script);
        Script spline;
        spline.steps = {sequence(QStringLiteral("points"), QStringLiteral("指定样条通过点"), 2, {kUndoOption})};
        spline.apply = [](const Values& s, const PlaneFrame&, Values* p) { copyValue(s, p, QStringLiteral("points")); };
        scripts.insert(QStringLiteral("spline"), spline);
    }
    {
        Script script;
        script.steps = {point(QStringLiteral("p1"), QStringLiteral("指定圆弧起点")),
                        point(QStringLiteral("p2"), QStringLiteral("指定圆弧上第二点"), QStringLiteral("p1")),
                        point(QStringLiteral("p3"), QStringLiteral("指定圆弧端点"), QStringLiteral("p2"))};
        script.apply = [](const Values& s, const PlaneFrame&, Values* p) {
            copyValue(s, p, QStringLiteral("p1"));
            copyValue(s, p, QStringLiteral("p2"));
            copyValue(s, p, QStringLiteral("p3"));
        };
        scripts.insert(QStringLiteral("arc"), script);
    }
    {
        Script script;
        script.steps = {point(base, QStringLiteral("指定底面中心点")),
                        distance(QStringLiteral("r"), QStringLiteral("指定半径"), base, QStringLiteral("r")),
                        number(QStringLiteral("pitch"), QStringLiteral("指定螺距"), QStringLiteral("pitch")),
                        height(QStringLiteral("height"), QStringLiteral("指定螺旋高度"), base, QString())};
        script.apply = [](const Values& s, const PlaneFrame& plane, Values* p) {
            copyValue(s, p, QStringLiteral("base"));
            copyNumber(s, p, QStringLiteral("r"));
            copyNumber(s, p, QStringLiteral("pitch"));
            applyAxis(s, plane, p, QString(), QString());
            if (has(s, QStringLiteral("height"))) {
                const double value = num(s, QStringLiteral("height"));
                const double pitch = std::max(1.0e-9, std::abs(p->value(QStringLiteral("pitch")).toDouble()));
                p->insert(QStringLiteral("turns"), std::max(0.05, std::abs(value) / pitch));
                if (value < 0.0) {
                    p->insert(QStringLiteral("axis"), QVariant::fromValue(-plane.normal));
                }
            }
        };
        scripts.insert(QStringLiteral("helix"), script);
    }

    // —— 由轮廓生成 ——
    {
        Script script;
        Step heightStep = height(QStringLiteral("h"), QStringLiteral("指定拉伸高度"), QString(), QStringLiteral("h"));
        heightStep.profileAxis = true;
        // 方向(D)：两点给出拉伸方向与长度（AutoCAD EXTRUDE 的 Direction）。
        StepOption direction = option(QStringLiteral("D"), QStringLiteral("方向"), QVariant(), 1);
        direction.subStepCount = 2;
        direction.complete = [](const Values& s) {
            const double length = (pt(s, QStringLiteral("d2")) - pt(s, QStringLiteral("d1"))).length();
            return length > 1.0e-9 ? QVariant(length) : QVariant();
        };
        heightStep.options = {option(QStringLiteral("T"), QStringLiteral("倾斜角"), QVariant(), 0), direction};
        script.subSteps = {number(QStringLiteral("taper"), QStringLiteral("指定拉伸的倾斜角度"), QStringLiteral("taper")),
                           point(QStringLiteral("d1"), QStringLiteral("指定方向的起点")),
                           point(QStringLiteral("d2"), QStringLiteral("指定方向的端点"), QStringLiteral("d1"))};
        script.steps = {selectMany(QStringLiteral("profiles"), QStringLiteral("选择要拉伸的轮廓"), kProfileMask), heightStep};
        script.apply = [](const Values& s, const PlaneFrame&, Values* p) {
            copyValue(s, p, QStringLiteral("profiles"));
            copyNumber(s, p, QStringLiteral("h"));
            copyNumber(s, p, QStringLiteral("taper"));
            const QVector3D delta = pt(s, QStringLiteral("d2")) - pt(s, QStringLiteral("d1"));
            if (has(s, QStringLiteral("d1")) && has(s, QStringLiteral("d2")) && delta.lengthSquared() > 1.0e-18f) {
                p->insert(QStringLiteral("dirMode"), 1);
                p->insert(QStringLiteral("dir"), QVariant::fromValue(delta.normalized()));
                p->insert(QStringLiteral("h"), static_cast<double>(delta.length()));
            } else {
                p->insert(QStringLiteral("dirMode"), 0);
            }
        };
        scripts.insert(QStringLiteral("extrude"), script);
    }
    {
        // AutoCAD REVOLVE：轴起点 → 轴端点或 X/Y/Z → 旋转角度（可拖动，回车取 360°）。
        Script script;
        Step revolveAngle = angle(QStringLiteral("angle"), QStringLiteral("指定旋转角度"), QStringLiteral("axisPoint"),
                                  QStringLiteral("angle"));
        revolveAngle.frame = [](const Values& s, const PlaneFrame& plane, QVector3D* center, QVector3D* axis) {
            if (!has(s, QStringLiteral("axisPoint"))) {
                return false;
            }
            *center = pt(s, QStringLiteral("axisPoint"));
            *axis = sessionAxis(s, QStringLiteral("axisDir"), plane.normal);
            return true;
        };
        script.steps = {selectMany(QStringLiteral("profiles"), QStringLiteral("选择要旋转的轮廓"), kProfileMask),
                        point(QStringLiteral("axisPoint"), QStringLiteral("指定旋转轴起点")),
                        axisStep(QStringLiteral("axisDir"), QStringLiteral("指定旋转轴端点或轴向"), QStringLiteral("axisPoint"),
                                 QStringLiteral("axisDir")),
                        revolveAngle};
        script.apply = [](const Values& s, const PlaneFrame&, Values* p) {
            copyValue(s, p, QStringLiteral("profiles"));
            copyValue(s, p, QStringLiteral("axisPoint"));
            copyValue(s, p, QStringLiteral("axisDir"));
            copyNumber(s, p, QStringLiteral("angle"));
        };
        scripts.insert(QStringLiteral("revolve"), script);
    }
    {
        Script script;
        Step path = selectOne(QStringLiteral("path"), QStringLiteral("选择扫掠路径"), kPathMask);
        path.options = {toggle(QStringLiteral("A"), QStringLiteral("对齐"), QStringLiteral("align")),
                        toggle(QStringLiteral("F"), QStringLiteral("Frenet"), QStringLiteral("frenet"))};
        script.steps = {selectOne(QStringLiteral("profile"), QStringLiteral("选择要扫掠的轮廓"), kProfileMask), path};
        script.apply = [](const Values& s, const PlaneFrame&, Values* p) {
            copyValue(s, p, QStringLiteral("profile"));
            copyValue(s, p, QStringLiteral("path"));
            copyValue(s, p, QStringLiteral("align"));
            copyValue(s, p, QStringLiteral("frenet"));
        };
        scripts.insert(QStringLiteral("sweep"), script);
    }
    {
        Script script;
        Step sections = selectMany(QStringLiteral("profiles"), QStringLiteral("按放样次序选择横截面"), kProfileMask, 2);
        sections.options = {toggle(QStringLiteral("R"), QStringLiteral("直纹"), QStringLiteral("ruled"))};
        script.steps = {sections};
        script.apply = [](const Values& s, const PlaneFrame&, Values* p) {
            copyValue(s, p, QStringLiteral("profiles"));
            copyValue(s, p, QStringLiteral("ruled"));
        };
        scripts.insert(QStringLiteral("loft"), script);
    }

    // —— 布尔 ——
    // 实体与实体、共面的面域与面域之间运算（AutoCAD 的 UNION/SUBTRACT/INTERSECT 同样作用于面域）。
    for (const QString& key : {QStringLiteral("union"), QStringLiteral("intersect")}) {
        Script script;
        script.steps = {selectMany(QStringLiteral("solids"), QStringLiteral("选择实体或面域"), kSolidMask | kProfileMask, 2)};
        script.apply = [](const Values& s, const PlaneFrame&, Values* p) { copyValue(s, p, QStringLiteral("solids")); };
        scripts.insert(key, script);
    }
    {
        Script script;
        script.steps = {selectOne(QStringLiteral("base"), QStringLiteral("选择要从中减去的实体或面域"), kSolidMask | kProfileMask),
                        selectMany(QStringLiteral("tools"), QStringLiteral("选择要减去的实体或面域"), kSolidMask | kProfileMask)};
        script.apply = [](const Values& s, const PlaneFrame&, Values* p) {
            copyValue(s, p, QStringLiteral("base"));
            copyValue(s, p, QStringLiteral("tools"));
        };
        scripts.insert(QStringLiteral("subtract"), script);
    }

    // —— 修改 ——
    for (const QString& key : {QStringLiteral("move"), QStringLiteral("copy")}) {
        Script script;
        script.steps = {selectMany(QStringLiteral("objects"), QStringLiteral("选择对象"), kAnyMask),
                        point(QStringLiteral("from"), QStringLiteral("指定基点")),
                        point(QStringLiteral("to"), QStringLiteral("指定第二个点"), QStringLiteral("from"))};
        script.apply = [](const Values& s, const PlaneFrame&, Values* p) {
            copyValue(s, p, QStringLiteral("objects"));
            if (has(s, QStringLiteral("from")) && has(s, QStringLiteral("to"))) {
                p->insert(QStringLiteral("delta"), QVariant::fromValue(pt(s, QStringLiteral("to")) - pt(s, QStringLiteral("from"))));
            }
        };
        script.transforms = [](const Values& p) {
            QMatrix4x4 matrix;
            matrix.translate(p.value(QStringLiteral("delta")).value<QVector3D>());
            return std::vector<QMatrix4x4>{matrix};
        };
        script.selectionKey = QStringLiteral("objects");
        if (key == QStringLiteral("copy")) {
            script.repeatStep = QStringLiteral("to");
        }
        scripts.insert(key, script);
    }
    {
        // AutoCAD 3DROTATE/ROTATE3D：选择对象 → 基点 → 旋转轴（X/Y/Z、单击轴向指示线、轴上第二点，
        // 或“两点”另定一条轴线）→ 旋转角度（C 切换复制）。
        Script script;
        Step axis = axisStep(QStringLiteral("axisDir"), QStringLiteral("指定旋转轴"), QStringLiteral("point"), QStringLiteral("axis"));
        StepOption twoPoints = option(QStringLiteral("2"), QStringLiteral("两点"), QVariant(), 0);
        twoPoints.subStepCount = 2;
        twoPoints.complete = [](const Values& s) {
            const QVector3D direction = pt(s, QStringLiteral("a2")) - pt(s, QStringLiteral("a1"));
            return direction.lengthSquared() > 1.0e-18f ? QVariant::fromValue(direction) : QVariant();
        };
        axis.options.push_back(twoPoints);
        script.subSteps = {point(QStringLiteral("a1"), QStringLiteral("指定轴上第一点")),
                           point(QStringLiteral("a2"), QStringLiteral("指定轴上第二点"), QStringLiteral("a1"))};
        script.subSteps[0].defaultParam = QStringLiteral("point");
        Step rotateAngle = angle(QStringLiteral("angle"), QStringLiteral("指定旋转角度"), QStringLiteral("point"), QStringLiteral("angle"));
        rotateAngle.frame = [](const Values& s, const PlaneFrame& plane, QVector3D* center, QVector3D* direction) {
            if (!has(s, QStringLiteral("point"))) {
                return false;
            }
            *center = rotateCenter(s);
            *direction = sessionAxis(s, QStringLiteral("axisDir"), plane.normal);
            return true;
        };
        rotateAngle.options = {toggle(QStringLiteral("C"), QStringLiteral("复制"), QStringLiteral("copy"))};
        script.steps = {selectMany(QStringLiteral("objects"), QStringLiteral("选择对象"), kAnyMask),
                        point(QStringLiteral("point"), QStringLiteral("指定基点")), axis, rotateAngle};
        script.apply = [](const Values& s, const PlaneFrame& plane, Values* p) {
            copyValue(s, p, QStringLiteral("objects"));
            if (has(s, QStringLiteral("point"))) {
                p->insert(QStringLiteral("point"), QVariant::fromValue(rotateCenter(s)));
            }
            copyNumber(s, p, QStringLiteral("angle"));
            // 复制模式只在本次命令内有效（AutoCAD ROTATE 的 C 选项）。
            p->insert(QStringLiteral("copy"), s.value(QStringLiteral("copy"), false).toBool());
            p->insert(QStringLiteral("axis"), QVariant::fromValue(sessionAxis(s, QStringLiteral("axisDir"), plane.normal)));
        };
        script.transforms = [](const Values& p) {
            return std::vector<QMatrix4x4>{rotation(p.value(QStringLiteral("point")).value<QVector3D>(),
                                                    p.value(QStringLiteral("axis")).value<QVector3D>(),
                                                    p.value(QStringLiteral("angle")).toDouble())};
        };
        script.selectionKey = QStringLiteral("objects");
        scripts.insert(QStringLiteral("rotate"), script);
    }
    {
        Script script;
        script.steps = {selectMany(QStringLiteral("objects"), QStringLiteral("选择对象"), kAnyMask),
                        point(QStringLiteral("m1"), QStringLiteral("指定镜像线的第一点")),
                        point(QStringLiteral("m2"), QStringLiteral("指定镜像线的第二点"), QStringLiteral("m1")),
                        keyword(QStringLiteral("keep"), QStringLiteral("要删除源对象吗"), QStringLiteral("keep"),
                                {option(QStringLiteral("Y"), QStringLiteral("是"), false), option(QStringLiteral("N"), QStringLiteral("否"), true)})};
        script.apply = [](const Values& s, const PlaneFrame& plane, Values* p) {
            copyValue(s, p, QStringLiteral("objects"));
            copyValue(s, p, QStringLiteral("keep"));
            if (has(s, QStringLiteral("m1"))) {
                p->insert(QStringLiteral("point"), s.value(QStringLiteral("m1")));
            }
            if (has(s, QStringLiteral("m1")) && has(s, QStringLiteral("m2"))) {
                const QVector3D normal =
                    QVector3D::crossProduct(pt(s, QStringLiteral("m2")) - pt(s, QStringLiteral("m1")), plane.normal);
                if (normal.lengthSquared() > 1.0e-18f) {
                    p->insert(QStringLiteral("normal"), QVariant::fromValue(normal.normalized()));
                }
            }
        };
        script.transforms = [](const Values& p) {
            const QVector3D n = p.value(QStringLiteral("normal")).value<QVector3D>().normalized();
            QMatrix4x4 linear;
            for (int row = 0; row < 3; ++row) {
                for (int column = 0; column < 3; ++column) {
                    linear(row, column) = (row == column ? 1.0f : 0.0f) - 2.0f * n[row] * n[column];
                }
            }
            return std::vector<QMatrix4x4>{aboutPoint(p.value(QStringLiteral("point")).value<QVector3D>(), linear)};
        };
        script.selectionKey = QStringLiteral("objects");
        scripts.insert(QStringLiteral("mirror"), script);
    }
    {
        Script script;
        script.steps = {selectMany(QStringLiteral("objects"), QStringLiteral("选择对象"), kAnyMask),
                        point(QStringLiteral("point"), QStringLiteral("指定基点")),
                        distance(QStringLiteral("factor"), QStringLiteral("指定比例因子"), QStringLiteral("point"), QStringLiteral("factor"))};
        script.apply = [](const Values& s, const PlaneFrame&, Values* p) {
            copyValue(s, p, QStringLiteral("objects"));
            copyValue(s, p, QStringLiteral("point"));
            copyNumber(s, p, QStringLiteral("factor"));
        };
        script.transforms = [](const Values& p) {
            QMatrix4x4 linear;
            linear.scale(static_cast<float>(std::max(1.0e-6, p.value(QStringLiteral("factor")).toDouble())));
            return std::vector<QMatrix4x4>{aboutPoint(p.value(QStringLiteral("point")).value<QVector3D>(), linear)};
        };
        script.selectionKey = QStringLiteral("objects");
        scripts.insert(QStringLiteral("scale"), script);
    }
    {
        Script script;
        const auto rectangular = [](const Values& s) { return s.value(QStringLiteral("mode")).toInt() == 0; };
        const auto polar = [](const Values& s) { return s.value(QStringLiteral("mode")).toInt() == 1; };
        Step count = integer(QStringLiteral("count"), QStringLiteral("输入项目总数"), QStringLiteral("count"));
        count.options = {toggle(QStringLiteral("F"), QStringLiteral("合并实体"), QStringLiteral("fuse"))};
        Step from = point(QStringLiteral("from"), QStringLiteral("指定间距的起点"));
        from.when = rectangular;
        Step to = point(QStringLiteral("to"), QStringLiteral("指定间距的终点"), QStringLiteral("from"));
        to.when = rectangular;
        Step center = point(QStringLiteral("center"), QStringLiteral("指定阵列的中心点"));
        center.when = polar;
        Step fill = number(QStringLiteral("angle"), QStringLiteral("指定填充角度"), QStringLiteral("angle"));
        fill.when = polar;
        script.steps = {selectMany(QStringLiteral("objects"), QStringLiteral("选择对象"), kAnyMask),
                        keyword(QStringLiteral("mode"), QStringLiteral("输入阵列类型"), QStringLiteral("mode"),
                                {option(QStringLiteral("R"), QStringLiteral("矩形"), 0), option(QStringLiteral("P"), QStringLiteral("环形"), 1)}),
                        center, count, from, to, fill};
        script.apply = [](const Values& s, const PlaneFrame& plane, Values* p) {
            copyValue(s, p, QStringLiteral("objects"));
            copyValue(s, p, QStringLiteral("mode"));
            copyValue(s, p, QStringLiteral("count"));
            copyValue(s, p, QStringLiteral("fuse"));
            copyValue(s, p, QStringLiteral("center"));
            copyNumber(s, p, QStringLiteral("angle"));
            if (has(s, QStringLiteral("from")) && has(s, QStringLiteral("to"))) {
                p->insert(QStringLiteral("delta"), QVariant::fromValue(pt(s, QStringLiteral("to")) - pt(s, QStringLiteral("from"))));
            }
            p->insert(QStringLiteral("axis"), QVariant::fromValue(plane.normal));
        };
        script.transforms = [](const Values& p) {
            std::vector<QMatrix4x4> matrices;
            const int total = std::max(2, p.value(QStringLiteral("count")).toInt());
            const bool isPolar = p.value(QStringLiteral("mode")).toInt() == 1;
            const double step = polarStep(p.value(QStringLiteral("angle")).toDouble(), total);
            for (int k = 1; k < total; ++k) {
                if (isPolar) {
                    matrices.push_back(rotation(p.value(QStringLiteral("center")).value<QVector3D>(),
                                                p.value(QStringLiteral("axis")).value<QVector3D>(), step * k));
                } else {
                    QMatrix4x4 matrix;
                    matrix.translate(p.value(QStringLiteral("delta")).value<QVector3D>() * static_cast<float>(k));
                    matrices.push_back(matrix);
                }
            }
            return matrices;
        };
        script.selectionKey = QStringLiteral("objects");
        scripts.insert(QStringLiteral("array"), script);
    }
    {
        Script fillet;
        fillet.steps = {selectMany(QStringLiteral("solids"), QStringLiteral("选择实体"), kSolidMask),
                        number(QStringLiteral("r"), QStringLiteral("指定圆角半径"), QStringLiteral("r"))};
        fillet.apply = [](const Values& s, const PlaneFrame&, Values* p) {
            copyValue(s, p, QStringLiteral("solids"));
            copyNumber(s, p, QStringLiteral("r"));
        };
        scripts.insert(QStringLiteral("fillet"), fillet);
        Script chamfer;
        chamfer.steps = {selectMany(QStringLiteral("solids"), QStringLiteral("选择实体"), kSolidMask),
                         number(QStringLiteral("d"), QStringLiteral("指定倒角距离"), QStringLiteral("d"))};
        chamfer.apply = [](const Values& s, const PlaneFrame&, Values* p) {
            copyValue(s, p, QStringLiteral("solids"));
            copyNumber(s, p, QStringLiteral("d"));
        };
        scripts.insert(QStringLiteral("chamfer"), chamfer);
    }
    {
        Script script;
        script.steps = {selectOne(QStringLiteral("solid"), QStringLiteral("选择三维实体"), kSolidMask),
                        number(QStringLiteral("t"), QStringLiteral("输入抽壳偏移距离"), QStringLiteral("t")),
                        keyword(QStringLiteral("open"), QStringLiteral("删除面"), QStringLiteral("open"),
                                {option(QStringLiteral("N"), QStringLiteral("不开口"), 0), option(QStringLiteral("T"), QStringLiteral("顶面"), 1),
                                 option(QStringLiteral("B"), QStringLiteral("底面"), 2)})};
        script.apply = [](const Values& s, const PlaneFrame&, Values* p) {
            copyValue(s, p, QStringLiteral("solid"));
            copyNumber(s, p, QStringLiteral("t"));
            copyValue(s, p, QStringLiteral("open"));
        };
        scripts.insert(QStringLiteral("shell"), script);
    }
    {
        // AutoCAD SLICE：选择对象 → 指定切面的起点或 [平面对象(O)/曲面(S)/Z 轴(Z)/视图(V)/XY/YZ/ZX/三点(3)] <三点>
        // → （起点方式）平面上的第二个点：切面过两点且垂直于工作平面
        // → 在所需的侧面上指定点或 [保留两个侧面(B)] <保留两个侧面>。
        // 各选项的子步骤只记下自己的会话值，apply 按存在的键判断切面的定义方式。
        Script script;
        const auto planeOption = [](const QString& letter, const QString& label, int subStep, int count,
                                    std::function<bool(const Values&)> valid = {}) {
            StepOption result = option(letter, label, QVariant(), subStep);
            result.subStepCount = count;
            result.complete = [letter, valid](const Values& s) { return !valid || valid(s) ? QVariant(letter) : QVariant(); };
            return result;
        };
        Step start = point(QStringLiteral("s1"), QStringLiteral("指定切面的起点"));
        start.options = {
            planeOption(QStringLiteral("O"), QStringLiteral("平面对象"), 0, 1),
            planeOption(QStringLiteral("S"), QStringLiteral("曲面"), 1, 1),
            planeOption(QStringLiteral("Z"), QStringLiteral("Z 轴"), 2, 2,
                        [](const Values& s) { return (pt(s, QStringLiteral("z2")) - pt(s, QStringLiteral("z1"))).lengthSquared() > 1.0e-18f; }),
            planeOption(QStringLiteral("V"), QStringLiteral("视图"), 4, 1),
            planeOption(QStringLiteral("XY"), QStringLiteral("XY"), 5, 1),
            planeOption(QStringLiteral("YZ"), QStringLiteral("YZ"), 6, 1),
            planeOption(QStringLiteral("ZX"), QStringLiteral("ZX"), 7, 1),
            planeOption(QStringLiteral("3"), QStringLiteral("三点"), 8, 3, [](const Values& s) {
                const QVector3D t1 = pt(s, QStringLiteral("t1"));
                return QVector3D::crossProduct(pt(s, QStringLiteral("t2")) - t1, pt(s, QStringLiteral("t3")) - t1).lengthSquared() > 1.0e-18f;
            })};
        start.defaultOption = QStringLiteral("3");
        start.hint = QStringLiteral("单击切面起点（切面过两点、垂直于工作平面），或输入 O/S/Z/V/XY/YZ/ZX/3；回车 = 三点");
        Step viewPoint = point(QStringLiteral("vp"), QStringLiteral("指定当前视图平面上的点"));
        viewPoint.captureView = true;
        script.subSteps = {
            selectOne(QStringLiteral("planeObject"), QStringLiteral("选择用于定义剖切平面的轮廓或圆、圆弧、平面多段线"), kProfileMask | kPathMask),
            selectOne(QStringLiteral("surface"), QStringLiteral("选择剖切曲线（沿工作平面法向扫成剖切曲面）"), kPathMask),
            point(QStringLiteral("z1"), QStringLiteral("指定剖面上的点")),
            point(QStringLiteral("z2"), QStringLiteral("指定平面 Z 轴（法向）上的点"), QStringLiteral("z1")),
            viewPoint,
            point(QStringLiteral("xy"), QStringLiteral("指定 XY 平面上的点")),
            point(QStringLiteral("yz"), QStringLiteral("指定 YZ 平面上的点")),
            point(QStringLiteral("zx"), QStringLiteral("指定 ZX 平面上的点")),
            point(QStringLiteral("t1"), QStringLiteral("指定平面上的第一个点")),
            point(QStringLiteral("t2"), QStringLiteral("指定平面上的第二个点"), QStringLiteral("t1")),
            point(QStringLiteral("t3"), QStringLiteral("指定平面上的第三个点"), QStringLiteral("t2"))};
        Step second = point(QStringLiteral("s2"), QStringLiteral("指定平面上的第二个点"), QStringLiteral("s1"));
        second.when = [](const Values& s) { return s.value(QStringLiteral("s1")).typeId() == QMetaType::QVector3D; };
        Step side = point(QStringLiteral("side"), QStringLiteral("在所需的侧面上指定点"));
        side.options = {option(QStringLiteral("B"), QStringLiteral("保留两个侧面"), QStringLiteral("both"))};
        side.defaultOption = QStringLiteral("B");
        side.surfacePick = true;
        side.hint = QStringLiteral("单击要保留的部分（或其所在一侧的任意点）；B 或回车保留两侧");
        script.steps = {selectMany(QStringLiteral("solids"), QStringLiteral("选择要剖切的对象"), kSolidMask), start, second, side};
        script.apply = [](const Values& s, const PlaneFrame& plane, Values* p) {
            copyValue(s, p, QStringLiteral("solids"));
            int mode = 0;
            bool ready = false;
            const auto setPlane = [&](const QVector3D& origin, const QVector3D& normal) {
                if (normal.lengthSquared() > 1.0e-18f) {
                    p->insert(QStringLiteral("point"), QVariant::fromValue(origin));
                    p->insert(QStringLiteral("normal"), QVariant::fromValue(normal.normalized()));
                    ready = true;
                }
            };
            if (s.value(QStringLiteral("s1")).typeId() == QMetaType::QVector3D) {
                if (has(s, QStringLiteral("s2"))) {
                    setPlane(pt(s, QStringLiteral("s1")),
                             QVector3D::crossProduct(pt(s, QStringLiteral("s2")) - pt(s, QStringLiteral("s1")), plane.normal));
                }
            } else if (has(s, QStringLiteral("planeObject"))) {
                mode = 1;
                ready = true;
                copyValue(s, p, QStringLiteral("planeObject"));
            } else if (has(s, QStringLiteral("surface"))) {
                mode = 2;
                ready = true;
                copyValue(s, p, QStringLiteral("surface"));
                p->insert(QStringLiteral("dir"), QVariant::fromValue(plane.normal));
            } else if (has(s, QStringLiteral("z1")) && has(s, QStringLiteral("z2"))) {
                setPlane(pt(s, QStringLiteral("z1")), pt(s, QStringLiteral("z2")) - pt(s, QStringLiteral("z1")));
            } else if (has(s, QStringLiteral("vp"))) {
                setPlane(pt(s, QStringLiteral("vp")), sessionAxis(s, QStringLiteral("viewDir"), plane.normal));
            } else if (has(s, QStringLiteral("xy"))) {
                setPlane(pt(s, QStringLiteral("xy")), QVector3D(0.0f, 0.0f, 1.0f));
            } else if (has(s, QStringLiteral("yz"))) {
                setPlane(pt(s, QStringLiteral("yz")), QVector3D(1.0f, 0.0f, 0.0f));
            } else if (has(s, QStringLiteral("zx"))) {
                setPlane(pt(s, QStringLiteral("zx")), QVector3D(0.0f, 1.0f, 0.0f));
            } else if (has(s, QStringLiteral("t1")) && has(s, QStringLiteral("t2")) && has(s, QStringLiteral("t3"))) {
                const QVector3D t1 = pt(s, QStringLiteral("t1"));
                setPlane(t1, QVector3D::crossProduct(pt(s, QStringLiteral("t2")) - t1, pt(s, QStringLiteral("t3")) - t1));
            }
            p->insert(QStringLiteral("planeMode"), mode);
            p->insert(QStringLiteral("planeReady"), ready);
            // 侧面上的点：保留该点所在一侧（keep = 3）；B = 两侧都保留。
            const QVariant sideValue = s.value(QStringLiteral("side"));
            if (sideValue.typeId() == QMetaType::QVector3D) {
                p->insert(QStringLiteral("keep"), 3);
                p->insert(QStringLiteral("sidePoint"), sideValue);
            } else if (sideValue.isValid()) {
                p->insert(QStringLiteral("keep"), 2);
            }
        };
        scripts.insert(QStringLiteral("slice"), script);
    }
    {
        // AutoCAD TRIM：当前设置：投影=UCS，边=不延伸，模式=快速
        // （标准模式先）选择剪切边 <全部选择> → 选择要修剪的对象（单击要剪掉的那一段，可连续修剪，回车结束）
        // [剪切边(T)/栏选(F)/窗交(C)/模式(O)/投影(P)/边延伸(E)/删除(R)/放弃(U)]。
        // 快速模式以全部路径与轮廓边界为剪切边；拖框直接按窗交（从右向左）/窗口修剪。
        Script script;
        const auto standardMode = [](const Values& s) { return s.value(QStringLiteral("mode")).toInt() == 1; };
        Step cutters = selectMany(QStringLiteral("cutters"), QStringLiteral("选择剪切边 <全部选择>"), kPathMask | kProfileMask, 0);
        Step standardCutters = cutters;
        standardCutters.when = standardMode;
        Step target;
        target.key = QStringLiteral("pick");
        target.kind = StepKind::PickObject;
        target.prompt = QStringLiteral("选择要修剪的对象");
        target.objectMask = kPathMask;
        target.hint = QStringLiteral("单击要剪掉的那一段（可连续修剪）；拖框 = 窗交/窗口修剪；回车结束");
        // 选项链完成后把请求交给本步：{fence}、{corners}、{erase}。
        const auto request = [](const QString& key, const QString& sessionKey) {
            return [key, sessionKey](const Values& s) {
                return s.contains(sessionKey) ? QVariant(QVariantMap{{key, s.value(sessionKey)}}) : QVariant();
            };
        };
        StepOption edges = option(QStringLiteral("T"), QStringLiteral("剪切边"), QVariant(), 0);
        edges.setKey = QStringLiteral("mode");  // AutoCAD：快速模式下选剪切边即切到标准模式
        edges.setValue = 1;
        StepOption fence = option(QStringLiteral("F"), QStringLiteral("栏选"), QVariant(), 4);
        fence.complete = request(QStringLiteral("fence"), QStringLiteral("fence"));
        StepOption crossing = option(QStringLiteral("C"), QStringLiteral("窗交"), QVariant(), 5);
        crossing.subStepCount = 2;
        crossing.complete = [](const Values& s) {
            if (!has(s, QStringLiteral("c1")) || !has(s, QStringLiteral("c2"))) {
                return QVariant();
            }
            return QVariant(QVariantMap{
                {QStringLiteral("corners"), QVariant::fromValue(QList<QVector3D>{pt(s, QStringLiteral("c1")), pt(s, QStringLiteral("c2"))})}});
        };
        StepOption mode = option(QStringLiteral("O"), QStringLiteral("模式"), QVariant(), 1);
        mode.subStepCount = 2;
        StepOption erase = option(QStringLiteral("R"), QStringLiteral("删除"), QVariant(), 7);
        erase.complete = request(QStringLiteral("erase"), QStringLiteral("eraseObjects"));
        target.options = {edges,
                          fence,
                          crossing,
                          mode,
                          option(QStringLiteral("P"), QStringLiteral("投影"), QVariant(), 3),
                          toggle(QStringLiteral("E"), QStringLiteral("边延伸"), QStringLiteral("extend")),
                          erase,
                          option(QStringLiteral("U"), QStringLiteral("放弃"), QStringLiteral("undo"))};
        script.subSteps = {
            cutters,
            keyword(QStringLiteral("mode"), QStringLiteral("输入修剪模式选项"), QStringLiteral("mode"),
                    {option(QStringLiteral("Q"), QStringLiteral("快速"), 0), option(QStringLiteral("S"), QStringLiteral("标准"), 1)}),
            standardCutters,
            keyword(QStringLiteral("projection"), QStringLiteral("输入投影选项"), QStringLiteral("projection"),
                    {option(QStringLiteral("N"), QStringLiteral("无"), 0), option(QStringLiteral("U"), QStringLiteral("UCS"), 1),
                     option(QStringLiteral("V"), QStringLiteral("视图"), 2)}),
            sequence(QStringLiteral("fence"), QStringLiteral("指定栏选点"), 2, {kUndoOption}),
            point(QStringLiteral("c1"), QStringLiteral("指定第一个角点")),
            point(QStringLiteral("c2"), QStringLiteral("指定对角点"), QStringLiteral("c1")),
            selectMany(QStringLiteral("eraseObjects"), QStringLiteral("选择要删除的对象"), kAnyMask)};
        script.steps = {standardCutters, target};
        script.repeatStep = QStringLiteral("pick");
        script.sessionParams = {QStringLiteral("mode"), QStringLiteral("projection"), QStringLiteral("extend")};
        script.apply = [](const Values& s, const PlaneFrame& plane, Values* p) {
            for (const QString& key : {QStringLiteral("mode"), QStringLiteral("projection"), QStringLiteral("extend"), QStringLiteral("cutters"),
                                       QStringLiteral("viewDir")}) {
                copyValue(s, p, key);
            }
            copyValue(s, p, QStringLiteral("pick"), QStringLiteral("target"));
            p->insert(QStringLiteral("workNormal"), QVariant::fromValue(plane.normal));
        };
        script.banner = [](const Values& p) {
            const int projection = p.value(QStringLiteral("projection"), 1).toInt();
            return QCoreApplication::translate("CGCS", "当前设置：投影=%1，边=%2，模式=%3")
                .arg(projection == 0 ? QStringLiteral("无") : projection == 2 ? QStringLiteral("视图") : QStringLiteral("UCS"),
                     p.value(QStringLiteral("extend")).toBool() ? QStringLiteral("延伸") : QStringLiteral("不延伸"),
                     p.value(QStringLiteral("mode")).toInt() == 1 ? QStringLiteral("标准") : QStringLiteral("快速"));
        };
        scripts.insert(QStringLiteral("trim"), script);
    }
    {
        Script script;
        script.steps = {selectMany(QStringLiteral("objects"), QStringLiteral("选择要删除的对象"), kAnyMask)};
        script.apply = [](const Values& s, const PlaneFrame&, Values* p) { copyValue(s, p, QStringLiteral("objects")); };
        scripts.insert(QStringLiteral("erase"), script);
    }

    // 新建形体的命令可在实体平面上画（动态工作平面）。
    for (const char* key : {"box", "wedge", "cylinder", "cone", "sphere", "torus", "pyramid", "tube", "ellipsoid", "rect",
                            "hollowrect", "circle", "circlepath", "ellipse", "polygon", "annulus", "isection", "pline", "line",
                            "polypath", "spline", "arc", "helix"}) {
        const auto it = scripts.find(QString::fromLatin1(key));
        if (it != scripts.end()) {
            it->dynamicPlane = true;
        }
    }
    return scripts;
}

} // namespace

void placementAxes(const QVector3D& axis, QVector3D* u, QVector3D* v) {
    const QVector3D z(0.0f, 0.0f, 1.0f);
    const QVector3D n = axis.lengthSquared() > 1.0e-18f ? axis.normalized() : z;
    QQuaternion rotation;
    if (QVector3D::dotProduct(z, n) < -0.999999f) {
        rotation = QQuaternion::fromAxisAndAngle(QVector3D(1.0f, 0.0f, 0.0f), 180.0f);
    } else {
        rotation = QQuaternion::rotationTo(z, n);
    }
    *u = rotation.rotatedVector(QVector3D(1.0f, 0.0f, 0.0f));
    *v = rotation.rotatedVector(QVector3D(0.0f, 1.0f, 0.0f));
}

void angleBasis(const QVector3D& axis, const PlaneFrame& plane, QVector3D* u, QVector3D* v) {
    const QVector3D n = axis.lengthSquared() > 1.0e-18f ? axis.normalized() : plane.normal;
    for (const QVector3D& candidate : {plane.u, QVector3D(1.0f, 0.0f, 0.0f), QVector3D(0.0f, 1.0f, 0.0f), QVector3D(0.0f, 0.0f, 1.0f)}) {
        const QVector3D projected = candidate - n * QVector3D::dotProduct(candidate, n);
        if (projected.lengthSquared() > 0.01f) {
            *u = projected.normalized();
            *v = QVector3D::crossProduct(n, *u);
            return;
        }
    }
    placementAxes(n, u, v);
}

QString axisName(const QVector3D& axis) {
    if (axis.lengthSquared() <= 1.0e-18f) {
        return QString();
    }
    const QVector3D n = axis.normalized();
    static const char* names[3] = {"X", "Y", "Z"};
    for (int index = 0; index < 3; ++index) {
        if (std::abs(n[index]) > 0.99999f) {
            return QCoreApplication::translate("CGCS", "%1%2 轴").arg(n[index] < 0.0f ? QStringLiteral("-") : QString(), QLatin1String(names[index]));
        }
    }
    return QString();
}

PlaneFrame planeFrame(int planeIndex, double elevation) {
    PlaneFrame frame;
    const float e = static_cast<float>(elevation);
    switch (planeIndex) {
    case 1:
        frame.normal = QVector3D(0.0f, -1.0f, 0.0f);
        frame.origin = QVector3D(0.0f, e, 0.0f);
        break;
    case 2:
        frame.normal = QVector3D(1.0f, 0.0f, 0.0f);
        frame.origin = QVector3D(e, 0.0f, 0.0f);
        break;
    default:
        frame.normal = QVector3D(0.0f, 0.0f, 1.0f);
        frame.origin = QVector3D(0.0f, 0.0f, e);
        break;
    }
    placementAxes(frame.normal, &frame.u, &frame.v);
    return frame;
}

PlaneFrame facePlaneFrame(const QVector3D& pointOnFace, const QVector3D& normal, const std::vector<QVector3D>& lineDirections) {
    PlaneFrame frame;
    frame.normal = normal.lengthSquared() > 1.0e-18f ? normal.normalized() : QVector3D(0.0f, 0.0f, 1.0f);
    placementAxes(frame.normal, &frame.u, &frame.v);
    float best = -1.0f;
    QVector3D bestU;
    for (const QVector3D& line : lineDirections) {
        QVector3D projected = line - frame.normal * QVector3D::dotProduct(line, frame.normal);
        if (projected.lengthSquared() < 1.0e-12f) {
            continue;
        }
        projected.normalize();
        const float alignment = QVector3D::dotProduct(projected, frame.u);
        if (std::abs(alignment) > best) {
            best = std::abs(alignment);
            bestU = alignment < 0.0f ? -projected : projected;
        }
    }
    // 与默认方向一致（坐标轴对齐的面）时保留默认方向本身，免得浮点差异让形体参数多出 xdir。
    if (best >= 0.0f && best < 0.99999f) {
        frame.u = bestU;
        frame.v = QVector3D::crossProduct(frame.normal, frame.u).normalized();
    }
    frame.origin = frame.normal * QVector3D::dotProduct(pointOnFace, frame.normal);
    return frame;
}

const Script* scriptFor(const QString& commandKey) {
    static const QHash<QString, Script> scripts = buildScripts();
    const auto it = scripts.constFind(commandKey);
    return it == scripts.constEnd() ? nullptr : &it.value();
}

} // namespace gt::modelling::interaction
