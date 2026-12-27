#include "MainWindow.h"

#include "ai/AiToolHelpers.h"
#include "ai/tools/AiViewportRendering.h"
#include "analysis/ForceDisplacement.h"
#include "postprocessing/PlaybackCurve.h"

#include <QComboBox>
#include <QDir>
#include <QFile>
#include <QSaveFile>
#include <QScopeGuard>
#include <QSlider>
#include <QTemporaryDir>
#include <QTimer>

#include <QAction>
#include <QJsonArray>
#include <QJsonObject>
#include <QMenu>
#include <QSet>
#include <QSettings>
#include <QToolButton>
#include <QVector3D>

#include <Eigen/Eigenvalues>

#include <QRectF>

#include <algorithm>
#include <array>
#include <cmath>
#include <exception>
#include <functional>
#include <utility>
#include <vector>

namespace renderTools = gt::ai::renderingTools;

namespace {

int intFromJsonValue(const QJsonValue& value) {
    if (value.isDouble()) {
        return value.toInt();
    }
    if (value.isString()) {
        bool ok = false;
        const int id = value.toString().trimmed().toInt(&ok);
        return ok ? id : 0;
    }
    return 0;
}

QVector<int> intQVectorFromJsonArray(const QJsonArray& array) {
    QVector<int> values;
    QSet<int> seen;
    for (const QJsonValue& value : array) {
        const int id = intFromJsonValue(value);
        if (id > 0 && !seen.contains(id)) {
            seen.insert(id);
            values.push_back(id);
        }
    }
    return values;
}

template <typename Container>
QJsonArray intArrayJson(const Container& values) {
    QJsonArray array;
    for (int value : values) {
        array.push_back(value);
    }
    return array;
}

QJsonArray vector3Json(const QVector3D& value) {
    QJsonArray array;
    array.push_back(value.x());
    array.push_back(value.y());
    array.push_back(value.z());
    return array;
}

QJsonArray roundedVector3Json(const QVector3D& value, int decimals) {
    const double scale = std::pow(10.0, decimals);
    QJsonArray array;
    array.push_back(std::round(value.x() * scale) / scale);
    array.push_back(std::round(value.y() * scale) / scale);
    array.push_back(std::round(value.z() * scale) / scale);
    return array;
}

QJsonObject annotationStatsJson(const SceneViewportWidget::AiAnnotationLayoutStats& stats) {
    QJsonObject object;
    object.insert(QStringLiteral("total"), stats.total);
    object.insert(QStringLiteral("shown"), stats.placed);
    object.insert(QStringLiteral("hiddenCrowded"), stats.hiddenCrowded);
    object.insert(QStringLiteral("offscreen"), stats.offscreen);
    object.insert(QStringLiteral("missingTarget"), stats.missingTarget);
    return object;
}

// 命名屏幕区域 → 安全区归一化矩形（x 向右、y 向下）。
bool namedScreenRegion(const QString& name, QRectF* region) {
    const QString key = name.trimmed().toLower();
    if (key.isEmpty() || key == QStringLiteral("all")) *region = QRectF(0.0, 0.0, 1.0, 1.0);
    else if (key == QStringLiteral("left")) *region = QRectF(0.0, 0.0, 0.4, 1.0);
    else if (key == QStringLiteral("right")) *region = QRectF(0.6, 0.0, 0.4, 1.0);
    else if (key == QStringLiteral("top")) *region = QRectF(0.0, 0.0, 1.0, 0.4);
    else if (key == QStringLiteral("bottom")) *region = QRectF(0.0, 0.6, 1.0, 0.4);
    else if (key == QStringLiteral("center")) *region = QRectF(0.25, 0.25, 0.5, 0.5);
    else if (key == QStringLiteral("upperleft")) *region = QRectF(0.0, 0.0, 0.5, 0.5);
    else if (key == QStringLiteral("upperright")) *region = QRectF(0.5, 0.0, 0.5, 0.5);
    else if (key == QStringLiteral("lowerleft")) *region = QRectF(0.0, 0.5, 0.5, 0.5);
    else if (key == QStringLiteral("lowerright")) *region = QRectF(0.5, 0.5, 0.5, 0.5);
    else return false;
    return true;
}

QString displayColorText(const QColor& color) {
    return color.name(QColor::HexRgb).toUpper();
}

// "#RRGGBB" or a colour name such as "white"; invalid when it is neither.
QColor displayColorFromJson(const QJsonValue& value) {
    const QString text = value.toString().trimmed();
    return text.isEmpty() ? QColor() : QColor(text);
}

// The display style as the parameters of view.display_settings spell it, so
// what the tool returns can be sent back unchanged.
QJsonObject displayStyleJson(const SceneViewportWidget::DisplayStyle& style) {
    const auto memberColor = [](bool useDefault, const QColor& color) {
        return useDefault ? QStringLiteral("default") : displayColorText(color);
    };
    return QJsonObject{
        {QStringLiteral("background"), style.backgroundMode == SceneViewportWidget::BackgroundMode::SolidColor
                                           ? QStringLiteral("solid") : QStringLiteral("gradient")},
        {QStringLiteral("backgroundColor"), displayColorText(style.backgroundColor)},
        {QStringLiteral("cableColor"), memberColor(style.useDefaultCableColor, style.cableColor)},
        {QStringLiteral("cableWidth"), style.cableWidth},
        {QStringLiteral("rodColor"), memberColor(style.useDefaultRodColor, style.rodColor)},
        {QStringLiteral("rodWidth"), style.rodWidth},
        {QStringLiteral("beamColor"), memberColor(style.useDefaultBeamColor, style.beamColor)},
        {QStringLiteral("beamWidth"), style.beamWidth},
        {QStringLiteral("rigidColor"), memberColor(style.useDefaultRigidColor, style.rigidColor)},
        {QStringLiteral("rigidOpacityPercent"), std::round(std::clamp(style.rigidOpacity, 0.0, 1.0) * 1000.0) / 10.0},
        {QStringLiteral("membraneOpacityPercent"), style.membraneOpacity ? qRound(*style.membraneOpacity * 100.) : -1},
        {QStringLiteral("nodeSizeMode"), style.adaptiveNodeSize ? QStringLiteral("adaptive") : QStringLiteral("fixed")},
        {QStringLiteral("nodeSize"), style.nodeSize}};
}

} // namespace

QJsonObject MainWindow::aiViewDescriptionJson() const {
    QJsonObject data;
    if (viewport_ == nullptr) {
        return data;
    }
    const SceneViewportWidget::ViewDescription view = viewport_->describeView();
    QJsonObject camera;
    camera.insert(QStringLiteral("view"), gt::ai::viewDirectionText(view.yawDeg, view.pitchDeg));
    camera.insert(QStringLiteral("viewDirection"), roundedVector3Json(view.viewDirection, 3));
    camera.insert(QStringLiteral("screenRight"), roundedVector3Json(view.screenRight, 3));
    camera.insert(QStringLiteral("screenUp"), roundedVector3Json(view.screenUp, 3));
    camera.insert(QStringLiteral("yawDeg"), std::round(view.yawDeg * 10.0) / 10.0);
    camera.insert(QStringLiteral("pitchDeg"), std::round(view.pitchDeg * 10.0) / 10.0);
    camera.insert(QStringLiteral("zoomScale"), std::round(view.zoomScale * 1000.0) / 1000.0);
    data.insert(QStringLiteral("camera"), camera);
    data.insert(QStringLiteral("renderMode"), renderTools::modeName(viewport_->renderSettings().mode));
    data.insert(QStringLiteral("hasGeometry"), view.hasGeometry);
    if (view.hasGeometry) {
        data.insert(QStringLiteral("modelBounds"),
                    QJsonObject{{QStringLiteral("min"), roundedVector3Json(view.modelMin, 3)},
                                {QStringLiteral("max"), roundedVector3Json(view.modelMax, 3)}});
        if (view.hasVisibleBounds) {
            data.insert(QStringLiteral("visibleBounds"),
                        QJsonObject{{QStringLiteral("min"), roundedVector3Json(view.visibleMin, 3)},
                                    {QStringLiteral("max"), roundedVector3Json(view.visibleMax, 3)}});
        }
        data.insert(QStringLiteral("visible"),
                    QJsonObject{{QStringLiteral("subnodes"), view.visibleSubnodes},
                                {QStringLiteral("totalSubnodes"), view.totalSubnodes},
                                {QStringLiteral("lineElements"), view.visibleElements},
                                {QStringLiteral("totalLineElements"), view.totalElements},
                                {QStringLiteral("beamElements"), view.visibleBeams},
                                {QStringLiteral("totalBeamElements"), view.totalBeams}});
    }
    QJsonObject display;
    display.insert(QStringLiteral("spotlight"), view.spotlight);
    display.insert(QStringLiteral("selectionOnly"), view.selectionOnly);
    display.insert(QStringLiteral("gallery"), view.gallery);
    if (view.elementScalar || view.nodalScalar) {
        display.insert(QStringLiteral("resultField"),
                       QJsonObject{{QStringLiteral("label"), view.nodalScalar ? view.nodalScalarLabel : view.elementScalarLabel},
                                   {QStringLiteral("on"), view.nodalScalar ? QStringLiteral("nodes") : QStringLiteral("elements")},
                                   {QStringLiteral("min"), view.scalarMin},
                                   {QStringLiteral("max"), view.scalarMax}});
    }
    data.insert(QStringLiteral("display"), display);
    data.insert(QStringLiteral("aiDecorations"),
                QJsonObject{{QStringLiteral("colorGroups"), view.aiHighlights},
                            {QStringLiteral("legendEntries"), view.aiLegendEntries},
                            {QStringLiteral("annotations"), annotationStatsJson(view.annotations)}});
    return data;
}

QString MainWindow::aiViewContextText() const {
    if (viewport_ == nullptr) {
        return QString();
    }
    const SceneViewportWidget::ViewDescription view = viewport_->describeView();
    if (!view.hasGeometry) {
        return QStringLiteral("- 绘图区视图: 无模型几何");
    }
    const auto axisText = [](const QVector3D& v) {
        const std::array<QString, 3> names = {QStringLiteral("X"), QStringLiteral("Y"), QStringLiteral("Z")};
        const std::array<float, 3> c = {v.x(), v.y(), v.z()};
        for (int i = 0; i < 3; ++i) {
            if (std::abs(c[static_cast<std::size_t>(i)]) > 0.97f) {
                return (c[static_cast<std::size_t>(i)] > 0.0f ? QStringLiteral("+") : QStringLiteral("-"))
                       + names[static_cast<std::size_t>(i)];
            }
        }
        return QStringLiteral("(%1,%2,%3)").arg(v.x(), 0, 'f', 2).arg(v.y(), 0, 'f', 2).arg(v.z(), 0, 'f', 2);
    };
    const auto boundsText = [](const QVector3D& minPoint, const QVector3D& maxPoint) {
        return QStringLiteral("x∈[%1,%2] y∈[%3,%4] z∈[%5,%6] m")
            .arg(minPoint.x(), 0, 'f', 2).arg(maxPoint.x(), 0, 'f', 2)
            .arg(minPoint.y(), 0, 'f', 2).arg(maxPoint.y(), 0, 'f', 2)
            .arg(minPoint.z(), 0, 'f', 2).arg(maxPoint.z(), 0, 'f', 2);
    };
    QStringList lines;
    lines << QStringLiteral("- 绘图区视图: %1；屏幕右≈%2，屏幕上≈%3")
                 .arg(gt::ai::viewDirectionText(view.yawDeg, view.pitchDeg), axisText(view.screenRight), axisText(view.screenUp));
    QString visible = view.hasVisibleBounds
                          ? QStringLiteral("- 视野内: %1；可见子节点 %2/%3、线单元 %4/%5、梁 %6/%7")
                                .arg(boundsText(view.visibleMin, view.visibleMax))
                                .arg(view.visibleSubnodes).arg(view.totalSubnodes)
                                .arg(view.visibleElements).arg(view.totalElements)
                                .arg(view.visibleBeams).arg(view.totalBeams)
                          : QStringLiteral("- 视野内: 没有可见节点（模型可能在视野外）");
    if (view.hasVisibleBounds && view.visibleSubnodes < view.totalSubnodes) {
        visible += QStringLiteral("（全模型 %1）").arg(boundsText(view.modelMin, view.modelMax));
    }
    lines << visible;
    QStringList display;
    if (view.elementScalar || view.nodalScalar) {
        display << QStringLiteral("结果云图「%1」范围 %2 ~ %3")
                       .arg(view.nodalScalar ? view.nodalScalarLabel : view.elementScalarLabel)
                       .arg(view.scalarMin, 0, 'g', 4)
                       .arg(view.scalarMax, 0, 'g', 4);
    }
    {
        // Only what differs from the usual picture: something the user asks
        // about may simply be switched off.
        const SceneViewportWidget::DisplayOptions options = viewport_->displayOptions();
        QStringList hidden;
        if (!options.showNodes) hidden << QStringLiteral("节点");
        if (!options.showLoads) hidden << QStringLiteral("荷载");
        else if (!options.visibleLoadGroupIds.isEmpty()) hidden << QStringLiteral("部分荷载组");
        if (!options.showConstraints) hidden << QStringLiteral("约束");
        if (!options.showMembranes) hidden << QStringLiteral("膜");
        if (!options.showGround) hidden << QStringLiteral("地面");
        if (!hidden.isEmpty()) display << QStringLiteral("已关闭显示：%1").arg(hidden.join(QStringLiteral("、")));
        QStringList shown;
        if (options.showIds) shown << QStringLiteral("编号");
        if (options.showValues) shown << QStringLiteral("数值");
        if (options.showSelfWeightLoads) shown << QStringLiteral("自重荷载");
        if (options.showReference) shown << QStringLiteral("参考模型");
        if (options.showActualSections) shown << QStringLiteral("实际截面 3D");
        if (!shown.isEmpty()) display << QStringLiteral("已打开显示：%1").arg(shown.join(QStringLiteral("、")));
    }
    if (view.spotlight) display << QStringLiteral("聚光灯显示中");
    if (view.selectionOnly) display << QStringLiteral("仅显示选择");
    if (view.gallery) display << QStringLiteral("多格视图");
    if (view.aiHighlights || view.aiLegendEntries > 0) display << QStringLiteral("AI 颜色高亮/图例显示中");
    if (view.annotations.total > 0) {
        display << QStringLiteral("AI 标注 %1 个（显示 %2，拥挤隐藏 %3，视野外 %4）")
                       .arg(view.annotations.total)
                       .arg(view.annotations.placed)
                       .arg(view.annotations.hiddenCrowded)
                       .arg(view.annotations.offscreen);
    }
    if (!display.isEmpty()) {
        lines << QStringLiteral("- 显示状态: %1").arg(display.join(QStringLiteral("；")));
    }
    return lines.join(QLatin1Char('\n'));
}

void MainWindow::registerAiViewTools() {
#include "ai/tools/AiViewportRendering.inl"

    aiToolRegistry_.registerTool(
        {QStringLiteral("view.fit"), QStringLiteral("把模型适配到绘图区视野中。"), gt::ai::toolSchema(R"JSON({"type":"object","properties":{}})JSON")},
        [this](const QJsonObject&) {
            if (viewport_ == nullptr) {
                return gt::ai::ToolResult{false, QStringLiteral("绘图区不可用。"), {}};
            }
            if (!aiAllowCameraControl_) {
                return gt::ai::ToolResult{true, QStringLiteral("用户已锁定视角，跳过自动适配。"), {}};
            }
            viewport_->fitView();
            return gt::ai::ToolResult{true, QStringLiteral("绘图区视野已适配。"), {}};
        });

    aiToolRegistry_.registerTool(
        {QStringLiteral("view.describe"),
         QStringLiteral("读取用户此刻在绘图区看到的内容：视角与视线方向、屏幕右/上对应的模型方向、视野内模型范围、可见对象数量、显示中的结果云图、AI 高亮/标注状态（含拥挤隐藏数）。"
                        "给 region 时再返回该屏幕区域内的可见对象 id 及屏幕位置 x,y（0~1，x 向右、y 向下），按 x 从左到右排序，"
                        "用于理解“左边那几根”“上面那排节点”“中间这块”等说法。region: all, left, right, top, bottom, center, upperLeft, upperRight, lowerLeft, lowerRight，或 rect=[x0,y0,x1,y1]。"),
         gt::ai::toolSchema(R"JSON({"properties":{"region":{"type":"string","enum":["all","left","right","top","bottom","center","upperLeft","upperRight","lowerLeft","lowerRight"]},"rect":{"type":"array","items":{"type":"number"},"description":"[x0,y0,x1,y1]，0~1，优先于 region"},"kinds":{"type":"array","items":{"type":"string","enum":["ownerNode","lineElement","beamElement"]}},"limit":{"type":"integer","description":"默认 60，最多 500"}},"type":"object"})JSON")},
        [this](const QJsonObject& parameters) {
            if (viewport_ == nullptr) {
                return gt::ai::ToolResult{false, QStringLiteral("绘图区不可用。"), {}};
            }
            QJsonObject data = aiViewDescriptionJson();
            const QJsonArray rectArray = parameters.value(QStringLiteral("rect")).toArray();
            const bool wantsItems = !rectArray.isEmpty() || parameters.contains(QStringLiteral("region"))
                                    || parameters.contains(QStringLiteral("kinds"));
            if (wantsItems) {
                QRectF region;
                if (rectArray.size() == 4) {
                    const double x0 = std::clamp(rectArray.at(0).toDouble(), 0.0, 1.0);
                    const double y0 = std::clamp(rectArray.at(1).toDouble(), 0.0, 1.0);
                    const double x1 = std::clamp(rectArray.at(2).toDouble(), 0.0, 1.0);
                    const double y1 = std::clamp(rectArray.at(3).toDouble(), 0.0, 1.0);
                    region = QRectF(QPointF(std::min(x0, x1), std::min(y0, y1)), QPointF(std::max(x0, x1), std::max(y0, y1)));
                } else if (!rectArray.isEmpty()) {
                    return gt::ai::ToolResult{false, QStringLiteral("rect 必须是 [x0,y0,x1,y1] 四个 0~1 的数。"), {}};
                } else if (!namedScreenRegion(parameters.value(QStringLiteral("region")).toString(), &region)) {
                    return gt::ai::ToolResult{false,
                                              QStringLiteral("region 无效，只允许 all, left, right, top, bottom, center, upperLeft, upperRight, lowerLeft, lowerRight。"),
                                              {}};
                }
                QStringList kinds;
                for (const QJsonValue& value : parameters.value(QStringLiteral("kinds")).toArray()) {
                    kinds << value.toString().trimmed();
                }
                const int limit = std::clamp(parameters.value(QStringLiteral("limit")).toInt(60), 1, 500);
                int total = 0;
                const QVector<SceneViewportWidget::VisibleItem> items =
                    viewport_->visibleItemsInRegion(region, kinds, limit, &total);
                QJsonArray itemArray;
                for (const SceneViewportWidget::VisibleItem& item : items) {
                    itemArray.push_back(QJsonObject{{QStringLiteral("kind"), item.kind},
                                                    {QStringLiteral("id"), item.id},
                                                    {QStringLiteral("x"), std::round(item.normalizedPosition.x() * 1000.0) / 1000.0},
                                                    {QStringLiteral("y"), std::round(item.normalizedPosition.y() * 1000.0) / 1000.0}});
                }
                data.insert(QStringLiteral("region"),
                            QJsonArray{region.left(), region.top(), region.right(), region.bottom()});
                data.insert(QStringLiteral("items"), itemArray);
                data.insert(QStringLiteral("itemsTotal"), total);
                data.insert(QStringLiteral("truncated"), total > items.size());
            }
            return gt::ai::ToolResult{true, QStringLiteral("已读取当前视图。"), data};
        });

    aiToolRegistry_.registerTool(
        {QStringLiteral("view.focus_items"),
         QStringLiteral("把绘图区相机平滑聚焦到指定对象或视角方向（direction/viewDir/fillRatio/animate）。"),
         gt::ai::toolSchema(R"JSON({"properties":{"ownerNodeIds":{"type":"array","items":{"type":"integer"}},"subnodeIds":{"type":"array","items":{"type":"integer"}},"lineElementIds":{"type":"array","items":{"type":"integer"},"description":"线单元（含膜）"},"beamElementIds":{"type":"array","items":{"type":"integer"}},"direction":{"type":"string","enum":["iso","top","bottom","front","back","left","right","normal","along"]},"viewDir":{"type":"array","items":{"type":"number"},"description":"[dx,dy,dz] 视线方向（优先于 direction）"},"fillRatio":{"type":"number","description":"0.1~0.9"},"animate":{"type":"boolean"}},"type":"object"})JSON")},
        [this](const QJsonObject& parameters) {
            if (viewport_ == nullptr) {
                return gt::ai::ToolResult{false, QStringLiteral("绘图区不可用。"), {}};
            }
            if (!aiAllowCameraControl_) {
                return gt::ai::ToolResult{true, QStringLiteral("用户已锁定视角，跳过自动聚焦。"), {}};
            }
            const gt::model::GuiModel* currentModel = activeSceneModel();
            if (currentModel == nullptr) {
                return gt::ai::ToolResult{false, QStringLiteral("当前没有激活的场景模型。"), {}};
            }
            QVector<QVector3D> points;
            QVector<QVector3D> axisPoints;
            int axisTargetCount = 0;
            QJsonArray missing;
            const auto appendMissing = [&missing](const QString& kind, int id) {
                QJsonObject item;
                item.insert(QStringLiteral("kind"), kind);
                item.insert(QStringLiteral("id"), id);
                missing.push_back(item);
            };
            const auto subnodePoint = [&](int subnodeId, QVector3D* out) {
                const gt::model::Subnode* subnode = currentModel->findSubnode(subnodeId);
                if (subnode == nullptr) {
                    return false;
                }
                *out = subnode->localCoord;
                return true;
            };
            bool anyTargetGiven = false;
            for (const QJsonValue& value : parameters.value(QStringLiteral("subnodeIds")).toArray()) {
                const int id = intFromJsonValue(value);
                if (id <= 0) {
                    continue;
                }
                anyTargetGiven = true;
                QVector3D point;
                if (subnodePoint(id, &point)) {
                    points.push_back(point);
                } else {
                    appendMissing(QStringLiteral("subnode"), id);
                }
            }
            for (const QJsonValue& value : parameters.value(QStringLiteral("ownerNodeIds")).toArray()) {
                const int id = intFromJsonValue(value);
                if (id <= 0) {
                    continue;
                }
                anyTargetGiven = true;
                const gt::model::GeneralizedNode* node = currentModel->findGeneralizedNode(id);
                if (node == nullptr) {
                    appendMissing(QStringLiteral("ownerNode"), id);
                    continue;
                }
                for (const gt::model::Subnode& subnode : node->subnodes) {
                    points.push_back(subnode.localCoord);
                }
            }
            for (const QJsonValue& value : parameters.value(QStringLiteral("lineElementIds")).toArray()) {
                const int id = intFromJsonValue(value);
                if (id <= 0) {
                    continue;
                }
                anyTargetGiven = true;
                const gt::model::Element* element = currentModel->findElement(id);
                if (element == nullptr) {
                    appendMissing(QStringLiteral("lineElement"), id);
                    continue;
                }
                QVector3D first;
                QVector3D last;
                bool hasFirst = false;
                for (int subnodeId : element->subnodeIds) {
                    QVector3D point;
                    if (subnodePoint(subnodeId, &point)) {
                        points.push_back(point);
                        if (!hasFirst) {
                            first = point;
                            hasFirst = true;
                        }
                        last = point;
                    }
                }
                if (hasFirst) {
                    ++axisTargetCount;
                    axisPoints = {first, last};
                }
            }
            for (const QJsonValue& value : parameters.value(QStringLiteral("beamElementIds")).toArray()) {
                const int id = intFromJsonValue(value);
                if (id <= 0) {
                    continue;
                }
                anyTargetGiven = true;
                const gt::model::BeamElement* beam = currentModel->findBeamElement(id);
                QVector3D a;
                QVector3D b;
                if (beam == nullptr || !subnodePoint(beam->startSubnodeId, &a) || !subnodePoint(beam->endSubnodeId, &b)) {
                    appendMissing(QStringLiteral("beamElement"), id);
                    continue;
                }
                points.push_back(a);
                points.push_back(b);
                ++axisTargetCount;
                axisPoints = {a, b};
            }
            if (points.isEmpty() && anyTargetGiven) {
                QJsonObject data;
                data.insert(QStringLiteral("missing"), missing);
                return gt::ai::ToolResult{false, QStringLiteral("没有找到可聚焦的有效对象。"), data};
            }

            const QString direction = parameters.value(QStringLiteral("direction")).toString().trimmed().toLower();
            const QJsonArray viewDirArray = parameters.value(QStringLiteral("viewDir")).toArray();
            const bool wholeModel = points.isEmpty();
            if (wholeModel) {
                if (direction.isEmpty() && viewDirArray.isEmpty()) {
                    return gt::ai::ToolResult{false,
                                              QStringLiteral("没有给出要聚焦的对象，也没有给出 direction/viewDir；只想适配全图请用 view.fit。"),
                                              {}};
                }
                if (direction == QStringLiteral("normal") || direction == QStringLiteral("along")) {
                    return gt::ai::ToolResult{false, QStringLiteral("direction=%1 需要给出目标对象。").arg(direction), {}};
                }
                for (const gt::model::GeneralizedNode& node : currentModel->generalizedNodes()) {
                    for (const gt::model::Subnode& subnode : node.subnodes) {
                        points.push_back(subnode.localCoord);
                    }
                    // A solid can extend well beyond its mechanical attachment
                    // points, for example at the two ends of a tensioning screw.
                    for (const auto& vertex : node.meshVertices) points.push_back(vertex);
                }
                if (points.isEmpty()) {
                    return gt::ai::ToolResult{false, QStringLiteral("当前模型没有节点。"), {}};
                }
            }

            const SceneViewportWidget::CameraState camera = viewport_->cameraState();
            const QVector3D currentDirection = SceneViewportWidget::viewDirectionForAngles(camera.yawDeg, camera.pitchDeg);
            bool hasViewAngles = false;
            float yawDeg = camera.yawDeg;
            float pitchDeg = camera.pitchDeg;
            const auto useDirection = [&](QVector3D viewDirection, bool alignWithCurrent) {
                if (alignWithCurrent && QVector3D::dotProduct(viewDirection, currentDirection) < 0.0f) {
                    viewDirection = -viewDirection;
                }
                SceneViewportWidget::viewAnglesForDirection(viewDirection, &yawDeg, &pitchDeg);
                hasViewAngles = true;
            };
            if (viewDirArray.size() == 3) {
                const QVector3D viewDirection(static_cast<float>(viewDirArray.at(0).toDouble()),
                                              static_cast<float>(viewDirArray.at(1).toDouble()),
                                              static_cast<float>(viewDirArray.at(2).toDouble()));
                if (viewDirection.lengthSquared() < 1.0e-12f) {
                    return gt::ai::ToolResult{false, QStringLiteral("viewDir 不能是零向量。"), {}};
                }
                useDirection(viewDirection, false);
            } else if (!viewDirArray.isEmpty()) {
                return gt::ai::ToolResult{false, QStringLiteral("viewDir 必须是 [dx,dy,dz] 三个数。"), {}};
            } else if (!direction.isEmpty()) {
                hasViewAngles = true;
                if (direction == QStringLiteral("iso") || direction == QStringLiteral("isometric")) {
                    yawDeg = 34.0f;
                    pitchDeg = 24.0f;
                } else if (direction == QStringLiteral("top")) {
                    yawDeg = 0.0f;
                    pitchDeg = 89.0f;
                } else if (direction == QStringLiteral("bottom")) {
                    yawDeg = 0.0f;
                    pitchDeg = -89.0f;
                } else if (direction == QStringLiteral("front")) {
                    yawDeg = 0.0f;
                    pitchDeg = 0.0f;
                } else if (direction == QStringLiteral("back")) {
                    yawDeg = 180.0f;
                    pitchDeg = 0.0f;
                } else if (direction == QStringLiteral("right")) {
                    yawDeg = 90.0f;
                    pitchDeg = 0.0f;
                } else if (direction == QStringLiteral("left")) {
                    yawDeg = -90.0f;
                    pitchDeg = 0.0f;
                } else if (direction == QStringLiteral("along")) {
                    if (axisTargetCount != 1 || axisPoints.size() != 2
                        || (axisPoints[1] - axisPoints[0]).lengthSquared() < 1.0e-12f) {
                        return gt::ai::ToolResult{false,
                                                  QStringLiteral("direction=along 需要且只能给一根有长度的线单元或梁单元。"),
                                                  {}};
                    }
                    useDirection(axisPoints[1] - axisPoints[0], true);
                } else if (direction == QStringLiteral("normal")) {
                    QVector3D centroid(0.0f, 0.0f, 0.0f);
                    for (const QVector3D& point : points) {
                        centroid += point;
                    }
                    centroid /= static_cast<float>(points.size());
                    Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
                    for (const QVector3D& point : points) {
                        const Eigen::Vector3d d(point.x() - centroid.x(), point.y() - centroid.y(), point.z() - centroid.z());
                        covariance += d * d.transpose();
                    }
                    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(covariance);
                    const Eigen::Vector3d eigenvalues = solver.eigenvalues();
                    // 至少要有两个方向展开（不共线）才有确定的平面法向。
                    if (points.size() < 3 || !(eigenvalues(1) > 1.0e-9 * std::max(1.0, eigenvalues(2)))) {
                        return gt::ai::ToolResult{false,
                                                  QStringLiteral("direction=normal 需要至少 3 个不共线的点；单根构件请用 direction=along 或给 viewDir。"),
                                                  {}};
                    }
                    const Eigen::Vector3d normal = solver.eigenvectors().col(0);
                    QVector3D viewDirection(static_cast<float>(normal.x()), static_cast<float>(normal.y()), static_cast<float>(normal.z()));
                    // 法向有两个朝向：接近水平面的从上往下看，其余取与当前视线同向的一侧。
                    if (std::abs(viewDirection.z()) > 0.7f) {
                        if (viewDirection.z() > 0.0f) {
                            viewDirection = -viewDirection;
                        }
                        useDirection(viewDirection, false);
                    } else {
                        useDirection(viewDirection, true);
                    }
                } else {
                    return gt::ai::ToolResult{false,
                                              QStringLiteral("direction 无效，只允许 iso、top、bottom、front、back、left、right、normal、along。"),
                                              {}};
                }
            }
            const double defaultFill = wholeModel ? 0.85 : 0.55;
            const double fillRatio = std::clamp(parameters.contains(QStringLiteral("fillRatio"))
                                                    ? parameters.value(QStringLiteral("fillRatio")).toDouble(defaultFill)
                                                    : defaultFill,
                                                0.1, 0.95);
            const bool animate = parameters.value(QStringLiteral("animate")).toBool(true);
            viewport_->focusOnModelPoints(points, fillRatio, animate ? 400 : 0, hasViewAngles, yawDeg, pitchDeg);
            QJsonObject data;
            data.insert(QStringLiteral("focusedPointCount"), wholeModel ? 0 : points.size());
            data.insert(QStringLiteral("wholeModel"), wholeModel);
            data.insert(QStringLiteral("yawDeg"), yawDeg);
            data.insert(QStringLiteral("pitchDeg"), pitchDeg);
            data.insert(QStringLiteral("viewDirection"), vector3Json(SceneViewportWidget::viewDirectionForAngles(yawDeg, pitchDeg)));
            data.insert(QStringLiteral("view"), gt::ai::viewDirectionText(yawDeg, pitchDeg));
            if (!missing.isEmpty()) {
                data.insert(QStringLiteral("missing"), missing);
            }
            return gt::ai::ToolResult{true,
                                      wholeModel ? QStringLiteral("已切换视角并适配整个模型。")
                                                 : QStringLiteral("相机已聚焦到目标对象。"),
                                      data};
        });

    aiToolRegistry_.registerTool(
        {QStringLiteral("view.clear_highlights"), QStringLiteral("清除 AI 在绘图区设置的高亮、颜色组、预览标记、预览标签和图例。"), gt::ai::toolSchema(R"JSON({"type":"object","properties":{}})JSON")},
        [this](const QJsonObject&) {
            if (viewport_ == nullptr) {
                return gt::ai::ToolResult{false, QStringLiteral("绘图区不可用。"), {}};
            }
            viewport_->setGroupPreviewStyle(SceneViewportWidget::GroupPreviewStyle{});
            viewport_->setConstraintPreview({}, {});
            viewport_->setPreviewTexts({});
            viewport_->clearAiAnnotations();
            viewport_->clearAiLegend();
            viewport_->setAiSpotlight(false);
            viewport_->setHighlightedOwnerIds({});
            viewport_->flashHighlightedOwnerIds({}, 40);
            viewport_->flashHighlightedElementIds({}, 40);
            viewport_->flashHighlightedBeamElementIds({}, 40);
            viewport_->flashHighlightedElementSegment(0, 0, 40);
            viewport_->setDisplaySelection({}, {}, {}, {}, {}, {}, {}, {}, {}, {});
            viewport_->update();
            return gt::ai::ToolResult{true, QStringLiteral("高亮已清除。"), {}};
        });

    aiToolRegistry_.registerTool(
        {QStringLiteral("view.highlight_groups"),
         QStringLiteral("按命名颜色组高亮绘图区对象。颜色只能使用 red, orange, yellow, green, blue, cyan, purple, gray。参数: groups [{label,color,ownerNodeIds,subnodeIds,lineElementIds,beamElementIds,pointLoadIds,lineLoadIds,surfaceLoadIds,constraintIds,superElementIds}]，可选 fitView。"),
         gt::ai::toolSchema(R"JSON({"required":["groups"],"properties":{"groups":{"type":"array","items":{"type":"object","required":["color"],"properties":{"label":{"type":"string","description":"图例文字"},"color":{"type":"string","enum":["red","orange","yellow","green","blue","cyan","purple","gray"]},"ownerNodeIds":{"type":"array","items":{"type":"integer"}},"subnodeIds":{"type":"array","items":{"type":"integer"}},"lineElementIds":{"type":"array","items":{"type":"integer"}},"beamElementIds":{"type":"array","items":{"type":"integer"}},"pointLoadIds":{"type":"array","items":{"type":"integer"}},"lineLoadIds":{"type":"array","items":{"type":"integer"}},"surfaceLoadIds":{"type":"array","items":{"type":"integer"}},"inflationLoadIds":{"type":"array","items":{"type":"integer"}},"constraintIds":{"type":"array","items":{"type":"integer"}},"superElementIds":{"type":"array","items":{"type":"integer"}}}}},"fitView":{"type":"boolean"}},"type":"object"})JSON")},
        [this](const QJsonObject& parameters) {
            if (viewport_ == nullptr) {
                return gt::ai::ToolResult{false, QStringLiteral("绘图区不可用。"), {}};
            }
            const gt::model::GuiModel* currentModel = activeSceneModel();
            if (currentModel == nullptr) {
                return gt::ai::ToolResult{false, QStringLiteral("当前没有激活的场景模型。"), {}};
            }
            const QJsonArray groups = parameters.value(QStringLiteral("groups")).toArray();
            if (groups.empty()) {
                QJsonObject data;
                data.insert(QStringLiteral("allowedColors"), gt::ai::highlightColorNamesJson());
                return gt::ai::ToolResult{false, QStringLiteral("groups 必须是非空数组。"), data};
            }

            SceneViewportWidget::GroupPreviewStyle previewStyle;
            QVector<SceneViewportWidget::PreviewMarker> markers;
            QVector<SceneViewportWidget::PreviewSegment> segments;
            QVector<SceneViewportWidget::PreviewText> texts;
            QVector<SceneViewportWidget::AiLegendEntry> legendEntries;
            QVector<int> ownerIds;
            QVector<int> subnodeIds;
            QVector<int> lineElementIds;
            QVector<int> beamElementIds;
            QVector<int> pointLoadIds;
            QVector<int> lineLoadIds;
            QVector<int> surfaceLoadIds;
            QVector<int> inflationLoadIds;
            QVector<int> constraintIds;
            QVector<int> superElementIds;
            QJsonArray missing;

            auto appendMissing = [&missing](const QString& kind, int id) {
                QJsonObject item;
                item.insert(QStringLiteral("kind"), kind);
                item.insert(QStringLiteral("id"), id);
                missing.push_back(item);
            };
            auto addSubnodeWithColor = [&](int subnodeId, const QColor& color) {
                if (subnodeId <= 0) {
                    return;
                }
                gt::ai::appendUniqueInt(subnodeIds, subnodeId);
                previewStyle.subnodeColors[subnodeId] = color;
                gt::ai::appendUniqueMarker(markers, SceneViewportWidget::PreviewMarker{subnodeId, QString(), color});
                const int ownerId = currentModel->ownerNodeIdForSubnode(subnodeId);
                if (ownerId > 0) {
                    gt::ai::appendUniqueInt(ownerIds, ownerId);
                }
            };
            auto addOwnerWithColor = [&](int ownerId, const QColor& color) {
                const gt::model::GeneralizedNode* node = currentModel->findGeneralizedNode(ownerId);
                if (node == nullptr) {
                    appendMissing(QStringLiteral("ownerNode"), ownerId);
                    return;
                }
                gt::ai::appendUniqueInt(ownerIds, ownerId);
                previewStyle.ownerColors[ownerId] = color;
                for (int subnodeId : currentModel->interactiveSubnodeIdsForOwner(ownerId)) {
                    addSubnodeWithColor(subnodeId, color);
                }
            };
            auto addLineElementWithColor = [&](int elementId, const QColor& color) {
                const gt::model::Element* element = currentModel->findElement(elementId);
                if (element == nullptr) {
                    appendMissing(QStringLiteral("lineElement"), elementId);
                    return;
                }
                gt::ai::appendUniqueInt(lineElementIds, elementId);
                previewStyle.elementColors[elementId] = color;
                for (int subnodeId : element->subnodeIds) {
                    addSubnodeWithColor(subnodeId, color);
                }
                for (std::size_t idx = 1; idx < element->subnodeIds.size(); ++idx) {
                    gt::ai::appendUniqueSegment(segments,
                                        SceneViewportWidget::PreviewSegment{
                                            element->subnodeIds[idx - 1],
                                            element->subnodeIds[idx],
                                            color,
                                            Qt::SolidLine
                                        });
                }
            };
            auto addBeamElementWithColor = [&](int beamId, const QColor& color) {
                const gt::model::BeamElement* beam = currentModel->findBeamElement(beamId);
                if (beam == nullptr) {
                    appendMissing(QStringLiteral("beamElement"), beamId);
                    return;
                }
                gt::ai::appendUniqueInt(beamElementIds, beamId);
                previewStyle.beamColors[beamId] = color;
                addSubnodeWithColor(beam->startSubnodeId, color);
                addSubnodeWithColor(beam->endSubnodeId, color);
                gt::ai::appendUniqueSegment(segments,
                                    SceneViewportWidget::PreviewSegment{
                                        beam->startSubnodeId,
                                        beam->endSubnodeId,
                                        color,
                                        Qt::SolidLine
                                    });
            };
            auto addLabel = [&](const QString& label,
                                const QColor& color,
                                const QVector<int>& groupOwnerIds,
                                const QVector<int>& groupSubnodeIds,
                                const QVector<int>& groupLineIds,
                                const QVector<int>& groupBeamIds) {
                if (label.trimmed().isEmpty()) {
                    return;
                }
                if (!groupLineIds.isEmpty()) {
                    gt::ai::appendUniqueText(texts, SceneViewportWidget::PreviewText{gt::ai::elementCenter(*currentModel, groupLineIds.front()), label, color, groupLineIds.front()});
                    return;
                }
                if (!groupBeamIds.isEmpty()) {
                    const gt::model::BeamElement* beam = currentModel->findBeamElement(groupBeamIds.front());
                    const gt::model::Subnode* a = beam != nullptr ? currentModel->findSubnode(beam->startSubnodeId) : nullptr;
                    const gt::model::Subnode* b = beam != nullptr ? currentModel->findSubnode(beam->endSubnodeId) : nullptr;
                    if (a != nullptr && b != nullptr) {
                        gt::ai::appendUniqueText(texts, SceneViewportWidget::PreviewText{0.5f * (a->localCoord + b->localCoord), label, color, groupBeamIds.front()});
                        return;
                    }
                }
                if (!groupOwnerIds.isEmpty()) {
                    gt::ai::appendUniqueText(texts, SceneViewportWidget::PreviewText{gt::ai::generalizedNodeCenter(*currentModel, groupOwnerIds.front()), label, color});
                    return;
                }
                if (!groupSubnodeIds.isEmpty()) {
                    if (const gt::model::Subnode* subnode = currentModel->findSubnode(groupSubnodeIds.front())) {
                        gt::ai::appendUniqueText(texts, SceneViewportWidget::PreviewText{subnode->localCoord, label, color});
                    }
                }
            };

            for (const QJsonValue& value : groups) {
                if (!value.isObject()) {
                    QJsonObject data;
                    data.insert(QStringLiteral("allowedColors"), gt::ai::highlightColorNamesJson());
                    return gt::ai::ToolResult{false, QStringLiteral("groups 中每一项都必须是对象。"), data};
                }
                const QJsonObject group = value.toObject();
                bool colorOk = false;
                const QColor color = gt::ai::highlightColor(group.value(QStringLiteral("color")).toString(), &colorOk);
                if (!colorOk) {
                    QJsonObject data;
                    data.insert(QStringLiteral("allowedColors"), gt::ai::highlightColorNamesJson());
                    data.insert(QStringLiteral("invalidColor"), group.value(QStringLiteral("color")).toString());
                    return gt::ai::ToolResult{false, QStringLiteral("高亮颜色无效。"), data};
                }
                const QString label = group.value(QStringLiteral("label")).toString();
                if (!label.trimmed().isEmpty()) {
                    legendEntries.push_back({label.trimmed(), color});
                }
                const QVector<int> groupOwnerIds = intQVectorFromJsonArray(group.value(QStringLiteral("ownerNodeIds")).toArray());
                const QVector<int> groupSubnodeIds = intQVectorFromJsonArray(group.value(QStringLiteral("subnodeIds")).toArray());
                const QVector<int> groupLineIds = intQVectorFromJsonArray(group.value(QStringLiteral("lineElementIds")).toArray());
                const QVector<int> groupBeamIds = intQVectorFromJsonArray(group.value(QStringLiteral("beamElementIds")).toArray());
                const QVector<int> groupPointLoadIds = intQVectorFromJsonArray(group.value(QStringLiteral("pointLoadIds")).toArray());
                const QVector<int> groupLineLoadIds = intQVectorFromJsonArray(group.value(QStringLiteral("lineLoadIds")).toArray());
                const QVector<int> groupSurfaceLoadIds = intQVectorFromJsonArray(group.value(QStringLiteral("surfaceLoadIds")).toArray());
                const QVector<int> groupInflationLoadIds = intQVectorFromJsonArray(group.value(QStringLiteral("inflationLoadIds")).toArray());
                const QVector<int> groupConstraintIds = intQVectorFromJsonArray(group.value(QStringLiteral("constraintIds")).toArray());
                const QVector<int> groupSuperElementIds = intQVectorFromJsonArray(group.value(QStringLiteral("superElementIds")).toArray());

                for (int ownerId : groupOwnerIds) {
                    addOwnerWithColor(ownerId, color);
                }
                for (int subnodeId : groupSubnodeIds) {
                    if (currentModel->findSubnode(subnodeId) == nullptr) {
                        appendMissing(QStringLiteral("subnode"), subnodeId);
                    } else {
                        addSubnodeWithColor(subnodeId, color);
                    }
                }
                for (int elementId : groupLineIds) {
                    addLineElementWithColor(elementId, color);
                }
                for (int beamId : groupBeamIds) {
                    addBeamElementWithColor(beamId, color);
                }
                for (int loadId : groupPointLoadIds) {
                    const gt::model::PointLoad* load = currentModel->findLoad(loadId);
                    if (load == nullptr) {
                        appendMissing(QStringLiteral("pointLoad"), loadId);
                        continue;
                    }
                    gt::ai::appendUniqueInt(pointLoadIds, loadId);
                    addSubnodeWithColor(load->targetSubnodeId, color);
                }
                for (int loadId : groupLineLoadIds) {
                    const gt::model::LineLoad* load = currentModel->findLineLoad(loadId);
                    if (load == nullptr) {
                        appendMissing(QStringLiteral("lineLoad"), loadId);
                        continue;
                    }
                    gt::ai::appendUniqueInt(lineLoadIds, loadId);
                    if (load->targetKind == gt::model::LineLoadTargetKind::BeamElement) {
                        addBeamElementWithColor(load->targetElementId, color);
                    } else {
                        addLineElementWithColor(load->targetElementId, color);
                    }
                }
                for (int loadId : groupSurfaceLoadIds) {
                    const gt::model::SurfaceLoad* load = currentModel->findSurfaceLoad(loadId);
                    if (load == nullptr) {
                        appendMissing(QStringLiteral("surfaceLoad"), loadId);
                        continue;
                    }
                    gt::ai::appendUniqueInt(surfaceLoadIds, loadId);
                    const std::vector<int>& ids = load->projectedHullSubnodeIds.empty()
                                                      ? load->targetSubnodeIds
                                                      : load->projectedHullSubnodeIds;
                    for (int subnodeId : ids) {
                        addSubnodeWithColor(subnodeId, color);
                    }
                }
                for (int loadId : groupInflationLoadIds) {
                    const gt::model::InflationLoad* load = currentModel->findInflationLoad(loadId);
                    if (load == nullptr) {
                        appendMissing(QStringLiteral("inflationLoad"), loadId);
                        continue;
                    }
                    gt::ai::appendUniqueInt(inflationLoadIds, loadId);
                    for (int elementId : load->targetMembraneElementIds) {
                        addLineElementWithColor(elementId, color);
                    }
                }
                for (int constraintId : groupConstraintIds) {
                    const gt::model::Constraint* constraint = currentModel->findConstraint(constraintId);
                    if (constraint == nullptr) {
                        appendMissing(QStringLiteral("constraint"), constraintId);
                        continue;
                    }
                    gt::ai::appendUniqueInt(constraintIds, constraintId);
                    for (int subnodeId : constraint->subnodeIds) {
                        addSubnodeWithColor(subnodeId, color);
                    }
                }
                for (int superElementId : groupSuperElementIds) {
                    const gt::model::SuperElement* superElement = currentModel->findSuperElement(superElementId);
                    if (superElement == nullptr) {
                        appendMissing(QStringLiteral("superElement"), superElementId);
                        continue;
                    }
                    gt::ai::appendUniqueInt(superElementIds, superElementId);
                    for (int subnodeId : superElement->subnodeIds) {
                        addSubnodeWithColor(subnodeId, color);
                    }
                }
                addLabel(label, color, groupOwnerIds, groupSubnodeIds, groupLineIds, groupBeamIds);
            }

            if (ownerIds.isEmpty()
                && subnodeIds.isEmpty()
                && lineElementIds.isEmpty()
                && beamElementIds.isEmpty()
                && pointLoadIds.isEmpty()
                && lineLoadIds.isEmpty()
                && surfaceLoadIds.isEmpty()
                && inflationLoadIds.isEmpty()
                && constraintIds.isEmpty()
                && superElementIds.isEmpty()) {
                QJsonObject data;
                data.insert(QStringLiteral("missing"), missing);
                return gt::ai::ToolResult{false, QStringLiteral("没有找到可高亮的有效对象。"), data};
            }

            viewport_->setGroupPreviewStyle(previewStyle);
            viewport_->setConstraintPreview(markers, segments);
            viewport_->setPreviewTexts(texts);
            // 多组带标签时在视口角落显示颜色图例，替换上一次的旧图例。
            viewport_->setAiLegend(legendEntries);
            viewport_->setDisplaySelection(ownerIds,
                                           lineElementIds,
                                           subnodeIds,
                                           constraintIds,
                                           superElementIds,
                                           beamElementIds,
                                           pointLoadIds,
                                           lineLoadIds,
                                           surfaceLoadIds,
                                           inflationLoadIds);
            if (parameters.value(QStringLiteral("fitView")).toBool(false)) {
                viewport_->fitView();
            }
            viewport_->update();

            QJsonObject data;
            data.insert(QStringLiteral("allowedColors"), gt::ai::highlightColorNamesJson());
            data.insert(QStringLiteral("ownerNodeIds"), intArrayJson(ownerIds));
            data.insert(QStringLiteral("subnodeIds"), intArrayJson(subnodeIds));
            data.insert(QStringLiteral("lineElementIds"), intArrayJson(lineElementIds));
            data.insert(QStringLiteral("beamElementIds"), intArrayJson(beamElementIds));
            data.insert(QStringLiteral("pointLoadIds"), intArrayJson(pointLoadIds));
            data.insert(QStringLiteral("lineLoadIds"), intArrayJson(lineLoadIds));
            data.insert(QStringLiteral("surfaceLoadIds"), intArrayJson(surfaceLoadIds));
            data.insert(QStringLiteral("inflationLoadIds"), intArrayJson(inflationLoadIds));
            data.insert(QStringLiteral("constraintIds"), intArrayJson(constraintIds));
            data.insert(QStringLiteral("superElementIds"), intArrayJson(superElementIds));
            if (!missing.isEmpty()) {
                data.insert(QStringLiteral("missing"), missing);
            }
            return gt::ai::ToolResult{true, QStringLiteral("颜色组高亮已应用。"), data};
        });

    aiToolRegistry_.registerTool(
        {QStringLiteral("view.highlight_items"),
         QStringLiteral("按明确 id 高亮绘图区对象。参数: ownerNodeIds, subnodeIds, lineElementIds, beamElementIds, pointLoadIds, lineLoadIds, surfaceLoadIds, inflationLoadIds, constraintIds, superElementIds；可选 blink=true 让目标闪烁提醒用户注意。"),
         gt::ai::toolSchema(R"JSON({"properties":{"ownerNodeIds":{"type":"array","items":{"type":"integer"}},"subnodeIds":{"type":"array","items":{"type":"integer"}},"lineElementIds":{"type":"array","items":{"type":"integer"}},"beamElementIds":{"type":"array","items":{"type":"integer"}},"pointLoadIds":{"type":"array","items":{"type":"integer"}},"lineLoadIds":{"type":"array","items":{"type":"integer"}},"surfaceLoadIds":{"type":"array","items":{"type":"integer"}},"inflationLoadIds":{"type":"array","items":{"type":"integer"}},"constraintIds":{"type":"array","items":{"type":"integer"}},"superElementIds":{"type":"array","items":{"type":"integer"}},"blink":{"type":"boolean"}},"type":"object"})JSON")},
        [this](const QJsonObject& parameters) {
            if (viewport_ == nullptr) {
                return gt::ai::ToolResult{false, QStringLiteral("绘图区不可用。"), {}};
            }
            const gt::model::GuiModel* currentModel = activeSceneModel();
            if (currentModel == nullptr) {
                return gt::ai::ToolResult{false, QStringLiteral("当前没有激活的场景模型。"), {}};
            }

            QVector<int> ownerIds = intQVectorFromJsonArray(parameters.value(QStringLiteral("ownerNodeIds")).toArray());
            QVector<int> subnodeIds = intQVectorFromJsonArray(parameters.value(QStringLiteral("subnodeIds")).toArray());
            QVector<int> lineElementIds = intQVectorFromJsonArray(parameters.value(QStringLiteral("lineElementIds")).toArray());
            QVector<int> beamElementIds = intQVectorFromJsonArray(parameters.value(QStringLiteral("beamElementIds")).toArray());
            QVector<int> pointLoadIds = intQVectorFromJsonArray(parameters.value(QStringLiteral("pointLoadIds")).toArray());
            QVector<int> lineLoadIds = intQVectorFromJsonArray(parameters.value(QStringLiteral("lineLoadIds")).toArray());
            QVector<int> surfaceLoadIds = intQVectorFromJsonArray(parameters.value(QStringLiteral("surfaceLoadIds")).toArray());
            QVector<int> inflationLoadIds = intQVectorFromJsonArray(parameters.value(QStringLiteral("inflationLoadIds")).toArray());
            QVector<int> constraintIds = intQVectorFromJsonArray(parameters.value(QStringLiteral("constraintIds")).toArray());
            QVector<int> superElementIds = intQVectorFromJsonArray(parameters.value(QStringLiteral("superElementIds")).toArray());

            QSet<int> ownerIdSet(ownerIds.begin(), ownerIds.end());
            QSet<int> subnodeIdSet(subnodeIds.begin(), subnodeIds.end());
            QSet<int> lineElementIdSet(lineElementIds.begin(), lineElementIds.end());
            QSet<int> beamElementIdSet(beamElementIds.begin(), beamElementIds.end());
            QSet<int> pointLoadIdSet(pointLoadIds.begin(), pointLoadIds.end());
            QSet<int> lineLoadIdSet(lineLoadIds.begin(), lineLoadIds.end());
            QSet<int> surfaceLoadIdSet(surfaceLoadIds.begin(), surfaceLoadIds.end());
            QSet<int> inflationLoadIdSet(inflationLoadIds.begin(), inflationLoadIds.end());
            QSet<int> constraintIdSet(constraintIds.begin(), constraintIds.end());
            QSet<int> superElementIdSet(superElementIds.begin(), superElementIds.end());

            auto addOwnerForSubnode = [&](int subnodeId) {
                if (subnodeId <= 0 || subnodeIdSet.contains(subnodeId)) {
                    return;
                }
                subnodeIdSet.insert(subnodeId);
                subnodeIds.push_back(subnodeId);
                const int ownerId = currentModel->ownerNodeIdForSubnode(subnodeId);
                if (ownerId > 0 && !ownerIdSet.contains(ownerId)) {
                    ownerIdSet.insert(ownerId);
                    ownerIds.push_back(ownerId);
                }
            };
            auto addOwnerOnlyForSubnode = [&](int subnodeId) {
                const int ownerId = currentModel->ownerNodeIdForSubnode(subnodeId);
                if (ownerId > 0 && !ownerIdSet.contains(ownerId)) {
                    ownerIdSet.insert(ownerId);
                    ownerIds.push_back(ownerId);
                }
            };
            auto addLineElement = [&](int elementId) {
                if (elementId > 0 && !lineElementIdSet.contains(elementId)) {
                    lineElementIdSet.insert(elementId);
                    lineElementIds.push_back(elementId);
                }
            };
            auto addBeamElement = [&](int beamElementId) {
                if (beamElementId > 0 && !beamElementIdSet.contains(beamElementId)) {
                    beamElementIdSet.insert(beamElementId);
                    beamElementIds.push_back(beamElementId);
                }
            };

            QJsonArray missingOwnerIds;
            QJsonArray missingSubnodeIds;
            QJsonArray missingLineElementIds;
            QJsonArray missingBeamElementIds;
            QJsonArray missingPointLoadIds;
            QJsonArray missingLineLoadIds;
            QJsonArray missingSurfaceLoadIds;
            QJsonArray missingInflationLoadIds;
            QJsonArray missingConstraintIds;
            QJsonArray missingSuperElementIds;

            for (int ownerId : ownerIds) {
                if (currentModel->findGeneralizedNode(ownerId) == nullptr) {
                    missingOwnerIds.push_back(ownerId);
                }
            }
            for (int subnodeId : subnodeIds) {
                if (currentModel->findSubnode(subnodeId) == nullptr) {
                    missingSubnodeIds.push_back(subnodeId);
                } else {
                    addOwnerOnlyForSubnode(subnodeId);
                }
            }
            for (int elementId : lineElementIds) {
                const gt::model::Element* element = currentModel->findElement(elementId);
                if (element == nullptr) {
                    missingLineElementIds.push_back(elementId);
                    continue;
                }
                for (int subnodeId : element->subnodeIds) {
                    addOwnerForSubnode(subnodeId);
                }
            }
            for (int beamElementId : beamElementIds) {
                const gt::model::BeamElement* beamElement = currentModel->findBeamElement(beamElementId);
                if (beamElement == nullptr) {
                    missingBeamElementIds.push_back(beamElementId);
                    continue;
                }
                addOwnerForSubnode(beamElement->startSubnodeId);
                addOwnerForSubnode(beamElement->endSubnodeId);
            }
            for (int loadId : pointLoadIds) {
                const gt::model::PointLoad* load = currentModel->findLoad(loadId);
                if (load == nullptr) {
                    missingPointLoadIds.push_back(loadId);
                    continue;
                }
                addOwnerForSubnode(load->targetSubnodeId);
            }
            for (int loadId : lineLoadIds) {
                const gt::model::LineLoad* load = currentModel->findLineLoad(loadId);
                if (load == nullptr) {
                    missingLineLoadIds.push_back(loadId);
                    continue;
                }
                if (load->targetKind == gt::model::LineLoadTargetKind::BeamElement) {
                    addBeamElement(load->targetElementId);
                    const gt::model::BeamElement* beamElement = currentModel->findBeamElement(load->targetElementId);
                    if (beamElement != nullptr) {
                        addOwnerForSubnode(beamElement->startSubnodeId);
                        addOwnerForSubnode(beamElement->endSubnodeId);
                    }
                } else {
                    addLineElement(load->targetElementId);
                    const gt::model::Element* element = currentModel->findElement(load->targetElementId);
                    if (element != nullptr) {
                        for (int subnodeId : element->subnodeIds) {
                            addOwnerForSubnode(subnodeId);
                        }
                    }
                }
            }
            for (int loadId : surfaceLoadIds) {
                const gt::model::SurfaceLoad* load = currentModel->findSurfaceLoad(loadId);
                if (load == nullptr) {
                    missingSurfaceLoadIds.push_back(loadId);
                    continue;
                }
                const std::vector<int>& ids = load->projectedHullSubnodeIds.empty()
                                                  ? load->targetSubnodeIds
                                                  : load->projectedHullSubnodeIds;
                for (int subnodeId : ids) {
                    addOwnerForSubnode(subnodeId);
                }
            }
            for (int loadId : inflationLoadIds) {
                const gt::model::InflationLoad* load = currentModel->findInflationLoad(loadId);
                if (load == nullptr) {
                    missingInflationLoadIds.push_back(loadId);
                    continue;
                }
                for (int elementId : load->targetMembraneElementIds) {
                    addLineElement(elementId);
                    const gt::model::Element* element = currentModel->findElement(elementId);
                    if (element == nullptr) {
                        continue;
                    }
                    for (int subnodeId : element->subnodeIds) {
                        addOwnerForSubnode(subnodeId);
                    }
                }
            }
            for (int constraintId : constraintIds) {
                const gt::model::Constraint* constraint = currentModel->findConstraint(constraintId);
                if (constraint == nullptr) {
                    missingConstraintIds.push_back(constraintId);
                    continue;
                }
                for (int subnodeId : constraint->subnodeIds) {
                    addOwnerForSubnode(subnodeId);
                }
            }
            for (int superElementId : superElementIds) {
                const gt::model::SuperElement* superElement = currentModel->findSuperElement(superElementId);
                if (superElement == nullptr) {
                    missingSuperElementIds.push_back(superElementId);
                    continue;
                }
                for (int subnodeId : superElement->subnodeIds) {
                    addOwnerForSubnode(subnodeId);
                }
            }

            viewport_->setDisplaySelection(ownerIds,
                                           lineElementIds,
                                           subnodeIds,
                                           constraintIds,
                                           superElementIds,
                                           beamElementIds,
                                           pointLoadIds,
                                           lineLoadIds,
                                           surfaceLoadIds,
                                           inflationLoadIds);
            if (parameters.value(QStringLiteral("blink")).toBool(false)) {
                if (!ownerIds.isEmpty()) {
                    viewport_->flashHighlightedOwnerIds(ownerIds, 1800);
                }
                if (!lineElementIds.isEmpty()) {
                    viewport_->flashHighlightedElementIds(lineElementIds, 1800);
                }
                if (!beamElementIds.isEmpty()) {
                    viewport_->flashHighlightedBeamElementIds(beamElementIds, 1800);
                }
            }
            viewport_->update();

            QJsonObject missing;
            if (!missingOwnerIds.isEmpty()) missing.insert(QStringLiteral("ownerNodeIds"), missingOwnerIds);
            if (!missingSubnodeIds.isEmpty()) missing.insert(QStringLiteral("subnodeIds"), missingSubnodeIds);
            if (!missingLineElementIds.isEmpty()) missing.insert(QStringLiteral("lineElementIds"), missingLineElementIds);
            if (!missingBeamElementIds.isEmpty()) missing.insert(QStringLiteral("beamElementIds"), missingBeamElementIds);
            if (!missingPointLoadIds.isEmpty()) missing.insert(QStringLiteral("pointLoadIds"), missingPointLoadIds);
            if (!missingLineLoadIds.isEmpty()) missing.insert(QStringLiteral("lineLoadIds"), missingLineLoadIds);
            if (!missingSurfaceLoadIds.isEmpty()) missing.insert(QStringLiteral("surfaceLoadIds"), missingSurfaceLoadIds);
            if (!missingInflationLoadIds.isEmpty()) missing.insert(QStringLiteral("inflationLoadIds"), missingInflationLoadIds);
            if (!missingConstraintIds.isEmpty()) missing.insert(QStringLiteral("constraintIds"), missingConstraintIds);
            if (!missingSuperElementIds.isEmpty()) missing.insert(QStringLiteral("superElementIds"), missingSuperElementIds);

            QJsonObject data;
            data.insert(QStringLiteral("ownerNodes"), ownerIds.size());
            data.insert(QStringLiteral("subnodes"), subnodeIds.size());
            data.insert(QStringLiteral("lineElements"), lineElementIds.size());
            data.insert(QStringLiteral("beamElements"), beamElementIds.size());
            data.insert(QStringLiteral("pointLoads"), pointLoadIds.size());
            data.insert(QStringLiteral("lineLoads"), lineLoadIds.size());
            data.insert(QStringLiteral("surfaceLoads"), surfaceLoadIds.size());
            data.insert(QStringLiteral("inflationLoads"), inflationLoadIds.size());
            data.insert(QStringLiteral("constraints"), constraintIds.size());
            data.insert(QStringLiteral("superElements"), superElementIds.size());
            if (!missing.isEmpty()) {
                data.insert(QStringLiteral("missing"), missing);
            }
            return gt::ai::ToolResult{true, QStringLiteral("对象已高亮。"), data};
        });

    aiToolRegistry_.registerTool(
        {QStringLiteral("view.add_annotations"),
         QStringLiteral("在绘图区添加临时文字标注。固定 schema: {clearExisting:boolean, annotations:[{text,color,placement,target:{kind,id,x,y,z},arrow:[dx,dy,dz],dimensionTo:{kind,id,x,y,z}}]}。target.kind 支持 subnode, ownerNode, lineElement, beamElement, constraint, pointLoad, lineLoad, surfaceLoad 和 point。可选 arrow 是模型空间方向向量（米），在标注锚点画箭头，适合表示位移/荷载/朝向；可选 dimensionTo 在 target 与该点之间画双箭头尺寸线，text 留空时自动标注两点距离。颜色: red, orange, yellow, green, blue, cyan, purple, gray。"),
         gt::ai::toolSchema(R"JSON({"required":["annotations"],"properties":{"clearExisting":{"type":"boolean"},"annotations":{"type":"array","items":{"type":"object","properties":{"text":{"type":"string","description":"仅 dimensionTo 尺寸标注可留空"},"color":{"type":"string","enum":["red","orange","yellow","green","blue","cyan","purple","gray"]},"placement":{"type":"string"},"target":{"type":"object","properties":{"kind":{"type":"string","enum":["subnode","ownerNode","lineElement","beamElement","constraint","pointLoad","lineLoad","surfaceLoad","point"]},"id":{"type":"integer","description":"kind 不是 point 时必填"},"x":{"type":"number"},"y":{"type":"number"},"z":{"type":"number"}}},"arrow":{"type":"array","items":{"type":"number"},"description":"[dx,dy,dz]，模型空间方向（米）"},"dimensionTo":{"type":"object","properties":{"kind":{"type":"string","enum":["subnode","ownerNode","lineElement","beamElement","constraint","pointLoad","lineLoad","surfaceLoad","point"]},"id":{"type":"integer"},"x":{"type":"number"},"y":{"type":"number"},"z":{"type":"number"}}}}}}},"type":"object"})JSON")},
        [this](const QJsonObject& parameters) {
            if (viewport_ == nullptr) {
                return gt::ai::ToolResult{false, QStringLiteral("绘图区不可用。"), {}};
            }
            const gt::model::GuiModel* currentModel = activeSceneModel();
            if (currentModel == nullptr) {
                return gt::ai::ToolResult{false, QStringLiteral("当前没有激活的场景模型。"), {}};
            }
            const QJsonArray annotationsJson = parameters.value(QStringLiteral("annotations")).toArray();
            if (annotationsJson.isEmpty()) {
                QJsonObject data;
                data.insert(QStringLiteral("allowedColors"), gt::ai::highlightColorNamesJson());
                data.insert(QStringLiteral("allowedTargetKinds"),
                            QJsonArray{
                                QStringLiteral("subnode"),
                                QStringLiteral("ownerNode"),
                                QStringLiteral("lineElement"),
                                QStringLiteral("beamElement"),
                                QStringLiteral("constraint"),
                                QStringLiteral("pointLoad"),
                                QStringLiteral("lineLoad"),
                                QStringLiteral("surfaceLoad"),
                                QStringLiteral("point")
                            });
                return gt::ai::ToolResult{false, QStringLiteral("annotations 必须是非空数组。"), data};
            }

            QVector<SceneViewportWidget::AiAnnotation> annotations;
            QJsonArray added;
            QJsonArray missing;
            auto appendMissing = [&missing](const QString& kind, int id) {
                QJsonObject item;
                item.insert(QStringLiteral("kind"), kind);
                item.insert(QStringLiteral("id"), id);
                missing.push_back(item);
            };
            std::function<bool(const QString&, int, QVector3D*)> targetPointForObject =
                [&](const QString& kind, int id, QVector3D* pointOut) {
                if (pointOut == nullptr) {
                    return false;
                }
                if (kind == QStringLiteral("subnode")) {
                    const gt::model::Subnode* subnode = currentModel->findSubnode(id);
                    if (subnode == nullptr) {
                        return false;
                    }
                    *pointOut = subnode->localCoord;
                    return true;
                }
                if (kind == QStringLiteral("ownernode")) {
                    if (currentModel->findGeneralizedNode(id) == nullptr) {
                        return false;
                    }
                    *pointOut = gt::ai::generalizedNodeCenter(*currentModel, id);
                    return true;
                }
                if (kind == QStringLiteral("lineelement") || kind == QStringLiteral("element")) {
                    if (currentModel->findElement(id) == nullptr) {
                        return false;
                    }
                    *pointOut = gt::ai::elementCenter(*currentModel, id);
                    return true;
                }
                if (kind == QStringLiteral("beamelement")) {
                    const gt::model::BeamElement* beam = currentModel->findBeamElement(id);
                    const gt::model::Subnode* a = beam != nullptr ? currentModel->findSubnode(beam->startSubnodeId) : nullptr;
                    const gt::model::Subnode* b = beam != nullptr ? currentModel->findSubnode(beam->endSubnodeId) : nullptr;
                    if (a == nullptr || b == nullptr) {
                        return false;
                    }
                    *pointOut = 0.5f * (a->localCoord + b->localCoord);
                    return true;
                }
                if (kind == QStringLiteral("constraint")) {
                    const gt::model::Constraint* constraint = currentModel->findConstraint(id);
                    if (constraint == nullptr || constraint->subnodeIds.empty()) {
                        return false;
                    }
                    QVector3D center(0.0f, 0.0f, 0.0f);
                    int count = 0;
                    for (int subnodeId : constraint->subnodeIds) {
                        const gt::model::Subnode* subnode = currentModel->findSubnode(subnodeId);
                        if (subnode != nullptr) {
                            center += subnode->localCoord;
                            ++count;
                        }
                    }
                    if (count <= 0) {
                        return false;
                    }
                    *pointOut = center / static_cast<float>(count);
                    return true;
                }
                if (kind == QStringLiteral("pointload") || kind == QStringLiteral("load")) {
                    const gt::model::PointLoad* load = currentModel->findLoad(id);
                    const gt::model::Subnode* subnode = load != nullptr ? currentModel->findSubnode(load->targetSubnodeId) : nullptr;
                    if (subnode == nullptr) {
                        return false;
                    }
                    *pointOut = subnode->localCoord;
                    return true;
                }
                if (kind == QStringLiteral("lineload")) {
                    const gt::model::LineLoad* load = currentModel->findLineLoad(id);
                    if (load == nullptr) {
                        return false;
                    }
                    return load->targetKind == gt::model::LineLoadTargetKind::BeamElement
                               ? targetPointForObject(QStringLiteral("beamelement"), load->targetElementId, pointOut)
                               : targetPointForObject(QStringLiteral("lineelement"), load->targetElementId, pointOut);
                }
                if (kind == QStringLiteral("surfaceload")) {
                    const gt::model::SurfaceLoad* load = currentModel->findSurfaceLoad(id);
                    if (load == nullptr) {
                        return false;
                    }
                    const std::vector<int>& ids = load->projectedHullSubnodeIds.empty()
                                                      ? load->targetSubnodeIds
                                                      : load->projectedHullSubnodeIds;
                    QVector3D center(0.0f, 0.0f, 0.0f);
                    int count = 0;
                    for (int subnodeId : ids) {
                        const gt::model::Subnode* subnode = currentModel->findSubnode(subnodeId);
                        if (subnode != nullptr) {
                            center += subnode->localCoord;
                            ++count;
                        }
                    }
                    if (count <= 0) {
                        return false;
                    }
                    *pointOut = center / static_cast<float>(count);
                    return true;
                }
                return false;
            };

            for (const QJsonValue& value : annotationsJson) {
                if (!value.isObject()) {
                    return gt::ai::ToolResult{false, QStringLiteral("每个 annotation 都必须是对象。"), {}};
                }
                const QJsonObject object = value.toObject();
                const QString text = object.value(QStringLiteral("text")).toString().trimmed();
                const bool hasDimension = object.value(QStringLiteral("dimensionTo")).isObject();
                if (text.isEmpty() && !hasDimension) {
                    return gt::ai::ToolResult{false,
                                              QStringLiteral("annotation.text 必须是非空字符串（仅 dimensionTo 尺寸标注允许留空，自动标注距离）。"),
                                              {}};
                }
                bool colorOk = false;
                const QColor color = gt::ai::highlightColor(object.value(QStringLiteral("color")).toString(QStringLiteral("blue")), &colorOk);
                if (!colorOk) {
                    QJsonObject data;
                    data.insert(QStringLiteral("allowedColors"), gt::ai::highlightColorNamesJson());
                    data.insert(QStringLiteral("invalidColor"), object.value(QStringLiteral("color")).toString());
                    return gt::ai::ToolResult{false, QStringLiteral("标注颜色无效。"), data};
                }
                const QJsonObject target = object.value(QStringLiteral("target")).toObject();
                QString kind = target.value(QStringLiteral("kind")).toString().trimmed();
                if (kind.isEmpty()) {
                    kind = QStringLiteral("point");
                }
                const QString normalizedKind = kind.toLower();
                SceneViewportWidget::AiAnnotation annotation;
                annotation.text = text.left(160);
                annotation.targetKind = normalizedKind;
                annotation.color = color;
                annotation.placement = object.value(QStringLiteral("placement")).toString(QStringLiteral("auto"));
                if (normalizedKind == QStringLiteral("point")) {
                    annotation.modelPoint = QVector3D(static_cast<float>(target.value(QStringLiteral("x")).toDouble()),
                                                      static_cast<float>(target.value(QStringLiteral("y")).toDouble()),
                                                      static_cast<float>(target.value(QStringLiteral("z")).toDouble()));
                } else {
                    annotation.targetId = target.value(QStringLiteral("id")).toInt();
                    if (annotation.targetId <= 0) {
                        return gt::ai::ToolResult{false, QStringLiteral("除 target.kind 为 point 外，annotation target id 必须为正数。"), {}};
                    }
                    QVector3D point;
                    if (!targetPointForObject(normalizedKind, annotation.targetId, &point)) {
                        appendMissing(normalizedKind, annotation.targetId);
                        continue;
                    }
                    annotation.modelPoint = point;
                }
                const QJsonArray arrowArray = object.value(QStringLiteral("arrow")).toArray();
                if (arrowArray.size() == 3) {
                    annotation.showArrow = true;
                    annotation.arrowVector = QVector3D(static_cast<float>(arrowArray.at(0).toDouble()),
                                                       static_cast<float>(arrowArray.at(1).toDouble()),
                                                       static_cast<float>(arrowArray.at(2).toDouble()));
                }
                if (hasDimension) {
                    const QJsonObject dimensionTarget = object.value(QStringLiteral("dimensionTo")).toObject();
                    QString dimensionKind = dimensionTarget.value(QStringLiteral("kind")).toString().trimmed().toLower();
                    if (dimensionKind.isEmpty()) {
                        dimensionKind = QStringLiteral("point");
                    }
                    QVector3D dimensionPoint;
                    if (dimensionKind == QStringLiteral("point")) {
                        dimensionPoint = QVector3D(static_cast<float>(dimensionTarget.value(QStringLiteral("x")).toDouble()),
                                                   static_cast<float>(dimensionTarget.value(QStringLiteral("y")).toDouble()),
                                                   static_cast<float>(dimensionTarget.value(QStringLiteral("z")).toDouble()));
                    } else {
                        const int dimensionId = dimensionTarget.value(QStringLiteral("id")).toInt();
                        if (dimensionId <= 0
                            || !targetPointForObject(dimensionKind, dimensionId, &dimensionPoint)) {
                            appendMissing(dimensionKind, dimensionId);
                            continue;
                        }
                    }
                    annotation.isDimension = true;
                    annotation.dimensionEndPoint = dimensionPoint;
                    if (annotation.text.isEmpty()) {
                        const float length = (annotation.dimensionEndPoint - annotation.modelPoint).length();
                        annotation.text = QStringLiteral("L=%1 m").arg(static_cast<double>(length), 0, 'f', 3);
                    }
                }
                annotations.push_back(annotation);
                QJsonObject addedItem;
                addedItem.insert(QStringLiteral("text"), annotation.text);
                addedItem.insert(QStringLiteral("targetKind"), annotation.targetKind);
                addedItem.insert(QStringLiteral("targetId"), annotation.targetId);
                addedItem.insert(QStringLiteral("point"), vector3Json(annotation.modelPoint));
                added.push_back(addedItem);
            }
            if (annotations.isEmpty()) {
                QJsonObject data;
                data.insert(QStringLiteral("missing"), missing);
                return gt::ai::ToolResult{false, QStringLiteral("没有添加有效标注。"), data};
            }
            if (parameters.value(QStringLiteral("clearExisting")).toBool(false)) {
                viewport_->setAiAnnotations(annotations);
            } else {
                viewport_->addAiAnnotations(annotations);
            }
            viewport_->update();
            QJsonObject data;
            data.insert(QStringLiteral("added"), added);
            data.insert(QStringLiteral("count"), annotations.size());
            if (!missing.isEmpty()) {
                data.insert(QStringLiteral("missing"), missing);
            }
            return gt::ai::ToolResult{true, QStringLiteral("标注已添加。"), data};
        });

    aiToolRegistry_.registerTool(
        {QStringLiteral("view.annotate_values"),
         QStringLiteral("在多个对象上批量标注数值（索力、应力比、位移等）。标签为紧凑签条，按 |value| 从大到小排版、互相避让，放不下的小值只留圆点（view.describe 可查隐藏数）。分析结果数值优先用 post.annotate_result 由程序直接取值标注，不要自己抄数。固定 schema: {targets:[{kind,id,value}], unit, decimals, prefix, color, colorByValue, clearExisting}。kind 支持 subnode, ownerNode, lineElement, beamElement。unit 如 \"kN\"、decimals 默认 2、prefix 是数值前缀（如 \"N=\"）。数值请先按 unit 换算好再传。colorByValue=true 时按数值连续着色（有正有负用蓝-绿-红发散色阶），否则统一用 color。颜色: red, orange, yellow, green, blue, cyan, purple, gray。"),
         gt::ai::toolSchema(R"JSON({"required":["targets"],"properties":{"targets":{"type":"array","items":{"type":"object","required":["kind","id","value"],"properties":{"kind":{"type":"string","enum":["subnode","ownerNode","lineElement","beamElement"]},"id":{"type":"integer"},"value":{"type":"number","description":"已按 unit 换算好的数值"}}}},"unit":{"type":"string"},"decimals":{"type":"integer","description":"0~6，默认 2"},"prefix":{"type":"string"},"color":{"type":"string","enum":["red","orange","yellow","green","blue","cyan","purple","gray"]},"colorByValue":{"type":"boolean"},"clearExisting":{"type":"boolean"}},"type":"object"})JSON")},
        [this](const QJsonObject& parameters) {
            if (viewport_ == nullptr) {
                return gt::ai::ToolResult{false, QStringLiteral("绘图区不可用。"), {}};
            }
            const gt::model::GuiModel* currentModel = activeSceneModel();
            if (currentModel == nullptr) {
                return gt::ai::ToolResult{false, QStringLiteral("当前没有激活的场景模型。"), {}};
            }
            const QJsonArray targetsJson = parameters.value(QStringLiteral("targets")).toArray();
            if (targetsJson.isEmpty()) {
                return gt::ai::ToolResult{false,
                                          QStringLiteral("targets 必须是非空数组，每项形如 {kind,id,value}。"),
                                          {}};
            }
            constexpr int kMaxValueAnnotations = 200;
            if (targetsJson.size() > kMaxValueAnnotations) {
                return gt::ai::ToolResult{false,
                                          QStringLiteral("targets 数量超过上限 %1；请分批标注或只标注关键对象。")
                                              .arg(kMaxValueAnnotations),
                                          {}};
            }
            bool colorOk = false;
            const QColor color = gt::ai::highlightColor(
                parameters.value(QStringLiteral("color")).toString(QStringLiteral("blue")), &colorOk);
            if (!colorOk) {
                QJsonObject data;
                data.insert(QStringLiteral("allowedColors"), gt::ai::highlightColorNamesJson());
                return gt::ai::ToolResult{false, QStringLiteral("标注颜色无效。"), data};
            }
            const QString unit = parameters.value(QStringLiteral("unit")).toString().trimmed();
            const QString prefix = parameters.value(QStringLiteral("prefix")).toString();
            const int decimals = std::clamp(parameters.value(QStringLiteral("decimals")).toInt(2), 0, 6);

            QVector<SceneViewportWidget::AiAnnotation> annotations;
            QVector<double> values;
            QJsonArray missing;
            for (const QJsonValue& value : targetsJson) {
                if (!value.isObject()) {
                    return gt::ai::ToolResult{false, QStringLiteral("targets 中每一项都必须是对象。"), {}};
                }
                const QJsonObject target = value.toObject();
                const QString kind = target.value(QStringLiteral("kind")).toString().trimmed().toLower();
                const int id = target.value(QStringLiteral("id")).toInt();
                const double numericValue = target.value(QStringLiteral("value")).toDouble();
                bool exists = false;
                if (kind == QStringLiteral("subnode")) {
                    exists = currentModel->findSubnode(id) != nullptr;
                } else if (kind == QStringLiteral("ownernode")) {
                    exists = currentModel->findGeneralizedNode(id) != nullptr;
                } else if (kind == QStringLiteral("lineelement")) {
                    exists = currentModel->findElement(id) != nullptr;
                } else if (kind == QStringLiteral("beamelement")) {
                    exists = currentModel->findBeamElement(id) != nullptr;
                } else {
                    return gt::ai::ToolResult{false,
                                              QStringLiteral("targets.kind 无效: %1。只允许 subnode, ownerNode, lineElement, beamElement。")
                                                  .arg(kind),
                                              {}};
                }
                if (!exists) {
                    QJsonObject item;
                    item.insert(QStringLiteral("kind"), kind);
                    item.insert(QStringLiteral("id"), id);
                    missing.push_back(item);
                    continue;
                }
                SceneViewportWidget::AiAnnotation annotation;
                annotation.targetKind = kind;
                annotation.targetId = id;
                annotation.color = color;
                annotation.compact = true;
                QString label = prefix + QString::number(numericValue, 'f', decimals);
                if (!unit.isEmpty()) {
                    label += QStringLiteral(" ") + unit;
                }
                annotation.text = label;
                annotations.push_back(annotation);
                values.push_back(numericValue);
            }
            if (annotations.isEmpty()) {
                QJsonObject data;
                data.insert(QStringLiteral("missing"), missing);
                return gt::ai::ToolResult{false, QStringLiteral("没有添加有效数值标注。"), data};
            }
            // 大值先排：拥挤时保住极值，小值只留圆点。
            std::vector<int> order(static_cast<std::size_t>(annotations.size()));
            for (int i = 0; i < annotations.size(); ++i) {
                order[static_cast<std::size_t>(i)] = i;
            }
            std::stable_sort(order.begin(), order.end(), [&values](int a, int b) {
                return std::abs(values[a]) > std::abs(values[b]);
            });
            double maxAbs = 0.0;
            bool hasNegative = false;
            bool hasPositive = false;
            for (double v : values) {
                maxAbs = std::max(maxAbs, std::abs(v));
                hasNegative = hasNegative || v < 0.0;
                hasPositive = hasPositive || v > 0.0;
            }
            const bool colorByValue = parameters.value(QStringLiteral("colorByValue")).toBool(false);
            QVector<SceneViewportWidget::AiAnnotation> sorted;
            sorted.reserve(annotations.size());
            for (int index : order) {
                SceneViewportWidget::AiAnnotation annotation = annotations[index];
                if (colorByValue) {
                    annotation.color = gt::ai::valueRampColor(values[index], maxAbs, hasNegative && hasPositive);
                }
                sorted.push_back(annotation);
            }
            annotations = sorted;
            if (parameters.value(QStringLiteral("clearExisting")).toBool(false)) {
                viewport_->setAiAnnotations(annotations);
            } else {
                viewport_->addAiAnnotations(annotations);
            }
            viewport_->update();
            QJsonObject data;
            data.insert(QStringLiteral("count"), annotations.size());
            const SceneViewportWidget::AiAnnotationLayoutStats stats = viewport_->describeView().annotations;
            data.insert(QStringLiteral("layout"), annotationStatsJson(stats));
            if (!missing.isEmpty()) {
                data.insert(QStringLiteral("missing"), missing);
            }
            QString message = QStringLiteral("已在 %1 个对象上标注数值。").arg(annotations.size());
            if (stats.hiddenCrowded > 0 || stats.offscreen > 0) {
                message += QStringLiteral("当前视图中因拥挤只显示圆点的 %1 个、在视野外的 %2 个；需要时可聚焦局部或减少标注数量。")
                               .arg(stats.hiddenCrowded)
                               .arg(stats.offscreen);
            }
            return gt::ai::ToolResult{true, message, data};
        });

    aiToolRegistry_.registerTool(
        {QStringLiteral("view.clear_annotations"),
         QStringLiteral("清除 AI 在绘图区添加的临时文字标注。参数: {}。"),
         gt::ai::toolSchema(R"JSON({"type":"object","properties":{}})JSON")},
        [this](const QJsonObject&) {
            if (viewport_ == nullptr) {
                return gt::ai::ToolResult{false, QStringLiteral("绘图区不可用。"), {}};
            }
            viewport_->clearAiAnnotations();
            return gt::ai::ToolResult{true, QStringLiteral("标注已清除。"), {}};
        });

    const auto setViewportSelectionOnly = [this](bool enabled) {
        QToolButton* selectionOnlyButton = nullptr;
        for (QToolButton* button : viewportOverlayButtons_) {
            if (button != nullptr
                && button->property("overlayKey").toString() == QStringLiteral("SEL")) {
                selectionOnlyButton = button;
                break;
            }
        }
        if (selectionOnlyButton != nullptr) {
            // 先关再开：showOnlySelection 从 false 变 true 时才会重新捕获当前选择集。
            if (enabled && selectionOnlyButton->isChecked()) {
                selectionOnlyButton->setChecked(false);
                updateViewportDisplayOptions();
            }
            selectionOnlyButton->setChecked(enabled);
            updateViewportDisplayOptions();
            return;
        }
        SceneViewportWidget::DisplayOptions options = viewport_->displayOptions();
        if (enabled && options.showOnlySelection) {
            options.showOnlySelection = false;
            viewport_->setDisplayOptions(options);
        }
        options.showOnlySelection = enabled;
        viewport_->setDisplayOptions(options);
    };

    aiToolRegistry_.registerTool(
        {QStringLiteral("view.isolate_items"),
         QStringLiteral("聚焦显示指定对象，适合在大模型中向用户展示关键构件。参数: ownerNodeIds, subnodeIds, lineElementIds(含膜), beamElementIds, constraintIds, superElementIds；可选 mode: \"spotlight\"(默认,聚光灯:目标全彩、其余灰化半透明保留轮廓) 或 \"hide\"(完全隐藏其余对象)。结束后必须调用 view.show_all 恢复完整显示。"),
         gt::ai::toolSchema(R"JSON({"properties":{"ownerNodeIds":{"type":"array","items":{"type":"integer"}},"subnodeIds":{"type":"array","items":{"type":"integer"}},"lineElementIds":{"type":"array","items":{"type":"integer"},"description":"线单元（含膜）"},"beamElementIds":{"type":"array","items":{"type":"integer"}},"constraintIds":{"type":"array","items":{"type":"integer"}},"superElementIds":{"type":"array","items":{"type":"integer"}},"mode":{"type":"string","enum":["spotlight","hide"]}},"type":"object"})JSON")},
        [this, setViewportSelectionOnly](const QJsonObject& parameters) {
            if (viewport_ == nullptr) {
                return gt::ai::ToolResult{false, QStringLiteral("绘图区不可用。"), {}};
            }
            const gt::model::GuiModel* currentModel = activeSceneModel();
            if (currentModel == nullptr) {
                return gt::ai::ToolResult{false, QStringLiteral("当前没有激活的场景模型。"), {}};
            }
            QVector<int> ownerIds = intQVectorFromJsonArray(parameters.value(QStringLiteral("ownerNodeIds")).toArray());
            QVector<int> subnodeIds = intQVectorFromJsonArray(parameters.value(QStringLiteral("subnodeIds")).toArray());
            const QVector<int> lineElementIds =
                intQVectorFromJsonArray(parameters.value(QStringLiteral("lineElementIds")).toArray());
            const QVector<int> beamElementIds =
                intQVectorFromJsonArray(parameters.value(QStringLiteral("beamElementIds")).toArray());
            const QVector<int> constraintIds =
                intQVectorFromJsonArray(parameters.value(QStringLiteral("constraintIds")).toArray());
            const QVector<int> superElementIds =
                intQVectorFromJsonArray(parameters.value(QStringLiteral("superElementIds")).toArray());

            QSet<int> ownerIdSet(ownerIds.begin(), ownerIds.end());
            QSet<int> subnodeIdSet(subnodeIds.begin(), subnodeIds.end());
            const auto addSubnodeWithOwner = [&](int subnodeId) {
                if (subnodeId <= 0) {
                    return;
                }
                if (!subnodeIdSet.contains(subnodeId)) {
                    subnodeIdSet.insert(subnodeId);
                    subnodeIds.push_back(subnodeId);
                }
                const int ownerId = currentModel->ownerNodeIdForSubnode(subnodeId);
                if (ownerId > 0 && !ownerIdSet.contains(ownerId)) {
                    ownerIdSet.insert(ownerId);
                    ownerIds.push_back(ownerId);
                }
            };
            for (int subnodeId : QVector<int>(subnodeIds)) {
                addSubnodeWithOwner(subnodeId);
            }
            for (int elementId : lineElementIds) {
                const gt::model::Element* element = currentModel->findElement(elementId);
                if (element == nullptr) {
                    continue;
                }
                for (int subnodeId : element->subnodeIds) {
                    addSubnodeWithOwner(subnodeId);
                }
            }
            for (int beamId : beamElementIds) {
                const gt::model::BeamElement* beam = currentModel->findBeamElement(beamId);
                if (beam == nullptr) {
                    continue;
                }
                addSubnodeWithOwner(beam->startSubnodeId);
                addSubnodeWithOwner(beam->endSubnodeId);
            }
            if (ownerIds.isEmpty() && subnodeIds.isEmpty() && lineElementIds.isEmpty()
                && beamElementIds.isEmpty() && constraintIds.isEmpty() && superElementIds.isEmpty()) {
                return gt::ai::ToolResult{false, QStringLiteral("没有可隔离显示的有效对象。"), {}};
            }

            const QString mode = parameters.value(QStringLiteral("mode"))
                                     .toString(QStringLiteral("spotlight"))
                                     .trimmed()
                                     .toLower();
            if (mode != QStringLiteral("spotlight") && mode != QStringLiteral("hide")) {
                return gt::ai::ToolResult{false,
                                          QStringLiteral("mode 无效，只允许 spotlight 或 hide。"),
                                          {}};
            }
            viewport_->setDisplaySelection(ownerIds,
                                           lineElementIds,
                                           subnodeIds,
                                           constraintIds,
                                           superElementIds,
                                           beamElementIds);
            if (mode == QStringLiteral("spotlight")) {
                setViewportSelectionOnly(false);
                viewport_->setAiSpotlight(true);
            } else {
                viewport_->setAiSpotlight(false);
                setViewportSelectionOnly(true);
            }
            viewport_->update();
            QJsonObject data;
            data.insert(QStringLiteral("mode"), mode);
            data.insert(QStringLiteral("ownerNodes"), ownerIds.size());
            data.insert(QStringLiteral("subnodes"), subnodeIds.size());
            data.insert(QStringLiteral("lineElements"), lineElementIds.size());
            data.insert(QStringLiteral("beamElements"), beamElementIds.size());
            return gt::ai::ToolResult{true,
                                      mode == QStringLiteral("spotlight")
                                          ? QStringLiteral("已聚光灯显示指定对象；其余对象灰化，用 view.show_all 恢复。")
                                          : QStringLiteral("已隔离显示指定对象；其余对象暂时隐藏，用 view.show_all 恢复。"),
                                      data};
        });

    aiToolRegistry_.registerTool(
        {QStringLiteral("view.show_all"),
         QStringLiteral("退出隔离显示，恢复绘图区完整模型显示。参数: {}。"),
         gt::ai::toolSchema(R"JSON({"type":"object","properties":{}})JSON")},
        [this, setViewportSelectionOnly](const QJsonObject&) {
            if (viewport_ == nullptr) {
                return gt::ai::ToolResult{false, QStringLiteral("绘图区不可用。"), {}};
            }
            viewport_->setAiSpotlight(false);
            setViewportSelectionOnly(false);
            viewport_->update();
            return gt::ai::ToolResult{true, QStringLiteral("已恢复完整模型显示。"), {}};
        });

    // The 显示设置 dialog and the display switches of the viewport rail, as one
    // tool: both answer "how is the model drawn", and the user does not care
    // which of the two a wish like "背景换成白色，把荷载关掉" falls into.
    aiToolRegistry_.registerTool(
        {QStringLiteral("view.display_settings"),
         QStringLiteral("读取或修改绘图区的显示设置：不给任何参数时只返回当前设置；给了哪些字段就只改哪些，并返回修改后的全部设置。"
                        "两类设置：①“显示设置”对话框里的显示样式（背景、索/杆/梁/刚体的颜色与线宽、刚体和膜面不透明度、节点大小、界面缩放），"
                        "修改后保存，下次启动仍然有效；②绘图区右侧的显示开关（节点、荷载及荷载组、自重、约束、地面及地面反力、膜及膜主方向、膜云图分量、摩擦滑动方向、"
                        "参考模型、编号、数值、刚体 3D、单元实际截面 3D），只影响当前会话。"
                        "颜色写 \"#RRGGBB\"；索/杆/梁/刚体颜色写 \"default\" 恢复默认。只改显示，不改模型；"
                        "renderMode 保存到下次启动。光照和环境用 view.render_settings，隔离用 view.isolate_items，结果云图用 post.show_result。"),
         gt::ai::toolSchema(R"JSON({"type":"object","properties":{
             "renderMode":{"type":"string","enum":["wireframe","engineering","realistic","presentation"]},
             "resetStyle":{"type":"boolean","description":"先把显示样式全部恢复默认，再应用本次给出的其他字段"},
             "background":{"type":"string","enum":["gradient","solid"],"description":"gradient 渐变背景，solid 纯色背景"},
             "backgroundColor":{"type":"string","description":"纯色背景的颜色；给了它而没给 background 时自动切到 solid"},
             "cableColor":{"type":"string"},
             "cableWidth":{"type":"number","description":"索线宽，0.1~50 像素"},
             "rodColor":{"type":"string"},
             "rodWidth":{"type":"number","description":"杆线宽，0.1~50 像素"},
             "beamColor":{"type":"string"},
             "beamWidth":{"type":"number","description":"梁线宽，0.1~50 像素"},
             "rigidColor":{"type":"string"},
             "rigidOpacityPercent":{"type":"number","description":"刚体不透明度 0~100，越小越透明"},
             "membraneOpacityPercent":{"type":"integer","minimum":-1,"maximum":100,"description":"膜面不透明度，-1 自动，0 全透明，100 不透明"},
             "membraneComponent":{"type":"string","enum":["N1","N2","N12"],"description":"膜云图分量，N12 为剪力"},
             "showSliding":{"type":"boolean","description":"显示摩擦滑动方向，需当前任务有滑动结果"},
             "nodeSizeMode":{"type":"string","enum":["adaptive","fixed"],"description":"adaptive 随缩放自适应，fixed 固定像素"},
             "nodeSize":{"type":"number","description":"节点直径 2~30 像素；自适应时是放大后的最大直径"},
             "interfaceScale":{"type":"string","enum":["auto","100%","110%","125%","150%","175%","200%"],"description":"界面缩放；重启 CGCS 后生效"},
             "showNodes":{"type":"boolean"},
             "showLoads":{"type":"boolean"},
             "visibleLoadGroupIds":{"type":"array","items":{"type":"integer"},"description":"只显示这些荷载组的荷载（同时打开荷载显示）；空数组表示全部荷载组"},
             "showSelfWeight":{"type":"boolean","description":"自动生成的自重荷载箭头，默认不显示"},
             "showConstraints":{"type":"boolean"},
             "showGround":{"type":"boolean"},
             "showGroundReactions":{"type":"boolean"},
             "showMembranes":{"type":"boolean"},
             "showMembraneDirections":{"type":"boolean","description":"膜主方向"},
             "showReference":{"type":"boolean","description":"参考模型"},
             "showIds":{"type":"boolean","description":"对象编号"},
             "showValues":{"type":"boolean","description":"数值标签"},
             "rigidBody3d":{"type":"boolean","description":"刚体按真实外形显示"},
             "actualSections3d":{"type":"boolean","description":"线单元和梁按实际截面尺寸显示；部分后处理云图下不可用"}}})JSON")},
        [this](const QJsonObject& parameters) {
            if (!viewport_ || !viewportLoadDisplayButton_ || !viewportActualSectionButton_) {
                return gt::ai::toolError(QStringLiteral("绘图区不可用。"), QStringLiteral("viewport_unavailable"), false);
            }
            const auto overlayButton = [this](const QString& key) -> QToolButton* {
                for (QToolButton* button : viewportOverlayButtons_) {
                    if (button != nullptr && button->property("overlayKey").toString() == key) {
                        return button;
                    }
                }
                return nullptr;
            };
            const gt::model::GuiModel* model = activeSceneModel();
            if (model == nullptr) {
                model = &guiModel_;
            }

            // Everything is checked before anything is applied: a rejected
            // call leaves the display exactly as it was.
            QStringList problems;
            QStringList changed;
            SceneViewportWidget::DisplayStyle style = viewport_->displayStyle();
            const SceneViewportWidget::DisplayStyle styleBefore = style;
            const bool resetStyle = parameters.value(QStringLiteral("resetStyle")).toBool(false);
            if (resetStyle) {
                style = SceneViewportWidget::defaultDisplayStyle();
                changed << QStringLiteral("显示样式恢复默认");
            }
            if (parameters.contains(QStringLiteral("background"))) {
                const bool solid = parameters.value(QStringLiteral("background")).toString().trimmed().toLower() == QStringLiteral("solid");
                style.backgroundMode = solid ? SceneViewportWidget::BackgroundMode::SolidColor
                                             : SceneViewportWidget::BackgroundMode::DefaultGradient;
                changed << (solid ? QStringLiteral("纯色背景") : QStringLiteral("渐变背景"));
            }
            if (parameters.contains(QStringLiteral("backgroundColor"))) {
                const QColor color = displayColorFromJson(parameters.value(QStringLiteral("backgroundColor")));
                if (!color.isValid()) {
                    problems << QStringLiteral("backgroundColor 不是有效颜色，应写成 \"#RRGGBB\"");
                } else {
                    style.backgroundColor = color;
                    if (!parameters.contains(QStringLiteral("background"))) {
                        style.backgroundMode = SceneViewportWidget::BackgroundMode::SolidColor;
                    }
                    changed << QStringLiteral("背景颜色 %1").arg(displayColorText(color));
                }
            }
            const auto applyMemberColor = [&](const QString& key, const QString& label, QColor* color, bool* useDefault) {
                if (!parameters.contains(key)) {
                    return;
                }
                const QString text = parameters.value(key).toString().trimmed();
                if (text.compare(QStringLiteral("default"), Qt::CaseInsensitive) == 0) {
                    *useDefault = true;
                    changed << QStringLiteral("%1颜色恢复默认").arg(label);
                    return;
                }
                const QColor parsed = displayColorFromJson(parameters.value(key));
                if (!parsed.isValid()) {
                    problems << QStringLiteral("%1 不是有效颜色，应写成 \"#RRGGBB\" 或 \"default\"").arg(key);
                    return;
                }
                *color = parsed;
                *useDefault = false;
                changed << QStringLiteral("%1颜色 %2").arg(label, displayColorText(parsed));
            };
            applyMemberColor(QStringLiteral("cableColor"), QStringLiteral("索"), &style.cableColor, &style.useDefaultCableColor);
            applyMemberColor(QStringLiteral("rodColor"), QStringLiteral("杆"), &style.rodColor, &style.useDefaultRodColor);
            applyMemberColor(QStringLiteral("beamColor"), QStringLiteral("梁"), &style.beamColor, &style.useDefaultBeamColor);
            applyMemberColor(QStringLiteral("rigidColor"), QStringLiteral("刚体"), &style.rigidColor, &style.useDefaultRigidColor);
            // Same ranges as the spin boxes of the dialog.
            const auto applyNumber = [&](const QString& key, const QString& label, double minimum, double maximum, double* target,
                                         double scale = 1.0) {
                if (!parameters.contains(key)) {
                    return;
                }
                const double value = parameters.value(key).toVariant().toDouble();
                if (!std::isfinite(value) || value < minimum || value > maximum) {
                    problems << QStringLiteral("%1 应在 %2~%3 之间").arg(key).arg(minimum).arg(maximum);
                    return;
                }
                *target = value * scale;
                changed << QStringLiteral("%1 %2").arg(label).arg(value);
            };
            applyNumber(QStringLiteral("cableWidth"), QStringLiteral("索线宽"), 0.1, 50.0, &style.cableWidth);
            applyNumber(QStringLiteral("rodWidth"), QStringLiteral("杆线宽"), 0.1, 50.0, &style.rodWidth);
            applyNumber(QStringLiteral("beamWidth"), QStringLiteral("梁线宽"), 0.1, 50.0, &style.beamWidth);
            applyNumber(QStringLiteral("rigidOpacityPercent"), QStringLiteral("刚体不透明度(%)"), 0.0, 100.0, &style.rigidOpacity, 0.01);
            applyNumber(QStringLiteral("nodeSize"), QStringLiteral("节点大小(px)"), 2.0, 30.0, &style.nodeSize);
            if (parameters.contains("membraneOpacityPercent")) {
                const double opacity = parameters["membraneOpacityPercent"].toVariant().toDouble();
                if (opacity < -1. || opacity > 100.) {
                    problems << QStringLiteral("membraneOpacityPercent 应为 -1 或 0~100 的整数");
                } else {
                    style.membraneOpacity = opacity < 0. ? std::nullopt : std::optional<double>(opacity / 100.);
                    changed << (opacity < 0. ? QStringLiteral("膜面不透明度自动") : QStringLiteral("膜面不透明度 %1%").arg(opacity));
                }
            }
            if (parameters["showSliding"].toBool() && !selectedAnalysisTaskHasSlidingResults())
                problems << QStringLiteral("当前任务没有可显示的滑动结果");
            if (parameters.contains(QStringLiteral("nodeSizeMode"))) {
                style.adaptiveNodeSize =
                    parameters.value(QStringLiteral("nodeSizeMode")).toString().trimmed().toLower() != QStringLiteral("fixed");
                changed << (style.adaptiveNodeSize ? QStringLiteral("节点随缩放自适应") : QStringLiteral("节点固定像素"));
            }

            QSet<int> availableLoadGroupIds;
            for (const gt::model::LoadGroup& group : model->loadGroups()) {
                availableLoadGroupIds.insert(group.id);
            }
            availableLoadGroupIds.remove(model->selfWeightGroupId());
            QSet<int> requestedLoadGroupIds;
            const bool setsLoadGroups = parameters.contains(QStringLiteral("visibleLoadGroupIds"));
            if (setsLoadGroups) {
                QStringList unknown;
                for (int groupId : intQVectorFromJsonArray(parameters.value(QStringLiteral("visibleLoadGroupIds")).toArray())) {
                    if (availableLoadGroupIds.contains(groupId)) {
                        requestedLoadGroupIds.insert(groupId);
                    } else {
                        unknown << QString::number(groupId);
                    }
                }
                if (!unknown.isEmpty()) {
                    problems << QStringLiteral("visibleLoadGroupIds 中没有这些荷载组：%1（自重荷载用 showSelfWeight；荷载组用 load.query_groups 查询）")
                                    .arg(unknown.join(QStringLiteral(", ")));
                }
            }
            using renderTools::RenderMode;
            auto render = viewport_->renderSettings();
            const bool setsMode = parameters.contains("renderMode");
            const bool setsLayers = parameters.contains("rigidBody3d") || parameters.contains("actualSections3d");
            if (setsMode) render.mode = renderTools::modeFromName(parameters["renderMode"].toString());
            const bool master = viewportActualSectionButton_->isChecked();
            const bool rigid = parameters["rigidBody3d"].toBool(master && viewportActualSectionButton_->property("showRigidBody3d").toBool());
            const bool sections = parameters["actualSections3d"].toBool(master && viewportActualSectionButton_->property("showActualSections3d").toBool());
            if (setsLayers && !render.studio()) {
                const auto inferredMode = rigid || sections ? RenderMode::Engineering : RenderMode::Wireframe;
                if (setsMode && render.mode != inferredMode)
                    problems << QStringLiteral("线框需同时关闭刚体和截面 3D，工程模式需至少开启一个");
                render.mode = inferredMode;
            }
            if (render.studio()) {
                if (resetStyle || parameters.contains("backgroundColor")) render.background = style.backgroundColor;
                if (resetStyle || parameters.contains("backgroundColor") || parameters.contains("background"))
                    render.gradient = style.backgroundMode == SceneViewportWidget::BackgroundMode::DefaultGradient;
            }
            if (!problems.isEmpty()) {
                return gt::ai::toolError(QStringLiteral("显示设置未修改：%1。").arg(problems.join(QStringLiteral("；"))),
                                         QStringLiteral("invalid_display_settings"), true);
            }

            const bool styleChanged = resetStyle || QJsonObject(displayStyleJson(style)) != displayStyleJson(styleBefore);
            if (styleChanged) {
                saveViewportDisplayStyleSettings(style);
                viewport_->setDisplayStyle(style);
            }

            // The switches live in the rail buttons, which the menus read when
            // they open; the viewport options are rebuilt from them below.
            bool switchesChanged = false;
            const auto applySwitch = [&](const QString& key, const QString& label, const std::function<void(bool)>& apply) {
                if (!parameters.contains(key)) {
                    return;
                }
                const bool on = parameters.value(key).toBool();
                apply(on);
                switchesChanged = true;
                changed << QStringLiteral("%1%2").arg(on ? QStringLiteral("显示") : QStringLiteral("隐藏"), label);
            };
            const auto railProperty = [this](const char* name) {
                return [this, name](bool on) { viewportLoadDisplayButton_->setProperty(name, on); };
            };
            applySwitch(QStringLiteral("showNodes"), QStringLiteral("节点"), railProperty("showNodes"));
            applySwitch(QStringLiteral("showReference"), QStringLiteral("参考模型"), railProperty("showReference"));
            applySwitch(QStringLiteral("showSelfWeight"), QStringLiteral("自重荷载"), railProperty("showSelfWeight"));
            applySwitch(QStringLiteral("showConstraints"), QStringLiteral("约束"), railProperty("showConstraints"));
            applySwitch(QStringLiteral("showGround"), QStringLiteral("地面"), railProperty("showGround"));
            applySwitch(QStringLiteral("showMembranes"), QStringLiteral("膜"), railProperty("showMembranes"));
            applySwitch(QStringLiteral("showSliding"), QStringLiteral("摩擦滑动方向"), railProperty("showSliding"));
            if (parameters.contains("membraneComponent")) {
                viewportMembraneContourComponentKey_ = parameters["membraneComponent"].toString().trimmed().toUpper();
                changed << QStringLiteral("膜云图 %1").arg(viewportMembraneContourComponentKey_);
                switchesChanged = true;
            }
            applySwitch(QStringLiteral("showGroundReactions"), QStringLiteral("地面反力"),
                        [this](bool on) { showViewportGroundReactions_ = on; });
            applySwitch(QStringLiteral("showMembraneDirections"), QStringLiteral("膜主方向"),
                        [this](bool on) { showViewportMembranePrincipalDirections_ = on; });
            applySwitch(QStringLiteral("showIds"), QStringLiteral("编号"), [&](bool on) {
                if (QToolButton* button = overlayButton(QStringLiteral("ID"))) button->setChecked(on);
            });
            applySwitch(QStringLiteral("showValues"), QStringLiteral("数值"), [&](bool on) {
                if (QToolButton* button = overlayButton(QStringLiteral("VAL"))) button->setChecked(on);
            });
            if (setsLoadGroups) {
                // An empty filter means every group; so does naming all of them.
                visibleViewportLoadGroupIds_ =
                    requestedLoadGroupIds.size() == availableLoadGroupIds.size() ? QSet<int>{} : requestedLoadGroupIds;
                viewportLoadDisplayButton_->setProperty("showLoads", true);
                switchesChanged = true;
                changed << (visibleViewportLoadGroupIds_.isEmpty() ? QStringLiteral("显示全部荷载组")
                                                                   : QStringLiteral("只显示 %1 个荷载组").arg(visibleViewportLoadGroupIds_.size()));
            }
            applySwitch(QStringLiteral("showLoads"), QStringLiteral("荷载"), railProperty("showLoads"));
            if (setsLayers && (rigid || sections || render.studio())) {
                // Keep the last 3D layers when switching back to wireframe.
                viewportActualSectionButton_->setProperty("showRigidBody3d", rigid);
                viewportActualSectionButton_->setProperty("showActualSections3d", sections);
            }
            if (setsLayers || render != viewport_->renderSettings()) {
                applyViewportRenderSettings(render, true);
                switchesChanged = false; // applyViewportRenderSettings already updated the viewport.
                changed << QStringLiteral("显示模式 %1").arg(renderTools::modeName(render.mode));
            }
            if (switchesChanged) {
                updateViewportDisplayOptions();
            }

            if (parameters.contains("showSliding") || parameters.contains("membraneComponent"))
                refreshViewportPreviewOnly();

            QSettings settings;
            QString interfaceScale = settings.value(QStringLiteral("ui/interfaceScale"), QStringLiteral("auto")).toString().trimmed();
            if (interfaceScale.isEmpty()) {
                interfaceScale = QStringLiteral("auto");
            }
            bool restartNeeded = false;
            if (parameters.contains(QStringLiteral("interfaceScale"))) {
                const QString requested = parameters.value(QStringLiteral("interfaceScale")).toString().trimmed().toLower();
                if (requested.compare(interfaceScale, Qt::CaseInsensitive) != 0) {
                    settings.setValue(QStringLiteral("ui/interfaceScale"), requested);
                    settings.sync();
                    interfaceScale = requested;
                    restartNeeded = true;
                    changed << QStringLiteral("界面缩放 %1（重启后生效）").arg(requested);
                }
            }
            viewport_->update();

            const SceneViewportWidget::DisplayOptions options = viewport_->displayOptions();
            QJsonObject data = displayStyleJson(viewport_->displayStyle());
            data["renderMode"] = renderTools::modeName(render.mode);
            if (render.studio()) {
                // Contours use the ordinary display background even in a studio mode.
                const auto view = viewport_->describeView();
                if (!view.elementScalar && !view.nodalScalar) {
                    data["background"] = render.gradient ? QStringLiteral("gradient") : QStringLiteral("solid");
                    data["backgroundColor"] = displayColorText(render.background);
                }
            }
            data.insert(QStringLiteral("interfaceScale"), interfaceScale);
            data.insert(QStringLiteral("showNodes"), options.showNodes);
            data.insert(QStringLiteral("showLoads"), options.showLoads);
            QJsonArray visibleGroups;
            QVector<int> sortedGroups(options.visibleLoadGroupIds.begin(), options.visibleLoadGroupIds.end());
            std::sort(sortedGroups.begin(), sortedGroups.end());
            for (int groupId : sortedGroups) visibleGroups.push_back(groupId);
            data.insert(QStringLiteral("visibleLoadGroupIds"), visibleGroups);
            data.insert(QStringLiteral("showSelfWeight"), options.showSelfWeightLoads);
            data.insert(QStringLiteral("showConstraints"), options.showConstraints);
            data.insert(QStringLiteral("showGround"), options.showGround);
            data.insert(QStringLiteral("showGroundReactions"), options.showGroundReactions);
            data.insert(QStringLiteral("showMembranes"), options.showMembranes);
            data.insert(QStringLiteral("showMembraneDirections"), showViewportMembranePrincipalDirections_);
            data.insert(QStringLiteral("membraneComponent"), viewportMembraneContourComponentKey_);
            data.insert(QStringLiteral("showSliding"), viewportLoadDisplayButton_->property("showSliding").toBool());
            data.insert(QStringLiteral("slidingAvailable"), viewportLoadDisplayButton_->property("slidingAvailable").toBool());
            data.insert(QStringLiteral("showReference"), options.showReference);
            data.insert(QStringLiteral("showIds"), options.showIds);
            data.insert(QStringLiteral("showValues"), options.showValues);
            data.insert(QStringLiteral("rigidBody3d"), options.showSolidEdges);
            data.insert(QStringLiteral("actualSections3d"), options.showActualSections);
            if (restartNeeded) {
                data.insert(QStringLiteral("restartNeeded"), true);
            }
            if (!changed.isEmpty()) {
                data.insert(QStringLiteral("changed"), QJsonArray::fromStringList(changed));
            }
            return gt::ai::ToolResult{true,
                                      changed.isEmpty() ? QStringLiteral("已返回当前显示设置（没有修改）。")
                                                        : QStringLiteral("显示设置已更新：%1。").arg(changed.join(QStringLiteral("、"))),
                                      data};
        });
}
