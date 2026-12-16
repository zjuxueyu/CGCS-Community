#include "MainWindow.h"

#include "templates/GeometryKitService.h"

#include <QJsonObject>

#include <exception>

void MainWindow::registerAiGeometryTools() {
    auto finishStructuralMutation = [this]() {
        ++modellingModelVersion_;
        clearViewportSelection();
        resetTopologyDesignState();
        resetParameterDesignState();
        resetShapeDesignState();
        resetAnalysisTaskState(true);
        refreshModelTreeView();
        refreshTaskTreeView();
        updateDesignTreeUi();
        refreshSceneModelBindings();
        markProjectDirty();
    };

    aiToolRegistry_.registerTool(
        {QStringLiteral("geometry.build"),
         QStringLiteral(
             "通用参数化几何构造器：用图元 + 网格 + 单元角色一次性生成节点和索/杆/梁/膜单元，"
             "适合搭建各种单体或组合结构（球形气球、穹顶、网壳、索网、圆柱膜、环等）。"
             "不要逐个手写节点或三角形，改用本工具描述形状即可。参数: "
             "name?, mergeTolerance?(缺省按包围盒自动), primitives[]。"
             "每个图元: shape + 尺寸参数 + transform{origin[3],rotate[3]度,scale} + element + 材料参数。"
             "曲面 shape: sphere(radius,targetCount|subdivisions), plane(sizeX,sizeY,divisionsX,divisionsY), "
             "disk(radius,radialDivisions,circumferentialDivisions), cylinder(radius,height,axialDivisions,circumferentialDivisions), "
             "cone(bottomRadius,topRadius,height,...), dome(radius,sweepDeg,latDivisions,lonDivisions), torus(majorRadius,minorRadius,majorDivisions,minorDivisions)。"
             "曲线 shape: segment(start[3],end[3],divisions), polyline(points[[x,y,z]...],closed,divisions), "
             "circle(radius,divisions), arc(radius,startDeg,endDeg,divisions), helix(radius,pitch,turns,divisionsPerTurn)。"
             "element 取值: membrane|cable|bar|beam。曲面 element=membrane 时三角面成膜单元；"
             "element=cable/bar/beam 时用网格边成网壳杆件；曲面可另加 edgeElement 在膜上叠加边索/边梁。"
             "曲线 element=cable/bar/beam 沿曲线成线单元。"
             "材料: 膜用 E,thickness,density,poissonRatio,analysisType(缺省1=以当前形状为参考+Eh；0=指定膜力forceValue N/m，建后需找形),forceValue; "
             "索/杆用 cableE/E,cableA/A,density,analysisType,initialStrain,forceValue; "
             "梁用 beamE/E,beamA/A,Iy,Iz,J,density,poissonRatio。单位 SI。"
             "组合结构把多个图元放进 primitives，重合节点会按 mergeTolerance 自动焊接共享。"),
         gt::ai::toolSchema(R"JSON({"required":["primitives"],"properties":{"name":{"type":"string"},"mergeTolerance":{"type":"number"},"primitives":{"type":"array","items":{"type":"object","required":["shape"],"properties":{"shape":{"type":"string","enum":["sphere","plane","disk","cylinder","cone","dome","torus","segment","polyline","circle","arc","helix"]},"element":{"type":"string","enum":["membrane","cable","bar","beam"],"description":"曲面缺省 membrane，曲线缺省 cable"},"edgeElement":{"type":"string","description":"曲面上叠加的边索/边梁，如 cable、beam"},"transform":{"type":"object","properties":{"origin":{"type":"array","items":{"type":"number"}},"rotate":{"type":"array","items":{"type":"number"},"description":"度"},"scale":{"type":"number"}}},"radius":{"type":"number"},"targetCount":{"type":"integer"},"subdivisions":{"type":"integer"},"sizeX":{"type":"number"},"sizeY":{"type":"number"},"divisionsX":{"type":"integer"},"divisionsY":{"type":"integer"},"radialDivisions":{"type":"integer"},"circumferentialDivisions":{"type":"integer"},"height":{"type":"number"},"axialDivisions":{"type":"integer"},"bottomRadius":{"type":"number"},"topRadius":{"type":"number"},"sweepDeg":{"type":"number"},"latDivisions":{"type":"integer"},"lonDivisions":{"type":"integer"},"majorRadius":{"type":"number"},"minorRadius":{"type":"number"},"majorDivisions":{"type":"integer"},"minorDivisions":{"type":"integer"},"start":{"type":"array","items":{"type":"number"}},"end":{"type":"array","items":{"type":"number"}},"points":{"type":"array","items":{"type":"array","items":{"type":"number"}}},"closed":{"type":"boolean"},"divisions":{"type":"integer"},"startDeg":{"type":"number"},"endDeg":{"type":"number"},"pitch":{"type":"number"},"turns":{"type":"number"},"divisionsPerTurn":{"type":"integer"},"E":{"type":"number"},"thickness":{"type":"number"},"density":{"type":"number"},"poissonRatio":{"type":"number"},"analysisType":{"type":"integer","enum":[0,1]},"forceValue":{"type":"number"},"initialStrain":{"type":"number"},"cableE":{"type":"number"},"cableA":{"type":"number"},"A":{"type":"number"},"beamE":{"type":"number"},"beamA":{"type":"number"},"Iy":{"type":"number"},"Iz":{"type":"number"},"J":{"type":"number"}}}}},"type":"object"})JSON")},
        [this, finishStructuralMutation](const QJsonObject& parameters) {
            if (!prepareModellingMutation(ModellingMutationImpact::StructuralInvalidating,
                                          QStringLiteral("AI 几何构造"),
                                          true)) {
                return gt::ai::toolError(QStringLiteral("操作已取消。"), QStringLiteral("user_cancelled"), false);
            }
            gt::templates::GeometryKitResult result;
            try {
                result = gt::templates::buildGeometry(guiModel_, parameters);
            } catch (const std::exception& exception) {
                discardLatestModellingUndoSnapshot();
                return gt::ai::ToolResult{
                    false,
                    QStringLiteral("几何构造时发生异常：%1").arg(QString::fromUtf8(exception.what())),
                    {}};
            } catch (...) {
                discardLatestModellingUndoSnapshot();
                return gt::ai::ToolResult{false, QStringLiteral("几何构造时发生未知异常。"), {}};
            }
            if (!result.ok) {
                discardLatestModellingUndoSnapshot();
                return gt::ai::ToolResult{false, result.message, result.data};
            }
            finishStructuralMutation();
            return gt::ai::ToolResult{true, result.message, result.data};
        });
}
