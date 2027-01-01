#include "MainWindow.h"
#include "AiSurfaceContacts.h"

#include "ai/tools/AiToolSharedHelpers.h"

#include "ai/AiToolHelpers.h"
#include "analysis/DrivenSimulationService.h"
#include "analysis/SectionOptimizationService.h"
#include "dialogs/SectionOptimizationMonitorDialog.h"
#include "analysis/DrivenContact.h"
#include "ui/UiLanguage.h"
#include "model/FormFindingResultApplier.h"
#include "model/MembraneDirectionFieldService.h"
#include "model/RealJointBuilder.h"
#include "model/FaceSelection.h"
#include "model/ContactPairPick.h"
#include "geometry/RollerGuide.h"
#include "io/ProjectFileService.h"
#include <QFileInfo>
#include "model/SectionLibraryService.h"

#include <QCoreApplication>
#include <QElapsedTimer>
#include <QHash>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QJsonValue>
#include <QMap>
#include <QPointer>
#include <QRegularExpression>
#include <QSet>

#include <algorithm>
#include <cmath>
#include <exception>
#include <limits>
#include <map>
#include <optional>
#include <set>
#include <vector>

namespace {

QJsonObject circularTubeSectionParameters(const QJsonObject& section) {
    QJsonObject parameters;
    parameters.insert(QStringLiteral("shape"), QStringLiteral("circular"));
    double outerDiameter = section.value(QStringLiteral("outerDiameter_m")).toDouble(0.0);
    if (!(outerDiameter > 0.0)) {
        outerDiameter = section.value(QStringLiteral("outerDiameterMm")).toDouble(0.0) * 1.0e-3;
    }
    double thickness = section.value(QStringLiteral("thickness_m")).toDouble(0.0);
    if (!(thickness > 0.0)) {
        thickness = section.value(QStringLiteral("thicknessMm")).toDouble(0.0) * 1.0e-3;
    }
    double innerDiameter = section.value(QStringLiteral("innerDiameter_m")).toDouble(-1.0);
    if (!(innerDiameter >= 0.0)) {
        innerDiameter = std::max(0.0, outerDiameter - 2.0 * thickness);
    }
    parameters.insert(QStringLiteral("outerDiameter"), std::max(0.0, outerDiameter));
    parameters.insert(QStringLiteral("innerDiameter"), std::clamp(innerDiameter, 0.0, std::max(0.0, outerDiameter)));
    return parameters;
}

QJsonObject circularSolidSectionParametersFromArea(double area) {
    QJsonObject parameters;
    parameters.insert(QStringLiteral("shape"), QStringLiteral("circular"));
    const double diameter = area > 0.0 && std::isfinite(area)
                                ? std::sqrt(4.0 * area / 3.14159265358979323846)
                                : 0.0;
    parameters.insert(QStringLiteral("outerDiameter"), diameter);
    parameters.insert(QStringLiteral("innerDiameter"), 0.0);
    return parameters;
}

gt::math::Matrix diagonalMatrix(int size, double diagonalValue) {
    if (size <= 0) {
        return gt::math::Matrix();
    }
    gt::math::Matrix matrix = gt::math::Matrix::Zero(size, size);
    for (int i = 0; i < size; ++i) {
        matrix(i, i) = diagonalValue;
    }
    return matrix;
}

QJsonObject driveTimeDefaults() {
    return {{"enabled", false}, {"duration", 1.}, {"timeStep", .001}, {"autoContactTimeStep", true},
            {"outputEveryNSteps", 1}, {"massDamping", 0.}, {"frictionMu", 0.}, {"smooth", true}};
}

QJsonObject driveTimeSettings(const QJsonObject &stored) {
    auto settings = driveTimeDefaults();
    for (auto it = stored.begin(); it != stored.end(); ++it)
        settings[it.key()] = it.value();
    return settings;
}

// Settings are in solver units so a read, edit and re-solve never applies
// degree or kPa conversion a second time.
QJsonObject drivenSettings(const gt::analysis::AnalysisTask &task) {
    const auto &o = task.drivenOptions;
    QJsonObject data = gt::ai::tools::solverOptionsToJson(o);
    data["name"] = task.name;
    data["driverMode"] = o.driverMode;
    data["stepCount"] = o.stepCount;
    data["dynamicDrive"] = driveTimeSettings(o.dynamicDrive);
    if (o.driverMode == "support" || o.returnToStart)
        data["returnToStart"] = o.returnToStart;
    if (o.driverMode == "support" || !o.contactOptions.isEmpty())
        data["contactOptions"] = o.contactOptions;
    data["considerGroundContact"] = o.considerGroundContact;
    data["activeLoadGroupIds"] = gt::ai::tools::intContainerToJson(o.activeLoadGroupIds);
    data["frictionMode"] = o.frictionMode;
    data["globalFrictionMu"] = o.globalFrictionMu;
    QJsonArray rows;
    if (o.driverMode == "joint") {
        for (const auto &r : o.drivenJointRanges)
            rows.append(QJsonObject{{"constraintId", r.constraintId}, {"jointType", r.jointType},
                                    {"coordinate", r.coordinate}, {"unit", r.coordinate == "angle" ? "rad" : "m"},
                                    {"startValue", r.startValue}, {"endValue", r.endValue},
                                    {"startStep", r.startStep}, {"endStep", r.endStep}});
        data["drivenJointRanges"] = rows;
    } else if (o.driverMode == "support") {
        for (const auto &r : o.drivenSupportRanges)
            rows.append(QJsonObject{{"constraintId", r.constraintId},
                                    {"displacement", QJsonArray{r.displacement.x(), r.displacement.y(), r.displacement.z()}},
                                    {"startStep", r.startStep}, {"endStep", r.endStep}});
        data["drivenSupportRanges"] = rows;
    } else if (o.driverMode == "air") {
        data["airDriveMode"] = o.airDriveMode;
        for (const auto &r : o.drivenInflationRanges) {
            const auto closure = r.closureMode == gt::model::InflationClosureMode::AutoPlanarCap
                                     ? "auto_planar_cap" : "closed_surface";
            rows.append(QJsonObject{{"loadId", r.loadId}, {"chamberId", r.chamberId},
                                    {"targetMembraneElementIds", gt::ai::tools::intContainerToJson(r.targetMembraneElementIds)},
                                    {"closureMode", closure}, {"externalPressure", r.externalPressure},
                                    {"gasTemperature", r.gasTemperature}, {"volumeRegularization", r.volumeRegularization},
                                    {"reverseDirection", r.reverseDirection}, {"pressureUnit", "Pa"},
                                    {"startVolumeDelta", r.startVolumeDelta}, {"endVolumeDelta", r.endVolumeDelta},
                                    {"startGaugePressure", r.startGaugePressure}, {"endGaugePressure", r.endGaugePressure},
                                    {"startStep", r.startStep}, {"endStep", r.endStep}});
        }
        data["drivenInflationRanges"] = rows;
    } else {
        for (const auto &r : o.drivenElementRanges)
            rows.append(QJsonObject{{"elementId", r.elementId}, {"segmentIndex", r.segmentIndex},
                                    {"startDelta", r.startDelta}, {"endDelta", r.endDelta},
                                    {"startStep", r.startStep}, {"endStep", r.endStep}});
        data["drivenElementRanges"] = rows;
    }
    return data;
}

QJsonObject drivenTaskData(const gt::analysis::AnalysisTask &task) {
    QJsonObject data = drivenSettings(task);
    auto settings = data.value("contactOptions").toObject();
    if (settings.contains("surfaceContacts")) {
        settings["surfaceContacts"]=gt::ai::surfaces::editableRows(settings.value("surfaceContacts").toArray());
        data["contactOptions"]=settings;
    }
    data["taskId"] = task.id;
    data["status"] = task.runtimeStatus;
    data["hasResult"] = task.hasResult;
    data["solverOptions"] = gt::ai::tools::solverOptionsToJson(task.drivenOptions);
    data["targetElementIds"] = gt::ai::tools::intContainerToJson(task.drivenOptions.targetElementIds);
    return data;
}

// The registry accepts numeric strings. Convert only fields declared numeric
// by this tool, including ranges and vectors, before using QJsonValue::toDouble.
QJsonValue drivenNumbers(const QJsonValue &value, const QJsonObject &schema) {
    if (value.isObject()) {
        auto object = value.toObject();
        const auto fields = schema["properties"].toObject();
        for (auto it = object.begin(); it != object.end(); ++it)
            it.value() = drivenNumbers(it.value(), fields[it.key()].toObject());
        return object;
    }
    if (value.isArray()) {
        QJsonArray converted;
        for (const auto &item : value.toArray())
            converted.append(drivenNumbers(item, schema["items"].toObject()));
        return converted;
    }
    const auto type = schema["type"].toString();
    if (value.isString() && (type == "integer" || type == "number")) {
        bool ok = false;
        const double number = value.toString().toDouble(&ok);
        if (ok && std::isfinite(number)) return number;
    }
    return value;
}

QString legacyDriveContactError(const QJsonObject& options, const gt::model::GuiModel& model) {
    if (options.isEmpty()) return {};
    try {
        gt::analysis::validateDrivenContactOptions(options);
    } catch (const std::exception& e) {
        return QString::fromUtf8(e.what());
    }
    const auto problem=gt::model::checkFaceReferences(model,options);
    if (!problem.isEmpty()) return problem;
    for (const auto& raw : options["surfaceContacts"].toArray()) {
        const auto row = raw.toObject();
        if (!model.findGeneralizedNode(row["masterBody"].toInt()) ||
            !model.findGeneralizedNode(row["slaveBody"].toInt()))
            return gt::ui::isEnglish() ? "Unknown contact body." : "找不到接触面所在刚体。";
    }
    for (const auto& raw : options["pulleys"].toArray()) {
        const int id = raw.toObject()["elementId"].toInt();
        const auto* e = model.findElement(id);
        if (!e || !gt::model::isLineElement(*e) || !gt::model::isCableRole(e->role) ||
            (e->subnodeIds.size() != 3 && e->subnodeIds.size() != 5))
            return (gt::ui::isEnglish() ? QString("Select an A-C-B or D-A-C-B-E cable for pulley #%1.") :
                                         QString("滑轮索 #%1 须为 A–C–B 或 D–A–C–B–E 连续索。")).arg(id);
    }
    return {};
}

} // namespace

void MainWindow::registerAiAnalysisCreationTools() {
    auto toJsonArray = [](const auto& values) {
        return gt::ai::tools::intContainerToJson(values);
    };
    auto toIntVector = [](const QJsonArray& array) {
        return gt::ai::tools::intVectorFromJsonArray(array);
    };
    auto loadGroupCandidatesJson = [this]() {
        return gt::ai::tools::loadGroupCandidatesJson(guiModel_);
    };
    auto applySolverOptionsFromJson = [](auto& options, const QJsonObject& object) {
        gt::ai::tools::applySolverOptionsFromJson(options, object);
    };
    auto solverOptionsToJson = [](const auto& options) {
        return gt::ai::tools::solverOptionsToJson(options);
    };

    aiToolRegistry_.registerTool(
        {QStringLiteral("analysis.create_static_task"),
         QStringLiteral("创建静力分析任务。用于静力分析、荷载响应、位移/内力/应力结果；不要用于找形，也不要替代 design.run_workflow。荷载字段：activeLoadGroupIds 和 steppedLoadGroupIds 使用明确荷载组 id；可选 loadFactors [{loadGroupId,factor}] 表示荷载组合系数，温度荷载也按荷载组参与组合。"),
         gt::ai::toolSchema(R"JSON({"properties":{"name":{"type":"string"},"activeLoadGroupIds":{"type":"array","items":{"type":"integer"}},"loadFactors":{"type":"array","items":{"type":"object","required":["loadGroupId","factor"],"properties":{"loadGroupId":{"type":"integer"},"factor":{"type":"number"}}}},"considerLoads":{"type":"boolean"},"considerSelfWeight":{"type":"boolean"},"considerGroundContact":{"type":"boolean"},"loadSteppingEnabled":{"type":"boolean"},"stepCount":{"type":"integer"},"steppedLoadGroupIds":{"type":"array","items":{"type":"integer"}},"frictionMode":{"type":"string","enum":["disabled","enabled"]},"globalFrictionMu":{"type":"number"},"solverAlgorithm":{"type":"string","enum":["improved_lm","damped_newton","lm_unit_damping","lm_membrane","lm","lm_x","lm_qr","broyden"],"description":"默认 improved_lm；梁与长索混合模型用 damped_newton 或 lm_unit_damping；含 type0 索用 lm_membrane"},"autoResidualTolerance":{"type":"boolean"},"residualTolerance":{"type":"number"},"stepTolerance":{"type":"number"},"maxIterations":{"type":"integer"}},"type":"object"})JSON")},
        [this, toJsonArray, toIntVector, loadGroupCandidatesJson, applySolverOptionsFromJson, solverOptionsToJson](const QJsonObject& parameters) {
            const int id = gt::analysis::nextTaskId(analysisTaskState_);
            gt::analysis::AnalysisTask task = gt::analysis::makeStaticTask(
                id,
                parameters.value(QStringLiteral("name")).toString().trimmed().isEmpty()
                                                ? QStringLiteral("AI 静力分析 %1").arg(id)
                    : parameters.value(QStringLiteral("name")).toString().trimmed());
            applySolverOptionsFromJson(task.options, parameters);
            task.options.activeLoadGroupIds = toIntVector(parameters.value(QStringLiteral("activeLoadGroupIds")).toArray());
            for (const QJsonValue& value : parameters.value(QStringLiteral("loadFactors")).toArray()) {
                const QJsonObject object = value.toObject();
                gt::analysis::FormFindingOptions::LoadGroupFactor factor;
                factor.loadGroupId = object.value(QStringLiteral("loadGroupId")).toInt();
                factor.factor = object.value(QStringLiteral("factor")).toDouble(1.0);
                if (factor.loadGroupId > 0) {
                    task.options.loadGroupFactors.push_back(factor);
                    if (std::find(task.options.activeLoadGroupIds.begin(),
                                  task.options.activeLoadGroupIds.end(),
                                  factor.loadGroupId) == task.options.activeLoadGroupIds.end()) {
                        task.options.activeLoadGroupIds.push_back(factor.loadGroupId);
                    }
                }
            }
            task.options.considerLoads = parameters.contains(QStringLiteral("considerLoads"))
                                             ? parameters.value(QStringLiteral("considerLoads")).toBool(false)
                                             : !task.options.activeLoadGroupIds.empty();
            task.options.considerSelfWeight = parameters.value(QStringLiteral("considerSelfWeight")).toBool(false);
            if (task.options.considerLoads && task.options.activeLoadGroupIds.empty()) {
                QJsonObject data;
                data.insert(QStringLiteral("availableLoadGroups"), loadGroupCandidatesJson());
                data.insert(QStringLiteral("usage"),
                            QStringLiteral("Specify activeLoadGroupIds explicitly according to the requested load case. Query load.query_groups first when needed."));
                return gt::ai::ToolResult{false,
                                          QStringLiteral("Static analysis requested loads, but no load group was selected."),
                                          data};
            }
            task.options.considerGroundContact = parameters.value(QStringLiteral("considerGroundContact")).toBool(guiModel_.groundContactOptions().enabled);
            task.options.considerLoads = task.options.considerLoads && !task.options.activeLoadGroupIds.empty();
            task.staticResult.loadSteppingEnabled = parameters.value(QStringLiteral("loadSteppingEnabled")).toBool(false);
            task.staticResult.stepCount = parameters.value(QStringLiteral("stepCount")).toInt(task.staticResult.loadSteppingEnabled ? 5 : 1);
            task.staticResult.steppedLoadGroupIds =
                toIntVector(parameters.value(QStringLiteral("steppedLoadGroupIds")).toArray());
            if (task.staticResult.loadSteppingEnabled
                && task.staticResult.steppedLoadGroupIds.empty()
                && task.options.considerLoads) {
                task.staticResult.steppedLoadGroupIds = task.options.activeLoadGroupIds;
            }
            task.staticResult.steppedLoadGroupId = task.staticResult.steppedLoadGroupIds.empty() ? 0 : task.staticResult.steppedLoadGroupIds.front();
            task.staticResult.frictionMode = gt::analysis::normalizedStaticFrictionMode(parameters.value(QStringLiteral("frictionMode")).toString(QStringLiteral("disabled")));
            task.staticResult.globalFrictionMu = std::max(0.0, parameters.value(QStringLiteral("globalFrictionMu")).toDouble(0.0));
            analysisTaskState_.tasks.push_back(task);
            refreshTaskTreeView();
            markProjectDirty();
            QJsonObject data;
            data.insert(QStringLiteral("taskId"), id);
            data.insert(QStringLiteral("name"), task.name);
            data.insert(QStringLiteral("considerLoads"), task.options.considerLoads);
            data.insert(QStringLiteral("activeLoadGroupIds"), toJsonArray(task.options.activeLoadGroupIds));
            QJsonArray loadFactors;
            for (const gt::analysis::FormFindingOptions::LoadGroupFactor& factor : task.options.loadGroupFactors) {
                QJsonObject item;
                item.insert(QStringLiteral("loadGroupId"), factor.loadGroupId);
                item.insert(QStringLiteral("factor"), factor.factor);
                loadFactors.push_back(item);
            }
            data.insert(QStringLiteral("loadFactors"), loadFactors);
            data.insert(QStringLiteral("loadSteppingEnabled"), task.staticResult.loadSteppingEnabled);
            data.insert(QStringLiteral("steppedLoadGroupIds"), toJsonArray(task.staticResult.steppedLoadGroupIds));
            data.insert(QStringLiteral("solverOptions"), solverOptionsToJson(task.options));
            return gt::ai::ToolResult{true, QStringLiteral("Static task created."), data};
        });

    aiToolRegistry_.registerTool(
        {"geometry.create_roller_guide","选择移动端和固定端两份 IGES 图纸，新建带通用面面接触的滚轮导轨装配工程。只写新文件，另用 project.open 打开。默认 −Z 加载。",
         gt::ai::toolSchema(R"JSON({"type":"object","required":["upperFile","lowerFile","path"],"properties":{
            "upperFile":{"type":"string"},"lowerFile":{"type":"string"},"path":{"type":"string"},
            "bistable":{"type":"boolean"},"downward":{"type":"boolean"},"stepCount":{"type":"integer"},
            "contactK":{"type":"number"},"mu":{"type":"number"},"stiffness":{"type":"number"},"tension":{"type":"number"},
            "designTension":{"type":"number"},"referenceMm":{"type":"number"},"samples":{"type":"integer"},
            "cableEA":{"type":"number","description":"钢索 EA (N)"},"springKA":{"type":"number","description":"A 端压簧 N/m，0 为按组件刚度反算"},
            "springKB":{"type":"number","description":"B 端压簧 N/m，0 为按组件刚度反算"},
            "springMass":{"type":"number","description":"单簧质量 kg"},"endMass":{"type":"number","description":"单端压盘与螺杆质量 kg"},
            "upperMass":{"type":"number"},"lowerMass":{"type":"number"},"pulleyMm":{"type":"number"},"rollerMm":{"type":"number"},
            "input":{"type":"string","enum":["force","energy","center"]},"interpolation":{"type":"string","enum":["linear","pchip","spline"]},
            "points":{"type":"array","items":{"type":"array","items":{"type":"number"}}},"returnToStart":{"type":"boolean"},
            "autoContacts":{"type":"boolean"},"initialTravelMm":{"type":"number","minimum":0},"fixedDofs":{"type":"array","items":{"type":"boolean"}},
            "driveDofs":{"type":"array","items":{"type":"boolean"}}
         }})JSON")},
        [](const QJsonObject& p)->gt::ai::ToolResult {
            auto t=gt::geometry::guideDefaults(p["bistable"].toBool());
            for(auto it=p.begin();it!=p.end();++it) {
                if(it.key()=="path" || it.key()=="returnToStart" || it.key()=="bistable") continue;
                if((t.contains(it.key()) && it.key()!="halfSpanMm") || it.key()=="upperFile" || it.key()=="lowerFile")
                    t[it.key()]=it.value();
                else return gt::ai::toolError("未知装配参数 " + it.key(),"invalid_parameters",true);
            }
            const auto path=p["path"].toString();
            if(!path.endsWith(".cgcs",Qt::CaseInsensitive) || QFileInfo::exists(path))
                return gt::ai::toolError("请指定尚不存在的 .cgcs 文件。","invalid_parameters",true);
            try {
                gt::io::ProjectWorkspace ws;
                auto task=gt::geometry::buildGuide(ws.modellingModel,t);
                task.drivenOptions.returnToStart=p["returnToStart"].toBool(true);

                ws.analysisTaskState.tasks={task};
                QString error;
                if(!gt::io::ProjectFileService::saveProjectWorkspace(path,ws,&error))
                    return gt::ai::toolError(error,"file_access_failed",false);
                return {true,"已新建滚轮导轨工程。",QJsonObject{{"path",path},{"taskId",1}}};
            } catch(const std::exception& e) {
                return gt::ai::toolError(QString::fromUtf8(e.what()),"invalid_parameters",true);
            }
        });
    aiToolRegistry_.registerTool(
        {"analysis.contact_faces","查询模型中的命名面和三角面数。给出 bodyId 和 triangle，识别平面、圆柱、球、挤出面或网格。triangle 从 0 开始。",
         gt::ai::toolSchema(R"JSON({"type":"object","additionalProperties":false,"properties":{"bodyId":{"type":"integer","minimum":1},"triangle":{"type":"integer","minimum":0}}})JSON")},
        [this](const QJsonObject& p)->gt::ai::ToolResult {
            for(const auto& key:p.keys())
                if(key!="bodyId" && key!="triangle")
                    return gt::ai::toolError("未知选面参数 " + key,"invalid_parameters",true);
            if((p.contains("bodyId") && p["bodyId"].toInt()<=0) ||
               (p.contains("triangle") && (!p.contains("bodyId") || p["triangle"].toInt(-1)<0)))
                return gt::ai::toolError("请指定有效的 bodyId，triangle 从 0 开始。","invalid_parameters",true);
            auto* m=analysisBaselineModel();
            if(!m) m=&guiModel_;
            QJsonArray bodies;
            try {
                for(const auto& b:m->generalizedNodes()) {
                    if(b.meshFaces.empty() || (p.contains("bodyId") && b.id!=p["bodyId"].toInt())) continue;
                    QJsonArray surfaces;
                    for(auto part:b.meshParts) for(auto v:part.toObject()["contactFaces"].toArray()) {
                        const auto f=v.toObject();
                        auto ids=f["triangles"].toArray();
                        if(ids.empty()) continue;
                        const int id=ids.at(ids.size()/2).toInt(-1);
                        if(id<0 || id>=int(b.meshFaces.size())) continue;
                        auto desc=gt::model::surfaceDescription(b,id);
                        desc["name"]=f["name"];
                        desc["triangle"]=id;
                        desc["part"]=part.toObject().value("name");
                        surfaces.append(desc);
                    }
                    QJsonObject body{{"bodyId",b.id},{"name",b.name},{"triangleCount",int(b.meshFaces.size())},{"faces",surfaces}};
                    if(p.contains("triangle")) {
                        const int id=p["triangle"].toInt(-1);
                        if(id<0 || id>=int(b.meshFaces.size()))
                            return gt::ai::toolError("三角形编号越界。","invalid_parameters",true);
                        body["selected"]=gt::model::surfaceDescription(b,id);
                    }
                    bodies.append(body);
                }
            } catch(const std::exception& e) {
                return gt::ai::toolError(QString::fromUtf8(e.what()),"invalid_parameters",true);
            }
            if(p.contains("bodyId") && bodies.isEmpty())
                return gt::ai::toolError("找不到具有有效网格的刚体。","invalid_parameters",true);
            return {true,"已读取接触面。",QJsonObject{{"bodies",bodies}}};
        });
    auto drivenSchema = gt::ai::toolSchema(R"JSON({
        "type":"object",
        "properties":{
            "name":{"type":"string"},
            "driverMode":{"type":"string","enum":["line","air","joint","support"]},
            "airDriveMode":{"type":"string","enum":["volume_delta","pressure"]},
            "stepCount":{"type":"integer","description":"2..1000 or 2..10001 for support. Defaults to 5. Joint and support infer maximum specified endStep."},
            "returnToStart":{"type":"boolean","description":"Support mode. Reverse after reaching the target. Quasi-static: 2 * stepCount frames. Dynamic: elapsed time = 2 * duration."},
            "dynamicDrive":{"type":"object","description":"Enable inertia for line, air, joint or support drives. Nested updates preserve other settings. Sliding cables are available in line and support mode.","properties":{
                "enabled":{"type":"boolean","description":"Default false for quasi-static equilibrium."},
                "duration":{"type":"number","description":"One-way duration in seconds, positive. Default 1."},
                "timeStep":{"type":"number","description":"Requested maximum integration step in seconds, > 0 and <= duration. Default 0.001."},
                "autoContactTimeStep":{"type":"boolean","description":"Automatically subdivide time steps for contact accuracy. Default true. Set false to disable refinement while retaining contact forces."},
                "outputEveryNSteps":{"type":"integer","description":"Save every N outer time steps, independent of internal contact substeps. Positive, default 1."},
                "massDamping":{"type":"number","description":"Nonnegative mass-proportional damping in 1/s. Default 0."},
                "frictionMu":{"type":"number","minimum":0,"maximum":10,"description":"Ground and automatic rigid contact friction coefficient, default 0. Explicit face coefficients take priority. Independent of cable slip."},
                "smooth":{"type":"boolean","description":"Use a quintic transition. Default true."}
            }},
            "contactOptions":{"type":"object","description":"Line or support mode. Supply complete surfaceContacts and pulleys. Use {} to clear task settings. Model-level definitions take priority. SI units.","properties":{
                "pulleys":{"type":"array","items":{"type":"object","required":["elementId","radius"],"properties":{
                    "elementId":{"type":"integer","description":"Three-site A-C-B or five-site D-A-C-B-E cable with centre C"},"radius":{"type":"number"},"side":{"type":"integer"},"plane":{"type":"string","enum":["XY","XZ","YX","YZ","ZX","ZY"]}
                }}}
            }},
            "drivenElementRanges":{"type":"array","description":"driverMode=line 时必填","items":{"type":"object","required":["elementId"],"properties":{"elementId":{"type":"integer"},"segmentIndex":{"type":"integer","minimum":0,"description":"启用连续索摩擦时为收放索段，按子节点顺序从 1 起算。省略或 0 表示入口第 1 段。关闭时驱动整根索。"},"startDelta":{"type":"number","description":"相对基准原长的变化量，m"},"endDelta":{"type":"number"},"startStep":{"type":"integer"},"endStep":{"type":"integer"}}}},
            "drivenInflationRanges":{"type":"array","description":"driverMode=air 时必填","items":{"type":"object","properties":{"loadId":{"type":"integer"},"chamberId":{"type":"integer"},"targetGasChamberSeedElementId":{"type":"integer"},"targetGasChamberSeedElementIds":{"type":"array","items":{"type":"integer"}},"targetMembraneElementId":{"type":"integer"},"targetMembraneElementIds":{"type":"array","items":{"type":"integer"}},"startVolumeDelta":{"type":"number"},"endVolumeDelta":{"type":"number"},"startGaugePressure":{"type":"number"},"endGaugePressure":{"type":"number"},"pressureUnit":{"type":"string","enum":["Pa","kPa"]},"externalPressure":{"type":"number"},"gasTemperature":{"type":"number"},"volumeRegularization":{"type":"number"},"closureMode":{"type":"string","enum":["closed_surface","auto_planar_cap"]},"reverseDirection":{"type":"boolean"},"startStep":{"type":"integer"},"endStep":{"type":"integer"}}}},
            "activeLoadGroupIds":{"type":"array","items":{"type":"integer"}},
            "considerGroundContact":{"type":"boolean"},
            "frictionMode":{"type":"string","enum":["disabled","enabled"],"description":"线驱动或支座驱动下启用连续索过节点、滑轮的摩擦滑移。可配合动力效应与接触。"},
            "globalFrictionMu":{"type":"number","minimum":0,"description":"连续索摩擦系数，与接触对 mu、动力接触 frictionMu 分别设置。"},
            "solverAlgorithm":{"type":"string","enum":["improved_lm","damped_newton","lm_unit_damping","lm_membrane","lm","lm_x","lm_qr","broyden"],"description":"默认 improved_lm；梁与长索混合模型用 damped_newton 或 lm_unit_damping；含 type0 索用 lm_membrane"},
            "autoResidualTolerance":{"type":"boolean"},
            "residualTolerance":{"type":"number"},
            "stepTolerance":{"type":"number"},
            "maxIterations":{"type":"integer"},
            "drivenJointRanges":{"type":"array","description":"Relative revolute angle (rad unless unit is deg), or prismatic translation (m). Read joint type from constraintId.","items":{"type":"object","required":["constraintId","endValue"],"properties":{"constraintId":{"type":"integer"},"jointType":{"type":"string","enum":["revolute","prismatic"]},"coordinate":{"type":"string","enum":["angle","translation"]},"unit":{"type":"string","enum":["rad","deg","m"]},"startValue":{"type":"number"},"endValue":{"type":"number"},"startStep":{"type":"integer"},"endStep":{"type":"integer"}}}},
            "drivenSupportRanges":{"type":"array","description":"Support displacement in fixed world axes [x,y,z] in m.","items":{"type":"object","required":["constraintId","displacement"],"properties":{"constraintId":{"type":"integer"},"displacement":{"type":"array","items":{"type":"number"},"minItems":3,"maxItems":3},"startStep":{"type":"integer"},"endStep":{"type":"integer"}}}},
            "initialLambda":{"type":"number"},
            "lambdaFactor":{"type":"number"},
            "maxLambda":{"type":"number"},
            "minLambda":{"type":"number"},
            "finiteDifferenceStep":{"type":"number"}
        }
    })JSON");
    {
        auto fields=drivenSchema.value("properties").toObject();
        fields["contactOptions"]=gt::ai::surfaces::addSchema(fields.value("contactOptions").toObject());
        drivenSchema["properties"]=fields;
    }
    const auto writeDriven = [this, toIntVector, applySolverOptionsFromJson, drivenSchema](
                                 const QJsonObject &input, bool editing) -> gt::ai::ToolResult {
        const auto invalid = [](const QString &message) {
            return gt::ai::toolError(message, "invalid_parameters", true);
        };
        auto changes = drivenNumbers(input, drivenSchema).toObject();
        gt::analysis::AnalysisTask *existing = nullptr;
        QJsonObject parameters;
        if (editing) {
            const int taskId = changes.take("taskId").toVariant().toInt();
            existing = findAnalysisTask(taskId);
            if (!existing || existing->typeKey != "drivensimulation")
                return invalid("Select a driven simulation by taskId.");
            if (existing->runtimeStatus == "running")
                return invalid("Cannot edit a running driven task.");
            if (changes.isEmpty())
                return invalid("Specify at least one setting to update.");
            for (const auto &key : changes.keys())
                if (!drivenSchema["properties"].toObject().contains(key))
                    return invalid("Unknown driven task setting: " + key);
            parameters = drivenSettings(*existing);
        }
        const auto *model = analysisBaselineModel();
        if (!model)
            return invalid("No analysis model is available.");
        const auto requestedContacts=changes.value("contactOptions").toObject();
        for (const auto key : {"surfaceContacts","pulleys"}) {
            if (model->modelContactOptions().contains(key) && requestedContacts.contains(key) &&
                requestedContacts.value(key)!=model->modelContactOptions().value(key))
                return invalid("模型已有对应的接触或滑轮定义，请用 model.set_contacts 修改，当前任务自动继承。");
        }
        const QString driverMode = changes.value("driverMode").toString(parameters.value("driverMode").toString("line"))
                                       .trimmed().toLower();
        const QMap<QString, QString> rangeKeys{{"line", "drivenElementRanges"}, {"air", "drivenInflationRanges"},
                                               {"joint", "drivenJointRanges"}, {"support", "drivenSupportRanges"}};
        if (!rangeKeys.contains(driverMode))
            return invalid("Select line, air, joint or support as driverMode.");
        if (editing && driverMode != "air" && changes.contains("airDriveMode"))
            return invalid("Set airDriveMode only on an air-driven task.");
        for (auto it = rangeKeys.cbegin(); it != rangeKeys.cend(); ++it) {
            if (it.key() != driverMode && changes.contains(it.value()))
                return invalid(it.value() + " is incompatible with driverMode=" + driverMode);
        }
        if (existing && driverMode != existing->drivenOptions.driverMode) {
            if (!changes.contains(rangeKeys[driverMode]))
                return invalid("Supply new ranges when changing driverMode.");
            parameters.remove("airDriveMode");
            if (driverMode != "line" && driverMode != "support") {
                parameters.remove("frictionMode");
                parameters.remove("globalFrictionMu");
                parameters.remove("contactOptions");
            }
            parameters.remove("returnToStart");
        }
        if (existing && driverMode == "air" && changes.contains("airDriveMode") &&
            changes["airDriveMode"].toString().trimmed().toLower() != existing->drivenOptions.airDriveMode &&
            !changes.contains("drivenInflationRanges"))
            return invalid("Supply new drivenInflationRanges when changing airDriveMode.");
        // Time settings support a partial patch. Keep explicit false/zero values,
        // and reject malformed fields before replacing an existing solved task.
        auto timing = driveTimeSettings(parameters.value("dynamicDrive").toObject());
        if (changes.contains("dynamicDrive")) {
            if (!changes.value("dynamicDrive").isObject())
                return invalid("dynamicDrive must be an object.");
            const auto patch = changes.value("dynamicDrive").toObject();
            const auto allowed = driveTimeDefaults();
            for (auto it = patch.begin(); it != patch.end(); ++it) {
                if (!allowed.contains(it.key()))
                    return invalid("Unknown dynamicDrive field: " + it.key());
                timing[it.key()] = it.value();
            }
        }
        if (!timing["enabled"].isBool() || !timing["smooth"].isBool())
            return invalid("dynamicDrive.enabled and smooth must be booleans.");
        if (!timing["autoContactTimeStep"].isBool())
            return invalid("dynamicDrive.autoContactTimeStep must be a boolean.");
        const auto duration = timing.value("duration").toDouble();
        const auto dt = timing.value("timeStep").toDouble();
        const auto damping = timing.value("massDamping").toDouble(-1.);
        if (!(std::isfinite(duration) && duration > 0. && dt > 0. && dt <= duration))
            return invalid("Set 0 < dynamicDrive.timeStep <= dynamicDrive.duration in seconds.");
        if (!(std::isfinite(damping) && damping >= 0.))
            return invalid("dynamicDrive.massDamping must be a nonnegative number in 1/s.");
        const double contactMu = timing.value("frictionMu").toDouble(-1.);
        if (!(contactMu >= 0. && contactMu <= 10.))
            return invalid("dynamicDrive.frictionMu must be a number from 0 to 10.");
        if (timing.value("outputEveryNSteps").toInt() < 1)
            return invalid("dynamicDrive.outputEveryNSteps must be a positive integer.");
        for (auto it = changes.constBegin(); it != changes.constEnd(); ++it)
            parameters[it.key()] = it.value();
        const auto rows = parameters.value(rangeKeys[driverMode]).toArray();
        int inferred = 0;
        for (const auto &row : rows)
            inferred = std::max(inferred, row.toObject()["endStep"].toInt());
        const bool inferSteps = (driverMode == "joint" || driverMode == "support") && inferred > 0;
        const int stepCount = parameters.value("stepCount").toInt(inferSteps ? std::max(2, inferred) : 5);
        const int maxSteps = driverMode == "support" ? 10001 : 1000;
        if (stepCount < 2 || stepCount > maxSteps)
            return invalid(QString("stepCount must be an integer from 2 to %1.").arg(maxSteps));
        const bool cableMode = driverMode == "line" || driverMode == "support";
        if (!cableMode && changes.contains("contactOptions"))
            return invalid("Use driverMode=line or support to set contactOptions.");
        if (driverMode != "support" && changes.contains("returnToStart"))
            return invalid("Use driverMode=support to set returnToStart.");
        if ((changes.contains("contactOptions") && !changes.value("contactOptions").isObject()) ||
            (changes.contains("returnToStart") && !changes.value("returnToStart").isBool()))
            return invalid("contactOptions must be an object and returnToStart must be a boolean.");
        if (timing.value("enabled").toBool()) {
            const int legs = parameters.value("returnToStart").toBool() ? 2 : 1;
            const int stride = timing.value("outputEveryNSteps").toInt();
            if (!std::isfinite(duration * legs) || duration / dt > 1000000.)
                return invalid("Keep total time finite and each leg within 1000000 integration steps.");
            // The output grid continues across the reversal. Retain the turning
            // point separately if it falls between two output times.
            const int count = std::max(1, int(std::ceil(duration / dt - 1.e-10)));
            const int frames = 2 + (count * legs - 1) / stride + (legs == 2 && count % stride != 0);
            if (frames > 100000)
                return invalid("Increase dynamicDrive.outputEveryNSteps to keep at most 100000 saved frames.");
            for (const auto &entry : rows) {
                const auto range = entry.toObject();
                if (range.value("startStep").toInt(1) >= range.value("endStep").toInt(stepCount))
                    return invalid("Dynamic drive ranges require startStep < endStep.");
            }
        }
        auto contact = parameters.value("contactOptions").toObject();
        if (changes.contains("contactOptions")) {
            for(const auto& field:contact.keys())
                if(field!="surfaceContacts" && field!="pulleys")
                    return invalid("未知接触参数 " + field);
            if (contact.contains("surfaceContacts")) {
                const auto prior=existing ? existing->drivenOptions.contactOptions.value("surfaceContacts").toArray()
                                          : QJsonArray{};
                try {
                    contact["surfaceContacts"]=gt::ai::surfaces::resolve(*model,contact.value("surfaceContacts"),prior);
                } catch (const std::exception& e) {return invalid(QString::fromUtf8(e.what()));}
            }
        }
        if (cableMode) {
            const auto error = legacyDriveContactError(contact, *model);
            if (!error.isEmpty()) return invalid(error);
        }
        const QString airDriveMode = parameters.value("airDriveMode").toString("volume_delta").trimmed().toLower();
        const QString frictionMode = parameters.contains("frictionMode")
            ? parameters.value("frictionMode").toString().trimmed().toLower() : QStringLiteral("disabled");
        if (frictionMode != "disabled" && frictionMode != "enabled")
            return invalid("frictionMode must be enabled or disabled.");
        const bool frictionEnabled = frictionMode == "enabled";
        if (frictionEnabled && !cableMode)
            return invalid("Use driverMode=line or support for sliding cable friction.");
        if (frictionEnabled && std::none_of(model->elements().begin(), model->elements().end(),
                                            gt::analysis::isDrivenFrictionSegmentCable))
            return invalid("Sliding friction requires a continuous type 1 cable with at least three sites.");
        const double mu = parameters.contains("globalFrictionMu") ? parameters.value("globalFrictionMu").toDouble(-1.) : 0.;
        if (!std::isfinite(mu) || mu < 0.)
            return invalid("globalFrictionMu must be finite and nonnegative.");
        if (parameters.contains("maxIterations") && parameters["maxIterations"].toInt() <= 0)
            return invalid("maxIterations must be positive.");
        for (const auto *key : {"residualTolerance", "stepTolerance", "initialLambda", "lambdaFactor",
                                "maxLambda", "minLambda", "finiteDifferenceStep"}) {
            if (parameters.contains(key) && !(parameters[key].toDouble() > 0.))
                return invalid(QString("%1 must be positive.").arg(key));
        }

        // Build locally. An invalid partial update must leave the old settings,
        // solved frames and currently selected task intact.
        const int id = existing ? existing->id : gt::analysis::nextTaskId(analysisTaskState_);
        QString name = parameters.value("name").toString().trimmed();
        if (name.isEmpty())
            name = QStringLiteral("AI 驱动模拟 %1").arg(id);
        auto task = gt::analysis::makeDrivenSimulationTask(id, name);
        auto &options = task.drivenOptions;
        if (existing) {
            options.baseTaskSourceKey = existing->drivenOptions.baseTaskSourceKey;
            options.baseTaskId = existing->drivenOptions.baseTaskId;
            options.baseTaskName = existing->drivenOptions.baseTaskName;
            options.considerSelfWeight = existing->drivenOptions.considerSelfWeight;
            options.useCasadi = existing->drivenOptions.useCasadi;
            options.membraneHomotopyFactors = existing->drivenOptions.membraneHomotopyFactors;
        }
        options.driverMode = driverMode;
        options.dynamicDrive = timing;
        options.contactOptions = contact;
        options.returnToStart = parameters.value("returnToStart").toBool();
        options.stepCount = stepCount;
        options.considerGroundContact = parameters.value("considerGroundContact").toBool(false);
        options.frictionMode = frictionMode;
        options.globalFrictionMu = mu;
        for (const auto &entry : parameters.value("activeLoadGroupIds").toArray()) {
            const int group = entry.toInt();
            if (group <= 0 || !model->findLoadGroup(group))
                return invalid(QString("Unknown load group id %1.").arg(group));
        }
        options.activeLoadGroupIds = toIntVector(parameters.value("activeLoadGroupIds").toArray());
        applySolverOptionsFromJson(options, parameters);
        if (options.lambdaFactor <= 1. || options.minLambda > options.initialLambda ||
            options.initialLambda >= options.maxLambda)
            return invalid("Use lambdaFactor > 1 and minLambda <= initialLambda < maxLambda.");
        QJsonArray chamberVolumes;
        if (driverMode == "joint" || driverMode == "support") {
            if (rows.isEmpty())
                return invalid(rangeKeys[driverMode] + " must be a non-empty array.");
            QSet<int> seen;
            for (const auto &row : rows) {
                const auto data = row.toObject();
                const int constraintId = data["constraintId"].toInt();
                const auto *constraint = model->findConstraint(constraintId);
                if (!constraint || constraintId <= 0 || seen.contains(constraintId))
                    return invalid(QString("Unknown or duplicate constraintId %1.").arg(constraintId));
                seen.insert(constraintId);
                const int first = data.value("startStep").toInt(1);
                const int last = data.value("endStep").toInt(stepCount);
                if (first < 1 || last < first || last > stepCount)
                    return invalid("Expected 1 <= startStep <= endStep <= stepCount.");
                const auto type = constraint->type.trimmed().toLower();
                if (driverMode == "support") {
                    const auto values = data["displacement"].toArray();
                    if (type != "support" || constraint->subnodeIds.empty() || values.size() != 3)
                        return invalid("Select a support and provide displacement [x,y,z] in metres.");
                    gt::math::Vector3 delta;
                    for (int axis = 0; axis < 3; ++axis) {
                        delta[axis] = values[axis].toDouble();
                        if (!values[axis].isDouble() || !std::isfinite(delta[axis]) ||
                            (!constraint->fixedTranslations[axis] && delta[axis] != 0.))
                            return invalid("Only fixed support directions can receive finite displacements.");
                    }
                    if (std::none_of(constraint->fixedTranslations.begin(), constraint->fixedTranslations.end(),
                                     [](bool fixed) { return fixed; }))
                        return invalid("The support must restrain at least one translation.");
                    options.drivenSupportRanges.push_back({constraintId, delta, first, last});
                    continue;
                }
                const bool rotation = type == "revolute";
                const QString coordinate = rotation ? "angle" : "translation";
                if ((!rotation && type != "prismatic") || constraint->subnodeIds.size() < (rotation ? 4u : 7u))
                    return invalid("A quasi-static joint drive requires a revolute or prismatic joint.");
                if (data.value("jointType").toString(type).trimmed().toLower() != type ||
                    data.value("coordinate").toString(coordinate).trimmed().toLower() != coordinate)
                    return invalid("jointType or coordinate does not match the selected constraint.");
                const auto unit = data.value("unit").toString(rotation ? "rad" : "m").trimmed().toLower();
                if (rotation ? (unit != "rad" && unit != "deg") : unit != "m")
                    return invalid("A revolute joint takes rad or deg, and a prismatic joint takes m.");
                const double factor = unit == "deg" ? std::acos(-1.) / 180. : 1.;
                const double from = data.value("startValue").toDouble() * factor;
                const double to = data.value("endValue").toDouble() * factor;
                if (!data.value("endValue").isDouble() || !std::isfinite(from) || !std::isfinite(to) ||
                    (std::abs(from) <= 1.e-12 && std::abs(to) <= 1.e-12))
                    return invalid("Provide finite joint values with at least one nonzero endpoint.");
                if (rotation && std::max(std::abs(from), std::abs(to)) > std::acos(-1.))
                    return invalid("Quasi-static revolute angles must be within [-pi, pi] radians.");
                options.drivenJointRanges.push_back({constraintId, type, coordinate, from, to, first, last});
            }
            if (driverMode == "joint") {
                options.startLength = options.drivenJointRanges.front().startValue;
                options.endLength = options.drivenJointRanges.front().endValue;
            } else {
                options.endLength = options.drivenSupportRanges.front().displacement.norm();
            }
        } else if (driverMode == "air") {
            const QJsonArray rangeArray = parameters.value(QStringLiteral("drivenInflationRanges")).toArray();
            if (rangeArray.empty()) {
                QJsonObject exampleRange;
                exampleRange.insert(QStringLiteral("targetGasChamberSeedElementId"), 101);
                exampleRange.insert(QStringLiteral("startVolumeDelta"), 0.0);
                exampleRange.insert(QStringLiteral("endVolumeDelta"), 0.01);
                exampleRange.insert(QStringLiteral("startStep"), 1);
                exampleRange.insert(QStringLiteral("endStep"), stepCount);
                QJsonObject data;
                data.insert(QStringLiteral("requiredSchema"),
                            QStringLiteral("Use drivenInflationRanges for air driving. Provide a gas chamber seed membrane or targetMembraneElementIds."));
                data.insert(QStringLiteral("example"), QJsonArray{exampleRange});
                return gt::ai::ToolResult{false,
                                          QStringLiteral("drivenInflationRanges must be a non-empty array for air driving."),
                                          data};
            }

            auto pressureScale = [](const QJsonObject& object) {
                const QString unit = object.value(QStringLiteral("pressureUnit")).toString(QStringLiteral("Pa")).trimmed().toLower();
                return unit == QStringLiteral("kpa") || unit == QStringLiteral("kn/m2") ? 1000.0 : 1.0;
            };
            auto parseClosureMode = [](const QJsonObject& object) {
                const QString text =
                    object.value(QStringLiteral("closureMode")).toString(QStringLiteral("closed_surface")).trimmed().toLower();
                return text == QStringLiteral("auto_planar_cap") || text == QStringLiteral("autoplanarcap")
                           ? gt::model::InflationClosureMode::AutoPlanarCap
                           : gt::model::InflationClosureMode::ClosedSurface;
            };
            std::vector<gt::analysis::DrivenInflationDriveRange> inflationRanges;
            inflationRanges.reserve(static_cast<std::size_t>(rangeArray.size()));
            QSet<int> chambers;
            std::set<std::vector<int>> chamberSurfaces;
            for (int row = 0; row < rangeArray.size(); ++row) {
                const QJsonValue value = rangeArray.at(row);
                if (!value.isObject()) {
                    return gt::ai::ToolResult{false,
                                              QStringLiteral("Each drivenInflationRanges item must be an object."),
                                              {}};
                }
                const QJsonObject object = value.toObject();
                gt::analysis::DrivenInflationDriveRange range;
                range.loadId = object.value(QStringLiteral("loadId")).toInt(0);
                range.chamberId = object.value(QStringLiteral("chamberId")).toInt(row + 1);
                if (range.chamberId <= 0 || chambers.contains(range.chamberId))
                    return invalid("Each gas chamber must have a unique positive chamberId.");
                chambers.insert(range.chamberId);
                range.targetMembraneElementIds =
                    toIntVector(object.value(QStringLiteral("targetMembraneElementIds")).toArray());
                std::vector<int> seedIds =
                    toIntVector(object.value(QStringLiteral("targetGasChamberSeedElementIds")).toArray());
                const int seedId = object.value(QStringLiteral("targetGasChamberSeedElementId")).toInt(
                    object.value(QStringLiteral("gasChamberSeedMembraneElementId")).toInt(0));
                if (seedId > 0) {
                    seedIds.push_back(seedId);
                }
                const int singleMembraneId = object.value(QStringLiteral("targetMembraneElementId")).toInt(0);
                if (singleMembraneId > 0) {
                    if (range.targetMembraneElementIds.empty()) {
                        seedIds.push_back(singleMembraneId);
                    } else {
                        range.targetMembraneElementIds.push_back(singleMembraneId);
                    }
                }
                if (!seedIds.empty()) {
                    range.targetMembraneElementIds = gt::ai::connectedType1MembraneRegion(*model, seedIds);
                }
                range.closureMode = parseClosureMode(object);
                range.externalPressure = object.value(QStringLiteral("externalPressure")).toDouble(101325.0);
                range.gasTemperature = object.value(QStringLiteral("gasTemperature")).toDouble(293.15);
                range.volumeRegularization = object.value(QStringLiteral("volumeRegularization")).toDouble(0.0);
                range.reverseDirection = object.value(QStringLiteral("reverseDirection")).toBool(false);
                if (range.targetMembraneElementIds.empty() && range.loadId > 0) {
                    const gt::model::InflationLoad* load = model->findInflationLoad(range.loadId);
                    if (load != nullptr) {
                        range.targetMembraneElementIds = load->targetMembraneElementIds;
                        range.closureMode = load->closureMode;
                        range.externalPressure = load->externalPressure;
                        range.gasTemperature = load->gasTemperature;
                        range.volumeRegularization = load->volumeRegularization;
                        range.reverseDirection = load->reverseDirection;
                    }
                }
                if (range.targetMembraneElementIds.empty()) {
                    QJsonObject data;
                    data.insert(QStringLiteral("row"), row);
                    return gt::ai::ToolResult{false,
                                              QStringLiteral("Air driven range requires a gas chamber seed membrane element id or targetMembraneElementIds."),
                                              data};
                }
                std::sort(range.targetMembraneElementIds.begin(), range.targetMembraneElementIds.end());
                range.targetMembraneElementIds.erase(
                    std::unique(range.targetMembraneElementIds.begin(), range.targetMembraneElementIds.end()),
                    range.targetMembraneElementIds.end());
                if (!chamberSurfaces.insert(range.targetMembraneElementIds).second)
                    return invalid("The same membrane cavity cannot be driven twice.");

                double currentVolume = 0.0;
                QString volumeError;
                if (!model->inflationCavityVolume(range.targetMembraneElementIds,
                                                     range.closureMode,
                                                     &currentVolume,
                                                     &volumeError)) {
                    QJsonObject data;
                    data.insert(QStringLiteral("row"), row);
                    data.insert(QStringLiteral("chamberId"), range.chamberId);
                    data.insert(QStringLiteral("error"), volumeError);
                    return gt::ai::ToolResult{false,
                                              QStringLiteral("Air driven gas chamber volume cannot be calculated."),
                                              data};
                }

                if (range.externalPressure < 0. || range.gasTemperature <= 0. || range.volumeRegularization < 0.)
                    return invalid("Invalid external pressure, gas temperature or volume regularization.");
                const double scale = pressureScale(object);
                range.startVolumeDelta = object.value(QStringLiteral("startVolumeDelta")).toDouble(0.0);
                range.endVolumeDelta = object.value(QStringLiteral("endVolumeDelta")).toDouble(0.0);
                range.startGaugePressure =
                    object.value(QStringLiteral("startGaugePressure")).toDouble(0.0) * scale;
                range.endGaugePressure =
                    object.value(QStringLiteral("endGaugePressure")).toDouble(0.0) * scale;
                range.startStep = object.contains(QStringLiteral("startStep"))
                                      ? object.value(QStringLiteral("startStep")).toInt(1)
                                      : 1;
                range.endStep = object.contains(QStringLiteral("endStep"))
                                    ? object.value(QStringLiteral("endStep")).toInt(stepCount)
                                    : stepCount;
                if (range.startStep < 1 || range.endStep < range.startStep || range.endStep > stepCount) {
                    QJsonObject data;
                    data.insert(QStringLiteral("row"), row);
                    data.insert(QStringLiteral("stepCount"), stepCount);
                    data.insert(QStringLiteral("startStep"), range.startStep);
                    data.insert(QStringLiteral("endStep"), range.endStep);
                    return gt::ai::ToolResult{false,
                                              QStringLiteral("Air driven startStep/endStep must satisfy 1 <= startStep <= endStep <= stepCount."),
                                              data};
                }
                if (airDriveMode == QStringLiteral("pressure")
                    && (!std::isfinite(range.startGaugePressure) || !std::isfinite(range.endGaugePressure))) {
                    return gt::ai::ToolResult{false,
                                              QStringLiteral("Pressure driving requires finite startGaugePressure and endGaugePressure."),
                                              {}};
                }
                if (airDriveMode != QStringLiteral("pressure")
                    && (!std::isfinite(range.startVolumeDelta) || !std::isfinite(range.endVolumeDelta))) {
                    return gt::ai::ToolResult{false,
                                              QStringLiteral("Volume driving requires finite startVolumeDelta and endVolumeDelta."),
                                              {}};
                }

                if (airDriveMode == "volume_delta" &&
                    currentVolume + std::min(range.startVolumeDelta, range.endVolumeDelta) <= 0.)
                    return invalid("The driven chamber volume must remain positive.");

                chamberVolumes.append(currentVolume);
                inflationRanges.push_back(std::move(range));
            }
            options.airDriveMode = airDriveMode;
            options.drivenInflationRanges = std::move(inflationRanges);
            const auto &first = options.drivenInflationRanges.front();
            options.startLength = airDriveMode == "pressure" ? first.startGaugePressure : first.startVolumeDelta;
            options.endLength = airDriveMode == "pressure" ? first.endGaugePressure : first.endVolumeDelta;
        } else {
            const QJsonArray rangeArray = parameters.value(QStringLiteral("drivenElementRanges")).toArray();
            if (rangeArray.empty()) {
                QJsonObject exampleRange;
                exampleRange.insert(QStringLiteral("elementId"), 101);
                exampleRange.insert(QStringLiteral("startDelta"), 0.0);
                exampleRange.insert(QStringLiteral("endDelta"), -0.1);
                exampleRange.insert(QStringLiteral("startStep"), 1);
                exampleRange.insert(QStringLiteral("endStep"), stepCount);
                QJsonObject data;
                data.insert(QStringLiteral("requiredSchema"),
                            QStringLiteral("Use drivenElementRanges; do not use targetElementIds/startDelta/endDelta as top-level driven inputs."));
                data.insert(QStringLiteral("example"), QJsonArray{exampleRange});
                return gt::ai::ToolResult{false,
                                          QStringLiteral("drivenElementRanges must be a non-empty array."),
                                          data};
            }

            std::vector<gt::analysis::DrivenElementDriveRange> ranges;
            std::vector<int> targetIds;
            QSet<QString> seenRangeKeys;
            ranges.reserve(static_cast<std::size_t>(rangeArray.size()));
            targetIds.reserve(static_cast<std::size_t>(rangeArray.size()));
            for (int row = 0; row < rangeArray.size(); ++row) {
                const QJsonValue value = rangeArray.at(row);
                if (!value.isObject()) {
                    return gt::ai::ToolResult{false,
                                              QStringLiteral("Each drivenElementRanges item must be an object."),
                                              {}};
                }
                const QJsonObject object = value.toObject();
                gt::analysis::DrivenElementDriveRange range;
                range.elementId = object.value(QStringLiteral("elementId")).toInt(0);
                range.segmentIndex = object.contains("segmentIndex") ? object.value("segmentIndex").toInt(-1) : 0;
                if (range.segmentIndex < 0) return invalid("segmentIndex must be a nonnegative integer.");
                range.startDelta = object.value(QStringLiteral("startDelta")).toDouble(0.0);
                range.endDelta = object.value(QStringLiteral("endDelta")).toDouble(0.0);
                range.startStep = object.contains(QStringLiteral("startStep"))
                                      ? object.value(QStringLiteral("startStep")).toInt(1)
                                      : 1;
                range.endStep = object.contains(QStringLiteral("endStep"))
                                    ? object.value(QStringLiteral("endStep")).toInt(stepCount)
                                    : stepCount;

                if (range.elementId <= 0) {
                    return gt::ai::ToolResult{false,
                                              QStringLiteral("Each drivenElementRanges item requires a positive elementId."),
                                              {}};
                }
                const gt::model::Element* drivenElement = model->findElement(range.elementId);
                if (drivenElement == nullptr) {
                    QJsonObject data;
                    data.insert(QStringLiteral("elementId"), range.elementId);
                    return gt::ai::ToolResult{false,
                                              QStringLiteral("Driven element does not exist in the current model."),
                                              data};
                }
                if (!gt::model::isLineElement(*drivenElement) || drivenElement->subnodeIds.size() < 2)
                    return invalid("Select a line element for line driving.");
                // Canonicalise the inlet alias before checking duplicate commands.
                if (gt::analysis::isDrivenFrictionSegmentCable(*drivenElement)) {
                    const int segmentCount = static_cast<int>(drivenElement->subnodeIds.size()) - 1;
                    if (frictionEnabled && range.segmentIndex == 0) range.segmentIndex = 1;
                    if (range.segmentIndex > segmentCount) {
                        QJsonObject data;
                        data.insert(QStringLiteral("elementId"), range.elementId);
                        data.insert(QStringLiteral("segmentIndex"), range.segmentIndex);
                        data.insert(QStringLiteral("segmentCount"), segmentCount);
                        return gt::ai::ToolResult{
                            false,
                            QStringLiteral("segmentIndex exceeds the cable segment count."),
                            data};
                    }
                } else {
                    range.segmentIndex = 0;
                }
                if (!std::isfinite(range.startDelta) || !std::isfinite(range.endDelta)) {
                    QJsonObject data;
                    data.insert(QStringLiteral("elementId"), range.elementId);
                    return gt::ai::ToolResult{false,
                                              QStringLiteral("Driven startDelta and endDelta must be finite numbers."),
                                              data};
                }
                if (range.startStep < 1 || range.endStep < range.startStep || range.endStep > stepCount) {
                    QJsonObject data;
                    data.insert(QStringLiteral("elementId"), range.elementId);
                    data.insert(QStringLiteral("stepCount"), stepCount);
                    data.insert(QStringLiteral("startStep"), range.startStep);
                    data.insert(QStringLiteral("endStep"), range.endStep);
                    return gt::ai::ToolResult{false,
                                              QStringLiteral("Driven startStep/endStep must satisfy 1 <= startStep <= endStep <= stepCount."),
                                              data};
                }
                if (!frictionEnabled || range.segmentIndex == 0) {
                    const double rest = drivenElement->restLength > 0. ? drivenElement->restLength
                                      : model->lineElementLengthPrecise(*drivenElement);
                    if (!(rest + std::min(range.startDelta, range.endDelta) > 0.))
                        return invalid("The driven line length must remain positive.");
                }
                const QString rangeKey = QStringLiteral("%1:%2").arg(range.elementId).arg(frictionEnabled ? range.segmentIndex : 0);
                if (seenRangeKeys.contains(rangeKey)) {
                    QJsonObject data;
                    data.insert(QStringLiteral("elementId"), range.elementId);
                    data.insert(QStringLiteral("segmentIndex"), range.segmentIndex);
                    return gt::ai::ToolResult{false,
                                              QStringLiteral("Duplicate drivenElementRanges item for the same elementId and segmentIndex."),
                                              data};
                }
                seenRangeKeys.insert(rangeKey);
                ranges.push_back(range);
                if (std::find(targetIds.begin(), targetIds.end(), range.elementId) == targetIds.end()) {
                    targetIds.push_back(range.elementId);
                }
            }
            options.targetElementIds = std::move(targetIds);
            options.targetElementId = options.targetElementIds.front();
            options.drivenElementRanges = std::move(ranges);
            options.startLength = options.drivenElementRanges.front().startDelta;
            options.endLength = options.drivenElementRanges.front().endDelta;
            task.drivenResult.responseCurveConfig.targetId = options.targetElementId;
        }
        if (existing && drivenSettings(*existing) == drivenSettings(task))
            return {true, QStringLiteral("Driven task unchanged."), drivenTaskData(*existing)};
        auto data = drivenTaskData(task);
        if (!chamberVolumes.isEmpty()) {
            auto ranges = data["drivenInflationRanges"].toArray();
            for (int i = 0; i < ranges.size(); ++i) {
                auto row = ranges[i].toObject();
                row["currentVolume"] = chamberVolumes.at(i);
                row["targetMembraneElementCount"] = int(row["targetMembraneElementIds"].toArray().size());
                ranges[i] = row;
            }
            data["drivenInflationRanges"] = ranges;
        }
        if (existing)
            *existing = std::move(task);
        else
            analysisTaskState_.tasks.push_back(std::move(task));
        refreshTaskTreeView();
        markProjectDirty();
        return {true, editing ? QStringLiteral("Driven task updated.") : QStringLiteral("Driven task created."), data};
    };

    aiToolRegistry_.registerTool(
        {QStringLiteral("analysis.create_driven_task"),
         QStringLiteral("Legacy single-mode steps only. For drive curves or mixed drives use analysis.create_dynamic_task with analysisType=driven. Choose line/drivenElementRanges, air/drivenInflationRanges, "
                        "joint/drivenJointRanges (revolute or prismatic), or support/drivenSupportRanges. "
                        "Set dynamicDrive.enabled=true for inertia and time integration. Default is quasi-static. "
                        "Line/support modes accept contactOptions and frictionMode=enabled with globalFrictionMu. "
                        "Support mode accepts returnToStart. Read slip and dissipation via post.read_cable_friction. "
                        "Each range uses one-based startStep and endStep. Run with analysis.run_task."),
         drivenSchema},
        [writeDriven](const QJsonObject &input) { return writeDriven(input, false); });

    aiToolRegistry_.registerTool(
        {QStringLiteral("analysis.get_driven_task"),
         QStringLiteral("Legacy steps only. Prefer analysis.read_drives for all drive tasks. Read SI settings including dynamicDrive timing, contact substepping and damping. Surface contacts use pick or existingPair."),
         gt::ai::toolSchema(R"JSON({"type":"object","required":["taskId"],"additionalProperties":false,"properties":{"taskId":{"type":"integer"}}})JSON")},
        [this](const QJsonObject &input) {
            const auto *task = findAnalysisTask(input["taskId"].toVariant().toInt());
            if (input.size()!=1 || !task || task->typeKey != "drivensimulation")
                return gt::ai::toolError("Select a driven simulation by taskId only.", "invalid_parameters", true);
            return gt::ai::ToolResult{true, "Driven task settings.", drivenTaskData(*task)};
        });

    auto fields = drivenSchema["properties"].toObject();
    fields["taskId"] = QJsonObject{{"type", "integer"}};
    drivenSchema["properties"] = fields;
    drivenSchema["required"] = QJsonArray{"taskId"};
    aiToolRegistry_.registerTool(
        {QStringLiteral("analysis.update_driven_task"),
         QStringLiteral("Edit a driven task by taskId. Unspecified fields, including those inside dynamicDrive, are preserved. "
                        "Supplied ranges replace the entire array. Changing mode requires matching new ranges. "
                        "Changed settings clear old results. Run again with analysis.run_task."),
         drivenSchema},
        [writeDriven](const QJsonObject &input) { return writeDriven(input, true); });




}
