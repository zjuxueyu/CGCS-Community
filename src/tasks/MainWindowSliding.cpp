#include "MainWindow.h"
#include "analysis/JointDriveTasks.h"
#include "analysis/SlidingInterface.h"
#include "dialogs/SlidingInterfaceDialog.h"
#include "io/ProjectFileService.h"
#include <QMessageBox>
#include <stdexcept>

namespace {
QJsonObject editableSlidingParameters(const gt::analysis::AnalysisTask& task) {
    auto saved=task.dynamicOptions.robotDynamics["slidingInterface"].toObject();
    if (saved.isEmpty()) return {};
    auto config=gt::analysis::sliding::defaults(saved["preset"].toString());
    if(!saved.contains("assembly")) config["assembly"]="simple";
    for(const auto& key:config.keys()) if(saved.contains(key)) config[key]=saved.value(key);
    return config;
}

QJsonObject slidingSchema() {
    auto schema=gt::ai::toolSchema(R"JSON({
        "type":"object","required":["action"],"properties":{
        "action":{"type":"string","enum":["defaults","preview","create","read"]},
        "preset":{"type":"string","enum":["trilinear","bistable","drop_bistable","multistable","custom"]},
        "taskId":{"type":"integer"},"replace":{"type":"boolean"},
        "offset":{"type":"integer"},"limit":{"type":"integer"},
        "mode":{"type":"string","enum":["cycle","drive","drop"]},
        "assembly":{"type":"string","enum":["paper","simple"]},
        "input":{"type":"string","enum":["force","energy","center"]},
        "interpolation":{"type":"string","enum":["linear","pchip","spline"]},
        "points":{"type":"array","items":{"type":"array","items":{"type":"number"}}},
        "samples":{"type":"integer"}
    }})JSON");
    auto fields=schema["properties"].toObject();
    auto defaults=gt::analysis::sliding::defaults("trilinear");
    for(const auto& key:defaults.keys()) if(!fields.contains(key))
        fields[key]=QJsonObject{{"type","number"}};
    schema["properties"]=fields;
    return schema;
}

void pageSeries(QJsonObject& data, const char* key, int offset, int limit) {
    if(!data.contains(key)) return;
    const auto series=data[key].toArray();
    QJsonArray page;
    for(int i=offset;i<series.size() && page.size()<limit;++i) page.append(series[i]);
    data[QString(key)+"Count"]=series.size();
    data[key]=page;
}
} // namespace

void MainWindow::createSlidingProject(const QJsonObject& config, bool replace) {
    if(assetEditingBusy()) throw std::runtime_error("请等待当前分析或工程读写结束。");
    if(!replace && (projectDirty_ || !currentProjectPath_.isEmpty() || !guiModel_.generalizedNodes().empty() ||
                    !analysisTaskState_.tasks.empty()))
        throw std::runtime_error("滑动界面将新建独立工程。请先保存当前工程，确认可切换后再使用 replace。");
    gt::io::ProjectWorkspace workspace;
    auto task=gt::analysis::sliding::build(config,workspace.modellingModel);
    // Reject malformed drives, geometry and pulley definitions before replacing a model.
    gt::analysis::buildDynamicTables(workspace.modellingModel,task.options,task.dynamicOptions);
    workspace.analysisTaskState.tasks.push_back(std::move(task));
    QString error;
    if(!installProjectWorkspace(workspace,{},&error)) throw std::runtime_error(error.toStdString());
    handleWorkspaceTabChanged(AnalysisTab);
    markProjectDirty();
    updateProjectFileLabel();
}

void MainWindow::editSlidingTask(int taskId) {
    try {
        if(!taskId) {
            for(const auto& item:analysisTaskState_.tasks)
                if(item.dynamicOptions.robotDynamics.contains("slidingInterface")) {taskId=item.id;break;}
        }
        const auto* task=taskId ? findAnalysisTask(taskId) : nullptr;
        auto config=task ? editableSlidingParameters(*task) : gt::analysis::sliding::defaults("trilinear");
        QJsonObject result;
        if(task && task->hasResult) {
            try { result=gt::analysis::sliding::results(*task); }
            catch(const std::exception& e) { QMessageBox::warning(this,"CGCS",QString::fromUtf8(e.what())); }
        }
        if(!gt::ui::editSlidingInterface(this,config,result)) return;
        if(task && config==editableSlidingParameters(*task)) {
            startBackgroundDynamicAnalysisTask(*findAnalysisTask(taskId));
            return;
        }
        if(!closeConstructionSimulationForProjectChange() ||
           !confirmDiscardUnsavedChanges("滑动界面","将根据参数新建滑动机构，当前未保存的修改会丢失。继续？")) return;
        createSlidingProject(config,true);
        if(auto* created=findAnalysisTask(1)) startBackgroundDynamicAnalysisTask(*created);
    } catch(const std::exception& e) {
        QMessageBox::warning(this,"CGCS",QString::fromUtf8(e.what()));
    }
}

void MainWindow::registerSlidingTools() {
    const auto schema=slidingSchema();
    aiToolRegistry_.registerTool({"analysis.sliding_interface",QStringLiteral(
        "滑动界面机构。defaults 读取模板，preview 预览轮心、工作面、目标力、势阱及势垒，"
        "create 新建独立工程及任务，随后调用 analysis.run_task，read 用 taskId 分页回读参数与结果。"
        "assembly=paper 双滑板装配，simple 简化模型。offsetXMm 为滚轮轴半间距、offsetYMm 为横向偏距。"
        "cycle 准静态，drive 位移时程，drop 落锤。points 每行为行程 mm 和力 N、能量 J 或轮心高度 mm。"
        "其他量为 SI，Mm 后缀为毫米。只在用户确认切换工程时用 replace。"),schema},
        [this,schema](const QJsonObject& args)->gt::ai::ToolResult {
        try {
            auto fields=schema["properties"].toObject();
            for(auto it=args.begin();it!=args.end();++it) {
                const auto type=fields[it.key()].toObject()["type"].toString();
                const auto val=it.value();
                if(type.isEmpty() || (type=="string" && !val.isString()) ||
                   (type=="number" && !val.isDouble()) || (type=="integer" && val.toInt(-1)<0) ||
                   (type=="array" && !val.isArray()) || (type=="boolean" && !val.isBool()))
                    return gt::ai::toolError("未知字段或类型错误 "+it.key(),"invalid_arguments",true);
            }
            const auto action=args["action"].toString();
            int offset=args["offset"].toInt(0),limit=std::clamp(args["limit"].toInt(16),1,500);
            QJsonObject data;
            if(action=="read") {
                auto* task=findAnalysisTask(args["taskId"].toInt(1));
                if(!task || !task->dynamicOptions.robotDynamics.contains("slidingInterface"))
                    return gt::ai::toolError("找不到滑动界面任务。","not_found",true);
                data=gt::analysis::sliding::results(*task);
                data["config"]=editableSlidingParameters(*task);
                data["taskId"]=task->id; data["hasResult"]=task->hasResult;
                pageSeries(data,"rows",offset,limit);
            } else {
                auto config=gt::analysis::sliding::defaults(args["preset"].toString("trilinear"));
                for(const auto& key:config.keys()) if(args.contains(key)) config[key]=args.value(key);
                if(action=="defaults") return {true,"滑动界面模板",config};
                data=gt::analysis::sliding::profile(config);
                for(auto key:{"centerMm","surfaceMm","target"}) pageSeries(data,key,offset,limit);
                if(action=="create") {
                    if(projectDirty_ && args["replace"].toBool())
                        return gt::ai::toolError("请先保存当前工程。","unsaved_changes",false);
                    createSlidingProject(config,args["replace"].toBool());
                    data["taskId"]=1;data["recommendedTool"]="analysis.run_task";
                } else if(action!="preview") {
                    return gt::ai::toolError("需要 defaults、preview、create 或 read。","invalid_arguments",true);
                }
            }
            return {true,data["summary"].toString(action=="create"?"滑动界面工程已创建。":"滑动界面"),data};
        } catch(const std::exception& e) {
            return gt::ai::toolError(QString::fromUtf8(e.what()),"sliding_interface",true);
        }
    });
}
