#include "MainWindow.h"

#include "io/CadGeometryImportService.h"
#include "io/AiImportWorkflow.h"
#include "io/AiImportPropertyMerge.h"
#include "model/SectionLibraryService.h"
#include "dialogs/AiImportQuestionDialog.h"
#include "io/AnsysApdlExportService.h"
#include "io/AnsysApdlFileService.h"
#include "io/MidasMgtFileService.h"
#include "io/ProjectFileService.h"
#include "io/TxtModelFileService.h"
#include "managers/ConstraintCreationManager.h"
#include "managers/ElementCreationManager.h"
#include "managers/LoadCreationManager.h"
#include "managers/MembraneCreationManager.h"
#include "managers/NodePlacementManager.h"

#include <QJsonObject>
#include <QCryptographicHash>
#include <QDir>
#include <QFileInfo>
#include <QFile>
#include <QSaveFile>
#include <QJsonDocument>
#include <QRegularExpression>
#include <QEventLoop>
#include <QProgressDialog>
#include <QStandardPaths>
#include <QTimer>
#include <QSettings>
#include <future>
#include <chrono>

#include <utility>
#include <memory>

namespace {
QString importCheckpointPath(const QString& input) {
    const auto canonical=QFileInfo(input).canonicalFilePath().toLower();
    const auto directory=QStandardPaths::writableLocation(QStandardPaths::AppLocalDataLocation)+QStringLiteral("/import-sessions");
    QDir().mkpath(directory);
    return directory+'/'+QString::fromLatin1(QCryptographicHash::hash(canonical.toUtf8(),QCryptographicHash::Sha256).toHex())+QStringLiteral(".json");
}
QString importTemplateDirectory() {
    const auto path=QStandardPaths::writableLocation(QStandardPaths::AppLocalDataLocation)+QStringLiteral("/import-templates");
    QDir().mkpath(path);return path;
}
QJsonObject runLocalImport(QWidget* parent,const std::shared_ptr<gt::io::AiImportWorkflow>& workflow,
                           const std::function<QJsonObject()>& operation) {
    workflow->setCancelled(false);
    QProgressDialog progress(QStringLiteral("正在本地读取、提取和校验资料…"),QStringLiteral("取消"),0,0,parent);
    progress.setWindowTitle(QStringLiteral("智能导入"));
    progress.setWindowModality(Qt::ApplicationModal);
    progress.setMinimumDuration(0);progress.setAutoClose(false);
    const auto token=workflow->cancellationToken();
    QObject::connect(&progress,&QProgressDialog::canceled,parent,[token](){token->store(true);});
    auto future=std::async(std::launch::async,[operation](){
        try {return operation();}
        catch(const std::exception& error){return QJsonObject{{"ok",false},{"message",QStringLiteral("本地提取失败：")+QString::fromUtf8(error.what())}};}
    });
    if(future.wait_for(std::chrono::milliseconds(80))==std::future_status::ready) return future.get();
    QEventLoop loop;QTimer timer;
    QObject::connect(&timer,&QTimer::timeout,&loop,[&](){if(future.wait_for(std::chrono::milliseconds(0))==std::future_status::ready)loop.quit();});
    timer.start(50);progress.show();loop.exec();progress.close();
    return future.get();
}
}

bool MainWindow::createProjectFromImport(const QJsonObject& model, QString* errorMessage, bool* cancelled) {
    *cancelled = false;
    gt::io::ProjectWorkspace workspace;
    if (!gt::io::ProjectFileService::loadProjectWorkspaceObject(model, workspace, errorMessage)) return false;
    gt::design::ensureParameterWorkflow(workspace.parameterDesignState);
    gt::design::ensureShapeWorkflow(workspace.shapeDesignState);
    gt::design::ensureTopologyWorkflow(workspace.topologyDesignState);
    // Decode before touching the current project. A rejected switch preserves
    // both the current workspace and the validated import session.
    if (!confirmDiscardUnsavedChanges(QStringLiteral("智能导入：新建工程"),
            QStringLiteral("导入数据已通过校验。新建工程会替换当前未保存的修改，是否继续？选择否将保留当前工程和已提取的数据。"))) {
        *cancelled = true;
        *errorMessage = QStringLiteral("用户取消新建工程，当前工程及已提取数据均已保留。可以先保存当前工程，再继续导入。");
        return false;
    }
    closeModellingCreationManagers();
    if (!closeConstructionSimulationForProjectChange(errorMessage)) return false;
    if (!closeStructuralOptimizationForProjectChange(errorMessage)) return false;
    cancelBackgroundModelOpen();
    exchangeProjectWorkspace(workspace);
    if (geometryWorkbench_ != nullptr) {
        geometryStateLoading_ = true;
        geometryWorkbench_->loadState(workspace.geometryState);
        geometryStateLoading_ = false;
    }
    releaseWorkspaceInBackground(std::move(workspace));
    ++modellingModelVersion_;
    designedModelSourceVersion_ = modellingModelVersion_;
    ensureDesignedModelBaseline();
    if (isDesignedModelModellingBaseline()) resetDesignedModelToModellingBaseline();
    currentProjectPath_.clear();
    clearModellingUndoHistory();
    clearViewportSelection();
    handleWorkspaceTabChanged(ModellingTab);
    refreshModelTreeView();
    refreshTaskTreeView();
    updateDesignTreeUi();
    updateUtilityRailUi();
    refreshSceneModelBindings();
    applyPostImportViewportDefaults();
    markProjectDirty();
    const int defaulted=model.value(QStringLiteral("importAudit")).toObject().value(QStringLiteral("defaultedElementCount")).toInt();
    setStatusOverrideText(defaulted>0
        ? QStringLiteral("智能导入完成：已新建工程（未保存），%1 个单元含默认参数，可在“待核对”分组中调整。").arg(defaulted)
        : QStringLiteral("智能导入完成：已新建工程（未保存）"));
    return true;
}

void MainWindow::registerAiProjectTools() {
    const auto importWorkflow = std::make_shared<gt::io::AiImportWorkflow>();
    aiToolRegistry_.registerTool(
        {QStringLiteral("project.import_workflow"),
         QStringLiteral("智能导入：action=start/status/outline/locate/preview_table/command_index/evaluate/map_commands/read/context/inspect/lookup_records/ask/submit/map_table/derive_sections/classify_block/execute_plan/abandon_plan/auto_extract/template_list/template_apply_saved/catalog_query/finish/use_defaults/audit/rewind/create_project/export。"
         "start(path) 严守单文件或文件夹范围，自动检查恢复进度。auto_extract 对已验证 MIDAS 子集本地完成全部阶段；不支持的语义交回 AI。"
         "优先 outline/locate 定位，preview_table 预检；确认字段后 execute_plan(id,steps[]) 本地连续执行 read/submit/map_table/map_commands/derive_sections/finish/use_defaults/classify_block/audit，失败返回游标，重试不重复写入。"
         "locate(texts:[1至12个字面关键词],file可省略,first默认1,fileOffset默认1,limit默认8最高30,mode=contains/prefix/exact)。file使用清单ID或清单path；省略则跨所选资料查询。first是1起行号，fileOffset是1起文件编号；直接使用返回的nextCall翻页，不自行推算游标。"
         "map_table(stage,file,first,last,delimiter,fields) 支持 CSV/空白/key_value/fixed_width、固定 rows_per_record、when/lookup 选择器、section_geometry；dry_run 布尔值。"
         "命令流先 command_index(file=清单ID,command可选完整命令名,offset默认0,limit默认20最高50) 查命令计数/参数/外部引用/首次SOLVE边界；仅索引不执行。offset是过滤后的0起条目偏移，不是行号；limit过大自动分页，直接使用nextCall；nextCall为空或nextOffset=-1表示已查完，不再翻页。evaluate(file,before,expressions[]) 从使用行之前的赋值计算标量并返回来源。"
         "map_commands(stage,file,command,first,last,fields,dry_run,group_by_id,extra_evidence) 按AI规则提取当前阶段，column0是命令，参数从1起。fields支持ordinal(type=string/number)、expression(字符串选择器)、ranges(input,ranges:[{first,last,value}])。group_by_id 合并不同命令行的同编号字段，冲突报错。"
         "calculate:{operator:运算符字符串,operands:[两个选择器]} 支持 + - * / 本地四则运算；distance:{nodes:[两个节点ID选择器],context:单位组选择器} 计算已提取节点距离，单位组须与目标记录相同。转换公式由AI根据来源定义制定，extra_evidence 引用依据。"
         "仅提取求解前的建模状态。classify_block(rule=after_first_solve,first=首个SOLVE行,last=文件末行,reason) 可核对并排除求解尾部；不能用于忽略建模命令。循环/宏/网格划分含义由AI判断，不会假装已执行。"
         "derive_sections(records[]) 根据 context 和 geometry(shape=pipe/circle/rectangle,diameter/thickness/width/height) 本地计算，保留 evidence。lookup_records(stage,ids[]) 按编号查询。"
         "template_list 查本阶段缓存映射，template_apply_saved(id) 校验单位/表头/列结构后复用。catalog_query(kind=tube/cable,keyword,limit) 查询本地候选截面库，候选不能冒充来源值。"
         "classify_block(file,first,last,rule=comments,prefix,reason) 核对整块注释；未知数据不能略过。"
         "submit(stage,records)，finish(stage,expected_count,note)。先节点/单元，再材料/截面；缺项 use_defaults(note) 保留已知值并标记待核对。"
         "ask(id,question,reason,evidence) 由真实用户回答，取消即暂停。review 后 create_project 新建未保存工程，不询问输出路径。"
         "propertiesOnly 模式仅 sources→units→materials→sections→review，create_project 只补充当前工程未修改的默认参数。完整契约见随附导入指南。"), {}},
        [this, importWorkflow](const QJsonObject& parameters) {
            const auto action = parameters.value(QStringLiteral("action")).toString();
            const auto before = importWorkflow->snapshot();
            const auto input = action == QStringLiteral("start") ? parameters.value(QStringLiteral("path")).toString()
                                                                  : before.value(QStringLiteral("inputPath")).toString();
            if (!aiImportTask_.acceptsInput(input))
                return gt::ai::ToolResult{false, QStringLiteral("读取范围与用户选择不符。只允许使用所选文件或所选文件夹，不能扫描父目录或改用其他来源。"), {}};
            if (action == QStringLiteral("export") && aiImportTask_.expectsNewProject())
                return gt::ai::ToolResult{false, QStringLiteral("本次导入要求直接新建工程，请在 ready 后调用 create_project，无需输出文件路径。"), {}};
            QJsonObject response;
            bool created = false, cancelled = false;
            if (action == QStringLiteral("create_project")) {
                const int revision = before.value(QStringLiteral("revision")).toInt(-1);
                if (aiImportTask_.projectCreatedAt(revision))
                    return gt::ai::ToolResult{true, QStringLiteral("本次导入数据已创建工程，无需重复替换。"), {{QStringLiteral("revision"), revision}, {QStringLiteral("projectCreated"), true}}};
                QJsonObject model;
                if(before.value("propertiesOnly").toBool()) {
                    QJsonObject properties;
                    if(before.value("stage")!=QStringLiteral("ready"))response={{"ok",false},{"message",QStringLiteral("补充参数尚未完成最终校验。")}};
                    else response=importWorkflow->prepareProperties(&properties);
                    if(response.value("ok").toBool()) {
                        auto current=gt::io::ProjectFileService::modelObject(guiModel_);
                        response=gt::io::mergeImportProperties(&current,properties);
                        if(response.value("ok").toBool()) {
                            gt::model::GuiModel replacement;QString error;
                            if(gt::io::ProjectFileService::loadModelObject(current,replacement,&error)) {
                                guiModel_=std::move(replacement);++modellingModelVersion_;
                                clearViewportSelection();resetTopologyDesignState();resetParameterDesignState();resetShapeDesignState();resetAnalysisTaskState(true);
                                refreshModelTreeView();refreshTaskTreeView();updateDesignTreeUi();refreshSceneModelBindings();markProjectDirty();
                                created=true;
                                auto data=response.value("data").toObject();data.insert("projectCreated",true);data.insert("appliedProperties",true);response.insert("data",data);
                            }else response={{"ok",false},{"message",error}};
                        }
                    }
                }else response = importWorkflow->prepareProject(&model);
                if (response.value(QStringLiteral("ok")).toBool() && !before.value("propertiesOnly").toBool()) {
                    setAiActivity(QStringLiteral("新建工程"), QStringLiteral("模型校验已通过，正在创建工程。"));
                    QString error;
                    created = createProjectFromImport(model, &error, &cancelled);
                    auto resultData = response.value(QStringLiteral("data")).toObject();
                    resultData.insert(QStringLiteral("projectCreated"), created);
                    resultData.insert(QStringLiteral("saved"), false);
                    if (cancelled) resultData.insert(QStringLiteral("stopReason"), QStringLiteral("awaiting_user"));
                    response = {{QStringLiteral("ok"), created},
                                {QStringLiteral("message"), created ? QStringLiteral("已新建工程并载入导入模型（未保存）。") : error},
                                {QStringLiteral("data"), resultData}};
                }
            } else {
                const auto checkpoint=importCheckpointPath(input);
                response=runLocalImport(this,importWorkflow,[&]() {
                    QJsonObject local;
                    if(action==QStringLiteral("start") && QFileInfo::exists(checkpoint)) {
                        QString error;
                        if(importWorkflow->restoreCheckpoint(checkpoint,input,&error)
                           && importWorkflow->snapshot().value("propertiesOnly").toBool()==parameters.value("properties_only").toBool())
                            local={{"ok",true},{"message",QStringLiteral("已恢复上次导入进度；来源指纹与提取记录已重新验证。")},{"data",QJsonObject{{"restored",true}}}};
                    }
                    if(local.isEmpty() && action==QStringLiteral("catalog_query")) {
                        QString error;QJsonObject data;
                        const auto kind=parameters.value("kind").toString();
                        if(kind==QStringLiteral("tube"))data=gt::sections::queryCircularTubeLibrary(parameters,&error);
                        else if(kind==QStringLiteral("cable"))data=gt::sections::queryCableLibrary(parameters,&error);
                        else error=QStringLiteral("kind 必须为 tube/cable。");
                        data.insert("source",QStringLiteral("CGCS 内置候选截面库"));
                        data.insert("requiresSourceMatch",true);
                        local={{"ok",!data.isEmpty()&&error.isEmpty()},{"message",error.isEmpty()?QStringLiteral("候选库参数已返回；须核对来源标准和尺寸，不能直接冒充文件中的已识别参数。"):error},{"data",data}};
                    }
                    if(local.isEmpty() && action==QStringLiteral("template_list")) {
                        QJsonArray matches;const QDir directory(importTemplateDirectory());
                        for(const auto& name:directory.entryList({"*.json"},QDir::Files,QDir::Time)) {
                            QFile file(directory.filePath(name));if(file.size()>1024*1024||!file.open(QIODevice::ReadOnly))continue;
                            const auto value=QJsonDocument::fromJson(file.readAll()).object();const auto steps=value.value("plan").toObject().value("steps").toArray();
                            if(steps.size()!=1||steps[0].toObject().value("stage")!=before.value("stage"))continue;
                            matches.append(QJsonObject{{"id",QFileInfo(name).completeBaseName()},{"stage",steps[0].toObject().value("stage")},
                                {"binding",value.value("binding")},{"relocatable",value.value("relocatable")}});
                            if(matches.size()>=10)break;
                        }
                        local={{"ok",true},{"message",QStringLiteral("已列出当前阶段的本地映射模板。")},{"data",QJsonObject{{"templates",matches}}}};
                    }
                    if(local.isEmpty() && action==QStringLiteral("template_apply_saved")) {
                        const auto id=parameters.value("id").toString();
                        QFile file(QDir(importTemplateDirectory()).filePath(id+".json"));
                        if(!QRegularExpression(QStringLiteral("^[0-9a-f]{64}$")).match(id).hasMatch()||file.size()>1024*1024||!file.open(QIODevice::ReadOnly))
                            local={{"ok",false},{"message",QStringLiteral("模板 ID 无效或不存在。")}};
                        else local=importWorkflow->execute({{"action","template_apply"},{"template",QJsonDocument::fromJson(file.readAll()).object()}});
                    }
                    if(local.isEmpty())local=importWorkflow->execute(parameters);
                    if(local.value("ok").toBool()) {
                        QJsonArray mappings;
                        if(action==QStringLiteral("map_table")&&!parameters.value("dry_run").toBool())mappings.append(parameters);
                        if(action==QStringLiteral("execute_plan"))for(const auto& step:parameters.value("steps").toArray())
                            if(step.toObject().value("action")==QStringLiteral("map_table")&&!step.toObject().value("dry_run").toBool())mappings.append(step);
                        for(const auto& mapping:mappings) {
                            const auto id=QString::fromLatin1(QCryptographicHash::hash(QJsonDocument(mapping.toObject()).toJson(QJsonDocument::Compact),QCryptographicHash::Sha256).toHex());
                            const auto saved=importWorkflow->execute({{"action","template_export"},{"plan",QJsonObject{{"id",id},{"steps",QJsonArray{mapping}}}}});
                            if(saved.value("ok").toBool()) {
                                QSaveFile file(QDir(importTemplateDirectory()).filePath(id+".json"));
                                const auto bytes=QJsonDocument(saved.value("data").toObject()).toJson(QJsonDocument::Compact);
                                if(bytes.size()<1024*1024&&file.open(QIODevice::WriteOnly)&&file.write(bytes)==bytes.size())file.commit();
                            }
                        }
                    }
                    if(QFileInfo(importWorkflow->snapshot().value("inputPath").toString()).canonicalFilePath()==QFileInfo(input).canonicalFilePath()
                        && (!local.value("data").toObject().contains("needsAi"))) {
                        QString error;
                        if(!importWorkflow->saveCheckpoint(checkpoint,&error)) {
                            auto data=local.value("data").toObject();data.insert("checkpointWarning",QStringLiteral("本次进度尚未持久保存：")+error);local.insert("data",data);
                        }
                    }
                    return local;
                });
            }
            const auto data = response.value(QStringLiteral("data")).toObject();
            if (response.value(QStringLiteral("ok")).toBool() && data.value(QStringLiteral("requestUi")).toBool()) {
                const auto confirmation = data.value(QStringLiteral("confirmation")).toObject();
                setAiActivity(QStringLiteral("等待用户确认"), confirmation.value(QStringLiteral("request")).toObject().value(QStringLiteral("question")).toString());
                AiImportQuestionDialog dialog(confirmation, this);
                const bool accepted = dialog.exec() == QDialog::Accepted;
                setAiActivity(accepted ? QStringLiteral("确认已收到") : QStringLiteral("导入已暂停"),
                              accepted ? QStringLiteral("正在记录回答，并据此重新生成下一步操作。")
                                       : QStringLiteral("尚未确认的信息已保留，等待后续处理。"));
                response = importWorkflow->recordUserAnswer(confirmation.value(QStringLiteral("id")).toString(), dialog.answer(), accepted);
                QString checkpointError;
                importWorkflow->saveCheckpoint(importCheckpointPath(input),&checkpointError);
            }
            const auto snapshot = importWorkflow->snapshot();
            aiImportTask_.observeWorkflow(parameters.value(QStringLiteral("action")).toString(),
                                          response.value(QStringLiteral("ok")).toBool(),
                                          response.value(QStringLiteral("data")).toObject(), snapshot);
            if (action == QStringLiteral("create_project"))
                aiImportTask_.observeProjectCreation(created, snapshot.value(QStringLiteral("revision")).toInt(-1), cancelled);
            if (created) QFile::remove(importCheckpointPath(input));
            if (action==QStringLiteral("start") && response.value("ok").toBool()) {
                QSettings settings;settings.setValue(QStringLiteral("aiImport/lastInput"),input);
                settings.setValue(QStringLiteral("aiImport/lastPropertiesOnly"),snapshot.value("propertiesOnly"));
            }
            return gt::ai::ToolResult{response.value(QStringLiteral("ok")).toBool(),
                                     response.value(QStringLiteral("message")).toString(),
                                     response.value(QStringLiteral("data")).toObject()};
        });

    aiToolRegistry_.registerTool(
        {QStringLiteral("project.open"), QStringLiteral("打开工程或模型文件：.cgcs 为完整工程；.txt/.mgt/.igs/.iges 或 ANSYS APDL 命令流（.mac/.inp/.cdb/.dat，及内容为 APDL 的 .txt）打开为只含结构模型的新工程。参数: path。"), gt::ai::toolSchema(R"JSON({"required":["path"],"properties":{"path":{"type":"string"}},"type":"object"})JSON")},
        [this](const QJsonObject& parameters) {
            if (aiImportTask_.expectsNewProject())
                return gt::ai::ToolResult{false, QStringLiteral("本次智能导入需按所选范围完成工作流并调用 create_project，无需打开、保存或导出其他文件。"), {}};
            const QString path = parameters.value(QStringLiteral("path")).toString().trimmed();
            if (path.isEmpty()) {
                return gt::ai::toolError(QStringLiteral("路径为空。"), QStringLiteral("missing_path"), false);
            }
            QString errorMessage;
            ModelFileConversion conversion;
            if (!openModelFile(path, false, &errorMessage, &conversion)) {
                return gt::ai::toolError(errorMessage.isEmpty() ? QStringLiteral("打开失败。") : errorMessage, QStringLiteral("file_access_failed"), false);
            }
            QJsonObject data;
            data.insert(QStringLiteral("path"), path);
            if (!conversion.log.isEmpty()) {
                data.insert(QStringLiteral("importLog"), conversion.log.left(6000));
            }
            return gt::ai::ToolResult{true, QStringLiteral("工程已打开。"), data};
        });

    aiToolRegistry_.registerTool(
        {QStringLiteral("project.save"), QStringLiteral("保存完整工程为 .cgcs。参数: path；当前为旧格式时必须提供 .cgcs 路径。TXT 模型请用 project.export_model。"), gt::ai::toolSchema(R"JSON({"properties":{"path":{"type":"string","description":".cgcs 路径；省略则保存到当前工程路径"}},"type":"object"})JSON")},
        [this](const QJsonObject& parameters) {
            if (aiImportTask_.expectsNewProject())
                return gt::ai::ToolResult{false, QStringLiteral("本次智能导入需按所选范围完成工作流并调用 create_project，无需打开、保存或导出其他文件。"), {}};
            QString path = parameters.value(QStringLiteral("path")).toString().trimmed();
            if (path.isEmpty()) {
                path = currentProjectPath_;
            }
            if (path.isEmpty()) {
                return gt::ai::toolError(QStringLiteral("没有当前工程路径，请提供 path。"), QStringLiteral("missing_path"), false);
            }
            if (!path.endsWith(QStringLiteral(".cgcs"), Qt::CaseInsensitive)) {
                return gt::ai::ToolResult{false, QStringLiteral("工程仅支持保存为 .cgcs，请提供 .cgcs 路径。导出 TXT 模型请使用 project.export_model；导出模型不会保存工程中的设计和分析任务。"), {}};
            }
            if (!saveProjectToPath(path)) {
                return gt::ai::toolError(QStringLiteral("保存失败。"), QStringLiteral("file_access_failed"), false);
            }
            QJsonObject data;
            data.insert(QStringLiteral("path"), path);
            return gt::ai::ToolResult{true, QStringLiteral("工程已保存。"), data};
        });

    aiToolRegistry_.registerTool(
        {QStringLiteral("project.import_model"), QStringLiteral("导入 .cgcs/.txt/.mgt/.igs/.iges 或 ANSYS APDL 命令流（.mac/.inp/.cdb/.dat，及内容为 APDL 的 .txt）并替换当前建模模型。"), gt::ai::toolSchema(R"JSON({"required":["path"],"properties":{"path":{"type":"string","description":".cgcs/.txt/.mgt/.igs/.iges/.mac/.inp/.cdb/.dat"}},"type":"object"})JSON")},
        [this](const QJsonObject& parameters) {
            if (aiImportTask_.expectsNewProject())
                return gt::ai::ToolResult{false, QStringLiteral("本次智能导入需按所选范围完成工作流并调用 create_project，无需打开、保存或导出其他文件。"), {}};
            const QString path = parameters.value(QStringLiteral("path")).toString().trimmed();
            if (path.isEmpty()) {
                return gt::ai::toolError(QStringLiteral("路径为空。"), QStringLiteral("missing_path"), false);
            }
            gt::model::GuiModel loadedModel;
            QString errorMessage;
            const QString lowerPath = path.toLower();
            bool importOk = false;
            QString importLog;
            if (lowerPath.endsWith(QStringLiteral(".mgt"))) {
                importOk = gt::io::MidasMgtFileService::loadGuiModel(path, loadedModel, &errorMessage);
            } else if (gt::io::AnsysApdlFileService::isApdlFile(path)) {
                importOk = gt::io::AnsysApdlFileService::loadGuiModel(path, loadedModel, &errorMessage);
                importLog = errorMessage;
            } else if (lowerPath.endsWith(QStringLiteral(".igs")) || lowerPath.endsWith(QStringLiteral(".iges"))) {
                importOk = gt::io::CadGeometryImportService::loadGuiModel(path, loadedModel, &errorMessage);
            } else if (lowerPath.endsWith(QStringLiteral(".txt"))) {
                importOk = gt::io::TxtModelFileService::loadGuiModel(path, loadedModel, &errorMessage);
            } else {
                importOk = gt::io::ProjectFileService::loadGuiModel(path, loadedModel, &errorMessage);
            }
            if (!importOk) {
                return gt::ai::toolError(errorMessage.isEmpty() ? QStringLiteral("导入失败。") : errorMessage, QStringLiteral("file_access_failed"), false);
            }
            if (!closeConstructionSimulationForProjectChange(&errorMessage)) {
                return gt::ai::ToolResult{false, errorMessage, {}};
            }
            if (!closeStructuralOptimizationForProjectChange(&errorMessage)) {
                return gt::ai::ToolResult{false, errorMessage, {}};
            }
            if (!prepareModellingMutation(ModellingMutationImpact::StructuralInvalidating, QStringLiteral("AI 导入模型"), true)) {
                return gt::ai::toolError(QStringLiteral("操作已取消。"), QStringLiteral("user_cancelled"), false);
            }
            constructionSimulationState_ = {};
            structuralOptimizationState_ = {};
            stripGeometryLinks(loadedModel);
            guiModel_ = std::move(loadedModel);
            detachGeometryBodies();
            resetTopologyDesignState();
            resetParameterDesignState();
            resetShapeDesignState();
            resetDesignedModelToModellingBaseline();
            resetAnalysisTaskState(true);
            currentProjectPath_.clear();
            clearViewportSelection();
            refreshModelTreeView();
            refreshTaskTreeView();
            updateDesignTreeUi();
            updateUtilityRailUi();
            refreshSceneModelBindings();
            applyPostImportViewportDefaults();
            markProjectDirty();
            QJsonObject data;
            data.insert(QStringLiteral("path"), path);
            data.insert(QStringLiteral("nodes"), static_cast<int>(guiModel_.generalizedNodes().size()));
            data.insert(QStringLiteral("elements"), static_cast<int>(guiModel_.elements().size()));
            data.insert(QStringLiteral("beams"), static_cast<int>(guiModel_.beamElements().size()));
            if (!importLog.isEmpty()) {
                data.insert(QStringLiteral("importLog"), importLog.left(6000));
            }
            return gt::ai::ToolResult{true, QStringLiteral("模型已导入。"), data};
        });

    aiToolRegistry_.registerTool(
        {QStringLiteral("project.export_model"), QStringLiteral("导出当前模型为 .cgcs、.txt 模型文件，或 ANSYS APDL 命令流（format=ansys，默认扩展名 .txt；也可用 .mac/.inp/.ans。索杆 LINK180、梁 BEAM188、膜 SHELL181，含预应力与找形循环）。"), gt::ai::toolSchema(R"JSON({"required":["path"],"properties":{"path":{"type":"string","description":".cgcs、.txt；ANSYS APDL 用 .txt（配合 format=ansys）或 .mac/.inp/.ans"},"format":{"type":"string","enum":["cgcs","txt","ansys"],"description":"ansys 时导出 ANSYS APDL 命令流；省略时按扩展名判断（.txt 为 TXT 模型）"}},"type":"object"})JSON")},
        [this](const QJsonObject& parameters) {
            if (aiImportTask_.expectsNewProject())
                return gt::ai::ToolResult{false, QStringLiteral("本次智能导入需按所选范围完成工作流并调用 create_project，无需打开、保存或导出其他文件。"), {}};
            const QString path = parameters.value(QStringLiteral("path")).toString().trimmed();
            if (path.isEmpty()) {
                return gt::ai::toolError(QStringLiteral("路径为空。"), QStringLiteral("missing_path"), false);
            }
            QString errorMessage;
            const QString suffix = QFileInfo(path).suffix().toLower();
            const bool apdl = parameters.value(QStringLiteral("format")).toString().compare(QStringLiteral("ansys"), Qt::CaseInsensitive) == 0
                              || suffix == QStringLiteral("mac") || suffix == QStringLiteral("inp") || suffix == QStringLiteral("ans")
                              || suffix == QStringLiteral("apdl");
            const bool ok = apdl ? gt::io::AnsysApdlExportService::saveGuiModel(path, guiModel_, &errorMessage)
                            : path.endsWith(QStringLiteral(".txt"), Qt::CaseInsensitive)
                                ? gt::io::TxtModelFileService::saveGuiModel(path, guiModel_, &errorMessage)
                                : gt::io::ProjectFileService::saveGuiModel(path, guiModel_, &errorMessage);
            if (!ok) {
                return gt::ai::toolError(errorMessage.isEmpty() ? QStringLiteral("导出失败。") : errorMessage, QStringLiteral("file_access_failed"), false);
            }
            QJsonObject data;
            data.insert(QStringLiteral("path"), path);
            if (apdl) data.insert(QStringLiteral("exportLog"), errorMessage);
            return gt::ai::ToolResult{true, QStringLiteral("模型已导出。"), data};
        });
}

