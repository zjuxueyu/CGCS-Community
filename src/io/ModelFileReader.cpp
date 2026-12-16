#include "io/ModelFileReader.h"

#include <QFileInfo>

#include "io/AnsysApdlFileService.h"
#include "io/CadGeometryImportService.h"
#include "io/MidasMgtFileService.h"
#include "io/TxtModelFileService.h"

namespace gt::io {

ModelFileReader::Kind ModelFileReader::kindOf(const QString& filePath, bool forceApdl) {
    const QString suffix = QFileInfo(filePath).suffix().toLower();
    if (suffix == QStringLiteral("cgcs") || suffix == QStringLiteral("gtmodel") || suffix == QStringLiteral("gtjson")
        || suffix == QStringLiteral("json")) {
        return Kind::Project;
    }
    if (suffix == QStringLiteral("mgt")) {
        return Kind::Mgt;
    }
    if (suffix == QStringLiteral("igs") || suffix == QStringLiteral("iges")) {
        return Kind::Iges;
    }
    if (forceApdl || AnsysApdlFileService::isApdlFile(filePath)) {
        return Kind::Apdl;
    }
    if (suffix == QStringLiteral("txt")) {
        return Kind::Txt;
    }
    return Kind::Project;
}

bool ModelFileReader::read(const QString& filePath,
                           Kind kind,
                           ProjectWorkspace& workspace,
                           QString* message,
                           const LoadProgressCallback& progressCallback) {
    if (kind == Kind::Project) {
        return ProjectFileService::loadProjectWorkspace(filePath, workspace, message, progressCallback);
    }
    gt::model::GuiModel& model = workspace.modellingModel;
    bool ok = false;
    switch (kind) {
    case Kind::Txt:
        ok = TxtModelFileService::loadGuiModel(filePath, model, message, progressCallback);
        break;
    case Kind::Mgt:
        ok = MidasMgtFileService::loadGuiModel(filePath, model, message, progressCallback);
        break;
    case Kind::Iges:
        ok = CadGeometryImportService::loadGuiModel(filePath, model, message, progressCallback);
        break;
    case Kind::Apdl:
        ok = AnsysApdlFileService::loadGuiModel(filePath, model, message, progressCallback);
        break;
    case Kind::Project:
        break;
    }
    if (ok) {
        // 外部格式只有结构模型：设计与分析任务从空开始。
        gt::design::ensureParameterWorkflow(workspace.parameterDesignState);
        gt::design::ensureShapeWorkflow(workspace.shapeDesignState);
        gt::design::ensureTopologyWorkflow(workspace.topologyDesignState);
    }
    return ok;
}

QString ModelFileReader::importTitle(Kind kind) {
    switch (kind) {
    case Kind::Apdl:
        return QStringLiteral("ANSYS APDL Import");
    case Kind::Iges:
        return QStringLiteral("CAD IGES Import");
    case Kind::Mgt:
        return QStringLiteral("MIDAS MGT Import");
    case Kind::Project:
    case Kind::Txt:
        break;
    }
    return QString();
}

} // namespace gt::io
