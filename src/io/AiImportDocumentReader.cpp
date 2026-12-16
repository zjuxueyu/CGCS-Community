#include "io/AiImportDocumentReader.h"
#include <QCoreApplication>
#include <QDir>
#include <QElapsedTimer>
#include <QFile>
#include <QFileInfo>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QProcess>
#include <QTemporaryDir>
#ifdef Q_OS_WIN
#include <QtCore/qt_windows.h>
#endif

namespace gt::io {
ImportDocumentText readImportDocument(const QByteArray& snapshot, const std::atomic_bool& cancelled) {
    ImportDocumentText out;
    const auto fail=[&](const QString& message){out.error=message;return out;};
    auto executable=qEnvironmentVariable("CGCS_IMPORT_READER");
    if(executable.isEmpty())executable=QDir(QCoreApplication::applicationDirPath()).filePath("tools/import-reader/cgcs_document_reader.exe");
    if(!QFileInfo::exists(executable))return fail(QStringLiteral("文档读取器未安装；请部署 tools/import-reader，或导出为文本。"));
    QTemporaryDir temp;
    if(!temp.isValid())return fail(QStringLiteral("无法创建本地文档快照目录。"));
    const auto input=temp.filePath("source.bin"),output=temp.filePath("extracted.json");
    QFile file(input);
    if(!file.open(QIODevice::WriteOnly)||file.write(snapshot)!=snapshot.size())return fail(QStringLiteral("无法保存文档快照。"));
    file.close();
    QProcess process;
#ifdef Q_OS_WIN
    process.setCreateProcessArgumentsModifier([](QProcess::CreateProcessArguments* args){args->flags|=CREATE_NO_WINDOW;});
#endif
    process.setStandardOutputFile(QProcess::nullDevice());
    process.setStandardErrorFile(QProcess::nullDevice());
    process.start(executable,{input,output});
    if(!process.waitForStarted(5000))return fail(QStringLiteral("文档读取器无法启动：")+process.errorString());
    QElapsedTimer timer;timer.start();
    while(!process.waitForFinished(100)) {
        if(cancelled.load()||timer.elapsed()>60000) {
            process.kill();process.waitForFinished(5000);
            return fail(cancelled.load()?QStringLiteral("文档读取已取消。"):QStringLiteral("文档读取超过 60 秒，已停止读取器，进度保留。"));
        }
    }
    QFile result(output);
    if(!result.open(QIODevice::ReadOnly)||result.size()>128*1024*1024)return fail(QStringLiteral("文档读取失败或输出超过上限。"));
    QJsonParseError error;const auto doc=QJsonDocument::fromJson(result.readAll(),&error);const auto data=doc.object();
    if(error.error!=QJsonParseError::NoError||!data.value("ok").toBool()||process.exitStatus()!=QProcess::NormalExit||process.exitCode()!=0)
        return fail(data.value("error").toString(QStringLiteral("文档读取器返回异常。")));
    const auto lines=data.value("lines").toArray(),locations=data.value("locations").toArray();
    if(lines.isEmpty()||lines.size()!=locations.size()||lines.size()>500000)return fail(QStringLiteral("文档行及来源位置不完整。"));
    for(const auto& value:lines){if(!value.isString())return fail(QStringLiteral("文档行格式错误。"));out.lines.append(value.toString());}
    for(const auto& value:locations)out.locations.append(value.toString());
    for(const auto& value:data.value("warnings").toArray())out.warnings.append(value.toString());
    return out;
}
}
