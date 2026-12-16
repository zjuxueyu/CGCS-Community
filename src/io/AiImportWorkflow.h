#pragma once

#include <QJsonArray>
#include <QJsonObject>
#include <QMap>
#include <QSet>
#include <QStringList>
#include <QVector>
#include <atomic>
#include <memory>

namespace gt::io {

// The AI interprets source semantics; this object owns the ordered, transactional
// extraction state and the deterministic conversion to the native model format.
// One instance belongs to one MainWindow, with no network or script execution.
class AiImportWorkflow {
public:
    QJsonObject execute(const QJsonObject& request);
    // Only the UI handler calls this after an explicit human action. It is not
    // exposed through execute(), so model-generated tool JSON cannot confirm.
    QJsonObject recordUserAnswer(const QString& id, const QString& answer, bool accepted);
    // Local application API: validates the current snapshot without writing a file.
    // The model is never returned as an AI tool payload.
    QJsonObject prepareProject(QJsonObject* model) const;
    QJsonObject prepareProperties(QJsonObject* properties) const;
    QJsonObject snapshot() const { return status(); }
    // Application-owned persistence. These methods are deliberately not AI tools.
    bool saveCheckpoint(const QString& path, QString* error = nullptr) const;
    bool restoreCheckpoint(const QString& path, const QString& expectedInput, QString* error = nullptr);
    void setCancelled(bool cancelled) { cancelled_->store(cancelled); }
    std::shared_ptr<std::atomic_bool> cancellationToken() const { return cancelled_; }

private:
    struct Source {
        QString path;
        QString hash;
        QString encoding;
        QString problem;
        QStringList lines;
        QSet<int> readLines;
        QMap<int, QMap<int, int>> readRanges;
        qint64 readCharacters = 0;
        int nextUnreadLine = 1;
        qint64 size = 0;
        QJsonArray outline;
        bool indexed = false;
        int outlineFirst = 1;
        int outlineNext = 0;
        int indexBuilds = 0;
        QJsonArray resolvedBlocks;
        QStringList locations;
        QStringList readerWarnings;
    };
    QString root_;
    QString inputPath_;
    bool singleFile_ = false;
    bool propertiesOnly_ = false;
    QVector<Source> sources_;
    QMap<QString, QJsonArray> records_;
    QMap<QString, QMap<QString, QJsonObject>> recordIndex_;
    QMap<QString, QString> completionNotes_;
    QMap<QString, QJsonObject> questions_;
    int stage_ = 0;
    int revision_ = 0;
    QJsonObject unitFocus_;
    QJsonObject activePlan_;
    int planCursor_ = 0;
    std::shared_ptr<std::atomic_bool> cancelled_ = std::make_shared<std::atomic_bool>(false);
    QMap<QString, QString> completedPlans_;

    QJsonObject start(const QJsonObject& request);
    QJsonObject ask(const QJsonObject& request);
    QJsonObject read(const QJsonObject& request);
    QJsonObject search(const QJsonObject& request);
    QJsonObject outline(const QJsonObject& request);
    QJsonObject locate(const QJsonObject& request);
    QJsonObject previewTable(const QJsonObject& request);
    QJsonObject audit(const QJsonObject& request);
    QJsonObject context(const QJsonObject& request);
    QJsonObject unitContext() const;
    QJsonObject propertyContext() const;
    QJsonObject structureContext() const;
    void markRead(Source& source, int line, int start, int end);
    QJsonObject statusPage(const QJsonObject& request) const;
    QJsonObject submit(const QJsonObject& request, bool localBatch = false);
    QJsonObject mapTable(const QJsonObject& request);
    QJsonObject commandIndex(const QJsonObject& request);
    QJsonObject evaluateExpressions(const QJsonObject& request);
    QJsonObject mapCommands(const QJsonObject& request);
    QJsonObject finish(const QJsonObject& request);
    QJsonObject status() const;
    QJsonObject exportModel(const QJsonObject& request) const;
    QString validateEvidence(const QJsonObject& record) const;
    QString validateRecord(const QString& stage, const QJsonObject& record) const;
    QJsonObject compile(QJsonArray* errors) const;
    QJsonObject executePlan(const QJsonObject& request);
    QJsonObject classifyBlock(const QJsonObject& request);
    QJsonObject deriveSections(const QJsonObject& request);
    QJsonObject knownFormatPlan() const;
    QJsonObject planTemplate(const QJsonObject& request);
    bool lineResolved(const Source& source, int line) const;
};

} // namespace gt::io
