#pragma once

#include <QJsonObject>
#include <QSet>
#include <QString>

namespace gt::ai {

// Completion comes only from successful local workflow / load results, never
// from the language model's final flag or prose.
class ImportTask {
public:
    enum class Decision { Unrelated, Continue, Recover, Complete, AwaitingUser, Stalled, Limit };
    void request(const QString& input, const QString& output, bool load);
    void requestNewProject(const QString& input);
    void requestPropertySupplement(const QString& input) { requestNewProject(input); propertiesOnly_=true; }
    bool acceptsInput(const QString& input) const;
    bool expectsNewProject() const { return participates() && newProject_ && inputLocked_; }
    bool projectCreatedAt(int revision) const { return revision >= 0 && createdRevision_ == revision; }
    void observeProjectCreation(bool ok, int revision, bool cancelled = false);
    void onUserMessage(bool resumeImport);
    void observeWorkflow(const QString& action, bool ok, const QJsonObject& result,
                         const QJsonObject& snapshot);
    void observeLoad(bool ok, const QString& path);
    void observeCacheRead(bool ok, const QJsonObject& data);
    QJsonObject recoveryRequest() const;
    bool participates() const { return active_ && participating_; }
    Decision next(int loopDepth);
    QString summary() const;
    QString continuation() const;
    QString completionMessage() const;

private:
    bool active_ = false, participating_ = false, started_ = false, loadRequired_ = false;
    bool halted_ = false;
    bool newProject_ = false, inputLocked_ = false, creationDeferred_ = false;
    bool propertiesOnly_ = false;
    int createdRevision_ = -1;
    QString input_, output_, exported_, loaded_;
    int exportRevision_ = -1;
    QJsonObject snapshot_;
    QByteArray previousProgress_;
    int idleTurns_ = 0;
    int recoveryAttempts_ = 0;
    QString lastAction_;
    QSet<QByteArray> inspectedPages_;
    bool complete() const;
    bool waitingForUser() const;
    QByteArray progress() const;
};

} // namespace gt::ai
