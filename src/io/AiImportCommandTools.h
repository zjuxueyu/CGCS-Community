#pragma once
#include <QMap>
#include <QSet>
#include <QStringList>
#include <QVector>
#include <QJsonObject>

namespace gt::io {
struct ImportCommand {
    int line=0;
    int statement=0;
    QString command;
    QStringList cells; // command at 0, arguments from 1
};
struct ImportScalar {
    double value=0;
    QSet<int> lines;
    QString error;
};
using ImportScalars=QMap<QString,ImportScalar>;
struct ImportSelectorContext {
    int ordinal=0;
    const ImportScalars* scalars=nullptr;
    QSet<int>* dependencies=nullptr;
    const QMap<QString,QJsonObject>* nodes=nullptr;
    QSet<QString>* lengthContexts=nullptr;
};
// Lexical parsing only. No source command is sent to a shell or ANSYS.
QVector<ImportCommand> parseImportCommands(const QStringList& lines,int last,QString* error);
ImportScalar evaluateImportScalar(const QString& expression,const ImportScalars& scalars);
void observeImportAssignment(const ImportCommand& command,ImportScalars* scalars);
bool importControlFlow(const QString& command);
}
