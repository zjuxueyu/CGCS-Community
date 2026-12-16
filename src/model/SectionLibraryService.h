#pragma once

#include <QJsonArray>
#include <QJsonObject>
#include <QString>
#include <QStringList>
#include <QVector>

namespace gt::sections {

struct SteelProfileRecord {
    QString name;
    QString series;
    QString seriesLabel;
    QString standard;
    QString shape;
    // Ready-to-use section parameters in metres, including "shape",
    // "designation" and (when known) "standard".
    QJsonObject sectionParameters;
};

// Standard rolled and cold-formed profiles from sections/steel_profile_library.json,
// followed by the circular tube library as series "CHS".
QVector<SteelProfileRecord> steelProfileLibrary(QString* errorMessage = nullptr);

// Every record of the circular tube / cable library (no keyword or count limit),
// each item shaped like the "items" of queryCircularTubeLibrary / queryCableLibrary.
QJsonArray circularTubeLibraryItems(QString* errorMessage = nullptr);
QJsonArray cableLibraryItems(QString* errorMessage = nullptr);

QJsonObject queryCircularTubeLibrary(const QJsonObject& parameters, QString* errorMessage = nullptr);
QJsonObject queryCableLibrary(const QJsonObject& parameters, QString* errorMessage = nullptr);
QJsonObject selectCircularTubeSection(const QJsonObject& parameters, QString* errorMessage = nullptr);
QJsonObject selectCableSection(const QJsonObject& parameters, QString* errorMessage = nullptr);
bool findCircularTubeSection(const QString& sectionName, QJsonObject* sectionOut, QString* errorMessage = nullptr);
bool findCableSection(const QString& sectionName, QJsonObject* sectionOut, QString* errorMessage = nullptr);

} // namespace gt::sections
