#pragma once
#include <QJsonObject>
namespace gt::io {
// Both inputs are validated local data. Only import placeholders still equal
// to their original values can change. Geometry and unrelated edits survive.
QJsonObject mergeImportProperties(QJsonObject* model, const QJsonObject& properties);
}
