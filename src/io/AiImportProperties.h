#pragma once
#include <QJsonObject>
#include <QString>

namespace gt::io {
// All dimensions and results remain in the source length unit; the workflow
// alone converts them to SI. No material database values are inferred here.
QJsonObject importSectionProperties(const QJsonObject& geometry, QString* error);
}
