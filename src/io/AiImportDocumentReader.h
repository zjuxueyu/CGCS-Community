#pragma once
#include <QByteArray>
#include <QStringList>
#include <atomic>
namespace gt::io {
struct ImportDocumentText { QStringList lines, locations, warnings; QString error; };
ImportDocumentText readImportDocument(const QByteArray& snapshot, const std::atomic_bool& cancelled);
}
