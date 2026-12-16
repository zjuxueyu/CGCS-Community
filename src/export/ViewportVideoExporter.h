#pragma once

#include <QImage>
#include <QString>
#include <QVector>

namespace gt::exporting {

bool writeFramesToMp4(const QString& filePath,
                      const QVector<QImage>& frames,
                      int fps,
                      QString* errorMessage = nullptr);

} // namespace gt::exporting
