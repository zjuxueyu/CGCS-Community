#pragma once

#include <functional>
#include <QImage>
#include <QString>
#include <QVector>

namespace gt::exporting {

// FrameProvider is called synchronously in ascending order. A null frame
// aborts the encode, e.g. when the user cancels an expensive offline render.
using FrameProvider = std::function<QImage(int)>;
bool writeStreamToMp4(const QString& filePath, int frameCount, int fps,
                      const FrameProvider& provider, QString* errorMessage = nullptr);

bool writeFramesToMp4(const QString& filePath,
                      const QVector<QImage>& frames,
                      int fps,
                      QString* errorMessage = nullptr);

} // namespace gt::exporting
