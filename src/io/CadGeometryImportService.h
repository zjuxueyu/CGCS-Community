#pragma once

#include <QString>

#include "io/LoadProgress.h"
#include "model/GuiModel.h"

namespace gt::io {

class CadGeometryImportService {
public:
    static bool loadGuiModel(const QString& filePath,
                             gt::model::GuiModel& guiModel,
                             QString* errorMessage = nullptr,
                             const LoadProgressCallback& progressCallback = {});
};

} // namespace gt::io
