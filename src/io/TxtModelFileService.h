#pragma once

#include <QString>

#include "io/LoadProgress.h"
#include "model/GuiModel.h"

namespace gt::io {

class TxtModelFileService {
public:
    static bool saveGuiModel(const QString& filePath,
                             const gt::model::GuiModel& guiModel,
                             QString* errorMessage = nullptr);
    static bool loadGuiModel(const QString& filePath,
                             gt::model::GuiModel& guiModel,
                             QString* errorMessage = nullptr,
                             const LoadProgressCallback& progressCallback = {});
};

} // namespace gt::io
