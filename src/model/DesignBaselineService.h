#pragma once

#include "model/GuiModel.h"

namespace gt::model {

struct DesignBaselineSummary {
    int updatedCount = 0;
    int convertedType0Count = 0;
};

class DesignBaselineService {
public:
    static bool applyType1Baseline(GuiModel& guiModel,
                                   DesignBaselineSummary* summaryOut = nullptr,
                                   QString* errorMessage = nullptr);
};

} // namespace gt::model
