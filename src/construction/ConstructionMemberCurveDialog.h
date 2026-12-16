#pragma once

#include <QDialog>
#include <functional>
#include "construction/ConstructionSimulationTypes.h"

namespace gt::construction {
// Reads successful construction frames; opening a curve never changes the plan.
class ConstructionMemberCurveDialog final : public QDialog {
public:
    ConstructionMemberCurveDialog(const gt::model::GuiModel& baseline,
                                  const ConstructionRunResult& result,
                                  const QString& selectedMember, int selectedFrame,
                                  std::function<void(int)> navigate,
                                  QWidget* parent = nullptr);
};
}
