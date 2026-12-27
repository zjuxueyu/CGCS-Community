#pragma once

#include <QPushButton>
#include "analysis/DynamicAnalysisTypes.h"

class QCheckBox;
class QDoubleSpinBox;
namespace gt::model { class GuiModel; }

namespace gt::ui {

// Shared between the time-history and joint-drive editors. Advanced values
// stay in the parent dialog draft until that editor itself is accepted.
class ContactSettingsButton final : public QPushButton {
public:
    ContactSettingsButton(QCheckBox* ground, QDoubleSpinBox* friction, QCheckBox* autoSteps, QWidget* parent);
    void setModel(const model::GuiModel& model);
    bool modelDefinesPulleys() const { return modelPulleys_; }
    void load(const analysis::DynamicAnalysisOptions& options);
    void save(analysis::DynamicAnalysisOptions& options) const;
private:
    void refresh();
    void edit();
    QCheckBox* ground_;
    QDoubleSpinBox* friction_;
    QCheckBox* autoSteps_;
    int pairCount() const { return modelPairs_ >= 0 ? modelPairs_ : taskPairs_; }
    int modelPairs_ = -1;
    int taskPairs_ = 0;
    bool modelRigid_ = false;
    bool modelPulleys_ = false;
    bool hasPairs_ = false;
    bool hasRepulsion_ = false;
    analysis::DynamicAnalysisOptions draft_;
};
} // namespace gt::ui
