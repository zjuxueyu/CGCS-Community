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
    void load(const analysis::DynamicAnalysisOptions& options);
    void save(analysis::DynamicAnalysisOptions& options) const;
private:
    void refresh();
    void edit();
    QCheckBox* ground_;
    QDoubleSpinBox* friction_;
    QCheckBox* autoSteps_;
    bool hasPairs_ = false;
    bool hasRepulsion_ = false;
    analysis::DynamicAnalysisOptions draft_;
};
} // namespace gt::ui
