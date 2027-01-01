#pragma once

#include <QPushButton>
#include "analysis/DynamicAnalysisTypes.h"

class QCheckBox;
class QDoubleSpinBox;
namespace gt::model { class GuiModel; }

namespace gt::ui {

struct ContactSources {
    void setModel(const model::GuiModel& model, QCheckBox* autoSteps);
    void setTask(const analysis::DynamicAnalysisOptions& options);
    bool frictionActive(bool ground, bool rigid) const;
    int pairCount() const { return modelPairs >= 0 ? modelPairs : taskPairs; }
    int modelPairs = -1;
    int taskPairs = 0;
    bool modelRigid = false;
    bool modelPulleys = false;
    bool hasPairs = false;
    bool hasRepulsion = false;
};

class RigidContactFields;
class FrictionFields;
class ContactSpinBox;

// Ordinary time histories use the contact dialog. Drive curves place the
// friction controls in the editor and the normal law in the solver settings.
class ContactSettingsButton final : public QPushButton {
public:
    ContactSettingsButton(QCheckBox* ground, QDoubleSpinBox* friction, QCheckBox* autoSteps, QWidget* parent);
    void setModel(const model::GuiModel& model);
    bool modelDefinesPulleys() const { return sources_.modelPulleys; }
    void load(const analysis::DynamicAnalysisOptions& options);
    void save(analysis::DynamicAnalysisOptions& options) const;
    QWidget* createRigidSettings(QWidget* parent);
private:
    void refresh();
    void edit();
    QCheckBox* ground_;
    QDoubleSpinBox* friction_;
    QCheckBox* autoSteps_;
    ContactSources sources_;
    RigidContactFields* inlineRigid_ = nullptr;
    analysis::DynamicAnalysisOptions draft_;
};

class DriveContactPanel final : public QWidget {
    Q_OBJECT
public:
    DriveContactPanel(const model::GuiModel& model, const analysis::DynamicAnalysisOptions& options,
                      QCheckBox* gravity, QCheckBox* autoSteps, QWidget* parent);
    void save(analysis::DynamicAnalysisOptions& options) const;
    void setDynamic(bool dynamic);
    void setMultipleSpans(bool multiple);
    bool valid() const;
signals:
    void validityChanged(bool valid);
    void cableFrictionChanged(bool enabled);
private:
    bool event(QEvent* event) override;
    QCheckBox *ground_, *rigid_, *autoSteps_, *cable_;
    ContactSpinBox* cableMu_;
    FrictionFields* friction_;
};

} // namespace gt::ui
