#pragma once

#include "analysis/AnalysisTaskTypes.h"
#include <QWidget>

class QCheckBox;
class QComboBox;
class QDoubleSpinBox;
class QLabel;
class QTableWidget;

bool editMotorOptimization(QWidget* parent, const gt::model::GuiModel& model,
                           gt::analysis::AnalysisTask& task);

// Only collects inputs. The saved task and all its output belong to the
// standard dynamic time-history workflow.
class JointDrivePanel final : public QWidget {
public:
    explicit JointDrivePanel(QWidget* parent);
    void populate(const gt::model::GuiModel&, const gt::analysis::AnalysisTaskState&);
    bool hasCommands() const;
    bool reviewRequested() const;
    bool validateTime();
    gt::analysis::AnalysisTask makeTask(int id, const QString& name) const;

private:
    QTableWidget* axes_;
    QLabel* hint_;
    QComboBox* properties_;
    QDoubleSpinBox *duration_, *dt_, *mu_;
    QCheckBox *weight_, *ground_, *review_, *autoSteps_;
};
