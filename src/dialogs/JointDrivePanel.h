#pragma once
#include "analysis/AnalysisTaskTypes.h"

class QWidget;
bool editMotorOptimization(QWidget* parent, const gt::model::GuiModel& model,
                           gt::analysis::AnalysisTask& task);
