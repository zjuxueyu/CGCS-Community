#pragma once
class QWidget;
namespace gt::model { class GuiModel; struct MembraneCuttingPatternResult; }

// Returns true only after both solves, review and an explicit Apply action.
bool reviewMembraneCutBack(QWidget* parent, const gt::model::GuiModel& design,
                           const gt::model::GuiModel& assembled,
                           const gt::model::MembraneCuttingPatternResult& pattern,
                           gt::model::GuiModel* accepted);
