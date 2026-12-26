#pragma once

#include "modelling/TurnedSection.h"

namespace gt::model { class GuiModel; }
namespace gt::geometry { class GeometryWorkbench; }

namespace gt::geometry::turned {

enum class Preset { Sleeve, Piston, Bushing };

const std::vector<QPointF>& profile(Preset preset);
QString presetName(Preset preset);

// 界面与智能体共用同一套截面、形体生成和对象更新路径。
gt::modelling::solid::TurnedSection readSection(const GeometryWorkbench& workbench,
                                               const gt::model::GuiModel& model,
                                               int objectId);
gt::modelling::solid::Result makeShape(const gt::modelling::solid::TurnedSection& section);
int applyShape(GeometryWorkbench& workbench, int objectId, const QString& name,
               const gt::modelling::solid::Shape& shape);

} // namespace gt::geometry::turned
