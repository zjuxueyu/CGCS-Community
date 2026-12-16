#pragma once

#include <QColor>
#include <QJsonArray>
#include <QVector>
#include <QVector3D>

#include <vector>

#include "SceneViewportWidget.h"
#include "model/GuiModel.h"

namespace gt::ai {

std::vector<int> connectedType1MembraneRegion(const gt::model::GuiModel& model,
                                              const std::vector<int>& seedElementIds);
QVector3D generalizedNodeCenter(const gt::model::GuiModel& model, int ownerId);
QVector3D elementCenter(const gt::model::GuiModel& model, int elementId);
QJsonArray highlightColorNamesJson();
QColor highlightColor(const QString& colorName, bool* okOut = nullptr);
void appendUniqueInt(QVector<int>& values, int value);
void appendUniqueMarker(QVector<SceneViewportWidget::PreviewMarker>& markers,
                        const SceneViewportWidget::PreviewMarker& marker);
void appendUniqueSegment(QVector<SceneViewportWidget::PreviewSegment>& segments,
                         const SceneViewportWidget::PreviewSegment& segment);
void appendUniqueText(QVector<SceneViewportWidget::PreviewText>& texts,
                      const SceneViewportWidget::PreviewText& text);
// 数值着色：signedValues 时为发散色阶（负蓝、零绿、正红），否则按 |value|/maxAbs 从蓝到红。
QColor valueRampColor(double value, double maxAbs, bool signedValues);
// 视角的中文描述，例如“俯视（视线沿 -Z）”“正视（视线沿 +Y）”“斜视，视线≈(0.52,0.74,-0.42)，从上方”。
QString viewDirectionText(float yawDeg, float pitchDeg);
// 聊天中引用对象的统一写法“类别 #id”：索/杆/膜/线单元、梁、节点、子节点、约束、点荷载、线荷载、面荷载。
// 用户右键“问 AI”插入的引用和 AI 回复里的可点击链接都用这种写法。
QString referenceLabel(const gt::model::GuiModel& model, const QString& kind, int id);

} // namespace gt::ai
