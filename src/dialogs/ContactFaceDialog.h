#pragma once
#include <QJsonObject>
class QWidget;
namespace gt::model { class GuiModel; }
namespace gt::ui {
QJsonObject pickContactFaces(QWidget* owner,const model::GuiModel& model,const QJsonObject& previous={});
}
