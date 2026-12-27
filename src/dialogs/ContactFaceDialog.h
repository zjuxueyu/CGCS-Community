#pragma once
#include <QJsonObject>
class QWidget;
class QComboBox;
namespace gt::model { class GuiModel; }
namespace gt::ui {
void configureContactModes(QComboBox* box, const QJsonObject& previous);
QComboBox* contactMethodBox(QWidget* parent, const QJsonObject& row);
void storeContactMethod(QJsonObject& row, const QComboBox* box);
QString contactSurfaceLabel(const QJsonObject& row);
QJsonObject pickContactFaces(QWidget* owner,const model::GuiModel& model,const QJsonObject& previous={});
}
