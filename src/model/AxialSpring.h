#pragma once
#include "model/GuiModel.h"

namespace gt::model {
inline bool isAxialSpring(const Element& e) {
    return e.role==QStringLiteral("Spring") && isLineElement(e);
}
QJsonObject defaultSpringSettings(double length);
QJsonObject springSettings(const Element& e);
QString validateSpringSettings(const QJsonObject& settings);
int setAxialSpring(GuiModel&,int elementId,const QString& name,int a,int b,
                   const QJsonObject& settings,QString* error=nullptr);
double springEnergy(const QJsonObject&,double length);
double springForce(const QJsonObject&,double length);
double springViscousForce(const QJsonObject&,double length,double rate);
}
