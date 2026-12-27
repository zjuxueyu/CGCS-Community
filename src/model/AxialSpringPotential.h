#pragma once
#include <QJsonArray>
#include <QJsonObject>
#include <algorithm>
#include <cmath>

namespace gt::model {
// All coordinates are SI. The integral is referenced to zero extension.
// For each inner knot, integrate its slope jump on the side away from
// zero. This avoids subtraction of large offsets near the unloaded state.
template<class S>
S axialSpringPotential(const QJsonObject& data,const S& length,const S& freeLength) {
    using std::fmax;
    const auto mode=data["mode"].toString();
    if(mode=="damper") return S(0.);
    S x=length-freeLength;
    if(mode=="tension") x=fmax(x,S(0.));
    if(mode=="compression") x=-fmax(-x,S(0.));
    const auto curve=data["curve"].toArray();
    S energy=0.;
    if(curve.isEmpty()) energy=.5*data["stiffness"].toDouble()*x*x;
    else {
        auto slope=[&](int i) {
            auto a=curve.at(i).toArray(),b=curve.at(i+1).toArray();
            return (b.at(1).toDouble()-a.at(1).toDouble())/(b.at(0).toDouble()-a.at(0).toDouble());
        };
        double base=slope(0);
        for(int i=1;i+1<curve.size();++i) {
            double knot=curve.at(i).toArray().at(0).toDouble();
            double jump=slope(i)-slope(i-1);
            if(knot<0.) {
                base+=jump;
                S d=fmax(knot-x,S(0.));
                energy-=.5*jump*d*d;
            } else {
                S d=fmax(x-knot,S(0.));
                energy+=.5*jump*d*d;
            }
        }
        energy+=.5*base*x*x;
    }
    if(data["solidLength"].toDouble()>0.) {
        S gap=fmax(data["solidLength"].toDouble()-length,S(0.));
        energy+=.5*data["stopStiffness"].toDouble()*gap*gap;
    }
    return energy;
}
}
