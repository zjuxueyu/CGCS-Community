#pragma once

#include "model/AxialSpring.h"
#include "ui/UiLanguage.h"
#include <QJsonArray>

namespace gt::ui {

inline QString springModeLabel(const QString& mode) {
    if (mode == "compression") return isEnglish() ? "Compression only" : "压簧 · 仅受压";
    if (mode == "tension") return isEnglish() ? "Tension only" : "拉簧 · 仅受拉";
    if (mode == "damper") return isEnglish() ? "Damper" : "纯阻尼器";
    return isEnglish() ? "Bilateral spring" : "双向弹簧";
}

inline QList<QPair<QString, QString>> springProperties(const gt::model::Element& e, double length) {
    const auto s = gt::model::springSettings(e);
    const auto mode = s["mode"].toString();
    auto value = [](double number, const QString& unit) { return QString::number(number, 'g', 8) + ' ' + unit; };
    QList<QPair<QString, QString>> rows;
    rows.append({isEnglish() ? "Type" : "类型", springModeLabel(mode)});
    rows.append({isEnglish() ? "Installed length" : "安装长度", value(length * 1000., "mm")});
    if (mode != "damper") {
        rows.append({isEnglish() ? "Free length" : "自由长度", value(e.restLength * 1000., "mm")});
        rows.append({isEnglish() ? "Extension" : "初伸长", value((length - e.restLength) * 1000., "mm")});
        if (gt::model::validateSpringSettings(s).isEmpty())
            rows.append({isEnglish() ? "Initial force" : "初始轴力", value(gt::model::springForce(s, length), "N")});
        const auto count = s["curve"].toArray().size();
        if (count) rows.append({isEnglish() ? "Curve points" : "曲线点数", QString::number(count)});
        else rows.append({isEnglish() ? "Stiffness" : "刚度", value(s["stiffness"].toDouble(), "N/m")});
    }
    rows.append({isEnglish() ? "Damping" : "阻尼", value(s["damping"].toDouble(), "N·s/m")});
    rows.append({isEnglish() ? "Mass" : "质量", value(s["mass"].toDouble(), "kg")});
    if (s["solidLength"].toDouble() > 0.) {
        rows.append({isEnglish() ? "Solid length" : "压并长度", value(s["solidLength"].toDouble() * 1000., "mm")});
        rows.append({isEnglish() ? "Stop stiffness" : "限位刚度", value(s["stopStiffness"].toDouble(), "N/m")});
    }
    return rows;
}

} // namespace gt::ui
