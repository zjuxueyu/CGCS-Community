#include "io/AiImportProperties.h"
#include <cmath>
#include <numbers>

namespace gt::io {
QJsonObject importSectionProperties(const QJsonObject& geometry, QString* error) {
    const auto positive = [&](const char* key) {
        const auto v = geometry.value(QLatin1String(key));
        if (!v.isDouble() || !std::isfinite(v.toDouble()) || v.toDouble() <= 0)
            *error = QStringLiteral("截面尺寸必须为有限正数: ") + QLatin1String(key);
        return v.toDouble();
    };
    const auto shape = geometry.value("shape").toString();
    QJsonObject out;
    if (shape == "pipe" || shape == "circle") {
        const double d = positive("diameter");
        const double t = shape == "pipe" ? positive("thickness") : d / 2;
        if (shape == "pipe" && 2 * t >= d) *error = QStringLiteral("圆管壁厚必须小于外径的一半。");
        if (!error->isEmpty()) return {};
        const double inner = d - 2 * t;
        const double a = std::numbers::pi / 4 * (d*d - inner*inner);
        const double i = std::numbers::pi / 64 * (std::pow(d,4) - std::pow(inner,4));
        out = {{"area",a},{"Iy",i},{"Iz",i},{"J",2*i}};
    } else if (shape == "rectangle") {
        const double b = positive("width"), h = positive("height");
        if (!error->isEmpty()) return {};
        // The polar second moment is NOT the Saint-Venant torsion constant.
        // Leave J absent rather than silently assigning Iy + Iz.
        out = {{"area",b*h},{"Iy",b*std::pow(h,3)/12},{"Iz",h*std::pow(b,3)/12}};
    } else {
        *error = QStringLiteral("支持 pipe/circle/rectangle；其他截面需提供经过验证的属性。");
        return {};
    }
    for (const auto& v : out)
        if (!std::isfinite(v.toDouble()) || v.toDouble() <= 0) {
            *error = QStringLiteral("截面计算溢出或尺寸过小。"); return {};
        }
    return out;
}
}
