#pragma once

#include <algorithm>
#include <initializer_list>

#include <QFontMetricsF>
#include <QString>

namespace gt::ui {

// 按刻度文字实际字宽计算绘图区边距：返回能完整容纳最宽刻度的边距，
// 避免科学计数法长数字（如 -1.2345e-05）被固定宽度的窄矩形裁掉。
inline qreal plotMarginForTicks(const QFontMetricsF& metrics,
                                std::initializer_list<QString> tickLabels,
                                qreal minimumMargin,
                                qreal padding) {
    qreal widest = 0.0;
    for (const QString& label : tickLabels) {
        widest = std::max(widest, metrics.horizontalAdvance(label));
    }
    return std::max(minimumMargin, widest + padding);
}

} // namespace gt::ui
