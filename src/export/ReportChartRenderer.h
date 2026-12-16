#pragma once

#include <QByteArray>
#include <QColor>
#include <QImage>
#include <QPointF>
#include <QString>
#include <QVector>

namespace gt::exporting {

// 纯 C++ / Qt QPainter 高清工程 2D 图表渲染器（白底、规范网格、图例、限值参考线）。
class ReportChartRenderer {
public:
    struct LineSeries {
        QString name;
        QColor color = QColor(27, 54, 93);
        QVector<QPointF> points;
        bool showMarkers = false;
        bool dashed = false;
    };

    struct HorizontalRefLine {
        double value = 0.0;
        QString label;
        QColor color = QColor(176, 42, 55);
    };

    struct BarItem {
        QString label;
        double value = 0.0;
        QColor color = QColor(31, 78, 121);
    };

    static QByteArray encodePng(const QImage& image);

    // 折线/曲线图（用于荷载-位移曲线、动力时程曲线、施工阶段响应曲线）
    static QImage renderLineChart(const QString& title,
                                  const QString& xLabel,
                                  const QString& yLabel,
                                  const QVector<LineSeries>& series,
                                  const QVector<HorizontalRefLine>& refLines = {},
                                  int width = 1440,
                                  int height = 820);

    // 柱状图/直方图（用于模态频率分布、构件规范利用率分布直方图、分组内力统计）
    static QImage renderBarChart(const QString& title,
                                 const QString& xLabel,
                                 const QString& yLabel,
                                 const QVector<BarItem>& items,
                                 const QVector<HorizontalRefLine>& refLines = {},
                                 bool showValueLabels = true,
                                 int width = 1440,
                                 int height = 800);
};

} // namespace gt::exporting
