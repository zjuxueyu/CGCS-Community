#pragma once

#include <QString>
#include <QStringList>

#include <vector>

#include "model/MembraneCuttingPatternService.h"

namespace gt::exporting {

// 膜裁剪施工图（DXF R12）导出选项。模型长度单位为 m；图纸几何按 1:1、以 mm
// 绘制，图框/文字按打印比例 1:N 放大（N 自动选取）。
struct MembraneCuttingDrawingOptions {
    // 缝边外放（每片每侧，自净尺寸线向外），m。
    double seamAllowance = 0.02;
    // 膜边界外放（索套/夹板边），m。
    double boundaryAllowance = 0.05;
    // 对位标记间距（沿缝 3D 弧长），m；<=0 只在缝两端标记。
    double matchMarkSpacing = 0.5;
    // 卷材有效幅宽，m；<=0 不做幅宽校核。
    double fabricWidth = 0.0;
    // 把每片转到经向水平（与卷材长度方向一致）。
    bool alignWarpHorizontal = true;
    // 图框、标题栏与说明。
    bool includeFrame = true;
    // 布片索引图（3D 膜面投影）。
    bool includeKeyPlan = true;
    // 每片角点坐标表。
    bool includeCoordinateTable = true;
    // 参考网格（MESH 层，默认关闭显示）。
    bool includeReferenceMesh = false;
    QString projectName;
    QString drawingTitle;
    QString drawingNumber;
    QString materialName;
    QString designer;
    // 为空时取当天日期。
    QString dateText;
};

struct MembraneCuttingDrawingPanelSummary {
    QString name;
    double netArea = 0.0;   // m²
    double cutArea = 0.0;   // m²
    double length = 0.0;    // m，净尺寸沿经向
    double width = 0.0;     // m，净尺寸垂直经向
    double cutWidth = 0.0;  // m，含外放的垂直经向宽度
    QStringList neighbours;
    int matchMarks = 0;
    int corners = 0;
    bool exceedsFabricWidth = false;
    int cutLineSelfIntersections = 0;
};

struct MembraneCuttingDrawingSummary {
    int seamCount = 0;
    int matchMarkCount = 0;
    double totalNetArea = 0.0;  // m²
    double totalCutArea = 0.0;  // m²
    int scaleDenominator = 1;
    QString sheetName;
    std::vector<MembraneCuttingDrawingPanelSummary> panels;
    QStringList warnings;
};

// 保存前检查整个批次。perPanelFiles=true 时还会拒绝超幅或需要重新裁剪的
// 单片下料文件。仅预检时不排版，sheetName 与 scaleDenominator 在导出后确定。
bool preflightMembraneCuttingDxf(const gt::model::MembraneCuttingPatternResult& result,
                                 const MembraneCuttingDrawingOptions& options,
                                 bool perPanelFiles,
                                 MembraneCuttingDrawingSummary* summaryOut = nullptr,
                                 QString* errorMessage = nullptr);

// 整套裁剪施工图：全部裁剪片 + 对位标记 + 尺寸 + 角点坐标表 + 明细表 +
// 布片索引图 + 说明 + 图框标题栏，写入单个 DXF。
bool exportMembraneCuttingDxf(const gt::model::MembraneCuttingPatternResult& result,
                              const MembraneCuttingDrawingOptions& options,
                              const QString& filePath,
                              MembraneCuttingDrawingSummary* summaryOut = nullptr,
                              QString* errorMessage = nullptr);

// 数控下料用：每片一个 DXF（<baseName>_<片号>.dxf），坐标即该片局部坐标
// （原点为净尺寸外包矩形左下角），不含图框与索引图。
bool exportMembraneCuttingPanelDxfs(const gt::model::MembraneCuttingPatternResult& result,
                                    const MembraneCuttingDrawingOptions& options,
                                    const QString& directory,
                                    const QString& baseName,
                                    QStringList* filesOut = nullptr,
                                    QString* errorMessage = nullptr);

} // namespace gt::exporting
