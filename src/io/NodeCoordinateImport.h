#pragma once

#include <QString>
#include <array>
#include <vector>

namespace gt::io {

// 节点坐标文本（txt/csv）批量导入。
struct NodeCoordinateRow {
    int lineNumber = 0;
    // 首列为编号/名称时的原始值，否则为空。
    QString label;
    // 已换算为 m。
    std::array<double, 3> coord = {0.0, 0.0, 0.0};
};

struct NodeCoordinateIssue {
    int lineNumber = 0;
    QString reason;
};

enum class NodeCoordinateLayout {
    Auto = 0,
    Xyz,
    LabelXyz
};

struct NodeCoordinateParseResult {
    std::vector<NodeCoordinateRow> rows;
    std::vector<NodeCoordinateIssue> skipped;
    // 实际采用的列格式（Auto 时为识别结果）。
    NodeCoordinateLayout layout = NodeCoordinateLayout::Xyz;
};

// 每行一个点，列用空格、制表符、逗号或分号分隔；空行与 #、//、!、; 开头的注释行忽略。
//   X Y Z 格式：前三列为坐标（只有两列时 Z = 0），多余列忽略；
//   编号 X Y Z 格式：首列为编号/名称，其后三列为坐标。
// Auto：出现“非数值 + 三个数值”的行，或各行都至少 4 列且首列均为整数时按编号格式，否则按 XYZ。
// 无法解析的行（如表头）记入 skipped。lengthScale 为文件长度单位到 m 的换算系数。
NodeCoordinateParseResult parseNodeCoordinateText(const QString& text,
                                                  double lengthScale = 1.0,
                                                  NodeCoordinateLayout layout = NodeCoordinateLayout::Auto);

// 读取文本文件：优先按 UTF-8 解码，含非法 UTF-8 序列时按系统本地编码（如 GBK）解码。
bool readNodeCoordinateFile(const QString& filePath, QString* text, QString* errorMessage);

// 标记与 existingPoints 或文件中前面的行重合（各坐标差均 ≤ tolerance）的行。
std::vector<bool> markCoincidentRows(const std::vector<NodeCoordinateRow>& rows,
                                     const std::vector<std::array<double, 3>>& existingPoints,
                                     double tolerance = 1.0e-6);

} // namespace gt::io
