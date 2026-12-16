#pragma once

#include <array>
#include <vector>

#include <QString>

namespace gt::analysis {

// 内置地震波（嵌入 Qt 资源 :/resources/seismic/*.txt）。
struct BuiltInGroundMotion {
    QString key;          // 唯一标识
    QString displayName;  // 显示名（含 PGA 等）
    QString resourcePath; // Qt 资源路径，如 ":/resources/seismic/el_centro_1940_ns.txt"
};

struct GroundMotionRecord {
    QString name;
    std::vector<std::array<double, 2>> accelTable; // {时间(s), a_g(m/s²)}
    double dt = 0.0;       // 记录步长
    double pga = 0.0;      // 峰值地面加速度(m/s²)
    double duration = 0.0; // 记录总时长(s)
};

class GroundMotionLibrary {
public:
    // 内置波列表。
    static std::vector<BuiltInGroundMotion> builtInList();

    // 解析地震波文本：支持 PEER AT2（NPTS/DT 头，单位 g→m/s²）与 2 列 "time accel"(m/s²)。
    static bool parseText(const QString& content,
                          GroundMotionRecord* record,
                          QString* errorOut = nullptr);

    // 从文件（含 Qt 资源 ":/...") 读取并解析。
    static bool loadFile(const QString& path,
                         GroundMotionRecord* record,
                         QString* errorOut = nullptr);
};

} // namespace gt::analysis
