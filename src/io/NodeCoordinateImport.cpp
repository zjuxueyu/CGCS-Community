#include "io/NodeCoordinateImport.h"

#include <QFile>
#include <QRegularExpression>
#include <QStringDecoder>
#include <QStringList>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <unordered_map>

namespace gt::io {

namespace {

struct SplitLine {
    int lineNumber = 0;
    QStringList tokens;
};

bool isCommentLine(const QString& line) {
    return line.startsWith(QLatin1Char('#')) || line.startsWith(QStringLiteral("//"))
           || line.startsWith(QLatin1Char('!')) || line.startsWith(QLatin1Char(';'));
}

bool parseNumber(const QString& token, double* value) {
    bool ok = false;
    const double parsed = token.toDouble(&ok);
    if (!ok || !std::isfinite(parsed)) {
        return false;
    }
    if (value != nullptr) {
        *value = parsed;
    }
    return true;
}

bool isIntegerToken(const QString& token) {
    double value = 0.0;
    return parseNumber(token, &value) && std::abs(value - std::round(value)) < 1.0e-9;
}

NodeCoordinateLayout detectLayout(const std::vector<SplitLine>& lines) {
    bool sawRow = false;
    bool allLabelled = true;
    for (const SplitLine& line : lines) {
        const QStringList& tokens = line.tokens;
        if (tokens.size() >= 4 && !parseNumber(tokens[0], nullptr) && parseNumber(tokens[1], nullptr)
            && parseNumber(tokens[2], nullptr) && parseNumber(tokens[3], nullptr)) {
            return NodeCoordinateLayout::LabelXyz;
        }
        // 表头等首列非数值的行不参与判别。
        if (tokens.isEmpty() || !parseNumber(tokens[0], nullptr)) {
            continue;
        }
        sawRow = true;
        if (tokens.size() < 4 || !isIntegerToken(tokens[0])) {
            allLabelled = false;
        }
    }
    return sawRow && allLabelled ? NodeCoordinateLayout::LabelXyz : NodeCoordinateLayout::Xyz;
}

struct CellKey {
    std::int64_t x = 0;
    std::int64_t y = 0;
    std::int64_t z = 0;
    bool operator==(const CellKey& other) const noexcept {
        return x == other.x && y == other.y && z == other.z;
    }
};

struct CellKeyHash {
    std::size_t operator()(const CellKey& key) const noexcept {
        std::uint64_t h = static_cast<std::uint64_t>(key.x) * 0x9E3779B97F4A7C15ULL;
        h ^= static_cast<std::uint64_t>(key.y) + 0x9E3779B97F4A7C15ULL + (h << 6) + (h >> 2);
        h ^= static_cast<std::uint64_t>(key.z) + 0x9E3779B97F4A7C15ULL + (h << 6) + (h >> 2);
        return static_cast<std::size_t>(h);
    }
};

} // namespace

NodeCoordinateParseResult parseNodeCoordinateText(const QString& text, double lengthScale, NodeCoordinateLayout layout) {
    static const QRegularExpression separators(QStringLiteral("[\\s,，;；]+"));
    const double scale = std::isfinite(lengthScale) && lengthScale > 0.0 ? lengthScale : 1.0;

    std::vector<SplitLine> lines;
    const QStringList rawLines = text.split(QRegularExpression(QStringLiteral("\\r\\n|\\r|\\n")));
    lines.reserve(static_cast<std::size_t>(rawLines.size()));
    for (int index = 0; index < rawLines.size(); ++index) {
        const QString line = rawLines[index].trimmed();
        if (line.isEmpty() || isCommentLine(line)) {
            continue;
        }
        lines.push_back(SplitLine{index + 1, line.split(separators, Qt::SkipEmptyParts)});
    }

    NodeCoordinateParseResult result;
    result.layout = layout == NodeCoordinateLayout::Auto ? detectLayout(lines) : layout;
    const bool labelled = result.layout == NodeCoordinateLayout::LabelXyz;
    const int firstCoordinate = labelled ? 1 : 0;
    result.rows.reserve(lines.size());
    for (const SplitLine& line : lines) {
        const QStringList& tokens = line.tokens;
        const int available = static_cast<int>(tokens.size()) - firstCoordinate;
        const int required = labelled ? 3 : 2;
        if (available < required) {
            result.skipped.push_back({line.lineNumber, QStringLiteral("列数不足")});
            continue;
        }
        NodeCoordinateRow row;
        row.lineNumber = line.lineNumber;
        bool ok = true;
        for (int axis = 0; axis < 3 && ok; ++axis) {
            if (axis >= available) {
                break; // 两列数据：Z = 0
            }
            double value = 0.0;
            ok = parseNumber(tokens[firstCoordinate + axis], &value);
            row.coord[static_cast<std::size_t>(axis)] = value * scale;
        }
        if (!ok) {
            result.skipped.push_back({line.lineNumber, QStringLiteral("含非数值（表头或格式错误）")});
            continue;
        }
        if (labelled) {
            row.label = tokens[0];
        }
        result.rows.push_back(row);
    }
    return result;
}

bool readNodeCoordinateFile(const QString& filePath, QString* text, QString* errorMessage) {
    QFile file(filePath);
    if (!file.open(QIODevice::ReadOnly)) {
        if (errorMessage != nullptr) {
            *errorMessage = file.errorString();
        }
        return false;
    }
    const QByteArray bytes = file.readAll();
    QStringDecoder utf8(QStringDecoder::Utf8);
    QString decoded = utf8.decode(bytes);
    if (utf8.hasError()) {
        QStringDecoder local(QStringDecoder::System);
        decoded = local.decode(bytes);
    }
    if (text != nullptr) {
        *text = decoded;
    }
    return true;
}

std::vector<bool> markCoincidentRows(const std::vector<NodeCoordinateRow>& rows,
                                     const std::vector<std::array<double, 3>>& existingPoints,
                                     double tolerance) {
    std::vector<bool> coincident(rows.size(), false);
    const double cell = std::max(tolerance, 1.0e-12);
    std::unordered_map<CellKey, std::vector<std::array<double, 3>>, CellKeyHash> grid;
    const auto keyOf = [cell](const std::array<double, 3>& p) {
        return CellKey{static_cast<std::int64_t>(std::floor(p[0] / cell)),
                       static_cast<std::int64_t>(std::floor(p[1] / cell)),
                       static_cast<std::int64_t>(std::floor(p[2] / cell))};
    };
    const auto insert = [&](const std::array<double, 3>& p) { grid[keyOf(p)].push_back(p); };
    const auto hasNeighbour = [&](const std::array<double, 3>& p) {
        const CellKey center = keyOf(p);
        for (std::int64_t dx = -1; dx <= 1; ++dx) {
            for (std::int64_t dy = -1; dy <= 1; ++dy) {
                for (std::int64_t dz = -1; dz <= 1; ++dz) {
                    const auto it = grid.find(CellKey{center.x + dx, center.y + dy, center.z + dz});
                    if (it == grid.end()) {
                        continue;
                    }
                    for (const auto& q : it->second) {
                        if (std::abs(p[0] - q[0]) <= tolerance && std::abs(p[1] - q[1]) <= tolerance
                            && std::abs(p[2] - q[2]) <= tolerance) {
                            return true;
                        }
                    }
                }
            }
        }
        return false;
    };
    for (const auto& point : existingPoints) {
        insert(point);
    }
    for (std::size_t index = 0; index < rows.size(); ++index) {
        if (hasNeighbour(rows[index].coord)) {
            coincident[index] = true;
        } else {
            insert(rows[index].coord);
        }
    }
    return coincident;
}

} // namespace gt::io
