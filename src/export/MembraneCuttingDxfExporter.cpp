#include "export/MembraneCuttingDxfExporter.h"

#include <QDate>
#include <QDir>
#include <QFile>
#include <QFileInfo>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <map>
#include <set>
#include <tuple>
#include <utility>

#include "model/MembranePatternGeometry.h"

namespace gt::exporting {

namespace {

using gt::model::MembraneCuttingPatternResult;
using gt::model::MembranePatternPanel;
using gt::model::MembranePatternVertex;

constexpr double kMmPerM = 1000.0;
constexpr double kPi = 3.14159265358979323846;

// ---------------------------------------------------------------------------
// 平面几何
// ---------------------------------------------------------------------------

struct Pt {
    double x = 0.0;
    double y = 0.0;
};

Pt operator+(const Pt& a, const Pt& b) { return {a.x + b.x, a.y + b.y}; }
Pt operator-(const Pt& a, const Pt& b) { return {a.x - b.x, a.y - b.y}; }
Pt operator*(const Pt& a, double s) { return {a.x * s, a.y * s}; }
double dot(const Pt& a, const Pt& b) { return a.x * b.x + a.y * b.y; }
double cross(const Pt& a, const Pt& b) { return a.x * b.y - a.y * b.x; }
double length(const Pt& a) { return std::hypot(a.x, a.y); }
Pt unit(const Pt& a) {
    const double l = length(a);
    return l > 1.0e-12 ? Pt{a.x / l, a.y / l} : Pt{1.0, 0.0};
}
Pt lerp(const Pt& a, const Pt& b, double t) { return a + (b - a) * t; }
Pt rotate(const Pt& p, double angle) {
    const double c = std::cos(angle);
    const double s = std::sin(angle);
    return {c * p.x - s * p.y, s * p.x + c * p.y};
}
// 环按"材料在左侧"走向，右法向即指向材料外侧。
Pt outwardNormal(const Pt& direction) { return {direction.y, -direction.x}; }

struct Box {
    double minX = std::numeric_limits<double>::max();
    double minY = std::numeric_limits<double>::max();
    double maxX = -std::numeric_limits<double>::max();
    double maxY = -std::numeric_limits<double>::max();

    void add(const Pt& p) {
        minX = std::min(minX, p.x);
        minY = std::min(minY, p.y);
        maxX = std::max(maxX, p.x);
        maxY = std::max(maxY, p.y);
    }
    void add(const Box& other) {
        if (other.valid()) {
            add(Pt{other.minX, other.minY});
            add(Pt{other.maxX, other.maxY});
        }
    }
    bool valid() const { return maxX >= minX && maxY >= minY; }
    double width() const { return valid() ? maxX - minX : 0.0; }
    double height() const { return valid() ? maxY - minY : 0.0; }
};

double signedArea(const std::vector<Pt>& loop) {
    double twiceArea = 0.0;
    for (std::size_t i = 0; i < loop.size(); ++i) {
        const Pt& a = loop[i];
        const Pt& b = loop[(i + 1) % loop.size()];
        twiceArea += cross(a, b);
    }
    return 0.5 * twiceArea;
}

bool pointInPolygon(const Pt& p, const std::vector<Pt>& polygon) {
    bool inside = false;
    const std::size_t count = polygon.size();
    for (std::size_t i = 0, j = count - 1; i < count; j = i++) {
        const Pt& a = polygon[i];
        const Pt& b = polygon[j];
        if ((a.y > p.y) != (b.y > p.y)) {
            const double xCross = b.x + (p.y - b.y) * (a.x - b.x) / (a.y - b.y);
            if (p.x < xCross) {
                inside = !inside;
            }
        }
    }
    return inside;
}

double distanceToSegment(const Pt& p, const Pt& a, const Pt& b) {
    const Pt ab = b - a;
    const double l2 = dot(ab, ab);
    const double t = l2 > 0.0 ? std::clamp(dot(p - a, ab) / l2, 0.0, 1.0) : 0.0;
    return length(p - (a + ab * t));
}

bool segmentsCross(const Pt& a, const Pt& b, const Pt& c, const Pt& d) {
    const double d1 = cross(b - a, c - a);
    const double d2 = cross(b - a, d - a);
    const double d3 = cross(d - c, a - c);
    const double d4 = cross(d - c, b - c);
    return ((d1 > 0.0 && d2 < 0.0) || (d1 < 0.0 && d2 > 0.0))
           && ((d3 > 0.0 && d4 < 0.0) || (d3 < 0.0 && d4 > 0.0));
}

int countSelfIntersections(const std::vector<Pt>& loop) {
    const std::size_t count = loop.size();
    int crossings = 0;
    for (std::size_t i = 0; i < count; ++i) {
        for (std::size_t j = i + 2; j < count; ++j) {
            if (i == 0 && j == count - 1) {
                continue;
            }
            if (segmentsCross(loop[i], loop[(i + 1) % count], loop[j], loop[(j + 1) % count])) {
                ++crossings;
            }
        }
    }
    return crossings;
}

// 逐边按各自外放距离平移，相邻偏移线求交（斜接）。凸角斜接过长时倒角；
// 近共线且外放不等处（缝边与膜边界交接）做台阶；偏移后方向反转的短边
// （外放大于局部特征尺寸）删去后重算，避免燕尾自交。
std::vector<Pt> offsetLoop(const std::vector<Pt>& loop, const std::vector<double>& distances) {
    struct Edge {
        Pt a;
        Pt b;
        Pt u;
        Pt n;
        double d = 0.0;
    };
    std::vector<Edge> edges;
    bool anyOffset = false;
    for (std::size_t i = 0; i < loop.size(); ++i) {
        const Pt a = loop[i];
        const Pt b = loop[(i + 1) % loop.size()];
        if (length(b - a) <= 1.0e-9) {
            continue;
        }
        const Pt u = unit(b - a);
        const double d = i < distances.size() ? std::max(0.0, distances[i]) : 0.0;
        anyOffset = anyOffset || d > 1.0e-9;
        edges.push_back({a, b, u, outwardNormal(u), d});
    }
    if (edges.size() < 3 || !anyOffset) {
        return loop;
    }

    std::vector<Pt> result;
    const std::size_t maxPasses = edges.size();
    for (std::size_t pass = 0; pass <= maxPasses; ++pass) {
        const std::size_t m = edges.size();
        std::vector<std::vector<Pt>> cornerPoints(m);
        for (std::size_t j = 0; j < m; ++j) {
            const Edge& prev = edges[(j + m - 1) % m];
            const Edge& next = edges[j];
            const Pt pa = prev.b + prev.n * prev.d;
            const Pt pb = next.a + next.n * next.d;
            const Pt corner = (prev.b + next.a) * 0.5;
            const double turn = cross(prev.u, next.u);
            const double limit = 4.0 * std::max({prev.d, next.d, 1.0e-6});
            std::vector<Pt>& out = cornerPoints[j];
            if (std::abs(turn) < 1.0e-6) {
                if (dot(prev.u, next.u) > 0.0) {
                    out.push_back(pa);
                    if (length(pb - pa) > 1.0e-6) {
                        out.push_back(pb);
                    }
                } else {
                    const double cap = std::max(prev.d, next.d);
                    out.push_back(pa + prev.u * cap);
                    out.push_back(pb - next.u * cap);
                }
                continue;
            }
            const double t = cross(pb - pa, next.u) / turn;
            const Pt miter = pa + prev.u * t;
            const bool tooLong = length(miter - corner) > limit;
            if (tooLong && (turn > 0.0 || std::abs(turn) < 0.26)) {
                out.push_back(pa);
                out.push_back(pb);
            } else {
                out.push_back(miter);
            }
        }
        std::vector<bool> drop(m, false);
        bool anyDrop = false;
        for (std::size_t j = 0; j < m; ++j) {
            const Pt start = cornerPoints[j].back();
            const Pt end = cornerPoints[(j + 1) % m].front();
            if (dot(end - start, edges[j].u) <= 0.0) {
                drop[j] = true;
                anyDrop = true;
            }
        }
        std::vector<Edge> kept;
        if (anyDrop) {
            for (std::size_t j = 0; j < m; ++j) {
                if (!drop[j]) {
                    kept.push_back(edges[j]);
                }
            }
        }
        if (!anyDrop || kept.size() < 3 || pass == maxPasses) {
            for (const std::vector<Pt>& points : cornerPoints) {
                for (const Pt& p : points) {
                    if (result.empty() || length(p - result.back()) > 1.0e-6) {
                        result.push_back(p);
                    }
                }
            }
            break;
        }
        edges = std::move(kept);
    }
    while (result.size() > 1 && length(result.front() - result.back()) <= 1.0e-6) {
        result.pop_back();
    }
    return result;
}

// ---------------------------------------------------------------------------
// DXF R12（AC1009）ASCII 写出
// ---------------------------------------------------------------------------

enum class HAlign { Left = 0, Center = 1, Right = 2 };
enum class VAlign { Baseline = 0, Bottom = 1, Middle = 2, Top = 3 };

struct DxfLayer {
    const char* name;
    int color;
    const char* lineType;
};

// CUT 交给裁床刀具，NET/MARK 交给绘图笔，其余仅供审图。
constexpr std::array<DxfLayer, 11> kLayers = {{
    {"CUT", 1, "CONTINUOUS"},
    {"NET", 7, "CONTINUOUS"},
    {"MARK", 3, "CONTINUOUS"},
    {"POINT", 6, "CONTINUOUS"},
    {"TEXT", 7, "CONTINUOUS"},
    {"DIM", 4, "CONTINUOUS"},
    {"GRAIN", 5, "CONTINUOUS"},
    {"TABLE", 7, "CONTINUOUS"},
    {"KEYPLAN", 30, "CONTINUOUS"},
    {"FRAME", 7, "CONTINUOUS"},
    {"MESH", 8, "DASHED"},
}};

constexpr double kTextWidthFactor = 0.8;

// SimHei 无上标 ² 字形，面积单位统一写 ㎡（U+33A1）。
// 文字统一转成 ASCII：非 ASCII 字符写成 \U+XXXX（AutoCAD/BricsCAD/ODA 通用），
// 文件本身与代码页无关。
QString dxfText(const QString& text) {
    QString out;
    out.reserve(text.size());
    for (const QChar ch : text) {
        const ushort code = ch.unicode();
        if (code >= 32 && code < 127) {
            out += ch;
        } else if (code < 32) {
            out += QLatin1Char(' ');
        } else {
            out += QStringLiteral("\\U+") + QStringLiteral("%1").arg(code, 4, 16, QLatin1Char('0')).toUpper();
        }
    }
    return out;
}

QString dxfNumber(double value) {
    if (!std::isfinite(value)) {
        value = 0.0;
    }
    return QString::number(value, 'f', 4);
}

class DxfDocument {
public:
    void line(const char* layer, const Pt& a, const Pt& b) {
        entity("LINE", layer);
        point(10, a);
        point(11, b);
    }

    void polyline(const char* layer, const std::vector<Pt>& points, bool closed) {
        if (points.size() < 2) {
            return;
        }
        entity("POLYLINE", layer);
        group(66, 1);
        group(10, 0.0);
        group(20, 0.0);
        group(30, 0.0);
        group(70, closed ? 1 : 0);
        for (const Pt& p : points) {
            entity("VERTEX", layer);
            point(10, p);
        }
        entity("SEQEND", layer);
    }

    void rectangle(const char* layer, const Pt& min, const Pt& max) {
        polyline(layer, {min, Pt{max.x, min.y}, max, Pt{min.x, max.y}}, true);
    }

    void circle(const char* layer, const Pt& center, double radius) {
        entity("CIRCLE", layer);
        point(10, center);
        group(40, radius);
        extents_.add(center + Pt{radius, radius});
        extents_.add(center - Pt{radius, radius});
    }

    void solidTriangle(const char* layer, const Pt& a, const Pt& b, const Pt& c) {
        entity("SOLID", layer);
        point(10, a);
        point(11, b);
        point(12, c);
        point(13, c);
    }

    void text(const char* layer,
              const Pt& at,
              double height,
              const QString& value,
              double angleDegrees = 0.0,
              HAlign hAlign = HAlign::Left,
              VAlign vAlign = VAlign::Baseline) {
        if (value.trimmed().isEmpty() || !(height > 0.0)) {
            return;
        }
        entity("TEXT", layer);
        point(10, at);
        group(40, height);
        group(1, dxfText(value));
        if (std::abs(angleDegrees) > 1.0e-9) {
            group(50, angleDegrees);
        }
        group(41, kTextWidthFactor);
        group(7, QStringLiteral("CGCS"));
        if (hAlign != HAlign::Left || vAlign != VAlign::Baseline) {
            group(72, static_cast<int>(hAlign));
            point(11, at);
            group(73, static_cast<int>(vAlign));
        }
        extents_.add(at + Pt{height, height});
        extents_.add(at - Pt{height, height});
    }

    const Box& extents() const { return extents_; }

    bool save(const QString& filePath, double textScale, QString* errorMessage) const {
        QString out;
        out.reserve(body_.size() + 8192);
        const auto g = [&out](int code, const QString& value) {
            out += QStringLiteral("%1\r\n%2\r\n").arg(code, 3).arg(value);
        };
        const auto gn = [&g](int code, double value) { g(code, dxfNumber(value)); };
        const auto gi = [&g](int code, int value) { g(code, QString::number(value)); };
        Box box = extents_;
        if (!box.valid()) {
            box.add(Pt{0.0, 0.0});
            box.add(Pt{100.0, 100.0});
        }

        g(0, QStringLiteral("SECTION"));
        g(2, QStringLiteral("HEADER"));
        g(9, QStringLiteral("$ACADVER"));
        g(1, QStringLiteral("AC1009"));
        g(9, QStringLiteral("$DWGCODEPAGE"));
        g(3, QStringLiteral("ANSI_936"));
        g(9, QStringLiteral("$INSBASE"));
        gn(10, 0.0);
        gn(20, 0.0);
        gn(30, 0.0);
        g(9, QStringLiteral("$EXTMIN"));
        gn(10, box.minX);
        gn(20, box.minY);
        gn(30, 0.0);
        g(9, QStringLiteral("$EXTMAX"));
        gn(10, box.maxX);
        gn(20, box.maxY);
        gn(30, 0.0);
        g(9, QStringLiteral("$LIMMIN"));
        gn(10, box.minX);
        gn(20, box.minY);
        g(9, QStringLiteral("$LIMMAX"));
        gn(10, box.maxX);
        gn(20, box.maxY);
        g(9, QStringLiteral("$LTSCALE"));
        gn(40, textScale);
        g(9, QStringLiteral("$TEXTSIZE"));
        gn(40, 3.5 * textScale);
        g(9, QStringLiteral("$TEXTSTYLE"));
        g(7, QStringLiteral("CGCS"));
        g(9, QStringLiteral("$CLAYER"));
        g(8, QStringLiteral("0"));
        g(9, QStringLiteral("$LUNITS"));
        gi(70, 2);
        g(9, QStringLiteral("$LUPREC"));
        gi(70, 1);
        g(0, QStringLiteral("ENDSEC"));

        g(0, QStringLiteral("SECTION"));
        g(2, QStringLiteral("TABLES"));
        // 视口：打开即显示全图。
        g(0, QStringLiteral("TABLE"));
        g(2, QStringLiteral("VPORT"));
        gi(70, 1);
        g(0, QStringLiteral("VPORT"));
        g(2, QStringLiteral("*ACTIVE"));
        gi(70, 0);
        gn(10, 0.0);
        gn(20, 0.0);
        gn(11, 1.0);
        gn(21, 1.0);
        gn(12, 0.5 * (box.minX + box.maxX));
        gn(22, 0.5 * (box.minY + box.maxY));
        gn(13, 0.0);
        gn(23, 0.0);
        gn(14, 10.0);
        gn(24, 10.0);
        gn(15, 10.0);
        gn(25, 10.0);
        gn(16, 0.0);
        gn(26, 0.0);
        gn(36, 1.0);
        gn(17, 0.0);
        gn(27, 0.0);
        gn(37, 0.0);
        gn(40, std::max(box.height(), box.width() / 1.6) * 1.05);
        gn(41, 1.6);
        gn(42, 50.0);
        gn(43, 0.0);
        gn(44, 0.0);
        gn(50, 0.0);
        gn(51, 0.0);
        gi(71, 0);
        gi(72, 100);
        gi(73, 1);
        gi(74, 3);
        gi(75, 0);
        gi(76, 0);
        gi(77, 0);
        gi(78, 0);
        g(0, QStringLiteral("ENDTAB"));

        g(0, QStringLiteral("TABLE"));
        g(2, QStringLiteral("LTYPE"));
        gi(70, 2);
        g(0, QStringLiteral("LTYPE"));
        g(2, QStringLiteral("CONTINUOUS"));
        gi(70, 0);
        g(3, QStringLiteral("Solid line"));
        gi(72, 65);
        gi(73, 0);
        gn(40, 0.0);
        g(0, QStringLiteral("LTYPE"));
        g(2, QStringLiteral("DASHED"));
        gi(70, 0);
        g(3, QStringLiteral("__ __ __ __"));
        gi(72, 65);
        gi(73, 2);
        gn(40, 9.0);
        gn(49, 6.0);
        gn(49, -3.0);
        g(0, QStringLiteral("ENDTAB"));

        g(0, QStringLiteral("TABLE"));
        g(2, QStringLiteral("LAYER"));
        gi(70, static_cast<int>(kLayers.size()) + 1);
        g(0, QStringLiteral("LAYER"));
        g(2, QStringLiteral("0"));
        gi(70, 0);
        gi(62, 7);
        g(6, QStringLiteral("CONTINUOUS"));
        for (const DxfLayer& layer : kLayers) {
            const bool hidden = QString::fromLatin1(layer.name) == QStringLiteral("MESH");
            g(0, QStringLiteral("LAYER"));
            g(2, QString::fromLatin1(layer.name));
            gi(70, 0);
            // 颜色取负值表示图层关闭。
            gi(62, hidden ? -layer.color : layer.color);
            g(6, QString::fromLatin1(layer.lineType));
        }
        g(0, QStringLiteral("ENDTAB"));

        g(0, QStringLiteral("TABLE"));
        g(2, QStringLiteral("STYLE"));
        gi(70, 2);
        g(0, QStringLiteral("STYLE"));
        g(2, QStringLiteral("STANDARD"));
        gi(70, 0);
        gn(40, 0.0);
        gn(41, 1.0);
        gn(50, 0.0);
        gi(71, 0);
        gn(42, 2.5);
        g(3, QStringLiteral("txt"));
        g(4, QString());
        g(0, QStringLiteral("STYLE"));
        g(2, QStringLiteral("CGCS"));
        gi(70, 0);
        gn(40, 0.0);
        gn(41, kTextWidthFactor);
        gn(50, 0.0);
        gi(71, 0);
        gn(42, 2.5);
        g(3, QStringLiteral("simhei.ttf"));
        g(4, QString());
        g(0, QStringLiteral("ENDTAB"));

        g(0, QStringLiteral("TABLE"));
        g(2, QStringLiteral("APPID"));
        gi(70, 1);
        g(0, QStringLiteral("APPID"));
        g(2, QStringLiteral("ACAD"));
        gi(70, 0);
        g(0, QStringLiteral("ENDTAB"));
        g(0, QStringLiteral("ENDSEC"));

        g(0, QStringLiteral("SECTION"));
        g(2, QStringLiteral("BLOCKS"));
        g(0, QStringLiteral("ENDSEC"));

        g(0, QStringLiteral("SECTION"));
        g(2, QStringLiteral("ENTITIES"));
        out += body_;
        g(0, QStringLiteral("ENDSEC"));
        g(0, QStringLiteral("EOF"));

        QDir().mkpath(QFileInfo(filePath).absolutePath());
        QFile file(filePath);
        if (!file.open(QIODevice::WriteOnly | QIODevice::Truncate)) {
            if (errorMessage != nullptr) {
                *errorMessage = QStringLiteral("无法写入 DXF 文件：%1").arg(filePath);
            }
            return false;
        }
        const QByteArray bytes = out.toLatin1();
        if (file.write(bytes) != bytes.size()) {
            if (errorMessage != nullptr) {
                *errorMessage = QStringLiteral("DXF 文件写入不完整：%1").arg(filePath);
            }
            return false;
        }
        return true;
    }

private:
    void group(int code, const QString& value) {
        body_ += QStringLiteral("%1\r\n%2\r\n").arg(code, 3).arg(value);
    }
    void group(int code, double value) { group(code, dxfNumber(value)); }
    void group(int code, int value) { group(code, QString::number(value)); }
    void entity(const char* type, const char* layer) {
        group(0, QString::fromLatin1(type));
        group(8, QString::fromLatin1(layer));
    }
    void point(int code, const Pt& p) {
        group(code, p.x);
        group(code + 10, p.y);
        group(code + 20, 0.0);
        extents_.add(p);
    }

    QString body_;
    Box extents_;
};

// ---------------------------------------------------------------------------
// 裁剪片几何（局部坐标：mm，经向水平，原点为净尺寸外包矩形左下角）
// ---------------------------------------------------------------------------

struct EdgeRef {
    int panel = -1;
    int loop = -1;
    int edge = -1;

    bool valid() const { return panel >= 0; }
    bool operator<(const EdgeRef& other) const {
        return std::tie(panel, loop, edge) < std::tie(other.panel, other.loop, other.edge);
    }
};

struct LoopGeom {
    std::vector<MembranePatternVertex> vertices;
    std::vector<Pt> net;
    // 以下按边（i → i+1）存放。
    std::vector<int> partner;      // -1：膜边界；否则相邻片下标（可为本片：缝开口）
    std::vector<EdgeRef> twin;     // 缝另一侧的同一条边
    std::vector<int> seam;         // 缝编号，-1 表示非缝
    std::vector<double> allowance; // 外放，mm
    std::vector<Pt> cut;
    int cutSelfIntersections = 0;
};

struct EdgeRun {
    int loop = 0;
    int start = 0;
    int count = 0;
    int partner = -1;
    int seam = -1;
    double length = 0.0; // mm
};

struct MatchMark {
    Pt at;
    Pt normal;
    double length = 0.0;
    QString label;
};

struct CornerPoint {
    int number = 0;
    Pt at;
    Pt inward;
    double allowance = 0.0; // 相邻两边外放的较大值，mm
};

struct PanelGeom {
    QString name;
    QString quality;
    double rotation = 0.0;
    Pt shift;
    double warpAngleLocal = 0.0;
    bool warpFromMaterial = false;
    std::vector<LoopGeom> loops;
    Box netBox;
    Box cutBox;
    double netArea = 0.0; // mm²
    double cutArea = 0.0; // mm²
    std::set<int> neighbours;
    std::vector<EdgeRun> runs;
    std::vector<MatchMark> marks;
    std::vector<CornerPoint> corners;
    Pt labelAnchor;
    double labelClearance = 0.0;
    gt::math::Vector3 labelXyz = gt::math::Vector3::Zero();
    std::vector<std::pair<Pt, Pt>> meshEdges;
};

struct SeamInfo {
    QString name;
};

using PointKey = std::tuple<long long, long long, long long>;

PointKey pointKey(const gt::math::Vector3& point) {
    // 与 updateSeamLengthMismatchStats 一致：两侧缝节点是同一网格节点的副本，
    // 3D 坐标按构造相同。
    constexpr double kQuantum = 1.0e-7;
    return PointKey{static_cast<long long>(std::llround(point.x() / kQuantum)),
                    static_cast<long long>(std::llround(point.y() / kQuantum)),
                    static_cast<long long>(std::llround(point.z() / kQuantum))};
}

std::vector<std::vector<MembranePatternVertex>> panelLoops(const MembranePatternPanel& panel) {
    std::vector<std::vector<MembranePatternVertex>> loops;
    const auto validIndices = [&panel](const std::vector<int>& indices) {
        return indices.size() >= 3
               && std::all_of(indices.begin(), indices.end(), [&panel](int index) {
                      return index >= 0 && static_cast<std::size_t>(index) < panel.vertices.size();
                  });
    };
    const auto appendIndices = [&](const std::vector<int>& indices) {
        std::vector<MembranePatternVertex> loop;
        loop.reserve(indices.size());
        for (int index : indices) {
            loop.push_back(panel.vertices[static_cast<std::size_t>(index)]);
        }
        loops.push_back(std::move(loop));
    };
    if (validIndices(panel.outlineIndices)) {
        appendIndices(panel.outlineIndices);
        for (const std::vector<int>& hole : panel.holeIndices) {
            if (validIndices(hole)) {
                appendIndices(hole);
            }
        }
    } else if (!panel.triangles.empty()) {
        for (const std::vector<int>& loop : gt::model::membranePatternBoundaryLoops(panel, true)) {
            appendIndices(loop);
        }
    }
    if (loops.empty() && panel.outline.size() >= 3) {
        loops.push_back(panel.outline);
        for (const auto& hole : panel.holes) {
            if (hole.size() >= 3) {
                loops.push_back(hole);
            }
        }
    }
    // 去掉首尾重合点和零长边。
    for (auto& loop : loops) {
        std::vector<MembranePatternVertex> cleaned;
        for (const MembranePatternVertex& vertex : loop) {
            if (!cleaned.empty()
                && std::hypot(vertex.x - cleaned.back().x, vertex.y - cleaned.back().y) <= 1.0e-10
                && pointKey(vertex.xyz) == pointKey(cleaned.back().xyz)) {
                continue;
            }
            cleaned.push_back(vertex);
        }
        while (cleaned.size() > 1
               && std::hypot(cleaned.front().x - cleaned.back().x, cleaned.front().y - cleaned.back().y) <= 1.0e-10) {
            cleaned.pop_back();
        }
        loop = std::move(cleaned);
    }
    loops.erase(std::remove_if(loops.begin(), loops.end(), [](const auto& loop) { return loop.size() < 3; }),
                loops.end());
    return loops;
}

Pt panelLocalPoint(const PanelGeom& geom, double x, double y) {
    return rotate(Pt{x * kMmPerM, y * kMmPerM}, geom.rotation) + geom.shift;
}

// 近似"最大内切圆"中心：网格采样 + 局部加密，作文字锚点（凹形片质心可能落在片外）。
Pt interiorLabelPoint(const PanelGeom& geom, double* clearanceOut) {
    const Box& box = geom.netBox;
    const auto inside = [&geom](const Pt& p) {
        if (!pointInPolygon(p, geom.loops.front().net)) {
            return false;
        }
        for (std::size_t idx = 1; idx < geom.loops.size(); ++idx) {
            if (pointInPolygon(p, geom.loops[idx].net)) {
                return false;
            }
        }
        return true;
    };
    const auto clearance = [&geom](const Pt& p) {
        double best = std::numeric_limits<double>::max();
        for (const LoopGeom& loop : geom.loops) {
            for (std::size_t i = 0; i < loop.net.size(); ++i) {
                best = std::min(best, distanceToSegment(p, loop.net[i], loop.net[(i + 1) % loop.net.size()]));
            }
        }
        return best;
    };
    Pt best{0.5 * (box.minX + box.maxX), 0.5 * (box.minY + box.maxY)};
    double bestClearance = inside(best) ? clearance(best) : -1.0;
    constexpr int kSamples = 24;
    for (int i = 0; i < kSamples; ++i) {
        for (int j = 0; j < kSamples; ++j) {
            const Pt p{box.minX + (i + 0.5) / kSamples * box.width(),
                       box.minY + (j + 0.5) / kSamples * box.height()};
            if (!inside(p)) {
                continue;
            }
            const double c = clearance(p);
            if (c > bestClearance) {
                bestClearance = c;
                best = p;
            }
        }
    }
    double step = std::max(box.width(), box.height()) / kSamples;
    for (int refine = 0; refine < 5 && bestClearance > 0.0; ++refine) {
        const Pt centre = best;
        for (int i = -2; i <= 2; ++i) {
            for (int j = -2; j <= 2; ++j) {
                const Pt p = centre + Pt{i * 0.5 * step, j * 0.5 * step};
                if (!inside(p)) {
                    continue;
                }
                const double c = clearance(p);
                if (c > bestClearance) {
                    bestClearance = c;
                    best = p;
                }
            }
        }
        step *= 0.5;
    }
    if (bestClearance < 0.0) {
        best = geom.loops.front().net.front();
        bestClearance = 0.0;
    } else {
        // 长条片的最大内切圆常落在片端；在足够宽（≥85%）的点里取最靠近外包矩形中心者。
        const Pt centre{0.5 * (box.minX + box.maxX), 0.5 * (box.minY + box.maxY)};
        const double threshold = 0.85 * bestClearance;
        double bestDistance = std::numeric_limits<double>::max();
        Pt chosen = best;
        double chosenClearance = bestClearance;
        constexpr int kFine = 48;
        for (int i = 0; i < kFine; ++i) {
            for (int j = 0; j < kFine; ++j) {
                const Pt p{box.minX + (i + 0.5) / kFine * box.width(), box.minY + (j + 0.5) / kFine * box.height()};
                const double d = length(p - centre);
                if (d >= bestDistance || !inside(p)) {
                    continue;
                }
                const double c = clearance(p);
                if (c >= threshold) {
                    bestDistance = d;
                    chosen = p;
                    chosenClearance = c;
                }
            }
        }
        best = chosen;
        bestClearance = chosenClearance;
    }
    if (clearanceOut != nullptr) {
        *clearanceOut = bestClearance;
    }
    return best;
}

QString formatArea(double mm2) {
    return QString::number(mm2 * 1.0e-6, 'f', 3);
}

QString formatLength(double mm) {
    return QString::number(std::llround(mm));
}

double normalizedTextAngle(const Pt& direction) {
    double angle = std::atan2(direction.y, direction.x) * 180.0 / kPi;
    if (angle > 90.0 + 1.0e-6) {
        angle -= 180.0;
    } else if (angle <= -90.0 + 1.0e-6) {
        angle += 180.0;
    }
    return angle;
}

std::vector<PanelGeom> buildPanelGeometry(const MembraneCuttingPatternResult& result,
                                          const MembraneCuttingDrawingOptions& options,
                                          std::vector<SeamInfo>* seamsOut,
                                          QStringList* warnings) {
    std::vector<PanelGeom> panels(result.panels.size());

    // 1. 环、旋转（经向水平）与平移（净尺寸外包矩形左下角为原点）。
    for (std::size_t p = 0; p < result.panels.size(); ++p) {
        const MembranePatternPanel& source = result.panels[p];
        PanelGeom& geom = panels[p];
        geom.name = source.name.isEmpty() ? QStringLiteral("P%1").arg(p + 1, 3, 10, QLatin1Char('0'))
                                          : source.name;
        geom.quality = source.qualityStatus.isEmpty() ? QStringLiteral("-") : source.qualityStatus;
        geom.warpFromMaterial = source.warpFromMaterial;
        geom.rotation = options.alignWarpHorizontal ? -source.warpAngle : 0.0;
        geom.warpAngleLocal = source.warpAngle + geom.rotation;
        for (auto& vertices : panelLoops(source)) {
            LoopGeom loop;
            loop.vertices = std::move(vertices);
            geom.loops.push_back(std::move(loop));
        }
        if (geom.loops.empty()) {
            if (warnings != nullptr) {
                warnings->push_back(QStringLiteral("%1 没有可用的外轮廓，已跳过。").arg(geom.name));
            }
            continue;
        }
        Box rotated;
        for (LoopGeom& loop : geom.loops) {
            for (const MembranePatternVertex& vertex : loop.vertices) {
                rotated.add(rotate(Pt{vertex.x * kMmPerM, vertex.y * kMmPerM}, geom.rotation));
            }
        }
        geom.shift = Pt{-rotated.minX, -rotated.minY};
        for (std::size_t l = 0; l < geom.loops.size(); ++l) {
            LoopGeom& loop = geom.loops[l];
            for (const MembranePatternVertex& vertex : loop.vertices) {
                loop.net.push_back(panelLocalPoint(geom, vertex.x, vertex.y));
                geom.netBox.add(loop.net.back());
            }
            // 统一"材料在左侧"：外环逆时针，孔顺时针。
            const double area = signedArea(loop.net);
            if ((l == 0 && area < 0.0) || (l > 0 && area > 0.0)) {
                std::reverse(loop.vertices.begin() + 1, loop.vertices.end());
                std::reverse(loop.net.begin() + 1, loop.net.end());
            }
            const std::size_t edgeCount = loop.net.size();
            loop.partner.assign(edgeCount, -1);
            loop.twin.assign(edgeCount, EdgeRef{});
            loop.seam.assign(edgeCount, -1);
            loop.allowance.assign(edgeCount, 0.0);
        }
    }

    // 2. 跨片缝识别：同一条 3D 边（两端点量化坐标）出现在两条环边上即为缝。
    std::map<std::pair<PointKey, PointKey>, std::vector<EdgeRef>> edgeOccurrences;
    for (std::size_t p = 0; p < panels.size(); ++p) {
        for (std::size_t l = 0; l < panels[p].loops.size(); ++l) {
            const LoopGeom& loop = panels[p].loops[l];
            for (std::size_t e = 0; e < loop.vertices.size(); ++e) {
                PointKey a = pointKey(loop.vertices[e].xyz);
                PointKey b = pointKey(loop.vertices[(e + 1) % loop.vertices.size()].xyz);
                if (a == b) {
                    continue;
                }
                if (b < a) {
                    std::swap(a, b);
                }
                edgeOccurrences[{a, b}].push_back(
                    EdgeRef{static_cast<int>(p), static_cast<int>(l), static_cast<int>(e)});
            }
        }
    }
    int nonManifoldEdges = 0;
    for (const auto& [key, refs] : edgeOccurrences) {
        if (refs.size() == 2) {
            for (int side = 0; side < 2; ++side) {
                const EdgeRef& self = refs[static_cast<std::size_t>(side)];
                const EdgeRef& other = refs[static_cast<std::size_t>(1 - side)];
                LoopGeom& loop = panels[static_cast<std::size_t>(self.panel)].loops[static_cast<std::size_t>(self.loop)];
                loop.partner[static_cast<std::size_t>(self.edge)] = other.panel;
                loop.twin[static_cast<std::size_t>(self.edge)] = other;
                if (other.panel != self.panel) {
                    panels[static_cast<std::size_t>(self.panel)].neighbours.insert(other.panel);
                }
            }
        } else if (refs.size() > 2) {
            ++nonManifoldEdges;
        }
    }
    if (nonManifoldEdges > 0 && warnings != nullptr) {
        warnings->push_back(QStringLiteral("有 %1 条边被两片以上共用（非流形），按膜边界处理。").arg(nonManifoldEdges));
    }

    // 3. 缝编号：按主侧（EdgeRef 较小的一侧）连续同邻片的边成段，两侧同号。
    std::vector<SeamInfo> seams;
    const auto isPrimary = [](const EdgeRef& self, const EdgeRef& twin) { return twin.valid() && self < twin; };
    for (std::size_t p = 0; p < panels.size(); ++p) {
        for (std::size_t l = 0; l < panels[p].loops.size(); ++l) {
            LoopGeom& loop = panels[p].loops[l];
            const int n = static_cast<int>(loop.net.size());
            const auto cls = [&](int e) {
                const EdgeRef self{static_cast<int>(p), static_cast<int>(l), e};
                return isPrimary(self, loop.twin[static_cast<std::size_t>(e)]) ? loop.partner[static_cast<std::size_t>(e)]
                                                                               : -2;
            };
            int start = 0;
            for (int e = 0; e < n; ++e) {
                if (cls(e) != cls((e + n - 1) % n)) {
                    start = e;
                    break;
                }
            }
            int currentSeam = -1;
            int previousClass = -3;
            for (int step = 0; step < n; ++step) {
                const int e = (start + step) % n;
                const int c = cls(e);
                if (c != previousClass) {
                    currentSeam = -1;
                    if (c >= 0) {
                        currentSeam = static_cast<int>(seams.size());
                        seams.push_back(SeamInfo{QStringLiteral("S%1").arg(currentSeam + 1, 2, 10, QLatin1Char('0'))});
                    }
                    previousClass = c;
                }
                if (currentSeam >= 0) {
                    loop.seam[static_cast<std::size_t>(e)] = currentSeam;
                    const EdgeRef& twin = loop.twin[static_cast<std::size_t>(e)];
                    panels[static_cast<std::size_t>(twin.panel)]
                        .loops[static_cast<std::size_t>(twin.loop)]
                        .seam[static_cast<std::size_t>(twin.edge)] = currentSeam;
                }
            }
        }
    }

    // 4. 外放与裁剪线、面积。
    const double seamAllowanceMm = std::max(0.0, options.seamAllowance) * kMmPerM;
    const double boundaryAllowanceMm = std::max(0.0, options.boundaryAllowance) * kMmPerM;
    for (PanelGeom& geom : panels) {
        for (LoopGeom& loop : geom.loops) {
            for (std::size_t e = 0; e < loop.net.size(); ++e) {
                loop.allowance[e] = loop.partner[e] >= 0 ? seamAllowanceMm : boundaryAllowanceMm;
            }
            loop.cut = offsetLoop(loop.net, loop.allowance);
            loop.cutSelfIntersections = countSelfIntersections(loop.cut);
            geom.netArea += signedArea(loop.net);
            geom.cutArea += signedArea(loop.cut);
            for (const Pt& p : loop.cut) {
                geom.cutBox.add(p);
            }
            geom.cutBox.add(geom.netBox);
        }
    }

    // 5. 对位标记：沿缝主侧按 3D 弧长等分，两侧取同一条 3D 边上同一参数处，
    //    保证同号标记对应同一材料点（各片补偿量不同，平面间距略有差异属正常）。
    const double spacing = options.matchMarkSpacing;
    const auto edgeVertex = [&panels](const EdgeRef& ref, int offset) -> const MembranePatternVertex& {
        const LoopGeom& loop = panels[static_cast<std::size_t>(ref.panel)].loops[static_cast<std::size_t>(ref.loop)];
        return loop.vertices[static_cast<std::size_t>((ref.edge + offset) % static_cast<int>(loop.vertices.size()))];
    };
    const auto edgeNet = [&panels](const EdgeRef& ref, int offset) -> const Pt& {
        const LoopGeom& loop = panels[static_cast<std::size_t>(ref.panel)].loops[static_cast<std::size_t>(ref.loop)];
        return loop.net[static_cast<std::size_t>((ref.edge + offset) % static_cast<int>(loop.net.size()))];
    };
    const auto addMark = [&](const EdgeRef& ref, double t, const QString& label) {
        PanelGeom& geom = panels[static_cast<std::size_t>(ref.panel)];
        const LoopGeom& loop = geom.loops[static_cast<std::size_t>(ref.loop)];
        const Pt a = edgeNet(ref, 0);
        const Pt b = edgeNet(ref, 1);
        const double allowance = loop.allowance[static_cast<std::size_t>(ref.edge)];
        geom.marks.push_back(MatchMark{lerp(a, b, t), outwardNormal(unit(b - a)),
                                       allowance > 1.0e-6 ? allowance : 10.0, label});
    };
    for (std::size_t p = 0; p < panels.size(); ++p) {
        for (std::size_t l = 0; l < panels[p].loops.size(); ++l) {
            const LoopGeom& loop = panels[p].loops[l];
            const int n = static_cast<int>(loop.net.size());
            // 收集主侧每条缝的边序列（按环序，从缝段起点开始）。
            std::map<int, std::vector<int>> seamEdges;
            int start = 0;
            for (int e = 0; e < n; ++e) {
                if (loop.seam[static_cast<std::size_t>(e)] != loop.seam[static_cast<std::size_t>((e + n - 1) % n)]) {
                    start = e;
                    break;
                }
            }
            for (int step = 0; step < n; ++step) {
                const int e = (start + step) % n;
                const EdgeRef self{static_cast<int>(p), static_cast<int>(l), e};
                if (loop.seam[static_cast<std::size_t>(e)] >= 0 && isPrimary(self, loop.twin[static_cast<std::size_t>(e)])) {
                    seamEdges[loop.seam[static_cast<std::size_t>(e)]].push_back(e);
                }
            }
            for (const auto& [seamId, edges] : seamEdges) {
                std::vector<double> lengths;
                double total = 0.0;
                for (int e : edges) {
                    const EdgeRef ref{static_cast<int>(p), static_cast<int>(l), e};
                    lengths.push_back((edgeVertex(ref, 1).xyz - edgeVertex(ref, 0).xyz).norm());
                    total += lengths.back();
                }
                if (!(total > 0.0)) {
                    continue;
                }
                const int divisions = spacing > 0.0 ? std::max(1, static_cast<int>(std::lround(total / spacing))) : 1;
                std::size_t edgeCursor = 0;
                double edgeStart = 0.0;
                for (int i = 0; i <= divisions; ++i) {
                    const double station = total * static_cast<double>(i) / divisions;
                    while (edgeCursor + 1 < edges.size() && station > edgeStart + lengths[edgeCursor] + 1.0e-12) {
                        edgeStart += lengths[edgeCursor];
                        ++edgeCursor;
                    }
                    const double t = lengths[edgeCursor] > 0.0
                                         ? std::clamp((station - edgeStart) / lengths[edgeCursor], 0.0, 1.0)
                                         : 0.0;
                    const EdgeRef self{static_cast<int>(p), static_cast<int>(l), edges[edgeCursor]};
                    const EdgeRef twin = loop.twin[static_cast<std::size_t>(edges[edgeCursor])];
                    const QString label = QStringLiteral("%1-%2").arg(seams[static_cast<std::size_t>(seamId)].name).arg(i);
                    addMark(self, t, label);
                    const bool sameDirection = pointKey(edgeVertex(twin, 0).xyz) == pointKey(edgeVertex(self, 0).xyz);
                    addMark(twin, sameDirection ? t : 1.0 - t, label);
                }
            }
        }
    }

    // 6. 边段（同邻片同缝号连续边）、角点、文字锚点。
    for (std::size_t p = 0; p < panels.size(); ++p) {
        PanelGeom& geom = panels[p];
        const MembranePatternPanel& source = result.panels[p];
        if (geom.loops.empty()) {
            continue;
        }
        int cornerNumber = 0;
        for (std::size_t l = 0; l < geom.loops.size(); ++l) {
            const LoopGeom& loop = geom.loops[l];
            const int n = static_cast<int>(loop.net.size());
            const auto sameClass = [&loop](int a, int b) {
                return loop.partner[static_cast<std::size_t>(a)] == loop.partner[static_cast<std::size_t>(b)]
                       && loop.seam[static_cast<std::size_t>(a)] == loop.seam[static_cast<std::size_t>(b)];
            };
            int start = -1;
            for (int e = 0; e < n; ++e) {
                if (!sameClass(e, (e + n - 1) % n)) {
                    start = e;
                    break;
                }
            }
            std::vector<int> cornerVertices;
            if (start < 0) {
                EdgeRun run;
                run.loop = static_cast<int>(l);
                run.start = 0;
                run.count = n;
                run.partner = loop.partner.front();
                run.seam = loop.seam.front();
                for (int e = 0; e < n; ++e) {
                    run.length += length(loop.net[static_cast<std::size_t>((e + 1) % n)] - loop.net[static_cast<std::size_t>(e)]);
                }
                geom.runs.push_back(run);
            } else {
                EdgeRun run;
                for (int step = 0; step < n; ++step) {
                    const int e = (start + step) % n;
                    if (step == 0 || !sameClass(e, (e + n - 1) % n)) {
                        if (step > 0) {
                            geom.runs.push_back(run);
                        }
                        run = EdgeRun{};
                        run.loop = static_cast<int>(l);
                        run.start = e;
                        run.partner = loop.partner[static_cast<std::size_t>(e)];
                        run.seam = loop.seam[static_cast<std::size_t>(e)];
                        cornerVertices.push_back(e);
                    }
                    ++run.count;
                    run.length += length(loop.net[static_cast<std::size_t>((e + 1) % n)] - loop.net[static_cast<std::size_t>(e)]);
                }
                geom.runs.push_back(run);
            }
            // 折角 > 20° 也算角点。
            for (int v = 0; v < n; ++v) {
                const Pt incoming = unit(loop.net[static_cast<std::size_t>(v)] - loop.net[static_cast<std::size_t>((v + n - 1) % n)]);
                const Pt outgoing = unit(loop.net[static_cast<std::size_t>((v + 1) % n)] - loop.net[static_cast<std::size_t>(v)]);
                if (std::abs(std::atan2(cross(incoming, outgoing), dot(incoming, outgoing))) > 20.0 * kPi / 180.0) {
                    cornerVertices.push_back(v);
                }
            }
            std::sort(cornerVertices.begin(), cornerVertices.end());
            cornerVertices.erase(std::unique(cornerVertices.begin(), cornerVertices.end()), cornerVertices.end());
            if (cornerVertices.empty()) {
                // 光滑闭合环（如圆孔）：取最靠近外包矩形左下角的点作参考点。
                int nearest = 0;
                for (int v = 1; v < n; ++v) {
                    const Pt& candidate = loop.net[static_cast<std::size_t>(v)];
                    const Pt& current = loop.net[static_cast<std::size_t>(nearest)];
                    if (candidate.x + candidate.y < current.x + current.y) {
                        nearest = v;
                    }
                }
                cornerVertices.push_back(nearest);
            }
            // 外环从最靠近局部原点的角点起编号，沿环逆时针。
            std::size_t first = 0;
            for (std::size_t c = 1; c < cornerVertices.size(); ++c) {
                if (length(loop.net[static_cast<std::size_t>(cornerVertices[c])])
                    < length(loop.net[static_cast<std::size_t>(cornerVertices[first])])) {
                    first = c;
                }
            }
            for (std::size_t c = 0; c < cornerVertices.size(); ++c) {
                const int v = cornerVertices[(first + c) % cornerVertices.size()];
                const Pt incoming = unit(loop.net[static_cast<std::size_t>(v)] - loop.net[static_cast<std::size_t>((v + n - 1) % n)]);
                const Pt outgoing = unit(loop.net[static_cast<std::size_t>((v + 1) % n)] - loop.net[static_cast<std::size_t>(v)]);
                const Pt inward = unit((outwardNormal(incoming) + outwardNormal(outgoing)) * -1.0);
                const double allowance = std::max(loop.allowance[static_cast<std::size_t>((v + n - 1) % n)],
                                                  loop.allowance[static_cast<std::size_t>(v)]);
                geom.corners.push_back(
                    CornerPoint{++cornerNumber, loop.net[static_cast<std::size_t>(v)], inward, allowance});
            }
        }
        geom.labelAnchor = interiorLabelPoint(geom, &geom.labelClearance);

        // 索引图用的 3D 位置：离文字锚点最近的展平顶点。
        double bestDistance = std::numeric_limits<double>::max();
        for (const MembranePatternVertex& vertex : source.vertices) {
            const double d = length(panelLocalPoint(geom, vertex.x, vertex.y) - geom.labelAnchor);
            if (d < bestDistance) {
                bestDistance = d;
                geom.labelXyz = vertex.xyz;
            }
        }
        if (options.includeReferenceMesh) {
            std::map<std::pair<int, int>, int> edgeUse;
            for (const auto& triangle : source.triangles) {
                for (int k = 0; k < 3; ++k) {
                    int a = triangle.vertexIndices[static_cast<std::size_t>(k)];
                    int b = triangle.vertexIndices[static_cast<std::size_t>((k + 1) % 3)];
                    if (a > b) {
                        std::swap(a, b);
                    }
                    ++edgeUse[{a, b}];
                }
            }
            for (const auto& [edge, count] : edgeUse) {
                if (count < 2 || edge.first < 0 || static_cast<std::size_t>(edge.second) >= source.vertices.size()) {
                    continue;
                }
                const MembranePatternVertex& a = source.vertices[static_cast<std::size_t>(edge.first)];
                const MembranePatternVertex& b = source.vertices[static_cast<std::size_t>(edge.second)];
                geom.meshEdges.push_back({panelLocalPoint(geom, a.x, a.y), panelLocalPoint(geom, b.x, b.y)});
            }
        }
    }

    if (seamsOut != nullptr) {
        *seamsOut = std::move(seams);
    }
    return panels;
}

// ---------------------------------------------------------------------------
// 单片绘制（偏移 o 处，注记按打印比例 s 放大）
// ---------------------------------------------------------------------------

constexpr int kCornersPerTableBlock = 10;
constexpr double kTableRowHeight = 5.0;
constexpr double kTableFirstColumn = 12.0;
constexpr double kTableColumn = 18.0;

double coordinateTableHeight(const PanelGeom& geom, double s, const MembraneCuttingDrawingOptions& options) {
    if (!options.includeCoordinateTable || geom.corners.empty()) {
        return 0.0;
    }
    const int blocks = static_cast<int>((geom.corners.size() + kCornersPerTableBlock - 1) / kCornersPerTableBlock);
    return (1.0 + 3.0 * blocks) * kTableRowHeight * s + (blocks - 1) * 2.0 * s;
}

double coordinateTableWidth(const PanelGeom& geom, double s, const MembraneCuttingDrawingOptions& options) {
    if (!options.includeCoordinateTable || geom.corners.empty()) {
        return 0.0;
    }
    const int columns = std::min<int>(kCornersPerTableBlock, static_cast<int>(geom.corners.size()));
    return (kTableFirstColumn + columns * kTableColumn) * s;
}

// 单元格（含尺寸、坐标表的外包）在局部坐标中的范围。
Box panelCellBox(const PanelGeom& geom, double s, const MembraneCuttingDrawingOptions& options) {
    Box box;
    box.add(Pt{geom.cutBox.minX - 16.0 * s, geom.cutBox.maxY + 6.0 * s});
    const double tableHeight = coordinateTableHeight(geom, s, options);
    const double bottom = geom.cutBox.minY - 14.0 * s - (tableHeight > 0.0 ? tableHeight + 2.0 * s : 0.0) - 4.0 * s;
    const double right = std::max(geom.cutBox.maxX, geom.cutBox.minX + coordinateTableWidth(geom, s, options)) + 8.0 * s;
    box.add(Pt{right, bottom});
    return box;
}

void drawTickDimension(DxfDocument& doc, const Pt& at, double s) {
    const double tick = 1.5 * s;
    doc.line("DIM", at - Pt{tick, tick}, at + Pt{tick, tick});
}

void drawHorizontalDimension(DxfDocument& doc, const Pt& a, const Pt& b, double dimY, double s) {
    const double gap = 1.5 * s;
    const double overshoot = 2.0 * s;
    doc.line("DIM", Pt{a.x, a.y - gap}, Pt{a.x, dimY - overshoot});
    doc.line("DIM", Pt{b.x, b.y - gap}, Pt{b.x, dimY - overshoot});
    doc.line("DIM", Pt{a.x - overshoot, dimY}, Pt{b.x + overshoot, dimY});
    drawTickDimension(doc, Pt{a.x, dimY}, s);
    drawTickDimension(doc, Pt{b.x, dimY}, s);
    doc.text("DIM", Pt{0.5 * (a.x + b.x), dimY + 1.0 * s}, 3.0 * s, formatLength(std::abs(b.x - a.x)), 0.0,
             HAlign::Center, VAlign::Bottom);
}

void drawVerticalDimension(DxfDocument& doc, const Pt& a, const Pt& b, double dimX, double s) {
    const double gap = 1.5 * s;
    const double overshoot = 2.0 * s;
    doc.line("DIM", Pt{a.x - gap, a.y}, Pt{dimX - overshoot, a.y});
    doc.line("DIM", Pt{b.x - gap, b.y}, Pt{dimX - overshoot, b.y});
    doc.line("DIM", Pt{dimX, a.y - overshoot}, Pt{dimX, b.y + overshoot});
    drawTickDimension(doc, Pt{dimX, a.y}, s);
    drawTickDimension(doc, Pt{dimX, b.y}, s);
    doc.text("DIM", Pt{dimX - 1.0 * s, 0.5 * (a.y + b.y)}, 3.0 * s, formatLength(std::abs(b.y - a.y)), 90.0,
             HAlign::Center, VAlign::Bottom);
}

void drawArrowHead(DxfDocument& doc, const char* layer, const Pt& tip, const Pt& direction, double size) {
    const Pt d = unit(direction);
    const Pt n{-d.y, d.x};
    const Pt base = tip - d * size;
    doc.solidTriangle(layer, tip, base + n * (0.35 * size), base - n * (0.35 * size));
}

void drawPanel(DxfDocument& doc,
               const PanelGeom& geom,
               const std::vector<PanelGeom>& panels,
               const std::vector<SeamInfo>& seams,
               const Pt& o,
               double s,
               const MembraneCuttingDrawingOptions& options) {
    if (geom.loops.empty()) {
        return;
    }
    const auto at = [&o](const Pt& p) { return p + o; };
    const auto shifted = [&o](const std::vector<Pt>& points) {
        std::vector<Pt> out;
        out.reserve(points.size());
        for (const Pt& p : points) {
            out.push_back(p + o);
        }
        return out;
    };

    for (const auto& [a, b] : geom.meshEdges) {
        doc.line("MESH", at(a), at(b));
    }
    for (const LoopGeom& loop : geom.loops) {
        doc.polyline("NET", shifted(loop.net), true);
        doc.polyline("CUT", shifted(loop.cut), true);
    }

    // 对位标记：净线到裁剪线之间（焊接搭接区内）的短线，标号写在片内。
    for (const MatchMark& mark : geom.marks) {
        doc.line("MARK", at(mark.at), at(mark.at + mark.normal * mark.length));
        const Pt along{-mark.normal.y, mark.normal.x};
        doc.text("TEXT", at(mark.at - mark.normal * (2.2 * s)), 1.8 * s, mark.label, normalizedTextAngle(along),
                 HAlign::Center, VAlign::Middle);
    }

    // 边段注记：缝号、相邻片、净长。
    for (const EdgeRun& run : geom.runs) {
        const LoopGeom& loop = geom.loops[static_cast<std::size_t>(run.loop)];
        const int n = static_cast<int>(loop.net.size());
        double walked = 0.0;
        Pt mid = loop.net[static_cast<std::size_t>(run.start)];
        Pt direction{1.0, 0.0};
        for (int k = 0; k < run.count; ++k) {
            const Pt& a = loop.net[static_cast<std::size_t>((run.start + k) % n)];
            const Pt& b = loop.net[static_cast<std::size_t>((run.start + k + 1) % n)];
            const double segment = length(b - a);
            if (walked + segment >= 0.5 * run.length || k + 1 == run.count) {
                const double t = segment > 0.0 ? std::clamp((0.5 * run.length - walked) / segment, 0.0, 1.0) : 0.0;
                mid = lerp(a, b, t);
                direction = unit(b - a);
                break;
            }
            walked += segment;
        }
        QString label;
        if (run.partner >= 0) {
            const QString seamName = run.seam >= 0 ? seams[static_cast<std::size_t>(run.seam)].name : QString();
            const QString partnerName = &panels[static_cast<std::size_t>(run.partner)] == &geom
                                            ? QStringLiteral("本片")
                                            : panels[static_cast<std::size_t>(run.partner)].name;
            label = QStringLiteral("%1 接%2 L=%3").arg(seamName, partnerName, formatLength(run.length));
        } else {
            label = QStringLiteral("边界 L=%1").arg(formatLength(run.length));
        }
        const Pt inward = outwardNormal(direction) * -1.0;
        doc.text("TEXT", at(mid + inward * (5.5 * s)), 2.5 * s, label, normalizedTextAngle(direction),
                 HAlign::Center, VAlign::Middle);
    }

    for (const CornerPoint& corner : geom.corners) {
        // 角点号写在裁剪线外侧，避开片内的对位标记号。
        doc.circle("POINT", at(corner.at), 0.8 * s);
        doc.text("POINT", at(corner.at - corner.inward * (corner.allowance + 3.0 * s)), 2.2 * s,
                 QString::number(corner.number), 0.0, HAlign::Center, VAlign::Middle);
    }

    // 局部原点。
    doc.line("POINT", at(Pt{-2.0 * s, 0.0}), at(Pt{2.0 * s, 0.0}));
    doc.line("POINT", at(Pt{0.0, -2.0 * s}), at(Pt{0.0, 2.0 * s}));
    doc.text("POINT", at(Pt{-1.0 * s, -1.0 * s}), 2.2 * s, QStringLiteral("O"), 0.0, HAlign::Right, VAlign::Top);

    // 片号、面积、经向。窄片按内切半径缩小注记，尽量留在片内。
    const double k = std::clamp(1.8 * geom.labelClearance / (26.0 * s), 0.3, 1.0);
    const double u = k * s;
    const Pt anchor = geom.labelAnchor;
    doc.text("TEXT", at(anchor + Pt{0.0, 6.0 * u}), 7.0 * u, geom.name, 0.0, HAlign::Center, VAlign::Middle);
    doc.text("TEXT", at(anchor + Pt{0.0, 0.5 * u}), 3.0 * u,
             QStringLiteral("净面积 %1 ㎡  裁剪面积 %2 ㎡").arg(formatArea(geom.netArea), formatArea(geom.cutArea)),
             0.0, HAlign::Center, VAlign::Middle);
    doc.text("TEXT", at(anchor + Pt{0.0, -4.0 * u}), 3.0 * u,
             QStringLiteral("L×W = %1×%2").arg(formatLength(geom.netBox.width()), formatLength(geom.netBox.height())),
             0.0, HAlign::Center, VAlign::Middle);
    const Pt warp{std::cos(geom.warpAngleLocal), std::sin(geom.warpAngleLocal)};
    const double grainLength = std::min(std::clamp(0.3 * geom.netBox.width(), 25.0 * u, 90.0 * u), 0.9 * geom.netBox.width());
    const Pt grainCentre = anchor + Pt{0.0, -9.5 * u};
    const Pt g0 = grainCentre - warp * (0.5 * grainLength);
    const Pt g1 = grainCentre + warp * (0.5 * grainLength);
    doc.line("GRAIN", at(g0), at(g1));
    drawArrowHead(doc, "GRAIN", at(g1), warp, 3.0 * u);
    drawArrowHead(doc, "GRAIN", at(g0), warp * -1.0, 3.0 * u);
    doc.text("GRAIN", at(grainCentre + Pt{0.0, -3.0 * u}), 2.5 * u,
             geom.warpFromMaterial ? QStringLiteral("经向 WARP") : QStringLiteral("经向 WARP（=裁剪方向）"),
             normalizedTextAngle(warp), HAlign::Center, VAlign::Middle);

    // 总长/总宽（净尺寸）。
    const std::vector<Pt>& outer = geom.loops.front().net;
    Pt left = outer.front();
    Pt right = outer.front();
    Pt bottom = outer.front();
    Pt top = outer.front();
    for (const Pt& p : outer) {
        if (p.x < left.x) left = p;
        if (p.x > right.x) right = p;
        if (p.y < bottom.y) bottom = p;
        if (p.y > top.y) top = p;
    }
    drawHorizontalDimension(doc, at(left), at(right), o.y + geom.cutBox.minY - 8.0 * s, s);
    drawVerticalDimension(doc, at(bottom), at(top), o.x + geom.cutBox.minX - 8.0 * s, s);

    // 角点坐标表（局部坐标，mm）。
    if (options.includeCoordinateTable && !geom.corners.empty()) {
        const double rowHeight = kTableRowHeight * s;
        const double textHeight = 2.2 * s;
        double y = geom.cutBox.minY - 14.0 * s;
        const double x0 = geom.cutBox.minX;
        doc.text("TABLE", at(Pt{x0, y - 0.5 * rowHeight}), 2.8 * s,
                 QStringLiteral("%1 角点坐标（mm，原点 O）").arg(geom.name), 0.0, HAlign::Left, VAlign::Middle);
        y -= rowHeight;
        for (std::size_t first = 0; first < geom.corners.size(); first += kCornersPerTableBlock) {
            const std::size_t last = std::min(geom.corners.size(), first + kCornersPerTableBlock);
            const double width = (kTableFirstColumn + (last - first) * kTableColumn) * s;
            const std::array<QString, 3> headers = {QStringLiteral("点号"), QStringLiteral("X"), QStringLiteral("Y")};
            for (int row = 0; row <= 3; ++row) {
                doc.line("TABLE", at(Pt{x0, y - row * rowHeight}), at(Pt{x0 + width, y - row * rowHeight}));
            }
            doc.line("TABLE", at(Pt{x0, y}), at(Pt{x0, y - 3.0 * rowHeight}));
            for (std::size_t c = first; c <= last; ++c) {
                const double x = x0 + (kTableFirstColumn + (c - first) * kTableColumn) * s;
                doc.line("TABLE", at(Pt{x, y}), at(Pt{x, y - 3.0 * rowHeight}));
            }
            for (int row = 0; row < 3; ++row) {
                const double rowY = y - (row + 0.5) * rowHeight;
                doc.text("TABLE", at(Pt{x0 + 0.5 * kTableFirstColumn * s, rowY}), textHeight, headers[static_cast<std::size_t>(row)],
                         0.0, HAlign::Center, VAlign::Middle);
                for (std::size_t c = first; c < last; ++c) {
                    const CornerPoint& corner = geom.corners[c];
                    const QString value = row == 0 ? QString::number(corner.number)
                                          : row == 1 ? QString::number(corner.at.x, 'f', 1)
                                                     : QString::number(corner.at.y, 'f', 1);
                    const double x = x0 + (kTableFirstColumn + (c - first + 0.5) * kTableColumn) * s;
                    doc.text("TABLE", at(Pt{x, rowY}), textHeight, value, 0.0, HAlign::Center, VAlign::Middle);
                }
            }
            y -= 3.0 * rowHeight + 2.0 * s;
        }
    }
}

// ---------------------------------------------------------------------------
// 整图排版
// ---------------------------------------------------------------------------

struct SheetSize {
    const char* name;
    double width;
    double height;
};

constexpr std::array<SheetSize, 3> kSheets = {{{"A2", 594.0, 420.0}, {"A1", 841.0, 594.0}, {"A0", 1189.0, 841.0}}};
constexpr std::array<int, 16> kScales = {1, 2, 5, 10, 20, 25, 50, 100, 150, 200, 250, 300, 500, 1000, 2000, 5000};

// 图框（GB/T 50001）：装订边 25，其余 10；右侧信息栏宽 180（纸面 mm）。
constexpr double kBindingMargin = 25.0;
constexpr double kFrameMargin = 10.0;
constexpr double kInfoWidth = 180.0;
constexpr double kTitleBlockHeight = 40.0;
constexpr int kSummaryRowsPerChunk = 30;
constexpr std::array<double, 8> kSummaryColumns = {16.0, 22.0, 22.0, 22.0, 22.0, 40.0, 16.0, 18.0};

double summaryTableWidth() {
    double width = 0.0;
    for (double column : kSummaryColumns) {
        width += column;
    }
    return width;
}

struct KeyPlanGeometry {
    std::vector<std::vector<Pt>> outlines; // 投影坐标（模型 m）
    std::vector<Pt> labels;
    Box bounds;
    QString projectionNote;
};

KeyPlanGeometry buildKeyPlan(const MembraneCuttingPatternResult& result, const std::vector<PanelGeom>& panels) {
    KeyPlanGeometry plan;
    gt::math::Vector3 ex = gt::math::Vector3::UnitX();
    gt::math::Vector3 ey = gt::math::Vector3::UnitY();
    const gt::math::Vector3 normal = result.axisN.norm() > 1.0e-9 ? gt::math::Vector3(result.axisN.normalized())
                                                                  : gt::math::Vector3::UnitZ();
    if (std::abs(normal.z()) >= 0.7) {
        plan.projectionNote = QStringLiteral("平面投影 X-Y");
    } else {
        ex = result.axisU.normalized();
        ey = result.axisV.normalized();
        plan.projectionNote = QStringLiteral("拟合平面投影");
    }
    for (const PanelGeom& geom : panels) {
        std::vector<Pt> outline;
        if (!geom.loops.empty()) {
            for (const MembranePatternVertex& vertex : geom.loops.front().vertices) {
                outline.push_back(Pt{vertex.xyz.dot(ex), vertex.xyz.dot(ey)});
                plan.bounds.add(outline.back());
            }
        }
        plan.outlines.push_back(std::move(outline));
        plan.labels.push_back(Pt{geom.labelXyz.dot(ex), geom.labelXyz.dot(ey)});
    }
    return plan;
}

QStringList wrapText(const QString& text, double maxUnits) {
    // CJK 字符按 1 个单位、ASCII 按 0.55 个单位估算行宽。
    QStringList lines;
    QString current;
    double units = 0.0;
    for (const QChar ch : text) {
        const double w = ch.unicode() < 128 ? 0.55 : 1.0;
        if (units + w > maxUnits && !current.isEmpty()) {
            lines.push_back(current);
            current = QStringLiteral("   ");
            units = 3 * 0.55;
        }
        current += ch;
        units += w;
    }
    if (!current.trimmed().isEmpty()) {
        lines.push_back(current);
    }
    return lines;
}

QStringList drawingNotes(const MembraneCuttingPatternResult& result,
                         const MembraneCuttingDrawingOptions& options,
                         int scale) {
    double area2d = 0.0;
    double area3d = 0.0;
    bool anyMaterialWarp = false;
    for (std::size_t p = 0; p < result.panels.size(); ++p) {
        area2d += result.panels[p].area2d;
        area3d += result.panels[p].area3d;
        anyMaterialWarp = anyMaterialWarp || result.panels[p].warpFromMaterial;
    }
    QStringList notes;
    notes << QStringLiteral("1. 裁剪片几何按 1:1 绘制，单位 mm；图框与文字按 1:%1 放大，打印比例 1:%1。").arg(scale);
    notes << QStringLiteral("2. CUT 层（红）为裁剪线（下料线）；NET 层为净尺寸线，即焊缝线/成品边线。");
    notes << QStringLiteral("3. 缝边外放 %1 mm（每片每侧）；膜边界外放 %2 mm（索套/夹板边，按节点详图复核）。")
                 .arg(formatLength(options.seamAllowance * kMmPerM), formatLength(options.boundaryAllowance * kMmPerM));
    if (area3d > 0.0) {
        notes << QStringLiteral("4. 裁剪片已按设计预张力做应力补偿展平（展平/空间面积比 %1），图示净尺寸即补偿后下料尺寸。")
                     .arg(QString::number(area2d / area3d, 'f', 4));
    } else {
        notes << QStringLiteral("4. 裁剪片已按设计预张力做应力补偿展平，图示净尺寸即补偿后下料尺寸。");
    }
    notes << (options.matchMarkSpacing > 0.0
                  ? QStringLiteral("5. MARK 层为对位标记（沿缝约每 %1 mm 一个），相邻片同编号标记须对齐后焊接。")
                        .arg(formatLength(options.matchMarkSpacing * kMmPerM))
                  : QStringLiteral("5. MARK 层为缝端对位标记，相邻片同编号标记须对齐后焊接。"));
    notes << (anyMaterialWarp
                  ? QStringLiteral("6. 双向箭头为织物经向（取自膜材主方向），下料时与卷材长度方向一致。")
                  : QStringLiteral("6. 双向箭头为织物经向（膜材未定义主方向，取裁剪方向），下料时与卷材长度方向一致。"));
    int nextNote = 7;
    if (options.fabricWidth > 0.0) {
        notes << QStringLiteral("%1. 卷材有效幅宽 %2 mm，超幅片见明细表“幅宽”栏。")
                     .arg(nextNote++)
                     .arg(formatLength(options.fabricWidth * kMmPerM));
    }
    notes << QStringLiteral("%1. 角点坐标为各片局部坐标，原点 O 为该片净尺寸外包矩形左下角。").arg(nextNote++);
    notes << QStringLiteral("%1. 下料前应以 1:1 样板或数控裁床试切复核，确认无误后批量下料。").arg(nextNote++);
    return notes;
}

struct SheetPlan {
    double s = 1.0;
    int scale = 1;
    SheetSize sheet = kSheets[1];
    double frameWidth = 0.0;
    double frameHeight = 0.0;
    std::vector<Pt> panelOrigins;
    std::vector<Pt> summaryChunkTopLeft;
    bool infoColumn = false;
    double keyPlanHeight = 0.0;
    QStringList noteLines;
    bool fits = false;
};

// 货架式排列：从左到右，放不下换行（自上而下）。返回占用高度。
double shelfPack(const std::vector<std::pair<double, double>>& sizes,
                 double availableWidth,
                 double gap,
                 std::vector<Pt>* topLeftOut) {
    double x = 0.0;
    double y = 0.0;
    double rowHeight = 0.0;
    topLeftOut->clear();
    for (const auto& [w, h] : sizes) {
        if (x > 0.0 && x + w > availableWidth) {
            y -= rowHeight + gap;
            x = 0.0;
            rowHeight = 0.0;
        }
        topLeftOut->push_back(Pt{x, y});
        x += w + gap;
        rowHeight = std::max(rowHeight, h);
    }
    return -y + rowHeight;
}

SheetPlan planSheet(const std::vector<PanelGeom>& panels,
                    const KeyPlanGeometry& keyPlan,
                    const QStringList& notes,
                    const MembraneCuttingDrawingOptions& options,
                    int scale,
                    const SheetSize& sheet,
                    bool forceFit) {
    SheetPlan plan;
    plan.scale = scale;
    plan.s = static_cast<double>(scale);
    plan.sheet = sheet;
    const double s = plan.s;
    plan.frameWidth = sheet.width * s;
    plan.frameHeight = sheet.height * s;
    plan.infoColumn = options.includeFrame || options.includeKeyPlan;
    const double innerLeft = kBindingMargin * s;
    const double innerRight = plan.frameWidth - kFrameMargin * s;
    const double innerHeight = (sheet.height - 2.0 * kFrameMargin) * s;
    const double availableWidth =
        innerRight - innerLeft - 10.0 * s - (plan.infoColumn ? (kInfoWidth + 6.0) * s : 0.0);

    std::vector<std::pair<double, double>> sizes;
    std::vector<Box> cells;
    for (const PanelGeom& geom : panels) {
        const Box cell = geom.loops.empty() ? Box{} : panelCellBox(geom, s, options);
        cells.push_back(cell);
        sizes.push_back({cell.valid() ? cell.width() : 0.0, cell.valid() ? cell.height() : 0.0});
    }
    const int rows = static_cast<int>(panels.size());
    const int chunks = std::max(1, (rows + kSummaryRowsPerChunk - 1) / kSummaryRowsPerChunk);
    for (int c = 0; c < chunks; ++c) {
        const int chunkRows = std::min(kSummaryRowsPerChunk, rows - c * kSummaryRowsPerChunk);
        const bool last = c + 1 == chunks;
        sizes.push_back({(summaryTableWidth() + 6.0) * s, (8.0 + 6.0 * (chunkRows + 1 + (last ? 1 : 0)) + 6.0) * s});
    }
    std::vector<Pt> topLeft;
    const double packedHeight = shelfPack(sizes, availableWidth, 4.0 * s, &topLeft);
    double maxWidth = 0.0;
    for (const auto& size : sizes) {
        maxWidth = std::max(maxWidth, size.first);
    }

    double infoHeight = 0.0;
    if (plan.infoColumn) {
        if (options.includeKeyPlan && keyPlan.bounds.valid()) {
            const double maxW = (kInfoWidth - 10.0) * s;
            const double maxH = 130.0 * s;
            const double bw = std::max(keyPlan.bounds.width(), 1.0e-9);
            const double bh = std::max(keyPlan.bounds.height(), 1.0e-9);
            plan.keyPlanHeight = std::max(30.0 * s, std::min(maxH, maxW * bh / bw));
            infoHeight += 10.0 * s + plan.keyPlanHeight + 6.0 * s;
        }
        if (options.includeFrame) {
            for (const QString& note : notes) {
                plan.noteLines += wrapText(note, 58.0);
            }
            infoHeight += (plan.noteLines.size() + 1) * 5.5 * s + 6.0 * s + kTitleBlockHeight * s;
        }
    }

    const double neededHeight = std::max(packedHeight + 10.0 * s, infoHeight);
    plan.fits = maxWidth <= availableWidth && neededHeight <= innerHeight;
    if (!plan.fits && forceFit) {
        // 加长图框：宽度不足时加宽，高度不足时加高。
        const double extraWidth = std::max(0.0, maxWidth - availableWidth);
        plan.frameWidth += extraWidth;
        const std::vector<std::pair<double, double>> unchanged = sizes;
        const double repacked = shelfPack(unchanged, availableWidth + extraWidth, 4.0 * s, &topLeft);
        const double needed = std::max(repacked + 10.0 * s, infoHeight);
        plan.frameHeight += std::max(0.0, needed - innerHeight);
        plan.fits = true;
    }
    const double packTop = plan.frameHeight - kFrameMargin * s - 5.0 * s;
    const double packLeft = innerLeft + 5.0 * s;
    plan.panelOrigins.clear();
    for (std::size_t p = 0; p < panels.size(); ++p) {
        const Pt cellTopLeft = Pt{packLeft, packTop} + topLeft[p];
        const Box& cell = cells[p];
        plan.panelOrigins.push_back(cell.valid() ? cellTopLeft - Pt{cell.minX, cell.maxY} : cellTopLeft);
    }
    for (std::size_t c = panels.size(); c < topLeft.size(); ++c) {
        plan.summaryChunkTopLeft.push_back(Pt{packLeft, packTop} + topLeft[c]);
    }
    return plan;
}

void drawSummaryTables(DxfDocument& doc,
                       const SheetPlan& plan,
                       const std::vector<PanelGeom>& panels,
                       const MembraneCuttingDrawingOptions& options) {
    const double s = plan.s;
    const double rowHeight = 6.0 * s;
    const double textHeight = 2.8 * s;
    const double width = summaryTableWidth() * s;
    const std::array<QString, 8> headers = {
        QStringLiteral("片号"), QStringLiteral("净面积(㎡)"), QStringLiteral("裁剪面积(㎡)"),
        QStringLiteral("长L(mm)"), QStringLiteral("宽W(mm)"), QStringLiteral("相邻片"),
        QStringLiteral("幅宽"), QStringLiteral("质量")};
    double totalNet = 0.0;
    double totalCut = 0.0;
    for (const PanelGeom& geom : panels) {
        totalNet += geom.netArea;
        totalCut += geom.cutArea;
    }
    const auto rowValues = [&](const PanelGeom& geom) {
        QStringList neighbours;
        for (int index : geom.neighbours) {
            neighbours << panels[static_cast<std::size_t>(index)].name;
        }
        QString neighbourText = neighbours.mid(0, 3).join(QLatin1Char(','));
        if (neighbours.size() > 3) {
            neighbourText += QStringLiteral(",…");
        }
        QString widthCheck = QStringLiteral("-");
        if (options.fabricWidth > 0.0) {
            widthCheck = geom.cutBox.height() > options.fabricWidth * kMmPerM + 1.0e-6 ? QStringLiteral("超幅")
                                                                                      : QStringLiteral("OK");
        }
        return std::array<QString, 8>{geom.name, formatArea(geom.netArea), formatArea(geom.cutArea),
                                      formatLength(geom.netBox.width()), formatLength(geom.netBox.height()),
                                      neighbourText.isEmpty() ? QStringLiteral("-") : neighbourText,
                                      widthCheck, geom.quality};
    };
    for (std::size_t c = 0; c < plan.summaryChunkTopLeft.size(); ++c) {
        const Pt topLeft = plan.summaryChunkTopLeft[c];
        const std::size_t first = c * kSummaryRowsPerChunk;
        const std::size_t last = std::min(panels.size(), first + kSummaryRowsPerChunk);
        const bool lastChunk = c + 1 == plan.summaryChunkTopLeft.size();
        doc.text("TABLE", topLeft + Pt{0.0, -4.0 * s}, 4.5 * s,
                 c == 0 ? QStringLiteral("裁剪片明细表") : QStringLiteral("裁剪片明细表（续）"), 0.0, HAlign::Left,
                 VAlign::Middle);
        const double tableTop = topLeft.y - 8.0 * s;
        const int rowCount = static_cast<int>(last - first) + 1 + (lastChunk ? 1 : 0);
        for (int row = 0; row <= rowCount; ++row) {
            doc.line("TABLE", Pt{topLeft.x, tableTop - row * rowHeight}, Pt{topLeft.x + width, tableTop - row * rowHeight});
        }
        double x = topLeft.x;
        doc.line("TABLE", Pt{x, tableTop}, Pt{x, tableTop - rowCount * rowHeight});
        std::array<double, 8> centres{};
        for (std::size_t col = 0; col < kSummaryColumns.size(); ++col) {
            centres[col] = x + 0.5 * kSummaryColumns[col] * s;
            x += kSummaryColumns[col] * s;
            doc.line("TABLE", Pt{x, tableTop}, Pt{x, tableTop - rowCount * rowHeight});
        }
        const auto writeRow = [&](int row, const std::array<QString, 8>& values) {
            const double y = tableTop - (row + 0.5) * rowHeight;
            for (std::size_t col = 0; col < values.size(); ++col) {
                doc.text("TABLE", Pt{centres[col], y}, textHeight, values[col], 0.0, HAlign::Center, VAlign::Middle);
            }
        };
        writeRow(0, headers);
        int row = 1;
        for (std::size_t p = first; p < last; ++p) {
            writeRow(row++, rowValues(panels[p]));
        }
        if (lastChunk) {
            writeRow(row, {QStringLiteral("合计"), formatArea(totalNet), formatArea(totalCut), QString(), QString(),
                           QStringLiteral("%1 片").arg(panels.size()), QString(), QString()});
        }
    }
}

void drawInfoColumn(DxfDocument& doc,
                    const SheetPlan& plan,
                    const std::vector<PanelGeom>& panels,
                    const KeyPlanGeometry& keyPlan,
                    const MembraneCuttingDrawingOptions& options) {
    const double s = plan.s;
    const double right = plan.frameWidth - kFrameMargin * s;
    const double left = right - kInfoWidth * s;
    const double bottom = kFrameMargin * s;
    double y = plan.frameHeight - kFrameMargin * s - 4.0 * s;

    if (options.includeKeyPlan && keyPlan.bounds.valid()) {
        doc.text("KEYPLAN", Pt{left + 5.0 * s, y - 3.0 * s}, 4.5 * s,
                 QStringLiteral("布片索引图（%1，示意）").arg(keyPlan.projectionNote), 0.0, HAlign::Left, VAlign::Middle);
        y -= 10.0 * s;
        const double maxW = (kInfoWidth - 10.0) * s;
        const double bw = std::max(keyPlan.bounds.width(), 1.0e-9);
        const double bh = std::max(keyPlan.bounds.height(), 1.0e-9);
        const double scale = std::min(maxW / bw, plan.keyPlanHeight / bh);
        const Pt origin{left + 5.0 * s + 0.5 * (maxW - bw * scale), y - plan.keyPlanHeight + 0.5 * (plan.keyPlanHeight - bh * scale)};
        const auto map = [&](const Pt& p) {
            return origin + Pt{(p.x - keyPlan.bounds.minX) * scale, (p.y - keyPlan.bounds.minY) * scale};
        };
        for (std::size_t p = 0; p < keyPlan.outlines.size(); ++p) {
            std::vector<Pt> outline;
            for (const Pt& point : keyPlan.outlines[p]) {
                outline.push_back(map(point));
            }
            doc.polyline("KEYPLAN", outline, true);
            if (!keyPlan.outlines[p].empty()) {
                doc.text("KEYPLAN", map(keyPlan.labels[p]), 2.5 * s, panels[p].name, 0.0, HAlign::Center, VAlign::Middle);
            }
        }
        y -= plan.keyPlanHeight + 6.0 * s;
    }

    if (!options.includeFrame) {
        return;
    }
    doc.text("TEXT", Pt{left + 5.0 * s, y - 3.0 * s}, 4.5 * s, QStringLiteral("说明："), 0.0, HAlign::Left,
             VAlign::Middle);
    y -= 5.5 * s;
    for (const QString& line : plan.noteLines) {
        y -= 5.5 * s;
        doc.text("TEXT", Pt{left + 5.0 * s, y}, 3.0 * s, line, 0.0, HAlign::Left, VAlign::Middle);
    }

    // 标题栏（纸面 180×40，五行）。
    const double rowHeight = 8.0 * s;
    const double top = bottom + kTitleBlockHeight * s;
    doc.rectangle("FRAME", Pt{left, bottom}, Pt{right, top});
    for (int row = 1; row < 5; ++row) {
        doc.line("FRAME", Pt{left, bottom + row * rowHeight}, Pt{right, bottom + row * rowHeight});
    }
    struct Cell {
        double width;
        QString text;
        bool label;
    };
    const QString title = options.drawingTitle.trimmed().isEmpty() ? QStringLiteral("膜结构裁剪图") : options.drawingTitle;
    const QString date = options.dateText.trimmed().isEmpty() ? QDate::currentDate().toString(QStringLiteral("yyyy-MM-dd"))
                                                              : options.dateText;
    const std::array<std::vector<Cell>, 5> rows = {{
        {{25.0, QStringLiteral("工程名称"), true}, {155.0, options.projectName, false}},
        {{25.0, QStringLiteral("图名"), true}, {155.0, title, false}},
        {{25.0, QStringLiteral("图号"), true}, {40.0, options.drawingNumber, false},
         {20.0, QStringLiteral("比例"), true}, {30.0, QStringLiteral("1:%1").arg(plan.scale), false},
         {20.0, QStringLiteral("单位"), true}, {45.0, QStringLiteral("mm（几何 1:1）"), false}},
        {{25.0, QStringLiteral("日期"), true}, {40.0, date, false},
         {20.0, QStringLiteral("膜材"), true}, {95.0, options.materialName, false}},
        {{25.0, QStringLiteral("设计"), true}, {40.0, options.designer, false},
         {20.0, QStringLiteral("校对"), true}, {30.0, QString(), false},
         {20.0, QStringLiteral("审核"), true}, {45.0, QString(), false}},
    }};
    for (std::size_t r = 0; r < rows.size(); ++r) {
        const double rowTop = top - r * rowHeight;
        double x = left;
        for (std::size_t c = 0; c < rows[r].size(); ++c) {
            const Cell& cell = rows[r][c];
            if (c > 0) {
                doc.line("FRAME", Pt{x, rowTop}, Pt{x, rowTop - rowHeight});
            }
            const double height = cell.label ? 3.0 * s : (r == 1 ? 4.5 * s : 3.5 * s);
            doc.text("FRAME", Pt{x + 0.5 * cell.width * s, rowTop - 0.5 * rowHeight}, height, cell.text, 0.0,
                     HAlign::Center, VAlign::Middle);
            x += cell.width * s;
        }
    }
}

bool validateResult(const MembraneCuttingPatternResult& result, QString* errorMessage) {
    if (result.panels.empty()) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("没有可导出的裁剪片。");
        }
        return false;
    }
    return true;
}

MembraneCuttingDrawingPanelSummary panelSummary(const PanelGeom& geom,
                                                const std::vector<PanelGeom>& panels,
                                                const MembraneCuttingDrawingOptions& options) {
    MembraneCuttingDrawingPanelSummary summary;
    summary.name = geom.name;
    summary.netArea = geom.netArea * 1.0e-6;
    summary.cutArea = geom.cutArea * 1.0e-6;
    summary.length = geom.netBox.width() / kMmPerM;
    summary.width = geom.netBox.height() / kMmPerM;
    summary.cutWidth = geom.cutBox.height() / kMmPerM;
    for (int index : geom.neighbours) {
        summary.neighbours << panels[static_cast<std::size_t>(index)].name;
    }
    summary.matchMarks = static_cast<int>(geom.marks.size());
    summary.corners = static_cast<int>(geom.corners.size());
    summary.exceedsFabricWidth = options.fabricWidth > 0.0 && summary.cutWidth > options.fabricWidth + 1.0e-9;
    for (const LoopGeom& loop : geom.loops) {
        summary.cutLineSelfIntersections += loop.cutSelfIntersections;
    }
    return summary;
}

} // namespace

bool exportMembraneCuttingDxf(const MembraneCuttingPatternResult& result,
                              const MembraneCuttingDrawingOptions& options,
                              const QString& filePath,
                              MembraneCuttingDrawingSummary* summaryOut,
                              QString* errorMessage) {
    if (!validateResult(result, errorMessage)) {
        return false;
    }
    QStringList warnings;
    std::vector<SeamInfo> seams;
    const std::vector<PanelGeom> panels = buildPanelGeometry(result, options, &seams, &warnings);
    const KeyPlanGeometry keyPlan = buildKeyPlan(result, panels);

    // 自小到大试打印比例与图幅，取第一个能放下的组合；都放不下则 A0 加长。
    SheetPlan plan;
    bool found = false;
    for (int scale : kScales) {
        const QStringList notes = drawingNotes(result, options, scale);
        for (const SheetSize& sheet : kSheets) {
            plan = planSheet(panels, keyPlan, notes, options, scale, sheet, false);
            if (plan.fits) {
                found = true;
                break;
            }
        }
        if (found) {
            break;
        }
    }
    if (!found) {
        const int scale = kScales.back();
        plan = planSheet(panels, keyPlan, drawingNotes(result, options, scale), options, scale, kSheets.back(), true);
        warnings.push_back(QStringLiteral("内容超出 A0 图幅，已按 1:%1 加长图框。").arg(scale));
    }

    DxfDocument doc;
    const double s = plan.s;
    if (options.includeFrame) {
        doc.rectangle("FRAME", Pt{0.0, 0.0}, Pt{plan.frameWidth, plan.frameHeight});
        doc.rectangle("FRAME", Pt{kBindingMargin * s, kFrameMargin * s},
                      Pt{plan.frameWidth - kFrameMargin * s, plan.frameHeight - kFrameMargin * s});
    }
    for (std::size_t p = 0; p < panels.size(); ++p) {
        drawPanel(doc, panels[p], panels, seams, plan.panelOrigins[p], s, options);
    }
    drawSummaryTables(doc, plan, panels, options);
    if (plan.infoColumn) {
        drawInfoColumn(doc, plan, panels, keyPlan, options);
    }
    if (!doc.save(filePath, s, errorMessage)) {
        return false;
    }

    if (summaryOut != nullptr) {
        MembraneCuttingDrawingSummary summary;
        summary.seamCount = static_cast<int>(seams.size());
        summary.scaleDenominator = plan.scale;
        summary.sheetName = QString::fromLatin1(plan.sheet.name);
        for (const PanelGeom& geom : panels) {
            if (geom.loops.empty()) {
                continue;
            }
            MembraneCuttingDrawingPanelSummary panel = panelSummary(geom, panels, options);
            summary.matchMarkCount += panel.matchMarks;
            summary.totalNetArea += panel.netArea;
            summary.totalCutArea += panel.cutArea;
            if (panel.exceedsFabricWidth) {
                warnings.push_back(QStringLiteral("%1 含外放宽度 %2 mm 超过卷材幅宽 %3 mm。")
                                       .arg(panel.name, formatLength(panel.cutWidth * kMmPerM),
                                            formatLength(options.fabricWidth * kMmPerM)));
            }
            if (panel.cutLineSelfIntersections > 0) {
                warnings.push_back(QStringLiteral("%1 裁剪线有 %2 处自交（外放大于局部尺寸），请复核该片。")
                                       .arg(panel.name)
                                       .arg(panel.cutLineSelfIntersections));
            }
            summary.panels.push_back(std::move(panel));
        }
        summary.warnings = warnings;
        *summaryOut = std::move(summary);
    }
    return true;
}

bool exportMembraneCuttingPanelDxfs(const MembraneCuttingPatternResult& result,
                                    const MembraneCuttingDrawingOptions& options,
                                    const QString& directory,
                                    const QString& baseName,
                                    QStringList* filesOut,
                                    QString* errorMessage) {
    if (!validateResult(result, errorMessage)) {
        return false;
    }
    std::vector<SeamInfo> seams;
    const std::vector<PanelGeom> panels = buildPanelGeometry(result, options, &seams, nullptr);
    MembraneCuttingDrawingOptions panelOptions = options;
    panelOptions.includeReferenceMesh = false;
    QStringList files;
    for (const PanelGeom& geom : panels) {
        if (geom.loops.empty()) {
            continue;
        }
        // 注记比例：该片（含尺寸与坐标表）能放进 A3 的最小比例。
        int scale = kScales.back();
        for (int candidate : kScales) {
            const Box cell = panelCellBox(geom, candidate, panelOptions);
            if (cell.width() <= 385.0 * candidate && cell.height() <= 277.0 * candidate) {
                scale = candidate;
                break;
            }
        }
        const double s = scale;
        DxfDocument doc;
        drawPanel(doc, geom, panels, seams, Pt{}, s, panelOptions);
        doc.text("TEXT", Pt{geom.cutBox.minX, geom.cutBox.maxY + 4.0 * s}, 3.5 * s,
                 QStringLiteral("%1  %2  几何 1:1 单位 mm  缝边外放 %3  边界外放 %4  注记 1:%5")
                     .arg(geom.name, options.projectName, formatLength(options.seamAllowance * kMmPerM),
                          formatLength(options.boundaryAllowance * kMmPerM))
                     .arg(scale),
                 0.0, HAlign::Left, VAlign::Bottom);
        const QString path = QDir(directory).filePath(QStringLiteral("%1_%2.dxf").arg(baseName, geom.name));
        if (!doc.save(path, s, errorMessage)) {
            return false;
        }
        files << path;
    }
    if (filesOut != nullptr) {
        *filesOut = files;
    }
    return true;
}

} // namespace gt::exporting
