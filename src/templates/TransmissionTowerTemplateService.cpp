#include <QCoreApplication>
#include "templates/TransmissionTowerTemplateService.h"

#include "templates/TemplateMemberGroups.h"

#include <QJsonArray>
#include <QStringList>
#include <QVector3D>

#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <map>
#include <set>
#include <tuple>
#include <utility>
#include <vector>

namespace gt::templates {
namespace {

using Vec3 = gt::math::Vector3;

constexpr double kGravity = 9.81; // 与 GuiModel::syncSelfWeightLoads 一致，初始悬链线才与求解器自重精确平衡
constexpr double kMinPositive = 1.0e-9;
constexpr double kCoordTolerance = 1.0e-6;
constexpr double kFallbackCableTension = 10000.0;

QJsonArray idsToJson(const std::vector<int>& ids) {
    QJsonArray array;
    for (int id : ids) {
        array.push_back(id);
    }
    return array;
}

double jsonDouble(const QJsonObject& object,
                  const QString& primaryKey,
                  double fallback,
                  std::initializer_list<QString> aliases = {}) {
    auto readValue = [fallback](const QJsonValue& value) {
        if (value.isDouble()) {
            return value.toDouble(fallback);
        }
        if (value.isString()) {
            bool ok = false;
            const double parsed = value.toString().trimmed().toDouble(&ok);
            if (ok) {
                return parsed;
            }
        }
        return fallback;
    };
    if (object.contains(primaryKey)) {
        return readValue(object.value(primaryKey));
    }
    for (const QString& alias : aliases) {
        if (object.contains(alias)) {
            return readValue(object.value(alias));
        }
    }
    return fallback;
}

int jsonInt(const QJsonObject& object,
            const QString& primaryKey,
            int fallback,
            std::initializer_list<QString> aliases = {}) {
    const double value = jsonDouble(object, primaryKey, static_cast<double>(fallback), aliases);
    return std::isfinite(value) ? static_cast<int>(std::llround(value)) : fallback;
}

bool jsonBool(const QJsonObject& object,
              const QString& primaryKey,
              bool fallback,
              std::initializer_list<QString> aliases = {}) {
    if (object.contains(primaryKey)) {
        return object.value(primaryKey).toBool(fallback);
    }
    for (const QString& alias : aliases) {
        if (object.contains(alias)) {
            return object.value(alias).toBool(fallback);
        }
    }
    return fallback;
}

QString jsonString(const QJsonObject& object,
                   const QString& primaryKey,
                   const QString& fallback,
                   std::initializer_list<QString> aliases = {}) {
    if (object.value(primaryKey).isString()) {
        return object.value(primaryKey).toString();
    }
    for (const QString& alias : aliases) {
        if (object.value(alias).isString()) {
            return object.value(alias).toString();
        }
    }
    return fallback;
}

double positiveOr(double value, double fallback) {
    return value > 0.0 && std::isfinite(value) ? value : fallback;
}

double finiteOr(double value, double fallback) {
    return std::isfinite(value) ? value : fallback;
}

Vec3 lerp(const Vec3& a, const Vec3& b, double t) {
    // a(1-t) + bt 在 t=0/1 时精确返回端点，保证相邻构件按坐标去重时能共用节点。
    return a * (1.0 - t) + b * t;
}

int panelsFor(double length, double target, int minimum) {
    const double safeTarget = std::max(target, 0.1);
    return std::max(minimum, static_cast<int>(std::llround(std::max(length, 0.0) / safeTarget)));
}

// 两条斜材（p0→p1、q0→q1）的交点：平面四边形时为精确交点；轻微翘曲时取最近点中点。
// 交点不在两杆中段或翘曲过大时返回 false（回退为单斜材）。
bool diagonalCrossing(const Vec3& p0, const Vec3& p1, const Vec3& q0, const Vec3& q1, Vec3* out) {
    const Vec3 u = p1 - p0;
    const Vec3 v = q1 - q0;
    const Vec3 w0 = p0 - q0;
    const double a = u.dot(u);
    const double b = u.dot(v);
    const double c = v.dot(v);
    const double d = u.dot(w0);
    const double e = v.dot(w0);
    const double denom = a * c - b * b;
    if (!(a > kMinPositive) || !(c > kMinPositive) || denom <= 1.0e-10 * a * c) {
        return false;
    }
    const double s = (b * e - c * d) / denom;
    const double t = (a * e - b * d) / denom;
    if (s < 0.05 || s > 0.95 || t < 0.05 || t > 0.95) {
        return false;
    }
    const Vec3 ps = p0 + u * s;
    const Vec3 qt = q0 + v * t;
    if ((ps - qt).norm() > 0.05 * std::sqrt(std::min(a, c))) {
        return false;
    }
    *out = 0.5 * (ps + qt);
    return true;
}

// 每档索分段数：显式给定则用之，否则按目标单元长度 ceil(弦长/目标长度)，至少 4 段。
int segmentsForSpan(const TransmissionTowerTemplateOptions& options, double chordLength) {
    if (options.cableSegments > 0) {
        return options.cableSegments;
    }
    const int bySpacing = static_cast<int>(std::ceil(chordLength / options.cableSegmentLength - 1.0e-9));
    return std::clamp(bySpacing, 4, 1000);
}

enum class MemberKind { Leg, Brace };

struct PrismFlags {
    bool bottomRing = true; // 底截面横材（与已有构件共面时关闭，避免重叠杆件）
    bool topRing = true;
    int planEvery = 2;      // 每隔几个截面加一根截面对角线（横隔面）；0 = 不加
};

// 横担端部 / 窗口中部的导线挂点：截面下平面两节点 + 挂点中心。
struct PhaseHang {
    int minusNode = 0;
    int plusNode = 0;
    Vec3 center = Vec3::Zero();
    double halfWidth = 0.0;
};

struct TowerAttachments {
    std::vector<PhaseHang> phases;
    std::vector<int> groundWireNodes;
    std::vector<int> baseNodes;
    double topZ = 0.0;
};

std::array<Vec3, 4> squareSection(double half, double z) {
    return {Vec3(-half, -half, z), Vec3(half, -half, z), Vec3(half, half, z), Vec3(-half, half, z)};
}

// 沿 y 的横担截面：下平面 z0、高 depth、x 向半宽 halfX。
std::array<Vec3, 4> crossarmSection(double y, double z0, double depth, double halfX) {
    return {Vec3(-halfX, y, z0), Vec3(halfX, y, z0), Vec3(halfX, y, z0 + depth), Vec3(-halfX, y, z0 + depth)};
}

class TransmissionLineBuilder {
public:
    TransmissionLineBuilder(gt::model::GuiModel& model,
                            const TransmissionTowerTemplateOptions& options,
                            TransmissionTowerTemplateResult& result)
        : model_(model), options_(options), result_(result) {}

    // 切换当前塔（局部坐标原点、命名与分组归属）；可重复切回已建过的塔。
    void beginTower(int index, const Vec3& origin) {
        towerIndex_ = std::max(0, index);
        origin_ = origin;
        const std::size_t count = static_cast<std::size_t>(towerIndex_) + 1;
        if (towerBeamIds_.size() < count) {
            towerBeamIds_.resize(count);
            nodeSerials_.resize(count, 0);
            beamSerials_.resize(count, 0);
        }
    }

    const std::vector<std::vector<int>>& towerBeamIds() const { return towerBeamIds_; }
    const QStringList& errors() const { return errors_; }

    // 塔局部坐标 → 节点；同坐标节点复用。
    int towerNode(const Vec3& local) {
        return node(origin_ + local,
                    QStringLiteral("%1 T%2 N%3")
                        .arg(options_.name)
                        .arg(towerIndex_ + 1)
                        .arg(++nodeSerials_[static_cast<std::size_t>(towerIndex_)]));
    }

    int node(const Vec3& world, const QString& name) {
        const auto key = std::make_tuple(std::llround(world.x() / kCoordTolerance),
                                         std::llround(world.y() / kCoordTolerance),
                                         std::llround(world.z() / kCoordTolerance));
        const auto it = subnodeByKey_.find(key);
        if (it != subnodeByKey_.end()) {
            return it->second;
        }
        const int nodeId = model_.addSingleNodePrecise(name, world, 0.0f);
        if (nodeId <= 0) {
            appendError(QStringLiteral("Cannot create node %1.").arg(name));
            return 0;
        }
        result_.nodeIds.push_back(nodeId);
        const gt::model::GeneralizedNode* created = model_.findGeneralizedNode(nodeId);
        if (created == nullptr || created->subnodes.empty()) {
            return 0;
        }
        const int subnodeId = created->subnodes.front().id;
        result_.subnodeIds.push_back(subnodeId);
        subnodeByKey_.emplace(key, subnodeId);
        positionBySubnode_.emplace(subnodeId, world);
        return subnodeId;
    }

    Vec3 position(int subnodeId) const {
        const auto it = positionBySubnode_.find(subnodeId);
        return it != positionBySubnode_.end() ? it->second : Vec3::Zero();
    }

    int beam(int a, int b, MemberKind kind) {
        if (a <= 0 || b <= 0 || a == b) {
            return 0;
        }
        if (!usedEdges_.insert(std::minmax(a, b)).second) {
            return 0;
        }
        if ((position(a) - position(b)).norm() <= 10.0 * kCoordTolerance) {
            return 0;
        }
        const bool leg = kind == MemberKind::Leg;
        const QString beamName = QStringLiteral("%1 T%2 %3 %4")
                                     .arg(options_.name)
                                     .arg(towerIndex_ + 1)
                                     .arg(leg ? QStringLiteral("Leg") : QStringLiteral("Brace"))
                                     .arg(++beamSerials_[static_cast<std::size_t>(towerIndex_)]);
        const int id = model_.addBeamElement(beamName,
                                             a,
                                             b,
                                             leg ? options_.legElasticModulus : options_.braceElasticModulus,
                                             leg ? options_.legArea : options_.braceArea,
                                             leg ? options_.legInertiaY : options_.braceInertiaY,
                                             leg ? options_.legInertiaZ : options_.braceInertiaZ,
                                             leg ? options_.legTorsionConstant : options_.braceTorsionConstant,
                                             leg ? options_.legDensity : options_.braceDensity,
                                             leg ? options_.legPoissonRatio : options_.bracePoissonRatio,
                                             true);
        if (id <= 0) {
            appendError(QStringLiteral("Cannot create tower member %1: invalid beam parameters.").arg(beamName));
            return 0;
        }
        const QString& sectionKind = leg ? options_.legSectionLibraryKind : options_.braceSectionLibraryKind;
        const QString& sectionName = leg ? options_.legSectionName : options_.braceSectionName;
        const QJsonObject& sectionParameters = leg ? options_.legSectionParameters : options_.braceSectionParameters;
        if (!sectionKind.trimmed().isEmpty() || !sectionName.trimmed().isEmpty() || !sectionParameters.isEmpty()) {
            model_.setBeamElementSection(id, sectionKind, sectionName, sectionParameters);
        }
        (leg ? result_.legBeamElementIds : result_.braceBeamElementIds).push_back(id);
        towerBeamIds_[static_cast<std::size_t>(towerIndex_)].push_back(id);
        return id;
    }

    // 四棱格构段：bottom/top 为塔局部坐标下按环向顺序排列的 4 个角点，沿两截面线性插值出
    // panels 个节间；四条棱为主材，截面周边为横材，四个侧面布置交叉或单斜材。
    // 顶截面 4 点重合时退化为四棱锥（地线支架、地线横担端部）。
    void prism(const std::array<Vec3, 4>& bottom,
               const std::array<Vec3, 4>& top,
               int panels,
               const PrismFlags& flags) {
        const int n = std::max(1, panels);
        std::vector<std::array<int, 4>> levels(static_cast<std::size_t>(n + 1));
        for (int k = 0; k <= n; ++k) {
            const double t = static_cast<double>(k) / static_cast<double>(n);
            for (int j = 0; j < 4; ++j) {
                levels[static_cast<std::size_t>(k)][static_cast<std::size_t>(j)] =
                    towerNode(lerp(bottom[static_cast<std::size_t>(j)], top[static_cast<std::size_t>(j)], t));
            }
        }

        for (int k = 0; k < n; ++k) {
            for (int j = 0; j < 4; ++j) {
                beam(levels[static_cast<std::size_t>(k)][static_cast<std::size_t>(j)],
                     levels[static_cast<std::size_t>(k + 1)][static_cast<std::size_t>(j)],
                     MemberKind::Leg);
            }
        }

        for (int k = 0; k <= n; ++k) {
            if ((k == 0 && !flags.bottomRing) || (k == n && !flags.topRing)) {
                continue;
            }
            const auto& ring = levels[static_cast<std::size_t>(k)];
            for (int j = 0; j < 4; ++j) {
                beam(ring[static_cast<std::size_t>(j)], ring[static_cast<std::size_t>((j + 1) % 4)], MemberKind::Brace);
            }
            if (flags.planEvery > 0 && (k % flags.planEvery == 0 || k == n)) {
                beam(ring[0], ring[2], MemberKind::Brace);
            }
        }

        const bool crossBracing = options_.bracing != QStringLiteral("single");
        for (int k = 0; k < n; ++k) {
            for (int j = 0; j < 4; ++j) {
                const int jn = (j + 1) % 4;
                const int a = levels[static_cast<std::size_t>(k)][static_cast<std::size_t>(j)];
                const int b = levels[static_cast<std::size_t>(k)][static_cast<std::size_t>(jn)];
                const int c = levels[static_cast<std::size_t>(k + 1)][static_cast<std::size_t>(jn)];
                const int d = levels[static_cast<std::size_t>(k + 1)][static_cast<std::size_t>(j)];
                if (a == b || c == d || a == d || b == c) {
                    continue; // 三角形侧面已稳定
                }
                Vec3 crossing;
                if (crossBracing && diagonalCrossing(position(a), position(c), position(b), position(d), &crossing)) {
                    const int center = towerNode(crossing - origin_);
                    beam(a, center, MemberKind::Brace);
                    beam(center, c, MemberKind::Brace);
                    beam(b, center, MemberKind::Brace);
                    beam(center, d, MemberKind::Brace);
                } else if (k % 2 == 0) {
                    beam(a, c, MemberKind::Brace);
                } else {
                    beam(b, d, MemberKind::Brace);
                }
            }
        }
    }

    // 绝缘子串（type1 二力杆）。initialForce 为初始拉力：串若从零力开始就没有几何刚度，
    // 整根导线连同悬垂串可零刚度地横向平移，初始切线刚度奇异，牛顿类求解器第一步即失败。
    int insulator(int crossarmNode, int conductorNode, int phaseIndex, int serial, double initialForce) {
        if (crossarmNode <= 0 || conductorNode <= 0 || crossarmNode == conductorNode) {
            return 0;
        }
        const double stiffness = options_.insulatorElasticModulus * options_.insulatorArea;
        const double rhoOverE = options_.insulatorElasticModulus > 0.0
                                    ? options_.insulatorDensity / options_.insulatorElasticModulus
                                    : 0.0;
        const double length = (position(conductorNode) - position(crossarmNode)).norm();
        const double restLength = stiffness > 0.0 ? length / (1.0 + std::max(0.0, initialForce) / stiffness) : length;
        const QString elementName = QStringLiteral("%1 T%2 Insulator P%3-%4")
                                        .arg(options_.name)
                                        .arg(towerIndex_ + 1)
                                        .arg(phaseIndex + 1)
                                        .arg(serial);
        QString error;
        const int id = model_.addElement(elementName, crossarmNode, conductorNode, 1, QStringLiteral("Strut"),
                                         stiffness, restLength, 0.0, rhoOverE, &error);
        if (id > 0) {
            model_.updateElementMaterial(id, options_.insulatorElasticModulus, options_.insulatorArea, options_.insulatorDensity);
            result_.insulatorElementIds.push_back(id);
        } else {
            appendError(error.isEmpty() ? QStringLiteral("Cannot create insulator %1.").arg(elementName) : error);
        }
        return id;
    }

    // 一档索：节点取离散悬链线上的点（chainPoints 含两端）；水平张力 H 恒定，
    // 各段轴力 = H·段长/段水平投影长，与节点集中自重精确平衡。
    void cableSpan(int a,
                   int b,
                   const std::vector<Vec3>& chainPoints,
                   double horizontalTension,
                   double elasticModulus,
                   double area,
                   double density,
                   const QString& label,
                   std::vector<int>* ids) {
        if (a <= 0 || b <= 0 || a == b || ids == nullptr || chainPoints.size() < 2) {
            return;
        }
        std::vector<int> path;
        path.reserve(chainPoints.size());
        path.push_back(a);
        for (std::size_t k = 1; k + 1 < chainPoints.size(); ++k) {
            path.push_back(node(chainPoints[k], QStringLiteral("%1 %2 N%3").arg(options_.name, label).arg(k)));
        }
        path.push_back(b);

        const double stiffness = elasticModulus * area;
        const double rhoOverE = elasticModulus > 0.0 ? density / elasticModulus : 0.0;
        for (std::size_t idx = 1; idx < path.size(); ++idx) {
            const int from = path[idx - 1];
            const int to = path[idx];
            if (from <= 0 || to <= 0 || from == to) {
                continue;
            }
            const Vec3 delta = position(to) - position(from);
            const double length = delta.norm();
            const double horizontal = std::hypot(delta.x(), delta.y());
            if (!(length > kMinPositive)) {
                continue;
            }
            const double force = horizontal > kMinPositive ? horizontalTension * length / horizontal : horizontalTension;
            const QString elementName = QStringLiteral("%1 %2 #%3").arg(options_.name, label).arg(idx);
            QString error;
            int id = 0;
            if (options_.cableAnalysisType == 1) {
                // 弹性原长：L0 = L / (1 + N/EA)，初始状态下即有目标张力。
                const double restLength = stiffness > 0.0 ? length / (1.0 + force / stiffness) : length;
                id = model_.addElement(elementName, from, to, 1, QStringLiteral("Cable"),
                                       stiffness, restLength, 0.0, rhoOverE, &error);
            } else {
                id = model_.addElement(elementName, from, to, 0, QStringLiteral("Cable"),
                                       stiffness, 0.0, force, rhoOverE, &error);
            }
            if (id > 0) {
                // addElement 只收 EA；显式写入 E/A/密度，属性面板才显示导线的真实材料。
                model_.updateElementMaterial(id, elasticModulus, area, density);
                ids->push_back(id);
            } else {
                appendError(error.isEmpty() ? QStringLiteral("Cannot create cable %1.").arg(elementName) : error);
            }
        }
    }

private:
    void appendError(const QString& message) {
        if (errors_.size() < 20) {
            errors_.push_back(message);
        }
    }

    gt::model::GuiModel& model_;
    const TransmissionTowerTemplateOptions& options_;
    TransmissionTowerTemplateResult& result_;
    std::map<std::tuple<long long, long long, long long>, int> subnodeByKey_;
    std::map<int, Vec3> positionBySubnode_;
    std::set<std::pair<int, int>> usedEdges_;
    std::vector<std::vector<int>> towerBeamIds_{1};
    std::vector<int> nodeSerials_{0};
    std::vector<int> beamSerials_{0};
    QStringList errors_;
    Vec3 origin_ = Vec3::Zero();
    int towerIndex_ = 0;
};

// 由塔局部坐标查挂点：节点在 prism() 中已按坐标建立，这里按同一坐标取回编号。
PhaseHang makeHang(TransmissionLineBuilder& builder, double y, double z, double halfWidth) {
    PhaseHang hang;
    hang.minusNode = builder.towerNode(Vec3(-halfWidth, y, z));
    hang.plusNode = builder.towerNode(Vec3(halfWidth, y, z));
    hang.center = Vec3(0.0, y, z);
    hang.halfWidth = halfWidth;
    return hang;
}

struct TowerGeometry {
    double b0 = 4.0;      // 塔腿底部半根开
    double bw = 1.2;      // 腰部半宽
    double hc = 2.0;      // 横担高度
    double tipDepth = 1.0;
    double tipHalfX = 0.6;
    double panel = 3.0;
    double crossarmPanel = 2.0;
};

// 酒杯型 / 猫头型共用：腰部 → 两侧上曲臂 → 顶横担 → 地线支架。
// topCantilever 为顶横担在曲臂外侧的悬挑端（酒杯型挂边相），<=0 表示横担止于曲臂外缘（猫头型）。
void buildCupHead(TransmissionLineBuilder& builder,
                  const TowerGeometry& g,
                  double waistZ,
                  double crossarmZ,
                  double armCenterY,
                  double crossarmHalfLength,
                  double groundWireHeight,
                  TowerAttachments* attachments) {
    const double bx = g.bw;
    const double armHalf = 0.5 * g.bw;
    const double yi = armCenterY - armHalf;
    const double yo = armCenterY + armHalf;
    const bool cantilever = crossarmHalfLength > yo + 1.0e-6;

    PrismFlags armFlags;
    armFlags.bottomRing = true; // 两曲臂底环合起来正好是腰部横隔面（中线处分段）
    armFlags.topRing = false;   // 顶环与横担下弦重合，由横担生成
    const double armLength = std::hypot(armCenterY, crossarmZ - waistZ);
    const int armPanels = panelsFor(armLength, g.panel, 2);
    for (double side : {-1.0, 1.0}) {
        const double yInner = side * 0.0;
        const double yOuter = side * g.bw;
        const double tInner = side * yi;
        const double tOuter = side * yo;
        builder.prism({Vec3(-bx, yInner, waistZ), Vec3(bx, yInner, waistZ), Vec3(bx, yOuter, waistZ), Vec3(-bx, yOuter, waistZ)},
                      {Vec3(-bx, tInner, crossarmZ), Vec3(bx, tInner, crossarmZ), Vec3(bx, tOuter, crossarmZ), Vec3(-bx, tOuter, crossarmZ)},
                      armPanels,
                      armFlags);
    }

    // 顶横担分段断点（含中相挂点 y=0）。
    std::vector<double> stations;
    if (cantilever) {
        stations.push_back(-crossarmHalfLength);
    }
    stations.insert(stations.end(), {-yo, -yi, 0.0, yi, yo});
    if (cantilever) {
        stations.push_back(crossarmHalfLength);
    }
    auto depthAt = [&](double y) {
        return std::abs(y) > yo + 1.0e-9 ? g.tipDepth : g.hc;
    };
    auto halfXAt = [&](double y) {
        return std::abs(y) > yo + 1.0e-9 ? g.tipHalfX : bx;
    };
    PrismFlags crossarmFlags;
    for (std::size_t idx = 1; idx < stations.size(); ++idx) {
        const double y0 = stations[idx - 1];
        const double y1 = stations[idx];
        const bool armPanel = (std::abs(std::abs(y0) - yi) < 1.0e-9 && std::abs(std::abs(y1) - yo) < 1.0e-9)
                              || (std::abs(std::abs(y0) - yo) < 1.0e-9 && std::abs(std::abs(y1) - yi) < 1.0e-9);
        const int panels = armPanel ? 1 : panelsFor(y1 - y0, g.crossarmPanel, 1);
        builder.prism(crossarmSection(y0, crossarmZ, depthAt(y0), halfXAt(y0)),
                      crossarmSection(y1, crossarmZ, depthAt(y1), halfXAt(y1)),
                      panels,
                      crossarmFlags);
    }

    // 地线支架：曲臂正上方的四棱锥。
    PrismFlags peakFlags;
    peakFlags.bottomRing = false;
    peakFlags.topRing = false;
    const double topZ = crossarmZ + g.hc;
    const int peakPanels = panelsFor(groundWireHeight, std::max(1.5, 0.6 * g.panel), 1);
    for (double side : {-1.0, 1.0}) {
        const Vec3 apex(0.0, side * armCenterY, topZ + groundWireHeight);
        builder.prism({Vec3(-bx, side * yi, topZ), Vec3(bx, side * yi, topZ), Vec3(bx, side * yo, topZ), Vec3(-bx, side * yo, topZ)},
                      {apex, apex, apex, apex},
                      peakPanels,
                      peakFlags);
        attachments->groundWireNodes.push_back(builder.towerNode(apex));
    }
    attachments->topZ = std::max(attachments->topZ, topZ + groundWireHeight);

    if (cantilever) {
        attachments->phases.push_back(makeHang(builder, -crossarmHalfLength, crossarmZ, g.tipHalfX));
    }
    attachments->phases.push_back(makeHang(builder, 0.0, crossarmZ, bx));
    if (cantilever) {
        attachments->phases.push_back(makeHang(builder, crossarmHalfLength, crossarmZ, g.tipHalfX));
    }
}

// 塔身侧面悬挑横担：根部截面落在塔身侧面 y=±b(z) 的两层节点上，端部收小。
// apexTip=true 时端部收成一点（地线横担）。
void buildCantileverCrossarm(TransmissionLineBuilder& builder,
                             const TowerGeometry& g,
                             double side,
                             double bottomZ,
                             double rootHalfBottom,
                             double rootHalfTop,
                             double length,
                             bool apexTip) {
    const std::array<Vec3, 4> root = {Vec3(-rootHalfBottom, side * rootHalfBottom, bottomZ),
                                      Vec3(rootHalfBottom, side * rootHalfBottom, bottomZ),
                                      Vec3(rootHalfTop, side * rootHalfTop, bottomZ + g.hc),
                                      Vec3(-rootHalfTop, side * rootHalfTop, bottomZ + g.hc)};
    std::array<Vec3, 4> tip;
    if (apexTip) {
        const Vec3 apex(0.0, side * length, bottomZ + 0.5 * g.hc);
        tip = {apex, apex, apex, apex};
    } else {
        tip = {Vec3(-g.tipHalfX, side * length, bottomZ),
               Vec3(g.tipHalfX, side * length, bottomZ),
               Vec3(g.tipHalfX, side * length, bottomZ + g.tipDepth),
               Vec3(-g.tipHalfX, side * length, bottomZ + g.tipDepth)};
    }
    PrismFlags flags;
    flags.bottomRing = false; // 根部截面即塔身侧面节间，由塔身生成
    flags.topRing = !apexTip;
    builder.prism(root, tip, panelsFor(length - rootHalfBottom, g.crossarmPanel, 2), flags);
}

// 塔身：按关键标高分段的正方形截面格构柱，半宽为分段线性函数。
void buildBody(TransmissionLineBuilder& builder,
               const TowerGeometry& g,
               const std::vector<double>& levels,
               const std::function<double(double)>& halfWidth,
               bool closeTop) {
    for (std::size_t idx = 1; idx < levels.size(); ++idx) {
        const double z0 = levels[idx - 1];
        const double z1 = levels[idx];
        PrismFlags flags;
        flags.bottomRing = idx > 1;
        flags.topRing = idx + 1 < levels.size() || closeTop;
        builder.prism(squareSection(halfWidth(z0), z0),
                      squareSection(halfWidth(z1), z1),
                      panelsFor(z1 - z0, g.panel, idx == 1 ? 2 : 1),
                      flags);
    }
}

TowerAttachments buildTower(TransmissionLineBuilder& builder, const TransmissionTowerTemplateOptions& o) {
    TowerAttachments attachments;
    TowerGeometry g;
    g.b0 = 0.5 * o.baseWidth;
    g.bw = 0.5 * o.waistWidth;
    g.hc = o.crossarmDepth;
    g.tipDepth = std::max(0.3, 0.5 * o.crossarmDepth);
    g.tipHalfX = std::max(0.25, 0.5 * g.bw);
    g.panel = o.panelHeight;
    g.crossarmPanel = std::max(1.0, o.crossarmDepth);

    if (o.towerType == QStringLiteral("drum")) {
        const double z1 = o.nominalHeight;
        const double dv = o.headHeight;
        const double z2 = z1 + dv;
        const double z3 = z2 + dv;
        const double zg = z3 + g.hc + o.groundWireHeight;
        const double top = zg + g.hc;
        const double bTop = 0.75 * g.bw;
        auto halfWidth = [&](double z) {
            if (z <= z1) {
                return g.b0 * (1.0 - z / z1) + g.bw * (z / z1);
            }
            const double t = (z - z1) / (top - z1);
            return g.bw * (1.0 - t) + bTop * t;
        };
        buildBody(builder, g, {0.0, z1, z1 + g.hc, z2, z2 + g.hc, z3, z3 + g.hc, zg, top}, halfWidth, true);

        const std::array<double, 3> armZ = {z1, z2, z3};
        const std::array<double, 3> armLength = {0.85 * o.crossarmLength, o.crossarmLength, 0.75 * o.crossarmLength};
        for (double side : {-1.0, 1.0}) {
            for (std::size_t level = 0; level < armZ.size(); ++level) {
                const double zb = armZ[level];
                const double rootBottom = halfWidth(zb);
                const double rootTop = halfWidth(zb + g.hc);
                const double length = std::max(armLength[level], rootBottom + 1.5);
                buildCantileverCrossarm(builder, g, side, zb, rootBottom, rootTop, length, false);
                attachments.phases.push_back(makeHang(builder, side * length, zb, g.tipHalfX));
            }
            const double groundLength = std::max(0.85 * o.crossarmLength, halfWidth(zg) + 1.5);
            buildCantileverCrossarm(builder, g, side, zg, halfWidth(zg), halfWidth(top), groundLength, true);
            attachments.groundWireNodes.push_back(builder.towerNode(Vec3(0.0, side * groundLength, zg + 0.5 * g.hc)));
        }
        attachments.topZ = top;
    } else if (o.towerType == QStringLiteral("cat_head")) {
        const double zLower = o.nominalHeight;
        const double waistZ = zLower + g.hc;
        const double crossarmZ = waistZ + o.headHeight;
        auto halfWidth = [&](double z) {
            return g.b0 * (1.0 - z / waistZ) + g.bw * (z / waistZ);
        };
        buildBody(builder, g, {0.0, zLower, waistZ}, halfWidth, false);
        const double lowerLength = std::max(o.crossarmLength, g.bw + 1.5);
        const double armCenterY = std::max(0.5 * lowerLength, 0.5 * g.bw + 0.8);
        // 先建两侧下横担（边相），再建塔头（中相），挂点顺序：-y 边相、中相、+y 边相。
        PhaseHang lowerMinus;
        PhaseHang lowerPlus;
        for (double side : {-1.0, 1.0}) {
            buildCantileverCrossarm(builder, g, side, zLower, halfWidth(zLower), halfWidth(waistZ), lowerLength, false);
            (side < 0.0 ? lowerMinus : lowerPlus) = makeHang(builder, side * lowerLength, zLower, g.tipHalfX);
        }
        TowerAttachments head;
        buildCupHead(builder, g, waistZ, crossarmZ, armCenterY, 0.0, o.groundWireHeight, &head);
        attachments.phases.push_back(lowerMinus);
        attachments.phases.insert(attachments.phases.end(), head.phases.begin(), head.phases.end());
        attachments.phases.push_back(lowerPlus);
        attachments.groundWireNodes = head.groundWireNodes;
        attachments.topZ = head.topZ;
    } else {
        const double crossarmZ = o.nominalHeight;
        const double waistZ = crossarmZ - o.headHeight;
        auto halfWidth = [&](double z) {
            return g.b0 * (1.0 - z / waistZ) + g.bw * (z / waistZ);
        };
        buildBody(builder, g, {0.0, waistZ}, halfWidth, false);
        const double armHalf = 0.5 * g.bw;
        const double crossarmHalfLength = std::max(o.crossarmLength, g.bw + 2.0);
        const double armCenterY = std::clamp(0.5 * crossarmHalfLength, armHalf + 0.5, crossarmHalfLength - armHalf - 1.0);
        buildCupHead(builder, g, waistZ, crossarmZ, armCenterY, crossarmHalfLength, o.groundWireHeight, &attachments);
    }

    for (const Vec3& corner : squareSection(g.b0, 0.0)) {
        attachments.baseNodes.push_back(builder.towerNode(corner));
    }
    return attachments;
}

struct CableMaterial {
    double elasticModulus = 0.0;
    double area = 0.0;
    double density = 0.0;
};

double cableWeightPerLength(const CableMaterial& material) {
    return std::max(0.0, material.density) * std::max(0.0, material.area) * kGravity;
}

// 悬链线参数 a = H/w：水平档距 L、档中弧垂 f 满足 a(cosh(L/2a) - 1) = f。
// 弧垂随 a 单调递减；抛物线近似 a = L²/(8f) 给出的弧垂略大于 f，故根在其右侧，二分求解。
double catenaryParameterForSag(double span, double sag) {
    auto sagOf = [span](double a) { return a * (std::cosh(0.5 * span / a) - 1.0); };
    double low = span * span / (8.0 * sag);
    double high = 2.0 * low;
    for (int guard = 0; guard < 60 && sagOf(high) > sag; ++guard) {
        high *= 2.0;
    }
    for (int iteration = 0; iteration < 200 && high - low > 1.0e-12 * high; ++iteration) {
        const double mid = 0.5 * (low + high);
        (sagOf(mid) > sag ? low : high) = mid;
    }
    return 0.5 * (low + high);
}

// 水平张力：显式给定则直接使用；否则按标准档距（等高）悬链线弧垂 f 反算 H = w·a。
double horizontalTension(double explicitTension, double weightPerLength, double spanLength, double sag) {
    if (explicitTension > 0.0 && std::isfinite(explicitTension)) {
        return explicitTension;
    }
    if (weightPerLength > 0.0 && sag > kMinPositive) {
        return weightPerLength * catenaryParameterForSag(spanLength, sag);
    }
    return kFallbackCableTension;
}

// 离散悬链线（集中自重下的索多边形）：节点沿 A→B 水平等距，水平张力 H 恒定，
// 内节点 k 的竖向平衡 H(s_k - s_{k-1}) = W_k 递推各段斜率，再由 Σs·Δx = 高差 定首段斜率。
// 节点荷载 W_k 取相邻两段自重各半，段自重按 GuiModel 自重同样的口径（type1 用原长 L/(1+N/EA)，
// type0 用当前长度），因此生成的索在刚性支点下初始即精确平衡。
struct CatenaryChain {
    std::vector<Vec3> points;        // 含两端
    double startSlope = 0.0;         // 首段 dz/dx（沿 A→B 水平方向）
    double endSlope = 0.0;           // 末段 dz/dx
    double startSegmentWeight = 0.0; // 首段整段自重（端点分得一半）
    double endSegmentWeight = 0.0;
    Vec3 horizontalDirection = Vec3(1.0, 0.0, 0.0);
};

CatenaryChain discreteCatenary(const Vec3& a,
                               const Vec3& b,
                               int segments,
                               double tension,
                               const CableMaterial& material,
                               bool restLengthWeight) {
    CatenaryChain chain;
    const int n = std::max(1, segments);
    const Vec3 horizontal(b.x() - a.x(), b.y() - a.y(), 0.0);
    const double span = horizontal.norm();
    const double rise = b.z() - a.z();
    if (span > kMinPositive) {
        chain.horizontalDirection = horizontal / span;
    }
    const double dx = span / static_cast<double>(n);
    const double weightPerLength = cableWeightPerLength(material);
    const double stiffness = material.elasticModulus * material.area;
    std::vector<double> slopes(static_cast<std::size_t>(n), span > kMinPositive ? rise / span : 0.0);
    std::vector<double> weights(static_cast<std::size_t>(n), 0.0);
    auto updateWeights = [&]() {
        for (int k = 0; k < n; ++k) {
            const double stretch = std::sqrt(1.0 + slopes[static_cast<std::size_t>(k)] * slopes[static_cast<std::size_t>(k)]);
            const double length = dx * stretch;
            const double force = tension * stretch;
            const double weightLength = restLengthWeight && stiffness > 0.0 ? length / (1.0 + force / stiffness) : length;
            weights[static_cast<std::size_t>(k)] = weightPerLength * weightLength;
        }
    };
    if (span > kMinPositive && tension > kMinPositive && weightPerLength > 0.0) {
        std::vector<double> offsets(static_cast<std::size_t>(n), 0.0);
        for (int pass = 0; pass < 20; ++pass) {
            updateWeights();
            double offsetSum = 0.0;
            for (int k = 1; k < n; ++k) {
                offsets[static_cast<std::size_t>(k)] =
                    offsets[static_cast<std::size_t>(k - 1)]
                    + 0.5 * (weights[static_cast<std::size_t>(k - 1)] + weights[static_cast<std::size_t>(k)]) / tension;
                offsetSum += offsets[static_cast<std::size_t>(k)];
            }
            const double first = (rise / dx - offsetSum) / static_cast<double>(n);
            double change = 0.0;
            for (int k = 0; k < n; ++k) {
                const double slope = first + offsets[static_cast<std::size_t>(k)];
                change = std::max(change, std::abs(slope - slopes[static_cast<std::size_t>(k)]));
                slopes[static_cast<std::size_t>(k)] = slope;
            }
            if (change < 1.0e-13) {
                break;
            }
        }
    }
    updateWeights();

    chain.points.reserve(static_cast<std::size_t>(n + 1));
    chain.points.push_back(a);
    double z = a.z();
    for (int k = 1; k < n; ++k) {
        z += slopes[static_cast<std::size_t>(k - 1)] * dx;
        Vec3 p = a + horizontal * (static_cast<double>(k) / static_cast<double>(n));
        p.z() = z;
        chain.points.push_back(p);
    }
    chain.points.push_back(b);
    chain.startSlope = slopes.front();
    chain.endSlope = slopes.back();
    chain.startSegmentWeight = weights.front();
    chain.endSegmentWeight = weights.back();
    return chain;
}

} // namespace

QString normalizedTransmissionTowerType(const QString& value) {
    const QString type = value.trimmed().toLower();
    if (type == QStringLiteral("drum") || type == QStringLiteral("double_circuit") || type == QStringLiteral("double-circuit")
        || type == QStringLiteral("doublecircuit") || type.contains(QStringLiteral("鼓")) || type.contains(QStringLiteral("双回"))) {
        return QStringLiteral("drum");
    }
    if (type == QStringLiteral("cat_head") || type == QStringLiteral("cathead") || type == QStringLiteral("cat-head")
        || type == QStringLiteral("cat") || type.contains(QStringLiteral("猫"))) {
        return QStringLiteral("cat_head");
    }
    return QStringLiteral("cup");
}

TransmissionTowerTemplateOptions transmissionTowerTypeDefaults(const QString& towerType) {
    TransmissionTowerTemplateOptions options;
    options.towerType = normalizedTransmissionTowerType(towerType);
    if (options.towerType == QStringLiteral("drum")) {
        options.nominalHeight = 30.0;
        options.baseWidth = 9.0;
        options.waistWidth = 2.2;
        options.crossarmLength = 7.0;
        options.headHeight = 6.5;
        options.crossarmDepth = 1.8;
        options.groundWireHeight = 4.5;
        options.insulatorLength = 3.0;
    } else if (options.towerType == QStringLiteral("cat_head")) {
        options.nominalHeight = 30.0;
        options.baseWidth = 8.0;
        options.waistWidth = 2.4;
        options.crossarmLength = 7.5;
        options.headHeight = 9.0;
        options.crossarmDepth = 2.0;
        options.groundWireHeight = 4.0;
        options.insulatorLength = 3.5;
    } else {
        options.nominalHeight = 30.0;
        options.baseWidth = 8.0;
        options.waistWidth = 2.4;
        options.crossarmLength = 11.0;
        options.headHeight = 10.0;
        options.crossarmDepth = 2.0;
        options.groundWireHeight = 5.0;
        options.insulatorLength = 4.0;
    }
    return options;
}

TransmissionTowerTemplateOptions transmissionTowerTemplateOptionsFromJson(const QJsonObject& p) {
    const QString type = normalizedTransmissionTowerType(
        jsonString(p, QStringLiteral("towerType"), QStringLiteral("cup"), {QStringLiteral("type"), QStringLiteral("towerShape")}));
    TransmissionTowerTemplateOptions o = transmissionTowerTypeDefaults(type);
    o.name = jsonString(p, QStringLiteral("name"), o.name).trimmed();
    if (o.name.isEmpty()) {
        o.name = QStringLiteral("Transmission Line");
    }
    o.towerCount = jsonInt(p, QStringLiteral("towerCount"), o.towerCount, {QStringLiteral("towers"), QStringLiteral("count")});
    o.spanLength = jsonDouble(p, QStringLiteral("spanLength"), o.spanLength, {QStringLiteral("span"), QStringLiteral("spacing")});
    o.elevationStep = jsonDouble(p, QStringLiteral("elevationStep"), o.elevationStep, {QStringLiteral("heightDifference")});
    o.nominalHeight = jsonDouble(p, QStringLiteral("nominalHeight"), o.nominalHeight, {QStringLiteral("height"), QStringLiteral("callHeight")});
    o.baseWidth = jsonDouble(p, QStringLiteral("baseWidth"), o.baseWidth, {QStringLiteral("rootOpening")});
    o.waistWidth = jsonDouble(p, QStringLiteral("waistWidth"), o.waistWidth, {QStringLiteral("topWidth")});
    o.panelHeight = jsonDouble(p, QStringLiteral("panelHeight"), o.panelHeight, {QStringLiteral("panelLength")});
    o.bracing = jsonString(p, QStringLiteral("bracing"), o.bracing, {QStringLiteral("bracingPattern")}).trimmed().toLower();
    o.crossarmLength = jsonDouble(p, QStringLiteral("crossarmLength"), o.crossarmLength, {QStringLiteral("armLength")});
    o.headHeight = jsonDouble(p, QStringLiteral("headHeight"), o.headHeight, {QStringLiteral("phaseSpacing"), QStringLiteral("armHeight")});
    o.crossarmDepth = jsonDouble(p, QStringLiteral("crossarmDepth"), o.crossarmDepth);
    o.groundWireHeight = jsonDouble(p, QStringLiteral("groundWireHeight"), o.groundWireHeight, {QStringLiteral("peakHeight")});
    o.insulatorLength = jsonDouble(p, QStringLiteral("insulatorLength"), o.insulatorLength);
    o.insulatorElasticModulus = jsonDouble(p, QStringLiteral("insulatorE"), o.insulatorElasticModulus);
    o.insulatorArea = jsonDouble(p, QStringLiteral("insulatorA"), o.insulatorArea);
    o.insulatorDensity = jsonDouble(p, QStringLiteral("insulatorDensity"), o.insulatorDensity);
    o.includeConductors = jsonBool(p, QStringLiteral("includeConductors"), o.includeConductors, {QStringLiteral("conductors")});
    o.includeGroundWires = jsonBool(p, QStringLiteral("includeGroundWires"), o.includeGroundWires, {QStringLiteral("groundWires")});
    o.cableSegmentLength = jsonDouble(p, QStringLiteral("cableSegmentLength"), o.cableSegmentLength,
                                      {QStringLiteral("segmentLength"), QStringLiteral("cableElementLength")});
    o.cableSegments = jsonInt(p, QStringLiteral("cableSegments"), o.cableSegments, {QStringLiteral("segmentsPerSpan")});
    o.cableAnalysisType = jsonInt(p, QStringLiteral("cableAnalysisType"), o.cableAnalysisType, {QStringLiteral("analysisType")}) == 1 ? 1 : 0;
    o.conductorSag = jsonDouble(p, QStringLiteral("conductorSag"), o.conductorSag, {QStringLiteral("sag")});
    o.conductorTension = jsonDouble(p, QStringLiteral("conductorTension"), o.conductorTension);
    o.conductorElasticModulus = jsonDouble(p, QStringLiteral("conductorE"), o.conductorElasticModulus);
    o.conductorArea = jsonDouble(p, QStringLiteral("conductorA"), o.conductorArea);
    o.conductorDensity = jsonDouble(p, QStringLiteral("conductorDensity"), o.conductorDensity);
    o.groundWireSag = jsonDouble(p, QStringLiteral("groundWireSag"), o.groundWireSag);
    o.groundWireTension = jsonDouble(p, QStringLiteral("groundWireTension"), o.groundWireTension);
    o.groundWireElasticModulus = jsonDouble(p, QStringLiteral("groundWireE"), o.groundWireElasticModulus);
    o.groundWireArea = jsonDouble(p, QStringLiteral("groundWireA"), o.groundWireArea);
    o.groundWireDensity = jsonDouble(p, QStringLiteral("groundWireDensity"), o.groundWireDensity);
    o.legElasticModulus = jsonDouble(p, QStringLiteral("legE"), o.legElasticModulus, {QStringLiteral("E")});
    o.legArea = jsonDouble(p, QStringLiteral("legA"), o.legArea);
    o.legInertiaY = jsonDouble(p, QStringLiteral("legIy"), o.legInertiaY);
    o.legInertiaZ = jsonDouble(p, QStringLiteral("legIz"), o.legInertiaZ);
    o.legTorsionConstant = jsonDouble(p, QStringLiteral("legJ"), o.legTorsionConstant);
    o.legDensity = jsonDouble(p, QStringLiteral("legDensity"), o.legDensity, {QStringLiteral("density")});
    o.legSectionLibraryKind = jsonString(p, QStringLiteral("legSectionLibraryKind"), QString()).trimmed().toLower();
    o.legSectionName = jsonString(p, QStringLiteral("legSectionName"), QString()).trimmed();
    o.legSectionParameters = p.value(QStringLiteral("legSectionParameters")).toObject();
    o.braceElasticModulus = jsonDouble(p, QStringLiteral("braceE"), o.braceElasticModulus, {QStringLiteral("E")});
    o.braceArea = jsonDouble(p, QStringLiteral("braceA"), o.braceArea);
    o.braceInertiaY = jsonDouble(p, QStringLiteral("braceIy"), o.braceInertiaY);
    o.braceInertiaZ = jsonDouble(p, QStringLiteral("braceIz"), o.braceInertiaZ);
    o.braceTorsionConstant = jsonDouble(p, QStringLiteral("braceJ"), o.braceTorsionConstant);
    o.braceDensity = jsonDouble(p, QStringLiteral("braceDensity"), o.braceDensity, {QStringLiteral("density")});
    o.braceSectionLibraryKind = jsonString(p, QStringLiteral("braceSectionLibraryKind"), QString()).trimmed().toLower();
    o.braceSectionName = jsonString(p, QStringLiteral("braceSectionName"), QString()).trimmed();
    o.braceSectionParameters = p.value(QStringLiteral("braceSectionParameters")).toObject();
    o.supportMode = jsonString(p, QStringLiteral("supportMode"), o.supportMode).trimmed().toLower();
    return o;
}

TransmissionTowerTemplateResult createTransmissionLine(gt::model::GuiModel& model,
                                                       const TransmissionTowerTemplateOptions& inputOptions) {
    TransmissionTowerTemplateOptions o = inputOptions;
    o.towerType = normalizedTransmissionTowerType(o.towerType);
    const TransmissionTowerTemplateOptions typeDefaults = transmissionTowerTypeDefaults(o.towerType);
    o.name = o.name.trimmed().isEmpty() ? QStringLiteral("Transmission Line") : o.name.trimmed();
    o.towerCount = std::clamp(o.towerCount, 1, 30);
    o.spanLength = std::max(positiveOr(o.spanLength, 300.0), 10.0);
    o.elevationStep = finiteOr(o.elevationStep, 0.0);
    o.nominalHeight = std::max(positiveOr(o.nominalHeight, typeDefaults.nominalHeight), 6.0);
    o.baseWidth = std::max(positiveOr(o.baseWidth, typeDefaults.baseWidth), 0.6);
    o.waistWidth = std::clamp(positiveOr(o.waistWidth, typeDefaults.waistWidth), 0.4, o.baseWidth);
    o.panelHeight = std::clamp(positiveOr(o.panelHeight, 3.0), 0.5, 20.0);
    o.bracing = o.bracing.trimmed().toLower() == QStringLiteral("single") ? QStringLiteral("single") : QStringLiteral("x");
    o.crossarmLength = positiveOr(o.crossarmLength, typeDefaults.crossarmLength);
    o.crossarmDepth = std::max(positiveOr(o.crossarmDepth, typeDefaults.crossarmDepth), 0.3);
    o.headHeight = positiveOr(o.headHeight, typeDefaults.headHeight);
    if (o.towerType == QStringLiteral("drum")) {
        o.headHeight = std::max(o.headHeight, o.crossarmDepth + 1.0); // 层间距需容纳横担高度
    } else if (o.towerType == QStringLiteral("cup")) {
        o.headHeight = std::clamp(o.headHeight, 1.0, 0.8 * o.nominalHeight); // 腰部须高于地面
    } else {
        o.headHeight = std::max(o.headHeight, 1.0);
    }
    o.groundWireHeight = std::max(positiveOr(o.groundWireHeight, typeDefaults.groundWireHeight), 0.5);
    o.insulatorLength = std::max(positiveOr(o.insulatorLength, typeDefaults.insulatorLength), 0.2);
    o.insulatorElasticModulus = positiveOr(o.insulatorElasticModulus, 4.5e10);
    o.insulatorArea = positiveOr(o.insulatorArea, 4.0e-4);
    o.insulatorDensity = std::max(0.0, finiteOr(o.insulatorDensity, 2100.0));
    o.cableSegmentLength = std::clamp(positiveOr(o.cableSegmentLength, 5.0), 0.2, 100.0);
    o.cableSegments = o.cableSegments > 0 ? std::clamp(o.cableSegments, 2, 1000) : 0;
    o.cableAnalysisType = o.cableAnalysisType == 1 ? 1 : 0;
    o.conductorSag = std::clamp(positiveOr(o.conductorSag, 0.03 * o.spanLength), 0.001 * o.spanLength, 0.25 * o.spanLength);
    o.groundWireSag = std::clamp(positiveOr(o.groundWireSag, 0.025 * o.spanLength), 0.001 * o.spanLength, 0.25 * o.spanLength);
    o.conductorElasticModulus = positiveOr(o.conductorElasticModulus, 6.5e10);
    o.conductorArea = positiveOr(o.conductorArea, 4.2524e-4);
    o.conductorDensity = std::max(0.0, finiteOr(o.conductorDensity, 3172.0));
    o.groundWireElasticModulus = positiveOr(o.groundWireElasticModulus, 1.47e11);
    o.groundWireArea = positiveOr(o.groundWireArea, 7.939e-5);
    o.groundWireDensity = std::max(0.0, finiteOr(o.groundWireDensity, 6670.0));
    o.legElasticModulus = positiveOr(o.legElasticModulus, 2.06e11);
    o.legArea = std::max(o.legArea, kMinPositive);
    o.legInertiaY = std::max(o.legInertiaY, kMinPositive);
    o.legInertiaZ = std::max(o.legInertiaZ, kMinPositive);
    o.legTorsionConstant = std::max(o.legTorsionConstant, kMinPositive);
    o.legDensity = std::max(0.0, finiteOr(o.legDensity, 7850.0));
    o.braceElasticModulus = positiveOr(o.braceElasticModulus, 2.06e11);
    o.braceArea = std::max(o.braceArea, kMinPositive);
    o.braceInertiaY = std::max(o.braceInertiaY, kMinPositive);
    o.braceInertiaZ = std::max(o.braceInertiaZ, kMinPositive);
    o.braceTorsionConstant = std::max(o.braceTorsionConstant, kMinPositive);
    o.braceDensity = std::max(0.0, finiteOr(o.braceDensity, 7850.0));
    if (o.supportMode != QStringLiteral("fixed") && o.supportMode != QStringLiteral("none")) {
        o.supportMode = QStringLiteral("pinned");
    }

    TransmissionTowerTemplateResult result;
    const double towerScale = (o.nominalHeight + 3.0 * o.headHeight) / o.panelHeight + 4.0 * o.crossarmLength / o.crossarmDepth;
    const double estimatedNodes = o.towerCount * 12.0 * towerScale
                                  + (o.towerCount - 1) * 8.0 * segmentsForSpan(o, o.spanLength);
    if (!(estimatedNodes > 0.0) || estimatedNodes > 120000.0) {
        result.message = QStringLiteral("Template node count is out of supported range.");
        return result;
    }

    TransmissionLineBuilder builder(model, o, result);
    std::vector<TowerAttachments> towers;
    double conductorTension = 0.0;
    double groundWireTension = 0.0;
    {
        auto bulkMutation = model.beginBulkMutation();

        towers.reserve(static_cast<std::size_t>(o.towerCount));
        for (int i = 0; i < o.towerCount; ++i) {
            builder.beginTower(i, Vec3(i * o.spanLength, 0.0, i * o.elevationStep));
            towers.push_back(buildTower(builder, o));
        }

        if (o.supportMode != QStringLiteral("none")) {
            const bool fixRotations = o.supportMode == QStringLiteral("fixed");
            for (int i = 0; i < o.towerCount; ++i) {
                int leg = 0;
                for (int subnodeId : towers[static_cast<std::size_t>(i)].baseNodes) {
                    const int constraintId = model.addSupportConstraint(
                        QStringLiteral("%1 T%2 Support %3").arg(o.name).arg(i + 1).arg(++leg),
                        subnodeId,
                        {true, true, true},
                        QVector3D(0.0f, 0.0f, 0.0f),
                        {fixRotations, fixRotations, fixRotations});
                    if (constraintId > 0) {
                        result.supportConstraintIds.push_back(constraintId);
                    }
                }
            }
        }

        const bool hasSpans = o.towerCount >= 2;
        const bool restLengthWeight = o.cableAnalysisType == 1;
        const CableMaterial conductor{o.conductorElasticModulus, o.conductorArea, o.conductorDensity};
        const CableMaterial groundWire{o.groundWireElasticModulus, o.groundWireArea, o.groundWireDensity};
        conductorTension = horizontalTension(o.conductorTension, cableWeightPerLength(conductor), o.spanLength, o.conductorSag);
        groundWireTension = horizontalTension(o.groundWireTension, cableWeightPerLength(groundWire), o.spanLength, o.groundWireSag);
        auto towerOrigin = [&o](std::size_t i) {
            return Vec3(static_cast<double>(i) * o.spanLength, 0.0, static_cast<double>(i) * o.elevationStep);
        };
        auto chainBetween = [&](const Vec3& a, const Vec3& b, double tension, const CableMaterial& material) {
            return discreteCatenary(a, b, segmentsForSpan(o, (b - a).norm()), tension, material, restLengthWeight);
        };

        if (hasSpans && o.includeConductors) {
            const std::size_t phaseCount = towers.front().phases.size();
            const std::size_t spanCount = towers.size() - 1;
            const double H = conductorTension;
            // 绝缘子串自重（按长度近似原长）的一半集中到导线挂点。
            auto insulatorHalfWeight = [&o](double length) {
                return 0.5 * std::max(0.0, o.insulatorDensity) * o.insulatorArea * kGravity * length;
            };

            // 挂点：中间塔为 V 型悬垂串下端（固定）；首末塔为耐张串端点，串方向迭代对齐
            // “导线端部拉力 + 挂点自重” 的合力，使耐张串与导线在挂点处精确平衡。
            std::vector<std::vector<Vec3>> attachPoint(towers.size(), std::vector<Vec3>(phaseCount, Vec3::Zero()));
            std::vector<std::vector<Vec3>> nearPoint(towers.size(), std::vector<Vec3>(phaseCount, Vec3::Zero()));
            for (std::size_t i = 0; i < towers.size(); ++i) {
                const bool terminal = i == 0 || i + 1 == towers.size();
                const double direction = i == 0 ? 1.0 : -1.0;
                for (std::size_t phase = 0; phase < phaseCount; ++phase) {
                    const PhaseHang& hang = towers[i].phases[phase];
                    if (terminal) {
                        nearPoint[i][phase] = towerOrigin(i) + hang.center + Vec3(direction * hang.halfWidth, 0.0, 0.0);
                        attachPoint[i][phase] = nearPoint[i][phase] + Vec3(direction * o.insulatorLength, 0.0, 0.0);
                    } else {
                        attachPoint[i][phase] = towerOrigin(i) + hang.center - Vec3(0.0, 0.0, o.insulatorLength);
                    }
                }
            }
            std::vector<std::vector<CatenaryChain>> chains(phaseCount, std::vector<CatenaryChain>(spanCount));
            std::vector<std::vector<double>> deadEndForce(towers.size(), std::vector<double>(phaseCount, 0.0));
            auto solveSpans = [&]() {
                for (std::size_t phase = 0; phase < phaseCount; ++phase) {
                    for (std::size_t i = 0; i < spanCount; ++i) {
                        chains[phase][i] = chainBetween(attachPoint[i][phase], attachPoint[i + 1][phase], H, conductor);
                    }
                }
            };
            // 耐张串所受拉力 N·d：首塔 = H·e + (H·s₀ - W)·z；末塔 = -H·e - (H·sₙ + W)·z（d 由近塔节点指向挂点）。
            auto deadEndPull = [&](std::size_t i, std::size_t phase) {
                const bool first = i == 0;
                const CatenaryChain& chain = first ? chains[phase].front() : chains[phase].back();
                const Vec3 up(0.0, 0.0, 1.0);
                if (first) {
                    const double weight = 0.5 * chain.startSegmentWeight + insulatorHalfWeight(o.insulatorLength);
                    return Vec3(H * chain.horizontalDirection + (H * chain.startSlope - weight) * up);
                }
                const double weight = 0.5 * chain.endSegmentWeight + insulatorHalfWeight(o.insulatorLength);
                return Vec3(-H * chain.horizontalDirection - (H * chain.endSlope + weight) * up);
            };
            for (int pass = 0; pass < 8; ++pass) {
                solveSpans();
                for (std::size_t i : {std::size_t{0}, towers.size() - 1}) {
                    for (std::size_t phase = 0; phase < phaseCount; ++phase) {
                        const Vec3 pull = deadEndPull(i, phase);
                        attachPoint[i][phase] = nearPoint[i][phase] + o.insulatorLength * pull.normalized();
                    }
                }
            }
            solveSpans();

            std::vector<std::vector<int>> attach(towers.size(), std::vector<int>(phaseCount, 0));
            for (std::size_t i = 0; i < towers.size(); ++i) {
                builder.beginTower(static_cast<int>(i), towerOrigin(i));
                const bool first = i == 0;
                const bool last = i + 1 == towers.size();
                for (std::size_t phase = 0; phase < phaseCount; ++phase) {
                    const PhaseHang& hang = towers[i].phases[phase];
                    const int conductorNode = builder.towerNode(attachPoint[i][phase] - towerOrigin(i));
                    attach[i][phase] = conductorNode;
                    if (first || last) {
                        builder.insulator(first ? hang.plusNode : hang.minusNode, conductorNode, static_cast<int>(phase), 1,
                                          deadEndPull(i, phase).norm());
                        continue;
                    }
                    // V 串：两肢合力承担左右两档在挂点处的竖向拉力 + 挂点集中自重（水平张力两侧相等、自动抵消）。
                    const CatenaryChain& left = chains[phase][i - 1];
                    const CatenaryChain& right = chains[phase][i];
                    const double legLength = std::hypot(hang.halfWidth, o.insulatorLength);
                    const double downward = H * left.endSlope - H * right.startSlope
                                            + 0.5 * (left.endSegmentWeight + right.startSegmentWeight)
                                            + 2.0 * insulatorHalfWeight(legLength);
                    const double legForce = std::max(0.5 * downward * legLength / o.insulatorLength, 1.0e-3 * H);
                    builder.insulator(hang.minusNode, conductorNode, static_cast<int>(phase), 1, legForce);
                    builder.insulator(hang.plusNode, conductorNode, static_cast<int>(phase), 2, legForce);
                }
            }
            for (std::size_t phase = 0; phase < phaseCount; ++phase) {
                for (std::size_t i = 0; i < spanCount; ++i) {
                    builder.cableSpan(attach[i][phase], attach[i + 1][phase], chains[phase][i].points, H,
                                      o.conductorElasticModulus, o.conductorArea, o.conductorDensity,
                                      QStringLiteral("Conductor P%1 Span%2").arg(phase + 1).arg(i + 1),
                                      &result.conductorElementIds);
                }
            }
        }

        if (hasSpans && o.includeGroundWires) {
            const std::size_t wireCount = towers.front().groundWireNodes.size();
            for (std::size_t wire = 0; wire < wireCount; ++wire) {
                for (std::size_t i = 0; i + 1 < towers.size(); ++i) {
                    const int a = towers[i].groundWireNodes[wire];
                    const int b = towers[i + 1].groundWireNodes[wire];
                    const CatenaryChain chain = chainBetween(builder.position(a), builder.position(b), groundWireTension, groundWire);
                    builder.cableSpan(a, b, chain.points, groundWireTension,
                                      o.groundWireElasticModulus, o.groundWireArea, o.groundWireDensity,
                                      QStringLiteral("Ground Wire G%1 Span%2").arg(wire + 1).arg(i + 1),
                                      &result.groundWireElementIds);
                }
            }
        }
    }

    // 分组需在批量修改结束（分组规范化完成）之后写入。
    const std::vector<std::vector<int>>& towerBeams = builder.towerBeamIds();
    TemplateMemberGroups beamGroups(QStringLiteral("beams"));
    for (std::size_t i = 0; i < towerBeams.size() && static_cast<int>(i) < o.towerCount; ++i) {
        beamGroups.add(QCoreApplication::translate("CGCS", "铁塔%1").arg(i + 1), towerBeams[i]);
    }
    TemplateMemberGroups elementGroups(QStringLiteral("elements"));
    elementGroups.add(QStringLiteral("导线"), result.conductorElementIds);
    elementGroups.add(QStringLiteral("地线"), result.groundWireElementIds);
    elementGroups.add(QStringLiteral("绝缘子串"), result.insulatorElementIds);
    QJsonArray groupSummary;
    beamGroups.apply(model, &groupSummary);
    elementGroups.apply(model, &groupSummary);

    const int beamCount = static_cast<int>(result.legBeamElementIds.size() + result.braceBeamElementIds.size());
    const bool cablesExpected = o.towerCount >= 2 && o.includeConductors;
    result.ok = builder.errors().isEmpty()
                && beamCount > 0
                && (!cablesExpected || !result.conductorElementIds.empty());
    result.message = result.ok
                         ? QStringLiteral("Transmission line template created.")
                         : (builder.errors().isEmpty() ? QStringLiteral("No valid transmission tower members were created.")
                                                       : builder.errors().front());

    double towerHeight = 0.0;
    for (const TowerAttachments& tower : towers) {
        towerHeight = std::max(towerHeight, tower.topZ);
    }
    const int phaseCount = towers.empty() ? 0 : static_cast<int>(towers.front().phases.size());
    const int groundWireCount = towers.empty() ? 0 : static_cast<int>(towers.front().groundWireNodes.size());
    QJsonObject& data = result.data;
    data.insert(QStringLiteral("template"), QStringLiteral("transmission_line"));
    data.insert(QStringLiteral("groups"), groupSummary);
    data.insert(QStringLiteral("name"), o.name);
    data.insert(QStringLiteral("towerType"), o.towerType);
    data.insert(QStringLiteral("towerCount"), o.towerCount);
    data.insert(QStringLiteral("spanLength"), o.spanLength);
    data.insert(QStringLiteral("elevationStep"), o.elevationStep);
    data.insert(QStringLiteral("nominalHeight"), o.nominalHeight);
    data.insert(QStringLiteral("towerHeight"), towerHeight);
    data.insert(QStringLiteral("baseWidth"), o.baseWidth);
    data.insert(QStringLiteral("waistWidth"), o.waistWidth);
    data.insert(QStringLiteral("crossarmLength"), o.crossarmLength);
    data.insert(QStringLiteral("headHeight"), o.headHeight);
    data.insert(QStringLiteral("bracing"), o.bracing);
    data.insert(QStringLiteral("phaseCount"), phaseCount);
    data.insert(QStringLiteral("groundWireCount"), groundWireCount);
    data.insert(QStringLiteral("cableAnalysisType"), o.cableAnalysisType);
    data.insert(QStringLiteral("cableSegmentLength"), o.cableSegmentLength);
    data.insert(QStringLiteral("cableSegmentsPerSpan"), segmentsForSpan(o, o.spanLength));
    data.insert(QStringLiteral("conductorSag"), o.conductorSag);
    data.insert(QStringLiteral("conductorHorizontalTension"), conductorTension);
    data.insert(QStringLiteral("groundWireSag"), o.groundWireSag);
    data.insert(QStringLiteral("groundWireHorizontalTension"), groundWireTension);
    data.insert(QStringLiteral("nodeCount"), static_cast<int>(result.nodeIds.size()));
    data.insert(QStringLiteral("subnodeCount"), static_cast<int>(result.subnodeIds.size()));
    data.insert(QStringLiteral("beamElementCount"), beamCount);
    data.insert(QStringLiteral("legBeamCount"), static_cast<int>(result.legBeamElementIds.size()));
    data.insert(QStringLiteral("braceBeamCount"), static_cast<int>(result.braceBeamElementIds.size()));
    data.insert(QStringLiteral("conductorElementCount"), static_cast<int>(result.conductorElementIds.size()));
    data.insert(QStringLiteral("groundWireElementCount"), static_cast<int>(result.groundWireElementIds.size()));
    data.insert(QStringLiteral("insulatorCount"), static_cast<int>(result.insulatorElementIds.size()));
    data.insert(QStringLiteral("supportCount"), static_cast<int>(result.supportConstraintIds.size()));
    data.insert(QStringLiteral("createdNodeIds"), idsToJson(result.nodeIds));
    data.insert(QStringLiteral("createdSubnodeIds"), idsToJson(result.subnodeIds));
    QJsonArray beamIds = idsToJson(result.legBeamElementIds);
    for (int id : result.braceBeamElementIds) {
        beamIds.push_back(id);
    }
    data.insert(QStringLiteral("createdBeamElementIds"), beamIds);
    data.insert(QStringLiteral("createdConductorElementIds"), idsToJson(result.conductorElementIds));
    data.insert(QStringLiteral("createdGroundWireElementIds"), idsToJson(result.groundWireElementIds));
    data.insert(QStringLiteral("createdInsulatorElementIds"), idsToJson(result.insulatorElementIds));
    data.insert(QStringLiteral("createdSupportConstraintIds"), idsToJson(result.supportConstraintIds));
    return result;
}

} // namespace gt::templates
