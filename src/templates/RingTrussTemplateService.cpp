#include "templates/RingTrussTemplateService.h"

#include "templates/TemplateMemberGroups.h"

#include <QJsonArray>
#include <QStringList>
#include <QVector3D>

#include <algorithm>
#include <array>
#include <cmath>
#include <numeric>
#include <set>
#include <utility>
#include <vector>

namespace gt::templates {
namespace {

constexpr double kPi = 3.141592653589793238462643383279502884;
constexpr double kMinPositive = 1.0e-9;

QJsonArray idsToJson(const std::vector<int>& ids) {
    QJsonArray array;
    for (int id : ids) {
        array.push_back(id);
    }
    return array;
}

QString normalizedSectionShape(const QString& value) {
    const QString shape = value.trimmed().toLower();
    if (shape == QStringLiteral("rhombus") ||
        shape == QStringLiteral("diamond") ||
        shape == QStringLiteral("quad") ||
        shape == QStringLiteral("菱形")) {
        return QStringLiteral("rhombus");
    }
    return QStringLiteral("triangle");
}

double jsonDouble(const QJsonObject& object,
                  const QString& primaryKey,
                  double fallback,
                  std::initializer_list<QString> aliases = {}) {
    if (object.contains(primaryKey)) {
        return object.value(primaryKey).toDouble(fallback);
    }
    for (const QString& alias : aliases) {
        if (object.contains(alias)) {
            return object.value(alias).toDouble(fallback);
        }
    }
    return fallback;
}

int jsonInt(const QJsonObject& object,
            const QString& primaryKey,
            int fallback,
            std::initializer_list<QString> aliases = {}) {
    if (object.contains(primaryKey)) {
        return object.value(primaryKey).toInt(fallback);
    }
    for (const QString& alias : aliases) {
        if (object.contains(alias)) {
            return object.value(alias).toInt(fallback);
        }
    }
    return fallback;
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

double positiveOr(double value, double fallback) {
    return value > 0.0 && std::isfinite(value) ? value : fallback;
}

double finiteOr(double value, double fallback) {
    return std::isfinite(value) ? value : fallback;
}

QVector3D subnodePoint(const gt::model::GuiModel& model, int subnodeId) {
    const gt::model::Subnode* subnode = model.findSubnode(subnodeId);
    if (subnode == nullptr) {
        return QVector3D(0.0f, 0.0f, 0.0f);
    }
    return QVector3D(static_cast<float>(subnode->preciseLocalCoord.x()),
                     static_cast<float>(subnode->preciseLocalCoord.y()),
                     static_cast<float>(subnode->preciseLocalCoord.z()));
}

} // namespace

RingBeamAttachResult attachRingBeam(gt::model::GuiModel& model,
                                    const std::vector<int>& innerLoopSubnodeIds,
                                    const RingBeamProfile& inputProfile) {
    RingBeamProfile profile = inputProfile;
    profile.sectionShape = normalizedSectionShape(profile.sectionShape);
    if (profile.name.trimmed().isEmpty()) {
        profile.name = QStringLiteral("Ring Beam");
    }
    profile.elasticModulus = positiveOr(profile.elasticModulus, 2.06e11);
    profile.area = std::max(profile.area, kMinPositive);
    profile.inertiaY = std::max(profile.inertiaY, kMinPositive);
    profile.inertiaZ = std::max(profile.inertiaZ, kMinPositive);
    profile.torsionConstant = std::max(profile.torsionConstant, kMinPositive);
    profile.density = std::max(0.0, profile.density);

    RingBeamAttachResult result;

    // 收集有效内弦节点及其坐标。
    std::vector<int> validIds;
    std::vector<QVector3D> validPoints;
    validIds.reserve(innerLoopSubnodeIds.size());
    validPoints.reserve(innerLoopSubnodeIds.size());
    for (int id : innerLoopSubnodeIds) {
        if (id <= 0 || model.findSubnode(id) == nullptr) {
            continue;
        }
        if (std::find(validIds.begin(), validIds.end(), id) != validIds.end()) {
            continue;
        }
        validIds.push_back(id);
        validPoints.push_back(subnodePoint(model, id));
    }
    if (validIds.size() < 3) {
        result.message = QStringLiteral("Ring beam needs at least 3 boundary nodes.");
        return result;
    }

    // 水平投影质心，用于极角排序与外法向定向。
    double centroidX = 0.0;
    double centroidY = 0.0;
    for (const QVector3D& point : validPoints) {
        centroidX += point.x();
        centroidY += point.y();
    }
    centroidX /= static_cast<double>(validPoints.size());
    centroidY /= static_cast<double>(validPoints.size());

    std::vector<std::size_t> order(validIds.size());
    std::iota(order.begin(), order.end(), 0);
    std::sort(order.begin(), order.end(), [&](std::size_t a, std::size_t b) {
        const double angleA = std::atan2(validPoints[a].y() - centroidY, validPoints[a].x() - centroidX);
        const double angleB = std::atan2(validPoints[b].y() - centroidY, validPoints[b].x() - centroidX);
        return angleA < angleB;
    });

    const int cableCount = static_cast<int>(order.size());
    std::vector<int> sortedIds(static_cast<std::size_t>(cableCount), 0);
    std::vector<QVector3D> sortedPoints(static_cast<std::size_t>(cableCount));
    for (int i = 0; i < cableCount; ++i) {
        sortedIds[static_cast<std::size_t>(i)] = validIds[order[static_cast<std::size_t>(i)]];
        sortedPoints[static_cast<std::size_t>(i)] = validPoints[order[static_cast<std::size_t>(i)]];
    }

    const bool isRhombus = profile.sectionShape == QStringLiteral("rhombus");
    const int chordCount = isRhombus ? 4 : 3;
    const double width = positiveOr(profile.width, 3.0);
    const double height = positiveOr(profile.height, width);

    QStringList creationErrors;
    auto appendCreationError = [&creationErrors](const QString& message) {
        if (creationErrors.size() < 20) {
            creationErrors.push_back(message);
        }
    };

    auto addNode = [&](const QString& kind, int segment, const QVector3D& point) {
        const QString nodeName = QStringLiteral("%1 %2 S%3").arg(profile.name, kind).arg(segment);
        const int nodeId = model.addSingleNode(nodeName, point, 0.0f);
        if (nodeId <= 0) {
            return 0;
        }
        result.nodeIds.push_back(nodeId);
        const gt::model::GeneralizedNode* node = model.findGeneralizedNode(nodeId);
        if (node == nullptr || node->subnodes.empty()) {
            return 0;
        }
        const int subnodeId = node->subnodes.front().id;
        result.subnodeIds.push_back(subnodeId);
        return subnodeId;
    };

    // 内弦 = 索节点 +（可选）按目标间距在每段弦上等分插入的中间截面节点。
    // 每段细分数 k = round(弦长/间距)（限幅 1..200），索节点始终落在截面上。
    std::vector<int> innerIds;
    std::vector<QVector3D> innerPoints;
    innerIds.reserve(static_cast<std::size_t>(cableCount));
    innerPoints.reserve(static_cast<std::size_t>(cableCount));
    const bool subdivide = profile.sectionSpacing > kMinPositive && cableCount >= 2;
    int insertedInnerNodes = 0;
    for (int i = 0; i < cableCount; ++i) {
        innerIds.push_back(sortedIds[static_cast<std::size_t>(i)]);
        innerPoints.push_back(sortedPoints[static_cast<std::size_t>(i)]);
        if (!subdivide) {
            continue;
        }
        const QVector3D a = sortedPoints[static_cast<std::size_t>(i)];
        const QVector3D b = sortedPoints[static_cast<std::size_t>((i + 1) % cableCount)];
        const double bayLength = static_cast<double>((b - a).length());
        const int k = std::clamp(static_cast<int>(std::llround(bayLength / profile.sectionSpacing)), 1, 200);
        for (int s = 1; s < k; ++s) {
            const float t = static_cast<float>(s) / static_cast<float>(k);
            const QVector3D p = a * (1.0f - t) + b * t;
            const int id = addNode(QStringLiteral("Inner Chord"), cableCount + insertedInnerNodes, p);
            if (id > 0) {
                innerIds.push_back(id);
                innerPoints.push_back(p);
                ++insertedInnerNodes;
            }
        }
    }
    const int segments = static_cast<int>(innerIds.size());

    // chords[0] = 内弦（索节点 + 细分插入的中间节点）；其余为新建。
    std::vector<std::vector<int>> chords(static_cast<std::size_t>(chordCount),
                                         std::vector<int>(static_cast<std::size_t>(segments), 0));
    chords[0] = innerIds;
    const QStringList triangleChordNames = {QStringLiteral("Inner Chord"),
                                            QStringLiteral("Outer Top Chord"),
                                            QStringLiteral("Outer Bottom Chord")};
    const QStringList rhombusChordNames = {QStringLiteral("Inner Chord"),
                                           QStringLiteral("Top Chord"),
                                           QStringLiteral("Outer Chord"),
                                           QStringLiteral("Bottom Chord")};
    const QStringList& chordNames = isRhombus ? rhombusChordNames : triangleChordNames;

    for (int segment = 0; segment < segments; ++segment) {
        const QVector3D center = innerPoints[static_cast<std::size_t>(segment)];
        const QVector3D prev = innerPoints[static_cast<std::size_t>((segment - 1 + segments) % segments)];
        const QVector3D next = innerPoints[static_cast<std::size_t>((segment + 1) % segments)];
        // 边界水平切线 → 水平外法向。
        double tangentX = next.x() - prev.x();
        double tangentY = next.y() - prev.y();
        double normalX = tangentY;
        double normalY = -tangentX;
        // 定向为背离质心（外侧）。
        if (normalX * (center.x() - centroidX) + normalY * (center.y() - centroidY) < 0.0) {
            normalX = -normalX;
            normalY = -normalY;
        }
        const double normalLength = std::hypot(normalX, normalY);
        if (normalLength > kMinPositive) {
            normalX /= normalLength;
            normalY /= normalLength;
        } else {
            // 切线退化时回退为质心径向。
            double radialX = center.x() - centroidX;
            double radialY = center.y() - centroidY;
            const double radialLength = std::hypot(radialX, radialY);
            if (radialLength > kMinPositive) {
                normalX = radialX / radialLength;
                normalY = radialY / radialLength;
            } else {
                normalX = 1.0;
                normalY = 0.0;
            }
        }

        auto sectionPoint = [&](double radialOffset, double verticalOffset) {
            return QVector3D(static_cast<float>(center.x() + normalX * radialOffset),
                             static_cast<float>(center.y() + normalY * radialOffset),
                             static_cast<float>(center.z() + verticalOffset));
        };

        if (isRhombus) {
            chords[1][static_cast<std::size_t>(segment)] =
                addNode(chordNames.at(1), segment, sectionPoint(0.5 * width, 0.5 * height));
            chords[2][static_cast<std::size_t>(segment)] =
                addNode(chordNames.at(2), segment, sectionPoint(width, 0.0));
            chords[3][static_cast<std::size_t>(segment)] =
                addNode(chordNames.at(3), segment, sectionPoint(0.5 * width, -0.5 * height));
        } else {
            chords[1][static_cast<std::size_t>(segment)] =
                addNode(chordNames.at(1), segment, sectionPoint(width, 0.5 * height));
            chords[2][static_cast<std::size_t>(segment)] =
                addNode(chordNames.at(2), segment, sectionPoint(width, -0.5 * height));
        }
    }

    std::set<std::pair<int, int>> usedEdges;
    auto addBeam = [&](const QString& groupName, int a, int b, int serial, std::vector<int>* ids) {
        if (ids == nullptr || a <= 0 || b <= 0 || a == b) {
            return 0;
        }
        const auto edge = std::minmax(a, b);
        if (!usedEdges.insert(edge).second) {
            return 0;
        }
        const QString beamName = QStringLiteral("%1 %2 %3").arg(profile.name, groupName).arg(serial);
        const int id = model.addBeamElement(beamName,
                                            a,
                                            b,
                                            profile.elasticModulus,
                                            profile.area,
                                            profile.inertiaY,
                                            profile.inertiaZ,
                                            profile.torsionConstant,
                                            profile.density,
                                            profile.poissonRatio,
                                            true);
        if (id > 0) {
            if (!profile.sectionLibraryKind.trimmed().isEmpty()
                || !profile.sectionName.trimmed().isEmpty()
                || !profile.sectionParameters.isEmpty()) {
                model.setBeamElementSection(id,
                                            profile.sectionLibraryKind,
                                            profile.sectionName,
                                            profile.sectionParameters);
            }
            ids->push_back(id);
        } else {
            appendCreationError(QStringLiteral("Cannot create ring beam %1 %2: invalid beam parameters.")
                                    .arg(groupName)
                                    .arg(serial));
        }
        return id;
    };

    // 每根弦沿环向闭合。
    int chordSerial = 1;
    for (int chord = 0; chord < chordCount; ++chord) {
        for (int segment = 0; segment < segments; ++segment) {
            const int next = (segment + 1) % segments;
            addBeam(chordNames.at(chord),
                    chords[static_cast<std::size_t>(chord)][static_cast<std::size_t>(segment)],
                    chords[static_cast<std::size_t>(chord)][static_cast<std::size_t>(next)],
                    chordSerial++,
                    &result.chordBeamElementIds);
        }
    }

    // 截面棱柱侧面（用于 Warren 斜腹杆）。
    std::vector<std::pair<int, int>> faceEdges;
    // 横隔框边（含菱形对角斜撑，避免四边形失稳）。
    std::vector<std::pair<int, int>> frameEdges;
    if (isRhombus) {
        faceEdges = {{0, 1}, {1, 2}, {2, 3}, {3, 0}};
        frameEdges = {{0, 1}, {1, 2}, {2, 3}, {3, 0}, {0, 2}};
    } else {
        faceEdges = {{0, 1}, {0, 2}, {1, 2}};
        frameEdges = {{0, 1}, {0, 2}, {1, 2}};
    }

    int frameSerial = 1;
    if (profile.includeFrames) {
        for (int segment = 0; segment < segments; ++segment) {
            for (const auto& edge : frameEdges) {
                addBeam(QStringLiteral("Frame"),
                        chords[static_cast<std::size_t>(edge.first)][static_cast<std::size_t>(segment)],
                        chords[static_cast<std::size_t>(edge.second)][static_cast<std::size_t>(segment)],
                        frameSerial++,
                        &result.frameBeamElementIds);
            }
        }
    }

    int webSerial = 1;
    if (profile.includeDiagonals) {
        for (const auto& edge : faceEdges) {
            for (int segment = 0; segment < segments; ++segment) {
                const int next = (segment + 1) % segments;
                const int a = segment % 2 == 0 ? edge.first : edge.second;
                const int b = segment % 2 == 0 ? edge.second : edge.first;
                addBeam(QStringLiteral("Web Diagonal"),
                        chords[static_cast<std::size_t>(a)][static_cast<std::size_t>(segment)],
                        chords[static_cast<std::size_t>(b)][static_cast<std::size_t>(next)],
                        webSerial++,
                        &result.webBeamElementIds);
            }
        }
    }

    const QString supportMode = profile.supportMode.trimmed().toLower();
    if (profile.includeSupports && supportMode != QStringLiteral("none")) {
        int supportChord = isRhombus ? 3 : 2; // 默认下弦
        if (supportMode == QStringLiteral("inner_chord")) {
            supportChord = 0;
        } else if (supportMode == QStringLiteral("outer_chord")) {
            supportChord = isRhombus ? 2 : 1;
        }
        std::set<int> supportedSubnodes;
        for (int segment = 0; segment < segments; ++segment) {
            const int subnodeId = chords[static_cast<std::size_t>(supportChord)][static_cast<std::size_t>(segment)];
            if (subnodeId <= 0 || !supportedSubnodes.insert(subnodeId).second) {
                continue;
            }
            const int constraintId = model.addSupportConstraint(
                QStringLiteral("%1 Support %2").arg(profile.name).arg(segment),
                subnodeId,
                {true, true, true},
                QVector3D(0.0f, 0.0f, 0.0f));
            if (constraintId > 0) {
                result.supportConstraintIds.push_back(constraintId);
            }
        }
    }

    result.ok = creationErrors.empty() && !result.chordBeamElementIds.empty();
    result.message = result.ok
                         ? QStringLiteral("Ring beam attached.")
                         : (creationErrors.empty()
                                ? QStringLiteral("No valid ring beam members were created.")
                                : creationErrors.front());
    return result;
}

RingBeamProfile ringBeamProfileFromJson(const QJsonObject& parameters, const RingBeamProfile& defaults) {
    // 允许把环梁参数放在嵌套 "ringBeam" 对象里；两处都读，嵌套对象优先。
    const QJsonObject nested = parameters.value(QStringLiteral("ringBeam")).toObject();
    auto pick = [&](const QString& nestedKey, const QString& flatKey) -> QJsonValue {
        if (nested.contains(nestedKey)) {
            return nested.value(nestedKey);
        }
        if (parameters.contains(flatKey)) {
            return parameters.value(flatKey);
        }
        return QJsonValue(QJsonValue::Undefined);
    };
    auto pickDouble = [&](const QString& nestedKey, const QString& flatKey, double fallback) {
        const QJsonValue value = pick(nestedKey, flatKey);
        return value.isDouble() ? value.toDouble(fallback) : fallback;
    };
    auto pickBool = [&](const QString& nestedKey, const QString& flatKey, bool fallback) {
        const QJsonValue value = pick(nestedKey, flatKey);
        return value.isBool() ? value.toBool(fallback) : fallback;
    };
    auto pickString = [&](const QString& nestedKey, const QString& flatKey, const QString& fallback) {
        const QJsonValue value = pick(nestedKey, flatKey);
        return value.isString() ? value.toString() : fallback;
    };
    auto pickObject = [&](const QString& nestedKey, const QString& flatKey, const QJsonObject& fallback) {
        const QJsonValue value = pick(nestedKey, flatKey);
        return value.isObject() ? value.toObject() : fallback;
    };

    RingBeamProfile profile = defaults;
    profile.sectionShape = normalizedSectionShape(
        pickString(QStringLiteral("sectionShape"), QStringLiteral("ringBeamShape"), profile.sectionShape));
    profile.width = pickDouble(QStringLiteral("width"), QStringLiteral("ringBeamWidth"), profile.width);
    profile.height = pickDouble(QStringLiteral("height"), QStringLiteral("ringBeamHeight"), profile.height);
    profile.sectionSpacing =
        pickDouble(QStringLiteral("sectionSpacing"), QStringLiteral("ringBeamSectionSpacing"), profile.sectionSpacing);
    profile.includeFrames = pickBool(QStringLiteral("includeFrames"), QStringLiteral("ringBeamFrames"), profile.includeFrames);
    profile.includeDiagonals = pickBool(QStringLiteral("includeDiagonals"), QStringLiteral("ringBeamDiagonals"), profile.includeDiagonals);
    profile.elasticModulus = pickDouble(QStringLiteral("E"), QStringLiteral("ringBeamE"), profile.elasticModulus);
    profile.area = pickDouble(QStringLiteral("A"), QStringLiteral("ringBeamA"), profile.area);
    profile.inertiaY = pickDouble(QStringLiteral("Iy"), QStringLiteral("ringBeamIy"), profile.inertiaY);
    profile.inertiaZ = pickDouble(QStringLiteral("Iz"), QStringLiteral("ringBeamIz"), profile.inertiaZ);
    profile.torsionConstant = pickDouble(QStringLiteral("J"), QStringLiteral("ringBeamJ"), profile.torsionConstant);
    profile.density = pickDouble(QStringLiteral("density"), QStringLiteral("ringBeamDensity"), profile.density);
    profile.poissonRatio = pickDouble(QStringLiteral("poissonRatio"), QStringLiteral("ringBeamPoisson"), profile.poissonRatio);
    profile.sectionLibraryKind =
        pickString(QStringLiteral("sectionLibraryKind"), QStringLiteral("ringBeamSectionLibraryKind"), profile.sectionLibraryKind)
            .trimmed().toLower();
    profile.sectionName =
        pickString(QStringLiteral("sectionName"), QStringLiteral("ringBeamSectionName"), profile.sectionName).trimmed();
    profile.sectionParameters =
        pickObject(QStringLiteral("sectionParameters"), QStringLiteral("ringBeamSectionParameters"), profile.sectionParameters);
    profile.supportMode =
        pickString(QStringLiteral("supportMode"), QStringLiteral("ringBeamSupportMode"), profile.supportMode);
    return profile;
}

RingTrussTemplateOptions ringTrussTemplateOptionsFromJson(const QJsonObject& parameters) {
    RingTrussTemplateOptions options;
    options.name = parameters.value(QStringLiteral("name")).toString(options.name).trimmed();
    if (options.name.isEmpty()) {
        options.name = QStringLiteral("Ring Truss");
    }
    options.sectionShape = normalizedSectionShape(
        parameters.value(QStringLiteral("sectionShape"))
            .toString(parameters.value(QStringLiteral("crossSection")).toString(options.sectionShape)));
    const int chordCount = jsonInt(parameters, QStringLiteral("chordCount"), 0, {QStringLiteral("mainChords")});
    if (chordCount == 4) {
        options.sectionShape = QStringLiteral("rhombus");
    } else if (chordCount == 3) {
        options.sectionShape = QStringLiteral("triangle");
    }

    const double span = jsonDouble(parameters, QStringLiteral("span"), 0.0, {QStringLiteral("size"), QStringLiteral("diameter")});
    options.semiAxisX = jsonDouble(parameters, QStringLiteral("semiAxisX"),
                                   span > 0.0 ? 0.5 * span : options.semiAxisX,
                                   {QStringLiteral("a"), QStringLiteral("radiusX"), QStringLiteral("radius")});
    options.semiAxisY = jsonDouble(parameters, QStringLiteral("semiAxisY"),
                                   span > 0.0 ? 0.5 * span : options.semiAxisY,
                                   {QStringLiteral("b"), QStringLiteral("radiusY"), QStringLiteral("radius")});
    options.segmentCount = jsonInt(parameters, QStringLiteral("segmentCount"), options.segmentCount,
                                   {QStringLiteral("segments"), QStringLiteral("divisions"), QStringLiteral("circumferentialDivisions")});
    options.width = jsonDouble(parameters, QStringLiteral("width"), options.width,
                               {QStringLiteral("sectionWidth"), QStringLiteral("depth")});
    options.height = jsonDouble(parameters, QStringLiteral("height"), options.height,
                                {QStringLiteral("sectionHeight")});
    options.centerHeight = jsonDouble(parameters, QStringLiteral("centerHeight"), options.centerHeight,
                                      {QStringLiteral("elevation"), QStringLiteral("z0")});
    options.saddleHeight = jsonDouble(parameters, QStringLiteral("saddleHeight"), options.saddleHeight,
                                      {QStringLiteral("saddle"), QStringLiteral("saddleAmplitude")});
    options.includeFrames = jsonBool(parameters, QStringLiteral("includeFrames"), options.includeFrames,
                                     {QStringLiteral("frames")});
    options.includeDiagonals = jsonBool(parameters, QStringLiteral("includeDiagonals"), options.includeDiagonals,
                                        {QStringLiteral("diagonals")});
    options.elasticModulus = jsonDouble(parameters, QStringLiteral("E"), options.elasticModulus,
                                        {QStringLiteral("elasticModulus")});
    options.area = jsonDouble(parameters, QStringLiteral("A"), options.area, {QStringLiteral("area")});
    options.inertiaY = jsonDouble(parameters, QStringLiteral("Iy"), options.inertiaY, {QStringLiteral("inertiaY")});
    options.inertiaZ = jsonDouble(parameters, QStringLiteral("Iz"), options.inertiaZ, {QStringLiteral("inertiaZ")});
    options.torsionConstant = jsonDouble(parameters, QStringLiteral("J"), options.torsionConstant,
                                         {QStringLiteral("torsionConstant")});
    options.density = jsonDouble(parameters, QStringLiteral("density"), options.density);
    options.poissonRatio = jsonDouble(parameters, QStringLiteral("poissonRatio"), options.poissonRatio);
    options.sectionLibraryKind =
        parameters.value(QStringLiteral("sectionLibraryKind"))
            .toString(parameters.value(QStringLiteral("sectionKind")).toString()).trimmed().toLower();
    options.sectionName = parameters.value(QStringLiteral("sectionName")).toString().trimmed();
    options.sectionParameters = parameters.value(QStringLiteral("sectionParameters")).toObject();
    options.includeSupports = jsonBool(parameters, QStringLiteral("includeSupports"), options.includeSupports,
                                       {QStringLiteral("supports")});
    options.supportMode = parameters.value(QStringLiteral("supportMode")).toString(options.supportMode);
    return options;
}

RingTrussTemplateResult createRingTruss(gt::model::GuiModel& model,
                                        const RingTrussTemplateOptions& inputOptions) {
    RingTrussTemplateOptions options = inputOptions;
    options.sectionShape = normalizedSectionShape(options.sectionShape);
    options.semiAxisX = positiveOr(options.semiAxisX, 50.0);
    options.semiAxisY = positiveOr(options.semiAxisY, 50.0);
    options.segmentCount = std::clamp(options.segmentCount, 8, 360);
    options.width = positiveOr(options.width, 0.06 * std::min(options.semiAxisX, options.semiAxisY));
    options.height = positiveOr(options.height, options.width);
    options.centerHeight = finiteOr(options.centerHeight, 0.0);
    options.saddleHeight = finiteOr(options.saddleHeight, 0.0);
    options.elasticModulus = positiveOr(options.elasticModulus, 2.06e11);
    options.area = std::max(options.area, kMinPositive);
    options.inertiaY = std::max(options.inertiaY, kMinPositive);
    options.inertiaZ = std::max(options.inertiaZ, kMinPositive);
    options.torsionConstant = std::max(options.torsionConstant, kMinPositive);
    options.density = std::max(0.0, options.density);

    const bool isRhombus = options.sectionShape == QStringLiteral("rhombus");
    const int chordCount = isRhombus ? 4 : 3;
    const int segments = options.segmentCount;

    RingTrussTemplateResult result;
    const int estimatedNodes = segments * chordCount;
    if (estimatedNodes <= 0 || estimatedNodes > 120000) {
        result.message = QStringLiteral("Template node count is out of supported range.");
        return result;
    }

    // 批量模式：否则每加一个节点/梁都会全量重算 ID、自重荷载和查找缓存，整体 O(n^2)。
    // attachRingBeam 本身不开批量，由调用方（各模板）负责。
    auto bulkMutation = model.beginBulkMutation();

    // 生成内弦椭圆环节点。
    std::vector<int> innerLoop;
    innerLoop.reserve(static_cast<std::size_t>(segments));
    for (int segment = 0; segment < segments; ++segment) {
        const double theta = 2.0 * kPi * segment / segments;
        const double x = options.semiAxisX * std::cos(theta);
        const double y = options.semiAxisY * std::sin(theta);
        const double z = options.centerHeight + options.saddleHeight * std::cos(2.0 * theta);
        const QVector3D point(static_cast<float>(x), static_cast<float>(y), static_cast<float>(z));
        const QString nodeName = QStringLiteral("%1 Inner Chord S%2").arg(options.name).arg(segment);
        const int nodeId = model.addSingleNode(nodeName, point, 0.0f);
        if (nodeId <= 0) {
            continue;
        }
        result.nodeIds.push_back(nodeId);
        const gt::model::GeneralizedNode* node = model.findGeneralizedNode(nodeId);
        if (node == nullptr || node->subnodes.empty()) {
            continue;
        }
        const int subnodeId = node->subnodes.front().id;
        result.subnodeIds.push_back(subnodeId);
        innerLoop.push_back(subnodeId);
    }

    RingBeamProfile profile;
    profile.name = options.name;
    profile.sectionShape = options.sectionShape;
    profile.width = options.width;
    profile.height = options.height;
    profile.includeFrames = options.includeFrames;
    profile.includeDiagonals = options.includeDiagonals;
    profile.elasticModulus = options.elasticModulus;
    profile.area = options.area;
    profile.inertiaY = options.inertiaY;
    profile.inertiaZ = options.inertiaZ;
    profile.torsionConstant = options.torsionConstant;
    profile.density = options.density;
    profile.poissonRatio = options.poissonRatio;
    profile.sectionLibraryKind = options.sectionLibraryKind;
    profile.sectionName = options.sectionName;
    profile.sectionParameters = options.sectionParameters;
    profile.includeSupports = options.includeSupports;
    profile.supportMode = options.supportMode;

    const RingBeamAttachResult attach = attachRingBeam(model, innerLoop, profile);
    if (!attach.ok) {
        result.message = attach.message;
        return result;
    }

    result.nodeIds.insert(result.nodeIds.end(), attach.nodeIds.begin(), attach.nodeIds.end());
    result.subnodeIds.insert(result.subnodeIds.end(), attach.subnodeIds.begin(), attach.subnodeIds.end());
    result.chordBeamElementIds = attach.chordBeamElementIds;
    result.frameBeamElementIds = attach.frameBeamElementIds;
    result.webBeamElementIds = attach.webBeamElementIds;
    result.supportConstraintIds = attach.supportConstraintIds;
    TemplateMemberGroups beamGroups(QStringLiteral("beams"));
    beamGroups.add(QStringLiteral("弦杆"), result.chordBeamElementIds);
    beamGroups.add(QStringLiteral("横隔"), result.frameBeamElementIds);
    beamGroups.add(QStringLiteral("腹杆"), result.webBeamElementIds);
    QJsonArray groupSummary;
    beamGroups.apply(model, &groupSummary);
    result.data.insert(QStringLiteral("groups"), groupSummary);

    const int beamCount = static_cast<int>(result.chordBeamElementIds.size()
                                           + result.frameBeamElementIds.size()
                                           + result.webBeamElementIds.size());
    result.ok = !result.subnodeIds.empty() && !result.chordBeamElementIds.empty();
    result.message = result.ok
                         ? QStringLiteral("Ring truss template created.")
                         : QStringLiteral("No valid ring truss members were created.");
    result.data.insert(QStringLiteral("template"), QStringLiteral("ring_truss"));
    result.data.insert(QStringLiteral("name"), options.name);
    result.data.insert(QStringLiteral("sectionShape"), options.sectionShape);
    result.data.insert(QStringLiteral("chordCount"), chordCount);
    result.data.insert(QStringLiteral("semiAxisX"), options.semiAxisX);
    result.data.insert(QStringLiteral("semiAxisY"), options.semiAxisY);
    result.data.insert(QStringLiteral("spanX"), 2.0 * options.semiAxisX);
    result.data.insert(QStringLiteral("spanY"), 2.0 * options.semiAxisY);
    result.data.insert(QStringLiteral("segmentCount"), options.segmentCount);
    result.data.insert(QStringLiteral("width"), options.width);
    result.data.insert(QStringLiteral("height"), options.height);
    result.data.insert(QStringLiteral("centerHeight"), options.centerHeight);
    result.data.insert(QStringLiteral("saddleHeight"), options.saddleHeight);
    result.data.insert(QStringLiteral("includeFrames"), options.includeFrames);
    result.data.insert(QStringLiteral("includeDiagonals"), options.includeDiagonals);
    result.data.insert(QStringLiteral("sectionLibraryKind"), options.sectionLibraryKind);
    result.data.insert(QStringLiteral("sectionName"), options.sectionName);
    result.data.insert(QStringLiteral("sectionParameters"), options.sectionParameters);
    result.data.insert(QStringLiteral("nodeCount"), static_cast<int>(result.nodeIds.size()));
    result.data.insert(QStringLiteral("subnodeCount"), static_cast<int>(result.subnodeIds.size()));
    result.data.insert(QStringLiteral("beamElementCount"), beamCount);
    result.data.insert(QStringLiteral("chordBeamCount"), static_cast<int>(result.chordBeamElementIds.size()));
    result.data.insert(QStringLiteral("frameBeamCount"), static_cast<int>(result.frameBeamElementIds.size()));
    result.data.insert(QStringLiteral("webMemberCount"), static_cast<int>(result.webBeamElementIds.size()));
    result.data.insert(QStringLiteral("supportCount"), static_cast<int>(result.supportConstraintIds.size()));
    result.data.insert(QStringLiteral("createdNodeIds"), idsToJson(result.nodeIds));
    result.data.insert(QStringLiteral("createdSubnodeIds"), idsToJson(result.subnodeIds));
    QJsonArray beamIds;
    for (int id : result.chordBeamElementIds) {
        beamIds.push_back(id);
    }
    for (int id : result.frameBeamElementIds) {
        beamIds.push_back(id);
    }
    for (int id : result.webBeamElementIds) {
        beamIds.push_back(id);
    }
    result.data.insert(QStringLiteral("createdBeamElementIds"), beamIds);
    result.data.insert(QStringLiteral("createdChordBeamElementIds"), idsToJson(result.chordBeamElementIds));
    result.data.insert(QStringLiteral("createdFrameBeamElementIds"), idsToJson(result.frameBeamElementIds));
    result.data.insert(QStringLiteral("createdWebBeamElementIds"), idsToJson(result.webBeamElementIds));
    result.data.insert(QStringLiteral("createdSupportConstraintIds"), idsToJson(result.supportConstraintIds));
    return result;
}

} // namespace gt::templates
