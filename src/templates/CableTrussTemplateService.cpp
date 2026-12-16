#include "templates/CableTrussTemplateService.h"

#include "templates/TemplateMemberGroups.h"

#include <QJsonArray>
#include <QStringList>
#include <QVector3D>

#include <algorithm>
#include <cmath>
#include <set>
#include <vector>

namespace gt::templates {
namespace {

constexpr double kPi = 3.141592653589793238462643383279502884;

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

bool sameCoordinate(const gt::model::GuiModel& model, int a, int b) {
    const gt::model::Subnode* subnodeA = model.findSubnode(a);
    const gt::model::Subnode* subnodeB = model.findSubnode(b);
    if (subnodeA == nullptr || subnodeB == nullptr) {
        return true;
    }
    return (subnodeA->preciseLocalCoord - subnodeB->preciseLocalCoord).norm() <= 1.0e-9;
}

} // namespace

CableTrussTemplateOptions cableTrussTemplateOptionsFromJson(const QJsonObject& parameters) {
    CableTrussTemplateOptions options;
    options.name = parameters.value(QStringLiteral("name")).toString(options.name).trimmed();
    if (options.name.isEmpty()) {
        options.name = QStringLiteral("Spoke Cable Truss");
    }

    const double span = jsonDouble(parameters, QStringLiteral("span"), 0.0, {QStringLiteral("size"), QStringLiteral("diameter")});
    options.outerSemiAxisX = jsonDouble(parameters, QStringLiteral("outerSemiAxisX"),
                                        span > 0.0 ? 0.5 * span : options.outerSemiAxisX,
                                        {QStringLiteral("semiAxisX"), QStringLiteral("a")});
    options.outerSemiAxisY = jsonDouble(parameters, QStringLiteral("outerSemiAxisY"),
                                        span > 0.0 ? 0.5 * span : options.outerSemiAxisY,
                                        {QStringLiteral("semiAxisY"), QStringLiteral("b")});
    const double openingRatio = jsonDouble(parameters, QStringLiteral("openingRatio"), 0.0);
    options.innerSemiAxisX = jsonDouble(parameters, QStringLiteral("innerSemiAxisX"),
                                        openingRatio > 0.0 ? openingRatio * options.outerSemiAxisX : options.innerSemiAxisX);
    options.innerSemiAxisY = jsonDouble(parameters, QStringLiteral("innerSemiAxisY"),
                                        openingRatio > 0.0 ? openingRatio * options.outerSemiAxisY : options.innerSemiAxisY);
    options.sectorCount = jsonInt(parameters, QStringLiteral("sectorCount"), options.sectorCount,
                                  {QStringLiteral("sectors"), QStringLiteral("circumferentialDivisions")});
    options.radialDivisions = jsonInt(parameters, QStringLiteral("radialDivisions"), options.radialDivisions,
                                      {QStringLiteral("divisions")});
    options.innerRingDepth = jsonDouble(parameters, QStringLiteral("innerRingDepth"), options.innerRingDepth,
                                        {QStringLiteral("innerDepth"), QStringLiteral("depth")});
    options.outerRingHeight = jsonDouble(parameters, QStringLiteral("outerRingHeight"), options.outerRingHeight);
    options.innerRingHeight = jsonDouble(parameters, QStringLiteral("innerRingHeight"), options.innerRingHeight);
    options.saddleHeight = jsonDouble(parameters, QStringLiteral("saddleHeight"), options.saddleHeight,
                                      {QStringLiteral("saddle"), QStringLiteral("saddleAmplitude")});
    options.upperSag = jsonDouble(parameters, QStringLiteral("upperSag"), options.upperSag);
    options.lowerSag = jsonDouble(parameters, QStringLiteral("lowerSag"), options.lowerSag);

    options.initialForce = jsonDouble(parameters, QStringLiteral("initialForce"), options.initialForce,
                                      {QStringLiteral("prestress"), QStringLiteral("forceValue")});
    options.upperRadialForce = jsonDouble(parameters, QStringLiteral("upperRadialForce"), options.upperRadialForce,
                                          {QStringLiteral("upperCableForce")});
    options.lowerRadialForce = jsonDouble(parameters, QStringLiteral("lowerRadialForce"), options.lowerRadialForce,
                                          {QStringLiteral("lowerCableForce")});
    options.ringCableForce = jsonDouble(parameters, QStringLiteral("ringCableForce"), options.ringCableForce,
                                        {QStringLiteral("innerRingForce"), QStringLiteral("hoopCableForce")});

    options.cableElasticModulus = jsonDouble(parameters, QStringLiteral("cableE"), options.cableElasticModulus,
                                             {QStringLiteral("E"), QStringLiteral("cableElasticModulus")});
    options.cableArea = jsonDouble(parameters, QStringLiteral("cableA"), options.cableArea,
                                   {QStringLiteral("A"), QStringLiteral("cableArea")});
    options.cableDensity = jsonDouble(parameters, QStringLiteral("cableDensity"), options.cableDensity,
                                      {QStringLiteral("density")});
    options.cableSectionLibraryKind =
        parameters.value(QStringLiteral("cableSectionLibraryKind"))
            .toString(parameters.value(QStringLiteral("cableSectionKind")).toString()).trimmed().toLower();
    options.cableSectionName = parameters.value(QStringLiteral("cableSectionName")).toString().trimmed();
    options.cableSectionParameters = parameters.value(QStringLiteral("cableSectionParameters")).toObject();
    options.strutElasticModulus = jsonDouble(parameters, QStringLiteral("strutE"), options.strutElasticModulus,
                                             {QStringLiteral("strutElasticModulus")});
    options.strutArea = jsonDouble(parameters, QStringLiteral("strutA"), options.strutArea,
                                   {QStringLiteral("strutArea")});
    options.strutDensity = jsonDouble(parameters, QStringLiteral("strutDensity"), options.strutDensity);
    options.strutSectionLibraryKind =
        parameters.value(QStringLiteral("strutSectionLibraryKind"))
            .toString(parameters.value(QStringLiteral("strutSectionKind")).toString()).trimmed().toLower();
    options.strutSectionName = parameters.value(QStringLiteral("strutSectionName")).toString().trimmed();
    options.strutSectionParameters = parameters.value(QStringLiteral("strutSectionParameters")).toObject();
    options.includeSupports = jsonBool(parameters, QStringLiteral("includeSupports"), options.includeSupports,
                                       {QStringLiteral("supports")});
    options.supportMode = parameters.value(QStringLiteral("supportMode")).toString(options.supportMode);
    options.includeRingBeam = jsonBool(parameters, QStringLiteral("includeRingBeam"), options.includeRingBeam,
                                       {QStringLiteral("outerRingBeam"), QStringLiteral("addRingBeam")});
    options.ringBeam = ringBeamProfileFromJson(parameters, options.ringBeam);
    options.equilibriumMode = cableEquilibriumModeFromJson(parameters, options.equilibriumMode);
    options.maxCableForce = jsonDouble(parameters, QStringLiteral("maxCableForce"), options.maxCableForce,
                                       {QStringLiteral("prestressLevel")});
    return options;
}

CableTrussTemplateResult createCableTruss(gt::model::GuiModel& model,
                                          const CableTrussTemplateOptions& inputOptions) {
    CableTrussTemplateOptions options = inputOptions;
    options.outerSemiAxisX = positiveOr(options.outerSemiAxisX, 60.0);
    options.outerSemiAxisY = positiveOr(options.outerSemiAxisY, 40.0);
    options.innerSemiAxisX = positiveOr(options.innerSemiAxisX, 0.4 * options.outerSemiAxisX);
    options.innerSemiAxisY = positiveOr(options.innerSemiAxisY, 0.4 * options.outerSemiAxisY);
    options.sectorCount = std::clamp(options.sectorCount, 6, 360);
    options.radialDivisions = std::clamp(options.radialDivisions, 1, 60);
    options.innerRingDepth = positiveOr(options.innerRingDepth,
                                        0.15 * std::min(options.outerSemiAxisX, options.outerSemiAxisY));
    options.outerRingHeight = finiteOr(options.outerRingHeight, 0.0);
    options.innerRingHeight = finiteOr(options.innerRingHeight, 0.0);
    options.saddleHeight = finiteOr(options.saddleHeight, 0.0);
    options.upperSag = finiteOr(options.upperSag, 0.0);
    options.lowerSag = finiteOr(options.lowerSag, 0.0);
    options.initialForce = positiveOr(options.initialForce, 100000.0);
    options.upperRadialForce = positiveOr(options.upperRadialForce, options.initialForce);
    options.lowerRadialForce = positiveOr(options.lowerRadialForce, options.initialForce);
    options.ringCableForce = positiveOr(options.ringCableForce, options.initialForce);
    options.cableElasticModulus = positiveOr(options.cableElasticModulus, 1.95e11);
    options.cableArea = positiveOr(options.cableArea, 1.0e-4);
    options.cableDensity = std::max(0.0, options.cableDensity);
    options.strutElasticModulus = positiveOr(options.strutElasticModulus, 2.06e11);
    options.strutArea = positiveOr(options.strutArea, 2.0e-4);
    options.strutDensity = std::max(0.0, options.strutDensity);

    CableTrussTemplateResult result;
    if (options.innerSemiAxisX >= options.outerSemiAxisX
        || options.innerSemiAxisY >= options.outerSemiAxisY) {
        result.message = QStringLiteral("内环半轴必须小于外环半轴。");
        return result;
    }

    const int sectors = options.sectorCount;
    const int divisions = options.radialDivisions;
    const int estimatedNodes = sectors * (2 * divisions + 1);
    if (estimatedNodes <= 0 || estimatedNodes > 120000) {
        result.message = QStringLiteral("Template node count is out of supported range.");
        return result;
    }

    // 批量模式：否则每加一个节点/索都会全量重算 ID、自重荷载和查找缓存，整体 O(n^2)。
    auto bulkMutation = model.beginBulkMutation();

    QStringList creationErrors;
    auto appendCreationError = [&creationErrors](const QString& message) {
        if (creationErrors.size() < 20) {
            creationErrors.push_back(message);
        }
    };

    auto addNode = [&](const QString& kind, int sector, int index, const QVector3D& point) {
        const QString nodeName = index >= 0
                                     ? QStringLiteral("%1 %2 S%3-K%4").arg(options.name, kind).arg(sector).arg(index)
                                     : QStringLiteral("%1 %2 S%3").arg(options.name, kind).arg(sector);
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

    // 每个扇区：内环上/下节点、外环汇聚点、中间上/下弦节点。
    std::vector<int> innerUpper(static_cast<std::size_t>(sectors), 0);
    std::vector<int> innerLower(static_cast<std::size_t>(sectors), 0);
    std::vector<int> outer(static_cast<std::size_t>(sectors), 0);
    std::vector<std::vector<int>> upperChord(static_cast<std::size_t>(sectors));
    std::vector<std::vector<int>> lowerChord(static_cast<std::size_t>(sectors));

    for (int sector = 0; sector < sectors; ++sector) {
        const double theta = 2.0 * kPi * sector / sectors;
        const double cosTheta = std::cos(theta);
        const double sinTheta = std::sin(theta);
        const double saddle = options.saddleHeight * std::cos(2.0 * theta);

        const double innerX = options.innerSemiAxisX * cosTheta;
        const double innerY = options.innerSemiAxisY * sinTheta;
        const double innerMidZ = options.innerRingHeight + saddle;
        const double outerX = options.outerSemiAxisX * cosTheta;
        const double outerY = options.outerSemiAxisY * sinTheta;
        const double outerZ = options.outerRingHeight + saddle;
        const double innerUpperZ = innerMidZ + 0.5 * options.innerRingDepth;
        const double innerLowerZ = innerMidZ - 0.5 * options.innerRingDepth;

        innerUpper[static_cast<std::size_t>(sector)] =
            addNode(QStringLiteral("Inner Upper"), sector, -1,
                    QVector3D(static_cast<float>(innerX), static_cast<float>(innerY), static_cast<float>(innerUpperZ)));
        innerLower[static_cast<std::size_t>(sector)] =
            addNode(QStringLiteral("Inner Lower"), sector, -1,
                    QVector3D(static_cast<float>(innerX), static_cast<float>(innerY), static_cast<float>(innerLowerZ)));
        outer[static_cast<std::size_t>(sector)] =
            addNode(QStringLiteral("Outer"), sector, -1,
                    QVector3D(static_cast<float>(outerX), static_cast<float>(outerY), static_cast<float>(outerZ)));

        upperChord[static_cast<std::size_t>(sector)].resize(static_cast<std::size_t>(std::max(0, divisions - 1)), 0);
        lowerChord[static_cast<std::size_t>(sector)].resize(static_cast<std::size_t>(std::max(0, divisions - 1)), 0);
        for (int k = 1; k < divisions; ++k) {
            const double t = static_cast<double>(k) / divisions;
            const double x = innerX + (outerX - innerX) * t;
            const double y = innerY + (outerY - innerY) * t;
            const double bulge = 4.0 * t * (1.0 - t);
            const double upperZ = innerUpperZ + (outerZ - innerUpperZ) * t + options.upperSag * bulge;
            const double lowerZ = innerLowerZ + (outerZ - innerLowerZ) * t - options.lowerSag * bulge;
            upperChord[static_cast<std::size_t>(sector)][static_cast<std::size_t>(k - 1)] =
                addNode(QStringLiteral("Upper"), sector, k,
                        QVector3D(static_cast<float>(x), static_cast<float>(y), static_cast<float>(upperZ)));
            lowerChord[static_cast<std::size_t>(sector)][static_cast<std::size_t>(k - 1)] =
                addNode(QStringLiteral("Lower"), sector, k,
                        QVector3D(static_cast<float>(x), static_cast<float>(y), static_cast<float>(lowerZ)));
        }
    }

    std::set<std::pair<int, int>> usedEdges;
    auto addLine = [&](const QString& roleName,
                       int a,
                       int b,
                       int analysisType,
                       double stiffness,
                       double force,
                       double rhoOverE,
                       int serial,
                       std::vector<int>* ids) {
        if (ids == nullptr) {
            return 0;
        }
        if (a <= 0 || b <= 0 || model.findSubnode(a) == nullptr || model.findSubnode(b) == nullptr) {
            appendCreationError(QStringLiteral("Cannot create %1 %2: subnode ids [%3, %4] do not exist.")
                                    .arg(roleName)
                                    .arg(serial)
                                    .arg(a)
                                    .arg(b));
            return 0;
        }
        if (a == b || sameCoordinate(model, a, b)) {
            return 0;
        }
        const auto edge = std::minmax(a, b);
        if (!usedEdges.insert(edge).second) {
            return 0;
        }
        const QString elementName = QStringLiteral("%1 %2 %3").arg(options.name, roleName).arg(serial);
        QString addError;
        const int id = model.addElement(elementName,
                                        a,
                                        b,
                                        analysisType,
                                        roleName,
                                        stiffness,
                                        0.0,
                                        force,
                                        rhoOverE,
                                        &addError);
        if (id > 0) {
            ids->push_back(id);
        } else {
            appendCreationError(addError.isEmpty()
                                    ? QStringLiteral("Cannot create %1 %2: invalid element parameters.")
                                          .arg(roleName)
                                          .arg(serial)
                                    : addError);
        }
        return id;
    };

    const double cableStiffness = options.cableElasticModulus * options.cableArea;
    const double cableRhoOverE = options.cableElasticModulus > 0.0
                                     ? options.cableDensity / options.cableElasticModulus
                                     : 0.0;
    const double strutStiffness = options.strutElasticModulus * options.strutArea;
    const double strutRhoOverE = options.strutElasticModulus > 0.0
                                     ? options.strutDensity / options.strutElasticModulus
                                     : 0.0;

    // 上/下径向索：内环 → 中间节点 → 外环汇聚点。每榀记一条由内向外的单元链供找形用。
    int upperSerial = 1;
    int lowerSerial = 1;
    std::vector<std::vector<int>> radialChains;
    radialChains.reserve(static_cast<std::size_t>(2 * sectors));
    for (int sector = 0; sector < sectors; ++sector) {
        std::vector<int> upperChain;
        std::vector<int> lowerChain;
        auto addRadial = [&](bool upperCable, int a, int b) {
            const int id = upperCable
                               ? addLine(QStringLiteral("Upper Radial Cable"), a, b, 0,
                                         cableStiffness, options.upperRadialForce, cableRhoOverE,
                                         upperSerial++, &result.upperRadialCableElementIds)
                               : addLine(QStringLiteral("Lower Radial Cable"), a, b, 0,
                                         cableStiffness, options.lowerRadialForce, cableRhoOverE,
                                         lowerSerial++, &result.lowerRadialCableElementIds);
            if (id > 0) {
                (upperCable ? upperChain : lowerChain).push_back(id);
            }
        };
        int previousUpper = innerUpper[static_cast<std::size_t>(sector)];
        int previousLower = innerLower[static_cast<std::size_t>(sector)];
        for (int k = 1; k < divisions; ++k) {
            const int nextUpper = upperChord[static_cast<std::size_t>(sector)][static_cast<std::size_t>(k - 1)];
            const int nextLower = lowerChord[static_cast<std::size_t>(sector)][static_cast<std::size_t>(k - 1)];
            addRadial(true, previousUpper, nextUpper);
            addRadial(false, previousLower, nextLower);
            previousUpper = nextUpper;
            previousLower = nextLower;
        }
        addRadial(true, previousUpper, outer[static_cast<std::size_t>(sector)]);
        addRadial(false, previousLower, outer[static_cast<std::size_t>(sector)]);
        radialChains.push_back(std::move(upperChain));
        radialChains.push_back(std::move(lowerChain));
    }

    TemplateMemberGroups elementGroups(QStringLiteral("elements"));
    elementGroups.add(QStringLiteral("上径向索"), result.upperRadialCableElementIds);
    elementGroups.add(QStringLiteral("下径向索"), result.lowerRadialCableElementIds);

    // 内环索：上、下各一圈。
    int ringSerial = 1;
    for (int sector = 0; sector < sectors; ++sector) {
        const int next = (sector + 1) % sectors;
        elementGroups.add(QStringLiteral("上内环索"),
                          addLine(QStringLiteral("Inner Ring Cable"),
                                  innerUpper[static_cast<std::size_t>(sector)],
                                  innerUpper[static_cast<std::size_t>(next)],
                                  0, cableStiffness, options.ringCableForce, cableRhoOverE,
                                  ringSerial++, &result.ringCableElementIds));
        elementGroups.add(QStringLiteral("下内环索"),
                          addLine(QStringLiteral("Inner Ring Cable"),
                                  innerLower[static_cast<std::size_t>(sector)],
                                  innerLower[static_cast<std::size_t>(next)],
                                  0, cableStiffness, options.ringCableForce, cableRhoOverE,
                                  ringSerial++, &result.ringCableElementIds));
    }

    // 竖向撑杆：内环处 + 每个中间分段处。
    int strutSerial = 1;
    for (int sector = 0; sector < sectors; ++sector) {
        addLine(QStringLiteral("Strut"),
                innerUpper[static_cast<std::size_t>(sector)],
                innerLower[static_cast<std::size_t>(sector)],
                1, strutStiffness, 0.0, strutRhoOverE,
                strutSerial++, &result.strutElementIds);
        for (int k = 1; k < divisions; ++k) {
            addLine(QStringLiteral("Strut"),
                    upperChord[static_cast<std::size_t>(sector)][static_cast<std::size_t>(k - 1)],
                    lowerChord[static_cast<std::size_t>(sector)][static_cast<std::size_t>(k - 1)],
                    1, strutStiffness, 0.0, strutRhoOverE,
                    strutSerial++, &result.strutElementIds);
        }
    }

    elementGroups.add(QStringLiteral("撑杆"), result.strutElementIds);

    const bool wantSupports =
        options.includeSupports && options.supportMode.trimmed().toLower() != QStringLiteral("none");
    TemplateMemberGroups beamGroups(QStringLiteral("beams"));
    if (options.includeRingBeam) {
        // 外环节点作为环梁内弦；支座（如需要）移到环梁下弦。
        RingBeamProfile profile = options.ringBeam;
        if (profile.name.trimmed().isEmpty()) {
            profile.name = QStringLiteral("%1 Ring Beam").arg(options.name);
        }
        profile.includeSupports = wantSupports;
        if (profile.supportMode.trimmed().isEmpty()
            || profile.supportMode.trimmed().toLower() == QStringLiteral("none")) {
            profile.supportMode = QStringLiteral("bottom_chord");
        }
        const RingBeamAttachResult attach = attachRingBeam(model, outer, profile);
        if (attach.ok) {
            result.ringBeamNodeIds = attach.nodeIds;
            result.nodeIds.insert(result.nodeIds.end(), attach.nodeIds.begin(), attach.nodeIds.end());
            result.subnodeIds.insert(result.subnodeIds.end(), attach.subnodeIds.begin(), attach.subnodeIds.end());
            result.ringBeamBeamElementIds.insert(result.ringBeamBeamElementIds.end(),
                                                 attach.chordBeamElementIds.begin(), attach.chordBeamElementIds.end());
            result.ringBeamBeamElementIds.insert(result.ringBeamBeamElementIds.end(),
                                                 attach.frameBeamElementIds.begin(), attach.frameBeamElementIds.end());
            result.ringBeamBeamElementIds.insert(result.ringBeamBeamElementIds.end(),
                                                 attach.webBeamElementIds.begin(), attach.webBeamElementIds.end());
            result.supportConstraintIds.insert(result.supportConstraintIds.end(),
                                               attach.supportConstraintIds.begin(), attach.supportConstraintIds.end());
            beamGroups.add(QStringLiteral("环梁弦杆"), attach.chordBeamElementIds);
            beamGroups.add(QStringLiteral("环梁横隔"), attach.frameBeamElementIds);
            beamGroups.add(QStringLiteral("环梁腹杆"), attach.webBeamElementIds);
        } else {
            appendCreationError(attach.message);
        }
    } else if (wantSupports) {
        std::set<int> supportedSubnodes;
        for (int sector = 0; sector < sectors; ++sector) {
            const int subnodeId = outer[static_cast<std::size_t>(sector)];
            if (subnodeId <= 0 || !supportedSubnodes.insert(subnodeId).second) {
                continue;
            }
            const int constraintId = model.addSupportConstraint(
                QStringLiteral("%1 Outer Ring Support %2").arg(options.name).arg(sector),
                subnodeId,
                {true, true, true},
                QVector3D(0.0f, 0.0f, 0.0f));
            if (constraintId > 0) {
                result.supportConstraintIds.push_back(constraintId);
            }
        }
    }

    auto applyLineSection = [&model](const std::vector<int>& ids,
                                     const QString& sectionLibraryKind,
                                     const QString& sectionName,
                                     const QJsonObject& sectionParameters) {
        if (sectionLibraryKind.trimmed().isEmpty()
            && sectionName.trimmed().isEmpty()
            && sectionParameters.isEmpty()) {
            return;
        }
        for (int id : ids) {
            model.setLineElementSection(id, sectionLibraryKind, sectionName, sectionParameters);
        }
    };
    applyLineSection(result.upperRadialCableElementIds,
                     options.cableSectionLibraryKind, options.cableSectionName, options.cableSectionParameters);
    applyLineSection(result.lowerRadialCableElementIds,
                     options.cableSectionLibraryKind, options.cableSectionName, options.cableSectionParameters);
    applyLineSection(result.ringCableElementIds,
                     options.cableSectionLibraryKind, options.cableSectionName, options.cableSectionParameters);
    applyLineSection(result.strutElementIds,
                     options.strutSectionLibraryKind, options.strutSectionName, options.strutSectionParameters);

    const int cableCount = static_cast<int>(result.upperRadialCableElementIds.size()
                                            + result.lowerRadialCableElementIds.size()
                                            + result.ringCableElementIds.size());
    result.ok = creationErrors.empty()
                && !result.subnodeIds.empty()
                && cableCount > 0
                && !result.strutElementIds.empty();
    result.message = result.ok
                         ? QStringLiteral("Spoke cable truss template created.")
                         : (creationErrors.empty()
                                ? QStringLiteral("No valid cable truss members were created.")
                                : creationErrors.front());
    QJsonArray groupSummary;
    elementGroups.apply(model, &groupSummary);
    beamGroups.apply(model, &groupSummary);
    result.data.insert(QStringLiteral("groups"), groupSummary);
    if (result.ok && options.equilibriumMode != CableEquilibriumMode::None) {
        // 外环节点按刚性压环锚固（支座或环梁内弦都在这里）。
        CableTemplateEquilibriumRequest request;
        request.mode = options.equilibriumMode;
        request.families = {{QStringLiteral("upper_radial"), result.upperRadialCableElementIds},
                            {QStringLiteral("lower_radial"), result.lowerRadialCableElementIds},
                            {QStringLiteral("ring"), result.ringCableElementIds},
                            {QStringLiteral("strut"), result.strutElementIds}};
        request.anchorSubnodeIds = outer;
        request.horizontalForceChains = std::move(radialChains);
        request.symmetry = CableTemplateSymmetry::MirrorXY;
        request.maxCableForce = options.maxCableForce;
        result.equilibrium = solveCableTemplateEquilibrium(model, request);
    }
    result.data.insert(QStringLiteral("template"), QStringLiteral("spoke_cable_truss"));
    result.data.insert(QStringLiteral("name"), options.name);
    result.data.insert(QStringLiteral("outerSemiAxisX"), options.outerSemiAxisX);
    result.data.insert(QStringLiteral("outerSemiAxisY"), options.outerSemiAxisY);
    result.data.insert(QStringLiteral("innerSemiAxisX"), options.innerSemiAxisX);
    result.data.insert(QStringLiteral("innerSemiAxisY"), options.innerSemiAxisY);
    result.data.insert(QStringLiteral("spanX"), 2.0 * options.outerSemiAxisX);
    result.data.insert(QStringLiteral("spanY"), 2.0 * options.outerSemiAxisY);
    result.data.insert(QStringLiteral("sectorCount"), options.sectorCount);
    result.data.insert(QStringLiteral("radialDivisions"), options.radialDivisions);
    result.data.insert(QStringLiteral("innerRingDepth"), options.innerRingDepth);
    result.data.insert(QStringLiteral("outerRingHeight"), options.outerRingHeight);
    result.data.insert(QStringLiteral("innerRingHeight"), options.innerRingHeight);
    result.data.insert(QStringLiteral("saddleHeight"), options.saddleHeight);
    result.data.insert(QStringLiteral("upperSag"), options.upperSag);
    result.data.insert(QStringLiteral("lowerSag"), options.lowerSag);
    result.data.insert(QStringLiteral("initialForce"), options.initialForce);
    result.data.insert(QStringLiteral("upperRadialForce"), options.upperRadialForce);
    result.data.insert(QStringLiteral("lowerRadialForce"), options.lowerRadialForce);
    result.data.insert(QStringLiteral("ringCableForce"), options.ringCableForce);
    result.data.insert(QStringLiteral("cableSectionLibraryKind"), options.cableSectionLibraryKind);
    result.data.insert(QStringLiteral("cableSectionName"), options.cableSectionName);
    result.data.insert(QStringLiteral("cableSectionParameters"), options.cableSectionParameters);
    result.data.insert(QStringLiteral("strutSectionLibraryKind"), options.strutSectionLibraryKind);
    result.data.insert(QStringLiteral("strutSectionName"), options.strutSectionName);
    result.data.insert(QStringLiteral("strutSectionParameters"), options.strutSectionParameters);
    result.data.insert(QStringLiteral("equilibriumMode"), cableEquilibriumModeKey(options.equilibriumMode));
    result.data.insert(QStringLiteral("maxCableForce"), options.maxCableForce);
    if (result.equilibrium.attempted()) {
        result.data.insert(QStringLiteral("equilibrium"), result.equilibrium.toJson());
    }
    result.data.insert(QStringLiteral("nodeCount"), static_cast<int>(result.nodeIds.size()));
    result.data.insert(QStringLiteral("subnodeCount"), static_cast<int>(result.subnodeIds.size()));
    result.data.insert(QStringLiteral("cableElementCount"), cableCount);
    result.data.insert(QStringLiteral("upperRadialCableCount"), static_cast<int>(result.upperRadialCableElementIds.size()));
    result.data.insert(QStringLiteral("lowerRadialCableCount"), static_cast<int>(result.lowerRadialCableElementIds.size()));
    result.data.insert(QStringLiteral("ringCableCount"), static_cast<int>(result.ringCableElementIds.size()));
    result.data.insert(QStringLiteral("strutElementCount"), static_cast<int>(result.strutElementIds.size()));
    result.data.insert(QStringLiteral("supportCount"), static_cast<int>(result.supportConstraintIds.size()));
    result.data.insert(QStringLiteral("includeRingBeam"), options.includeRingBeam);
    result.data.insert(QStringLiteral("ringBeamNodeCount"), static_cast<int>(result.ringBeamNodeIds.size()));
    result.data.insert(QStringLiteral("ringBeamBeamElementCount"), static_cast<int>(result.ringBeamBeamElementIds.size()));
    result.data.insert(QStringLiteral("createdRingBeamNodeIds"), idsToJson(result.ringBeamNodeIds));
    result.data.insert(QStringLiteral("createdRingBeamBeamElementIds"), idsToJson(result.ringBeamBeamElementIds));
    result.data.insert(QStringLiteral("createdNodeIds"), idsToJson(result.nodeIds));
    result.data.insert(QStringLiteral("createdSubnodeIds"), idsToJson(result.subnodeIds));
    result.data.insert(QStringLiteral("createdUpperRadialCableElementIds"), idsToJson(result.upperRadialCableElementIds));
    result.data.insert(QStringLiteral("createdLowerRadialCableElementIds"), idsToJson(result.lowerRadialCableElementIds));
    result.data.insert(QStringLiteral("createdRingCableElementIds"), idsToJson(result.ringCableElementIds));
    result.data.insert(QStringLiteral("createdStrutElementIds"), idsToJson(result.strutElementIds));
    result.data.insert(QStringLiteral("createdSupportConstraintIds"), idsToJson(result.supportConstraintIds));
    if (!creationErrors.empty()) {
        QJsonArray errors;
        for (const QString& error : creationErrors) {
            errors.push_back(error);
        }
        result.data.insert(QStringLiteral("errors"), errors);
    }
    return result;
}

} // namespace gt::templates
