#include "io/TxtModelFileService.h"
#include "analysis/BeamBending.h"

#include <QFile>
#include <QJsonDocument>
#include <QHash>
#include <QSaveFile>
#include <QSet>
#include <QStringList>
#include <QTextStream>
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <vector>

#include "math/LinearAlgebra.h"

namespace {

constexpr float kFloatEpsilon = 1.0e-6f;

struct ParsedSubnodeRecord {
    int id = 0;
    int ownerNodeId = 0;
    QVector3D worldCoord = QVector3D(0.0f, 0.0f, 0.0f);
    gt::math::Vector3 preciseWorldCoord = gt::math::Vector3::Zero();
};

struct ParsedNodeRecord {
    int id = 0;
    int nodeType = 1;
    std::vector<int> subnodeIds;
    float mass = 0.0f;
};

struct ParsedElementRecord {
    int id = 0;
    int rawType = 1;
    int renderType = 0;
    double stiffness = 0.0;
    double forceValue = 0.0;
    double restLength = 0.0;
    double rhoOverE = 0.0;
    double elasticModulus = 2.06e11;
    double area = 0.0;
    double density = 0.0;
    std::vector<int> subnodeIds;
};

struct ParsedBeamElementRecord {
    int id = 0;
    int startSubnodeId = 0;
    int endSubnodeId = 0;
    double elasticModulus = 2.06e11;
    double area = 1.0e-4;
    double inertiaY = 1.0e-8;
    double inertiaZ = 1.0e-8;
    double torsionConstant = 1.0e-8;
    double density = 0.0;
    double poissonRatio = 0.3;
    double shearFactorY = 1.0;
    double shearFactorZ = 1.0;
    bool enabled = true;
    gt::math::Vector3 localYHint = gt::math::Vector3(0.0, 0.0, 1.0);
    gt::math::Vector3 referenceStart =
        gt::math::Vector3::Constant(std::numeric_limits<double>::quiet_NaN());
    gt::math::Vector3 referenceEnd =
        gt::math::Vector3::Constant(std::numeric_limits<double>::quiet_NaN());
};

struct ParsedLoadGroupRecord {
    int id = 0;
    QString name;
};

struct ParsedLoadRecord {
    int id = 0;
    int targetSubnodeId = 0;
    QVector3D force = QVector3D(0.0f, 0.0f, 0.0f);
    gt::math::Vector3 preciseForce = gt::math::Vector3::Zero();
    int groupId = 0;
};

struct ParsedConstraintRecord {
    int id = 0;
    int rawType = 0;
    std::vector<int> subnodeIds;
    double ratio = 0.0;
    gt::model::JointStiffness stiffness;
    std::array<bool, 3> fixedTranslations = {false, false, false};
    QVector3D prescribedTranslation = QVector3D(0.0f, 0.0f, 0.0f);
    gt::math::Vector3 precisePrescribedTranslation = gt::math::Vector3::Zero();
};

QString trimAndCollapse(const QString& line) {
    return line.simplified();
}

QStringList splitTokens(const QString& line) {
    const QString collapsed = trimAndCollapse(line);
    if (collapsed.isEmpty()) {
        return {};
    }
    return collapsed.split(QLatin1Char(' '), Qt::SkipEmptyParts);
}

bool tryReadInt(const QString& token, int* value) {
    if (value == nullptr) {
        return false;
    }
    bool ok = false;
    const int parsed = token.toInt(&ok);
    if (!ok) {
        const double asDouble = token.toDouble(&ok);
        if (!ok || !std::isfinite(asDouble)) {
            return false;
        }
        *value = static_cast<int>(std::llround(asDouble));
        return true;
    }
    *value = parsed;
    return true;
}

bool tryReadDouble(const QString& token, double* value) {
    if (value == nullptr) {
        return false;
    }
    bool ok = false;
    const double parsed = token.toDouble(&ok);
    if (!ok || !std::isfinite(parsed)) {
        return false;
    }
    *value = parsed;
    return true;
}

int readIntOrDefault(const QStringList& tokens, qsizetype index, int defaultValue = 0) {
    if (index < 0 || index >= tokens.size()) {
        return defaultValue;
    }
    int value = defaultValue;
    return tryReadInt(tokens.at(index), &value) ? value : defaultValue;
}

double readDoubleOrDefault(const QStringList& tokens, qsizetype index, double defaultValue = 0.0) {
    if (index < 0 || index >= tokens.size()) {
        return defaultValue;
    }
    double value = defaultValue;
    return tryReadDouble(tokens.at(index), &value) ? value : defaultValue;
}

QString formatNumber(double value) {
    if (!std::isfinite(value)) {
        return QStringLiteral("0");
    }
    if (std::abs(value) < 1.0e-14) {
        value = 0.0;
    }
    return QString::number(value, 'g', 16);
}

QString joinNumericRow(const std::vector<double>& values) {
    QStringList tokens;
    tokens.reserve(static_cast<qsizetype>(values.size()));
    for (double value : values) {
        tokens.push_back(formatNumber(value));
    }
    return tokens.join(QLatin1Char(' '));
}

QString encodeInlineText(QString text) {
    text = text.simplified();
    if (text.isEmpty()) {
        return QStringLiteral("unnamed");
    }
    return text.replace(QLatin1Char(' '), QLatin1Char('_'));
}

QString decodeInlineText(const QStringList& tokens, qsizetype startIndex, const QString& defaultValue) {
    if (startIndex >= tokens.size()) {
        return defaultValue;
    }
    QString text = tokens.mid(startIndex).join(QLatin1Char(' '));
    text.replace(QLatin1Char('_'), QLatin1Char(' '));
    text = text.simplified();
    return text.isEmpty() ? defaultValue : text;
}

QString defaultNodeName(int nodeId, int nodeType) {
    switch (nodeType) {
    case 0:
        return QStringLiteral("Node %1").arg(nodeId);
    case 2:
        return QStringLiteral("Free %1").arg(nodeId);
    default:
        return QStringLiteral("RB-%1").arg(nodeId);
    }
}

QString nodeKindFromType(int nodeType) {
    switch (nodeType) {
    case 0:
        return QStringLiteral("Single node");
    case 2:
        return QStringLiteral("Free node");
    default:
        return QStringLiteral("Rigid body");
    }
}

int nodeTypeFromKind(const gt::model::GeneralizedNode& node) {
    const QString kind = node.kind.trimmed().toLower();
    if (kind.contains(QStringLiteral("free"))) {
        return 2;
    }
    if (kind.contains(QStringLiteral("single")) || node.subnodes.size() <= 1) {
        return 0;
    }
    return 1;
}

QString defaultSubnodeName(const ParsedNodeRecord& nodeRecord, int oneBasedIndex) {
    if (nodeRecord.nodeType == 0) {
        return QStringLiteral("P%1").arg(oneBasedIndex);
    }
    return QStringLiteral("S%1").arg(oneBasedIndex);
}

QString elementRoleFromCode(int renderType) {
    return renderType == 1 ? QStringLiteral("Strut") : QStringLiteral("Cable");
}

int elementRoleCode(const QString& role) {
    return role.trimmed().compare(QStringLiteral("Strut"), Qt::CaseInsensitive) == 0 ? 1 : 0;
}

QString defaultElementName(int elementId, int renderType) {
    return renderType == 1
               ? QStringLiteral("Strut %1").arg(elementId)
               : QStringLiteral("Cable %1").arg(elementId);
}

bool hasSupportDefinition(const ParsedConstraintRecord& record) {
    return record.fixedTranslations[0] || record.fixedTranslations[1] || record.fixedTranslations[2]
           || record.prescribedTranslation.lengthSquared() > kFloatEpsilon;
}

int normalizeConstraintType(const ParsedConstraintRecord& record) {
    const int anchorCount = static_cast<int>(record.subnodeIds.size());
    const bool supportDefinition = hasSupportDefinition(record);

    switch (record.rawType) {
    case 1:
        if (supportDefinition && anchorCount <= 1) {
            return 1;
        }
        return anchorCount == 2 ? 3 : 1;
    case 2:
        return 2;
    case 3:
        return anchorCount == 2 ? 3 : 4;
    case 4:
        return anchorCount == 7 ? 5 : 4;
    case 5:
        return anchorCount <= 1 ? 1 : 5;
    default:
        return supportDefinition && anchorCount <= 1 ? 1 : record.rawType;
    }
}

QString constraintTypeString(int normalizedType) {
    switch (normalizedType) {
    case 1:
        return QStringLiteral("Support");
    case 2:
        return QStringLiteral("Revolute");
    case 3:
        return QStringLiteral("Spherical");
    case 4:
        return QStringLiteral("Cylindrical");
    case 5:
        return QStringLiteral("Prismatic");
    default:
        return QStringLiteral("Constraint");
    }
}

QString defaultConstraintName(int constraintId, int normalizedType) {
    QString prefix = QStringLiteral("Constraint");
    switch (normalizedType) {
    case 1:
        prefix = QStringLiteral("Support");
        break;
    case 2:
        prefix = QStringLiteral("Revolute");
        break;
    case 3:
        prefix = QStringLiteral("Spherical");
        break;
    case 4:
        prefix = QStringLiteral("Cylindrical");
        break;
    case 5:
        prefix = QStringLiteral("Prismatic");
        break;
    default:
        break;
    }
    return QStringLiteral("%1 %2").arg(prefix).arg(constraintId);
}

int constraintRawTypeFromString(const QString& type) {
    const QString key = type.trimmed().toLower();
    if (key == QStringLiteral("support")) {
        return 1;
    }
    if (key == QStringLiteral("revolute")) {
        return 2;
    }
    if (key == QStringLiteral("spherical")) {
        return 3;
    }
    if (key == QStringLiteral("cylindrical")) {
        return 4;
    }
    if (key == QStringLiteral("prismatic")) {
        return 5;
    }
    return 0;
}

bool isSelfWeightGroupName(const QString& name) {
    return name.trimmed().compare(QStringLiteral("self-weight"), Qt::CaseInsensitive) == 0;
}

void writeSectionHeader(QTextStream& stream, const QString& name) {
    stream << '[' << name << ']' << '\n';
}

bool parseSubnodeRecord(const QStringList& tokens, ParsedSubnodeRecord* record, QString* errorMessage) {
    if (record == nullptr) {
        return false;
    }
    if (tokens.size() < 5) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("SUBNODES row must contain at least 5 numeric values.");
        }
        return false;
    }
    record->id = readIntOrDefault(tokens, 0, 0);
    record->ownerNodeId = readIntOrDefault(tokens, 1, 0);
    record->worldCoord = QVector3D(static_cast<float>(readDoubleOrDefault(tokens, 2, 0.0)),
                                   static_cast<float>(readDoubleOrDefault(tokens, 3, 0.0)),
                                   static_cast<float>(readDoubleOrDefault(tokens, 4, 0.0)));
    record->preciseWorldCoord = gt::math::Vector3(readDoubleOrDefault(tokens, 2, 0.0),
                                                  readDoubleOrDefault(tokens, 3, 0.0),
                                                  readDoubleOrDefault(tokens, 4, 0.0));
    if (record->id <= 0 || record->ownerNodeId <= 0) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("SUBNODES row contains an invalid id or owner id.");
        }
        return false;
    }
    return true;
}

bool parseNodeRecord(const QStringList& tokens, ParsedNodeRecord* record, QString* errorMessage) {
    if (record == nullptr) {
        return false;
    }
    if (tokens.size() < 3) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("NODES row must contain at least 3 numeric values.");
        }
        return false;
    }
    record->id = readIntOrDefault(tokens, 0, 0);
    record->nodeType = readIntOrDefault(tokens, 1, 1);
    const int subnodeCount = readIntOrDefault(tokens, 2, 0);
    if (record->id <= 0 || subnodeCount < 0) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("NODES row contains an invalid node id or subnode count.");
        }
        return false;
    }
    if (tokens.size() < 3 + subnodeCount) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("NODES row does not contain enough subnode ids.");
        }
        return false;
    }
    record->subnodeIds.clear();
    record->subnodeIds.reserve(static_cast<std::size_t>(subnodeCount));
    for (int idx = 0; idx < subnodeCount; ++idx) {
        const int subnodeId = readIntOrDefault(tokens, 3 + idx, 0);
        if (subnodeId > 0) {
            record->subnodeIds.push_back(subnodeId);
        }
    }
    record->mass = static_cast<float>(readDoubleOrDefault(tokens, 3 + subnodeCount, 0.0));
    return true;
}

bool parseElementRecord(const QStringList& tokens, ParsedElementRecord* record, QString* errorMessage) {
    if (record == nullptr) {
        return false;
    }
    if (tokens.size() < 6) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("ELEMENTS row must contain at least 6 numeric values.");
        }
        return false;
    }

    record->id = readIntOrDefault(tokens, 0, 0);
    record->rawType = readIntOrDefault(tokens, 1, 1);
    record->renderType = readIntOrDefault(tokens, 2, 0);
    const double param1 = readDoubleOrDefault(tokens, 3, 0.0);
    const double param2 = readDoubleOrDefault(tokens, 4, 0.0);
    if (record->id <= 0) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("ELEMENTS row contains an invalid element id.");
        }
        return false;
    }

    int subnodeCount = 0;
    qsizetype sequenceStartIndex = 6;
    record->stiffness = 0.0;
    record->forceValue = 0.0;
    if (record->rawType == 0) {
        const int candidateCount = readIntOrDefault(tokens, 6, -1);
        const bool newFormat = candidateCount >= 0 && tokens.size() >= 8 + candidateCount - 1;
        if (newFormat) {
            subnodeCount = candidateCount;
            record->stiffness = readDoubleOrDefault(tokens, 5, 0.0);
            sequenceStartIndex = 7;
        } else {
            subnodeCount = readIntOrDefault(tokens, 5, 0);
            sequenceStartIndex = 6;
        }
        record->forceValue = param1;
    } else {
        subnodeCount = readIntOrDefault(tokens, 5, 0);
        sequenceStartIndex = 6;
        record->stiffness = param1;
    }

    if (subnodeCount < 0 || tokens.size() < sequenceStartIndex + subnodeCount) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("ELEMENTS row does not contain enough subnode ids.");
        }
        return false;
    }
    record->subnodeIds.clear();
    record->subnodeIds.reserve(static_cast<std::size_t>(subnodeCount));
    for (int idx = 0; idx < subnodeCount; ++idx) {
        const int subnodeId = readIntOrDefault(tokens, sequenceStartIndex + idx, 0);
        if (subnodeId > 0) {
            record->subnodeIds.push_back(subnodeId);
        }
    }
    record->restLength = param2;
    record->rhoOverE = readDoubleOrDefault(tokens, sequenceStartIndex + subnodeCount, 0.0);
    return true;
}

bool parseBeamElementRecord(const QStringList& tokens,
                            ParsedBeamElementRecord* record,
                            QString* errorMessage) {
    if (record == nullptr) {
        return false;
    }
    if (tokens.size() < 9) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("BEAM_ELEMENTS row must contain at least 9 values: id start end E A Iy Iz J nu.");
        }
        return false;
    }

    record->id = readIntOrDefault(tokens, 0, 0);
    record->startSubnodeId = readIntOrDefault(tokens, 1, 0);
    record->endSubnodeId = readIntOrDefault(tokens, 2, 0);
    record->elasticModulus = readDoubleOrDefault(tokens, 3, 2.06e11);
    record->area = readDoubleOrDefault(tokens, 4, 1.0e-4);
    record->inertiaY = readDoubleOrDefault(tokens, 5, 1.0e-8);
    record->inertiaZ = readDoubleOrDefault(tokens, 6, 1.0e-8);
    record->torsionConstant = readDoubleOrDefault(tokens, 7, 1.0e-8);
    record->poissonRatio = readDoubleOrDefault(tokens, 8, 0.3);
    qsizetype enabledIndex = 10;
    qsizetype localYStart = 11;
    if (tokens.size() > 9) {
        double parsedDensity = 0.0;
        if (tryReadDouble(tokens.at(9), &parsedDensity)) {
            record->density = parsedDensity;
            enabledIndex = 11;
            localYStart = 12;
        }
    }
    record->shearFactorY = readDoubleOrDefault(tokens, localYStart + 9, 1.0);
    record->shearFactorZ = readDoubleOrDefault(tokens, localYStart + 10, 1.0);
    record->enabled = readIntOrDefault(tokens, enabledIndex, 1) != 0;

    if (record->id <= 0 || record->startSubnodeId <= 0 || record->endSubnodeId <= 0
        || record->startSubnodeId == record->endSubnodeId) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("BEAM_ELEMENTS row contains an invalid id or endpoint.");
        }
        return false;
    }

    if (tokens.size() >= localYStart + 3) {
        record->localYHint = gt::math::Vector3(readDoubleOrDefault(tokens, localYStart, 0.0),
                                               readDoubleOrDefault(tokens, localYStart + 1, 0.0),
                                               readDoubleOrDefault(tokens, localYStart + 2, 1.0));
    }
    const qsizetype referenceStart = localYStart + 3;
    if (tokens.size() >= referenceStart + 6) {
        record->referenceStart = gt::math::Vector3(readDoubleOrDefault(tokens, referenceStart, 0.0),
                                                   readDoubleOrDefault(tokens, referenceStart + 1, 0.0),
                                                   readDoubleOrDefault(tokens, referenceStart + 2, 0.0));
        record->referenceEnd = gt::math::Vector3(readDoubleOrDefault(tokens, referenceStart + 3, 0.0),
                                                 readDoubleOrDefault(tokens, referenceStart + 4, 0.0),
                                                 readDoubleOrDefault(tokens, referenceStart + 5, 0.0));
    }
    return true;
}

bool parseLoadGroupRecord(const QStringList& tokens, ParsedLoadGroupRecord* record, QString* errorMessage) {
    if (record == nullptr) {
        return false;
    }
    if (tokens.isEmpty()) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("LOAD_GROUPS row must contain at least one value.");
        }
        return false;
    }
    record->id = readIntOrDefault(tokens, 0, 0);
    record->name = decodeInlineText(tokens, 1, QStringLiteral("load group %1").arg(record->id));
    if (record->id <= 0) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("LOAD_GROUPS row contains an invalid group id.");
        }
        return false;
    }
    return true;
}

bool parseLoadRecord(const QStringList& tokens, ParsedLoadRecord* record, QString* errorMessage) {
    if (record == nullptr) {
        return false;
    }
    if (tokens.size() < 5) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("LOADS row must contain at least 5 numeric values.");
        }
        return false;
    }
    record->id = readIntOrDefault(tokens, 0, 0);
    record->targetSubnodeId = readIntOrDefault(tokens, 1, 0);
    record->force = QVector3D(static_cast<float>(readDoubleOrDefault(tokens, 2, 0.0)),
                              static_cast<float>(readDoubleOrDefault(tokens, 3, 0.0)),
                              static_cast<float>(readDoubleOrDefault(tokens, 4, 0.0)));
    record->preciseForce = gt::math::Vector3(readDoubleOrDefault(tokens, 2, 0.0),
                                             readDoubleOrDefault(tokens, 3, 0.0),
                                             readDoubleOrDefault(tokens, 4, 0.0));
    record->groupId = readIntOrDefault(tokens, 5, 0);
    if (record->id <= 0 || record->targetSubnodeId <= 0) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("LOADS row contains an invalid load id or target subnode id.");
        }
        return false;
    }
    return true;
}

bool parseConstraintRecord(const QStringList& tokens, ParsedConstraintRecord* record, QString* errorMessage) {
    if (record == nullptr) {
        return false;
    }
    if (tokens.size() < 2) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("CONSTRAINTS row must contain at least 2 numeric values.");
        }
        return false;
    }
    record->id = readIntOrDefault(tokens, 0, 0);
    record->rawType = readIntOrDefault(tokens, 1, 0);
    if (record->id <= 0) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("CONSTRAINTS row contains an invalid constraint id.");
        }
        return false;
    }
    record->subnodeIds.clear();
    for (int idx = 0; idx < 7; ++idx) {
        const int subnodeId = readIntOrDefault(tokens, 2 + idx, 0);
        if (subnodeId > 0) {
            record->subnodeIds.push_back(subnodeId);
        }
    }
    record->ratio = readDoubleOrDefault(tokens, 9, 0.0);
    record->stiffness.sliding = readDoubleOrDefault(tokens, 16, 0.0);
    record->stiffness.rotational = readDoubleOrDefault(tokens, 17, 0.0);
    record->fixedTranslations = {
        readIntOrDefault(tokens, 10, 0) != 0,
        readIntOrDefault(tokens, 11, 0) != 0,
        readIntOrDefault(tokens, 12, 0) != 0
    };
    record->prescribedTranslation = QVector3D(static_cast<float>(readDoubleOrDefault(tokens, 13, 0.0)),
                                              static_cast<float>(readDoubleOrDefault(tokens, 14, 0.0)),
                                              static_cast<float>(readDoubleOrDefault(tokens, 15, 0.0)));
    record->precisePrescribedTranslation = gt::math::Vector3(readDoubleOrDefault(tokens, 13, 0.0),
                                                             readDoubleOrDefault(tokens, 14, 0.0),
                                                             readDoubleOrDefault(tokens, 15, 0.0));
    return true;
}

} // namespace

namespace gt::io {

bool TxtModelFileService::saveGuiModel(const QString& filePath,
                                       const gt::model::GuiModel& guiModel,
                                       QString* errorMessage) {
    for (const auto& element : guiModel.elements()) {
        if (gt::model::isMembraneElement(element)) {
            if (errorMessage != nullptr) {
                *errorMessage = QStringLiteral("Legacy TXT export does not support membrane elements. Please export this model as a .cgcs file instead.");
            }
            return false;
        }
    }
    QSaveFile file(filePath);
    if (!file.open(QIODevice::WriteOnly | QIODevice::Text)) {
        if (errorMessage != nullptr) {
            *errorMessage = file.errorString();
        }
        return false;
    }

    QTextStream stream(&file);
    stream.setEncoding(QStringConverter::Utf8);
    stream << "GTM_MODEL 2\n\n";

    writeSectionHeader(stream, QStringLiteral("SUBNODES"));
    for (const auto& node : guiModel.generalizedNodes()) {
        for (const auto& subnode : node.subnodes) {
            stream << joinNumericRow({
                static_cast<double>(subnode.id),
                static_cast<double>(node.id),
                subnode.preciseLocalCoord(0),
                subnode.preciseLocalCoord(1),
                subnode.preciseLocalCoord(2)
            }) << '\n';
        }
    }
    stream << '\n';

    writeSectionHeader(stream, QStringLiteral("NODES"));
    for (const auto& node : guiModel.generalizedNodes()) {
        std::vector<double> row;
        row.reserve(5 + node.subnodes.size());
        row.push_back(static_cast<double>(node.id));
        row.push_back(static_cast<double>(nodeTypeFromKind(node)));
        row.push_back(static_cast<double>(node.subnodes.size()));
        for (const auto& subnode : node.subnodes) {
            row.push_back(static_cast<double>(subnode.id));
        }
        row.push_back(static_cast<double>(node.mass));
        stream << joinNumericRow(row) << '\n';
    }
    stream << '\n';

    writeSectionHeader(stream, QStringLiteral("ELEMENTS"));
    for (const auto& element : guiModel.elements()) {
        std::vector<double> row;
        row.push_back(static_cast<double>(element.id));
        row.push_back(static_cast<double>(element.analysisType));
        row.push_back(static_cast<double>(elementRoleCode(element.role)));
        if (element.analysisType == 0) {
            row.push_back(element.forceValue);
            row.push_back(element.restLength);
            row.push_back(element.stiffness);
            row.push_back(static_cast<double>(element.subnodeIds.size()));
        } else {
            row.push_back(element.stiffness);
            row.push_back(element.restLength);
            row.push_back(static_cast<double>(element.subnodeIds.size()));
        }
        for (int subnodeId : element.subnodeIds) {
            row.push_back(static_cast<double>(subnodeId));
        }
        if (std::abs(element.rhoOverE) > 1.0e-14) {
            row.push_back(element.rhoOverE);
        }
        stream << joinNumericRow(row) << '\n';
    }
    stream << '\n';

    writeSectionHeader(stream, QStringLiteral("BEAM_ELEMENTS"));
    for (const auto& beamElement : guiModel.beamElements()) {
        std::vector<double> row;
        row.reserve(20);
        row.push_back(static_cast<double>(beamElement.id));
        row.push_back(static_cast<double>(beamElement.startSubnodeId));
        row.push_back(static_cast<double>(beamElement.endSubnodeId));
        row.push_back(beamElement.elasticModulus);
        row.push_back(beamElement.area);
        row.push_back(beamElement.inertiaY);
        row.push_back(beamElement.inertiaZ);
        row.push_back(beamElement.torsionConstant);
        row.push_back(beamElement.poissonRatio);
        row.push_back(beamElement.density);
        const auto factors = gt::analysis::beamShearFactors(beamElement);
        stream << joinNumericRow(row) << ' '
               << encodeInlineText(beamElement.formulation) << ' '
               << (beamElement.enabled ? 1 : 0) << ' '
               << joinNumericRow({
                      beamElement.localYHint(0),
                      beamElement.localYHint(1),
                      beamElement.localYHint(2),
                      beamElement.referenceStart(0),
                      beamElement.referenceStart(1),
                      beamElement.referenceStart(2),
                      beamElement.referenceEnd(0),
                      beamElement.referenceEnd(1),
                      beamElement.referenceEnd(2),
                      factors.alongY,
                      factors.alongZ
                  }) << '\n';
    }
    stream << '\n';

    writeSectionHeader(stream, QStringLiteral("LOAD_GROUPS"));
    for (const auto& group : guiModel.loadGroups()) {
        stream << formatNumber(static_cast<double>(group.id)) << ' ' << encodeInlineText(group.name) << '\n';
    }
    stream << '\n';

    writeSectionHeader(stream, QStringLiteral("LOADS"));
    for (const auto& load : guiModel.loads()) {
        stream << joinNumericRow({
            static_cast<double>(load.id),
            static_cast<double>(load.targetSubnodeId),
            load.preciseForce(0),
            load.preciseForce(1),
            load.preciseForce(2),
            static_cast<double>(load.groupId)
        }) << '\n';
    }
    stream << '\n';

    writeSectionHeader(stream, QStringLiteral("CONSTRAINTS"));
    const bool writeStiffness = std::any_of(guiModel.constraints().begin(), guiModel.constraints().end(),
        [](const auto& c) { return c.stiffness.sliding > 0.0 || c.stiffness.rotational > 0.0; });
    for (const auto& constraint : guiModel.constraints()) {
        std::vector<double> row;
        row.push_back(static_cast<double>(constraint.id));
        row.push_back(static_cast<double>(constraintRawTypeFromString(constraint.type)));
        for (int idx = 0; idx < 7; ++idx) {
            const int subnodeId = idx < static_cast<int>(constraint.subnodeIds.size())
                                      ? constraint.subnodeIds[static_cast<std::size_t>(idx)]
                                      : 0;
            row.push_back(static_cast<double>(subnodeId));
        }
        const bool ratioConstraint =
            constraint.type.trimmed().compare(QStringLiteral("Cylindrical"), Qt::CaseInsensitive) == 0
            || constraint.type.trimmed().compare(QStringLiteral("Prismatic"), Qt::CaseInsensitive) == 0;
        row.push_back(ratioConstraint ? constraint.ratio : 0.0);
        row.push_back(constraint.fixedTranslations[0] ? 1.0 : 0.0);
        row.push_back(constraint.fixedTranslations[1] ? 1.0 : 0.0);
        row.push_back(constraint.fixedTranslations[2] ? 1.0 : 0.0);
        row.push_back(constraint.precisePrescribedTranslation(0));
        row.push_back(constraint.precisePrescribedTranslation(1));
        row.push_back(constraint.precisePrescribedTranslation(2));
        if (writeStiffness) {
            row.push_back(constraint.stiffness.sliding);
            row.push_back(constraint.stiffness.rotational);
        }
        stream << joinNumericRow(row) << '\n';
    }
    stream << '\n';

    // Keep the legacy numeric rows intact. The optional section uses the same
    // trajectory format as .cgcs and retains rotation restraints on motor bases.
    const bool hasMotors = std::any_of(guiModel.constraints().begin(), guiModel.constraints().end(),
                                       [](const auto& joint) { return !joint.motors.empty(); });
    if (hasMotors) {
        writeSectionHeader(stream, QStringLiteral("JOINT_PARAMETERS"));
        for (const auto& joint : guiModel.constraints()) {
            QJsonObject data{{"id", joint.id}};
            if (!joint.motors.empty())
                data["motors"] = gt::model::jointMotorsToJson(joint.motors);
            if (joint.fixedRotations != std::array<bool, 3>{}) {
                QJsonArray rotation;
                for (int k = 0; k < 3; ++k)
                    rotation.append(joint.fixedRotations[k] ? QJsonValue(joint.precisePrescribedRotation(k))
                                                            : QJsonValue(QJsonValue::Null));
                data["rotation"] = rotation;
            }
            if (data.size() > 1)
                stream << QJsonDocument(data).toJson(QJsonDocument::Compact) << '\n';
        }
        stream << '\n';
    }

    writeSectionHeader(stream, QStringLiteral("ANALYSIS_TASKS"));
    stream << '\n';

    stream.flush();
    if (stream.status() != QTextStream::Ok) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("Failed while writing TXT model file.");
        }
        return false;
    }
    if (!file.commit()) {
        if (errorMessage != nullptr) {
            *errorMessage = file.errorString();
        }
        return false;
    }
    return true;
}

bool TxtModelFileService::loadGuiModel(const QString& filePath,
                                       gt::model::GuiModel& guiModel,
                                       QString* errorMessage,
                                       const LoadProgressCallback& progressCallback) {
    QFile file(filePath);
    if (!file.open(QIODevice::ReadOnly | QIODevice::Text)) {
        if (errorMessage != nullptr) {
            *errorMessage = file.errorString();
        }
        return false;
    }

    QTextStream stream(&file);
    stream.setEncoding(QStringConverter::Utf8);

    QVector<ParsedSubnodeRecord> parsedSubnodes;
    QVector<ParsedNodeRecord> parsedNodes;
    QVector<ParsedElementRecord> parsedElements;
    QVector<ParsedBeamElementRecord> parsedBeamElements;
    QVector<ParsedLoadGroupRecord> parsedLoadGroups;
    QVector<ParsedLoadRecord> parsedLoads;
    QVector<ParsedConstraintRecord> parsedConstraints;
    QHash<int, QJsonObject> jointParameters;

    QString currentSection;
    QString formatHeader;
    int lineNumber = 0;
    const qint64 fileSize = std::max<qint64>(1, file.size());
    while (!stream.atEnd()) {
        QString line = stream.readLine().trimmed();
        ++lineNumber;
        if (progressCallback && lineNumber % 4096 == 0) {
            progressCallback(static_cast<int>(file.pos() * 100 / fileSize), 100, QStringLiteral("Reading TXT model..."));
        }
        if (line.isEmpty() || line.startsWith(QLatin1Char('#')) || line.startsWith(QLatin1Char('%'))) {
            continue;
        }
        if (line.startsWith(QStringLiteral("GTM_MODEL"), Qt::CaseInsensitive)) {
            formatHeader = line.simplified();
            continue;
        }
        if (line.startsWith(QLatin1Char('[')) && line.endsWith(QLatin1Char(']'))) {
            currentSection = line.mid(1, line.size() - 2).trimmed().toUpper();
            continue;
        }

        if (currentSection == QStringLiteral("JOINT_PARAMETERS")) {
            const auto data = QJsonDocument::fromJson(line.toUtf8()).object();
            const int id = data["id"].toInt();
            if (id <= 0 || jointParameters.contains(id) ||
                (data.contains("motors") && !data["motors"].isArray()) ||
                (data.contains("rotation") && data["rotation"].toArray().size() != 3)) {
                if (errorMessage)
                    *errorMessage = QStringLiteral("Invalid JOINT_PARAMETERS at line %1.").arg(lineNumber);
                return false;
            }
            jointParameters.insert(id, data);
            continue;
        }
        const QStringList tokens = splitTokens(line.replace(QLatin1Char(','), QLatin1Char(' ')));
        if (tokens.isEmpty()) {
            continue;
        }

        QString parseError;
        bool ok = false;
        if (currentSection == QStringLiteral("SUBNODES")) {
            ParsedSubnodeRecord record;
            ok = parseSubnodeRecord(tokens, &record, &parseError);
            if (ok) {
                parsedSubnodes.push_back(record);
            }
        } else if (currentSection == QStringLiteral("NODES")) {
            ParsedNodeRecord record;
            ok = parseNodeRecord(tokens, &record, &parseError);
            if (ok) {
                parsedNodes.push_back(record);
            }
        } else if (currentSection == QStringLiteral("ELEMENTS")) {
            ParsedElementRecord record;
            ok = parseElementRecord(tokens, &record, &parseError);
            if (ok) {
                parsedElements.push_back(record);
            }
        } else if (currentSection == QStringLiteral("BEAM_ELEMENTS")) {
            ParsedBeamElementRecord record;
            ok = parseBeamElementRecord(tokens, &record, &parseError);
            if (ok) {
                parsedBeamElements.push_back(record);
            }
        } else if (currentSection == QStringLiteral("LOAD_GROUPS")) {
            ParsedLoadGroupRecord record;
            ok = parseLoadGroupRecord(tokens, &record, &parseError);
            if (ok) {
                parsedLoadGroups.push_back(record);
            }
        } else if (currentSection == QStringLiteral("LOADS")) {
            ParsedLoadRecord record;
            ok = parseLoadRecord(tokens, &record, &parseError);
            if (ok) {
                parsedLoads.push_back(record);
            }
        } else if (currentSection == QStringLiteral("CONSTRAINTS")) {
            ParsedConstraintRecord record;
            ok = parseConstraintRecord(tokens, &record, &parseError);
            if (ok) {
                parsedConstraints.push_back(record);
            }
        } else {
            ok = true;
        }

        if (!ok) {
            if (errorMessage != nullptr) {
                *errorMessage = QStringLiteral("Import failed at line %1: %2").arg(lineNumber).arg(parseError);
            }
            return false;
        }
    }

    if (!formatHeader.isEmpty() && !formatHeader.startsWith(QStringLiteral("GTM_MODEL 2"), Qt::CaseInsensitive)) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("Unsupported TXT model format. Only GTM_MODEL 2 is supported.");
        }
        return false;
    }

    QHash<int, ParsedSubnodeRecord> subnodeById;
    QHash<int, QVector<int>> subnodeIdsByOwner;
    for (const ParsedSubnodeRecord& record : parsedSubnodes) {
        subnodeById.insert(record.id, record);
        subnodeIdsByOwner[record.ownerNodeId].push_back(record.id);
    }

    std::vector<gt::model::GeneralizedNode> nodes;
    nodes.reserve(static_cast<std::size_t>(parsedNodes.size()));
    QSet<int> assignedSubnodeIds;
    for (const ParsedNodeRecord& nodeRecord : parsedNodes) {
        gt::model::GeneralizedNode node;
        node.id = nodeRecord.id;
        node.name = defaultNodeName(nodeRecord.id, nodeRecord.nodeType);
        node.kind = nodeKindFromType(nodeRecord.nodeType);
        node.mass = nodeRecord.mass;

        std::vector<int> orderedSubnodeIds = nodeRecord.subnodeIds;
        if (orderedSubnodeIds.empty()) {
            const QVector<int> fallbackIds = subnodeIdsByOwner.value(nodeRecord.id);
            orderedSubnodeIds.reserve(static_cast<std::size_t>(fallbackIds.size()));
            for (int subnodeId : fallbackIds) {
                orderedSubnodeIds.push_back(subnodeId);
            }
            std::sort(orderedSubnodeIds.begin(), orderedSubnodeIds.end());
        }

        int displayIndex = 1;
        for (int subnodeId : orderedSubnodeIds) {
            const auto it = subnodeById.constFind(subnodeId);
            if (it == subnodeById.constEnd()) {
                continue;
            }
            gt::model::Subnode subnode;
            subnode.id = subnodeId;
            subnode.name = defaultSubnodeName(nodeRecord, displayIndex++);
            subnode.localCoord = it->worldCoord;
            subnode.preciseLocalCoord = it->preciseWorldCoord;
            subnode.active = false;
            node.subnodes.push_back(subnode);
            assignedSubnodeIds.insert(subnodeId);
        }
        nodes.push_back(std::move(node));
    }

    QList<int> ownerIds = subnodeIdsByOwner.keys();
    std::sort(ownerIds.begin(), ownerIds.end());
    for (int ownerId : ownerIds) {
        const QVector<int> ownerSubnodes = subnodeIdsByOwner.value(ownerId);
        bool hasUnassigned = false;
        for (int subnodeId : ownerSubnodes) {
            if (!assignedSubnodeIds.contains(subnodeId)) {
                hasUnassigned = true;
                break;
            }
        }
        if (!hasUnassigned) {
            continue;
        }

        gt::model::GeneralizedNode node;
        node.id = ownerId;
        node.name = defaultNodeName(ownerId, 1);
        node.kind = QStringLiteral("Rigid body");

        QVector<int> sortedIds = ownerSubnodes;
        std::sort(sortedIds.begin(), sortedIds.end());
        int displayIndex = 1;
        for (int subnodeId : sortedIds) {
            if (assignedSubnodeIds.contains(subnodeId)) {
                continue;
            }
            const auto it = subnodeById.constFind(subnodeId);
            if (it == subnodeById.constEnd()) {
                continue;
            }
            gt::model::Subnode subnode;
            subnode.id = subnodeId;
            subnode.name = QStringLiteral("S%1").arg(displayIndex++);
            subnode.localCoord = it->worldCoord;
            subnode.preciseLocalCoord = it->preciseWorldCoord;
            subnode.active = false;
            node.subnodes.push_back(subnode);
            assignedSubnodeIds.insert(subnodeId);
        }
        if (!node.subnodes.empty()) {
            nodes.push_back(std::move(node));
        }
    }

    QSet<int> knownSubnodeIds;
    for (const auto& node : nodes) {
        for (const auto& subnode : node.subnodes) {
            knownSubnodeIds.insert(subnode.id);
        }
    }

    QSet<int> referencedSubnodeIds;
    std::vector<gt::model::Element> elements;
    elements.reserve(static_cast<std::size_t>(parsedElements.size()));
    for (const ParsedElementRecord& record : parsedElements) {
        gt::model::Element element;
        element.id = record.id;
        element.name = defaultElementName(record.id, record.renderType);
        element.analysisType = record.rawType;
        element.role = elementRoleFromCode(record.renderType);
        element.forceValue = record.forceValue;
        element.stiffness = record.stiffness;
        element.restLength = record.restLength;
        element.rhoOverE = std::max(0.0, record.rhoOverE);
        element.elasticModulus = record.elasticModulus;
        element.area = record.area;
        element.density = record.density;
        for (int subnodeId : record.subnodeIds) {
            if (!knownSubnodeIds.contains(subnodeId)) {
                continue;
            }
            if (!element.subnodeIds.empty() && element.subnodeIds.back() == subnodeId) {
                continue;
            }
            element.subnodeIds.push_back(subnodeId);
            referencedSubnodeIds.insert(subnodeId);
        }
        if (element.subnodeIds.size() >= 2) {
            elements.push_back(std::move(element));
        }
    }

    std::vector<gt::model::BeamElement> beamElements;
    beamElements.reserve(static_cast<std::size_t>(parsedBeamElements.size()));
    for (const ParsedBeamElementRecord& record : parsedBeamElements) {
        if (!knownSubnodeIds.contains(record.startSubnodeId)
            || !knownSubnodeIds.contains(record.endSubnodeId)) {
            continue;
        }
        gt::model::BeamElement beamElement;
        beamElement.id = record.id;
        beamElement.name = QStringLiteral("Beam %1").arg(record.id);
        beamElement.startSubnodeId = record.startSubnodeId;
        beamElement.endSubnodeId = record.endSubnodeId;
        beamElement.referenceStart = record.referenceStart;
        beamElement.referenceEnd = record.referenceEnd;
        beamElement.localYHint = record.localYHint;
        beamElement.elasticModulus = record.elasticModulus;
        beamElement.area = record.area;
        beamElement.inertiaY = record.inertiaY;
        beamElement.inertiaZ = record.inertiaZ;
        beamElement.torsionConstant = record.torsionConstant;
        beamElement.density = record.density;
        beamElement.poissonRatio = record.poissonRatio;
        beamElement.sectionParameters.insert(QStringLiteral("shearFactorY"), record.shearFactorY);
        beamElement.sectionParameters.insert(QStringLiteral("shearFactorZ"), record.shearFactorZ);
        beamElement.enabled = record.enabled;
        beamElements.push_back(std::move(beamElement));
        referencedSubnodeIds.insert(record.startSubnodeId);
        referencedSubnodeIds.insert(record.endSubnodeId);
    }

    std::vector<gt::model::LoadGroup> loadGroups;
    loadGroups.reserve(static_cast<std::size_t>(parsedLoadGroups.size()));
    QSet<int> knownLoadGroupIds;
    for (const ParsedLoadGroupRecord& record : parsedLoadGroups) {
        gt::model::LoadGroup group;
        group.id = record.id;
        group.name = record.name;
        group.autoGenerated = isSelfWeightGroupName(record.name);
        loadGroups.push_back(group);
        knownLoadGroupIds.insert(group.id);
    }

    std::vector<gt::model::PointLoad> loads;
    loads.reserve(static_cast<std::size_t>(parsedLoads.size()));
    for (const ParsedLoadRecord& record : parsedLoads) {
        if (!knownSubnodeIds.contains(record.targetSubnodeId)) {
            continue;
        }
        gt::model::PointLoad load;
        load.id = record.id;
        load.name = QStringLiteral("Load %1").arg(record.id);
        load.targetSubnodeId = record.targetSubnodeId;
        load.groupId = record.groupId;
        load.force = record.force;
        load.preciseForce = record.preciseForce;
        loads.push_back(load);
        referencedSubnodeIds.insert(record.targetSubnodeId);
        if (record.groupId > 0 && !knownLoadGroupIds.contains(record.groupId)) {
            loadGroups.push_back(gt::model::LoadGroup{
                record.groupId,
                QStringLiteral("Load Group %1").arg(record.groupId),
                false
            });
            knownLoadGroupIds.insert(record.groupId);
        }
    }

    std::vector<gt::model::Constraint> constraints;
    constraints.reserve(static_cast<std::size_t>(parsedConstraints.size()));
    for (const ParsedConstraintRecord& record : parsedConstraints) {
        const int normalizedType = normalizeConstraintType(record);
        gt::model::Constraint constraint;
        constraint.id = record.id;
        constraint.type = constraintTypeString(normalizedType);
        constraint.name = defaultConstraintName(record.id, normalizedType);
        for (int subnodeId : record.subnodeIds) {
            if (!knownSubnodeIds.contains(subnodeId)) {
                continue;
            }
            constraint.subnodeIds.push_back(subnodeId);
            referencedSubnodeIds.insert(subnodeId);
        }
        if (constraint.subnodeIds.empty()) {
            continue;
        }
        if (normalizedType == 1) {
            constraint.fixedTranslations = record.fixedTranslations;
            constraint.prescribedTranslation = record.prescribedTranslation;
            constraint.precisePrescribedTranslation = record.precisePrescribedTranslation;
        } else {
            constraint.fixedTranslations = {false, false, false};
            constraint.prescribedTranslation = QVector3D(0.0f, 0.0f, 0.0f);
            constraint.precisePrescribedTranslation = gt::math::Vector3::Zero();
        }
        constraint.ratio = (normalizedType == 4 || normalizedType == 5) ? record.ratio : 0.0;
        constraint.stiffness = record.stiffness.forType(constraint.type);
        if (jointParameters.contains(record.id)) {
            const auto data = jointParameters.take(record.id);
            try {
                constraint.motors = gt::model::jointMotorsFromJson(data["motors"].toArray(), constraint.type);
            } catch (const std::exception& err) {
                if (errorMessage)
                    *errorMessage = QString::fromUtf8(err.what());
                return false;
            }
            const auto rotation = data["rotation"].toArray();
            for (int k = 0; k < rotation.size(); ++k) {
                if (rotation[k].isNull())
                    continue;
                if (!rotation[k].isDouble() || normalizedType != 1) {
                    if (errorMessage)
                        *errorMessage = QStringLiteral("Invalid rotational support.");
                    return false;
                }
                constraint.fixedRotations[k] = true;
                constraint.precisePrescribedRotation(k) = rotation[k].toDouble();
                constraint.prescribedRotation[k] = static_cast<float>(rotation[k].toDouble());
            }
        }
        constraints.push_back(std::move(constraint));
    }

    if (!jointParameters.isEmpty()) {
        if (errorMessage)
            *errorMessage = QStringLiteral("Joint parameters refer to a missing constraint.");
        return false;
    }
    for (const auto& joint : constraints) {
        if (joint.motors.empty())
            continue;
        for (const auto& body : nodes) {
            if (std::any_of(body.subnodes.begin(), body.subnodes.end(), [&](const auto& p) {
                    return std::find(joint.subnodeIds.begin(), joint.subnodeIds.end(), p.id) !=
                           joint.subnodeIds.end();
                }))
                for (const auto& p : body.subnodes)
                    referencedSubnodeIds.insert(p.id);
        }
    }
    for (auto& node : nodes) {
        if (node.kind.trimmed().compare(QStringLiteral("Single node"), Qt::CaseInsensitive) == 0 && !node.subnodes.empty()) {
            referencedSubnodeIds.insert(node.subnodes.front().id);
        }
        for (auto& subnode : node.subnodes) {
            subnode.active = referencedSubnodeIds.contains(subnode.id);
        }
        if (node.kind.trimmed().compare(QStringLiteral("Single node"), Qt::CaseInsensitive) == 0 && !node.subnodes.empty()) {
            node.subnodes.front().active = true;
        }
    }

    guiModel.replaceData(nodes,
                         elements,
                         loadGroups,
                         loads,
                         {},
                         {},
                         constraints,
                         {},
                         {},
                         {},
                         beamElements);
    return true;
}

} // namespace gt::io
