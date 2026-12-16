#include "io/MidasMgtFileService.h"

#include <QFile>
#include <QHash>
#include <QRegularExpression>
#include <QSet>
#include <QTextStream>
#include <Eigen/Eigenvalues>
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <numbers>
#include <utility>
#include <vector>

namespace {

struct UnitFactors {
    double lengthToM = 1.0;
    double forceToN = 1.0;
    double stressToPa = 1.0;
    QString forceUnit = QStringLiteral("N");
    QString lengthUnit = QStringLiteral("M");
};

struct MaterialRecord {
    int id = 0;
    QString name;
    double elasticModulus = 2.06e11;
    double poissonRatio = 0.3;
    double density = 0.0;
};

struct SectionRecord {
    int id = 0;
    QString name;
    double area = 1.0e-4;
    double inertiaY = 1.0e-8;
    double inertiaZ = 1.0e-8;
    double torsionConstant = 1.0e-8;
};

struct MgtElementRecord {
    int id = 0;
    QString type;
    int materialId = 0;
    int sectionId = 0;
    int node1 = 0;
    int node2 = 0;
    double angleDeg = 0.0;
    int subType = 0;
    double exval = 0.0;
    double exval2 = 0.0;
    std::vector<int> nodeIds;
};

struct RawConstraintRecord {
    QString nodeList;
    QString fixity;
    QString groupName;
};

struct RawNodalLoadRecord {
    QString nodeList;
    double fx = 0.0;
    double fy = 0.0;
    double fz = 0.0;
    QString loadCaseName;
    QString groupName;
};

struct RawBeamLoadRecord {
    QString elementList;
    QString loadType;
    QString direction;
    double d1 = 0.0;
    double p1 = 0.0;
    double d2 = 0.0;
    double p2 = 0.0;
    QString loadCaseName;
    QString groupName;
};

struct RawPressureLoadRecord {
    QString elementList;
    QString elementType;
    QString loadType;
    QString direction;
    double pressure = 0.0;
    QString loadCaseName;
    QString groupName;
};

struct RawPretensionRecord {
    QString elementList;
    double tension = 0.0;
    QString loadCaseName;
    QString groupName;
};

struct RawSystemTemperRecord {
    double temperature = 0.0;
    QString loadCaseName;
    QString groupName;
};

struct ParsedMgt {
    UnitFactors units;
    QHash<int, gt::math::Vector3> nodes;
    QHash<int, MaterialRecord> materials;
    QHash<int, SectionRecord> sections;
    QHash<int, double> thicknessById;
    std::vector<MgtElementRecord> elements;
    std::vector<RawConstraintRecord> rawConstraints;
    std::vector<RawNodalLoadRecord> rawNodalLoads;
    std::vector<RawBeamLoadRecord> rawBeamLoads;
    std::vector<RawPressureLoadRecord> rawPressureLoads;
    std::vector<RawPretensionRecord> rawPretensions;
    std::vector<RawSystemTemperRecord> rawSystemTempers;
    QStringList staticLoadCases;
    QStringList declaredLoadGroups;
    QStringList declaredBoundaryGroups;
    QSet<QString> loadCasesWithSelfWeight;
    QSet<QString> loadCasesWithBeamLoads;
    QSet<QString> loadCasesWithPressureLoads;
    QSet<QString> springGroups;
    QSet<QString> unsupportedCards;
    QStringList warnings;
};

QString stripComment(QString line) {
    const qsizetype idx = line.indexOf(QLatin1Char(';'));
    if (idx >= 0) {
        line = line.left(idx);
    }
    return line.trimmed();
}

QStringList csvTokens(const QString& line) {
    QStringList tokens;
    QString current;
    bool inQuote = false;
    for (QChar ch : line) {
        if (ch == QLatin1Char('"') || ch == QLatin1Char('\'')) {
            inQuote = !inQuote;
            continue;
        }
        if (ch == QLatin1Char(',') && !inQuote) {
            tokens.push_back(current.trimmed());
            current.clear();
        } else {
            current.push_back(ch);
        }
    }
    tokens.push_back(current.trimmed());
    return tokens;
}

QString cleanName(QString text) {
    text = text.trimmed();
    text.remove(QLatin1Char('"'));
    text.remove(QLatin1Char('\''));
    return text.trimmed();
}

void appendUniqueName(QStringList* names, const QString& name) {
    if (names == nullptr) {
        return;
    }
    const QString cleaned = cleanName(name);
    if (cleaned.isEmpty()) {
        return;
    }
    for (const QString& existing : *names) {
        if (existing.compare(cleaned, Qt::CaseInsensitive) == 0) {
            return;
        }
    }
    names->push_back(cleaned);
}

QString loadGroupNameForMgtLoad(const QString& loadCaseName, const QString& groupName) {
    const QString loadCase = cleanName(loadCaseName);
    const QString group = cleanName(groupName);
    if (!loadCase.isEmpty() && !group.isEmpty()) {
        return QStringLiteral("%1 / %2").arg(loadCase, group);
    }
    if (!loadCase.isEmpty()) {
        return loadCase;
    }
    if (!group.isEmpty()) {
        return group;
    }
    return QStringLiteral("MGT Loads");
}

QStringList logicalLines(const QString& text) {
    QStringList result;
    QString pending;
    const QStringList rawLines = text.split(QRegularExpression(QStringLiteral("\\r?\\n")));
    for (QString line : rawLines) {
        QString trimmed = line.trimmed();
        const bool continued = trimmed.endsWith(QLatin1Char('\\'));
        if (continued) {
            trimmed.chop(1);
        }
        if (!pending.isEmpty()) {
            pending += QLatin1Char(' ');
        }
        pending += trimmed;
        if (!continued) {
            result.push_back(pending);
            pending.clear();
        }
    }
    if (!pending.isEmpty()) {
        result.push_back(pending);
    }
    return result;
}

bool readDouble(const QString& token, double* value) {
    if (value == nullptr) {
        return false;
    }
    bool ok = false;
    const double parsed = token.trimmed().toDouble(&ok);
    if (!ok || !std::isfinite(parsed)) {
        return false;
    }
    *value = parsed;
    return true;
}

bool readInt(const QString& token, int* value) {
    if (value == nullptr) {
        return false;
    }
    bool ok = false;
    const int parsed = token.trimmed().toInt(&ok);
    if (ok) {
        *value = parsed;
        return true;
    }
    double asDouble = 0.0;
    if (!readDouble(token, &asDouble)) {
        return false;
    }
    *value = static_cast<int>(std::llround(asDouble));
    return true;
}

int intAt(const QStringList& tokens, qsizetype index, int fallback = 0) {
    if (index < 0 || index >= tokens.size()) {
        return fallback;
    }
    int value = fallback;
    return readInt(tokens.at(index), &value) ? value : fallback;
}

double doubleAt(const QStringList& tokens, qsizetype index, double fallback = 0.0) {
    if (index < 0 || index >= tokens.size()) {
        return fallback;
    }
    double value = fallback;
    return readDouble(tokens.at(index), &value) ? value : fallback;
}

double forceUnitFactorToN(const QString& unit) {
    const QString u = unit.trimmed().toUpper();
    if (u == QStringLiteral("N")) return 1.0;
    if (u == QStringLiteral("KN")) return 1.0e3;
    if (u == QStringLiteral("MN")) return 1.0e6;
    if (u == QStringLiteral("KGF")) return 9.80665;
    if (u == QStringLiteral("TONF") || u == QStringLiteral("TF") || u == QStringLiteral("TON")) return 9806.65;
    return 1.0;
}

double lengthUnitFactorToM(const QString& unit) {
    const QString u = unit.trimmed().toUpper();
    if (u == QStringLiteral("M")) return 1.0;
    if (u == QStringLiteral("CM")) return 1.0e-2;
    if (u == QStringLiteral("MM")) return 1.0e-3;
    if (u == QStringLiteral("IN")) return 0.0254;
    if (u == QStringLiteral("FT")) return 0.3048;
    return 1.0;
}

void updateStressFactor(UnitFactors* units) {
    if (units == nullptr) {
        return;
    }
    const double l2 = units->lengthToM * units->lengthToM;
    units->stressToPa = l2 > 0.0 ? units->forceToN / l2 : units->forceToN;
}

SectionRecord circularTubeSection(int id, const QString& name, double diameterM, double thicknessM) {
    SectionRecord section;
    section.id = id;
    section.name = name.trimmed().isEmpty() ? QStringLiteral("Section %1").arg(id) : name.trimmed();
    if (!(diameterM > 0.0) || !(thicknessM > 0.0)) {
        return section;
    }
    const double inner = std::max(0.0, diameterM - 2.0 * thicknessM);
    section.area = std::numbers::pi / 4.0 * (diameterM * diameterM - inner * inner);
    section.inertiaY = std::numbers::pi / 64.0 * (std::pow(diameterM, 4.0) - std::pow(inner, 4.0));
    section.inertiaZ = section.inertiaY;
    section.torsionConstant = 2.0 * section.inertiaY;
    return section;
}

SectionRecord solidCircularSection(int id, const QString& name, double diameterM) {
    SectionRecord section;
    section.id = id;
    section.name = name.trimmed().isEmpty() ? QStringLiteral("Section %1").arg(id) : name.trimmed();
    if (!(diameterM > 0.0)) {
        return section;
    }
    section.area = std::numbers::pi / 4.0 * diameterM * diameterM;
    section.inertiaY = std::numbers::pi / 64.0 * std::pow(diameterM, 4.0);
    section.inertiaZ = section.inertiaY;
    section.torsionConstant = 2.0 * section.inertiaY;
    return section;
}

SectionRecord hSection(int id,
                       const QString& name,
                       double heightM,
                       double flangeWidthM,
                       double webThicknessM,
                       double flangeThicknessM) {
    SectionRecord section;
    section.id = id;
    section.name = name.trimmed().isEmpty() ? QStringLiteral("Section %1").arg(id) : name.trimmed();
    if (!(heightM > 0.0) || !(flangeWidthM > 0.0) || !(webThicknessM > 0.0) || !(flangeThicknessM > 0.0)) {
        return section;
    }
    const double webHeight = std::max(0.0, heightM - 2.0 * flangeThicknessM);
    section.area = 2.0 * flangeWidthM * flangeThicknessM + webHeight * webThicknessM;
    // Centroidal thin-walled I/H approximation. Local principal direction may differ from MIDAS local axes.
    section.inertiaY =
        webThicknessM * std::pow(webHeight, 3.0) / 12.0
        + 2.0 * (flangeWidthM * std::pow(flangeThicknessM, 3.0) / 12.0
                 + flangeWidthM * flangeThicknessM * std::pow(0.5 * (heightM - flangeThicknessM), 2.0));
    section.inertiaZ =
        webHeight * std::pow(webThicknessM, 3.0) / 12.0
        + 2.0 * flangeThicknessM * std::pow(flangeWidthM, 3.0) / 12.0;
    section.torsionConstant =
        (2.0 * flangeWidthM * std::pow(flangeThicknessM, 3.0)
         + webHeight * std::pow(webThicknessM, 3.0)) / 3.0;
    return section;
}

SectionRecord rectangularSection(int id, const QString& name, double heightM, double widthM) {
    SectionRecord section;
    section.id = id;
    section.name = name.trimmed().isEmpty() ? QStringLiteral("Section %1").arg(id) : name.trimmed();
    if (!(heightM > 0.0) || !(widthM > 0.0)) {
        return section;
    }
    section.area = heightM * widthM;
    section.inertiaY = widthM * std::pow(heightM, 3.0) / 12.0;
    section.inertiaZ = heightM * std::pow(widthM, 3.0) / 12.0;
    section.torsionConstant = section.inertiaY + section.inertiaZ;
    return section;
}

SectionRecord rectangularTubeSection(int id,
                                     const QString& name,
                                     double heightM,
                                     double widthM,
                                     double thicknessM) {
    SectionRecord section;
    section.id = id;
    section.name = name.trimmed().isEmpty() ? QStringLiteral("Section %1").arg(id) : name.trimmed();
    if (!(heightM > 0.0) || !(widthM > 0.0) || !(thicknessM > 0.0)) {
        return section;
    }
    const double innerH = std::max(0.0, heightM - 2.0 * thicknessM);
    const double innerW = std::max(0.0, widthM - 2.0 * thicknessM);
    section.area = heightM * widthM - innerH * innerW;
    section.inertiaY = (widthM * std::pow(heightM, 3.0) - innerW * std::pow(innerH, 3.0)) / 12.0;
    section.inertiaZ = (heightM * std::pow(widthM, 3.0) - innerH * std::pow(innerW, 3.0)) / 12.0;
    section.torsionConstant = section.inertiaY + section.inertiaZ;
    return section;
}

SectionRecord boxSection(int id,
                         const QString& name,
                         double heightM,
                         double widthM,
                         double webThicknessM,
                         double flangeThicknessM) {
    SectionRecord section;
    section.id = id;
    section.name = name.trimmed().isEmpty() ? QStringLiteral("Section %1").arg(id) : name.trimmed();
    if (!(heightM > 0.0) || !(widthM > 0.0) || !(webThicknessM > 0.0) || !(flangeThicknessM > 0.0)) {
        return section;
    }
    const double innerH = std::max(0.0, heightM - 2.0 * flangeThicknessM);
    const double innerW = std::max(0.0, widthM - 2.0 * webThicknessM);
    section.area = heightM * widthM - innerH * innerW;
    section.inertiaY = (widthM * std::pow(heightM, 3.0) - innerW * std::pow(innerH, 3.0)) / 12.0;
    section.inertiaZ = (heightM * std::pow(widthM, 3.0) - innerH * std::pow(innerW, 3.0)) / 12.0;
    // Bredt 薄壁闭口截面近似。
    const double midH = heightM - flangeThicknessM;
    const double midW = widthM - webThicknessM;
    if (midH > 0.0 && midW > 0.0) {
        const double enclosed = midH * midW;
        const double perimeterOverT = 2.0 * midH / webThicknessM + 2.0 * midW / flangeThicknessM;
        section.torsionConstant = perimeterOverT > 0.0 ? 4.0 * enclosed * enclosed / perimeterOverT : 0.0;
    } else {
        section.torsionConstant = section.inertiaY + section.inertiaZ;
    }
    return section;
}

std::vector<double> numbersInText(const QString& text) {
    static const QRegularExpression numberRe(QStringLiteral("[0-9]+(?:\\.[0-9]+)?"));
    std::vector<double> values;
    QRegularExpressionMatchIterator it = numberRe.globalMatch(text);
    while (it.hasNext()) {
        bool ok = false;
        const double value = it.next().captured(0).toDouble(&ok);
        if (ok && std::isfinite(value)) {
            values.push_back(value);
        }
    }
    return values;
}

bool parsePipeName(const QString& text, const UnitFactors& units, double* diameterM, double* thicknessM) {
    static const QRegularExpression pipeRe(
        QStringLiteral("(?:^|\\b)P\\s*([0-9]+(?:\\.[0-9]+)?)\\s*[xX×]\\s*([0-9]+(?:\\.[0-9]+)?)"));
    const QRegularExpressionMatch match = pipeRe.match(text);
    if (!match.hasMatch()) {
        return false;
    }
    bool okD = false;
    bool okT = false;
    const double dRaw = match.captured(1).toDouble(&okD);
    const double tRaw = match.captured(2).toDouble(&okT);
    if (!okD || !okT || !(dRaw > 0.0) || !(tRaw > 0.0)) {
        return false;
    }
    // MIDAS database pipe labels are normally millimetres even when the model length unit is metre.
    const double factor = (dRaw > 2.0 || tRaw > 0.2) ? 1.0e-3 : units.lengthToM;
    if (diameterM != nullptr) {
        *diameterM = dRaw * factor;
    }
    if (thicknessM != nullptr) {
        *thicknessM = tRaw * factor;
    }
    return true;
}

MaterialRecord defaultMaterial(int id = 1) {
    MaterialRecord material;
    material.id = id;
    material.name = QStringLiteral("Q235");
    return material;
}

SectionRecord defaultSection(int id = 1) {
    SectionRecord section;
    section.id = id;
    section.name = QStringLiteral("Default section");
    return section;
}

MaterialRecord parseMaterialLine(const QStringList& tokens, const UnitFactors& units) {
    MaterialRecord material = defaultMaterial(intAt(tokens, 0, 1));
    if (tokens.size() > 2) {
        material.name = tokens.at(2).trimmed();
    }
    const QString typeToken = tokens.value(1).trimmed().toUpper();
    // MIDAS 的 DEN 是重度（力/体积），换算成质量密度 kg/m³。
    auto densityFromWeight = [&units](double den) {
        const double l3 = units.lengthToM * units.lengthToM * units.lengthToM;
        const double weightPerM3 = l3 > 0.0 ? den * units.forceToN / l3 : 0.0;
        const double massDensity = weightPerM3 / 9.80665;
        return (massDensity > 10.0 && massDensity < 30000.0) ? massDensity : 0.0;
    };
    bool parsedData = false;
    // DATA1 类型 2（各向同性用户材料）：DAMPRATIO 之后为 2, ELAST, POISN, THERMAL, DEN, MASS。
    // 低模量膜材（如 M100 的 E=2.06e2 N/mm²）也必须走这里，不能被 e>1e3 的启发式漏掉。
    for (qsizetype i = 8; i + 1 < tokens.size(); ++i) {
        if (tokens.at(i).trimmed() != QStringLiteral("2")) {
            continue;
        }
        double e = 0.0;
        if (!readDouble(tokens.at(i + 1), &e)) {
            continue;
        }
        const double elasticPa = e * units.stressToPa;
        if (!(elasticPa > 1.0e5) || !(elasticPa < 1.0e13)) {
            continue;
        }
        material.elasticModulus = elasticPa;
        double nu = 0.0;
        if (readDouble(tokens.value(i + 2), &nu) && nu > -0.49 && nu < 0.5) {
            material.poissonRatio = nu;
        }
        const double den = doubleAt(tokens, i + 4, 0.0);
        if (den > 0.0) {
            material.density = densityFromWeight(den);
        }
        parsedData = true;
        break;
    }
    if (!parsedData) {
        for (qsizetype i = 3; i + 1 < tokens.size(); ++i) {
            double e = 0.0;
            double nu = 0.0;
            if (readDouble(tokens.at(i), &e) && readDouble(tokens.at(i + 1), &nu) && e > 1.0e3 && nu > 0.0 && nu < 0.5) {
                material.elasticModulus = e * units.stressToPa;
                material.poissonRatio = nu;
                parsedData = true;
                break;
            }
        }
    }
    if (!parsedData && !tokens.isEmpty()) {
        // 数据库材料（DATA1 类型 1）常把 E 放在行尾（USEELAST 标志之后）。
        double e = 0.0;
        if (readDouble(tokens.last(), &e)) {
            const double elasticPa = e * units.stressToPa;
            if (elasticPa > 1.0e9 && elasticPa < 1.0e13) {
                material.elasticModulus = elasticPa;
            }
        }
    }
    if (!(material.density > 0.0)) {
        if (typeToken == QStringLiteral("STEEL")) {
            material.density = 7850.0;
        } else if (typeToken == QStringLiteral("CONC") || typeToken == QStringLiteral("SRC")) {
            material.density = 2500.0;
        }
    }
    // Database materials may omit explicit E. Keep a steel default for common Q235/Q345 records.
    return material;
}

int sectionShapeIndex(const QStringList& tokens, QString* shapeOut) {
    static const QSet<QString> knownShapes = {
        QStringLiteral("P"),
        QStringLiteral("SR"),
        QStringLiteral("H"),
        QStringLiteral("B"),
        QStringLiteral("SB"),
        QStringLiteral("RHB")
    };
    // 从截面名之后开始扫，避免名字恰好等于形状代号。
    for (qsizetype i = 3; i < tokens.size(); ++i) {
        const QString token = tokens.at(i).trimmed().toUpper();
        if (knownShapes.contains(token)) {
            if (shapeOut != nullptr) {
                *shapeOut = token;
            }
            return static_cast<int>(i);
        }
    }
    return -1;
}

SectionRecord sectionFromShapeDims(int id,
                                   const QString& name,
                                   const QString& shape,
                                   const std::array<double, 6>& dimsM) {
    if (shape == QStringLiteral("P")) {
        if (dimsM[0] > 0.0 && dimsM[1] > 0.0) {
            return circularTubeSection(id, name, dimsM[0], dimsM[1]);
        }
        if (dimsM[0] > 0.0) {
            return solidCircularSection(id, name, dimsM[0]);
        }
    } else if (shape == QStringLiteral("SR")) {
        if (dimsM[0] > 0.0) {
            return solidCircularSection(id, name, dimsM[0]);
        }
    } else if (shape == QStringLiteral("H")) {
        return hSection(id, name, dimsM[0], dimsM[1], dimsM[2], dimsM[3]);
    } else if (shape == QStringLiteral("B")) {
        // MIDAS 的 B 是箱形（空心），SB 才是实心矩形。
        return boxSection(id, name, dimsM[0], dimsM[1], dimsM[2], dimsM[3]);
    } else if (shape == QStringLiteral("SB")) {
        return rectangularSection(id, name, dimsM[0], dimsM[1]);
    } else if (shape == QStringLiteral("RHB")) {
        return rectangularTubeSection(id, name, dimsM[0], dimsM[1], dimsM[2]);
    }
    return defaultSection(id);
}

// 数据库截面名（如 "P 245x16"、"HW400x400x13x21"）里的尺寸通常是毫米。
std::array<double, 6> dimsFromDbSectionName(const QString& dbName) {
    std::array<double, 6> dims = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    const std::vector<double> numbers = numbersInText(dbName);
    bool anyLarge = false;
    for (double value : numbers) {
        anyLarge = anyLarge || value > 2.0;
    }
    const double factor = anyLarge ? 1.0e-3 : 1.0;
    for (std::size_t i = 0; i < numbers.size() && i < dims.size(); ++i) {
        dims[i] = numbers[i] * factor;
    }
    return dims;
}

bool shapeDimsUsable(const QString& shape, const std::array<double, 6>& dimsM) {
    if (shape == QStringLiteral("P") || shape == QStringLiteral("SR")) {
        return dimsM[0] > 0.0;
    }
    if (shape == QStringLiteral("H") || shape == QStringLiteral("B")) {
        return dimsM[0] > 0.0 && dimsM[1] > 0.0 && dimsM[2] > 0.0 && dimsM[3] > 0.0;
    }
    if (shape == QStringLiteral("SB")) {
        return dimsM[0] > 0.0 && dimsM[1] > 0.0;
    }
    if (shape == QStringLiteral("RHB")) {
        return dimsM[0] > 0.0 && dimsM[1] > 0.0 && dimsM[2] > 0.0;
    }
    return false;
}

SectionRecord parseSectionLine(const QStringList& tokens, const UnitFactors& units) {
    const int id = intAt(tokens, 0, 1);
    const QString name = tokens.size() > 2 ? tokens.at(2).trimmed() : QStringLiteral("Section %1").arg(id);
    QString shape;
    const int shapeIndex = sectionShapeIndex(tokens, &shape);
    if (shapeIndex >= 0) {
        const int markerIndex = shapeIndex + 1;
        const QString marker = tokens.value(markerIndex).trimmed();
        if (marker == QStringLiteral("2")) {
            // 用户直填尺寸：单位为模型长度单位。
            std::array<double, 6> dims = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
            for (int offset = 0; offset < 6; ++offset) {
                dims[static_cast<std::size_t>(offset)] =
                    doubleAt(tokens, markerIndex + 1 + offset, 0.0) * units.lengthToM;
            }
            if (shapeDimsUsable(shape, dims)) {
                return sectionFromShapeDims(id, name, shape, dims);
            }
        } else if (marker == QStringLiteral("1")) {
            // 数据库截面：尺寸从行尾的库截面名解析（毫米）。
            const std::array<double, 6> dims = dimsFromDbSectionName(tokens.last());
            if (shapeDimsUsable(shape, dims)) {
                return sectionFromShapeDims(id, name, shape, dims);
            }
        }
    }
    // 兜底：截面名或库名里带 "P DxT" 管截面标注。
    double d = 0.0;
    double t = 0.0;
    if (parsePipeName(tokens.join(QStringLiteral(" ")), units, &d, &t)) {
        return circularTubeSection(id, name, d, t);
    }
    return defaultSection(id);
}

// Called once per load record (often one per element), so no regular expressions here: building
// them on every call made big load tables take seconds. Parts are split at commas and at the ASCII
// whitespace that `\s` matches; "to"/"by" are found case-insensitively.
std::vector<int> expandNodeList(const QString& text) {
    const auto isSeparator = [](QChar ch) {
        return ch == QLatin1Char(',') || ch == QLatin1Char(' ') || ch == QLatin1Char('\t') || ch == QLatin1Char('\n')
               || ch == QLatin1Char('\v') || ch == QLatin1Char('\f') || ch == QLatin1Char('\r');
    };
    QStringList parts;
    for (qsizetype index = 0; index < text.size();) {
        while (index < text.size() && isSeparator(text.at(index))) {
            ++index;
        }
        const qsizetype start = index;
        while (index < text.size() && !isSeparator(text.at(index))) {
            ++index;
        }
        if (index > start) {
            parts.push_back(text.mid(start, index - start));
        }
    }
    std::vector<int> ids;
    for (QString part : parts) {
        part = part.trimmed();
        if (part.isEmpty()) {
            continue;
        }
        const qsizetype toIndex = part.indexOf(QStringLiteral("to"), 0, Qt::CaseInsensitive);
        if (toIndex > 0) {
            int start = 0;
            int end = 0;
            int byStep = 0;
            QString endText = part.mid(toIndex + 2);
            const qsizetype byIndex = endText.indexOf(QStringLiteral("by"), 0, Qt::CaseInsensitive);
            if (byIndex >= 0) {
                readInt(endText.mid(byIndex + 2), &byStep);
                endText = endText.left(byIndex);
            }
            if (readInt(part.left(toIndex), &start) && readInt(endText, &end)) {
                int step = start <= end ? 1 : -1;
                if (byStep > 0) {
                    step = start <= end ? byStep : -byStep;
                }
                for (int value = start; value != end + step; value += step) {
                    if ((step > 0 && value > end) || (step < 0 && value < end)) {
                        break;
                    }
                    ids.push_back(value);
                }
            }
            continue;
        }
        int id = 0;
        if (readInt(part, &id)) {
            ids.push_back(id);
        }
    }
    std::sort(ids.begin(), ids.end());
    ids.erase(std::unique(ids.begin(), ids.end()), ids.end());
    return ids;
}

std::vector<int> expandIdList(const QString& text) {
    return expandNodeList(text);
}

gt::math::Vector3 globalDirectionVector(const QString& direction, double value) {
    const QString dir = direction.trimmed().toUpper();
    if (dir == QStringLiteral("GX") || dir == QStringLiteral("X")) {
        return gt::math::Vector3(value, 0.0, 0.0);
    }
    if (dir == QStringLiteral("GY") || dir == QStringLiteral("Y")) {
        return gt::math::Vector3(0.0, value, 0.0);
    }
    if (dir == QStringLiteral("GZ") || dir == QStringLiteral("Z")) {
        return gt::math::Vector3(0.0, 0.0, value);
    }
    return gt::math::Vector3::Zero();
}

bool isNearlyEqual(double a, double b, double tolerance = 1.0e-9) {
    return std::abs(a - b) <= tolerance * std::max({1.0, std::abs(a), std::abs(b)});
}

double restLengthForInitialAxialForce(double currentLength, double axialRigidity, double forceValue) {
    if (!(currentLength > 0.0) || !(axialRigidity > 0.0) || !std::isfinite(forceValue)) {
        return currentLength;
    }
    const double denominator = 1.0 + forceValue / axialRigidity;
    if (!(denominator > 1.0e-9) || !std::isfinite(denominator)) {
        return currentLength;
    }
    return currentLength / denominator;
}

void parseUnitLine(const QStringList& tokens, UnitFactors* units) {
    if (units == nullptr) {
        return;
    }
    if (tokens.size() > 0) {
        units->forceUnit = tokens.at(0).trimmed();
        units->forceToN = forceUnitFactorToN(units->forceUnit);
    }
    if (tokens.size() > 1) {
        units->lengthUnit = tokens.at(1).trimmed();
        units->lengthToM = lengthUnitFactorToM(units->lengthUnit);
    }
    updateStressFactor(units);
}

std::array<bool, 3> parseFixityToken(const QString& token) {
    std::array<bool, 3> fixed = {false, false, false};
    QString digits;
    for (QChar ch : token) {
        if (ch.isDigit()) {
            digits.push_back(ch);
        }
    }
    if (digits.size() >= 3) {
        fixed[0] = digits.at(0) == QLatin1Char('1');
        fixed[1] = digits.at(1) == QLatin1Char('1');
        fixed[2] = digits.at(2) == QLatin1Char('1');
    }
    return fixed;
}

void appendConstraints(const RawConstraintRecord& raw,
                       const QHash<int, int>& subnodeByMidasNode,
                       const QHash<int, gt::math::Vector3>& nodeCoordsByMidasNode,
                       std::vector<gt::model::Constraint>* constraints) {
    if (constraints == nullptr || raw.nodeList.trimmed().isEmpty() || raw.fixity.trimmed().isEmpty()) {
        return;
    }
    const std::vector<int> nodeIds = expandNodeList(raw.nodeList);
    if (nodeIds.empty()) {
        return;
    }
    const std::array<bool, 3> fixedTranslations = parseFixityToken(raw.fixity);
    std::array<bool, 3> fixedRotations = {false, false, false};
    if (raw.fixity.trimmed().size() >= 6) {
        QString digits;
        for (QChar ch : raw.fixity) {
            if (ch.isDigit()) {
                digits.push_back(ch);
            }
        }
        if (digits.size() >= 6) {
            fixedRotations = {
                digits.at(3) == QLatin1Char('1'),
                digits.at(4) == QLatin1Char('1'),
                digits.at(5) == QLatin1Char('1')
            };
        }
    }
    for (int nodeId : nodeIds) {
        const int subnodeId = subnodeByMidasNode.value(nodeId, 0);
        if (subnodeId <= 0) {
            continue;
        }
        gt::model::Constraint constraint;
        constraint.id = static_cast<int>(constraints->size()) + 1;
        const QString groupName = cleanName(raw.groupName);
        constraint.name = groupName.isEmpty()
                              ? QStringLiteral("MGT Support %1").arg(nodeId)
                              : QStringLiteral("%1 Support %2").arg(groupName).arg(nodeId);
        constraint.type = QStringLiteral("Support");
        constraint.subnodeIds = {subnodeId};
        constraint.fixedTranslations = fixedTranslations;
        const gt::math::Vector3 supportPosition = nodeCoordsByMidasNode.value(nodeId, gt::math::Vector3::Zero());
        constraint.precisePrescribedTranslation = supportPosition;
        constraint.prescribedTranslation = QVector3D(static_cast<float>(supportPosition(0)),
                                                     static_cast<float>(supportPosition(1)),
                                                     static_cast<float>(supportPosition(2)));
        constraint.fixedRotations = fixedRotations;
        constraints->push_back(std::move(constraint));
    }
}

void appendNodalLoads(const RawNodalLoadRecord& raw,
                      const UnitFactors& units,
                      const QHash<int, int>& subnodeByMidasNode,
                      const QHash<QString, int>& loadGroupIdByName,
                      std::vector<gt::model::PointLoad>* loads) {
    if (loads == nullptr) {
        return;
    }
    const std::vector<int> nodeIds = expandNodeList(raw.nodeList);
    if (nodeIds.empty()) {
        return;
    }
    for (int nodeId : nodeIds) {
        const int subnodeId = subnodeByMidasNode.value(nodeId, 0);
        if (subnodeId <= 0) {
            continue;
        }
        gt::model::PointLoad load;
        load.id = static_cast<int>(loads->size()) + 1;
        const QString groupName = loadGroupNameForMgtLoad(raw.loadCaseName, raw.groupName);
        load.name = QStringLiteral("%1 Load %2").arg(groupName).arg(load.id);
        load.targetSubnodeId = subnodeId;
        load.groupId = loadGroupIdByName.value(groupName, 1);
        const gt::math::Vector3 force(raw.fx * units.forceToN,
                                      raw.fy * units.forceToN,
                                      raw.fz * units.forceToN);
        load.preciseForce = force;
        load.force = QVector3D(static_cast<float>(force(0)),
                               static_cast<float>(force(1)),
                               static_cast<float>(force(2)));
        loads->push_back(std::move(load));
    }
}

struct SurfaceGeometry {
    gt::math::Vector3 origin = gt::math::Vector3::Zero();
    gt::math::Vector3 normal = gt::math::Vector3(0.0, 0.0, 1.0);
    gt::math::Vector3 axisU = gt::math::Vector3(1.0, 0.0, 0.0);
    gt::math::Vector3 axisV = gt::math::Vector3(0.0, 1.0, 0.0);
    std::vector<int> hullSubnodeIds;
    double area = 0.0;
    double rms = 0.0;
};

bool fitSurfaceGeometry(const std::vector<int>& subnodeIds,
                        const QHash<int, gt::math::Vector3>& pointsBySubnode,
                        SurfaceGeometry* geometry) {
    if (geometry == nullptr) {
        return false;
    }
    std::vector<int> uniqueIds;
    uniqueIds.reserve(subnodeIds.size());
    std::vector<gt::math::Vector3> points;
    points.reserve(subnodeIds.size());
    for (int subnodeId : subnodeIds) {
        if (subnodeId <= 0
            || std::find(uniqueIds.begin(), uniqueIds.end(), subnodeId) != uniqueIds.end()
            || !pointsBySubnode.contains(subnodeId)) {
            continue;
        }
        uniqueIds.push_back(subnodeId);
        points.push_back(pointsBySubnode.value(subnodeId));
    }
    if (points.size() < 3) {
        return false;
    }

    gt::math::Vector3 origin = gt::math::Vector3::Zero();
    for (const gt::math::Vector3& point : points) {
        origin += point;
    }
    origin /= static_cast<double>(points.size());

    gt::math::Matrix covariance = gt::math::Matrix::Zero(3, 3);
    for (const gt::math::Vector3& point : points) {
        const gt::math::Vector3 centered = point - origin;
        covariance += centered * centered.transpose();
    }
    Eigen::SelfAdjointEigenSolver<gt::math::Matrix> solver(covariance);
    if (solver.info() != Eigen::Success) {
        return false;
    }

    gt::math::Vector3 normal = solver.eigenvectors().col(0);
    if (normal.norm() <= 1.0e-12) {
        return false;
    }
    normal.normalize();
    gt::math::Vector3 axisU = solver.eigenvectors().col(2);
    axisU -= normal * axisU.dot(normal);
    if (axisU.norm() <= 1.0e-12) {
        axisU = normal.cross(gt::math::Vector3(1.0, 0.0, 0.0));
        if (axisU.norm() <= 1.0e-12) {
            axisU = normal.cross(gt::math::Vector3(0.0, 1.0, 0.0));
        }
    }
    if (axisU.norm() <= 1.0e-12) {
        return false;
    }
    axisU.normalize();
    gt::math::Vector3 axisV = normal.cross(axisU).normalized();

    struct ProjectedPoint {
        int subnodeId = 0;
        double u = 0.0;
        double v = 0.0;
    };
    std::vector<ProjectedPoint> projected;
    projected.reserve(points.size());
    double squaredDistanceSum = 0.0;
    for (std::size_t idx = 0; idx < points.size(); ++idx) {
        const gt::math::Vector3 relative = points[idx] - origin;
        squaredDistanceSum += std::pow(relative.dot(normal), 2.0);
        projected.push_back({uniqueIds[idx], relative.dot(axisU), relative.dot(axisV)});
    }
    std::sort(projected.begin(), projected.end(), [](const ProjectedPoint& a, const ProjectedPoint& b) {
        if (std::abs(a.u - b.u) > 1.0e-12) {
            return a.u < b.u;
        }
        if (std::abs(a.v - b.v) > 1.0e-12) {
            return a.v < b.v;
        }
        return a.subnodeId < b.subnodeId;
    });
    auto cross2 = [](const ProjectedPoint& o, const ProjectedPoint& a, const ProjectedPoint& b) {
        return (a.u - o.u) * (b.v - o.v) - (a.v - o.v) * (b.u - o.u);
    };
    std::vector<ProjectedPoint> hull;
    hull.reserve(projected.size() * 2);
    for (const ProjectedPoint& point : projected) {
        while (hull.size() >= 2
               && cross2(hull[hull.size() - 2], hull[hull.size() - 1], point) <= 1.0e-12) {
            hull.pop_back();
        }
        hull.push_back(point);
    }
    const std::size_t lowerSize = hull.size();
    for (auto it = projected.rbegin(); it != projected.rend(); ++it) {
        while (hull.size() > lowerSize
               && cross2(hull[hull.size() - 2], hull[hull.size() - 1], *it) <= 1.0e-12) {
            hull.pop_back();
        }
        hull.push_back(*it);
    }
    if (!hull.empty()) {
        hull.pop_back();
    }
    if (hull.size() < 3) {
        return false;
    }

    double signedArea2 = 0.0;
    for (std::size_t idx = 0; idx < hull.size(); ++idx) {
        const ProjectedPoint& a = hull[idx];
        const ProjectedPoint& b = hull[(idx + 1) % hull.size()];
        signedArea2 += a.u * b.v - b.u * a.v;
    }
    const double area = 0.5 * std::abs(signedArea2);
    if (!(area > 1.0e-12)) {
        return false;
    }

    geometry->origin = origin;
    geometry->normal = normal;
    geometry->axisU = axisU;
    geometry->axisV = axisV;
    geometry->hullSubnodeIds.clear();
    geometry->hullSubnodeIds.reserve(hull.size());
    for (const ProjectedPoint& point : hull) {
        geometry->hullSubnodeIds.push_back(point.subnodeId);
    }
    geometry->area = area;
    geometry->rms = std::sqrt(squaredDistanceSum / static_cast<double>(points.size()));
    return true;
}

QString readFileText(const QString& filePath, QString* errorMessage) {
    QFile file(filePath);
    if (!file.open(QIODevice::ReadOnly | QIODevice::Text)) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("Cannot open MGT file: %1").arg(file.errorString());
        }
        return {};
    }
    QByteArray data = file.readAll();
    QString text = QString::fromUtf8(data);
    if (text.contains(QChar::ReplacementCharacter)) {
        text = QString::fromLocal8Bit(data);
    }
    return text;
}

ParsedMgt parseMgt(const QString& text, const gt::io::LoadProgressCallback& progressCallback) {
    ParsedMgt parsed;
    QString currentCard;
    QString currentLoadCase;
    int pendingTaperedId = 0;
    QString pendingTaperedName;
    QString pendingTaperedShape;
    QStringList rawLines = logicalLines(text);
    qsizetype lineIndex = 0;
    for (QString rawLine : rawLines) {
        if (progressCallback && ++lineIndex % 4096 == 0) {
            // Parsing is most of the import; building the model takes the last 20 %.
            progressCallback(static_cast<int>(80 * lineIndex / rawLines.size()), 100, QStringLiteral("Reading MIDAS MGT..."));
        }
        QString line = stripComment(rawLine);
        if (line.isEmpty()) {
            continue;
        }
        if (line.startsWith(QLatin1Char('*'))) {
            pendingTaperedId = 0;
            const QString cardText = line.mid(1).trimmed();
            currentCard = cardText.section(QRegularExpression(QStringLiteral("[\\s,]+")), 0, 0)
                              .trimmed()
                              .toUpper();
            if (currentCard == QStringLiteral("USE-STLD")) {
                const qsizetype commaIndex = cardText.indexOf(QLatin1Char(','));
                currentLoadCase = commaIndex >= 0
                                      ? cleanName(cardText.mid(commaIndex + 1))
                                      : cleanName(cardText.section(QRegularExpression(QStringLiteral("\\s+")), 1));
                appendUniqueName(&parsed.staticLoadCases, currentLoadCase);
            }
            if (currentCard == QStringLiteral("SELFWEIGHT")) {
                parsed.loadCasesWithSelfWeight.insert(currentLoadCase);
            }
            continue;
        }
        const QStringList tokens = csvTokens(line);
        if (tokens.isEmpty()) {
            continue;
        }
        if (currentCard == QStringLiteral("UNIT")) {
            parseUnitLine(tokens, &parsed.units);
        } else if (currentCard == QStringLiteral("NODE")) {
            const int id = intAt(tokens, 0, 0);
            if (id > 0 && tokens.size() >= 4) {
                parsed.nodes.insert(id,
                                    gt::math::Vector3(doubleAt(tokens, 1, 0.0) * parsed.units.lengthToM,
                                                      doubleAt(tokens, 2, 0.0) * parsed.units.lengthToM,
                                                      doubleAt(tokens, 3, 0.0) * parsed.units.lengthToM));
            }
        } else if (currentCard == QStringLiteral("ELEMENT")) {
            if (tokens.size() >= 6) {
                MgtElementRecord element;
                element.id = intAt(tokens, 0, 0);
                element.type = tokens.at(1).trimmed().toUpper();
                element.materialId = intAt(tokens, 2, 0);
                element.sectionId = intAt(tokens, 3, 0);
                element.node1 = intAt(tokens, 4, 0);
                element.node2 = intAt(tokens, 5, 0);
                element.angleDeg = doubleAt(tokens, 6, 0.0);
                element.subType = intAt(tokens, 7, 0);
                element.exval = doubleAt(tokens, 8, 0.0);
                element.exval2 = doubleAt(tokens, 9, 0.0);
                const bool planarElement = element.type == QStringLiteral("PLATE")
                                           || element.type == QStringLiteral("PLSTRS")
                                           || element.type == QStringLiteral("PLANE")
                                           || element.type == QStringLiteral("WALL");
                const qsizetype nodeEnd = planarElement ? std::min<qsizetype>(tokens.size(), 8)
                                                         : std::min<qsizetype>(tokens.size(), 6);
                for (qsizetype nodeIdx = 4; nodeIdx < nodeEnd; ++nodeIdx) {
                    int nodeId = 0;
                    if (readInt(tokens.at(nodeIdx), &nodeId) && nodeId > 0 && parsed.nodes.contains(nodeId)) {
                        element.nodeIds.push_back(nodeId);
                    }
                }
                if (element.nodeIds.size() < 2 && element.node1 > 0 && element.node2 > 0) {
                    element.nodeIds = {element.node1, element.node2};
                }
                if (element.id > 0 && element.node1 > 0 && element.node2 > 0) {
                    parsed.elements.push_back(element);
                }
            }
        } else if (currentCard == QStringLiteral("MATERIAL") || currentCard == QStringLiteral("DGN-MATL")) {
            const MaterialRecord material = parseMaterialLine(tokens, parsed.units);
            if (material.id > 0) {
                parsed.materials.insert(material.id, material);
            }
        } else if (currentCard == QStringLiteral("SECTION") || currentCard == QStringLiteral("DGN-SECT")) {
            double numericProbe = 0.0;
            const bool continuationLine =
                tokens.size() < 3 || readDouble(tokens.value(1), &numericProbe);
            if (continuationLine) {
                // TAPERED 变截面第二行（两端各 8 个尺寸）：取平均近似为等截面。
                // 其他纯数字续行直接跳过，避免被误解析成新截面覆盖已有记录。
                if (pendingTaperedId > 0) {
                    std::array<double, 6> dims = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
                    for (int offset = 0; offset < 6; ++offset) {
                        const double endA = doubleAt(tokens, offset, 0.0);
                        const double endB = doubleAt(tokens, offset + 8, endA);
                        dims[static_cast<std::size_t>(offset)] =
                            0.5 * (endA + endB) * parsed.units.lengthToM;
                    }
                    if (shapeDimsUsable(pendingTaperedShape, dims)) {
                        parsed.sections.insert(pendingTaperedId,
                                               sectionFromShapeDims(pendingTaperedId,
                                                                    pendingTaperedName,
                                                                    pendingTaperedShape,
                                                                    dims));
                    }
                    pendingTaperedId = 0;
                }
            } else if (tokens.value(1).trimmed().compare(QStringLiteral("TAPERED"), Qt::CaseInsensitive) == 0) {
                pendingTaperedId = intAt(tokens, 0, 0);
                pendingTaperedName = tokens.value(2).trimmed();
                pendingTaperedShape.clear();
                sectionShapeIndex(tokens, &pendingTaperedShape);
                if (pendingTaperedId > 0) {
                    parsed.sections.insert(pendingTaperedId, defaultSection(pendingTaperedId));
                }
            } else {
                pendingTaperedId = 0;
                const SectionRecord section = parseSectionLine(tokens, parsed.units);
                if (section.id > 0) {
                    parsed.sections.insert(section.id, section);
                }
            }
        } else if (currentCard == QStringLiteral("CONSTRAINT")
                   || currentCard == QStringLiteral("SUPPORT")
                   || currentCard == QStringLiteral("BNDR-GROUP")) {
            if (currentCard == QStringLiteral("BNDR-GROUP")) {
                appendUniqueName(&parsed.declaredBoundaryGroups, tokens.value(0));
            } else if (tokens.size() >= 2) {
                parsed.rawConstraints.push_back(RawConstraintRecord{
                    tokens.at(0),
                    tokens.at(1),
                    tokens.value(2)
                });
            }
        } else if (currentCard == QStringLiteral("STLD")
                   || currentCard == QStringLiteral("USE-STLD")) {
            appendUniqueName(&parsed.staticLoadCases, currentLoadCase);
        } else if (currentCard == QStringLiteral("STLDCASE")) {
            appendUniqueName(&parsed.staticLoadCases, tokens.value(0));
        } else if (currentCard == QStringLiteral("LOAD-GROUP")) {
            appendUniqueName(&parsed.declaredLoadGroups, tokens.value(0));
        } else if (currentCard == QStringLiteral("CONLOAD")
                   || currentCard == QStringLiteral("NODALLOAD")
                   || currentCard == QStringLiteral("NODELOAD")) {
            if (tokens.size() >= 4) {
                parsed.rawNodalLoads.push_back(RawNodalLoadRecord{
                    tokens.at(0),
                    doubleAt(tokens, 1, 0.0),
                    doubleAt(tokens, 2, 0.0),
                    doubleAt(tokens, 3, 0.0),
                    currentLoadCase,
                    tokens.value(7)
                });
            }
        } else if (currentCard == QStringLiteral("SELFWEIGHT")) {
            parsed.loadCasesWithSelfWeight.insert(currentLoadCase);
        } else if (currentCard == QStringLiteral("BEAMLOAD")) {
            if (tokens.size() >= 14) {
                parsed.rawBeamLoads.push_back(RawBeamLoadRecord{
                    tokens.at(0),
                    tokens.value(2).trimmed().toUpper(),
                    tokens.value(3).trimmed().toUpper(),
                    doubleAt(tokens, 10, 0.0),
                    doubleAt(tokens, 11, 0.0),
                    doubleAt(tokens, 12, 0.0),
                    doubleAt(tokens, 13, 0.0),
                    currentLoadCase,
                    tokens.value(22)
                });
            }
            parsed.loadCasesWithBeamLoads.insert(currentLoadCase);
        } else if (currentCard == QStringLiteral("PRESSURE")) {
            if (tokens.size() >= 11) {
                parsed.rawPressureLoads.push_back(RawPressureLoadRecord{
                    tokens.at(0),
                    tokens.value(2).trimmed().toUpper(),
                    tokens.value(3).trimmed().toUpper(),
                    tokens.value(4).trimmed().toUpper(),
                    doubleAt(tokens, 9, 0.0),
                    currentLoadCase,
                    tokens.value(14)
                });
            }
            parsed.loadCasesWithPressureLoads.insert(currentLoadCase);
        } else if (currentCard == QStringLiteral("SPRING")) {
            appendUniqueName(&parsed.declaredBoundaryGroups, tokens.value(8));
            parsed.springGroups.insert(cleanName(tokens.value(8)));
        } else if (currentCard == QStringLiteral("THICKNESS")) {
            // 兼容三种 VALUE 行：`id,VALUE,name,bSAME,t`、`id,VALUE,bSAME,t`（name 可为数字或乱码）。
            const int thicknessId = intAt(tokens, 0, 0);
            if (thicknessId > 0 && tokens.value(1).trimmed().compare(QStringLiteral("VALUE"), Qt::CaseInsensitive) == 0) {
                double thickness = 0.0;
                for (qsizetype i = 2; i < tokens.size(); ++i) {
                    const QString token = tokens.at(i).trimmed().toUpper();
                    if (token == QStringLiteral("YES") || token == QStringLiteral("NO")) {
                        thickness = doubleAt(tokens, i + 1, 0.0);
                        break;
                    }
                }
                if (thickness > 0.0) {
                    parsed.thicknessById.insert(thicknessId, thickness * parsed.units.lengthToM);
                }
            }
        } else if (currentCard == QStringLiteral("PRETENSION")) {
            if (tokens.size() >= 2) {
                RawPretensionRecord record;
                record.elementList = tokens.at(0);
                record.tension = doubleAt(tokens, 1, 0.0);
                record.loadCaseName = currentLoadCase;
                record.groupName = tokens.value(2);
                parsed.rawPretensions.push_back(std::move(record));
            }
        } else if (currentCard == QStringLiteral("SYSTEMPER")) {
            RawSystemTemperRecord record;
            record.temperature = doubleAt(tokens, 0, 0.0);
            record.loadCaseName = currentLoadCase;
            record.groupName = tokens.value(1);
            parsed.rawSystemTempers.push_back(std::move(record));
        } else if (currentCard == QStringLiteral("PRESSURE")
                   || currentCard == QStringLiteral("SELFWEIGHT")
                   || currentCard == QStringLiteral("SPRING")
                   || currentCard == QStringLiteral("FRAME-RLS")
                   || currentCard == QStringLiteral("STAGE")
                   || currentCard == QStringLiteral("STAGE-GRAPH")
                   || currentCard == QStringLiteral("STAGE-COLOR")
                   || currentCard == QStringLiteral("STAGE-CTRL")
                   || currentCard == QStringLiteral("LOADCOMB")
                   || currentCard == QStringLiteral("LC-COLOR")
                   || currentCard == QStringLiteral("LOADTOMASS")
                   || currentCard == QStringLiteral("K-FACTOR")
                   || currentCard == QStringLiteral("THIK-COLOR")
                   || currentCard == QStringLiteral("DYNAGEN-CHART")) {
            parsed.unsupportedCards.insert(currentCard);
        } else if (currentCard != QStringLiteral("VERSION")
                   && currentCard != QStringLiteral("STRUCTYPE")
                   && currentCard != QStringLiteral("REBAR-MATL-CODE")
                   && currentCard != QStringLiteral("GROUP")
                   && !currentCard.endsWith(QStringLiteral("COLOR"))) {
            parsed.unsupportedCards.insert(currentCard);
        }
    }
    return parsed;
}

gt::math::Vector3 safeLocalYHint(const gt::math::Vector3& a, const gt::math::Vector3& b) {
    const gt::math::Vector3 axis = b - a;
    gt::math::Vector3 hint(0.0, 0.0, 1.0);
    if (axis.norm() > 1.0e-12) {
        const gt::math::Vector3 unit = axis.normalized();
        if (std::abs(unit.dot(hint)) > 0.95) {
            hint = gt::math::Vector3(0.0, 1.0, 0.0);
        }
    }
    return hint;
}

gt::math::Vector3 rotateHintAboutAxis(const gt::math::Vector3& hint,
                                      const gt::math::Vector3& axis,
                                      double angleDeg) {
    if (axis.squaredNorm() <= 1.0e-24 || hint.squaredNorm() <= 1.0e-24 || !std::isfinite(angleDeg)) {
        return hint;
    }
    const double angleRad = angleDeg * std::numbers::pi / 180.0;
    if (std::abs(angleRad) <= 1.0e-14) {
        return hint;
    }
    const gt::math::Vector3 unitAxis = axis.normalized();
    const double c = std::cos(angleRad);
    const double s = std::sin(angleRad);
    gt::math::Vector3 rotated =
        hint * c + unitAxis.cross(hint) * s + unitAxis * (unitAxis.dot(hint)) * (1.0 - c);
    rotated -= unitAxis * unitAxis.dot(rotated);
    if (rotated.squaredNorm() <= 1.0e-24 || !std::isfinite(rotated(0)) || !std::isfinite(rotated(1)) || !std::isfinite(rotated(2))) {
        return hint;
    }
    return rotated.normalized();
}

bool buildModel(const ParsedMgt& parsed,
                gt::model::GuiModel& guiModel,
                QString* errorMessage,
                const gt::io::LoadProgressCallback& progressCallback) {
    const auto reportProgress = [&progressCallback](int value, const QString& message) {
        if (progressCallback) {
            progressCallback(value, 100, message);
        }
    };
    if (parsed.nodes.empty()) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("MGT file does not contain nodes.");
        }
        return false;
    }

    std::vector<int> nodeIds;
    nodeIds.reserve(static_cast<std::size_t>(parsed.nodes.size()));
    for (auto it = parsed.nodes.constBegin(); it != parsed.nodes.constEnd(); ++it) {
        nodeIds.push_back(it.key());
    }
    std::sort(nodeIds.begin(), nodeIds.end());

    std::vector<gt::model::GeneralizedNode> nodes;
    nodes.reserve(nodeIds.size());
    QHash<int, int> subnodeByMidasNode;
    for (int nodeId : nodeIds) {
        const gt::math::Vector3 coord = parsed.nodes.value(nodeId);
        gt::model::Subnode subnode;
        subnode.id = nodeId;
        subnode.name = QStringLiteral("N%1").arg(nodeId);
        subnode.preciseLocalCoord = coord;
        subnode.localCoord = QVector3D(static_cast<float>(coord(0)),
                                       static_cast<float>(coord(1)),
                                       static_cast<float>(coord(2)));

        gt::model::GeneralizedNode node;
        node.id = nodeId;
        node.name = QStringLiteral("MGT Node %1").arg(nodeId);
        node.kind = QStringLiteral("Single node");
        node.subnodes.push_back(std::move(subnode));
        nodes.push_back(std::move(node));
        subnodeByMidasNode.insert(nodeId, nodeId);
    }

    std::vector<gt::model::Element> lineElements;
    std::vector<gt::model::BeamElement> beamElements;
    QHash<int, const MgtElementRecord*> sourceElementById;
    sourceElementById.reserve(static_cast<int>(parsed.elements.size()));
    int maxSourceElementId = 0;
    for (const MgtElementRecord& source : parsed.elements) {
        sourceElementById.insert(source.id, &source);
        maxSourceElementId = std::max(maxSourceElementId, source.id);
    }
    reportProgress(80, QStringLiteral("Building elements..."));
    int skipped = 0;
    int beamsWithAngle = 0;
    int membraneCount = 0;
    int degenerateMembranes = 0;
    int membranesWithDefaultThickness = 0;
    int nextSyntheticElementId = maxSourceElementId + 1;
    for (const MgtElementRecord& source : parsed.elements) {
        const int n1 = subnodeByMidasNode.value(source.node1, 0);
        const int n2 = subnodeByMidasNode.value(source.node2, 0);
        if (n1 <= 0 || n2 <= 0 || n1 == n2) {
            ++skipped;
            continue;
        }
        const MaterialRecord material = parsed.materials.value(source.materialId, defaultMaterial(source.materialId));
        const SectionRecord section = parsed.sections.value(source.sectionId, defaultSection(source.sectionId));
        const bool beamLike = source.type == QStringLiteral("BEAM")
                              || source.type == QStringLiteral("COLUMN")
                              || source.type == QStringLiteral("FRAME");
        if (beamLike) {
            gt::model::BeamElement beam;
            beam.id = source.id;
            beam.name = QStringLiteral("MGT Beam %1").arg(source.id);
            beam.startSubnodeId = n1;
            beam.endSubnodeId = n2;
            beam.referenceStart = parsed.nodes.value(source.node1);
            beam.referenceEnd = parsed.nodes.value(source.node2);
            beam.localYHint = rotateHintAboutAxis(safeLocalYHint(beam.referenceStart, beam.referenceEnd),
                                                  beam.referenceEnd - beam.referenceStart,
                                                  source.angleDeg);
            if (std::abs(source.angleDeg) > 1.0e-12) {
                ++beamsWithAngle;
            }
            beam.elasticModulus = material.elasticModulus;
            beam.area = section.area;
            beam.inertiaY = section.inertiaY;
            beam.inertiaZ = section.inertiaZ;
            beam.torsionConstant = section.torsionConstant;
            beam.density = material.density;
            beam.poissonRatio = material.poissonRatio;
            beam.enabled = true;
            beamElements.push_back(std::move(beam));
        } else if (source.type.contains(QStringLiteral("TRUSS"))
                   || source.type.contains(QStringLiteral("TENS"))
                   || source.type.contains(QStringLiteral("COMP"))) {
            const gt::math::Vector3 a = parsed.nodes.value(source.node1);
            const gt::math::Vector3 b = parsed.nodes.value(source.node2);
            gt::model::Element element;
            element.id = source.id;
            element.name = QStringLiteral("MGT Line %1").arg(source.id);
            element.family = QStringLiteral("line");
            element.analysisType = 1;
            element.role = source.type.contains(QStringLiteral("COMP")) ? QStringLiteral("Strut") : QStringLiteral("Cable");
            element.subnodeIds = {n1, n2};
            element.elasticModulus = material.elasticModulus;
            element.area = section.area;
            element.density = material.density;
            element.stiffness = material.elasticModulus * section.area;
            element.rhoOverE = material.elasticModulus > 0.0 ? material.density / material.elasticModulus : 0.0;
            const double currentLength = (b - a).norm();
            const bool hasInitialForce = source.subType == 3 && std::abs(source.exval) > 0.0;
            if (hasInitialForce) {
                const double sign = source.type.contains(QStringLiteral("COMP")) ? -1.0 : 1.0;
                element.forceValue = sign * source.exval * parsed.units.forceToN;
            }
            element.restLength = hasInitialForce
                                     ? restLengthForInitialAxialForce(currentLength,
                                                                      element.stiffness,
                                                                      element.forceValue)
                                     : currentLength;
            lineElements.push_back(std::move(element));
        } else if (source.type == QStringLiteral("PLSTRS")) {
            // 平面应力单元（膜结构）导入为 CGCS 膜单元；四边形拆成两个三角形。
            // PLATE/WALL 板壳单元不转膜（受弯板，CGCS 膜无法等效），仅保留作压力荷载的几何参照。
            std::vector<int> cornerMidasNodes;
            for (int midasNodeId : source.nodeIds) {
                if (subnodeByMidasNode.value(midasNodeId, 0) > 0
                    && std::find(cornerMidasNodes.begin(), cornerMidasNodes.end(), midasNodeId)
                           == cornerMidasNodes.end()) {
                    cornerMidasNodes.push_back(midasNodeId);
                }
            }
            if (cornerMidasNodes.size() < 3) {
                ++skipped;
                continue;
            }
            double thickness = parsed.thicknessById.value(source.sectionId, 0.0);
            if (!(thickness > 0.0)) {
                thickness = 1.0e-3;
                ++membranesWithDefaultThickness;
            }
            const bool firstUsesSourceId = true;
            auto addMembraneTriangle = [&](int a, int b, int c, bool useSourceId) {
                const gt::math::Vector3 pa = parsed.nodes.value(a);
                const gt::math::Vector3 pb = parsed.nodes.value(b);
                const gt::math::Vector3 pc = parsed.nodes.value(c);
                const gt::math::Vector3 d1 = pb - pa;
                const gt::math::Vector3 d2 = pc - pa;
                const std::array<double, 3> metric = {d1.dot(d1), d1.dot(d2), d2.dot(d2)};
                if (!(metric[0] > 1.0e-18)
                    || !(metric[2] > 1.0e-18)
                    || !((metric[0] * metric[2] - metric[1] * metric[1]) > 1.0e-24)) {
                    ++degenerateMembranes;
                    return;
                }
                gt::model::Element membrane;
                membrane.id = useSourceId ? source.id : nextSyntheticElementId++;
                membrane.name = QStringLiteral("MGT Membrane %1").arg(membrane.id);
                membrane.family = QStringLiteral("membrane");
                membrane.analysisType = 1;
                membrane.role = QStringLiteral("Membrane");
                membrane.subnodeIds = {subnodeByMidasNode.value(a),
                                       subnodeByMidasNode.value(b),
                                       subnodeByMidasNode.value(c)};
                membrane.elasticModulus = material.elasticModulus;
                membrane.poissonRatio = material.poissonRatio;
                membrane.thickness = thickness;
                membrane.density = material.density;
                membrane.stiffness = material.elasticModulus * thickness;
                membrane.rhoOverE = material.elasticModulus > 0.0
                                        ? material.density / material.elasticModulus
                                        : 0.0;
                membrane.restLength = 0.0;
                membrane.referenceMetric = metric;
                lineElements.push_back(std::move(membrane));
                ++membraneCount;
            };
            addMembraneTriangle(cornerMidasNodes[0], cornerMidasNodes[1], cornerMidasNodes[2], firstUsesSourceId);
            if (cornerMidasNodes.size() >= 4) {
                addMembraneTriangle(cornerMidasNodes[0], cornerMidasNodes[2], cornerMidasNodes[3], false);
            }
        } else {
            ++skipped;
        }
    }

    // PRETENSION 卡：给索/杆单元施加初张力（正值=受拉）。同一单元多工况给值时首个生效。
    int appliedPretensions = 0;
    int skippedPretensions = 0;
    if (!parsed.rawPretensions.empty()) {
        QHash<int, std::size_t> lineElementIndexById;
        lineElementIndexById.reserve(static_cast<int>(lineElements.size()));
        for (std::size_t idx = 0; idx < lineElements.size(); ++idx) {
            if (gt::model::isLineElement(lineElements[idx])) {
                lineElementIndexById.insert(lineElements[idx].id, idx);
            }
        }
        for (const RawPretensionRecord& raw : parsed.rawPretensions) {
            const double force = raw.tension * parsed.units.forceToN;
            if (!std::isfinite(force) || isNearlyEqual(force, 0.0)) {
                continue;
            }
            for (int elementId : expandIdList(raw.elementList)) {
                const auto it = lineElementIndexById.constFind(elementId);
                if (it == lineElementIndexById.constEnd()) {
                    ++skippedPretensions;
                    continue;
                }
                gt::model::Element& element = lineElements[it.value()];
                if (std::abs(element.forceValue) > 0.0) {
                    ++skippedPretensions; // 已有初始力（ELEMENT 卡或前一工况）
                    continue;
                }
                element.forceValue = force;
                element.restLength = restLengthForInitialAxialForce(element.restLength,
                                                                    element.stiffness,
                                                                    force);
                ++appliedPretensions;
            }
        }
    }

    reportProgress(83, QStringLiteral("Building constraints..."));
    std::vector<gt::model::Constraint> constraints;
    for (const RawConstraintRecord& raw : parsed.rawConstraints) {
        appendConstraints(raw, subnodeByMidasNode, parsed.nodes, &constraints);
    }
    reportProgress(84, QStringLiteral("Building load groups..."));
    std::vector<gt::model::LoadGroup> loadGroups;
    QStringList loadGroupNames;
    for (const QString& declaredGroup : parsed.declaredLoadGroups) {
        appendUniqueName(&loadGroupNames, declaredGroup);
    }
    for (const QString& loadCase : parsed.staticLoadCases) {
        appendUniqueName(&loadGroupNames, loadCase);
    }
    // Load tables repeat a few load case/group pairs on every record: offer each pair once.
    QSet<std::pair<QString, QString>> offeredLoadNames;
    const auto offerLoadGroupName = [&](const QString& loadCaseName, const QString& groupName) {
        if (!offeredLoadNames.contains({loadCaseName, groupName})) {
            offeredLoadNames.insert({loadCaseName, groupName});
            appendUniqueName(&loadGroupNames, loadGroupNameForMgtLoad(loadCaseName, groupName));
        }
    };
    for (const RawNodalLoadRecord& raw : parsed.rawNodalLoads) {
        offerLoadGroupName(raw.loadCaseName, raw.groupName);
    }
    for (const RawBeamLoadRecord& raw : parsed.rawBeamLoads) {
        offerLoadGroupName(raw.loadCaseName, raw.groupName);
    }
    for (const RawPressureLoadRecord& raw : parsed.rawPressureLoads) {
        offerLoadGroupName(raw.loadCaseName, raw.groupName);
    }
    for (const RawSystemTemperRecord& raw : parsed.rawSystemTempers) {
        offerLoadGroupName(raw.loadCaseName, raw.groupName);
    }
    if (loadGroupNames.isEmpty()) {
        loadGroupNames.push_back(QStringLiteral("MGT Loads"));
    }
    QHash<QString, int> loadGroupIdByName;
    loadGroups.reserve(loadGroupNames.size());
    for (const QString& name : loadGroupNames) {
        const int groupId = static_cast<int>(loadGroups.size()) + 1;
        loadGroups.push_back(gt::model::LoadGroup{groupId, name, false});
        loadGroupIdByName.insert(name, groupId);
    }
    if (!loadGroupIdByName.contains(QStringLiteral("MGT Loads"))) {
        loadGroupIdByName.insert(QStringLiteral("MGT Loads"), loadGroups.front().id);
    }
    reportProgress(85, QStringLiteral("Building loads..."));
    std::vector<gt::model::PointLoad> loads;
    for (const RawNodalLoadRecord& raw : parsed.rawNodalLoads) {
        appendNodalLoads(raw, parsed.units, subnodeByMidasNode, loadGroupIdByName, &loads);
    }
    QHash<int, gt::math::Vector3> pointsBySubnodeId;
    pointsBySubnodeId.reserve(static_cast<int>(subnodeByMidasNode.size()));
    for (auto it = subnodeByMidasNode.constBegin(); it != subnodeByMidasNode.constEnd(); ++it) {
        pointsBySubnodeId.insert(it.value(), parsed.nodes.value(it.key()));
    }
    reportProgress(87, QStringLiteral("Building line loads..."));
    std::vector<gt::model::LineLoad> lineLoads;
    int skippedBeamLoads = 0;
    std::size_t beamLoadIndex = 0;
    for (const RawBeamLoadRecord& raw : parsed.rawBeamLoads) {
        if (++beamLoadIndex % 4096 == 0) {
            reportProgress(87 + static_cast<int>(6 * beamLoadIndex / parsed.rawBeamLoads.size()),
                           QStringLiteral("Building line loads..."));
        }
        if (raw.loadType != QStringLiteral("UNILOAD")
            || !isNearlyEqual(raw.d1, 0.0)
            || !isNearlyEqual(raw.d2, 1.0)
            || !isNearlyEqual(raw.p1, raw.p2)
            || raw.direction.trimmed().toUpper().startsWith(QLatin1Char('L'))) {
            ++skippedBeamLoads;
            continue;
        }
        const gt::math::Vector3 loadVector =
            globalDirectionVector(raw.direction, raw.p1 * parsed.units.forceToN / parsed.units.lengthToM);
        if (loadVector.squaredNorm() <= 0.0) {
            ++skippedBeamLoads;
            continue;
        }
        const QString groupName = loadGroupNameForMgtLoad(raw.loadCaseName, raw.groupName);
        const int groupId = loadGroupIdByName.value(groupName, loadGroups.front().id);
        const std::vector<int> elementIds = expandIdList(raw.elementList);
        for (int elementId : elementIds) {
            const auto sourceIt = sourceElementById.constFind(elementId);
            if (sourceIt == sourceElementById.constEnd()) {
                ++skippedBeamLoads;
                continue;
            }
            const MgtElementRecord* source = sourceIt.value();
            const bool beamLike = source->type == QStringLiteral("BEAM")
                                  || source->type == QStringLiteral("COLUMN")
                                  || source->type == QStringLiteral("FRAME");
            const bool lineLike = source->type.contains(QStringLiteral("TRUSS"))
                                  || source->type.contains(QStringLiteral("TENS"))
                                  || source->type.contains(QStringLiteral("COMP"));
            if (!beamLike && !lineLike) {
                ++skippedBeamLoads;
                continue;
            }
            const gt::math::Vector3 a = parsed.nodes.value(source->node1);
            const gt::math::Vector3 b = parsed.nodes.value(source->node2);
            const double referenceLength = (b - a).norm();
            if (!(referenceLength > 1.0e-12)) {
                ++skippedBeamLoads;
                continue;
            }
            gt::model::LineLoad load;
            load.id = static_cast<int>(lineLoads.size()) + 1;
            load.name = QStringLiteral("%1 %2 Load %3")
                            .arg(groupName,
                                 beamLike ? QStringLiteral("Beam") : QStringLiteral("Line"))
                            .arg(load.id);
            load.groupId = groupId;
            load.targetKind = beamLike ? gt::model::LineLoadTargetKind::BeamElement
                                       : gt::model::LineLoadTargetKind::LineElement;
            load.targetElementId = elementId;
            load.preciseLoad = loadVector;
            load.load = QVector3D(static_cast<float>(loadVector(0)),
                                  static_cast<float>(loadVector(1)),
                                  static_cast<float>(loadVector(2)));
            load.referenceLength = referenceLength;
            lineLoads.push_back(std::move(load));
        }
    }

    reportProgress(93, QStringLiteral("Building surface loads..."));
    std::vector<gt::model::SurfaceLoad> surfaceLoads;
    int skippedPressureLoads = 0;
    for (const RawPressureLoadRecord& raw : parsed.rawPressureLoads) {
        if (raw.elementType != QStringLiteral("PLATE") || raw.loadType != QStringLiteral("FACE")) {
            ++skippedPressureLoads;
            continue;
        }
        const gt::math::Vector3 loadVector =
            globalDirectionVector(raw.direction, raw.pressure * parsed.units.forceToN
                                                     / (parsed.units.lengthToM * parsed.units.lengthToM));
        if (loadVector.squaredNorm() <= 0.0) {
            ++skippedPressureLoads;
            continue;
        }
        const QString groupName = loadGroupNameForMgtLoad(raw.loadCaseName, raw.groupName);
        const int groupId = loadGroupIdByName.value(groupName, loadGroups.front().id);
        const std::vector<int> elementIds = expandIdList(raw.elementList);
        for (int elementId : elementIds) {
            const auto sourceIt = sourceElementById.constFind(elementId);
            if (sourceIt == sourceElementById.constEnd()) {
                ++skippedPressureLoads;
                continue;
            }
            const MgtElementRecord* source = sourceIt.value();
            std::vector<int> subnodeIds;
            subnodeIds.reserve(source->nodeIds.size());
            for (int midasNodeId : source->nodeIds) {
                const int subnodeId = subnodeByMidasNode.value(midasNodeId, 0);
                if (subnodeId > 0 && std::find(subnodeIds.begin(), subnodeIds.end(), subnodeId) == subnodeIds.end()) {
                    subnodeIds.push_back(subnodeId);
                }
            }
            SurfaceGeometry geometry;
            if (!fitSurfaceGeometry(subnodeIds, pointsBySubnodeId, &geometry)) {
                ++skippedPressureLoads;
                continue;
            }
            gt::model::SurfaceLoad load;
            load.id = static_cast<int>(surfaceLoads.size()) + 1;
            load.name = QStringLiteral("%1 Pressure %2").arg(groupName).arg(load.id);
            load.groupId = groupId;
            load.targetSubnodeIds = subnodeIds;
            std::sort(load.targetSubnodeIds.begin(), load.targetSubnodeIds.end());
            load.targetSubnodeIds.erase(std::unique(load.targetSubnodeIds.begin(), load.targetSubnodeIds.end()),
                                        load.targetSubnodeIds.end());
            load.preciseLoad = loadVector;
            load.load = QVector3D(static_cast<float>(loadVector(0)),
                                  static_cast<float>(loadVector(1)),
                                  static_cast<float>(loadVector(2)));
            load.fittedPlaneOrigin = geometry.origin;
            load.fittedPlaneNormal = geometry.normal;
            load.fittedPlaneAxisU = geometry.axisU;
            load.fittedPlaneAxisV = geometry.axisV;
            load.projectedHullSubnodeIds = geometry.hullSubnodeIds;
            load.referenceArea = geometry.area;
            load.fitRms = geometry.rms;
            surfaceLoads.push_back(std::move(load));
        }
    }
    std::vector<gt::model::SuperElement> superElements;
    std::vector<gt::model::ItemGroup> nodeGroups;
    std::vector<gt::model::ItemGroup> elementGroups;

    // SYSTEMPER 卡：系统温度作用于全部线/梁单元。
    std::vector<gt::model::TemperatureLoad> temperatureLoads;
    for (const RawSystemTemperRecord& raw : parsed.rawSystemTempers) {
        if (!std::isfinite(raw.temperature) || isNearlyEqual(raw.temperature, 0.0)) {
            continue;
        }
        gt::model::TemperatureLoad load;
        load.id = static_cast<int>(temperatureLoads.size()) + 1;
        const QString groupName = loadGroupNameForMgtLoad(raw.loadCaseName, raw.groupName);
        load.name = QStringLiteral("%1 系统温度 %2C").arg(groupName).arg(raw.temperature);
        load.groupId = loadGroupIdByName.value(groupName, loadGroups.front().id);
        load.deltaTemperature = raw.temperature;
        load.targets.reserve(lineElements.size() + beamElements.size());
        for (const gt::model::Element& element : lineElements) {
            if (gt::model::isLineElement(element)) {
                load.targets.push_back({gt::model::TemperatureLoadTargetKind::LineElement, element.id});
            }
        }
        for (const gt::model::BeamElement& beam : beamElements) {
            load.targets.push_back({gt::model::TemperatureLoadTargetKind::BeamElement, beam.id});
        }
        if (!load.targets.empty()) {
            temperatureLoads.push_back(std::move(load));
        }
    }

    reportProgress(96, QStringLiteral("Assembling model..."));
    guiModel.replaceData(std::move(nodes),
                         std::move(lineElements),
                         std::move(loadGroups),
                         std::move(loads),
                         std::move(lineLoads),
                         std::move(surfaceLoads),
                         std::move(constraints),
                         std::move(superElements),
                         std::move(nodeGroups),
                         std::move(elementGroups),
                         std::move(beamElements),
                         std::move(temperatureLoads));

    QStringList summary;
    summary << QStringLiteral("MGT import completed.")
            << QStringLiteral("Units: force=%1, length=%2.").arg(parsed.units.forceUnit, parsed.units.lengthUnit)
            << QStringLiteral("Nodes: %1.").arg(parsed.nodes.size())
            << QStringLiteral("Beam elements: %1.").arg(guiModel.beamElements().size())
            << QStringLiteral("Line elements: %1.").arg(guiModel.elements().size() - membraneCount)
            << QStringLiteral("Membrane elements (from PLSTRS): %1.").arg(membraneCount)
            << QStringLiteral("Support constraints: %1.").arg(guiModel.constraints().size())
            << QStringLiteral("Load cases/groups: %1.").arg(guiModel.loadGroups().size())
            << QStringLiteral("Point loads: %1.").arg(guiModel.loads().size())
            << QStringLiteral("Line loads: %1.").arg(guiModel.lineLoads().size())
            << QStringLiteral("Surface loads: %1.").arg(guiModel.surfaceLoads().size())
            << QStringLiteral("Temperature loads (SYSTEMPER): %1.").arg(guiModel.temperatureLoads().size());
    if (!parsed.staticLoadCases.isEmpty()) {
        summary << QStringLiteral("Static load cases found: %1.").arg(parsed.staticLoadCases.join(QStringLiteral(", ")));
    }
    if (beamsWithAngle > 0) {
        summary << QStringLiteral("Applied MIDAS beam section rotation angles: %1.").arg(beamsWithAngle);
    }
    if (appliedPretensions > 0 || skippedPretensions > 0) {
        summary << QStringLiteral("Pretension entries applied: %1, skipped (duplicate/unknown element): %2.")
                       .arg(appliedPretensions)
                       .arg(skippedPretensions);
    }
    if (membranesWithDefaultThickness > 0) {
        summary << QStringLiteral("Planar elements without THICKNESS record use 1 mm default: %1.")
                       .arg(membranesWithDefaultThickness);
    }
    if (degenerateMembranes > 0) {
        summary << QStringLiteral("Skipped degenerate planar triangles: %1.").arg(degenerateMembranes);
    }
    if (!parsed.loadCasesWithSelfWeight.isEmpty()) {
        summary << QStringLiteral("Self-weight cases detected but not converted to point loads: %1.")
                       .arg(QStringList(parsed.loadCasesWithSelfWeight.values()).join(QStringLiteral(", ")));
    }
    if (!parsed.loadCasesWithBeamLoads.isEmpty()) {
        summary << QStringLiteral("Beam distributed load cases imported where supported: %1.")
                       .arg(QStringList(parsed.loadCasesWithBeamLoads.values()).join(QStringLiteral(", ")));
        if (skippedBeamLoads > 0) {
            summary << QStringLiteral("Skipped unsupported beam distributed load entries: %1.").arg(skippedBeamLoads);
        }
    }
    if (!parsed.loadCasesWithPressureLoads.isEmpty()) {
        summary << QStringLiteral("Pressure load cases imported where supported: %1.")
                       .arg(QStringList(parsed.loadCasesWithPressureLoads.values()).join(QStringLiteral(", ")));
        if (skippedPressureLoads > 0) {
            summary << QStringLiteral("Skipped unsupported pressure load entries: %1.").arg(skippedPressureLoads);
        }
    }
    if (!parsed.springGroups.isEmpty()) {
        summary << QStringLiteral("Point spring supports detected but not converted to CGCS constraints: %1.")
                       .arg(QStringList(parsed.springGroups.values()).join(QStringLiteral(", ")));
    }
    if (skipped > 0) {
        summary << QStringLiteral("Skipped unsupported/invalid elements: %1.").arg(skipped);
    }
    if (!parsed.unsupportedCards.empty()) {
        QStringList cards;
        for (const QString& card : parsed.unsupportedCards) {
            cards << card;
        }
        cards.sort();
        summary << QStringLiteral("Ignored unsupported MGT cards: %1.").arg(cards.join(QStringLiteral(", ")));
    }
    if (errorMessage != nullptr) {
        *errorMessage = summary.join(QStringLiteral("\n"));
    }
    return true;
}

} // namespace

namespace gt::io {

bool MidasMgtFileService::loadGuiModel(const QString& filePath,
                                       gt::model::GuiModel& guiModel,
                                       QString* errorMessage,
                                       const LoadProgressCallback& progressCallback) {
    const QString text = readFileText(filePath, errorMessage);
    if (text.isEmpty()) {
        return false;
    }
    const ParsedMgt parsed = parseMgt(text, progressCallback);
    return buildModel(parsed, guiModel, errorMessage, progressCallback);
}

} // namespace gt::io
