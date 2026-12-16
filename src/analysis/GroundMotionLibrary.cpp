#include "analysis/GroundMotionLibrary.h"

#include <cmath>

#include <QFile>
#include <QFileInfo>
#include <QRegularExpression>

namespace gt::analysis {

std::vector<BuiltInGroundMotion> GroundMotionLibrary::builtInList() {
    return {
        {QStringLiteral("el_centro_1940_ns"),
         QStringLiteral("El Centro 1940 NS (PGA 0.32g)"),
         QStringLiteral(":/resources/seismic/el_centro_1940_ns.txt")},
        {QStringLiteral("duzce_1999_lamont362_n"),
         QStringLiteral("Duzce 1999 Lamont362 N (PGA 0.06g)"),
         QStringLiteral(":/resources/seismic/duzce_1999_lamont362_n.txt")},
        {QStringLiteral("manjil_1990_abbar_l"),
         QStringLiteral("Manjil 1990 Abbar L (PGA 0.51g)"),
         QStringLiteral(":/resources/seismic/manjil_1990_abbar_l.txt")},
    };
}

bool GroundMotionLibrary::parseText(const QString& content,
                                    GroundMotionRecord* record,
                                    QString* errorOut) {
    if (record == nullptr) {
        return false;
    }
    record->accelTable.clear();

    static const QRegularExpression headerRe(
        QStringLiteral("NPTS\\s*=\\s*([0-9]+).*?DT\\s*=\\s*([0-9.eE+-]+)"),
        QRegularExpression::DotMatchesEverythingOption | QRegularExpression::CaseInsensitiveOption);
    const QRegularExpressionMatch headerMatch = headerRe.match(content);

    if (headerMatch.hasMatch()) {
        // PEER AT2：单位 g。
        constexpr double kG = 9.80665;
        const int npts = headerMatch.captured(1).toInt();
        const double dt = headerMatch.captured(2).toDouble();
        const QString after = content.mid(headerMatch.capturedEnd());
        static const QRegularExpression numRe(
            QStringLiteral("[-+]?\\d*\\.\\d+(?:[eE][-+]?\\d+)?"));
        QRegularExpressionMatchIterator it = numRe.globalMatch(after);
        int idx = 0;
        while (it.hasNext() && idx < npts) {
            const double a = it.next().captured(0).toDouble() * kG;
            record->accelTable.push_back({idx * dt, a});
            ++idx;
        }
        record->dt = dt;
    } else {
        // 2 列 time accel（m/s²）。
        const QStringList lines = content.split(QLatin1Char('\n'));
        static const QRegularExpression sepRe(QStringLiteral("[\\s,]+"));
        for (const QString& raw : lines) {
            const QString line = raw.trimmed();
            if (line.isEmpty() || line.startsWith(QLatin1Char('#'))) {
                continue;
            }
            const QStringList parts = line.split(sepRe, Qt::SkipEmptyParts);
            if (parts.size() >= 2) {
                bool okT = false, okA = false;
                const double t = parts[0].toDouble(&okT);
                const double a = parts[1].toDouble(&okA);
                if (okT && okA) {
                    record->accelTable.push_back({t, a});
                }
            }
        }
        record->dt = record->accelTable.size() >= 2
                         ? (record->accelTable[1][0] - record->accelTable[0][0])
                         : 0.0;
    }

    if (record->accelTable.size() < 2) {
        if (errorOut) {
            *errorOut = QStringLiteral("地震波解析到的点数不足（需 ≥2 个点）。");
        }
        return false;
    }

    double pga = 0.0;
    for (const auto& p : record->accelTable) {
        pga = std::max(pga, std::abs(p[1]));
    }
    record->pga = pga;
    record->duration = record->accelTable.back()[0] - record->accelTable.front()[0];
    return true;
}

bool GroundMotionLibrary::loadFile(const QString& path,
                                   GroundMotionRecord* record,
                                   QString* errorOut) {
    QFile file(path);
    if (!file.open(QIODevice::ReadOnly | QIODevice::Text)) {
        if (errorOut) {
            *errorOut = QStringLiteral("无法打开地震波文件: %1").arg(path);
        }
        return false;
    }
    const QString content = QString::fromUtf8(file.readAll());
    if (record != nullptr) {
        record->name = QFileInfo(path).fileName();
    }
    return parseText(content, record, errorOut);
}

} // namespace gt::analysis
