#include "model/SectionGeometry.h"
#include "model/SectionLibraryService.h"
#include "model/SectionTorsion.h"

#include <QCoreApplication>
#include <QJsonObject>
#include <QSet>

#include <cmath>
#include <functional>
#include <iostream>
#include <numbers>
#include <stdexcept>
#include <string>

namespace {

using gt::sections::SectionGeometry;
using gt::sections::computeSectionGeometry;

std::size_t checks = 0;

void require(bool condition, const std::string& message) {
    ++checks;
    if (!condition) {
        throw std::runtime_error(message);
    }
}

void requireNear(double actual, double expected, double relativeTolerance, const std::string& what) {
    const double error = std::abs(actual - expected) / std::max(std::abs(expected), 1.0e-300);
    require(error <= relativeTolerance,
            what + ": expected " + std::to_string(expected) + ", got " + std::to_string(actual) + " (rel. error "
                + std::to_string(error) + ")");
}

constexpr double cm2 = 1.0e-4;
constexpr double cm4 = 1.0e-8;

SectionGeometry profile(const QString& name) {
    for (const gt::sections::SteelProfileRecord& record : gt::sections::steelProfileLibrary()) {
        if (record.name == name) {
            return computeSectionGeometry(record.sectionParameters);
        }
    }
    throw std::runtime_error("profile missing from library: " + name.toStdString());
}

void plateModelMatchesClosedForm() {
    const SectionGeometry h = computeSectionGeometry({{"shape", "h"}, {"height", 0.3}, {"flangeWidth", 0.15},
                                                      {"webThickness", 0.008}, {"flangeThickness", 0.012}});
    require(h.valid, "welded H is valid");
    requireNear(h.area, 2 * 0.15 * 0.012 + 0.276 * 0.008, 1e-12, "H area");
    requireNear(h.inertiaY, (0.15 * std::pow(0.3, 3) - 0.142 * std::pow(0.276, 3)) / 12, 1e-12, "H Iy");
    requireNear(h.inertiaZ, (2 * 0.012 * std::pow(0.15, 3) + 0.276 * std::pow(0.008, 3)) / 12, 1e-12, "H Iz");
    requireNear(h.extremeZ, 0.15, 1e-12, "H extreme z");
    require(h.plates.size() == 3, "H has three plates");

    const SectionGeometry rect = computeSectionGeometry({{"shape", "rectangular"}, {"outerWidth", 0.2},
                                                         {"outerHeight", 0.3}, {"innerWidth", 0.18},
                                                         {"innerHeight", 0.27}});
    requireNear(rect.area, 0.2 * 0.3 - 0.18 * 0.27, 1e-12, "hollow rectangle area");
    requireNear(rect.inertiaY, (0.2 * std::pow(0.3, 3) - 0.18 * std::pow(0.27, 3)) / 12, 1e-12, "hollow rect Iy");
    requireNear(rect.torsionConstant, gt::model::rectangularSectionTorsion(0.2, 0.3, 0.18, 0.27), 1e-12, "hollow rect J");
    require(rect.plates.size() == 4, "hollow rectangle is drawn as four plates");

    const SectionGeometry box = computeSectionGeometry({{"shape", "box"}, {"outerWidth", 0.2}, {"outerHeight", 0.3},
                                                        {"webThickness", 0.01}, {"flangeThickness", 0.015}});
    requireNear(box.area, rect.area, 1e-12, "box equals hollow rectangle");
    requireNear(box.inertiaY, rect.inertiaY, 1e-12, "box Iy equals hollow rectangle");
    requireNear(box.torsionConstant, rect.torsionConstant, 1e-12, "box J equals hollow rectangle");

    const SectionGeometry tube = computeSectionGeometry({{"shape", "circular"}, {"outerDiameter", 0.114},
                                                         {"innerDiameter", 0.106}});
    require(tube.round && tube.valid, "tube is round");
    requireNear(tube.area, std::numbers::pi / 4 * (0.114 * 0.114 - 0.106 * 0.106), 1e-12, "tube area");
}

void monosymmetricShapesUseTheirCentroid() {
    // T 200x200x10x20: flange on top.
    const SectionGeometry tee = computeSectionGeometry({{"shape", "t"}, {"height", 0.2}, {"flangeWidth", 0.2},
                                                        {"webThickness", 0.01}, {"flangeThickness", 0.02}});
    const double af = 0.2 * 0.02;
    const double aw = 0.18 * 0.01;
    const double zc = (af * 0.19 + aw * 0.09) / (af + aw);
    requireNear(tee.area, af + aw, 1e-12, "T area");
    requireNear(tee.extremeZ, zc, 1e-12, "T extreme fibre is the web tip");
    requireNear(tee.inertiaY,
                0.2 * std::pow(0.02, 3) / 12 + af * std::pow(0.19 - zc, 2) + 0.01 * std::pow(0.18, 3) / 12
                    + aw * std::pow(0.09 - zc, 2),
                1e-12, "T Iy about centroid");
    double plateMoment = 0.0;
    for (const auto& plate : tee.plates) {
        plateMoment += plate.width * plate.height * plate.centerZ;
    }
    require(std::abs(plateMoment) < 1e-15, "T plates are centred on the centroid");

    // Unequal angle: the long leg lies along y, so Iz (integral of y^2) dominates.
    const SectionGeometry angle = computeSectionGeometry({{"shape", "l"}, {"width", 0.1}, {"height", 0.05},
                                                          {"thickness", 0.008}});
    require(angle.inertiaZ > 2.0 * angle.inertiaY, "unequal angle keeps Iy/Iz on the geometric axes");

    const SectionGeometry single = computeSectionGeometry({{"shape", "l"}, {"width", 0.075}, {"height", 0.075},
                                                           {"thickness", 0.006}});
    const SectionGeometry pair = computeSectionGeometry({{"shape", "double_angle"}, {"width", 0.075},
                                                         {"height", 0.075}, {"thickness", 0.006}, {"gap", 0.01}});
    requireNear(pair.area, 2 * single.area, 1e-12, "2L area");
    requireNear(pair.inertiaY, 2 * single.inertiaY, 1e-9, "2L Iy");
    const double yc = 0.075 - single.extremeY;  // single-angle centroid from its heel
    requireNear(pair.inertiaZ, 2 * (single.inertiaZ + single.area * std::pow(0.005 + yc, 2)), 1e-9, "2L Iz with gap");

    const SectionGeometry lipped = computeSectionGeometry({{"shape", "lipped_channel"}, {"height", 0.16},
                                                           {"flangeWidth", 0.06}, {"lipLength", 0.02},
                                                           {"thickness", 0.0025}});
    requireNear(lipped.area, 0.0025 * (0.16 + 2 * 0.0575 + 2 * 0.0175), 1e-12, "C purlin area");
    const SectionGeometry cross = computeSectionGeometry({{"shape", "cross"}, {"height", 0.3}, {"width", 0.2},
                                                          {"webThickness", 0.012}, {"flangeThickness", 0.01}});
    requireNear(cross.area, 0.3 * 0.012 + 0.188 * 0.01, 1e-12, "cross area");
    const SectionGeometry mono = computeSectionGeometry({{"shape", "mono_i"}, {"height", 0.5},
                                                         {"topFlangeWidth", 0.2}, {"topFlangeThickness", 0.012},
                                                         {"bottomFlangeWidth", 0.3}, {"bottomFlangeThickness", 0.016},
                                                         {"webThickness", 0.008}});
    requireNear(mono.area, 0.2 * 0.012 + 0.3 * 0.016 + 0.472 * 0.008, 1e-12, "mono-symmetric I area");
    require(mono.extremeZ > 0.25, "mono-symmetric I extreme fibre is on the narrow flange side");
}

// Reference values from the GB/T 706-2016 and GB/T 11263-2017 property tables.
void rolledProfilesMatchStandardTables() {
    struct Reference {
        const char* name;
        double area;     // cm2
        double ix;       // cm4, strong axis (Iy here)
        double iy;       // cm4, weak axis (Iz here)
    };
    const Reference references[] = {
        {"HW300×300×10×15", 118.5, 20200, 6750},
        {"HN400×200×8×13", 83.37, 23500, 1740},
        {"HN600×200×11×17", 131.7, 75600, 2270},
        {"I20a", 35.578, 2370, 158},
        {"I40a", 86.112, 21700, 660},
        {"[10", 12.748, 198, 25.6},
        {"[20a", 28.837, 1780, 128},
        {"L50×5", 4.803, 11.21, 11.21},
        {"L100×10", 19.261, 179.51, 179.51},
    };
    for (const Reference& reference : references) {
        const SectionGeometry geometry = profile(QString::fromUtf8(reference.name));
        const std::string name = reference.name;
        require(geometry.valid, name + " is valid");
        requireNear(geometry.area, reference.area * cm2, 0.008, name + " area");
        requireNear(geometry.inertiaY, reference.ix * cm4, 0.015, name + " strong-axis inertia");
        requireNear(geometry.inertiaZ, reference.iy * cm4, 0.03, name + " weak-axis inertia");
    }
    // Centroid distances from the web back / heel.
    requireNear(0.073 - profile("[20a").extremeY, 0.0201, 0.03, "[20a z0");
    requireNear(0.100 - profile("L100×10").extremeY, 0.0284, 0.03, "L100x10 z0");
}

void libraryIsComplete() {
    QString error;
    const auto records = gt::sections::steelProfileLibrary(&error);
    require(error.isEmpty(), "library loads without error: " + error.toStdString());
    require(records.size() > 400, "library has the standard series");
    QSet<QString> names;
    QSet<QString> series;
    for (const auto& record : records) {
        require(!names.contains(record.name), "unique profile name " + record.name.toStdString());
        names.insert(record.name);
        series.insert(record.series);
        const SectionGeometry geometry = computeSectionGeometry(record.sectionParameters);
        require(geometry.valid && geometry.area > 0 && geometry.torsionConstant > 0,
                "valid geometry for " + record.name.toStdString());
        require(geometry.shape == record.shape, "shape round-trips for " + record.name.toStdString());
    }
    for (const char* key : {"HW", "HM", "HN", "I", "C", "L", "SHS", "RHS", "CF_C", "CHS"}) {
        require(series.contains(QString::fromLatin1(key)), std::string("series present: ") + key);
    }
}

} // namespace

int main(int argc, char** argv) {
    QCoreApplication app(argc, argv);
    int failures = 0;
    const std::pair<const char*, std::function<void()>> cases[] = {
        {"plate model matches closed form", plateModelMatchesClosedForm},
        {"monosymmetric shapes use their centroid", monosymmetricShapesUseTheirCentroid},
        {"rolled profiles match standard tables", rolledProfilesMatchStandardTables},
        {"library is complete", libraryIsComplete},
    };
    for (const auto& [name, run] : cases) {
        try {
            run();
            std::cout << "PASS " << name << "\n";
        } catch (const std::exception& error) {
            ++failures;
            std::cout << "FAIL " << name << ": " << error.what() << "\n";
        }
    }
    std::cout << checks << " checks, " << failures << " failed cases\n";
    return failures == 0 ? 0 : 1;
}
