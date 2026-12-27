#pragma once

#include "analysis/FormFindingTypes.h"
#include "analysis/PulleyCable.h"
#include "analysis/MechanismPlane.h"

#include <QJsonArray>
#include <QJsonObject>
#include <string>
#include <unordered_map>

namespace gt::analysis {

inline void applyPulleyOptions(SolverTables& tables, const QJsonObject& options) {
    const auto value = options.value("pulleys");
    if (value.isUndefined()) return;
    if (!value.isArray())
        throw std::invalid_argument("robotDynamics.pulleys must be an array.");
    tables.pulleys = value.toArray();
}

struct PulleyCableRow {
    int elementId;
    double radius;
    int side;
    std::array<int, 3> nodes; // zero-based solver rows in A, C, B order

    std::array<int, 3> axes{0,1,2};
    std::array<int, 2> ends{-1,-1}; // optional straight runs D-A, B-E

    template<class PointAt>
    auto length(PointAt pointAt) const {
        try {
            const auto local = [&](int id) { return mechanismCoordinates(pointAt(id), axes); };
            auto total = pulleyCableLength(local(nodes[0]), local(nodes[1]), local(nodes[2]), radius, side);
            for (int i : {0,1}) if (ends[i]>=0) {
                using std::sqrt;
                const auto a=pointAt(ends[i]), b=pointAt(nodes[2*i]);
                const auto x=a[0]-b[0], y=a[1]-b[1], z=a[2]-b[2];
                const auto d=sqrt(x*x+y*y+z*z);
                if constexpr (std::is_floating_point_v<decltype(total)>)
                    if (!(d>1.e-12) || !std::isfinite(d)) throw std::invalid_argument("Invalid cable end span.");
                total += d;
            }
            return total;
        } catch (const std::invalid_argument& e) {
            throw std::invalid_argument("Cable #" + std::to_string(elementId) + ": " + e.what());
        }
    }

    double lengthAt(const gt::math::Matrix& coords) const {
        return length([&](int i) {
            if (i >= coords.rows() || coords.cols() < 3)
                throw std::invalid_argument("Missing solved pulley coordinates.");
            return std::array<double, 3>{coords(i, 0), coords(i, 1), coords(i, 2)};
        });
    }

    double lengthAt(const SolverTables& tables,
                    const std::unordered_map<int, gt::math::Vector3>& coords) const {
        return length([&](int i) {
            const auto& xyz = coords.at(tables.solverNodeToSubnodeId.at(i));
            return std::array<double, 3>{xyz[0], xyz[1], xyz[2]};
        });
    }
};

// Only explicitly configured three- or five-node rows are redirected. All ordinary
// continuous cables keep the existing polyline expression and force law.
inline std::unordered_map<int, PulleyCableRow> pulleyCableRows(const SolverTables& tables) {
    std::unordered_map<int, PulleyCableRow> rows;
    if (tables.pulleys.isEmpty()) return rows;
    const auto& elements = tables.elementTable;
    const auto& ids = tables.lineElementIds;
    const int offset = static_cast<int>(elements.rows()) - static_cast<int>(ids.size());
    for (const auto& value : tables.pulleys) {
        const auto spec = value.toObject();
        const int id = spec.value("elementId").toInt();
        const int side = spec.contains("side") ? spec.value("side").toInt() : 1;
        const double radius = spec.value("radius").toDouble();
        const auto it = std::find(ids.begin(), ids.end(), id);
        if (id <= 0 || it == ids.end() || offset < 0)
            throw std::invalid_argument("Unknown pulley cable element #" + std::to_string(id));
        const int row = offset + static_cast<int>(it - ids.begin());
        const auto prefix = "Pulley cable #" + std::to_string(id) + ": ";
        if (rows.contains(row))
            throw std::invalid_argument(prefix + "duplicate definition.");
        if (!(radius > 0.) || !std::isfinite(radius) || (side != 1 && side != -1))
            throw std::invalid_argument(prefix + "expected radius > 0 and side +1 or -1.");
        const bool tails = elements.cols() >= 11 && elements(row,5)==5.;
        if (elements.cols() < 9 || (!tails && elements(row,5)!=3.))
            throw std::invalid_argument(prefix + "expected A-C-B or D-A-C-B-E.");
        const int nodeCount = tables.nodeTable.rows() ? static_cast<int>(tables.nodeTable.rows())
                            : static_cast<int>(tables.solverNodeToSubnodeId.size());
        if (elements(row, 1) == 0.) {
            if (!(elements(row, 3) >= 0.) || !std::isfinite(elements(row, 3)))
                throw std::invalid_argument(prefix + "prescribed tension must be finite and nonnegative.");
        } else if (elements(row, 1) != 1. || !(elements(row, 2) >= 0.) || !std::isfinite(elements(row, 2))
                   || !(elements(row, 4) > 0.) || !std::isfinite(elements(row, 4))) {
            throw std::invalid_argument(prefix + "invalid elastic cable stiffness or rest length.");
        }
        PulleyCableRow pulley{id, radius, side, {}, mechanismAxes(spec.value("plane"))};
        for (int j = 0; j < (tails ? 5 : 3); ++j) {
            const double node = elements(row, 6 + j);
            if (!(node >= 1 && node <= nodeCount) || node != std::floor(node))
                throw std::invalid_argument(prefix + "invalid solver node.");
            const int site=static_cast<int>(node)-1;
            if (tails && (j==0 || j==4)) pulley.ends[j/4]=site;
            else pulley.nodes[j-int(tails)]=site;
        }
        const auto& n = pulley.nodes;
        if (n[0] == n[1] || n[0] == n[2] || n[1] == n[2])
            throw std::invalid_argument(prefix + "A, C, B must be distinct nodes.");
        rows.emplace(row, pulley);
    }
    return rows;
}

inline double pulleyCableLengthAt(const FormFindingResult& frame, int elementId) {
    for (const auto& [row, pulley] : pulleyCableRows(frame.tables))
        if (pulley.elementId == elementId)
            return pulley.lengthAt(frame.tables, frame.solvedSubnodeCoords);
    throw std::invalid_argument("Result frame has no pulley cable #" + std::to_string(elementId));
}

} // namespace gt::analysis
