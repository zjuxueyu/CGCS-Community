#pragma once

#include "analysis/DynamicAnalysisTypes.h"

#include <array>
#include <limits>
#include <optional>
#include <vector>

namespace gt::model { class GuiModel; }

namespace gt::ui {
using ActuatorPoints = std::vector<std::array<double, 2>>;
bool validActuatorPoints(const ActuatorPoints& points);

struct ActuatorSchedule {
    enum class Kind { Cable, Pressure, Volume, Support };
    int id = 0;
    int segmentIndex = 0;
    // A saved whole-line command is displayed at its historical inlet, span 1.
    bool legacyWhole = false;
    int subnodeId = 0;
    QString axis;
    std::vector<int> membranes;
    QString title;
    Kind kind = Kind::Cable;
    double base = 0., external = 0.;
    bool enabled = false;
    bool untouched = true;
    int order = std::numeric_limits<int>::max();
    QString issue;
    ActuatorPoints points;  // Time (s) and SI increments, before display scaling.
    std::optional<analysis::DrivenCableSchedule> original;

    double scale() const;
    QString unit() const;
    QString quantity() const;
    QString mode() const;
    QString description() const;
    double value(double t) const;
};

// A task-local draft. Group indices refer to curves, never to the solver
// table. Editing a curve does not change which members are active.
class ActuatorSchedules {
public:
    ActuatorSchedules(const model::GuiModel& model, const analysis::DynamicAnalysisOptions& options,
                      bool pneumatic, bool supports = false);
    std::vector<ActuatorSchedule> curves;

    void setDuration(double seconds);
    void setPoints(int index, const ActuatorPoints& points);
    std::vector<int> members(int index) const;
    bool cableFrictionEnabled() const { return friction_; }
    void setCableFriction(bool enabled) { friction_ = enabled; }
    bool multipleSpansOnOneCable() const;
    void applyCableSelection(const std::vector<std::vector<int>>& groups);
    void setGroups(const std::vector<std::vector<int>>& groups);
    QString problem(int index) const;
    QString error() const;
    void save(analysis::DynamicAnalysisOptions& options) const;

private:
    bool air_, supports_, friction_;
    std::vector<std::vector<int>> groups_;
    std::vector<int> membership_;
};
} // namespace gt::ui
