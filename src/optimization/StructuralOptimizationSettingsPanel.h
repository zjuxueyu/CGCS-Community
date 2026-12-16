#pragma once

#include <QPointer>
#include <QVector>
#include <QWidget>

#include <array>
#include <map>
#include <set>
#include <utility>
#include <vector>

#include "analysis/StructuralOptimizationService.h"
#include "dialogs/OptimizationObjectiveRows.h"

class QCheckBox;
class QDoubleSpinBox;
class QLabel;
class QPushButton;
class QSpinBox;
class QTableWidget;

// Settings column of the 工程结构优化 window: load cases, shape variables,
// prestress groups and objectives, all on one page in sections that fold away.
class StructuralOptimizationSettingsPanel : public QWidget {
    Q_OBJECT

public:
    struct LoadGroupOption {
        int id = 0;
        QString name;
        int loadCount = 0;
    };

    struct LineElementOption {
        int id = 0;
        QString name;
        QString role;
        bool type1 = false;
        // Current prestress EA * initialStrain (N) and EA (N).
        double prestress = 0.0;
        double stiffness = 0.0;
    };

    // What the window is picking, shown as the checked pick button.
    enum class PickTarget {
        None,
        VariableNodes,
        GroupElements,
        UniformityElements
    };

    explicit StructuralOptimizationSettingsPanel(QWidget* parent = nullptr);

    // Load groups and line elements of the baseline. New load groups give one
    // load case with every group at factor 1.
    void setLoadGroupOptions(const std::vector<LoadGroupOption>& groups);
    void setLineElementOptions(const std::vector<LineElementOption>& elements);
    // Characteristic model size (m); new shape variables get bounds scaled to it.
    void setModelSize(double size);
    // A node (or a rigid body, moved as a whole) joins the active variable and
    // leaves any other variable moving it along the same axis. Returns how many
    // nodes and bodies were added.
    int addPickedSubnodesToActiveVariable(const QVector<int>& subnodeIds, const QVector<int>& bodyIds = {});
    // A type1 element joins the active prestress group and leaves any other group.
    int addPickedElementsToActiveGroup(const QVector<int>& elementIds);
    int addPickedUniformityElements(const QVector<int>& elementIds);
    int activeVariableId() const;
    int activeGroupId() const;
    QVector<int> previewSubnodeIds() const;
    QVector<int> previewBodyIds() const;
    QVector<int> previewLineElementIds() const;
    gt::analysis::StructuralOptimizationService::Options options() const;
    // Restores saved settings; the starts and bounds they carry count as entered.
    void setOptions(const gt::analysis::StructuralOptimizationService::Options& options);
    void setPickTarget(PickTarget target);

signals:
    void pickVariableNodesRequested(int variableId);
    void pickGroupElementsRequested(int groupId);
    void pickUniformityElementsRequested();
    void stopPickRequested();
    // Nodes or elements were removed from the panel's sets.
    void selectionsChanged();

private:
    using Service = gt::analysis::StructuralOptimizationService;
    using LoadCase = Service::LoadCase;
    using LoadFactor = LoadCase::LoadFactor;

    struct VariableDraft {
        std::vector<int> subnodeIds;
        // Rigid bodies translated as a whole.
        std::vector<int> bodyIds;
        int axis = 2;
        double lowerBound = -1.0;
        double upperBound = 1.0;
    };

    struct GroupDraft {
        std::vector<int> elementIds;
        // kN; the start follows the members' current mean and the bounds
        // follow the defaults until the user enters a value.
        double startKn = 0.0;
        double lowerKn = 0.0;
        double upperKn = 0.0;
        bool startEdited = false;
        bool boundsEdited = false;
        QPointer<QDoubleSpinBox> startSpin;
        QPointer<QDoubleSpinBox> lowerSpin;
        QPointer<QDoubleSpinBox> upperSpin;
    };

    // A load case in the sequence: the load groups it applies, with their factors.
    // A new case starts from the loads of the case before it, as construction stages do.
    struct LoadCaseDraft {
        QString name;
        std::map<int, double> factors;
    };

    // Objective rows, in table order.
    enum ObjectiveRow {
        DisplacementNormRow = 0,
        MaxDisplacementRow,
        UniformityRow,
        ObjectiveRowCount
    };

    struct PrestressSummary {
        double minKn = 0.0;
        double maxKn = 0.0;
        double meanKn = 0.0;
        double meanStiffness = 0.0;
    };

    void buildUi();
    QWidget* buildLoadCaseGroup();
    QWidget* buildVariableGroup();
    QWidget* buildPrestressGroup();
    QWidget* buildObjectiveGroup();
    // Load cases are edited in a secondary dialog; adding one opens it on the loads of the last case.
    void addLoadCase();
    void editLoadCase(int index);
    void removeSelectedLoadCase();
    bool runLoadCaseDialog(const QString& title, LoadCaseDraft* draft);
    int selectedLoadCaseIndex() const;
    void rebuildLoadCaseTable();
    QString loadCaseSummary(const LoadCaseDraft& draft, const QString& separator) const;
    void rebuildVariableTable();
    void addVariable();
    void removeSelectedVariable();
    void clearSelectedVariable();
    void rebuildGroupTable();
    void addGroup();
    void removeSelectedGroup();
    void clearSelectedGroup();
    void useCurrentPrestress(int groupId);
    // Starts and bounds of the groups nobody has edited follow the members and each other.
    void refreshGroupDefaults();
    PrestressSummary currentPrestress(const std::vector<int>& elementIds) const;
    static int selectedId(const QTableWidget* table, int role, const std::vector<int>& ids);
    static void selectRowWithId(QTableWidget* table, int role, int id);
    void updateObjectiveControls();
    void refreshUniformitySummary();
    std::vector<LoadCase> selectedLoadCases() const;

    std::vector<LoadGroupOption> loadGroups_;
    std::vector<LoadCaseDraft> loadCases_;
    std::vector<LineElementOption> lineElements_;
    std::map<int, VariableDraft> variables_;
    std::map<int, GroupDraft> groups_;
    std::vector<int> uniformityElementIds_;
    int nextVariableId_ = 1;
    int nextGroupId_ = 1;
    double modelSize_ = 0.0;

    QTableWidget* loadCaseTable_ = nullptr;
    QTableWidget* variableTable_ = nullptr;
    QTableWidget* groupTable_ = nullptr;
    QPushButton* variablePickButton_ = nullptr;
    QPushButton* groupPickButton_ = nullptr;

    std::array<gt::ui::ObjectiveRow, ObjectiveRowCount> objectives_;
    QLabel* uniformitySummaryLabel_ = nullptr;
    QPushButton* pickUniformityButton_ = nullptr;
    QPushButton* clearUniformityButton_ = nullptr;
    QCheckBox* keepCableTensionCheck_ = nullptr;

    QSpinBox* maxIterationsSpin_ = nullptr;
};
