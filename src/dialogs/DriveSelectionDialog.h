#pragma once
#include <QDialog>
#include <QJsonArray>
#include <QSet>
#include <vector>
class SceneViewportWidget;
class QTableWidget;
class QStackedWidget;
class QPushButton;
class QCheckBox;
class QLabel;
class QListWidget;
namespace gt::model { class GuiModel; }
namespace gt::ui {
class ActuatorSchedules;

struct JointChoice {
    int id;
    QString axis, title;
    bool enabled;
};

// Selections and group membership remain local until OK.
class DriveSelectionDialog final : public QDialog {
public:
    enum Page { Joint, Cable, Chamber, Support };
    static QString pageTitle(Page page);
    static constexpr int MainViewport = 7;
    DriveSelectionDialog(QWidget* parent, const model::GuiModel& model, const QJsonArray& definitions,
                         double time, const std::vector<JointChoice>& joints, const ActuatorSchedules& cables,
                         const ActuatorSchedules& air, Page page, int index,
                         const std::vector<JointChoice>& supports = {});
    int exec() override;
    bool checked(Page kind, int index) const;
    std::vector<std::vector<int>> cableGroups() const;
    Page page() const;
    int selected() const;
    void pickInViewport();

private:
    const model::GuiModel& model;
    const ActuatorSchedules& lines;
    const ActuatorSchedules& chambers;
    SceneViewportWidget* viewport;
    int viewportResult = -1;
    bool picking = false;
    QStackedWidget* pages;
    QTableWidget *joints, *loads, *supports, *candidateLines;
    QListWidget *groups, *members;
    QLabel *hint, *summary;
    QPushButton *remove, *split, *drop;
    QCheckBox* whole;
    std::vector<std::vector<int>> sets;
    QSet<int> eligible;
    void showSelection();
    void redrawGroups(int index);
    void pickCables(const QSet<int>& rows, bool toggle);
    void pickObjects(const QSet<int>& ids, bool toggle);
    void highlight();
    QTableWidget* table(Page kind) const;
    void count();
    bool confirm();
};
}
