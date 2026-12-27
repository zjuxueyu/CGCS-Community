#pragma once

#include <QJsonObject>
#include <QWidget>
#include <functional>

class ContactFaceView;
class QCheckBox;
class QComboBox;
class QLineEdit;
class QListWidget;
class QPushButton;
class QLabel;
class QTableWidget;
class QTabWidget;
namespace gt::model { class GuiModel; }

namespace gt::ui {

// The parameter table owns the editable draft. This page presents the same
// rows spatially; there is no second set of contact parameters to reconcile.
class ContactPairPanel final : public QWidget {
public:
    struct ModelControls {
        QComboBox* method;
        QLabel* restitutionLabel;
        QLineEdit* restitution;
        QCheckBox* automatic;
        QPushButton* bodies;
    };
    using StorePair = std::function<void(int,const QJsonObject&)>;
    ContactPairPanel(const model::GuiModel& model, QTableWidget* table, QPushButton* add,
                     QPushButton* replace, QPushButton* remove, const StorePair& storePair,
                     ModelControls dynamics, QWidget* parent);
    void reload(bool animate = true);
    void setDynamicPolicy(bool unified, bool overridden);
private:
    void select(int index, bool animate);
    void focus(int index, bool animate = true);
    void syncFaceOptions(const QJsonObject& row);
    const model::GuiModel& model_;
    QTableWidget* table_;
    QListWidget* list_;
    ContactFaceView* view_;
    QPushButton *replace_, *remove_, *locate_;
    QLabel *currentPair_, *empty_, *dampingLabel_, *staticScope_;
    QWidget* form_;
    QList<QWidget*> pairFields_;
    QComboBox *method_, *type_;
    QCheckBox *reverse_, *isolate_;
    QLineEdit *stiffness_, *friction_, *damping_;
    QList<QJsonObject> rows_;
};

const QStringList& surfaceColumns();
QJsonObject contactRow(const QTableWidget* table, int index, const QStringList& keys,
                        int* invalidColumn = nullptr);
QWidget* addCollisionBodiesPage(const model::GuiModel& draft, QCheckBox* automatic,
                                QPushButton* shortcut, QTabWidget* tabs);
bool applyCollisionBodies(model::GuiModel& model, QWidget* page);

} // namespace gt::ui
