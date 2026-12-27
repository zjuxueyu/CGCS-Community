#pragma once

#include <QDialog>
#include <QJsonObject>
#include <QVector>
#include <functional>

namespace gt::model { class GuiModel; }
namespace gt::ui { class UnitValueWidget; }
class QCheckBox;
class QComboBox;
class QDoubleSpinBox;
class QLabel;
class QLineEdit;
class QPlainTextEdit;
class QPushButton;
class QSpinBox;

class AxialSpringDialog final : public QDialog {
public:
    AxialSpringDialog(const gt::model::GuiModel& model, int editId, QWidget* parent = nullptr);

    void setEndpoints(int a, int b);
    void pick(int id);
    std::function<void(const QVector<int>&)> onEndpointsChanged;
    std::function<bool(const QString&, int, int, const QJsonObject&)> applyChanges;


private:
    void endpointsChanged();
    void refresh();
    QJsonObject settings(QString* error) const;

    const gt::model::GuiModel& model_;
    QJsonObject original_;
    QLineEdit* name_ = nullptr;
    QComboBox* mode_ = nullptr;
    QSpinBox* a_ = nullptr;
    QSpinBox* b_ = nullptr;
    QLabel* info_ = nullptr;
    gt::ui::UnitValueWidget* free_ = nullptr;
    gt::ui::UnitValueWidget* extension_ = nullptr;
    QPushButton* reset_ = nullptr;
    gt::ui::UnitValueWidget* stiffness_ = nullptr;
    QDoubleSpinBox* damping_ = nullptr;
    gt::ui::UnitValueWidget* mass_ = nullptr;
    QCheckBox* stop_ = nullptr;
    gt::ui::UnitValueWidget* solid_ = nullptr;
    gt::ui::UnitValueWidget* stopK_ = nullptr;
    QCheckBox* nonlinear_ = nullptr;
    QString initialCurve_;
    QPlainTextEdit* curve_ = nullptr;
    gt::ui::UnitValueWidget* diameter_ = nullptr;
    gt::ui::UnitValueWidget* wire_ = nullptr;
    gt::ui::UnitValueWidget* width_ = nullptr;
    QDoubleSpinBox* turns_ = nullptr;
    QLabel* status_ = nullptr;
    QPushButton* ok_ = nullptr;

    double length_ = 0.;
    bool matchLength_ = true;
    bool sizeFromLength_ = true;
};
