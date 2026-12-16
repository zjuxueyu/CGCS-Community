#pragma once
#include <QWidget>
#include <QHash>
#include <functional>
#include "model/RealJointBuilder.h"
class QFormLayout;
class QComboBox;
class QDoubleSpinBox;
class QSpinBox;
class QCheckBox;
namespace gt::ui {
class UnitValueWidget;
class RealJointOptionsWidget : public QWidget {
public:
    explicit RealJointOptionsWidget(QWidget* parent = nullptr);
    gt::model::RealJointOptions options() const;
    void setOptions(const gt::model::RealJointOptions& options);
    void updateFields();
    std::function<void()> onChanged;
private:
    bool loading_ = false;
    QJsonObject base_;
    QHash<QString, UnitValueWidget*> lengths_;
    QHash<QString, QDoubleSpinBox*> scalars_;
    QHash<QString, QSpinBox*> integers_;
    QHash<QString, QComboBox*> choices_;
    QHash<QString, QCheckBox*> flags_;
    QHash<QString, QWidget*> fields_;
    QHash<QString, QFormLayout*> forms_;
    void changed();
};
}
