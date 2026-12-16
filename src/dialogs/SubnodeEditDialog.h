#pragma once

#include <QDialog>
#include <QVector3D>

class QCheckBox;
class QDoubleSpinBox;
class QLineEdit;

namespace gt::ui {
class UnitValueWidget;
}

class SubnodeEditDialog : public QDialog {
    Q_OBJECT

public:
    struct Result {
        QString name;
        QVector3D coord = QVector3D(0.0f, 0.0f, 0.0f);
        bool active = true;
    };

    explicit SubnodeEditDialog(const QString& initialName,
                               const QVector3D& initialCoord,
                               bool initialActive,
                               QWidget* parent = nullptr);

    Result result() const;

private:
    QLineEdit* nameEdit_ = nullptr;
    gt::ui::UnitValueWidget* xSpin_ = nullptr;
    gt::ui::UnitValueWidget* ySpin_ = nullptr;
    gt::ui::UnitValueWidget* zSpin_ = nullptr;
    QCheckBox* activeCheck_ = nullptr;
};
