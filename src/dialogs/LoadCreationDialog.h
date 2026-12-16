#pragma once

#include <QDialog>
#include <QVector3D>
#include <vector>

#include "model/GuiModel.h"
#include "units/UnitSystem.h"

class QComboBox;
class QCheckBox;
class QDoubleSpinBox;
class QLabel;
class QLineEdit;

namespace gt::ui {
class UnitValueWidget;
}

class LoadCreationDialog : public QDialog {
    Q_OBJECT

public:
    struct Result {
        int targetSubnodeId = 0;
        int loadGroupId = 0;
        QString newLoadGroupName;
        QVector3D force = QVector3D(0.0f, 0.0f, 0.0f);
        bool overwriteGroup = true;
        bool overwriteFx = true;
        bool overwriteFy = true;
        bool overwriteFz = true;
    };

    explicit LoadCreationDialog(const gt::model::GuiModel& guiModel,
                                int preferredSubnodeId = 0,
                                QWidget* parent = nullptr,
                                bool batchMode = false);
    explicit LoadCreationDialog(const gt::model::GuiModel& guiModel,
                                const Result& initialValue,
                                QWidget* parent = nullptr,
                                bool batchMode = false);

    Result result() const;
    void setDialogTitles(const QString& windowTitle, const QString& headline, const QString& hint = QString());
    void setComponentQuantity(gt::units::Quantity quantity);

private:
    void updateGroupState();

    bool batchMode_ = false;
    QComboBox* targetCombo_ = nullptr;
    QComboBox* groupCombo_ = nullptr;
    QLineEdit* newGroupNameEdit_ = nullptr;
    gt::ui::UnitValueWidget* fxSpin_ = nullptr;
    gt::ui::UnitValueWidget* fySpin_ = nullptr;
    gt::ui::UnitValueWidget* fzSpin_ = nullptr;
    QCheckBox* groupCheck_ = nullptr;
    QCheckBox* fxCheck_ = nullptr;
    QCheckBox* fyCheck_ = nullptr;
    QCheckBox* fzCheck_ = nullptr;
    QLabel* titleLabel_ = nullptr;
};
