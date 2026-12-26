#pragma once

#include "model/GuiModel.h"
#include "ui/ChineseLocalization.h"
#include "ui/UnitValueWidget.h"

#include <QFormLayout>
#include <QGroupBox>
#include "ui/UiLanguage.h"

namespace gt::ui {

class JointStiffnessWidget : public QGroupBox {
public:
  explicit JointStiffnessWidget(QWidget* parent)
      : QGroupBox(isEnglish() ? QStringLiteral("Joint stiffness")
                              : QStringLiteral("运动副刚度"),
                  parent),
        form_(new QFormLayout(this)), sliding_(new UnitValueWidget(units::Quantity::LineStiffness, this)),
        rotational_(new UnitValueWidget(units::Quantity::RotationalStiffness, this)) {
      for (auto* input : {sliding_, rotational_}) {
          input->setRange(0.0, 1.0e18);
          input->setDecimals(12);
          input->setSiValue(0.0);
      }
      form_->addRow(QStringLiteral("Sliding stiffness"), sliding_);
      form_->addRow(QStringLiteral("Rotational stiffness"), rotational_);
      setToolTip(QStringLiteral("Zero disables the spring. The initial configuration is unstressed."));
  }

    void setJointType(const QString& type) {
        type_ = type;
        const bool slide = type == QStringLiteral("prismatic") || type == QStringLiteral("cylindrical");
        const bool rotate = type == QStringLiteral("revolute") || type == QStringLiteral("cylindrical")
                            || type == QStringLiteral("spherical");
        form_->setRowVisible(sliding_, slide);
        form_->setRowVisible(rotational_, rotate);
        setVisible(slide || rotate);
        rotational_->setToolTip(type == QStringLiteral("spherical")
            ? zhText(QStringLiteral("The same stiffness applies about all three axes. Both ends need rotational DOFs."))
            : QString());
    }

    void setValue(const model::JointStiffness& value) {
        setMotors({});
        sliding_->setSiValue(value.sliding);
        rotational_->setSiValue(value.rotational);
    }

    model::JointStiffness value() const {
        return model::JointStiffness{sliding_->siValue(), rotational_->siValue()}.forType(type_);
    }

    model::JointMotors motors() const {
        return motorType_ == type_ ? motors_ : model::JointMotors{};
    }
    void setMotors(const model::JointMotors& list) {
        motors_ = list;
        motorType_ = type_;
    }

private:
  // Preserve old file data during geometry edits. New drives belong to analysis tasks.
  QString motorType_;
  model::JointMotors motors_;
  QFormLayout* form_;
  UnitValueWidget* sliding_;
  UnitValueWidget* rotational_;
  QString type_;
};

} // namespace gt::ui
