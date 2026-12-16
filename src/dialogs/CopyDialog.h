#pragma once

#include <QDialog>
#include <QVector3D>
#include <array>

class QComboBox;
class QDoubleSpinBox;
class QPushButton;
class QSpinBox;

namespace gt::ui {
class UnitValueWidget;
}

class CopyDialog : public QDialog {
    Q_OBJECT

public:
    enum class Mode {
        Translate = 0,
        Rectangular,
        Circular
    };

    struct Result {
        Mode mode = Mode::Translate;
        QVector3D delta = QVector3D(1.0f, 0.0f, 0.0f);
        int copyCount = 1;
        std::array<int, 3> rectangularCounts = {2, 1, 1};
        QVector3D spacing = QVector3D(1.0f, 1.0f, 1.0f);
        QVector3D center = QVector3D(0.0f, 0.0f, 0.0f);
        double radius = 1.0;
        int totalCount = 6;
        double totalAngleDeg = 360.0;
    };

    // exec() 的返回值：用户点了“在绘图区点选中心”。调用方拾取后用 setCenter 写回并再次 exec()。
    static constexpr int PickCenterResult = 2;

    explicit CopyDialog(const QString& titleText,
                        const QString& headerText,
                        const QStringList& allowedModes,
                        QWidget* parent = nullptr);

    Result result() const;
    void setCenter(const QVector3D& center);
    void setRadius(double radius);

private:
    void updateUiState();
    QString currentModeKey() const;
    int pageIndexForModeKey(const QString& modeKey) const;

    QStringList allowedModes_;
    QComboBox* modeCombo_ = nullptr;
    gt::ui::UnitValueWidget* dxSpin_ = nullptr;
    gt::ui::UnitValueWidget* dySpin_ = nullptr;
    gt::ui::UnitValueWidget* dzSpin_ = nullptr;
    QSpinBox* copyCountSpin_ = nullptr;
    QSpinBox* countXSpin_ = nullptr;
    QSpinBox* countYSpin_ = nullptr;
    QSpinBox* countZSpin_ = nullptr;
    gt::ui::UnitValueWidget* spacingXSpin_ = nullptr;
    gt::ui::UnitValueWidget* spacingYSpin_ = nullptr;
    gt::ui::UnitValueWidget* spacingZSpin_ = nullptr;
    gt::ui::UnitValueWidget* centerXSpin_ = nullptr;
    gt::ui::UnitValueWidget* centerYSpin_ = nullptr;
    gt::ui::UnitValueWidget* centerZSpin_ = nullptr;
    QPushButton* pickCenterButton_ = nullptr;
    gt::ui::UnitValueWidget* radiusSpin_ = nullptr;
    QSpinBox* totalCountSpin_ = nullptr;
    gt::ui::UnitValueWidget* totalAngleSpin_ = nullptr;
};
