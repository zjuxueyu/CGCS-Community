#pragma once

#include <QDialog>
#include <QPointer>
#include <functional>

#include "SceneViewportWidget.h"
#include "model/GuiModel.h"

class QComboBox;
class QDoubleSpinBox;
class QGroupBox;
class QLabel;
class QLineEdit;
class QPushButton;
class QCheckBox;

namespace gt::ui {
class UnitValueWidget;
}

class LoadCreationManager : public QObject {
    Q_OBJECT

public:
    enum class LoadMode {
        Point,
        Line,
        FittedSurface,
        Temperature,
        Inflation
    };

    struct Callbacks {
        std::function<bool()> captureUndoSnapshot;
        std::function<void()> discardUndoSnapshot;
        std::function<void()> refreshModelView;
        std::function<void(const QString&)> setStatusText;
        std::function<void()> clearStatusText;
    };

    struct TargetInfo {
        int subnodeId = 0;
        int ownerId = 0;
        QString ownerLabel;
        QString subnodeLabel;
        bool isValid() const noexcept { return subnodeId > 0 && ownerId > 0; }
    };

    struct LineTargetInfo {
        gt::model::LineLoadTargetKind kind = gt::model::LineLoadTargetKind::LineElement;
        int elementId = 0;
        QString label;
        bool isValid() const noexcept { return elementId > 0; }
    };

    struct MembraneTargetInfo {
        int elementId = 0;
        QString label;
        bool isValid() const noexcept { return elementId > 0; }
    };

    LoadCreationManager(gt::model::GuiModel& guiModel,
                        SceneViewportWidget* viewport,
                        QWidget* ownerWidget,
                        Callbacks callbacks);
    ~LoadCreationManager() override;

    void open();
    void openWithInitialSelection(const QVector<int>& subnodeIds);
    void openWithInitialElementSelection(const QVector<int>& elementIds,
                                         const QVector<int>& beamElementIds,
                                         LoadMode preferredMode = LoadMode::Temperature);
    void setTargetsFromBoxSelection(const QVector<int>& subnodeIds);
    void setLineTargetsFromBoxSelection(const QVector<int>& elementIds,
                                        const QVector<int>& beamElementIds);
    void setMembraneTargetsFromBoxSelection(const QVector<int>& elementIds);
    void close();
    bool isOpen() const noexcept;
    bool isLineMode() const noexcept;
    bool isInflationMode() const noexcept;
    bool isElementTargetMode() const noexcept;

private slots:
    void handleSubnodePicked(int subnodeId);
    void handleElementPicked(int elementId);
    void handleBeamElementPicked(int beamElementId);
    void applyLoad();

private:
    void ensureDialog();
    void buildDialog();
    void resetState();
    void refreshLabels();
    void refreshPreview();
    void clearViewportGuidance();
    void setHint(const QString& text);
    void showInflationError(const QString& text);
    void startPick();
    TargetInfo resolveTarget(int subnodeId) const;
    void setTargetsFromSubnodeIds(const QVector<int>& subnodeIds);
    void setLineTargetsFromIds(const QVector<int>& elementIds,
                               const QVector<int>& beamElementIds);
    void updateGroupState();
    void updateModeState();
    void refreshFittedSurfaceInfo();
    void refreshInflationInfo();

    gt::model::GuiModel& guiModel_;
    SceneViewportWidget* viewport_ = nullptr;
    QPointer<QWidget> ownerWidget_;
    Callbacks callbacks_;

    QPointer<QDialog> dialog_;
    QLabel* targetLabel_ = nullptr;
    QPushButton* pickButton_ = nullptr;
    QPushButton* applyButton_ = nullptr;
    QComboBox* modeCombo_ = nullptr;
    QComboBox* groupCombo_ = nullptr;
    QLineEdit* newGroupNameEdit_ = nullptr;
    gt::ui::UnitValueWidget* fxSpin_ = nullptr;
    gt::ui::UnitValueWidget* fySpin_ = nullptr;
    gt::ui::UnitValueWidget* fzSpin_ = nullptr;
    QGroupBox* forceGroup_ = nullptr;
    QGroupBox* temperatureGroup_ = nullptr;
    QDoubleSpinBox* deltaTemperatureSpin_ = nullptr;
    QDoubleSpinBox* thermalExpansionSpin_ = nullptr;
    QLabel* fittedSurfaceInfoLabel_ = nullptr;
    QGroupBox* inflationGroup_ = nullptr;
    QComboBox* inflationPressureModeCombo_ = nullptr;
    gt::ui::UnitValueWidget* inflationPressureSpin_ = nullptr;
    QDoubleSpinBox* inflationExternalPressureSpin_ = nullptr;
    QDoubleSpinBox* inflationReferenceVolumeDeltaSpin_ = nullptr;
    QDoubleSpinBox* inflationGasTemperatureSpin_ = nullptr;
    QDoubleSpinBox* inflationVolumeRegularizationSpin_ = nullptr;
    QComboBox* inflationClosureModeCombo_ = nullptr;
    QCheckBox* inflationReverseDirectionCheck_ = nullptr;
    QLabel* inflationInfoLabel_ = nullptr;

    QVector<TargetInfo> currentTargets_;
    QVector<LineTargetInfo> currentLineTargets_;
    QVector<MembraneTargetInfo> currentMembraneTargets_;
    bool pickingTarget_ = false;
    LoadMode mode_ = LoadMode::Point;
};
