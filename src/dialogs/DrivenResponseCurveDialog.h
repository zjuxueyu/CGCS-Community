#pragma once

#include "postprocessing/PlaybackCurve.h"

#include <QObject>
#include <QDialog>
#include <QVector>

#include "analysis/AnalysisTaskTypes.h"
#include "model/GuiModel.h"

class QComboBox;
class QLabel;

class DrivenResponseCurveDialog : public QDialog {
    Q_OBJECT

public:
    struct CurvePoint {
        double x = 0.0;
        double y = 0.0;
    };

    enum class ResponseKind {
        Driven,
        Static
    };

    explicit DrivenResponseCurveDialog(QWidget* parent = nullptr);

    gt::ui::PlaybackCurve playbackCurve() const;
    void setTaskName(const QString& taskName);
    void setDrivenResult(const gt::analysis::DrivenSimulationResult& result);
    void setStaticResult(const gt::analysis::AnalysisTask::StaticResult& result);
    void setBaseModel(const gt::model::GuiModel* model);
    void setConfig(const gt::analysis::DrivenResponseCurveConfig& config);
    gt::analysis::DrivenResponseCurveConfig config() const;

signals:
    void forceDisplacementRequested();

private:
    struct TargetOption {
        int id = 0;
        QString label;
    };

    class CurveWidget;

    void rebuildUi();
    void rebuildTargetCombo();
    void rebuildComponentCombo();
    void refreshCurve();
    double resolveElementForceY(int elementId, int stepIndex) const;
    double resolveNodeDisplacementY(int subnodeId, int stepIndex, const QString& component) const;
    static QString responseTypeLabel(const QString& value);
    static QString responseComponentLabel(const QString& value);
    static QString normalizeComponentFromLabel(const QString& value);

    QString taskName_;
    ResponseKind responseKind_ = ResponseKind::Driven;
    const gt::analysis::DrivenSimulationResult* result_ = nullptr;
    const gt::analysis::AnalysisTask::StaticResult* staticResult_ = nullptr;
    const gt::model::GuiModel* baseModel_ = nullptr;
    gt::analysis::DrivenResponseCurveConfig config_;
    QVector<TargetOption> nodeTargets_;
    QVector<TargetOption> elementTargets_;

    QComboBox* responseTypeCombo_ = nullptr;
    QComboBox* targetCombo_ = nullptr;
    QComboBox* componentCombo_ = nullptr;
    QLabel* summaryLabel_ = nullptr;
    CurveWidget* curveWidget_ = nullptr;
};
