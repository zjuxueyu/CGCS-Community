#pragma once

#include "postprocessing/PlaybackCurve.h"

#include <QDialog>
#include <QVector>

#include "analysis/DynamicAnalysisTypes.h"
#include "model/GuiModel.h"

class QComboBox;
class QLabel;

// 动力时程响应曲线：任意平动子节点的位移/速度/加速度（X/Y/Z/合量）随时间变化。
// 数据取自 DynamicAnalysisResult.steps（位移/速度/加速度均为 dof 维向量）。
class DynamicResponseCurveDialog : public QDialog {
    Q_OBJECT

public:
    struct CurvePoint {
        double x = 0.0;
        double y = 0.0;
    };

    explicit DynamicResponseCurveDialog(QWidget* parent = nullptr);

    gt::ui::PlaybackCurve playbackCurve() const;
    void setTaskName(const QString& taskName);
    void setResult(const gt::analysis::DynamicAnalysisResult* result);
    void setReferenceModel(const gt::model::GuiModel* model);

private:
    class CurveCanvas;

    void rebuildNodeCombo();
    void refreshCurve();
    void exportMotorCsv();
    QComboBox* motorCombo_ = nullptr;
    class QPushButton* motorExport_ = nullptr;

    QString taskName_;
    const gt::analysis::DynamicAnalysisResult* result_ = nullptr;
    const gt::model::GuiModel* referenceModel_ = nullptr;

    QComboBox* quantityCombo_ = nullptr;   // 位移 / 速度 / 加速度
    QComboBox* componentCombo_ = nullptr;  // X / Y / Z / 合量
    QComboBox* nodeCombo_ = nullptr;       // 子节点
    QLabel* infoLabel_ = nullptr;
    CurveCanvas* canvas_ = nullptr;
};
