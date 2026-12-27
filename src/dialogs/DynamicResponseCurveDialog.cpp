#include <QCoreApplication>
#include "dialogs/DynamicResponseCurveDialog.h"

#include <algorithm>
#include <cmath>

#include "ui/JointMotorEditor.h"
#include "ui/UiLanguage.h"
#include <QComboBox>
#include <QFileDialog>
#include <QSaveFile>
#include <QMessageBox>
#include <QTextStream>
#include <QPushButton>
#include <QFormLayout>
#include <QSignalBlocker>
#include <QHBoxLayout>
#include <QLabel>
#include <QPainter>
#include <QVBoxLayout>
#include <QWidget>

#include "ui/PlotAxisHelpers.h"
#include "ui/UiScale.h"

namespace {
QString motorText(const char* zh, const char* en) {
    return QString::fromUtf8(gt::ui::isEnglish() ? en : zh);
}
// Integrate only the stored frame samples. Split a zero crossing of the
// interpolated shaft power so a braking interval never cancels positive work.
struct MotorWork {
    double positive = 0., negative = 0.;
    double previousTime = 0., previousPower = 0.;
    bool haveSample = false;

    void add(double time, double power) {
        if (haveSample && time > previousTime) {
            const double halfStep = .5 * (time - previousTime);
            if (previousPower >= 0. && power >= 0.)
                positive += halfStep * (previousPower + power);
            else if (previousPower <= 0. && power <= 0.)
                negative += halfStep * (previousPower + power);
            else {
                const double high = std::max(power, previousPower), low = std::min(power, previousPower);
                positive += halfStep * high * (high / (high - low));
                negative += halfStep * low * (-low / (high - low));
            }
        }
        haveSample = true;
        previousTime = time;
        previousPower = power;
    }
};

bool atLimit(double value, double limit) {
    return limit > 0. && std::abs(value) >= (1. - 1.e-8) * limit;
}
} // namespace

class DynamicResponseCurveDialog::CurveCanvas : public QWidget {
public:
    explicit CurveCanvas(QWidget* parent = nullptr)
        : QWidget(parent) {
        setMinimumSize(gt::ui::dps(560, 340));
    }

    void setCurve(const QVector<CurvePoint>& points, const QString& xLabel, const QString& yLabel,
                  const QVector<CurvePoint>& reference = {}) {
        reference_ = reference;
        points_ = points;
        xLabel_ = xLabel;
        yLabel_ = yLabel;
        update();
    }

    gt::ui::PlaybackCurve playbackCurve() const {
        gt::ui::PlaybackCurve curve;
        curve.xLabel = xLabel_;
        curve.yLabel = yLabel_;
        curve.points.reserve(points_.size());
        for (auto point : points_) curve.points << QPointF(point.x,point.y);
        for (auto point : reference_) curve.reference << QPointF(point.x,point.y);
        return curve;
    }

protected:
    void paintEvent(QPaintEvent*) override {
        QPainter painter(this);
        painter.setRenderHint(QPainter::Antialiasing, true);
        painter.fillRect(rect(), QColor(30, 36, 43));

        // 先算数据范围与刻度文字，再按文字实宽定左边距，避免长数字被固定窄矩形裁掉。
        const bool hasData = points_.size() >= 1;
        double xMin = 0.0;
        double xMax = 1.0;
        double yMin = 0.0;
        double yMax = 1.0;
        if (hasData) {
            xMin = xMax = points_.front().x;
            yMin = yMax = points_.front().y;
            for (const auto& point : reference_) {
                yMin = std::min(yMin, point.y);
                yMax = std::max(yMax, point.y);
            }
            for (const auto& point : points_) {
                xMin = std::min(xMin, point.x);
                xMax = std::max(xMax, point.x);
                yMin = std::min(yMin, point.y);
                yMax = std::max(yMax, point.y);
            }
        }
        const double xSpan = std::max(1.0e-12, xMax - xMin);
        double ySpan = yMax - yMin;
        if (!(ySpan > 1.0e-12)) {
            const double pad = std::max(1.0, std::abs(yMax)) * 0.1;
            yMin -= pad;
            yMax += pad;
            ySpan = yMax - yMin;
        }

        const QString yMaxText = QString::number(yMax, 'g', 4);
        const QString yMinText = QString::number(yMin, 'g', 4);
        const QFontMetricsF metrics(font());
        const qreal leftMargin = hasData
                                     ? gt::ui::plotMarginForTicks(metrics,
                                                                  {yMaxText, yMinText},
                                                                  gt::ui::dp(64),
                                                                  gt::ui::dp(12))
                                     : gt::ui::dp(64);
        const QRectF plotRect = rect().adjusted(leftMargin,
                                                gt::ui::dp(22),
                                                -gt::ui::dp(24),
                                                -gt::ui::dp(52));
        painter.setPen(QPen(QColor(58, 69, 80), 1.0));
        painter.setBrush(Qt::NoBrush);
        painter.drawRect(plotRect);

        if (!hasData) {
            painter.setPen(QColor(138, 151, 164));
            painter.drawText(plotRect, Qt::AlignCenter, QCoreApplication::translate("CGCS", "无响应数据"));
            return;
        }

        painter.setPen(QPen(QColor(58, 68, 78, 170), 1.0, Qt::DashLine));
        for (int idx = 1; idx < 5; ++idx) {
            const double t = static_cast<double>(idx) / 5.0;
            const double y = plotRect.bottom() - plotRect.height() * t;
            painter.drawLine(QPointF(plotRect.left(), y), QPointF(plotRect.right(), y));
        }

        // 零线（若 y 范围跨零）。
        if (yMin < 0.0 && yMax > 0.0) {
            const double yZero = plotRect.bottom() - (0.0 - yMin) / ySpan * plotRect.height();
            painter.setPen(QPen(QColor(150, 158, 168), 1.0, Qt::SolidLine));
            painter.drawLine(QPointF(plotRect.left(), yZero), QPointF(plotRect.right(), yZero));
        }

        auto mapPoint = [&](const CurvePoint& point) {
            const double x = plotRect.left() + (point.x - xMin) / xSpan * plotRect.width();
            const double y = plotRect.bottom() - (point.y - yMin) / ySpan * plotRect.height();
            return QPointF(x, y);
        };

        if (!reference_.isEmpty()) {
            painter.setPen(QPen(QColor(253, 183, 85), 1.5, Qt::DashLine));
            QPolygonF target;
            for (const auto& point : reference_)
                target << mapPoint(point);
            painter.drawPolyline(target);
        }
        painter.setPen(QPen(QColor(86, 148, 235), 1.2, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
        for (int idx = 1; idx < points_.size(); ++idx) {
            painter.drawLine(mapPoint(points_[idx - 1]), mapPoint(points_[idx]));
        }

        painter.setPen(QColor(154, 166, 178));
        painter.drawText(QRectF(plotRect.left(), plotRect.bottom() + 12, plotRect.width(), 22),
                         Qt::AlignCenter, xLabel_);
        painter.save();
        painter.translate(gt::ui::dp(12), plotRect.center().y());
        painter.rotate(-90.0);
        painter.drawText(QRectF(-plotRect.height() / 2.0, -gt::ui::dp(11), plotRect.height(), gt::ui::dp(22)),
                         Qt::AlignCenter, yLabel_);
        painter.restore();

        painter.drawText(QRectF(plotRect.left() - 10, plotRect.bottom() + 4, 90, 16),
                         Qt::AlignLeft | Qt::AlignTop, QString::number(xMin, 'g', 4));
        painter.drawText(QRectF(plotRect.right() - 80, plotRect.bottom() + 4, 90, 16),
                         Qt::AlignRight | Qt::AlignTop, QString::number(xMax, 'g', 4));
        const qreal yTickWidth = plotRect.left() - gt::ui::dp(10);
        painter.drawText(QRectF(gt::ui::dp(2), plotRect.top() - 8, yTickWidth, 16),
                         Qt::AlignRight | Qt::AlignVCenter | Qt::TextDontClip, yMaxText);
        painter.drawText(QRectF(gt::ui::dp(2), plotRect.bottom() - 8, yTickWidth, 16),
                         Qt::AlignRight | Qt::AlignVCenter | Qt::TextDontClip, yMinText);
    }

private:
  QVector<CurvePoint> points_, reference_;
  QString xLabel_;
  QString yLabel_;
};

DynamicResponseCurveDialog::DynamicResponseCurveDialog(QWidget* parent)
    : QDialog(parent) {
    setWindowTitle(QCoreApplication::translate("CGCS", "动力时程响应曲线"));
    resize(gt::ui::dp(760), gt::ui::dp(520));

    auto* rootLayout = new QVBoxLayout(this);

    auto* controlRow = new QHBoxLayout();
    quantityCombo_ = new QComboBox(this);
    quantityCombo_->setObjectName("dynamicQuantity");
    componentCombo_ = new QComboBox(this);
    componentCombo_->addItem(QCoreApplication::translate("CGCS", "X 分量"), 0);
    componentCombo_->addItem(QCoreApplication::translate("CGCS", "Y 分量"), 1);
    componentCombo_->addItem(QCoreApplication::translate("CGCS", "Z 分量"), 2);
    componentCombo_->addItem(QCoreApplication::translate("CGCS", "合量"), 3);
    nodeCombo_ = new QComboBox(this);

    auto* quantityLabel = new QLabel(QCoreApplication::translate("CGCS", "响应量"), this);
    auto* componentLabel = new QLabel(QCoreApplication::translate("CGCS", "方向"), this);
    auto* nodeLabel = new QLabel(QCoreApplication::translate("CGCS", "子节点"), this);
    controlRow->addWidget(quantityLabel);
    controlRow->addWidget(quantityCombo_);
    controlRow->addSpacing(gt::ui::dp(8));
    controlRow->addWidget(componentLabel);
    controlRow->addWidget(componentCombo_);
    controlRow->addSpacing(gt::ui::dp(8));
    controlRow->addWidget(nodeLabel);
    controlRow->addWidget(nodeCombo_, 1);
    rootLayout->addLayout(controlRow);

    auto* motorRow = new QHBoxLayout();
    motorCombo_ = new QComboBox(this);
    motorCombo_->setObjectName("responseMotor");
    motorExport_ = new QPushButton(motorText("导出关节时程 CSV", "Export drive CSV"), this);
    motorExport_->setObjectName("exportMotorHistory");
    motorRow->addWidget(motorCombo_, 1);
    motorRow->addWidget(motorExport_);
    rootLayout->addLayout(motorRow);
    motorCombo_->hide();
    motorExport_->hide();
    connect(motorCombo_, &QComboBox::currentIndexChanged, this, [this] { refreshCurve(); });
    connect(motorExport_, &QPushButton::clicked, this, &DynamicResponseCurveDialog::exportMotorCsv);

    canvas_ = new CurveCanvas(this);
    rootLayout->addWidget(canvas_, 1);

    infoLabel_ = new QLabel(this);
    infoLabel_->setWordWrap(true);
    infoLabel_->setObjectName("dynamicSummary");
    infoLabel_->setStyleSheet(QStringLiteral("color:#8a97a4;"));
    auto* footer = new QHBoxLayout;
    footer->addWidget(infoLabel_,1);
    auto* pin = new QPushButton(motorText("同步到动画","Show in animation"),this);
    pin->setObjectName("pinPlaybackCurve");
    pin->setAutoDefault(false);
    connect(pin,&QPushButton::clicked,this,[this] {
        const auto curve = playbackCurve();
        if (!result_ || curve.points.empty() || curve.points.size()!=int(result_->steps.size())) {
            QMessageBox::information(this,"CGCS",motorText("响应序列与保存帧数不匹配。","Series and saved frames do not match."));
            return;
        }
        for (int i=0; i<curve.points.size(); ++i) {
            const double t = result_->steps[i].time;
            if (std::abs(curve.points.at(i).x()-t)>1.e-9*std::max(1.,std::abs(t))) {
                QMessageBox::information(this,"CGCS",motorText("响应时间与动画不匹配。","Sample times do not match playback."));
                return;
            }
        }
        accept();
    });
    footer->addWidget(pin);
    rootLayout->addLayout(footer);

    setResult(nullptr);
    componentCombo_->setCurrentIndex(3); // 默认合量

    connect(quantityCombo_, &QComboBox::currentIndexChanged, this, [this](int) { refreshCurve(); });
    connect(componentCombo_, &QComboBox::currentIndexChanged, this, [this](int) { refreshCurve(); });
    connect(nodeCombo_, &QComboBox::currentIndexChanged, this, [this](int) { refreshCurve(); });
}

void DynamicResponseCurveDialog::setTaskName(const QString& taskName) {
    taskName_ = taskName;
    setWindowTitle(QCoreApplication::translate("CGCS", "动力时程响应曲线 - %1").arg(taskName));
}

void DynamicResponseCurveDialog::setResult(const gt::analysis::DynamicAnalysisResult* result) {
    result_ = result;
    const QSignalBlocker quantities(quantityCombo_), motors(motorCombo_);
    quantityCombo_->clear();
    motorCombo_->clear();
    const bool hasMotors = result && !result->motorHistory.empty();
    if (!hasMotors || !result->steps.empty()) {
        quantityCombo_->addItem(QCoreApplication::translate("CGCS", "位移"), QStringLiteral("displacement"));
        quantityCombo_->addItem(QCoreApplication::translate("CGCS", "速度"), QStringLiteral("velocity"));
        quantityCombo_->addItem(QCoreApplication::translate("CGCS", "加速度"), QStringLiteral("acceleration"));
        quantityCombo_->addItem(QCoreApplication::translate("CGCS", "动能(整体)"),
                                QStringLiteral("kinetic_energy"));
        quantityCombo_->setCurrentIndex(1);
    }
    if (hasMotors) {
        const int firstMotor = quantityCombo_->count();
        quantityCombo_->addItem(motorText("关节 · 位置", "Joint position"), "motor_2");
        quantityCombo_->addItem(motorText("关节 · 速度", "Joint velocity"), "motor_4");
        quantityCombo_->addItem(motorText("关节 · 驱动力矩 / 推力", "Drive torque / force"), "motor_5");
        quantityCombo_->addItem(motorText("关节 · 机械功率", "Mechanical power"), "motor_6");
        quantityCombo_->addItem(motorText("关节 · 累计正功", "Positive work"), "motor_7");
        quantityCombo_->addItem(motorText("关节 · 累计负功", "Negative work"), "motor_8");
        quantityCombo_->addItem(motorText("关节 · 累计净功", "Net work"), "motor_9");
        for (const auto& h : result->motorHistory) {
            motorCombo_->addItem(
                QString("#%1  %2 · %3").arg(h.jointId).arg(h.name, gt::ui::motorAxisLabel(h.axis))
                + (h.mode == "ideal" ? motorText(" · 理想位置", " · Ideal position") : QString()));
        }
        quantityCombo_->setCurrentIndex(result->motorHistory.front().mode == "power"
                                            ? quantityCombo_->findData("motor_6") : firstMotor);
    }
    motorExport_->setVisible(hasMotors);
    motorCombo_->setVisible(hasMotors);
    rebuildNodeCombo();
    refreshCurve();
}

void DynamicResponseCurveDialog::setReferenceModel(const gt::model::GuiModel* model) {
    referenceModel_ = model;
    rebuildNodeCombo();
    refreshCurve();
}

void DynamicResponseCurveDialog::rebuildNodeCombo() {
    if (nodeCombo_ == nullptr) {
        return;
    }
    const int previous = nodeCombo_->currentData().isValid() ? nodeCombo_->currentData().toInt() : -1;
    const QSignalBlocker blocker(nodeCombo_);
    nodeCombo_->clear();
    if (result_ == nullptr) {
        return;
    }
    // 收集可用子节点（有 dof 映射），按 id 升序。优先用模型节点名标注。
    std::vector<int> subnodeIds;
    subnodeIds.reserve(result_->subnodeToDofBase.size());
    for (const auto& entry : result_->subnodeToDofBase) {
        subnodeIds.push_back(entry.first);
    }
    std::sort(subnodeIds.begin(), subnodeIds.end());
    for (int subnodeId : subnodeIds) {
        nodeCombo_->addItem(QCoreApplication::translate("CGCS", "子节点 %1").arg(subnodeId), subnodeId);
    }
    if (previous >= 0) {
        const int idx = nodeCombo_->findData(previous);
        if (idx >= 0) {
            nodeCombo_->setCurrentIndex(idx);
        }
    }
}

void DynamicResponseCurveDialog::refreshCurve() {
    if (canvas_ == nullptr) {
        return;
    }
    QVector<CurvePoint> points;
    const QString selectedQuantity = quantityCombo_->currentData().toString();
    const bool kineticEnergyMode = selectedQuantity == QStringLiteral("kinetic_energy");
    const bool motorMode = selectedQuantity.startsWith("motor_");
    motorCombo_->setEnabled(motorMode);
    if (componentCombo_ != nullptr) {
        componentCombo_->setEnabled(!kineticEnergyMode && !motorMode);
    }
    if (nodeCombo_ != nullptr) {
        nodeCombo_->setEnabled(!kineticEnergyMode && !motorMode);
    }
    if (motorMode && result_ && motorCombo_->currentIndex() >= 0) {
        const auto& h = result_->motorHistory.at(motorCombo_->currentIndex());
        const int column = selectedQuantity.mid(6).toInt();
        const bool motion = column == 2 || column == 4;
        auto mode = h.mode;
        if (mode.isEmpty() && referenceModel_) {
            if (const auto* joint = referenceModel_->findConstraint(h.jointId))
                for (const auto& motor : joint->motors)
                    if (h.axis == motor.axis)
                        mode = motor.mode;
        }
        const bool comparePower = column == 6 && mode == "power";
        const bool compare = comparePower ||
                             (motion && (mode == "ideal" || mode == "position" || (mode == "velocity" && column == 4)));
        const bool linear = h.axis == "translation";
        const double scale = motion && !linear ? 180. / std::acos(-1.) : 1.;
        const QString unit = column >= 7   ? "J"
                             : column == 6   ? "W"
                             : column == 5 ? (linear ? "N" : "N·m")
                             : column == 4 ? (linear ? "m/s" : "°/s")
                                           : (linear ? "m" : "°");
        QVector<CurvePoint> reference;
        double peak = 0.;
        MotorWork work;
        int effortHits = 0, powerHits = 0, speedHits = 0;
        for (const auto& row : h.samples) {
            work.add(row[0], row[6]);
            effortHits += atLimit(row[5], h.effortLimit);
            powerHits += atLimit(row[6], h.powerLimit);
            speedHits += atLimit(row[4], h.speedLimit);
            const double value = column == 7 ? work.positive : column == 8 ? work.negative :
                                 column == 9 ? work.positive + work.negative : scale * row[column];
            points.push_back({row[0], value});
            if (compare)
                reference.push_back({row[0], comparePower ? row[1] : scale * row[column - 1]});
            peak = std::max(peak, std::abs(points.back().y));
        }
        canvas_->setCurve(points, motorText("时间 (s)", "Time (s)"),
                          quantityCombo_->currentText() + " (" + unit + ")", reference);
        QString legend;
        if (mode == "ideal" && (column == 5 || column == 6))
            legend = motorText("理想位置驱动所需的输出，未施加电机限幅。\n",
                               "Required drive output for prescribed motion, without motor limits.\n");
        else if (comparePower)
            legend = motorText("蓝色实线为实际机械功率，负值表示制动。橙色虚线为指令功率，正负表示驱动方向。\n",
                               "Actual shaft power (blue) is negative during braking. "
                               "The power command (dashed orange) is signed by drive direction.\n");
        else if (compare)
            legend = motorText("蓝色实线为实际值，橙色虚线为指令值  |  ",
                               "Actual (blue), command (dashed orange)  |  ");
        infoLabel_->setText(legend +
                            motorText("保存帧绝对峰值 %1 %2  |  帧数 %3", "Stored peak magnitude %1 %2  |  Frames %3")
                                .arg(peak, 0, 'g', 6)
                                .arg(unit)
                                .arg(points.size()));
        QString details = motorText("\n按保存帧估算机械功（J）    正功 %1    负功 %2    净功 %3",
                                    "\nEstimated shaft work (J) from stored frames    Positive %1    Negative %2    Net %3")
                              .arg(work.positive, 0, 'g', 6)
                              .arg(work.negative, 0, 'g', 6)
                              .arg(work.positive + work.negative, 0, 'g', 6);
        QStringList hits;
        if (h.effortLimit > 0.)
            hits << motorText("输出 %1", "Effort %1").arg(effortHits);
        if (h.powerLimit > 0.)
            hits << motorText("功率 %1", "Power %1").arg(powerHits);
        if (h.speedLimit > 0.)
            hits << motorText("速度 %1", "Speed %1").arg(speedHits);
        if (!hits.isEmpty())
            details += motorText("\n达到上限的帧数    ", "\nSamples at or above limits    ") + hits.join("    ");
        infoLabel_->setText(infoLabel_->text() + details);
        infoLabel_->setToolTip(motorText("按相邻保存帧之间的线性功率积分。负功为机械制动功，不能直接等同于回收电能。"
                                         "为捕捉峰值，建议每步输出。",
                                         "Power is interpolated linearly between stored frames. Negative shaft work "
                                         "does not measure recovered electricity. Save every step to capture peaks."));
        return;
    }
    infoLabel_->setToolTip({});
    if (kineticEnergyMode) {
        if (result_ == nullptr || result_->steps.empty()) {
            canvas_->setCurve(points, QStringLiteral("时间 (s)"), QStringLiteral("动能 (J)"));
            if (infoLabel_ != nullptr) {
                infoLabel_->setText(QCoreApplication::translate("CGCS", "无可用的动力时程数据。"));
            }
            return;
        }
        points.reserve(static_cast<int>(result_->steps.size()));
        double peak = 0.0;
        for (const auto& step : result_->steps) {
            CurvePoint point;
            point.x = step.time;
            point.y = step.kineticEnergy;
            peak = std::max(peak, std::abs(step.kineticEnergy));
            points.push_back(point);
        }
        canvas_->setCurve(points, QStringLiteral("时间 (s)"), QStringLiteral("动能 (J)"));
        if (infoLabel_ != nullptr) {
            infoLabel_->setText(QCoreApplication::translate("CGCS", "整体动能 | 峰值 %1 J | 帧数 %2")
                                    .arg(peak, 0, 'g', 6)
                                    .arg(points.size()));
        }
        return;
    }

    if (result_ == nullptr || result_->steps.empty() || nodeCombo_->count() == 0) {
        canvas_->setCurve(points, QStringLiteral("时间 (s)"), QStringLiteral("响应"));
        if (infoLabel_ != nullptr) {
            infoLabel_->setText(QCoreApplication::translate("CGCS", "无可用的动力时程数据。"));
        }
        return;
    }

    const int subnodeId = nodeCombo_->currentData().toInt();
    const auto dofIt = result_->subnodeToDofBase.find(subnodeId);
    if (dofIt == result_->subnodeToDofBase.end()) {
        canvas_->setCurve(points, QStringLiteral("时间 (s)"), QStringLiteral("响应"));
        return;
    }
    const int dofBase = dofIt->second;
    const QString quantity = quantityCombo_->currentData().toString();
    const int component = componentCombo_->currentData().toInt();
    const int dofNumber = result_->dofNumber;
    const gt::math::Vector& q0 = result_->equilibriumState;

    auto sampleVector = [&](const gt::analysis::DynamicStepState& step) -> const gt::math::Vector& {
        if (quantity == QStringLiteral("velocity")) {
            return step.velocity;
        }
        if (quantity == QStringLiteral("acceleration")) {
            return step.acceleration;
        }
        return step.displacement;
    };

    points.reserve(static_cast<int>(result_->steps.size()));
    for (const auto& step : result_->steps) {
        const gt::math::Vector& vec = sampleVector(step);
        if (vec.size() < dofBase + 3) {
            continue;
        }
        auto valueAt = [&](int comp) {
            double v = vec(dofBase + comp);
            // 位移相对参考平衡态。
            if (quantity == QStringLiteral("displacement") && q0.size() >= dofBase + 3
                && q0.size() >= dofNumber) {
                v -= q0(dofBase + comp);
            }
            return v;
        };
        double y = 0.0;
        if (component == 3) {
            const double vx = valueAt(0);
            const double vy = valueAt(1);
            const double vz = valueAt(2);
            y = std::sqrt(vx * vx + vy * vy + vz * vz);
        } else {
            y = valueAt(component);
        }
        CurvePoint point;
        point.x = step.time;
        point.y = y;
        points.push_back(point);
    }

    const QString quantityLabel = quantity == QStringLiteral("velocity")
                                      ? QStringLiteral("速度")
                                      : quantity == QStringLiteral("acceleration")
                                            ? QStringLiteral("加速度")
                                            : QStringLiteral("位移");
    const QStringList compNames = {QStringLiteral("X"), QStringLiteral("Y"),
                                   QStringLiteral("Z"), QStringLiteral("合量")};
    const QString unit = quantity == QStringLiteral("velocity")
                             ? QStringLiteral("m/s")
                             : quantity == QStringLiteral("acceleration")
                                   ? QStringLiteral("m/s^2")
                                   : QStringLiteral("m");
    const QString yLabel = QStringLiteral("%1 %2 (%3)")
                               .arg(quantityLabel, compNames.value(component), unit);
    canvas_->setCurve(points, QStringLiteral("时间 (s)"), yLabel);

    if (infoLabel_ != nullptr && !points.isEmpty()) {
        double peak = 0.0;
        for (const auto& p : points) {
            peak = std::max(peak, std::abs(p.y));
        }
        infoLabel_->setText(QCoreApplication::translate("CGCS", "子节点 %1 | %2 %3 | 峰值 %4 %5 | 帧数 %6")
                                .arg(subnodeId)
                                .arg(quantityLabel, compNames.value(component))
                                .arg(peak, 0, 'g', 6)
                                .arg(unit)
                                .arg(points.size()));
    }
}

void DynamicResponseCurveDialog::exportMotorCsv() {
    if (!result_ || result_->motorHistory.empty())
        return;
    const auto path = QFileDialog::getSaveFileName(
        this, motorText("导出全部关节时程", "Export all drive histories"), "motors.csv", "CSV (*.csv)");
    if (path.isEmpty())
        return;
    QSaveFile file(path);
    if (!file.open(QIODevice::WriteOnly | QIODevice::Text)) {
        QMessageBox::warning(this, motorText("导出失败", "Export failed"), file.errorString());
        return;
    }
    QTextStream out(&file);
    out.setRealNumberPrecision(17);
    out << "joint_id,axis,time_s,target_rad_or_m,position_rad_or_m,target_rate_rad_s_or_m_s,"
           "rate_rad_s_or_m_s,effort_Nm_or_N,power_W,estimated_positive_work_J,estimated_negative_work_J,"
           "estimated_net_work_J,mode,effort_limit_Nm_or_N,power_limit_W,speed_limit_rad_s_or_m_s,"
           "at_effort_limit,at_power_limit,at_or_above_speed_limit,signed_power_command_W\n";
    for (const auto& h : result_->motorHistory) {
        MotorWork work;
        for (const auto& row : h.samples) {
            work.add(row[0], row[6]);
            out << h.jointId << ',' << h.axis;
            // Power mode reuses the target-position slot in the seven-value history.
            // Keep the old CSV columns aligned and export the command in watts only.
            const bool powerMode = h.mode == "power";
            for (std::size_t j = 0; j < row.size(); ++j) {
                out << ',';
                if (!powerMode || (j != 1 && j != 3))
                    out << row[j];
            }
            out << ',' << work.positive << ',' << work.negative << ',' << work.positive + work.negative
                << ',' << h.mode;
            if (h.effortLimit > 0.) {
                out << ',' << h.effortLimit << ',' << h.powerLimit << ',' << h.speedLimit
                    << ',' << int(atLimit(row[5], h.effortLimit))
                    << ',' << int(atLimit(row[6], h.powerLimit))
                    << ',' << int(atLimit(row[4], h.speedLimit));
            } else {
                // Historical projects did not persist the active drive settings.
                out << ",,,,,,";
            }
            out << ',';
            if (powerMode)
                out << row[1];
            out << '\n';
        }
    }
    out.flush();
    if (out.status() != QTextStream::Ok || !file.commit())
        QMessageBox::warning(this, motorText("导出失败", "Export failed"), file.errorString());
}

gt::ui::PlaybackCurve DynamicResponseCurveDialog::playbackCurve() const {
    auto curve = canvas_->playbackCurve();
    const QString quantity=quantityCombo_->currentData().toString();
    curve.title = quantity=="kinetic_energy" ? quantityCombo_->currentText()
                  : quantity.startsWith("motor_") ? motorCombo_->currentText()
                  : nodeCombo_->currentText();
    return curve;
}
