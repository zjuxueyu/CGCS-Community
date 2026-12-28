#pragma once

#include "analysis/AnalysisTaskTypes.h"
#include "postprocessing/PlaybackCurve.h"
#include "ui/UiLanguage.h"
#include "ui/UiScale.h"

#include <QComboBox>
#include <QDialog>
#include <QFileDialog>
#include <QHeaderView>
#include <QLabel>
#include <QMessageBox>
#include <QPushButton>
#include <QSaveFile>
#include <QSignalBlocker>
#include <QSlider>
#include <QSpinBox>
#include <QTableWidget>
#include <QTextStream>
#include <QVBoxLayout>
#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <numbers>
#include <vector>

namespace gt::ui {

// Keep one lightweight snapshot. The task may be replaced by a background
// completion while a file picker or another nested event loop is active.
class CableFrictionHistoryDialog final : public QDialog {
    static constexpr double missing = std::numeric_limits<double>::quiet_NaN();
    static constexpr double toDegrees = 180. / std::numbers::pi;
    enum Quantity { Inlet, Outlet, Slip, Angle, Work, CableWork };
    struct Guide {
        int cable, index, node;
        QString state;
        double left, right, slip, angle, work, ratio, utilization;
    };
    struct Frame {
        double x;
        int step;
        std::vector<Guide> guides;
    };
    std::vector<Frame> frames_;
    std::map<int, std::map<int, int>> nodes_;
    bool timed_ = false;
    bool canPin_ = false;
    QComboBox* cable_ = nullptr;
    QComboBox* quantity_ = nullptr;
    QTableWidget* table_ = nullptr;
    QSpinBox* frame_ = nullptr;
    QLabel* time_ = nullptr;
    QPushButton* pin_ = nullptr;
    PlaybackCurve curve_;
    PlaybackPreview chart_;

    static QString label(const char* zh, const char* en) {
        return QString::fromUtf8(isEnglish() ? en : zh);
    }
    static QString display(double value) {
        return std::isfinite(value) ? QString::number(value, 'g', 7) : QStringLiteral("—");
    }
    static QString status(const QString& state) {
        if (state == "stick") return label("黏着", "Stick");
        if (state == "slip_forward") return label("正向滑移", "Forward slip");
        if (state == "slip_backward") return label("反向滑移", "Reverse slip");
        return state;
    }
    template<class Contacts>
    void append(int step, double x, const Contacts& contacts, bool ok) {
        auto& f = frames_.emplace_back(Frame{x, step, {}});
        if (!ok) return;
        f.guides.reserve(contacts.size());
        for (const auto& c : contacts) {
            nodes_[c.elementId][c.contactIndex] = c.subnodeId;
            f.guides.push_back({c.elementId, c.contactIndex, c.subnodeId, c.state,
                                c.leftForce, c.rightForce, c.slip, c.wrapAngle,
                                c.dissipatedEnergy, c.logForceRatio, c.utilization});
        }
    }
    static double sample(const Frame& f, int cable, int guide, int quantity) {
        double total = 0.;
        bool found = false;
        for (const auto& c : f.guides) {
            if (c.cable != cable) continue;
            if (quantity == CableWork) {
                total += c.work;
                found = true;
                continue;
            }
            if (c.index != guide) continue;
            switch (quantity) {
            case Inlet: return c.left;
            case Outlet: return c.right;
            case Slip: return c.slip * 1000.;
            case Angle: return c.angle * toDegrees;
            case Work: return c.work;
            }
        }
        return found ? total : missing;
    }
    void updateCurve() {
        if (table_->currentRow() < 0) return;
        const auto* item = table_->item(table_->currentRow(), 0);
        if (!item) return;
        const int guide = item->data(Qt::UserRole).toInt();
        const int id = cable_->currentData().toInt();
        const int quantity = quantity_->currentData().toInt();
        curve_ = {};
        curve_.title = cable_->currentText();
        if (quantity != CableWork)
            curve_.title += QStringLiteral("  ·  ") + item->text();
        curve_.xLabel = timed_ ? label("时间 (s)", "Time (s)") : label("步", "Step");
        curve_.yLabel = quantity_->currentText();
        curve_.points.reserve(frames_.size());
        for (const auto& f : frames_) {
            const double y = sample(f, id, guide, quantity);
            curve_.points << (std::isfinite(y) ? QPointF(f.x,y) : PlaybackCurve::missing());
        }
        const bool available = std::any_of(curve_.points.cbegin(), curve_.points.cend(), PlaybackCurve::valid);
        pin_->setEnabled(canPin_ && available);
        chart_.setCurve(available ? curve_ : PlaybackCurve{});
    }
    void refreshFrame() {
        const int n = frame_->value() - 1;
        const Frame& f = frames_.at(n);
        time_->setText(timed_ ? display(f.x) + " s" : QString());
        const int id = cable_->currentData().toInt();
        const auto& sites = nodes_.at(id);
        QSignalBlocker guard(table_);
        std::map<int,const Guide*> current;
        for (const auto& c : f.guides) if (c.cable == id) current[c.index] = &c;
        int row = 0;
        for (const auto& [i,node] : sites) {
            const auto* c = current[i];
            const QStringList values = {
                label("导向点 %1  ·  节点 %2", "Guide %1  ·  node %2").arg(i).arg(node),
                QStringLiteral("%1 / %2").arg(i).arg(i + 1),
                c ? status(c->state) : QStringLiteral("—"),
                display(c ? c->left : missing), display(c ? c->right : missing),
                display(c ? c->slip*1000. : missing), display(c ? c->angle*toDegrees : missing),
                display(c ? c->work : missing), display(c ? c->ratio : missing), display(c ? c->utilization : missing)
            };
            for (int column = 0; column < values.size(); ++column) {
                auto* item = table_->item(row,column);
                if (!item) {
                    item = new QTableWidgetItem;
                    item->setTextAlignment(Qt::AlignCenter);
                    table_->setItem(row,column,item);
                }
                item->setText(values[column]);
                if (column == 0) item->setData(Qt::UserRole, i);
            }
            ++row;
        }
        chart_.setFrame(n);
    }
    void refreshCable() {
        const auto& sites = nodes_.at(cable_->currentData().toInt());
        QSignalBlocker guard(table_);
        table_->setRowCount(static_cast<int>(sites.size()));
        refreshFrame();
        table_->setCurrentCell(0,0);
        updateCurve();
    }
    void exportCsv() {
        const auto path = QFileDialog::getSaveFileName(this,label("导出全部索段", "Export all cable spans"),
                                                       "cable_slip.csv","CSV (*.csv)");
        if (path.isEmpty()) return;
        QString error;
        if (!writeCsv(path, &error))
            QMessageBox::warning(this,label("无法导出", "Export failed"),error);
    }

public:
    const PlaybackCurve& curve() const { return curve_; }
    bool writeCsv(const QString& path, QString* error) const {
        QSaveFile file(path);
        if (!file.open(QIODevice::WriteOnly | QIODevice::Text)) {
            if (error) *error = file.errorString();
            return false;
        }
        QTextStream out(&file);
        out.setRealNumberPrecision(16);
        out << "step,time_s,element,guide,node,leftSpan,rightSpan,state,leftTension_N,rightTension_N,"
               "slip_m,wrap_rad,dissipatedEnergy_J,logForceRatio,utilization\n";
        for (const auto& f : frames_) {
            for (const auto& c : f.guides) {
                out << f.step << ',';
                if (timed_) out << f.x;
                out << ',' << c.cable << ',' << c.index << ',' << c.node << ',' << c.index << ','
                    << c.index+1 << ',' << c.state << ',' << c.left << ',' << c.right
                    << ',' << c.slip << ',' << c.angle << ',';
                if (std::isfinite(c.work)) out << c.work;
                out << ',';
                if (std::isfinite(c.ratio)) out << c.ratio;
                out << ',';
                if (std::isfinite(c.utilization)) out << c.utilization;
                out << '\n';
            }
        }
        out.flush();
        if (out.status() == QTextStream::Ok && file.commit()) return true;
        if (error) *error = file.errorString();
        return false;
    }

    explicit CableFrictionHistoryDialog(const analysis::AnalysisTask& task,QWidget* parent = nullptr)
        : QDialog(parent) {
        if (task.typeKey == "drivensimulation") {
            const auto& steps = task.drivenResult.steps;
            timed_ = !steps.empty() && steps.front().time >= 0.;
            for (const auto& s : steps)
                append(s.index, timed_ ? s.time : s.index, s.frictionContacts, s.success || s.exitFlag > 0);
            canPin_ = steps.size() > 1;
        } else {
            timed_ = task.typeKey == "dynamic";
            const auto& series = task.staticResult;
            int i = 0;
            for (const auto& s : series.frictionSteps) {
                const double x = i < static_cast<int>(series.responseXAxisValues.size())
                    ? series.responseXAxisValues[i] : s.stepEndFactor;
                ++i;
                append(i,timed_ ? x : i,s.contacts,true);
            }
            canPin_ = frames_.size() > 1 && frames_.size() == series.steps.size();
        }
        if (nodes_.empty()) return;
        setObjectName("cableFrictionHistory");
        setWindowTitle(label("索段张力与滑移", "Cable tension and slip") + "  ·  " + task.name);
        resize(dps(1060,680));
        auto* layout = new QVBoxLayout(this);
        auto* toolbar = new QHBoxLayout;
        layout->addLayout(toolbar);
        cable_ = new QComboBox;
        cable_->setObjectName("cableSlipElement");
        for (const auto& pair : nodes_) {
            auto* element = task.typeKey == "drivensimulation" ?
                task.drivenResult.baseModel.findElement(pair.first) :
                task.staticResult.referenceModel.findElement(pair.first);
            const QString text = QString("E%1").arg(pair.first) +
                (element && !element->name.isEmpty() ? "  " + element->name : QString());
            cable_->addItem(text, pair.first);
        }
        cable_->setMaximumWidth(dp(300));
        toolbar->addWidget(cable_);
        quantity_ = new QComboBox;
        quantity_->setObjectName("cableSlipQuantity");
        quantity_->addItem(label("左段张力 (N)","Left tension (N)"),Inlet);
        quantity_->addItem(label("右段张力 (N)","Right tension (N)"),Outlet);
        quantity_->addItem(label("滑移 (mm)","Slip (mm)"),Slip);
        quantity_->addItem(label("包角 (°)","Wrap (°)"),Angle);
        const bool work = std::any_of(frames_.begin(),frames_.end(),[](const Frame& f) {
            return std::any_of(f.guides.begin(),f.guides.end(),[](const Guide& c){ return std::isfinite(c.work); });
        });
        if (work) {
            quantity_->addItem(label("本点累计耗能 (J)","Guide work (J)"),Work);
            quantity_->addItem(label("整索累计耗能 (J)","Cable work (J)"),CableWork);
        }
        toolbar->addWidget(quantity_);
        toolbar->addStretch();
        auto* exportButton = new QPushButton(label("导出全部 CSV", "Export all CSV"));
        exportButton->setAutoDefault(false);
        toolbar->addWidget(exportButton);
        pin_ = new QPushButton(label("与动画同步", "Pin to animation"));
        pin_->setObjectName("pinPlaybackCurve");
        pin_->setAutoDefault(false);
        pin_->setVisible(canPin_);
        toolbar->addWidget(pin_);
        chart_ = createPlaybackPreview(this);
        layout->addWidget(chart_.widget, 4);
        auto* scrub = new QHBoxLayout;
        layout->addLayout(scrub);
        scrub->addWidget(new QLabel(timed_ ? label("帧", "Frame") : label("步","Step")));
        frame_ = new QSpinBox;
        frame_->setObjectName("cableSlipFrame");
        frame_->setRange(1, int(frames_.size()));
        frame_->setValue(frame_->maximum());
        scrub->addWidget(frame_);
        auto* slider = new QSlider(Qt::Horizontal);
        slider->setRange(1,frame_->maximum());
        slider->setValue(frame_->value());
        scrub->addWidget(slider,1);
        time_ = new QLabel;
        time_->setVisible(timed_);
        scrub->addWidget(time_);
        table_ = new QTableWidget(0,10);
        table_->setObjectName("cableSlipGuides");
        table_->setSelectionBehavior(QAbstractItemView::SelectRows);
        table_->setSelectionMode(QAbstractItemView::SingleSelection);
        table_->setEditTriggers(QAbstractItemView::NoEditTriggers);
        table_->setAlternatingRowColors(true);
        table_->verticalHeader()->hide();
        table_->horizontalHeader()->setMinimumSectionSize(dp(81));
        table_->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
        table_->horizontalHeader()->setSectionResizeMode(0,QHeaderView::ResizeToContents);
        table_->horizontalHeader()->setSectionResizeMode(1,QHeaderView::ResizeToContents);
        table_->horizontalHeader()->setSectionResizeMode(2,QHeaderView::ResizeToContents);
        table_->setHorizontalHeaderLabels({
            label("导向点","Guide"),label("左 / 右段","L / R span"),label("状态","State"),
            label("左段张力 (N)","Left (N)"),label("右段张力 (N)","Right (N)"),
            label("滑移 (mm)","Slip (mm)"),label("包角 (°)","Wrap (°)"),
            label("累计耗能 (J)","Work (J)"),QStringLiteral("ln(T₂/T₁)"),label("利用率","Utilization")});
        table_->setColumnHidden(7,!work);
        layout->addWidget(table_,5);
        connect(slider,&QSlider::valueChanged,frame_,&QSpinBox::setValue);
        connect(frame_,&QSpinBox::valueChanged,slider,&QSlider::setValue);
        connect(frame_,&QSpinBox::valueChanged,this,&CableFrictionHistoryDialog::refreshFrame);
        connect(cable_,&QComboBox::currentIndexChanged,this,&CableFrictionHistoryDialog::refreshCable);
        connect(quantity_,&QComboBox::currentIndexChanged,this,&CableFrictionHistoryDialog::updateCurve);
        connect(table_,&QTableWidget::currentCellChanged,this,&CableFrictionHistoryDialog::updateCurve);
        connect(exportButton,&QPushButton::clicked,this,&CableFrictionHistoryDialog::exportCsv);
        connect(pin_,&QPushButton::clicked,this,&QDialog::accept);
        refreshCable();
    }
    bool available() const { return !nodes_.empty(); }
};
} // namespace gt::ui
