#include "dialogs/AxialSpringDialog.h"

#include "model/AxialSpring.h"
#include "ui/UiHelpers.h"
#include "ui/AxialSpringUi.h"
#include "ui/UnitValueWidget.h"

#include <QCheckBox>
#include <QDialogButtonBox>
#include <QFormLayout>
#include <QJsonArray>
#include <QLabel>
#include <QLineEdit>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QRegularExpression>
#include <QSignalBlocker>
#include <QTabWidget>
#include <cmath>
#include <limits>

namespace {
QString ui(const char* zh, const char* en) {
    return QString::fromUtf8(gt::ui::isEnglish() ? en : zh);
}
}

AxialSpringDialog::AxialSpringDialog(const gt::model::GuiModel& model, int editId, QWidget* parent)
    : QDialog(parent), model_(model) {
    using gt::units::Quantity;
    using gt::ui::UnitValueWidget;
    const auto* element = editId > 0 ? model.findElement(editId) : nullptr;
    original_ = element ? gt::model::springSettings(*element) : gt::model::defaultSpringSettings(0.1);
    matchLength_ = sizeFromLength_ = !element;
    setObjectName("axialSpringDialog");
    setWindowTitle(element ? ui("编辑弹簧 / 阻尼器", "Edit spring / damper")
                           : ui("新建弹簧 / 阻尼器", "New spring / damper"));
    auto* layout = new QVBoxLayout(this);
    auto* common = new QFormLayout;
    layout->addLayout(common);
    name_ = new QLineEdit(this);
    name_->setObjectName("springName");
    if (element) name_->setText(element->name);
    else name_->setPlaceholderText(ui("自动命名", "Automatic name"));
    common->addRow(ui("名称", "Name"), name_);
    mode_ = new gt::ui::SmartComboBox(this);
    mode_->setObjectName("springMode");
    for (const char* key : {"bilateral", "compression", "tension", "damper"})
        mode_->addItem(gt::ui::springModeLabel(key), QString::fromLatin1(key));
    mode_->setCurrentIndex(mode_->findData(original_.value("mode").toString("bilateral")));
    common->addRow(ui("类型", "Type"), mode_);

    auto* endpoints = new QHBoxLayout;
    auto endpoint = [this, endpoints](const char* letter) {
        auto* box = new gt::ui::SmartSpinBox(this);
        box->setObjectName(QStringLiteral("springNode") + letter);
        box->setRange(0, std::numeric_limits<int>::max());
        box->setSpecialValueText(ui("点选", "Pick"));
        box->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Fixed);
        box->setMinimumWidth(80);
        endpoints->addWidget(new QLabel(letter, this));
        endpoints->addWidget(box, 1);
        connect(box, &QSpinBox::valueChanged, this, &AxialSpringDialog::endpointsChanged);
        return box;
    };
    a_ = endpoint("A");
    b_ = endpoint("B");
    auto* repick = new QPushButton(ui("重选", "Repick"), this);
    repick->setObjectName("springRepick");
    connect(repick, &QPushButton::clicked, this, [this] { setEndpoints(0, 0); });
    endpoints->addWidget(repick);
    common->addRow(ui("节点", "Nodes"), endpoints);
    info_ = new QLabel(this);
    common->addRow(ui("安装长度", "Length"), info_);

    auto* tabs = new QTabWidget(this);
    layout->addWidget(tabs, 1);
    auto tab = [tabs](const QString& label) {
        auto* page = new QWidget(tabs);
        tabs->addTab(page, label);
        auto* form = new QFormLayout(page);
        form->setFieldGrowthPolicy(QFormLayout::AllNonFixedFieldsGrow);
        return form;
    };
    auto unit = [this](Quantity quantity, const char* key, const QString& unitId = {}) {
        auto* value = new UnitValueWidget(quantity, this);
        value->setObjectName(key);
        value->setDecimals(12);
        value->setRange(0., 1.e15);
        value->setSiValue(original_.value(key).toDouble(), unitId);
        value->spinBox()->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Fixed);
        value->spinBox()->setMinimumWidth(118);
        connect(value, &UnitValueWidget::valueChanged, this, &AxialSpringDialog::refresh);
        return value;
    };
    auto number = [this](const char* key) {
        auto* box = new gt::ui::SmartDoubleSpinBox(this);
        box->setObjectName(key);
        box->setDecimals(12);
        box->setRange(0., 1.e15);
        box->setValue(original_.value(key).toDouble());
        box->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Fixed);
        connect(box, &QDoubleSpinBox::valueChanged, this, &AxialSpringDialog::refresh);
        return box;
    };

    auto* basic = tab(ui("参数", "Properties"));
    free_ = unit(Quantity::Length, "freeLength", "mm");
    extension_ = unit(Quantity::Length, "springExtension", "mm");
    extension_->setRange(-1.e15, 1.e15);
    basic->addRow(ui("自由长度", "Free length"), free_);
    basic->addRow(ui("初伸长（压为负）", "Extension (− compressed)"), extension_);
    reset_ = new QPushButton(ui("自由长度取安装长度", "Use installed length"), this);
    reset_->setObjectName("springZero");
    basic->addRow(QString(), reset_);
    connect(reset_, &QPushButton::clicked, this, [this] {
        matchLength_ = true;
        endpointsChanged();
    });
    connect(free_, &UnitValueWidget::valueChanged, this, [this] {
        matchLength_ = false;
        extension_->setSiValue(length_ - free_->siValue());
        refresh();
    });
    connect(extension_, &UnitValueWidget::valueChanged, this, [this] {
        matchLength_ = false;
        free_->setSiValue(length_ - extension_->siValue());
        refresh();
    });
    stiffness_ = unit(Quantity::LineStiffness, "stiffness", "N/m");
    damping_ = number("damping");
    mass_ = unit(Quantity::Mass, "mass", "kg");
    basic->addRow(ui("刚度", "Stiffness"), stiffness_);
    basic->addRow(ui("阻尼 (N·s/m)", "Damping (N·s/m)"), damping_);
    basic->addRow(ui("质量", "Mass"), mass_);

    auto* curveForm = tab(ui("非线性", "Nonlinear"));
    nonlinear_ = new QCheckBox(ui("使用分段线性力–位移曲线", "Piecewise linear force vs. extension"), this);
    nonlinear_->setObjectName("springNonlinear");
    curveForm->addRow(nonlinear_);
    curveForm->addRow(new QLabel(ui("伸长 (mm)   拉力 (N)    ·    受压均为负", "Extension (mm)   Force (N)    ·    Compression negative")));
    curve_ = new QPlainTextEdit(this);
    curve_->setObjectName("springCurve");
    curve_->setPlaceholderText(QStringLiteral("-10\t-50\n-5\t-20\n0\t0"));
    curve_->setLineWrapMode(QPlainTextEdit::NoWrap);
    QStringList lines;
    for (const auto& point : original_.value("curve").toArray()) {
        const auto pair = point.toArray();
        if (pair.size() == 2)
            lines << QString::number(pair.at(0).toDouble() * 1000., 'g', 16) + "\t"
                         + QString::number(pair.at(1).toDouble(), 'g', 16);
    }
    curve_->setPlainText(lines.join('\n'));
    initialCurve_ = curve_->toPlainText();
    nonlinear_->setChecked(!lines.isEmpty());
    curveForm->addRow(curve_);
    curveForm->addRow(new QLabel(ui("按伸长递增，含原点，端部线性外推", "Increasing extension, include (0, 0). Linear extrapolation.")));
    connect(nonlinear_, &QCheckBox::toggled, this, &AxialSpringDialog::refresh);
    connect(curve_, &QPlainTextEdit::textChanged, this, &AxialSpringDialog::refresh);

    auto* more = tab(ui("限位与外形", "Stop and shape"));
    stop_ = new QCheckBox(ui("启用压并限位", "Enable compression stop"), this);
    stop_->setObjectName("springStop");
    stop_->setChecked(original_.value("solidLength").toDouble() > 0.);
    solid_ = unit(Quantity::Length, "solidLength", "mm");
    stopK_ = unit(Quantity::LineStiffness, "stopStiffness", "N/m");
    more->addRow(stop_);
    more->addRow(ui("压并长度", "Solid length"), solid_);
    more->addRow(ui("限位刚度", "Stop stiffness"), stopK_);
    connect(stop_, &QCheckBox::toggled, this, &AxialSpringDialog::refresh);
    diameter_ = unit(Quantity::Length, "coilDiameter", "mm");
    wire_ = unit(Quantity::Length, "wireDiameter", "mm");
    width_ = unit(Quantity::Length, "wireWidth", "mm");
    width_->spinBox()->setSpecialValueText(ui("圆丝", "Round"));
    turns_ = number("turns");
    turns_->setDecimals(0);
    turns_->setRange(1., 500.);
    more->addRow(ui("外径", "Outer diameter"), diameter_);
    more->addRow(ui("丝径 / 轴向厚度", "Wire / axial thickness"), wire_);
    more->addRow(ui("矩形丝径向宽度", "Radial width"), width_);
    more->addRow(ui("圈数", "Turns"), turns_);
    for (auto* value : {diameter_, wire_})
        connect(value, &UnitValueWidget::valueChanged, this, [this] { sizeFromLength_ = false; });

    status_ = new QLabel(this);
    status_->setWordWrap(true);
    status_->setObjectName("springStatus");
    layout->addWidget(status_);
    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, this);
    ok_ = buttons->button(QDialogButtonBox::Ok);
    ok_->setObjectName("springApply");
    ok_->setText(element ? ui("保存", "Save") : ui("创建", "Create"));
    buttons->button(QDialogButtonBox::Cancel)->setText(ui("取消", "Cancel"));
    layout->addWidget(buttons);
    connect(buttons, &QDialogButtonBox::rejected, this, &QDialog::reject);
    connect(buttons, &QDialogButtonBox::accepted, this, [this] {
        QString error;
        const auto data = settings(&error);
        if (length_ > 0. && error.isEmpty() && applyChanges &&
            applyChanges(name_->text().trimmed(), a_->value(), b_->value(), data)) accept();
    });
    connect(mode_, &QComboBox::currentIndexChanged, this, &AxialSpringDialog::refresh);
    if (element && element->subnodeIds.size() == 2)
        setEndpoints(element->subnodeIds[0], element->subnodeIds[1]);
    else setEndpoints(0, 0);
    setMinimumWidth(gt::ui::isEnglish() ? 430 : 360);
}

void AxialSpringDialog::setEndpoints(int a, int b) {
    const QSignalBlocker blockA(a_), blockB(b_);
    a_->setValue(a);
    b_->setValue(b);
    endpointsChanged();
}

void AxialSpringDialog::pick(int id) {
    if (!model_.isInteractiveSubnode(id)) return;
    if (!a_->value() && b_->value() != id) a_->setValue(id);
    else if (!b_->value() && a_->value() != id) b_->setValue(id);
}

void AxialSpringDialog::endpointsChanged() {
    QVector<int> ids;
    for (int id : {a_->value(), b_->value()})
        if (id > 0 && model_.isInteractiveSubnode(id) && !ids.contains(id)) ids.append(id);
    length_ = ids.size() == 2 ? model_.sequenceLengthPrecise({ids[0], ids[1]}) : 0.;
    if (length_ > 0.) {
        info_->setText(QString::number(length_ * 1000., 'g', 10) + " mm");
        if (matchLength_) free_->setSiValue(length_);
        extension_->setSiValue(length_ - free_->siValue());
        if (sizeFromLength_) {
            const auto base = gt::model::defaultSpringSettings(length_);
            diameter_->setSiValue(base["coilDiameter"].toDouble());
            wire_->setSiValue(base["wireDiameter"].toDouble());
        }
    } else {
        info_->setText(ui("请选择两个不同位置的节点", "Pick two distinct positions"));
    }
    if (onEndpointsChanged) onEndpointsChanged(ids);
    refresh();
}

QJsonObject AxialSpringDialog::settings(QString* error) const {
    auto data = original_;
    const QString mode = mode_->currentData().toString();
    const bool damper = mode == "damper";
    const bool stop = !damper && stop_->isChecked();
    data["mode"] = mode;
    data["freeLength"] = damper || matchLength_ ? length_ : free_->siValue();
    data["stiffness"] = damper ? 0. : stiffness_->siValue();
    data["damping"] = damping_->value();
    data["mass"] = mass_->siValue();
    data["solidLength"] = stop ? solid_->siValue() : 0.;
    data["stopStiffness"] = stop ? stopK_->siValue() : 0.;
    data["coilDiameter"] = diameter_->siValue();
    data["wireDiameter"] = wire_->siValue();
    if (width_->siValue() > 0. || data.contains("wireWidth")) data["wireWidth"] = width_->siValue();
    data["turns"] = turns_->value();
    if (stop && solid_->siValue() <= 0.) {
        *error = ui("请设置正的压并长度。", "Set a positive solid length.");
        return data;
    }
    QJsonArray points;
    if (!damper && nonlinear_->isChecked()) {
        if (curve_->toPlainText() == initialCurve_) points = original_.value("curve").toArray();
        else {
            static const QRegularExpression separator(QStringLiteral("[,，;\\s]+"));
            int row = 0;
            for (const auto& line : curve_->toPlainText().split('\n')) {
                ++row;
                if (line.trimmed().isEmpty()) continue;
                const auto cells = line.trimmed().split(separator, Qt::SkipEmptyParts);
                bool okX = false, okY = false;
                double x = cells.value(0).toDouble(&okX);
                double y = cells.value(1).toDouble(&okY);
                if (cells.size() != 2 || !okX || !okY || !std::isfinite(x) || !std::isfinite(y)) {
                    *error = ui("曲线第 %1 行需要两个数值。", "Expected two numbers on line %1.").arg(row);
                    return data;
                }
                points.append(QJsonArray{x * 1.e-3, y});
            }
        }
        if (points.isEmpty()) {
            *error = ui("请填写力–位移曲线。", "Enter force versus extension data.");
            return data;
        }
    }
    data["curve"] = points;
    *error = gt::model::validateSpringSettings(data);
    return data;
}

void AxialSpringDialog::refresh() {
    const bool spring = mode_->currentData() != "damper";
    free_->setEnabled(spring);
    extension_->setEnabled(spring && length_ > 0.);
    reset_->setEnabled(spring && length_ > 0.);
    stiffness_->setEnabled(spring && !nonlinear_->isChecked());
    stop_->setEnabled(spring);
    solid_->setEnabled(spring && stop_->isChecked());
    stopK_->setEnabled(spring && stop_->isChecked());
    wire_->setEnabled(spring);
    turns_->setEnabled(spring);
    width_->setEnabled(spring);
    nonlinear_->setEnabled(spring);
    curve_->setEnabled(spring && nonlinear_->isChecked());
    QString error;
    const auto data = settings(&error);
    ok_->setEnabled(length_ > 0. && error.isEmpty());
    if (length_ <= 0.) status_->setText(ui("在视图中点选或输入节点编号。", "Pick in the viewport or enter node IDs."));
    else if (!error.isEmpty()) status_->setText(error);
    else if (spring)
        status_->setText(ui("初始轴力 %1 N（拉为正）", "Initial force %1 N (tension positive)")
                         .arg(gt::model::springForce(data, length_), 0, 'g', 8));
    else status_->setText(ui("阻尼力与轴向速度成正比。", "Force is proportional to axial velocity."));
}
