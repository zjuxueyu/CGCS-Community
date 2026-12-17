#include <QCoreApplication>
#include "dialogs/NodeCreationDialog.h"

#include <QApplication>
#include <QCheckBox>
#include <QComboBox>
#include <QDialogButtonBox>
#include <QFormLayout>
#include <QGridLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QPushButton>
#include <QVBoxLayout>
#include <algorithm>

#include "ui/UiHelpers.h"
#include "ui/UiScale.h"
#include "ui/UnitValueWidget.h"

NodeCreationDialog::NodeCreationDialog(QWidget* parent)
    : QDialog(parent) {
    setWindowTitle(QCoreApplication::translate("CGCS", "创建节点"));
    // 非模态：对话框打开期间绘图区仍可点击放置、旋转与缩放。
    setModal(false);
    setWindowModality(Qt::NonModal);
    resize(gt::ui::dps(400, 360));

    auto* rootLayout = new QVBoxLayout(this);
    rootLayout->setContentsMargins(gt::ui::dp(16), gt::ui::dp(16), gt::ui::dp(16), gt::ui::dp(16));
    rootLayout->setSpacing(gt::ui::dp(8));

    auto* titleLabel = new QLabel(QCoreApplication::translate("CGCS", "创建节点"), this);
    QFont titleFont = titleLabel->font();
    titleFont.setPointSizeF(13.0 * gt::ui::UiScale::instance().fontScale());
    titleFont.setBold(true);
    titleLabel->setFont(titleFont);
    rootLayout->addWidget(titleLabel);

    auto* paramGroup = new QGroupBox(QCoreApplication::translate("CGCS", "参数"), this);
    auto* paramLayout = new QFormLayout(paramGroup);
    paramLayout->setHorizontalSpacing(12);
    paramLayout->setVerticalSpacing(6);
    massSpin_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Mass, paramGroup);
    massSpin_->setRange(0.0, 1.0e9);
    massSpin_->setDecimals(4);
    massSpin_->setSiValue(0.0);
    paramLayout->addRow(QCoreApplication::translate("CGCS", "质量"), massSpin_);
    const QString coordLabels[3] = {QCoreApplication::translate("CGCS", "X 坐标"), QCoreApplication::translate("CGCS", "Y 坐标"), QCoreApplication::translate("CGCS", "Z 坐标")};
    for (std::size_t axis = 0; axis < coordSpins_.size(); ++axis) {
        auto* spin = new gt::ui::UnitValueWidget(gt::units::Quantity::Length, paramGroup);
        spin->setRange(-1.0e6, 1.0e6);
        spin->setDecimals(4);
        spin->setSingleStep(0.1);
        spin->setSiValue(0.0);
        // 程序写入（setSiValue）屏蔽信号，这里收到的都是用户编辑。
        connect(spin, &gt::ui::UnitValueWidget::valueChanged, this, [this]() { emit coordinatesEdited(); });
        coordSpins_[axis] = spin;
        paramLayout->addRow(coordLabels[axis], spin);
    }
    rootLayout->addWidget(paramGroup);

    auto* placementGroup = new QGroupBox(QCoreApplication::translate("CGCS", "绘图区放置"), this);
    auto* placementLayout = new QVBoxLayout(placementGroup);
    placementLayout->setSpacing(gt::ui::dp(6));
    auto* planeForm = new QFormLayout();
    planeForm->setHorizontalSpacing(12);
    planeForm->setVerticalSpacing(6);
    workPlaneCombo_ = new QComboBox(placementGroup);
    workPlaneCombo_->addItem(QCoreApplication::translate("CGCS", "自动（俯视用 XY，平视用 XZ/YZ）"));
    workPlaneCombo_->addItem(QCoreApplication::translate("CGCS", "XY 平面"));
    workPlaneCombo_->addItem(QCoreApplication::translate("CGCS", "XZ 平面"));
    workPlaneCombo_->addItem(QCoreApplication::translate("CGCS", "YZ 平面"));
    planeForm->addRow(QCoreApplication::translate("CGCS", "工作平面"), workPlaneCombo_);
    planeOffsetLabel_ = new QLabel(placementGroup);
    planeOffsetSpin_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Length, placementGroup);
    planeOffsetSpin_->setRange(-1.0e6, 1.0e6);
    planeOffsetSpin_->setDecimals(4);
    planeOffsetSpin_->setSingleStep(0.1);
    planeOffsetSpin_->setSiValue(0.0);
    planeForm->addRow(planeOffsetLabel_, planeOffsetSpin_);

    auto* snapPanel = new QWidget(placementGroup);
    auto* snapGrid = new QGridLayout(snapPanel);
    snapGrid->setContentsMargins(0, 0, 0, 0);
    snapGrid->setHorizontalSpacing(gt::ui::dp(10));
    snapGrid->setVerticalSpacing(gt::ui::dp(4));
    const gt::modelling::SnapFilter defaultSnaps;
    auto makeSnapCheck = [&](gt::modelling::SnapKind kind, bool checked, int row, int column) {
        auto* check = new QCheckBox(gt::modelling::snapKindLabel(kind), snapPanel);
        check->setChecked(checked);
        snapGrid->addWidget(check, row, column);
        connect(check, &QCheckBox::toggled, this, [this](bool) { emit placementOptionsChanged(); });
        return check;
    };
    snapNodeCheck_ = makeSnapCheck(gt::modelling::SnapKind::Node, defaultSnaps.node, 0, 0);
    snapCornerCheck_ = makeSnapCheck(gt::modelling::SnapKind::Corner, defaultSnaps.corner, 0, 1);
    snapEdgeMidpointCheck_ = makeSnapCheck(gt::modelling::SnapKind::EdgeMidpoint, defaultSnaps.edgeMidpoint, 0, 2);
    snapCircleCenterCheck_ = makeSnapCheck(gt::modelling::SnapKind::CircleCenter, defaultSnaps.circleCenter, 1, 0);
    snapMemberMidpointCheck_ = makeSnapCheck(gt::modelling::SnapKind::MemberMidpoint, defaultSnaps.memberMidpoint, 1, 1);
    snapFaceCenterCheck_ = makeSnapCheck(gt::modelling::SnapKind::FaceCenter, defaultSnaps.faceCenter, 1, 2);
    planeForm->addRow(QCoreApplication::translate("CGCS", "自动捕捉"), snapPanel);
    placementLayout->addLayout(planeForm);
    rootLayout->addWidget(placementGroup);
    rootLayout->addStretch(1);

    connect(workPlaneCombo_, &QComboBox::currentIndexChanged, this, [this](int index) {
        // 固定平面时法向轴随之确定；自动模式等绘图区按视角回报。
        if (index == 1) {
            activePlaneAxis_ = 2;
        } else if (index == 2) {
            activePlaneAxis_ = 1;
        } else if (index == 3) {
            activePlaneAxis_ = 0;
        }
        refreshPlaneOffsetEditor();
        emit placementOptionsChanged();
    });
    connect(planeOffsetSpin_, &gt::ui::UnitValueWidget::valueChanged, this, [this](double value) {
        planeOffsets_[static_cast<std::size_t>(std::clamp(activePlaneAxis_, 0, 2))] = value;
        emit placementOptionsChanged();
    });
    refreshPlaneOffsetEditor();

    auto* buttonRow = new QHBoxLayout();
    buttonRow->setSpacing(gt::ui::dp(8));
    auto* importButton = new QPushButton(QCoreApplication::translate("CGCS", "批量导入…"), this);
    importButton->setToolTip(QCoreApplication::translate("CGCS", "从 txt/csv 坐标文件批量创建节点"));
    importButton->setAutoDefault(false);
    connect(importButton, &QPushButton::clicked, this, &NodeCreationDialog::batchImportRequested);
    auto* buttonBox = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, this);
    QPushButton* okButton = buttonBox->button(QDialogButtonBox::Ok);
    okButton->setText(QCoreApplication::translate("CGCS", "创建"));
    // 回车键始终触发“创建”，无需鼠标点按钮。
    okButton->setAutoDefault(true);
    okButton->setDefault(true);
    if (QPushButton* cancelButton = buttonBox->button(QDialogButtonBox::Cancel)) {
        cancelButton->setText(QCoreApplication::translate("CGCS", "取消"));
        cancelButton->setAutoDefault(false);
    }
    // 点“创建”不关闭对话框，允许连续创建；仅“取消”/关闭窗口退出。
    connect(buttonBox, &QDialogButtonBox::accepted, this, &NodeCreationDialog::applyRequested);
    connect(buttonBox, &QDialogButtonBox::rejected, this, &QDialog::reject);
    buttonRow->addWidget(importButton);
    buttonRow->addStretch(1);
    buttonRow->addWidget(buttonBox);
    rootLayout->addLayout(buttonRow);
    // 初始焦点放在“创建”按钮而不是质量/坐标框：激活对话框后直接键入的坐标交给绘图区，
    // 不会误写进第一个输入框。
    okButton->setFocus();
    gt::ui::finalizeDialogWindow(this, parentWidget(), QSize(400, 360));
}

NodeCreationDialog::Result NodeCreationDialog::result() const {
    Result value;
    value.mass = static_cast<float>(massSpin_->siValue());
    for (std::size_t axis = 0; axis < coordSpins_.size(); ++axis) {
        value.coord[axis] = coordSpins_[axis]->siValue();
    }
    return value;
}

QVector3D NodeCreationDialog::placementPoint() const {
    QVector3D point(0.0f, 0.0f, 0.0f);
    for (std::size_t axis = 0; axis < coordSpins_.size(); ++axis) {
        point[static_cast<int>(axis)] = static_cast<float>(coordSpins_[axis]->siValue());
    }
    return point;
}

void NodeCreationDialog::setPlacementPoint(const QVector3D& point) {
    for (std::size_t axis = 0; axis < coordSpins_.size(); ++axis) {
        // setSiValue 内部屏蔽了信号，不会被当作用户编辑。
        coordSpins_[axis]->setSiValue(static_cast<double>(point[static_cast<int>(axis)]));
    }
}

bool NodeCreationDialog::isEditingCoordinates() const {
    if (!isActiveWindow()) {
        return false;
    }
    const QWidget* focus = QApplication::focusWidget();
    if (focus == nullptr) {
        return false;
    }
    return std::any_of(coordSpins_.begin(), coordSpins_.end(), [focus](const gt::ui::UnitValueWidget* editor) {
        return editor != nullptr && (focus == editor || editor->isAncestorOf(focus));
    });
}

NodeCreationDialog::PlacementOptions NodeCreationDialog::placementOptions() const {
    PlacementOptions options;
    options.workPlane = workPlaneCombo_ != nullptr ? workPlaneCombo_->currentIndex() : 0;
    options.planeOffsets = planeOffsets_;
    options.snapFilter.node = snapNodeCheck_ != nullptr && snapNodeCheck_->isChecked();
    options.snapFilter.corner = snapCornerCheck_ != nullptr && snapCornerCheck_->isChecked();
    options.snapFilter.edgeMidpoint = snapEdgeMidpointCheck_ != nullptr && snapEdgeMidpointCheck_->isChecked();
    options.snapFilter.circleCenter = snapCircleCenterCheck_ != nullptr && snapCircleCenterCheck_->isChecked();
    options.snapFilter.memberMidpoint = snapMemberMidpointCheck_ != nullptr && snapMemberMidpointCheck_->isChecked();
    options.snapFilter.faceCenter = snapFaceCenterCheck_ != nullptr && snapFaceCenterCheck_->isChecked();
    return options;
}

void NodeCreationDialog::setActivePlaneAxis(int axis) {
    if (axis < 0 || axis > 2 || workPlaneCombo_ == nullptr || workPlaneCombo_->currentIndex() != 0
        || axis == activePlaneAxis_) {
        return;
    }
    activePlaneAxis_ = axis;
    refreshPlaneOffsetEditor();
}

void NodeCreationDialog::refreshPlaneOffsetEditor() {
    if (planeOffsetLabel_ == nullptr || planeOffsetSpin_ == nullptr) {
        return;
    }
    const QString axisNames[3] = {QCoreApplication::translate("CGCS", "YZ 平面 X ="),
                                  QCoreApplication::translate("CGCS", "XZ 平面 Y ="),
                                  QCoreApplication::translate("CGCS", "XY 平面 Z =")};
    const int axis = std::clamp(activePlaneAxis_, 0, 2);
    const bool automatic = workPlaneCombo_ != nullptr && workPlaneCombo_->currentIndex() == 0;
    planeOffsetLabel_->setText((automatic ? QCoreApplication::translate("CGCS", "当前 ") : QString()) + axisNames[axis]);
    planeOffsetSpin_->setSiValue(planeOffsets_[static_cast<std::size_t>(axis)]);
}
