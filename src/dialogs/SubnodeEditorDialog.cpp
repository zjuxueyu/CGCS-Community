#include <QCoreApplication>
#include "dialogs/SubnodeEditorDialog.h"

#include <QAbstractItemView>
#include <QApplication>
#include <QButtonGroup>
#include <QCheckBox>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QGridLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QLabel>
#include <QLineEdit>
#include <QPushButton>
#include <QRadioButton>
#include <QTableWidget>
#include <QVBoxLayout>
#include <algorithm>
#include <cmath>

#include "ui/UiHelpers.h"
#include "ui/UiScale.h"

namespace {

QString formatNumber(double value) {
    return QString::number(std::abs(value) < 5.0e-9 ? 0.0 : value, 'g', 6);
}

} // namespace

SubnodeEditorDialog::SubnodeEditorDialog(QWidget* parent)
    : QDialog(parent) {
    setWindowTitle(QCoreApplication::translate("CGCS", "编辑刚体子节点"));
    setModal(false);
    setWindowModality(Qt::NonModal);

    auto* root = new QVBoxLayout(this);
    root->setContentsMargins(gt::ui::dp(14), gt::ui::dp(14), gt::ui::dp(14), gt::ui::dp(14));
    root->setSpacing(gt::ui::dp(8));

    auto* bodyRow = new QHBoxLayout();
    bodyRow->addWidget(new QLabel(QCoreApplication::translate("CGCS", "刚体"), this));
    bodyCombo_ = new gt::ui::SmartComboBox(this);
    bodyCombo_->setMinimumWidth(gt::ui::dp(220));
    bodyRow->addWidget(bodyCombo_, 1);
    pickBodyButton_ = new QPushButton(QCoreApplication::translate("CGCS", "绘图区点选"), this);
    pickBodyButton_->setAutoDefault(false);
    bodyRow->addWidget(pickBodyButton_);
    root->addLayout(bodyRow);
    connect(bodyCombo_, &QComboBox::currentIndexChanged, this, [this]() {
        if (!updating_) {
            emit bodyChanged(currentBodyId());
        }
    });
    connect(pickBodyButton_, &QPushButton::clicked, this, &SubnodeEditorDialog::pickBodyRequested);

    bodyInfoLabel_ = new QLabel(this);
    bodyInfoLabel_->setWordWrap(true);
    bodyInfoLabel_->setStyleSheet(QStringLiteral("color:#9fb3c4;"));
    root->addWidget(bodyInfoLabel_);

    table_ = new QTableWidget(this);
    table_->setColumnCount(7);
    table_->setHorizontalHeaderLabels({QStringLiteral("ID"), QCoreApplication::translate("CGCS", "名称"), QStringLiteral("X"), QStringLiteral("Y"),
                                       QStringLiteral("Z"), QStringLiteral("状态"), QStringLiteral("连接")});
    table_->setSelectionBehavior(QAbstractItemView::SelectRows);
    table_->setSelectionMode(QAbstractItemView::ExtendedSelection);
    table_->setEditTriggers(QAbstractItemView::NoEditTriggers);
    table_->verticalHeader()->setVisible(false);
    table_->horizontalHeader()->setSectionResizeMode(QHeaderView::ResizeToContents);
    table_->horizontalHeader()->setStretchLastSection(true);
    table_->setMinimumHeight(gt::ui::dp(220));
    table_->setMinimumWidth(gt::ui::dp(430));
    root->addWidget(table_, 1);
    connect(table_, &QTableWidget::itemSelectionChanged, this, [this]() {
        if (!updating_) {
            emit selectionChanged();
        }
    });

    auto* actionRow = new QHBoxLayout();
    deactivateButton_ = new QPushButton(QCoreApplication::translate("CGCS", "停用（删除）"), this);
    deactivateButton_->setToolTip(QCoreApplication::translate("CGCS", "停用的子节点不能连接单元、不参加拓扑优化；引用它的单元、约束、荷载会一并删除"));
    activateButton_ = new QPushButton(QCoreApplication::translate("CGCS", "启用"), this);
    removeButton_ = new QPushButton(QCoreApplication::translate("CGCS", "彻底移除"), this);
    removeButton_->setToolTip(QCoreApplication::translate("CGCS", "从刚体上永久移除所选子节点（仅网格实体刚体可用）"));
    auto* selectAllButton = new QPushButton(QCoreApplication::translate("CGCS", "全选"), this);
    for (QPushButton* button : {deactivateButton_, activateButton_, removeButton_, selectAllButton}) {
        button->setAutoDefault(false);
        actionRow->addWidget(button);
    }
    actionRow->addStretch(1);
    root->addLayout(actionRow);
    connect(deactivateButton_, &QPushButton::clicked, this, &SubnodeEditorDialog::deactivateRequested);
    connect(activateButton_, &QPushButton::clicked, this, &SubnodeEditorDialog::activateRequested);
    connect(removeButton_, &QPushButton::clicked, this, &SubnodeEditorDialog::removeRequested);
    connect(selectAllButton, &QPushButton::clicked, table_, &QTableWidget::selectAll);

    auto* viewportBox = new QGroupBox(QCoreApplication::translate("CGCS", "绘图区操作"), this);
    auto* viewportLayout = new QVBoxLayout(viewportBox);
    auto* modeRow = new QHBoxLayout();
    selectModeRadio_ = new QRadioButton(QCoreApplication::translate("CGCS", "单击选择子节点（Ctrl 多选）"), viewportBox);
    addModeRadio_ = new QRadioButton(QCoreApplication::translate("CGCS", "单击刚体添加子节点"), viewportBox);
    selectModeRadio_->setChecked(true);
    auto* modeGroup = new QButtonGroup(this);
    modeGroup->addButton(selectModeRadio_);
    modeGroup->addButton(addModeRadio_);
    modeRow->addWidget(selectModeRadio_);
    modeRow->addWidget(addModeRadio_);
    modeRow->addStretch(1);
    viewportLayout->addLayout(modeRow);
    connect(addModeRadio_, &QRadioButton::toggled, this, [this]() {
        if (!updating_) {
            emit modeChanged();
        }
    });

    auto* snapPanel = new QWidget(viewportBox);
    auto* snapGrid = new QGridLayout(snapPanel);
    snapGrid->setContentsMargins(0, 0, 0, 0);
    snapGrid->setHorizontalSpacing(gt::ui::dp(10));
    snapGrid->setVerticalSpacing(gt::ui::dp(4));
    auto makeSnapCheck = [&](gt::modelling::SnapKind kind, bool checked, int row, int column) {
        auto* check = new QCheckBox(gt::modelling::snapKindLabel(kind), snapPanel);
        check->setChecked(checked);
        snapGrid->addWidget(check, row, column);
        connect(check, &QCheckBox::toggled, this, [this](bool) { emit snapOptionsChanged(); });
        return check;
    };
    snapCornerCheck_ = makeSnapCheck(gt::modelling::SnapKind::Corner, true, 0, 0);
    snapEdgeMidpointCheck_ = makeSnapCheck(gt::modelling::SnapKind::EdgeMidpoint, true, 0, 1);
    snapCircleCenterCheck_ = makeSnapCheck(gt::modelling::SnapKind::CircleCenter, true, 0, 2);
    snapFaceCenterCheck_ = makeSnapCheck(gt::modelling::SnapKind::FaceCenter, true, 1, 0);
    snapMeshVertexCheck_ = makeSnapCheck(gt::modelling::SnapKind::MeshVertex, false, 1, 1);
    snapSurfaceCheck_ = makeSnapCheck(gt::modelling::SnapKind::SurfacePoint, true, 1, 2);
    auto* snapForm = new QFormLayout();
    snapForm->addRow(QCoreApplication::translate("CGCS", "添加时捕捉"), snapPanel);
    viewportLayout->addLayout(snapForm);
    root->addWidget(viewportBox);

    auto* addBox = new QGroupBox(QCoreApplication::translate("CGCS", "按坐标添加"), this);
    auto* addLayout = new QHBoxLayout(addBox);
    for (std::size_t axis = 0; axis < 3; ++axis) {
        auto* spin = new gt::ui::SmartDoubleSpinBox(addBox);
        spin->setRange(-1.0e6, 1.0e6);
        spin->setDecimals(4);
        spin->setSingleStep(0.1);
        spin->setPrefix(QStringList{QStringLiteral("X "), QStringLiteral("Y "), QStringLiteral("Z ")}[static_cast<int>(axis)]);
        coordSpins_[axis] = spin;
        addLayout->addWidget(spin, 1);
    }
    nameEdit_ = new QLineEdit(addBox);
    nameEdit_->setPlaceholderText(QCoreApplication::translate("CGCS", "名称（可空）"));
    nameEdit_->setMaximumWidth(gt::ui::dp(110));
    addLayout->addWidget(nameEdit_);
    auto* addButton = new QPushButton(QCoreApplication::translate("CGCS", "添加"), addBox);
    addButton->setAutoDefault(false);
    addLayout->addWidget(addButton);
    connect(addButton, &QPushButton::clicked, this, &SubnodeEditorDialog::addAtCoordinateRequested);
    root->addWidget(addBox);

    statusLabel_ = new QLabel(this);
    statusLabel_->setWordWrap(true);
    statusLabel_->setStyleSheet(QStringLiteral("color:#9fb3c4;"));
    statusLabel_->setMinimumHeight(2 * statusLabel_->fontMetrics().lineSpacing() + gt::ui::dp(2));
    statusLabel_->setAlignment(Qt::AlignLeft | Qt::AlignTop);
    root->addWidget(statusLabel_);

    auto* closeRow = new QHBoxLayout();
    closeRow->addStretch(1);
    auto* closeButton = new QPushButton(QCoreApplication::translate("CGCS", "关闭"), this);
    closeButton->setAutoDefault(false);
    connect(closeButton, &QPushButton::clicked, this, &QDialog::reject);
    closeRow->addWidget(closeButton);
    root->addLayout(closeRow);

    gt::ui::finalizeDialogWindow(this, parentWidget(), QSize(480, 640), 18, false);
}

void SubnodeEditorDialog::setBodies(const std::vector<BodyEntry>& bodies, int currentId) {
    updating_ = true;
    bodyCombo_->clear();
    int index = -1;
    for (const BodyEntry& body : bodies) {
        bodyCombo_->addItem(body.label, body.id);
        if (body.id == currentId) {
            index = bodyCombo_->count() - 1;
        }
    }
    bodyCombo_->setCurrentIndex(index);
    updating_ = false;
}

int SubnodeEditorDialog::currentBodyId() const {
    return bodyCombo_->currentIndex() >= 0 ? bodyCombo_->currentData().toInt() : 0;
}

void SubnodeEditorDialog::setSubnodes(const std::vector<SubnodeRow>& rows, const QString& bodyInfo, bool canRemovePermanently) {
    const QList<int> previous = selectedSubnodeIds();
    updating_ = true;
    canRemovePermanently_ = canRemovePermanently;
    bodyInfoLabel_->setText(bodyInfo);
    table_->setRowCount(static_cast<int>(rows.size()));
    const QColor inactiveColor(128, 138, 148);
    for (int row = 0; row < static_cast<int>(rows.size()); ++row) {
        const SubnodeRow& entry = rows[static_cast<std::size_t>(row)];
        const QStringList cells = {QString::number(entry.id), entry.name, formatNumber(entry.coord.x()), formatNumber(entry.coord.y()),
                                   formatNumber(entry.coord.z()), entry.active ? QStringLiteral("启用") : QStringLiteral("停用"),
                                   entry.dependencies > 0 ? QString::number(entry.dependencies) : QString()};
        for (int column = 0; column < cells.size(); ++column) {
            auto* item = new QTableWidgetItem(cells[column]);
            item->setData(Qt::UserRole, entry.id);
            if (!entry.active) {
                item->setForeground(inactiveColor);
            }
            if (column >= 2 && column <= 4) {
                item->setTextAlignment(Qt::AlignRight | Qt::AlignVCenter);
            }
            table_->setItem(row, column, item);
        }
        if (previous.contains(entry.id)) {
            table_->selectRow(row);
        }
    }
    removeButton_->setEnabled(canRemovePermanently_);
    updating_ = false;
}

QList<int> SubnodeEditorDialog::selectedSubnodeIds() const {
    QList<int> ids;
    for (const QModelIndex& index : table_->selectionModel()->selectedRows()) {
        if (const QTableWidgetItem* item = table_->item(index.row(), 0)) {
            ids.push_back(item->data(Qt::UserRole).toInt());
        }
    }
    std::sort(ids.begin(), ids.end());
    return ids;
}

void SubnodeEditorDialog::setSelectedSubnodeIds(const QList<int>& ids) {
    updating_ = true;
    table_->clearSelection();
    table_->setSelectionMode(QAbstractItemView::MultiSelection);
    for (int row = 0; row < table_->rowCount(); ++row) {
        if (const QTableWidgetItem* item = table_->item(row, 0); item != nullptr && ids.contains(item->data(Qt::UserRole).toInt())) {
            table_->selectRow(row);
            table_->scrollToItem(item);
        }
    }
    table_->setSelectionMode(QAbstractItemView::ExtendedSelection);
    updating_ = false;
    emit selectionChanged();
}

SubnodeEditorDialog::Mode SubnodeEditorDialog::mode() const {
    return addModeRadio_->isChecked() ? Mode::Add : Mode::Select;
}

void SubnodeEditorDialog::setMode(Mode mode) {
    (mode == Mode::Add ? addModeRadio_ : selectModeRadio_)->setChecked(true);
}

gt::modelling::SnapFilter SubnodeEditorDialog::addSnapFilter() const {
    gt::modelling::SnapFilter filter;
    filter.node = false;
    filter.memberMidpoint = false;
    filter.corner = snapCornerCheck_->isChecked();
    filter.edgeMidpoint = snapEdgeMidpointCheck_->isChecked();
    filter.circleCenter = snapCircleCenterCheck_->isChecked();
    filter.faceCenter = snapFaceCenterCheck_->isChecked();
    filter.meshVertex = snapMeshVertexCheck_->isChecked();
    filter.surfacePoint = snapSurfaceCheck_->isChecked();
    return filter;
}

QVector3D SubnodeEditorDialog::coordinate() const {
    QVector3D point;
    for (std::size_t axis = 0; axis < 3; ++axis) {
        point[static_cast<int>(axis)] = static_cast<float>(coordSpins_[axis]->value());
    }
    return point;
}

void SubnodeEditorDialog::setCoordinate(const QVector3D& point) {
    for (std::size_t axis = 0; axis < 3; ++axis) {
        const QSignalBlocker blocker(coordSpins_[axis]);
        coordSpins_[axis]->setValue(static_cast<double>(point[static_cast<int>(axis)]));
    }
}

bool SubnodeEditorDialog::isEditingCoordinate() const {
    if (!isActiveWindow()) {
        return false;
    }
    const QWidget* focus = QApplication::focusWidget();
    for (QDoubleSpinBox* spin : coordSpins_) {
        if (focus != nullptr && (focus == spin || spin->isAncestorOf(focus))) {
            return true;
        }
    }
    return false;
}

QString SubnodeEditorDialog::newSubnodeName() const {
    return nameEdit_->text().trimmed();
}

void SubnodeEditorDialog::setStatus(const QString& text) {
    if (statusLabel_->text() != text) {
        statusLabel_->setText(text);
    }
}
