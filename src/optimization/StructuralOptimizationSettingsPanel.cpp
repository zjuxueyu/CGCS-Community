#include <QCoreApplication>
#include "optimization/StructuralOptimizationSettingsPanel.h"

#include <QAbstractItemView>
#include <QAbstractSpinBox>
#include <QCheckBox>
#include <QComboBox>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QEvent>
#include <QFocusEvent>
#include <QFormLayout>
#include <QFrame>
#include <QGridLayout>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QLabel>
#include <QLineEdit>
#include <QMenu>
#include <QMouseEvent>
#include <QPushButton>
#include <QSignalBlocker>
#include <QSpinBox>
#include <QStringList>
#include <QTableWidget>
#include <QTableWidgetItem>
#include <QToolButton>
#include <QVBoxLayout>
#include <QWidget>

#include <algorithm>
#include <cmath>
#include <unordered_set>

#include "ui/UiScale.h"

namespace {

constexpr int kIdRole = Qt::UserRole + 3;
const char* const kAxisNames[] = {"X", "Y", "Z"};

// Table cells are edited by typing or the wheel; arrows would not fit the narrow column.
QDoubleSpinBox* createCellSpin(QWidget* parent, double minimum, double maximum, int decimals, double value) {
    auto* spin = new QDoubleSpinBox(parent);
    spin->setRange(minimum, maximum);
    spin->setDecimals(decimals);
    spin->setValue(value);
    spin->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
    spin->setButtonSymbols(QAbstractSpinBox::NoButtons);
    spin->setFrame(false);
    return spin;
}

// Rounds to 1, 2 or 5 times a power of ten.
double niceValue(double value) {
    if (!(value > 0.0) || !std::isfinite(value)) {
        return 0.0;
    }
    const double magnitude = std::pow(10.0, std::floor(std::log10(value)));
    const double fraction = value / magnitude;
    const double nice = fraction < 1.5 ? 1.0 : (fraction < 3.5 ? 2.0 : (fraction < 7.5 ? 5.0 : 10.0));
    return nice * magnitude;
}

QString idList(const std::vector<int>& ids) {
    QStringList parts;
    for (int id : ids) {
        parts.push_back(QString::number(id));
    }
    return parts.join(QStringLiteral(", "));
}

constexpr const char* kRowProperty = "optimizationTableRow";

// The selected row is the target of picking, clearing and deleting, so it changes on a
// click only: moving with a button held never drags the selection along, and a click
// into a row's editor selects that row.
class ClickRowSelector : public QObject {
public:
    explicit ClickRowSelector(QTableWidget* table)
        : QObject(table), table_(table) {
        table->viewport()->installEventFilter(this);
    }

    // `widget` sits in `row`; a click into it, or into any of its parts, selects the row.
    void watch(QWidget* widget, int row) {
        widget->setProperty(kRowProperty, row);
        widget->installEventFilter(this);
        for (QWidget* part : widget->findChildren<QWidget*>()) {
            part->installEventFilter(this);
        }
    }

protected:
    bool eventFilter(QObject* watched, QEvent* event) override {
        if (watched == table_->viewport()) {
            return event->type() == QEvent::MouseMove
                   && static_cast<QMouseEvent*>(event)->buttons() != Qt::NoButton;
        }
        bool chosen = event->type() == QEvent::MouseButtonPress;
        if (event->type() == QEvent::FocusIn) {
            const Qt::FocusReason reason = static_cast<QFocusEvent*>(event)->reason();
            chosen = reason == Qt::MouseFocusReason || reason == Qt::TabFocusReason || reason == Qt::BacktabFocusReason;
        }
        if (chosen) {
            for (QObject* object = watched; object != nullptr && object != table_; object = object->parent()) {
                const QVariant row = object->property(kRowProperty);
                if (row.isValid()) {
                    if (table_->currentRow() != row.toInt() || table_->selectedItems().isEmpty()) {
                        table_->selectRow(row.toInt());
                    }
                    break;
                }
            }
        }
        return false;
    }

private:
    QTableWidget* table_;
};

QTableWidget* createTable(QWidget* parent, const QStringList& headers) {
    auto* table = new QTableWidget(parent);
    table->setColumnCount(headers.size());
    table->setHorizontalHeaderLabels(headers);
    table->verticalHeader()->setVisible(false);
    table->verticalHeader()->setDefaultSectionSize(gt::ui::dp(26));
    table->setSelectionBehavior(QAbstractItemView::SelectRows);
    table->setSelectionMode(QAbstractItemView::SingleSelection);
    table->setEditTriggers(QAbstractItemView::NoEditTriggers);
    table->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    table->setProperty("rowSelector", QVariant::fromValue<QObject*>(new ClickRowSelector(table)));
    return table;
}

// Puts `widget` in a cell; clicking into it selects its row.
void setRowCellWidget(QTableWidget* table, int row, int column, QWidget* widget) {
    table->setCellWidget(row, column, widget);
    if (auto* selector = static_cast<ClickRowSelector*>(table->property("rowSelector").value<QObject*>())) {
        selector->watch(widget, row);
    }
}

// The table is as tall as its rows, between `minRows` and `maxRows`.
void fitTableHeight(QTableWidget* table, int minRows, int maxRows) {
    const int rows = std::clamp(table->rowCount(), minRows, maxRows);
    table->setFixedHeight(table->horizontalHeader()->sizeHint().height()
                          + rows * table->verticalHeader()->defaultSectionSize() + 2 * table->frameWidth());
}

// Replaced cell widgets are only deleted later, which a nested event loop
// postpones; hide them so they cannot cover the new rows.
void hideCellWidgets(QTableWidget* table) {
    for (int row = 0; row < table->rowCount(); ++row) {
        for (int column = 0; column < table->columnCount(); ++column) {
            if (QWidget* widget = table->cellWidget(row, column)) {
                widget->hide();
            }
        }
    }
}

QPushButton* createPickButton(QWidget* parent) {
    auto* button = new QPushButton(QCoreApplication::translate("CGCS", "拾取"), parent);
    button->setCheckable(true);
    return button;
}

// Buttons may get narrower than the style's default minimum so the column stays slim.
void allowNarrow(QPushButton* button) {
    button->setMinimumWidth(gt::ui::dp(40));
}

QHBoxLayout* buttonRow(std::initializer_list<QPushButton*> buttons) {
    auto* row = new QHBoxLayout();
    row->setSpacing(gt::ui::dp(4));
    for (QPushButton* button : buttons) {
        allowNarrow(button);
        row->addWidget(button);
    }
    return row;
}

// A framed section whose body folds away under its title, so the column stays short.
class FoldingSection : public QFrame {
public:
    FoldingSection(const QString& title, QWidget* parent)
        : QFrame(parent) {
        setObjectName(QStringLiteral("optimizationSection"));
        setStyleSheet(QStringLiteral("#optimizationSection { border: 1px solid #2c333b; border-radius: %1px; }")
                          .arg(gt::ui::dp(4)));
        auto* layout = new QVBoxLayout(this);
        layout->setContentsMargins(gt::ui::dp(2), gt::ui::dp(2), gt::ui::dp(2), gt::ui::dp(2));
        layout->setSpacing(0);
        auto* headerRow = new QHBoxLayout();
        header_ = new QToolButton(this);
        header_->setObjectName(QStringLiteral("sectionHeader"));
        header_->setText(title);
        header_->setAutoRaise(true);
        header_->setToolButtonStyle(Qt::ToolButtonTextBesideIcon);
        header_->setArrowType(Qt::DownArrow);
        QFont font = header_->font();
        font.setBold(true);
        header_->setFont(font);
        headerRow->addWidget(header_);
        headerRow->addStretch(1);
        layout->addLayout(headerRow);
        body_ = new QWidget(this);
        layout->addWidget(body_);
        // Not a checkable button: a checked one would be drawn as a pressed toggle.
        QObject::connect(header_, &QToolButton::clicked, body_, [this]() {
            const bool expand = body_->isHidden();
            body_->setVisible(expand);
            header_->setArrowType(expand ? Qt::DownArrow : Qt::RightArrow);
        });
    }

    QWidget* body() const { return body_; }

private:
    QToolButton* header_ = nullptr;
    QWidget* body_ = nullptr;
};

void setSectionMargins(QLayout* layout) {
    layout->setContentsMargins(gt::ui::dp(4), gt::ui::dp(2), gt::ui::dp(4), gt::ui::dp(4));
}

QString loadGroupName(const StructuralOptimizationSettingsPanel::LoadGroupOption& group) {
    if (group.name.compare(QStringLiteral("self-weight"), Qt::CaseInsensitive) == 0) {
        return QStringLiteral("自重");
    }
    return group.name.isEmpty() ? QCoreApplication::translate("CGCS", "荷载组 %1").arg(group.id) : group.name;
}

// Secondary dialog for one load case: its name and the load groups it applies, each with a factor.
class LoadCaseDialog : public QDialog {
public:
    LoadCaseDialog(const QString& title,
                   const QString& name,
                   const std::vector<StructuralOptimizationSettingsPanel::LoadGroupOption>& groups,
                   const std::map<int, double>& factors,
                   QWidget* parent)
        : QDialog(parent) {
        setObjectName(QStringLiteral("optimizationLoadCaseDialog"));
        setWindowTitle(title);
        resize(gt::ui::dp(420), gt::ui::dp(380));
        auto* root = new QVBoxLayout(this);
        auto* form = new QFormLayout();
        name_ = new QLineEdit(name, this);
        form->addRow(QCoreApplication::translate("CGCS", "名称"), name_);
        root->addLayout(form);

        table_ = new QTableWidget(static_cast<int>(groups.size()), 3, this);
        table_->setHorizontalHeaderLabels({QStringLiteral("选用"), QStringLiteral("荷载组"), QStringLiteral("系数")});
        table_->verticalHeader()->setVisible(false);
        table_->verticalHeader()->setDefaultSectionSize(gt::ui::dp(26));
        table_->setSelectionMode(QAbstractItemView::NoSelection);
        table_->setEditTriggers(QAbstractItemView::NoEditTriggers);
        table_->horizontalHeader()->setSectionResizeMode(QHeaderView::Fixed);
        table_->horizontalHeader()->setSectionResizeMode(1, QHeaderView::Stretch);
        table_->setColumnWidth(0, gt::ui::dp(48));
        table_->setColumnWidth(2, gt::ui::dp(90));
        for (int row = 0; row < static_cast<int>(groups.size()); ++row) {
            const auto& group = groups[static_cast<std::size_t>(row)];
            const auto factor = factors.find(group.id);
            auto* use = new QTableWidgetItem();
            use->setFlags(Qt::ItemIsEnabled | Qt::ItemIsUserCheckable);
            use->setCheckState(factor != factors.end() ? Qt::Checked : Qt::Unchecked);
            use->setData(kIdRole, group.id);
            table_->setItem(row, 0, use);
            auto* nameItem = new QTableWidgetItem(loadGroupName(group));
            nameItem->setToolTip(QCoreApplication::translate("CGCS", "荷载组 %1，%2 项荷载").arg(group.id).arg(group.loadCount));
            table_->setItem(row, 1, nameItem);
            auto* spin = new QDoubleSpinBox(table_);
            spin->setRange(-1000.0, 1000.0);
            spin->setDecimals(3);
            spin->setValue(factor != factors.end() ? factor->second : 1.0);
            spin->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
            table_->setCellWidget(row, 2, spin);
        }
        root->addWidget(table_, 1);

        auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, this);
        ok_ = buttons->button(QDialogButtonBox::Ok);
        ok_->setText(QCoreApplication::translate("CGCS", "确定"));
        buttons->button(QDialogButtonBox::Cancel)->setText(QCoreApplication::translate("CGCS", "取消"));
        root->addWidget(buttons);
        connect(buttons, &QDialogButtonBox::accepted, this, &QDialog::accept);
        connect(buttons, &QDialogButtonBox::rejected, this, &QDialog::reject);
        // A case needs a name and at least one load group.
        connect(name_, &QLineEdit::textChanged, this, [this]() { refreshOk(); });
        connect(table_, &QTableWidget::itemChanged, this, [this]() { refreshOk(); });
        refreshOk();
    }

    QString name() const { return name_->text().trimmed(); }

    std::map<int, double> factors() const {
        std::map<int, double> values;
        for (int row = 0; row < table_->rowCount(); ++row) {
            const QTableWidgetItem* use = table_->item(row, 0);
            if (use->checkState() == Qt::Checked) {
                values[use->data(kIdRole).toInt()] = static_cast<QDoubleSpinBox*>(table_->cellWidget(row, 2))->value();
            }
        }
        return values;
    }

private:
    void refreshOk() { ok_->setEnabled(!name().isEmpty() && !factors().empty()); }

    QLineEdit* name_ = nullptr;
    QTableWidget* table_ = nullptr;
    QPushButton* ok_ = nullptr;
};

// A folding section with a vertical body layout.
FoldingSection* createSection(const QString& title, QWidget* parent, QVBoxLayout** bodyLayout) {
    auto* section = new FoldingSection(title, parent);
    auto* layout = new QVBoxLayout(section->body());
    setSectionMargins(layout);
    layout->setSpacing(gt::ui::dp(4));
    *bodyLayout = layout;
    return section;
}

} // namespace

StructuralOptimizationSettingsPanel::StructuralOptimizationSettingsPanel(QWidget* parent)
    : QWidget(parent) {
    buildUi();
}

void StructuralOptimizationSettingsPanel::buildUi() {
    auto* rootLayout = new QVBoxLayout(this);
    rootLayout->setContentsMargins(0, 0, 0, 0);
    rootLayout->setSpacing(gt::ui::dp(6));
    rootLayout->addWidget(buildLoadCaseGroup());
    rootLayout->addWidget(buildVariableGroup());
    rootLayout->addWidget(buildPrestressGroup());
    rootLayout->addWidget(buildObjectiveGroup());
    rootLayout->addStretch(1);

    addVariable();
    addGroup();
    rebuildLoadCaseTable();
    updateObjectiveControls();
}

QWidget* StructuralOptimizationSettingsPanel::buildLoadCaseGroup() {
    QVBoxLayout* layout = nullptr;
    FoldingSection* section = createSection(QStringLiteral("荷载工况"), this, &layout);
    QWidget* box = section->body();
    // The cases in application order; each is edited in its own dialog.
    loadCaseTable_ = createTable(box, {QStringLiteral("#"), QStringLiteral("工况"), QStringLiteral("荷载")});
    QHeaderView* header = loadCaseTable_->horizontalHeader();
    header->setSectionResizeMode(QHeaderView::Fixed);
    header->setSectionResizeMode(2, QHeaderView::Stretch);
    loadCaseTable_->setColumnWidth(0, gt::ui::dp(28));
    loadCaseTable_->setColumnWidth(1, gt::ui::dp(72));
    loadCaseTable_->setTextElideMode(Qt::ElideRight);
    layout->addWidget(loadCaseTable_);

    auto* addButton = new QPushButton(QCoreApplication::translate("CGCS", "添加"), box);
    auto* editButton = new QPushButton(QCoreApplication::translate("CGCS", "编辑"), box);
    auto* removeButton = new QPushButton(QCoreApplication::translate("CGCS", "删除"), box);
    layout->addLayout(buttonRow({addButton, editButton, removeButton}));
    connect(addButton, &QPushButton::clicked, this, &StructuralOptimizationSettingsPanel::addLoadCase);
    connect(editButton, &QPushButton::clicked, this, [this]() { editLoadCase(selectedLoadCaseIndex()); });
    connect(removeButton, &QPushButton::clicked, this, &StructuralOptimizationSettingsPanel::removeSelectedLoadCase);
    connect(loadCaseTable_, &QTableWidget::cellDoubleClicked, this, [this](int row, int) { editLoadCase(row); });
    return section;
}

QWidget* StructuralOptimizationSettingsPanel::buildVariableGroup() {
    QVBoxLayout* layout = nullptr;
    FoldingSection* section = createSection(QStringLiteral("形状变量"), this, &layout);
    QWidget* box = section->body();
    variableTable_ = createTable(box,
                                 {QStringLiteral("#"),
                                  QStringLiteral("节点"),
                                  QStringLiteral("方向"),
                                  QStringLiteral("下限 m"),
                                  QStringLiteral("上限 m")});
    QHeaderView* header = variableTable_->horizontalHeader();
    header->setSectionResizeMode(QHeaderView::Fixed);
    header->setSectionResizeMode(1, QHeaderView::Stretch);
    variableTable_->setColumnWidth(0, gt::ui::dp(28));
    variableTable_->setColumnWidth(2, gt::ui::dp(48));
    variableTable_->setColumnWidth(3, gt::ui::dp(70));
    variableTable_->setColumnWidth(4, gt::ui::dp(70));
    layout->addWidget(variableTable_);

    auto* addButton = new QPushButton(QCoreApplication::translate("CGCS", "新建"), box);
    variablePickButton_ = createPickButton(box);
    auto* clearButton = new QPushButton(QCoreApplication::translate("CGCS", "清空"), box);
    auto* removeButton = new QPushButton(QCoreApplication::translate("CGCS", "删除"), box);
    layout->addLayout(buttonRow({addButton, variablePickButton_, clearButton, removeButton}));
    connect(addButton, &QPushButton::clicked, this, &StructuralOptimizationSettingsPanel::addVariable);
    connect(variablePickButton_, &QPushButton::clicked, this, [this](bool checked) {
        if (checked) {
            emit pickVariableNodesRequested(activeVariableId());
        } else {
            emit stopPickRequested();
        }
    });
    connect(clearButton, &QPushButton::clicked, this, &StructuralOptimizationSettingsPanel::clearSelectedVariable);
    connect(removeButton, &QPushButton::clicked, this, &StructuralOptimizationSettingsPanel::removeSelectedVariable);
    return section;
}

QWidget* StructuralOptimizationSettingsPanel::buildPrestressGroup() {
    QVBoxLayout* layout = nullptr;
    FoldingSection* section = createSection(QStringLiteral("预应力分组"), this, &layout);
    QWidget* box = section->body();
    groupTable_ = createTable(box,
                              {QStringLiteral("#"),
                               QStringLiteral("单元"),
                               QStringLiteral("初始 kN"),
                               QStringLiteral("下限 kN"),
                               QStringLiteral("上限 kN")});
    QHeaderView* header = groupTable_->horizontalHeader();
    header->setSectionResizeMode(QHeaderView::Fixed);
    header->setSectionResizeMode(1, QHeaderView::Stretch);
    groupTable_->setColumnWidth(0, gt::ui::dp(28));
    groupTable_->setColumnWidth(2, gt::ui::dp(70));
    groupTable_->setColumnWidth(3, gt::ui::dp(70));
    groupTable_->setColumnWidth(4, gt::ui::dp(70));
    groupTable_->setContextMenuPolicy(Qt::CustomContextMenu);
    connect(groupTable_, &QWidget::customContextMenuRequested, this, [this](const QPoint& position) {
        const QTableWidgetItem* item = groupTable_->item(groupTable_->rowAt(position.y()), 0);
        if (item == nullptr) {
            return;
        }
        const int groupId = item->data(kIdRole).toInt();
        const auto it = groups_.find(groupId);
        if (it == groups_.end() || it->second.elementIds.empty()) {
            return;
        }
        QMenu menu(groupTable_);
        QAction* useCurrent = menu.addAction(QCoreApplication::translate("CGCS", "采用当前预应力"));
        if (menu.exec(groupTable_->viewport()->mapToGlobal(position)) == useCurrent) {
            useCurrentPrestress(groupId);
        }
    });
    layout->addWidget(groupTable_);

    auto* addButton = new QPushButton(QCoreApplication::translate("CGCS", "新建"), box);
    groupPickButton_ = createPickButton(box);
    auto* clearButton = new QPushButton(QCoreApplication::translate("CGCS", "清空"), box);
    auto* removeButton = new QPushButton(QCoreApplication::translate("CGCS", "删除"), box);
    layout->addLayout(buttonRow({addButton, groupPickButton_, clearButton, removeButton}));
    connect(addButton, &QPushButton::clicked, this, &StructuralOptimizationSettingsPanel::addGroup);
    connect(groupPickButton_, &QPushButton::clicked, this, [this](bool checked) {
        if (checked) {
            emit pickGroupElementsRequested(activeGroupId());
        } else {
            emit stopPickRequested();
        }
    });
    connect(clearButton, &QPushButton::clicked, this, &StructuralOptimizationSettingsPanel::clearSelectedGroup);
    connect(removeButton, &QPushButton::clicked, this, &StructuralOptimizationSettingsPanel::removeSelectedGroup);
    return section;
}

QWidget* StructuralOptimizationSettingsPanel::buildObjectiveGroup() {
    auto* section = new FoldingSection(QStringLiteral("优化目标"), this);
    QWidget* box = section->body();
    auto* grid = new QGridLayout(box);
    setSectionMargins(grid);
    grid->setHorizontalSpacing(gt::ui::dp(6));
    grid->setVerticalSpacing(gt::ui::dp(4));
    gt::ui::addObjectiveHeader(grid, 0, box);

    const auto specs = gt::ui::unifiedObjectiveRowSpecs(QStringLiteral("从设计坐标（找形前）量起"),
                                                        QStringLiteral("均匀性单元（未拾取时为全部索单元）"));
    for (int row = 0; row < ObjectiveRowCount; ++row) {
        gt::ui::ObjectiveRow& controls = objectives_[static_cast<std::size_t>(row)];
        controls = gt::ui::addObjectiveRow(grid, row + 1, specs[static_cast<std::size_t>(row)], box);
        connect(controls.use, &QCheckBox::toggled, this, &StructuralOptimizationSettingsPanel::updateObjectiveControls);
        connect(controls.hasLimit, &QCheckBox::toggled, this, &StructuralOptimizationSettingsPanel::updateObjectiveControls);
    }
    objectives_[DisplacementNormRow].use->setChecked(true);

    int row = ObjectiveRowCount + 1;
    grid->addWidget(new QLabel(QCoreApplication::translate("CGCS", "均匀性单元"), box), row, 0);
    auto* uniformityRow = new QHBoxLayout();
    uniformityRow->setSpacing(gt::ui::dp(4));
    uniformitySummaryLabel_ = new QLabel(box);
    pickUniformityButton_ = createPickButton(box);
    clearUniformityButton_ = new QPushButton(QCoreApplication::translate("CGCS", "清空"), box);
    allowNarrow(pickUniformityButton_);
    allowNarrow(clearUniformityButton_);
    uniformityRow->addWidget(uniformitySummaryLabel_, 1);
    uniformityRow->addWidget(pickUniformityButton_);
    uniformityRow->addWidget(clearUniformityButton_);
    grid->addLayout(uniformityRow, row, 1, 1, 3);
    ++row;
    keepCableTensionCheck_ = new QCheckBox(QCoreApplication::translate("CGCS", "索单元保持受拉"), box);
    keepCableTensionCheck_->setToolTip(QCoreApplication::translate("CGCS", "任一荷载工况下索单元受压即视为超限"));
    grid->addWidget(keepCableTensionCheck_, row, 0, 1, 2);
    auto* iterationRow = new QHBoxLayout();
    iterationRow->setSpacing(gt::ui::dp(4));
    iterationRow->addStretch(1);
    iterationRow->addWidget(new QLabel(QCoreApplication::translate("CGCS", "最大迭代"), box));
    maxIterationsSpin_ = new QSpinBox(box);
    maxIterationsSpin_->setRange(1, 100);
    maxIterationsSpin_->setValue(20);
    maxIterationsSpin_->setSuffix(QCoreApplication::translate("CGCS", " 轮"));
    maxIterationsSpin_->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
    maxIterationsSpin_->setMinimumWidth(gt::ui::dp(76));
    iterationRow->addWidget(maxIterationsSpin_);
    grid->addLayout(iterationRow, row, 2, 1, 2);
    grid->setColumnStretch(1, 1);
    grid->setColumnStretch(3, 1);

    connect(pickUniformityButton_, &QPushButton::clicked, this, [this](bool checked) {
        if (checked) {
            emit pickUniformityElementsRequested();
        } else {
            emit stopPickRequested();
        }
    });
    connect(clearUniformityButton_, &QPushButton::clicked, this, [this]() {
        uniformityElementIds_.clear();
        refreshUniformitySummary();
        emit selectionsChanged();
    });
    refreshUniformitySummary();
    return section;
}

void StructuralOptimizationSettingsPanel::setPickTarget(PickTarget target) {
    variablePickButton_->setChecked(target == PickTarget::VariableNodes);
    groupPickButton_->setChecked(target == PickTarget::GroupElements);
    pickUniformityButton_->setChecked(target == PickTarget::UniformityElements);
}

void StructuralOptimizationSettingsPanel::setOptions(const gt::analysis::StructuralOptimizationService::Options& options) {
    variables_.clear();
    groups_.clear();
    nextVariableId_ = 1;
    nextGroupId_ = 1;
    for (const Service::ShapeVariable& variable : options.shapeVariables) {
        VariableDraft draft;
        draft.lowerBound = variable.lowerBound;
        draft.upperBound = variable.upperBound;
        // The panel builds one axis per variable; the first term's direction tells which.
        if (!variable.terms.empty()) {
            const gt::math::Vector3 direction = variable.terms.front().direction.cwiseAbs();
            direction.maxCoeff(&draft.axis);
        }
        for (const Service::VariableTerm& term : variable.terms) {
            if (term.nodeId > 0) {
                draft.bodyIds.push_back(term.nodeId);
            } else {
                draft.subnodeIds.push_back(term.subnodeId);
            }
        }
        variables_.emplace(nextVariableId_++, std::move(draft));
    }
    for (const Service::PrestressGroup& group : options.prestressGroups) {
        GroupDraft draft;
        draft.elementIds = group.lineElementIds;
        draft.startEdited = std::isfinite(group.initialPrestress);
        draft.startKn = draft.startEdited ? group.initialPrestress / 1000.0 : 0.0;
        draft.boundsEdited = std::isfinite(group.lowerBound) && std::isfinite(group.upperBound);
        draft.lowerKn = draft.boundsEdited ? group.lowerBound / 1000.0 : 0.0;
        draft.upperKn = draft.boundsEdited ? group.upperBound / 1000.0 : 0.0;
        groups_.emplace(nextGroupId_++, std::move(draft));
    }
    if (variables_.empty()) {
        addVariable();
    } else {
        rebuildVariableTable();
    }
    if (groups_.empty()) {
        addGroup();
    } else {
        rebuildGroupTable();
    }
    if (!options.loadCases.empty()) {
        loadCases_.clear();
        for (const LoadCase& loadCase : options.loadCases) {
            LoadCaseDraft draft;
            draft.name = loadCase.name;
            for (const LoadFactor& factor : loadCase.loadFactors) {
                draft.factors[factor.loadGroupId] = factor.factor;
            }
            loadCases_.push_back(std::move(draft));
        }
        rebuildLoadCaseTable();
    }
    const std::array<const Service::ObjectiveConfig*, ObjectiveRowCount> configs = {
        &options.displacementNorm, &options.maxDisplacement, &options.forceUniformity};
    for (int row = 0; row < ObjectiveRowCount; ++row) {
        const gt::ui::ObjectiveRow& controls = objectives_[static_cast<std::size_t>(row)];
        const Service::ObjectiveConfig& config = *configs[static_cast<std::size_t>(row)];
        controls.use->setChecked(config.weight > 0.0);
        if (config.weight > 0.0) {
            controls.weight->setValue(config.weight);
        }
        controls.hasLimit->setChecked(config.hasLimit);
        if (config.hasLimit) {
            controls.limit->setValue(config.limit / controls.limitScale);
        }
    }
    uniformityElementIds_ = options.lineElementIdsForUniformity;
    refreshUniformitySummary();
    keepCableTensionCheck_->setChecked(options.keepCableTension);
    maxIterationsSpin_->setValue(options.maxIterations);
    updateObjectiveControls();
}

void StructuralOptimizationSettingsPanel::setLoadGroupOptions(const std::vector<LoadGroupOption>& groups) {
    loadGroups_ = groups;
    loadCases_.clear();
    if (!loadGroups_.empty()) {
        LoadCaseDraft draft;
        draft.name = QStringLiteral("工况1");
        for (const LoadGroupOption& group : loadGroups_) {
            draft.factors[group.id] = 1.0;
        }
        loadCases_.push_back(std::move(draft));
    }
    rebuildLoadCaseTable();
}

void StructuralOptimizationSettingsPanel::setLineElementOptions(const std::vector<LineElementOption>& elements) {
    lineElements_ = elements;
    rebuildGroupTable();
}

void StructuralOptimizationSettingsPanel::setModelSize(double size) {
    modelSize_ = std::isfinite(size) && size > 0.0 ? size : 0.0;
    // Variables nobody has picked into yet take the new defaults.
    const double bound = niceValue(0.05 * modelSize_);
    if (!(bound > 0.0)) {
        return;
    }
    for (auto& [variableId, draft] : variables_) {
        Q_UNUSED(variableId);
        if (draft.subnodeIds.empty() && draft.bodyIds.empty()) {
            draft.lowerBound = -bound;
            draft.upperBound = bound;
        }
    }
    rebuildVariableTable();
}

int StructuralOptimizationSettingsPanel::addPickedSubnodesToActiveVariable(const QVector<int>& subnodeIds,
                                                                          const QVector<int>& bodyIds) {
    const int variableId = activeVariableId();
    const auto activeIt = variables_.find(variableId);
    if (activeIt == variables_.end()) {
        return 0;
    }
    // Adds `ids` to the active variable's list and takes them off the other
    // variables' lists for the same axis.
    auto addTo = [this, variableId, axis = activeIt->second.axis](std::vector<int> VariableDraft::*list,
                                                                  const QVector<int>& ids) {
        std::vector<int>& activeIds = variables_.at(variableId).*list;
        std::unordered_set<int> present(activeIds.begin(), activeIds.end());
        std::unordered_set<int> addedIds;
        for (int id : ids) {
            if (id > 0 && present.insert(id).second) {
                activeIds.push_back(id);
                addedIds.insert(id);
            }
        }
        for (auto& [otherId, other] : variables_) {
            if (otherId != variableId && other.axis == axis) {
                std::vector<int>& otherIds = other.*list;
                otherIds.erase(std::remove_if(otherIds.begin(),
                                              otherIds.end(),
                                              [&addedIds](int id) { return addedIds.count(id) > 0; }),
                               otherIds.end());
            }
        }
        return static_cast<int>(addedIds.size());
    };
    const int added = addTo(&VariableDraft::subnodeIds, subnodeIds) + addTo(&VariableDraft::bodyIds, bodyIds);
    if (added > 0) {
        rebuildVariableTable();
    }
    return added;
}

int StructuralOptimizationSettingsPanel::addPickedElementsToActiveGroup(const QVector<int>& elementIds) {
    const int groupId = activeGroupId();
    const auto activeIt = groups_.find(groupId);
    if (activeIt == groups_.end()) {
        return 0;
    }
    std::unordered_set<int> type1Ids;
    for (const LineElementOption& option : lineElements_) {
        if (option.type1) {
            type1Ids.insert(option.id);
        }
    }
    std::vector<int>& activeIds = activeIt->second.elementIds;
    std::unordered_set<int> present(activeIds.begin(), activeIds.end());
    std::unordered_set<int> addedIds;
    for (int elementId : elementIds) {
        if (type1Ids.count(elementId) > 0 && present.insert(elementId).second) {
            activeIds.push_back(elementId);
            addedIds.insert(elementId);
        }
    }
    if (addedIds.empty()) {
        return 0;
    }
    for (auto& [otherId, other] : groups_) {
        if (otherId != groupId) {
            other.elementIds.erase(std::remove_if(other.elementIds.begin(),
                                                  other.elementIds.end(),
                                                  [&addedIds](int id) { return addedIds.count(id) > 0; }),
                                   other.elementIds.end());
        }
    }
    rebuildGroupTable();
    return static_cast<int>(addedIds.size());
}

int StructuralOptimizationSettingsPanel::addPickedUniformityElements(const QVector<int>& elementIds) {
    std::unordered_set<int> present(uniformityElementIds_.begin(), uniformityElementIds_.end());
    int added = 0;
    for (int elementId : elementIds) {
        if (elementId > 0 && present.insert(elementId).second) {
            uniformityElementIds_.push_back(elementId);
            ++added;
        }
    }
    if (added > 0) {
        refreshUniformitySummary();
    }
    return added;
}

QVector<int> StructuralOptimizationSettingsPanel::previewSubnodeIds() const {
    QVector<int> ids;
    std::unordered_set<int> seen;
    for (const auto& [variableId, draft] : variables_) {
        Q_UNUSED(variableId);
        for (int id : draft.subnodeIds) {
            if (seen.insert(id).second) {
                ids.push_back(id);
            }
        }
    }
    return ids;
}

QVector<int> StructuralOptimizationSettingsPanel::previewBodyIds() const {
    QVector<int> ids;
    std::unordered_set<int> seen;
    for (const auto& [variableId, draft] : variables_) {
        Q_UNUSED(variableId);
        for (int id : draft.bodyIds) {
            if (seen.insert(id).second) {
                ids.push_back(id);
            }
        }
    }
    return ids;
}

QVector<int> StructuralOptimizationSettingsPanel::previewLineElementIds() const {
    QVector<int> ids;
    std::unordered_set<int> seen;
    for (const auto& [groupId, draft] : groups_) {
        Q_UNUSED(groupId);
        for (int id : draft.elementIds) {
            if (seen.insert(id).second) {
                ids.push_back(id);
            }
        }
    }
    // The uniformity set takes part only while that objective is used; none picked means every cable.
    if (objectives_[UniformityRow].active()) {
        if (!uniformityElementIds_.empty()) {
            for (int id : uniformityElementIds_) {
                if (seen.insert(id).second) {
                    ids.push_back(id);
                }
            }
        } else {
            for (const LineElementOption& option : lineElements_) {
                if (gt::model::isCableRole(option.role) && seen.insert(option.id).second) {
                    ids.push_back(option.id);
                }
            }
        }
    }
    return ids;
}

gt::analysis::StructuralOptimizationService::Options StructuralOptimizationSettingsPanel::options() const {
    Service::Options value;
    value.name = QStringLiteral("工程结构优化");
    for (const auto& [variableId, draft] : variables_) {
        if (draft.subnodeIds.empty() && draft.bodyIds.empty()) {
            continue;
        }
        Service::ShapeVariable variable;
        variable.name = QStringLiteral("变量%1(%2)").arg(variableId).arg(QLatin1String(kAxisNames[draft.axis]));
        variable.lowerBound = draft.lowerBound;
        variable.upperBound = draft.upperBound;
        gt::math::Vector3 direction = gt::math::Vector3::Zero();
        direction(draft.axis) = 1.0;
        for (int subnodeId : draft.subnodeIds) {
            variable.terms.push_back({subnodeId, direction, 1.0});
        }
        for (int bodyId : draft.bodyIds) {
            variable.terms.push_back({0, direction, 1.0, bodyId});
        }
        value.shapeVariables.push_back(std::move(variable));
    }
    for (const auto& [groupId, draft] : groups_) {
        if (draft.elementIds.empty()) {
            continue;
        }
        Service::PrestressGroup group;
        group.name = QStringLiteral("预应力分组 %1").arg(groupId);
        group.lineElementIds = draft.elementIds;
        group.initialPrestress = draft.startKn * 1000.0;
        group.lowerBound = draft.lowerKn * 1000.0;
        group.upperBound = draft.upperKn * 1000.0;
        value.prestressGroups.push_back(std::move(group));
    }
    value.loadCases = selectedLoadCases();
    value.displacementNorm = objectives_[DisplacementNormRow].config<Service::ObjectiveConfig>();
    value.maxDisplacement = objectives_[MaxDisplacementRow].config<Service::ObjectiveConfig>();
    value.forceUniformity = objectives_[UniformityRow].config<Service::ObjectiveConfig>();
    if (objectives_[UniformityRow].active()) {
        value.lineElementIdsForUniformity = uniformityElementIds_;
    }
    value.keepCableTension = keepCableTensionCheck_->isChecked();
    value.maxIterations = maxIterationsSpin_->value();
    value.useSparseSensitivitySolve = true;
    // Solver settings come from the design equilibrium task (MainWindow).
    return value;
}

void StructuralOptimizationSettingsPanel::updateObjectiveControls() {
    for (const gt::ui::ObjectiveRow& controls : objectives_) {
        controls.updateEnabled();
    }
    const bool uniformity = objectives_[UniformityRow].active();
    for (QWidget* widget : {static_cast<QWidget*>(uniformitySummaryLabel_),
                            static_cast<QWidget*>(pickUniformityButton_),
                            static_cast<QWidget*>(clearUniformityButton_)}) {
        if (widget != nullptr) {
            widget->setEnabled(uniformity);
        }
    }
    // The uniformity elements join or leave the members the view emphasises.
    emit selectionsChanged();
}

void StructuralOptimizationSettingsPanel::refreshUniformitySummary() {
    if (uniformitySummaryLabel_ == nullptr) {
        return;
    }
    uniformitySummaryLabel_->setText(uniformityElementIds_.empty()
                                         ? QCoreApplication::translate("CGCS", "全部索单元")
                                         : QCoreApplication::translate("CGCS", "%1 根").arg(static_cast<int>(uniformityElementIds_.size())));
    uniformitySummaryLabel_->setToolTip(idList(uniformityElementIds_));
}

void StructuralOptimizationSettingsPanel::addLoadCase() {
    LoadCaseDraft draft;
    for (int number = static_cast<int>(loadCases_.size()) + 1;; ++number) {
        const QString name = QCoreApplication::translate("CGCS", "工况%1").arg(number);
        if (std::none_of(loadCases_.begin(), loadCases_.end(), [&](const LoadCaseDraft& other) { return other.name == name; })) {
            draft.name = name;
            break;
        }
    }
    // Like a construction stage, a new case starts from the loads of the case before it.
    if (!loadCases_.empty()) {
        draft.factors = loadCases_.back().factors;
    }
    if (!runLoadCaseDialog(QStringLiteral("添加工况"), &draft)) {
        return;
    }
    loadCases_.push_back(std::move(draft));
    rebuildLoadCaseTable();
    loadCaseTable_->selectRow(static_cast<int>(loadCases_.size()) - 1);
}

void StructuralOptimizationSettingsPanel::editLoadCase(int index) {
    if (index < 0 || index >= static_cast<int>(loadCases_.size())) {
        return;
    }
    LoadCaseDraft draft = loadCases_[static_cast<std::size_t>(index)];
    if (!runLoadCaseDialog(QCoreApplication::translate("CGCS", "编辑工况 · %1").arg(draft.name), &draft)) {
        return;
    }
    loadCases_[static_cast<std::size_t>(index)] = std::move(draft);
    rebuildLoadCaseTable();
    loadCaseTable_->selectRow(index);
}

bool StructuralOptimizationSettingsPanel::runLoadCaseDialog(const QString& title, LoadCaseDraft* draft) {
    LoadCaseDialog dialog(title, draft->name, loadGroups_, draft->factors, this);
    if (dialog.exec() != QDialog::Accepted) {
        return false;
    }
    draft->name = dialog.name();
    draft->factors = dialog.factors();
    return true;
}

void StructuralOptimizationSettingsPanel::removeSelectedLoadCase() {
    const int index = selectedLoadCaseIndex();
    if (index < 0) {
        return;
    }
    loadCases_.erase(loadCases_.begin() + index);
    rebuildLoadCaseTable();
    if (!loadCases_.empty()) {
        loadCaseTable_->selectRow(std::min(index, static_cast<int>(loadCases_.size()) - 1));
    }
}

int StructuralOptimizationSettingsPanel::selectedLoadCaseIndex() const {
    const QList<QTableWidgetItem*> selected = loadCaseTable_->selectedItems();
    return selected.isEmpty() ? -1 : selected.front()->row();
}

// "自重 ×1、apex ×2" in load-group order.
QString StructuralOptimizationSettingsPanel::loadCaseSummary(const LoadCaseDraft& draft, const QString& separator) const {
    QStringList parts;
    for (const LoadGroupOption& group : loadGroups_) {
        const auto factor = draft.factors.find(group.id);
        if (factor != draft.factors.end() && std::abs(factor->second) > 1.0e-12) {
            parts.push_back(QStringLiteral("%1 ×%2").arg(loadGroupName(group)).arg(factor->second, 0, 'g', 4));
        }
    }
    return parts.isEmpty() ? QStringLiteral("无荷载") : parts.join(separator);
}

void StructuralOptimizationSettingsPanel::rebuildLoadCaseTable() {
    if (loadCaseTable_ == nullptr) {
        return;
    }
    const int previous = selectedLoadCaseIndex();
    loadCaseTable_->setRowCount(static_cast<int>(loadCases_.size()));
    for (int row = 0; row < static_cast<int>(loadCases_.size()); ++row) {
        const LoadCaseDraft& draft = loadCases_[static_cast<std::size_t>(row)];
        auto* indexItem = new QTableWidgetItem(QString::number(row + 1));
        indexItem->setTextAlignment(Qt::AlignCenter);
        loadCaseTable_->setItem(row, 0, indexItem);
        loadCaseTable_->setItem(row, 1, new QTableWidgetItem(draft.name));
        auto* loadsItem = new QTableWidgetItem(loadCaseSummary(draft, QStringLiteral("、")));
        loadsItem->setToolTip(loadCaseSummary(draft, QStringLiteral("\n")));
        loadCaseTable_->setItem(row, 2, loadsItem);
    }
    if (previous >= 0 && previous < loadCaseTable_->rowCount()) {
        loadCaseTable_->selectRow(previous);
    }
    fitTableHeight(loadCaseTable_, 2, 6);
}

int StructuralOptimizationSettingsPanel::selectedId(const QTableWidget* table, int role, const std::vector<int>& ids) {
    if (table->currentRow() >= 0) {
        const QTableWidgetItem* item = table->item(table->currentRow(), 0);
        if (item != nullptr) {
            const int id = item->data(role).toInt();
            if (std::find(ids.begin(), ids.end(), id) != ids.end()) {
                return id;
            }
        }
    }
    return ids.empty() ? 0 : ids.front();
}

void StructuralOptimizationSettingsPanel::selectRowWithId(QTableWidget* table, int role, int id) {
    for (int row = 0; row < table->rowCount(); ++row) {
        const QTableWidgetItem* item = table->item(row, 0);
        if (item != nullptr && item->data(role).toInt() == id) {
            table->selectRow(row);
            return;
        }
    }
    if (table->rowCount() > 0) {
        table->selectRow(0);
    }
}

int StructuralOptimizationSettingsPanel::activeVariableId() const {
    std::vector<int> ids;
    for (const auto& [variableId, draft] : variables_) {
        Q_UNUSED(draft);
        ids.push_back(variableId);
    }
    return selectedId(variableTable_, kIdRole, ids);
}

int StructuralOptimizationSettingsPanel::activeGroupId() const {
    std::vector<int> ids;
    for (const auto& [groupId, draft] : groups_) {
        Q_UNUSED(draft);
        ids.push_back(groupId);
    }
    return selectedId(groupTable_, kIdRole, ids);
}

void StructuralOptimizationSettingsPanel::rebuildVariableTable() {
    const int previousVariableId = activeVariableId();
    hideCellWidgets(variableTable_);
    variableTable_->setRowCount(static_cast<int>(variables_.size()));
    int row = 0;
    for (const auto& [variableId, draft] : variables_) {
        auto* idItem = new QTableWidgetItem(QString::number(variableId));
        idItem->setData(kIdRole, variableId);
        idItem->setTextAlignment(Qt::AlignCenter);
        variableTable_->setItem(row, 0, idItem);
        // Single nodes and rigid bodies (moved as a whole) are counted apart.
        QStringList counts;
        QStringList tips;
        if (!draft.subnodeIds.empty()) {
            counts.push_back(QCoreApplication::translate("CGCS", "%1 个").arg(static_cast<int>(draft.subnodeIds.size())));
            tips.push_back(QCoreApplication::translate("CGCS", "节点 %1").arg(idList(draft.subnodeIds)));
        }
        if (!draft.bodyIds.empty()) {
            counts.push_back(QCoreApplication::translate("CGCS", "%1 刚体").arg(static_cast<int>(draft.bodyIds.size())));
            tips.push_back(QCoreApplication::translate("CGCS", "刚体 %1").arg(idList(draft.bodyIds)));
        }
        auto* nodesItem = new QTableWidgetItem(counts.isEmpty() ? QCoreApplication::translate("CGCS", "未拾取") : counts.join(QStringLiteral(" + ")));
        nodesItem->setToolTip(tips.join(QLatin1Char('\n')));
        variableTable_->setItem(row, 1, nodesItem);

        auto* axisCombo = new QComboBox(variableTable_);
        axisCombo->setFrame(false);
        for (const char* axisName : kAxisNames) {
            axisCombo->addItem(QLatin1String(axisName));
        }
        axisCombo->setCurrentIndex(draft.axis);
        connect(axisCombo, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this, variableId](int index) {
            const auto it = variables_.find(variableId);
            if (it != variables_.end() && index >= 0 && index < 3) {
                it->second.axis = index;
            }
        });
        setRowCellWidget(variableTable_, row, 2, axisCombo);

        auto* lowerSpin = createCellSpin(variableTable_, -1.0e4, 0.0, 4, draft.lowerBound);
        auto* upperSpin = createCellSpin(variableTable_, 0.0, 1.0e4, 4, draft.upperBound);
        connect(lowerSpin, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, [this, variableId](double value) {
            const auto it = variables_.find(variableId);
            if (it != variables_.end()) {
                it->second.lowerBound = value;
            }
        });
        connect(upperSpin, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, [this, variableId](double value) {
            const auto it = variables_.find(variableId);
            if (it != variables_.end()) {
                it->second.upperBound = value;
            }
        });
        setRowCellWidget(variableTable_, row, 3, lowerSpin);
        setRowCellWidget(variableTable_, row, 4, upperSpin);
        ++row;
    }
    selectRowWithId(variableTable_, kIdRole, previousVariableId);
    fitTableHeight(variableTable_, 2, 6);
}

void StructuralOptimizationSettingsPanel::addVariable() {
    while (variables_.find(nextVariableId_) != variables_.end()) {
        ++nextVariableId_;
    }
    const int variableId = nextVariableId_++;
    VariableDraft draft;
    const double bound = niceValue(0.05 * modelSize_);
    if (bound > 0.0) {
        draft.lowerBound = -bound;
        draft.upperBound = bound;
    }
    // A new variable keeps the direction of the selected one.
    const auto current = variables_.find(activeVariableId());
    if (current != variables_.end()) {
        draft.axis = current->second.axis;
    }
    variables_.emplace(variableId, std::move(draft));
    rebuildVariableTable();
    selectRowWithId(variableTable_, kIdRole, variableId);
}

void StructuralOptimizationSettingsPanel::removeSelectedVariable() {
    if (variables_.size() <= 1) {
        clearSelectedVariable();
        return;
    }
    variables_.erase(activeVariableId());
    rebuildVariableTable();
    emit selectionsChanged();
}

void StructuralOptimizationSettingsPanel::clearSelectedVariable() {
    const auto it = variables_.find(activeVariableId());
    if (it != variables_.end()) {
        it->second.subnodeIds.clear();
        it->second.bodyIds.clear();
    }
    rebuildVariableTable();
    emit selectionsChanged();
}

StructuralOptimizationSettingsPanel::PrestressSummary
StructuralOptimizationSettingsPanel::currentPrestress(const std::vector<int>& elementIds) const {
    PrestressSummary summary;
    int count = 0;
    for (int id : elementIds) {
        const auto option = std::find_if(lineElements_.begin(), lineElements_.end(), [id](const LineElementOption& item) {
            return item.id == id;
        });
        if (option == lineElements_.end()) {
            continue;
        }
        const double valueKn = option->prestress / 1000.0;
        summary.minKn = count == 0 ? valueKn : std::min(summary.minKn, valueKn);
        summary.maxKn = count == 0 ? valueKn : std::max(summary.maxKn, valueKn);
        summary.meanKn += valueKn;
        summary.meanStiffness += option->stiffness;
        ++count;
    }
    if (count > 0) {
        summary.meanKn /= static_cast<double>(count);
        summary.meanStiffness /= static_cast<double>(count);
    }
    return summary;
}

void StructuralOptimizationSettingsPanel::refreshGroupDefaults() {
    double meanAbsKn = 0.0;
    int count = 0;
    for (auto& [groupId, draft] : groups_) {
        Q_UNUSED(groupId);
        if (draft.elementIds.empty()) {
            continue;
        }
        if (!draft.startEdited) {
            draft.startKn = currentPrestress(draft.elementIds).meanKn;
            if (draft.startSpin != nullptr) {
                const QSignalBlocker blocker(draft.startSpin);
                draft.startSpin->setValue(draft.startKn);
            }
        }
        meanAbsKn += std::abs(draft.startKn);
        ++count;
    }
    meanAbsKn = count > 0 ? meanAbsKn / count : 0.0;
    for (auto& [groupId, draft] : groups_) {
        Q_UNUSED(groupId);
        if (draft.elementIds.empty() || draft.boundsEdited) {
            continue;
        }
        const auto bounds = Service::defaultPrestressBounds(draft.startKn * 1000.0,
                                                            meanAbsKn * 1000.0,
                                                            currentPrestress(draft.elementIds).meanStiffness);
        draft.lowerKn = bounds.first / 1000.0;
        draft.upperKn = bounds.second / 1000.0;
        for (const auto& [spin, value] : {std::make_pair(draft.lowerSpin, draft.lowerKn),
                                          std::make_pair(draft.upperSpin, draft.upperKn)}) {
            if (spin != nullptr) {
                const QSignalBlocker blocker(spin);
                spin->setValue(value);
            }
        }
    }
}

void StructuralOptimizationSettingsPanel::useCurrentPrestress(int groupId) {
    const auto it = groups_.find(groupId);
    if (it != groups_.end()) {
        it->second.startEdited = false;
        refreshGroupDefaults();
    }
}

void StructuralOptimizationSettingsPanel::rebuildGroupTable() {
    const int previousGroupId = activeGroupId();
    hideCellWidgets(groupTable_);
    for (auto& [groupId, draft] : groups_) {
        Q_UNUSED(groupId);
        draft.startSpin = nullptr;
        draft.lowerSpin = nullptr;
        draft.upperSpin = nullptr;
    }
    refreshGroupDefaults();
    groupTable_->setRowCount(static_cast<int>(groups_.size()));
    int row = 0;
    for (auto& [groupId, draft] : groups_) {
        auto* idItem = new QTableWidgetItem(QString::number(groupId));
        idItem->setData(kIdRole, groupId);
        idItem->setTextAlignment(Qt::AlignCenter);
        groupTable_->setItem(row, 0, idItem);

        const bool members = !draft.elementIds.empty();
        const PrestressSummary current = currentPrestress(draft.elementIds);
        const bool uniform = std::abs(current.maxKn - current.minKn) <= 1.0e-6 * std::max(1.0, std::abs(current.maxKn));
        const QString currentText =
            uniform ? QStringLiteral("%1 kN").arg(current.meanKn, 0, 'g', 5)
                    : QStringLiteral("%1 ~ %2 kN").arg(current.minKn, 0, 'g', 4).arg(current.maxKn, 0, 'g', 4);
        auto* membersItem = new QTableWidgetItem(members ? QCoreApplication::translate("CGCS", "%1 根").arg(static_cast<int>(draft.elementIds.size()))
                                                         : QCoreApplication::translate("CGCS", "未拾取"));
        if (members) {
            membersItem->setToolTip(QCoreApplication::translate("CGCS", "单元 %1\n当前预应力 %2").arg(idList(draft.elementIds), currentText));
        }
        groupTable_->setItem(row, 1, membersItem);

        auto* startSpin = createCellSpin(groupTable_, -1.0e7, 1.0e7, 3, draft.startKn);
        startSpin->setEnabled(members);
        if (members) {
            startSpin->setToolTip(QCoreApplication::translate("CGCS", "当前 %1").arg(currentText));
        }
        connect(startSpin, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, [this, groupId](double value) {
            GroupDraft& group = groups_[groupId];
            group.startKn = value;
            group.startEdited = true;
            refreshGroupDefaults();
        });
        setRowCellWidget(groupTable_, row, 2, startSpin);

        auto* lowerSpin = createCellSpin(groupTable_, -1.0e7, 1.0e7, 3, draft.lowerKn);
        auto* upperSpin = createCellSpin(groupTable_, -1.0e7, 1.0e7, 3, draft.upperKn);
        for (QDoubleSpinBox* spin : {lowerSpin, upperSpin}) {
            spin->setEnabled(members);
        }
        connect(lowerSpin, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, [this, groupId](double value) {
            groups_[groupId].lowerKn = value;
            groups_[groupId].boundsEdited = true;
        });
        connect(upperSpin, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, [this, groupId](double value) {
            groups_[groupId].upperKn = value;
            groups_[groupId].boundsEdited = true;
        });
        setRowCellWidget(groupTable_, row, 3, lowerSpin);
        setRowCellWidget(groupTable_, row, 4, upperSpin);
        draft.startSpin = startSpin;
        draft.lowerSpin = lowerSpin;
        draft.upperSpin = upperSpin;
        ++row;
    }
    selectRowWithId(groupTable_, kIdRole, previousGroupId);
    fitTableHeight(groupTable_, 2, 6);
}

void StructuralOptimizationSettingsPanel::addGroup() {
    while (groups_.find(nextGroupId_) != groups_.end()) {
        ++nextGroupId_;
    }
    const int groupId = nextGroupId_++;
    groups_.emplace(groupId, GroupDraft{});
    rebuildGroupTable();
    selectRowWithId(groupTable_, kIdRole, groupId);
}

void StructuralOptimizationSettingsPanel::removeSelectedGroup() {
    if (groups_.size() <= 1) {
        clearSelectedGroup();
        return;
    }
    groups_.erase(activeGroupId());
    rebuildGroupTable();
    emit selectionsChanged();
}

void StructuralOptimizationSettingsPanel::clearSelectedGroup() {
    const auto it = groups_.find(activeGroupId());
    if (it != groups_.end()) {
        it->second = GroupDraft{};
    }
    rebuildGroupTable();
    emit selectionsChanged();
}

std::vector<StructuralOptimizationSettingsPanel::LoadCase> StructuralOptimizationSettingsPanel::selectedLoadCases() const {
    std::vector<LoadCase> cases;
    for (const LoadCaseDraft& draft : loadCases_) {
        LoadCase loadCase;
        loadCase.name = draft.name;
        // Groups in load-group order; a zero factor leaves the group out.
        for (const LoadGroupOption& group : loadGroups_) {
            const auto factor = draft.factors.find(group.id);
            if (factor != draft.factors.end() && std::abs(factor->second) > 1.0e-12) {
                loadCase.loadFactors.push_back({group.id, factor->second});
            }
        }
        if (!loadCase.loadFactors.empty()) {
            cases.push_back(std::move(loadCase));
        }
    }
    return cases;
}
