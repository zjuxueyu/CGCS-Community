#include <QCoreApplication>
#include "construction/ConstructionLoadsDialog.h"
#include "construction/ConstructionStageLoads.h"
#include "model/GuiModel.h"
#include "ui/UiScale.h"

#include <QCheckBox>
#include <QComboBox>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QHeaderView>
#include <QJsonArray>
#include <QLabel>
#include <QLineEdit>
#include <QListWidget>
#include <QMessageBox>
#include <QPushButton>
#include <QSet>
#include <QStackedWidget>
#include <QTableWidget>
#include <QUuid>
#include <QVBoxLayout>
#include <algorithm>
#include <array>
#include <stdexcept>

namespace {
using gt::model::GuiModel;
using gt::construction::ConstructionStageLoads;
const QStringList types{"point", "line", "surface", "temperature", "pressure"};
const QStringList titles{QStringLiteral("节点力"), QStringLiteral("线荷载"), QStringLiteral("面荷载"),
                         QStringLiteral("温度荷载"), QStringLiteral("膜压力")};
QString typeTitle(const QString& type) {
    const int index = types.indexOf(type);
    return index >= 0 ? titles[index] : QStringLiteral("未知荷载");
}
QDoubleSpinBox* number(double value, QWidget* parent, int decimals = 9) {
    auto* spin = new QDoubleSpinBox(parent);
    spin->setDecimals(decimals);
    spin->setRange(-1e12, 1e12);
    spin->setSingleStep(0.1);
    spin->setValue(value);
    spin->setKeyboardTracking(false);
    return spin;
}
QTableWidgetItem* cell(const QString& text) {
    auto* item = new QTableWidgetItem(text);
    item->setFlags(item->flags() & ~Qt::ItemIsEditable);
    return item;
}
QTableWidget* table(const QStringList& columns, QWidget* parent) {
    auto* result = new QTableWidget(0, columns.size(), parent);
    result->setHorizontalHeaderLabels(columns);
    result->verticalHeader()->hide();
    result->setSelectionBehavior(QAbstractItemView::SelectRows);
    result->setSelectionMode(QAbstractItemView::SingleSelection);
    result->setAlternatingRowColors(true);
    result->horizontalHeader()->setSectionResizeMode(QHeaderView::ResizeToContents);
    result->horizontalHeader()->setStretchLastSection(true);
    result->horizontalHeader()->setStyleSheet(QStringLiteral(
        "QHeaderView::section { background: #232a32; color: #8a97a4; border: 1px solid #2c333b; padding: 5px; }"));
    return result;
}
QStringList membersToNodes(const GuiModel& model, const QStringList& members) {
    QSet<int> ids;
    for (const auto& key : members) {
        const int id = key.section(':', 1).toInt();
        if (key.startsWith("beam:")) {
            if (const auto* beam = model.findBeamElement(id)) { ids.insert(beam->startSubnodeId); ids.insert(beam->endSubnodeId); }
        } else if (const auto* element = model.findElement(id)) {
            for (const int node : element->subnodeIds) ids.insert(node);
        }
    }
    QStringList answer;
    for (const int id : ids) answer << QString::number(id);
    return answer;
}

class LoadEditor final : public QDialog {
public:
    LoadEditor(const GuiModel& model, const QJsonObject& initial, const QStringList& selectedMembers, QWidget* parent)
        : QDialog(parent), model_(model), initial_(initial), selectedMembers_(selectedMembers) {
        setObjectName("constructionLoadEditor");
        setWindowTitle(initial.isEmpty() ? QCoreApplication::translate("CGCS", "添加施工荷载") : QCoreApplication::translate("CGCS", "编辑施工荷载"));
        resize(gt::ui::dp(680), gt::ui::dp(690));
        auto* root = new QVBoxLayout(this);
        auto* form = new QFormLayout;
        name_ = new QLineEdit(initial.value("name").toString(), this);
        name_->setObjectName("constructionLoadName");
        type_ = new QComboBox(this);
        type_->setObjectName("constructionLoadType");
        for (int i = 0; i < types.size(); ++i) type_->addItem(titles[i], types[i]);
        type_->setCurrentIndex(std::max(0, static_cast<int>(types.indexOf(initial.value("type").toString()))));
        factor_ = number(initial.value("factor").toDouble(1), this);
        factor_->setObjectName("constructionLoadFactor");
        form->addRow(QCoreApplication::translate("CGCS", "名称"), name_);
        form->addRow(QCoreApplication::translate("CGCS", "荷载类型"), type_);
        form->addRow(QCoreApplication::translate("CGCS", "阶段目标系数"), factor_);
        root->addLayout(form);
        auto* targetBar = new QHBoxLayout;
        search_ = new QLineEdit(this);
        search_->setObjectName("constructionLoadTargetSearch");
        search_->setPlaceholderText(QCoreApplication::translate("CGCS", "目标编号或名称"));
        groups_ = new QComboBox(this);
        groups_->setObjectName("constructionLoadTargetGroup");
        auto* chooseGroup = new QPushButton(QCoreApplication::translate("CGCS", "选中分组"), this);
        chooseGroup->setObjectName("constructionLoadSelectGroup");
        targetBar->addWidget(search_, 1); targetBar->addWidget(groups_); targetBar->addWidget(chooseGroup);
        root->addLayout(targetBar);
        targets_ = new QListWidget(this);
        targets_->setObjectName("constructionLoadTargets");
        targets_->setSelectionMode(QAbstractItemView::ExtendedSelection);
        root->addWidget(targets_, 1);
        selection_ = new QLabel(this);
        root->addWidget(selection_);
        values_ = new QStackedWidget(this);
        auto* vectorPage = new QWidget(values_);
        auto* vectorForm = new QFormLayout(vectorPage);
        const auto initialVector = initial.value("value").toArray();
        for (int axis = 0; axis < 3; ++axis) {
            vector_[axis] = number(axis < initialVector.size() ? initialVector[axis].toDouble() : 0.0, vectorPage);
            vector_[axis]->setObjectName(QStringLiteral("constructionLoadValue%1").arg(axis));
            componentLabels_[axis] = new QLabel(vectorPage);
            vectorForm->addRow(componentLabels_[axis], vector_[axis]);
        }
        values_->addWidget(vectorPage);
        auto* temperaturePage = new QWidget(values_);
        auto* temperatureForm = new QFormLayout(temperaturePage);
        temperature_ = number(initial.value("deltaTemperature").toDouble(), temperaturePage);
        temperature_->setObjectName("constructionLoadTemperature");
        alpha_ = number(initial.value("thermalExpansionCoefficient").toDouble(1.2e-5), temperaturePage, 12);
        alpha_->setObjectName("constructionLoadThermalAlpha");
        alpha_->setSingleStep(1e-6);
        temperatureForm->addRow(QCoreApplication::translate("CGCS", "温差 ΔT (°C)"), temperature_);
        temperatureForm->addRow(QCoreApplication::translate("CGCS", "线膨胀系数 α (1/°C)"), alpha_);
        values_->addWidget(temperaturePage);
        auto* pressurePage = new QWidget(values_);
        auto* pressureForm = new QFormLayout(pressurePage);
        pressure_ = number(initial.value("pressure").toDouble(), pressurePage);
        pressure_->setObjectName("constructionLoadPressure");
        closure_ = new QComboBox(pressurePage);
        closure_->setObjectName("constructionLoadClosure");
        closure_->addItem(QCoreApplication::translate("CGCS", "封闭膜面"), "closed");
        closure_->addItem(QCoreApplication::translate("CGCS", "平面开口自动封盖"), "planar_cap");
        closure_->setCurrentIndex(initial.value("closure").toString() == "planar_cap" ? 1 : 0);
        reverse_ = new QCheckBox(QCoreApplication::translate("CGCS", "反转压力方向"), pressurePage);
        reverse_->setChecked(initial.value("reverseDirection").toBool());
        pressureForm->addRow(QCoreApplication::translate("CGCS", "恒定表压 (Pa)"), pressure_);
        pressureForm->addRow(QCoreApplication::translate("CGCS", "膜面闭合方式"), closure_);
        pressureForm->addRow(reverse_);
        values_->addWidget(pressurePage);
        root->addWidget(values_);
        auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, this);
        buttons->setObjectName("constructionLoadEditorButtons");
        buttons->button(QDialogButtonBox::Ok)->setText(QCoreApplication::translate("CGCS", "确定"));
        buttons->button(QDialogButtonBox::Cancel)->setText(QCoreApplication::translate("CGCS", "取消"));
        root->addWidget(buttons);
        connect(buttons, &QDialogButtonBox::accepted, this, [this] { acceptDefinition(); });
        connect(buttons, &QDialogButtonBox::rejected, this, &QDialog::reject);
        connect(type_, &QComboBox::currentIndexChanged, this, [this] { refreshTargets(false); });
        connect(search_, &QLineEdit::textChanged, this, [this](const QString& query) {
            for (int i = 0; i < targets_->count(); ++i) targets_->item(i)->setHidden(!targets_->item(i)->text().contains(query, Qt::CaseInsensitive));
        });
        connect(targets_, &QListWidget::itemSelectionChanged, this, [this] {
            selection_->setText(QCoreApplication::translate("CGCS", "已选 %1 个目标").arg(targets_->selectedItems().size()));
        });
        connect(chooseGroup, &QPushButton::clicked, this, [this] {
            const auto selected = groups_->currentData().toStringList();
            search_->clear();
            for (int i = 0; i < targets_->count(); ++i)
                if (selected.contains(targets_->item(i)->data(Qt::UserRole).toString())) targets_->item(i)->setSelected(true);
        });
        refreshTargets(true);
    }
    QJsonObject definition() const { return accepted_; }
private:
    const GuiModel& model_;
    QJsonObject initial_, accepted_;
    QStringList selectedMembers_;
    QLineEdit *name_, *search_;
    QComboBox *type_, *groups_, *closure_;
    QDoubleSpinBox *factor_, *temperature_, *alpha_, *pressure_;
    std::array<QDoubleSpinBox*, 3> vector_;
    std::array<QLabel*, 3> componentLabels_;
    QCheckBox* reverse_;
    QListWidget* targets_;
    QLabel* selection_;
    QStackedWidget* values_;
    void refreshTargets(bool restore) {
        const QString type = type_->currentData().toString();
        const bool nodes = type == "point" || type == "surface";
        targets_->clear(); groups_->clear(); search_->clear();
        QStringList preselected = nodes ? membersToNodes(model_, selectedMembers_) : selectedMembers_;
        if (restore && !initial_.isEmpty()) {
            preselected.clear();
            for (const auto& value : initial_.value(nodes ? "subnodeIds" : "memberKeys").toArray())
                preselected << (nodes ? QString::number(value.toInt()) : value.toString());
        }
        auto addTarget = [&](const QString& key, const QString& label) {
            auto* item = new QListWidgetItem(label, targets_);
            item->setData(Qt::UserRole, key);
            item->setSelected(preselected.contains(key));
        };
        if (nodes) {
            for (const auto& owner : model_.generalizedNodes()) for (const auto& node : owner.subnodes)
                if (model_.isInteractiveSubnode(node.id)) addTarget(QString::number(node.id), QCoreApplication::translate("CGCS", "节点 %1 · %2 · %3").arg(node.id).arg(owner.name, node.name));
            for (const auto& group : model_.nodeGroups()) {
                QStringList members;
                for (const int id : group.memberIds) if (const auto* owner = model_.findGeneralizedNode(id))
                    for (const auto& node : owner->subnodes) members << QString::number(node.id);
                groups_->addItem(group.name, members);
            }
        } else {
            for (const auto& element : model_.elements()) {
                if (type == "pressure" ? !gt::model::isMembraneElement(element) : !gt::model::isLineElement(element)) continue;
                if (type == "pressure" && (element.analysisType != 1 || element.subnodeIds.size() != 3)) continue;
                if (type == "temperature" && element.analysisType != 1) continue;
                addTarget(QStringLiteral("element:%1").arg(element.id), QCoreApplication::translate("CGCS", "单元 %1 · %2").arg(element.id).arg(element.name));
            }
            if (type != "pressure") for (const auto& beam : model_.beamElements())
                addTarget(QStringLiteral("beam:%1").arg(beam.id), QCoreApplication::translate("CGCS", "梁 %1 · %2").arg(beam.id).arg(beam.name));
            for (const auto& group : model_.elementGroups()) {
                const bool beam = group.objectType.compare("beam", Qt::CaseInsensitive) == 0;
                QStringList members;
                for (const int id : group.memberIds) members << QStringLiteral("%1:%2").arg(beam ? "beam" : "element").arg(id);
                groups_->addItem(QStringLiteral("%1 · %2").arg(beam ? QCoreApplication::translate("CGCS", "梁组") : QCoreApplication::translate("CGCS", "单元组"), group.name), members);
            }
        }
        groups_->setEnabled(groups_->count() > 0);
        const QString unit = type == "point" ? "N" : type == "line" ? "N/m" : QStringLiteral("N/m²");
        for (int axis = 0; axis < 3; ++axis) componentLabels_[axis]->setText(QCoreApplication::translate("CGCS", "全局 %1 (%2)").arg(QStringList{"X", "Y", "Z"}[axis], unit));
        values_->setCurrentIndex(type == "temperature" ? 1 : type == "pressure" ? 2 : 0);
        selection_->setText(QCoreApplication::translate("CGCS", "已选 %1 个目标").arg(targets_->selectedItems().size()));
    }
    void acceptDefinition() {
        const QString type = type_->currentData().toString();
        QJsonArray references;
        const bool nodes = type == "point" || type == "surface";
        for (auto* item : targets_->selectedItems()) {
            const QString key = item->data(Qt::UserRole).toString();
            references.append(nodes ? QJsonValue(key.toInt()) : QJsonValue(key));
        }
        if (references.size() < (type == "surface" ? 3 : 1)) {
            QMessageBox::information(this, QCoreApplication::translate("CGCS", "选择荷载目标"), type == "surface" ? QCoreApplication::translate("CGCS", "面荷载至少需要三个节点。") : QCoreApplication::translate("CGCS", "请至少选择一个荷载目标。"));
            return;
        }
        QJsonObject load{{"id", initial_.value("id").toString(QUuid::createUuid().toString(QUuid::WithoutBraces))},
                         {"name", name_->text().trimmed().isEmpty() ? typeTitle(type) : name_->text().trimmed()},
                         {"type", type}, {"factor", factor_->value()}, {nodes ? "subnodeIds" : "memberKeys", references}};
        if (type == "point" || type == "line" || type == "surface") load["value"] = QJsonArray{vector_[0]->value(), vector_[1]->value(), vector_[2]->value()};
        if (type == "temperature") { load["deltaTemperature"] = temperature_->value(); load["thermalExpansionCoefficient"] = alpha_->value(); }
        if (type == "pressure") { load["pressure"] = pressure_->value(); load["closure"] = closure_->currentData().toString(); load["reverseDirection"] = reverse_->isChecked(); }
        try {
            auto normalize = [this](const QJsonObject& value) {
                return ConstructionStageLoads::normalizedState(model_, QJsonObject{
                    {"groupFactors", QJsonArray{}}, {"considerSelfWeight", false}, {"customLoads", QJsonArray{value}}})
                    .value("customLoads").toArray().first().toObject();
            };
            load = normalize(load);
            if (!initial_.isEmpty()) {
                auto oldDefinition = normalize(initial_), newDefinition = load;
                for (const auto& key : {"id", "name", "factor"}) { oldDefinition.remove(key); newDefinition.remove(key); }
                if (oldDefinition != newDefinition) load["id"] = QUuid::createUuid().toString(QUuid::WithoutBraces);
            }
        } catch (const std::exception& error) {
            QMessageBox::warning(this, QCoreApplication::translate("CGCS", "荷载参数无效"), QString::fromUtf8(error.what()));
            return;
        }
        accepted_ = load;
        accept();
    }
};
}

struct ConstructionLoadsDialog::Impl {
    const GuiModel& baseline;
    QJsonObject accepted;
    QJsonArray custom;
    QStringList selected;
    QTableWidget *groups = nullptr, *loads = nullptr;
    QCheckBox* weight = nullptr;
    explicit Impl(const GuiModel& model, QJsonObject state, QStringList members)
        : baseline(model), accepted(std::move(state)), custom(accepted.value("customLoads").toArray()), selected(std::move(members)) {}
    void captureFactors() {
        for (int row = 0; row < loads->rowCount(); ++row) {
            auto load = custom[row].toObject();
            load["factor"] = qobject_cast<QDoubleSpinBox*>(loads->cellWidget(row, 3))->value();
            custom[row] = load;
        }
    }
    void refreshLoads() {
        loads->setRowCount(custom.size());
        for (int row = 0; row < custom.size(); ++row) {
            const auto load = custom[row].toObject();
            loads->setItem(row, 0, cell(load.value("name").toString()));
            loads->setItem(row, 1, cell(typeTitle(load.value("type").toString())));
            const int count = load.value("memberKeys").toArray().size() + load.value("subnodeIds").toArray().size();
            loads->setItem(row, 2, cell(QCoreApplication::translate("CGCS", "%1 个目标").arg(count)));
            loads->setCellWidget(row, 3, number(load.value("factor").toDouble(1), loads));
        }
    }
};

ConstructionLoadsDialog::ConstructionLoadsDialog(const GuiModel& baseline, QJsonObject initialState,
                                               const QStringList& selectedMembers, QWidget* parent)
    : QDialog(parent), d(std::make_unique<Impl>(baseline, std::move(initialState), selectedMembers)) {
    setObjectName("constructionLoadsDialog");
    setWindowTitle(QCoreApplication::translate("CGCS", "施工阶段荷载"));
    resize(gt::ui::dp(760), gt::ui::dp(650));
    auto* root = new QVBoxLayout(this);
    d->weight = new QCheckBox(QCoreApplication::translate("CGCS", "计入自重"), this);
    d->weight->setObjectName("constructionStageSelfWeight");
    d->weight->setChecked(d->accepted.value("considerSelfWeight").toBool());
    root->addWidget(d->weight);
    root->addWidget(new QLabel(QCoreApplication::translate("CGCS", "基准荷载组"), this));
    d->groups = table({QStringLiteral("选用"), QStringLiteral("荷载组"), QStringLiteral("目标系数")}, this);
    d->groups->setObjectName("constructionLoadGroups");
    const auto configured = d->accepted.value("groupFactors").toArray();
    QSet<int> known;
    auto appendGroup = [&](int id, const QString& name) {
        const int row = d->groups->rowCount(); d->groups->insertRow(row);
        auto* enabled = cell(QString()); enabled->setFlags(enabled->flags() | Qt::ItemIsUserCheckable);
        enabled->setData(Qt::UserRole, id); enabled->setCheckState(Qt::Unchecked);
        double factor = 1;
        for (const auto& item : configured) if (item.toObject().value("groupId").toInt() == id) {
            enabled->setCheckState(Qt::Checked); factor = item.toObject().value("factor").toDouble(1); break;
        }
        d->groups->setItem(row, 0, enabled); d->groups->setItem(row, 1, cell(name));
        d->groups->setCellWidget(row, 2, number(factor, d->groups)); known.insert(id);
    };
    for (const auto& group : baseline.loadGroups()) if (!group.autoGenerated && group.name.compare("self-weight", Qt::CaseInsensitive) != 0)
        appendGroup(group.id, QStringLiteral("%1 · %2").arg(group.id).arg(group.name));
    for (const auto& value : configured) {
        const int id = value.toObject().value("groupId").toInt();
        if (!known.contains(id)) appendGroup(id, QCoreApplication::translate("CGCS", "缺失荷载组 %1（请取消选用）").arg(id));
    }
    root->addWidget(d->groups, 1);
    root->addWidget(new QLabel(QCoreApplication::translate("CGCS", "自定义荷载"), this));
    d->loads = table({QStringLiteral("名称"), QStringLiteral("类型"), QStringLiteral("作用目标"), QStringLiteral("目标系数")}, this);
    d->loads->setObjectName("constructionCustomLoads");
    d->refreshLoads(); root->addWidget(d->loads, 1);
    auto* actions = new QHBoxLayout;
    auto edit = [this](bool existing) {
        d->captureFactors();
        const int row = d->loads->currentRow();
        if (existing && (row < 0 || row >= d->custom.size())) return;
        LoadEditor editor(d->baseline, existing ? d->custom[row].toObject() : QJsonObject{}, d->selected, this);
        if (editor.exec() != QDialog::Accepted) return;
        if (existing) d->custom[row] = editor.definition(); else d->custom.append(editor.definition());
        d->refreshLoads(); d->loads->selectRow(existing ? row : static_cast<int>(d->custom.size()) - 1);
    };
    auto* add = new QPushButton(QCoreApplication::translate("CGCS", "添加荷载…"), this); add->setObjectName("constructionAddCustomLoad");
    auto* change = new QPushButton(QCoreApplication::translate("CGCS", "编辑…"), this); change->setObjectName("constructionEditCustomLoad");
    auto* remove = new QPushButton(QCoreApplication::translate("CGCS", "本阶段撤去"), this); remove->setObjectName("constructionRemoveCustomLoad");
    connect(add, &QPushButton::clicked, this, [edit] { edit(false); });
    connect(change, &QPushButton::clicked, this, [edit] { edit(true); });
    connect(remove, &QPushButton::clicked, this, [this] {
        const int row = d->loads->currentRow(); if (row < 0) return;
        d->captureFactors(); d->custom.removeAt(row); d->refreshLoads();
    });
    connect(d->loads, &QTableWidget::cellDoubleClicked, this, [edit](int, int) { edit(true); });
    actions->addWidget(add); actions->addWidget(change); actions->addWidget(remove); actions->addStretch(); root->addLayout(actions);
    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, this);
    buttons->setObjectName("constructionLoadsButtons");
    buttons->button(QDialogButtonBox::Ok)->setText(QCoreApplication::translate("CGCS", "应用荷载设置"));
    buttons->button(QDialogButtonBox::Cancel)->setText(QCoreApplication::translate("CGCS", "取消"));
    root->addWidget(buttons);
    connect(buttons, &QDialogButtonBox::rejected, this, &QDialog::reject);
    connect(buttons, &QDialogButtonBox::accepted, this, [this] {
        d->captureFactors();
        QJsonArray selected;
        for (int row = 0; row < d->groups->rowCount(); ++row) if (d->groups->item(row, 0)->checkState() == Qt::Checked)
            selected.append(QJsonObject{{"groupId", d->groups->item(row, 0)->data(Qt::UserRole).toInt()},
                {"factor", qobject_cast<QDoubleSpinBox*>(d->groups->cellWidget(row, 2))->value()}});
        const QJsonObject candidate{{"groupFactors", selected}, {"considerSelfWeight", d->weight->isChecked()}, {"customLoads", d->custom}};
        try {
            d->accepted = ConstructionStageLoads::initialState(d->baseline, QJsonObject{{"initialLoads", candidate}});
        } catch (const std::exception& error) {
            QMessageBox::warning(this, QCoreApplication::translate("CGCS", "阶段荷载无效"), QString::fromUtf8(error.what()));
            return;
        }
        accept();
    });
}
ConstructionLoadsDialog::~ConstructionLoadsDialog() = default;
QJsonObject ConstructionLoadsDialog::loadState() const { return d->accepted; }
