#include "dialogs/AssetAppearanceDialog.h"
#include "model/GuiModel.h"
#include "ui/UiLanguage.h"
#include "ui/UiScale.h"

#include <QColorDialog>
#include <QComboBox>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QIcon>
#include <QItemSelectionModel>
#include <QLabel>
#include <QPixmap>
#include <QLineEdit>
#include <QListWidget>
#include <QPushButton>
#include <QSignalBlocker>
#include <QVBoxLayout>
#include <algorithm>
#include <array>
#include <vector>

namespace {
using Appearance = gt::rendering::AssetAppearance;
using Proxy = gt::model::CollisionProxy;
using Shape = Proxy::Shape;
enum Kind { Body, Cable, Rod, Beam, Membrane };
constexpr double channelStep = 0.05;

QString txt(const char* zh, const char* en) {
    return QString::fromUtf8(gt::ui::isEnglish() ? en : zh);
}

struct Entry {
    Kind kind;
    int id;
    Appearance initialStyle, style;
    Proxy initialProxy, proxy;
    double initialDensity = 0., density = 0.;
    bool supportsDiameter() const { return kind != Body && kind != Membrane; }
    bool modified() const { return style != initialStyle || proxy != initialProxy || density != initialDensity; }
};

QDoubleSpinBox* number(QWidget* parent, const char* name, bool length = false) {
    auto* field = new QDoubleSpinBox(parent);
    field->setObjectName(name);
    field->setDecimals(length ? 4 : 2);
    field->setRange(length ? 0. : -channelStep, length ? 1.e9 : 1.);
    field->setSingleStep(length ? 1. : channelStep);
    field->setKeyboardTracking(false);
    field->setSpecialValueText(txt("自动", "Auto"));
    return field;
}
} // namespace

void gt::ui::populateAppearanceMaterials(QComboBox* combo) {
    combo->addItem(txt("默认", "Default"), QString());
    combo->addItem(txt("钢材", "Steel"), "steel");
    combo->addItem(txt("铝合金", "Aluminum"), "aluminum");
    combo->addItem(txt("塑料", "Plastic"), "plastic");
    combo->addItem(txt("橡胶", "Rubber"), "rubber");
    combo->addItem(txt("钢索", "Steel cable"), "cable");
    combo->addItem(txt("烤漆", "Paint"), "paint");
}

struct AssetAppearanceDialog::Impl {
    QListWidget* list = nullptr;
    QComboBox *filter = nullptr, *material = nullptr, *shape = nullptr;
    QLineEdit* search = nullptr;
    QLabel *count = nullptr, *info = nullptr;
    QPushButton *color = nullptr, *reset = nullptr, *clearColor = nullptr;
    QGroupBox *visual = nullptr, *collision = nullptr;
    QFormLayout *surface = nullptr, *proxyForm = nullptr;
    QDoubleSpinBox* density = nullptr;
    QDoubleSpinBox *metal = nullptr, *rough = nullptr, *diameter = nullptr, *radius = nullptr;
    std::array<QDoubleSpinBox*, 3> box{};
    std::vector<Entry> entries;
    std::vector<int> selected;
    bool loading = false;

    void filterItems() {
        const QString query = search->text().trimmed();
        const QSignalBlocker block(list);
        int first = -1;
        bool any = false;
        for (int i = 0; i < list->count(); ++i) {
            auto* item = list->item(i);
            const bool visible = (filter->currentIndex() == 0 || filter->currentIndex() == entries[i].kind + 1)
                                  && item->text().contains(query, Qt::CaseInsensitive);
            item->setHidden(!visible);
            if (!visible) item->setSelected(false);
            else if (first < 0) first = i;
            any |= item->isSelected();
        }
        if (!any && first >= 0) list->setCurrentRow(first, QItemSelectionModel::ClearAndSelect);
        load();
    }

    void load() {
        loading = true;
        selected.clear();
        for (auto* item : list->selectedItems())
            if (!item->isHidden()) selected.push_back(list->row(item));
        auto all = [&](auto test) {
            return !selected.empty() && std::all_of(selected.begin(), selected.end(),
                [&](int i) { return test(entries[i]); });
        };
        const bool bodies = all([](const Entry& e) { return e.kind == Body; });
        const bool lines = all([](const Entry& e) { return e.supportsDiameter(); });
        count->setText(txt("已选 %1 项", "%1 selected").arg(int(selected.size())));
        reset->setEnabled(!selected.empty());
        visual->setEnabled(!selected.empty());
        collision->setVisible(bodies);
        surface->setRowVisible(diameter, lines);
        if (selected.empty()) {
            loading = false;
            return;
        }
        const auto& first = entries[selected.front()];
        const auto& a = first.style;
        const auto& p = first.proxy;
        auto mixed = [&](auto get) {
            return !all([&](const Entry& e) { return get(e) == get(first); });
        };
        const QString different = txt("多个值", "Mixed");
        material->setCurrentIndex(mixed([](const Entry& e) { return e.style.material; })
                                     ? -1 : material->findData(a.material));
        const bool differentColors = mixed([](const Entry& e) { return e.style.color; });
        const bool custom = !differentColors && a.color.isValid();
        color->setText(custom ? a.color.name().toUpper() : differentColors ? different : txt("材质默认", "From material"));
        QIcon icon;
        if (custom) {
            QPixmap swatch(gt::ui::dps(24, 14));
            swatch.fill(a.color);
            icon = QIcon(swatch);
        }
        color->setIcon(icon);
        clearColor->setEnabled(differentColors || custom);
        auto show = [&](QDoubleSpinBox* field, auto get, bool length) {
            const bool blend = mixed(get);
            const double value = get(first);
            const double low = length ? 0. : -channelStep;
            field->setMinimum(blend ? low - field->singleStep() : low);
            field->setSpecialValueText(blend ? different : txt("自动", "Auto"));
            field->setValue(blend ? field->minimum() : length ? value * 1000. : value);
        };
        show(metal, [](const Entry& e) { return e.style.metalness; }, false);
        show(rough, [](const Entry& e) { return e.style.roughness; }, false);
        if (lines) show(diameter, [](const Entry& e) { return e.style.diameter; }, true);
        if (bodies) {
            const bool multiple = mixed([](const Entry& e) { return e.density; });
            density->setMinimum(multiple ? -1. : 0.);
            density->setSpecialValueText(multiple ? different : QString{});
            density->setValue(multiple ? -1. : first.density);
            const bool same = !mixed([](const Entry& e) { return e.proxy.shape; });
            shape->setCurrentIndex(same ? int(p.shape) : -1);
            proxyForm->setRowVisible(radius, same && p.shape == Shape::Sphere);
            show(radius, [](const Entry& e) { return e.proxy.radius; }, true);
            for (int axis = 0; axis < 3; ++axis) {
                proxyForm->setRowVisible(box[axis], same && p.shape == Shape::Box);
                show(box[axis], [axis](const Entry& e) { return e.proxy.boxSize[axis]; }, true);
            }
            info->setText(same && p.shape == Shape::Disabled
                ? txt("开启刚体碰撞时跳过该刚体的碰撞与接地。显式接触单元保留。",
                      "With automatic contacts on, skip this body's surface and ground contacts. Explicit elements remain.")
                : same && p.shape != Shape::Automatic
                ? txt("中心取初始包围盒中心，随刚体转动。自动尺寸包住原网格。",
                      "Centered on the initial mesh bounds and rotates with the body. Auto dimensions enclose the mesh.")
                : txt("在动力或关节驱动任务中开启刚体碰撞后生效。",
                      "Used with automatic contact detection in dynamic and driven tasks."));
        }
        loading = false;
    }

    template<class Edit>
    void edit(Edit change) {
        if (loading) return;
        for (const int i : selected) change(entries[i]);
    }
};

AssetAppearanceDialog::AssetAppearanceDialog(const gt::model::GuiModel& model, QWidget* parent)
    : QDialog(parent), d(std::make_unique<Impl>()) {
    setWindowTitle(txt("对象外观与碰撞", "Object appearance and collision"));
    setObjectName("assetAppearanceDialog");
    resize(gt::ui::dps(720, 520));
    auto* layout = new QVBoxLayout(this);
    auto* columns = new QHBoxLayout;
    layout->addLayout(columns, 1);
    auto* left = new QVBoxLayout;
    auto* right = new QVBoxLayout;
    columns->addLayout(left, 5);
    columns->addSpacing(gt::ui::dp(10));
    columns->addLayout(right, 6);
    const std::array<QString, 5> types{txt("刚体", "Rigid body"), txt("索", "Cable"),
        txt("杆", "Rod"), txt("梁", "Beam"), txt("膜", "Membrane")};
    auto* row = new QHBoxLayout;
    d->filter = new QComboBox(this);
    d->filter->setObjectName("assetFilter");
    d->filter->addItem(txt("全部", "All"));
    for (const auto& type : types) d->filter->addItem(type);
    d->search = new QLineEdit(this);
    d->search->setPlaceholderText(txt("搜索名称或编号", "Find by name or ID"));
    d->search->setClearButtonEnabled(true);
    row->addWidget(d->filter);
    row->addWidget(d->search, 1);
    left->addLayout(row);
    d->list = new QListWidget(this);
    d->list->setObjectName("assetList");
    d->list->setUniformItemSizes(true);
    d->list->setSpacing(gt::ui::dp(2));
    d->list->setSelectionMode(QAbstractItemView::ExtendedSelection);
    d->list->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    d->list->setTextElideMode(Qt::ElideRight);
    left->addWidget(d->list, 1);
    auto add = [&](Kind k, int id, const QString& name, const Appearance& style, const Proxy& proxy = {}, double density = 0.) {
        d->entries.push_back({k, id, style, style, proxy, proxy, density, density});
        const auto title = QStringLiteral("%1  #%2   %3").arg(types[k]).arg(id).arg(name);
        auto* item = new QListWidgetItem(title, d->list);
        item->setToolTip(title);
        item->setSizeHint(QSize(0, d->list->fontMetrics().height() + gt::ui::dp(8)));
    };
    for (const auto& node : model.generalizedNodes())
        if (!node.meshVertices.empty() && !node.meshFaces.empty())
            add(Body, node.id, node.name, node.appearance, node.collision, node.density);
    for (const auto& e : model.elements()) {
        if (gt::model::isContactElement(e)) continue;
        add(gt::model::isMembraneElement(e) ? Membrane : gt::model::isCableRole(e.role) ? Cable : Rod,
            e.id, e.name, e.appearance);
    }
    for (const auto& e : model.beamElements()) add(Beam, e.id, e.name, e.appearance);
    auto* selection = new QHBoxLayout;
    d->count = new QLabel(this);
    auto* selectAll = new QPushButton(txt("全选当前列表", "Select visible"), this);
    selectAll->setObjectName("assetSelectAll");
    selection->addWidget(d->count);
    selection->addStretch();
    selection->addWidget(selectAll);
    left->addLayout(selection);
    d->visual = new QGroupBox(txt("显示外观", "Appearance"), this);
    d->surface = new QFormLayout(d->visual);
    d->surface->setFieldGrowthPolicy(QFormLayout::AllNonFixedFieldsGrow);
    d->material = new QComboBox(this);
    d->material->setObjectName("assetMaterial");
    d->material->setPlaceholderText(txt("多个值", "Mixed"));
    gt::ui::populateAppearanceMaterials(d->material);
    d->surface->addRow(txt("材质", "Material"), d->material);
    auto* colors = new QHBoxLayout;
    d->color = new QPushButton(this);
    d->color->setObjectName("assetColor");
    d->clearColor = new QPushButton(txt("清除", "Clear"), this);
    colors->addWidget(d->color, 1);
    colors->addWidget(d->clearColor);
    d->surface->addRow(txt("颜色", "Color"), colors);
    d->metal = number(this, "assetMetalness");
    d->rough = number(this, "assetRoughness");
    d->diameter = number(this, "assetDiameter", true);
    d->diameter->setToolTip(txt("仅影响显示。计算截面、质量、刚度和接触尺寸保持不变。",
                                "Display only. Section, mass, stiffness and contact size remain unchanged."));
    d->surface->addRow(txt("金属度", "Metalness"), d->metal);
    d->surface->addRow(txt("粗糙度", "Roughness"), d->rough);
    d->surface->addRow(txt("显示直径 (mm)", "Display diameter (mm)"), d->diameter);
    d->reset = new QPushButton(txt("重置所选外观", "Reset selected appearance"), this);
    d->reset->setObjectName("assetReset");
    d->surface->addRow(d->reset);
    right->addWidget(d->visual);

    d->collision = new QGroupBox(txt("刚体密度与碰撞", "Body density and collision"), this);
    d->proxyForm = new QFormLayout(d->collision);
    d->proxyForm->setFieldGrowthPolicy(QFormLayout::AllNonFixedFieldsGrow);
    d->density = new QDoubleSpinBox(this);
    d->density->setObjectName("assetDensity");
    d->density->setRange(0., 1.e12);
    d->density->setDecimals(6);
    d->density->setKeyboardTracking(false);
    d->density->setToolTip(txt("总质量 = 附加质量 + 密度 × 实体体积。外观材质不改变密度。",
                               "Total mass = added mass + density × volume. Surface finishes do not set density."));
    d->proxyForm->addRow(txt("密度 (kg/m³)", "Density (kg/m³)"), d->density);
    connect(d->density, &QDoubleSpinBox::valueChanged, this, [this](double value) {
        if (d->loading || value < 0.) return;
        d->density->setMinimum(0.);
        d->density->setSpecialValueText({});
        d->edit([&](Entry& e) { if (e.kind == Body) e.density = value; });
    });
    d->shape = new QComboBox(this);
    d->shape->setObjectName("collisionShape");
    d->shape->setPlaceholderText(txt("多个值", "Mixed"));
    d->shape->addItems({txt("自动 · 原网格", "Automatic · mesh"), txt("包围盒", "Box"),
                        txt("球体", "Sphere"), txt("禁用自动碰撞", "Disable automatic contacts")});
    d->proxyForm->addRow(txt("外形", "Shape"), d->shape);
    d->radius = number(this, "proxyRadius", true);
    d->proxyForm->addRow(txt("半径 (mm)", "Radius (mm)"), d->radius);
    const char* const names[] = {"proxyX", "proxyY", "proxyZ"};
    for (int i = 0; i < 3; ++i) {
        d->box[i] = number(this, names[i], true);
        d->proxyForm->addRow(txt("%1 边长 (mm)", "%1 size (mm)").arg(QChar('X' + i)), d->box[i]);
    }
    d->info = new QLabel(this);
    d->info->setWordWrap(true);
    d->proxyForm->addRow(d->info);
    right->addWidget(d->collision);
    right->addStretch();
    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, this);
    buttons->button(QDialogButtonBox::Ok)->setText(txt("确定", "OK"));
    buttons->button(QDialogButtonBox::Cancel)->setText(txt("取消", "Cancel"));
    layout->addWidget(buttons);
    connect(buttons, &QDialogButtonBox::accepted, this, &QDialog::accept);
    connect(buttons, &QDialogButtonBox::rejected, this, &QDialog::reject);
    connect(selectAll, &QPushButton::clicked, this, [this] {
        const QSignalBlocker block(d->list);
        for (int i = 0; i < d->list->count(); ++i) {
            auto* item = d->list->item(i);
            item->setSelected(!item->isHidden());
        }
        d->load();
    });
    connect(d->list, &QListWidget::itemSelectionChanged, this, [this] { d->load(); });
    connect(d->filter, &QComboBox::currentIndexChanged, this, [this] { d->filterItems(); });
    connect(d->search, &QLineEdit::textChanged, this, [this] { d->filterItems(); });
    connect(d->material, &QComboBox::currentIndexChanged, this, [this](int index) {
        if (index >= 0) d->edit([&](Entry& e) { e.style.material = d->material->currentData().toString(); });
    });
    connect(d->color, &QPushButton::clicked, this, [this] {
        if (d->selected.empty()) return;
        QColor base = d->entries[d->selected.front()].style.color;
        const QColor color = QColorDialog::getColor(base.isValid() ? base : QColor(60, 150, 230), this);
        if (color.isValid()) {
            d->edit([&](Entry& e) { e.style.color = color; });
            d->load();
        }
    });
    connect(d->clearColor, &QPushButton::clicked, this, [this] {
        d->edit([](Entry& e) { e.style.color = QColor(); });
        d->load();
    });
    connect(d->reset, &QPushButton::clicked, this, [this] {
        d->edit([](Entry& e) { e.style = {}; });
        d->load();
    });
    connect(d->shape, &QComboBox::currentIndexChanged, this, [this](int index) {
        if (d->loading || index < 0) return;
        d->edit([&](Entry& e) {
            if (e.kind == Body && e.proxy.shape != Shape(index)) {
                e.proxy = {};
                e.proxy.shape = Shape(index);
            }
        });
        d->load();
    });
    const auto listen = [this](QDoubleSpinBox* box, bool length, auto assign) {
        connect(box, &QDoubleSpinBox::valueChanged, this, [this, box, length, assign](double value) {
            if (d->loading) return;
            const double low = length ? 0. : -channelStep;
            if (value < low) return;
            box->setMinimum(low);
            box->setSpecialValueText(txt("自动", "Auto"));
            const double v = length ? value / 1000. : value < 0. ? -1. : value;
            d->edit([&](Entry& e) { assign(e, v); });
        });
    };
    listen(d->metal, false, [](Entry& e, double value) { e.style.metalness = value; });
    listen(d->rough, false, [](Entry& e, double value) { e.style.roughness = value; });
    listen(d->diameter, true, [](Entry& e, double value) {
        if (e.supportsDiameter()) e.style.diameter = value;
    });
    listen(d->radius, true, [](Entry& e, double value) {
        if (e.proxy.shape == Shape::Sphere) e.proxy.radius = value;
    });
    for (int i = 0; i < 3; ++i)
        listen(d->box[i], true, [i](Entry& e, double value) {
            if (e.proxy.shape == Shape::Box) e.proxy.boxSize[i] = value;
        });
    d->filterItems();
}

AssetAppearanceDialog::~AssetAppearanceDialog() = default;

void AssetAppearanceDialog::setSelectedIds(const QSet<int>& owners, const QSet<int>& elements, const QSet<int>& beams) {
    const QSignalBlocker block(d->list);
    QListWidgetItem* first = nullptr;
    for (int i = 0; i < d->list->count(); ++i) {
        const auto& e = d->entries[i];
        if ((e.kind == Body ? owners : e.kind == Beam ? beams : elements).contains(e.id)) {
            if (!first) d->list->clearSelection();
            auto* item = d->list->item(i);
            item->setSelected(true);
            if (!first) first = item;
        }
    }
    if (first) {
        d->list->setCurrentItem(first, QItemSelectionModel::NoUpdate);
        d->list->scrollToItem(first);
        d->load();
    }
}

bool AssetAppearanceDialog::changed() const {
    return std::any_of(d->entries.begin(), d->entries.end(), [](const Entry& e) { return e.modified(); });
}

bool AssetAppearanceDialog::collisionChanged() const {
    return std::any_of(d->entries.begin(), d->entries.end(), [](const Entry& e) { return e.initialProxy != e.proxy; });
}

bool AssetAppearanceDialog::physicsChanged() const {
    return collisionChanged() || std::any_of(d->entries.begin(), d->entries.end(),
        [](const Entry& e) { return e.initialDensity != e.density; });
}

void AssetAppearanceDialog::applyTo(gt::model::GuiModel& model) const {
    for (const auto& e : d->entries) {
        if (!e.modified()) continue;
        if (e.kind == Body) {
            if (auto* body = model.findGeneralizedNodeMutable(e.id)) {
                if (e.initialStyle != e.style) body->appearance = e.style;
                if (e.initialProxy != e.proxy) body->collision = e.proxy;
                if (e.initialDensity != e.density) model.setGeneralizedNodeDensity(e.id, e.density);
            }
        } else if (e.kind == Beam) {
            model.setBeamAppearance(e.id, e.style);
        } else {
            model.setElementAppearance(e.id, e.style);
        }
    }
}
