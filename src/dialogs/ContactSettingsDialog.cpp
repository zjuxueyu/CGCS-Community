#include "dialogs/ContactSettingsDialog.h"
#include "model/GuiModel.h"
#include "ui/UiHelpers.h"
#include "ui/UiLanguage.h"

#include <QCheckBox>
#include <QJsonArray>
#include <QDialog>
#include <QDialogButtonBox>
#include <QEvent>
#include <QFormLayout>
#include <QGroupBox>
#include <QLabel>
#include <QVBoxLayout>
#include <algorithm>
#include <functional>

namespace gt::ui {

// Imported task values can be more precise than the displayed decimals.
// Only an actual edit should replace them with the value from the spin box.
class ContactSpinBox final : public SmartDoubleSpinBox {
    double parameter_;
public:
    ContactSpinBox(const char* name, double value, double min, double max, int digits)
        : parameter_(std::clamp(value, min, max)) {
        setObjectName(name);
        setDecimals(digits);
        setRange(min, max);
        setValue(value);
        setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Fixed);
        setMinimumWidth(dp(96));
        connect(this, &QDoubleSpinBox::valueChanged, this, [this](double v) { parameter_ = v; });
    }
    double parameter() const { return parameter_; }
    void setInlineWidth(int width) {
        setSizePolicy(QSizePolicy::Fixed, QSizePolicy::Fixed);
        setFixedWidth(dp(width));
    }
};

namespace {
QString textFor(const char* zh, const char* en) {
    return QString::fromUtf8(isEnglish() ? en : zh);
}

QCheckBox* check(const char* name, const QString& text, bool value) {
    auto* w = new QCheckBox(text);
    w->setObjectName(name);
    w->setChecked(value);
    return w;
}

QString kineticTip() {
    return textFor("地面、排斥接触单元和刚体碰撞共用动摩擦系数。",
                   "Kinetic friction for ground, repulsive contact elements and rigid bodies.");
}

void copyAdvanced(analysis::DynamicAnalysisOptions& to, const analysis::DynamicAnalysisOptions& from) {
    to.rigidBodyContact = from.rigidBodyContact;
    to.rigidNodeContact = from.rigidNodeContact;
    to.excludeJointContacts = from.excludeJointContacts;
    to.contactStiffness = from.contactStiffness;
    to.contactDampingRatio = from.contactDampingRatio;
    to.contactStickSlip = from.contactStickSlip;
    to.staticFrictionMu = from.staticFrictionMu;
    to.frictionRegularizationVelocity = from.frictionRegularizationVelocity;
}
} // namespace

void ContactSources::setModel(const model::GuiModel& model, QCheckBox* autoSteps) {
    const auto& settings = model.modelContactOptions();
    modelPairs = settings.contains("surfaceContacts") ? int(settings["surfaceContacts"].toArray().size()) : -1;
    modelRigid = settings["rigidBodyContact"].toBool();
    autoSteps->setToolTip(settings.value("unifiedContact").toBool()
        ? textFor("已启用动力统一接触，统一接触不按刚度预先细分。冲击过程仍需足够小的步长。",
                  "Unified contacts skip stiffness-based refinement. Use a sufficiently small step for impacts.")
        : textFor("根据罚函数接触的刚度和有效质量细分积分步，输出间隔不变。",
                  "Refine integration for penalty contacts using stiffness and effective mass. Output times are unchanged."));
    modelPulleys = settings.contains("pulleys");
    hasPairs = hasRepulsion = false;
    for (const auto& e : model.elements()) {
        if (!gt::model::isContactElement(e)) continue;
        hasPairs = true;
        if (!gt::model::isAdhesiveContactElement(e)) {
            hasRepulsion = true;
            break;
        }
    }
}

void ContactSources::setTask(const analysis::DynamicAnalysisOptions& options) {
    taskPairs = int(options.robotDynamics.value("surfaceContacts").toArray().size());
}

bool ContactSources::frictionActive(bool ground, bool rigid) const {
    return ground || rigid || modelRigid || hasRepulsion || pairCount() > 0;
}

class RigidContactFields final : public QGroupBox {
    QCheckBox *rigid_ = nullptr, *nodes_, *exclude_;
    ContactSpinBox *stiffness_, *damping_;
public:
    RigidContactFields(const ContactSources& sources, const analysis::DynamicAnalysisOptions& o,
                       bool showSwitch, QWidget* parent)
        : QGroupBox(textFor("刚体接触", "Rigid contacts"), parent) {
        auto* form = new QFormLayout(this);
        if (sources.modelPairs >= 0 || sources.taskPairs > 0) {
            const auto caption = sources.modelPairs >= 0
                ? textFor("结构 → 接触面  ·  %1 组接触对", "Structure → Contacts  ·  %1 pairs")
                : textFor("任务含 %1 组接触对，可在结构页提取", "%1 task pairs · Import in Structure");
            auto* summary = new QLabel(caption.arg(sources.pairCount()), this);
            summary->setObjectName("modelContactSummary");
            form->addRow(summary);
        }
        const bool active = o.rigidBodyContact || sources.modelRigid;
        if (showSwitch) {
            rigid_ = check("rigidBodyContact", textFor("自动检测刚体表面碰撞", "Detect rigid surface collisions"), active);
            rigid_->setEnabled(!sources.modelRigid);
            if (sources.modelRigid)
                rigid_->setText(textFor("结构已启用自动刚体碰撞", "Automatic collisions enabled in Structure"));
            form->addRow(rigid_);
        }
        nodes_ = check("rigidNodeContact", textFor("检测刚体与非刚体结构节点", "Include non-rigid structural nodes"),
                       o.rigidNodeContact);
        nodes_->setToolTip(textFor("仅检测独立结构单节点。索、杆、梁按端点检测，未覆盖构件中段。",
                                   "Only individual structural nodes are tested. Cable, bar and beam interiors are not tested."));
        exclude_ = check("excludeJointContacts", textFor("排除由运动副直接相连的刚体对", "Exclude directly jointed pairs"),
                         o.excludeJointContacts);
        stiffness_ = new ContactSpinBox("contactStiffness", o.contactStiffness, 1.e-6, 1.e15, 6);
        damping_ = new ContactSpinBox("contactDampingRatio", o.contactDampingRatio, 0., 5., 6);
        form->addRow(nodes_);
        form->addRow(exclude_);
        form->addRow(textFor("法向刚度 (N/m)", "Normal stiffness (N/m)"), stiffness_);
        form->addRow(textFor("法向阻尼比", "Normal damping ratio"), damping_);
        auto* hint = new QLabel(showSwitch
            ? textFor("在“结构 → 接触面 → 碰撞体”选取刚体及外形。显式接触优先，地面参数沿用模型设置。",
                      "Choose bodies and shapes under Structure → Contacts → Bodies. Explicit contacts take priority. Ground properties come from the model.")
            : textFor("在驱动时程主窗口开关刚体碰撞。地面刚度和阻尼沿用模型设置。",
                      "Toggle rigid collisions in Drive curves. Ground stiffness and damping come from the model."), this);
        hint->setWordWrap(true);
        form->addRow(hint);
        auto update = [this, pairs = sources.pairCount()](bool rigid) {
            nodes_->setEnabled(rigid);
            exclude_->setEnabled(rigid);
            stiffness_->setEnabled(rigid || pairs > 0);
            damping_->setEnabled(rigid || pairs > 0);
        };
        if (rigid_) connect(rigid_, &QCheckBox::toggled, this, update);
        update(active);
    }
    QCheckBox* rigidSwitch() const { return rigid_; }
    void save(analysis::DynamicAnalysisOptions& o) const {
        if (rigid_ && rigid_->isEnabled()) o.rigidBodyContact = rigid_->isChecked();
        o.rigidNodeContact = nodes_->isEnabled() && nodes_->isChecked();
        o.excludeJointContacts = exclude_->isChecked();
        o.contactStiffness = stiffness_->parameter();
        o.contactDampingRatio = damping_->parameter();
    }
};

class FrictionFields final : public QWidget {
    QCheckBox* stick_;
    ContactSpinBox *mu_, *muStatic_, *velocity_;
    QLabel* warning_;
public:
    FrictionFields(const analysis::DynamicAnalysisOptions& o, double kinetic, bool drive, QWidget* parent)
        : QWidget(parent) {
        stick_ = check("contactStickSlip", drive ? textFor("静摩擦 μs", "Static μs")
                                                  : textFor("采用静动摩擦（锚点法）", "Stick–slip with tangential anchors"),
                       o.contactStickSlip);
        stick_->setToolTip(textFor("勾选后采用静动摩擦（锚点法），静摩擦系数为 0 时沿用动摩擦系数。",
                                   "Use stick–slip with tangential anchors. Zero uses the kinetic coefficient."));
        mu_ = new ContactSpinBox(drive ? "driveFriction" : "contactKineticMu", kinetic, 0., 10., 6);
        mu_->setToolTip(kineticTip());
        muStatic_ = new ContactSpinBox("staticFrictionMu", o.staticFrictionMu, 0., 10., 6);
        muStatic_->setSpecialValueText(textFor("同动摩擦", "As kinetic"));
        muStatic_->setToolTip(stick_->toolTip());
        velocity_ = new ContactSpinBox("frictionRegularizationVelocity", o.frictionRegularizationVelocity, 1.e-12, 1.e6, 12);
        velocity_->setToolTip(textFor("动力积分时，控制正则化库仑摩擦的低速过渡，以及锚点模型从静摩擦到动摩擦的过渡。",
                                      "Velocity scale for low-speed Coulomb friction and the static-to-kinetic transition in dynamics."));
        warning_ = new QLabel(textFor("静摩擦系数须为 0 或不小于动摩擦系数。",
                                     "Set static friction to zero or at least the kinetic value."), this);
        warning_->setWordWrap(true);
        warning_->setStyleSheet("color: #d99340;");
        if (drive) {
            auto* box = new QVBoxLayout(this);
            box->setContentsMargins(0, 0, 0, 0);
            box->setSpacing(dp(3));
            auto* row = new QHBoxLayout;
            row->setSpacing(dp(4));
            auto* kineticLabel = new QLabel(textFor("动摩擦 μ", "Kinetic μ"));
            kineticLabel->setToolTip(kineticTip());
            mu_->setInlineWidth(68);
            muStatic_->setInlineWidth(84);
            velocity_->setInlineWidth(70);
            row->addWidget(kineticLabel);
            row->addWidget(mu_);
            row->addSpacing(dp(4));
            row->addWidget(stick_);
            row->addWidget(muStatic_);
            row->addSpacing(dp(4));
            row->addWidget(new QLabel(textFor("正则化速度 (m/s)", "Transition (m/s)")));
            row->addWidget(velocity_);
            row->addStretch();
            box->addLayout(row);
            box->addWidget(warning_);
        } else {
            auto* law = new QFormLayout(this);
            law->setContentsMargins(0, 0, 0, 0);
            law->setFieldGrowthPolicy(QFormLayout::AllNonFixedFieldsGrow);
            law->addRow(stick_);
            law->addRow(textFor("动摩擦系数 μ", "Kinetic friction μ"), mu_);
            law->addRow(textFor("静摩擦系数 μs", "Static friction μs"), muStatic_);
            law->addRow(textFor("正则化速度 (m/s)", "Regularization velocity (m/s)"), velocity_);
            law->addRow(warning_);
        }
        connect(stick_, &QCheckBox::toggled, this, &FrictionFields::refresh);
        for (auto* s : {mu_, muStatic_}) connect(s, &QDoubleSpinBox::valueChanged, this, &FrictionFields::refresh);
        refresh();
    }
    std::function<void(bool)> onValidity;
    void setDynamic(bool dynamic) { velocity_->setEnabled(dynamic); }
    bool valid() const {
        return !isEnabled() || !stick_->isChecked() || muStatic_->parameter() == 0.
            || muStatic_->parameter() >= mu_->parameter();
    }
    void refresh() {
        muStatic_->setEnabled(stick_->isChecked());
        warning_->setVisible(!valid());
        if (onValidity) onValidity(valid());
    }
    void save(analysis::DynamicAnalysisOptions& o) const {
        o.contactStickSlip = stick_->isChecked();
        o.frictionMu = mu_->parameter();
        o.staticFrictionMu = muStatic_->parameter();
        if (o.staticFrictionMu > 0.) o.staticFrictionMu = std::max(o.staticFrictionMu, o.frictionMu);
        o.frictionRegularizationVelocity = velocity_->parameter();
    }
};

ContactSettingsButton::ContactSettingsButton(QCheckBox* ground, QDoubleSpinBox* friction,
                                             QCheckBox* autoSteps, QWidget* parent)
    : QPushButton(parent), ground_(ground), friction_(friction), autoSteps_(autoSteps) {
    setObjectName("contactSettings");
    setAutoDefault(false);
    friction_->setToolTip(kineticTip());
    connect(ground_, &QCheckBox::toggled, this, [this] { refresh(); });
    connect(this, &QPushButton::clicked, this, &ContactSettingsButton::edit);
    refresh();
}

void ContactSettingsButton::setModel(const model::GuiModel& model) {
    sources_.setModel(model, autoSteps_);
    refresh();
}

void ContactSettingsButton::load(const analysis::DynamicAnalysisOptions& o) {
    inlineRigid_ = nullptr;
    copyAdvanced(draft_, o);
    sources_.setTask(o);
    ground_->setChecked(o.considerGroundContact);
    friction_->setValue(o.frictionMu);
    autoSteps_->setChecked(o.autoContactTimeStep);
    refresh();
}

void ContactSettingsButton::save(analysis::DynamicAnalysisOptions& o) const {
    o.considerGroundContact = ground_->isChecked();
    if (inlineRigid_) {
        // The curve editor owns all other contact values. In particular,
        // don't copy the rounded kinetic value from the hidden time-history field.
        inlineRigid_->save(o);
        return;
    }
    copyAdvanced(o, draft_);
    o.frictionMu = friction_->value();
    o.autoContactTimeStep = autoSteps_->isChecked();
    o.rigidNodeContact = (o.rigidBodyContact || sources_.modelRigid) && o.rigidNodeContact;
    // The compact editor also exposes kinetic friction. An explicit static
    // coefficient can only be raised to it; zero keeps its "follow" meaning.
    if (o.staticFrictionMu > 0.) o.staticFrictionMu = std::max(o.staticFrictionMu, o.frictionMu);
}

void ContactSettingsButton::refresh() {
    const bool active = sources_.frictionActive(ground_->isChecked(), draft_.rigidBodyContact);
    friction_->setEnabled(active);
    autoSteps_->setEnabled(active || sources_.hasPairs);
    setText((draft_.rigidBodyContact || sources_.modelRigid) ? textFor("刚体碰撞 · 开…", "Rigid contacts · On…")
                                                            : textFor("接触设置…", "Contact settings…"));
    setToolTip(textFor("刚体表面碰撞、结构节点接触和静动摩擦",
                       "Rigid surfaces, structural nodes and friction models"));
}

QWidget* ContactSettingsButton::createRigidSettings(QWidget* parent) {
    inlineRigid_ = new RigidContactFields(sources_, draft_, false, parent);
    return inlineRigid_;
}

void ContactSettingsButton::edit() {
    QDialog dialog(window());
    dialog.setObjectName("dynamicContactSettings");
    dialog.setWindowTitle(textFor("接触设置", "Contact settings"));
    auto* box = new QVBoxLayout(&dialog);
    auto* bodies = new RigidContactFields(sources_, draft_, true, &dialog);
    auto* group = new QGroupBox(textFor("摩擦", "Friction"), &dialog);
    auto* friction = new FrictionFields(draft_, friction_->value(), false, group);
    auto* law = new QVBoxLayout(group);
    law->addWidget(friction);
    box->addWidget(bodies);
    box->addWidget(group);
    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dialog);
    buttons->button(QDialogButtonBox::Ok)->setText(textFor("确定", "OK"));
    buttons->button(QDialogButtonBox::Cancel)->setText(textFor("取消", "Cancel"));
    box->addWidget(buttons);
    friction->onValidity = [buttons](bool valid) { buttons->button(QDialogButtonBox::Ok)->setEnabled(valid); };
    auto update = [this, friction](bool rigid) {
        friction->setEnabled(sources_.frictionActive(ground_->isChecked(), rigid));
        friction->refresh();
    };
    connect(bodies->rigidSwitch(), &QCheckBox::toggled, &dialog, update);
    connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
    connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
    update(bodies->rigidSwitch()->isChecked());
    dialog.setMinimumWidth(dp(395));
    if (dialog.exec() != QDialog::Accepted) return;
    bodies->save(draft_);
    friction->save(draft_);
    friction_->setValue(draft_.frictionMu);
    refresh();
}

DriveContactPanel::DriveContactPanel(const model::GuiModel& model, const analysis::DynamicAnalysisOptions& o,
                                     QCheckBox* gravity, QCheckBox* autoSteps, QWidget* parent)
    : QWidget(parent), autoSteps_(autoSteps) {
    ContactSources sources;
    sources.setModel(model, autoSteps);
    sources.setTask(o);
    autoSteps_->setChecked(o.autoContactTimeStep);
    ground_ = check("driveGround", textFor("地面接触", "Ground contact"), o.considerGroundContact);
    ground_->setToolTip(textFor("使用结构页设置的地面。地面与其他接触共用摩擦参数。",
                               "Use the ground defined in Structure. Ground and other contacts share friction settings."));
    rigid_ = check("rigidBodyContact", textFor("刚体碰撞", "Rigid collisions"), o.rigidBodyContact || sources.modelRigid);
    rigid_->setEnabled(!sources.modelRigid);
    rigid_->setToolTip(sources.modelRigid
        ? textFor("结构已启用自动刚体碰撞。", "Automatic collisions enabled in Structure.")
        : textFor("自动检测刚体表面碰撞。节点、刚度和阻尼在高级参数中设置。",
                  "Detect rigid surface collisions. Set nodes, stiffness and damping in Advanced."));
    friction_ = new FrictionFields(o, o.frictionMu, true, this);
    friction_->onValidity = [this](bool valid) { emit validityChanged(valid); };
    auto update = [this, sources] {
        const bool active = sources.frictionActive(ground_->isChecked(), rigid_->isChecked());
        friction_->setEnabled(active);
        friction_->refresh();
        autoSteps_->setEnabled(active || sources.hasPairs);
    };
    for (auto* toggle : {ground_, rigid_}) connect(toggle, &QCheckBox::toggled, this, update);
    update();

    cable_ = check("driveCableFriction", textFor("索摩擦 μ", "Cable friction μ"), o.considerCableFriction);
    cableMu_ = new ContactSpinBox("driveCableFrictionMu", o.cableFrictionMu, 0., std::max(5., o.cableFrictionMu), 8);
    cableMu_->setInlineWidth(92);
    cableMu_->setToolTip(textFor("根据导向点包角和两侧索力计算连续索的摩擦滑移。此系数独立于接触与地面摩擦。",
                                 "Use wrap angles and adjacent tensions for cable slip. Independent of contact and ground friction."));
    cableMu_->setEnabled(cable_->isChecked());
    connect(cable_, &QCheckBox::toggled, cableMu_, &QWidget::setEnabled);
    connect(cable_, &QCheckBox::toggled, this, &DriveContactPanel::cableFrictionChanged);

    // Wrap the shared contact law as a unit below the switches on narrow screens.
    auto* switches = new QWidget(this);
    auto* row = new QHBoxLayout(switches);
    row->setContentsMargins(0, 0, 0, 0);
    row->setSpacing(dp(8));
    row->addWidget(gravity);
    row->addWidget(autoSteps_);
    auto* cable = new QHBoxLayout;
    cable->setSpacing(dp(5));
    cable->addWidget(cable_);
    cable->addWidget(cableMu_);
    row->addLayout(cable);
    row->addWidget(ground_);
    row->addWidget(rigid_);
    auto* bar = new QHBoxLayout(this);
    bar->setContentsMargins(0, 0, 0, 0);
    bar->setSpacing(dp(8));
    bar->addWidget(switches, 0, Qt::AlignLeft | Qt::AlignVCenter);
    bar->addWidget(friction_, 1);
    setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Fixed);
}

bool DriveContactPanel::event(QEvent* event) {
    const bool handled = QWidget::event(event);
    if (event->type() == QEvent::Resize || event->type() == QEvent::LayoutRequest) {
        auto* bar = static_cast<QBoxLayout*>(layout());
        const int switches = bar->itemAt(0)->minimumSize().width();
        const int fields = friction_->minimumSizeHint().width();
        setMinimumWidth(std::max(switches, fields));
        bar->setDirection(width() < switches + bar->spacing() + fields
                          ? QBoxLayout::TopToBottom : QBoxLayout::LeftToRight);
    }
    return handled;
}

bool DriveContactPanel::valid() const { return friction_->valid(); }

void DriveContactPanel::setDynamic(bool dynamic) { friction_->setDynamic(dynamic); }

void DriveContactPanel::setMultipleSpans(bool multiple) {
    const bool locked = multiple && cable_->isChecked();
    cable_->setEnabled(!locked);
    cable_->setToolTip(locked
        ? textFor("同一根连续索有多个驱动段。请在索组中只保留一段，再关闭索摩擦。",
                  "Several spans of one cable are driven. Keep one span per cable before turning friction off.")
        : textFor("开启时在所选索段收放，关闭时调整整根连续索的原长。切换后保留所选段号。",
                  "Feed the selected span when enabled, or change the whole cable's rest length when disabled. The selected span is retained."));
}

void DriveContactPanel::save(analysis::DynamicAnalysisOptions& o) const {
    o.considerGroundContact = ground_->isChecked();
    if (rigid_->isEnabled()) o.rigidBodyContact = rigid_->isChecked();
    if (!rigid_->isChecked()) o.rigidNodeContact = false;
    o.autoContactTimeStep = autoSteps_->isChecked();
    friction_->save(o);
    o.considerCableFriction = cable_->isChecked();
    o.cableFrictionMu = cableMu_->parameter();
}
} // namespace gt::ui
