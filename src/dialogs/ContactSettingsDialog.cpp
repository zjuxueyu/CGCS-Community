#include "dialogs/ContactSettingsDialog.h"
#include "model/GuiModel.h"
#include "ui/UiHelpers.h"
#include "ui/UiLanguage.h"

#include <QCheckBox>
#include <QJsonArray>
#include <QDialog>
#include <QDialogButtonBox>
#include <QFormLayout>
#include <QGroupBox>
#include <QLabel>
#include <QVBoxLayout>
#include <algorithm>

namespace gt::ui {
namespace {
QString textFor(const char* zh, const char* en) {
    return QString::fromUtf8(isEnglish() ? en : zh);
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

ContactSettingsButton::ContactSettingsButton(QCheckBox* ground, QDoubleSpinBox* friction,
                                             QCheckBox* autoSteps, QWidget* parent)
    : QPushButton(parent), ground_(ground), friction_(friction), autoSteps_(autoSteps) {
    setObjectName("contactSettings");
    setAutoDefault(false);
    friction_->setToolTip(textFor("地面、排斥接触单元和刚体碰撞共用动摩擦系数。",
                                  "Kinetic friction for ground, repulsive contact elements and rigid bodies."));
    connect(ground_, &QCheckBox::toggled, this, [this] { refresh(); });
    connect(this, &QPushButton::clicked, this, &ContactSettingsButton::edit);
    refresh();
}

void ContactSettingsButton::setModel(const model::GuiModel& model) {
    const auto& settings = model.modelContactOptions();
    modelPairs_ = settings.contains("surfaceContacts") ? int(settings["surfaceContacts"].toArray().size()) : -1;
    modelRigid_ = settings["rigidBodyContact"].toBool();
    autoSteps_->setToolTip(settings.value("unifiedContact").toBool()
        ? textFor("已启用动力统一接触，统一接触不按刚度预先细分。冲击过程仍需足够小的步长。",
                  "Unified contacts skip stiffness-based refinement. Use a sufficiently small step for impacts.")
        : textFor("根据罚函数接触的刚度和有效质量细分积分步，输出间隔不变。",
                  "Refine integration for penalty contacts using stiffness and effective mass. Output times are unchanged."));
    modelPulleys_ = settings.contains("pulleys");
    hasPairs_ = hasRepulsion_ = false;
    for (const auto& e : model.elements()) {
        if (!gt::model::isContactElement(e)) continue;
        hasPairs_ = true;
        if (!gt::model::isAdhesiveContactElement(e)) {
            hasRepulsion_ = true;
            break;
        }
    }
    refresh();
}

void ContactSettingsButton::load(const analysis::DynamicAnalysisOptions& o) {
    copyAdvanced(draft_, o);
    taskPairs_ = int(o.robotDynamics.value("surfaceContacts").toArray().size());
    ground_->setChecked(o.considerGroundContact);
    friction_->setValue(o.frictionMu);
    autoSteps_->setChecked(o.autoContactTimeStep);
    refresh();
}

void ContactSettingsButton::save(analysis::DynamicAnalysisOptions& o) const {
    copyAdvanced(o, draft_);
    o.considerGroundContact = ground_->isChecked();
    o.frictionMu = friction_->value();
    o.autoContactTimeStep = autoSteps_->isChecked();
    o.rigidNodeContact = (o.rigidBodyContact || modelRigid_) && o.rigidNodeContact;
    // The compact editor also exposes kinetic friction. An explicit static
    // coefficient can only be raised to it; zero keeps its "follow" meaning.
    if (o.staticFrictionMu > 0.) o.staticFrictionMu = std::max(o.staticFrictionMu, o.frictionMu);
}

void ContactSettingsButton::refresh() {
    const bool enabled = ground_->isChecked() || draft_.rigidBodyContact || modelRigid_ || pairCount()>0;
    friction_->setEnabled(enabled || hasRepulsion_);
    autoSteps_->setEnabled(enabled || hasPairs_);
    setText((draft_.rigidBodyContact || modelRigid_) ? textFor("刚体碰撞 · 开…", "Rigid contacts · On…")
                                    : textFor("接触设置…", "Contact settings…"));
    setToolTip(textFor("刚体表面碰撞、结构节点接触和静动摩擦",
                       "Rigid surfaces, structural nodes and friction models"));
}

void ContactSettingsButton::edit() {
    QDialog dialog(window());
    dialog.setObjectName("dynamicContactSettings");
    dialog.setWindowTitle(textFor("接触设置", "Contact settings"));
    auto* box = new QVBoxLayout(&dialog);
    auto check = [&](const char* name, const QString& text, bool value) {
        auto* w = new QCheckBox(text, &dialog);
        w->setObjectName(name);
        w->setChecked(value);
        return w;
    };
    auto spin = [&](const char* name, double value, double min, double max, int digits) {
        auto* w = new SmartDoubleSpinBox(&dialog);
        w->setObjectName(name);
        w->setDecimals(digits);
        w->setRange(min, max);
        w->setValue(value);
        w->setMinimumWidth(dp(150));
        return w;
    };

    auto* bodies = new QGroupBox(textFor("刚体接触", "Rigid contacts"), &dialog);
    auto* form = new QFormLayout(bodies);
    auto* rigid = check("rigidBodyContact", textFor("自动检测刚体表面碰撞", "Detect rigid surface collisions"),
                        draft_.rigidBodyContact || modelRigid_);
    rigid->setEnabled(!modelRigid_);
    if (modelRigid_) rigid->setText(textFor("结构已启用自动刚体碰撞", "Automatic collisions enabled in Structure"));
    if (modelPairs_>=0 || taskPairs_>0) {
        const auto caption = modelPairs_>=0 ? textFor("结构 → 接触面  ·  %1 组接触对", "Structure → Contacts  ·  %1 pairs")
                                           : textFor("任务含 %1 组接触对，可在结构页提取", "%1 task pairs · Import in Structure");
        auto* summary = new QLabel(caption.arg(pairCount()), bodies);
        summary->setObjectName("modelContactSummary");
        form->addRow(summary);
    }
    auto* nodes = check("rigidNodeContact", textFor("检测刚体与非刚体结构节点", "Include non-rigid structural nodes"),
                        draft_.rigidNodeContact);
    nodes->setToolTip(textFor("仅检测独立结构单节点。索、杆、梁按端点检测，未覆盖构件中段。",
                               "Only individual structural nodes are tested. Cable, bar and beam interiors are not tested."));
    auto* exclude = check("excludeJointContacts", textFor("排除由运动副直接相连的刚体对", "Exclude directly jointed pairs"),
                          draft_.excludeJointContacts);
    auto* stiffness = spin("contactStiffness", draft_.contactStiffness, 1.e-6, 1.e15, 6);
    auto* damping = spin("contactDampingRatio", draft_.contactDampingRatio, 0., 5., 6);
    form->addRow(rigid);
    form->addRow(nodes);
    form->addRow(exclude);
    form->addRow(textFor("法向刚度 (N/m)", "Normal stiffness (N/m)"), stiffness);
    form->addRow(textFor("法向阻尼比", "Normal damping ratio"), damping);
    auto* hint = new QLabel(textFor(
        "在“结构 → 接触面 → 碰撞体”选取刚体及外形。显式接触优先，地面参数沿用模型设置。",
        "Choose bodies and shapes under Structure → Contacts → Bodies. Explicit contacts take priority. Ground properties come from the model."), bodies);
    hint->setWordWrap(true);
    form->addRow(hint);
    box->addWidget(bodies);

    auto* friction = new QGroupBox(textFor("摩擦", "Friction"), &dialog);
    auto* law = new QFormLayout(friction);
    auto* stick = check("contactStickSlip", textFor("采用静动摩擦（锚点法）", "Stick–slip with tangential anchors"),
                        draft_.contactStickSlip);
    auto* mu = spin("contactKineticMu", friction_->value(), 0., friction_->maximum(), friction_->decimals());
    auto* muStatic = spin("staticFrictionMu", draft_.staticFrictionMu, 0., friction_->maximum(), 6);
    muStatic->setSpecialValueText(textFor("同动摩擦", "Same as kinetic"));
    auto* velocity = spin("frictionRegularizationVelocity", draft_.frictionRegularizationVelocity, 1.e-12, 1.e6, 12);
    velocity->setToolTip(textFor("控制正则化库仑摩擦的低速过渡，以及锚点模型从静摩擦到动摩擦的过渡。",
                                 "Velocity scale for low-speed Coulomb friction and the static-to-kinetic transition."));
    law->addRow(stick);
    law->addRow(textFor("动摩擦系数 μ", "Kinetic friction μ"), mu);
    law->addRow(textFor("静摩擦系数 μs", "Static friction μs"), muStatic);
    law->addRow(textFor("正则化速度 (m/s)", "Regularization velocity (m/s)"), velocity);
    box->addWidget(friction);
    auto* warning = new QLabel(textFor("静摩擦系数请填 0 或不小于动摩擦系数的数值。",
                                       "Set static friction to zero or at least the kinetic value."), &dialog);
    warning->setWordWrap(true);
    box->addWidget(warning);
    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dialog);
    buttons->button(QDialogButtonBox::Ok)->setText(textFor("确定", "OK"));
    buttons->button(QDialogButtonBox::Cancel)->setText(textFor("取消", "Cancel"));
    box->addWidget(buttons);
    auto update = [=, this] {
        nodes->setEnabled(rigid->isChecked());
        exclude->setEnabled(rigid->isChecked());
        stiffness->setEnabled(rigid->isChecked() || pairCount()>0);
        damping->setEnabled(rigid->isChecked() || pairCount()>0);
        const bool active = rigid->isChecked() || ground_->isChecked() || hasRepulsion_ || pairCount()>0;
        friction->setEnabled(active);
        muStatic->setEnabled(stick->isChecked());
        const bool bad = active && stick->isChecked() && muStatic->value() > 0. && muStatic->value() < mu->value();
        warning->setVisible(bad);
        buttons->button(QDialogButtonBox::Ok)->setEnabled(!bad);
    };
    for (auto* c : {rigid, stick}) connect(c, &QCheckBox::toggled, &dialog, update);
    for (auto* s : {mu, muStatic}) connect(s, &QDoubleSpinBox::valueChanged, &dialog, update);
    connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
    connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
    update();
    dialog.setMinimumWidth(dp(395));
    if (dialog.exec() != QDialog::Accepted) return;
    if (!modelRigid_) draft_.rigidBodyContact = rigid->isChecked();
    draft_.rigidNodeContact = rigid->isChecked() && nodes->isChecked();
    draft_.excludeJointContacts = exclude->isChecked();
    draft_.contactStiffness = stiffness->value();
    draft_.contactDampingRatio = damping->value();
    draft_.contactStickSlip = stick->isChecked();
    draft_.staticFrictionMu = muStatic->value();
    draft_.frictionRegularizationVelocity = velocity->value();
    friction_->setValue(mu->value());
    refresh();
}
} // namespace gt::ui
