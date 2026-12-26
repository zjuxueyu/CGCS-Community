// Run tests/run_native_dynamic_ground_contact_tests.py --asset-appearance
// against a current Windows Ninja build with the Qt offscreen plugin.
#include "analysis/DynamicSurfaceContact.h"
#include "analysis/FormFindingModelBuilder.h"
#include "analysis/FormFindingResultFrame.h"
#include "dialogs/AssetAppearanceDialog.h"
#include "io/ProjectFileService.h"
#include "ui/UiScale.h"
#include <QApplication>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QJsonDocument>
#include <QListWidget>
#include <QPushButton>
#include <QTemporaryDir>
#include <cmath>
#include <iostream>
#include <numbers>
#include <stdexcept>

namespace {
using namespace gt::model;
using namespace gt::analysis;
using gt::io::ProjectFileService;
using namespace gt::math;
using Shape = CollisionProxy::Shape;

void check(bool ok, const char *msg) {
    if (!ok) throw std::runtime_error(msg);
}

GuiModel roundtrip(const GuiModel &model, bool legacy = false) {
    auto raw = QJsonDocument(ProjectFileService::modelObject(model)).toJson(QJsonDocument::Compact);
    if (legacy) check(!raw.contains("collisionProxy") && !raw.contains("appearance"), "legacy format changed");
    GuiModel copy;
    QString error;
    if (!ProjectFileService::loadModelObject(QJsonDocument::fromJson(raw).object(), copy, &error))
        throw std::runtime_error(error.toStdString());
    return copy;
}

void physics() {
    GuiModel model;
    GroundContactOptions ground;
    ground.enabled = true;
    ground.stiffness = 32000;
    model.setGroundContactOptions(ground);
    // The rest mesh is offset by 100 mm from the structural reference point.
    GuiModel seed;
    int id = seed.addCuboidNode("Shape", QVector3D(.1f, 0, .25f), .2f, .1f, .1f, 1.f);
    auto *source = seed.findGeneralizedNodeMutable(id);
    check(source && source->meshVertices.size() == 8, "box");
    for (auto &v : source->meshVertices) v += QVector3D(.1f, 0, 0);
    int a =
        model.addMeshSolidNode("A", "Solid body", source->meshVertices, source->meshFaces, source->subnodes, 1.);
    auto *node = model.findGeneralizedNodeMutable(a);
    check(node, "offset body");
    auto initial = node->meshVertices;
    FormFindingOptions opts;
    opts.considerGroundContact = true;
    auto legacy = roundtrip(model, true);
    auto old = FormFindingModelBuilder::build(legacy, opts);
    check(old.contactMeshes.empty() && old.groundContactTable.rows() > 0, "legacy node ground");
    opts.includeRigidContact = true;
    auto baseline = FormFindingModelBuilder::build(legacy, opts);
    check(baseline.contactMeshes.size() == 1 && baseline.contactMeshes[0].vertices.size() == 8 &&
              !baseline.contactMeshes[0].disabled,
          "legacy defaults");
    DynamicAnalysisOptions o;
    o.rigidBodyContact = true;
    o.contactDampingRatio = 0.;
    o.contactStiffness = 32000.;
    o.frictionMu = 0.;
    SparseMatrix M(6, 6);
    M.setIdentity();
    Vector x = Vector::Zero(6), v = Vector::Zero(6);
    for (auto shape : {Shape::Automatic, Shape::Box, Shape::Sphere, Shape::Disabled}) {
        node->collision = {};
        node->collision.shape = shape;
        if (shape == Shape::Sphere) node->collision.radius = .2;
        if (shape == Shape::Box) node->collision.boxSize = {.4, .12, .08};
        node->appearance.material = "steel";
        node->appearance.color = QColor(10, 60, 130, 200);
        node->appearance.metalness = .9;
        node->appearance.roughness = 0.;
        auto copy = roundtrip(model);
        auto *restored = copy.findGeneralizedNode(a);
        check(restored && restored->meshVertices == initial && restored->mass == 1.f, "mesh or mass changed");
        check(restored->collision == node->collision && restored->appearance == node->appearance,
              "appearance/collision roundtrip");
        auto noRigid = opts;
        noRigid.includeRigidContact = false;
        auto nodes = FormFindingModelBuilder::build(copy, noRigid);
        check(nodes.contactMeshes.empty() && nodes.groundContactTable == old.groundContactTable &&
                  nodes.nodeTable == old.nodeTable,
              "old ground tables changed");
        auto t = FormFindingModelBuilder::build(copy, opts);
        check(t.nodeTable == baseline.nodeTable, "rigid mass table changed");
        check(t.contactMeshes.size() == 1, "missing mesh");
        const auto &proxy = t.contactMeshes.front();
        if (shape == Shape::Sphere) check(std::abs(proxy.sphereCenter[0] - .1) < 1e-6, "sphere offset");
        std::vector<QString> warnings;
        DynamicSurfaceContact c(t, o, warnings);
        check(!t.groundContactTable.rows(), "anchor ground fallback");
        const double h = c.initialize(M, M, warnings);
        check((shape == Shape::Disabled) == (h == 0.), "disabled time limit");
        x.setZero();
        x[2] = .25;
        check(c.force(x, v, .001, 0.).norm() == 0., "touching ground before rotation");
        x[4] = std::numbers::pi / 2;
        SparseMatrix K;
        const Vector F = c.force(x, v, .001, 0., &K);
        std::cout << "rotated " << int(shape) << " z=" << F[2] << " h=" << h << "\n";
        check(F.allFinite() && K.coeffs().allFinite(), "nonfinite contact");
        if (shape == Shape::Box || shape == Shape::Sphere) {
            check(F[2] > 1000., "rotated contact missing");
            const double eps = 1.e-7;
            Vector xp = x, xm = x;
            xp[2] += eps;
            xm[2] -= eps;
            const double fd = (c.force(xp, v, .001, 0.)[2] - c.force(xm, v, .001, 0.)[2]) / (2. * eps);
            check(std::abs(fd - K.coeff(2, 2)) < 1.e-3, "vertical tangent mismatch");
        } else
            check(F.norm() == 0., "legacy or disabled false positive");
        if (shape == Shape::Disabled) {
            x[2] = -.1;
            check(c.force(x, v, .001, 0.).norm() == 0., "disabled contact");
        }
    }
    node->collision.shape = Shape::Sphere;
    auto fit = FormFindingModelBuilder::build(model, opts);
    check(std::abs(fit.contactMeshes[0].sphereRadius - std::sqrt(.015)) < 1e-6, "fit sphere");
    int b = model.addCuboidNode("B", QVector3D(.45f, 0, .25f), .2f, .1f, .1f, 1.f);
    for (bool enabled : {true, false}) {
        auto *box = model.findGeneralizedNodeMutable(b);
        box->collision.shape = enabled ? Shape::Box : Shape::Disabled;
        auto t = FormFindingModelBuilder::build(model, opts);
        std::vector<QString> warnings;
        DynamicSurfaceContact c(t, o, warnings);
        SparseMatrix I(12, 12);
        I.setIdentity();
        c.initialize(I, I, warnings);
        Vector q = Vector::Zero(12);
        q[2] = q[8] = .25;
        q[6] = .3;
        Vector f = c.force(q, Vector::Zero(12), .001, 0.);
        std::cout << "sphere-box " << enabled << " Fx=" << f[0] << " " << f[6] << "\n";
        check(enabled ? (f[0] < -1. && std::abs(f[0] + f[6]) < 1e-8) : f.norm() == 0., "sphere box pair");
    }
    auto p1 = model.findGeneralizedNode(a)->subnodes[0].id;
    auto p2 = model.findGeneralizedNode(b)->subnodes[0].id;
    check(model.addContactElement("explicit", p1, p2, 400, .1, 0, .001, 0) > 0, "explicit creation");
    auto t = FormFindingModelBuilder::build(model, opts);
    std::vector<QString> warnings;
    DynamicSurfaceContact c(t, o, warnings);
    check(t.contactPairTable.rows() == 1, "lost explicit contact");
}

void editor() {
    GuiModel m;
    int body = m.addCuboidNode("Body", QVector3D(0, 0, 0), .2, .1, .1, 1);
    auto pin = [&](double x, double y) {
        int id = m.addSingleNode("N", QVector3D(x, y, 1), 1.);
        return m.findGeneralizedNode(id)->subnodes[0].id;
    };
    int a = pin(0, 0), b = pin(1, 0), c = pin(1, 1), d = pin(0, 1);
    int cable = m.addElement("cable", a, b, 1, "cable", 1000., .9);
    int rod = m.addElement("rod", b, c, 1, "bar", 2000., 1.);
    int membrane = m.addMembraneElement("membrane", {a, b, c}, 1, 100., 1.);
    int beam = m.addBeamElement("beam", c, d, 1e8, .01, 1e-6, 1e-6, 2e-6, 2000., .3);
    check(body > 0 && cable > 0 && rod > 0 && beam > 0 && membrane > 0, "model elements creation");
    auto before = roundtrip(m, true);
    AssetAppearanceDialog dialog(m);
    dialog.show();
    QApplication::processEvents();
    auto *list = dialog.findChild<QListWidget *>("assetList");
    auto *diameter = dialog.findChild<QDoubleSpinBox *>("assetDiameter");
    auto *metal = dialog.findChild<QDoubleSpinBox *>("assetMetalness");
    auto *material = dialog.findChild<QComboBox *>("assetMaterial");
    auto *proxy = dialog.findChild<QComboBox *>("collisionShape");
    auto *filter = dialog.findChild<QComboBox *>("assetFilter");
    auto *sel = dialog.findChild<QPushButton *>("assetSelectAll");
    check(list && list->count() == 5 && !dialog.changed(), "list");
    check(diameter && metal && material && proxy && filter && sel, "missing editor control");
    dialog.setSelectedIds({}, {cable}, {});
    check(!diameter->isHidden(), "diameter hidden");
    diameter->setValue(5.);
    metal->setValue(.35);
    dialog.setSelectedIds({}, {cable, rod}, {beam});
    check(list->selectedItems().size() == 3, "preselection");
    check(diameter->value() < 0., "mixed diameter sentinel");
    material->setCurrentIndex(material->findData("paint"));
    check(!dialog.collisionChanged(), "appearance changed physics");
    dialog.setSelectedIds({}, {membrane}, {});
    check(diameter->isHidden(), "membrane diameter");
    material->setCurrentIndex(material->findData("rubber"));
    filter->setCurrentIndex(1);
    sel->click();
    check(list->selectedItems().size() == 1, "filtered multi-select");
    proxy->setCurrentIndex(1);
    dialog.findChild<QDoubleSpinBox *>("proxyX")->setValue(420.);
    check(dialog.collisionChanged(), "box edit");
    check(dialog.findChild<QDoubleSpinBox *>("proxyX")->isVisible(), "box control visibility");
    QApplication::processEvents();
    auto copy = m;
    dialog.applyTo(copy);
    QTemporaryDir temp;
    check(temp.isValid(), "temporary project directory");
    const QString path = temp.filePath("styled.cgcs");
    check(ProjectFileService::saveGuiModel(path, copy), "save .cgcs project");
    GuiModel out;
    check(ProjectFileService::loadGuiModel(path, out), "load .cgcs project");
    check(std::abs(out.findGeneralizedNode(body)->collision.boxSize[0] - .42) < 1e-8, "box units");
    check(out.findElement(cable)->appearance.diameter == .005 &&
              out.findElement(cable)->appearance.metalness == .35,
          "cable settings");
    check(out.findElement(rod)->appearance.diameter == 0 && out.findElement(rod)->appearance.material == "paint",
          "mixed setting preservation");
    check(out.findBeamElement(beam)->appearance.material == "paint" &&
              out.findBeamElement(beam)->area == before.findBeamElement(beam)->area,
          "beam settings");
    check(out.findElement(membrane)->appearance.material == "rubber", "membrane settings");
    check(out.findElement(cable)->stiffness == before.findElement(cable)->stiffness, "stiffness change");
    check(m.findElement(cable)->appearance.material.isEmpty(), "dialog leaked");
    FormFindingResult frame;
    GuiModel preview;
    for (const auto &n : out.generalizedNodes())
        for (const auto &s : n.subnodes)
            frame.solvedSubnodeCoords[s.id] = s.preciseLocalCoord + Vector3(.1, .2, .3);
    check(buildPreviewModelFromResultFrame(out, frame, &preview), "playback frame");
    check(preview.findGeneralizedNode(body)->collision == out.findGeneralizedNode(body)->collision &&
              preview.findElement(membrane)->appearance == out.findElement(membrane)->appearance &&
              preview.findElement(cable)->appearance == out.findElement(cable)->appearance &&
              preview.findBeamElement(beam)->appearance == out.findBeamElement(beam)->appearance,
          "lost overrides during playback");
    proxy->setCurrentIndex(2);
    auto *radius = dialog.findChild<QDoubleSpinBox *>("proxyRadius");
    check(radius && radius->isVisible(), "sphere radius control");
    radius->setValue(80.);
    dialog.applyTo(copy);
    check(copy.findGeneralizedNode(body)->collision.shape == Shape::Sphere &&
              std::abs(copy.findGeneralizedNode(body)->collision.radius - .08) < 1.e-8,
          "sphere radius units");
    proxy->setCurrentIndex(0);
    filter->setCurrentIndex(0);
    sel->click();
    dialog.findChild<QPushButton *>("assetReset")->click();
    check(!dialog.changed(), "reset edits");
}
} // namespace

int main(int argc, char **argv) {
    QApplication app(argc, argv);
    gt::ui::UiScale::instance().initialize(app.primaryScreen());
    gt::ui::UiScale::instance().applyApplicationFont();
    app.setStyleSheet(gt::ui::UiScale::instance().globalStyleSheet());
    try {
        physics();
        editor();
        std::cout << "PASS\n";
    } catch (const std::exception &e) {
        std::cerr << "FAIL " << e.what() << "\n";
        return 1;
    }
    return 0;
}
