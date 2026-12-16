#include "model/GuiModel.h"
#include "model/MembranePatchBuilder.h"
#include "io/ProjectFileService.h"

#include <QCoreApplication>
#include <QJsonDocument>
#include <algorithm>
#include <cmath>
#include <iostream>
#include <map>

using namespace gt::model;
using gt::math::Vector3;

namespace {
int checks = 0;
int failures = 0;
void check(bool ok, const char* message) {
    ++checks;
    if (!ok) {
        ++failures;
        std::cout << "FAIL " << message << '\n';
    }
}
bool close(double a, double b) {
    return std::abs(a - b) <= 1.0e-11 * std::max({1.0e-12, std::abs(a), std::abs(b)});
}
int point(GuiModel& model, const Vector3& p) {
    const int owner = model.addSingleNodePrecise(QStringLiteral("Boundary point"), p);
    return model.findGeneralizedNode(owner)->subnodes.front().id;
}
int cable(GuiModel& model, int a, int b, int type, double E, double A, double rho) {
    const int id = model.addElement(QStringLiteral("Boundary cable"), a, b, type,
        QStringLiteral("Cable"), E * A, model.sequenceLengthPrecise({a, b}) * .95, 1234., rho / E);
    check(id > 0, "source cable created");
    check(model.updateElementMaterial(id, E, A, rho), "source material assigned");
    check(model.setLineElementSection(id, QStringLiteral("cable"), QStringLiteral("Custom cable"),
        QJsonObject{{"area", A}, {"label", "original section"}}), "source section assigned");
    return id;
}
void material(const Element& actual, const Element& source) {
    check(close(actual.area, source.area), "section area unchanged");
    check(close(actual.elasticModulus, source.elasticModulus), "elastic modulus unchanged");
    check(close(actual.density, source.density), "density unchanged");
    check(close(actual.stiffness, source.stiffness), "EA unchanged");
    check(close(actual.rhoOverE, source.rhoOverE), "rho/E unchanged");
    check(close(actual.forceValue, source.forceValue), "prescribed force unchanged");
    check(actual.analysisType == source.analysisType && actual.role == source.role, "type and role unchanged");
    check(actual.sectionLibraryKind == source.sectionLibraryKind && actual.sectionName == source.sectionName
        && actual.sectionParameters == source.sectionParameters, "section metadata unchanged");
}
bool create(GuiModel& model, const MembranePatchMesh& mesh, MembranePatchCreateResult& result) {
    QString error;
    const bool ok = MembranePatchBuilder::createPatch(model, mesh, 0, 1.0e6, 300., .3, false,
        0., 1.0e9, .001, 0., QStringLiteral("Material regression"), &result, &error);
    check(ok, "membrane patch created");
    if (!ok) std::cout << error.toStdString() << '\n';
    return ok;
}
void unequalSegments(int type, double E, double rho, bool preserve) {
    GuiModel model;
    const int a = point(model, {0, 0, 0});
    const int b = point(model, {10, 0, 0});
    const int c = point(model, {0, 5, 0});
    const int sourceId = cable(model, a, b, type, E, 3.14e-4, rho);
    const Element source = *model.findElement(sourceId);
    const int controlId = cable(model, b, c, 1, 7.0e10, 1.0e-4, 2700.);
    const Element control = *model.findElement(controlId);
    MembranePatchMesh mesh;
    mesh.nodes = {{{0, 0, 0}, a, true}, {{2, 0, 0}, 0, true}, {{10, 0, 0}, b, true}, {{0, 5, 0}, c, true}};
    mesh.triangles = {{0, 1, 3}, {1, 2, 3}};
    MembranePatchMesh::BoundaryPolyline boundary;
    boundary.startSubnodeId = a;
    boundary.endSubnodeId = b;
    boundary.sourceElementId = sourceId;
    boundary.meshNodeIndices = {0, 1, 2};
    boundary.preserveSourceElement = preserve;
    mesh.boundaryPolylines.push_back(boundary);
    MembranePatchCreateResult result;
    if (!create(model, mesh, result)) return;
    material(*model.findElement(controlId), control);
    if (preserve) {
        check(result.createdBoundaryElementIds.empty(), "preserved source not split");
        material(*model.findElement(sourceId), source);
        return;
    }
    check(result.createdBoundaryElementIds.size() == 2, "unequal boundary split into two pieces");
    double sumRest = 0.;
    double sumMass = 0.;
    for (int id : result.createdBoundaryElementIds) {
        const auto* child = model.findElement(id);
        check(child != nullptr, "created segment exists");
        if (!child) continue;
        material(*child, source);
        const double length = model.sequenceLengthPrecise(child->subnodeIds);
        if (type == 1) check(close(child->restLength, source.restLength * length / 10.), "original strain retained in unequal segments");
        check(child->membraneBoundarySegment && child->membraneBoundarySourceElementId == sourceId,
              "boundary provenance retained");
        sumRest += child->restLength;
        sumMass += child->density * child->area * length;
        std::cout << "SEGMENT type=" << type << " sourceE=" << E << " E=" << child->elasticModulus
                  << " sourceArea=" << source.area << " area=" << child->area
                  << " sourceDensity=" << rho << " density=" << child->density << '\n';
    }
    if (type == 1) check(close(sumRest, source.restLength), "rest lengths sum to original");
    check(close(sumMass, source.density * source.area * 10.), "mass conserved");
    const auto object = gt::io::ProjectFileService::modelObject(model);
    GuiModel reloaded;
    QString error;
    const bool loaded = gt::io::ProjectFileService::loadModelObject(object, reloaded, &error);
    check(loaded, "model round trip loads");
    if (loaded) for (int id : result.createdBoundaryElementIds) {
        const auto* child = reloaded.findElement(id);
        check(child != nullptr, "serialized segment exists");
        if (child) material(*child, source);
    }
}
void actualMeshWorkflow() {
    GuiModel model;
    const std::vector<int> ids{point(model, {0, 0, 0}), point(model, {10, 0, 0}),
                               point(model, {10, 6, 0}), point(model, {0, 6, 0})};
    std::vector<MembraneBoundaryEdgeInput> boundary;
    std::map<int, Element> sources;
    for (int i = 0; i < 4; ++i) {
        const int id = cable(model, ids[i], ids[(i + 1) % 4], i % 2, (1.0 + .2 * i) * 1.0e11,
                             (1.0 + i) * 1.0e-4, i == 0 ? 0. : 7850.);
        sources[id] = *model.findElement(id);
        MembraneBoundaryEdgeInput edge;
        edge.startSubnodeId = ids[i]; edge.endSubnodeId = ids[(i + 1) % 4]; edge.sourceElementId = id;
        boundary.push_back(edge);
    }
    MembranePatchMesh mesh;
    QString error;
    const bool built = MembranePatchBuilder::buildMesh(model, boundary, {3}, &mesh, &error);
    check(built, "real existing mesher builds patch");
    if (!built) { std::cout << error.toStdString() << '\n'; return; }
    MembranePatchCreateResult result;
    if (!create(model, mesh, result)) return;
    check(result.createdBoundaryElementIds.size() > 4, "real mesh subdivides boundary cables");
    for (int id : result.createdBoundaryElementIds) {
        const auto* child = model.findElement(id);
        const auto source = child ? sources.find(child->membraneBoundarySourceElementId) : sources.end();
        check(source != sources.end(), "real split refers to original cable");
        if (source != sources.end()) material(*child, source->second);
    }
}
}

int main(int argc, char** argv) {
    QCoreApplication app(argc, argv);
    unequalSegments(1, 1.6e11, 7850., false);
    unequalSegments(0, 1.0e11, 7850., false);
    unequalSegments(1, 7.0e10, 0., false);
    unequalSegments(1, 2.06e11, 7850., false);
    unequalSegments(1, 1.6e11, 7850., true);
    actualMeshWorkflow();
    std::cout << "RESULT checks=" << checks << " failures=" << failures << std::endl;
    return failures ? 1 : 0;
}
