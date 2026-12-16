// Batch membrane creation over many closed loops (MembranePatchBatch): the batch must build the
// same model as creating the patches one by one, without per-loop whole-model rescans, and
// boundary beam groups must stay beam groups.
// Build and run (rebuild general_tensegrity_native first):
//   python tests/run_solid_modeling_integration_tests.py --source tests/MembraneBatchCreationTests.cpp
//          --work-dir <dir>
#include "model/GuiModel.h"
#include "model/MembranePatchBuilder.h"

#include <QCoreApplication>
#include <QElapsedTimer>
#include <QStringList>

#include <cmath>
#include <iostream>
#include <map>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

using namespace gt::model;
using gt::math::Vector3;

namespace {

int checks = 0;
void check(bool ok, const std::string& message) {
    ++checks;
    if (!ok) {
        throw std::runtime_error(message);
    }
}

// One square loop of the grid: its four edges as (source cable or beam, start, end).
struct LoopEdge {
    bool beam = false;
    int sourceId = 0;
    int a = 0;
    int b = 0;
};

struct Grid {
    GuiModel model;
    std::vector<std::vector<LoopEdge>> loops;
};

// n x n squares sharing their edges; with beams, every third row of x-edges is a beam. The z
// offsets make the patches non-planar.
Grid makeGrid(int n, bool withBeams) {
    Grid grid;
    GuiModel& model = grid.model;
    std::vector<int> subnode((n + 1) * (n + 1));
    auto at = [n](int i, int j) { return i * (n + 1) + j; };
    for (int i = 0; i <= n; ++i) {
        for (int j = 0; j <= n; ++j) {
            const double z = 0.3 * std::sin(0.9 * i) * std::cos(0.7 * j);
            const int owner = model.addSingleNodePrecise(QStringLiteral("node"), Vector3(i, 1.3 * j, z));
            subnode[at(i, j)] = model.findGeneralizedNode(owner)->subnodes.front().id;
        }
    }
    std::vector<LoopEdge> xEdge(n * (n + 1)), yEdge(n * (n + 1));
    for (int i = 0; i < n; ++i) {
        for (int j = 0; j <= n; ++j) {
            const int a = subnode[at(i, j)], b = subnode[at(i + 1, j)];
            LoopEdge edge{withBeams && j % 3 == 0, 0, a, b};
            edge.sourceId = edge.beam
                                ? model.addBeamElement(QStringLiteral("beam"), a, b, 2.0e11, 1.0e-3, 1.0e-6, 1.0e-6, 1.0e-6, 7850.0, 0.3, true)
                                : model.addElement(QStringLiteral("cable"), {a, b}, 1, QStringLiteral("Cable"), 1000.0, 1.0, 0.0, 1.0e-7);
            xEdge[i * (n + 1) + j] = edge;
        }
    }
    for (int i = 0; i <= n; ++i) {
        for (int j = 0; j < n; ++j) {
            const int a = subnode[at(i, j)], b = subnode[at(i, j + 1)];
            yEdge[i * n + j] = {false, model.addElement(QStringLiteral("cable"), {a, b}, 1, QStringLiteral("Cable"), 1000.0, 1.0, 0.0, 0.0), a, b};
        }
    }
    for (int i = 0; i < n; ++i) {
        for (int j = 0; j < n; ++j) {
            const LoopEdge bottom = xEdge[i * (n + 1) + j];
            const LoopEdge right = yEdge[(i + 1) * n + j];
            const LoopEdge top = xEdge[i * (n + 1) + j + 1];
            const LoopEdge left = yEdge[i * n + j];
            grid.loops.push_back({bottom, right, {top.beam, top.sourceId, top.b, top.a}, {left.beam, left.sourceId, left.b, left.a}});
        }
    }
    return grid;
}

// Sources split by earlier patches; a batch removes them only in finishBatch().
struct Replaced {
    std::set<int> elements;
    std::set<int> beams;
};

// Boundary input for a loop as the creation window builds it: an edge replaced by an earlier
// patch is followed through its segments.
std::vector<MembraneBoundaryEdgeInput> boundaryInput(const GuiModel& model, const std::vector<LoopEdge>& loop,
                                                     const Replaced& replaced) {
    std::vector<MembraneBoundaryEdgeInput> edges;
    for (const LoopEdge& edge : loop) {
        const bool present = edge.beam
                                 ? model.findBeamElement(edge.sourceId) != nullptr && !replaced.beams.contains(edge.sourceId)
                                 : model.findElement(edge.sourceId) != nullptr && !replaced.elements.contains(edge.sourceId);
        if (present || edge.beam) {
            MembraneBoundaryEdgeInput input;
            input.startSubnodeId = edge.a;
            input.endSubnodeId = edge.b;
            input.chainSubnodeIds = {edge.a, edge.b};
            (edge.beam ? input.sourceBeamElementId : input.sourceElementId) = present ? edge.sourceId : 0;
            edges.push_back(input);
            continue;
        }
        std::vector<const Element*> segments;
        for (const Element& element : model.elements()) {
            if (element.membraneBoundarySegment && element.membraneBoundarySourceElementId == edge.sourceId) {
                segments.push_back(&element);
            }
        }
        int current = edge.a;
        while (current != edge.b) {
            bool advanced = false;
            for (const Element*& segment : segments) {
                if (segment == nullptr) continue;
                const int front = segment->subnodeIds.front(), back = segment->subnodeIds.back();
                if (front != current && back != current) continue;
                const int next = front == current ? back : front;
                MembraneBoundaryEdgeInput input;
                input.startSubnodeId = current;
                input.endSubnodeId = next;
                input.chainSubnodeIds = {current, next};
                input.sourceElementId = segment->id;
                edges.push_back(input);
                current = next;
                segment = nullptr;
                advanced = true;
                break;
            }
            check(advanced, "replaced edge is covered by its segments");
        }
    }
    return edges;
}

void createLoops(Grid& grid, MembranePatchBatch* batch, int divisions = 2) {
    Replaced replaced;
    for (const auto& loop : grid.loops) {
        const auto edges = boundaryInput(grid.model, loop, replaced);
        MembranePatchMesh mesh;
        QString error;
        check(MembranePatchBuilder::buildMesh(grid.model, edges, {divisions}, &mesh, &error, batch),
              "loop is meshed: " + error.toStdString());
        MembranePatchCreateResult created;
        check(MembranePatchBuilder::createPatch(grid.model, mesh, 1, 1.0e5, 100.0, 0.3, true, 1.0e-6, 1.0e9,
                                                1.0e-3, 1000.0, QStringLiteral("膜片"), &created, &error, batch),
              "patch is created: " + error.toStdString());
        check(!created.createdMembraneElementIds.empty(), "patch has triangles");
        replaced.elements.insert(created.replacedBoundaryElementIds.begin(), created.replacedBoundaryElementIds.end());
        replaced.beams.insert(created.replacedBoundaryBeamElementIds.begin(), created.replacedBoundaryBeamElementIds.end());
    }
    MembranePatchBuilder::finishBatch(grid.model, batch);
}

QString ids(const std::vector<int>& values) {
    QStringList parts;
    for (int value : values) parts.push_back(QString::number(value));
    return parts.join(QLatin1Char(','));
}

// Group ids are left out with beams: setElementGroups() renumbers beam groups that collide
// with new element group ids, so the numbering depends on how groups are added.
QString dump(const GuiModel& model, bool groupIds) {
    QStringList lines;
    const auto num = [](double value) { return QString::number(value, 'g', 15); };
    for (const GeneralizedNode& node : model.generalizedNodes()) {
        for (const Subnode& s : node.subnodes) {
            lines << QStringLiteral("N %1 %2 %3 %4 %5 %6 %7 %8").arg(node.id).arg(node.name).arg(s.id).arg(s.active)
                         .arg(num(s.preciseLocalCoord.x()), num(s.preciseLocalCoord.y()), num(s.preciseLocalCoord.z()))
                         .arg(node.rotationalDofsEnabled);
        }
    }
    for (const Element& e : model.elements()) {
        lines << QStringLiteral("E %1 %2 %3 %4 %5 %6 %7 %8 %9").arg(e.id).arg(e.name, e.role, ids(e.subnodeIds))
                     .arg(num(e.restLength), num(e.rhoOverE), num(e.referenceMetric[0]))
                     .arg(e.membraneBoundarySegment)
                     .arg(e.membraneBoundarySourceElementId);
    }
    for (const BeamElement& b : model.beamElements()) {
        lines << QStringLiteral("B %1 %2 %3 %4").arg(b.id).arg(b.name).arg(b.startSubnodeId).arg(b.endSubnodeId);
    }
    for (const PointLoad& l : model.loads()) {
        lines << QStringLiteral("L %1 %2 %3").arg(l.id).arg(l.targetSubnodeId).arg(num(l.preciseForce.z()));
    }
    for (const ItemGroup& g : model.nodeGroups()) lines << QStringLiteral("NG %1 %2 %3").arg(groupIds ? g.id : 0).arg(g.name, ids(g.memberIds));
    for (const ItemGroup& g : model.elementGroups()) {
        lines << QStringLiteral("EG %1 %2 %3 %4").arg(groupIds ? g.id : 0).arg(g.name, g.objectType, ids(g.memberIds));
    }
    return lines.join(QLatin1Char('\n'));
}

// A batch inside one bulk scope must give exactly the model the patch-by-patch path gives.
void batchMatchesPatchByPatch(bool withBeams) {
    const std::string label = withBeams ? "cable+beam grid" : "cable grid";
    Grid single = makeGrid(5, withBeams);
    createLoops(single, nullptr);

    Grid batched = makeGrid(5, withBeams);
    {
        auto bulk = batched.model.beginBulkMutation();
        MembranePatchBatch batch;
        createLoops(batched, &batch);
    }
    const QString expected = dump(single.model, !withBeams);
    const QString actual = dump(batched.model, !withBeams);
    if (expected != actual) {
        const QStringList a = expected.split(QLatin1Char('\n')), b = actual.split(QLatin1Char('\n'));
        for (int i = 0; i < std::min(a.size(), b.size()); ++i) {
            if (a[i] != b[i]) {
                std::cerr << "patch-by-patch: " << a[i].toStdString() << "\nbatch:          " << b[i].toStdString() << '\n';
                break;
            }
        }
    }
    check(expected == actual, label + ": batch builds the same model as patch-by-patch creation");
}

void boundaryBeamGroupsStayBeamGroups() {
    Grid grid = makeGrid(3, true);
    createLoops(grid, nullptr);
    int beamGroups = 0;
    for (const ItemGroup& group : grid.model.elementGroups()) {
        if (group.name.endsWith(QStringLiteral("Boundary Beams"))) {
            check(group.objectType == QStringLiteral("beam"), "boundary beam group keeps its beam type");
            for (int id : group.memberIds) check(grid.model.findBeamElement(id) != nullptr, "beam group lists beams");
            ++beamGroups;
        }
    }
    // Rows 0 and 3 are beams: each patch on row 0 or 2 replaces one beam edge.
    check(beamGroups == 6, "one boundary beam group per patch that split a beam (got " + std::to_string(beamGroups) + ")");
}

// The division count is per boundary cable: the grid's 1.0 and 1.3 sides are both within the
// rounding range of the loop's average, so each cable ends up in exactly `divisions` pieces.
// (The sampler used ceil, so a side slightly longer than average got one piece more: division 1
// gave the 1.3 sides two pieces.)
void divisionCountIsPerCable() {
    for (int divisions : {1, 2, 3}) {
        Grid grid = makeGrid(4, false);
        {
            auto bulk = grid.model.beginBulkMutation();
            MembranePatchBatch batch;
            createLoops(grid, &batch, divisions);
        }
        std::map<int, int> piecesBySource;
        for (const Element& element : grid.model.elements()) {
            if (element.membraneBoundarySegment) ++piecesBySource[element.membraneBoundarySourceElementId];
        }
        check(piecesBySource.size() == 40, "every grid cable became a membrane boundary");
        for (const auto& [source, pieces] : piecesBySource) {
            check(pieces == divisions, "division " + std::to_string(divisions) + ": cable " + std::to_string(source)
                                           + " is in " + std::to_string(pieces) + " pieces");
        }
    }
}

void manyLoopsAreNotQuadratic() {
    // 20 x 20 loops took ~53 s before the batch (whole-model scans per boundary segment).
    Grid grid = makeGrid(20, false);
    QElapsedTimer timer;
    timer.start();
    {
        auto bulk = grid.model.beginBulkMutation();
        MembranePatchBatch batch;
        createLoops(grid, &batch, 4);
    }
    const qint64 elapsedMs = timer.elapsed();
    int membranes = 0;
    for (const Element& element : grid.model.elements()) membranes += isMembraneElement(element) ? 1 : 0;
    check(membranes > 400 * 40, "400 loops are meshed (" + std::to_string(membranes) + " triangles)");
    check(elapsedMs < 10000, "400 loops build in under 10 s (took " + std::to_string(elapsedMs) + " ms)");
    std::cout << "400 loops: " << membranes << " membranes in " << elapsedMs << " ms\n";
}

} // namespace

int main(int argc, char** argv) {
    QCoreApplication app(argc, argv);
    try {
        batchMatchesPatchByPatch(false);
        batchMatchesPatchByPatch(true);
        boundaryBeamGroupsStayBeamGroups();
        divisionCountIsPerCable();
        manyLoopsAreNotQuadratic();
    } catch (const std::exception& exception) {
        std::cerr << "FAILED: " << exception.what() << '\n';
        return 1;
    }
    std::cout << "membrane batch creation tests passed (" << checks << " checks)\n";
    return 0;
}
