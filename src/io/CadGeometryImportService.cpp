#include "io/CadGeometryImportService.h"

#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QHash>
#include <QTemporaryDir>
#include <QtGlobal>

#include <algorithm>
#include <cstddef>
#include <cmath>
#include <limits>
#include <vector>

#ifdef GT_HAS_OPENCASCADE
#include <Bnd_Box.hxx>
#include <BRepBndLib.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <BRepClass3d_SolidClassifier.hxx>
#include <BRepExtrema_DistShapeShape.hxx>
#include <BRepMesh_IncrementalMesh.hxx>
#include <BRep_Tool.hxx>
#include <Geom_Curve.hxx>
#include <Geom_Line.hxx>
#include <IFSelect_ReturnStatus.hxx>
#include <IGESControl_Reader.hxx>
#include <Poly_Triangulation.hxx>
#include <Standard_Failure.hxx>
#include <TopAbs_ShapeEnum.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Shape.hxx>
#include <TopoDS_Solid.hxx>
#include <TopoDS_Vertex.hxx>
#include <TopLoc_Location.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#endif

namespace {

constexpr double kDefaultElasticModulus = 2.06e11;
constexpr double kDefaultArea = 1.0e-4;
constexpr double kDefaultDensity = 7850.0;
constexpr double kPointTolerance = 1.0e-7;
constexpr double kEndpointSnapTolerance = 1.0e-3;

gt::math::Vector3 toVec3(double x, double y, double z) {
    return gt::math::Vector3(x, y, z);
}

QVector3D toQVector3D(const gt::math::Vector3& value) {
    return QVector3D(static_cast<float>(value(0)),
                     static_cast<float>(value(1)),
                     static_cast<float>(value(2)));
}

double distanceSquared(const gt::math::Vector3& a, const gt::math::Vector3& b) {
    return (a - b).squaredNorm();
}

QString fallbackName(const QString& prefix, int id) {
    return QStringLiteral("%1 %2").arg(prefix).arg(id);
}

struct PointRegistry {
    struct Entry {
        gt::math::Vector3 point = gt::math::Vector3::Zero();
        int subnodeId = 0;
    };

    std::vector<gt::model::GeneralizedNode>* nodes = nullptr;
    QHash<QString, int> keyToSubnodeId;
    std::vector<Entry> entries;
    int nextNodeId = 1;
    int nextSubnodeId = 1;

    QString keyFor(const gt::math::Vector3& point) const {
        const double scale = 1.0 / kPointTolerance;
        return QStringLiteral("%1,%2,%3")
            .arg(std::llround(point(0) * scale))
            .arg(std::llround(point(1) * scale))
            .arg(std::llround(point(2) * scale));
    }

    int findExistingSubnode(const gt::math::Vector3& point) {
        const QString key = keyFor(point);
        const auto existing = keyToSubnodeId.constFind(key);
        if (existing != keyToSubnodeId.constEnd()) {
            return existing.value();
        }
        const double snapTolerance2 = kEndpointSnapTolerance * kEndpointSnapTolerance;
        for (const Entry& entry : entries) {
            if (entry.subnodeId > 0 && distanceSquared(point, entry.point) <= snapTolerance2) {
                keyToSubnodeId.insert(key, entry.subnodeId);
                return entry.subnodeId;
            }
        }
        return 0;
    }

    int createSingleNode(const gt::math::Vector3& point, const QString& namePrefix) {
        const int existingSubnodeId = findExistingSubnode(point);
        if (existingSubnodeId > 0) {
            return existingSubnodeId;
        }

        gt::model::Subnode subnode;
        subnode.id = nextSubnodeId++;
        subnode.name = QStringLiteral("S1");
        subnode.preciseLocalCoord = point;
        subnode.localCoord = toQVector3D(point);
        subnode.active = true;

        gt::model::GeneralizedNode node;
        node.id = nextNodeId++;
        node.name = fallbackName(namePrefix, node.id);
        node.kind = QStringLiteral("Single node");
        node.rotationalDofsEnabled = false;
        node.subnodes.push_back(subnode);
        nodes->push_back(std::move(node));

        keyToSubnodeId.insert(keyFor(point), subnode.id);
        entries.push_back(Entry{point, subnode.id});
        return subnode.id;
    }

    int createSubnodeOnExistingNode(std::size_t nodeIndex, const gt::math::Vector3& point) {
        const int existingSubnodeId = findExistingSubnode(point);
        if (existingSubnodeId > 0) {
            return existingSubnodeId;
        }
        if (nodes == nullptr || nodeIndex >= nodes->size()) {
            return 0;
        }

        gt::model::GeneralizedNode& node = (*nodes)[nodeIndex];
        gt::model::Subnode subnode;
        subnode.id = nextSubnodeId++;
        subnode.name = QStringLiteral("S%1").arg(node.subnodes.size() + 1);
        subnode.preciseLocalCoord = point;
        subnode.localCoord = toQVector3D(point);
        subnode.active = true;
        node.subnodes.push_back(subnode);
        node.candidatePoints.push_back(subnode.localCoord);
        node.selectedAnchorMask.push_back(true);

        registerExisting(point, subnode.id);
        return subnode.id;
    }

    void registerExisting(const gt::math::Vector3& point, int subnodeId) {
        if (subnodeId <= 0) {
            return;
        }
        keyToSubnodeId.insert(keyFor(point), subnodeId);
        entries.push_back(Entry{point, subnodeId});
    }
};

#ifdef GT_HAS_OPENCASCADE

bool containsNonAscii(const QString& value) {
    for (const QChar ch : value) {
        if (ch.unicode() > 0x7f) {
            return true;
        }
    }
    return false;
}

bool prepareOcctReadablePath(const QString& filePath,
                             QTemporaryDir* temporaryDirectory,
                             QString* readablePath,
                             QString* errorMessage) {
    if (readablePath == nullptr || temporaryDirectory == nullptr) {
        return false;
    }

    const QFileInfo sourceInfo(filePath);
    const QString absolutePath = sourceInfo.absoluteFilePath();
    if (!containsNonAscii(absolutePath)) {
        *readablePath = absolutePath;
        return true;
    }

    if (!sourceInfo.exists() || !sourceInfo.isFile()) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("CAD file does not exist: %1").arg(absolutePath);
        }
        return false;
    }

    if (!temporaryDirectory->isValid()) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("Failed to create temporary directory for CAD import.");
        }
        return false;
    }

    const QString suffix = sourceInfo.suffix().isEmpty()
                               ? QStringLiteral("igs")
                               : sourceInfo.suffix().toLower();
    const QString temporaryPath = temporaryDirectory->filePath(QStringLiteral("cgcs_cad_import.%1").arg(suffix));
    QFile::remove(temporaryPath);
    if (!QFile::copy(absolutePath, temporaryPath)) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("Failed to copy CAD file to temporary ASCII path for OpenCASCADE import.");
        }
        return false;
    }

    *readablePath = QDir::toNativeSeparators(temporaryPath);
    return true;
}

gt::math::Vector3 gpPointToVec3(const gp_Pnt& point, double unitScale) {
    return toVec3(point.X() * unitScale, point.Y() * unitScale, point.Z() * unitScale);
}

gp_Pnt vec3ToGpPoint(const gt::math::Vector3& point, double unitScale) {
    const double safeScale = unitScale > 0.0 ? unitScale : 1.0;
    return gp_Pnt(point(0) / safeScale, point(1) / safeScale, point(2) / safeScale);
}

double lengthOfEdge(const TopoDS_Edge& edge, double unitScale) {
    TopoDS_Vertex v1;
    TopoDS_Vertex v2;
    TopExp::Vertices(edge, v1, v2);
    if (v1.IsNull() || v2.IsNull()) {
        return 0.0;
    }
    const gp_Pnt p1 = BRep_Tool::Pnt(v1);
    const gp_Pnt p2 = BRep_Tool::Pnt(v2);
    const double dx = (p2.X() - p1.X()) * unitScale;
    const double dy = (p2.Y() - p1.Y()) * unitScale;
    const double dz = (p2.Z() - p1.Z()) * unitScale;
    return std::sqrt(dx * dx + dy * dy + dz * dz);
}

bool isStandaloneLinearEdge(const TopoDS_Edge& edge) {
    Standard_Real first = 0.0;
    Standard_Real last = 0.0;
    Handle(Geom_Curve) curve = BRep_Tool::Curve(edge, first, last);
    if (curve.IsNull()) {
        return true;
    }
    return curve->IsKind(STANDARD_TYPE(Geom_Line));
}

void collectMeshFromShape(const TopoDS_Shape& shape,
                          double unitScale,
                          std::vector<QVector3D>* meshVertices,
                          std::vector<std::array<int, 3>>* meshFaces) {
    QHash<QString, int> vertexIndexByKey;
    auto keyFor = [](const gt::math::Vector3& point) {
        const double scale = 1.0 / kPointTolerance;
        return QStringLiteral("%1,%2,%3")
            .arg(std::llround(point(0) * scale))
            .arg(std::llround(point(1) * scale))
            .arg(std::llround(point(2) * scale));
    };
    auto addVertex = [&](const gt::math::Vector3& point) {
        const QString key = keyFor(point);
        const auto existing = vertexIndexByKey.constFind(key);
        if (existing != vertexIndexByKey.constEnd()) {
            return existing.value();
        }
        const int index = static_cast<int>(meshVertices->size());
        meshVertices->push_back(toQVector3D(point));
        vertexIndexByKey.insert(key, index);
        return index;
    };

    for (TopExp_Explorer faceExplorer(shape, TopAbs_FACE); faceExplorer.More(); faceExplorer.Next()) {
        const TopoDS_Face face = TopoDS::Face(faceExplorer.Current());
        TopLoc_Location location;
        Handle(Poly_Triangulation) triangulation = BRep_Tool::Triangulation(face, location);
        if (triangulation.IsNull()) {
            continue;
        }

        const gp_Trsf transform = location.Transformation();
        const bool reversed = face.Orientation() == TopAbs_REVERSED;
        for (Standard_Integer triIdx = 1; triIdx <= triangulation->NbTriangles(); ++triIdx) {
            Standard_Integer n1 = 0;
            Standard_Integer n2 = 0;
            Standard_Integer n3 = 0;
            triangulation->Triangle(triIdx).Get(n1, n2, n3);
            gp_Pnt p1 = triangulation->Node(n1).Transformed(transform);
            gp_Pnt p2 = triangulation->Node(n2).Transformed(transform);
            gp_Pnt p3 = triangulation->Node(n3).Transformed(transform);
            const int i1 = addVertex(gpPointToVec3(p1, unitScale));
            const int i2 = addVertex(gpPointToVec3(p2, unitScale));
            const int i3 = addVertex(gpPointToVec3(p3, unitScale));
            if (i1 == i2 || i2 == i3 || i3 == i1) {
                continue;
            }
            meshFaces->push_back(reversed ? std::array<int, 3>{i1, i3, i2}
                                          : std::array<int, 3>{i1, i2, i3});
        }
    }
}

void collectShapeVertices(const TopoDS_Shape& shape,
                          double unitScale,
                          std::vector<gt::math::Vector3>* vertices) {
    QHash<QString, bool> seen;
    auto keyFor = [](const gt::math::Vector3& point) {
        const double scale = 1.0 / kPointTolerance;
        return QStringLiteral("%1,%2,%3")
            .arg(std::llround(point(0) * scale))
            .arg(std::llround(point(1) * scale))
            .arg(std::llround(point(2) * scale));
    };
    for (TopExp_Explorer vertexExplorer(shape, TopAbs_VERTEX); vertexExplorer.More(); vertexExplorer.Next()) {
        const TopoDS_Vertex vertex = TopoDS::Vertex(vertexExplorer.Current());
        const gt::math::Vector3 point = gpPointToVec3(BRep_Tool::Pnt(vertex), unitScale);
        const QString key = keyFor(point);
        if (seen.contains(key)) {
            continue;
        }
        seen.insert(key, true);
        vertices->push_back(point);
    }
}

TopTools_IndexedMapOfShape collectFaceEdges(const TopoDS_Shape& shape) {
    TopTools_IndexedMapOfShape faceEdges;
    for (TopExp_Explorer faceExplorer(shape, TopAbs_FACE); faceExplorer.More(); faceExplorer.Next()) {
        TopExp::MapShapes(faceExplorer.Current(), TopAbs_EDGE, faceEdges);
    }
    return faceEdges;
}

struct ImportedRigidShape {
    std::size_t nodeIndex = 0;
    TopoDS_Shape shape;
    Bnd_Box snapBox;
    bool solid = false;
};

ImportedRigidShape makeImportedRigidShape(std::size_t nodeIndex,
                                           const TopoDS_Shape& shape,
                                           bool solid,
                                           double unitScale) {
    ImportedRigidShape rigidShape;
    rigidShape.nodeIndex = nodeIndex;
    rigidShape.shape = shape;
    rigidShape.solid = solid;
    if (!shape.IsNull()) {
        BRepBndLib::Add(shape, rigidShape.snapBox);
        const double toleranceInCadUnits =
            kEndpointSnapTolerance / std::max(unitScale, std::numeric_limits<double>::epsilon());
        rigidShape.snapBox.Enlarge(toleranceInCadUnits);
    }
    return rigidShape;
}

bool endpointMatchDistance(const ImportedRigidShape& rigidShape,
                           const gt::math::Vector3& point,
                           double unitScale,
                           double* distanceOut) {
    if (distanceOut == nullptr || rigidShape.shape.IsNull()) {
        return false;
    }

    const double toleranceInCadUnits = kEndpointSnapTolerance / std::max(unitScale, std::numeric_limits<double>::epsilon());
    const gp_Pnt cadPoint = vec3ToGpPoint(point, unitScale);
    if (!rigidShape.snapBox.IsVoid() && rigidShape.snapBox.IsOut(cadPoint)) {
        return false;
    }

    if (rigidShape.solid && rigidShape.shape.ShapeType() == TopAbs_SOLID) {
        BRepClass3d_SolidClassifier classifier(TopoDS::Solid(rigidShape.shape));
        classifier.Perform(cadPoint, toleranceInCadUnits);
        const TopAbs_State state = classifier.State();
        if (state == TopAbs_IN || state == TopAbs_ON) {
            *distanceOut = 0.0;
            return true;
        }
    }

    const TopoDS_Vertex pointVertex = BRepBuilderAPI_MakeVertex(cadPoint);
    BRepExtrema_DistShapeShape distance(pointVertex, rigidShape.shape);
    distance.Perform();
    if (!distance.IsDone()) {
        return false;
    }
    const double value = distance.Value();
    if (value <= toleranceInCadUnits) {
        *distanceOut = value;
        return true;
    }
    return false;
}

int resolveCadEndpointSubnode(PointRegistry& registry,
                              const std::vector<ImportedRigidShape>& rigidShapes,
                              const gt::math::Vector3& point,
                              double unitScale) {
    const int existingSubnodeId = registry.findExistingSubnode(point);
    if (existingSubnodeId > 0) {
        return existingSubnodeId;
    }

    std::size_t bestNodeIndex = 0;
    double bestDistance = std::numeric_limits<double>::max();
    bool foundRigidMatch = false;
    for (const ImportedRigidShape& rigidShape : rigidShapes) {
        double distance = 0.0;
        if (!endpointMatchDistance(rigidShape, point, unitScale, &distance)) {
            continue;
        }
        if (!foundRigidMatch || distance < bestDistance) {
            foundRigidMatch = true;
            bestDistance = distance;
            bestNodeIndex = rigidShape.nodeIndex;
        }
    }

    if (foundRigidMatch) {
        const int subnodeId = registry.createSubnodeOnExistingNode(bestNodeIndex, point);
        if (subnodeId > 0) {
            return subnodeId;
        }
    }

    return registry.createSingleNode(point, QStringLiteral("CAD 点"));
}

#endif

} // namespace

namespace gt::io {

bool CadGeometryImportService::loadGuiModel(const QString& filePath,
                                            gt::model::GuiModel& guiModel,
                                            QString* errorMessage,
                                            const LoadProgressCallback& progressCallback) {
#ifndef GT_HAS_OPENCASCADE
    Q_UNUSED(filePath);
    Q_UNUSED(guiModel);
    Q_UNUSED(progressCallback);
    if (errorMessage != nullptr) {
        *errorMessage = QStringLiteral("CAD import requires OpenCASCADE, but this build was not compiled with OpenCASCADE support.");
    }
    return false;
#else
    const QString lowerPath = filePath.toLower();
    if (!lowerPath.endsWith(QStringLiteral(".igs")) && !lowerPath.endsWith(QStringLiteral(".iges"))) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("Only IGES files (*.igs, *.iges) are supported by the current CAD importer.");
        }
        return false;
    }

    const auto reportProgress = [&progressCallback](int value, const QString& message) {
        if (progressCallback) {
            progressCallback(value, 100, message);
        }
    };
    try {
        reportProgress(5, QStringLiteral("Reading IGES file..."));
        QTemporaryDir temporaryDirectory;
        QString occtReadablePath;
        if (!prepareOcctReadablePath(filePath, &temporaryDirectory, &occtReadablePath, errorMessage)) {
            return false;
        }

        IGESControl_Reader reader;
        const IFSelect_ReturnStatus status = reader.ReadFile(occtReadablePath.toLocal8Bit().constData());
        if (status != IFSelect_RetDone) {
            if (errorMessage != nullptr) {
                *errorMessage = QStringLiteral("OpenCASCADE failed to read IGES file.");
            }
            return false;
        }

        reportProgress(30, QStringLiteral("Transferring IGES shapes..."));
        reader.TransferRoots();
        const TopoDS_Shape rootShape = reader.OneShape();
        if (rootShape.IsNull()) {
            if (errorMessage != nullptr) {
                *errorMessage = QStringLiteral("IGES file does not contain a readable shape.");
            }
            return false;
        }

        const double unitScale = 0.001; // AutoCAD IGES test files are in MM; convert to CGCS SI metres.
        reportProgress(55, QStringLiteral("Meshing CAD faces..."));
        BRepMesh_IncrementalMesh mesh(rootShape, 0.02, false, 0.5, true);
        mesh.Perform();
        reportProgress(80, QStringLiteral("Building model..."));

        std::vector<gt::model::GeneralizedNode> nodes;
        std::vector<gt::model::Element> elements;
        std::vector<gt::model::ItemGroup> nodeGroups;
        std::vector<gt::model::ItemGroup> elementGroups;

        PointRegistry registry;
        registry.nodes = &nodes;
        std::vector<ImportedRigidShape> importedRigidShapes;

        int rigidCount = 0;
        int meshFaceCount = 0;
        for (TopExp_Explorer solidExplorer(rootShape, TopAbs_SOLID); solidExplorer.More(); solidExplorer.Next()) {
            const TopoDS_Shape solid = solidExplorer.Current();
            std::vector<QVector3D> meshVertices;
            std::vector<std::array<int, 3>> meshFaces;
            collectMeshFromShape(solid, unitScale, &meshVertices, &meshFaces);
            if (meshVertices.empty() || meshFaces.empty()) {
                continue;
            }

            gt::model::GeneralizedNode node;
            node.id = registry.nextNodeId++;
            node.name = fallbackName(QStringLiteral("CAD 刚体"), node.id);
            node.kind = QStringLiteral("Rigid body");
            node.rotationalDofsEnabled = true;
            node.meshVertices = std::move(meshVertices);
            node.meshFaces = std::move(meshFaces);

            std::vector<gt::math::Vector3> vertexPoints;
            collectShapeVertices(solid, unitScale, &vertexPoints);
            for (const gt::math::Vector3& point : vertexPoints) {
                gt::model::Subnode subnode;
                subnode.id = registry.nextSubnodeId++;
                subnode.name = QStringLiteral("S%1").arg(node.subnodes.size() + 1);
                subnode.preciseLocalCoord = point;
                subnode.localCoord = toQVector3D(point);
                subnode.active = true;
                node.subnodes.push_back(subnode);
                registry.registerExisting(point, subnode.id);
            }

            if (node.subnodes.empty()) {
                gt::model::Subnode subnode;
                subnode.id = registry.nextSubnodeId++;
                subnode.name = QStringLiteral("S1");
                subnode.preciseLocalCoord = gt::math::Vector3::Zero();
                subnode.localCoord = QVector3D(0.0f, 0.0f, 0.0f);
                subnode.active = false;
                node.subnodes.push_back(subnode);
            }

            node.candidatePoints.reserve(node.subnodes.size());
            for (const auto& subnode : node.subnodes) {
                node.candidatePoints.push_back(subnode.localCoord);
            }
            node.selectedAnchorMask.assign(node.subnodes.size(), true);

            meshFaceCount += static_cast<int>(node.meshFaces.size());
            const std::size_t nodeIndex = nodes.size();
            nodes.push_back(std::move(node));
            importedRigidShapes.push_back(makeImportedRigidShape(nodeIndex, solid, true, unitScale));
            ++rigidCount;
        }

        if (rigidCount == 0) {
            for (TopExp_Explorer shellExplorer(rootShape, TopAbs_SHELL); shellExplorer.More(); shellExplorer.Next()) {
                const TopoDS_Shape shell = shellExplorer.Current();
                std::vector<QVector3D> meshVertices;
                std::vector<std::array<int, 3>> meshFaces;
                collectMeshFromShape(shell, unitScale, &meshVertices, &meshFaces);
                if (meshVertices.empty() || meshFaces.empty()) {
                    continue;
                }
                gt::model::GeneralizedNode node;
                node.id = registry.nextNodeId++;
                node.name = fallbackName(QStringLiteral("CAD 壳刚体"), node.id);
                node.kind = QStringLiteral("Rigid body");
                node.rotationalDofsEnabled = true;
                node.meshVertices = std::move(meshVertices);
                node.meshFaces = std::move(meshFaces);
                std::vector<gt::math::Vector3> vertexPoints;
                collectShapeVertices(shell, unitScale, &vertexPoints);
                for (const gt::math::Vector3& point : vertexPoints) {
                    gt::model::Subnode subnode;
                    subnode.id = registry.nextSubnodeId++;
                    subnode.name = QStringLiteral("S%1").arg(node.subnodes.size() + 1);
                    subnode.preciseLocalCoord = point;
                    subnode.localCoord = toQVector3D(point);
                    subnode.active = true;
                    node.subnodes.push_back(subnode);
                    registry.registerExisting(point, subnode.id);
                }
                node.candidatePoints.reserve(node.subnodes.size());
                for (const auto& subnode : node.subnodes) {
                    node.candidatePoints.push_back(subnode.localCoord);
                }
                node.selectedAnchorMask.assign(node.subnodes.size(), true);
                meshFaceCount += static_cast<int>(node.meshFaces.size());
                const std::size_t nodeIndex = nodes.size();
                nodes.push_back(std::move(node));
                importedRigidShapes.push_back(makeImportedRigidShape(nodeIndex, shell, false, unitScale));
                ++rigidCount;
            }
        }

        if (rigidCount == 0) {
            for (TopExp_Explorer faceExplorer(rootShape, TopAbs_FACE); faceExplorer.More(); faceExplorer.Next()) {
                const TopoDS_Shape face = faceExplorer.Current();
                std::vector<QVector3D> meshVertices;
                std::vector<std::array<int, 3>> meshFaces;
                collectMeshFromShape(face, unitScale, &meshVertices, &meshFaces);
                if (meshVertices.empty() || meshFaces.empty()) {
                    continue;
                }

                gt::model::GeneralizedNode node;
                node.id = registry.nextNodeId++;
                node.name = fallbackName(QStringLiteral("CAD face rigid body"), node.id);
                node.kind = QStringLiteral("Rigid body");
                node.rotationalDofsEnabled = true;
                node.meshVertices = std::move(meshVertices);
                node.meshFaces = std::move(meshFaces);

                std::vector<gt::math::Vector3> vertexPoints;
                collectShapeVertices(face, unitScale, &vertexPoints);
                for (const gt::math::Vector3& point : vertexPoints) {
                    gt::model::Subnode subnode;
                    subnode.id = registry.nextSubnodeId++;
                    subnode.name = QStringLiteral("S%1").arg(node.subnodes.size() + 1);
                    subnode.preciseLocalCoord = point;
                    subnode.localCoord = toQVector3D(point);
                    subnode.active = true;
                    node.subnodes.push_back(subnode);
                    registry.registerExisting(point, subnode.id);
                }
                node.candidatePoints.reserve(node.subnodes.size());
                for (const auto& subnode : node.subnodes) {
                    node.candidatePoints.push_back(subnode.localCoord);
                }
                node.selectedAnchorMask.assign(node.subnodes.size(), true);

                meshFaceCount += static_cast<int>(node.meshFaces.size());
                const std::size_t nodeIndex = nodes.size();
                nodes.push_back(std::move(node));
                importedRigidShapes.push_back(makeImportedRigidShape(nodeIndex, face, false, unitScale));
                ++rigidCount;
            }
        }

        const TopTools_IndexedMapOfShape faceEdges = collectFaceEdges(rootShape);
        int edgeCount = 0;
        int skippedBoundaryEdgeCount = 0;
        for (TopExp_Explorer edgeExplorer(rootShape, TopAbs_EDGE); edgeExplorer.More(); edgeExplorer.Next()) {
            const TopoDS_Edge edge = TopoDS::Edge(edgeExplorer.Current());
            if (faceEdges.Contains(edge)) {
                ++skippedBoundaryEdgeCount;
                continue;
            }
            TopoDS_Vertex v1;
            TopoDS_Vertex v2;
            TopExp::Vertices(edge, v1, v2);
            if (v1.IsNull() || v2.IsNull()) {
                continue;
            }

            const gt::math::Vector3 p1 = gpPointToVec3(BRep_Tool::Pnt(v1), unitScale);
            const gt::math::Vector3 p2 = gpPointToVec3(BRep_Tool::Pnt(v2), unitScale);
            if (distanceSquared(p1, p2) <= kPointTolerance * kPointTolerance) {
                continue;
            }

            const int s1 = resolveCadEndpointSubnode(registry, importedRigidShapes, p1, unitScale);
            const int s2 = resolveCadEndpointSubnode(registry, importedRigidShapes, p2, unitScale);
            if (s1 == s2) {
                continue;
            }

            gt::model::Element element;
            element.id = static_cast<int>(elements.size()) + 1;
            element.name = fallbackName(isStandaloneLinearEdge(edge) ? QStringLiteral("CAD 线") : QStringLiteral("CAD 边"), element.id);
            element.family = QStringLiteral("line");
            element.analysisType = 1;
            element.role = QStringLiteral("Cable");
            element.subnodeIds = {s1, s2};
            element.elasticModulus = kDefaultElasticModulus;
            element.area = kDefaultArea;
            element.density = kDefaultDensity;
            element.stiffness = element.elasticModulus * element.area;
            element.rhoOverE = element.density / element.elasticModulus;
            element.restLength = std::sqrt(distanceSquared(p1, p2));
            elements.push_back(std::move(element));
            ++edgeCount;
        }

        if (!elements.empty()) {
            gt::model::ItemGroup group;
            group.id = 1;
            group.name = QStringLiteral("CAD 导入线单元");
            group.objectType = QStringLiteral("element");
            group.memberIds.reserve(elements.size());
            for (const auto& element : elements) {
                group.memberIds.push_back(element.id);
            }
            group.summary = QStringLiteral("%1 elements").arg(elements.size());
            elementGroups.push_back(std::move(group));
        }
        if (!nodes.empty()) {
            gt::model::ItemGroup group;
            group.id = 1;
            group.name = QStringLiteral("CAD 导入刚体/节点");
            group.objectType = QStringLiteral("node");
            group.memberIds.reserve(nodes.size());
            for (const auto& node : nodes) {
                group.memberIds.push_back(node.id);
            }
            group.summary = QStringLiteral("%1 nodes").arg(nodes.size());
            nodeGroups.push_back(std::move(group));
        }

        guiModel.replaceData(std::move(nodes),
                             std::move(elements),
                             {},
                             {},
                             {},
                             {},
                             {},
                             {},
                             std::move(nodeGroups),
                             std::move(elementGroups),
                             {});

        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("CAD import completed.\nRigid bodies/shells: %1\nMesh faces: %2\nLine/edge elements: %3\nSkipped solid/shell boundary edges: %4\nUnit: IGES mm converted to m.")
                                .arg(rigidCount)
                                .arg(meshFaceCount)
                                .arg(edgeCount)
                                .arg(skippedBoundaryEdgeCount);
        }
        return true;
    } catch (const Standard_Failure& failure) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("OpenCASCADE exception: %1").arg(QString::fromLocal8Bit(failure.GetMessageString()));
        }
        return false;
    } catch (const std::exception& exception) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("CAD import exception: %1").arg(QString::fromLocal8Bit(exception.what()));
        }
        return false;
    }
#endif
}

} // namespace gt::io
