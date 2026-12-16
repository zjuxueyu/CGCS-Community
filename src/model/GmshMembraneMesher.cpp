#include "model/MembraneMesher.h"

#include <QString>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#endif

namespace {

using gt::model::IMembraneMesher;
using gt::model::MembraneMesherInput;
using gt::model::MembraneMesherOutput;
using gt::model::MembraneMesherPoint2;

constexpr double kGmshEpsilon = 1.0e-9;

double polygonSignedArea(const std::vector<MembraneMesherPoint2>& polygon) {
    if (polygon.size() < 3) {
        return 0.0;
    }
    double area = 0.0;
    for (std::size_t idx = 0; idx < polygon.size(); ++idx) {
        const MembraneMesherPoint2& a = polygon[idx];
        const MembraneMesherPoint2& b = polygon[(idx + 1) % polygon.size()];
        area += a.x * b.y - b.x * a.y;
    }
    return 0.5 * area;
}

double distanceToSegment2(const MembraneMesherPoint2& p,
                          const MembraneMesherPoint2& a,
                          const MembraneMesherPoint2& b) {
    const double dx = b.x - a.x;
    const double dy = b.y - a.y;
    const double len2 = dx * dx + dy * dy;
    const double t = len2 > kGmshEpsilon
                         ? std::clamp(((p.x - a.x) * dx + (p.y - a.y) * dy) / len2, 0.0, 1.0)
                         : 0.0;
    const double qx = a.x + t * dx;
    const double qy = a.y + t * dy;
    const double ex = p.x - qx;
    const double ey = p.y - qy;
    return ex * ex + ey * ey;
}

bool pointOnBoundary(const MembraneMesherPoint2& point,
                     const std::vector<MembraneMesherPoint2>& boundary,
                     double tolerance) {
    if (boundary.size() < 2) {
        return false;
    }
    const double tolerance2 = tolerance * tolerance;
    for (std::size_t idx = 0; idx < boundary.size(); ++idx) {
        const MembraneMesherPoint2& a = boundary[idx];
        const MembraneMesherPoint2& b = boundary[(idx + 1) % boundary.size()];
        if (distanceToSegment2(point, a, b) <= tolerance2) {
            return true;
        }
    }
    return false;
}

#ifdef _WIN32

struct GmshApi {
    using GmshFree = void (*)(void*);
    using Initialize = void (*)(int, char**, int, int, int*);
    using IsInitialized = int (*)(int*);
    using Clear = void (*)(int*);
    using OptionSetNumber = void (*)(const char*, double, int*);
    using ModelAdd = void (*)(const char*, int*);
    using GeoAddGeometry = int (*)(const char*,
                                   const double*,
                                   std::size_t,
                                   const char* const*,
                                   std::size_t,
                                   int,
                                   int*);
    using GeoAddPointOnGeometry = int (*)(int, double, double, double, double, int, int*);
    using GeoAddLine = int (*)(int, int, int, int*);
    using GeoAddCurveLoop = int (*)(const int*, std::size_t, int, int, int*);
    using GeoAddPlaneSurface = int (*)(const int*, std::size_t, int, int*);
    using GeoSynchronize = void (*)(int*);
    using MeshEmbed = void (*)(int, const int*, std::size_t, int, int, int*);
    using MeshSetTransfiniteCurve = void (*)(int, int, const char*, double, int*);
    using MeshGenerate = void (*)(int, int*);
    using MeshGetNodes = void (*)(std::size_t**,
                                  std::size_t*,
                                  double**,
                                  std::size_t*,
                                  double**,
                                  std::size_t*,
                                  int,
                                  int,
                                  int,
                                  int,
                                  int*);
    using MeshGetElementsByType = void (*)(int,
                                           std::size_t**,
                                           std::size_t*,
                                           std::size_t**,
                                           std::size_t*,
                                           int,
                                           std::size_t,
                                           std::size_t,
                                           int*);
    using LoggerGetLastError = void (*)(char**, int*);

    HMODULE library = nullptr;
    GmshFree gmshFree = nullptr;
    Initialize initialize = nullptr;
    IsInitialized isInitialized = nullptr;
    Clear clear = nullptr;
    OptionSetNumber optionSetNumber = nullptr;
    ModelAdd modelAdd = nullptr;
    GeoAddGeometry geoAddGeometry = nullptr;
    GeoAddPointOnGeometry geoAddPointOnGeometry = nullptr;
    GeoAddLine geoAddLine = nullptr;
    GeoAddCurveLoop geoAddCurveLoop = nullptr;
    GeoAddPlaneSurface geoAddPlaneSurface = nullptr;
    GeoSynchronize geoSynchronize = nullptr;
    MeshEmbed meshEmbed = nullptr;
    MeshSetTransfiniteCurve meshSetTransfiniteCurve = nullptr;
    MeshGenerate meshGenerate = nullptr;
    MeshGetNodes meshGetNodes = nullptr;
    MeshGetElementsByType meshGetElementsByType = nullptr;
    LoggerGetLastError loggerGetLastError = nullptr;
    QString loadError;
    bool loaded = false;

    template <typename T>
    bool loadProc(T* target, const char* name) {
        *target = reinterpret_cast<T>(GetProcAddress(library, name));
        if (*target == nullptr) {
            loadError = QStringLiteral("Gmsh DLL is missing API function %1.").arg(QString::fromLatin1(name));
            return false;
        }
        return true;
    }

    bool load() {
#ifndef CGCS_ENABLE_GMSH
        loadError = QStringLiteral("This build uses the TQMesh backend.");
        return false;
#endif
        if (loaded || !loadError.isEmpty()) {
            return loaded;
        }

        wchar_t modulePath[MAX_PATH] = {};
        const DWORD length = GetModuleFileNameW(nullptr, modulePath, MAX_PATH);
        std::wstring dllPath = L"gmsh-4.15.dll";
        if (length > 0 && length < MAX_PATH) {
            std::wstring exePath(modulePath, modulePath + length);
            const std::size_t slash = exePath.find_last_of(L"\\/");
            if (slash != std::wstring::npos) {
                dllPath = exePath.substr(0, slash + 1) + dllPath;
            }
        }
        library = LoadLibraryW(dllPath.c_str());
        if (library == nullptr) {
            library = LoadLibraryW(L"gmsh-4.15.dll");
        }
        if (library == nullptr) {
            loadError = QStringLiteral("Gmsh runtime DLL gmsh-4.15.dll was not found.");
            return false;
        }

        loaded = loadProc(&gmshFree, "gmshFree")
                 && loadProc(&initialize, "gmshInitialize")
                 && loadProc(&isInitialized, "gmshIsInitialized")
                 && loadProc(&clear, "gmshClear")
                 && loadProc(&optionSetNumber, "gmshOptionSetNumber")
                 && loadProc(&modelAdd, "gmshModelAdd")
                 && loadProc(&geoAddGeometry, "gmshModelGeoAddGeometry")
                 && loadProc(&geoAddPointOnGeometry, "gmshModelGeoAddPointOnGeometry")
                 && loadProc(&geoAddLine, "gmshModelGeoAddLine")
                 && loadProc(&geoAddCurveLoop, "gmshModelGeoAddCurveLoop")
                 && loadProc(&geoAddPlaneSurface, "gmshModelGeoAddPlaneSurface")
                 && loadProc(&geoSynchronize, "gmshModelGeoSynchronize")
                 && loadProc(&meshEmbed, "gmshModelMeshEmbed")
                 && loadProc(&meshSetTransfiniteCurve, "gmshModelMeshSetTransfiniteCurve")
                 && loadProc(&meshGenerate, "gmshModelMeshGenerate")
                 && loadProc(&meshGetNodes, "gmshModelMeshGetNodes")
                 && loadProc(&meshGetElementsByType, "gmshModelMeshGetElementsByType")
                 && loadProc(&loggerGetLastError, "gmshLoggerGetLastError");
        return loaded;
    }

    QString lastError() const {
        if (!loaded || loggerGetLastError == nullptr) {
            return loadError;
        }
        int ierr = 0;
        char* message = nullptr;
        loggerGetLastError(&message, &ierr);
        QString result;
        if (message != nullptr) {
            result = QString::fromUtf8(message);
            if (gmshFree != nullptr) {
                gmshFree(message);
            }
        }
        if (result.isEmpty() && ierr != 0) {
            result = QStringLiteral("Gmsh API error %1.").arg(ierr);
        }
        return result;
    }
};

GmshApi& gmshApi() {
    static GmshApi api;
    return api;
}

std::mutex& gmshMutex() {
    static std::mutex mutex;
    return mutex;
}

class GmshMembraneMesher final : public IMembraneMesher {
public:
    bool build(const MembraneMesherInput& input,
               MembraneMesherOutput* output,
               QString* errorMessage) override {
        if (output == nullptr) {
            if (errorMessage != nullptr) {
                *errorMessage = QStringLiteral("Gmsh membrane mesher output is null.");
            }
            return false;
        }
        output->vertices.clear();
        output->boundaryVertexMask.clear();
        output->boundaryEdges.clear();
        output->triangles.clear();

        std::vector<MembraneMesherPoint2> boundary = input.boundary;
        if (boundary.size() >= 2) {
            const MembraneMesherPoint2& first = boundary.front();
            const MembraneMesherPoint2& last = boundary.back();
            const double dx = first.x - last.x;
            const double dy = first.y - last.y;
            if (dx * dx + dy * dy <= kGmshEpsilon * kGmshEpsilon) {
                boundary.pop_back();
            }
        }
        if (boundary.size() < 3 || input.parametricSurfaceExpressions.size() != 3) {
            if (errorMessage != nullptr) {
                *errorMessage = QStringLiteral("Gmsh requires a polygon boundary and three parametric surface expressions.");
            }
            return false;
        }
        if (std::abs(polygonSignedArea(boundary)) <= kGmshEpsilon) {
            if (errorMessage != nullptr) {
                *errorMessage = QStringLiteral("The polygon boundary is degenerate.");
            }
            return false;
        }
        if (polygonSignedArea(boundary) < 0.0) {
            std::reverse(boundary.begin(), boundary.end());
        }

        std::lock_guard<std::mutex> lock(gmshMutex());
        GmshApi& api = gmshApi();
        if (!api.load()) {
            if (errorMessage != nullptr) {
                *errorMessage = api.loadError;
            }
            return false;
        }

        int ierr = 0;
        if (api.isInitialized(&ierr) == 0) {
            char arg0[] = "cgcs";
            char arg1[] = "-nopopup";
            char* argv[] = {arg0, arg1};
            api.initialize(2, argv, 0, 0, &ierr);
            if (ierr != 0) {
                if (errorMessage != nullptr) {
                    *errorMessage = api.lastError();
                }
                return false;
            }
        }

        auto check = [&](const char* step) {
            if (ierr == 0) {
                return true;
            }
            if (errorMessage != nullptr) {
                QString details = api.lastError();
                if (details.isEmpty()) {
                    details = QStringLiteral("Gmsh API error %1.").arg(ierr);
                }
                *errorMessage = QStringLiteral("%1: %2").arg(QString::fromLatin1(step), details);
            }
            return false;
        };

        api.clear(&ierr);
        if (!check("Gmsh clear")) {
            return false;
        }
        api.optionSetNumber("General.Terminal", 0.0, &ierr);
        if (!check("Gmsh set terminal option")) {
            return false;
        }
        api.optionSetNumber("Mesh.MeshSizeMin", std::max(1.0e-6, 0.35 * input.targetSpacing), &ierr);
        if (!check("Gmsh set minimum mesh size")) {
            return false;
        }
        api.optionSetNumber("Mesh.MeshSizeMax", std::max(1.0e-6, 1.65 * input.targetSpacing), &ierr);
        if (!check("Gmsh set maximum mesh size")) {
            return false;
        }
        api.optionSetNumber("Mesh.Smoothing", 10.0, &ierr);
        if (!check("Gmsh set smoothing steps")) {
            return false;
        }
        api.modelAdd("membrane_cut_panel", &ierr);
        if (!check("Gmsh add model")) {
            return false;
        }

        std::array<std::string, 3> expressions{
            input.parametricSurfaceExpressions[0],
            input.parametricSurfaceExpressions[1],
            input.parametricSurfaceExpressions[2]
        };
        std::array<const char*, 3> expressionPtrs{
            expressions[0].c_str(),
            expressions[1].c_str(),
            expressions[2].c_str()
        };
        const int geometryTag = api.geoAddGeometry("ParametricSurface",
                                                   nullptr,
                                                   0,
                                                   expressionPtrs.data(),
                                                   expressionPtrs.size(),
                                                   -1,
                                                   &ierr);
        if (!check("Gmsh add parametric surface")) {
            return false;
        }

        const double spacing = std::max(input.targetSpacing, 1.0e-6);
        std::vector<int> pointTags;
        pointTags.reserve(boundary.size());
        for (const MembraneMesherPoint2& point : boundary) {
            const int tag = api.geoAddPointOnGeometry(geometryTag, point.x, point.y, 0.0, spacing, -1, &ierr);
            if (!check("Gmsh add boundary point")) {
                return false;
            }
            pointTags.push_back(tag);
        }

        std::vector<int> curveTags;
        curveTags.reserve(pointTags.size());
        for (std::size_t idx = 0; idx < pointTags.size(); ++idx) {
            const int tag = api.geoAddLine(pointTags[idx], pointTags[(idx + 1) % pointTags.size()], -1, &ierr);
            if (!check("Gmsh add boundary line")) {
                return false;
            }
            curveTags.push_back(tag);
        }
        const int loopTag = api.geoAddCurveLoop(curveTags.data(), curveTags.size(), -1, 1, &ierr);
        if (!check("Gmsh add curve loop")) {
            return false;
        }
        const int surfaceTag = api.geoAddPlaneSurface(&loopTag, 1, -1, &ierr);
        if (!check("Gmsh add trimming surface")) {
            return false;
        }

        std::vector<int> hintPointTags;
        hintPointTags.reserve(input.interiorHints.size());
        for (const MembraneMesherPoint2& hint : input.interiorHints) {
            const int tag = api.geoAddPointOnGeometry(geometryTag, hint.x, hint.y, 0.0, spacing, -1, &ierr);
            if (!check("Gmsh add interior point")) {
                return false;
            }
            hintPointTags.push_back(tag);
        }

        api.geoSynchronize(&ierr);
        if (!check("Gmsh synchronize geometry")) {
            return false;
        }
        // 边界控制点来自共享缝同步重采样，间距就是约定的网格尺寸；每条边界线
        // 固定为 2 个节点（仅两端点），禁止 gmsh 按尺寸场在控制点之间插点，
        // 否则缝两侧采样不再一致、边界间距也会失衡。
        for (const int curveTag : curveTags) {
            api.meshSetTransfiniteCurve(curveTag, 2, "Progression", 1.0, &ierr);
            if (!check("Gmsh set transfinite boundary curve")) {
                return false;
            }
        }
        if (!hintPointTags.empty()) {
            api.meshEmbed(0, hintPointTags.data(), hintPointTags.size(), 2, surfaceTag, &ierr);
            if (!check("Gmsh embed interior points")) {
                return false;
            }
        }
        api.meshGenerate(2, &ierr);
        if (!check("Gmsh generate surface mesh")) {
            return false;
        }

        std::size_t* nodeTags = nullptr;
        std::size_t nodeTagsCount = 0;
        double* coords = nullptr;
        std::size_t coordsCount = 0;
        double* params = nullptr;
        std::size_t paramsCount = 0;
        api.meshGetNodes(&nodeTags,
                         &nodeTagsCount,
                         &coords,
                         &coordsCount,
                         &params,
                         &paramsCount,
                         2,
                         surfaceTag,
                         1,
                         1,
                         &ierr);
        if (!check("Gmsh get mesh nodes")) {
            return false;
        }
        if (nodeTagsCount == 0 || paramsCount != 2 * nodeTagsCount) {
            if (api.gmshFree != nullptr) {
                api.gmshFree(nodeTags);
                api.gmshFree(coords);
                api.gmshFree(params);
            }
            if (errorMessage != nullptr) {
                *errorMessage = QStringLiteral("Gmsh did not return parametric coordinates for the surface mesh.");
            }
            return false;
        }

        std::unordered_map<std::size_t, int> indexByNodeTag;
        indexByNodeTag.reserve(nodeTagsCount);
        output->vertices.reserve(nodeTagsCount);
        output->boundaryVertexMask.reserve(nodeTagsCount);
        const double boundaryTolerance = std::max(1.0e-7, 0.05 * spacing);
        for (std::size_t idx = 0; idx < nodeTagsCount; ++idx) {
            MembraneMesherPoint2 uv{params[2 * idx], params[2 * idx + 1]};
            indexByNodeTag.emplace(nodeTags[idx], static_cast<int>(idx));
            output->vertices.push_back(uv);
            output->boundaryVertexMask.push_back(pointOnBoundary(uv, boundary, boundaryTolerance));
        }

        // getNodes(dim=2, includeBoundary) 只返回面及其闭包（边界曲线、端点）
        // 上的节点；"嵌入"的内部点实体不属于闭包，其节点不会被返回。漏掉它们
        // 会让引用这些节点的三角形被丢弃，网格出现窟窿，拓扑边界边数随之超过
        // 控制点数。这里逐个补取嵌入点节点，uv 直接用嵌入时的参数坐标。
        for (std::size_t hintIdx = 0; hintIdx < hintPointTags.size(); ++hintIdx) {
            std::size_t* hintNodeTags = nullptr;
            std::size_t hintNodeTagsCount = 0;
            double* hintCoords = nullptr;
            std::size_t hintCoordsCount = 0;
            double* hintParams = nullptr;
            std::size_t hintParamsCount = 0;
            api.meshGetNodes(&hintNodeTags,
                             &hintNodeTagsCount,
                             &hintCoords,
                             &hintCoordsCount,
                             &hintParams,
                             &hintParamsCount,
                             0,
                             hintPointTags[hintIdx],
                             0,
                             0,
                             &ierr);
            if (!check("Gmsh get embedded point node")) {
                if (api.gmshFree != nullptr) {
                    api.gmshFree(nodeTags);
                    api.gmshFree(coords);
                    api.gmshFree(params);
                }
                return false;
            }
            for (std::size_t nodeIdx = 0; nodeIdx < hintNodeTagsCount; ++nodeIdx) {
                if (indexByNodeTag.find(hintNodeTags[nodeIdx]) == indexByNodeTag.end()) {
                    indexByNodeTag.emplace(hintNodeTags[nodeIdx],
                                           static_cast<int>(output->vertices.size()));
                    output->vertices.push_back(input.interiorHints[hintIdx]);
                    output->boundaryVertexMask.push_back(false);
                }
            }
            if (api.gmshFree != nullptr) {
                api.gmshFree(hintNodeTags);
                api.gmshFree(hintCoords);
                api.gmshFree(hintParams);
            }
        }

        // 边界几何点 → 网格顶点的按构造映射：每个 geo 点实体恰有一个网格节
        // 点，直接按点实体取节点，免去调用方在 uv 里做容差最近邻匹配（陡峭
        // 侧壁处边界点在 uv 里挤成微距，容差匹配会把相邻点配到同一节点，
        // 锚点 key 随去重丢失）。
        output->boundaryPointVertexIndices.assign(pointTags.size(), -1);
        for (std::size_t pointIdx = 0; pointIdx < pointTags.size(); ++pointIdx) {
            std::size_t* pointNodeTags = nullptr;
            std::size_t pointNodeTagsCount = 0;
            double* pointCoords = nullptr;
            std::size_t pointCoordsCount = 0;
            double* pointParams = nullptr;
            std::size_t pointParamsCount = 0;
            api.meshGetNodes(&pointNodeTags,
                             &pointNodeTagsCount,
                             &pointCoords,
                             &pointCoordsCount,
                             &pointParams,
                             &pointParamsCount,
                             0,
                             pointTags[pointIdx],
                             0,
                             0,
                             &ierr);
            if (!check("Gmsh get boundary point node")) {
                if (api.gmshFree != nullptr) {
                    api.gmshFree(nodeTags);
                    api.gmshFree(coords);
                    api.gmshFree(params);
                }
                return false;
            }
            if (pointNodeTagsCount > 0) {
                const auto nodeIt = indexByNodeTag.find(pointNodeTags[0]);
                if (nodeIt != indexByNodeTag.end()) {
                    output->boundaryPointVertexIndices[pointIdx] = nodeIt->second;
                }
            }
            if (api.gmshFree != nullptr) {
                api.gmshFree(pointNodeTags);
                api.gmshFree(pointCoords);
                api.gmshFree(pointParams);
            }
        }

        std::size_t* elementTags = nullptr;
        std::size_t elementTagsCount = 0;
        std::size_t* triangleNodeTags = nullptr;
        std::size_t triangleNodeTagsCount = 0;
        api.meshGetElementsByType(2,
                                  &elementTags,
                                  &elementTagsCount,
                                  &triangleNodeTags,
                                  &triangleNodeTagsCount,
                                  surfaceTag,
                                  0,
                                  1,
                                  &ierr);
        if (!check("Gmsh get mesh triangles")) {
            return false;
        }
        for (std::size_t idx = 0; idx + 2 < triangleNodeTagsCount; idx += 3) {
            const auto aIt = indexByNodeTag.find(triangleNodeTags[idx]);
            const auto bIt = indexByNodeTag.find(triangleNodeTags[idx + 1]);
            const auto cIt = indexByNodeTag.find(triangleNodeTags[idx + 2]);
            if (aIt != indexByNodeTag.end() && bIt != indexByNodeTag.end() && cIt != indexByNodeTag.end()) {
                output->triangles.push_back({aIt->second, bIt->second, cIt->second});
            }
        }

        std::unordered_map<std::uint64_t, int> boundaryEdgeCounts;
        const auto edgeKey = [](int a, int b) {
            const int lo = std::min(a, b);
            const int hi = std::max(a, b);
            return (static_cast<std::uint64_t>(static_cast<std::uint32_t>(lo)) << 32)
                   | static_cast<std::uint32_t>(hi);
        };
        for (const std::array<int, 3>& triangle : output->triangles) {
            ++boundaryEdgeCounts[edgeKey(triangle[0], triangle[1])];
            ++boundaryEdgeCounts[edgeKey(triangle[1], triangle[2])];
            ++boundaryEdgeCounts[edgeKey(triangle[2], triangle[0])];
        }
        for (const auto& [key, count] : boundaryEdgeCounts) {
            if (count != 1) {
                continue;
            }
            const int a = static_cast<int>(key >> 32);
            const int b = static_cast<int>(key & 0xffffffffu);
            if (a >= 0
                && b >= 0
                && static_cast<std::size_t>(a) < output->boundaryVertexMask.size()
                && static_cast<std::size_t>(b) < output->boundaryVertexMask.size()
                && output->boundaryVertexMask[a]
                && output->boundaryVertexMask[b]) {
                output->boundaryEdges.push_back({a, b});
            }
        }

        if (api.gmshFree != nullptr) {
            api.gmshFree(nodeTags);
            api.gmshFree(coords);
            api.gmshFree(params);
            api.gmshFree(elementTags);
            api.gmshFree(triangleNodeTags);
        }

        // 硬校验：闭合边界上拓扑边界边数必须等于输入控制点数。相邻裁剪片靠
        // 同一组共享重采样点保证缝两侧节点一致，gmsh 一旦在控制点之间插点
        // （transfinite 约束失效或被其他设置绕开），这里立刻失败并回退，
        // 而不是静默产出缝两侧不一致的网格。
        std::size_t topologicalBoundaryEdgeCount = 0;
        for (const auto& [key, count] : boundaryEdgeCounts) {
            if (count == 1) {
                ++topologicalBoundaryEdgeCount;
            }
        }
        if (topologicalBoundaryEdgeCount != boundary.size()) {
            if (errorMessage != nullptr) {
                *errorMessage =
                    QStringLiteral("Gmsh altered the boundary discretization: %1 boundary edges for %2 control points.")
                        .arg(topologicalBoundaryEdgeCount)
                        .arg(boundary.size());
            }
            return false;
        }

        if (output->vertices.empty() || output->triangles.empty()) {
            if (errorMessage != nullptr) {
                *errorMessage = QStringLiteral("Gmsh produced an empty membrane mesh.");
            }
            return false;
        }
        output->mesherName = QStringLiteral("gmsh");
        return true;
    }
};

#endif

} // namespace

namespace gt::model {

std::unique_ptr<IMembraneMesher> createGmshMembraneMesher() {
#ifdef _WIN32
    return std::make_unique<GmshMembraneMesher>();
#else
    return nullptr;
#endif
}

} // namespace gt::model
