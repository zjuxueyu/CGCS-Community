#pragma once

#include "rendering/RenderSettings.h"
#include "rendering/AssetAppearance.h"
#include <QMatrix4x4>
#include <QVector3D>
#include <memory>
#include <vector>

namespace gt::rendering {
struct StudioMaterial {
    QVector3D base;
    float metal, rough;
    StudioMaterial(const QColor& color, float metalness, float roughness, const AssetAppearance& appearance = {});
};
struct StudioVertex {
    QVector3D position, normal;
    StudioMaterial material;
};
struct StudioMesh {
    std::vector<StudioVertex> vertices;
    std::vector<unsigned> indices;
    void triangle(const QVector3D& a, const QVector3D& b, const QVector3D& c,
                  const QVector3D& na, const QVector3D& nb, const QVector3D& nc, StudioMaterial surface);
    bool roundedBox(const std::vector<QVector3D>& corners, float radiusFraction, StudioMaterial material);
    void tube(QVector3D a,QVector3D b,float diameter,StudioMaterial material);
};
struct StudioView {
    QMatrix4x4 camera;
    QVector3D eye, center;
    float width, depthRange;
    bool floor;
    float floorZ;
    bool autoFloor = false;
};
class StudioRenderer {
public:
    StudioRenderer();
    ~StudioRenderer();
    bool cached(quint64 key) const;
    bool draw(const StudioMesh&,const StudioView&,const RenderSettings&,quint64 key = 0);
private:
    struct State;
    std::unique_ptr<State> state_;
};
} // namespace gt::rendering
