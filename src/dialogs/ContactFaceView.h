#pragma once

#include <QJsonArray>
#include <QJsonObject>
#include <QWidget>
#include <QSet>
#include <functional>
#include <memory>

namespace gt::model { class GuiModel; }
namespace gt::analysis { struct RigidContactShape; }

// A read-only snapshot of the initial rigid-body geometry. Triangle indices
// always refer to contactMesh(body), including when isolating a mesh part.
class ContactFaceView final : public QWidget {
public:
    explicit ContactFaceView(const gt::model::GuiModel& model, QWidget* parent = nullptr, bool showMembers = false);
    ~ContactFaceView() override;

    std::function<void(int bodyId, int triangle)> onFacePicked;
    std::function<void()> onOverviewRequested;
    // Body selection uses the same camera and hit buffer as the face picker.
    void setCollisionShape(int bodyId, std::shared_ptr<const gt::analysis::RigidContactShape> shape);
    void setCollisionBodies(const QSet<int>& enabled);
    void frameCollisionBody(bool isolate, bool animate = true);
    void setHighlight(int slot, int bodyId, const QJsonArray& triangles);
    void setFilter(int bodyId, int firstVertex = -1, int count = -1);
    void setPlane(const QString& plane);
    void isolateSelected();
    QPointF trianglePosition(int bodyId, int triangle) const;
    void focusContact(const QJsonObject& row, bool animate = true);
    void focusFace(int bodyId, int triangle, bool animate = true);
    void resetOverview(bool animate = true);
    bool contactContains(const QJsonObject& row, int bodyId, int triangle) const;

protected:
    void paintEvent(QPaintEvent*) override;
    void mousePressEvent(QMouseEvent*) override;
    void mouseMoveEvent(QMouseEvent*) override;
    void mouseReleaseEvent(QMouseEvent*) override;
    void mouseDoubleClickEvent(QMouseEvent*) override;
    void leaveEvent(QEvent*) override;
    void wheelEvent(QWheelEvent*) override;

private:
    struct Scene;
    std::unique_ptr<Scene> scene_;
};
