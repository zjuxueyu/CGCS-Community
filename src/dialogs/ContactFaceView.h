#pragma once

#include <QJsonArray>
#include <QWidget>
#include <functional>
#include <memory>

namespace gt::model { class GuiModel; }

// A read-only snapshot of the initial rigid-body geometry. Triangle indices
// always refer to contactMesh(body), including when isolating a mesh part.
class ContactFaceView final : public QWidget {
public:
    explicit ContactFaceView(const gt::model::GuiModel& model, QWidget* parent = nullptr, bool showMembers = false);
    ~ContactFaceView() override;

    std::function<void(int bodyId, int triangle)> onFacePicked;
    void setHighlight(int slot, int bodyId, const QJsonArray& triangles);
    void setFilter(int bodyId, int firstVertex = -1, int count = -1);
    void setPlane(const QString& plane);
    void isolateSelected();
    QPointF trianglePosition(int bodyId, int triangle) const;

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
