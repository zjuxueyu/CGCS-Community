#include "modelling/MainWindowModelEditingHelpers.h"

#include "model/GuiModel.h"

namespace gt::mainwindow_modelling {

bool isInteractiveSubnode(const gt::model::GuiModel& guiModel, int subnodeId) {
    return guiModel.isInteractiveSubnode(subnodeId);
}
QVector3D generalizedNodeCenter(const gt::model::GuiModel& guiModel, int ownerId) {
    const gt::model::GeneralizedNode* node = guiModel.findGeneralizedNode(ownerId);
    if (node == nullptr) {
        return QVector3D(0.0f, 0.0f, 0.0f);
    }

    QVector3D center(0.0f, 0.0f, 0.0f);
    int count = 0;
    for (const auto& subnode : node->subnodes) {
        if (!subnode.active) {
            continue;
        }
        center += subnode.localCoord;
        ++count;
    }
    if (count <= 0) {
        return QVector3D(0.0f, 0.0f, 0.0f);
    }
    center /= static_cast<float>(count);
    return center;
}

} // namespace gt::mainwindow_modelling
