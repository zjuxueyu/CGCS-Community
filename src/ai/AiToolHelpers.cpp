#include "ui/UiLanguage.h"
#include "ai/AiToolHelpers.h"

#include <QSet>

#include <algorithm>
#include <cmath>
#include <map>
#include <unordered_map>
#include <unordered_set>

namespace gt::ai {

std::vector<int> connectedType1MembraneRegion(const gt::model::GuiModel& model,
                                              const std::vector<int>& seedElementIds) {
    std::unordered_map<int, const gt::model::Element*> membranes;
    std::map<std::pair<int, int>, std::vector<int>> edgeToElements;
    for (const gt::model::Element& element : model.elements()) {
        if (!gt::model::isMembraneElement(element)
            || element.analysisType != 1
            || element.subnodeIds.size() != 3) {
            continue;
        }
        membranes.emplace(element.id, &element);
        for (int idx = 0; idx < 3; ++idx) {
            int a = element.subnodeIds[static_cast<std::size_t>(idx)];
            int b = element.subnodeIds[static_cast<std::size_t>((idx + 1) % 3)];
            if (a <= 0 || b <= 0 || a == b) {
                continue;
            }
            if (a > b) {
                std::swap(a, b);
            }
            edgeToElements[{a, b}].push_back(element.id);
        }
    }

    std::vector<int> seeds;
    seeds.reserve(seedElementIds.size());
    for (int id : seedElementIds) {
        if (id > 0
            && membranes.find(id) != membranes.end()
            && std::find(seeds.begin(), seeds.end(), id) == seeds.end()) {
            seeds.push_back(id);
        }
    }
    if (seeds.empty()) {
        return {};
    }

    std::unordered_set<int> visited;
    std::vector<int> region;
    std::vector<int> stack = seeds;
    while (!stack.empty()) {
        const int id = stack.back();
        stack.pop_back();
        if (!visited.insert(id).second) {
            continue;
        }
        const auto elementIt = membranes.find(id);
        if (elementIt == membranes.end()) {
            continue;
        }
        const gt::model::Element* element = elementIt->second;
        region.push_back(id);
        for (int idx = 0; idx < 3; ++idx) {
            int a = element->subnodeIds[static_cast<std::size_t>(idx)];
            int b = element->subnodeIds[static_cast<std::size_t>((idx + 1) % 3)];
            if (a > b) {
                std::swap(a, b);
            }
            const auto edgeIt = edgeToElements.find({a, b});
            if (edgeIt == edgeToElements.end()) {
                continue;
            }
            for (int neighborId : edgeIt->second) {
                if (visited.find(neighborId) == visited.end()) {
                    stack.push_back(neighborId);
                }
            }
        }
    }
    std::sort(region.begin(), region.end());
    region.erase(std::unique(region.begin(), region.end()), region.end());
    return region;
}

QVector3D generalizedNodeCenter(const gt::model::GuiModel& model, int ownerId) {
    const gt::model::GeneralizedNode* node = model.findGeneralizedNode(ownerId);
    if (node == nullptr || node->subnodes.empty()) {
        return QVector3D(0.0f, 0.0f, 0.0f);
    }
    QVector3D center(0.0f, 0.0f, 0.0f);
    int count = 0;
    for (const gt::model::Subnode& subnode : node->subnodes) {
        center += subnode.localCoord;
        ++count;
    }
    return count > 0 ? center / static_cast<float>(count) : QVector3D(0.0f, 0.0f, 0.0f);
}

QVector3D elementCenter(const gt::model::GuiModel& model, int elementId) {
    const gt::model::Element* element = model.findElement(elementId);
    if (element == nullptr) {
        return QVector3D(0.0f, 0.0f, 0.0f);
    }

    QVector3D center(0.0f, 0.0f, 0.0f);
    int count = 0;
    for (int subnodeId : element->subnodeIds) {
        const gt::model::Subnode* subnode = model.findSubnode(subnodeId);
        if (subnode == nullptr) {
            continue;
        }
        center += subnode->localCoord;
        ++count;
    }
    return count > 0 ? center / static_cast<float>(count) : QVector3D(0.0f, 0.0f, 0.0f);
}

QJsonArray highlightColorNamesJson() {
    return QJsonArray{
        QStringLiteral("red"),
        QStringLiteral("orange"),
        QStringLiteral("yellow"),
        QStringLiteral("green"),
        QStringLiteral("blue"),
        QStringLiteral("cyan"),
        QStringLiteral("purple"),
        QStringLiteral("gray")
    };
}

QColor highlightColor(const QString& colorName, bool* okOut) {
    const QString normalized = colorName.trimmed().toLower();
    if (okOut != nullptr) {
        *okOut = true;
    }
    if (normalized == QStringLiteral("red")) return QColor(220, 64, 64);
    if (normalized == QStringLiteral("orange")) return QColor(234, 136, 44);
    if (normalized == QStringLiteral("yellow")) return QColor(225, 186, 54);
    if (normalized == QStringLiteral("green")) return QColor(70, 170, 96);
    if (normalized == QStringLiteral("blue")) return QColor(72, 132, 226);
    if (normalized == QStringLiteral("cyan")) return QColor(54, 174, 190);
    if (normalized == QStringLiteral("purple")) return QColor(156, 94, 220);
    if (normalized == QStringLiteral("gray") || normalized == QStringLiteral("grey")) return QColor(140, 148, 158);
    if (okOut != nullptr) {
        *okOut = false;
    }
    return QColor(72, 132, 226);
}

void appendUniqueInt(QVector<int>& values, int value) {
    if (value > 0 && !values.contains(value)) {
        values.push_back(value);
    }
}

QColor valueRampColor(double value, double maxAbs, bool signedValues) {
    struct Stop {
        double x;
        QColor color;
    };
    static const Stop kSequential[] = {
        {0.00, QColor(60, 110, 220)},
        {0.25, QColor(40, 170, 200)},
        {0.50, QColor(60, 170, 90)},
        {0.75, QColor(225, 170, 40)},
        {1.00, QColor(220, 60, 50)}};
    static const Stop kDiverging[] = {
        {-1.00, QColor(50, 90, 220)},
        {-0.50, QColor(40, 165, 210)},
        {0.00, QColor(70, 165, 95)},
        {0.50, QColor(230, 160, 40)},
        {1.00, QColor(220, 55, 50)}};
    if (!(maxAbs > 1.0e-300) || !std::isfinite(value)) {
        return QColor(140, 148, 158);
    }
    const double t = signedValues ? std::clamp(value / maxAbs, -1.0, 1.0) : std::clamp(std::abs(value) / maxAbs, 0.0, 1.0);
    const Stop* stops = signedValues ? kDiverging : kSequential;
    constexpr int kCount = 5;
    for (int index = 1; index < kCount; ++index) {
        if (t > stops[index].x && index + 1 < kCount) {
            continue;
        }
        const Stop& a = stops[index - 1];
        const Stop& b = stops[index];
        const double u = std::clamp((t - a.x) / std::max(1.0e-12, b.x - a.x), 0.0, 1.0);
        return QColor::fromRgbF(a.color.redF() + (b.color.redF() - a.color.redF()) * u,
                                a.color.greenF() + (b.color.greenF() - a.color.greenF()) * u,
                                a.color.blueF() + (b.color.blueF() - a.color.blueF()) * u);
    }
    return stops[kCount - 1].color;
}

QString viewDirectionText(float yawDeg, float pitchDeg) {
    double yaw = std::fmod(static_cast<double>(yawDeg), 360.0);
    if (yaw > 180.0) {
        yaw -= 360.0;
    } else if (yaw <= -180.0) {
        yaw += 360.0;
    }
    const double pitch = pitchDeg;
    const auto near = [](double a, double b) { return std::abs(a - b) <= 2.0; };
    if (pitch >= 88.0) {
        return QStringLiteral("俯视（视线沿 -Z）");
    }
    if (pitch <= -88.0) {
        return QStringLiteral("仰视（视线沿 +Z）");
    }
    if (near(yaw, 34.0) && near(pitch, 24.0)) {
        return QStringLiteral("轴测（从 -X、-Y 一侧的上方斜看）");
    }
    if (std::abs(pitch) <= 2.0) {
        if (near(yaw, 0.0)) return QStringLiteral("正视（视线沿 +Y，屏幕右为 +X）");
        if (near(std::abs(yaw), 180.0)) return QStringLiteral("后视（视线沿 -Y，屏幕右为 -X）");
        if (near(yaw, 90.0)) return QStringLiteral("右视（视线沿 +X，屏幕右为 -Y）");
        if (near(yaw, -90.0)) return QStringLiteral("左视（视线沿 -X，屏幕右为 +Y）");
    }
    const QVector3D direction = SceneViewportWidget::viewDirectionForAngles(yawDeg, pitchDeg);
    QString text = QStringLiteral("斜视，视线≈(%1, %2, %3)")
                       .arg(direction.x(), 0, 'f', 2)
                       .arg(direction.y(), 0, 'f', 2)
                       .arg(direction.z(), 0, 'f', 2);
    if (pitch > 15.0) {
        text += QStringLiteral("，从上方");
    } else if (pitch < -15.0) {
        text += QStringLiteral("，从下方");
    }
    return text;
}

QString referenceLabel(const gt::model::GuiModel& model, const QString& kind, int id) {
    const QString key = kind.trimmed().toLower();
    QString word;
    if (key == QStringLiteral("lineelement") || key == QStringLiteral("element")) {
        word = QStringLiteral("线单元");
        if (const gt::model::Element* element = model.findElement(id)) {
            if (gt::model::isMembraneElement(*element)) {
                word = QStringLiteral("膜");
            } else if (gt::model::isContactElement(*element)) {
                word = QStringLiteral("线单元");
            } else {
                word = gt::model::isStrutRole(gt::model::normalizedLineElementRole(element->role))
                           ? QStringLiteral("杆")
                           : QStringLiteral("索");
            }
        }
    } else if (key == QStringLiteral("beamelement") || key == QStringLiteral("beam")) {
        word = QStringLiteral("梁");
    } else if (key == QStringLiteral("ownernode") || key == QStringLiteral("node")) {
        word = QStringLiteral("节点");
    } else if (key == QStringLiteral("subnode")) {
        word = QStringLiteral("子节点");
    } else if (key == QStringLiteral("constraint")) {
        word = QStringLiteral("约束");
    } else if (key == QStringLiteral("pointload") || key == QStringLiteral("load")) {
        word = QStringLiteral("点荷载");
    } else if (key == QStringLiteral("lineload")) {
        word = QStringLiteral("线荷载");
    } else if (key == QStringLiteral("surfaceload")) {
        word = QStringLiteral("面荷载");
    } else {
        return QStringLiteral("#%1").arg(id);
    }
    return QStringLiteral("%1 #%2").arg(gt::ui::displayText(word)).arg(id);
}

void appendUniqueMarker(QVector<SceneViewportWidget::PreviewMarker>& markers,
                        const SceneViewportWidget::PreviewMarker& marker) {
    for (const SceneViewportWidget::PreviewMarker& existing : markers) {
        if (existing.subnodeId == marker.subnodeId
            && existing.label == marker.label
            && existing.color == marker.color) {
            return;
        }
    }
    markers.push_back(marker);
}

void appendUniqueSegment(QVector<SceneViewportWidget::PreviewSegment>& segments,
                         const SceneViewportWidget::PreviewSegment& segment) {
    for (const SceneViewportWidget::PreviewSegment& existing : segments) {
        if (existing.startSubnodeId == segment.startSubnodeId
            && existing.endSubnodeId == segment.endSubnodeId
            && existing.color == segment.color
            && existing.style == segment.style) {
            return;
        }
    }
    segments.push_back(segment);
}

void appendUniqueText(QVector<SceneViewportWidget::PreviewText>& texts,
                      const SceneViewportWidget::PreviewText& text) {
    for (const SceneViewportWidget::PreviewText& existing : texts) {
        if (existing.elementId == text.elementId
            && existing.label == text.label
            && existing.color == text.color) {
            return;
        }
    }
    texts.push_back(text);
}

} // namespace gt::ai
