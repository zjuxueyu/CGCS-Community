#include "MainWindow.h"
#include "geometry/TurnedPart.h"
#include "ui/UiLanguage.h"
#include "ui/UiScale.h"

#include <QComboBox>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QHeaderView>
#include <QLabel>
#include <QLineEdit>
#include <QPainter>
#include <QPushButton>
#include <QSignalBlocker>
#include <QTableWidget>
#include <QVBoxLayout>
#include <algorithm>
#include <cmath>

namespace {
namespace solid = gt::modelling::solid;
using Profile = std::vector<QPointF>;  // 从起点沿轴的距离、直径，单位 mm。
QString label(const char* zh, const char* en) {
    return QString::fromUtf8(gt::ui::isEnglish() ? en : zh);
}

const Profile sleeve{{0,0},{4,24},{11,38},{23,38},{29,30},{34,28},{45,28},{48,31},{57,31},
                     {60,28},{355,28},{360,31},{374,31},{379,28},{390,28},{390,21},{28,21},{28,0}};
const Profile piston{{0,0},{4,24},{11,38},{23,38},{29,28},{36,24},{47,24},{52,18},{389,18},{390,16},{390,0}};
const Profile bush{{0,18},{0,38},{8,38},{8,28},{48,28},{50,24},{50,18}};

// 从棱柱副两端的轴线上恢复轴对称网格的母线。拒绝不成环、分叉或偏心的截面。
Profile recoverProfile(const gt::model::GeneralizedNode& body, const QVector3D& start, const QVector3D& axis) {
    Profile rings;
    std::vector<int> ids;
    std::vector<QSet<int>> edges;
    std::vector<int> counts;
    for (const auto& v : body.meshVertices) {
        const auto d = v - start;
        const double z = QVector3D::dotProduct(d, axis);
        QPointF p(1000. * z, 2000. * (d - axis * float(z)).length());
        if (p.y() < .005) p.setY(0.);
        const auto it = std::find_if(rings.begin(), rings.end(), [p](QPointF other) {
            return (p - other).manhattanLength() < .008;
        });
        const int id = int(it - rings.begin());
        if (it == rings.end()) {
            if (rings.size() >= 512) return {};
            rings.push_back(p);
            edges.emplace_back();
            counts.push_back(0);
        }
        ++counts[id];
        ids.push_back(id);
    }
    if (rings.size() < 3) return {};
    for (auto face : body.meshFaces) {
        for (int v : face) if (v < 0 || std::size_t(v) >= ids.size()) return {};
        for (int j = 0; j < 3; ++j) {
            const int a = ids[face[j]], b = ids[face[(j+1)%3]];
            if (a != b) {
                edges[a].insert(b);
                edges[b].insert(a);
            }
        }
    }
    int first = -1, last = -1;
    for (int i = 0; i < int(rings.size()); ++i) {
        if (rings[i].y() > 0. && counts[i] < 6) return {};
        if (edges[i].size() == 1 && rings[i].y() == 0.) {
            if (first < 0) first = i;
            else if (last < 0) last = i;
            else return {};
        } else if (edges[i].size() != 2) return {};
    }
    if (last < 0) return {};
    int cur = rings[first].x() < rings[last].x() ? first : last;
    Profile profile;
    while (cur >= 0) {
        if (profile.size() >= rings.size()) return {};
        const auto p = rings[cur];
        profile.emplace_back(std::round(p.x() * 100.) / 100., std::round(p.y() * 100.) / 100.);
        if (edges[cur].empty()) break;
        const int next = *edges[cur].cbegin();
        edges[next].remove(cur);
        cur = next;
    }
    return profile.size() == rings.size() ? profile : Profile{};
}

class SectionPreview : public QWidget {
public:
    Profile section;
    void paintEvent(QPaintEvent*) override {
        QPainter p(this);
        p.setRenderHint(QPainter::Antialiasing);
        const QRectF area = QRectF(rect()).adjusted(12, 8, -12, -8);
        const double center = area.center().y();
        p.setPen(QPen(QColor("#859bad"), 1., Qt::DashLine));
        p.drawLine(QPointF(area.left(),center), QPointF(area.right(),center));
        if (section.size() < 3) return;
        double lo = section.front().x(), hi = lo, diameter = 0.;
        for (const auto& point : section) {
            lo = std::min(lo, point.x());
            hi = std::max(hi, point.x());
            diameter = std::max(diameter, point.y());
        }
        if (hi <= lo || diameter <= 0.) return;
        const double scale = std::min(area.width() / (hi-lo), area.height() / diameter);
        for (int side : {-1, 1}) {
            QPolygonF polygon;
            for (auto point : section) {
                polygon << QPointF(area.center().x() + (point.x() - (lo+hi)*.5) * scale,
                                   center + side * point.y() * .5 * scale);
            }
            p.setPen(QPen(QColor("#419eed"), 1.25));
            p.setBrush(QColor(51,145,235,95));
            p.drawPolygon(polygon);
        }
    }
};
}

namespace gt::geometry::turned {

const Profile& profile(Preset preset) {
    return preset == Preset::Sleeve ? sleeve : preset == Preset::Piston ? piston : bush;
}

QString presetName(Preset preset) {
    return preset == Preset::Sleeve ? label("伸缩外筒", "Actuator sleeve")
         : preset == Preset::Piston ? label("活塞杆", "Piston rod")
                                    : label("通孔轴套", "Flanged bushing");
}

solid::TurnedSection readSection(const GeometryWorkbench& workbench, const gt::model::GuiModel& model, int objectId) {
    const auto* selected = workbench.findObject(objectId);
    if (!selected) return {};
    auto stored = solid::turnedSection(selected->shape);
    if (!stored.points.empty()) return stored;
    const auto* body = model.findGeneralizedNode(selected->bodyNodeId);
    if (!body) return {};
    for (const auto& joint : model.constraints()) {
        if (joint.type != QStringLiteral("Prismatic") || joint.subnodeIds.size() < 4) continue;
        for (int side : {0, 1}) {
            const int end = joint.subnodeIds[side ? 3 : 0];
            if (model.ownerNodeIdForSubnode(end) != body->id) continue;
            const auto* a = model.findSubnode(end);
            const auto* b = model.findSubnode(joint.subnodeIds[side ? 2 : 1]);
            if (!a || !b) continue;
            const auto start = a->localCoord;
            const auto axis = (b->localCoord - start).normalized();
            if (axis.isNull()) continue;
            auto points = recoverProfile(*body, start, axis);
            if (!points.empty()) return {start, axis, std::move(points)};
        }
    }
    return {};
}

solid::Result makeShape(const solid::TurnedSection& section) {
    std::vector<QVector3D> points;
    points.reserve(section.points.size());
    for (auto p : section.points) points.emplace_back(float(p.y() * .0005), 0.f, float(p.x() * .001));
    const auto face = solid::makePolylineProfile(points);
    if (!face.ok()) return face;
    const auto revolved = solid::revolve(face.shape, {}, {0,0,1}, 360.);
    if (!revolved.ok()) return revolved;
    const auto& z = section.axis;
    const auto x = QVector3D::crossProduct(std::abs(z.y()) < .9f ? QVector3D(0,1,0) : QVector3D(1,0,0), z).normalized();
    const auto y = QVector3D::crossProduct(z, x).normalized();
    const auto& origin = section.origin;
    auto moved = solid::transformedRigid(revolved.shape,
        {x.x(),y.x(),z.x(),x.y(),y.y(),z.y(),x.z(),y.z(),z.z()}, {origin.x(),origin.y(),origin.z()});
    if (moved.ok()) moved.shape = solid::withTurnedSection(moved.shape, section);
    return moved;
}

int applyShape(GeometryWorkbench& workbench, int objectId, const QString& name, const solid::Shape& shape) {
    if (objectId > 0) {
        if (!workbench.replaceObjectShape(objectId, shape)) return 0;
    } else {
        QString title = name.trimmed();
        const auto& objects = workbench.objects();
        for (int n = 2; std::any_of(objects.begin(), objects.end(), [&](const auto& o) { return o.name == title; }); ++n)
            title = name.trimmed() + QStringLiteral(" %1").arg(n);
        objectId = workbench.addLinkedObject(shape, title);
    }
    workbench.finishExternalChanges();
    return objectId;
}

} // namespace gt::geometry::turned

namespace turned = gt::geometry::turned;

void MainWindow::createTurnedPart() {
    if (!geometryWorkbench_ || modelFileOpenRunning() || projectSaveInProgress_ || solveInProgress_
        || constructionSimulationRunning() || sectionOptimizationRunning_ || structuralOptimizationRunning()
        || std::any_of(backgroundSolveJobs_.cbegin(), backgroundSolveJobs_.cend(), [](const auto& job) { return job.running; })) return;
    if (geometryReconcileQueued_) reconcileGeometry();
    if (geometryWorkbench_->sessionActive()) geometryWorkbench_->cancelSession();
    const auto ids = geometryWorkbench_->selectedObjectIds();
    const auto* selected = ids.size() == 1 ? geometryWorkbench_->findObject(ids.front()) : nullptr;
    const auto section = turned::readSection(*geometryWorkbench_, guiModel_, selected ? selected->id : 0);
    const auto& existing = section.points;
    QDialog dialog(this);
    dialog.setObjectName("turnedPartDialog");
    dialog.setWindowTitle(label("轴与套筒", "Turned parts"));
    dialog.resize(gt::ui::dps(660, 580));
    auto* layout = new QVBoxLayout(&dialog);
    auto* selector = new QComboBox;
    if (!existing.empty()) selector->addItem(label("编辑 · %1", "Edit · %1").arg(selected->name), -1);
    for (auto kind : {turned::Preset::Sleeve, turned::Preset::Piston, turned::Preset::Bushing})
        selector->addItem(label("新建 · %1", "New · %1").arg(turned::presetName(kind)), int(kind));
    layout->addWidget(selector);
    auto* preview = new SectionPreview;
    preview->setMinimumHeight(gt::ui::dp(100));
    layout->addWidget(preview);
    auto* row = new QHBoxLayout;
    layout->addLayout(row, 1);
    auto* table = new QTableWidget(0, 2);
    table->setObjectName("turnedProfile");
    table->setHorizontalHeaderLabels({label("轴向位置 (mm)", "Position (mm)"), label("直径 (mm)", "Diameter (mm)")});
    table->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
    table->verticalHeader()->setDefaultSectionSize(gt::ui::dp(25));
    row->addWidget(table, 5);
    auto* right = new QVBoxLayout;
    row->addLayout(right, 4);
    auto* form = new QFormLayout;
    right->addLayout(form);
    auto* name = new QLineEdit;
    form->addRow(label("名称", "Name"), name);
    auto* direction = new QComboBox;
    direction->addItems({"X", "Y", "Z"});
    form->addRow(label("轴向", "Direction"), direction);
    QDoubleSpinBox* pos[3]{};
    for (int i = 0; i < 3; ++i) {
        pos[i] = new QDoubleSpinBox;
        pos[i]->setRange(-1.e9, 1.e9);
        pos[i]->setDecimals(6);
        pos[i]->setKeyboardTracking(false);
        form->addRow(label("起点 %1 (m)", "Start %1 (m)").arg(QChar('X' + i)), pos[i]);
    }
    auto* actions = new QHBoxLayout;
    auto* add = new QPushButton(label("插入行", "Insert"));
    auto* remove = new QPushButton(label("删除行", "Delete"));
    actions->addWidget(add);
    actions->addWidget(remove);
    right->addLayout(actions);
    auto* error = new QLabel;
    error->setWordWrap(true);
    error->setStyleSheet("color:#e27c58");
    right->addWidget(error);
    right->addStretch();
    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel);
    buttons->button(QDialogButtonBox::Cancel)->setText(label("取消", "Cancel"));
    layout->addWidget(buttons);
    const auto refresh = [&] {
        Profile points;
        for (int i = 0; i < table->rowCount(); ++i) {
            bool valid[2]{};
            double v[2]{};
            for (int c = 0; c < 2; ++c)
                if (auto* item = table->item(i,c)) v[c] = item->text().toDouble(&valid[c]);
            if (!valid[0] || !valid[1] || !std::isfinite(v[0]) || !std::isfinite(v[1]) || v[1] < 0.) {
                points.clear();
                break;
            }
            points.emplace_back(v[0], v[1]);
        }
        preview->section = std::move(points);
        preview->update();
        error->clear();
        buttons->button(QDialogButtonBox::Ok)->setEnabled(preview->section.size() >= 3);
    };
    const auto preset = [&] {
        const int kind = selector->currentData().toInt();
        const bool editing = kind < 0;
        const auto& points = editing ? existing : turned::profile(turned::Preset(kind));
        const QSignalBlocker block(table);
        table->setRowCount(int(points.size()));
        int r = 0;
        for (const auto& p : points) {
            table->setItem(r, 0, new QTableWidgetItem(QString::number(p.x(), 'g', 10)));
            table->setItem(r++, 1, new QTableWidgetItem(QString::number(p.y(), 'g', 10)));
        }
        name->setText(editing ? selected->name : turned::presetName(turned::Preset(kind)));
        name->setReadOnly(editing);
        direction->setEnabled(!editing);
        if (direction->count() > 3) direction->removeItem(3);
        if (editing) direction->addItem(label("原轴线", "Original axis"));
        direction->setCurrentIndex(editing ? 3 : 2);
        for (int i = 0; i < 3; ++i) {
            pos[i]->setEnabled(!editing);
            pos[i]->setValue(editing ? section.origin[i] : 0.);
        }
        buttons->button(QDialogButtonBox::Ok)->setText(editing ? label("更新截面", "Update") : label("创建", "Create"));
        refresh();
    };
    connect(selector, &QComboBox::currentIndexChanged, &dialog, preset);
    connect(table, &QTableWidget::cellChanged, &dialog, refresh);
    connect(add, &QPushButton::clicked, &dialog, [&] {
        const int r = table->currentRow() < 0 ? table->rowCount() : table->currentRow() + 1;
        table->insertRow(r);
        for (int c = 0; c < 2; ++c) table->setItem(r,c,new QTableWidgetItem);
        table->setCurrentCell(r,0);
        table->editItem(table->item(r,0));
        refresh();
    });
    connect(remove, &QPushButton::clicked, &dialog, [&] { table->removeRow(table->currentRow()); refresh(); });
    connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
    solid::Shape shape;
    connect(buttons, &QDialogButtonBox::accepted, &dialog, [&] {
        const bool edit = selector->currentData().toInt() < 0;
        if (edit && existing == preview->section) { dialog.reject(); return; }
        if (name->text().trimmed().isEmpty()) { error->setText(label("请输入名称", "Enter a name")); return; }
        QVector3D z = section.axis;
        if (!edit) { z = {}; z[direction->currentIndex()] = 1.f; }
        const auto origin = edit ? section.origin : QVector3D(float(pos[0]->value()), float(pos[1]->value()), float(pos[2]->value()));
        const auto built = turned::makeShape({origin, z, preview->section});
        if (!built.ok()) { error->setText(built.error); return; }
        shape = built.shape;
        dialog.accept();
    });
    preset();
    if (dialog.exec() != QDialog::Accepted || !prepareModellingMutation(ModellingMutationImpact::StructuralInvalidating, dialog.windowTitle())) return;
    const bool editing = selector->currentData().toInt() < 0;
    const int id = turned::applyShape(*geometryWorkbench_, editing ? ids.front() : 0, name->text(), shape);
    reconcileGeometry();
    geometryWorkbench_->setSelectedObjectIds({id});
    if (!editing) geometryWorkbench_->applyViewPreset(QStringLiteral("fit"));
}
