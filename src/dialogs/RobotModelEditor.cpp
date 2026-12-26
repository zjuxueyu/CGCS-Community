#include "dialogs/RobotWorkbench.h"
#include "analysis/ArticulatedModel.h"
#include "ui/UiLanguage.h"

#include <QAbstractButton>
#include <QApplication>
#include <QClipboard>
#include <QComboBox>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QFileDialog>
#include <QFormLayout>
#include <QHeaderView>
#include <QJsonDocument>
#include <QLabel>
#include <QLineEdit>
#include <QMessageBox>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QRegularExpression>
#include <QSaveFile>
#include <QSplitter>
#include <QTableWidget>
#include <QTabWidget>
#include <QTemporaryFile>
#include <QVBoxLayout>
#include <QtXml/QDomDocument>
#include <algorithm>
#include <cmath>

namespace gt::ui::robots {
namespace {
using namespace gt::analysis::robot;
QString ui(const char *zh, const char *en) { return QString::fromUtf8(isEnglish() ? en : zh); }
QString fmt(double x) { return QString::number(x, 'g', 15); }
QJsonArray coords(const V3 &v) { return {v.x(), v.y(), v.z()}; }
QJsonArray initial(const Model &model, const QJsonObject &spec) {
    if (spec.contains("qpos")) {
        const auto q = spec["qpos"].toArray();
        check(q.size() == model.n + int(model.floating), "Check qpos size after changing the model or base.");
        for (auto x : q)
            check(x.isDouble(), "Expected numeric qpos");
        return q;
    }
    auto kind = spec["profile"].toString();
    const bool go = kind == "go2" || kind == "flip";
    QJsonArray q;
    if (model.floating) {
        const auto &base = model.links.at(1);
        const Eigen::Quaterniond r(base.frame);
        q = {base.offset.x(), base.offset.y(), go ? .287 : base.offset.z(), r.w(), r.x(), r.y(), r.z()};
    }
    for (auto &link : model.links)
        if (link.dof >= 0)
            q.append(go ? (link.joint.contains("thigh") ? .9 : link.joint.contains("calf") ? -1.8 : 0.) : 0.);
    return q;
}
QTableWidget *table(const QStringList &headers, const char *name) {
    auto *w = new QTableWidget(0, headers.size());
    w->setObjectName(name);
    w->setHorizontalHeaderLabels(headers);
    w->setAlternatingRowColors(true);
    w->horizontalHeader()->setStretchLastSection(true);
    w->verticalHeader()->setDefaultSectionSize(27);
    return w;
}
void put(QTableWidget *t, int row, int col, QString text, bool editable = true) {
    auto *item = new QTableWidgetItem(text);
    if (!editable)
        item->setFlags(item->flags() & ~Qt::ItemIsEditable);
    t->setItem(row, col, item);
}
double number(QTableWidget *t, int r, int c) {
    bool ok = false;
    auto *i = t->item(r, c);
    double x = i ? i->text().trimmed().toDouble(&ok) : 0;
    check(ok && std::isfinite(x),
          ui("请检查数值，行 %1，列 %2", "Invalid value in row %1, column %2").arg(r + 1).arg(c + 1));
    return x;
}
void warn(QWidget *w, const std::exception &e) {
    QMessageBox::warning(w, ui("检查输入", "Check inputs"), QString::fromUtf8(e.what()));
}
Model parseSource(const QByteArray &source, bool floating) {
    QTemporaryFile f;
    check(f.open() && f.write(source) == source.size() && f.flush(), "Cannot write temporary model");
    f.close();
    return loadModel({{"model", f.fileName()}, {"floating", floating}});
}
bool addBody(QWidget *parent, QDomDocument &doc) {
    auto root = doc.documentElement();
    QDialog dlg(parent);
    dlg.setWindowTitle(ui("新增箱形连杆", "Add box link"));
    auto *form = new QFormLayout(&dlg);
    auto *parentLink = new QComboBox;
    for (auto n = root.firstChildElement("link"); !n.isNull(); n = n.nextSiblingElement("link"))
        parentLink->addItem(n.attribute("name"));
    auto *name = new QLineEdit(QString("link_%1").arg(parentLink->count() + 1));
    auto *kind = new QComboBox;
    kind->addItems({"revolute", "prismatic", "fixed"});
    auto *axis = new QLineEdit("0 1 0"), *xyz = new QLineEdit("0.36 0 0"),
         *size = new QLineEdit("0.25 0.05 0.05");
    auto *mass = new QDoubleSpinBox;
    mass->setDecimals(5);
    mass->setRange(.00001, 1.e6);
    mass->setValue(.5);
    form->addRow(ui("父连杆", "Parent"), parentLink);
    form->addRow(ui("名称", "Name"), name);
    form->addRow(ui("关节", "Joint"), kind);
    form->addRow(ui("转轴 / 导向", "Axis"), axis);
    form->addRow(ui("父系关节坐标 x y z / m", "Parent offset x y z / m"), xyz);
    form->addRow(ui("长宽高 / m", "Box dimensions / m"), size);
    form->addRow(ui("质量 / kg", "Mass / kg"), mass);
    form->addRow(
        new QLabel(ui("沿局部 +X 延伸，质心在箱体中央。", "Extends along local +X with a centered mass.")));
    auto *buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel);
    form->addRow(buttons);
    QObject::connect(buttons, &QDialogButtonBox::rejected, &dlg, &QDialog::reject);
    QObject::connect(buttons, &QDialogButtonBox::accepted, &dlg, [&] {
        try {
            const auto id = name->text().trimmed();
            check(!id.isEmpty() && parentLink->findText(id) < 0,
                  ui("连杆名称为空或重复", "Empty or duplicate link name"));
            auto triple = [](const QString &s) {
                auto parts = s.simplified().split(' ');
                check(parts.size() == 3, "Expected x y z");
                V3 v;
                for (int j = 0; j < 3; ++j) {
                    bool ok = false;
                    v[j] = parts[j].toDouble(&ok);
                    check(ok && std::isfinite(v[j]), "Invalid vector");
                }
                return v;
            };
            auto d = triple(size->text());
            check(d.minCoeff() > 0 && triple(axis->text()).norm() > 1.e-9, "Check size and joint axis");
            triple(xyz->text());
            auto element = [&](QDomElement p, QString tag, QMap<QString, QString> attrs) {
                auto e = doc.createElement(tag);
                for (auto i = attrs.begin(); i != attrs.end(); ++i)
                    e.setAttribute(i.key(), i.value());
                p.appendChild(e);
                return e;
            };
            const auto center = fmt(.5 * d.x()) + " 0 0";
            auto l = element(root, "link", {{"name", id}});
            auto in = element(l, "inertial", {});
            element(in, "origin", {{"xyz", center}});
            element(in, "mass", {{"value", fmt(mass->value())}});
            auto inertia = [&](int i) { return fmt(mass->value() * (d.squaredNorm() - d[i] * d[i]) / 12.); };
            element(in, "inertia",
                    {{"ixx", inertia(0)},
                     {"iyy", inertia(1)},
                     {"izz", inertia(2)},
                     {"ixy", "0"},
                     {"ixz", "0"},
                     {"iyz", "0"}});
            for (auto tag : {"visual", "collision"}) {
                auto c = element(l, tag, {});
                element(c, "origin", {{"xyz", center}});
                element(element(c, "geometry", {}), "box", {{"size", size->text()}});
            }
            auto joint = element(root, "joint", {{"name", id + "_joint"}, {"type", kind->currentText()}});
            element(joint, "parent", {{"link", parentLink->currentText()}});
            element(joint, "child", {{"link", id}});
            element(joint, "origin", {{"xyz", xyz->text()}});
            if (kind->currentText() != "fixed") {
                element(joint, "axis", {{"xyz", axis->text()}});
                QString range = kind->currentText() == "prismatic" ? "0.2" : "1.57";
                element(joint, "limit",
                        {{"lower", "-" + range}, {"upper", range}, {"effort", "20"}, {"velocity", "12"}});
            }
            dlg.accept();
        } catch (const std::exception &e) {
            warn(&dlg, e);
        }
    });
    return dlg.exec() == QDialog::Accepted;
}
} // namespace

QJsonObject preview(const QJsonObject &spec) {
    using namespace gt::analysis::robot;
    const auto m = loadModel(spec);
    const auto q = initial(m, spec);
    std::vector<V3> p(m.links.size(), V3::Zero());
    std::vector<M3> r(m.links.size(), M3::Identity());
    QJsonArray links, centers, orient, geoms, parents;
    double mass = 0;
    V3 com = V3::Zero();
    for (size_t i = 0; i < m.links.size(); ++i) {
        const auto &b = m.links[i];
        if (i == 1 && m.floating) {
            Eigen::Quaterniond qt(q.at(3).toDouble(), q.at(4).toDouble(), q.at(5).toDouble(),
                                  q.at(6).toDouble());
            check(qt.norm() > 1.e-10, "Zero quaternion");
            r[i] = qt.normalized().toRotationMatrix();
            p[i] = V3(q.at(0).toDouble(), q.at(1).toDouble(), q.at(2).toDouble());
        } else if (i) {
            p[i] = p[b.parent] + r[b.parent] * b.offset;
            r[i] = r[b.parent] * b.frame;
            if (b.dof >= 0) {
                double x = q.at(b.dof + int(m.floating)).toDouble();
                if (b.kind == Slide)
                    p[i] += r[i] * b.axis * x;
                if (b.kind == Hinge)
                    r[i] = r[i] * Eigen::AngleAxisd(x, b.axis).toRotationMatrix();
            }
        }
        links.append(coords(p[i]));
        parents.append(b.parent);
        com += b.mass * (p[i] + r[i] * b.com);
        mass += b.mass;
    }
    for (const auto &g : m.shapes) {
        geoms.append(QJsonArray{g.type, coords(g.size), g.link, g.size.norm()});
        centers.append(coords(p[g.link] + r[g.link] * g.center));
        M3 axes = r[g.link] * g.axes;
        QJsonArray values;
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j)
                values.append(axes(i, j));
        orient.append(values);
    }
    check(mass > 0, "Zero mass");
    QJsonArray frame{0., links, centers, orient, coords(com / mass), 0};
    QJsonObject body{{"parents", parents}, {"geoms", geoms}, {"frames", QJsonArray{frame}}};
    return {{"playback", body},       {"dof", m.n},
            {"mass", mass},           {"linkCount", int(m.links.size() - 1)},
            {"floating", m.floating}, {"shapes", int(m.shapes.size())}};
}

bool editModel(QWidget *parent, QByteArray &xml, bool floating) {
    QDialog dlg(parent);
    dlg.setWindowTitle(ui("机器人模型 · SI 单位", "Robot model · SI units"));
    dlg.resize(880, 625);
    auto *layout = new QVBoxLayout(&dlg);
    auto *tabs = new QTabWidget;
    auto *body = new QWidget;
    auto *box = new QVBoxLayout(body);
    auto *choice = new QComboBox;
    choice->setObjectName("robotElement");
    auto *source = new QPlainTextEdit;
    source->setPlainText(QString::fromUtf8(xml));
    auto *attributes =
        table({ui("属性路径", "Attribute"), ui("值 · SI 单位", "Value · SI units")}, "robotProperties");
    attributes->setColumnWidth(0, 380);
    auto *add = new QPushButton(ui("添加连杆…", "Add link…"));
    auto *row = new QHBoxLayout;
    row->addWidget(choice, 1);
    row->addWidget(add);
    box->addLayout(row);
    box->addWidget(attributes);
    auto *units = new QLabel(
        ui("坐标与尺寸用 m，质量用 kg，惯量用 kg·m²，角度用 rad。修改尺寸后请核对质量、惯量和碰撞形状。",
           "Use m, kg, kg·m² and rad. Check mass, inertia and collision shapes after resizing."));
    units->setWordWrap(true);
    box->addWidget(units);
    tabs->addTab(body, ui("连杆与关节", "Links and joints"));
    tabs->addTab(source, "URDF / MJCF");
    layout->addWidget(tabs);
    auto *buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel);
    auto *save = buttons->addButton(ui("导出模型…", "Export model…"), QDialogButtonBox::ActionRole);
    layout->addWidget(buttons);
    QDomDocument doc;
    QList<QDomElement> elements;
    QList<QDomAttr> fields;
    auto show = [&] {
        QSignalBlocker b(attributes);
        attributes->setRowCount(0);
        fields.clear();
        if (choice->currentIndex() < 0)
            return;
        std::function<void(QDomElement, QString)> visit = [&](QDomElement e, QString path) {
            auto map = e.attributes();
            for (int i = 0; i < map.length(); ++i) {
                auto attr = map.item(i).toAttr();
                int j = attributes->rowCount();
                attributes->insertRow(j);
                fields << attr;
                put(attributes, j, 0, path + " / " + attr.name(), false);
                put(attributes, j, 1, attr.value());
            }
            for (auto c = e.firstChildElement(); !c.isNull(); c = c.nextSiblingElement()) {
                if (c.tagName() != "body")
                    visit(c, path + " / " + c.tagName());
            }
        };
        auto e = elements.at(choice->currentIndex());
        visit(e, e.tagName());
    };
    auto parse = [&] {
        QSignalBlocker b(choice);
        choice->clear();
        elements.clear();
        auto raw = source->toPlainText();
        if (raw.contains("<!DOCTYPE", Qt::CaseInsensitive))
            throw std::invalid_argument("DTD not supported.");
        auto status = doc.setContent(raw);
        if (!status)
            throw std::invalid_argument(status.errorMessage.toStdString());
        const bool urdf = doc.documentElement().tagName() == "robot";
        add->setEnabled(urdf);
        const QStringList tags = urdf ? QStringList{"link", "joint"} : QStringList{"body"};
        for (auto tag : tags) {
            auto nodes = doc.elementsByTagName(tag);
            for (int k = 0; k < nodes.length(); ++k) {
                auto e = nodes.item(k).toElement();
                elements << e;
                choice->addItem(QString("%1   %2").arg(tag, e.attribute("name")));
            }
        }
        show();
    };
    auto raw = [&] {
        return tabs->currentIndex() == 0 ? doc.toByteArray(2) : source->toPlainText().toUtf8();
    };
    QObject::connect(attributes, &QTableWidget::cellChanged, &dlg, [&](int i, int col) {
        if (col == 1 && i >= 0 && i < fields.size())
            fields[i].setValue(attributes->item(i, 1)->text());
    });
    QObject::connect(choice, &QComboBox::currentIndexChanged, &dlg, show);
    QObject::connect(add, &QPushButton::clicked, &dlg, [&] {
        if (addBody(&dlg, doc)) {
            source->setPlainText(doc.toString(2));
            parse();
            choice->setCurrentIndex(choice->count() - 1);
        }
    });
    QObject::connect(tabs, &QTabWidget::currentChanged, &dlg, [&](int i) {
        if (i == 1)
            source->setPlainText(doc.toString(2));
        else
            try {
                parse();
            } catch (const std::exception &e) {
                QSignalBlocker b(tabs);
                tabs->setCurrentIndex(1);
                warn(&dlg, e);
            }
    });
    QObject::connect(buttons, &QDialogButtonBox::rejected, &dlg, &QDialog::reject);
    QObject::connect(buttons, &QDialogButtonBox::accepted, &dlg, [&] {
        try {
            const auto data = raw();
            parseSource(data, floating);
            xml = data;
            dlg.accept();
        } catch (const std::exception &e) {
            warn(&dlg, e);
        }
    });
    QObject::connect(save, &QPushButton::clicked, &dlg, [&] {
        try {
            auto bytes = raw();
            parseSource(bytes, floating);
            auto file = QFileDialog::getSaveFileName(&dlg, ui("导出模型", "Export model"),
                                                     bytes.contains("<robot") ? "model.urdf" : "model.xml");
            if (file.isEmpty())
                return;
            QSaveFile f(file);
            if (!f.open(QIODevice::WriteOnly) || f.write(bytes) != bytes.size() || !f.commit())
                throw std::runtime_error(f.errorString().toStdString());
        } catch (const std::exception &e) {
            warn(&dlg, e);
        }
    });
    try {
        parse();
    } catch (const std::exception &) {
        QSignalBlocker b(tabs);
        tabs->setCurrentIndex(1);
    }
    return dlg.exec() == QDialog::Accepted;
}

bool editDrives(QWidget *parent, QJsonObject &spec, bool preset) {
    using namespace gt::analysis::robot;
    const auto model = loadModel(spec);
    auto q = initial(model, spec);
    auto v = spec["qvel"].toArray();
    if (v.isEmpty())
        while (v.size() < model.n)
            v.append(0.);
    check(v.size() == model.n, "Check initial velocities");
    QDialog dlg(parent);
    dlg.setWindowTitle(ui("初始状态与关节控制", "Initial state and joint control"));
    dlg.resize(935, 675);
    auto *layout = new QVBoxLayout(&dlg);
    auto *tabs = new QTabWidget;
    layout->addWidget(tabs);
    auto *controls = new QWidget;
    auto *ctrlLayout = new QVBoxLayout(controls);
    auto *axes =
        table({ui("关节", "Joint"), ui("启用", "On"), "Kp", "Kd", ui("力矩 / 推力上限", "Effort limit"),
               ui("功率 / W", "Power / W"), ui("速度上限", "Speed limit")},
              "robotAxes");
    axes->setSelectionBehavior(QAbstractItemView::SelectRows);
    axes->setSelectionMode(QAbstractItemView::SingleSelection);
    axes->setColumnWidth(0, 185);
    axes->setColumnWidth(1, 65);
    axes->setColumnWidth(4, 145);
    auto *points = table({ui("时间 / s", "Time / s"), ui("位置 / rad 或 m", "Position / rad or m"),
                          ui("速度 / rad/s 或 m/s", "Speed / rad/s or m/s"),
                          ui("前馈 / N·m 或 N", "Feedforward / N·m or N")},
                         "robotKnots");
    points->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
    auto *caption = new QLabel;
    auto *buttons = new QHBoxLayout;
    buttons->addWidget(caption, 1);
    auto button = [&](QString text) {
        auto *b = new QPushButton(text);
        buttons->addWidget(b);
        return b;
    };
    auto *append = button(ui("增加点", "Add knot")), *remove = button(ui("删选中行", "Delete rows")),
         *paste = button(ui("从表格粘贴", "Paste rows"));
    ctrlLayout->addWidget(axes);
    ctrlLayout->addLayout(buttons);
    ctrlLayout->addWidget(points);
    auto *help = new QLabel(ui(
        "位置伺服使用 Kp 和 Kd，速度伺服设 Kp 为 0，直接力矩或推力设两者为 0。粘贴四列数据将替换当前轴时程。",
        "Set Kp to zero for speed control, both gains to zero for effort. Paste four columns to replace the "
        "active trajectory."));
    help->setWordWrap(true);
    ctrlLayout->addWidget(help);
    if (!preset)
        tabs->addTab(controls, ui("关节驱动", "Motors"));
    else {
        controls->setParent(&dlg);
        controls->hide();
    }
    auto *parameters = table({ui("控制量", "Control"), ui("数值", "Value")}, "robotParameters");
    parameters->setColumnWidth(0, 470);
    QStringList names;
    auto defaults = QJsonArray{};
    auto profile = spec["profile"].toString();
    if (profile == "flip") {
        defaults = {.11296503, 41.90953253, 23.43014016, .09925514, .084,
                    .5036997,  2.36479317,  .2657824,    .09213208, .90462434};
        names = ui("后腿延迟 / s|前膝前馈 / N·m|后膝前馈 / N·m|后腿蹬伸 / s|前腿蹬伸 / s|前髋目标 / "
                   "rad|后髋目标 / rad|蓄力髋偏角 / rad|收腿时间 / s|展开时刻 / s",
                   "Hind delay / s|Front knee feedforward / Nm|Rear knee feedforward / Nm|Rear extension / "
                   "s|Front extension / s|Front hip / rad|Rear hip / rad|Hip offset / rad|Tuck duration / "
                   "s|Release time / s")
                    .split('|');
    } else if (profile == "go2") {
        defaults = {12, .15, .9};
        names = ui("膝关节前馈 / N·m|伸腿时间 / s|前后腿分配系数",
                   "Knee feedforward / Nm|Extension / s|Front/rear balance")
                    .split('|');
    } else if (profile == "hopper") {
        defaults = {.08, .065, 360};
        names = ui("行程 / m|伸展时间 / s|弹簧刚度 / N/m", "Stroke / m|Extension / s|Spring stiffness / N/m")
                    .split('|');
    } else if (!preset) {
        defaults = {1., 1., 1.};
        names = ui("比例增益倍率|微分增益倍率|轨迹时间倍率", "Kp scale|Kd scale|Time scale").split('|');
    }
    auto parms = spec["parameters"].toArray();
    for (int i = 0; i < names.size(); ++i) {
        parameters->insertRow(i);
        put(parameters, i, 0, names[i], false);
        put(parameters, i, 1, fmt(parms.at(i).toDouble(defaults.at(i).toDouble())));
    }
    // Closed-loop settings are independent of the trajectory parameters
    // updated by the bounded search. Editing one must preserve the others.
    QStringList feedbackKeys;
    auto gain = [&](QString key, QString title, double fallback) {
        int row = parameters->rowCount();
        parameters->insertRow(row);
        feedbackKeys.append(key);
        put(parameters, row, 0, title, false);
        put(parameters, row, 1, fmt(spec[key].toDouble(fallback)));
    };
    if (profile == "flip") {
        gain("thighGain", ui("闭环 · 后髋修正增益", "Feedback · rear hip gain"), 1.);
        gain("delayGain", ui("闭环 · 后腿延迟修正增益", "Feedback · hind delay gain"), 0.);
    }
    if (profile == "flip" || profile == "go2")
        gain("recoveryDamping", ui("闭环 · 落地阻尼倍率", "Feedback · landing damping scale"), 2.5);
    if (!names.isEmpty())
        tabs->addTab(parameters, ui("动作参数", "Motion parameters"));
    else
        delete parameters;
    auto *pose = table({ui("自由度", "Coordinate"), ui("初始位置", "Position"), ui("初始速度", "Velocity")},
                       "robotPose");
    pose->setColumnWidth(0, 285);
    pose->setColumnWidth(1, 210);
    pose->setRowCount(q.size());
    tabs->addTab(pose, ui("起始构形与速度", "Initial pose and velocity"));
    if (model.floating) {
        for (int r = 0; r < 7; ++r) {
            put(pose, r, 0,
                QStringList{"X / m", "Y / m", "Z / m", "Quaternion w", "Quaternion x · ωx",
                            "Quaternion y · ωy", "Quaternion z · ωz"}[r],
                false);
            put(pose, r, 1, fmt(q.at(r).toDouble()));
            put(pose, r, 2, r == 3 ? QString() : fmt(v.at(r - (r > 3)).toDouble()), r != 3);
        }
    }
    auto servos = spec["servos"].toObject();
    QList<QJsonArray> trajectories;
    for (auto &link : model.links)
        if (link.dof >= 0) {
            const int pos = link.dof + int(model.floating);
            put(pose, pos, 0, link.joint + (link.kind == Hinge ? " / rad" : " / m"), false);
            put(pose, pos, 1, fmt(q.at(pos).toDouble()));
            put(pose, pos, 2, fmt(v.at(link.dof).toDouble()));
            int row = axes->rowCount();
            axes->insertRow(row);
            auto a = servos[link.joint].toObject();
            put(axes, row, 0, link.joint, false);
            auto *on = new QTableWidgetItem;
            on->setFlags(Qt::ItemIsUserCheckable | Qt::ItemIsEnabled | Qt::ItemIsSelectable);
            on->setCheckState(a.isEmpty() ? Qt::Unchecked : Qt::Checked);
            axes->setItem(row, 1, on);
            put(axes, row, 2, fmt(a["kp"].toDouble(40)));
            put(axes, row, 3, fmt(a["kd"].toDouble(3)));
            put(axes, row, 4, fmt(a["limit"].toDouble(std::min(12., link.limit))));
            put(axes, row, 5, fmt(a["power"].toDouble(120)));
            put(axes, row, 6, fmt(a["speed"].toDouble(std::min(12., link.speed))));
            auto pts = a["points"].toArray();
            if (pts.isEmpty())
                pts.append(QJsonArray{0., q.at(pos).toDouble(), 0., 0.});
            trajectories.append(pts);
        }

    int active = -1;
    auto stash = [&] {
        if (active < 0)
            return;
        QJsonArray a;
        for (int i = 0; i < points->rowCount(); ++i) {
            QJsonArray pt;
            for (int k = 0; k < 4; ++k)
                pt.append(points->item(i, k) ? points->item(i, k)->text() : QString());
            a.append(pt);
        }
        trajectories[active] = a;
    };
    auto load = [&](int i) {
        if (i < 0 || i == active)
            return;
        stash();
        active = i;
        points->setRowCount(0);
        caption->setTextFormat(Qt::PlainText);
        caption->setText(axes->item(i, 0)->text() + ui(" · 驱动时程", " · control knots"));
        for (auto p : trajectories[i]) {
            auto a = p.toArray();
            int r = points->rowCount();
            points->insertRow(r);
            for (int k = 0; k < 4; ++k)
                put(points, r, k, a.at(k).isDouble() ? fmt(a.at(k).toDouble()) : a.at(k).toString());
        }
    };
    QObject::connect(axes, &QTableWidget::currentCellChanged, &dlg, [&](int i, int, int, int) { load(i); });
    if (axes->rowCount() > 0)
        axes->setCurrentCell(0, 0);
    QObject::connect(append, &QPushButton::clicked, &dlg, [&] {
        if (active < 0)
            return;
        int r = points->rowCount();
        points->insertRow(r);
        for (int k = 0; k < 4; ++k) {
            auto *prev = r ? points->item(r - 1, k) : nullptr;
            put(points, r, k, fmt(prev ? prev->text().toDouble() + (k == 0 ? .1 : 0.) : 0.));
        }
        points->setCurrentCell(r, 1);
    });
    QObject::connect(remove, &QPushButton::clicked, &dlg, [&] {
        for (int r = points->rowCount() - 1; r >= 0; --r)
            if (points->selectionModel()->rowIntersectsSelection(r, QModelIndex()))
                points->removeRow(r);
    });
    QObject::connect(paste, &QPushButton::clicked, &dlg, [&] {
        if (active < 0)
            return;
        auto lines = QApplication::clipboard()->text().trimmed().split('\n', Qt::SkipEmptyParts);
        QList<QStringList> rows;
        for (auto &line : lines) {
            auto cols = line.trimmed().split(QRegularExpression("[,;\\s]+"), Qt::SkipEmptyParts);
            if (cols.size() != 4 || lines.size() > 10000) {
                QMessageBox::warning(
                    &dlg, "CGCS",
                    ui("请粘贴四列数值，最多 10000 行。", "Paste four columns, up to 10000 rows."));
                return;
            }
            rows << cols;
        }
        if (rows.isEmpty())
            return;
        points->setRowCount(rows.size());
        for (int r = 0; r < rows.size(); ++r)
            for (int k = 0; k < 4; ++k)
                put(points, r, k, rows[r][k]);
    });
    auto *ok = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel);
    layout->addWidget(ok);
    QObject::connect(ok, &QDialogButtonBox::rejected, &dlg, &QDialog::reject);
    QObject::connect(ok, &QDialogButtonBox::accepted, &dlg, [&] {
        try {
            auto safe = spec;
            QJsonArray newQ, newV;
            for (int i = 0; i < pose->rowCount(); ++i) {
                newQ.append(number(pose, i, 1));
                if (!model.floating || i != 3)
                    newV.append(number(pose, i, 2));
            }
            safe["qpos"] = newQ;
            safe["qvel"] = newV;
            if (!names.isEmpty()) {
                QJsonArray a;
                for (int i = 0; i < names.size(); ++i)
                    a.append(number(parameters, i, 1));
                safe["parameters"] = a;
                for (int j = 0; j < feedbackKeys.size(); ++j) {
                    auto key = feedbackKeys[j];
                    double x = number(parameters, int(names.size()) + j, 1);
                    check(key == "recoveryDamping" ? (x >= .5 && x <= 4.)
                                                   : std::abs(x) <= (key == "thighGain" ? 3. : .3),
                          ui("请检查反馈参数范围", "Check the range of feedback parameter") + " · " + key);
                    safe[key] = x;
                }
            }
            if (!preset) {
                stash();
                QJsonObject motors;
                for (int i = 0; i < axes->rowCount(); ++i)
                    if (axes->item(i, 1)->checkState() == Qt::Checked) {
                        auto name = axes->item(i, 0)->text();
                        QJsonObject chan;
                        for (int j = 2; j <= 6; ++j) {
                            double x = number(axes, i, j);
                            check(j < 4 ? x >= 0 : x > 0,
                                  ui("请检查增益与上限", "Check gains and limits") + " · " + name);
                            chan[QStringList{"kp", "kd", "limit", "power", "speed"}[j - 2]] = x;
                        }
                        double prev = -1;
                        QJsonArray knots;
                        for (auto pt : trajectories[i]) {
                            QJsonArray a;
                            for (auto val : pt.toArray()) {
                                bool valid = true;
                                double x = val.isDouble() ? val.toDouble() : val.toString().toDouble(&valid);
                                check(valid && std::isfinite(x),
                                      name + ui(" · 时程包含无效数字", " · invalid knot"));
                                a.append(x);
                            }
                            auto t = a.at(0).toDouble();
                            check(t >= 0 && t > prev,
                                  name + ui(" · 时间应严格递增", " · times must increase"));
                            prev = t;
                            knots.append(a);
                        }
                        check(!knots.isEmpty(), name + ui(" · 缺少时程", " · missing knots"));
                        chan["points"] = knots;
                        motors[name] = chan;
                    }
                safe["servos"] = motors;
                if (motors.isEmpty())
                    safe.remove("parameters");
            }
            preview(safe);
            spec = safe;
            dlg.accept();
        } catch (const std::exception &e) {
            warn(&dlg, e);
        }
    });
    return dlg.exec() == QDialog::Accepted;
}
} // namespace gt::ui::robots
