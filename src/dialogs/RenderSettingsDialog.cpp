#include "dialogs/RenderSettingsDialog.h"

#include "ui/UiLanguage.h"
#include "ui/UiScale.h"

#include <QCheckBox>
#include <QColorDialog>
#include <QComboBox>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QFileDialog>
#include <QFileInfo>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QPushButton>
#include <QScreen>
#include <QSettings>
#include <QSignalBlocker>
#include <QSlider>
#include <QTabWidget>
#include <QVBoxLayout>
#include <algorithm>
#include <cmath>
#include <iterator>
#include <type_traits>
#include <vector>

namespace RenderSettingsDialog {
namespace {
using gt::rendering::RenderMode;
using gt::ui::dp;
QString label(const char* zh, const char* en) {
    return QString::fromUtf8(gt::ui::isEnglish() ? en : zh);
}

struct NumericField {
    const char* key;
    double Settings::*member;
    double low;
    double high;
    double step;
};

constexpr NumericField fields[] = {
    {"sunAzimuth", &Settings::sunAzimuth, -180., 180., 1.},
    {"sunElevation", &Settings::sunElevation, 1., 90., 1.},
    {"sunIntensity", &Settings::sunIntensity, 0., 3., .01},
    {"environmentIntensity", &Settings::environmentIntensity, 0., 3., .01},
    {"exposure", &Settings::exposure, -3., 3., .01},
    {"shadowStrength", &Settings::shadowStrength, 0., 1., .01},
    {"occlusionStrength", &Settings::occlusionStrength, 0., 1., .01},
    {"focus", &Settings::focus, -1., 1., .01},
    {"blur", &Settings::blur, 0., 12., .1},
    {"minDiameter", &Settings::minDiameter, 0., 12., .1},
    {"edgeRadius", &Settings::edgeRadius, 0., .08, .001},
};

void transfer(Settings& s, bool write) {
    QSettings prefs;
    prefs.beginGroup(QStringLiteral("viewport/rendering"));
    auto property = [&](const QString& key, auto& value) {
        if (write) {
            prefs.setValue(key, value);
        } else {
            using T = std::decay_t<decltype(value)>;
            const auto stored = prefs.value(key);
            if (stored.canConvert<T>()) value = stored.value<T>();
        }
    };
    int mode = int(s.mode);
    property(QStringLiteral("mode"), mode);
    if (mode >= int(RenderMode::Wireframe) && mode <= int(RenderMode::Presentation))
        s.mode = RenderMode(mode);
    property(QStringLiteral("shadows"), s.shadows);
    property(QStringLiteral("ambientOcclusion"), s.ambientOcclusion);
    property(QStringLiteral("ground"), s.ground);
    property(QStringLiteral("grid"), s.grid);
    property(QStringLiteral("gradient"), s.gradient);
    property(QStringLiteral("depthOfField"), s.depthOfField);
    property(QStringLiteral("shadowSize"), s.shadowSize);
    if (s.shadowSize != 1024 && s.shadowSize != 2048 && s.shadowSize != 4096)
        s.shadowSize = Settings{}.shadowSize;
    for (const auto& field : fields) {
        double& v = s.*field.member;
        property(QString::fromLatin1(field.key), v);
        v = std::isfinite(v) ? std::clamp(v, field.low, field.high) : Settings{}.*field.member;
    }
    property(QStringLiteral("background"), s.background);
    property(QStringLiteral("floorColor"), s.floorColor);
    if (!s.background.isValid()) s.background = Settings{}.background;
    if (!s.floorColor.isValid()) s.floorColor = Settings{}.floorColor;
    property(QStringLiteral("environmentFile"), s.environmentFile);
}
} // namespace

QString modeName(RenderMode mode) {
    switch (mode) {
    case RenderMode::Wireframe: return label("线框", "Wireframe");
    case RenderMode::Engineering: return label("工程", "Engineering");
    case RenderMode::Realistic: return label("真实", "Realistic");
    case RenderMode::Presentation: return label("展示", "Presentation");
    }
    return {};
}

Settings load() {
    Settings settings;
    // With no saved preference the original 3D master switch starts off.
    settings.mode = RenderMode::Wireframe;
    transfer(settings, false);
    return settings;
}

void save(const Settings& settings) {
    Settings copy = settings;
    transfer(copy, true);
}

bool edit(QWidget* parent, Settings& s, const std::function<void(const Settings&)>& preview) {
    QDialog dialog(parent);
    dialog.setObjectName(QStringLiteral("renderSettingsDialog"));
    dialog.setWindowTitle(label("渲染设置", "Rendering settings"));
    dialog.setStyleSheet(QStringLiteral(
        "QSlider::groove:horizontal { height: %1px; border-radius: %2px; background: rgba(125,145,164,90); }"
        "QSlider::sub-page:horizontal { border-radius: %2px; background: #4096e8; }"
        "QSlider::handle:horizontal { width: %3px; margin: -%4px 0; border-radius: %5px; background: #4096e8; }"
        "QSlider::handle:horizontal:hover { background: #66baff; }"
        "QSlider::sub-page:horizontal:disabled, QSlider::handle:horizontal:disabled { background: rgba(125,145,164,145); }")
        .arg(dp(4)).arg(dp(2)).arg(dp(14)).arg(dp(5)).arg(dp(7)));
    dialog.setMinimumWidth(dp(gt::ui::isEnglish() ? 432 : 385));
    auto* layout = new QVBoxLayout(&dialog);
    layout->setContentsMargins(dp(14), dp(14), dp(14), dp(14));
    layout->setSpacing(dp(12));
    auto* header = new QHBoxLayout;
    header->addWidget(new QLabel(label("显示模式", "Display mode")));
    auto* mode = new QComboBox;
    mode->setObjectName(QStringLiteral("renderModeCombo"));
    for (const auto m : {RenderMode::Wireframe, RenderMode::Engineering,
                         RenderMode::Realistic, RenderMode::Presentation})
        mode->addItem(modeName(m), int(m));
    header->addWidget(mode, 1);
    layout->addLayout(header);
    auto* tabs = new QTabWidget;
    layout->addWidget(tabs);
    auto* hint = new QLabel(label("切换到真实或展示模式以预览渲染效果。", "Select Realistic or Presentation to preview rendering."));
    hint->setWordWrap(true);
    layout->addWidget(hint);

    std::vector<std::function<void()>> refresh;
    auto sync = [&] {
        for (const auto& read : refresh) read();
        tabs->setEnabled(s.studio());
        hint->setVisible(!s.studio());
    };
    auto changed = [&] {
        sync();
        preview(s);
    };
    refresh.push_back([&] {
        const QSignalBlocker block(mode);
        mode->setCurrentIndex(mode->findData(int(s.mode)));
    });
    QObject::connect(mode, &QComboBox::currentIndexChanged, &dialog, [&](int) {
        s.mode = RenderMode(mode->currentData().toInt());
        changed();
    });
    auto page = [&](const QString& title) {
        auto* tab = new QWidget;
        tabs->addTab(tab, title);
        auto* form = new QFormLayout(tab);
        form->setContentsMargins(dp(14), dp(15), dp(14), dp(15));
        form->setHorizontalSpacing(dp(12));
        form->setVerticalSpacing(dp(10));
        form->setFieldGrowthPolicy(QFormLayout::AllNonFixedFieldsGrow);
        form->setLabelAlignment(Qt::AlignLeft | Qt::AlignVCenter);
        return form;
    };
    auto toggle = [&](QFormLayout* form, const QString& title, const char* key, bool Settings::*member) {
        auto* check = new QCheckBox(title);
        check->setObjectName(QStringLiteral("render_") + QString::fromLatin1(key));
        form->addRow(check);
        refresh.push_back([&, check, member] {
            const QSignalBlocker block(check);
            check->setChecked(s.*member);
        });
        QObject::connect(check, &QCheckBox::toggled, &dialog, [&, member](bool on) {
            s.*member = on;
            changed();
        });
    };
    auto number = [&](QFormLayout* form, const QString& title, double Settings::*member,
                      const QString& unit = {}, bool Settings::*enabled = nullptr) {
        const NumericField field = *std::find_if(std::begin(fields), std::end(fields),
            [member](const NumericField& f) { return f.member == member; });
        auto* row = new QWidget;
        auto* strip = new QHBoxLayout(row);
        strip->setContentsMargins(0, 0, 0, 0);
        auto* slider = new QSlider(Qt::Horizontal);
        const int count = qRound((field.high - field.low) / field.step);
        slider->setRange(0, count);
        slider->setPageStep(qMax(1, count / 10));
        auto* spin = new QDoubleSpinBox;
        const double scale = unit == QStringLiteral(" %") ? 100. : 1.;
        spin->setDecimals(qMax(0, qRound(-std::log10(field.step * scale))));
        spin->setRange(field.low * scale, field.high * scale);
        spin->setSuffix(unit);
        spin->setSingleStep(field.step * scale);
        spin->setKeyboardTracking(false);
        spin->setFixedWidth(dp(103));
        spin->setObjectName(QStringLiteral("render_") + QString::fromLatin1(field.key));
        slider->setObjectName(spin->objectName() + QStringLiteral("_slider"));
        strip->addWidget(slider, 1);
        strip->addWidget(spin);
        form->addRow(title, row);
        refresh.push_back([&, slider, spin, row, member, enabled, field, scale] {
            const QSignalBlocker blockSpin(spin), blockSlider(slider);
            slider->setValue(qRound((s.*member - field.low) / field.step));
            spin->setValue(s.*member * scale);
            row->setEnabled(!enabled || s.*enabled);
        });
        QObject::connect(slider, &QSlider::valueChanged, &dialog, [spin, field, scale](int value) {
            spin->setValue((field.low + field.step * value) * scale);
        });
        QObject::connect(spin, &QDoubleSpinBox::valueChanged, &dialog, [&, member, scale](double value) {
            s.*member = value / scale;
            preview(s);
        });
        QObject::connect(spin, &QDoubleSpinBox::valueChanged, &dialog, [slider, field, scale](double value) {
            const QSignalBlocker block(slider);
            slider->setValue(qRound((value / scale - field.low) / field.step));
        });
        return row;
    };
    auto color = [&](QFormLayout* form, const QString& title, const char* key, QColor Settings::*member) {
        auto* button = new QPushButton;
        button->setObjectName(QStringLiteral("render_") + QString::fromLatin1(key));
        form->addRow(title, button);
        refresh.push_back([&, button, member] {
            QPixmap sample(dp(34), dp(16));
            sample.fill(s.*member);
            button->setIcon(sample);
            button->setIconSize(sample.size());
            button->setText((s.*member).name().toUpper());
        });
        QObject::connect(button, &QPushButton::clicked, &dialog, [&, member, title] {
            const auto picked = QColorDialog::getColor(s.*member, &dialog, title);
            if (picked.isValid()) {
                s.*member = picked;
                changed();
            }
        });
    };

    auto* lighting = page(label("光照", "Lighting"));
    number(lighting, label("方位角", "Azimuth"), &Settings::sunAzimuth, QStringLiteral("°"));
    number(lighting, label("高度角", "Elevation"), &Settings::sunElevation, QStringLiteral("°"));
    number(lighting, label("主光强度", "Key light"), &Settings::sunIntensity);
    number(lighting, label("环境光强度", "Ambient light"), &Settings::environmentIntensity);
    number(lighting, label("曝光", "Exposure"), &Settings::exposure, QStringLiteral(" EV"));
    auto* environment = new QHBoxLayout;
    environment->setSpacing(dp(6));
    auto* filename = new QLineEdit;
    filename->setReadOnly(true);
    filename->setPlaceholderText(label("内置环境", "Built-in environment"));
    filename->setObjectName(QStringLiteral("render_environmentFile"));
    auto* browse = new QPushButton(label("选择…", "Browse…"));
    auto* clear = new QPushButton(label("清除", "Clear"));
    environment->addWidget(filename, 1);
    environment->addWidget(browse);
    environment->addWidget(clear);
    lighting->addRow(label("HDR 环境", "HDR map"), environment);
    refresh.push_back([&] {
        const QFileInfo info(s.environmentFile);
        filename->setText(!s.environmentFile.isEmpty() && !info.isReadable()
            ? label("文件不可用", "File unavailable") : info.fileName());
        filename->setToolTip(s.environmentFile);
        clear->setEnabled(!s.environmentFile.isEmpty());
    });
    QObject::connect(browse, &QPushButton::clicked, &dialog, [&] {
        const auto path = QFileDialog::getOpenFileName(&dialog, label("选择 HDR 环境", "Select HDR environment"),
                                                       s.environmentFile, QStringLiteral("Radiance HDR (*.hdr *.HDR)"));
        if (!path.isEmpty()) {
            s.environmentFile = path;
            changed();
        }
    });
    QObject::connect(clear, &QPushButton::clicked, &dialog, [&] {
        s.environmentFile.clear();
        changed();
    });

    auto* shadows = page(label("阴影", "Shadows"));
    toggle(shadows, label("投射阴影", "Cast shadows"), "shadows", &Settings::shadows);
    auto* resolution = new QComboBox;
    resolution->setObjectName(QStringLiteral("render_shadowSize"));
    for (int n : {1024, 2048, 4096})
        resolution->addItem(QStringLiteral("%1 × %1").arg(n), n);
    shadows->addRow(label("阴影分辨率", "Shadow map"), resolution);
    refresh.push_back([&] {
        const QSignalBlocker block(resolution);
        resolution->setEnabled(s.shadows);
        resolution->setCurrentIndex(resolution->findData(s.shadowSize));
    });
    QObject::connect(resolution, &QComboBox::currentIndexChanged, &dialog, [&](int) {
        s.shadowSize = resolution->currentData().toInt();
        preview(s);
    });
    number(shadows, label("阴影浓度", "Strength"), &Settings::shadowStrength, QStringLiteral(" %"), &Settings::shadows);
    toggle(shadows, label("环境光遮蔽", "Ambient occlusion"), "ambientOcclusion", &Settings::ambientOcclusion);
    number(shadows, label("遮蔽强度", "Occlusion"), &Settings::occlusionStrength, QStringLiteral(" %"), &Settings::ambientOcclusion);

    auto* scene = page(label("场景", "Scene"));
    color(scene, label("背景色", "Background"), "background", &Settings::background);
    toggle(scene, label("渐变背景", "Gradient background"), "gradient", &Settings::gradient);
    color(scene, label("地面颜色", "Floor color"), "floorColor", &Settings::floorColor);
    toggle(scene, label("显示虚拟地面", "Virtual floor"), "ground", &Settings::ground);
    toggle(scene, label("显示网格", "Grid"), "grid", &Settings::grid);

    auto* details = page(label("镜头与细节", "Camera"));
    toggle(details, label("景深", "Depth of field"), "depthOfField", &Settings::depthOfField);
    number(details, label("焦点偏移", "Focus offset"), &Settings::focus, {}, &Settings::depthOfField)
        ->setToolTip(label("正值向镜头移动，负值远离镜头。", "Positive values move the focus toward the camera."));
    number(details, label("模糊半径", "Blur radius"), &Settings::blur, QStringLiteral(" px"), &Settings::depthOfField);
    number(details, label("最小显示直径", "Min. diameter"), &Settings::minDiameter, QStringLiteral(" px"))
        ->setToolTip(label("设为 0 时按实际尺寸显示。", "Set to 0 to use physical dimensions."));
    number(details, label("方体圆角", "Box bevel"), &Settings::edgeRadius, QStringLiteral(" %"))
        ->setToolTip(label("按最短边长的百分比设置。", "Percentage of the shortest side."));

    auto* buttons = new QDialogButtonBox;
    auto* apply = buttons->addButton(label("应用", "Apply"), QDialogButtonBox::AcceptRole);
    buttons->addButton(label("取消", "Cancel"), QDialogButtonBox::RejectRole);
    auto* defaults = buttons->addButton(label("恢复默认", "Defaults"), QDialogButtonBox::ResetRole);
    layout->addWidget(buttons);
    for (auto* button : dialog.findChildren<QPushButton*>()) button->setAutoDefault(false);
    apply->setDefault(true);
    QObject::connect(defaults, &QPushButton::clicked, &dialog, [&] {
        const auto current = s.mode;
        s = Settings{};
        s.mode = current;
        changed();
    });
    QObject::connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
    QObject::connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
    sync();
    dialog.adjustSize();
    // Keep the viewport center visible during live preview.
    if (parent && parent->screen()) {
        auto area = parent->screen()->availableGeometry().intersected(parent->frameGeometry());
        if (area.width() > dialog.width() && area.height() > dialog.height())
            dialog.move(area.right() - dialog.width() - dp(24), area.center().y() - dialog.height() / 2);
    }
    return dialog.exec() == QDialog::Accepted;
}
} // namespace RenderSettingsDialog
