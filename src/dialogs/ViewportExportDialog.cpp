#include <QCoreApplication>
#include "dialogs/ViewportExportDialog.h"

#include <algorithm>

#include <QColorDialog>
#include <QComboBox>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QFrame>
#include <QHBoxLayout>
#include <QLabel>
#include <QPixmap>
#include <QPushButton>
#include <QRadioButton>
#include <QSizePolicy>
#include <QSpinBox>
#include <QVBoxLayout>

#include "ui/UiScale.h"
#include "ui/UiLanguage.h"
#include <QApplication>
#include <QElapsedTimer>
#include <QSignalBlocker>

#include <QCheckBox>
#include <QHeaderView>
#include <QSlider>
#include <QTableWidget>
#include <QTimer>
#include <cmath>
#include <memory>

namespace {
QString label(const char* zh, const char* en) {
    return QString::fromUtf8(gt::ui::isEnglish() ? en : zh);
}
} // namespace

SceneViewportWidget::CameraState ViewportExportSettings::cameraAt(double progress) const {
    if (keys.isEmpty()) return camera;
    auto next = std::upper_bound(keys.cbegin(), keys.cend(), progress,
        [](double p, const CameraKey& key) { return p < key.progress; });
    if (next == keys.cbegin()) return next->pose;
    if (next == keys.cend()) return keys.back().pose;
    const auto& a = *(next - 1);
    const auto& b = *next;
    const double t = (progress - a.progress) / (b.progress - a.progress);
    SceneViewportWidget::CameraState pose;
    // Unwrapped angles allow full orbits (+360), including several revolutions.
    pose.yawDeg = std::lerp(a.pose.yawDeg, b.pose.yawDeg, t);
    pose.pitchDeg = std::lerp(a.pose.pitchDeg, b.pose.pitchDeg, t);
    pose.zoomScale = std::exp(std::lerp(std::log(a.pose.zoomScale), std::log(b.pose.zoomScale), t));
    pose.panOffset = a.pose.panOffset * (1. - t) + b.pose.panOffset * t;
    return pose;
}

ViewportExportDialog::ViewportExportDialog(const SceneViewportWidget& viewport,
                                           bool movie, Preview preview,
                                           QWidget* parent, double duration, int resultCount)
    : QDialog(parent), preview_(std::move(preview)) {
    const bool realtimePaced = duration > 0.;
    initial_.outputSize = viewport.size();
    initial_.camera = viewport.cameraState();
    initial_.displayStyle = viewport.displayStyle();
    const auto& render = viewport.renderSettings();
    const auto view = viewport.describeView();
    const bool studio = render.studio() && !view.elementScalar && !view.nodalScalar;
    if (studio) {
        initial_.displayStyle.backgroundMode = render.gradient
            ? SceneViewportWidget::BackgroundMode::DefaultGradient : SceneViewportWidget::BackgroundMode::SolidColor;
        initial_.displayStyle.backgroundColor = render.background;
    }
    const auto& currentStyle = initial_.displayStyle;
    setWindowTitle(movie ? QCoreApplication::translate("CGCS", "导出 MP4 动画")
                         : QCoreApplication::translate("CGCS", "导出图片"));
    auto* timer = new QTimer(this);
    timer->setSingleShot(true);
    connect(timer, &QTimer::timeout, this, &ViewportExportDialog::updatePreview);
    auto refreshPreview = [timer] { timer->start(75); };
    auto* layout = new QVBoxLayout(this);
    layout->setContentsMargins(gt::ui::dp(14), gt::ui::dp(12), gt::ui::dp(14), gt::ui::dp(12));
    layout->setSpacing(gt::ui::dp(10));

    auto* contentLayout = new QHBoxLayout();
    contentLayout->setSpacing(gt::ui::dp(14));
    layout->addLayout(contentLayout);

    auto* leftPanel = new QWidget(this);
    leftPanel->setMinimumWidth(gt::ui::dp(gt::ui::isEnglish() ? 375 : 320));
    auto* leftLayout = new QVBoxLayout(leftPanel);
    leftLayout->setContentsMargins(0, 0, 0, 0);
    leftLayout->setSpacing(gt::ui::dp(10));
    contentLayout->addWidget(leftPanel, 0);

    auto* form = new QFormLayout();
    form->setLabelAlignment(Qt::AlignRight | Qt::AlignVCenter);
    form->setHorizontalSpacing(gt::ui::dp(10));
    form->setVerticalSpacing(gt::ui::dp(8));
    leftLayout->addLayout(form);

    sizeCombo_ = new QComboBox(this);
    sizeCombo_->addItem(QCoreApplication::translate("CGCS", "当前窗口尺寸"), QSize());
    sizeCombo_->addItem(QStringLiteral("1280 × 720"), QSize(1280, 720));
    sizeCombo_->addItem(QStringLiteral("1600 × 900"), QSize(1600, 900));
    sizeCombo_->addItem(QStringLiteral("1920 × 1080"), QSize(1920, 1080));
    sizeCombo_->addItem(QStringLiteral("2560 × 1440"), QSize(2560, 1440));
    sizeCombo_->addItem(QStringLiteral("3840 × 2160   4K UHD"), QSize(3840, 2160));
    sizeCombo_->setCurrentIndex(3);
    form->addRow(QCoreApplication::translate("CGCS", "输出尺寸"), sizeCombo_);

    widthScaleSpin_ = new QDoubleSpinBox(this);
    widthScaleSpin_->setRange(0.25, 4.0);
    widthScaleSpin_->setSingleStep(0.1);
    widthScaleSpin_->setDecimals(2);
    widthScaleSpin_->setValue(1.0);
    if (studio) widthScaleSpin_->hide();
    else form->addRow(QCoreApplication::translate("CGCS", "单元粗细倍率"), widthScaleSpin_);

    auto* backgroundRow = new QWidget(this);
    auto* backgroundLayout = new QHBoxLayout(backgroundRow);
    backgroundLayout->setContentsMargins(0, 0, 0, 0);
    backgroundLayout->setSpacing(gt::ui::dp(8));
    gradientRadio_ = new QRadioButton(QCoreApplication::translate("CGCS", "默认渐变"), backgroundRow);
    solidRadio_ = new QRadioButton(QCoreApplication::translate("CGCS", "纯色"), backgroundRow);
    colorButton_ = new QPushButton(QCoreApplication::translate("CGCS", "选择颜色"), backgroundRow);
    colorButton_->setFixedWidth(gt::ui::dp(88));
    backgroundLayout->addWidget(gradientRadio_);
    backgroundLayout->addWidget(solidRadio_);
    backgroundLayout->addWidget(colorButton_);
    backgroundLayout->addStretch(1);
    form->addRow(QCoreApplication::translate("CGCS", "背景"), backgroundRow);

    gradientRadio_->setChecked(currentStyle.backgroundMode
                               == SceneViewportWidget::BackgroundMode::DefaultGradient);
    solidRadio_->setChecked(currentStyle.backgroundMode
                            == SceneViewportWidget::BackgroundMode::SolidColor);
    selectedColor_ = currentStyle.backgroundColor;
    updateColorButton();
    connect(colorButton_, &QPushButton::clicked, this, [this, refreshPreview]() {
        const QColor color = QColorDialog::getColor(selectedColor_, this, QCoreApplication::translate("CGCS", "选择导出背景颜色"));
        if (!color.isValid()) {
            return;
        }
        selectedColor_ = color;
        solidRadio_->setChecked(true);
        updateColorButton();
        refreshPreview();
    });

    if (!movie) {
        transparent_ = new QCheckBox(label("透明背景 PNG", "Transparent PNG"), this);
        transparent_->setEnabled(studio);
        transparent_->setToolTip(studio ? label("隐藏背景与地面", "Hide background and ground")
                                        : label("请切换至真实或展示模式，并关闭云图。", "Use Realistic or Presentation mode with contours off."));
        connect(transparent_, &QCheckBox::toggled, backgroundRow, &QWidget::setDisabled);
        connect(transparent_, &QCheckBox::toggled, this, refreshPreview);
        form->addRow(transparent_);
    }
    if (studio) {
        quality_ = new QCheckBox(label("高画质", "High quality"), this);
        quality_->setChecked(!movie);
        quality_->setToolTip(label("提高阴影分辨率，并在显存允许时超采样。", "Increase shadow resolution and supersample when memory allows."));
        connect(quality_, &QCheckBox::toggled, this, refreshPreview);
        form->addRow(quality_);
    }
    if (movie) {
        fpsSpin_ = new QSpinBox(this);
        fpsSpin_->setRange(1, 60);
        fpsSpin_->setSuffix(QStringLiteral(" fps"));
        fpsSpin_->setValue(realtimePaced ? 60 : 8);
        if (realtimePaced) fpsSpin_->setToolTip(label("按实际时间和播放倍率采样，帧率不改变播放速度。", "Sampling follows simulation time and playback speed."));
        form->addRow(label("帧率", "Frame rate"), fpsSpin_);
        if (realtimePaced) {
            blur_ = new QCheckBox(label("运动模糊", "Motion blur"), this);
            blur_->setToolTip(label("半帧曝光，每帧采样 4 次。仅在导出时生效。", "Four samples over half a frame during export only."));
            form->addRow(blur_);
        }
        follow_ = new QComboBox(this);
        follow_->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
        follow_->addItem(label("固定视点", "Fixed view"), 0);
        follow_->addItem(label("结构中心", "Structure center"), -1);
        if (const auto* model = viewport.displayedModel()) {
            for (const auto& node : model->generalizedNodes()) {
                if (node.subnodes.size() < 2 && node.meshVertices.empty()) continue;
                follow_->addItem(QStringLiteral("#%1  %2").arg(node.id).arg(node.name), node.id);
            }
        }
        form->addRow(label("跟踪", "Follow"), follow_);
        connect(follow_, &QComboBox::currentIndexChanged, this, refreshPreview);
        useKeys_ = new QCheckBox(label("相机关键帧", "Camera keyframes"), this);
        form->addRow(useKeys_);
    }
    leftLayout->addStretch();
    auto* previewPanel = new QFrame(this);
    previewPanel->setObjectName(QStringLiteral("viewportExportPreviewPanel"));
    previewPanel->setMinimumWidth(gt::ui::dp(520));
    previewPanel->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
    previewPanel->setStyleSheet(QStringLiteral(R"(
        QFrame#viewportExportPreviewPanel {
            background: #1a1f25;
            border: 1px solid #2c333b;
            border-radius: %1px;
        }
        QLabel#viewportExportPreviewTitle {
            color: #dde5ec;
            font: %2px "Microsoft YaHei", "Microsoft YaHei UI", Arial;
            font-weight: 600;
            background: transparent;
        }
        QLabel#viewportExportPreviewImage {
            background: #12161b;
            border: 1px solid #2c333b;
            border-radius: %3px;
        }
        QLabel#viewportExportPreviewInfo {
            color: #8a97a4;
            font: %4px "Microsoft YaHei", "Microsoft YaHei UI", Arial;
            background: transparent;
        }
    )")
        .arg(gt::ui::dp(10))
        .arg(gt::ui::dp(11))
        .arg(gt::ui::dp(8))
        .arg(gt::ui::dp(10)));
    auto* previewLayout = new QVBoxLayout(previewPanel);
    previewLayout->setContentsMargins(gt::ui::dp(10), gt::ui::dp(10), gt::ui::dp(10), gt::ui::dp(10));
    previewLayout->setSpacing(gt::ui::dp(8));
    auto* previewTitle = new QLabel(QCoreApplication::translate("CGCS", "预览"), previewPanel);
    previewTitle->setObjectName(QStringLiteral("viewportExportPreviewTitle"));
    previewLayout->addWidget(previewTitle);
    previewLabel_ = new QLabel(previewPanel);
    previewLabel_->setObjectName(QStringLiteral("viewportExportPreviewImage"));
    previewLabel_->setAlignment(Qt::AlignCenter);
    previewLabel_->setMinimumSize(QSize(gt::ui::dp(520), gt::ui::dp(275)));
    previewLabel_->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Ignored);
    previewLayout->addWidget(previewLabel_, 1);
    previewInfoLabel_ = new QLabel(previewPanel);
    previewInfoLabel_->setObjectName(QStringLiteral("viewportExportPreviewInfo"));
    previewInfoLabel_->setWordWrap(true);
    previewLayout->addWidget(previewInfoLabel_);
    if (movie) {
        scrub_ = new QSlider(Qt::Horizontal, this);
        scrub_->setRange(0, 1000);
        auto* controls = new QHBoxLayout;
        auto* play = new QPushButton(label("播放", "Play"), this);
        play->setCheckable(true);
        controls->addWidget(play);
        controls->addWidget(scrub_, 1);
        previewLayout->addLayout(controls);
        auto* playback = new QTimer(this);
        playback->setInterval(16);
        playback->setTimerType(Qt::PreciseTimer);
        auto clock = std::make_shared<QElapsedTimer>();
        connect(play, &QPushButton::toggled, this, [=, this](bool checked) {
            clock->invalidate();
            play->setText(checked ? label("暂停", "Pause") : label("播放", "Play"));
            if (!checked) {
                playback->stop();
                return;
            }
            if (scrub_->value() == scrub_->maximum()) scrub_->setValue(0);
            timer->stop();
            playback->start();
        });
        connect(playback, &QTimer::timeout, this,
                [this, play, duration, resultCount, clock, start = 0.]() mutable {
            if (!clock->isValid()) {
                start = scrub_->value() * .001;
                clock->start();
            }
            const double length = duration > 0. ? duration : std::max(1, resultCount - 1) / double(fpsSpin_->value());
            const double progress = std::min(1., start + clock->nsecsElapsed() * 1.e-9 / length);
            const QSignalBlocker blocker(scrub_);
            scrub_->setValue(qRound(progress * scrub_->maximum()));
            updatePreview();
            if (progress >= 1.) {
                play->setChecked(false);
            }
        });
        connect(scrub_, &QSlider::sliderPressed, this, [play] { play->setChecked(false); });
        connect(this, &QDialog::finished, playback, &QTimer::stop);
        connect(scrub_, &QSlider::valueChanged, this, refreshPreview);
        auto* keyPanel = new QWidget(this);
        auto* keyLayout = new QVBoxLayout(keyPanel);
        keyLayout->setContentsMargins(0, 0, 0, 0);
        keys_ = new QTableWidget(0, 6, keyPanel);
        keys_->setHorizontalHeaderLabels({label("进度 %", "Time %"), label("方位 °", "Yaw °"), label("俯仰 °", "Pitch °"),
                                         label("缩放", "Zoom"), label("平移 X", "Pan X"), label("平移 Y", "Pan Y")});
        keys_->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
        keys_->setSelectionBehavior(QAbstractItemView::SelectRows);
        keys_->setSelectionMode(QAbstractItemView::SingleSelection);
        keys_->setFixedHeight(gt::ui::dp(145));
        keyLayout->addWidget(keys_);
        auto* row = new QHBoxLayout;
        auto* add = new QPushButton(label("在预览位置添加", "Add at playhead"), this);
        auto* remove = new QPushButton(label("删除", "Delete"), this);
        auto* orbit = new QPushButton(label("环绕一周", "Orbit 360°"), this);
        row->addWidget(add);
        row->addWidget(remove);
        row->addWidget(orbit);
        row->addStretch();
        keyLayout->addLayout(row);
        previewLayout->addWidget(keyPanel);
        keyPanel->hide();
        auto populate = [this](float angle) {
            keys_->setRowCount(0);
            auto pose = initial_.camera;
            addKey(0., pose);
            pose.yawDeg += angle;
            addKey(1., pose);
        };
        populate(0.);
        connect(useKeys_, &QCheckBox::toggled, keyPanel, &QWidget::setVisible);
        connect(useKeys_, &QCheckBox::toggled, this, refreshPreview);
        connect(orbit, &QPushButton::clicked, this, [populate, refreshPreview] {
            populate(360.f);
            refreshPreview();
        });
        connect(remove, &QPushButton::clicked, this, [this, refreshPreview] {
            const auto selection = keys_->selectionModel()->selectedRows();
            if (!selection.empty()) keys_->removeRow(selection.first().row());
            refreshPreview();
        });
        connect(add, &QPushButton::clicked, this, [this, play, refreshPreview] {
            play->setChecked(false);
            const double t = scrub_->value() * .001;
            addKey(t, settings().cameraAt(t));
            refreshPreview();
        });
        connect(qApp, &QApplication::focusChanged, this, [this, play](QWidget*, QWidget* current) {
            if (!current || !keys_->isAncestorOf(current)) return;
            const int row = keys_->rowAt(current->mapTo(keys_->viewport(), current->rect().center()).y());
            if (row < 0) return;
            play->setChecked(false);
            keys_->selectionModel()->select(keys_->model()->index(row, 0),
                QItemSelectionModel::ClearAndSelect | QItemSelectionModel::Rows);
            const auto* box = qobject_cast<QDoubleSpinBox*>(keys_->cellWidget(row, 0));
            if (box) scrub_->setValue(qRound(box->value() * 10.));
        });
    }
    contentLayout->addWidget(previewPanel, 1);

    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, this);
    buttons->button(QDialogButtonBox::Ok)->setText(QCoreApplication::translate("CGCS", "导出"));
    buttons->button(QDialogButtonBox::Cancel)->setText(QCoreApplication::translate("CGCS", "取消"));
    connect(buttons, &QDialogButtonBox::accepted, this, &QDialog::accept);
    connect(buttons, &QDialogButtonBox::rejected, this, &QDialog::reject);
    layout->addWidget(buttons);

    connect(sizeCombo_, QOverload<int>::of(&QComboBox::currentIndexChanged), this, refreshPreview);
    connect(widthScaleSpin_, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, refreshPreview);
    connect(gradientRadio_, &QRadioButton::toggled, this, refreshPreview);
    connect(solidRadio_, &QRadioButton::toggled, this, refreshPreview);
    if (fpsSpin_ != nullptr) {
        connect(fpsSpin_, QOverload<int>::of(&QSpinBox::valueChanged), this, refreshPreview);
    }
    for (auto* button : findChildren<QPushButton*>()) button->setAutoDefault(false);
    timer->start(0);
    resize(gt::ui::dp(1100), gt::ui::dp(670));
}

void ViewportExportDialog::addKey(double progress, const SceneViewportWidget::CameraState& pose) {
    int row = 0;
    for (; row < keys_->rowCount(); ++row) {
        const auto* spin = qobject_cast<QDoubleSpinBox*>(keys_->cellWidget(row, 0));
        if (std::abs(spin->value() - progress * 100.) < 1.e-5) {
            keys_->selectRow(row);
            return;
        }
        if (spin->value() > progress * 100.) break;
    }
    keys_->insertRow(row);
    const auto addCell = [this, row](int column, double value, double low, double high, int precision) {
        auto* spin = new QDoubleSpinBox(keys_);
        spin->setButtonSymbols(QAbstractSpinBox::NoButtons);
        spin->setDecimals(precision);
        spin->setRange(low, high);
        spin->setValue(value);
        spin->setKeyboardTracking(false);
        spin->setAlignment(Qt::AlignCenter);
        keys_->setCellWidget(row, column, spin);
        connect(spin, &QDoubleSpinBox::valueChanged, this, [this, spin] {
            for (int r = 0; r < keys_->rowCount(); ++r) {
                for (int c = 0; c < keys_->columnCount(); ++c) {
                    if (keys_->cellWidget(r, c) != spin) continue;
                    keys_->selectionModel()->select(keys_->model()->index(r, 0),
                        QItemSelectionModel::ClearAndSelect | QItemSelectionModel::Rows);
                    auto* progressSpin = qobject_cast<QDoubleSpinBox*>(keys_->cellWidget(r, 0));
                    scrub_->setValue(qRound(progressSpin->value() * 10.));
                    updatePreview();
                    return;
                }
            }
        });
    };
    addCell(0, progress * 100., 0., 100., 1);
    addCell(1, pose.yawDeg, -36000., 36000., 2);
    addCell(2, pose.pitchDeg, -89., 89., 2);
    addCell(3, pose.zoomScale, .0001, 100000., 4);
    addCell(4, pose.panOffset.x(), -100000., 100000., 1);
    addCell(5, pose.panOffset.y(), -100000., 100000., 1);
    keys_->selectRow(row);
}

ViewportExportSettings ViewportExportDialog::settings() const {
    ViewportExportSettings result = initial_;
    const QSize selectedSize = sizeCombo_ != nullptr
                                   ? sizeCombo_->currentData().toSize()
                                   : QSize(1920, 1080);
    result.outputSize = selectedSize.isValid() ? selectedSize : initial_.outputSize;
    result.outputSize.setWidth(std::clamp(result.outputSize.width(), 320, 7680));
    result.outputSize.setHeight(std::clamp(result.outputSize.height(), 240, 4320));

    const double scale = widthScaleSpin_ != nullptr ? widthScaleSpin_->value() : 1.0;
    result.displayStyle.cableWidth = std::max(0.1, result.displayStyle.cableWidth * scale);
    result.displayStyle.rodWidth = std::max(0.1, result.displayStyle.rodWidth * scale);
    result.displayStyle.beamWidth = std::max(0.1, result.displayStyle.beamWidth * scale);
    result.displayStyle.nodeSize = std::max(1.0, result.displayStyle.nodeSize * scale);
    result.displayStyle.backgroundMode =
        solidRadio_ != nullptr && solidRadio_->isChecked()
            ? SceneViewportWidget::BackgroundMode::SolidColor
            : SceneViewportWidget::BackgroundMode::DefaultGradient;
    result.displayStyle.backgroundColor = selectedColor_;
    result.fps = fpsSpin_ != nullptr ? fpsSpin_->value() : 8;
    result.highQuality = quality_ && quality_->isChecked();
    result.transparent = transparent_ && transparent_->isChecked();
    result.motionBlur = blur_ && blur_->isChecked();
    result.follow = follow_ ? follow_->currentData().toInt() : 0;
    if (useKeys_ && useKeys_->isChecked()) {
        for (int row = 0; row < keys_->rowCount(); ++row) {
            auto value = [this, row](int col) {
                return qobject_cast<QDoubleSpinBox*>(keys_->cellWidget(row, col))->value();
            };
            result.keys.push_back({value(0) * .01, {float(value(1)), float(value(2)), float(value(3)),
                                                     QPointF(value(4), value(5))}});
        }
        std::stable_sort(result.keys.begin(), result.keys.end(),
            [](const auto& a, const auto& b) { return a.progress < b.progress; });
    }
    return result;
}

void ViewportExportDialog::updatePreview() {
    if (!preview_ || !isVisible()) return;
    const auto current = settings();
    const double progress = scrub_ ? scrub_->value() * .001 : 0.;
    const QSize size = current.outputSize.scaled(previewLabel_->size(), Qt::KeepAspectRatio);
    const QImage image = preview_(current, size, progress);
    previewLabel_->setPixmap(QPixmap::fromImage(image));
    previewInfoLabel_->setText(image.isNull() ? label("无法生成预览", "Preview unavailable")
        : QStringLiteral("%1 × %2").arg(current.outputSize.width()).arg(current.outputSize.height())
          + (scrub_ ? QStringLiteral("   ·   %1%").arg(progress * 100., 0, 'f', 1) : QString()));
}

void ViewportExportDialog::updateColorButton() {
    if (colorButton_ == nullptr) {
        return;
    }
    colorButton_->setStyleSheet(QStringLiteral(
                                    "QPushButton { background:%1; color:%2; border:1px solid #3a4550; border-radius:5px; padding:4px 8px; }")
                                    .arg(selectedColor_.name(),
                                         selectedColor_.lightness() < 128 ? QStringLiteral("#ffffff")
                                                                          : QStringLiteral("#20313d")));
}
