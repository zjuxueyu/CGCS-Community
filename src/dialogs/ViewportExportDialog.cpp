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

ViewportExportDialog::ViewportExportDialog(
    const SceneViewportWidget::DisplayStyle& currentStyle,
    bool gifMode,
    const std::function<QImage(const SceneViewportWidget::DisplayStyle&, const QSize&)>& previewProvider,
    QWidget* parent,
    bool realtimePaced)
    : QDialog(parent),
      gifMode_(gifMode),
      realtimePaced_(realtimePaced),
      settings_{currentStyle},
      previewProvider_(previewProvider) {
    setWindowTitle(gifMode_ ? QCoreApplication::translate("CGCS", "导出 MP4 动画")
                            : QCoreApplication::translate("CGCS", "导出云图图片"));
    auto* layout = new QVBoxLayout(this);
    layout->setContentsMargins(gt::ui::dp(14), gt::ui::dp(12), gt::ui::dp(14), gt::ui::dp(12));
    layout->setSpacing(gt::ui::dp(10));

    auto* contentLayout = new QHBoxLayout();
    contentLayout->setSpacing(gt::ui::dp(14));
    layout->addLayout(contentLayout);

    auto* leftPanel = new QWidget(this);
    leftPanel->setFixedWidth(gt::ui::dp(320));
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
    form->addRow(QCoreApplication::translate("CGCS", "输出尺寸"), sizeCombo_);

    widthScaleSpin_ = new QDoubleSpinBox(this);
    widthScaleSpin_->setRange(0.25, 4.0);
    widthScaleSpin_->setSingleStep(0.1);
    widthScaleSpin_->setDecimals(2);
    widthScaleSpin_->setValue(1.0);
    form->addRow(QCoreApplication::translate("CGCS", "单元粗细倍率"), widthScaleSpin_);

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
    connect(colorButton_, &QPushButton::clicked, this, [this]() {
        const QColor color = QColorDialog::getColor(selectedColor_, this, QCoreApplication::translate("CGCS", "选择导出背景颜色"));
        if (!color.isValid()) {
            return;
        }
        selectedColor_ = color;
        solidRadio_->setChecked(true);
        updateColorButton();
    });

    if (gifMode_) {
        fpsSpin_ = new QSpinBox(this);
        fpsSpin_->setRange(1, 30);
        fpsSpin_->setValue(8);
        if (realtimePaced_) {
            // 动力时程按真实物理时间自动定帧率（封顶 30fps），手动帧率不生效，置灰提示。
            fpsSpin_->setEnabled(false);
            fpsSpin_->setToolTip(
                QCoreApplication::translate("CGCS", "动力时程按真实时间自动定帧率（封顶 30fps），此处设置不生效。"));
        }
        form->addRow(QCoreApplication::translate("CGCS", "MP4 帧率"), fpsSpin_);
    }

    const QString noteText =
        gifMode_ ? (realtimePaced_
                        ? QStringLiteral("说明：动力时程 MP4 按真实物理时间抽帧导出（帧率自动、"
                                         "封顶 30fps），视频时长与实际时程一致；导出期间界面会逐帧切换。")
                        : QStringLiteral("说明：MP4 将按当前结果动画帧导出，导出期间界面会逐帧切换。"))
                 : QStringLiteral("说明：图片导出当前视图和当前云图状态，不修改工程数据。");
    auto* note = new QLabel(noteText, this);
    note->setWordWrap(true);
    note->setStyleSheet(QStringLiteral("color:#8a97a4; font-size:%1px;")
                            .arg(gt::ui::dp(11)));
    leftLayout->addWidget(note);

    auto* previewPanel = new QFrame(this);
    previewPanel->setObjectName(QStringLiteral("viewportExportPreviewPanel"));
    previewPanel->setMinimumWidth(gt::ui::dp(720));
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
    previewLabel_->setMinimumSize(QSize(gt::ui::dp(720), gt::ui::dp(430)));
    previewLabel_->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
    previewLayout->addWidget(previewLabel_, 1);
    previewInfoLabel_ = new QLabel(previewPanel);
    previewInfoLabel_->setObjectName(QStringLiteral("viewportExportPreviewInfo"));
    previewInfoLabel_->setWordWrap(true);
    previewLayout->addWidget(previewInfoLabel_);
    contentLayout->addWidget(previewPanel, 1);

    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, this);
    buttons->button(QDialogButtonBox::Ok)->setText(QCoreApplication::translate("CGCS", "导出"));
    buttons->button(QDialogButtonBox::Cancel)->setText(QCoreApplication::translate("CGCS", "取消"));
    connect(buttons, &QDialogButtonBox::accepted, this, &QDialog::accept);
    connect(buttons, &QDialogButtonBox::rejected, this, &QDialog::reject);
    layout->addWidget(buttons);

    auto refreshPreview = [this]() { updatePreview(); };
    connect(sizeCombo_, QOverload<int>::of(&QComboBox::currentIndexChanged), this, refreshPreview);
    connect(widthScaleSpin_, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, refreshPreview);
    connect(gradientRadio_, &QRadioButton::toggled, this, refreshPreview);
    connect(solidRadio_, &QRadioButton::toggled, this, refreshPreview);
    if (fpsSpin_ != nullptr) {
        connect(fpsSpin_, QOverload<int>::of(&QSpinBox::valueChanged), this, refreshPreview);
    }
    updatePreview();

    resize(gt::ui::dp(1180), gt::ui::dp(700));
    setMinimumSize(gt::ui::dp(1100), gt::ui::dp(660));
}

ViewportExportSettings ViewportExportDialog::settings(const QSize& fallbackSize) const {
    ViewportExportSettings result;
    result.displayStyle = settings_.displayStyle;
    const QSize selectedSize = sizeCombo_ != nullptr
                                   ? sizeCombo_->currentData().toSize()
                                   : QSize(1920, 1080);
    result.outputSize = selectedSize.isValid() ? selectedSize : fallbackSize;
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
    return result;
}

void ViewportExportDialog::updatePreview() {
    if (previewLabel_ == nullptr || previewProvider_ == nullptr) {
        return;
    }
    QSize previewSize = previewLabel_->size();
    if (!previewSize.isValid()
        || previewSize.width() < gt::ui::dp(320)
        || previewSize.height() < gt::ui::dp(200)) {
        previewSize = QSize(gt::ui::dp(720), gt::ui::dp(430));
    }
    const ViewportExportSettings current = settings(QSize(1280, 720));
    QSize previewRenderSize = current.outputSize;
    if (!previewRenderSize.isValid()) {
        previewRenderSize = QSize(1280, 720);
    }
    previewRenderSize.scale(QSize(1600, 1000), Qt::KeepAspectRatio);
    previewRenderSize.setWidth(std::max(previewRenderSize.width(), previewSize.width()));
    previewRenderSize.setHeight(std::max(previewRenderSize.height(), previewSize.height()));
    const QImage image = previewProvider_(current.displayStyle, previewRenderSize);
    if (image.isNull()) {
        previewLabel_->clear();
        if (previewInfoLabel_ != nullptr) {
            previewInfoLabel_->setText(QCoreApplication::translate("CGCS", "无法生成预览"));
        }
        return;
    }
    const QImage scaledPreview = image.scaled(previewLabel_->size(),
                                              Qt::KeepAspectRatio,
                                              Qt::SmoothTransformation);
    previewLabel_->setPixmap(QPixmap::fromImage(scaledPreview));
    if (previewInfoLabel_ != nullptr) {
        previewInfoLabel_->setText(QCoreApplication::translate("CGCS", "%1 × %2 | 粗细 %3x")
                                       .arg(current.outputSize.width())
                                       .arg(current.outputSize.height())
                                       .arg(widthScaleSpin_ != nullptr ? widthScaleSpin_->value() : 1.0,
                                            0,
                                            'f',
                                            2));
    }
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
