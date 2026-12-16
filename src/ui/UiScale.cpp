#include "ui/UiScale.h"

#include <QApplication>
#include <QScreen>
#include <QSettings>
#include <QWidget>

#include <algorithm>
#include <cmath>

namespace {

double boundedScale(double value) {
    if (!std::isfinite(value) || value <= 0.0) {
        return 1.0;
    }
    return std::clamp(value, 0.9, 1.9);
}

QString px(double value) {
    return QString::number(gt::ui::dp(value));
}

} // namespace

namespace gt::ui {

UiScale& UiScale::instance() {
    static UiScale scale;
    return scale;
}

void UiScale::initialize(QScreen* screen) {
    loadUserScale();
    recompute(screen);
}

void UiScale::refreshForScreen(QScreen* screen) {
    recompute(screen);
}

void UiScale::loadUserScale() {
    QSettings settings;
    const QString raw = settings.value(QStringLiteral("ui/interfaceScale"), QStringLiteral("auto")).toString().trimmed().toLower();
    if (raw.isEmpty() || raw == QStringLiteral("auto")) {
        autoMode_ = true;
        userScale_ = 1.0;
        return;
    }

    autoMode_ = false;
    bool ok = false;
    double value = 1.0;
    if (raw.endsWith(QLatin1Char('%'))) {
        value = raw.left(raw.size() - 1).toDouble(&ok) / 100.0;
    } else {
        value = raw.toDouble(&ok);
        if (ok && value > 10.0) {
            value /= 100.0;
        }
    }
    if (ok) {
        userScale_ = boundedScale(value);
    } else {
        autoMode_ = true;
        userScale_ = 1.0;
    }
}

void UiScale::recompute(QScreen* screen) {
    QScreen* effectiveScreen = screen != nullptr ? screen : QApplication::primaryScreen();
    double dpiScale = 1.0;
    double geometryBoost = 1.0;
    if (effectiveScreen != nullptr) {
        const double dpi = effectiveScreen->logicalDotsPerInch();
        if (std::isfinite(dpi) && dpi > 1.0) {
            dpiScale = dpi / 96.0;
        }

        // Large 2K/4K displays often stay at 100% Windows scaling. Give them a
        // conservative default boost while keeping the setting user-adjustable.
        const QSize geometry = effectiveScreen->availableGeometry().size();
        const int longSide = std::max(geometry.width(), geometry.height());
        if (longSide >= 3800 && dpiScale < 1.2) {
            geometryBoost = 1.2;
        } else if (longSide >= 3000 && dpiScale < 1.1) {
            geometryBoost = 1.1;
        }
    }

    autoScale_ = boundedScale(std::max(dpiScale, geometryBoost));
    scale_ = autoMode_ ? autoScale_ : boundedScale(userScale_);
    fontScale_ = std::clamp(scale_, 0.95, 1.65);
}

int UiScale::dp(double value) const {
    return std::max(1, static_cast<int>(std::lround(value * scale_)));
}

QSize UiScale::size(double width, double height) const {
    return QSize(dp(width), dp(height));
}

QFont UiScale::font(double pointSize, bool bold, const QString& family) const {
    QFont result(family);
    result.setPointSizeF(pointSize * fontScale_);
    result.setBold(bold);
    return result;
}

void UiScale::applyApplicationFont() const {
    QFont appFont(QStringLiteral("Microsoft YaHei"));
    appFont.setFamilies({QStringLiteral("Microsoft YaHei"),
                         QStringLiteral("Microsoft YaHei UI"),
                         QStringLiteral("Arial"),
                         QStringLiteral("Segoe UI"),
                         QStringLiteral("Noto Sans SC")});
    appFont.setPointSizeF(9.0 * fontScale_);
    QApplication::setFont(appFont);
}

QString UiScale::globalStyleSheet() const {
    // 全局暗色基础样式：让全部对话框/菜单/输入控件自动继承深色主题，
    // 调色板与 MainWindow.cpp rootStyleSheet() 顶部注释保持一致。
    // 主窗口内带 objectName 的专属样式优先级更高，不受这里影响。
    return QStringLiteral(R"(
        QDialog, QMessageBox, QFileDialog {
            font-family: "Microsoft YaHei", "Microsoft YaHei UI", Arial, "Segoe UI";
            background: #1e242b;
            color: #d5dde5;
        }
        QDialog QLabel, QMessageBox QLabel, QCheckBox, QRadioButton {
            color: #c9d3dc;
        }
        QCheckBox::indicator,
        QAbstractItemView::indicator {
            width: %13px;
            height: %13px;
        }
        QCheckBox::indicator:unchecked,
        QAbstractItemView::indicator:unchecked {
            background: #151b22;
            border: 1px solid #657583;
            border-radius: %14px;
        }
        QCheckBox::indicator:unchecked:hover,
        QAbstractItemView::indicator:unchecked:hover {
            border-color: #8b9aa7;
        }
        QCheckBox::indicator:unchecked:disabled,
        QAbstractItemView::indicator:unchecked:disabled {
            background: #1b2026;
            border-color: #343e47;
        }
        QGroupBox {
            color: #c9d3dc;
            border: 1px solid #2c333b;
            border-radius: %7px;
            margin-top: %8px;
        }
        QGroupBox::title {
            subcontrol-origin: margin;
            left: %6px;
            padding: 0 %6px;
            color: #8a97a4;
        }
        QDialog QPushButton, QMessageBox QPushButton {
            min-height: %1px;
            padding-left: %2px;
            padding-right: %2px;
            background: #262d35;
            color: #d5dde5;
            border: 1px solid #3a4550;
            border-radius: %7px;
        }
        QDialog QPushButton:hover, QMessageBox QPushButton:hover {
            background: #2e3843;
            border-color: #465361;
        }
        QDialog QPushButton:pressed, QMessageBox QPushButton:pressed {
            background: #232a32;
        }
        QDialog QPushButton:default, QMessageBox QPushButton:default {
            background: #2f6fed;
            color: #ffffff;
            border-color: #2f6fed;
        }
        QDialog QPushButton:default:hover, QMessageBox QPushButton:default:hover {
            background: #4b83f0;
        }
        QDialog QPushButton:disabled, QMessageBox QPushButton:disabled {
            background: #1c2127;
            color: #5c6873;
            border-color: #2c333b;
        }
        QDialog QLineEdit, QDialog QComboBox, QDialog QSpinBox, QDialog QDoubleSpinBox {
            min-height: %3px;
        }
        QLineEdit, QComboBox, QSpinBox, QDoubleSpinBox, QDateTimeEdit {
            background: #232a32;
            color: #d5dde5;
            border: 1px solid #2f3841;
            border-radius: %7px;
            padding: 1px %6px;
            selection-background-color: #2f6fed;
            selection-color: #ffffff;
        }
        QLineEdit:hover, QComboBox:hover, QSpinBox:hover, QDoubleSpinBox:hover {
            border-color: #3a4550;
        }
        QLineEdit:focus, QComboBox:focus, QSpinBox:focus, QDoubleSpinBox:focus {
            border-color: #2f6fed;
        }
        QLineEdit:disabled, QComboBox:disabled, QSpinBox:disabled, QDoubleSpinBox:disabled {
            background: #1c2127;
            color: #5c6873;
            border-color: #262d35;
        }
        QComboBox QAbstractItemView {
            background: #232a32;
            color: #d5dde5;
            border: 1px solid #3a4550;
            selection-background-color: #2f6fed;
            selection-color: #ffffff;
            outline: none;
        }
        QTextEdit, QPlainTextEdit, QListView, QListWidget, QTableView, QTableWidget {
            background: #1c2127;
            color: #c9d3dc;
            border: 1px solid #2c333b;
            selection-background-color: #243043;
            selection-color: #dbe7f4;
            alternate-background-color: #20262d;
        }
        QDialog QHeaderView::section {
            background: #232a32;
            color: #8a97a4;
            border: none;
            border-right: 1px solid #2c333b;
            border-bottom: 1px solid #2c333b;
            padding: %5px %6px;
        }
        QTableCornerButton::section {
            background: #232a32;
            border: none;
        }
        QMenuBar {
            background: #12161b;
            color: #c9d3dc;
        }
        QMenuBar::item:selected {
            background: #262d35;
        }
        QMenu {
            background: #232a32;
            color: #d5dde5;
            border: 1px solid #3a4550;
        }
        QMenu::item {
            padding: %5px %9px;
        }
        QMenu::item:selected {
            background: #2f6fed;
            color: #ffffff;
        }
        QMenu::item:disabled {
            color: #5c6873;
        }
        QMenu::separator {
            height: 1px;
            background: #2c333b;
            margin: %5px %6px;
        }
        QTabWidget::pane {
            border: 1px solid #2c333b;
            background: #1e242b;
        }
        QTabBar::tab {
            background: transparent;
            color: #8a97a4;
            padding: %5px %9px;
            border: none;
            border-bottom: 2px solid transparent;
        }
        QTabBar::tab:hover {
            color: #c9d3dc;
        }
        QTabBar::tab:selected {
            color: #dde5ec;
            border-bottom: 2px solid #2f6fed;
        }
        QScrollBar:vertical {
            background: transparent;
            width: %10px;
            margin: 0;
        }
        QScrollBar::handle:vertical {
            background: #333c46;
            border-radius: %11px;
            min-height: %12px;
        }
        QScrollBar::handle:vertical:hover {
            background: #465361;
        }
        QScrollBar:horizontal {
            background: transparent;
            height: %10px;
            margin: 0;
        }
        QScrollBar::handle:horizontal {
            background: #333c46;
            border-radius: %11px;
            min-width: %12px;
        }
        QScrollBar::handle:horizontal:hover {
            background: #465361;
        }
        QScrollBar::add-line, QScrollBar::sub-line {
            width: 0px;
            height: 0px;
        }
        QScrollBar::add-page, QScrollBar::sub-page {
            background: transparent;
        }
        QProgressBar {
            background: #232a32;
            border: 1px solid #2f3841;
            border-radius: %7px;
            color: #d5dde5;
            text-align: center;
        }
        QProgressBar::chunk {
            background: #2f6fed;
            border-radius: %7px;
        }
        QSplitter::handle {
            background: #262d35;
        }
        QDockWidget {
            color: #c9d3dc;
        }
        QDockWidget::title {
            background: #12161b;
            color: #aab6c2;
            padding: %5px %6px;
            text-align: left;
        }
        QStatusBar {
            background: #12161b;
            color: #8a97a4;
        }
        QToolTip {
            font-family: "Microsoft YaHei", "Microsoft YaHei UI", Arial, "Segoe UI";
            font-size: %4px;
            padding: %5px %6px;
            background: #262d35;
            color: #dde5ec;
            border: 1px solid #3a4550;
        }
    )")
        .arg(px(24.0))
        .arg(px(10.0))
        .arg(px(23.0))
        .arg(px(10.0))
        .arg(px(4.0))
        .arg(px(7.0))
        .arg(px(6.0))
        .arg(px(12.0))
        .arg(px(18.0))
        .arg(px(11.0))
        .arg(px(5.0))
        .arg(px(26.0))
        .arg(px(15.0))
        .arg(px(3.0));
}

void UiScale::applyToWidgetTree(QWidget* root) const {
    if (root == nullptr) {
        return;
    }

    QFont baseFont(QStringLiteral("Microsoft YaHei"));
    baseFont.setFamilies({QStringLiteral("Microsoft YaHei"),
                          QStringLiteral("Microsoft YaHei UI"),
                          QStringLiteral("Arial"),
                          QStringLiteral("Segoe UI"),
                          QStringLiteral("Noto Sans SC")});
    baseFont.setPointSizeF(9.0 * fontScale_);
    root->setFont(baseFont);
}

} // namespace gt::ui
