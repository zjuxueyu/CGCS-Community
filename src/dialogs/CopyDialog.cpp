#include <QCoreApplication>
#include "dialogs/CopyDialog.h"

#include <QComboBox>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QFont>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QPushButton>
#include <QSpinBox>
#include <QStackedWidget>
#include <QVBoxLayout>

#include "ui/UiHelpers.h"
#include "ui/UiScale.h"
#include "ui/UnitValueWidget.h"

namespace {

QWidget* buildTranslatePage(CopyDialog* dialog,
                            gt::ui::UnitValueWidget*& dxSpin,
                            gt::ui::UnitValueWidget*& dySpin,
                            gt::ui::UnitValueWidget*& dzSpin,
                            QSpinBox*& copyCountSpin) {
    auto* page = new QWidget(dialog);
    auto* layout = new QFormLayout(page);
    layout->setHorizontalSpacing(12);
    layout->setVerticalSpacing(8);

    auto makeDeltaSpin = [page]() {
        auto* spin = new gt::ui::UnitValueWidget(gt::units::Quantity::Length, page);
        spin->setRange(-1.0e9, 1.0e9);
        spin->setDecimals(6);
        spin->setSingleStep(0.1);
        return spin;
    };

    dxSpin = makeDeltaSpin();
    dySpin = makeDeltaSpin();
    dzSpin = makeDeltaSpin();
    dxSpin->setSiValue(1.0);
    dySpin->setSiValue(0.0);
    dzSpin->setSiValue(0.0);

    copyCountSpin = new QSpinBox(page);
    copyCountSpin->setRange(1, 10000);
    copyCountSpin->setValue(1);

    layout->addRow(QStringLiteral("dx"), dxSpin);
    layout->addRow(QStringLiteral("dy"), dySpin);
    layout->addRow(QStringLiteral("dz"), dzSpin);
    layout->addRow(QStringLiteral("Copies"), copyCountSpin);
    return page;
}

QWidget* buildRectangularPage(CopyDialog* dialog,
                              QSpinBox*& countXSpin,
                              QSpinBox*& countYSpin,
                              QSpinBox*& countZSpin,
                              gt::ui::UnitValueWidget*& spacingXSpin,
                              gt::ui::UnitValueWidget*& spacingYSpin,
                              gt::ui::UnitValueWidget*& spacingZSpin) {
    auto* page = new QWidget(dialog);
    auto* layout = new QFormLayout(page);
    layout->setHorizontalSpacing(12);
    layout->setVerticalSpacing(8);

    auto makeCountSpin = [page](int value) {
        auto* spin = new QSpinBox(page);
        spin->setRange(1, 1000);
        spin->setValue(value);
        return spin;
    };
    auto makeSpacingSpin = [page]() {
        auto* spin = new gt::ui::UnitValueWidget(gt::units::Quantity::Length, page);
        spin->setRange(-1.0e9, 1.0e9);
        spin->setDecimals(6);
        spin->setSingleStep(0.1);
        spin->setSiValue(1.0);
        return spin;
    };

    countXSpin = makeCountSpin(2);
    countYSpin = makeCountSpin(1);
    countZSpin = makeCountSpin(1);
    spacingXSpin = makeSpacingSpin();
    spacingYSpin = makeSpacingSpin();
    spacingZSpin = makeSpacingSpin();

    layout->addRow(QStringLiteral("Count X"), countXSpin);
    layout->addRow(QStringLiteral("Count Y"), countYSpin);
    layout->addRow(QStringLiteral("Count Z"), countZSpin);
    layout->addRow(QStringLiteral("Spacing X"), spacingXSpin);
    layout->addRow(QStringLiteral("Spacing Y"), spacingYSpin);
    layout->addRow(QStringLiteral("Spacing Z"), spacingZSpin);
    return page;
}

QWidget* buildCircularPage(CopyDialog* dialog,
                           gt::ui::UnitValueWidget*& centerXSpin,
                           gt::ui::UnitValueWidget*& centerYSpin,
                           gt::ui::UnitValueWidget*& centerZSpin,
                           QPushButton*& pickCenterButton,
                           gt::ui::UnitValueWidget*& radiusSpin,
                           QSpinBox*& totalCountSpin,
                           gt::ui::UnitValueWidget*& totalAngleSpin) {
    auto* page = new QWidget(dialog);
    auto* layout = new QFormLayout(page);
    layout->setHorizontalSpacing(12);
    layout->setVerticalSpacing(8);

    auto makeCoordSpin = [page]() {
        auto* spin = new gt::ui::UnitValueWidget(gt::units::Quantity::Length, page);
        spin->setRange(-1.0e9, 1.0e9);
        spin->setDecimals(6);
        spin->setSingleStep(0.1);
        spin->setSiValue(0.0);
        return spin;
    };

    centerXSpin = makeCoordSpin();
    centerYSpin = makeCoordSpin();
    centerZSpin = makeCoordSpin();

    radiusSpin = new gt::ui::UnitValueWidget(gt::units::Quantity::Length, page);
    radiusSpin->setRange(1.0e-9, 1.0e9);
    radiusSpin->setDecimals(6);
    radiusSpin->setSingleStep(0.1);
    radiusSpin->setSiValue(1.0);

    totalCountSpin = new QSpinBox(page);
    totalCountSpin->setRange(2, 10000);
    totalCountSpin->setValue(6);

    totalAngleSpin = new gt::ui::UnitValueWidget(gt::units::Quantity::Angle, page);
    totalAngleSpin->setRange(-3600.0, 3600.0);
    totalAngleSpin->setDecimals(6);
    totalAngleSpin->setSingleStep(5.0);
    // setSiValue 取国际单位（rad）：默认 360° 须先换算，否则 360 rad 被截成 3600°，
    // 复制件每隔 720° 排布、全部与原节点重合。
    totalAngleSpin->setSiValue(gt::units::toSi(gt::units::Quantity::Angle, 360.0, QStringLiteral("deg")),
                               QStringLiteral("deg"));

    pickCenterButton = new QPushButton(QCoreApplication::translate("CGCS", "在绘图区点选中心…"), page);
    pickCenterButton->setAutoDefault(false);
    pickCenterButton->setToolTip(QStringLiteral("暂时隐藏本窗口，在绘图区单击（可捕捉节点）或键入坐标指定阵列中心；"
                                                "半径自动取为节点到中心的水平距离。Esc 返回。"));

    layout->addRow(QStringLiteral("Center X"), centerXSpin);
    layout->addRow(QStringLiteral("Center Y"), centerYSpin);
    layout->addRow(QStringLiteral("Center Z"), centerZSpin);
    layout->addRow(QString(), pickCenterButton);
    layout->addRow(QStringLiteral("Radius"), radiusSpin);
    layout->addRow(QStringLiteral("Total Count"), totalCountSpin);
    layout->addRow(QStringLiteral("Total Angle"), totalAngleSpin);
    return page;
}

QString modeLabel(const QString& modeKey) {
    if (modeKey == QStringLiteral("translate")) {
        return QStringLiteral("Translate Copy");
    }
    if (modeKey == QStringLiteral("rectangular")) {
        return QStringLiteral("Rectangular Array");
    }
    if (modeKey == QStringLiteral("circular")) {
        return QStringLiteral("Circular Array");
    }
    return modeKey;
}

} // namespace

CopyDialog::CopyDialog(const QString& titleText,
                       const QString& headerText,
                       const QStringList& allowedModes,
                       QWidget* parent)
    : QDialog(parent),
      allowedModes_(allowedModes) {
    setWindowTitle(titleText);
    setModal(true);
    resize(gt::ui::dps(420, 420));

    auto* rootLayout = new QVBoxLayout(this);
    rootLayout->setContentsMargins(gt::ui::dp(16), gt::ui::dp(16), gt::ui::dp(16), gt::ui::dp(16));
    rootLayout->setSpacing(gt::ui::dp(10));

    auto* titleLabel = new QLabel(headerText, this);
    QFont titleFont = titleLabel->font();
    titleFont.setPointSizeF(13.0 * gt::ui::UiScale::instance().fontScale());
    titleFont.setBold(true);
    titleLabel->setFont(titleFont);
    titleLabel->setWordWrap(true);
    rootLayout->addWidget(titleLabel);

    auto* topForm = new QFormLayout();
    topForm->setHorizontalSpacing(gt::ui::dp(12));
    topForm->setVerticalSpacing(gt::ui::dp(8));
    modeCombo_ = new QComboBox(this);
    for (const QString& modeKey : allowedModes_) {
        modeCombo_->addItem(modeLabel(modeKey), modeKey);
    }
    if (modeCombo_->count() <= 1) {
        modeCombo_->setEnabled(false);
    }
    topForm->addRow(QStringLiteral("Mode"), modeCombo_);
    rootLayout->addLayout(topForm);

    auto* paramGroup = new QGroupBox(QStringLiteral("Parameters"), this);
    auto* paramLayout = new QVBoxLayout(paramGroup);
    auto* pageStack = new QStackedWidget(paramGroup);
    pageStack->addWidget(buildTranslatePage(this, dxSpin_, dySpin_, dzSpin_, copyCountSpin_));
    pageStack->addWidget(buildRectangularPage(this,
                                              countXSpin_,
                                              countYSpin_,
                                              countZSpin_,
                                              spacingXSpin_,
                                              spacingYSpin_,
                                              spacingZSpin_));
    pageStack->addWidget(buildCircularPage(this,
                                           centerXSpin_,
                                           centerYSpin_,
                                           centerZSpin_,
                                           pickCenterButton_,
                                           radiusSpin_,
                                           totalCountSpin_,
                                           totalAngleSpin_));
    paramLayout->addWidget(pageStack);
    rootLayout->addWidget(paramGroup, 1);

    auto* buttonBox = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, this);
    connect(buttonBox, &QDialogButtonBox::accepted, this, &QDialog::accept);
    connect(buttonBox, &QDialogButtonBox::rejected, this, &QDialog::reject);
    rootLayout->addWidget(buttonBox);

    connect(pickCenterButton_, &QPushButton::clicked, this, [this]() { done(PickCenterResult); });

    connect(modeCombo_, &QComboBox::currentIndexChanged, this, [this, pageStack]() {
        pageStack->setCurrentIndex(pageIndexForModeKey(currentModeKey()));
        updateUiState();
    });

    pageStack->setCurrentIndex(pageIndexForModeKey(currentModeKey()));
    updateUiState();
    gt::ui::finalizeDialogWindow(this, parentWidget(), QSize(420, 420));
}

CopyDialog::Result CopyDialog::result() const {
    Result value;
    const QString modeKey = currentModeKey();
    if (modeKey == QStringLiteral("rectangular")) {
        value.mode = Mode::Rectangular;
    } else if (modeKey == QStringLiteral("circular")) {
        value.mode = Mode::Circular;
    } else {
        value.mode = Mode::Translate;
    }

    value.delta = QVector3D(static_cast<float>(dxSpin_ != nullptr ? dxSpin_->siValue() : 0.0),
                            static_cast<float>(dySpin_ != nullptr ? dySpin_->siValue() : 0.0),
                            static_cast<float>(dzSpin_ != nullptr ? dzSpin_->siValue() : 0.0));
    value.copyCount = copyCountSpin_ != nullptr ? copyCountSpin_->value() : 1;
    value.rectangularCounts = {
        countXSpin_ != nullptr ? countXSpin_->value() : 2,
        countYSpin_ != nullptr ? countYSpin_->value() : 1,
        countZSpin_ != nullptr ? countZSpin_->value() : 1
    };
    value.spacing = QVector3D(static_cast<float>(spacingXSpin_ != nullptr ? spacingXSpin_->siValue() : 1.0),
                              static_cast<float>(spacingYSpin_ != nullptr ? spacingYSpin_->siValue() : 1.0),
                              static_cast<float>(spacingZSpin_ != nullptr ? spacingZSpin_->siValue() : 1.0));
    value.center = QVector3D(static_cast<float>(centerXSpin_ != nullptr ? centerXSpin_->siValue() : 0.0),
                             static_cast<float>(centerYSpin_ != nullptr ? centerYSpin_->siValue() : 0.0),
                             static_cast<float>(centerZSpin_ != nullptr ? centerZSpin_->siValue() : 0.0));
    value.radius = radiusSpin_ != nullptr ? radiusSpin_->siValue() : 1.0;
    value.totalCount = totalCountSpin_ != nullptr ? totalCountSpin_->value() : 6;
    value.totalAngleDeg = totalAngleSpin_ != nullptr
                              ? gt::units::fromSi(gt::units::Quantity::Angle,
                                                  totalAngleSpin_->siValue(),
                                                  QStringLiteral("deg"))
                              : 360.0;
    return value;
}

void CopyDialog::setCenter(const QVector3D& center) {
    if (centerXSpin_ == nullptr || centerYSpin_ == nullptr || centerZSpin_ == nullptr) {
        return;
    }
    centerXSpin_->setSiValue(static_cast<double>(center.x()));
    centerYSpin_->setSiValue(static_cast<double>(center.y()));
    centerZSpin_->setSiValue(static_cast<double>(center.z()));
}

void CopyDialog::setRadius(double radius) {
    if (radiusSpin_ != nullptr && radius > 0.0) {
        radiusSpin_->setSiValue(radius);
    }
}

void CopyDialog::updateUiState() {
}

QString CopyDialog::currentModeKey() const {
    if (modeCombo_ == nullptr || modeCombo_->count() <= 0) {
        return QStringLiteral("translate");
    }
    return modeCombo_->currentData().toString().trimmed().toLower();
}

int CopyDialog::pageIndexForModeKey(const QString& modeKey) const {
    if (modeKey == QStringLiteral("rectangular")) {
        return 1;
    }
    if (modeKey == QStringLiteral("circular")) {
        return 2;
    }
    return 0;
}
