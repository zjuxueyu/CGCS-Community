#include <QCoreApplication>
#include "dialogs/NodeImportDialog.h"

#include <QCheckBox>
#include <QComboBox>
#include <QDialogButtonBox>
#include <QDir>
#include <QFileDialog>
#include <QFileInfo>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QLabel>
#include <QLineEdit>
#include <QPushButton>
#include <QTableWidget>
#include <QVBoxLayout>
#include <algorithm>
#include <cmath>

#include "ui/UiHelpers.h"
#include "ui/UiScale.h"
#include "ui/UnitValueWidget.h"
#include "units/UnitSystem.h"

namespace {

// 预览表最多显示的行数，避免数万行时表格构建卡顿。
constexpr int kMaxPreviewRows = 1000;

QString formatCoordinate(double value) {
    return QString::number(std::abs(value) < 5.0e-13 ? 0.0 : value, 'g', 10);
}

} // namespace

NodeImportDialog::NodeImportDialog(std::vector<std::array<double, 3>> existingPoints,
                                   double initialMass,
                                   QWidget* parent)
    : QDialog(parent)
    , existingPoints_(std::move(existingPoints)) {
    setWindowTitle(QCoreApplication::translate("CGCS", "批量导入节点"));
    setModal(true);
    resize(gt::ui::dps(560, 560));

    auto* rootLayout = new QVBoxLayout(this);
    rootLayout->setContentsMargins(gt::ui::dp(16), gt::ui::dp(16), gt::ui::dp(16), gt::ui::dp(16));
    rootLayout->setSpacing(gt::ui::dp(8));

    auto* hint = new QLabel(QStringLiteral("每行一个节点：“X Y Z”或“编号 X Y Z”，可用空格、制表符、逗号或分号分隔；"
                                           "空行与 #、// 开头的注释行忽略，表头行自动跳过。"),
                            this);
    hint->setWordWrap(true);
    hint->setStyleSheet(QStringLiteral("color:#9fb3c4;"));
    rootLayout->addWidget(hint);

    auto* fileRow = new QWidget(this);
    auto* fileLayout = new QHBoxLayout(fileRow);
    fileLayout->setContentsMargins(0, 0, 0, 0);
    fileLayout->setSpacing(gt::ui::dp(8));
    pathEdit_ = new QLineEdit(fileRow);
    pathEdit_->setReadOnly(true);
    pathEdit_->setPlaceholderText(QCoreApplication::translate("CGCS", "选择坐标文件（.txt / .csv / .dat）"));
    auto* browseButton = new QPushButton(QCoreApplication::translate("CGCS", "浏览…"), fileRow);
    browseButton->setAutoDefault(false);
    fileLayout->addWidget(pathEdit_, 1);
    fileLayout->addWidget(browseButton, 0);
    rootLayout->addWidget(fileRow);

    auto* form = new QFormLayout();
    form->setHorizontalSpacing(gt::ui::dp(12));
    form->setVerticalSpacing(gt::ui::dp(6));
    layoutCombo_ = new QComboBox(this);
    layoutCombo_->addItem(QCoreApplication::translate("CGCS", "自动识别"), static_cast<int>(gt::io::NodeCoordinateLayout::Auto));
    layoutCombo_->addItem(QStringLiteral("X Y Z"), static_cast<int>(gt::io::NodeCoordinateLayout::Xyz));
    layoutCombo_->addItem(QCoreApplication::translate("CGCS", "编号/名称 X Y Z"), static_cast<int>(gt::io::NodeCoordinateLayout::LabelXyz));
    form->addRow(QCoreApplication::translate("CGCS", "列格式"), layoutCombo_);
    unitCombo_ = new QComboBox(this);
    for (const gt::units::UnitDef& unit : gt::units::unitsFor(gt::units::Quantity::Length)) {
        unitCombo_->addItem(unit.label, unit.toSiFactor);
    }
    form->addRow(QCoreApplication::translate("CGCS", "文件坐标单位"), unitCombo_);
    massSpin_ = new gt::ui::UnitValueWidget(gt::units::Quantity::Mass, this);
    massSpin_->setRange(0.0, 1.0e9);
    massSpin_->setDecimals(4);
    massSpin_->setSiValue(initialMass);
    form->addRow(QCoreApplication::translate("CGCS", "每个节点质量"), massSpin_);
    useLabelsCheck_ = new QCheckBox(QCoreApplication::translate("CGCS", "用文件中的编号/名称命名节点"), this);
    useLabelsCheck_->setChecked(true);
    form->addRow(QString(), useLabelsCheck_);
    skipCoincidentCheck_ = new QCheckBox(QCoreApplication::translate("CGCS", "跳过与已有节点或前面行重合的点"), this);
    skipCoincidentCheck_->setChecked(true);
    form->addRow(QString(), skipCoincidentCheck_);
    rootLayout->addLayout(form);

    previewTable_ = new QTableWidget(this);
    previewTable_->setColumnCount(5);
    previewTable_->setHorizontalHeaderLabels({QCoreApplication::translate("CGCS", "行"), QCoreApplication::translate("CGCS", "编号/名称"),
                                              QStringLiteral("X (m)"), QStringLiteral("Y (m)"),
                                              QStringLiteral("Z (m)")});
    previewTable_->verticalHeader()->setVisible(false);
    previewTable_->setEditTriggers(QAbstractItemView::NoEditTriggers);
    previewTable_->setSelectionMode(QAbstractItemView::NoSelection);
    previewTable_->horizontalHeader()->setSectionResizeMode(QHeaderView::Stretch);
    previewTable_->horizontalHeader()->setSectionResizeMode(0, QHeaderView::ResizeToContents);
    rootLayout->addWidget(previewTable_, 1);

    summaryLabel_ = new QLabel(QCoreApplication::translate("CGCS", "尚未选择文件。"), this);
    summaryLabel_->setWordWrap(true);
    rootLayout->addWidget(summaryLabel_);

    auto* buttonBox = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, this);
    importButton_ = buttonBox->button(QDialogButtonBox::Ok);
    importButton_->setText(QCoreApplication::translate("CGCS", "导入"));
    importButton_->setEnabled(false);
    buttonBox->button(QDialogButtonBox::Cancel)->setText(QCoreApplication::translate("CGCS", "取消"));
    connect(buttonBox, &QDialogButtonBox::accepted, this, &QDialog::accept);
    connect(buttonBox, &QDialogButtonBox::rejected, this, &QDialog::reject);
    rootLayout->addWidget(buttonBox);

    connect(browseButton, &QPushButton::clicked, this, &NodeImportDialog::browse);
    connect(layoutCombo_, &QComboBox::currentIndexChanged, this, &NodeImportDialog::reparse);
    connect(unitCombo_, &QComboBox::currentIndexChanged, this, &NodeImportDialog::reparse);
    connect(skipCoincidentCheck_, &QCheckBox::toggled, this, &NodeImportDialog::reparse);
    // 预览表需要随窗口拉伸，不用定尺寸布局。
    gt::ui::finalizeDialogWindow(this, parentWidget(), QSize(560, 560), 18, false);
}

bool NodeImportDialog::loadFile(const QString& filePath) {
    QString text;
    QString error;
    if (!gt::io::readNodeCoordinateFile(filePath, &text, &error)) {
        fileText_.clear();
        pathEdit_->setText(filePath);
        reparse();
        summaryLabel_->setText(QCoreApplication::translate("CGCS", "无法读取文件：%1").arg(error));
        return false;
    }
    fileText_ = text;
    pathEdit_->setText(QDir::toNativeSeparators(filePath));
    reparse();
    return true;
}

void NodeImportDialog::browse() {
    const QString start = pathEdit_->text().isEmpty() ? QString() : QFileInfo(pathEdit_->text()).absolutePath();
    const QString filePath = QFileDialog::getOpenFileName(this,
                                                          QCoreApplication::translate("CGCS", "选择节点坐标文件"),
                                                          start,
                                                          QCoreApplication::translate("CGCS", "坐标文件 (*.txt *.csv *.dat *.xyz);;所有文件 (*.*)"));
    if (!filePath.isEmpty()) {
        loadFile(filePath);
    }
}

void NodeImportDialog::reparse() {
    acceptedRows_.clear();
    previewTable_->setRowCount(0);
    if (fileText_.isEmpty()) {
        importButton_->setEnabled(false);
        summaryLabel_->setText(pathEdit_->text().isEmpty() ? QCoreApplication::translate("CGCS", "尚未选择文件。")
                                                           : QCoreApplication::translate("CGCS", "文件为空。"));
        return;
    }
    const auto layout = static_cast<gt::io::NodeCoordinateLayout>(layoutCombo_->currentData().toInt());
    const double scale = unitCombo_->currentData().toDouble();
    const gt::io::NodeCoordinateParseResult parsed = gt::io::parseNodeCoordinateText(fileText_, scale, layout);
    const bool labelled = parsed.layout == gt::io::NodeCoordinateLayout::LabelXyz;
    useLabelsCheck_->setEnabled(labelled);

    std::vector<bool> coincident(parsed.rows.size(), false);
    if (skipCoincidentCheck_->isChecked()) {
        coincident = gt::io::markCoincidentRows(parsed.rows, existingPoints_);
    }
    int coincidentCount = 0;
    acceptedRows_.reserve(parsed.rows.size());
    for (std::size_t index = 0; index < parsed.rows.size(); ++index) {
        if (coincident[index]) {
            ++coincidentCount;
        } else {
            acceptedRows_.push_back(parsed.rows[index]);
        }
    }

    const int shown = std::min(static_cast<int>(acceptedRows_.size()), kMaxPreviewRows);
    previewTable_->setRowCount(shown);
    for (int row = 0; row < shown; ++row) {
        const gt::io::NodeCoordinateRow& item = acceptedRows_[static_cast<std::size_t>(row)];
        const QStringList cells = {QString::number(item.lineNumber), item.label, formatCoordinate(item.coord[0]),
                                   formatCoordinate(item.coord[1]), formatCoordinate(item.coord[2])};
        for (int column = 0; column < cells.size(); ++column) {
            auto* cell = new QTableWidgetItem(cells[column]);
            cell->setTextAlignment(column >= 2 ? Qt::AlignRight | Qt::AlignVCenter : Qt::AlignLeft | Qt::AlignVCenter);
            previewTable_->setItem(row, column, cell);
        }
    }

    QStringList parts;
    parts << QCoreApplication::translate("CGCS", "列格式：%1").arg(labelled ? QCoreApplication::translate("CGCS", "编号/名称 X Y Z") : QStringLiteral("X Y Z"));
    parts << QCoreApplication::translate("CGCS", "可导入 %1 个节点").arg(acceptedRows_.size());
    if (coincidentCount > 0) {
        parts << QCoreApplication::translate("CGCS", "跳过重合点 %1 个").arg(coincidentCount);
    }
    if (!parsed.skipped.empty()) {
        QStringList details;
        for (std::size_t index = 0; index < parsed.skipped.size() && index < 4; ++index) {
            details << QCoreApplication::translate("CGCS", "第 %1 行%2").arg(parsed.skipped[index].lineNumber).arg(parsed.skipped[index].reason);
        }
        if (parsed.skipped.size() > 4) {
            details << QStringLiteral("…");
        }
        parts << QCoreApplication::translate("CGCS", "忽略 %1 行（%2）").arg(parsed.skipped.size()).arg(details.join(QStringLiteral("；")));
    }
    if (static_cast<int>(acceptedRows_.size()) > shown) {
        parts << QCoreApplication::translate("CGCS", "预览仅列出前 %1 行").arg(shown);
    }
    summaryLabel_->setText(parts.join(QStringLiteral("，")) + QStringLiteral("。"));
    importButton_->setEnabled(!acceptedRows_.empty());
}

NodeImportDialog::Result NodeImportDialog::result() const {
    Result value;
    value.rows = acceptedRows_;
    value.useLabels = useLabelsCheck_->isEnabled() && useLabelsCheck_->isChecked();
    value.mass = massSpin_->siValue();
    return value;
}
