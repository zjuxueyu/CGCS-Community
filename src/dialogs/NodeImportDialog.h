#pragma once

#include <QDialog>
#include <QString>
#include <array>
#include <vector>

#include "io/NodeCoordinateImport.h"

class QCheckBox;
class QComboBox;
class QLabel;
class QLineEdit;
class QPushButton;
class QTableWidget;

namespace gt::ui {
class UnitValueWidget;
}

// 从 txt/csv 坐标文件批量创建单节点：选文件、确认列格式与单位，预览后导入。
class NodeImportDialog : public QDialog {
    Q_OBJECT

public:
    struct Result {
        // 待创建的点（已去掉重合点、已换算为 m）。
        std::vector<gt::io::NodeCoordinateRow> rows;
        bool useLabels = false;
        double mass = 0.0;
    };

    // existingPoints：模型中已有子节点坐标（m），用于跳过重合点。
    NodeImportDialog(std::vector<std::array<double, 3>> existingPoints, double initialMass, QWidget* parent = nullptr);

    // 直接载入文件（测试或拖放用）；返回是否读取成功。
    bool loadFile(const QString& filePath);
    Result result() const;

private:
    void browse();
    void reparse();

    std::vector<std::array<double, 3>> existingPoints_;
    QString fileText_;
    std::vector<gt::io::NodeCoordinateRow> acceptedRows_;
    QLineEdit* pathEdit_ = nullptr;
    QComboBox* layoutCombo_ = nullptr;
    QComboBox* unitCombo_ = nullptr;
    QCheckBox* useLabelsCheck_ = nullptr;
    QCheckBox* skipCoincidentCheck_ = nullptr;
    gt::ui::UnitValueWidget* massSpin_ = nullptr;
    QTableWidget* previewTable_ = nullptr;
    QLabel* summaryLabel_ = nullptr;
    QPushButton* importButton_ = nullptr;
};
