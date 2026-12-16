#pragma once

#include <QDialog>
#include <QHash>
#include <QJsonObject>
#include <QString>
#include <QVector>

#include "model/SectionLibraryService.h"

class QComboBox;
class QDialogButtonBox;
class QDoubleSpinBox;
class QLabel;
class QStackedWidget;
class SectionDiagramWidget;

namespace gt::ui {
class UnitValueWidget;
}

class SectionSelectionDialog : public QDialog {
    Q_OBJECT

public:
    struct Result {
        QString sectionLibraryKind;
        QString sectionName;
        double elasticModulus = 2.06e11;
        double area = 1.0e-4;
        double inertiaY = 1.0e-8;
        double inertiaZ = 1.0e-8;
        double torsionConstant = 1.0e-8;
        double density = 0.0;
        double poissonRatio = 0.3;
        QJsonObject sectionParameters;
    };

    explicit SectionSelectionDialog(QWidget* parent = nullptr);
    explicit SectionSelectionDialog(const Result& initialValue, QWidget* parent = nullptr);

    Result result() const;

private:
    void buildUi();
    void setInitialValue(const Result& initialValue);
    void applyInitialSectionParameters(const QString& kind, const QJsonObject& sectionParameters);
    void updateVisibleFields();
    void updateComputedProperties();
    void rebuildCatalogCombo();
    void applyCatalogSelection();
    void handleGeometryEdited();
    bool selectCatalogEntry(const QString& designation);
    QString currentKind() const;
    QJsonObject geometryParameters() const;
    const gt::sections::SteelProfileRecord* activeCatalogRecord() const;
    bool catalogRecordMatchesFields(const gt::sections::SteelProfileRecord& record) const;
    QString generatedSectionName() const;

    QComboBox* sectionTypeCombo_ = nullptr;
    QComboBox* catalogCombo_ = nullptr;
    gt::ui::UnitValueWidget* elasticModulusSpin_ = nullptr;
    gt::ui::UnitValueWidget* densitySpin_ = nullptr;
    // Geometry editors per shape key, then per section parameter key.
    QHash<QString, QHash<QString, gt::ui::UnitValueWidget*>> geometrySpins_;
    QHash<QString, int> geometryPageIndex_;
    gt::ui::UnitValueWidget* cableDiameterSpin_ = nullptr;
    QDoubleSpinBox* cableFillRatioSpin_ = nullptr;
    SectionDiagramWidget* diagramWidget_ = nullptr;
    QStackedWidget* geometryStack_ = nullptr;
    QLabel* computedLabel_ = nullptr;
    QDialogButtonBox* buttonBox_ = nullptr;
    QVector<gt::sections::SteelProfileRecord> catalog_;
    bool applyingCatalog_ = false;
};
