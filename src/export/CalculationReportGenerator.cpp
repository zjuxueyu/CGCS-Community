#include "export/CalculationReportGenerator.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <unordered_map>

#include <QColor>
#include <QDate>
#include <QFileInfo>
#include <QFont>
#include <QPainter>
#include <QSet>

#include "construction/ConstructionSimulationStorage.h"
#include "export/DocxBuilder.h"
#include "export/ReportChartRenderer.h"
#include "model/SectionGeometry.h"
#include "postprocessing/MainWindowPostProcessingHelpers.h"

namespace gt::exporting {
namespace {

using Col = DocxBuilder::TableColumn;
using Align = DocxBuilder::Alignment;

QString fmtNum(double v, int prec = 2) {
    if (!std::isfinite(v)) {
        return QStringLiteral("—");
    }
    if (std::abs(v) < 1.0e-12) {
        return QString::number(0.0, 'f', prec);
    }
    return QString::number(v, 'f', prec);
}

QString fmtSci(double v, int prec = 2) {
    if (!std::isfinite(v)) {
        return QStringLiteral("—");
    }
    return QString::number(v, 'e', prec);
}

struct ModelBounds {
    bool valid = false;
    double minX = 0.0, maxX = 0.0;
    double minY = 0.0, maxY = 0.0;
    double minZ = 0.0, maxZ = 0.0;
    double spanX = 0.0, spanY = 0.0, spanZ = 0.0;
    double maxHorizontalSpan = 0.0;
    double diagonalSpan = 0.0;
};

ModelBounds computeModelBounds(const gt::model::GuiModel& model) {
    ModelBounds b;
    bool first = true;
    for (const auto& node : model.generalizedNodes()) {
        for (const auto& sub : node.subnodes) {
            if (!sub.active) continue;
            const double x = sub.preciseLocalCoord.x();
            const double y = sub.preciseLocalCoord.y();
            const double z = sub.preciseLocalCoord.z();
            if (first) {
                b.minX = b.maxX = x;
                b.minY = b.maxY = y;
                b.minZ = b.maxZ = z;
                first = false;
            } else {
                b.minX = std::min(b.minX, x);
                b.maxX = std::max(b.maxX, x);
                b.minY = std::min(b.minY, y);
                b.maxY = std::max(b.maxY, y);
                b.minZ = std::min(b.minZ, z);
                b.maxZ = std::max(b.maxZ, z);
            }
        }
    }
    if (!first) {
        b.valid = true;
        b.spanX = b.maxX - b.minX;
        b.spanY = b.maxY - b.minY;
        b.spanZ = b.maxZ - b.minZ;
        b.maxHorizontalSpan = std::max(b.spanX, b.spanY);
        b.diagonalSpan = std::sqrt(b.spanX * b.spanX + b.spanY * b.spanY + b.spanZ * b.spanZ);
    }
    return b;
}

double elementLengthMeters(const gt::model::GuiModel& model, const gt::model::Element& el) {
    if (el.subnodeIds.size() < 2) {
        return 0.0;
    }
    double total = 0.0;
    for (std::size_t i = 0; i + 1 < el.subnodeIds.size(); ++i) {
        const auto* a = model.findSubnode(el.subnodeIds[i]);
        const auto* b = model.findSubnode(el.subnodeIds[i + 1]);
        if (a != nullptr && b != nullptr) {
            total += (b->preciseLocalCoord - a->preciseLocalCoord).norm();
        }
    }
    return total;
}

double beamLengthMeters(const gt::model::GuiModel& model, const gt::model::BeamElement& beam) {
    const auto* a = model.findSubnode(beam.startSubnodeId);
    const auto* b = model.findSubnode(beam.endSubnodeId);
    if (a != nullptr && b != nullptr) {
        return (b->preciseLocalCoord - a->preciseLocalCoord).norm();
    }
    return (beam.referenceEnd - beam.referenceStart).norm();
}

double effectiveElementArea(const gt::model::Element& el) {
    if (el.area > 0.0 && std::isfinite(el.area)) {
        return el.area;
    }
    if (el.stiffness > 0.0 && el.elasticModulus > 0.0) {
        return el.stiffness / el.elasticModulus;
    }
    return 0.0;
}

SceneViewportWidget::ElementScalarStyle buildAxialForceScalarStyle(
    const gt::model::GuiModel& sceneModel,
    const gt::analysis::FormFindingResult& result,
    const QString& label) {
    SceneViewportWidget::ElementScalarStyle scalar;
    scalar.enabled = true;
    scalar.label = label;

    bool hasValue = false;
    double minF = 0.0;
    double maxF = 0.0;
    auto recordRange = [&](double fkN) {
        if (!std::isfinite(fkN)) {
            return;
        }
        if (!hasValue) {
            minF = fkN;
            maxF = fkN;
            hasValue = true;
        } else {
            minF = std::min(minF, fkN);
            maxF = std::max(maxF, fkN);
        }
    };

    for (std::size_t idx = 0; idx < sceneModel.elements().size(); ++idx) {
        const auto& el = sceneModel.elements()[idx];
        if (!gt::model::isLineElement(el)) {
            continue;
        }
        const auto segmentIt = result.elementSegmentForces.find(el.id);
        if (segmentIt != result.elementSegmentForces.end()
            && el.subnodeIds.size() >= 2
            && segmentIt->second.size() == el.subnodeIds.size() - 1) {
            for (std::size_t segIdx = 0; segIdx < segmentIt->second.size(); ++segIdx) {
                const double fkN = segmentIt->second[segIdx] / 1000.0;
                scalar.valuesByElementSegmentKey[gt::mainwindow_post::elementSegmentScalarKey(el.id, segIdx)] = fkN;
                recordRange(fkN);
            }
            continue;
        }
        const double f = gt::mainwindow_post::elementForceForPreview(el, sceneModel, result, idx);
        const double fkN = f / 1000.0;
        scalar.valuesByElementId[el.id] = fkN;
        recordRange(fkN);
    }

    for (const auto& beam : sceneModel.beamElements()) {
        if (!beam.enabled) {
            continue;
        }
        double f = 0.0;
        if (!gt::mainwindow_post::tryResultBeamForceById(result, &sceneModel, beam.id, &f)) {
            continue;
        }
        const double fkN = f / 1000.0;
        scalar.valuesByElementId[-beam.id] = fkN;
        recordRange(fkN);
    }

    scalar.displayMinValue = hasValue ? minF : 0.0;
    scalar.displayMaxValue = hasValue ? maxF : 0.0;
    scalar.maxAbsValue = hasValue ? std::max(std::abs(minF), std::abs(maxF)) : 0.0;
    return scalar;
}

// 从截面 JSON 参数提取外径 D 与壁厚 t（单位 m），用于 GB 50017 径厚比与回转半径校核。
void extractSectionDims(const QJsonObject& sectionParams, double* outerD, double* wallT) {
    if (outerD) *outerD = 0.0;
    if (wallT) *wallT = 0.0;
    if (sectionParams.isEmpty()) return;

    auto readPositive = [&](const QStringList& keys) -> double {
        for (const QString& k : keys) {
            if (sectionParams.contains(k)) {
                const double v = sectionParams.value(k).toDouble(0.0);
                if (v > 0.0 && std::isfinite(v)) {
                    return v;
                }
            }
        }
        return 0.0;
    };

    double d = readPositive({QStringLiteral("outerDiameter"), QStringLiteral("diameter"), QStringLiteral("D"), QStringLiteral("d")});
    double t = readPositive({QStringLiteral("wallThickness"), QStringLiteral("thickness"), QStringLiteral("t"), QStringLiteral("tw")});
    // 若数值大于 5.0，通常按毫米存储，换算为米
    if (d > 5.0) d *= 1.0e-3;
    if (t > 1.0) t *= 1.0e-3;
    if (outerD) *outerD = d;
    if (wallT) *wallT = t;
}

QString governingTextZh(const QString& governing) {
    if (governing == QStringLiteral("strength")) return QStringLiteral("截面强度");
    if (governing == QStringLiteral("stability")) return QStringLiteral("压弯稳定");
    if (governing == QStringLiteral("slenderness")) return QStringLiteral("长细比");
    if (governing == QStringLiteral("local_buckling")) return QStringLiteral("局部稳定");
    if (governing == QStringLiteral("cable_tension")) return QStringLiteral("拉索承载力");
    return QStringLiteral("名义应力比");
}

bool taskSelected(int taskId, const QVector<int>& filterIds) {
    return filterIds.isEmpty() || filterIds.contains(taskId);
}

QImage decorateCapturedImage(const QImage& raw, const QString& badgeText, bool isHalfWidthPair = false) {
    if (raw.isNull()) {
        return raw;
    }
    QImage out = raw.convertToFormat(QImage::Format_ARGB32_Premultiplied);
    QPainter p(&out);
    p.setRenderHint(QPainter::Antialiasing, true);
    p.setRenderHint(QPainter::TextAntialiasing, true);

    if (!badgeText.trimmed().isEmpty()) {
        // 按图像像素宽度及是否双图并排自适应像素字号，保证插入 Word A4 页面后字号清晰可读
        const double ratio = isHalfWidthPair ? 0.0255 : 0.0185;
        const int fontPx = std::clamp(static_cast<int>(std::lround(out.width() * ratio)), 18, 44);
        QFont font(QStringLiteral("Microsoft YaHei"));
        font.setPixelSize(fontPx);
        font.setBold(true);
        p.setFont(font);

        const QFontMetrics fm(font);
        const int padX = std::max(14, static_cast<int>(std::lround(fontPx * 0.65)));
        const int padY = std::max(8, static_cast<int>(std::lround(fontPx * 0.35)));
        const int accentW = std::max(4, static_cast<int>(std::lround(fontPx * 0.22)));
        const int textW = fm.horizontalAdvance(badgeText);
        const int boxW = accentW + textW + padX * 2;
        const int boxH = fm.height() + padY * 2;
        const int margin = std::max(16, static_cast<int>(std::lround(out.width() * 0.014)));
        const QRect boxRect(margin, margin, boxW, boxH);

        p.setBrush(QColor(255, 255, 255, 238));
        p.setPen(QPen(QColor(180, 194, 210, 235), std::max(1.2, out.width() * 0.001)));
        p.drawRoundedRect(boxRect, 5, 5);

        // 左侧深蓝工程色条
        p.setPen(Qt::NoPen);
        p.setBrush(QColor(27, 54, 93));
        p.drawRoundedRect(QRect(boxRect.left() + 1, boxRect.top() + 1, accentW, boxRect.height() - 2), 2, 2);

        p.setPen(QColor(27, 54, 93));
        p.drawText(QRect(boxRect.left() + accentW + padX, boxRect.top(), textW + 4, boxRect.height()),
                   Qt::AlignVCenter | Qt::AlignLeft,
                   badgeText);
    }

    // 淡灰细边框让白底图在 Word 中边界清晰
    p.setBrush(Qt::NoBrush);
    p.setPen(QPen(QColor(203, 213, 225), std::max(1.2, out.width() * 0.0011)));
    p.drawRect(QRectF(0.75, 0.75, out.width() - 1.5, out.height() - 1.5));
    return out;
}

QString localizeConstraintType(const QString& rawType, const QString& dofTag) {
    const QString t = rawType.trimmed();
    const QString lower = t.toLower();
    if (lower.isEmpty() || lower == QStringLiteral("support") || lower == QStringLiteral("nodal")) {
        const QString d = dofTag.trimmed();
        if (d == QStringLiteral("Ux Uy Uz Rx Ry Rz")) return QStringLiteral("刚接固定支座");
        if (d == QStringLiteral("Ux Uy Uz")) return QStringLiteral("固定铰支座");
        if (d.contains(QStringLiteral("Uz")) && !d.contains(QStringLiteral("Ux")) && !d.contains(QStringLiteral("Uy"))) {
            return QStringLiteral("竖向滑动支座");
        }
        return QStringLiteral("节点支座");
    }
    return t;
}

QString localizeDynamicAnalysisType(const QString& rawType) {
    const QString lower = rawType.trimmed().toLower();
    if (lower == QStringLiteral("seismic")) return QStringLiteral("地震时程分析");
    if (lower == QStringLiteral("rupture") || lower == QStringLiteral("cable_rupture")) return QStringLiteral("断索动力冲击分析");
    if (lower == QStringLiteral("driven")) return QStringLiteral("主动驱动动力分析");
    if (lower == QStringLiteral("free") || lower == QStringLiteral("free_vibration")) return QStringLiteral("自由振动分析");
    if (lower == QStringLiteral("impact")) return QStringLiteral("冲击荷载动力分析");
    return rawType.trimmed().isEmpty() ? QStringLiteral("一般动力时程分析") : rawType;
}

QString localizeIntegrator(const QString& raw) {
    const QString lower = raw.trimmed().toLower();
    if (lower == QStringLiteral("newmark") || lower == QStringLiteral("newmark_beta")) {
        return QStringLiteral("Newmark-β 隐式积分");
    }
    if (lower == QStringLiteral("hht") || lower == QStringLiteral("hht_alpha")) {
        return QStringLiteral("HHT-α 隐式积分");
    }
    if (lower == QStringLiteral("central") || lower == QStringLiteral("central_difference")) {
        return QStringLiteral("中心差分显式积分");
    }
    return raw.trimmed().isEmpty() ? QStringLiteral("隐式时间积分") : raw;
}

struct SummaryFindings {
    bool hasStatic = false;
    double maxStaticDispMm = 0.0;
    double maxDeflectionRatioDenom = std::numeric_limits<double>::infinity();
    bool deflectionOk = true;

    bool hasModal = false;
    double firstFreqHz = 0.0;
    double firstPeriodSec = 0.0;

    bool hasStability = false;
    double minLinearBuckling = std::numeric_limits<double>::quiet_NaN();
    double minNonlinearBuckling = std::numeric_limits<double>::quiet_NaN();
    bool stabilityOk = true;

    bool hasCodeCheck = false;
    int totalCheckedMembers = 0;
    int failedMembers = 0;
    double maxSteelUtil = 0.0;
    double maxCableUtil = 0.0;
    bool codeCheckOk = true;
};

} // namespace

bool CalculationReportGenerator::generate(const QString& outputDocxPath,
                                          const CalculationReportInput& input,
                                          const CalculationReportConfig& config,
                                          const ViewportCaptureCallback& capture3D,
                                          const ReportProgressCallback& progress,
                                          QString* errorMessage) {
    if (input.model == nullptr) {
        if (errorMessage != nullptr) {
            *errorMessage = QStringLiteral("当前工程无有效结构模型，无法生成计算书。");
        }
        return false;
    }

    auto reportStep = [&](int pct, const QString& text) -> bool {
        if (progress) {
            return progress(pct, text);
        }
        return true;
    };

    if (!reportStep(2, QStringLiteral("正在初始化 Word 计算书文档与版式..."))) {
        if (errorMessage) *errorMessage = QStringLiteral("已取消生成计算书。");
        return false;
    }

    const gt::model::GuiModel& model = *input.model;
    const ModelBounds bounds = computeModelBounds(model);
    const double referenceSpan = bounds.valid
                                     ? std::max(bounds.maxHorizontalSpan, bounds.diagonalSpan * 0.5)
                                     : 0.0;

    DocxBuilder doc;
    doc.setHeaderFooterTitle(config.projectName, QStringLiteral("结构计算书（CGCS）"));

    // =========================================================================
    // 封面与自动目录
    // =========================================================================
    DocxBuilder::CoverInfo cover;
    cover.projectName = config.projectName;
    cover.projectCode = config.projectCode;
    cover.structureType = config.structureType;
    cover.designStage = config.designStage;
    cover.designUnit = config.designUnit;
    cover.designer = config.designer;
    cover.checker = config.checker;
    cover.approver = config.approver;
    cover.dateText = config.dateText.trimmed().isEmpty()
                         ? QDate::currentDate().toString(QStringLiteral("yyyy 年 MM 月 dd 日"))
                         : config.dateText.trimmed();
    cover.softwareVersion = QStringLiteral("CGCS 空间结构设计分析软件");
    doc.addCoverPage(cover);
    doc.addTableOfContents(QStringLiteral("目  录"));

    // 统计模型基础对象数量与质量
    int totalSubnodes = 0;
    int rigidBodyCount = 0;
    int cableCount = 0;
    int strutCount = 0;
    int membraneCount = 0;
    int contactCount = 0;
    double estimatedSteelMassKg = 0.0;
    double estimatedCableMassKg = 0.0;
    double estimatedNodeMassKg = 0.0;

    for (const auto& node : model.generalizedNodes()) {
        for (const auto& sub : node.subnodes) {
            if (sub.active) ++totalSubnodes;
        }
        if (node.subnodes.size() > 1 || gt::model::isMeshSolidKind(node.kind)) {
            ++rigidBodyCount;
        }
        estimatedNodeMassKg += std::max(0.0, gt::model::generalizedNodeEffectiveMass(node));
    }
    for (const auto& el : model.elements()) {
        if (gt::model::isMembraneElement(el)) {
            ++membraneCount;
        } else if (gt::model::isContactElement(el)) {
            ++contactCount;
        } else if (gt::model::isLineElement(el)) {
            const double L = elementLengthMeters(model, el);
            const double A = effectiveElementArea(el);
            const double rho = el.density > 0.0 ? el.density : 7850.0;
            const double mass = L * A * rho;
            if (gt::model::isCableRole(el.role)) {
                ++cableCount;
                estimatedCableMassKg += mass;
            } else {
                ++strutCount;
                estimatedSteelMassKg += mass;
            }
        }
    }
    for (const auto& beam : model.beamElements()) {
        if (!beam.enabled) continue;
        const double L = beamLengthMeters(model, beam);
        const double rho = beam.density > 0.0 ? beam.density : 7850.0;
        estimatedSteelMassKg += L * std::max(0.0, beam.area) * rho;
    }

    auto captureHelper = [&](const ViewportCaptureRequest& req, bool isHalfWidthPair = false) -> QImage {
        if (!config.include3DFigures || !capture3D) {
            return {};
        }
        ViewportCaptureRequest r = req;
        r.width = config.imageWidth;
        r.height = config.imageHeight;
        r.whiteBackground = config.whiteBackground;
        return decorateCapturedImage(capture3D(r), r.overlayTitle, isHalfWidthPair);
    };

    // 预先检索最近一次收敛的找形平衡态结果（供第4章展示及第7章在无静力工况时作为预应力内力来源）
    const gt::analysis::FormFindingResult* lastEquilibriumResult = nullptr;
    QString lastEquilibriumName;
    auto scanEquilibrium = [&](const gt::design::ParameterDesignState* state) {
        if (state == nullptr) return;
        for (const auto& t : state->tasks) {
            if (t.hasFormFindingResult && t.formFindingResult.exitFlag > 0) {
                lastEquilibriumResult = &t.formFindingResult;
                lastEquilibriumName = t.name;
            }
        }
    };
    scanEquilibrium(input.parameterDesign);
    scanEquilibrium(input.shapeDesign);
    scanEquilibrium(input.topologyDesign);

    SummaryFindings findings;
    bool firstChapter = true;

    // =========================================================================
    // 第 1 章：工程概况与设计依据
    // =========================================================================
    if (config.includeOverview) {
        if (!reportStep(8, QStringLiteral("正在编写第 1 章：工程概况与设计依据..."))) {
            if (errorMessage) *errorMessage = QStringLiteral("已取消生成计算书。");
            return false;
        }
        doc.addHeading1(QStringLiteral("工程概况与设计依据"), !firstChapter);
        firstChapter = false;

        doc.addHeading2(QStringLiteral("工程概况"));
        QStringList memberParts;
        if (cableCount > 0) memberParts << QStringLiteral("%1 根拉索").arg(cableCount);
        if (strutCount > 0) memberParts << QStringLiteral("%1 根压杆/拉杆").arg(strutCount);
        if (!model.beamElements().empty()) memberParts << QStringLiteral("%1 根空间梁单元").arg(model.beamElements().size());
        if (membraneCount > 0) memberParts << QStringLiteral("%1 片膜单元").arg(membraneCount);
        const QString memberSummary = memberParts.isEmpty()
                                          ? QStringLiteral("若干结构构件")
                                          : memberParts.join(QStringLiteral("、"));

        doc.addParagraph(
            QStringLiteral("本计算书针对“%1”开展结构整体建模、静动力性能及规范承载力复核计算。"
                           "结构体系为%2，当前处于%3阶段。计算模型平面包络尺寸为 %4 m × %5 m，"
                           "结构高度 %6 m，参考控制跨度约 %7 m。全模型共包含 %8 个广义节点（%9 个活动子节点）、"
                           "%10及 %11 处边界支座约束。")
                .arg(config.projectName,
                     config.structureType,
                     config.designStage,
                     fmtNum(bounds.spanX, 2),
                     fmtNum(bounds.spanY, 2),
                     fmtNum(bounds.spanZ, 2),
                     fmtNum(referenceSpan, 2))
                .arg(model.generalizedNodes().size())
                .arg(totalSubnodes)
                .arg(memberSummary)
                .arg(model.constraints().size()));

        QVector<QStringList> overviewRows = {
            {QStringLiteral("工程名称"), config.projectName, QStringLiteral("设计阶段"), config.designStage},
            {QStringLiteral("结构体系"), config.structureType, QStringLiteral("计算软件"), QStringLiteral("CGCS 空间结构分析软件")},
            {QStringLiteral("X 向跨度 / 尺寸"), QStringLiteral("%1 m").arg(fmtNum(bounds.spanX, 2)),
             QStringLiteral("Y 向跨度 / 尺寸"), QStringLiteral("%1 m").arg(fmtNum(bounds.spanY, 2))},
            {QStringLiteral("Z 向结构高度"), QStringLiteral("%1 m").arg(fmtNum(bounds.spanZ, 2)),
             QStringLiteral("参考计算跨度 L"), QStringLiteral("%1 m").arg(fmtNum(referenceSpan, 2))},
            {QStringLiteral("估算钢构件自重"), QStringLiteral("%1 t").arg(fmtNum(estimatedSteelMassKg / 1000.0, 2)),
             QStringLiteral("估算拉索自重"), QStringLiteral("%1 t").arg(fmtNum(estimatedCableMassKg / 1000.0, 2))}
        };
        doc.addTable(QStringLiteral("工程基本信息汇总表"),
                     {{QStringLiteral("项目"), 19, Align::Left},
                      {QStringLiteral("参数/内容"), 31, Align::Center},
                      {QStringLiteral("项目"), 19, Align::Left},
                      {QStringLiteral("参数/内容"), 31, Align::Center}},
                     overviewRows);

        doc.addHeading2(QStringLiteral("设计依据与执行规范"));
        doc.addBulletItem(QStringLiteral("《工程结构通用规范》"), QStringLiteral("GB 55001-2021"));
        doc.addBulletItem(QStringLiteral("《钢结构通用规范》"), QStringLiteral("GB 55006-2021"));
        doc.addBulletItem(QStringLiteral("《钢结构设计标准》"), QStringLiteral("GB 50017-2017"));
        doc.addBulletItem(QStringLiteral("《空间网格结构技术规程》"), QStringLiteral("JGJ 7-2010"));
        doc.addBulletItem(QStringLiteral("《索结构技术规程》"), QStringLiteral("JGJ 257-2012"));
        doc.addBulletItem(QStringLiteral("《建筑结构荷载规范》"), QStringLiteral("GB 50009-2012"));
        doc.addBulletItem(QStringLiteral("《建筑抗震设计标准》"), QStringLiteral("GB 50011-2010（2024年版）"));

        doc.addHeading2(QStringLiteral("设计控制指标"));
        double fDesign = 305.0e6;
        double fYield = 355.0e6;
        if (!config.designCode.steelGrade.trimmed().isEmpty()) {
            gt::analysis::gbSteelStrength(config.designCode.steelGrade, 0.016, &fDesign, &fYield);
        }
        QVector<QStringList> criteriaRows = {
            {QStringLiteral("钢构件强度与稳定"),
             QStringLiteral("GB 50017-2017 / JGJ 7"),
             QStringLiteral("牌号 %1，f = %2 MPa，f_{y} = %3 MPa，利用率 ≤ 1.00")
                 .arg(config.designCode.steelGrade.isEmpty() ? QStringLiteral("自定义") : config.designCode.steelGrade,
                      fmtNum(fDesign / 1.0e6, 0),
                      fmtNum(fYield / 1.0e6, 0))},
            {QStringLiteral("受压/受拉杆容许长细比"),
             QStringLiteral("JGJ 7-2010 表 5.1.3"),
             QStringLiteral("压杆 [λ_{c}] ≤ %1，拉杆 [λ_{t}] ≤ %2，计算长度系数 μ = %3")
                 .arg(fmtNum(config.designCode.compressionSlendernessLimit, 0),
                      fmtNum(config.designCode.tensionSlendernessLimit, 0),
                      fmtNum(config.designCode.effectiveLengthFactor, 2))},
            {QStringLiteral("拉索承载力安全系数"),
             QStringLiteral("JGJ 257-2012"),
             QStringLiteral("公称抗拉强度 %1 MPa，抗力分项/安全系数 γ_{R} = %2")
                 .arg(fmtNum(config.cableBreakingStrengthMpa, 0), fmtNum(config.cableSafetyFactor, 2))},
            {QStringLiteral("结构竖向/合位移挠度限值"),
             QStringLiteral("JGJ 7-2010 第 3.5.1 条"),
             QStringLiteral("w_{max} ≤ L / %1（约 %2 mm）")
                 .arg(fmtNum(config.deflectionSpanDivisor, 0),
                      fmtNum(referenceSpan > 0.0 ? (referenceSpan * 1000.0 / config.deflectionSpanDivisor) : 0.0, 1))},
            {QStringLiteral("整体弹性全过程稳定系数"),
             QStringLiteral("JGJ 7-2010 第 4.3.4 条"),
             QStringLiteral("考虑 L/300 初始几何缺陷，非线性稳定系数 K ≥ %1")
                 .arg(fmtNum(config.requiredStabilityFactor, 2))}
        };
        doc.addTable(QStringLiteral("结构设计控制指标表"),
                     {{QStringLiteral("控制项"), 26, Align::Left},
                      {QStringLiteral("规范依据"), 24, Align::Center},
                      {QStringLiteral("限值与取值要求"), 50, Align::Left}},
                     criteriaRows);
    }

    // =========================================================================
    // 第 2 章：结构计算模型与几何信息
    // =========================================================================
    if (config.includeModelInfo) {
        if (!reportStep(18, QStringLiteral("正在生成第 2 章：结构计算模型与三维视图..."))) {
            if (errorMessage) *errorMessage = QStringLiteral("已取消生成计算书。");
            return false;
        }
        doc.addHeading1(QStringLiteral("结构计算模型与几何信息"), !firstChapter);
        firstChapter = false;

        doc.addHeading2(QStringLiteral("计算模型组成与单元统计"));
        doc.addParagraph(
            QStringLiteral("采用 CGCS 空间结构非线性有限元分析内核建立整体三维计算模型。"
                           "索单元考虑几何大变形及仅受拉（松弛退出工作）特性；杆/梁单元采用共旋大变形几何非线性本构；"
                           "膜单元采用考虑预张力几何刚度的平面应力三角形单元。模型各类对象规模统计见下表。"));

        QVector<QStringList> countRows;
        countRows.push_back({QStringLiteral("广义节点（含刚体）"), QString::number(model.generalizedNodes().size()),
                             QStringLiteral("其中多子节点刚体 %1 个，活动子节点共 %2 个").arg(rigidBodyCount).arg(totalSubnodes)});
        if (cableCount > 0) {
            countRows.push_back({QStringLiteral("拉索单元 (Cable)"), QString::number(cableCount),
                                 QStringLiteral("仅受拉柔性索，估算总重 %1 t").arg(fmtNum(estimatedCableMassKg / 1000.0, 2))});
        }
        if (strutCount > 0) {
            countRows.push_back({QStringLiteral("杆单元 (Strut/Rod)"), QString::number(strutCount),
                                 QStringLiteral("轴向受拉/受压空间杆件")});
        }
        if (!model.beamElements().empty()) {
            countRows.push_back({QStringLiteral("空间梁单元 (Beam)"), QString::number(model.beamElements().size()),
                                 QStringLiteral("考虑轴力、双向弯矩及扭转刚度")});
        }
        if (membraneCount > 0) {
            countRows.push_back({QStringLiteral("膜单元 (Membrane)"), QString::number(membraneCount),
                                 QStringLiteral("张拉膜面网格单元")});
        }
        if (contactCount > 0 || !model.superElements().empty()) {
            countRows.push_back({QStringLiteral("接触/超级单元"),
                                 QString::number(contactCount + static_cast<int>(model.superElements().size())),
                                 QStringLiteral("接触单元 %1 个，超级单元 %2 个").arg(contactCount).arg(model.superElements().size())});
        }
        countRows.push_back({QStringLiteral("边界支座约束"), QString::number(model.constraints().size()),
                             QStringLiteral("固定/滑动/铰接/指定位移约束")});
        doc.addTable(QStringLiteral("有限元计算模型规模统计表"),
                     {{QStringLiteral("模型对象类型"), 28, Align::Left},
                      {QStringLiteral("数量"), 16, Align::Center},
                      {QStringLiteral("工程说明"), 56, Align::Left}},
                     countRows);

        // 材料与截面分类统计表
        doc.addHeading2(QStringLiteral("材料与截面特性汇总"));
        struct SectionSummary {
            QString typeLabel;
            QString sectionLabel;
            double E = 0.0;
            double areaCm2 = 0.0;
            int count = 0;
            double totalLengthM = 0.0;
            double totalMassKg = 0.0;
        };
        std::map<QString, SectionSummary> sectionMap;
        for (const auto& el : model.elements()) {
            if (!gt::model::isLineElement(el)) continue;
            const QString typeStr = gt::model::isCableRole(el.role) ? QStringLiteral("拉索") : QStringLiteral("杆件");
            const double A = effectiveElementArea(el);
            const QString secName = el.sectionName.trimmed().isEmpty()
                                        ? QStringLiteral("A=%1 cm²").arg(fmtNum(A * 1.0e4, 2))
                                        : el.sectionName.trimmed();
            const QString key = QStringLiteral("%1|%2|%3").arg(typeStr, secName, fmtNum(el.elasticModulus / 1.0e9, 1));
            auto& s = sectionMap[key];
            s.typeLabel = typeStr;
            s.sectionLabel = secName;
            s.E = el.elasticModulus;
            s.areaCm2 = A * 1.0e4;
            s.count += 1;
            const double L = elementLengthMeters(model, el);
            s.totalLengthM += L;
            s.totalMassKg += L * A * (el.density > 0.0 ? el.density : 7850.0);
        }
        for (const auto& beam : model.beamElements()) {
            if (!beam.enabled) continue;
            const QString secName = beam.sectionName.trimmed().isEmpty()
                                        ? QStringLiteral("梁 A=%1 cm²").arg(fmtNum(beam.area * 1.0e4, 2))
                                        : beam.sectionName.trimmed();
            const QString key = QStringLiteral("梁|%1|%2").arg(secName, fmtNum(beam.elasticModulus / 1.0e9, 1));
            auto& s = sectionMap[key];
            s.typeLabel = QStringLiteral("梁单元");
            s.sectionLabel = secName;
            s.E = beam.elasticModulus;
            s.areaCm2 = beam.area * 1.0e4;
            s.count += 1;
            const double L = beamLengthMeters(model, beam);
            s.totalLengthM += L;
            s.totalMassKg += L * std::max(0.0, beam.area) * (beam.density > 0.0 ? beam.density : 7850.0);
        }

        if (!sectionMap.empty()) {
            QVector<QStringList> secRows;
            int sumCount = 0;
            double sumLengthM = 0.0;
            double sumMassKg = 0.0;
            for (const auto& [k, s] : sectionMap) {
                sumCount += s.count;
                sumLengthM += s.totalLengthM;
                sumMassKg += s.totalMassKg;
                secRows.push_back({
                    s.typeLabel,
                    s.sectionLabel,
                    QString::number(s.count),
                    fmtNum(s.E / 1.0e9, 1),
                    fmtNum(s.areaCm2, 2),
                    fmtNum(s.totalLengthM, 1),
                    fmtNum(s.totalMassKg / 1000.0, 2)
                });
            }
            secRows.push_back({
                QStringLiteral("合计"),
                QStringLiteral("共 %1 种截面规格").arg(sectionMap.size()),
                QString::number(sumCount),
                QStringLiteral("—"),
                QStringLiteral("—"),
                fmtNum(sumLengthM, 1),
                fmtNum(sumMassKg / 1000.0, 2)
            });
            doc.addTable(QStringLiteral("主要构件截面与材料用量汇总表"),
                         {{QStringLiteral("构件类型"), 12, Align::Center},
                          {QStringLiteral("截面规格"), 26, Align::Left},
                          {QStringLiteral("数量(根)"), 11, Align::Center},
                          {QStringLiteral("E (GPa)"), 11, Align::Right},
                          {QStringLiteral("截面积(cm^{2})"), 14, Align::Right},
                          {QStringLiteral("总长(m)"), 13, Align::Right},
                          {QStringLiteral("估算重(t)"), 13, Align::Right}},
                         secRows,
                         true);
        }

        // 三维模型视图自动批量截图
        if (config.include3DFigures && capture3D) {
            doc.addHeading2(QStringLiteral("三维计算模型几何视图"));
            ViewportCaptureRequest isoReq;
            isoReq.model = &model;
            isoReq.viewPreset = SceneViewportWidget::ViewPreset::Isometric;
            isoReq.showConstraints = true;
            isoReq.showLoads = false;
            isoReq.overlayTitle = QStringLiteral("三维轴测视图 (ISO)");
            const QImage isoImg = captureHelper(isoReq, true);

            ViewportCaptureRequest topReq = isoReq;
            topReq.viewPreset = SceneViewportWidget::ViewPreset::Top;
            topReq.overlayTitle = QStringLiteral("平面俯视图 (X-Y)");
            const QImage topImg = captureHelper(topReq, true);

            doc.addImagePair(ReportChartRenderer::encodePng(isoImg), isoImg.width(), isoImg.height(),
                             QStringLiteral("整体三维计算模型轴测图"),
                             ReportChartRenderer::encodePng(topImg), topImg.width(), topImg.height(),
                             QStringLiteral("结构平面布置图（俯视图）"));

            ViewportCaptureRequest frontReq = isoReq;
            frontReq.viewPreset = SceneViewportWidget::ViewPreset::Front;
            frontReq.overlayTitle = QStringLiteral("正立面图 (X-Z)");
            const QImage frontImg = captureHelper(frontReq, true);

            ViewportCaptureRequest rightReq = isoReq;
            rightReq.viewPreset = SceneViewportWidget::ViewPreset::Right;
            rightReq.overlayTitle = QStringLiteral("侧立面图 (Y-Z)");
            const QImage rightImg = captureHelper(rightReq, true);

            doc.addImagePair(ReportChartRenderer::encodePng(frontImg), frontImg.width(), frontImg.height(),
                             QStringLiteral("结构正立面图"),
                             ReportChartRenderer::encodePng(rightImg), rightImg.width(), rightImg.height(),
                             QStringLiteral("结构侧立面图"));
        }
    }

    // =========================================================================
    // 第 3 章：边界条件与荷载工况
    // =========================================================================
    if (config.includeLoads) {
        if (!reportStep(28, QStringLiteral("正在生成第 3 章：边界条件与荷载工况..."))) {
            if (errorMessage) *errorMessage = QStringLiteral("已取消生成计算书。");
            return false;
        }
        doc.addHeading1(QStringLiteral("边界条件与荷载工况"), !firstChapter);
        firstChapter = false;

        doc.addHeading2(QStringLiteral("支座边界条件"));
        std::map<QString, int> constraintTypeCounts;
        for (const auto& c : model.constraints()) {
            QString dofTag;
            QString dofDisplay;
            if (c.fixedTranslations[0]) { dofTag += QStringLiteral("Ux "); dofDisplay += QStringLiteral("U_{x} "); }
            if (c.fixedTranslations[1]) { dofTag += QStringLiteral("Uy "); dofDisplay += QStringLiteral("U_{y} "); }
            if (c.fixedTranslations[2]) { dofTag += QStringLiteral("Uz "); dofDisplay += QStringLiteral("U_{z} "); }
            if (c.fixedRotations[0]) { dofTag += QStringLiteral("Rx "); dofDisplay += QStringLiteral("R_{x} "); }
            if (c.fixedRotations[1]) { dofTag += QStringLiteral("Ry "); dofDisplay += QStringLiteral("R_{y} "); }
            if (c.fixedRotations[2]) { dofTag += QStringLiteral("Rz "); dofDisplay += QStringLiteral("R_{z} "); }
            const QString dofClean = dofTag.trimmed().isEmpty() ? QStringLiteral("关联约束") : dofTag.trimmed();
            const QString dofFormatted = dofDisplay.trimmed().isEmpty() ? QStringLiteral("关联约束") : dofDisplay.trimmed();
            const QString typeZh = localizeConstraintType(c.type, dofClean);
            const QString key = QStringLiteral("%1|%2").arg(typeZh, dofFormatted);
            constraintTypeCounts[key] += 1;
        }
        if (!constraintTypeCounts.empty()) {
            QVector<QStringList> cRows;
            for (const auto& [key, cnt] : constraintTypeCounts) {
                const QStringList parts = key.split(QLatin1Char('|'));
                cRows.push_back({parts.value(0), parts.value(1), QString::number(cnt)});
            }
            doc.addTable(QStringLiteral("支座边界约束汇总表"),
                         {{QStringLiteral("支座/约束类型"), 34, Align::Left},
                          {QStringLiteral("约束自由度"), 44, Align::Center},
                          {QStringLiteral("数量(处)"), 22, Align::Center}},
                         cRows);
        } else {
            doc.addParagraph(QStringLiteral("当前模型未定义显式节点支座约束（可能处于自由悬浮或仅地面接触状态）。"));
        }

        doc.addHeading2(QStringLiteral("荷载工况统计"));
        QVector<QStringList> lgRows;
        for (const auto& lg : model.loadGroups()) {
            int nPoint = 0, nLine = 0, nSurf = 0, nTemp = 0, nInfl = 0;
            double sumFx = 0.0, sumFy = 0.0, sumFz = 0.0;
            for (const auto& pl : model.loads()) {
                if (pl.groupId == lg.id) {
                    ++nPoint;
                    sumFx += pl.preciseForce.x();
                    sumFy += pl.preciseForce.y();
                    sumFz += pl.preciseForce.z();
                }
            }
            for (const auto& ll : model.lineLoads()) {
                if (ll.groupId == lg.id) {
                    ++nLine;
                    sumFx += ll.preciseLoad.x() * ll.referenceLength;
                    sumFy += ll.preciseLoad.y() * ll.referenceLength;
                    sumFz += ll.preciseLoad.z() * ll.referenceLength;
                }
            }
            for (const auto& sl : model.surfaceLoads()) {
                if (sl.groupId == lg.id) {
                    ++nSurf;
                    sumFx += sl.preciseLoad.x() * sl.referenceArea;
                    sumFy += sl.preciseLoad.y() * sl.referenceArea;
                    sumFz += sl.preciseLoad.z() * sl.referenceArea;
                }
            }
            for (const auto& tl : model.temperatureLoads()) {
                if (tl.groupId == lg.id) ++nTemp;
            }
            for (const auto& il : model.inflationLoads()) {
                if (il.groupId == lg.id) ++nInfl;
            }
            QStringList loadParts;
            if (nPoint > 0) loadParts << QStringLiteral("节点荷载 %1 项").arg(nPoint);
            if (nLine > 0) loadParts << QStringLiteral("线荷载 %1 项").arg(nLine);
            if (nSurf > 0) loadParts << QStringLiteral("面荷载 %1 项").arg(nSurf);
            if (nTemp > 0) loadParts << QStringLiteral("温度荷载 %1 项").arg(nTemp);
            if (nInfl > 0) loadParts << QStringLiteral("气压荷载 %1 项").arg(nInfl);
            const QString loadDesc = loadParts.isEmpty() ? QStringLiteral("无外荷载项") : loadParts.join(QStringLiteral("、"));

            QString lgName = lg.name.trimmed().isEmpty() ? QStringLiteral("工况 %1").arg(lg.id) : lg.name.trimmed();
            if (lgName.compare(QStringLiteral("self-weight"), Qt::CaseInsensitive) == 0) {
                lgName = QStringLiteral("结构自重 (self-weight)");
            }
            lgRows.push_back({
                QString::number(lg.id),
                lgName,
                loadDesc,
                fmtNum(sumFx / 1000.0, 2),
                fmtNum(sumFy / 1000.0, 2),
                fmtNum(sumFz / 1000.0, 2)
            });
        }
        if (!lgRows.isEmpty()) {
            doc.addTable(QStringLiteral("基本荷载工况与合力统计表"),
                         {{QStringLiteral("ID"), 8, Align::Center},
                          {QStringLiteral("荷载工况名称"), 26, Align::Left},
                          {QStringLiteral("荷载项组成"), 24, Align::Center},
                          {QStringLiteral("ΣF_{x} (kN)"), 14, Align::Right},
                          {QStringLiteral("ΣF_{y} (kN)"), 14, Align::Right},
                          {QStringLiteral("ΣF_{z} (kN)"), 14, Align::Right}},
                         lgRows);
        } else {
            doc.addParagraph(QStringLiteral("模型中尚未定义外荷载工况（或仅考虑初始预应力及结构自重）。"));
        }

        // 3.3 荷载及工况组合表
        doc.addHeading2(QStringLiteral("荷载及工况组合"));
        std::unordered_map<int, QString> loadGroupNameById;
        int selfWeightGroupId = 0;
        QVector<QPair<int, QString>> liveOrWindGroups;
        for (const auto& lg : model.loadGroups()) {
            QString name = lg.name.trimmed().isEmpty() ? QStringLiteral("工况 %1").arg(lg.id) : lg.name.trimmed();
            if (name.compare(QStringLiteral("self-weight"), Qt::CaseInsensitive) == 0) {
                name = QStringLiteral("结构自重");
                selfWeightGroupId = lg.id;
            } else if (name.contains(QStringLiteral("自重")) || name.contains(QStringLiteral("恒载"))
                       || name.contains(QStringLiteral("dead"), Qt::CaseInsensitive)) {
                if (selfWeightGroupId == 0) selfWeightGroupId = lg.id;
            } else {
                liveOrWindGroups.push_back({lg.id, name});
            }
            loadGroupNameById[lg.id] = name;
        }

        auto formatTaskCombinationExpr = [&](const gt::analysis::FormFindingOptions& opt,
                                             double* outMaxFactor) -> QString {
            QStringList terms;
            double maxF = 1.0;
            bool hasSw = false;
            if (!opt.loadGroupFactors.empty()) {
                for (const auto& lgf : opt.loadGroupFactors) {
                    if (std::abs(lgf.factor) < 1.0e-9) continue;
                    const auto it = loadGroupNameById.find(lgf.loadGroupId);
                    const QString gName = it != loadGroupNameById.end()
                                              ? it->second
                                              : QStringLiteral("工况%1").arg(lgf.loadGroupId);
                    if (lgf.loadGroupId == selfWeightGroupId) hasSw = true;
                    maxF = std::max(maxF, std::abs(lgf.factor));
                    terms << QStringLiteral("%1×%2").arg(fmtNum(lgf.factor, 2), gName);
                }
            } else if (!opt.activeLoadGroupIds.empty()) {
                for (int gid : opt.activeLoadGroupIds) {
                    const auto it = loadGroupNameById.find(gid);
                    const QString gName = it != loadGroupNameById.end()
                                              ? it->second
                                              : QStringLiteral("工况%1").arg(gid);
                    if (gid == selfWeightGroupId) hasSw = true;
                    terms << QStringLiteral("1.00×%1").arg(gName);
                }
            } else if (opt.considerLoads && !model.loadGroups().empty()) {
                for (const auto& lg : model.loadGroups()) {
                    if (lg.id == selfWeightGroupId) hasSw = true;
                    terms << QStringLiteral("1.00×%1").arg(loadGroupNameById[lg.id]);
                }
            }
            if (opt.considerSelfWeight && !hasSw) {
                terms.prepend(QStringLiteral("1.00×结构自重"));
            }
            if (outMaxFactor) *outMaxFactor = maxF;
            return terms.isEmpty() ? QStringLiteral("1.00×初始预应力 (P)") : terms.join(QStringLiteral(" + "));
        };

        QVector<QStringList> combRows;
        int combSeq = 0;

        // 优先提取工程中已配置的各分析任务实际荷载组合
        if (input.analysisTasks != nullptr) {
            for (const auto& task : input.analysisTasks->tasks) {
                const QString type = task.typeKey.trimmed().toLower();
                if (type != QStringLiteral("static") && type != QStringLiteral("globalstability")) {
                    continue;
                }
                double maxFactor = 1.0;
                const QString expr = formatTaskCombinationExpr(task.options, &maxFactor);
                QString typeZh = (type == QStringLiteral("static")) ? QStringLiteral("静力分析")
                                                                    : QStringLiteral("整体稳定");
                QString catZh;
                if (type == QStringLiteral("globalstability")) {
                    catZh = QStringLiteral("稳定验算组合");
                } else if (maxFactor >= 1.15) {
                    catZh = QStringLiteral("基本组合 (ULS)");
                } else {
                    catZh = QStringLiteral("标准组合 (SLS)");
                }
                combRows.push_back({
                    QStringLiteral("C%1").arg(++combSeq),
                    task.name.trimmed().isEmpty() ? QStringLiteral("组合工况 %1").arg(combSeq) : task.name.trimmed(),
                    typeZh,
                    expr,
                    catZh
                });
            }
        }

        // 若工程尚未显式建立静力/稳定组合任务，依据 GB 55001-2021 与模型已有荷载工况生成规范组合表
        bool generatedNormCombinations = false;
        if (combRows.isEmpty()) {
            generatedNormCombinations = true;
            const QString deadName = (selfWeightGroupId > 0) ? loadGroupNameById[selfWeightGroupId]
                                                             : QStringLiteral("结构自重 (D)");
            combRows.push_back({
                QStringLiteral("C%1").arg(++combSeq),
                QStringLiteral("初始预应力成形态"),
                QStringLiteral("找形平衡"),
                QStringLiteral("1.00×初始预应力 (P) + 1.00×%1").arg(deadName),
                QStringLiteral("成形态基准")
            });
            if (liveOrWindGroups.isEmpty()) {
                combRows.push_back({
                    QStringLiteral("C%1").arg(++combSeq),
                    QStringLiteral("恒载控制基本组合"),
                    QStringLiteral("规范组合"),
                    QStringLiteral("1.00×初始预应力 (P) + 1.30×%1").arg(deadName),
                    QStringLiteral("基本组合 (ULS)")
                });
                combRows.push_back({
                    QStringLiteral("C%1").arg(++combSeq),
                    QStringLiteral("正常使用标准组合"),
                    QStringLiteral("规范组合"),
                    QStringLiteral("1.00×初始预应力 (P) + 1.00×%1").arg(deadName),
                    QStringLiteral("标准组合 (SLS)")
                });
            } else {
                for (int i = 0; i < liveOrWindGroups.size(); ++i) {
                    const QString& wName = liveOrWindGroups[i].second;
                    combRows.push_back({
                        QStringLiteral("C%1").arg(++combSeq),
                        QStringLiteral("基本组合 %1（%2 控制）").arg(i + 1).arg(wName),
                        QStringLiteral("承载力验算"),
                        QStringLiteral("1.00×P + 1.30×%1 + 1.50×%2").arg(deadName, wName),
                        QStringLiteral("基本组合 (ULS)")
                    });
                }
                for (int i = 0; i < liveOrWindGroups.size(); ++i) {
                    const QString& wName = liveOrWindGroups[i].second;
                    combRows.push_back({
                        QStringLiteral("C%1").arg(++combSeq),
                        QStringLiteral("标准组合 %1（%2 作用）").arg(i + 1).arg(wName),
                        QStringLiteral("挠度验算"),
                        QStringLiteral("1.00×P + 1.00×%1 + 1.00×%2").arg(deadName, wName),
                        QStringLiteral("标准组合 (SLS)")
                    });
                }
            }
        }

        doc.addParagraph(
            generatedNormCombinations
                ? QStringLiteral("依据《工程结构通用规范》GB 55001-2021 与《建筑结构荷载规范》GB 50009-2012，"
                                 "结合本模型已定义的基本荷载工况，给出承载能力极限状态（基本组合）与正常使用极限状态（标准组合）的荷载及工况组合汇总表如下：")
                : QStringLiteral("根据工程中各静力与稳定分析任务的荷载分组及分项系数设置，汇总本计算书涉及的荷载及工况组合如下表："));

        doc.addTable(QStringLiteral("荷载及工况组合表"),
                     {{QStringLiteral("编号"), 8, Align::Center},
                      {QStringLiteral("组合工况名称"), 20, Align::Left},
                      {QStringLiteral("分析类型"), 12, Align::Center},
                      {QStringLiteral("荷载组合表达式"), 44, Align::Left},
                      {QStringLiteral("组合类别"), 16, Align::Center}},
                     combRows);

        if (config.include3DFigures && capture3D && !lgRows.isEmpty()) {
            ViewportCaptureRequest loadReq;
            loadReq.model = &model;
            loadReq.viewPreset = SceneViewportWidget::ViewPreset::Isometric;
            loadReq.showConstraints = true;
            loadReq.showLoads = true;
            loadReq.overlayTitle = QStringLiteral("边界约束与外荷载布置图");
            const QImage loadImg = captureHelper(loadReq);
            doc.addImage(ReportChartRenderer::encodePng(loadImg), loadImg.width(), loadImg.height(),
                         14.2, QStringLiteral("结构支座约束与荷载布置三维示意图"));
        }
    }

    // =========================================================================
    // 可选模块：找形与找力分析
    // =========================================================================
    if (config.includeFormForceFinding) {
        QVector<QStringList> designRows;

        auto collectDesignState = [&](const gt::design::ParameterDesignState* state, const QString& workflowLabel) {
            if (state == nullptr) return;
            for (const auto& t : state->tasks) {
                if (t.hasForceFindingResult) {
                    designRows.push_back({
                        workflowLabel,
                        t.name.isEmpty() ? QStringLiteral("找力分析") : t.name,
                        QStringLiteral("平衡矩阵秩=%1，自应力模态维数 s=%2，有效构件=%3")
                            .arg(t.forceFindingResult.rank)
                            .arg(t.forceFindingResult.nullity)
                            .arg(t.forceFindingResult.effectiveMemberCount),
                        t.forceFindingResult.hasSelfStress ? QStringLiteral("满足（存在自应力模态）") : QStringLiteral("无自应力模态")
                    });
                }
                if (t.hasFormFindingResult) {
                    const double resNorm = gt::analysis::convergenceResidualRmsNorm(t.formFindingResult);
                    const double maxF = gt::mainwindow_post::maxAbsElementForceForResult(t.formFindingResult);
                    designRows.push_back({
                        workflowLabel,
                        t.name.isEmpty() ? QStringLiteral("找形平衡求解") : t.name,
                        QStringLiteral("迭代 %1 步，RMS 残差=%2，最大预应力轴力=%3 kN")
                            .arg(t.formFindingResult.output.iterations)
                            .arg(fmtSci(resNorm, 2))
                            .arg(fmtNum(maxF / 1000.0, 2)),
                        t.formFindingResult.exitFlag > 0 ? QStringLiteral("满足（已收敛）") : QStringLiteral("未收敛")
                    });
                }
            }
        };
        collectDesignState(input.parameterDesign, QStringLiteral("参数设计"));
        collectDesignState(input.shapeDesign, QStringLiteral("形态设计"));
        collectDesignState(input.topologyDesign, QStringLiteral("拓扑设计"));

        if (!designRows.isEmpty()) {
            if (!reportStep(38, QStringLiteral("正在生成找形与找力分析章节..."))) {
                if (errorMessage) *errorMessage = QStringLiteral("已取消生成计算书。");
                return false;
            }
            doc.addHeading1(QStringLiteral("找形与找力分析"), !firstChapter);
            firstChapter = false;

            doc.addParagraph(
                QStringLiteral("针对预应力索杆/索膜空间结构，首先进行自应力模态找力与初始预应力平衡态找形分析，"
                               "确保结构在初始预张力作用下处于自平衡几何构形，具备良好的初始几何刚度。"));
            doc.addTable(QStringLiteral("找形与找力分析任务结果汇总表"),
                         {{QStringLiteral("设计模块"), 16, Align::Center},
                          {QStringLiteral("任务名称"), 22, Align::Left},
                          {QStringLiteral("求解核心指标"), 44, Align::Left},
                          {QStringLiteral("收敛/判定"), 18, Align::Center, true}},
                         designRows);

            if (lastEquilibriumResult != nullptr && config.include3DFigures && capture3D) {
                gt::model::GuiModel previewModel = model;
                QString applyErr;
                if (gt::mainwindow_post::applyFormFindingResultForPreview(previewModel, *lastEquilibriumResult, &applyErr)) {
                    const SceneViewportWidget::ElementScalarStyle scalar =
                        buildAxialForceScalarStyle(previewModel,
                                                   *lastEquilibriumResult,
                                                   QStringLiteral("预应力轴力 (kN)"));

                    ViewportCaptureRequest req;
                    req.model = &previewModel;
                    req.viewPreset = SceneViewportWidget::ViewPreset::Isometric;
                    req.elementScalar = scalar;
                    req.overlayTitle = QStringLiteral("初始预应力态轴力分布云图（kN）");
                    const QImage img = captureHelper(req);
                    doc.addImage(ReportChartRenderer::encodePng(img), img.width(), img.height(),
                                 14.2, QStringLiteral("初始预应力平衡态轴力分布云图（%1）").arg(lastEquilibriumName));
                }
            }
        }
    }

    // 收集各类已完成分析任务
    QVector<const gt::analysis::AnalysisTask*> staticTasks;
    QVector<const gt::analysis::AnalysisTask*> modalTasks;
    QVector<const gt::analysis::AnalysisTask*> stabilityTasks;
    QVector<const gt::analysis::AnalysisTask*> dynamicTasks;

    if (input.analysisTasks != nullptr) {
        for (const auto& task : input.analysisTasks->tasks) {
            if (!task.hasResult) continue;
            const QString type = task.typeKey.trimmed().toLower();
            if (type == QStringLiteral("static") && taskSelected(task.id, config.selectedStaticTaskIds)) {
                staticTasks.push_back(&task);
            } else if (type == QStringLiteral("modal") && taskSelected(task.id, config.selectedModalTaskIds)) {
                modalTasks.push_back(&task);
            } else if (type == QStringLiteral("globalstability") && taskSelected(task.id, config.selectedStabilityTaskIds)) {
                stabilityTasks.push_back(&task);
            } else if (type == QStringLiteral("dynamic") && taskSelected(task.id, config.selectedDynamicTaskIds)) {
                dynamicTasks.push_back(&task);
            }
        }
    }

    // =========================================================================
    // 可选模块：静力分析
    // =========================================================================
    if (config.includeStaticAnalysis && !staticTasks.isEmpty()) {
        if (!reportStep(48, QStringLiteral("正在生成静力分析章节与云图..."))) {
            if (errorMessage) *errorMessage = QStringLiteral("已取消生成计算书。");
            return false;
        }
        doc.addHeading1(QStringLiteral("静力分析"), !firstChapter);
        firstChapter = false;
        findings.hasStatic = true;

        doc.addParagraph(
            QStringLiteral("考虑几何大变形及拉索松弛非线性，对各静力荷载工况开展全过程非线性静力平衡分析。"
                           "本节汇总各工况的收敛精度、节点最大变形、挠跨比验算及构件内力极值，并给出典型工况变形与内力云图。"));

        QVector<QStringList> staticSummaryRows;
        for (const auto* task : staticTasks) {
            const gt::model::GuiModel& refModel =
                task->staticResult.referenceModel.generalizedNodes().empty() ? model : task->staticResult.referenceModel;
            const gt::model::GuiModel& defModel =
                task->resultModel.generalizedNodes().empty() ? model : task->resultModel;
            const double maxDispM = gt::mainwindow_post::maxDisplacementBetweenModels(defModel, &refModel);
            const double maxDispMm = maxDispM * 1000.0;
            findings.maxStaticDispMm = std::max(findings.maxStaticDispMm, maxDispMm);

            double maxTensionN = 0.0, minCompN = 0.0;
            for (double f : task->result.elementForces) {
                maxTensionN = std::max(maxTensionN, f);
                minCompN = std::min(minCompN, f);
            }
            for (double f : task->result.beamElementForces) {
                maxTensionN = std::max(maxTensionN, f);
                minCompN = std::min(minCompN, f);
            }

            QString ratioText = QStringLiteral("—");
            QString dispStatus = QStringLiteral("满足");
            if (referenceSpan > 0.0 && maxDispM > 1.0e-9) {
                const double denom = referenceSpan / maxDispM;
                findings.maxDeflectionRatioDenom = std::min(findings.maxDeflectionRatioDenom, denom);
                ratioText = QStringLiteral("L / %1").arg(fmtNum(denom, 0));
                if (denom < config.deflectionSpanDivisor) {
                    dispStatus = QStringLiteral("超限");
                    findings.deflectionOk = false;
                }
            }

            staticSummaryRows.push_back({
                task->name,
                task->result.exitFlag > 0 ? QStringLiteral("收敛(%1步)").arg(task->result.output.iterations)
                                          : QStringLiteral("未收敛"),
                fmtNum(maxDispMm, 2),
                ratioText,
                fmtNum(maxTensionN / 1000.0, 2),
                fmtNum(minCompN / 1000.0, 2),
                dispStatus
            });
        }

        doc.addTable(QStringLiteral("静力分析各工况核心响应汇总表"),
                     {{QStringLiteral("静力工况名称"), 22, Align::Left},
                      {QStringLiteral("求解状态"), 14, Align::Center},
                      {QStringLiteral("最大合位移(mm)"), 14, Align::Right},
                      {QStringLiteral("挠跨比"), 12, Align::Center},
                      {QStringLiteral("最大拉力(kN)"), 14, Align::Right},
                      {QStringLiteral("最大压力(kN)"), 14, Align::Right},
                      {QStringLiteral("挠度判定"), 10, Align::Center, true}},
                     staticSummaryRows);

        // 对前 3 个静力任务输出详细位移/内力云图（以及分步荷载-位移曲线）
        const int detailLimit = std::min<int>(staticTasks.size(), 3);
        for (int idx = 0; idx < detailLimit; ++idx) {
            const auto* task = staticTasks[idx];
            doc.addHeading2(QStringLiteral("工况：%1").arg(task->name));

            const gt::model::GuiModel& refModel =
                task->staticResult.referenceModel.generalizedNodes().empty() ? model : task->staticResult.referenceModel;
            const gt::model::GuiModel& defModel =
                task->resultModel.generalizedNodes().empty() ? model : task->resultModel;

            // 计算节点位移分布用于云图与极值表
            gt::mainwindow_post::ReferenceSubnodeLookup refLookup(&refModel);
            SceneViewportWidget::NodalScalarStyle dispScalar;
            dispScalar.enabled = true;
            dispScalar.signedValues = false;
            dispScalar.label = QStringLiteral("合位移 (mm)");

            double maxUx = 0.0, maxUy = 0.0, maxUz = 0.0, maxUmag = 0.0;
            int maxUxId = 0, maxUyId = 0, maxUzId = 0, maxUmagId = 0;
            for (const auto& node : defModel.generalizedNodes()) {
                for (std::size_t si = 0; si < node.subnodes.size(); ++si) {
                    const auto& sub = node.subnodes[si];
                    const auto* refSub = refLookup.find(node.id, sub.id, si);
                    if (refSub == nullptr) continue;
                    const auto d = (sub.preciseLocalCoord - refSub->preciseLocalCoord) * 1000.0; // mm
                    const double mag = d.norm();
                    dispScalar.valuesBySubnodeId[sub.id] = mag;
                    if (std::abs(d.x()) > std::abs(maxUx)) { maxUx = d.x(); maxUxId = sub.id; }
                    if (std::abs(d.y()) > std::abs(maxUy)) { maxUy = d.y(); maxUyId = sub.id; }
                    if (std::abs(d.z()) > std::abs(maxUz)) { maxUz = d.z(); maxUzId = sub.id; }
                    if (mag > maxUmag) { maxUmag = mag; maxUmagId = sub.id; }
                }
            }
            dispScalar.displayMinValue = 0.0;
            dispScalar.displayMaxValue = maxUmag;
            dispScalar.maxValue = maxUmag;

            QVector<QStringList> dispRows = {
                {QStringLiteral("X 向最大位移 U_{x}"), QString::number(maxUxId), fmtNum(maxUx, 2)},
                {QStringLiteral("Y 向最大位移 U_{y}"), QString::number(maxUyId), fmtNum(maxUy, 2)},
                {QStringLiteral("Z 向最大位移 U_{z}"), QString::number(maxUzId), fmtNum(maxUz, 2)},
                {QStringLiteral("最大合位移 U_{max}"), QString::number(maxUmagId), fmtNum(maxUmag, 2)}
            };
            doc.addTable(QStringLiteral("%1 节点位移极值表").arg(task->name),
                         {{QStringLiteral("位移分量"), 40, Align::Left},
                          {QStringLiteral("控制节点号"), 30, Align::Center},
                          {QStringLiteral("位移极值 (mm)"), 30, Align::Right}},
                         dispRows);

            // 轴力云图数据（与主界面后处理口径一致：支持分段摩擦索、elementForceForPreview 回退及梁单元负 ID）
            const SceneViewportWidget::ElementScalarStyle forceScalar =
                buildAxialForceScalarStyle(defModel, task->result, QStringLiteral("轴力 (kN)"));

            if (config.include3DFigures && capture3D) {
                ViewportCaptureRequest dispReq;
                dispReq.model = &defModel;
                dispReq.referenceModel = &refModel;
                dispReq.showReference = true;
                dispReq.viewPreset = SceneViewportWidget::ViewPreset::Isometric;
                dispReq.nodalScalar = dispScalar;
                dispReq.overlayTitle = QStringLiteral("节点合位移云图 (mm)");
                const QImage dispImg = captureHelper(dispReq, true);

                ViewportCaptureRequest forceReq;
                forceReq.model = &defModel;
                forceReq.viewPreset = SceneViewportWidget::ViewPreset::Isometric;
                forceReq.elementScalar = forceScalar;
                forceReq.overlayTitle = QStringLiteral("构件轴力云图 (kN)");
                const QImage forceImg = captureHelper(forceReq, true);

                doc.addImagePair(ReportChartRenderer::encodePng(dispImg), dispImg.width(), dispImg.height(),
                                 QStringLiteral("%1 变形与合位移云图").arg(task->name),
                                 ReportChartRenderer::encodePng(forceImg), forceImg.width(), forceImg.height(),
                                 QStringLiteral("%1 构件轴力分布云图").arg(task->name));
            }

            // 若有分步加载，输出 2D 荷载-位移曲线
            if (task->staticResult.loadSteppingEnabled && task->staticResult.steps.size() >= 2) {
                ReportChartRenderer::LineSeries curve;
                curve.name = task->name;
                curve.color = QColor(27, 54, 93);
                curve.showMarkers = true;
                curve.points.push_back(QPointF(0.0, 0.0));
                for (const auto& st : task->staticResult.steps) {
                    if (!st.success) continue;
                    const double stepDispMm =
                        gt::mainwindow_post::maxDisplacementBetweenModels(st.previewModel, &refModel) * 1000.0;
                    curve.points.push_back(QPointF(stepDispMm, st.loadFactor));
                }
                const QImage chart = ReportChartRenderer::renderLineChart(
                    QStringLiteral("%1 荷载-最大位移非线性曲线").arg(task->name),
                    QStringLiteral("结构最大节点合位移 (mm)"),
                    QStringLiteral("荷载比例系数 λ"),
                    {curve});
                doc.addImage(ReportChartRenderer::encodePng(chart), chart.width(), chart.height(),
                             13.8, QStringLiteral("%1 荷载-位移全过程曲线").arg(task->name));
            }
        }
    }

    // =========================================================================
    // 可选模块：模态分析
    // =========================================================================
    if (config.includeModalAnalysis && !modalTasks.isEmpty()) {
        if (!reportStep(60, QStringLiteral("正在生成模态分析章节与振型图..."))) {
            if (errorMessage) *errorMessage = QStringLiteral("已取消生成计算书。");
            return false;
        }
        doc.addHeading1(QStringLiteral("模态分析"), !firstChapter);
        firstChapter = false;
        findings.hasModal = true;

        doc.addParagraph(
            QStringLiteral("基于结构平衡态切线刚度矩阵（含预应力几何刚度）与质量矩阵开展广义特征值模态分析，"
                           "获取结构前若干阶自振频率、自振周期及典型振型形态，用于评估结构刚度分布与动力特性。"));

        for (const auto* task : modalTasks) {
            const auto& mr = task->modalResult;
            if (mr.frequencyHz.size() <= 0) continue;

            if (findings.firstFreqHz <= 0.0 && mr.frequencyHz.size() > 0) {
                findings.firstFreqHz = mr.frequencyHz(0);
                findings.firstPeriodSec = mr.periodSec.size() > 0 ? mr.periodSec(0) : 0.0;
            }

            doc.addHeading2(QStringLiteral("模态任务：%1").arg(task->name));
            const int nModes = static_cast<int>(mr.frequencyHz.size());
            QVector<QStringList> modeRows;
            QVector<ReportChartRenderer::BarItem> freqBars;
            for (int i = 0; i < nModes; ++i) {
                const double f = mr.frequencyHz(i);
                const double T = i < mr.periodSec.size() ? mr.periodSec(i) : (f > 1.0e-12 ? 1.0 / f : 0.0);
                const double w = i < mr.omegaRadPerSec.size() ? mr.omegaRadPerSec(i) : (2.0 * 3.14159265358979323846 * f);
                const double res = i < mr.modalResidualNorms.size() ? mr.modalResidualNorms(i) : 0.0;
                modeRows.push_back({
                    QStringLiteral("第 %1 阶").arg(i + 1),
                    fmtNum(f, 4),
                    fmtNum(T, 4),
                    fmtNum(w, 3),
                    fmtSci(res, 2)
                });
                if (i < 12) {
                    freqBars.push_back({QStringLiteral("第%1阶").arg(i + 1), f, QColor(31, 78, 121)});
                }
            }

            doc.addTable(QStringLiteral("%1 自振频率与周期汇总表").arg(task->name),
                         {{QStringLiteral("模态阶次"), 18, Align::Center},
                          {QStringLiteral("自振频率 f (Hz)"), 22, Align::Right},
                          {QStringLiteral("自振周期 T (s)"), 22, Align::Right},
                          {QStringLiteral("圆频率 ω (rad/s)"), 20, Align::Right},
                          {QStringLiteral("特征残差"), 18, Align::Right}},
                         modeRows);

            const QImage freqChart = ReportChartRenderer::renderBarChart(
                QStringLiteral("%1 前 %2 阶自振频率分布").arg(task->name).arg(freqBars.size()),
                QStringLiteral("模态阶次"),
                QStringLiteral("自振频率 (Hz)"),
                freqBars);
            doc.addImage(ReportChartRenderer::encodePng(freqChart), freqChart.width(), freqChart.height(),
                         13.6, QStringLiteral("%1 自振频率分布柱状图").arg(task->name));

            // 批量截取前 N 阶 3D 振型图（两两并排）
            if (config.include3DFigures && capture3D && !mr.deformedNodeTables.empty()) {
                const int figCount = std::min<int>(std::min<int>(config.modalFigureCount, nModes),
                                                   static_cast<int>(mr.deformedNodeTables.size()));
                for (int m = 0; m < figCount; m += 2) {
                    auto buildModeImage = [&](int modeIdx, bool halfWidth) -> QImage {
                        gt::model::GuiModel modeModel;
                        if (!gt::mainwindow_post::buildStabilityPreviewModel(
                                model, mr.deformedNodeTables[modeIdx], &modeModel)) {
                            return {};
                        }
                        ViewportCaptureRequest req;
                        req.model = &modeModel;
                        req.referenceModel = &model;
                        req.showReference = true;
                        req.viewPreset = SceneViewportWidget::ViewPreset::Isometric;
                        req.overlayTitle = QStringLiteral("第 %1 阶振型（f=%2 Hz, T=%3 s）")
                                               .arg(modeIdx + 1)
                                               .arg(fmtNum(mr.frequencyHz(modeIdx), 3))
                                               .arg(fmtNum(mr.periodSec(modeIdx), 3));
                        return captureHelper(req, halfWidth);
                    };

                    const bool isPair = (m + 1 < figCount);
                    const QImage leftImg = buildModeImage(m, isPair);
                    const QString leftCap = QStringLiteral("第 %1 阶振型（f=%2 Hz）")
                                                .arg(m + 1)
                                                .arg(fmtNum(mr.frequencyHz(m), 3));
                    if (isPair) {
                        const QImage rightImg = buildModeImage(m + 1, true);
                        const QString rightCap = QStringLiteral("第 %1 阶振型（f=%2 Hz）")
                                                     .arg(m + 2)
                                                     .arg(fmtNum(mr.frequencyHz(m + 1), 3));
                        doc.addImagePair(ReportChartRenderer::encodePng(leftImg), leftImg.width(), leftImg.height(), leftCap,
                                         ReportChartRenderer::encodePng(rightImg), rightImg.width(), rightImg.height(), rightCap);
                    } else {
                        doc.addImage(ReportChartRenderer::encodePng(leftImg), leftImg.width(), leftImg.height(), 13.8, leftCap);
                    }
                }
            }
        }
    }

    // =========================================================================
    // 可选模块：整体稳定分析
    // =========================================================================
    if (config.includeStabilityAnalysis && !stabilityTasks.isEmpty()) {
        if (!reportStep(72, QStringLiteral("正在生成整体稳定分析章节..."))) {
            if (errorMessage) *errorMessage = QStringLiteral("已取消生成计算书。");
            return false;
        }
        doc.addHeading1(QStringLiteral("整体稳定分析"), !firstChapter);
        firstChapter = false;
        findings.hasStability = true;

        doc.addParagraph(
            QStringLiteral("依据《空间网格结构技术规程》JGJ 7-2010 第 4.3 节要求，对结构依次进行线性特征值屈曲分析与"
                           "考虑初始几何缺陷（以一阶屈曲模态分布、幅值取 L/300）的几何非线性弹性全过程稳定分析，"
                           "以评估结构整体抗屈曲安全储备。"));

        for (const auto* task : stabilityTasks) {
            const auto& sr = task->globalStabilityResult;
            doc.addHeading2(QStringLiteral("稳定分析任务：%1").arg(task->name));

            if (sr.linearOk && std::isfinite(sr.linearFactor)) {
                if (!std::isfinite(findings.minLinearBuckling) || sr.linearFactor < findings.minLinearBuckling) {
                    findings.minLinearBuckling = sr.linearFactor;
                }
            }
            if (sr.nonlinearComputed && std::isfinite(sr.nonlinearFactor)) {
                if (!std::isfinite(findings.minNonlinearBuckling) || sr.nonlinearFactor < findings.minNonlinearBuckling) {
                    findings.minNonlinearBuckling = sr.nonlinearFactor;
                }
                if (sr.nonlinearFactor < config.requiredStabilityFactor) {
                    findings.stabilityOk = false;
                }
            }

            // 线性特征值屈曲表
            if (sr.linearOk && sr.bucklingFactors.size() > 0) {
                QVector<QStringList> linRows;
                for (int i = 0; i < sr.bucklingFactors.size(); ++i) {
                    linRows.push_back({
                        QStringLiteral("第 %1 阶屈曲模态").arg(i + 1),
                        fmtNum(sr.bucklingFactors(i), 3),
                        i == 0 ? QStringLiteral("一阶控制模态（用于非线性初始缺陷）") : QStringLiteral("高阶屈曲模态")
                    });
                }
                doc.addTable(QStringLiteral("%1 线性特征值屈曲荷载系数表").arg(task->name),
                             {{QStringLiteral("屈曲阶次"), 24, Align::Center},
                              {QStringLiteral("线性屈曲系数 λ"), 26, Align::Right},
                              {QStringLiteral("工程说明"), 50, Align::Left}},
                             linRows);
            }

            // 非线性全过程稳定结果表 + 荷载-位移曲线
            if (sr.nonlinearComputed && !sr.nonlinearRuns.empty()) {
                QVector<QStringList> nlRows;
                QVector<ReportChartRenderer::LineSeries> curves;
                const QVector<QColor> palette = {QColor(27, 54, 93), QColor(14, 116, 144), QColor(180, 83, 9)};

                for (std::size_t ri = 0; ri < sr.nonlinearRuns.size(); ++ri) {
                    const auto& run = sr.nonlinearRuns[ri];
                    const QString signLabel = run.imperfectionSign >= 0.0
                                                  ? QStringLiteral("正向缺陷 (+L/300)")
                                                  : QStringLiteral("负向缺陷 (-L/300)");
                    const bool ok = std::isfinite(run.criticalFactor)
                                    && run.criticalFactor >= config.requiredStabilityFactor;
                    nlRows.push_back({
                        signLabel,
                        fmtNum(run.imperfectionAmplitude * 1000.0, 1),
                        std::isfinite(run.criticalFactor)
                            ? (run.reachedMaxFactor ? QStringLiteral("> %1").arg(fmtNum(run.criticalFactor, 3))
                                                    : fmtNum(run.criticalFactor, 3))
                            : QStringLiteral("—"),
                        fmtNum(config.requiredStabilityFactor, 2),
                        ok ? QStringLiteral("满足") : QStringLiteral("不满足")
                    });

                    ReportChartRenderer::LineSeries s;
                    s.name = signLabel;
                    s.color = palette[ri % palette.size()];
                    s.showMarkers = true;
                    s.points.push_back(QPointF(0.0, 0.0));
                    for (const auto& pt : run.path) {
                        if (pt.accepted) {
                            s.points.push_back(QPointF(pt.maxDisplacement * 1000.0, pt.loadFactor));
                        }
                    }
                    if (s.points.size() >= 2) {
                        curves.push_back(s);
                    }
                }

                doc.addTable(QStringLiteral("%1 几何非线性全过程稳定系数验算表").arg(task->name),
                             {{QStringLiteral("缺陷工况"), 26, Align::Left},
                              {QStringLiteral("缺陷幅值(mm)"), 18, Align::Right},
                              {QStringLiteral("非线性稳定系数 K"), 20, Align::Right},
                              {QStringLiteral("规范限值 [K]"), 18, Align::Right},
                              {QStringLiteral("验算结论"), 18, Align::Center, true}},
                             nlRows);

                if (!curves.isEmpty()) {
                    const QImage stabChart = ReportChartRenderer::renderLineChart(
                        QStringLiteral("%1 弹性全过程荷载-位移稳定曲线").arg(task->name),
                        QStringLiteral("结构最大节点位移 (mm)"),
                        QStringLiteral("荷载系数 K"),
                        curves,
                        {{config.requiredStabilityFactor,
                          QStringLiteral("JGJ 7 规范限值 K = %1").arg(fmtNum(config.requiredStabilityFactor, 1)),
                          QColor(176, 42, 55)}});
                    doc.addImage(ReportChartRenderer::encodePng(stabChart), stabChart.width(), stabChart.height(),
                                 13.8, QStringLiteral("%1 非线性稳定全过程荷载-位移曲线").arg(task->name));
                }
            }

            // 一阶屈曲模态 3D 图
            if (config.include3DFigures && capture3D && !sr.bucklingModeNodeTables.empty()) {
                gt::model::GuiModel buckModel;
                if (gt::mainwindow_post::buildStabilityPreviewModel(model, sr.bucklingModeNodeTables.front(), &buckModel)) {
                    ViewportCaptureRequest req;
                    req.model = &buckModel;
                    req.referenceModel = &model;
                    req.showReference = true;
                    req.viewPreset = SceneViewportWidget::ViewPreset::Isometric;
                    req.overlayTitle = QStringLiteral("一阶屈曲失稳模态（λ1 = %1）").arg(fmtNum(sr.linearFactor, 3));
                    const QImage img = captureHelper(req);
                    doc.addImage(ReportChartRenderer::encodePng(img), img.width(), img.height(),
                                 14.0, QStringLiteral("%1 一阶线性屈曲模态示意图").arg(task->name));
                }
            }
        }
    }

    // =========================================================================
    // 可选模块：动力时程分析
    // =========================================================================
    if (config.includeDynamicAnalysis && !dynamicTasks.isEmpty()) {
        if (!reportStep(78, QStringLiteral("正在生成动力时程分析章节..."))) {
            if (errorMessage) *errorMessage = QStringLiteral("已取消生成计算书。");
            return false;
        }
        doc.addHeading1(QStringLiteral("动力时程分析"), !firstChapter);
        firstChapter = false;

        doc.addParagraph(
            QStringLiteral("采用隐式非线性动力时间积分算法（Newmark-β / HHT-α）对结构开展动力时程响应分析，"
                           "考察地震激励、断索动力冲击或主动驱动条件下的位移包络与系统能量演变规律。"));

        for (const auto* task : dynamicTasks) {
            const auto& dr = task->dynamicResult;
            doc.addHeading2(QStringLiteral("动力任务：%1").arg(task->name));

            double peakDispMm = 0.0;
            double peakDispTime = 0.0;
            double peakKe = 0.0;
            ReportChartRenderer::LineSeries dispSeries;
            dispSeries.name = QStringLiteral("结构最大节点位移");
            dispSeries.color = QColor(27, 54, 93);

            ReportChartRenderer::LineSeries keSeries;
            keSeries.name = QStringLiteral("系统总动能");
            keSeries.color = QColor(14, 116, 144);

            // 求解向量含绝对坐标及刚体转动参数。按已保存的子节点坐标减起步坐标，
            // 与界面包络和 AI 读取一致；工程重开后这些帧仍然可用。
            const auto& frames = task->staticResult.steps;
            const auto& reference = task->staticResult.referenceModel;
            const bool complete = task->runtimeStatus == "completed"
                && (dr.totalSteps == 0 || (dr.completed && dr.completedSteps == dr.totalSteps));
            if (!complete) {
                doc.addParagraph(QStringLiteral("本次动力计算未完成，以下仅为已保存区间的部分结果，不能作为全程峰值。"));
            }
            const int stride = std::max(1, static_cast<int>(frames.size()) / 400);
            bool hasDisplacement = false;
            for (std::size_t i = 0; i < frames.size(); ++i) {
                const auto& frame = frames[i];
                if (reference.generalizedNodes().empty() || frame.formFindingResult.solvedSubnodeCoords.empty())
                    continue;
                const double dMm = 1000.0 * gt::mainwindow_post::maxDisplacementForResultFrame(
                    frame.formFindingResult, &reference);
                if (!hasDisplacement || dMm > peakDispMm) {
                    peakDispMm = dMm;
                    peakDispTime = frame.loadFactor;
                }
                hasDisplacement = true;
                if (i % stride == 0 || i + 1 == frames.size())
                    dispSeries.points.push_back(QPointF(frame.loadFactor, dMm));
            }
            const int energyStride = std::max(1, static_cast<int>(dr.steps.size()) / 400);
            for (std::size_t i = 0; i < dr.steps.size(); ++i) {
                const auto& step = dr.steps[i];
                peakKe = std::max(peakKe, step.kineticEnergy);
                if (i % energyStride == 0 || i + 1 == dr.steps.size())
                    keSeries.points.push_back(QPointF(step.time, step.kineticEnergy / 1000.0));
            }
            const bool hasStepHistory = !dr.steps.empty();
            QVector<QStringList> dynRows = {
                {QStringLiteral("分析类型"), localizeDynamicAnalysisType(task->dynamicOptions.analysisType),
                 QStringLiteral("时间积分格式"), localizeIntegrator(dr.integratorUsed)},
                {QStringLiteral("设定总时长"), QStringLiteral("%1 s").arg(fmtNum(task->dynamicOptions.totalTime, 3)),
                 QStringLiteral("时间步长"), dr.timeStepUsed > 0.0
                                                ? QStringLiteral("%1 ms").arg(fmtNum(dr.timeStepUsed * 1000.0, 3))
                                                : QStringLiteral("%1 ms").arg(fmtNum(task->dynamicOptions.timeStep * 1000.0, 3))},
                {QStringLiteral("完成步数"), dr.totalSteps > 0
                                                ? QStringLiteral("%1 / %2").arg(dr.completedSteps).arg(dr.totalSteps)
                                                : QStringLiteral("—"),
                 QStringLiteral("触发断索事件"), dr.totalSteps > 0
                     ? QStringLiteral("%1 根").arg(dr.triggeredRuptures.size()) : QStringLiteral("未记录")},
                {QStringLiteral("保存帧峰值合位移"), hasDisplacement
                                                  ? QStringLiteral("%1 mm (t=%2 s)").arg(fmtNum(peakDispMm, 2), fmtNum(peakDispTime, 3))
                                                  : QStringLiteral("—"),
                 QStringLiteral("峰值系统动能"), hasStepHistory
                                                    ? QStringLiteral("%1 kJ").arg(fmtNum(peakKe / 1000.0, 2))
                                                    : QStringLiteral("—")}
            };
            if (!frames.empty()) {
                dynRows.push_back({QStringLiteral("已保存帧数"), QString::number(frames.size()),
                                   QStringLiteral("末帧时间"), QString::number(frames.back().loadFactor, 'g', 9) + " s"});
            }
            doc.addTable(QStringLiteral("%1 动力时程核心参数与峰值响应表").arg(task->name),
                         {{QStringLiteral("参数项"), 20, Align::Left},
                          {QStringLiteral("数值"), 30, Align::Center},
                          {QStringLiteral("参数项"), 20, Align::Left},
                          {QStringLiteral("数值"), 30, Align::Center}},
                         dynRows);

            if (dispSeries.points.size() >= 2) {
                const QImage dImg = ReportChartRenderer::renderLineChart(
                    QStringLiteral("%1 最大节点位移时程曲线").arg(task->name),
                    QStringLiteral("时间 t (s)"),
                    QStringLiteral("最大节点位移 (mm)"),
                    {dispSeries},
                    {},
                    1440,
                    700);
                doc.addImage(ReportChartRenderer::encodePng(dImg), dImg.width(), dImg.height(),
                             14.2, QStringLiteral("%1 最大位移时程曲线").arg(task->name));
            }
            if (keSeries.points.size() >= 2) {
                const QImage kImg = ReportChartRenderer::renderLineChart(
                    QStringLiteral("%1 系统动能时程曲线").arg(task->name),
                    QStringLiteral("时间 t (s)"),
                    QStringLiteral("系统动能 (kJ)"),
                    {keSeries},
                    {},
                    1440,
                    700);
                doc.addImage(ReportChartRenderer::encodePng(kImg), kImg.width(), kImg.height(),
                             14.2, QStringLiteral("%1 系统动能时程曲线").arg(task->name));
            } else {
                doc.addParagraph(QStringLiteral("注：当前任务缺少完整动能记录，无法绘制动能曲线。"));
            }
        }
    }

    // =========================================================================
    // 可选模块：施工过程模拟
    // =========================================================================
    if (config.includeConstructionSimulation && !input.constructionSimulationState.isEmpty()) {
        gt::construction::ConstructionSimulationState csState;
        if (gt::construction::ConstructionSimulationStorage::decode(input.constructionSimulationState, csState)
            && !csState.result.frames.empty()) {
            if (!reportStep(83, QStringLiteral("正在生成施工过程模拟章节..."))) {
                if (errorMessage) *errorMessage = QStringLiteral("已取消生成计算书。");
                return false;
            }
            doc.addHeading1(QStringLiteral("施工过程模拟分析"), !firstChapter);
            firstChapter = false;

            doc.addParagraph(
                QStringLiteral("为真实反映结构在张拉成形、分步吊装及荷载逐步施加过程中的内力重分布与位形演变，"
                               "基于施工全过程时变非线性仿真，汇总各施工阶段的关键位移与内力响应。"));

            QVector<QStringList> stageRows;
            ReportChartRenderer::LineSeries stageForceSeries;
            stageForceSeries.name = QStringLiteral("阶段最大轴力 (kN)");
            stageForceSeries.color = QColor(27, 54, 93);
            stageForceSeries.showMarkers = true;

            int stepIdx = 0;
            for (const auto& frame : csState.result.frames) {
                // 每阶段只取最终子步写入汇总表，避免冗长
                if (frame.substepIndex + 1 < frame.substepCount) continue;
                ++stepIdx;
                const double maxFkN = gt::mainwindow_post::maxAbsElementForceForResult(frame.result) / 1000.0;
                stageRows.push_back({
                    QString::number(stepIdx),
                    frame.stageName.isEmpty() ? QStringLiteral("阶段 %1").arg(stepIdx) : frame.stageName,
                    QString::number(frame.substepCount),
                    fmtSci(frame.residualNorm, 2),
                    fmtNum(maxFkN, 2)
                });
                stageForceSeries.points.push_back(QPointF(static_cast<double>(stepIdx), maxFkN));
            }

            if (!stageRows.isEmpty()) {
                doc.addTable(QStringLiteral("施工过程各阶段计算结果汇总表"),
                             {{QStringLiteral("阶段"), 10, Align::Center},
                              {QStringLiteral("施工阶段名称"), 38, Align::Left},
                              {QStringLiteral("子步数"), 12, Align::Center},
                              {QStringLiteral("收敛残差"), 20, Align::Right},
                              {QStringLiteral("最大轴力(kN)"), 20, Align::Right}},
                             stageRows);
            }
            if (stageForceSeries.points.size() >= 2) {
                const QImage csChart = ReportChartRenderer::renderLineChart(
                    QStringLiteral("施工全过程构件最大轴力演变曲线"),
                    QStringLiteral("施工阶段序号"),
                    QStringLiteral("最大轴力幅值 (kN)"),
                    {stageForceSeries});
                doc.addImage(ReportChartRenderer::encodePng(csChart), csChart.width(), csChart.height(),
                             13.6, QStringLiteral("施工阶段最大轴力包络演变曲线"));
            }
        }
    }

    // =========================================================================
    // 可选模块：构件规范验算（GB 50017-2017 / JGJ 7-2010 / JGJ 257-2012）
    // =========================================================================
    if (config.includeDesignCodeCheck) {
        if (!reportStep(88, QStringLiteral("正在进行构件规范验算（GB 50017 / JGJ 7 / JGJ 257）..."))) {
            if (errorMessage) *errorMessage = QStringLiteral("已取消生成计算书。");
            return false;
        }
        doc.addHeading1(QStringLiteral("构件规范承载力与稳定验算"), !firstChapter);
        firstChapter = false;
        findings.hasCodeCheck = true;

        doc.addHeading2(QStringLiteral("规范验算公式与方法"));
        doc.addParagraph(
            QStringLiteral("钢杆件及梁单元依据《钢结构设计标准》GB 50017-2017 及《空间网格结构技术规程》JGJ 7-2010 "
                           "逐构件校核截面强度、轴心受压/压弯整体稳定、长细比及圆管径厚比；"
                           "拉索依据《索结构技术规程》JGJ 257-2012 按破断力与抗力分项系数进行承载力验算。主要控制公式如下："));
        // 采用 Word 原生公式编辑器（OMML <m:oMath>）格式输出，带真分式与规范上下标
        doc.addOmmlFormulaLine(
            QStringLiteral("截面强度："),
            DocxBuilder::ommlFrac(DocxBuilder::ommlVar(QStringLiteral("N")),
                                  DocxBuilder::ommlVar(QStringLiteral("A")))
                + DocxBuilder::ommlText(QStringLiteral(" + "))
                + DocxBuilder::ommlFrac(DocxBuilder::ommlVar(QStringLiteral("M")),
                                        DocxBuilder::ommlSub(DocxBuilder::ommlVar(QStringLiteral("γ")),
                                                             DocxBuilder::ommlVar(QStringLiteral("m")))
                                            + DocxBuilder::ommlVar(QStringLiteral("W")))
                + DocxBuilder::ommlText(QStringLiteral(" ≤ "))
                + DocxBuilder::ommlVar(QStringLiteral("f")),
            QStringLiteral("(1)"));

        doc.addOmmlFormulaLine(
            QStringLiteral("受压稳定："),
            DocxBuilder::ommlFrac(DocxBuilder::ommlVar(QStringLiteral("N")),
                                  DocxBuilder::ommlVar(QStringLiteral("φ"))
                                      + DocxBuilder::ommlVar(QStringLiteral("A"))
                                      + DocxBuilder::ommlVar(QStringLiteral("f")))
                + DocxBuilder::ommlText(QStringLiteral(" ≤ 1.0,    "))
                + DocxBuilder::ommlVar(QStringLiteral("λ"))
                + DocxBuilder::ommlText(QStringLiteral(" = "))
                + DocxBuilder::ommlFrac(DocxBuilder::ommlVar(QStringLiteral("μ"))
                                            + DocxBuilder::ommlVar(QStringLiteral("l")),
                                        DocxBuilder::ommlVar(QStringLiteral("i")))
                + DocxBuilder::ommlText(QStringLiteral(" ≤ "))
                + DocxBuilder::ommlDelim(DocxBuilder::ommlVar(QStringLiteral("λ")),
                                         QStringLiteral("["),
                                         QStringLiteral("]")),
            QStringLiteral("(2)"));

        doc.addOmmlFormulaLine(
            QStringLiteral("拉索承载力："),
            DocxBuilder::ommlVar(QStringLiteral("N"))
                + DocxBuilder::ommlText(QStringLiteral(" ≤ "))
                + DocxBuilder::ommlFrac(DocxBuilder::ommlSub(DocxBuilder::ommlVar(QStringLiteral("F")),
                                                             DocxBuilder::ommlText(QStringLiteral("brk"))),
                                        DocxBuilder::ommlSub(DocxBuilder::ommlVar(QStringLiteral("γ")),
                                                             DocxBuilder::ommlVar(QStringLiteral("R"))))
                + DocxBuilder::ommlText(QStringLiteral(" = "))
                + DocxBuilder::ommlFrac(DocxBuilder::ommlVar(QStringLiteral("A"))
                                            + DocxBuilder::ommlSub(DocxBuilder::ommlVar(QStringLiteral("f")),
                                                                   DocxBuilder::ommlText(QStringLiteral("tk"))),
                                        DocxBuilder::ommlSub(DocxBuilder::ommlVar(QStringLiteral("γ")),
                                                             DocxBuilder::ommlVar(QStringLiteral("R")))),
            QStringLiteral("(3)"));

        // 汇总静力包络内力（若无静力结果则优先采用找形平衡态内力，再回退模型初始力值）
        struct MemberEnv {
            double maxTension = 0.0;
            double maxCompression = 0.0;
            double maxMoment = 0.0;
        };
        std::unordered_map<int, MemberEnv> lineEnv;
        std::unordered_map<int, MemberEnv> beamEnv;
        QString forceSourceDesc;

        auto accumulateLineEnv = [&](const gt::model::GuiModel& sceneModel,
                                     const gt::analysis::FormFindingResult& res) {
            for (std::size_t idx = 0; idx < sceneModel.elements().size(); ++idx) {
                const auto& el = sceneModel.elements()[idx];
                if (!gt::model::isLineElement(el)) continue;
                auto& e = lineEnv[el.id];
                const auto segIt = res.elementSegmentForces.find(el.id);
                if (segIt != res.elementSegmentForces.end() && !segIt->second.empty()) {
                    for (double f : segIt->second) {
                        if (f >= 0.0) e.maxTension = std::max(e.maxTension, f);
                        else e.maxCompression = std::max(e.maxCompression, -f);
                    }
                    continue;
                }
                const double f = gt::mainwindow_post::elementForceForPreview(el, sceneModel, res, idx);
                if (f >= 0.0) e.maxTension = std::max(e.maxTension, f);
                else e.maxCompression = std::max(e.maxCompression, -f);
            }
        };

        if (!staticTasks.isEmpty()) {
            forceSourceDesc = QStringLiteral("全部 %1 个静力分析工况包络内力").arg(staticTasks.size());
            for (const auto* task : staticTasks) {
                const gt::model::GuiModel& envModel =
                    task->resultModel.generalizedNodes().empty() ? model : task->resultModel;
                accumulateLineEnv(envModel, task->result);
                for (const auto& beam : model.beamElements()) {
                    if (!beam.enabled) continue;
                    double f = 0.0;
                    if (gt::mainwindow_post::tryResultBeamForceById(task->result, &envModel, beam.id, &f)) {
                        auto& e = beamEnv[beam.id];
                        if (f >= 0.0) e.maxTension = std::max(e.maxTension, f);
                        else e.maxCompression = std::max(e.maxCompression, -f);
                    }
                    double sMy = 0.0, eMy = 0.0, sMz = 0.0, eMz = 0.0;
                    if (gt::mainwindow_post::tryBeamEndMomentsById(task->result, beam.id, &sMy, &eMy, &sMz, &eMz)) {
                        const double mStart = std::sqrt(sMy * sMy + sMz * sMz);
                        const double mEnd = std::sqrt(eMy * eMy + eMz * eMz);
                        beamEnv[beam.id].maxMoment = std::max(beamEnv[beam.id].maxMoment, std::max(mStart, mEnd));
                    }
                }
            }
        } else if (lastEquilibriumResult != nullptr) {
            forceSourceDesc = QStringLiteral("找形平衡态（%1）初始预应力内力").arg(
                lastEquilibriumName.isEmpty() ? QStringLiteral("Equilibrium") : lastEquilibriumName);
            accumulateLineEnv(model, *lastEquilibriumResult);
            for (const auto& beam : model.beamElements()) {
                if (!beam.enabled) continue;
                double f = 0.0;
                if (gt::mainwindow_post::tryResultBeamForceById(*lastEquilibriumResult, &model, beam.id, &f)) {
                    auto& e = beamEnv[beam.id];
                    if (f >= 0.0) e.maxTension = std::max(e.maxTension, f);
                    else e.maxCompression = std::max(e.maxCompression, -f);
                }
                double sMy = 0.0, eMy = 0.0, sMz = 0.0, eMz = 0.0;
                if (gt::mainwindow_post::tryBeamEndMomentsById(*lastEquilibriumResult, beam.id, &sMy, &eMy, &sMz, &eMz)) {
                    const double mStart = std::sqrt(sMy * sMy + sMz * sMz);
                    const double mEnd = std::sqrt(eMy * eMy + eMz * eMz);
                    beamEnv[beam.id].maxMoment = std::max(beamEnv[beam.id].maxMoment, std::max(mStart, mEnd));
                }
            }
        } else {
            forceSourceDesc = QStringLiteral("结构模型当前初始内力");
            for (const auto& el : model.elements()) {
                if (!gt::model::isLineElement(el)) continue;
                auto& e = lineEnv[el.id];
                if (el.forceValue >= 0.0) e.maxTension = el.forceValue;
                else e.maxCompression = -el.forceValue;
            }
        }

        doc.addRichParagraph(QStringLiteral("内力取值依据："),
                             QStringLiteral("本节构件验算采用%1作为控制内力。").arg(forceSourceDesc));

        struct CheckedRow {
            int id = 0;
            bool isBeam = false;
            bool isCable = false;
            QString typeLabel;
            QString sectionLabel;
            double axialForceKn = 0.0;
            double momentKnm = 0.0;
            double slenderness = 0.0;
            double phi = 1.0;
            double utilization = 0.0;
            QString governing;
        };

        QVector<CheckedRow> allChecked;
        SceneViewportWidget::ElementScalarStyle utilScalar;
        utilScalar.enabled = true;
        utilScalar.unsignedValues = true;
        utilScalar.label = QStringLiteral("规范利用率");

        int cableChecked = 0, cableFailed = 0;
        int strutChecked = 0, strutFailed = 0;
        int beamChecked = 0, beamFailed = 0;
        double maxStrutUtil = 0.0, maxBeamUtil = 0.0;

        // 6 档直方图统计
        std::array<int, 6> histCounts = {0, 0, 0, 0, 0, 0};
        auto recordHist = [&](double u) {
            if (u < 0.2) ++histCounts[0];
            else if (u < 0.4) ++histCounts[1];
            else if (u < 0.6) ++histCounts[2];
            else if (u < 0.8) ++histCounts[3];
            else if (u <= 1.0) ++histCounts[4];
            else ++histCounts[5];
        };

        for (const auto& el : model.elements()) {
            if (!gt::model::isLineElement(el)) continue;
            const double A = effectiveElementArea(el);
            if (!(A > 0.0)) continue;
            const auto env = lineEnv[el.id];
            const bool isCable = gt::model::isCableRole(el.role);

            CheckedRow row;
            row.id = el.id;
            row.isCable = isCable;
            row.typeLabel = isCable ? QStringLiteral("拉索") : QStringLiteral("杆件");
            row.sectionLabel = el.sectionName.trimmed().isEmpty()
                                   ? QStringLiteral("A=%1cm²").arg(fmtNum(A * 1.0e4, 1))
                                   : el.sectionName.trimmed();
            row.axialForceKn = (env.maxTension >= env.maxCompression ? env.maxTension : -env.maxCompression) / 1000.0;

            if (isCable) {
                const double allowableN = A * (config.cableBreakingStrengthMpa * 1.0e6) / std::max(1.0, config.cableSafetyFactor);
                row.utilization = allowableN > 0.0 ? (env.maxTension / allowableN) : 0.0;
                row.governing = QStringLiteral("cable_tension");
                ++cableChecked;
                findings.maxCableUtil = std::max(findings.maxCableUtil, row.utilization);
                if (row.utilization > 1.0) ++cableFailed;
            } else {
                gt::analysis::DesignMemberCheck chk;
                chk.axialTension = env.maxTension;
                chk.axialCompression = env.maxCompression;
                chk.area = A;
                chk.length = elementLengthMeters(model, el);
                chk.elasticModulus = el.elasticModulus > 0.0 ? el.elasticModulus : 2.06e11;
                chk.designStrength = 305.0e6;
                extractSectionDims(el.sectionParameters, &chk.outerDiameter, &chk.wallThickness);
                if (chk.outerDiameter > 0.0 && chk.wallThickness > 0.0 && chk.outerDiameter > 2.0 * chk.wallThickness) {
                    const double dIn = chk.outerDiameter - 2.0 * chk.wallThickness;
                    chk.gyrationRadius = 0.25 * std::sqrt(chk.outerDiameter * chk.outerDiameter + dIn * dIn);
                }
                const auto detail = gt::analysis::evaluateDesignMember(config.designCode, chk);
                row.utilization = detail.utilization;
                row.slenderness = detail.slenderness;
                row.phi = detail.phi;
                row.governing = detail.governing;
                ++strutChecked;
                maxStrutUtil = std::max(maxStrutUtil, row.utilization);
                findings.maxSteelUtil = std::max(findings.maxSteelUtil, row.utilization);
                if (row.utilization > 1.0) ++strutFailed;
            }

            utilScalar.valuesByElementId[el.id] = row.utilization;
            utilScalar.displayMaxValue = std::max(utilScalar.displayMaxValue, row.utilization);
            utilScalar.maxAbsValue = std::max(utilScalar.maxAbsValue, row.utilization);
            recordHist(row.utilization);
            allChecked.push_back(row);
        }

        for (const auto& beam : model.beamElements()) {
            if (!beam.enabled || !(beam.area > 0.0)) continue;
            const auto env = beamEnv[beam.id];
            gt::analysis::DesignMemberCheck chk;
            chk.axialTension = env.maxTension;
            chk.axialCompression = env.maxCompression;
            chk.bendingMoment = env.maxMoment;
            chk.area = beam.area;
            chk.length = beamLengthMeters(model, beam);
            chk.elasticModulus = beam.elasticModulus > 0.0 ? beam.elasticModulus : 2.06e11;
            chk.designStrength = 305.0e6;
            const double minI = std::min(beam.inertiaY, beam.inertiaZ);
            if (minI > 0.0 && beam.area > 0.0) {
                chk.gyrationRadius = std::sqrt(minI / beam.area);
            }
            extractSectionDims(beam.sectionParameters, &chk.outerDiameter, &chk.wallThickness);
            if (chk.outerDiameter > 0.0 && minI > 0.0) {
                chk.sectionModulus = minI / (0.5 * chk.outerDiameter);
            } else if (minI > 0.0 && chk.gyrationRadius > 0.0) {
                chk.sectionModulus = minI / (1.414 * chk.gyrationRadius);
            }

            const auto detail = gt::analysis::evaluateDesignMember(config.designCode, chk);
            CheckedRow row;
            row.id = beam.id;
            row.isBeam = true;
            row.typeLabel = QStringLiteral("梁单元");
            row.sectionLabel = beam.sectionName.trimmed().isEmpty()
                                   ? QStringLiteral("A=%1cm²").arg(fmtNum(beam.area * 1.0e4, 1))
                                   : beam.sectionName.trimmed();
            row.axialForceKn = (env.maxTension >= env.maxCompression ? env.maxTension : -env.maxCompression) / 1000.0;
            row.momentKnm = env.maxMoment / 1000.0;
            row.slenderness = detail.slenderness;
            row.phi = detail.phi;
            row.utilization = detail.utilization;
            row.governing = detail.governing;

            ++beamChecked;
            maxBeamUtil = std::max(maxBeamUtil, row.utilization);
            findings.maxSteelUtil = std::max(findings.maxSteelUtil, row.utilization);
            if (row.utilization > 1.0) ++beamFailed;
            utilScalar.valuesByElementId[-beam.id] = row.utilization;
            utilScalar.displayMaxValue = std::max(utilScalar.displayMaxValue, row.utilization);
            utilScalar.maxAbsValue = std::max(utilScalar.maxAbsValue, row.utilization);
            recordHist(row.utilization);
            allChecked.push_back(row);
        }

        findings.totalCheckedMembers = cableChecked + strutChecked + beamChecked;
        findings.failedMembers = cableFailed + strutFailed + beamFailed;
        findings.codeCheckOk = (findings.failedMembers == 0);

        doc.addHeading2(QStringLiteral("规范验算统计汇总"));
        QVector<QStringList> checkSummaryRows;
        if (cableChecked > 0) {
            checkSummaryRows.push_back({
                QStringLiteral("拉索单元 (JGJ 257)"),
                QString::number(cableChecked),
                fmtNum(findings.maxCableUtil, 3),
                QString::number(cableFailed),
                cableFailed == 0 ? QStringLiteral("满足") : QStringLiteral("不满足")
            });
        }
        if (strutChecked > 0) {
            checkSummaryRows.push_back({
                QStringLiteral("空间杆件 (GB 50017 / JGJ 7)"),
                QString::number(strutChecked),
                fmtNum(maxStrutUtil, 3),
                QString::number(strutFailed),
                strutFailed == 0 ? QStringLiteral("满足") : QStringLiteral("不满足")
            });
        }
        if (beamChecked > 0) {
            checkSummaryRows.push_back({
                QStringLiteral("空间梁单元 (GB 50017)"),
                QString::number(beamChecked),
                fmtNum(maxBeamUtil, 3),
                QString::number(beamFailed),
                beamFailed == 0 ? QStringLiteral("满足") : QStringLiteral("不满足")
            });
        }
        doc.addTable(QStringLiteral("各类构件规范验算汇总表"),
                     {{QStringLiteral("构件类别"), 32, Align::Left},
                      {QStringLiteral("校核数量(根)"), 16, Align::Center},
                      {QStringLiteral("最大利用率"), 18, Align::Right},
                      {QStringLiteral("超限数量(根)"), 16, Align::Center},
                      {QStringLiteral("验算判定"), 18, Align::Center, true}},
                     checkSummaryRows);

        // 利用率分布直方图
        if (!allChecked.isEmpty()) {
            const QVector<ReportChartRenderer::BarItem> histBars = {
                {QStringLiteral("0.0~0.2"), static_cast<double>(histCounts[0]), QColor(59, 130, 246)},
                {QStringLiteral("0.2~0.4"), static_cast<double>(histCounts[1]), QColor(37, 99, 235)},
                {QStringLiteral("0.4~0.6"), static_cast<double>(histCounts[2]), QColor(29, 78, 216)},
                {QStringLiteral("0.6~0.8"), static_cast<double>(histCounts[3]), QColor(14, 116, 144)},
                {QStringLiteral("0.8~1.0"), static_cast<double>(histCounts[4]), QColor(217, 119, 6)},
                {QStringLiteral("> 1.0 (超限)"), static_cast<double>(histCounts[5]), QColor(176, 42, 55)}
            };
            const QImage histImg = ReportChartRenderer::renderBarChart(
                QStringLiteral("全结构构件规范利用率分布直方图"),
                QStringLiteral("规范利用率区间"),
                QStringLiteral("构件数量 (根)"),
                histBars);
            doc.addImage(ReportChartRenderer::encodePng(histImg), histImg.width(), histImg.height(),
                         13.6, QStringLiteral("构件规范利用率分布统计直方图"));

            // 3D 规范利用率云图
            if (config.include3DFigures && capture3D && !utilScalar.valuesByElementId.empty()) {
                if (utilScalar.maxAbsValue <= 1.0e-6) {
                    utilScalar.maxAbsValue = 1.0;
                    utilScalar.displayMaxValue = 1.0;
                }
                ViewportCaptureRequest uReq;
                uReq.model = &model;
                uReq.viewPreset = SceneViewportWidget::ViewPreset::Isometric;
                uReq.elementScalar = utilScalar;
                uReq.overlayTitle = QStringLiteral("构件规范利用率分布云图（限值 1.00）");
                const QImage uImg = captureHelper(uReq);
                doc.addImage(ReportChartRenderer::encodePng(uImg), uImg.width(), uImg.height(),
                             14.2, QStringLiteral("全结构构件规范利用率三维云图"));
            }

            // 最不利前 N 根构件明细表
            std::sort(allChecked.begin(), allChecked.end(), [](const CheckedRow& a, const CheckedRow& b) {
                return a.utilization > b.utilization;
            });
            const int showN = std::min<int>(allChecked.size(), std::max(5, config.topMemberTableLimit));
            doc.addHeading2(QStringLiteral("最不利控制构件验算明细（前 %1 根）").arg(showN));
            QVector<QStringList> detailRows;
            for (int i = 0; i < showN; ++i) {
                const auto& r = allChecked[i];
                detailRows.push_back({
                    QStringLiteral("%1#%2").arg(r.isBeam ? QStringLiteral("B") : QStringLiteral("E")).arg(r.id),
                    r.typeLabel,
                    r.sectionLabel,
                    fmtNum(r.axialForceKn, 1),
                    r.isBeam ? fmtNum(r.momentKnm, 1) : QStringLiteral("—"),
                    r.isCable ? QStringLiteral("—") : fmtNum(r.slenderness, 1),
                    r.isCable ? QStringLiteral("—") : fmtNum(r.phi, 3),
                    fmtNum(r.utilization, 3),
                    governingTextZh(r.governing),
                    r.utilization <= 1.0 ? QStringLiteral("满足") : QStringLiteral("超限")
                });
            }
            doc.addTable(QStringLiteral("最不利控制构件规范验算明细表"),
                         {{QStringLiteral("编号"), 8, Align::Center},
                          {QStringLiteral("类型"), 7, Align::Center},
                          {QStringLiteral("截面规格"), 17, Align::Left},
                          {QStringLiteral("轴力(kN)"), 10, Align::Right},
                          {QStringLiteral("弯矩(kN·m)"), 12, Align::Right},
                          {QStringLiteral("长细比 λ"), 10, Align::Right},
                          {QStringLiteral("稳定 φ"), 8, Align::Right},
                          {QStringLiteral("利用率"), 9, Align::Right},
                          {QStringLiteral("控制项"), 12, Align::Center},
                          {QStringLiteral("判定"), 7, Align::Center, true}},
                         detailRows);
        }
    }

    // =========================================================================
    // 末章：计算结论与建议
    // =========================================================================
    if (config.includeConclusion) {
        if (!reportStep(95, QStringLiteral("正在汇总计算结论并封装 .docx 文件..."))) {
            if (errorMessage) *errorMessage = QStringLiteral("已取消生成计算书。");
            return false;
        }
        doc.addHeading1(QStringLiteral("计算结论与建议"), !firstChapter);

        QVector<QStringList> finalRows;
        if (findings.hasStatic) {
            finalRows.push_back({
                QStringLiteral("静力变形与挠度控制"),
                QStringLiteral("最大合位移 %1 mm（挠跨比 %2）")
                    .arg(fmtNum(findings.maxStaticDispMm, 2),
                         std::isfinite(findings.maxDeflectionRatioDenom)
                             ? QStringLiteral("L/%1").arg(fmtNum(findings.maxDeflectionRatioDenom, 0))
                             : QStringLiteral("—")),
                QStringLiteral("≤ L/%1").arg(fmtNum(config.deflectionSpanDivisor, 0)),
                findings.deflectionOk ? QStringLiteral("满足") : QStringLiteral("超限")
            });
        }
        if (findings.hasModal) {
            finalRows.push_back({
                QStringLiteral("结构动力自振特性"),
                QStringLiteral("一阶自振频率 f_{1} = %1 Hz（T_{1} = %2 s）")
                    .arg(fmtNum(findings.firstFreqHz, 3), fmtNum(findings.firstPeriodSec, 3)),
                QStringLiteral("刚度分布合理"),
                QStringLiteral("满足")
            });
        }
        if (findings.hasStability) {
            finalRows.push_back({
                QStringLiteral("整体弹性全过程稳定"),
                QStringLiteral("线性 λ_{1} = %1，非线性 K = %2")
                    .arg(fmtNum(findings.minLinearBuckling, 2), fmtNum(findings.minNonlinearBuckling, 2)),
                QStringLiteral("K ≥ %1").arg(fmtNum(config.requiredStabilityFactor, 2)),
                findings.stabilityOk ? QStringLiteral("满足") : QStringLiteral("不满足")
            });
        }
        if (findings.hasCodeCheck) {
            finalRows.push_back({
                QStringLiteral("构件规范承载力与稳定"),
                QStringLiteral("共校核 %1 根，钢构件最大利用率 %2，拉索最大利用率 %3，超限 %4 根")
                    .arg(findings.totalCheckedMembers)
                    .arg(fmtNum(findings.maxSteelUtil, 3))
                    .arg(fmtNum(findings.maxCableUtil, 3))
                    .arg(findings.failedMembers),
                QStringLiteral("利用率 ≤ 1.00"),
                findings.codeCheckOk ? QStringLiteral("满足") : QStringLiteral("不满足")
            });
        }

        if (!finalRows.isEmpty()) {
            doc.addTable(QStringLiteral("结构计算主要控制指标总评表"),
                         {{QStringLiteral("验算项目"), 24, Align::Left},
                          {QStringLiteral("计算结果"), 42, Align::Left},
                          {QStringLiteral("规范限值"), 18, Align::Center},
                          {QStringLiteral("总评判定"), 16, Align::Center, true}},
                         finalRows);
        }

        const bool allPass = findings.deflectionOk && findings.stabilityOk && findings.codeCheckOk;
        QStringList conclusionLines;
        if (allPass) {
            conclusionLines
                << QStringLiteral("经 CGCS 非线性有限元整体分析与规范校核，本工程在所选荷载工况下的变形、稳定及构件承载力均满足现行国家与行业规范要求。");
            doc.addCalloutBox(QStringLiteral("总体评价结论：满足设计规范要求"),
                              conclusionLines,
                              QStringLiteral("157347"),
                              QStringLiteral("EDF7F1"));
        } else {
            if (!findings.deflectionOk) {
                conclusionLines << QStringLiteral("▪  部分静力工况挠跨比超过 L/%1 限值，建议适当增大主受力构件截面刚度或调整预应力水平。")
                                       .arg(fmtNum(config.deflectionSpanDivisor, 0));
            }
            if (!findings.stabilityOk) {
                conclusionLines << QStringLiteral("▪  非线性整体稳定系数低于 JGJ 7 限值 %1，建议加强受压环/网格面外刚度或增设支撑。")
                                       .arg(fmtNum(config.requiredStabilityFactor, 2));
            }
            if (!findings.codeCheckOk) {
                conclusionLines << QStringLiteral("▪  共检出 %1 根构件规范利用率超过 1.00，请参见构件验算明细表进行截面优化加强。")
                                       .arg(findings.failedMembers);
            }
            doc.addCalloutBox(QStringLiteral("总体评价结论：存在局部指标超限，建议优化调整后复核"),
                              conclusionLines,
                              QStringLiteral("B02A37"),
                              QStringLiteral("FDF2F2"));
        }
    }

    if (!reportStep(98, QStringLiteral("正在写入 Word (.docx) 文件..."))) {
        if (errorMessage) *errorMessage = QStringLiteral("已取消生成计算书。");
        return false;
    }

    const bool ok = doc.saveToFile(outputDocxPath, errorMessage);
    if (ok) {
        reportStep(100, QStringLiteral("Word 计算书生成完成。"));
    }
    return ok;
}

} // namespace gt::exporting
