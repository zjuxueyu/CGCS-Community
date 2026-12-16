#pragma once

#include <QJsonObject>
#include <QString>
#include <functional>
#include <vector>

#include "analysis/FormFindingTypes.h"
#include "model/GuiModel.h"

namespace gt::analysis {

class SectionOptimizationService {
public:
    struct LoadCase {
        struct LoadFactor {
            int loadGroupId = 0;
            double factor = 1.0;
        };

        QString name;
        std::vector<LoadFactor> loadFactors;
    };

    struct MonitorElementStress {
        QString targetKind;
        int targetId = 0;
        QString sectionName;
        double demandForce = 0.0;
        double demandMoment = 0.0;
        double utilization = 0.0;
        bool changed = false;
        int sectionAreaChange = 0;
    };

    struct MonitorIterationStats {
        int iteration = 0;
        int totalCount = 0;
        int changedCount = 0;
        int unchangedCount = 0;
        int beamCount = 0;
        int lineCount = 0;
        int beamChangedCount = 0;
        int lineChangedCount = 0;
        int increasedSectionCount = 0;
        int decreasedSectionCount = 0;
        double maxUtilization = 0.0;
        double meanUtilization = 0.0;
    };

    struct MonitorMassPoint {
        QString label;
        int iteration = 0;
        double massKg = 0.0;
    };

    struct MonitorSnapshot {
        QString phase;
        int iteration = 0;
        QString loadCaseName;
        QString message;
        std::vector<FormFindingIteration> convergenceHistory;
        std::vector<MonitorElementStress> elementStresses;
        MonitorIterationStats stats;
        std::vector<MonitorMassPoint> massPoints;
    };

    using MonitorCallback = std::function<void(const MonitorSnapshot&)>;
    using StopRequestedCallback = std::function<bool()>;

    struct Options {
        std::vector<int> beamElementIds;
        std::vector<int> lineElementIds;
        std::vector<LoadCase> loadCases;
        double conservatism = 1.0;
        double targetUtilization = 0.85;
        double decreaseTargetUtilizationOffset = 0.1;
        int maxIterations = 20;
        bool detectSectionOscillation = true;
        int oscillationDetectionWindow = 6;
        bool alternateIncreaseDecreaseUpdates = false;
        double beamAllowableStress = 160.0e6;
        double lineAllowableStress = 160.0e6;
        double cableSafetyFactor = 2.0;
        // 设计规范校核（见 analysis/DesignCodeCheck.h）："none"=名义应力比（历史行为）；
        // "gb50017"=中国规范（杆/梁 GB 50017 强度、受压稳定、压弯、径厚比与长细比，逐工况校核取最不利；
        // 索 JGJ 257 破断力/抗力分项系数）。预留 "eurocode3"/"aisc360" 等键位。
        QString designCode = QStringLiteral("none");
        double effectiveLengthFactor = 1.0;           // 计算长度系数 μ（杆；梁未单独指定时同此值）
        double beamEffectiveLengthFactor = 0.0;       // 梁的 μ；<=0 时沿用 effectiveLengthFactor（单层网壳面外取 1.6）
        QString stabilityCurve = QStringLiteral("b"); // GB 50017 柱曲线 a/b/c/d
        double steelYieldStrength = 0.0;              // Pa；<=0 按 1.1×允许应力近似
        // 钢材牌号：空=按允许应力；"Q235"/"Q355"/"Q390"/"Q420"/"Q460" 时 f、fy 按 GB 50017 表 4.4.1 随壁厚分档。
        QString steelGrade;
        double compressionSlendernessLimit = 180.0;   // 容许长细比（压），<=0 不校核
        double tensionSlendernessLimit = 300.0;       // 容许长细比（拉），<=0 不校核
        bool checkLocalBuckling = true;               // 圆管径厚比 D/t ≤ 100εk²
        bool includeBeamBending = true;
        bool optimizeBeams = true;
        bool optimizeLineElements = true;
        bool applyFinalSections = true;
        bool enforceSymmetricSections = false;
        double symmetryTolerance = 0.0;
        QString beamLibraryKeyword = QStringLiteral("space_frame");
        QString lineLibraryKind = QStringLiteral("auto");
        QString lineLibraryKeyword = QStringLiteral("cable");
        QJsonObject tubeFilters;
        QJsonObject cableFilters;
        FormFindingOptions solverOptions;
        MonitorCallback monitorCallback;
        StopRequestedCallback stopRequestedCallback;
    };

    struct ApplyAction {
        QString targetKind;
        int targetId = 0;
        QString sectionLibraryKind;
        QString sectionName;
        QJsonObject section;
        double demandForce = 0.0;
        double demandMoment = 0.0;
        double utilization = 0.0;
        bool changed = false;
        int sectionAreaChange = 0;
        bool capacityExceeded = false; // 截面库内无满足目标利用率的截面，已取最强截面
        QString skippedUpdateReason;
    };

    struct Iteration {
        int index = 0;
        bool analysisOk = false;
        QString message;
        std::vector<ApplyAction> actions;
    };

    // 最终截面的构件验算明细（设计报告的一行）。利用率按规范限值 1.0 判定是否通过，
    // 与选配用的目标利用率无关。
    struct MemberDesignCheck {
        QString targetKind;             // "beam" / "line"
        int targetId = 0;
        QString memberType;             // "beam" / "strut" / "cable"
        QString sectionName;
        double length = 0.0;            // 计算用无支撑长度 l（梁已合并共线细分单元）
        double effectiveLengthFactor = 0.0;
        QString governingLoadCase;
        double axialForce = 0.0;        // 控制工况轴力（拉正压负，N）
        double bendingMoment = 0.0;     // 控制工况合成弯矩（N·m）
        // 控制项："nominal" / "strength" / "stability" / "slenderness" / "local_buckling" / "cable_breaking"。
        QString governing;
        double utilization = 0.0;
        double slenderness = 0.0;
        double slendernessLimit = 0.0;
        double phi = 1.0;
        double diameterThicknessRatio = 0.0;
        double diameterThicknessLimit = 0.0;
        double designStrength = 0.0;    // Pa
        double gammaM = 0.0;
        double breakingForce = 0.0;     // 索破断力 Ftk（N）
        bool capacityExceeded = false;  // 截面库内最强截面仍不满足
        bool slack = false;             // 索在某工况松弛（拉力不足破断力的 0.01%）
        QString slackLoadCase;
        bool passed = true;
    };

    struct Result {
        bool ok = false;
        // 规范验算结论：所有构件利用率 ≤ 1.0 且无松弛索时为 true。ok 只表示流程完成。
        bool designSatisfied = false;
        // 未收敛停止时会用最终截面重新分析一次复核；为 false 表示验算基于最后一轮内力。
        bool finalVerificationAnalyzed = false;
        int failedMemberCount = 0;
        int capacityExceededCount = 0;
        int slackCableCount = 0;
        double maxDesignUtilization = 0.0;
        std::vector<MemberDesignCheck> designChecks;
        bool oscillationDetected = false;
        int oscillationDetectedAtIteration = 0;
        int oscillationRepeatedIteration = 0;
        int oscillationDetectionWindow = 0;
        bool alternateIncreaseDecreaseUpdates = false;
        double increaseTargetUtilization = 0.0;
        double decreaseTargetUtilization = 0.0;
        QString stopReason;
        QString message;
        std::vector<Iteration> iterations;
        std::vector<ApplyAction> finalActions;
        QJsonObject toJson() const;
    };

    static Result run(const gt::model::GuiModel& baselineModel,
                      const Options& options,
                      gt::model::GuiModel* optimizedModel = nullptr);
};

} // namespace gt::analysis
