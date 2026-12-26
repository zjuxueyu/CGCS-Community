#pragma once

#include <QDialog>

#include <array>
#include <memory>
#include <utility>
#include <vector>

#include "analysis/AnalysisTaskTypes.h"
#include "analysis/GroundMotionLibrary.h"

class QCheckBox;
class QComboBox;
class QDoubleSpinBox;
class QSpinBox;
class QLabel;
class QListWidget;
class QStackedWidget;
class QPushButton;
class QStandardItemModel;
class QTableWidget;
namespace gt::ui { class ContactSettingsButton; }

// 动力时程分析任务配置对话框。
// 顶部"分析类型"下拉：地震分析 / 断索分析 / 驱动分析 / 冲击模拟。
// 公共时程设置（总时长/分析步长/积分格式/质量模型）+ 高级求解内参二级弹窗。
// 地震页：支持 X/Y/Z 三向同时输入，每向独立选地震波 + 调幅系数。
class DynamicAnalysisTaskDialog : public QDialog {
    Q_OBJECT

public:
    // 静力荷载工况选项（与 StaticAnalysisTaskDialog::LoadGroupOption 同形，独立定义以避免
    // 跨对话框头文件互相 #include 带来的 AUTOMOC/编译耦合）。
    struct LoadGroupOption {
        int id = 0;
        QString name;
    };

    // 可作为初始状态的已求解静力任务 {id, 显示名, 该静力解是否考虑了地面接触}。
    struct StaticTaskOption {
        int id = 0;
        QString name;
        bool groundContact = false;
    };

    // 速度冲击目标：普通节点或刚体（整个求解体的平动速度）。
    struct VelocityImpactTargetOption {
        int id = 0;
        QString name;
    };

    explicit DynamicAnalysisTaskDialog(QWidget* parent = nullptr);
    void setJointMotorModel(const gt::model::GuiModel&);

    void setTask(const gt::analysis::AnalysisTask& task,
                 bool useAutomaticOutputStrideDefault = false);
    // 提供模型中可断的索（线）单元 {id, 显示名}，供断索页下拉选取。
    // 须在 setTask 之前调用。
    void setAvailableCableElements(const std::vector<std::pair<int, QString>>& cables);
    // 提供可选的静力荷载工况（勾选后作为恒载施加，结构绕带载平衡态振动）。须在 setTask 之前调用。
    void setLoadGroupOptions(const std::vector<LoadGroupOption>& groups);
    // 提供可作为初始状态的已求解静力任务（"静力平衡起步"模式引用其收敛解与荷载工况）。
    // 须在 setTask 之前调用。
    void setStaticTaskOptions(const std::vector<StaticTaskOption>& tasks);
    // 提供速度冲击可选节点/刚体。须在 setTask 之前调用，保证已保存的目标能够正确回填。
    void setVelocityImpactTargets(const std::vector<VelocityImpactTargetOption>& targets);
    // 绘图区拾取到一根索单元后回填一行（去重）。供 MainWindow 在元素拾取回调里调用。
    void addPickedCable(int elementId);
    void addPickedVelocityNode(int generalizedNodeId);
    gt::analysis::AnalysisTask resultTask() const;

signals:
    // 断索页/驱动页“在绘图区点选”按钮请求进入视口拾取模式。拾取结果经
    // addPickedCable 回填，按当前分析类型路由到断索表或驱动表。
    void pickCableFromViewportRequested();
    void pickVelocityNodeFromViewportRequested();

private:
    void rebuildFromTask();
    void editInertias();
    void editMotorOverrides();
    void refreshMotorSummary();
    void editCableSchedule(int row);
    void updateCableScheduleDisplay(int row);
    void openAdvancedSettings();
    void populateWavePool();
    void importWaveFile();
    void refreshDirectionCombos();
    void updateWaveInfoLabel();
    int addPoolEntry(const gt::analysis::GroundMotionRecord& record);
    void addRuptureRow(int elementId, double ruptureTime);
    void addDriveRow(int elementId, double startTime, double duration, double deltaLength);
    void addVelocityImpactRow(int targetId,
                              const std::array<double, 3>& direction,
                              double speed,
                              double applicationTime);
    void rebuildLoadGroupList();
    // 静力平衡起步且所选静力任务考虑了地面时，地面接触随之继承并锁定为勾选。
    void updateGroundContactInheritance();
    void rebuildImpactLoadGroupCombo();
    void rebuildVelocityImpactTargetModel();
    std::vector<int> checkedLoadGroupIds() const;

    gt::analysis::AnalysisTask task_;

    // 公共控件。
    QComboBox* analysisTypeCombo_ = nullptr;
    QStackedWidget* typeStack_ = nullptr;
    QDoubleSpinBox* totalTimeSpin_ = nullptr;
    QDoubleSpinBox* timeStepSpin_ = nullptr;
    QCheckBox* autoContactTimeStepCheck_ = nullptr;
    QComboBox* integratorCombo_ = nullptr;
    QComboBox* massModelCombo_ = nullptr;
    QCheckBox* groundContactCheck_ = nullptr; // 考虑地面接触（复用建模页接触配置）
    QDoubleSpinBox* frictionMuSpin_ = nullptr;
    gt::ui::ContactSettingsButton* contactSettings_ = nullptr;
    QComboBox* startStateCombo_ = nullptr;    // 起步状态：先解平衡态 / 以当前状态直接起步
    // 初始静力工况（静力平衡起步模式引用的已求解静力任务；当前状态起步时禁用）。
    std::vector<StaticTaskOption> staticTasks_;
    QComboBox* baseStaticTaskCombo_ = nullptr;

    // 静力荷载工况（勾选施加为恒载）。
    std::vector<LoadGroupOption> loadGroups_;
    QListWidget* loadGroupList_ = nullptr;

    // 地震页：三向（X/Y/Z）各一行：波下拉 + 调幅。波下拉首项为"(不施加)"。
    QComboBox* dirWaveCombo_[3] = {nullptr, nullptr, nullptr};
    QDoubleSpinBox* dirScaleSpin_[3] = {nullptr, nullptr, nullptr};
    QLabel* waveInfoLabel_ = nullptr;

    // 地震波池（内置 + 导入），下拉以索引引用。
    std::vector<gt::analysis::GroundMotionRecord> wavePool_;

    // 断索页：可断索单元 {id, 显示名} + 断索事件表（每行 索单元下拉 + 断裂时刻）。
    std::vector<std::pair<int, QString>> availableCables_;
    // 所有断索/驱动行下拉共享的单元条目模型（避免每行各建一份 ~千项列表导致的构建卡顿）。
    // 由对话框拥有（父=this）；行删除时下拉不会误删此共享模型。
    QStandardItemModel* cableItemModel_ = nullptr;
    QTableWidget* ruptureTable_ = nullptr;
    // 自动识别断索（应力触发）：勾选后无需手动指定断索，运行期按索应力超阈值自动切断。
    QCheckBox* autoRuptureCheck_ = nullptr;
    QDoubleSpinBox* ruptureStressSpin_ = nullptr; // 断索应力阈值，单位 MPa（存储时换算为 Pa）

    // 驱动页：驱动计划表（每行 索单元下拉 + 起始时刻 + 持续时间 + 原长变化 ΔL，线性斜坡；
    // ΔL<0 = 收缩/张拉）。可驱动索与断索共用 availableCables_（都是线单元）。
    QTableWidget* driveTable_ = nullptr;
    QCheckBox* motorsEnabled_ = nullptr;
    QLabel* motorList_ = nullptr;
    QPushButton* motorOverrideButton_ = nullptr;
    QPushButton* motorSearchButton_ = nullptr;
    QPushButton* driveEditorButton_ = nullptr;
    std::shared_ptr<const gt::model::GuiModel> motorSearchModel_;
    std::vector<gt::model::Constraint> motorJoints_;
    std::vector<std::pair<int, QString>> inertiaBodies_;

    // 冲击页：选一个已建静力荷载工况作为空间分布 × 脉冲时间函数（矩形/半正弦）+ 幅值系数
    // + 起始时刻 + 作用时间。运行期把该荷载工况的点荷载解析成 DynamicLoadCase.nodalForces。
    QComboBox* impactLoadGroupCombo_ = nullptr;
    QComboBox* impactPulseShapeCombo_ = nullptr;
    QDoubleSpinBox* impactAmplitudeSpin_ = nullptr;
    QDoubleSpinBox* impactStartSpin_ = nullptr;
    QDoubleSpinBox* impactDurationSpin_ = nullptr;
    std::vector<VelocityImpactTargetOption> velocityImpactTargets_;
    QStandardItemModel* velocityImpactTargetModel_ = nullptr;
    QTableWidget* velocityImpactTable_ = nullptr;

    // 高级求解内参（二级弹窗编辑）。
    double advNewmarkGamma_ = 0.6;
    double advNewmarkBeta_ = 0.3025;
    double advHhtAlpha_ = 0.0;
    double advRayleighAlphaM_ = 0.0;
    double advRayleighBetaK_ = 0.0;
    double advDampingRatio_ = 0.01; // 模态阻尼比 ζ（运行期自动反算阻尼系数），默认 1%
    QString advDampingModel_ = QStringLiteral("rayleigh"); // "rayleigh"/"stiffness"，随分析类型自动切换
    int advOutputEveryNSteps_ = 1;
    // Only new tasks opt in. Existing tasks always retain their persisted stride; once a user
    // edits the advanced output field, a new task also stops following dt automatically.
    bool automaticOutputStrideDefault_ = false;
    bool advConsiderCableFriction_ = false;
    double advCableFrictionMu_ = 0.3;
    int advContactStepsPerPeriod_ = 40;
    int advMaxAutomaticContactSubsteps_ = 1000;
    int advMaxNewtonIterations_ = 30;
    // "auto"/"lu"/"damped_lm"：线性求解模式，见 DynamicAnalysisOptions::linearSolver。
    QString advLinearSolver_ = QStringLiteral("auto");
};
