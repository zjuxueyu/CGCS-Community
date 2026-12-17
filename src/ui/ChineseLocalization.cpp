#include <QMenu>
#include "ui/UiLanguage.h"
#include "ui/ChineseLocalization.h"

#include <QAbstractButton>
#include <QApplication>
#include <QComboBox>
#include <QDialog>
#include <QDialogButtonBox>
#include <QEvent>
#include <QGroupBox>
#include <QHeaderView>
#include <QLabel>
#include <QLineEdit>
#include <QMessageBox>
#include <QObject>
#include <QProgressDialog>
#include <QRegularExpression>
#include <QStringList>
#include <QTabWidget>
#include <QTableWidget>
#include <QTreeWidget>
#include <QTreeWidgetItem>
#include <QWidget>
#include <unordered_map>
#include <vector>

namespace {

struct QStringHash {
    std::size_t operator()(const QString& value) const noexcept {
        return qHash(value);
    }
};

const std::unordered_map<QString, QString, QStringHash>& dictionary() {
    static const std::unordered_map<QString, QString, QStringHash> map = {
        {QStringLiteral("General Tensegrity Studio"), QStringLiteral("CGCS")},
        {QStringLiteral("Modelling"), QStringLiteral("结构")},
        {QStringLiteral("Design"), QStringLiteral("形态")},
        {QStringLiteral("Analysis"), QStringLiteral("分析")},
        {QStringLiteral("Model Navigator"), QStringLiteral("模型导航")},
        {QStringLiteral("Design Workflow"), QStringLiteral("设计流程")},
        {QStringLiteral("Designed Model"), QStringLiteral("设计模型")},
        {QStringLiteral("Analysis Navigator"), QStringLiteral("分析导航")},
        {QStringLiteral("Tasks"), QStringLiteral("任务")},
        {QStringLiteral("Design Model"), QStringLiteral("设计模型")},
        {QStringLiteral("READY"), QStringLiteral("就绪")},
        {QStringLiteral("Ready | Right-drag to rotate, scroll to zoom, left-drag to box-select."),
         QStringLiteral("就绪 | 右键拖动旋转，滚轮缩放，左键拖动框选。")},
        {QStringLiteral("Right-drag to rotate, scroll to zoom, left-drag to box-select."),
         QStringLiteral("右键拖动旋转，滚轮缩放，左键拖动框选。")},
        {QStringLiteral("Joints 0 | Elements 0 | Loads 0 | Constraints 0"),
         QStringLiteral("节点 0 | 单元 0 | 荷载 0 | 约束 0")},

        {QStringLiteral("node"), QStringLiteral("节点")},
        {QStringLiteral("element"), QStringLiteral("线单元")},
        {QStringLiteral("divide"), QStringLiteral("分割")},
        {QStringLiteral("membrane"), QStringLiteral("膜单元")},
        {QStringLiteral("load"), QStringLiteral("荷载")},
        {QStringLiteral("constraint"), QStringLiteral("约束")},
        {QStringLiteral("topo"), QStringLiteral("找拓扑")},
        {QStringLiteral("param"), QStringLiteral("找形")},
        {QStringLiteral("shape"), QStringLiteral("找力")},
        {QStringLiteral("apply"), QStringLiteral("写入模型")},
        {QStringLiteral("drive"), QStringLiteral("驱动")},
        {QStringLiteral("static"), QStringLiteral("静力")},
        {QStringLiteral("dynamic"), QStringLiteral("动力")},

        {QStringLiteral("New project"), QStringLiteral("新建项目")},
        {QStringLiteral("Open project"), QStringLiteral("打开项目")},
        {QStringLiteral("Save project"), QStringLiteral("保存项目")},
        {QStringLiteral("Save project as"), QStringLiteral("项目另存为")},
        {QStringLiteral("Create a new project"), QStringLiteral("新建项目")},
        {QStringLiteral("Open an existing project"), QStringLiteral("打开已有项目")},
        {QStringLiteral("Open a project or model file"), QStringLiteral("打开（CGCS 工程、TXT、MGT、IGES、ANSYS APDL）")},
        {QStringLiteral("Save the current project"), QStringLiteral("保存当前项目")},
        {QStringLiteral("Save the current project as a new file"), QStringLiteral("将当前项目另存为新文件")},
        {QStringLiteral("Save as a project or model file"), QStringLiteral("另存为（CGCS 工程、TXT 模型、ANSYS APDL 命令流）")},
        {QStringLiteral("Interface scale"), QStringLiteral("界面缩放")},
        {QStringLiteral("Import model"), QStringLiteral("导入模型")},
        {QStringLiteral("Export model"), QStringLiteral("导出模型")},
        {QStringLiteral("Move selection"), QStringLiteral("移动选择")},
        {QStringLiteral("Copy selection"), QStringLiteral("复制选择")},
        {QStringLiteral("Auto grouping"), QStringLiteral("自动分组")},
        {QStringLiteral("Edit current selection or task"), QStringLiteral("编辑当前选择或任务")},
        {QStringLiteral("Delete current selection or task"), QStringLiteral("删除当前选择或任务")},
        {QStringLiteral("Delete nodes not connected to any element"), QStringLiteral("清理未连接节点")},
        {QStringLiteral("Run current task"), QStringLiteral("运行当前任务")},
        {QStringLiteral("Clear current workspace state"), QStringLiteral("清空当前工作区")},
        {QStringLiteral("Create node"), QStringLiteral("创建节点")},
        {QStringLiteral("Create element"), QStringLiteral("创建单元")},
        {QStringLiteral("Divide selected cable element"), QStringLiteral("分割选中索单元")},
        {QStringLiteral("Create membrane"), QStringLiteral("创建膜单元")},
        {QStringLiteral("Create load"), QStringLiteral("创建荷载")},
        {QStringLiteral("Create constraint"), QStringLiteral("创建约束")},
        {QStringLiteral("Switch to topology-based design"), QStringLiteral("切换到基于拓扑的设计")},
        {QStringLiteral("Switch to parameter-based design"), QStringLiteral("切换到基于参数的设计")},
        {QStringLiteral("Switch to shape-based design"), QStringLiteral("切换到基于形状的设计")},
        {QStringLiteral("Apply the designed model to the modelling workspace"), QStringLiteral("将设计模型应用到建模模型")},
        {QStringLiteral("Create a driven simulation task"), QStringLiteral("创建驱动模拟任务")},
        {QStringLiteral("Create a static analysis task"), QStringLiteral("创建静力分析任务")},
        {QStringLiteral("Dynamic analysis entry"), QStringLiteral("动力分析入口")},
        {QStringLiteral("Minimize window"), QStringLiteral("最小化窗口")},
        {QStringLiteral("Maximize or restore window"), QStringLiteral("最大化或还原窗口")},
        {QStringLiteral("Close window"), QStringLiteral("关闭窗口")},
        {QStringLiteral("Show the design task tree"), QStringLiteral("显示设计任务树")},
        {QStringLiteral("Show the designed model tree"), QStringLiteral("显示设计模型树")},
        {QStringLiteral("Switch to the modelling workspace"), QStringLiteral("切换到结构工作区")},
        {QStringLiteral("Switch to the design workspace"), QStringLiteral("切换到形态工作区")},
        {QStringLiteral("Switch to the analysis workspace"), QStringLiteral("切换到分析工作区")},
        {QStringLiteral("Display: Solid edges"), QStringLiteral("显示: 实体边线")},
        {QStringLiteral("Display: Reset"), QStringLiteral("显示: 重置视图显示")},
        {QStringLiteral("Display: Nodes"), QStringLiteral("显示: 节点")},
        {QStringLiteral("Display: Reference model"), QStringLiteral("显示: 参考模型")},
        {QStringLiteral("Display: Result values"), QStringLiteral("显示: 结果数值")},
        {QStringLiteral("Display: Constraints"), QStringLiteral("显示: 约束")},
        {QStringLiteral("Display: Loads"), QStringLiteral("显示: 荷载")},
        {QStringLiteral("Display: Membranes"), QStringLiteral("显示: 膜面")},
        {QStringLiteral("Display: Axis triad"), QStringLiteral("显示: 坐标轴")},
        {QStringLiteral("Display: IDs"), QStringLiteral("显示: 编号")},
        {QStringLiteral("Interaction: Select"), QStringLiteral("交互: 选择")},
        {QStringLiteral("Interaction: Pan"), QStringLiteral("交互: 平移")},
        {QStringLiteral("Interaction: Rotate"), QStringLiteral("交互: 旋转")},
        {QStringLiteral("Interaction: Zoom box"), QStringLiteral("交互: 框选缩放")},
        {QStringLiteral("View preset: Fit"), QStringLiteral("视图预设: 适应窗口")},
        {QStringLiteral("View preset: Isometric"), QStringLiteral("视图预设: 轴测")},
        {QStringLiteral("View preset: Top"), QStringLiteral("视图预设: 顶视图")},
        {QStringLiteral("View preset: Front"), QStringLiteral("视图预设: 前视图")},
        {QStringLiteral("View preset: Right"), QStringLiteral("视图预设: 右视图")},
        {QStringLiteral("Play or pause the result animation"), QStringLiteral("播放或暂停结果动画")},
        {QStringLiteral("Play animation backward"), QStringLiteral("倒序播放动画")},
        {QStringLiteral("Animation playback speed"), QStringLiteral("动画播放速度")},
        {QStringLiteral("Relative change from this element's base length L0."), QStringLiteral("相对于该单元基准长度 L0 的变化量。")},
        {QStringLiteral("0 selected"), QStringLiteral("已选 0 个")},

        {QStringLiteral("Create Node"), QStringLiteral("创建节点")},
        {QStringLiteral("Create Element"), QStringLiteral("创建单元")},
        {QStringLiteral("Create Line Element"), QStringLiteral("创建线单元")},
        {QStringLiteral("Batch Edit Elements"), QStringLiteral("批量编辑单元")},
        {QStringLiteral("Create Membrane"), QStringLiteral("创建膜单元")},
        {QStringLiteral("Batch Edit Membranes"), QStringLiteral("批量编辑膜单元")},
        {QStringLiteral("Create Membrane Patch"), QStringLiteral("创建膜片")},
        {QStringLiteral("Create Load"), QStringLiteral("创建荷载")},
        {QStringLiteral("Create Point Load"), QStringLiteral("创建节点荷载")},
        {QStringLiteral("Batch Edit Loads"), QStringLiteral("批量编辑荷载")},
        {QStringLiteral("Create Constraint"), QStringLiteral("创建约束")},
        {QStringLiteral("Edit Constraint"), QStringLiteral("编辑约束")},
        {QStringLiteral("Edit Constraints"), QStringLiteral("编辑约束")},
        {QStringLiteral("Edit Node"), QStringLiteral("编辑节点")},
        {QStringLiteral("Batch Edit Nodes"), QStringLiteral("批量编辑节点")},
        {QStringLiteral("Edit Subnode"), QStringLiteral("编辑子节点")},
        {QStringLiteral("Auto Group"), QStringLiteral("自动分组")},
        {QStringLiteral("Driven Simulation"), QStringLiteral("驱动模拟")},
        {QStringLiteral("Driven Response Curve"), QStringLiteral("驱动响应曲线")},
        {QStringLiteral("Static Response Curve"), QStringLiteral("静力响应曲线")},
        {QStringLiteral("Static Analysis"), QStringLiteral("静力分析")},
        {QStringLiteral("Static Analysis Task"), QStringLiteral("静力分析任务")},
        {QStringLiteral("Parameter-Based Design"), QStringLiteral("基于参数的设计")},
        {QStringLiteral("Parameter-Based Design Task"), QStringLiteral("基于参数的设计任务")},
        {QStringLiteral("Topology Finding"), QStringLiteral("拓扑寻找")},
        {QStringLiteral("Topology-Based Design Task"), QStringLiteral("基于拓扑的设计任务")},
        {QStringLiteral("Self-Stress Task"), QStringLiteral("自应力任务")},
        {QStringLiteral("Force Optimization"), QStringLiteral("内力优化")},
        {QStringLiteral("Stability Analysis"), QStringLiteral("稳定性分析")},
        {QStringLiteral("Stability Analysis Task"), QStringLiteral("稳定性分析任务")},
        {QStringLiteral("STL Anchor Selection"), QStringLiteral("STL 锚点选择")},
        {QStringLiteral("Select Membrane Boundary Loop"), QStringLiteral("选择膜边界闭合环")},
        {QStringLiteral("Overlapping Subnodes"), QStringLiteral("重合子节点")},
        {QStringLiteral("Subnode Selection"), QStringLiteral("子节点选择")},
        {QStringLiteral("Close Project"), QStringLiteral("关闭项目")},
        {QStringLiteral("New Project"), QStringLiteral("新建项目")},
        {QStringLiteral("Create Project"), QStringLiteral("创建项目")},
        {QStringLiteral("Open Project"), QStringLiteral("打开项目")},
        {QStringLiteral("Import Model"), QStringLiteral("导入模型")},
        {QStringLiteral("Export Model"), QStringLiteral("导出模型")},
        {QStringLiteral("Save Project"), QStringLiteral("保存项目")},
        {QStringLiteral("Save Project As"), QStringLiteral("项目另存为")},
        {QStringLiteral("Clear Design"), QStringLiteral("清空设计")},
        {QStringLiteral("Apply Designed Model"), QStringLiteral("应用设计模型")},
        {QStringLiteral("Shape-Based Design"), QStringLiteral("基于形状的设计")},
        {QStringLiteral("Topology-Based Design"), QStringLiteral("基于拓扑的设计")},
        {QStringLiteral("Initial Lagrange Multipliers"), QStringLiteral("初始拉格朗日乘子")},
        {QStringLiteral("Interface Scale"), QStringLiteral("界面缩放")},
        {QStringLiteral("Delete"), QStringLiteral("删除")},
        {QStringLiteral("Selection"), QStringLiteral("选择")},

        {QStringLiteral("Task name"), QStringLiteral("任务名称")},
        {QStringLiteral("Algorithm"), QStringLiteral("算法")},
        {QStringLiteral("Tolerance"), QStringLiteral("容差")},
        {QStringLiteral("Load groups"), QStringLiteral("荷载组")},
        {QStringLiteral("Load stepping"), QStringLiteral("荷载分步")},
        {QStringLiteral("Enable load stepping"), QStringLiteral("启用荷载分步")},
        {QStringLiteral("Step count"), QStringLiteral("步数")},
        {QStringLiteral("Stepped load"), QStringLiteral("分步荷载")},
        {QStringLiteral("Base form-finding"), QStringLiteral("基准找形")},
        {QStringLiteral("Driven elements"), QStringLiteral("驱动单元")},
        {QStringLiteral("Loads"), QStringLiteral("荷载")},
        {QStringLiteral("Response type"), QStringLiteral("响应类型")},
        {QStringLiteral("Target"), QStringLiteral("目标")},
        {QStringLiteral("Component"), QStringLiteral("分量")},
        {QStringLiteral("Constraint Type"), QStringLiteral("约束类型")},
        {QStringLiteral("Support Values"), QStringLiteral("支座参数")},
        {QStringLiteral("Support Position"), QStringLiteral("支座位置")},
        {QStringLiteral("Fixed DOF"), QStringLiteral("固定自由度")},
        {QStringLiteral("X Value"), QStringLiteral("X 位置")},
        {QStringLiteral("Y Value"), QStringLiteral("Y 位置")},
        {QStringLiteral("Z Value"), QStringLiteral("Z 位置")},
        {QStringLiteral("X Position"), QStringLiteral("X 位置")},
        {QStringLiteral("Y Position"), QStringLiteral("Y 位置")},
        {QStringLiteral("Z Position"), QStringLiteral("Z 位置")},
        {QStringLiteral("Targets"), QStringLiteral("目标")},
        {QStringLiteral("Parameters"), QStringLiteral("参数")},
        {QStringLiteral("Analysis Type"), QStringLiteral("分析类型")},
        {QStringLiteral("Role"), QStringLiteral("角色")},
        {QStringLiteral("Force"), QStringLiteral("内力")},
        {QStringLiteral("Stress"), QStringLiteral("应力")},
        {QStringLiteral("Original Length"), QStringLiteral("原长")},
        {QStringLiteral("Poisson Ratio"), QStringLiteral("泊松比")},
        {QStringLiteral("Division Count"), QStringLiteral("划分数量")},
        {QStringLiteral("Reference Shape"), QStringLiteral("参考形状")},
        {QStringLiteral("Use current triangle as reference shape"), QStringLiteral("当前三角形作为参考形状")},
        {QStringLiteral("Node Type"), QStringLiteral("节点类型")},
        {QStringLiteral("Mass"), QStringLiteral("质量")},
        {QStringLiteral("STL Import"), QStringLiteral("STL 导入")},
        {QStringLiteral("Source"), QStringLiteral("来源")},
        {QStringLiteral("Browse"), QStringLiteral("浏览")},
        {QStringLiteral("Detect edge midpoints"), QStringLiteral("检测边中点")},
        {QStringLiteral("Detect circle centers"), QStringLiteral("检测圆心")},
        {QStringLiteral("Geometry Preview"), QStringLiteral("几何预览")},
        {QStringLiteral("Mode"), QStringLiteral("模式")},
        {QStringLiteral("Axis"), QStringLiteral("轴向")},
        {QStringLiteral("Angle (deg)"), QStringLiteral("角度 (deg)")},
        {QStringLiteral("Direction"), QStringLiteral("方向")},
        {QStringLiteral("Scale"), QStringLiteral("缩放")},
        {QStringLiteral("Copies"), QStringLiteral("复制数量")},
        {QStringLiteral("Count X"), QStringLiteral("X 数量")},
        {QStringLiteral("Count Y"), QStringLiteral("Y 数量")},
        {QStringLiteral("Count Z"), QStringLiteral("Z 数量")},
        {QStringLiteral("Spacing X"), QStringLiteral("X 间距")},
        {QStringLiteral("Spacing Y"), QStringLiteral("Y 间距")},
        {QStringLiteral("Spacing Z"), QStringLiteral("Z 间距")},
        {QStringLiteral("Center X"), QStringLiteral("中心 X")},
        {QStringLiteral("Center Y"), QStringLiteral("中心 Y")},
        {QStringLiteral("Center Z"), QStringLiteral("中心 Z")},
        {QStringLiteral("Radius"), QStringLiteral("半径")},
        {QStringLiteral("Total Count"), QStringLiteral("总数量")},
        {QStringLiteral("Total Angle"), QStringLiteral("总角度")},
        {QStringLiteral("Group"), QStringLiteral("分组")},
        {QStringLiteral("New Name"), QStringLiteral("新名称")},
        {QStringLiteral("Load Group"), QStringLiteral("荷载组")},
        {QStringLiteral("Force Components"), QStringLiteral("力分量")},
        {QStringLiteral("Selection"), QStringLiteral("选择")},
        {QStringLiteral("Boundary Loop"), QStringLiteral("边界环")},
        {QStringLiteral("Auto Create Two-Node Elements"), QStringLiteral("自动创建两节点单元")},
        {QStringLiteral("Similar Rotational Elements"), QStringLiteral("旋转对称类似单元")},
        {QStringLiteral("Create similar elements by rotation"), QStringLiteral("按旋转对称创建类似单元")},
        {QStringLiteral("Rotational Order"), QStringLiteral("旋转阶数")},
        {QStringLiteral("Match Tolerance"), QStringLiteral("匹配容差")},
        {QStringLiteral("Min Length"), QStringLiteral("最小长度")},
        {QStringLiteral("Max Length"), QStringLiteral("最大长度")},
        {QStringLiteral("Length Range"), QStringLiteral("长度范围")},
        {QStringLiteral("Preview"), QStringLiteral("预览")},
        {QStringLiteral("General"), QStringLiteral("常规")},
        {QStringLiteral("Solvers"), QStringLiteral("求解器")},
        {QStringLiteral("Collision Filter"), QStringLiteral("碰撞过滤")},
        {QStringLiteral("Candidate EA"), QStringLiteral("候选 EA")},
        {QStringLiteral("Target max |force|"), QStringLiteral("目标最大 |力|")},
        {QStringLiteral("Positive-force bias"), QStringLiteral("正力偏置")},
        {QStringLiteral("Constraint-force weight"), QStringLiteral("约束力权重")},
        {QStringLiteral("Regularization weight"), QStringLiteral("正则化权重")},
        {QStringLiteral("Nonzero-force tolerance"), QStringLiteral("非零力容差")},
        {QStringLiteral("Extra growth ratio"), QStringLiteral("额外生长比例")},
        {QStringLiteral("Replacement rounds"), QStringLiteral("替换轮数")},
        {QStringLiteral("Force singular tolerance"), QStringLiteral("内力奇异值容差")},
        {QStringLiteral("Form residual tolerance"), QStringLiteral("找形残差容差")},
        {QStringLiteral("Form step tolerance"), QStringLiteral("找形步长容差")},
        {QStringLiteral("Form max iterations"), QStringLiteral("找形最大迭代")},
        {QStringLiteral("Stability difference step"), QStringLiteral("稳定性差分步长")},
        {QStringLiteral("Stability eigen tolerance"), QStringLiteral("稳定性特征值容差")},
        {QStringLiteral("Collision tolerance"), QStringLiteral("碰撞容差")},
        {QStringLiteral("Singular tolerance"), QStringLiteral("奇异值容差")},
        {QStringLiteral("Mode normalization"), QStringLiteral("模态归一化")},
        {QStringLiteral("Grouping"), QStringLiteral("分组")},
        {QStringLiteral("Use element groups"), QStringLiteral("使用单元分组")},
        {QStringLiteral("Precision digits"), QStringLiteral("精度位数")},
        {QStringLiteral("Base task"), QStringLiteral("基准任务")},
        {QStringLiteral("Target max |element force|"), QStringLiteral("目标最大 |单元力|")},
        {QStringLiteral("Constraint force weight"), QStringLiteral("约束力权重")},
        {QStringLiteral("Update initial lengths"), QStringLiteral("更新初始长度")},
        {QStringLiteral("Write type 0 forces"), QStringLiteral("写入 type 0 内力")},
        {QStringLiteral("Update role from force sign"), QStringLiteral("按内力符号更新角色")},
        {QStringLiteral("Write solution guess"), QStringLiteral("写入求解初值")},
        {QStringLiteral("Difference step"), QStringLiteral("差分步长")},
        {QStringLiteral("Eigen tolerance"), QStringLiteral("特征值容差")},
        {QStringLiteral("Eigenvalue count"), QStringLiteral("特征值数量")},
        {QStringLiteral("Zero Lagrange multipliers"), QStringLiteral("拉格朗日乘子置零")},

        {QStringLiteral("OK"), QStringLiteral("确定")},
        {QStringLiteral("Ok"), QStringLiteral("确定")},
        {QStringLiteral("Cancel"), QStringLiteral("取消")},
        {QStringLiteral("Yes"), QStringLiteral("是")},
        {QStringLiteral("No"), QStringLiteral("否")},
        {QStringLiteral("Close"), QStringLiteral("关闭")},
        {QStringLiteral("Save"), QStringLiteral("保存")},
        {QStringLiteral("Discard"), QStringLiteral("不保存")},
        {QStringLiteral("Apply"), QStringLiteral("应用")},
        {QStringLiteral("Confirm"), QStringLiteral("确认")},
        {QStringLiteral("Manual"), QStringLiteral("手动")},
        {QStringLiteral("Clear"), QStringLiteral("清空")},
        {QStringLiteral("Undo"), QStringLiteral("撤销")},
        {QStringLiteral("Start Picking"), QStringLiteral("开始点选")},
        {QStringLiteral("Pick"), QStringLiteral("点选")},
        {QStringLiteral("Pick Target"), QStringLiteral("点选目标")},
        {QStringLiteral("Pick Base"), QStringLiteral("点选基准")},
        {QStringLiteral("Pick Target"), QStringLiteral("点选目标")},
        {QStringLiteral("Remove"), QStringLiteral("移除")},
        {QStringLiteral("Apply Element"), QStringLiteral("创建单元")},
        {QStringLiteral("Apply Batch Elements"), QStringLiteral("批量创建单元")},
        {QStringLiteral("Apply Similar Elements"), QStringLiteral("创建类似单元")},
        {QStringLiteral("Apply Load"), QStringLiteral("创建荷载")},
        {QStringLiteral("Apply Membrane"), QStringLiteral("创建膜片")},
        {QStringLiteral("Auto Select"), QStringLiteral("自动选择")},
        {QStringLiteral("Select All"), QStringLiteral("全选")},
        {QStringLiteral("Clear All"), QStringLiteral("清空")},
        {QStringLiteral("Play"), QStringLiteral("播放")},
        {QStringLiteral("Pause"), QStringLiteral("暂停")},
        {QStringLiteral("Rev"), QStringLiteral("倒放")},
        {QStringLiteral("Auto"), QStringLiteral("自动")},
        {QStringLiteral("Stop"), QStringLiteral("停止")},
        {QStringLiteral("Stopping..."), QStringLiteral("正在停止...")},

        {QStringLiteral("LM"), QStringLiteral("LM")},
        {QStringLiteral("Improved LM"), QStringLiteral("改进 LM")},
        {QStringLiteral("Damped Newton"), QStringLiteral("阻尼 Newton")},
        {QStringLiteral("Broyden"), QStringLiteral("Broyden")},
        {QStringLiteral("Max abs"), QStringLiteral("最大绝对值")},
        {QStringLiteral("Norm 2"), QStringLiteral("二范数")},
        {QStringLiteral("Type 0: Prescribed Force"), QStringLiteral("Type 0: 给定内力")},
        {QStringLiteral("Type 1: Original Length + EA"), QStringLiteral("Type 1: 原长 + EA")},
        {QStringLiteral("Type 0: Prescribed Stress"), QStringLiteral("Type 0: 给定应力")},
        {QStringLiteral("Type 1: Reference Shape + Eh"), QStringLiteral("Type 1: 参考形状 + Eh")},
        {QStringLiteral("Cable"), QStringLiteral("索")},
        {QStringLiteral("Strut"), QStringLiteral("杆")},
        {QStringLiteral("Single Node"), QStringLiteral("单节点")},
        {QStringLiteral("Ring"), QStringLiteral("圆环")},
        {QStringLiteral("Triangle Plate"), QStringLiteral("三角板")},
        {QStringLiteral("Cuboid"), QStringLiteral("长方体")},
        {QStringLiteral("Prism / Frustum / Pyramid"), QStringLiteral("棱柱 / 棱台 / 棱锥")},
        {QStringLiteral("Cylinder"), QStringLiteral("圆柱")},
        {QStringLiteral("Cone"), QStringLiteral("圆锥")},
        {QStringLiteral("Sphere"), QStringLiteral("球体")},
        {QStringLiteral("Torus"), QStringLiteral("圆环体")},
        {QStringLiteral("Tube"), QStringLiteral("圆管")},
        {QStringLiteral("Wedge"), QStringLiteral("楔体")},
        {QStringLiteral("Ellipsoid"), QStringLiteral("椭球")},
        {QStringLiteral("Hemisphere"), QStringLiteral("半球")},
        {QStringLiteral("Capsule"), QStringLiteral("胶囊体")},
        {QStringLiteral("Polyhedron"), QStringLiteral("正多面体")},
        {QStringLiteral("Solid body"), QStringLiteral("实体刚体")},
        {QStringLiteral("Translate Copy"), QStringLiteral("平移复制")},
        {QStringLiteral("Rectangular Array"), QStringLiteral("矩形阵列")},
        {QStringLiteral("Circular Array"), QStringLiteral("环形阵列")},
        {QStringLiteral("Rotate"), QStringLiteral("旋转")},
        {QStringLiteral("Scale"), QStringLiteral("缩放")},
        {QStringLiteral("Support"), QStringLiteral("支座")},
        {QStringLiteral("Spherical Joint"), QStringLiteral("球铰")},
        {QStringLiteral("Revolute Joint"), QStringLiteral("转动副")},
        {QStringLiteral("Cylindrical Joint"), QStringLiteral("圆柱副")},
        {QStringLiteral("Prismatic Joint"), QStringLiteral("移动副")},
        {QStringLiteral("Joint stiffness"), QStringLiteral("运动副刚度")},
        {QStringLiteral("Sliding stiffness"), QStringLiteral("滑动刚度")},
        {QStringLiteral("Rotational stiffness"), QStringLiteral("转动刚度")},
        {QStringLiteral("Zero disables the spring. The initial configuration is unstressed."),
         QStringLiteral("刚度为 0 时自由运动。弹簧以初始构型为零位。")},
        {QStringLiteral("The same stiffness applies about all three axes. Both ends need rotational DOFs."),
         QStringLiteral("三个方向共用同一转动刚度。两端都需有转动自由度。")},
        {QStringLiteral("Node grouping"), QStringLiteral("节点分组")},
        {QStringLiteral("Element grouping"), QStringLiteral("单元分组")},
        {QStringLiteral("Elem"), QStringLiteral("单元")},
        {QStringLiteral("dL0"), QStringLiteral("起点")},
        {QStringLiteral("dL1"), QStringLiteral("终点")},
        {QStringLiteral("From"), QStringLiteral("起始")},
        {QStringLiteral("To"), QStringLiteral("终止")},
        {QStringLiteral("Node displacement"), QStringLiteral("节点位移")},
        {QStringLiteral("Element force"), QStringLiteral("单元内力")},
        {QStringLiteral("Force"), QStringLiteral("内力")},
        {QStringLiteral("No load groups"), QStringLiteral("无荷载组")},
        {QStringLiteral("No load groups available"), QStringLiteral("无荷载组")},
        {QStringLiteral("No candidate"), QStringLiteral("无候选项")},
        {QStringLiteral("No selection"), QStringLiteral("未选择")},
        {QStringLiteral("None"), QStringLiteral("无")},
        {QStringLiteral("No file selected"), QStringLiteral("未选择文件")},
        {QStringLiteral("Preserve current targets"), QStringLiteral("保留当前目标")},
        {QStringLiteral("New load group..."), QStringLiteral("新建荷载组...")},
        {QStringLiteral("Selected self-stress task"), QStringLiteral("已选自应力任务")},
        {QStringLiteral("Mesh Preview"), QStringLiteral("网格预览")},
        {QStringLiteral("No STL preview"), QStringLiteral("无 STL 预览")},
        {QStringLiteral("No response curve data"), QStringLiteral("无响应曲线数据")},

        {QStringLiteral("Task"), QStringLiteral("任务")},
        {QStringLiteral("Done"), QStringLiteral("完成")},
        {QStringLiteral("Stopped"), QStringLiteral("已停止")},
        {QStringLiteral("Initial guess"), QStringLiteral("初始值")},
        {QStringLiteral("Topology"), QStringLiteral("拓扑")},
        {QStringLiteral("Self-stress"), QStringLiteral("自应力")},
        {QStringLiteral("Force opt"), QStringLiteral("内力优化")},
        {QStringLiteral("Equilibrium"), QStringLiteral("平衡求解")},
        {QStringLiteral("Stability"), QStringLiteral("稳定性")},
        {QStringLiteral("Driving"), QStringLiteral("驱动")},
        {QStringLiteral("Static"), QStringLiteral("静力")},
        {QStringLiteral("Dynamic"), QStringLiteral("动力")},
        {QStringLiteral("Load"), QStringLiteral("荷载")},
        {QStringLiteral("Lambda"), QStringLiteral("拉格朗日乘子")},
        {QStringLiteral("Solve Monitor"), QStringLiteral("求解监控")},
        {QStringLiteral("Ready to solve"), QStringLiteral("准备求解")},
        {QStringLiteral("Ready to optimize force distribution."), QStringLiteral("可以开始优化内力分布。")},
        {QStringLiteral("Ready to solve self-stress modes on the topology design model."), QStringLiteral("可以在拓扑设计模型上求解自应力模态。")},
        {QStringLiteral("Ready to confirm equilibrium on the optimized design model."), QStringLiteral("可以在优化后的设计模型上确认平衡。")},
        {QStringLiteral("Ready to verify stability on the confirmed design model."), QStringLiteral("可以在确认后的设计模型上进行稳定性分析。")},
        {QStringLiteral("Ready to verify stability on the designed model."), QStringLiteral("可以在设计模型上进行稳定性分析。")},
        {QStringLiteral("Running..."), QStringLiteral("运行中...")},
        {QStringLiteral("Stopped by user"), QStringLiteral("用户已停止")},
        {QStringLiteral("Iteration"), QStringLiteral("迭代步")},
        {QStringLiteral("RMS residual"), QStringLiteral("RMS 残差")},
        {QStringLiteral("Relative residual"), QStringLiteral("相对残差")},
        {QStringLiteral("Singular value"), QStringLiteral("奇异值")},
        {QStringLiteral("Index"), QStringLiteral("序号")},
        {QStringLiteral("Step"), QStringLiteral("步数")},
        {QStringLiteral("Value"), QStringLiteral("数值")},
        {QStringLiteral("Stage"), QStringLiteral("阶段")},
        {QStringLiteral("Phase"), QStringLiteral("阶段")},
        {QStringLiteral("Elements"), QStringLiteral("单元数量")},
        {QStringLiteral("Element count"), QStringLiteral("单元数量")},
        {QStringLiteral("Objective"), QStringLiteral("目标函数")},
        {QStringLiteral("Load factor"), QStringLiteral("荷载系数")},
        {QStringLiteral("-"), QStringLiteral("-")},
        {QStringLiteral("Initializing solver"), QStringLiteral("正在初始化求解器")},
        {QStringLiteral("Initializing self-stress solve"), QStringLiteral("正在初始化自应力求解")},
        {QStringLiteral("Initializing topology finding"), QStringLiteral("正在初始化拓扑寻找")},
        {QStringLiteral("Initializing equilibrium confirmation"), QStringLiteral("正在初始化平衡确认")},
        {QStringLiteral("Estimating initial multipliers"), QStringLiteral("正在估计初始乘子")},
        {QStringLiteral("Estimating from current equilibrium matrix..."), QStringLiteral("正在基于当前平衡矩阵估计...")},
        {QStringLiteral("Solving least-squares system C lambda = p - A t"), QStringLiteral("正在求解最小二乘方程 C lambda = p - A t")},
        {QStringLiteral("Building design baseline"), QStringLiteral("正在建立设计基准")},
        {QStringLiteral("Using estimated initial Lagrange multipliers"), QStringLiteral("使用已估计的初始拉格朗日乘子")},
        {QStringLiteral("Initial Lagrange estimation skipped"), QStringLiteral("已跳过初始拉格朗日乘子估计")},
        {QStringLiteral("Solving equilibrium from zero multipliers"), QStringLiteral("从零乘子开始求解平衡")},
        {QStringLiteral("Preparing driven simulation"), QStringLiteral("正在准备驱动模拟")},
        {QStringLiteral("Preparing driven simulation..."), QStringLiteral("正在准备驱动模拟...")},
        {QStringLiteral("Candidate members: building"), QStringLiteral("正在生成候选单元")},
        {QStringLiteral("Summary: waiting for form-finding iterations"), QStringLiteral("摘要: 等待找形迭代")},
        {QStringLiteral("Summary: waiting for iterations"), QStringLiteral("摘要: 等待迭代")},
        {QStringLiteral("Summary: waiting for load stepping"), QStringLiteral("摘要: 等待荷载分步")},
        {QStringLiteral("Summary: waiting for driven steps"), QStringLiteral("摘要: 等待驱动步")},
        {QStringLiteral("finalshape"), QStringLiteral("最终形状")},
        {QStringLiteral("internalforce"), QStringLiteral("内力")},
        {QStringLiteral("displacement"), QStringLiteral("位移")},
        {QStringLiteral("driven_animation"), QStringLiteral("驱动动画")},
        {QStringLiteral("driven_response_curve"), QStringLiteral("驱动响应曲线")},
        {QStringLiteral("static_animation"), QStringLiteral("静力动画")},
        {QStringLiteral("static_response_curve"), QStringLiteral("静力响应曲线")},

        {QStringLiteral("Create a new empty project? Unsaved modelling data will be cleared."), QStringLiteral("是否创建新的空项目？未保存的建模数据将被清除。")},
        {QStringLiteral("Open another project? Unsaved modelling data will be cleared."), QStringLiteral("是否打开另一个项目？未保存的建模数据将被清除。")},
        {QStringLiteral("Importing a model will replace the current modelling data. Continue?"), QStringLiteral("导入模型会替换当前建模数据，是否继续？")},
        {QStringLiteral("The current model has unsaved changes. Save before closing?"), QStringLiteral("当前模型有未保存的修改，关闭前是否保存？")},
        {QStringLiteral("Select interface scale. Restart CGCS to apply all UI sizes."), QStringLiteral("选择界面缩放比例。重启 CGCS 后完整生效。")},
        {QStringLiteral("Interface scale has been saved. Restart CGCS to apply the new scale consistently."), QStringLiteral("界面缩放设置已保存。请重启 CGCS 以保证界面尺寸一致。")},
        {QStringLiteral("Clear the current topology-design result and reset its task states?"), QStringLiteral("是否清空当前拓扑设计结果并重置任务状态？")},
        {QStringLiteral("Clear the current shape-design result and reset its task states?"), QStringLiteral("是否清空当前形状设计结果并重置任务状态？")},
        {QStringLiteral("Clear the current parameter-design result and reset its task states?"), QStringLiteral("是否清空当前参数设计结果并重置任务状态？")},
        {QStringLiteral("Overwrite the current modelling model with the designed model?"), QStringLiteral("是否用设计模型覆盖当前建模模型？")},
        {QStringLiteral("No designed model is available for analysis."), QStringLiteral("没有可用于分析的设计模型。")},
        {QStringLiteral("No analysis task is available."), QStringLiteral("没有可用的分析任务。")},
        {QStringLiteral("No design task is available."), QStringLiteral("没有可用的设计任务。")},
        {QStringLiteral("This analysis task is not wired yet."), QStringLiteral("该分析任务尚未接入。")},
        {QStringLiteral("Run topology finding first so there is a topology design model."), QStringLiteral("请先运行拓扑寻找，生成拓扑设计模型。")},
        {QStringLiteral("Run topology finding first so there is a design model to confirm."), QStringLiteral("请先运行拓扑寻找，生成可确认的设计模型。")},
        {QStringLiteral("Run topology finding or self-stress first so there is a design model to optimize."), QStringLiteral("请先运行拓扑寻找或自应力求解，生成可优化的设计模型。")},
        {QStringLiteral("Run the self-stress step first, then optimize the force distribution."), QStringLiteral("请先运行自应力步骤，再优化内力分布。")},
        {QStringLiteral("Run equilibrium confirmation first, then verify stability."), QStringLiteral("请先运行平衡确认，再进行稳定性验证。")},
        {QStringLiteral("A completed equilibrium result is required before stability analysis."), QStringLiteral("稳定性分析前需要先完成平衡求解。")},
        {QStringLiteral("Run force optimization first so there is a design model to confirm."), QStringLiteral("请先运行内力优化，生成可确认的设计模型。")},
        {QStringLiteral("Run topology-based design first so there is a designed model to apply."), QStringLiteral("请先运行基于拓扑的设计，生成可应用的设计模型。")},
        {QStringLiteral("Run shape-based design first so there is a designed model to apply."), QStringLiteral("请先运行基于形状的设计，生成可应用的设计模型。")},
        {QStringLiteral("Run parameter-based design first so there is a designed model to apply."), QStringLiteral("请先运行基于参数的设计，生成可应用的设计模型。")},
        {QStringLiteral("The selected base form-finding task is unavailable. Please reselect it."), QStringLiteral("所选基准找形任务不可用，请重新选择。")},
        {QStringLiteral("Please choose at least one driven element first."), QStringLiteral("请先选择至少一个驱动单元。")},
        {QStringLiteral("Please pick at least one driven line element."), QStringLiteral("请至少点选一个驱动线单元。")},
        {QStringLiteral("Please pick a valid line element in the analysis baseline."), QStringLiteral("请在分析基准模型中点选有效的线单元。")},
        {QStringLiteral("Pick driven line elements in the viewport. Press Esc to stop picking."), QStringLiteral("请在绘图区点选驱动线单元，按 Esc 结束点选。")},
        {QStringLiteral("One selected driven element is unavailable in the current design baseline. Please choose line elements again."), QStringLiteral("某个已选驱动单元在当前设计基准中不可用，请重新选择线单元。")},
        {QStringLiteral("One selected driven element is not valid for the current baseline model. Please choose valid line elements."), QStringLiteral("某个已选驱动单元对当前基准模型无效，请选择有效线单元。")},
        {QStringLiteral("No grouping candidate is available for the selected target."), QStringLiteral("当前目标没有可用的分组候选。")},
        {QStringLiteral("Please choose an STL file first."), QStringLiteral("请先选择 STL 文件。")},
        {QStringLiteral("Please keep at least one anchor point."), QStringLiteral("请至少保留一个锚点。")},
        {QStringLiteral("At least two subnodes are required before creating an element."), QStringLiteral("创建单元前至少需要两个子节点。")},
        {QStringLiteral("At least one subnode is required before creating a load."), QStringLiteral("创建荷载前至少需要一个子节点。")},
        {QStringLiteral("At least one subnode is required before creating a constraint."), QStringLiteral("创建约束前至少需要一个子节点。")},
        {QStringLiteral("Please select one or more cable elements in the model tree first."), QStringLiteral("请先在模型树中选择一个或多个索单元。")},
        {QStringLiteral("The current selection does not contain any cable elements that can be divided."), QStringLiteral("当前选择中没有可分割的索单元。")},
        {QStringLiteral("No cable element was divided."), QStringLiteral("没有索单元被分割。")},
        {QStringLiteral("The membrane boundary needs at least three distinct points."), QStringLiteral("膜边界至少需要三个不同点。")},
        {QStringLiteral("The membrane boundary needs at least three segments."), QStringLiteral("膜边界至少需要三条线段。")},
        {QStringLiteral("Failed to generate the membrane mesh."), QStringLiteral("生成膜网格失败。")},
        {QStringLiteral("Failed to create the membrane patch."), QStringLiteral("创建膜片失败。")},
        {QStringLiteral("The selected generalized node(s) could not be moved."), QStringLiteral("选中的广义节点无法移动。")},
        {QStringLiteral("Please select a generalized node in the model tree, or select one of its subnodes in the viewport first."), QStringLiteral("请先在模型树中选择广义节点，或在绘图区选择它的子节点。")},
        {QStringLiteral("Circular array requires a positive radius and a total count of at least 2."), QStringLiteral("环形阵列需要正半径，且总数量至少为 2。")},
        {QStringLiteral("The selected generalized node(s) could not be copied."), QStringLiteral("选中的广义节点无法复制。")},
        {QStringLiteral("Please edit line elements and membrane elements separately."), QStringLiteral("请分别编辑线单元和膜单元。")},
        {QStringLiteral("Please enable at least one field to update."), QStringLiteral("请至少启用一个要更新的字段。")},
        {QStringLiteral("Please select a node, element, membrane, load, or constraint to edit."), QStringLiteral("请选择要编辑的节点、单元、膜、荷载或约束。")},
        {QStringLiteral("The selected membrane elements could not be updated."), QStringLiteral("选中的膜单元无法更新。")},
        {QStringLiteral("The selected elements could not be updated."), QStringLiteral("选中的单元无法更新。")},
        {QStringLiteral("Constraint creation failed."), QStringLiteral("约束创建失败。")},
        {QStringLiteral("Please select a target subnode first."), QStringLiteral("请先选择目标子节点。")},
        {QStringLiteral("Please select a valid target subnode."), QStringLiteral("请选择有效的目标子节点。")},
        {QStringLiteral("Please select at least one fixed translation direction."), QStringLiteral("请至少选择一个固定平移方向。")},
        {QStringLiteral("Please select valid subnodes for the constraint."), QStringLiteral("请为约束选择有效的子节点。")},
        {QStringLiteral("Unsupported constraint type."), QStringLiteral("不支持的约束类型。")},
        {QStringLiteral("Unsupported project format."), QStringLiteral("不支持的项目格式。")},
        {QStringLiteral("Opening project..."), QStringLiteral("正在打开项目...")},
        {QStringLiteral("Project loaded."), QStringLiteral("项目已打开。")},
        {QStringLiteral("Importing model..."), QStringLiteral("正在导入模型...")},
        {QStringLiteral("Importing CGCS model..."), QStringLiteral("正在导入 CGCS 模型...")},
        {QStringLiteral("Create project cancelled."), QStringLiteral("已取消创建项目。")},
        {QStringLiteral("Save cancelled."), QStringLiteral("已取消保存。")},
        {QStringLiteral("Choose a file path to save the project."), QStringLiteral("请选择项目保存路径。")},
        {QStringLiteral("Please complete a design workflow first so the analysis baseline model is available."), QStringLiteral("请先完成一个设计流程，生成可用于分析的基准模型。")},
        {QStringLiteral("Coordinate function is unavailable."), QStringLiteral("坐标函数不可用。")},
        {QStringLiteral("No active degrees of freedom."), QStringLiteral("没有有效自由度。")},
        {QStringLiteral("No constraints; Lagrange multipliers are not required."), QStringLiteral("没有约束，不需要拉格朗日乘子。")},
        {QStringLiteral("Initial state size does not match the equilibrium system."), QStringLiteral("初始状态维度与平衡系统不一致。")},
        {QStringLiteral("Residual vector size does not match the equilibrium system."), QStringLiteral("残差向量维度与平衡系统不一致。")},
        {QStringLiteral("Jacobian matrix size does not match the equilibrium system."), QStringLiteral("Jacobian 矩阵维度与平衡系统不一致。")},
        {QStringLiteral("Generalized external force size does not match the equilibrium system."), QStringLiteral("广义外力维度与平衡系统不一致。")},
        {QStringLiteral("Solver failed."), QStringLiteral("求解器失败。")},
        {QStringLiteral("Unknown solver failure."), QStringLiteral("未知求解器错误。")},
        {QStringLiteral("Unknown driven simulation failure."), QStringLiteral("未知驱动模拟错误。")},
        {QStringLiteral("Self-stress solver failed."), QStringLiteral("自应力求解器失败。")},
        {QStringLiteral("Unknown self-stress solver failure."), QStringLiteral("未知自应力求解错误。")},
        {QStringLiteral("Topology finding failed."), QStringLiteral("拓扑寻找失败。")},
        {QStringLiteral("Unknown topology finding failure."), QStringLiteral("未知拓扑寻找错误。")},
        {QStringLiteral("Force optimization failed."), QStringLiteral("内力优化失败。")},
        {QStringLiteral("Unknown force optimization failure."), QStringLiteral("未知内力优化错误。")},
        {QStringLiteral("Unknown stability analysis failure."), QStringLiteral("未知稳定性分析错误。")},
        {QStringLiteral("Unknown initial Lagrange estimation failure."), QStringLiteral("未知初始拉格朗日乘子估计错误。")},
        {QStringLiteral("Initial Lagrange estimation failed."), QStringLiteral("初始拉格朗日乘子估计失败。")},
        {QStringLiteral("Failed to apply solve result."), QStringLiteral("写入求解结果失败。")},
        {QStringLiteral("Failed to build the design baseline."), QStringLiteral("建立设计基准失败。")},
        {QStringLiteral("Failed to apply static load stepping."), QStringLiteral("施加静力荷载分步失败。")},
        {QStringLiteral("The TQMesh backend is not available."), QStringLiteral("TQMesh 后端不可用。")},
        {QStringLiteral("The membrane boundary cannot be triangulated."), QStringLiteral("膜边界无法三角剖分。")},
        {QStringLiteral("The membrane boundary is empty."), QStringLiteral("膜边界为空。")},
        {QStringLiteral("The membrane boundary start point is invalid."), QStringLiteral("膜边界起点无效。")},
        {QStringLiteral("The membrane boundary has too few points after subdivision."), QStringLiteral("膜边界细分后的点数过少。")},
        {QStringLiteral("The membrane triangle contains coincident boundary points."), QStringLiteral("膜三角形包含重合边界点。")},
        {QStringLiteral("The membrane triangle is degenerate."), QStringLiteral("膜三角形退化。")},
        {QStringLiteral("Boundary segments do not form a continuous closed loop."), QStringLiteral("边界线段未形成连续闭合环。")},
        {QStringLiteral("Boundary loop is not closed."), QStringLiteral("边界环未闭合。")},
        {QStringLiteral("At least three boundary segments are required."), QStringLiteral("至少需要三条边界线段。")},
        {QStringLiteral("A boundary segment is not valid."), QStringLiteral("存在无效边界线段。")},
        {QStringLiteral("A boundary segment contains fewer than two points."), QStringLiteral("边界线段包含的点少于两个。")},
        {QStringLiteral("Failed to generate a usable membrane boundary polyline."), QStringLiteral("生成可用膜边界折线失败。")},
        {QStringLiteral("Failed to remap the membrane boundary polyline after meshing."), QStringLiteral("网格划分后重映射膜边界折线失败。")},
        {QStringLiteral("Failed to rebuild the membrane boundary segmentation after meshing."), QStringLiteral("网格划分后重建膜边界分段失败。")},
        {QStringLiteral("Failed to insert generated membrane boundary nodes into a boundary segment."), QStringLiteral("将生成的膜边界节点插入边界线段失败。")},
        {QStringLiteral("Failed to compute a smooth membrane initial surface."), QStringLiteral("计算平滑膜初始曲面失败。")},
        {QStringLiteral("Membrane mesher output is null."), QStringLiteral("膜网格划分输出为空。")},
        {QStringLiteral("The polygon boundary has too few points for TQMesh."), QStringLiteral("多边形边界点数过少，无法使用 TQMesh。")},
        {QStringLiteral("The polygon boundary is degenerate."), QStringLiteral("多边形边界退化。")},
        {QStringLiteral("TQMesh failed to generate a complete polygon triangulation."), QStringLiteral("TQMesh 未能生成完整的多边形三角剖分。")},
        {QStringLiteral("TQMesh generated an incomplete mesh for the polygon boundary."), QStringLiteral("TQMesh 生成的多边形边界网格不完整。")},
        {QStringLiteral("TQMesh returned an invalid vertex index."), QStringLiteral("TQMesh 返回了无效顶点索引。")},
        {QStringLiteral("TQMesh produced an empty mesh."), QStringLiteral("TQMesh 生成了空网格。")},
        {QStringLiteral("TQMesh raised an unknown exception."), QStringLiteral("TQMesh 发生未知异常。")},
        {QStringLiteral("Driven simulation requires finite start and end lengths."), QStringLiteral("驱动模拟需要有限的起始长度和终止长度。")},
        {QStringLiteral("Driven simulation requires finite start and end relative length changes."), QStringLiteral("驱动模拟需要有限的起始和终止相对长度变化值。")},
        {QStringLiteral("Driven element requires a positive reference length."), QStringLiteral("驱动单元需要正的参考长度。")},
        {QStringLiteral("Driven simulation requires a completed base form-finding result."), QStringLiteral("驱动模拟需要已完成的基准找形结果。")},
        {QStringLiteral("Driven simulation requires at least one valid driven element id."), QStringLiteral("驱动模拟至少需要一个有效的驱动单元编号。")},
        {QStringLiteral("Driven simulation requires at least one driven element range."), QStringLiteral("驱动模拟至少需要一个驱动单元范围。")},
        {QStringLiteral("Grouped self-stress solving requires a GUI model context."), QStringLiteral("分组自应力求解需要 GUI 模型上下文。")},
        {QStringLiteral("At least one line element belongs to multiple element groups."), QStringLiteral("至少有一个线单元同时属于多个单元分组。")},
        {QStringLiteral("FormFindingService requires a coordinate function."), QStringLiteral("找形服务需要坐标函数。")},
        {QStringLiteral("LevenbergMarquardtSolver requires a residual function."), QStringLiteral("Levenberg-Marquardt 求解器需要残差函数。")},
        {QStringLiteral("No physical self-stress mode is available."), QStringLiteral("没有可用的物理自应力模态。")},
        {QStringLiteral("Unable to determine a self-stress direction."), QStringLiteral("无法确定自应力方向。")},
        {QStringLiteral("Please click a valid subnode."), QStringLiteral("请点击有效子节点。")},
        {QStringLiteral("Please click a valid boundary line element."), QStringLiteral("请点击有效边界线单元。")},
        {QStringLiteral("Please pick a boundary line element, not a membrane element."), QStringLiteral("请选择边界线单元，不要选择膜单元。")},
        {QStringLiteral("Please build a closed boundary loop before applying the membrane patch."), QStringLiteral("应用膜片前请先构建闭合边界环。")},
        {QStringLiteral("Please confirm or cancel the overlapping subnode selection first."), QStringLiteral("请先确认或取消重合子节点选择。")},
        {QStringLiteral("No candidate element is available in the current length range."), QStringLiteral("当前长度范围内没有可用候选单元。")},
        {QStringLiteral("Please select at least two nodes."), QStringLiteral("请至少选择两个节点。")},
        {QStringLiteral("Please select a valid support subnode."), QStringLiteral("请选择有效的支座子节点。")},
        {QStringLiteral("Please select a rigid body."), QStringLiteral("请选择刚体。")},
        {QStringLiteral("Please select a different connected rigid body."), QStringLiteral("请选择不同的连接刚体。")},
        {QStringLiteral("Legacy TXT export does not support membrane elements. Please export this model as a .cgcs file instead."), QStringLiteral("旧版 TXT 导出不支持膜单元。请改为导出 .cgcs 文件。")},

        {QStringLiteral("Analysis"), QStringLiteral("分析")},
        {QStringLiteral("Result"), QStringLiteral("结果")},
        {QStringLiteral("Animation"), QStringLiteral("动画")},
        {QStringLiteral("Response curve"), QStringLiteral("响应曲线")},
        {QStringLiteral("Steps"), QStringLiteral("步骤")},
        {QStringLiteral("Load steps"), QStringLiteral("荷载步")},
        {QStringLiteral("Shape"), QStringLiteral("形状")},
        {QStringLiteral("Displacement"), QStringLiteral("位移")},
        {QStringLiteral("Candidate members"), QStringLiteral("候选单元")},
        {QStringLiteral("Topology design"), QStringLiteral("拓扑设计")},
        {QStringLiteral("Parameter design"), QStringLiteral("找形设计")},
        {QStringLiteral("Shape design"), QStringLiteral("找力设计")},
        {QStringLiteral("Pending"), QStringLiteral("未完成")},
        {QStringLiteral("Running"), QStringLiteral("运行中")},
        {QStringLiteral("Completed"), QStringLiteral("已完成")},
        {QStringLiteral("Failed"), QStringLiteral("失败")},
        {QStringLiteral("Skipped"), QStringLiteral("已跳过")},

        {QStringLiteral("Model"), QStringLiteral("模型")},
        {QStringLiteral("root"), QStringLiteral("根")},
        {QStringLiteral("nodes"), QStringLiteral("节点")},
        {QStringLiteral("joints"), QStringLiteral("关节")},
        {QStringLiteral("elements"), QStringLiteral("单元")},
        {QStringLiteral("loads"), QStringLiteral("荷载")},
        {QStringLiteral("constraints"), QStringLiteral("约束")},
        {QStringLiteral("node groups"), QStringLiteral("节点分组")},
        {QStringLiteral("element groups"), QStringLiteral("单元分组")},
        {QStringLiteral("Node"), QStringLiteral("节点")},
        {QStringLiteral("Joint"), QStringLiteral("关节")},
        {QStringLiteral("Subnode"), QStringLiteral("子节点")},
        {QStringLiteral("Element"), QStringLiteral("单元")},
        {QStringLiteral("Membrane"), QStringLiteral("膜")},
        {QStringLiteral("Boundary cable"), QStringLiteral("边界索")},
        {QStringLiteral("Boundary cable group"), QStringLiteral("边界索分组")},
        {QStringLiteral("Membrane group"), QStringLiteral("膜分组")},
        {QStringLiteral("Element group"), QStringLiteral("单元分组")},
        {QStringLiteral("Node group"), QStringLiteral("节点分组")},
        {QStringLiteral("continuous cable"), QStringLiteral("连续索")},
        {QStringLiteral("mass"), QStringLiteral("质量")},
        {QStringLiteral("type"), QStringLiteral("类型")},
        {QStringLiteral("family"), QStringLiteral("族")},
        {QStringLiteral("poisson ratio"), QStringLiteral("泊松比")},
        {QStringLiteral("current area"), QStringLiteral("当前面积")},
        {QStringLiteral("reference area"), QStringLiteral("参考面积")},
        {QStringLiteral("stress"), QStringLiteral("应力")},
        {QStringLiteral("current length"), QStringLiteral("当前长度")},
        {QStringLiteral("rest length"), QStringLiteral("原长")},
        {QStringLiteral("force"), QStringLiteral("内力")},
        {QStringLiteral("subnodes"), QStringLiteral("子节点")},
        {QStringLiteral("target subnode"), QStringLiteral("目标子节点")},
        {QStringLiteral("fixed"), QStringLiteral("固定")},
        {QStringLiteral("value"), QStringLiteral("值")},
        {QStringLiteral("anchors"), QStringLiteral("锚点")},
        {QStringLiteral("line"), QStringLiteral("线单元")},
    };
    return map;
}

QString translateToken(const QString& token) {
    const auto& map = dictionary();
    const auto it = map.find(token);
    return it == map.end() ? token : it->second;
}

QString translatePattern(QString text) {
    static const std::vector<std::pair<QRegularExpression, QString>> patterns = {
        {QRegularExpression(QStringLiteral("^Node (\\d+)$")), QStringLiteral("节点 \\1")},
        {QRegularExpression(QStringLiteral("^Joint (\\d+)$")), QStringLiteral("关节 \\1")},
        {QRegularExpression(QStringLiteral("^Subnode (\\d+)$")), QStringLiteral("子节点 \\1")},
        {QRegularExpression(QStringLiteral("^Element (\\d+)$")), QStringLiteral("单元 \\1")},
        {QRegularExpression(QStringLiteral("^Membrane (\\d+)$")), QStringLiteral("膜 \\1")},
        {QRegularExpression(QStringLiteral("^Boundary cable (\\d+)$")), QStringLiteral("边界索 \\1")},
        {QRegularExpression(QStringLiteral("^Node group (\\d+) \\((\\d+)\\)$")), QStringLiteral("节点分组 \\1 (\\2)")},
        {QRegularExpression(QStringLiteral("^Element group (\\d+) \\((\\d+)\\)$")), QStringLiteral("单元分组 \\1 (\\2)")},
        {QRegularExpression(QStringLiteral("^Membrane group (\\d+) \\((\\d+)\\)$")), QStringLiteral("膜分组 \\1 (\\2)")},
        {QRegularExpression(QStringLiteral("^Boundary cable group (\\d+) \\((\\d+)\\)$")), QStringLiteral("边界索分组 \\1 (\\2)")},
        {QRegularExpression(QStringLiteral("^nodes \\((\\d+)\\)$")), QStringLiteral("节点 (\\1)")},
        {QRegularExpression(QStringLiteral("^joints \\((\\d+)\\)$")), QStringLiteral("关节 (\\1)")},
        {QRegularExpression(QStringLiteral("^nodes \\((\\d+)\\), joints \\((\\d+)\\)$")), QStringLiteral("节点 (\\1), 关节 (\\2)")},
        {QRegularExpression(QStringLiteral("^elements \\((\\d+)\\)$")), QStringLiteral("单元 (\\1)")},
        {QRegularExpression(QStringLiteral("^loads \\((\\d+)\\)$")), QStringLiteral("荷载 (\\1)")},
        {QRegularExpression(QStringLiteral("^constraints \\((\\d+)\\)$")), QStringLiteral("约束 (\\1)")},
        {QRegularExpression(QStringLiteral("^node groups \\((\\d+)\\)$")), QStringLiteral("节点分组 (\\1)")},
        {QRegularExpression(QStringLiteral("^element groups \\((\\d+)\\)$")), QStringLiteral("单元分组 (\\1)")},
        {QRegularExpression(QStringLiteral("^(.*) - Cable$")), QStringLiteral("\\1 - 索")},
        {QRegularExpression(QStringLiteral("^(.*) - Strut$")), QStringLiteral("\\1 - 杆")},
        {QRegularExpression(QStringLiteral("^Target: not selected$")), QStringLiteral("目标: 未选择")},
        {QRegularExpression(QStringLiteral("^Target: (.*)$")), QStringLiteral("目标: \\1")},
        {QRegularExpression(QStringLiteral("^Node: not selected$")), QStringLiteral("节点: 未选择")},
        {QRegularExpression(QStringLiteral("^Subnode: not selected$")), QStringLiteral("子节点: 未选择")},
        {QRegularExpression(QStringLiteral("^Base body: not selected$")), QStringLiteral("基准刚体: 未选择")},
        {QRegularExpression(QStringLiteral("^Connected body: not selected$")), QStringLiteral("连接刚体: 未选择")},
        {QRegularExpression(QStringLiteral("^Selected (\\d+) / (\\d+) candidates$")), QStringLiteral("已选 \\1 / \\2 个候选点")},
        {QRegularExpression(QStringLiteral("^(\\d+) elements \\| (\\d+) selected$")), QStringLiteral("\\1 个单元 | 已选 \\2")},
        {QRegularExpression(QStringLiteral("^(\\d+) selected$")), QStringLiteral("已选 \\1 个")},
        {QRegularExpression(QStringLiteral("^(\\d+) elements$")), QStringLiteral("\\1 个单元")},
        {QRegularExpression(QStringLiteral("^(\\d+) candidates$")), QStringLiteral("\\1 个候选项")},
        {QRegularExpression(QStringLiteral("^(open|closed) \\| (\\d+) points$")), QStringLiteral("\\1 | \\2 点")},
        {QRegularExpression(QStringLiteral("^start selected \\| 1 point$")), QStringLiteral("已选起点 | 1 点")},
        {QRegularExpression(QStringLiteral("^Step (\\d+) \\| dL = (.*)$")), QStringLiteral("第 \\1 步 | dL = \\2")},
        {QRegularExpression(QStringLiteral("^Step (\\d+) \\| load (.*)$")), QStringLiteral("第 \\1 步 | 荷载 \\2")},
        {QRegularExpression(QStringLiteral("^Step (\\d+)/(\\d+) \\| dL (.*)$")), QStringLiteral("第 \\1/\\2 步 | dL \\3")},
        {QRegularExpression(QStringLiteral("^Step (\\d+)/(\\d+) \\| Load (.*)$")), QStringLiteral("第 \\1/\\2 步 | 荷载 \\3")},
        {QRegularExpression(QStringLiteral("^Load stepping (\\d+)/(\\d+) \\| factor (.*) \\| iter (\\d+)$")),
         QStringLiteral("荷载分步 \\1/\\2 | 系数 \\3 | 迭代 \\4")},
        {QRegularExpression(QStringLiteral("^RMS residual (.*) \\| DOF (\\d+) \\| Unknowns (\\d+)$")),
         QStringLiteral("RMS 残差 \\1 | 自由度 \\2 | 未知量 \\3")},
        {QRegularExpression(QStringLiteral("^RMS residual (.*) \\| Lambda (.*)$")),
         QStringLiteral("RMS 残差 \\1 | 阻尼因子 \\2")},
        {QRegularExpression(QStringLiteral("^dL (.*) \\| target length (.*) \\| RMS residual (.*)$")),
         QStringLiteral("dL \\1 | 目标长度 \\2 | RMS 残差 \\3")},
        {QRegularExpression(QStringLiteral("^Initial lambda rank (\\d+)/(\\d+) \\| rel residual (.*)$")),
         QStringLiteral("初始乘子秩 \\1/\\2 | 相对残差 \\3")},
        {QRegularExpression(QStringLiteral("^Estimated \\| rank (\\d+)/(\\d+) \\| rel residual (.*) \\| lambda norm (.*)$")),
         QStringLiteral("已估计 | 秩 \\1/\\2 | 相对残差 \\3 | 乘子范数 \\4")},
        {QRegularExpression(QStringLiteral("^Rank (\\d+)/(\\d+) \\| rel residual (.*) \\| lambda norm (.*)$")),
         QStringLiteral("秩 \\1/\\2 | 相对残差 \\3 | 乘子范数 \\4")},
        {QRegularExpression(QStringLiteral("^Nullity (\\d+) \\| Rank (\\d+) \\| Constraint rank (\\d+)$")),
         QStringLiteral("零空间维数 \\1 | 秩 \\2 | 约束秩 \\3")},
        {QRegularExpression(QStringLiteral("^Updated (\\d+) \\| type0->type1 (\\d+) \\| constraint norm (.*)$")),
         QStringLiteral("更新 \\1 | type0 转 type1 \\2 | 约束范数 \\3")},
        {QRegularExpression(QStringLiteral("^RMS residual (.*) \\| baseline updated (\\d+)$")),
         QStringLiteral("RMS 残差 \\1 | 已更新基准 \\2")},
        {QRegularExpression(QStringLiteral("^Exit flag (-?\\d+) \\| RMS residual (.*)$")),
         QStringLiteral("退出标志 \\1 | RMS 残差 \\2")},
        {QRegularExpression(QStringLiteral("^Completed (\\d+)/(\\d+) steps \\| RMS residual (.*)$")),
         QStringLiteral("已完成 \\1/\\2 步 | RMS 残差 \\3")},
        {QRegularExpression(QStringLiteral("^Target (.*) \\| steps (\\d+)/(\\d+)$")),
         QStringLiteral("目标 \\1 | 步骤 \\2/\\3")},
        {QRegularExpression(QStringLiteral("^Tasks (\\d+) \\| Completed (\\d+) \\| Failed (\\d+) \\| Skipped (\\d+)$")),
         QStringLiteral("任务 \\1 | 已完成 \\2 | 失败 \\3 | 已跳过 \\4")},
        {QRegularExpression(QStringLiteral("^Tasks (\\d+) \\| Completed (\\d+) \\| Running (\\d+) \\| Failed (\\d+)$")),
         QStringLiteral("任务 \\1 | 已完成 \\2 | 运行中 \\3 | 失败 \\4")},
        {QRegularExpression(QStringLiteral("^Joints (\\d+) \\| Elements (\\d+) \\| Loads (\\d+) \\| Constraints (\\d+)$")),
         QStringLiteral("节点 \\1 | 单元 \\2 | 荷载 \\3 | 约束 \\4")},
        {QRegularExpression(QStringLiteral("^Initial guess \\| rank (\\d+)/(\\d+) \\| rel residual (.*) \\| norm (.*)$")),
         QStringLiteral("初始值 | 秩 \\1/\\2 | 相对残差 \\3 | 范数 \\4")},
        // Topology finding run message, translated piece by piece (it is split at " | ").
        {QRegularExpression(QStringLiteral("^Topology finding completed$")), QStringLiteral("拓扑寻找完成")},
        {QRegularExpression(QStringLiteral("^(\\d+) / (\\d+) members \\((\\d+) cables\\)$")),
         QStringLiteral("新增 \\1 根构件（索 \\3）/ 候选 \\2")},
        {QRegularExpression(QStringLiteral("^minimal \\(MILP optimal\\)$")), QStringLiteral("已证明构件最少")},
        {QRegularExpression(QStringLiteral("^MILP stopped early, not proven minimal$")),
         QStringLiteral("MILP 提前停止，未证明最少")},
        {QRegularExpression(QStringLiteral("^LP heuristic$")), QStringLiteral("启发式结果（未运行 MILP）")},
        {QRegularExpression(QStringLiteral("^optimal for the selected objectives \\(MILP\\)$")),
         QStringLiteral("已证明所选目标最优")},
        {QRegularExpression(QStringLiteral("^MILP stopped early, not proven optimal$")),
         QStringLiteral("MILP 提前停止，未证明最优")},
        {QRegularExpression(QStringLiteral("^direction coverage (.+)$")), QStringLiteral("方向覆盖 \\1")},
        {QRegularExpression(QStringLiteral("^direction uniformity (.+)$")), QStringLiteral("方向均匀性 \\1")},
        {QRegularExpression(QStringLiteral("^self-stress (\\d+)$")), QStringLiteral("自应力 \\1")},
        {QRegularExpression(QStringLiteral("^mechanisms (\\d+)$")), QStringLiteral("机构 \\1")},
        {QRegularExpression(QStringLiteral("^force ratio (.+)$")), QStringLiteral("内力比 \\1")},
        {QRegularExpression(QStringLiteral("^min eigenvalue (.+)$")), QStringLiteral("最小特征值 \\1")},
        {QRegularExpression(QStringLiteral("^kept (\\d+) struts, (\\d+) cables$")), QStringLiteral("保留撑杆 \\1、索 \\2")},
        {QRegularExpression(QStringLiteral("^warning: weakest kept strut carries (.+) of the largest cable force, below the force band$")),
         QStringLiteral("警告：最弱的保留撑杆压力只有最大索力的 \\1，低于内力带")},
        {QRegularExpression(QStringLiteral("^symmetry order (\\d+): (\\d+) rotations, (\\d+) reflections, main axis C(\\d+), (\\d+) member orbits, anchors snapped by up to (.+)$")),
         QStringLiteral("对称群阶 \\1（\\2 个旋转、\\3 个镜像，主轴 C\\4），\\5 个构件轨道，锚点对称化最大移动 \\6")},
        {QRegularExpression(QStringLiteral("^symmetry order (\\d+): (\\d+) rotations, (\\d+) reflections, (\\d+) member orbits, anchors snapped by up to (.+)$")),
         QStringLiteral("对称群阶 \\1（\\2 个旋转、\\3 个镜像），\\4 个构件轨道，锚点对称化最大移动 \\5")},
        {QRegularExpression(QStringLiteral("^no symmetry detected$")), QStringLiteral("未识别到对称性")},
        {QRegularExpression(QStringLiteral("^solver check: stable \\(min eigenvalue (.+)\\)$")),
         QStringLiteral("求解器校核：稳定（最小特征值 \\1）")},
        {QRegularExpression(QStringLiteral("^solver check: unstable \\(min eigenvalue (.+)\\)$")),
         QStringLiteral("求解器校核：不稳定（最小特征值 \\1）")},
        {QRegularExpression(QStringLiteral("^solver check skipped: (.+)$")), QStringLiteral("求解器校核未完成：\\1")},
        {QRegularExpression(QStringLiteral("^Candidates (\\d+) \\| Growth (\\d+) \\| Prune (\\d+) \\| Final members (\\d+)$")),
         QStringLiteral("候选 \\1 | 生长 \\2 | 剪枝 \\3 | 最终单元 \\4")},
        {QRegularExpression(QStringLiteral("^Self-stress modes (\\d+) \\| has mode (yes|no)$")),
         QStringLiteral("自应力模态 \\1 | 存在模态 \\2")},
        {QRegularExpression(QStringLiteral("^Members (\\d+) \\| Effective (\\d+) \\| Rank (\\d+) \\| Nullity (\\d+) \\| Constraint rank (\\d+)$")),
         QStringLiteral("单元 \\1 | 有效 \\2 | 秩 \\3 | 零空间维数 \\4 | 约束秩 \\5")},
        {QRegularExpression(QStringLiteral("^Force opt \\| updated (\\d+) \\| lambda norm (.*)$")),
         QStringLiteral("内力优化 | 更新 \\1 | 拉格朗日乘子范数 \\2")},
        {QRegularExpression(QStringLiteral("^Min eig (.*) \\| Nullity (\\d+) \\| (.*)$")),
         QStringLiteral("最小特征值 \\1 | 零空间维数 \\2 | \\3")},
        {QRegularExpression(QStringLiteral("^Mode (\\d+)$")), QStringLiteral("模态 \\1")},
        {QRegularExpression(QStringLiteral("^Mode (\\d+) \\| (.*)$")), QStringLiteral("模态 \\1 | \\2")},
        {QRegularExpression(QStringLiteral("^No task yet\\. Click Static or Drive to add one\\.$")),
         QStringLiteral("暂无任务。点击静力或驱动添加任务。")},
        {QRegularExpression(QStringLiteral("^Optional step\\. Run it or skip it\\.$")),
         QStringLiteral("可选步骤，可运行也可跳过。")},
        {QRegularExpression(QStringLiteral("^No self-stress mode$")), QStringLiteral("无自应力模态")},
        {QRegularExpression(QStringLiteral("^No stability mode$")), QStringLiteral("无稳定模态")},
        {QRegularExpression(QStringLiteral("^Run Equilibrium first\\.$")), QStringLiteral("请先运行平衡求解。")},
        {QRegularExpression(QStringLiteral("^driven_step_group_(\\d+)$")), QStringLiteral("驱动第 \\1 步")},
        {QRegularExpression(QStringLiteral("^driven_step_shape_(\\d+)$")), QStringLiteral("驱动第 \\1 步形状")},
        {QRegularExpression(QStringLiteral("^driven_step_force_(\\d+)$")), QStringLiteral("驱动第 \\1 步内力")},
        {QRegularExpression(QStringLiteral("^static_step_group_(\\d+)$")), QStringLiteral("静力第 \\1 步")},
        {QRegularExpression(QStringLiteral("^static_step_displacement_(\\d+)$")), QStringLiteral("静力第 \\1 步位移")},
        {QRegularExpression(QStringLiteral("^static_step_force_(\\d+)$")), QStringLiteral("静力第 \\1 步内力")},
        {QRegularExpression(QStringLiteral("^topology_stage_(\\d+)$")), QStringLiteral("拓扑后处理第 \\1 阶段")},
        {QRegularExpression(QStringLiteral("^forcefinding_mode_(\\d+)$")), QStringLiteral("自应力模态 \\1")},
        {QRegularExpression(QStringLiteral("^stability_mode_(\\d+)$")), QStringLiteral("稳定模态 \\1")},
        {QRegularExpression(QStringLiteral("^applyprestress_force$")), QStringLiteral("优化后内力")},
        {QRegularExpression(QStringLiteral("^applyprestress_constraint$")), QStringLiteral("约束力")},
        {QRegularExpression(QStringLiteral("^Step (\\d+) \\| ordered growth start \\| cand (\\d+) \\| elem (\\d+)$")),
         QStringLiteral("第 \\1 步 | 有序生长开始 | 候选 \\2 | 单元 \\3")},
        {QRegularExpression(QStringLiteral("^Step (\\d+) \\| ordered growth \\| cand (\\d+) \\| elem (\\d+)$")),
         QStringLiteral("第 \\1 步 | 有序生长 | 候选 \\2 | 单元 \\3")},
        {QRegularExpression(QStringLiteral("^Step (\\d+) \\| extra growth \\| cand (\\d+) \\| elem (\\d+)$")),
         QStringLiteral("第 \\1 步 | 额外生长 | 候选 \\2 | 单元 \\3")},
        {QRegularExpression(QStringLiteral("^Step (\\d+) \\| prestress base \\| elems (\\d+)$")),
         QStringLiteral("第 \\1 步 | 预应力基准 | 单元 \\2")},
        {QRegularExpression(QStringLiteral("^Step (\\d+) \\| prune remove \\| cand (\\d+) \\| elem (\\d+)$")),
         QStringLiteral("第 \\1 步 | 剪枝删除 | 候选 \\2 | 单元 \\3")},
        {QRegularExpression(QStringLiteral("^Step (\\d+) \\| compression refine \\| swap out (\\d+) in (\\d+)$")),
         QStringLiteral("第 \\1 步 | 压杆优化 | 替换 \\2 为 \\3")},
        {QRegularExpression(QStringLiteral("^Step (\\d+) \\| compression refine \\| remove (\\d+)$")),
         QStringLiteral("第 \\1 步 | 压杆优化 | 删除 \\2")},
        {QRegularExpression(QStringLiteral("^Step (\\d+) \\| tension refine \\| swap out (\\d+) in (\\d+)$")),
         QStringLiteral("第 \\1 步 | 拉索优化 | 替换 \\2 为 \\3")},
        {QRegularExpression(QStringLiteral("^Step (\\d+) \\| tension refine \\| remove (\\d+)$")),
         QStringLiteral("第 \\1 步 | 拉索优化 | 删除 \\2")},
        {QRegularExpression(QStringLiteral("^Step (\\d+) \\| topology step$")), QStringLiteral("第 \\1 步 | 拓扑步骤")},
        {QRegularExpression(QStringLiteral("^Completed steps (\\d+)/(\\d+)$")), QStringLiteral("完成步数 \\1/\\2")},
        {QRegularExpression(QStringLiteral("^Stage: (.*)$")), QStringLiteral("阶段: \\1")},
        {QRegularExpression(QStringLiteral("^Phase: (.*)$")), QStringLiteral("阶段: \\1")},
        {QRegularExpression(QStringLiteral("^Phase: (.*) \\| Elements (\\d+)$")),
         QStringLiteral("阶段: \\1 | 单元数量 \\2")},
        {QRegularExpression(QStringLiteral("^Phase: (.*) \\| Elements (\\d+) \\| Objective (.*)$")),
         QStringLiteral("阶段: \\1 | 单元数量 \\2 | 目标函数 \\3")},
        {QRegularExpression(QStringLiteral("^Driven simulation \\| Step (\\d+)/(\\d+) \\| delta L (.*)$")),
         QStringLiteral("驱动模拟 | 第 \\1/\\2 步 | delta L \\3")},
        {QRegularExpression(QStringLiteral("^Driven simulation step (\\d+)/(\\d+) completed\\.$")),
         QStringLiteral("驱动模拟第 \\1/\\2 步完成。")},
        {QRegularExpression(QStringLiteral("^Driven simulation did not converge at step (\\d+)/(\\d+)\\. RMS residual (.*)\\.$")),
         QStringLiteral("驱动模拟在第 \\1/\\2 步未收敛，RMS 残差 \\3。")},
        {QRegularExpression(QStringLiteral("^Failed to build driven-step preview model: (.*)$")),
         QStringLiteral("生成驱动步预览模型失败: \\1")},
        {QRegularExpression(QStringLiteral("^Driven simulation completed\\.$")),
         QStringLiteral("驱动模拟完成。")},
        {QRegularExpression(QStringLiteral("^Driven (.*) \\| steps (\\d+) \\| RMS residual (.*)$")),
         QStringLiteral("驱动 \\1 | 步数 \\2 | RMS 残差 \\3")},
        {QRegularExpression(QStringLiteral("^Driven simulation completed \\| (.*) \\| steps (\\d+)$")),
         QStringLiteral("驱动模拟完成 | \\1 | 步数 \\2")},
        {QRegularExpression(QStringLiteral("^Driven element (\\d+) added\\. Continue picking, or press Esc to stop picking\\.$")),
         QStringLiteral("已添加驱动单元 \\1。可继续点选，或按 Esc 停止点选。")},
        {QRegularExpression(QStringLiteral("^STL import failed: (.*)$")),
         QStringLiteral("STL 导入失败: \\1")},
        {QRegularExpression(QStringLiteral("^The STL contains (\\d+) vertices, exceeding the current limit of (\\d+)\\.$")),
         QStringLiteral("STL 包含 \\1 个顶点，超过当前限制 \\2。")},
        {QRegularExpression(QStringLiteral("^Auto grouping completed: (\\d+) groups for (.*)\\.$")),
         QStringLiteral("自动分组完成: \\1 组，目标 \\2。")},
        {QRegularExpression(QStringLiteral("^Project created: (.*) \\| (.*)$")),
         QStringLiteral("项目已创建: \\1 | \\2")},
        {QRegularExpression(QStringLiteral("^Model imported: (.*)$")),
         QStringLiteral("模型已导入: \\1")},
        {QRegularExpression(QStringLiteral("^Model exported: (.*)$")),
         QStringLiteral("模型已导出: \\1")},
        {QRegularExpression(QStringLiteral("^Saving project: (.*)\\.\\.\\.$")),
         QStringLiteral("正在保存项目: \\1...")},
        {QRegularExpression(QStringLiteral("^Replaced (\\d+) cable element\\(s\\) with (\\d+) cable child element\\(s\\)\\. Each original span was divided into (\\d+) segment\\(s\\); original continuous-cable sliding nodes were preserved\\.\\nSkipped (\\d+) selected item\\(s\\) that were not valid cable elements\\.$")),
         QStringLiteral("已将 \\1 个索单元替换为 \\2 个子索单元。每段原索被分割为 \\3 段，并保留原连续索滑动节点两侧的可滑移关系。已跳过 \\4 个不是有效索单元的选中项。")},
        {QRegularExpression(QStringLiteral("^Replaced (\\d+) cable element\\(s\\) with (\\d+) cable child element\\(s\\)\\. Each original span was divided into (\\d+) segment\\(s\\); original continuous-cable sliding nodes were preserved\\.$")),
         QStringLiteral("已将 \\1 个索单元替换为 \\2 个子索单元。每段原索被分割为 \\3 段，并保留原连续索滑动节点两侧的可滑移关系。")},
        {QRegularExpression(QStringLiteral("^Skipped (\\d+) selected item\\(s\\) that were not valid cable elements\\.$")),
         QStringLiteral("已跳过 \\1 个不是有效索单元的选中项。")},
        {QRegularExpression(QStringLiteral("^Membrane patch created: (\\d+) membrane triangles, (\\d+) generated nodes, (\\d+) boundary line segments\\.$")),
         QStringLiteral("膜片已创建: \\1 个膜三角形，\\2 个生成节点，\\3 个边界线段。")},
        {QRegularExpression(QStringLiteral("^Updated (\\d+) membrane element\\(s\\)\\. (\\d+) membrane element\\(s\\) could not be updated\\.$")),
         QStringLiteral("已更新 \\1 个膜单元。\\2 个膜单元无法更新。")},
        {QRegularExpression(QStringLiteral("^Updated (\\d+) element\\(s\\)\\. (\\d+) element\\(s\\) could not be updated, usually because multi-node elements cannot be changed to a strut\\.$")),
         QStringLiteral("已更新 \\1 个单元。\\2 个单元无法更新，通常是因为多节点单元不能改为杆。")},
        {QRegularExpression(QStringLiteral("^Load factor of (.*)$")),
         QStringLiteral("\\1 的荷载系数")},
        {QRegularExpression(QStringLiteral("^Create project failed: (.*)$")),
         QStringLiteral("创建项目失败: \\1")},
        {QRegularExpression(QStringLiteral("^Project create failed: (.*)$")),
         QStringLiteral("项目创建失败: \\1")},
        {QRegularExpression(QStringLiteral("^Project import failed: (.*)$")),
         QStringLiteral("项目导入失败: \\1")},
        {QRegularExpression(QStringLiteral("^Model import failed: (.*)$")),
         QStringLiteral("模型导入失败: \\1")},
        {QRegularExpression(QStringLiteral("^Model export failed: (.*)$")),
         QStringLiteral("模型导出失败: \\1")},
        {QRegularExpression(QStringLiteral("^Save failed: (.*)$")),
         QStringLiteral("保存失败: \\1")},
        {QRegularExpression(QStringLiteral("^Project save failed: (.*)$")),
         QStringLiteral("项目保存失败: \\1")},
        {QRegularExpression(QStringLiteral("^Static solve failed: (.*)$")),
         QStringLiteral("静力求解失败: \\1")},
        {QRegularExpression(QStringLiteral("^Equilibrium confirmation failed: (.*)$")),
         QStringLiteral("平衡确认失败: \\1")},
        {QRegularExpression(QStringLiteral("^Equilibrium confirmation did not converge\\.\\n(.*)$")),
         QStringLiteral("平衡确认未收敛。\\n\\1")},
        {QRegularExpression(QStringLiteral("^Applying the equilibrium result failed: (.*)$")),
         QStringLiteral("写入平衡求解结果失败: \\1")},
        {QRegularExpression(QStringLiteral("^Applying result failed$")),
         QStringLiteral("写入结果失败")},
        {QRegularExpression(QStringLiteral("^Updating design baseline failed$")),
         QStringLiteral("更新设计基准失败")},
        {QRegularExpression(QStringLiteral("^Static analysis did not converge\\.\\n(.*)$")),
         QStringLiteral("静力分析未收敛。\\n\\1")},
        {QRegularExpression(QStringLiteral("^Static analysis completed$")),
         QStringLiteral("静力分析完成")},
        {QRegularExpression(QStringLiteral("^Static analysis completed \\| (\\d+)/(\\d+) steps$")),
         QStringLiteral("静力分析完成 | \\1/\\2 步")},
        {QRegularExpression(QStringLiteral("^Static analysis completed \\| RMS residual (.*)$")),
         QStringLiteral("静力分析完成 | RMS 残差 \\1")},
        {QRegularExpression(QStringLiteral("^Driven simulation failed: (.*)$")),
         QStringLiteral("驱动模拟失败: \\1")},
        {QRegularExpression(QStringLiteral("^Form-finding failed: (.*)$")),
         QStringLiteral("找形失败: \\1")},
        {QRegularExpression(QStringLiteral("^Form-finding did not converge\\.\\n(.*)$")),
         QStringLiteral("找形未收敛。\\n\\1")},
        {QRegularExpression(QStringLiteral("^Self-stress solve failed: (.*)$")),
         QStringLiteral("自应力求解失败: \\1")},
        {QRegularExpression(QStringLiteral("^Topology finding failed: (.*)$")),
         QStringLiteral("拓扑寻找失败: \\1")},
        {QRegularExpression(QStringLiteral("^Force optimization failed: (.*)$")),
         QStringLiteral("内力优化失败: \\1")},
        {QRegularExpression(QStringLiteral("^Stability analysis failed: (.*)$")),
         QStringLiteral("稳定性分析失败: \\1")},
        {QRegularExpression(QStringLiteral("^Initial Lagrange estimation failed: (.*)$")),
         QStringLiteral("初始拉格朗日乘子估计失败: \\1")},
        {QRegularExpression(QStringLiteral("^The selected (.*) design workflow is incomplete\\. Please complete the design step first\\.$")),
         QStringLiteral("所选 \\1 设计流程尚未完成。请先完成设计步骤。")},
        {QRegularExpression(QStringLiteral("^The selected (.*) base form-finding task is unavailable\\. Please reselect it\\.$")),
         QStringLiteral("所选 \\1 基准找形任务不可用。请重新选择。")},
        {QRegularExpression(QStringLiteral("^Result rebase skipped after solve: (.*)$")),
         QStringLiteral("求解后结果重映射已跳过: \\1")},
        {QRegularExpression(QStringLiteral("^Applying the form-finding result failed: (.*)$")),
         QStringLiteral("写入找形结果失败: \\1")},
        {QRegularExpression(QStringLiteral("^Creating the design baseline failed: (.*)$")),
         QStringLiteral("创建设计基准失败: \\1")},
        {QRegularExpression(QStringLiteral("^Updating the design baseline failed: (.*)$")),
         QStringLiteral("更新设计基准失败: \\1")},
        {QRegularExpression(QStringLiteral("^Element (\\d+) has an invalid current length\\.$")),
         QStringLiteral("单元 \\1 当前长度无效。")},
        {QRegularExpression(QStringLiteral("^Element (\\d+) has an invalid membrane reference metric\\.$")),
         QStringLiteral("膜单元 \\1 的参考度量无效。")},
        {QRegularExpression(QStringLiteral("^Failed to update design baseline for element (\\d+)\\.$")),
         QStringLiteral("更新单元 \\1 的设计基准失败。")},
        {QRegularExpression(QStringLiteral("^Failed to update design baseline for membrane element (\\d+)\\.$")),
         QStringLiteral("更新膜单元 \\1 的设计基准失败。")},
        {QRegularExpression(QStringLiteral("^Boundary element (\\d+) does not exist\\.$")),
         QStringLiteral("边界单元 \\1 不存在。")},
        {QRegularExpression(QStringLiteral("^Boundary element (\\d+) is not a valid line element\\.$")),
         QStringLiteral("边界单元 \\1 不是有效线单元。")},
        {QRegularExpression(QStringLiteral("^A spherical joint requires exactly 2 subnodes\\.$")),
         QStringLiteral("球铰需要恰好 2 个子节点。")},
        {QRegularExpression(QStringLiteral("^A spherical joint must use two different subnodes\\.$")),
         QStringLiteral("球铰必须使用两个不同子节点。")},
        {QRegularExpression(QStringLiteral("^A spherical joint must connect two different generalized nodes\\.$")),
         QStringLiteral("球铰必须连接两个不同广义节点。")},
        {QRegularExpression(QStringLiteral("^A revolute joint requires exactly 4 subnodes\\.$")),
         QStringLiteral("转动副需要恰好 4 个子节点。")},
        {QRegularExpression(QStringLiteral("^A revolute joint must use four different subnodes\\.$")),
         QStringLiteral("转动副必须使用四个不同子节点。")},
        {QRegularExpression(QStringLiteral("^A revolute joint must connect two different generalized nodes\\.$")),
         QStringLiteral("转动副必须连接两个不同广义节点。")},
        {QRegularExpression(QStringLiteral("^A cylindrical joint requires exactly 4 subnodes\\.$")),
         QStringLiteral("圆柱副需要恰好 4 个子节点。")},
        {QRegularExpression(QStringLiteral("^A cylindrical joint must use four different subnodes\\.$")),
         QStringLiteral("圆柱副必须使用四个不同子节点。")},
        {QRegularExpression(QStringLiteral("^A cylindrical joint must connect two different generalized nodes\\.$")),
         QStringLiteral("圆柱副必须连接两个不同广义节点。")},
        {QRegularExpression(QStringLiteral("^A prismatic joint requires exactly 7 subnodes\\.$")),
         QStringLiteral("移动副需要恰好 7 个子节点。")},
        {QRegularExpression(QStringLiteral("^A prismatic joint must use seven different subnodes\\.$")),
         QStringLiteral("移动副必须使用七个不同子节点。")},
        {QRegularExpression(QStringLiteral("^A prismatic joint must connect two different generalized nodes\\.$")),
         QStringLiteral("移动副必须连接两个不同广义节点。")},
        {QRegularExpression(QStringLiteral("^(A1 and A2|B1 and B2) must belong to the same generalized node\\.$")),
         QStringLiteral("\\1 必须属于同一个广义节点。")},
        {QRegularExpression(QStringLiteral("^A1, A2, and A3 must belong to the same generalized node\\.$")),
         QStringLiteral("A1、A2 和 A3 必须属于同一个广义节点。")},
        {QRegularExpression(QStringLiteral("^B1, B2, B3, and B4 must belong to the same generalized node\\.$")),
         QStringLiteral("B1、B2、B3 和 B4 必须属于同一个广义节点。")},
        {QRegularExpression(QStringLiteral("^Revolute axis definition cannot use coincident points\\.$")),
         QStringLiteral("转动副轴线定义不能使用重合点。")},
        {QRegularExpression(QStringLiteral("^Cylindrical axis definition cannot use coincident points\\.$")),
         QStringLiteral("圆柱副轴线定义不能使用重合点。")},
        {QRegularExpression(QStringLiteral("^Prismatic primary axis definition cannot use coincident points\\.$")),
         QStringLiteral("移动副主轴定义不能使用重合点。")},
        {QRegularExpression(QStringLiteral("^Prismatic guide-line definition cannot use coincident points\\.$")),
         QStringLiteral("移动副导向线定义不能使用重合点。")},
        {QRegularExpression(QStringLiteral("^Driven (.*) \\| completed steps (\\d+)/(\\d+)$")),
         QStringLiteral("驱动 \\1 | 完成步数 \\2/\\3")},
        {QRegularExpression(QStringLiteral("^Subnode (\\d+) displacement \\((.*)\\)$")),
         QStringLiteral("子节点 \\1 位移 (\\2)")},
        {QRegularExpression(QStringLiteral("^Element (\\d+) force$")), QStringLiteral("单元 \\1 内力")},
        {QRegularExpression(QStringLiteral("^Status: (.*)$")), QStringLiteral("状态: \\1")},
        {QRegularExpression(QStringLiteral("^Summary: (.*)$")), QStringLiteral("摘要: \\1")},
        {QRegularExpression(QStringLiteral("^Iteration (\\d+)$")), QStringLiteral("迭代 \\1")},
        {QRegularExpression(QStringLiteral("^Driven step (\\d+)/(\\d+)$")), QStringLiteral("驱动步 \\1/\\2")},
        {QRegularExpression(QStringLiteral("^Static step (\\d+)/(\\d+)$")), QStringLiteral("静力步 \\1/\\2")},
        {QRegularExpression(QStringLiteral("^(\\d+) node\\(s\\)$")), QStringLiteral("\\1 个节点")},
        {QRegularExpression(QStringLiteral("^(\\d+) subnode\\(s\\)$")), QStringLiteral("\\1 个子节点")},
        {QRegularExpression(QStringLiteral("^(\\d+) node group\\(s\\)$")), QStringLiteral("\\1 个节点分组")},
        {QRegularExpression(QStringLiteral("^(\\d+) element\\(s\\)$")), QStringLiteral("\\1 个单元")},
        {QRegularExpression(QStringLiteral("^(\\d+) membrane\\(s\\)$")), QStringLiteral("\\1 个膜单元")},
        {QRegularExpression(QStringLiteral("^(\\d+) element group\\(s\\)$")), QStringLiteral("\\1 个单元分组")},
        {QRegularExpression(QStringLiteral("^(\\d+) load group\\(s\\)$")), QStringLiteral("\\1 个荷载组")},
        {QRegularExpression(QStringLiteral("^(\\d+) load\\(s\\)$")), QStringLiteral("\\1 个荷载")},
        {QRegularExpression(QStringLiteral("^(\\d+) constraint\\(s\\)$")), QStringLiteral("\\1 个约束")},
        {QRegularExpression(QStringLiteral("^elements: (\\d+)$")), QStringLiteral("单元: \\1")},
        {QRegularExpression(QStringLiteral("^Selected element\\(s\\): (\\d+)$")), QStringLiteral("已选单元: \\1")},
        {QRegularExpression(QStringLiteral("^Selected element group: (.*)$")), QStringLiteral("已选单元分组: \\1")},
        {QRegularExpression(QStringLiteral("^Selected element groups: (\\d+) \\| (.*)$")), QStringLiteral("已选单元分组: \\1 | \\2")},
        {QRegularExpression(QStringLiteral("^Selected load$")), QStringLiteral("已选荷载")},
        {QRegularExpression(QStringLiteral("^Selected loads: (\\d+)$")), QStringLiteral("已选荷载: \\1")},
        {QRegularExpression(QStringLiteral("^Selected constraint$")), QStringLiteral("已选约束")},
        {QRegularExpression(QStringLiteral("^Selected constraints: (\\d+)$")), QStringLiteral("已选约束: \\1")},
        {QRegularExpression(QStringLiteral("^Selected components: (\\d+)$")), QStringLiteral("已选对象: \\1")},
        {QRegularExpression(QStringLiteral("^Selected node: (.*)$")), QStringLiteral("已选节点: \\1")},
        {QRegularExpression(QStringLiteral("^Selected nodes: (\\d+)$")), QStringLiteral("已选节点: \\1")},
        {QRegularExpression(QStringLiteral("^Selected subnodes: (\\d+)$")), QStringLiteral("已选子节点: \\1")},
        {QRegularExpression(QStringLiteral("^Selected (.*)$")), QStringLiteral("已选 \\1")},
    };

    for (const auto& pattern : patterns) {
        if (pattern.first.match(text).hasMatch()) {
            text.replace(pattern.first, pattern.second);
            break;
        }
    }
    text.replace(QStringLiteral("open"), QStringLiteral("打开"));
    text.replace(QStringLiteral("closed"), QStringLiteral("闭合"));
    return text;
}

QString translateMultiline(const QString& text) {
    if (!text.contains(QLatin1Char('\n'))) {
        return gt::ui::zhText(text);
    }

    QStringList lines = text.split(QLatin1Char('\n'));
    for (QString& line : lines) {
        line = gt::ui::zhText(line);
    }
    return lines.join(QLatin1Char('\n'));
}

// Legacy widgets include labels that arrive through factories, designer data and
// menus. Translate only their display strings. Never write through an item model
// or a text editor (both can hold user data and feed the solver).
void translateEnglishWidget(QWidget* widget) {
    if (!widget || widget->objectName() == QStringLiteral("languageButton")) return;
    const auto set = [](const QString& original, auto setter) {
        if (original.isEmpty()) return;
        const QString translated = gt::ui::displayText(original);
        if (original != translated) setter(translated);
    };
    set(widget->windowTitle(), [widget](const QString& t) { widget->setWindowTitle(t); });
    set(widget->toolTip(), [widget](const QString& t) { widget->setToolTip(t); });
    set(widget->statusTip(), [widget](const QString& t) { widget->setStatusTip(t); });
    set(widget->accessibleName(), [widget](const QString& t) { widget->setAccessibleName(t); });
    if (auto* button = qobject_cast<QAbstractButton*>(widget)) {
        set(button->text(), [button](const QString& t) { button->setText(t); });
    } else if (auto* label = qobject_cast<QLabel*>(widget)) {
        set(label->text(), [label](const QString& t) { label->setText(t); });
    } else if (auto* edit = qobject_cast<QLineEdit*>(widget)) {
        set(edit->placeholderText(), [edit](const QString& t) { edit->setPlaceholderText(t); });
    } else if (auto* box = qobject_cast<QGroupBox*>(widget)) {
        set(box->title(), [box](const QString& t) { box->setTitle(t); });
    } else if (auto* tabs = qobject_cast<QTabWidget*>(widget)) {
        for (int i = 0; i < tabs->count(); ++i) {
            set(tabs->tabText(i), [tabs,i](const QString& t) { tabs->setTabText(i,t); });
            set(tabs->tabToolTip(i), [tabs,i](const QString& t) { tabs->setTabToolTip(i,t); });
        }
    } else if (auto* menu = qobject_cast<QMenu*>(widget)) {
        for (auto* action : menu->actions()) {
            set(action->text(), [action](const QString& t) { action->setText(t); });
            set(action->toolTip(), [action](const QString& t) { action->setToolTip(t); });
        }
    }
}


class ChineseLocalizationFilter : public QObject {
public:
    using QObject::QObject;

protected:
    bool eventFilter(QObject* watched, QEvent* event) override {
        if (event != nullptr
            && (event->type() == QEvent::Show
                || event->type() == QEvent::Polish
                || event->type() == QEvent::LanguageChange)) {
            if (auto* widget = qobject_cast<QWidget*>(watched)) {
                if (gt::ui::isEnglish()) translateEnglishWidget(widget);
                else gt::ui::localizeWidgetTree(widget);
            }
        }
        return QObject::eventFilter(watched, event);
    }
};

void localizeButtonBox(QDialogButtonBox* box) {
    if (box == nullptr) {
        return;
    }
    const QList<QAbstractButton*> buttons = box->buttons();
    for (QAbstractButton* button : buttons) {
        if (button == nullptr) {
            continue;
        }
        button->setText(gt::ui::zhText(button->text()));
        button->setToolTip(gt::ui::zhText(button->toolTip()));
    }
}

} // namespace

namespace gt::ui {

QString zhText(const QString& text) {
    if (isEnglish()) return displayText(text);
    if (text.isEmpty()) {
        return text;
    }
    QString normalized = text;
    normalized.replace(QStringLiteral("&&"), QStringLiteral("\u0001"));
    normalized.remove(QStringLiteral("&"));
    normalized.replace(QStringLiteral("\u0001"), QStringLiteral("&"));
    const auto& map = dictionary();
    const auto it = map.find(normalized);
    if (it != map.end()) {
        return it->second;
    }

    QString translated = normalized;
    translated.replace(QStringLiteral(" (auto)"), QStringLiteral(" (自动)"));
    translated = translatePattern(translated);

    const QStringList separators = {
        QStringLiteral(": "),
        QStringLiteral(" | "),
        QStringLiteral(" - "),
        QStringLiteral(", ")
    };
    for (const QString& sep : separators) {
        if (translated.contains(sep)) {
            QStringList parts = translated.split(sep);
            bool changed = false;
            for (QString& part : parts) {
                QString newPart = translateToken(part);
                if (newPart == part) {
                    newPart = translatePattern(part);
                }
                changed = changed || newPart != part;
                part = newPart;
            }
            if (changed) {
                translated = parts.join(sep);
            }
        }
    }
    return translated;
}

void installChineseLocalization(QCoreApplication& app) {
    static ChineseLocalizationFilter* filter = nullptr;
    if (filter == nullptr) {
        filter = new ChineseLocalizationFilter(&app);
        app.installEventFilter(filter);
    }
}

void localizeTreeItem(QTreeWidgetItem* item) {
    if (isEnglish()) return;
    if (item == nullptr) {
        return;
    }
    for (int col = 0; col < item->columnCount(); ++col) {
        item->setText(col, zhText(item->text(col)));
    }
    for (int idx = 0; idx < item->childCount(); ++idx) {
        localizeTreeItem(item->child(idx));
    }
}

void localizeTreeWidget(QTreeWidget* tree) {
    if (isEnglish()) return;
    if (tree == nullptr) {
        return;
    }
    for (int col = 0; col < tree->columnCount(); ++col) {
        tree->headerItem()->setText(col, zhText(tree->headerItem()->text(col)));
    }
    for (int idx = 0; idx < tree->topLevelItemCount(); ++idx) {
        localizeTreeItem(tree->topLevelItem(idx));
    }
}

void localizeWidgetTree(QWidget* root) {
    if (isEnglish()) return;
    if (root == nullptr || root->property("_gtChineseLocalizing").toBool()) {
        return;
    }
    root->setProperty("_gtChineseLocalizing", true);

    auto localizeOne = [](QWidget* widget) {
        if (widget == nullptr) {
            return;
        }
        widget->setWindowTitle(gt::ui::zhText(widget->windowTitle()));
        widget->setToolTip(gt::ui::zhText(widget->toolTip()));
        widget->setStatusTip(gt::ui::zhText(widget->statusTip()));

        if (auto* label = qobject_cast<QLabel*>(widget)) {
            label->setText(translateMultiline(label->text()));
        }
        if (auto* button = qobject_cast<QAbstractButton*>(widget)) {
            button->setText(gt::ui::zhText(button->text()));
        }
        if (auto* messageBox = qobject_cast<QMessageBox*>(widget)) {
            messageBox->setText(translateMultiline(messageBox->text()));
            messageBox->setInformativeText(translateMultiline(messageBox->informativeText()));
            messageBox->setDetailedText(translateMultiline(messageBox->detailedText()));
            const QList<QAbstractButton*> buttons = messageBox->buttons();
            for (QAbstractButton* button : buttons) {
                if (button != nullptr) {
                    button->setText(gt::ui::zhText(button->text()));
                }
            }
        }
        if (auto* progress = qobject_cast<QProgressDialog*>(widget)) {
            progress->setLabelText(translateMultiline(progress->labelText()));
        }
        if (auto* groupBox = qobject_cast<QGroupBox*>(widget)) {
            groupBox->setTitle(gt::ui::zhText(groupBox->title()));
        }
        if (auto* lineEdit = qobject_cast<QLineEdit*>(widget)) {
            lineEdit->setPlaceholderText(gt::ui::zhText(lineEdit->placeholderText()));
        }
        if (auto* combo = qobject_cast<QComboBox*>(widget)) {
            for (int idx = 0; idx < combo->count(); ++idx) {
                combo->setItemText(idx, gt::ui::zhText(combo->itemText(idx)));
            }
        }
        if (auto* table = qobject_cast<QTableWidget*>(widget)) {
            for (int col = 0; col < table->columnCount(); ++col) {
                QTableWidgetItem* header = table->horizontalHeaderItem(col);
                if (header != nullptr) {
                    header->setText(gt::ui::zhText(header->text()));
                }
            }
        }
        if (auto* tabWidget = qobject_cast<QTabWidget*>(widget)) {
            for (int idx = 0; idx < tabWidget->count(); ++idx) {
                tabWidget->setTabText(idx, gt::ui::zhText(tabWidget->tabText(idx)));
                tabWidget->setTabToolTip(idx, gt::ui::zhText(tabWidget->tabToolTip(idx)));
            }
        }
        if (auto* tree = qobject_cast<QTreeWidget*>(widget)) {
            gt::ui::localizeTreeWidget(tree);
        }
        if (auto* box = qobject_cast<QDialogButtonBox*>(widget)) {
            localizeButtonBox(box);
        }
    };

    localizeOne(root);
    const QList<QWidget*> children = root->findChildren<QWidget*>();
    for (QWidget* child : children) {
        localizeOne(child);
    }

    root->setProperty("_gtChineseLocalizing", false);
}

} // namespace gt::ui
