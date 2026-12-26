# 用两份 IGES 生成支座位移工程

在「几何 → 滚轮导轨」分别选择移动端 1010加工_上部.igs 和固定端 1215下半部分结构.igs。默认按 −Z 从上向下加载，切换方向会同时翻转槽形、初始站位、四条工作轮廓及支座行程，CAD 本体的长端孔仍朝 +Z。可调整轮廓点、两支座自由度、预拉力、刚度、摩擦和质量。点「更新预览」后查看接触，确认后「建立工程」。未匹配四组接触时，请在求解前手动补齐。

进入「分析 / 后处理 → 驱动 → 支座位移 → 接触面 / 滑轮」，点「点选接触面」，依次选槽内工作侧面和滚轮外圆面。可以按构件隔离、选命名面或勾选「只显示选中的面」。装配自带四条 1,001 点解析工作轮廓。手动修改点列前可点「转为手动」解除关联。平面接触按有效重叠面积积分，刚度以较小面全部重叠时的总刚度计，无面积的点、边接触不产生面压力。

CGCS 打开工程后直接读取两个刚体、两个支座、一根连续索和普通位移加载任务。接触、索和支座共同进入通用平衡方程。模型不依赖原始图纸路径。

## 自动复现

先编译 CGCS Release。应用内导入使用 OpenCASCADE。若直接测试软件界面，把环境变量 CGCS_GUIDE_DRAWINGS 设为图纸目录、CGCS_INTERACTIVE 设为 1，运行下方的 AiGuideProjectsTests.cpp 即可。离线网格也可按下列方式生成。以下 PowerShell 命令在仓库根目录执行，使用已配置的 VCVARS64 和 QT_ROOT_DIR。图纸目录里需要有 1010加工_上部.igs（移动件）和 1215下半部分结构.igs（固定件，带张紧弹簧）。如旧网格仍保存在本地，请为新网格使用另一个空目录。

```powershell
$drawings = "D:\工作\2026\nc_revise\图纸"
$folder = Join-Path (Get-Location) "build/guide-example"
$env:CGCS_GUIDE_CAD = Join-Path $folder "iges-upper-1010"
python tools/examples/import_guide_iges.py $drawings --out $env:CGCS_GUIDE_CAD
$env:CGCS_STEPS = "1001"
$env:CGCS_LAB_DIR = Join-Path $folder "trilinear"
New-Item -ItemType Directory -Force -Path $env:CGCS_LAB_DIR | Out-Null
Remove-Item Env:CGCS_BISTABLE -ErrorAction SilentlyContinue
python tests/run_solid_modeling_integration_tests.py --source tests/AiGuideProjectsTests.cpp --work-dir "$folder/test"
$env:CGCS_BISTABLE = "1"
$env:CGCS_LAB_DIR = Join-Path $folder "bistable"
New-Item -ItemType Directory -Force -Path $env:CGCS_LAB_DIR | Out-Null
python tests/run_solid_modeling_integration_tests.py --source tests/AiGuideProjectsTests.cpp --work-dir "$folder/test"
```

每次运行会写入 Input.cgcs、Solved.cgcs、Curve.json。请使用空输出目录。测试先保存并重新打开工程，调用 analysis.run_task，重开已求解工程，再分页读取 post.read_result_steps 的力–位移数据。省略 CGCS_GUIDE_CAD 时运行独立平轨测试。若需要截图，可事先设置环境变量 CGCS_RENDER 为 1。

用论文试验目录或已提取的 measurements.json 对照。输入也可以换成荷载–位移窗口导出的 CSV，前两列应为同一支座的 Uz 和 Fz。

```powershell
python tools/validate_sliding_interface.py "D:\工作\2026\nc_revise\submit\data and code" "$folder/compare" --trilinear "$folder/trilinear/Curve.json" --bistable "$folder/bistable/Curve.json"
```

## 动力驱动

在「驱动模拟任务」勾选「考虑动力效应」即可沿用相同的支座、索和轮廓设置。初始位置须先能平衡，随后由通用 Newmark 求解器按时间积分。示例中移动件采用裸铝件估算质量 0.639728 kg，附件未单独计重，未开启自重。更换材料、附件或加载夹具后请调整实际质量。

以下命令复现 0.25 s 单程、0.05 ms 步长的动力测试。测试校验五次轨迹和时间戳，单程输出数量（含起点）须等于 CGCS_STEPS。复测步长敏感性可另选空目录并将步长改为 0.000025、输出间隔改为 10。请单独使用新的 PowerShell 窗口，避免上面的双稳态环境变量影响三折线测试。

~~~powershell
$folder = Join-Path (Get-Location) "build/guide-example"
$env:CGCS_GUIDE_CAD = Join-Path $folder "iges"
$env:CGCS_LAB_DIR = Join-Path $folder "timed"
New-Item -ItemType Directory -Force -Path $env:CGCS_LAB_DIR | Out-Null
$env:CGCS_STEPS = "1001"
$env:CGCS_DURATION = "0.25"
$env:CGCS_DYNAMIC_DT = "0.00005"
$env:CGCS_STRIDE = "5"
python tests/run_solid_modeling_integration_tests.py --source tests/AiGuideProjectsTests.cpp --work-dir "$folder/test"
~~~

## 尺寸和计算范围

1215 固定件外廓为 300 × 75 × 30 mm。保留原下部的弹簧、锚固和支座位置，等效索端 Z 坐标为 ±135 mm。1010 移动件外廓为 300 × 75 × 28 mm，面板厚 4 mm，中央滑轮安装槽宽 24 mm，轴向净空 8 mm。模型按铝材密度 2,700 kg/m³ 估算两件主体的裸重，当前准静态任务关闭自重。

以移动件原图 XY 包围盒最小角为原点。滑轮轴的 Ø6 孔心为 (53, 75) mm，两对滚轮轴的 Ø6 孔心为 (6, 6) 和 (6, 144) mm。装配时将原图 X、Y、Z 分别映射至 CGCS 的 Y、Z、X，以滑轮轴中点 C 定位，使远端 Ø8 孔朝 +Z。两个滚轮轴相对 C 的 Z 偏移为 ±69 mm，Y 偏移为 −47 mm。滚轮安装距 138 mm，和 140 mm 的单程位移是两个独立尺寸。

滑板、轮件和弹簧按论文及安装净空补建。过索半径取 12 mm，滑轮外缘直径暂取 23.8 mm、厚 7 mm。按论文设计点生成工作面，试验反力只用于计算后对照。滚轮行程比轴距长 2 mm，图形槽口中部采用共用避让，和单个工作面局部差约 0.65 mm。接触求解使用四套工作面点列。两端压簧以连续索的等效刚度表示。

S1 固定，S2 锁定 X 和转动，施加 Z 位移并释放 Y。每个轮心对应一个 ZY 轮廓，正向取沿点序的左侧。使用阻尼牛顿法逐步求准静态平衡。往返选项保留换向前后的两帧。四处法向反力与两支座的各分量都保存在结果中。
