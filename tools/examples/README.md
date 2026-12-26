# 用两份 IGES 生成支座位移工程

这里的文件只在生成示例工程时使用。CGCS 打开工程后直接读取两个刚体、两个支座、一根连续索和普通位移加载任务。接触、索和支座共同进入通用平衡方程。模型不依赖原始图纸路径。

## 复现

先编译 CGCS Release。以下 PowerShell 命令在仓库根目录执行，使用已配置的 VCVARS64 和 QT_ROOT_DIR。将图纸目录改成实际路径，目录里需要有 1215上半部分结构.igs 和 1215下半部分结构.igs。当前装配只针对该组尺寸和坐标方向。

```powershell
$drawings = "D:\工作\2026\nc_revise\图纸"
$folder = Join-Path (Get-Location) "build/guide-example"
$env:CGCS_GUIDE_CAD = Join-Path $folder "iges"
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

## 尺寸和计算范围

两份图纸的主体几何相同，长宽高 300 × 75 × 30 mm。导板、轮组与弹簧由示例前处理生成。轮轴间距 140 mm 和横向偏置 45 mm 为装配估计值。轮廓由论文设计点生成，未给求解器输入实测反力。槽口中部的网格避让仅用于显示，接触计算使用四套明确指定的工作面。两端压簧以连续索的等效刚度表示。

S1 固定，S2 锁定 X 和转动，施加 Z 位移并释放 Y。每个轮心对应一个 ZY 轮廓，正向取沿点序的左侧。使用阻尼牛顿法逐步求准静态平衡。往返选项保留换向前后的两帧。四处法向反力与两支座的各分量都保存在结果中。
