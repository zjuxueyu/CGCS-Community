const groups = [
  [
    "coupled",
    "刚柔耦合建模与分析",
    "Rigid–flexible modeling",
    "刚柔耦合",
    "Modeling",
    [
      "curl",
      "drop"
    ]
  ],
  [
    "solver",
    "自动微分 · 非线性分析",
    "Nonlinear analysis with automatic differentiation",
    "非线性分析",
    "Analysis",
    [
      "dome"
    ]
  ],
  [
    "design",
    "形态设计",
    "Form design",
    "形态设计",
    "Form design",
    [
      "umbrella",
      "findforce",
      "art"
    ]
  ],
  [
    "ai",
    "AI 全栈辅助",
    "AI across the design workflow",
    "AI 全栈辅助",
    "AI assistant",
    [
      "frameAI",
      "hall"
    ]
  ]
];
const names = {
  "curl": [
    "连续索 · 摩擦滑移",
    "Continuous cable · Friction",
    "连续索驱动的仿生机械臂",
    "Cable-driven robotic arm"
  ],
  "dome": [
    "施工全过程",
    "Erection sequence",
    "索穹顶提升与张拉",
    "Lifting and tensioning a cable dome"
  ],
  "umbrella": [
    "伞状膜 · 等应力找形",
    "Uniform-stress umbrella membrane",
    "找形",
    "Form-finding"
  ],
  "art": [
    "张拉整体雕塑 · 基结构、稀疏、剪枝与优化",
    "Tensegrity sculpture · From ground structure to final layout",
    "找拓扑",
    "Topology optimization"
  ],
  "fold": [
    "机构",
    "Mechanisms",
    "厚板折纸",
    "Thick-panel origami"
  ],
  "change": [
    "机构",
    "Mechanisms",
    "变刚度结构",
    "Variable stiffness"
  ],
  "rupture": [
    "分析",
    "Analysis",
    "索穹顶断索分析",
    "Cable loss in a cable dome"
  ],
  "blow": [
    "索膜",
    "Membranes",
    "气量控制充气",
    "Inflation by gas volume"
  ],
  "winch": [
    "机构",
    "Mechanisms",
    "索驱动回收",
    "Cable retraction"
  ],
  "liftspace": [
    "施工",
    "Erection",
    "网架同步提升",
    "Space frame lifting"
  ],
  "park": [
    "AI",
    "AI",
    "风帆 · 水岸索膜小品",
    "Wind Sail pavilion"
  ],
  "air": [
    "膜结构",
    "Membranes",
    "充气膜结构",
    "Pneumatic enclosure"
  ],
  "susp": [
    "屋盖",
    "Roofs",
    "滑动环索弦支穹顶",
    "Sliding-ring suspendome"
  ],
  "continuous": [
    "屋盖",
    "Roofs",
    "连续索索穹顶",
    "Continuous-cable dome"
  ],
  "modal": [
    "模态",
    "Modes",
    "带膜结构模态",
    "Membrane vibration mode"
  ],
  "power": [
    "找形",
    "Form-finding",
    "输电塔与悬链线",
    "Transmission line and towers"
  ],
  "toll": [
    "索膜",
    "Membranes",
    "索膜收费大棚",
    "Tensile toll canopy"
  ],
  "arch": [
    "刚柔耦合",
    "Rigid–flexible",
    "张拉整体拱",
    "Tensegrity arch"
  ],
  "m40": [
    "自重",
    "Self-weight",
    "弦支穹顶",
    "Suspendome"
  ],
  "m25": [
    "索膜",
    "Membranes",
    "张拉膜结构",
    "Tensile canopy"
  ],
  "m30": [
    "屋盖",
    "Roof",
    "索承式雨棚",
    "Cable-supported canopy"
  ],
  "m31": [
    "屋盖",
    "Roof",
    "双层索网屋盖",
    "Double-layer cable net"
  ],
  "m38": [
    "自重",
    "Self-weight",
    "张弦桁架",
    "Cable-stiffened trusses"
  ],
  "frameAI": [
    "右键「问 AI」",
    "Right-click “Ask AI”",
    "小网架调索力与形态优化",
    "Cable tension and shape optimization"
  ],
  "drop": [
    "吊索断开 · 触地回弹 · 翻滚",
    "Cable release · Impact · Rebound and roll",
    "六杆张拉整体机器人跌落",
    "Six-strut tensegrity robot drop test"
  ],
  "findforce": [
    "厚板折纸 · 含滑动索的自应力模态",
    "Thick-panel origami · Sliding cable and self-stress",
    "找力",
    "Force-finding"
  ],
  "hall": [
    "一次提问 · 梁、杆、索、膜与景观",
    "One prompt · Beams, struts, cables and fabric",
    "从零设计「花汀」索膜廊亭",
    "Hua Ting pavilion from scratch"
  ]
};
const more = [
  "fold",
  "rupture",
  "park",
  "m25",
  "m30",
  "m31",
  "liftspace",
  "m38",
  "power",
  "arch",
  "blow",
  "change",
  "winch",
  "air",
  "susp",
  "continuous",
  "modal",
  "toll"
];
const projectKeys = {
  "art": "art",
  "umbrella": "umbrella",
  "drop": "drop",
  "findforce": "findforce",
  "hall": "hall",
  "park": "park"
};
const mainKeys = groups.flatMap((g) => g[5]),
  allKeys = [...mainKeys, ...more];
