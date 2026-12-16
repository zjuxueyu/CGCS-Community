#pragma once

#include <vector>

#include "analysis/CasadiEquilibriumSystemBuilder.h"

namespace gt::analysis {

struct FrictionalCableContactDefinition {
    int state = 0; // 0 stick, +1 slip forward, -1 slip backward
    double slip = 0.0;
    double wrapAngle = 0.0;
};

struct FrictionalCableDefinition {
    int originalElementId = 0;
    std::vector<int> segmentElementIds;
    std::vector<int> subnodeIds;
    std::vector<double> referenceRestLengths;
    std::vector<FrictionalCableContactDefinition> contacts;
    double axialRigidity = 0.0;
    double mu = 0.0;
};

struct FrictionalCasadiEquilibriumOptions {
    std::vector<FrictionalCableDefinition> cables;
    // 动力滑移律模式：capstan 等式残差（静力主动集用）换成光滑超锥量 −g·φ，
    // φ = sm(T_R − e^{+μθ}T_L) − sm(e^{−μθ}T_L − T_R)，sm=smooth-max(·,0)；
    // g = sm(T_L)/(sm(T_L)+T_floor) 是张力门控：左段松弛（T_L≤0）时 capstan 锥
    // 数学失义（锥退化甚至上下界颠倒、φ 无界乱驱动），g→0 把失义驱动压到蠕滑级
    // （无界→有界），索重新张紧后 g→1、滑移律自校正把蠕移偏差拉回。
    // 锥内 φ≈0（粘滞），超锥后 φ 驱动滑移。完整滑移律 = −g·φ + D·(s−s_prev)
    // 的对角正则项由动力服务运行期叠加。该模式要求所有接触 state=±1。
    bool dynamicSlipLaw = false;
    // φ 的 smooth-max 光滑宽度（N）；<=0 时取 1e-6×EA 自适应。
    double slipLawForceWidth = 0.0;
    // 张力门控参考值 T_floor（N）；<=0 时取 1e-7×EA 自适应（典型张力 ~1e-3·EA 下
    // 门控引入的锥比例误差 ~1e-4 可忽略；深松弛时压制比 ~T_floor/4|T_L| 数量级）。
    double slipLawTensionFloor = 0.0;
};

class FrictionalCasadiEquilibriumSystemBuilder {
public:
    static CasadiEquilibriumSystem build(const SolverTables& tables,
                                         const FrictionalCasadiEquilibriumOptions& options);

    static int slipUnknownCount(const FrictionalCasadiEquilibriumOptions& options);

    static std::vector<std::vector<double>> evaluateSegmentRestLengths(
        const FrictionalCasadiEquilibriumOptions& options,
        const gt::math::Vector& slipValues);

    static std::vector<std::vector<double>> extractContactSlips(
        const FrictionalCasadiEquilibriumOptions& options,
        const gt::math::Vector& slipValues);
};

} // namespace gt::analysis
