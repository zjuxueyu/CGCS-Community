// 整体稳定系数数学部分回归测试（只依赖 Eigen/Spectra，不需要 CasADi 求解器）：
//   1) Von Mises 两杆浅拱：线性屈曲系数与解析推导一致（稠密路径）；
//   2) 逐级加载 + 二分搜索找到的非线性极限荷载系数与解析极限点一致（误差 < 1.5%）；
//   3) 刚性杆-转动弹簧链（离散欧拉压杆）：稠密与稀疏 Lanczos 两条路径的 λ1 一致，并与解析解一致；
//   4) 刚度惯性检查能识别负主元。
#include "analysis/GlobalStabilityAnalysisService.h"

#include <QTextStream>

#include <cmath>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

using gt::math::Matrix;
using gt::math::SparseMatrix;
using gt::math::Triplet;
using gt::math::Vector;

int checks = 0;

void require(bool ok, const std::string& message) {
    ++checks;
    if (!ok) {
        throw std::runtime_error(message);
    }
}

bool near(double a, double b, double relTol) {
    return std::abs(a - b) <= relTol * std::max(1.0, std::abs(b));
}

// ---------------- Von Mises 两杆浅拱（顶点 2 个平动自由度） ----------------
struct VonMises {
    double ea = 1.0e6;
    double halfSpan = 10.0;
    double rise = 1.0;
    double designLoad = 50.0;  // 竖向向下
    double restLength() const { return std::hypot(halfSpan, rise); }

    // 势能梯度（残差）与 Hessian；荷载势能 = P·y。
    void evaluate(const Vector& x, double loadFactor, Vector* gradient, Matrix* hessian) const {
        Vector g = Vector::Zero(2);
        Matrix h = Matrix::Zero(2, 2);
        const double l0 = restLength();
        for (double sign : {-1.0, 1.0}) {
            Vector support(2);
            support << sign * halfSpan, 0.0;
            const Vector d = x - support;
            const double l = d.norm();
            const double force = ea * (l - l0) / l0;
            const Vector e = d / l;
            g += force * e;
            h += ea / l0 * (e * e.transpose()) + force / l * (Matrix::Identity(2, 2) - e * e.transpose());
        }
        g(1) += loadFactor * designLoad;
        if (gradient != nullptr) {
            *gradient = g;
        }
        if (hessian != nullptr) {
            *hessian = h;
        }
    }

    // 牛顿法求平衡；返回是否收敛。
    bool solve(double loadFactor, Vector* x) const {
        for (int iter = 0; iter < 60; ++iter) {
            Vector g;
            Matrix h;
            evaluate(*x, loadFactor, &g, &h);
            if (g.norm() < 1.0e-9 * ea) {
                return true;
            }
            const Vector dx = h.fullPivLu().solve(-g);
            if (!dx.allFinite()) {
                return false;
            }
            *x += dx;
        }
        Vector g;
        evaluate(*x, loadFactor, &g, nullptr);
        return g.norm() < 1.0e-9 * ea;
    }

    // 解析极限荷载：沿顶点高度扫描 P(y) 的最大值。
    double exactLimitFactor() const {
        double maxP = 0.0;
        for (int i = 0; i <= 200000; ++i) {
            const double y = rise * (1.0 - static_cast<double>(i) / 200000.0);
            Vector x(2);
            x << 0.0, y;
            Vector g;
            evaluate(x, 0.0, &g, nullptr);
            maxP = std::max(maxP, -g(1));
        }
        return maxP / designLoad;
    }
};

void testVonMisesLinearAndNonlinear() {
    const VonMises vm;
    Vector x0(2);
    x0 << 0.0, vm.rise;
    Matrix k0;
    vm.evaluate(x0, 0.0, nullptr, &k0);
    Vector x1 = x0;
    require(vm.solve(1.0, &x1), "Von Mises design-load equilibrium failed");
    Matrix k1;
    vm.evaluate(x1, 1.0, nullptr, &k1);

    const gt::analysis::LinearBucklingEigenResult linear =
        gt::analysis::solveLinearBucklingEigenproblem(SparseMatrix(k0.sparseView()),
                                                      SparseMatrix((k1 - k0).sparseView()),
                                                      2,
                                                      QStringLiteral("dense"),
                                                      1.0e-10,
                                                      300);
    require(linear.ok && linear.factors.size() >= 1, "Von Mises linear buckling found no factor");
    // 独立校核：K0 + λ·ΔK 在 λ1 处奇异。
    const double lambda1 = linear.factors(0);
    const Matrix critical = k0 + lambda1 * (k1 - k0);
    require(std::abs(critical.determinant()) < 1.0e-6 * k0.determinant(),
            "Von Mises: K0 + lambda1*dK is not singular");
    require(near(lambda1, 12.9135, 1.0e-3), "Von Mises linear factor mismatch: " + std::to_string(lambda1));

    // 非线性：逐级加载 + 刚度正定检查 + 突跳检查 + 二分，应逼近解析极限点。
    // 不做突跳检查时，牛顿法越过极限点后会收敛到翻转后的稳定分支，得到错误的大系数。
    Vector previous = x0;
    double previousFactor = 0.0;
    double previousRate = -1.0;
    gt::analysis::LoadFactorSearchOptions options;
    options.maxLoadFactor = 1.2 * lambda1;
    options.initialIncrement = options.maxLoadFactor / 15.0;
    options.relativeTolerance = 0.005;
    options.maxSolves = 80;
    const gt::analysis::LoadFactorSearchResult search = gt::analysis::searchCriticalLoadFactor(
        options,
        [&](double loadFactor, QString* reason) {
            Vector trial = previous;
            if (!vm.solve(loadFactor, &trial)) {
                *reason = QStringLiteral("no_convergence");
                return false;
            }
            Matrix h;
            vm.evaluate(trial, loadFactor, nullptr, &h);
            const gt::analysis::StiffnessInertia inertia =
                gt::analysis::projectedStiffnessInertia(SparseMatrix(h.sparseView()));
            if (!inertia.positiveDefinite) {
                *reason = QStringLiteral("stiffness_loss");
                return false;
            }
            const double rate = (trial - previous).norm() / (loadFactor - previousFactor);
            if (previousRate > 0.0 && rate > 10.0 * previousRate) {
                *reason = QStringLiteral("snap_through");
                return false;
            }
            previous = trial;
            previousFactor = loadFactor;
            previousRate = rate;
            return true;
        });
    const double exact = vm.exactLimitFactor();
    require(!search.reachedMaxFactor, "Von Mises: search should stop before max factor");
    require(search.criticalFactor <= exact * (1.0 + 1.0e-6),
            "Von Mises: nonlinear factor above the exact limit point");
    require(near(search.criticalFactor, exact, 0.015),
            "Von Mises nonlinear factor " + std::to_string(search.criticalFactor) + " vs exact "
                + std::to_string(exact));
    QTextStream(stdout) << "Von Mises: linear " << lambda1 << ", nonlinear " << search.criticalFactor
                        << ", exact limit " << exact << ", solves " << search.solveCount << "\n";
}

// ---------------- 离散欧拉压杆：n 根刚性杆 + 转动弹簧 ----------------
// 两端铰支，节点横向位移 w_i（i=1..n-1）为自由度，杆长 a，弹簧刚度 k = EI/a。
// 小转角下 K0 = k/a² · DᵀD 形式（D 为二阶差分），几何刚度 KG = −(P/a)·tridiag(−1, 2, −1)。
// 解析：λ1 = (k/a²) · 4sin²(π/2n) / ((P/a)·... ) —— 这里直接与稠密广义特征值对比，并与
// 连续欧拉公式 π²EI/L² 在 n 足够大时比较。
void testDiscreteEulerColumn() {
    const int n = 400;  // 杆数
    const int dof = n - 1;
    const double length = 10.0;
    const double a = length / n;
    const double ei = 2.0e5;
    const double k = ei / a;
    const double p = 1.0e3;  // 设计轴压力

    // 节点转角差 → 弹簧转角：θ_i = (w_{i+1} − 2w_i + w_{i−1}) / a；能量 ½kΣθ²。
    std::vector<Triplet> difference;
    for (int i = 0; i < dof; ++i) {
        // 第 i 个内部节点处的弹簧（共 dof 个），依赖 w_{i-1}, w_i, w_{i+1}（端点 w=0）。
        if (i - 1 >= 0) {
            difference.emplace_back(i, i - 1, 1.0 / a);
        }
        difference.emplace_back(i, i, -2.0 / a);
        if (i + 1 < dof) {
            difference.emplace_back(i, i + 1, 1.0 / a);
        }
    }
    SparseMatrix d(dof, dof);
    d.setFromTriplets(difference.begin(), difference.end());
    SparseMatrix k0 = k * SparseMatrix(d.transpose() * d);
    std::vector<Triplet> geometric;
    for (int i = 0; i < dof; ++i) {
        geometric.emplace_back(i, i, -2.0 * p / a);
        if (i + 1 < dof) {
            geometric.emplace_back(i, i + 1, p / a);
            geometric.emplace_back(i + 1, i, p / a);
        }
    }
    SparseMatrix kg(dof, dof);
    kg.setFromTriplets(geometric.begin(), geometric.end());
    k0.makeCompressed();
    kg.makeCompressed();

    const auto dense = gt::analysis::solveLinearBucklingEigenproblem(k0, kg, 3, QStringLiteral("dense"), 1.0e-10, 500);
    const auto sparse = gt::analysis::solveLinearBucklingEigenproblem(k0, kg, 3, QStringLiteral("sparse"), 1.0e-10, 2000);
    require(dense.ok && dense.factors.size() == 3, "Euler column dense solve failed");
    require(sparse.ok && sparse.factors.size() >= 1, "Euler column sparse solve failed: " + sparse.message.toStdString());
    require(near(sparse.factors(0), dense.factors(0), 1.0e-6),
            "Euler column sparse/dense mismatch: " + std::to_string(sparse.factors(0)) + " vs "
                + std::to_string(dense.factors(0)));
    const double pi = std::acos(-1.0);
    const double euler = pi * pi * ei / (length * length) / p;
    require(near(dense.factors(0), euler, 2.0e-3),
            "Euler column factor " + std::to_string(dense.factors(0)) + " vs Euler " + std::to_string(euler));
    // 二阶约为一阶的 4 倍（n² 规律）。
    require(near(dense.factors(1) / dense.factors(0), 4.0, 5.0e-3), "Euler column second mode ratio mismatch");
    QTextStream(stdout) << "Euler column: dense " << dense.factors(0) << ", sparse " << sparse.factors(0)
                        << ", Euler formula " << euler << "\n";

    // 拉力不会屈曲：ΔK 取反后应报告未发现屈曲。
    const auto tension =
        gt::analysis::solveLinearBucklingEigenproblem(k0, SparseMatrix(-kg), 3, QStringLiteral("dense"), 1.0e-10, 500);
    require(tension.ok && tension.factors.size() == 0, "Tension should not buckle");
}

void testInertia() {
    Matrix m = Matrix::Zero(3, 3);
    m.diagonal() << 2.0, -1.0, 3.0;
    const auto inertia = gt::analysis::projectedStiffnessInertia(SparseMatrix(m.sparseView()));
    require(inertia.factorized && !inertia.positiveDefinite && inertia.negativeCount == 1,
            "Inertia should detect one negative pivot");
    m(1, 1) = 1.0;
    const auto positive = gt::analysis::projectedStiffnessInertia(SparseMatrix(m.sparseView()));
    require(positive.positiveDefinite, "Inertia should accept a positive definite matrix");
}

void testSearchReachesMax() {
    gt::analysis::LoadFactorSearchOptions options;
    options.maxLoadFactor = 5.0;
    options.initialIncrement = 1.0;
    const auto result = gt::analysis::searchCriticalLoadFactor(options, [](double, QString*) { return true; });
    require(result.reachedMaxFactor && near(result.criticalFactor, 5.0, 1.0e-12), "Search should reach max factor");
    const auto threshold = gt::analysis::searchCriticalLoadFactor(
        options, [](double factor, QString* reason) {
            if (factor > 2.37) {
                *reason = QStringLiteral("stiffness_loss");
                return false;
            }
            return true;
        });
    require(threshold.criticalFactor <= 2.37 && threshold.criticalFactor > 2.37 * 0.99,
            "Search threshold " + std::to_string(threshold.criticalFactor));
}

} // namespace

int main() {
    try {
        testVonMisesLinearAndNonlinear();
        testDiscreteEulerColumn();
        testInertia();
        testSearchReachesMax();
    } catch (const std::exception& ex) {
        QTextStream(stderr) << "FAILED: " << ex.what() << "\n";
        return 1;
    }
    QTextStream(stdout) << "global stability math tests passed (" << checks << " checks)\n";
    return 0;
}
