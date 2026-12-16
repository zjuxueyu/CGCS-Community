#pragma once

#include <functional>

#include <QString>

#include "math/LinearAlgebra.h"

namespace gt::math {

struct LobpcgOptions {
    int eigenvalueCount = 10;
    int maxIterations = 200;
    double residualTolerance = 1.0e-8;
    bool useJacobiPreconditioner = true;
};

struct LobpcgProgress {
    int iteration = 0;
    int maxIterations = 0;
    int convergedCount = 0;
    int targetCount = 0;
    double minEigenvalue = 0.0;
    double maxResidualNorm = 0.0;
};

using LobpcgProgressCallback = std::function<bool(const LobpcgProgress&)>;

struct LobpcgResult {
    Vector eigenvalues;
    Matrix eigenvectors;
    Vector residualNorms;
    int iterations = 0;
    int convergedCount = 0;
    bool converged = false;
    QString status;
};

LobpcgResult solveSmallestEigenpairsLobpcg(const SparseMatrix& matrix,
                                           const LobpcgOptions& options,
                                           const LobpcgProgressCallback& progressCallback = {});

} // namespace gt::math
