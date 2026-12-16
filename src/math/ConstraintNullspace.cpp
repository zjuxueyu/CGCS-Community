#include "math/ConstraintNullspace.h"

#include <Eigen/SVD>

#include <algorithm>
#include <limits>
#include <numeric>
#include <vector>

namespace {

using gt::math::Matrix;
using gt::math::SparseMatrix;
using gt::math::Triplet;
using gt::math::Vector;

// 超过该列数的耦合块改用分治 SVD；更小的块用 JacobiSVD（精度最高，与原实现一致）。
constexpr int kJacobiSvdColumnLimit = 128;

struct ConstraintBlock {
    std::vector<int> rows;
    std::vector<int> columns;
};

class DisjointSet {
public:
    explicit DisjointSet(int size) : parent_(static_cast<std::size_t>(std::max(0, size))) {
        std::iota(parent_.begin(), parent_.end(), 0);
    }

    int find(int item) {
        while (parent_[static_cast<std::size_t>(item)] != item) {
            int& parent = parent_[static_cast<std::size_t>(item)];
            parent = parent_[static_cast<std::size_t>(parent)];
            item = parent;
        }
        return item;
    }

    void unite(int lhs, int rhs) {
        lhs = find(lhs);
        rhs = find(rhs);
        if (lhs != rhs) {
            parent_[static_cast<std::size_t>(std::max(lhs, rhs))] = std::min(lhs, rhs);
        }
    }

private:
    std::vector<int> parent_;
};

// columnTouched 标记至少有一个非零元的列；返回块的 columns 按升序排列。
std::vector<ConstraintBlock> decomposeConstraintBlocks(const SparseMatrix& constraintMatrix,
                                                       std::vector<char>* columnTouched) {
    const int rowCount = static_cast<int>(constraintMatrix.rows());
    const int columnCount = static_cast<int>(constraintMatrix.cols());
    DisjointSet columnSets(columnCount);
    std::vector<int> rowAnchor(static_cast<std::size_t>(rowCount), -1);
    columnTouched->assign(static_cast<std::size_t>(columnCount), 0);

    for (int col = 0; col < constraintMatrix.outerSize(); ++col) {
        for (SparseMatrix::InnerIterator it(constraintMatrix, col); it; ++it) {
            if (it.value() == 0.0) {
                continue;
            }
            const int row = static_cast<int>(it.row());
            (*columnTouched)[static_cast<std::size_t>(col)] = 1;
            int& anchor = rowAnchor[static_cast<std::size_t>(row)];
            if (anchor < 0) {
                anchor = col;
            } else {
                columnSets.unite(anchor, col);
            }
        }
    }

    std::vector<int> blockOfRoot(static_cast<std::size_t>(columnCount), -1);
    std::vector<ConstraintBlock> blocks;
    for (int col = 0; col < columnCount; ++col) {
        if ((*columnTouched)[static_cast<std::size_t>(col)] == 0) {
            continue;
        }
        const int root = columnSets.find(col);
        int& blockIndex = blockOfRoot[static_cast<std::size_t>(root)];
        if (blockIndex < 0) {
            blockIndex = static_cast<int>(blocks.size());
            blocks.emplace_back();
        }
        blocks[static_cast<std::size_t>(blockIndex)].columns.push_back(col);
    }
    for (int row = 0; row < rowCount; ++row) {
        const int anchor = rowAnchor[static_cast<std::size_t>(row)];
        if (anchor < 0) {
            continue;
        }
        const int blockIndex = blockOfRoot[static_cast<std::size_t>(columnSets.find(anchor))];
        blocks[static_cast<std::size_t>(blockIndex)].rows.push_back(row);
    }
    return blocks;
}

Matrix denseConstraintBlock(const SparseMatrix& constraintMatrix,
                            const ConstraintBlock& block,
                            std::vector<int>* localRowScratch) {
    for (int localRow = 0; localRow < static_cast<int>(block.rows.size()); ++localRow) {
        (*localRowScratch)[static_cast<std::size_t>(block.rows[static_cast<std::size_t>(localRow)])] = localRow;
    }
    Matrix dense = Matrix::Zero(static_cast<int>(block.rows.size()), static_cast<int>(block.columns.size()));
    for (int localCol = 0; localCol < static_cast<int>(block.columns.size()); ++localCol) {
        const int col = block.columns[static_cast<std::size_t>(localCol)];
        for (SparseMatrix::InnerIterator it(constraintMatrix, col); it; ++it) {
            const int localRow = (*localRowScratch)[static_cast<std::size_t>(it.row())];
            if (localRow >= 0) {
                dense(localRow, localCol) += it.value();
            }
        }
    }
    for (int row : block.rows) {
        (*localRowScratch)[static_cast<std::size_t>(row)] = -1;
    }
    return dense;
}

struct BlockSvd {
    Vector singularValues;
    Matrix u;
    Matrix v;
};

BlockSvd computeBlockSvd(const Matrix& block, unsigned int options) {
    BlockSvd result;
    if (block.cols() <= kJacobiSvdColumnLimit) {
        Eigen::JacobiSVD<Matrix> svd(block, options);
        result.singularValues = svd.singularValues();
        if ((options & (Eigen::ComputeFullU | Eigen::ComputeThinU)) != 0) {
            result.u = svd.matrixU();
        }
        result.v = svd.matrixV();
    } else {
        Eigen::BDCSVD<Matrix> svd(block, options);
        result.singularValues = svd.singularValues();
        if ((options & (Eigen::ComputeFullU | Eigen::ComputeThinU)) != 0) {
            result.u = svd.matrixU();
        }
        result.v = svd.matrixV();
    }
    return result;
}

} // namespace

namespace gt::math {

SparseMatrix constraintNullspaceBasis(const SparseMatrix& constraintMatrix,
                                      double singularValueTolerance,
                                      int* largestBlockColumns) {
    const int columnCount = static_cast<int>(constraintMatrix.cols());
    if (largestBlockColumns != nullptr) {
        *largestBlockColumns = 0;
    }
    if (columnCount <= 0) {
        return SparseMatrix(0, 0);
    }

    std::vector<char> columnTouched;
    const std::vector<ConstraintBlock> blocks = decomposeConstraintBlocks(constraintMatrix, &columnTouched);

    // 每块的零空间基（块列数 × 零度），按块首列的位置插入，保持基的列顺序与自由度顺序一致。
    std::vector<Matrix> blockBases(blocks.size());
    std::vector<int> blockOfFirstColumn(static_cast<std::size_t>(columnCount), -1);
    std::vector<int> localRowScratch(static_cast<std::size_t>(constraintMatrix.rows()), -1);
    for (std::size_t blockIndex = 0; blockIndex < blocks.size(); ++blockIndex) {
        const ConstraintBlock& block = blocks[blockIndex];
        blockOfFirstColumn[static_cast<std::size_t>(block.columns.front())] = static_cast<int>(blockIndex);
        if (largestBlockColumns != nullptr) {
            *largestBlockColumns = std::max(*largestBlockColumns, static_cast<int>(block.columns.size()));
        }
        const BlockSvd svd = computeBlockSvd(denseConstraintBlock(constraintMatrix, block, &localRowScratch),
                                             Eigen::ComputeFullV);
        int rank = 0;
        for (int idx = 0; idx < svd.singularValues.size(); ++idx) {
            if (svd.singularValues(idx) > singularValueTolerance) {
                ++rank;
            }
        }
        const int nullity = static_cast<int>(block.columns.size()) - rank;
        blockBases[blockIndex] = nullity > 0 ? Matrix(svd.v.rightCols(nullity))
                                             : Matrix::Zero(static_cast<int>(block.columns.size()), 0);
    }

    std::vector<Triplet> triplets;
    triplets.reserve(static_cast<std::size_t>(columnCount));
    int basisColumn = 0;
    for (int col = 0; col < columnCount; ++col) {
        if (columnTouched[static_cast<std::size_t>(col)] == 0) {
            triplets.emplace_back(col, basisColumn++, 1.0);
            continue;
        }
        const int blockIndex = blockOfFirstColumn[static_cast<std::size_t>(col)];
        if (blockIndex < 0) {
            continue;
        }
        const ConstraintBlock& block = blocks[static_cast<std::size_t>(blockIndex)];
        const Matrix& basis = blockBases[static_cast<std::size_t>(blockIndex)];
        for (int nullCol = 0; nullCol < basis.cols(); ++nullCol) {
            for (int localRow = 0; localRow < basis.rows(); ++localRow) {
                const double value = basis(localRow, nullCol);
                if (value != 0.0) {
                    triplets.emplace_back(block.columns[static_cast<std::size_t>(localRow)], basisColumn, value);
                }
            }
            ++basisColumn;
        }
    }

    SparseMatrix basis(columnCount, basisColumn);
    basis.setFromTriplets(triplets.begin(), triplets.end());
    basis.makeCompressed();
    return basis;
}

Vector constraintTransposeMinimumNormSolve(const SparseMatrix& constraintMatrix, const Vector& rhs) {
    const int rowCount = static_cast<int>(constraintMatrix.rows());
    const int columnCount = static_cast<int>(constraintMatrix.cols());
    Vector solution = Vector::Zero(std::max(0, rowCount));
    if (rowCount <= 0 || columnCount <= 0 || rhs.size() != columnCount) {
        return solution;
    }

    std::vector<char> columnTouched;
    const std::vector<ConstraintBlock> blocks = decomposeConstraintBlocks(constraintMatrix, &columnTouched);
    std::vector<int> localRowScratch(static_cast<std::size_t>(rowCount), -1);
    std::vector<BlockSvd> svds;
    svds.reserve(blocks.size());
    double maxSingular = 0.0;
    for (const ConstraintBlock& block : blocks) {
        svds.push_back(computeBlockSvd(denseConstraintBlock(constraintMatrix, block, &localRowScratch),
                                       Eigen::ComputeThinU | Eigen::ComputeThinV));
        if (svds.back().singularValues.size() > 0) {
            maxSingular = std::max(maxSingular, svds.back().singularValues.maxCoeff());
        }
    }
    if (!(maxSingular > 0.0)) {
        return solution;
    }
    const double tolerance =
        std::max(rowCount, columnCount) * std::numeric_limits<double>::epsilon() * maxSingular;

    // 块 B = U Σ Vᵀ（行 R，列 D）⇒ pinv(Bᵀ)·rhs_D = U Σ⁺ Vᵀ rhs_D，写回 R 对应的分量。
    for (std::size_t blockIndex = 0; blockIndex < blocks.size(); ++blockIndex) {
        const ConstraintBlock& block = blocks[blockIndex];
        const BlockSvd& svd = svds[blockIndex];
        Vector localRhs(static_cast<int>(block.columns.size()));
        for (int localCol = 0; localCol < localRhs.size(); ++localCol) {
            localRhs(localCol) = rhs(block.columns[static_cast<std::size_t>(localCol)]);
        }
        Vector projected = svd.v.transpose() * localRhs;
        for (int idx = 0; idx < projected.size(); ++idx) {
            const double sigma = svd.singularValues(idx);
            projected(idx) = sigma > tolerance ? projected(idx) / sigma : 0.0;
        }
        const Vector localSolution = svd.u * projected;
        for (int localRow = 0; localRow < localSolution.size(); ++localRow) {
            solution(block.rows[static_cast<std::size_t>(localRow)]) = localSolution(localRow);
        }
    }
    return solution;
}

} // namespace gt::math
