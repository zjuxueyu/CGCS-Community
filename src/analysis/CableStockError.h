#pragma once

#include <stdexcept>

namespace gt::analysis {
// A failed material transfer is recoverable for an individual quasi-static
// drive step. Other solver errors and dynamic integration must still abort.
struct CableStockError final : std::runtime_error {
    CableStockError() : std::runtime_error("导向点摩擦限制了材料转移，索段原长不为正。请减小收索量。") {}
};
} // namespace gt::analysis
