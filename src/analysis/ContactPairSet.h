#pragma once

#include <QJsonObject>
#include <vector>

namespace gt::analysis {
// A copied definition of the same ordered working faces must not duplicate
// the potential, multiplier history or collision impulse. Keep the original
// index of the first pair. Different properties, distinct faces on the same
// two bodies and the quadrature witnesses within one patch are independent.
class ContactPairSet {
public:
    bool insert(QJsonObject row) {
        row.remove("pick"); // editor provenance, not a constitutive parameter
        row.remove("_al");  // accepted multiplier history of the first copy wins
        for (const auto& other : definitions_)
            if (row == other) return false;
        definitions_.push_back(std::move(row));
        return true;
    }
private:
    std::vector<QJsonObject> definitions_;
};
} // namespace gt::analysis
