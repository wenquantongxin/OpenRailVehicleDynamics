#pragma once

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <type_traits>

#include "orvd/vehicle_project_editing/vehicle_project_sequences.h"

namespace orvd::vehicle_project_editing::internal {

template <class Number>
Number SequenceNumber(double value, std::string_view name) {
    if (!std::isfinite(value))
        throw std::invalid_argument("a sequence property must be finite");
    if constexpr (std::is_integral_v<Number>) {
        if (value < 0 || std::trunc(value) != value ||
            value >= std::ldexp(1., std::numeric_limits<Number>::digits))
            throw std::invalid_argument(std::string(name) + " must be a nonnegative integer");
    }
    return static_cast<Number>(value);
}

// Apply one insertion, removal or move, returning the selection after the edit.
SequenceSubject ChangeSequenceRows(auto& rows, SequenceSubject table, std::size_t index,
                                   const SequenceEdit& edit, auto make_row) {
    const auto* insert = std::get_if<InsertSequenceRow>(&edit);
    const auto* move = std::get_if<MoveSequenceRow>(&edit);
    if (table.index || index > rows.size() || (!insert && index == rows.size()) ||
        (move && move->to >= rows.size()))
        throw std::invalid_argument("invalid table or row index for sequence edit");
    const auto from = rows.begin() + index;
    if (insert) {
        rows.insert(from, make_row(insert->choice));
        table.index = index;
    } else if (move) {
        const auto to = rows.begin() + move->to;
        if (from < to)
            std::rotate(from, from + 1, to + 1);
        else
            std::rotate(to, from, from + 1);
        table.index = move->to;
    } else {
        rows.erase(from);
    }
    return table;
}

}  // namespace orvd::vehicle_project_editing::internal
