#pragma once
#include <array>
#include <algorithm>
#include <random>
#include <stdexcept>

namespace rehabexperiment {
enum class Condition { N, U, B };
using BlockOrder = std::array<Condition, 3>;
constexpr unsigned PARTICIPANT_COUNT = 12;
// Fixed randomized allocation: each permutation occurs twice.
inline std::array<BlockOrder, PARTICIPANT_COUNT> participantOrders() {
    using C = Condition;
    return {{ {{C::B,C::N,C::U}}, {{C::N,C::U,C::B}}, {{C::U,C::B,C::N}},
              {{C::B,C::U,C::N}}, {{C::N,C::B,C::U}}, {{C::U,C::N,C::B}},
              {{C::N,C::B,C::U}}, {{C::B,C::U,C::N}}, {{C::U,C::N,C::B}},
              {{C::N,C::U,C::B}}, {{C::B,C::N,C::U}}, {{C::U,C::B,C::N}} }};
}
inline BlockOrder blockOrder(unsigned slot, bool testing) {
    if (testing) {
        BlockOrder order{{Condition::N, Condition::U, Condition::B}};
        std::random_device rd;
        std::mt19937 rng(rd());
        std::shuffle(order.begin(), order.end(), rng);
        return order;
    }
    if (slot >= PARTICIPANT_COUNT) throw std::invalid_argument("Invalid participant slot");
    return participantOrders()[slot];
}
} // namespace rehabexperiment
