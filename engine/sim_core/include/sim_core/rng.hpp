#pragma once

#include "sim_core/types.hpp"

#include <cmath>
#include <cstdint>
#include <limits>

namespace sim_core {

// Cross-platform bit-identical PRNG using SplitMix64 seeding + xoshiro256**.
// Avoids platform-dependent std::normal_distribution / std::uniform_real_distribution differences
// between GCC libstdc++ and MSVC STL.
class DeterministicRng {
public:
    explicit DeterministicRng(uint64_t seed = 42ULL) { reseed(seed); }

    void reseed(uint64_t seed) {
        uint64_t z = seed;
        for (int i = 0; i < 4; ++i) {
            state_[i] = splitmix64(z);
        }
        has_spare_ = false;
        spare_ = 0.0;
    }

    static uint64_t derive_seed(uint64_t master, uint64_t a, uint64_t b = 0ULL) {
        uint64_t z = master ^ 0x9e3779b97f4a7c15ULL;
        z ^= a;
        z = splitmix64(z);
        z ^= (b + 0xbf58476d1ce4e5b9ULL);
        z = splitmix64(z);
        return z;
    }

    uint64_t next_u64() {
        const uint64_t result = rotl(state_[1] * 5ULL, 7) * 9ULL;
        const uint64_t t = state_[1] << 17;

        state_[2] ^= state_[0];
        state_[3] ^= state_[1];
        state_[1] ^= state_[2];
        state_[0] ^= state_[3];

        state_[2] ^= t;
        state_[3] = rotl(state_[3], 45);
        return result;
    }

    // Uniform in [0, 1) with 53 bits of precision
    double uniform01() {
        return static_cast<double>(next_u64() >> 11) * (1.0 / 9007199254740992.0);
    }

    double uniform(double a, double b) {
        return a + (b - a) * uniform01();
    }

    bool bernoulli(double p) {
        if (p <= 0.0) return false;
        if (p >= 1.0) return true;
        return uniform01() < p;
    }

    // Deterministic Box-Muller normal generator
    double normal(double mean = 0.0, double stddev = 1.0) {
        if (stddev <= 0.0) return mean;
        if (has_spare_) {
            has_spare_ = false;
            return mean + stddev * spare_;
        }
        double u1 = uniform01();
        if (u1 < 1e-15) u1 = 1e-15;
        const double u2 = uniform01();
        const double mag = std::sqrt(-2.0 * std::log(u1));
        const double angle = 2.0 * kPi * u2;
        spare_ = mag * std::sin(angle);
        has_spare_ = true;
        return mean + stddev * (mag * std::cos(angle));
    }

private:
    static uint64_t rotl(uint64_t x, int k) {
        return (x << k) | (x >> (64 - k));
    }

    static uint64_t splitmix64(uint64_t& x) {
        uint64_t z = (x += 0x9e3779b97f4a7c15ULL);
        z = (z ^ (z >> 30)) * 0xbf58476d1ce4e5b9ULL;
        z = (z ^ (z >> 27)) * 0x94d049bb133111ebULL;
        return z ^ (z >> 31);
    }

    uint64_t state_[4]{};
    bool has_spare_{false};
    double spare_{0.0};
};

}  // namespace sim_core
