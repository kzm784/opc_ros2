#ifndef OPC_MAP_CREATER__BLOOM_UTILS_HPP_
#define OPC_MAP_CREATER__BLOOM_UTILS_HPP_

#include <cstdint>
#include <cassert>
#include <array>
#include <atomic>

namespace opc
{

// 64-bit hash mixing function (SplitMix64)
constexpr inline uint64_t splitmix64(uint64_t x) noexcept {
  x += 0x9e3779b97f4a7c15ULL;
  x = (x ^ (x >> 30)) * 0xbf58476d1ce4e5b9ULL;
  x = (x ^ (x >> 27)) * 0x94d049bb133111ebULL;
  return x ^ (x >> 31);
}

// =======================================================
// 128-bit Bloom filter（4 x 32bit）
// =======================================================

// 立てるべきビット集合（4ワード分の OR マスク）を生成
inline std::array<uint32_t, 4>
bloom_mask128_for_gid(uint32_t gid, int m = 128, int k = 3) noexcept {
  assert(m > 0 && m <= 128);
  assert(k > 0);

  std::array<uint32_t, 4> mask{0, 0, 0, 0};

  const uint64_t h1 = splitmix64(static_cast<uint64_t>(gid));
  const uint64_t h2 = splitmix64(h1 ^ 0x7263ULL);

  for (int i = 0; i < k; ++i) {
    const uint32_t pos  = static_cast<uint32_t>((h1 + static_cast<uint64_t>(i) * h2) % m); // 0..m-1
    const uint32_t word = pos >> 5;  // /32 → 0..3
    const uint32_t off  = pos & 31;  // %32 → 0..31
    mask[word] |= (1u << off);
  }
  return mask;
}

// 非アトミック版：単純ORでビットを追加
inline void bloom_add128(std::array<uint32_t, 4>& bits128, uint32_t gid, int m = 128, int k = 3) noexcept {
  const auto mask = bloom_mask128_for_gid(gid, m, k);
  bits128[0] |= mask[0];
  bits128[1] |= mask[1];
  bits128[2] |= mask[2];
  bits128[3] |= mask[3];
}

// 並列安全なアトミック版（fetch_or）
inline void bloom_add128_atomic(std::array<std::atomic<uint32_t>, 4>& bits128_atomic,
                                uint32_t gid, int m = 128, int k = 3) noexcept {
  const auto mask = bloom_mask128_for_gid(gid, m, k);
  bits128_atomic[0].fetch_or(mask[0], std::memory_order_relaxed);
  bits128_atomic[1].fetch_or(mask[1], std::memory_order_relaxed);
  bits128_atomic[2].fetch_or(mask[2], std::memory_order_relaxed);
  bits128_atomic[3].fetch_or(mask[3], std::memory_order_relaxed);
}

// 確認：gidがBloomフィルタに含まれる可能性があるか
inline bool bloom_test128(const std::array<uint32_t, 4>& bits128,
                          uint32_t gid, int m = 128, int k = 3) noexcept {
  assert(m > 0 && m <= 128);
  assert(k > 0);

  const uint64_t h1 = splitmix64(static_cast<uint64_t>(gid));
  const uint64_t h2 = splitmix64(h1 ^ 0x7263ULL);

  for (int i = 0; i < k; ++i) {
    const uint32_t pos  = static_cast<uint32_t>((h1 + static_cast<uint64_t>(i) * h2) % m);
    const uint32_t word = pos >> 5;
    const uint32_t off  = pos & 31;
    if (((bits128[word] >> off) & 1u) == 0u) return false;
  }
  return true;
}

}  // namespace opc

#endif  // OPC_MAP_CREATER__BLOOM_UTILS_HPP_