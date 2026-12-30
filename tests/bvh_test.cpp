#include <algorithm>
#include <utility>
#include <vector>

#include <catch2/catch_test_macros.hpp>

#include "fysics/math.hpp"
#include "fysics/types.hpp"

#include "detail/bvh.hpp"

using fysics::AABB;
using fysics::Vec2;
using fysics::detail::aabb_overlap;
using fysics::detail::aabb_union;
using fysics::detail::Bvh;
using fysics::detail::Id;

namespace {

// an axis-aligned box spanning [min, max]
AABB box(float min_x, float min_y, float max_x, float max_y) {
  return AABB{Vec2{min_x, min_y}, Vec2{max_x, max_y}};
}

// a leaf id carrying a distinct index; generation is irrelevant to the tree
Id leaf_id(std::uint32_t i) {
  return Id{i, 0};
}

// orders the two ids in a pair so (a,b) and (b,a) compare equal, since
// query_pairs emits pairs in tree order rather than input order
std::pair<std::uint32_t, std::uint32_t> normalize(const std::pair<Id, Id> &p) {
  std::uint32_t x = p.first.id;
  std::uint32_t y = p.second.id;
  return x <= y ? std::make_pair(x, y) : std::make_pair(y, x);
}

// collects the emitted pairs as a sorted, order-independent set of index pairs
std::vector<std::pair<std::uint32_t, std::uint32_t>>
pair_set(const std::vector<std::pair<Id, Id>> &pairs) {
  std::vector<std::pair<std::uint32_t, std::uint32_t>> out;
  out.reserve(pairs.size());
  for (const auto &p : pairs)
    out.push_back(normalize(p));
  std::sort(out.begin(), out.end());
  return out;
}

} // namespace

TEST_CASE("aabb_overlap reports overlapping boxes", "[bvh][aabb]") {
  REQUIRE(aabb_overlap(box(0, 0, 2, 2), box(1, 1, 3, 3)));
}

TEST_CASE("aabb_overlap reports separated boxes", "[bvh][aabb]") {
  REQUIRE_FALSE(aabb_overlap(box(0, 0, 1, 1), box(2, 2, 3, 3)));
  // separated on x only
  REQUIRE_FALSE(aabb_overlap(box(0, 0, 1, 5), box(2, 0, 3, 5)));
  // separated on y only
  REQUIRE_FALSE(aabb_overlap(box(0, 0, 5, 1), box(0, 2, 5, 3)));
}

TEST_CASE("aabb_overlap treats touching boxes as overlapping", "[bvh][aabb][boundary]") {
  // edges meet exactly at x == 1; the predicate uses inclusive bounds
  REQUIRE(aabb_overlap(box(0, 0, 1, 1), box(1, 0, 2, 1)));
}

TEST_CASE("aabb_union spans both boxes", "[bvh][aabb]") {
  const AABB u = aabb_union(box(-1, -2, 1, 0), box(0, 1, 3, 4));
  REQUIRE(u.min.x == -1.0f);
  REQUIRE(u.min.y == -2.0f);
  REQUIRE(u.max.x == 3.0f);
  REQUIRE(u.max.y == 4.0f);
}

TEST_CASE("Bvh query_pairs on an empty tree yields nothing", "[bvh][query]") {
  Bvh bvh;
  bvh.build({});

  std::vector<std::pair<Id, Id>> pairs;
  bvh.query_pairs(pairs);
  REQUIRE(pairs.empty());
}

TEST_CASE("Bvh query_pairs on a single body yields nothing", "[bvh][query]") {
  Bvh bvh;
  bvh.build({{leaf_id(0), box(0, 0, 1, 1)}});

  std::vector<std::pair<Id, Id>> pairs;
  bvh.query_pairs(pairs);
  REQUIRE(pairs.empty());
}

TEST_CASE("Bvh query_pairs emits the overlapping pair", "[bvh][query]") {
  Bvh bvh;
  bvh.build({
      {leaf_id(0), box(0, 0, 2, 2)},
      {leaf_id(1), box(1, 1, 3, 3)},
  });

  std::vector<std::pair<Id, Id>> pairs;
  bvh.query_pairs(pairs);

  const std::vector<std::pair<std::uint32_t, std::uint32_t>> expected{{0, 1}};
  REQUIRE(pair_set(pairs) == expected);
}

TEST_CASE("Bvh query_pairs omits separated bodies", "[bvh][query]") {
  Bvh bvh;
  bvh.build({
      {leaf_id(0), box(0, 0, 1, 1)},
      {leaf_id(1), box(5, 5, 6, 6)},
  });

  std::vector<std::pair<Id, Id>> pairs;
  bvh.query_pairs(pairs);
  REQUIRE(pairs.empty());
}

TEST_CASE("Bvh query_pairs finds every overlapping pair among many", "[bvh][query]") {
  // five boxes: a cluster of three mutually overlapping near the origin,
  // and two far away that overlap only each other
  Bvh bvh;
  bvh.build({
      {leaf_id(0), box(0, 0, 2, 2)},
      {leaf_id(1), box(1, 1, 3, 3)},
      {leaf_id(2), box(1, 0, 2, 2)},
      {leaf_id(3), box(10, 10, 12, 12)},
      {leaf_id(4), box(11, 11, 13, 13)},
  });

  std::vector<std::pair<Id, Id>> pairs;
  bvh.query_pairs(pairs);

  const std::vector<std::pair<std::uint32_t, std::uint32_t>> expected{
      {0, 1}, {0, 2}, {1, 2}, {3, 4},
  };
  REQUIRE(pair_set(pairs) == expected);
}

TEST_CASE("Bvh query_pairs emits no duplicate pairs", "[bvh][query]") {
  // a dense cluster where every box overlaps every other; a correct traversal
  // reports each unordered pair exactly once
  Bvh bvh;
  bvh.build({
      {leaf_id(0), box(0, 0, 4, 4)},
      {leaf_id(1), box(1, 1, 5, 5)},
      {leaf_id(2), box(2, 2, 6, 6)},
      {leaf_id(3), box(3, 3, 7, 7)},
  });

  std::vector<std::pair<Id, Id>> pairs;
  bvh.query_pairs(pairs);

  const auto set = pair_set(pairs);
  // 4 choose 2 == 6 distinct overlapping pairs, and no repeats
  REQUIRE(set.size() == 6);
  REQUIRE(std::adjacent_find(set.begin(), set.end()) == set.end());
}
