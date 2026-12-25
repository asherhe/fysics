#pragma once

#include <vector>
#include <utility>
#include <algorithm>

#include "fysics/types.hpp"

#include "pool.hpp"
#include "body.hpp"

namespace fysics::detail {

using Id = Pool<BodyImpl>::Id;
using TreeIndex = std::uint32_t;

constexpr TreeIndex NULL_NODE = static_cast<TreeIndex>(-1);

bool aabb_overlap(const AABB&, const AABB&);
AABB aabb_union(const AABB&, const AABB&);

struct Node {
  AABB box;
  TreeIndex left  = NULL_NODE;
  TreeIndex right = NULL_NODE; 
  Id id{};

  bool is_leaf() const { return left == NULL_NODE; }
};

class Bvh {
private:
  std::vector<Node> nodes;
  TreeIndex root = NULL_NODE;

public:
  void build(const std::vector<std::pair<Id, AABB>>&);
  void query_pairs(std::vector<std::pair<Id, Id>>&) const;
};

} // namespace fysics::detail