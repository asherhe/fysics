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

bool aabb_overlap(const AABB&, const AABB&);
AABB aabb_union(const AABB&, const AABB&);

struct Node {
  AABB box;
  TreeIndex left, right, parent;
  std::uint32_t height;
};

struct Leaf {
  Id id;
  AABB aabb;
};

class Bvh {
private:
  std::vector<Node> nodes;
  std::vector<Leaf> leaves;
  std::uint32_t count;

public:
  void build(std::vector<std::pair<Id, AABB>>&);
  void clear();
  void query_pairs(std::vector<std::pair<Id, Id>>&) const;
};

} // namespace fysics::detail