// agv_fms: the AGV tag map (AprilTag ids + lanes, agv_tag_nav YAML) as an fms_traffic navigation graph.
// Every lane is added in BOTH directions (bidirectional topological graph); dock tags are chargers.
#pragma once
#include <map>
#include <set>
#include <string>
#include <unordered_map>
#include <vector>
#include <Eigen/Geometry>
#include <fms_traffic/agv/Graph.hpp>

namespace fms_common
{
struct TagGraph
{
  fms_traffic::agv::Graph graph;
  std::unordered_map<int, std::size_t> tag_to_wp;   // AprilTag id -> waypoint index
  std::vector<int> wp_to_tag;                       // waypoint index -> AprilTag id
  std::vector<Eigen::Vector2d> xy;                  // waypoint index -> map position
  std::map<std::string, int> robot_dock;            // robot name -> its dock (charger) tag
  std::string map_name;

  bool has_tag(int tag) const {return tag_to_wp.count(tag) > 0;}
  std::size_t wp(int tag) const;                    // throws std::out_of_range for unknown tags
  int tag(std::size_t wp) const {return wp_to_tag.at(wp);}
  int nearest_tag(double x, double y) const;
  double distance(int tag_a, int tag_b) const;
  // shortest path (tag ids, from .. to) over the lanes, never through `avoid` tags (except from / to) and never along a
  // `blocked` lane (tag pair, either direction); `extra` adds a cost [m] for entering a tag (e.g. other robots' reserved
  // paths, so routes spread over parallel aisles). Empty if there is none
  std::vector<int> shortest_path(int from, int to, const std::set<int> & avoid = {},
    const std::set<std::pair<int, int>> & blocked = {}, const std::map<int, double> & extra = {}) const;
};

// map_name: the floor name used inside the graph (one floor here)
TagGraph load_tag_graph(const std::string & yaml_path, const std::string & map_name = "L1");
}  // namespace fms_common
