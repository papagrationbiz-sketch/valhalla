#include "baldr/rapidjson_utils.h"
#include "gurka.h"

#include <gtest/gtest.h>

using namespace valhalla;
using namespace valhalla::baldr;
using namespace valhalla::gurka;

namespace {

class PathEdges : public ::testing::Test {
protected:
  static gurka::map map;

  static void SetUpTestSuite() {
    constexpr double gridsize_metres = 100;
    const std::string ascii_map = R"(
      A---1---B-------C---2---D
                      |
                      3
                      |
                      E
    )";
    const gurka::ways ways = {
        {"AB", {{"highway", "primary"}, {"name", "First"}}},
        {"BC", {{"highway", "residential"}, {"name", "Second"}, {"bridge", "yes"}}},
        {"CD", {{"highway", "primary"}, {"name", "Third"}}},
        {"CE", {{"highway", "tertiary"}, {"name", "Fourth"}}},
    };
    const auto layout = gurka::detail::map_to_coordinates(ascii_map, gridsize_metres);
    map = gurka::buildtiles(layout, ways, {}, {}, "test/data/gurka_path_edges");
  }

  static rapidjson::Document route(const std::vector<std::string>& waypoints,
                                   const std::unordered_map<std::string, std::string>& options) {
    std::string json;
    gurka::do_action(Options::route, map, waypoints, "auto", options, {}, &json);
    rapidjson::Document doc;
    doc.Parse(json.c_str());
    EXPECT_FALSE(doc.HasParseError());
    return doc;
  }
};

gurka::map PathEdges::map = {};

// Polyline6 decoding is not needed: the number of shape points is one more than the last
// end_shape_index when the edges cover the whole leg, which is what clients rely on.
void expect_contiguous(const rapidjson::Value& edges) {
  ASSERT_GT(edges.Size(), 0u);
  EXPECT_EQ(edges[0]["begin_shape_index"].GetUint(), 0u);
  for (rapidjson::SizeType i = 1; i < edges.Size(); ++i) {
    EXPECT_EQ(edges[i]["begin_shape_index"].GetUint(), edges[i - 1]["end_shape_index"].GetUint())
        << "gap before path edge " << i;
  }
}

} // namespace

TEST_F(PathEdges, OffByDefault) {
  auto doc = route({"1", "2"}, {});
  ASSERT_EQ(doc["trip"]["legs"].Size(), 1u);
  EXPECT_FALSE(doc["trip"]["legs"][0].HasMember("path_edges"));
}

TEST_F(PathEdges, ListsEveryEdgeOfTheLeg) {
  auto doc = route({"1", "2"}, {{"/include_path_edges", "1"}});
  ASSERT_EQ(doc["trip"]["legs"].Size(), 1u);
  const auto& edges = doc["trip"]["legs"][0]["path_edges"];
  ASSERT_TRUE(edges.IsArray());
  ASSERT_EQ(edges.Size(), 3u);
  expect_contiguous(edges);

  const std::vector<std::pair<std::string, std::string>> expected = {{"A", "B"},
                                                                     {"B", "C"},
                                                                     {"C", "D"}};
  GraphReader reader(map.config.get_child("mjolnir"));
  for (rapidjson::SizeType i = 0; i < edges.Size(); ++i) {
    const auto edge_id =
        std::get<0>(gurka::findEdgeByNodes(reader, map.nodes, expected[i].first, expected[i].second));
    EXPECT_EQ(edges[i]["id"].GetUint64(), edge_id.value) << "edge " << i;
    EXPECT_GT(edges[i]["way_id"].GetUint64(), 0u);
    EXPECT_GT(edges[i]["length"].GetDouble(), 0.0);
  }

  // Road classes use the same numeric strings as trace_attributes.
  EXPECT_STREQ(edges[0]["road_class"].GetString(),
               std::to_string(static_cast<uint32_t>(baldr::RoadClass::kPrimary)).c_str());
  EXPECT_STREQ(edges[1]["road_class"].GetString(),
               std::to_string(static_cast<uint32_t>(baldr::RoadClass::kResidential)).c_str());
  EXPECT_TRUE(edges[1]["bridge"].GetBool());
  EXPECT_FALSE(edges[0]["bridge"].GetBool());
  EXPECT_FALSE(edges[0]["tunnel"].GetBool());

  // The route starts and ends halfway along the first and last edges.
  EXPECT_NEAR(edges[0]["source_percent_along"].GetDouble(), 0.5, 0.01);
  EXPECT_NEAR(edges[0]["target_percent_along"].GetDouble(), 1.0, 1e-6);
  EXPECT_NEAR(edges[1]["source_percent_along"].GetDouble(), 0.0, 1e-6);
  EXPECT_NEAR(edges[1]["target_percent_along"].GetDouble(), 1.0, 1e-6);
  EXPECT_NEAR(edges[2]["source_percent_along"].GetDouble(), 0.0, 1e-6);
  EXPECT_NEAR(edges[2]["target_percent_along"].GetDouble(), 0.5, 0.01);
}

TEST_F(PathEdges, OneListPerLeg) {
  auto doc = route({"1", "C", "3"}, {{"/include_path_edges", "1"}});
  ASSERT_EQ(doc["trip"]["legs"].Size(), 2u);
  for (rapidjson::SizeType leg = 0; leg < 2; ++leg) {
    expect_contiguous(doc["trip"]["legs"][leg]["path_edges"]);
  }
  EXPECT_EQ(doc["trip"]["legs"][0]["path_edges"].Size(), 2u); // AB, BC
  EXPECT_EQ(doc["trip"]["legs"][1]["path_edges"].Size(), 1u); // CE
  EXPECT_STREQ(doc["trip"]["legs"][1]["path_edges"][0]["road_class"].GetString(),
               std::to_string(static_cast<uint32_t>(baldr::RoadClass::kTertiary)).c_str());
}
