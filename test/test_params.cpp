#include "tierlink/params.hpp"

#include <gtest/gtest.h>
#include <yaml-cpp/yaml.h>

#include <fstream>
#include <string>

namespace
{

std::string write(const std::string & name, const std::string & text)
{
  const std::string path = ::testing::TempDir() + name;
  std::ofstream(path) << text;
  return path;
}

const std::string kPackage = std::string(TIERLINK_CONFIG_DIR) + "/params.yaml";

}  // namespace

TEST(Params, ALaterFileReplacesOnlyWhatItNames)
{
  const auto local = write(
    "edge.yaml",
    "edge:\n  prefix: scv/r02\n  connect: [\"tcp/10.0.0.1:1?rel=1\", \"udp/10.0.0.1:2?rel=0\"]\n"
    "  aimd: { factor: 0.5 }\n");
  const auto base = tierlink::load_params({kPackage});
  const auto p = tierlink::load_params({kPackage, local});
  EXPECT_EQ(p.edge.prefix, "scv/r02");
  ASSERT_EQ(p.edge.connect.size(), 2u);
  EXPECT_EQ(p.edge.connect[1], "udp/10.0.0.1:2?rel=0");
  EXPECT_EQ(p.edge.aimd.factor, 0.5);
  EXPECT_EQ(p.edge.aimd.hold, base.edge.aimd.hold);
  EXPECT_EQ(p.edge.listen, base.edge.listen);
  EXPECT_EQ(p.link.batch_size, base.link.batch_size);
}

TEST(Params, AMissingFileIsAnError)
{
  EXPECT_THROW(tierlink::load_params({kPackage, ::testing::TempDir() + "absent.yaml"}), YAML::Exception);
}
