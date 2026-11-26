#include <gtest/gtest.h>

#include "ed/kinect/labels.h"

#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <string>

#include <unistd.h>

namespace
{

// The format robocup_knowledge's detector_label_map writes
const char* LABEL_MAP_YAML = R"(environment: test
labels:
  - {label: "apple", kind: object, name: "apple"}
  - {label: "bottle", kind: category, name: "drink"}
  - {label: "dining_table", kind: drop}
  - {label: "person", kind: drop}
  - {label: "wine_glass", kind: category, name: "drink"}
)";

std::string writeTempFile(const std::string& content)
{
    char name[] = "/tmp/test_kinect_labels_XXXXXX";
    const int fd = mkstemp(name);
    EXPECT_GE(fd, 0);
    close(fd);
    std::ofstream(name) << content;
    return name;
}

}  // namespace

TEST(Labels, Normalize)
{
    EXPECT_EQ("dining_table", normalizeLabel("dining table"));
    EXPECT_EQ("dining_table", normalizeLabel(" Dining__Table "));
    EXPECT_EQ("hair_gel", normalizeLabel("hair-gel"));
    EXPECT_EQ("cup", normalizeLabel("CUP"));
    EXPECT_EQ("", normalizeLabel("  "));
}

TEST(Labels, LookupObjectCategoryDropAndNone)
{
    const std::string file = writeTempFile(LABEL_MAP_YAML);
    LabelMap map;
    std::string error;
    ASSERT_TRUE(map.load(file, error)) << error;
    std::remove(file.c_str());
    EXPECT_EQ(5u, map.size());

    LabelTarget t = map.lookup("apple");
    EXPECT_EQ(LabelTarget::OBJECT, t.kind);
    EXPECT_EQ("apple", t.name);

    t = map.lookup("wine glass");  // a model label with a space
    EXPECT_EQ(LabelTarget::CATEGORY, t.kind);
    EXPECT_EQ("drink", t.name);

    EXPECT_EQ(LabelTarget::DROP, map.lookup("dining table").kind);
    EXPECT_EQ(LabelTarget::DROP, map.lookup("person").kind);

    t = map.lookup("laptop");
    EXPECT_EQ(LabelTarget::NONE, t.kind);
    EXPECT_EQ("", t.name);
}

TEST(Labels, MissingOrBrokenFileGivesAnEmptyMap)
{
    LabelMap map;
    std::string error;
    EXPECT_FALSE(map.load("/does/not/exist.yaml", error));
    EXPECT_FALSE(error.empty());
    EXPECT_TRUE(map.empty());

    const std::string file = writeTempFile("labels:\n  - {label: \"cup\", kind: thing}\n");
    EXPECT_FALSE(map.load(file, error));
    std::remove(file.c_str());
    EXPECT_TRUE(map.empty());
}

TEST(LabelVotes, OneWrongDetectionDoesNotChangeTheType)
{
    LabelVotes votes;
    for (int i = 0; i < 10; ++i)
        votes.vote("e", "drink", 0.8);
    const LabelVotes::Result r = votes.vote("e", "dog", 0.9);
    EXPECT_EQ("drink", r.type);
    EXPECT_EQ("drink", r.previous_type);
    EXPECT_GT(r.share, 0.8);
    EXPECT_LT(r.share, 1.0);
}

TEST(LabelVotes, TieGoesToTheLatest)
{
    LabelVotes votes(1.0);  // no fading, so the totals are exactly equal
    EXPECT_EQ("cup", votes.vote("e", "cup", 0.5).type);
    const LabelVotes::Result r = votes.vote("e", "bowl", 0.5);
    EXPECT_EQ("bowl", r.type);
    EXPECT_EQ("cup", r.previous_type);
    EXPECT_DOUBLE_EQ(0.5, r.share);
}

TEST(LabelVotes, ReplacedObjectGetsTheNewTypeAfterAFewDetections)
{
    LabelVotes votes;
    for (int i = 0; i < 10; ++i)
        votes.vote("e", "cup", 0.8);

    int detections = 0;
    std::string type = "cup";
    while (type == "cup" && detections < 20)
    {
        type = votes.vote("e", "bowl", 0.8).type;
        ++detections;
    }
    EXPECT_EQ("bowl", type);
    EXPECT_LE(detections, 6);
}

TEST(LabelVotes, EntitiesVoteSeparatelyAndCanBeForgotten)
{
    LabelVotes votes;
    votes.vote("a", "cup", 0.9);
    EXPECT_EQ("apple", votes.vote("b", "apple", 0.5).type);

    LabelVotes::Result r = votes.vote("a", "cup", 0.9);
    EXPECT_EQ("cup", r.type);
    EXPECT_EQ("cup", r.previous_type);
    EXPECT_DOUBLE_EQ(1.0, r.share);

    votes.forget("a");
    r = votes.vote("a", "bowl", 0.3);
    EXPECT_EQ("bowl", r.type);
    EXPECT_EQ("", r.previous_type);
}

int main(int argc, char** argv)
{
    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}

TEST(LabelVotes, ExampleOfTheHeader)
{
    LabelVotes votes;
    LabelVotes::Result r = votes.vote("e1", "apple", 0.8);
    EXPECT_EQ("apple", r.type);
    EXPECT_DOUBLE_EQ(1.0, r.share);
    EXPECT_EQ("", r.previous_type);

    r = votes.vote("e1", "apple", 0.8);
    EXPECT_EQ("apple", r.type);
    EXPECT_DOUBLE_EQ(1.0, r.share);
    EXPECT_EQ("apple", r.previous_type);

    r = votes.vote("e1", "cup", 0.5);
    EXPECT_EQ("apple", r.type);
    EXPECT_NEAR(1.368 / 1.868, r.share, 1e-9);
    EXPECT_NEAR(0.73, r.share, 0.005);
    EXPECT_EQ("apple", r.previous_type);
}
