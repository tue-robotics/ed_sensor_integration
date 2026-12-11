#include <gtest/gtest.h>

#include "ed_sensor_integration/kinect/segmodules/sam_seg_module.h"

#include <opencv2/core.hpp>
#include <ros/time.h>

// Before its models are loaded (they load in the background after ED starts) the pipeline segments nothing, and says
// why: an update must not take that for "no objects here" (it would remove the known objects in view)
TEST(SamSegPipeline, BeforeTheModelsAreLoadedItSegmentsNothingAndSaysWhy)
{
    SamSegPipeline pipeline;
    SegmentationResult result = pipeline.process(cv::Mat::zeros(480, 640, CV_8UC3));
    EXPECT_TRUE(result.masks.empty());
    EXPECT_EQ("the segmentation models are still loading", result.error);
}

int main(int argc, char** argv)
{
    ros::Time::init();  // the pipeline logs with ROS_WARN_THROTTLE
    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
