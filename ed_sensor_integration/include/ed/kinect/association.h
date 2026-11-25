#ifndef ED_SENSOR_INTEGRATION_KINECT_ASSOCATION_L_H_
#define ED_SENSOR_INTEGRATION_KINECT_ASSOCATION_L_H_

#include <vector>
#include <ed/types.h>
#include <rgbd/types.h>
#include <geolib/datatypes.h>

class EntityUpdate;
class LabelVotes;

/**
 * @brief Associate the clusters with the entities and fill the update request. The type of an entity is the winner of
 *        a vote over the types its clusters got (see LabelVotes).
 */
void associateAndUpdate(const std::vector<ed::EntityConstPtr>& entities, const rgbd::ImageConstPtr& image, const geo::Pose3D& sensor_pose,
                        std::vector<EntityUpdate>& clusters, ed::UpdateRequest& req, LabelVotes& votes);

#endif
