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
 *
 * Example: entity "e1" was seen twice as "apple" (type "apple"); a new cluster at its place labeled "cup" 0.5 is
 * associated with "e1", the vote keeps "apple" with share 0.73, so the request sets type "apple" and existence
 * probability 0.73. Had "cup" won, the request would set type "cup" and remove type "apple".
 */
void associateAndUpdate(const std::vector<ed::EntityConstPtr>& entities, const rgbd::ImageConstPtr& image, const geo::Pose3D& sensor_pose,
                        std::vector<EntityUpdate>& clusters, ed::UpdateRequest& req, LabelVotes& votes);

#endif
