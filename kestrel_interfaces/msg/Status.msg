# Kestrel's health, published once per processed frame (plot any field in Foxglove).
std_msgs/Header header

bool initialized          # the odometry has started
bool localized            # map -> odom is valid (always without a loaded map; after relocalization)
bool keyframe             # this frame became a keyframe
bool reset                # the estimator restarted at this frame
bool laser_frame_skipped  # a laser-on frame was skipped (interleave mode)

int32 keyframes
int32 loops
int32 landmarks_in_window
int32 tracked_features
int32 outliers

float64 frame_ms          # processing time of this frame
float64 solve_ms          # estimator solve (keyframes)
float64 latency_ms        # from the frame's arrival at the node to this message (queue + processing)
int32 queue_frames        # frames waiting to be processed
int32 dropped_frames      # frames dropped so far because processing fell behind (live mode)

int32 occupied_voxels
int32 changes_appeared
int32 changes_disappeared
int32 map_points_alive
int32 map_points_pruned
