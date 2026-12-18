# Turkey's health, published once per processed frame (plot any field in Foxglove).
std_msgs/Header header

bool initialized          # the odometry has started
bool localized            # map -> odom is valid (always without a loaded map; after relocalization)
bool localization_only    # the loaded map is frozen: localizing in it, not extending it
bool keyframe             # this frame became a keyframe
bool reset                # the estimator restarted at this frame
bool standstill           # IMU and image agree the body is still (pose held, ZUPT)
bool laser_frame_skipped  # a laser-on frame was skipped (interleave mode)

int32 keyframes
int32 loops
int32 landmarks_in_window
int32 tracked_features
int32 outliers

float64 frame_ms          # processing time of this frame (front end + estimator + inline loop closure)
float64 frontend_ms       # front end (feature tracking) of this frame
float64 estimator_ms      # estimator of this frame; with estimator.pipelined it runs on its own
                          # thread while the next frame's front end runs
float64 solve_ms          # estimator solve (keyframes)
float64 latency_ms        # from the frame's arrival at the node to this message (queue + processing)
int32 queue_frames        # frames waiting to be processed
int32 dropped_frames      # frames dropped so far because processing fell behind (live mode)
int32 stale_frames        # frames dropped because their stamp was not newer than the last one:
                          # a second publisher on the input topics (another replay, the driver)
int32 input_publishers    # most publishers seen on one input topic (1 is normal; >1 = mixed input)

int32 occupied_voxels
int32 changes_appeared
int32 changes_disappeared
int32 map_points_alive
int32 map_points_pruned

# Uncertainty of the newest keyframe (1σ, odom frame), from the VIO window's marginal covariance
# (computed off the tracking thread every covariance_period_s). Position and yaw grow with
# travel (unobservable for VIO); tilt stays bounded by gravity. 0 until available.
float64 position_sigma_m
float64 yaw_sigma_deg
float64 tilt_sigma_deg
float64 covariance_ms
