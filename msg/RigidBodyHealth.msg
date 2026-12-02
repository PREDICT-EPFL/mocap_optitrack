# Tracking health of one rigid body, published on EVERY frame Motive streams it,
# also when tracking is lost (the pose topics are silent then and their last value is stale).

std_msgs/Header header        # stamp: same clock-synced stamp as the pose; frame_id: parent_frame_id of the body

int32 body_id                 # Streaming ID in Motive
int32 frame_number            # Motive frame number (a jump > 1 means dropped packets)

bool tracking_valid           # Motive's own flag; false -> no pose is published this frame
uint8 markers_seen            # labeled markers of this body visible (not occluded) in this frame
uint8 markers_expected        # health_expected_markers from the config; 0 = not configured
float32 mean_error            # [m] Motive's mean marker error of the rigid-body fit
float32 max_residual          # [m] largest residual among the seen markers of this body
uint32 frames_since_lost      # consecutive tracked frames since tracking was (re)acquired; 0 when lost

# healthy = tracking_valid
#           && mean_error   <= health_max_mean_error
#           && markers_seen >= health_min_markers
#           && max_residual <= health_max_residual
#           && frames_since_lost >= health_min_frames_since_lost
bool healthy
