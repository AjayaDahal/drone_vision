# Published by camera_node for the operator-selected person, locked by tracker ID.

std_msgs/Header header          # stamp = time the tracklet frame was processed

bool detected                   # false while the locked target is temporarily lost
int32 track_id                  # DepthAI ObjectTracker ID of the locked target, -1 if none

# Bounding box, normalized to the DETECTOR's full field of view [0, 1] (4:3 for the default
# model; the 16:9 video stream is a centred crop of it): origin top-left, x right, y down.
# center_x/center_y are the box CENTER (not its corner).
float32 center_x
float32 center_y
float32 width
float32 height

# Target position in the camera optical frame, meters: x right, y down, z forward.
# (DepthAI 3.x spatial coordinates use this convention; verified on the OAK-D.)
bool spatial_valid              # false when stereo depth was unavailable for the box
float32 x_m
float32 y_m
float32 z_m
