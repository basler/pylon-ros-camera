# Counters the camera attaches to each frame as chunk data.
# Published when the enable_chunk_counters parameter is true.

# Same stamp as the image of this frame, so the two can be matched by equality.
std_msgs/Header header

# Frames acquired by the camera. It goes up by 1 per frame, so a larger step means
# frames were lost. It restarts from zero after load_user_set, and after a restart of
# the node on some cameras (acA5472).
# -1 if the camera does not provide it.
int64 frame_counter

# Trigger events received by the camera. It also counts a trigger that does not produce
# a frame, and in free-run it goes up with every frame. It is not reset by load_user_set
# or by a restart of the node. Pulses that arrive while the camera is not acquiring
# (node start, load_user_set) are not counted. Cameras on the same trigger line keep a
# constant difference, which changes only by the pulses a camera did not count.
# -1 if the camera does not provide it.
int64 trigger_input_counter
