# Counters the camera attaches to each frame as chunk data.
# Published when the enable_chunk_counters parameter is true.

# Same stamp as the image of this frame, so the two can be matched by equality.
std_msgs/Header header

# Frames acquired by the camera. It goes up by 1 per frame, so a larger step means
# frames were lost. It can restart from zero, for example after load_user_set.
# -1 if the camera does not provide it.
int64 frame_counter

# Trigger events received by the camera. It also counts a trigger that does not produce
# a frame, and in free-run it goes up with every frame. It is not reset by load_user_set.
# -1 if the camera does not provide it.
int64 trigger_input_counter
