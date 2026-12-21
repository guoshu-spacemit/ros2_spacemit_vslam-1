# Timestamp and optical frame of the rectified left image.
std_msgs/Header header
string descriptor_profile
# Row i uses pixels_xy[2*i:2*i+2] and descriptors[128*i:128*i+128].
float32[<=1000] pixels_xy
float32[<=64000] descriptors
