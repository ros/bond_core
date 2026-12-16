std_msgs/Header header
string id  # ID of the bond
string instance_id  # Unique ID for an individual in a bond
bool active

# Including the timeouts for the bond makes it easier to debug mis-matches
# between the two sides.
float32 heartbeat_timeout
float32 heartbeat_period

# Wall-clock time (nanoseconds since the epoch) when this instance was created.
# Lets a bond tell a restarted sister from a stale one: the newer instance wins.
# 0 means unknown, e.g. an implementation that predates this field.
int64 instance_start_ns
