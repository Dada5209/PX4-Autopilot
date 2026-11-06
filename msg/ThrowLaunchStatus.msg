uint64 timestamp          # time since system start (microseconds)

uint8 state               # throw launch state: 0 disabled, 1 idle, 2 armed, 3 unsafe, 4 flying
bool flow_active          # true while the throw-launch flow owns the manual input
bool follow_requested     # true once the flow asked for AUTO_FOLLOW_TARGET

# TOPICS throw_launch_status
