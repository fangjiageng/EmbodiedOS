# header 是本次打包时间，frame_id 留空。只有 /robot/state 分配非零编号。
std_msgs/Header header
uint64 snapshot_id
# 内部观测由 C++ 写入，保留源时间、坐标系和真实可选数组。
sensor_msgs/JointState joints
nav_msgs/Odometry odometry
bool joints_valid
bool odom_valid
bool time_consistent
builtin_interfaces/Time joints_valid_until
builtin_interfaces/Time odom_valid_until
# 以下字段由应用层填写。健康等级沿用 DiagnosticStatus，失效时为 STALE。
builtin_interfaces/Time health_stamp
bool health_valid
uint8 health_level 3
bool controllers_ready
bool base_stopped
bool enabled
bool ready_for_preset
string execution_state
string active_preset
string reason
