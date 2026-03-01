
需要自定义消息类型，该文件中未给出

//自定义详细类型，同一级目录进行编译
# Face bounding box with marker positions
Header header
uint64 detect_sequence
uint16 object_total
uint16 object_sequence
string label
float32 probability
geometry_msgs/Pose position
geometry_msgs/Vector3 size
