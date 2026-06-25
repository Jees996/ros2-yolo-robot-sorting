# 一帧 base 坐标系目标结果
# header.stamp 建议沿用原始检测消息的时间戳
# header.frame_id 表示 base_point 所属坐标系，例如 "base_link"

std_msgs/Header header

# 转换到 base 坐标系下的目标数组
TargetBase[] targets