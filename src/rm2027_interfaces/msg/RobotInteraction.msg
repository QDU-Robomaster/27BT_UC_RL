# 官方 0x0301 数据段头（通信协议表1-25）；不定义队内 user_data 内容。
std_msgs/Header header
uint8 bus
uint8 seq
uint32 tick_ms
uint16 data_cmd_id
uint16 sender_id
uint16 receiver_id
uint8[<=112] user_data
