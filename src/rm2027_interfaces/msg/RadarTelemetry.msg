# Complete team-defined v1 radar snapshot inside 0x0301 subcommand 0x0201.
# Each newly received valid radio broadcast advances sequence, even when a
# robot's numeric values repeat. This message has no artificial source-age gate.
# A changed pipeline_epoch starts a new sequence namespace; no field is inherited
# from a previous snapshot or epoch. R/B words keep official 0x0A04 enemy perspective.
std_msgs/Header header
uint32 pipeline_epoch
uint32 sequence
RadarRobot[4] robots
bool macro_known
uint16 enemy_remaining_coins
uint16 enemy_cumulative_coins
uint32 enemy_gain_word
uint32 enemy_detection_control_word
bool sentry_posture_known
uint8 sentry_posture         # Official 1..6; meaningful iff sentry_posture_known
bool armor_known
uint16 armor_x_mm            # Armor module local frame, NOT field coordinates
uint16 armor_y_mm
uint16 armor_radius_mm       # 0 means no active reinforcement information
