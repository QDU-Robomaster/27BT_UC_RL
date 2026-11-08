# Team-defined 16-byte v1 payload carried by official CustomControl 0x0311.
# R/B are fixed field locations, independent of the sentry's own_team.
# Status preserves GlobalUnitStatus's official 1..4 encoding; 0 means unknown.
# header.stamp is publication time. Consumers MUST add local receipt age to
# source_age_ms; repeated publications/terminal retransmissions are not samples.
std_msgs/Header header
uint32 sample_seq
uint32 source_age_ms           # UINT32_MAX = source age unknown
uint16 outpost_r_hp
uint8 outpost_r_status
uint16 outpost_b_hp
uint8 outpost_b_status
bool outpost_r_hp_valid
bool outpost_r_status_valid
bool outpost_b_hp_valid
bool outpost_b_status_valid
