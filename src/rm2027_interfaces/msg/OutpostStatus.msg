# Team-defined 16-byte v1 / 26-byte v2 payload inside official CustomControl 0x0311.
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

# v2 only: official GlobalSpecialMechanism IDs 3/4, seconds with signed direction.
# Negative = opponent advancing; positive = our team advancing; zero = unchanged.
# Missing IDs or v1 input remain unknown, never inferred from the control state.
bool outpost_r_activation_known
bool outpost_b_activation_known
int32 outpost_r_activation_time_s
int32 outpost_b_activation_time_s
uint32 activation_source_age_ms # Separate GlobalSpecialMechanism age; UINT32_MAX = unknown
