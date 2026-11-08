# One enemy robot in the team-defined radar telemetry snapshot.
# Robot order is [heavy 1, infantry 3, infantry 4, sentry 7]. Each known flag is
# independent. Unknown HP is 65535, never a synthetic death report (HP=0).
uint16 official_robot_id
bool position_known
bool visible                 # Current radar visibility; requires position_known
float32 x_m                  # Official field frame; meaningful iff position_known
float32 y_m
bool hp_known
uint16 hp
bool ammo_known
uint16 ammo
bool buff_known
uint8 healing_buff           # Percent of maximum HP per second
uint16 cooling_buff          # Additional heat cooling per second
uint8 defence_buff           # Percent
uint8 negative_defence_buff  # Percent
uint16 attack_buff           # Percent
bool major_status_known
uint8 major_status           # Official 0 alive / 1 defeated / 2 invincible / 3 invincible and weakened
