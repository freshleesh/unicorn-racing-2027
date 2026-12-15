std_msgs/Header header
bool valid                    # the command is this cycle's solution
string reason                 # "" or why not: stale_odom, no_solution (keep_plan false), hold_plan, fail_decel
float32 solve_ms              # [ms] wall time of the cycle
float32 apply_delay           # [s] assumed time until the command reaches the car
float32 odom_age              # [s]
float32 s                     # [m] predicted state at apply time, track coordinates
float32 d                     # [m]
float32 command_speed
float32 command_steer
float32 ess_ratio
float32 temperature
float32 collided_ratio
float32 best_cost
uint8 retries
float32 held_s                # [s] since the first failed cycle (hold_plan, fail_decel)
uint16 failures               # consecutive failed cycles
string[] term_names
float32[] term_costs
uint8 PREDICTION_NONE=0
uint8 PREDICTION_GP=1
uint8 PREDICTION_FALLBACK=2
uint8 prediction
float32 opponent_gap_s        # [m] opponent s - ego s (0 if none)
uint8 obstacle_count
float32[] obstacles
float32 opponent_s
float32 opponent_d
float32 opponent_vs
float32 grip_scale
float32 cornering_scale
