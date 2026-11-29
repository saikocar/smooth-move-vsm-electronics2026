int8 SIGNAL_STOP_LINE_NONE = 0
int8 SIGNAL_STOP_LINE_NORMAL = 1
int8 SIGNAL_STOP_LINE_REGULAR_TIME = 2

int8 SIGNA_IMAGE_AREA_SELECT_ALL = 0
int8 SIGNA_IMAGE_AREA_SELECT_LEFT = 1
int8 SIGNA_IMAGE_AREA_SELECT_RIGHT = 2

Header header
uint32 id
float32 weight
int32 blinker
int32 feat_proj_x
int32 feat_proj_y
int32 velocity_KPPlus
int32 velocity_KPMinus
int32 velocity_punchPlus
int32 velocity_punchMinus
int32 velocity_windowPlus
int32 velocity_windowMinus
float64 drive_stroke
float64 brake_stroke
#int16 mb_pedal
int32 pause
int32 pauseGroup
float32 vgf_leafsize
float32 vgf_measurement_range
# ExtractedPosition[] signals
int16 microbus_pedal
int16 microbus_angle
int8 automatic_door
int8 signal_stop_line #manually set stop position for traffic signals
int16 oncoming_stop_line #stop position when there is oncoming traffic, and search range from there
int32 signal_stop_vector_correction #index correction of the signal stop position
float64 signal_stop_vector_position_correction #position correction of the signal stop position
int8 signal_image_area_select #image region in which the traffic light is detected
float64 object_stop_line
float64 object_acc_line
float64 temporary_stop_line
float64 stop_line_adjustment
float64 temporary_fixed_velocity_kmh
float64 velocity_limit_kmh #speed limit of the route
string period_signal_time_first
float64 period_signal_time_step_green
float64 period_signal_time_step_yellow
float64 period_signal_time_step_red
int8 fusion_select
float64 steer_correction
float32 lookahead_ratio
float32 minimum_lookahead_distance
float32 lookahead_ratio_magn
int8 steer_pid_on
float64 ls_ndt_yaw_correction_deg
float64 ls_gnss_yaw_correction_deg
int32 localizer_check
int32 accel_stroke_offset
float64 temporary_acceleration
float64 accel_avoidance_distance_min
float64 stop_stroke_max
float64 accel_stroke_max
float64 k_accel_p_velocity
float64 k_accel_i_velocity
float64 k_accel_d_velocity
float64 k_brake_p_velocity
float64 k_brake_i_velocity
float64 k_brake_d_velocity
int8 in_accel_mode
int8 in_brake_mode
int8 use_stopper_distance
float64 stopper_distance1
float64 stopper_distance2
float64 stopper_distance3
int8 detection_use_point_cloud
int8 detection_use_point_pillar
int8 detection_use_mobileye
float64 steer_limit_function_select_th
#float64 steer_speed_limit1_left
#float64 steer_speed_limit1_right
#float64 steer_speed_limit2_left
#float64 steer_speed_limit2_right
#float64 steer_deg
#float64 steer_deg_acc
float64 obstacle_deceleration
float64 lane_rule_deceleration
float32 position_adjustment_magn
float64 curve_rate
float64 misalignment_with_base
uint16 intersection_id #intersection ID (for SIP)
uint8 routes_id #approach ID (for SIP)
uint8 blue_arrow_flag #whether arrow signals are used (for SIP)
float64 accel_stroke_step_max #maximum of accel_stroke
float64 accel_stroke_step_min #minimum of accel_stroke
float64 brake_stroke_step_max #maximum of brake_stroke
float64 brake_stroke_step_min #minimum of brake_stroke
float64 pitch #pitch relative to the previous waypoint
int32 mpc_prediction_horizon #prediction_horizon of mpc_follower
int32 mpc_moving_average_number_of_times #moving_average_number_of_times of mpc_follower
int32 mpc_curvature_smoothing_number #curvature_smoothing_number of mpc_follower
float64 mpc_ctrl_period #changes the control period of mpc_follower (smaller = faster), for curves
float64 mpc_wheelbase #changes the wheelbase of mpc_follower; smaller values improve tracking in curves
float64 mpc_steering_tau
float64 steer_override #if -100000 or more, steer is overwritten with this value
int8 mpc_target_input #if 1, the angle of vehicle_status is used as the target value
int8 cmd_select #selects the node responsible for twist_raw and ctrl_raw  mpc=1 pure_pursuit=2
geometry_msgs/Twist global_twist #global velocity
geometry_msgs/Pose travel_waypoint #actual path driven with this waypoint
float32 avoid_adjustment_magn #the oncoming-vehicle avoidance display is shown at a y offset of this value
int8 clothoid_move #direction of the clothoid shift: 1 = change, 0 = cancel, -1 = no change
float32 clothoid_move_lane_length #shifts the route in y by this distance with a clothoid
float32 clothoid_lenght #x distance of the clothoid change
int8 auto_waypoint_change #if 1, automatic route switching is performed
int32 pub_light_color
int16 steer_actual_plus     #steering correction value for CAN
int16 steer_actual_plus_sub #steering correction value for CAN; this one is generated from the driver input
float64 gnss_latitude #latitude
float64 gnss_longitude #longitude
float64 gnss_height #GNSS height
float64 gnss_azimuth #GNSS heading
float32 ndt_yaw_correct_deg #NDT heading correction
float32 ndt_y_correct # NDT y correction
float32 gnss_yaw_correct_deg #GNSS heading correction
float32 gnss_y_correct # GNSS y correction
string signal_select_topic #topic used for the traffic-signal decision
int8 localizer_change_trigger #trigger for switching the localizer after position/heading correction by the localizer_smooth_transition node; -1 = do nothing
int16 accel_stroke_cap #stroke cap when accelerating
int16 brake_stroke_cap #stroke cap when braking
int8 use_right_arrow #whether the right-arrow signal is used
float64 intersection_length #width of the intersection (added 2022-12-29)
float64 signal_distance_to_stopline #distance from the signal stop line to the signal
LiesseXZB70MParam liesse #parameters for the Liesse vehicle
