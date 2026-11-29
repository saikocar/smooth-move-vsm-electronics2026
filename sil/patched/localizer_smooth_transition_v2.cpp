#include <ros/ros.h>
#include <std_msgs/Int8.h>
#include <std_msgs/Int32.h>
#include <geometry_msgs/TwistStamped.h>
#include <geometry_msgs/PoseStamped.h>
#include <cmath>
#include <autoware_config_msgs/ConfigLocalizerSmoothTransition.h>
#include <autoware_msgs/WaypointParam.h>
#include <autoware_msgs/DifferenceToWaypointDistance.h>
#include <autoware_msgs/LocalizerCorrect.h>

double sign(double A){
    return (A>0)-(A<0);
}

class LocalizerSmoothTransition
{
private:
	//const double CORRECT_HZ = 10;//!<period of the timer that publishes the localizer correction
	//const double RETURN_HZ = 10;//!<period of the timer that returns the adjusted localizer to its original state after the localizer change

	const double angle_th_deg_ = 1;//!<heading check for switching passes when the angle (deg) difference of the compared localizers is at most this
	const double distance_th_ = 0.02;//!<distance check for switching passes when the distance difference of the compared localizers is at most this

	const int LOCALIZER_NONE = -1;
	const int LOCALIZER_NDT = 0;
	const int LOCALIZER_GNSS = 1;

	ros::NodeHandle nh_;
	ros::NodeHandle pnh_;

	ros::Publisher pub_smooth_transition_correct_ndt_;//!<correction sent to the gnss localizer node
	ros::Publisher pub_smooth_transition_correct_gnss_;//!<correction sent to the gnss localizer node
	ros::Publisher pub_localizer_select_;//!<announces the localizer change
	ros::Publisher pub_smooth_transition_correct_diff_;

	ros::Subscriber sub_config_;//!<config of this node
	ros::Subscriber sub_localizer_select_num_;//!<current localizer type
	ros::Subscriber sub_localizer_smooth_chage_;//!<simple entry point for requesting a localizer switch
	ros::Subscriber sub_waypoint_param_;//!<current waypoint information
	ros::Subscriber sub_difference_to_waypoint_distance_ndt_;//!<difference between the current ndt localizer and the route
	ros::Subscriber sub_localizer_ndt_correct_;//!<current correction of the ndt localizer
	ros::Subscriber sub_difference_to_waypoint_distance_gnss_;//!<difference between the current gnss localizer and the route
	ros::Subscriber sub_localizer_gnss_correct_;//!<current correction of the gnss localizer
	ros::Subscriber sub_current_velocity_;
	// 2026-11-07: measure the difference of the two localizers directly from the poses (not via the route points). Switch after the corrected position has arrived
	ros::Subscriber sub_ndt_pose_, sub_gnss_pose_;
	geometry_msgs::PoseStamped ndt_pose_, gnss_pose_;
	bool read_ndt_pose_ = false, read_gnss_pose_ = false;
	bool use_pose_diff_ = true;       //!< true: measure the difference directly from the poses / false: as before, difference of the offsets to the route points
	bool wait_corrected_pose_ = true; //!< true: after sending the correction, switch once the position of the incoming source has been received twice
	double max_pose_stamp_gap_ = 0.15;//!< if the time stamps of the two poses differ by more than this, fall back to the previous method [s]
	int pending_select_ = -1;         //!< source waiting to be switched to (-1: none)
	int pending_count_ = 0;
	ros::Time pending_since_;
	ros::Timer pending_timeout_timer_;

	ros::Timer correct_timer_;//!<loop timer that runs when a localizer change command arrives and adjusts the target localizer
	ros::Timer return_timer_;//!<loop timer that returns the adjusted localizer to its original state after the localizer has been changed
	ros::Timer final_timer_;//!<final adjustment timer of the localizer
	ros::Time final_end_time_;//!<time at which final_timer_ processing ends

	//double angle_correct_add_deg_;// = 2.0 / CORRECT_HZ;//!<angle (deg) correction added per timer period
	//double distance_correct_add_;// = 0.1 / CORRECT_HZ;//!<distance correction added per timer period

	autoware_config_msgs::ConfigLocalizerSmoothTransition config_;//!<config of this node
	int localizer_select_num_;//!<current localizer type
	int localizer_select_change_;//!<current localizer change command
	bool processing_;

	autoware_msgs::DifferenceToWaypointDistance distance_ndt_;//!<difference between the current ndt localizer and the route
	bool read_distance_ndt_;//!<whether distance_ndt_ has been received
	autoware_msgs::LocalizerCorrect correct_ndt_localizer_;//!<current correction of the ndt localizer
//	autoware_msgs::LocalizerCorrect correct_ndt_localizer_change_before_;//!<correct_ndt_localizer_ before the localizer switch
//	autoware_msgs::LocalizerCorrect correct_ndt_localizer_change_correct_send_;//!<correction sent to ndt during the localizer adjustment

	autoware_msgs::DifferenceToWaypointDistance distance_gnss_;//!<difference between the current gnss localizer and the route
	bool read_distance_gnss_;//!<whether distance_gnss_ has been received
	autoware_msgs::LocalizerCorrect correct_gnss_localizer_;//!<current correction of the gnss localizer
//	autoware_msgs::LocalizerCorrect correct_gnss_localizer_change_before_;//!<correct_gnss_localizer_ before the localizer switch
//	autoware_msgs::LocalizerCorrect correct_gnss_localizer_change_correct_send_;//!<correction sent to gnss during the localizer adjustment
	geometry_msgs::TwistStamped current_velocity_;

	autoware_msgs::LocalizerCorrect correct_localizer_change_before_;//!<correct_ndt_localizer_ or correct_gnss_localizer_ before the localizer switch

	autoware_msgs::LocalizerCorrect correct_localizer_change_return_send_;//!<correction sent when returning the localizer

	void callbackConfig(const autoware_config_msgs::ConfigLocalizerSmoothTransition::ConstPtr &msg)
	{
#if 0
		correct_timer_ = nh_.createTimer(ros::Duration(1.0 / msg->correct_hz), &LocalizerSmoothTransition::callbackCorrectTimer, this);
		correct_timer_.stop();
		return_timer_ = nh_.createTimer(ros::Duration(1.0/ msg->return_hz), &LocalizerSmoothTransition::callbackReturnTimer, this);
		return_timer_.stop();
		config_ = *msg;
#endif
	}

	void callbackLocalizerSelectNum(const std_msgs::Int32::ConstPtr &msg)
	{
		localizer_select_num_ = msg->data;
	}

	//if there is a localizer switch command, keep the switch information in localizer_select_change_
	//do nothing if the current localizer and the target localizer are the same
	void localizerSelectChange(const int8_t trigger)
	{
		if(read_distance_ndt_ == false || read_distance_gnss_ == false) return;
		if(processing_ == true) return;

		//get the differences in distance and angle
		double distance_diff = distance_ndt_.baselink_distance - distance_gnss_.baselink_distance;
		double angle_diff = (distance_ndt_.baselink_angular - distance_gnss_.baselink_angular) * 180 / M_PI;
		// 2026-11-07: in curves, the difference of the offsets to the route points has an error because the two localizers refer to different points (the heading changes by about 2 deg per point).
		// Measure directly from the two poses. Signs as before (distance_diff positive when GNSS is to the left of NDT, angle_diff = ψ_GNSS - ψ_NDT [deg]).
		if(use_pose_diff_ && read_ndt_pose_ && read_gnss_pose_ &&
		   std::fabs((ndt_pose_.header.stamp - gnss_pose_.header.stamp).toSec()) <= max_pose_stamp_gap_)
		{
			const double yn = yawOf(ndt_pose_), yg = yawOf(gnss_pose_);
			const double dx = gnss_pose_.pose.position.x - ndt_pose_.pose.position.x;
			const double dy = gnss_pose_.pose.position.y - ndt_pose_.pose.position.y;
			const double ref = yn;
			const double route_distance_diff = distance_diff, route_angle_diff = angle_diff;
			distance_diff = -std::sin(ref) * dx + std::cos(ref) * dy;
			angle_diff = wrapDeg((yg - yn) * 180 / M_PI);
			ROS_INFO("smooth_transition: diff from poses d=%.3f m psi=%.3f deg (route-based d=%.3f psi=%.3f)",
				distance_diff, angle_diff, route_distance_diff, route_angle_diff);
		}
		else
		{
			ROS_WARN("smooth_transition: diff from route (pose diff unavailable) d=%.3f psi=%.3f", distance_diff, angle_diff);
		}


		//if there is a localizer switch command, keep the switch information in localizer_select_change_
		//do nothing if the current localizer and the target localizer are the same
		if(trigger != LOCALIZER_NONE && localizer_select_num_ !=  trigger)
		{
			//!< thresholds for switching (values still to be verified)
			if (abs(distance_diff) > 0.80 || abs(angle_diff) > 3.0)
			{
				autoware_msgs::LocalizerCorrect diff_pub;
				diff_pub.distance_correct = distance_diff;
				diff_pub.angle_correct_deg = angle_diff;
				pub_smooth_transition_correct_diff_.publish(diff_pub);
				processing_ = false;
				return;
			}
			if(trigger == LOCALIZER_NDT)
			{
				localizer_select_change_ = LOCALIZER_NDT;
				correct_localizer_change_before_ = correct_ndt_localizer_;
				correct_localizer_change_return_send_ = correct_localizer_change_before_;
				correct_localizer_change_return_send_.angle_correct_deg -= angle_diff;
				correct_localizer_change_return_send_.distance_correct -= distance_diff;
//				correct_timer_.start();
				processing_ = true;
				pub_smooth_transition_correct_ndt_.publish(correct_localizer_change_return_send_);
			}
			else if(trigger == LOCALIZER_GNSS)
			{
				localizer_select_change_ = LOCALIZER_GNSS;
				correct_localizer_change_before_ = correct_gnss_localizer_;
				correct_localizer_change_return_send_ = correct_localizer_change_before_;
				correct_localizer_change_return_send_.angle_correct_deg += angle_diff;
				correct_localizer_change_return_send_.distance_correct += distance_diff;
				pub_smooth_transition_correct_gnss_.publish(correct_localizer_change_return_send_);
//				correct_timer_.start();
				processing_ = true;
			}
			if(wait_corrected_pose_)
			{
				// switch after the corrected position has arrived (so that no uncorrected position reaches the controller at the moment of the handover)
				pending_select_ = localizer_select_change_;
				pending_count_ = 0;
				pending_since_ = ros::Time::now();
				pending_timeout_timer_.stop();
				pending_timeout_timer_.setPeriod(ros::Duration(0.5));
				pending_timeout_timer_.start();
			}
			else
				doSwitch();
		}
	}

	void doSwitch()
	{
		pending_select_ = -1;
		pending_timeout_timer_.stop();
		std_msgs::Int32 select;
		select.data = localizer_select_change_;
		pub_localizer_select_.publish(select);
		return_timer_.start();
	}

	void onIncomingPose(int source, const ros::Time &stamp)
	{
		if(pending_select_ != source) return;
		if(stamp <= pending_since_) return;  // positions stamped before the correction was sent are not counted
		if(++pending_count_ >= 2)
		{
			ROS_INFO("smooth_transition: switch after %.3f s (corrected pose received)", (ros::Time::now() - pending_since_).toSec());
			doSwitch();
		}
	}

	void callbackPendingTimeout(const ros::TimerEvent&)
	{
		if(pending_select_ < 0) return;
		ROS_WARN("smooth_transition: corrected pose not received in 0.5 s, switching anyway");
		doSwitch();
	}

	static double yawOf(const geometry_msgs::PoseStamped &p)
	{
		const auto &q = p.pose.orientation;
		return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
	}
	static double wrapDeg(double a)
	{
		while(a > 180) a -= 360;
		while(a < -180) a += 360;
		return a;
	}
	void callbackNdtPose(const geometry_msgs::PoseStamped::ConstPtr &msg)
	{
		ndt_pose_ = *msg; read_ndt_pose_ = true;
		onIncomingPose(LOCALIZER_NDT, msg->header.stamp);
	}
	void callbackGnssPose(const geometry_msgs::PoseStamped::ConstPtr &msg)
	{
		gnss_pose_ = *msg; read_gnss_pose_ = true;
		onIncomingPose(LOCALIZER_GNSS, msg->header.stamp);
	}

	void callbackLocalizerSmoothChange(const std_msgs::Int8::ConstPtr &msg)
	{
		localizerSelectChange(msg->data);
	}

	void callbackWaypointParam(const autoware_msgs::WaypointParam::ConstPtr &msg)
	{
		localizerSelectChange(msg->localizer_change_trigger);
	}

	void callbackDifferenceToWaypointDistanceNdt(const autoware_msgs::DifferenceToWaypointDistance::ConstPtr &msg)
	{
		distance_ndt_ = *msg;
		read_distance_ndt_ = true;
	}

	void callbackDifferenceToWaypointDistanceGnss(const autoware_msgs::DifferenceToWaypointDistance::ConstPtr &msg)
	{
		distance_gnss_ = *msg;
		read_distance_gnss_ = true;
	}

	void callbackCorrectNdt(const autoware_msgs::LocalizerCorrect::ConstPtr &msg)
	{
		correct_ndt_localizer_ = *msg;
	}

	void callbackCorrectGnss(const autoware_msgs::LocalizerCorrect::ConstPtr &msg)
	{
		correct_gnss_localizer_ = *msg;
	}

#if 0
	void callbackCorrectTimer(const ros::TimerEvent& e)
	{
		bool first_check = true;
		if(read_distance_ndt_ == false || read_distance_gnss_ == false) first_check = false;
		if(localizer_select_num_ == LOCALIZER_NONE) first_check = false;
		if(localizer_select_num_ == localizer_select_change_) first_check = false;
		if(first_check == false)
		{
			correct_timer_.stop();
			return_timer_.stop();
			localizer_select_change_ = LOCALIZER_NONE;
		}

		//get the differences in distance and angle
		const double distance_diff = distance_ndt_.baselink_distance - distance_gnss_.baselink_distance;
		std::cout << "distance_diff," << distance_diff << std::endl;
		const double angle_diff = (distance_ndt_.baselink_angular - distance_gnss_.baselink_angular) * 180 / M_PI;
		autoware_msgs::LocalizerCorrect diff_pub;
		diff_pub.distance_correct = distance_diff;
		diff_pub.angle_correct_deg = angle_diff;
		pub_smooth_transition_correct_diff_.publish(diff_pub);

		//switch the localizer if the distance and angle differences are below the thresholds
		if(std::abs(distance_diff) <= distance_th_ && std::abs(angle_diff) <= angle_th_deg_)
		{
			std_msgs::Int32 select;
			select.data = localizer_select_change_;
			pub_localizer_select_.publish(select);
			correct_timer_.stop();
			return_timer_.start();
			if(localizer_select_change_ == LOCALIZER_NDT)
				correct_localizer_change_return_send_ = correct_ndt_localizer_change_correct_send_;
			else if(localizer_select_change_ == LOCALIZER_GNSS)
				correct_localizer_change_return_send_ = correct_gnss_localizer_change_correct_send_;
			return;
		}

		int distance_add_sign = (sign(distance_diff) < 0) ? 1 : -1;
		int angle_add_sign = (sign(angle_diff) < 0) ? 1 : -1;
		double angle_correct_add_deg = config_.angle_return_1second_deg / config_.correct_hz;
		double distance_correct_add = config_.y_distance_return_1second / config_.correct_hz;
		if(localizer_select_change_ == LOCALIZER_NDT)
		{
			correct_ndt_localizer_change_correct_send_.header.stamp = ros::Time::now();
			correct_ndt_localizer_change_correct_send_.distance_correct  += distance_add_sign * distance_correct_add;
			correct_ndt_localizer_change_correct_send_.angle_correct_deg += angle_add_sign * angle_correct_add_deg;			
			pub_smooth_transition_correct_ndt_.publish(correct_ndt_localizer_change_correct_send_);
		}
		else if(localizer_select_change_ == LOCALIZER_GNSS)
		{//std::cout << std::abs(distance_diff) << "," << distance_th_ << "," << distance_add_sign * distance_correct_add << std::endl;
			correct_gnss_localizer_change_correct_send_.header.stamp = ros::Time::now();
			correct_gnss_localizer_change_correct_send_.distance_correct += distance_add_sign * distance_correct_add;
			correct_gnss_localizer_change_correct_send_.angle_correct_deg += angle_add_sign * angle_correct_add_deg;			
			pub_smooth_transition_correct_gnss_.publish(correct_gnss_localizer_change_correct_send_);
		}
	}
#endif

	bool is_begin = true;
	// 2026-11-24 selectable recovery law (second review round). The default "rate" is the fixed rate used on the vehicle (original code below).
	//   smooth      : quintic polynomial 10x^3-15x^4+6x^5. Position, rate and acceleration are continuous at both ends (the curvature of the vehicle path is continuous).
	//                 The recovery time T is the shortest that respects both the rate limit r (existing 0.1 m/s, 0.1 deg/s) and the acceleration limit a: T = max(1.875|D|/r, sqrt(5.7735|D|/a))
	//   fixed_time  : linear recovery over a fixed time T (interpolation)
	//   exponential : first-order lag with time constant tau (as in Hasegawa 2023, Tanifuji 2025). Ends when the remainder is below 0.5 mm and 0.005 deg
	std::string recovery_mode_ = "rate";
	double recovery_time_s_ = 2.0, recovery_tau_s_ = 2.0;
	double smooth_acc_d_ = 0.05, smooth_acc_psi_deg_ = 0.05;   // acceleration limits of smooth and jerk [m/s^2], [deg/s^2]
	double jerk_d_ = 0.1, jerk_psi_deg_ = 0.1;                  // jerk limits of jerk [m/s^3], [deg/s^3]
	//   jerk        : shortest jerk-limited profile (7 phases: jerk +j,0,-j,0,-j,0,+j) respecting rate r, acceleration a and jerk j.
	//                 At constant vehicle speed the second derivative of the correction corresponds to curvature and the third to the rate of change of curvature (steering-wheel rate),
	//                 so the phases in which curvature changes in proportion to distance are clothoids.
	struct SCurve { double T = 0, D = 0; double seg[7] = {0}; double jk = 0; };
	static SCurve makeSCurve(double D, double V, double A, double J)
	{   // from 0 to D (>=0), from rest to rest
		SCurve c; c.D = D; c.jk = J;
		if (D <= 0 || V <= 0 || A <= 0 || J <= 0) return c;
		auto accel_time = [&](double v, double &tj) { if (v * J >= A * A) { tj = A / J; return tj + v / A; } tj = std::sqrt(v / J); return 2 * tj; };
		double tj, ta = accel_time(V, tj), v = V;
		if (V * ta > D) {   // the rate limit is not reached: solve for the reachable rate v (v*ta(v) = D)
			double vq = (-(A / J) + std::sqrt((A / J) * (A / J) + 4 * D / A)) * A / 2;   // case in which the acceleration limit is reached
			v = (vq * J >= A * A) ? vq : std::cbrt(D * D * J / 4);
			ta = accel_time(v, tj);
		}
		const double tv = std::max(0.0, (D - v * ta) / v);
		const double tc = std::max(0.0, ta - 2 * tj);
		double sg[7] = {tj, tc, tj, tv, tj, tc, tj};
		for (int i = 0; i < 7; i++) { c.seg[i] = sg[i]; c.T += sg[i]; }
		return c;
	}
	static double sCurveFraction(const SCurve &c, double t)
	{   // recovered fraction 0->1
		if (c.D <= 0 || c.T <= 0) return 1.0;
		if (t >= c.T) return 1.0;
		const double jj[7] = {c.jk, 0, -c.jk, 0, -c.jk, 0, c.jk};
		double p = 0, v = 0, a = 0, rem = std::max(0.0, t);
		for (int i = 0; i < 7 && rem > 0; i++) {
			const double h = std::min(rem, c.seg[i]), j = jj[i];
			p += v * h + a * h * h / 2 + j * h * h * h / 6; v += a * h + j * h * h / 2; a += j * h; rem -= h;
		}
		return std::min(1.0, std::max(0.0, p / c.D));
	}
	SCurve sc_d_, sc_a_;
	ros::Time ret_t0_;
	static double profileFraction(const std::string &mode, double t, double T, double tau)
	{   // recovered fraction 0->1
		if (mode == "exponential") return 1.0 - std::exp(-t / tau);
		if (T <= 1e-6) return 1.0;
		double x = std::min(1.0, std::max(0.0, t / T));
		if (mode == "fixed_time") return x;
		return x * x * x * (10.0 - 15.0 * x + 6.0 * x * x);   // smooth
	}
	void callbackReturnTimer(const ros::TimerEvent& e)
	{
		static double angle_correct_deg_send; // 2026-11-07 static added (from the second call on, the variable was read uninitialized)//adjustment value (angle) sent when the adjustment timer ended
		static double angle_correct_deg_before; // 2026-11-07 static added (from the second call on, the variable was read uninitialized)//adjustment value (angle) before the adjustment timer started
		static double distance_correct_send; // 2026-11-07 static added (from the second call on, the variable was read uninitialized)//adjustment value (distance) sent when the adjustment timer ended
		static double distance_correct_before; // 2026-11-07 static added (from the second call on, the variable was read uninitialized)//adjustment value (distance) before the adjustment timer started

		if (is_begin) {
			if(localizer_select_change_ == LOCALIZER_NDT)
			{
				angle_correct_deg_send = correct_localizer_change_return_send_.angle_correct_deg;
				angle_correct_deg_before = correct_localizer_change_before_.angle_correct_deg;
				distance_correct_send = correct_localizer_change_return_send_.distance_correct;
				distance_correct_before = correct_localizer_change_before_.distance_correct;
			}
			else
			{
				angle_correct_deg_send = correct_localizer_change_return_send_.angle_correct_deg;
				angle_correct_deg_before = correct_localizer_change_before_.angle_correct_deg;
				distance_correct_send = correct_localizer_change_return_send_.distance_correct;
				distance_correct_before = correct_localizer_change_before_.distance_correct;
			}
			is_begin = false;
			ret_t0_ = e.current_real;
		}
		if (recovery_mode_ != "rate")
		{   // recovery laws whose profile is defined in time (the fixed-rate recovery of the vehicle is the original code below)
			const double t = (e.current_real - ret_t0_).toSec() + 1.0 / config_.return_hz;  // start recovering from the first period (as in the original code)
			const double Dd = distance_correct_before - distance_correct_send, Da = angle_correct_deg_before - angle_correct_deg_send;
			double Td = recovery_time_s_, Ta = recovery_time_s_;
			if (recovery_mode_ == "jerk" && t <= 1.5 / config_.return_hz) {   // determine the profile once at the start of the recovery
				sc_d_ = makeSCurve(std::fabs(Dd), config_.y_distance_return_1second, smooth_acc_d_, jerk_d_);
				sc_a_ = makeSCurve(std::fabs(Da), config_.angle_return_1second_deg, smooth_acc_psi_deg_, jerk_psi_deg_);
			}
			if (recovery_mode_ == "smooth") {
				Td = std::max(1.875 * std::fabs(Dd) / config_.y_distance_return_1second, std::sqrt(5.7735 * std::fabs(Dd) / smooth_acc_d_));
				Ta = std::max(1.875 * std::fabs(Da) / config_.angle_return_1second_deg, std::sqrt(5.7735 * std::fabs(Da) / smooth_acc_psi_deg_));
			}
			double fd = profileFraction(recovery_mode_, t, Td, recovery_tau_s_), fa = profileFraction(recovery_mode_, t, Ta, recovery_tau_s_);
			if (recovery_mode_ == "jerk") { fd = sCurveFraction(sc_d_, t); fa = sCurveFraction(sc_a_, t); }
			double nd = distance_correct_send + fd * Dd, na = angle_correct_deg_send + fa * Da;
			bool done_d = (recovery_mode_ == "exponential") ? std::fabs(distance_correct_before - nd) < 0.0005 : fd >= 1.0;
			bool done_a = (recovery_mode_ == "exponential") ? std::fabs(angle_correct_deg_before - na) < 0.005 : fa >= 1.0;
			if (done_d) nd = distance_correct_before;
			if (done_a) na = angle_correct_deg_before;
			correct_localizer_change_return_send_.distance_correct = nd;
			correct_localizer_change_return_send_.angle_correct_deg = na;
			correct_localizer_change_return_send_.header.stamp = e.current_real;
			if(localizer_select_change_ == LOCALIZER_NDT)
				pub_smooth_transition_correct_ndt_.publish(correct_localizer_change_return_send_);
			else if(localizer_select_change_ == LOCALIZER_GNSS)
				pub_smooth_transition_correct_gnss_.publish(correct_localizer_change_return_send_);
			if (done_d && done_a)
			{
				is_begin = true;
				return_timer_.stop();
				final_timer_.start();
				final_end_time_ = ros::Time(e.current_real.sec + 1, e.current_real.nsec);
			}
			return;
		}
		std::cout << "is_begin:" << is_begin << std::endl;
		std::cout << "angle_correct_deg_before:" << angle_correct_deg_before << std::endl;
		std::cout << "angle_correct_deg_send:" << angle_correct_deg_send << std::endl;

		double angle_diff_deg = angle_correct_deg_before - angle_correct_deg_send;//angle to recover at the start of the return loop
		double distance_diff = distance_correct_before - distance_correct_send;//distance to recover at the start of the return loop
		int sign_angle_diff_deg = sign(angle_diff_deg);//direction of the angle recovery (0 if angle_diff_deg is 0)
		int sign_distance_diff = sign(distance_diff);//direction of the distance recovery (0 if distance_diff is 0)

		double return_angle_deg = sign_angle_diff_deg * config_.angle_return_1second_deg / config_.return_hz;//angle recovery step in this loop
		double next_angle_deg = correct_localizer_change_return_send_.angle_correct_deg + return_angle_deg;//angle correct value published in this loop
		std::cout << "return_angle_deg:" << return_angle_deg << " angle_correct_deg:" << correct_localizer_change_return_send_.angle_correct_deg << " next_angle_deg:" << next_angle_deg << std::endl;
		std::cout << "angle_correct_deg_before" << angle_correct_deg_before << std::endl;
		
		//if the angle overshoots in the recovery direction, use the value from just before the adjustment
		if(sign_angle_diff_deg == -1)//negative
		{
			if(next_angle_deg > angle_correct_deg_before)
				correct_localizer_change_return_send_.angle_correct_deg = next_angle_deg;
			else
				correct_localizer_change_return_send_.angle_correct_deg = angle_correct_deg_before;
		}
		else if(sign_angle_diff_deg == 1)//positive
		{
			if(next_angle_deg < angle_correct_deg_before)
				correct_localizer_change_return_send_.angle_correct_deg = next_angle_deg;
			else
				correct_localizer_change_return_send_.angle_correct_deg = angle_correct_deg_before;
		}
		else//equal
			correct_localizer_change_return_send_.angle_correct_deg = angle_correct_deg_before;

		double return_distance = sign_distance_diff * config_.y_distance_return_1second / config_.return_hz;//distance recovery step in this loop
		double next_distance = correct_localizer_change_return_send_.distance_correct + return_distance;//distance correct value published in this loop
		std::cout << "return_distance:" << return_distance << " distance_correct:" << correct_localizer_change_return_send_.distance_correct << " next_distance:" << next_distance << std::endl;
		std::cout << "distance_correct_before" << distance_correct_before << std::endl;

		//if the distance overshoots in the recovery direction, use the value from just before the adjustment
		if(sign_distance_diff == -1)//negative (to the left)
		{
			if(next_distance > distance_correct_before)
				correct_localizer_change_return_send_.distance_correct = next_distance;
			else
				correct_localizer_change_return_send_.distance_correct = distance_correct_before;
		}
		else if(sign_distance_diff == 1)//positive (to the right)
		{
			if(next_distance < distance_correct_before)
				correct_localizer_change_return_send_.distance_correct = next_distance;
			else
				correct_localizer_change_return_send_.distance_correct = distance_correct_before;
		}
		else//equal
			correct_localizer_change_return_send_.distance_correct = distance_correct_before;

		correct_localizer_change_return_send_.header.stamp = e.current_real;
		if(localizer_select_change_ == LOCALIZER_NDT)
			pub_smooth_transition_correct_ndt_.publish(correct_localizer_change_return_send_);
		else if(localizer_select_change_ == LOCALIZER_GNSS)
			pub_smooth_transition_correct_gnss_.publish(correct_localizer_change_return_send_);

		std::cout << "angle_correct_deg" << correct_localizer_change_return_send_.angle_correct_deg << " angle_correct_deg_before" << angle_correct_deg_before << std::endl;
		std::cout << "distance_correct" << correct_localizer_change_return_send_.distance_correct << " distance_correct_before" << distance_correct_before << std::endl;

		if(correct_localizer_change_return_send_.angle_correct_deg == angle_correct_deg_before &&
			correct_localizer_change_return_send_.distance_correct == distance_correct_before)
		{
			//check for completion
			is_begin = true;
			return_timer_.stop();
			//localizer_select_change_ = LOCALIZER_NONE
			final_timer_.start();
			final_end_time_ = ros::Time(e.current_real.sec + 1, e.current_real.nsec);
		}
	}

	void callbackFinalTimer(const ros::TimerEvent& e)
	{
		if(final_end_time_ < e.current_real)
		{
			localizer_select_change_ = LOCALIZER_NONE;
			final_timer_.stop();
			processing_ = false;
		}

		autoware_msgs::LocalizerCorrect ret;
		ret.header.stamp = e.current_real;
		if(localizer_select_change_ == LOCALIZER_NDT)
		{
			std::cout << "final_ndt," << correct_localizer_change_before_.distance_correct << "," << correct_localizer_change_before_.angle_correct_deg << std::endl;
			ret.distance_correct = correct_localizer_change_before_.distance_correct;
			ret.angle_correct_deg = correct_localizer_change_before_.angle_correct_deg;
			pub_smooth_transition_correct_ndt_.publish(ret);
		}
		else if(localizer_select_change_ == LOCALIZER_GNSS)
		{
			std::cout << "final_gnss," << correct_localizer_change_before_.distance_correct << "," << correct_localizer_change_before_.angle_correct_deg << std::endl;
			ret.distance_correct = correct_localizer_change_before_.distance_correct;
			ret.angle_correct_deg = correct_localizer_change_before_.angle_correct_deg;
			pub_smooth_transition_correct_gnss_.publish(ret);
		}
	}

	void callbackCurrentVelocity(const geometry_msgs::TwistStamped::ConstPtr &msg)
	{
		current_velocity_ = *msg;
	}
public:
	LocalizerSmoothTransition(const ros::NodeHandle nh, const ros::NodeHandle pnh)
		: nh_(nh)
		, pnh_(pnh)
		, localizer_select_num_(LOCALIZER_NONE)
		, localizer_select_change_(LOCALIZER_NONE)
		//, angle_correct_add_deg_(2.0/10)
		//, distance_correct_add_(0.1/10)
		, read_distance_ndt_(false)
		, read_distance_gnss_(false)
		, processing_(false)
	{
		pub_smooth_transition_correct_ndt_ = nh_.advertise<autoware_msgs::LocalizerCorrect>("/smooth_transition_correct_ndt", 10, false);
		pub_smooth_transition_correct_gnss_ = nh_.advertise<autoware_msgs::LocalizerCorrect>("/smooth_transition_correct_gnss", 10, false);
		pub_localizer_select_ = nh_.advertise<std_msgs::Int32>("/localizer_select", 10, false);
		pub_smooth_transition_correct_diff_ = nh_.advertise<autoware_msgs::LocalizerCorrect>("/smooth_transition_correct_diff", 10, false);

		sub_config_ = nh_.subscribe<autoware_config_msgs::ConfigLocalizerSmoothTransition>(
			"/config/localizer_smooth_transition", 10, &LocalizerSmoothTransition::callbackConfig, this);
		sub_localizer_select_num_ = nh_.subscribe<std_msgs::Int32>(
			"/localizer_select_num", 10, &LocalizerSmoothTransition::callbackLocalizerSelectNum, this);
		sub_localizer_smooth_chage_ = nh_.subscribe<std_msgs::Int8>(
			"/localizer_smooth_change", 10, &LocalizerSmoothTransition::callbackLocalizerSmoothChange, this);
		sub_waypoint_param_ = nh_.subscribe<autoware_msgs::WaypointParam>(
			"/waypoint_param", 10, &LocalizerSmoothTransition::callbackWaypointParam, this);
		sub_difference_to_waypoint_distance_ndt_ = nh_.subscribe<autoware_msgs::DifferenceToWaypointDistance>(
			"/difference_to_waypoint_distance_ndt", 10, &LocalizerSmoothTransition::callbackDifferenceToWaypointDistanceNdt, this);
		sub_localizer_ndt_correct_ = nh_.subscribe<autoware_msgs::LocalizerCorrect>(
			"/ndt_localizer_correct", 10, &LocalizerSmoothTransition::callbackCorrectNdt, this);
		sub_difference_to_waypoint_distance_gnss_ = nh_.subscribe<autoware_msgs::DifferenceToWaypointDistance>(
			"/difference_to_waypoint_distance_gnss", 10, &LocalizerSmoothTransition::callbackDifferenceToWaypointDistanceGnss, this);
		sub_localizer_gnss_correct_ = nh_.subscribe<autoware_msgs::LocalizerCorrect>(
			"/gnss_localizer_correct", 10, &LocalizerSmoothTransition::callbackCorrectGnss, this);
		sub_current_velocity_ = nh_.subscribe<geometry_msgs::TwistStamped>(
			"/current_velocity", 10, &LocalizerSmoothTransition::callbackCurrentVelocity, this);
		use_pose_diff_ = pnh_.param<bool>("use_pose_diff", true);
		wait_corrected_pose_ = pnh_.param<bool>("wait_corrected_pose", true);
		max_pose_stamp_gap_ = pnh_.param<double>("max_pose_stamp_gap", 0.15);
		recovery_mode_ = pnh_.param<std::string>("recovery_mode", "rate");
		recovery_time_s_ = pnh_.param<double>("recovery_time_s", 2.0);
		recovery_tau_s_ = pnh_.param<double>("recovery_tau_s", 2.0);
		smooth_acc_d_ = pnh_.param<double>("smooth_acc_d", 0.05);
		smooth_acc_psi_deg_ = pnh_.param<double>("smooth_acc_psi_deg", 0.05);
		jerk_d_ = pnh_.param<double>("jerk_d", 0.1);
		jerk_psi_deg_ = pnh_.param<double>("jerk_psi_deg", 0.1);
		if (recovery_mode_ != "rate" && recovery_mode_ != "jerk" && recovery_mode_ != "smooth" &&
		    recovery_mode_ != "fixed_time" && recovery_mode_ != "exponential") {   // 2026-11-26 so that a typo does not silently select another recovery law
			ROS_ERROR("smooth_transition: unknown recovery_mode '%s' -> rate", recovery_mode_.c_str());
			recovery_mode_ = "rate";
		}
		const std::string ndt_pose_topic = pnh_.param<std::string>("ndt_pose_topic", "/ndt_pose");
		const std::string gnss_pose_topic = pnh_.param<std::string>("gnss_pose_topic", "/RTK_gnss_pose");
		sub_ndt_pose_ = nh_.subscribe<geometry_msgs::PoseStamped>(ndt_pose_topic, 10, &LocalizerSmoothTransition::callbackNdtPose, this);
		sub_gnss_pose_ = nh_.subscribe<geometry_msgs::PoseStamped>(gnss_pose_topic, 10, &LocalizerSmoothTransition::callbackGnssPose, this);
		pending_timeout_timer_ = nh_.createTimer(ros::Duration(0.5), &LocalizerSmoothTransition::callbackPendingTimeout, this, true, false);
		ROS_INFO("smooth_transition: use_pose_diff=%d wait_corrected_pose=%d ndt=%s gnss=%s",
			use_pose_diff_, wait_corrected_pose_, ndt_pose_topic.c_str(), gnss_pose_topic.c_str());

		config_.angle_return_1second_deg = 0.1;
		config_.y_distance_return_1second = 0.1;
		{   // 2026-11-24 override of the recovery rate (only if positive; the vehicle default stays 0.1 m/s, 0.1 deg/s)
			const double rd = pnh_.param<double>("rate_d", -1.0), rp = pnh_.param<double>("rate_psi_deg", -1.0);
			if (rd > 0) config_.y_distance_return_1second = rd;
			if (rp > 0) config_.angle_return_1second_deg = rp;
			ROS_INFO("smooth_transition: version 20261126-recovery-modes recovery_mode=%s r_d=%.3f r_psi=%.3f T=%.2f tau=%.2f a_d=%.3f a_psi=%.3f j_d=%.4f j_psi=%.4f",
			         recovery_mode_.c_str(), config_.y_distance_return_1second, config_.angle_return_1second_deg, recovery_time_s_, recovery_tau_s_,
			         smooth_acc_d_, smooth_acc_psi_deg_, jerk_d_, jerk_psi_deg_);
		}
		config_.correct_hz = 10;
		config_.return_hz = 10;

#if 0
		correct_timer_ = nh_.createTimer(ros::Duration(1.0/10), &LocalizerSmoothTransition::callbackCorrectTimer, this);
		correct_timer_.stop();
#endif
		return_timer_ = nh_.createTimer(ros::Duration(1.0/10), &LocalizerSmoothTransition::callbackReturnTimer, this);
		return_timer_.stop();
		final_timer_ = nh_.createTimer(ros::Duration(1.0/10), &LocalizerSmoothTransition::callbackFinalTimer, this);
		final_timer_.stop();
		//std::cout << std::boolalpha << correct_timer_.hasStarted() << std::endl;
	}
};

int main(int argc, char** argv)
{
	ros::init(argc, argv, "localizer_smooth_trasition");
	ros::NodeHandle nh, pnh("~");

	LocalizerSmoothTransition transition(nh, pnh);
	ros::spin();
	return 0;
}