#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float32.hpp>

#include <nav_msgs/msg/path.hpp>

#include <ar_interfaces/msg/vehicle_state.hpp>
#include <ar_interfaces/msg/vehicle_interface.hpp>
#include <ar_interfaces/msg/control.hpp>
#include <ar_interfaces/msg/lateral_control_status.hpp>
#include <ar_interfaces/msg/longitudinal_control_status.hpp>

#include <Eigen/Dense>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cctype>
#include <exception>
#include <fstream>
#include <limits>
#include <memory>
#include <string>

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr double kRadToDeg = 180.0 / kPi;

double normalize_angle(double angle) {
	while (angle > kPi) {
		angle -= 2.0 * kPi;
	}
	while (angle < -kPi) {
		angle += 2.0 * kPi;
	}
	return angle;
}

double clamp(double value, double min_value, double max_value) {
	return std::min(std::max(value, min_value), max_value);
}

double yaw_from_quaternion(double x, double y, double z, double w) {
	const double siny_cosp = 2.0 * (w * z + x * y);
	const double cosy_cosp = 1.0 - 2.0 * (y * y + z * z);
	return std::atan2(siny_cosp, cosy_cosp);
}

std::string trim_copy(const std::string &value) {
	const auto begin = std::find_if_not(value.begin(), value.end(), [](unsigned char ch) {
		return std::isspace(ch);
	});
	const auto end = std::find_if_not(value.rbegin(), value.rend(), [](unsigned char ch) {
		return std::isspace(ch);
	}).base();
	if (begin >= end) {
		return "";
	}
	return std::string(begin, end);
}

std::string to_lower_copy(std::string value) {
	std::transform(value.begin(), value.end(), value.begin(), [](unsigned char ch) {
		return static_cast<char>(std::tolower(ch));
	});
	return value;
}
}  // namespace

class ControllerNode final : public rclcpp::Node {
public:
	ControllerNode() : rclcpp::Node("controller_node") {
		config_file_path_ = declare_parameter<std::string>(
			"config_file", "config/config.ini");
		vehicle_state_topic_ = declare_parameter<std::string>(
			"vehicle_state_topic", "vehicle_state");
		path_topic_ = declare_parameter<std::string>(
			"path_topic", "reference_path");
		control_cmd_topic_ = declare_parameter<std::string>(
			"control_cmd_topic", "/control");
		vehicle_interface_topic_ = declare_parameter<std::string>(
			"vehicle_interface_topic", "vehicle_interface");
		lateral_status_topic_ = declare_parameter<std::string>(
			"lateral_status_topic", "lateral_control_status");
		longitudinal_status_topic_ = declare_parameter<std::string>(
			"longitudinal_status_topic", "longitudinal_control_status");
		max_steering_angle_rad_ = declare_parameter<double>(
			"max_steering_angle_rad", 0.698131);
		steering_gain_ = declare_parameter<double>("steering_gain", 1.0);
		crosstrack_gain_ = declare_parameter<double>("crosstrack_gain", 0.75);
		target_speed_mps_ = declare_parameter<double>("target_speed_mps", 80.0);
		speed_gain_ = declare_parameter<double>("speed_gain", 0.2);
		throttle_command_ = declare_parameter<double>("throttle_command", 0.70);
		brake_gain_ = declare_parameter<double>("brake_gain", 0.0);
		brake_command_ = declare_parameter<double>("brake_command", 0.0);
		control_rate_hz_ = declare_parameter<double>("control_rate_hz", 30.0);

		load_control_config(config_file_path_);

		control_dt_ = 1.0 / control_rate_hz_;
		effective_target_speed_mps_ = target_speed_mps_;
		const auto timer_period = std::chrono::duration_cast<std::chrono::nanoseconds>(
			std::chrono::duration<double>(control_dt_));

		vehicle_sub_ = create_subscription<ar_interfaces::msg::VehicleState>(
			vehicle_state_topic_, 10,
			std::bind(&ControllerNode::on_vehicle_state, this, std::placeholders::_1));
		path_sub_ = create_subscription<nav_msgs::msg::Path>(
			path_topic_, 10,
			std::bind(&ControllerNode::on_path, this, std::placeholders::_1));
		vehicle_interface_sub_ = create_subscription<ar_interfaces::msg::VehicleInterface>(
			vehicle_interface_topic_, 10,
			std::bind(&ControllerNode::on_vehicle_interface, this, std::placeholders::_1));

		control_pub_ = create_publisher<ar_interfaces::msg::Control>(
			control_cmd_topic_, 10);
		lateral_status_pub_ = create_publisher<ar_interfaces::msg::LateralControlStatus>(
			lateral_status_topic_, 10);
		longitudinal_status_pub_ = create_publisher<ar_interfaces::msg::LongitudinalControlStatus>(
			longitudinal_status_topic_, 10);

		control_timer_ = create_wall_timer(timer_period,
			std::bind(&ControllerNode::publish_control, this));

		RCLCPP_INFO(get_logger(),
					"Controller ready: state=%s path=%s control_cmd=%s",
					vehicle_state_topic_.c_str(), path_topic_.c_str(),
					control_cmd_topic_.c_str());
		RCLCPP_INFO(get_logger(), "Lateral controller: %s",
					steering_controller_type_.c_str());
		RCLCPP_INFO(get_logger(), "Control rate: %.1f Hz (dt=%.4f s)",
					control_rate_hz_, control_dt_);
		RCLCPP_INFO(get_logger(),
					"Config loaded: max_steer=%.3f steering_gain=%.3f crosstrack_gain=%.3f target_speed=%.3f speed_gain=%.3f throttle_cmd=%.3f brake_gain=%.3f brake_cmd=%.3f",
					max_steering_angle_rad_, steering_gain_, crosstrack_gain_,
					target_speed_mps_, speed_gain_, throttle_command_, brake_gain_,
					brake_command_);
	}

private:
	void set_control_value(const std::string &section, const std::string &key,
						   const std::string &raw_value, const std::string &path,
						   size_t line_number) {
			if (section == "general" && key == "control_rate_hz") {
			try {
				const double rate = std::stod(raw_value);
				if (rate > 0.0 && rate <= 1000.0) {
					control_rate_hz_ = rate;
				} else {
					RCLCPP_WARN(get_logger(),
								"control_rate_hz %.1f out of range (0,1000] at %s:%zu",
								rate, path.c_str(), line_number);
				}
			} catch (const std::exception &) {
				RCLCPP_WARN(get_logger(),
							"Invalid numeric value '%s' for control_rate_hz at %s:%zu",
							raw_value.c_str(), path.c_str(), line_number);
			}
			return;
		}
		if (section == "lateral_control" && key == "steering_controller") {
			const std::string controller = to_lower_copy(trim_copy(raw_value));
			if (controller == "stanley" || controller == "mpc" || controller == "anothermpc" || controller == "lqr") {
				steering_controller_type_ = controller;
				return;
			}
			RCLCPP_WARN(get_logger(),
						"Invalid steering_controller '%s' at %s:%zu (expected 'stanley', 'mpc', 'anothermpc', or 'lqr')",
						raw_value.c_str(), path.c_str(), line_number);
			return;
		}

		try {
			const double value = std::stod(raw_value);
			if (section == "lateral_control") {
				if (key == "max_steering_angle_rad") {
					max_steering_angle_rad_ = value;
					return;
				}
				if (key == "steering_gain") {
					steering_gain_ = value;
					return;
				}
				if (key == "crosstrack_gain") {
					crosstrack_gain_ = value;
					return;
				}
			}
			if (section == "longitudinal_control") {
				if (key == "target_speed_mps") {
					target_speed_mps_ = value;
					return;
				}
				if (key == "speed_gain") {
					speed_gain_ = value;
					return;
				}
				if (key == "throttle_command") {
					throttle_command_ = value;
					return;
				}
				if (key == "brake_gain") {
					brake_gain_ = value;
					return;
				}
				if (key == "brake_command") {
					brake_command_ = value;
					return;
				}
			}
			if (section == "vehicle_model") {
				if (key == "mass") { veh_mass_ = value; return; }
				if (key == "moment_of_inertia") { veh_iz_ = value; return; }
				if (key == "lf") { veh_lf_ = value; return; }
				if (key == "lr") { veh_lr_ = value; return; }
				if (key == "cf") { veh_cf_ = value; return; }
				if (key == "cr") { veh_cr_ = value; return; }
			}
			if (section == "lqr") {
				if (key == "q_crosstrack_error") { lqr_q1_ = value; return; }
				if (key == "q_crosstrack_error_rate") { lqr_q2_ = value; return; }
				if (key == "q_heading_error") { lqr_q3_ = value; return; }
				if (key == "q_heading_error_rate") { lqr_q4_ = value; return; }
				if (key == "r_steering") { lqr_r_ = value; return; }
			}
			RCLCPP_WARN(get_logger(),
						"Unknown config key '%s' in section [%s] at %s:%zu",
						key.c_str(), section.c_str(), path.c_str(), line_number);
		} catch (const std::exception &) {
			RCLCPP_WARN(get_logger(),
						"Invalid numeric value '%s' for key '%s' at %s:%zu",
						raw_value.c_str(), key.c_str(), path.c_str(), line_number);
		}
	}

	void load_control_config(const std::string &path) {
		std::ifstream file(path);
		if (!file.is_open()) {
			RCLCPP_WARN(get_logger(),
						"Could not open config file '%s'. Using default/ROS parameter values.",
						path.c_str());
			return;
		}

		std::string section;
		std::string line;
		size_t line_number = 0;
		while (std::getline(file, line)) {
			++line_number;
			const auto comment_pos = line.find_first_of("#;");
			if (comment_pos != std::string::npos) {
				line = line.substr(0, comment_pos);
			}
			line = trim_copy(line);
			if (line.empty()) {
				continue;
			}

			if (line.front() == '[' && line.back() == ']') {
				section = trim_copy(line.substr(1, line.size() - 2));
				continue;
			}

			const auto equal_pos = line.find('=');
			if (equal_pos == std::string::npos) {
				RCLCPP_WARN(get_logger(),
							"Ignoring malformed config line at %s:%zu",
							path.c_str(), line_number);
				continue;
			}

			const std::string key = trim_copy(line.substr(0, equal_pos));
			const std::string value = trim_copy(line.substr(equal_pos + 1));
			if (section.empty()) {
				RCLCPP_WARN(get_logger(),
							"Ignoring config key '%s' outside any section at %s:%zu",
							key.c_str(), path.c_str(), line_number);
				continue;
			}

			set_control_value(section, key, value, path, line_number);
		}
	}

	void on_vehicle_state(const ar_interfaces::msg::VehicleState::SharedPtr msg) {
		latest_state_ = msg;
	}

	void on_path(const nav_msgs::msg::Path::SharedPtr msg) {
		latest_path_ = msg;
	}

	void on_vehicle_interface(const ar_interfaces::msg::VehicleInterface::SharedPtr msg) {
		latest_vehicle_interface_ = msg;
	}

	struct SegmentProjection {
		double ref_x, ref_y;    // projected point on segment
		double ref_yaw;         // interpolated heading at projection
		double crosstrack;      // signed crosstrack error
		double dist_sq;         // squared distance (for comparison)
		bool valid;             // true if foot lies within segment (0 <= t <= 1)
	};

	SegmentProjection project_onto_segment(
			double px, double py,
			const geometry_msgs::msg::PoseStamped &ps_a,
			const geometry_msgs::msg::PoseStamped &ps_b) const {
		const double ax = ps_a.pose.position.x;
		const double ay = ps_a.pose.position.y;
		const double bx = ps_b.pose.position.x;
		const double by = ps_b.pose.position.y;
		const double abx = bx - ax;
		const double aby = by - ay;
		const double ab_sq = abx * abx + aby * aby;

		SegmentProjection result{};
		if (ab_sq < 1e-12) {
			// degenerate segment
			result.valid = false;
			return result;
		}

		const double t = clamp(((px - ax) * abx + (py - ay) * aby) / ab_sq, 0.0, 1.0);
		result.ref_x = ax + t * abx;
		result.ref_y = ay + t * aby;

		// interpolate heading
		const auto &oa = ps_a.pose.orientation;
		const auto &ob = ps_b.pose.orientation;
		const double yaw_a = yaw_from_quaternion(oa.x, oa.y, oa.z, oa.w);
		const double yaw_b = yaw_from_quaternion(ob.x, ob.y, ob.z, ob.w);
		result.ref_yaw = yaw_a + t * normalize_angle(yaw_b - yaw_a);

		// signed crosstrack error (positive = left of path)
		const double dx = px - result.ref_x;
		const double dy = py - result.ref_y;
		const double sin_yaw = std::sin(result.ref_yaw);
		const double cos_yaw = std::cos(result.ref_yaw);
		result.crosstrack = -sin_yaw * dx + cos_yaw * dy;

		result.dist_sq = dx * dx + dy * dy;
		result.valid = true;
		return result;
	}

	size_t find_closest_index_1(double x, double y) const {
		size_t best_index = 0;
		double best_dist_sq = std::numeric_limits<double>::max();
		for (size_t i = 0; i < latest_path_->poses.size(); ++i) {
			const auto &pose = latest_path_->poses[i].pose.position;
			const double dx = pose.x - x;
			const double dy = pose.y - y;
			const double dist_sq = dx * dx + dy * dy;
			if (dist_sq < best_dist_sq) {
				best_dist_sq = dist_sq;
				best_index = i;
			}
		}
		return best_index;
	}

	size_t find_closest_index_2(double x, double y, double yaw) const {
		const double cos_yaw = std::cos(yaw);
		const double sin_yaw = std::sin(yaw);
		for (size_t i = 0; i < latest_path_->poses.size(); ++i) {
			const auto &pose = latest_path_->poses[i].pose.position;
			const double dx = pose.x - x;
			const double dy = pose.y - y;
			const double x_vehicle = cos_yaw * dx + sin_yaw * dy;
			if (x_vehicle > 0.0) {
				return i;
			}
		}
		return 0;
	}

	void publish_control() {
		if (!latest_state_ || !latest_path_) {
			return;
		}
		if (latest_path_->poses.empty()) {
			RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
								 "Received empty path, skipping control update");
			return;
		}

		const double x = latest_state_->pos.x;
		const double y = latest_state_->pos.y;
		const double yaw = latest_state_->orient.z;
		const double pitch = latest_state_->orient.y;
		const double roll = latest_state_->orient.x;
		const double speed_x = latest_state_->vel.x;
		double speed_y = latest_state_->vel.y;

		const size_t best_index = find_closest_index_1(x, y);
		//const size_t best_index = find_closest_index_2(x, y, yaw);

		// --- Segment-projected crosstrack error ---
		// Project vehicle position onto the path segments adjacent to the
		// nearest discrete point.  This eliminates the ~30 cm CTE jumps that
		// occur on curves when the discrete nearest-point switches between
		// path indices.
		const auto &poses = latest_path_->poses;
		const size_t n_poses = poses.size();
		double ref_x = poses[best_index].pose.position.x;
		double ref_y = poses[best_index].pose.position.y;
		double path_yaw = yaw_from_quaternion(
			poses[best_index].pose.orientation.x,
			poses[best_index].pose.orientation.y,
			poses[best_index].pose.orientation.z,
			poses[best_index].pose.orientation.w);
		{
			double best_proj_dist_sq = std::numeric_limits<double>::max();
			// check segment before: (best_index-1, best_index)
			if (best_index > 0) {
				auto proj = project_onto_segment(x, y,
					poses[best_index - 1], poses[best_index]);
				if (proj.valid && proj.dist_sq < best_proj_dist_sq) {
					best_proj_dist_sq = proj.dist_sq;
					ref_x = proj.ref_x;
					ref_y = proj.ref_y;
					path_yaw = proj.ref_yaw;
				}
			}
			// check segment after: (best_index, best_index+1)
			if (best_index + 1 < n_poses) {
				auto proj = project_onto_segment(x, y,
					poses[best_index], poses[best_index + 1]);
				if (proj.valid && proj.dist_sq < best_proj_dist_sq) {
					best_proj_dist_sq = proj.dist_sq;
					ref_x = proj.ref_x;
					ref_y = proj.ref_y;
					path_yaw = proj.ref_yaw;
				}
			}
		}

		// lateral control error calculations
		const double heading_error = -normalize_angle(path_yaw - yaw);
		const double path_yaw_deg = path_yaw * kRadToDeg;
		const double dx = x - ref_x;
		const double dy = y - ref_y;
		const double sin_yaw = std::sin(path_yaw);
		const double cos_yaw = std::cos(path_yaw);
		const double crosstrack_error_temp = -sin_yaw * dx + cos_yaw * dy;
		const double heading_error_deg = heading_error * kRadToDeg;

		// median filter (5 frame window) to crosstrack error to reduce noise from localization
		crosstrack_error_buffer[0] = crosstrack_error_temp;
		const double crosstrack_error_median = [&]() {
			double sorted[5] = {	crosstrack_error_buffer[0],
									crosstrack_error_buffer[1],
									crosstrack_error_buffer[2],
									crosstrack_error_buffer[3],
									crosstrack_error_buffer[4]};
			std::sort(sorted, sorted + 5);
			return sorted[2];
		}();
		crosstrack_error_buffer[4] = crosstrack_error_buffer[3];
		crosstrack_error_buffer[3] = crosstrack_error_buffer[2];
		crosstrack_error_buffer[2] = crosstrack_error_buffer[1];
		crosstrack_error_buffer[1] = crosstrack_error_buffer[0];

		const double crosstrack_error = crosstrack_error_median;

		// adaptive target speed: reduce when heading error is large
		constexpr double kSlowdownHeadingThreshDeg = 5.0;
		constexpr double kRecoveryHeadingThreshDeg = 3.5;
		constexpr double kMinReducedSpeed = 50.0;
		constexpr double kRampUpInterval = 2.0;  // seconds between 1 m/s increments
		constexpr double kRampUpStep = 1.0;      // m/s per increment

		if (std::abs(heading_error_deg) > kSlowdownHeadingThreshDeg &&
			target_speed_mps_ > kMinReducedSpeed) {
			effective_target_speed_mps_ = kMinReducedSpeed;
			speed_recovering_ = false;
		} else if (effective_target_speed_mps_ < target_speed_mps_) {
			if (std::abs(heading_error_deg) < kRecoveryHeadingThreshDeg) {
				const auto now = std::chrono::steady_clock::now();
				if (!speed_recovering_) {
					speed_recovering_ = true;
					last_speed_ramp_time_ = now;
				} else {
					const double elapsed =
						std::chrono::duration<double>(now - last_speed_ramp_time_).count();
					if (elapsed >= kRampUpInterval) {
						effective_target_speed_mps_ = std::min(
							effective_target_speed_mps_ + kRampUpStep, target_speed_mps_);
						last_speed_ramp_time_ = now;
					}
				}
			} else {
				// heading error back above recovery threshold — hold current speed
				speed_recovering_ = false;
			}
		} else {
			speed_recovering_ = false;
		}

		// longitudinal control error calculations
		const double speed = std::hypot(speed_x, speed_y);
		const double veh_acceleration = std::hypot(
			latest_state_->linear_acc.x, latest_state_->linear_acc.y);

		// compute trajectory curvature from path heading differences
		double trajectory_curvature = 0.0;
		{
			const auto &poses = latest_path_->poses;
			const size_t n = poses.size();
			if (n >= 2) {
				const size_t i0 = (best_index > 0) ? best_index - 1 : 0;
				const size_t i1 = (best_index + 1 < n) ? best_index + 1 : n - 1;
				if (i0 != i1) {
					const auto &o0 = poses[i0].pose.orientation;
					const auto &o1 = poses[i1].pose.orientation;
					const double yaw0 = yaw_from_quaternion(o0.x, o0.y, o0.z, o0.w);
					const double yaw1 = yaw_from_quaternion(o1.x, o1.y, o1.z, o1.w);
					const double dx_p = poses[i1].pose.position.x - poses[i0].pose.position.x;
					const double dy_p = poses[i1].pose.position.y - poses[i0].pose.position.y;
					const double ds = std::hypot(dx_p, dy_p);
					if (ds > 1e-6) {
						trajectory_curvature = normalize_angle(yaw1 - yaw0) / ds;
					}
				}
			}
		}
		const double trajectory_yaw_rate = speed * trajectory_curvature;

		// lateral control computation
		double steering = 0.0;
		{
			const auto t0 = std::chrono::steady_clock::now();
			if (steering_controller_type_ == "mpc") {
				steering = MPCController(heading_error, crosstrack_error, speed);
			} else if (steering_controller_type_ == "anothermpc") {
				steering = AnotherMPC(heading_error, crosstrack_error, speed);
			} else if (steering_controller_type_ == "lqr") {
				const double crosstrack_error_rate =
					(crosstrack_error - prev_crosstrack_error_) / control_dt_;
				const double heading_error_rate =
					latest_state_->orient_vel.z - speed * trajectory_curvature;
				const double roll_angle = latest_state_->orient.x;
				steering = LQRController(crosstrack_error, crosstrack_error_rate,
										heading_error, heading_error_rate,
										speed, roll_angle);

				// rate limiter to prevent excessive steering commands from LQR during aggressive maneuvers
				const double max_steering_rate_rad_per_sec = 0.5;  // example value
				const double max_steering_change = max_steering_rate_rad_per_sec * control_dt_;
				const double steering_change = steering - previous_steering_cmd_rad_;
				if (steering_change > max_steering_change) {
					steering = previous_steering_cmd_rad_ + max_steering_change;
				} else if (steering_change < -max_steering_change) {
					steering = previous_steering_cmd_rad_ - max_steering_change;
				}
				steering = clamp(steering, -max_steering_angle_rad_, max_steering_angle_rad_);
				previous_steering_cmd_rad_ = steering;

			} else {
				steering = StanleyController(heading_error, crosstrack_error, speed);
				//steering = 0.5;
				// Assuming steer_cmd is between -1.0 and 1.0
				const double MAX_CHANGE_PERCENT = 0.025; // 2.5%
				const double MAX_CHANGE = MAX_CHANGE_PERCENT * max_steering_angle_rad_;
				const double steering_change = steering - previous_steering_cmd_rad_;
				if (steering_change > MAX_CHANGE) {
					steering = previous_steering_cmd_rad_ + MAX_CHANGE;
				} else if (steering_change < -MAX_CHANGE) {
					steering = previous_steering_cmd_rad_ - MAX_CHANGE;
				}
				steering = clamp(steering, -max_steering_angle_rad_, max_steering_angle_rad_);
				previous_steering_cmd_rad_ = steering;
			}
			const auto t1 = std::chrono::steady_clock::now();
			const double steering_compute_us =
				std::chrono::duration<double, std::micro>(t1 - t0).count();
			RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 500,
				"[%s] steering computation: %.2f us",
				steering_controller_type_.c_str(), steering_compute_us);
		}

		// update previous crosstrack error for finite difference
		prev_crosstrack_error_ = crosstrack_error;
		const double speed_error = effective_target_speed_mps_ - speed;
		
		// longitudinal control computation with mutually exclusive throttle/brake outputs
		double throttle = 0.0;
		double brake = 0.0;
		if (speed_error >= 0.0) {
			throttle = clamp(throttle_command_ + speed_gain_ * speed_error, 0.0, 1.0);
		} else {
			brake = clamp(brake_command_ + brake_gain_ * (-speed_error), 0.0, 1.0);
		}

		// log control info at a throttled rate
		RCLCPP_INFO_THROTTLE(
			get_logger(), *get_clock(), 500,
			"crosstrack=%.3f m heading_err=%.2f deg steer=%.3f throttle=%.3f brake=%.3f target_v=%.1f/%.1f",
			crosstrack_error, heading_error_deg, steering, throttle, brake,
			effective_target_speed_mps_, target_speed_mps_);
		RCLCPP_INFO_THROTTLE(
			get_logger(), *get_clock(), 500,
			"ref_pos=(%.3f, %.3f) ref_yaw=%.2f deg",
			ref_x, ref_y, path_yaw_deg);

		// publish control command
		ar_interfaces::msg::Control control_msg;
		//control_msg.steering_command = static_cast<float>(steering);		
		control_msg.steering_command = static_cast<float>(steering*0.47232);
		control_msg.throttle_command = static_cast<float>(throttle);
		//control_msg.throttle_command = static_cast<float>(0.8);

		control_msg.brake_command = static_cast<float>(brake);
		control_pub_->publish(control_msg);

		// publish lateral control status
		ar_interfaces::msg::LateralControlStatus lat_status;
		lat_status.ref_pos_x = ref_x;
		lat_status.ref_pos_y = ref_y;
		lat_status.ref_speed = effective_target_speed_mps_;
		lat_status.ref_orientation = path_yaw;
		lat_status.trajectory_curvature = trajectory_curvature;
		lat_status.trajectory_yaw_rate = trajectory_yaw_rate;
		lat_status.position_index = static_cast<uint32_t>(best_index);
		lat_status.veh_pos_x = x;
		lat_status.veh_pos_y = y;
		lat_status.veh_velocity = speed;
		lat_status.veh_acceleration = veh_acceleration;
		lat_status.veh_roll = roll;
		lat_status.veh_pitch = pitch;
		lat_status.veh_orientation = yaw;
		lat_status.veh_yaw_rate = latest_state_->orient_vel.z;
		lat_status.crosstrack_error = crosstrack_error;
		lat_status.orientation_error = heading_error;
		lat_status.steer_command = steering;
		lat_status.steer_angle = latest_vehicle_interface_
			? static_cast<double>(latest_vehicle_interface_->steering_angle_rad) : 0.0;
		lateral_status_pub_->publish(lat_status);

		// publish longitudinal control status
		ar_interfaces::msg::LongitudinalControlStatus lon_status;
		lon_status.ref_pos_x = ref_x;
		lon_status.ref_pos_y = ref_y;
		lon_status.ref_orientation = path_yaw;
		lon_status.ref_speed = effective_target_speed_mps_;
		lon_status.trajectory_curvature = trajectory_curvature;
		lon_status.trajectory_yaw_rate = trajectory_yaw_rate;
		lon_status.position_index = static_cast<uint32_t>(best_index);
		lon_status.veh_pos_x = x;
		lon_status.veh_pos_y = y;
		lon_status.veh_velocity = speed;
		lon_status.veh_acceleration = veh_acceleration;
		lon_status.veh_orientation = yaw;
		lon_status.veh_yaw_rate = latest_state_->orient_vel.z;
		lon_status.speed_error = speed_error;
		lon_status.throttle_command = throttle;
		lon_status.brake_command = brake;
		longitudinal_status_pub_->publish(lon_status);

		const auto steering_publish_time = std::chrono::steady_clock::now();
		if (last_steering_publish_time_.time_since_epoch().count() != 0) {
			const double publish_period_s =
				std::chrono::duration<double>(steering_publish_time - last_steering_publish_time_).count();
			if (publish_period_s > 1e-6) {
				const double steering_publish_rate_hz = 1.0 / publish_period_s;
				RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 500,
					"steering publish rate: %.2f Hz", steering_publish_rate_hz);
			}
		}
		last_steering_publish_time_ = steering_publish_time;
	}


	double StanleyController(double heading_error, double crosstrack_error, double speed) {
		const double speed_denom = std::max(speed, 0.1);
		const double crosstrack_term = std::atan2(crosstrack_gain_ * crosstrack_error, speed_denom);
		const double raw_steering = steering_gain_ * heading_error + crosstrack_term;
		//return clamp(raw_steering, -1.0*max_steering_angle_rad_, 1.0*max_steering_angle_rad_);
		return clamp(raw_steering, -1.0, 1.0);

	}

	// MPC on a kinematic bicycle model tuned with Toyota AE86-like geometry.
	double MPCController(double heading_error, double crosstrack_error, double speed) {
		constexpr double kAe86WheelbaseM = 2.4;
		constexpr int kPredictionHorizon = 10;
		const double kDt = control_dt_;
		constexpr int kSteeringSamples = 41;

		constexpr double kWeightCrosstrack = 2.0;
		constexpr double kWeightHeading = 6.0;
		constexpr double kWeightSteering = 1.0;
		constexpr double kWeightSteeringRate = 5.0;
		constexpr double kWeightHeadingAlignment = 12.0;
		constexpr double kWeightTerminalHeading = 20.0;
		constexpr double kWeightTerminalCrosstrack = 8.0;

		const double v = std::max(speed, 0.1);
		const double max_delta = 0.8 * max_steering_angle_rad_;
		// Scale input penalties proportionally to v^2 so the penalty-to-tracking
		// ratio stays constant as b1 = v*dt/L grows with speed.  Divisor of 30
		// keeps the closed-loop gain K*b1 well inside the unit circle from
		// walking pace up to highway speed.
		const double speed_factor = 1.0 + (v * v) / 30.0;
		double best_delta = 0.0;
		double best_cost = std::numeric_limits<double>::max();

		for (int i = 0; i < kSteeringSamples; ++i) {
			const double alpha = static_cast<double>(i) / static_cast<double>(kSteeringSamples - 1);
			const double delta = -max_delta + alpha * (2.0 * max_delta);

			double e_y = crosstrack_error;
			double e_psi = heading_error;
			double cost = 0.0;

			for (int k = 0; k < kPredictionHorizon; ++k) {
				const double yaw_rate = (v / kAe86WheelbaseM) * std::tan(delta);
				e_psi = normalize_angle(e_psi - yaw_rate * kDt);
				e_y += v * std::sin(e_psi) * kDt;

				cost += kWeightCrosstrack * (e_y * e_y)
					+ kWeightHeading * (e_psi * e_psi)
					+ kWeightHeadingAlignment * (1.0 - std::cos(e_psi))
					+ kWeightSteering * speed_factor * (delta * delta);
			}

			cost += kWeightTerminalHeading * (e_psi * e_psi)
				+ kWeightTerminalCrosstrack * (e_y * e_y);

			const double steer_rate_penalty = kWeightSteeringRate * speed_factor * ((delta - previous_steering_cmd_rad_) * (delta - previous_steering_cmd_rad_));
			cost += steer_rate_penalty;

			if (cost < best_cost) {
				best_cost = cost;
				best_delta = delta;
			}
		}

		previous_steering_cmd_rad_ = best_delta;
		return clamp(best_delta, -max_delta, max_delta);
	}

	// Linear Model Predictive Controller on a kinematic bicycle model
	// linearized about the current operating point.
	// Uses a dense QP solved via Cholesky decomposition: all stack-allocated,
	// no heap, O(N^2) per call — well within the 30 Hz real-time budget.
	// Vehicle geometry: Toyota AE86 Sprinter Trueno.
	double AnotherMPC(double heading_error, double crosstrack_error, double speed) {
		constexpr double kWheelbase = 2.4;       // AE86 wheelbase [m]
		constexpr int N = 10;                     // prediction horizon steps
		const double kDt = control_dt_;

		// Stage cost weights
		constexpr double kWtCrosstrack = 3.0;
		constexpr double kWtHeading    = 8.0;
		constexpr double kWtInput      = 1.0;
		constexpr double kWtInputRate  = 5.0;
		// Terminal cost weights (higher for closed-loop stability)
		constexpr double kWtTermCrosstrack = 8.0;
		constexpr double kWtTermHeading    = 15.0;

		const double v   = std::max(speed, 0.1);
		const double max_delta = 0.8 * max_steering_angle_rad_;
		const double vdt = v * kDt;
		const double b1  = vdt / kWheelbase;  // B-matrix entry for e_psi
		// Scale input penalties proportionally to v^2 so the penalty-to-tracking
		// ratio stays constant as b1 = v*dt/L grows with speed.  Divisor of 30
		// keeps the closed-loop gain K*b1 well inside the unit circle from
		// walking pace up to highway speed.
		const double speed_factor = 1.0 + (v * v) / 30.0;

		// Linearized discrete kinematic bicycle model (error frame):
		//   state  x = [e_y, e_psi]^T,  input  u = delta
		//   e_psi = yaw - path_yaw  (positive = heading left of path)
		//   e_y   = crosstrack error (positive = left of path)
		//   A = [[1, v*dt], [0, 1]]    B = [[0], [-v*dt/L]]
		//
		// Dense prediction:  X = Sx*x0 + Su*U
		//   Sx block i :  A^{i+1}
		//   Su block (i,j):  A^{i-j} * B  for j <= i
		//
		// QP:  min  (1/2) U^T H U + g^T U   s.t.  |u_k| <= max_delta

		double H[N][N] = {};
		double g[N]    = {};

		for (int i = 0; i < N; ++i) {
			const double w_ey = (i == N - 1) ? kWtTermCrosstrack : kWtCrosstrack;
			const double w_ep = (i == N - 1) ? kWtTermHeading    : kWtHeading;

			// Free response at step i+1:  A^{i+1} * x0
			const double a_ey = crosstrack_error
							   + static_cast<double>(i + 1) * vdt * heading_error;
			const double a_ep = heading_error;

			// Accumulate Hessian and gradient from prediction step i
			for (int j1 = 0; j1 <= i; ++j1) {
				const double su_ey1 = -static_cast<double>(i - j1) * vdt * b1;
				const double su_ep1 = -b1;

				g[j1] += 2.0 * (w_ey * a_ey * su_ey1 + w_ep * a_ep * su_ep1);

				for (int j2 = j1; j2 <= i; ++j2) {
					const double su_ey2 = -static_cast<double>(i - j2) * vdt * b1;
					const double su_ep2 = -b1;
					const double hij = 2.0 * (w_ey * su_ey1 * su_ey2
											  + w_ep * su_ep1 * su_ep2);
					H[j1][j2] += hij;
					if (j1 != j2) {
						H[j2][j1] += hij;
					}
				}
			}
		}

		// Steering magnitude penalty (speed-scaled)
		const double eff_input = kWtInput * speed_factor;
		for (int k = 0; k < N; ++k) {
			H[k][k] += 2.0 * eff_input;
		}

		// Steering rate penalty (speed-scaled):  r * (u_k - u_{k-1})^2,  u_{-1} = previous cmd
		const double eff_rate = kWtInputRate * speed_factor;
		H[0][0] += 2.0 * eff_rate;
		g[0]    -= 2.0 * eff_rate * previous_steering_cmd_rad_;
		for (int k = 1; k < N; ++k) {
			H[k][k]         += 2.0 * eff_rate;
			H[k - 1][k - 1] += 2.0 * eff_rate;
			H[k][k - 1]     -= 2.0 * eff_rate;
			H[k - 1][k]     -= 2.0 * eff_rate;
		}

		// Cholesky factorisation  H = L L^T  (H is SPD for positive weights)
		double L[N][N] = {};
		for (int i = 0; i < N; ++i) {
			for (int j = 0; j <= i; ++j) {
				double s = H[i][j];
				for (int k = 0; k < j; ++k) {
					s -= L[i][k] * L[j][k];
				}
				L[i][j] = (i == j) ? std::sqrt(std::max(s, 1e-12))
									 : s / L[j][j];
			}
		}

		// Forward substitution:  L y = -g
		double y[N];
		for (int i = 0; i < N; ++i) {
			double s = -g[i];
			for (int k = 0; k < i; ++k) {
				s -= L[i][k] * y[k];
			}
			y[i] = s / L[i][i];
		}

		// Back substitution:  L^T U = y
		double U[N];
		for (int i = N - 1; i >= 0; --i) {
			double s = y[i];
			for (int k = i + 1; k < N; ++k) {
				s -= L[k][i] * U[k];
			}
			U[i] = s / L[i][i];
		}

		// Project onto box constraints and return first element (receding horizon)
		for (int k = 0; k < N; ++k) {
			U[k] = clamp(U[k], -max_delta, max_delta);
		}

		previous_steering_cmd_rad_ = U[0];
		return U[0];
	}

	// Linear Quadratic Regulator on the dynamic bicycle model.
	// State vector: x = [e_y, ė_y, e_ψ, ė_ψ]^T
	// Input: u = δ (front steering angle)
	// Road banking (roll angle) compensated via feedforward.
	// Gain K is cached and recomputed only when speed changes significantly.
	double LQRController(double crosstrack_error, double crosstrack_error_rate,
						 double heading_error, double heading_error_rate,
						 double speed, double roll_angle) {
		constexpr double kMinSpeed = 0.5;
		constexpr double kGravity = 9.81;
		constexpr double kSpeedTolerance = 0.5;
		constexpr int kDareIterations = 200;

		const double vx = std::max(speed, kMinSpeed);
		const double max_delta = 1.0 * max_steering_angle_rad_;

		// Recompute LQR gain K when speed changes beyond tolerance
		if (!lqr_gain_valid_ || std::abs(vx - lqr_prev_speed_) > kSpeedTolerance) {
			const double m  = veh_mass_;
			const double Iz = veh_iz_;
			const double lf = veh_lf_;
			const double lr = veh_lr_;
			const double Cf = veh_cf_;
			const double Cr = veh_cr_;

			const double a = Cf + Cr;
			const double b = lr * Cr - lf * Cf;
			const double c = lf * lf * Cf + lr * lr * Cr;
			const double d = m * vx;
			const double e = Iz * vx;

			// Continuous-time dynamic bicycle model in error coordinates
			//   ė_y   = ė_y
			//   ë_y   = -(Cf+Cr)/(m*vx) * ė_y + (Cf+Cr)/m * e_ψ + (lr*Cr-lf*Cf)/(m*vx) * ė_ψ + Cf/m * δ
			//   ė_ψ   = ė_ψ
			//   ë_ψ   = (lr*Cr-lf*Cf)/(Iz*vx) * ė_y - (lr*Cr-lf*Cf)/Iz * e_ψ - (lf²*Cf+lr²*Cr)/(Iz*vx) * ė_ψ + lf*Cf/Iz * δ
			Eigen::Matrix4d Ac = Eigen::Matrix4d::Zero();
			Ac(0, 1) = 1.0;
			Ac(1, 1) = -a / d;
			Ac(1, 2) = a / m;
			Ac(1, 3) = b / d;
			Ac(2, 3) = 1.0;
			Ac(3, 1) = b / e;
			Ac(3, 2) = -b / Iz;
			Ac(3, 3) = -c / e;

			Eigen::Vector4d Bc;
			Bc << 0.0, Cf / m, 0.0, lf * Cf / Iz;

			// Bilinear (Tustin) discretization — unconditionally A-stable.
			const double dt = control_dt_;
			const Eigen::Matrix4d I4 = Eigen::Matrix4d::Identity();
			const Eigen::Matrix4d half_Ac_dt = Ac * (dt * 0.5);
			const Eigen::Matrix4d ImH_inv = (I4 - half_Ac_dt).inverse();
			const Eigen::Matrix4d Ad = ImH_inv * (I4 + half_Ac_dt);
			const Eigen::Vector4d Bd = ImH_inv * (Bc * dt);

			// Q and R from config
			Eigen::Matrix4d Q = Eigen::Matrix4d::Zero();
			Q(0, 0) = lqr_q1_;
			Q(1, 1) = lqr_q2_;
			Q(2, 2) = lqr_q3_;
			Q(3, 3) = lqr_q4_;
			const double R = lqr_r_;

			// Solve DARE iteratively:
			//   P = Q + Ad^T P Ad - (Ad^T P Bd)(R + Bd^T P Bd)^{-1}(Bd^T P Ad)
			// Since input is scalar, S = R + Bd^T P Bd is scalar — no matrix inverse needed.
			Eigen::Matrix4d P = Q;
			for (int iter = 0; iter < kDareIterations; ++iter) {
				const Eigen::Vector4d PBd = P * Bd;
				const double S = R + Bd.dot(PBd);
				const Eigen::Matrix4d AtPA = Ad.transpose() * P * Ad;
				const Eigen::Vector4d AtPBd = Ad.transpose() * PBd;
				P = Q + AtPA - (AtPBd * AtPBd.transpose()) / S;
			}

			// Compute optimal gain: K = (R + Bd^T P Bd)^{-1} * Bd^T P Ad
			const double S = R + Bd.dot(P * Bd);
			lqr_K_ = (Bd.transpose() * P * Ad) / S;

			lqr_prev_speed_ = vx;
			lqr_gain_valid_ = true;

			RCLCPP_INFO(get_logger(),
						"LQR gain recomputed at v=%.1f m/s: K=[%.4f, %.4f, %.4f, %.4f]",
						vx, lqr_K_(0), lqr_K_(1), lqr_K_(2), lqr_K_(3));

			if (!lqr_K_.allFinite()) {
				RCLCPP_WARN(get_logger(), "LQR gain contains NaN/Inf at v=%.1f m/s, invalidating", vx);
				lqr_K_.setZero();
				lqr_gain_valid_ = false;
			}
		}

		// State feedback: u = K * x  (sign flipped because the bicycle model's B
		// uses the standard "positive δ = left turn" convention, but this game
		// uses "positive δ = right turn", matching the MPC controllers' B = -v*dt/L)
		Eigen::Vector4d state;
		state << crosstrack_error, crosstrack_error_rate, heading_error, heading_error_rate;
		const double u_fb = lqr_K_.dot(state);

		// Road banking feedforward: compensate lateral gravity component through front tires
		const double u_bank = -veh_mass_ * kGravity * std::sin(roll_angle) / veh_cf_;

		const double delta = clamp(u_fb + u_bank, -max_delta, max_delta);
		previous_steering_cmd_rad_ = delta;
		return delta;
	}

	std::string vehicle_state_topic_;
	std::string path_topic_;
	std::string control_cmd_topic_;
	std::string vehicle_interface_topic_;
	std::string lateral_status_topic_;
	std::string longitudinal_status_topic_;
	std::string steering_controller_type_ = "stanley";
	std::string config_file_path_;

	double max_steering_angle_rad_ = 0.698131;
	double steering_gain_ = 1.0;
	double crosstrack_gain_ = 0.75;
	double target_speed_mps_ = 1.5;
	double speed_gain_ = 0.2;
	double throttle_command_ = 0.35;
	double brake_gain_ = 0.2;
	double brake_command_ = 0.0;
	double previous_steering_cmd_rad_ = 0.0;
	double effective_target_speed_mps_ = 1.5;
	bool speed_recovering_ = false;
	std::chrono::steady_clock::time_point last_speed_ramp_time_{};
	double control_rate_hz_ = 30.0;
	double control_dt_ = 1.0 / 30.0;
	std::chrono::steady_clock::time_point last_steering_publish_time_{};

	// state for localization jump detection and mitigation
	double prev_x_ = 0.0;
	double prev_y_ = 0.0;
	double prev_yaw_ = 0.0;
	double prev_speed = 0.0;
	double crosstrack_error_buffer[5] = {0.0, 0.0, 0.0, 0.0, 0.0};


	// vehicle model parameters (dynamic bicycle model)
	double veh_mass_ = 1085.0;
	double veh_iz_ = 1752.0;
	double veh_lf_ = 1.2;
	double veh_lr_ = 1.2;
	double veh_cf_ = 80000.0;
	double veh_cr_ = 80000.0;

	// LQR tuning parameters
	double lqr_q1_ = 1.0;   // crosstrack error
	double lqr_q2_ = 0.0;   // crosstrack error rate
	double lqr_q3_ = 1.0;   // heading error
	double lqr_q4_ = 0.0;   // heading error rate
	double lqr_r_ = 1.0;    // steering input

	// LQR cached gain and state
	Eigen::RowVector4d lqr_K_ = Eigen::RowVector4d::Zero();
	double lqr_prev_speed_ = -1.0;
	bool lqr_gain_valid_ = false;
	double prev_crosstrack_error_ = 100.0;

	ar_interfaces::msg::VehicleState::SharedPtr latest_state_;
	nav_msgs::msg::Path::SharedPtr latest_path_;
	ar_interfaces::msg::VehicleInterface::SharedPtr latest_vehicle_interface_;

	rclcpp::Subscription<ar_interfaces::msg::VehicleState>::SharedPtr vehicle_sub_;
	rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_sub_;
	rclcpp::Subscription<ar_interfaces::msg::VehicleInterface>::SharedPtr vehicle_interface_sub_;
	rclcpp::Publisher<ar_interfaces::msg::Control>::SharedPtr control_pub_;
	rclcpp::Publisher<ar_interfaces::msg::LateralControlStatus>::SharedPtr lateral_status_pub_;
	rclcpp::Publisher<ar_interfaces::msg::LongitudinalControlStatus>::SharedPtr longitudinal_status_pub_;
	rclcpp::TimerBase::SharedPtr control_timer_;
};

int main(int argc, char **argv) {
	rclcpp::init(argc, argv);
	rclcpp::spin(std::make_shared<ControllerNode>());
	rclcpp::shutdown();
	return 0;
}
