#include "multi_uav/application/RealUavAvoidanceNode.hpp"
#include "multi_uav/communication/ZrddsCommunication.hpp"
#include "multi_uav/platform/RealUavRuntimeDefaults.hpp"

#include <chrono>
#include <csignal>
#include <cstdint>
#include <exception>
#include <iomanip>
#include <iostream>
#include <limits>
#include <string>
#include <thread>

namespace
{
	namespace application = multi_uav::application;
	namespace communication = multi_uav::communication;
	namespace core = multi_uav::core;

	volatile std::sig_atomic_t g_stop_requested = 0;

	struct RuntimeConfig
	{
		application::RealUavAvoidanceNodeConfig node;
		core::UavId controller_id = 9000;
		std::uint32_t domain_id =
			multi_uav::platform::kDefaultRealUavDdsDomainId;
		std::uint32_t loop_period_ms = 50;
		std::uint64_t duration_ms = 0;
	};

	void requestStop(int)
	{
		g_stop_requested = 1;
	}

	void printUsage()
	{
		std::cout
			<< "Usage: real_uav_avoidance_node --uav-id <id> [options]\n"
			<< "Options:\n"
			<< "  --controller-id <id>                 default: 9000\n"
			<< "  --domain-id <0..230>                 default: 80\n"
			<< "  --horizontal-warning-m <m>           default/minimum: 1.5\n"
			<< "  --minimum-planning-distance-m <m>    default/minimum: 1.0\n"
			<< "  --vertical-warning-m <m>             default/minimum: 1.0\n"
			<< "  --maximum-planning-distance-m <m>    default: 12.0\n"
			<< "  --max-horizontal-speed-mps <m/s>     default: 8.0\n"
			<< "  --max-state-age-ms <ms>              default: 300\n"
			<< "  --lookahead-s <seconds>              default: 30.0\n"
			<< "  --perception-clearance-m <m>         default/minimum: 1.0\n"
			<< "  --perception-horizon-s <seconds>     default: 2.0\n"
			<< "  --camera-horizontal-fov-deg <deg>    default: 60\n"
			<< "  --camera-vertical-fov-deg <deg>      default: 45\n"
			<< "  --camera-yaw-deg <deg>               default: 0\n"
			<< "  --camera-ground-up-m <m>             default: 0\n"
			<< "  --perception-confidence <0..1>       default: 0.5\n"
			<< "  --trajectory-prediction <on|off>     default: off\n"
			<< "  --loop-period-ms <ms>                default: 50\n"
			<< "  --duration-ms <ms>                   default: run until Ctrl+C\n"
			<< "\nDDS AVOIDANCE_COMMAND output only; no UDP, ROS 2 or flight control."
			<< std::endl;
	}

	bool parseUnsigned(const std::string& text, std::uint64_t& value)
	{
		if (text.empty() || text[0] == '-')
		{
			return false;
		}
		try
		{
			std::size_t consumed = 0;
			const unsigned long long parsed = std::stoull(text, &consumed, 10);
			if (consumed != text.size())
			{
				return false;
			}
			value = static_cast<std::uint64_t>(parsed);
			return true;
		}
		catch (...)
		{
			return false;
		}
	}

	bool parseUavId(const std::string& text, core::UavId& value)
	{
		std::uint64_t parsed = 0;
		if (!parseUnsigned(text, parsed) || parsed == 0 ||
			parsed > std::numeric_limits<core::UavId>::max())
		{
			return false;
		}
		value = static_cast<core::UavId>(parsed);
		return true;
	}

	bool parseDouble(const std::string& text, double& value)
	{
		try
		{
			std::size_t consumed = 0;
			const double parsed = std::stod(text, &consumed);
			if (consumed != text.size())
			{
				return false;
			}
			value = parsed;
			return true;
		}
		catch (...)
		{
			return false;
		}
	}

	bool takeValue(int& index, int argc, char** argv, std::string& value)
	{
		if (index + 1 >= argc)
		{
			return false;
		}
		value = argv[++index];
		return true;
	}

	bool parseOnOff(const std::string& text, bool& value)
	{
		if (text == "on")
		{
			value = true;
			return true;
		}
		if (text == "off")
		{
			value = false;
			return true;
		}
		return false;
	}

	double degreesToRadians(double degrees)
	{
		return degrees * 3.14159265358979323846 / 180.0;
	}

	bool parseArguments(int argc, char** argv, RuntimeConfig& config)
	{
		for (int index = 1; index < argc; ++index)
		{
			const std::string argument = argv[index];
			if (argument == "--help" || argument == "-h")
			{
				printUsage();
				return false;
			}

			std::string value;
			if (!takeValue(index, argc, argv, value))
			{
				std::cerr << "Missing value for " << argument << std::endl;
				return false;
			}

			if (argument == "--uav-id")
			{
				if (!parseUavId(value, config.node.target_uav_id)) return false;
			}
			else if (argument == "--controller-id")
			{
				if (!parseUavId(value, config.controller_id)) return false;
			}
			else if (argument == "--domain-id")
			{
				std::uint64_t parsed = 0;
				if (!parseUnsigned(value, parsed) ||
					parsed > multi_uav::platform::kMaximumRealUavDdsDomainId)
				{
					std::cerr << "Invalid DDS domain" << std::endl;
					return false;
				}
				config.domain_id = static_cast<std::uint32_t>(parsed);
			}
			else if (argument == "--horizontal-warning-m")
			{
				if (!parseDouble(value,
					config.node.safety_profile.horizontal_alert_threshold_m)) return false;
			}
			else if (argument == "--minimum-planning-distance-m")
			{
				if (!parseDouble(value,
					config.node.safety_profile.minimum_center_separation_m)) return false;
			}
			else if (argument == "--vertical-warning-m")
			{
				if (!parseDouble(value,
					config.node.safety_profile.vertical_alert_threshold_m)) return false;
			}
			else if (argument == "--maximum-planning-distance-m")
			{
				if (!parseDouble(value, config.node.maximum_planning_distance_m)) return false;
			}
			else if (argument == "--max-horizontal-speed-mps")
			{
				if (!parseDouble(value, config.node.max_horizontal_speed_mps)) return false;
			}
			else if (argument == "--lookahead-s")
			{
				if (!parseDouble(value, config.node.cpa_lookahead_time_s)) return false;
			}
			else if (argument == "--perception-clearance-m")
			{
				if (!parseDouble(value, config.node.perception_clearance_m)) return false;
			}
			else if (argument == "--perception-horizon-s")
			{
				if (!parseDouble(value,
					config.node.perception_prediction_horizon_s)) return false;
			}
			else if (argument == "--camera-horizontal-fov-deg")
			{
				double degrees = 0.0;
				if (!parseDouble(value, degrees)) return false;
				config.node.camera_projection.horizontal_fov_rad =
					degreesToRadians(degrees);
			}
			else if (argument == "--camera-vertical-fov-deg")
			{
				double degrees = 0.0;
				if (!parseDouble(value, degrees)) return false;
				config.node.camera_projection.vertical_fov_rad =
					degreesToRadians(degrees);
			}
			else if (argument == "--camera-yaw-deg")
			{
				double degrees = 0.0;
				if (!parseDouble(value, degrees)) return false;
				config.node.camera_projection.camera_yaw_rad =
					degreesToRadians(degrees);
			}
			else if (argument == "--camera-ground-up-m")
			{
				if (!parseDouble(value,
					config.node.camera_projection.ground_up_m)) return false;
			}
			else if (argument == "--perception-confidence")
			{
				if (!parseDouble(value,
					config.node.camera_projection.minimum_confidence)) return false;
			}
			else if (argument == "--trajectory-prediction")
			{
				if (!parseOnOff(
						value, config.node.enable_trajectory_prediction)) return false;
			}
			else if (argument == "--max-state-age-ms")
			{
				std::uint64_t parsed = 0;
				if (!parseUnsigned(value, parsed) || parsed == 0) return false;
				config.node.max_state_age_ms = parsed;
			}
			else if (argument == "--loop-period-ms")
			{
				std::uint64_t parsed = 0;
				if (!parseUnsigned(value, parsed) || parsed == 0 ||
					parsed > std::numeric_limits<std::uint32_t>::max()) return false;
				config.loop_period_ms = static_cast<std::uint32_t>(parsed);
			}
			else if (argument == "--duration-ms")
			{
				if (!parseUnsigned(value, config.duration_ms)) return false;
			}
			else
			{
				std::cerr << "Unknown argument: " << argument << std::endl;
				return false;
			}
		}
		return true;
	}

	core::TimestampMs wallClockMs()
	{
		return static_cast<core::TimestampMs>(
			std::chrono::duration_cast<std::chrono::milliseconds>(
				std::chrono::system_clock::now().time_since_epoch()).count());
	}

	void printSafetyConfiguration(
		const RuntimeConfig& runtime,
		const application::RealUavAvoidanceNode& node)
	{
		const application::RealUavAvoidanceNodeConfig& config = node.config();
		const multi_uav::avoidance::DelayAwareOrcaConfig& planner =
			node.plannerConfig();
		std::cout << std::fixed << std::setprecision(3)
			<< "[SAFETY] target_uav_id=" << config.target_uav_id << '\n'
			<< "[SAFETY] controller_id=" << runtime.controller_id << '\n'
			<< "[SAFETY] dds_domain_id=" << runtime.domain_id << '\n'
			<< "[SAFETY] horizontal_warning_distance_m="
			<< config.safety_profile.horizontal_alert_threshold_m << '\n'
			<< "[SAFETY] vertical_warning_distance_m="
			<< config.safety_profile.vertical_alert_threshold_m << '\n'
			<< "[SAFETY] minimum_planning_distance_m="
			<< config.safety_profile.minimum_center_separation_m << '\n'
			<< "[SAFETY] effective_planning_distance_range_m=["
			<< planner.minimum_effective_radius_m << ','
			<< planner.maximum_effective_radius_m << "]\n"
			<< "[SAFETY] state_age_limit_ms=" << config.max_state_age_ms << '\n'
			<< "[SAFETY] max_horizontal_speed_mps="
			<< planner.max_speed_mps << '\n'
			<< "[SAFETY] object_detection_avoidance="
			<< (config.enable_perception_avoidance ? "enabled" : "disabled") << '\n'
			<< "[SAFETY] trajectory_prediction_assistance="
			<< (config.enable_trajectory_prediction ? "enabled" : "disabled") << '\n'
			<< "[SAFETY] perception_clearance_m="
			<< config.perception_clearance_m << '\n'
			<< "[SAFETY] camera_fov_rad="
			<< config.camera_projection.horizontal_fov_rad << ','
			<< config.camera_projection.vertical_fov_rad << '\n'
			<< "[SAFETY] camera_yaw_rad="
			<< config.camera_projection.camera_yaw_rad << '\n'
			<< "[SAFETY] camera_ground_up_m="
			<< config.camera_projection.ground_up_m << '\n'
			<< "[SAFETY] perception_confidence="
			<< config.camera_projection.minimum_confidence << '\n'
			<< "[SAFETY] coordinate_frame=ENU units=m,mps\n"
			<< "[SAFETY] output=DDS_AVOIDANCE_COMMAND_ONLY"
			<< std::endl;
	}
}

int main(int argc, char** argv)
{
	RuntimeConfig runtime;
	if (!parseArguments(argc, argv, runtime))
	{
		return (argc == 2 &&
			(std::string(argv[1]) == "--help" ||
			 std::string(argv[1]) == "-h")) ? 0 : 2;
	}
	if (runtime.controller_id == runtime.node.target_uav_id)
	{
		std::cerr << "Controller ID must differ from target UAV ID." << std::endl;
		return 2;
	}

	try
	{
		communication::ZrddsCommunication communication(runtime.domain_id);
		application::RealUavAvoidanceNode node(
			runtime.node, communication, communication);
		printSafetyConfiguration(runtime, node);

		if (!communication.start(runtime.controller_id))
		{
			std::cerr << "Failed to start ZRDDS communication." << std::endl;
			return 1;
		}

		std::signal(SIGINT, requestStop);
		const std::chrono::steady_clock::time_point started =
			std::chrono::steady_clock::now();
		bool last_degraded = false;
		while (g_stop_requested == 0)
		{
			const std::chrono::steady_clock::time_point cycle_started =
				std::chrono::steady_clock::now();
			if (runtime.duration_ms != 0 &&
				std::chrono::duration_cast<std::chrono::milliseconds>(
					cycle_started - started).count() >=
					static_cast<long long>(runtime.duration_ms))
			{
				break;
			}

			const application::RealUavAvoidanceStepReport report =
				node.step(wallClockMs());
			const bool degraded = report.state_deadline_degraded ||
				report.state_liveliness_lost;
			if (degraded != last_degraded)
			{
				std::cout << "[HEALTH] conservative_distance_expansion="
					<< (degraded ? "active" : "cleared") << std::endl;
				last_degraded = degraded;
			}
			if (report.command_published && report.command.active)
			{
				std::cout << "[COMMAND] uav_id=" << report.command.uav_id
					<< " timestamp_ms=" << report.command.timestamp_ms
					<< " active=1 velocity_enu_mps=("
					<< report.command.desired_velocity.east_mps << ','
					<< report.command.desired_velocity.north_mps << ','
					<< report.command.desired_velocity.up_mps << ')'
					<< " effective_distance_m="
					<< report.largest_effective_planning_distance_m
					<< std::endl;
			}
			else if (report.command_published &&
				report.conservative_stop_published)
			{
				std::cout << "[COMMAND] uav_id=" << report.command.uav_id
					<< " timestamp_ms=" << report.command.timestamp_ms
					<< " active=0 velocity_enu_mps=(0,0,0)"
					<< " reason=unusable_peer_state"
					<< std::endl;
			}
			if (report.perception_avoidance.active)
			{
				std::cout << "[PERCEPTION] OBJECT_DETECTION obstacle_count="
					<< report.perception_obstacle_count
					<< " source=" << report.perception_avoidance.source_id
					<< " detection_index="
					<< report.perception_avoidance.detection_index
					<< " final_command_constrained=1" << std::endl;
			}
			if (report.trajectory_prediction_ready)
			{
				std::cout << "[PREDICTION] source=CPP_TRAJECTORY_WORLD_MODEL"
					<< " predicted_conflicts="
					<< report.trajectory_predicted_conflicts
					<< " lead_ms=" << report.trajectory_prediction_lead_ms
					<< " intervention="
					<< (report.trajectory_prediction_intervention ? 1 : 0)
					<< std::endl;
			}
			if (report.recognized_landmark_count != 0)
			{
				std::cout << "[PERCEPTION] inspection_landmarks="
					<< report.recognized_landmark_count
					<< " avoidance_constraint=0" << std::endl;
			}
			if (report.fire_alarm_active)
			{
				std::cout << "[FIRE-ALERT] source=" << report.fire_source_id
					<< " detection_index=" << report.fire_detection_index
					<< " mission_abort_published="
					<< (report.fire_abort_published ? 1 : 0)
					<< " velocity_enu_mps=(0,0,0)" << std::endl;
			}

			const std::chrono::milliseconds elapsed =
				std::chrono::duration_cast<std::chrono::milliseconds>(
					std::chrono::steady_clock::now() - cycle_started);
			const std::chrono::milliseconds period(runtime.loop_period_ms);
			if (elapsed < period)
			{
				std::this_thread::sleep_for(period - elapsed);
			}
		}

		communication.stop();
		std::cout << "Real-UAV avoidance node stopped." << std::endl;
		return 0;
	}
	catch (const std::exception& error)
	{
		std::cerr << "Configuration error: " << error.what() << std::endl;
		return 2;
	}
}
