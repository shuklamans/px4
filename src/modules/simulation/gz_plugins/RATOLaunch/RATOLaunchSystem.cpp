/****************************************************************************
 *
 *   Copyright (c) 2025 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *	notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *	notice, this list of conditions and the disclaimer in
 *	the documentation and/or other materials provided with the
 *	distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *	used to endorse or promote products derived from this software
 *	without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

#include "RATOLaunchSystem.hpp"

#include <gz/plugin/Register.hh>
#include <gz/sim/components/ExternalWorldWrenchCmd.hh>
#include <gz/sim/components/Link.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/Util.hh>
#include <sdf/Element.hh>
#include <sstream>
#include <algorithm>

using namespace rato_launch;

// Register the plugin
GZ_ADD_PLUGIN(
	RATOLaunchSystem,
	gz::sim::System,
	RATOLaunchSystem::ISystemConfigure,
	RATOLaunchSystem::ISystemPreUpdate
)

void RATOLaunchSystem::Configure(const gz::sim::Entity &_entity,
				 const std::shared_ptr<const sdf::Element> &_sdf,
				 gz::sim::EntityComponentManager &_ecm,
				 gz::sim::EventManager &_eventMgr)
{
	model_entity_ = _entity;
	model_ = gz::sim::Model(_entity);

	// Get robot namespace
	if (_sdf->HasElement("robotNamespace")) {
		namespace_ = _sdf->Get<std::string>("robotNamespace");
	} else {
		gzerr << "[RATOLaunchSystem] Please specify a robotNamespace." << std::endl;
		namespace_ = "";
	}

	// Get link name (should be the dedicated RATO link, e.g. "rato_link")
	if (_sdf->HasElement("link_name")) {
		link_name_ = _sdf->Get<std::string>("link_name");
		link_entity_ = model_.LinkByName(_ecm, link_name_);

		if (link_entity_ == gz::sim::kNullEntity) {
			gzerr << "[RATOLaunchSystem] Link with name [" << link_name_
			      << "] not found. The RATO plugin will not be able to launch the vehicle" << std::endl;
		} else {
			gzmsg << "[RATOLaunchSystem] Attached to dedicated link: " << link_name_ << std::endl;
		}
	} else {
		gzerr << "[RATOLaunchSystem] link_name needs to be provided" << std::endl;
	}

	// Get ignition topic
	if (_sdf->HasElement("ignitionTopic")) {
		ignition_topic_ = _sdf->Get<std::string>("ignitionTopic");
	}

	// Get thrust profile CSV file path
	if (_sdf->HasElement("thrustProfileCSV")) {
		thrust_profile_csv_ = _sdf->Get<std::string>("thrustProfileCSV");
		if (!LoadThrustProfile(thrust_profile_csv_)) {
			gzerr << "[RATOLaunchSystem] Failed to load thrust profile from: " << thrust_profile_csv_ << std::endl;
		}
	} else {
		gzerr << "[RATOLaunchSystem] thrustProfileCSV parameter is required" << std::endl;
	}

	// Get launch direction (BODY-FRAME; rotated into world frame every tick)
	if (_sdf->HasElement("direction")) {
		direction_ = _sdf->Get<gz::math::Vector3d>("direction");
	}

	direction_.Normalize();

	// Subscribe to ignition commands
	std::string topic = "/" + namespace_ + "/" + model_.Name(_ecm) + ignition_topic_;

	if (!_node.Subscribe(topic, &RATOLaunchSystem::OnIgnitionCommand, this)) {
		gzerr << "[RATOLaunchSystem] Failed to subscribe to [" << topic << "]" << std::endl;
	} else {
		gzdbg << "[RATOLaunchSystem] Subscribed to [" << topic << "]" << std::endl;
	}

	gzdbg << "[RATOLaunchSystem] Plugin configured for model [" << model_.Name(_ecm)
	      << "] link [" << link_name_ << "]" << std::endl;
	gzdbg << "[RATOLaunchSystem] Loaded " << thrust_profile_.size() << " thrust points, burn time: "
	      << total_burn_time_ << "s" << std::endl;
}

void RATOLaunchSystem::PreUpdate(const gz::sim::UpdateInfo &_info,
				 gz::sim::EntityComponentManager &_ecm)
{
	// Launch vehicle if ignition is commanded
	if (ignition_commanded_ && launch_status_ != VEHICLE_LAUNCHED) {

		if (launch_status_ == VEHICLE_STANDBY) {
			// Record simulation timestamp at ignition (NOT wall-clock time,
			// so the profile stays correct regardless of real_time_factor).
			ignition_time_ = _info.simTime;
			launch_status_ = VEHICLE_INLAUNCH;
			gzdbg << "[RATOLaunchSystem] RATO ignited!" << std::endl;

		} else if (launch_status_ == VEHICLE_INLAUNCH) {
			// Calculate elapsed sim time
			double elapsed_time = std::chrono::duration<double>(_info.simTime - ignition_time_).count();

			// Get thrust at current simulation time
			double current_thrust = InterpolateThrustAtTime(elapsed_time);

			if (current_thrust > 0.0 && elapsed_time <= total_burn_time_) {

				if (link_entity_ == gz::sim::kNullEntity) {
					return;
				}

				// Get link world orientation
				gz::sim::Link link(link_entity_);
				const auto world_pose = link.WorldPose(_ecm);

				if (!world_pose.has_value()) {
					return;
				}

				// Rotate body-frame direction into world frame
				const gz::math::Vector3d force = world_pose->Rot().RotateVector(direction_ * current_thrust);

				// Create external wrench command component on rato_link if it doesn't exist
				if (!_ecm.Component<gz::sim::components::ExternalWorldWrenchCmd>(link_entity_)) {
					_ecm.CreateComponent(link_entity_, gz::sim::components::ExternalWorldWrenchCmd());
				}

				// Apply force directly to rato_link. Safe as a plain
				// overwrite (rather than AddWorldWrench) because this
				// plugin has its own dedicated link - nothing else writes
				// to this link's wrench component.
				auto wrenchComp = _ecm.Component<gz::sim::components::ExternalWorldWrenchCmd>(link_entity_);
				if (wrenchComp) {
					gz::msgs::Wrench wrenchMsg;
					gz::msgs::Set(wrenchMsg.mutable_force(), force);
					// Zero torque because force originates directly at CG
					// (rato_link is placed at the same offset as base_link's
					// CoM), so there's no moment arm to account for.
					gz::msgs::Set(wrenchMsg.mutable_torque(), gz::math::Vector3d::Zero);
					wrenchComp->Data() = wrenchMsg;
				}
			} else {
				// Burn completed
				launch_status_ = VEHICLE_LAUNCHED;
				gzdbg << "[RATOLaunchSystem] RATO burn completed after " << elapsed_time << "s" << std::endl;
			}
		}
	}
}

void RATOLaunchSystem::OnIgnitionCommand(const gz::msgs::Boolean &_msg)
{
	if (_msg.data() && !ignition_commanded_) {
		ignition_commanded_ = true;
		gzdbg << "[RATOLaunchSystem] Ignition command received!" << std::endl;
	} else if (!_msg.data()) {
		// Allow reset of ignition command for multiple uses
		ignition_commanded_ = false;
		launch_status_ = VEHICLE_STANDBY;
		gzdbg << "[RATOLaunchSystem] RATO system reset" << std::endl;
	}
}

bool RATOLaunchSystem::LoadThrustProfile(const std::string &csv_file_path)
{
	std::ifstream file(csv_file_path);
	if (!file.is_open()) {
		gzerr << "[RATOLaunchSystem] Cannot open thrust profile file: " << csv_file_path << std::endl;
		return false;
	}

	thrust_profile_.clear();
	std::string line;
	int line_number = 0;

	// Skip header line if present
	if (std::getline(file, line)) {
		line_number++;
		if (line.find("time") != std::string::npos || line.find("Time") != std::string::npos ||
		    line.find("thrust") != std::string::npos || line.find("Thrust") != std::string::npos) {
			// Skip header line
		} else {
			std::istringstream iss(line);
			std::string time_str, thrust_str;
			if (std::getline(iss, time_str, ',') && std::getline(iss, thrust_str, ',')) {
				try {
					ThrustPoint point;
					point.time = std::stod(time_str);
					point.thrust = std::stod(thrust_str);
					thrust_profile_.push_back(point);
				} catch (const std::exception &e) {
					gzerr << "[RATOLaunchSystem] Error parsing line " << line_number << ": " << e.what() << std::endl;
				}
			}
		}
	}

	// Parse remaining lines
	while (std::getline(file, line)) {
		line_number++;
		if (line.empty() || line[0] == '#') continue;

		if (line.find("time") != std::string::npos || line.find("Time") != std::string::npos ||
		    line.find("thrust") != std::string::npos || line.find("Thrust") != std::string::npos) {
			continue;
		}

		std::istringstream iss(line);
		std::string time_str, thrust_str;

		if (std::getline(iss, time_str, ',') && std::getline(iss, thrust_str, ',')) {
			try {
				ThrustPoint point;
				point.time = std::stod(time_str);
				point.thrust = std::stod(thrust_str);
				thrust_profile_.push_back(point);
			} catch (const std::exception &e) {
				gzerr << "[RATOLaunchSystem] Error parsing line " << line_number << ": " << e.what() << std::endl;
			}
		}
	}

	file.close();

	if (thrust_profile_.empty()) {
		gzerr << "[RATOLaunchSystem] No valid thrust data found in CSV file" << std::endl;
		return false;
	}

	std::sort(thrust_profile_.begin(), thrust_profile_.end(),
		  [](const ThrustPoint &a, const ThrustPoint &b) {
			  return a.time < b.time;
		  });

	total_burn_time_ = thrust_profile_.back().time;

	gzdbg << "[RATOLaunchSystem] Loaded " << thrust_profile_.size()
	      << " thrust points from " << csv_file_path << std::endl;
	gzdbg << "[RATOLaunchSystem] Burn duration: " << total_burn_time_ << " seconds" << std::endl;

	return true;
}

double RATOLaunchSystem::InterpolateThrustAtTime(double time) const
{
	if (thrust_profile_.empty()) return 0.0;
	if (time <= 0.0) return 0.0;
	if (time >= total_burn_time_) return 0.0;

	for (size_t i = 0; i < thrust_profile_.size() - 1; ++i) {
		if (time >= thrust_profile_[i].time && time <= thrust_profile_[i + 1].time) {
			double t1 = thrust_profile_[i].time;
			double t2 = thrust_profile_[i + 1].time;
			double f1 = thrust_profile_[i].thrust;
			double f2 = thrust_profile_[i + 1].thrust;

			if (t2 - t1 < 1e-6) return f1;

			double alpha = (time - t1) / (t2 - t1);
			return f1 + alpha * (f2 - f1);
		}
	}

	return thrust_profile_.back().thrust;
}
