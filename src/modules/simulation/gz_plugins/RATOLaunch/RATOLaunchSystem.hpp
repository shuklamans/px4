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
 *	notice, this list of conditions and the following disclaimer in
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

/**
 * @brief RATO Launch System Plugin
 *
 * Simulates Rocket Assisted Take Off (RATO) for fixed wing vehicles. Uses a
 * CSV file with a time-vs-thrust profile for realistic rocket motor
 * simulation. Ignition is triggered by an external gz-transport command,
 * independent of the PX4 stack.
 *
 * Intended to be attached to a dedicated link (e.g. "rato_link") placed at
 * the aircraft's center of mass and rigidly fixed to base_link via a fixed
 * joint in the SDF. Because this plugin has its own link, it applies force
 * directly via ExternalWorldWrenchCmd without needing to coordinate with
 * JetEngineSystem, which targets its own separate link.
 *
 * <direction> is a BODY-FRAME vector (rotated into world frame using the
 * link's current orientation every tick), so it represents the actual
 * mounting axis/cant of the motor relative to the fuselage - it should NOT
 * also encode the launch rail angle, since that's already part of the
 * airframe's own initial pose.
 *
 * @author PX4 Development Team
 */

#pragma once

#include <gz/sim/System.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/Link.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/transport/Node.hh>
#include <gz/msgs/boolean.pb.h>
#include <gz/math/Vector3.hh>
#include <chrono>
#include <string>
#include <vector>
#include <fstream>

namespace rato_launch
{

enum LaunchStatus {
	VEHICLE_STANDBY,
	VEHICLE_INLAUNCH,
	VEHICLE_LAUNCHED
};

struct ThrustPoint {
	double time;   // Time in seconds from ignition
	double thrust; // Thrust in Newtons
};

class RATOLaunchSystem:
	public gz::sim::System,
	public gz::sim::ISystemConfigure,
	public gz::sim::ISystemPreUpdate
{
public:
	void Configure(const gz::sim::Entity &_entity,
		       const std::shared_ptr<const sdf::Element> &_sdf,
		       gz::sim::EntityComponentManager &_ecm,
		       gz::sim::EventManager &_eventMgr) final;

	void PreUpdate(const gz::sim::UpdateInfo &_info,
		       gz::sim::EntityComponentManager &_ecm) final;

private:
	// Callback for ignition command
	void OnIgnitionCommand(const gz::msgs::Boolean &_msg);

	// Load thrust profile from CSV file
	bool LoadThrustProfile(const std::string &csv_file_path);

	// Interpolate thrust at given elapsed simulation time since ignition
	double InterpolateThrustAtTime(double time) const;

	// Plugin parameters from SDF
	std::string namespace_;
	std::string link_name_;
	std::string ignition_topic_{"/rato_ignition"};
	std::string thrust_profile_csv_;
	gz::math::Vector3d direction_{1.0, 0.0, 0.0}; // Body-frame thrust axis

	// RATO control variables
	LaunchStatus launch_status_{VEHICLE_STANDBY};
	std::chrono::steady_clock::duration ignition_time_{}; // sim-time at ignition
	bool ignition_commanded_{false};

	// Thrust profile data
	std::vector<ThrustPoint> thrust_profile_;
	double total_burn_time_{0.0};

	// Gazebo entities and components
	gz::sim::Model model_;
	gz::sim::Entity link_entity_{gz::sim::kNullEntity};

	// Transport
	gz::transport::Node _node;

	// Model entity
	gz::sim::Entity model_entity_{gz::sim::kNullEntity};
};

} // namespace rato_launch
