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
 * @brief Jet Engine System Plugin
 *
 * Simulates a jet/turbine engine by reading a throttle-to-thrust lookup table
 * from a CSV file and applying the interpolated thrust as a body-frame force
 * on a specified link. Throttle commands are received via gz-transport as
 * gz::msgs::Actuators, using a configurable actuator channel index.
 *
 * Intended to be attached to a dedicated link (e.g. "jet_engine_link") placed
 * at the aircraft's center of mass and rigidly fixed to base_link via a fixed
 * joint in the SDF. Because this plugin has its own link, it applies force
 * directly via ExternalWorldWrenchCmd without needing to coordinate with
 * RATOLaunchSystem, which targets its own separate link.
 *
 * SDF configuration:
 *   <link_name>jet_engine_link</link_name>
 *   <actuator_number>0</actuator_number>
 *   <topic>/model/my_plane/command/motor_speed</topic>
 *   <thrustProfileCSV>/path/to/engine_thrust.csv</thrustProfileCSV>
 *   <direction>1 0 0</direction>          <!-- body-frame thrust direction -->
 *   <max_actuator_value>1.0</max_actuator_value>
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
#include <gz/msgs/actuators.pb.h>
#include <gz/msgs/double.pb.h>
#include <gz/math/Vector3.hh>
#include <gz/math/Quaternion.hh>

#include <atomic>
#include <fstream>
#include <string>
#include <utility>
#include <vector>

namespace jet_engine
{

class JetEngineSystem :
	public gz::sim::System,
	public gz::sim::ISystemConfigure,
	public gz::sim::ISystemPreUpdate
{
public:
	JetEngineSystem();
	~JetEngineSystem();

	void Configure(const gz::sim::Entity &_entity,
		       const std::shared_ptr<const sdf::Element> &_sdf,
		       gz::sim::EntityComponentManager &_ecm,
		       gz::sim::EventManager &_eventMgr) final;

	void PreUpdate(const gz::sim::UpdateInfo &_info,
		       gz::sim::EntityComponentManager &_ecm) final;

private:
	void OnActuatorCommand(const gz::msgs::Actuators &_msg);
	void LoadThrustProfile(const std::string &_csv_path);
	double InterpolateThrust(double _throttle) const;

	// SDF parameters
	std::string link_name_;
	int actuator_number_;
	double max_actuator_value_;
	gz::math::Vector3d direction_; // body-frame thrust axis

	// Thrust lookup table: pair<throttle [0,1], thrust [N]>, sorted ascending
	std::vector<std::pair<double, double>> thrust_curve_;

	// Current normalized throttle [0.0, 1.0], written by transport callback
	std::atomic<double> current_throttle_;

	// Gazebo entities
	gz::sim::Model model_{gz::sim::kNullEntity};
	gz::sim::Entity link_entity_;

	gz::transport::Node _node;
	gz::transport::Node::Publisher thrust_pub_;
};

} // namespace jet_engine
