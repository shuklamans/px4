#include "JetEngineSystem.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>

#include <gz/plugin/Register.hh>
#include <gz/sim/EntityComponentManager.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/ExternalWorldWrenchCmd.hh>
#include <gz/sim/components/Name.hh>

GZ_ADD_PLUGIN(
    jet_engine::JetEngineSystem,
    gz::sim::System,
    jet_engine::JetEngineSystem::ISystemConfigure,
    jet_engine::JetEngineSystem::ISystemPreUpdate
)

namespace jet_engine
{

JetEngineSystem::JetEngineSystem()
    : actuator_number_(0),
      max_actuator_value_(1.0),
      direction_(1.0, 0.0, 0.0),
      current_throttle_(0.0),
      link_entity_(gz::sim::kNullEntity)
{
}

JetEngineSystem::~JetEngineSystem() = default;

void JetEngineSystem::Configure(const gz::sim::Entity &_entity,
				const std::shared_ptr<const sdf::Element> &_sdf,
				gz::sim::EntityComponentManager &_ecm,
				gz::sim::EventManager &/*_eventMgr*/)
{
	model_ = gz::sim::Model(_entity);

	// 1. Dedicated Link Lookup
	if (_sdf->HasElement("link_name")) {
		link_name_ = _sdf->Get<std::string>("link_name");
		link_entity_ = model_.LinkByName(_ecm, link_name_);

		if (link_entity_ == gz::sim::kNullEntity) {
			gzerr << "[JetEngineSystem] Link [" << link_name_ << "] not found." << std::endl;
		} else {
			gzmsg << "[JetEngineSystem] Attached to dedicated link: " << link_name_ << std::endl;
		}
	} else {
		gzerr << "[JetEngineSystem] <link_name> is required." << std::endl;
	}

	// 2. Actuator & Scale Settings
	if (_sdf->HasElement("actuator_number")) {
		actuator_number_ = _sdf->Get<int>("actuator_number");
	}

	if (_sdf->HasElement("max_actuator_value")) {
		max_actuator_value_ = _sdf->Get<double>("max_actuator_value");

		if (max_actuator_value_ <= 0.0) {
			gzwarn << "[JetEngineSystem] max_actuator_value must be positive; using default 1.0." << std::endl;
			max_actuator_value_ = 1.0;
		}
	}

	// 3. Direction Vector (body-frame; rotated into world frame every tick)
	if (_sdf->HasElement("direction")) {
		direction_ = _sdf->Get<gz::math::Vector3d>("direction");
		if (direction_.Length() > 1e-6) {
			direction_.Normalize();
		} else {
			direction_ = gz::math::Vector3d::UnitX;
		}
	}

	// 4. Topic & Subscriptions
	std::string topic = "/" + model_.Name(_ecm) + "/command/motor_speed";

	if (_sdf->HasElement("topic")) {
		topic = _sdf->Get<std::string>("topic");
		// Ensure leading slash if custom topic is provided in SDF
		if (!topic.empty() && topic[0] != '/') {
			topic = "/" + topic;
		}
	}

	_node.Subscribe(topic, &JetEngineSystem::OnActuatorCommand, this);
	gzmsg << "[JetEngineSystem] Subscribed to topic: " << topic << std::endl;

	// 5. Thrust Profile CSV Loading
	if (_sdf->HasElement("thrustProfileCSV")) {
		std::string csv_path = _sdf->Get<std::string>("thrustProfileCSV");
		LoadThrustProfile(csv_path);
	} else {
		gzerr << "[JetEngineSystem] <thrustProfileCSV> is required." << std::endl;
	}

	// 6. Thrust Publisher
	std::string thrust_pub_topic = "/model/" + model_.Name(_ecm) + "/jet_engine/thrust";
	thrust_pub_ = _node.Advertise<gz::msgs::Double>(thrust_pub_topic);
}

void JetEngineSystem::PreUpdate(const gz::sim::UpdateInfo &_info,
				gz::sim::EntityComponentManager &_ecm)
{
	if (link_entity_ == gz::sim::kNullEntity || thrust_curve_.empty()) {
		return;
	}

	const double throttle = current_throttle_.load();
	const double thrust_n = InterpolateThrust(throttle);

	// Publish thrust telemetry
	if (thrust_pub_) {
		gz::msgs::Double msg;
		msg.set_data(thrust_n);
		thrust_pub_.Publish(msg);
	}

	// Resolve link pose to orient thrust vector into world frame
	gz::sim::Link link(link_entity_);
	const auto world_pose = link.WorldPose(_ecm);

	if (!world_pose.has_value()) {
		return;
	}

	const gz::math::Vector3d world_force = world_pose->Rot().RotateVector(direction_ * thrust_n);

	// Fetch or create ExternalWorldWrenchCmd on jet_engine_link
	if (!_ecm.Component<gz::sim::components::ExternalWorldWrenchCmd>(link_entity_)) {
		_ecm.CreateComponent(link_entity_, gz::sim::components::ExternalWorldWrenchCmd());
	}

	auto *wrench_comp = _ecm.Component<gz::sim::components::ExternalWorldWrenchCmd>(link_entity_);

	if (wrench_comp) {
		gz::msgs::Wrench wrench_msg;
		gz::msgs::Set(wrench_msg.mutable_force(), world_force);
		// Zero torque: jet_engine_link is placed at the same offset as
		// base_link's CoM, so the force already passes through CG - no
		// moment arm to account for.
		gz::msgs::Set(wrench_msg.mutable_torque(), gz::math::Vector3d::Zero);

		// Plain overwrite is safe here (rather than AddWorldWrench)
		// because this plugin has its own dedicated link - RATOLaunchSystem
		// writes to a different link entirely, so there's no shared
		// component to conflict over.
		wrench_comp->Data() = wrench_msg;
	}
}

void JetEngineSystem::OnActuatorCommand(const gz::msgs::Actuators &_msg)
{
	if (actuator_number_ < _msg.velocity_size()) {
		double raw = _msg.velocity(actuator_number_);
		double norm = std::clamp(raw / max_actuator_value_, 0.0, 1.0);
		current_throttle_.store(norm);
	}
}

void JetEngineSystem::LoadThrustProfile(const std::string &_csv_path)
{
	std::ifstream file(_csv_path);
	if (!file.is_open()) {
		gzerr << "[JetEngineSystem] Failed to open CSV: " << _csv_path << std::endl;
		return;
	}

	thrust_curve_.clear();
	std::string line;
	while (std::getline(file, line)) {
		if (line.empty() || line[0] == '#') continue;
		std::stringstream ss(line);
		std::string t_str, f_str;
		if (std::getline(ss, t_str, ',') && std::getline(ss, f_str, ',')) {
			try {
				double throttle = std::stod(t_str);
				double force = std::stod(f_str);
				thrust_curve_.emplace_back(throttle, force);
			} catch (...) {}
		}
	}
	gzmsg << "[JetEngineSystem] Loaded " << thrust_curve_.size() << " thrust profile points." << std::endl;
}

double JetEngineSystem::InterpolateThrust(double _throttle) const
{
	if (thrust_curve_.empty()) return 0.0;
	if (_throttle <= thrust_curve_.front().first) return thrust_curve_.front().second;
	if (_throttle >= thrust_curve_.back().first) return thrust_curve_.back().second;

	for (size_t i = 0; i < thrust_curve_.size() - 1; ++i) {
		if (_throttle >= thrust_curve_[i].first && _throttle <= thrust_curve_[i+1].first) {
			double t0 = thrust_curve_[i].first;
			double f0 = thrust_curve_[i].second;
			double t1 = thrust_curve_[i+1].first;
			double f1 = thrust_curve_[i+1].second;
			return f0 + (_throttle - t0) * (f1 - f0) / (t1 - t0);
		}
	}
	return 0.0;
}

} // namespace jet_engine
