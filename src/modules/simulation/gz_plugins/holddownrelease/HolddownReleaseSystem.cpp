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

#include "HolddownReleaseSystem.hpp"

#include <gz/plugin/Register.hh>
#include <gz/sim/components/DetachableJoint.hh>
#include <gz/sim/components/Link.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/Util.hh>
#include <sdf/Element.hh>

using namespace holddown_release;

// Register the plugin
GZ_ADD_PLUGIN(
	HolddownReleaseSystem,
	gz::sim::System,
	HolddownReleaseSystem::ISystemConfigure,
	HolddownReleaseSystem::ISystemPreUpdate
)

void HolddownReleaseSystem::Configure(const gz::sim::Entity &_entity,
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
		gzerr << "[HolddownRelease] Please specify a robotNamespace." << std::endl;
		namespace_ = "";
	}

	// Get child link name (the aircraft link to constrain)
	if (_sdf->HasElement("childLink")) {
		child_link_name_ = _sdf->Get<std::string>("childLink");
	}

	// Get parent link name (the ground anchor)
	if (_sdf->HasElement("parentLink")) {
		parent_link_name_ = _sdf->Get<std::string>("parentLink");
	}

	// Get release topic
	if (_sdf->HasElement("releaseTopic")) {
		release_topic_ = _sdf->Get<std::string>("releaseTopic");
	}

	// Resolve child link entity
	child_link_entity_ = model_.LinkByName(_ecm, child_link_name_);

	if (child_link_entity_ == gz::sim::kNullEntity) {
		gzerr << "[HolddownRelease] Child link [" << child_link_name_
		      << "] not found in model [" << model_.Name(_ecm) << "]" << std::endl;
		return;
	}

	// Resolve parent link entity — search the entire ECM so the anchor can
	// live in a separate static model (avoids compounding model rotation).
	parent_link_entity_ = model_.LinkByName(_ecm, parent_link_name_);

	if (parent_link_entity_ == gz::sim::kNullEntity) {
		_ecm.Each<gz::sim::components::Name, gz::sim::components::Link>(
			[&](const gz::sim::Entity &entity,
			    const gz::sim::components::Name *name,
			    const gz::sim::components::Link *) -> bool {
				if (name->Data() == parent_link_name_) {
					parent_link_entity_ = entity;
					return false;
				}
				return true;
			});
	}

	if (parent_link_entity_ == gz::sim::kNullEntity) {
		gzerr << "[HolddownRelease] Parent link [" << parent_link_name_
		      << "] not found in model or world" << std::endl;
		return;
	}

	// Create the detachable joint to lock the aircraft to the anchor
	joint_entity_ = _ecm.CreateEntity();
	_ecm.CreateComponent(joint_entity_,
			     gz::sim::components::DetachableJoint({parent_link_entity_,
					     child_link_entity_,
					     "fixed"}));

	joint_created_ = true;

	gzdbg << "[HolddownRelease] Hold-down joint created between ["
	      << parent_link_name_ << "] and [" << child_link_name_
	      << "], vehicle locked" << std::endl;

	// Subscribe to release commands
	std::string topic = "/" + namespace_ + "/" + model_.Name(_ecm) + release_topic_;

	if (!node_.Subscribe(topic, &HolddownReleaseSystem::OnReleaseCommand, this)) {
		gzerr << "[HolddownRelease] Failed to subscribe to [" << topic << "]" << std::endl;
	} else {
		gzdbg << "[HolddownRelease] Subscribed to release topic [" << topic << "]" << std::endl;
	}
}

void HolddownReleaseSystem::PreUpdate(const gz::sim::UpdateInfo &_info,
				      gz::sim::EntityComponentManager &_ecm)
{
	if (release_commanded_ && joint_created_ && joint_entity_ != gz::sim::kNullEntity) {
		_ecm.RequestRemoveEntity(joint_entity_);
		joint_entity_ = gz::sim::kNullEntity;
		joint_created_ = false;
		gzdbg << "[HolddownRelease] Hold-down released! Vehicle is free." << std::endl;
	}
}

void HolddownReleaseSystem::OnReleaseCommand(const gz::msgs::Boolean &_msg)
{
	if (_msg.data() && !release_commanded_) {
		release_commanded_ = true;
		gzdbg << "[HolddownRelease] Release command received!" << std::endl;
	}
}
