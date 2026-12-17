// Gazebo Classic is bad at friction between a gripper and a small object: the
// object slips or shoots out. This plugin fastens the object to the hand, but
// only when it really is between the closed fingers:
//   - its centre is less than `reach` from the point between the fingertips
//   - the gap between the fingers is no bigger than the object (+ `slack`)
// It lets go as soon as the fingers open. A badly aimed grasp still fails.
#include <gazebo/common/Plugin.hh>
#include <gazebo/physics/physics.hh>

#include <string>

namespace gazebo {

class GraspFix : public WorldPlugin {
public:
    void Load(physics::WorldPtr world, sdf::ElementPtr sdf) override {
        world_ = world;
        robot_ = sdf->Get<std::string>("robot", "turtlebot3").first;
        suffix_ = sdf->Get<std::string>("object_suffix", "_cube").first;
        size_ = sdf->Get<double>("object_size", 0.04).first;
        reach_ = sdf->Get<double>("reach", 0.015).first;
        slack_ = sdf->Get<double>("slack", 0.004).first;
        update_ = event::Events::ConnectWorldUpdateBegin([this](const common::UpdateInfo&) { Update(); });
    }

private:
    physics::WorldPtr world_;
    physics::JointPtr joint_;
    physics::LinkPtr held_;
    event::ConnectionPtr update_;
    std::string robot_, suffix_;
    double size_, reach_, slack_;

    void Update() {
        const physics::ModelPtr robot = world_->ModelByName(robot_);
        if (!robot) return;
        const physics::LinkPtr hand = robot->GetLink("link5");
        const physics::LinkPtr left = robot->GetLink("gripper_left_link");
        const physics::LinkPtr right = robot->GetLink("gripper_right_link");
        if (!hand || !left || !right) return;

        // The inner face of each finger is at the origin of its link.
        const double gap = (left->WorldPose().Pos() - right->WorldPose().Pos()).Length();

        if (joint_) {
            if (gap > size_ + 2 * slack_) Release();
            return;
        }
        if (gap > size_ + slack_) return;

        const ignition::math::Vector3d grip =
            hand->WorldPose().CoordPositionAdd(ignition::math::Vector3d(0.126, 0, 0));
        for (const physics::ModelPtr& model : world_->Models()) {
            const std::string name = model->GetName();
            if (name.size() < suffix_.size() ||
                name.compare(name.size() - suffix_.size(), suffix_.size(), suffix_) != 0)
                continue;
            if (model->WorldPose().Pos().Distance(grip) < reach_) {
                Hold(robot, hand, model->GetLink("link"));
                return;
            }
        }
    }

    void Hold(const physics::ModelPtr& robot, const physics::LinkPtr& hand, const physics::LinkPtr& object) {
        joint_ = world_->Physics()->CreateJoint("fixed", robot);
        joint_->Load(hand, object, ignition::math::Pose3d::Zero);
        joint_->Init();
        object->SetCollideMode("none");  // the fingers would fight the joint
        held_ = object;
        gzmsg << "Grasp fix: holding " << object->GetModel()->GetName() << "\n";
    }

    void Release() {
        joint_->Detach();
        joint_.reset();
        held_->SetCollideMode("all");
        held_.reset();
        gzmsg << "Grasp fix: released\n";
    }
};

GZ_REGISTER_WORLD_PLUGIN(GraspFix)

}  // namespace gazebo
