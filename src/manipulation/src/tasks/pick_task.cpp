#include <tasks/pick_task.h>

const bool registered = TaskFactory::registerTask(
    manipulation::ManipulationPlanRequest::PICK,
    [](const std::string &taskName, const ros::NodeHandle &nh) -> std::unique_ptr<TaskBase>
    {
      return std::make_unique<PickTask>(taskName, nh);
    });

using namespace manipulation;

PickTask::PickTask(const std::string &task_name, const ros::NodeHandle &nh) : TaskBase(task_name, nh)
{
  current_state_stage_ = nullptr;
  attach_object_stage_ = nullptr;
}

bool PickTask::init(const TaskParameters &parameters)
{
  TASK_INFO("Initializing mtc pipeline");
  ROS_INFO_STREAM("[pick_task] On fetch");
  auto sampling_planner = std::make_shared<solvers::PipelinePlanner>();
  sampling_planner->setProperty("goal_joint_tolerance", 1e-5);
  sampling_planner->setPlannerId("RRTConnectkConfigDefault");

  // Cartesian planner
  auto cartesian_planner = std::make_shared<solvers::CartesianPath>();
  cartesian_planner->setMaxVelocityScalingFactor(.1);
  cartesian_planner->setMaxAccelerationScalingFactor(.1);
  cartesian_planner->setStepSize(.01);

  // Set task properties, names used for the specific arm group by robot
  setProperty("group", parameters.arm_group_name_);
  setProperty("eef", parameters.eef_name_);
  setProperty("hand", parameters.hand_group_name_);
  setProperty("ik_frame", parameters.hand_frame_);

  /****************************************************
   *                                                  *
   *               Current State                      *
   *                                                  *
   ***************************************************/
  {
    auto _current_state = std::make_unique<stages::CurrentState>("current state");
    _current_state->setTimeout(20);

    // Verify that object is not attached for picking and if object is attached for placing
    auto applicability_filter =
        std::make_unique<stages::PredicateFilter>("applicability test", std::move(_current_state));
    applicability_filter->setPredicate([&](const SolutionBase &s, std::string &comment)
                                       {
      s.start()->scene()->printKnownObjects(std::cout);

        if (s.start()->scene()->getCurrentState().hasAttachedBody(parameters.target_object_name_))
        {
          comment = "object with id '" + parameters.target_object_name_ + "' is already attached and cannot be picked";
          return false;
        }
      return true; });

    current_state_stage_ = applicability_filter.get();
    addStageToTask(std::move(applicability_filter));
  }
  {
    // Open hand stage
    {
      auto stage = std::make_unique<stages::MoveTo>("open hand", sampling_planner);
      stage->setGroup(parameters.hand_group_name_);
      stage->setGoal(parameters.hand_open_pose_);
      addStageToTask(std::move(stage));
    }

    std::vector<std::string> related_nodes;
    std::vector<std::string> place_subframes;
    std::string support_surface; 
    if (querySceneGraph(parameters.target_object_name_, "is_on", "", related_nodes, place_subframes) == false)
    {
	//ROS_ERROR_STREAM("[" << task_name_.c_str() << "] Could not query scene graph");
      //
      //return 1;
	
    	std::string support_surface = "table";
    }
    else{
    std::string support_surface = related_nodes[0];
    }

    // Move to pick stage
    {
      auto stage = std::make_unique<stages::Connect>(
          "move to pick", stages::Connect::GroupPlannerVector{{parameters.arm_group_name_, sampling_planner}});
      stage->setTimeout(20);
      stage->properties().configureInitFrom(Stage::PARENT);
      addStageToTask(std::move(stage));
    }

    auto alternatives_container = std::make_unique<Fallbacks>("Pick Alternatives");
    for (auto grasp_frame_transform : parameters.grasp_frame_transforms_insertion_order_)
    {
      auto grasp = std::make_unique<SerialContainer>("pick object");
      exposeTo(*grasp, {"eef", "hand", "group", "ik_frame"});
      grasp->properties().configureInitFrom(Stage::PARENT, {"eef", "hand", "group", "ik_frame"});

      /****************************************************

      ***************************************************/
      {
        auto stage = std::make_unique<stages::MoveRelative>("approach object", cartesian_planner);
        stage->properties().set("marker_ns", "approach_object");
        stage->properties().set("link", parameters.hand_frame_);
        stage->properties().configureInitFrom(Stage::PARENT, {"group"});
        stage->setMinMaxDistance(parameters.approach_object_min_dist_, parameters.approach_object_max_dist_);

        // Set hand forward direction
        geometry_msgs::Vector3Stamped vec;
        vec.header.frame_id = parameters.hand_frame_;
        vec.vector.x = 1.0;
        stage->setDirection(vec);
        grasp->insert(std::move(stage));
      }

      /****************************************************
    ---- *               Generate Grasp Pose                *
      ***************************************************/
      {
        // Sample grasp pose
        auto stage = std::make_unique<stages::GenerateGraspPose>("generate grasp pose");
        stage->properties().configureInitFrom(Stage::PARENT);
        stage->properties().set("marker_ns", "grasp_pose");
        stage->setPreGraspPose(parameters.hand_open_pose_);
        stage->setObject(parameters.target_object_name_);
        if(parameters.target_object_name_ == "Cheezeit"){
		stage->setAngleDelta(M_PI);
	}
	else{
		stage->setAngleDelta(M_PI / 12);
	}
        stage->setMonitoredStage(current_state_stage_); // Hook into current state

        // Compute IK
        auto wrapper = std::make_unique<stages::ComputeIK>("grasp pose IK", std::move(stage));
        wrapper->setMaxIKSolutions(8);
        wrapper->setMinSolutionDistance(1.0);
        wrapper->setIKFrame(parameters.grasp_frame_transforms_.at(grasp_frame_transform), parameters.hand_frame_);
        wrapper->properties().configureInitFrom(Stage::PARENT, {"eef", "group"});
        wrapper->properties().configureInitFrom(Stage::INTERFACE, {"target_pose"});
        grasp->insert(std::move(wrapper));
      }

      /****************************************************
    ---- *               Allow Collision (hand object)   *
      ***************************************************/
      {
        auto stage = std::make_unique<stages::ModifyPlanningScene>("allow collision (hand,object)");
        stage->allowCollisions(parameters.target_object_name_, getLinkModelNamesWithCollisionGeometry(parameters.hand_group_name_),
                               true);
        grasp->insert(std::move(stage));
      }

      ROS_INFO_STREAM("[pick_task] On fetch reached allow collision");

      /****************************************************
    ---- *               Close Hand                      *
      ***************************************************/
      {
        auto stage = std::make_unique<stages::MoveTo>("close hand", sampling_planner);
        stage->setGroup(parameters.hand_group_name_);
        stage->setGoal(parameters.hand_close_pose_);
        grasp->insert(std::move(stage));
      }

      /****************************************************
    .... *               Attach Object                      *
      ***************************************************/
      {
        auto stage = std::make_unique<stages::ModifyPlanningScene>("attach object");
        stage->attachObject(parameters.target_object_name_, parameters.hand_frame_);
        attach_object_stage_ = stage.get();
        grasp->insert(std::move(stage));
      }

      /****************************************************
    .... *               Allow collision (object support)   *
      ***************************************************/
      {
        auto stage = std::make_unique<stages::ModifyPlanningScene>("allow collision (object,support)");
        stage->allowCollisions({parameters.target_object_name_}, {support_surface}, true);
        grasp->insert(std::move(stage));
      }

      /****************************************************
    .... *               Lift object                        *
      ***************************************************/
      {
        auto stage = std::make_unique<stages::MoveRelative>("lift object", cartesian_planner);
        stage->properties().configureInitFrom(Stage::PARENT, {"group"});
        stage->setMinMaxDistance(0, parameters.lift_object_max_dist_);
        stage->setIKFrame(parameters.hand_frame_);
        stage->properties().set("marker_ns", "lift_object");

        // Set upward direction
        geometry_msgs::Vector3Stamped vec;
        vec.header.frame_id = parameters.base_frame_;
        vec.vector.z = 1.0;
        stage->setDirection(vec);

	// Set orientation constraint
        // moveit_msgs::OrientationConstraint ocm;
        // ocm.link_name = parameters.hand_frame_;
        // ocm.header.frame_id = parameters.base_frame_;
        // ocm.orientation.w = 1.0;
        // ocm.orientation.x = 0.0;
        // ocm.orientation.y = sqrt(0.5);
        // ocm.orientation.z = 0.0;
        // ocm.orientation.w = sqrt(0.5);
        // ocm.absolute_x_axis_tolerance = 0.2;
        // ocm.absolute_y_axis_tolerance = 0.2;
        // ocm.absolute_z_axis_tolerance = 0.2;
        // ocm.weight = 1.0;

        // moveit_msgs::Constraints level_constraints;
        // level_constraints.orientation_constraints.push_back(ocm);
        // stage->setPathConstraints(level_constraints);

        grasp->insert(std::move(stage));
      }

      /****************************************************
    .... *               Forbid collision (object support)  *
      ***************************************************/
      {
        auto stage = std::make_unique<stages::ModifyPlanningScene>("forbid collision (object,surface)");
        stage->allowCollisions({parameters.target_object_name_}, {support_surface}, false);
        grasp->insert(std::move(stage));
      }
      alternatives_container->insert(std::move(grasp));
    }
    addStageToTask(std::move(alternatives_container));
  }

  return initTask();
}
