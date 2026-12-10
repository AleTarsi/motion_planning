#ifndef MOTION_PLANNER_UTILS_PARAMS_HPP
#define MOTION_PLANNER_UTILS_PARAMS_HPP

#include <string>

namespace motion_planner_
{
  /**
   * @struct ConfigParams
   * @brief Struct to hold motion planner configuration parameters
   * 
   * This struct encapsulates all configurable parameters required for setting up
   * the motion planner, including planning group, pipeline, scaling factors,
   * tolerances, and solver settings.
   */
  struct ConfigParams
  {   
      // Kinematic parameters
      std::string PLANNING_GROUP;
      std::string HAND_PLANNING_GROUP;
      std::string BASE_FRAME;
      std::string END_EFFECTOR_LINK;

      // Planning pipeline
      std::string SOLVER_ID;
      float PLANNING_TIME;
      int NUM_PLANNING_ATTEMPTS;

      // Tolerances
      float XYZ_TOLERANCE;
      float RPY_TOLERANCE;
      
      // Scaling factors
      float VELOCITY_SCALING_FACTOR;
      float ACCELERATION_SCALING_FACTOR;
  };


} // namespace motion_planner


#endif // MOTION_PLANNER_UTILS_PARAMS_HPP