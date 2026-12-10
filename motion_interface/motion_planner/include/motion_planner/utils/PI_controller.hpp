#ifndef MOTION_PLANNER_UTILS_PI_CONTROLLER_HPP
#define MOTION_PLANNER_UTILS_PI_CONTROLLER_HPP


#include <cmath>
#include <rclcpp/rclcpp.hpp>

namespace motion_planner {

  class PIController {
  private:
    double kp_;
    double ki_;
    double output_bound_;
    double integral_{0.0};
    double prev_error_{0.0};

  public:
    PIController(double kp = 0.0,
                 double ki = 0.0, 
                 double output_bound = 0.0)
      : kp_(kp), ki_(ki), output_bound_(output_bound) {}

    double update(double error, double dt) {
      // PI controller formula: https://engineering.stackexchange.com/a/29821
      integral_ += (error + prev_error_)/2 * dt;
      double output = kp_ * error + ki_ * integral_;
      
      // Clamp output
      output = std::max(-output_bound_, std::min(output_bound_, output));
      
      prev_error_ = error;
      return output;
    }

    void reset() {
      integral_ = 0.0;
      prev_error_ = 0.0;
    }

    void setGains(double kp, double ki) {
      kp_ = kp;
      ki_ = ki;
    }

    void setOutputBound(double output_bound) {
      output_bound_ = output_bound;
    }

    void getErrorState(double &prev_error, double &integral) const {
      prev_error = prev_error_;
      integral = integral_;
    }

  };

} // namespace motion_planner

#endif // MOTION_PLANNER_UTILS_PI_CONTROLLER_HPP