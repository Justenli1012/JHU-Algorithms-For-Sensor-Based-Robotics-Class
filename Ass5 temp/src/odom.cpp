#include <cmath>  // C++ mathematical functions: sqrt, atan2, sin, cos.
#include <stdlib.h>
#include <iostream>

/**
   TODO
   Implement a sample motion odometry
   \input sample: The pose of a sample
                  sample[0] is the x coordinate
		  sample[1] is the y coordinate and
		  sample[2] is the angle.
   \output sample: The updated sample
   \input delta: The pose increment in world frame
                 delta[0] = x_t - x_(t-1)
                 delta[1] = y_t - y_(t-1)
                 delta[2] = theta_t - theta_(t-1)
   \input alpha1: robot error parameter
   \input alpha2: robot error parameter
   \input alpha3: robot error parameter
   \input alpha4: robot error parameter
*/

void odometry_model( double sample[3],
		     double delta[3],
		     double alpha1,
		     double alpha2,
		     double alpha3,
		     double alpha4 ){

  // TODO

  double dx = delta[0];
  double dy = delta[1];
  double dtheta = delta[2];
  
  double delta_translation = std::sqrt(dx*dx + dy*dy);

  double delta_rot1 = 0.0;
  // Avoid an undefined movement direction when the robot is stationary.
  if (delta_translation > 1e-9) {
      delta_rot1 = std::atan2(dy, dx) - sample[2];
  }
  double delta_rot2 = dtheta - delta_rot1;

  // Wrap both angles to [-pi, pi].
  delta_rot1 = std::atan2(std::sin(delta_rot1), std::cos(delta_rot1));
  delta_rot2 = std::atan2(std::sin(delta_rot2), std::cos(delta_rot2));

  //Add noise to gaussian motion: sigma^2 = alpha1 * v1^2 + alpha2 * w2^2 ; variance = sigma^2
  double var_rot1 = alpha1 * (delta_rot1*delta_rot1) + alpha2 * (delta_translation*delta_translation);
  double var_rot2 = alpha1 * (delta_rot2*delta_rot2) + alpha2 * (delta_translation*delta_translation);
  double var_trans = alpha3 * (delta_translation*delta_translation) + alpha4 * (delta_rot1*delta_rot1 + delta_rot2*delta_rot2);  
  //convert to sigma
  double sigma_rot1 = std::sqrt(var_rot1);
  double sigma_rot2 = std::sqrt(var_rot2);
  double sigma_trans = std::sqrt(var_trans);

  //generate distribution for each sigma and apply it to find delta_hat
  double noise_rot1 = pf_ran_gaussian(sigma_rot1);
  double delta_rot1_hat = delta_rot1 - noise_rot1;

  double noise_rot2 = pf_ran_gaussian(sigma_rot2);
  double delta_rot2_hat = delta_rot2 - noise_rot2;

  double noise_trans = pf_ran_gaussian(sigma_trans);
  double delta_trans_hat = delta_translation - noise_trans;

  //Final Step: Update new position + orientation of particles
  double theta = sample[2];

  sample[0] = sample[0] + delta_trans_hat * std::cos(theta + delta_rot1_hat);
  sample[1] = sample[1] + delta_trans_hat * std::sin(theta + delta_rot1_hat);
  sample[2] = sample[2] + delta_rot1_hat + delta_rot2_hat;
  sample[2] = std::atan2(std::sin(sample[2]), std::cos(sample[2])); //wrap final orientation to [-pi,pi]
  
}

