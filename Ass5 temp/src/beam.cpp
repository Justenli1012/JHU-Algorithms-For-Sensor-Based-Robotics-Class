#include <cmath>



/**
  Correct range: p_hit
  \input r: the measured range of a laser beam
  \input rs: the true range of the beam (expected range)
  \input z_max: maximum sensor range
  \input: sigma_hit: sensor standard deviation
  \return phit
*/
double p_hit( double r, double rs, double z_max, double sigma_hit ){
  // TODO

  // p_hit (z | x,m) = n_hit * N(z_true, sigma) for 0<= z <= z_max
  double phit=0.0;
  double n_hit = 0.0; 
  double gaussian = 0.0;
  
  // Reject invalid measurements and parameters.
  if (!std::isfinite(r) || !std::isfinite(rs) || !std::isfinite(z_max) || !std::isfinite(sigma_hit) ||
      r < 0.0 || r > z_max ||  z_max <= 0.0 || sigma_hit <= 0.0) {
      return 0.0;
  }

  n_hit = 2/( std::erf((z_max-rs)/(std::sqrt(2)*sigma_hit)) - std::erf(-rs/(std::sqrt(2)*sigma_hit)) );
  double exponent = -((r-rs)*(r-rs))/(2*sigma_hit*sigma_hit);
  gaussian = std::exp(exponent) / ( sigma_hit*std::sqrt(2*M_PI) );
  phit = n_hit * gaussian;
  
  return phit;
}

/**
  Unexpected object: p_short
  \input r: the measured range of a laser beam
  \input rs: the true range of the beam
  \input lambda_short: exponential parameter
  \return p_short
*/
double p_short( double r, double rs, double z_max, double lambda_short ){
  // TODO
  double pshort=0.0;
  double n_short = 0.0;

  // Ignore invalid readings and parameters.
    if (!std::isfinite(r) || !std::isfinite(rs) || !std::isfinite(z_max) || !std::isfinite(lambda_short) ||
        r < 0.0 || r > rs || r > z_max || rs <= 0.0 || z_max <= 0.0 || lambda_short <= 0.0) {
        return 0.0;
    }

  double n_exponential = -(lambda_short*rs);
  n_short = 1/ (1-std::exp(n_exponential));
  
  double p_exponential = -(lambda_short*r);
  pshort = n_short * lambda_short * std::exp(p_exponential);
  
  return pshort;
}

/**
  Failure: p_max
  \input r: the measured range of a laser beam
  \input rs: the true range of the beam
  \input z_max: maximum sensor range
  \return p_max
 */
double p_max( double r, double rs, double z_max ){
  // TODO
  double pmax=0.0;

  if (!std::isfinite(r) || !std::isfinite(z_max) || z_max <= 0.0) {
    return 0.0;
  }

  if (r == z_max) {
    pmax = 1.0;
  }
  return pmax;
}  

/**
   Random measurement: p_rand
  \input r: the measured range of a laser beam
  \input rs: the true range of the beam
  \input z_max: maximum sensor range
  \return p_rand
*/
double p_rand( double r, double rs, double z_max ){
  // TODO
  double prand=0.0;

   // Ignore invalid laser readings and parameters.
  if (!std::isfinite(r) || !std::isfinite(z_max) 
      || r < 0.0 || r > z_max || z_max <= 0.0) {
      return 0.0;
  }

  prand = 1/z_max;
  return prand;
}

/**
   beam model
   Implement the beam model for a laser range finder. The function
   returns the probability P( z | s, m ), that is the probability that a 
   measurement z was caused by a robot in a state s and in a map m.
   \input Map* m:  The map of the environment the robot.
   \input Scan z: A vector of laser beams. Each beam has two members: range and 
                  bearing. You can access the range if the ith beam with
		  z[i].range and the bearing of the ith beam with z[i].bearing.
   \input State s: The state of the robot with respect to the world frame.
                   The x coordinate is given by s[0], the y coordinate by s[1]
		   and the angle theta by s[2].
   \input Pose laser_pose: The position and orientation of the laser with 
                           respect to the robot's coordinate frame. The x, y
			   and angle are given by coordinate is laser_pose[0]
			   laser_pose[1] and laser_pose[2] respectively.
   \input sigma_hit: The standard variation of errors of a beam
   \input lambda_short: The p_short exponential parameter
   \input z_max:  The laser maximum range (in meters)
   \input w_hit:  The coefficient of measurements
   \input w_short:The coefficient of measurements
   \input w_max:  The coefficient of measurements
   \input w_rand: The coefficient of random errors
   \return        The probability p( z | s, m )
*/

double beam_model( Map* map,
		   Scan& z,
		   State s, 
		   Pose laser_pose, 
		   double sigma_hit, 
		   double lambda_short,
		   double z_max, 
		   double w_hit,
		   double w_short,
		   double w_max,
		   double w_rand ){

  // Check that the map and maximum laser range are valid.
    if (map == nullptr || !std::isfinite(z_max) || z_max <= 0.0) {
        return 0.0;
    }

  // z[i].range //distance of sensor reading
  // z[i].bearing //direction/orientation of sensor reading
  // //s = [x y theta] s[0] s[1] s[2]
  // //laser_pose = position (x,y) and orientation (theta) of laser wrt to robot frame

  // w_vect = [w_hit, w_short, w_max, w_rand]
  // p_vect = [p_hit, p_short, p_max, p_rand]

  // for (size_t )
  // double r = z[i].range;


  // Step1: Get the robot's orientation in the world frame and laser position into world frame from robot frame
  // Extract the robot's world orientation.
  double theta = s[2];
  // Transform the laser's x position to world coordinates: x_L = x + x_laser*cos(theta) - y_laser*sin(theta)
  double x_L = s[0] + std::cos(theta) * laser_pose[0] - std::sin(theta) * laser_pose[1];
  // Transform the laser's y position to world coordinates. y_L = y + x_laser*sin(theta) + y_laser*cos(theta)
  double y_L = s[1] + std::sin(theta) * laser_pose[0] + std::cos(theta) * laser_pose[1];
  
  //Accumulate the beam probabilities
  double p = 0.0;
  int valid_beams = 0;

  //Step3: Loop through laser scans
  for (size_t i = 0; i < z.size(); i += 5) { //use every 5 scans to reduce computation time
    double r = z[i].range; //get distance

    // Ignore invalid laser measurements.
    if (!std::isfinite(r) || !std::isfinite(z[i].bearing) || r < 0.0 || r > z_max) {
        continue;
    }

    // Step4: Calculate laser beam direction: theta_laser_world = theta_robot + theta_laser + theta_beam
    // Convert the beam's sensor-relative angle into a world-frame angle
    double bearing = theta + laser_pose[2] + z[i].bearing;

    //Step5: calc rs
    double rs = map_calc_range(map, x_L, y_L, bearing, z_max);
    //Check: Ignore invalid predicted ranges.
    if (!std::isfinite(rs) || rs < 0.0 || rs > z_max) {
        continue;
    }

    //Step6: Calc all 4 p probabilities
    double phit = p_hit(r, rs, z_max, sigma_hit);
    double pshort = p_short(r, rs, z_max, lambda_short);
    double pmax = p_max(r, rs, z_max);
    double prand = p_rand(r, rs, z_max);

    //Step7: Calc weighted sum
    //This implements p = w^T * p_vector
    double p_beam = w_hit * phit
                  + w_short * pshort
                  + w_max * pmax
                  + w_rand * prand;

    //step 8: Add this beam's probability to the scan score.
    p += p_beam;
    valid_beams++;
  }

  //If no valid beams were available, return neutral score.
  if (valid_beams == 0) {
      return 1.0;
  }

  return p;
}
          