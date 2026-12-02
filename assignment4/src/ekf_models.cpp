
#include "ekf_models.hpp"
#include "utilities.h"
#include <cmath>

/**
   TODO (1)
   Evaluate the system function.
   Compute the process model.
   This function returns the prediction of the next state based on the 
   current state estimate and the commmand input (linear/angular velocities).
   \param state_in    The current state estimate
   \param v           The input linear velocity
   \param w           The input angular velocity
   \param dt          Delta time
*/
State sys_evaluate_f( const State& state_in, double v, double w, double dt ){
  // TODO Given state_in and delta_x and delta_w increments determine the prior
  // estimate state_out

  State state_out;

  //current state
  double x = state_in.x[State::POS_X];
  double y = state_in.x[State::POS_Y];
  double z = state_in.x[State::POS_Z];
  double theta_x = state_in.x[State::ROT_R];
  double theta_y = state_in.x[State::ROT_P];
  double theta_z = state_in.x[State::ROT_Y];

  //define six components of f; f = s_t+1 = [x y z theta_x theta_y theta_z].T 
  double x_dot = v* (cos(theta_y) * cos(theta_z));
  double x_next = x + x_dot*dt;

  double y_dot = v*(cos(theta_x)*sin(theta_z)  +  sin(theta_x)*sin(theta_y)*cos(theta_z));
  double y_next = y + y_dot*dt;

  double z_dot = v*(sin(theta_x)*sin(theta_z)  -  cos(theta_x)*sin(theta_y)*cos(theta_z));
  double z_next = z + z_dot*dt;

  double f4 = theta_x;
  double f5 = theta_y;
  double f6 = theta_z + w*dt;

  // Stack the six terms into f
  state_out.x[State::POS_X] = x_next;
  state_out.x[State::POS_Y] = y_next;
  state_out.x[State::POS_Z] = z_next;
  state_out.x[State::ROT_R] = f4;
  state_out.x[State::ROT_P] = f5;
  state_out.x[State::ROT_Y] = f6;

  return state_out;
}

/**
   TODO (2)
   Evaluate the system Jacobian.
   This function evaluates the Jacobian of the system functions g (see 
   sys_evaluate_g). The entry G[i][j] represents ( d g_i / d s_j )
   \param[out] G      The 6x6 Jacobian of the function g
   \param state       The state of the robot
   \param v           The input linear velocity
   \param w           The input angular velocity
   \param dt          Delta time
*/
void sys_evaluate_A( double A[6][6], const State& state, double v, double w, double dt ){
  // TODO
  // Given state, v, w and dt. Compute the system Jacobian A
  
  //initialize A, all values to zero
  for( int r=0; r<6; r++ )
    for( int c=0; c<6; c++ )
      A[r][c] = 0.0;

  // Current orientation
  double theta_x = state.x[State::ROT_R];
  double theta_y = state.x[State::ROT_P];
  double theta_z = state.x[State::ROT_Y];

  // A = [1 0 0 | 0    A_04  A_05 ]
  //     [0 1 0 | A_13 A_14  A_15 ]
  //     [0 0 1 | A_23 A_24  A_25 ]
  //     [0 0 0 | 1      0     0  ]
  //     [0 0 0 | 0      1     0  ]
  //     [0 0 0 | 0      0     1  ]

  // Row 1
  A[0][0] = 1.0;
  A[0][4] = -dt * v * cos(theta_z) * sin(theta_y);
  A[0][5] = -dt * v * cos(theta_y) * sin(theta_z);

  // Row 2
  A[1][1] = 1.0;

  A[1][3] =
      -dt * v *
      (sin(theta_x) * sin(theta_z)
       - cos(theta_x) * cos(theta_z) * sin(theta_y));

  A[1][4] =
      dt * v *
      cos(theta_y) * cos(theta_z) * sin(theta_x);

  A[1][5] =
      dt * v *
      (cos(theta_x) * cos(theta_z)
       - sin(theta_x) * sin(theta_y) * sin(theta_z));

  // Row 3
  A[2][2] = 1.0;

  A[2][3] =
      dt * v *
      (cos(theta_x) * sin(theta_z)
       + cos(theta_z) * sin(theta_x) * sin(theta_y));

  A[2][4] =
      -dt * v *
      cos(theta_x) * cos(theta_y) * cos(theta_z);

  A[2][5] =
      dt * v *
      (cos(theta_z) * sin(theta_x)
       + cos(theta_x) * sin(theta_y) * sin(theta_z));

  // Orientation rows
  A[3][3] = 1.0;
  A[4][4] = 1.0;
  A[5][5] = 1.0;
}
  
/**
   TODO (3)
   Fill in the value of the process covariance matrix. The rows/columns of C are
   in the following order [POS_X POS_Y POS_Z ROT_R ROT_P ROT_Y ].
   \param[out] Q Covariance matrix of the system.
   \param state_in    The current state estimate
   \param v           The input linear velocity
   \param w           The input angular velocity
   \param dt          Delta time
*/
void sys_evaluate_WMWt( double WMWt[6][6], const State& state, double v, double w, double dt ){
  //initialize matrix W*M*W.T
  for( int r=0; r<6; r++ )
    for( int c=0; c<6; c++ )
      WMWt[r][c] = 0.0;

  // TODO: Fill in WMWt
  // Current orientation
  double theta_x = state.x[State::ROT_R];
  double theta_y = state.x[State::ROT_P];
  double theta_z = state.x[State::ROT_Y];

  // Motion noise tuning parameters (Need Tuning)
  double alpha1 = 0.1;
  double alpha2 = 0.05;
  double alpha3 = 0.1;
  double alpha4 = 0.1;

  WMWt[0][0] = (dt*dt)*pow(cos(theta_y),2.0)*pow(cos(theta_z),2.0)*(alpha1*(v*v)+alpha2*(w*w));
  WMWt[0][1] = (dt*dt)*cos(theta_y)*cos(theta_z)*(cos(theta_x)*sin(theta_z)+cos(theta_z)*sin(theta_x)*sin(theta_y))*(alpha1*(v*v)+alpha2*(w*w));
  WMWt[0][2] = (dt*dt)*cos(theta_y)*cos(theta_z)*(sin(theta_x)*sin(theta_z)-cos(theta_x)*cos(theta_z)*sin(theta_y))*(alpha1*(v*v)+alpha2*(w*w));
  WMWt[1][0] = (dt*dt)*cos(theta_y)*cos(theta_z)*(cos(theta_x)*sin(theta_z)+cos(theta_z)*sin(theta_x)*sin(theta_y))*(alpha1*(v*v)+alpha2*(w*w));
  WMWt[1][1] = (dt*dt)*pow(cos(theta_x)*sin(theta_z)+cos(theta_z)*sin(theta_x)*sin(theta_y),2.0)*(alpha1*(v*v)+alpha2*(w*w));
  WMWt[1][2] = (dt*dt)*(cos(theta_x)*sin(theta_z)+cos(theta_z)*sin(theta_x)*sin(theta_y))*(sin(theta_x)*sin(theta_z)-cos(theta_x)*cos(theta_z)*sin(theta_y))*(alpha1*(v*v)+alpha2*(w*w));
  WMWt[2][0] = (dt*dt)*cos(theta_y)*cos(theta_z)*(sin(theta_x)*sin(theta_z)-cos(theta_x)*cos(theta_z)*sin(theta_y))*(alpha1*(v*v)+alpha2*(w*w));
  WMWt[2][1] = (dt*dt)*(cos(theta_x)*sin(theta_z)+cos(theta_z)*sin(theta_x)*sin(theta_y))*(sin(theta_x)*sin(theta_z)-cos(theta_x)*cos(theta_z)*sin(theta_y))*(alpha1*(v*v)+alpha2*(w*w));
  WMWt[2][2] = (dt*dt)*pow(sin(theta_x)*sin(theta_z)-cos(theta_x)*cos(theta_z)*sin(theta_y),2.0)*(alpha1*(v*v)+alpha2*(w*w));
  WMWt[5][5] = (dt*dt)*(alpha3*(v*v)+alpha4*(w*w));
}

/**
   TODO (3)
   Evaluate the GPS observation function.
   This function returns the expected satellite fix given the state of the robot
   \param state The state estimate
   \return      A satellite navigation fix (only the latitute, longitude
                and altitude members are used)
*/
sensor_msgs::msg::NavSatFix meas_evaluate_gps( const State& state ){
  // TODO
  // Given prior estimate state, determine the expected GPS measurement nsf

  // reads out Gazebo x,y,z and GPS latitude/longitude/altitude 
  // for calculating a0, a1, a2, b0, b1, b2
  // for finding gps: nsf[] 
  
  //nsf = h_gps * state
  // for gps = h_gps * [x y z]
  // this simplifies to 3 equations

  // [ latitude, longitude, altitude ] = C * [x y z].T + b; affine transformation b/c assume locally flat earth
  //latitude = a0 + a1*x + a2*y
  //longitude = b0 + b1*x + b2*y
  // altitude = c0 + c1*z


// data = [

// % x, y, z, latitude, longitude, altitude

// -0.1035675483, -3.6825217494, 0.3147621147, -42.986715927141, -23.202518500433, 18.5503692444;

//  3.3902969282, -4.2776459293, 0.2420976179, -42.986732106481, -23.202481464687, 18.5366658388;

//  9.3925357944, -3.3316116109, 0.2307848582, -42.986743998294, -23.202409471054, 18.5108568903;

//  6.9046514008,  5.6453429257, 0.1540043254, -42.986662448195, -23.202397755659, 18.4129088072;

// -0.4372510081,  4.7125819018, 0.2347560602, -42.986647436735, -23.202484791761, 18.5157339071;

// -4.9539626416,  4.5340210692, 0.2758734506, -42.986632176136, -23.202536945157, 18.5958210989;

// -4.5145613620, -0.3227511905, 0.3194544840, -42.986674593279, -23.202552341540, 18.5826288968;

// -2.8263689700, -6.3435440402, 0.3130444233, -42.986730313764, -23.202558718984, 18.5856379403;

// ];

  //ros package::message type = msg:: specific msg type = NavSatFix
  sensor_msgs::msg::NavSatFix nsf; // variable type = sensor_msgs::msg::NavSatFix ; (nsf = name)

  double x = state.x[State::POS_X]; 
  double y = state.x[State::POS_Y];
  double z = state.x[State::POS_Z];

  nsf.latitude = -42.9866864619 + -3.2261415430e-06*x + 8.2188164585e-06*y;
  nsf.longitude = -23.2025004569 + 1.1237216533e-05*x + 4.3471809038e-06*y;
  nsf.altitude = 18.2897870010 + 0.9460610414*z;

  return nsf;
}

/**
   TODO (4)
   Evaluate the IMU observation function.
   This function computes the expected imu orientation given the state of the 
   robot.
   \param state_in The current state estimate
   \return         A inertial navigation unit measurement (only the orientation
                   member is used).
*/
sensor_msgs::msg::RPY meas_evaluate_imu( const State& state ){
  sensor_msgs::msg::RPY rpy;

  // TODO
  // Given the prior estimate state, determine the expected RPY measurement rpy 
  rpy.roll  = state.x[State::ROT_R];
  rpy.pitch = state.x[State::ROT_P];
  rpy.yaw   = state.x[State::ROT_Y];

  return rpy;
}

/** 
    TODO (5)
    Observation Jacobian of the GPS
    This function returns the 3x3 observation Jacobian of the GPS. Essentially,
    this is the Jacobian of your meas_evaluate_gps function.
    \param[out] Hgps The 3x3 GPS Jacobian.
    \param[in]  state The state of the robot
*/
void meas_evaluate_Hgps( double Hgps[3][3], const State& state ){
  // TODO 
  // Fill the 3x3 Jacobian matrix Hgps of the GPS observations
  Hgps[0][0] = -3.2261415430e-6;
  Hgps[0][1] =  8.2188164585e-6;
  Hgps[0][2] =  0.0;

  Hgps[1][0] =  1.1237216533e-5;
  Hgps[1][1] =  4.3471809038e-6;
  Hgps[1][2] =  0.0;

  Hgps[2][0] =  0.0;
  Hgps[2][1] =  0.0;
  Hgps[2][2] =  0.9460610414;

}

/** 
    TODO (6)
    Observation Jacobian of the IMU
    This function returns the 3x3 observation Jacobian of the IMU. Essentially,
    this is the Jacobian of your meas_evaluate_imu function.
    \param[out] Himu The 3x3 IMU Jacobian.
    \param[in]  state The state of the robot
*/
void meas_evaluate_Himu( double Himu[3][3], const State& state ){

  // TODO
  // Fill the 3x3 Jacobian matrix Himu of the IMU observations
  Himu[0][0] = 1.0;
  Himu[0][1] = 0.0;
  Himu[0][2] = 0.0;

  Himu[1][0] = 0.0;
  Himu[1][1] = 1.0;
  Himu[1][2] = 0.0;

  Himu[2][0] = 0.0;
  Himu[2][1] = 0.0;
  Himu[2][2] = 1.0;
}

/**
   TODO (7)
   Fill in the value of the measurement covariance matrix. The rows/columns of C
   are in the following order [POS_X POS_Y POS_Z ROT_R ROT_P ROT_Y ]
   \param[out] R Covariance matrix of the sensors.
   \param state_in    The current state estimate
*/
void meas_evaluate_R( double R[6][6], const State& state ){

  for( int r=0; r<6; r++ )
    for( int c=0; c<6; c++ )
      R[r][c] = 0.0;

  // TODO fill in the matrix R: stack GPS and IMU values in the diagonal of R
  // Sigmas (Need Tuning)
  const double sigma_lat     = 4.42e-8;
  const double sigma_lon     = 5.98e-8;
  const double sigma_alt     = 0.0451;
  const double sigma_roll    = 0.01;
  const double sigma_pitch   = 0.01;
  const double sigma_yaw     = 0.01;

  //Diagonal of R = sigmas^2
  // GPS 
  R[0][0] = sigma_lat   * sigma_lat;
  R[1][1] = sigma_lon   * sigma_lon;
  R[2][2] = sigma_alt   * sigma_alt;

  // IMU 
  R[3][3] = sigma_roll  * sigma_roll;
  R[4][4] = sigma_pitch * sigma_pitch;
  R[5][5] = sigma_yaw   * sigma_yaw;
}




