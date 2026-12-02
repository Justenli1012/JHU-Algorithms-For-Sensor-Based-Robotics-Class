// Measurement model adapter: connects the EKF to the student's GPS and IMU
// functions. Originally a BFL::AnalyticConditionalGaussianAdditiveNoise
// subclass (Wim Meeussen, 2008); ported to Eigen without BFL.
//
// The measurement is z = [ latitude longitude altitude roll pitch yaw ].

#ifndef __MEASUREMENT_PDF_HPP__
#define __MEASUREMENT_PDF_HPP__

#include "ekf_types.hpp"

class MeasurementPDF {

public:

  /// Expected measurement: h(x) = [ h_gps(x); h_imu(x) ]
  Vector6d ExpectedValueGet( const Vector6d& x ) const;

  /// Measurement Jacobian: H = [ H_gps 0 ; 0 H_imu ]
  Matrix6d dfGet( const Vector6d& x ) const;

  /// Measurement noise covariance R       -> calls meas_evaluate_R
  Matrix6d CovarianceGet( const Vector6d& x ) const;

};

#endif
