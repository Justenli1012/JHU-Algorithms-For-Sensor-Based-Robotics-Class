// System model adapter: connects the EKF to the student's system functions.
// Originally a BFL::AnalyticConditionalGaussianAdditiveNoise subclass
// (Wim Meeussen, 2008); ported to Eigen without BFL. The method names are
// kept from BFL so the mapping to the original code is easy to follow.

#ifndef __SYSTEM_PDF_HPP__
#define __SYSTEM_PDF_HPP__

#include "ekf_types.hpp"

class SystemPDF {

public:

  /// Predicted next state: f(x, u)            -> calls sys_evaluate_f
  Vector6d ExpectedValueGet( const Vector6d& x, const Vector3d& u ) const;

  /// System Jacobian: A = df/dx               -> calls sys_evaluate_A
  Matrix6d dfGet( const Vector6d& x, const Vector3d& u ) const;

  /// Process noise covariance: Q = W M W^T    -> calls sys_evaluate_WMWt
  Matrix6d CovarianceGet( const Vector6d& x, const Vector3d& u ) const;

};

#endif
