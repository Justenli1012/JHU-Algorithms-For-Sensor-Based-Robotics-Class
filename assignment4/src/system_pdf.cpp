// System model adapter (see system_pdf.hpp).
// u = [ v, w, dt ] : linear velocity, angular velocity, time step.

#include "system_pdf.hpp"

Vector6d SystemPDF::ExpectedValueGet( const Vector6d& x, const Vector3d& u ) const {
  State state_out = sys_evaluate_f( toState( x ), u(0), u(1), u(2) );
  return fromState( state_out );
}

Matrix6d SystemPDF::dfGet( const Vector6d& x, const Vector3d& u ) const {
  double A[6][6];
  sys_evaluate_A( A, toState( x ), u(0), u(1), u(2) );

  Matrix6d df;
  for( int r=0; r<6; r++ )
    for( int c=0; c<6; c++ )
      df(r,c) = A[r][c];
  return df;
}

Matrix6d SystemPDF::CovarianceGet( const Vector6d& x, const Vector3d& u ) const {
  double Q[6][6];
  sys_evaluate_WMWt( Q, toState( x ), u(0), u(1), u(2) );

  Matrix6d sysQ;
  for( int r=0; r<6; r++ )
    for( int c=0; c<6; c++ )
      sysQ(r,c) = Q[r][c];
  return sysQ;
}
