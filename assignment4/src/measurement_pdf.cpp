// Measurement model adapter (see measurement_pdf.hpp).

#include "measurement_pdf.hpp"

Vector6d MeasurementPDF::ExpectedValueGet( const Vector6d& x ) const {
  State s = toState( x );
  sensor_msgs::msg::NavSatFix nsf = meas_evaluate_gps( s );
  sensor_msgs::msg::RPY rpy = meas_evaluate_imu( s );

  Vector6d z;
  z(0) = nsf.latitude;
  z(1) = nsf.longitude;
  z(2) = nsf.altitude;
  z(3) = rpy.roll;
  z(4) = rpy.pitch;
  z(5) = rpy.yaw;
  return z;
}

Matrix6d MeasurementPDF::dfGet( const Vector6d& x ) const {
  State s = toState( x );
  double Hgps[3][3], Himu[3][3];
  meas_evaluate_Hgps( Hgps, s );
  meas_evaluate_Himu( Himu, s );

  // Block diagonal: GPS depends on (x,y,z), IMU on (r,p,y).
  // Off-diagonal blocks are zero, as in the original BFL version.
  Matrix6d H = Matrix6d::Zero();
  for( int r=0; r<3; r++ )
    for( int c=0; c<3; c++ ){
      H(r,   c  ) = Hgps[r][c];
      H(r+3, c+3) = Himu[r][c];
    }
  return H;
}

Matrix6d MeasurementPDF::CovarianceGet( const Vector6d& x ) const {
  double R[6][6];
  meas_evaluate_R( R, toState( x ) );

  Matrix6d measR;
  for( int r=0; r<6; r++ )
    for( int c=0; c<6; c++ )
      measR(r,c) = R[r][c];
  return measR;
}
