// Eigen types shared by the EKF code (replaces BFL's MatrixWrapper types).
//
// BFL used ColumnVector / Matrix / SymmetricMatrix, which are 1-indexed:
// v(1) was the first element. Eigen is 0-indexed: v(0) is the first element.

#ifndef __EKF_TYPES_HPP__
#define __EKF_TYPES_HPP__

#include <Eigen/Dense>
#include "ekf_models.hpp"

using Vector6d = Eigen::Matrix<double, 6, 1>;   // state s, measurement z
using Matrix6d = Eigen::Matrix<double, 6, 6>;   // P, A, Q, H, R
using Vector3d = Eigen::Vector3d;               // input u = [v, w, dt]

// The student functions use the plain State struct (double x[6]).
// These two helpers convert between State and Eigen.
inline State toState( const Vector6d& v ){
  State s;
  for( int i=0; i<6; i++ ){ s.x[i] = v(i); }
  return s;
}

inline Vector6d fromState( const State& s ){
  Vector6d v;
  for( int i=0; i<6; i++ ){ v(i) = s.x[i]; }
  return v;
}

#endif
