/*********************************************************************
* Software License Agreement (BSD License)
* 
*  Copyright (c) 2008, Willow Garage, Inc.
*  All rights reserved.
* 
*  Redistribution and use in source and binary forms, with or without
*  modification, are permitted provided that the following conditions
*  are met:
* 
*   * Redistributions of source code must retain the above copyright
*     notice, this list of conditions and the following disclaimer.
*   * Redistributions in binary form must reproduce the above
*     copyright notice, this list of conditions and the following
*     disclaimer in the documentation and/or other materials provided
*     with the distribution.
*   * Neither the name of the Willow Garage nor the names of its
*     contributors may be used to endorse or promote products derived
*     from this software without specific prior written permission.
* 
*  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
*  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
*  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
*  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
*  COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
*  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
*  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
*  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
*  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
*  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
*  ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
*  POSSIBILITY OF SUCH DAMAGE.
*********************************************************************/

/* Author: Wim Meeussen */
/* Ported by Shilpitha Thokala from Orocos BFL to Eigen for ROS 2 Jazzy (2026). */

#include "ekf.hpp"
#include "utilities.h"

#include <cmath>

EKF::EKF():
  initialized( false ){
  mu_.setZero();
  P_.setIdentity();
}
EKF::~EKF(){}

// initialize prior density of filter
void EKF::initialize(){

  // prior mean: robot at the origin, 0.23m above ground
  mu_.setZero();
  mu_(2) = 0.23;                          // z (was prior_Mu(3) in 1-indexed BFL)
  // prior covariance: 3m std on position, 1rad std on orientation
  P_.setZero();
  P_(0,0) = std::pow( 3, 2 );
  P_(1,1) = std::pow( 3, 2 );
  P_(2,2) = std::pow( 3, 2 );
  P_(3,3) = std::pow( 1, 2 );
  P_(4,4) = std::pow( 1, 2 );
  P_(5,5) = std::pow( 1, 2 );

  initialized = true;

}

// return the posterior estimate
geometry_msgs::msg::PoseWithCovarianceStamped EKF::get_posterior() const {

  geometry_msgs::msg::PoseWithCovarianceStamped Rt;
  Rt.header.frame_id = "map";
  Rt.pose.pose.position.x = mu_(0);
  Rt.pose.pose.position.y = mu_(1);
  Rt.pose.pose.position.z = mu_(2);

  tf2::Matrix3x3 R = rpy2rotm( mu_(3), mu_(4), mu_(5) );
  tf2::Quaternion q;
  R.getRotation(q);

  Rt.pose.pose.orientation.x = q.getX();
  Rt.pose.pose.orientation.y = q.getY();
  Rt.pose.pose.orientation.z = q.getZ();
  Rt.pose.pose.orientation.w = q.getW();

  for(unsigned int i=0; i<6; i++)
    for(unsigned int j=0; j<6; j++)
      Rt.pose.covariance[6*i+j] = P_(i,j);

  return Rt;

}

// prediction (same order as BFL::ExtendedKalmanFilter::SysUpdate:
// A and Q are evaluated at the previous mean, before it is replaced)
void EKF::predict( const Vector3d& u ){

  Matrix6d A = sys_pdf_.dfGet( mu_, u );
  Matrix6d Q = sys_pdf_.CovarianceGet( mu_, u );

  mu_ = sys_pdf_.ExpectedValueGet( mu_, u );
  P_  = A * P_ * A.transpose() + Q;
  P_  = 0.5 * ( P_ + P_.transpose() );    // keep P symmetric

}

// correction (same as BFL::ExtendedKalmanFilter::MeasUpdate)
void EKF::correct( const Vector6d& z ){

  Vector6d h = meas_pdf_.ExpectedValueGet( mu_ );   // expected measurement
  Matrix6d H = meas_pdf_.dfGet( mu_ );              // measurement Jacobian
  Matrix6d R = meas_pdf_.CovarianceGet( mu_ );      // measurement noise

  Vector6d y = z - h;                               // innovation
  Matrix6d S = H * P_ * H.transpose() + R;          // innovation covariance
  Matrix6d K = P_ * H.transpose() * S.inverse();    // Kalman gain

  mu_ = mu_ + K * y;
  P_  = P_ - K * H * P_;
  P_  = 0.5 * ( P_ + P_.transpose() );              // keep P symmetric

}

// update filter
bool EKF::update( const Vector6d& z, const Vector3d& u ){

  predict( u );
  correct( z );

  return true;
}
