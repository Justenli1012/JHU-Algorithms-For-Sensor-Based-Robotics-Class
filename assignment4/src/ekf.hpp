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
/* Ported from Orocos BFL to Eigen for ROS 2 Jazzy (2026). */

#ifndef __EKF__
#define __EKF__

#include "ekf_types.hpp"
#include "system_pdf.hpp"
#include "measurement_pdf.hpp"

// msgs
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>

class EKF {

public:

  /// constructor
  EKF();

  /// destructor
  ~EKF();

  /** update the extended Kalman filter: prediction with u, then correction
   *  with z. Replaces BFL::ExtendedKalmanFilter::Update.
   * \param z measurement [ lat lon alt roll pitch yaw ]
   * \param u input [ v w dt ]
   * returns true on successfull update
   */
  bool update( const Vector6d& z, const Vector3d& u );

  /** initialize the extended Kalman filter with the prior */
  void initialize();
  bool is_initialized() const { return initialized; }

  geometry_msgs::msg::PoseWithCovarianceStamped get_posterior() const;

private:

  /// prediction step:  mu = f(mu,u),  P = A P A^T + Q
  void predict( const Vector3d& u );

  /// correction step:  K = P H^T (H P H^T + R)^-1,  mu += K (z - h(mu)),
  ///                   P = P - K H P
  void correct( const Vector6d& z );

  // models
  SystemPDF       sys_pdf_;
  MeasurementPDF  meas_pdf_;

  // belief: posterior mean and covariance (replaces BFL::Gaussian)
  Vector6d mu_;
  Matrix6d P_;

  bool initialized;

}; // class

#endif
