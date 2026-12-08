/*
 *  Player - One Hell of a Robot Server
 *  Copyright (C) 2000  Brian Gerkey   &  Kasper Stoy
 *                      gerkey@usc.edu    kaspers@robotics.usc.edu
 *
 *  This library is free software; you can redistribute it and/or
 *  modify it under the terms of the GNU Lesser General Public
 *  License as published by the Free Software Foundation; either
 *  version 2.1 of the License, or (at your option) any later version.
 *
 *  This library is distributed in the hope that it will be useful,
 *  but WITHOUT ANY WARRANTY; without even the implied warranty of
 *  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
 *  Lesser General Public License for more details.
 *
 *  You should have received a copy of the GNU Lesser General Public
 *  License along with this library; if not, write to the Free Software
 *  Foundation, Inc., 59 Temple Place, Suite 330, Boston, MA  02111-1307  USA
 *
 */

#include "nav2_amcl/motion_model/differential_motion_model.hpp"
#include "odometry_model.hpp"

#include <iostream>

namespace nav2_amcl
{

void
OdometryMotionModel::initialize(
  double alpha1, double alpha2, double alpha3, double alpha4,
  double alpha5)
{
  alpha1_ = alpha1;
  alpha2_ = alpha2;
  alpha3_ = alpha3;
  alpha4_ = alpha4;
  alpha5_ = alpha5;
}
#include "odom.cpp"

void
OdometryMotionModel::odometryUpdate( pf_t * pf,
				     const pf_vector_t &,
				     const pf_vector_t & delta)
{
  // Compute the new sample poses
  pf_sample_set_t * set;

  set = pf->sets + pf->current_set;

  for (int i = 0; i < set->sample_count; i++) {
    pf_sample_t * sample = set->samples + i;

    double state[3];
    double pos_inc[3];
    state[0] = sample->pose.v[0];
    state[1] = sample->pose.v[1];
    state[2] = sample->pose.v[2];
    pos_inc[0] = delta.v[0];
    pos_inc[1] = delta.v[1];
    pos_inc[2] = delta.v[2];

    odometry_model( state, pos_inc, alpha1_, alpha2_, alpha3_, alpha4_ );

    sample->pose.v[0] = state[0];
    sample->pose.v[1] = state[1];
    sample->pose.v[2] = state[2];
  }
}

}  // namespace nav2_amcl

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(nav2_amcl::OdometryMotionModel, nav2_amcl::MotionModel)
