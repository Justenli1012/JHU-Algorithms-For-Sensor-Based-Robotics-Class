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

#include <math.h>
#include <assert.h>

#include "nav2_amcl/sensors/laser/laser.hpp"
#include <vector>
#include <iostream>

typedef double State[3];
typedef double Pose[3];

struct Beam{
  double range;
  double bearing;
};

typedef std::vector<Beam> Scan;
typedef map_t Map;
  
namespace nav2_amcl
{

BeamModel::BeamModel(
  double z_hit, double z_short, double z_max, double z_rand, double sigma_hit,
  double lambda_short, double chi_outlier, size_t max_beams, map_t * map)
: Laser(max_beams, map)
{
  z_hit_ = z_hit;
  z_rand_ = z_rand;
  sigma_hit_ = sigma_hit;
  z_short_ = z_short;
  z_max_ = z_max;
  lambda_short_ = lambda_short;
  chi_outlier_ = chi_outlier;
}

#include "beam.cpp"
  
// Determine the probability for the given pose
double
BeamModel::sensorFunction(LaserData * data, pf_sample_set_t * set)
{
  BeamModel * self;
  double total_weight;
  pf_sample_t * sample;
  pf_vector_t pose;

  self = reinterpret_cast<BeamModel *>(data->laser);

  Scan scan(data->range_count);
  for( size_t i=0; i<scan.size(); i++ ){
    scan[i].range = data->ranges[i][0];
    scan[i].bearing = data->ranges[i][1];
  }

  total_weight = 0.0;

  // Compute the sample weights
  for (int j = 0; j < set->sample_count; j++) {
    sample = set->samples + j;

    double w = beam_model( self->map_,
                           scan,
                           sample->pose.v,
                           self->laser_pose_.v,
                           self->sigma_hit_,
                           self->lambda_short_,
                           data->range_max,
                           self->z_hit_,
                           self->z_short_,
                           self->z_max_,
                           self->z_rand_ );
    sample->weight *= w;
    total_weight += sample->weight;
  }

  return total_weight;
}

bool
BeamModel::sensorUpdate(pf_t * pf, LaserData * data)
{
  if (max_beams_ < 2) {
    return false;
  }
  pf_update_sensor(pf, (pf_sensor_model_fn_t) sensorFunction, data);

  return true;
}

}  // namespace nav2_amcl
