#include "assignment3_context.hpp"
#include <moveit/planning_scene/planning_scene.h>
#include <limits>
#include <cmath>
#include <random>
#include <algorithm>

ASBRContext::ASBRContext( const moveit::core::RobotModelConstPtr& robotmodel,
			  const std::string& name, 
			  const std::string& group ):
  planning_interface::PlanningContext( name, group ),
  robotmodel( robotmodel ){}

ASBRContext::~ASBRContext(){}

bool ASBRContext::state_collides( const vertex& q ) const {

  // create a robot state
  moveit::core::RobotState robotstate( robotmodel );
  robotstate.setJointGroupPositions( "ur5e", q );

  std::vector<double> qr(5, 0.8);
  robotstate.setJointGroupPositions( "robotiq", qr );
  
  if( getPlanningScene()->isStateColliding( robotstate, "manipulator", false ) )
    { return true; }
  else
    { return false; }
  
}

ASBRContext::vertex ASBRContext::interpolate( const ASBRContext::vertex& qA, 
					      const ASBRContext::vertex& qB, 
					      double t ){

  ASBRContext::vertex qt( qA.size(), 0.0 );
  for( std::size_t i=0; i<qt.size(); i++ )
    { qt[i] = ( 1.0 - t )*qA[i] + t*qB[i]; }
  return qt;

}

// TODO - (2) Done
ASBRContext::index ASBRContext::select_config_from_tree( const std::vector<ASBRContext::weight>& w )
{
  //returns index value
  // const std::vector<ASBRContext::weight>& w ) ==
  // const - a constant value - cant'be changed 
  // vector of type <from ASBRContext class, type 'weight'>, & w = pass by reference (Changes original instead of making a copy), 
  // name of variable used as w inside this function.
  //Function Goal: Sample a configuration according to a probability density function provided by the configuration weights 

  ASBRContext::index i; //variable i of type index, from ASBRContext class
  double total_w = 0.0;
  for (i = 0; i < w.size(); i++)
  {
    total_w += w[i]; //sum total weights
  }

  //Generate Random number from 0 to total_w
  std::random_device rd; //create random_gen object
  std::mt19937 gen(rd()); //creates random number generator
  std::uniform_real_distribution<double> dist(0.0, total_w); //generate uniform distribution of values (0 to total_w)
  double num_random = dist(gen); //picks a random number from the uniform distribution - uses the random-num-generator to produce a value in the distribution

  double cumulative = 0.0;
  //Finds where the num_random lies in the weights regions
  for (std::size_t i = 0; i < w.size(); i++)
  {
    cumulative += w[i];
    if (num_random <= cumulative) //creates proper regions by summing by the values in w from 0 to total
    {
      return i;
    }
  }
  // fallback
  return w.size() - 1;  
}


// TODO - (3) Done
ASBRContext::vertex ASBRContext::sample_nearby( const ASBRContext::vertex& q )
{
  ASBRContext::vertex q_rand(q.size(), 0.0); //initialize q_rand to same size as q, with all elements being 0.0

  std::random_device rd; //create random_gen object
  std::mt19937 gen(rd()); //creates random number generator

  double step = 0.5; //TUNABLE PARAMETER ; how far to step out to explore, too small - tree grow slowly, too big - likely to jump to collision
  std::uniform_real_distribution<double> dist(-step, step); //generate uniform distribution of values (-step to step)
  
  for (std::size_t i = 0; i < q.size(); i++)
  {
    double small_random_offset = dist(gen); //picks a random number from the uniform distribution 
    q_rand[i] = q[i] + small_random_offset;

  }

  return q_rand;
}

// TODO - (1) Done 
ASBRContext::index ASBRContext::find_nearest_configuration( const std::vector<ASBRContext::vertex>& V, const ASBRContext::vertex& q )
{
  //find nearest_configuration_in_other_Tree
  int imin = 0;
  double min_dist = std::numeric_limits<double>::max();
  // TODO
  //Search an EST tree and return the nearest sample to the one given (1pt).
  // V is a list of arrays, where each array are 6 joint positions representing 1 configuration.
  // q is an array of 6 joint positions representing 1 configuration, that is the target config.
  //Goal: See which config in V is closest to q, return the index of that config in V
  //Use Euclidean distance formula

  for (std::size_t i= 0; i < V.size(); i++)
  {
    double sum = 0.0;
    for (std::size_t j = 0; j < V[i].size(); j++)
    {
      sum = sum + (V[i][j] - q[j])*(V[i][j] - q[j]); //difference in radians
    }
    double d = sqrt(sum);
    if (d < min_dist)
    {
      min_dist = d;
      imin = i;
    }    
  }

  return imin;
}

// TODO - (4) Done
bool ASBRContext::is_local_path_collision_free( const ASBRContext::vertex& q, const ASBRContext::vertex& q_rand )
{
  //Determine if a straight line path is collision-free between two configurations
  double dt = 0.05; //interpolation step (t is value from 0 to 1.0) ; TUNABLE PARAMETER

  for (double t=0.0; t <= 1.0; t += dt)
  {
    vertex qt = interpolate(q, q_rand, t);
    if (state_collides(qt))
    {
      return false;
    }
  }
  
  return true;
}


// TODO (5) Done
ASBRContext::path ASBRContext::search_path( 
              const std::vector<vertex>& V,
					    const std::vector<index> parent,
					    const index& idx_init,
					    const index& idx_goal )
{
  //// V is a vector of vertex's where each vertex is a config (set of q1,q2,qN)
  // parent = vector of configurations = The path is a set of multiple configurations 

  //GOAL: Search the trees to find and return the path between the root and the goal
  // start at goal
  // walk backward through parent[] 
  // store each configuration
  // once you reach start
  // reverse the stored path

  ASBRContext::path P;
  ASBRContext::index current = idx_goal;

  while (current != idx_init)
  {
    P.push_back(V[current]);
    current = parent[current];
  }
  P.push_back(V[idx_init]);
  std::reverse(P.begin(), P.end());
  return P;
}

//SELF ADDED FUNCTION
std::vector<ASBRContext::weight> create_weights(const std::vector<ASBRContext::index>& parent)
{
  //parent is a vector of index values where, each position is the nth node, and the value = parent of that nth-node 
  std::vector<ASBRContext::weight> w(parent.size(), 0.0); //w is a vector with size=parent.size(), initialize every element to 0.0
  std::vector<int> degree(parent.size(), 0); //initialize every element to int=0

  //count degree of each node - every non-root node has one edge
  for (int i = 1; i < parent.size(); i++) //start at second node
  {
    //For each node, you count number of edges
    degree[i] += 1; //add one to the parent node for the edge that is connected from current_node to its parent_node
    ASBRContext::index parent_node = parent[i]; //value = nth-node's parent
    degree[parent_node] += 1; //add one for the edge connected to each child
  }
  
  //use degrees to calculate weights
  for (int i = 0; i < parent.size(); i++)
  {
    w[i] = 1.0 / (1.0 + degree[i]);
  }
  //return vector of all weights
  return w;

}


// TODO - (6) DONE
ASBRContext::path ASBRContext::est( 
            const ASBRContext::vertex& q_init,
				    const ASBRContext::vertex& q_goal )
{
  // TODO implement EST algorithm and return the path (an ordered sequence of configurations).
  //Main EST algorithm that adds vertices/edges to two trees and searches for a path when possible 
  // build trees
  // select_config_from_tree
  // sample nearby 
  // is_local_path_collision_free
  // add + parent 
  // find_nearest_configuration
  // is_local_path_collision_free
  // search_path
  // combine trees


  ASBRContext::path P;
  
  //create 2 trees for q_init and q_goal
  std::vector<vertex> V1; //V1 = tree of nodes/vertex = config = set of q1,q2,qN
  std::vector<index> parent1;
  V1.push_back(q_init);
  parent1.push_back(0);

  std::vector<vertex> V2; 
  std::vector<index> parent2;
  V2.push_back(q_goal);
  parent2.push_back(0);

  int max_iterations = 20000; //TUNABLE PARAMETER
  for (int iter = 0; iter < max_iterations; iter++) //Repeats steps to solve
  {
    //create weights for tree1
    std::vector<weight> w1 = create_weights(parent1);
    index idx_selected = select_config_from_tree(w1); //choose node to expand
    vertex q_selected = V1[idx_selected]; 

    vertex q_rand = sample_nearby(q_selected); //sample nearby of q_selected
    
    if (is_local_path_collision_free(q_selected, q_rand)) //only add node if path is collision-free
    {
      V1.push_back(q_rand);
      parent1.push_back(idx_selected);
      
      index idx_new = V1.size()-1; //index of new node added to V1
      index idx_near = find_nearest_configuration(V2, q_rand); //finds closest node in other tree
      
      //After Both trees are built, try connecting them
      if (is_local_path_collision_free(q_rand, V2[idx_near]))
      {
        //find both paths
        path P1 = search_path(V1, parent1, 0, idx_new);
        path P2 = search_path(V2, parent2, 0, idx_near);

        if (V1[0] == q_init) //checks if V1 is P1, because it gets flipped around
        {
          std::reverse(P2.begin(), P2.end()); // P2 is q_goal --> connection, reverse it so it goes connection --> q_goal
          
          //Combine both paths. P = P1 + P2
          P = P1;
          for (std::size_t i = 0; i < P2.size(); i++)
          {
            P.push_back(P2[i]);
          }
        }
        else //P1 and P2 are flipped. P2 = P_start --> connection, P1 = P_goal --> connection
        {
          std::reverse(P1.begin(), P1.end()); // flip P1, want P1 = connecction --> goal  

          //Combine both paths. P = P1 + P2
          P = P2;
          for (std::size_t i = 0; i < P1.size(); i++)
          {
            P.push_back(P1[i]);
          }
        }
        return P;
      }
    }
    //always alternate trees, if one tree sample fails, try other tree next
    //swap trees so next iteration grows the other tree
    std::swap(V1, V2);
    std::swap(parent1, parent2);
  }
  return P;    
}

void ASBRContext::solve( planning_interface::MotionPlanResponse &res ){

  // This is mainly for convenience.
  std::vector<double> qstart, qfinal;

  for( size_t i=0; i<6; i++ ){
    qfinal.push_back(request_.goal_constraints[0].joint_constraints[i].position);
    qstart.push_back(request_.start_state.joint_state.position[i]);
  }
  
  // start the timer
  rclcpp::Clock clock;
  rclcpp::Time t1 = clock.now();
  path P = est( qstart, qfinal );
  // end the timer
  rclcpp::Time t2 = clock.now();

  std::cout << "Your path has length " << P.size() << std::endl;

  // The rest is to fill in the animation.
  moveit::core::RobotState robotstate( robotmodel );
  robotstate.setJointGroupPositions( "ur5e", qstart );

  std::vector<double> qr(5, 0.8);
  robotstate.setJointGroupPositions( "robotiq", qr );

  res.trajectory = std::make_shared<robot_trajectory::RobotTrajectory>(robotmodel, "ur5e");
  for( std::size_t i=1; i<P.size(); i++ ){
    for( double t=0.0; t<=1.0; t+=0.01 ){
      vertex q = interpolate( P[i-1], P[i], t );
      robotstate.setJointGroupPositions( "ur5e", q );
      res.trajectory->addSuffixWayPoint( robotstate, 0.1 );
    }
  }

  //
  rclcpp::Duration planning_time = t2-t1;
  res.planning_time = planning_time.seconds();
  res.error_code.val = moveit_msgs::msg::MoveItErrorCodes::SUCCESS;
  
}

void ASBRContext::solve( planning_interface::MotionPlanDetailedResponse& )
{}

void ASBRContext::clear(){}

bool ASBRContext::terminate(){return true;}
