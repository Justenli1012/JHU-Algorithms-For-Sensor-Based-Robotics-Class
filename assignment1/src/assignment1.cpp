/**
   EN.601.463/663
   Assignment #1 

   Cartesian trajectory generation
   
 */
#include "assignment1.hpp"
#include <math.h>

// Compute the forward kinematics (position and orientation)
// input: the joints angles
// output: the 4x4 homogeneous transformation
void ForwardKinematics( double q1, double q2, double q3, double q4, double q5, double q6, double E[4][4] ){

  for(int r=0; r<4; r++)
    for(int c=0; c<4; c++)
      E[r][c] = 0.0;

  // TODO
  // Fill the values of the forward kinematics (homogeneous matrix E)
  // Needed to account for the offset angle when rotating from one frame to the next

  //Rotation and Translation Matrix for each q1 - q6
  double q[6] = {q1, q2, q3, q4, q5, q6};

  //Rotation Offsets
  double R_offset[6][3][3] =
  {
    // Joint 1
    {
      {-1,  0,  0},
      { 0, -1,  0},
      { 0,  0,  1}
    },

    // Joint 2
    {
      {1,  0,  0},
      {0,  0,  1},
      {0, -1,  0}
    },

    // Joint 3
    {
      {1, 0, 0},
      {0, 1, 0},
      {0, 0, 1}
    },

    // Joint 4
    {
      {1, 0, 0},
      {0, 1, 0},
      {0, 0, 1}
    },

    // Joint 5
    {
      {1, 0,  0},
      {0, 0, -1},
      {0, 1,  0}
    },

    // Joint 6
    {
      {1,  0, 0},
      {0,  0, 1},
      {0, -1, 0}
    }
  };

  //Translation Vectors
  double t[6][3] =
  {
    { 0.000,  0.000, 0.163},
    { 0.000,  0.000, 0.000},
    {-0.425,  0.000, 0.000},
    {-0.392,  0.000, 0.133},
    { 0.000, -0.100, 0.000},
    { 0.000,  0.100, 0.000}
  };

  //gripper offset to wrist3
  double E_gripper_wrist3[4][4] =
  {
    { 1, 0, 0, 0 },
    { 0, 1, 0, 0 },
    { 0, 0, 1, 0.175},
    { 0, 0, 0, 1 }
  };

  //E_total = T1 * T2 * T3 * T4 * T5 * T6 * E_gripper_wrist3
  // 1) Compute the Transformation Matrix for each joint T1 - T6
  // Build T_i = [ R  t ]
  //             [ 0  1 ]
  // R1 = Rz(q_1) * R_offset_1
  // R2 = R_offset_2 * Rz(q_2)
  // R3 = Rz(q3)
  // R4 = Rz(q4)
  // R5 = R_offset_5 * Rz(q5)
  // R6 = R_offset_6 * Rz(q6)

  //Copy R into Topleft of T_i (3x3) out of 4x4
  //Copy t into TopRight of T_i (3x1) out of 4x4

  //Now Have: E_total = T1 * T2 * T3 * T4 * T5 * T6
  //Now Do:   E_total = E * E_gripper_wrist3 (for gripper offset)

  // E_total = [R  t]
  //           [0  1]

  //angle combination
  double A = q2 + q3 + q4;

  // Trig
  //For q1,q2,q5,q6
  double c1 = cos(q1), s1 = sin(q1);
  double c2 = cos(q2), s2 = sin(q2);
  double c5 = cos(q5), s5 = sin(q5);
  double c6 = cos(q6), s6 = sin(q6);

  //For q2 + q3, and A
  double c23 = cos(q2 + q3);
  double s23 = sin(q2 + q3);
  double cA = cos(A);
  double sA = sin(A);

  //R Matrix to be put top left
  //First Row
  E[0][0] = -(s1*s5 + c1*c5*cA)*c6 + (c1*sA*s6);
  E[0][1] =  (s1*s5 + c1*c5*cA)*s6 + (c1*sA*c6);
  E[0][2] = -(s1*c5) + (c1*s5*cA);

  //Second Row
  E[1][0] = (-s1*c5*cA + c1*s5)*c6 + (s1*sA*s6);
  E[1][1] = (s1*c5*cA - c1*s5)*s6 + (s1*sA*c6);
  E[1][2] = (s1*s5*cA) + (c1*c5);

  //Third Row
  E[2][0] = (cA*s6) + (sA*c5*c6);
  E[2][1] = (cA*c6) - (sA*c5*s6);
  E[2][2] = -(sA*s5);

  //t Matrix for Translation to be on rightside of E
  E[0][3] =  (0.425*c1*c2) + (0.392*c1*c23) - (0.100*c1*sA) - (0.133*s1) + (0.275*c1*s5*cA) - (0.275*s1*c5);

  E[1][3] =  (0.425*s1*c2) + (0.392*s1*c23) - (0.100*s1*sA) + (0.133*c1) + (0.275*s1*s5*cA) + (0.275*c1*c5);

  E[2][3] =  0.163 - (0.425*s2) - (0.392*s23) - (0.100*cA) - (0.275*s5*sA);

  //Bottom Row
  E[3][0] = 0.0;
  E[3][1] = 0.0;
  E[3][2] = 0.0;
  E[3][3] = 1.0;
}

// Compute the inverse of the forward kinematics (position and orientation)
// input: the joints angles
// output: the 4x4 homogeneous transformation (E_inverse)
void ForwardKinematicsInverse( double q1, double q2, double q3, double q4, double q5, double q6, double E[4][4] ){

  for(int r=0; r<4; r++)
    for(int c=0; c<4; c++)
      E[r][c] = 0.0;
  // TODO
  // Fill the values of the inverse of the forward kinematics (homogeneous matrix E)

  ForwardKinematics(q1, q2, q3, q4, q5, q6, E); //Finds E_total
  // E = [R_inv, t_inv;
  //          0,     1];

  double R[3][3] =
  {
    {E[0][0], E[0][1], E[0][2]},
    {E[1][0], E[1][1], E[1][2]},
    {E[2][0], E[2][1], E[2][2]}
  };

  double t[3][1] =
  {
    {E[0][3]},
    {E[1][3]},
    {E[2][3]}
  };

  //For Rotation matrix, R_Transpose = R_inverse
  double R_inv[3][3] = {
    {R[0][0], R[1][0], R[2][0]},
    {R[0][1], R[1][1], R[2][1]},
    {R[0][2], R[1][2], R[2][2]}
  };

  // t_inv = -R_inv * t
  // For top row term: -(r11 * t1) + (r12 * t2) + (r13 * t3)
  double t_inv[3][1] =
  {
    {-(R_inv[0][0]*t[0][0] + R_inv[0][1]*t[1][0] + R_inv[0][2]*t[2][0])},
    {-(R_inv[1][0]*t[0][0] + R_inv[1][1]*t[1][0] + R_inv[1][2]*t[2][0])},
    {-(R_inv[2][0]*t[0][0] + R_inv[2][1]*t[1][0] + R_inv[2][2]*t[2][0])}
  };

  //Construct E_inverse
  //Fill in R_inv
  //First Row
  E[0][0] = R_inv[0][0];
  E[0][1] = R_inv[0][1];
  E[0][2] = R_inv[0][2];

  //Second Row
  E[1][0] = R_inv[1][0];
  E[1][1] = R_inv[1][1];
  E[1][2] = R_inv[1][2];

  //Third Row
  E[2][0] = R_inv[2][0];
  E[2][1] = R_inv[2][1];
  E[2][2] = R_inv[2][2];

  //Fill in t_inv on the right side column
  E[0][3] = t_inv[0][0];
  E[1][3] = t_inv[1][0];
  E[2][3] = t_inv[2][0];

  //Fill in bottom row
  E[3][0] = 0.0;
  E[3][1] = 0.0;
  E[3][2] = 0.0;
  E[3][3] = 1.0;

}

// Compute the Adjoint transformation inverse matrix
// input E: the rotation/translation between the base and the hand frame
//          (as computed by the forward kinematics)
// output Ad: the 6x6 adjoint transformation inverse matrix
void AdjointTransformationInverse( double E[4][4], double Ad[6][6] ){

  for(int r=0; r<6; r++)
    for(int c=0; c<6; c++)
      Ad[r][c] = 0.0;
  // TODO
  // Compute the Adjoint Transformation Inverse A^-1

  // E = [R, t;
  //      0, 1];

  double R[3][3] =
  {
    {E[0][0], E[0][1], E[0][2]},
    {E[1][0], E[1][1], E[1][2]},
    {E[2][0], E[2][1], E[2][2]}
  };

  double t[3][1] =
  {   {E[0][3]},
      {E[1][3]},
      {E[2][3]}
  };

  //For Rotation matrix, R_Transpose = R_inverse
  double R_T[3][3] =
  {
    {R[0][0], R[1][0], R[2][0]},
    {R[0][1], R[1][1], R[2][1]},
    {R[0][2], R[1][2], R[2][2]}
  };

  // t_inv = -R_inv * t
  // For top row term: -(r11 * t1) + (r12 * t2) + (r13 * t3)
  double t_skew[3][3] =
  {
    {0, -t[2][0],  t[1][0]},
    { t[2][0], 0, -t[0][0]},
    {-t[1][0], t[0][0], 0}
  };

  //B = -R.T * t_skew
  double B[3][3] =
{
  { //First Row: X1 X2 X3
    -(R_T[0][0]*t_skew[0][0] + R_T[0][1]*t_skew[1][0] + R_T[0][2]*t_skew[2][0]),

    -(R_T[0][0]*t_skew[0][1] + R_T[0][1]*t_skew[1][1] + R_T[0][2]*t_skew[2][1]),

    -(R_T[0][0]*t_skew[0][2] + R_T[0][1]*t_skew[1][2] + R_T[0][2]*t_skew[2][2])
  },

  { //Second Row: Y1 Y2 Y3
    -(R_T[1][0]*t_skew[0][0] + R_T[1][1]*t_skew[1][0] + R_T[1][2]*t_skew[2][0]),

    -(R_T[1][0]*t_skew[0][1] + R_T[1][1]*t_skew[1][1] + R_T[1][2]*t_skew[2][1]),

    -(R_T[1][0]*t_skew[0][2] + R_T[1][1]*t_skew[1][2] + R_T[1][2]*t_skew[2][2])
  },

  { //Third Row: Z1 Z2 Z3
    -(R_T[2][0]*t_skew[0][0] + R_T[2][1]*t_skew[1][0] + R_T[2][2]*t_skew[2][0]),

    -(R_T[2][0]*t_skew[0][1] + R_T[2][1]*t_skew[1][1] + R_T[2][2]*t_skew[2][1]),

    -(R_T[2][0]*t_skew[0][2] + R_T[2][1]*t_skew[1][2] + R_T[2][2]*t_skew[2][2])
  }
};

  //Ad is inverse Adjoint matrix (6x6)
  //Ad = [R.T, B = -R.T * t_skew;
  //        0,      R.T     ]
  //Where each term is a 3x3 matrix

  //Fill in R.T
  //First Row
  Ad[0][0] = R_T[0][0];
  Ad[0][1] = R_T[0][1];
  Ad[0][2] = R_T[0][2];

  //Second Row
  Ad[1][0] = R_T[1][0];
  Ad[1][1] = R_T[1][1];
  Ad[1][2] = R_T[1][2];

  //Third Row
  Ad[2][0] = R_T[2][0];
  Ad[2][1] = R_T[2][1];
  Ad[2][2] = R_T[2][2];

  //Fill in B = -R.T * t_skew
  //First Row
  Ad[0][3] = B[0][0];
  Ad[0][4] = B[0][1];
  Ad[0][5] = B[0][2];

  //Second Row
  Ad[1][3] = B[1][0];
  Ad[1][4] = B[1][1];
  Ad[1][5] = B[1][2];

  //Third Row
  Ad[2][3] = B[2][0];
  Ad[2][4] = B[2][1];
  Ad[2][5] = B[2][2];

  //Fill in R.T (bottom right 3x3)
  //First Row
  Ad[3][3] = R_T[0][0];
  Ad[3][4] = R_T[0][1];
  Ad[3][5] = R_T[0][2];

  //Second Row
  Ad[4][3] = R_T[1][0];
  Ad[4][4] = R_T[1][1];
  Ad[4][5] = R_T[1][2];

  //Third Row
  Ad[5][3] = R_T[2][0];
  Ad[5][4] = R_T[2][1];
  Ad[5][5] = R_T[2][2];

  //Bottom Left 3x3 is all zeros already

}

// Compute and return the Jacobian of the robot given the current joint positions
// input: the joints angles
// output: the 6x6 Jacobian
void Jacobian( double q1, double q2, double q3, double q4, double q5, double q6, double J[6][6] ){

  for(int r=0; r<6; r++)
    for(int c=0; c<6; c++)
      J[r][c] = 0.0;
  // TODO
  // Fill the values of the Jacobian matrix J

  // //   V   =   J   * q_dot
  // // (6x1) = (6x6) * (6x1)

  // // J = i:N --> (dE/dq_i * E_inv)

  // double E[4][4];
  // double E_inv[4][4];
  // ForwardKinematics(q1, q2, q3, q4, q5, q6, E); //Finds E
  // ForwardKinematicsInverse(q1, q2, q3, q4, q5, q6, E_inv); //Finds E_inv

  // //J = [J1 J2 J3 J4 J5 J6]
  // //J1 = [vx vy vz wx wy wz]^T

  // //take dE/dq_i for each joint index = 1 to 6, then multiply by E_inv to get the Jacobian columns.
  // //J_1 = dE/dq_1 * E_inv
  // //J_2 = dE/dq_2 * E_inv
  // //...
  // //J_6 = dE/dq_6 * E_inv

  // //After computing for J in terms of q's, we get the final J matrix:
  // //angle combinations
  //   double c1 = cos(q1), s1 = sin(q1);

  //   //J1
  //   J[0][0] = 0.0;
  //   J[1][0] = 0.0;
  //   J[2][0] = 0.0;
  //   J[3][0] = 0.0;
  //   J[4][0] = 0.0;
  //   J[5][0] = 1.0;

  //   //J2
  //   J[0][1] = -0.163*c1;
  //   J[1][1] = -0.163*s1;
  //   J[2][1] = 0.0;
  //   J[3][1] = -s1;
  //   J[4][1] = c1;
  //   J[5][1] = 0.0;

  //   //J3
  //   J[0][2] = (0.425*sin(q2) - 0.163)*c1;
  //   J[1][2] = (0.425*sin(q2) - 0.163)*s1;
  //   J[2][2] = 0.425*cos(q2);
  //   J[3][2] = -s1;
  //   J[4][2] = c1;
  //   J[5][2] = 0.0;

  //   //J4
  //   double coeff4 = 0.425*sin(q2) + 0.392*sin(q2+q3) - 0.163;
  //   J[0][3] = coeff4*c1;
  //   J[1][3] = coeff4*s1;
  //   J[2][3] = 0.425*cos(q2) + 0.392*cos(q2+q3);
  //   J[3][3] = -s1;
  //   J[4][3] = c1;
  //   J[5][3] = 0.0;

  //   //J5
  //   double coeff5 = 0.425*sin(q2) + 0.392*sin(q2+q3) - 0.100*cos(q2+q3+q4) - 0.163;
  //   J[0][4] = coeff5*c1;
  //   J[1][4] = coeff5*s1;
  //   J[2][4] = 0.425*cos(q2) + 0.392*cos(q2+q3) + 0.100*sin(q2+q3+q4);
  //   J[3][4] = -c1*sin(q2+q3+q4);
  //   J[4][4] = -s1*sin(q2+q3+q4);
  //   J[5][4] = -cos(q2+q3+q4);

  //   //J6 = [vx , vy, vz, wx, wy, wz]^T
  //   double A = q2 + q3 + q4;

  //   //v = -w x r
  //   double wx6 = (-s1*cos(q5)) + (c1*sin(q5)*cos(A));
  //   double wy6 = (c1*cos(q5)) + (s1*sin(q5)*cos(A));
  //   double wz6 = -sin(q5)*sin(A);

  //   double rx6 = (0.425*c1*cos(q2)) + (0.392*c1*cos(q2+q3)) - (0.100*c1*sin(A))- (0.133*s1);
  //   double ry6 = (0.425*s1*cos(q2)) + (0.392*s1*cos(q2+q3)) - (0.100*s1*sin(A)) + (0.133*c1);
  //   double rz6 = (0.163) - (0.425*sin(q2)) - (0.392*sin(q2+q3)) - (0.100*cos(A));

  //   //v = -w x r
  //   double vx_6 = wz6*ry6 - wy6*rz6;
  //   double vy_6 = wx6*rz6 - wz6*rx6;
  //   double vz_6 = wy6*rx6 - wx6*ry6;

  //   J[0][5] = vx_6;
  //   J[1][5] = vy_6;
  //   J[2][5] = vz_6;
  //   J[3][5] = wx6;
  //   J[4][5] = wy6;
  //   J[5][5] = wz6;

  
  //Initialize the robot parametrs, namely the link lengths from rViz
  double L1 = 0.1625;
  double L2=0.425;
  double L3=0.3922;
  double L4=0.1333;
  double L5=0.0997;
  double L6=0.0996;
  double L7=0.175;

 J[0][0] = 0.0;
 J[0][1] = -L1*cos(q1);
 J[0][2] = -cos(q1)*(L1-L2*sin(q2));
 J[0][3] = cos(q1)*(-L1+L3*sin(q2+q3)+L2*sin(q2));
 J[0][4] = (L2*sin(-q1+q3+q4))/2.0-(L1*cos(q1+q2+q3+q4))/2.0-(L4*cos(q1+q2+q3+q4))/2.0-(L3*sin(q1+q4))/2.0+(L1*cos(-q1+q2+q3+q4))/2.0-(L4*cos(-q1+q2+q3+q4))/2.0-(L3*sin(q1-q4))/2.0-(L2*sin(q1+q3+q4))/2.0;
 J[0][5] = -L1*cos(q1)*cos(q5)+L5*sin(q1)*sin(q5)+L2*cos(q1)*cos(q5)*sin(q2)-L3*sin(q1)*sin(q4)*sin(q5)+L3*cos(q1)*cos(q2)*cos(q5)*sin(q3)+L3*cos(q1)*cos(q3)*cos(q5)*sin(q2)-L2*cos(q3)*sin(q1)*sin(q4)*sin(q5)-L2*cos(q4)*sin(q1)*sin(q3)*sin(q5)+L1*cos(q2)*sin(q1)*sin(q3)*sin(q4)*sin(q5)+L1*cos(q3)*sin(q1)*sin(q2)*sin(q4)*sin(q5)+L1*cos(q4)*sin(q1)*sin(q2)*sin(q3)*sin(q5)+L4*cos(q1)*sin(q2)*sin(q3)*sin(q4)*sin(q5)+L5*cos(q1)*cos(q2)*cos(q3)*cos(q4)*cos(q5)-L1*cos(q2)*cos(q3)*cos(q4)*sin(q1)*sin(q5)-L4*cos(q1)*cos(q2)*cos(q3)*sin(q4)*sin(q5)-L4*cos(q1)*cos(q2)*cos(q4)*sin(q3)*sin(q5)-L4*cos(q1)*cos(q3)*cos(q4)*sin(q2)*sin(q5)-L5*cos(q1)*cos(q2)*cos(q5)*sin(q3)*sin(q4)-L5*cos(q1)*cos(q3)*cos(q5)*sin(q2)*sin(q4)-L5*cos(q1)*cos(q4)*cos(q5)*sin(q2)*sin(q3);
 J[1][0] = 0.0;
 J[1][1] = -L1*sin(q1);
 J[1][2] = -sin(q1)*(L1-L2*sin(q2));
 J[1][3] = sin(q1)*(-L1+L3*sin(q2+q3)+L2*sin(q2));
 J[1][4] = (L2*cos(-q1+q3+q4))/2.0-(L1*sin(q1+q2+q3+q4))/2.0-(L4*sin(q1+q2+q3+q4))/2.0+(L3*cos(q1+q4))/2.0-(L1*sin(-q1+q2+q3+q4))/2.0+(L4*sin(-q1+q2+q3+q4))/2.0+(L3*cos(q1-q4))/2.0+(L2*cos(q1+q3+q4))/2.0;
 J[1][5] = -L1*cos(q5)*sin(q1)-L5*cos(q1)*sin(q5)+L2*cos(q5)*sin(q1)*sin(q2)+L3*cos(q1)*sin(q4)*sin(q5)+L3*cos(q2)*cos(q5)*sin(q1)*sin(q3)+L3*cos(q3)*cos(q5)*sin(q1)*sin(q2)+L2*cos(q1)*cos(q3)*sin(q4)*sin(q5)+L2*cos(q1)*cos(q4)*sin(q3)*sin(q5)-L1*cos(q1)*cos(q2)*sin(q3)*sin(q4)*sin(q5)-L1*cos(q1)*cos(q3)*sin(q2)*sin(q4)*sin(q5)-L1*cos(q1)*cos(q4)*sin(q2)*sin(q3)*sin(q5)-L4*cos(q2)*cos(q3)*sin(q1)*sin(q4)*sin(q5)-L4*cos(q2)*cos(q4)*sin(q1)*sin(q3)*sin(q5)-L4*cos(q3)*cos(q4)*sin(q1)*sin(q2)*sin(q5)-L5*cos(q2)*cos(q5)*sin(q1)*sin(q3)*sin(q4)-L5*cos(q3)*cos(q5)*sin(q1)*sin(q2)*sin(q4)-L5*cos(q4)*cos(q5)*sin(q1)*sin(q2)*sin(q3)+L4*sin(q1)*sin(q2)*sin(q3)*sin(q4)*sin(q5)+L1*cos(q1)*cos(q2)*cos(q3)*cos(q4)*sin(q5)+L5*cos(q2)*cos(q3)*cos(q4)*cos(q5)*sin(q1);
 J[2][0] = 0.0;
 J[2][1] = 0.0;
 J[2][2] = L2*cos(q2);
 J[2][3] = L3*cos(q2+q3)+L2*cos(q2);
 J[2][4] = L4*sin(q2+q3+q4);
 J[2][5] = (L3*cos(q2+q3-q5))/2.0-(L4*sin(q2+q3+q4+q5))/2.0-(L5*sin(q2+q3+q4+q5))/2.0+(L2*cos(q2+q5))/2.0+(L4*sin(q2+q3+q4-q5))/2.0-(L5*sin(q2+q3+q4-q5))/2.0+(L2*cos(q2-q5))/2.0+(L3*cos(q2+q3+q5))/2.0;
 J[3][0] = 0.0;
 J[3][1] = -sin(q1);
 J[3][2] = -sin(q1);
 J[3][3] = -sin(q1);
 J[3][4] = -sin(q2+q3+q4)*cos(q1);
 J[3][5] = -cos(q5)*sin(q1)+cos(q2+q3+q4)*cos(q1)*sin(q5);
 J[4][0] = 0.0;
 J[4][1] = cos(q1);
 J[4][2] = cos(q1);
 J[4][3] = cos(q1);
 J[4][4] = -sin(q2+q3+q4)*sin(q1);
 J[4][5] = cos(q1)*cos(q5)+cos(q2+q3+q4)*sin(q1)*sin(q5);
 J[5][0] = 1.0;
 J[5][1] = 0.0;
 J[5][2] = 0.0;
 J[5][3] = 0.0;
 J[5][4] = (cos(q1)*sin(q5)-cos(q2+q3+q4)*cos(q5)*sin(q1))*(cos(q5)*sin(q1)-cos(q2+q3+q4)*cos(q1)*sin(q5))-cos(q6)*(cos(q1)*cos(q5)+cos(q2+q3+q4)*sin(q1)*sin(q5))*(-sin(q2+q3+q4)*cos(q1)*sin(q6)+cos(q6)*sin(q1)*sin(q5)+cos(q2+q3+q4)*cos(q1)*cos(q5)*cos(q6))-sin(q6)*(cos(q1)*cos(q5)+cos(q2+q3+q4)*sin(q1)*sin(q5))*(sin(q1)*sin(q5)*sin(q6)+sin(q2+q3+q4)*cos(q1)*cos(q6)+cos(q2+q3+q4)*cos(q1)*cos(q5)*sin(q6));
 J[5][5] = -sin(q2+q3+q4)*sin(q5);
  
   

}
