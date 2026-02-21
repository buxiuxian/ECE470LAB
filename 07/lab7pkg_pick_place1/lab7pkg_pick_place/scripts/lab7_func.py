#!/usr/bin/env python

'''

lab5pkg_ik/lab5_func.py

@brief: functions for computing forward and inverse kinematics of UR3e robot arm
@author: Songjie Xiao
@date: Monday 2023/3/20

'''

import numpy as np
import math
from scipy.linalg import expm

PI = np.pi

"""
Use 'expm' for matrix exponential.
Angles are in radian, distance are in meters.
Add any helper functions as you need.
"""
def Get_MS():
	# =================== Your code starts here ====================#
	# Fill in the correct values for S1~6, as well as the M matrix
	M = np.eye(4)
	S = np.zeros((6,6))

	M = np.array([[0, 0, 1, 0.293],
		      [0, 1, 0, -0.542],
		      [-1, 0, 0, 0.152],
		      [0, 0, 0, 1]])
	S = np.array([
		[0,1    ,1,    1    ,0     ,1],
		[0,0    ,0,    0    ,-1    ,0],
		[1,0    ,0,    0    ,0     ,0],
		[0,0    ,0,    0    ,0.152 ,0],
		[0,0.152,0.152,0.152,0     ,0.152],
		[0,0    ,0.244,0.457,-0.131,0.542],
	])


	
	# ==============================================================#
	return M, S


"""
Function that calculates encoder numbers for each motor
"""
def lab_fk(theta1, theta2, theta3, theta4, theta5, theta6):

	# =========== Implement joint angle to encoder expressions here ===========
	print("Forward kinematics calculated:\n")

	# =================== Your code starts here ====================#
	M, S = Get_MS()
	S=np.transpose(S)
	THETA = np.array([ theta1 - PI/2, theta2, theta3, theta4 + PI/2, theta5, theta6 ])
	Ts = np.eye(4)
	for i in range(6):
		T_trans = np.array([
			[0 , -S[i][2] , S[i][1], S[i][3]],
			[S[i][2], 0 , -S[i][0],S[i][4]],
			[-S[i][1], S[i][0], 0,S[i][5]],
			[0 , 0 , 0 ,0]
		])
		Ts = Ts@expm(T_trans * THETA[i])
	
	T = Ts@M






	# ==============================================================#
	
	print(str(T) + "\n")

	return T


"""
Function that calculates an elbow up Inverse Kinematic solution for the UR3
"""
def lab_invk(xWgrip, yWgrip, zWgrip, yaw_WgripDegree):

    # theta1 to theta6
	thetas = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]

	l01 = 0.152
	l02 = 0.120
	l03 = 0.244
	l04 = 0.093
	l05 = 0.213
	l06 = 0.104
	l07 = 0.085
	l08 = 0.092
	l09 = 0
	l10 = 0.070
	
	yaw = yaw_WgripDegree * PI/180
	xgrip = -yWgrip
	ygrip = xWgrip
	zgrip = zWgrip

	xcen = xgrip - l09 * np.cos(yaw)
	ycen = ygrip - l09 * np.sin(yaw)
	zcen = zgrip

	r_xy = np.hypot(xcen, ycen)
	horiz = l02 - l04 + l06
	tmp = np.clip(horiz / r_xy, -1.0, 1.0)
	phi = np.arctan2(ycen, xcen)
	phi_corr = np.arcsin(tmp)
	theta1 = phi - phi_corr
	theta6 = -yaw + theta1
	# theta1
	thetas[0] = theta1        # Default value Need to Change

	# theta6
	thetas[5] = theta6     # Default value Need to Change
	ltool = 27/1000	
	l67 = np.hypot(l07, l06 + ltool)
	theta67 = np.arctan2(l07, l06 + ltool)
	x3end = xcen - l67 * np.sin(theta67 - theta1)
	y3end = ycen - l67 * np.cos(theta67 - theta1)
	z3end = zcen + l10 + l08
	
	r3 = np.hypot(x3end, y3end)
	z_rel = z3end - l01
	D34 = np.hypot(r3, z_rel)
	
	theta21 = np.arctan2(z_rel, r3)
	theta41 = PI/2 - theta21
	
	arg2 = np.clip((l03**2 + D34**2 - l05**2) / (2 * l03 * D34), -1.0, 1.0)
	arg4 = np.clip((l05**2 + D34**2 - l03**2) / (2 * l05 * D34), -1.0, 1.0)
	theta22 = np.arccos(arg2)
	theta42 = np.arccos(arg4)
	
	theta2 = -theta21 - theta22
	theta3 = theta22 + theta42
	theta4 = -theta41 - theta42

	thetas[1]= theta2     # Default value Need to Change
	thetas[2]= theta3     # Default value Need to Change
	thetas[3]= theta4     # Default value Need to Change
	thetas[4]= -PI/2      # Default value Need to Change
	
	thetas[0] += np.pi / 2

	print("theta1 to theta6: " + str(thetas) + "\n")

	return thetas
