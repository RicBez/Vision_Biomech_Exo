#!/usr/bin/env python3

import json
import matplotlib
import matplotlib.pyplot as plt
import time
import numpy as np

jsons = []

i = 0

NUMERO_RIGHE = 2820

name = "A4_VE_2"

for line in open("../bvh_files/" + name + "_results_" + name + ".json"):
    jsons.append(json.loads(line))
    i = i + 1

print(i)

def print_json(i):
    print("JOINT MAP")
    for x in jsons[i]["joint_map"]:
        print(x, end="\t\t")
        print("tau: %.3f" % jsons[i]["joint_map"][x]["torque"], end="\t")
        formatted_force = ["%.3f"%item for item in jsons[i]["joint_map"][x]["wrench"]["force"]]
        print("force: ", formatted_force, end = "\t")
        formatted_torque =  ["%.3f"%item for item in jsons[i]["joint_map"][x]["wrench"]["torque"]]
        print("torque: ", formatted_torque)
    print("\n\nLINK MAP")
    for x in jsons[i]["link_map"]:
        print(x, end="\t\t")
        print("position in world:", end=" ")
        formatted_pos = ["%.3f"%item for item in jsons[i]["link_map"][x]["absolute transformation"]["vector"]]
        rel_pos = ["%.3f"%item for item in jsons[i]["link_map"][x]["relative transformation"]["vector"]]
        print(formatted_pos, f"rel_pos: {rel_pos}")
    print("\n\nPOSE")
    print(jsons[i]["pose"])

def print_WV_json(st, fn, WV):

    f_0 = []
    f_1 = []
    f_2 = []
    t_0 = []    
    t_1 = []
    t_2 = []
    t_T = []
    q_d = []
    q_q = []

    for k in range(st, fn):
        for x in jsons[k]["joint_map"]:
            if x == WV:
                
                f_0.append(jsons[k]["joint_map"][x]["wrench"]["force"][0])
                f_1.append(jsons[k]["joint_map"][x]["wrench"]["force"][1])
                f_2.append(jsons[k]["joint_map"][x]["wrench"]["force"][2])
                t_0.append(jsons[k]["joint_map"][x]["wrench"]["torque"][0])
                t_1.append(jsons[k]["joint_map"][x]["wrench"]["torque"][1])
                t_2.append(jsons[k]["joint_map"][x]["wrench"]["torque"][2])
                t_T.append(jsons[k]["joint_map"][x]["torque"])
                q_d.append(jsons[k]["joint_map"][x]["q_dot"])
                q_q.append(jsons[k]["joint_map"][x]["q"])
                
    return f_0, f_1, f_2, t_0, t_1, t_2, t_T, q_d, q_q

def print_pose_json(st, fn):
    pose_vec = []
    for k in range(st, fn):
            
            p = jsons[k]["pose"]
            print(p)

            if p == "both":
                pose_vec.append(0)
            if p == "jump":
                pose_vec.append(5)
            if p == "right":
                pose_vec.append(1)
            if p == "left":
                pose_vec.append(-1)
               
    print(pose_vec)
    return pose_vec

def print_state(var, str_name):

  plt.rcParams["figure.figsize"] = [10, 3]
  plt.rcParams["figure.autolayout"] = True
  x = range(0, len(var))
  y = var
  # print('x', x)
  # print('y', y)
  plt.title(str_name)
  plt.plot(x, y, color="red")
  plt.savefig(str_name + ".png")

def parse_pose(vec):

    pose_vec = []
    for p in vec:

        if p == "both":
            pose_vec.append(0)
        if p == "jump":
            pose_vec.append(5)
        if p == "right":
            pose_vec.append(1)
        if p == "left":
            pose_vec.append(-1)

    return pose_vec

# print_json(1500)
# wanted_vars = ['RightAnkle_J','RightAnkle_1_J', 'RightAnkle_2_J','RightElbow_J','RightElbow_1_J', 'RightElbow_2_J', 'RightShoulder_J','RightShoulder_1_J', 'RightShoulder_2_J'] 
# wanted_vars = ['RightKnee_J','RightKnee_1_J','RightKnee_2_J','RightAnkle_J','RightAnkle_1_J', 'RightAnkle_2_J','RightElbow_J','RightElbow_1_J', 'RightElbow_2_J', 'RightShoulder_J','RightShoulder_1_J', 'RightShoulder_2_J', 'Chest_J','Chest_1_J','Chest_2_J', 'RightCollar_J', 'RightCollar_1_J','RightCollar_2_J', 'RightWrist_J','RightWrist_1_J','RightWrist_2_J' ] 
wanted_vars = ['LeftHip_J','LeftHip_1_J','LeftHip_2_J','LeftKnee_J','LeftKnee_1_J','LeftKnee_2_J','LeftAnkle_J','LeftAnkle_1_J', 'LeftAnkle_2_J','LeftElbow_J','LeftElbow_1_J', 'LeftElbow_2_J', 'LeftShoulder_J','LeftShoulder_1_J', 'LeftShoulder_2_J', 'LeftCollar_J', 'LeftCollar_1_J','LeftCollar_2_J', 'LeftWrist_J','LeftWrist_1_J','LeftWrist_2_J', 'RightKnee_J','RightKnee_1_J','RightKnee_2_J','RightAnkle_J','RightAnkle_1_J', 'RightAnkle_2_J','RightElbow_J','RightElbow_1_J', 'RightElbow_2_J', 'RightShoulder_J','RightShoulder_1_J', 'RightShoulder_2_J', 'Chest_J','Chest_1_J','Chest_2_J', 'RightCollar_J', 'RightCollar_1_J','RightCollar_2_J', 'RightWrist_J','RightWrist_1_J','RightWrist_2_J', 'RightHip_J','RightHip_1_J','RightHip_2_J'] 
ID_list = ['LH_J', 'LH_1_J', 'LH_2_J','LK_J', 'LK_1_J', 'LK_2_J','LA_J', 'LA_1_J', 'LA_2_J', 'LE_J', 'LE_1_J', 'LE_2_J', 'LS_J','LS_1_J','LS_2_J','LC_J', 'LC_1_J', 'LC_2_J', 'LW_J', 'LW_1_J', 'LW_2_J', 'RK_J', 'RK_1_J', 'RK_2_J','RA_J', 'RA_1_J', 'RA_2_J', 'RE_J', 'RE_1_J', 'RE_2_J', 'RS_J','RS_1_J','RS_2_J', 'CH0_J', 'CH0_1_J', 'CH0_2_J', 'RC_J', 'RC_1_J', 'RC_2_J', 'RW_J', 'RW_1_J', 'RW_2_J', 'RH_J', 'RH_1_J', 'RH_2_J',]

for var in wanted_vars:

    f0, f1, f2, t0, t1, t2, tt, qd, qq = print_WV_json(1, NUMERO_RIGHE, var)
    
    i = wanted_vars.index(var)
    ID = ID_list[i]
    print('********************************************')
    print(i)
    print(var)
    print(ID)
    print('********************************************')

    with open(name + ID + "f0.txt", "w") as f0o:
        np.savetxt(f0o, f0, newline=" ", fmt="%.6f")
        f0o.write("\n")    
    with open(name + ID + "f1.txt", "w") as f1o:
        np.savetxt(f1o, f1, newline=" ", fmt="%.6f")
        f1o.write("\n")
    with open(name + ID + "f2.txt", "w") as f2o:
        np.savetxt(f2o, f2, newline=" ", fmt="%.6f")
        f2o.write("\n")
    with open(name + ID + "t0.txt", "w") as t0o:
        np.savetxt(t0o, t0, newline=" ", fmt="%.6f")
        t0o.write("\n")
    with open(name + ID + "t1.txt", "w") as t1o:
        np.savetxt(t1o, t1, newline=" ", fmt="%.6f")
        t1o.write("\n")
    with open(name + ID + "t2.txt", "w") as t2o:
        np.savetxt(t2o, t2, newline=" ", fmt="%.6f")
        t2o.write("\n")
    with open(name + ID + "tt.txt", "w") as tto:
        np.savetxt(tto, tt, newline=" ", fmt="%.6f")
        tto.write("\n")
    with open(name + ID + "qd.txt", "w") as qdo:
        np.savetxt(qdo, qd, newline=" ", fmt="%.6f")
        qdo.write("\n")
    with open(name + ID + "qq.txt", "w") as qqo:
        np.savetxt(qqo, qq, newline=" ", fmt="%.6f")
        qqo.write("\n")

# POSE = print_pose_json(1, 4600)

# plt.rcParams["figure.figsize"] = [10, 3]
# plt.rcParams["figure.autolayout"] = True
# x = range(0, len(POSE))
# y = POSE
# # print('x', x)
# # print('y', y)
# plt.title("pose report")
# plt.plot(x, y, color="red")
# plt.savefig("pose_report.png")

def plot_skeleton(i, WV):
    ax = plt.figure().add_subplot(projection='3d')
    for link_name in jsons[i]["link_map"]:
        if link_name in WV:
            xs, ys, zs = jsons[i]["link_map"][link_name]["absolute transformation"]["vector"]
            ax.scatter3D(xs, zs, ys)
            ax.text(xs, zs, ys, link_name)
    ax.axis('equal')
    plt.show()

# print_json(0)
# print_state(vector, 'WLA_FY')'RightWrist_J',
# WV = ['Hips','Chest4', 'RightAnkle', 'LeftAnkle', 'Head', 'LeftWrist', 'RightWrist', 'RightToe', 'LeftToe','RightKnee', 'LeftKnee']
# # WV = ['Chest', 'Chest2', 'Chest3', 'Chest4', 'Hips_x', 'Hips_y', 'Hips_z']
# WV = ['Chest']
# plot_skeleton(2, WV)

# var = 'pose'
# ID = 'POSE'

# Pvec = print_pose_json(1, 15000)
# print('*************************************************************')
# print(Pvec)
# P = parse_pose(Pvec)
# print(P)
    
# print('********************************************')
# print(i)
# print(var)
# print(ID)
# print('********************************************')

# with open("Chest0.txt", "w") as pw:
#     np.savetxt(pw, Pvec, newline=" ", fmt="%.6f")
#     pw.write("\n")  

# with open(ID + "f0.txt", "w") as f0o:
#     np.savetxt(f0o, f0, newline=" ", fmt="%.6f")
#     f0o.write("\n")    
# with open(ID + "f1.txt", "w") as f1o:
#     np.savetxt(f1o, f1, newline=" ", fmt="%.6f")
#     f1o.write("\n")
# with open(ID + "f2.txt", "w") as f2o:
#     np.savetxt(f2o, f2, newline=" ", fmt="%.6f")
#     f2o.write("\n")
# with open(ID + "t0.txt", "w") as t0o:
#     np.savetxt(t0o, t0, newline=" ", fmt="%.6f")
#     t0o.write("\n")
# with open(ID + "t1.txt", "w") as t1o:
#     np.savetxt(t1o, t1, newline=" ", fmt="%.6f")
#     t1o.write("\n")
# with open(ID + "t2.txt", "w") as t2o:
#     np.savetxt(t2o, t2, newline=" ", fmt="%.6f")
#     t2o.write("\n")
# with open(ID + "tt.txt", "w") as tto:
#     np.savetxt(tto, tt, newline=" ", fmt="%.6f")
#     tto.write("\n")