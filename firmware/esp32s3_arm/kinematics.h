// ============================================================================
//  kinematics.h — 5 轴类 ABB 臂的正/逆解（MOVL / POS 指令用）
//
//  几何模型（与 docs/01 的轴定义一致，工程角都以"度×10"存 int16）：
//     J1 底座回转（绕竖直 Z）        CH15
//     J2 大臂（肩，从水平面向上为正） CH14
//     J3 小臂（肘，相对大臂）        CH13
//     J4 俯仰（腕，决定工具接近角）   CH11
//     J5 夹具轴（法兰回转/夹爪）     CH12  ← 不参与位姿解算
//
//     肩关节位于底座轴线外侧 baseR、离地 shoulderH 处；
//     L1 大臂长（肩→肘），L2 小臂长（肘→腕），L3 腕→法兰。
//     接近角 φ（Pose.a）= J2+J3+J4，是工具轴线与水平面的夹角（0=水平向外，+90=竖直向上）。
//
//     local = baseR + L1·cos(J2) + L2·cos(J2+J3) + L3·cos(φ)   （径向）
//     z     = shoulderH + L1·sin(J2) + L2·sin(J2+J3) + L3·sin(φ)
//     X = local·cos(J1),  Y = local·sin(J1)
//
//  逆解为解析解（2 连杆 + 偏置），无迭代、无矩阵库，1 kHz 里跑得起。
// ============================================================================
#pragma once
#include <Arduino.h>

struct KinGeom {
  float L1, L2, L3, shoulderH, baseR;
};
struct Pose {
  float x, y, z;    // mm，Z 向上为正，基座中心为原点
  float a;          // 接近角，度（φ）
};

class Kinematics {
public:
  void     setGeom(const KinGeom &g) { _g = g; }
  const KinGeom &geom() const { return _g; }

  // ang10[0..3] = J1..J4（0.1°）；J5 忽略
  void   forward(const int16_t *ang10, Pose &p) const;
  // 逆解：out10[0..3] 填 J1..J4。返回 false = 无解（超出工作空间/奇异）
  bool   inverse(const Pose &p, uint8_t elbow, int16_t *out10) const;
  // 直线插补：在 p0→p1 之间按 u∈[0,1] 取位姿（位置线性 + 接近角线性，够工程用）
  void   blend(const Pose &p0, const Pose &p1, float u, Pose &out) const;

  float  reach() const { return _g.baseR + _g.L1 + _g.L2 + _g.L3; }
  float  maxZ()  const { return _g.shoulderH + _g.L1 + _g.L2 + _g.L3; }
  static void dump(Stream &sp, const KinGeom &g);

private:
  KinGeom _g{ 150.0f, 140.0f, 45.0f, 95.0f, 45.0f };
};

extern Kinematics kin;

// 角度工具（全工程统一用这里，避免各处 ±180 处理不一致）
float   degNorm(float d);            // 归一化到 (-180, 180]
int16_t degTo10(float d);            // 带四舍五入
float   deg10ToD(int16_t a10);
