// ============================================================================
//  kinematics.cpp
// ============================================================================
#include "kinematics.h"
#include <math.h>

Kinematics kin;

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif
static const float D2R = (float)(M_PI / 180.0);
static const float R2D = (float)(180.0 / M_PI);

float degNorm(float d) {
  while (d > 180.0f)  d -= 360.0f;
  while (d <= -180.0f) d += 360.0f;
  return d;
}
int16_t degTo10(float d) {
  float v = lroundf(d * 10.0f);
  if (v > 32767.0f)  v = 32767.0f;
  if (v < -32768.0f) v = -32768.0f;
  return (int16_t)v;
}
float deg10ToD(int16_t a10) { return (float)a10 * 0.1f; }

void Kinematics::forward(const int16_t *a10, Pose &p) const {
  const KinGeom &g = _g;
  float j1 = deg10ToD(a10[0]), j2 = deg10ToD(a10[1]), j3 = deg10ToD(a10[2]), j4 = deg10ToD(a10[3]);
  float a2   = j2 * D2R;
  float a23  = (j2 + j3) * D2R;
  float phi  = (j2 + j3 + j4) * D2R;              // 接近角 φ = J2+J3+J4
  float local = g.baseR + g.L1 * cosf(a2) + g.L2 * cosf(a23) + g.L3 * cosf(phi);
  float z     = g.shoulderH + g.L1 * sinf(a2) + g.L2 * sinf(a23) + g.L3 * sinf(phi);
  p.x = local * cosf(j1 * D2R);
  p.y = local * sinf(j1 * D2R);
  p.z = z;
  p.a = degNorm(j2 + j3 + j4);
}

bool Kinematics::inverse(const Pose &p, uint8_t elbow, int16_t *out10) const {
  const KinGeom &g = _g;
  // J1：把 X,Y 转到臂平面。local 为负时（工件在"身后"）用 J1+180° 处理，
  // 这样本机构仍然只需 2 连杆解，不用额外的 wrist-center 分支。
  float rho = sqrtf(p.x * p.x + p.y * p.y);
  float j1  = atan2f(p.y, p.x) * R2D;
  float local = rho;
  if (rho < 0.001f) j1 = 0;                       // 正上方奇异：J1 保持上一次值更稳，这里给 0
  if (local < g.baseR - (g.L1 + g.L2 + g.L3)) {    // 需要的径向距离在身后且够不到
    return false;
  }
  if (local < 0) { local = -local; j1 = degNorm(j1 + 180.0f); }

  float phi = p.a * D2R;
  float dx  = local - g.baseR - g.L3 * cosf(phi);  // 腕点相对肩的径向
  float dz  = p.z - g.shoulderH - g.L3 * sinf(phi);// 腕点相对肩的高度
  float d2  = dx * dx + dz * dz;
  float sum = g.L1 + g.L2, dif = fabsf(g.L1 - g.L2);
  if (d2 > sum * sum + 1e-3f) return false;        // 够不着
  if (d2 < dif * dif - 1e-3f) return false;        // 太近（不可达死区）

  float c = (d2 - g.L1 * g.L1 - g.L2 * g.L2) / (2.0f * g.L1 * g.L2);
  if (c >  1.0f) c =  1.0f;
  if (c < -1.0f) c = -1.0f;
  float a3r = acosf(c);                            // 余弦定理
  if (!elbow) a3r = -a3r;                          // 0=肘下 1=肘上
  float a2r = atan2f(dz, dx) - atan2f(g.L2 * sinf(a3r), g.L1 + g.L2 * cosf(a3r));

  float j2 = a2r * R2D;
  float j3 = a3r * R2D;
  float j4 = degNorm(p.a - (j2 + j3));
  out10[0] = degTo10(degNorm(j1));
  out10[1] = degTo10(j2);
  out10[2] = degTo10(j3);
  out10[3] = degTo10(j4);
  out10[4] = 0;                                    // J5 由调用者保留
  return true;
}

void Kinematics::blend(const Pose &p0, const Pose &p1, float u, Pose &out) const {
  if (u < 0) u = 0; if (u > 1) u = 1;
  out.x = p0.x + (p1.x - p0.x) * u;
  out.y = p0.y + (p1.y - p0.y) * u;
  out.z = p0.z + (p1.z - p0.z) * u;
  float da = degNorm(p1.a - p0.a);                 // 走最短角度路径
  out.a = degNorm(p0.a + da * u);
}

void Kinematics::dump(Stream &sp, const KinGeom &g) {
  sp.print(F("DH L1=")); sp.print(g.L1, 1); sp.print(F(" L2=")); sp.print(g.L2, 1);
  sp.print(F(" L3=")); sp.print(g.L3, 1); sp.print(F(" H=")); sp.print(g.shoulderH, 1);
  sp.print(F(" R=")); sp.print(g.baseR, 1); sp.print(F(" reach=")); sp.println(g.baseR + g.L1 + g.L2 + g.L3, 1);
}
