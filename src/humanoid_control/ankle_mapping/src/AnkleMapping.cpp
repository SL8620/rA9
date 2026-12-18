#include "ankle_mapping/AnkleMapping.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace ankle_mapping
{
namespace
{
constexpr double kReachTol = 1e-12;   // hypot(U,V) 下限
constexpr double kSingTol = 1e-10;    // J 最小奇异值下限，低于此判奇异
constexpr double kPi = 3.14159265358979323846;

Eigen::Matrix3d rotY(double a)
{
  Eigen::Matrix3d R;
  R << std::cos(a), 0.0, std::sin(a), 0.0, 1.0, 0.0, -std::sin(a), 0.0, std::cos(a);
  return R;
}

Eigen::Matrix3d rotX(double a)
{
  Eigen::Matrix3d R;
  R << 1.0, 0.0, 0.0, 0.0, std::cos(a), -std::sin(a), 0.0, std::sin(a), std::cos(a);
  return R;
}

double wrapNear(double th, double nominal)
{
  return nominal + std::remainder(th - nominal, 2.0 * kPi);
}
}  // namespace

ParallelAnkle::ParallelAnkle(ChainGeom shortChain, ChainGeom longChain, Eigen::Vector3d rotAxis)
  : chains_{ shortChain, longChain }, s_(rotAxis.normalized())
{
}

ParallelAnkle ParallelAnkle::leftNominal()
{
  // mm -> m，左踝 CAD 装配坐标（2026-11-09 作者给值，check_ankle_mapping.py 同源）
  ChainGeom c1;
  c1.A = Eigen::Vector3d(0.0, 0.04390, 0.22601);
  c1.B0 = Eigen::Vector3d(-0.05814, 0.04390, 0.24146);
  c1.C = Eigen::Vector3d(-0.05814, 0.04390, 0.01545);
  c1.rodLength = 0.22601;  // |B1-C1|，短杆
  ChainGeom c2;
  c2.A = Eigen::Vector3d(0.0, -0.04390, 0.30801);
  c2.B0 = Eigen::Vector3d(-0.05814, -0.04390, 0.32346);
  c2.C = Eigen::Vector3d(-0.05814, -0.04390, 0.01545);
  c2.rodLength = 0.30801;  // |B2-C2|，长杆
  return ParallelAnkle(c1, c2, Eigen::Vector3d::UnitY());
}

ParallelAnkle ParallelAnkle::mirrorY(const ParallelAnkle& left)
{
  auto mirror = [](const ChainGeom& g) {
    ChainGeom m = g;
    m.A = Eigen::Vector3d(g.A.x(), -g.A.y(), g.A.z());
    m.B0 = Eigen::Vector3d(g.B0.x(), -g.B0.y(), g.B0.z());
    m.C = Eigen::Vector3d(g.C.x(), -g.C.y(), g.C.z());
    return m;  // 推杆长度不变（同件）
  };
  // 驱动轴线 s 不随镜像变号：电机转角正方向在各自腿坐标系内按 +y 右手定则定义，
  // 与 URDF 两侧一致的关节轴（俯仰 +y、滚转 +x）同约定。
  return ParallelAnkle(mirror(left.chain(0)), mirror(left.chain(1)), left.rotAxis());
}

ParallelAnkle ParallelAnkle::sameHanded(const ParallelAnkle& left)
{
  return ParallelAnkle(left.chain(0), left.chain(1), left.rotAxis());
}

Eigen::Vector3d ParallelAnkle::rotAxis(const Eigen::Vector3d& s, double theta,
                                       const Eigen::Vector3d& u)
{
  // Rodrigues（s·u = 0 时简化，但保留通式）
  return u * std::cos(theta) + s.cross(u) * std::sin(theta) +
         s * s.dot(u) * (1.0 - std::cos(theta));
}

Eigen::Vector3d ParallelAnkle::platformPoint(int chain, double pitch, double roll) const
{
  // 原点 O 取坐标系原点（U 铰转动中心）：C(η) = O + R(η)(C - O)
  return rotY(pitch) * rotX(roll) * chains_[chain].C;
}

bool ParallelAnkle::inverseKinematics(int chain, const Eigen::Vector3d& Cpos, double& theta,
                                      double thNominal) const
{
  const ChainGeom& g = chains_[chain];
  const Eigen::Vector3d u0 = g.u0();
  const Eigen::Vector3d P = Cpos - g.A;
  const double U = P.dot(u0);
  const double V = P.dot(s_.cross(u0));
  const double W = (P.squaredNorm() + u0.squaredNorm() - g.rodLength * g.rodLength) / 2.0;
  const double R = std::hypot(U, V);
  if (R < kReachTol || std::abs(W / R) > 1.0)  // 式(3.26)
  {
    return false;
  }
  const double base = std::atan2(V, U);
  const double off = std::acos(std::max(-1.0, std::min(1.0, W / R)));
  const double t1 = wrapNear(base + off, thNominal);
  const double t2 = wrapNear(base - off, thNominal);
  theta = (std::abs(t1 - thNominal) <= std::abs(t2 - thNominal)) ? t1 : t2;
  return true;
}

bool ParallelAnkle::motorAngles(double pitch, double roll, Eigen::Vector2d& th,
                                double thNominal) const
{
  for (int i = 0; i < 2; ++i)
  {
    const Eigen::Vector3d c = platformPoint(i, pitch, roll);
    if (!inverseKinematics(i, c, th[i], thNominal))
    {
      return false;
    }
  }
  return true;
}

bool ParallelAnkle::jacobianAnalytic(double pitch, double roll, Eigen::Matrix2d& J) const
{
  // 闭环约束 |c - A - arm(θ)|² = l_r² 对姿态求导：
  //   θ̇ = (ċ·rod) / (rod·(s×arm))，ċ/∂φ = s×c，ċ/∂ψ = (Ry(φ)e_x)×c（O=原点）
  const Eigen::Vector3d ex = rotY(pitch).col(0);
  for (int i = 0; i < 2; ++i)
  {
    const ChainGeom& g = chains_[i];
    const Eigen::Vector3d c = platformPoint(i, pitch, roll);
    double theta = 0.0;
    if (!inverseKinematics(i, c, theta))
    {
      return false;
    }
    const Eigen::Vector3d arm = rotAxis(s_, theta, g.u0());
    const Eigen::Vector3d rod = c - g.A - arm;
    const double denom = rod.dot(s_.cross(arm));
    if (std::abs(denom) < kReachTol)
    {
      return false;
    }
    const Eigen::Vector3d dc_dp = s_.cross(c);
    const Eigen::Vector3d dc_dr = ex.cross(c);
    J(i, 0) = dc_dp.dot(rod) / denom;
    J(i, 1) = dc_dr.dot(rod) / denom;
  }
  return true;
}

bool ParallelAnkle::jacobianNumeric(double pitch, double roll, Eigen::Matrix2d& J,
                                    double h) const
{
  Eigen::Vector2d th0;
  if (!motorAngles(pitch, roll, th0))
  {
    return false;
  }
  for (int j = 0; j < 2; ++j)
  {
    Eigen::Vector2d dp(0.0, 0.0), dm(0.0, 0.0);
    dp[j] = h;
    dm[j] = -h;
    Eigen::Vector2d tp, tm;
    if (!motorAngles(pitch + dp[0], roll + dp[1], tp, th0[0]) ||
        !motorAngles(pitch + dm[0], roll + dm[1], tm, th0[0]))
    {
      return false;
    }
    J.col(j) = (tp - tm) / (2.0 * h);
  }
  return true;
}

MappingResult ParallelAnkle::evaluate(double pitch, double roll, bool numericJ) const
{
  MappingResult r;
  for (int i = 0; i < 2; ++i)
  {
    const Eigen::Vector3d c = platformPoint(i, pitch, roll);
    r.reachable[i] = inverseKinematics(i, c, r.motorAngles[i]);
  }
  if (!r.reachable[0] || !r.reachable[1])
  {
    return r;
  }
  const bool gotJ = numericJ ? jacobianNumeric(pitch, roll, r.J) : jacobianAnalytic(pitch, roll, r.J);
  if (!gotJ || !r.J.allFinite())
  {
    return r;
  }
  Eigen::JacobiSVD<Eigen::Matrix2d> svd(r.J);
  const Eigen::Vector2d sv = svd.singularValues();
  r.cond2 = sv[0] / sv[1];
  r.minSingularValue = sv[1];
  if (sv[1] < kSingTol)
  {
    return r;  // 近奇异：不给 B，避免数值放大
  }
  r.B = r.J.transpose().inverse();  // τ_m = J^{-T} τ_a
  r.ok = r.B.allFinite();
  return r;
}

bool ParallelAnkle::motorTorques(double pitch, double roll, const Eigen::Vector2d& tauJoint,
                                 Eigen::Vector2d& tauMotor) const
{
  const MappingResult r = evaluate(pitch, roll, false);
  if (!r.ok)
  {
    return false;
  }
  tauMotor = r.B * tauJoint;
  return tauMotor.allFinite();
}

bool ParallelAnkle::jointTorques(double pitch, double roll, const Eigen::Vector2d& tauMotor,
                                 Eigen::Vector2d& tauJoint) const
{
  const MappingResult r = evaluate(pitch, roll, false);
  if (!r.ok)
  {
    return false;
  }
  tauJoint = r.J.transpose() * tauMotor;
  return tauJoint.allFinite();
}

double ParallelAnkle::pureAxisLimit(double pitch, double roll, int axis, double tauPeak) const
{
  // 式(3.37)：ρ_max = τ_pk / max_i |(B d)_i|
  const MappingResult r = evaluate(pitch, roll, false);
  if (!r.ok)
  {
    return std::numeric_limits<double>::quiet_NaN();
  }
  Eigen::Vector2d d = Eigen::Vector2d::Zero();
  d[axis] = 1.0;
  const Eigen::Vector2d Bd = r.B * d;
  const double m = std::max(std::abs(Bd[0]), std::abs(Bd[1]));
  return (m > kReachTol) ? tauPeak / m : std::numeric_limits<double>::infinity();
}

double ParallelAnkle::maxLoadRatio(double pitch, double roll, const Eigen::Vector2d& tauJoint,
                                    double tauPeak) const
{
  Eigen::Vector2d tm;
  if (!motorTorques(pitch, roll, tauJoint, tm))
  {
    return std::numeric_limits<double>::quiet_NaN();
  }
  return std::max(std::abs(tm[0]), std::abs(tm[1])) / tauPeak;
}

}  // namespace ankle_mapping
