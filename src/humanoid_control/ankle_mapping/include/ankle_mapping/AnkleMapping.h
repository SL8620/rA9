// 并联踝（2-RSS-1-U）运动学与力矩映射模块 —— P1 独立实现，与 WBC/QP 无耦合。
//
// 坐标与记号约定（与论文 3.4.4~3.4.8 节、rA9/scripts/check_ankle_mapping.py 一致）：
//   * 并联踝坐标系：原点 O 取中央万向节中心（U 铰转动中心），平台坐标系同原点同轴向。
//     左踝 CAD 给值下取 C1/C2 中点为转心会使 J_ank 病态（cond>1e5），原点转心下条件数
//     1.2~1.5，故转心即原点（check_ankle_mapping.py 注释，2026-11-09 作者给值核验）。
//   * 姿态变量 η = (φ, ψ)：φ = 俯仰（绕 +y），ψ = 滚转（绕 +x），平台旋转 R = Ry(φ)·Rx(ψ)。
//     与 URDF 等效关节轴一致：Ankle_*_Pitch_Joint axis="0 1 0"，Ankle_*_Roll_Joint axis="1 0 0"。
//   * 电机角 θ_m = (θ_1, θ_2)，行序固定为（短杆侧、长杆侧），与 scripts/p20_ankle.py 同序。
//   * 虚功关系：θ̇_m = J q̇_a，J = ∂θ_m/∂q_a，q_a = (φ, ψ)^T；τ_m = J^{-T} τ_a（式 3.36）。
//   * 力矩一律取模组输出端（N·m），不再乘减速比。
//
// 右踝镜像规则见 ParallelAnkle::mirrorY() 与 verify_report；不得假设左右踝映射相同。
//
// 单位：长度 m，角度 rad，力矩 N·m（内部与 CAD mm 给值换算为 m）。

#pragma once

#include <Eigen/Dense>
#include <array>

namespace ankle_mapping
{

struct ChainGeom
{
  Eigen::Vector3d A;         // 驱动转轴中心（电机摆臂旋转中心）
  Eigen::Vector3d B0;        // 零位摆臂末端（θ_m = 0）
  Eigen::Vector3d C;         // 动平台球铰点
  double rodLength;          // 推杆长度 l_r

  Eigen::Vector3d u0() const
  {
    return B0 - A;
  }
};

struct MappingResult
{
  bool reachable[2] = { false, false };  // 每条支链满足式(3.26) |W| <= R
  bool ok = false;                       // 两链可达且 J 可逆、数值有限
  Eigen::Vector2d motorAngles = Eigen::Vector2d::Zero();  // (短杆侧, 长杆侧)
  Eigen::Matrix2d J = Eigen::Matrix2d::Identity();        // ∂θ_m/∂(φ,ψ)，行=电机，列=(俯仰,滚转)
  Eigen::Matrix2d B = Eigen::Matrix2d::Identity();        // J^{-T}：τ_m = B τ_a
  double cond2 = 0.0;                                    // J 的 2-范数条件数
  double minSingularValue = 0.0;
};

class ParallelAnkle
{
public:
  // rotAxis：驱动轴线 s（两链平行），默认 +y。
  ParallelAnkle(ChainGeom shortChain, ChainGeom longChain,
                Eigen::Vector3d rotAxis = Eigen::Vector3d::UnitY());

  // 左踝标称几何：闭环 CAD 装配坐标，2026-11-09 作者给值（mm 换算为 m）。
  // A1=(0,43.90,226.01) B1=(-58.14,43.90,241.46) C1=(-58.14,43.90,15.45) l_r1=226.01（短杆）
  // A2=(0,-43.90,308.01) B2=(-58.14,-43.90,323.46) C2=(-58.14,-43.90,15.45) l_r2=308.01（长杆）
  // 摆臂 u_i0 = B_i - A_i = (-58.14, 0, 15.45) mm，两链同型，模长 60.16 mm。
  static ParallelAnkle leftNominal();

  // 右踝（镜像装配假设 H1）：整套几何对腿局部 x-z 平面做 y→−y 镜像，推杆长度不变。
  // 短杆链由左踝 y=+43.90 mm 镜像到右踝 y=−43.90 mm，支链-电机对应关系不变。
  static ParallelAnkle mirrorY(const ParallelAnkle& left);

  // 对照假设 H2（同侧装配，不做镜像）：仅用于量化 H1/H2 的可分辨性，不作为右踝真值。
  static ParallelAnkle sameHanded(const ParallelAnkle& left);

  // 姿态 → 平台球铰点（链 0=短杆，1=长杆）
  Eigen::Vector3d platformPoint(int chain, double pitch, double roll) const;

  // 逆解（式 3.23~3.25）：返回 false 表示不可达（不满足式 3.26）
  bool inverseKinematics(int chain, const Eigen::Vector3d& Cpos, double& theta,
                         double thNominal = 0.0) const;

  // 姿态 → 两电机转角
  bool motorAngles(double pitch, double roll, Eigen::Vector2d& th, double thNominal = 0.0) const;

  // 解析雅可比（对闭环约束求导，p20_ankle.py::jac 同式）
  bool jacobianAnalytic(double pitch, double roll, Eigen::Matrix2d& J) const;

  // 中心差分雅可比（对逆解逐列差分，check_ankle_mapping.py::jank 同式）
  bool jacobianNumeric(double pitch, double roll, Eigen::Matrix2d& J, double h = 1e-7) const;

  // 一次求全：可达性、J（解析或数值）、B=J^{-T}、条件数、最小奇异值
  MappingResult evaluate(double pitch, double roll, bool numericJ = false) const;

  // 力矩换算（虚功关系）：τ_m = J^{-T} τ_a；τ_a = J^T τ_m
  bool motorTorques(double pitch, double roll, const Eigen::Vector2d& tauJoint,
                    Eigen::Vector2d& tauMotor) const;
  bool jointTorques(double pitch, double roll, const Eigen::Vector2d& tauMotor,
                    Eigen::Vector2d& tauJoint) const;

  // 式(3.37) 单位载荷方向的最大允许幅值；axis: 0=纯俯仰 (1,0)，1=纯滚转 (0,1)
  double pureAxisLimit(double pitch, double roll, int axis, double tauPeak) const;

  // 给定关节力矩相对单台峰值 τ_peak 的最大利用率 max_i |τ_m,i|/τ_peak（>1 在可行域外）
  double maxLoadRatio(double pitch, double roll, const Eigen::Vector2d& tauJoint,
                      double tauPeak) const;

  const ChainGeom& chain(int i) const
  {
    return chains_[i];
  }
  const Eigen::Vector3d& rotAxis() const
  {
    return s_;
  }

  // 绕 s 的 Rodrigues 旋转：R(s,θ)u
  static Eigen::Vector3d rotAxis(const Eigen::Vector3d& s, double theta, const Eigen::Vector3d& u);

private:
  std::array<ChainGeom, 2> chains_;  // [0]=短杆侧 [1]=长杆侧
  Eigen::Vector3d s_;
};

}  // namespace ankle_mapping
