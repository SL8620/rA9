// 构型相关并联踝电机力矩约束 —— 约束行装配与映射状态（纯 Eigen，不依赖 pinocchio/QP）。
//
// 约束形式（每侧 4 行，双侧 8 行；z 为 42 维 QP 决策变量）：
//   [ B_a S_a ]        [  τ_max ]
//   [ -B_a S_a ] z  <= [ -τ_min ]，  B_a = J_a(η)^{-T}，S_a 提取该侧踝俯仰/滚转力矩列
// 电机行序（短杆侧, 长杆侧）与 ankle_mapping 一致；τ_m 取模组输出端（N·m）。
//
// 硬性要求（P2 工单）：映射不可达/近奇异/姿态越限/非有限值时不得静默放松约束、
// 不得沿用失效映射；调用方必须按 validity 码显式处置并记录。

#pragma once

#include <Eigen/Dense>

#include "ankle_mapping/AnkleMapping.h"

namespace ocs2
{
namespace humanoid
{

struct AnkleMotorConfig
{
  bool enabled = false;                    // 总开关，缺省关闭 = 原控制器
  bool enableSide[2] = { true, true };     // [0]=左踝 [1]=右踝，独立启用
  double tauPeak = 112.0;                  // 单台电机标称峰值（负峰值取 -tauPeak）
  double tauContinuous = 20.0;             // 连续堵转参考，不进约束
  int mirrorRule = 1;                      // 1 = H1 镜像（右踝 = mirrorY(左踝)）；0 = 同侧对照
  bool useFeedbackInQp = false;            // C 组：把 PD 反馈项写进约束（仿射），false = B 组（只约束前馈）
  double singularityGuard = 1e-10;         // J 最小奇异值下限，低于判近奇异
  double pitchMin = -0.78;                 // 姿态有效域（URDF 限位，超出判越限）
  double pitchMax = 0.57;
  double rollLimit = 0.35;
  int numVars = 42;                        // QP 决策变量数
  int torqueCol0 = 30;                     // 关节力矩块首列 = generalizedCoordinatesNum + 3*numThreeDofContacts
  int dofPerLeg = 6;                       // 每腿自由度（踝俯仰/滚转 = 每腿第 4/5 个）
};

enum class AnkleValidity : int
{
  OK = 0,
  UNREACHABLE = 1,      // 逆解不满足式(3.26)
  NEAR_SINGULAR = 2,    // 最小奇异值低于 singularityGuard
  OUT_OF_LIMITS = 3,    // 姿态越出有效域
  NON_FINITE = 4,       // 姿态或映射含非有限值
  DISABLED = 5,         // 该侧未启用
};

struct AnkleSideState
{
  double pitch = 0.0, roll = 0.0;
  double cond2 = 0.0, minSingular = 0.0;
  Eigen::Matrix2d B = Eigen::Matrix2d::Identity();  // τ_m = B τ_a
  AnkleValidity validity = AnkleValidity::DISABLED;
  bool hasMapping = false;
  // 反馈感知约束（C 组）输入：τ_comp = τ_ff + PD0 + Γ·x_a（x_a 为 z 的关节加速度块）
  Eigen::Vector2d gamma = Eigen::Vector2d::Zero();  // Γ 对角：0.5·Kp·dt² + Kd·dt
  Eigen::Vector2d pd0 = Eigen::Vector2d::Zero();    // 求解前已知的 PD 部分（Kp(q_ref-q)+Kd(v_ref-q̇)）
  // 求解后回填（仅记录，不参与约束）
  double maxUtil = 0.0;      // max_i |τ_m,i| / tauPeak（按解换算）
  double maxResidual = 0.0;  // 该侧 4 行最大不等式残差 max(0, D z - f)
  double maxUtilComp = 0.0;  // 预测合成（前馈+PD）利用率，C 组记录
};

// 单侧 4 行装配：D (4×numVars) z <= f (4)。非零列只有 colPitch / colRoll。
// gamma/pd0 缺省为空 = B 组（只约束前馈）；给定后 = C 组：
//   τ_comp = B(S_τ + Γ S_a) z + B·PD0，约束 |τ_comp| ≤ tauPeak
//   非零列扩为 colPitch/colRoll（前馈）+ accColPitch/accColRoll（关节加速度块，列 = 6+关节序）
void assembleAnkleRows(const Eigen::Matrix2d& B, int colPitch, int colRoll, int accColPitch,
                       int accColRoll, int numVars, double tauMax, double tauMin,
                       Eigen::MatrixXd& D, Eigen::VectorXd& f,
                       const Eigen::Vector2d* gamma = nullptr, const Eigen::Vector2d* pd0 = nullptr);

// 双侧装配：返回 false 表示存在启用侧映射无效（调用方必须报错，不得静默放松或丢行）。
bool assembleAnkleMotorRows(const AnkleSideState side[2], const AnkleMotorConfig& cfg,
                            Eigen::MatrixXd& D, Eigen::VectorXd& f, int& rowsUsed);

// 每周期映射更新：姿态有效性检查 + B = J^{-T} 计算，结果写入 state。
void updateAnkleMapping(const ankle_mapping::ParallelAnkle& model, double pitch, double roll,
                        const AnkleMotorConfig& cfg, AnkleSideState& state);

}  // namespace humanoid
}  // namespace ocs2
