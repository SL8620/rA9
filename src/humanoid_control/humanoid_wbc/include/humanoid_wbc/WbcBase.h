//
// Created by qiayuan on 2022/7/1.
//

/********************************************************************************
Modified Copyright (c) 2023-2024, BridgeDP Robotics.Co.Ltd. All rights reserved.

For further information, contact: contact@bridgedp.com or visit our website
at www.bridgedp.com.
********************************************************************************/

#pragma once

#include "humanoid_wbc/Task.h"
#include "humanoid_wbc/AnkleMotorConstraint.h"

#include <ocs2_centroidal_model/PinocchioCentroidalDynamics.h>
#include <humanoid_interface/gait/MotionPhaseDefinition.h>
#include <ocs2_pinocchio_interface/PinocchioEndEffectorKinematics.h>
#include <ocs2_centroidal_model/CentroidalModelRbdConversions.h>


namespace ocs2
{
namespace humanoid
{
// using namespace ocs2;
// using namespace humanoid;

// Ax -b = w
// Dx - f <= v
// w -> 0, v -> 0

// Decision Variables: x = [\dot u^T, 3*F(3)^T, \tau^T]^T , \dot u in ocal frame
class WbcBase
{
  using Vector6 = Eigen::Matrix<scalar_t, 6, 1>;
  using Matrix6 = Eigen::Matrix<scalar_t, 6, 6>;
  using Matrix6x = Eigen::Matrix<scalar_t, 6, Eigen::Dynamic>;

public:
  WbcBase(const PinocchioInterface& pinocchioInterface, CentroidalModelInfo info,
          const PinocchioEndEffectorKinematics& eeKinematics);

  virtual void loadTasksSetting(const std::string& taskFile, bool verbose);

  virtual vector_t update(const vector_t& stateDesired, const vector_t& inputDesired, const vector_t& rbdStateMeasured,
                          size_t mode, scalar_t period);
  void setCmdBodyPosVel(const vector_t& cmd_body_pos, const vector_t& cmd_body_vel)
  {
    cmd_body_pos_ = cmd_body_pos;
    cmd_body_vel_ = cmd_body_vel;
  }

  void setEarlyLateContact(const std::array<contact_flag_t, 2>& early_late_contact)
  {
    earlyLatecontact_ = early_late_contact;
  }

  void setFootPosVelAccDesired(const std::array<vector_t, 3>& footPosVelAccDesired)
  {
    footPosVelAccDesired_ = footPosVelAccDesired;
  }
  void setJointAccDesired(const vector_t& jointAccDesired)
  {
    jointAccDesired_ = jointAccDesired;
  }
  void setKpKd(scalar_t swingKp, scalar_t swingKd)
  {
    swingKp_ = swingKp;
    swingKd_ = swingKd;
  }
  size_t getContactForceSize()
  {
    return contact_force_size_;
  }

  // 并联踝电机力矩约束（P2）：配置、逐周期映射状态与有效性
  const AnkleMotorConfig& ankleMotorConfig() const
  {
    return ankleCfg_;
  }
  const AnkleSideState* ankleSideState() const
  {
    return ankleSide_;
  }
  bool ankleConstraintEnabled() const
  {
    return ankleCfg_.enabled;
  }
  bool ankleMappingValid() const
  {
    return ankleMappingValid_;
  }

  // P2：QP 求解状态（逐周期记录，控制器侧发布 /wbc_qp_status）
  struct QpStatus
  {
    int returnCode = 0;          // qpOASES::init 返回码
    int nwsrUsed = 0;            // 工作集重算次数（qpOASES 实际用量）
    bool solved = false;
    bool fallbackOld = false;    // 复用上一周期解
    bool fallbackZero = false;   // 零输出兜底
    bool ankleRowsActive = false;
    bool ankleMappingInvalid = false;  // 映射失效（禁用静默放松/沿用失效映射）
    int constraintRows = 0;
    int numVars = 0;
    double maxIneqResidual = 0.0;  // 不等式行最大残差 max(0, D z - f)
    // P3：回退复检与试次终止
    int fallbackReason = 0;        // 0=正常 1=回退旧解(已复检) 2=旧解不可行→零 3=无旧解→零 4=映射失效→终止
    bool fallbackAccepted = false; // 旧解经当前约束集复检通过
    double oldSolIneqResidual = 0.0;
    double oldSolEqResidual = 0.0;
    int cycleId = 0;               // 控制周期编号（等效关联标识）
  };
  const QpStatus& qpStatus() const
  {
    return qpStatus_;
  }

  // P3：映射失效 → 终止当前试次（控制器侧发布 /wbc_abort 并关停）
  bool abortRequested() const
  {
    return abortRequested_;
  }
  int abortReason() const
  {
    return abortReason_;
  }

protected:
  void updateMeasured(const vector_t& rbdStateMeasured);
  void updateDesired(const vector_t& stateDesired, const vector_t& inputDesired);

  size_t getNumDecisionVars() const
  {
    return numDecisionVars_;
  }

  Task formulateFloatingBaseEomTask();
  Task formulateTorqueLimitsTask();
  Task formulateAnkleMotorLimitsTask();  // P2：构型相关并联踝电机力矩硬约束（8 行）
  void updateAnkleMappingState(const vector_t& stateDesired, const vector_t& inputDesired,
                               scalar_t period);  // 每周期更新映射/有效性/PD 反馈项（C 组）
  Task formulateNoContactMotionTask();
  Task formulateFrictionConeTask();
  Task formulateBaseAngularMotionTask();
  Task formulateBaseAccelTask(const vector_t& stateDesired, const vector_t& inputDesired, scalar_t period);
  Task formulateSwingLegTask();
  Task formulateContactForceTask(const vector_t& inputDesired) const;

  void compensateFriction(vector_t& x);

  size_t numDecisionVars_;
  PinocchioInterface pinocchioInterfaceMeasured_, pinocchioInterfaceDesired_;
  CentroidalModelInfo info_;

  std::unique_ptr<PinocchioEndEffectorKinematics> eeKinematics_;
  CentroidalModelPinocchioMapping mapping_;
  CentroidalModelRbdConversions rbdConversions_;

  vector_t qMeasured_, vMeasured_, inputLast_;
  matrix_t j_, dj_;
  Matrix6x base_j_, base_dj_;
  contact_flag_t contactFlag_{};
  size_t numContacts_{};

  vector_t torqueLimits_;
  scalar_t frictionCoeff_{}, swingKp_{}, swingKd_{};
  scalar_t baseHeightKp_{}, baseHeightKd_{};
  scalar_t baseAngularKp_{}, baseAngularKd_{};

  vector_t cmd_body_pos_;
  vector_t cmd_body_vel_;
  scalar_t com_kp_{}, com_kd_{};
  Vector6 basePoseDes_, baseVelocityDes_, baseAccelerationDes_;

  std::array<contact_flag_t, 2> earlyLatecontact_;

  std::vector<vector3_t> footPosDesired_, footVelDesired_;
  std::array<vector_t, 3> footPosVelAccDesired_;

  vector_t jointAccDesired_;
  size_t contact_force_size_ = 0;
  scalar_t contactForceFilter_ = 0.5;

  // P2 并联踝电机力矩约束
  AnkleMotorConfig ankleCfg_;
  ankle_mapping::ParallelAnkle ankleLeft_, ankleRight_;
  AnkleSideState ankleSide_[2];
  bool ankleMappingValid_ = false;
  QpStatus qpStatus_;
  bool abortRequested_ = false;
  int abortReason_ = 0;
  vector_t kpGains_, kdGains_, jointPosBias_;  // PD 增益与零位偏置（与控制器同源 task_.info）
  scalar_t period_ = 0.002;                    // 本周期控制周期（posDes/velDes 积分同用）
};

}  // namespace humanoid
}  // namespace ocs2
