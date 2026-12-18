//
// Created by qiayuan on 2022/7/1.
//

// some ref: https://github.com/skywoodsz/qm_control

/********************************************************************************
Modified Copyright (c) 2023-2024, BridgeDP Robotics.Co.Ltd. All rights reserved.

For further information, contact: contact@bridgedp.com or visit our website
at www.bridgedp.com.
********************************************************************************/

#include <pinocchio/fwd.hpp>  // forward declarations must be included first.

#include "humanoid_wbc/WbcBase.h"

#include <ocs2_centroidal_model/AccessHelperFunctions.h>
#include <ocs2_centroidal_model/ModelHelperFunctions.h>
#include <pinocchio/algorithm/centroidal.hpp>
#include <pinocchio/algorithm/crba.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/rnea.hpp>
#include <utility>

namespace ocs2
{
namespace humanoid
{
WbcBase::WbcBase(const PinocchioInterface& pinocchioInterface, CentroidalModelInfo info,
                 const PinocchioEndEffectorKinematics& eeKinematics)
  : pinocchioInterfaceMeasured_(pinocchioInterface)
  , pinocchioInterfaceDesired_(pinocchioInterface)
  , info_(std::move(info))
  , mapping_(info_)
  , inputLast_(vector_t::Zero(info_.inputDim))
  , eeKinematics_(eeKinematics.clone())
  , rbdConversions_(pinocchioInterface, info_)
  , ankleLeft_(ankle_mapping::ParallelAnkle::leftNominal())
  , ankleRight_(ankle_mapping::ParallelAnkle::mirrorY(ankle_mapping::ParallelAnkle::leftNominal()))
{
  // linear force, plus angular force
  contact_force_size_ = 3 * info_.numThreeDofContacts;
  numDecisionVars_ = info_.generalizedCoordinatesNum + contact_force_size_ + info_.actuatedDofNum;  // 18+3*4+12=42
  qMeasured_ = vector_t(info_.generalizedCoordinatesNum);
  vMeasured_ = vector_t(info_.generalizedCoordinatesNum);
  cmd_body_pos_.resize(6);
  cmd_body_pos_.setZero();
  cmd_body_vel_.resize(6);
  cmd_body_vel_.setZero();
  earlyLatecontact_[0].fill(false);
  earlyLatecontact_[1].fill(false);
}

vector_t WbcBase::update(const vector_t& stateDesired, const vector_t& inputDesired, const vector_t& rbdStateMeasured,
                         size_t mode, scalar_t period)
{
  contactFlag_ = modeNumber2StanceLeg(mode);
  numContacts_ = 0;
  for (bool flag : contactFlag_)
  {
    if (flag)
    {
      numContacts_++;
    }
  }

  updateMeasured(rbdStateMeasured);
  updateDesired(stateDesired, inputDesired);
  updateAnkleMappingState(stateDesired, inputDesired, period);

  return {};
}

void WbcBase::updateMeasured(const vector_t& rbdStateMeasured)
{
  qMeasured_.head<3>() = rbdStateMeasured.segment<3>(3);  // xyz linaer pos
  qMeasured_.segment<3>(3) = rbdStateMeasured.head<3>();
  qMeasured_.tail(info_.actuatedDofNum) = rbdStateMeasured.segment(6, info_.actuatedDofNum);
  vMeasured_.head<3>() = rbdStateMeasured.segment<3>(info_.generalizedCoordinatesNum + 3);
  vMeasured_.segment<3>(3) = getEulerAnglesZyxDerivativesFromGlobalAngularVelocity<scalar_t>(
      qMeasured_.segment<3>(3), rbdStateMeasured.segment<3>(info_.generalizedCoordinatesNum));
  vMeasured_.tail(info_.actuatedDofNum) =
      rbdStateMeasured.segment(info_.generalizedCoordinatesNum + 6, info_.actuatedDofNum);

  const auto& model = pinocchioInterfaceMeasured_.getModel();
  auto& data = pinocchioInterfaceMeasured_.getData();

  // For floating base EoM task
  pinocchio::forwardKinematics(model, data, qMeasured_, vMeasured_);
  pinocchio::computeJointJacobians(model, data);
  pinocchio::updateFramePlacements(model, data);
  pinocchio::crba(model, data, qMeasured_);
  data.M.triangularView<Eigen::StrictlyLower>() = data.M.transpose().triangularView<Eigen::StrictlyLower>();
  pinocchio::nonLinearEffects(model, data, qMeasured_, vMeasured_);
  j_ = matrix_t(3 * info_.numThreeDofContacts, info_.generalizedCoordinatesNum);
  for (size_t i = 0; i < info_.numThreeDofContacts; ++i)
  {
    Eigen::Matrix<scalar_t, 6, Eigen::Dynamic> jac;
    jac.setZero(6, info_.generalizedCoordinatesNum);
    pinocchio::getFrameJacobian(model, data, info_.endEffectorFrameIndices[i], pinocchio::LOCAL_WORLD_ALIGNED, jac);
    j_.block(3 * i, 0, 3, info_.generalizedCoordinatesNum) = jac.template topRows<3>();
  }

  pinocchio::computeJointJacobiansTimeVariation(model, data, qMeasured_, vMeasured_);
  dj_ = matrix_t(3 * info_.numThreeDofContacts, info_.generalizedCoordinatesNum);
  for (size_t i = 0; i < info_.numThreeDofContacts; ++i)
  {
    Eigen::Matrix<scalar_t, 6, Eigen::Dynamic> jac;
    jac.setZero(6, info_.generalizedCoordinatesNum);
    pinocchio::getFrameJacobianTimeVariation(model, data, info_.endEffectorFrameIndices[i],
                                             pinocchio::LOCAL_WORLD_ALIGNED, jac);
    dj_.block(3 * i, 0, 3, info_.generalizedCoordinatesNum) = jac.template topRows<3>();
  }

  // For base motion tracking task
  base_j_.setZero(6, info_.generalizedCoordinatesNum);
  base_dj_.setZero(6, info_.generalizedCoordinatesNum);
  pinocchio::getFrameJacobian(model, data, model.getBodyId("dummy_link"), pinocchio::LOCAL_WORLD_ALIGNED, base_j_);
  pinocchio::getFrameJacobianTimeVariation(model, data, model.getBodyId("dummy_link"), pinocchio::LOCAL_WORLD_ALIGNED,
                                           base_dj_);
}

void WbcBase::updateDesired(const vector_t& stateDesired, const vector_t& inputDesired)
{
  const auto& model = pinocchioInterfaceDesired_.getModel();
  auto& data = pinocchioInterfaceDesired_.getData();

  mapping_.setPinocchioInterface(pinocchioInterfaceDesired_);
  const auto qDesired = mapping_.getPinocchioJointPosition(stateDesired);
  pinocchio::forwardKinematics(model, data, qDesired);
  pinocchio::computeJointJacobians(model, data, qDesired);
  pinocchio::updateFramePlacements(model, data);
  updateCentroidalDynamics(pinocchioInterfaceDesired_, info_, qDesired);
  const vector_t vDesired = mapping_.getPinocchioJointVelocity(stateDesired, inputDesired);
  pinocchio::forwardKinematics(model, data, qDesired, vDesired);

  const vector_t jointAccelerations = vector_t::Zero(info_.actuatedDofNum);
  rbdConversions_.computeBaseKinematicsFromCentroidalModel(stateDesired, inputDesired, jointAccelerations, basePoseDes_,
                                                           baseVelocityDes_, baseAccelerationDes_);
}

Task WbcBase::formulateFloatingBaseEomTask()
{
  auto& data = pinocchioInterfaceMeasured_.getData();
  matrix_t s(info_.actuatedDofNum, info_.generalizedCoordinatesNum);
  s.block(0, 0, info_.actuatedDofNum, 6).setZero();
  s.block(0, 6, info_.actuatedDofNum, info_.actuatedDofNum).setIdentity();
  matrix_t a = (matrix_t(info_.generalizedCoordinatesNum, numDecisionVars_) << data.M, -j_.transpose(), -s.transpose())
                   .finished();  
  vector_t b = -data.nle;        

  return { a, b, matrix_t(), vector_t() };
}

Task WbcBase::formulateTorqueLimitsTask()
{
  matrix_t d(2 * info_.actuatedDofNum, numDecisionVars_);
  d.setZero();
  matrix_t i = matrix_t::Identity(info_.actuatedDofNum, info_.actuatedDofNum);
  d.block(0, info_.generalizedCoordinatesNum + 3 * info_.numThreeDofContacts, info_.actuatedDofNum,
          info_.actuatedDofNum) = i;
  d.block(info_.actuatedDofNum, info_.generalizedCoordinatesNum + 3 * info_.numThreeDofContacts, info_.actuatedDofNum,
          info_.actuatedDofNum) = -i;
  vector_t f(2 * info_.actuatedDofNum);
  const int dofPerLeg = info_.actuatedDofNum / 2;
  for (size_t l = 0; l < 2 * info_.actuatedDofNum / dofPerLeg; ++l)
  {
    f.segment(dofPerLeg * l, dofPerLeg) = torqueLimits_;
  }
  return { matrix_t(), vector_t(), d, f };
}

void WbcBase::updateAnkleMappingState(const vector_t& stateDesired, const vector_t& inputDesired,
                                     scalar_t period)
{
  if (period > 0.0)
  {
    period_ = period;
  }
  // 实测踝等效角（控制模型轴序：俯仰、滚转），qMeasured_ = [基座(6), 关节(12)]
  const int dofPerLeg = ankleCfg_.dofPerLeg;
  const vector_t joints = qMeasured_.tail(info_.actuatedDofNum);
  const vector_t jointsVel = vMeasured_.tail(info_.actuatedDofNum);
  ankleMappingValid_ = true;
  if (!ankleCfg_.enabled)
  {
    for (int s = 0; s < 2; ++s)
    {
      ankleSide_[s].hasMapping = false;
      ankleSide_[s].validity = AnkleValidity::DISABLED;
    }
    ankleMappingValid_ = true;  // 未启用不构成失效
    return;
  }

  // P3 C 组：PD 反馈项的仿射分解
  //   posDes = q_ref + 0.5·x_a·dt² + bias, velDes = v_ref + x_a·dt（humanoidController）
  //   PD = Kp⊙(posDes-q) + Kd⊙(velDes-q̇) = PD0 + Γ·x_a
  //   PD0 = Kp⊙(q_ref+bias-q) + Kd⊙(v_ref-q̇)（求解前已知），Γ = diag(0.5Kp·dt² + Kd·dt)
  const vector_t qRefBase = centroidal_model::getJointAngles(stateDesired, info_);
  const vector_t vRef = centroidal_model::getJointVelocities(inputDesired, info_);
  if (qRefBase.size() != jointPosBias_.size())
  {
    throw std::runtime_error("[WbcBase] getJointAngles 尺寸与 jointPosBias_ 不符");
  }
  const vector_t qRef = qRefBase + jointPosBias_;

  for (int s = 0; s < 2; ++s)
  {
    const double pitch = joints[s * dofPerLeg + 4];
    const double roll = joints[s * dofPerLeg + 5];
    const ankle_mapping::ParallelAnkle& model = (s == 0) ? ankleLeft_ : ankleRight_;
    updateAnkleMapping(model, pitch, roll, ankleCfg_, ankleSide_[s]);
    ankleMappingValid_ = ankleMappingValid_ && ankleSide_[s].hasMapping;
    for (int k = 0; k < 2; ++k)
    {
      const int i = s * dofPerLeg + 4 + k;
      ankleSide_[s].gamma(k) = 0.5 * kpGains_(i) * period_ * period_ + kdGains_(i) * period_;
      ankleSide_[s].pd0(k) = kpGains_(i) * (qRef(i) - joints(i)) + kdGains_(i) * (vRef(i) - jointsVel(i));
    }
    if (!ankleSide_[s].hasMapping && ankleCfg_.enableSide[s])
    {
      // 映射失效：终止当前试次（原因码 = validity），禁静默继续
      abortRequested_ = true;
      abortReason_ = static_cast<int>(ankleSide_[s].validity);
    }
  }
}

Task WbcBase::formulateAnkleMotorLimitsTask()
{
  // 每侧 4 行：[B S; -B S] z <= [tauMax; -tauMin]，行序（短杆, 长杆）
  Eigen::MatrixXd d;
  Eigen::VectorXd f;
  int rowsUsed = 0;
  if (!assembleAnkleMotorRows(ankleSide_, ankleCfg_, d, f, rowsUsed))
  {
    // 映射失效：不产生约束行（WeightedWbc::update 按 ankleMappingValid() 显式处置，不静默放松）
    return { matrix_t(), vector_t(), matrix_t(), vector_t() };
  }
  return { matrix_t(), vector_t(), d, f };
}

Task WbcBase::formulateNoContactMotionTask()
{
  matrix_t a(3 * numContacts_, numDecisionVars_);
  vector_t b(a.rows());

  a.setZero();
  b.setZero();
  size_t j = 0;
  for (size_t i = 0; i < info_.numThreeDofContacts; i++)
  {
    if (contactFlag_[i])
    {
      a.block(3 * j, 0, 3, info_.generalizedCoordinatesNum) = j_.block(3 * i, 0, 3, info_.generalizedCoordinatesNum);
      b.segment(3 * j, 3) = -dj_.block(3 * i, 0, 3, info_.generalizedCoordinatesNum) * vMeasured_;
      j++;
    }
  }

  return { a, b, matrix_t(), vector_t() };
}

Task WbcBase::formulateFrictionConeTask()
{
  matrix_t a(3 * (info_.numThreeDofContacts - numContacts_), numDecisionVars_);
  a.setZero();
  size_t j = 0;
  for (size_t i = 0; i < info_.numThreeDofContacts; ++i)
  {
    if (!contactFlag_[i])
    {
      a.block(3 * j++, info_.generalizedCoordinatesNum + 3 * i, 3, 3) = matrix_t::Identity(3, 3);
    }
  }
  vector_t b(a.rows());
  b.setZero();

  matrix_t frictionPyramic(5, 3);  // clang-format off
  frictionPyramic << 0, 0, -1,
                     1, 0, -frictionCoeff_,
                    -1, 0, -frictionCoeff_,
                     0, 1, -frictionCoeff_,
                     0,-1, -frictionCoeff_;  // clang-format on

  matrix_t d(5 * numContacts_ + 3 * (info_.numThreeDofContacts - numContacts_), numDecisionVars_);
  d.setZero();
  j = 0;
  for (size_t i = 0; i < info_.numThreeDofContacts; ++i)
  {
    if (contactFlag_[i])
    {
      d.block(5 * j++, info_.generalizedCoordinatesNum + 3 * i, 5, 3) = frictionPyramic;
    }
  }
  vector_t f = Eigen::VectorXd::Zero(d.rows());

  return { a, b, d, f };
}

// Tracking base angular motion task
Task WbcBase::formulateBaseAngularMotionTask()
{
  matrix_t a(3, numDecisionVars_);
  vector_t b(a.rows());

  a.setZero();
  b.setZero();

  a.block(0, 0, 3, info_.generalizedCoordinatesNum) = base_j_.block(3, 0, 3, info_.generalizedCoordinatesNum);

  vector3_t eulerAngles = qMeasured_.segment<3>(3);

  // from derivative euler to angular
  vector3_t vMeasuredGlobal =
      getGlobalAngularVelocityFromEulerAnglesZyxDerivatives<scalar_t>(eulerAngles, vMeasured_.segment<3>(3));
  vector3_t vDesiredGlobal = baseVelocityDes_.tail<3>();

  // from euler to rotation
  vector3_t eulerAnglesDesired = basePoseDes_.tail<3>();
  matrix3_t rotationBaseMeasuredToWorld = getRotationMatrixFromZyxEulerAngles<scalar_t>(eulerAngles);
  matrix3_t rotationBaseReferenceToWorld = getRotationMatrixFromZyxEulerAngles<scalar_t>(eulerAnglesDesired);

  vector3_t error = rotationErrorInWorld<scalar_t>(rotationBaseReferenceToWorld, rotationBaseMeasuredToWorld);

  // desired acc
  vector3_t accDesired = baseAccelerationDes_.tail<3>();

  b = accDesired + baseAngularKp_ * error + baseAngularKd_ * (vDesiredGlobal - vMeasuredGlobal) -
      base_dj_.block(3, 0, 3, info_.generalizedCoordinatesNum) * vMeasured_;

  return { a, b, matrix_t(), vector_t() };
}

Task WbcBase::formulateBaseAccelTask(const vector_t& stateDesired, const vector_t& inputDesired, scalar_t period)
{
  return formulateBaseAngularMotionTask();
}

Task WbcBase::formulateSwingLegTask()
{
  eeKinematics_->setPinocchioInterface(pinocchioInterfaceMeasured_);
  std::vector<vector3_t> posMeasured = eeKinematics_->getPosition(vector_t());
  std::vector<vector3_t> velMeasured = eeKinematics_->getVelocity(vector_t(), vector_t());
  eeKinematics_->setPinocchioInterface(pinocchioInterfaceDesired_);
  std::vector<vector3_t> posDesired = eeKinematics_->getPosition(vector_t());
  std::vector<vector3_t> velDesired = eeKinematics_->getVelocity(vector_t(), vector_t());

  matrix_t a(3 * (info_.numThreeDofContacts - numContacts_), numDecisionVars_);
  vector_t b(a.rows());
  a.setZero();
  b.setZero();
  size_t j = 0;
  for (size_t i = 0; i < info_.numThreeDofContacts; ++i)
  {
    if (!contactFlag_[i])
    {
      vector3_t accel = swingKp_ * (posDesired[i] - posMeasured[i]) + swingKd_ * (velDesired[i] - velMeasured[i]);
      a.block(3 * j, 0, 3, info_.generalizedCoordinatesNum) = j_.block(3 * i, 0, 3, info_.generalizedCoordinatesNum);
      b.segment(3 * j, 3) = accel - dj_.block(3 * i, 0, 3, info_.generalizedCoordinatesNum) * vMeasured_;
      j++;
    }
  }

  return { a, b, matrix_t(), vector_t() };
}

Task WbcBase::formulateContactForceTask(const vector_t& inputDesired) const
{
  static vector_t contact_filted = inputDesired.head(contact_force_size_);
  matrix_t a(3 * info_.numThreeDofContacts, numDecisionVars_);
  vector_t b(a.rows());
  a.setZero();

  for (size_t i = 0; i < info_.numThreeDofContacts; ++i)
  {
    a.block(3 * i, info_.generalizedCoordinatesNum + 3 * i, 3, 3) = matrix_t::Identity(3, 3);
  }
  contact_filted = contact_filted * contactForceFilter_ + inputDesired.head(a.rows()) * (1 - contactForceFilter_);
  b = contact_filted;

  return { a, b, matrix_t(), vector_t() };
}

void WbcBase::compensateFriction(vector_t& x)
{
  vector_t coulomb_friction(info_.actuatedDofNum);
  vector_t joint_v = vMeasured_.tail(info_.actuatedDofNum);
  for (int i = 0; i < info_.actuatedDofNum; i++)
  {
    const int sgn = (joint_v[i] > 0) - (joint_v[i] < 0);
    coulomb_friction[i] = (abs(joint_v[i]) > 0.001) ? (sgn * 0.2) : 0;
  }
  x.tail(12) = x.tail(12) + coulomb_friction;
}

void WbcBase::loadTasksSetting(const std::string& taskFile, bool verbose)
{
  // Load task file
  torqueLimits_ = vector_t(info_.actuatedDofNum / 2);
  loadData::loadEigenMatrix(taskFile, "torqueLimitsTask", torqueLimits_);
  if (verbose)
  {
    std::cerr << "\n #### Torque Limits Task:";
    std::cerr << "\n #### =============================================================================\n";
    std::cerr << "\n #### motor1, motor2, motor3, motor4, motor5, motor6: " << torqueLimits_.transpose() << "\n";
    std::cerr << " #### =============================================================================\n";
  }
  boost::property_tree::ptree pt;
  boost::property_tree::read_info(taskFile, pt);
  std::string prefix = "frictionConeTask.";
  if (verbose)
  {
    std::cerr << "\n #### Friction Cone Task:";
    std::cerr << "\n #### =============================================================================\n";
  }
  loadData::loadPtreeValue(pt, frictionCoeff_, prefix + "frictionCoefficient", verbose);
  if (verbose)
  {
    std::cerr << " #### =============================================================================\n";
  }
  prefix = "swingLegTask.";
  if (verbose)
  {
    std::cerr << "\n #### Swing Leg Task:";
    std::cerr << "\n #### =============================================================================\n";
  }
  loadData::loadPtreeValue(pt, swingKp_, prefix + "kp", verbose);
  loadData::loadPtreeValue(pt, swingKd_, prefix + "kd", verbose);

  prefix = "baseAngularTask.";
  if (verbose)
  {
    std::cerr << "\n #### Base Angular Task:";
    std::cerr << "\n #### =============================================================================\n";
  }
  loadData::loadPtreeValue(pt, baseAngularKp_, prefix + "kp", verbose);
  loadData::loadPtreeValue(pt, baseAngularKd_, prefix + "kd", verbose);

  loadData::loadPtreeValue(pt, contactForceFilter_, "contactForceFilter", verbose);

  // P2 并联踝电机力矩约束：缺省关闭（= 原控制器）。缺失键一律取默认值，旧配置文件可直接运行。
  {
    const std::string ap = "ankleMotorConstraint.";
    ankleCfg_.enabled = pt.get<bool>(ap + "enabled", ankleCfg_.enabled);
    ankleCfg_.enableSide[0] = pt.get<bool>(ap + "enableLeft", ankleCfg_.enableSide[0]);
    ankleCfg_.enableSide[1] = pt.get<bool>(ap + "enableRight", ankleCfg_.enableSide[1]);
    ankleCfg_.tauPeak = pt.get<double>(ap + "tauPeak", ankleCfg_.tauPeak);
    ankleCfg_.tauContinuous = pt.get<double>(ap + "tauContinuous", ankleCfg_.tauContinuous);
    ankleCfg_.mirrorRule = pt.get<int>(ap + "mirrorRule", ankleCfg_.mirrorRule);
    ankleCfg_.useFeedbackInQp = pt.get<bool>(ap + "useFeedbackInQp", ankleCfg_.useFeedbackInQp);
    ankleCfg_.singularityGuard = pt.get<double>(ap + "singularityGuard", ankleCfg_.singularityGuard);
    ankleCfg_.pitchMin = pt.get<double>(ap + "pitchMin", ankleCfg_.pitchMin);
    ankleCfg_.pitchMax = pt.get<double>(ap + "pitchMax", ankleCfg_.pitchMax);
    ankleCfg_.rollLimit = pt.get<double>(ap + "rollLimit", ankleCfg_.rollLimit);
    ankleCfg_.numVars = static_cast<int>(numDecisionVars_);
    ankleCfg_.torqueCol0 = static_cast<int>(info_.generalizedCoordinatesNum + 3 * info_.numThreeDofContacts);
    ankleCfg_.dofPerLeg = static_cast<int>(info_.actuatedDofNum / 2);
  }
  // P3：PD 增益与零位偏置（与 humanoidController 同源同键，保证预测反馈一致）
  // loadEigenMatrix 按已给尺寸就地填充，必须先定维 12；读失败或尺寸不符即报错退出，禁止静默降级。
  kpGains_ = vector_t(info_.actuatedDofNum);
  kdGains_ = vector_t(info_.actuatedDofNum);
  jointPosBias_ = vector_t(info_.actuatedDofNum);
  loadData::loadEigenMatrix(taskFile, "KpGains", kpGains_);
  loadData::loadEigenMatrix(taskFile, "KdGains", kdGains_);
  loadData::loadEigenMatrix(taskFile, "joint_pos_bias", jointPosBias_);
  if (kpGains_.size() != static_cast<int>(info_.actuatedDofNum) ||
      kdGains_.size() != static_cast<int>(info_.actuatedDofNum) ||
      jointPosBias_.size() != static_cast<int>(info_.actuatedDofNum))
  {
    throw std::runtime_error("[WbcBase] KpGains/KdGains/joint_pos_bias 尺寸与 actuatedDofNum 不符");
  }

  // 右踝模型按镜像规则装配：1 = H1 镜像（工单指定），0 = 同侧对照（仅诊断用）
  ankleLeft_ = ankle_mapping::ParallelAnkle::leftNominal();
  ankleRight_ = (ankleCfg_.mirrorRule == 1) ? ankle_mapping::ParallelAnkle::mirrorY(ankleLeft_)
                                           : ankle_mapping::ParallelAnkle::sameHanded(ankleLeft_);
  if (verbose)
  {
    std::cerr << "\n #### Ankle Motor Constraint: enabled=" << ankleCfg_.enabled
              << " useFeedbackInQp=" << ankleCfg_.useFeedbackInQp
              << " enableLeft=" << ankleCfg_.enableSide[0] << " enableRight=" << ankleCfg_.enableSide[1]
              << " tauPeak=" << ankleCfg_.tauPeak << " mirrorRule=" << ankleCfg_.mirrorRule
              << " singularityGuard=" << ankleCfg_.singularityGuard
              << " poseDomain=[" << ankleCfg_.pitchMin << "," << ankleCfg_.pitchMax << "]x[+-"
              << ankleCfg_.rollLimit << "]";
    std::cerr << "\n #### torqueCol0=" << ankleCfg_.torqueCol0 << " dofPerLeg=" << ankleCfg_.dofPerLeg
              << " (踝列 " << ankleCfg_.torqueCol0 + 4 << "/" << ankleCfg_.torqueCol0 + 5 << " 左, "
              << ankleCfg_.torqueCol0 + ankleCfg_.dofPerLeg + 4 << "/"
              << ankleCfg_.torqueCol0 + ankleCfg_.dofPerLeg + 5 << " 右)";
    std::cerr << "\n #### =============================================================================\n";
  }
}

}  // namespace humanoid
}  // namespace ocs2
