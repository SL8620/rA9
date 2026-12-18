//
// Created by qiayuan on 22-12-23.
//

/********************************************************************************
Modified Copyright (c) 2023-2024, BridgeDP Robotics.Co.Ltd. All rights reserved.

For further information, contact: contact@bridgedp.com or visit our website
at www.bridgedp.com.
********************************************************************************/

#include "humanoid_wbc/WeightedWbc.h"

#include <qpOASES.hpp>


namespace ocs2
{
namespace humanoid
{
vector_t WeightedWbc::update(const vector_t& stateDesired, const vector_t& inputDesired,
                             const vector_t& rbdStateMeasured, size_t mode, scalar_t period)
{
  WbcBase::update(stateDesired, inputDesired, rbdStateMeasured, mode, period);

  // P2：映射失效（不可达/近奇异/越限/非有限值）时显式失败 —— 不静默放松约束、不沿用失效映射。
  // 处置：清空旧解并返回零向量（安全兜底），状态写入 qpStatus_ 由控制器发布记录。
  qpStatus_ = QpStatus();
  qpStatus_.cycleId = ++cycleId_;
  qpStatus_.ankleRowsActive = ankleConstraintEnabled();
  qpStatus_.numVars = static_cast<int>(getNumDecisionVars());
  if (ankleConstraintEnabled() && !ankleMappingValid())
  {
    // P3：映射失效 → 终止当前试次（WbcBase::updateAnkleMappingState 已置 abortRequested_）
    qpStatus_.ankleMappingInvalid = true;
    qpStatus_.fallbackZero = true;
    qpStatus_.fallbackReason = 4;
    last_qpSol = vector_t();
    return vector_t::Zero(getNumDecisionVars());
  }

  // Constraints
  Task constraints = formulateConstraints();
  size_t numConstraints = constraints.b_.size() + constraints.f_.size();

  Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor> A(numConstraints, getNumDecisionVars());
  vector_t lbA(numConstraints), ubA(numConstraints);  // clang-format off
  A << constraints.a_,
       constraints.d_;

  lbA << constraints.b_,
         -qpOASES::INFTY * vector_t::Ones(constraints.f_.size());
  ubA << constraints.b_,
         constraints.f_;  // clang-format on

  // Cost
  Task weighedTask = formulateWeightedTasks(stateDesired, inputDesired, period);
  Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor> H =
      weighedTask.a_.transpose() * weighedTask.a_;
  vector_t g = -weighedTask.a_.transpose() * weighedTask.b_;

  // Solve
  auto qpProblem = qpOASES::QProblem(getNumDecisionVars(), numConstraints);
  qpOASES::Options options;
  options.setToMPC();
  options.printLevel = qpOASES::PL_NONE;
  #ifdef DEBUG
  options.printLevel = qpOASES::PL_LOW;
  #endif
  options.enableEqualities = qpOASES::BT_TRUE;
  qpProblem.setOptions(options);
  int nWsr = 20;

  // P2：记录 QP 返回码与工作集重算次数（nWsr 为 in/out，qpOASES 会回写实际用量）
  const int retCode = qpProblem.init(H.data(), g.data(), A.data(), nullptr, nullptr, lbA.data(), ubA.data(), nWsr);
  qpStatus_.returnCode = retCode;
  qpStatus_.nwsrUsed = nWsr;
  qpStatus_.constraintRows = static_cast<int>(numConstraints);
  vector_t qpSol(getNumDecisionVars());
  qpSol.setZero();

  // 必须先判断求解是否成功，再读取解；失败时 qpSol 内容未定义，不能直接下发
  // 注意 qpOASES::SUCCESSFUL_RETURN == 0，不能把 getPrimalSolution 的返回值直接当 bool 用
  bool solved = qpProblem.isSolved() && (qpProblem.getPrimalSolution(qpSol.data()) == qpOASES::SUCCESSFUL_RETURN);
  qpStatus_.solved = solved && qpSol.allFinite();

  if (!solved || !qpSol.allFinite())
  {
    #ifdef DEBUG
    std::cout << "ERROR: WeightWBC Not Solved!!!" << std::endl;
    #endif
    if (last_qpSol.size() > 0)
    {
      // P3：按当前姿态与当前约束集合复检旧解，通过才接受；否则拒绝并零输出
      const vector_t ineqOld = constraints.d_ * last_qpSol - constraints.f_;
      const vector_t eqOld = constraints.a_ * last_qpSol - constraints.b_;
      qpStatus_.oldSolIneqResidual = ineqOld.size() > 0 ? std::max(0.0, static_cast<double>(ineqOld.maxCoeff())) : 0.0;
      qpStatus_.oldSolEqResidual = eqOld.size() > 0 ? static_cast<double>(eqOld.cwiseAbs().maxCoeff()) : 0.0;
      // 等式（浮基动力学）残差取相对容差：b 向量自然量级 ~1e2~1e3，绝对 1e-3 无意义；
      // 判据 = 不等式 ≤1e-6（约束集，硬）且 等式 ≤1e-3×max(1,‖b‖_inf)（动力学一致性，相对）。
      const double eqTol =
          1e-3 * std::max(1.0, constraints.b_.size() > 0 ? static_cast<double>(constraints.b_.cwiseAbs().maxCoeff()) : 1.0);
      const bool oldFeasible = last_qpSol.allFinite() && qpStatus_.oldSolIneqResidual <= 1e-6 &&
                               qpStatus_.oldSolEqResidual <= eqTol;
      if (oldFeasible)
      {
        qpSol = last_qpSol;  // 回退接受：旧解经复检满足当前约束
        qpStatus_.fallbackOld = true;
        qpStatus_.fallbackAccepted = true;
        qpStatus_.fallbackReason = 1;
      }
      else
      {
        qpSol.setZero();  // 回退拒绝：旧解不满足当前约束，零输出兜底
        qpStatus_.fallbackZero = true;
        qpStatus_.fallbackReason = 2;
      }
    }
    else
    {
      qpSol.setZero();  // 首次求解即失败：返回零力矩（安全兜底），由控制器侧检测并报警
      qpStatus_.fallbackZero = true;
      qpStatus_.fallbackReason = 3;
    }
  }

  // P2：不等式残差 + 并联踝电机侧利用率/残差（按当前解换算，仅记录）
  if (constraints.f_.size() > 0 && qpSol.allFinite())
  {
    const vector_t ineq = constraints.d_ * qpSol - constraints.f_;
    qpStatus_.maxIneqResidual = std::max(0.0, static_cast<double>(ineq.maxCoeff()));
  }
  const int torqueCol0 = ankleCfg_.torqueCol0;
  for (int s = 0; s < 2; ++s)
  {
    AnkleSideState& side = ankleSide_[s];
    side.maxUtil = 0.0;
    side.maxResidual = 0.0;
    if (!side.hasMapping)
    {
      continue;
    }
    const int colPitch = torqueCol0 + s * ankleCfg_.dofPerLeg + 4;
    const int colRoll = torqueCol0 + s * ankleCfg_.dofPerLeg + 5;
    const Eigen::Vector2d tauA(qpSol(colPitch), qpSol(colRoll));
    const Eigen::Vector2d tauM = side.B * tauA;
    side.maxUtil = std::max(std::abs(tauM(0)), std::abs(tauM(1))) / ankleCfg_.tauPeak;
    // P3：预测合成利用率（前馈 + PD0 + Γ·x_a，控制器口径）
    {
      const Eigen::Vector2d xA(qpSol(6 + s * ankleCfg_.dofPerLeg + 4), qpSol(6 + s * ankleCfg_.dofPerLeg + 5));
      const Eigen::Vector2d tauComp = side.B * (tauA + side.pd0 + side.gamma.cwiseProduct(xA));
      side.maxUtilComp = std::max(std::abs(tauComp(0)), std::abs(tauComp(1))) / ankleCfg_.tauPeak;
    }
    Eigen::MatrixXd d;
    Eigen::VectorXd f;
    const int accColPitch = 6 + s * ankleCfg_.dofPerLeg + 4;
    const int accColRoll = 6 + s * ankleCfg_.dofPerLeg + 5;
    if (ankleCfg_.useFeedbackInQp)
    {
      assembleAnkleRows(side.B, colPitch, colRoll, accColPitch, accColRoll,
                        static_cast<int>(getNumDecisionVars()), ankleCfg_.tauPeak, -ankleCfg_.tauPeak,
                        d, f, &side.gamma, &side.pd0);
    }
    else
    {
      assembleAnkleRows(side.B, colPitch, colRoll, accColPitch, accColRoll,
                        static_cast<int>(getNumDecisionVars()), ankleCfg_.tauPeak, -ankleCfg_.tauPeak, d, f);
    }
    side.maxResidual = std::max(0.0, static_cast<double>((d * qpSol - f).maxCoeff()));
  }

  last_qpSol = qpSol;
  return qpSol;
}

Task WeightedWbc::formulateConstraints()
{
  // P2：追加构型相关并联踝电机力矩硬约束（每侧 4 行，双侧 8 行；关闭时不产生行）
  return formulateFloatingBaseEomTask() + formulateTorqueLimitsTask() + formulateAnkleMotorLimitsTask() +
         formulateFrictionConeTask();
}

Task WeightedWbc::formulateWeightedTasks(const vector_t& stateDesired, const vector_t& inputDesired, scalar_t period)
{
    return formulateSwingLegTask() * weightSwingLeg_ +
           formulateBaseAccelTask(stateDesired, inputDesired, period) * weightBaseAccel_ +
           formulateContactForceTask(inputDesired) * weightContactForce_;
}


void WeightedWbc::loadTasksSetting(const std::string& taskFile, bool verbose)
{
  WbcBase::loadTasksSetting(taskFile, verbose);

  boost::property_tree::ptree pt;
  boost::property_tree::read_info(taskFile, pt);
  std::string prefix = "weight.";
  if (verbose)
  {
    std::cerr << "\n #### WBC weight:";
    std::cerr << "\n #### =============================================================================\n";
  }
  loadData::loadPtreeValue(pt, weightSwingLeg_, prefix + "swingLeg", verbose);
  loadData::loadPtreeValue(pt, weightBaseAccel_, prefix + "baseAccel", verbose);
  loadData::loadPtreeValue(pt, weightContactForce_, prefix + "contactForce", verbose);
}

}  // namespace humanoid
}  // namespace ocs2
