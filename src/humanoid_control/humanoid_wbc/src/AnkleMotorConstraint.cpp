#include "humanoid_wbc/AnkleMotorConstraint.h"

#include <cmath>

namespace ocs2
{
namespace humanoid
{

void assembleAnkleRows(const Eigen::Matrix2d& B, int colPitch, int colRoll, int accColPitch,
                       int accColRoll, int numVars, double tauMax, double tauMin,
                       Eigen::MatrixXd& D, Eigen::VectorXd& f,
                       const Eigen::Vector2d* gamma, const Eigen::Vector2d* pd0)
{
  D = Eigen::MatrixXd::Zero(4, numVars);
  f = Eigen::VectorXd::Zero(4);
  // 行序：上界短杆、上界长杆、下界短杆、下界长杆
  // B 组：τ_ff = S_τ z；C 组：τ_comp = (S_τ + Γ S_a) z + PD0
  D.block(0, colPitch, 2, 1) = B.col(0);
  D.block(0, colRoll, 2, 1) = B.col(1);
  D.block(2, colPitch, 2, 1) = -B.col(0);
  D.block(2, colRoll, 2, 1) = -B.col(1);
  Eigen::Vector2d offset = Eigen::Vector2d::Zero();
  if (gamma != nullptr)
  {
    // x_a = z.segment(6, 12)：关节 i 在列 6+i（accColPitch/accColRoll 由调用方按此给出）
    Eigen::Matrix2d G = gamma->asDiagonal();
    D.block(0, accColPitch, 2, 1) += (B * G).col(0);
    D.block(0, accColRoll, 2, 1) += (B * G).col(1);
    D.block(2, accColPitch, 2, 1) -= (B * G).col(0);
    D.block(2, accColRoll, 2, 1) -= (B * G).col(1);
  }
  if (pd0 != nullptr)
  {
    offset = B * (*pd0);  // 界移项：上界 -B·PD0，下界 +B·PD0
  }
  f(0) = tauMax - offset(0);
  f(1) = tauMax - offset(1);
  f(2) = -tauMin + offset(0);
  f(3) = -tauMin + offset(1);
}

bool assembleAnkleMotorRows(const AnkleSideState side[2], const AnkleMotorConfig& cfg,
                            Eigen::MatrixXd& D, Eigen::VectorXd& f, int& rowsUsed)
{
  rowsUsed = 0;
  if (!cfg.enabled)
  {
    D.resize(0, cfg.numVars);
    f.resize(0);
    return true;
  }
  // 任一启用侧映射无效：整体拒绝装配（禁用静默放松/丢行/沿用失效映射）
  for (int s = 0; s < 2; ++s)
  {
    if (cfg.enableSide[s] && !side[s].hasMapping)
    {
      return false;
    }
  }
  Eigen::MatrixXd dAll;
  Eigen::VectorXd fAll;
  for (int s = 0; s < 2; ++s)
  {
    if (!cfg.enableSide[s])
    {
      continue;
    }
    const int colPitch = cfg.torqueCol0 + s * cfg.dofPerLeg + 4;
    const int colRoll = cfg.torqueCol0 + s * cfg.dofPerLeg + 5;
    const int accColPitch = 6 + s * cfg.dofPerLeg + 4;
    const int accColRoll = 6 + s * cfg.dofPerLeg + 5;
    Eigen::MatrixXd d;
    Eigen::VectorXd fv;
    if (cfg.useFeedbackInQp)
    {
      assembleAnkleRows(side[s].B, colPitch, colRoll, accColPitch, accColRoll, cfg.numVars,
                        cfg.tauPeak, -cfg.tauPeak, d, fv, &side[s].gamma, &side[s].pd0);
    }
    else
    {
      assembleAnkleRows(side[s].B, colPitch, colRoll, accColPitch, accColRoll, cfg.numVars,
                        cfg.tauPeak, -cfg.tauPeak, d, fv);
    }
    if (dAll.size() == 0)
    {
      dAll = d;
      fAll = fv;
    }
    else
    {
      Eigen::MatrixXd dNew(dAll.rows() + d.rows(), cfg.numVars);
      dNew << dAll, d;
      dAll = dNew;
      Eigen::VectorXd fNew(fAll.size() + fv.size());
      fNew << fAll, fv;
      fAll = fNew;
    }
    rowsUsed += 4;
  }
  D = dAll;
  f = fAll;
  return true;
}

void updateAnkleMapping(const ankle_mapping::ParallelAnkle& model, double pitch, double roll,
                        const AnkleMotorConfig& cfg, AnkleSideState& state)
{
  state.pitch = pitch;
  state.roll = roll;
  state.hasMapping = false;
  state.maxUtil = 0.0;
  state.maxResidual = 0.0;

  if (!std::isfinite(pitch) || !std::isfinite(roll))
  {
    state.validity = AnkleValidity::NON_FINITE;
    return;
  }
  if (pitch < cfg.pitchMin || pitch > cfg.pitchMax || std::abs(roll) > cfg.rollLimit)
  {
    state.validity = AnkleValidity::OUT_OF_LIMITS;
    return;
  }
  const ankle_mapping::MappingResult r = model.evaluate(pitch, roll, false);
  if (!r.reachable[0] || !r.reachable[1])
  {
    state.validity = AnkleValidity::UNREACHABLE;
    return;
  }
  if (!r.J.allFinite() || !r.B.allFinite())
  {
    state.validity = AnkleValidity::NON_FINITE;
    return;
  }
  if (r.minSingularValue < cfg.singularityGuard)
  {
    state.validity = AnkleValidity::NEAR_SINGULAR;
    state.cond2 = r.cond2;
    state.minSingular = r.minSingularValue;
    return;
  }
  state.cond2 = r.cond2;
  state.minSingular = r.minSingularValue;
  state.B = r.B;
  state.validity = AnkleValidity::OK;
  state.hasMapping = true;
}

}  // namespace humanoid
}  // namespace ocs2
