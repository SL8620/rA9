// P2 并联踝电机力矩约束单元测试（gtest）。
//
// 覆盖工单第 4 条：
//   ① 8×42 约束矩阵维度与非零列   ② 左右踝相互独立
//   ③ 零载荷/正负峰值/边界内外载荷 ④ P1 两组静态算例
//   ⑤ 原 QP 解满足新增约束时的一致性 ⑥ 违反新增约束时的重新优化可行性与任务变化
//   ⑦ 关闭约束后原求解不受影响     ⑧ 右踝 H1 镜像关系 ⑨ 失效映射拒绝装配（禁静默放松）
//
// QP 层用 qpOASES 以与 WeightedWbc 相同的构造方式求解最小二乘型问题（42 变量、
// 仅不等式行），验证约束块语义；整机 QP 行为由冒烟试验覆盖。

#include <gtest/gtest.h>

#include <qpOASES.hpp>

#include "humanoid_wbc/AnkleMotorConstraint.h"

using namespace ocs2::humanoid;
using ankle_mapping::ParallelAnkle;

namespace
{
constexpr double kTauPeak = 112.0;

AnkleMotorConfig makeCfg(bool enabled)
{
  AnkleMotorConfig cfg;
  cfg.enabled = enabled;
  cfg.numVars = 42;
  cfg.torqueCol0 = 30;
  cfg.dofPerLeg = 6;
  cfg.tauPeak = kTauPeak;
  return cfg;
}

// 左踝标称 + 右踝 H1 镜像，在给定姿态下更新两侧映射
void updateBoth(ParallelAnkle& left, ParallelAnkle& right, const AnkleMotorConfig& cfg,
                double lp, double lr, double rp, double rr, AnkleSideState side[2])
{
  updateAnkleMapping(left, lp, lr, cfg, side[0]);
  updateAnkleMapping(right, rp, rr, cfg, side[1]);
}

// 最小二乘 QP：min 0.5||x - xTarget||² s.t. D x <= f（无等式行），返回解与返回码
Eigen::VectorXd solveQp(int numVars, const Eigen::MatrixXd& D, const Eigen::VectorXd& f,
                        const Eigen::VectorXd& xTarget, int* retOut = nullptr)
{
  const int nC = static_cast<int>(D.rows());
  Eigen::MatrixXd H = Eigen::MatrixXd::Identity(numVars, numVars);
  Eigen::VectorXd g = -xTarget;
  Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor> A(nC, numVars);
  A = D;
  Eigen::VectorXd lbA = Eigen::VectorXd::Constant(nC, -qpOASES::INFTY);
  Eigen::VectorXd ubA = f;
  qpOASES::QProblem qp(numVars, nC);
  qpOASES::Options options;
  options.setToMPC();
  options.printLevel = qpOASES::PL_NONE;
  options.enableEqualities = qpOASES::BT_TRUE;
  qp.setOptions(options);
  Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor> Hrow = H;
  int nWsr = 20;
  int ret = qp.init(Hrow.data(), g.data(), nC > 0 ? A.data() : nullptr, nullptr, nullptr, lbA.data(),
                    ubA.data(), nWsr);
  if (retOut)
  {
    *retOut = ret;
  }
  Eigen::VectorXd sol = Eigen::VectorXd::Zero(numVars);
  if (qp.isSolved() && qp.getPrimalSolution(sol.data()) == qpOASES::SUCCESSFUL_RETURN)
  {
    return sol;
  }
  return xTarget;  // 占位，调用方按返回码判断
}

double maxResidual(const Eigen::MatrixXd& D, const Eigen::VectorXd& f, const Eigen::VectorXd& x)
{
  if (D.rows() == 0)
  {
    return 0.0;
  }
  return std::max(0.0, static_cast<double>((D * x - f).maxCoeff()));
}

double motorUtil(const ParallelAnkle& model, double pitch, double roll, const Eigen::Vector2d& tauA)
{
  Eigen::Vector2d tauM;
  model.motorTorques(pitch, roll, tauA, tauM);
  return std::max(std::abs(tauM(0)), std::abs(tauM(1))) / kTauPeak;
}
}  // namespace

// ① 维度与非零列
TEST(AnkleMotorConstraint, RowsDimensionsAndNonzeroColumns)
{
  auto cfg = makeCfg(true);
  ParallelAnkle left = ParallelAnkle::leftNominal();
  ParallelAnkle right = ParallelAnkle::mirrorY(ParallelAnkle::leftNominal());
  AnkleSideState side[2];
  updateBoth(left, right, cfg, 0.1, 0.05, -0.1, -0.05, side);
  Eigen::MatrixXd D;
  Eigen::VectorXd f;
  int rows = 0;
  ASSERT_TRUE(assembleAnkleMotorRows(side, cfg, D, f, rows));
  EXPECT_EQ(D.rows(), 8);
  EXPECT_EQ(D.cols(), 42);
  EXPECT_EQ(f.size(), 8);
  EXPECT_EQ(rows, 8);
  // 非零列只允许 34/35（左）与 40/41（右）
  for (int c = 0; c < 42; ++c)
  {
    const double colMax = D.col(c).cwiseAbs().maxCoeff();
    const bool allowed = (c == 34 || c == 35 || c == 40 || c == 41);
    EXPECT_EQ(colMax > 1e-12, allowed) << "列 " << c << " 非零性不符";
  }
  // 左右不交叉：左 4 行在右列为 0，右 4 行在左列为 0
  EXPECT_LT(D.block(0, 40, 4, 2).cwiseAbs().maxCoeff(), 1e-12);
  EXPECT_LT(D.block(4, 34, 4, 2).cwiseAbs().maxCoeff(), 1e-12);
  // 上下界对称（tauMin = -tauPeak）
  EXPECT_DOUBLE_EQ(f(0), kTauPeak);
  EXPECT_DOUBLE_EQ(f(2), kTauPeak);
}

// ② 左右踝相互独立
TEST(AnkleMotorConstraint, LeftRightIndependence)
{
  auto cfg = makeCfg(true);
  ParallelAnkle left = ParallelAnkle::leftNominal();
  ParallelAnkle right = ParallelAnkle::mirrorY(ParallelAnkle::leftNominal());
  AnkleSideState s1[2], s2[2];
  updateBoth(left, right, cfg, 0.10, 0.05, -0.10, -0.05, s1);
  updateBoth(left, right, cfg, 0.10, 0.05, 0.23, 0.17, s2);  // 只改右踝姿态
  Eigen::MatrixXd D1, D2;
  Eigen::VectorXd f1, f2;
  int r1 = 0, r2 = 0;
  ASSERT_TRUE(assembleAnkleMotorRows(s1, cfg, D1, f1, r1));
  ASSERT_TRUE(assembleAnkleMotorRows(s2, cfg, D2, f2, r2));
  EXPECT_LT((D1.topRows(4) - D2.topRows(4)).cwiseAbs().maxCoeff(), 1e-12);       // 左行不变
  EXPECT_GT((D1.bottomRows(4) - D2.bottomRows(4)).cwiseAbs().maxCoeff(), 1e-6);  // 右行改变
}

// ③ 零载荷、正负峰值、边界内外
TEST(AnkleMotorConstraint, LoadCasesZeroPeakBoundary)
{
  auto cfg = makeCfg(true);
  ParallelAnkle left = ParallelAnkle::leftNominal();
  ParallelAnkle right = ParallelAnkle::mirrorY(ParallelAnkle::leftNominal());
  AnkleSideState side[2];
  updateBoth(left, right, cfg, 0.10, -0.06, -0.10, 0.06, side);
  Eigen::MatrixXd D;
  Eigen::VectorXd f;
  int rows = 0;
  ASSERT_TRUE(assembleAnkleMotorRows(side, cfg, D, f, rows));

  auto tauAForMotor = [&](const Eigen::Vector2d& tauM) {
    Eigen::Vector2d tauA;
    left.jointTorques(0.10, -0.06, tauM, tauA);  // τ_a = J^T τ_m
    return tauA;
  };
  Eigen::VectorXd x = Eigen::VectorXd::Zero(42);

  // 零载荷：满足
  EXPECT_LE(maxResidual(D, f, x), 1e-12);
  // 正峰值（短杆 +112，长杆 0）：边界可行
  Eigen::Vector2d tA = tauAForMotor(Eigen::Vector2d(kTauPeak, 0.0));
  x(34) = tA(0);
  x(35) = tA(1);
  EXPECT_LE(maxResidual(D, f, x), 1e-8);
  // 负峰值（短杆 -112）：边界可行
  tA = tauAForMotor(Eigen::Vector2d(-kTauPeak, 0.0));
  x(34) = tA(0);
  x(35) = tA(1);
  EXPECT_LE(maxResidual(D, f, x), 1e-8);
  // 边界内（长杆 +50）：可行
  tA = tauAForMotor(Eigen::Vector2d(0.0, 50.0));
  x(34) = tA(0);
  x(35) = tA(1);
  EXPECT_LE(maxResidual(D, f, x), 1e-8);
  // 边界外（短杆 1.05×112）：违反
  tA = tauAForMotor(Eigen::Vector2d(1.05 * kTauPeak, 0.0));
  x(34) = tA(0);
  x(35) = tA(1);
  EXPECT_GE(maxResidual(D, f, x), 1e-8);
}

// ④ P1 静态算例（6.3.2）
TEST(AnkleMotorConstraint, P1StaticCases)
{
  ParallelAnkle left = ParallelAnkle::leftNominal();
  const Eigen::Vector2d load(120.0, 80.0);
  Eigen::Vector2d tm;
  ASSERT_TRUE(left.motorTorques(0.30, 0.30, load, tm));
  EXPECT_NEAR(tm(0), 101.54, 0.005);
  EXPECT_NEAR(tm(1), 4.82, 0.005);
  ASSERT_TRUE(left.motorTorques(-0.30, 0.30, load, tm));
  EXPECT_NEAR(tm(0), 122.33, 0.005);
  EXPECT_NEAR(tm(1), -11.54, 0.005);
}

// ⑤ 原 QP 解满足新增约束 → 解一致
TEST(AnkleMotorConstraint, QpUnconstrainedSatisfiedConsistency)
{
  auto cfg = makeCfg(true);
  ParallelAnkle left = ParallelAnkle::leftNominal();
  ParallelAnkle right = ParallelAnkle::mirrorY(ParallelAnkle::leftNominal());
  AnkleSideState side[2];
  updateBoth(left, right, cfg, 0.12, 0.04, -0.12, -0.04, side);
  Eigen::MatrixXd D;
  Eigen::VectorXd f;
  int rows = 0;
  ASSERT_TRUE(assembleAnkleMotorRows(side, cfg, D, f, rows));

  Eigen::VectorXd xTarget = Eigen::VectorXd::Zero(42);
  Eigen::Vector2d tA;
  left.jointTorques(0.12, 0.04, Eigen::Vector2d(60.0, -30.0), tA);
  xTarget(34) = tA(0);
  xTarget(35) = tA(1);
  xTarget(0) = 1.5;  // 其它分量不应被约束改变

  int retC = 0;
  Eigen::VectorXd xC = solveQp(42, D, f, xTarget, &retC);
  EXPECT_EQ(retC, qpOASES::SUCCESSFUL_RETURN);
  EXPECT_LT((xC - xTarget).cwiseAbs().maxCoeff(), 1e-6);  // 解一致
  EXPECT_LE(maxResidual(D, f, xC), 1e-8);
}

// ⑥ 原 QP 解违反新增约束 → 重新优化后可行、任务残差变大
TEST(AnkleMotorConstraint, QpViolationReoptimizes)
{
  auto cfg = makeCfg(true);
  ParallelAnkle left = ParallelAnkle::leftNominal();
  ParallelAnkle right = ParallelAnkle::mirrorY(ParallelAnkle::leftNominal());
  AnkleSideState side[2];
  updateBoth(left, right, cfg, -0.30, 0.30, -0.12, -0.04, side);
  Eigen::MatrixXd D;
  Eigen::VectorXd f;
  int rows = 0;
  ASSERT_TRUE(assembleAnkleMotorRows(side, cfg, D, f, rows));

  // 期望（原解）：左踝 (120, 80) N·m @ (-0.30, 0.30) → 短杆 122.33 > 112，违反
  Eigen::VectorXd xTarget = Eigen::VectorXd::Zero(42);
  xTarget(34) = 120.0;
  xTarget(35) = 80.0;
  EXPECT_GE(maxResidual(D, f, xTarget), 1e-8);  // 原解确实违反

  int retC = 0;
  Eigen::VectorXd xC = solveQp(42, D, f, xTarget, &retC);
  EXPECT_EQ(retC, qpOASES::SUCCESSFUL_RETURN);
  EXPECT_LE(maxResidual(D, f, xC), 1e-6);                   // 重新优化后可行
  EXPECT_GT((xC - xTarget).cwiseAbs().maxCoeff(), 1e-3);    // 解发生调整
  const double util = motorUtil(left, -0.30, 0.30, Eigen::Vector2d(xC(34), xC(35)));
  EXPECT_LE(util, 1.0 + 1e-6);                              // 电机侧不超峰值
  EXPECT_GE(util, 1.0 - 1e-4);                              // 且约束活跃（贴界）
}

// ⑦ 关闭约束 → 原求解不受影响
TEST(AnkleMotorConstraint, DisabledKeepsOriginal)
{
  auto cfg = makeCfg(false);
  ParallelAnkle left = ParallelAnkle::leftNominal();
  ParallelAnkle right = ParallelAnkle::mirrorY(ParallelAnkle::leftNominal());
  AnkleSideState side[2];
  updateBoth(left, right, cfg, -0.30, 0.30, -0.30, 0.30, side);
  Eigen::MatrixXd D;
  Eigen::VectorXd f;
  int rows = 0;
  ASSERT_TRUE(assembleAnkleMotorRows(side, cfg, D, f, rows));
  EXPECT_EQ(rows, 0);
  EXPECT_EQ(D.rows(), 0);

  Eigen::VectorXd xTarget = Eigen::VectorXd::Zero(42);
  xTarget(34) = 120.0;
  xTarget(35) = 80.0;
  int retC = 0;
  Eigen::VectorXd xC = solveQp(42, D, f, xTarget, &retC);  // 无约束行
  EXPECT_EQ(retC, qpOASES::SUCCESSFUL_RETURN);
  EXPECT_LT((xC - xTarget).cwiseAbs().maxCoeff(), 1e-6);   // 与期望一致 = 原逻辑
}

// ⑧ 右踝 H1 镜像关系（P1 判定：J_R(φ,ψ) = J_L(φ,-ψ)diag(1,-1)）
TEST(AnkleMotorConstraint, MirrorRuleRows)
{
  auto cfg = makeCfg(true);
  ParallelAnkle left = ParallelAnkle::leftNominal();
  ParallelAnkle right = ParallelAnkle::mirrorY(ParallelAnkle::leftNominal());
  AnkleSideState sl, sr;
  updateAnkleMapping(left, 0.20, 0.15, cfg, sl);
  updateAnkleMapping(right, 0.20, 0.15, cfg, sr);
  ASSERT_TRUE(sl.hasMapping);
  ASSERT_TRUE(sr.hasMapping);
  // τ_m,R(φ,ψ) = B_L(φ,-ψ)diag(1,-1)τ_a
  AnkleSideState sl2;
  updateAnkleMapping(left, 0.20, -0.15, cfg, sl2);
  const Eigen::Matrix2d expectB = sl2.B * Eigen::Vector2d(1.0, -1.0).asDiagonal();
  EXPECT_LT((sr.B - expectB).cwiseAbs().maxCoeff(), 1e-12);
  // 同侧装配对照必须不同（禁假设左右相同）
  ParallelAnkle sameHanded = ParallelAnkle::sameHanded(ParallelAnkle::leftNominal());
  AnkleSideState sh;
  updateAnkleMapping(sameHanded, 0.20, 0.15, cfg, sh);
  EXPECT_GT((sh.B - sr.B).cwiseAbs().maxCoeff(), 1e-3);
}

// ⑨ 失效映射拒绝装配（禁静默放松/丢行）
TEST(AnkleMotorConstraint, InvalidMappingRefusesAssembly)
{
  auto cfg = makeCfg(true);
  ParallelAnkle left = ParallelAnkle::leftNominal();
  ParallelAnkle right = ParallelAnkle::mirrorY(ParallelAnkle::leftNominal());
  AnkleSideState side[2];
  Eigen::MatrixXd D;
  Eigen::VectorXd f;
  int rows = 0;

  // 姿态越限（俯仰超 pitchMax）
  updateBoth(left, right, cfg, 1.20, 0.0, -0.10, 0.0, side);
  EXPECT_EQ(side[0].validity, AnkleValidity::OUT_OF_LIMITS);
  EXPECT_FALSE(assembleAnkleMotorRows(side, cfg, D, f, rows));
  // 右踝失效同样拒绝
  updateBoth(left, right, cfg, -0.10, 0.0, -0.90, 0.0, side);
  EXPECT_EQ(side[1].validity, AnkleValidity::OUT_OF_LIMITS);
  EXPECT_FALSE(assembleAnkleMotorRows(side, cfg, D, f, rows));
  // 非有限值
  double nan = std::numeric_limits<double>::quiet_NaN();
  updateBoth(left, right, cfg, nan, 0.0, -0.10, 0.0, side);
  EXPECT_EQ(side[0].validity, AnkleValidity::NON_FINITE);
  EXPECT_FALSE(assembleAnkleMotorRows(side, cfg, D, f, rows));
  // 近奇异守卫：退化构型（两链同几何）J 奇异
  ParallelAnkle degenerate(left.chain(0), left.chain(0));
  AnkleSideState sd;
  updateAnkleMapping(degenerate, 0.0, 0.0, cfg, sd);
  EXPECT_EQ(sd.validity, AnkleValidity::NEAR_SINGULAR);
  // 单侧关闭时另一侧仍可装配
  cfg.enableSide[1] = false;
  updateBoth(left, right, cfg, -0.10, 0.0, 1.20, 0.0, side);
  EXPECT_TRUE(assembleAnkleMotorRows(side, cfg, D, f, rows));
  EXPECT_EQ(rows, 4);
}

// ⑩ C 组：零反馈退化为 B 组
TEST(AnkleMotorConstraint, FeedbackZeroDegeneratesToB)
{
  auto cfg = makeCfg(true);
  ParallelAnkle left = ParallelAnkle::leftNominal();
  ParallelAnkle right = ParallelAnkle::mirrorY(ParallelAnkle::leftNominal());
  AnkleSideState side[2], sideB[2];
  updateBoth(left, right, cfg, 0.12, 0.04, -0.12, -0.04, side);
  updateBoth(left, right, cfg, 0.12, 0.04, -0.12, -0.04, sideB);
  for (int s = 0; s < 2; ++s)
  {
    side[s].gamma.setZero();  // 零反馈：Γ=0、PD0=0
    side[s].pd0.setZero();
  }
  Eigen::MatrixXd DC, DB;
  Eigen::VectorXd fC, fB;
  int rC = 0, rB = 0;
  cfg.useFeedbackInQp = true;
  ASSERT_TRUE(assembleAnkleMotorRows(side, cfg, DC, fC, rC));
  cfg.useFeedbackInQp = false;
  ASSERT_TRUE(assembleAnkleMotorRows(sideB, cfg, DB, fB, rB));
  EXPECT_EQ(rC, rB);
  EXPECT_LT((DC - DB).cwiseAbs().maxCoeff(), 1e-12);
  EXPECT_LT((fC - fB).cwiseAbs().maxCoeff(), 1e-12);
}

// ⑪ C 组：约束行与 τ_comp = B(S_τ z + PD0 + Γ x_a) 一致
TEST(AnkleMotorConstraint, FeedbackAffineForm)
{
  auto cfg = makeCfg(true);
  cfg.useFeedbackInQp = true;
  ParallelAnkle left = ParallelAnkle::leftNominal();
  AnkleSideState side[2];
  const double lp = 0.12, lr = -0.04;
  updateAnkleMapping(left, lp, lr, cfg, side[0]);
  updateAnkleMapping(ParallelAnkle::mirrorY(ParallelAnkle::leftNominal()), lp, lr, cfg, side[1]);
  for (int s = 0; s < 2; ++s)
  {
    side[s].gamma = Eigen::Vector2d(3.1e-4, 1.056e-4);  // 实际量级：0.5Kp·dt²+Kd·dt，dt=2ms
    side[s].pd0 = Eigen::Vector2d(12.0, -7.5);
  }
  Eigen::MatrixXd D;
  Eigen::VectorXd f;
  int rows = 0;
  ASSERT_TRUE(assembleAnkleMotorRows(side, cfg, D, f, rows));
  EXPECT_EQ(rows, 8);
  // 非零列：前馈列 34/35/40/41 + 关节加速度列 10/11/16/17
  for (int c = 0; c < 42; ++c)
  {
    const bool allowed = (c == 10 || c == 11 || c == 16 || c == 17 || c == 34 || c == 35 || c == 40 || c == 41);
    EXPECT_EQ(D.col(c).cwiseAbs().maxCoeff() > 1e-12, allowed) << "列 " << c;
  }
  // 行语义：任取 z，D z <= f  ⟺  |τ_comp| <= tauPeak
  for (double scale : { 0.3, 0.9, 1.0, 1.1 })
  {
    Eigen::VectorXd z = Eigen::VectorXd::Zero(42);
    Eigen::Vector2d tauMdes(scale * kTauPeak, 0.0);  // 期望合成侧电机负载
    Eigen::Vector2d tauA;
    left.jointTorques(0.12, -0.04, tauMdes, tauA);
    const Eigen::Vector2d xA(0.4, -0.3);
    // 反解前馈：τ_ff = τ_a − PD0 − Γ x_a
    const Eigen::Vector2d tauFF = tauA - side[0].pd0 - side[0].gamma.cwiseProduct(xA);
    z(34) = tauFF(0);
    z(35) = tauFF(1);
    z(10) = xA(0);
    z(11) = xA(1);
    const double resid = maxResidual(D, f, z);
    const bool feasibleByRows = resid <= 1e-6;
    const bool feasibleByDef = scale <= 1.0 + 1e-12;
    EXPECT_EQ(feasibleByRows, feasibleByDef) << "scale=" << scale;
  }
}

// ⑫ C 组：正负反馈使界不对称收紧
TEST(AnkleMotorConstraint, FeedbackSignTightensBounds)
{
  auto cfg = makeCfg(true);
  cfg.useFeedbackInQp = true;
  ParallelAnkle left = ParallelAnkle::leftNominal();
  AnkleSideState side[2];
  updateAnkleMapping(left, 0.12, -0.04, cfg, side[0]);
  updateAnkleMapping(ParallelAnkle::mirrorY(ParallelAnkle::leftNominal()), 0.12, -0.04, cfg, side[1]);
  for (int s = 0; s < 2; ++s)
  {
    side[s].gamma.setZero();
  }
  Eigen::MatrixXd D;
  Eigen::VectorXd f;
  int rows = 0;
  // PD0 = 0：基准界
  side[0].pd0.setZero();
  ASSERT_TRUE(assembleAnkleMotorRows(side, cfg, D, f, rows));
  Eigen::VectorXd z = Eigen::VectorXd::Zero(42);
  Eigen::Vector2d tauA;
  left.jointTorques(0.12, -0.04, Eigen::Vector2d(100.0, 0.0), tauA);
  z(34) = tauA(0);
  z(35) = tauA(1);
  EXPECT_LE(maxResidual(D, f, z), 1e-8);  // 100 N·m 前馈在界内
  // PD0 正向 20 N·m（合成侧）：同前馈下合成越界 → 必须不可行
  Eigen::Vector2d pd0M(20.0, 0.0);  // 电机侧等效反馈
  side[0].pd0 = side[0].B.inverse() * pd0M;  // 换算到关节侧
  ASSERT_TRUE(assembleAnkleMotorRows(side, cfg, D, f, rows));
  EXPECT_GE(maxResidual(D, f, z), 1e-8);
  // 负向反馈同样收紧另一侧界
  side[0].pd0 = side[0].B.inverse() * (-pd0M);
  Eigen::Vector2d tauAn;
  left.jointTorques(0.12, -0.04, Eigen::Vector2d(-100.0, 0.0), tauAn);
  z(34) = tauAn(0);
  z(35) = tauAn(1);
  ASSERT_TRUE(assembleAnkleMotorRows(side, cfg, D, f, rows));
  EXPECT_GE(maxResidual(D, f, z), 1e-8);
}

// ⑬ C 组：构型变化（映射更新）改变约束行；左右独立保持
TEST(AnkleMotorConstraint, FeedbackConfigChange)
{
  auto cfg = makeCfg(true);
  cfg.useFeedbackInQp = true;
  ParallelAnkle left = ParallelAnkle::leftNominal();
  ParallelAnkle right = ParallelAnkle::mirrorY(ParallelAnkle::leftNominal());
  AnkleSideState s1[2], s2[2];
  updateBoth(left, right, cfg, 0.12, 0.04, -0.12, -0.04, s1);
  updateBoth(left, right, cfg, 0.12, 0.04, -0.12, -0.04, s2);
  for (int s = 0; s < 2; ++s)
  {
    s1[s].gamma = Eigen::Vector2d(1e-4, 1e-4);
    s2[s].gamma = Eigen::Vector2d(1e-4, 1e-4);
    s1[s].pd0 = Eigen::Vector2d(5.0, 0.0);
    s2[s].pd0 = Eigen::Vector2d(5.0, 0.0);
  }
  Eigen::MatrixXd D1, D2;
  Eigen::VectorXd f1, f2;
  int r1 = 0, r2 = 0;
  ASSERT_TRUE(assembleAnkleMotorRows(s1, cfg, D1, f1, r1));
  // 只改右踝姿态
  updateAnkleMapping(right, 0.23, 0.17, cfg, s2[1]);
  s2[1].gamma = Eigen::Vector2d(1e-4, 1e-4);
  s2[1].pd0 = Eigen::Vector2d(5.0, 0.0);
  ASSERT_TRUE(assembleAnkleMotorRows(s2, cfg, D2, f2, r2));
  EXPECT_LT((D1.topRows(4) - D2.topRows(4)).cwiseAbs().maxCoeff(), 1e-12);       // 左行不变
  EXPECT_GT((D1.bottomRows(4) - D2.bottomRows(4)).cwiseAbs().maxCoeff(), 1e-6);  // 右行改变
  // 关闭反馈 → 回到 B 组行（无加速度列）
  cfg.useFeedbackInQp = false;
  Eigen::MatrixXd DB;
  Eigen::VectorXd fB;
  ASSERT_TRUE(assembleAnkleMotorRows(s2, cfg, DB, fB, r2));
  EXPECT_LT(DB.block(0, 10, 8, 2).cwiseAbs().maxCoeff(), 1e-12);
}

// ⑭ 旧解复检语义：同一旧解在新姿态/新约束集合下可行与否可判（WeightedWbc 回退分支所用判据）
TEST(AnkleMotorConstraint, OldSolutionRecheckSemantics)
{
  auto cfg = makeCfg(true);
  ParallelAnkle left = ParallelAnkle::leftNominal();
  AnkleSideState side[2];
  updateAnkleMapping(left, -0.30, 0.30, cfg, side[0]);  // 该姿态 (120,80) 超限
  updateAnkleMapping(ParallelAnkle::mirrorY(ParallelAnkle::leftNominal()), -0.30, 0.30, cfg, side[1]);
  Eigen::MatrixXd D;
  Eigen::VectorXd f;
  int rows = 0;
  ASSERT_TRUE(assembleAnkleMotorRows(side, cfg, D, f, rows));
  Eigen::VectorXd oldSol = Eigen::VectorXd::Zero(42);
  oldSol(34) = 120.0;  // 左踝前馈 120/80 N·m
  oldSol(35) = 80.0;
  const double resid = maxResidual(D, f, oldSol);
  EXPECT_GE(resid, 1e-8);  // 复检判据：残差 > 1e-6 → 拒绝
  EXPECT_FALSE(resid <= 1e-6);
  // 同一旧解在宽松姿态下可行：(0.30,0.30) 处 (120,80) → (101.54, 4.82) N·m，在界内
  updateAnkleMapping(left, 0.30, 0.30, cfg, side[0]);
  ASSERT_TRUE(assembleAnkleMotorRows(side, cfg, D, f, rows));
  EXPECT_LE(maxResidual(D, f, oldSol), 1e-6);  // 复检通过 → 接受
}
