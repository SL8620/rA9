// P1 并联踝传动模型校验程序（独立可执行，不依赖 ROS/WBC）。
//
// 用法:
//   test_ankle_mapping [pose_samples.csv] [out_dir]
//     pose_samples.csv  缺省跳过 T7 历史姿态扩展检验
//     out_dir           缺省 rA9/deliverables/ankle_mapping_p1
//
// 检验项:
//   T1  6.3.2 静态算例复现（两位小数）
//   T2  61×61=3721 点网格复现（条件数/单轴截距/双轴载荷/超限计数/解析-数值雅可比）
//   T3  6.3.1 虚功一致性算例（差分电机角速度、J^T τ_m、瞬时功率）
//   T4  力矩双向映射回代
//   T5  可达性与奇异性（URDF 全范围 + 越界输入）
//   T6  右踝镜像规则（H1 镜像 vs H2 同侧对照，关系式数值判定）
//   T7  历史仿真姿态扩展（含 |俯仰|>0.30 rad 样本）
// 输出: error_stats.csv / historical_pose_validation.csv / grid_check.csv

#include "ankle_mapping/AnkleMapping.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <limits>
#include <map>
#include <sstream>
#include <string>
#include <vector>

using namespace ankle_mapping;

namespace
{
constexpr double kTauPeak = 112.0;  // 单台踝电机标称峰值 N·m
constexpr double kPi = 3.14159265358979323846;

struct StatRow
{
  std::string test, metric, value, ref, tol, verdict;
};

std::vector<StatRow> g_rows;
int g_fail = 0;

std::string num(double v)
{
  char buf[64];
  std::snprintf(buf, sizeof(buf), "%.10g", v);
  return buf;
}

void record(const std::string& test, const std::string& metric, double value, double ref,
            double tol, bool pass, const std::string& note = "")
{
  g_rows.push_back({ test, metric, num(value), std::isnan(ref) ? "" : num(ref),
                     std::isnan(tol) ? "" : num(tol),
                     (pass ? "PASS" : "FAIL") + (note.empty() ? "" : " (" + note + ")") });
  if (!pass)
  {
    ++g_fail;
  }
}

// 信息行：只记录不计失败（差异量化、关系式提示等）
void info(const std::string& test, const std::string& metric, double value,
          const std::string& note = "")
{
  g_rows.push_back({ test, metric, num(value), "", "", "INFO" + (note.empty() ? "" : " (" + note + ")") });
}

void check(const std::string& test, const std::string& metric, double value, double ref,
           double tol, const std::string& note = "")
{
  const bool pass = std::isfinite(value) && std::abs(value - ref) <= tol;
  record(test, metric, value, ref, tol, pass, note);
}

std::string fmt(double v, int prec = 6)
{
  char buf[64];
  std::snprintf(buf, sizeof(buf), "%.*f", prec, v);
  return buf;
}
}  // namespace

int main(int argc, char** argv)
{
  const std::string poseCsv = (argc > 1) ? argv[1] : "";
  const std::string outDir = (argc > 2) ? argv[2] : "rA9/deliverables/ankle_mapping_p1";
  const ParallelAnkle left = ParallelAnkle::leftNominal();

  // ---------- T1 静态算例（6.3.2） ----------
  {
    const Eigen::Vector2d load(120.0, 80.0);
    for (const double pitch : { 0.30, -0.30 })
    {
      Eigen::Vector2d tm;
      if (!left.motorTorques(pitch, 0.30, load, tm))
      {
        record("T1", "static_case_reachable", 0.0, 1.0, 0.0, false);
        continue;
      }
      const double ref1 = (pitch > 0) ? 101.54 : 122.33;
      const double ref2 = (pitch > 0) ? 4.82 : -11.54;
      check("T1", fmt(pitch, 2) + "_short_Nm", tm[0], ref1, 0.005, "两位小数复现");
      check("T1", fmt(pitch, 2) + "_long_Nm", tm[1], ref2, 0.005, "两位小数复现");
      std::cout << "[T1] pitch=" << fmt(pitch, 2) << " roll=0.30 -> (" << fmt(tm[0], 2) << ", "
                << fmt(tm[1], 2) << ") N·m\n";
    }
  }

  // ---------- T2 3721 点网格 ----------
  {
    double condMin = 1e30, condMax = -1e30, ppMin = 1e30, ppMax = -1e30, prMin = 1e30,
           prMax = -1e30, sMin = 1e30, sMax = -1e30, lMin = 1e30, lMax = -1e30, jDiffMax = 0.0;
    long over112 = 0, n = 0;
    std::ofstream grid(outDir + "/grid_check.csv");
    grid << "pitch_rad,roll_rad,cond2,pure_pitch_Nm,pure_roll_Nm,short_Nm_at_120_80,"
            "long_Nm_at_120_80,max_J_abs_diff\n";
    for (int ip = -30; ip <= 30; ++ip)
    {
      for (int ir = -30; ir <= 30; ++ir)
      {
        const double pitch = ip / 100.0, roll = ir / 100.0;
        const MappingResult r = left.evaluate(pitch, roll, false);
        if (!r.ok)
        {
          record("T2", "grid_unreachable", 1.0, 0.0, 0.0, false);
          continue;
        }
        Eigen::Matrix2d Jn;
        left.jacobianNumeric(pitch, roll, Jn, 1e-7);
        const double jd = (Jn - r.J).cwiseAbs().maxCoeff();
        const Eigen::Vector2d load(120.0, 80.0);
        const Eigen::Vector2d tm = r.B * load;
        const double pp = left.pureAxisLimit(pitch, roll, 0, kTauPeak);
        const double pr = left.pureAxisLimit(pitch, roll, 1, kTauPeak);
        condMin = std::min(condMin, r.cond2); condMax = std::max(condMax, r.cond2);
        ppMin = std::min(ppMin, pp); ppMax = std::max(ppMax, pp);
        prMin = std::min(prMin, pr); prMax = std::max(prMax, pr);
        sMin = std::min(sMin, tm[0]); sMax = std::max(sMax, tm[0]);
        lMin = std::min(lMin, tm[1]); lMax = std::max(lMax, tm[1]);
        jDiffMax = std::max(jDiffMax, jd);
        if (std::abs(tm[0]) > kTauPeak)
        {
          ++over112;
        }
        ++n;
        grid << fmt(pitch, 2) << "," << fmt(roll, 2) << "," << fmt(r.cond2, 9) << "," << fmt(pp, 7)
             << "," << fmt(pr, 7) << "," << fmt(tm[0], 7) << "," << fmt(tm[1], 8) << "," << fmt(jd, 12)
             << "\n";
      }
    }
    grid.close();
    std::cout << "[T2] n=" << n << " cond=[" << fmt(condMin, 6) << "," << fmt(condMax, 6) << "] "
              << "short@120,80=[" << fmt(sMin, 4) << "," << fmt(sMax, 4) << "] over112=" << over112
              << " maxJdiff=" << fmt(jDiffMax, 3) << "\n";
    check("T2", "grid_points", double(n), 3721.0, 0.5);
    check("T2", "cond2_min", condMin, 1.215506946, 1e-6);
    check("T2", "cond2_max", condMax, 1.513864098, 1e-6);
    check("T2", "pure_pitch_min_Nm", ppMin, 202.2513713, 1e-5);
    check("T2", "pure_pitch_max_Nm", ppMax, 232.9238689, 1e-5);
    check("T2", "pure_roll_min_Nm", prMin, 144.3010158, 1e-5);
    check("T2", "pure_roll_max_Nm", prMax, 184.2852488, 1e-5);
    check("T2", "short_min_Nm", sMin, 101.5436486, 1e-5);
    check("T2", "short_max_Nm", sMax, 122.3319336, 1e-5);
    check("T2", "long_min_Nm", lMin, -11.53687885, 1e-5);
    check("T2", "long_max_Nm", lMax, 11.54948668, 1e-5);
    check("T2", "short_over_112_count", double(over112), 2580.0, 0.5);
    record("T2", "max_J_abs_diff", jDiffMax, 9.559064984e-09, 1e-7, jDiffMax < 1e-7,
           "解析 vs 中心差分 h=1e-7");
  }

  // ---------- T3 虚功一致性（6.3.1 算例） ----------
  {
    const double pitch = 0.10, roll = -0.05;
    const Eigen::Vector2d etaDot(0.30, -0.20), tauM(20.0, -10.0);
    const double dt = 1e-5;  // 原文沿速度方向以 1e-5 s 步长对逆解作中心差分
    Eigen::Vector2d thP, thM, th0;
    left.motorAngles(pitch, roll, th0);
    const bool okp = left.motorAngles(pitch + etaDot[0] * dt, roll + etaDot[1] * dt, thP, th0[0]);
    const bool okm = left.motorAngles(pitch - etaDot[0] * dt, roll - etaDot[1] * dt, thM, th0[0]);
    if (okp && okm)
    {
      const Eigen::Vector2d thDot = (thP - thM) / (2.0 * dt);
      check("T3", "motor_vel_short_radps", thDot[0], 0.141290, 5e-6);
      check("T3", "motor_vel_long_radps", thDot[1], 0.457801, 5e-6);
      Eigen::Matrix2d J;
      left.jacobianAnalytic(pitch, roll, J);
      const Eigen::Vector2d tauQ = J.transpose() * tauM;
      check("T3", "joint_tau_pitch_Nm", tauQ[0], 9.68776, 5e-5);
      check("T3", "joint_tau_roll_Nm", tauQ[1], 23.29273, 5e-5);
      const double pm = tauM.dot(thDot), pq = tauQ.dot(etaDot);
      record("T3", "power_motor_W", pm, -1.75222, 5e-5, std::abs(pm + 1.75222) < 5e-5);
      record("T3", "power_joint_W", pq, -1.75222, 5e-5, std::abs(pq + 1.75222) < 5e-5);
      record("T3", "power_abs_diff_W", std::abs(pm - pq), 2.51e-08, 1e-6,
             std::abs(pm - pq) < 1e-6, "虚功一致");
      std::cout << "[T3] θ̇_m=(" << fmt(thDot[0]) << "," << fmt(thDot[1]) << ") τ_q=("
                << fmt(tauQ[0], 5) << "," << fmt(tauQ[1], 5) << ") P_m=" << fmt(pm, 6)
                << " P_q=" << fmt(pq, 6) << " |ΔP|=" << fmt(std::abs(pm - pq), 3) << "\n";
    }
    else
    {
      record("T3", "case_reachable", 0.0, 1.0, 0.0, false);
    }
  }

  // ---------- T4 力矩双向映射 ----------
  {
    double worst = 0.0;
    int n = 0;
    for (int ip = -2; ip <= 2; ++ip)
    {
      for (int ir = -2; ir <= 2; ++ir)
      {
        const double pitch = ip * 0.15, roll = ir * 0.15;
        for (const Eigen::Vector2d tm : { Eigen::Vector2d(20.0, -10.0),
                                          Eigen::Vector2d(-112.0, 112.0),
                                          Eigen::Vector2d(7.5, 3.25) })
        {
          Eigen::Vector2d tq, tm2;
          if (!left.jointTorques(pitch, roll, tm, tq))
          {
            continue;
          }
          if (!left.motorTorques(pitch, roll, tq, tm2))
          {
            continue;
          }
          worst = std::max(worst, (tm2 - tm).norm() / std::max(tm.norm(), 1e-12));
          ++n;
        }
      }
    }
    std::cout << "[T4] roundtrip n=" << n << " worst rel err=" << fmt(worst, 3) << "\n";
    record("T4", "torque_roundtrip_rel_err", worst, 0.0, 1e-12, worst < 1e-12, "τ_m→τ_a→τ_m");
  }

  // ---------- T5 可达性与奇异性 ----------
  {
    double condMax = 0.0, condMin = 1e30;
    long unreachable = 0, n = 0;
    for (double pitch = -0.78; pitch <= 0.571; pitch += 0.05)
    {
      for (double roll = -0.35; roll <= 0.351; roll += 0.05)
      {
        const MappingResult r = left.evaluate(pitch, roll, true);
        if (!r.ok)
        {
          ++unreachable;
          continue;
        }
        condMax = std::max(condMax, r.cond2);
        condMin = std::min(condMin, r.cond2);
        ++n;
      }
    }
    std::cout << "[T5] URDF 范围 n=" << n << " 不可达=" << unreachable << " cond=["
              << fmt(condMin, 3) << "," << fmt(condMax, 3) << "]\n";
    record("T5", "urdf_range_unreachable", double(unreachable), 0.0, 0.5, unreachable == 0);
    record("T5", "urdf_range_cond_max", condMax, 0.0, 2.0, condMax < 2.0, "阈值 2.0 告警线");
    // 越界输入：短杆几何（推杆过短）必然不可达，守卫必须拒绝且不产生 NaN
    ChainGeom short1 = left.chain(0), short2 = left.chain(1);
    short1.rodLength = 0.01;
    short2.rodLength = 0.01;
    const ParallelAnkle tooShort(short1, short2);
    const MappingResult bad = tooShort.evaluate(0.0, 0.0, false);
    record("T5", "out_of_workspace_rejected", bad.ok ? 1.0 : 0.0, 0.0, 0.0, !bad.ok,
           "推杆 0.01 m 构型应判不可达");
    // 自然工作空间边界：±π 内扫俯仰，登记首个不可达姿态（INFO）
    double firstUnreach = std::numeric_limits<double>::quiet_NaN();
    for (double pitch = -kPi; pitch <= kPi; pitch += 0.01)
    {
      const MappingResult r = left.evaluate(pitch, 0.0, false);
      if (!r.ok)
      {
        firstUnreach = pitch;
        break;
      }
    }
    if (std::isfinite(firstUnreach))
    {
      info("T5", "first_unreachable_pitch_rad", firstUnreach, "roll=0 扫描 ±π");
    }
    else
    {
      info("T5", "first_unreachable_pitch_rad", 0.0, "±π 内 roll=0 全可达（工作空间覆盖满圈）");
    }
    // 人为近奇异：把两链 A 点拉到同轴，验证奇异守卫
    ChainGeom g1 = left.chain(0), g2 = left.chain(1);
    ParallelAnkle degenerate(g1, g1);  // 两链完全相同 -> J 奇异
    const MappingResult deg = degenerate.evaluate(0.0, 0.0, false);
    record("T5", "singular_guard_no_B", deg.ok ? 1.0 : 0.0, 0.0, 0.0, !deg.ok,
           "退化构型不给 B");
  }

  // ---------- T6 右踝镜像规则 ----------
  {
    const ParallelAnkle rightH1 = ParallelAnkle::mirrorY(left);      // 镜像装配
    const ParallelAnkle rightH2 = ParallelAnkle::sameHanded(left);   // 同侧装配对照
    // 关系式搜索（不预设符号）：J_R(φ,ψ) ?= D_r · J_L(s1·φ, s2·ψ) · D_c，θ_R ?= D_r · θ_L(s1·φ, s2·ψ)
    //   s1/s2 = 姿态自变量符号，D_r = 电机行符号，D_c = 关节列符号
    struct Cand
    {
      int s1, s2, r1, r2, c1, c2;
      double resid;
    };
    std::vector<Cand> cands, acands;
    for (int s1 : { 1, -1 })
      for (int s2 : { 1, -1 })
        for (int r1 : { 1, -1 })
          for (int r2 : { 1, -1 })
            for (int c1 : { 1, -1 })
              for (int c2 : { 1, -1 })
              {
                cands.push_back({ s1, s2, r1, r2, c1, c2, 0.0 });
              }
    for (int s1 : { 1, -1 })
      for (int s2 : { 1, -1 })
        for (int r1 : { 1, -1 })
          for (int r2 : { 1, -1 })
          {
            acands.push_back({ s1, s2, r1, r2, 1, 1, 0.0 });
          }
    double h1h2J = 0.0;
    for (int ip = -3; ip <= 3; ++ip)
    {
      for (int ir = -3; ir <= 3; ++ir)
      {
        const double pitch = ip * 0.1, roll = ir * 0.1;
        const MappingResult rR = rightH1.evaluate(pitch, roll, false);
        const MappingResult rH2 = rightH2.evaluate(pitch, roll, false);
        if (!rR.ok || !rH2.ok)
        {
          continue;
        }
        for (Cand& cd : cands)
        {
          const MappingResult rL = left.evaluate(cd.s1 * pitch, cd.s2 * roll, false);
          if (!rL.ok)
          {
            continue;
          }
          Eigen::Matrix2d Dr = Eigen::Vector2d(cd.r1, cd.r2).asDiagonal();
          Eigen::Matrix2d Dc = Eigen::Vector2d(cd.c1, cd.c2).asDiagonal();
          cd.resid = std::max(cd.resid, (rR.J - Dr * rL.J * Dc).cwiseAbs().maxCoeff());
        }
        for (Cand& cd : acands)
        {
          const MappingResult rL = left.evaluate(cd.s1 * pitch, cd.s2 * roll, false);
          if (!rL.ok)
          {
            continue;
          }
          Eigen::Vector2d Dr(cd.r1, cd.r2);
          cd.resid = std::max(cd.resid, (rR.motorAngles - Dr.cwiseProduct(rL.motorAngles)).cwiseAbs().maxCoeff());
        }
        h1h2J = std::max(h1h2J, (rR.J - rH2.J).cwiseAbs().maxCoeff());
      }
    }
    auto best = [](const std::vector<Cand>& v) -> Cand {
      return *std::min_element(v.begin(), v.end(),
                               [](const Cand& a, const Cand& b) { return a.resid < b.resid; });
    };
    const Cand bj = best(cands), ba = best(acands);
    std::cout << "[T6] 镜像关系式（数值判定）: J_R(φ,ψ) = diag(" << bj.r1 << "," << bj.r2 << ")·J_L("
              << (bj.s1 > 0 ? "+" : "-") << "φ," << (bj.s2 > 0 ? "+" : "-") << "ψ)·diag(" << bj.c1
              << "," << bj.c2 << ")   残差 " << fmt(bj.resid, 3) << "\n";
    std::cout << "[T6] 电机角关系式: θ_R(φ,ψ) = diag(" << ba.r1 << "," << ba.r2 << ")·θ_L("
              << (ba.s1 > 0 ? "+" : "-") << "φ," << (ba.s2 > 0 ? "+" : "-") << "ψ)   残差 "
              << fmt(ba.resid, 3) << "\n";
    const std::string jRule = "J_R(φ,ψ)=diag(" + std::to_string(bj.r1) + "," + std::to_string(bj.r2) +
                              ")·J_L(" + (bj.s1 > 0 ? "+" : "-") + std::string("φ,") +
                              (bj.s2 > 0 ? "+" : "-") + std::string("ψ)·diag(") +
                              std::to_string(bj.c1) + "," + std::to_string(bj.c2) + ")";
    record("T6", "mirror_rule_J_residual", bj.resid, 0.0, 1e-10, bj.resid < 1e-10, jRule);
    record("T6", "mirror_rule_theta_residual", ba.resid, 0.0, 1e-10, ba.resid < 1e-10,
           "θ_R=diag(r1,r2)·θ_L(s1φ,s2ψ)");
    std::vector<Cand> sorted = cands;
    std::sort(sorted.begin(), sorted.end(),
              [](const Cand& a, const Cand& b) { return a.resid < b.resid; });
    // 行列同反号为等价编码（两次 −1 相消），另按姿态符号分组看关系式是否唯一
    double otherPose = 1e30;
    for (const Cand& cd : cands)
    {
      if (cd.s1 != bj.s1 || cd.s2 != bj.s2)
      {
        otherPose = std::min(otherPose, cd.resid);
      }
    }
    info("T6", "second_best_J_relation_residual", sorted[1].resid,
         "与最优等价的符号编码（行/列同反号），非独立关系式");
    info("T6", "best_residual_other_pose_signs", otherPose,
         "姿态符号不同者中最小残差（>>0 即姿态符号关系唯一）");
    info("T6", "max|J_H1-J_H2|", h1h2J, "两假设可分辨性（越大越可分辨）");
    // 两假设在 6.3.2 算例姿态下的电机力矩差
    const Eigen::Vector2d load(120.0, 80.0);
    Eigen::Vector2d t1, t2;
    rightH1.motorTorques(0.30, 0.30, load, t1);
    rightH2.motorTorques(0.30, 0.30, load, t2);
    std::cout << "[T6] (0.30,0.30)@120,80  H1=(" << fmt(t1[0], 2) << "," << fmt(t1[1], 2)
              << ")  H2=(" << fmt(t2[0], 2) << "," << fmt(t2[1], 2) << ") N·m\n";
    info("T6", "H1_vs_H2_short_Nm_diff", t1[0] - t2[0], "差异量化");
    info("T6", "H1_vs_H2_long_Nm_diff", t1[1] - t2[1], "差异量化");
  }

  // ---------- T7 历史仿真姿态扩展 ----------
  if (!poseCsv.empty())
  {
    auto trim = [](std::string v) {
      while (!v.empty() && (v.back() == '\r' || v.back() == '\n' || v.back() == ' '))
      {
        v.pop_back();
      }
      return v;
    };
    std::ifstream in(poseCsv);
    std::ofstream out(outDir + "/historical_pose_validation.csv");
    out << "run,side,pitch_rad,roll_rad,tag,reachable,cond2,min_singular,"
            "max_J_abs_diff,short_limit_Nm,long_limit_Nm,"
            "short_Nm_at_120_80,long_Nm_at_120_80,roundtrip_rel_err,in_urdf_limit\n";
    std::string line;
    std::getline(in, line);  // 表头
    // 分层统计：URDF 限位内（俯仰 -0.78~0.57、滚转 ±0.35）为结论层，限位外为倒地/失效试次记录层
    const double pLo = -0.78, pHi = 0.57, rLim = 0.35;
    long n = 0, unreachIn = 0, unreachOut = 0, inN = 0, outN = 0, over30 = 0;
    double condMaxIn = 0.0, condMaxOut = 0.0, jDiffMaxIn = 0.0, jDiffMaxOut = 0.0, rtMaxIn = 0.0;
    double svMinIn = 1e30, ppMinIn = 1e30, ppMaxIn = -1e30, prMinIn = 1e30, prMaxIn = -1e30;
    while (std::getline(in, line))
    {
      std::stringstream ss(line);
      std::string run, side, sp, sr, stp, str_, tag;
      std::getline(ss, run, ',');
      std::getline(ss, side, ',');
      std::getline(ss, sp, ',');
      std::getline(ss, sr, ',');
      std::getline(ss, stp, ',');
      std::getline(ss, str_, ',');
      std::getline(ss, tag, ',');
      run = trim(run); side = trim(side); tag = trim(tag);
      if (trim(sp).empty() || trim(sr).empty())
      {
        continue;
      }
      const double pitch = std::stod(trim(sp)), roll = std::stod(trim(sr));
      const bool inLimit = (pitch >= pLo && pitch <= pHi && std::abs(roll) <= rLim);
      (inLimit ? inN : outN) += 1;
      ++n;
      const MappingResult r = left.evaluate(pitch, roll, false);
      if (!r.ok)
      {
        (inLimit ? unreachIn : unreachOut) += 1;
        out << run << "," << side << "," << fmt(pitch) << "," << fmt(roll) << "," << tag
            << ",0,nan,nan,nan,nan,nan,nan,nan,nan," << (inLimit ? 1 : 0) << "\n";
        continue;
      }
      Eigen::Matrix2d Jn;
      left.jacobianNumeric(pitch, roll, Jn, 1e-7);
      const double jd = (Jn - r.J).cwiseAbs().maxCoeff();
      const Eigen::Vector2d load(120.0, 80.0);
      const Eigen::Vector2d tm = r.B * load;
      Eigen::Vector2d tq = r.J.transpose() * tm, tm2 = r.B * tq;
      const double rt = (tm2 - tm).norm() / std::max(tm.norm(), 1e-12);
      const double pp = left.pureAxisLimit(pitch, roll, 0, kTauPeak);
      const double pr = left.pureAxisLimit(pitch, roll, 1, kTauPeak);
      if (inLimit)
      {
        condMaxIn = std::max(condMaxIn, r.cond2);
        jDiffMaxIn = std::max(jDiffMaxIn, jd);
        rtMaxIn = std::max(rtMaxIn, rt);
        svMinIn = std::min(svMinIn, r.minSingularValue);
        ppMinIn = std::min(ppMinIn, pp); ppMaxIn = std::max(ppMaxIn, pp);
        prMinIn = std::min(prMinIn, pr); prMaxIn = std::max(prMaxIn, pr);
        if (std::abs(pitch) > 0.30)
        {
          ++over30;
        }
      }
      else
      {
        condMaxOut = std::max(condMaxOut, r.cond2);
        jDiffMaxOut = std::max(jDiffMaxOut, jd);
      }
      out << run << "," << side << "," << fmt(pitch) << "," << fmt(roll) << "," << tag << ",1,"
          << fmt(r.cond2, 6) << "," << fmt(r.minSingularValue, 6) << "," << fmt(jd, 12) << ","
          << fmt(pp, 4) << "," << fmt(pr, 4) << "," << fmt(tm[0], 4) << "," << fmt(tm[1], 4) << ","
          << fmt(rt, 3) << "," << (inLimit ? 1 : 0) << "\n";
    }
    std::cout << "[T7] 历史姿态 n=" << n << "（限位内 " << inN << " / 限位外 " << outN << "）\n"
              << "     限位内不可达 " << unreachIn << "，限位外不可达 " << unreachOut
              << "，限位内 |φ|>0.30 样本 " << over30 << "\n"
              << "     限位内 cond_max=" << fmt(condMaxIn, 3) << " Jdiff_max=" << fmt(jDiffMaxIn, 3)
              << " 回代=" << fmt(rtMaxIn, 3) << "；限位外 cond_max=" << fmt(condMaxOut, 3)
              << " Jdiff_max=" << fmt(jDiffMaxOut, 3) << "\n";
    record("T7", "historical_pose_count", double(n), 0.0, 0.0, n > 0);
    record("T7", "in_limit_unreachable", double(unreachIn), 0.0, 0.5, unreachIn == 0,
           "URDF 限位内必须全部可达");
    record("T7", "in_limit_abs_pitch_over_0.30", double(over30), 0.0, 0.0, over30 > 0,
           "覆盖 |俯仰|>0.30 rad 样本");
    record("T7", "in_limit_cond_max", condMaxIn, 0.0, 2.5, condMaxIn < 2.5);
    record("T7", "in_limit_max_J_abs_diff", jDiffMaxIn, 0.0, 1e-7, jDiffMaxIn < 1e-7,
           "解析 vs 中心差分 h=1e-7");
    record("T7", "in_limit_roundtrip_rel_err", rtMaxIn, 0.0, 1e-12, rtMaxIn < 1e-12);
    record("T7", "in_limit_min_singular", svMinIn, 0.0, 1e30, svMinIn > 1e-3, "远离奇异阈值 1e-3");
    info("T7", "in_limit_pure_pitch_Nm_range_min", ppMinIn, "限位内纯俯仰截距范围下限");
    info("T7", "in_limit_pure_pitch_Nm_range_max", ppMaxIn, "限位内纯俯仰截距范围上限");
    info("T7", "in_limit_pure_roll_Nm_range_min", prMinIn, "限位内纯滚转截距范围下限");
    info("T7", "in_limit_pure_roll_Nm_range_max", prMaxIn, "限位内纯滚转截距范围上限");
    info("T7", "out_limit_samples", double(outN), "限位外（倒地/失效试次）样本数，仅记录");
    info("T7", "out_limit_unreachable", double(unreachOut), "限位外不可达数，仅记录");
    info("T7", "out_limit_cond_max", condMaxOut, "限位外条件数最大值，仅记录");
    info("T7", "out_limit_max_J_abs_diff", jDiffMaxOut, "限位外解析-数值差，仅记录");
  }

  // ---------- 输出 ----------
  {
    std::ofstream csv(outDir + "/error_stats.csv");
    csv << "test,metric,value,reference,tol,verdict\n";
    for (const StatRow& r : g_rows)
    {
      csv << r.test << "," << r.metric << "," << r.value << "," << r.ref << "," << r.tol << ","
          << r.verdict << "\n";
    }
    std::cout << "\n[summary] checks=" << g_rows.size() << " fail=" << g_fail << "\n";
    std::cout << "[out] " << outDir << "/error_stats.csv\n";
    if (!poseCsv.empty())
    {
      std::cout << "[out] " << outDir << "/historical_pose_validation.csv\n";
    }
    std::cout << "[out] " << outDir << "/grid_check.csv\n";
  }
  return g_fail == 0 ? 0 : 1;
}
