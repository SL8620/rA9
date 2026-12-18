import mujoco as mj
import numpy as np
import os
from .mujoco_base import MuJoCoBase
from mujoco.glfw import glfw
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray,Bool,Int8MultiArray,Float64
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
import time
from ros2pkg.api import get_prefix_path
from scipy.spatial.transform import Rotation as R
from threading import Thread
from rclpy.time import Time
import array

init_joint_pos = np.array([0.0, 0.0, -0.37, 0.90, -0.53, 0, 0.0, 0.0, -0.37, 0.90, -0.53, 0])
init_base_pos = np.array([0, 0, 0.955])
init_base_eular_zyx = np.array([0.0, -0., 0.0])
imu_eular_bias = np.array([0.0, 0.0, 0.0])

class HumanoidSim(MuJoCoBase):
  def __init__(self, xml_path = str):

    super().__init__(xml_path)
    
    self.node = Node('hector_sim')
    self.simend = 1000.0
    self.sim_rate = 1000.0
    # print('Total number of DoFs in the model:', self.model.nv)
    # print('Generalized positions:', self.data.qpos)  
    # print('Generalized velocities:', self.data.qvel)
    # print('Actuator forces:', self.data.qfrc_actuator)
    # print('Actoator controls:', self.data.ctrl)
    # mj.set_mjcb_control(self.controller)
    # * Set subscriber and publisher

    # initialize target joint position, velocity, and torque
    self.targetPos = init_joint_pos
    self.targetVel = np.zeros(12)
    self.targetTorque = np.zeros(12)
    self.targetKp = np.zeros(12)
    self.targetKd = np.zeros(12)
    # P3 力矩链快照（与 data.ctrl 同步），发布侧禁止重读回调缓存
    self.chainFf = np.zeros(12)
    self.chainKp = np.zeros(12)
    self.chainKd = np.zeros(12)
    self.chainQref = np.zeros(12)
    self.chainVref = np.zeros(12)
    self.chainQ = np.zeros(12)
    self.chainQd = np.zeros(12)
    self.chainCtrl = np.zeros(12)
    import threading
    self.cacheLock = threading.Lock()  # P3：缓存一致性锁（回调写/步进读）

    self.pubJoints = self.node.create_publisher(Float32MultiArray, '/jointsPosVel', 2)
    self.pubOdom = self.node.create_publisher(Odometry, '/ground_truth/state', 2)
    self.pubImu = self.node.create_publisher(Imu, '/imu', 2)
    # /realTorque = 执行器实际出力 qfrc_actuator[-12:]（广义力，已在关节 dof 上），
    # 对应真机侧的"实测/估计力矩"，sim-to-real 力矩对比用这个。
    # ⚠️ 2026-10-12 语义变更：此前误发 data.ctrl（= 前馈+PD 的**控制输入**），
    #    与执行器出力无关，"力矩跟踪误差"实为 PD 修正量，指标恒等式化。
    #    旧语义保留至 /controlInput，PD 修正诊断仍可复算。
    #    既有 run（sim_base_*_0x 等）的 /realTorque 是旧语义，与新数据不可比。
    self.pubRealTorque = self.node.create_publisher(Float32MultiArray, '/realTorque', 2)
    # /controlInput = data.ctrl = τ_ff + Kp·Δq + Kd·Δv（控制输入，未含执行器动态）
    self.pubControlInput = self.node.create_publisher(Float32MultiArray, '/controlInput', 2)
    self.pubSimState = self.node.create_publisher(Bool,'/pauseFlag', 2)
    # 实测接触标志，长度 4：[l_foot_toe, r_foot_toe, l_foot_heel, r_foot_heel]（同 ModelSettings.h 的 contactNames3DoF）
    self.pubContactFlag = self.node.create_publisher(Int8MultiArray, '/simContactFlag', 2)
    # 仿真时间戳（秒），500Hz 仿真节拍随 500Hz 发布块一起发：RTF 跨度法测量用
    self.pubSimTime = self.node.create_publisher(Float64, '/sim_time', 2)
    # P3 力矩链同步记录：每物理发布帧一条，含物理步号与力矩链各成分（详见发布处注释）
    self.pubTorqueChain = self.node.create_publisher(Float32MultiArray, '/torque_chain', 2)
    # 扰动注入 /sim_push：Float64MultiArray [fx,fy,fz, mx,my,mz, duration_ms]
    # （N, N·m, ms）。以 wrench 形式施加在 base_link（躯干）上；作用点高于质心
    # 由调用方以力矩补偿表达（M = r×F，r=作用点相对躯干 CoM 的偏移，如侧向推
    # 作用于躯干顶部 r=(0,0,0.3) → Mx=−0.3·Fy）。持续时长按**仿真时间**计，
    # 到期自动清零。C6 扰动实验（C6交付需求 A2）用。
    self.push_body_id = mj.mj_name2id(self.model, mj.mjtObj.mjOBJ_BODY, 'base_link')
    self.push_wrench = np.zeros(6)
    self.push_left_s = 0.0
    self.push_dur_s = 0.0
    self.push_trigger = -2.0              # 未设置；-1=收到即施
    self.node.create_subscription(Float32MultiArray, "/sim_push", self.pushCallback, 2)
    self.pubPushFired = self.node.create_publisher(Float64, '/sim_push_fired', 2)
    # 缓存上一步接触状态，供 500Hz 发布分支复用（在 1kHz step 中更新）
    self.contactFlag = Int8MultiArray()
    self.contactFlag.data = array.array('b', [0, 0, 0, 0])

    self.node.create_subscription(Float32MultiArray, "/targetTorque", self.targetTorqueCallback,2) 
    self.node.create_subscription(Float32MultiArray, "/targetPos", self.targetPosCallback,2) 
    self.node.create_subscription(Float32MultiArray, "/targetVel", self.targetVelCallback,2)
    self.node.create_subscription(Float32MultiArray, "/targetKp", self.targetKpCallback,2)
    self.node.create_subscription(Float32MultiArray, "/targetKd", self.targetKdCallback,2)
    # 脚本化暂停控制：/pauseCmd True=暂停 False=继续（默认启动即暂停，
    # 键盘 SPACE 仍可切换；实验脚本用本话题解除，免去手动按键）。
    # 注意：回调只置"请求"，由 simulate() 渲染线程按 SPACE 键完全相同的
    # 代码路径消费（置位 + mj_forward）—— 早期版本在自旋线程直接置位
    # pause_flag，机器人解暂停后 1.5s 内发散，机制差异未排除前不得回退。
    self.pause_request = None
    self.node.create_subscription(Bool, "/pauseCmd", lambda m: setattr(self, 'pause_request', bool(m.data)), 2)
    # /resetCmd: 复位机器人到初始站立状态（等价 MuJoCo 窗口 BACKSPACE 的
    # 语义但用与 __init__ 相同的初始位形）。请求同样由渲染线程消费。
    self.reset_request = False
    self.node.create_subscription(Bool, "/resetCmd", lambda m: setattr(self, 'reset_request', True), 2)
    # 批量实验模式：render:=false 跳过渲染/vsync（见 simulate() 内注释，
    # 渲染节拍会把物理拖到 ~0.5× 墙钟导致控制器失稳）
    self.render_enabled = self.node.declare_parameter('render', True).value and self.window is not None
    # 关 vsync：swap_buffers 在 vsync 下每帧阻塞到下一个垂直消隐（~16.7ms @60Hz），
    # 而外层每帧只推进 1/60s 仿真时间，物理会被渲染节拍拖慢（见 simulate() 注释）。
    # 批处理模式（render:=false）本就跳过 swap，不受影响。
    if self.render_enabled:
      glfw.swap_interval(0)
    #set the initial joint position
    self.data.qpos[:3] = init_base_pos
    # init rpy to init quaternion
    # scipy 的 as_quat() 返回 (x,y,z,w)，而 MuJoCo qpos[3:7] 需要 (w,x,y,z)，必须显式转换
    q_xyzw = R.from_euler('xyz', init_base_eular_zyx).as_quat()
    self.data.qpos[3:7] = np.array([q_xyzw[3], q_xyzw[0], q_xyzw[1], q_xyzw[2]])
    self.data.qpos[-12:] = init_joint_pos

    self.data.qvel[:3] = np.array([0, 0, 0])
    self.data.qvel[-12:] = np.zeros(12)

    # * show the model
    mj.mj_step(self.model, self.data)
    # enable contact force visualization
    self.opt.flags[mj.mjtVisFlag.mjVIS_CONTACTFORCE] = True

    # get framebuffer viewport
    if self.window is not None:
      viewport_width, viewport_height = glfw.get_framebuffer_size(
          self.window)
      viewport = mj.MjrRect(0, 0, viewport_width, viewport_height)
      # Update scene and render
      mj.mjv_updateScene(self.model, self.data, self.opt, None, self.cam,
                          mj.mjtCatBit.mjCAT_ALL.value, self.scene)
      mj.mjr_render(viewport, self.scene, self.context)
    

    

  def updateContactFlag(self):
    # 判定两只脚的 sole geom（left_sole / right_sole）是否与地面接触。
    # 顺序同 contactNames3DoF：[l_foot_toe, r_foot_toe, l_foot_heel, r_foot_heel]。
    # 说明：toe 与 heel 两个 site 位于同一个 sole box geom 上，而 MuJoCo 每对 geom 只生成一个接触点，
    # 因此无法据单个接触点区分 toe/heel（压力中心偏移会让 heel 标志误报）。
    # 这里按"整只脚是否触地"判定，同一只脚的 toe/heel 置为相同值——这是模型能可靠观测的物理量。
    ground_gid = mj.mj_name2id(self.model, mj.mjtObj.mjOBJ_GEOM, 'ground')
    sole_gid = {
      'l': mj.mj_name2id(self.model, mj.mjtObj.mjOBJ_GEOM, 'left_sole'),
      'r': mj.mj_name2id(self.model, mj.mjtObj.mjOBJ_GEOM, 'right_sole'),
    }

    touched = {'l': False, 'r': False}
    for c in range(self.data.ncon):
      con = self.data.contact[c]
      for side in ('l', 'r'):
        g = sole_gid[side]
        if (con.geom1 == g and con.geom2 == ground_gid) or (con.geom2 == g and con.geom1 == ground_gid):
          touched[side] = True

    # [l_foot_toe, r_foot_toe, l_foot_heel, r_foot_heel]
    self.contactFlag.data[0] = 1 if touched['l'] else 0
    self.contactFlag.data[1] = 1 if touched['r'] else 0
    self.contactFlag.data[2] = self.contactFlag.data[0]
    self.contactFlag.data[3] = self.contactFlag.data[1]

  def pushCallback(self, data):
    # [fx,fy,fz, mx,my,mz, duration_ms, trigger_sim_time]；duration 按仿真时间计。
    # trigger_sim_time（可省略=立即）使消息可**重复发布**而只生效一次——
    # 关键命令必须对抗 DDS 发现竞态，但重复施力会毁实验，故用触发时刻幂等。
    v = list(data.data)
    if len(v) < 7:
      return
    trigger = float(v[7]) if len(v) >= 8 else -1.0
    if trigger == self.push_trigger:      # 重复消息（发现竞态期间的重发），忽略
      return
    self.push_trigger = trigger
    self.push_wrench = np.array(v[:6], dtype=float)
    self.push_dur_s = float(v[6]) * 1e-3
    self.push_left_s = 0.0                # 等触发时刻再施力

  def targetTorqueCallback(self, data):
    with self.cacheLock:
        self.targetTorque = np.array(list(data.data))

  def targetPosCallback(self, data):
    with self.cacheLock:
        self.targetPos = np.array(list(data.data))

  def targetVelCallback(self, data):
    with self.cacheLock:
        self.targetVel = np.array(list(data.data)) 

  def targetKpCallback(self, data):
    with self.cacheLock:
        self.targetKp = np.array(list(data.data))

  def targetKdCallback(self, data):
    with self.cacheLock:
        self.targetKd = np.array(list(data.data))

  def reset(self):
    # Set camera configuration
    self.cam.azimuth = 89.608063
    self.cam.elevation = -11.588379
    self.cam.distance = 5.0
    self.cam.lookat = np.array([0.0, 0.0, 1.5])

  def thread_spin(self):
    rclpy.spin(self.node)

  # def controller(self, model, data):
  #   self.data.ctrl[0] = 100
  #   pass


  def simulate(self):
    th_spin = Thread(target=HumanoidSim.thread_spin,args=(self,))
    th_spin.start()
    publish_time = self.data.time
    # 墙钟节拍：每 1/sim_rate 墙钟秒推进一个物理步（timestep 0.001、sim_rate 1000
    # → RTF=1）。欠账**有界追赶**：渲染/发布停顿造成的落后在恢复后补步；
    # 仅断点/系统级停顿（欠账 > MAX_CATCHUP_S）才裁剪。旧版 >0.1s 直接丢弃欠账，
    # 把每次停顿永久计入 RTF 亏损（实测 0.018~0.908 逐次随机，控制器按墙钟跑、
    # 时间基准不一致 → 自动 run 翻倒，见 deliverables/C6/analysis/NOTE.md §7）。
    MAX_CATCHUP_S = 0.1
    next_step_wall = time.perf_counter()
    while self.window is None or not glfw.window_should_close(self.window):
      # 暂停期间保持墙钟锚点：解暂停不补跑暂停时长（否则一次性快进 0.1s 仿真）
      if self.pause_flag:
        next_step_wall = time.perf_counter()
      # 消费 /pauseCmd 请求 —— 与 SPACE 键盘回调完全相同的路径（置位 + mj_forward）
      if self.pause_request is not None:
        self.pause_flag = self.pause_request
        self.pause_request = None
        mj.mj_forward(self.model, self.data)
      # 消费 /resetCmd 请求：复位到与 __init__ 相同的初始站立状态
      if self.reset_request:
        self.reset_request = False
        self.data.qpos[:3] = init_base_pos
        q_xyzw = R.from_euler('xyz', init_base_eular_zyx).as_quat()
        self.data.qpos[3:7] = np.array([q_xyzw[3], q_xyzw[0], q_xyzw[1], q_xyzw[2]])
        self.data.qpos[-12:] = init_joint_pos
        self.data.qvel[:] = np.zeros_like(self.data.qvel)
        mj.mj_forward(self.model, self.data)
      simstart = self.data.time

      while (self.data.time - simstart <= 1.0/60.0 and not self.pause_flag):
        if (self.pause_flag==False and self.pause_flag_last ==True):
          simState = Bool()
          simState.data = self.pause_flag
          self.pause_flag_last = self.pause_flag
          self.pubSimState.publish(simState)
        now = time.perf_counter()
        if now >= next_step_wall:
          # MIT control（P3：锁内整体快照后计算，保证 ctrl 与 /torque_chain 同源同刻）
          # ROS 回调线程逐话题更新 target* 缓存；若 ctrl 与记录分次取值，会出现
          # ff/pd 分解竞态（实测 121 N·m 级假 PD、13.5% 帧不自洽）。
          with self.cacheLock:
            ff_loc = np.array(self.targetTorque, dtype=float, copy=True)
            kp_loc = np.array(self.targetKp, dtype=float, copy=True)
            kd_loc = np.array(self.targetKd, dtype=float, copy=True)
            qref_loc = np.array(self.targetPos, dtype=float, copy=True)
            vref_loc = np.array(self.targetVel, dtype=float, copy=True)
            q_loc = np.array(self.data.qpos[-12:], dtype=float, copy=True)
            qd_loc = np.array(self.data.qvel[-12:], dtype=float, copy=True)
          self.data.ctrl[:] = ff_loc + kp_loc * (qref_loc - q_loc) + kd_loc * (vref_loc - qd_loc)
          self.chainFf, self.chainKp, self.chainKd = ff_loc, kp_loc, kd_loc
          self.chainQref, self.chainVref = qref_loc, vref_loc
          self.chainQ, self.chainQd = q_loc, qd_loc
          self.chainCtrl = np.array(self.data.ctrl[:], dtype=float, copy=True)
          # 扰动注入（按仿真时间计，到期清零；trigger_sim_time 幂等触发）
          if self.push_left_s <= 0.0 and self.push_dur_s > 0.0 and \
             (self.push_trigger < 0.0 or self.data.time >= self.push_trigger):
            self.push_left_s = self.push_dur_s
            self.push_dur_s = 0.0         # 已触发，防止再次启动
            # 回执：实际施力时刻（仿真时间）。时机以此为准，不信发布端的猜测
            firedMsg = Float64()
            firedMsg.data = self.data.time
            self.pubPushFired.publish(firedMsg)
          if self.push_left_s > 0.0:
            self.data.xfrc_applied[self.push_body_id] = self.push_wrench
            self.push_left_s -= self.model.opt.timestep
          else:
            self.data.xfrc_applied[self.push_body_id] = 0.0
          # Step simulation environment
          mj.mj_step(self.model, self.data)
          next_step_wall += 1.0 / self.sim_rate
          if now - next_step_wall > MAX_CATCHUP_S:
            next_step_wall = now - MAX_CATCHUP_S
        elif next_step_wall - now > 0.0005:
          # 空等 >0.5ms 时让出 CPU（短等待保持忙等以降低步进抖动）
          time.sleep(next_step_wall - now - 0.0002)

        
        if (self.data.time - publish_time >= 1.0 / 500.0):
          # * Publish joint positions and velocities
          jointsPosVel = Float32MultiArray()
          # get last 12 element of qpos and qvel
          qp = self.data.qpos[-12:].copy()
          qv = self.data.qvel[-12:].copy()
          jointsPosVel_ = np.concatenate((qp,qv))
          jointsPosVel.data = array.array( 'f' , jointsPosVel_.tolist())
          
          self.pubJoints.publish(jointsPosVel)
          # * Publish body pose
          bodyOdom = Odometry()
          pos = self.data.sensor('BodyPos').data.copy()

          #add imu bias
          # MuJoCo 传感器输出 (w,x,y,z)，scipy 需要 (x,y,z,w)，必须显式转换
          ori_wxyz = self.data.sensor('BodyQuat').data.copy()
          ori = R.from_quat(np.array([ori_wxyz[1], ori_wxyz[2], ori_wxyz[3], ori_wxyz[0]])).as_euler('xyz')
          ori += imu_eular_bias
          ori = R.from_euler('xyz', ori).as_quat()  # 返回 (x,y,z,w)

          vel = self.data.qvel[:3].copy()
          angVel = self.data.sensor('BodyGyro').data.copy()

          bodyOdom.header.stamp = self.node.get_clock().now().to_msg()
          bodyOdom.pose.pose.position.x = pos[0]
          bodyOdom.pose.pose.position.y = pos[1]
          bodyOdom.pose.pose.position.z = pos[2]
          bodyOdom.pose.pose.orientation.x = ori[0]
          bodyOdom.pose.pose.orientation.y = ori[1]
          bodyOdom.pose.pose.orientation.z = ori[2]
          bodyOdom.pose.pose.orientation.w = ori[3]
          bodyOdom.twist.twist.linear.x = vel[0]
          bodyOdom.twist.twist.linear.y = vel[1]
          bodyOdom.twist.twist.linear.z = vel[2]
          bodyOdom.twist.twist.angular.x = angVel[0]
          bodyOdom.twist.twist.angular.y = angVel[1]
          bodyOdom.twist.twist.angular.z = angVel[2]
          self.pubOdom.publish(bodyOdom)

          bodyImu = Imu()
          acc = self.data.sensor('BodyAcc').data.copy()
          bodyImu.header.stamp = self.node.get_clock().now().to_msg()
          bodyImu.angular_velocity.x = angVel[0]
          bodyImu.angular_velocity.y = angVel[1]
          bodyImu.angular_velocity.z = angVel[2]
          bodyImu.linear_acceleration.x = acc[0]
          bodyImu.linear_acceleration.y = acc[1]
          bodyImu.linear_acceleration.z = acc[2]
          bodyImu.orientation.x = ori[0]
          bodyImu.orientation.y = ori[1]
          bodyImu.orientation.z = ori[2]
          bodyImu.orientation.w = ori[3]
          bodyImu.orientation_covariance = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
          bodyImu.angular_velocity_covariance = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
          bodyImu.linear_acceleration_covariance = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
          self.pubImu.publish(bodyImu)

          self.updateContactFlag()
          self.pubContactFlag.publish(self.contactFlag)
          # /sim_time：仿真时间戳（秒）。RTF = Δsim_time/Δwall（跨度法）。
          # 条数法不可信——录包有 ~20% 整批丢包（2026-10-09 实测 7480/9320，
          # 旧"RTF 0.015~0.759"结论全是条数法×丢包的伪影）。
          simTimeMsg = Float64()
          simTimeMsg.data = self.data.time
          self.pubSimTime.publish(simTimeMsg)

          # /realTorque：执行器实际出力。qfrc_actuator 是 nv 维广义力，
          # nv=18 = 浮动基 6 + 12 关节，关节分量取 [-12:]（顺序与 ctrl 对齐已验证）。
          # 与 data.ctrl 的差别 = MuJoCo 对 ctrlrange/actuatorfrcrange 的截断
          # （未含传动效率/摩擦，本仿真目前也未建模）。
          # ⚠️ 与 500Hz 块同发：旧版在外层循环按 1/40s 发，受外层 ~60Hz 墙钟节拍
          #    限制实得 29.4Hz，漏掉 37~59% 力矩峰值（2026-10-12 实测）。
          realTorque = Float32MultiArray()
          realTorque.data = array.array('f', self.data.qfrc_actuator[-12:].tolist())
          self.pubRealTorque.publish(realTorque)
          # /controlInput：控制输入 τ_ff + Kp·Δq + Kd·Δv（执行器前的指令量，
          # 旧 /realTorque 语义，保留用于 PD 修正诊断）
          controlInput = Float32MultiArray()
          controlInput.data = array.array('f', self.data.ctrl[:].tolist())
          self.pubControlInput.publish(controlInput)

          # /torque_chain（P3）：同帧原子记录力矩链各成分，消除跨话题对齐误差。
          # 布局（98 float32）：[0] 物理步号 = data.time/步长，[1] sim_time，
          #   [2:14]   前馈 τ_ff（最近收到的 /targetTorque，WBC 周期保持）
          #   [14:26]  PD 修正量 = data.ctrl − τ_ff（本物理步实际值）
          #   [26:38]  合成输入 data.ctrl
          #   [38:50]  执行器出力 qfrc_actuator[-12:]（含钳制）
          #   [50:62]  实测关节角 qpos[-12:]，[62:74] 实测关节速度 qvel[-12:]
          #   [74:86]  关节参考 targetPos（含 0.5·x_a·dt² 与零位偏置）
          #   [86:98]  速度参考 targetVel（含 x_a·dt）
          # 用快照（与 ctrl 同刻）分解；qfrc_actuator 取当前步实际出力
          ctrl_now = self.chainCtrl.tolist()
          ff_now = self.chainFf.tolist()
          chain = [float(self.data.time / self.model.opt.timestep), float(self.data.time)]
          chain += ff_now
          chain += [c - f for c, f in zip(ctrl_now, ff_now)]
          chain += ctrl_now
          chain += self.data.qfrc_actuator[-12:].tolist()
          chain += self.chainQ.tolist()
          chain += self.chainQd.tolist()
          chain += self.chainQref.tolist()
          chain += self.chainVref.tolist()
          torqueChain = Float32MultiArray()
          torqueChain.data = array.array('f', chain)
          self.pubTorqueChain.publish(torqueChain)

          publish_time = self.data.time

      if self.data.time >= self.simend:
          break
      if self.pause_flag:
        # publish the state even if the simulation is paused
        # * Publish joint positions and velocities
        jointsPosVel = Float32MultiArray()
        
        # get last 12 element of qpos and qvel
        qp = self.data.qpos[-12:].copy()
        qv = self.data.qvel[-12:].copy()
        jointsPosVel_ = np.concatenate((qp,qv))
        jointsPosVel.data = array.array( 'f' , jointsPosVel_.tolist())
        

        self.pubJoints.publish(jointsPosVel)
        # * Publish body pose
        bodyOdom = Odometry()
        pos = self.data.sensor('BodyPos').data.copy()

        #add imu bias
        ori = self.data.sensor('BodyQuat').data.copy()
        ori = R.from_quat(ori).as_euler('xyz')
        ori += imu_eular_bias
        ori = R.from_euler('xyz', ori).as_quat()

        vel = self.data.qvel[:3].copy()
        angVel = self.data.sensor('BodyGyro').data.copy()
        bodyOdom.header.stamp = self.node.get_clock().now().to_msg()
        bodyOdom.pose.pose.position.x = pos[0]
        bodyOdom.pose.pose.position.y = pos[1]
        bodyOdom.pose.pose.position.z = pos[2]
        bodyOdom.pose.pose.orientation.x = ori[1]
        bodyOdom.pose.pose.orientation.y = ori[2]
        bodyOdom.pose.pose.orientation.z = ori[3]
        bodyOdom.pose.pose.orientation.w = ori[0]
        bodyOdom.twist.twist.linear.x = 0.0
        bodyOdom.twist.twist.linear.y = 0.0
        bodyOdom.twist.twist.linear.z = 0.0
        bodyOdom.twist.twist.angular.x = 0.0
        bodyOdom.twist.twist.angular.y = 0.0
        bodyOdom.twist.twist.angular.z = 0.0
        self.pubOdom.publish(bodyOdom)

        bodyImu = Imu()
        bodyImu.header.stamp = self.node.get_clock().now().to_msg()
        bodyImu.angular_velocity.x = 0.0
        bodyImu.angular_velocity.y = 0.0
        bodyImu.angular_velocity.z = 0.0
        bodyImu.linear_acceleration.x = 0.0
        bodyImu.linear_acceleration.y = 0.0
        bodyImu.linear_acceleration.z = 9.81
        bodyImu.orientation.x = ori[1]
        bodyImu.orientation.y = ori[2]
        bodyImu.orientation.z = ori[3]
        bodyImu.orientation.w = ori[0]
        self.pubImu.publish(bodyImu)
        
      # render:=false 时跳过渲染与 swap_buffers：渲染 + vsync 交换缓冲每帧
      # 阻塞 ~16.7ms，而每帧只推进 1/60s 仿真时间，物理被钉死在 ~0.5× 墙钟；
      # 控制器按墙钟运行，对着慢放的植物整定平衡回路必然失稳（实测 0.56×
      # 时解暂停 1.5s 内发散、力矩打满 320Nm）。跳过后物理回到 1× 墙钟。
      if self.render_enabled:
        viewport_width, viewport_height = glfw.get_framebuffer_size(
            self.window)
        viewport = mj.MjrRect(0, 0, viewport_width, viewport_height)

        # Update scene and render
        mj.mjv_updateScene(self.model, self.data, self.opt, None, self.cam,
                            mj.mjtCatBit.mjCAT_ALL.value, self.scene)
        mj.mjr_render(viewport, self.scene, self.context)

        # swap OpenGL buffers (blocking call due to v-sync)
        glfw.swap_buffers(self.window)

      # process pending GUI events, call GLFW callbacks
      if self.window is not None:
        glfw.poll_events()

    if self.window is not None:
      glfw.terminate()
    # 先 shutdown 让 rclpy.spin() 返回，再 join；否则 spin 线程永不退出，进程只能被 Ctrl+C 杀死
    rclpy.shutdown()
    th_spin.join()

def main():
    # ros init
    rclpy.init()
    hector_desc_path = get_prefix_path('humanoid_legged_description')
    xml_path = hector_desc_path + "/share/humanoid_legged_description/mjcf/humanoid_legged_control_.xml"
    # MJCXML_PATH 覆盖：sim-to-real 模型失配实验（质量/惯量/质心扰动植物模型，
    # 控制器仍用名义 URDF）。见 scripts/gen_perturbed_mjcf.py
    xml_path = os.environ.get("MJCXML_PATH", xml_path)


    sim = HumanoidSim(xml_path)#创建仿真节点
    sim.reset()
    
    sim.simulate()

    # rclpy 已在 simulate() 退出时 shutdown
    sim.node.destroy_node()

if __name__ == "__main__":
    main()