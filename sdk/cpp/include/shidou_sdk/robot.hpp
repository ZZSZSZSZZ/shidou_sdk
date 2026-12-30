#pragma once

#include <concepts>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "shidou/spec/messages.hpp"
#include "shidou_sdk/assets.hpp"
#include "shidou_sdk/client.hpp"
#include "shidou_sdk/json.hpp"
#include "shidou_sdk/subscription.hpp"

namespace shidou::sdk {

/// 三维位姿：位置单位为米（m），姿态为单位四元数 (qx, qy, qz, qw)。
struct Pose {
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
  double qx = 0.0;
  double qy = 0.0;
  double qz = 0.0;
  double qw = 1.0;

  /// 转换为协议层 Pose 消息。
  shidou::v1::Pose to_proto() const;
  /// 从协议位姿 JSON 构造 Pose（兼容嵌套 "pose" 与扁平 "position"/"orientation"）。
  static Pose from_json(const Json& payload);
};

/// 逆运动学（IK）求解结果。
struct IkSolution {
  bool ok = false;                        ///< 是否成功收敛求得有效逆解。
  std::vector<double> positions;          ///< 求得的各关节目标角（rad）。
  std::vector<std::string> joint_names;   ///< 对应的规范关节名列表。
  std::uint32_t iterations = 0;           ///< 数值求解迭代次数。
  double pos_error_m = 0.0;               ///< 位置残差（m）。
  double ori_error_rad = 0.0;             ///< 姿态残差（rad）。
  std::string message;                    ///< 状态或失败原因说明。
};

/// 高层机器人指令的结构化返回值（ok=false 时通过 code / message 查看原因）。
struct CommandResult {
  bool ok = true;              ///< 指令是否执行成功。
  std::int32_t code = 0;       ///< 状态码（0 表示成功）。
  std::string message;         ///< 错误或提示信息。
  std::string action_id;       ///< 异步动作 ID（无动作时为空）。
  Json data = Json::object();  ///< 服务端返回的原始载荷 JSON。

  /// 布尔转换：等价于 ok。
  explicit operator bool() const noexcept { return ok; }

  /// 从网关成功载荷构造 CommandResult。
  static CommandResult from_payload(const Json& payload);
  /// 从 SdkError 异常构造失败的 CommandResult。
  static CommandResult from_error(const SdkError& err);
};

/// Robot 高层连接与托管租约配置选项。
struct RobotOptions {
  ConnectOptions connect;            ///< 底层控制连接与 TLS 配置。
  std::uint64_t lease_ttl_ms = 3000; ///< 托管租约超时 TTL（毫秒）。
  std::string default_mode = "CSP";  ///< 默认控制模式。
  bool delegated = true;             ///< 是否启用高层委托控制。
  bool stop_before_release = false;  ///< true 时释放租约前先软停至 HOLD（不断使能）。
  double renew_interval_s = 0.3;     ///< 后台自动续期周期（秒），默认 300 ms。
  bool throw_on_error = true;        ///< false 时业务失败返回 CommandResult(ok=false) 而不抛异常。
  bool enable_state_cache = false;   ///< true 时连接后自动订阅 snapshot 维护本地状态缓存。
};

/// 配合 Robot::connect(...) 使用的变参选项构造辅助函数。
namespace opt {

/// 设置网关主机名或 IP 地址。
inline auto host(std::string value) {
  return [v = std::move(value)](RobotOptions& o) { o.connect.host = v; };
}
/// 设置网关控制面 TLS 端口（默认 7443）。
inline auto port(std::uint16_t value) {
  return [value](RobotOptions& o) { o.connect.port = value; };
}
/// 设置网关 HTTPS 资产下载端口（默认 8443）。
inline auto https_port(std::uint16_t value) {
  return [value](RobotOptions& o) { o.connect.https_port = value; };
}
/// 设置是否以只读模式连接。
inline auto read_only(bool value) {
  return [value](RobotOptions& o) { o.connect.read_only = value; };
}
/// 设置本地模型资产缓存目录。
inline auto cache_dir(std::string value) {
  return [v = std::move(value)](RobotOptions& o) { o.connect.cache_dir = v; };
}
/// 仅高级场景可选：钉扎网关证书 PEM 文件路径。
inline auto cert_path(std::string value) {
  return [v = std::move(value)](RobotOptions& o) { o.connect.cert_path = v; };
}
/// 仅高级场景可选：钉扎网关证书 SHA-256 指纹。
inline auto cert_fingerprint(std::string value) {
  return [v = std::move(value)](RobotOptions& o) { o.connect.cert_fingerprint = v; };
}
/// 仅高级场景可选：指定自定义设备 CA 证书 PEM 路径。
inline auto device_ca(std::string value) {
  return [v = std::move(value)](RobotOptions& o) { o.connect.device_ca = v; };
}
/// 仅高级场景可选：启用首次连接信任（TOFU）。
inline auto tofu(bool value) {
  return [value](RobotOptions& o) { o.connect.tofu = value; };
}
/// 仅高级场景可选：指定 TOFU 指纹存储文件路径。
inline auto tofu_store(std::string value) {
  return [v = std::move(value)](RobotOptions& o) { o.connect.tofu_store = v; };
}
/// 仅高级场景可选：允许对开发机证书执行 TOFU。
inline auto allow_dev_tofu(bool value) {
  return [value](RobotOptions& o) { o.connect.allow_dev_tofu = value; };
}
/// 设置握手与默认 RPC 超时时间（秒）。
inline auto timeout_s(double value) {
  return [value](RobotOptions& o) { o.connect.timeout_s = value; };
}
/// 设置遥测订阅默认有界队列长度。
inline auto queue_size(std::size_t value) {
  return [value](RobotOptions& o) { o.connect.queue_size = value; };
}
/// 设置上报给网关的客户端名称。
inline auto client_name(std::string value) {
  return [v = std::move(value)](RobotOptions& o) { o.connect.client_name = v; };
}
/// 设置托管租约 TTL（毫秒）。
inline auto lease_ttl_ms(std::uint64_t value) {
  return [value](RobotOptions& o) { o.lease_ttl_ms = value; };
}
/// 设置默认控制模式。
inline auto default_mode(std::string value) {
  return [v = std::move(value)](RobotOptions& o) { o.default_mode = v; };
}
/// 设置是否启用高层委托控制。
inline auto delegated(bool value) {
  return [value](RobotOptions& o) { o.delegated = value; };
}
/// 设置释放租约前是否先软停至 HOLD（不断使能）。
inline auto stop_before_release(bool value) {
  return [value](RobotOptions& o) { o.stop_before_release = value; };
}
/// 设置租约后台自动续期周期（秒）。
inline auto renew_interval_s(double value) {
  return [value](RobotOptions& o) { o.renew_interval_s = value; };
}
/// 设置业务指令失败时是否抛出异常（false 返回 CommandResult(ok=false)）。
inline auto throw_on_error(bool value) {
  return [value](RobotOptions& o) { o.throw_on_error = value; };
}
/// 设置是否自动订阅 telemetry/snapshot 维护本地状态缓存。
inline auto enable_state_cache(bool value) {
  return [value](RobotOptions& o) { o.enable_state_cache = value; };
}

}  // namespace opt

/// 将一组 opt::* 配置函数依次应用到基础 RobotOptions。
template <typename... Opts>
  requires(std::invocable<Opts&, RobotOptions&> && ...)
RobotOptions make_robot_options(RobotOptions base, Opts&&... opts) {
  (opts(base), ...);
  return base;
}

/// 关节空间运动与渐进式阻抗覆写选项（单位：rad、rad/s、rad/s²、Nm）。
struct JointMoveOptions {
  std::vector<std::string> joint_names;  ///< 可选：显式指定关节名列表（留空按组默认顺序）。
  std::vector<double> max_vel;           ///< 可选：逐关节最大速度上限（rad/s）。
  std::vector<double> max_accel;         ///< 可选：逐关节最大加速度上限（rad/s²）。
  double duration_s = 0.0;               ///< 期望运动时长（秒，0 表示按速度/加速度限幅规划）。
  std::vector<double> velocities;        ///< 可选：逐关节目标/前馈速度（rad/s）。
  std::vector<double> effort_ff;         ///< 可选：逐关节前馈力矩（Nm）。
  std::vector<double> kp;                ///< 可选：逐关节 MIT 刚度增益覆写。
  std::vector<double> kd;                ///< 可选：逐关节 MIT 阻尼增益覆写。
  std::vector<double> max_torque;        ///< 可选：逐关节最大输出力矩上限（Nm）。
  std::optional<bool> gravity_comp;      ///< 可选：单次覆写 MIT 重力补偿开关。
  bool wait = false;                     ///< true 时阻塞等待动作到达终态（仅点到点指令生效）。
  double wait_timeout_s = 30.0;          ///< wait=true 时的最大等待超时（秒）。
  bool nowait = false;                   ///< true 时使用 no_ack 非阻塞写入（仅流式指令生效）。
  double timeout_s = 5.0;                ///< RPC 超时时间（秒）。
};

/// 会话级 MIT 阻抗默认值（kp/kd 与重力补偿开关）。
struct ArmImpedance {
  std::vector<double> kp;           ///< 默认刚度增益 kp 列表。
  std::vector<double> kd;           ///< 默认阻尼增益 kd 列表。
  std::optional<bool> gravity_comp; ///< 可选的重力补偿开关。
};

/// 单目标笛卡尔运动规划选项（base_frame 默认为 "base_link"）。
struct PoseMoveOptions {
  std::string base_frame = "base_link";  ///< 参考基座坐标系名。
  std::string ee_frame;                  ///< 可选末端坐标系名（留空使用组默认末端）。
  std::string motion_type = "move_l";    ///< 运动类型（"move_l" 直线 / "move_p" 点到点）。
  double speed = 0.5;                    ///< 归一化速度比例 (0, 1]。
  double accel = 0.5;                    ///< 归一化加速度比例 (0, 1]。
  bool check_env_collision = true;       ///< 是否开启环境碰撞检测。
  bool wait = false;                     ///< true 时阻塞等待动作到达终态。
  double wait_timeout_s = 30.0;          ///< wait=true 时的最大等待超时（秒）。
  double timeout_s = 5.0;                ///< RPC 超时时间（秒）。
};

/// 多路点笛卡尔轨迹中的单个路点（blend_radius_m 为拐角融合半径，单位 m）。
struct Waypoint {
  Pose pose;                    ///< 路点目标位姿（单位 m 与单位四元数）。
  double blend_radius_m = 0.0;  ///< 拐角平滑融合半径（m）。
  double velocity_scale = 0.0;  ///< 可选该段速度比例（0 使用全局默认值）。
};

/// 多路点平滑融合笛卡尔轨迹执行选项。
struct WaypointMoveOptions {
  std::string base_frame = "base_link";  ///< 参考基座坐标系名。
  std::string ee_frame;                  ///< 可选末端坐标系名。
  double accel = 0.5;                    ///< 归一化加速度比例 (0, 1]。
  double jerk = 0.5;                     ///< 归一化加加速度比例 (0, 1]。
  bool check_env_collision = true;       ///< 是否开启环境碰撞检测。
  bool wait = false;                     ///< true 时阻塞等待动作到达终态。
  double wait_timeout_s = 30.0;          ///< wait=true 时的最大等待超时（秒）。
  double timeout_s = 5.0;                ///< RPC 超时时间（秒）。
};

/// 夹爪控制选项：side 为 "left"|"right"|"both"；max_effort 同时限制加速度与硬件力矩上限。
struct GripperOptions {
  std::string side = "both";     ///< 目标夹爪侧别（"left" / "right" / "both"）。
  double max_effort = 20.0;      ///< 最大夹持力矩上限（Nm，同时影响加速度缩放）。
  double max_vel = 1.0;          ///< 最大运动速度上限（rad/s）。
  bool wait = false;             ///< true 时阻塞等待动作到达终态。
  double wait_timeout_s = 30.0;  ///< wait=true 时的最大等待超时（秒）。
  double timeout_s = 5.0;        ///< RPC 超时时间（秒）。
};

/// 单个执行器组的精简实时状态摘要。
struct GroupStatus {
  std::string group;                         ///< 执行器组名。
  std::string state = "UNSPECIFIED";         ///< 组状态名（如 DISABLED/HOLD/RUNNING/GROUP_FAULT）。
  std::string active_mode = "UNSPECIFIED";   ///< 当前激活的控制模式名。
  std::uint32_t fault_code = 0;              ///< 故障码（0 表示无故障）。
  std::string fault_short;                   ///< 故障简码字符串。
  bool enabled = false;                      ///< 是否处于已使能状态。
  bool faulted = false;                      ///< 是否处于故障状态。
};

/// 高层工作模式切换选项（damping/teach/servo/policy）。
struct ModeSwitchOptions {
  double damping_scale = 1.0;   ///< 示教模式阻尼比例。
  double kd = 2.5;              ///< 阻尼模式速度阻尼系数（Nm·s/rad）。
  std::string ee_frame;         ///< 伺服模式末端坐标系名。
  double max_linear_vel = 0.0;  ///< 伺服模式最大线速度上限（m/s）。
  double max_angular_vel = 0.0; ///< 伺服模式最大角速度上限（rad/s）。
  std::string app_id;           ///< 策略模式目标策略包 ID。
  double timeout_s = 5.0;       ///< RPC 超时时间（秒）。
};

class Robot;

/// 由自动托管分组租约支撑的执行器组公共基类。
class GroupController {
 public:
  /// 当前执行器组名。
  const std::string& group() const noexcept { return group_; }

  /// 申请（或复用）该组租约并显式使能电机；mode 为空时使用设备默认模式。
  CommandResult enable(const std::string& mode = "", double timeout_s = 5.0);
  /// 失能该组执行器。带抱闸手臂直接调用 disable(false)；无抱闸手臂建议用 safe_disable()。
  CommandResult disable(bool immediate = false, double timeout_s = 5.0);
  /// 软停止当前运动并保持使能停留在 HOLD 态。
  CommandResult stop(double timeout_s = 5.0);
  /// 在线切换控制模式（须位于设备上报的 supported_modes 内）。
  CommandResult switch_mode(const std::string& mode, double timeout_s = 5.0);
  /// 查询当前组的精简实时状态。
  GroupStatus status(double timeout_s = 5.0);
  /// 查询当前组上报的能力描述（支持模式、has_brake 与关节限位）。
  std::optional<RobotClient::GroupCapability> capabilities(double timeout_s = 5.0);
  /// 清除该执行器组的故障锁存（不会自动重新使能电机）。
  CommandResult clear_fault(const std::string& reason = "", double timeout_s = 5.0);
  /// 释放该组的托管控制租约。
  void release_control();

 protected:
  GroupController(Robot& robot, std::string group);

  Robot& owner_;
  std::string group_;
};

/// 单条机械臂组（left_arm / right_arm）的高层控制器。
class ArmController : public GroupController {
 public:
  ArmController(Robot& robot, std::string group);

  /// 发起关节空间点到点运动（异步返回 action_id）；MIT 未传 kp/kd 时自动补全机型默认增益。
  CommandResult move_joints(const std::vector<double>& positions,
                            const JointMoveOptions& options = {});
  /// 发送实时流式关节目标设定点（推荐 50 Hz 连续跟踪，支持会话级阻抗与单次覆写参数）。
  CommandResult stream_joints(const std::vector<double>& positions,
                              const JointMoveOptions& options = {});
  /// 非阻塞（no_ack）发送实时流式关节目标设定点，适合高频伺服回路。
  CommandResult stream_joints_nowait(const std::vector<double>& positions,
                                     const JointMoveOptions& options = {});
  /// 读取该机械臂当前各关节位置（rad，按规范关节序返回）。
  std::vector<double> current_joints(bool fresh = false, double timeout_s = 5.0);
  /// 读取该机械臂当前各关节速度（rad/s，按规范关节序返回）。
  std::vector<double> current_velocities(bool fresh = false, double timeout_s = 5.0);
  /// 读取该机械臂当前各关节力矩（Nm，按规范关节序返回）。
  std::vector<double> current_torques(bool fresh = false, double timeout_s = 5.0);
  /// 查询当前末端 TCP 位姿（只读 RPC）。
  Pose current_pose(const std::string& base_frame = "base_link",
                    const std::string& ee_frame = "", double timeout_s = 5.0);
  /// 计算给定关节角（rad）的正运动学末端位姿（只读 RPC）。
  Pose fk(const std::vector<double>& positions, const std::string& base_frame = "base_link",
          const std::string& ee_frame = "", double timeout_s = 5.0);
  /// 求解目标末端位姿的逆运动学关节角（只读 RPC）。
  IkSolution ik(const Pose& pose, const std::vector<double>& seed = {},
                const std::string& base_frame = "base_link", const std::string& ee_frame = "",
                double timeout_s = 5.0);
  /// 在当前关节角基础上按相对增量 deltas（rad）运动。
  CommandResult move_joints_relative(const std::vector<double>& deltas,
                                     const JointMoveOptions& options = {});
  /// 在当前末端 TCP 位姿基础上按基坐标系偏移 (dx, dy, dz)（m）运动。
  CommandResult move_pose_relative(double dx = 0.0, double dy = 0.0, double dz = 0.0,
                                   const PoseMoveOptions& options = {});
  /// 设置会话级 MIT 阻抗默认值（使用完毕请调用 clear_impedance()）。
  void set_impedance(const ArmImpedance& impedance);
  /// 清除会话级 MIT 阻抗默认值，恢复机型默认。
  void clear_impedance();
  /// 移动到机型定义的命名预设姿态（如 "home" / "ready" / "park"）。
  CommandResult move_preset(const std::string& preset, double speed = 0.5,
                            double timeout_s = 5.0, bool wait = false,
                            double wait_timeout_s = 30.0);
  /// 将末端移动到指定笛卡尔位姿（基座右手系：+x 前、+y 左、+z 上，单位 m）。
  CommandResult move_pose(const Pose& pose, const PoseMoveOptions& options = {});
  /// 将末端移动到指定 (x, y, z, qx, qy, qz, qw) 笛卡尔位姿。
  CommandResult move_pose(double x, double y, double z, double qx = 0.0, double qy = 0.0,
                          double qz = 0.0, double qw = 1.0,
                          const PoseMoveOptions& options = {});
  /// 执行多路点平滑融合的笛卡尔轨迹。
  CommandResult move_waypoints(const std::vector<Waypoint>& waypoints,
                               const WaypointMoveOptions& options = {});
  /// 发送实时流式笛卡尔末端位姿目标（需先调用 enter_servo()）。
  CommandResult stream_pose(const Pose& pose, const std::string& base_frame = "base_link",
                            const std::string& ee_frame = "", double speed = 0.5,
                            double timeout_s = 5.0);
  /// 非阻塞（no_ack）发送实时流式笛卡尔末端位姿目标（需先调用 enter_servo()）。
  CommandResult stream_pose_nowait(const Pose& pose,
                                   const std::string& base_frame = "base_link",
                                   const std::string& ee_frame = "", double speed = 0.5);
  /// 进入重力补偿拖拽示教模式。
  CommandResult enter_teach(double damping_scale = 1.0, double timeout_s = 5.0);
  /// 退出拖拽示教模式。
  CommandResult exit_teach(double timeout_s = 5.0);
  /// 进入实时笛卡尔伺服模式，可限制线速度（m/s）与角速度（rad/s）。
  CommandResult enter_servo(const std::string& ee_frame = "", double max_linear_vel = 0.0,
                            double max_angular_vel = 0.0, double timeout_s = 5.0);
  /// 退出实时笛卡尔伺服模式。
  CommandResult exit_servo(const std::string& ee_frame = "", double timeout_s = 5.0);
  /// 进入纯粘性阻尼模式（不断电，无抱闸手臂常用）。
  CommandResult enter_damping(double kd = 2.5, double timeout_s = 5.0);
  /// 退出纯粘性阻尼模式并保持当前姿态。
  CommandResult exit_damping(double timeout_s = 5.0);
  /// 无抱闸手臂受控软着陆失能：先阻尼维持 damping_s 秒消耗动能，再失能。
  CommandResult safe_disable(double damping_s = 1.5, double kd = 3.0, double timeout_s = 5.0);
  /// 为该臂组激活已部署策略包。
  CommandResult enter_policy(const std::string& app_id, double timeout_s = 5.0);
  /// 停用该臂组上正在运行的策略包。
  CommandResult exit_policy(const std::string& app_id, double timeout_s = 5.0);
  /// 高层工作模式切换（position / teach / servo / damping / policy）。
  CommandResult set_mode(const std::string& mode, const ModeSwitchOptions& options = {});

 private:
  ArmImpedance impedance_;
};

/// 双臂协同组（dual_arm，掩码 3，共 14 自由度）的高层控制器。
class DualArmController : public GroupController {
 public:
  explicit DualArmController(Robot& robot);

  /// 同步下发双臂 14 自由度关节空间点到点运动（先左臂 7 轴，后右臂 7 轴）。
  CommandResult move_joints(const std::vector<double>& left_positions,
                            const std::vector<double>& right_positions,
                            const JointMoveOptions& options = {});
  /// 同步发送双臂 14 自由度流式关节目标。
  CommandResult stream_joints(const std::vector<double>& left_positions,
                              const std::vector<double>& right_positions,
                              const JointMoveOptions& options = {});
  /// 非阻塞（no_ack）同步发送双臂 14 自由度流式关节目标。
  CommandResult stream_joints_nowait(const std::vector<double>& left_positions,
                                     const std::vector<double>& right_positions,
                                     const JointMoveOptions& options = {});
  /// 双臂协同移动至命名预设姿态。
  CommandResult move_preset(const std::string& preset, double speed = 0.5,
                            double timeout_s = 5.0, bool wait = false,
                            double wait_timeout_s = 30.0);
  /// 读取双臂 14 个关节当前位置（rad）。
  std::vector<double> current_joints(bool fresh = false, double timeout_s = 5.0);
  /// 读取双臂 14 个关节当前速度（rad/s）。
  std::vector<double> current_velocities(bool fresh = false, double timeout_s = 5.0);
  /// 读取双臂 14 个关节当前力矩（Nm）。
  std::vector<double> current_torques(bool fresh = false, double timeout_s = 5.0);
};

/// 夹爪组（grippers）高层控制器；position 范围 [0.0=闭, 1.0=开]，max_effort 同时限制加速度与力矩上限。
/// 如需物理位置、MIT 刚度或纯力矩恒力夹持，请使用底层 client().send_actuators()。
class GripperController : public GroupController {
 public:
  explicit GripperController(Robot& robot);

  /// 设置夹爪归一化开合度 [0.0, 1.0]（按软限位线性映射）。
  CommandResult set_position(double position, const GripperOptions& options = {});
  /// 张开夹爪（等价于 set_position(1.0, options)）。
  CommandResult open(const GripperOptions& options = {});
  /// 闭合夹爪（等价于 set_position(0.0, options)）。
  CommandResult close(const GripperOptions& options = {});
  /// 读取左右夹爪当前关节位置（键为 "left" / "right"）。
  std::map<std::string, double> current_positions(bool fresh = false, double timeout_s = 5.0);
  /// 读取指定侧夹爪当前关节位置（side 为 "left" 或 "right"）。
  double current_position(const std::string& side = "left", bool fresh = false,
                          double timeout_s = 5.0);
  /// 使夹爪进入纯粘性阻尼模式（不断电）。
  CommandResult enter_damping(double kd = 2.5, double timeout_s = 5.0);
  /// 退出夹爪阻尼模式并保持当前位置。
  CommandResult exit_damping(double timeout_s = 5.0);
  /// 无抱闸夹爪受控软着陆失能（先阻尼维持 damping_s 秒再断使能）。
  CommandResult safe_disable(double damping_s = 1.5, double kd = 3.0, double timeout_s = 5.0);
};

/// 升降推杆组（lift）高层控制器（不支持 DAMPING / ZERO_TORQUE，结束时直接 disable()）。
class LiftController : public GroupController {
 public:
  explicit LiftController(Robot& robot);

  /// 驱动升降推杆移动至目标高度（m），max_vel 单位 m/s。
  CommandResult move_to(double height_m, double max_vel = 0.05, double timeout_s = 5.0,
                        bool wait = false, double wait_timeout_s = 30.0);
  /// 读取升降推杆当前高度（m）。
  double current_height(bool fresh = false, double timeout_s = 5.0);
};

/// 差速底盘组（chassis）高层控制器。
class ChassisController : public GroupController {
 public:
  explicit ChassisController(Robot& robot);

  /// 下发线速度 vx（m/s）与角速度 wz（rad/s）；hold_ms 为安全看门狗窗口（默认 250 ms，推荐 10 Hz 刷新）。
  CommandResult stream_velocity(double vx, double wz, std::uint32_t hold_ms = 250,
                                double timeout_s = 5.0, bool nowait = false);
  /// 非阻塞（no_ack）下发底盘速度指令。
  CommandResult stream_velocity_nowait(double vx, double wz, std::uint32_t hold_ms = 250);
  /// 读取底盘当前位姿（优先读取快照中的导航/里程计字段）。
  Pose current_pose(bool fresh = false, double timeout_s = 5.0);
  /// 立即将底盘速度清零刹停。
  CommandResult stop(double timeout_s = 5.0);
};

/// 面向应用层的 Shidou 机器人门面对象，自动管理各分组控制租约与续期。
class Robot {
 public:
  /// 使用默认连接选项连接本机网关并完成契约握手。
  static std::unique_ptr<Robot> connect();
  /// 直连指定主机名或 IP（默认端口 7443，零配置 TLS 1.3）。
  static std::unique_ptr<Robot> connect(const std::string& host);
  /// 直连指定主机名或 IP 与端口。
  static std::unique_ptr<Robot> connect(const std::string& host, std::uint16_t port);
  /// 使用底层 ConnectOptions 建立连接并托管租约。
  static std::unique_ptr<Robot> connect(const ConnectOptions& options);
  /// 使用完整 RobotOptions 建立连接并托管租约。
  static std::unique_ptr<Robot> connect(const RobotOptions& options);

  /// 使用一组 opt::* 配置函数建立连接（如 opt::host(...), opt::read_only(true)）。
  template <typename... Opts>
    requires(sizeof...(Opts) > 0 && (std::invocable<Opts&, RobotOptions&> && ...))
  static std::unique_ptr<Robot> connect(Opts&&... opts) {
    return connect(make_robot_options(RobotOptions{}, std::forward<Opts>(opts)...));
  }

  /// 直连指定主机并附加 opt::* 配置选项。
  template <typename... Opts>
    requires(sizeof...(Opts) > 0 && (std::invocable<Opts&, RobotOptions&> && ...))
  static std::unique_ptr<Robot> connect(const std::string& host, Opts&&... opts) {
    RobotOptions base;
    base.connect.host = host;
    return connect(make_robot_options(std::move(base), std::forward<Opts>(opts)...));
  }

  /// 直连指定主机与端口并附加 opt::* 配置选项。
  template <typename... Opts>
    requires(sizeof...(Opts) > 0 && (std::invocable<Opts&, RobotOptions&> && ...))
  static std::unique_ptr<Robot> connect(const std::string& host, std::uint16_t port,
                                        Opts&&... opts) {
    RobotOptions base;
    base.connect.host = host;
    base.connect.port = port;
    return connect(make_robot_options(std::move(base), std::forward<Opts>(opts)...));
  }

  /// 基于现有 ConnectOptions 并附加 opt::* 配置选项建立连接。
  template <typename... Opts>
    requires(sizeof...(Opts) > 0 && (std::invocable<Opts&, RobotOptions&> && ...))
  static std::unique_ptr<Robot> connect(const ConnectOptions& base_connect, Opts&&... opts) {
    RobotOptions base;
    base.connect = base_connect;
    return connect(make_robot_options(std::move(base), std::forward<Opts>(opts)...));
  }

  /// 基于现有 RobotOptions 并附加 opt::* 配置选项建立连接。
  template <typename... Opts>
    requires(sizeof...(Opts) > 0 && (std::invocable<Opts&, RobotOptions&> && ...))
  static std::unique_ptr<Robot> connect(RobotOptions base, Opts&&... opts) {
    return connect(make_robot_options(std::move(base), std::forward<Opts>(opts)...));
  }

  /// 接管已创建的 RobotClient 实例并构造 Robot 门面。
  explicit Robot(std::unique_ptr<RobotClient> client,
                 const RobotOptions& options = {});
  /// 借用外部 RobotClient 引用构造 Robot 门面（调用方须保证 client 生命周期更长）。
  explicit Robot(RobotClient& client, const RobotOptions& options = {});

  Robot(const Robot&) = delete;
  Robot& operator=(const Robot&) = delete;
  ~Robot();

  /// 返回底层 RobotClient 引用（用于显式租约、send_actuators 直控与只读诊断）。
  RobotClient& client() noexcept { return *client_; }
  /// 返回底层 RobotClient 只读引用。
  const RobotClient& client() const noexcept { return *client_; }

  /// 当前会话是否仍处于已连接状态。
  bool is_connected() const;
  /// 握手返回的机器人唯一序列号 sn。
  std::string sn() const;
  /// 当前会话角色（viewer / operator / admin）。
  std::string role() const;
  /// 当前网关会话 ID。
  std::string session_id() const;
  /// 协议主版本号。
  std::uint32_t protocol_major() const;
  /// 接口契约哈希 schema_hash。
  std::string schema_hash() const;
  /// 接口契约语义版本号 spec_semver。
  std::string spec_semver() const;

  /// 左臂控制器（left_arm）。
  ArmController& left_arm() noexcept { return left_arm_; }
  /// 右臂控制器（right_arm）。
  ArmController& right_arm() noexcept { return right_arm_; }
  /// 双臂协同控制器（dual_arm，掩码 3，14 自由度）。
  DualArmController& dual_arm() noexcept { return dual_arm_; }
  /// 按组名获取手臂控制器（支持 "left_arm" / "right_arm" / "dual_arm"）。
  /// 传入 "dual_arm" 时返回统一 14 自由度 ArmController（不支持单末端笛卡尔接口）。
  ArmController arm(const std::string& group);
  /// 夹爪控制器（grippers）。
  GripperController& gripper() noexcept { return gripper_; }
  /// 升降推杆控制器（lift）。
  LiftController& lift() noexcept { return lift_; }
  /// 差速底盘控制器（chassis）。
  ChassisController& chassis() noexcept { return chassis_; }

  /// 触发整机急停（无需租约，跳过回零立即瞬断动力并锁存）。
  CommandResult estop(const std::string& reason = "sdk_estop", double timeout_s = 5.0);
  /// 清除整机故障/急停锁存（绝不会自动重新使能电机）。
  CommandResult clear_fault(const std::string& reason = "", double timeout_s = 5.0);
  /// 失能所有执行器组。
  CommandResult disable_all(bool immediate = false, double timeout_s = 5.0);
  /// 软停止所有执行器组并停留在 HOLD 态。
  CommandResult stop_all(double timeout_s = 5.0);
  /// 进入系统维护态（要求所有执行器组处于失能状态）。
  CommandResult enter_maintenance(const std::string& submode, const std::string& reason = "",
                                  double timeout_s = 5.0);
  /// 退出系统维护态并恢复运行就绪态。
  CommandResult exit_maintenance(double timeout_s = 5.0);
  /// 返回当前整机是否处于急停锁存状态。
  bool is_estopped(double timeout_s = 5.0);
  /// 返回整机是否未急停且健康态为 READY 或 ACTIVE。
  bool is_ready(double timeout_s = 5.0);
  /// 查询异步动作状态。
  CommandResult action_status(const std::string& action_id, double timeout_s = 5.0);
  /// 轮询等待异步动作到达终态（SUCCEEDED/DONE/COMPLETED）。
  CommandResult wait_action(const std::string& action_id, double timeout_s = 30.0,
                            double poll_interval_s = 0.05);
  /// 请求取消指定异步动作。
  CommandResult cancel_action(const std::string& action_id, double timeout_s = 5.0);
  /// 列出当前活跃的异步动作。
  CommandResult active_actions(double timeout_s = 5.0);

  /// 开启后台 shidou/telemetry/snapshot 状态缓存。
  void enable_state_cache(std::size_t queue_size = 64);
  /// 关闭后台状态缓存并清空本地缓存。
  void disable_state_cache();
  /// 一次性获取全局状态快照（开启缓存时优先返回缓存）。
  shidou::v1::RobotGlobalState state(double timeout_s = 5.0);
  /// 获取全局状态快照（fresh=true 时强制发起 RPC 拉取）。
  shidou::v1::RobotGlobalState state(bool fresh, double timeout_s = 5.0);
  /// 查询设备上报的机型能力矩阵。
  RobotClient::Capabilities capabilities(double timeout_s = 5.0);
  /// 获取原始 JSON 状态快照（开启缓存时优先返回缓存）。
  Json snapshot(double timeout_s = 5.0);
  /// 获取原始 JSON 状态快照（fresh=true 时强制发起 RPC 拉取）。
  Json snapshot(bool fresh, double timeout_s = 5.0);

  /// 订阅全局状态（callback 为空时用 next_message() 轮询，勿混用两种模式）。
  std::shared_ptr<Subscription<shidou::v1::RobotGlobalState>> on_global_state(
      std::function<void(shidou::v1::RobotGlobalState)> callback = nullptr,
      std::size_t queue_size = 0);
  /// 订阅运动汇总状态。
  std::shared_ptr<Subscription<shidou::v1::MotionSummary>> on_motion_summary(
      std::function<void(shidou::v1::MotionSummary)> callback = nullptr,
      std::size_t queue_size = 0);
  /// 订阅实时关节执行器反馈（已归一化至 URDF 方向）。
  std::shared_ptr<Subscription<shidou::v1::ActuatorFeedback>> on_motion_feedback(
      std::function<void(shidou::v1::ActuatorFeedback)> callback = nullptr,
      std::size_t queue_size = 0);
  /// 订阅底盘导航位姿。
  std::shared_ptr<Subscription<shidou::v1::NavPoseState>> on_nav_pose(
      std::function<void(shidou::v1::NavPoseState)> callback = nullptr,
      std::size_t queue_size = 0);
  /// 订阅整机安全故障告警事件（shidou/safety/fault）。
  std::shared_ptr<Subscription<Json>> on_fault(
      std::function<void(Json)> callback = nullptr,
      std::size_t queue_size = 0);

  /// 经 HTTPS :8443 同步模型资产并按 assets_sha256 本地缓存（须先设置 cache_dir）。
  AssetSyncResult sync_assets(std::optional<std::uint16_t> https_port = std::nullopt,
                              double timeout_s = 20.0);

  /// 释放指定组或全部托管控制租约（group 为空表示全部）。
  void release_control(const std::string& group = "");
  /// 释放全部托管租约并关闭底层连接。
  void close();

 private:
  friend class GroupController;
  friend class ArmController;
  friend class DualArmController;
  friend class GripperController;
  friend class LiftController;
  friend class ChassisController;

  std::shared_ptr<LeaseGuard> ensure_lease(const std::string& group,
                                           const std::string& mode = "");
  CommandResult run(const std::function<Json()>& fn);
  std::vector<double> joint_feedback_field(const std::string& group, const char* field,
                                           bool fresh, double timeout_s);

  std::unique_ptr<RobotClient> owned_client_;
  RobotClient* client_ = nullptr;
  RobotOptions options_;
  bool closed_ = false;
  std::mutex lease_mutex_;
  std::map<std::string, std::shared_ptr<LeaseGuard>> leases_;
  std::mutex cache_mutex_;
  std::optional<Json> cached_snapshot_;
  std::optional<shidou::v1::RobotGlobalState> cached_state_;
  std::shared_ptr<Subscription<Json>> state_cache_sub_;

  ArmController left_arm_;
  ArmController right_arm_;
  DualArmController dual_arm_;
  GripperController gripper_;
  LiftController lift_;
  ChassisController chassis_;
};

}  // namespace shidou::sdk
