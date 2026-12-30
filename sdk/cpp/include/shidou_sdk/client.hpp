#pragma once

#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "shidou/spec/messages.hpp"
#include "shidou_sdk/assets.hpp"
#include "shidou_sdk/errors.hpp"
#include "shidou_sdk/json.hpp"
#include "shidou_sdk/subscription.hpp"

namespace shidou::sdk {

inline constexpr std::uint16_t kDefaultGatewayPort = 7443;  ///< 默认网关控制面 TLS 端口。
inline constexpr std::uint16_t kDefaultHttpsPort = 8443;    ///< 默认网关 HTTPS 资产下载端口。
inline constexpr std::uint32_t kGroupWholeBody = 31;        ///< 全身组掩码（0x1F）。
inline constexpr std::uint32_t kGroupLeftArm = 1;           ///< 左臂组掩码（0x01）。
inline constexpr std::uint32_t kGroupRightArm = 2;          ///< 右臂组掩码（0x02）。
inline constexpr std::uint32_t kGroupDualArm = 3;           ///< 双臂协同组掩码（0x03）。
inline constexpr std::uint32_t kGroupGrippers = 4;          ///< 夹爪组掩码（0x04）。
inline constexpr std::uint32_t kGroupLift = 8;              ///< 升降推杆组掩码（0x08）。
inline constexpr std::uint32_t kGroupChassis = 16;          ///< 差速底盘组掩码（0x10）。

/// 将 SystemHealth 枚举值转换为可读字符串名称（业务代码应使用辅助函数而非硬编码数字）。
std::string system_health_name(shidou::v1::SystemHealth value);
/// 将 SystemMode 枚举值转换为可读字符串名称。
std::string system_mode_name(shidou::v1::SystemMode value);
/// 将 GroupState 枚举值转换为可读字符串名称。
std::string group_state_name(shidou::v1::GroupState value);
/// 将 ControlMode 枚举值转换为可读字符串名称。
std::string control_mode_name(shidou::v1::ControlMode value);
/// 返回 SDK 内置公开 CA 证书 PEM 文本（不包含私钥）。
std::string default_device_ca_pem();

/// RobotClient 连接与 TLS 1.3 信任配置（默认零配置直连，无需传证书参数）。
struct ConnectOptions {
  std::string host = "127.0.0.1";              ///< 网关主机名或 IP 地址。
  std::uint16_t port = kDefaultGatewayPort;      ///< 网关控制面 TLS 端口（默认 7443）。
  bool read_only = false;                        ///< true 时仅以只读身份连接，拒绝控制命令。
  std::optional<std::string> cache_dir;          ///< 本地模型资产缓存目录（sync_assets 必设）。
  std::uint16_t https_port = kDefaultHttpsPort;  ///< 网关 HTTPS 资产下载端口（默认 8443）。
  std::optional<std::string> cert_path;          ///< 仅高级场景可选：钉扎指定网关证书 PEM 路径。
  std::string cert_fingerprint;                  ///< 仅高级场景可选：钉扎网关证书 SHA-256 指纹。
  std::optional<std::string> device_ca;          ///< 仅高级场景可选：自定义设备 CA 证书 PEM 路径。
  std::optional<std::string> ca_cert;            ///< 仅高级场景可选：device_ca 的兼容别名。
  bool tofu = false;                             ///< 仅高级场景可选：启用首次连接信任（TOFU）。
  bool trust_on_first_use = false;               ///< 仅高级场景可选：tofu 的兼容别名。
  std::optional<std::string> tofu_store;         ///< 仅高级场景可选：TOFU 指纹存储文件路径。
  bool allow_dev_tofu = false;                   ///< 仅高级场景可选：允许对开发机证书执行 TOFU。
  double timeout_s = 5.0;                        ///< 握手与默认操作超时时间（秒）。
  std::optional<std::uint32_t> protocol_major;   ///< 可选：显式覆盖握手声明的协议主版本号。
  std::optional<std::string> schema_hash;        ///< 可选：显式覆盖握手声明的契约哈希。
  std::size_t queue_size = 1024;                 ///< 遥测订阅的默认有界队列长度。
  std::string client_name = "shidou_sdk_cpp";    ///< 上报给网关的客户端标识名称。
};

/// 控制租约申请参数。直控 send_actuators() 必须设 delegated = false。
struct LeaseOptions {
  std::uint32_t group_mask = 0;      ///< 执行器组位掩码（0 时按 groups 列表推导）。
  std::vector<std::string> groups;   ///< 执行器组名列表（如 {"left_arm", "right_arm"}）。
  std::string mode = "CSP";          ///< 请求的目标控制模式（如 "CSP"、"MIT"、"PP"、"VEL"）。
  bool delegated = true;             ///< true=高层委托控制；false=底层直控执行器。
  std::optional<std::string> delegate_to;  ///< 可选：显式指定委托目标服务名。
  std::uint64_t ttl_ms = 1000;       ///< 租约超时 TTL（毫秒）。
  std::optional<std::string> display_name;  ///< 可选：在网关所有权查询中展示的名称。
  bool stop_before_release = false;  ///< true 时释放前先软停各组至 HOLD（不断使能）。
  double renew_interval_s = 0.3;     ///< 后台自动续期周期（秒），默认 300 ms。
};

class LeaseGuard;
struct LeaseState;

/// 面向底层编排、显式租约与直控的 C++20 客户端。
class RobotClient {
 public:
  /// 使用完整选项建立 TLS 1.3 连接并执行 hello 契约握手。
  static std::unique_ptr<RobotClient> connect(const ConnectOptions& options = {});
  /// 使用默认选项直连指定主机名或 IP。
  static std::unique_ptr<RobotClient> connect(const std::string& host);
  /// 局域网机器人发现占位接口（Linux 发现请使用 shidouctl discover）。
  static std::vector<Json> discover(int timeout_ms = 1500);

  RobotClient(const RobotClient&) = delete;
  RobotClient& operator=(const RobotClient&) = delete;
  ~RobotClient();

  /// 当前连接是否仍处于已连接状态。
  bool is_connected() const;
  /// 当前会话角色（viewer 只读 / operator 或 admin 可控）。
  std::string role() const;
  /// 握手返回的机器人唯一序列号 sn。
  std::string sn() const;
  /// 当前网关会话 ID。
  std::string session_id() const;
  /// 协议主版本号（须与网关一致）。
  std::uint32_t protocol_major() const;
  /// 接口契约哈希 schema_hash。
  std::string schema_hash() const;
  /// 接口契约语义版本号 spec_semver。
  std::string spec_semver() const;
  /// 返回网关握手响应 hello_ack 的原始 JSON 对象。
  const Json& hello_ack() const;
  /// 返回当前连接配置选项。
  const ConnectOptions& options() const;

  /// 关闭控制连接并清理本地会话资源。
  void close();
  /// 发送心跳探测帧以验证连接活性与往返延迟。
  Json ping(double timeout_s = 5.0);
  /// 直接调用网关 RPC 方法并返回载荷 JSON（需鉴权时传入 lease）。
  Json call_rpc(const std::string& method, const Json& params = Json::object(),
                const LeaseGuard* lease = nullptr, double timeout_s = 5.0);

  /// 订阅全局状态（callback 为空时走轮询 next_message()，请勿与回调混用）。
  std::shared_ptr<Subscription<shidou::v1::RobotGlobalState>> on_global_state(
      std::function<void(shidou::v1::RobotGlobalState)> callback = nullptr,
      std::size_t queue_size = 0);
  /// 订阅运动汇总状态（callback 为空时走轮询 next_message()，请勿与回调混用）。
  std::shared_ptr<Subscription<shidou::v1::MotionSummary>> on_motion_summary(
      std::function<void(shidou::v1::MotionSummary)> callback = nullptr,
      std::size_t queue_size = 0);
  /// 订阅实时执行器反馈（位置已归一化至 URDF 方向；callback 为空时走轮询）。
  std::shared_ptr<Subscription<shidou::v1::ActuatorFeedback>> on_motion_feedback(
      std::function<void(shidou::v1::ActuatorFeedback)> callback = nullptr,
      std::size_t queue_size = 0);
  /// 订阅底盘导航位姿（callback 为空时走轮询 next_message()，请勿与回调混用）。
  std::shared_ptr<Subscription<shidou::v1::NavPoseState>> on_nav_pose(
      std::function<void(shidou::v1::NavPoseState)> callback = nullptr,
      std::size_t queue_size = 0);
  /// 订阅整机安全故障告警事件（shidou/safety/fault）。
  std::shared_ptr<Subscription<Json>> on_fault(
      std::function<void(Json)> callback = nullptr,
      std::size_t queue_size = 0);
  /// 按原始主题键表达式订阅 JSON 消息（callback 为空时走轮询，请勿与回调混用）。
  std::shared_ptr<Subscription<Json>> on_topic(const std::string& key_expr,
                                               std::function<void(Json)> callback = nullptr,
                                               std::size_t queue_size = 0);

  /// 申请控制租约并返回 RAII 自动续期守卫（不会自动使能电机）。
  std::unique_ptr<LeaseGuard> acquire_control(const LeaseOptions& options);
  /// 按组名申请默认委托控制租约。
  std::unique_ptr<LeaseGuard> acquire_control_group(const std::string& group,
                                                    std::uint64_t ttl_ms = 1000);
  /// 按组掩码申请默认委托控制租约。
  std::unique_ptr<LeaseGuard> acquire_control_mask(std::uint32_t group_mask,
                                                   std::uint64_t ttl_ms = 1000);

  /// 显式使能租约覆盖的执行器组。
  Json enable_motion(const LeaseGuard& lease, double timeout_s = 5.0);
  /// 显式使能租约覆盖的执行器组并指定初始模式。
  Json enable_motion(const LeaseGuard& lease, const std::string& mode, double timeout_s = 5.0);
  /// 失能所有执行器组。
  Json disable_motion(double timeout_s = 5.0);
  /// 失能指定组（无抱闸手臂建议先切 DAMPING 缓冲）。
  Json disable_motion_group(const std::string& group, bool immediate = false,
                            double timeout_s = 5.0);
  /// 按组掩码失能执行器。
  Json disable_motion_mask(std::uint32_t group_mask, bool immediate = false,
                           double timeout_s = 5.0);
  /// 清除整机故障/急停锁存（绝不会自动重新使能电机）。
  Json clear_fault(const std::string& reason = "", double timeout_s = 5.0);
  /// 清除指定执行器组故障锁存。
  Json clear_group_fault(const std::string& group, const std::string& reason = "",
                         double timeout_s = 5.0);
  /// 按组掩码清除故障锁存。
  Json clear_group_fault_mask(std::uint32_t group_mask, const std::string& reason = "",
                              double timeout_s = 5.0);
  /// 在线切换指定执行器组的控制模式。
  Json switch_mode(const LeaseGuard& lease, const std::string& group, const std::string& mode,
                   double timeout_s = 5.0);
  /// 按组掩码在线切换控制模式。
  Json switch_mode_mask(const LeaseGuard& lease, std::uint32_t group_mask,
                        const std::string& mode, double timeout_s = 5.0);
  /// 软停止指定组（或全部）并停留在 HOLD 态不断使能。
  Json stop_group(const LeaseGuard& lease, const std::string& group = "", double timeout_s = 5.0);
  /// 进入纯粘性阻尼模式。
  Json enter_damping(const LeaseGuard& lease, const std::string& group, double kd = 2.5,
                     double timeout_s = 5.0);
  /// 退出纯粘性阻尼模式。
  Json exit_damping(const LeaseGuard& lease, const std::string& group, double timeout_s = 5.0);
  /// 激活已部署的策略包。
  Json enter_policy(const LeaseGuard& lease, const std::string& group,
                    const std::string& app_id, double timeout_s = 5.0);
  /// 停用正在运行的策略包。
  Json exit_policy(const LeaseGuard& lease, const std::string& group,
                   const std::string& app_id, double timeout_s = 5.0);
  /// 进入系统维护态（要求所有执行器组处于失能状态）。
  Json enter_maintenance(const std::string& submode, const std::string& reason = "",
                         double timeout_s = 5.0);
  /// 退出系统维护态。
  Json exit_maintenance(double timeout_s = 5.0);
  /// 轴 A：与模式无关的运动安全限幅（单位：rad/s、rad/s²、rad/s³、Nm）。
  struct MotionLimits {
    std::optional<double> max_vel;     ///< 最大速度上限（rad/s）。
    std::optional<double> max_accel;   ///< 最大加速度上限（rad/s²）。
    std::optional<double> max_decel;   ///< 最大减速度上限（rad/s²）。
    std::optional<double> max_jerk;    ///< 最大加加速度上限（rad/s³）。
    std::optional<double> max_torque;  ///< 最大输出力矩上限（Nm）。
  };
  /// 轴 B：执行器直控模式目标；通过 mit/csp/pp/vel/torque/damping/zero_torque 工厂构造。
  struct ActuatorTarget {
    std::uint32_t motor_id = 0;         ///< 目标电机 ID。
    std::string mode = "MIT";           ///< 直控模式名称。
    double target_pos = 0.0;            ///< 目标位置（rad）。
    double target_vel = 0.0;            ///< 目标速度或前馈速度（rad/s）。
    double target_tau = 0.0;            ///< 目标力矩或前馈力矩（Nm）。
    double kp = 0.0;                    ///< MIT 位置刚度增益（Nm/rad）。
    double kd = 0.0;                    ///< MIT/阻尼速度阻尼增益（Nm·s/rad）。
    std::optional<MotionLimits> limits; ///< 可选的运动安全限幅。

    /// 构造 MIT 阻抗控制目标（pos 单位 rad，vel 单位 rad/s，tau_ff 单位 Nm，无自动重力补偿）。
    static ActuatorTarget mit(std::uint32_t motor_id, double pos, double kp, double kd,
                              double vel = 0.0, double tau_ff = 0.0,
                              std::optional<MotionLimits> limits = std::nullopt);
    /// 构造 CSP 周期同步位置目标（pos 单位 rad，vel_ff 单位 rad/s，tau_ff 单位 Nm）。
    static ActuatorTarget csp(std::uint32_t motor_id, double pos, double vel_ff = 0.0,
                              double tau_ff = 0.0,
                              std::optional<MotionLimits> limits = std::nullopt);
    /// 构造 PP 轮廓位置目标（pos 单位 rad）。
    static ActuatorTarget pp(std::uint32_t motor_id, double pos,
                             std::optional<MotionLimits> limits = std::nullopt);
    /// 构造 VEL 速度控制目标（vel 单位 rad/s，tau_ff 单位 Nm）。
    static ActuatorTarget vel(std::uint32_t motor_id, double vel, double tau_ff = 0.0,
                              std::optional<MotionLimits> limits = std::nullopt);
    /// 构造纯力矩控制目标（tau 单位 Nm，建议配合 limits.max_torque 限制上限）。
    static ActuatorTarget torque(std::uint32_t motor_id, double tau,
                                 std::optional<MotionLimits> limits = std::nullopt);
    /// 构造纯粘性阻尼控制目标（kd 单位 Nm·s/rad）。
    static ActuatorTarget damping(std::uint32_t motor_id, double kd,
                                  std::optional<MotionLimits> limits = std::nullopt);
    /// 构造零力矩模式目标（仅释放主动输出，注意无抱闸手臂可能会在重力下下垂）。
    static ActuatorTarget zero_torque(std::uint32_t motor_id,
                                      std::optional<MotionLimits> limits = std::nullopt);
  };
  /// 单个关节上报的能力描述与默认参数（单位：rad、rad/s、rad/s²、Nm）。
  struct JointCapability {
    std::uint32_t motor_id = 0;      ///< 电机 ID。
    std::string joint_name;          ///< 关节名称。
    std::string group_name;          ///< 所属执行器组名。
    std::string driver;              ///< 驱动器协议类型名。
    bool has_brake = false;          ///< 是否配备机械抱闸。
    bool continuous = false;         ///< 是否为连续旋转关节（无机械硬限位）。
    double soft_lower = 0.0;         ///< 软件下限位（rad）。
    double soft_upper = 0.0;         ///< 软件上限位（rad）。
    double max_vel = 0.0;            ///< 最大允许速度（rad/s）。
    double max_torque = 0.0;         ///< 最大允许力矩（Nm）。
    double default_accel = 0.0;      ///< 默认加速度（rad/s²）。
    double default_mit_kp = 0.0;     ///< 默认 MIT 刚度 kp。
    double default_mit_kd = 0.0;     ///< 默认 MIT 阻尼 kd。
    double mit_kp_max = 0.0;         ///< 允许的最大 MIT 刚度 kp。
    double mit_kd_max = 0.0;         ///< 允许的最大 MIT 阻尼 kd。
  };
  /// 单个执行器组上报的能力描述。
  struct GroupCapability {
    std::uint32_t group_bit = 0;                 ///< 组位掩码。
    std::string group_name;                      ///< 执行器组名。
    std::string default_mode = "UNSPECIFIED";    ///< 默认控制模式。
    std::vector<std::string> supported_modes;    ///< 支持的控制模式列表。
    std::vector<std::string> bumpless_modes;     ///< 支持无扰切换的控制模式列表。
    bool has_brake = false;                      ///< 组内执行器是否带机械抱闸。
    std::vector<JointCapability> joints;         ///< 组内各关节能力列表。
  };
  /// 整机上报的机型能力矩阵。
  struct Capabilities {
    std::string model_code;               ///< 机型代码。
    std::string variant;                  ///< 当前激活的硬件变体名。
    std::vector<GroupCapability> groups;  ///< 各执行器组能力列表。
    /// 按组名查找执行器组能力描述，未找到时返回 std::nullopt。
    std::optional<GroupCapability> group(const std::string& name) const;
  };
  /// 查询设备上报的机型能力矩阵。
  Capabilities get_capabilities(double timeout_s = 5.0);
  /// 打包同步下发单轴或多轴直控目标帧（必传 delegated=false 的租约，MIT 无自动重力补偿，须低于 100 ms 刷新）。
  Json send_actuators(const LeaseGuard& lease, const std::string& group,
                      const std::vector<ActuatorTarget>& items, std::uint64_t sequence = 0,
                      double timeout_s = 5.0);
  /// 非阻塞（no_ack）下发单轴或多轴直控目标帧，适合高频伺服回路。
  Json send_actuators_nowait(const LeaseGuard& lease, const std::string& group,
                             const std::vector<ActuatorTarget>& items,
                             std::uint64_t sequence = 0);
  /// 发布实时流式关节目标设定点（推荐 50 Hz 连续跟踪，单位 rad / rad/s / Nm）。
  Json stream_joints(const LeaseGuard& lease, const shidou::v1::JointAngleTarget& target,
                     const std::string& group = "", double timeout_s = 5.0);
  /// 非阻塞（no_ack）发布实时流式关节目标设定点。
  Json stream_joints_nowait(const LeaseGuard& lease,
                            const shidou::v1::JointAngleTarget& target,
                            const std::string& group = "");
  /// 通过 RPC 发起关节空间点到点运动（异步返回 action_id，单位 rad）。
  Json move_joints(const LeaseGuard& lease, const shidou::v1::JointAngleTarget& target,
                   const std::string& group = "", double timeout_s = 5.0);
  /// 发布实时流式笛卡尔末端位姿目标（需先调用 enter_servo()）。
  Json stream_pose(const LeaseGuard& lease, const shidou::v1::CartesianTarget& target,
                   const std::string& group = "", double timeout_s = 5.0);
  /// 非阻塞（no_ack）发布实时流式笛卡尔末端位姿目标。
  Json stream_pose_nowait(const LeaseGuard& lease,
                          const shidou::v1::CartesianTarget& target,
                          const std::string& group = "");
  /// 进入重力补偿拖拽示教模式（damping_scale 调节拖动阻尼比例）。
  Json enter_teach(const LeaseGuard& lease, const std::string& group, double damping_scale = 1.0,
                   double timeout_s = 5.0);
  /// 退出拖拽示教模式并回到正常受控状态。
  Json exit_teach(const LeaseGuard& lease, const std::string& group, double timeout_s = 5.0);
  /// 进入实时笛卡尔伺服模式，可限制线速度（m/s）与角速度（rad/s）上限。
  Json enter_servo(const LeaseGuard& lease, const std::string& group,
                   const std::string& ee_frame = "", double max_linear_vel = 0.0,
                   double max_angular_vel = 0.0, double timeout_s = 5.0);
  /// 退出实时笛卡尔伺服模式。
  Json exit_servo(const LeaseGuard& lease, const std::string& group,
                  const std::string& ee_frame = "", double timeout_s = 5.0);
  /// 查询指定 action_id 对应的异步动作执行状态与进度。
  Json get_action_status(const std::string& action_id, double timeout_s = 5.0);
  /// 请求取消指定 action_id 对应的异步动作。
  Json cancel_action(const std::string& action_id, double timeout_s = 5.0);
  /// 列出当前正在执行的活跃异步动作。
  Json list_active_actions(double timeout_s = 5.0);
  /// 查询指定机械臂组当前末端 TCP 位姿（只读 RPC）。
  Json get_tcp_pose(const std::string& group, const std::string& base_frame = "base_link",
                    const std::string& ee_frame = "", double timeout_s = 5.0);
  /// 计算给定关节角（rad）的正运动学末端位姿（只读 RPC）。
  Json compute_fk(const std::string& group, const std::vector<double>& positions,
                  const std::string& base_frame = "base_link", const std::string& ee_frame = "",
                  double timeout_s = 5.0);
  /// 求解目标末端位姿的逆运动学关节角（只读 RPC）。
  Json compute_ik(const std::string& group, const shidou::v1::Pose& target_pose,
                  const std::vector<double>& seed_positions = {},
                  const std::string& base_frame = "base_link", const std::string& ee_frame = "",
                  double timeout_s = 5.0);
  /// 移动到机型定义的命名预设姿态（如 "home" / "ready" / "park"，vel_scale 范围 (0, 1]）。
  Json move_preset(const LeaseGuard& lease, const std::string& group, const std::string& preset,
                   double vel_scale = 0.5, double timeout_s = 5.0);
  /// 设置夹爪归一化目标（position 范围 [0.0, 1.0]，max_effort 限制加速度与硬件力矩上限）。
  Json set_gripper(const LeaseGuard& lease, const shidou::v1::SetGripperRequest& request,
                   double timeout_s = 5.0);
  /// 控制升降推杆高度（m）与最大速度（m/s）。
  Json set_lift(const LeaseGuard& lease, double height_m, double max_vel_mps = 0.05,
                double timeout_s = 5.0);
  /// 下发底盘速度（vx m/s，wz rad/s，hold_ms 安全看门狗毫秒）。
  Json stream_chassis_velocity(const LeaseGuard& lease, double vx, double wz,
                               std::uint32_t hold_ms = 0, double timeout_s = 5.0);
  /// 非阻塞（no_ack）下发底盘速度指令，适合高频遥操作或闭环控制。
  Json stream_chassis_velocity_nowait(const LeaseGuard& lease, double vx, double wz,
                                      std::uint32_t hold_ms = 0);
  /// 发起单目标笛卡尔规划运动。
  Json move_pose(const LeaseGuard& lease,
                 const shidou::v1::CartesianMoveSingleRequest& request,
                 double timeout_s = 5.0);
  /// 发起多路点融合笛卡尔轨迹运动。
  Json move_waypoints(const LeaseGuard& lease,
                      const shidou::v1::CartesianMoveMultiRequest& request,
                      double timeout_s = 5.0);
  /// 触发整机急停（无需租约，跳过回零立即瞬断动力并锁存）。
  Json estop(const std::string& reason = "sdk_estop", double timeout_s = 5.0);

  /// 获取原始 JSON 全局状态快照（只读）。
  Json get_snapshot(double timeout_s = 5.0);
  /// 获取结构化全局状态快照 RobotGlobalState（只读）。
  shidou::v1::RobotGlobalState get_global_state(double timeout_s = 5.0);
  /// 查询近期故障账本历史（limit=0 使用服务端默认条数）。
  Json get_fault_history(std::uint32_t limit = 0, double timeout_s = 5.0);
  /// 查询设备运行与通信诊断信息。
  Json get_diagnostics(double timeout_s = 5.0);
  /// 列出已注册传感器及其状态。
  Json list_sensors(double timeout_s = 5.0);
  /// 列出当前控制引擎注册的控制器信息。
  Json list_controllers(double timeout_s = 5.0);
  /// 查询机器人身份信息（含唯一序列号 sn 与机型变体）。
  Json get_identity(double timeout_s = 5.0);
  /// 查询各执行器组当前租约与控制权归属。
  Json get_ownership(double timeout_s = 5.0);
  /// 查询网关服务状态与连接统计。
  Json get_gateway_status(double timeout_s = 5.0);
  /// 查询近期转发至下游的控制命令记录（用于调试排障）。
  Json get_forwarded_commands(std::uint32_t limit = 16, double timeout_s = 5.0);
  /// 经 HTTPS :8443 同步模型资产并按 assets_sha256 本地缓存（须先设置 cache_dir）。
  AssetSyncResult sync_assets(std::optional<std::uint16_t> https_port = std::nullopt,
                              double timeout_s = 20.0);

  struct Impl;

 private:
  explicit RobotClient(std::unique_ptr<Impl> impl);
  std::unique_ptr<Impl> impl_;
};

/// 持有控制租约并默认每 300 ms 自动续期的 RAII 守卫，析构或 release() 时释放。
class LeaseGuard {
 public:
  LeaseGuard(LeaseGuard&&) noexcept = default;
  LeaseGuard& operator=(LeaseGuard&&) noexcept = default;
  LeaseGuard(const LeaseGuard&) = delete;
  LeaseGuard& operator=(const LeaseGuard&) = delete;
  ~LeaseGuard();

  /// 租约唯一标识 ID。
  std::string lease_id() const;
  /// 租约单调递增世代号（每次重新获取递增）。
  std::uint64_t epoch() const;
  /// 租约覆盖的执行器组位掩码。
  std::uint32_t group_mask() const;
  /// 申请租约时请求的 TTL（毫秒）。
  std::uint64_t requested_ttl_ms() const;
  /// 网关实际授予的 TTL（毫秒）。
  std::uint64_t granted_ttl_ms() const;
  /// 租约是否已被显式或自动释放。
  bool is_released() const;
  /// 租约当前是否仍处于有效活跃状态。
  bool is_active() const;
  /// 返回用于控制命令鉴权的租约令牌 JSON。
  Json token() const;
  /// 后台自动续期成功次数。
  std::uint64_t renewals() const;
  /// 后台自动续期失败次数。
  std::uint64_t renew_errors() const;
  /// 续期过期后的自动重新申请次数。
  std::uint64_t reacquisitions() const;
  /// 最近一次续期时服务端返回的剩余有效时间（毫秒）。
  std::uint64_t last_remaining_ms() const;
  /// 最近一次续期失败的错误描述。
  std::string last_renew_error() const;
  /// 立即主动续期一次并返回剩余有效时间（毫秒）。
  std::uint64_t refresh();
  /// 主动释放租约（可重复调用；若启用 stop_before_release 则先软停至 HOLD）。
  void release();

 private:
  friend class RobotClient;
  friend struct LeaseAccess;
  explicit LeaseGuard(std::shared_ptr<LeaseState> state);
  std::shared_ptr<LeaseState> state_;
};

}  // namespace shidou::sdk
