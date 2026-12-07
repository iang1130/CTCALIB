#ifndef HANDEYE_CALIB_H
#define HANDEYE_CALIB_H

// Eigen 线性代数 / 几何
#include <Eigen/Core>
#include <Eigen/Geometry>

// 标准库依赖
#include <string>
#include <vector>

// 命名空间隔离，避免命名冲突
namespace HandEyeCalib {

/**
 * @brief 处理函数返回状态码
 */
enum class Code {
    Success = 0,             // 处理成功
    InvalidInput = -1,       // 输入参数无效（目录不存在/参数非法）
    DataError = -2,          // 数据文件缺失、格式错误、帧数不匹配
    InsufficientData = -3,   // 有效帧数不足（输入点不够）
    PoseDiversity = -4,      // 姿态不够分散（轨道跨度/旋转轴/机器人姿态不足）
    ProcessError = -5,       // 求解过程出错（数值异常、迭代失败）
    ResultOutOfRange = -6,   // 结果超出合理范围（残差过大）
    Timeout = -7             // 处理超时
};

/**
 * @brief KUKA XYZABC 表示（X/Y/Z mm，A/B/C deg，Z-Y-X 欧拉角）
 */
struct XyzAbc {
    double x = 0.0, y = 0.0, z = 0.0;
    double A = 0.0, B = 0.0, C = 0.0;
};

/**
 * @brief 处理函数输入参数结构体
 */
struct InputParams {
    // ---- 求解参数 ----
    int sample_step = 3;              // 求解时每 N 帧取一帧（残差评估仍用全部帧）
    double normal_weight = 600.0;     // 光束方向残差权重（等效 mm）
    int random_starts = 12;           // 全局点解额外随机初值个数（多起点）
    unsigned int seed = 1;            // 随机初值种子
    int lm_max_iter = 200;            // LM 最大迭代次数

    // ---- 数据量与分散度门限（不满足时给出采集建议）----
    int min_total_frames = 30;        // 所有组有效帧总数下限
    int min_group_frames = 10;        // 每组有效帧数下限
    double min_orbit_span_deg = 20.0;      // 每组 C 臂轨道角度跨度下限（度）
    double min_axis_spread_deg = 10.0;     // 各组旋转轴之间最大夹角下限（度）
    double min_robot_rotation_deg = 5.0;   // 机器人法兰姿态变化下限（度）
    double zero_roll_tol_deg = 5.0;        // 零滚转平板参考帧判定阈值（度）

    // ---- 结果合理性门限 ----
    double max_median_point_residual_mm = 10.0;    // 点位残差中位数上限
    double max_median_normal_residual_deg = 3.0;   // 方向残差中位数上限

    // ---- 运行控制 ----
    double timeout_seconds = 120.0;   // 超时时间（秒），<= 0 表示不限制
};

/**
 * @brief 单个数据组的统计信息
 */
struct GroupInfo {
    std::string name;                 // 组名（build/out 下的子目录名）
    int frames = 0;                   // 有效帧数
    double f_px = 0.0;                // 共享焦距（像素）
    double pixel_mm = 0.0;            // 像元尺寸（mm）
    double sid_mm = 0.0;              // 标定 SID（mm）
    double sad_mm = 0.0;              // 标定 SAD（mm）
    Eigen::Vector3d axis = Eigen::Vector3d::Zero();        // 旋转轴（模体系）
    Eigen::Vector3d isocenter = Eigen::Vector3d::Zero();   // 等中心（模体系）
    Eigen::Vector3d axis_base = Eigen::Vector3d::Zero();   // 旋转轴（机器人基座系）
    Eigen::Vector3d isocenter_base = Eigen::Vector3d::Zero(); // 等中心（机器人基座系）
    double orbit_span_deg = 0.0;      // 由图像重建的源轨道角度跨度
    double median_point_residual_mm = 0.0;    // 该组点位残差中位
    double median_normal_residual_deg = 0.0;  // 该组方向残差中位
    bool source_accept_ok = true;     // 上游 geometry.json 的验收标记
};

/**
 * @brief 处理函数输出结果结构体
 */
struct Output {
    // 状态与反馈
    std::string status;               // "success" / "failed"
    std::string message;              // 一句话结果/错误说明（中文：日志/JSON）
    std::string message_en;           // 英文说明（控制台输出）
    std::vector<std::string> warnings; // 警告（不影响成功/失败，中文）
    std::vector<std::string> warnings_en; // 警告英文版（控制台）
    std::vector<std::string> hints;    // 给用户的改进建议（采集/参数，中文）
    std::vector<std::string> hints_en; // 建议英文版（控制台）
    std::string log;                   // 中文过程日志

    // 手眼结果（与 Python 版 handeye_result.json 字段一致）
    Eigen::Matrix4d Z = Eigen::Matrix4d::Identity();       // T_base<-phantom
    Eigen::Matrix4d X_det = Eigen::Matrix4d::Identity();   // T_flange<-探测器
    Eigen::Matrix4d X_iso = Eigen::Matrix4d::Identity();   // T_flange<-等中心
    XyzAbc Z_xyzabc;
    XyzAbc X_det_xyzabc;
    XyzAbc X_iso_xyzabc;

    Eigen::Vector3d xd_flange = Eigen::Vector3d::Zero();   // 探测器中心在法兰系（mm）
    Eigen::Vector3d nf_flange = Eigen::Vector3d::UnitZ();  // 光束方向在法兰系（单位向量）

    double resid_point_med = 0.0;     // 点位残差中位数（mm）
    double resid_point_p95 = 0.0;     // 点位残差 p95（mm）
    double resid_normal_med = 0.0;    // 方向残差中位数（deg）
    double resid_normal_p95 = 0.0;    // 方向残差 p95（deg）

    Eigen::Vector3d isocenter_base = Eigen::Vector3d::Zero();   // 等中心在机器人系
    Eigen::Vector3d axis_base = Eigen::Vector3d::Zero();        // 旋转轴在机器人系
    Eigen::Vector3d isocenter_flange = Eigen::Vector3d::Zero(); // 等中心在法兰系
    Eigen::Vector3d axis_flange = Eigen::Vector3d::Zero();      // 旋转轴在法兰系

    std::vector<GroupInfo> groups;    // 每组统计
    double process_time_sec = 0.0;    // 处理耗时（秒）
};

/**
 * @brief 手眼标定核心函数
 * @param data_dir 数据目录（通常为 .../build/out，每组一个子目录）
 * @param params   输入参数
 * @param output   输出结果（直接写入）
 * @return Code    处理状态码
 */
Code Process(const std::string& data_dir, const InputParams& params, Output& output);

/**
 * @brief 生成结果 JSON 文本（成功/失败均写，便于上层反馈）
 */
std::string WriteResultJson(const std::string& data_dir, const InputParams& params,
                            Code code, const Output& output);

/**
 * @brief 状态码 -> 英文短名（用于 JSON）
 */
const char* CodeName(Code code);

/**
 * @brief 状态码 -> 中文说明
 */
const char* CodeMessage(Code code);

}

#endif // HANDEYE_CALIB_H
