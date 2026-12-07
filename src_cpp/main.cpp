#include "handeye_calib.h"

#include <chrono>
#include <cstdlib>
#include <fstream>
#include <future>
#include <iostream>
#include <string>

namespace {

void printUsage() {
    std::cout
        << "Usage: handeye_calib <data_dir> [options]\n"
        << "\n"
        << "  <data_dir>   build/out directory (each sub-folder contains geometry.json and robotPos.csv)\n"
        << "\n"
        << "General options:\n"
        << "  --help                          Show this help\n"
        << "  --timeout <sec>                 Processing timeout, default 120; <=0 disables it\n"
        << "  --log <file>                    Optional: write a Chinese process log\n"
        << "  --result <file>                 Result JSON path, default handeye_result.json\n"
        << "\n"
        << "Solver options:\n"
        << "  --sample-step <N>               Use every N-th frame in the solve, default 3\n"
        << "  --normal-weight <W>             Weight of the beam-direction residual, default 600\n"
        << "  --random-starts <N>             Number of random initial guesses, default 12\n"
        << "  --seed <N>                      Random seed, default 1\n"
        << "  --lm-max-iter <N>               Max LM iterations per solve, default 200\n"
        << "\n"
        << "Data-quality thresholds (reported with acquisition hints when violated):\n"
        << "  --min-total-frames <N>          Minimum total frames, default 30\n"
        << "  --min-group-frames <N>          Minimum frames per group, default 10\n"
        << "  --min-orbit-span-deg <D>        Minimum C-arm orbit span per group, default 20\n"
        << "  --min-axis-spread-deg <D>       Minimum max angle between group axes, default 10\n"
        << "  --min-robot-rotation-deg <D>    Minimum robot flange orientation change, default 5\n"
        << "  --zero-roll-tol-deg <D>         Zero-roll panel reference threshold, default 5\n"
        << "\n"
        << "Result thresholds:\n"
        << "  --max-median-point-mm <D>       Max median point residual, default 10\n"
        << "  --max-median-normal-deg <D>     Max median direction residual, default 3\n"
        << "\n"
        << "Example:\n"
        << "  handeye_calib /work/build/out --timeout 300 --log /tmp/he.log \\\n"
        << "      --result /tmp/handeye_result.json\n";
}

bool parseDouble(const std::string& s, double& v) {
    try {
        size_t used = 0;
        v = std::stod(s, &used);
        return used == s.size();
    } catch (...) {
        return false;
    }
}

bool parseInt(const std::string& s, int& v) {
    try {
        size_t used = 0;
        long long tmp = std::stoll(s, &used);
        if (used != s.size()) return false;
        v = static_cast<int>(tmp);
        return true;
    } catch (...) {
        return false;
    }
}

void printSummary(HandEyeCalib::Code code, const HandEyeCalib::Output& out) {
    std::cout << "Status: " << HandEyeCalib::CodeName(code) << "\n";
    if (!out.message_en.empty()) std::cout << "Detail: " << out.message_en << "\n";

    if (code == HandEyeCalib::Code::Success) {
        std::cout << "Process time: " << out.process_time_sec << " s\n";
        std::cout << "Point residual: median " << out.resid_point_med << " mm, p95 "
                  << out.resid_point_p95 << " mm\n";
        std::cout << "Direction residual: median " << out.resid_normal_med << " deg, p95 "
                  << out.resid_normal_p95 << " deg\n";
        const HandEyeCalib::XyzAbc& Z = out.Z_xyzabc;
        const HandEyeCalib::XyzAbc& X = out.X_det_xyzabc;
        std::cout << "Z (base<-phantom) XYZABC: x=" << Z.x << ", y=" << Z.y << ", z=" << Z.z
                  << ", A=" << Z.A << ", B=" << Z.B << ", C=" << Z.C << "\n";
        std::cout << "X (flange<-detector) XYZABC: x=" << X.x << ", y=" << X.y << ", z=" << X.z
                  << ", A=" << X.A << ", B=" << X.B << ", C=" << X.C << "\n";
        for (const auto& g : out.groups) {
            std::cout << "  Group " << g.name << ": frames " << g.frames << ", orbit span "
                      << g.orbit_span_deg << " deg, point median " << g.median_point_residual_mm
                      << " mm, direction median " << g.median_normal_residual_deg << " deg\n";
            std::cout << "    isocenter(base) (" << g.isocenter_base(0) << ", "
                      << g.isocenter_base(1) << ", " << g.isocenter_base(2) << ") mm, axis(base) ("
                      << g.axis_base(0) << ", " << g.axis_base(1) << ", " << g.axis_base(2)
                      << ")\n";
        }
    }

    for (const auto& w : out.warnings_en) std::cout << "Warning: " << w << "\n";
    for (const auto& h : out.hints_en) std::cout << "Hint: " << h << "\n";
}

} // namespace

int main(int argc, char* argv[]) {
    if (argc < 2) {
        printUsage();
        return -1;
    }

    std::string data_dir = argv[1];
    if (data_dir == "-h" || data_dir == "--help") {
        printUsage();
        return 0;
    }

    HandEyeCalib::InputParams params;
    std::string log_path;
    std::string result_path = "handeye_result.json";

    for (int i = 2; i < argc; ++i) {
        std::string arg = argv[i];
        if (arg == "--help" || arg == "-h") {
            printUsage();
            return 0;
        }

        std::string key = arg;
        std::string value;
        const auto eq = arg.find('=');
        if (eq != std::string::npos) {
            key = arg.substr(0, eq);
            value = arg.substr(eq + 1);
        } else {
            if (i + 1 >= argc) {
                std::cerr << "Error: option " << arg << " is missing a value.\n";
                printUsage();
                return -1;
            }
            value = argv[++i];
        }

        bool ok = true;
        if (key == "--timeout") ok = parseDouble(value, params.timeout_seconds);
        else if (key == "--log") log_path = value;
        else if (key == "--result") result_path = value;
        else if (key == "--sample-step") ok = parseInt(value, params.sample_step);
        else if (key == "--normal-weight") ok = parseDouble(value, params.normal_weight);
        else if (key == "--random-starts") ok = parseInt(value, params.random_starts);
        else if (key == "--lm-max-iter") ok = parseInt(value, params.lm_max_iter);
        else if (key == "--min-total-frames") ok = parseInt(value, params.min_total_frames);
        else if (key == "--min-group-frames") ok = parseInt(value, params.min_group_frames);
        else if (key == "--min-orbit-span-deg") ok = parseDouble(value, params.min_orbit_span_deg);
        else if (key == "--min-axis-spread-deg") ok = parseDouble(value, params.min_axis_spread_deg);
        else if (key == "--min-robot-rotation-deg")
            ok = parseDouble(value, params.min_robot_rotation_deg);
        else if (key == "--zero-roll-tol-deg")
            ok = parseDouble(value, params.zero_roll_tol_deg);
        else if (key == "--max-median-point-mm")
            ok = parseDouble(value, params.max_median_point_residual_mm);
        else if (key == "--max-median-normal-deg")
            ok = parseDouble(value, params.max_median_normal_residual_deg);
        else if (key == "--seed") {
            int seed = 0;
            ok = parseInt(value, seed);
            if (ok) params.seed = static_cast<unsigned int>(seed);
        } else {
            std::cerr << "Error: unknown option " << key << "\n";
            printUsage();
            return -1;
        }

        if (!ok) {
            std::cerr << "Error: invalid value for " << key << ": " << value << "\n";
            return -1;
        }
    }

    HandEyeCalib::Output output;
    HandEyeCalib::Code code = HandEyeCalib::Code::ProcessError;

    // 超时兜底：把 Process 放到异步线程；超时后后台线程无法安全终止，直接退出进程。
    if (params.timeout_seconds > 0.0) {
        std::future<HandEyeCalib::Code> future = std::async(std::launch::async, [&]() {
            return HandEyeCalib::Process(data_dir, params, output);
        });
        const auto wait_ms = std::chrono::milliseconds(
            static_cast<long long>(params.timeout_seconds * 1000.0));
        if (future.wait_for(wait_ms) == std::future_status::timeout) {
            std::cerr << "Error: processing timed out (" << params.timeout_seconds
                      << " s), forcing exit!\n";
            std::quick_exit(-1);
        }
        code = future.get();
    } else {
        code = HandEyeCalib::Process(data_dir, params, output);
    }

    printSummary(code, output);

    // 可选：保存中文日志
    if (!log_path.empty()) {
        std::ofstream ofs(log_path, std::ios::binary);
        if (!ofs) {
            std::cerr << "Warning: cannot write log file: " << log_path << "\n";
        } else {
            ofs << "状态：" << HandEyeCalib::CodeMessage(code) << "（"
                << HandEyeCalib::CodeName(code) << "）\n";
            ofs << output.log;
        }
    }

    // 结果 JSON（成功/失败都写，便于上层反馈与排查）
    {
        const std::string json = HandEyeCalib::WriteResultJson(data_dir, params, code, output);
        std::ofstream ofs(result_path, std::ios::binary);
        if (!ofs) {
            std::cerr << "Warning: cannot write result JSON: " << result_path << "\n";
        } else {
            ofs << json;
            std::cout << "Result JSON: " << result_path << "\n";
        }
    }

    return (code == HandEyeCalib::Code::Success) ? 0 : -1;
}
