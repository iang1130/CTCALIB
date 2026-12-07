#include "handeye_calib.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <random>
#include <sstream>
#include <stdexcept>
#include <utility>

namespace HandEyeCalib {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDeg2Rad = kPi / 180.0;
constexpr double kRad2Deg = 180.0 / kPi;

// ============================================================================
// 轻量 JSON 解析（仅依赖标准库，避免引入 nlohmann 等外部依赖）
// ============================================================================
struct JValue {
    enum Type { NUL, BOOLEAN, NUMBER, STRING, ARRAY, OBJECT } type = NUL;
    bool boolean = false;
    double number = 0.0;
    std::string str;
    std::vector<JValue> array;
    std::vector<std::pair<std::string, JValue>> object;

    const JValue* find(const std::string& key) const {
        if (type != OBJECT) return nullptr;
        for (const auto& kv : object)
            if (kv.first == key) return &kv.second;
        return nullptr;
    }
};

class JParser {
public:
    explicit JParser(const std::string& text) : s_(text) {}

    JValue parse() {
        skipWs();
        JValue v = parseValue();
        skipWs();
        if (pos_ != s_.size()) fail("根对象结束后存在多余字符");
        return v;
    }

private:
    const std::string& s_;
    size_t pos_ = 0;

    [[noreturn]] void fail(const std::string& msg) const {
        throw std::runtime_error("JSON 解析错误（位置 " + std::to_string(pos_) + "）：" + msg);
    }

    void skipWs() {
        while (pos_ < s_.size()) {
            char c = s_[pos_];
            if (c == ' ' || c == '\t' || c == '\n' || c == '\r') ++pos_;
            else break;
        }
    }

    char peek() const {
        if (pos_ >= s_.size()) fail("意外的文件结尾");
        return s_[pos_];
    }

    bool consume(char c) {
        if (pos_ < s_.size() && s_[pos_] == c) { ++pos_; return true; }
        return false;
    }

    void expect(char c) {
        if (!consume(c)) fail(std::string("期望字符 '") + c + "'");
    }

    static void appendUtf8(std::string& out, unsigned int cp) {
        if (cp <= 0x7F) {
            out.push_back(static_cast<char>(cp));
        } else if (cp <= 0x7FF) {
            out.push_back(static_cast<char>(0xC0 | (cp >> 6)));
            out.push_back(static_cast<char>(0x80 | (cp & 0x3F)));
        } else if (cp <= 0xFFFF) {
            out.push_back(static_cast<char>(0xE0 | (cp >> 12)));
            out.push_back(static_cast<char>(0x80 | ((cp >> 6) & 0x3F)));
            out.push_back(static_cast<char>(0x80 | (cp & 0x3F)));
        } else {
            out.push_back(static_cast<char>(0xF0 | (cp >> 18)));
            out.push_back(static_cast<char>(0x80 | ((cp >> 12) & 0x3F)));
            out.push_back(static_cast<char>(0x80 | ((cp >> 6) & 0x3F)));
            out.push_back(static_cast<char>(0x80 | (cp & 0x3F)));
        }
    }

    static int hexVal(char c) {
        if (c >= '0' && c <= '9') return c - '0';
        if (c >= 'a' && c <= 'f') return c - 'a' + 10;
        if (c >= 'A' && c <= 'F') return c - 'A' + 10;
        return -1;
    }

    JValue parseValue() {
        skipWs();
        char c = peek();
        switch (c) {
        case '{': return parseObject();
        case '[': return parseArray();
        case '"': {
            JValue v;
            v.type = JValue::STRING;
            v.str = parseString();
            return v;
        }
        case 't':
        case 'f': return parseBool();
        case 'n': return parseNull();
        default: return parseNumber();
        }
    }

    JValue parseObject() {
        JValue v;
        v.type = JValue::OBJECT;
        expect('{');
        skipWs();
        if (consume('}')) return v;
        while (true) {
            skipWs();
            if (peek() != '"') fail("对象的键必须是字符串");
            std::string key = parseString();
            skipWs();
            expect(':');
            JValue val = parseValue();
            v.object.emplace_back(std::move(key), std::move(val));
            skipWs();
            if (consume(',')) continue;
            expect('}');
            break;
        }
        return v;
    }

    JValue parseArray() {
        JValue v;
        v.type = JValue::ARRAY;
        expect('[');
        skipWs();
        if (consume(']')) return v;
        while (true) {
            v.array.push_back(parseValue());
            skipWs();
            if (consume(',')) continue;
            expect(']');
            break;
        }
        return v;
    }

    JValue parseBool() {
        JValue v;
        v.type = JValue::BOOLEAN;
        if (s_.compare(pos_, 4, "true") == 0) {
            pos_ += 4; v.boolean = true;
        } else if (s_.compare(pos_, 5, "false") == 0) {
            pos_ += 5; v.boolean = false;
        } else {
            fail("非法字面量");
        }
        return v;
    }

    JValue parseNull() {
        if (s_.compare(pos_, 4, "null") != 0) fail("非法字面量");
        pos_ += 4;
        return JValue();
    }

    std::string parseString() {
        expect('"');
        std::string out;
        while (true) {
            if (pos_ >= s_.size()) fail("字符串未闭合");
            char c = s_[pos_++];
            if (c == '"') break;
            if (c != '\\') { out.push_back(c); continue; }
            if (pos_ >= s_.size()) fail("转义序列不完整");
            char e = s_[pos_++];
            switch (e) {
            case '"': out.push_back('"'); break;
            case '\\': out.push_back('\\'); break;
            case '/': out.push_back('/'); break;
            case 'b': out.push_back('\b'); break;
            case 'f': out.push_back('\f'); break;
            case 'n': out.push_back('\n'); break;
            case 'r': out.push_back('\r'); break;
            case 't': out.push_back('\t'); break;
            case 'u': {
                if (pos_ + 4 > s_.size()) fail("\\u 转义不完整");
                unsigned int cp = 0;
                for (int i = 0; i < 4; ++i) {
                    int h = hexVal(s_[pos_ + i]);
                    if (h < 0) fail("\\u 转义含非法十六进制字符");
                    cp = (cp << 4) | static_cast<unsigned int>(h);
                }
                pos_ += 4;
                appendUtf8(out, cp);
                break;
            }
            default: fail("未知转义字符");
            }
        }
        return out;
    }

    JValue parseNumber() {
        const char* begin = s_.c_str() + pos_;
        char* end = nullptr;
        double d = std::strtod(begin, &end);
        if (end == begin) fail("非法数字");
        pos_ += static_cast<size_t>(end - begin);
        JValue v;
        v.type = JValue::NUMBER;
        v.number = d;
        return v;
    }
};

// ============================================================================
// 基础工具
// ============================================================================
bool readText(const std::string& path, std::string& text, std::string& err,
              std::string& err_en) {
    std::ifstream ifs(path, std::ios::binary);
    if (!ifs) {
        err = "无法打开文件：" + path;
        err_en = "cannot open file: " + path;
        return false;
    }
    std::ostringstream ss;
    ss << ifs.rdbuf();
    text = ss.str();
    return true;
}

bool jsonNumber(const JValue& obj, const char* key, double& out, std::string& err,
                const std::string& context) {
    const JValue* v = obj.find(key);
    if (!v || v->type != JValue::NUMBER) {
        err = context + " 缺少数值字段 \"" + key + "\"";
        return false;
    }
    out = v->number;
    return true;
}

bool jsonVec3(const JValue& obj, const char* key, Eigen::Vector3d& out, std::string& err,
              const std::string& context) {
    const JValue* v = obj.find(key);
    if (!v || v->type != JValue::ARRAY || v->array.size() != 3 ||
        v->array[0].type != JValue::NUMBER || v->array[1].type != JValue::NUMBER ||
        v->array[2].type != JValue::NUMBER) {
        err = context + " 缺少合法的三维向量字段 \"" + key + "\"";
        return false;
    }
    out << v->array[0].number, v->array[1].number, v->array[2].number;
    return true;
}

double median(std::vector<double> v) {
    if (v.empty()) return 0.0;
    std::sort(v.begin(), v.end());
    size_t n = v.size();
    if (n % 2 == 1) return v[n / 2];
    return 0.5 * (v[n / 2 - 1] + v[n / 2]);
}

double percentile(std::vector<double> v, double p) {
    if (v.empty()) return 0.0;
    std::sort(v.begin(), v.end());
    if (v.size() == 1) return v[0];
    double pos = static_cast<double>(v.size() - 1) * p / 100.0;
    size_t lo = static_cast<size_t>(std::floor(pos));
    size_t hi = static_cast<size_t>(std::ceil(pos));
    if (lo == hi) return v[lo];
    double w = pos - static_cast<double>(lo);
    return v[lo] * (1.0 - w) + v[hi] * w;
}

Eigen::Matrix3d eulerZYX(double A_deg, double B_deg, double C_deg) {
    const double a = A_deg * kDeg2Rad;
    const double b = B_deg * kDeg2Rad;
    const double c = C_deg * kDeg2Rad;
    Eigen::Matrix3d Rz, Ry, Rx;
    Rz << std::cos(a), -std::sin(a), 0.0,
          std::sin(a),  std::cos(a), 0.0,
          0.0,         0.0,        1.0;
    Ry << std::cos(b), 0.0, std::sin(b),
          0.0,        1.0, 0.0,
         -std::sin(b), 0.0, std::cos(b);
    Rx << 1.0, 0.0,        0.0,
          0.0, std::cos(c), -std::sin(c),
          0.0, std::sin(c),  std::cos(c);
    return Rz * Ry * Rx;
}

Eigen::Matrix3d expmap(const Eigen::Vector3d& w) {
    const double theta = w.norm();
    if (theta < 1e-12) return Eigen::Matrix3d::Identity();
    return Eigen::AngleAxisd(theta, w / theta).toRotationMatrix();
}

Eigen::Matrix4d vecT(const Eigen::Vector3d& rv, const Eigen::Vector3d& t) {
    Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
    T.block<3, 3>(0, 0) = expmap(rv);
    T.block<3, 1>(0, 3) = t;
    return T;
}

double clampd(double v, double lo, double hi) {
    return std::max(lo, std::min(hi, v));
}

// ============================================================================
// 数据加载
// ============================================================================
struct Frame {
    Eigen::Matrix4d G = Eigen::Matrix4d::Identity(); // T_base<-flange
    Eigen::Vector3d D = Eigen::Vector3d::Zero();     // 探测器中心（模体系）
    Eigen::Vector3d n = Eigen::Vector3d::UnitZ();    // 光束方向（模体系）
    Eigen::Vector3d C = Eigen::Vector3d::Zero();     // 源点（模体系）
    Eigen::Vector3d u = Eigen::Vector3d::UnitX();    // 平板图像 u 轴（模体系）
    Eigen::Vector3d v = Eigen::Vector3d::UnitY();    // 平板图像 v 轴（模体系）
};

struct Group {
    std::string name;
    double f = 0.0, u0 = 0.0, v0 = 0.0, pix = 0.0;
    double sid = 0.0, sad = 0.0;
    Eigen::Vector3d iso = Eigen::Vector3d::Zero();
    Eigen::Vector3d axis = Eigen::Vector3d::UnitZ();
    bool accept_ok = true;
    double orbit_span = 0.0;
    std::vector<Frame> frames;
};

/**
 * @brief 由投影矩阵 P 反推源点 / 探测器中心 / 光束方向（与 Python 版一致）
 */
bool beamFromP(const Eigen::Matrix<double, 3, 4>& P, const Eigen::Vector3d& iso,
               double f, double u0, double v0, double pix,
               Eigen::Vector3d& C, Eigen::Vector3d& D, Eigen::Vector3d& n,
               Eigen::Vector3d& u, Eigen::Vector3d& v,
               std::string& err) {
    const Eigen::Matrix3d M = P.block<3, 3>(0, 0);
    const Eigen::Vector3d p4 = P.block<3, 1>(0, 3);
    if (std::fabs(M.determinant()) < 1e-12) {
        err = "投影矩阵奇异（det≈0），无法反推源点";
        return false;
    }
    C = -(M.inverse() * p4);

    Eigen::Matrix3d Kinv;
    Kinv << 1.0 / f, 0.0, -u0 / f,
            0.0, 1.0 / f, -v0 / f,
            0.0, 0.0, 1.0;
    Eigen::Matrix3d A = Kinv * M;
    const double s = std::cbrt(std::fabs(A.determinant()));
    if (s < 1e-12) {
        err = "投影矩阵尺度异常，无法反推相机内参";
        return false;
    }
    Eigen::Matrix3d R = A / s;
    Eigen::JacobiSVD<Eigen::Matrix3d> svd(R, Eigen::ComputeFullU | Eigen::ComputeFullV);
    R = svd.matrixU() * svd.matrixV().transpose();

    u = R.row(0).transpose();
    v = R.row(1).transpose();
    n = R.row(2).transpose();
    if (n.dot(iso - C) < 0.0) {
        n = -n;
        v = n.cross(u);
    }
    if (n.norm() < 1e-12) {
        err = "光束方向退化（零向量）";
        return false;
    }
    n.normalize();
    D = C + f * pix * n;
    return true;
}

double orbitSpanDeg(const Group& g) {
    if (g.frames.size() < 2) return 0.0;
    const Eigen::Vector3d u = g.axis.normalized();
    const Eigen::Vector3d helper = (std::fabs(u.x()) < 0.9)
                                       ? Eigen::Vector3d(1.0, 0.0, 0.0)
                                       : Eigen::Vector3d(0.0, 1.0, 0.0);
    const Eigen::Vector3d e1 = (helper - helper.dot(u) * u).normalized();
    const Eigen::Vector3d e2 = u.cross(e1).normalized();

    double prev_angle = 0.0;
    double unwrapped = 0.0;
    double mn = 1e300, mx = -1e300;
    for (size_t i = 0; i < g.frames.size(); ++i) {
        const Eigen::Vector3d v = g.frames[i].C - g.iso;
        const double a = std::atan2(v.dot(e2), v.dot(e1));
        if (i == 0) {
            unwrapped = a;
        } else {
            double d = a - prev_angle;
            while (d > kPi) d -= 2.0 * kPi;
            while (d < -kPi) d += 2.0 * kPi;
            unwrapped += d;
        }
        prev_angle = a;
        mn = std::min(mn, unwrapped);
        mx = std::max(mx, unwrapped);
    }
    return (mx - mn) * kRad2Deg;
}

bool loadRobotCsv(const std::string& path,
                  std::vector<Eigen::Matrix<double, 1, 6>>& rows,
                  std::string& err, std::string& err_en) {
    std::ifstream ifs(path, std::ios::binary);
    if (!ifs) {
        err = "无法打开文件：" + path;
        err_en = "cannot open file: " + path;
        return false;
    }
    std::string line;
    bool first_data_line = true;
    size_t line_no = 0;
    while (std::getline(ifs, line)) {
        ++line_no;
        if (!line.empty() && line.back() == '\r') line.pop_back();
        // 去掉 UTF-8 BOM
        if (line_no == 1 && line.size() >= 3 &&
            static_cast<unsigned char>(line[0]) == 0xEF &&
            static_cast<unsigned char>(line[1]) == 0xBB &&
            static_cast<unsigned char>(line[2]) == 0xBF) {
            line = line.substr(3);
        }
        if (line.empty()) continue;

        std::vector<std::string> cols;
        std::stringstream ss(line);
        std::string cell;
        while (std::getline(ss, cell, ',')) cols.push_back(cell);
        if (cols.size() < 6) {
            err = path + " 第 " + std::to_string(line_no) + " 行列数不足 6";
            err_en = path + " line " + std::to_string(line_no) + " has fewer than 6 columns";
            return false;
        }

        // 首行可能是表头
        char* end = nullptr;
        double x = std::strtod(cols[0].c_str(), &end);
        if (first_data_line && (end == cols[0].c_str())) {
            first_data_line = false;
            continue;
        }
        first_data_line = false;

        Eigen::Matrix<double, 1, 6> r;
        r(0) = x;
        for (int j = 1; j < 6; ++j) {
            char* e2 = nullptr;
            double v = std::strtod(cols[j].c_str(), &e2);
            if (e2 == cols[j].c_str()) {
                err = path + " 第 " + std::to_string(line_no) + " 列 " +
                      std::to_string(j + 1) + " 不是合法数字";
                err_en = path + " line " + std::to_string(line_no) + " column " +
                         std::to_string(j + 1) + " is not a valid number";
                return false;
            }
            r(j) = v;
        }
        for (int j = 0; j < 6; ++j) {
            if (!std::isfinite(r(j))) {
                err = path + " 第 " + std::to_string(line_no) + " 行存在非有限数值";
                err_en = path + " line " + std::to_string(line_no) + " contains non-finite values";
                return false;
            }
        }
        rows.push_back(r);
    }
    if (rows.empty()) {
        err = path + " 中没有有效数据行";
        err_en = path + " contains no valid data rows";
        return false;
    }
    return true;
}

bool loadGroup(const std::string& dir, const std::string& name, Group& g,
               std::string& err, std::string& err_en) {
    g.name = name;
    const std::filesystem::path base(dir);
    const std::string ctx = name + "/geometry.json";

    // ---- geometry.json ----
    std::string text;
    if (!readText((base / "geometry.json").string(), text, err, err_en)) return false;
    JValue root;
    try {
        root = JParser(text).parse();
    } catch (const std::exception& e) {
        err = ctx + " 解析失败：" + e.what();
        err_en = ctx + " is not valid JSON (see log for details)";
        return false;
    }
    if (root.type != JValue::OBJECT) {
        err = ctx + " 根节点不是对象";
        err_en = ctx + " root node is not an object";
        return false;
    }

    const JValue* K = root.find("K");
    if (!K || K->type != JValue::OBJECT) {
        err = ctx + " 缺少内参对象 \"K\"";
        err_en = ctx + " is missing camera intrinsics object \"K\"";
        return false;
    }
    if (!jsonNumber(*K, "f", g.f, err, ctx) ||
        !jsonNumber(*K, "u0", g.u0, err, ctx) ||
        !jsonNumber(*K, "v0", g.v0, err, ctx)) {
        err_en = ctx + " has invalid intrinsics (f/u0/v0)";
        return false;
    }
    if (!jsonNumber(root, "pixel_mm", g.pix, err, ctx)) {
        err_en = ctx + " has invalid pixel_mm";
        return false;
    }
    if (g.f <= 0.0 || g.pix <= 0.0) {
        err = ctx + " 中 f 或 pixel_mm 非正，数据异常";
        err_en = ctx + " has non-positive f or pixel_mm";
        return false;
    }
    // 可选字段：SID / SAD
    if (const JValue* sid = root.find("sid_derived_mm"); sid && sid->type == JValue::NUMBER)
        g.sid = sid->number;

    const JValue* diag = root.find("diagnostics");
    if (!diag || diag->type != JValue::OBJECT) {
        err = ctx + " 缺少 diagnostics 对象";
        err_en = ctx + " is missing diagnostics object";
        return false;
    }
    const JValue* gantry = diag->find("gantry");
    if (!gantry || gantry->type != JValue::OBJECT) {
        err = ctx + " 缺少 diagnostics.gantry（旋转轴/等中心）";
        err_en = ctx + " is missing diagnostics.gantry (axis/isocenter)";
        return false;
    }
    if (!jsonVec3(*gantry, "isocenter", g.iso, err, ctx)) {
        err_en = ctx + " has invalid diagnostics.gantry.isocenter";
        return false;
    }
    if (!jsonVec3(*gantry, "axis", g.axis, err, ctx)) {
        err_en = ctx + " has invalid diagnostics.gantry.axis";
        return false;
    }
    if (g.axis.norm() < 1e-9) {
        err = ctx + " 中旋转轴为零向量";
        err_en = ctx + " has a zero gantry axis";
        return false;
    }
    g.axis.normalize();
    if (const JValue* sad = gantry->find("sad_mm"); sad && sad->type == JValue::NUMBER)
        g.sad = sad->number;
    if (const JValue* acc = diag->find("acceptance"); acc && acc->type == JValue::OBJECT) {
        if (const JValue* ok = acc->find("ok"); ok && ok->type == JValue::BOOLEAN)
            g.accept_ok = ok->boolean;
    }

    const JValue* frames_json = root.find("frames");
    if (!frames_json || frames_json->type != JValue::ARRAY || frames_json->array.empty()) {
        err = ctx + " 缺少非空 frames 数组";
        err_en = ctx + " is missing a non-empty frames array";
        return false;
    }

    // ---- robotPos.csv ----
    std::vector<Eigen::Matrix<double, 1, 6>> rows;
    if (!loadRobotCsv((base / "robotPos.csv").string(), rows, err, err_en)) return false;

    if (rows.size() != frames_json->array.size()) {
        err = name + " 的 robotPos.csv 行数 (" + std::to_string(rows.size()) +
              ") 与 geometry.json 帧数 (" + std::to_string(frames_json->array.size()) +
              ") 不一致";
        err_en = name + ": robotPos.csv has " + std::to_string(rows.size()) +
                 " rows but geometry.json has " + std::to_string(frames_json->array.size()) +
                 " frames";
        return false;
    }

    g.frames.reserve(rows.size());
    for (size_t i = 0; i < rows.size(); ++i) {
        const JValue& fr = frames_json->array[i];
        if (fr.type != JValue::OBJECT) {
            err = ctx + " frames[" + std::to_string(i) + "] 不是对象";
            err_en = ctx + " frames[" + std::to_string(i) + "] is not an object";
            return false;
        }
        const JValue* Pj = fr.find("P");
        if (!Pj || Pj->type != JValue::ARRAY || Pj->array.size() != 3) {
            err = ctx + " frames[" + std::to_string(i) + "].P 不是 3x4 矩阵";
            err_en = ctx + " frames[" + std::to_string(i) + "].P is not a 3x4 matrix";
            return false;
        }
        Eigen::Matrix<double, 3, 4> P;
        for (int r = 0; r < 3; ++r) {
            const JValue& row = Pj->array[r];
            if (row.type != JValue::ARRAY || row.array.size() != 4) {
                err = ctx + " frames[" + std::to_string(i) + "].P 行维度不是 4";
                err_en = ctx + " frames[" + std::to_string(i) + "].P row dimension is not 4";
                return false;
            }
            for (int c = 0; c < 4; ++c) {
                if (row.array[c].type != JValue::NUMBER) {
                    err = ctx + " frames[" + std::to_string(i) + "].P 含非数值";
                    err_en = ctx + " frames[" + std::to_string(i) + "].P contains non-numeric values";
                    return false;
                }
                P(r, c) = row.array[c].number;
            }
        }
        if (!P.allFinite()) {
            err = ctx + " frames[" + std::to_string(i) + "].P 含非有限数值";
            err_en = ctx + " frames[" + std::to_string(i) + "].P contains non-finite values";
            return false;
        }

        Frame f;
        const auto& r = rows[i];
        f.G.block<3, 3>(0, 0) = eulerZYX(r(3), r(4), r(5));
        f.G.block<3, 1>(0, 3) << r(0), r(1), r(2);

        std::string beam_err;
        if (!beamFromP(P, g.iso, g.f, g.u0, g.v0, g.pix, f.C, f.D, f.n, f.u, f.v, beam_err)) {
            err = name + " 第 " + std::to_string(i) + " 帧：" + beam_err;
            err_en = name + " frame " + std::to_string(i) + ": failed to reconstruct beam geometry from P";
            return false;
        }
        g.frames.push_back(f);
    }

    g.orbit_span = orbitSpanDeg(g);
    return true;
}

// ============================================================================
// 求解器（Levenberg-Marquardt + 数值雅可比）
// ============================================================================
struct FlatFrame {
    const Group* group = nullptr;
    size_t index = 0;
};

template <typename F>
bool lmSolve(F& fun, Eigen::VectorXd& x, const Eigen::VectorXd& eps,
             int max_iter, double& cost_out) {
    Eigen::VectorXd r = fun(x);
    if (!r.allFinite()) return false;
    double cost = r.squaredNorm();
    const int n = static_cast<int>(x.size());
    double lambda = 1e-3;

    for (int it = 0; it < max_iter; ++it) {
        Eigen::MatrixXd J(r.size(), n);
        Eigen::VectorXd xp = x;
        for (int j = 0; j < n; ++j) {
            const double h = eps[j] * (1.0 + std::fabs(x[j]));
            xp[j] += h;
            Eigen::VectorXd rp = fun(xp);
            xp[j] = x[j];
            if (!rp.allFinite()) return false;
            J.col(j) = (rp - r) / h;
        }

        Eigen::MatrixXd H = J.transpose() * J;
        Eigen::VectorXd g = J.transpose() * r;

        bool improved = false;
        Eigen::VectorXd delta;
        for (int k = 0; k < 10; ++k) {
            Eigen::MatrixXd A = H;
            for (int d = 0; d < n; ++d)
                A(d, d) += lambda * std::max(H(d, d), 1e-9) + 1e-12;
            delta = -A.ldlt().solve(g);
            if (!delta.allFinite()) {
                lambda *= 10.0;
                continue;
            }
            Eigen::VectorXd xn = x + delta;
            Eigen::VectorXd rn = fun(xn);
            if (!rn.allFinite()) {
                lambda *= 10.0;
                continue;
            }
            const double cn = rn.squaredNorm();
            if (cn < cost) {
                const double rel = (cost - cn) / std::max(cost, 1e-300);
                x = xn;
                r = rn;
                cost = cn;
                lambda = std::max(lambda * 0.3, 1e-12);
                improved = true;
                if (rel < 1e-14 || delta.norm() < 1e-11 * (1.0 + x.norm())) {
                    cost_out = cost;
                    return true;
                }
                break;
            }
            lambda *= 10.0;
        }
        if (!improved) break;
    }
    cost_out = cost;
    return true;
}

Eigen::VectorXd makeEps(int npar) {
    Eigen::VectorXd eps(npar);
    for (int i = 0; i < npar; ++i) {
        if (i >= 3 && i <= 8) eps[i] = 1e-5;   // 平移 / 探测器中心（mm 量级）
        else eps[i] = 1e-7;                    // 旋转向量 / 单位方向
    }
    return eps;
}

bool solveFailureCheck(const Eigen::VectorXd& x, const char* what, std::string& err) {
    if (!x.allFinite()) {
        err = std::string(what) + "数值异常（出现 NaN/Inf），请检查输入数据";
        return false;
    }
    return true;
}

/**
 * @brief 点位残差中位数（在全部帧上评估）
 */
double pointResidualMedian(const std::vector<FlatFrame>& all, const Eigen::Matrix4d& Z,
                           const Eigen::Vector3d& xd) {
    std::vector<double> dist;
    dist.reserve(all.size());
    const Eigen::Matrix3d Rz = Z.block<3, 3>(0, 0);
    const Eigen::Vector3d tz = Z.block<3, 1>(0, 3);
    for (const auto& ff : all) {
        const Frame& f = ff.group->frames[ff.index];
        dist.push_back((Rz * f.D + tz -
                        (f.G.block<3, 3>(0, 0) * xd + f.G.block<3, 1>(0, 3))).norm());
    }
    return median(dist);
}

XyzAbc toXyzAbc(const Eigen::Matrix4d& T) {
    XyzAbc o;
    o.x = T(0, 3);
    o.y = T(1, 3);
    o.z = T(2, 3);
    const Eigen::Matrix3d R = T.block<3, 3>(0, 0);
    o.A = std::atan2(R(1, 0), R(0, 0)) * kRad2Deg;
    o.B = std::asin(clampd(-R(2, 0), -1.0, 1.0)) * kRad2Deg;
    o.C = std::atan2(R(2, 1), R(2, 2)) * kRad2Deg;
    return o;
}

std::string fmt(double v) {
    std::ostringstream ss;
    ss << std::setprecision(9) << v;
    return ss.str();
}

} // namespace

// ============================================================================
// 主处理流程
// ============================================================================
Code Process(const std::string& data_dir, const InputParams& params, Output& output) {
    const auto t0 = std::chrono::steady_clock::now();
    auto elapsed = [&t0]() {
        return std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    };
    auto L = [&output](const std::string& s) { output.log += s + "\n"; };
    auto fail = [&](Code code, const std::string& msg, const std::string& msg_en,
                    const std::string& hint, const std::string& hint_en) -> Code {
        output.status = "failed";
        output.message = msg;
        output.message_en = msg_en;
        L("【错误】" + msg);
        if (!hint.empty()) {
            output.hints.push_back(hint);
            L("【建议】" + hint);
        }
        if (!hint_en.empty()) output.hints_en.push_back(hint_en);
        output.process_time_sec = elapsed();
        L("处理耗时：" + fmt(output.process_time_sec) + " 秒");
        return code;
    };

    output.status = "failed";
    L("==== C 臂手眼标定（C++ 版）====");
    L("数据目录：" + data_dir);

    // ---- 输入参数合法性 ----
    if (data_dir.empty()) {
        return fail(Code::InvalidInput, "数据目录为空。", "Data directory is empty.",
                    "请传入 build/out 目录的绝对路径。",
                    "Pass the absolute path of the build/out directory.");
    }
    std::error_code ec;
    if (!std::filesystem::exists(data_dir, ec) || !std::filesystem::is_directory(data_dir, ec)) {
        return fail(Code::InvalidInput, "数据目录不存在或不是目录：" + data_dir,
                    "Data directory does not exist or is not a directory: " + data_dir,
                    "请确认路径正确，且已把 build/out 挂载/拷贝到容器内。",
                    "Check the path and make sure build/out is mounted/copied into the container.");
    }
    if (params.sample_step <= 0) {
        return fail(Code::InvalidInput, "参数 sample_step 必须大于 0。",
                    "Parameter sample_step must be greater than 0.",
                    "使用 --sample-step 1 表示逐帧参与求解。",
                    "Use --sample-step 1 to use every frame.");
    }
    if (params.normal_weight < 0.0) {
        return fail(Code::InvalidInput, "参数 normal_weight 不能为负。",
                    "Parameter normal_weight must not be negative.",
                    "方向残差权重建议保持默认 600。",
                    "Keep the default normal weight 600 unless you have a reason to change it.");
    }
    if (params.random_starts < 0) {
        return fail(Code::InvalidInput, "参数 random_starts 不能为负。",
                    "Parameter random_starts must not be negative.",
                    "多起点个数建议保持默认 12。",
                    "Keep the default random starts 12 unless you have a reason to change it.");
    }
    if (params.zero_roll_tol_deg < 0.0 || params.zero_roll_tol_deg >= 90.0) {
        return fail(Code::InvalidInput, "参数 zero_roll_tol_deg 必须在 [0, 90) 度之间。",
                    "Parameter zero_roll_tol_deg must be in [0, 90) degrees.",
                    "默认 5°；只有随动 0° 参考数据缺失时才需要调整。",
                    "Default is 5 deg; adjust only if zero-roll reference data is missing.");
    }

    // ---- 枚举数据组 ----
    std::vector<std::string> names;
    try {
        for (const auto& entry : std::filesystem::directory_iterator(data_dir)) {
            if (!entry.is_directory()) continue;
            names.push_back(entry.path().filename().string());
        }
    } catch (const std::exception& e) {
        return fail(Code::DataError, std::string("遍历数据目录失败：") + e.what(),
                    std::string("Failed to iterate data directory: ") + e.what(),
                    "请检查目录读取权限。", "Check directory read permissions.");
    }
    std::sort(names.begin(), names.end());

    std::vector<Group> groups;
    for (const std::string& name : names) {
        const std::filesystem::path d = std::filesystem::path(data_dir) / name;
        const bool has_geo = std::filesystem::is_regular_file(d / "geometry.json", ec);
        const bool has_pos = std::filesystem::is_regular_file(d / "robotPos.csv", ec);
        if (!has_geo && !has_pos) continue;   // 非数据组（如 frames 目录）
        if (!has_geo || !has_pos) {
            const std::string warn = "组 " + name + " 缺少 " + (has_geo ? "robotPos.csv" : "geometry.json") +
                                     "，已跳过。";
            const std::string warn_en = "Group " + name + " is missing " +
                                        (has_geo ? "robotPos.csv" : "geometry.json") + "; skipped.";
            output.warnings.push_back(warn);
            output.warnings_en.push_back(warn_en);
            L("【警告】" + warn);
            continue;
        }
        Group g;
        std::string err, err_en;
        if (!loadGroup(d.string(), name, g, err, err_en)) {
            return fail(Code::DataError, "加载组 " + name + " 失败：" + err,
                        "Failed to load group " + name + ": " + err_en,
                        "请检查该组的 geometry.json / robotPos.csv 是否完整，且逐帧一一对应。",
                        "Check that geometry.json and robotPos.csv exist, are complete, and correspond frame by frame.");
        }
        L("读取组 " + name + "：帧数=" + std::to_string(g.frames.size()) +
          "，f=" + fmt(g.f) + " px，SID=" + fmt(g.sid) + " mm，SAD=" + fmt(g.sad) +
          " mm，轨道跨度=" + fmt(g.orbit_span) + "°");
        if (!g.accept_ok) {
            const std::string warn = "组 " + name + " 的 C 臂几何验收未通过（accept_ok=false），手眼结果可能不可靠。";
            const std::string warn_en = "Group " + name +
                                        " failed the C-arm geometry acceptance (accept_ok=false); "
                                        "the hand-eye result may be unreliable.";
            output.warnings.push_back(warn);
            output.warnings_en.push_back(warn_en);
            L("【警告】" + warn);
        }
        groups.push_back(std::move(g));
    }

    if (groups.empty()) {
        return fail(Code::DataError, "未找到有效数据组。",
                    "No valid data group found.",
                    "确认数据目录是 build/out，且每组子目录同时包含 geometry.json 与 robotPos.csv。",
                    "Make sure the data directory is build/out and every group folder contains both "
                    "geometry.json and robotPos.csv.");
    }

    // 先填充基础分组信息，保证失败时结果 JSON 也能给出各组帧数等线索
    output.groups.clear();
    for (const auto& g : groups) {
        GroupInfo gi;
        gi.name = g.name;
        gi.frames = static_cast<int>(g.frames.size());
        gi.f_px = g.f;
        gi.pixel_mm = g.pix;
        gi.sid_mm = g.sid;
        gi.sad_mm = g.sad;
        gi.axis = g.axis;
        gi.isocenter = g.iso;
        gi.orbit_span_deg = g.orbit_span;
        gi.source_accept_ok = g.accept_ok;
        output.groups.push_back(gi);
    }

    // ---- 数据量检查 ----
    size_t total_frames = 0;
    for (const auto& g : groups) total_frames += g.frames.size();
    L("有效数据组：" + std::to_string(groups.size()) + " 组，共 " + std::to_string(total_frames) + " 帧");

    if (static_cast<int>(total_frames) < params.min_total_frames) {
        return fail(Code::InsufficientData,
                    "有效帧数不足：共 " + std::to_string(total_frames) + " 帧，要求至少 " +
                        std::to_string(params.min_total_frames) + " 帧。",
                    "Insufficient frames: " + std::to_string(total_frames) + " total, at least " +
                        std::to_string(params.min_total_frames) + " required.",
                    "请增加扫描帧数，或确认 build/out 下各组数据完整（detections/pairs 未缺失）。",
                    "Acquire more frames, or check that every group under build/out is complete.");
    }
    for (const auto& g : groups) {
        if (static_cast<int>(g.frames.size()) < params.min_group_frames) {
            return fail(Code::InsufficientData,
                        "组 " + g.name + " 帧数不足：" + std::to_string(g.frames.size()) +
                            " < " + std::to_string(params.min_group_frames) + "。",
                        "Group " + g.name + " has too few frames: " +
                            std::to_string(g.frames.size()) + " < " +
                            std::to_string(params.min_group_frames) + ".",
                        "该组扫描过短，请重新采集更多帧（建议 ≥100 帧）。",
                        "This scan is too short; acquire more frames (>=100 recommended).");
        }
    }

    // ---- 姿态分散度检查 ----
    if (groups.size() < 2) {
        return fail(Code::PoseDiversity,
                    "只有 1 组数据，手眼标定沿旋转轴方向不可观。",
                    "Only one group is available; hand-eye translation along the rotation axis is unobservable.",
                    "至少需要两组绕不同方向旋转轴摆动的数据（例如头侧位 + 头足成角），请补采。",
                    "Acquire at least two groups swinging about different rotation axes "
                    "(e.g., head lateral + cranio-caudal).");
    }

    std::string short_orbits, short_orbits_en;
    for (const auto& g : groups) {
        if (g.orbit_span < params.min_orbit_span_deg) {
            if (!short_orbits.empty()) short_orbits += "；";
            short_orbits += "组 " + g.name + " 仅 " + fmt(g.orbit_span) + "°";
            if (!short_orbits_en.empty()) short_orbits_en += "; ";
            short_orbits_en += "group " + g.name + " only " + fmt(g.orbit_span) + " deg";
        }
    }
    if (!short_orbits.empty()) {
        return fail(Code::PoseDiversity,
                    "C 臂轨道角度跨度不足（要求 ≥ " + fmt(params.min_orbit_span_deg) + "°）：" +
                        short_orbits + "。",
                    "C-arm orbit span too small (required >= " + fmt(params.min_orbit_span_deg) +
                        " deg): " + short_orbits_en + ".",
                    "请让 C 臂在轨道上摆动更大角度（建议覆盖 ±90° 或更宽），小角度扫描会导致几何不可观。",
                    "Swing the C-arm over a larger orbit angle (e.g., +/-90 deg or more); "
                    "small-angle scans are geometrically ill-conditioned.");
    }

    double axis_spread = 0.0;
    for (size_t i = 0; i < groups.size(); ++i) {
        for (size_t j = i + 1; j < groups.size(); ++j) {
            const double c = clampd(std::fabs(groups[i].axis.dot(groups[j].axis)), 0.0, 1.0);
            axis_spread = std::max(axis_spread, std::acos(c) * kRad2Deg);
        }
    }
    L("各组旋转轴最大夹角：" + fmt(axis_spread) + "°");
    if (axis_spread < params.min_axis_spread_deg) {
        return fail(Code::PoseDiversity,
                    "各组旋转轴过于接近（最大夹角 " + fmt(axis_spread) + "° < " +
                        fmt(params.min_axis_spread_deg) + "°）。",
                    "Group rotation axes are too close (max angle " + fmt(axis_spread) +
                        " deg < " + fmt(params.min_axis_spread_deg) + " deg).",
                    "请补采一组绕不同方向轴摆动的数据（例如在头足成角方向摆动），使两轴夹角足够大。",
                    "Acquire an additional group swinging about a different axis "
                    "(e.g., cranio-caudal direction) so the axes are sufficiently separated.");
    }

    const Eigen::Matrix3d R0 = groups[0].frames[0].G.block<3, 3>(0, 0);
    double robot_rot_spread = 0.0;
    for (const auto& g : groups) {
        for (const auto& f : g.frames) {
            const Eigen::Matrix3d Rrel = R0.transpose() * f.G.block<3, 3>(0, 0);
            const double c = clampd((Rrel.trace() - 1.0) * 0.5, -1.0, 1.0);
            robot_rot_spread = std::max(robot_rot_spread, std::acos(c) * kRad2Deg);
        }
    }
    L("机器人法兰姿态最大变化：" + fmt(robot_rot_spread) + "°");
    if (robot_rot_spread < params.min_robot_rotation_deg) {
        return fail(Code::PoseDiversity,
                    "机器人法兰姿态变化不足（最大 " + fmt(robot_rot_spread) + "° < " +
                        fmt(params.min_robot_rotation_deg) + "°）。",
                    "Robot flange orientation change is too small (max " + fmt(robot_rot_spread) +
                        " deg < " + fmt(params.min_robot_rotation_deg) + " deg).",
                    "请让机器人在不同姿态下带动 C 臂扫描，避免单一姿态采集。",
                    "Move the robot through different orientations while scanning instead of "
                    "acquiring from a single pose.");
    }

    // ---- 构造扁平帧索引 ----
    std::vector<FlatFrame> all;
    for (const auto& g : groups)
        for (size_t k = 0; k < g.frames.size(); ++k)
            all.push_back(FlatFrame{&g, k});

    std::vector<size_t> idx;
    for (size_t i = 0; i < all.size(); i += static_cast<size_t>(params.sample_step))
        idx.push_back(i);
    L("求解采样帧数：" + std::to_string(idx.size()) + "（sample_step=" +
      std::to_string(params.sample_step) + "）");

    const double W = params.normal_weight;

    // 残差函数工厂
    auto makeResidual = [&](const std::vector<FlatFrame>& fl, const std::vector<size_t>& ids,
                            bool with_normal) {
        return [&fl, &ids, with_normal, W](const Eigen::VectorXd& p) -> Eigen::VectorXd {
            const Eigen::Matrix3d Rz = expmap(p.head<3>());
            const Eigen::Vector3d tz = p.segment<3>(3);
            const Eigen::Vector3d xd = p.segment<3>(6);
            Eigen::Vector3d nf = Eigen::Vector3d::UnitZ();
            if (with_normal) {
                nf = p.segment<3>(9);
                if (nf.norm() < 1e-12) nf = Eigen::Vector3d::UnitZ();
                nf.normalize();
            }
            const int rows = with_normal ? 6 : 3;
            Eigen::VectorXd r(static_cast<int>(ids.size()) * rows);
            int m = 0;
            for (size_t t : ids) {
                const Frame& f = fl[t].group->frames[fl[t].index];
                const Eigen::Matrix3d Rg = f.G.block<3, 3>(0, 0);
                const Eigen::Vector3d tg = f.G.block<3, 1>(0, 3);
                r.segment<3>(m) = Rz * f.D + tz - (Rg * xd + tg);
                m += 3;
                if (with_normal) {
                    r.segment<3>(m) = W * (Rz * f.n - Rg * nf);
                    m += 3;
                }
            }
            return r;
        };
    };

    // ---- 步骤 1：单组点位求解（诊断 + 初值）----
    L("---- 单组点位求解 ----");
    std::vector<Eigen::VectorXd> starts;
    double cost_dummy = 0.0;
    for (const auto& g : groups) {
        std::vector<FlatFrame> gfl;
        for (size_t k = 0; k < g.frames.size(); ++k) gfl.push_back(FlatFrame{&g, k});
        std::vector<size_t> gidx;
        for (size_t k = 0; k < g.frames.size(); k += static_cast<size_t>(params.sample_step))
            gidx.push_back(k);

        Eigen::Vector3d xd0 = Eigen::Vector3d::Zero();
        int cnt = 0;
        for (size_t k = 0; k < g.frames.size(); k += 40) {
            xd0 += g.frames[k].G.block<3, 3>(0, 0).transpose() * g.frames[k].D;
            ++cnt;
        }
        if (cnt > 0) xd0 /= static_cast<double>(cnt);

        auto fun = makeResidual(gfl, gidx, false);
        Eigen::VectorXd x(9);
        x.head<3>().setZero();
        x.segment<3>(3).setZero();
        x.segment<3>(6) = xd0;
        const Eigen::VectorXd eps = makeEps(9);
        if (!lmSolve(fun, x, eps, params.lm_max_iter, cost_dummy)) {
            return fail(Code::ProcessError, "组 " + g.name + " 点位求解出现数值异常。",
                        "Numerical failure during point solve for group " + g.name + ".",
                        "请检查该组 robotPos.csv 与 geometry.json 是否存在异常帧。",
                        "Check that group's robotPos.csv and geometry.json for abnormal frames.");
        }
        std::string serr;
        if (!solveFailureCheck(x, "单组求解", serr)) {
            return fail(Code::ProcessError, "组 " + g.name + "：" + serr,
                        "Group " + g.name + ": solver returned NaN/Inf.",
                        "请检查输入数据是否存在极端离群帧。",
                        "Check the input data for extreme outlier frames.");
        }
        starts.push_back(x);

        const Eigen::Matrix4d Z = vecT(x.head<3>(), x.segment<3>(3));
        const Eigen::Vector3d xd = x.segment<3>(6);
        std::vector<double> dist;
        for (const auto& f : g.frames)
            dist.push_back((Z.block<3, 3>(0, 0) * f.D + Z.block<3, 1>(0, 3) -
                            (f.G.block<3, 3>(0, 0) * xd + f.G.block<3, 1>(0, 3))).norm());
        L("组 " + g.name + "：点位残差中位 " + fmt(median(dist)) + " mm，xd=(" +
          fmt(xd(0)) + ", " + fmt(xd(1)) + ", " + fmt(xd(2)) + ")");
    }

    // ---- 步骤 2：全局点位求解（多起点）----
    L("---- 全局点位求解（多起点）----");
    std::mt19937 rng(params.seed);
    std::normal_distribution<double> nd(0.0, 1.0);
    std::uniform_real_distribution<double> ud(0.0, 2.0 * kPi);
    for (int s = 0; s < params.random_starts; ++s) {
        Eigen::Vector3d axis(nd(rng), nd(rng), nd(rng));
        if (axis.norm() < 1e-6) axis = Eigen::Vector3d::UnitX();
        axis.normalize();
        Eigen::VectorXd p(9);
        p.head<3>() = axis * ud(rng);
        p.segment<3>(3) = Eigen::Vector3d(nd(rng) * 1500.0, nd(rng) * 1500.0, nd(rng) * 1500.0);
        p.segment<3>(6) = Eigen::Vector3d(nd(rng) * 1000.0, nd(rng) * 1000.0, nd(rng) * 1000.0);
        starts.push_back(p);
    }

    auto globalPointFun = makeResidual(all, idx, false);
    const Eigen::VectorXd eps9 = makeEps(9);
    Eigen::VectorXd best_x;
    double best_med = 1e300;
    for (size_t s = 0; s < starts.size(); ++s) {
        Eigen::VectorXd x = starts[s];
        if (!lmSolve(globalPointFun, x, eps9, params.lm_max_iter, cost_dummy)) continue;
        if (!x.allFinite()) continue;
        const Eigen::Matrix4d Z = vecT(x.head<3>(), x.segment<3>(3));
        const double med = pointResidualMedian(all, Z, x.segment<3>(6));
        if (med < best_med) {
            best_med = med;
            best_x = x;
        }
    }
    if (best_med >= 1e299) {
        return fail(Code::ProcessError, "全局点位求解全部失败。",
                    "All global point-solve starts failed.",
                    "请检查数据质量；可尝试增大 --sample-step 或检查 robotPos.csv 是否与影像对应。",
                    "Check data quality; try a larger --sample-step, or verify that robotPos.csv "
                    "corresponds to the images frame by frame.");
    }
    L("全局点位最优：点位残差中位 " + fmt(best_med) + " mm");

    // ---- 步骤 3：点位 + 方向联合求解 ----
    L("---- 点位 + 方向联合求解 ----");
    auto fullFun = makeResidual(all, idx, true);
    Eigen::VectorXd p(12);
    p.head<9>() = best_x;
    p.segment<3>(9) = Eigen::Vector3d(0.0, 0.0, 1.0);
    const Eigen::VectorXd eps12 = makeEps(12);
    if (!lmSolve(fullFun, p, eps12, params.lm_max_iter, cost_dummy)) {
        return fail(Code::ProcessError, "联合求解出现数值异常。",
                    "Numerical failure during the joint point+normal solve.",
                    "请检查输入数据是否含 NaN/Inf，或减小 normal_weight 后重试。",
                    "Check the input data for NaN/Inf, or retry with a smaller normal_weight.");
    }
    std::string serr;
    if (!solveFailureCheck(p, "联合求解", serr)) {
        return fail(Code::ProcessError, serr, "Joint solve returned NaN/Inf.",
                    "请检查输入数据是否存在极端离群帧。",
                    "Check the input data for extreme outlier frames.");
    }

    // ---- 结果评估 ----
    const Eigen::Matrix4d Z = vecT(p.head<3>(), p.segment<3>(3));
    const Eigen::Vector3d xd = p.segment<3>(6);
    Eigen::Vector3d nf = p.segment<3>(9);
    if (nf.norm() < 1e-12) {
        return fail(Code::ProcessError, "联合求解得到退化光束方向。",
                    "Joint solve produced a degenerate beam direction.",
                    "请增加不同姿态的数据后重试。",
                    "Acquire more data with different poses and retry.");
    }
    nf.normalize();

    std::vector<double> dt_all, dn_all;
    for (auto& g : groups) {
        std::vector<double> dtg, dng;
        for (const auto& f : g.frames) {
            const Eigen::Matrix3d Rg = f.G.block<3, 3>(0, 0);
            const Eigen::Vector3d tg = f.G.block<3, 1>(0, 3);
            dtg.push_back((Z.block<3, 3>(0, 0) * f.D + Z.block<3, 1>(0, 3) - (Rg * xd + tg)).norm());
            const double c = clampd((Z.block<3, 3>(0, 0) * f.n).dot(Rg * nf), -1.0, 1.0);
            dng.push_back(std::acos(c) * kRad2Deg);
        }
        dt_all.insert(dt_all.end(), dtg.begin(), dtg.end());
        dn_all.insert(dn_all.end(), dng.begin(), dng.end());
        L("组 " + g.name + "：点位中位 " + fmt(median(dtg)) + " mm，方向中位 " +
          fmt(median(dng)) + "°");
    }

    output.resid_point_med = median(dt_all);
    output.resid_point_p95 = percentile(dt_all, 95.0);
    output.resid_normal_med = median(dn_all);
    output.resid_normal_p95 = percentile(dn_all, 95.0);
    L("残差汇总：点位中位 " + fmt(output.resid_point_med) + " mm / p95 " +
      fmt(output.resid_point_p95) + " mm；方向中位 " + fmt(output.resid_normal_med) +
      "° / p95 " + fmt(output.resid_normal_p95) + "°");

    if (output.resid_point_med > params.max_median_point_residual_mm) {
        return fail(Code::ResultOutOfRange,
                    "点位残差过大：中位 " + fmt(output.resid_point_med) + " mm > " +
                        fmt(params.max_median_point_residual_mm) + " mm。",
                    "Point residual too large: median " + fmt(output.resid_point_med) + " mm > " +
                        fmt(params.max_median_point_residual_mm) + " mm.",
                    "请检查 robotPos.csv 的 TCP 是否准确、机器人绝对精度是否足够；"
                    "若已知数据质量，可放宽 --max-median-point-mm。",
                    "Check that robotPos.csv TCP values are accurate and the robot absolute accuracy "
                    "is sufficient; relax --max-median-point-mm if the data quality is known.");
    }
    if (output.resid_normal_med > params.max_median_normal_residual_deg) {
        return fail(Code::ResultOutOfRange,
                    "方向残差过大：中位 " + fmt(output.resid_normal_med) + "° > " +
                        fmt(params.max_median_normal_residual_deg) + "°。",
                    "Direction residual too large: median " + fmt(output.resid_normal_med) +
                        " deg > " + fmt(params.max_median_normal_residual_deg) + " deg.",
                    "请检查 geometry.json 的 C 臂几何标定是否验收通过，或放宽 --max-median-normal-deg。",
                    "Check whether the C-arm geometry acceptance in geometry.json passed, or "
                    "relax --max-median-normal-deg.");
    }

    // ---- 构造工具坐标系 X ----
    // 工具 +X/+Y 由实际平板边缘 u/v 决定；法兰只用于选择 0/90/180/270 象限。
    // 取“平板边缘最贴近法兰轴”的帧作为随动 0° 参考，平均其 u 方向作为工具 +X；
    // 再用法兰 -Y 约束象限，保证 +X 靠近法兰 -Y。
    const Eigen::Vector3d y_ref = -Eigen::Vector3d::UnitY();
    std::vector<double> cand_delta;
    std::vector<Eigen::Vector3d> cand_vec;
    for (const auto& g : groups) {
        for (const auto& f : g.frames) {
            const Eigen::Matrix3d Rg = f.G.block<3, 3>(0, 0);
            const Eigen::Vector3d ub = Rg.transpose() * (Z.block<3, 3>(0, 0) * f.u);
            const Eigen::Vector3d vb = Rg.transpose() * (Z.block<3, 3>(0, 0) * f.v);
            const Eigen::Vector3d cand[4] = {ub, -ub, vb, -vb};
            double best_d = 1e300;
            Eigen::Vector3d best_w = Eigen::Vector3d::Zero();
            for (int ci = 0; ci < 4; ++ci) {
                Eigen::Vector3d wp = cand[ci] - cand[ci].dot(nf) * nf;
                const double nw = wp.norm();
                if (nw < 1e-9) continue;
                wp /= nw;
                const double d = std::acos(clampd(wp.dot(y_ref), -1.0, 1.0)) * kRad2Deg;
                if (d < best_d) {
                    best_d = d;
                    best_w = wp;
                }
            }
            if (best_d < 1e299) {
                cand_delta.push_back(best_d);
                cand_vec.push_back(best_w);
            }
        }
    }
    Eigen::Vector3d x_new = Eigen::Vector3d::Zero();
    int zero_cnt = 0;
    for (size_t i = 0; i < cand_vec.size(); ++i) {
        if (cand_delta[i] <= params.zero_roll_tol_deg) {
            x_new += cand_vec[i];
            ++zero_cnt;
        }
    }
    if (zero_cnt > 0) {
        x_new -= x_new.dot(nf) * nf;
        x_new.normalize();
    } else {
        x_new = y_ref - y_ref.dot(nf) * nf;
        if (x_new.norm() < 1e-6) {
            const Eigen::Vector3d z_ref = -Eigen::Vector3d::UnitZ();
            x_new = z_ref - z_ref.dot(nf) * nf;
            if (x_new.norm() < 1e-6) x_new = Eigen::Vector3d::UnitX();
        }
        x_new.normalize();
        const std::string warn = "未找到随动 0° 的平板参考帧（阈值 " +
                                 fmt(params.zero_roll_tol_deg) + "°），已回退到法兰 -Y 投影。";
        const std::string warn_en = "No zero-roll panel reference found (tol " +
                                    fmt(params.zero_roll_tol_deg) +
                                    " deg); falling back to flange -Y projection.";
        output.warnings.push_back(warn);
        output.warnings_en.push_back(warn_en);
        L("【警告】" + warn);
    }
    if (x_new.dot(y_ref) < 0.0) x_new = -x_new;
    const Eigen::Vector3d y_new = nf.cross(x_new);

    Eigen::Matrix4d X_det = Eigen::Matrix4d::Identity();
    X_det.block<3, 1>(0, 0) = x_new;
    X_det.block<3, 1>(0, 1) = y_new;
    X_det.block<3, 1>(0, 2) = nf;
    X_det.block<3, 1>(0, 3) = xd;

    // ---- 等中心 / 旋转轴 ----
    const Group& g0 = groups.front();
    const Eigen::Vector3d iso_base =
        Z.block<3, 3>(0, 0) * g0.iso + Z.block<3, 1>(0, 3);
    Eigen::Vector3d axis_base = Z.block<3, 3>(0, 0) * g0.axis;
    if (axis_base.norm() < 1e-12) {
        return fail(Code::ProcessError, "旋转轴在机器人系退化为零向量。",
                    "Gantry axis degenerates to zero in the robot base frame.",
                    "请检查 geometry.json 的 gantry.axis。",
                    "Check gantry.axis in geometry.json.");
    }
    axis_base.normalize();

    Eigen::Vector3d iso_f_acc = Eigen::Vector3d::Zero();
    Eigen::Vector3d ax_f_acc = Eigen::Vector3d::Zero();
    size_t cnt = 0;
    for (const auto& g : groups) {
        const Eigen::Vector3d isoB = Z.block<3, 3>(0, 0) * g.iso + Z.block<3, 1>(0, 3);
        const Eigen::Vector3d axB = Z.block<3, 3>(0, 0) * g.axis;
        for (const auto& f : g.frames) {
            const Eigen::Matrix3d Rg = f.G.block<3, 3>(0, 0);
            const Eigen::Vector3d tg = f.G.block<3, 1>(0, 3);
            iso_f_acc += Rg.transpose() * (isoB - tg);
            ax_f_acc += Rg.transpose() * axB;
            ++cnt;
        }
    }
    if (cnt == 0) {
        return fail(Code::ProcessError, "没有可用于统计等中心的帧。",
                    "No frames available for isocenter statistics.", "", "");
    }
    const Eigen::Vector3d iso_flange = iso_f_acc / static_cast<double>(cnt);
    Eigen::Vector3d axis_flange = ax_f_acc / static_cast<double>(cnt);
    if (axis_flange.norm() < 1e-12) {
        return fail(Code::ProcessError, "旋转轴在法兰系退化为零向量。",
                    "Gantry axis degenerates to zero in the flange frame.", "", "");
    }
    axis_flange.normalize();

    Eigen::Matrix4d X_iso = X_det;
    X_iso.block<3, 1>(0, 3) = iso_flange;

    // ---- 填充输出 ----
    output.Z = Z;
    output.X_det = X_det;
    output.X_iso = X_iso;
    output.Z_xyzabc = toXyzAbc(Z);
    output.X_det_xyzabc = toXyzAbc(X_det);
    output.X_iso_xyzabc = toXyzAbc(X_iso);
    output.xd_flange = xd;
    output.nf_flange = nf;
    output.isocenter_base = iso_base;
    output.axis_base = axis_base;
    output.isocenter_flange = iso_flange;
    output.axis_flange = axis_flange;

    for (size_t gi_idx = 0; gi_idx < groups.size(); ++gi_idx) {
        const auto& g = groups[gi_idx];
        std::vector<double> dtg, dng;
        for (const auto& f : g.frames) {
            const Eigen::Matrix3d Rg = f.G.block<3, 3>(0, 0);
            const Eigen::Vector3d tg = f.G.block<3, 1>(0, 3);
            dtg.push_back((Z.block<3, 3>(0, 0) * f.D + Z.block<3, 1>(0, 3) - (Rg * xd + tg)).norm());
            const double c = clampd((Z.block<3, 3>(0, 0) * f.n).dot(Rg * nf), -1.0, 1.0);
            dng.push_back(std::acos(c) * kRad2Deg);
        }
        output.groups[gi_idx].median_point_residual_mm = median(dtg);
        output.groups[gi_idx].median_normal_residual_deg = median(dng);
        const Eigen::Vector3d iso_bg = Z.block<3, 3>(0, 0) * g.iso + Z.block<3, 1>(0, 3);
        Eigen::Vector3d ax_bg = Z.block<3, 3>(0, 0) * g.axis;
        if (ax_bg.norm() > 1e-12) ax_bg.normalize();
        output.groups[gi_idx].isocenter_base = iso_bg;
        output.groups[gi_idx].axis_base = ax_bg;
        L("组 " + g.name + " 机器人系等中心：(" + fmt(iso_bg(0)) + ", " + fmt(iso_bg(1)) +
          ", " + fmt(iso_bg(2)) + ") mm；轴：(" + fmt(ax_bg(0)) + ", " + fmt(ax_bg(1)) +
          ", " + fmt(ax_bg(2)) + ")");
    }

    output.status = "success";
    output.message = "手眼标定完成：点位残差中位 " + fmt(output.resid_point_med) +
                     " mm，方向残差中位 " + fmt(output.resid_normal_med) + "°。";
    output.message_en = "Hand-eye calibration succeeded: point residual median " +
                        fmt(output.resid_point_med) + " mm, direction residual median " +
                        fmt(output.resid_normal_med) + " deg.";
    L("Z (base<-phantom) XYZABC：x=" + fmt(output.Z_xyzabc.x) + ", y=" + fmt(output.Z_xyzabc.y) +
      ", z=" + fmt(output.Z_xyzabc.z) + ", A=" + fmt(output.Z_xyzabc.A) + ", B=" +
      fmt(output.Z_xyzabc.B) + ", C=" + fmt(output.Z_xyzabc.C));
    L("X (flange<-detector) XYZABC：x=" + fmt(output.X_det_xyzabc.x) + ", y=" +
      fmt(output.X_det_xyzabc.y) + ", z=" + fmt(output.X_det_xyzabc.z) + ", A=" +
      fmt(output.X_det_xyzabc.A) + ", B=" + fmt(output.X_det_xyzabc.B) + ", C=" +
      fmt(output.X_det_xyzabc.C));
    L("等中心（机器人系）：(" + fmt(iso_base(0)) + ", " + fmt(iso_base(1)) + ", " +
      fmt(iso_base(2)) + ") mm");
    L("旋转轴（机器人系）：(" + fmt(axis_base(0)) + ", " + fmt(axis_base(1)) + ", " +
      fmt(axis_base(2)) + ")");
    L("处理成功。");
    output.process_time_sec = elapsed();
    L("处理耗时：" + fmt(output.process_time_sec) + " 秒");
    return Code::Success;
}

// ============================================================================
// 结果 JSON
// ============================================================================
namespace {

std::string jstr(const std::string& s) {
    std::string o;
    o.reserve(s.size() + 2);
    o.push_back('"');
    for (unsigned char c : s) {
        switch (c) {
        case '"': o += "\\\""; break;
        case '\\': o += "\\\\"; break;
        case '\n': o += "\\n"; break;
        case '\r': o += "\\r"; break;
        case '\t': o += "\\t"; break;
        default:
            if (c < 0x20) {
                char buf[8];
                std::snprintf(buf, sizeof(buf), "\\u%04x", c);
                o += buf;
            } else {
                o.push_back(static_cast<char>(c));
            }
        }
    }
    o.push_back('"');
    return o;
}

std::string mat4Json(const Eigen::Matrix4d& M) {
    std::ostringstream os;
    os << std::setprecision(12);
    os << "[";
    for (int r = 0; r < 4; ++r) {
        os << "[";
        for (int c = 0; c < 4; ++c) {
            os << M(r, c);
            if (c < 3) os << ",";
        }
        os << "]";
        if (r < 3) os << ",";
    }
    os << "]";
    return os.str();
}

std::string vec3Json(const Eigen::Vector3d& v) {
    std::ostringstream os;
    os << std::setprecision(12) << "[" << v(0) << "," << v(1) << "," << v(2) << "]";
    return os.str();
}

std::string xyzabcJson(const XyzAbc& v) {
    std::ostringstream os;
    os << std::fixed << std::setprecision(4);
    os << "{\"x\":" << v.x << ",\"y\":" << v.y << ",\"z\":" << v.z
       << ",\"A\":" << v.A << ",\"B\":" << v.B << ",\"C\":" << v.C << "}";
    return os.str();
}

std::string stringArrayJson(const std::vector<std::string>& items) {
    std::ostringstream os;
    os << "[";
    for (size_t i = 0; i < items.size(); ++i) {
        os << jstr(items[i]);
        if (i + 1 < items.size()) os << ",";
    }
    os << "]";
    return os.str();
}

} // namespace

std::string WriteResultJson(const std::string& data_dir, const InputParams& params,
                            Code code, const Output& output) {
    std::ostringstream os;
    os << "{\n";
    os << " \"status\": " << jstr(output.status) << ",\n";
    os << " \"Z_base_phantom\": " << mat4Json(output.Z) << ",\n";
    os << " \"Z_base_phantom_xyzabc\": " << xyzabcJson(output.Z_xyzabc) << ",\n";
    os << " \"X_flange_beam\": " << mat4Json(output.X_det) << ",\n";
    os << " \"X_flange_beam_xyzabc\": " << xyzabcJson(output.X_det_xyzabc) << ",\n";
    os << " \"X_flange_detector\": " << mat4Json(output.X_det) << ",\n";
    os << " \"X_flange_detector_xyzabc\": " << xyzabcJson(output.X_det_xyzabc) << ",\n";
    os << " \"X_flange_isocenter\": " << mat4Json(output.X_iso) << ",\n";
    os << " \"X_flange_isocenter_xyzabc\": " << xyzabcJson(output.X_iso_xyzabc) << ",\n";
    os << " \"xd_flange\": " << vec3Json(output.xd_flange) << ",\n";
    os << " \"nf_flange\": " << vec3Json(output.nf_flange) << ",\n";
    os << " \"residual_point_mm\": {\"median\":" << std::setprecision(12)
       << output.resid_point_med << ",\"p95\":" << output.resid_point_p95 << "},\n";
    os << " \"residual_normal_deg\": {\"median\":" << output.resid_normal_med
       << ",\"p95\":" << output.resid_normal_p95 << "},\n";
    os << " \"isocenter_base_mm\": " << vec3Json(output.isocenter_base) << ",\n";
    os << " \"axis_base\": " << vec3Json(output.axis_base) << ",\n";
    os << " \"isocenter_flange_mm\": " << vec3Json(output.isocenter_flange) << ",\n";
    os << " \"axis_flange\": " << vec3Json(output.axis_flange) << ",\n";

    os << " \"_meta\": {\n";
    os << "  \"source\": \"handeye_calib_cpp\",\n";
    os << "  \"code\": " << static_cast<int>(code) << ",\n";
    os << "  \"code_name\": " << jstr(CodeName(code)) << ",\n";
    os << "  \"status\": " << jstr(output.status) << ",\n";
    os << "  \"message\": " << jstr(output.message) << ",\n";
    os << "  \"data_dir\": " << jstr(data_dir) << ",\n";
    os << "  \"process_time_sec\": " << std::setprecision(6) << output.process_time_sec << ",\n";

    os << "  \"params\": {"
       << "\"sample_step\":" << params.sample_step
       << ",\"normal_weight\":" << params.normal_weight
       << ",\"random_starts\":" << params.random_starts
       << ",\"seed\":" << params.seed
       << ",\"lm_max_iter\":" << params.lm_max_iter
       << ",\"min_total_frames\":" << params.min_total_frames
       << ",\"min_group_frames\":" << params.min_group_frames
       << ",\"min_orbit_span_deg\":" << params.min_orbit_span_deg
       << ",\"min_axis_spread_deg\":" << params.min_axis_spread_deg
       << ",\"min_robot_rotation_deg\":" << params.min_robot_rotation_deg
       << ",\"zero_roll_tol_deg\":" << params.zero_roll_tol_deg
       << ",\"max_median_point_residual_mm\":" << params.max_median_point_residual_mm
       << ",\"max_median_normal_residual_deg\":" << params.max_median_normal_residual_deg
       << ",\"timeout_seconds\":" << params.timeout_seconds
       << "},\n";

    os << "  \"groups\": [";
    for (size_t i = 0; i < output.groups.size(); ++i) {
        const GroupInfo& gi = output.groups[i];
        os << "{\"name\":" << jstr(gi.name)
           << ",\"frames\":" << gi.frames
           << ",\"f_px\":" << gi.f_px
           << ",\"pixel_mm\":" << gi.pixel_mm
           << ",\"sid_mm\":" << gi.sid_mm
           << ",\"sad_mm\":" << gi.sad_mm
           << ",\"orbit_span_deg\":" << gi.orbit_span_deg
           << ",\"axis\":" << vec3Json(gi.axis)
           << ",\"isocenter\":" << vec3Json(gi.isocenter)
           << ",\"isocenter_base_mm\":" << vec3Json(gi.isocenter_base)
           << ",\"axis_base\":" << vec3Json(gi.axis_base)
           << ",\"median_point_residual_mm\":" << gi.median_point_residual_mm
           << ",\"median_normal_residual_deg\":" << gi.median_normal_residual_deg
           << ",\"source_accept_ok\":" << (gi.source_accept_ok ? "true" : "false")
           << "}";
        if (i + 1 < output.groups.size()) os << ",";
    }
    os << "],\n";

    os << "  \"warnings\": " << stringArrayJson(output.warnings) << ",\n";
    os << "  \"hints\": " << stringArrayJson(output.hints) << "\n";
    os << " }\n";
    os << "}\n";
    return os.str();
}

const char* CodeName(Code code) {
    switch (code) {
    case Code::Success: return "success";
    case Code::InvalidInput: return "invalid_input";
    case Code::DataError: return "data_error";
    case Code::InsufficientData: return "insufficient_data";
    case Code::PoseDiversity: return "pose_diversity";
    case Code::ProcessError: return "process_error";
    case Code::ResultOutOfRange: return "result_out_of_range";
    case Code::Timeout: return "timeout";
    }
    return "unknown";
}

const char* CodeMessage(Code code) {
    switch (code) {
    case Code::Success: return "处理成功";
    case Code::InvalidInput: return "输入参数无效";
    case Code::DataError: return "数据文件缺失或格式错误";
    case Code::InsufficientData: return "有效数据不足";
    case Code::PoseDiversity: return "姿态分散度不足";
    case Code::ProcessError: return "处理过程出错";
    case Code::ResultOutOfRange: return "结果超出合理范围";
    case Code::Timeout: return "处理超时";
    }
    return "未知错误";
}

} // namespace HandEyeCalib
