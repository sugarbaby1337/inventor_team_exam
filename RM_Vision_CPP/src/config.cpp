#include "rmv/config.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <map>
#include <sstream>
#include <variant>

namespace rmv {
namespace {

struct TomlValue {
    enum class Type { String, Bool, Integer, Float, Array };
    Type type = Type::String;
    std::string stringValue;
    bool boolValue = false;
    long long intValue = 0;
    double floatValue = 0.0;
    std::vector<TomlValue> arrayValue;
};

std::string trim(std::string text) {
    const auto first = text.find_first_not_of(" \t\r\n");
    if (first == std::string::npos) {
        return {};
    }
    const auto last = text.find_last_not_of(" \t\r\n");
    return text.substr(first, last - first + 1);
}

class TomlParser {
public:
    explicit TomlParser(std::string text) : text_(std::move(text)) {}

    void parse(std::map<std::string, TomlValue>& top,
               std::map<std::string, std::map<std::string, TomlValue>>& sections) {
        sections_ = &sections;
        top_ = &top;
        skipAll();
        while (position_ < text_.size()) {
            if (peek() == '[') {
                ++position_;
                skipSpace();
                const std::string section = parseKey();
                skipSpace();
                expect(']');
                ++position_;
                skipTail();
                currentSection_ = section;
                (*sections_)[section];  // create even when empty
            } else {
                const std::string key = parseKey();
                skipSpace();
                expect('=');
                ++position_;
                skipSpace();
                TomlValue value = parseValue();
                skipSpace();
                if (position_ < text_.size() && peek() != '#' && peek() != '\n' &&
                    peek() != '\r') {
                    fail("键值后有多余内容");
                }
                insert(key, std::move(value));
            }
            skipAll();
        }
    }

private:
    [[noreturn]] void fail(const std::string& message) const {
        std::size_t line = 1;
        for (std::size_t i = 0; i < position_ && i < text_.size(); ++i) {
            line += text_[i] == '\n' ? 1u : 0u;
        }
        throw ConfigError("TOML 语法错误（第 " + std::to_string(line) + " 行）: " + message);
    }

    char peek() const { return position_ < text_.size() ? text_[position_] : '\0'; }

    void expect(char expected) const {
        if (peek() != expected) {
            fail(std::string("需要 '") + expected + "'");
        }
    }

    void skipSpace() {
        while (position_ < text_.size() &&
               (text_[position_] == ' ' || text_[position_] == '\t')) {
            ++position_;
        }
    }

    void skipAll() {
        while (position_ < text_.size()) {
            const char ch = text_[position_];
            if (ch == ' ' || ch == '\t' || ch == '\r' || ch == '\n') {
                ++position_;
            } else if (ch == '#') {
                while (position_ < text_.size() && text_[position_] != '\n') {
                    ++position_;
                }
            } else {
                break;
            }
        }
    }

    void skipTail() {
        skipSpace();
        if (position_ < text_.size() && peek() != '#' && peek() != '\n' && peek() != '\r') {
            fail("表头后有多余内容");
        }
        skipAll();
    }

    std::string parseKey() {
        const std::size_t start = position_;
        while (position_ < text_.size()) {
            const unsigned char ch = static_cast<unsigned char>(text_[position_]);
            if (std::isalnum(ch) != 0 || ch == '_' || ch == '-') {
                ++position_;
            } else {
                break;
            }
        }
        if (position_ == start) {
            fail("需要键或表名");
        }
        return text_.substr(start, position_ - start);
    }

    void insert(const std::string& key, TomlValue value) {
        auto& table = currentSection_.empty() ? *top_ : (*sections_)[currentSection_];
        if (!table.emplace(key, std::move(value)).second) {
            fail("重复的键 '" + key + "'");
        }
    }

    static int hexDigit(char ch) {
        if (ch >= '0' && ch <= '9') return ch - '0';
        if (ch >= 'a' && ch <= 'f') return ch - 'a' + 10;
        if (ch >= 'A' && ch <= 'F') return ch - 'A' + 10;
        return -1;
    }

    std::string parseString() {
        expect('"');
        ++position_;
        std::string result;
        while (position_ < text_.size()) {
            char ch = text_[position_++];
            if (ch == '"') {
                return result;
            }
            if (ch == '\n' || ch == '\r') {
                fail("字符串不能跨行");
            }
            if (ch != '\\') {
                result.push_back(ch);
                continue;
            }
            if (position_ >= text_.size()) {
                fail("转义字符不完整");
            }
            const char escaped = text_[position_++];
            switch (escaped) {
                case '"': result.push_back('"'); break;
                case '\\': result.push_back('\\'); break;
                case 'n': result.push_back('\n'); break;
                case 'r': result.push_back('\r'); break;
                case 't': result.push_back('\t'); break;
                default: fail("不支持的字符串转义");
            }
        }
        fail("字符串没有结束引号");
    }

    TomlValue parseNumber() {
        const std::size_t start = position_;
        while (position_ < text_.size()) {
            const char ch = text_[position_];
            if (std::isalnum(static_cast<unsigned char>(ch)) || ch == '+' || ch == '-' ||
                ch == '.' || ch == '_') {
                ++position_;
            } else {
                break;
            }
        }
        if (position_ == start) {
            fail("需要数值");
        }
        std::string token = text_.substr(start, position_ - start);
        token.erase(std::remove(token.begin(), token.end(), '_'), token.end());
        const bool isFloat = token.find('.') != std::string::npos ||
                             token.find('e') != std::string::npos ||
                             token.find('E') != std::string::npos;
        TomlValue value;
        try {
            std::size_t used = 0;
            if (isFloat) {
                value.type = TomlValue::Type::Float;
                value.floatValue = std::stod(token, &used);
                if (!std::isfinite(value.floatValue)) {
                    fail("数值必须是有限数");
                }
            } else {
                value.type = TomlValue::Type::Integer;
                value.intValue = std::stoll(token, &used, 10);
            }
            if (used != token.size()) {
                fail("数值格式无效: " + token);
            }
        } catch (const std::invalid_argument&) {
            fail("数值格式无效: " + token);
        } catch (const std::out_of_range&) {
            fail("数值超出范围: " + token);
        }
        return value;
    }

    TomlValue parseArray() {
        expect('[');
        ++position_;
        TomlValue result;
        result.type = TomlValue::Type::Array;
        skipAll();
        if (peek() == ']') {
            ++position_;
            return result;
        }
        for (;;) {
            result.arrayValue.push_back(parseValue());
            skipAll();
            if (peek() == ',') {
                ++position_;
                skipAll();
                if (peek() == ']') {
                    ++position_;
                    break;
                }
                continue;
            }
            if (peek() == ']') {
                ++position_;
                break;
            }
            fail("数组需要 ',' 或 ']'");
        }
        return result;
    }

    TomlValue parseValue() {
        skipSpace();
        const char ch = peek();
        TomlValue value;
        if (ch == '"') {
            value.type = TomlValue::Type::String;
            value.stringValue = parseString();
            return value;
        }
        if (ch == '[') {
            return parseArray();
        }
        if (text_.compare(position_, 4, "true") == 0 &&
            (position_ + 4 >= text_.size() ||
             !std::isalnum(static_cast<unsigned char>(text_[position_ + 4])))) {
            position_ += 4;
            value.type = TomlValue::Type::Bool;
            value.boolValue = true;
            return value;
        }
        if (text_.compare(position_, 5, "false") == 0 &&
            (position_ + 5 >= text_.size() ||
             !std::isalnum(static_cast<unsigned char>(text_[position_ + 5])))) {
            position_ += 5;
            value.type = TomlValue::Type::Bool;
            value.boolValue = false;
            return value;
        }
        if (ch == '+' || ch == '-' || ch == '.' ||
            std::isdigit(static_cast<unsigned char>(ch)) != 0) {
            return parseNumber();
        }
        fail("无法解析的值");
    }

    std::string text_;
    std::size_t position_ = 0;
    std::string currentSection_;
    std::map<std::string, TomlValue>* top_ = nullptr;
    std::map<std::string, std::map<std::string, TomlValue>>* sections_ = nullptr;
};

void requireTableKeys(const std::map<std::string, TomlValue>& table,
                      const std::vector<std::string>& allowed, const std::string& section) {
    for (const auto& [key, unused] : table) {
        (void)unused;
        if (std::find(allowed.begin(), allowed.end(), key) == allowed.end()) {
            throw ConfigError("[" + section + "] 含未知配置项: " + key);
        }
    }
}

const TomlValue* findValue(const std::map<std::string, TomlValue>& table,
                           const std::string& key) {
    const auto it = table.find(key);
    return it == table.end() ? nullptr : &it->second;
}

std::string asString(const TomlValue& value, const std::string& path) {
    if (value.type != TomlValue::Type::String) {
        throw ConfigError(path + " 必须是字符串");
    }
    return value.stringValue;
}

bool asBool(const TomlValue& value, const std::string& path) {
    if (value.type != TomlValue::Type::Bool) {
        throw ConfigError(path + " 必须是 true 或 false");
    }
    return value.boolValue;
}

long long asInteger(const TomlValue& value, const std::string& path) {
    if (value.type != TomlValue::Type::Integer) {
        throw ConfigError(path + " 必须是整数");
    }
    return value.intValue;
}

double asNumber(const TomlValue& value, const std::string& path) {
    if (value.type == TomlValue::Type::Integer) {
        return static_cast<double>(value.intValue);
    }
    if (value.type != TomlValue::Type::Float) {
        throw ConfigError(path + " 必须是数字");
    }
    return value.floatValue;
}

int asInt(const TomlValue& value, const std::string& path) {
    const long long number = asInteger(value, path);
    if (number < -2147483648LL || number > 2147483647LL) {
        throw ConfigError(path + " 超出整数范围");
    }
    return static_cast<int>(number);
}

std::vector<HueRange> asHueRanges(const TomlValue& value, const std::string& path) {
    if (value.type != TomlValue::Type::Array || value.arrayValue.empty()) {
        throw ConfigError(path + " 必须是非空区间列表");
    }
    std::vector<HueRange> ranges;
    for (std::size_t i = 0; i < value.arrayValue.size(); ++i) {
        const auto& pair = value.arrayValue[i];
        const std::string prefix = path + "[" + std::to_string(i) + "]";
        if (pair.type != TomlValue::Type::Array || pair.arrayValue.size() != 2) {
            throw ConfigError(prefix + " 必须是 [下界, 上界]");
        }
        const int low = asInt(pair.arrayValue[0], prefix + "[0]");
        const int high = asInt(pair.arrayValue[1], prefix + "[1]");
        if (low < 0 || low > high || high > 179) {
            throw ConfigError(prefix + " 必须满足 0 <= 下界 <= 上界 <= 179");
        }
        ranges.push_back({low, high});
    }
    return ranges;
}

void expectCondition(bool condition, const std::string& message) {
    if (!condition) {
        throw ConfigError(message);
    }
}

void validateHueRanges(const std::vector<HueRange>& ranges, const std::string& path) {
    expectCondition(!ranges.empty(), path + " 必须是非空区间列表");
    for (const auto& range : ranges) {
        expectCondition(0 <= range.low && range.low <= range.high && range.high <= 179,
                        path + " 必须满足 0 <= 下界 <= 上界 <= 179");
    }
}

}  // namespace

AppConfig defaultConfig() {
    return AppConfig{};
}

AppConfig validateConfig(AppConfig config) {
    config.camera.source = trim(config.camera.source);
    expectCondition(!config.camera.source.empty(), "[camera] source 不能为空");
    expectCondition(160 <= config.camera.width && config.camera.width <= 3840,
                    "[camera] width 必须在 160..3840");
    expectCondition(120 <= config.camera.height && config.camera.height <= 2160,
                    "[camera] height 必须在 120..2160");
    expectCondition(1 <= config.camera.fps && config.camera.fps <= 240,
                    "[camera] fps 必须在 1..240");
    expectCondition(std::isfinite(config.camera.exposureEv) &&
                        config.camera.exposureEv >= -3.0 && config.camera.exposureEv <= 3.0,
                    "[camera] exposure_ev 必须在 -3.0..+3.0 EV 内");
    bool asciiFourcc = config.camera.fourcc.size() == 4;
    for (const unsigned char ch : config.camera.fourcc) {
        asciiFourcc = asciiFourcc && ch < 128;
    }
    expectCondition(asciiFourcc, "[camera] fourcc 必须是 4 个 ASCII 字符，例如 MJPG 或 YUYV");
    expectCondition(1 <= config.camera.bufferCount && config.camera.bufferCount <= 12,
                    "[camera] buffer_count 必须在 1..12");

    const auto& det = config.detector;
    validateHueRanges(det.redHueRanges, "[detector] red_hue_ranges");
    validateHueRanges(det.blueHueRanges, "[detector] blue_hue_ranges");
    expectCondition(0 <= det.minSaturation && det.minSaturation <= 255,
                    "[detector] min_saturation 必须在 0..255");
    expectCondition(0 <= det.minValue && det.minValue <= 255,
                    "[detector] min_value 必须在 0..255");
    expectCondition(std::isfinite(det.minColorFraction) && det.minColorFraction >= 0.0 &&
                        det.minColorFraction <= 1.0,
                    "[detector] min_color_fraction 必须在 [0, 1]");
    for (const double number : {det.minBarArea, det.minBarHeight, det.minBarAspect,
                                det.maxBarAspect, det.maxBarTiltDeg}) {
        expectCondition(std::isfinite(number) && number > 0.0, "[detector] 灯条尺寸/角度参数必须大于 0");
    }
    expectCondition(det.minBarAspect < det.maxBarAspect,
                    "[detector] min_bar_aspect 必须小于 max_bar_aspect");
    expectCondition(det.maxBarTiltDeg < 90.0, "[detector] max_bar_tilt_deg 必须在 (0, 90)");
    expectCondition(det.minBarFill > 0.0 && det.minBarFill <= 1.0,
                    "[detector] min_bar_fill 必须在 (0, 1]");
    const int kernel = det.morphKernel;
    expectCondition(kernel == 0 || (kernel >= 3 && kernel % 2 == 1 && kernel <= 15),
                    "[detector] morph_kernel 必须是 0 或 3..15 的奇数");
    expectCondition(det.minHeightRatio > 0.0 && det.minHeightRatio <= 1.0,
                    "[detector] min_height_ratio 必须在 (0, 1]");
    expectCondition(det.maxTiltDiffDeg > 0.0 && det.maxTiltDiffDeg < 90.0,
                    "[detector] max_tilt_diff_deg 必须在 (0, 90)");
    expectCondition(det.maxCenterYDiffRatio > 0.0 && det.maxCenterYDiffRatio <= 2.0,
                    "[detector] max_center_y_diff_ratio 必须在 (0, 2]");
    expectCondition(det.minSpacingRatio > 0.0 && det.minSpacingRatio < det.maxSpacingRatio,
                    "[detector] 灯条中心距比例范围无效");
    expectCondition(det.spacingRatioIdeal > 0.0 && det.spacingRatioIdeal <= 6.0,
                    "[detector] spacing_ratio_ideal 必须在 (0, 6]");
    expectCondition(det.minArmorAspect > 0.0 && det.minArmorAspect < det.maxArmorAspect,
                    "[detector] 装甲板宽高比范围无效");
    expectCondition(det.minConfidence >= 0.0 && det.minConfidence <= 1.0,
                    "[detector] min_confidence 必须在 [0, 1]");

    const auto& tracker = config.tracker;
    expectCondition(tracker.alpha > 0.0 && tracker.alpha <= 1.0, "[tracker] alpha 必须在 (0, 1]");
    expectCondition(tracker.beta >= 0.0 && tracker.beta <= 1.0, "[tracker] beta 必须在 [0, 1]");
    expectCondition(tracker.maxDtS > 0.0, "[tracker] max_dt_s 必须大于 0");
    expectCondition(tracker.reacquireWindowS >= tracker.maxDtS,
                    "[tracker] reacquire_window_s 必须不小于 max_dt_s");
    expectCondition(tracker.assocGateRatio > 0.0, "[tracker] assoc_gate_ratio 必须大于 0");
    expectCondition(tracker.assocGateMinPx >= 0.0, "[tracker] assoc_gate_min_px 不能为负");
    expectCondition(tracker.reacquireCenterWeight >= 0.0 && tracker.reacquireCenterWeight <= 1.0,
                    "[tracker] reacquire_center_weight 必须在 [0, 1]");

    config.serial.port = trim(config.serial.port);
    expectCondition(!config.serial.port.empty(), "[serial] port 不能为空");
    expectCondition(config.serial.baud > 0, "[serial] baud 必须大于 0");
    expectCondition(config.serial.writeTimeoutS > 0.0,
                    "[serial] write_timeout_s 必须大于 0");

    config.calibration.file = trim(config.calibration.file);
    expectCondition(!config.calibration.file.empty(), "[calibration] file 不能为空");
    expectCondition(config.calibration.boardCols >= 2 && config.calibration.boardCols <= 20,
                    "[calibration] board_cols 必须在 2..20");
    expectCondition(config.calibration.boardRows >= 2 && config.calibration.boardRows <= 20,
                    "[calibration] board_rows 必须在 2..20");
    expectCondition(std::isfinite(config.calibration.squareMm) &&
                         config.calibration.squareMm > 0.0 && config.calibration.squareMm <= 500.0,
                    "[calibration] square_mm 必须是 (0, 500] mm 内的有限数");
    expectCondition(config.calibration.minImages >= 3 && config.calibration.minImages <= 500,
                    "[calibration] min_images 必须在 3..500");
    return config;
}

AppConfig loadConfig(const std::filesystem::path& path) {
    std::ifstream input(path, std::ios::binary);
    if (!input) {
        throw ConfigError("找不到配置文件: " + path.string());
    }
    std::ostringstream buffer;
    buffer << input.rdbuf();
    if (input.bad()) {
        throw ConfigError("无法读取配置文件: " + path.string());
    }

    std::map<std::string, TomlValue> top;
    std::map<std::string, std::map<std::string, TomlValue>> sections;
    try {
        TomlParser(buffer.str()).parse(top, sections);
    } catch (const ConfigError&) {
        throw;
    } catch (const std::exception& error) {
        throw ConfigError(std::string("TOML 解析失败: ") + error.what());
    }

    for (const auto& [key, unused] : top) {
        (void)unused;
        if (key != "target_color") {
            throw ConfigError("顶层含未知配置项: " + key);
        }
    }
    for (const auto& [name, unused] : sections) {
        (void)unused;
        if (name != "camera" && name != "detector" && name != "tracker" &&
            name != "serial" && name != "calibration") {
            throw ConfigError("未知配置表: [" + name + "]");
        }
    }

    AppConfig config;
    if (const auto* value = findValue(top, "target_color")) {
        try {
            config.targetColor = parseColor(asString(*value, "target_color"));
        } catch (const std::invalid_argument& error) {
            throw ConfigError(std::string("target_color 无效: ") + error.what());
        }
    }

    if (const auto section = sections.find("camera"); section != sections.end()) {
        const auto& table = section->second;
        requireTableKeys(table,
                         {"source", "width", "height", "fps", "exposure_ev", "fourcc",
                          "buffer_count"},
                         "camera");
        auto& camera = config.camera;
        if (const auto* v = findValue(table, "source")) camera.source = asString(*v, "[camera] source");
        if (const auto* v = findValue(table, "width")) camera.width = asInt(*v, "[camera] width");
        if (const auto* v = findValue(table, "height")) camera.height = asInt(*v, "[camera] height");
        if (const auto* v = findValue(table, "fps")) camera.fps = asInt(*v, "[camera] fps");
        if (const auto* v = findValue(table, "exposure_ev")) camera.exposureEv = asNumber(*v, "[camera] exposure_ev");
        if (const auto* v = findValue(table, "fourcc")) camera.fourcc = asString(*v, "[camera] fourcc");
        if (const auto* v = findValue(table, "buffer_count")) {
            camera.bufferCount = asInt(*v, "[camera] buffer_count");
        }
    }

    if (const auto section = sections.find("detector"); section != sections.end()) {
        const auto& table = section->second;
        requireTableKeys(
            table,
            {"red_hue_ranges", "blue_hue_ranges", "min_saturation", "min_value",
             "min_color_fraction",
             "min_bar_area", "min_bar_height", "min_bar_aspect", "max_bar_aspect",
             "max_bar_tilt_deg", "min_bar_fill", "morph_kernel", "min_height_ratio",
             "max_tilt_diff_deg", "max_center_y_diff_ratio", "min_spacing_ratio",
             "max_spacing_ratio", "spacing_ratio_ideal", "min_armor_aspect",
             "max_armor_aspect", "min_confidence"},
            "detector");
        auto& det = config.detector;
        if (const auto* v = findValue(table, "red_hue_ranges")) {
            det.redHueRanges = asHueRanges(*v, "[detector] red_hue_ranges");
        }
        if (const auto* v = findValue(table, "blue_hue_ranges")) {
            det.blueHueRanges = asHueRanges(*v, "[detector] blue_hue_ranges");
        }
        if (const auto* v = findValue(table, "min_saturation")) det.minSaturation = asInt(*v, "[detector] min_saturation");
        if (const auto* v = findValue(table, "min_value")) det.minValue = asInt(*v, "[detector] min_value");
        if (const auto* v = findValue(table, "min_color_fraction")) {
            det.minColorFraction = asNumber(*v, "[detector] min_color_fraction");
        }
        if (const auto* v = findValue(table, "min_bar_area")) det.minBarArea = asNumber(*v, "[detector] min_bar_area");
        if (const auto* v = findValue(table, "min_bar_height")) det.minBarHeight = asNumber(*v, "[detector] min_bar_height");
        if (const auto* v = findValue(table, "min_bar_aspect")) det.minBarAspect = asNumber(*v, "[detector] min_bar_aspect");
        if (const auto* v = findValue(table, "max_bar_aspect")) det.maxBarAspect = asNumber(*v, "[detector] max_bar_aspect");
        if (const auto* v = findValue(table, "max_bar_tilt_deg")) det.maxBarTiltDeg = asNumber(*v, "[detector] max_bar_tilt_deg");
        if (const auto* v = findValue(table, "min_bar_fill")) det.minBarFill = asNumber(*v, "[detector] min_bar_fill");
        if (const auto* v = findValue(table, "morph_kernel")) det.morphKernel = asInt(*v, "[detector] morph_kernel");
        if (const auto* v = findValue(table, "min_height_ratio")) det.minHeightRatio = asNumber(*v, "[detector] min_height_ratio");
        if (const auto* v = findValue(table, "max_tilt_diff_deg")) det.maxTiltDiffDeg = asNumber(*v, "[detector] max_tilt_diff_deg");
        if (const auto* v = findValue(table, "max_center_y_diff_ratio")) det.maxCenterYDiffRatio = asNumber(*v, "[detector] max_center_y_diff_ratio");
        if (const auto* v = findValue(table, "min_spacing_ratio")) det.minSpacingRatio = asNumber(*v, "[detector] min_spacing_ratio");
        if (const auto* v = findValue(table, "max_spacing_ratio")) det.maxSpacingRatio = asNumber(*v, "[detector] max_spacing_ratio");
        if (const auto* v = findValue(table, "spacing_ratio_ideal")) det.spacingRatioIdeal = asNumber(*v, "[detector] spacing_ratio_ideal");
        if (const auto* v = findValue(table, "min_armor_aspect")) det.minArmorAspect = asNumber(*v, "[detector] min_armor_aspect");
        if (const auto* v = findValue(table, "max_armor_aspect")) det.maxArmorAspect = asNumber(*v, "[detector] max_armor_aspect");
        if (const auto* v = findValue(table, "min_confidence")) det.minConfidence = asNumber(*v, "[detector] min_confidence");
    }

    if (const auto section = sections.find("tracker"); section != sections.end()) {
        const auto& table = section->second;
        requireTableKeys(table,
                         {"alpha", "beta", "max_dt_s", "reacquire_window_s",
                          "assoc_gate_ratio", "assoc_gate_min_px", "reacquire_center_weight"},
                         "tracker");
        auto& tracker = config.tracker;
        if (const auto* v = findValue(table, "alpha")) tracker.alpha = asNumber(*v, "[tracker] alpha");
        if (const auto* v = findValue(table, "beta")) tracker.beta = asNumber(*v, "[tracker] beta");
        if (const auto* v = findValue(table, "max_dt_s")) tracker.maxDtS = asNumber(*v, "[tracker] max_dt_s");
        if (const auto* v = findValue(table, "reacquire_window_s")) tracker.reacquireWindowS = asNumber(*v, "[tracker] reacquire_window_s");
        if (const auto* v = findValue(table, "assoc_gate_ratio")) tracker.assocGateRatio = asNumber(*v, "[tracker] assoc_gate_ratio");
        if (const auto* v = findValue(table, "assoc_gate_min_px")) tracker.assocGateMinPx = asNumber(*v, "[tracker] assoc_gate_min_px");
        if (const auto* v = findValue(table, "reacquire_center_weight")) tracker.reacquireCenterWeight = asNumber(*v, "[tracker] reacquire_center_weight");
    }

    if (const auto section = sections.find("serial"); section != sections.end()) {
        const auto& table = section->second;
        requireTableKeys(table, {"enabled", "port", "baud", "write_timeout_s"}, "serial");
        auto& serial = config.serial;
        if (const auto* v = findValue(table, "enabled")) serial.enabled = asBool(*v, "[serial] enabled");
        if (const auto* v = findValue(table, "port")) serial.port = asString(*v, "[serial] port");
        if (const auto* v = findValue(table, "baud")) serial.baud = asInt(*v, "[serial] baud");
        if (const auto* v = findValue(table, "write_timeout_s")) serial.writeTimeoutS = asNumber(*v, "[serial] write_timeout_s");
    }

    if (const auto section = sections.find("calibration"); section != sections.end()) {
        const auto& table = section->second;
        requireTableKeys(table,
                         {"enabled", "file", "board_cols", "board_rows", "square_mm",
                          "min_images"},
                         "calibration");
        auto& calibration = config.calibration;
        if (const auto* v = findValue(table, "enabled")) calibration.enabled = asBool(*v, "[calibration] enabled");
        if (const auto* v = findValue(table, "file")) calibration.file = asString(*v, "[calibration] file");
        if (const auto* v = findValue(table, "board_cols")) calibration.boardCols = asInt(*v, "[calibration] board_cols");
        if (const auto* v = findValue(table, "board_rows")) calibration.boardRows = asInt(*v, "[calibration] board_rows");
        if (const auto* v = findValue(table, "square_mm")) calibration.squareMm = asNumber(*v, "[calibration] square_mm");
        if (const auto* v = findValue(table, "min_images")) calibration.minImages = asInt(*v, "[calibration] min_images");
    }

    return validateConfig(std::move(config));
}

AppConfig loadConfigOrDefault(const std::filesystem::path& path) {
    if (path.empty()) {
        if (std::filesystem::is_regular_file("config.toml")) {
            return loadConfig("config.toml");
        }
        return validateConfig(AppConfig{});
    }
    return loadConfig(path);
}

}  // namespace rmv
