// =============================================================================
// 文件: terrain_presets.hpp
// 模块: legged_controllers
// 功能: 定义 4 套常见地面工况参数预设及解析、应用接口。
// 说明: 调用 apply_terrain_preset() 会同步覆盖步态周期/占空比/站高/抬腿高度、
//       摩擦系数 (保证 SRBD-MPC 与 WeightedWbc 一致)、水平力正则、跟踪增益与限速。
// =============================================================================

#pragma once

#include <cstdint>
#include <string>

namespace legged {

struct ControllerConfig;

// 常见路面预设枚举
enum class TerrainPreset : uint8_t {
    NORMAL_FLAT   = 0,  // 普通水泥/塑胶/室内硬质平地 (mu=0.70)
    SLIPPERY_TILE = 1,  // 光滑瓷砖/环氧/湿滑低摩擦路面 (mu=0.38)
    GRASS_GRAVEL  = 2,  // 户外草地/碎石/不平土路 (mu=0.60)
    SLOPE_RAMP    = 3   // 斜坡/坡道路面 (mu=0.65)
};

// 返回预设可读名称 (用于日志与终端打印)
const char* terrain_preset_name(TerrainPreset preset);

// 从命令行字符串解析路面预设 (忽略大小写)
// 支持别名: flat/normal/normal_flat, slippery/tile/slippery_tile,
//           grass/gravel/grass_gravel, slope/ramp/slope_ramp
bool parse_terrain_preset(const std::string& name, TerrainPreset& out);

// 将指定路面预设参数应用到整机配置 (保证 SRBD-MPC 与 WeightedWbc 的 mu 一致)
void apply_terrain_preset(ControllerConfig& cfg, TerrainPreset preset);

}  // namespace legged
