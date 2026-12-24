// =============================================================================
// 文件: legged_controller_main.cpp
// 模块: legged_controllers
// 功能: 12-DoF 并联四足实机主控节点入口，负责参数解析、硬件挂载与 500 Hz 实时环调度。
// 说明: 用法 --terrain <flat|slippery|grass|slope> (默认 flat)
//            --cmd-mode <auto|sbus|cmd_vel>       (默认 auto，SBUS 推杆优先)
//            --only-leg <0..3>                    (单腿悬空调试模式)
//            --terminal                           (日志直接打印到终端)
//            -h | --help                          (打印命令行帮助并退出)
//       实时线程绑核 CPU 3、SCHED_FIFO 优先级 80，收到 SIGINT/SIGTERM 后安全失能 12 轴电机。
// =============================================================================

#include <atomic>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <filesystem>
#include <string>

#include "legged_controllers/controller_config.hpp"
#include "legged_controllers/legged_controller.hpp"
#include "legged_controllers/terrain_presets.hpp"
#include "legged_hw/legged_hw_loop.hpp"
#include "legged_hw/parallel_hw.hpp"

namespace {

std::atomic<bool> g_stop{false};
void on_sigint(int) { g_stop.store(true); }

const char* cmd_mode_name(legged::CommandConfig::SourceMode m) {
    using M = legged::CommandConfig::SourceMode;
    switch (m) {
        case M::AUTO_SBUS_PRIORITY: return "auto (SBUS priority over /cmd_vel)";
        case M::SBUS_ONLY:          return "sbus_only";
        case M::CMD_VEL_ONLY:       return "cmd_vel_only";
    }
    return "unknown";
}

// 初始化日志与二进制遥测路径；默认将 stdout 重定向到日志文件以避免终端 I/O 抖动
void setup_logging(legged::ControllerConfig& cfg) {
    std::time_t now = std::time(nullptr);
    std::tm tmv{};
    localtime_r(&now, &tmv);
    char ts[24];
    std::strftime(ts, sizeof(ts), "%Y%m%d_%H%M%S", &tmv);

    std::error_code ec;
    std::filesystem::create_directories("log", ec);
    if (cfg.log_file.empty())  cfg.log_file  = std::string("log/legged_") + ts + ".log";
    if (cfg.telem_log.empty()) cfg.telem_log = std::string("log/legged_") + ts + ".bin";

    if (!cfg.print_to_terminal) {
        if (std::freopen(cfg.log_file.c_str(), "w", stdout)) {
            std::setvbuf(stdout, nullptr, _IOLBF, 0);
            std::fprintf(stderr, "[log] 运行日志 -> %s ; 逐帧遥测 -> %s\n",
                         cfg.log_file.c_str(), cfg.telem_log.c_str());
        }
    }
}

// 打印命令行用法
void print_usage(const char* prog) {
    std::printf(
        "用法: %s [选项]\n"
        "  --terrain <flat|slippery|grass|slope>  地面工况参数预设 (默认 flat)\n"
        "  --cmd-mode <auto|sbus|cmd_vel>         指令源仲裁模式 (默认 auto: SBUS 优先)\n"
        "  --only-leg <0..3>                      单腿悬空调试模式 (0=FL 1=FR 2=BL 3=BR)\n"
        "  --terminal                             日志直接打印到终端而非重定向文件\n"
        "  -h, --help                             显示本帮助信息并退出\n",
        prog);
}

// 解析命令行路面预设、指令源模式与调试开关；返回 false 表示已处理 --help 需正常退出
bool parse_args(int argc, char** argv, legged::ControllerConfig& cfg) {
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "-h") == 0 || std::strcmp(argv[i], "--help") == 0) {
            print_usage(argv[0]);
            return false;
        } else if (std::strcmp(argv[i], "--terrain") == 0 && i + 1 < argc) {
            legged::TerrainPreset p{};
            if (legged::parse_terrain_preset(argv[++i], p)) {
                cfg.terrain_preset = p;
            } else {
                std::fprintf(stderr, "[main] 警告: 未知路面预设 '%s'，保持 %s\n",
                             argv[i], legged::terrain_preset_name(cfg.terrain_preset));
            }
        } else if (std::strcmp(argv[i], "--cmd-mode") == 0 && i + 1 < argc) {
            const std::string m = argv[++i];
            using M = legged::CommandConfig::SourceMode;
            if (m == "auto")         cfg.command.mode = M::AUTO_SBUS_PRIORITY;
            else if (m == "sbus")    cfg.command.mode = M::SBUS_ONLY;
            else if (m == "cmd_vel") cfg.command.mode = M::CMD_VEL_ONLY;
            else {
                std::fprintf(stderr, "[main] 警告: 未知指令模式 '%s'，保持 auto\n", m.c_str());
            }
        } else if (std::strcmp(argv[i], "--only-leg") == 0 && i + 1 < argc) {
            const char* arg = argv[++i];
            char* end = nullptr;
            const long leg = std::strtol(arg, &end, 10);
            if (end != arg && *end == '\0' && leg >= 0 && leg < legged::N_LEGS) {
                cfg.only_leg = static_cast<int>(leg);
            } else {
                std::fprintf(stderr, "[main] 警告: 非法 --only-leg 参数 '%s' (须为 0..3)，保持四腿模式\n", arg);
            }
        } else if (std::strcmp(argv[i], "--terminal") == 0) {
            cfg.print_to_terminal = true;
        }
    }
    return true;
}

}  // namespace

int main(int argc, char** argv) {
    std::signal(SIGINT, on_sigint);
    std::signal(SIGTERM, on_sigint);

    legged::ControllerConfig cfg{};
    if (!parse_args(argc, argv, cfg)) {
        return 0;
    }
    legged::apply_terrain_preset(cfg, cfg.terrain_preset);
    setup_logging(cfg);

    std::printf("================================================================\n");
    std::printf("  12-DoF 并联四足 SRBD-MPC + WeightedWbc 实时主控节点\n");
    std::printf("  路面预设: %s (mu=%.2f, cycle=%.2fs, stance=%.2f, step_h=%.3fm)\n",
                legged::terrain_preset_name(cfg.terrain_preset),
                cfg.wbc.mu, cfg.gait.cycle_s, cfg.gait.stance_frac, cfg.command.step_h_cmd_vel);
    std::printf("  指令模式: %s\n", cmd_mode_name(cfg.command.mode));
    std::printf("================================================================\n");
    std::printf("%s\n", legged::sbus::sbus_banner(cfg.sbus).c_str());

    legged::ParallelHWConfig hw_cfg{};
    hw_cfg.sbus_enabled       = cfg.sbus.enabled;
    hw_cfg.sbus_port          = cfg.sbus.port;
    hw_cfg.sbus_invert        = cfg.sbus.invert;
    hw_cfg.cmd_vel_enabled    = cfg.command.cmd_vel_enabled;
    hw_cfg.cmd_vel_timeout_s  = cfg.command.cmd_vel_timeout_s;
    hw_cfg.can_reset_on_start = cfg.can_reset_on_start;
    hw_cfg.only_leg           = cfg.only_leg;
    hw_cfg.init_stance_z      = cfg.gait.stance_z;

    legged::ParallelHW hw(hw_cfg);
    if (!hw.init()) {
        std::fprintf(stderr, "[main] 硬件初始化失败，退出。\n");
        return 1;
    }

    legged::LeggedController controller(cfg, hw, g_stop);
    if (!controller.init()) {
        std::fprintf(stderr, "[main] 控制器初始化失败，退出。\n");
        hw.disable_all();
        return 1;
    }

    // 绑定实时核与调度优先级，进入 500 Hz 控制循环直至 Ctrl+C 或 CAN 超时停机
    legged::HWLoopConfig loop_cfg{};
    loop_cfg.rate_hz      = cfg.rate_hz;
    loop_cfg.rt_priority  = 80;
    loop_cfg.cpu_affinity = 3;
    loop_cfg.enable_rt    = true;

    legged::LeggedHWLoop loop(hw, controller, g_stop, loop_cfg);
    std::printf("启动 500Hz 控制环: 缓起立 %.1fs -> SRBD-MPC + WeightedWbc；Ctrl+C 安全停止\n\n",
                cfg.startup.duration_s);
    loop.run();

    std::printf("正在执行 12 轴电机安全失能...\n");
    hw.disable_all();
    std::printf("控制器正常退出。\n");
    return 0;
}
