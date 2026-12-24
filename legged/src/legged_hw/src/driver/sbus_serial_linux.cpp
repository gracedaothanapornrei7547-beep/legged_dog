// =============================================================================
// 文件: sbus_serial_linux.cpp
// 模块: legged_hw/driver
// 功能: 以 100000 baud、8E2 非阻塞模式打开 SBUS 串口，供 sbus_reader.cpp 调用。
// 说明: 1. 编译单元隔离约束：本文件必须单独编译且禁止引入任何 C++ 标准库头文件，
//          因为 <asm/termbits.h> 定义的宏会污染 <chrono> 等 C++ 头导致编译失败。
//       2. 接口：extern "C" int sbus_open_100k_8e2(const char* port)，成功返回 fd (>=0)，失败返回 -1。
//       3. 串口配置：BOTHER + ispeed/ospeed=100000, 8 数据位, 偶校验, 2 停止位, 只读非阻塞, VMIN=0/VTIME=1(100ms)。
// =============================================================================

#include <fcntl.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include <asm/termbits.h>   // 必须独立 TU；与 <chrono> 等 C++ 头不能并存

extern "C" int sbus_open_100k_8e2(const char* port) {
    int fd = ::open(port, O_RDONLY | O_NOCTTY | O_NONBLOCK);
    if (fd < 0) return -1;

    struct termios2 tio;
    // 不能用值初始化 termios2 = {} —— 该结构在 asm/termbits.h 里字段顺序
    // 与 musl/glibc 的 termios 不同；用 ioctl 读出当前配置再改。
    if (::ioctl(fd, TCGETS2, &tio) != 0) {
        ::close(fd);
        return -1;
    }

    // 波特率：清除 CBAUD 后置 BOTHER，自定义 ispeed/ospeed=100000
    tio.c_cflag &= ~CBAUD;
    tio.c_cflag |= BOTHER;
    tio.c_ispeed = 100000;
    tio.c_ospeed = 100000;

    // 数据位 8 / 偶校验 / 2 停止位
    tio.c_cflag &= ~CSIZE;
    tio.c_cflag |= CS8;
    tio.c_cflag |= PARENB;
    tio.c_cflag &= ~PARODD;        // 偶校验
    tio.c_cflag |= CSTOPB;         // 2 stop bits
    tio.c_cflag |= CREAD | CLOCAL;

    // 输入：开校验，关 break / 软流控等
    tio.c_iflag &= ~(IGNBRK | BRKINT | PARMRK | ISTRIP
                     | INLCR | IGNCR | ICRNL | IXON | IXOFF | IXANY);
    tio.c_iflag |= INPCK;

    // 输出 / 行模式：原样字节，关 echo / 行缓冲
    tio.c_oflag = 0;
    tio.c_lflag = 0;

    // 阻塞特性：非阻塞 + 100ms read 超时（O_NONBLOCK 已设，VTIME 兜底）
    tio.c_cc[VMIN]  = 0;
    tio.c_cc[VTIME] = 1;

    if (::ioctl(fd, TCSETS2, &tio) != 0) {
        ::close(fd);
        return -1;
    }
    return fd;
}
