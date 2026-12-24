#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <sys/ioctl.h>
#include <unistd.h>

#define DEV_PATH "/dev/sk_ro_mem"

struct ro_copy_req {
    int32_t pid;
    uint32_t _pad;
    uint64_t addr;
    uint64_t buf;
    uint64_t size;
};

#define IOCTL_READ_MEM _IOWR('S', 0x44, struct ro_copy_req)

static uint64_t find_module_base(pid_t pid, const char* mod_name) {
    char path[64];
    std::snprintf(path, sizeof(path), "/proc/%d/maps", pid);
    FILE* fp = std::fopen(path, "r");
    if (!fp) return 0;

    char line[512];
    uint64_t base = 0;
    while (std::fgets(line, sizeof(line), fp)) {
        if (std::strstr(line, mod_name)) {
            unsigned long start = 0;
            if (std::sscanf(line, "%lx-", &start) == 1) {
                base = static_cast<uint64_t>(start);
                break;
            }
        }
    }
    std::fclose(fp);
    return base;
}

int main(int argc, char** argv) {
    if (argc < 2) {
        std::fprintf(stderr, "Usage: %s <pid> [module_substr]\n", argv[0]);
        return 1;
    }

    pid_t pid = static_cast<pid_t>(std::atoi(argv[1]));
    const char* mod = (argc >= 3) ? argv[2] : "libUE4.so";

    uint64_t base = find_module_base(pid, mod);
    if (!base) {
        std::fprintf(stderr, "Module '%s' not found for pid %d\n", mod, pid);
        return 2;
    }

    int fd = open(DEV_PATH, O_RDWR);
    if (fd < 0) {
        std::perror("open /dev/sk_ro_mem");
        return 3;
    }

    uint8_t header[16] = {0};
    ro_copy_req req{};
    req.pid = pid;
    req.addr = base;
    req.buf = reinterpret_cast<uint64_t>(header);
    req.size = sizeof(header);

    if (ioctl(fd, IOCTL_READ_MEM, &req) != 0) {
        std::perror("ioctl IOCTL_READ_MEM");
        close(fd);
        return 4;
    }

    std::printf("PID %d | %s base: 0x%llx | ELF bytes: ",
                pid, mod, static_cast<unsigned long long>(base));
    for (int i = 0; i < 8; ++i) {
        std::printf("%02x ", header[i]);
    }
    std::printf("\n");

    close(fd);
    return 0;
}
