#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <sys/ioctl.h>
#include <unistd.h>

#define DEV_PATH "/dev/hw_mm_ctl"

struct ro_copy_req {
    int32_t pid;
    uint32_t _pad;
    uint64_t addr;
    uint64_t buf;
    uint64_t size;
};

struct ro_batch_item {
    uint64_t addr;
    uint64_t buf;
    uint64_t size;
};

struct ro_batch_req {
    int32_t pid;
    uint32_t count;
    uint64_t items;
};

#define IOCTL_READ_MEM       _IOWR('S', 0x44, struct ro_copy_req)
#define IOCTL_READ_MEM_BATCH _IOWR('S', 0x45, struct ro_batch_req)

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
        std::perror("open " DEV_PATH);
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

    uint8_t b1[4] = {0};
    uint8_t b2[4] = {0};
    ro_batch_item items[2]{
        {base, reinterpret_cast<uint64_t>(b1), sizeof(b1)},
        {base + 4, reinterpret_cast<uint64_t>(b2), sizeof(b2)},
    };
    ro_batch_req breq{};
    breq.pid = pid;
    breq.count = 2;
    breq.items = reinterpret_cast<uint64_t>(items);

    int batch_ok = (ioctl(fd, IOCTL_READ_MEM_BATCH, &breq) == 0);

    std::printf("PID %d | %s base: 0x%llx | ELF: ",
                pid, mod, static_cast<unsigned long long>(base));
    for (int i = 0; i < 8; ++i) {
        std::printf("%02x ", header[i]);
    }
    std::printf("| batch: %s\n", batch_ok ? "OK" : "FAIL");

    close(fd);
    return batch_ok ? 0 : 5;
}
