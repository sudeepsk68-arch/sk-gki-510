#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <string>
#include <sys/ioctl.h>
#include <unistd.h>
#include <unordered_map>
#include <vector>

#define DEV_PATH "/dev/hw_mm_ctl"
#define MAX_SINGLE_READ 65536U
#define MAX_BATCH_ITEMS 64U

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

struct FVector {
    float x, y, z;
};

struct MemRegion {
    uint64_t start;
    uint64_t end;
    char perms[8];
};

static inline bool is_valid_ptr(uint64_t p) {
    return p >= 0x100000000ULL && p < 0x0000800000000000ULL && ((p & 3ULL) == 0);
}

class MemClient {
public:
    MemClient(int fd, pid_t pid) : fd_(fd), pid_(pid) {}

    bool read_raw(uint64_t addr, void* out, size_t size) const {
        if (!out || size == 0) return false;
        auto* dst = static_cast<uint8_t*>(out);
        size_t done = 0;
        while (done < size) {
            size_t chunk = size - done;
            if (chunk > MAX_SINGLE_READ) chunk = MAX_SINGLE_READ;

            ro_copy_req req{};
            req.pid = pid_;
            req.addr = addr + done;
            req.buf = reinterpret_cast<uint64_t>(dst + done);
            req.size = chunk;

            if (ioctl(fd_, IOCTL_READ_MEM, &req) != 0) return false;
            done += chunk;
        }
        return true;
    }

    template <typename T>
    bool read(uint64_t addr, T& out) const {
        return read_raw(addr, &out, sizeof(T));
    }

    bool read_batch(const std::vector<ro_batch_item>& items) const {
        size_t idx = 0;
        while (idx < items.size()) {
            size_t n = items.size() - idx;
            if (n > MAX_BATCH_ITEMS) n = MAX_BATCH_ITEMS;

            ro_batch_req breq{};
            breq.pid = pid_;
            breq.count = static_cast<uint32_t>(n);
            breq.items = reinterpret_cast<uint64_t>(items.data() + idx);

            if (ioctl(fd_, IOCTL_READ_MEM_BATCH, &breq) != 0) return false;
            idx += n;
        }
        return true;
    }

private:
    int fd_;
    pid_t pid_;
};

static std::vector<MemRegion> find_module_regions(pid_t pid, const char* mod_name) {
    std::vector<MemRegion> out;
    char path[64];
    std::snprintf(path, sizeof(path), "/proc/%d/maps", pid);
    FILE* fp = std::fopen(path, "r");
    if (!fp) return out;

    char line[512];
    while (std::fgets(line, sizeof(line), fp)) {
        if (!std::strstr(line, mod_name)) continue;
        unsigned long s = 0, e = 0;
        char perms[8] = {0};
        if (std::sscanf(line, "%lx-%lx %7s", &s, &e, perms) == 3) {
            if (perms[0] == 'r') {
                MemRegion r{};
                r.start = static_cast<uint64_t>(s);
                r.end = static_cast<uint64_t>(e);
                std::strncpy(r.perms, perms, sizeof(r.perms) - 1);
                out.push_back(r);
            }
        }
    }
    std::fclose(fp);
    return out;
}

static std::unordered_map<std::string, uint64_t> load_offsets(const char* cfg_path) {
    std::unordered_map<std::string, uint64_t> map;
    FILE* fp = std::fopen(cfg_path, "r");
    if (!fp) return map;

    char line[256];
    while (std::fgets(line, sizeof(line), fp)) {
        char* p = line;
        while (*p && std::isspace(static_cast<unsigned char>(*p))) ++p;
        if (*p == '\0' || *p == '#') continue;

        char* eq = std::strchr(p, '=');
        if (!eq) continue;
        *eq = '\0';

        char* k_end = eq - 1;
        while (k_end >= p && std::isspace(static_cast<unsigned char>(*k_end))) {
            *k_end-- = '\0';
        }

        char* v = eq + 1;
        while (*v && std::isspace(static_cast<unsigned char>(*v))) ++v;
        uint64_t val = std::strtoull(v, nullptr, 0);
        map[std::string(p)] = val;
    }
    std::fclose(fp);
    return map;
}

static bool parse_aob(const char* pat, std::vector<uint8_t>& bytes, std::vector<uint8_t>& mask) {
    const char* p = pat;
    while (*p) {
        while (*p && std::isspace(static_cast<unsigned char>(*p))) ++p;
        if (!*p) break;
        if (*p == '?') {
            bytes.push_back(0);
            mask.push_back(0);
            while (*p == '?') ++p;
        } else {
            char hex[3] = {p[0], p[1], '\0'};
            if (!std::isxdigit(static_cast<unsigned char>(hex[0])) ||
                !std::isxdigit(static_cast<unsigned char>(hex[1]))) {
                return false;
            }
            bytes.push_back(static_cast<uint8_t>(std::strtoul(hex, nullptr, 16)));
            mask.push_back(1);
            p += 2;
        }
    }
    return !bytes.empty();
}

static int run_scan(const MemClient& mem, const std::vector<MemRegion>& regions, const char* pattern) {
    std::vector<uint8_t> needle, mask;
    if (!parse_aob(pattern, needle, mask)) {
        std::fprintf(stderr, "Invalid AOB pattern\n");
        return 2;
    }

    uint64_t base = regions.front().start;
    std::vector<uint8_t> buf(MAX_SINGLE_READ);
    int hits = 0;

    for (const auto& r : regions) {
        if (r.perms[2] != 'x') continue;
        uint64_t cur = r.start;
        while (cur < r.end) {
            size_t to_read = static_cast<size_t>(r.end - cur);
            if (to_read > buf.size()) to_read = buf.size();
            if (mem.read_raw(cur, buf.data(), to_read)) {
                for (size_t i = 0; i + needle.size() <= to_read; ++i) {
                    bool ok = true;
                    for (size_t j = 0; j < needle.size(); ++j) {
                        if (mask[j] && buf[i + j] != needle[j]) {
                            ok = false;
                            break;
                        }
                    }
                    if (ok) {
                        uint64_t hit = cur + i;
                        std::printf("MATCH #%d: addr=0x%llx | libUE4+0x%llx\n",
                                    ++hits,
                                    static_cast<unsigned long long>(hit),
                                    static_cast<unsigned long long>(hit - base));
                        if (hits >= 16) return 0;
                    }
                }
            }
            if (to_read <= needle.size()) break;
            cur += (to_read - needle.size() + 1);
        }
    }
    if (hits == 0) std::printf("No matches found.\n");
    return 0;
}

static int run_dump(const MemClient& mem, uint64_t base, const char* cfg_path) {
    auto cfg = load_offsets(cfg_path);
    if (cfg.empty()) {
        std::fprintf(stderr, "Failed to load offsets from %s\n", cfg_path);
        return 3;
    }

    auto off = [&](const char* k) -> uint64_t {
        auto it = cfg.find(k);
        return (it != cfg.end()) ? it->second : 0ULL;
    };

    uint64_t gworld_ptr = 0;
    if (!mem.read(base + off("GWorld"), gworld_ptr) || !is_valid_ptr(gworld_ptr)) {
        std::fprintf(stderr, "GWorld invalid (base+0x%llx -> 0x%llx)\n",
                     static_cast<unsigned long long>(off("GWorld")),
                     static_cast<unsigned long long>(gworld_ptr));
        return 4;
    }

    uint64_t level = 0;
    if (!mem.read(gworld_ptr + off("PersistentLevel"), level) || !is_valid_ptr(level)) {
        std::fprintf(stderr, "PersistentLevel invalid (0x%llx)\n",
                     static_cast<unsigned long long>(level));
        return 5;
    }

    struct TArrayHeader {
        uint64_t data;
        int32_t count;
        int32_t max;
    } arr{};

    if (!mem.read(level + off("Actors"), arr) || !is_valid_ptr(arr.data) ||
        arr.count <= 0 || arr.count > 4096) {
        std::fprintf(stderr, "Actor TArray invalid (data=0x%llx count=%d)\n",
                     static_cast<unsigned long long>(arr.data), arr.count);
        return 6;
    }

    std::printf("GWorld=0x%llx | Level=0x%llx | Actors=%d\n",
                static_cast<unsigned long long>(gworld_ptr),
                static_cast<unsigned long long>(level),
                arr.count);

    int cap = (arr.count > 256) ? 256 : arr.count;
    std::vector<uint64_t> actors(static_cast<size_t>(cap), 0);
    if (!mem.read_raw(arr.data, actors.data(), actors.size() * sizeof(uint64_t))) {
        std::fprintf(stderr, "Failed reading actor pointer array\n");
        return 7;
    }

    uint64_t off_root = off("RootComponent");
    uint64_t off_loc = off("RelativeLocation");
    uint64_t off_hp = off("Health");
    uint64_t off_team = off("TeamID");

    int printed = 0;
    for (int i = 0; i < cap && printed < 20; ++i) {
        uint64_t a = actors[static_cast<size_t>(i)];
        if (!is_valid_ptr(a)) continue;

        uint64_t root = 0;
        float hp = 0.0f;
        int32_t team = -1;

        std::vector<ro_batch_item> batch;
        batch.push_back({a + off_root, reinterpret_cast<uint64_t>(&root), sizeof(root)});
        if (off_hp) batch.push_back({a + off_hp, reinterpret_cast<uint64_t>(&hp), sizeof(hp)});
        if (off_team) batch.push_back({a + off_team, reinterpret_cast<uint64_t>(&team), sizeof(team)});

        if (!mem.read_batch(batch)) continue;
        if (!is_valid_ptr(root) || hp <= 0.0f || hp > 200.0f) continue;

        FVector loc{0, 0, 0};
        if (!mem.read(root + off_loc, loc)) continue;

        std::printf("  Actor[%d] 0x%llx | Team=%d | HP=%.1f | Pos=(%.1f, %.1f, %.1f)\n",
                    i, static_cast<unsigned long long>(a), team, hp, loc.x, loc.y, loc.z);
        ++printed;
    }

    std::printf("Valid living actors printed: %d\n", printed);
    return 0;
}

int main(int argc, char** argv) {
    if (argc < 3) {
        std::fprintf(stderr,
                     "Usage:\n"
                     "  %s --scan <pid> \"<AOB hex pattern>\"\n"
                     "  %s --dump <pid> [offsets.cfg]\n",
                     argv[0], argv[0]);
        return 1;
    }

    const char* mode = argv[1];
    pid_t pid = static_cast<pid_t>(std::atoi(argv[2]));

    auto regions = find_module_regions(pid, "libUE4.so");
    if (regions.empty()) {
        std::fprintf(stderr, "libUE4.so not found in pid %d\n", pid);
        return 2;
    }

    int fd = open(DEV_PATH, O_RDWR);
    if (fd < 0) {
        std::perror("open " DEV_PATH);
        return 3;
    }

    MemClient mem(fd, pid);
    int rc = 0;
    if (std::strcmp(mode, "--scan") == 0) {
        if (argc < 4) {
            std::fprintf(stderr, "Missing AOB pattern\n");
            rc = 1;
        } else {
            rc = run_scan(mem, regions, argv[3]);
        }
    } else if (std::strcmp(mode, "--dump") == 0) {
        const char* cfg = (argc >= 4) ? argv[3] : "/data/local/tmp/offsets.cfg";
        rc = run_dump(mem, regions.front().start, cfg);
    } else {
        std::fprintf(stderr, "Unknown mode: %s\n", mode);
        rc = 1;
    }

    close(fd);
    return rc;
}
