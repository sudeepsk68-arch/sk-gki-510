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

static bool is_valid_vmatrix(const float m[16]) {
    for (int i = 0; i < 16; ++i) {
        if (!std::isfinite(m[i])) return false;
    }
    float len2 = m[3] * m[3] + m[7] * m[7] + m[11] * m[11];
    if (len2 < 0.90f || len2 > 1.10f) return false;
    if (std::fabs(m[15]) < 1.0f || std::fabs(m[15]) > 1e7f) return false;
    float xy = std::fabs(m[0]) + std::fabs(m[1]) + std::fabs(m[4]) + std::fabs(m[5]);
    return xy > 0.1f && xy < 20.0f;
}

static bool world_to_screen(const float m[16], const FVector& wpos,
                            float sw, float sh, float& sx, float& sy, float& out_w) {
    float w = wpos.x * m[3] + wpos.y * m[7] + wpos.z * m[11] + m[15];
    if (!std::isfinite(w) || w < 10.0f) return false;
    float x = wpos.x * m[0] + wpos.y * m[4] + wpos.z * m[8] + m[12];
    float y = wpos.x * m[1] + wpos.y * m[5] + wpos.z * m[9] + m[13];
    float inv_w = 1.0f / w;
    sx = (sw * 0.5f) * (1.0f + x * inv_w);
    sy = (sh * 0.5f) * (1.0f - y * inv_w);
    out_w = w;
    return std::isfinite(sx) && std::isfinite(sy);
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
        while (k_end >= p && std::isspace(static_cast<unsigned char>(*k_end))) *k_end-- = '\0';
        char* v = eq + 1;
        while (*v && std::isspace(static_cast<unsigned char>(*v))) ++v;
        map[std::string(p)] = std::strtoull(v, nullptr, 0);
    }
    std::fclose(fp);
    return map;
}

static uint64_t resolve_gworld(const MemClient& mem, uint64_t base,
                               const std::unordered_map<std::string, uint64_t>& cfg) {
    auto off = [&](const char* k) -> uint64_t {
        auto it = cfg.find(k);
        return (it != cfg.end()) ? it->second : 0ULL;
    };
    uint64_t ptr_off = off("GWorldPtr");
    if (ptr_off) {
        uint64_t tmp = 0, gw = 0;
        if (!mem.read(base + ptr_off, tmp) || !is_valid_ptr(tmp)) return 0;
        if (!mem.read(tmp - off("GWorldSub"), gw) || !is_valid_ptr(gw)) return 0;
        return gw;
    }
    uint64_t direct = off("GWorld");
    if (direct) {
        uint64_t gw = 0;
        if (mem.read(base + direct, gw) && is_valid_ptr(gw)) return gw;
    }
    return 0;
}

static bool resolve_vmatrix(const MemClient& mem, uint64_t base,
                            const std::unordered_map<std::string, uint64_t>& cfg,
                            float mat[16]) {
    auto off = [&](const char* k) -> uint64_t {
        auto it = cfg.find(k);
        return (it != cfg.end()) ? it->second : 0ULL;
    };
    uint64_t vp = off("VMatrixPtr");
    uint64_t vadd = off("VMatrixAdd");
    uint64_t vm = off("ViewMatrix");
    if (!vp) return false;

    uint64_t v1 = 0, v2 = 0;
    if (!mem.read(base + vp, v1) || !is_valid_ptr(v1)) return false;
    if (vm == 0) {
        return mem.read_raw(v1 + vadd, mat, sizeof(float) * 16) && is_valid_vmatrix(mat);
    }
    if (!mem.read(v1 + vadd, v2) || !is_valid_ptr(v2)) return false;
    return mem.read_raw(v2 + vm, mat, sizeof(float) * 16) && is_valid_vmatrix(mat);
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

    float mat[16]{};
    bool vm_ok = resolve_vmatrix(mem, base, cfg, mat);
    std::printf("ViewMatrix: %s\n", vm_ok ? "OK" : "INVALID");

    uint64_t gworld_ptr = resolve_gworld(mem, base, cfg);
    if (!gworld_ptr) {
        std::fprintf(stderr, "GWorld invalid\n");
        return 4;
    }

    uint64_t level = 0;
    if (!mem.read(gworld_ptr + off("PersistentLevel"), level) || !is_valid_ptr(level)) {
        std::fprintf(stderr, "PersistentLevel invalid\n");
        return 5;
    }

    struct TArrayHeader { uint64_t data; int32_t count; int32_t max; } arr{};
    if (!mem.read(level + off("Actors"), arr) || !is_valid_ptr(arr.data) ||
        arr.count <= 0 || arr.count > 4096) {
        std::fprintf(stderr, "Actor TArray invalid (count=%d)\n", arr.count);
        return 6;
    }

    std::printf("GWorld=0x%llx | Level=0x%llx | Actors=%d\n",
                static_cast<unsigned long long>(gworld_ptr),
                static_cast<unsigned long long>(level),
                arr.count);

    int cap = (arr.count > 1024) ? 1024 : arr.count;
    std::vector<uint64_t> actors(static_cast<size_t>(cap), 0);
    if (!mem.read_raw(arr.data, actors.data(), actors.size() * sizeof(uint64_t))) {
        std::fprintf(stderr, "Failed reading actor pointer array\n");
        return 7;
    }

    uint64_t off_root = off("RootComponent");
    uint64_t off_loc = off("RelativeLocation");
    uint64_t off_hp = off("Health");
    uint64_t off_team = off("TeamID");

    int found = 0;
    for (int i = 0; i < cap; ++i) {
        uint64_t a = actors[static_cast<size_t>(i)];
        if (!is_valid_ptr(a)) continue;

        uint64_t root = 0;
        float hp = 0.0f;
        int32_t team = -999;
        std::vector<ro_batch_item> batch;
        batch.push_back({a + off_root, reinterpret_cast<uint64_t>(&root), sizeof(root)});
        if (off_hp) batch.push_back({a + off_hp, reinterpret_cast<uint64_t>(&hp), sizeof(hp)});
        if (off_team) batch.push_back({a + off_team, reinterpret_cast<uint64_t>(&team), sizeof(team)});

        if (!mem.read_batch(batch) || !is_valid_ptr(root)) continue;
        if (!std::isfinite(hp) || hp < 1.5f || hp > 200.0f) continue;

        FVector loc{0, 0, 0};
        if (!mem.read(root + off_loc, loc)) continue;
        if (!std::isfinite(loc.x) || !std::isfinite(loc.y) || !std::isfinite(loc.z)) continue;
        if (std::fabs(loc.x) < 1.0f && std::fabs(loc.y) < 1.0f) continue;

        float sx = 0, sy = 0, sw_w = 0;
        bool on_scr = vm_ok && world_to_screen(mat, loc, 2560.0f, 1600.0f, sx, sy, sw_w);
        std::printf("  [%d] 0x%llx | Team=%d | HP=%.1f | Pos=(%.0f,%.0f,%.0f) | W2S=%s (%.0f,%.0f) d=%.1fm\n",
                    i, static_cast<unsigned long long>(a), team, hp,
                    loc.x, loc.y, loc.z,
                    on_scr ? "YES" : "NO", sx, sy, sw_w * 0.01f);
        ++found;
    }

    std::printf("Clean living actors found: %d (out of %d)\n", found, cap);
    return 0;
}

int main(int argc, char** argv) {
    if (argc < 3 || std::strcmp(argv[1], "--dump") != 0) {
        std::fprintf(stderr, "Usage: %s --dump <pid> [offsets.cfg]\n", argv[0]);
        return 1;
    }

    pid_t pid = static_cast<pid_t>(std::atoi(argv[2]));
    const char* cfg = (argc >= 4) ? argv[3] : "/data/local/tmp/offsets.cfg";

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
    int rc = run_dump(mem, regions.front().start, cfg);
    close(fd);
    return rc;
}
