#include <EGL/egl.h>
#include <GLES3/gl3.h>
#include <android/native_window.h>

#include "ANativeWindowCreator.h"

#include <atomic>
#include <cctype>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <string>
#include <sys/ioctl.h>
#include <thread>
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

struct Vertex2D {
    float x, y;
    float r, g, b, a;
};

struct PlayerCandidate {
    uint64_t actor;
    int32_t team;
    float hp;
    FVector pos;
    float fx, fy;
    float hx, hy;
    float depth_cm;
};

static std::atomic<bool> g_running{true};

static void on_signal(int) {
    g_running.store(false);
}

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

static uint64_t find_module_base(pid_t pid, const char* mod_name) {
    char path[64];
    std::snprintf(path, sizeof(path), "/proc/%d/maps", pid);
    FILE* fp = std::fopen(path, "r");
    if (!fp) return 0;

    char line[512];
    uint64_t base = 0;
    while (std::fgets(line, sizeof(line), fp)) {
        if (std::strstr(line, mod_name)) {
            unsigned long s = 0;
            if (std::sscanf(line, "%lx-", &s) == 1) {
                base = static_cast<uint64_t>(s);
                break;
            }
        }
    }
    std::fclose(fp);
    return base;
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
                            float out[16]) {
    auto off = [&](const char* k) -> uint64_t {
        auto it = cfg.find(k);
        return (it != cfg.end()) ? it->second : 0ULL;
    };
    uint64_t vp = off("VMatrixPtr");
    uint64_t vadd = off("VMatrixAdd");
    uint64_t vm = off("ViewMatrix");
    if (vp) {
        uint64_t v1 = 0;
        if (!mem.read(base + vp, v1) || !is_valid_ptr(v1)) return false;
        if (vm == 0) {
            return mem.read_raw(v1 + vadd, out, sizeof(float) * 16);
        }
        uint64_t v2 = 0;
        if (!mem.read(v1 + vadd, v2) || !is_valid_ptr(v2)) return false;
        return mem.read_raw(v2 + vm, out, sizeof(float) * 16);
    }
    if (vm) {
        return mem.read_raw(base + vm, out, sizeof(float) * 16);
    }
    return false;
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

class OverlayRenderer {
public:
    bool init(ANativeWindow* win, int width, int height) {
        width_ = width;
        height_ = height;

        display_ = eglGetDisplay(EGL_DEFAULT_DISPLAY);
        if (display_ == EGL_NO_DISPLAY) return false;
        if (!eglInitialize(display_, nullptr, nullptr)) return false;

        const EGLint cfg_attribs[] = {
            EGL_RENDERABLE_TYPE, EGL_OPENGL_ES3_BIT,
            EGL_SURFACE_TYPE, EGL_WINDOW_BIT,
            EGL_RED_SIZE, 8,
            EGL_GREEN_SIZE, 8,
            EGL_BLUE_SIZE, 8,
            EGL_ALPHA_SIZE, 8,
            EGL_NONE
        };
        EGLConfig cfg = nullptr;
        EGLint num_cfg = 0;
        if (!eglChooseConfig(display_, cfg_attribs, &cfg, 1, &num_cfg) || num_cfg < 1) {
            return false;
        }

        const EGLint ctx_attribs[] = {EGL_CONTEXT_CLIENT_VERSION, 3, EGL_NONE};
        context_ = eglCreateContext(display_, cfg, EGL_NO_CONTEXT, ctx_attribs);
        if (context_ == EGL_NO_CONTEXT) return false;

        surface_ = eglCreateWindowSurface(display_, cfg, win, nullptr);
        if (surface_ == EGL_NO_SURFACE) return false;

        if (!eglMakeCurrent(display_, surface_, surface_, context_)) return false;
        eglSwapInterval(display_, 1);

        static const char* vs_src =
            "#version 300 es\n"
            "layout(location=0) in vec2 aPos;\n"
            "layout(location=1) in vec4 aCol;\n"
            "uniform vec2 uScreen;\n"
            "out vec4 vCol;\n"
            "void main() {\n"
            "  vec2 ndc = vec2((aPos.x / uScreen.x) * 2.0 - 1.0,\n"
            "                  1.0 - (aPos.y / uScreen.y) * 2.0);\n"
            "  gl_Position = vec4(ndc, 0.0, 1.0);\n"
            "  vCol = aCol;\n"
            "}\n";

        static const char* fs_src =
            "#version 300 es\n"
            "precision mediump float;\n"
            "in vec4 vCol;\n"
            "out vec4 FragColor;\n"
            "void main() { FragColor = vCol; }\n";

        GLuint vs = compile_shader(GL_VERTEX_SHADER, vs_src);
        GLuint fs = compile_shader(GL_FRAGMENT_SHADER, fs_src);
        if (!vs || !fs) return false;

        prog_ = glCreateProgram();
        glAttachShader(prog_, vs);
        glAttachShader(prog_, fs);
        glLinkProgram(prog_);
        glDeleteShader(vs);
        glDeleteShader(fs);

        GLint linked = 0;
        glGetProgramiv(prog_, GL_LINK_STATUS, &linked);
        if (!linked) return false;

        u_screen_ = glGetUniformLocation(prog_, "uScreen");
        glGenVertexArrays(1, &vao_);
        glGenBuffers(1, &vbo_);
        glBindVertexArray(vao_);
        glBindBuffer(GL_ARRAY_BUFFER, vbo_);
        glEnableVertexAttribArray(0);
        glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, sizeof(Vertex2D), reinterpret_cast<void*>(0));
        glEnableVertexAttribArray(1);
        glVertexAttribPointer(1, 4, GL_FLOAT, GL_FALSE, sizeof(Vertex2D), reinterpret_cast<void*>(sizeof(float) * 2));
        glBindVertexArray(0);

        glViewport(0, 0, width_, height_);
        glEnable(GL_BLEND);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        return true;
    }

    void begin_frame() {
        tris_.clear();
        lines_.clear();
        glClearColor(0.0f, 0.0f, 0.0f, 0.0f);
        glClear(GL_COLOR_BUFFER_BIT);
    }

    void add_line(float x1, float y1, float x2, float y2, float r, float g, float b, float a) {
        lines_.push_back({x1, y1, r, g, b, a});
        lines_.push_back({x2, y2, r, g, b, a});
    }

    void add_rect_filled(float x, float y, float w, float h, float r, float g, float b, float a) {
        Vertex2D v0{x, y, r, g, b, a};
        Vertex2D v1{x + w, y, r, g, b, a};
        Vertex2D v2{x + w, y + h, r, g, b, a};
        Vertex2D v3{x, y + h, r, g, b, a};
        tris_.push_back(v0); tris_.push_back(v1); tris_.push_back(v2);
        tris_.push_back(v0); tris_.push_back(v2); tris_.push_back(v3);
    }

    void add_corner_box(float x, float y, float w, float h, float r, float g, float b, float a) {
        float cw = w * 0.28f;
        float ch = h * 0.22f;
        add_line(x, y, x + cw, y, r, g, b, a);
        add_line(x, y, x, y + ch, r, g, b, a);
        add_line(x + w, y, x + w - cw, y, r, g, b, a);
        add_line(x + w, y, x + w, y + ch, r, g, b, a);
        add_line(x, y + h, x + cw, y + h, r, g, b, a);
        add_line(x, y + h, x, y + h - ch, r, g, b, a);
        add_line(x + w, y + h, x + w - cw, y + h, r, g, b, a);
        add_line(x + w, y + h, x + w, y + h - ch, r, g, b, a);
    }

    void end_frame() {
        glUseProgram(prog_);
        glUniform2f(u_screen_, static_cast<float>(width_), static_cast<float>(height_));
        glBindVertexArray(vao_);
        glBindBuffer(GL_ARRAY_BUFFER, vbo_);

        if (!tris_.empty()) {
            glBufferData(GL_ARRAY_BUFFER,
                         static_cast<GLsizeiptr>(tris_.size() * sizeof(Vertex2D)),
                         tris_.data(), GL_STREAM_DRAW);
            glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(tris_.size()));
        }

        if (!lines_.empty()) {
            glLineWidth(2.5f);
            glBufferData(GL_ARRAY_BUFFER,
                         static_cast<GLsizeiptr>(lines_.size() * sizeof(Vertex2D)),
                         lines_.data(), GL_STREAM_DRAW);
            glDrawArrays(GL_LINES, 0, static_cast<GLsizei>(lines_.size()));
        }

        glBindVertexArray(0);
        eglSwapBuffers(display_, surface_);
    }

    void shutdown() {
        if (vbo_) { glDeleteBuffers(1, &vbo_); vbo_ = 0; }
        if (vao_) { glDeleteVertexArrays(1, &vao_); vao_ = 0; }
        if (prog_) { glDeleteProgram(prog_); prog_ = 0; }
        if (display_ != EGL_NO_DISPLAY) {
            eglMakeCurrent(display_, EGL_NO_SURFACE, EGL_NO_SURFACE, EGL_NO_CONTEXT);
            if (surface_ != EGL_NO_SURFACE) eglDestroySurface(display_, surface_);
            if (context_ != EGL_NO_CONTEXT) eglDestroyContext(display_, context_);
            eglTerminate(display_);
            display_ = EGL_NO_DISPLAY;
        }
    }

private:
    static GLuint compile_shader(GLenum type, const char* src) {
        GLuint s = glCreateShader(type);
        glShaderSource(s, 1, &src, nullptr);
        glCompileShader(s);
        GLint ok = 0;
        glGetShaderiv(s, GL_COMPILE_STATUS, &ok);
        if (!ok) {
            glDeleteShader(s);
            return 0;
        }
        return s;
    }

    int width_ = 0;
    int height_ = 0;
    EGLDisplay display_ = EGL_NO_DISPLAY;
    EGLSurface surface_ = EGL_NO_SURFACE;
    EGLContext context_ = EGL_NO_CONTEXT;
    GLuint prog_ = 0;
    GLuint vao_ = 0;
    GLuint vbo_ = 0;
    GLint u_screen_ = -1;
    std::vector<Vertex2D> tris_;
    std::vector<Vertex2D> lines_;
};

int main(int argc, char** argv) {
    bool test_mode = false;
    bool training_mode = false;
    bool hide_capture = false;
    int width = 2560;
    int height = 1600;
    int duration_sec = 15;
    pid_t pid = 0;
    const char* cfg_path = "/data/local/tmp/offsets.cfg";

    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--test") == 0) {
            test_mode = true;
        } else if (std::strcmp(argv[i], "--training") == 0) {
            training_mode = true;
        } else if (std::strcmp(argv[i], "--hide-capture") == 0) {
            hide_capture = true;
        } else if (std::strcmp(argv[i], "--w") == 0 && i + 1 < argc) {
            width = std::atoi(argv[++i]);
        } else if (std::strcmp(argv[i], "--h") == 0 && i + 1 < argc) {
            height = std::atoi(argv[++i]);
        } else if (std::strcmp(argv[i], "--sec") == 0 && i + 1 < argc) {
            duration_sec = std::atoi(argv[++i]);
        } else if (std::strcmp(argv[i], "--cfg") == 0 && i + 1 < argc) {
            cfg_path = argv[++i];
        } else if (argv[i][0] != '-') {
            pid = static_cast<pid_t>(std::atoi(argv[i]));
        }
    }

    if (!test_mode && pid <= 0) {
        std::fprintf(stderr,
                     "Usage:\n"
                     "  %s --test [--w 2560 --h 1600 --sec 15]\n"
                     "  %s <pid> [--cfg /data/local/tmp/offsets.cfg --w 2560 --h 1600 --training --hide-capture]\n",
                     argv[0], argv[0]);
        return 1;
    }

    std::signal(SIGINT, on_signal);
    std::signal(SIGTERM, on_signal);

    ANativeWindow* win = android::ANativeWindowCreator::Create("hw_ui_layer", width, height, hide_capture);
    if (!win) {
        std::fprintf(stderr, "[!] ANativeWindowCreator::Create failed on %dx%d\n", width, height);
        return 2;
    }

    OverlayRenderer gfx;
    if (!gfx.init(win, width, height)) {
        std::fprintf(stderr, "[!] EGL/GLES3 init failed\n");
        android::ANativeWindowCreator::Destroy(win);
        android::ANativeWindowCreator::Cleanup();
        return 3;
    }

    int mem_fd = -1;
    uint64_t ue4_base = 0;
    std::unordered_map<std::string, uint64_t> cfg;
    if (!test_mode) {
        ue4_base = find_module_base(pid, "libUE4.so");
        cfg = load_offsets(cfg_path);
        mem_fd = open(DEV_PATH, O_RDWR);
        if (!ue4_base || cfg.empty() || mem_fd < 0) {
            std::fprintf(stderr, "[!] Init failed (ue4=0x%llx cfg=%zu fd=%d)\n",
                         static_cast<unsigned long long>(ue4_base), cfg.size(), mem_fd);
            if (mem_fd >= 0) close(mem_fd);
            gfx.shutdown();
            android::ANativeWindowCreator::Destroy(win);
            android::ANativeWindowCreator::Cleanup();
            return 4;
        }
    }

    auto off = [&](const char* k) -> uint64_t {
        auto it = cfg.find(k);
        return (it != cfg.end()) ? it->second : 0ULL;
    };

    auto t_start = std::chrono::steady_clock::now();
    int32_t local_team = -1;
    uint64_t frame = 0;
    std::vector<PlayerCandidate> players;
    players.reserve(64);

    while (g_running.load()) {
        auto t0 = std::chrono::steady_clock::now();
        if (test_mode) {
            auto elapsed = std::chrono::duration_cast<std::chrono::seconds>(t0 - t_start).count();
            if (duration_sec > 0 && elapsed >= duration_sec) break;
        }

        gfx.begin_frame();
        float sw = static_cast<float>(width);
        float sh = static_cast<float>(height);

        if (test_mode) {
            gfx.add_corner_box(40.0f, 40.0f, sw - 80.0f, sh - 80.0f, 0.0f, 1.0f, 0.75f, 0.9f);
        } else {
            MemClient mem(mem_fd, pid);
            float view_mat[16]{};
            uint64_t gworld = resolve_gworld(mem, ue4_base, cfg);
            uint64_t level = 0;
            bool vm_ok = resolve_vmatrix(mem, ue4_base, cfg, view_mat);

            int total_actors = 0;
            int hp_ok = 0;
            int team_ok = 0;
            int w2s_ok = 0;
            int drawn = 0;
            players.clear();

            if (vm_ok && gworld &&
                mem.read(gworld + off("PersistentLevel"), level) && is_valid_ptr(level)) {
                struct TArrayHeader { uint64_t data; int32_t count; int32_t max; } arr{};
                if (mem.read(level + off("Actors"), arr) && is_valid_ptr(arr.data) &&
                    arr.count > 0 && arr.count <= 4096) {
                    total_actors = arr.count;
                    if (arr.count < 10) local_team = -1;

                    int cap = (arr.count > 1024) ? 1024 : arr.count;
                    std::vector<uint64_t> actors(static_cast<size_t>(cap), 0);
                    if (mem.read_raw(arr.data, actors.data(), actors.size() * sizeof(uint64_t))) {
                        uint64_t off_root = off("RootComponent");
                        uint64_t off_loc = off("RelativeLocation");
                        uint64_t off_hp = off("Health");
                        uint64_t off_team = off("TeamID");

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

                            if (!std::isfinite(hp) || hp < 1.5f || hp > 150.0f) continue;
                            ++hp_ok;

                            bool valid_team = (team >= 1 && team <= 10000);
                            if (training_mode && (team == -1 || team == 0)) valid_team = true;
                            if (!valid_team) continue;
                            ++team_ok;

                            FVector loc{0, 0, 0};
                            if (!mem.read(root + off_loc, loc)) continue;
                            if (!std::isfinite(loc.x) || !std::isfinite(loc.y) || !std::isfinite(loc.z)) continue;
                            if (std::fabs(loc.x) < 1.0f && std::fabs(loc.y) < 1.0f) continue;

                            FVector feet{loc.x, loc.y, loc.z - 88.0f};
                            FVector head{loc.x, loc.y, loc.z + 88.0f};

                            float fx = 0, fy = 0, hx = 0, hy = 0, fw = 0, hw = 0;
                            if (!world_to_screen(view_mat, feet, sw, sh, fx, fy, fw)) continue;
                            if (!world_to_screen(view_mat, head, sw, sh, hx, hy, hw)) continue;
                            if (fw > 45000.0f) continue;
                            ++w2s_ok;

                            players.push_back({a, team, hp, loc, fx, fy, hx, hy, fw});
                        }

                        uint64_t local_actor = 0;
                        FVector local_pos{0, 0, 0};
                        bool has_local = false;
                        float best_self_dist = 500.0f;
                        for (const auto& p : players) {
                            if (p.team < 1) continue;
                            float cx = (p.hx + p.fx) * 0.5f;
                            if (p.depth_cm < best_self_dist && std::fabs(cx - sw * 0.5f) < sw * 0.16f) {
                                best_self_dist = p.depth_cm;
                                local_actor = p.actor;
                                local_team = p.team;
                                local_pos = p.pos;
                                has_local = true;
                            }
                        }

                        for (const auto& p : players) {
                            if (p.actor == local_actor) continue;
                            if (has_local) {
                                float dx = p.pos.x - local_pos.x;
                                float dy = p.pos.y - local_pos.y;
                                float dz = p.pos.z - local_pos.z;
                                if ((dx * dx + dy * dy + dz * dz) < (120.0f * 120.0f)) continue;
                            }
                            if (!training_mode && local_team > 0 && p.team == local_team) continue;

                            float bh = std::fabs(p.fy - p.hy);
                            if (!std::isfinite(bh) || bh < 10.0f || bh > sh * 0.85f) continue;
                            float bw = bh * 0.48f;
                            float bx = p.hx - bw * 0.5f;
                            float by = (p.hy < p.fy) ? p.hy : p.fy;

                            if (bx + bw < 0.0f || bx > sw || by + bh < 0.0f || by > sh) continue;

                            gfx.add_corner_box(bx, by, bw, bh, 1.0f, 0.25f, 0.25f, 0.95f);

                            float hp_frac = p.hp / 100.0f;
                            if (hp_frac > 1.0f) hp_frac = 1.0f;
                            if (hp_frac < 0.0f) hp_frac = 0.0f;
                            gfx.add_rect_filled(bx - 6.0f, by + bh * (1.0f - hp_frac),
                                                3.0f, bh * hp_frac,
                                                1.0f - hp_frac, hp_frac, 0.15f, 0.95f);
                            ++drawn;
                        }
                    }
                }
            }

            if ((frame % 120) == 0) {
                std::printf("[LIVE] actors=%d | hp_ok=%d | team_ok=%d | w2s_ok=%d | drawn=%d | local_team=%d\n",
                            total_actors, hp_ok, team_ok, w2s_ok, drawn, local_team);
                std::fflush(stdout);
            }

            if (!vm_ok || !gworld) {
                gfx.add_rect_filled(sw * 0.5f - 60.0f, 18.0f, 120.0f, 8.0f, 1.0f, 0.15f, 0.15f, 0.9f);
            } else if (drawn == 0) {
                gfx.add_rect_filled(sw * 0.5f - 60.0f, 18.0f, 120.0f, 8.0f, 1.0f, 0.85f, 0.1f, 0.9f);
            } else {
                gfx.add_rect_filled(sw * 0.5f - 60.0f, 18.0f, 120.0f, 8.0f, 0.1f, 0.95f, 0.35f, 0.9f);
            }
        }

        gfx.end_frame();
        ++frame;

        auto dt = std::chrono::steady_clock::now() - t0;
        constexpr auto kFrameTime = std::chrono::microseconds(16666);
        if (dt < kFrameTime) {
            std::this_thread::sleep_for(kFrameTime - dt);
        }
    }

    if (mem_fd >= 0) close(mem_fd);
    gfx.shutdown();
    android::ANativeWindowCreator::Destroy(win);
    android::ANativeWindowCreator::Cleanup();
    return 0;
}
