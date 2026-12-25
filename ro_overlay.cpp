#include <EGL/egl.h>
#include <GLES3/gl3.h>
#include <android/native_window.h>
#include <sys/uio.h>

#include "ANativeWindowCreator.h"

#include <algorithm>
#include <atomic>
#include <cctype>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <thread>
#include <unistd.h>
#include <unordered_map>
#include <vector>

#define MAX_SINGLE_READ 65536U
#define MAX_IOV_BATCH   96U

struct FVector {
    float x, y, z;
};

struct Vertex2D {
    float x, y;
    float r, g, b, a;
};

struct BatchItem {
    uint64_t addr;
    void* dst;
    size_t size;
};

struct ActorMeta {
    uint64_t actor;
    uint64_t root;
    float hp;
    int32_t team;
    bool is_bot;
};

struct PlayerCandidate {
    uint64_t actor;
    int32_t team;
    bool is_bot;
    float hp;
    FVector pos;
    bool on_screen;
    float fx, fy;
    float hx, hy;
    float clip_x, clip_y, clip_w;
    float depth_cm;
};

static std::atomic<bool> g_running{true};

static void on_signal(int) {
    g_running.store(false);
}

static inline bool is_valid_ptr(uint64_t p) {
    return p >= 0x100000000ULL && p < 0x0000800000000000ULL && ((p & 3ULL) == 0);
}

static inline bool is_player_team(int32_t t) {
    return t >= 1 && t <= 100000;
}

static inline bool is_bot_team(int32_t t) {
    return t >= 100000000 && t <= 105000000;
}

class ProcMemClient {
public:
    explicit ProcMemClient(pid_t pid) : pid_(pid) {}

    bool read_raw(uint64_t addr, void* out, size_t size) const {
        if (!out || size == 0 || pid_ <= 0) return false;
        auto* dst = static_cast<uint8_t*>(out);
        size_t done = 0;

        while (done < size) {
            size_t chunk = size - done;
            if (chunk > MAX_SINGLE_READ) chunk = MAX_SINGLE_READ;

            struct iovec local_iov{};
            struct iovec remote_iov{};
            local_iov.iov_base = dst + done;
            local_iov.iov_len = chunk;
            remote_iov.iov_base = reinterpret_cast<void*>(static_cast<uintptr_t>(addr + done));
            remote_iov.iov_len = chunk;

            ssize_t n = process_vm_readv(pid_, &local_iov, 1, &remote_iov, 1, 0);
            if (n <= 0) return false;
            done += static_cast<size_t>(n);
        }
        return true;
    }

    template <typename T>
    bool read(uint64_t addr, T& out) const {
        return read_raw(addr, &out, sizeof(T));
    }

    /* Batched multi-vector read: up to MAX_IOV_BATCH items per syscall */
    void read_batch(const std::vector<BatchItem>& items) const {
        if (items.empty() || pid_ <= 0) return;

        struct iovec local_iov[MAX_IOV_BATCH];
        struct iovec remote_iov[MAX_IOV_BATCH];

        size_t idx = 0;
        while (idx < items.size()) {
            size_t count = items.size() - idx;
            if (count > MAX_IOV_BATCH) count = MAX_IOV_BATCH;

            size_t expected = 0;
            for (size_t i = 0; i < count; ++i) {
                const auto& it = items[idx + i];
                local_iov[i].iov_base = it.dst;
                local_iov[i].iov_len = it.size;
                remote_iov[i].iov_base = reinterpret_cast<void*>(static_cast<uintptr_t>(it.addr));
                remote_iov[i].iov_len = it.size;
                expected += it.size;
            }

            ssize_t n = process_vm_readv(pid_, local_iov, static_cast<unsigned long>(count),
                                         remote_iov, static_cast<unsigned long>(count), 0);
            if (n != static_cast<ssize_t>(expected)) {
                size_t covered = (n > 0) ? static_cast<size_t>(n) : 0;
                size_t offset = 0;
                for (size_t i = 0; i < count; ++i) {
                    const auto& it = items[idx + i];
                    if (offset + it.size > covered) {
                        if (!read_raw(it.addr, it.dst, it.size)) {
                            std::memset(it.dst, 0, it.size);
                        }
                    }
                    offset += it.size;
                }
            }
            idx += count;
        }
    }

private:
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

static uint64_t resolve_gworld(const ProcMemClient& mem, uint64_t base,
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

static bool resolve_vmatrix(const ProcMemClient& mem, uint64_t base,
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

static void project_clip(const float m[16], const FVector& wpos,
                         float& cx, float& cy, float& cw) {
    cx = wpos.x * m[0] + wpos.y * m[4] + wpos.z * m[8] + m[12];
    cy = wpos.x * m[1] + wpos.y * m[5] + wpos.z * m[9] + m[13];
    cw = wpos.x * m[3] + wpos.y * m[7] + wpos.z * m[11] + m[15];
}

static bool world_to_screen(const float m[16], const FVector& wpos,
                            float sw, float sh, float& sx, float& sy, float& out_w) {
    float x = 0, y = 0, w = 0;
    project_clip(m, wpos, x, y, w);
    if (!std::isfinite(w) || w < 10.0f) return false;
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

    void add_tri_filled(float x1, float y1, float x2, float y2, float x3, float y3,
                        float r, float g, float b, float a) {
        tris_.push_back({x1, y1, r, g, b, a});
        tris_.push_back({x2, y2, r, g, b, a});
        tris_.push_back({x3, y3, r, g, b, a});
    }

    void add_corner_box(float x, float y, float w, float h, float r, float g, float b, float a) {
        float cw = w * 0.26f;
        float ch = h * 0.20f;
        add_line(x, y, x + cw, y, r, g, b, a);
        add_line(x, y, x, y + ch, r, g, b, a);
        add_line(x + w, y, x + w - cw, y, r, g, b, a);
        add_line(x + w, y, x + w, y + ch, r, g, b, a);
        add_line(x, y + h, x + cw, y + h, r, g, b, a);
        add_line(x, y + h, x, y + h - ch, r, g, b, a);
        add_line(x + w, y + h, x + w - cw, y + h, r, g, b, a);
        add_line(x + w, y + h, x + w, y + h - ch, r, g, b, a);
    }

    void add_digit(int d, float x, float y, float w, float h, float r, float g, float b, float a) {
        static const uint8_t kSeg[10] = {
            0x3F, 0x06, 0x5B, 0x4F, 0x66, 0x6D, 0x7D, 0x07, 0x7F, 0x6F
        };
        if (d < 0 || d > 9) return;
        uint8_t m = kSeg[d];
        float hm = y + h * 0.5f;
        if (m & 0x01) add_line(x, y, x + w, y, r, g, b, a);
        if (m & 0x02) add_line(x + w, y, x + w, hm, r, g, b, a);
        if (m & 0x04) add_line(x + w, hm, x + w, y + h, r, g, b, a);
        if (m & 0x08) add_line(x, y + h, x + w, y + h, r, g, b, a);
        if (m & 0x10) add_line(x, hm, x, y + h, r, g, b, a);
        if (m & 0x20) add_line(x, y, x, hm, r, g, b, a);
        if (m & 0x40) add_line(x, hm, x + w, hm, r, g, b, a);
    }

    void add_number_centered(int val, bool suffix_m, float cx, float y, float scale,
                             float r, float g, float b, float a) {
        char buf[16];
        std::snprintf(buf, sizeof(buf), "%d", val < 0 ? 0 : val);
        int len = static_cast<int>(std::strlen(buf));
        float dw = 8.0f * scale;
        float dh = 13.0f * scale;
        float gap = 4.0f * scale;
        float mw = suffix_m ? (10.0f * scale) : 0.0f;
        float total_w = len * dw + (len - 1) * gap + (suffix_m ? (gap + mw) : 0.0f);
        float x = cx - total_w * 0.5f;

        for (int i = 0; i < len; ++i) {
            add_digit(buf[i] - '0', x, y, dw, dh, r, g, b, a);
            x += dw + gap;
        }
        if (suffix_m) {
            float ty = y + dh * 0.38f;
            add_line(x, ty, x, y + dh, r, g, b, a);
            add_line(x + mw * 0.5f, ty, x + mw * 0.5f, y + dh, r, g, b, a);
            add_line(x + mw, ty, x + mw, y + dh, r, g, b, a);
            add_line(x, ty, x + mw, ty, r, g, b, a);
        }
    }

    void add_edge_arrow(float cx, float cy, float dx, float dy, float radius, float sz,
                        float r, float g, float b, float a) {
        float len = std::sqrt(dx * dx + dy * dy);
        if (len < 1e-4f) { dx = 0.0f; dy = 1.0f; }
        else { dx /= len; dy /= len; }

        float tx = cx + dx * radius;
        float ty = cy + dy * radius;
        float bx = tx - dx * sz;
        float by = ty - dy * sz;
        float px = -dy * (sz * 0.62f);
        float py = dx * (sz * 0.62f);
        add_tri_filled(tx, ty, bx + px, by + py, bx - px, by - py, r, g, b, a);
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
            glLineWidth(2.2f);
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
    bool debug_log = false;
    int width = 2560;
    int height = 1600;
    int duration_sec = 15;
    pid_t pid = 0;
    const char* cfg_path = "/data/local/tmp/offsets.cfg";

    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--test") == 0) {
            test_mode = true;
        } else if (std::strcmp(argv[i], "--debug") == 0) {
            debug_log = true;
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
                     "  %s <pid> [--cfg /data/local/tmp/offsets.cfg --w 2560 --h 1600 --debug]\n",
                     argv[0], argv[0]);
        return 1;
    }

    std::signal(SIGINT, on_signal);
    std::signal(SIGTERM, on_signal);

    /* Plain SurfaceFlinger overlay: skipScreenshot=false (no mirror/capture path) */
    ANativeWindow* win = android::ANativeWindowCreator::Create("hw_ui_layer", width, height, false);
    if (!win) return 2;

    OverlayRenderer gfx;
    if (!gfx.init(win, width, height)) {
        android::ANativeWindowCreator::Destroy(win);
        android::ANativeWindowCreator::Cleanup();
        return 3;
    }

    uint64_t ue4_base = 0;
    std::unordered_map<std::string, uint64_t> cfg;
    if (!test_mode) {
        ue4_base = find_module_base(pid, "libUE4.so");
        cfg = load_offsets(cfg_path);
        if (!ue4_base || cfg.empty()) {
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

    std::vector<uint64_t> actors;
    std::vector<uint64_t> valid_actors;
    std::vector<uint64_t> roots;
    std::vector<float> hps;
    std::vector<int32_t> teams;
    std::vector<BatchItem> batch;
    std::vector<ActorMeta> metas;
    std::vector<FVector> locs;
    std::vector<PlayerCandidate> players;

    actors.reserve(1024);
    valid_actors.reserve(1024);
    roots.reserve(1024);
    hps.reserve(1024);
    teams.reserve(1024);
    batch.reserve(3072);
    metas.reserve(64);
    locs.reserve(64);
    players.reserve(64);

    ProcMemClient mem(pid);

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
            gfx.add_number_centered(42, true, sw * 0.5f, sh * 0.5f + 40.0f, 1.4f, 1.0f, 1.0f, 1.0f, 0.95f);
        } else {
            float view_mat[16]{};
            uint64_t gworld = resolve_gworld(mem, ue4_base, cfg);
            uint64_t level = 0;
            bool vm_ok = resolve_vmatrix(mem, ue4_base, cfg, view_mat);

            int nearby_enemies = 0;
            float closest_m = 999.0f;
            players.clear();

            if (vm_ok && gworld &&
                mem.read(gworld + off("PersistentLevel"), level) && is_valid_ptr(level)) {
                struct TArrayHeader { uint64_t data; int32_t count; int32_t max; } arr{};
                if (mem.read(level + off("Actors"), arr) && is_valid_ptr(arr.data) &&
                    arr.count > 0 && arr.count <= 4096) {
                    if (arr.count < 60) local_team = -1;

                    int cap = (arr.count > 1024) ? 1024 : arr.count;
                    actors.assign(static_cast<size_t>(cap), 0);
                    if (mem.read_raw(arr.data, actors.data(), actors.size() * sizeof(uint64_t))) {
                        uint64_t off_root = off("RootComponent");
                        uint64_t off_loc = off("RelativeLocation");
                        uint64_t off_hp = off("Health");
                        uint64_t off_team = off("TeamID");

                        valid_actors.clear();
                        for (int i = 0; i < cap; ++i) {
                            if (is_valid_ptr(actors[static_cast<size_t>(i)])) {
                                valid_actors.push_back(actors[static_cast<size_t>(i)]);
                            }
                        }

                        size_t nv = valid_actors.size();
                        roots.assign(nv, 0);
                        hps.assign(nv, 0.0f);
                        teams.assign(nv, -999);
                        batch.clear();

                        for (size_t i = 0; i < nv; ++i) {
                            uint64_t a = valid_actors[i];
                            batch.push_back({a + off_root, &roots[i], sizeof(uint64_t)});
                            if (off_hp) batch.push_back({a + off_hp, &hps[i], sizeof(float)});
                            if (off_team) batch.push_back({a + off_team, &teams[i], sizeof(int32_t)});
                        }
                        mem.read_batch(batch);

                        metas.clear();
                        for (size_t i = 0; i < nv; ++i) {
                            if (!is_valid_ptr(roots[i])) continue;
                            float hp = hps[i];
                            if (!std::isfinite(hp) || hp < 1.5f || hp > 150.0f) continue;

                            int32_t team = teams[i];
                            bool bot = is_bot_team(team);
                            if (!is_player_team(team) && !bot) continue;

                            metas.push_back({valid_actors[i], roots[i], hp, team, bot});
                        }

                        if (!metas.empty()) {
                            locs.assign(metas.size(), FVector{0, 0, 0});
                            batch.clear();
                            for (size_t i = 0; i < metas.size(); ++i) {
                                batch.push_back({metas[i].root + off_loc, &locs[i], sizeof(FVector)});
                            }
                            mem.read_batch(batch);

                            for (size_t i = 0; i < metas.size(); ++i) {
                                const FVector& loc = locs[i];
                                if (!std::isfinite(loc.x) || !std::isfinite(loc.y) || !std::isfinite(loc.z)) continue;
                                if (std::fabs(loc.x) < 1.0f && std::fabs(loc.y) < 1.0f) continue;

                                FVector feet{loc.x, loc.y, loc.z - 88.0f};
                                FVector head{loc.x, loc.y, loc.z + 88.0f};

                                float cx = 0, cy = 0, cw = 0;
                                project_clip(view_mat, loc, cx, cy, cw);

                                float fx = 0, fy = 0, hx = 0, hy = 0, fw = 0, hw = 0;
                                bool on_scr = world_to_screen(view_mat, feet, sw, sh, fx, fy, fw) &&
                                              world_to_screen(view_mat, head, sw, sh, hx, hy, hw);

                                players.push_back({metas[i].actor, metas[i].team, metas[i].is_bot,
                                                   metas[i].hp, loc, on_scr, fx, fy, hx, hy,
                                                   cx, cy, cw, fw});
                            }
                        }

                        uint64_t local_actor = 0;
                        FVector local_pos{0, 0, 0};
                        bool has_local = false;
                        float best_self_dist = 480.0f;
                        for (const auto& p : players) {
                            if (p.is_bot || !p.on_screen) continue;
                            float mid_x = (p.hx + p.fx) * 0.5f;
                            if (p.depth_cm < best_self_dist && std::fabs(mid_x - sw * 0.5f) < sw * 0.22f) {
                                best_self_dist = p.depth_cm;
                                local_actor = p.actor;
                                local_team = p.team;
                                local_pos = p.pos;
                                has_local = true;
                            }
                        }

                        for (const auto& p : players) {
                            if (p.actor == local_actor) continue;
                            if (!p.is_bot && local_team > 0 && p.team == local_team) continue;

                            float dist_m = p.on_screen ? (p.depth_cm * 0.01f) : 999.0f;
                            if (has_local) {
                                float dx = p.pos.x - local_pos.x;
                                float dy = p.pos.y - local_pos.y;
                                float dz = p.pos.z - local_pos.z;
                                dist_m = std::sqrt(dx * dx + dy * dy + dz * dz) * 0.01f;
                            }
                            if (dist_m < 1.2f || dist_m > 380.0f) continue;

                            if (dist_m <= 250.0f) {
                                ++nearby_enemies;
                                if (dist_m < closest_m) closest_m = dist_m;
                            }

                            bool in_view = false;
                            if (p.on_screen) {
                                float bh = std::fabs(p.fy - p.hy);
                                float bw = bh * 0.48f;
                                float bx = p.hx - bw * 0.5f;
                                float by = (p.hy < p.fy) ? p.hy : p.fy;

                                if (std::isfinite(bh) && bh >= 8.0f && bh <= sh * 0.85f &&
                                    bx + bw >= 0.0f && bx <= sw && by + bh >= 0.0f && by <= sh) {
                                    in_view = true;

                                    float cr = 1.0f, cg = 0.22f, cb = 0.22f, ca = 0.92f;
                                    if (p.is_bot) {
                                        cr = 0.0f; cg = 0.90f; cb = 1.0f; ca = 0.85f;
                                    } else if (dist_m > 120.0f) {
                                        cr = 1.0f; cg = 0.90f; cb = 0.35f; ca = 0.65f;
                                    } else if (dist_m > 35.0f) {
                                        cr = 1.0f; cg = 0.58f; cb = 0.15f; ca = 0.85f;
                                    }

                                    gfx.add_corner_box(bx, by, bw, bh, cr, cg, cb, ca);

                                    if (!p.is_bot && dist_m <= 35.0f) {
                                        gfx.add_line(sw * 0.5f, 54.0f, p.hx, by, 1.0f, 0.25f, 0.25f, 0.45f);
                                    }

                                    float hp_frac = std::clamp(p.hp / 100.0f, 0.0f, 1.0f);
                                    gfx.add_rect_filled(bx - 6.0f, by, 3.0f, bh, 0.0f, 0.0f, 0.0f, 0.40f);
                                    gfx.add_rect_filled(bx - 6.0f, by + bh * (1.0f - hp_frac),
                                                        3.0f, bh * hp_frac,
                                                        1.0f - hp_frac, hp_frac, 0.15f, 0.92f);

                                    if (dist_m <= 250.0f) {
                                        float txt_scale = (dist_m < 60.0f) ? 1.05f : 0.85f;
                                        gfx.add_number_centered(static_cast<int>(dist_m + 0.5f), true,
                                                                bx + bw * 0.5f, by + bh + 6.0f,
                                                                txt_scale, 1.0f, 1.0f, 1.0f, 0.88f);
                                    }
                                }
                            }

                            if (!in_view && dist_m <= 40.0f && std::isfinite(p.clip_x) && std::isfinite(p.clip_y)) {
                                float adx = p.clip_x;
                                float ady = -p.clip_y;
                                if (p.clip_w <= 0.0f && ady < 0.0f) ady = -ady;
                                float ar = p.is_bot ? 0.0f : 1.0f;
                                float ag = p.is_bot ? 0.90f : 0.20f;
                                float ab = p.is_bot ? 1.0f : 0.20f;
                                gfx.add_edge_arrow(sw * 0.5f, sh * 0.5f, adx, ady, 230.0f, 22.0f, ar, ag, ab, 0.85f);
                            }
                        }
                    }
                }
            }

            if (nearby_enemies > 0) {
                float pw = 68.0f;
                float ph = 30.0f;
                float px = sw * 0.5f - pw * 0.5f;
                float py = 18.0f;
                float pr = 1.0f, pg = 1.0f, pb = 1.0f;
                if (closest_m <= 35.0f) { pr = 1.0f; pg = 0.25f; pb = 0.25f; }
                else if (closest_m <= 100.0f) { pr = 1.0f; pg = 0.70f; pb = 0.20f; }

                gfx.add_rect_filled(px, py, pw, ph, 0.05f, 0.05f, 0.08f, 0.55f);
                gfx.add_line(px, py + ph, px + pw, py + ph, pr, pg, pb, 0.90f);
                gfx.add_number_centered(nearby_enemies, false, sw * 0.5f, py + 7.0f, 1.15f, pr, pg, pb, 0.95f);
            }

            if (debug_log && (frame % 120) == 0) {
                std::printf("[SMART] nearby=%d | closest=%.1fm | local_team=%d\n",
                            nearby_enemies, closest_m, local_team);
                std::fflush(stdout);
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

    gfx.shutdown();
    android::ANativeWindowCreator::Destroy(win);
    android::ANativeWindowCreator::Cleanup();
    return 0;
}
