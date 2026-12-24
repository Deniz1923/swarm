#include <SDL.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <deque>
#include <iomanip>
#include <iostream>
#include <memory>
#include <sstream>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "swarm/scenarios/scenarios.hpp"
#include "swarm/sim/swarm_engine.hpp"

namespace {

// ---------------------------------------------------------------------------
// 5x7 bitmap font atlas (no SDL_ttf / ImGui dependency).
// ---------------------------------------------------------------------------

using Glyph = std::array<std::uint8_t, 7>;

Glyph glyph_for(char raw) {
    const char c = static_cast<char>(raw >= 'a' && raw <= 'z' ? raw - 32 : raw);
    switch (c) {
        case 'A': return {0b01110, 0b10001, 0b10001, 0b11111, 0b10001, 0b10001, 0b10001};
        case 'B': return {0b11110, 0b10001, 0b10001, 0b11110, 0b10001, 0b10001, 0b11110};
        case 'C': return {0b01111, 0b10000, 0b10000, 0b10000, 0b10000, 0b10000, 0b01111};
        case 'D': return {0b11110, 0b10001, 0b10001, 0b10001, 0b10001, 0b10001, 0b11110};
        case 'E': return {0b11111, 0b10000, 0b10000, 0b11110, 0b10000, 0b10000, 0b11111};
        case 'F': return {0b11111, 0b10000, 0b10000, 0b11110, 0b10000, 0b10000, 0b10000};
        case 'G': return {0b01111, 0b10000, 0b10000, 0b10111, 0b10001, 0b10001, 0b01111};
        case 'H': return {0b10001, 0b10001, 0b10001, 0b11111, 0b10001, 0b10001, 0b10001};
        case 'I': return {0b11111, 0b00100, 0b00100, 0b00100, 0b00100, 0b00100, 0b11111};
        case 'J': return {0b00111, 0b00010, 0b00010, 0b00010, 0b00010, 0b10010, 0b01100};
        case 'K': return {0b10001, 0b10010, 0b10100, 0b11000, 0b10100, 0b10010, 0b10001};
        case 'L': return {0b10000, 0b10000, 0b10000, 0b10000, 0b10000, 0b10000, 0b11111};
        case 'M': return {0b10001, 0b11011, 0b10101, 0b10101, 0b10001, 0b10001, 0b10001};
        case 'N': return {0b10001, 0b11001, 0b10101, 0b10011, 0b10001, 0b10001, 0b10001};
        case 'O': return {0b01110, 0b10001, 0b10001, 0b10001, 0b10001, 0b10001, 0b01110};
        case 'P': return {0b11110, 0b10001, 0b10001, 0b11110, 0b10000, 0b10000, 0b10000};
        case 'Q': return {0b01110, 0b10001, 0b10001, 0b10001, 0b10101, 0b10010, 0b01101};
        case 'R': return {0b11110, 0b10001, 0b10001, 0b11110, 0b10100, 0b10010, 0b10001};
        case 'S': return {0b01111, 0b10000, 0b10000, 0b01110, 0b00001, 0b00001, 0b11110};
        case 'T': return {0b11111, 0b00100, 0b00100, 0b00100, 0b00100, 0b00100, 0b00100};
        case 'U': return {0b10001, 0b10001, 0b10001, 0b10001, 0b10001, 0b10001, 0b01110};
        case 'V': return {0b10001, 0b10001, 0b10001, 0b10001, 0b10001, 0b01010, 0b00100};
        case 'W': return {0b10001, 0b10001, 0b10001, 0b10101, 0b10101, 0b10101, 0b01010};
        case 'X': return {0b10001, 0b10001, 0b01010, 0b00100, 0b01010, 0b10001, 0b10001};
        case 'Y': return {0b10001, 0b10001, 0b01010, 0b00100, 0b00100, 0b00100, 0b00100};
        case 'Z': return {0b11111, 0b00001, 0b00010, 0b00100, 0b01000, 0b10000, 0b11111};
        case '0': return {0b01110, 0b10001, 0b10011, 0b10101, 0b11001, 0b10001, 0b01110};
        case '1': return {0b00100, 0b01100, 0b00100, 0b00100, 0b00100, 0b00100, 0b01110};
        case '2': return {0b01110, 0b10001, 0b00001, 0b00010, 0b00100, 0b01000, 0b11111};
        case '3': return {0b11110, 0b00001, 0b00001, 0b01110, 0b00001, 0b00001, 0b11110};
        case '4': return {0b00010, 0b00110, 0b01010, 0b10010, 0b11111, 0b00010, 0b00010};
        case '5': return {0b11111, 0b10000, 0b11110, 0b00001, 0b00001, 0b10001, 0b01110};
        case '6': return {0b00110, 0b01000, 0b10000, 0b11110, 0b10001, 0b10001, 0b01110};
        case '7': return {0b11111, 0b00001, 0b00010, 0b00100, 0b01000, 0b01000, 0b01000};
        case '8': return {0b01110, 0b10001, 0b10001, 0b01110, 0b10001, 0b10001, 0b01110};
        case '9': return {0b01110, 0b10001, 0b10001, 0b01111, 0b00001, 0b00010, 0b01100};
        case ':': return {0b00000, 0b00100, 0b00100, 0b00000, 0b00100, 0b00100, 0b00000};
        case '.': return {0b00000, 0b00000, 0b00000, 0b00000, 0b00000, 0b00110, 0b00110};
        case '/': return {0b00001, 0b00001, 0b00010, 0b00100, 0b01000, 0b10000, 0b10000};
        case '-': return {0b00000, 0b00000, 0b00000, 0b11111, 0b00000, 0b00000, 0b00000};
        case '+': return {0b00000, 0b00100, 0b00100, 0b11111, 0b00100, 0b00100, 0b00000};
        case '=': return {0b00000, 0b00000, 0b11111, 0b00000, 0b11111, 0b00000, 0b00000};
        case '(': return {0b00010, 0b00100, 0b01000, 0b01000, 0b01000, 0b00100, 0b00010};
        case ')': return {0b01000, 0b00100, 0b00010, 0b00010, 0b00010, 0b00100, 0b01000};
        case '[': return {0b01110, 0b01000, 0b01000, 0b01000, 0b01000, 0b01000, 0b01110};
        case ']': return {0b01110, 0b00010, 0b00010, 0b00010, 0b00010, 0b00010, 0b01110};
        case ',': return {0b00000, 0b00000, 0b00000, 0b00000, 0b00000, 0b00100, 0b01000};
        case '%': return {0b11001, 0b11010, 0b00100, 0b01000, 0b10110, 0b00110, 0b00000};
        case '!': return {0b00100, 0b00100, 0b00100, 0b00100, 0b00100, 0b00000, 0b00100};
        case '?': return {0b01110, 0b10001, 0b00001, 0b00010, 0b00100, 0b00000, 0b00100};
        case '_': return {0b00000, 0b00000, 0b00000, 0b00000, 0b00000, 0b00000, 0b11111};
        case '#': return {0b01010, 0b11111, 0b01010, 0b01010, 0b11111, 0b01010, 0b00000};
        case '*': return {0b00000, 0b10101, 0b01110, 0b11111, 0b01110, 0b10101, 0b00000};
        case '|': return {0b00100, 0b00100, 0b00100, 0b00100, 0b00100, 0b00100, 0b00100};
        case '>': return {0b10000, 0b01000, 0b00100, 0b00010, 0b00100, 0b01000, 0b10000};
        case '<': return {0b00001, 0b00010, 0b00100, 0b01000, 0b00100, 0b00010, 0b00001};
        default: return {0, 0, 0, 0, 0, 0, 0};
    }
}

class FontAtlas {
public:
    bool init(SDL_Renderer* renderer) {
        renderer_ = renderer;
        constexpr int kAtlasW = 128 * 6;
        constexpr int kAtlasH = 8;
        std::vector<std::uint32_t> pixels(static_cast<std::size_t>(kAtlasW) *
                                             static_cast<std::size_t>(kAtlasH),
                                         0U);
        for (int ch = 32; ch < 127; ++ch) {
            const Glyph glyph = glyph_for(static_cast<char>(ch));
            for (int row = 0; row < 7; ++row) {
                for (int col = 0; col < 5; ++col) {
                    if ((glyph[static_cast<std::size_t>(row)] &
                         static_cast<std::uint8_t>(1U << (4 - col))) != 0U) {
                        pixels[static_cast<std::size_t>(row) * static_cast<std::size_t>(kAtlasW) +
                               static_cast<std::size_t>(ch * 6 + col)] = 0xFFFFFFFFU;
                    }
                }
            }
        }
        texture_ = SDL_CreateTexture(
            renderer_,
            SDL_PIXELFORMAT_ARGB8888,
            SDL_TEXTUREACCESS_STATIC,
            kAtlasW,
            kAtlasH);
        if (texture_ == nullptr) {
            return false;
        }
        if (SDL_UpdateTexture(texture_, nullptr, pixels.data(), kAtlasW * 4) != 0) {
            SDL_DestroyTexture(texture_);
            texture_ = nullptr;
            return false;
        }
        SDL_SetTextureBlendMode(texture_, SDL_BLENDMODE_BLEND);
        return true;
    }

    void destroy() {
        if (texture_ != nullptr) {
            SDL_DestroyTexture(texture_);
            texture_ = nullptr;
        }
    }

    void draw(
        int x,
        int y,
        const std::string& text,
        int scale,
        SDL_Color color) const {
        if (texture_ == nullptr) return;
        SDL_SetTextureColorMod(texture_, color.r, color.g, color.b);
        SDL_SetTextureAlphaMod(texture_, color.a);
        int cursor = x;
        for (char raw : text) {
            const unsigned char uc = static_cast<unsigned char>(raw);
            const int ch = (uc >= 32U && uc < 127U) ? static_cast<int>(uc) : 32;
            const SDL_Rect src{ch * 6, 0, 5, 7};
            const SDL_Rect dst{cursor, y, 5 * scale, 7 * scale};
            SDL_RenderCopy(renderer_, texture_, &src, &dst);
            cursor += 6 * scale;
        }
    }

    [[nodiscard]] static int text_width(const std::string& text, int scale) {
        return static_cast<int>(text.size()) * 6 * scale;
    }

private:
    SDL_Renderer* renderer_ = nullptr;
    SDL_Texture* texture_ = nullptr;
};

// ---------------------------------------------------------------------------
// Drawing helpers.
// ---------------------------------------------------------------------------

struct Color {
    std::uint8_t r;
    std::uint8_t g;
    std::uint8_t b;
    std::uint8_t a;
};

constexpr Color kBg{8, 12, 17, 255};
constexpr Color kPanel{16, 22, 31, 255};
constexpr Color kPanelBorder{35, 48, 65, 255};
constexpr Color kText{230, 237, 243, 255};
constexpr Color kMuted{139, 148, 158, 255};
constexpr Color kAccent{88, 166, 255, 255};
constexpr Color kGreen{63, 185, 80, 255};
constexpr Color kYellow{210, 153, 34, 255};
constexpr Color kRed{248, 81, 73, 255};
constexpr Color kCyan{57, 197, 207, 255};
constexpr Color kDead{110, 118, 129, 255};

void set_color(SDL_Renderer* renderer, Color c) {
    SDL_SetRenderDrawColor(renderer, c.r, c.g, c.b, c.a);
}

void fill_circle(SDL_Renderer* renderer, int cx, int cy, int r, Color color) {
    if (r <= 0) return;
    set_color(renderer, color);
    for (int dy = -r; dy <= r; ++dy) {
        const int half = static_cast<int>(
            std::sqrt(static_cast<double>(r * r - dy * dy)));
        SDL_RenderDrawLine(renderer, cx - half, cy + dy, cx + half, cy + dy);
    }
}

void outline_circle(SDL_Renderer* renderer, int cx, int cy, int r, Color color, bool dashed) {
    if (r <= 0) return;
    set_color(renderer, color);
    constexpr int kSegments = 72;
    for (int i = 0; i < kSegments; ++i) {
        if (dashed && (i % 2) != 0) continue;
        const double a0 = 6.283185307179586 * static_cast<double>(i) / kSegments;
        const double a1 = 6.283185307179586 * static_cast<double>(i + 1) / kSegments;
        const int x0 = cx + static_cast<int>(std::cos(a0) * r);
        const int y0 = cy + static_cast<int>(std::sin(a0) * r);
        const int x1 = cx + static_cast<int>(std::cos(a1) * r);
        const int y1 = cy + static_cast<int>(std::sin(a1) * r);
        SDL_RenderDrawLine(renderer, x0, y0, x1, y1);
    }
}

struct ScreenPoint {
    double x = 0.0;
    double y = 0.0;
};

void fill_polygon(SDL_Renderer* renderer, const std::vector<ScreenPoint>& pts, Color color) {
    if (pts.size() < 3) return;
    double ymin = pts[0].y;
    double ymax = pts[0].y;
    for (const ScreenPoint& p : pts) {
        ymin = std::min(ymin, p.y);
        ymax = std::max(ymax, p.y);
    }
    set_color(renderer, color);
    const int y_start = static_cast<int>(std::ceil(ymin));
    const int y_end = static_cast<int>(std::floor(ymax));
    std::vector<double> xs;
    for (int y = y_start; y <= y_end; ++y) {
        xs.clear();
        const double sy = static_cast<double>(y) + 0.5;
        for (std::size_t i = 0; i < pts.size(); ++i) {
            const ScreenPoint& a = pts[i];
            const ScreenPoint& b = pts[(i + 1) % pts.size()];
            if ((a.y <= sy && b.y > sy) || (b.y <= sy && a.y > sy)) {
                const double t = (sy - a.y) / (b.y - a.y);
                xs.push_back(a.x + (b.x - a.x) * t);
            }
        }
        std::sort(xs.begin(), xs.end());
        for (std::size_t i = 0; i + 1 < xs.size(); i += 2) {
            SDL_RenderDrawLine(
                renderer,
                static_cast<int>(std::lround(xs[i])),
                y,
                static_cast<int>(std::lround(xs[i + 1])),
                y);
        }
    }
}

struct Viewport {
    double ox = 0.0;
    double oy = 0.0;
    double scale = 1.0;
    int map_w = 0;
    int map_h = 0;
};

ScreenPoint map_to_screen(const Viewport& vp, swarm::Vec2 p) {
    return {vp.ox + p.x * vp.scale, vp.oy + p.y * vp.scale};
}

swarm::Vec2 screen_to_map(const Viewport& vp, double sx, double sy) {
    return {(sx - vp.ox) / vp.scale, (sy - vp.oy) / vp.scale};
}

Color terrain_color(double elev, double lo, double hi) {
    const double span = std::max(1e-6, hi - lo);
    const double t = std::clamp((elev - lo) / span, 0.0, 1.0);
    return Color{
        static_cast<std::uint8_t>(std::clamp(18.0 + 98.0 * t * t, 0.0, 255.0)),
        static_cast<std::uint8_t>(std::clamp(32.0 + 74.0 * t, 0.0, 255.0)),
        static_cast<std::uint8_t>(std::clamp(42.0 + 18.0 * (1.0 - t), 0.0, 255.0)),
        255,
    };
}

// ---------------------------------------------------------------------------
// Viewer application state.
// ---------------------------------------------------------------------------

enum class Mode { PopupThreat = 0, KillAgent = 1, ToggleComms = 2 };

struct Viewer {
    std::string scenario_name = "demo";
    std::uint64_t seed = 7;
    std::unique_ptr<swarm::sim::SwarmEngine> engine;
    double dt_s = 0.2;
    swarm::scenarios::Scenario scenario_template;
    std::size_t scenario_index = 0;
    std::vector<std::deque<swarm::Vec2>> trails;
    bool paused = false;
    Mode mode = Mode::PopupThreat;
    std::size_t speed_index = 1;
    std::string flash_text;
    int flash_frames_left = 0;

    static constexpr std::array<double, 5> kSpeeds{0.5, 1.0, 2.0, 4.0, 8.0};

    void load(const std::string& name) {
        const auto names = swarm::scenarios::scenario_names();
        auto it = std::find(names.begin(), names.end(), name);
        scenario_index = static_cast<std::size_t>(
            it == names.end() ? 0 : std::distance(names.begin(), it));
        scenario_name = names[scenario_index];
        scenario_template = swarm::scenarios::make_scenario(scenario_name, seed);
        dt_s = scenario_template.config.dt_s;
        engine = std::make_unique<swarm::sim::SwarmEngine>(
            std::move(scenario_template.map), scenario_template.config);
        for (const auto& agent : scenario_template.agents) {
            engine->add_agent(agent.pos, agent.fuel);
        }
        for (const auto& task : scenario_template.tasks) {
            engine->add_task(task.target, task.priority);
        }
        for (const auto& loss : scenario_template.losses) {
            engine->schedule_agent_loss(loss.agent_id, loss.at_time_s);
        }
        for (const auto& blackout : scenario_template.blackouts) {
            engine->schedule_comms_blackout(
                blackout.agent_id, blackout.start_time_s, blackout.end_time_s);
        }
        engine->assign_tasks();
        trails.assign(engine->agent_count(), {});
        record_trails();
        paused = false;
        flash("SCENARIO LOADED: " + scenario_name);
    }

    void next_scenario() {
        const auto names = swarm::scenarios::scenario_names();
        const std::size_t next = (scenario_index + 1) % names.size();
        load(names[next]);
    }

    void restart() {
        load(scenario_name);
    }

    void record_trails() {
        const std::size_t n = engine->agent_count();
        if (trails.size() != n) {
            trails.resize(n);
        }
        for (std::size_t i = 0; i < n; ++i) {
            if (engine->agent_alive(static_cast<swarm::AgentId>(i))) {
                trails[i].push_back(engine->agent_position(static_cast<swarm::AgentId>(i)));
                while (trails[i].size() > 44) {
                    trails[i].pop_front();
                }
            }
        }
    }

    void flash(const std::string& text) {
        flash_text = text;
        flash_frames_left = 180;
    }

    void add_popup_threat(double map_x, double map_y) {
        const auto& map = engine->map();
        const double x = std::clamp(map_x, 0.0, static_cast<double>(map.width() - 1));
        const double y = std::clamp(map_y, 0.0, static_cast<double>(map.height() - 1));
        engine->add_threat(swarm::ThreatDome{
            .center = {x, y},
            .radius = 14.0,
            .intensity = 12.0,
            .activation_time_s = engine->sim_time_s(),
            .no_fly = false,
            .antenna_height_m = 20.0,
            .terrain_masking = true,
        });
        flash("POPUP THREAT DEPLOYED");
    }

    [[nodiscard]] int nearest_agent_screen(double sx, double sy, const Viewport& vp,
                                           double max_px) const {
        int best = -1;
        double best_d2 = max_px * max_px;
        for (std::size_t i = 0; i < engine->agent_count(); ++i) {
            if (!engine->agent_alive(static_cast<swarm::AgentId>(i))) continue;
            const ScreenPoint sp =
                map_to_screen(vp, engine->agent_position(static_cast<swarm::AgentId>(i)));
            const double dx = sp.x - sx;
            const double dy = sp.y - sy;
            const double d2 = dx * dx + dy * dy;
            if (d2 <= best_d2) {
                best_d2 = d2;
                best = static_cast<int>(i);
            }
        }
        return best;
    }

    void kill_nearest(double sx, double sy, const Viewport& vp) {
        const int id = nearest_agent_screen(sx, sy, vp, 22.0);
        if (id >= 0) {
            engine->kill_agent(static_cast<swarm::AgentId>(id));
            flash("AGENT " + std::to_string(id) + " NEUTRALIZED");
        } else {
            flash("NO AGENT UNDER CURSOR");
        }
    }

    void toggle_comms_nearest(double sx, double sy, const Viewport& vp) {
        const int id = nearest_agent_screen(sx, sy, vp, 22.0);
        if (id >= 0) {
            const auto aid = static_cast<swarm::AgentId>(id);
            const bool new_state = !engine->agent_comms_online(aid);
            engine->set_agent_comms(aid, new_state);
            flash(std::string("AGENT ") + std::to_string(id) +
                  (new_state ? " COMMS RESTORED" : " COMMS BLACKOUT"));
        } else {
            flash("NO AGENT UNDER CURSOR");
        }
    }
};

void draw_hud_line(
    const FontAtlas& font,
    int x,
    int& y,
    const std::string& text,
    SDL_Color color,
    int scale = 2,
    int gap = 6) {
    font.draw(x, y, text, scale, color);
    y += 7 * scale + gap;
}

std::string fmt_fixed(double value, int precision) {
    std::ostringstream os;
    os << std::fixed << std::setprecision(precision) << value;
    return os.str();
}

void draw_frame(
    SDL_Renderer* renderer,
    SDL_Texture* terrain_texture,
    const FontAtlas& font,
    Viewer& viewer,
    int window_w,
    int window_h,
    double mouse_x,
    double mouse_y) {
    constexpr int kPanelW = 312;
    const int left_w = std::max(200, window_w - kPanelW);
    auto* eng = viewer.engine.get();
    const auto& map = eng->map();
    const auto metrics = eng->metrics();
    const double sim_time = eng->sim_time_s();

    // Compute map viewport.
    const double pad = 24.0;
    Viewport vp;
    vp.map_w = map.width();
    vp.map_h = map.height();
    vp.scale = std::min(
        (static_cast<double>(left_w) - pad * 2.0) / static_cast<double>(map.width()),
        (static_cast<double>(window_h) - pad * 2.0) / static_cast<double>(map.height()));
    vp.ox = (static_cast<double>(left_w) - static_cast<double>(map.width()) * vp.scale) * 0.5;
    vp.oy = (static_cast<double>(window_h) - static_cast<double>(map.height()) * vp.scale) * 0.5;

    // Background.
    set_color(renderer, kBg);
    SDL_RenderClear(renderer);

    // Terrain texture.
    if (terrain_texture != nullptr) {
        const SDL_Rect dst{
            static_cast<int>(std::lround(vp.ox)),
            static_cast<int>(std::lround(vp.oy)),
            static_cast<int>(std::lround(static_cast<double>(map.width()) * vp.scale)),
            static_cast<int>(std::lround(static_cast<double>(map.height()) * vp.scale)),
        };
        SDL_RenderCopy(renderer, terrain_texture, nullptr, &dst);
    }

    // Grid.
    {
        const int step = std::max(5, map.width() / 12);
        set_color(renderer, Color{139, 148, 158, 22});
        for (int x = 0; x <= map.width(); x += step) {
            const int gx = static_cast<int>(std::lround(vp.ox + static_cast<double>(x) * vp.scale));
            SDL_RenderDrawLine(
                renderer,
                gx,
                static_cast<int>(std::lround(vp.oy)),
                gx,
                static_cast<int>(std::lround(vp.oy + static_cast<double>(map.height()) * vp.scale)));
        }
        for (int y = 0; y <= map.height(); y += step) {
            const int gy = static_cast<int>(std::lround(vp.oy + static_cast<double>(y) * vp.scale));
            SDL_RenderDrawLine(
                renderer,
                static_cast<int>(std::lround(vp.ox)),
                gy,
                static_cast<int>(std::lround(vp.ox + static_cast<double>(map.width()) * vp.scale)),
                gy);
        }
    }

    // No-fly polygons.
    for (const auto& poly : map.no_fly_polygons()) {
        std::vector<ScreenPoint> pts;
        pts.reserve(poly.vertices.size());
        for (const swarm::Vec2& v : poly.vertices) {
            pts.push_back(map_to_screen(vp, v));
        }
        fill_polygon(renderer, pts, Color{248, 81, 73, 34});
        set_color(renderer, Color{248, 81, 73, 200});
        for (std::size_t i = 0; i < pts.size(); ++i) {
            const ScreenPoint& a = pts[i];
            const ScreenPoint& b = pts[(i + 1) % pts.size()];
            SDL_RenderDrawLine(
                renderer,
                static_cast<int>(std::lround(a.x)),
                static_cast<int>(std::lround(a.y)),
                static_cast<int>(std::lround(b.x)),
                static_cast<int>(std::lround(b.y)));
        }
    }

    // Threat domes.
    for (const auto& th : map.threats()) {
        const ScreenPoint c = map_to_screen(vp, th.center);
        const int radius = static_cast<int>(std::lround(th.radius * vp.scale));
        const int cx = static_cast<int>(std::lround(c.x));
        const int cy = static_cast<int>(std::lround(c.y));
        const bool active = sim_time + 1e-9 >= th.activation_time_s;
        if (active) {
            fill_circle(renderer, cx, cy, radius,
                        Color{248, 81, 73, static_cast<std::uint8_t>(th.no_fly ? 42 : 58)});
            outline_circle(renderer, cx, cy, radius,
                           Color{248, 81, 73, 230}, th.no_fly);
            if (!th.no_fly && th.intensity > 0.0) {
                outline_circle(renderer, cx, cy,
                               std::max(1, static_cast<int>(static_cast<double>(radius) * 0.45)),
                               Color{248, 81, 73, 72}, false);
            }
        } else {
            outline_circle(renderer, cx, cy, radius, Color{57, 197, 207, 150}, true);
        }
    }

    // Tasks.
    {
        for (std::size_t i = 0; i < eng->task_count(); ++i) {
            const auto& task = eng->tasks()[i];
            const ScreenPoint p = map_to_screen(vp, task.target);
            const int cx = static_cast<int>(std::lround(p.x));
            const int cy = static_cast<int>(std::lround(p.y));
            const int half = 6;
            if (task.completed) {
                fill_circle(renderer, cx, cy, half - 1, Color{63, 185, 80, 110});
                outline_circle(renderer, cx, cy, half - 1, kGreen, false);
            } else {
                fill_circle(renderer, cx, cy, half - 1, kYellow);
                outline_circle(renderer, cx, cy, half + 1, Color{0, 0, 0, 160}, false);
                font.draw(cx + 9, cy - 12, "T" + std::to_string(task.id), 1,
                          SDL_Color{230, 237, 243, 190});
            }
        }
    }

    // Trails and assignment lines.
    for (std::size_t i = 0; i < viewer.trails.size(); ++i) {
        const auto& tr = viewer.trails[i];
        if (tr.size() < 2) continue;
        const bool alive = eng->agent_alive(static_cast<swarm::AgentId>(i));
        set_color(renderer, alive ? Color{63, 185, 80, 96} : Color{110, 118, 129, 60});
        for (std::size_t k = 1; k < tr.size(); ++k) {
            const ScreenPoint a = map_to_screen(vp, tr[k - 1]);
            const ScreenPoint b = map_to_screen(vp, tr[k]);
            SDL_RenderDrawLine(
                renderer,
                static_cast<int>(std::lround(a.x)),
                static_cast<int>(std::lround(a.y)),
                static_cast<int>(std::lround(b.x)),
                static_cast<int>(std::lround(b.y)));
        }
    }
    for (std::size_t i = 0; i < eng->agent_count(); ++i) {
        const auto aid = static_cast<swarm::AgentId>(i);
        if (!eng->agent_alive(aid)) continue;
        const swarm::TaskId tid = eng->agent_task(aid);
        if (tid == swarm::kNoTask) continue;
        for (const auto& task : eng->tasks()) {
            if (task.id == tid && !task.completed) {
                const ScreenPoint a = map_to_screen(vp, eng->agent_position(aid));
                const ScreenPoint b = map_to_screen(vp, task.target);
                set_color(renderer, Color{210, 153, 34, 48});
                SDL_RenderDrawLine(
                    renderer,
                    static_cast<int>(std::lround(a.x)),
                    static_cast<int>(std::lround(a.y)),
                    static_cast<int>(std::lround(b.x)),
                    static_cast<int>(std::lround(b.y)));
                break;
            }
        }
    }

    // Agents.
    const int hover_agent = viewer.nearest_agent_screen(mouse_x, mouse_y, vp, 16.0);
    const int agent_r = std::max(4, static_cast<int>(std::lround(vp.scale * 0.62)));
    for (std::size_t i = 0; i < eng->agent_count(); ++i) {
        const auto aid = static_cast<swarm::AgentId>(i);
        const ScreenPoint p = map_to_screen(vp, eng->agent_position(aid));
        const int cx = static_cast<int>(std::lround(p.x));
        const int cy = static_cast<int>(std::lround(p.y));
        const bool alive = eng->agent_alive(aid);
        Color c = kGreen;
        if (!alive) {
            c = kDead;
        } else if (!eng->agent_comms_online(aid)) {
            c = Color{220, 140, 40, 255};
        } else if (eng->agent_fuel(aid) < 15.0) {
            c = kYellow;
        }
        fill_circle(renderer, cx, cy, agent_r, c);
        outline_circle(renderer, cx, cy, agent_r,
                       static_cast<int>(i) == hover_agent ? kAccent : Color{0, 0, 0, 150}, false);
        if (static_cast<int>(i) == hover_agent) {
            outline_circle(renderer, cx, cy, agent_r + 4, kAccent, false);
        }
        if (alive && vp.scale > 2.5) {
            const swarm::Vec2 v = eng->agent_velocity(aid);
            const double len = std::hypot(v.x, v.y);
            if (len > 1e-6) {
                set_color(renderer, Color{230, 237, 243, 170});
                SDL_RenderDrawLine(
                    renderer,
                    cx,
                    cy,
                    cx + static_cast<int>(std::lround(v.x / len * (agent_r + 5))),
                    cy + static_cast<int>(std::lround(v.y / len * (agent_r + 5))));
            }
            font.draw(cx + agent_r + 2, cy - agent_r - 4, std::to_string(i), 1,
                      SDL_Color{230, 237, 243, 150});
        }
    }

    // Map border.
    set_color(renderer, Color{35, 48, 65, 255});
    {
        const SDL_Rect border{
            static_cast<int>(std::lround(vp.ox)),
            static_cast<int>(std::lround(vp.oy)),
            static_cast<int>(std::lround(static_cast<double>(map.width()) * vp.scale)),
            static_cast<int>(std::lround(static_cast<double>(map.height()) * vp.scale)),
        };
        SDL_RenderDrawRect(renderer, &border);
    }

    // HUD sidebar.
    const SDL_Rect panel{left_w, 0, kPanelW, window_h};
    set_color(renderer, kPanel);
    SDL_RenderFillRect(renderer, &panel);
    set_color(renderer, kPanelBorder);
    SDL_RenderDrawLine(renderer, left_w, 0, left_w, window_h);

    const int hud_x = left_w + 16;
    int y = 16;
    const SDL_Color text_col = {kText.r, kText.g, kText.b, kText.a};
    const SDL_Color muted_col = {kMuted.r, kMuted.g, kMuted.b, kMuted.a};
    const SDL_Color accent_col = {kAccent.r, kAccent.g, kAccent.b, kAccent.a};
    const SDL_Color green_col = {kGreen.r, kGreen.g, kGreen.b, kGreen.a};
    const SDL_Color yellow_col = {kYellow.r, kYellow.g, kYellow.b, kYellow.a};
    const SDL_Color red_col = {kRed.r, kRed.g, kRed.b, kRed.a};
    const SDL_Color cyan_col = {kCyan.r, kCyan.g, kCyan.b, kCyan.a};

    draw_hud_line(font, hud_x, y, "SWARM // LIVE C2", accent_col, 2, 10);
    draw_hud_line(font, hud_x, y, "SCENARIO " + viewer.scenario_name, text_col, 2, 2);
    draw_hud_line(font, hud_x, y, "SEED " + std::to_string(viewer.seed), muted_col, 1, 8);
    draw_hud_line(font, hud_x, y,
                  std::string("STATE ") + (viewer.paused ? "PAUSED" : "RUNNING"),
                  viewer.paused ? yellow_col : green_col, 2, 4);
    draw_hud_line(font, hud_x, y,
                  "TIME " + fmt_fixed(sim_time, 1) + "S  TICK " +
                      std::to_string(eng->ticks()),
                  text_col, 2, 2);
    draw_hud_line(font, hud_x, y,
                  "SPEED " + fmt_fixed(Viewer::kSpeeds[viewer.speed_index], 1) + "X",
                  cyan_col, 1, 8);

    draw_hud_line(font, hud_x, y,
                  "UAV " + std::to_string(metrics.alive_agents) + "/" +
                      std::to_string(eng->agent_count()) + " ALIVE",
                  text_col, 2, 4);
    draw_hud_line(font, hud_x, y,
                  "TASKS " + std::to_string(metrics.completed_tasks) + "/" +
                      std::to_string(eng->task_count()) + " DONE",
                  text_col, 2, 4);
    draw_hud_line(font, hud_x, y,
                  "COLLISIONS " + std::to_string(metrics.collision_violations),
                  metrics.collision_violations == 0U ? green_col : red_col, 2, 4);
    draw_hud_line(font, hud_x, y,
                  "REPLANS " + std::to_string(metrics.replans) +
                      "  P99 " + fmt_fixed(metrics.p99_replan_us, 0) + "US",
                  muted_col, 1, 2);
    draw_hud_line(font, hud_x, y,
                  "TICK AVG " + fmt_fixed(metrics.avg_tick_us, 1) + "US P99 " +
                      fmt_fixed(metrics.p99_tick_us, 0) + "US",
                  muted_col, 1, 8);

    std::size_t active_threats = 0;
    std::size_t pending_threats = 0;
    for (const auto& th : map.threats()) {
        if (sim_time + 1e-9 >= th.activation_time_s) {
            ++active_threats;
        } else {
            ++pending_threats;
        }
    }
    draw_hud_line(font, hud_x, y,
                  "THREATS " + std::to_string(active_threats) + " ACTIVE " +
                      std::to_string(pending_threats) + " PENDING",
                  muted_col, 1, 6);

    const char* mode_text = viewer.mode == Mode::PopupThreat ? "POPUP THREAT"
                          : viewer.mode == Mode::KillAgent ? "KILL AGENT"
                                                           : "COMMS TOGGLE";
    draw_hud_line(font, hud_x, y,
                  std::string("MODE [") +
                      (viewer.mode == Mode::PopupThreat ? "1"
                       : viewer.mode == Mode::KillAgent ? "2"
                                                        : "3") +
                      "] " + mode_text,
                  accent_col, 2, 8);

    if (hover_agent >= 0) {
        const auto aid = static_cast<swarm::AgentId>(hover_agent);
        const swarm::Vec2 p = eng->agent_position(aid);
        const swarm::TaskId tid = eng->agent_task(aid);
        y += 2;
        draw_hud_line(font, hud_x, y, "HOVER UAV #" + std::to_string(hover_agent),
                      accent_col, 2, 2);
        draw_hud_line(font, hud_x, y,
                      "POS " + fmt_fixed(p.x, 1) + "," + fmt_fixed(p.y, 1) +
                          " FUEL " + fmt_fixed(eng->agent_fuel(aid), 0),
                      text_col, 1, 2);
        draw_hud_line(font, hud_x, y,
                      "TASK " + (tid == swarm::kNoTask ? std::string("-")
                                                       : std::to_string(tid)) +
                          " COMMS " + (eng->agent_comms_online(aid) ? "ON" : "OFF"),
                      text_col, 1, 8);
    } else {
        y += 2;
        draw_hud_line(font, hud_x, y, "HOVER AN AGENT FOR DETAILS", muted_col, 1, 10);
    }

    draw_hud_line(font, hud_x, y, "CONTROLS", muted_col, 2, 4);
    const std::array<const char*, 6> controls{
        "SPACE PAUSE / RESUME",
        "R RESTART   TAB NEXT SCENARIO",
        "1 POPUP THREAT  2 KILL AGENT",
        "3 COMMS TOGGLE  +/- SPEED",
        "CLICK MAP TO APPLY MODE",
        "ESC QUIT",
    };
    for (const char* line : controls) {
        draw_hud_line(font, hud_x, y, line, muted_col, 1, 5);
    }

    if (viewer.flash_frames_left > 0 && !viewer.flash_text.empty()) {
        font.draw(22, window_h - 34, viewer.flash_text, 2,
                  SDL_Color{88, 166, 255, 255});
        --viewer.flash_frames_left;
    } else {
        viewer.flash_text.clear();
    }

    // Cursor crosshair in map area.
    if (mouse_x >= vp.ox && mouse_y >= vp.oy && mouse_x <= left_w &&
        mouse_y <= static_cast<double>(window_h)) {
        set_color(renderer, Color{88, 166, 255, 90});
        const int mx = static_cast<int>(std::lround(mouse_x));
        const int my = static_cast<int>(std::lround(mouse_y));
        SDL_RenderDrawLine(renderer, mx - 7, my, mx + 7, my);
        SDL_RenderDrawLine(renderer, mx, my - 7, mx, my + 7);
    }
}

SDL_Texture* build_terrain_texture(SDL_Renderer* renderer, const swarm::env::TacticalMap& map) {
    constexpr int step = 2;
    const int tw = (map.width() + step - 1) / step;
    const int th = (map.height() + step - 1) / step;
    double lo = 1e18;
    double hi = -1e18;
    for (double h : map.elevation_data()) {
        lo = std::min(lo, h);
        hi = std::max(hi, h);
    }
    std::vector<std::uint32_t> pixels(static_cast<std::size_t>(tw) *
                                          static_cast<std::size_t>(th),
                                      0U);
    for (int y = 0; y < th; ++y) {
        for (int x = 0; x < tw; ++x) {
            const int sx = std::min(x * step, map.width() - 1);
            const int sy = std::min(y * step, map.height() - 1);
            const Color c = terrain_color(map.elevation(sx, sy), lo, hi);
            pixels[static_cast<std::size_t>(y) * static_cast<std::size_t>(tw) +
                   static_cast<std::size_t>(x)] =
                (0xFFU << 24) | (static_cast<std::uint32_t>(c.r) << 16) |
                (static_cast<std::uint32_t>(c.g) << 8) | static_cast<std::uint32_t>(c.b);
        }
    }
    SDL_Texture* tex = SDL_CreateTexture(
        renderer,
        SDL_PIXELFORMAT_ARGB8888,
        SDL_TEXTUREACCESS_STATIC,
        tw,
        th);
    if (tex == nullptr) {
        return nullptr;
    }
    SDL_UpdateTexture(tex, nullptr, pixels.data(), tw * 4);
    SDL_SetTextureScaleMode(tex, SDL_ScaleModeLinear);
    return tex;
}

void print_metrics(
    const std::string& scenario_name,
    const swarm::sim::SwarmEngine& engine,
    const swarm::SimMetrics& m) {
    std::cout << std::fixed << std::setprecision(2)
              << "[swarm-viz] scenario=" << scenario_name
              << " ticks=" << m.ticks
              << " alive=" << m.alive_agents << "/" << engine.agent_count()
              << " tasks=" << m.completed_tasks << "/" << engine.task_count()
              << " collisions=" << m.collision_violations
              << " replans=" << m.replans
              << " avg_replan_us=" << m.avg_replan_us
              << " p99_replan_us=" << m.p99_replan_us << "\n";
}

void print_usage() {
    std::cout << "Usage: swarm-viz [--scenario <name>] [--seed <n>] [--frames <n>] "
                 "[--headless] [--screenshot <out.bmp>] [--help]\n"
              << "  --headless  run without opening a window and print metrics\n"
              << "  --frames N  run N steps (headless) or render N frames then exit\n"
              << "  --screenshot  save the last rendered frame as BMP (window mode)\n";
}

bool parse_u64(const char* text, std::uint64_t& out) {
    try {
        const std::string s(text);
        std::size_t pos = 0;
        const unsigned long long value = std::stoull(s, &pos);
        if (pos != s.size()) return false;
        out = static_cast<std::uint64_t>(value);
        return true;
    } catch (const std::exception&) {
        return false;
    }
}

}  // namespace

int main(int argc, char** argv) {
    std::string scenario_name = "demo";
    std::uint64_t seed = 7;
    std::uint64_t frames = 0;
    bool headless = false;
    int width = 1280;
    int height = 820;
    std::string screenshot_path;

    for (int i = 1; i < argc; ++i) {
        const std::string_view arg = argv[i];
        if (arg == "--help" || arg == "-h") {
            print_usage();
            return 0;
        }
        if (arg == "--headless") {
            headless = true;
        } else if (arg == "--scenario" && i + 1 < argc) {
            scenario_name = argv[++i];
        } else if (arg == "--seed" && i + 1 < argc) {
            if (!parse_u64(argv[++i], seed)) {
                std::cerr << "invalid --seed\n";
                return 2;
            }
        } else if (arg == "--frames" && i + 1 < argc) {
            if (!parse_u64(argv[++i], frames)) {
                std::cerr << "invalid --frames\n";
                return 2;
            }
        } else if (arg == "--width" && i + 1 < argc) {
            width = std::max(640, std::stoi(argv[++i]));
        } else if (arg == "--height" && i + 1 < argc) {
            height = std::max(480, std::stoi(argv[++i]));
        } else if (arg == "--screenshot" && i + 1 < argc) {
            screenshot_path = argv[++i];
        } else {
            std::cerr << "unknown or incomplete argument: " << arg << "\n";
            print_usage();
            return 2;
        }
    }

    try {
        if (headless) {
            swarm::scenarios::Scenario scenario =
                swarm::scenarios::make_scenario(scenario_name, seed);
            swarm::sim::SwarmEngine engine(std::move(scenario.map), scenario.config);
            for (const auto& a : scenario.agents) engine.add_agent(a.pos, a.fuel);
            for (const auto& t : scenario.tasks) engine.add_task(t.target, t.priority);
            for (const auto& l : scenario.losses) engine.schedule_agent_loss(l.agent_id, l.at_time_s);
            for (const auto& b : scenario.blackouts) {
                engine.schedule_comms_blackout(b.agent_id, b.start_time_s, b.end_time_s);
            }
            const std::uint64_t ticks = frames > 0 ? frames : scenario.default_ticks;
            const auto m = engine.run_ticks(ticks);
            print_metrics(scenario.name, engine, m);
            return 0;
        }
    } catch (const std::exception& e) {
        std::cerr << e.what() << "\n";
        return 2;
    }

    Viewer viewer;
    viewer.seed = seed;
    try {
        viewer.load(scenario_name);
    } catch (const std::exception& e) {
        std::cerr << e.what() << "\n";
        return 2;
    }

    if (SDL_Init(SDL_INIT_VIDEO) != 0) {
        std::cerr << "SDL_Init failed: " << SDL_GetError() << "\n";
        return 1;
    }
    SDL_Window* window = SDL_CreateWindow(
        "swarm // live C2 viewer",
        SDL_WINDOWPOS_CENTERED,
        SDL_WINDOWPOS_CENTERED,
        width,
        height,
        SDL_WINDOW_RESIZABLE);
    if (window == nullptr) {
        std::cerr << "SDL_CreateWindow failed: " << SDL_GetError() << "\n";
        SDL_Quit();
        return 1;
    }
    SDL_Renderer* renderer = SDL_CreateRenderer(
        window, -1, SDL_RENDERER_ACCELERATED | SDL_RENDERER_PRESENTVSYNC);
    if (renderer == nullptr) {
        renderer = SDL_CreateRenderer(window, -1, SDL_RENDERER_SOFTWARE);
    }
    if (renderer == nullptr) {
        std::cerr << "SDL_CreateRenderer failed: " << SDL_GetError() << "\n";
        SDL_DestroyWindow(window);
        SDL_Quit();
        return 1;
    }
    SDL_SetRenderDrawBlendMode(renderer, SDL_BLENDMODE_BLEND);

    FontAtlas font;
    if (!font.init(renderer)) {
        std::cerr << "Font atlas init failed: " << SDL_GetError() << "\n";
        SDL_DestroyRenderer(renderer);
        SDL_DestroyWindow(window);
        SDL_Quit();
        return 1;
    }
    SDL_Texture* terrain_texture = build_terrain_texture(renderer, viewer.engine->map());

    double sim_accum = 0.0;
    std::uint64_t last_counter = SDL_GetPerformanceCounter();
    const double counter_freq = static_cast<double>(SDL_GetPerformanceFrequency());
    std::uint64_t rendered_frames = 0;
    double mouse_x = 0.0;
    double mouse_y = 0.0;
    bool running = true;

    while (running) {
        SDL_Event event{};
        while (SDL_PollEvent(&event) != 0) {
            if (event.type == SDL_QUIT) {
                running = false;
            } else if (event.type == SDL_KEYDOWN && event.key.repeat == 0) {
                switch (event.key.keysym.sym) {
                    case SDLK_ESCAPE:
                        running = false;
                        break;
                    case SDLK_SPACE:
                        viewer.paused = !viewer.paused;
                        break;
                    case SDLK_r:
                        viewer.restart();
                        if (terrain_texture != nullptr) {
                            SDL_DestroyTexture(terrain_texture);
                            terrain_texture =
                                build_terrain_texture(renderer, viewer.engine->map());
                        }
                        sim_accum = 0.0;
                        break;
                    case SDLK_TAB:
                        viewer.next_scenario();
                        if (terrain_texture != nullptr) {
                            SDL_DestroyTexture(terrain_texture);
                            terrain_texture =
                                build_terrain_texture(renderer, viewer.engine->map());
                        }
                        sim_accum = 0.0;
                        break;
                    case SDLK_1:
                        viewer.mode = Mode::PopupThreat;
                        break;
                    case SDLK_2:
                        viewer.mode = Mode::KillAgent;
                        break;
                    case SDLK_3:
                        viewer.mode = Mode::ToggleComms;
                        break;
                    case SDLK_EQUALS:
                    case SDLK_KP_PLUS:
                        viewer.speed_index =
                            std::min(viewer.speed_index + 1, Viewer::kSpeeds.size() - 1);
                        break;
                    case SDLK_MINUS:
                    case SDLK_KP_MINUS:
                        viewer.speed_index = viewer.speed_index > 0 ? viewer.speed_index - 1 : 0;
                        break;
                    default:
                        break;
                }
            } else if (event.type == SDL_MOUSEMOTION) {
                mouse_x = static_cast<double>(event.motion.x);
                mouse_y = static_cast<double>(event.motion.y);
            } else if (event.type == SDL_MOUSEBUTTONDOWN && event.button.button == SDL_BUTTON_LEFT) {
                const double mx = static_cast<double>(event.button.x);
                const double my = static_cast<double>(event.button.y);
                const int win_w = width;
                const int win_h = height;
                constexpr int kPanelW = 312;
                const int left_w = std::max(200, win_w - kPanelW);
                if (mx < static_cast<double>(left_w)) {
                    Viewport vp;
                    vp.map_w = viewer.engine->map().width();
                    vp.map_h = viewer.engine->map().height();
                    const double pad = 24.0;
                    vp.scale = std::min(
                        (static_cast<double>(left_w) - pad * 2.0) /
                            static_cast<double>(vp.map_w),
                        (static_cast<double>(win_h) - pad * 2.0) /
                            static_cast<double>(vp.map_h));
                    vp.ox = (static_cast<double>(left_w) -
                             static_cast<double>(vp.map_w) * vp.scale) * 0.5;
                    vp.oy = (static_cast<double>(win_h) -
                             static_cast<double>(vp.map_h) * vp.scale) * 0.5;
                    if (viewer.mode == Mode::PopupThreat) {
                        const swarm::Vec2 mp = screen_to_map(vp, mx, my);
                        viewer.add_popup_threat(mp.x, mp.y);
                    } else if (viewer.mode == Mode::KillAgent) {
                        viewer.kill_nearest(mx, my, vp);
                    } else {
                        viewer.toggle_comms_nearest(mx, my, vp);
                    }
                }
            }
        }

        int win_w = width;
        int win_h = height;
        SDL_GetWindowSize(window, &win_w, &win_h);
        width = win_w;
        height = win_h;

        const std::uint64_t now = SDL_GetPerformanceCounter();
        double real_dt = static_cast<double>(now - last_counter) / counter_freq;
        last_counter = now;
        real_dt = std::min(real_dt, 0.1);

        if (!viewer.paused) {
            sim_accum += real_dt * Viewer::kSpeeds[viewer.speed_index];
            int steps = 0;
            while (sim_accum >= viewer.dt_s && steps < 24) {
                viewer.engine->step();
                viewer.record_trails();
                sim_accum -= viewer.dt_s;
                ++steps;
            }
            if (steps == 24) {
                sim_accum = 0.0;
            }
        }

        draw_frame(renderer, terrain_texture, font, viewer, width, height, mouse_x, mouse_y);
        const bool save_shot =
            !screenshot_path.empty() &&
            ((frames > 0 && rendered_frames + 1 == frames) ||
             (frames == 0 && rendered_frames == 0));
        if (save_shot) {
            SDL_Surface* shot = SDL_CreateRGBSurfaceWithFormat(
                0, width, height, 32, SDL_PIXELFORMAT_ARGB8888);
            if (shot != nullptr) {
                if (SDL_RenderReadPixels(
                        renderer, nullptr, SDL_PIXELFORMAT_ARGB8888,
                        shot->pixels, shot->pitch) == 0) {
                    if (SDL_SaveBMP(shot, screenshot_path.c_str()) == 0) {
                        std::cout << "[swarm-viz] screenshot saved to " << screenshot_path
                                  << "\n";
                    }
                }
                SDL_FreeSurface(shot);
            }
        }
        SDL_RenderPresent(renderer);

        ++rendered_frames;
        if (frames > 0 && rendered_frames >= frames) {
            running = false;
        }
        if (!running) break;
        SDL_Delay(16);
    }

    if (terrain_texture != nullptr) {
        SDL_DestroyTexture(terrain_texture);
    }
    font.destroy();
    SDL_DestroyRenderer(renderer);
    SDL_DestroyWindow(window);
    SDL_Quit();
    return 0;
}
