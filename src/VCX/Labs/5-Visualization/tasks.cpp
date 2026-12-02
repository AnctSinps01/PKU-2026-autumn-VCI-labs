#include "Labs/5-Visualization/tasks.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <iomanip>
#include <numbers>
#include <sstream>
#include <string>
#include <vector>

using VCX::Labs::Common::ImageRGB;
namespace VCX::Labs::Visualization {

    static constexpr int kNumAxes = 7;

    static constexpr std::array<char const *, kNumAxes> kAxisNames = {
        "cylinders",
        "displacement",
        "weight",
        "horsepower",
        "acceleration (0-60 mph)",
        "mileage",
        "year",
    };

    static float GetCarDim(Car const & car, int dim) {
        switch (dim) {
            case 0: return static_cast<float>(car.cylinders);
            case 1: return car.displacement;
            case 2: return car.weight;
            case 3: return car.horsepower;
            case 4: return car.acceleration;
            case 5: return car.mileage;
            case 6: return static_cast<float>(car.year);
            default: return 0.f;
        }
    }

    static std::string FormatVal(float v, int dim) {
        if (dim == 0 || dim == 2 || dim == 6 || std::abs(v - std::round(v)) < 0.05f)
            return std::to_string(static_cast<int>(std::round(v)));
        std::ostringstream oss;
        oss << std::fixed << std::setprecision(1) << v;
        return oss.str();
    }

    static glm::vec3 ColorGradient(float t) {
        t = std::clamp(t, 0.f, 1.f);
        glm::vec3 const cLow(0.24f, 0.39f, 0.62f);
        glm::vec3 const cMid(0.50f, 0.35f, 0.48f);
        glm::vec3 const cHigh(0.69f, 0.14f, 0.21f);
        return t < 0.5f ? glm::mix(cLow, cMid, t * 2.f) : glm::mix(cMid, cHigh, (t - 0.5f) * 2.f);
    }

    struct CoordinateStates {
        struct Brush {
            bool  active = false;
            float lo     = 0.f;
            float hi     = 1.f;
        };

        enum class DragMode { None, CreateBrush, MoveBrush, ResizeTop, ResizeBottom, ReorderAxis };

        static constexpr float kXLeft    = 0.072f;
        static constexpr float kXRight   = 0.928f;
        static constexpr float kYTop     = 0.105f;
        static constexpr float kYBottom  = 0.905f;
        static constexpr float kBarHalfW = 0.0085f;

        std::vector<Car>             cars;
        std::array<float, kNumAxes>  dispMin {};
        std::array<float, kNumAxes>  dispMax {};
        std::array<int, kNumAxes>    axisOrder { 0, 1, 2, 3, 4, 5, 6 };
        std::array<Brush, kNumAxes>  brushes {};
        int                          colorDim      = 5;
        DragMode                     dragMode      = DragMode::None;
        int                          dragSlot      = -1;
        glm::vec2                    lastDragStart = glm::vec2(-1.f);
        float                        dragAnchorT   = 0.f;
        float                        dragInitLo    = 0.f;
        float                        dragInitHi    = 1.f;

        explicit CoordinateStates(std::vector<Car> const & data) : cars(data) {
            for (int d = 0; d < kNumAxes; ++d) {
                float rmin = GetCarDim(cars[0], d);
                float rmax = rmin;
                for (auto const & car : cars) {
                    float v = GetCarDim(car, d);
                    rmin = std::min(rmin, v);
                    rmax = std::max(rmax, v);
                }
                float pad = 0.1f * (rmax - rmin);
                dispMin[d] = std::floor(rmin - pad);
                dispMax[d] = std::ceil(rmax + pad);
            }
        }

        float AxisX(int slot) const {
            return kXLeft + (static_cast<float>(slot) / static_cast<float>(kNumAxes - 1)) * (kXRight - kXLeft);
        }

        float ValueToNorm(float val, int dim) const {
            return std::clamp((val - dispMin[dim]) / (dispMax[dim] - dispMin[dim]), 0.f, 1.f);
        }

        float NormToY(float norm) const {
            return kYBottom - std::clamp(norm, 0.f, 1.f) * (kYBottom - kYTop);
        }

        float YToNorm(float y) const {
            return std::clamp((kYBottom - y) / (kYBottom - kYTop), 0.f, 1.f);
        }

        int HitAxisBar(glm::vec2 pos, float tolX = kBarHalfW * 1.6f) const {
            if (pos.y < kYTop - 0.015f || pos.y > kYBottom + 0.015f) return -1;
            int   bestSlot = -1;
            float bestDist = tolX;
            for (int s = 0; s < kNumAxes; ++s) {
                float dx = std::abs(pos.x - AxisX(s));
                if (dx <= bestDist) {
                    bestDist = dx;
                    bestSlot = s;
                }
            }
            return bestSlot;
        }

        int HitAxisTitle(glm::vec2 pos) const {
            if (pos.y < 0.015f || pos.y > kYTop - 0.015f) return -1;
            float const halfSpan = 0.5f * (kXRight - kXLeft) / static_cast<float>(kNumAxes - 1);
            for (int s = 0; s < kNumAxes; ++s) {
                if (std::abs(pos.x - AxisX(s)) <= halfSpan * 0.85f) return s;
            }
            return -1;
        }

        void UpdateCursor(glm::vec2 pos) const {
            if (dragMode == DragMode::ReorderAxis)
                ImGui::SetMouseCursor(ImGuiMouseCursor_Hand);
            else if (dragMode != DragMode::None || HitAxisBar(pos) >= 0)
                ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeNS);
            else if (HitAxisTitle(pos) >= 0)
                ImGui::SetMouseCursor(ImGuiMouseCursor_Hand);
            else
                ImGui::SetMouseCursor(ImGuiMouseCursor_Arrow);
        }

        bool Update(InteractProxy const & proxy) {
            bool changed = false;
            glm::vec2 const pos   = proxy.MousePos();
            glm::vec2 const delta = proxy.MouseDeltaPos();

            if (proxy.IsClicking(true)) {
                dragMode      = DragMode::None;
                dragSlot      = -1;
                lastDragStart = glm::vec2(-1.f);
                int slot = HitAxisBar(pos);
                if (slot < 0) slot = HitAxisTitle(pos);
                if (slot >= 0) {
                    int dim = axisOrder[slot];
                    if (colorDim != dim) {
                        colorDim = dim;
                        changed  = true;
                    } else if (brushes[dim].active && pos.y >= kYTop - 0.01f && pos.y <= kYBottom + 0.01f) {
                        brushes[dim].active = false;
                        changed             = true;
                    }
                }
            } else if (proxy.IsClicking(false)) {
                dragMode      = DragMode::None;
                dragSlot      = -1;
                lastDragStart = glm::vec2(-1.f);
                int slot = HitAxisBar(pos, kBarHalfW * 2.2f);
                if (slot >= 0 && brushes[axisOrder[slot]].active) {
                    brushes[axisOrder[slot]].active = false;
                    changed                         = true;
                } else {
                    for (auto & b : brushes) {
                        if (b.active) {
                            b.active = false;
                            changed  = true;
                        }
                    }
                }
            } else if (proxy.IsDragging(true)) {
                glm::vec2 const start = proxy.DraggingStartPoint(true);
                if (start != lastDragStart) {
                    lastDragStart = start;
                    dragMode      = DragMode::None;
                    dragSlot      = HitAxisBar(start, kBarHalfW * 2.0f);
                    if (dragSlot >= 0) {
                        auto & b     = brushes[axisOrder[dragSlot]];
                        float tStart = YToNorm(start.y);
                        if (b.active && std::abs(tStart - b.hi) <= 0.018f) {
                            dragMode   = DragMode::ResizeTop;
                            dragInitLo = b.lo;
                            dragInitHi = b.hi;
                        } else if (b.active && std::abs(tStart - b.lo) <= 0.018f) {
                            dragMode   = DragMode::ResizeBottom;
                            dragInitLo = b.lo;
                            dragInitHi = b.hi;
                        } else if (b.active && tStart > b.lo && tStart < b.hi) {
                            dragMode    = DragMode::MoveBrush;
                            dragAnchorT = tStart;
                            dragInitLo  = b.lo;
                            dragInitHi  = b.hi;
                        } else {
                            dragMode    = DragMode::CreateBrush;
                            dragAnchorT = tStart;
                            b           = { true, tStart, tStart };
                            changed     = true;
                        }
                    } else if ((dragSlot = HitAxisTitle(start)) >= 0) {
                        dragMode = DragMode::ReorderAxis;
                    }
                }

                if (dragMode != DragMode::None && dragSlot >= 0) {
                    auto & b   = brushes[axisOrder[dragSlot]];
                    float tCur = YToNorm(pos.y);
                    if (dragMode == DragMode::CreateBrush) {
                        float newLo = std::min(dragAnchorT, tCur);
                        float newHi = std::max(dragAnchorT, tCur);
                        if (newLo != b.lo || newHi != b.hi) {
                            b.lo = newLo;
                            b.hi = newHi;
                            changed = true;
                        }
                    } else if (dragMode == DragMode::ResizeTop) {
                        float newHi = std::max(tCur, dragInitLo + 0.005f);
                        if (newHi != b.hi) {
                            b.hi = newHi;
                            changed = true;
                        }
                    } else if (dragMode == DragMode::ResizeBottom) {
                        float newLo = std::min(tCur, dragInitHi - 0.005f);
                        if (newLo != b.lo) {
                            b.lo = newLo;
                            changed = true;
                        }
                    } else if (dragMode == DragMode::MoveBrush) {
                        float span  = dragInitHi - dragInitLo;
                        float newLo = std::clamp(dragInitLo + tCur - dragAnchorT, 0.f, 1.f - span);
                        float newHi = newLo + span;
                        if (newLo != b.lo || newHi != b.hi) {
                            b.lo = newLo;
                            b.hi = newHi;
                            changed = true;
                        }
                    } else if (dragMode == DragMode::ReorderAxis) {
                        float const stepX = (kXRight - kXLeft) / static_cast<float>(kNumAxes - 1);
                        while (dragSlot > 0 && pos.x < AxisX(dragSlot) - stepX * 0.55f) {
                            std::swap(axisOrder[dragSlot], axisOrder[dragSlot - 1]);
                            --dragSlot;
                            changed = true;
                        }
                        while (dragSlot < kNumAxes - 1 && pos.x > AxisX(dragSlot) + stepX * 0.55f) {
                            std::swap(axisOrder[dragSlot], axisOrder[dragSlot + 1]);
                            ++dragSlot;
                            changed = true;
                        }
                    }
                }
            } else if (dragMode != DragMode::None && (delta.x != 0.f || delta.y != 0.f)) {
                if (dragMode == DragMode::CreateBrush && dragSlot >= 0) {
                    auto & b = brushes[axisOrder[dragSlot]];
                    if (b.hi - b.lo < 0.004f) {
                        b.active = false;
                        changed  = true;
                    }
                }
                dragMode      = DragMode::None;
                dragSlot      = -1;
                lastDragStart = glm::vec2(-1.f);
            }

            if (proxy.IsHovering()) UpdateCursor(pos);
            return changed;
        }

        bool IsSelected(Car const & car) const {
            for (int d = 0; d < kNumAxes; ++d) {
                if (! brushes[d].active) continue;
                float n = ValueToNorm(GetCarDim(car, d), d);
                if (n < brushes[d].lo - 1e-5f || n > brushes[d].hi + 1e-5f) return false;
            }
            return true;
        }

        void Paint(Common::ImageRGB & canvas) const {
            SetBackGround(canvas, glm::vec4(1.f));

            std::vector<bool> selected(cars.size(), true);
            int               selectedCount = 0;
            bool              hasBrush      = std::any_of(brushes.begin(), brushes.end(), [](Brush const & b) { return b.active; });
            for (std::size_t i = 0; i < cars.size(); ++i) {
                selected[i] = ! hasBrush || IsSelected(cars[i]);
                if (selected[i]) ++selectedCount;
            }

            std::array<float, kNumAxes> axisX {};
            for (int s = 0; s < kNumAxes; ++s) axisX[s] = AxisX(s);

            auto drawPolyline = [&](Car const & car, glm::vec4 const & color, float width) {
                glm::vec2 prev(axisX[0], NormToY(ValueToNorm(GetCarDim(car, axisOrder[0]), axisOrder[0])));
                for (int s = 1; s < kNumAxes; ++s) {
                    int       dim = axisOrder[s];
                    glm::vec2 cur(axisX[s], NormToY(ValueToNorm(GetCarDim(car, dim), dim)));
                    DrawLine(canvas, color, prev, cur, width);
                    prev = cur;
                }
            };

            if (hasBrush) {
                for (std::size_t i = 0; i < cars.size(); ++i) {
                    if (! selected[i]) drawPolyline(cars[i], glm::vec4(0.78f, 0.80f, 0.84f, 0.24f), 0.85f);
                }
            }

            float const fgAlpha = selectedCount < 80 ? 0.82f : (selectedCount < 200 ? 0.68f : 0.56f);
            float const fgWidth = selectedCount < 80 ? 1.35f : 1.05f;
            for (std::size_t i = 0; i < cars.size(); ++i) {
                if (! selected[i]) continue;
                glm::vec3 c = ColorGradient(ValueToNorm(GetCarDim(cars[i], colorDim), colorDim));
                drawPolyline(cars[i], glm::vec4(c, fgAlpha), fgWidth);
            }

            for (int s = 0; s < kNumAxes; ++s) {
                int   dim     = axisOrder[s];
                float x       = axisX[s];
                bool  isColor = dim == colorDim;

                glm::vec4 const barFill = isColor
                    ? glm::vec4(0.60f, 0.43f, 0.49f, 0.72f)
                    : glm::vec4(0.84f, 0.85f, 0.87f, 0.65f);
                DrawFilledRect(canvas, barFill, glm::vec2(x - kBarHalfW, kYTop), glm::vec2(2.f * kBarHalfW, kYBottom - kYTop));
                DrawLine(canvas, glm::vec4(0.32f, 0.34f, 0.38f, 0.90f), glm::vec2(x, kYTop), glm::vec2(x, kYBottom), 1.0f);

                if (brushes[dim].active) {
                    float yHi = NormToY(brushes[dim].hi);
                    float yLo = NormToY(brushes[dim].lo);
                    float h   = std::max(yLo - yHi, 0.002f);
                    DrawFilledRect(canvas, glm::vec4(0.20f, 0.42f, 0.68f, 0.38f), glm::vec2(x - kBarHalfW * 1.15f, yHi), glm::vec2(2.3f * kBarHalfW, h));
                    DrawRect(canvas, glm::vec4(0.14f, 0.32f, 0.56f, 0.92f), glm::vec2(x - kBarHalfW * 1.15f, yHi), glm::vec2(2.3f * kBarHalfW, h), 1.2f);

                    float vHi = dispMin[dim] + brushes[dim].hi * (dispMax[dim] - dispMin[dim]);
                    float vLo = dispMin[dim] + brushes[dim].lo * (dispMax[dim] - dispMin[dim]);
                    PrintText(canvas, glm::vec4(0.12f, 0.25f, 0.45f, 1.f), glm::vec2(x, std::max(kYTop + 0.012f, yHi - 0.014f)), 0.014f, FormatVal(vHi, dim));
                    PrintText(canvas, glm::vec4(0.12f, 0.25f, 0.45f, 1.f), glm::vec2(x, std::min(kYBottom - 0.012f, yLo + 0.014f)), 0.014f, FormatVal(vLo, dim));
                }

                glm::vec4 const titleColor = isColor
                    ? glm::vec4(0.55f, 0.14f, 0.22f, 1.f)
                    : glm::vec4(0.15f, 0.16f, 0.18f, 1.f);
                PrintText(canvas, titleColor, glm::vec2(x, 0.045f), 0.0145f, kAxisNames[dim]);
                PrintText(canvas, glm::vec4(0.22f, 0.24f, 0.27f, 1.f), glm::vec2(x, 0.078f), 0.0145f, FormatVal(dispMax[dim], dim));
                PrintText(canvas, glm::vec4(0.22f, 0.24f, 0.27f, 1.f), glm::vec2(x, 0.935f), 0.0145f, FormatVal(dispMin[dim], dim));
            }
        }
    };

    bool PaintParallelCoordinates(Common::ImageRGB & input, InteractProxy const & proxy, std::vector<Car> const & data, bool force) {
        static CoordinateStates states(data);
        bool const changed = states.Update(proxy);
        if (! force && ! changed) return false;
        states.Paint(input);
        return true;
    }

    void LIC(ImageRGB & output, Common::ImageRGB const & noise, VectorField2D const & field, int const & step) {
        int const w = static_cast<int>(noise.GetSizeX());
        int const h = static_cast<int>(noise.GetSizeY());
        std::vector<float> kernel(static_cast<std::size_t>(std::max(step, 0)) + 1);
        for (int k = 0; k <= step; ++k) {
            float c = std::cos(.5f * std::numbers::pi_v<float> * static_cast<float>(k) / static_cast<float>(step + 1));
            kernel[static_cast<std::size_t>(k)] = c * c;
        }
        for (int j = 0; j < h; ++j) {
            for (int i = 0; i < w; ++i) {
                glm::vec3 sum       = static_cast<glm::vec3>(noise.At(static_cast<std::size_t>(i), static_cast<std::size_t>(j)));
                float     weightSum = 1.f;
                for (float dir : { 1.f, -1.f }) {
                    float x = static_cast<float>(i) + .5f;
                    float y = static_cast<float>(j) + .5f;
                    for (int k = 1; k <= step; ++k) {
                        auto cx = static_cast<std::uint32_t>(std::floor(x));
                        auto cy = static_cast<std::uint32_t>(std::floor(y));
                        glm::vec2 v = field.At(cx, cy) * dir;
                        float len = glm::length(v);
                        if (len < 1e-6f) break;
                        v /= len;
                        float tx = std::abs(v.x) > 1e-6f ? ((v.x > 0.f ? std::floor(x) + 1.f : std::ceil(x) - 1.f) - x) / v.x : 1e30f;
                        float ty = std::abs(v.y) > 1e-6f ? ((v.y > 0.f ? std::floor(y) + 1.f : std::ceil(y) - 1.f) - y) / v.y : 1e30f;
                        float dt = std::min(tx, ty) + 1e-3f;
                        x += v.x * dt;
                        y += v.y * dt;
                        int nx = static_cast<int>(std::floor(x));
                        int ny = static_cast<int>(std::floor(y));
                        if (nx < 0 || nx >= w || ny < 0 || ny >= h) break;
                        float kw = kernel[static_cast<std::size_t>(k)];
                        sum += static_cast<glm::vec3>(noise.At(static_cast<std::size_t>(nx), static_cast<std::size_t>(ny))) * kw;
                        weightSum += kw;
                    }
                }
                output.At(static_cast<std::size_t>(i), static_cast<std::size_t>(j)) = glm::clamp(sum / weightSum, 0.f, 1.f);
            }
        }
    }
};
