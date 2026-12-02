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

    namespace {
        constexpr int kNumAxes = 7;

        constexpr std::array<char const *, kNumAxes> kAxisNames = {
            "cylinders",
            "displacement",
            "weight",
            "horsepower",
            "acceleration (0-60 mph)",
            "mileage",
            "year",
        };

        float GetCarDim(Car const & car, int dim) {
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

        std::string FormatVal(float v, int dim) {
            std::ostringstream oss;
            if (dim == 0 || dim == 2 || dim == 6) {
                oss << static_cast<int>(std::round(v));
            } else if (std::abs(v - std::round(v)) < 0.05f) {
                oss << static_cast<int>(std::round(v));
            } else {
                oss << std::fixed << std::setprecision(1) << v;
            }
            return oss.str();
        }

        glm::vec3 ColorGradient(float t) {
            t = std::clamp(t, 0.f, 1.f);
            // Steel-blue (low) -> dusty-mauve (mid) -> crimson-red (high), matching Protovis cars style
            glm::vec3 const cLow(0.24f, 0.39f, 0.62f);
            glm::vec3 const cMid(0.50f, 0.35f, 0.48f);
            glm::vec3 const cHigh(0.69f, 0.14f, 0.21f);
            if (t < 0.5f) {
                return glm::mix(cLow, cMid, t * 2.f);
            }
            return glm::mix(cMid, cHigh, (t - 0.5f) * 2.f);
        }
    } // namespace

    struct CoordinateStates {
        struct AxisRange {
            float rawMin = 0.f;
            float rawMax = 1.f;
            float dispMin = 0.f;
            float dispMax = 1.f;
        };

        struct Brush {
            bool  active = false;
            float lo     = 0.f; // normalized [0, 1], 0 = bottom (dispMin), 1 = top (dispMax)
            float hi     = 1.f;
        };

        enum class DragMode {
            None,
            CreateBrush,
            MoveBrush,
            ResizeTop,
            ResizeBottom,
            ReorderAxis,
        };

        static constexpr float kXLeft    = 0.072f;
        static constexpr float kXRight   = 0.928f;
        static constexpr float kYTop     = 0.102f;
        static constexpr float kYBottom  = 0.896f;
        static constexpr float kBarHalfW = 0.0085f;

        std::vector<Car>             cars;
        std::array<AxisRange, kNumAxes> ranges {};
        std::array<int, kNumAxes>    axisOrder { 0, 1, 2, 3, 4, 5, 6 };
        std::array<Brush, kNumAxes>  brushes {};
        int                          colorDim      = 5; // default: mileage
        DragMode                     dragMode      = DragMode::None;
        int                          dragSlot      = -1;
        glm::vec2                    lastDragStart = glm::vec2(-1.f);
        float                        dragAnchorT   = 0.f;
        float                        dragInitLo    = 0.f;
        float                        dragInitHi    = 1.f;

        explicit CoordinateStates(std::vector<Car> const & data) {
            ResetData(data);
        }

        void ResetData(std::vector<Car> const & data) {
            cars = data;
            if (cars.empty()) {
                for (int d = 0; d < kNumAxes; ++d) {
                    ranges[d] = { 0.f, 1.f, 0.f, 1.f };
                }
                return;
            }
            for (int d = 0; d < kNumAxes; ++d) {
                float rmin = GetCarDim(cars[0], d);
                float rmax = rmin;
                for (auto const & car : cars) {
                    float v = GetCarDim(car, d);
                    rmin = std::min(rmin, v);
                    rmax = std::max(rmax, v);
                }
                float span = rmax - rmin;
                float pad  = (span > 1e-5f) ? (0.1f * span) : 1.f;
                ranges[d].rawMin  = rmin;
                ranges[d].rawMax  = rmax;
                ranges[d].dispMin = std::floor(rmin - pad);
                ranges[d].dispMax = std::ceil(rmax + pad);
                if (ranges[d].dispMax <= ranges[d].dispMin) {
                    ranges[d].dispMax = ranges[d].dispMin + 1.f;
                }
            }
        }

        float AxisX(int slot) const {
            float t = static_cast<float>(slot) / static_cast<float>(kNumAxes - 1);
            return kXLeft + t * (kXRight - kXLeft);
        }

        float ValueToNorm(float val, int dim) const {
            auto const & r = ranges[dim];
            return std::clamp((val - r.dispMin) / (r.dispMax - r.dispMin), 0.f, 1.f);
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
            if (! ImGui::GetCurrentContext()) return;
            if (dragMode == DragMode::MoveBrush || dragMode == DragMode::ResizeTop ||
                dragMode == DragMode::ResizeBottom || dragMode == DragMode::CreateBrush) {
                ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeNS);
                return;
            }
            if (dragMode == DragMode::ReorderAxis) {
                ImGui::SetMouseCursor(ImGuiMouseCursor_Hand);
                return;
            }
            int barSlot = HitAxisBar(pos);
            if (barSlot >= 0) {
                ImGui::SetMouseCursor(ImGuiMouseCursor_ResizeNS);
                return;
            }
            if (HitAxisTitle(pos) >= 0) {
                ImGui::SetMouseCursor(ImGuiMouseCursor_Hand);
                return;
            }
            ImGui::SetMouseCursor(ImGuiMouseCursor_Arrow);
        }

        bool Update(InteractProxy const & proxy) {
            bool changed = false;
            glm::vec2 const pos   = proxy.MousePos();
            glm::vec2 const delta = proxy.MouseDeltaPos();

            if (proxy.IsHovering()) {
                UpdateCursor(pos);
            }

            // Left click: switch color dimension (or clear brush if clicking an already-selected brushed axis)
            if (proxy.IsClicking(true)) {
                dragMode = DragMode::None;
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
                return changed;
            }

            // Right click: clear targeted brush if active, otherwise clear all active brushes
            if (proxy.IsClicking(false)) {
                dragMode = DragMode::None;
                int slot = HitAxisBar(pos, kBarHalfW * 2.2f);
                if (slot >= 0 && brushes[axisOrder[slot]].active) {
                    brushes[axisOrder[slot]].active = false;
                    changed                         = true;
                } else {
                    for (int d = 0; d < kNumAxes; ++d) {
                        if (brushes[d].active) {
                            brushes[d].active = false;
                            changed           = true;
                        }
                    }
                }
                return changed;
            }

            // Left drag: create/resize/move brush on axis bars, or reorder axes by dragging titles
            if (proxy.IsDragging(true)) {
                glm::vec2 const start = proxy.DraggingStartPoint(true);
                if (start != lastDragStart) {
                    lastDragStart = start;
                    dragMode      = DragMode::None;
                    dragSlot      = -1;

                    int barSlot = HitAxisBar(start, kBarHalfW * 2.0f);
                    if (barSlot >= 0) {
                        dragSlot    = barSlot;
                        int   dim   = axisOrder[barSlot];
                        float tStart = YToNorm(start.y);
                        auto & b    = brushes[dim];
                        constexpr float kEdgeTol = 0.018f;
                        if (b.active && std::abs(tStart - b.hi) <= kEdgeTol) {
                            dragMode   = DragMode::ResizeTop;
                            dragInitLo = b.lo;
                            dragInitHi = b.hi;
                        } else if (b.active && std::abs(tStart - b.lo) <= kEdgeTol) {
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
                            b.active    = true;
                            b.lo        = tStart;
                            b.hi        = tStart;
                            changed     = true;
                        }
                    } else {
                        int titleSlot = HitAxisTitle(start);
                        if (titleSlot >= 0) {
                            dragMode = DragMode::ReorderAxis;
                            dragSlot = titleSlot;
                        }
                    }
                }

                if (dragMode != DragMode::None && dragSlot >= 0) {
                    int dim = axisOrder[dragSlot];
                    auto & b = brushes[dim];
                    float tCur = YToNorm(pos.y);

                    if (dragMode == DragMode::CreateBrush) {
                        float newLo = std::min(dragAnchorT, tCur);
                        float newHi = std::max(dragAnchorT, tCur);
                        if (newLo != b.lo || newHi != b.hi) {
                            b.lo    = newLo;
                            b.hi    = newHi;
                            changed = true;
                        }
                    } else if (dragMode == DragMode::ResizeTop) {
                        float newHi = std::max(tCur, dragInitLo + 0.005f);
                        if (newHi != b.hi) {
                            b.hi    = newHi;
                            changed = true;
                        }
                    } else if (dragMode == DragMode::ResizeBottom) {
                        float newLo = std::min(tCur, dragInitHi - 0.005f);
                        if (newLo != b.lo) {
                            b.lo    = newLo;
                            changed = true;
                        }
                    } else if (dragMode == DragMode::MoveBrush) {
                        float span = dragInitHi - dragInitLo;
                        float shift = tCur - dragAnchorT;
                        float newLo = std::clamp(dragInitLo + shift, 0.f, 1.f - span);
                        float newHi = newLo + span;
                        if (newLo != b.lo || newHi != b.hi) {
                            b.lo    = newLo;
                            b.hi    = newHi;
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
                // Mouse moved without left button held -> previous drag finished
                if (dragSlot >= 0 && (dragMode == DragMode::CreateBrush)) {
                    int dim = axisOrder[dragSlot];
                    if (brushes[dim].hi - brushes[dim].lo < 0.004f) {
                        brushes[dim].active = false;
                        changed             = true;
                    }
                }
                dragMode = DragMode::None;
                dragSlot = -1;
            }

            if (proxy.IsHovering()) {
                UpdateCursor(pos);
            }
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
            SetBackGround(canvas, glm::vec4(1.f, 1.f, 1.f, 1.f));
            if (cars.empty()) return;

            std::vector<bool> selected(cars.size(), true);
            int               selectedCount = 0;
            bool              hasBrush      = false;
            for (int d = 0; d < kNumAxes; ++d) {
                if (brushes[d].active) {
                    hasBrush = true;
                    break;
                }
            }

            for (std::size_t i = 0; i < cars.size(); ++i) {
                bool ok = ! hasBrush || IsSelected(cars[i]);
                selected[i] = ok;
                if (ok) ++selectedCount;
            }

            // Precompute axis x positions and per-car normalized y positions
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

            // Pass 1: unselected background lines
            if (hasBrush) {
                glm::vec4 const bgLineColor(0.78f, 0.80f, 0.84f, 0.24f);
                for (std::size_t i = 0; i < cars.size(); ++i) {
                    if (! selected[i]) drawPolyline(cars[i], bgLineColor, 0.85f);
                }
            }

            // Pass 2: selected foreground lines colored by colorDim
            float const fgAlpha = (selectedCount < 80) ? 0.82f : ((selectedCount < 200) ? 0.68f : 0.56f);
            float const fgWidth = (selectedCount < 80) ? 1.35f : 1.05f;
            for (std::size_t i = 0; i < cars.size(); ++i) {
                if (! selected[i]) continue;
                float     t = ValueToNorm(GetCarDim(cars[i], colorDim), colorDim);
                glm::vec3 c = ColorGradient(t);
                drawPolyline(cars[i], glm::vec4(c, fgAlpha), fgWidth);
            }

            // Pass 3: axis bars, center spines, brushes, titles, and bounds
            for (int s = 0; s < kNumAxes; ++s) {
                int   dim  = axisOrder[s];
                float x    = axisX[s];
                bool  isColor = (dim == colorDim);

                glm::vec4 const barFill = isColor
                    ? glm::vec4(0.60f, 0.43f, 0.49f, 0.72f)
                    : glm::vec4(0.84f, 0.85f, 0.87f, 0.65f);
                DrawFilledRect(canvas, barFill, glm::vec2(x - kBarHalfW, kYTop), glm::vec2(2.f * kBarHalfW, kYBottom - kYTop));
                DrawLine(canvas, glm::vec4(0.32f, 0.34f, 0.38f, 0.90f), glm::vec2(x, kYTop), glm::vec2(x, kYBottom), 1.0f);

                // Brush overlay on axis
                if (brushes[dim].active) {
                    float yHi = NormToY(brushes[dim].hi);
                    float yLo = NormToY(brushes[dim].lo);
                    float h   = std::max(yLo - yHi, 0.002f);
                    DrawFilledRect(canvas, glm::vec4(0.20f, 0.42f, 0.68f, 0.38f), glm::vec2(x - kBarHalfW * 1.15f, yHi), glm::vec2(2.3f * kBarHalfW, h));
                    DrawRect(canvas, glm::vec4(0.14f, 0.32f, 0.56f, 0.92f), glm::vec2(x - kBarHalfW * 1.15f, yHi), glm::vec2(2.3f * kBarHalfW, h), 1.2f);

                    float vHi = ranges[dim].dispMin + brushes[dim].hi * (ranges[dim].dispMax - ranges[dim].dispMin);
                    float vLo = ranges[dim].dispMin + brushes[dim].lo * (ranges[dim].dispMax - ranges[dim].dispMin);
                    PrintText(canvas, glm::vec4(0.12f, 0.25f, 0.45f, 1.f), glm::vec2(x, std::max(kYTop + 0.012f, yHi - 0.014f)), 0.014f, FormatVal(vHi, dim));
                    PrintText(canvas, glm::vec4(0.12f, 0.25f, 0.45f, 1.f), glm::vec2(x, std::min(kYBottom - 0.012f, yLo + 0.014f)), 0.014f, FormatVal(vLo, dim));
                }

                // Axis title and bounds
                glm::vec4 const titleColor = isColor
                    ? glm::vec4(0.55f, 0.14f, 0.22f, 1.f)
                    : glm::vec4(0.15f, 0.16f, 0.18f, 1.f);
                PrintText(canvas, titleColor, glm::vec2(x, 0.044f), 0.0145f, kAxisNames[dim]);
                PrintText(canvas, glm::vec4(0.22f, 0.24f, 0.27f, 1.f), glm::vec2(x, 0.076f), 0.0145f, FormatVal(ranges[dim].dispMax, dim));
                PrintText(canvas, glm::vec4(0.22f, 0.24f, 0.27f, 1.f), glm::vec2(x, 0.922f), 0.0145f, FormatVal(ranges[dim].dispMin, dim));
            }

            // Status / interaction hint footer
            std::ostringstream status;
            status << "Selected: " << selectedCount << " / " << cars.size()
                   << "   |   Color axis: " << kAxisNames[colorDim]
                   << "   |   L-click axis: color   |   L-drag bar: brush   |   L-drag title: reorder   |   R-click: clear";
            PrintText(canvas, glm::vec4(0.32f, 0.34f, 0.38f, 1.f), glm::vec2(0.5f, 0.966f), 0.0135f, status.str());
        }
    };

    bool PaintParallelCoordinates(Common::ImageRGB & input, InteractProxy const & proxy, std::vector<Car> const & data, bool force) {
        static CoordinateStates states(data);
        if (states.cars.size() != data.size()) {
            states.ResetData(data);
            force = true;
        }
        bool const changed = states.Update(proxy);
        if (! force && ! changed) return false;
        states.Paint(input);
        return true;
    }

    void LIC(ImageRGB & output, Common::ImageRGB const & noise, VectorField2D const & field, int const & step) {
        std::size_t const w = noise.GetSizeX();
        std::size_t const h = noise.GetSizeY();
        if (w == 0 || h == 0) return;

        if (output.GetSizeX() != w || output.GetSizeY() != h) {
            output = ImageRGB(w, h);
        }

        if (step <= 0) {
            for (std::size_t y = 0; y < h; ++y) {
                for (std::size_t x = 0; x < w; ++x) {
                    output.At(x, y) = static_cast<glm::vec3>(noise.At(x, y));
                }
            }
            return;
        }

        // Pre-decode noise image into flat float RGB array
        std::vector<glm::vec3> noiseBuf(w * h);
        for (std::size_t y = 0; y < h; ++y) {
            for (std::size_t x = 0; x < w; ++x) {
                noiseBuf[y * w + x] = static_cast<glm::vec3>(noise.At(x, y));
            }
        }

        // Precompute Hann-like smooth convolution weights for k = 0..step
        std::vector<float> kernel(static_cast<std::size_t>(step) + 1);
        for (int k = 0; k <= step; ++k) {
            float const c = std::cos(0.5f * std::numbers::pi_v<float> * static_cast<float>(k) / static_cast<float>(step + 1));
            kernel[static_cast<std::size_t>(k)] = c * c;
        }

        int const iw = static_cast<int>(w);
        int const ih = static_cast<int>(h);

        for (int j = 0; j < ih; ++j) {
            for (int i = 0; i < iw; ++i) {
                glm::vec3 acc(0.f);
                float     weightSum = 0.f;

                for (float dir : { 1.f, -1.f }) {
                    float x      = static_cast<float>(i) + 0.5f;
                    float y      = static_cast<float>(j) + 0.5f;
                    int   cx     = i;
                    int   cy     = j;
                    int   prevCx = -1;
                    int   prevCy = -1;

                    for (int k = 0; k <= step; ++k) {
                        glm::vec2 const v   = field.At(static_cast<std::uint32_t>(cx), static_cast<std::uint32_t>(cy)) * dir;
                        float const     len = std::hypot(v.x, v.y);
                        if (len < 1e-6f) break;

                        float const ux = v.x / len;
                        float const uy = v.y / len;

                        float tx = 1e30f;
                        if (ux > 1e-6f)       tx = (static_cast<float>(cx + 1) - x) / ux;
                        else if (ux < -1e-6f) tx = (static_cast<float>(cx) - x) / ux;

                        float ty = 1e30f;
                        if (uy > 1e-6f)       ty = (static_cast<float>(cy + 1) - y) / uy;
                        else if (uy < -1e-6f) ty = (static_cast<float>(cy) - y) / uy;

                        float const dt   = std::clamp(std::min(tx, ty), 0.f, 1.42f);
                        float const wSeg = std::max(dt, 1e-4f) * kernel[static_cast<std::size_t>(k)];
                        acc += noiseBuf[static_cast<std::size_t>(cy) * w + static_cast<std::size_t>(cx)] * wSeg;
                        weightSum += wSeg;

                        int nextCx = cx;
                        int nextCy = cy;
                        constexpr float kBoundaryTol = 1e-6f;
                        if (tx <= ty + kBoundaryTol) {
                            nextCx += (ux >= 0.f) ? 1 : -1;
                        }
                        if (ty <= tx + kBoundaryTol) {
                            nextCy += (uy >= 0.f) ? 1 : -1;
                        }

                        if (nextCx < 0 || nextCx >= iw || nextCy < 0 || nextCy >= ih) break;
                        if (nextCx == prevCx && nextCy == prevCy) break;

                        x = std::clamp(x + ux * dt, static_cast<float>(nextCx), static_cast<float>(nextCx + 1));
                        y = std::clamp(y + uy * dt, static_cast<float>(nextCy), static_cast<float>(nextCy + 1));
                        prevCx = cx;
                        prevCy = cy;
                        cx     = nextCx;
                        cy     = nextCy;
                    }
                }

                output.At(static_cast<std::size_t>(i), static_cast<std::size_t>(j)) =
                    (weightSum > 1e-7f) ? glm::clamp(acc / weightSum, glm::vec3(0.f), glm::vec3(1.f))
                                        : noiseBuf[static_cast<std::size_t>(j) * w + static_cast<std::size_t>(i)];
            }
        }
    }
}; // namespace VCX::Labs::Visualization
