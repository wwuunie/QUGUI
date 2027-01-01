// dear imgui, v1.93.2 WIP - XQU FX subsystem
// Continuous curvature (G2 squircle) corners, Twin/Glasense-inspired soft glass materials & shadows,
// exact physical springs, non-linear widget/text warps, oblique & gradient typography,
// smooth window drag/scroll/overscroll/slider curves, liquid touch feedback,
// smooth color transitions and anchor-origin ("from where it came, back to where it came") popup/menu animations.
//
// Add this file to your build alongside imgui.cpp, imgui_draw.cpp, imgui_tables.cpp, imgui_widgets.cpp.

#if defined(_MSC_VER) && !defined(_CRT_SECURE_NO_WARNINGS)
#define _CRT_SECURE_NO_WARNINGS
#endif

#ifndef IMGUI_DEFINE_MATH_OPERATORS
#define IMGUI_DEFINE_MATH_OPERATORS
#endif

#include "imgui.h"
#ifndef IMGUI_DISABLE
#include "imgui_internal.h"

#include <math.h>
#include <stdio.h>

//-----------------------------------------------------------------------------
// [SECTION] Internal helpers (math, colors, exact spring solver, storage GC)
//-----------------------------------------------------------------------------

static inline float FxClamp01(float v) { return (v < 0.0f) ? 0.0f : (v > 1.0f) ? 1.0f : v; }

static inline float FxDistSq(const ImVec2& a, const ImVec2& b)
{
    const float dx = b.x - a.x;
    const float dy = b.y - a.y;
    return dx * dx + dy * dy;
}

static inline float FxColorLuma(ImU32 col)
{
    const float r = (float)((col >> IM_COL32_R_SHIFT) & 0xFF) / 255.0f;
    const float g = (float)((col >> IM_COL32_G_SHIFT) & 0xFF) / 255.0f;
    const float b = (float)((col >> IM_COL32_B_SHIFT) & 0xFF) / 255.0f;
    return 0.2126f * r + 0.7152f * g + 0.0722f * b;
}

static inline ImU32 FxLerpColor(ImU32 c0, ImU32 c1, float t)
{
    t = FxClamp01(t);
    const int r0 = (int)((c0 >> IM_COL32_R_SHIFT) & 0xFF);
    const int g0 = (int)((c0 >> IM_COL32_G_SHIFT) & 0xFF);
    const int b0 = (int)((c0 >> IM_COL32_B_SHIFT) & 0xFF);
    const int a0 = (int)((c0 >> IM_COL32_A_SHIFT) & 0xFF);
    const int r1 = (int)((c1 >> IM_COL32_R_SHIFT) & 0xFF);
    const int g1 = (int)((c1 >> IM_COL32_G_SHIFT) & 0xFF);
    const int b1 = (int)((c1 >> IM_COL32_B_SHIFT) & 0xFF);
    const int a1 = (int)((c1 >> IM_COL32_A_SHIFT) & 0xFF);
    const int r = (int)(r0 + (r1 - r0) * t + 0.5f);
    const int g = (int)(g0 + (g1 - g0) * t + 0.5f);
    const int b = (int)(b0 + (b1 - b0) * t + 0.5f);
    const int a = (int)(a0 + (a1 - a0) * t + 0.5f);
    return IM_COL32(r, g, b, a);
}

static inline ImU32 FxApplyGradientColor(ImU32 base_col, ImU32 grad_col, bool multiply)
{
    const ImU32 br = (base_col >> IM_COL32_R_SHIFT) & 0xFF;
    const ImU32 bg = (base_col >> IM_COL32_G_SHIFT) & 0xFF;
    const ImU32 bb = (base_col >> IM_COL32_B_SHIFT) & 0xFF;
    const ImU32 ba = (base_col >> IM_COL32_A_SHIFT) & 0xFF;
    const ImU32 gr = (grad_col >> IM_COL32_R_SHIFT) & 0xFF;
    const ImU32 gg = (grad_col >> IM_COL32_G_SHIFT) & 0xFF;
    const ImU32 gb = (grad_col >> IM_COL32_B_SHIFT) & 0xFF;
    const ImU32 ga = (grad_col >> IM_COL32_A_SHIFT) & 0xFF;
    const ImU32 oa = (ba * ga + 127) / 255;
    if (multiply)
    {
        const ImU32 or_ = (br * gr + 127) / 255;
        const ImU32 og  = (bg * gg + 127) / 255;
        const ImU32 ob  = (bb * gb + 127) / 255;
        return IM_COL32(or_, og, ob, oa);
    }
    return IM_COL32(gr, gg, gb, oa);
}

static inline ImU32 FxMulAlpha(ImU32 col, float alpha)
{
    if (alpha >= 0.9999f)
        return col;
    if (alpha <= 0.0f)
        return col & ~IM_COL32_A_MASK;
    ImU32 a = (col >> IM_COL32_A_SHIFT) & 0xFF;
    a = (ImU32)(a * alpha + 0.5f);
    if (a > 255) a = 255;
    return (col & ~IM_COL32_A_MASK) | (a << IM_COL32_A_SHIFT);
}

static inline ImU32 FxHashU32(ImU32 x)
{
    x ^= x >> 16;
    x *= 0x7FEB352Du;
    x ^= x >> 15;
    x *= 0x846CA68Bu;
    x ^= x >> 16;
    return x;
}

static inline float FxHashFloatSigned(ImU32 seed)
{
    return ((float)(FxHashU32(seed) & 0x00FFFFFFu) / (float)0x007FFFFFu) - 1.0f;
}

// Exact analytical damped harmonic oscillator solver (unconditionally stable for any stiffness and dt).
// Solves: x'' + 2 * zeta * omega * x' + omega^2 * (x - target) = 0
static bool FxStepSpring1D(float& val, float& vel, float target, const ImGuiSpring& spring, float dt, float pos_eps = 1e-4f, float vel_eps = 1e-3f)
{
    const float x0 = val - target;
    const float v0 = vel;
    if (fabsf(x0) <= pos_eps && fabsf(v0) <= vel_eps)
    {
        val = target;
        vel = 0.0f;
        return true;
    }
    if (spring.Stiffness <= 0.0f)
    {
        val = target;
        vel = 0.0f;
        return true;
    }
    dt = ImClamp(dt, 0.0f, 0.1f);
    if (dt <= 0.0f)
        return false;

    const float omega = sqrtf(spring.Stiffness);
    const float zeta = ImMax(spring.DampingRatio, 0.001f);
    float x, v;

    if (zeta < 0.9995f)
    {
        const float omega_d = omega * sqrtf(1.0f - zeta * zeta);
        const float decay = expf(-zeta * omega * dt);
        const float c1 = x0;
        const float c2 = (v0 + zeta * omega * x0) / omega_d;
        const float cos_t = cosf(omega_d * dt);
        const float sin_t = sinf(omega_d * dt);
        x = decay * (c1 * cos_t + c2 * sin_t);
        v = decay * ((c2 * omega_d - c1 * zeta * omega) * cos_t - (c1 * omega_d + c2 * zeta * omega) * sin_t);
    }
    else if (zeta <= 1.0005f)
    {
        const float decay = expf(-omega * dt);
        const float c1 = x0;
        const float c2 = v0 + omega * x0;
        x = decay * (c1 + c2 * dt);
        v = decay * (c2 - omega * (c1 + c2 * dt));
    }
    else
    {
        const float sq = sqrtf(zeta * zeta - 1.0f);
        const float r1 = -omega * (zeta - sq);
        const float r2 = -omega * (zeta + sq);
        const float c1 = (v0 - r2 * x0) / (r1 - r2);
        const float c2 = x0 - c1;
        const float e1 = expf(r1 * dt);
        const float e2 = expf(r2 * dt);
        x = c1 * e1 + c2 * e2;
        v = c1 * r1 * e1 + c2 * r2 * e2;
    }

    val = target + x;
    vel = v;
    if (fabsf(x) <= pos_eps && fabsf(v) <= vel_eps)
    {
        val = target;
        vel = 0.0f;
        return true;
    }
    return false;
}

static inline bool FxWarpNeedsCenter(ImDrawWarpType type)
{
    return type == ImDrawWarpType_Bulge || type == ImDrawWarpType_Twist || type == ImDrawWarpType_Bend || type == ImDrawWarpType_Tilt || type == ImDrawWarpType_Ripple;
}

static inline float FxEaseTowardLimit(float extent, float limit)
{
    return (extent <= 0.0f) ? extent : limit * tanhf(extent / limit);
}

static inline void FxBoundAxis(float length, float& translation, float& scale, float limit)
{
    const float grow = length * (scale - 1.0f) * 0.5f;
    const float far_e = FxEaseTowardLimit(grow + translation, limit);
    const float near_e = FxEaseTowardLimit(grow - translation, limit);
    translation = (far_e - near_e) * 0.5f;
    scale = 1.0f + (far_e + near_e) / length;
}

//-----------------------------------------------------------------------------
// [SECTION] ImGuiSpring & ImGui::Ease
//-----------------------------------------------------------------------------

ImGuiSpring ImGuiSpring::FromDuration(float duration, float bounce)
{
    if (duration < 0.001f)
        duration = 0.001f;
    const float safe_bounce = ImClamp(bounce, -0.9999f, 0.9999f);
    const float omega = (2.0f * IM_PI) / duration;
    const float stiffness = omega * omega;
    const float damping_ratio = (safe_bounce >= 0.0f) ? (1.0f - safe_bounce) : (1.0f / (1.0f + safe_bounce));
    return ImGuiSpring(stiffness, damping_ratio);
}

float ImGui::Ease(ImGuiEase ease, float t)
{
    t = FxClamp01(t);
    switch (ease)
    {
    default:
    case ImGuiEase_Linear:      return t;
    case ImGuiEase_InQuad:      return t * t;
    case ImGuiEase_OutQuad:     return 1.0f - (1.0f - t) * (1.0f - t);
    case ImGuiEase_InOutQuad:   return (t < 0.5f) ? (2.0f * t * t) : (1.0f - 2.0f * (1.0f - t) * (1.0f - t));
    case ImGuiEase_InCubic:     return t * t * t;
    case ImGuiEase_OutCubic:    { float u = 1.0f - t; return 1.0f - u * u * u; }
    case ImGuiEase_InOutCubic:  { float u = -2.0f * t + 2.0f; return (t < 0.5f) ? (4.0f * t * t * t) : (1.0f - u * u * u * 0.5f); }
    case ImGuiEase_OutQuart:    { float u = 1.0f - t; float u2 = u * u; return 1.0f - u2 * u2; }
    case ImGuiEase_InOutQuart:  { float u = -2.0f * t + 2.0f; float u2 = u * u; return (t < 0.5f) ? (8.0f * t * t * t * t) : (1.0f - u2 * u2 * 0.5f); }
    case ImGuiEase_InSine:      return 1.0f - cosf(t * IM_PI * 0.5f);
    case ImGuiEase_OutSine:     return sinf(t * IM_PI * 0.5f);
    case ImGuiEase_InOutSine:   return -(cosf(IM_PI * t) - 1.0f) * 0.5f;
    case ImGuiEase_OutExpo:     return (t >= 1.0f) ? 1.0f : (1.0f - powf(2.0f, -10.0f * t));
    case ImGuiEase_InOutExpo:
        if (t <= 0.0f) return 0.0f;
        if (t >= 1.0f) return 1.0f;
        return (t < 0.5f) ? (powf(2.0f, 20.0f * t - 10.0f) * 0.5f) : ((2.0f - powf(2.0f, -20.0f * t + 10.0f)) * 0.5f);
    case ImGuiEase_InBack:
    {
        const float c1 = 1.70158f;
        const float c3 = c1 + 1.0f;
        return c3 * t * t * t - c1 * t * t;
    }
    case ImGuiEase_OutBack:
    {
        const float c1 = 1.70158f;
        const float c3 = c1 + 1.0f;
        const float u = t - 1.0f;
        return 1.0f + c3 * u * u * u + c1 * u * u;
    }
    case ImGuiEase_InOutBack:
    {
        const float c1 = 1.70158f;
        const float c2 = c1 * 1.525f;
        if (t < 0.5f)
            return ((2.0f * t) * (2.0f * t) * ((c2 + 1.0f) * 2.0f * t - c2)) * 0.5f;
        const float u = 2.0f * t - 2.0f;
        return (u * u * ((c2 + 1.0f) * u + c2) + 2.0f) * 0.5f;
    }
    case ImGuiEase_OutElastic:
    {
        if (t <= 0.0f) return 0.0f;
        if (t >= 1.0f) return 1.0f;
        const float c4 = (2.0f * IM_PI) / 3.0f;
        return powf(2.0f, -10.0f * t) * sinf((t * 10.0f - 0.75f) * c4) + 1.0f;
    }
    case ImGuiEase_OutBounce:
    {
        const float n1 = 7.5625f;
        const float d1 = 2.75f;
        if (t < 1.0f / d1)
            return n1 * t * t;
        else if (t < 2.0f / d1)
        {
            float u = t - 1.5f / d1;
            return n1 * u * u + 0.75f;
        }
        else if (t < 2.5f / d1)
        {
            float u = t - 2.25f / d1;
            return n1 * u * u + 0.9375f;
        }
        else
        {
            float u = t - 2.625f / d1;
            return n1 * u * u + 0.984375f;
        }
    }
    }
}

//-----------------------------------------------------------------------------
// [SECTION] G2 Continuous Curvature Rounded Rectangle (Apple / Figma / Kyant Squircle)
//-----------------------------------------------------------------------------

// Builds a strictly convex, clockwise (CW) G2-continuous Superellipse (Apple / Twin Squircle) outline with per-corner radii (TL, TR, BR, BL).
// - smoothing == 0.0f -> exact circular arc (exponent e = 2.0, entry p = r).
// - smoothing == 0.60f -> Apple iOS / Kyant continuous corner (entry p = 1.528*r, e ~= 3.26, kappa(0) == 0).
// - smoothing == 1.00f -> ultra-smooth squircle (entry p = 1.88*r, e ~= 4.10).
// - Visually preserves nominal corner depth at 45 deg (0.2929*r) while sweeping smoothly into straight edges.
static void FxBuildContinuousRectPointsPerCorner(const ImVec2& rect_min, const ImVec2& rect_max, const ImVec4& corner_radii, float smoothing, ImVector<ImVec2>& out)
{
    out.resize(0);
    const float x0 = rect_min.x, y0 = rect_min.y;
    const float x1 = rect_max.x, y1 = rect_max.y;
    const float w = x1 - x0;
    const float h = y1 - y0;
    if (w <= 0.0f || h <= 0.0f)
        return;

    float r[4] = {
        (corner_radii.x >= 0.5f) ? corner_radii.x : 0.0f,
        (corner_radii.y >= 0.5f) ? corner_radii.y : 0.0f,
        (corner_radii.z >= 0.5f) ? corner_radii.z : 0.0f,
        (corner_radii.w >= 0.5f) ? corner_radii.w : 0.0f,
    };
    if (r[0] < 0.5f && r[1] < 0.5f && r[2] < 0.5f && r[3] < 0.5f)
    {
        out.reserve(4);
        out.push_back(ImVec2(x0, y0));
        out.push_back(ImVec2(x1, y0));
        out.push_back(ImVec2(x1, y1));
        out.push_back(ImVec2(x0, y1));
        return;
    }

    auto clamp_edge = [](float& ra, float& rb, float len)
    {
        const float sum = ra + rb;
        if (sum > len && sum > 1e-4f)
        {
            const float s = len / sum;
            ra *= s;
            rb *= s;
        }
    };
    clamp_edge(r[0], r[1], w); // top
    clamp_edge(r[3], r[2], w); // bottom
    clamp_edge(r[0], r[3], h); // left
    clamp_edge(r[1], r[2], h); // right

    const float smooth = FxClamp01(smoothing);
    out.reserve(64);

    auto push_dedup = [&](const ImVec2& pt)
    {
        if (out.Size == 0 || FxDistSq(out.back(), pt) > 1e-4f)
            out.push_back(pt);
    };

    // Corner definitions in CW order: TL (0), TR (1), BR (2), BL (3)
    const ImVec2 V[4]     = { ImVec2(x0, y0), ImVec2(x1, y0), ImVec2(x1, y1), ImVec2(x0, y1) };
    const ImVec2 U_in[4]  = { ImVec2(0, 1),   ImVec2(-1, 0),  ImVec2(0, -1),  ImVec2(1, 0) };
    const ImVec2 U_out[4] = { ImVec2(1, 0),   ImVec2(0, 1),   ImVec2(-1, 0),  ImVec2(0, -1) };
    const float  E_in[4]  = { h, w, h, w };
    const float  E_out[4] = { w, h, w, h };

    for (int k = 0; k < 4; k++)
    {
        const float rk = r[k];
        const ImVec2 vk = V[k];
        if (rk < 0.5f)
        {
            push_dedup(vk);
            continue;
        }

        const int prev_k = (k + 3) & 3;
        const int next_k = (k + 1) & 3;
        const float avail_in  = (r[prev_k] >= 0.5f) ? (E_in[k]  * 0.5f) : E_in[k];
        const float avail_out = (r[next_k] >= 0.5f) ? (E_out[k] * 0.5f) : E_out[k];
        const float avail = ImMin(avail_in, avail_out);

        // Effective entry distance p along both edges: up to r*(1 + 0.88*smooth), gracefully capped by avail (so capsules become pure circles)
        const float p = ImMin(rk * (1.0f + 0.88f * smooth), avail);
        const ImVec2 ui = U_in[k];
        const ImVec2 uo = U_out[k];
        auto map_pt = [&](float a, float b) -> ImVec2
        {
            return ImVec2(vk.x + ui.x * a + uo.x * b, vk.y + ui.y * a + uo.y * b);
        };

        if (p <= rk * 1.02f || rk < 1.5f)
        {
            const int segs = ImClamp((int)(rk * 0.35f) + 4, 4, 14);
            for (int i = 0; i <= segs; i++)
            {
                const float ang = (IM_PI * 0.5f) * ((float)i / (float)segs);
                push_dedup(map_pt(rk * (1.0f - sinf(ang)), rk * (1.0f - cosf(ang))));
            }
        }
        else
        {
            // Solve exact superellipse exponent e >= 2 so the 45-degree corner depth matches nominal radius rk:
            // p * (1 - 2^(-1/e)) = (1 - sqrt(2)/2) * rk  =>  e = -ln(2) / ln(1 - 0.29289322 * rk / p)
            const float depth_ratio = ImClamp(0.29289322f * (rk / p), 0.05f, 0.45f);
            const float inv_e = -logf(1.0f - depth_ratio) / 0.69314718f; // == 1 / e
            const float exp_2_over_e = 2.0f * inv_e;                     // == 2 / e in (0, 1)

        const int segs = ImClamp((int)(p * 0.45f) + 10, 12, 24);
            for (int i = 0; i <= segs; i++)
            {
                const float u = (IM_PI * 0.5f) * ((float)i / (float)segs);
                const float su = sinf(u);
                const float cu = cosf(u);
                const float a = (su <= 1e-6f) ? p : p * (1.0f - powf(su, exp_2_over_e));
                const float b = (cu <= 1e-6f) ? p : p * (1.0f - powf(cu, exp_2_over_e));
                push_dedup(map_pt(a, b));
            }
        }
    }

    if (out.Size > 2 && FxDistSq(out.back(), out[0]) <= 1e-4f)
        out.pop_back();
}

static void FxBuildContinuousRectPoints(const ImVec2& rect_min, const ImVec2& rect_max, float rounding, float smoothing, ImDrawFlags flags, ImVector<ImVec2>& out)
{
    if ((flags & ImDrawFlags_RoundMask_) == 0)
        flags |= ImDrawFlags_RoundAll;
    const bool no_round = (rounding < 0.5f) || ((flags & ImDrawFlags_RoundMask_) == ImDrawFlags_RoundNone);
    const ImVec4 cr = no_round ? ImVec4(0.0f, 0.0f, 0.0f, 0.0f) : ImVec4(
        (flags & ImDrawFlags_RoundTopLeft)     ? rounding : 0.0f,
        (flags & ImDrawFlags_RoundTopRight)    ? rounding : 0.0f,
        (flags & ImDrawFlags_RoundBottomRight) ? rounding : 0.0f,
        (flags & ImDrawFlags_RoundBottomLeft)  ? rounding : 0.0f);
    FxBuildContinuousRectPointsPerCorner(rect_min, rect_max, cr, smoothing, out);
}

static void FxComputeOutwardNormals(const ImVector<ImVec2>& pts, ImVector<ImVec2>& out_norms)
{
    const int n = pts.Size;
    out_norms.resize(n);
    for (int i = 0; i < n; i++)
    {
        const ImVec2 p_prev = pts[(i + n - 1) % n];
        const ImVec2 p_curr = pts[i];
        const ImVec2 p_next = pts[(i + 1) % n];

        ImVec2 e0 = p_curr - p_prev;
        ImVec2 e1 = p_next - p_curr;
        const float l0 = sqrtf(e0.x * e0.x + e0.y * e0.y);
        const float l1 = sqrtf(e1.x * e1.x + e1.y * e1.y);
        // CW winding in Y-down screen space: outward normal of edge (dx, dy) is (dy, -dx)
        ImVec2 n0 = (l0 > 1e-5f) ? ImVec2(e0.y / l0, -e0.x / l0) : ImVec2(0.0f, -1.0f);
        ImVec2 n1 = (l1 > 1e-5f) ? ImVec2(e1.y / l1, -e1.x / l1) : n0;
        ImVec2 avg = n0 + n1;
        const float la = sqrtf(avg.x * avg.x + avg.y * avg.y);
        out_norms[i] = (la > 1e-5f) ? ImVec2(avg.x / la, avg.y / la) : n0;
    }
}

void ImDrawList::PathRectContinuous(const ImVec2& rect_min, const ImVec2& rect_max, float rounding, float smoothing, ImDrawFlags flags)
{
    ImVector<ImVec2> pts;
    FxBuildContinuousRectPoints(rect_min, rect_max, rounding, smoothing, flags, pts);
    if (pts.Size == 0)
        return;
    const int old_size = _Path.Size;
    _Path.resize(old_size + pts.Size);
    memcpy(_Path.Data + old_size, pts.Data, (size_t)pts.Size * sizeof(ImVec2));
}

//-----------------------------------------------------------------------------
// [SECTION] Soft Glass Surface, Multi-Layer Outer Shadow & Glasense Themes
//-----------------------------------------------------------------------------

void ImDrawList::AddShadowRect(const ImVec2& p_min, const ImVec2& p_max, ImU32 shadow_col, float shadow_thickness, const ImVec2& shadow_offset, float rounding, ImDrawFlags flags)
{
    const ImU32 base_a = (shadow_col >> IM_COL32_A_SHIFT) & 0xFF;
    if (base_a == 0 || shadow_thickness <= 0.5f)
        return;

    const float smoothing = (_Data != NULL) ? _Data->CornerSmoothing : 0.60f;
    ImVector<ImVec2> pts;
    FxBuildContinuousRectPoints(p_min, p_max, rounding, smoothing, flags, pts);
    const int n = pts.Size;
    if (n < 3)
        return;

    ImVector<ImVec2> norms;
    FxComputeOutwardNormals(pts, norms);

    const ImVec2 uv = _Data->TexUvWhitePixel;
    const ImU32 rgb_mask = shadow_col & ~IM_COL32_A_MASK;
    const float base_alpha_f = (float)base_a / 255.0f;

    // 4 smooth concentric outer ribbon rings: keeps the interior hollow so translucent glass never gets muddied!
    const int ring_steps = 4;
    const float t_vals[5] = { 0.0f, 0.22f, 0.48f, 0.74f, 1.0f };
    const int num_rings = ring_steps + 1;

    PrimReserve(ring_steps * n * 6, num_rings * n);
    const unsigned int vtx_base = _VtxCurrentIdx;

    for (int r_i = 0; r_i < num_rings; r_i++)
    {
        const float t = t_vals[r_i];
        // Smooth Gaussian-like falloff: soft near edge, invisible at outer fringe
        const float falloff = (r_i == ring_steps) ? 0.0f : powf(1.0f - t, 2.15f);
        const ImU32 a_u8 = (ImU32)ImClamp((int)(base_alpha_f * falloff * 255.0f + 0.5f), 0, 255);
        const ImU32 col = rgb_mask | (a_u8 << IM_COL32_A_SHIFT);
        // Slightly tuck ring 0 inward by 0.5px so there is never an AA gap against the rounded window border
        const float expand = (r_i == 0) ? -0.5f : (shadow_thickness * t);
        const ImVec2 off = shadow_offset * (0.25f + 0.75f * t);

        for (int i = 0; i < n; i++)
        {
            const ImVec2 pos(pts[i].x + off.x + norms[i].x * expand, pts[i].y + off.y + norms[i].y * expand);
            PrimWriteVtx(pos, uv, col);
        }
    }

    for (int r_i = 0; r_i < ring_steps; r_i++)
    {
        const unsigned int row0 = vtx_base + (unsigned int)(r_i * n);
        const unsigned int row1 = vtx_base + (unsigned int)((r_i + 1) * n);
        for (int i = 0; i < n; i++)
        {
            const unsigned int j = (unsigned int)((i + 1) % n);
            PrimWriteIdx((ImDrawIdx)(row0 + i));
            PrimWriteIdx((ImDrawIdx)(row1 + i));
            PrimWriteIdx((ImDrawIdx)(row1 + j));
            PrimWriteIdx((ImDrawIdx)(row0 + i));
            PrimWriteIdx((ImDrawIdx)(row1 + j));
            PrimWriteIdx((ImDrawIdx)(row0 + j));
        }
    }
}

// Draws Twin/Glasense-inspired directional rim specular highlight + subtle top-edge sheen strictly inside the continuous rounded contour.
// When cursor_pos != NULL, smoothly biases specular peak toward the pointer with delicate grazing chromatic sheen!
static void FxDrawGlassHighlightAndSheen(ImDrawList* dl, const ImVec2& p_min, const ImVec2& p_max, float rounding, float rim_alpha, float sheen_alpha, float highlight_angle, bool is_light_surface, ImDrawFlags flags, const ImVec2* cursor_pos = NULL)
{
    const float w = p_max.x - p_min.x;
    const float h = p_max.y - p_min.y;
    if (w < 4.0f || h < 4.0f || (rim_alpha <= 0.001f && sheen_alpha <= 0.001f))
        return;

    const float smoothing = (dl->_Data != NULL) ? dl->_Data->CornerSmoothing : 0.60f;
    ImVector<ImVec2> pts;
    FxBuildContinuousRectPoints(p_min, p_max, rounding, smoothing, flags, pts);
    const int n = pts.Size;
    if (n < 3)
        return;

    ImVector<ImVec2> norms;
    FxComputeOutwardNormals(pts, norms);
    const ImVec2 uv = dl->_Data->TexUvWhitePixel;

    // 1. Subtle top-edge inner glass sheen: strictly inside continuous contour
    if (sheen_alpha > 0.001f && h >= 14.0f)
    {
        const ImVec2 center((p_min.x + p_max.x) * 0.5f, (p_min.y + p_max.y) * 0.5f);
        const float sheen_h = ImMin(h * 0.42f, 28.0f);
        const float center_t = FxClamp01((center.y - p_min.y) / ImMax(sheen_h, 1.0f));
        const float center_a = powf(1.0f - center_t, 2.8f) * sheen_alpha * 0.30f;
        const ImU32 col_center = IM_COL32(255, 255, 255, (int)(center_a * 255.0f + 0.5f));

        dl->PrimReserve(n * 3, n + 1);
        const unsigned int vtx_c = dl->_VtxCurrentIdx;
        dl->PrimWriteVtx(center, uv, col_center);
        for (int i = 0; i < n; i++)
        {
            const float vy = FxClamp01((pts[i].y - p_min.y) / ImMax(sheen_h, 1.0f));
            const float a = powf(1.0f - vy, 2.6f) * sheen_alpha;
            dl->PrimWriteVtx(pts[i], uv, IM_COL32(255, 255, 255, (int)(a * 255.0f + 0.5f)));
        }
        for (int i = 0; i < n; i++)
        {
            dl->PrimWriteIdx((ImDrawIdx)vtx_c);
            dl->PrimWriteIdx((ImDrawIdx)(vtx_c + 1 + i));
            dl->PrimWriteIdx((ImDrawIdx)(vtx_c + 1 + ((i + 1) % n)));
        }
    }

    // 2. Razor-thin directional Fresnel specular rim (optionally orbiting smoothly toward pointer!)
    if (rim_alpha > 0.001f)
    {
        const float lx = cosf(highlight_angle);
        const float ly = sinf(highlight_angle);
        const float rim_inner_w = ImMin(1.35f, ImMin(w, h) * 0.11f);
        const float cursor_rad = ImMax(ImMin(w, h) * 1.45f, 36.0f);

        dl->PrimReserve(n * 6, n * 2);
        const unsigned int vtx_base = dl->_VtxCurrentIdx;
        for (int i = 0; i < n; i++)
        {
            const float ndl = norms[i].x * lx + norms[i].y * ly;
            const float top_spec  = powf(ImMax(ndl, 0.0f), 2.2f);
            const float back_spec = 0.28f * powf(ImMax(-ndl, 0.0f), 2.4f);
            const float vy = FxClamp01((pts[i].y - p_min.y) / ImMax(h, 1.0f));
            const float vert_bias = 1.0f - 0.18f * vy;
            float cursor_boost = 0.0f;
            float chroma_bias = 0.0f;
            if (cursor_pos != NULL)
            {
                const float dx = pts[i].x - cursor_pos->x;
                const float dy = pts[i].y - cursor_pos->y;
                const float d = sqrtf(dx * dx + dy * dy);
                const float cf = FxClamp01(1.0f - d / cursor_rad);
                cursor_boost = cf * cf * cf * 0.72f;
                chroma_bias = ImClamp((norms[i].x * 0.65f - norms[i].y * 0.35f) * cf, -1.0f, 1.0f);
            }
            const float intensity = ImMin(1.0f, (0.10f + top_spec * 0.80f + back_spec) * vert_bias + cursor_boost);
            const ImU32 a_u8 = (ImU32)ImClamp((int)(rim_alpha * intensity * 255.0f + 0.5f), 0, 255);
            // Delicate optical grazing dispersion tint (barely perceptible cool-cyan / warm-rose prism shift)
            const ImU32 cr = (ImU32)ImClamp((int)(255.0f - ImMax(chroma_bias, 0.0f) * 18.0f), 220, 255);
            const ImU32 cg = (ImU32)ImClamp((int)(255.0f - fabsf(chroma_bias) * 8.0f), 235, 255);
            const ImU32 cb = (ImU32)ImClamp((int)(255.0f - ImMax(-chroma_bias, 0.0f) * 16.0f), 225, 255);

            const ImVec2 p_peak (pts[i].x - norms[i].x * 0.20f,                pts[i].y - norms[i].y * 0.20f);
            const ImVec2 p_inner(pts[i].x - norms[i].x * (0.20f + rim_inner_w), pts[i].y - norms[i].y * (0.20f + rim_inner_w));

            dl->PrimWriteVtx(p_peak,  uv, IM_COL32(cr, cg, cb, a_u8));
            dl->PrimWriteVtx(p_inner, uv, IM_COL32(cr, cg, cb, 0));
        }

        for (int i = 0; i < n; i++)
        {
            const unsigned int j = (unsigned int)((i + 1) % n);
            const unsigned int a0 = vtx_base + (unsigned int)i * 2;
            const unsigned int b0 = vtx_base + j * 2;
            dl->PrimWriteIdx((ImDrawIdx)(a0 + 0)); dl->PrimWriteIdx((ImDrawIdx)(b0 + 0)); dl->PrimWriteIdx((ImDrawIdx)(b0 + 1));
            dl->PrimWriteIdx((ImDrawIdx)(a0 + 0)); dl->PrimWriteIdx((ImDrawIdx)(b0 + 1)); dl->PrimWriteIdx((ImDrawIdx)(a0 + 1));
        }

        // On light glass surfaces, add a razor-thin subtle dark hairline so white glass separates cleanly from light pages
        if (is_light_surface)
            dl->AddRect(p_min, p_max, IM_COL32(15, 23, 42, 20), rounding, 1.0f, flags);
    }
}

// Safe sentinel callback for GPU Liquid Glass backends (no-op if invoked by an unpatched legacy backend)
void ImGui::FxLiquidGlassDrawCallback(const ImDrawList* parent_list, const ImDrawCmd* cmd)
{
    IM_UNUSED(parent_list);
    IM_UNUSED(cmd);
}

static ImGuiLiquidGlassParams FxBuildDefaultLiquidGlassParams(const ImVec2& p_min, const ImVec2& p_max, float rounding, ImU32 tint_col, bool is_light, const ImGuiStyle& style, ImDrawFlags flags)
{
    if ((flags & ImDrawFlags_RoundMask_) == 0)
        flags |= ImDrawFlags_RoundAll;
    const float max_r = ImMin(p_max.x - p_min.x, p_max.y - p_min.y) * 0.5f;
    const float r = ImClamp(rounding, 0.0f, max_r);

    ImGuiLiquidGlassParams p;
    p.RectMin = p_min;
    p.RectMax = p_max;
    p.CornerRadii = ImVec4(
        (flags & ImDrawFlags_RoundTopLeft)     ? r : 0.0f,
        (flags & ImDrawFlags_RoundTopRight)    ? r : 0.0f,
        (flags & ImDrawFlags_RoundBottomRight) ? r : 0.0f,
        (flags & ImDrawFlags_RoundBottomLeft)  ? r : 0.0f);
    p.CornerSmoothing = style.CornerSmoothing;
    p.BlurRadius = style.GlassBlurRadius;
    p.RefractionHeight = style.GlassRefractionHeight;
    p.RefractionAmount = style.GlassRefractionAmount;
    p.DepthEffect = style.GlassDepthEffect;
    p.ChromaticAberration = style.GlassChromaticAberration;
    p.Saturation = style.GlassSaturation;
    p.HighlightAngle = style.GlassHighlightAngle;
    p.HighlightFalloff = 2.4f;
    p.RimAlpha = FxClamp01(style.GlassRimAlpha);
    p.InnerShadowAlpha = is_light ? 0.08f : 0.14f;
    p.Opacity = style.Alpha;

    // Crystal iOS 26 / Twin luminance mapping + translucent veil (matching crisp jewel-like glass clarity, zero muddy charcoal smoke!)
    if (is_light)
    {
        p.LuminanceCurve = ImVec4(0.88f, 0.92f, 0.95f, 0.90f);
        p.LuminanceMapIntensity = 0.10f;
        p.Brightness = 0.035f;
    }
    else
    {
        p.LuminanceCurve = ImVec4(0.14f, 0.26f, 0.24f, 0.22f);
        p.LuminanceMapIntensity = 0.06f;
        p.Brightness = 0.055f;
    }
    ImVec4 tv = ImGui::ColorConvertU32ToFloat4(tint_col);
    tv.w = ImMin(tv.w * (is_light ? 0.44f : 0.24f), is_light ? 0.46f : 0.26f);
    p.TintColor = tv;
    return p;
}

void ImDrawList::AddLiquidGlass(const ImGuiLiquidGlassParams& params)
{
    if (params.RectMax.x <= params.RectMin.x + 1.0f || params.RectMax.y <= params.RectMin.y + 1.0f || params.Opacity <= 0.002f)
        return;

    if (GImGui != NULL && (GImGui->IO.BackendFlags & ImGuiBackendFlags_RendererHasLiquidGlass) != 0)
    {
        AddCallback(ImGui::FxLiquidGlassDrawCallback, (void*)&params, sizeof(ImGuiLiquidGlassParams));
        return;
    }

    // Legacy backend fallback (no GPU backdrop copy): calm frosted translucent body + delicate neutral rim
    ImVec4 bg = params.TintColor;
    bg.w = FxClamp01(ImMax(bg.w, 0.78f) * params.Opacity);
    const float r = ImMax(ImMax(params.CornerRadii.x, params.CornerRadii.y), ImMax(params.CornerRadii.z, params.CornerRadii.w));
    const ImU32 surface_col = ImGui::ColorConvertFloat4ToU32(bg);
    const bool is_light = FxColorLuma(surface_col) > 0.62f;
    AddRectFilled(params.RectMin, params.RectMax, surface_col, r, ImDrawFlags_RoundAll);
    FxDrawGlassHighlightAndSheen(this, params.RectMin, params.RectMax, r, params.RimAlpha * params.Opacity, 0.05f * params.Opacity, params.HighlightAngle, is_light, ImDrawFlags_RoundAll);
}

void ImDrawList::AddGlassRect(const ImVec2& p_min, const ImVec2& p_max, ImU32 surface_col, float rounding, float rim_alpha, float sheen_alpha, float highlight_angle, ImDrawFlags flags)
{
    const bool is_light = FxColorLuma(surface_col) > 0.62f;
    if (GImGui != NULL && (GImGui->IO.BackendFlags & ImGuiBackendFlags_RendererHasLiquidGlass) != 0 && GImGui->Style.GlassEnabled)
    {
        ImGuiLiquidGlassParams p = FxBuildDefaultLiquidGlassParams(p_min, p_max, rounding, surface_col, is_light, GImGui->Style, flags);
        p.RimAlpha = FxClamp01(rim_alpha);
        p.HighlightAngle = highlight_angle;
        AddLiquidGlass(p);
        return;
    }
    if ((surface_col & IM_COL32_A_MASK) != 0)
        AddRectFilled(p_min, p_max, surface_col, rounding, flags);
    FxDrawGlassHighlightAndSheen(this, p_min, p_max, rounding, rim_alpha, sheen_alpha, highlight_angle, is_light, flags);
}

// Glasense Dark Theme (direct port of Twin / GlasenseDarkPalette + Variant Specs + soft glass lighting)
// Helper: Apply baseline Glasense geometry ONCE without clobbering user-customized or HiDPI-scaled sizes on theme switches!
static void FxApplyGlasenseGeometryIfUnconfigured(ImGuiStyle* style, bool is_light)
{
    const float s = (style->_MainScale > 0.01f) ? style->_MainScale : 1.0f;
    // ModalRounding starts at 0.0f in ImGuiStyle() and is set to 30*s once Glasense geometry has been seeded.
    // Once seeded, switching Glasense Dark <-> Glasense Light <-> Classic NEVER alters padding, spacing, rounding, or _MainScale!
    const bool first_glasense_setup = (style->ModalRounding <= 0.0f);
    if (first_glasense_setup)
    {
        if (fabsf(s - 1.0f) < 0.01f)
        {
            // Fresh 1.0x ImGuiStyle: seed full Glasense proportions (subsequent ScaleAllSizes() will scale uniformly)
            style->WindowPadding        = ImVec2(14.0f, 14.0f);
            style->FramePadding         = ImVec2(12.0f, 7.0f);
            style->ItemSpacing          = ImVec2(10.0f, 9.0f);
            style->ItemInnerSpacing     = ImVec2(8.0f, 6.0f);
            style->ScrollbarSize        = 13.0f;
            style->GrabMinSize          = 24.0f;
        }
        // Apply Glasense G2 roundings scaled by current _MainScale (if already scaled on mobile, keeps existing padding/spacing intact so windows never suddenly inflate!)
        style->WindowRounding       = IM_TRUNC(20.0f * s);
        style->ChildRounding        = IM_TRUNC(16.0f * s);
        style->PopupRounding        = IM_TRUNC(18.0f * s);
        style->ModalRounding        = IM_TRUNC(30.0f * s);
        style->FrameRounding        = IM_TRUNC(11.0f * s);
        style->ScrollbarRounding    = IM_TRUNC(10.0f * s);
        style->GrabRounding         = IM_TRUNC(11.0f * s);
        style->TabRounding          = IM_TRUNC(9.0f * s);
        style->MenuItemRounding     = IM_TRUNC(8.0f * s);
        style->SelectableRounding   = IM_TRUNC(8.0f * s);
        style->WindowBorderSize     = 0.0f;
        style->ChildBorderSize      = 0.0f;
        style->PopupBorderSize      = 0.0f;
        style->FrameBorderSize      = 0.0f;
        style->CornerSmoothing      = 0.75f;
        style->SliderSpring         = ImGuiSpring(440.0f, 0.72f);

        style->GlassShadowSize      = (is_light ? 18.0f : 20.0f) * s;
        style->GlassBlurRadius      = 4.5f * s;
        style->GlassRefractionHeight = 12.0f * s;
        style->GlassRefractionAmount = 16.5f * s;
    }

    // Theme-specific optical glass lighting & color tuning (safe to update on every Dark <-> Light switch without altering any widget size!)
    style->GlassEnabled             = true;
    style->GlassShadowAlpha         = is_light ? 0.11f : 0.24f;
    style->GlassRimAlpha            = is_light ? 0.54f : 0.44f;
    style->GlassSheenAlpha          = is_light ? 0.06f : 0.05f;
    style->GlassHighlightAngle      = -1.25f;
    style->GlassDepthEffect         = 0.20f;
    style->GlassChromaticAberration = is_light ? 0.40f : 0.42f;
    style->GlassSaturation          = is_light ? 1.34f : 1.38f;
}

void ImGui::StyleColorsGlasenseDark(ImGuiStyle* dst)
{
    ImGuiStyle* style = dst ? dst : &ImGui::GetStyle();
    StyleColorsDark(style);
    FxApplyGlasenseGeometryIfUnconfigured(style, false);

    // Twin / GlasenseDarkPalette colors:
    // Content layer (windows, cards, lists, inputs) stays clean opaque charcoal;
    // Floating layer (PopupBg, menus, alerts, floating bars) is translucent liquid glass.
    ImVec4* c = style->Colors;
    c[ImGuiCol_Text]                    = ImVec4(0.96f, 0.97f, 0.99f, 1.00f);
    c[ImGuiCol_TextDisabled]            = ImVec4(1.00f, 1.00f, 1.00f, 0.55f); // TwinDarkPalette contentVariant
    c[ImGuiCol_WindowBg]                = ImVec4(0.106f, 0.110f, 0.114f, 1.00f); // #1B1C1D clean opaque card surface
    c[ImGuiCol_ChildBg]                 = ImVec4(0.075f, 0.078f, 0.082f, 1.00f); // Deep clean content well
    c[ImGuiCol_PopupBg]                 = ImVec4(0.145f, 0.149f, 0.160f, 0.86f); // Floating translucent glass layer
    c[ImGuiCol_Border]                  = ImVec4(1.00f, 1.00f, 1.00f, 0.09f);
    c[ImGuiCol_BorderShadow]            = ImVec4(0.00f, 0.00f, 0.00f, 0.00f);
    c[ImGuiCol_FrameBg]                 = ImVec4(1.00f, 1.00f, 1.00f, 0.08f);  // Twin scrimNormal
    c[ImGuiCol_FrameBgHovered]          = ImVec4(1.00f, 1.00f, 1.00f, 0.13f);
    c[ImGuiCol_FrameBgActive]           = ImVec4(1.00f, 1.00f, 1.00f, 0.19f);
    c[ImGuiCol_CheckboxSelectedBg]      = ImVec4(0.169f, 0.498f, 1.000f, 1.00f); // Blue500 #2B7FFF
    c[ImGuiCol_TitleBg]                 = ImVec4(0.106f, 0.110f, 0.114f, 0.98f);
    c[ImGuiCol_TitleBgActive]           = ImVec4(0.125f, 0.130f, 0.138f, 0.99f);
    c[ImGuiCol_TitleBgCollapsed]        = ImVec4(0.106f, 0.110f, 0.114f, 0.90f);
    c[ImGuiCol_MenuBarBg]               = ImVec4(1.00f, 1.00f, 1.00f, 0.04f);
    c[ImGuiCol_ScrollbarBg]             = ImVec4(0.00f, 0.00f, 0.00f, 0.00f);
    c[ImGuiCol_ScrollbarGrab]           = ImVec4(1.00f, 1.00f, 1.00f, 0.22f);
    c[ImGuiCol_ScrollbarGrabHovered]    = ImVec4(1.00f, 1.00f, 1.00f, 0.34f);
    c[ImGuiCol_ScrollbarGrabActive]     = ImVec4(1.00f, 1.00f, 1.00f, 0.48f);
    c[ImGuiCol_CheckMark]               = ImVec4(1.00f, 1.00f, 1.00f, 1.00f);
    c[ImGuiCol_SliderGrab]              = ImVec4(0.318f, 0.635f, 1.000f, 1.00f); // Blue400 #51A2FF
    c[ImGuiCol_SliderGrabActive]        = ImVec4(0.557f, 0.773f, 1.000f, 1.00f);
    c[ImGuiCol_Button]                  = ImVec4(1.00f, 1.00f, 1.00f, 0.105f);
    c[ImGuiCol_ButtonHovered]           = ImVec4(1.00f, 1.00f, 1.00f, 0.165f);
    c[ImGuiCol_ButtonActive]            = ImVec4(0.240f, 0.540f, 1.000f, 0.38f);
    c[ImGuiCol_Header]                  = ImVec4(1.00f, 1.00f, 1.00f, 0.070f);
    c[ImGuiCol_HeaderHovered]           = ImVec4(0.169f, 0.498f, 1.000f, 0.24f);
    c[ImGuiCol_HeaderActive]            = ImVec4(0.169f, 0.498f, 1.000f, 0.36f);
    c[ImGuiCol_Separator]               = ImVec4(1.00f, 1.00f, 1.00f, 0.10f);
    c[ImGuiCol_SeparatorHovered]        = ImVec4(0.318f, 0.635f, 1.000f, 0.70f);
    c[ImGuiCol_SeparatorActive]         = ImVec4(0.169f, 0.498f, 1.000f, 1.00f);
    c[ImGuiCol_ResizeGrip]              = ImVec4(1.00f, 1.00f, 1.00f, 0.44f);
    c[ImGuiCol_ResizeGripHovered]       = ImVec4(0.92f, 0.96f, 1.00f, 0.90f);
    c[ImGuiCol_ResizeGripActive]        = ImVec4(0.318f, 0.635f, 1.000f, 1.00f);
    c[ImGuiCol_Tab]                     = ImVec4(1.00f, 1.00f, 1.00f, 0.06f);
    c[ImGuiCol_TabHovered]              = ImVec4(1.00f, 1.00f, 1.00f, 0.16f);
    c[ImGuiCol_TabSelected]             = ImVec4(0.169f, 0.498f, 1.000f, 0.82f);
    c[ImGuiCol_TabSelectedOverline]     = ImVec4(0.557f, 0.773f, 1.000f, 0.85f);
    c[ImGuiCol_TabDimmed]               = ImVec4(1.00f, 1.00f, 1.00f, 0.04f);
    c[ImGuiCol_TabDimmedSelected]       = ImVec4(1.00f, 1.00f, 1.00f, 0.14f);
    c[ImGuiCol_PlotHistogram]           = ImVec4(0.169f, 0.498f, 1.000f, 0.90f);
    c[ImGuiCol_PlotHistogramHovered]    = ImVec4(0.318f, 0.635f, 1.000f, 1.00f);
    c[ImGuiCol_TextSelectedBg]          = ImVec4(0.169f, 0.498f, 1.000f, 0.35f);
    c[ImGuiCol_NavCursor]               = ImVec4(0.318f, 0.635f, 1.000f, 0.90f);
    c[ImGuiCol_ModalWindowDimBg]        = ImVec4(0.00f, 0.00f, 0.00f, 0.48f);
}

// Glasense Light Theme (direct port of TwinLightPalette: crisp milk-white glass + Blue600 WCAG AA contrast)
void ImGui::StyleColorsGlasenseLight(ImGuiStyle* dst)
{
    ImGuiStyle* style = dst ? dst : &ImGui::GetStyle();
    StyleColorsLight(style);
    FxApplyGlasenseGeometryIfUnconfigured(style, true);

    ImVec4* c = style->Colors;
    c[ImGuiCol_Text]                    = ImVec4(0.065f, 0.085f, 0.125f, 1.00f);
    c[ImGuiCol_TextDisabled]            = ImVec4(0.00f, 0.00f, 0.00f, 0.60f);   // TwinLightPalette contentVariant (WCAG AA)
    c[ImGuiCol_WindowBg]                = ImVec4(0.953f, 0.957f, 0.965f, 1.00f); // #F3F4F6 Twin pageBackground (clean solid opaque)
    c[ImGuiCol_ChildBg]                 = ImVec4(1.00f, 1.00f, 1.00f, 1.00f);   // #FFFFFF Twin cardBackground (clean solid cards)
    c[ImGuiCol_PopupBg]                 = ImVec4(1.00f, 1.00f, 1.00f, 0.88f);   // Translucent milk-white floating liquid glass
    c[ImGuiCol_Border]                  = ImVec4(0.06f, 0.09f, 0.16f, 0.08f);
    c[ImGuiCol_BorderShadow]            = ImVec4(0.00f, 0.00f, 0.00f, 0.00f);
    c[ImGuiCol_FrameBg]                 = ImVec4(0.00f, 0.00f, 0.00f, 0.05f);   // Twin scrimNormal
    c[ImGuiCol_FrameBgHovered]          = ImVec4(0.00f, 0.00f, 0.00f, 0.09f);
    c[ImGuiCol_FrameBgActive]           = ImVec4(0.00f, 0.00f, 0.00f, 0.14f);
    c[ImGuiCol_CheckboxSelectedBg]      = ImVec4(0.082f, 0.365f, 0.988f, 1.00f); // Blue600 #155DFC
    c[ImGuiCol_TitleBg]                 = ImVec4(0.953f, 0.957f, 0.965f, 0.99f);
    c[ImGuiCol_TitleBgActive]           = ImVec4(0.972f, 0.975f, 0.982f, 1.00f);
    c[ImGuiCol_TitleBgCollapsed]        = ImVec4(0.953f, 0.957f, 0.965f, 0.92f);
    c[ImGuiCol_MenuBarBg]               = ImVec4(0.06f, 0.09f, 0.16f, 0.035f);
    c[ImGuiCol_ScrollbarBg]             = ImVec4(0.00f, 0.00f, 0.00f, 0.00f);
    c[ImGuiCol_ScrollbarGrab]           = ImVec4(0.06f, 0.09f, 0.16f, 0.20f);
    c[ImGuiCol_ScrollbarGrabHovered]    = ImVec4(0.06f, 0.09f, 0.16f, 0.32f);
    c[ImGuiCol_ScrollbarGrabActive]     = ImVec4(0.06f, 0.09f, 0.16f, 0.45f);
    c[ImGuiCol_CheckMark]               = ImVec4(1.00f, 1.00f, 1.00f, 1.00f);
    c[ImGuiCol_SliderGrab]              = ImVec4(0.082f, 0.365f, 0.988f, 1.00f); // Blue600
    c[ImGuiCol_SliderGrabActive]        = ImVec4(0.169f, 0.498f, 1.000f, 1.00f);
    c[ImGuiCol_Button]                  = ImVec4(0.06f, 0.09f, 0.16f, 0.065f);
    c[ImGuiCol_ButtonHovered]           = ImVec4(0.06f, 0.09f, 0.16f, 0.110f);
    c[ImGuiCol_ButtonActive]            = ImVec4(0.082f, 0.365f, 0.988f, 0.18f);
    c[ImGuiCol_Header]                  = ImVec4(0.06f, 0.09f, 0.16f, 0.055f);
    c[ImGuiCol_HeaderHovered]           = ImVec4(0.082f, 0.365f, 0.988f, 0.12f);
    c[ImGuiCol_HeaderActive]            = ImVec4(0.082f, 0.365f, 0.988f, 0.20f);
    c[ImGuiCol_Separator]               = ImVec4(0.06f, 0.09f, 0.16f, 0.09f);
    c[ImGuiCol_SeparatorHovered]        = ImVec4(0.082f, 0.365f, 0.988f, 0.65f);
    c[ImGuiCol_SeparatorActive]         = ImVec4(0.082f, 0.365f, 0.988f, 1.00f);
    c[ImGuiCol_ResizeGrip]              = ImVec4(0.16f, 0.22f, 0.34f, 0.32f);
    c[ImGuiCol_ResizeGripHovered]       = ImVec4(0.169f, 0.498f, 1.000f, 0.86f);
    c[ImGuiCol_ResizeGripActive]        = ImVec4(0.082f, 0.365f, 0.988f, 1.00f);
    c[ImGuiCol_Tab]                     = ImVec4(0.06f, 0.09f, 0.16f, 0.05f);
    c[ImGuiCol_TabHovered]              = ImVec4(0.082f, 0.365f, 0.988f, 0.14f);
    c[ImGuiCol_TabSelected]             = ImVec4(0.082f, 0.365f, 0.988f, 0.18f);
    c[ImGuiCol_TabSelectedOverline]     = ImVec4(0.082f, 0.365f, 0.988f, 0.90f);
    c[ImGuiCol_PlotHistogram]           = ImVec4(0.082f, 0.365f, 0.988f, 0.90f);
    c[ImGuiCol_TextSelectedBg]          = ImVec4(0.082f, 0.365f, 0.988f, 0.22f);
    c[ImGuiCol_ModalWindowDimBg]        = ImVec4(0.04f, 0.06f, 0.11f, 0.34f);
}

//-----------------------------------------------------------------------------
// [SECTION] ImDrawTransform, ImDrawWarp, ImDrawGradient
//-----------------------------------------------------------------------------

ImDrawTransform ImDrawTransform::Inverse() const
{
    const float det = m00 * m11 - m01 * m10;
    if (fabsf(det) < 1e-8f)
        return ImDrawTransform();
    const float inv_det = 1.0f / det;
    const float im00 = m11 * inv_det;
    const float im01 = -m01 * inv_det;
    const float im10 = -m10 * inv_det;
    const float im11 = m00 * inv_det;
    const float itx = -(im00 * tx + im01 * ty);
    const float ity = -(im10 * tx + im11 * ty);
    return ImDrawTransform(im00, im01, im10, im11, itx, ity);
}

ImDrawTransform ImDrawTransform::Translate(const ImVec2& offset)
{
    return ImDrawTransform(1.0f, 0.0f, 0.0f, 1.0f, offset.x, offset.y);
}

ImDrawTransform ImDrawTransform::Scale(const ImVec2& scale, const ImVec2& pivot)
{
    return ImDrawTransform(scale.x, 0.0f, 0.0f, scale.y, pivot.x - pivot.x * scale.x, pivot.y - pivot.y * scale.y);
}

ImDrawTransform ImDrawTransform::Rotate(float angle_rad, const ImVec2& pivot)
{
    const float c = cosf(angle_rad);
    const float s = sinf(angle_rad);
    return ImDrawTransform(c, -s, s, c, pivot.x - (c * pivot.x - s * pivot.y), pivot.y - (s * pivot.x + c * pivot.y));
}

ImDrawTransform ImDrawTransform::Skew(const ImVec2& skew, const ImVec2& pivot)
{
    return ImDrawTransform(1.0f, skew.x, skew.y, 1.0f, -skew.x * pivot.y, -skew.y * pivot.x);
}

ImDrawWarp ImDrawWarp::Wave(const ImVec2& amplitude, const ImVec2& wavelength, float phase)
{
    ImDrawWarp w;
    w.Type = ImDrawWarpType_Wave;
    w.Params[0] = amplitude.x;
    w.Params[1] = amplitude.y;
    w.Params[2] = wavelength.x;
    w.Params[3] = wavelength.y;
    w.Params[4] = phase;
    return w;
}

ImDrawWarp ImDrawWarp::Bulge(const ImVec2& center, float radius, float strength)
{
    ImDrawWarp w;
    w.Type = ImDrawWarpType_Bulge;
    w.Center = center;
    w.Params[0] = radius;
    w.Params[1] = strength;
    return w;
}

ImDrawWarp ImDrawWarp::Twist(const ImVec2& center, float radius, float angle_rad)
{
    ImDrawWarp w;
    w.Type = ImDrawWarpType_Twist;
    w.Center = center;
    w.Params[0] = radius;
    w.Params[1] = angle_rad;
    return w;
}

ImDrawWarp ImDrawWarp::Bend(const ImVec2& center, float radius)
{
    ImDrawWarp w;
    w.Type = ImDrawWarpType_Bend;
    w.Center = center;
    w.Params[0] = radius;
    return w;
}

ImDrawWarp ImDrawWarp::Tilt(const ImVec2& center, float rot_x, float rot_y, float perspective)
{
    ImDrawWarp w;
    w.Type = ImDrawWarpType_Tilt;
    w.Center = center;
    w.Params[0] = rot_x;
    w.Params[1] = rot_y;
    w.Params[2] = perspective;
    return w;
}

ImDrawWarp ImDrawWarp::Ripple(const ImVec2& center, float amplitude, float wavelength, float phase, float radius)
{
    ImDrawWarp w;
    w.Type = ImDrawWarpType_Ripple;
    w.Center = center;
    w.Params[0] = amplitude;
    w.Params[1] = wavelength;
    w.Params[2] = phase;
    w.Params[3] = radius;
    return w;
}

ImDrawWarp ImDrawWarp::Custom(ImDrawWarpCallback callback, void* user_data)
{
    ImDrawWarp w;
    w.Type = ImDrawWarpType_Custom;
    w.Callback = callback;
    w.UserData = user_data;
    return w;
}

ImVec2 ImDrawWarp::Apply(ImVec2 pos) const
{
    switch (Type)
    {
    case ImDrawWarpType_None:
        return pos;

    case ImDrawWarpType_Wave:
    {
        const float ax = Params[0];
        const float ay = Params[1];
        const float wlx = Params[2];
        const float wly = Params[3];
        const float phase = Params[4];
        float ox = 0.0f;
        float oy = 0.0f;
        if (ax != 0.0f && fabsf(wly) > 1e-4f)
            ox = ax * sinf(pos.y * (2.0f * IM_PI / wly) + phase);
        if (ay != 0.0f && fabsf(wlx) > 1e-4f)
            oy = ay * sinf(pos.x * (2.0f * IM_PI / wlx) + phase);
        return ImVec2(pos.x + ox, pos.y + oy);
    }

    case ImDrawWarpType_Bulge:
    {
        const float radius = Params[0];
        const float strength = Params[1];
        if (radius <= 1e-4f || strength == 0.0f)
            return pos;
        const float dx = pos.x - Center.x;
        const float dy = pos.y - Center.y;
        const float r2 = dx * dx + dy * dy;
        if (r2 >= radius * radius || r2 <= 1e-8f)
            return pos;
        const float r = sqrtf(r2);
        const float u = r / radius;
        const float k = expf(-ImClamp(strength, -3.0f, 3.0f));
        const float new_r = radius * powf(u, k);
        const float s = new_r / r;
        return ImVec2(Center.x + dx * s, Center.y + dy * s);
    }

    case ImDrawWarpType_Twist:
    {
        const float radius = Params[0];
        const float angle = Params[1];
        if (radius <= 1e-4f || angle == 0.0f)
            return pos;
        const float dx = pos.x - Center.x;
        const float dy = pos.y - Center.y;
        const float r2 = dx * dx + dy * dy;
        if (r2 >= radius * radius || r2 <= 1e-8f)
            return pos;
        const float r = sqrtf(r2);
        const float t = 1.0f - (r / radius);
        const float theta = angle * t * t;
        const float c = cosf(theta);
        const float s = sinf(theta);
        return ImVec2(Center.x + dx * c - dy * s, Center.y + dx * s + dy * c);
    }

    case ImDrawWarpType_Bend:
    {
        const float radius = Params[0];
        if (fabsf(radius) < 1e-2f)
            return pos;
        const float dx = pos.x - Center.x;
        const float dy = pos.y - Center.y;
        const float theta = dx / radius;
        const float R = radius - dy;
        return ImVec2(Center.x + R * sinf(theta), Center.y + radius - R * cosf(theta));
    }

    case ImDrawWarpType_Tilt:
    {
        const float rx = Params[0];
        const float ry = Params[1];
        const float persp = (Params[2] > 1.0f) ? Params[2] : 600.0f;
        const float x = pos.x - Center.x;
        const float y = pos.y - Center.y;
        const float cy = cosf(ry), sy = sinf(ry);
        const float cx = cosf(rx), sx = sinf(rx);
        const float x1 = x * cy;
        const float y1 = y;
        const float z1 = -x * sy;
        const float x2 = x1;
        const float y2 = y1 * cx - z1 * sx;
        const float z2 = y1 * sx + z1 * cx;
        const float denom = ImMax(persp + z2, persp * 0.1f);
        const float scale = persp / denom;
        return ImVec2(Center.x + x2 * scale, Center.y + y2 * scale);
    }

    case ImDrawWarpType_Ripple:
    {
        const float amp = Params[0];
        const float wl = Params[1];
        const float phase = Params[2];
        const float radius = Params[3];
        if (amp == 0.0f || fabsf(wl) <= 1e-4f)
            return pos;
        const float dx = pos.x - Center.x;
        const float dy = pos.y - Center.y;
        const float r = sqrtf(dx * dx + dy * dy);
        if (r <= 1e-4f)
            return pos;
        float atten = 1.0f;
        if (radius > 0.0f)
        {
            if (r >= radius)
                return pos;
            atten = 1.0f - r / radius;
            atten *= atten;
        }
        const float disp = amp * atten * sinf(r * (2.0f * IM_PI / wl) - phase);
        const float k = disp / r;
        return ImVec2(pos.x + dx * k, pos.y + dy * k);
    }

    case ImDrawWarpType_Custom:
        return Callback ? Callback(this, pos) : pos;

    default:
        return pos;
    }
}

ImU32 ImDrawGradient::Sample(float t) const
{
    if (StopsCount <= 0)
        return IM_COL32_WHITE;
    if (StopsCount == 1)
        return StopsCol[0];

    const float scale = (Scale != 0.0f) ? Scale : 1.0f;
    t = t * scale + Offset;

    if (Flags & ImDrawGradientFlags_Repeat)
    {
        t = t - floorf(t);
    }
    else if (Flags & ImDrawGradientFlags_Mirror)
    {
        float m = t - floorf(t * 0.5f) * 2.0f;
        t = (m <= 1.0f) ? m : (2.0f - m);
    }
    else
    {
        t = FxClamp01(t);
    }

    if (t <= StopsPos[0])
        return StopsCol[0];
    if (t >= StopsPos[StopsCount - 1])
        return StopsCol[StopsCount - 1];

    for (int i = 0; i < StopsCount - 1; i++)
    {
        if (t <= StopsPos[i + 1])
        {
            const float span = StopsPos[i + 1] - StopsPos[i];
            const float local_t = (span > 1e-6f) ? ((t - StopsPos[i]) / span) : 0.0f;
            return FxLerpColor(StopsCol[i], StopsCol[i + 1], local_t);
        }
    }
    return StopsCol[StopsCount - 1];
}

ImDrawGradient ImDrawGradient::Linear(ImU32 col0, ImU32 col1, float angle_rad)
{
    ImDrawGradient g;
    g.Flags = ImDrawGradientFlags_AutoBounds;
    g.Angle = angle_rad;
    g.AddStop(0.0f, col0).AddStop(1.0f, col1);
    return g;
}

ImDrawGradient ImDrawGradient::Linear3(ImU32 col0, ImU32 col1, ImU32 col2, float angle_rad)
{
    ImDrawGradient g;
    g.Flags = ImDrawGradientFlags_AutoBounds;
    g.Angle = angle_rad;
    g.AddStop(0.0f, col0).AddStop(0.5f, col1).AddStop(1.0f, col2);
    return g;
}

ImDrawGradient ImDrawGradient::Radial(ImU32 col_center, ImU32 col_edge)
{
    ImDrawGradient g;
    g.Flags = ImDrawGradientFlags_AutoBounds | ImDrawGradientFlags_Radial;
    g.AddStop(0.0f, col_center).AddStop(1.0f, col_edge);
    return g;
}

ImDrawGradient ImDrawGradient::Rainbow(float offset, float angle_rad, float saturation, float value)
{
    ImDrawGradient g;
    g.Flags = ImDrawGradientFlags_AutoBounds | ImDrawGradientFlags_Repeat;
    g.Angle = angle_rad;
    g.Offset = offset;
    const int n = 7;
    for (int i = 0; i < n; i++)
    {
        const float h = (float)i / (float)(n - 1);
        float r, gr, b;
        ImGui::ColorConvertHSVtoRGB(h, saturation, value, r, gr, b);
        g.AddStop(h, IM_COL32((int)(r * 255.0f + 0.5f), (int)(gr * 255.0f + 0.5f), (int)(b * 255.0f + 0.5f), 255));
    }
    return g;
}

//-----------------------------------------------------------------------------
// [SECTION] ImDrawList FX Engine (Tessellation, Gradient, Alpha, Warp, Transform)
//-----------------------------------------------------------------------------

static inline ImDrawVert FxLerpVert(const ImDrawVert& a, const ImDrawVert& b)
{
    ImDrawVert out;
    out.pos.x = (a.pos.x + b.pos.x) * 0.5f;
    out.pos.y = (a.pos.y + b.pos.y) * 0.5f;
    out.uv.x  = (a.uv.x  + b.uv.x)  * 0.5f;
    out.uv.y  = (a.uv.y  + b.uv.y)  * 0.5f;
    const ImU32 ca = a.col;
    const ImU32 cb = b.col;
    const ImU32 r  = (((ca >> IM_COL32_R_SHIFT) & 0xFF) + ((cb >> IM_COL32_R_SHIFT) & 0xFF) + 1) >> 1;
    const ImU32 g  = (((ca >> IM_COL32_G_SHIFT) & 0xFF) + ((cb >> IM_COL32_G_SHIFT) & 0xFF) + 1) >> 1;
    const ImU32 bl = (((ca >> IM_COL32_B_SHIFT) & 0xFF) + ((cb >> IM_COL32_B_SHIFT) & 0xFF) + 1) >> 1;
    const ImU32 al = (((ca >> IM_COL32_A_SHIFT) & 0xFF) + ((cb >> IM_COL32_A_SHIFT) & 0xFF) + 1) >> 1;
    out.col = IM_COL32(r, g, bl, al);
    return out;
}

int ImDrawList::TessellateTail(int idx_start, float max_segment)
{
    return _TessellateTail(idx_start, max_segment, -1);
}

int ImDrawList::_TessellateTail(int idx_start, float max_segment, int preserve_cmd)
{
    if (idx_start < 0 || idx_start >= IdxBuffer.Size || max_segment <= 0.5f || CmdBuffer.Size == 0)
        return 0;

    const float max_seg_sq = max_segment * max_segment;
    int first_cmd = -1;
    bool any_needs_split = false;

    for (int ci = 0; ci < CmdBuffer.Size; ci++)
    {
        const ImDrawCmd& cmd = CmdBuffer[ci];
        if (cmd.UserCallback != NULL || cmd.ElemCount == 0)
            continue;
        const int cmd_begin = (int)cmd.IdxOffset;
        const int cmd_end = cmd_begin + (int)cmd.ElemCount;
        if (cmd_end <= idx_start)
            continue;
        if (first_cmd == -1)
            first_cmd = ci;
        if (ci == preserve_cmd)
            continue;
        const int sub_begin = ImMax(cmd_begin, idx_start);
        const int vtx_base = (int)cmd.VtxOffset;
        for (int ii = sub_begin; ii + 2 < cmd_end; ii += 3)
        {
            const ImVec2 p0 = VtxBuffer[vtx_base + IdxBuffer[ii + 0]].pos;
            const ImVec2 p1 = VtxBuffer[vtx_base + IdxBuffer[ii + 1]].pos;
            const ImVec2 p2 = VtxBuffer[vtx_base + IdxBuffer[ii + 2]].pos;
            if (FxDistSq(p0, p1) > max_seg_sq || FxDistSq(p1, p2) > max_seg_sq || FxDistSq(p2, p0) > max_seg_sq)
            {
                any_needs_split = true;
                break;
            }
        }
        if (any_needs_split)
            break;
    }

    if (!any_needs_split || first_cmd == -1)
        return 0;

    const int old_vtx_size = VtxBuffer.Size;
    const int tail_start = idx_start;
    const int orig_tail_count = IdxBuffer.Size - tail_start;

    ImVector<ImDrawIdx> orig_tail;
    orig_tail.resize(orig_tail_count);
    memcpy(orig_tail.Data, IdxBuffer.Data + tail_start, (size_t)orig_tail_count * sizeof(ImDrawIdx));
    IdxBuffer.resize(tail_start);

    struct SubTri { ImDrawIdx a, b, c; int depth; };
    ImVector<SubTri> work;
    work.reserve(64);

    // Lightweight open-addressed midpoint deduplication table per vtx_base:
    // eliminates duplicate split vertices on shared fan/strip edges (5x-10x fewer vertices + zero T-junction cracks!).
    struct MidSlot { ImU64 Key; ImDrawIdx Val; };
    struct MidMap
    {
        ImVector<MidSlot> Slots;
        int               Count = 0;
        int               Mask  = 0;

        void Reset(int init_cap = 2048)
        {
            Slots.resize(init_cap);
            memset(Slots.Data, 0, (size_t)init_cap * sizeof(MidSlot));
            Count = 0;
            Mask = init_cap - 1;
        }
        void Grow()
        {
            ImVector<MidSlot> old_slots;
            old_slots.swap(Slots);
            const int new_cap = (old_slots.Size > 0) ? (old_slots.Size * 2) : 2048;
            Slots.resize(new_cap);
            memset(Slots.Data, 0, (size_t)new_cap * sizeof(MidSlot));
            Mask = new_cap - 1;
            Count = 0;
            for (int i = 0; i < old_slots.Size; i++)
            {
                if (old_slots[i].Key != 0)
                    Insert(old_slots[i].Key, old_slots[i].Val);
            }
        }
        inline int Hash(ImU64 k) const
        {
            k ^= k >> 33;
            k *= 0xff51afd7ed558ccdULL;
            k ^= k >> 33;
            return (int)(k & (ImU64)Mask);
        }
        bool Find(ImU64 key, ImDrawIdx& out_val) const
        {
            if (Mask == 0) return false;
            int idx = Hash(key);
            while (true)
            {
                const ImU64 k = Slots[idx].Key;
                if (k == 0) return false;
                if (k == key) { out_val = Slots[idx].Val; return true; }
                idx = (idx + 1) & Mask;
            }
        }
        void Insert(ImU64 key, ImDrawIdx val)
        {
            if (Count * 2 >= Mask)
                Grow();
            int idx = Hash(key);
            while (Slots[idx].Key != 0 && Slots[idx].Key != key)
                idx = (idx + 1) & Mask;
            if (Slots[idx].Key == 0)
                Count++;
            Slots[idx].Key = key;
            Slots[idx].Val = val;
        }
    };

    MidMap mid_map;
    mid_map.Reset(2048);
    int mid_map_vtx_base = -1;

    const int max_depth = 6;
    const bool has_vtx_offset = (Flags & ImDrawFlags_UseVtxOffset) != 0;
    const int max_added_vtx = has_vtx_offset ? 65536 : 24576;
    const int max_local_idx = (sizeof(ImDrawIdx) == 2) ? 65000 : 0x7FFFFFF0;
    const int max_global_vtx = (sizeof(ImDrawIdx) == 2 && !has_vtx_offset) ? 65000 : 0x7FFFFFF0;

    auto can_add_verts = [&](int vtx_base, int n) -> bool
    {
        return ((VtxBuffer.Size - old_vtx_size + n) <= max_added_vtx)
            && ((VtxBuffer.Size - vtx_base + n) < max_local_idx)
            && ((VtxBuffer.Size + n) < max_global_vtx);
    };

    auto emit_midpoint = [&](int vtx_base, ImDrawIdx ia, ImDrawIdx ib) -> ImDrawIdx
    {
        const ImU32 lo = (ImU32)(ia < ib ? ia : ib);
        const ImU32 hi = (ImU32)(ia < ib ? ib : ia);
        const ImU64 key = ((ImU64)lo << 32) | ((ImU64)hi + 1ULL);
        ImDrawIdx cached = 0;
        if (mid_map.Find(key, cached))
            return cached;
        const ImDrawVert va = VtxBuffer[vtx_base + ia];
        const ImDrawVert vb = VtxBuffer[vtx_base + ib];
        const ImDrawVert vm = FxLerpVert(va, vb);
        const int new_global = VtxBuffer.Size;
        VtxBuffer.push_back(vm);
        const ImDrawIdx res = (ImDrawIdx)(new_global - vtx_base);
        mid_map.Insert(key, res);
        return res;
    };

    // Binary midpoint tree subdivision along an edge into N (power of 2 <= 64) conforming segments.
    // Shares 100% of midpoint indices with both adjacent strip triangles and 4-way split triangles!
    auto subdivide_edge = [&](int vtx_base, ImDrawIdx u, ImDrawIdx v, int n_divs, ImDrawIdx* out_pts)
    {
        out_pts[0] = u;
        out_pts[n_divs] = v;
        for (int span = n_divs; span >= 2; span >>= 1)
        {
            const int half = span >> 1;
            for (int i = 0; i < n_divs; i += span)
                out_pts[i + half] = emit_midpoint(vtx_base, out_pts[i], out_pts[i + span]);
        }
    };

    auto edge_divs = [&](float d2) -> int
    {
        if (d2 <= max_seg_sq)
            return 1;
        const int need = (int)ceilf(sqrtf(d2) / max_segment);
        int p2 = 2;
        while (p2 < need && p2 < 64)
            p2 <<= 1;
        return p2;
    };

    ImDrawIdx strip_p[65];
    ImDrawIdx strip_q[65];

    for (int ci = first_cmd; ci < CmdBuffer.Size; ci++)
    {
        ImDrawCmd& cmd = CmdBuffer[ci];
        if (cmd.UserCallback != NULL)
        {
            cmd.IdxOffset = (unsigned int)IdxBuffer.Size;
            continue;
        }
        const int orig_begin = (int)cmd.IdxOffset;
        const int orig_end = orig_begin + (int)cmd.ElemCount;
        if (orig_end < tail_start || (orig_end == tail_start && cmd.ElemCount > 0))
            continue;

        const bool split_first = (ci == first_cmd && orig_begin < tail_start);
        const int new_cmd_begin = split_first ? orig_begin : IdxBuffer.Size;
        if (!split_first)
            cmd.IdxOffset = (unsigned int)new_cmd_begin;
        if (cmd.ElemCount == 0)
            continue;

        const int sub_begin = ImMax(orig_begin, tail_start);
        if (ci == preserve_cmd)
        {
            for (int i = sub_begin; i < orig_end; i++)
                IdxBuffer.push_back(orig_tail[i - tail_start]);
            continue;
        }
        const int vtx_base = (int)cmd.VtxOffset;
        if (mid_map_vtx_base != vtx_base)
        {
            if (mid_map_vtx_base != -1)
                mid_map.Reset(2048);
            mid_map_vtx_base = vtx_base;
        }

        for (int ii = sub_begin; ii + 2 < orig_end; ii += 3)
        {
            const ImDrawIdx i0 = orig_tail[ii - tail_start + 0];
            const ImDrawIdx i1 = orig_tail[ii - tail_start + 1];
            const ImDrawIdx i2 = orig_tail[ii - tail_start + 2];

            work.resize(0);
            SubTri root = { i0, i1, i2, 0 };
            work.push_back(root);

            while (work.Size > 0)
            {
                const SubTri t = work.back();
                work.pop_back();

                const ImVec2 p0 = VtxBuffer[vtx_base + t.a].pos;
                const ImVec2 p1 = VtxBuffer[vtx_base + t.b].pos;
                const ImVec2 p2 = VtxBuffer[vtx_base + t.c].pos;
                const float d01 = FxDistSq(p0, p1);
                const float d12 = FxDistSq(p1, p2);
                const float d20 = FxDistSq(p2, p0);
                const int n01 = edge_divs(d01);
                const int n12 = edge_divs(d12);
                const int n20 = edge_divs(d20);
                const int long_edges = (n01 > 1 ? 1 : 0) + (n12 > 1 ? 1 : 0) + (n20 > 1 ? 1 : 0);

                if (long_edges == 0)
                {
                    IdxBuffer.push_back(t.a);
                    IdxBuffer.push_back(t.b);
                    IdxBuffer.push_back(t.c);
                    continue;
                }

                if (long_edges == 1)
                {
                    // Single long edge: exact conforming fan from opposite vertex (zero extra recursion)
                    ImDrawIdx u0 = t.a, u1 = t.b, u2 = t.c;
                    int nd = n01;
                    if (n12 > 1)      { u0 = t.b; u1 = t.c; u2 = t.a; nd = n12; }
                    else if (n20 > 1) { u0 = t.c; u1 = t.a; u2 = t.b; nd = n20; }
                    if (!can_add_verts(vtx_base, nd))
                    {
                        IdxBuffer.push_back(t.a); IdxBuffer.push_back(t.b); IdxBuffer.push_back(t.c);
                        continue;
                    }
                    subdivide_edge(vtx_base, u0, u1, nd, strip_p);
                    for (int k = 0; k < nd; k++)
                    {
                        IdxBuffer.push_back(strip_p[k]);
                        IdxBuffer.push_back(strip_p[k + 1]);
                        IdxBuffer.push_back(u2);
                    }
                }
                else if (long_edges == 2)
                {
                    // Two long edges, one short edge (fan needle & AA fringe slivers on wide sliders/progress bars!):
                    // Exact O(N) conforming strip triangulation (replaces O(N^1.58) 3^d exponential explosion!).
                    ImDrawIdx apex = t.a, vb = t.b, vc = t.c;
                    int n1 = n01, n2 = n20;
                    if (n20 == 1)      { apex = t.b; vb = t.c; vc = t.a; n1 = n12; n2 = n01; }
                    else if (n01 == 1) { apex = t.c; vb = t.a; vc = t.b; n1 = n20; n2 = n12; }

                    if (!can_add_verts(vtx_base, n1 + n2))
                    {
                        IdxBuffer.push_back(t.a); IdxBuffer.push_back(t.b); IdxBuffer.push_back(t.c);
                        continue;
                    }

                    subdivide_edge(vtx_base, apex, vb, n1, strip_p);
                    subdivide_edge(vtx_base, apex, vc, n2, strip_q);

                    if (n1 >= n2)
                    {
                        const int r = n1 / n2;
                        for (int j = 0; j < n2; j++)
                        {
                            const int k0 = j * r;
                            for (int k = k0; k < k0 + r; k++)
                            {
                                IdxBuffer.push_back(strip_p[k]);
                                IdxBuffer.push_back(strip_p[k + 1]);
                                IdxBuffer.push_back(strip_q[j + 1]);
                            }
                            if (j > 0)
                            {
                                IdxBuffer.push_back(strip_p[k0]);
                                IdxBuffer.push_back(strip_q[j + 1]);
                                IdxBuffer.push_back(strip_q[j]);
                            }
                        }
                    }
                    else
                    {
                        const int r = n2 / n1;
                        for (int i = 0; i < n1; i++)
                        {
                            const int k0 = i * r;
                            if (i > 0)
                            {
                                IdxBuffer.push_back(strip_p[i]);
                                IdxBuffer.push_back(strip_p[i + 1]);
                                IdxBuffer.push_back(strip_q[k0]);
                            }
                            for (int k = k0; k < k0 + r; k++)
                            {
                                IdxBuffer.push_back(strip_q[k]);
                                IdxBuffer.push_back(strip_p[i + 1]);
                                IdxBuffer.push_back(strip_q[k + 1]);
                            }
                        }
                    }
                }
                else
                {
                    // All 3 edges long: 4-way subdivision with shared edge midpoints
                    if (t.depth >= max_depth || !can_add_verts(vtx_base, 3))
                    {
                        IdxBuffer.push_back(t.a); IdxBuffer.push_back(t.b); IdxBuffer.push_back(t.c);
                        continue;
                    }
                    const int nd = t.depth + 1;
                    const ImDrawIdx m01 = emit_midpoint(vtx_base, t.a, t.b);
                    const ImDrawIdx m12 = emit_midpoint(vtx_base, t.b, t.c);
                    const ImDrawIdx m20 = emit_midpoint(vtx_base, t.c, t.a);
                    work.push_back({ m01, m12, m20, nd });
                    work.push_back({ m20, m12, t.c, nd });
                    work.push_back({ m01, t.b, m12, nd });
                    work.push_back({ t.a, m01, m20, nd });
                }
            }
        }

        const int rem = (orig_end - sub_begin) % 3;
        for (int r = 0; r < rem; r++)
            IdxBuffer.push_back(orig_tail[orig_end - rem + r - tail_start]);

        cmd.ElemCount = (unsigned int)(IdxBuffer.Size - new_cmd_begin);
    }

    _VtxCurrentIdx = (unsigned int)(VtxBuffer.Size - (int)_CmdHeader.VtxOffset);
    _VtxWritePtr = VtxBuffer.Data + VtxBuffer.Size;
    _IdxWritePtr = IdxBuffer.Data + IdxBuffer.Size;
    return VtxBuffer.Size - old_vtx_size;
}

void ImDrawList::TransformVertices(int vtx_start, int vtx_end, const ImDrawTransform& transform)
{
    if (transform.IsIdentity())
        return;
    if (vtx_start < 0) vtx_start = 0;
    if (vtx_end > VtxBuffer.Size) vtx_end = VtxBuffer.Size;
    ImDrawVert* v = VtxBuffer.Data + vtx_start;
    ImDrawVert* v_end = VtxBuffer.Data + vtx_end;
    const float m00 = transform.m00, m01 = transform.m01;
    const float m10 = transform.m10, m11 = transform.m11;
    const float tx = transform.tx, ty = transform.ty;
    for (; v < v_end; ++v)
    {
        const float x = v->pos.x;
        const float y = v->pos.y;
        v->pos.x = m00 * x + m01 * y + tx;
        v->pos.y = m10 * x + m11 * y + ty;
    }
}

void ImDrawList::WarpVertices(int vtx_start, int vtx_end, const ImDrawWarp& warp)
{
    if (!warp.IsActive())
        return;
    if (vtx_start < 0) vtx_start = 0;
    if (vtx_end > VtxBuffer.Size) vtx_end = VtxBuffer.Size;
    ImDrawVert* v = VtxBuffer.Data + vtx_start;
    ImDrawVert* v_end = VtxBuffer.Data + vtx_end;
    for (; v < v_end; ++v)
        v->pos = warp.Apply(v->pos);
}

void ImDrawList::ShadeVerticesGradient(int vtx_start, int vtx_end, const ImDrawGradient& gradient)
{
    if (!gradient.IsActive())
        return;
    if (vtx_start < 0) vtx_start = 0;
    if (vtx_end > VtxBuffer.Size) vtx_end = VtxBuffer.Size;
    if (vtx_start >= vtx_end)
        return;

    const bool is_radial = (gradient.Flags & ImDrawGradientFlags_Radial) != 0;
    const bool auto_bounds = (gradient.Flags & ImDrawGradientFlags_AutoBounds) != 0;
    const bool multiply = (gradient.Flags & ImDrawGradientFlags_Multiply) != 0;

    ImDrawVert* v_begin = VtxBuffer.Data + vtx_start;
    ImDrawVert* v_end = VtxBuffer.Data + vtx_end;

    if (is_radial)
    {
        ImVec2 center = gradient.P0;
        float inv_radius = 1.0f;
        if (auto_bounds)
        {
            ImVec2 bmin(FLT_MAX, FLT_MAX), bmax(-FLT_MAX, -FLT_MAX);
            for (const ImDrawVert* v = v_begin; v < v_end; ++v)
            {
                if (v->pos.x < bmin.x) bmin.x = v->pos.x;
                if (v->pos.y < bmin.y) bmin.y = v->pos.y;
                if (v->pos.x > bmax.x) bmax.x = v->pos.x;
                if (v->pos.y > bmax.y) bmax.y = v->pos.y;
            }
            center = ImVec2((bmin.x + bmax.x) * 0.5f, (bmin.y + bmax.y) * 0.5f);
            const float hw = (bmax.x - bmin.x) * 0.5f;
            const float hh = (bmax.y - bmin.y) * 0.5f;
            const float r = sqrtf(hw * hw + hh * hh);
            inv_radius = (r > 1e-4f) ? (1.0f / r) : 0.0f;
        }
        else
        {
            const float dx = gradient.P1.x - gradient.P0.x;
            const float dy = gradient.P1.y - gradient.P0.y;
            const float r = sqrtf(dx * dx + dy * dy);
            inv_radius = (r > 1e-4f) ? (1.0f / r) : 0.0f;
        }

        for (ImDrawVert* v = v_begin; v < v_end; ++v)
        {
            const float dx = v->pos.x - center.x;
            const float dy = v->pos.y - center.y;
            const float t = sqrtf(dx * dx + dy * dy) * inv_radius;
            v->col = FxApplyGradientColor(v->col, gradient.Sample(t), multiply);
        }
    }
    else
    {
        if (auto_bounds)
        {
            const float dx = cosf(gradient.Angle);
            const float dy = sinf(gradient.Angle);
            float pmin = FLT_MAX, pmax = -FLT_MAX;
            for (const ImDrawVert* v = v_begin; v < v_end; ++v)
            {
                const float p = v->pos.x * dx + v->pos.y * dy;
                if (p < pmin) pmin = p;
                if (p > pmax) pmax = p;
            }
            const float inv_span = (pmax - pmin > 1e-4f) ? (1.0f / (pmax - pmin)) : 0.0f;
            for (ImDrawVert* v = v_begin; v < v_end; ++v)
            {
                const float p = v->pos.x * dx + v->pos.y * dy;
                const float t = (p - pmin) * inv_span;
                v->col = FxApplyGradientColor(v->col, gradient.Sample(t), multiply);
            }
        }
        else
        {
            const float dx = gradient.P1.x - gradient.P0.x;
            const float dy = gradient.P1.y - gradient.P0.y;
            const float len2 = dx * dx + dy * dy;
            const float inv_len2 = (len2 > 1e-6f) ? (1.0f / len2) : 0.0f;
            for (ImDrawVert* v = v_begin; v < v_end; ++v)
            {
                const float t = ((v->pos.x - gradient.P0.x) * dx + (v->pos.y - gradient.P0.y) * dy) * inv_len2;
                v->col = FxApplyGradientColor(v->col, gradient.Sample(t), multiply);
            }
        }
    }
}

void ImDrawList::ShadeVerticesAlpha(int vtx_start, int vtx_end, float alpha)
{
    if (alpha >= 0.9999f)
        return;
    if (vtx_start < 0) vtx_start = 0;
    if (vtx_end > VtxBuffer.Size) vtx_end = VtxBuffer.Size;
    const float a = FxClamp01(alpha);
    ImDrawVert* v = VtxBuffer.Data + vtx_start;
    ImDrawVert* v_end = VtxBuffer.Data + vtx_end;
    for (; v < v_end; ++v)
        v->col = FxMulAlpha(v->col, a);
}

void ImDrawList::ApplyFx(const ImDrawFx& fx, int vtx_start, int idx_start)
{
    if (vtx_start < 0) vtx_start = 0;
    if (vtx_start >= VtxBuffer.Size)
        return;

    const bool will_warp = fx.Warp.IsActive();
    if (will_warp && !(fx.Flags & ImDrawFxFlags_NoTessellation) && idx_start >= 0 && fx.Warp.MaxSegment > 0.0f)
        TessellateTail(idx_start, fx.Warp.MaxSegment);
    else if (fx.Gradient.IsActive() && fx.Gradient.StopsCount > 2 && !(fx.Flags & ImDrawFxFlags_NoTessellation) && idx_start >= 0)
        TessellateTail(idx_start, 24.0f);

    const int vtx_end = VtxBuffer.Size;
    if (fx.Gradient.IsActive())
        ShadeVerticesGradient(vtx_start, vtx_end, fx.Gradient);
    if (fx.Alpha < 0.9999f)
        ShadeVerticesAlpha(vtx_start, vtx_end, fx.Alpha);
    if (will_warp)
        WarpVertices(vtx_start, vtx_end, fx.Warp);
    if (!fx.Transform.IsIdentity())
        TransformVertices(vtx_start, vtx_end, fx.Transform);

    // Expand tight inner ClipRects created inside the FX scope (e.g. InputText, clipped widgets)
    // so warped/transformed glyphs and fills are never sliced off by their pre-warp scissor boxes.
    if ((will_warp || !fx.Transform.IsIdentity()) && idx_start >= 0 && CmdBuffer.Size > 0)
    {
        const ImVec4 fs_clip = (_Data != NULL) ? _Data->ClipRectFullscreen : ImVec4(-8192.0f, -8192.0f, 8192.0f, 8192.0f);
        for (int ci = 0; ci < CmdBuffer.Size; ci++)
        {
            ImDrawCmd& cmd = CmdBuffer[ci];
            if (cmd.UserCallback != NULL || cmd.ElemCount == 0)
                continue;
            const int cmd_begin = (int)cmd.IdxOffset;
            if (cmd_begin < idx_start)
                continue;
            ImVec4& cr = cmd.ClipRect;
            if (cr.x <= fs_clip.x + 1.0f && cr.y <= fs_clip.y + 1.0f && cr.z >= fs_clip.z - 1.0f && cr.w >= fs_clip.w - 1.0f)
                continue;
            ImVec2 bmin(FLT_MAX, FLT_MAX), bmax(-FLT_MAX, -FLT_MAX);
            for (int gy = 0; gy <= 4; gy++)
            {
                const float fy = (float)gy * 0.25f;
                const float py = cr.y + (cr.w - cr.y) * fy;
                for (int gx = 0; gx <= 4; gx++)
                {
                    const float fx_t = (float)gx * 0.25f;
                    ImVec2 p(cr.x + (cr.z - cr.x) * fx_t, py);
                    if (will_warp)
                        p = fx.Warp.Apply(p);
                    if (!fx.Transform.IsIdentity())
                        p = fx.Transform.Apply(p);
                    if (p.x < bmin.x) bmin.x = p.x;
                    if (p.y < bmin.y) bmin.y = p.y;
                    if (p.x > bmax.x) bmax.x = p.x;
                    if (p.y > bmax.y) bmax.y = p.y;
                }
            }
            cr.x = ImClamp(bmin.x - 2.0f, fs_clip.x, fs_clip.z);
            cr.y = ImClamp(bmin.y - 2.0f, fs_clip.y, fs_clip.w);
            cr.z = ImClamp(bmax.x + 2.0f, fs_clip.x, fs_clip.z);
            cr.w = ImClamp(bmax.y + 2.0f, fs_clip.y, fs_clip.w);
        }
    }
}

// Orient/warp an Optical Liquid Glass callback descriptor through any ImDrawFx (Warp + Transform + Alpha),
// preserving exact local tangent vectors (BasisX/BasisY) so GPU Liquid Glass tilts, rotates & scales in 3D/2D lockstep!
static void FxTransformSingleLiquidGlass(ImGuiLiquidGlassParams* p, const ImDrawFx& fx)
{
    if (p == NULL)
        return;
    const bool has_warp = fx.Warp.IsActive();
    const bool has_xform = !fx.Transform.IsIdentity();
    if (has_warp || has_xform)
    {
        auto apply_pt = [&](const ImVec2& pt) -> ImVec2
        {
            ImVec2 q = pt;
            if (has_warp)  q = fx.Warp.Apply(q);
            if (has_xform) q = fx.Transform.Apply(q);
            return q;
        };
        const ImVec2 c((p->RectMin.x + p->RectMax.x) * 0.5f, (p->RectMin.y + p->RectMax.y) * 0.5f);
        const float hx = ImMax((p->RectMax.x - p->RectMin.x) * 0.5f, 1.0f);
        const float hy = ImMax((p->RectMax.y - p->RectMin.y) * 0.5f, 1.0f);
        const ImVec2 bx = (p->BasisX.x * p->BasisX.x + p->BasisX.y * p->BasisX.y > 1e-4f) ? p->BasisX : ImVec2(1.0f, 0.0f);
        const ImVec2 by = (p->BasisY.x * p->BasisY.x + p->BasisY.y * p->BasisY.y > 1e-4f) ? p->BasisY : ImVec2(0.0f, 1.0f);

        const ImVec2 wc  = apply_pt(c);
        const ImVec2 wx0 = apply_pt(ImVec2(c.x - bx.x * hx, c.y - bx.y * hx));
        const ImVec2 wx1 = apply_pt(ImVec2(c.x + bx.x * hx, c.y + bx.y * hx));
        const ImVec2 wy0 = apply_pt(ImVec2(c.x - by.x * hy, c.y - by.y * hy));
        const ImVec2 wy1 = apply_pt(ImVec2(c.x + by.x * hy, c.y + by.y * hy));

        const ImVec2 ex((wx1.x - wx0.x) * 0.5f, (wx1.y - wx0.y) * 0.5f);
        const ImVec2 ey((wy1.x - wy0.x) * 0.5f, (wy1.y - wy0.y) * 0.5f);
        const float new_hx = ImMax(sqrtf(ex.x * ex.x + ex.y * ex.y), 1.0f);
        const float new_hy = ImMax(sqrtf(ey.x * ey.x + ey.y * ey.y), 1.0f);

        p->RectMin = ImVec2(wc.x - new_hx, wc.y - new_hy);
        p->RectMax = ImVec2(wc.x + new_hx, wc.y + new_hy);
        p->BasisX = ImVec2(ex.x / new_hx, ex.y / new_hx);
        p->BasisY = ImVec2(ey.x / new_hy, ey.y / new_hy);

        const float s_avg = 0.5f * (new_hx / hx + new_hy / hy);
        p->CornerRadii = ImVec4(p->CornerRadii.x * s_avg, p->CornerRadii.y * s_avg, p->CornerRadii.z * s_avg, p->CornerRadii.w * s_avg);
        p->RefractionHeight *= s_avg;
        p->RefractionAmount *= s_avg;
        p->BlurRadius *= s_avg;
        if (p->ShapeCount > 0)
        {
            const float sx = new_hx / hx;
            const float sy = new_hy / hy;
            const int mcnt = ImClamp(p->ShapeCount, 0, 8);
            for (int mi = 0; mi < mcnt; mi++)
            {
                p->Shapes[mi].x *= sx;
                p->Shapes[mi].y *= sy;
                p->Shapes[mi].z *= sx;
                p->Shapes[mi].w *= sy;
                p->ShapeRadii[mi].x *= s_avg;
            }
            p->MetaballSmoothness *= s_avg;
        }
    }
    p->Opacity = FxClamp01(p->Opacity * fx.Alpha);
}

static void FxApplyFxToLiquidGlassCallbacks(ImDrawList* dl, int cmd_start, const ImDrawFx& fx)
{
    if (dl == NULL || dl->_CallbacksDataBuf.Size == 0)
        return;
    const bool has_warp = fx.Warp.IsActive();
    const bool has_xform = !fx.Transform.IsIdentity();
    const ImVec4 fs_clip = (dl->_Data != NULL) ? dl->_Data->ClipRectFullscreen : ImVec4(-8192.0f, -8192.0f, 8192.0f, 8192.0f);
    for (int i = ImMax(cmd_start, 0); i < dl->CmdBuffer.Size; i++)
    {
        ImDrawCmd& cmd = dl->CmdBuffer[i];
        if (cmd.UserCallback == ImGui::FxLiquidGlassDrawCallback && cmd.UserCallbackDataOffset >= 0 && cmd.UserCallbackDataSize == (int)sizeof(ImGuiLiquidGlassParams))
        {
            ImGuiLiquidGlassParams* p = (ImGuiLiquidGlassParams*)(dl->_CallbacksDataBuf.Data + cmd.UserCallbackDataOffset);
            FxTransformSingleLiquidGlass(p, fx);
            if (has_warp || has_xform)
            {
                ImVec4& cr = cmd.ClipRect;
                if (!(cr.x <= fs_clip.x + 1.0f && cr.y <= fs_clip.y + 1.0f && cr.z >= fs_clip.z - 1.0f && cr.w >= fs_clip.w - 1.0f))
                {
                    const ImVec2 c((p->RectMin.x + p->RectMax.x) * 0.5f, (p->RectMin.y + p->RectMax.y) * 0.5f);
                    const float hx = (p->RectMax.x - p->RectMin.x) * 0.5f;
                    const float hy = (p->RectMax.y - p->RectMin.y) * 0.5f;
                    const float ex = fabsf(p->BasisX.x) * hx + fabsf(p->BasisY.x) * hy + 2.0f;
                    const float ey = fabsf(p->BasisX.y) * hx + fabsf(p->BasisY.y) * hy + 2.0f;
                    cr.x = ImMin(cr.x, ImClamp(c.x - ex, fs_clip.x, fs_clip.z));
                    cr.y = ImMin(cr.y, ImClamp(c.y - ey, fs_clip.y, fs_clip.w));
                    cr.z = ImMax(cr.z, ImClamp(c.x + ex, fs_clip.x, fs_clip.z));
                    cr.w = ImMax(cr.w, ImClamp(c.y + ey, fs_clip.y, fs_clip.w));
                }
            }
        }
    }
}

void ImDrawList::PushFx(const ImDrawFx& fx)
{
    if (fx.Flags & ImDrawFxFlags_NoClip)
        PushClipRectFullScreen();
    ImDrawFxScope scope;
    scope.Fx = fx;
    scope.VtxStart = VtxBuffer.Size;
    scope.IdxStart = IdxBuffer.Size;
    scope.CmdStart = (CmdBuffer.Size > 0 && CmdBuffer.back().ElemCount == 0 && CmdBuffer.back().UserCallback == NULL) ? (CmdBuffer.Size - 1) : CmdBuffer.Size;
    scope.Channel = _Splitter._Current;
    _FxStack.push_back(scope);
}

void ImDrawList::PopFx()
{
    IM_ASSERT_USER_ERROR_RET(_FxStack.Size > 0, "Calling ImDrawList::PopFx() too many times!");
    const ImDrawFxScope scope = _FxStack.back();
    _FxStack.pop_back();

    const int idx_start = (scope.Channel == _Splitter._Current) ? scope.IdxStart : -1;
    ApplyFx(scope.Fx, scope.VtxStart, idx_start);
    FxApplyFxToLiquidGlassCallbacks(this, scope.CmdStart, scope.Fx);

    if (scope.Fx.Flags & ImDrawFxFlags_NoClip)
        PopClipRect();
}

//-----------------------------------------------------------------------------
// [SECTION] Text FX Engine (Oblique/Skew, Gradient, Outline/Shadow, Per-Glyph Anims, Warp)
//-----------------------------------------------------------------------------

struct FxGlyphEntry
{
    float   X1, Y1, X2, Y2;
    float   U1, V1, U2, V2;
    float   BaselineY;
    int     Line;
    bool    Colored;
};

struct FxLineBounds
{
    ImVec2  Min;
    ImVec2  Max;
};

static inline float FxEvalTextGradientT(const ImDrawGradient& grad, const ImVec2& pos, const ImVec2& bmin, const ImVec2& bmax, float cos_a, float sin_a, float proj_min, float inv_proj_span)
{
    const bool is_radial = (grad.Flags & ImDrawGradientFlags_Radial) != 0;
    const bool auto_bounds = (grad.Flags & ImDrawGradientFlags_AutoBounds) != 0;
    if (is_radial)
    {
        if (auto_bounds)
        {
            const ImVec2 c((bmin.x + bmax.x) * 0.5f, (bmin.y + bmax.y) * 0.5f);
            const float hw = (bmax.x - bmin.x) * 0.5f;
            const float hh = (bmax.y - bmin.y) * 0.5f;
            const float r = sqrtf(hw * hw + hh * hh);
            const float dx = pos.x - c.x, dy = pos.y - c.y;
            return (r > 1e-4f) ? (sqrtf(dx * dx + dy * dy) / r) : 0.0f;
        }
        const float rdx = grad.P1.x - grad.P0.x, rdy = grad.P1.y - grad.P0.y;
        const float r = sqrtf(rdx * rdx + rdy * rdy);
        const float dx = pos.x - grad.P0.x, dy = pos.y - grad.P0.y;
        return (r > 1e-4f) ? (sqrtf(dx * dx + dy * dy) / r) : 0.0f;
    }
    if (auto_bounds)
        return (pos.x * cos_a + pos.y * sin_a - proj_min) * inv_proj_span;
    const float dx = grad.P1.x - grad.P0.x;
    const float dy = grad.P1.y - grad.P0.y;
    const float len2 = dx * dx + dy * dy;
    return (len2 > 1e-6f) ? (((pos.x - grad.P0.x) * dx + (pos.y - grad.P0.y) * dy) / len2) : 0.0f;
}

static void FxComputeTextProjectionBounds(const ImVec2& bmin, const ImVec2& bmax, float cos_a, float sin_a, float& out_min, float& out_inv_span)
{
    const float p0 = bmin.x * cos_a + bmin.y * sin_a;
    const float p1 = bmax.x * cos_a + bmin.y * sin_a;
    const float p2 = bmax.x * cos_a + bmax.y * sin_a;
    const float p3 = bmin.x * cos_a + bmax.y * sin_a;
    const float mn = ImMin(ImMin(p0, p1), ImMin(p2, p3));
    const float mx = ImMax(ImMax(p0, p1), ImMax(p2, p3));
    out_min = mn;
    out_inv_span = (mx - mn > 1e-4f) ? (1.0f / (mx - mn)) : 0.0f;
}

static void FxEvalBuiltInGlyphAnim(ImDrawTextGlyph& g, const ImDrawTextFx& fx, float font_size)
{
    const float t = fx.AnimTime;
    const float speed = (fx.AnimSpeed != 0.0f) ? fx.AnimSpeed : 1.0f;
    const float stagger = fx.AnimStagger;

    switch (fx.Anim)
    {
    case ImDrawTextAnim_None:
        break;
    case ImDrawTextAnim_Wave:
    {
        const float amt = (fx.AnimAmount != 0.0f) ? fx.AnimAmount : (font_size * 0.22f);
        const float phase = t * speed * 4.5f - (float)g.Index * stagger * 4.5f;
        g.Offset.y += -sinf(phase) * amt;
        break;
    }
    case ImDrawTextAnim_Bounce:
    {
        const float amt = (fx.AnimAmount != 0.0f) ? fx.AnimAmount : (font_size * 0.32f);
        const float phase = t * speed * 4.2f - (float)g.Index * stagger * 4.2f;
        const float s = fabsf(sinf(phase));
        g.Offset.y += -s * amt;
        g.Scale.x *= 1.0f + (0.5f - s) * 0.12f;
        g.Scale.y *= 1.0f + (s - 0.5f) * 0.14f;
        break;
    }
    case ImDrawTextAnim_Swing:
    {
        const float amt = (fx.AnimAmount != 0.0f) ? fx.AnimAmount : 0.22f;
        const float phase = t * speed * 3.8f - (float)g.Index * stagger * 3.8f;
        g.Rotation += sinf(phase) * amt;
        break;
    }
    case ImDrawTextAnim_Pulse:
    {
        const float amt = (fx.AnimAmount != 0.0f) ? fx.AnimAmount : 0.18f;
        const float phase = t * speed * 4.0f - (float)g.Index * stagger * 3.6f;
        const float s = 1.0f + sinf(phase) * amt;
        g.Scale.x *= s;
        g.Scale.y *= s;
        break;
    }
    case ImDrawTextAnim_Shake:
    {
        const float amt = (fx.AnimAmount != 0.0f) ? fx.AnimAmount : (font_size * 0.09f);
        const ImU32 tick = (ImU32)(ImMax(0.0f, t * speed) * 28.0f);
        const ImU32 seed_x = tick * 1664525u + (ImU32)g.Index * 1013904223u + 17u;
        const ImU32 seed_y = tick * 22695477u + (ImU32)g.Index * 2654435761u + 53u;
        g.Offset.x += FxHashFloatSigned(seed_x) * amt;
        g.Offset.y += FxHashFloatSigned(seed_y) * amt;
        break;
    }
    case ImDrawTextAnim_Arc:
    {
        const float text_w = ImMax(g.TextMax.x - g.TextMin.x, font_size);
        const float radius = (fx.AnimAmount != 0.0f) ? fx.AnimAmount : ImMax(text_w * 0.85f, font_size * 3.5f);
        if (fabsf(radius) > 1.0f)
        {
            const float text_cx = (g.TextMin.x + g.TextMax.x) * 0.5f;
            const float text_cy = (g.TextMin.y + g.TextMax.y) * 0.5f;
            const float cx = (g.Min.x + g.Max.x) * 0.5f;
            const float cy = (g.Min.y + g.Max.y) * 0.5f;
            const float dx = cx - text_cx;
            const float dy = cy - text_cy;
            const float theta = dx / radius;
            const float R = radius - dy;
            const float nx = text_cx + R * sinf(theta);
            const float ny = text_cy + radius - R * cosf(theta);
            g.Offset.x += (nx - cx);
            g.Offset.y += (ny - cy);
            g.Rotation += theta;
        }
        break;
    }
    case ImDrawTextAnim_Reveal:
    {
        const float amt = (fx.AnimAmount != 0.0f) ? fx.AnimAmount : (font_size * 0.75f);
        const float delay = (float)g.Index * ImMax(stagger, 0.0f);
        const float local_t = t * speed - delay;
        if (local_t <= 0.0f)
        {
            g.Alpha = 0.0f;
            g.Offset.y += amt;
            g.Scale = ImVec2(0.7f, 0.7f);
        }
        else
        {
            const float omega = 18.0f;
            const float zeta = 0.62f;
            const float omega_d = omega * sqrtf(1.0f - zeta * zeta);
            const float decay = expf(-zeta * omega * local_t);
            const float p = 1.0f - decay * (cosf(omega_d * local_t) + (zeta * omega / omega_d) * sinf(omega_d * local_t));
            g.Alpha *= FxClamp01(local_t * 7.0f);
            g.Offset.y += (1.0f - p) * amt;
            const float sc = 0.72f + 0.28f * p;
            g.Scale.x *= sc;
            g.Scale.y *= sc;
        }
        break;
    }
    case ImDrawTextAnim_Typewriter:
    {
        const float rate = (fx.AnimSpeed > 0.0f) ? fx.AnimSpeed : 12.0f;
        const float local = t * rate - (float)g.Index;
        if (local <= 0.0f)
            g.Alpha = 0.0f;
        else if (local < 1.0f)
        {
            const float p = ImGui::Ease(ImGuiEase_OutBack, local);
            g.Alpha *= FxClamp01(local * 1.6f);
            const float sc = 0.75f + 0.25f * p;
            g.Scale.x *= sc;
            g.Scale.y *= sc;
        }
        break;
    }
    }
}

static void FxRenderGlyphList(ImDrawList* draw_list, const ImVector<FxGlyphEntry>& glyphs, const ImVector<FxLineBounds>& lines, const ImVec2& text_min, const ImVec2& text_max, ImU32 base_col, float font_size, const ImDrawTextFx& fx)
{
    const int count = glyphs.Size;
    if (count == 0)
        return;

    const bool has_gradient = fx.Gradient.IsActive();
    const bool grad_per_line = (fx.Flags & ImDrawTextFxFlags_GradientPerLine) != 0;
    const bool grad_per_glyph = (fx.Flags & ImDrawTextFxFlags_GradientPerGlyph) != 0;
    const bool grad_on_effects = (fx.Flags & ImDrawTextFxFlags_GradientOnEffects) != 0;
    const bool grad_mul = (fx.Gradient.Flags & ImDrawGradientFlags_Multiply) != 0;
    const float cos_a = cosf(fx.Gradient.Angle);
    const float sin_a = sinf(fx.Gradient.Angle);

    float text_proj_min = 0.0f, text_inv_span = 0.0f;
    if (has_gradient && !grad_per_line && !grad_per_glyph)
        FxComputeTextProjectionBounds(text_min, text_max, cos_a, sin_a, text_proj_min, text_inv_span);

    ImDrawWarp warp = fx.Warp;
    const bool has_warp = warp.IsActive();
    if (has_warp && FxWarpNeedsCenter(warp.Type) && warp.Center.x == 0.0f && warp.Center.y == 0.0f)
        warp.Center = ImVec2((text_min.x + text_max.x) * 0.5f, (text_min.y + text_max.y) * 0.5f);

    struct ResolvedGlyph
    {
        ImVec2  Center, Offset, Scale;
        float   CosR, SinR, Alpha;
        ImU32   OverrideCol;
        int     SubX, SubY;
    };
    ImVector<ResolvedGlyph> resolved;
    resolved.resize(count);

    const float max_seg = (warp.MaxSegment > 0.5f) ? warp.MaxSegment : 6.0f;
    for (int i = 0; i < count; i++)
    {
        const FxGlyphEntry& ge = glyphs[i];
        ImDrawTextGlyph g;
        g.Index = i;
        g.Count = count;
        g.Line = ge.Line;
        g.Min = ImVec2(ge.X1, ge.Y1);
        g.Max = ImVec2(ge.X2, ge.Y2);
        g.TextMin = text_min;
        g.TextMax = text_max;
        g.Time = fx.AnimTime;
        g.Offset = ImVec2(0.0f, 0.0f);
        g.Scale = ImVec2(1.0f, 1.0f);
        g.Rotation = 0.0f;
        g.Alpha = 1.0f;
        g.Color = 0;

        if (fx.Anim != ImDrawTextAnim_None)
            FxEvalBuiltInGlyphAnim(g, fx, font_size);
        if (fx.GlyphCallback != NULL)
            fx.GlyphCallback(&g, &fx);

        ResolvedGlyph& rg = resolved[i];
        rg.Center = ImVec2((ge.X1 + ge.X2) * 0.5f, (ge.Y1 + ge.Y2) * 0.5f);
        rg.Offset = g.Offset;
        rg.Scale = g.Scale;
        rg.CosR = cosf(g.Rotation);
        rg.SinR = sinf(g.Rotation);
        rg.Alpha = FxClamp01(g.Alpha);
        rg.OverrideCol = g.Color;

        int sx = 1, sy = 1;
        const float gw = ge.X2 - ge.X1;
        const float gh = ge.Y2 - ge.Y1;
        if (has_warp)
        {
            sx = ImClamp((int)ceilf(gw / max_seg), 1, 8);
            sy = ImClamp((int)ceilf(gh / max_seg), 1, 8);
        }
        else if (has_gradient && fx.Gradient.StopsCount > 2)
        {
            if (gw > 14.0f) sx = ImClamp(fx.Gradient.StopsCount - 1, 2, 4);
            if (gh > 14.0f) sy = ImClamp(fx.Gradient.StopsCount - 1, 2, 4);
        }
        rg.SubX = sx;
        rg.SubY = sy;
    }

    const ImU32 col_untinted = base_col | ~IM_COL32_A_MASK;

    auto emit_pass = [&](const ImVec2& pass_offset, ImU32 pass_col, bool is_effect_pass)
    {
        const bool apply_grad = has_gradient && (!is_effect_pass || grad_on_effects);
        for (int i = 0; i < count; i++)
        {
            const ResolvedGlyph& rg = resolved[i];
            if (rg.Alpha <= 0.001f)
                continue;
            const FxGlyphEntry& ge = glyphs[i];
            const int sx = rg.SubX;
            const int sy = rg.SubY;
            const int vtx_count = (sx + 1) * (sy + 1);
            const int idx_count = sx * sy * 6;

            ImU32 glyph_base = pass_col;
            if (!is_effect_pass)
            {
                if (ge.Colored)
                    glyph_base = col_untinted;
                if (rg.OverrideCol != 0)
                    glyph_base = FxApplyGradientColor(glyph_base, rg.OverrideCol, false);
            }
            glyph_base = FxMulAlpha(glyph_base, rg.Alpha);
            if ((glyph_base & IM_COL32_A_MASK) == 0)
                continue;

            ImVec2 g_bmin = text_min, g_bmax = text_max;
            float g_proj_min = text_proj_min, g_inv_span = text_inv_span;
            if (apply_grad)
            {
                if (grad_per_glyph)
                {
                    g_bmin = ImVec2(ge.X1, ge.Y1);
                    g_bmax = ImVec2(ge.X2, ge.Y2);
                    FxComputeTextProjectionBounds(g_bmin, g_bmax, cos_a, sin_a, g_proj_min, g_inv_span);
                }
                else if (grad_per_line && ge.Line >= 0 && ge.Line < lines.Size)
                {
                    g_bmin = lines[ge.Line].Min;
                    g_bmax = lines[ge.Line].Max;
                    FxComputeTextProjectionBounds(g_bmin, g_bmax, cos_a, sin_a, g_proj_min, g_inv_span);
                }
            }

            draw_list->PrimReserve(idx_count, vtx_count);
            ImDrawVert* vtx_write = draw_list->_VtxWritePtr;
            ImDrawIdx* idx_write = draw_list->_IdxWritePtr;
            const unsigned int vtx_base = draw_list->_VtxCurrentIdx;

            for (int iy = 0; iy <= sy; iy++)
            {
                const float fy = (float)iy / (float)sy;
                const float ly = ge.Y1 + (ge.Y2 - ge.Y1) * fy;
                const float uv_y = ge.V1 + (ge.V2 - ge.V1) * fy;
                const float skew_dx = fx.Skew * (ge.BaselineY - ly);

                for (int ix = 0; ix <= sx; ix++)
                {
                    const float fx_t = (float)ix / (float)sx;
                    const float lx = ge.X1 + (ge.X2 - ge.X1) * fx_t;
                    const float uv_x = ge.U1 + (ge.U2 - ge.U1) * fx_t;

                    ImU32 vcol = glyph_base;
                    if (apply_grad && (!ge.Colored || is_effect_pass))
                    {
                        const float gt = FxEvalTextGradientT(fx.Gradient, ImVec2(lx, ly), g_bmin, g_bmax, cos_a, sin_a, g_proj_min, g_inv_span);
                        vcol = FxApplyGradientColor(vcol, fx.Gradient.Sample(gt), grad_mul);
                    }

                    float px = lx + skew_dx;
                    float py = ly;

                    const float dx = (px - rg.Center.x) * rg.Scale.x;
                    const float dy = (py - rg.Center.y) * rg.Scale.y;
                    px = rg.Center.x + (dx * rg.CosR - dy * rg.SinR) + rg.Offset.x + pass_offset.x;
                    py = rg.Center.y + (dx * rg.SinR + dy * rg.CosR) + rg.Offset.y + pass_offset.y;

                    ImVec2 final_pos(px, py);
                    if (has_warp)
                        final_pos = warp.Apply(final_pos);

                    vtx_write->pos = final_pos;
                    vtx_write->uv = ImVec2(uv_x, uv_y);
                    vtx_write->col = vcol;
                    vtx_write++;
                }
            }

            const int stride = sx + 1;
            for (int iy = 0; iy < sy; iy++)
            {
                for (int ix = 0; ix < sx; ix++)
                {
                    const ImDrawIdx a = (ImDrawIdx)(vtx_base + iy * stride + ix);
                    const ImDrawIdx b = (ImDrawIdx)(a + 1);
                    const ImDrawIdx c = (ImDrawIdx)(a + stride + 1);
                    const ImDrawIdx d = (ImDrawIdx)(a + stride);
                    idx_write[0] = a; idx_write[1] = b; idx_write[2] = c;
                    idx_write[3] = a; idx_write[4] = c; idx_write[5] = d;
                    idx_write += 6;
                }
            }

            draw_list->_VtxWritePtr = vtx_write;
            draw_list->_IdxWritePtr = idx_write;
            draw_list->_VtxCurrentIdx += (unsigned int)vtx_count;
        }
    };

    if ((fx.ShadowCol & IM_COL32_A_MASK) != 0)
    {
        const float base_a = (float)((base_col >> IM_COL32_A_SHIFT) & 0xFF) / 255.0f;
        emit_pass(fx.ShadowOffset, FxMulAlpha(fx.ShadowCol, base_a), true);
    }

    if ((fx.OutlineCol & IM_COL32_A_MASK) != 0 && fx.OutlineSize > 0.0f)
    {
        const float base_a = (float)((base_col >> IM_COL32_A_SHIFT) & 0xFF) / 255.0f;
        const ImU32 ocol = FxMulAlpha(fx.OutlineCol, base_a);
        const float r = fx.OutlineSize;
        const float d = r * 0.70710678f;
        const ImVec2 offsets[8] = {
            ImVec2(-r, 0.0f), ImVec2(r, 0.0f), ImVec2(0.0f, -r), ImVec2(0.0f, r),
            ImVec2(-d, -d),   ImVec2(d, -d),   ImVec2(d, d),     ImVec2(-d, d)
        };
        for (int k = 0; k < 8; k++)
            emit_pass(offsets[k], ocol, true);
    }

    emit_pass(ImVec2(0.0f, 0.0f), base_col, false);
}

void ImGui::FxCalcTextFxPadding(const ImDrawTextFx* fx, float font_size, ImVec2* out_pad_min, ImVec2* out_pad_max)
{
    ImVec2 pmin(0.0f, 0.0f), pmax(0.0f, 0.0f);
    if (fx != NULL)
    {
        if (fx->Skew > 0.0f)      pmax.x += fx->Skew * font_size * 0.72f;
        else if (fx->Skew < 0.0f) pmin.x += (-fx->Skew) * font_size * 0.72f;

        if ((fx->OutlineCol & IM_COL32_A_MASK) != 0 && fx->OutlineSize > 0.0f)
        {
            pmin.x += fx->OutlineSize; pmax.x += fx->OutlineSize;
            pmin.y += fx->OutlineSize; pmax.y += fx->OutlineSize;
        }
        if ((fx->ShadowCol & IM_COL32_A_MASK) != 0)
        {
            if (fx->ShadowOffset.x < 0.0f) pmin.x += -fx->ShadowOffset.x; else pmax.x += fx->ShadowOffset.x;
            if (fx->ShadowOffset.y < 0.0f) pmin.y += -fx->ShadowOffset.y; else pmax.y += fx->ShadowOffset.y;
        }
        if (fx->Anim == ImDrawTextAnim_Wave)
        {
            const float a = (fx->AnimAmount != 0.0f) ? fabsf(fx->AnimAmount) : (font_size * 0.22f);
            pmin.y += a; pmax.y += a;
        }
        else if (fx->Anim == ImDrawTextAnim_Bounce)
        {
            const float a = (fx->AnimAmount != 0.0f) ? fabsf(fx->AnimAmount) : (font_size * 0.32f);
            pmin.y += a;
        }
        else if (fx->Anim == ImDrawTextAnim_Pulse)
        {
            const float a = ((fx->AnimAmount != 0.0f) ? fabsf(fx->AnimAmount) : 0.18f) * font_size * 0.5f;
            pmin.y += a; pmax.y += a;
        }
        else if (fx->Anim == ImDrawTextAnim_Shake)
        {
            const float a = (fx->AnimAmount != 0.0f) ? fabsf(fx->AnimAmount) : (font_size * 0.09f);
            pmin.x += a; pmax.x += a; pmin.y += a; pmax.y += a;
        }
        else if (fx->GlyphCallback != NULL)
        {
            pmin.y += font_size * 0.22f;
            pmax.y += font_size * 0.22f;
        }
        if (fx->Warp.IsActive())
        {
            if (fx->Warp.Type == ImDrawWarpType_Wave)
            {
                const float ax = fabsf(fx->Warp.Params[0]);
                const float ay = fabsf(fx->Warp.Params[1]);
                pmin.x += ax; pmax.x += ax;
                pmin.y += ay; pmax.y += ay;
            }
            else if (fx->Warp.Type == ImDrawWarpType_Ripple)
            {
                const float a = fabsf(fx->Warp.Params[0]);
                pmin.x += a; pmax.x += a; pmin.y += a; pmax.y += a;
            }
        }
    }
    if (out_pad_min) *out_pad_min = pmin;
    if (out_pad_max) *out_pad_max = pmax;
}

void ImGui::FxFontRenderText(ImFont* font, ImDrawList* draw_list, float size, const ImVec2& pos, ImU32 col, const ImVec4& clip_rect, const char* text_begin, const char* text_end, float wrap_width, ImDrawTextFlags flags, const ImDrawTextFx* fx)
{
    if (fx == NULL)
        return;

    ImVec2 pad_min, pad_max;
    FxCalcTextFxPadding(fx, size, &pad_min, &pad_max);
    float x = pos.x + pad_min.x;
    float y = pos.y + pad_min.y;
    const bool has_displacement = (fx->Skew != 0.0f) || (fx->Anim != ImDrawTextAnim_None) || (fx->GlyphCallback != NULL) || fx->Warp.IsActive()
        || ((fx->OutlineCol & IM_COL32_A_MASK) != 0 && fx->OutlineSize > 0.0f)
        || ((fx->ShadowCol & IM_COL32_A_MASK) != 0 && (fx->ShadowOffset.x != 0.0f || fx->ShadowOffset.y != 0.0f));
    const float vertical_pad = has_displacement ? (size * 2.0f + pad_min.y + pad_max.y) : 0.0f;
    if (y - vertical_pad > clip_rect.w)
        return;

    flags |= draw_list->Flags;
    if (!has_displacement && (flags & ImDrawFlags_TextNoPixelSnap) == 0)
    {
        x = IM_TRUNC(x);
        y = IM_TRUNC(y);
    }

    if (!text_end)
        text_end = text_begin + ImStrlen(text_begin);
    if (text_begin == text_end)
        return;

    const float line_height = size;
    ImFontBaked* baked = font->GetFontBaked(size);
    const float scale = size / baked->Size;
    const float ascent_scaled = baked->Ascent * scale;
    const float origin_x = x;
    const bool word_wrap_enabled = (wrap_width > 0.0f);
    const bool want_fine_clip = (flags & ImDrawTextFlags_CpuFineClip) != 0;
    const bool cpu_fine_clip = want_fine_clip && !has_displacement;
    const bool gpu_fine_clip = want_fine_clip && has_displacement;
    const float horiz_pad = fabsf(fx->Skew) * size + (has_displacement ? (size * 2.0f + pad_min.x + pad_max.x) : 0.0f);

    ImVector<FxGlyphEntry> glyphs;
    ImVector<FxLineBounds> lines;
    glyphs.reserve((int)(text_end - text_begin));

    ImVec2 text_min(FLT_MAX, FLT_MAX);
    ImVec2 text_max(-FLT_MAX, -FLT_MAX);
    int cur_line = 0;
    FxLineBounds cur_lb;
    cur_lb.Min = ImVec2(FLT_MAX, FLT_MAX);
    cur_lb.Max = ImVec2(-FLT_MAX, -FLT_MAX);
    lines.push_back(cur_lb);

    const char* s = text_begin;
    const char* word_wrap_eol = NULL;

    while (s < text_end)
    {
        if (word_wrap_enabled)
        {
            if (!word_wrap_eol)
                word_wrap_eol = ImFontCalcWordWrapPositionEx(font, size, s, text_end, wrap_width - (x - origin_x), flags);
            if (s >= word_wrap_eol)
            {
                x = origin_x;
                y += line_height;
                if (y - vertical_pad > clip_rect.w)
                    break;
                cur_line++;
                lines.push_back(cur_lb);
                word_wrap_eol = NULL;
                s = ImTextCalcWordWrapNextLineStart(s, text_end, flags);
                continue;
            }
        }

        unsigned int c = (unsigned int)(unsigned char)*s;
        if (c < 0x80)
            s += 1;
        else
            s += ImTextCharFromUtf8(&c, s, text_end);

        if (c < 32)
        {
            if (c == '\n')
            {
                x = origin_x;
                y += line_height;
                if (y - vertical_pad > clip_rect.w)
                    break;
                cur_line++;
                lines.push_back(cur_lb);
                continue;
            }
            if (c == '\r')
                continue;
        }

        const ImFontGlyph* glyph = baked->FindGlyph((ImWchar)c);
        const float char_width = glyph->AdvanceX * scale;
        if (glyph->Visible && (y + line_height + vertical_pad >= clip_rect.y))
        {
            float x1 = x + glyph->X0 * scale;
            float x2 = x + glyph->X1 * scale;
            float y1 = y + glyph->Y0 * scale;
            float y2 = y + glyph->Y1 * scale;
            if (x1 - horiz_pad <= clip_rect.z && x2 + horiz_pad >= clip_rect.x)
            {
                float u1 = glyph->U0, v1 = glyph->V0;
                float u2 = glyph->U1, v2 = glyph->V1;
                if (cpu_fine_clip)
                {
                    if (x1 < clip_rect.x) { u1 = u1 + (1.0f - (x2 - clip_rect.x) / (x2 - x1)) * (u2 - u1); x1 = clip_rect.x; }
                    if (y1 < clip_rect.y) { v1 = v1 + (1.0f - (y2 - clip_rect.y) / (y2 - y1)) * (v2 - v1); y1 = clip_rect.y; }
                    if (x2 > clip_rect.z) { u2 = u1 + ((clip_rect.z - x1) / (x2 - x1)) * (u2 - u1); x2 = clip_rect.z; }
                    if (y2 > clip_rect.w) { v2 = v1 + ((clip_rect.w - y1) / (y2 - y1)) * (v2 - v1); y2 = clip_rect.w; }
                    if (y1 >= y2 || x1 >= x2)
                    {
                        x += char_width;
                        continue;
                    }
                }

                FxGlyphEntry ge;
                ge.X1 = x1; ge.Y1 = y1; ge.X2 = x2; ge.Y2 = y2;
                ge.U1 = u1; ge.V1 = v1; ge.U2 = u2; ge.V2 = v2;
                ge.BaselineY = y + ascent_scaled;
                ge.Line = cur_line;
                ge.Colored = (glyph->Colored != 0);
                glyphs.push_back(ge);

                if (x1 < text_min.x) text_min.x = x1;
                if (y1 < text_min.y) text_min.y = y1;
                if (x2 > text_max.x) text_max.x = x2;
                if (y2 > text_max.y) text_max.y = y2;

                FxLineBounds& lb = lines[cur_line];
                if (x1 < lb.Min.x) lb.Min.x = x1;
                if (y1 < lb.Min.y) lb.Min.y = y1;
                if (x2 > lb.Max.x) lb.Max.x = x2;
                if (y2 > lb.Max.y) lb.Max.y = y2;
            }
        }
        x += char_width;
    }

    if (glyphs.Size == 0)
        return;

    if (gpu_fine_clip)
        draw_list->PushClipRect(ImVec2(clip_rect.x, clip_rect.y), ImVec2(clip_rect.z, clip_rect.w), true);
    FxRenderGlyphList(draw_list, glyphs, lines, text_min, text_max, col, size, *fx);
    if (gpu_fine_clip)
        draw_list->PopClipRect();
}

void ImGui::FxFontRenderChar(ImFont* font, ImDrawList* draw_list, float size, const ImVec2& pos, ImU32 col, ImWchar c, const ImVec4* cpu_fine_clip, const ImDrawTextFx* fx)
{
    if (fx == NULL)
        return;

    ImFontBaked* baked = font->GetFontBaked(size);
    const ImFontGlyph* glyph = baked->FindGlyph(c);
    if (!glyph || !glyph->Visible)
        return;

    const float scale = (size >= 0.0f) ? (size / baked->Size) : 1.0f;
    float x = pos.x;
    float y = pos.y;
    const bool has_displacement = (fx->Skew != 0.0f) || (fx->Anim != ImDrawTextAnim_None) || (fx->GlyphCallback != NULL) || fx->Warp.IsActive();
    if (!has_displacement && (draw_list->Flags & ImDrawFlags_TextNoPixelSnap) == 0)
    {
        x = IM_TRUNC(x);
        y = IM_TRUNC(y);
    }

    float x1 = x + glyph->X0 * scale;
    float x2 = x + glyph->X1 * scale;
    float y1 = y + glyph->Y0 * scale;
    float y2 = y + glyph->Y1 * scale;
    float u1 = glyph->U0, v1 = glyph->V0;
    float u2 = glyph->U1, v2 = glyph->V1;

    if (cpu_fine_clip != NULL && !has_displacement)
    {
        if (x1 > cpu_fine_clip->z || x2 < cpu_fine_clip->x)
            return;
        if (x1 < cpu_fine_clip->x) { u1 = u1 + (1.0f - (x2 - cpu_fine_clip->x) / (x2 - x1)) * (u2 - u1); x1 = cpu_fine_clip->x; }
        if (y1 < cpu_fine_clip->y) { v1 = v1 + (1.0f - (y2 - cpu_fine_clip->y) / (y2 - y1)) * (v2 - v1); y1 = cpu_fine_clip->y; }
        if (x2 > cpu_fine_clip->z) { u2 = u1 + ((cpu_fine_clip->z - x1) / (x2 - x1)) * (u2 - u1); x2 = cpu_fine_clip->z; }
        if (y2 > cpu_fine_clip->w) { v2 = v1 + ((cpu_fine_clip->w - y1) / (y2 - y1)) * (v2 - v1); y2 = cpu_fine_clip->w; }
        if (y1 >= y2 || x1 >= x2)
            return;
    }

    ImVector<FxGlyphEntry> glyphs;
    FxGlyphEntry ge;
    ge.X1 = x1; ge.Y1 = y1; ge.X2 = x2; ge.Y2 = y2;
    ge.U1 = u1; ge.V1 = v1; ge.U2 = u2; ge.V2 = v2;
    ge.BaselineY = y + baked->Ascent * scale;
    ge.Line = 0;
    ge.Colored = (glyph->Colored != 0);
    glyphs.push_back(ge);

    ImVector<FxLineBounds> lines;
    FxLineBounds lb = { ImVec2(x1, y1), ImVec2(x2, y2) };
    lines.push_back(lb);

    FxRenderGlyphList(draw_list, glyphs, lines, lb.Min, lb.Max, col, (size >= 0.0f) ? size : baked->Size, *fx);
}

//-----------------------------------------------------------------------------
// [SECTION] Animation State Pool & Public Animation API
//-----------------------------------------------------------------------------

template<typename T>
static T* FxGetOrCreateState(ImPool<T>& pool, ImGuiStorage& map, ImGuiID id, bool* out_created)
{
    int idx = map.GetInt(id, -1);
    if (idx >= 0)
    {
        if (out_created) *out_created = false;
        return pool.GetByIndex(idx);
    }
    T* st = pool.Add();
    idx = pool.GetIndex(st);
    map.SetInt(id, idx);
    if (out_created) *out_created = true;
    return st;
}

template<typename T>
static T* FxFindState(ImPool<T>& pool, ImGuiStorage& map, ImGuiID id)
{
    const int idx = map.GetInt(id, -1);
    return (idx >= 0) ? pool.GetByIndex(idx) : NULL;
}

template<typename T>
static void FxGcStatePool(ImPool<T>& pool, ImGuiStorage& map, int current_frame)
{
    int write_i = 0;
    for (int i = 0; i < map.Data.Size; i++)
    {
        const ImGuiStoragePair& pair = map.Data[i];
        T* st = pool.GetByIndex(pair.val_i);
        const int age = current_frame - st->LastFrameTouched;
        const bool expire = (st->Settled && age > 120) || (age > 360);
        if (expire)
            pool.Remove(pair.val_i, st);
        else
        {
            if (write_i != i)
                map.Data[write_i] = pair;
            write_i++;
        }
    }
    map.Data.resize(write_i);
}

static ImVec4 FxAnimSpringVec4Impl(ImGuiID id, const ImVec4& target, int dims, const ImGuiSpring& spring, float pos_eps, float vel_eps)
{
    ImGuiContext& g = *GImGui;
    bool created = false;
    ImGuiFxAnimState* st = FxGetOrCreateState(g.Fx.AnimStates, g.Fx.AnimMap, id, &created);
    st->LastFrameTouched = g.FrameCount;
    if (created)
    {
        st->ID = id;
        st->Value = target;
        st->Velocity = ImVec4(0, 0, 0, 0);
        st->TargetValue = target;
        st->IsTween = false;
        st->Settled = true;
        st->LastFrameUpdated = g.FrameCount;
        return target;
    }

    if (st->LastFrameUpdated != g.FrameCount)
    {
        st->LastFrameUpdated = g.FrameCount;
        st->IsTween = false;
        st->TargetValue = target;
        const float dt = g.IO.DeltaTime;
        bool settled = true;
        if (dims >= 1) settled &= FxStepSpring1D(st->Value.x, st->Velocity.x, target.x, spring, dt, pos_eps, vel_eps);
        if (dims >= 2) settled &= FxStepSpring1D(st->Value.y, st->Velocity.y, target.y, spring, dt, pos_eps, vel_eps);
        if (dims >= 3) settled &= FxStepSpring1D(st->Value.z, st->Velocity.z, target.z, spring, dt, pos_eps, vel_eps);
        if (dims >= 4) settled &= FxStepSpring1D(st->Value.w, st->Velocity.w, target.w, spring, dt, pos_eps, vel_eps);
        st->Settled = settled;
    }
    return st->Value;
}

float ImGui::AnimSpring(ImGuiID id, float target, const ImGuiSpring& spring)
{
    return FxAnimSpringVec4Impl(id, ImVec4(target, 0, 0, 0), 1, spring, 1e-4f, 1e-3f).x;
}

ImVec2 ImGui::AnimSpring(ImGuiID id, const ImVec2& target, const ImGuiSpring& spring)
{
    const ImVec4 v = FxAnimSpringVec4Impl(id, ImVec4(target.x, target.y, 0, 0), 2, spring, 1e-4f, 1e-3f);
    return ImVec2(v.x, v.y);
}

ImVec4 ImGui::AnimSpring(ImGuiID id, const ImVec4& target, const ImGuiSpring& spring)
{
    return FxAnimSpringVec4Impl(id, target, 4, spring, 1e-4f, 1e-3f);
}

ImU32 ImGui::AnimSpringColor(ImGuiID id, ImU32 target, const ImGuiSpring& spring)
{
    const ImVec4 tv = ColorConvertU32ToFloat4(target);
    ImVec4 v = FxAnimSpringVec4Impl(id, tv, 4, spring, 1e-3f, 5e-3f);
    v.x = FxClamp01(v.x);
    v.y = FxClamp01(v.y);
    v.z = FxClamp01(v.z);
    v.w = FxClamp01(v.w);
    return ColorConvertFloat4ToU32(v);
}

float ImGui::AnimTween(ImGuiID id, float target, float duration, ImGuiEase ease)
{
    ImGuiContext& g = *GImGui;
    bool created = false;
    ImGuiFxAnimState* st = FxGetOrCreateState(g.Fx.AnimStates, g.Fx.AnimMap, id, &created);
    st->LastFrameTouched = g.FrameCount;
    if (created || duration <= 0.0f)
    {
        st->ID = id;
        st->Value = ImVec4(target, 0, 0, 0);
        st->Velocity = ImVec4(0, 0, 0, 0);
        st->StartValue = st->Value;
        st->TargetValue = st->Value;
        st->Elapsed = duration;
        st->Duration = duration;
        st->Ease = ease;
        st->IsTween = true;
        st->Settled = true;
        st->LastFrameUpdated = g.FrameCount;
        return target;
    }

    if (fabsf(target - st->TargetValue.x) > 1e-6f || !st->IsTween)
    {
        st->StartValue = st->Value;
        st->TargetValue.x = target;
        st->Elapsed = 0.0f;
        st->Duration = duration;
        st->Ease = ease;
        st->IsTween = true;
        st->Settled = false;
    }

    if (st->LastFrameUpdated != g.FrameCount)
    {
        st->LastFrameUpdated = g.FrameCount;
        if (!st->Settled)
        {
            st->Elapsed += ImClamp(g.IO.DeltaTime, 0.0f, 0.1f);
            if (st->Elapsed >= st->Duration)
            {
                st->Value.x = st->TargetValue.x;
                st->Velocity.x = 0.0f;
                st->Settled = true;
            }
            else
            {
                const float t = st->Elapsed / st->Duration;
                const float e = Ease(st->Ease, t);
                const float prev = st->Value.x;
                st->Value.x = st->StartValue.x + (st->TargetValue.x - st->StartValue.x) * e;
                st->Velocity.x = (g.IO.DeltaTime > 1e-6f) ? ((st->Value.x - prev) / g.IO.DeltaTime) : 0.0f;
            }
        }
    }
    return st->Value.x;
}

void ImGui::AnimSnap(ImGuiID id, const ImVec4& value)
{
    ImGuiContext& g = *GImGui;
    ImGuiFxAnimState* st = FxGetOrCreateState(g.Fx.AnimStates, g.Fx.AnimMap, id, NULL);
    st->ID = id;
    st->Value = value;
    st->Velocity = ImVec4(0, 0, 0, 0);
    st->StartValue = value;
    st->TargetValue = value;
    st->Settled = true;
    st->LastFrameTouched = g.FrameCount;
    st->LastFrameUpdated = g.FrameCount;
}

void ImGui::AnimKick(ImGuiID id, const ImVec4& velocity)
{
    ImGuiContext& g = *GImGui;
    bool created = false;
    ImGuiFxAnimState* st = FxGetOrCreateState(g.Fx.AnimStates, g.Fx.AnimMap, id, &created);
    if (created)
    {
        st->ID = id;
        st->Value = ImVec4(0, 0, 0, 0);
        st->TargetValue = ImVec4(0, 0, 0, 0);
    }
    st->Velocity.x += velocity.x;
    st->Velocity.y += velocity.y;
    st->Velocity.z += velocity.z;
    st->Velocity.w += velocity.w;
    st->IsTween = false;
    st->Settled = false;
    st->LastFrameTouched = g.FrameCount;
}

bool ImGui::AnimIsSettled(ImGuiID id)
{
    ImGuiContext& g = *GImGui;
    ImGuiFxAnimState* st = FxFindState(g.Fx.AnimStates, g.Fx.AnimMap, id);
    return (st == NULL) || st->Settled;
}

//-----------------------------------------------------------------------------
// [SECTION] Inverse Warp / Transform Hit-Testing (Exact Warped Widget Input)
//-----------------------------------------------------------------------------

static ImVec2 FxInverseWarpPoint(const ImDrawWarp& warp, const ImVec2& target)
{
    if (!warp.IsActive())
        return target;

    // 2D damped Newton-Raphson inversion of target = warp.Apply(q)
    ImVec2 q = target;
    const float eps = 0.5f;
    const float inv_2eps = 0.5f / eps;
    for (int iter = 0; iter < 6; iter++)
    {
        const ImVec2 fq = warp.Apply(q);
        const float ex = fq.x - target.x;
        const float ey = fq.y - target.y;
        if (ex * ex + ey * ey < 1e-4f)
            break;

        const ImVec2 pxp = warp.Apply(ImVec2(q.x + eps, q.y));
        const ImVec2 pxm = warp.Apply(ImVec2(q.x - eps, q.y));
        const ImVec2 pyp = warp.Apply(ImVec2(q.x, q.y + eps));
        const ImVec2 pym = warp.Apply(ImVec2(q.x, q.y - eps));

        const float j00 = (pxp.x - pxm.x) * inv_2eps;
        const float j10 = (pxp.y - pxm.y) * inv_2eps;
        const float j01 = (pyp.x - pym.x) * inv_2eps;
        const float j11 = (pyp.y - pym.y) * inv_2eps;
        const float det = j00 * j11 - j01 * j10;

        float sx, sy;
        if (fabsf(det) > 1e-5f)
        {
            const float inv_det = 1.0f / det;
            sx = ( j11 * ex - j01 * ey) * inv_det;
            sy = (-j10 * ex + j00 * ey) * inv_det;
        }
        else
        {
            sx = ex * 0.5f;
            sy = ey * 0.5f;
        }

        // Clamp step magnitude to keep extreme warps/singularities stable
        const float step_len2 = sx * sx + sy * sy;
        if (step_len2 > 6400.0f)
        {
            const float inv_s = 80.0f / sqrtf(step_len2);
            sx *= inv_s;
            sy *= inv_s;
        }
        q.x -= sx;
        q.y -= sy;
    }
    return q;
}

static ImVec2 FxInverseFxPoint(const ImDrawFx& fx, const ImVec2& pt, const ImVec2& auto_center)
{
    ImVec2 p = pt;
    if (!fx.Transform.IsIdentity())
        p = fx.Transform.Inverse().Apply(p);
    if (fx.Warp.IsActive())
    {
        ImDrawWarp w = fx.Warp;
        if (FxWarpNeedsCenter(w.Type) && w.Center.x == 0.0f && w.Center.y == 0.0f)
            w.Center = auto_center;
        p = FxInverseWarpPoint(w, p);
    }
    return p;
}

static bool FxRemapIoMouse(const ImDrawFx& fx, const ImVec2& auto_center, ImVec2& out_pos, ImVec2& out_prev, ImVec2 out_clicked[5])
{
    if (fx.Transform.IsIdentity() && !fx.Warp.IsActive())
        return false;
    ImGuiIO& io = GImGui->IO;
    out_pos = io.MousePos;
    out_prev = io.MousePosPrev;
    for (int b = 0; b < 5; b++)
        out_clicked[b] = io.MouseClickedPos[b];

    if (ImGui::IsMousePosValid(&io.MousePos))
        io.MousePos = FxInverseFxPoint(fx, io.MousePos, auto_center);
    if (ImGui::IsMousePosValid(&io.MousePosPrev))
        io.MousePosPrev = FxInverseFxPoint(fx, io.MousePosPrev, auto_center);
    for (int b = 0; b < 5; b++)
        if (ImGui::IsMousePosValid(&io.MouseClickedPos[b]))
            io.MouseClickedPos[b] = FxInverseFxPoint(fx, io.MouseClickedPos[b], auto_center);
    return true;
}

static void FxRestoreIoMouse(const ImVec2& saved_pos, const ImVec2& saved_prev, const ImVec2 saved_clicked[5])
{
    ImGuiIO& io = GImGui->IO;
    io.MousePos = saved_pos;
    io.MousePosPrev = saved_prev;
    for (int b = 0; b < 5; b++)
        io.MouseClickedPos[b] = saved_clicked[b];
}

//-----------------------------------------------------------------------------
// [SECTION] Public FX Scope, Text FX Scope & Anchor API
//-----------------------------------------------------------------------------

void ImGui::PushFx(const ImDrawFx& fx)
{
    ImGuiContext& g = *GImGui;
    ImGuiWindow* window = GetCurrentWindow();
    FxItemFlush(window);

    const ImGuiID scope_key = window->ID ^ ((ImGuiID)(++g.Fx.ScopeCounter) * 0x9E3779B9u);
    ImVec2 auto_center = window->DC.CursorPos + ImVec2(ImMax(window->Size.x * 0.35f, 40.0f), 40.0f);
    if (fx.Warp.IsActive() && FxWarpNeedsCenter(fx.Warp.Type))
    {
        if (fx.Warp.Center.x != 0.0f || fx.Warp.Center.y != 0.0f)
            auto_center = fx.Warp.Center;
        else
        {
            const float cx = g.Fx.ScopeCenterMapX.GetFloat(scope_key, -FLT_MAX);
            const float cy = g.Fx.ScopeCenterMapY.GetFloat(scope_key, -FLT_MAX);
            if (cx > -FLT_MAX * 0.5f && cy > -FLT_MAX * 0.5f)
                auto_center = ImVec2(cx, cy);
        }
    }

    ImGuiFxInputScope in_scope;
    in_scope.ScopeKey = scope_key;
    in_scope.Fx = fx;
    in_scope.ResolvedCenter = auto_center;
    in_scope.MouseRemapped = FxRemapIoMouse(fx, auto_center, in_scope.SavedMousePos, in_scope.SavedMousePosPrev, in_scope.SavedMouseClickedPos);
    g.Fx.ScopeInputStack.push_back(in_scope);

    window->DrawList->PushFx(fx);
}

void ImGui::PushTransform(const ImDrawTransform& transform, ImDrawFxFlags flags)
{
    ImDrawFx fx;
    fx.Flags = flags;
    fx.Transform = transform;
    PushFx(fx);
}

void ImGui::PushWarp(const ImDrawWarp& warp, ImDrawFxFlags flags)
{
    ImDrawFx fx;
    fx.Flags = flags;
    fx.Warp = warp;
    PushFx(fx);
}

void ImGui::PushGradient(const ImDrawGradient& gradient)
{
    ImDrawFx fx;
    fx.Gradient = gradient;
    PushFx(fx);
}

void ImGui::PushFxAlpha(float alpha)
{
    ImDrawFx fx;
    fx.Alpha = alpha;
    PushFx(fx);
}

void ImGui::PopFx(int count)
{
    ImGuiContext& g = *GImGui;
    ImGuiWindow* window = GetCurrentWindow();
    FxItemFlush(window);
    ImDrawList* dl = window->DrawList;
    while (count > 0)
    {
        if (g.Fx.ScopeInputStack.Size > 0)
        {
            const ImGuiFxInputScope in_scope = g.Fx.ScopeInputStack.back();
            g.Fx.ScopeInputStack.pop_back();
            if (in_scope.MouseRemapped)
                FxRestoreIoMouse(in_scope.SavedMousePos, in_scope.SavedMousePosPrev, in_scope.SavedMouseClickedPos);

            // Auto-resolve & cache pre-warp center for centered warps so visual warp and inverse hit-testing always match!
            if (dl->_FxStack.Size > 0)
            {
                ImDrawFxScope& dl_scope = dl->_FxStack.back();
                if (dl_scope.Fx.Warp.IsActive() && FxWarpNeedsCenter(dl_scope.Fx.Warp.Type) && dl_scope.Fx.Warp.Center.x == 0.0f && dl_scope.Fx.Warp.Center.y == 0.0f)
                {
                    if (dl_scope.VtxStart < dl->VtxBuffer.Size)
                    {
                        ImVec2 bmin(FLT_MAX, FLT_MAX), bmax(-FLT_MAX, -FLT_MAX);
                        for (int vi = dl_scope.VtxStart; vi < dl->VtxBuffer.Size; vi++)
                        {
                            const ImVec2& p = dl->VtxBuffer[vi].pos;
                            if (p.x < bmin.x) bmin.x = p.x;
                            if (p.y < bmin.y) bmin.y = p.y;
                            if (p.x > bmax.x) bmax.x = p.x;
                            if (p.y > bmax.y) bmax.y = p.y;
                        }
                        const ImVec2 c((bmin.x + bmax.x) * 0.5f, (bmin.y + bmax.y) * 0.5f);
                        dl_scope.Fx.Warp.Center = c;
                        g.Fx.ScopeCenterMapX.SetFloat(in_scope.ScopeKey, c.x);
                        g.Fx.ScopeCenterMapY.SetFloat(in_scope.ScopeKey, c.y);
                    }
                    else
                    {
                        dl_scope.Fx.Warp.Center = in_scope.ResolvedCenter;
                    }
                }
            }
        }
        dl->PopFx();
        count--;
    }
}

void ImGui::SetNextItemFx(const ImDrawFx& fx)
{
    ImGuiContext& g = *GImGui;
    g.Fx.NextItemFx = fx;
    g.Fx.HasNextItemFx = true;
}

void ImGui::SetNextPopupAnchor(const ImVec2& anchor_min, const ImVec2& anchor_max)
{
    ImGuiContext& g = *GImGui;
    g.Fx.NextPopupAnchorRect = ImRect(anchor_min, anchor_max);
    g.Fx.HasNextPopupAnchor = true;
}

void ImGui::SetNextWindowGlass(bool enabled)
{
    ImGuiContext& g = *GImGui;
    g.Fx.HasNextWindowGlass = true;
    g.Fx.NextWindowGlass = enabled;
}

bool ImGui::BeginFloatingGlass(const char* name, bool* p_open, ImGuiWindowFlags flags)
{
    ImGuiContext& g = *GImGui;
    SetNextWindowGlass(true);
    PushStyleColor(ImGuiCol_WindowBg, g.Style.Colors[ImGuiCol_PopupBg]);
    PushStyleVar(ImGuiStyleVar_WindowRounding, g.Style.PopupRounding);
    PushStyleVar(ImGuiStyleVar_WindowBorderSize, 0.0f);
    const bool open = Begin(name, p_open, flags | ImGuiWindowFlags_NoTitleBar);
    PopStyleVar(2);
    PopStyleColor();
    return open;
}

static ImVec2 FxComputeFloatingAnchorPos(const ImRect& host_rect, const ImVec2& overlay_size, ImGuiFloatingAnchor anchor, const ImVec2& margin, ImVec2* out_pivot)
{
    ImVec2 pivot(0.5f, 1.0f);
    ImVec2 pt;
    switch (anchor)
    {
    case ImGuiFloatingAnchor_TopLeft:      pivot = ImVec2(0.0f, 0.0f); pt = ImVec2(host_rect.Min.x + margin.x, host_rect.Min.y + margin.y); break;
    case ImGuiFloatingAnchor_TopCenter:    pivot = ImVec2(0.5f, 0.0f); pt = ImVec2((host_rect.Min.x + host_rect.Max.x) * 0.5f, host_rect.Min.y + margin.y); break;
    case ImGuiFloatingAnchor_TopRight:     pivot = ImVec2(1.0f, 0.0f); pt = ImVec2(host_rect.Max.x - margin.x, host_rect.Min.y + margin.y); break;
    case ImGuiFloatingAnchor_CenterLeft:   pivot = ImVec2(0.0f, 0.5f); pt = ImVec2(host_rect.Min.x + margin.x, (host_rect.Min.y + host_rect.Max.y) * 0.5f); break;
    case ImGuiFloatingAnchor_Center:       pivot = ImVec2(0.5f, 0.5f); pt = ImVec2((host_rect.Min.x + host_rect.Max.x) * 0.5f, (host_rect.Min.y + host_rect.Max.y) * 0.5f); break;
    case ImGuiFloatingAnchor_CenterRight:  pivot = ImVec2(1.0f, 0.5f); pt = ImVec2(host_rect.Max.x - margin.x, (host_rect.Min.y + host_rect.Max.y) * 0.5f); break;
    case ImGuiFloatingAnchor_BottomLeft:   pivot = ImVec2(0.0f, 1.0f); pt = ImVec2(host_rect.Min.x + margin.x, host_rect.Max.y - margin.y); break;
    default:
    case ImGuiFloatingAnchor_BottomCenter: pivot = ImVec2(0.5f, 1.0f); pt = ImVec2((host_rect.Min.x + host_rect.Max.x) * 0.5f, host_rect.Max.y - margin.y); break;
    case ImGuiFloatingAnchor_BottomRight:  pivot = ImVec2(1.0f, 1.0f); pt = ImVec2(host_rect.Max.x - margin.x, host_rect.Max.y - margin.y); break;
    case ImGuiFloatingAnchor_Custom:       pivot = ImVec2(0.0f, 0.0f); pt = ImVec2(host_rect.Min.x + margin.x, host_rect.Min.y + margin.y); break;
    }
    if (out_pivot) *out_pivot = pivot;
    return ImVec2(pt.x - overlay_size.x * pivot.x, pt.y - overlay_size.y * pivot.y);
}

bool ImGui::BeginFloatingOverlay(const char* id, ImGuiFloatingAnchor anchor, const ImVec2& margin, const ImVec2& size, ImGuiFloatingFlags flags)
{
    ImGuiContext& g = *GImGui;
    const ImGuiStyle& style = g.Style;

    ImGuiWindow* host = NULL;
    if ((flags & ImGuiFloatingFlags_Viewport) == 0 && g.CurrentWindow != NULL && !g.CurrentWindow->IsFallbackWindow)
        host = (flags & ImGuiFloatingFlags_RootWindow) ? g.CurrentWindow->RootWindow : g.CurrentWindow;
    if (host != NULL)
    {
        FxItemFlush(host);
        if (host->Collapsed || host->Hidden || host->SkipItems)
            return false;
    }

    char win_name[128];
    ImFormatString(win_name, IM_COUNTOF(win_name), "##FxFloat_%08X_%s", host ? host->ID : 0u, (id && id[0]) ? id : "overlay");

    ImGuiWindow* existing = FindWindowByName(win_name);
    ImGuiFxWindowState* existing_st = existing ? FxFindState(g.Fx.WindowStates, g.Fx.WindowMap, existing->ID) : NULL;

    // Anchor rect: host's non-scrolling logical InnerRect (or viewport WorkRect).
    // Note: host drag/lift/tilt transforms are composed identically onto host-attached overlays in
    // FxApplyWindowAppear() during the same Render() pass for exact 0-frame tracking with zero lag!
    ImRect host_rect;
    if (host != NULL)
    {
        host_rect = (host->InnerRect.GetWidth() > 1.0f && host->InnerRect.GetHeight() > 1.0f) ? host->InnerRect : host->Rect();
    }
    else
    {
        ImGuiViewport* vp = GetMainViewport();
        host_rect = ImRect(vp->WorkPos, vp->WorkPos + vp->WorkSize);
    }

    const bool auto_size = ((flags & ImGuiFloatingFlags_AutoResize) != 0) || (size.x <= 0.0f && size.y <= 0.0f);
    ImVec2 est_size = size;
    if (est_size.x <= 0.0f) est_size.x = (existing && existing->Size.x > 1.0f) ? existing->Size.x : 0.0f;
    if (est_size.y <= 0.0f) est_size.y = (existing && existing->Size.y > 1.0f) ? existing->Size.y : 0.0f;

    ImVec2 pivot(0.5f, 1.0f);
    ImVec2 base_top_left = FxComputeFloatingAnchorPos(host_rect, est_size, anchor, margin, &pivot);
    const bool is_draggable = (flags & ImGuiFloatingFlags_Draggable) != 0;
    const bool is_dragging_this = (existing != NULL && g.MovingWindow != NULL && g.MovingWindow->RootWindow == existing);

    if (existing == NULL && est_size.x <= 0.0f && est_size.y <= 0.0f)
    {
        // First frame auto-sized: pass pivot directly to SetNextWindowPos so ImGui centers/right-aligns cleanly on frame 1!
        ImVec2 raw_anchor = base_top_left;
        SetNextWindowPos(raw_anchor, ImGuiCond_Always, pivot);
    }
    else if (!is_dragging_this)
    {
        ImVec2 desired = base_top_left;
        if (is_draggable && existing_st != NULL)
            desired += existing_st->FloatingDragOffset;
        if ((flags & ImGuiFloatingFlags_ClipToHost) != 0 && host_rect.GetWidth() > est_size.x && host_rect.GetHeight() > est_size.y)
        {
            desired.x = ImClamp(desired.x, host_rect.Min.x + 4.0f, host_rect.Max.x - est_size.x - 4.0f);
            desired.y = ImClamp(desired.y, host_rect.Min.y + 4.0f, host_rect.Max.y - est_size.y - 4.0f);
        }
        SetNextWindowPos(ImTrunc(desired), ImGuiCond_Always);
    }
    if (!auto_size && (size.x > 0.0f || size.y > 0.0f))
        SetNextWindowSize(size, ImGuiCond_Always);

    const bool is_frameless = (flags & ImGuiFloatingFlags_Frameless) != 0;
    const bool no_bg = is_frameless || ((flags & ImGuiFloatingFlags_NoBackground) != 0);
    const bool use_glass = (flags & ImGuiFloatingFlags_LiquidGlass) != 0 && !no_bg;
    SetNextWindowGlass(use_glass);

    const float pill_r = (flags & ImGuiFloatingFlags_CircleShape) ? ((est_size.y > 2.0f) ? est_size.y * 0.5f : 26.0f)
                       : (flags & ImGuiFloatingFlags_PillShape)   ? ((est_size.y > 2.0f) ? est_size.y * 0.5f : 22.0f)
                                                                  : style.PopupRounding;
    PushStyleColor(ImGuiCol_WindowBg, style.Colors[ImGuiCol_PopupBg]);
    PushStyleVar(ImGuiStyleVar_WindowRounding, pill_r);
    PushStyleVar(ImGuiStyleVar_WindowBorderSize, 0.0f);
    PushStyleVar(ImGuiStyleVar_WindowPadding, is_frameless ? ImVec2(6.0f, 6.0f) : ((flags & ImGuiFloatingFlags_PillShape) ? ImVec2(14.0f, 8.0f) : ImVec2(12.0f, 9.0f)));
    PushStyleVar(ImGuiStyleVar_WindowMinSize, ImVec2(24.0f, 24.0f));

    ImGuiWindowFlags wflags = ImGuiWindowFlags_FloatingOverlay | ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoCollapse |
                              ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse | ImGuiWindowFlags_NoSavedSettings |
                              ImGuiWindowFlags_NoFocusOnAppearing | ImGuiWindowFlags_NoBringToFrontOnFocus;
    if (!is_draggable)                          wflags |= ImGuiWindowFlags_NoMove;
    if (auto_size || is_frameless)              wflags |= ImGuiWindowFlags_AlwaysAutoResize;
    if (no_bg)                                  wflags |= ImGuiWindowFlags_NoBackground;
    if (is_frameless)                           wflags |= ImGuiWindowFlags_FloatingPassthroughGaps;
    if (flags & ImGuiFloatingFlags_PassThrough) wflags |= ImGuiWindowFlags_NoInputs;

    g.Fx.NextFloatingForceViewport = (host == NULL);
    g.Fx.NextFloatingForceRoot = ((flags & ImGuiFloatingFlags_RootWindow) != 0);
    Begin(win_name, NULL, wflags);
    ImGuiWindow* overlay = g.CurrentWindow;
    if (host != NULL)
    {
        overlay->FloatingHostWindow = host;
        if (ImGuiWindow* host_root = host->RootWindow)
            if (!host_root->DC.FloatingOverlays.contains(overlay))
                host_root->DC.FloatingOverlays.push_back(overlay);
    }

    ImGuiFxWindowState* st = FxGetOrCreateState(g.Fx.WindowStates, g.Fx.WindowMap, overlay->ID, NULL);
    st->WindowID = overlay->ID;
    st->IsFloatingOverlay = true;
    st->FloatingHostWindowID = host ? host->ID : 0u;
    st->FloatingActiveFrame = g.FrameCount;
    st->FloatingFlags = flags;
    st->FloatingLastSize = overlay->Size;
    if (is_frameless && (flags & ImGuiFloatingFlags_LiquidGlass) != 0)
    {
        st->ForceGlassSurface = true;
        st->ForceGlassFrame = g.FrameCount;
    }
    st->LastFrameTouched = g.FrameCount;

    ImGuiFxFloatingEntry entry;
    entry.HostWindow = host;
    entry.OverlayWindow = overlay;
    entry.Flags = flags;
    entry.BaseAnchorPos = base_top_left;
    entry.StylePushed = true;
    g.Fx.FloatingStack.push_back(entry);
    return true;
}

void ImGui::EndFloatingOverlay()
{
    ImGuiContext& g = *GImGui;
    IM_ASSERT_USER_ERROR_RET(g.Fx.FloatingStack.Size > 0, "Calling EndFloatingOverlay() without matching BeginFloatingOverlay()!");
    const ImGuiFxFloatingEntry entry = g.Fx.FloatingStack.back();
    g.Fx.FloatingStack.pop_back();

    ImGuiWindow* overlay = entry.OverlayWindow;
    if (overlay != NULL && (entry.Flags & ImGuiFloatingFlags_Draggable) != 0)
    {
        if (ImGuiFxWindowState* st = FxFindState(g.Fx.WindowStates, g.Fx.WindowMap, overlay->ID))
        {
            if (g.MovingWindow != NULL && g.MovingWindow->RootWindow == overlay)
                st->FloatingDragOffset = overlay->Pos - entry.BaseAnchorPos;
        }
    }

    End();
    if (entry.StylePushed)
    {
        PopStyleVar(4);
        PopStyleColor();
    }
}

bool ImGui::FloatingButton(const char* label, ImGuiFloatingAnchor anchor, const ImVec2& margin, const ImVec2& size, ImGuiFloatingFlags flags)
{
    char ov_id[96];
    ImFormatString(ov_id, IM_COUNTOF(ov_id), "btn_%s", label ? label : "fab");
    bool pressed = false;
    ImGuiFloatingFlags ov_flags = flags | ImGuiFloatingFlags_AutoResize;
    if (BeginFloatingOverlay(ov_id, anchor, margin, ImVec2(0.0f, 0.0f), ov_flags))
    {
        // Over Liquid Glass the floating container itself IS the glass surface (exact Twin floatingContainerColor rule!)
        const bool is_glass = (ov_flags & ImGuiFloatingFlags_LiquidGlass) != 0;
        if (is_glass)
        {
            PushStyleColor(ImGuiCol_Button, ImVec4(0.0f, 0.0f, 0.0f, 0.0f));
            PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(1.0f, 1.0f, 1.0f, 0.12f));
            PushStyleColor(ImGuiCol_ButtonActive, ImVec4(1.0f, 1.0f, 1.0f, 0.22f));
            PushStyleVar(ImGuiStyleVar_FrameRounding, (ov_flags & ImGuiFloatingFlags_PillShape) ? 20.0f : GetStyle().FrameRounding);
        }
        pressed = Button(label, size);
        if (is_glass)
        {
            PopStyleVar();
            PopStyleColor(3);
        }
        EndFloatingOverlay();
    }
    return pressed;
}

bool ImGui::BeginFloating(const char* id, ImGuiFloatingAnchor anchor, const ImVec2& margin, ImGuiFloatingFlags flags)
{
    return BeginFloatingOverlay(id, anchor, margin, ImVec2(0.0f, 0.0f), flags | ImGuiFloatingFlags_Frameless | ImGuiFloatingFlags_AutoResize);
}

void ImGui::EndFloating()
{
    EndFloatingOverlay();
}

// Forward declarations for helpers defined below
static void FxDrawCursorLightScatter(ImDrawList* dl, const ImRect& bb, const ImVec2& mouse_pos, float intensity, float rounding, bool is_light_theme, ImDrawFlags round_flags = ImDrawFlags_RoundAll);
static void FxStepDropletLiquidState(ImGuiID id, const ImVec2& center, bool hovered, bool held, float* out_hover, float* out_press, ImVec2* out_drag);
static ImVec2 FxApplyWindowOverscrollToPoint(ImGuiWindow* window, ImVec2 pt);
static ImDrawTransform FxMakeDirectionalDropletTransform(const ImVec2& center, const ImVec2& shift, float base_scale, const ImVec2& drag, float max_stretch, float perp_squash_ratio, float drag_norm_px);
static void FxCaptureClosingDrawer(ImGuiWindow* win, ImGuiDrawerSide side);

// Circular Floating Action Button (FAB) matching reference 4.jpg ('+' orb) or spherical Liquid Glass orb:
// Backed natively by core BeginFloating() so it floats with 0-frame lockstep, gap pass-through & scroll immunity!
bool ImGui::FloatingCircleButton(const char* label, ImGuiFloatingAnchor anchor, const ImVec2& margin, float diameter, ImU32 accent_col, ImGuiFloatingFlags flags)
{
    ImGuiContext& g = *GImGui;
    const ImGuiStyle& style = g.Style;
    const float u = FxGetUiScale();
    const float d = (diameter <= 0.0f) ? (52.0f * u) : ImMax(diameter, 36.0f * u);

    char ov_id[96];
    ImFormatString(ov_id, IM_COUNTOF(ov_id), "fab_%s", (label && label[0]) ? label : "circle");
    bool pressed = false;
    const ImGuiFloatingFlags ov_flags = flags | ImGuiFloatingFlags_Frameless | ImGuiFloatingFlags_CircleShape | ImGuiFloatingFlags_AutoResize;
    if (BeginFloatingOverlay(ov_id, anchor, margin, ImVec2(0.0f, 0.0f), ov_flags))
    {
        ImGuiWindow* w = g.CurrentWindow;
        ImDrawList* dl = w->DrawList;
        const ImGuiID id = w->GetID(label ? label : "##fab");
        const ImVec2 pos = w->DC.CursorPos;
        const ImRect bb(pos, ImVec2(pos.x + d, pos.y + d));
        ItemSize(ImVec2(d, d));
        // Pass NoLiquid | NoColorTransition: FloatingCircleButton owns its exact elastic droplet transform & optics
        // so FxItemFlush() never double-transforms or paints a second ghost outline underneath!
        if (ItemAdd(bb, id, NULL, ImGuiItemFlags_NoLiquid | ImGuiItemFlags_NoColorTransition))
        {
            bool hovered = false, held = false;
            pressed = ButtonBehavior(bb, id, &hovered, &held);

            const ImVec2 center = bb.GetCenter();
            ImVec2 drag_pos(0.0f, 0.0f);
            float press_v = 0.0f, hover_v = 0.0f;
            FxStepDropletLiquidState(id, center, hovered, held, &hover_v, &press_v, &drag_pos);
            const float radius = d * 0.5f;
            const bool is_light = FxColorLuma(GetColorU32(ImGuiCol_WindowBg)) > 0.62f;
            const bool use_glass_orb = (accent_col == 0) && ((flags & ImGuiFloatingFlags_LiquidGlass) != 0);

            const int v0 = dl->VtxBuffer.Size;
            const int c0 = (dl->CmdBuffer.Size > 0 && dl->CmdBuffer.back().ElemCount == 0 && dl->CmdBuffer.back().UserCallback == NULL)
                ? (dl->CmdBuffer.Size - 1) : dl->CmdBuffer.Size;

            // Soft elevation shadow beneath circular FAB
            if (style.GlassEnabled && (flags & ImGuiFloatingFlags_NoShadow) == 0)
            {
                const float sh_r = 12.0f + 5.0f * press_v + 2.5f * hover_v;
                const float sh_a = (is_light ? 0.22f : 0.36f) * (1.0f + 0.18f * press_v) * style.Alpha;
                dl->AddShadowRect(bb.Min, bb.Max, IM_COL32(0, 0, 0, (int)(FxClamp01(sh_a) * 255.0f + 0.5f)), sh_r, ImVec2(0.0f, 5.0f + 2.5f * press_v), radius, ImDrawFlags_RoundAll);
            }

            if (use_glass_orb && style.GlassEnabled && (g.IO.BackendFlags & ImGuiBackendFlags_RendererHasLiquidGlass) != 0)
            {
                const ImU32 ref_col = GetColorU32(ImGuiCol_PopupBg);
                ImGuiLiquidGlassParams lp = FxBuildDefaultLiquidGlassParams(bb.Min, bb.Max, radius, ref_col, is_light, style, ImDrawFlags_RoundAll);
                lp.BlurRadius = 1.8f;
                lp.RefractionHeight = ImClamp(radius * 0.34f, 5.5f, 9.0f);
                lp.RefractionAmount = 14.5f + 4.0f * press_v;
                lp.DepthEffect = 0.14f;
                lp.ChromaticAberration = 0.46f;
                lp.Saturation = 1.40f;
                lp.RimAlpha = (is_light ? 0.68f : 0.74f);
                lp.Opacity = style.Alpha;
                dl->AddLiquidGlass(lp);
            }
            else
            {
                ImU32 fill = accent_col;
                if (fill == 0)
                    fill = GetColorU32(ImGuiCol_CheckboxSelectedBg);
                ImVec4 fv = ColorConvertU32ToFloat4(fill);
                const float boost = 1.0f + 0.08f * hover_v + 0.12f * press_v;
                fv.x = FxClamp01(fv.x * boost);
                fv.y = FxClamp01(fv.y * boost);
                fv.z = FxClamp01(fv.z * boost);
                fv.w *= style.Alpha;
                dl->AddRectFilled(bb.Min, bb.Max, ColorConvertFloat4ToU32(fv), radius, ImDrawFlags_RoundAll);
                // Delicate top-left spherical rim highlight
                FxDrawGlassHighlightAndSheen(dl, bb.Min, bb.Max, radius, (0.34f + 0.14f * hover_v) * style.Alpha, 0.10f * style.Alpha, style.GlassHighlightAngle, false, ImDrawFlags_RoundAll);
            }

            if ((hover_v > 0.02f || press_v > 0.02f) && IsMousePosValid(&g.IO.MousePos))
                FxDrawCursorLightScatter(dl, bb, g.IO.MousePos, ImMax(hover_v * 0.65f, press_v * 0.95f) * style.Alpha, radius, is_light);

            const int v_icon = dl->VtxBuffer.Size;
            const ImU32 icon_col = use_glass_orb ? GetColorU32(ImGuiCol_Text) : IM_COL32(255, 255, 255, (int)(255.0f * style.Alpha));
            const char* lbl_end = label ? FindRenderedTextEnd(label) : NULL;
            const int lbl_len = (label && lbl_end) ? (int)(lbl_end - label) : 0;
            if (lbl_len == 1 && label[0] == '+')
            {
                const float arm = ImTrunc(d * 0.21f);
                const float th = ImMax(2.4f, d * 0.052f);
                dl->AddLine(ImVec2(center.x - arm, center.y), ImVec2(center.x + arm, center.y), icon_col, th);
                dl->AddLine(ImVec2(center.x, center.y - arm), ImVec2(center.x, center.y + arm), icon_col, th);
            }
            else if (lbl_len == 1 && (label[0] == 'x' || label[0] == 'X'))
            {
                const float arm = ImTrunc(d * 0.165f);
                const float th = ImMax(2.2f, d * 0.050f);
                dl->AddLine(ImVec2(center.x - arm, center.y - arm), ImVec2(center.x + arm, center.y + arm), icon_col, th);
                dl->AddLine(ImVec2(center.x + arm, center.y - arm), ImVec2(center.x - arm, center.y + arm), icon_col, th);
            }
            else if (lbl_len > 0)
            {
                const ImVec2 tsz = CalcTextSize(label, lbl_end, false);
                dl->AddText(ImVec2(ImTrunc(center.x - tsz.x * 0.5f), ImTrunc(center.y - tsz.y * 0.5f)), icon_col, label, lbl_end);
            }

            // 360-deg Twin LiquidDrag stretch on circular backdrop + isotropic bounce on crisp icon!
            if (fabsf(press_v) > 0.004f || hover_v > 0.004f || fabsf(drag_pos.x) > 0.05f || fabsf(drag_pos.y) > 0.05f)
            {
                const float max_shift = 7.0f;
                const ImVec2 shift(max_shift * tanhf((0.15f * drag_pos.x) / max_shift), max_shift * tanhf((0.15f * drag_pos.y) / max_shift));
                const float base_sc = 1.0f + 0.04f * hover_v + 0.10f * press_v;
                const ImDrawTransform bg_xf = FxMakeDirectionalDropletTransform(center, shift, base_sc, drag_pos, 0.18f, 0.44f, 48.0f);
                dl->TransformVertices(v0, v_icon, bg_xf);
                ImDrawFx bg_fx; bg_fx.Transform = bg_xf;
                FxApplyFxToLiquidGlassCallbacks(dl, c0, bg_fx);
                const float iso_sc = 1.0f + 0.04f * hover_v + 0.08f * press_v;
                dl->TransformVertices(v_icon, dl->VtxBuffer.Size, ImDrawTransform::Translate(shift) * ImDrawTransform::Scale(ImVec2(iso_sc, iso_sc), center));
            }
        }
        EndFloatingOverlay();
    }
    return pressed;
}

static void FxGetFontCapInkY(ImFont* font, float font_size, float* out_y0, float* out_y1);

// Individual Floating Optical Liquid Glass Pill Button matching reference 5.jpg ('[ Copy ] [ Save ] [ Share ]'):
// Renders its own refracting Liquid Glass capsule + elevation shadow (works seamlessly inside BeginFloating()!).
bool ImGui::FloatingPillButton(const char* label, const ImVec2& size_arg, bool accent)
{
    ImGuiContext& g = *GImGui;
    const ImGuiStyle& style = g.Style;
    ImGuiWindow* window = GetCurrentWindow();
    if (window->SkipItems)
        return false;

    const ImGuiID id = window->GetID(label);
    const char* label_end = FindRenderedTextEnd(label);
    const ImVec2 label_size = CalcTextSize(label, label_end, false);
    const float u = FxGetUiScale();
    const float default_h = ImMax(g.FontSize + style.FramePadding.y * 2.0f + 4.0f * u, 36.0f * u);
    const float default_w = ImMax(label_size.x + 28.0f * u, 76.0f * u);
    ImVec2 size = CalcItemSize(size_arg, default_w, default_h);
    size.x = ImMax(size.x, label_size.x + 20.0f * u);
    size.y = ImMax(size.y, g.FontSize + style.FramePadding.y * 1.5f);
    const ImRect bb(window->DC.CursorPos, window->DC.CursorPos + size);
    ItemSize(size, style.FramePadding.y);
    // Pass NoLiquid | NoColorTransition: FloatingPillButton owns its exact shear-free elastic transform & optics!
    if (!ItemAdd(bb, id, NULL, ImGuiItemFlags_NoLiquid | ImGuiItemFlags_NoColorTransition))
        return false;

    bool hovered = false, held = false;
    const bool pressed = ButtonBehavior(bb, id, &hovered, &held);

    const ImVec2 tc = bb.GetCenter();
    ImVec2 drag_pos(0.0f, 0.0f);
    float press_v = 0.0f, hover_v = 0.0f;
    FxStepDropletLiquidState(id, tc, hovered, held, &hover_v, &press_v, &drag_pos);

    ImDrawList* dl = window->DrawList;
    const bool is_light = FxColorLuma(GetColorU32(ImGuiCol_WindowBg)) > 0.62f;
    const float pill_r = size.y * 0.5f;
    const int v0 = dl->VtxBuffer.Size;
    const int c0 = (dl->CmdBuffer.Size > 0 && dl->CmdBuffer.back().ElemCount == 0 && dl->CmdBuffer.back().UserCallback == NULL)
        ? (dl->CmdBuffer.Size - 1) : dl->CmdBuffer.Size;

    const bool has_xf = (fabsf(press_v) > 0.004f || hover_v > 0.004f || fabsf(drag_pos.x) > 0.05f || fabsf(drag_pos.y) > 0.05f);
    ImDrawTransform xf;
    if (has_xf)
    {
        const float max_shift = 7.0f;
        const ImVec2 shift(max_shift * tanhf((0.16f * drag_pos.x) / max_shift), max_shift * tanhf((0.16f * drag_pos.y) / max_shift));
        const float base_sc = 1.0f + 0.025f * hover_v + 0.065f * press_v;
        xf = FxMakeDirectionalDropletTransform(tc, shift, base_sc, drag_pos, 0.085f, 0.28f, 52.0f);
    }

    ImVec4 pill_tint;
    if (accent)
    {
        ImVec4 ac = style.Colors[ImGuiCol_CheckboxSelectedBg];
        ac.w = ImClamp(0.78f + 0.10f * hover_v + 0.08f * press_v, 0.0f, 0.94f);
        pill_tint = ac;
    }
    else
    {
        pill_tint = is_light
            ? ImVec4(1.0f, 1.0f, 1.0f, 0.44f + 0.08f * hover_v)
            : ImVec4(0.14f, 0.15f, 0.17f, 0.34f + 0.06f * hover_v);
    }

    // If inside an active BeginLiquidAdhesion() group, register this pill's live transformed silhouette into the
    // unified metaball surface (Channel 0) and draw only cursor light-scatter + text on Channel 1!
    const bool in_adhesion = (g.Fx.AdhesionStack.Size > 0 && g.Fx.AdhesionStack.back().Window == window);
    if (in_adhesion)
    {
        const ImVec2 x_min = has_xf ? xf.Apply(bb.Min) : bb.Min;
        const ImVec2 x_max = has_xf ? xf.Apply(bb.Max) : bb.Max;
        LiquidAdhesionAddShape(x_min, x_max, (x_max.y - x_min.y) * 0.5f, pill_tint);
    }
    else
    {
        // Soft floating elevation drop shadow
        if (style.GlassEnabled)
        {
            const float sh_a = (is_light ? 0.16f : 0.34f) * (1.0f + 0.18f * press_v) * style.Alpha;
            dl->AddShadowRect(bb.Min, bb.Max, IM_COL32(0, 0, 0, (int)(FxClamp01(sh_a) * 255.0f + 0.5f)), 11.0f + 4.0f * press_v, ImVec2(0.0f, 4.0f + 2.0f * press_v), pill_r, ImDrawFlags_RoundAll);
        }

        const bool has_gpu_glass = style.GlassEnabled && ((g.IO.BackendFlags & ImGuiBackendFlags_RendererHasLiquidGlass) != 0);
        if (has_gpu_glass)
        {
            ImGuiLiquidGlassParams lp;
            lp.RectMin = bb.Min;
            lp.RectMax = bb.Max;
            lp.CornerRadii = ImVec4(pill_r, pill_r, pill_r, pill_r);
            lp.CornerSmoothing = style.CornerSmoothing;
            lp.BlurRadius = accent ? 1.8f : 2.2f;
            lp.RefractionHeight = ImClamp(size.y * 0.28f, 5.5f, 9.0f);
            lp.RefractionAmount = 14.0f + 4.0f * press_v;
            lp.DepthEffect = 0.14f;
            lp.ChromaticAberration = accent ? 0.34f : 0.44f;
            lp.Saturation = accent ? 1.32f : 1.40f;
            lp.LuminanceMapIntensity = is_light ? 0.08f : 0.05f;
            lp.Brightness = accent ? 0.02f : (is_light ? 0.015f : 0.045f + 0.03f * press_v);
            lp.HighlightAngle = style.GlassHighlightAngle;
            lp.HighlightFalloff = 1.95f;
            lp.RimAlpha = (accent ? 0.62f : (is_light ? 0.66f : 0.70f)) + 0.10f * press_v;
            lp.InnerShadowAlpha = is_light ? 0.11f : 0.09f;
            lp.TintColor = pill_tint;
            lp.Opacity = style.Alpha;
            dl->AddLiquidGlass(lp);
            if (is_light && !accent)
                dl->AddRect(bb.Min, bb.Max, IM_COL32(15, 23, 42, (int)(26.0f * style.Alpha)), pill_r, 1.0f);
        }
        else
        {
            ImU32 fill = accent ? GetColorU32(ImGuiCol_CheckboxSelectedBg) : GetColorU32(ImGuiCol_PopupBg);
            dl->AddRectFilled(bb.Min, bb.Max, fill, pill_r, ImDrawFlags_RoundAll);
            FxDrawGlassHighlightAndSheen(dl, bb.Min, bb.Max, pill_r, 0.55f * style.Alpha, 0.08f * style.Alpha, style.GlassHighlightAngle, is_light && !accent, ImDrawFlags_RoundAll);
        }
    }

    if ((hover_v > 0.02f || press_v > 0.02f) && IsMousePosValid(&g.IO.MousePos))
        FxDrawCursorLightScatter(dl, bb, g.IO.MousePos, ImMax(hover_v * 0.72f, press_v * 1.0f) * style.Alpha, pill_r, is_light && !accent);

    const ImU32 text_col = accent ? IM_COL32(255, 255, 255, (int)(255.0f * style.Alpha)) : GetColorU32(ImGuiCol_Text);
    float cap_y0 = 0.0f, cap_y1 = g.FontSize;
    FxGetFontCapInkY(g.Font, g.FontSize, &cap_y0, &cap_y1);
    dl->AddText(ImVec2(floorf(tc.x - label_size.x * 0.5f + 0.5f), floorf(tc.y - 0.5f * (cap_y0 + cap_y1) + 0.5f)), text_col, label, label_end);

    if (has_xf)
    {
        dl->TransformVertices(v0, dl->VtxBuffer.Size, xf);
        if (!in_adhesion)
        {
            ImDrawFx bfx; bfx.Transform = xf;
            FxApplyFxToLiquidGlassCallbacks(dl, c0, bfx);
        }
    }
    return pressed;
}

// Twin / iOS 26 Segmented Pill Radio Control (reference 3.jpg):
// Keeps ImGui::RadioButton 100% intact while providing an elastic sliding capsule selector with
// click + live horizontal scrub drag, Optical Liquid Glass press lens, circular cursor scatter & ellipsis clipping!
// Exact convex-polygon Sutherland-Hodgman triangle partition:
// Splits all triangles emitted in [idx0..End) against convex CW polygon 'poly' (Y-down screen space) with ZERO overlap!
// - Inside pixels strictly keep 'inside_rgb' (modulated by original per-vertex alpha + exact interpolated UVs)
// - Outside pixels strictly keep 'outside_rgb' (modulated by original per-vertex alpha + exact interpolated UVs)
// Used by NavBar & SegmentedRadio so ONLY the exact portion covered by the sliding pill/lens changes color!
struct FxClipVtx { ImVec2 pos; ImVec2 uv; ImU32 a; };

static void FxSplitPolyByHalfPlane(const ImVector<FxClipVtx>& in_poly, const ImVec2& ea, const ImVec2& eb, ImVector<FxClipVtx>& out_in, ImVector<FxClipVtx>& out_out)
{
    out_in.resize(0);
    out_out.resize(0);
    const int n = in_poly.Size;
    if (n < 3)
        return;
    const float ex = eb.x - ea.x;
    const float ey = eb.y - ea.y;
    auto side = [&](const ImVec2& p) -> float { return ex * (p.y - ea.y) - ey * (p.x - ea.x); };

    FxClipVtx prev = in_poly[n - 1];
    float dp = side(prev.pos);
    for (int i = 0; i < n; i++)
    {
        const FxClipVtx curr = in_poly[i];
        const float dc = side(curr.pos);
        const bool prev_in = (dp >= 0.0f);
        const bool curr_in = (dc >= 0.0f);
        if (prev_in != curr_in)
        {
            const float denom = dp - dc;
            const float t = (fabsf(denom) > 1e-6f) ? ImClamp(dp / denom, 0.0f, 1.0f) : 0.5f;
            FxClipVtx mid;
            mid.pos = ImVec2(prev.pos.x + (curr.pos.x - prev.pos.x) * t, prev.pos.y + (curr.pos.y - prev.pos.y) * t);
            mid.uv  = ImVec2(prev.uv.x  + (curr.uv.x  - prev.uv.x)  * t, prev.uv.y  + (curr.uv.y  - prev.uv.y)  * t);
            mid.a   = (ImU32)ImClamp((int)((float)prev.a + ((float)curr.a - (float)prev.a) * t + 0.5f), 0, 255);
            out_in.push_back(mid);
            out_out.push_back(mid);
        }
        if (curr_in) out_in.push_back(curr);
        else         out_out.push_back(curr);
        prev = curr;
        dp = dc;
    }
}

static void FxPartitionTrianglesByConvexPoly(ImDrawList* dl, int v0, int idx0, const ImVec2* poly, int poly_n, ImU32 inside_rgb, ImU32 outside_rgb)
{
    if (dl == NULL || poly == NULL || poly_n < 3)
        return;
    const int old_vtx_sz = dl->VtxBuffer.Size;
    const int old_idx_sz = dl->IdxBuffer.Size;
    const int old_verts = old_vtx_sz - v0;
    const int old_elems = old_idx_sz - idx0;
    if (old_elems <= 0 || (old_elems % 3) != 0 || old_verts <= 0)
        return;
    if (dl->CmdBuffer.Size == 0 || dl->CmdBuffer.back().UserCallback != NULL || dl->CmdBuffer.back().ElemCount < (unsigned int)old_elems)
        return;

    const ImU32 in_mask  = inside_rgb  & ~IM_COL32_A_MASK;
    const ImU32 out_mask = outside_rgb & ~IM_COL32_A_MASK;
    const float in_a_mul  = (float)((inside_rgb  >> IM_COL32_A_SHIFT) & 0xFF) / 255.0f;
    const float out_a_mul = (float)((outside_rgb >> IM_COL32_A_SHIFT) & 0xFF) / 255.0f;

    // Fast bbox reject against convex polygon bounds
    float pmin_x = poly[0].x, pmax_x = poly[0].x, pmin_y = poly[0].y, pmax_y = poly[0].y;
    for (int i = 1; i < poly_n; i++)
    {
        if (poly[i].x < pmin_x) pmin_x = poly[i].x;
        if (poly[i].x > pmax_x) pmax_x = poly[i].x;
        if (poly[i].y < pmin_y) pmin_y = poly[i].y;
        if (poly[i].y > pmax_y) pmax_y = poly[i].y;
    }

    ImVector<FxClipVtx> out_verts;
    ImVector<ImU32> out_cols;
    out_verts.reserve(old_verts + 64);
    out_cols.reserve(old_verts + 64);

    auto push_fan = [&](const ImVector<FxClipVtx>& pg, ImU32 rgb_mask, float a_mul)
    {
        if (pg.Size < 3)
            return;
        for (int k = 1; k + 1 < pg.Size; k++)
        {
            const FxClipVtx tri[3] = { pg[0], pg[k], pg[k + 1] };
            for (int m = 0; m < 3; m++)
            {
                out_verts.push_back(tri[m]);
                const ImU32 aa = (ImU32)ImClamp((int)((float)tri[m].a * a_mul + 0.5f), 0, 255);
                out_cols.push_back(rgb_mask | (aa << IM_COL32_A_SHIFT));
            }
        }
    };

    const unsigned int base_vtx_offset = dl->CmdBuffer.back().VtxOffset;
    const unsigned int vtx_idx_bias = dl->_VtxCurrentIdx - (unsigned int)old_verts;
    ImVector<FxClipVtx> cur_in, next_in, out_piece;
    cur_in.reserve(16);
    next_in.reserve(16);
    out_piece.reserve(16);

    for (int ii = idx0; ii < old_idx_sz; ii += 3)
    {
        const unsigned int i0 = (unsigned int)dl->IdxBuffer[ii + 0] + base_vtx_offset;
        const unsigned int i1 = (unsigned int)dl->IdxBuffer[ii + 1] + base_vtx_offset;
        const unsigned int i2 = (unsigned int)dl->IdxBuffer[ii + 2] + base_vtx_offset;
        if ((int)i0 >= old_vtx_sz || (int)i1 >= old_vtx_sz || (int)i2 >= old_vtx_sz)
            continue;
        const ImDrawVert& dv0 = dl->VtxBuffer[(int)i0];
        const ImDrawVert& dv1 = dl->VtxBuffer[(int)i1];
        const ImDrawVert& dv2 = dl->VtxBuffer[(int)i2];

        cur_in.resize(3);
        cur_in[0] = { dv0.pos, dv0.uv, (dv0.col >> IM_COL32_A_SHIFT) & 0xFF };
        cur_in[1] = { dv1.pos, dv1.uv, (dv1.col >> IM_COL32_A_SHIFT) & 0xFF };
        cur_in[2] = { dv2.pos, dv2.uv, (dv2.col >> IM_COL32_A_SHIFT) & 0xFF };

        // Quick bbox disjoint fast-out
        const float tmin_x = ImMin(dv0.pos.x, ImMin(dv1.pos.x, dv2.pos.x));
        const float tmax_x = ImMax(dv0.pos.x, ImMax(dv1.pos.x, dv2.pos.x));
        const float tmin_y = ImMin(dv0.pos.y, ImMin(dv1.pos.y, dv2.pos.y));
        const float tmax_y = ImMax(dv0.pos.y, ImMax(dv1.pos.y, dv2.pos.y));
        if (tmax_x <= pmin_x || tmin_x >= pmax_x || tmax_y <= pmin_y || tmin_y >= pmax_y)
        {
            push_fan(cur_in, out_mask, out_a_mul);
            continue;
        }

        for (int e = 0; e < poly_n && cur_in.Size >= 3; e++)
        {
            FxSplitPolyByHalfPlane(cur_in, poly[e], poly[(e + 1) % poly_n], next_in, out_piece);
            if (out_piece.Size >= 3)
                push_fan(out_piece, out_mask, out_a_mul);
            cur_in.swap(next_in);
        }
        if (cur_in.Size >= 3)
            push_fan(cur_in, in_mask, in_a_mul);
    }

    // Rewind the temporary unsplit submission and emit exact non-overlapping partitioned triangles!
    dl->VtxBuffer.resize(v0);
    dl->IdxBuffer.resize(idx0);
    dl->_VtxWritePtr = dl->VtxBuffer.Data + v0;
    dl->_IdxWritePtr = dl->IdxBuffer.Data + idx0;
    dl->_VtxCurrentIdx = vtx_idx_bias;
    dl->CmdBuffer.back().ElemCount -= (unsigned int)old_elems;

    const int n_emit = out_verts.Size;
    if (n_emit >= 3)
    {
        dl->PrimReserve(n_emit, n_emit);
        const unsigned int vbase = dl->_VtxCurrentIdx;
        for (int k = 0; k < n_emit; k++)
        {
            dl->PrimWriteVtx(out_verts[k].pos, out_verts[k].uv, out_cols[k]);
            dl->PrimWriteIdx((ImDrawIdx)(vbase + (unsigned int)k));
        }
    }
}

// Optical glyph ink measurement helpers for pixel-exact centering across all fonts
// (eliminates bottom-descender bias on digits/caps in badges, pills, segmented controls, and NavBar labels!)
static bool FxMeasureTextInkBox(ImFont* font, float font_size, const char* text, const char* text_end, ImVec2* out_min, ImVec2* out_max)
{
    if (font == NULL || text == NULL)
        return false;
    ImFontBaked* baked = font->GetFontBaked(font_size);
    if (baked == NULL)
        return false;
    const float scale = (baked->Size > 0.0f) ? (font_size / baked->Size) : 1.0f;
    float x = 0.0f;
    float mnx = FLT_MAX, mny = FLT_MAX, mxx = -FLT_MAX, mxy = -FLT_MAX;
    const char* s = text;
    while ((text_end == NULL) ? (*s != '\0') : (s < text_end))
    {
        unsigned int c = (unsigned int)*s;
        if (c < 0x80)
            s += 1;
        else
            s += ImTextCharFromUtf8(&c, s, text_end);
        if (c == 0)
            break;
        if (const ImFontGlyph* g = baked->FindGlyph((ImWchar)c))
        {
            if (g->Visible)
            {
                const float gx0 = x + g->X0 * scale;
                const float gx1 = x + g->X1 * scale;
                const float gy0 = g->Y0 * scale;
                const float gy1 = g->Y1 * scale;
                if (gx0 < mnx) mnx = gx0;
                if (gx1 > mxx) mxx = gx1;
                if (gy0 < mny) mny = gy0;
                if (gy1 > mxy) mxy = gy1;
            }
            x += g->AdvanceX * scale;
        }
    }
    if (mxx <= mnx || mxy <= mny)
        return false;
    if (out_min) *out_min = ImVec2(mnx, mny);
    if (out_max) *out_max = ImVec2(mxx, mxy);
    return true;
}

static void FxGetFontCapInkY(ImFont* font, float font_size, float* out_y0, float* out_y1)
{
    ImVec2 mn, mx;
    if (FxMeasureTextInkBox(font, font_size, "H0", NULL, &mn, &mx))
    {
        *out_y0 = mn.y;
        *out_y1 = mx.y;
    }
    else
    {
        *out_y0 = font_size * 0.14f;
        *out_y1 = font_size * 0.86f;
    }
}

//-----------------------------------------------------------------------------
// [SECTION] Font-Size-Aware Text Measurement API (CalcTextSizeEx / CalcTextWidth / MeasureTextMetrics)
//-----------------------------------------------------------------------------

ImGuiTextMetrics ImGui::MeasureTextMetrics(const char* text, float font_size, ImFont* font, const char* text_end, bool hide_text_after_double_hash, float wrap_width, bool include_text_fx)
{
    ImGuiTextMetrics out;
    ImGuiContext& g = *GImGui;

    ImFont* f = font ? font : g.Font;
    float eff_size = (font_size > 0.0f) ? font_size : g.FontSize;
    if (eff_size <= 0.0f)
        eff_size = 13.0f;
    out.FontSize = eff_size;
    if (f == NULL)
        return out;

    ImFontBaked* baked = f->GetFontBaked(eff_size);
    const float scale = (baked && baked->Size > 0.0f) ? (eff_size / baked->Size) : 1.0f;
    out.Ascent  = baked ? (baked->Ascent * scale)  : (eff_size * 0.80f);
    out.Descent = baked ? (baked->Descent * scale) : (-eff_size * 0.20f);

    if (text == NULL)
    {
        out.Size = ImVec2(0.0f, eff_size);
        return out;
    }

    const char* disp_end = hide_text_after_double_hash ? FindRenderedTextEnd(text, text_end) : text_end;
    if (disp_end == NULL)
        disp_end = text + ImStrlen(text);
    if (text == disp_end)
    {
        out.Size = ImVec2(0.0f, eff_size);
        return out;
    }

    ImVec2 layout_size = f->CalcTextSizeA(eff_size, FLT_MAX, wrap_width, text, disp_end, NULL);

    // Measure exact multi-line count + tight visual glyph ink box at the exact baked font_size
    const bool word_wrap = (wrap_width > 0.0f);
    float cur_x = 0.0f;
    float cur_y = 0.0f;
    int line_count = 1;
    float mnx = FLT_MAX, mny = FLT_MAX, mxx = -FLT_MAX, mxy = -FLT_MAX;

    const char* s = text;
    const char* wrap_eol = NULL;
    while (s < disp_end)
    {
        if (word_wrap)
        {
            if (wrap_eol == NULL)
            {
                const char* nl = (const char*)ImMemchr(s, '\n', (size_t)(disp_end - s));
                const char* seg_end = nl ? nl : disp_end;
                wrap_eol = f->CalcWordWrapPosition(eff_size, s, seg_end, wrap_width - cur_x);
            }
            if (s >= wrap_eol)
            {
                cur_x = 0.0f;
                cur_y += eff_size;
                line_count++;
                while (s < disp_end && (*s == ' ' || *s == '\t'))
                    s++;
                if (s < disp_end && *s == '\r') s++;
                if (s < disp_end && *s == '\n') s++;
                wrap_eol = NULL;
                continue;
            }
        }

        unsigned int c = (unsigned int)*s;
        if (c < 0x80)
            s += 1;
        else
            s += ImTextCharFromUtf8(&c, s, disp_end);
        if (c == 0)
            break;
        if (c == '\r')
            continue;
        if (c == '\n')
        {
            cur_x = 0.0f;
            cur_y += eff_size;
            if (s < disp_end)
                line_count++;
            wrap_eol = NULL;
            continue;
        }

        if (baked != NULL)
        {
            if (const ImFontGlyph* glyph = baked->FindGlyph((ImWchar)c))
            {
                if (glyph->Visible)
                {
                    const float gx0 = cur_x + glyph->X0 * scale;
                    const float gx1 = cur_x + glyph->X1 * scale;
                    const float gy0 = cur_y + glyph->Y0 * scale;
                    const float gy1 = cur_y + glyph->Y1 * scale;
                    if (gx0 < mnx) mnx = gx0;
                    if (gx1 > mxx) mxx = gx1;
                    if (gy0 < mny) mny = gy0;
                    if (gy1 > mxy) mxy = gy1;
                }
                cur_x += glyph->AdvanceX * scale;
            }
        }
    }

    if (mxx > mnx && mxy > mny)
    {
        out.InkMin = ImVec2(mnx, mny);
        out.InkMax = ImVec2(mxx, mxy);
    }
    else
    {
        out.InkMin = ImVec2(0.0f, 0.0f);
        out.InkMax = ImVec2(layout_size.x, layout_size.y);
    }

    if (include_text_fx && layout_size.x > 0.0f)
    {
        if (const ImDrawTextFx* fx = g.DrawListSharedData.ActiveTextFx)
        {
            ImVec2 pad_min, pad_max;
            FxCalcTextFxPadding(fx, eff_size, &pad_min, &pad_max);
            layout_size.x += pad_min.x + pad_max.x;
            layout_size.y += pad_min.y + pad_max.y;
            out.InkMin -= pad_min;
            out.InkMax += pad_max;
        }
    }

    layout_size.x = ImCeilFast(layout_size.x);
    out.Size = layout_size;
    out.InkSize = out.InkMax - out.InkMin;
    out.LineCount = line_count;
    return out;
}

ImVec2 ImGui::CalcTextSizeEx(const char* text, float font_size, ImFont* font, const char* text_end, bool hide_text_after_double_hash, float wrap_width, bool include_text_fx)
{
    ImGuiContext& g = *GImGui;
    ImFont* f = font ? font : g.Font;
    float eff_size = (font_size > 0.0f) ? font_size : g.FontSize;
    if (eff_size <= 0.0f)
        eff_size = 13.0f;
    if (f == NULL || text == NULL)
        return ImVec2(0.0f, eff_size);

    const char* disp_end = hide_text_after_double_hash ? FindRenderedTextEnd(text, text_end) : text_end;
    if (text == disp_end)
        return ImVec2(0.0f, eff_size);

    ImVec2 sz = f->CalcTextSizeA(eff_size, FLT_MAX, wrap_width, text, disp_end, NULL);
    if (include_text_fx && sz.x > 0.0f)
    {
        if (const ImDrawTextFx* fx = g.DrawListSharedData.ActiveTextFx)
        {
            ImVec2 pad_min, pad_max;
            FxCalcTextFxPadding(fx, eff_size, &pad_min, &pad_max);
            sz.x += pad_min.x + pad_max.x;
            sz.y += pad_min.y + pad_max.y;
        }
    }
    sz.x = ImCeilFast(sz.x);
    return sz;
}

float ImGui::CalcTextWidth(const char* text, float font_size, ImFont* font, const char* text_end, bool hide_text_after_double_hash, bool include_text_fx)
{
    return CalcTextSizeEx(text, font_size, font, text_end, hide_text_after_double_hash, -1.0f, include_text_fx).x;
}

bool ImGui::SegmentedRadio(const char* label, int* v, const char* const items[], int items_count, const ImVec2& size_arg)
{
    ImGuiContext& g = *GImGui;
    const ImGuiStyle& style = g.Style;
    ImGuiWindow* window = GetCurrentWindow();
    if (window->SkipItems || v == NULL || items == NULL || items_count <= 0)
        return false;

    const ImGuiID id = window->GetID(label);
    const char* label_end = FindRenderedTextEnd(label);
    const ImVec2 label_size = CalcTextSize(label, label_end, false);
    const float u = FxGetUiScale();
    const float default_w = (label_size.x > 0.0f) ? CalcItemWidth() : ImMax(GetContentRegionAvail().x, 120.0f * u);
    const float default_h = ImMax(g.FontSize + style.FramePadding.y * 2.0f + 6.0f * u, 38.0f * u);
    ImVec2 track_sz = CalcItemSize(size_arg, default_w, default_h);
    track_sz.x = floorf(track_sz.x + 0.5f);
    track_sz.y = floorf(track_sz.y * 0.5f + 0.5f) * 2.0f; // Exact even height for 0px concentric pill radius
    const ImVec2 track_pos(floorf(window->DC.CursorPos.x + 0.5f), floorf(window->DC.CursorPos.y + 0.5f));
    const ImRect track_bb(track_pos, track_pos + track_sz);
    const ImRect total_bb(track_bb.Min, ImVec2(track_bb.Max.x + (label_size.x > 0.0f ? style.ItemInnerSpacing.x + label_size.x : 0.0f), track_bb.Max.y));
    ItemSize(total_bb, style.FramePadding.y);
    if (!ItemAdd(total_bb, id, &track_bb, ImGuiItemFlags_NoLiquid | ImGuiItemFlags_NoColorTransition))
        return false;

    const float pad = floorf(ImClamp(track_sz.y * 0.10f, 3.0f * u, 5.5f * u) + 0.5f);
    const ImRect inner(track_bb.Min + ImVec2(pad, pad), track_bb.Max - ImVec2(pad, pad));
    const float seg_w = ImMax(inner.GetWidth() / (float)items_count, 1.0f);
    int cur_val = ImClamp(*v, 0, items_count - 1);

    bool hovered = false, held = false;
    ButtonBehavior(track_bb, id, &hovered, &held, ImGuiButtonFlags_PressedOnClick);
    if (held)
        g.Fx.TouchScrollBlockedActiveId = id;

    bool created = false;
    ImGuiFxSegmentedState* st = FxGetOrCreateState(g.Fx.SegmentedStates, g.Fx.SegmentedMap, id, &created);
    st->LastFrameTouched = g.FrameCount;
    if (created)
    {
        st->ID = id;
        st->PosVal = (float)cur_val;
        st->PosVel = 0.0f;
        st->PosYVal = 0.0f;
        st->PosYVel = 0.0f;
        st->Settled = true;
    }

    bool value_changed = false;
    const bool dragging_now = held && g.IO.MouseDown[0] && IsMousePosValid(&g.IO.MousePos);
    float target_pos = (float)cur_val;
    float target_overdrag = 0.0f;
    float target_cross_y = 0.0f;
    st->HoveredIdx = -1;
    if (hovered && IsMousePosValid(&g.IO.MousePos))
        st->HoveredIdx = ImClamp((int)floorf((g.IO.MousePos.x - inner.Min.x) / seg_w), 0, items_count - 1);

    if (dragging_now)
    {
        st->Dragging = true;
        const float raw_f = (g.IO.MousePos.x - inner.Min.x) / seg_w - 0.5f;
        const int new_idx = ImClamp((int)floorf(raw_f + 0.5f), 0, items_count - 1);
        if (new_idx != cur_val)
        {
            *v = new_idx;
            cur_val = new_idx;
            value_changed = true;
            MarkItemEdited(id);
        }
        target_pos = ImClamp(raw_f, 0.0f, (float)(items_count - 1));
        if (raw_f < 0.0f)
            target_overdrag = -11.5f * tanhf((-raw_f * seg_w) / 34.0f);
        else if (raw_f > (float)(items_count - 1))
            target_overdrag = +11.5f * tanhf(((raw_f - (float)(items_count - 1)) * seg_w) / 34.0f);
        const float dy = g.IO.MousePos.y - inner.GetCenter().y;
        target_cross_y = 3.5f * tanhf(dy / 22.0f);
    }
    else
    {
        st->Dragging = false;
        target_pos = (float)cur_val;
    }

    if (st->LastFrameUpdated != g.FrameCount)
    {
        st->LastFrameUpdated = g.FrameCount;
        const float dt = ImClamp(g.IO.DeltaTime, 1e-4f, 0.1f);
        const ImGuiSpring pos_sp = dragging_now ? ImGuiSpring(560.0f, 0.74f) : ImGuiSpring(340.0f, 0.62f);
        const ImGuiSpring od_sp  = dragging_now ? ImGuiSpring(400.0f, 0.78f) : ImGuiSpring(240.0f, 0.44f);
        const bool s1 = FxStepSpring1D(st->PosVal, st->PosVel, target_pos, pos_sp, dt, 1e-3f, 5e-3f);
        const bool s2 = FxStepSpring1D(st->PressVal, st->PressVel, dragging_now ? 1.0f : 0.0f, ImGuiSpring(380.0f, 0.60f), dt, 1e-3f, 5e-3f);
        const bool s3 = FxStepSpring1D(st->OverdragVal, st->OverdragVel, target_overdrag, od_sp, dt, 0.04f, 0.3f);
        const bool s4 = FxStepSpring1D(st->HoverVal, st->HoverVel, (hovered || dragging_now) ? 1.0f : 0.0f, ImGuiSpring::Crisp(0.22f), dt, 1e-3f, 5e-3f);
        const bool s5 = FxStepSpring1D(st->PosYVal, st->PosYVel, target_cross_y, od_sp, dt, 0.04f, 0.3f);
        st->Settled = (s1 && s2 && s3 && s4 && s5);
    }

    ImDrawList* dl = window->DrawList;
    const bool is_light = FxColorLuma(GetColorU32(ImGuiCol_WindowBg)) > 0.62f;
    const float press01 = FxClamp01(st->PressVal);
    const float hover01 = FxClamp01(st->HoverVal);
    const float track_r = track_sz.y * 0.5f;

    // Expand clip slightly while pressing so the inflated liquid droplet capsule pops cleanly above/below the track!
    bool pushed_seg_clip = false;
    if (press01 > 0.01f && (window->Flags & ImGuiWindowFlags_FloatingPassthroughGaps) == 0)
    {
        ImRect exp_clip = dl->_ClipRectStack.back();
        exp_clip.Min.x = ImMin(exp_clip.Min.x, track_bb.Min.x - 14.0f);
        exp_clip.Max.x = ImMax(exp_clip.Max.x, track_bb.Max.x + 14.0f);
        exp_clip.Min.y = ImMin(exp_clip.Min.y, track_bb.Min.y - 12.0f);
        exp_clip.Max.y = ImMax(exp_clip.Max.y, track_bb.Max.y + 12.0f);
        dl->PushClipRect(exp_clip.Min, exp_clip.Max, false);
        pushed_seg_clip = true;
    }

    // 1. Outer full-pill G2 continuous track (with clear recessed depth separating pressed glass droplet!)
    const ImRect vis_track(track_bb.Min + ImVec2(st->OverdragVal * 0.36f, st->PosYVal * 0.25f),
                           track_bb.Max + ImVec2(st->OverdragVal * 0.36f, st->PosYVal * 0.25f));
    const ImU32 track_col = is_light
        ? IM_COL32(15, 23, 42, (int)(30.0f * style.Alpha))
        : IM_COL32(0, 0, 0, (int)(92.0f * style.Alpha));
    dl->AddRectFilled(vis_track.Min, vis_track.Max, track_col, track_r, ImDrawFlags_RoundAll);
    dl->AddRect(vis_track.Min, vis_track.Max, is_light ? IM_COL32(15, 23, 42, (int)(22.0f * style.Alpha)) : IM_COL32(255, 255, 255, (int)(22.0f * style.Alpha)), track_r, ImDrawFlags_RoundAll, 1.0f);
    if (hover01 > 0.02f && IsMousePosValid(&g.IO.MousePos))
        FxDrawCursorLightScatter(dl, vis_track, g.IO.MousePos, ImMax(hover01 * 0.55f, press01 * 0.78f) * style.Alpha, track_r, is_light);

    // Buoyant sliding capsule: rests sleekly inside track; on press pops taller (+10px!) & wider (+12%) as a liquid droplet lens!
    const float vel_elong = ImClamp(fabsf(st->PosVel) * 0.042f, 0.0f, 0.18f);
    const float pill_w = seg_w * ImLerp(1.0f, 1.12f, press01) * (1.0f + vel_elong);
    const float pill_h = ImLerp(inner.GetHeight(), track_sz.y + 10.0f, press01) * (1.0f - vel_elong * 0.22f);
    const float pill_cx = (inner.Min.x + st->OverdragVal * 0.36f) + (st->PosVal + 0.5f) * seg_w + st->OverdragVal * 0.68f;
    const float pill_cy = inner.GetCenter().y + st->PosYVal;
    const ImRect pill_bb(pill_cx - pill_w * 0.5f, pill_cy - pill_h * 0.5f, pill_cx + pill_w * 0.5f, pill_cy + pill_h * 0.5f);
    const float pill_r = pill_h * 0.5f;

    ImVector<ImVec2> pill_pts;
    FxBuildContinuousRectPoints(pill_bb.Min, pill_bb.Max, pill_r, style.CornerSmoothing, ImDrawFlags_RoundAll, pill_pts);

    const bool active_gpu_glass = style.GlassEnabled && (press01 > 0.015f) && ((g.IO.BackendFlags & ImGuiBackendFlags_RendererHasLiquidGlass) != 0);

    // Draw all segment labels once and partition EXACTLY along the G2 capsule edge (ZERO distance fade!)
    auto draw_segment_labels_clipped = [&](bool resting_white_pill)
    {
        const int v0 = dl->VtxBuffer.Size;
        const int idx0 = dl->IdxBuffer.Size;
        const ImU32 white_alpha = IM_COL32(255, 255, 255, (int)(255.0f * style.Alpha));
        float cap_y0 = 0.0f, cap_y1 = g.FontSize;
        FxGetFontCapInkY(g.Font, g.FontSize, &cap_y0, &cap_y1);
        const float cap_mid_y = 0.5f * (cap_y0 + cap_y1);
        for (int i = 0; i < items_count; i++)
        {
            const char* item_text = items[i] ? items[i] : "";
            const char* item_end = FindRenderedTextEnd(item_text);
            const ImRect seg_r(inner.Min.x + st->OverdragVal * 0.36f + i * seg_w, inner.Min.y,
                               inner.Min.x + st->OverdragVal * 0.36f + (i + 1) * seg_w, inner.Max.y);
            const ImVec2 tsz = CalcTextSize(item_text, item_end, false);
            const float avail_w = ImMax(seg_w - 14.0f, 8.0f);
            const float tx = seg_r.Min.x + ImMax(7.0f, (seg_w - ImMin(tsz.x, avail_w)) * 0.5f);
            const float ty = floorf(seg_r.GetCenter().y - cap_mid_y + 0.5f);
            PushStyleColor(ImGuiCol_Text, white_alpha);
            if (tsz.x > avail_w)
                RenderTextEllipsis(dl, ImVec2(floorf(tx + 0.5f), ty), ImVec2(seg_r.Max.x - 6.0f, seg_r.Max.y), seg_r.Max.x - 6.0f, item_text, item_end, &tsz);
            else
                dl->AddText(ImVec2(floorf(tx + 0.5f), ty), white_alpha, item_text, item_end);
            PopStyleColor();
        }
        const ImU32 idle_col = is_light
            ? IM_COL32(24, 30, 42, (int)(178.0f * style.Alpha))
            : IM_COL32(238, 242, 248, (int)(188.0f * style.Alpha));
        const ImU32 active_col = resting_white_pill
            ? IM_COL32(16, 20, 28, (int)(255.0f * style.Alpha))
            : (is_light ? IM_COL32(20, 86, 238, (int)(255.0f * style.Alpha)) : IM_COL32(255, 255, 255, (int)(255.0f * style.Alpha)));
        FxPartitionTrianglesByConvexPoly(dl, v0, idx0, pill_pts.Data, pill_pts.Size, active_col, idle_col);
    };

    // 2. Active sliding capsule:
    //    - At rest: pure non-liquid opaque Snow-White (#FFFFFF) elevated pill with dark ink inside pill_bb
    //    - Pressed / Scrubbed: crystal-clear jewel-like iOS 26 Optical Liquid Glass lens (zero smoky grey veil, zero harsh box outline!)
    if (active_gpu_glass)
    {
        draw_segment_labels_clipped(false);
        const float sh_a = (is_light ? 0.12f : 0.24f) * style.Alpha;
        dl->AddShadowRect(pill_bb.Min, pill_bb.Max, IM_COL32(0, 0, 0, (int)(sh_a * 255.0f + 0.5f)), 10.0f, ImVec2(0.0f, 3.0f), pill_r, ImDrawFlags_RoundAll);
        ImGuiLiquidGlassParams lp;
        lp.RectMin = pill_bb.Min;
        lp.RectMax = pill_bb.Max;
        lp.CornerRadii = ImVec4(pill_r, pill_r, pill_r, pill_r);
        lp.CornerSmoothing = style.CornerSmoothing;
        lp.BlurRadius = 0.20f;
        lp.RefractionHeight = ImClamp(pill_h * 0.30f, 8.5f, 13.0f);
        lp.RefractionAmount = 16.5f * press01;
        lp.DepthEffect = 0.22f * press01;
        lp.ChromaticAberration = 0.36f * press01;
        lp.Saturation = 1.44f;
        lp.LuminanceMapIntensity = is_light ? 0.04f : 0.03f;
        lp.Brightness = (is_light ? 0.02f : 0.045f) * press01;
        lp.HighlightAngle = style.GlassHighlightAngle;
        lp.HighlightFalloff = 1.95f;
        lp.RimAlpha = (is_light ? 0.86f : 0.90f) * press01;
        lp.InnerShadowAlpha = (is_light ? 0.08f : 0.07f) * press01;
        lp.TintColor = is_light
            ? ImVec4(1.00f, 1.00f, 1.00f, ImLerp(0.96f, 0.10f, press01))
            : ImVec4(1.00f, 1.00f, 1.00f, ImLerp(0.96f, 0.05f, press01));
        lp.Opacity = style.Alpha;
        dl->AddLiquidGlass(lp);
        if (IsMousePosValid(&g.IO.MousePos))
            FxDrawCursorLightScatter(dl, pill_bb, g.IO.MousePos, 0.38f * press01 * style.Alpha, pill_r, is_light);
    }
    else
    {
        if (style.GlassEnabled)
        {
            const float sh_a = (is_light ? 0.12f : 0.24f) * style.Alpha;
            dl->AddShadowRect(pill_bb.Min, pill_bb.Max, IM_COL32(0, 0, 0, (int)(sh_a * 255.0f + 0.5f)), 5.5f + 2.5f * press01, ImVec2(0.0f, 1.5f), pill_r, ImDrawFlags_RoundAll);
        }
        const ImU32 pill_col = IM_COL32(255, 255, 255, (int)(248.0f * style.Alpha));
        dl->AddRectFilled(pill_bb.Min, pill_bb.Max, pill_col, pill_r, ImDrawFlags_RoundAll);
        if (is_light)
            dl->AddRect(pill_bb.Min, pill_bb.Max, IM_COL32(15, 23, 42, (int)(22.0f * style.Alpha)), pill_r, ImDrawFlags_RoundAll, 1.0f);
        draw_segment_labels_clipped(true);
    }

    if (pushed_seg_clip)
        dl->PopClipRect();

    if (label_size.x > 0.0f)
        RenderText(ImVec2(track_bb.Max.x + style.ItemInnerSpacing.x, track_bb.GetCenter().y - label_size.y * 0.5f), label, label_end);

    FxItemFlush(window);
    return value_changed;
}

bool ImGui::SegmentedRadio(const char* label, int* v, const char* items_separated_by_zeros, const ImVec2& size_arg)
{
    if (items_separated_by_zeros == NULL)
        return false;
    ImVector<const char*> ptrs;
    const char* p = items_separated_by_zeros;
    while (*p != '\0')
    {
        ptrs.push_back(p);
        p += strlen(p) + 1;
    }
    return SegmentedRadio(label, v, ptrs.Data, ptrs.Size, size_arg);
}

bool ImGui::ToggleSwitch(const char* label, bool* v, ImGuiToggleFlags flags, const ImVec2& size_arg, ImU32 active_col)
{
    ImGuiContext& g = *GImGui;
    const ImGuiStyle& style = g.Style;
    ImGuiWindow* window = GetCurrentWindow();
    if (window->SkipItems || v == NULL)
        return false;

    const ImGuiID id = window->GetID(label);
    const char* label_end = FindRenderedTextEnd(label);
    const ImVec2 label_size = CalcTextSize(label, label_end, false);
    const bool has_label = (label_size.x > 0.0f);
    const float u = FxGetUiScale();

    // iOS 26 / Twin capsule-in-capsule proportions (exact even height -> exact concentric G2 pill curvature)
    const float default_h = floorf(ImClamp(g.FontSize + style.FramePadding.y * 1.4f, 26.0f * u, 30.0f * u) * 0.5f + 0.5f) * 2.0f;
    const float default_w = floorf(default_h * 1.96f + 0.5f);
    ImVec2 track_sz = CalcItemSize(size_arg, default_w, default_h);
    track_sz.y = floorf(ImMax(track_sz.y, 16.0f * u) * 0.5f + 0.5f) * 2.0f;
    track_sz.x = floorf(ImMax(track_sz.x, track_sz.y * 1.48f) + 0.5f);

    const bool align_right = (flags & ImGuiToggleFlags_AlignRight) != 0;
    const bool label_left  = align_right || ((flags & ImGuiToggleFlags_LabelLeft) != 0 && (flags & ImGuiToggleFlags_LabelRight) == 0);
    const float row_h = ImMax(track_sz.y, label_size.y);
    const ImVec2 cursor(floorf(window->DC.CursorPos.x + 0.5f), floorf(window->DC.CursorPos.y + 0.5f));

    float cap_y0 = 0.0f, cap_y1 = g.FontSize;
    FxGetFontCapInkY(g.Font, g.FontSize, &cap_y0, &cap_y1);
    const float cap_mid_y = 0.5f * (cap_y0 + cap_y1);
    const float row_cy = cursor.y + row_h * 0.5f;
    const float label_y = floorf(row_cy - cap_mid_y + 0.5f);
    const float track_y = floorf(row_cy - track_sz.y * 0.5f + 0.5f);

    ImRect track_bb;
    ImRect total_bb;
    ImVec2 label_pos;
    float label_clip_max_x = FLT_MAX;
    if (align_right)
    {
        const float min_row_w = track_sz.x + (has_label ? label_size.x + style.ItemInnerSpacing.x : 0.0f);
        const float row_w = ImMax(GetContentRegionAvail().x, track_sz.x);
        const float use_w = (row_w >= track_sz.x) ? row_w : min_row_w;
        const float tx = floorf(cursor.x + use_w - track_sz.x + 0.5f);
        track_bb = ImRect(ImVec2(tx, track_y), ImVec2(tx + track_sz.x, track_y + track_sz.y));
        total_bb = ImRect(cursor, ImVec2(track_bb.Max.x, cursor.y + row_h));
        label_pos = ImVec2(cursor.x, label_y);
        label_clip_max_x = track_bb.Min.x - style.ItemInnerSpacing.x;
    }
    else if (label_left && has_label)
    {
        label_pos = ImVec2(cursor.x, label_y);
        const float tx = floorf(cursor.x + label_size.x + style.ItemInnerSpacing.x + 0.5f);
        track_bb = ImRect(ImVec2(tx, track_y), ImVec2(tx + track_sz.x, track_y + track_sz.y));
        total_bb = ImRect(cursor, ImVec2(track_bb.Max.x, cursor.y + row_h));
    }
    else
    {
        track_bb = ImRect(ImVec2(cursor.x, track_y), ImVec2(cursor.x + track_sz.x, track_y + track_sz.y));
        label_pos = ImVec2(track_bb.Max.x + style.ItemInnerSpacing.x, label_y);
        total_bb = ImRect(cursor, ImVec2(track_bb.Max.x + (has_label ? style.ItemInnerSpacing.x + label_size.x : 0.0f), cursor.y + row_h));
    }

    ItemSize(total_bb, ImMax((row_h - g.FontSize) * 0.5f, 0.0f));
    if (!ItemAdd(total_bb, id, &total_bb, ImGuiItemFlags_NoLiquid | ImGuiItemFlags_NoColorTransition))
        return false;

    const float pad = floorf(ImClamp(track_sz.y * 0.11f, 2.5f * u, 3.5f * u) + 0.5f);
    const float base_th = ImMax(track_sz.y - pad * 2.0f, 8.0f);
    const float base_tw = ImClamp(track_sz.x * 0.56f, base_th * 1.24f, ImMax(base_th, track_sz.x - pad * 2.0f - 10.0f * u));
    const float travel = ImMax((track_sz.x - pad * 2.0f) - base_tw, 1.0f);

    bool hovered = false, held = false;
    const bool pressed = ButtonBehavior(total_bb, id, &hovered, &held, ImGuiButtonFlags_PressedOnClickRelease);
    if (held)
        g.Fx.TouchScrollBlockedActiveId = id;

    bool created = false;
    ImGuiFxToggleState* st = FxGetOrCreateState(g.Fx.ToggleStates, g.Fx.ToggleMap, id, &created);
    st->LastFrameTouched = g.FrameCount;
    if (created)
    {
        st->ID = id;
        const float init_v = (*v) ? 1.0f : 0.0f;
        st->PosVal = init_v;
        st->ColorVal = init_v;
        st->DragTargetPos = init_v;
        st->StartVal = init_v;
        st->Settled = true;
    }

    bool value_changed = false;
    const bool drag_allowed = (flags & ImGuiToggleFlags_NoDrag) == 0;
    const bool mouse_valid = IsMousePosValid(&g.IO.MousePos);
    const bool dragging_now = held && g.IO.MouseDown[0] && mouse_valid;

    if (dragging_now && !st->WasHeld)
    {
        st->PressStartPos = g.IO.MousePos;
        st->StartVal = FxClamp01(st->PosVal);
        st->DragTargetPos = st->StartVal;
        st->DragMoved = false;
    }

    float target_pos = (*v) ? 1.0f : 0.0f;
    float target_color = target_pos;
    float target_overdrag = 0.0f;
    const float max_rb = 4.2f * u; // Restrained, subtle Apple-like horizontal end-resistance (never exaggerated!)

    if (dragging_now)
    {
        const float dx = g.IO.MousePos.x - st->PressStartPos.x;
        if (drag_allowed && (st->DragMoved || fabsf(dx) > 4.0f * u))
        {
            st->DragMoved = true;
            const float raw_p = st->StartVal + dx / travel;
            st->DragTargetPos = FxClamp01(raw_p);
            target_pos = st->DragTargetPos;
            // Smooth continuous color gradient following live horizontal drag position [0..1]
            target_color = st->DragTargetPos;
            if (raw_p < 0.0f)
                target_overdrag = -max_rb * tanhf((-raw_p * travel) / (max_rb * 3.8f));
            else if (raw_p > 1.0f)
                target_overdrag = +max_rb * tanhf(((raw_p - 1.0f) * travel) / (max_rb * 3.8f));
        }
        else
        {
            target_pos = (*v) ? 1.0f : 0.0f;
            target_color = target_pos;
        }
    }
    else
    {
        if (st->WasHeld && st->DragMoved)
        {
            const bool new_v = (st->DragTargetPos >= 0.5f);
            if (new_v != *v)
            {
                *v = new_v;
                value_changed = true;
                MarkItemEdited(id);
            }
            st->DragMoved = false;
        }
        else if (pressed)
        {
            *v = !(*v);
            value_changed = true;
            MarkItemEdited(id);
        }
        target_pos = (*v) ? 1.0f : 0.0f;
        target_color = target_pos;
    }
    st->WasHeld = dragging_now;

    if (st->LastFrameUpdated != g.FrameCount)
    {
        st->LastFrameUpdated = g.FrameCount;
        const float dt = ImClamp(g.IO.DeltaTime, 1e-4f, 0.1f);
        const ImGuiSpring pos_sp   = (dragging_now && st->DragMoved) ? ImGuiSpring(620.0f, 0.80f) : ImGuiSpring(460.0f, 0.66f);
        const ImGuiSpring col_sp   = (dragging_now && st->DragMoved) ? ImGuiSpring(680.0f, 0.92f) : ImGuiSpring(380.0f, 0.92f);
        const ImGuiSpring press_sp = ImGuiSpring(420.0f, 0.62f);
        const ImGuiSpring rb_sp    = dragging_now ? ImGuiSpring(480.0f, 0.84f) : ImGuiSpring(300.0f, 0.62f);
        const bool s1 = FxStepSpring1D(st->PosVal, st->PosVel, target_pos, pos_sp, dt, 1e-3f, 5e-3f);
        const bool s2 = FxStepSpring1D(st->ColorVal, st->ColorVel, target_color, col_sp, dt, 1e-3f, 5e-3f);
        const bool s3 = FxStepSpring1D(st->PressVal, st->PressVel, held ? 1.0f : 0.0f, press_sp, dt, 1e-3f, 5e-3f);
        const bool s4 = FxStepSpring1D(st->HoverVal, st->HoverVel, (hovered || held) ? 1.0f : 0.0f, ImGuiSpring::Crisp(0.22f), dt, 1e-3f, 5e-3f);
        const bool s5 = FxStepSpring1D(st->OverdragVal, st->OverdragVel, target_overdrag, rb_sp, dt, 0.03f, 0.25f);
        // Strictly horizontal-only motion: lock vertical offset permanently to 0 (zero up/down wobble!)
        st->CrossYVal = 0.0f;
        st->CrossYVel = 0.0f;
        st->Settled = (s1 && s2 && s3 && s4 && s5);
    }

    ImDrawList* dl = window->DrawList;
    const bool is_light = FxColorLuma(GetColorU32(ImGuiCol_WindowBg)) > 0.62f;
    const float press = ImClamp(st->PressVal, 0.0f, 1.18f);
    const float press01 = FxClamp01(press);
    const float hover01 = FxClamp01(st->HoverVal);
    const float col_t = FxClamp01(st->ColorVal);
    const float od = st->OverdragVal;

    // Render label BEFORE the Liquid Glass thumb so pressed droplet cleanly overlaps/refracts nearby ink!
    if (has_label)
    {
        if (align_right && label_pos.x + label_size.x > label_clip_max_x)
        {
            if (label_clip_max_x > label_pos.x + 4.0f)
                RenderTextEllipsis(dl, label_pos, ImVec2(label_clip_max_x, cursor.y + row_h), label_clip_max_x, label, label_end, &label_size);
        }
        else
        {
            RenderText(label_pos, label, label_end);
        }
    }

    // Expand clip generously while pressed so the oversized (1.44x track height!) Liquid Glass droplet & shadow never clip!
    bool pushed_clip = false;
    if (press01 > 0.01f && (window->Flags & ImGuiWindowFlags_FloatingPassthroughGaps) == 0)
    {
        ImRect exp_clip = dl->_ClipRectStack.back();
        exp_clip.Min.x = ImMin(exp_clip.Min.x, track_bb.Min.x - 24.0f * u);
        exp_clip.Max.x = ImMax(exp_clip.Max.x, track_bb.Max.x + 24.0f * u);
        exp_clip.Min.y = ImMin(exp_clip.Min.y, track_bb.Min.y - 20.0f * u);
        exp_clip.Max.y = ImMax(exp_clip.Max.y, track_bb.Max.y + 20.0f * u);
        dl->PushClipRect(exp_clip.Min, exp_clip.Max, false);
        pushed_clip = true;
    }

    // 1. Capsule Track (strictly horizontal-only subtle elastic reaction + smooth flowing color gradient!)
    const float track_elong_l = ImMin(od * 0.18f, 0.0f);
    const float track_elong_r = ImMax(od * 0.18f, 0.0f);
    const ImRect vis_track(
        ImVec2(track_bb.Min.x + od * 0.14f + track_elong_l, track_bb.Min.y),
        ImVec2(track_bb.Max.x + od * 0.14f + track_elong_r, track_bb.Max.y));
    const float track_r = vis_track.GetHeight() * 0.5f;

    const ImVec4 inactive_c = is_light
        ? ImVec4(0.471f, 0.471f, 0.502f, 0.28f)
        : ImVec4(0.471f, 0.471f, 0.502f, 0.38f);
    ImVec4 active_c;
    if (active_col != 0)
        active_c = ColorConvertU32ToFloat4(active_col);
    else if ((flags & ImGuiToggleFlags_AccentTheme) != 0)
        active_c = style.Colors[ImGuiCol_SliderGrab];
    else
        active_c = is_light
            ? ImVec4(0.204f, 0.780f, 0.349f, 1.0f)  // iOS Light Green #34C759
            : ImVec4(0.188f, 0.820f, 0.345f, 1.0f); // iOS Dark Green  #30D158

    const float hover_boost = 0.025f * hover01;
    auto eval_track_col = [&](float t) -> ImU32
    {
        t = FxClamp01(t);
        ImVec4 c(
            ImClamp(ImLerp(inactive_c.x, active_c.x, t) + hover_boost, 0.0f, 1.0f),
            ImClamp(ImLerp(inactive_c.y, active_c.y, t) + hover_boost, 0.0f, 1.0f),
            ImClamp(ImLerp(inactive_c.z, active_c.z, t) + hover_boost, 0.0f, 1.0f),
            ImClamp(ImLerp(inactive_c.w, active_c.w, t) + 0.03f * hover01, 0.0f, 1.0f) * style.Alpha);
        return ColorConvertFloat4ToU32(c);
    };

    const float mid_grad = 4.0f * col_t * (1.0f - col_t);
    const int track_v0 = dl->VtxBuffer.Size;
    dl->AddRectFilled(vis_track.Min, vis_track.Max, eval_track_col(col_t), track_r, ImDrawFlags_RoundAll);
    if (mid_grad > 0.02f)
    {
        // Flowing left-to-right color gradient across the capsule track during scrub-drag & transition!
        const ImU32 col_l = eval_track_col(col_t + 0.28f * mid_grad);
        const ImU32 col_r = eval_track_col(col_t - 0.28f * mid_grad);
        dl->ShadeVerticesGradient(track_v0, dl->VtxBuffer.Size, ImDrawGradient::Linear(col_l, col_r, 0.0f));
    }

    const float border_a = ImLerp(is_light ? 22.0f : 26.0f, is_light ? 10.0f : 16.0f, col_t) * style.Alpha;
    dl->AddRect(vis_track.Min, vis_track.Max,
                is_light ? IM_COL32(15, 23, 42, (int)(border_a + 0.5f)) : IM_COL32(255, 255, 255, (int)(border_a + 0.5f)),
                track_r, ImDrawFlags_RoundAll, 1.0f);

    if (style.GlassEnabled && (hover01 > 0.03f || press01 > 0.03f) && mouse_valid)
        FxDrawCursorLightScatter(dl, vis_track, g.IO.MousePos, ImMax(hover01 * 0.42f, press01 * 0.55f) * style.Alpha, track_r, is_light);

    // 2. Capsule Thumb: Snow-White (#FFFFFF) concentric pill at rest -> harmoniously oversized iOS 26 Optical Liquid Glass droplet on press!
    //    Balanced golden proportion: pressed height = 1.24x track height (~+3.3px above & below, ~+7px past outer cap) —
    //    unmistakably larger than the underlying capsule track while staying cohesive with surrounding buttons & rows!
    const float cur_p = ImClamp(st->PosVal, -0.02f, 1.02f);
    const float hover_sc = 1.0f + 0.035f * hover01;
    const float vel_stretch = ImClamp(fabsf(st->PosVel) * 0.018f, 0.0f, 0.08f); // Restrained subtle velocity stretch
    const float rb_ratio = FxClamp01(fabsf(od) / max_rb);
    const float pressed_target_h = track_sz.y * 1.24f;                          // Clearly larger than track, cohesive with peer widgets!
    const float pressed_target_w = ImMax(base_tw * 1.32f, pressed_target_h * 1.38f);
    const float thumb_w = ImLerp(base_tw * hover_sc, pressed_target_w, press) * (1.0f + vel_stretch + 0.05f * rb_ratio);
    const float thumb_h = ImLerp(base_th * hover_sc, pressed_target_h, press) * (1.0f - vel_stretch * 0.14f - 0.04f * rb_ratio);
    const float outward_bias = (2.0f * cur_p - 1.0f) * (track_sz.x * 0.032f) * press01 * (st->DragMoved ? 0.0f : 1.0f);
    const float vis_travel = ImMax((vis_track.GetWidth() - pad * 2.0f) - base_tw, 1.0f);
    const float thumb_cx = (vis_track.Min.x + pad + base_tw * 0.5f) + cur_p * vis_travel + od * 0.28f + outward_bias;
    const float thumb_cy = vis_track.GetCenter().y;
    const ImRect thumb_bb(thumb_cx - thumb_w * 0.5f, thumb_cy - thumb_h * 0.5f, thumb_cx + thumb_w * 0.5f, thumb_cy + thumb_h * 0.5f);
    const float thumb_r = thumb_bb.GetHeight() * 0.5f;

    if (style.GlassEnabled)
    {
        const float sh_rad = 4.2f + 2.0f * hover01 + 5.8f * press01;
        const float sh_a = (is_light ? 0.14f : 0.28f) + 0.06f * press01;
        dl->AddShadowRect(thumb_bb.Min, thumb_bb.Max, IM_COL32(0, 0, 0, (int)(sh_a * style.Alpha * 255.0f + 0.5f)), sh_rad, ImVec2(0.0f, 1.6f + 2.0f * press01), thumb_r, ImDrawFlags_RoundAll);
    }

    const bool allow_glass = (flags & ImGuiToggleFlags_NoGlass) == 0;
    const bool use_gpu_glass = style.GlassEnabled && allow_glass && (press01 > 0.015f) && ((g.IO.BackendFlags & ImGuiBackendFlags_RendererHasLiquidGlass) != 0);
    // Crystal-clear glass lens framing the track cleanly inside its translucent bezel rim!
    const float white_alpha = allow_glass
        ? FxClamp01(ImLerp(0.99f, is_light ? 0.14f : 0.08f, press01))
        : 0.99f;

    if (use_gpu_glass)
    {
        ImGuiLiquidGlassParams lp;
        lp.RectMin = thumb_bb.Min;
        lp.RectMax = thumb_bb.Max;
        const float gr = ImMin(thumb_r, ImMin(thumb_bb.GetWidth(), thumb_bb.GetHeight()) * 0.5f);
        lp.CornerRadii = ImVec4(gr, gr, gr, gr);
        lp.CornerSmoothing = style.CornerSmoothing;
        lp.BlurRadius = 0.20f; // Ultra-clear magnifying glass lens!
        // Calibrated optical bezel matching the +3.3px..+7px glass rim so outer ring stays crisp & clear!
        lp.RefractionHeight = ImClamp(thumb_bb.GetHeight() * 0.23f, 5.0f, 9.0f);
        lp.RefractionAmount = ImClamp(thumb_bb.GetHeight() * 0.21f, 5.5f, 8.5f) * press01;
        lp.DepthEffect = 0.26f * press01;
        lp.ChromaticAberration = 0.42f * press01;
        lp.Saturation = 1.28f;
        lp.LuminanceMapIntensity = is_light ? 0.05f : 0.03f;
        lp.Brightness = (is_light ? 0.03f : 0.05f) * press01;
        lp.HighlightAngle = style.GlassHighlightAngle;
        lp.HighlightFalloff = 1.85f;
        lp.RimAlpha = (is_light ? 0.94f : 0.95f) * press01;
        lp.InnerShadowAlpha = (is_light ? 0.12f : 0.10f) * press01;
        lp.TintColor = ImVec4(1.0f, 1.0f, 1.0f, white_alpha);
        lp.Opacity = style.Alpha;
        dl->AddLiquidGlass(lp);
        if (is_light)
            dl->AddRect(thumb_bb.Min, thumb_bb.Max, IM_COL32(15, 23, 42, (int)(28.0f * press01 * style.Alpha)), thumb_r, ImDrawFlags_RoundAll, 1.0f);
    }
    else
    {
        const ImU32 thumb_col = IM_COL32(255, 255, 255, (int)(ImMax(white_alpha, 0.30f) * style.Alpha * 255.0f + 0.5f));
        dl->AddRectFilled(thumb_bb.Min, thumb_bb.Max, thumb_col, thumb_r, ImDrawFlags_RoundAll);
        if (press01 > 0.02f && allow_glass)
            FxDrawGlassHighlightAndSheen(dl, thumb_bb.Min, thumb_bb.Max, thumb_r, (0.76f * press01) * style.Alpha, (0.20f * press01) * style.Alpha, style.GlassHighlightAngle, is_light, ImDrawFlags_RoundAll);
        else if (is_light)
            dl->AddRect(thumb_bb.Min, thumb_bb.Max, IM_COL32(15, 23, 42, (int)(26.0f * style.Alpha)), thumb_r, ImDrawFlags_RoundAll, 1.0f);
    }

    if (pushed_clip)
        dl->PopClipRect();

    FxItemFlush(window);
    return value_changed;
}

bool ImGui::Toggle(const char* label, bool* v, ImGuiToggleFlags flags, const ImVec2& size_arg, ImU32 active_col)
{
    return ToggleSwitch(label, v, flags, size_arg, active_col);
}

bool ImGui::ToggleSwitchFlags(const char* label, int* flags, int flags_value, ImGuiToggleFlags toggle_flags)
{
    bool all_on = (*flags & flags_value) == flags_value;
    bool any_on = (*flags & flags_value) != 0;
    bool pressed = ToggleSwitch(label, &all_on, toggle_flags);
    if (pressed)
    {
        if (all_on)
            *flags |= flags_value;
        else if (any_on)
            *flags &= ~flags_value;
    }
    return pressed;
}

bool ImGui::ToggleSwitchFlags(const char* label, unsigned int* flags, unsigned int flags_value, ImGuiToggleFlags toggle_flags)
{
    bool all_on = (*flags & flags_value) == flags_value;
    bool any_on = (*flags & flags_value) != 0;
    bool pressed = ToggleSwitch(label, &all_on, toggle_flags);
    if (pressed)
    {
        if (all_on)
            *flags |= flags_value;
        else if (any_on)
            *flags &= ~flags_value;
    }
    return pressed;
}

//-----------------------------------------------------------------------------
// [SECTION] iOS 26 / Twin Floating Optical Liquid Glass Bottom Navigation Bar
//-----------------------------------------------------------------------------

static void FxDrawNavBarIcon(ImDrawList* dl, ImGuiNavIcon icon, const ImVec2& c, float sz, ImU32 col)
{
    const float r = sz * 0.5f;
    switch (icon)
    {
    case ImGuiNavIcon_Home:
    {
        // Modern filled iOS house silhouette with true transparent arched doorway cutout (clean even under Liquid Glass refraction!)
        const ImVec2 roof[3] = {
            ImVec2(c.x,            c.y - r * 0.96f),
            ImVec2(c.x + r * 0.94f, c.y - r * 0.10f),
            ImVec2(c.x - r * 0.94f, c.y - r * 0.10f)
        };
        dl->AddTriangleFilled(roof[0], roof[1], roof[2], col);
        const float lx = c.x - r * 0.78f;
        const float rx = c.x + r * 0.78f;
        const float ty = c.y - r * 0.14f;
        const float by = c.y + r * 0.90f;
        const float dw = r * 0.28f;
        const float dy = c.y + r * 0.22f;
        // Upper lintel + left & right pillars leaving a genuine transparent doorway!
        dl->AddRectFilled(ImVec2(lx, ty), ImVec2(rx, dy + 1.0f), col, 2.0f, ImDrawFlags_RoundTop);
        dl->AddRectFilled(ImVec2(lx, dy - 1.0f), ImVec2(c.x - dw, by), col, 2.8f, ImDrawFlags_RoundBottomLeft);
        dl->AddRectFilled(ImVec2(c.x + dw, dy - 1.0f), ImVec2(rx, by), col, 2.8f, ImDrawFlags_RoundBottomRight);
        break;
    }
    case ImGuiNavIcon_Shield:
    {
        // Filled faceted split shield/hexagon matching Twin/KSU superuser icon (true transparent center slit!)
        const float gap = ImMax(1.3f, r * 0.11f);
        const ImVec2 left_poly[5] = {
            ImVec2(c.x - gap,       c.y - r * 0.92f),
            ImVec2(c.x - gap,       c.y + r * 0.94f),
            ImVec2(c.x - r * 0.76f, c.y + r * 0.44f),
            ImVec2(c.x - r * 0.76f, c.y - r * 0.46f),
            ImVec2(c.x - gap * 1.1f, c.y - r * 0.92f)
        };
        const ImVec2 right_poly[5] = {
            ImVec2(c.x + gap,       c.y - r * 0.92f),
            ImVec2(c.x + r * 0.76f, c.y - r * 0.46f),
            ImVec2(c.x + r * 0.76f, c.y + r * 0.44f),
            ImVec2(c.x + gap,       c.y + r * 0.94f),
            ImVec2(c.x + gap,       c.y - r * 0.12f)
        };
        dl->AddConvexPolyFilled(left_poly, 4, col);
        dl->AddConvexPolyFilled(right_poly, 4, col);
        break;
    }
    case ImGuiNavIcon_Modules:
    {
        // Crisp 3-module cluster (2 rounded blocks below + 1 centered dome/cube above)
        const float bw = r * 0.72f;
        const float bh = r * 0.72f;
        const float gx = r * 0.14f;
        const float top_y = c.y - r * 0.88f;
        const float bot_y = c.y + r * 0.08f;
        dl->AddRectFilled(ImVec2(c.x - bw * 0.56f, top_y), ImVec2(c.x + bw * 0.56f, top_y + bh * 0.98f), col, bw * 0.36f, ImDrawFlags_RoundAll);
        dl->AddRectFilled(ImVec2(c.x - gx - bw, bot_y), ImVec2(c.x - gx, bot_y + bh), col, bw * 0.34f, ImDrawFlags_RoundAll);
        dl->AddRectFilled(ImVec2(c.x + gx, bot_y), ImVec2(c.x + gx + bw, bot_y + bh), col, bw * 0.34f, ImDrawFlags_RoundAll);
        break;
    }
    case ImGuiNavIcon_Settings:
    {
        // Bold filled rounded hexagon nut with true transparent inner circular hole!
        const int sides = 6;
        const float r_out = r * 0.96f;
        const float r_in  = r * 0.40f;
        for (int i = 0; i < sides; i++)
        {
            const float a0 = (IM_PI * 2.0f * (float)i) / (float)sides - IM_PI / 6.0f;
            const float a1 = (IM_PI * 2.0f * (float)(i + 1)) / (float)sides - IM_PI / 6.0f;
            const ImVec2 o0(c.x + cosf(a0) * r_out, c.y + sinf(a0) * r_out);
            const ImVec2 o1(c.x + cosf(a1) * r_out, c.y + sinf(a1) * r_out);
            const ImVec2 i1(c.x + cosf(a1) * r_in,  c.y + sinf(a1) * r_in);
            const ImVec2 i0(c.x + cosf(a0) * r_in,  c.y + sinf(a0) * r_in);
            dl->AddQuadFilled(o0, o1, i1, i0, col);
        }
        break;
    }
    case ImGuiNavIcon_Search:
    {
        const float th = ImMax(2.2f, sz * 0.11f);
        const ImVec2 gc(c.x - r * 0.14f, c.y - r * 0.14f);
        const float gr = r * 0.58f;
        dl->AddCircle(gc, gr, col, 24, th);
        dl->AddLine(ImVec2(gc.x + gr * 0.72f, gc.y + gr * 0.72f), ImVec2(c.x + r * 0.86f, c.y + r * 0.86f), col, th * 1.15f);
        break;
    }
    case ImGuiNavIcon_Bell:
    {
        dl->AddRectFilled(ImVec2(c.x - r * 0.58f, c.y - r * 0.74f), ImVec2(c.x + r * 0.58f, c.y + r * 0.36f), col, r * 0.56f, ImDrawFlags_RoundTop);
        dl->AddRectFilled(ImVec2(c.x - r * 0.82f, c.y + r * 0.24f), ImVec2(c.x + r * 0.82f, c.y + r * 0.54f), col, r * 0.15f, ImDrawFlags_RoundAll);
        dl->AddCircleFilled(ImVec2(c.x, c.y + r * 0.76f), r * 0.20f, col, 12);
        break;
    }
    case ImGuiNavIcon_Star:
    {
        const float r_out = r * 0.96f, r_in = r * 0.42f;
        ImVec2 pts[10];
        for (int i = 0; i < 10; i++)
        {
            const float a = -IM_PI * 0.5f + (IM_PI * 2.0f * (float)i) / 10.0f;
            const float rr = (i & 1) ? r_in : r_out;
            pts[i] = ImVec2(c.x + cosf(a) * rr, c.y + sinf(a) * rr);
        }
        for (int i = 0; i < 10; i++)
            dl->AddTriangleFilled(c, pts[i], pts[(i + 1) % 10], col);
        break;
    }
    case ImGuiNavIcon_Folder:
    {
        dl->AddRectFilled(ImVec2(c.x - r * 0.86f, c.y - r * 0.68f), ImVec2(c.x - r * 0.08f, c.y - r * 0.20f), col, 2.5f, ImDrawFlags_RoundTop);
        dl->AddRectFilled(ImVec2(c.x - r * 0.88f, c.y - r * 0.38f), ImVec2(c.x + r * 0.88f, c.y + r * 0.76f), col, 4.0f, ImDrawFlags_RoundAll);
        break;
    }
    case ImGuiNavIcon_Sparkles:
    {
        const ImVec2 sc(c.x - r * 0.14f, c.y + r * 0.06f);
        const float sr = r * 0.78f;
        const ImVec2 d1[4] = { ImVec2(sc.x, sc.y - sr), ImVec2(sc.x + sr * 0.30f, sc.y), ImVec2(sc.x, sc.y + sr), ImVec2(sc.x - sr * 0.30f, sc.y) };
        const ImVec2 d2[4] = { ImVec2(sc.x - sr, sc.y), ImVec2(sc.x, sc.y - sr * 0.30f), ImVec2(sc.x + sr, sc.y), ImVec2(sc.x, sc.y + sr * 0.30f) };
        dl->AddConvexPolyFilled(d1, 4, col);
        dl->AddConvexPolyFilled(d2, 4, col);
        dl->AddCircleFilled(ImVec2(c.x + r * 0.62f, c.y - r * 0.58f), r * 0.22f, col, 10);
        break;
    }
    default:
        break;
    }
}

bool ImGui::NavBar(const char* id_str, int* current_idx, const ImGuiNavBarItem* items, int items_count, const ImVec2& size_arg)
{
    ImGuiContext& g = *GImGui;
    const ImGuiStyle& style = g.Style;
    ImGuiWindow* window = GetCurrentWindow();
    if (window->SkipItems || current_idx == NULL || items == NULL || items_count <= 0)
        return false;

    const ImGuiID id = window->GetID((id_str && id_str[0]) ? id_str : "##FxNavBar");
    const float u = FxGetUiScale();
    const float pad = floorf(5.5f * u + 0.5f); // Exact integer uniform concentric gap on Top, Bottom, Left & Right!
    const float avail_w = ImMax(GetContentRegionAvail().x, 220.0f * u);
    const float default_h = ImMax(72.0f * u, g.FontSize * 2.45f + 22.0f * u);
    const float per_item_w = ImMax(96.0f * u, g.FontSize * 4.6f);
    const float default_w = ImClamp((float)items_count * per_item_w + pad * 2.0f, ImMin(220.0f * u, avail_w), avail_w);
    ImVec2 bar_sz = CalcItemSize(size_arg, default_w, default_h);
    bar_sz.x = floorf(bar_sz.x + 0.5f);
    bar_sz.y = floorf(bar_sz.y * 0.5f + 0.5f) * 2.0f; // Exact even height so bar_r and pill_r = bar_r - pad are exact concentric integers!
    const ImVec2 bar_pos(floorf(window->DC.CursorPos.x + 0.5f), floorf(window->DC.CursorPos.y + 0.5f));
    const ImRect bar_bb(bar_pos, bar_pos + bar_sz);
    ItemSize(bar_bb, 0.0f);
    if (!ItemAdd(bar_bb, id, NULL, ImGuiItemFlags_NoLiquid | ImGuiItemFlags_NoColorTransition))
        return false;

    const ImRect inner(bar_bb.Min + ImVec2(pad, pad), bar_bb.Max - ImVec2(pad, pad));
    const float seg_w = ImMax(inner.GetWidth() / (float)items_count, 1.0f);
    int cur_val = ImClamp(*current_idx, 0, items_count - 1);

    bool hovered = false, held = false;
    ButtonBehavior(bar_bb, id, &hovered, &held, ImGuiButtonFlags_PressedOnClick);
    if (held)
        g.Fx.TouchScrollBlockedActiveId = id;

    bool created = false;
    ImGuiFxSegmentedState* st = FxGetOrCreateState(g.Fx.SegmentedStates, g.Fx.SegmentedMap, id, &created);
    st->LastFrameTouched = g.FrameCount;
    if (created)
    {
        st->ID = id;
        st->PosVal = (float)cur_val;
        st->PosVel = 0.0f;
        st->Settled = true;
    }

    bool value_changed = false;
    const bool dragging_now = held && g.IO.MouseDown[0] && IsMousePosValid(&g.IO.MousePos);
    float target_pos = (float)cur_val;
    float target_overdrag = 0.0f;
    st->HoveredIdx = -1;
    if (hovered && IsMousePosValid(&g.IO.MousePos))
        st->HoveredIdx = ImClamp((int)floorf((g.IO.MousePos.x - inner.Min.x) / seg_w), 0, items_count - 1);

    if (dragging_now)
    {
        st->Dragging = true;
        const float raw_f = (g.IO.MousePos.x - inner.Min.x) / seg_w - 0.5f;
        const int new_idx = ImClamp((int)floorf(raw_f + 0.5f), 0, items_count - 1);
        if (new_idx != cur_val)
        {
            *current_idx = new_idx;
            cur_val = new_idx;
            value_changed = true;
            MarkItemEdited(id);
        }
        target_pos = ImClamp(raw_f, 0.0f, (float)(items_count - 1));
        if (raw_f < 0.0f)
            target_overdrag = -11.0f * tanhf((-raw_f * seg_w) / 38.0f);
        else if (raw_f > (float)(items_count - 1))
            target_overdrag = +11.0f * tanhf(((raw_f - (float)(items_count - 1)) * seg_w) / 38.0f);
    }
    else
    {
        st->Dragging = false;
        target_pos = (float)cur_val;
    }

    if (st->LastFrameUpdated != g.FrameCount)
    {
        st->LastFrameUpdated = g.FrameCount;
        const float dt = ImClamp(g.IO.DeltaTime, 1e-4f, 0.1f);
        const ImGuiSpring pos_sp = dragging_now ? ImGuiSpring(540.0f, 0.78f) : ImGuiSpring(380.0f, 0.70f);
        const ImGuiSpring od_sp  = dragging_now ? ImGuiSpring(380.0f, 0.80f) : ImGuiSpring(260.0f, 0.46f);
        const bool s1 = FxStepSpring1D(st->PosVal, st->PosVel, target_pos, pos_sp, dt, 1e-3f, 5e-3f);
        const bool s2 = FxStepSpring1D(st->PressVal, st->PressVel, dragging_now ? 1.0f : 0.0f, ImGuiSpring(420.0f, 0.68f), dt, 1e-3f, 5e-3f);
        const bool s3 = FxStepSpring1D(st->OverdragVal, st->OverdragVel, target_overdrag, od_sp, dt, 0.04f, 0.3f);
        const bool s4 = FxStepSpring1D(st->HoverVal, st->HoverVel, (hovered || dragging_now) ? 1.0f : 0.0f, ImGuiSpring::Crisp(0.22f), dt, 1e-3f, 5e-3f);
        st->Settled = (s1 && s2 && s3 && s4);
    }

    ImDrawList* dl = window->DrawList;
    const bool is_light = FxColorLuma(GetColorU32(ImGuiCol_WindowBg)) > 0.62f;
    const float press01 = FxClamp01(st->PressVal);
    const float hover01 = FxClamp01(st->HoverVal);
    const float bar_shift_x = st->OverdragVal * 0.28f;
    const ImRect vis_bar(bar_bb.Min + ImVec2(bar_shift_x, 0.0f), bar_bb.Max + ImVec2(bar_shift_x, 0.0f));
    const float bar_r = bar_sz.y * 0.5f;

    // Expand clip slightly when pressing so the inflated magnifying Optical Liquid Glass lens (+6px above/below bar)
    // NEVER slices flat against the bar bounds (exact iOS 26 / Twin floating tab bar pop-out effect)!
    bool pushed_lens_clip = false;
    if (press01 > 0.01f && (window->Flags & ImGuiWindowFlags_FloatingPassthroughGaps) == 0)
    {
        ImRect exp_clip = dl->_ClipRectStack.back();
        exp_clip.Min.x = ImMin(exp_clip.Min.x, vis_bar.Min.x - 16.0f);
        exp_clip.Max.x = ImMax(exp_clip.Max.x, vis_bar.Max.x + 16.0f);
        exp_clip.Min.y = ImMin(exp_clip.Min.y, vis_bar.Min.y - 14.0f);
        exp_clip.Max.y = ImMax(exp_clip.Max.y, vis_bar.Max.y + 14.0f);
        dl->PushClipRect(exp_clip.Min, exp_clip.Max, false);
        pushed_lens_clip = true;
    }

    // 1. Floating Translucent Optical Liquid Glass Outer Bar Plate (genuine bezel refraction + RGB dispersion!)
    if (style.GlassEnabled)
    {
        const float sh_a = (is_light ? 0.15f : 0.36f) * style.Alpha;
        dl->AddShadowRect(vis_bar.Min, vis_bar.Max, IM_COL32(0, 0, 0, (int)(sh_a * 255.0f + 0.5f)), 14.0f, ImVec2(0.0f, 5.0f), bar_r, ImDrawFlags_RoundAll);
    }
    const bool has_gpu_glass = style.GlassEnabled && ((g.IO.BackendFlags & ImGuiBackendFlags_RendererHasLiquidGlass) != 0);
    if (has_gpu_glass)
    {
        ImGuiLiquidGlassParams bp;
        bp.RectMin = vis_bar.Min;
        bp.RectMax = vis_bar.Max;
        bp.CornerRadii = ImVec4(bar_r, bar_r, bar_r, bar_r);
        bp.CornerSmoothing = style.CornerSmoothing;
        bp.BlurRadius = is_light ? 3.2f : 3.6f;
        bp.RefractionHeight = 13.0f;
        bp.RefractionAmount = 18.5f;
        bp.DepthEffect = 0.16f;
        bp.ChromaticAberration = 0.34f;
        bp.Saturation = 1.38f;
        bp.LuminanceMapIntensity = is_light ? 0.08f : 0.05f;
        bp.Brightness = is_light ? 0.04f : 0.045f;
        bp.HighlightAngle = style.GlassHighlightAngle;
        bp.HighlightFalloff = 1.85f;
        bp.RimAlpha = is_light ? 0.86f : 0.78f;
        bp.InnerShadowAlpha = is_light ? 0.08f : 0.12f;
        bp.TintColor = is_light
            ? ImVec4(0.97f, 0.98f, 1.00f, 0.42f)
            : ImVec4(0.110f, 0.120f, 0.145f, 0.34f);
        bp.Opacity = style.Alpha;
        dl->AddLiquidGlass(bp);
        dl->AddRect(vis_bar.Min, vis_bar.Max, is_light ? IM_COL32(255, 255, 255, (int)(170.0f * style.Alpha)) : IM_COL32(255, 255, 255, (int)(44.0f * style.Alpha)), bar_r, ImDrawFlags_RoundAll, 1.0f);
    }
    else
    {
        const ImU32 bar_col = is_light
            ? IM_COL32(244, 246, 250, (int)(225.0f * style.Alpha))
            : IM_COL32(30, 32, 38, (int)(218.0f * style.Alpha));
        dl->AddRectFilled(vis_bar.Min, vis_bar.Max, bar_col, bar_r, ImDrawFlags_RoundAll);
        FxDrawGlassHighlightAndSheen(dl, vis_bar.Min, vis_bar.Max, bar_r, 0.55f * style.Alpha, 0.08f * style.Alpha, style.GlassHighlightAngle, is_light, ImDrawFlags_RoundAll);
    }

    if (hover01 > 0.02f && IsMousePosValid(&g.IO.MousePos))
        FxDrawCursorLightScatter(dl, vis_bar, g.IO.MousePos, ImMax(hover01 * 0.48f, press01 * 0.65f) * style.Alpha, bar_r, is_light);

    // Compute active indicator geometry:
    // - At rest: sleek inner non-liquid Snow-White pill strictly concentric with outer capsule (exact integer pad on L/R/T/B!)
    // - On press/scrub: inflates taller (+14px above/below bar!) & wider into crystal Optical Liquid Glass magnifying lens!
    const float vel_elong = ImClamp(fabsf(st->PosVel) * 0.032f, 0.0f, 0.14f);
    const float pill_w = seg_w * ImLerp(1.00f, 1.24f, press01) * (1.0f + vel_elong);
    const float pill_h = ImLerp(inner.GetHeight(), bar_sz.y + 14.0f * u, press01) * (1.0f - vel_elong * 0.16f);
    const float pill_cx = (inner.Min.x + bar_shift_x) + (st->PosVal + 0.5f) * seg_w + st->OverdragVal * 0.68f;
    const float pill_cy = vis_bar.GetCenter().y;
    ImRect pill_bb(pill_cx - pill_w * 0.5f, pill_cy - pill_h * 0.5f, pill_cx + pill_w * 0.5f, pill_cy + pill_h * 0.5f);
    if (press01 <= 0.001f && fabsf(bar_shift_x) <= 0.01f && fabsf(st->OverdragVal) <= 0.01f && fabsf(st->PosVel) <= 0.01f)
    {
        // Lock resting boundary tabs cleanly onto exact concentric inner edges (0.0px left/right/top/bottom error!)
        pill_bb.Min.y = inner.Min.y;
        pill_bb.Max.y = inner.Max.y;
        if (st->PosVal <= 0.001f)
            pill_bb.Min.x = inner.Min.x;
        else if (st->PosVal >= (float)(items_count - 1) - 0.001f)
            pill_bb.Max.x = inner.Max.x;
    }
    const float pill_r = pill_bb.GetHeight() * 0.5f;

    ImVector<ImVec2> pill_pts;
    FxBuildContinuousRectPoints(pill_bb.Min, pill_bb.Max, pill_r, style.CornerSmoothing, ImDrawFlags_RoundAll, pill_pts);

    const bool active_gpu_glass = has_gpu_glass && (press01 > 0.015f);

    // Exact capsule-masked color split (ZERO distance fade!):
    // ONLY the exact pixels covered by the sliding pill / glass lens switch to accent blue;
    // everything outside pill_bb stays strictly in idle color!
    auto draw_nav_items = [&](bool resting_white_pill)
    {
        IM_UNUSED(resting_white_pill);
        const ImU32 active_blue = resting_white_pill
            ? IM_COL32(22, 98, 246, (int)(255.0f * style.Alpha))
            : (is_light ? IM_COL32(24, 104, 248, (int)(255.0f * style.Alpha)) : IM_COL32(78, 166, 255, (int)(255.0f * style.Alpha)));
        const ImU32 idle_ink = is_light
            ? IM_COL32(18, 22, 30, (int)(238.0f * style.Alpha))
            : IM_COL32(240, 244, 250, (int)(236.0f * style.Alpha));
        const ImU32 badge_bg = IM_COL32(78, 141, 245, (int)(255.0f * style.Alpha));
        const ImU32 white_alpha = IM_COL32(255, 255, 255, (int)(255.0f * style.Alpha));

        // Pass 1: icons & labels -> optically centered using cap-height ink metrics & partitioned by exact G2 pill contour!
        const float lfont = ImMax(g.FontSize * 0.80f, 11.5f * u);
        float l_cap_y0 = 0.0f, l_cap_y1 = lfont;
        FxGetFontCapInkY(g.Font, lfont, &l_cap_y0, &l_cap_y1);
        const float l_cap_h = ImMax(l_cap_y1 - l_cap_y0, lfont * 0.65f);
        const float l_cap_mid = 0.5f * (l_cap_y0 + l_cap_y1);

        const int v0 = dl->VtxBuffer.Size;
        const int idx0 = dl->IdxBuffer.Size;
        for (int i = 0; i < items_count; i++)
        {
            const ImGuiNavBarItem& it = items[i];
            const float seg_cx = (inner.Min.x + bar_shift_x) + ((float)i + 0.5f) * seg_w;
            const bool has_label = (it.Label != NULL && it.Label[0] != '\0');
            const bool has_icon = (it.Icon != ImGuiNavIcon_None || it.CustomIconFn != NULL);
            const float icon_sz = has_label ? ImClamp(bar_sz.y * 0.30f, 18.0f * u, 30.0f * u) : ImClamp(bar_sz.y * 0.38f, 22.0f * u, 36.0f * u);
            const char* lend = has_label ? FindRenderedTextEnd(it.Label) : NULL;
            const ImVec2 lsz = has_label ? g.Font->CalcTextSizeA(lfont, FLT_MAX, 0.0f, it.Label, lend) : ImVec2(0.0f, 0.0f);
            const float v_gap = 5.0f * u;
            const float block_h = (has_icon ? icon_sz : 0.0f) + ((has_icon && has_label) ? v_gap : 0.0f) + (has_label ? l_cap_h : 0.0f);
            const float block_top = vis_bar.GetCenter().y - block_h * 0.5f;
            const ImVec2 icon_c(seg_cx, has_label ? (block_top + icon_sz * 0.5f) : vis_bar.GetCenter().y);

            if (has_icon)
            {
                if (it.Icon == ImGuiNavIcon_Custom && it.CustomIconFn != NULL)
                    it.CustomIconFn(dl, icon_c, icon_sz, white_alpha, fabsf(st->PosVal - (float)i) < 0.5f, it.UserData);
                else
                    FxDrawNavBarIcon(dl, it.Icon, icon_c, icon_sz, white_alpha);
            }
            if (has_label)
            {
                const float avail_lw = ImMax(seg_w - 14.0f * u, 12.0f * u);
                const float lx = seg_cx - ImMin(lsz.x, avail_lw) * 0.5f;
                const float ly = has_icon ? (block_top + icon_sz + v_gap - l_cap_y0) : (vis_bar.GetCenter().y - l_cap_mid);
                if (lsz.x > avail_lw)
                {
                    ImFont* old_f = g.Font;
                    float old_sz = g.FontSize;
                    g.FontSize = lfont;
                    RenderTextEllipsis(dl, ImVec2(floorf(lx + 0.5f), floorf(ly + 0.5f)), ImVec2(seg_cx + avail_lw * 0.5f, vis_bar.Max.y), seg_cx + avail_lw * 0.5f, it.Label, lend, &lsz);
                    g.Font = old_f;
                    g.FontSize = old_sz;
                }
                else
                {
                    dl->AddText(g.Font, lfont, ImVec2(floorf(lx + 0.5f), floorf(ly + 0.5f)), white_alpha, it.Label, lend);
                }
            }
        }
        FxPartitionTrianglesByConvexPoly(dl, v0, idx0, pill_pts.Data, pill_pts.Size, active_blue, idle_ink);

        // Pass 2: Parameterized badge pills / dots (count, custom text, max cap, custom colors, toggle & offset!)
        for (int i = 0; i < items_count; i++)
        {
            const ImGuiNavBarItem& it = items[i];
            if (!it.BadgeShow)
                continue;
            const bool has_custom_txt = (it.BadgeText != NULL && it.BadgeText[0] != '\0');
            const bool is_dot = (!has_custom_txt && it.BadgeCount < 0);
            if (!has_custom_txt && it.BadgeCount == 0)
                continue;

            const float seg_cx = (inner.Min.x + bar_shift_x) + ((float)i + 0.5f) * seg_w;
            const bool has_label = (it.Label != NULL && it.Label[0] != '\0');
            const float icon_sz = has_label ? ImClamp(bar_sz.y * 0.30f, 18.0f * u, 30.0f * u) : ImClamp(bar_sz.y * 0.38f, 22.0f * u, 36.0f * u);
            const float v_gap = 5.0f * u;
            const float block_h = icon_sz + (has_label ? (v_gap + l_cap_h) : 0.0f);
            const float block_top = vis_bar.GetCenter().y - block_h * 0.5f;
            const ImVec2 icon_c(seg_cx, has_label ? (block_top + icon_sz * 0.5f) : vis_bar.GetCenter().y);
            const ImVec2 bc_raw(icon_c.x + icon_sz * 0.56f + it.BadgeOffset.x * u, icon_c.y - icon_sz * 0.50f + it.BadgeOffset.y * u);
            const ImU32 b_bg = FxMulAlpha((it.BadgeColor != 0) ? it.BadgeColor : badge_bg, style.Alpha);
            if (is_dot)
            {
                const ImVec2 bc(bc_raw.x, ImMax(bc_raw.y, vis_bar.Min.y + 8.0f * u));
                dl->AddCircleFilled(bc, 4.5f * u, b_bg, 16);
                continue;
            }

            char bbuf[24];
            if (has_custom_txt)
            {
                ImStrncpy(bbuf, it.BadgeText, IM_COUNTOF(bbuf));
            }
            else
            {
                const int cap = (it.BadgeMaxCount > 0) ? it.BadgeMaxCount : 99;
                if (it.BadgeCount > cap) ImFormatString(bbuf, IM_COUNTOF(bbuf), "%d+", cap);
                else                     ImFormatString(bbuf, IM_COUNTOF(bbuf), "%d", it.BadgeCount);
            }
            const float bfont = ImMax(g.FontSize * 0.70f, 10.0f * u);
            const ImVec2 bsz = g.Font->CalcTextSizeA(bfont, FLT_MAX, 0.0f, bbuf);
            ImVec2 ink_mn(0.0f, 0.0f), ink_mx(bsz.x, bsz.y);
            const bool has_ink = FxMeasureTextInkBox(g.Font, bfont, bbuf, NULL, &ink_mn, &ink_mx);
            const float ink_w = has_ink ? (ink_mx.x - ink_mn.x) : bsz.x;
            const float ink_h = has_ink ? (ink_mx.y - ink_mn.y) : bsz.y;
            const float bh = ImMax(ink_h + 7.0f * u, 16.0f * u);
            const float bw = ImMax(ink_w + 9.0f * u, bh);
            const ImVec2 bc(bc_raw.x, ImMax(bc_raw.y, vis_bar.Min.y + bh * 0.5f + 4.0f * u));
            const ImRect br(bc.x - bw * 0.5f, bc.y - bh * 0.5f, bc.x + bw * 0.5f, bc.y + bh * 0.5f);
            const ImU32 b_fg = FxMulAlpha((it.BadgeTextColor != 0) ? it.BadgeTextColor : IM_COL32_WHITE, style.Alpha);
            dl->AddRectFilled(br.Min, br.Max, b_bg, bh * 0.5f, ImDrawFlags_RoundAll);
            const float btx = has_ink ? (bc.x - 0.5f * (ink_mn.x + ink_mx.x)) : (bc.x - bsz.x * 0.5f);
            const float bty = has_ink ? (bc.y - 0.5f * (ink_mn.y + ink_mx.y)) : (bc.y - bsz.y * 0.5f);
            dl->AddText(g.Font, bfont, ImVec2(floorf(btx + 0.5f), floorf(bty + 0.5f)), b_fg, bbuf);
        }
    };

    // 2. Active Tab Pill:
    //    - Resting: non-liquid opaque Snow-White (#FFFFFF) elevated pill drawn BEHIND partitioned icons & labels
    //    - Pressed / Scrubbed: partitioned icons/badges/labels drawn FIRST, then clean crystal Optical Liquid Glass
    //      magnifying lens ON TOP (calm interior + crisp bezel refraction & subtle prism edge, zero crumpled rainbow!)
    if (active_gpu_glass)
    {
        draw_nav_items(false);
        const float sh_a = (is_light ? 0.14f : 0.30f) * style.Alpha;
        dl->AddShadowRect(pill_bb.Min, pill_bb.Max, IM_COL32(0, 0, 0, (int)(sh_a * 255.0f + 0.5f)), 11.0f, ImVec2(0.0f, 3.5f), pill_r, ImDrawFlags_RoundAll);
        ImGuiLiquidGlassParams lp;
        lp.RectMin = pill_bb.Min;
        lp.RectMax = pill_bb.Max;
        lp.CornerRadii = ImVec4(pill_r, pill_r, pill_r, pill_r);
        lp.CornerSmoothing = style.CornerSmoothing;
        lp.BlurRadius = 0.22f; // Ultra-clear magnifying crystal lens!
        lp.RefractionHeight = ImClamp(pill_h * 0.28f, 9.5f, 13.5f);
        lp.RefractionAmount = 18.5f * press01;
        lp.DepthEffect = 0.22f * press01;
        lp.ChromaticAberration = 0.42f * press01;
        lp.Saturation = 1.44f;
        lp.LuminanceMapIntensity = is_light ? 0.05f : 0.03f;
        lp.Brightness = (is_light ? 0.025f : 0.055f) * press01;
        lp.HighlightAngle = style.GlassHighlightAngle;
        lp.HighlightFalloff = 1.85f;
        lp.RimAlpha = (is_light ? 0.88f : 0.92f) * press01;
        lp.InnerShadowAlpha = (is_light ? 0.12f : 0.10f) * press01;
        lp.TintColor = ImVec4(1.0f, 1.0f, 1.0f, ImLerp(0.96f, 0.04f, press01));
        lp.Opacity = style.Alpha;
        dl->AddLiquidGlass(lp);
        if (is_light)
            dl->AddRect(pill_bb.Min, pill_bb.Max, IM_COL32(15, 23, 42, (int)(26.0f * press01 * style.Alpha)), pill_r, ImDrawFlags_RoundAll, 1.0f);
    }
    else
    {
        if (style.GlassEnabled)
        {
            const float sh_a = (is_light ? 0.11f : 0.24f) * style.Alpha;
            dl->AddShadowRect(pill_bb.Min, pill_bb.Max, IM_COL32(0, 0, 0, (int)(sh_a * 255.0f + 0.5f)), 5.0f, ImVec2(0.0f, 0.5f), pill_r, ImDrawFlags_RoundAll);
        }
        const ImU32 pill_col = is_light
            ? IM_COL32(226, 230, 236, (int)(242.0f * style.Alpha))
            : IM_COL32(255, 255, 255, (int)(248.0f * style.Alpha));
        dl->AddRectFilled(pill_bb.Min, pill_bb.Max, pill_col, pill_r, ImDrawFlags_RoundAll);
        if (is_light)
            dl->AddRect(pill_bb.Min, pill_bb.Max, IM_COL32(15, 23, 42, (int)(24.0f * style.Alpha)), pill_r, ImDrawFlags_RoundAll, 1.0f);
        draw_nav_items(true);
    }

    if (pushed_lens_clip)
        dl->PopClipRect();

    FxItemFlush(window);
    return value_changed;
}

bool ImGui::FloatingNavBar(const char* id, int* current_tab, const ImGuiNavBarItem* items, int items_count, ImGuiFloatingAnchor anchor, const ImVec2& margin, ImGuiFloatingFlags flags)
{
    if (current_tab == NULL || items == NULL || items_count <= 0)
        return false;

    ImGuiContext& g = *GImGui;
    float host_w = 420.0f;
    if ((flags & ImGuiFloatingFlags_Viewport) != 0 || g.CurrentWindow == NULL || g.CurrentWindow->IsFallbackWindow)
    {
        host_w = GetMainViewport()->WorkSize.x;
    }
    else
    {
        ImGuiWindow* host = (flags & ImGuiFloatingFlags_RootWindow) ? g.CurrentWindow->RootWindow : g.CurrentWindow;
        host_w = (host->InnerRect.GetWidth() > 1.0f) ? host->InnerRect.GetWidth() : host->Size.x;
    }
    const float u = FxGetUiScale();
    const float pad = floorf(5.5f * u + 0.5f);
    const float bar_h = floorf(ImMax(72.0f * u, g.FontSize * 2.45f + 22.0f * u) * 0.5f + 0.5f) * 2.0f;
    const float per_item_w = ImMax(96.0f * u, g.FontSize * 4.6f);
    const float bar_w = ImClamp((float)items_count * per_item_w + pad * 2.0f, 230.0f * u, ImMax(host_w - margin.x * 2.0f - 28.0f * u, 230.0f * u));

    bool changed = false;
    const char* ov_id = (id && id[0]) ? id : "FxFloatingNavBar";
    if (BeginFloating(ov_id, anchor, margin, flags | ImGuiFloatingFlags_LiquidGlass))
    {
        changed = NavBar("##InnerNavBar", current_tab, items, items_count, ImVec2(bar_w, bar_h));
        EndFloating();
    }
    return changed;
}

//-----------------------------------------------------------------------------
// [SECTION] Core Title-Bar Gradient & Core Slide-In/Out Drawer (6.jpg)
//-----------------------------------------------------------------------------

void ImGui::SetNextWindowTitleBarGradient(ImU32 col_top, ImU32 col_bottom, bool horizontal, bool floating_over_content, float glass_blur, float header_height)
{
    ImGuiContext& g = *GImGui;
    g.NextWindowData.HasFlags |= ImGuiNextWindowDataFlags_HasTitleBarGradient;
    ImGuiTitleBarGradient& tg = g.NextWindowData.TitleBarGradientVal;
    tg.ColTop = col_top;
    tg.ColBottom = col_bottom;
    tg.Horizontal = horizontal;
    tg.FloatingOverContent = floating_over_content;
    tg.GlassBlur = glass_blur;
    tg.HeaderHeight = header_height;
    tg.Enabled = true;
}

void ImGui::SetNextDrawerExtent(float extent_or_ratio)
{
    ImGuiContext& g = *GImGui;
    g.Fx.HasNextDrawerExtent = true;
    g.Fx.NextDrawerExtent = extent_or_ratio;
}

bool ImGui::BeginDrawer(const char* name, bool* p_open, ImGuiDrawerSide side, float extent, ImGuiDrawerFlags flags, ImU32 header_grad_top, ImU32 header_grad_bottom)
{
    ImGuiContext& g = *GImGui;
    const ImGuiStyle& style = g.Style;
    float ext_req = extent;
    if (g.Fx.HasNextDrawerExtent)
    {
        ext_req = g.Fx.NextDrawerExtent;
        g.Fx.HasNextDrawerExtent = false;
    }

    const bool is_host_mode = (flags & ImGuiDrawerFlags_HostWindow) != 0 && g.CurrentWindow != NULL && !g.CurrentWindow->IsFallbackWindow;
    ImGuiWindow* host = is_host_mode ? g.CurrentWindow : NULL;
    if (host != NULL)
    {
        FxItemFlush(host);
        if (host->Collapsed || host->Hidden || host->SkipItems)
            return false;
    }

    char win_name[144];
    ImFormatString(win_name, IM_COUNTOF(win_name), "##FxDrawer_%08X_%s", host ? host->ID : 0u, (name && name[0]) ? name : "Drawer");

    const bool want_open = (p_open == NULL) || (*p_open);
    ImGuiWindow* existing = FindWindowByName(win_name);
    ImGuiFxWindowState* existing_st = existing ? FxFindState(g.Fx.WindowStates, g.Fx.WindowMap, existing->ID) : NULL;

    // Detect open -> closed transition and capture smooth slide-out closing snapshot!
    if (!want_open)
    {
        if (existing != NULL && existing_st != NULL && existing_st->DrawerHasPrevOpen && existing_st->DrawerPrevOpen)
        {
            existing_st->DrawerPrevOpen = false;
            existing_st->DrawerDragging = false;
            existing_st->DrawerDragOffset = 0.0f;
            FxCaptureClosingDrawer(existing, side);
        }
        return false;
    }

    // Container bounds & strict visible host clip bounds (prevents drawer from EVER bleeding outside host window!)
    ImRect container;
    ImRect clip_bounds;
    if (host != NULL)
    {
        container = (host->InnerRect.GetWidth() > 1.0f && host->InnerRect.GetHeight() > 1.0f) ? host->InnerRect : host->Rect();
        ImGuiViewport* vp = GetMainViewport();
        clip_bounds = ImRect(vp->Pos, vp->Pos + vp->Size);
        for (ImGuiWindow* anc = host; anc != NULL; anc = (anc->Flags & ImGuiWindowFlags_ChildWindow) ? anc->ParentWindow : NULL)
            clip_bounds.ClipWithFull(anc->InnerClipRect);
        if (clip_bounds.Min.x >= clip_bounds.Max.x || clip_bounds.Min.y >= clip_bounds.Max.y)
            clip_bounds = container;
    }
    else
    {
        ImGuiViewport* vp = GetMainViewport();
        container = ImRect(vp->WorkPos, vp->WorkPos + vp->WorkSize);
        clip_bounds = container;
    }

    const bool vertical_slide = (side == ImGuiDrawerSide_Bottom || side == ImGuiDrawerSide_Top);
    const float avail_axis = ImMax(vertical_slide ? container.GetHeight() : container.GetWidth(), 1.0f);
    float ext = 0.0f;
    if (ext_req <= 0.0f)
    {
        const float def_ratio = ImClamp(style.DrawerDefaultExtentRatio, 0.15f, 0.96f);
        ext = avail_axis * def_ratio;
    }
    else if (ext_req <= 1.0f)
    {
        ext = avail_axis * ImClamp(ext_req, 0.12f, 0.98f);
    }
    else
    {
        ext = ext_req;
    }
    const float min_ext = ImMin(avail_axis, vertical_slide ? 120.0f : 160.0f);
    ext = ImClamp(ext, min_ext, avail_axis);

    ImRect drawer_rect;
    if (side == ImGuiDrawerSide_Bottom)      drawer_rect = ImRect(container.Min.x, container.Max.y - ext, container.Max.x, container.Max.y);
    else if (side == ImGuiDrawerSide_Top)    drawer_rect = ImRect(container.Min.x, container.Min.y, container.Max.x, container.Min.y + ext);
    else if (side == ImGuiDrawerSide_Left)   drawer_rect = ImRect(container.Min.x, container.Min.y, container.Min.x + ext, container.Max.y);
    else                                     drawer_rect = ImRect(container.Max.x - ext, container.Min.y, container.Max.x, container.Max.y);

    // 1. Optional dimmed backdrop scrim (blocks clicks to underlying UI & dismisses on tap!)
    const float host_r = (host != NULL) ? ImMax(host->WindowRounding - host->WindowBorderSize, 0.0f) : 0.0f;
    const bool host_has_top_chrome = (host != NULL) && (!(host->Flags & ImGuiWindowFlags_NoTitleBar) || (host->Flags & ImGuiWindowFlags_MenuBar) != 0);
    const float top_host_r = host_has_top_chrome ? 0.0f : host_r;
    if ((flags & ImGuiDrawerFlags_DimBackdrop) != 0)
    {
        char scrim_name[160];
        ImFormatString(scrim_name, IM_COUNTOF(scrim_name), "##FxDrawerScrim_%08X_%s", host ? host->ID : 0u, (name && name[0]) ? name : "Drawer");
        SetNextWindowPos(container.Min, ImGuiCond_Always);
        SetNextWindowSize(container.GetSize(), ImGuiCond_Always);
        SetNextWindowGlass(false);
        const float scrim_a = 0.48f * FxClamp01((existing_st && existing_st->DrawerPrevOpen) ? existing_st->DrawerOpenVal : 0.25f) * style.Alpha;
        PushStyleColor(ImGuiCol_WindowBg, ImVec4(0.0f, 0.0f, 0.0f, scrim_a));
        PushStyleVar(ImGuiStyleVar_WindowRounding, host_r);
        PushStyleVar(ImGuiStyleVar_WindowBorderSize, 0.0f);
        PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0.0f, 0.0f));
        g.Fx.NextFloatingForceViewport = (host == NULL);
        g.Fx.HasNextDrawerCorners = true;
        g.Fx.NextDrawerCorners = ImVec4(top_host_r, top_host_r, host_r, host_r);
        ImGuiWindowFlags sflags = ImGuiWindowFlags_FloatingOverlay | ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove |
                                  ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoFocusOnAppearing | ImGuiWindowFlags_NoBringToFrontOnFocus |
                                  ImGuiWindowFlags_NoNav;
        Begin(scrim_name, NULL, sflags);
        ImGuiWindow* scrim_w = g.CurrentWindow;
        if (host != NULL)
        {
            scrim_w->FloatingHostWindow = host;
            if (ImGuiWindow* hr = host->RootWindow)
                if (!hr->DC.FloatingOverlays.contains(scrim_w))
                    hr->DC.FloatingOverlays.push_back(scrim_w);
        }
        {
            ImGuiFxWindowState* sst = FxGetOrCreateState(g.Fx.WindowStates, g.Fx.WindowMap, scrim_w->ID, NULL);
            sst->WindowID = scrim_w->ID;
            sst->IsFloatingOverlay = true;
            sst->IsDrawerScrim = true;
            sst->FloatingHostWindowID = host ? host->ID : 0u;
            sst->LastFrameTouched = g.FrameCount;
        }
        if ((flags & ImGuiDrawerFlags_NoCloseOnScrim) == 0 && p_open != NULL)
        {
            if (IsWindowHovered(ImGuiHoveredFlags_AllowWhenBlockedByActiveItem) && IsMouseClicked(0) && !drawer_rect.Contains(g.IO.MousePos))
                *p_open = false;
        }
        End();
        PopStyleVar(3);
        PopStyleColor();
    }

    // 2. Drawer window itself (core ImGuiWindowFlags_Drawer with exact per-corner G2 continuous curvature:
    //    plush sheet lip on the open edge, flush host-matched G2 corners on the anchored edge!)
    const float drawer_r = ImClamp(style.WindowRounding + 6.0f, 22.0f, 28.0f);
    ImVec4 drawer_corners(drawer_r, drawer_r, drawer_r, drawer_r);
    if (side == ImGuiDrawerSide_Bottom)      drawer_corners = ImVec4(drawer_r, drawer_r, host_r, host_r);
    else if (side == ImGuiDrawerSide_Top)    drawer_corners = ImVec4(top_host_r, top_host_r, drawer_r, drawer_r);
    else if (side == ImGuiDrawerSide_Left)   drawer_corners = ImVec4(top_host_r, drawer_r, drawer_r, host_r);
    else                                     drawer_corners = ImVec4(drawer_r, top_host_r, host_r, drawer_r);

    SetNextWindowPos(ImTrunc(drawer_rect.Min), ImGuiCond_Always);
    SetNextWindowSize(ImTrunc(drawer_rect.GetSize()), ImGuiCond_Always);
    SetNextWindowGlass(false); // Solid content sheet matching 3.jpg/5.jpg/6.jpg (header & floating bars use Liquid Glass!)

    PushStyleColor(ImGuiCol_WindowBg, style.Colors[ImGuiCol_WindowBg]);
    PushStyleVar(ImGuiStyleVar_WindowRounding, drawer_r);
    PushStyleVar(ImGuiStyleVar_WindowBorderSize, 0.0f);
    PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(16.0f, 14.0f));

    g.Fx.NextFloatingForceViewport = (host == NULL);
    g.Fx.HasNextDrawerCorners = true;
    g.Fx.NextDrawerCorners = drawer_corners;
    ImGuiWindowFlags dflags = ImGuiWindowFlags_Drawer | ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize |
                              ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoSavedSettings;
    Begin(win_name, NULL, dflags);
    ImGuiWindow* dw = g.CurrentWindow;
    if (host != NULL)
    {
        dw->FloatingHostWindow = host;
        if (ImGuiWindow* hr = host->RootWindow)
            if (!hr->DC.FloatingOverlays.contains(dw))
                hr->DC.FloatingOverlays.push_back(dw);
    }

    ImGuiFxWindowState* st = FxGetOrCreateState(g.Fx.WindowStates, g.Fx.WindowMap, dw->ID, NULL);
    st->WindowID = dw->ID;
    st->IsDrawer = true;
    st->DrawerSide = side;
    st->DrawerFlags = flags;
    st->DrawerHostID = host ? host->ID : 0u;
    st->DrawerExtent = ext;
    st->DrawerClipRect = clip_bounds;
    st->HasDrawerCornerRadii = true;
    st->DrawerCornerRadii = drawer_corners;
    st->LastFrameTouched = g.FrameCount;
    if (!st->DrawerHasPrevOpen || !st->DrawerPrevOpen)
    {
        // Reopening: check if a closing drawer snapshot is still sliding out and bridge smoothly!
        st->DrawerOpenVal = 0.0f;
        st->DrawerOpenVel = 0.0f;
        st->DrawerDragOffset = 0.0f;
        st->DrawerDragging = false;
        for (int ci = g.Fx.ClosingWindows.Size - 1; ci >= 0; ci--)
        {
            if (g.Fx.ClosingWindows[ci]->WindowID == dw->ID && g.Fx.ClosingWindows[ci]->IsDrawer)
            {
                st->DrawerOpenVal = g.Fx.ClosingWindows[ci]->ProgressVal;
                st->DrawerOpenVel = g.Fx.ClosingWindows[ci]->ProgressVel;
                IM_DELETE(g.Fx.ClosingWindows[ci]);
                g.Fx.ClosingWindows.erase(g.Fx.ClosingWindows.Data + ci);
                break;
            }
        }
        st->DrawerHasPrevOpen = true;
        st->DrawerPrevOpen = true;
    }

    // Process floating header close orb ('X') & Swipe-to-Dismiss FIRST (BEFORE body items!)
    // so scrolled body items sliding underneath the header can NEVER steal hover/clicks from the 'X' close orb!
    const float u = FxGetUiScale();
    const float header_h = (flags & ImGuiDrawerFlags_NoHeader) ? 0.0f : ImMax(g.FontSize + 44.0f * u, 62.0f * u);
    st->DrawerHeaderHeight = header_h;
    ImRect header_rect(dw->Pos.x, dw->Pos.y, dw->Pos.x + dw->Size.x, ImMin(dw->Pos.y + header_h, dw->Pos.y + dw->Size.y));
    ImRect close_bb(0.0f, 0.0f, 0.0f, 0.0f);
    bool close_hovered = false;
    bool close_held = false;
    if (header_h > 0.0f)
    {
        PushClipRect(clip_bounds.Min, clip_bounds.Max, false);
        if (p_open != NULL && (flags & ImGuiDrawerFlags_GlassCloseButton) != 0)
        {
            const float btn_d = 40.0f * u;
            const ImVec2 btn_min(header_rect.Min.x + 14.0f * u, header_rect.GetCenter().y - btn_d * 0.5f + 2.0f * u);
            close_bb = ImRect(btn_min, btn_min + ImVec2(btn_d, btn_d));
            const ImGuiID close_id = dw->GetID("##DrawerCloseOrb");
            if (ItemAdd(close_bb, close_id, NULL, ImGuiItemFlags_NoLiquid | ImGuiItemFlags_NoColorTransition))
            {
                const bool clicked = ButtonBehavior(close_bb, close_id, &close_hovered, &close_held);
                if (clicked)
                    *p_open = false;
            }
        }
        if ((flags & ImGuiDrawerFlags_SwipeToDismiss) != 0 && p_open != NULL)
        {
            const bool mouse_on_header = header_rect.Contains(g.IO.MousePos) && !close_bb.Contains(g.IO.MousePos)
                && !close_hovered && !close_held && (g.ActiveId == 0)
                && (g.HoveredWindow != NULL && g.HoveredWindow->RootWindow == dw);
            if (!st->DrawerDragging && mouse_on_header && IsMouseClicked(0))
            {
                st->DrawerDragging = true;
                st->DrawerDragStartMouse = g.IO.MousePos;
                st->DrawerDragStartOffset = st->DrawerDragOffset;
            }
            if (st->DrawerDragging)
            {
                if (g.IO.MouseDown[0])
                {
                    float delta = 0.0f;
                    if (side == ImGuiDrawerSide_Bottom)      delta = g.IO.MousePos.y - st->DrawerDragStartMouse.y;
                    else if (side == ImGuiDrawerSide_Top)    delta = st->DrawerDragStartMouse.y - g.IO.MousePos.y;
                    else if (side == ImGuiDrawerSide_Left)   delta = st->DrawerDragStartMouse.x - g.IO.MousePos.x;
                    else                                     delta = g.IO.MousePos.x - st->DrawerDragStartMouse.x;
                    const float raw = st->DrawerDragStartOffset + delta;
                    const float max_pull_in = ImClamp((avail_axis - ext) * 0.35f, 0.0f, 12.0f);
                    st->DrawerDragOffset = (raw >= 0.0f)
                        ? ImMin(raw, ext + 24.0f)
                        : (max_pull_in > 0.5f ? (-max_pull_in * tanhf(-raw / ImMax(max_pull_in * 2.5f, 12.0f))) : 0.0f);
                }
                else
                {
                    st->DrawerDragging = false;
                    if (st->DrawerDragOffset > ImMax(st->DrawerExtent * 0.28f, 64.0f))
                        *p_open = false;
                }
            }
        }
        PopClipRect();

        // Reserve top space inside the scrollable body so initial content begins cleanly below the floating gradient header,
        // then scrolls smoothly FULL-BLEED BEHIND the frosted gradient header as the user scrolls down (exact 6.jpg behavior)!
        Dummy(ImVec2(0.0f, ImMax(header_h - style.WindowPadding.y, 0.0f)));
    }

    // Press Esc to close focused drawer
    if (p_open != NULL && IsKeyPressed(ImGuiKey_Escape) && (IsWindowFocused(ImGuiFocusedFlags_RootAndChildWindows) || host == NULL))
        *p_open = false;

    ImGuiFxDrawerEntry entry;
    entry.DrawerWindow = dw;
    entry.HostWindow = host;
    entry.POpen = p_open;
    entry.Side = side;
    entry.Flags = flags;
    entry.HeaderHeight = header_h;
    entry.HeaderGradTop = header_grad_top;
    entry.HeaderGradBottom = header_grad_bottom;
    entry.DrawerRect = drawer_rect;
    entry.ClipBounds = clip_bounds;
    entry.HeaderRect = header_rect;
    entry.CloseBB = close_bb;
    entry.CloseHovered = close_hovered;
    entry.CloseHeld = close_held;
    entry.StylePushed = true;
    const char* title_end = name ? FindRenderedTextEnd(name) : NULL;
    const int title_len = (name && title_end) ? ImMin((int)(title_end - name), (int)sizeof(entry.Title) - 1) : 0;
    if (title_len > 0) memcpy(entry.Title, name, (size_t)title_len);
    entry.Title[title_len] = '\0';
    g.Fx.DrawerStack.push_back(entry);
    return true;
}

void ImGui::EndDrawer()
{
    ImGuiContext& g = *GImGui;
    IM_ASSERT_USER_ERROR_RET(g.Fx.DrawerStack.Size > 0, "Calling EndDrawer() without matching BeginDrawer()!");
    const ImGuiFxDrawerEntry entry = g.Fx.DrawerStack.back();
    g.Fx.DrawerStack.pop_back();

    ImGuiWindow* dw = entry.DrawerWindow;
    const ImGuiStyle& style = g.Style;
    if (dw != NULL && !dw->SkipRefresh && entry.HeaderHeight > 0.0f)
    {
        // Flush any pending item + overscroll BEFORE drawing the floating frosted gradient header ON TOP of scrolled body!
        FxItemFlush(dw);
        FxApplyWindowOverscroll(dw);

        ImDrawList* dl = dw->DrawList;
        const ImRect header_rect = entry.HeaderRect;
        const bool is_light = FxColorLuma(GetColorU32(ImGuiCol_WindowBg)) > 0.62f;

        // Strictly clip header & close orb inside host/container bounds (NEVER spilling outside host window!)
        PushClipRect(entry.ClipBounds.Min, entry.ClipBounds.Max, false);

        ImDrawFlags round_flags = ImDrawFlags_RoundTop;
        if (entry.Side == ImGuiDrawerSide_Top)         round_flags = ImDrawFlags_RoundBottom;
        else if (entry.Side == ImGuiDrawerSide_Left)   round_flags = ImDrawFlags_RoundTopRight;
        else if (entry.Side == ImGuiDrawerSide_Right)  round_flags = ImDrawFlags_RoundTopLeft;

        // 1. Floating Progressive Gradient-Blur Header Mask (exact 6.jpg: smooth multi-band Gaussian blur fade + color scrim!)
        if ((entry.Flags & ImGuiDrawerFlags_GradientHeader) != 0)
        {
            ImGuiTitleBarGradient grad;
            grad.Enabled = true;
            grad.FloatingOverContent = true;
            grad.Horizontal = false;
            grad.GlassBlur = 6.5f;
            grad.HeaderHeight = entry.HeaderHeight;
            const ImU32 bg = GetColorU32(ImGuiCol_WindowBg);
            grad.ColTop = (entry.HeaderGradTop != 0) ? entry.HeaderGradTop
                : ((bg & ~IM_COL32_A_MASK) | ((ImU32)(int)(236.0f * style.Alpha) << IM_COL32_A_SHIFT));
            grad.ColBottom = (entry.HeaderGradBottom != 0) ? entry.HeaderGradBottom : (bg & ~IM_COL32_A_MASK);
            FxRenderFloatingGradientHeader(dw, header_rect, grad, dw->WindowRounding, round_flags);
        }

        // Subtle drag handle pill on the open edge of Top / Bottom drawers
        if ((entry.Side == ImGuiDrawerSide_Bottom || entry.Side == ImGuiDrawerSide_Top) && (entry.Flags & ImGuiDrawerFlags_SwipeToDismiss) != 0)
        {
            const float handle_w = 38.0f, handle_h = 4.0f;
            const float hx = header_rect.GetCenter().x - handle_w * 0.5f;
            const float hy = (entry.Side == ImGuiDrawerSide_Bottom) ? (header_rect.Min.y + 6.0f) : (dw->Pos.y + dw->Size.y - handle_h - 6.0f);
            const ImU32 hcol = is_light ? IM_COL32(15, 23, 42, (int)(44.0f * style.Alpha)) : IM_COL32(255, 255, 255, (int)(52.0f * style.Alpha));
            dl->AddRectFilled(ImVec2(hx, hy), ImVec2(hx + handle_w, hy + handle_h), hcol, handle_h * 0.5f);
        }

        // 2. Floating Spherical Liquid Glass 'X' Close Button ON TOP (input already claimed in BeginDrawer()!)
        if (entry.POpen != NULL && (entry.Flags & ImGuiDrawerFlags_GlassCloseButton) != 0 && entry.CloseBB.GetWidth() > 1.0f)
        {
            const ImRect& close_bb = entry.CloseBB;
            const ImGuiID close_id = dw->GetID("##DrawerCloseOrb");
            const ImVec2 c = close_bb.GetCenter();
            ImVec2 drag_pos(0.0f, 0.0f);
            float press_v = 0.0f, hover_v = 0.0f;
            FxStepDropletLiquidState(close_id, c, entry.CloseHovered, entry.CloseHeld, &hover_v, &press_v, &drag_pos);
            const float r = close_bb.GetWidth() * 0.5f;
            const int v0 = dl->VtxBuffer.Size;
            const int c0 = (dl->CmdBuffer.Size > 0 && dl->CmdBuffer.back().ElemCount == 0 && dl->CmdBuffer.back().UserCallback == NULL)
                ? (dl->CmdBuffer.Size - 1) : dl->CmdBuffer.Size;

            if (style.GlassEnabled)
                dl->AddShadowRect(close_bb.Min, close_bb.Max, IM_COL32(0, 0, 0, (int)((is_light ? 0.14f : 0.34f) * style.Alpha * 255.0f)), 9.0f + 3.0f * press_v, ImVec2(0.0f, 3.0f + 1.5f * press_v), r, ImDrawFlags_RoundAll);

            if (style.GlassEnabled && (g.IO.BackendFlags & ImGuiBackendFlags_RendererHasLiquidGlass) != 0)
            {
                ImGuiLiquidGlassParams lp;
                lp.RectMin = close_bb.Min;
                lp.RectMax = close_bb.Max;
                lp.CornerRadii = ImVec4(r, r, r, r);
                lp.CornerSmoothing = style.CornerSmoothing;
                lp.BlurRadius = 1.6f;
                lp.RefractionHeight = 7.5f;
                lp.RefractionAmount = 14.5f + 4.0f * press_v;
                lp.DepthEffect = 0.14f;
                lp.ChromaticAberration = 0.46f;
                lp.Saturation = 1.40f;
                lp.LuminanceMapIntensity = is_light ? 0.08f : 0.05f;
                lp.Brightness = is_light ? 0.02f : (0.05f + 0.04f * press_v);
                lp.HighlightAngle = style.GlassHighlightAngle;
                lp.HighlightFalloff = 1.90f;
                lp.RimAlpha = (is_light ? 0.68f : 0.74f) + 0.10f * press_v;
                lp.InnerShadowAlpha = is_light ? 0.10f : 0.09f;
                lp.TintColor = is_light ? ImVec4(1.0f, 1.0f, 1.0f, 0.44f) : ImVec4(0.18f, 0.19f, 0.22f, 0.34f);
                lp.Opacity = style.Alpha;
                dl->AddLiquidGlass(lp);
            }
            else
            {
                dl->AddRectFilled(close_bb.Min, close_bb.Max, GetColorU32(ImGuiCol_PopupBg), r, ImDrawFlags_RoundAll);
                FxDrawGlassHighlightAndSheen(dl, close_bb.Min, close_bb.Max, r, 0.60f * style.Alpha, 0.08f * style.Alpha, style.GlassHighlightAngle, is_light, ImDrawFlags_RoundAll);
            }

            if ((hover_v > 0.02f || press_v > 0.02f) && IsMousePosValid(&g.IO.MousePos))
                FxDrawCursorLightScatter(dl, close_bb, g.IO.MousePos, ImMax(hover_v * 0.7f, press_v * 1.0f) * style.Alpha, r, is_light);

            const int v_icon = dl->VtxBuffer.Size;
            const float arm = 6.2f;
            const ImU32 x_col = GetColorU32(ImGuiCol_CheckboxSelectedBg);
            dl->AddLine(ImVec2(c.x - arm, c.y - arm), ImVec2(c.x + arm, c.y + arm), x_col, 2.5f);
            dl->AddLine(ImVec2(c.x + arm, c.y - arm), ImVec2(c.x - arm, c.y + arm), x_col, 2.5f);

            if (fabsf(press_v) > 0.004f || hover_v > 0.004f || fabsf(drag_pos.x) > 0.05f || fabsf(drag_pos.y) > 0.05f)
            {
                const float max_shift = 6.0f;
                const ImVec2 shift(max_shift * tanhf((0.15f * drag_pos.x) / max_shift), max_shift * tanhf((0.15f * drag_pos.y) / max_shift));
                const float base_sc = 1.0f + 0.04f * hover_v + 0.10f * press_v;
                const ImDrawTransform bg_xf = FxMakeDirectionalDropletTransform(c, shift, base_sc, drag_pos, 0.18f, 0.36f, 44.0f);
                dl->TransformVertices(v0, v_icon, bg_xf);
                ImDrawFx bg_fx; bg_fx.Transform = bg_xf;
                FxApplyFxToLiquidGlassCallbacks(dl, c0, bg_fx);
                const float iso_sc = 1.0f + 0.04f * hover_v + 0.08f * press_v;
                dl->TransformVertices(v_icon, dl->VtxBuffer.Size, ImDrawTransform::Translate(shift) * ImDrawTransform::Scale(ImVec2(iso_sc, iso_sc), c));
            }
        }

        // 3. Centered crisp Drawer Title
        if (entry.Title[0] != '\0')
        {
            const ImVec2 tsz = CalcTextSize(entry.Title);
            const ImVec2 tp(ImTrunc(header_rect.GetCenter().x - tsz.x * 0.5f), ImTrunc(header_rect.GetCenter().y - tsz.y * 0.5f + 2.0f));
            dl->AddText(tp, GetColorU32(ImGuiCol_Text), entry.Title);
        }

        PopClipRect();
    }

    End();
    if (entry.StylePushed)
    {
        PopStyleVar(3);
        PopStyleColor();
    }
}

// Strict 3-tier ordering for host-attached & viewport overlays:
// Tier 0 = regular floating overlays (FAB '+', glass pill bars), Tier 1 = drawer scrims, Tier 2 = drawers.
int ImGui::FxGetFloatingOverlayTier(ImGuiWindow* window)
{
    if (window == NULL)
        return 0;
    ImGuiContext& g = *GImGui;
    ImGuiFxWindowState* st = FxFindState(g.Fx.WindowStates, g.Fx.WindowMap, window->ID);
    if ((window->Flags & ImGuiWindowFlags_Drawer) != 0 || (st != NULL && st->IsDrawer))
        return 2;
    if (st != NULL && st->IsDrawerScrim)
        return 1;
    return 0;
}

// Keep every active floating overlay window strictly on top of its host window & host's children
// (and viewport overlays on top of regular windows, below popups/tooltips) for BOTH rendering and hit-testing!
void ImGui::FxSortFloatingOverlayWindows()
{
    ImGuiContext& g = *GImGui;
    if (g.Windows.Size <= 1)
        return;

    ImVector<ImGuiWindow*> host_overlays;
    ImVector<ImGuiID>      host_overlay_hosts;
    ImVector<ImGuiWindow*> viewport_overlays;

    for (int i = 0; i < g.Windows.Size; i++)
    {
        ImGuiWindow* w = g.Windows[i];
        // Check Active || WasActive so FxSortFloatingOverlayWindows() works identically both in NewFrame() (before Begin()) and in EndFrame()!
        if (!w->Active && !w->WasActive)
            continue;
        ImGuiFxWindowState* st = FxFindState(g.Fx.WindowStates, g.Fx.WindowMap, w->ID);
        const bool is_core_floating = ((w->Flags & ImGuiWindowFlags_FloatingOverlay) != 0) || ((w->Flags & ImGuiWindowFlags_Drawer) != 0);
        const bool is_fx_floating = (st != NULL && (st->IsFloatingOverlay || st->IsDrawer) && st->LastFrameTouched >= g.FrameCount - 1);
        if (!is_core_floating && !is_fx_floating)
            continue;
        ImGuiID host_id = (w->FloatingHostWindow != NULL) ? w->FloatingHostWindow->ID : (st ? (st->IsDrawer ? st->DrawerHostID : st->FloatingHostWindowID) : 0u);
        if (host_id != 0u)
        {
            host_overlays.push_back(w);
            host_overlay_hosts.push_back(host_id);
        }
        else
        {
            viewport_overlays.push_back(w);
        }
    }

    if (host_overlays.Size == 0 && viewport_overlays.Size == 0)
        return;

    auto is_extracted = [&](ImGuiWindow* w) -> bool
    {
        for (int i = 0; i < host_overlays.Size; i++) if (host_overlays[i] == w) return true;
        for (int i = 0; i < viewport_overlays.Size; i++) if (viewport_overlays[i] == w) return true;
        return false;
    };

    ImVector<ImGuiWindow*> sorted;
    sorted.reserve(g.Windows.Size);
    ImVector<char> host_placed;
    host_placed.resize(host_overlays.Size, 0);

    // Helper: recursively emit any host_overlays attached to 'owner_root' right after it in strict 3-tier order
    // (0=regular floating overlays -> 1=drawer scrims -> 2=drawers; supports FloatingOverlay nested inside Drawer!)
    auto emit_children_for_root = [&](ImVector<ImGuiWindow*>& output, ImGuiWindow* owner_root, auto&& self_ref) -> void
    {
        // Child-hosted controls sit under the root scrollbar. Root-hosted controls sit above it.
        for (int pass = 0; pass < 4; pass++)
        {
            for (int k = 0; k < host_overlays.Size; k++)
            {
                if (host_placed[k])
                    continue;
                ImGuiWindow* host_w = FindWindowByID(host_overlay_hosts[k]);
                if (host_w == NULL || host_w->RootWindow != owner_root)
                    continue;
                const int tier = FxGetFloatingOverlayTier(host_overlays[k]);
                if (pass != ((tier == 0 && host_w != owner_root) ? 0 : tier + 1))
                    continue;
                output.push_back(host_overlays[k]);
                host_placed[k] = 1;
                self_ref(output, host_overlays[k], self_ref);
            }
        }
    };

    // 1. Rebuild window list, injecting each host-attached overlay/drawer strictly after the LAST active/was-active
    //    window of its host root subtree! (CRITICAL: ignore inactive orphan child windows from other tabs that may sit
    //    earlier in g.Windows after FocusWindow() moves the host root forward — otherwise overlays get buried behind host!)
    for (int i = 0; i < g.Windows.Size; i++)
    {
        ImGuiWindow* w = g.Windows[i];
        if (is_extracted(w))
            continue;
        sorted.push_back(w);

        if (!w->Active && !w->WasActive)
            continue;
        ImGuiWindow* cur_root = w->RootWindow;
        if (cur_root == NULL)
            continue;
        bool has_later_in_root = false;
        for (int j = i + 1; j < g.Windows.Size; j++)
        {
            ImGuiWindow* nw = g.Windows[j];
            if (is_extracted(nw) || (!nw->Active && !nw->WasActive))
                continue;
            if (nw->RootWindow == cur_root)
            {
                has_later_in_root = true;
                break;
            }
        }
        if (!has_later_in_root)
            emit_children_for_root(sorted, cur_root, emit_children_for_root);
    }

    // 2. Insert viewport-attached floating overlays & drawers right before the first active Popup/Tooltip (above regular windows)
    //    in strict 3-tier order (0=viewport floating overlays -> 1=viewport drawer scrims -> 2=viewport drawers)
    if (viewport_overlays.Size > 0)
    {
        int insert_pos = sorted.Size;
        for (int i = 0; i < sorted.Size; i++)
        {
            if ((sorted[i]->Active || sorted[i]->WasActive) && (sorted[i]->Flags & (ImGuiWindowFlags_Popup | ImGuiWindowFlags_Tooltip)) != 0)
            {
                insert_pos = i;
                break;
            }
        }
        ImVector<ImGuiWindow*> final_list;
        final_list.reserve(g.Windows.Size);
        for (int i = 0; i < insert_pos; i++) final_list.push_back(sorted[i]);
        for (int tier = 0; tier <= 2; tier++)
        {
            for (int i = 0; i < viewport_overlays.Size; i++)
            {
                if (FxGetFloatingOverlayTier(viewport_overlays[i]) != tier)
                    continue;
                final_list.push_back(viewport_overlays[i]);
                emit_children_for_root(final_list, viewport_overlays[i], emit_children_for_root);
            }
        }
        for (int i = insert_pos; i < sorted.Size; i++) final_list.push_back(sorted[i]);
        sorted.swap(final_list);
    }

    // Any remaining unplaced host overlays (e.g. if host became inactive mid-frame)
    for (int k = 0; k < host_overlays.Size; k++)
        if (!host_placed[k])
            sorted.push_back(host_overlays[k]);

    IM_ASSERT(sorted.Size == g.Windows.Size);
    g.Windows.swap(sorted);
}

//-----------------------------------------------------------------------------
// [SECTION] Core Liquid Adhesion / Metaball Merging Group (C2 Smooth-Min Fusion)
//-----------------------------------------------------------------------------

void ImGui::BeginLiquidAdhesion(float smoothness_px, ImGuiLiquidAdhesionFlags flags)
{
    ImGuiContext& g = *GImGui;
    ImGuiWindow* window = GetCurrentWindow();
    if (window == NULL || window->DrawList == NULL)
        return;

    FxItemFlush(window);

    ImDrawList* dl = window->DrawList;
    ImGuiFxAdhesionGroup grp;
    grp.Window = window;
    grp.Smoothness = ImClamp(smoothness_px, 0.0f, 64.0f);
    grp.Flags = flags;
    grp.ShapeCount = 0;
    grp.UsedSplitter = false;

    // Split DrawList into Channel 0 (fused metaball background) and Channel 1 (crisp text/icons/light-scatter on top!)
    if (dl->_Splitter._Count == 1)
    {
        dl->ChannelsSplit(2);
        dl->ChannelsSetCurrent(1);
        grp.UsedSplitter = true;
    }
    g.Fx.AdhesionStack.push_back(grp);
}

void ImGui::LiquidAdhesionAddShape(const ImVec2& rect_min, const ImVec2& rect_max, float rounding, const ImVec4& tint_col)
{
    ImGuiContext& g = *GImGui;
    if (g.Fx.AdhesionStack.Size <= 0)
        return;
    ImGuiFxAdhesionGroup& grp = g.Fx.AdhesionStack.back();
    if (grp.ShapeCount >= 8)
        return;
    const float w = rect_max.x - rect_min.x;
    const float h = rect_max.y - rect_min.y;
    if (w < 1.0f || h < 1.0f)
        return;
    ImGuiFxAdhesionShape& sh = grp.Shapes[grp.ShapeCount++];
    sh.Rect = ImRect(rect_min, rect_max);
    sh.Rounding = (rounding < 0.0f) ? (ImMin(w, h) * 0.5f) : ImMin(rounding, ImMin(w, h) * 0.5f);
    sh.TintColor = tint_col;
}

bool ImGui::FxCaptureAdhesionFrame(ImGuiWindow* window, const ImVec2& p_min, const ImVec2& p_max, ImU32 fill_col, float rounding)
{
    ImGuiContext& g = *GImGui;
    if (window == NULL || g.Fx.AdhesionStack.Size <= 0)
        return false;
    ImGuiFxAdhesionGroup& grp = g.Fx.AdhesionStack.back();
    if (grp.Window != window || (grp.Flags & ImGuiLiquidAdhesionFlags_AutoCapture) == 0 || grp.ShapeCount >= 8)
        return false;

    const bool is_light = FxColorLuma(GetColorU32(ImGuiCol_WindowBg)) > 0.62f;
    const bool is_solid = (grp.Flags & ImGuiLiquidAdhesionFlags_SolidSurface) != 0;
    const ImVec4 bg = ColorConvertU32ToFloat4(GetColorU32(ImGuiCol_WindowBg));
    const ImVec4 fv = ColorConvertU32ToFloat4(fill_col);
    const float fa = FxClamp01(fv.w);
    // Composite low-alpha Glasense FrameBg/Button washes over WindowBg FIRST so Dark neutral pills never turn white and Light pills never turn black!
    const ImVec4 comp(ImLerp(bg.x, fv.x, fa), ImLerp(bg.y, fv.y, fa), ImLerp(bg.z, fv.z, fa), 1.0f);
    const float cmax = ImMax(comp.x, ImMax(comp.y, comp.z));
    const float cmin = ImMin(comp.x, ImMin(comp.y, comp.z));
    const float sat = (cmax > 1e-4f) ? ((cmax - cmin) / cmax) : 0.0f;

    ImVec4 tint;
    if (is_solid)
    {
        if (sat < 0.22f)
        {
            if (is_light)
            {
                // Crisp elevated cool-platinum search/pill surface over Light WindowBg (clean contrast + readable text + white Fresnel rim)
                tint = ImVec4(ImClamp(comp.x, 0.0f, 1.0f), ImClamp(comp.y, 0.0f, 1.0f), ImClamp(comp.z, 0.0f, 1.0f), 0.90f);
            }
            else
            {
                // Sleek elevated smoky charcoal pill surface matching dark Search + Cancel adhesion reference!
                const float dark_fa = fa * 0.78f;
                tint = ImVec4(
                    ImClamp(ImLerp(bg.x, fv.x, dark_fa), 0.0f, 1.0f),
                    ImClamp(ImLerp(bg.y, fv.y, dark_fa), 0.0f, 1.0f),
                    ImClamp(ImLerp(bg.z, fv.z, dark_fa), 0.0f, 1.0f),
                    0.88f);
            }
        }
        else
        {
            tint = ImVec4(comp.x, comp.y, comp.z, ImClamp(ImMax(fa, 0.82f), 0.82f, 0.92f));
        }
    }
    else
    {
        if (fa > 0.35f && sat > 0.25f)
            tint = ImVec4(fv.x, fv.y, fv.z, ImClamp(fa * 0.76f, 0.56f, 0.88f));
        else
            tint = is_light
                ? ImVec4(1.0f, 1.0f, 1.0f, 0.46f)
                : ImVec4(0.16f, 0.17f, 0.20f, 0.40f);
    }

    const int idx = grp.ShapeCount;
    LiquidAdhesionAddShape(p_min, p_max, rounding, tint);
    if (grp.ShapeCount > idx && window->DC.FxItemTracker.Active)
        window->DC.FxItemTracker.AdhesionShapeIdx = idx;
    return true;
}

static void FxDrawCpuMetaballBridge(ImDrawList* dl, const ImGuiFxAdhesionShape& a, const ImGuiFxAdhesionShape& b, float k_cubic, ImU32 col_a, ImU32 col_b)
{
    const ImVec2 ca = a.Rect.GetCenter();
    const ImVec2 cb = b.Rect.GetCenter();
    const float dx = cb.x - ca.x;
    const float dy = cb.y - ca.y;
    const float thresh = k_cubic / 3.0f;
    if (thresh <= 1.0f)
        return;

    // Horizontal neighboring pair (most common: Search+Cancel, [Copy][Save][Share] pill row!)
    if (fabsf(dx) >= fabsf(dy) && fabsf(dy) < ImMin(a.Rect.GetHeight(), b.Rect.GetHeight()) * 0.55f)
    {
        const ImGuiFxAdhesionShape& L = (ca.x <= cb.x) ? a : b;
        const ImGuiFxAdhesionShape& R = (ca.x <= cb.x) ? b : a;
        const ImU32 cL = (ca.x <= cb.x) ? col_a : col_b;
        const ImU32 cR = (ca.x <= cb.x) ? col_b : col_a;
        const float gap = R.Rect.Min.x - L.Rect.Max.x;
        if (gap >= thresh || gap < -ImMin(L.Rect.GetWidth(), R.Rect.GetWidth()) * 0.5f)
            return;

        const float bridge_t = FxClamp01(1.0f - ImMax(gap, 0.0f) / thresh);
        const float x0 = L.Rect.Max.x - ImMin(L.Rounding * 0.72f, L.Rect.GetWidth() * 0.35f);
        const float x1 = R.Rect.Min.x + ImMin(R.Rounding * 0.72f, R.Rect.GetWidth() * 0.35f);
        const float yc = 0.5f * (L.Rect.GetCenter().y + R.Rect.GetCenter().y);
        const float end_hh = 0.48f * ImMin(L.Rect.GetHeight(), R.Rect.GetHeight());
        const float neck_hh = end_hh * (0.20f + 0.68f * sqrtf(bridge_t));
        const ImVec4 fL = ImGui::ColorConvertU32ToFloat4(cL);
        const ImVec4 fR = ImGui::ColorConvertU32ToFloat4(cR);
        const int segs = 12;
        for (int s = 0; s < segs; s++)
        {
            const float u0 = (float)s / (float)segs;
            const float u1 = (float)(s + 1) / (float)segs;
            const float xs0 = ImLerp(x0, x1, u0);
            const float xs1 = ImLerp(x0, x1, u1);
            const float p0 = 2.0f * u0 - 1.0f;
            const float p1 = 2.0f * u1 - 1.0f;
            const float hh0 = ImLerp(neck_hh, end_hh, p0 * p0);
            const float hh1 = ImLerp(neck_hh, end_hh, p1 * p1);
            const ImU32 cs0 = ImGui::ColorConvertFloat4ToU32(ImVec4(ImLerp(fL.x, fR.x, u0), ImLerp(fL.y, fR.y, u0), ImLerp(fL.z, fR.z, u0), ImLerp(fL.w, fR.w, u0)));
            dl->AddQuadFilled(ImVec2(xs0, yc - hh0), ImVec2(xs1, yc - hh1), ImVec2(xs1, yc + hh1), ImVec2(xs0, yc + hh0), cs0);
        }
    }
}

void ImGui::EndLiquidAdhesion()
{
    ImGuiContext& g = *GImGui;
    IM_ASSERT_USER_ERROR_RET(g.Fx.AdhesionStack.Size > 0, "Calling EndLiquidAdhesion() without matching BeginLiquidAdhesion()!");
    const ImGuiFxAdhesionGroup grp = g.Fx.AdhesionStack.back();

    ImGuiWindow* window = grp.Window;
    if (window != NULL)
        FxItemFlush(window); // Finalize last captured widget's live transform into grp.Shapes!

    // Re-read after FxItemFlush updated the final shape's live transform, then pop!
    const ImGuiFxAdhesionGroup final_grp = g.Fx.AdhesionStack.back();
    g.Fx.AdhesionStack.pop_back();

    if (window == NULL || window->DrawList == NULL)
        return;

    ImDrawList* dl = window->DrawList;
    if (final_grp.UsedSplitter)
        dl->ChannelsSetCurrent(0); // Emit unified metaball surface strictly BEHIND Channel 1 text/icons!

    if (final_grp.ShapeCount > 0)
    {
        const ImGuiStyle& style = g.Style;
        const bool is_light = FxColorLuma(GetColorU32(ImGuiCol_WindowBg)) > 0.62f;
        const bool is_solid = (final_grp.Flags & ImGuiLiquidAdhesionFlags_SolidSurface) != 0;
        const float k_cubic = final_grp.Smoothness * 2.2f;

        // Compute tight union bounds padded enough for metaball fillets & soft edges
        ImRect ubb = final_grp.Shapes[0].Rect;
        for (int i = 1; i < final_grp.ShapeCount; i++)
            ubb.Add(final_grp.Shapes[i].Rect);
        const float pad = ImMax(final_grp.Smoothness * 0.45f, 8.0f);
        ubb.Expand(pad);

        // Soft grounding ambient shadow beneath each participating control
        if (style.GlassEnabled)
        {
            const float sh_a = (is_light ? 0.14f : 0.32f) * style.Alpha;
            const ImU32 sh_col = IM_COL32(0, 0, 0, (int)(FxClamp01(sh_a) * 255.0f + 0.5f));
            for (int i = 0; i < final_grp.ShapeCount; i++)
                dl->AddShadowRect(final_grp.Shapes[i].Rect.Min, final_grp.Shapes[i].Rect.Max, sh_col, 10.0f, ImVec2(0.0f, 4.0f), final_grp.Shapes[i].Rounding, ImDrawFlags_RoundAll);
        }

        const bool use_gpu_glass = style.GlassEnabled && ((g.IO.BackendFlags & ImGuiBackendFlags_RendererHasLiquidGlass) != 0);
        if (use_gpu_glass)
        {
            const ImVec2 uc = ubb.GetCenter();
            ImGuiLiquidGlassParams lp;
            lp.RectMin = ubb.Min;
            lp.RectMax = ubb.Max;
            lp.CornerRadii = ImVec4(18.0f, 18.0f, 18.0f, 18.0f);
            lp.CornerSmoothing = style.CornerSmoothing;
            lp.BlurRadius = is_solid ? 2.2f : 2.2f;
            lp.RefractionHeight = is_solid ? 6.0f : 7.8f;
            lp.RefractionAmount = is_solid ? 9.5f : 14.5f;
            lp.DepthEffect = 0.0f; // Pure surface-normal optics across merged metaball silhouette!
            lp.ChromaticAberration = is_solid ? 0.24f : 0.44f;
            lp.Saturation = is_solid ? 1.22f : 1.38f;
            lp.LuminanceMapIntensity = is_light ? 0.07f : 0.04f;
            lp.Brightness = is_light ? 0.015f : (is_solid ? 0.025f : 0.045f);
            lp.HighlightAngle = style.GlassHighlightAngle;
            lp.HighlightFalloff = 1.95f;
            lp.RimAlpha = is_solid ? (is_light ? 0.56f : 0.52f) : (is_light ? 0.68f : 0.74f);
            lp.InnerShadowAlpha = is_solid ? 0.14f : 0.10f;
            lp.Opacity = style.Alpha;
            lp.ShapeCount = final_grp.ShapeCount;
            lp.MetaballSmoothness = k_cubic;

            const ImVec4 def_tint = is_solid
                ? (is_light ? ImVec4(0.96f, 0.97f, 0.99f, 0.88f) : ImVec4(0.14f, 0.15f, 0.17f, 0.88f))
                : (is_light ? ImVec4(1.0f, 1.0f, 1.0f, 0.44f)     : ImVec4(0.14f, 0.15f, 0.18f, 0.36f));
            lp.TintColor = def_tint;

            for (int i = 0; i < final_grp.ShapeCount; i++)
            {
                const ImRect& sr = final_grp.Shapes[i].Rect;
                const ImVec2 sc = sr.GetCenter();
                const ImVec2 sh = sr.GetSize() * 0.5f;
                lp.Shapes[i] = ImVec4(sc.x - uc.x, sc.y - uc.y, sh.x, sh.y);
                lp.ShapeRadii[i] = ImVec4(final_grp.Shapes[i].Rounding, 0.0f, 0.0f, 0.0f);
                lp.ShapeTints[i] = (final_grp.Shapes[i].TintColor.w >= 0.0f) ? final_grp.Shapes[i].TintColor : def_tint;
            }
            dl->AddLiquidGlass(lp);
        }
        else
        {
            // Legacy CPU fallback: smooth concave metaball fillet bridges + continuous-corner pills!
            const ImVec4 def_tint = is_light ? ImVec4(0.96f, 0.97f, 0.99f, 0.92f) : ImVec4(0.16f, 0.17f, 0.20f, 0.92f);
            ImU32 cols[8];
            for (int i = 0; i < final_grp.ShapeCount; i++)
            {
                ImVec4 t = (final_grp.Shapes[i].TintColor.w >= 0.0f) ? final_grp.Shapes[i].TintColor : def_tint;
                t.w = ImClamp(ImMax(t.w, 0.78f) * style.Alpha, 0.0f, 1.0f);
                cols[i] = ColorConvertFloat4ToU32(t);
            }
            for (int i = 0; i < final_grp.ShapeCount; i++)
                for (int j = i + 1; j < final_grp.ShapeCount; j++)
                    FxDrawCpuMetaballBridge(dl, final_grp.Shapes[i], final_grp.Shapes[j], k_cubic, cols[i], cols[j]);
            for (int i = 0; i < final_grp.ShapeCount; i++)
                dl->AddRectFilled(final_grp.Shapes[i].Rect.Min, final_grp.Shapes[i].Rect.Max, cols[i], final_grp.Shapes[i].Rounding, ImDrawFlags_RoundAll);
        }
    }

    if (final_grp.UsedSplitter)
        dl->ChannelsMerge();
}

//-----------------------------------------------------------------------------
// [SECTION] iOS 26 / Twin Optical Liquid Glass Modal Prompt Windows & Helpers
//-----------------------------------------------------------------------------

void ImGui::SetNextModalHeader(const char* subtitle, ImGuiModalIcon icon, ImU32 icon_col)
{
    ImGuiContext& g = *GImGui;
    g.Fx.HasNextModalHeader = true;
    g.Fx.NextModalIcon = icon;
    g.Fx.NextModalIconCol = icon_col;
    if (subtitle != NULL && subtitle[0] != '\0')
        ImStrncpy(g.Fx.NextModalSubtitle, subtitle, IM_COUNTOF(g.Fx.NextModalSubtitle));
    else
        g.Fx.NextModalSubtitle[0] = '\0';
}

void ImGui::ModalIcon(ImGuiModalIcon icon, ImU32 col, float size)
{
    if (icon == ImGuiModalIcon_None)
        return;
    ImGuiContext& g = *GImGui;
    const ImGuiStyle& style = g.Style;
    ImGuiWindow* window = GetCurrentWindow();
    if (window == NULL || window->SkipItems)
        return;

    const float sz = ImMax(size, 18.0f);
    const float avail_w = ImMax(GetContentRegionAvail().x, sz);
    const ImVec2 start = window->DC.CursorPos;
    const ImVec2 center(ImTrunc(start.x + avail_w * 0.5f), ImTrunc(start.y + sz * 0.5f));
    ItemSize(ImVec2(sz, sz));

    const bool is_light = FxColorLuma(GetColorU32(ImGuiCol_WindowBg)) > 0.62f;
    ImU32 c = col;
    if (c == 0)
    {
        switch (icon)
        {
        case ImGuiModalIcon_Restart:  c = IM_COL32(216, 76, 18, 255); break;  // Warm burnt orange matching reference reboot alert
        case ImGuiModalIcon_Warning:  c = IM_COL32(238, 146, 16, 255); break;
        case ImGuiModalIcon_Error:
        case ImGuiModalIcon_Trash:    c = IM_COL32(230, 24, 34, 255); break;
        case ImGuiModalIcon_Success:  c = IM_COL32(18, 176, 108, 255); break;
        default:                      c = is_light ? IM_COL32(18, 102, 255, 255) : IM_COL32(64, 148, 255, 255); break;
        }
    }
    c = FxMulAlpha(c, style.Alpha);

    ImDrawList* dl = window->DrawList;
    const float r = sz * 0.36f;
    const float th = ImMax(2.2f, sz * 0.072f);

    if (icon == ImGuiModalIcon_Restart)
    {
        // Exact 285-deg open clockwise circular arrow starting at 12 o'clock with crisp counter-clockwise chevron tip!
        const float a_start = -IM_PI * 0.50f;
        const float a_end   =  IM_PI * 1.12f;
        dl->PathClear();
        dl->PathArcTo(center, r, a_start, a_end, 28);
        dl->PathStroke(c, ImDrawFlags_None, th);

        const ImVec2 tip(center.x - 0.5f, center.y - r);
        const float arm = sz * 0.165f;
        const ImVec2 chev[3] = {
            ImVec2(tip.x + arm * 1.05f, tip.y - arm * 0.90f),
            tip,
            ImVec2(tip.x + arm * 1.05f, tip.y + arm * 0.90f)
        };
        dl->AddPolyline(chev, 3, c, ImDrawFlags_None, th);
    }
    else if (icon == ImGuiModalIcon_Success)
    {
        dl->AddCircle(center, r, c, 32, th);
        const ImVec2 chk[3] = {
            ImVec2(center.x - r * 0.44f, center.y + r * 0.02f),
            ImVec2(center.x - r * 0.10f, center.y + r * 0.36f),
            ImVec2(center.x + r * 0.48f, center.y - r * 0.32f)
        };
        dl->AddPolyline(chk, 3, c, ImDrawFlags_None, th);
    }
    else if (icon == ImGuiModalIcon_Error)
    {
        dl->AddCircle(center, r, c, 32, th);
        const float arm = r * 0.42f;
        dl->AddLine(ImVec2(center.x - arm, center.y - arm), ImVec2(center.x + arm, center.y + arm), c, th);
        dl->AddLine(ImVec2(center.x + arm, center.y - arm), ImVec2(center.x - arm, center.y + arm), c, th);
    }
    else if (icon == ImGuiModalIcon_Warning)
    {
        const ImVec2 p0(center.x, center.y - r * 1.05f);
        const ImVec2 p1(center.x + r * 1.08f, center.y + r * 0.88f);
        const ImVec2 p2(center.x - r * 1.08f, center.y + r * 0.88f);
        dl->AddTriangle(p0, p1, p2, c, th);
        dl->AddLine(ImVec2(center.x, center.y - r * 0.36f), ImVec2(center.x, center.y + r * 0.24f), c, th);
        dl->AddCircleFilled(ImVec2(center.x, center.y + r * 0.56f), th * 0.62f, c, 12);
    }
    else if (icon == ImGuiModalIcon_Trash)
    {
        const float bw = r * 0.82f, bh = r * 0.92f;
        dl->AddLine(ImVec2(center.x - bw * 1.25f, center.y - bh * 0.65f), ImVec2(center.x + bw * 1.25f, center.y - bh * 0.65f), c, th);
        dl->AddRect(ImVec2(center.x - bw * 0.48f, center.y - bh * 1.02f), ImVec2(center.x + bw * 0.48f, center.y - bh * 0.65f), c, 2.0f, ImDrawFlags_RoundTop, th);
        dl->AddRect(ImVec2(center.x - bw, center.y - bh * 0.65f), ImVec2(center.x + bw, center.y + bh), c, 3.5f, ImDrawFlags_RoundBottom, th);
        dl->AddLine(ImVec2(center.x - bw * 0.34f, center.y - bh * 0.22f), ImVec2(center.x - bw * 0.34f, center.y + bh * 0.58f), c, th * 0.85f);
        dl->AddLine(ImVec2(center.x + bw * 0.34f, center.y - bh * 0.22f), ImVec2(center.x + bw * 0.34f, center.y + bh * 0.58f), c, th * 0.85f);
    }
    else if (icon == ImGuiModalIcon_Question)
    {
        dl->AddCircle(center, r, c, 32, th);
        dl->PathClear();
        dl->PathArcTo(ImVec2(center.x, center.y - r * 0.20f), r * 0.28f, -IM_PI * 0.95f, IM_PI * 0.35f, 14);
        dl->PathStroke(c, ImDrawFlags_None, th * 0.92f);
        dl->AddLine(ImVec2(center.x, center.y + r * 0.06f), ImVec2(center.x, center.y + r * 0.24f), c, th * 0.92f);
        dl->AddCircleFilled(ImVec2(center.x, center.y + r * 0.50f), th * 0.58f, c, 12);
    }
    else // Info
    {
        dl->AddCircle(center, r, c, 32, th);
        dl->AddCircleFilled(ImVec2(center.x, center.y - r * 0.42f), th * 0.60f, c, 12);
        dl->AddLine(ImVec2(center.x, center.y - r * 0.08f), ImVec2(center.x, center.y + r * 0.48f), c, th);
    }
}

static void FxModalRenderCenteredWrappedText(const char* text, const char* text_end, ImU32 col)
{
    ImGuiContext& g = *GImGui;
    ImGuiWindow* window = ImGui::GetCurrentWindow();
    if (window == NULL || window->SkipItems || text == NULL)
        return;
    if (text_end == NULL)
        text_end = text + strlen(text);
    if (text >= text_end)
        return;

    const float avail_w = ImMax(ImGui::GetContentRegionAvail().x, 260.0f);
    const float wrap_w = ImMax(avail_w - 8.0f, 180.0f);
    const float line_h = g.FontSize * 1.32f;
    ImDrawList* dl = window->DrawList;

    // Wrap line-by-line (honoring \n, spaces, and '/' path separators so paths break cleanly & every line centers!)
    const char* p = text;
    while (p < text_end)
    {
        const char* line_start = p;
        const char* line_end = p;
        const char* last_break = NULL;
        while (p < text_end && *p != '\n')
        {
            const char* next_p = p + 1;
            // Advance over UTF-8 continuation bytes atomically
            while (next_p < text_end && ((*next_p & 0xC0) == 0x80))
                next_p++;
            const float w = ImGui::CalcTextSize(line_start, next_p, false).x;
            if (w > wrap_w && line_end > line_start)
            {
                if (last_break != NULL && last_break > line_start)
                {
                    line_end = last_break;
                    p = last_break;
                    while (p < text_end && *p == ' ')
                        p++;
                }
                else
                {
                    p = line_end;
                }
                break;
            }
            line_end = next_p;
            if (*p == ' ' || *p == '/' || *p == '\\' || *p == '-')
                last_break = next_p;
            p = next_p;
        }
        if (p < text_end && *p == '\n')
            p++;
        while (line_end > line_start && line_end[-1] == ' ')
            line_end--;

        const ImVec2 lsz = ImGui::CalcTextSize(line_start, line_end, false);
        const ImVec2 pos = window->DC.CursorPos;
        const float x = ImTrunc(pos.x + (avail_w - lsz.x) * 0.5f);
        const float y = ImTrunc(pos.y + (line_h - lsz.y) * 0.5f);
        ImGui::ItemSize(ImVec2(lsz.x, line_h));
        if (line_end > line_start)
            dl->AddText(ImVec2(x, y), col, line_start, line_end);
    }
}

void ImGui::ModalSubtitleV(const char* fmt, va_list args)
{
    ImGuiContext& g = *GImGui;
    ImGuiWindow* window = GetCurrentWindow();
    if (window == NULL || window->SkipItems)
        return;
    const char* text = NULL;
    const char* text_end = NULL;
    ImFormatStringToTempBufferV(&text, &text_end, fmt, args);
    const ImU32 sub_col = GetColorU32(ImGuiCol_TextDisabled);
    const float prev_y = g.Style.ItemSpacing.y;
    PushStyleVar(ImGuiStyleVar_ItemSpacing, ImVec2(g.Style.ItemSpacing.x, 1.0f));
    FxModalRenderCenteredWrappedText(text, text_end, sub_col);
    PopStyleVar();
    IM_UNUSED(prev_y);
}

void ImGui::ModalSubtitle(const char* fmt, ...)
{
    va_list args;
    va_start(args, fmt);
    ModalSubtitleV(fmt, args);
    va_end(args);
}

bool ImGui::ModalInputText(const char* label, char* buf, size_t buf_size, const char* hint, ImGuiInputTextFlags flags)
{
    ImGuiWindow* window = GetCurrentWindow();
    if (window == NULL || window->SkipItems)
        return false;
    const bool is_light = FxColorLuma(GetColorU32(ImGuiCol_WindowBg)) > 0.62f;
    PushStyleVar(ImGuiStyleVar_FrameRounding, 15.0f);
    PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(16.0f, 12.0f));
    PushStyleColor(ImGuiCol_FrameBg,        is_light ? ImVec4(0.05f, 0.08f, 0.14f, 0.075f) : ImVec4(1.0f, 1.0f, 1.0f, 0.095f));
    PushStyleColor(ImGuiCol_FrameBgHovered, is_light ? ImVec4(0.05f, 0.08f, 0.14f, 0.115f) : ImVec4(1.0f, 1.0f, 1.0f, 0.140f));
    PushStyleColor(ImGuiCol_FrameBgActive,  is_light ? ImVec4(0.05f, 0.08f, 0.14f, 0.145f) : ImVec4(1.0f, 1.0f, 1.0f, 0.185f));
    SetNextItemWidth(-1.0f);
    const bool changed = (hint != NULL)
        ? InputTextWithHint(label, hint, buf, buf_size, flags)
        : InputText(label, buf, buf_size, flags);
    PopStyleColor(3);
    PopStyleVar(2);
    return changed;
}

bool ImGui::ModalButton(const char* label, ImGuiModalButtonStyle btn_style, const ImVec2& size_arg)
{
    ImGuiContext& g = *GImGui;
    const ImGuiStyle& style = g.Style;
    ImGuiWindow* window = GetCurrentWindow();
    if (window == NULL || window->SkipItems)
        return false;

    const ImGuiID id = window->GetID(label);
    const char* label_end = FindRenderedTextEnd(label);
    const ImVec2 label_size = CalcTextSize(label, label_end, false);
    const float u = FxGetUiScale();
    const float avail_w = ImMax(GetContentRegionAvail().x, 240.0f * u);
    const float default_h = ImMax(g.FontSize + 24.0f * u, 44.0f * u);
    ImVec2 size = size_arg;
    if (size.x < 0.0f) size.x = avail_w;
    else if (size.x == 0.0f) size.x = ImMax(label_size.x + 40.0f * u, 104.0f * u);
    if (size.y <= 0.0f) size.y = default_h;

    const ImRect bb(window->DC.CursorPos, window->DC.CursorPos + size);
    ItemSize(size, style.FramePadding.y);
    if (!ItemAdd(bb, id, NULL, ImGuiItemFlags_NoLiquid | ImGuiItemFlags_NoColorTransition))
        return false;

    bool hovered = false, held = false;
    const bool pressed = ButtonBehavior(bb, id, &hovered, &held);

    const ImVec2 tc = bb.GetCenter();
    ImVec2 drag_pos(0.0f, 0.0f);
    float press_v = 0.0f, hover_v = 0.0f;
    FxStepDropletLiquidState(id, tc, hovered, held, &hover_v, &press_v, &drag_pos);

    ImDrawList* dl = window->DrawList;
    const bool is_light = FxColorLuma(GetColorU32(ImGuiCol_WindowBg)) > 0.62f;
    const float pill_r = size.y * 0.5f;
    const int v0 = dl->VtxBuffer.Size;
    const int c0 = (dl->CmdBuffer.Size > 0 && dl->CmdBuffer.back().ElemCount == 0 && dl->CmdBuffer.back().UserCallback == NULL)
        ? (dl->CmdBuffer.Size - 1) : dl->CmdBuffer.Size;

    const bool has_xf = (fabsf(press_v) > 0.004f || hover_v > 0.004f || fabsf(drag_pos.x) > 0.05f || fabsf(drag_pos.y) > 0.05f);
    ImDrawTransform xf;
    if (has_xf)
    {
        const float max_shift = 6.0f;
        const ImVec2 shift(max_shift * tanhf((0.15f * drag_pos.x) / max_shift), max_shift * tanhf((0.15f * drag_pos.y) / max_shift));
        const float base_sc = 1.0f + 0.016f * hover_v + 0.042f * press_v;
        xf = FxMakeDirectionalDropletTransform(tc, shift, base_sc, drag_pos, 0.055f, 0.24f, 68.0f);
    }

    const bool is_secondary = (btn_style == ImGuiModalButtonStyle_Secondary);
    const bool is_destructive = (btn_style == ImGuiModalButtonStyle_Destructive);
    ImVec4 solid_col;
    if (is_destructive)
        solid_col = is_light ? ImVec4(0.90f, 0.03f, 0.06f, 1.0f) : ImVec4(0.93f, 0.16f, 0.20f, 1.0f);
    else if (!is_secondary)
        solid_col = is_light ? ImVec4(0.055f, 0.39f, 1.00f, 1.0f) : ImVec4(0.14f, 0.48f, 1.00f, 1.0f);
    else
        solid_col = is_light ? ImVec4(0.95f, 0.96f, 0.975f, 0.56f) : ImVec4(1.0f, 1.0f, 1.0f, 0.11f);

    const bool in_adhesion = (g.Fx.AdhesionStack.Size > 0 && g.Fx.AdhesionStack.back().Window == window);
    if (in_adhesion)
    {
        const ImVec2 x_min = has_xf ? xf.Apply(bb.Min) : bb.Min;
        const ImVec2 x_max = has_xf ? xf.Apply(bb.Max) : bb.Max;
        LiquidAdhesionAddShape(x_min, x_max, (x_max.y - x_min.y) * 0.5f, solid_col);
    }
    else if (is_secondary)
    {
        // Translucent crystal Optical Liquid Glass Cancel capsule (matches both reference screenshots!)
        if (style.GlassEnabled)
        {
            const float sh_a = (is_light ? 0.10f : 0.26f) * (1.0f + 0.20f * press_v) * style.Alpha;
            dl->AddShadowRect(bb.Min, bb.Max, IM_COL32(0, 0, 0, (int)(FxClamp01(sh_a) * 255.0f + 0.5f)), 9.0f + 3.0f * press_v, ImVec2(0.0f, 3.0f + 1.5f * press_v), pill_r, ImDrawFlags_RoundAll);
        }
        const bool has_gpu_glass = style.GlassEnabled && ((g.IO.BackendFlags & ImGuiBackendFlags_RendererHasLiquidGlass) != 0);
        if (has_gpu_glass)
        {
            ImGuiLiquidGlassParams lp;
            lp.RectMin = bb.Min;
            lp.RectMax = bb.Max;
            lp.CornerRadii = ImVec4(pill_r, pill_r, pill_r, pill_r);
            lp.CornerSmoothing = style.CornerSmoothing;
            lp.BlurRadius = 2.8f;
            lp.RefractionHeight = ImClamp(size.y * 0.22f, 5.5f, 8.5f);
            lp.RefractionAmount = 13.0f + 3.5f * press_v;
            lp.DepthEffect = 0.10f;
            lp.ChromaticAberration = 0.38f;
            lp.Saturation = 1.32f;
            lp.LuminanceMapIntensity = is_light ? 0.08f : 0.05f;
            lp.Brightness = is_light ? 0.025f : (0.04f + 0.03f * press_v);
            lp.HighlightAngle = style.GlassHighlightAngle;
            lp.HighlightFalloff = 1.90f;
            lp.RimAlpha = (is_light ? 0.86f : 0.62f) + 0.08f * press_v;
            lp.InnerShadowAlpha = is_light ? 0.09f : 0.10f;
            lp.TintColor = is_light
                ? ImVec4(0.95f, 0.96f, 0.975f, ImClamp(0.50f + 0.10f * hover_v, 0.0f, 0.78f))
                : ImVec4(0.24f, 0.25f, 0.29f, ImClamp(0.42f + 0.10f * hover_v, 0.0f, 0.68f));
            lp.Opacity = style.Alpha;
            dl->AddLiquidGlass(lp);
            // Crisp hairline luminous ring for clear glass capsule definition on milky light modals
            dl->AddRect(bb.Min, bb.Max, is_light ? IM_COL32(255, 255, 255, (int)(225.0f * style.Alpha)) : IM_COL32(255, 255, 255, (int)(54.0f * style.Alpha)), pill_r, ImDrawFlags_RoundAll, 1.25f);
        }
        else
        {
            const ImU32 fill = is_light ? IM_COL32(236, 239, 244, (int)(215.0f * style.Alpha)) : IM_COL32(255, 255, 255, (int)(32.0f * style.Alpha));
            dl->AddRectFilled(bb.Min, bb.Max, fill, pill_r, ImDrawFlags_RoundAll);
            FxDrawGlassHighlightAndSheen(dl, bb.Min, bb.Max, pill_r, 0.68f * style.Alpha, 0.10f * style.Alpha, style.GlassHighlightAngle, is_light, ImDrawFlags_RoundAll);
        }
    }
    else
    {
        // Solid vivid Primary (Blue) or Destructive (Red) full-capsule pill with soft elevation shadow
        if (style.GlassEnabled)
        {
            const ImU32 sh_col = is_destructive
                ? IM_COL32(190, 12, 20, (int)((is_light ? 0.24f : 0.34f) * style.Alpha * 255.0f))
                : IM_COL32(14, 82, 220, (int)((is_light ? 0.24f : 0.34f) * style.Alpha * 255.0f));
            dl->AddShadowRect(bb.Min, bb.Max, sh_col, 11.0f + 4.0f * press_v, ImVec2(0.0f, 4.0f + 2.0f * press_v), pill_r, ImDrawFlags_RoundAll);
        }
        ImVec4 fc = solid_col;
        const float lift = 1.0f + 0.06f * hover_v + 0.08f * press_v;
        fc.x = FxClamp01(fc.x * lift);
        fc.y = FxClamp01(fc.y * lift);
        fc.z = FxClamp01(fc.z * lift);
        fc.w *= style.Alpha;
        dl->AddRectFilled(bb.Min, bb.Max, ColorConvertFloat4ToU32(fc), pill_r, ImDrawFlags_RoundAll);
        FxDrawGlassHighlightAndSheen(dl, bb.Min, bb.Max, pill_r, (0.34f + 0.14f * hover_v) * style.Alpha, 0.08f * style.Alpha, style.GlassHighlightAngle, false, ImDrawFlags_RoundAll);
    }

    if ((hover_v > 0.02f || press_v > 0.02f) && IsMousePosValid(&g.IO.MousePos))
        FxDrawCursorLightScatter(dl, bb, g.IO.MousePos, ImMax(hover_v * 0.72f, press_v * 1.0f) * style.Alpha, pill_r, is_light && is_secondary);

    const ImU32 text_col = is_secondary ? GetColorU32(ImGuiCol_Text) : IM_COL32(255, 255, 255, (int)(255.0f * style.Alpha));
    float cap_y0 = 0.0f, cap_y1 = g.FontSize;
    FxGetFontCapInkY(g.Font, g.FontSize, &cap_y0, &cap_y1);
    const ImVec2 tp(floorf(tc.x - label_size.x * 0.5f + 0.5f), floorf(tc.y - 0.5f * (cap_y0 + cap_y1) + 0.5f));
    dl->AddText(tp, text_col, label, label_end);

    if (has_xf)
    {
        dl->TransformVertices(v0, dl->VtxBuffer.Size, xf);
        if (!in_adhesion)
        {
            ImDrawFx bfx; bfx.Transform = xf;
            FxApplyFxToLiquidGlassCallbacks(dl, c0, bfx);
        }
    }
    return pressed;
}

void ImGui::FxBeginModalStyle(ImGuiWindowFlags* in_out_flags, bool* out_styled)
{
    ImGuiContext& g = *GImGui;
    const ImGuiStyle& style = g.Style;
    if (!style.GlassEnabled)
    {
        *out_styled = false;
        return;
    }

    *out_styled = true;
    if ((*in_out_flags & ImGuiWindowFlags_MenuBar) == 0)
        *in_out_flags |= ImGuiWindowFlags_NoTitleBar;

    const float modal_r = (style.ModalRounding > 0.0f) ? style.ModalRounding : 30.0f;
    const ImGuiViewport* vp = GetMainViewport();
    const float min_w = ImMin(316.0f, ImMax(vp->WorkSize.x - 32.0f, 180.0f));
    const bool is_light = FxColorLuma(GetColorU32(ImGuiCol_WindowBg)) > 0.62f;

    PushStyleVar(ImGuiStyleVar_WindowRounding, modal_r);
    PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(22.0f, 22.0f));
    PushStyleVar(ImGuiStyleVar_WindowBorderSize, 0.0f);
    PushStyleVar(ImGuiStyleVar_WindowMinSize, ImVec2(min_w, 112.0f));
    PushStyleVar(ImGuiStyleVar_FrameRounding, 15.0f);
    PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(14.0f, 10.0f));
    PushStyleVar(ImGuiStyleVar_ItemSpacing, ImVec2(10.0f, 11.0f));

    PushStyleColor(ImGuiCol_FrameBg,        is_light ? ImVec4(0.05f, 0.08f, 0.14f, 0.075f) : ImVec4(1.0f, 1.0f, 1.0f, 0.095f));
    PushStyleColor(ImGuiCol_FrameBgHovered, is_light ? ImVec4(0.05f, 0.08f, 0.14f, 0.115f) : ImVec4(1.0f, 1.0f, 1.0f, 0.140f));
    PushStyleColor(ImGuiCol_FrameBgActive,  is_light ? ImVec4(0.05f, 0.08f, 0.14f, 0.145f) : ImVec4(1.0f, 1.0f, 1.0f, 0.185f));

    ImGuiFxModalEntry entry;
    entry.Window = NULL;
    entry.StyleVarsPushed = 7;
    entry.StyleColsPushed = 3;
    entry.Styled = true;
    g.Fx.ModalStack.push_back(entry);
}

void ImGui::FxAfterModalBegin(ImGuiWindow* window, const char* name, bool* p_open, ImGuiWindowFlags orig_flags, bool styled)
{
    ImGuiContext& g = *GImGui;
    const bool has_hdr = g.Fx.HasNextModalHeader;
    const ImGuiModalIcon hdr_icon = has_hdr ? g.Fx.NextModalIcon : ImGuiModalIcon_None;
    const ImU32 hdr_icon_col = has_hdr ? g.Fx.NextModalIconCol : 0u;
    char hdr_sub[256];
    if (has_hdr && g.Fx.NextModalSubtitle[0] != '\0')
        ImStrncpy(hdr_sub, g.Fx.NextModalSubtitle, IM_COUNTOF(hdr_sub));
    else
        hdr_sub[0] = '\0';
    g.Fx.HasNextModalHeader = false;
    g.Fx.NextModalIcon = ImGuiModalIcon_None;
    g.Fx.NextModalIconCol = 0u;
    g.Fx.NextModalSubtitle[0] = '\0';

    if (!styled || window == NULL || window->SkipItems)
        return;

    const ImGuiStyle& style = g.Style;
    ImDrawList* dl = window->DrawList;
    const bool is_light = FxColorLuma(GetColorU32(ImGuiCol_WindowBg)) > 0.62f;

    // Optional top-right floating spherical Liquid Glass 'X' close button when caller passed non-NULL bool* p_open
    if (p_open != NULL && window->Size.x > 80.0f)
    {
        const ImVec2 saved_cursor = window->DC.CursorPos;
        const float btn_d = 30.0f;
        const ImVec2 bmin(ImTrunc(window->Pos.x + window->Size.x - 16.0f - btn_d), ImTrunc(window->Pos.y + 14.0f));
        const ImRect close_bb(bmin, bmin + ImVec2(btn_d, btn_d));
        const ImGuiID close_id = window->GetID("##ModalCloseOrb");
        if (ItemAdd(close_bb, close_id, NULL, ImGuiItemFlags_NoLiquid | ImGuiItemFlags_NoColorTransition))
        {
            bool hov = false, held = false;
            if (ButtonBehavior(close_bb, close_id, &hov, &held))
                *p_open = false;
            const ImVec2 c = close_bb.GetCenter();
            ImVec2 drag_pos(0.0f, 0.0f);
            float press_v = 0.0f, hover_v = 0.0f;
            FxStepDropletLiquidState(close_id, c, hov, held, &hover_v, &press_v, &drag_pos);
            const float r = btn_d * 0.5f;
            const int v0 = dl->VtxBuffer.Size;
            const ImU32 orb_bg = is_light
                ? IM_COL32(15, 23, 42, (int)((20.0f + 18.0f * hover_v + 24.0f * press_v) * style.Alpha))
                : IM_COL32(255, 255, 255, (int)((24.0f + 20.0f * hover_v + 28.0f * press_v) * style.Alpha));
            dl->AddRectFilled(close_bb.Min, close_bb.Max, orb_bg, r, ImDrawFlags_RoundAll);
            if ((hover_v > 0.02f || press_v > 0.02f) && IsMousePosValid(&g.IO.MousePos))
                FxDrawCursorLightScatter(dl, close_bb, g.IO.MousePos, ImMax(hover_v * 0.7f, press_v) * style.Alpha, r, is_light);
            const int v_icon = dl->VtxBuffer.Size;
            const float arm = 4.8f;
            const ImU32 xc = GetColorU32(ImGuiCol_TextDisabled);
            dl->AddLine(ImVec2(c.x - arm, c.y - arm), ImVec2(c.x + arm, c.y + arm), xc, 1.8f);
            dl->AddLine(ImVec2(c.x + arm, c.y - arm), ImVec2(c.x - arm, c.y + arm), xc, 1.8f);
            if (fabsf(press_v) > 0.004f || hover_v > 0.004f || fabsf(drag_pos.x) > 0.05f || fabsf(drag_pos.y) > 0.05f)
            {
                const float max_shift = 4.5f;
                const ImVec2 shift(max_shift * tanhf((0.15f * drag_pos.x) / max_shift), max_shift * tanhf((0.15f * drag_pos.y) / max_shift));
                const float base_sc = 1.0f + 0.05f * hover_v + 0.11f * press_v;
                dl->TransformVertices(v0, v_icon, FxMakeDirectionalDropletTransform(c, shift, base_sc, drag_pos, 0.18f, 0.36f, 36.0f));
                const float iso_sc = 1.0f + 0.04f * hover_v + 0.08f * press_v;
                dl->TransformVertices(v_icon, dl->VtxBuffer.Size, ImDrawTransform::Translate(shift) * ImDrawTransform::Scale(ImVec2(iso_sc, iso_sc), c));
            }
        }
        window->DC.CursorPos = saved_cursor;
    }

    bool drew_header = false;
    if (hdr_icon != ImGuiModalIcon_None)
    {
        ModalIcon(hdr_icon, hdr_icon_col, 34.0f);
        drew_header = true;
    }

    if ((orig_flags & (ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_MenuBar)) == 0 && name != NULL)
    {
        const char* title_end = FindRenderedTextEnd(name);
        if (title_end > name)
        {
            PushFont(NULL, g.FontSize * 1.22f);
            const ImVec2 tsz = CalcTextSize(name, title_end, false);
            const float avail_w = ImMax(GetContentRegionAvail().x, ImMax(tsz.x, 260.0f));
            const ImVec2 pos = window->DC.CursorPos;
            const ImVec2 tp(ImTrunc(pos.x + (avail_w - tsz.x) * 0.5f), ImTrunc(pos.y));
            ItemSize(ImVec2(tsz.x, tsz.y));
            const ImU32 tcol = GetColorU32(ImGuiCol_Text);
            dl->AddText(tp, tcol, name, title_end);
            dl->AddText(ImVec2(tp.x + 0.45f, tp.y), FxMulAlpha(tcol, 0.52f), name, title_end); // Crisp iOS semi-bold weight
            PopFont();
            drew_header = true;
        }
    }

    if (hdr_sub[0] != '\0')
    {
        ModalSubtitle("%s", hdr_sub);
        drew_header = true;
    }

    if (drew_header)
        Dummy(ImVec2(0.0f, 10.0f));
}

void ImGui::FxEndModalPopup(ImGuiWindow* window)
{
    ImGuiContext& g = *GImGui;
    if (g.Fx.ModalStack.Size > 0 && (g.Fx.ModalStack.back().Window == window || g.Fx.ModalStack.back().Window == NULL))
    {
        const ImGuiFxModalEntry entry = g.Fx.ModalStack.back();
        g.Fx.ModalStack.pop_back();
        if (entry.StyleColsPushed > 0)
            PopStyleColor(entry.StyleColsPushed);
        if (entry.StyleVarsPushed > 0)
            PopStyleVar(entry.StyleVarsPushed);
    }
}

void ImGui::PushTextFx(const ImDrawTextFx& fx)
{
    ImGuiContext& g = *GImGui;
    g.Fx.TextFxStack.push_back(fx);
    g.DrawListSharedData.ActiveTextFx = &g.Fx.TextFxStack.back();
}

void ImGui::PushTextItalic(float skew)
{
    ImGuiContext& g = *GImGui;
    ImDrawTextFx fx = g.Fx.TextFxStack.empty() ? ImDrawTextFx() : g.Fx.TextFxStack.back();
    fx.Skew = skew;
    PushTextFx(fx);
}

void ImGui::PushTextGradient(ImU32 col0, ImU32 col1, float angle_rad)
{
    ImGuiContext& g = *GImGui;
    ImDrawTextFx fx = g.Fx.TextFxStack.empty() ? ImDrawTextFx() : g.Fx.TextFxStack.back();
    fx.Gradient = ImDrawGradient::Linear(col0, col1, angle_rad);
    PushTextFx(fx);
}

void ImGui::PopTextFx(int count)
{
    ImGuiContext& g = *GImGui;
    while (count > 0)
    {
        IM_ASSERT_USER_ERROR_RET(g.Fx.TextFxStack.Size > 0, "Calling PopTextFx() too many times!");
        g.Fx.TextFxStack.pop_back();
        count--;
    }
    g.DrawListSharedData.ActiveTextFx = g.Fx.TextFxStack.empty() ? NULL : &g.Fx.TextFxStack.back();
}

const ImDrawTextFx* ImGui::GetTextFx()
{
    ImGuiContext& g = *GImGui;
    return g.Fx.TextFxStack.empty() ? NULL : &g.Fx.TextFxStack.back();
}

float ImGui::GetItemLiquidPress(ImGuiID id)
{
    ImGuiContext& g = *GImGui;
    ImGuiFxLiquidState* st = FxFindState(g.Fx.LiquidStates, g.Fx.LiquidMap, id);
    return st ? st->PressVal : 0.0f;
}

//-----------------------------------------------------------------------------
// [SECTION] Internal Core Hooks (Glass Overlays, Liquid, Sliders, Scroll, Drag & Popups)
//-----------------------------------------------------------------------------

void ImGui::FxNewFrame()
{
    ImGuiContext& g = *GImGui;
    // Safety-restore mouse if a PushFx() scope was left unpopped on the previous frame
    while (g.Fx.ScopeInputStack.Size > 0)
    {
        const ImGuiFxInputScope in_scope = g.Fx.ScopeInputStack.back();
        g.Fx.ScopeInputStack.pop_back();
        if (in_scope.MouseRemapped)
            FxRestoreIoMouse(in_scope.SavedMousePos, in_scope.SavedMousePosPrev, in_scope.SavedMouseClickedPos);
    }
    g.Fx.ScopeCounter = 0;
    g.Fx.HasNextItemFx = false;
    g.Fx.HasNextPopupAnchor = false;
    g.Fx.HasNextWindowGlass = false;
    g.Fx.NextFloatingForceViewport = false;
    g.Fx.NextFloatingForceRoot = false;
    g.Fx.HasNextDrawerExtent = false;
    g.Fx.NextDrawerExtent = 0.0f;
    g.Fx.HasNextModalHeader = false;
    g.Fx.NextModalIcon = ImGuiModalIcon_None;
    g.Fx.NextModalIconCol = 0u;
    g.Fx.NextModalSubtitle[0] = '\0';
    g.Fx.AdhesionStack.clear();
    g.Fx.LargeTitleStack.clear();
    g.Fx.DeferredActionVtx.resize(0);
    g.Fx.DeferredActionIdx.resize(0);
    g.Fx.DeferredActionCmd.resize(0);
    g.Fx.DeferredActionSlices.resize(0);
    g.DrawListSharedData.ActiveTextFx = g.Fx.TextFxStack.empty() ? NULL : &g.Fx.TextFxStack.back();
    g.DrawListSharedData.CornerSmoothing = g.Style.CornerSmoothing;

    if (g.FrameCount - g.Fx.LastGcFrame >= 120)
    {
        g.Fx.LastGcFrame = g.FrameCount;
        FxGcStatePool(g.Fx.AnimStates, g.Fx.AnimMap, g.FrameCount);
        FxGcStatePool(g.Fx.LiquidStates, g.Fx.LiquidMap, g.FrameCount);
        FxGcStatePool(g.Fx.ColorStates, g.Fx.ColorMap, g.FrameCount);
        FxGcStatePool(g.Fx.SliderStates, g.Fx.SliderMap, g.FrameCount);
        FxGcStatePool(g.Fx.SegmentedStates, g.Fx.SegmentedMap, g.FrameCount);
        FxGcStatePool(g.Fx.ToggleStates, g.Fx.ToggleMap, g.FrameCount);
        FxGcStatePool(g.Fx.WindowStates, g.Fx.WindowMap, g.FrameCount);
    }
}

void ImGui::FxShutdown()
{
    ImGuiContext& g = *GImGui;
    g.Fx.Clear();
    g.DrawListSharedData.ActiveTextFx = NULL;
}

// Strict Twin layering rule:
// - Floating / Overlay / Navigation layer (Popups, Menus, Combos, Modals, Tooltips, BeginFloatingGlass/SetNextWindowGlass) -> Liquid Glass!
// - Content layer (Regular windows, Child cards, Lists, Form controls) -> Clean solid continuous-corner surfaces (no noisy glass outlines).
static bool FxWindowUsesLiquidGlass(ImGuiWindow* window)
{
    ImGuiContext& g = *GImGui;
    if (!g.Style.GlassEnabled || window == NULL || window->IsFallbackWindow || (window->Flags & ImGuiWindowFlags_NoBackground) != 0)
        return false;
    if (ImGuiFxWindowState* st = FxFindState(g.Fx.WindowStates, g.Fx.WindowMap, window->ID))
    {
        if (st->ForceGlassFrame == g.FrameCount)
            return st->ForceGlassSurface;
    }
    return (window->Flags & (ImGuiWindowFlags_Popup | ImGuiWindowFlags_Modal | ImGuiWindowFlags_Tooltip | ImGuiWindowFlags_FloatingOverlay)) != 0;
}

// True when widgets inside this window belong to the floating glass layer (including Frameless/NoBackground floating overlays!)
static bool FxWindowIsFloatingGlassLayer(ImGuiWindow* window)
{
    ImGuiContext& g = *GImGui;
    if (FxWindowUsesLiquidGlass(window))
        return true;
    if (!g.Style.GlassEnabled || window == NULL || window->IsFallbackWindow)
        return false;
    if ((window->Flags & ImGuiWindowFlags_FloatingOverlay) != 0)
    {
        if (ImGuiFxWindowState* st = FxFindState(g.Fx.WindowStates, g.Fx.WindowMap, window->ID))
            if (st->ForceGlassFrame == g.FrameCount && st->ForceGlassSurface)
                return true;
    }
    return false;
}

// Window-level soft ambient drop shadow:
// - Floating glass layer (Popups, Menus, Modals, FloatingGlass): Twin GlasensePopup / GlassAlert depth shadow
// - Regular top-level windows: subtle restrained elevation shadow (expands smoothly when lifted during drag)
// - Child cards / content containers: no shadow (matches Twin Card / ConfigItemContainer)
void ImGui::FxRenderWindowGlassShadow(ImGuiWindow* window)
{
    ImGuiContext& g = *GImGui;
    const ImGuiStyle& style = g.Style;
    if (!style.GlassEnabled || style.GlassShadowSize <= 0.5f || style.GlassShadowAlpha <= 0.001f)
        return;
    if ((window->Flags & ImGuiWindowFlags_NoBackground) != 0)
        return;
    if (window->IsFallbackWindow)
        return;

    const bool is_floating_glass = FxWindowUsesLiquidGlass(window);
    if ((window->Flags & ImGuiWindowFlags_ChildWindow) != 0 && !is_floating_glass)
        return;

    float lift = 0.0f;
    if (ImGuiFxWindowState* st = FxFindState(g.Fx.WindowStates, g.Fx.WindowMap, window->ID))
    {
        if (st->IsDrawerScrim)
            return;
        if (st->IsFloatingOverlay && (st->FloatingFlags & ImGuiFloatingFlags_NoShadow) != 0)
            return;
        lift = FxClamp01(st->DragLiftVal);
    }
    const bool is_modal = (window->Flags & ImGuiWindowFlags_Modal) != 0;
    const bool is_light = FxColorLuma(GetColorU32(ImGuiCol_WindowBg)) > 0.62f;
    const float base_radius = is_modal ? ImMax(style.GlassShadowSize * 1.45f, 28.0f) : (style.GlassShadowSize * (is_floating_glass ? 1.15f : 0.72f));
    const float base_alpha  = is_modal ? (is_light ? 0.20f : 0.42f) : (style.GlassShadowAlpha * (is_floating_glass ? 1.05f : 0.52f));
    const float shadow_radius = base_radius * (1.0f + 0.45f * lift);
    const float shadow_alpha  = FxClamp01(base_alpha * (1.0f + 0.45f * lift) * style.Alpha);
    const ImVec2 shadow_off(0.0f, (is_modal ? 12.0f : (is_floating_glass ? 8.0f : 4.0f)) + 7.0f * lift);

    const ImU32 scol = IM_COL32(0, 0, 0, (int)(shadow_alpha * 255.0f + 0.5f));
    window->DrawList->AddShadowRect(window->Pos, window->Pos + window->Size, scol, shadow_radius, shadow_off, window->WindowRounding, ImDrawFlags_RoundAll);
}

// Real-time GPU Optical Liquid Glass background for floating glass windows (Popups, Menus, Modals, Tooltips, Floating Overlays)
// Returns true if the optical GPU backdrop shader took over rendering the surface.
bool ImGui::FxRenderWindowLiquidGlassBackground(ImGuiWindow* window, ImU32 bg_col)
{
    ImGuiContext& g = *GImGui;
    if (!FxWindowUsesLiquidGlass(window))
        return false;
    if ((g.IO.BackendFlags & ImGuiBackendFlags_RendererHasLiquidGlass) == 0)
        return false;
    if (window->Size.x < 4.0f || window->Size.y < 4.0f)
        return false;

    const ImGuiStyle& style = g.Style;
    const ImU32 ref_col = (bg_col != 0) ? bg_col : GetColorU32((window->Flags & ImGuiWindowFlags_Popup) ? ImGuiCol_PopupBg : ImGuiCol_WindowBg);
    const bool is_light = FxColorLuma(ref_col) > 0.62f;

    float rounding = window->WindowRounding;
    if (ImGuiFxWindowState* st = FxFindState(g.Fx.WindowStates, g.Fx.WindowMap, window->ID))
    {
        if (st->IsFloatingOverlay && (st->FloatingFlags & ImGuiFloatingFlags_PillShape) != 0)
            rounding = window->Size.y * 0.5f;
    }

    ImGuiLiquidGlassParams p = FxBuildDefaultLiquidGlassParams(window->Pos, window->Pos + window->Size, rounding, ref_col, is_light, style, ImDrawFlags_RoundAll);
    if ((window->Flags & ImGuiWindowFlags_Modal) != 0)
    {
        // Plush iOS 26 / Twin Alert Dialog Optical Liquid Glass card:
        // Creamy smooth backdrop frost + authentic curved bezel refraction + luminous Fresnel rim!
        p.BlurRadius = 11.0f;
        p.RefractionHeight = 14.5f;
        p.RefractionAmount = 19.5f;
        p.DepthEffect = 0.16f;
        p.ChromaticAberration = 0.36f;
        p.Saturation = is_light ? 1.28f : 1.36f;
        p.HighlightFalloff = 1.85f;
        if (is_light)
        {
            p.LuminanceCurve = ImVec4(0.90f, 0.94f, 0.97f, 0.94f);
            p.LuminanceMapIntensity = 0.12f;
            p.Brightness = 0.045f;
            p.RimAlpha = 0.80f;
            p.InnerShadowAlpha = 0.07f;
            p.TintColor = ImVec4(0.985f, 0.990f, 1.00f, 0.72f);
        }
        else
        {
            p.LuminanceCurve = ImVec4(0.14f, 0.24f, 0.26f, 0.24f);
            p.LuminanceMapIntensity = 0.06f;
            p.Brightness = 0.048f;
            p.RimAlpha = 0.64f;
            p.InnerShadowAlpha = 0.12f;
            p.TintColor = ImVec4(0.140f, 0.150f, 0.174f, 0.70f);
        }
    }
    window->DrawList->AddLiquidGlass(p);
    return true;
}

// Per-corner G2 continuous-curvature Drawer & Scrim background renderer:
// Ensures Drawer open edges use plush G2 continuous curves while anchored edges match host->WindowRounding 1:1!
bool ImGui::FxRenderDrawerBackground(ImGuiWindow* window, ImU32 bg_col)
{
    if (window == NULL || window->DrawList == NULL)
        return false;
    ImGuiContext& g = *GImGui;
    ImGuiFxWindowState* st = FxFindState(g.Fx.WindowStates, g.Fx.WindowMap, window->ID);
    if (g.Fx.HasNextDrawerCorners)
    {
        if (st == NULL)
        {
            st = FxGetOrCreateState(g.Fx.WindowStates, g.Fx.WindowMap, window->ID, NULL);
            st->WindowID = window->ID;
        }
        st->HasDrawerCornerRadii = true;
        st->DrawerCornerRadii = g.Fx.NextDrawerCorners;
        st->LastFrameTouched = g.FrameCount;
        g.Fx.HasNextDrawerCorners = false;
    }
    if (st == NULL || !st->HasDrawerCornerRadii)
        return false;

    if ((bg_col & IM_COL32_A_MASK) != 0)
    {
        ImVector<ImVec2> pts;
        FxBuildContinuousRectPointsPerCorner(window->Pos, window->Pos + window->Size, st->DrawerCornerRadii, g.Style.CornerSmoothing, pts);
        if (pts.Size >= 3)
        {
            window->DrawList->AddConvexPolyFilled(pts.Data, pts.Size, bg_col);
            // Delicate hairline highlight around sheet contour (not on backdrop scrim)
            if (!st->IsDrawerScrim && g.Style.GlassEnabled)
            {
                const bool is_light = FxColorLuma(bg_col) > 0.62f;
                const ImU32 edge_col = is_light
                    ? IM_COL32(15, 23, 42, (int)(22.0f * g.Style.Alpha))
                    : IM_COL32(255, 255, 255, (int)(24.0f * g.Style.Alpha));
                window->DrawList->AddPolyline(pts.Data, pts.Size, edge_col, ImDrawFlags_Closed, 1.0f);
            }
        }
    }
    return true;
}

// Window-level Glasense directional rim highlight & chromatic sheen fallback:
// Strictly applied ONLY to floating glass layer when GPU optical Liquid Glass shader is NOT active (GPU shader draws its own pixel-exact Fresnel + chromatic caustic rim!).
void ImGui::FxRenderWindowGlassOverlay(ImGuiWindow* window)
{
    ImGuiContext& g = *GImGui;
    const ImGuiStyle& style = g.Style;
    if (!FxWindowUsesLiquidGlass(window))
        return;
    if ((g.IO.BackendFlags & ImGuiBackendFlags_RendererHasLiquidGlass) != 0)
        return;

    const ImU32 bg_col = GetColorU32((window->Flags & ImGuiWindowFlags_Popup) ? ImGuiCol_PopupBg : ImGuiCol_WindowBg);
    const bool is_light = FxColorLuma(bg_col) > 0.62f;
    const float rim_a = style.GlassRimAlpha * style.Alpha;
    const float sheen_a = style.GlassSheenAlpha * style.Alpha;

    FxDrawGlassHighlightAndSheen(window->DrawList, window->Pos, window->Pos + window->Size, window->WindowRounding, rim_a, sheen_a, style.GlassHighlightAngle, is_light, ImDrawFlags_RoundAll);
}

// Core Window Title-Bar Gradient (vertical or horizontal) strictly honoring G2 continuous-curvature top corners!
void ImGui::FxRenderWindowTitleBarGradient(ImGuiWindow* window, const ImRect& title_bar_rect, float window_rounding, bool use_full_window_squircle)
{
    if (window == NULL || window->DrawList == NULL || !window->TitleBarGradient.Enabled)
        return;
    ImGuiContext& g = *GImGui;
    const ImGuiStyle& style = g.Style;
    ImDrawList* dl = window->DrawList;
    const ImGuiTitleBarGradient& tg = window->TitleBarGradient;
    const ImU32 c0 = (tg.ColTop != 0) ? tg.ColTop : GetColorU32(ImGuiCol_TitleBgActive);
    const ImU32 c1 = (tg.ColBottom != 0) ? tg.ColBottom : GetColorU32(ImGuiCol_WindowBg);
    const float angle = tg.Horizontal ? 0.0f : (IM_PI * 0.5f);
    ImDrawGradient grad = ImDrawGradient::Linear(c0, c1, angle);

    const int v0 = dl->VtxBuffer.Size;
    if (use_full_window_squircle)
    {
        dl->PushClipRect(title_bar_rect.Min, title_bar_rect.Max, true);
        dl->AddRectFilled(window->Pos, window->Pos + window->Size, IM_COL32_WHITE, window_rounding, ImDrawFlags_RoundAll);
        dl->PopClipRect();
    }
    else
    {
        dl->AddRectFilled(title_bar_rect.Min, title_bar_rect.Max, IM_COL32_WHITE, window_rounding, window->Collapsed ? ImDrawFlags_RoundAll : ImDrawFlags_RoundTop);
    }
    const int v1 = dl->VtxBuffer.Size;
    if (v1 > v0)
    {
        // Shade across exact title_bar_rect bounds (not full window height!) so vertical gradient completes cleanly across the title bar!
        const ImVec2 span = title_bar_rect.GetSize();
        const float inv_w = (span.x > 1e-4f) ? (1.0f / span.x) : 0.0f;
        const float inv_h = (span.y > 1e-4f) ? (1.0f / span.y) : 0.0f;
        const ImVec4 f0 = ColorConvertU32ToFloat4(c0);
        const ImVec4 f1 = ColorConvertU32ToFloat4(c1);
        for (int vi = v0; vi < v1; vi++)
        {
            const ImVec2& p = dl->VtxBuffer[vi].pos;
            const float t = FxClamp01(tg.Horizontal ? ((p.x - title_bar_rect.Min.x) * inv_w) : ((p.y - title_bar_rect.Min.y) * inv_h));
            const ImVec4 fc(ImLerp(f0.x, f1.x, t), ImLerp(f0.y, f1.y, t), ImLerp(f0.z, f1.z, t), ImLerp(f0.w, f1.w, t) * style.Alpha);
            dl->VtxBuffer[vi].col = ColorConvertFloat4ToU32(fc);
        }
    }
    IM_UNUSED(grad);
}

// Floating Frosted Vertical Gradient Header Mask rendered ON TOP of scrolling content (exact 6.jpg look!):
// Combines progressive 6-band GPU Gaussian blur + 4-band smooth ease-out gradient scrim clipped to exact full-p G2 top corners!
void ImGui::FxRenderFloatingGradientHeader(ImGuiWindow* window, const ImRect& header_rect, const ImGuiTitleBarGradient& grad, float rounding, ImDrawFlags round_flags, ImDrawList* dl_override)
{
    ImDrawList* dl = dl_override ? dl_override : (window ? window->DrawList : NULL);
    if (window == NULL || dl == NULL || header_rect.GetWidth() < 4.0f || header_rect.GetHeight() < 4.0f)
        return;
    ImGuiContext& g = *GImGui;
    const ImGuiStyle& style = g.Style;

    // Resolve exact per-corner top radii matching the Drawer/Window background G2 superellipse pixel-for-pixel!
    float r_tl = (round_flags & ImDrawFlags_RoundTopLeft)  ? rounding : 0.0f;
    float r_tr = (round_flags & ImDrawFlags_RoundTopRight) ? rounding : 0.0f;
    if (ImGuiFxWindowState* wst = FxFindState(g.Fx.WindowStates, g.Fx.WindowMap, window->ID))
    {
        if (wst->HasDrawerCornerRadii)
        {
            r_tl = wst->DrawerCornerRadii.x;
            r_tr = wst->DrawerCornerRadii.y;
        }
    }
    const float r_max = ImMin(ImMax(r_tl, r_tr), header_rect.GetWidth() * 0.5f);
    // Exact Lamé superellipse entry extent p = r * (1 + 0.88 * CornerSmoothing) so header bands NEVER clamp p
    // to a smaller circular curve or fall back to sharp rectangles across the G2 curvature shoulder!
    const float p_max = r_max * (1.0f + 0.88f * FxClamp01(style.CornerSmoothing));
    const float full_max_y = ImMax(window->Pos.y + window->Size.y, header_rect.Min.y + p_max * 2.0f + 4.0f);
    const ImVec4 f0 = ColorConvertU32ToFloat4(grad.ColTop);
    const ImVec4 f1 = ColorConvertU32ToFloat4(grad.ColBottom);

    // 1. True progressive multi-band Gaussian gradient blur (6 contiguous disjoint horizontal strips
    //    decaying smoothly in BOTH BlurRadius and Opacity from top edge down to seamless 0% bottom feather!)
    if (grad.GlassBlur > 0.25f && style.GlassEnabled && (g.IO.BackendFlags & ImGuiBackendFlags_RendererHasLiquidGlass) != 0)
    {
        const float h_tot = header_rect.GetHeight();
        static const float kBlurY[7]   = { 0.00f, 0.24f, 0.44f, 0.62f, 0.77f, 0.90f, 1.00f };
        static const float kBlurMul[6] = { 1.35f, 1.05f, 0.78f, 0.52f, 0.30f, 0.14f };
        static const float kAlphaMul[6]= { 1.00f, 0.86f, 0.66f, 0.44f, 0.23f, 0.09f };

        for (int bi = 0; bi < 6; bi++)
        {
            const float by0 = ImFloor(header_rect.Min.y + h_tot * kBlurY[bi]);
            const float by1 = (bi == 5) ? ImCeil(header_rect.Max.y) : ImFloor(header_rect.Min.y + h_tot * kBlurY[bi + 1]);
            if (by1 <= by0 + 0.5f)
                continue;
            dl->PushClipRect(ImVec2(header_rect.Min.x, by0), ImVec2(header_rect.Max.x, by1), true);
            ImGuiLiquidGlassParams lp;
            lp.RectMin = header_rect.Min;
            lp.RectMax = ImVec2(header_rect.Max.x, full_max_y);
            lp.CornerRadii = ImVec4(r_tl, r_tr, 0.0f, 0.0f);
            lp.CornerSmoothing = style.CornerSmoothing;
            lp.BlurRadius = ImMax(grad.GlassBlur * kBlurMul[bi], 0.72f);
            lp.RefractionHeight = 1.0f;
            lp.RefractionAmount = 0.0f;
            lp.DepthEffect = 0.0f;
            lp.ChromaticAberration = 0.0f;
            lp.Saturation = 1.0f + 0.08f * kAlphaMul[bi];
            lp.LuminanceMapIntensity = 0.0f;
            lp.Brightness = 0.0f;
            lp.RimAlpha = 0.0f;
            lp.InnerShadowAlpha = 0.0f;
            lp.TintColor = ImVec4(f0.x, f0.y, f0.z, 0.0f);
            lp.Opacity = kAlphaMul[bi] * style.Alpha;
            dl->AddLiquidGlass(lp);
            dl->PopClipRect();
        }
    }

    // 2. Smooth 4-band ease-out vertical gradient scrim (creamy opaque top -> seamless transparent feather into body below)
    if (grad.Horizontal)
    {
        const int v0 = dl->VtxBuffer.Size;
        ImVector<ImVec2> hpts;
        FxBuildContinuousRectPointsPerCorner(header_rect.Min, ImVec2(header_rect.Max.x, full_max_y), ImVec4(r_tl, r_tr, 0.0f, 0.0f), style.CornerSmoothing, hpts);
        dl->PushClipRect(header_rect.Min, header_rect.Max, true);
        if (hpts.Size >= 3) dl->AddConvexPolyFilled(hpts.Data, hpts.Size, IM_COL32_WHITE);
        dl->PopClipRect();
        const float inv_w = 1.0f / ImMax(header_rect.GetWidth(), 1.0f);
        for (int vi = v0; vi < dl->VtxBuffer.Size; vi++)
        {
            const float t = FxClamp01((dl->VtxBuffer[vi].pos.x - header_rect.Min.x) * inv_w);
            dl->VtxBuffer[vi].col = ColorConvertFloat4ToU32(ImVec4(ImLerp(f0.x, f1.x, t), ImLerp(f0.y, f1.y, t), ImLerp(f0.z, f1.z, t), ImLerp(f0.w, f1.w, t) * style.Alpha));
        }
        return;
    }

    const float stops_y[5] = { 0.00f, 0.38f, 0.66f, 0.86f, 1.00f };
    const float stops_t[5] = { 0.00f, 0.14f, 0.50f, 0.84f, 1.00f };
    const float h = header_rect.GetHeight();
    auto eval_stop = [&](int idx) -> ImU32
    {
        const float t = stops_t[idx];
        return ColorConvertFloat4ToU32(ImVec4(ImLerp(f0.x, f1.x, t), ImLerp(f0.y, f1.y, t), ImLerp(f0.z, f1.z, t), ImLerp(f0.w, f1.w, t) * style.Alpha));
    };

    ImVector<ImVec2> cap_pts;
    if (r_max >= 0.5f)
        FxBuildContinuousRectPointsPerCorner(header_rect.Min, ImVec2(header_rect.Max.x, full_max_y), ImVec4(r_tl, r_tr, 0.0f, 0.0f), style.CornerSmoothing, cap_pts);

    // Draw top G2 continuous-curvature bands by clipping the exact full-p superellipse cap cleanly to every overlapping band!
    for (int b = 0; b < 4; b++)
    {
        const float y0 = header_rect.Min.y + h * stops_y[b];
        const float y1 = header_rect.Min.y + h * stops_y[b + 1];
        if (y1 <= y0 + 0.1f)
            continue;
        const ImU32 top_c = eval_stop(b);
        const ImU32 bot_c = eval_stop(b + 1);
        if (y0 < header_rect.Min.y + p_max + 2.0f && cap_pts.Size >= 3)
        {
            const int v0 = dl->VtxBuffer.Size;
            dl->PushClipRect(ImVec2(header_rect.Min.x, y0), ImVec2(header_rect.Max.x, y1), true);
            dl->AddConvexPolyFilled(cap_pts.Data, cap_pts.Size, IM_COL32_WHITE);
            dl->PopClipRect();
            const ImVec4 c_top = ColorConvertU32ToFloat4(top_c);
            const ImVec4 c_bot = ColorConvertU32ToFloat4(bot_c);
            const float inv_bh = 1.0f / ImMax(y1 - y0, 1.0f);
            for (int vi = v0; vi < dl->VtxBuffer.Size; vi++)
            {
                const float t = FxClamp01((dl->VtxBuffer[vi].pos.y - y0) * inv_bh);
                dl->VtxBuffer[vi].col = ColorConvertFloat4ToU32(ImVec4(ImLerp(c_top.x, c_bot.x, t), ImLerp(c_top.y, c_bot.y, t), ImLerp(c_top.z, c_bot.z, t), ImLerp(c_top.w, c_bot.w, t)));
            }
        }
        else
        {
            dl->AddRectFilledMultiColor(ImVec2(header_rect.Min.x, y0), ImVec2(header_rect.Max.x, y1), top_c, top_c, bot_c, bot_c);
        }
    }
}

// Zero-overlap, translucent-safe, anti-aliased curved rounded-cap ribbon helper for the external corner resize wrap
static void FxDrawCurvedPillStroke(ImDrawList* dl, const ImVec2* pts, const ImVec2* norms, int count, float thickness, ImU32 col, const ImVec2& offset = ImVec2(0.0f, 0.0f))
{
    if (count < 2 || thickness <= 0.25f || (col & IM_COL32_A_MASK) == 0)
        return;

    const float hw = thickness * 0.5f;
    const float aa = 1.0f;
    const int cap_segs = 8;
    const ImVec2 uv = dl->_Data->TexUvWhitePixel;
    const ImU32 col_zero = col & ~IM_COL32_A_MASK;

    ImVec2 t0 = pts[0] - pts[1];
    const float l0 = sqrtf(t0.x * t0.x + t0.y * t0.y);
    t0 = (l0 > 1e-5f) ? ImVec2(t0.x / l0, t0.y / l0) : ImVec2(0.0f, -1.0f);

    ImVec2 t1 = pts[count - 1] - pts[count - 2];
    const float l1 = sqrtf(t1.x * t1.x + t1.y * t1.y);
    t1 = (l1 > 1e-5f) ? ImVec2(t1.x / l1, t1.y / l1) : ImVec2(-1.0f, 0.0f);

    // 1. Solid body quad strip + two non-overlapping semicircle endcaps
    const int body_vtx = count * 2;
    const int cap_vtx = (cap_segs + 2) * 2;
    const int solid_idx = (count - 1) * 6 + cap_segs * 3 * 2;
    dl->PrimReserve(solid_idx, body_vtx + cap_vtx);
    const unsigned int v_body = dl->_VtxCurrentIdx;

    for (int i = 0; i < count; i++)
    {
        const ImVec2 p = pts[i] + offset;
        const ImVec2 d = norms[i] * hw;
        dl->PrimWriteVtx(p + d, uv, col);
        dl->PrimWriteVtx(p - d, uv, col);
    }
    for (int i = 0; i < count - 1; i++)
    {
        const unsigned int a = v_body + (unsigned int)i * 2;
        const unsigned int b = a + 2;
        dl->PrimWriteIdx((ImDrawIdx)(a + 0)); dl->PrimWriteIdx((ImDrawIdx)(b + 0)); dl->PrimWriteIdx((ImDrawIdx)(b + 1));
        dl->PrimWriteIdx((ImDrawIdx)(a + 0)); dl->PrimWriteIdx((ImDrawIdx)(b + 1)); dl->PrimWriteIdx((ImDrawIdx)(a + 1));
    }

    // Start semicircle cap
    const unsigned int v_cap0 = dl->_VtxCurrentIdx;
    const ImVec2 c0 = pts[0] + offset;
    dl->PrimWriteVtx(c0, uv, col);
    for (int s = 0; s <= cap_segs; s++)
    {
        const float a = (float)s / (float)cap_segs * IM_PI;
        const ImVec2 dir = norms[0] * cosf(a) + t0 * sinf(a);
        dl->PrimWriteVtx(c0 + dir * hw, uv, col);
    }
    for (int s = 0; s < cap_segs; s++)
    {
        dl->PrimWriteIdx((ImDrawIdx)v_cap0);
        dl->PrimWriteIdx((ImDrawIdx)(v_cap0 + 1 + s));
        dl->PrimWriteIdx((ImDrawIdx)(v_cap0 + 2 + s));
    }

    // End semicircle cap
    const unsigned int v_cap1 = dl->_VtxCurrentIdx;
    const ImVec2 c1 = pts[count - 1] + offset;
    dl->PrimWriteVtx(c1, uv, col);
    for (int s = 0; s <= cap_segs; s++)
    {
        const float a = (float)s / (float)cap_segs * IM_PI;
        const ImVec2 dir = norms[count - 1] * cosf(a) + t1 * sinf(a);
        dl->PrimWriteVtx(c1 + dir * hw, uv, col);
    }
    for (int s = 0; s < cap_segs; s++)
    {
        dl->PrimWriteIdx((ImDrawIdx)v_cap1);
        dl->PrimWriteIdx((ImDrawIdx)(v_cap1 + 1 + s));
        dl->PrimWriteIdx((ImDrawIdx)(v_cap1 + 2 + s));
    }

    // 2. Smooth 1px anti-aliased fringe along outer edge, inner edge, and both rounded caps
    const int ring_n = count * 2 + (cap_segs - 1) * 2;
    dl->PrimReserve(ring_n * 6, ring_n * 2);
    const unsigned int v_aa = dl->_VtxCurrentIdx;
    auto push_aa = [&](const ImVec2& p, const ImVec2& n)
    {
        dl->PrimWriteVtx(p, uv, col);
        dl->PrimWriteVtx(p + n * aa, uv, col_zero);
    };
    for (int i = 0; i < count; i++)
        push_aa(pts[i] + offset + norms[i] * hw, norms[i]);
    for (int s = 1; s < cap_segs; s++)
    {
        const float a = (float)s / (float)cap_segs * IM_PI;
        const ImVec2 dir = norms[count - 1] * cosf(a) + t1 * sinf(a);
        push_aa(c1 + dir * hw, dir);
    }
    for (int i = count - 1; i >= 0; i--)
        push_aa(pts[i] + offset - norms[i] * hw, -norms[i]);
    for (int s = cap_segs - 1; s >= 1; s--)
    {
        const float a = (float)s / (float)cap_segs * IM_PI;
        const ImVec2 dir = norms[0] * cosf(a) + t0 * sinf(a);
        push_aa(c0 + dir * hw, dir);
    }
    for (int i = 0; i < ring_n; i++)
    {
        const unsigned int j = (unsigned int)((i + 1) % ring_n);
        const unsigned int a0 = v_aa + (unsigned int)i * 2;
        const unsigned int b0 = v_aa + j * 2;
        dl->PrimWriteIdx((ImDrawIdx)(a0 + 0)); dl->PrimWriteIdx((ImDrawIdx)(b0 + 0)); dl->PrimWriteIdx((ImDrawIdx)(b0 + 1));
        dl->PrimWriteIdx((ImDrawIdx)(a0 + 0)); dl->PrimWriteIdx((ImDrawIdx)(b0 + 1)); dl->PrimWriteIdx((ImDrawIdx)(a0 + 1));
    }
}

// External rounded corner wrap resize handle ("外置包圆，不贴边"):
// - Active on ALL 4 corners (0=TL, 1=TR, 2=BL, 3=BR)
// - Hidden when mouse is not near (zero visual clutter at rest!)
// - Smoothly reveals on mouse proximity/hover/drag, and lingers for ~0.65s after mouse leaves before smoothly fading out!
void ImGui::FxRenderWindowResizeGrip(ImGuiWindow* window, int resize_grip_n, bool is_hovered, bool is_held)
{
    if (window == NULL || window->DrawList == NULL || resize_grip_n < 0 || resize_grip_n > 3)
        return;

    ImGuiContext& g = *GImGui;
    const ImGuiStyle& style = g.Style;
    const float w = window->Size.x;
    const float h = window->Size.y;
    if (w < 24.0f || h < 24.0f)
        return;

    const float sx = (resize_grip_n == 1 || resize_grip_n == 3) ? 1.0f : -1.0f;
    const float sy = (resize_grip_n == 2 || resize_grip_n == 3) ? 1.0f : -1.0f;
    const ImVec2 corner_pt((sx > 0.0f) ? (window->Pos.x + w) : window->Pos.x, (sy > 0.0f) ? (window->Pos.y + h) : window->Pos.y);

    // Proximity detection: reveal when mouse comes within ~34px of this corner (while window is hovered or unobstructed)
    bool near_corner = is_hovered || is_held;
    if (!near_corner && IsMousePosValid(&g.IO.MousePos) && (g.HoveredWindow == NULL || g.HoveredWindow->RootWindow == window->RootWindow))
    {
        const float dx = g.IO.MousePos.x - corner_pt.x;
        const float dy = g.IO.MousePos.y - corner_pt.y;
        const float prox_r = (FxIsTouchInput() ? 42.0f : 34.0f) * FxGetUiScale();
        if (dx * dx + dy * dy <= prox_r * prox_r)
            near_corner = true;
    }

    ImGuiFxWindowState* st = FxFindState(g.Fx.WindowStates, g.Fx.WindowMap, window->ID);
    if (st == NULL && !near_corner)
        return;
    if (st == NULL)
    {
        st = FxGetOrCreateState(g.Fx.WindowStates, g.Fx.WindowMap, window->ID, NULL);
        st->WindowID = window->ID;
        st->AppearSettled = true;
        st->ProgressVal = 1.0f;
    }
    st->LastFrameTouched = g.FrameCount;

    const float dt = ImClamp(g.IO.DeltaTime, 1e-4f, 0.1f);
    if (near_corner)
        st->ResizeCornerTimer[resize_grip_n] = 0.65f; // Linger calmly for 0.65s after mouse leaves!
    else if (st->ResizeCornerTimer[resize_grip_n] > 0.0f)
        st->ResizeCornerTimer[resize_grip_n] = ImMax(0.0f, st->ResizeCornerTimer[resize_grip_n] - dt);

    const float target_reveal = (near_corner || st->ResizeCornerTimer[resize_grip_n] > 0.0f) ? 1.0f : 0.0f;
    FxStepSpring1D(st->ResizeCornerRevealVal[resize_grip_n], st->ResizeCornerRevealVel[resize_grip_n], target_reveal, ImGuiSpring(320.0f, 0.82f), dt, 1e-3f, 5e-3f);
    const float reveal = FxClamp01(st->ResizeCornerRevealVal[resize_grip_n]);
    if (reveal <= 0.005f)
        return;

    const ImGuiID anim_base = window->ID ^ ((ImGuiID)(resize_grip_n + 1) * 0x6C8E9CF5u);
    const float hover_t = FxClamp01(AnimSpring(anim_base ^ 0x11u, (is_hovered || is_held) ? 1.0f : 0.0f, ImGuiSpring::Crisp(0.22f)));
    const float held_t  = FxClamp01(AnimSpring(anim_base ^ 0x22u, is_held ? 1.0f : 0.0f, ImGuiSpring::Crisp(0.20f)));

    const ImVec4 c_rest   = style.Colors[ImGuiCol_ResizeGrip];
    const ImVec4 c_hover  = style.Colors[ImGuiCol_ResizeGripHovered];
    const ImVec4 c_active = style.Colors[ImGuiCol_ResizeGripActive];
    const float base_a = ImMax(c_rest.w, 0.42f);
    ImVec4 col_v(
        ImLerp(ImLerp(c_rest.x, c_hover.x, hover_t), c_active.x, held_t),
        ImLerp(ImLerp(c_rest.y, c_hover.y, hover_t), c_active.y, held_t),
        ImLerp(ImLerp(c_rest.z, c_hover.z, hover_t), c_active.z, held_t),
        ImLerp(ImLerp(base_a, c_hover.w, hover_t), c_active.w, held_t) * reveal * style.Alpha);
    if (col_v.w <= 0.004f)
        return;

    const float min_half = ImMin(w, h) * 0.5f;
    const float r_win = ImClamp(window->WindowRounding, 0.0f, min_half);
    const float smoothing = FxClamp01(style.CornerSmoothing);

    // Match the EXACT Lamé superellipse (p, n) used by FxBuildContinuousRectPoints()
    // so all 4 corner floating arcs maintain a mathematically uniform concentric air gap!
    const bool use_superellipse = (r_win >= 2.0f && smoothing > 0.01f);
    const float r_base = ImMax(r_win, 10.0f);
    const float p_ext = use_superellipse
        ? ImMin(r_win * (1.0f + 0.88f * smoothing), min_half)
        : ImMin(r_base, min_half * 0.72f);
    float exp_p = 1.0f;
    if (use_superellipse && p_ext > r_win * 1.02f)
    {
        const float dr = ImClamp(0.29289322f * (r_win / p_ext), 0.05f, 0.45f);
        const float n_exp = -0.69314718f / logf(1.0f - dr);
        exp_p = 2.0f / n_exp;
    }

    const float cx = (sx > 0.0f) ? (window->Pos.x + w - p_ext) : (window->Pos.x + p_ext);
    const float cy = (sy > 0.0f) ? (window->Pos.y + h - p_ext) : (window->Pos.y + p_ext);

    // Floating concentric external arc with smooth outward breath on reveal/hover/drag
    const float size_t    = FxClamp01((ImMin(w, h) - 140.0f) / 140.0f);
    const float thickness = ImLerp(ImLerp(4.2f, 5.4f, hover_t), 6.2f, held_t) * (0.72f + 0.28f * reveal);
    const float air_gap   = (ImLerp(3.8f, 5.8f, size_t) + 1.4f * hover_t + 1.6f * held_t) * (0.55f + 0.45f * reveal);
    const float out_off   = air_gap + thickness * 0.5f;

    const float trim = use_superellipse ? ImLerp(0.14f, 0.08f, ImMax(hover_t, held_t)) : 0.0f;
    const float theta_min = trim * (IM_PI * 0.5f);
    const float theta_max = (1.0f - trim) * (IM_PI * 0.5f);

    const int arc_segs = 22;
    const int total_pts = use_superellipse ? (arc_segs + 1) : (arc_segs + 3);
    ImVec2 pts[25];
    ImVec2 norms[25];

    int write_i = 0;
    if (!use_superellipse)
    {
        const float arm = ImLerp(ImLerp(4.0f, 6.0f, hover_t), 7.5f, held_t);
        pts[write_i] = ImVec2(cx + sx * (p_ext + out_off), cy - sy * arm);
        norms[write_i] = ImVec2(sx, 0.0f);
        write_i++;
    }

    for (int i = 0; i <= arc_segs; i++)
    {
        const float t = (float)i / (float)arc_segs;
        const float theta = theta_min + (theta_max - theta_min) * t;
        const float ct = cosf(theta);
        const float st_s = sinf(theta);
        const float u = (ct > 1e-6f) ? powf(ct, exp_p) : 0.0f;
        const float v = (st_s > 1e-6f) ? powf(st_s, exp_p) : 0.0f;

        float nx = 1.0f, ny = 0.0f;
        if (theta <= 1e-5f)                   { nx = 1.0f; ny = 0.0f; }
        else if (theta >= IM_PI * 0.5f - 1e-5f){ nx = 0.0f; ny = 1.0f; }
        else
        {
            const float du = -exp_p * powf(ct, exp_p - 1.0f) * st_s;
            const float dv =  exp_p * powf(st_s, exp_p - 1.0f) * ct;
            const float inv_l = 1.0f / ImMax(sqrtf(du * du + dv * dv), 1e-6f);
            nx =  dv * inv_l;
            ny = -du * inv_l;
        }

        norms[write_i] = ImVec2(sx * nx, sy * ny);
        pts[write_i] = ImVec2(
            cx + sx * (p_ext * u + out_off * nx),
            cy + sy * (p_ext * v + out_off * ny));
        write_i++;
    }

    if (!use_superellipse)
    {
        const float arm = ImLerp(ImLerp(4.0f, 6.0f, hover_t), 7.5f, held_t);
        pts[write_i] = ImVec2(cx - sx * arm, cy + sy * (p_ext + out_off));
        norms[write_i] = ImVec2(0.0f, sy);
        write_i++;
    }

    ImDrawList* dl = window->DrawList;
    const bool is_child = (window->Flags & ImGuiWindowFlags_ChildWindow) != 0;
    if (!is_child)
        dl->PushClipRectFullScreen();

    // 1. Subtle soft ambient drop shadow beneath the floating concentric arc
    const float sh_alpha = (0.14f + 0.14f * hover_t + 0.08f * held_t) * col_v.w;
    FxDrawCurvedPillStroke(dl, pts, norms, total_pts, thickness + 2.6f, IM_COL32(0, 0, 0, (int)(sh_alpha * 255.0f + 0.5f)), ImVec2(0.0f, 1.5f));

    // 2. Clean pure floating rounded-cap concentric arc (detached cleanly from the window border!)
    FxDrawCurvedPillStroke(dl, pts, norms, total_pts, thickness, ColorConvertFloat4ToU32(col_v));

    if (!is_child)
        dl->PopClipRect();
}

// Optimized external floating rounded-cap edge resize bar (Left=0, Right=1, Top=2, Bottom=3):
// Replaces Dear ImGui's harsh raw cyan edge stroke with a sleek detached pill bar, soft shadow,
// smooth spring hover/active swell & delayed fade-out matching the 4 external corner arcs!
void ImGui::FxRenderWindowResizeBorder(ImGuiWindow* window, int border_n, bool is_hovered, bool is_held)
{
    if (window == NULL || window->DrawList == NULL || border_n < 0 || border_n > 3)
        return;

    ImGuiContext& g = *GImGui;
    const ImGuiStyle& style = g.Style;
    const float w = window->Size.x;
    const float h = window->Size.y;
    if (w < 32.0f || h < 32.0f)
        return;

    ImGuiFxWindowState* st = FxFindState(g.Fx.WindowStates, g.Fx.WindowMap, window->ID);
    if (st == NULL && !is_hovered && !is_held)
        return;
    if (st == NULL)
    {
        st = FxGetOrCreateState(g.Fx.WindowStates, g.Fx.WindowMap, window->ID, NULL);
        st->WindowID = window->ID;
        st->AppearSettled = true;
        st->ProgressVal = 1.0f;
    }
    st->LastFrameTouched = g.FrameCount;

    const float dt = ImClamp(g.IO.DeltaTime, 1e-4f, 0.1f);
    if (is_hovered || is_held)
        st->ResizeBorderTimer[border_n] = 0.45f;
    else if (st->ResizeBorderTimer[border_n] > 0.0f)
        st->ResizeBorderTimer[border_n] = ImMax(0.0f, st->ResizeBorderTimer[border_n] - dt);

    const float target_reveal = (is_hovered || is_held || st->ResizeBorderTimer[border_n] > 0.0f) ? 1.0f : 0.0f;
    FxStepSpring1D(st->ResizeBorderRevealVal[border_n], st->ResizeBorderRevealVel[border_n], target_reveal, ImGuiSpring(340.0f, 0.84f), dt, 1e-3f, 5e-3f);
    const float reveal = FxClamp01(st->ResizeBorderRevealVal[border_n]);
    if (reveal <= 0.005f)
        return;

    const ImGuiID anim_id = window->ID ^ ((ImGuiID)(border_n + 11) * 0x51F7D3A9u);
    const float held_t = FxClamp01(AnimSpring(anim_id, is_held ? 1.0f : 0.0f, ImGuiSpring::Crisp(0.20f)));

    const ImVec4 c_hover  = style.Colors[ImGuiCol_ResizeGripHovered];
    const ImVec4 c_active = style.Colors[ImGuiCol_ResizeGripActive];
    const ImVec4 col_v(
        ImLerp(c_hover.x, c_active.x, held_t),
        ImLerp(c_hover.y, c_active.y, held_t),
        ImLerp(c_hover.z, c_active.z, held_t),
        ImLerp(c_hover.w * 0.85f, c_active.w, held_t) * reveal * style.Alpha);
    if (col_v.w <= 0.004f)
        return;

    const float thickness = ImLerp(3.8f, 5.2f, held_t) * (0.72f + 0.28f * reveal);
    const float air_gap   = (4.2f + 1.4f * held_t) * (0.55f + 0.45f * reveal);
    const float out_off   = air_gap + thickness * 0.5f;

    const bool is_vert = (border_n == 0 || border_n == 1); // Left / Right edge -> vertical bar
    const float edge_len = is_vert ? h : w;
    const float safe_len = ImMax(edge_len - window->WindowRounding * 2.2f, 20.0f);
    const float bar_len  = ImClamp(safe_len * (0.36f + 0.14f * held_t), ImMin(32.0f, safe_len), ImMin(116.0f, safe_len)) * (0.65f + 0.35f * reveal);

    // Subtly track pointer position along the edge while hovered/held (clamped cleanly away from corners!)
    float center_coord = is_vert ? (window->Pos.y + h * 0.5f) : (window->Pos.x + w * 0.5f);
    if ((is_hovered || is_held) && IsMousePosValid(&g.IO.MousePos))
    {
        const float min_c = (is_vert ? window->Pos.y : window->Pos.x) + window->WindowRounding + bar_len * 0.5f + 4.0f;
        const float max_c = (is_vert ? (window->Pos.y + h) : (window->Pos.x + w)) - window->WindowRounding - bar_len * 0.5f - 4.0f;
        if (max_c > min_c)
        {
            const float target_c = ImClamp(is_vert ? g.IO.MousePos.y : g.IO.MousePos.x, min_c, max_c);
            center_coord = ImLerp(center_coord, target_c, 0.35f);
        }
    }

    ImVec2 pts[2], norms[2];
    if (border_n == 0) // Left
    {
        const float x = window->Pos.x - out_off;
        pts[0] = ImVec2(x, center_coord - bar_len * 0.5f);
        pts[1] = ImVec2(x, center_coord + bar_len * 0.5f);
        norms[0] = norms[1] = ImVec2(-1.0f, 0.0f);
    }
    else if (border_n == 1) // Right
    {
        const float x = window->Pos.x + w + out_off;
        pts[0] = ImVec2(x, center_coord - bar_len * 0.5f);
        pts[1] = ImVec2(x, center_coord + bar_len * 0.5f);
        norms[0] = norms[1] = ImVec2(1.0f, 0.0f);
    }
    else if (border_n == 2) // Top
    {
        const float y = window->Pos.y - out_off;
        pts[0] = ImVec2(center_coord - bar_len * 0.5f, y);
        pts[1] = ImVec2(center_coord + bar_len * 0.5f, y);
        norms[0] = norms[1] = ImVec2(0.0f, -1.0f);
    }
    else // Bottom
    {
        const float y = window->Pos.y + h + out_off;
        pts[0] = ImVec2(center_coord - bar_len * 0.5f, y);
        pts[1] = ImVec2(center_coord + bar_len * 0.5f, y);
        norms[0] = norms[1] = ImVec2(0.0f, 1.0f);
    }

    ImDrawList* dl = window->DrawList;
    const bool is_child = (window->Flags & ImGuiWindowFlags_ChildWindow) != 0;
    if (!is_child)
        dl->PushClipRectFullScreen();

    const float sh_a = (0.14f + 0.12f * held_t) * col_v.w;
    FxDrawCurvedPillStroke(dl, pts, norms, 2, thickness + 2.4f, IM_COL32(0, 0, 0, (int)(sh_a * 255.0f + 0.5f)), ImVec2(0.0f, 1.4f));
    FxDrawCurvedPillStroke(dl, pts, norms, 2, thickness, ColorConvertFloat4ToU32(col_v));

    if (!is_child)
        dl->PopClipRect();
}

// Content controls stay clean & flat per Twin (Card / ConfigItem / PaneRow never draw glass outlines on every frame)
void ImGui::FxRenderFrameGlassOverlay(ImDrawList* dl, const ImVec2& p_min, const ImVec2& p_max, ImU32 fill_col, float rounding, ImDrawFlags flags)
{
    IM_UNUSED(dl);
    IM_UNUSED(p_min);
    IM_UNUSED(p_max);
    IM_UNUSED(fill_col);
    IM_UNUSED(rounding);
    IM_UNUSED(flags);
}

// iOS 26/27 Liquid Capsule Slider & VSlider rendering:
// - Underlying track flattened into a sleek slim pill progress bar with elastic rubber-band over-drag stretch
// - Thumb is a PURE, uncluttered mini horizontal Liquid Capsule (no text cramped inside!): snow-white floating pill at rest
//   -> swells into a bright, crystal-clear Optical Liquid Glass lens magnifying the progress track when pressed/dragged!
// - Value text readout sits cleanly in a dedicated right-aligned in-place slot beside the track (zero overlap with adjacent sliders!)
// Maps a point through all currently active ImDrawList::_FxStack scopes & item CustomFx (used to anchor foreground callouts on warped sliders!).
static ImVec2 FxApplyActiveScopesToPoint(const ImDrawList* dl, const ImGuiWindow* window, const ImVec2& pt)
{
    ImVec2 p = pt;
    if (window != NULL && window->DC.FxItemTracker.Active && window->DC.FxItemTracker.HasCustomFx)
    {
        const ImDrawFx& fx = window->DC.FxItemTracker.CustomFx;
        if (fx.Warp.IsActive()) p = fx.Warp.Apply(p);
        if (!fx.Transform.IsIdentity()) p = fx.Transform.Apply(p);
    }
    if (dl != NULL)
    {
        for (int i = dl->_FxStack.Size - 1; i >= 0; i--)
        {
            const ImDrawFx& fx = dl->_FxStack[i].Fx;
            if (fx.Warp.IsActive()) p = fx.Warp.Apply(p);
            if (!fx.Transform.IsIdentity()) p = fx.Transform.Apply(p);
        }
    }
    return p;
}

// Shear-free Twin LiquidDrag elastic droplet transform (ZERO diagonal parallelogram rotation/shear!):
// - Free 360-deg damped translation toward pointer + uniform plump press swell
// - Pure axis-aligned elastic stretch along X/Y proportional to drag components so horizontal/vertical
//   drags elongate gracefully while diagonal drags stay 100% upright, free & buoyant (zero crooked leaning!).
static ImDrawTransform FxMakeDirectionalDropletTransform(const ImVec2& center, const ImVec2& shift, float base_scale, const ImVec2& drag, float max_stretch, float perp_squash_ratio, float drag_norm_px)
{
    const float dlen = sqrtf(drag.x * drag.x + drag.y * drag.y);
    if (dlen > 0.25f && max_stretch > 1e-4f)
    {
        const float ax = fabsf(drag.x) / dlen;
        const float ay = fabsf(drag.y) / dlen;
        const float ax2 = ax * ax;
        const float ay2 = ay * ay;
        const float mag = tanhf(dlen / ImMax(drag_norm_px, 1.0f));
        const float sx = base_scale * (1.0f + max_stretch * mag * (ax2 - perp_squash_ratio * ay2));
        const float sy = base_scale * (1.0f + max_stretch * mag * (ay2 - perp_squash_ratio * ax2));
        return ImDrawTransform::Translate(shift) * ImDrawTransform::Scale(ImVec2(sx, sy), center);
    }
    return ImDrawTransform::Translate(shift) * ImDrawTransform::Scale(ImVec2(base_scale, base_scale), center);
}

// Truly circular, zero-streak 4-ring Gaussian optical light-scatter centered at the mouse cursor position:
// - Subdivides straight perimeter edges (<= 12px) so wide combos/buttons NEVER develop stretched horizontal highlight bars!
// - Places inner rings at TRUE circular radii clamped to the exact G2 continuous squircle contour, rendered BEHIND text/icons.
// - Calm, silky Twin/Apple optical falloff tuned cleanly for BOTH Dark and Light themes.
static void FxDrawCursorLightScatter(ImDrawList* dl, const ImRect& bb, const ImVec2& mouse_pos, float intensity, float rounding, bool is_light_theme, ImDrawFlags round_flags)
{
    const float w = bb.GetWidth();
    const float h = bb.GetHeight();
    if (dl == NULL || w <= 2.0f || h <= 2.0f || intensity <= 0.005f)
        return;

    const float p = FxClamp01(intensity);
    const float r = ImMin(ImMax(rounding, 0.0f), ImMin(w, h) * 0.5f);
    const float smoothing = (dl->_Data != NULL) ? dl->_Data->CornerSmoothing : 0.75f;

    ImVector<ImVec2> raw_ring;
    FxBuildContinuousRectPoints(bb.Min, bb.Max, r, smoothing, round_flags, raw_ring);
    if (raw_ring.Size < 3)
        return;

    // Subdivide long straight perimeter edges (e.g. top/bottom of wide Combo/Button) so radial triangulation stays 100% circular & streak-free!
    ImVector<ImVec2> ring;
    ring.reserve(raw_ring.Size * 2);
    const float max_edge = 12.0f;
    for (int i = 0; i < raw_ring.Size; i++)
    {
        const ImVec2& a = raw_ring[i];
        const ImVec2& b = raw_ring[(i + 1) % raw_ring.Size];
        ring.push_back(a);
        const float dx = b.x - a.x;
        const float dy = b.y - a.y;
        const float len = sqrtf(dx * dx + dy * dy);
        if (len > max_edge)
        {
            const int segs = ImClamp((int)ceilf(len / max_edge), 2, 36);
            for (int k = 1; k < segs; k++)
            {
                const float t = (float)k / (float)segs;
                ring.push_back(ImVec2(a.x + dx * t, a.y + dy * t));
            }
        }
    }
    const int n = ring.Size;
    if (n < 3)
        return;

    // Clamp mesh hub strictly inside convex squircle interior; measure true radial falloff from actual mouse_pos!
    const float inset = ImMin(r * 0.40f, ImMin(w, h) * 0.20f);
    const ImVec2 hub(ImClamp(mouse_pos.x, bb.Min.x + inset, bb.Max.x - inset), ImClamp(mouse_pos.y, bb.Min.y + inset, bb.Max.y - inset));
    const ImVec2 uv = dl->_Data->TexUvWhitePixel;

    // Circular optical bloom radius (strictly round, independent of wide control aspect ratio!)
    const float r_max = ImClamp(ImMin(w, h) * 1.95f, 44.0f, 88.0f);
    const float sigma = r_max * 0.45f;
    const float inv_2s2 = 0.5f / (sigma * sigma);

    auto eval_scatter_col = [&](const ImVec2& pt) -> ImU32
    {
        const float dx = pt.x - mouse_pos.x;
        const float dy = pt.y - mouse_pos.y;
        const float d2 = dx * dx + dy * dy;
        const float d = sqrtf(d2);
        if (d >= r_max)
            return IM_COL32(255, 255, 255, 0);
        // Smooth Gaussian multiplied by smoothstep fade-to-zero at r_max (zero hard ring boundary!)
        const float u = 1.0f - (d / r_max);
        const float env = u * u * (3.0f - 2.0f * u);
        const float g = expf(-d2 * inv_2s2) * env;
        if (is_light_theme)
        {
            const float core = g * g;
            const float halo = g * (1.0f - 0.55f * core);
            const float alpha = FxClamp01((0.40f * core + 0.10f * halo) * p);
            const float sky_mix = FxClamp01(halo * 1.15f * (1.0f - core * 0.85f));
            const int cr = (int)(ImLerp(255.0f, 138.0f, sky_mix) + 0.5f);
            const int cg = (int)(ImLerp(255.0f, 188.0f, sky_mix) + 0.5f);
            const int cb = 255;
            return IM_COL32(cr, cg, cb, (int)(alpha * 255.0f + 0.5f));
        }
        else
        {
            // Calm, silky cool-white radial wash (no harsh white center streak!)
            const float alpha = FxClamp01((0.14f * g) * p);
            const int cr = (int)(ImLerp(192.0f, 246.0f, g) + 0.5f);
            const int cg = (int)(ImLerp(222.0f, 251.0f, g) + 0.5f);
            const int cb = 255;
            return IM_COL32(cr, cg, cb, (int)(alpha * 255.0f + 0.5f));
        }
    };

    const float r_fracs[3] = { 0.24f, 0.52f, 0.82f };
    const float l_fracs[3] = { 0.30f, 0.62f, 0.88f };

    dl->PrimReserve(n * 21, 1 + n * 4);
    const unsigned int v_hub = dl->_VtxCurrentIdx;
    const unsigned int v_r1  = v_hub + 1;
    const unsigned int v_r2  = v_r1 + (unsigned int)n;
    const unsigned int v_r3  = v_r2 + (unsigned int)n;

    dl->PrimWriteVtx(hub, uv, eval_scatter_col(hub));
    for (int ring_idx = 0; ring_idx < 3; ring_idx++)
    {
        const float rf = r_max * r_fracs[ring_idx];
        const float lf = l_fracs[ring_idx];
        for (int i = 0; i < n; i++)
        {
            const float dx = ring[i].x - hub.x;
            const float dy = ring[i].y - hub.y;
            const float len = sqrtf(dx * dx + dy * dy);
            const float d = (len > 1e-4f) ? ImMin(len * lf, rf) : 0.0f;
            const float t = (len > 1e-4f) ? (d / len) : 0.0f;
            const ImVec2 pt(hub.x + dx * t, hub.y + dy * t);
            dl->PrimWriteVtx(pt, uv, eval_scatter_col(pt));
        }
    }
    for (int i = 0; i < n; i++)
        dl->PrimWriteVtx(ring[i], uv, eval_scatter_col(ring[i]));

    for (int i = 0; i < n; i++)
    {
        const unsigned int j = (unsigned int)((i + 1) % n);
        // Center fan: hub -> r1
        dl->PrimWriteIdx((ImDrawIdx)v_hub);
        dl->PrimWriteIdx((ImDrawIdx)(v_r1 + (unsigned int)i));
        dl->PrimWriteIdx((ImDrawIdx)(v_r1 + j));
        // Ring strips: r1->r2, r2->r3, r3->r4
        const unsigned int bases[3] = { v_r1, v_r2, v_r3 };
        for (int s = 0; s < 3; s++)
        {
            const unsigned int b0 = bases[s];
            const unsigned int b1 = bases[s] + (unsigned int)n;
            dl->PrimWriteIdx((ImDrawIdx)(b0 + (unsigned int)i));
            dl->PrimWriteIdx((ImDrawIdx)(b1 + (unsigned int)i));
            dl->PrimWriteIdx((ImDrawIdx)(b1 + j));
            dl->PrimWriteIdx((ImDrawIdx)(b0 + (unsigned int)i));
            dl->PrimWriteIdx((ImDrawIdx)(b1 + j));
            dl->PrimWriteIdx((ImDrawIdx)(b0 + j));
        }
    }
}

void ImGui::FxRenderFrameHoverLight(ImGuiWindow* window, const ImRect& bb, float rounding, bool hovered, bool held, ImDrawFlags round_flags)
{
    ImGuiContext& g = *GImGui;
    const ImGuiStyle& style = g.Style;
    if (window == NULL || window->DrawList == NULL || !style.GlassEnabled || style.LiquidGlowAlpha <= 0.0f)
        return;
    if ((!hovered && !held) || !IsMousePosValid(&g.IO.MousePos))
        return;
    const bool is_light_theme = FxColorLuma(GetColorU32(ImGuiCol_WindowBg)) > 0.62f;
    const float inten = (held ? 0.92f : 0.68f) * ImClamp(style.LiquidGlowAlpha / 0.22f, 0.0f, 1.5f) * style.Alpha;
    FxDrawCursorLightScatter(window->DrawList, bb, g.IO.MousePos, inten, rounding, is_light_theme, round_flags);
}

// iOS 27 Pure Full-Width Liquid Capsule Slider:
// - Flattened sleek progress bar spanning 100% of frame_bb (ZERO right-side value slot!)
// - Pure, uncluttered mini Liquid Capsule thumb (snow-white pill at rest -> crystal-clear Snell's Law water-droplet magnifying glass on press/drag!)
// - Underdamped overshoot spring, lively elastic rubber-band past 0% / 100%, orthogonal drag follow, and cursor light-scatter
// - Sleek floating Liquid Glass value callout pill rising smoothly ABOVE the thumb ONLY while hovered or dragged!
void ImGui::SetNextSliderLayout(ImGuiSliderLabelPos label_pos, ImGuiSliderValuePos value_pos)
{
    ImGuiContext& g = *GImGui;
    g.Fx.HasNextSliderLayout = true;
    g.Fx.NextSliderLayout.LabelPos = label_pos;
    g.Fx.NextSliderLayout.ValuePos = value_pos;
}

void ImGui::PushSliderLayout(ImGuiSliderLabelPos label_pos, ImGuiSliderValuePos value_pos)
{
    ImGuiContext& g = *GImGui;
    ImGuiFxSliderLayout lay;
    lay.LabelPos = label_pos;
    lay.ValuePos = value_pos;
    g.Fx.SliderLayoutStack.push_back(lay);
}

void ImGui::PopSliderLayout(int count)
{
    ImGuiContext& g = *GImGui;
    IM_ASSERT_USER_ERROR_RET(count >= 0 && g.Fx.SliderLayoutStack.Size >= count, "Calling PopSliderLayout() too many times!");
    for (int i = 0; i < count; i++)
        g.Fx.SliderLayoutStack.pop_back();
}

void ImGui::FxResolveSliderLayout(ImGuiSliderLabelPos* out_label_pos, ImGuiSliderValuePos* out_value_pos)
{
    ImGuiContext& g = *GImGui;
    ImGuiSliderLabelPos lp = g.Style.SliderLabelPos;
    ImGuiSliderValuePos vp = g.Style.SliderValuePos;
    if (g.Fx.SliderLayoutStack.Size > 0)
    {
        lp = g.Fx.SliderLayoutStack.back().LabelPos;
        vp = g.Fx.SliderLayoutStack.back().ValuePos;
    }
    if (g.Fx.HasNextSliderLayout)
    {
        lp = g.Fx.NextSliderLayout.LabelPos;
        vp = g.Fx.NextSliderLayout.ValuePos;
        g.Fx.HasNextSliderLayout = false;
    }
    if (out_label_pos) *out_label_pos = lp;
    if (out_value_pos) *out_value_pos = vp;
}

bool ImGui::FxRenderSliderVisuals(ImGuiWindow* window, ImGuiID id, const ImRect& frame_bb, const ImRect& track_interact_bb, const ImRect& target_grab_bb, bool is_hovered, bool is_active, bool is_vertical, float grab_rounding, const char* value_text, const char* value_text_end, bool is_mixed, ImGuiSliderValuePos value_pos)
{
    IM_UNUSED(grab_rounding);
    IM_UNUSED(frame_bb);
    ImGuiContext& g = *GImGui;
    const ImGuiStyle& style = g.Style;
    if (!style.SmoothSliders)
        return false;

    const float grab_w = target_grab_bb.GetWidth();
    const float grab_h = target_grab_bb.GetHeight();
    if (grab_w <= 0.0f || grab_h <= 0.0f)
        return false;

    const float pad = 2.0f;
    float target_norm = 0.0f;
    if (is_vertical)
    {
        const float travel = ImMax(track_interact_bb.GetHeight() - pad * 2.0f - grab_h, 1e-3f);
        target_norm = FxClamp01(((track_interact_bb.Max.y - pad - grab_h) - target_grab_bb.Min.y) / travel);
    }
    else
    {
        const float travel = ImMax(track_interact_bb.GetWidth() - pad * 2.0f - grab_w, 1e-3f);
        target_norm = FxClamp01((target_grab_bb.Min.x - (track_interact_bb.Min.x + pad)) / travel);
    }

    // Whole-bar elastic drag follow, mid-track scrub inertia & rubber-band over-drag past 0% / 100%!
    // The ENTIRE slider bar (track + accent fill + Liquid Capsule thumb) glides, stretches & rebounds together!
    const float u = FxGetUiScale();
    float target_overdrag = 0.0f;
    float target_cross = 0.0f;
    const float max_rb = 16.0f * u;
    const float max_cross = 6.5f * u;
    const bool dragging_now = is_active && g.IO.MouseDown[0] && IsMousePosValid(&g.IO.MousePos);
    const float raw_main_delta = dragging_now ? (is_vertical ? g.IO.MouseDelta.y : g.IO.MouseDelta.x) : 0.0f;
    if (dragging_now)
    {
        if (is_vertical)
        {
            float raw_over = 0.0f;
            if (g.IO.MousePos.y < track_interact_bb.Min.y)      raw_over = track_interact_bb.Min.y - g.IO.MousePos.y;
            else if (g.IO.MousePos.y > track_interact_bb.Max.y) raw_over = track_interact_bb.Max.y - g.IO.MousePos.y;
            const float mid_pull = (4.2f * u) * tanhf(((track_interact_bb.GetCenter().y - g.IO.MousePos.y) * 0.045f - raw_main_delta * 0.45f) / (4.2f * u));
            target_overdrag = mid_pull + max_rb * tanhf(raw_over * 0.36f / max_rb);
            const float raw_cross = g.IO.MousePos.x - track_interact_bb.GetCenter().x;
            target_cross = max_cross * tanhf(raw_cross * 0.16f / max_cross);
        }
        else
        {
            float raw_over = 0.0f;
            if (g.IO.MousePos.x < track_interact_bb.Min.x)      raw_over = g.IO.MousePos.x - track_interact_bb.Min.x;
            else if (g.IO.MousePos.x > track_interact_bb.Max.x) raw_over = g.IO.MousePos.x - track_interact_bb.Max.x;
            const float mid_pull = (4.2f * u) * tanhf(((g.IO.MousePos.x - track_interact_bb.GetCenter().x) * 0.045f + raw_main_delta * 0.45f) / (4.2f * u));
            target_overdrag = mid_pull + max_rb * tanhf(raw_over * 0.36f / max_rb);
            const float raw_cross = g.IO.MousePos.y - track_interact_bb.GetCenter().y;
            target_cross = max_cross * tanhf(raw_cross * 0.16f / max_cross);
        }
    }

    bool created = false;
    ImGuiFxSliderState* st = FxGetOrCreateState(g.Fx.SliderStates, g.Fx.SliderMap, id, &created);
    st->LastFrameTouched = g.FrameCount;
    if (created)
    {
        st->ID = id;
        st->ValueNorm = target_norm;
        st->ValueVel = 0.0f;
        st->HoverVal = (is_hovered || is_active) ? 1.0f : 0.0f;
        st->HoverVel = 0.0f;
        st->PressVal = is_active ? 1.0f : 0.0f;
        st->PressVel = 0.0f;
        st->OverdragVal = 0.0f;
        st->OverdragVel = 0.0f;
        st->CrossPullVal = 0.0f;
        st->CrossPullVel = 0.0f;
        st->VelocityEma = 0.0f;
        st->PopoverVal = (is_hovered || is_active) ? 1.0f : 0.0f;
        st->PopoverVel = 0.0f;
        st->Settled = true;
        st->LastFrameUpdated = g.FrameCount;
    }
    else if (st->LastFrameUpdated != g.FrameCount)
    {
        st->LastFrameUpdated = g.FrameCount;
        const float dt = g.IO.DeltaTime;
        // Smooth EMA of pointer drag velocity along slider axis -> drives whole-bar scrub follow & stretch!
        const float ema_k = dragging_now ? 0.30f : 0.22f;
        st->VelocityEma = ImLerp(st->VelocityEma, raw_main_delta, ema_k);
        if (!dragging_now && fabsf(st->VelocityEma) < 0.02f)
            st->VelocityEma = 0.0f;

        // Lively underdamped spring for smooth tracking + crisp organic overshoot!
        ImGuiSpring val_spring = style.SliderSpring;
        if (val_spring.DampingRatio > 0.66f)
            val_spring.DampingRatio = 0.62f;
        const float prev_norm = st->ValueNorm;
        const bool s1 = FxStepSpring1D(st->ValueNorm, st->ValueVel, target_norm, val_spring, dt, 1e-4f, 1e-3f);
        if (!is_active)
        {
            if (prev_norm > 0.02f && st->ValueNorm <= 0.0f && st->ValueVel < -0.4f)
                st->OverdragVel += st->ValueVel * 5.8f;
            else if (prev_norm < 0.98f && st->ValueNorm >= 1.0f && st->ValueVel > 0.4f)
                st->OverdragVel += st->ValueVel * 5.8f;
        }
        const bool s2 = FxStepSpring1D(st->HoverVal, st->HoverVel, (is_hovered || is_active) ? 1.0f : 0.0f, ImGuiSpring::Crisp(0.22f), dt, 1e-3f, 5e-3f);
        const ImGuiSpring press_sp(380.0f, 0.56f);
        const bool s3 = FxStepSpring1D(st->PressVal, st->PressVel, is_active ? 1.0f : 0.0f, press_sp, dt, 1e-3f, 5e-3f);
        const ImGuiSpring rb_sp = is_active ? ImGuiSpring(500.0f, 0.82f) : ImGuiSpring(260.0f, 0.46f);
        const bool s4 = FxStepSpring1D(st->OverdragVal, st->OverdragVel, target_overdrag, rb_sp, dt, 0.05f, 0.4f);
        const bool s5 = FxStepSpring1D(st->CrossPullVal, st->CrossPullVel, target_cross, rb_sp, dt, 0.05f, 0.4f);
        const float target_pop = is_active ? 1.0f : (is_hovered ? 0.92f : 0.0f);
        const bool s6 = FxStepSpring1D(st->PopoverVal, st->PopoverVel, target_pop, ImGuiSpring(400.0f, 0.64f), dt, 1e-3f, 5e-3f);
        st->Settled = (s1 && s2 && s3 && s4 && s5 && s6 && fabsf(st->VelocityEma) < 0.02f);
    }

    const float cur_norm = ImClamp(st->ValueNorm, -0.06f, 1.06f);
    const float hover = FxClamp01(st->HoverVal);
    const float press = ImClamp(st->PressVal, 0.0f, 1.28f);
    const float press01 = FxClamp01(press);
    const float overdrag = st->OverdragVal;
    const float cross_pull = st->CrossPullVal;
    const float vel_stretch = ImClamp(fabsf(st->ValueVel) * 0.095f, 0.0f, 0.30f);
    const float rb_ratio = FxClamp01(fabsf(overdrag) / max_rb);
    // Whole-bar scrub displacement + elastic elongation (moves & stretches ENTIRE track + fill + thumb!)
    const float scrub_shift = (5.5f * u) * tanhf((st->VelocityEma * 0.45f) / (5.5f * u));
    const float scrub_strain = FxClamp01(fabsf(st->VelocityEma) / (14.0f * u));
    const float bar_elong = (2.6f * press01 + 4.8f * scrub_strain) * u;

    ImDrawList* dl = window->DrawList;

    const ImU32 bg_ref = GetColorU32(ImGuiCol_WindowBg);
    const bool is_light_theme = FxColorLuma(bg_ref) > 0.62f;

    // Flattened track background (clean recessed iOS 27 progress rail)
    ImVec4 track_bg_v = style.Colors[is_active ? ImGuiCol_FrameBgActive : is_hovered ? ImGuiCol_FrameBgHovered : ImGuiCol_FrameBg];
    track_bg_v.w = ImMax(track_bg_v.w, is_light_theme ? 0.13f : 0.16f) * style.Alpha;
    const ImU32 track_bg_col = ColorConvertFloat4ToU32(track_bg_v);

    // Vibrant accent progress fill
    const ImVec4 fill_c0 = style.Colors[ImGuiCol_SliderGrab];
    const ImVec4 fill_c1 = style.Colors[ImGuiCol_SliderGrabActive];
    const ImVec4 fill_v(
        ImLerp(fill_c0.x, fill_c1.x, press01 * 0.50f),
        ImLerp(fill_c0.y, fill_c1.y, press01 * 0.50f),
        ImLerp(fill_c0.z, fill_c1.z, press01 * 0.50f),
        ImLerp(fill_c0.w, fill_c1.w, press01 * 0.50f) * style.Alpha);
    const ImU32 fill_col = ColorConvertFloat4ToU32(fill_v);

    const bool has_val_text = (value_text != NULL && (value_text_end == NULL ? value_text[0] != '\0' : value_text < value_text_end));
    const ImVec2 val_sz = has_val_text ? CalcTextSize(value_text, value_text_end, false) : ImVec2(0.0f, 0.0f);

    ImRect track_bb;
    ImRect cap_bb;
    float track_r = 3.25f;
    float cap_r = 9.0f;

    if (is_vertical)
    {
        const float base_tw = ImClamp(track_interact_bb.GetWidth() * 0.22f, 5.8f * u, 9.0f * u);
        const float track_w = base_tw * (1.0f + 0.14f * hover + 0.30f * press01) * (1.0f - 0.22f * rb_ratio - 0.06f * scrub_strain);
        // Entire vertical bar shifts & stretches as ONE elastic body!
        const float bar_shift_y = scrub_shift - overdrag * 0.34f;
        const float cx = track_interact_bb.GetCenter().x + cross_pull * 0.88f;
        const float t_min_y = track_interact_bb.Min.y + bar_shift_y - ImMax(overdrag * 0.84f, 0.0f) - bar_elong;
        const float t_max_y = track_interact_bb.Max.y + bar_shift_y - ImMin(overdrag * 0.84f, 0.0f) + bar_elong;
        track_bb = ImRect(cx - track_w * 0.5f, t_min_y, cx + track_w * 0.5f, t_max_y);
        track_r = track_w * 0.5f;

        const float base_cw = ImClamp(track_interact_bb.GetWidth() * 0.62f, 16.5f * u, 22.0f * u);
        const float base_ch = ImClamp(base_cw * 1.64f, 28.0f * u, 38.0f * u);
        const float hover_sc = 1.0f + 0.06f * hover;
        const float cap_w = base_cw * hover_sc * (1.0f + 0.28f * press) * (1.0f - 0.24f * vel_stretch - 0.16f * rb_ratio);
        const float cap_h = base_ch * hover_sc * (1.0f + 0.30f * press) * (1.0f + vel_stretch + 0.22f * rb_ratio);
        const float travel = ImMax((t_max_y - t_min_y) - base_ch, 1.0f);
        const float thumb_cy = (t_max_y - base_ch * 0.5f) - cur_norm * travel;
        const float thumb_cx = track_interact_bb.GetCenter().x + cross_pull;
        cap_bb = ImRect(thumb_cx - cap_w * 0.5f, thumb_cy - cap_h * 0.5f, thumb_cx + cap_w * 0.5f, thumb_cy + cap_h * 0.5f);
        cap_r = cap_w * 0.5f;

        dl->AddRectFilled(track_bb.Min, track_bb.Max, track_bg_col, track_r);
        const float fill_top = ImClamp(thumb_cy, track_bb.Min.y, track_bb.Max.y);
        if (track_bb.Max.y - fill_top > 1.5f)
            dl->AddRectFilled(ImVec2(track_bb.Min.x, ImMin(fill_top, track_bb.Max.y - track_w)), track_bb.Max, fill_col, track_r);
    }
    else
    {
        const float base_th = ImClamp(track_interact_bb.GetHeight() * 0.24f, 6.2f * u, 9.2f * u);
        const float track_h = base_th * (1.0f + 0.14f * hover + 0.32f * press01) * (1.0f - 0.22f * rb_ratio - 0.06f * scrub_strain);
        // Entire horizontal bar translates, rubber-bands & elongates together as ONE cohesive elastic bar!
        const float bar_shift_x = scrub_shift + overdrag * 0.34f;
        const float cy = track_interact_bb.GetCenter().y + cross_pull * 0.88f;
        const float t_min_x = track_interact_bb.Min.x + bar_shift_x + ImMin(overdrag * 0.84f, 0.0f) - bar_elong;
        const float t_max_x = track_interact_bb.Max.x + bar_shift_x + ImMax(overdrag * 0.84f, 0.0f) + bar_elong;
        track_bb = ImRect(t_min_x, cy - track_h * 0.5f, t_max_x, cy + track_h * 0.5f);
        track_r = track_h * 0.5f;

        // PURE uncluttered iOS 27 mini horizontal Liquid Capsule seated right on the living elastic track!
        const float base_ch = ImClamp(track_interact_bb.GetHeight() * 0.64f, 16.5f * u, 22.0f * u);
        const float base_cw = ImClamp(base_ch * 1.66f, 28.0f * u, 38.0f * u);

        const float hover_sc = 1.0f + 0.06f * hover;
        const float cap_w = base_cw * hover_sc * (1.0f + 0.30f * press) * (1.0f + vel_stretch + 0.22f * rb_ratio);
        const float cap_h = base_ch * hover_sc * (1.0f + 0.28f * press) * (1.0f - 0.24f * vel_stretch - 0.16f * rb_ratio);
        const float travel = ImMax((t_max_x - t_min_x) - base_cw, 1.0f);
        const float thumb_cx = (t_min_x + base_cw * 0.5f) + cur_norm * travel;
        const float thumb_cy = track_interact_bb.GetCenter().y + cross_pull;
        cap_bb = ImRect(thumb_cx - cap_w * 0.5f, thumb_cy - cap_h * 0.5f, thumb_cx + cap_w * 0.5f, thumb_cy + cap_h * 0.5f);
        cap_r = cap_h * 0.5f;

        dl->AddRectFilled(track_bb.Min, track_bb.Max, track_bg_col, track_r);
        const float fill_right = ImClamp(thumb_cx, track_bb.Min.x, track_bb.Max.x);
        if (fill_right - track_bb.Min.x > 1.5f)
            dl->AddRectFilled(track_bb.Min, ImVec2(ImMax(fill_right, track_bb.Min.x + track_h), track_bb.Max.y), fill_col, track_r);
    }

    // Subtle cursor light-scatter along the flattened progress track on hover/drag
    if (style.GlassEnabled && (hover > 0.04f || press01 > 0.04f) && IsMousePosValid(&g.IO.MousePos))
        FxDrawCursorLightScatter(dl, track_bb, g.IO.MousePos, ImMax(hover * 0.45f, press01 * 0.65f) * style.Alpha, track_r, is_light_theme);

    // 2. Soft floating ambient drop shadow underneath the Liquid Capsule (warps naturally with vertices!)
    if (style.GlassEnabled)
    {
        const float sh_rad = 4.5f + 2.2f * hover + 5.5f * press01;
        const float sh_a = (is_light_theme ? 0.16f : 0.26f) + 0.08f * press01;
        dl->AddShadowRect(cap_bb.Min, cap_bb.Max, IM_COL32(0, 0, 0, (int)(sh_a * style.Alpha * 255.0f + 0.5f)), sh_rad, ImVec2(0.0f, 1.8f + 1.8f * press01), cap_r);
    }

    // 3. Pure Liquid Capsule body:
    // - At rest: luminous crisp snow-white pill (#FFFFFF)
    // - On press/drag: crystal-clear jewel-like Snell's Law water-droplet lens magnifying BOTH track & labels behind it —
    //   INCLUDING inside active Warp scopes (3D Card Tilt, Wave, Twist, Bend, Bulge, Ripple) via oriented BasisX/BasisY!
    const float white_alpha = FxClamp01(ImLerp(0.99f, is_light_theme ? 0.08f : 0.05f, press01));
    if (style.GlassEnabled && press01 > 0.01f && (g.IO.BackendFlags & ImGuiBackendFlags_RendererHasLiquidGlass) != 0)
    {
        ImGuiLiquidGlassParams lp;
        lp.RectMin = cap_bb.Min;
        lp.RectMax = cap_bb.Max;
        const float gr = ImMin(cap_r, ImMin(cap_bb.GetWidth(), cap_bb.GetHeight()) * 0.5f);
        lp.CornerRadii = ImVec4(gr, gr, gr, gr);
        lp.CornerSmoothing = style.CornerSmoothing;
        lp.BlurRadius = 0.22f; // Ultra-clear magnifying water droplet!
        lp.RefractionHeight = ImClamp(ImMin(cap_bb.GetWidth(), cap_bb.GetHeight()) * 0.50f, 5.5f, 11.0f);
        lp.RefractionAmount = 17.5f * press01;
        lp.DepthEffect = 0.30f * press01;
        lp.ChromaticAberration = 0.62f * press01;
        lp.Saturation = 1.52f;
        lp.LuminanceMapIntensity = is_light_theme ? 0.07f : 0.03f;
        lp.Brightness = (is_light_theme ? 0.02f : 0.045f) * press01;
        lp.HighlightAngle = style.GlassHighlightAngle;
        lp.HighlightFalloff = 1.85f;
        lp.RimAlpha = (is_light_theme ? 0.88f : 0.92f) * press01;
        lp.InnerShadowAlpha = (is_light_theme ? 0.16f : 0.12f) * press01;
        lp.TintColor = ImVec4(1.0f, 1.0f, 1.0f, white_alpha);
        lp.Opacity = style.Alpha;
        dl->AddLiquidGlass(lp);
        // Subtle crisp contour hairline on light backgrounds so clear droplet edge pops unmistakably!
        if (is_light_theme)
            dl->AddRect(cap_bb.Min, cap_bb.Max, IM_COL32(15, 23, 42, (int)(36.0f * press01 * style.Alpha)), cap_r, 1.0f);
    }
    else
    {
        const ImU32 cap_col = IM_COL32(255, 255, 255, (int)(ImMax(white_alpha, 0.28f) * style.Alpha * 255.0f + 0.5f));
        dl->AddRectFilled(cap_bb.Min, cap_bb.Max, cap_col, cap_r);
        if (press01 > 0.02f)
            FxDrawGlassHighlightAndSheen(dl, cap_bb.Min, cap_bb.Max, cap_r, (0.76f * press01) * style.Alpha, (0.20f * press01) * style.Alpha, style.GlassHighlightAngle, is_light_theme, ImDrawFlags_RoundAll);
        else if (is_light_theme)
            dl->AddRect(cap_bb.Min, cap_bb.Max, IM_COL32(15, 23, 42, (int)(28.0f * style.Alpha)), cap_r, 1.0f);
    }

    // 4. Floating Liquid Glass Value Callout Pill ABOVE the thumb ONLY when SliderValuePos == Popover and hovered/dragged!
    // (Anchor point is warped through active _FxStack & overscroll so the callout sits dead-center above even tilted/warped/overscrolled sliders!)
    const float pop = FxClamp01(st->PopoverVal);
    if (value_pos == ImGuiSliderValuePos_Popover && has_val_text && pop > 0.015f)
    {
        ImDrawList* fg = (window->Viewport != NULL) ? GetForegroundDrawList(window->Viewport) : dl;
        const float pop_sc = ImLerp(0.76f, 1.0f + 0.06f * press01, pop);
        const float pad_x = 8.5f;
        const float pad_y = 4.0f;
        const float pill_w = (val_sz.x + pad_x * 2.0f) * pop_sc;
        const float pill_h = (val_sz.y + pad_y * 2.0f) * pop_sc;
        const float pill_r = pill_h * 0.5f;

        ImVec2 pill_c;
        if (is_vertical)
        {
            ImVec2 warped_left = FxApplyActiveScopesToPoint(dl, window, ImVec2(cap_bb.Min.x, cap_bb.GetCenter().y));
            warped_left = FxApplyWindowOverscrollToPoint(window, warped_left);
            const float rise = ImLerp(4.0f, 10.0f + pill_w * 0.5f, pop);
            pill_c = ImVec2(warped_left.x - rise, warped_left.y);
        }
        else
        {
            ImVec2 warped_top = FxApplyActiveScopesToPoint(dl, window, ImVec2(cap_bb.GetCenter().x, cap_bb.Min.y));
            warped_top = FxApplyWindowOverscrollToPoint(window, warped_top);
            const float rise = ImLerp(3.0f, 9.0f + pill_h * 0.5f, pop);
            pill_c = ImVec2(warped_top.x, warped_top.y - rise);
        }

        if (window->Viewport != NULL && fg != dl)
        {
            const ImVec2 vp_min = window->Viewport->Pos + ImVec2(6.0f, 6.0f);
            const ImVec2 vp_max = window->Viewport->Pos + window->Viewport->Size - ImVec2(6.0f, 6.0f);
            pill_c.x = ImClamp(pill_c.x, vp_min.x + pill_w * 0.5f, ImMax(vp_min.x + pill_w * 0.5f, vp_max.x - pill_w * 0.5f));
            pill_c.y = ImClamp(pill_c.y, vp_min.y + pill_h * 0.5f, ImMax(vp_min.y + pill_h * 0.5f, vp_max.y - pill_h * 0.5f));
        }

        const ImRect pill_bb(pill_c.x - pill_w * 0.5f, pill_c.y - pill_h * 0.5f, pill_c.x + pill_w * 0.5f, pill_c.y + pill_h * 0.5f);
        const float pop_alpha = FxClamp01(pop * 1.15f) * style.Alpha;

        if (style.GlassEnabled)
            fg->AddShadowRect(pill_bb.Min, pill_bb.Max, IM_COL32(0, 0, 0, (int)((is_light_theme ? 0.14f : 0.30f) * pop_alpha * 255.0f + 0.5f)), 8.0f, ImVec2(0.0f, 3.0f), pill_r);

        if (style.GlassEnabled && (g.IO.BackendFlags & ImGuiBackendFlags_RendererHasLiquidGlass) != 0)
        {
            const ImU32 pbg = GetColorU32(ImGuiCol_PopupBg);
            ImGuiLiquidGlassParams lp = FxBuildDefaultLiquidGlassParams(pill_bb.Min, pill_bb.Max, pill_r, pbg, is_light_theme, style, ImDrawFlags_RoundAll);
            lp.BlurRadius = 2.6f;
            lp.RefractionHeight = ImClamp(pill_h * 0.36f, 4.0f, 7.5f);
            lp.RefractionAmount = 9.0f;
            lp.RimAlpha = is_light_theme ? 0.62f : 0.54f;
            lp.Opacity = pop_alpha;
            fg->AddLiquidGlass(lp);
            if (is_light_theme)
                fg->AddRect(pill_bb.Min, pill_bb.Max, IM_COL32(15, 23, 42, (int)(26.0f * pop_alpha)), pill_r, 1.0f);
        }
        else
        {
            const ImU32 fill_p = is_light_theme
                ? IM_COL32(255, 255, 255, (int)(238.0f * pop_alpha))
                : IM_COL32(34, 37, 44, (int)(232.0f * pop_alpha));
            fg->AddRectFilled(pill_bb.Min, pill_bb.Max, fill_p, pill_r);
            FxDrawGlassHighlightAndSheen(fg, pill_bb.Min, pill_bb.Max, pill_r, 0.45f * pop_alpha, 0.08f * pop_alpha, style.GlassHighlightAngle, is_light_theme, ImDrawFlags_RoundAll);
        }

        ImVec4 tv = style.Colors[is_mixed ? ImGuiCol_TextMixedValue : ImGuiCol_Text];
        tv.w *= pop_alpha;
        const ImVec2 tp(ImTrunc(pill_c.x - val_sz.x * 0.5f), ImTrunc(pill_c.y - val_sz.y * 0.5f));
        const int tv0 = fg->VtxBuffer.Size;
        fg->AddText(tp, ColorConvertFloat4ToU32(tv), value_text, value_text_end);
        if (fabsf(pop_sc - 1.0f) > 0.01f)
            fg->TransformVertices(tv0, fg->VtxBuffer.Size, ImDrawTransform::Scale(ImVec2(pop_sc, pop_sc), pill_c));
    }

    return true;
}

// Pro-Grade iOS 27 / Apple Tactile DragScalar (DragFloat/DragInt/ColorEdit3 RGB):
// - Clean recessed G2 continuous-curvature capsule at rest (zero muddy full-box blue flood!)
// - Sleek 2.5px->3.5px rounded bottom accent progress filament when bounded (tinted to color_marker R/G/B when set!)
// - Refined inset color indicator micro-pill (replaces harsh left-edge neon strip on ColorEdit3)
// - EMA-smoothed scrub velocity inertia + genuine elastic rubber-band stretch past min/max bounds
// - Active drag: true Snell's Law crystal Optical Liquid Glass lens + crisp < > chevrons + bright elevated numeral
bool ImGui::FxRenderDragVisuals(ImGuiWindow* window, ImGuiID id, const ImRect& frame_bb, bool is_hovered, bool is_active, ImU32 color_marker, bool is_bounded, float value_norm, const char* value_text, const char* value_text_end, bool is_mixed)
{
    ImGuiContext& g = *GImGui;
    const ImGuiStyle& style = g.Style;
    if (!style.SmoothSliders || window == NULL || window->DrawList == NULL)
        return false;

    const float w = frame_bb.GetWidth();
    const float h = frame_bb.GetHeight();
    if (w < 6.0f || h < 4.0f)
        return false;

    const float target_norm = is_bounded ? FxClamp01(value_norm) : 0.0f;
    const bool dragging_now = is_active && g.IO.MouseDown[0] && IsMousePosValid(&g.IO.MousePos);
    const float raw_dx = dragging_now ? g.IO.MouseDelta.x : 0.0f;
    float target_cross = 0.0f;
    if (dragging_now)
    {
        const float raw_cy = g.IO.MousePos.y - frame_bb.GetCenter().y;
        target_cross = 2.0f * tanhf(raw_cy * 0.08f / 2.0f);
    }

    bool created = false;
    ImGuiFxSliderState* st = FxGetOrCreateState(g.Fx.SliderStates, g.Fx.SliderMap, id, &created);
    st->LastFrameTouched = g.FrameCount;
    if (created)
    {
        st->ID = id;
        st->ValueNorm = target_norm;
        st->ValueVel = 0.0f;
        st->HoverVal = (is_hovered || is_active) ? 1.0f : 0.0f;
        st->HoverVel = 0.0f;
        st->PressVal = is_active ? 1.0f : 0.0f;
        st->PressVel = 0.0f;
        st->OverdragVal = 0.0f;
        st->OverdragVel = 0.0f;
        st->CrossPullVal = 0.0f;
        st->CrossPullVel = 0.0f;
        st->VelocityEma = 0.0f;
        st->Settled = true;
        st->LastFrameUpdated = g.FrameCount;
    }
    else if (st->LastFrameUpdated != g.FrameCount)
    {
        st->LastFrameUpdated = g.FrameCount;
        const float dt = g.IO.DeltaTime;
        // Exponentially smooth raw mouse delta so scrub lean is silky (zero frame-to-frame jitter!)
        const float ema_k = dragging_now ? 0.32f : 0.25f;
        st->VelocityEma = ImLerp(st->VelocityEma, raw_dx, ema_k);
        if (!dragging_now && fabsf(st->VelocityEma) < 0.02f)
            st->VelocityEma = 0.0f;

        // Smooth scrub lean + extra elastic rubber-band resistance when pushing against min/max bounds!
        float target_shift = 0.0f;
        if (dragging_now)
        {
            const bool pushing_min = is_bounded && target_norm <= 0.001f && raw_dx < -0.1f;
            const bool pushing_max = is_bounded && target_norm >= 0.999f && raw_dx > 0.1f;
            if (pushing_min || pushing_max)
            {
                const float rb_push = st->OverdragVal + raw_dx * 0.32f;
                target_shift = 5.5f * tanhf(rb_push / 5.5f);
            }
            else
            {
                target_shift = 4.2f * tanhf((st->VelocityEma * 0.65f) / 4.2f);
            }
        }

        ImGuiSpring val_sp = style.SliderSpring;
        if (val_sp.DampingRatio > 0.80f)
            val_sp.DampingRatio = 0.74f;
        const bool s1 = FxStepSpring1D(st->ValueNorm, st->ValueVel, target_norm, val_sp, dt, 1e-4f, 1e-3f);
        const bool s2 = FxStepSpring1D(st->HoverVal, st->HoverVel, (is_hovered || is_active) ? 1.0f : 0.0f, ImGuiSpring::Crisp(0.22f), dt, 1e-3f, 5e-3f);
        const bool s3 = FxStepSpring1D(st->PressVal, st->PressVel, is_active ? 1.0f : 0.0f, ImGuiSpring(460.0f, 0.74f), dt, 1e-3f, 5e-3f);
        const ImGuiSpring drag_sp = dragging_now ? ImGuiSpring(380.0f, 0.80f) : ImGuiSpring(260.0f, 0.46f);
        const bool s4 = FxStepSpring1D(st->OverdragVal, st->OverdragVel, target_shift, drag_sp, dt, 0.04f, 0.3f);
        const bool s5 = FxStepSpring1D(st->CrossPullVal, st->CrossPullVel, target_cross, drag_sp, dt, 0.04f, 0.3f);
        st->Settled = (s1 && s2 && s3 && s4 && s5 && fabsf(st->VelocityEma) < 0.02f);
    }

    const float u = FxGetUiScale();
    const float hover = FxClamp01(st->HoverVal);
    const float press = ImClamp(st->PressVal, 0.0f, 1.24f);
    const float press01 = FxClamp01(press);
    const bool is_compact_field = (w < 96.0f * u);
    const float max_sx = (is_compact_field ? 3.2f : 6.2f) * u;
    const float max_sy = (is_compact_field ? 1.8f : 3.2f) * u;
    const float shift_x = ImClamp(st->OverdragVal * (is_compact_field ? 0.58f : 1.05f), -max_sx, max_sx);
    const float shift_y = ImClamp(st->CrossPullVal * (is_compact_field ? 0.65f : 1.35f), -max_sy, max_sy);

    // Whole-bar elastic lift, directional elongation & volume-preserving trim (compact fields stay collision-free!)
    const float drag_strain = FxClamp01(fabsf(st->OverdragVal) / 5.0f);
    const float stretch_x = (is_compact_field ? 1.8f : 5.2f) * u * drag_strain;
    const float trim_y = (is_compact_field ? 0.4f : 1.0f) * u * drag_strain;
    const float swell_x = (0.7f * hover + 1.8f * press01) * u + stretch_x;
    const float swell_y = (0.45f * hover + 1.15f * press01) * u - trim_y;
    const ImRect box(
        frame_bb.Min.x - swell_x + shift_x,
        frame_bb.Min.y - swell_y + shift_y,
        frame_bb.Max.x + swell_x + shift_x,
        frame_bb.Max.y + swell_y + shift_y);
    const float rounding = ImMin(style.FrameRounding, ImMin(box.GetWidth(), box.GetHeight()) * 0.5f);

    ImDrawList* dl = window->DrawList;
    const bool is_light_theme = FxColorLuma(GetColorU32(ImGuiCol_WindowBg)) > 0.62f;

    const ImVec4 c_base = style.Colors[ImGuiCol_FrameBg];
    const ImVec4 c_hov  = style.Colors[ImGuiCol_FrameBgHovered];
    const ImVec4 c_act  = style.Colors[ImGuiCol_FrameBgActive];
    const ImVec4 bg_v(
        ImLerp(ImLerp(c_base.x, c_hov.x, hover), c_act.x, press01),
        ImLerp(ImLerp(c_base.y, c_hov.y, hover), c_act.y, press01),
        ImLerp(ImLerp(c_base.z, c_hov.z, hover), c_act.z, press01),
        ImLerp(ImLerp(c_base.w, c_hov.w, hover), c_act.w, press01) * style.Alpha);

    // 1. Soft elevation shadow on active drag
    if (style.GlassEnabled && press01 > 0.03f)
    {
        const float sh_a = (is_light_theme ? 0.13f : 0.24f) * press01 * style.Alpha;
        dl->AddShadowRect(box.Min, box.Max, IM_COL32(0, 0, 0, (int)(sh_a * 255.0f + 0.5f)), 4.0f + 4.5f * press01, ImVec2(0.0f, 1.5f + 1.5f * press01), rounding);
    }

    // 2. Crystal Snell's Law Optical Liquid Glass lens on active drag (works even inside Warp scopes via oriented BasisX/BasisY!)
    const bool use_glass = style.GlassEnabled && press01 > 0.02f && (g.IO.BackendFlags & ImGuiBackendFlags_RendererHasLiquidGlass) != 0;
    if (use_glass)
    {
        ImGuiLiquidGlassParams lp;
        lp.RectMin = box.Min;
        lp.RectMax = box.Max;
        lp.CornerRadii = ImVec4(rounding, rounding, rounding, rounding);
        lp.CornerSmoothing = style.CornerSmoothing;
        lp.BlurRadius = 1.0f;
        lp.RefractionHeight = ImClamp(ImMin(box.GetWidth(), box.GetHeight()) * 0.40f, 4.5f, 9.5f);
        lp.RefractionAmount = 14.5f * press01;
        lp.DepthEffect = 0.22f * press01;
        lp.ChromaticAberration = 0.48f * press01;
        lp.Saturation = 1.42f;
        lp.LuminanceMapIntensity = 0.04f;
        lp.Brightness = 0.068f * press01;
        lp.HighlightAngle = style.GlassHighlightAngle;
        lp.HighlightFalloff = 2.0f;
        lp.RimAlpha = 0.64f * press01;
        lp.InnerShadowAlpha = 0.11f * press01;
        ImVec4 tc = bg_v;
        tc.w = ImClamp(tc.w * 0.42f, 0.14f, 0.38f);
        lp.TintColor = tc;
        lp.Opacity = style.Alpha;
        dl->AddLiquidGlass(lp);
        if (IsMousePosValid(&g.IO.MousePos))
            FxDrawCursorLightScatter(dl, box, g.IO.MousePos, 0.85f * press01 * style.Alpha, rounding, is_light_theme);
    }
    else
    {
        dl->AddRectFilled(box.Min, box.Max, ColorConvertFloat4ToU32(bg_v), rounding);
        // Photographic under-text cursor light-scatter on hover/drag (visible in BOTH Dark & Light themes!)
        if ((hover > 0.02f || press01 > 0.02f) && IsMousePosValid(&g.IO.MousePos))
            FxDrawCursorLightScatter(dl, box, g.IO.MousePos, ImMax(hover * 0.72f, press01 * 0.95f) * style.Alpha, rounding, is_light_theme);
    }

    // 3. Sleek recessed bottom progress filament when bounded (tinted cleanly by color_marker R/G/B if set,
    //    replacing muddy full-box blue wash so ColorEdit3 & bounded drags stay ultra-clean and readable!)
    ImVec4 accent_v = (color_marker != 0)
        ? ColorConvertU32ToFloat4(GetColorU32(color_marker))
        : style.Colors[is_active ? ImGuiCol_SliderGrabActive : ImGuiCol_SliderGrab];
    if (is_bounded && box.GetWidth() >= 26.0f)
    {
        const float fill_norm = FxClamp01(st->ValueNorm);
        const float fil_pad_x = ImClamp(rounding * 0.72f, 6.0f, 11.0f);
        const float fil_h = ImLerp(2.4f, 3.4f, ImMax(hover * 0.5f, press01));
        const float fil_y1 = box.Max.y - 2.6f;
        const float fil_y0 = fil_y1 - fil_h;
        const float fil_x0 = box.Min.x + fil_pad_x;
        const float fil_x1 = box.Max.x - fil_pad_x;
        if (fil_x1 > fil_x0 + 4.0f)
        {
            const ImU32 rail_col = is_light_theme
                ? IM_COL32(15, 23, 42, (int)((0.09f + 0.06f * hover) * style.Alpha * 255.0f))
                : IM_COL32(255, 255, 255, (int)((0.09f + 0.06f * hover) * style.Alpha * 255.0f));
            dl->AddRectFilled(ImVec2(fil_x0, fil_y0), ImVec2(fil_x1, fil_y1), rail_col, fil_h * 0.5f);
            if (fill_norm > 0.005f)
            {
                const float fill_end = ImMax(fil_x0 + fil_h, ImLerp(fil_x0, fil_x1, fill_norm));
                const ImU32 fil_col = ColorConvertFloat4ToU32(ImVec4(accent_v.x, accent_v.y, accent_v.z, (0.78f + 0.22f * press01) * style.Alpha));
                dl->AddRectFilled(ImVec2(fil_x0, fil_y0), ImVec2(fill_end, fil_y1), fil_col, fil_h * 0.5f);
            }
        }
    }

    // 4. Refined inset rounded color micro-pill (replaces raw clipped neon strip on ColorEdit3 RGB boxes!)
    if (color_marker != 0 && style.ColorMarkerSize > 0.0f && box.GetWidth() >= 34.0f)
    {
        const float dot_w = 3.0f;
        const float dot_h = ImClamp(box.GetHeight() * 0.42f, 8.0f, 12.0f);
        const float dx0 = box.Min.x + 7.5f;
        const float dy0 = box.GetCenter().y - dot_h * 0.5f - (is_bounded ? 1.0f : 0.0f);
        const ImU32 dot_col = ColorConvertFloat4ToU32(ImVec4(accent_v.x, accent_v.y, accent_v.z, (0.88f + 0.12f * press01) * style.Alpha));
        dl->AddRectFilled(ImVec2(dx0, dy0), ImVec2(dx0 + dot_w, dy0 + dot_h), dot_col, dot_w * 0.5f);
    }

    // 5. Razor-thin pointer-tracking Fresnel glass rim on hover (skipped when GPU glass already drew pixel-exact rim!)
    if (!use_glass && style.GlassEnabled && (hover > 0.02f || press01 > 0.02f))
    {
        const float rim_a = (0.20f * hover + 0.42f * press01) * style.Alpha;
        const float sheen_a = (0.03f * hover + 0.06f * press01) * style.Alpha;
        const ImVec2* cptr = IsMousePosValid(&g.IO.MousePos) ? &g.IO.MousePos : NULL;
        FxDrawGlassHighlightAndSheen(dl, box.Min, box.Max, rounding, rim_a, sheen_a, style.GlassHighlightAngle, is_light_theme, ImDrawFlags_RoundAll, cptr);
    }

    if (!use_glass && style.FrameBorderSize > 0.0f)
        dl->AddRect(box.Min, box.Max, GetColorU32(ImGuiCol_Border), rounding, style.FrameBorderSize);

    // 6. Subtle horizontal scrub chevrons (< / >) fading in cleanly on hover/drag when wide enough
    const float chev_t = ImMax(hover * 0.55f, press01);
    const float min_chev_w = (color_marker != 0) ? 84.0f : 66.0f;
    if (chev_t > 0.04f && box.GetWidth() >= min_chev_w)
    {
        const ImVec4 tc = style.Colors[ImGuiCol_Text];
        const ImU32 chev_col = ColorConvertFloat4ToU32(ImVec4(tc.x, tc.y, tc.z, (0.26f + 0.34f * press01) * chev_t * style.Alpha));
        const float cy = box.GetCenter().y - (is_bounded ? 1.0f : 0.0f);
        const float ch = ImClamp(box.GetHeight() * 0.17f, 2.5f, 4.0f);
        const float cw = ch * 0.70f;
        const float lx = box.Min.x + ((color_marker != 0) ? 15.0f : 8.5f) - 1.2f * press01;
        const float rx = box.Max.x - 8.5f + 1.2f * press01;
        const ImVec2 lpts[3] = { ImVec2(lx + cw, cy - ch), ImVec2(lx, cy), ImVec2(lx + cw, cy + ch) };
        const ImVec2 rpts[3] = { ImVec2(rx - cw, cy - ch), ImVec2(rx, cy), ImVec2(rx - cw, cy + ch) };
        dl->AddPolyline(lpts, 3, chev_col, ImDrawFlags_None, 1.35f);
        dl->AddPolyline(rpts, 3, chev_col, ImDrawFlags_None, 1.35f);
    }

    // 7. Crisp dynamic value text (optically centered via ink bounds, smoothly brightens & scales on drag!)
    if (value_text != NULL && (value_text_end == NULL ? value_text[0] != '\0' : value_text < value_text_end))
    {
        const ImVec2 val_sz = CalcTextSize(value_text, value_text_end, false);
        ImVec2 ink_mn(0.0f, 0.0f), ink_mx(val_sz.x, val_sz.y);
        const bool has_ink = FxMeasureTextInkBox(g.Font, g.FontSize, value_text, value_text_end, &ink_mn, &ink_mx);
        const ImVec2 txt_c(box.GetCenter().x + ((color_marker != 0 && box.GetWidth() < 76.0f * u) ? 2.5f * u : 0.0f), box.GetCenter().y - (is_bounded ? 1.0f * u : 0.0f));
        const ImVec4 c_txt = style.Colors[is_mixed ? ImGuiCol_TextMixedValue : ImGuiCol_Text];
        ImVec4 tv = c_txt;
        if (press01 > 0.01f && !is_light_theme)
        {
            tv.x = ImLerp(tv.x, 1.0f, 0.25f * press01);
            tv.y = ImLerp(tv.y, 1.0f, 0.25f * press01);
            tv.z = ImLerp(tv.z, 1.0f, 0.25f * press01);
        }
        tv.w *= style.Alpha;
        const float tx = has_ink ? (txt_c.x - 0.5f * (ink_mn.x + ink_mx.x)) : (txt_c.x - val_sz.x * 0.5f);
        const float ty = has_ink ? (txt_c.y - 0.5f * (ink_mn.y + ink_mx.y)) : (txt_c.y - val_sz.y * 0.5f);
        const ImVec2 tp(floorf(tx + 0.5f), floorf(ty + 0.5f));
        const bool need_clip = (val_sz.x > box.GetWidth() - 8.0f);
        if (need_clip)
            dl->PushClipRect(box.Min + ImVec2(3.0f, 0.0f), box.Max - ImVec2(3.0f, 0.0f), true);
        const int tv0 = dl->VtxBuffer.Size;
        dl->AddText(tp, ColorConvertFloat4ToU32(tv), value_text, value_text_end);
        if (press01 > 0.01f)
        {
            const float sc = 1.0f + 0.055f * press01;
            dl->TransformVertices(tv0, dl->VtxBuffer.Size, ImDrawTransform::Scale(ImVec2(sc, sc), txt_c));
        }
        if (need_clip)
            dl->PopClipRect();
        if (g.LogEnabled)
            LogRenderedText(&box.Min, value_text, value_text_end);
    }

    return true;
}

// Shared Twin LiquidDrag state updater for Checkboxes, RadioButtons & Title-Bar circular droplet buttons.
// Updates g.Fx.LiquidStates so GetItemLiquidPress(id) reflects live elasticity with interruption-safe PosVal!
static void FxStepDropletLiquidState(ImGuiID id, const ImVec2& center, bool hovered, bool held, float* out_hover, float* out_press, ImVec2* out_drag)
{
    ImGuiContext& g = *GImGui;
    const float dt = g.IO.DeltaTime;
    const ImVec2 cur_mouse = ImGui::IsMousePosValid(&g.IO.MousePos) ? (g.IO.MousePos - center) : ImVec2(0.0f, 0.0f);
    const ImVec2 local_mouse = g.IO.MouseDown[0] ? cur_mouse : ImVec2(0.0f, 0.0f);

    ImGuiFxLiquidState* st = FxFindState(g.Fx.LiquidStates, g.Fx.LiquidMap, id);
    if (!hovered && !held && (st == NULL || st->Settled))
    {
        *out_hover = 0.0f;
        *out_press = 0.0f;
        *out_drag = ImVec2(0.0f, 0.0f);
        return;
    }

    bool created = false;
    if (st == NULL)
        st = FxGetOrCreateState(g.Fx.LiquidStates, g.Fx.LiquidMap, id, &created);

    if (created)
    {
        st->ID = id;
        st->HoverVal = hovered ? 1.0f : 0.0f;
        st->HoverVel = 0.0f;
        st->HoverPos = cur_mouse;
        st->PressVal = 0.0f;
        st->PressVel = 0.0f;
        st->TapKickVal = 0.0f;
        st->TapKickVel = 0.0f;
        st->StartPos = local_mouse;
        st->PosVal = ImVec2(0.0f, 0.0f);
        st->PosVel = ImVec2(0.0f, 0.0f);
        st->WasPressed = false;
        st->Settled = false;
    }

    st->LastFrameTouched = g.FrameCount;
    if (st->LastFrameUpdated != g.FrameCount)
    {
        st->LastFrameUpdated = g.FrameCount;
        if (hovered || held)
            st->HoverPos = cur_mouse;
        const bool sh = FxStepSpring1D(st->HoverVal, st->HoverVel, (hovered || held) ? 1.0f : 0.0f, ImGuiSpring::Crisp(0.20f), dt, 1e-3f, 5e-3f);
        const ImGuiSpring press_sp(300.0f, 0.50f);
        const ImGuiSpring rebound_sp(260.0f, 0.46f);
        if (held)
        {
            if (!st->WasPressed)
            {
                st->StartPos = local_mouse;
                if (st->PressVal < 0.25f)
                    st->PressVel = ImMax(st->PressVel, 3.2f);
            }
            const ImVec2 drag_target = g.IO.MouseDown[0] ? (local_mouse - st->StartPos) : ImVec2(0.0f, 0.0f);
            const ImGuiSpring follow_sp(640.0f, 0.85f);
            FxStepSpring1D(st->PosVal.x, st->PosVel.x, drag_target.x, follow_sp, dt, 1e-2f, 1e-1f);
            FxStepSpring1D(st->PosVal.y, st->PosVel.y, drag_target.y, follow_sp, dt, 1e-2f, 1e-1f);
            FxStepSpring1D(st->PressVal, st->PressVel, 1.0f, press_sp, dt);
            st->Settled = false;
        }
        else
        {
            const bool s1 = FxStepSpring1D(st->PressVal, st->PressVel, 0.0f, press_sp, dt);
            const bool s2 = FxStepSpring1D(st->PosVal.x, st->PosVel.x, 0.0f, rebound_sp, dt, 1e-2f, 1e-1f);
            const bool s3 = FxStepSpring1D(st->PosVal.y, st->PosVel.y, 0.0f, rebound_sp, dt, 1e-2f, 1e-1f);
            st->Settled = (sh && s1 && s2 && s3);
        }
        st->WasPressed = held;
    }

    *out_hover = FxClamp01(st->HoverVal);
    *out_press = ImClamp(st->PressVal, -0.20f, 1.35f);
    *out_drag  = st->PosVal;
}

// Title-bar Close ('X') & Collapse ('v'/' >') 360-deg Liquid Droplet buttons:
// - Circular liquid droplet backdrop stretches smoothly in ANY 360-deg drag direction with cursor light-scatter + elastic bounce
// - Crisp 'X' / arrow glyph glides centered inside the droplet with strictly isotropic bounce (NEVER jagged/skewed!)
void ImGui::FxRenderTitleBarButton(ImGuiWindow* window, ImGuiID id, const ImRect& bb, bool hovered, bool held, bool is_close, bool collapsed)
{
    ImGuiContext& g = *GImGui;
    const ImGuiStyle& style = g.Style;
    ImDrawList* dl = window->DrawList;

    const ImVec2 center = bb.GetCenter();
    float hover = 0.0f, press = 0.0f;
    ImVec2 drag(0.0f, 0.0f);
    FxStepDropletLiquidState(id, center, hovered, held, &hover, &press, &drag);
    const float press01 = FxClamp01(press);

    const float max_shift = 5.0f;
    const ImVec2 shift(
        max_shift * tanhf((0.15f * drag.x) / max_shift),
        max_shift * tanhf((0.15f * drag.y) / max_shift));
    const float droplet_scale = 1.0f + 0.06f * hover + 0.14f * press;
    const float pill_alpha = FxClamp01(ImMax(hover, press01));

    const bool is_light_theme = FxColorLuma(GetColorU32(ImGuiCol_WindowBg)) > 0.62f;
    const float pill_r = ImMax(bb.GetHeight() * 0.58f, 9.0f);
    const ImRect pill_bb(center - ImVec2(pill_r, pill_r), center + ImVec2(pill_r, pill_r));

    // 1. 360-deg stretching Liquid Droplet circular pill backdrop
    if (pill_alpha > 0.01f)
    {
        const int v0 = dl->VtxBuffer.Size;
        ImVec4 bg_v = style.Colors[held ? ImGuiCol_ButtonActive : ImGuiCol_ButtonHovered];
        if (is_close && (held || press01 > 0.05f))
        {
            const ImVec4 coral(0.98f, 0.28f, 0.26f, is_light_theme ? 0.28f : 0.42f);
            bg_v.x = ImLerp(bg_v.x, coral.x, press01 * 0.85f);
            bg_v.y = ImLerp(bg_v.y, coral.y, press01 * 0.85f);
            bg_v.z = ImLerp(bg_v.z, coral.z, press01 * 0.85f);
            bg_v.w = ImLerp(bg_v.w, coral.w, press01 * 0.85f);
        }
        bg_v.w = FxClamp01(bg_v.w * pill_alpha) * style.Alpha;
        dl->AddRectFilled(pill_bb.Min, pill_bb.Max, ColorConvertFloat4ToU32(bg_v), pill_r);

        if (style.GlassEnabled && IsMousePosValid(&g.IO.MousePos))
        {
            FxDrawCursorLightScatter(dl, pill_bb, g.IO.MousePos, ImMax(hover * 0.72f, press01 * 1.05f) * style.Alpha, pill_r, is_light_theme);
            const float rim_a = (0.28f * hover + 0.50f * press01) * style.Alpha;
            FxDrawGlassHighlightAndSheen(dl, pill_bb.Min, pill_bb.Max, pill_r, rim_a, 0.06f * press01 * style.Alpha, style.GlassHighlightAngle, is_light_theme, ImDrawFlags_RoundAll, &g.IO.MousePos);
        }

        const ImDrawTransform droplet_xf = FxMakeDirectionalDropletTransform(center, shift, droplet_scale, drag, 0.22f, 0.42f, 34.0f);
        dl->TransformVertices(v0, dl->VtxBuffer.Size, droplet_xf);
    }

    // 2. Crisp centered 'X' or arrow icon (glides with droplet center + strictly isotropic bounce, ZERO shear!)
    const ImVec2 icon_c = center + shift * 1.05f;
    const float icon_scale = ImClamp(1.0f + 0.05f * hover + 0.07f * press, 0.94f, 1.14f);
    const ImU32 icon_col = GetColorU32(ImGuiCol_Text);
    if (is_close)
    {
        const float cross_extent = (g.FontSize * 0.5f * 0.7071f - 1.0f) * icon_scale;
        const float cross_thickness = 1.0f * (float)(int)style._MainScale;
        dl->AddLine(icon_c + ImVec2(+cross_extent, +cross_extent), icon_c + ImVec2(-cross_extent, -cross_extent), icon_col, cross_thickness);
        dl->AddLine(icon_c + ImVec2(+cross_extent, -cross_extent), icon_c + ImVec2(-cross_extent, +cross_extent), icon_col, cross_thickness);
    }
    else
    {
        const int iv0 = dl->VtxBuffer.Size;
        RenderArrow(dl, bb.Min, icon_col, collapsed ? ImGuiDir_Right : ImGuiDir_Down, 1.0f);
        if (fabsf(shift.x) > 1e-3f || fabsf(shift.y) > 1e-3f || fabsf(icon_scale - 1.0f) > 1e-3f)
        {
            const ImDrawTransform icon_xf = ImDrawTransform::Translate(shift * 1.05f) * ImDrawTransform::Scale(ImVec2(icon_scale, icon_scale), center);
            dl->TransformVertices(iv0, dl->VtxBuffer.Size, icon_xf);
        }
    }
}

// Twin GlasenseCheckbox + full 360-deg LiquidDrag elasticity & cursor light-scatter:
// Strictly confined to check_bb (NEVER draws a square/glow box behind label text!)
void ImGui::FxRenderCheckboxVisuals(ImGuiWindow* window, ImGuiID id, const ImRect& check_bb, bool checked, bool mixed_value, bool hovered, bool held)
{
    ImGuiContext& g = *GImGui;
    const ImGuiStyle& style = g.Style;
    ImDrawList* dl = window->DrawList;

    const ImVec2 center = check_bb.GetCenter();
    float hover = 0.0f, press = 0.0f;
    ImVec2 drag(0.0f, 0.0f);
    FxStepDropletLiquidState(id, center, hovered, held, &hover, &press, &drag);
    const float press01 = FxClamp01(press);

    const ImGuiID check_anim_id = id ^ 0x79C35D17u;
    const float check_prog = AnimSpring(check_anim_id, (checked || mixed_value) ? 1.0f : 0.0f, ImGuiSpring::Crisp(0.24f, 0.12f));

    const ImVec2 half = check_bb.GetSize() * 0.5f;
    const ImRect box(center - half, center + half);
    const float rounding = ImMin(style.FrameRounding, ImMin(half.x, half.y));
    const bool is_light_theme = FxColorLuma(GetColorU32(ImGuiCol_WindowBg)) > 0.62f;

    const int v0 = dl->VtxBuffer.Size;

    // Unchecked base track (clean G2 continuous-corner fill)
    const ImU32 base_col = GetColorU32((held && hovered) ? ImGuiCol_FrameBgActive : hovered ? ImGuiCol_FrameBgHovered : ImGuiCol_FrameBg);
    dl->AddRectFilled(box.Min, box.Max, base_col, rounding);
    if (style.FrameBorderSize > 0.0f)
        dl->AddRect(box.Min, box.Max, GetColorU32(ImGuiCol_Border), rounding, style.FrameBorderSize);

    // Checked accent fill expands smoothly from center with spring pop
    if (check_prog > 0.01f)
    {
        const float fill_s = 0.55f + 0.45f * FxClamp01(check_prog);
        const ImVec2 fh = half * fill_s;
        const ImU32 sel_col = FxMulAlpha(GetColorU32(ImGuiCol_CheckboxSelectedBg), FxClamp01(check_prog * 1.4f));
        dl->AddRectFilled(center - fh, center + fh, sel_col, rounding * fill_s);
    }

    // Cursor light-scatter & delicate Fresnel rim strictly inside check_bb (behind checkmark!)
    if (style.GlassEnabled && (hover > 0.02f || press01 > 0.02f) && IsMousePosValid(&g.IO.MousePos))
    {
        const bool scatter_light_mode = is_light_theme && (check_prog < 0.5f);
        FxDrawCursorLightScatter(dl, box, g.IO.MousePos, ImMax(hover * 0.72f, press01 * 1.0f) * style.Alpha, rounding, scatter_light_mode);
        const float rim_a = (0.24f * hover + 0.44f * press01) * style.Alpha;
        FxDrawGlassHighlightAndSheen(dl, box.Min, box.Max, rounding, rim_a, 0.05f * press01 * style.Alpha, style.GlassHighlightAngle, is_light_theme, ImDrawFlags_RoundAll, &g.IO.MousePos);
    }

    // Crisp checkmark / mixed dash
    if (check_prog > 0.01f)
    {
        const ImU32 check_col = FxMulAlpha(GetColorU32(ImGuiCol_CheckMark), FxClamp01((check_prog - 0.15f) * 1.6f));
        const float sq = box.GetWidth();
        if (mixed_value)
        {
            const float pad = ImMax(1.0f, IM_TRUNC(sq / 3.6f));
            dl->AddRectFilled(box.Min + ImVec2(pad, pad), box.Max - ImVec2(pad, pad), check_col, 0.0f);
        }
        else if ((check_col & IM_COL32_A_MASK) != 0)
        {
            const float mark_scale = 0.65f + 0.35f * FxClamp01(check_prog);
            const float mark_sz = (sq - ImMax(1.0f, IM_TRUNC(sq / 6.0f)) * 2.0f) * mark_scale;
            RenderCheckMark(dl, center - ImVec2(mark_sz * 0.5f, mark_sz * 0.5f), check_col, mark_sz);
        }
    }

    // Apply 360-deg LiquidDrag follow + elastic directional stretch strictly to check_bb vertices!
    if (hover > 1e-3f || fabsf(press) > 1e-3f || fabsf(drag.x) > 0.05f || fabsf(drag.y) > 0.05f)
    {
        const float max_shift = 5.5f;
        const ImVec2 shift(
            max_shift * tanhf((0.14f * drag.x) / max_shift),
            max_shift * tanhf((0.14f * drag.y) / max_shift));
        const float base_scale = 1.0f + 0.045f * hover + 0.10f * press;
        const ImDrawTransform xf = FxMakeDirectionalDropletTransform(center, shift, base_scale, drag, 0.20f, 0.44f, 32.0f);
        dl->TransformVertices(v0, dl->VtxBuffer.Size, xf);
    }
}

void ImGui::FxRenderRadioVisuals(ImGuiWindow* window, ImGuiID id, const ImVec2& center, float radius, bool active, bool hovered, bool held)
{
    ImGuiContext& g = *GImGui;
    const ImGuiStyle& style = g.Style;
    ImDrawList* dl = window->DrawList;

    float hover = 0.0f, press = 0.0f;
    ImVec2 drag(0.0f, 0.0f);
    FxStepDropletLiquidState(id, center, hovered, held, &hover, &press, &drag);
    const float press01 = FxClamp01(press);

    const float dot_prog = AnimSpring(id ^ 0x62E8C415u, active ? 1.0f : 0.0f, ImGuiSpring::Crisp(0.24f, 0.15f));
    const int segs = dl->_CalcCircleAutoSegmentCount(radius);
    const bool is_light_theme = FxColorLuma(GetColorU32(ImGuiCol_WindowBg)) > 0.62f;
    const ImRect radio_bb(center - ImVec2(radius, radius), center + ImVec2(radius, radius));

    const int v0 = dl->VtxBuffer.Size;
    const ImU32 bg_col = GetColorU32((held && hovered) ? ImGuiCol_FrameBgActive : hovered ? ImGuiCol_FrameBgHovered : ImGuiCol_FrameBg);
    dl->AddCircleFilled(center, radius, bg_col, segs);
    if (style.FrameBorderSize > 0.0f)
        dl->AddCircle(center, radius, GetColorU32(ImGuiCol_Border), segs, style.FrameBorderSize);

    if (style.GlassEnabled && (hover > 0.02f || press01 > 0.02f) && IsMousePosValid(&g.IO.MousePos))
    {
        FxDrawCursorLightScatter(dl, radio_bb, g.IO.MousePos, ImMax(hover * 0.72f, press01 * 1.0f) * style.Alpha, radius, is_light_theme);
        FxDrawGlassHighlightAndSheen(dl, radio_bb.Min, radio_bb.Max, radius, (0.24f * hover + 0.44f * press01) * style.Alpha, 0.04f * press01 * style.Alpha, style.GlassHighlightAngle, is_light_theme, ImDrawFlags_RoundAll, &g.IO.MousePos);
    }

    if (dot_prog > 0.01f && (g.LastItemData.ItemFlags & ImGuiItemFlags_MixedValue) == 0)
    {
        const float pad = ImMax(1.0f, IM_TRUNC((radius * 2.0f + 1.0f) / 6.0f));
        const float dot_r = ImMax(0.5f, (radius - pad) * FxClamp01(dot_prog));
        dl->AddCircleFilled(center, dot_r, FxMulAlpha(GetColorU32(ImGuiCol_CheckMark), FxClamp01(dot_prog * 1.4f)));
    }

    if (hover > 1e-3f || fabsf(press) > 1e-3f || fabsf(drag.x) > 0.05f || fabsf(drag.y) > 0.05f)
    {
        const float max_shift = 5.5f;
        const ImVec2 shift(
            max_shift * tanhf((0.14f * drag.x) / max_shift),
            max_shift * tanhf((0.14f * drag.y) / max_shift));
        const float base_scale = 1.0f + 0.045f * hover + 0.10f * press;
        const ImDrawTransform xf = FxMakeDirectionalDropletTransform(center, shift, base_scale, drag, 0.20f, 0.44f, 32.0f);
        dl->TransformVertices(v0, dl->VtxBuffer.Size, xf);
    }
}

float ImGui::FxAnimateProgress(ImGuiWindow* window, const ImRect& bb, float target_fraction)
{
    ImGuiContext& g = *GImGui;
    if (!g.Style.SmoothSliders || target_fraction < 0.0f)
        return target_fraction;
    const ImGuiID id = window->GetIDFromRectangle(bb) ^ 0x51A7F3C1u;
    return FxClamp01(AnimSpring(id, target_fraction, g.Style.SliderSpring));
}

// Smooth mouse wheel scrolling, precision touchpad handling, touch inertial fling,
// kinetic top/bottom impact rubber-band & underdamped elastic overshoot
float ImGui::FxGetUiScale()
{
    ImGuiContext& g = *GImGui;
    // Derive scale directly from actual rendered FontSize so standard PC desktops (13..21px fonts,
    // including Windows 125%/150% DPI where Proggy 13px scales to 16..19.5px and Style.ScaleAllSizes
    // already scaled padding) NEVER get double-scaled, while HiDPI mobile screens (28..38px fonts
    // or ApplyResponsiveUiScale) scale smoothly 1.4x..2.2x!
    if (g.FontSize <= 21.0f)
        return 1.0f;
    return ImClamp(g.FontSize / 18.0f, 1.0f, 3.5f);
}

float ImGui::GetResponsiveUiScale()
{
    return FxGetUiScale();
}

bool ImGui::FxIsTouchInput()
{
    ImGuiContext& g = *GImGui;
    return g.Style.TouchMode || (g.IO.MouseSource == ImGuiMouseSource_TouchScreen);
}

void ImGui::SetTouchInputMode(bool enabled)
{
    ImGuiContext& g = *GImGui;
    g.Style.TouchMode = enabled;
    if (enabled)
    {
        g.Style.TouchAutoErgonomics = true;
        g.Style.TouchScrollInertia = true;
    }
}

void ImGui::ApplyResponsiveUiScale(float ui_scale, bool touch_friendly)
{
    ImGuiContext& g = *GImGui;
    ImGuiStyle& style = g.Style;
    float s = ui_scale;
    if (s <= 0.0f)
    {
        const float w = g.IO.DisplaySize.x;
        const float h = g.IO.DisplaySize.y;
        const float min_dim = ImMin(w, h);
        const float max_dim = ImMax(w, h);
        if (min_dim > 1.0f)
        {
            const float aspect = max_dim / min_dim;
            // High-DPI narrow/tall phone or compact tablet screens (e.g. 1080x2400) auto-scale so controls remain comfortable!
            if (min_dim >= 720.0f && aspect >= 1.80f)
                s = ImClamp(min_dim / 520.0f, 1.35f, 2.60f);
            else if (min_dim < 720.0f)
                s = ImClamp(min_dim / 420.0f, 1.0f, 1.65f);
            else
                s = ImMax(style.FontScaleDpi, 1.0f);
        }
        else
        {
            s = ImMax(style.FontScaleDpi, 1.0f);
        }
    }
    s = ImClamp(s, 0.75f, 4.0f);
    const float cur_main = ImMax(style._MainScale, 0.01f);
    const float rel = s / cur_main;
    if (fabsf(rel - 1.0f) > 0.02f)
        style.ScaleAllSizes(rel);
    style.FontScaleMain = s;

    if (touch_friendly)
    {
        style.TouchMode = true;
        style.TouchAutoErgonomics = true;
        style.TouchScrollInertia = true;
        style.FramePadding.x = ImMax(style.FramePadding.x, IM_TRUNC(11.0f * s));
        style.FramePadding.y = ImMax(style.FramePadding.y, IM_TRUNC(8.0f * s));
        style.ItemSpacing.y = ImMax(style.ItemSpacing.y, IM_TRUNC(9.0f * s));
        style.TouchExtraPadding.x = ImMax(style.TouchExtraPadding.x, IM_TRUNC(4.0f * s));
        style.TouchExtraPadding.y = ImMax(style.TouchExtraPadding.y, IM_TRUNC(5.0f * s));
    }
}

ImVec2 ImGui::FxGetEffectiveTouchPadding()
{
    ImGuiContext& g = *GImGui;
    ImVec2 pad = g.Style.TouchExtraPadding;
    if (g.Style.TouchAutoErgonomics && FxIsTouchInput())
    {
        const float u = FxGetUiScale();
        pad.x = ImMax(pad.x, 6.0f * u);
        pad.y = ImMax(pad.y, 7.0f * u);
    }
    return pad;
}

static bool FxPointInWindowResizeZone(ImGuiWindow* win, const ImVec2& pos, float u)
{
    if (win == NULL)
        return false;
    ImGuiWindow* rw = win->RootWindow ? win->RootWindow : win;
    if (rw->ResizeHandleHovered >= 0 || rw->ResizeHandleHeld >= 0 || rw->ResizingThisFrame)
        return true;
    if (rw->Flags & (ImGuiWindowFlags_NoResize | ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_ChildWindow))
        return false;
    const ImRect& r = rw->OuterRectClipped;
    // Match asymmetric border inward bands so touching inside content or scrollbar NEVER gets treated as resize zone!
    const float edge_l = 4.0f * u;
    const float edge_r = rw->ScrollbarY ? (2.0f * u) : (4.0f * u);
    const float edge_t = 4.0f * u;
    const float edge_b = rw->ScrollbarX ? (2.0f * u) : (4.0f * u);
    const float corner_in = 10.0f * u;
    const bool near_l = (pos.x <= r.Min.x + edge_l);
    const bool near_r = (pos.x >= r.Max.x - edge_r);
    const bool near_t = (pos.y <= r.Min.y + edge_t);
    const bool near_b = (pos.y >= r.Max.y - edge_b);
    if (near_l || near_r || near_t || near_b)
        return true;
    const bool cl = (pos.x <= r.Min.x + corner_in);
    const bool cr = (pos.x >= r.Max.x - corner_in);
    const bool ct = (pos.y <= r.Min.y + corner_in);
    const bool cb = (pos.y >= r.Max.y - corner_in);
    return (cl || cr) && (ct || cb);
}

static ImGuiWindow* FxFindTouchScrollTargetWindow(ImGuiWindow* start_win)
{
    for (ImGuiWindow* w = start_win; w != NULL; w = (w->Flags & ImGuiWindowFlags_ChildWindow) ? w->ParentWindow : NULL)
    {
        if (w->Hidden || w->Collapsed)
            continue;
        if (w->Flags & (ImGuiWindowFlags_NoScrollWithMouse | ImGuiWindowFlags_NoMouseInputs))
            continue;
        if (w->ScrollMax.x > 0.0f || w->ScrollMax.y > 0.0f)
            return w;
    }
    return NULL;
}

bool ImGui::FxHasScrollableTouchAncestor(ImGuiWindow* window)
{
    return FxFindTouchScrollTargetWindow(window) != NULL;
}

static ImVec2 FxComputeTouchReleaseVelocity(const ImGuiFxWindowState* st)
{
    // Android VelocityTracker / iOS UIPanGestureRecognizer style sliding ~95ms window:
    // immune to a single 0-delta finger-stop frame right before ACTION_UP!
    if (st == NULL || st->TouchSampleCount <= 0)
        return st ? st->TouchVelEma : ImVec2(0.0f, 0.0f);

    float total_dt = 0.0f;
    ImVec2 total_d(0.0f, 0.0f);
    int used = 0;
    const int count = ImMin(st->TouchSampleCount, 8);
    for (int k = 0; k < count; k++)
    {
        const int idx = (st->TouchSampleHead - 1 - k + 8) & 7;
        const float sdt = st->TouchSampleDt[idx];
        const ImVec2 sd = st->TouchSampleDelta[idx];
        // Ignore a single tiny zero-delta pause right at finger lift if earlier motion exists
        if (k == 0 && count >= 2 && sdt < 0.032f && (sd.x * sd.x + sd.y * sd.y) < 0.25f)
            continue;
        if (total_dt + sdt > 0.095f && used > 0)
            break;
        total_d += sd;
        total_dt += sdt;
        used++;
    }
    if (total_dt > 1e-4f && used > 0)
        return ImVec2(total_d.x / total_dt, total_d.y / total_dt);
    return st->TouchVelEma;
}

void ImGui::FxUpdateTouchScrollGlobal()
{
    ImGuiContext& g = *GImGui;
    if (g.ActiveId == 0)
        g.Fx.TouchScrollBlockedActiveId = 0;
    if (!g.IO.MouseDown[0])
        g.Fx.ActiveResizeWindowID = 0;

    if (!g.Style.TouchScrollInertia || !g.Style.SmoothScroll)
    {
        g.Fx.TouchScrollActive = false;
        g.Fx.TouchScrollWindowID = 0;
        return;
    }

    const bool is_touch = FxIsTouchInput();
    const float dt = ImClamp(g.IO.DeltaTime, 1e-4f, 0.1f);
    const float u = FxGetUiScale();

    // Priority 1: Active window resize or window move ALWAYS owns the gesture until release!
    if (g.Fx.ActiveResizeWindowID != 0 || g.MovingWindow != NULL)
    {
        if (g.Fx.TouchScrollWindowID != 0)
        {
            if (ImGuiWindow* old_w = FindWindowByID(g.Fx.TouchScrollWindowID))
                if (ImGuiFxWindowState* old_st = FxFindState(g.Fx.WindowStates, g.Fx.WindowMap, old_w->ID))
                {
                    old_st->TouchDragCandidate = false;
                    old_st->TouchScrolling = false;
                }
        }
        g.Fx.TouchScrollActive = false;
        g.Fx.TouchScrollWindowID = 0;
        return;
    }

    // Touch down: arm candidate window & immediately catch any ongoing kinetic glide!
    if (is_touch && g.IO.MouseClicked[0] && IsMousePosValid(&g.IO.MousePos))
    {
        ImGuiWindow* target = FxFindTouchScrollTargetWindow(g.HoveredWindow);
        if (target != NULL)
        {
            // Strict zone yield on touch-down: NEVER hijack resize corners/edges, title bar, or scrollbar thumb!
            const bool in_resize_zone = FxPointInWindowResizeZone(target, g.IO.MousePos, u);
            const bool in_titlebar = (!(target->Flags & ImGuiWindowFlags_NoTitleBar) && target->TitleBarRect().Contains(g.IO.MousePos));
            const bool in_scrollbar = (target->ScrollbarX && target->FxScrollbarHitRects[0].Contains(g.IO.MousePos))
                                   || (target->ScrollbarY && target->FxScrollbarHitRects[1].Contains(g.IO.MousePos));
            if (in_resize_zone || in_titlebar || in_scrollbar)
            {
                g.Fx.TouchScrollWindowID = 0;
                g.Fx.TouchScrollActive = false;
                return;
            }

            ImGuiFxWindowState* st = FxGetOrCreateState(g.Fx.WindowStates, g.Fx.WindowMap, target->ID, NULL);
            st->WindowID = target->ID;
            st->LastFrameTouched = g.FrameCount;
            // Mid-glide touch catch: touching down immediately halts inertial coasting cleanly!
            const bool caught_glide = st->TouchInertiaActive[0] || st->TouchInertiaActive[1];
            st->TouchInertiaActive[0] = st->TouchInertiaActive[1] = false;
            st->TouchInertiaVel = ImVec2(0.0f, 0.0f);
            st->ScrollTargetActive[0] = st->ScrollTargetActive[1] = false;
            st->ScrollVel = ImVec2(0.0f, 0.0f);
            st->ScrollCurrentPos = target->Scroll;
            st->LastAppliedScroll = target->Scroll;

            st->TouchDragCandidate = true;
            st->TouchScrolling = caught_glide; // If catching an active fling, keep scrolling lock so tap doesn't trigger accidental click
            st->TouchAxisLock = -1;
            st->TouchStartMouse = g.IO.MousePos;
            st->TouchPrevMouse = g.IO.MousePos;
            st->TouchVelEma = ImVec2(0.0f, 0.0f);
            st->TouchSampleHead = 0;
            st->TouchSampleCount = 0;
            g.Fx.TouchScrollWindowID = target->ID;
            g.Fx.TouchScrollActive = caught_glide;
        }
        else
        {
            g.Fx.TouchScrollWindowID = 0;
            g.Fx.TouchScrollActive = false;
        }
        return;
    }

    if (g.Fx.TouchScrollWindowID == 0)
    {
        g.Fx.TouchScrollActive = false;
        return;
    }

    ImGuiWindow* target = FindWindowByID(g.Fx.TouchScrollWindowID);
    ImGuiFxWindowState* st = (target != NULL) ? FxFindState(g.Fx.WindowStates, g.Fx.WindowMap, target->ID) : NULL;
    if (target == NULL || st == NULL || target->Hidden || target->Collapsed)
    {
        g.Fx.TouchScrollWindowID = 0;
        g.Fx.TouchScrollActive = false;
        return;
    }

    // Abort touch-scrolling if the user grabbed a window title bar, resize handle, drawer swipe header, slider, drag bar, or scrollbar!
    const bool root_resizing = (target->RootWindow != NULL) && (target->RootWindow->ResizingThisFrame || target->RootWindow->ResizeHandleHeld >= 0);
    if (g.MovingWindow != NULL || g.Fx.ActiveResizeWindowID != 0 || target->ResizingThisFrame || target->ResizeHandleHeld >= 0 || root_resizing ||
        st->DrawerDragging || (g.ActiveId != 0 && g.ActiveId == g.Fx.TouchScrollBlockedActiveId))
    {
        st->TouchDragCandidate = false;
        st->TouchScrolling = false;
        g.Fx.TouchScrollWindowID = 0;
        g.Fx.TouchScrollActive = false;
        return;
    }

    if (is_touch && g.IO.MouseDown[0] && IsMousePosValid(&g.IO.MousePos))
    {
        const ImVec2 total_delta = g.IO.MousePos - st->TouchStartMouse;
        const float slop = ImMax(g.Style.TouchDragSlop * u, 6.0f);
        if (!st->TouchScrolling && st->TouchDragCandidate)
        {
            const bool can_x = (target->ScrollMax.x > 0.0f);
            const bool can_y = (target->ScrollMax.y > 0.0f);
            const float scroll_dist = (can_x && can_y) ? sqrtf(total_delta.x * total_delta.x + total_delta.y * total_delta.y)
                                    : (can_y ? fabsf(total_delta.y) : fabsf(total_delta.x));
            if (scroll_dist >= slop)
            {
                st->TouchScrolling = true;
                // Lock dominant axis cleanly when both axes are scrollable so vertical swipes don't wobble horizontally!
                if (can_x && can_y)
                {
                    const float ax = fabsf(total_delta.x), ay = fabsf(total_delta.y);
                    st->TouchAxisLock = (ax > ay * 1.6f) ? 0 : ((ay > ax * 1.6f) ? 1 : 2);
                }
                else
                {
                    st->TouchAxisLock = can_y ? 1 : 0;
                }
                // Preserve excess movement past slop so fast 1-2 frame flicks NEVER lose initial displacement or velocity!
                const float total_len = sqrtf(total_delta.x * total_delta.x + total_delta.y * total_delta.y);
                if (total_len > 1e-4f)
                    st->TouchPrevMouse = st->TouchStartMouse + total_delta * (ImMin(slop, total_len) / total_len);
                else
                    st->TouchPrevMouse = g.IO.MousePos;
                st->ScrollCurrentPos = target->Scroll;
                st->LastAppliedScroll = target->Scroll;
                st->TouchSampleHead = 0;
                st->TouchSampleCount = 0;
                // Cancel any pending button/card click so scrolling never accidentally activates items under finger!
                if (g.ActiveId != 0 && g.ActiveId != g.Fx.TouchScrollBlockedActiveId)
                    ClearActiveID();
            }
        }

        if (st->TouchScrolling)
        {
            g.Fx.TouchScrollActive = true;
            if (g.ActiveId != 0 && g.ActiveId != g.Fx.TouchScrollBlockedActiveId)
                ClearActiveID();

            ImVec2 step = st->TouchPrevMouse - g.IO.MousePos; // Drag finger up -> step.y > 0 -> scroll down
            st->TouchPrevMouse = g.IO.MousePos;
            if (st->TouchAxisLock == 0)      step.y = 0.0f;
            else if (st->TouchAxisLock == 1) step.x = 0.0f;

            // Record sample into ~95ms VelocityTracker ring buffer
            st->TouchSampleDelta[st->TouchSampleHead] = step;
            st->TouchSampleDt[st->TouchSampleHead] = dt;
            st->TouchSampleHead = (st->TouchSampleHead + 1) & 7;
            if (st->TouchSampleCount < 8)
                st->TouchSampleCount++;

            const float vel_alpha = 1.0f - expf(-dt * 16.0f);
            for (int axis = 0; axis < 2; axis++)
            {
                const float max_s = target->ScrollMax[axis];
                if (max_s <= 0.0f)
                    continue;
                const float d = step[axis];
                const float inst_v = d / dt;
                st->TouchVelEma[axis] = ImLerp(st->TouchVelEma[axis], inst_v, vel_alpha);

                if (fabsf(d) > 0.001f)
                {
                    st->ScrollTargetActive[axis] = false;
                    st->ScrollVel[axis] = 0.0f;
                    // If currently rubber-banding at an edge, pull/release smoothly along OverscrollVal first
                    if ((st->OverscrollVal[axis] > 0.5f && d > 0.0f) || (st->OverscrollVal[axis] < -0.5f && d < 0.0f))
                    {
                        const float absorb = ImMin(fabsf(st->OverscrollVal[axis]), fabsf(d));
                        st->OverscrollVal[axis] -= (st->OverscrollVal[axis] > 0.0f ? absorb : -absorb);
                        st->OverscrollVel[axis] = 0.0f;
                        st->ScrollbarRailStretchVal[axis] = st->OverscrollVal[axis] * 0.65f;
                    }
                    const float next_pos = st->ScrollCurrentPos[axis] + d;
                    if (next_pos < 0.0f)
                    {
                        st->ScrollCurrentPos[axis] = 0.0f;
                        target->Scroll[axis] = 0.0f;
                        st->LastAppliedScroll[axis] = 0.0f;
                        if (g.Style.OverscrollAmount > 0.0f)
                        {
                            const float lim = g.Style.OverscrollAmount;
                            st->OverscrollVal[axis] = ImClamp(st->OverscrollVal[axis] - next_pos * 0.55f, -lim * 1.45f, lim * 1.45f);
                            st->OverscrollVel[axis] = 0.0f;
                            st->ScrollbarRailStretchVal[axis] = ImClamp(st->OverscrollVal[axis] * 0.65f, -34.0f, 34.0f);
                            st->ScrollbarRailStretchVel[axis] = 0.0f;
                            st->ScrollbarActivityTimer[axis] = 0.90f;
                        }
                    }
                    else if (next_pos > max_s)
                    {
                        st->ScrollCurrentPos[axis] = max_s;
                        target->Scroll[axis] = max_s;
                        st->LastAppliedScroll[axis] = max_s;
                        if (g.Style.OverscrollAmount > 0.0f)
                        {
                            const float lim = g.Style.OverscrollAmount;
                            st->OverscrollVal[axis] = ImClamp(st->OverscrollVal[axis] - (next_pos - max_s) * 0.55f, -lim * 1.45f, lim * 1.45f);
                            st->OverscrollVel[axis] = 0.0f;
                            st->ScrollbarRailStretchVal[axis] = ImClamp(st->OverscrollVal[axis] * 0.65f, -34.0f, 34.0f);
                            st->ScrollbarRailStretchVel[axis] = 0.0f;
                            st->ScrollbarActivityTimer[axis] = 0.90f;
                        }
                    }
                    else
                    {
                        st->ScrollCurrentPos[axis] = next_pos;
                        target->Scroll[axis] = next_pos;
                        st->LastAppliedScroll[axis] = next_pos;
                    }
                    if (fabsf(inst_v) >= 650.0f * u)
                        st->ScrollbarActivityTimer[axis] = ImMax(st->ScrollbarActivityTimer[axis], 0.85f);
                }
            }
            return;
        }
        g.Fx.TouchScrollActive = false;
        return;
    }

    // Finger lifted: launch smooth VelocityTracker kinetic inertial fling!
    if (st->TouchScrolling)
    {
        const ImVec2 rel_v = FxComputeTouchReleaseVelocity(st);
        const float max_fling = 5200.0f * u;
        const float min_fling = 36.0f * u;
        for (int axis = 0; axis < 2; axis++)
        {
            if (target->ScrollMax[axis] <= 0.0f)
                continue;
            const float v = ImClamp(rel_v[axis], -max_fling, max_fling);
            const bool at_top_pull = (target->Scroll[axis] <= 0.5f && v < 0.0f);
            const bool at_bot_pull = (target->Scroll[axis] >= target->ScrollMax[axis] - 0.5f && v > 0.0f);
            if (fabsf(v) >= min_fling && !at_top_pull && !at_bot_pull)
            {
                st->TouchInertiaVel[axis] = v;
                st->TouchInertiaActive[axis] = true;
                st->ScrollCurrentPos[axis] = target->Scroll[axis];
                st->LastAppliedScroll[axis] = target->Scroll[axis];
            }
        }
    }
    st->TouchDragCandidate = false;
    st->TouchScrolling = false;
    st->TouchAxisLock = -1;
    st->TouchSampleCount = 0;
    g.Fx.TouchScrollActive = false;
    g.Fx.TouchScrollWindowID = 0;
}

void ImGui::FxAddScrollWheel(ImGuiWindow* window, ImGuiAxis axis, float delta)
{
    ImGuiContext& g = *GImGui;
    if (window == NULL || delta == 0.0f || window->ScrollMax[axis] <= 0.0f)
        return;

    bool created = false;
    ImGuiFxWindowState* st = FxGetOrCreateState(g.Fx.WindowStates, g.Fx.WindowMap, window->ID, &created);
    if (created)
        st->WindowID = window->ID;
    st->LastFrameTouched = g.FrameCount;
    st->Settled = false;

    // Interruption-safe handoff from touch fling into wheel/precision touchpad
    st->TouchInertiaActive[axis] = false;
    st->TouchInertiaVel[axis] = 0.0f;

    const float cur_scroll = window->Scroll[axis];
    const float max_scroll = window->ScrollMax[axis];
    if (!st->ScrollTargetActive[axis])
    {
        st->ScrollCurrentPos[axis] = cur_scroll;
        st->ScrollTargetPos[axis] = cur_scroll;
        st->LastAppliedScroll[axis] = cur_scroll;
    }

    // Precision touchpad detection: high-frequency fractional wheel deltas (< 65% of a discrete notch)
    // blend immediately into ScrollCurrentPos + gentle spring tail so 2-finger trackpad panning feels 1:1 tight & silky!
    const float notch_px = (g.Style.ScrollWheelStep > 0.0f) ? g.Style.ScrollWheelStep : 72.0f;
    const bool is_trackpad_fine = (fabsf(delta) < notch_px * 0.65f);
    if (is_trackpad_fine)
    {
        const float direct = delta * 0.42f;
        const float next_cur = st->ScrollCurrentPos[axis] + direct;
        if (next_cur >= 0.0f && next_cur <= max_scroll)
        {
            st->ScrollCurrentPos[axis] = next_cur;
            window->Scroll[axis] = next_cur;
            st->LastAppliedScroll[axis] = next_cur;
        }
    }

    // Interruption-safe overscroll reversal: if user scrolls back away from an active boundary bounce,
    // smoothly absorb & damp Overscroll + RailStretch instead of fighting the elastic rebound!
    if ((st->OverscrollVal[axis] > 0.5f && delta > 0.0f) || (st->OverscrollVal[axis] < -0.5f && delta < 0.0f))
    {
        st->OverscrollVal[axis] *= 0.28f;
        st->OverscrollVel[axis] *= 0.20f;
        st->ScrollbarRailStretchVal[axis] *= 0.28f;
        st->ScrollbarRailStretchVel[axis] *= 0.20f;
    }

    const float raw_target = st->ScrollTargetPos[axis] + delta;
    if (raw_target < 0.0f)
    {
        if (st->ScrollCurrentPos[axis] <= 4.0f)
        {
            // Already at top edge: lively elastic rubber-band pull + synchronized rail kick!
            const float excess = ImMin(-raw_target, 180.0f);
            if (g.Style.OverscrollAmount > 0.0f)
            {
                st->OverscrollVel[axis] = ImClamp(st->OverscrollVel[axis] + excess * 6.8f, -680.0f, 680.0f);
                st->ScrollbarRailStretchVel[axis] = ImClamp(st->ScrollbarRailStretchVel[axis] + excess * 4.8f, -520.0f, 520.0f);
                if (excess >= 60.0f || fabsf(st->OverscrollVal[axis]) > 8.0f)
                    st->ScrollbarActivityTimer[axis] = 0.95f;
            }
            st->ScrollTargetPos[axis] = 0.0f;
        }
        else
        {
            // Fast flick flying toward the top: preserve generous unclamped momentum so it slams cleanly at y=0!
            st->ScrollTargetPos[axis] = ImMax(raw_target, -220.0f);
        }
    }
    else if (raw_target > max_scroll)
    {
        if (st->ScrollCurrentPos[axis] >= max_scroll - 4.0f)
        {
            const float excess = ImMin(raw_target - max_scroll, 180.0f);
            if (g.Style.OverscrollAmount > 0.0f)
            {
                st->OverscrollVel[axis] = ImClamp(st->OverscrollVel[axis] - excess * 6.8f, -680.0f, 680.0f);
                st->ScrollbarRailStretchVel[axis] = ImClamp(st->ScrollbarRailStretchVel[axis] - excess * 4.8f, -520.0f, 520.0f);
                if (excess >= 60.0f || fabsf(st->OverscrollVal[axis]) > 8.0f)
                    st->ScrollbarActivityTimer[axis] = 0.95f;
            }
            st->ScrollTargetPos[axis] = max_scroll;
        }
        else
        {
            // Fast flick flying toward the bottom: preserve momentum until boundary collision!
            st->ScrollTargetPos[axis] = ImMin(raw_target, max_scroll + 220.0f);
        }
    }
    else
    {
        st->ScrollTargetPos[axis] = raw_target;
    }
    st->ScrollTargetActive[axis] = true;
}

void ImGui::FxUpdateWindowScroll(ImGuiWindow* window)
{
    ImGuiContext& g = *GImGui;
    if (window == NULL)
        return;
    window->DC.FxOverscrollOffset = ImVec2(0.0f, 0.0f);

    ImGuiFxWindowState* st = FxFindState(g.Fx.WindowStates, g.Fx.WindowMap, window->ID);
    if (st == NULL)
        return;

    const float dt = ImClamp(g.IO.DeltaTime, 1e-4f, 0.1f);
    const float ema_alpha = 1.0f - expf(-dt * 10.0f);
    for (int axis = 0; axis < 2; axis++)
    {
        if (window->ScrollMax[axis] <= 0.0f)
        {
            st->ScrollTargetActive[axis] = false;
            st->OverscrollVal[axis] = st->OverscrollVel[axis] = 0.0f;
            st->ScrollbarRailStretchVal[axis] = st->ScrollbarRailStretchVel[axis] = 0.0f;
            st->ScrollbarSpeedEma[axis] = 0.0f;
            st->ScrollbarActivityTimer[axis] = 0.0f;
            continue;
        }
        float inst_vel = 0.0f;
        // Immediate 0-frame handoff when dragging this window's scrollbar thumb: cancel residual wheel/touch inertia!
        if (g.ActiveId != 0 && g.ActiveId == GetWindowScrollbarID(window, (ImGuiAxis)axis))
        {
            st->ScrollTargetActive[axis] = false;
            st->ScrollVel[axis] = 0.0f;
            st->TouchInertiaActive[axis] = false;
            st->TouchInertiaVel[axis] = 0.0f;
        }
        // Kinetic touch inertial fling coasting (exponential iOS UIScrollView deceleration + boundary rubber-band impact!)
        if (st->TouchInertiaActive[axis] && !st->TouchScrolling)
        {
            const float max_s = window->ScrollMax[axis];
            if (fabsf(window->Scroll[axis] - IM_ROUND(st->LastAppliedScroll[axis])) > 2.5f)
            {
                st->TouchInertiaActive[axis] = false;
                st->TouchInertiaVel[axis] = 0.0f;
            }
            else
            {
                const float friction = ImMax(g.Style.TouchScrollFriction, 0.5f);
                const float v0 = st->TouchInertiaVel[axis];
                const float decay = expf(-dt * friction);
                const float v_avg = v0 * (1.0f - decay) / ImMax(dt * friction, 1e-4f);
                st->ScrollCurrentPos[axis] += v_avg * dt;
                st->TouchInertiaVel[axis] = v0 * decay;
                inst_vel = ImMax(inst_vel, fabsf(st->TouchInertiaVel[axis]));

                if (st->ScrollCurrentPos[axis] <= 0.0f && st->TouchInertiaVel[axis] < -20.0f)
                {
                    const float impact = ImMin(-st->TouchInertiaVel[axis], 960.0f);
                    if (g.Style.OverscrollAmount > 0.0f)
                    {
                        st->OverscrollVel[axis] = ImClamp(st->OverscrollVel[axis] + impact * 0.68f, -680.0f, 680.0f);
                        st->ScrollbarRailStretchVel[axis] = ImClamp(st->ScrollbarRailStretchVel[axis] + impact * 0.48f, -520.0f, 520.0f);
                        if (impact >= 200.0f)
                            st->ScrollbarActivityTimer[axis] = 1.05f;
                    }
                    st->ScrollCurrentPos[axis] = 0.0f;
                    st->TouchInertiaVel[axis] = 0.0f;
                    st->TouchInertiaActive[axis] = false;
                }
                else if (st->ScrollCurrentPos[axis] >= max_s && st->TouchInertiaVel[axis] > 20.0f)
                {
                    const float impact = ImMin(st->TouchInertiaVel[axis], 960.0f);
                    if (g.Style.OverscrollAmount > 0.0f)
                    {
                        st->OverscrollVel[axis] = ImClamp(st->OverscrollVel[axis] - impact * 0.68f, -680.0f, 680.0f);
                        st->ScrollbarRailStretchVel[axis] = ImClamp(st->ScrollbarRailStretchVel[axis] - impact * 0.48f, -520.0f, 520.0f);
                        if (impact >= 200.0f)
                            st->ScrollbarActivityTimer[axis] = 1.05f;
                    }
                    st->ScrollCurrentPos[axis] = max_s;
                    st->TouchInertiaVel[axis] = 0.0f;
                    st->TouchInertiaActive[axis] = false;
                }
                else
                {
                    st->ScrollCurrentPos[axis] = ImClamp(st->ScrollCurrentPos[axis], 0.0f, max_s);
                    if (fabsf(st->TouchInertiaVel[axis]) < 14.0f)
                    {
                        st->TouchInertiaVel[axis] = 0.0f;
                        st->TouchInertiaActive[axis] = false;
                    }
                }
                window->Scroll[axis] = st->ScrollCurrentPos[axis];
                st->LastAppliedScroll[axis] = window->Scroll[axis];
            }
        }
        if (st->ScrollTargetActive[axis])
        {
            // Compare against rounded last-applied value so CalcNextScrollFromScrollTargetAndClamp's integer rounding never cancels smooth scrolling
            if (fabsf(window->Scroll[axis] - IM_ROUND(st->LastAppliedScroll[axis])) > 1.5f)
            {
                st->ScrollTargetActive[axis] = false;
                st->ScrollVel[axis] = 0.0f;
            }
            else
            {
                const float max_s = window->ScrollMax[axis];
                st->ScrollTargetPos[axis] = ImClamp(st->ScrollTargetPos[axis], -260.0f, max_s + 260.0f);
                const bool settled = FxStepSpring1D(st->ScrollCurrentPos[axis], st->ScrollVel[axis], st->ScrollTargetPos[axis], g.Style.ScrollSpring, dt, 0.20f, 0.8f);
                inst_vel = fabsf(st->ScrollVel[axis]);

                // Kinetic top boundary collision: convert fast arrival momentum directly into generous rubber-band + overshoot + rail sync!
                if (st->ScrollCurrentPos[axis] <= 0.0f && (st->ScrollTargetPos[axis] < 0.0f || st->ScrollVel[axis] < -35.0f))
                {
                    const float impact = ImMin(ImMax(-st->ScrollVel[axis], -st->ScrollTargetPos[axis] * 5.0f), 920.0f);
                    if (g.Style.OverscrollAmount > 0.0f && impact > 15.0f)
                    {
                        st->OverscrollVel[axis] = ImClamp(st->OverscrollVel[axis] + impact * 0.68f, -680.0f, 680.0f);
                        st->ScrollbarRailStretchVel[axis] = ImClamp(st->ScrollbarRailStretchVel[axis] + impact * 0.48f, -520.0f, 520.0f);
                        if (impact >= 220.0f)
                            st->ScrollbarActivityTimer[axis] = 1.05f;
                    }
                    st->ScrollCurrentPos[axis] = 0.0f;
                    st->ScrollTargetPos[axis] = 0.0f;
                    st->ScrollVel[axis] = 0.0f;
                    st->ScrollTargetActive[axis] = false;
                }
                // Kinetic bottom boundary collision
                else if (st->ScrollCurrentPos[axis] >= max_s && (st->ScrollTargetPos[axis] > max_s || st->ScrollVel[axis] > 35.0f))
                {
                    const float impact = ImMin(ImMax(st->ScrollVel[axis], (st->ScrollTargetPos[axis] - max_s) * 5.0f), 920.0f);
                    if (g.Style.OverscrollAmount > 0.0f && impact > 15.0f)
                    {
                        st->OverscrollVel[axis] = ImClamp(st->OverscrollVel[axis] - impact * 0.68f, -680.0f, 680.0f);
                        st->ScrollbarRailStretchVel[axis] = ImClamp(st->ScrollbarRailStretchVel[axis] - impact * 0.48f, -520.0f, 520.0f);
                        if (impact >= 220.0f)
                            st->ScrollbarActivityTimer[axis] = 1.05f;
                    }
                    st->ScrollCurrentPos[axis] = max_s;
                    st->ScrollTargetPos[axis] = max_s;
                    st->ScrollVel[axis] = 0.0f;
                    st->ScrollTargetActive[axis] = false;
                }
                else
                {
                    st->ScrollCurrentPos[axis] = ImClamp(st->ScrollCurrentPos[axis], 0.0f, max_s);
                    if (settled)
                        st->ScrollTargetActive[axis] = false;
                }

                window->Scroll[axis] = st->ScrollCurrentPos[axis];
                st->LastAppliedScroll[axis] = window->Scroll[axis];
            }
        }

        // Strict EMA-smoothed speed gate: 1-2 casual wheel notches (~240-480 px/s EMA) keep the rail 100% hidden!
        // Only genuinely accelerated rapid scrolling (>= 950 px/s EMA) reveals the rail automatically!
        st->ScrollbarSpeedEma[axis] = ImLerp(st->ScrollbarSpeedEma[axis], inst_vel, ema_alpha);
        if (st->ScrollbarSpeedEma[axis] < 1.0f && inst_vel < 1.0f)
            st->ScrollbarSpeedEma[axis] = 0.0f;
        if (st->ScrollbarSpeedEma[axis] >= 950.0f)
            st->ScrollbarActivityTimer[axis] = ImMax(st->ScrollbarActivityTimer[axis], 0.85f);

        // Lively underdamped rubber-band overscroll spring (damping=0.50 -> lush ~16% organic elastic overshoot rebound!)
        if (st->TouchScrolling)
        {
            const float limit = ImMax(g.Style.OverscrollAmount, 0.0f);
            if (limit > 0.0f && fabsf(st->OverscrollVal[axis]) > 0.05f)
                window->DC.FxOverscrollOffset[axis] = limit * tanhf(st->OverscrollVal[axis] / limit);
        }
        else if (fabsf(st->OverscrollVal[axis]) > 0.05f || fabsf(st->OverscrollVel[axis]) > 0.5f)
        {
            const ImGuiSpring os_spring(190.0f, 0.50f);
            FxStepSpring1D(st->OverscrollVal[axis], st->OverscrollVel[axis], 0.0f, os_spring, dt, 0.08f, 0.4f);
            const float limit = ImMax(g.Style.OverscrollAmount, 0.0f);
            if (limit > 0.0f)
            {
                st->OverscrollVal[axis] = ImClamp(st->OverscrollVal[axis], -limit * 1.45f, limit * 1.45f);
                window->DC.FxOverscrollOffset[axis] = limit * tanhf(st->OverscrollVal[axis] / limit);
            }
            if (fabsf(st->OverscrollVal[axis]) > 3.5f || fabsf(st->OverscrollVel[axis]) > 65.0f)
                st->ScrollbarActivityTimer[axis] = ImMax(st->ScrollbarActivityTimer[axis], 0.80f);
        }

        // Synchronized scrollbar rail elastic stretch & overshoot spring (matches content overshoot phase!)
        if (fabsf(st->ScrollbarRailStretchVal[axis]) > 0.05f || fabsf(st->ScrollbarRailStretchVel[axis]) > 0.4f)
        {
            const ImGuiSpring rail_spring(200.0f, 0.50f);
            FxStepSpring1D(st->ScrollbarRailStretchVal[axis], st->ScrollbarRailStretchVel[axis], 0.0f, rail_spring, dt, 0.06f, 0.35f);
            st->ScrollbarRailStretchVal[axis] = ImClamp(st->ScrollbarRailStretchVal[axis], -34.0f, 34.0f);
        }

        if (st->ScrollbarActivityTimer[axis] > 0.0f)
            st->ScrollbarActivityTimer[axis] = ImMax(0.0f, st->ScrollbarActivityTimer[axis] - dt);
    }
}

void ImGui::FxQueueWindowScrollbar(ImGuiWindow* window, ImGuiID id, ImGuiAxis axis, const ImRect& bb_frame, const ImRect& bb, float grab_v_norm, float grab_h_pixels, float alpha, bool hovered, bool held, ImDrawFlags draw_rounding_flags)
{
    ImGuiContext& g = *GImGui;
    if (window == NULL || axis < 0 || axis > 1)
        return;
    ImGuiFxWindowState* st = FxGetOrCreateState(g.Fx.WindowStates, g.Fx.WindowMap, window->ID, NULL);
    st->WindowID = window->ID;
    st->LastFrameTouched = g.FrameCount;

    // Process direct thumb over-drag rubber-band here in Begin() so window->DC.FxOverscrollOffset
    // is updated on the EXACT SAME frame before FxApplyWindowOverscroll() runs in ImGui::End()!
    if (held && g.IO.MouseDown[0] && IsMousePosValid(&g.IO.MousePos))
    {
        // Clean interruption: grabbing the scrollbar thumb cancels residual wheel inertia immediately!
        st->ScrollTargetActive[axis] = false;
        st->ScrollVel[axis] = 0.0f;
        const float dt = ImClamp(g.IO.DeltaTime, 1e-4f, 0.1f);
        st->ScrollbarActivityTimer[axis] = 0.90f;
        float raw_over = 0.0f;
        if (g.IO.MousePos[axis] < bb.Min[axis])      raw_over = bb.Min[axis] - g.IO.MousePos[axis];
        else if (g.IO.MousePos[axis] > bb.Max[axis]) raw_over = bb.Max[axis] - g.IO.MousePos[axis];
        if (fabsf(raw_over) > 1.0f && g.Style.OverscrollAmount > 0.0f)
        {
            const float target_os = g.Style.OverscrollAmount * tanhf(raw_over * 0.35f / ImMax(g.Style.OverscrollAmount, 1.0f));
            FxStepSpring1D(st->OverscrollVal[axis], st->OverscrollVel[axis], target_os, ImGuiSpring(520.0f, 0.82f), dt, 0.05f, 0.3f);
            FxStepSpring1D(st->ScrollbarRailStretchVal[axis], st->ScrollbarRailStretchVel[axis], target_os * 0.65f, ImGuiSpring(520.0f, 0.82f), dt, 0.05f, 0.3f);
            window->DC.FxOverscrollOffset[axis] = g.Style.OverscrollAmount * tanhf(st->OverscrollVal[axis] / g.Style.OverscrollAmount);
        }
    }

    ImGuiFxPendingScrollbar& ps = st->PendingScrollbars[axis];
    ps.Active = true;
    ps.ID = id;
    ps.FrameBB = bb_frame;
    ps.InnerBB = bb;
    ps.GrabNorm = grab_v_norm;
    ps.GrabPixels = grab_h_pixels;
    ps.Alpha = alpha;
    ps.Hovered = hovered;
    ps.Held = held;
    ps.RoundingFlags = draw_rounding_flags;
}

void ImGui::FxFlushWindowScrollbars(ImGuiWindow* window)
{
    ImGuiContext& g = *GImGui;
    if (window == NULL || window->Collapsed || window->Hidden)
        return;
    ImGuiFxWindowState* st = FxFindState(g.Fx.WindowStates, g.Fx.WindowMap, window->ID);
    if (st == NULL || (!st->PendingScrollbars[0].Active && !st->PendingScrollbars[1].Active))
        return;

    if (window->FxOverlayDrawList == NULL)
    {
        window->FxOverlayDrawList = IM_NEW(ImDrawList)(&g.DrawListSharedData);
        window->FxOverlayDrawList->_OwnerName = window->Name;
        window->FxOverlayDrawList->_ResetForNewFrame();
    }
    ImDrawList* dl = window->FxOverlayDrawList;
    dl->Flags = window->DrawList->Flags;
    dl->PushTexture(g.Font->OwnerAtlas->TexRef);
    dl->PushClipRect(window->OuterRectClipped.Min, window->OuterRectClipped.Max, false);

    for (int axis = 0; axis < 2; axis++)
    {
        ImGuiFxPendingScrollbar& ps = st->PendingScrollbars[axis];
        if (!ps.Active)
            continue;
        ps.Active = false;
        FxRenderScrollbar(window, ps.ID, (ImGuiAxis)axis, ps.FrameBB, ps.InnerBB, ps.GrabNorm, ps.GrabPixels, ps.Alpha, ps.Hovered, ps.Held, ps.RoundingFlags, dl);
    }
    dl->PopClipRect();
    dl->PopTexture();
}

// Adaptive Zero-Layout-Cost Liquid Glass Page Scrollbar:
// - Zero layout gutter stolen: floats directly ON TOP of full-bleed window content (flushed in ImGui::End())
// - Idle/slow scroll: displays ONLY an ultra-narrow crisp snow-white pill thumb (~3.6px), rail stays completely hidden!
// - Fast scroll (>= 950 px/s EMA) or top/bottom impact: rail reveals & synchronizes elastically with rubber-band squash + overshoot!
// - Mouse near or hovering scrollbar: rail smoothly reveals (narrower ~3.8px) and snow-white thumb expands ON TOP (~8.8px).
// - Pressed / Dragged (held): swells larger (+34%) & melts into crystal-clear transparent Snell's Law Optical Liquid Glass
//   matching the iOS 27 slider capsule 1:1, refracting live scrolling content underneath (including nested BeginChild layouts!).
bool ImGui::FxRenderScrollbar(ImGuiWindow* window, ImGuiID id, ImGuiAxis axis, const ImRect& bb_frame, const ImRect& bb, float grab_v_norm, float grab_h_pixels, float alpha, bool hovered, bool held, ImDrawFlags draw_rounding_flags, ImDrawList* dl_override)
{
    IM_UNUSED(id);
    IM_UNUSED(draw_rounding_flags);
    ImGuiContext& g = *GImGui;
    const ImGuiStyle& style = g.Style;
    if (!style.SmoothScroll || window == NULL || window->DrawList == NULL)
        return false;

    bool created = false;
    ImGuiFxWindowState* st = FxGetOrCreateState(g.Fx.WindowStates, g.Fx.WindowMap, window->ID, &created);
    if (created)
        st->WindowID = window->ID;
    st->LastFrameTouched = g.FrameCount;

    const float dt = ImClamp(g.IO.DeltaTime, 1e-4f, 0.1f);
    const bool is_x = (axis == ImGuiAxis_X);

    // Strict EMA-gated speed trigger: slow/casual scrolling (1-2 normal wheel notches) keeps rail 100% hidden!
    // Only external non-wheel jumps or accelerated spinning exceeding >= 950 px/s EMA reveal the rail!
    const float cur_scroll = window->Scroll[axis];
    if (!st->ScrollbarPrevScrollInit[axis])
    {
        st->ScrollbarPrevScroll[axis] = cur_scroll;
        st->ScrollbarPrevScrollInit[axis] = true;
    }
    else
    {
        if (!st->ScrollTargetActive[axis])
        {
            const float inst_speed = fabsf(cur_scroll - st->ScrollbarPrevScroll[axis]) / dt;
            const float ema_alpha = 1.0f - expf(-dt * 10.0f);
            st->ScrollbarSpeedEma[axis] = ImLerp(st->ScrollbarSpeedEma[axis], inst_speed, ema_alpha);
            if (st->ScrollbarSpeedEma[axis] >= 950.0f)
                st->ScrollbarActivityTimer[axis] = ImMax(st->ScrollbarActivityTimer[axis], 0.85f);
        }
        st->ScrollbarPrevScroll[axis] = cur_scroll;
    }

    // Proximity detection: mouse near the scrollbar strip inside this window (triggers rail reveal + thumb enlargement!)
    // Strictly suppressed during active window resize so sweeping across the scrollbar never visually pops it out!
    const bool resizing_any = window->ResizingThisFrame || (window->ResizeHandleHeld >= 0) || (g.Fx.ActiveResizeWindowID != 0);
    bool near_mouse = (hovered || held) && !resizing_any;
    if (!near_mouse && !resizing_any && IsMousePosValid(&g.IO.MousePos) && g.HoveredWindow != NULL && g.HoveredWindow->RootWindow == window->RootWindow)
    {
        ImRect bb_prox = bb_frame;
        if (is_x)
        {
            bb_prox.Min.y -= 26.0f;
            bb_prox.Max.y += 4.0f;
            bb_prox.Min.x -= 6.0f;
            bb_prox.Max.x += 6.0f;
        }
        else
        {
            bb_prox.Min.x -= 26.0f;
            bb_prox.Max.x += 4.0f;
            bb_prox.Min.y -= 6.0f;
            bb_prox.Max.y += 6.0f;
        }
        if (bb_prox.Contains(g.IO.MousePos))
            near_mouse = true;
    }

    const float os = window->DC.FxOverscrollOffset[axis];
    const float rs = st->ScrollbarRailStretchVal[axis];
    const bool is_fast_or_impact = (st->ScrollbarActivityTimer[axis] > 0.0f) || (fabsf(os) > 3.5f) || (fabsf(rs) > 2.0f);

    const float target_reveal = (near_mouse || hovered || held || is_fast_or_impact) ? 1.0f : 0.0f;
    const float target_expand = held ? 1.0f : (hovered ? 0.94f : (near_mouse ? 0.78f : 0.0f));
    const float target_press  = held ? 1.0f : 0.0f;

    FxStepSpring1D(st->ScrollbarRevealVal[axis], st->ScrollbarRevealVel[axis], target_reveal, ImGuiSpring::Crisp(0.24f), dt, 1e-3f, 5e-3f);
    FxStepSpring1D(st->ScrollbarExpandVal[axis], st->ScrollbarExpandVel[axis], target_expand, ImGuiSpring(420.0f, 0.72f), dt, 1e-3f, 5e-3f);
    FxStepSpring1D(st->ScrollbarPressVal[axis],  st->ScrollbarPressVel[axis],  target_press,  ImGuiSpring(460.0f, 0.70f), dt, 1e-3f, 5e-3f);

    const float track_len_orig = ImMax(bb.GetSize()[axis], 1.0f);
    // Exact normalized scroll position from live Scroll/ScrollMax so thumb hits top IF AND ONLY IF Scroll == 0!
    const float target_pos_01 = (window->ScrollMax[axis] > 1e-4f)
        ? FxClamp01(window->Scroll[axis] / window->ScrollMax[axis])
        : 0.0f;
    IM_UNUSED(grab_v_norm);
    if (!st->ScrollbarThumbPosInit[axis])
    {
        st->ScrollbarThumbPosVal[axis] = target_pos_01;
        st->ScrollbarThumbPosVel[axis] = 0.0f;
        st->ScrollbarThumbPosInit[axis] = true;
    }
    else if (held)
    {
        st->ScrollbarThumbPosVal[axis] = target_pos_01;
        st->ScrollbarThumbPosVel[axis] = 0.0f;
    }
    else
    {
        FxStepSpring1D(st->ScrollbarThumbPosVal[axis], st->ScrollbarThumbPosVel[axis], target_pos_01, ImGuiSpring(480.0f, 0.78f), dt, 1e-4f, 1e-3f);
    }

    const float reveal  = FxClamp01(st->ScrollbarRevealVal[axis]);
    const float expand  = ImClamp(st->ScrollbarExpandVal[axis], 0.0f, 1.15f);
    const float expand01 = FxClamp01(expand);
    const float press   = FxClamp01(st->ScrollbarPressVal[axis]);

    const float avail_cross = is_x ? bb_frame.GetHeight() : bb_frame.GetWidth();
    const float main_min_f  = bb_frame.Min[axis];
    const float main_max_f  = bb_frame.Max[axis];
    const float main_min_b  = bb.Min[axis];
    const float main_max_b  = bb.Max[axis];

    const float impact_px = ImClamp(rs * 0.72f + os * 0.42f, -22.0f, 22.0f);
    const float pos_01 = ImClamp(st->ScrollbarThumbPosVal[axis], 0.0f, 1.0f);
    // Distinguish active boundary compression (slamming into edge) vs elastic overshoot rebound (bouncing away from edge!)
    float signed_compress = 0.0f;
    if (pos_01 < 0.08f)      signed_compress = impact_px / 14.0f;   // >0 squash against top, <0 elastic rebound elongation!
    else if (pos_01 > 0.92f) signed_compress = -impact_px / 14.0f;  // >0 squash against bottom, <0 elastic rebound elongation!
    const float compress_strain = FxClamp01(signed_compress);
    const float rebound_stretch = FxClamp01(-signed_compress * 1.4f);

    // Cross-axis buoyant liquid pull while dragging page scrollbar thumb + velocity-driven volume-preserving elongation!
    float target_drag_cross = 0.0f;
    if (held && IsMousePosValid(&g.IO.MousePos))
    {
        const float delta_cross = is_x ? (g.IO.MousePos.y - bb_frame.GetCenter().y) : (g.IO.MousePos.x - bb_frame.GetCenter().x);
        target_drag_cross = 3.2f * tanhf(delta_cross / 28.0f);
    }
    FxStepSpring1D(st->ScrollbarDragCrossVal[axis], st->ScrollbarDragCrossVel[axis], target_drag_cross,
                   held ? ImGuiSpring(500.0f, 0.78f) : ImGuiSpring(260.0f, 0.46f), dt, 0.04f, 0.25f);
    const float drag_vel_stretch = ImClamp(fabsf(st->ScrollbarThumbPosVel[axis]) * 0.16f, 0.0f, 0.34f) * ImMax(press, expand01 * 0.45f);

    const float cross_outer = is_x ? (bb_frame.Max.y - 3.4f) : (bb_frame.Max.x - 3.4f);
    const float cross_mid   = is_x ? bb_frame.GetCenter().y  : bb_frame.GetCenter().x;
    const float cross_c     = ImLerp(cross_outer, cross_mid, ImMax(reveal, expand01)) + st->ScrollbarDragCrossVal[axis];

    const float top_round = ((window->Flags & ImGuiWindowFlags_NoTitleBar) != 0)
        ? (st->HasDrawerCornerRadii ? ImMax(st->DrawerCornerRadii.x, st->DrawerCornerRadii.y) : window->WindowRounding)
        : 0.0f;
    const float bot_round = st->HasDrawerCornerRadii ? ImMax(st->DrawerCornerRadii.z, st->DrawerCornerRadii.w) : window->WindowRounding;
    const float inset_min = ImMin(ImMax(6.0f, (is_x ? bot_round : top_round) * 0.85f), (main_max_b - main_min_b) * 0.18f);
    const float inset_max = ImMin(ImMax(6.0f, bot_round * 0.85f), (main_max_b - main_min_b) * 0.18f);
    float rail_base_min = main_min_b + inset_min;
    if (!is_x && st->IsDrawer && st->DrawerHeaderHeight > 0.0f)
        rail_base_min = ImMax(rail_base_min, ImMin(window->Pos.y + st->DrawerHeaderHeight * 0.72f, main_max_b - 36.0f));
    const float rail_base_max = main_max_b - inset_max;
    float rail_min = rail_base_min;
    float rail_max = rail_base_max;
    if (impact_px > 0.0f)
    {
        rail_min = ImClamp(rail_base_min + impact_px * 0.22f, main_min_f + 1.0f, rail_base_max - 6.0f);
        rail_max = ImClamp(rail_base_max + impact_px * 0.68f, rail_min + 6.0f, main_max_f - 1.0f);
    }
    else if (impact_px < 0.0f)
    {
        rail_min = ImClamp(rail_base_min + impact_px * 0.68f, main_min_f + 1.0f, rail_base_max - 6.0f);
        rail_max = ImClamp(rail_base_max + impact_px * 0.22f, rail_min + 6.0f, main_max_f - 1.0f);
    }

    ImDrawList* dl = (dl_override != NULL) ? dl_override : window->DrawList;
    const bool is_light_theme = FxColorLuma(GetColorU32(ImGuiCol_WindowBg)) > 0.62f;

    // Compute thumb thickness first so rail & expanded pressed Liquid Glass capsule stay strictly concentric
    // and never get their outer Fresnel rim sliced flat by the window border clip rect!
    // Press swells WIDTH ONLY into calm crystal Optical Liquid Glass (length stays constant on press!).
    const float u = FxGetUiScale();
    const float idle_thick   = 3.6f * u;
    const float active_thick = ImMin(avail_cross * 0.48f, 5.8f * u);
    const float hover_thick  = ImMin(avail_cross * 0.74f, 8.8f * u);
    const float press_target_thick = ImMax(avail_cross * 1.65f, 22.0f * u);
    float thumb_thick = ImLerp(ImLerp(idle_thick, active_thick, reveal), hover_thick, expand);
    thumb_thick = ImLerp(thumb_thick, press_target_thick, press);
    thumb_thick *= (1.0f + 0.42f * compress_strain - 0.10f * rebound_stretch - 0.20f * drag_vel_stretch);
    thumb_thick = ImClamp(thumb_thick, 3.0f * u, ImMax(press_target_thick + 5.0f * u, 24.0f * u));
    const float safe_margin = ImLerp(1.5f, 3.0f, press) * u;
    const float cross_c_safe = is_x
        ? ImClamp(cross_c, bb_frame.Min.y - 6.0f * u, bb_frame.Max.y - thumb_thick * 0.5f - safe_margin)
        : ImClamp(cross_c, bb_frame.Min.x - 6.0f * u, bb_frame.Max.x - thumb_thick * 0.5f - safe_margin);

    // 1. Rail (导轨): HIDDEN when still or slow-scrolling; strictly NARROWER than expanded thumb (~3.8px * u)!
    const float rail_thick = ImMin(ImLerp(2.0f * u, 3.8f * u, reveal) * (1.0f - 0.18f * compress_strain + 0.08f * rebound_stretch), avail_cross * 0.38f);
    if (reveal > 0.01f && rail_max > rail_min + 2.0f)
    {
        const float rail_a = (is_light_theme ? 0.15f : 0.18f) * reveal * (1.0f + 0.45f * compress_strain) * alpha * style.Alpha;
        const ImU32 rail_col = is_light_theme
            ? IM_COL32(15, 23, 42, (int)(FxClamp01(rail_a) * 255.0f + 0.5f))
            : IM_COL32(255, 255, 255, (int)(FxClamp01(rail_a) * 255.0f + 0.5f));
        ImRect rail_rect;
        if (is_x) rail_rect = ImRect(rail_min, cross_c_safe - rail_thick * 0.5f, rail_max, cross_c_safe + rail_thick * 0.5f);
        else      rail_rect = ImRect(cross_c_safe - rail_thick * 0.5f, rail_min, cross_c_safe + rail_thick * 0.5f, rail_max);
        dl->AddRectFilled(rail_rect.Min, rail_rect.Max, rail_col, rail_thick * 0.5f);
    }

    // 2. Scrollbar Thumb (滑块) — MATCHES iOS 27 Slider Capsule & Calm Twin Crystal Glass:
    //    - Idle / Hover (NOT pressed): crisp snow-white pill (#FFFFFF) riding ON TOP of narrower rail!
    //    - Pressed / Dragged (held -> press > 0.01): swells WIDTH ONLY into calm crystal Optical Liquid Glass
    //      (keeps length constant on press; strict interior stillness, narrow optical bevel, ZERO soap-bubble look!)
    //    - Exact top/bottom mapping: thumb_min == rail_min IF AND ONLY IF pos_01 == 0.0 (never hits top early!)
    const float rail_span = ImMax(rail_max - rail_min, 2.0f);
    const float scaled_base_len = ImClamp(grab_h_pixels * (rail_span / track_len_orig), ImMin(22.0f, rail_span), rail_span);
    float thumb_len = scaled_base_len * (1.0f - 0.50f * compress_strain + 0.16f * rebound_stretch);
    thumb_len = ImClamp(thumb_len, ImMin(12.0f, rail_span), rail_span);

    float thumb_min = rail_min + pos_01 * ImMax(rail_span - thumb_len, 0.0f);
    float thumb_max = thumb_min + thumb_len;
    if (impact_px > 0.1f && pos_01 <= 0.005f)
    {
        thumb_min = rail_min;
        thumb_max = rail_min + thumb_len;
    }
    else if (impact_px < -0.1f && pos_01 >= 0.995f)
    {
        thumb_max = rail_max;
        thumb_min = rail_max - thumb_len;
    }

    ImRect thumb_rect;
    if (is_x) thumb_rect = ImRect(thumb_min, cross_c_safe - thumb_thick * 0.5f, thumb_max, cross_c_safe + thumb_thick * 0.5f);
    else      thumb_rect = ImRect(cross_c_safe - thumb_thick * 0.5f, thumb_min, cross_c_safe + thumb_thick * 0.5f, thumb_max);
    const float thumb_r = thumb_thick * 0.5f;

    if (style.GlassEnabled && (expand01 > 0.05f || press > 0.05f))
    {
        const float sh_a = ((is_light_theme ? 0.13f : 0.22f) * expand01 + 0.08f * press) * alpha * style.Alpha;
        dl->AddShadowRect(thumb_rect.Min, thumb_rect.Max, IM_COL32(0, 0, 0, (int)(sh_a * 255.0f + 0.5f)), 3.8f + 3.5f * press, ImVec2(0.0f, 1.4f + 1.0f * press), thumb_r);
    }

    // Crisp snow-white pill at rest/hover -> melts into crystal-clear Optical Liquid Glass magnifying droplet ONLY when pressed/dragged!
    const float rest_white_a = ImLerp(0.84f, 0.98f, ImMax(expand01, reveal * 0.5f));
    const float white_alpha = FxClamp01(ImLerp(rest_white_a, is_light_theme ? 0.15f : 0.11f, press));
    if (style.GlassEnabled && press > 0.01f && (g.IO.BackendFlags & ImGuiBackendFlags_RendererHasLiquidGlass) != 0)
    {
        ImGuiLiquidGlassParams lp;
        lp.RectMin = thumb_rect.Min;
        lp.RectMax = thumb_rect.Max;
        lp.CornerRadii = ImVec4(thumb_r, thumb_r, thumb_r, thumb_r);
        lp.CornerSmoothing = style.CornerSmoothing;
        lp.BlurRadius = 0.65f;
        lp.RefractionHeight = ImClamp(thumb_thick * 0.52f, 8.0f, 11.5f);
        lp.RefractionAmount = 22.0f * press;
        lp.DepthEffect = 0.34f * press;
        lp.ChromaticAberration = 0.45f * press;
        lp.Saturation = 1.52f;
        lp.LuminanceMapIntensity = is_light_theme ? 0.06f : 0.04f;
        lp.Brightness = (is_light_theme ? 0.03f : 0.065f) * press;
        lp.HighlightAngle = style.GlassHighlightAngle;
        lp.HighlightFalloff = 1.85f;
        lp.RimAlpha = (is_light_theme ? 0.90f : 0.94f) * press;
        lp.InnerShadowAlpha = (is_light_theme ? 0.12f : 0.10f) * press;
        lp.TintColor = is_light_theme ? ImVec4(1.0f, 1.0f, 1.0f, white_alpha) : ImVec4(0.90f, 0.95f, 1.0f, white_alpha);
        lp.Opacity = alpha * style.Alpha;
        dl->AddLiquidGlass(lp);
        if (IsMousePosValid(&g.IO.MousePos))
            FxDrawCursorLightScatter(dl, thumb_rect, g.IO.MousePos, 0.70f * press * alpha * style.Alpha, thumb_r, is_light_theme);
        if (is_light_theme)
            dl->AddRect(thumb_rect.Min, thumb_rect.Max, IM_COL32(15, 23, 42, (int)(28.0f * press * alpha * style.Alpha)), thumb_r, 1.0f);
    }
    else
    {
        const ImU32 pill_col = IM_COL32(255, 255, 255, (int)(ImMax(white_alpha, 0.32f) * alpha * style.Alpha * 255.0f + 0.5f));
        dl->AddRectFilled(thumb_rect.Min, thumb_rect.Max, pill_col, thumb_r);
        if (press > 0.02f)
            FxDrawGlassHighlightAndSheen(dl, thumb_rect.Min, thumb_rect.Max, thumb_r, (0.76f * press) * alpha * style.Alpha, (0.18f * press) * alpha * style.Alpha, style.GlassHighlightAngle, is_light_theme, ImDrawFlags_RoundAll);
        else if (is_light_theme)
            dl->AddRect(thumb_rect.Min, thumb_rect.Max, IM_COL32(15, 23, 42, (int)(32.0f * alpha * style.Alpha)), thumb_r, 1.0f);
    }

    return true;
}

static void FxApplyOverscrollToChildSubtree(ImGuiWindow* child, const ImDrawTransform& os_xf, const ImRect& parent_clip, const ImVec4& fs_clip)
{
    if (child == NULL)
        return;
    ImDrawList* dls[2] = { child->DrawList, child->FxOverlayDrawList };
    for (int di = 0; di < 2; di++)
    {
        ImDrawList* dl = dls[di];
        if (dl != NULL && (dl->VtxBuffer.Size > 0 || dl->_CallbacksDataBuf.Size > 0))
        {
            if (dl->VtxBuffer.Size > 0)
                dl->TransformVertices(0, dl->VtxBuffer.Size, os_xf);
            ImDrawFx os_fx;
            os_fx.Transform = os_xf;
            FxApplyFxToLiquidGlassCallbacks(dl, 0, os_fx);
            for (int ci = 0; ci < dl->CmdBuffer.Size; ci++)
            {
                ImVec4& cr = dl->CmdBuffer[ci].ClipRect;
                if (cr.x <= fs_clip.x + 1.0f && cr.y <= fs_clip.y + 1.0f && cr.z >= fs_clip.z - 1.0f && cr.w >= fs_clip.w - 1.0f)
                    continue;
                const ImVec2 p0 = os_xf.Apply(ImVec2(cr.x, cr.y));
                const ImVec2 p1 = os_xf.Apply(ImVec2(cr.z, cr.w));
                cr.x = ImMax(ImMin(p0.x, p1.x), parent_clip.Min.x);
                cr.y = ImMax(ImMin(p0.y, p1.y), parent_clip.Min.y);
                cr.z = ImMin(ImMax(p0.x, p1.x), parent_clip.Max.x);
                cr.w = ImMin(ImMax(p0.y, p1.y), parent_clip.Max.y);
                if (cr.z < cr.x) cr.z = cr.x;
                if (cr.w < cr.y) cr.w = cr.y;
            }
        }
    }
    if (child->DC.FxHasOverscrollTransform)
        child->DC.FxLastOverscrollTransform = os_xf * child->DC.FxLastOverscrollTransform;
    else
        child->DC.FxLastOverscrollTransform = os_xf;
    child->DC.FxHasOverscrollTransform = true;
    child->DC.FxLastOverscrollClipRect = parent_clip;

    for (int i = 0; i < child->DC.ChildWindows.Size; i++)
        FxApplyOverscrollToChildSubtree(child->DC.ChildWindows[i], os_xf, parent_clip, fs_clip);
}

static bool FxComputeWindowOverscrollTransform(ImGuiWindow* window, ImDrawTransform* out_xf)
{
    if (window == NULL || out_xf == NULL)
        return false;
    ImVec2 off = window->DC.FxOverscrollOffset;
    if (window->ScrollMax.x <= 0.0f) off.x = 0.0f;
    if (window->ScrollMax.y <= 0.0f) off.y = 0.0f;
    if (fabsf(off.x) < 0.05f && fabsf(off.y) < 0.05f)
        return false;

    const ImRect& ir = window->InnerClipRect;
    ImVec2 pivot = ir.GetCenter();
    ImVec2 stretch(1.0f, 1.0f);
    if (fabsf(off.y) > 0.1f && ir.GetHeight() > 24.0f)
    {
        pivot.y = (window->Scroll.y <= 1.0f) ? ir.Min.y : ir.Max.y;
        const float sign_pull = (window->Scroll.y <= 1.0f) ? off.y : -off.y;
        stretch.y = ImClamp(1.0f + 0.045f * tanhf(sign_pull / 30.0f), 0.96f, 1.055f);
    }
    if (fabsf(off.x) > 0.1f && ir.GetWidth() > 24.0f)
    {
        pivot.x = (window->Scroll.x <= 1.0f) ? ir.Min.x : ir.Max.x;
        const float sign_pull = (window->Scroll.x <= 1.0f) ? off.x : -off.x;
        stretch.x = ImClamp(1.0f + 0.040f * tanhf(sign_pull / 30.0f), 0.96f, 1.050f);
    }
    *out_xf = ImDrawTransform::Translate(off * 0.88f) * ImDrawTransform::Scale(stretch, pivot);
    return true;
}

static ImVec2 FxApplyWindowOverscrollToPoint(ImGuiWindow* window, ImVec2 pt)
{
    for (ImGuiWindow* w = window; w != NULL; w = (w->Flags & ImGuiWindowFlags_ChildWindow) ? w->ParentWindow : NULL)
    {
        ImDrawTransform os_xf;
        if (FxComputeWindowOverscrollTransform(w, &os_xf))
            pt = os_xf.Apply(pt);
    }
    return pt;
}

void ImGui::FxApplyWindowOverscroll(ImGuiWindow* window)
{
    if (window == NULL || window->DrawList == NULL)
        return;
    ImDrawTransform os_xf;
    if (!FxComputeWindowOverscrollTransform(window, &os_xf))
        return;
    const int vtx_start = window->DC.FxContentVtxStart;
    if (vtx_start < 0)
        return;

    // Combine smooth elastic translation with subtle rubber-band stretch anchored at the impacted inner edge
    // (strictly on scrollable body vertices + ALL nested ChildWindows/ListBoxes/Tables — NEVER shifts title bar or menu bar!)
    const ImRect& ir = window->InnerClipRect;

    if (vtx_start < window->DrawList->VtxBuffer.Size)
        window->DrawList->TransformVertices(vtx_start, window->DrawList->VtxBuffer.Size, os_xf);
    if (window->DC.FxContentCmdStart >= 0 && window->DC.FxContentCmdStart < window->DrawList->CmdBuffer.Size)
    {
        ImDrawFx os_fx;
        os_fx.Transform = os_xf;
        FxApplyFxToLiquidGlassCallbacks(window->DrawList, window->DC.FxContentCmdStart, os_fx);

        // Local scissors (including the tab indicator and overline) travel with their content.
        // Edges supplied by the inner window clip stay fixed at the scrolling viewport.
        for (int i = window->DC.FxContentCmdStart; i < window->DrawList->CmdBuffer.Size; i++)
        {
            ImDrawCmd& cmd = window->DrawList->CmdBuffer[i];
            ImVec4& cr = cmd.ClipRect;
            if (cmd.UserCallback != NULL || cmd.ElemCount == 0 || cr.z <= cr.x || cr.w <= cr.y)
                continue;
            const ImVec2 lo = os_xf.Apply(ImVec2(cr.x, cr.y));
            const ImVec2 hi = os_xf.Apply(ImVec2(cr.z, cr.w));
            if (cr.x > ir.Min.x) cr.x = ImClamp(lo.x, ir.Min.x, ir.Max.x);
            if (cr.y > ir.Min.y) cr.y = ImClamp(lo.y, ir.Min.y, ir.Max.y);
            if (cr.z < ir.Max.x) cr.z = ImClamp(hi.x, ir.Min.x, ir.Max.x);
            if (cr.w < ir.Max.y) cr.w = ImClamp(hi.y, ir.Min.y, ir.Max.y);
        }
    }
    // Propagate parent overscroll to every nested scrolling layout / BeginChild / BeginListBox / BeginTable!
    ImGuiContext& g = *GImGui;
    for (int i = 0; i < window->DC.ChildWindows.Size; i++)
        FxApplyOverscrollToChildSubtree(window->DC.ChildWindows[i], os_xf, ir, g.DrawListSharedData.ClipRectFullscreen);

    // Prevent double-application if EndDrawer() already called FxApplyWindowOverscroll() before End()
    window->DC.FxContentVtxStart = -1;
    window->DC.FxContentCmdStart = -1;
}

// Smooth physical spring curve for manual window resizing (borders, corners & double-click auto-fit).
// Locks the opposite edge cleanly when dragging left/top handles so the anchored side never jitters!
bool ImGui::FxUpdateWindowResize(ImGuiWindow* window, const ImVec2& pos_target, const ImVec2& size_target, bool is_resizing)
{
    ImGuiContext& g = *GImGui;
    const ImGuiStyle& style = g.Style;
    if (!style.SmoothWindowResize || window == NULL)
        return false;

    const bool has_new_target = (size_target.x != FLT_MAX || size_target.y != FLT_MAX || pos_target.x != FLT_MAX || pos_target.y != FLT_MAX);
    ImGuiFxWindowState* st = FxFindState(g.Fx.WindowStates, g.Fx.WindowMap, window->ID);
    if (!has_new_target && (st == NULL || !st->ResizeSpringActive))
        return false;

    if (st == NULL)
    {
        st = FxGetOrCreateState(g.Fx.WindowStates, g.Fx.WindowMap, window->ID, NULL);
        st->WindowID = window->ID;
        st->AppearSettled = true;
        st->ProgressVal = 1.0f;
    }
    st->LastFrameTouched = g.FrameCount;

    if (has_new_target)
    {
        if (!st->ResizeSpringActive)
        {
            st->ResizePosVal = window->Pos;
            st->ResizeSizeVal = window->SizeFull;
            st->ResizePosVel = ImVec2(0.0f, 0.0f);
            st->ResizeSizeVel = ImVec2(0.0f, 0.0f);
            st->ResizeTargetPos = window->Pos;
            st->ResizeTargetSize = window->SizeFull;
            st->ResizeLockRight = false;
            st->ResizeLockBottom = false;
            st->ResizeLastAppliedPos = window->Pos;
            st->ResizeLastAppliedSize = window->SizeFull;
            st->ResizeSpringActive = true;
        }
        if (size_target.x != FLT_MAX) st->ResizeTargetSize.x = size_target.x;
        if (size_target.y != FLT_MAX) st->ResizeTargetSize.y = size_target.y;
        if (pos_target.x != FLT_MAX)
        {
            const float cur_right = window->Pos.x + window->SizeFull.x;
            const float target_right = pos_target.x + st->ResizeTargetSize.x;
            const bool right_anchored = (fabsf(target_right - cur_right) <= 1.5f) &&
                ((fabsf(pos_target.x - window->Pos.x) > 0.25f) || (st->ResizeLockRight && fabsf(target_right - st->ResizeLockedRight) <= 1.5f));
            st->ResizeTargetPos.x = pos_target.x;
            if (right_anchored)
            {
                st->ResizeLockRight = true;
                st->ResizeLockedRight = target_right;
            }
            else if (fabsf(pos_target.x - window->Pos.x) <= 0.25f)
            {
                st->ResizeLockRight = false;
                st->ResizePosVal.x = pos_target.x;
                st->ResizePosVel.x = 0.0f;
            }
            else
            {
                st->ResizeLockRight = false;
            }
        }
        else if (size_target.x != FLT_MAX)
        {
            st->ResizeLockRight = false;
            st->ResizeTargetPos.x = window->Pos.x;
            st->ResizePosVal.x = window->Pos.x;
            st->ResizePosVel.x = 0.0f;
        }
        if (pos_target.y != FLT_MAX)
        {
            const float cur_bottom = window->Pos.y + window->SizeFull.y;
            const float target_bottom = pos_target.y + st->ResizeTargetSize.y;
            const bool bottom_anchored = (fabsf(target_bottom - cur_bottom) <= 1.5f) &&
                ((fabsf(pos_target.y - window->Pos.y) > 0.25f) || (st->ResizeLockBottom && fabsf(target_bottom - st->ResizeLockedBottom) <= 1.5f));
            st->ResizeTargetPos.y = pos_target.y;
            if (bottom_anchored)
            {
                st->ResizeLockBottom = true;
                st->ResizeLockedBottom = target_bottom;
            }
            else if (fabsf(pos_target.y - window->Pos.y) <= 0.25f)
            {
                st->ResizeLockBottom = false;
                st->ResizePosVal.y = pos_target.y;
                st->ResizePosVel.y = 0.0f;
            }
            else
            {
                st->ResizeLockBottom = false;
            }
        }
        else if (size_target.y != FLT_MAX)
        {
            st->ResizeLockBottom = false;
            st->ResizeTargetPos.y = window->Pos.y;
            st->ResizePosVal.y = window->Pos.y;
            st->ResizePosVel.y = 0.0f;
        }
    }
    else if (!is_resizing)
    {
        // Abort resize spring cleanly if external code programmatically overwrote window size/pos
        if (fabsf(window->SizeFull.x - st->ResizeLastAppliedSize.x) > 2.0f || fabsf(window->SizeFull.y - st->ResizeLastAppliedSize.y) > 2.0f ||
            fabsf(window->Pos.x - st->ResizeLastAppliedPos.x) > 2.0f || fabsf(window->Pos.y - st->ResizeLastAppliedPos.y) > 2.0f)
        {
            st->ResizeSpringActive = false;
            return false;
        }
    }

    const float dt = g.IO.DeltaTime;
    const bool sw = FxStepSpring1D(st->ResizeSizeVal.x, st->ResizeSizeVel.x, st->ResizeTargetSize.x, style.WindowResizeSpring, dt, 0.35f, 1.5f);
    const bool sh = FxStepSpring1D(st->ResizeSizeVal.y, st->ResizeSizeVel.y, st->ResizeTargetSize.y, style.WindowResizeSpring, dt, 0.35f, 1.5f);
    bool spx = true, spy = true;
    if (st->ResizeLockRight)
        st->ResizePosVal.x = st->ResizeLockedRight - st->ResizeSizeVal.x;
    else
        spx = FxStepSpring1D(st->ResizePosVal.x, st->ResizePosVel.x, st->ResizeTargetPos.x, style.WindowResizeSpring, dt, 0.35f, 1.5f);

    if (st->ResizeLockBottom)
        st->ResizePosVal.y = st->ResizeLockedBottom - st->ResizeSizeVal.y;
    else
        spy = FxStepSpring1D(st->ResizePosVal.y, st->ResizePosVel.y, st->ResizeTargetPos.y, style.WindowResizeSpring, dt, 0.35f, 1.5f);

    const ImVec2 old_pos = window->Pos;
    const ImVec2 old_size = window->SizeFull;
    window->SizeFull.x = ImMax(IMGUI_WINDOW_HARD_MIN_SIZE, IM_ROUND(st->ResizeSizeVal.x));
    window->SizeFull.y = ImMax(IMGUI_WINDOW_HARD_MIN_SIZE, IM_ROUND(st->ResizeSizeVal.y));
    if (!window->Collapsed)
        window->Size = window->SizeFull;
    window->Pos.x = st->ResizeLockRight  ? (IM_ROUND(st->ResizeLockedRight)  - window->SizeFull.x) : ImTrunc(st->ResizePosVal.x);
    window->Pos.y = st->ResizeLockBottom ? (IM_ROUND(st->ResizeLockedBottom) - window->SizeFull.y) : ImTrunc(st->ResizePosVal.y);

    // Sync VisualPos so drag smoothing never fights left/top edge resizing
    st->VisualPos = window->Pos;
    st->VisualPosVel = ImVec2(0.0f, 0.0f);
    st->HasVisualPos = true;
    st->ResizeLastAppliedPos = window->Pos;
    st->ResizeLastAppliedSize = window->SizeFull;

    if (old_pos.x != window->Pos.x || old_pos.y != window->Pos.y || old_size.x != window->SizeFull.x || old_size.y != window->SizeFull.y)
        MarkIniSettingsDirty(window);

    if (!is_resizing && sw && sh && spx && spy)
    {
        window->SizeFull.x = ImMax(IMGUI_WINDOW_HARD_MIN_SIZE, IM_ROUND(st->ResizeTargetSize.x));
        window->SizeFull.y = ImMax(IMGUI_WINDOW_HARD_MIN_SIZE, IM_ROUND(st->ResizeTargetSize.y));
        if (!window->Collapsed)
            window->Size = window->SizeFull;
        window->Pos.x = st->ResizeLockRight  ? (IM_ROUND(st->ResizeLockedRight)  - window->SizeFull.x) : ImTrunc(st->ResizeTargetPos.x);
        window->Pos.y = st->ResizeLockBottom ? (IM_ROUND(st->ResizeLockedBottom) - window->SizeFull.y) : ImTrunc(st->ResizeTargetPos.y);
        st->VisualPos = window->Pos;
        st->ResizeSpringActive = false;
    }
    st->Settled = st->Settled && !st->ResizeSpringActive;
    return true;
}

static void FxTransformLiquidGlassCallbacksRange(ImDrawList* dl, int cmd_start, const ImDrawTransform& xform, float alpha)
{
    if (dl == NULL || dl->_CallbacksDataBuf.Size == 0)
        return;
    ImDrawFx fx;
    fx.Transform = xform;
    fx.Alpha = alpha;
    for (int i = ImMax(cmd_start, 0); i < dl->CmdBuffer.Size; i++)
    {
        const ImDrawCmd& cmd = dl->CmdBuffer[i];
        if (cmd.UserCallback == ImGui::FxLiquidGlassDrawCallback && cmd.UserCallbackDataOffset >= 0 && cmd.UserCallbackDataSize == (int)sizeof(ImGuiLiquidGlassParams))
        {
            ImGuiLiquidGlassParams* p = (ImGuiLiquidGlassParams*)(dl->_CallbacksDataBuf.Data + cmd.UserCallbackDataOffset);
            FxTransformSingleLiquidGlass(p, fx);
        }
    }
}

// Twin-aligned tactile optical button background (rendered strictly BEHIND button label text):
// - Strict Twin layering:
//   * Content-layer buttons (regular opaque windows/cards): stay cohesive solid tactile G2 surfaces with silky
//     circular under-text cursor light-scatter + soft elevation shadow + pointer-tracking Fresnel rim (NEVER abruptly turn hollow!)
//   * Floating / Glass-layer buttons (FloatingOverlay / FloatingGlass / Popup): smoothly ramp crystal GPU Optical Liquid Glass
//     continuously from PressVal (ZERO 0->0.55 frame-1 jump!) + under-text cursor light-scatter, even inside Warp scopes!
bool ImGui::FxRenderButtonLiquidBackground(ImGuiWindow* window, ImGuiID id, const ImRect& bb, ImU32 fill_col, float rounding)
{
    ImGuiContext& g = *GImGui;
    const ImGuiStyle& style = g.Style;
    if (!style.GlassEnabled || style.LiquidSwell <= 0.0f || window == NULL || window->DrawList == NULL)
        return false;
    ImDrawList* dl = window->DrawList;

    const bool is_hovered = (g.HoveredId == id);
    const bool is_held = (g.ActiveId == id) && (g.IO.MouseDown[0] || g.ActiveIdSource == ImGuiInputSource_Keyboard || g.ActiveIdSource == ImGuiInputSource_Gamepad);
    ImGuiFxLiquidState* st = FxFindState(g.Fx.LiquidStates, g.Fx.LiquidMap, id);
    const float hover = st ? FxClamp01(st->HoverVal) : (is_hovered ? 0.35f : 0.0f);
    const float press = st ? FxClamp01(st->PressVal) : 0.0f;
    if (!is_held && !is_hovered && hover <= 0.01f && press <= 0.01f)
        return false;

    const float r = ImMin(rounding, ImMin(bb.GetWidth(), bb.GetHeight()) * 0.5f);
    const bool is_light_theme = FxColorLuma(GetColorU32(ImGuiCol_WindowBg)) > 0.62f;

    // If inside an active BeginLiquidAdhesion() AutoCapture group, register into the unified metaball pass
    // (Channel 0) and emit ONLY cursor light-scatter onto Channel 1 (zero seam/separate rectangle!)
    if (FxCaptureAdhesionFrame(window, bb.Min, bb.Max, fill_col, r))
    {
        if (style.LiquidGlowAlpha > 0.0f && IsMousePosValid(&g.IO.MousePos))
        {
            const float spot_i = ImMax(hover * 0.78f, press * 1.12f) * ImClamp(style.LiquidGlowAlpha / 0.22f, 0.0f, 1.5f) * style.Alpha;
            if (spot_i > 0.01f)
                FxDrawCursorLightScatter(dl, bb, g.IO.MousePos, spot_i, r, is_light_theme);
        }
        return true;
    }

    const bool is_glass_host = FxWindowIsFloatingGlassLayer(window);
    const bool use_gpu_glass = is_glass_host && (press > 0.02f) && ((g.IO.BackendFlags & ImGuiBackendFlags_RendererHasLiquidGlass) != 0);

    if (press > 0.02f)
    {
        const float sh_a = (is_light_theme ? 0.11f : 0.22f) * press * style.Alpha;
        dl->AddShadowRect(bb.Min, bb.Max, IM_COL32(0, 0, 0, (int)(sh_a * 255.0f + 0.5f)), 3.5f + 4.5f * press, ImVec2(0.0f, 1.2f + 1.4f * press), r);
    }

    if (use_gpu_glass)
    {
        ImVec4 col_v = ColorConvertU32ToFloat4(fill_col);
        col_v.w = ImLerp(col_v.w, ImClamp(col_v.w * 0.60f, 0.20f, 0.52f), press);

        ImGuiLiquidGlassParams lp;
        lp.RectMin = bb.Min;
        lp.RectMax = bb.Max;
        lp.CornerRadii = ImVec4(r, r, r, r);
        lp.CornerSmoothing = style.CornerSmoothing;
        lp.BlurRadius = 0.9f;
        lp.RefractionHeight = ImClamp(ImMin(bb.GetWidth(), bb.GetHeight()) * 0.34f, 3.5f, 7.5f);
        lp.RefractionAmount = 7.5f * press;
        lp.DepthEffect = 0.18f * press;
        lp.ChromaticAberration = 0.24f * press;
        lp.Saturation = 1.28f;
        lp.LuminanceMapIntensity = 0.04f;
        lp.Brightness = (is_light_theme ? 0.02f : 0.055f) * press;
        lp.HighlightAngle = style.GlassHighlightAngle;
        lp.HighlightFalloff = 2.0f;
        lp.RimAlpha = 0.56f * press;
        lp.InnerShadowAlpha = 0.10f * press;
        lp.TintColor = col_v;
        lp.Opacity = style.Alpha;
        dl->AddLiquidGlass(lp);
        window->DC.FxItemTracker.UsedGpuGlass = true;
    }
    else
    {
        dl->AddRectFilled(bb.Min, bb.Max, fill_col, r);
        if (style.FrameBorderSize > 0.0f)
            dl->AddRect(bb.Min, bb.Max, GetColorU32(ImGuiCol_Border), r, style.FrameBorderSize);
    }

    // Photographic 3-ring Gaussian optical light-scatter right under the mouse pointer (adaptive for Dark & Light!)
    if (style.LiquidGlowAlpha > 0.0f && IsMousePosValid(&g.IO.MousePos))
    {
        const float spot_i = ImMax(hover * 0.78f, press * 1.12f) * ImClamp(style.LiquidGlowAlpha / 0.22f, 0.0f, 1.5f) * style.Alpha;
        if (spot_i > 0.01f)
            FxDrawCursorLightScatter(dl, bb, g.IO.MousePos, spot_i, r, is_light_theme);
    }
    return true;
}

void ImGui::FxItemBegin(ImGuiWindow* window, const ImRect& bb, ImGuiID id, ImGuiItemFlags item_flags)
{
    if (window == NULL || window->DrawList == NULL)
        return;

    FxItemFlush(window);

    ImGuiContext& g = *GImGui;
    const bool has_custom = g.Fx.HasNextItemFx;
    ImDrawFx custom_fx;
    if (has_custom)
    {
        custom_fx = g.Fx.NextItemFx;
        g.Fx.HasNextItemFx = false;
    }

    const bool allow_liquid = (id != 0) && (id != window->MoveId) && (g.Style.LiquidSwell > 0.0f) && ((item_flags & ImGuiItemFlags_NoLiquid) == 0);
    const bool allow_color_tx = (id != 0) && (g.Style.ColorTransitionTime > 0.0f) && ((item_flags & ImGuiItemFlags_NoColorTransition) == 0);
    if (!has_custom && !allow_liquid && !allow_color_tx)
        return;

    ImDrawList* dl = window->DrawList;
    ImGuiFxItemTracker& tr = window->DC.FxItemTracker;
    tr.Active = true;
    tr.HasCustomFx = has_custom;
    tr.PushedNoClip = false;
    tr.MouseRemapped = false;
    tr.UsedGpuGlass = false;
    tr.AdhesionShapeIdx = -1;
    tr.ID = id;
    tr.ItemFlags = item_flags;
    tr.Rect = bb;
    tr.VtxStart = dl->VtxBuffer.Size;
    tr.IdxStart = dl->IdxBuffer.Size;
    tr.CmdStart = dl->CmdBuffer.Size;
    tr.Channel = dl->_Splitter._Current;
    if (has_custom)
    {
        tr.CustomFx = custom_fx;
        if (custom_fx.Flags & ImDrawFxFlags_NoClip)
        {
            dl->PushClipRectFullScreen();
            tr.PushedNoClip = true;
        }
        // Remap pointer input through inverse Transform + Warp immediately (0-frame lag!)
        // so ButtonBehavior / SliderBehavior / ItemHoverable hit-test where the warped widget visually appears!
        tr.MouseRemapped = FxRemapIoMouse(custom_fx, bb.GetCenter(), tr.SavedMousePos, tr.SavedMousePosPrev, tr.SavedMouseClickedPos);
        if (tr.MouseRemapped)
        {
            if (IsMouseHoveringRect(bb.Min, bb.Max))
                g.LastItemData.StatusFlags |= ImGuiItemStatusFlags_HoveredRect;
            else
                g.LastItemData.StatusFlags &= ~ImGuiItemStatusFlags_HoveredRect;
        }
    }
}

void ImGui::FxItemFlush(ImGuiWindow* window)
{
    if (window == NULL || window->DrawList == NULL)
        return;
    ImGuiFxItemTracker& tr = window->DC.FxItemTracker;
    if (!tr.Active)
        return;

    const ImGuiFxItemTracker item = tr;
    tr.Active = false;
    tr.HasCustomFx = false;
    tr.PushedNoClip = false;
    tr.MouseRemapped = false;
    tr.UsedGpuGlass = false;
    tr.AdhesionShapeIdx = -1;

    ImGuiContext& g = *GImGui;
    ImDrawList* dl = window->DrawList;

    if (dl->VtxBuffer.Size > item.VtxStart || item.AdhesionShapeIdx >= 0)
    {
        const ImGuiStyle& style = g.Style;
        if (item.ID != 0 && item.ID != window->MoveId && style.LiquidSwell > 0.0f && ((item.ItemFlags & ImGuiItemFlags_NoLiquid) == 0))
        {
            const bool is_hovered = (g.HoveredId == item.ID);
            const bool is_inputable = (item.ItemFlags & ImGuiItemFlags_Inputable) != 0;
            const bool is_held = (g.ActiveId == item.ID) && (is_inputable ? g.IO.MouseDown[0] : (g.IO.MouseDown[0] || g.ActiveIdSource == ImGuiInputSource_Keyboard || g.ActiveIdSource == ImGuiInputSource_Gamepad));
            ImGuiFxLiquidState* st = FxFindState(g.Fx.LiquidStates, g.Fx.LiquidMap, item.ID);
            if (is_held || is_hovered || (st != NULL && !st->Settled))
            {
                bool created = false;
                if (st == NULL)
                    st = FxGetOrCreateState(g.Fx.LiquidStates, g.Fx.LiquidMap, item.ID, &created);

                const ImVec2 center = item.Rect.GetCenter();
                const ImVec2 cur_mouse = ImGui::IsMousePosValid(&g.IO.MousePos) ? (g.IO.MousePos - center) : ImVec2(0.0f, 0.0f);
                const ImVec2 local_mouse = g.IO.MouseDown[0] ? cur_mouse : ImVec2(0.0f, 0.0f);

                if (created)
                {
                    st->ID = item.ID;
                    st->HoverVal = 0.0f;
                    st->HoverVel = 0.0f;
                    st->HoverPos = cur_mouse;
                    st->PressVal = 0.0f;
                    st->PressVel = 0.0f;
                    st->TapKickVal = 0.0f;
                    st->TapKickVel = 0.0f;
                    st->StartPos = local_mouse;
                    // PosVal stores continuous relative drag offset directly (never teleports when re-pressed mid-rebound!)
                    st->PosVal = ImVec2(0.0f, 0.0f);
                    st->PosVel = ImVec2(0.0f, 0.0f);
                    st->WasPressed = false;
                    st->Settled = false;
                }

                st->LastFrameTouched = g.FrameCount;
                if (st->LastFrameUpdated != g.FrameCount)
                {
                    st->LastFrameUpdated = g.FrameCount;
                    const float dt = g.IO.DeltaTime;
                    if (is_hovered || is_held)
                        st->HoverPos = cur_mouse;
                    const bool sh = FxStepSpring1D(st->HoverVal, st->HoverVel, (is_hovered || is_held) ? 1.0f : 0.0f, ImGuiSpring::Crisp(0.22f), dt, 1e-3f, 5e-3f);
                    // Clean single-spring Twin LiquidDrag physics (NO fighting TapKick double-bump!)
                    if (is_held)
                    {
                        if (!st->WasPressed)
                        {
                            st->StartPos = local_mouse;
                            // Clean single initial velocity impulse so quick 1-2 frame taps still visibly pulse smoothly!
                            if (st->PressVal < 0.25f)
                                st->PressVel = ImMax(st->PressVel, 3.6f);
                        }
                        const ImVec2 drag_target = g.IO.MouseDown[0] ? (local_mouse - st->StartPos) : ImVec2(0.0f, 0.0f);
                        const ImGuiSpring follow_sp(640.0f, 0.86f);
                        FxStepSpring1D(st->PosVal.x, st->PosVel.x, drag_target.x, follow_sp, dt, 1e-2f, 1e-1f);
                        FxStepSpring1D(st->PosVal.y, st->PosVel.y, drag_target.y, follow_sp, dt, 1e-2f, 1e-1f);
                        FxStepSpring1D(st->PressVal, st->PressVel, 1.0f, style.LiquidSpring, dt);
                        st->Settled = false;
                    }
                    else
                    {
                        const bool s1 = FxStepSpring1D(st->PressVal, st->PressVel, 0.0f, style.LiquidSpring, dt);
                        const bool s2 = FxStepSpring1D(st->PosVal.x, st->PosVel.x, 0.0f, style.LiquidSpring, dt, 1e-2f, 1e-1f);
                        const bool s3 = FxStepSpring1D(st->PosVal.y, st->PosVel.y, 0.0f, style.LiquidSpring, dt, 1e-2f, 1e-1f);
                        st->Settled = (sh && s1 && s2 && s3);
                    }
                    st->WasPressed = is_held;
                }

                const float width = item.Rect.GetWidth();
                const float height = item.Rect.GetHeight();
                const float hover = FxClamp01(st->HoverVal);
                const float press = ImClamp(st->PressVal, -0.25f, 1.35f);
                const float press01 = FxClamp01(press);
                const ImVec2 drag = st->PosVal;
                if (width > 1.0f && height > 1.0f && (hover > 1e-3f || fabsf(press) > 1e-4f || fabsf(drag.x) > 1e-3f || fabsf(drag.y) > 1e-3f))
                {
                    const bool is_light_theme = FxColorLuma(GetColorU32(ImGuiCol_WindowBg)) > 0.62f;
                    const float min_dim = ImMin(width, height);
                    const float max_dim = ImMax(width, height);

                    // 1. Razor-thin pointer-tracking Fresnel rim (skipped when GPU Liquid Glass or unified Liquid Adhesion already draws pixel-exact rim,
                    //    and NEVER paints chalky haze over button labels!)
                    if (style.GlassEnabled && !item.UsedGpuGlass && item.AdhesionShapeIdx < 0 && (hover > 0.02f || press01 > 0.02f))
                    {
                        const float rim_a = (0.20f * hover + 0.40f * press01) * style.Alpha;
                        const float sheen_a = (0.025f * hover + 0.050f * press01) * style.Alpha;
                        const ImVec2 cursor_world = center + st->HoverPos;
                        FxDrawGlassHighlightAndSheen(dl, item.Rect.Min, item.Rect.Max, style.FrameRounding, rim_a, sheen_a, style.GlassHighlightAngle, is_light_theme, ImDrawFlags_RoundAll, &cursor_world);
                    }

                    // 2. Exact Twin LiquidDrag.kt transform:
                    //    Per-axis pixel-normalized swell (so wide InputText/Buttons never saturate LiquidMaxOverflow and kill drag!)
                    //    + damped tanh shift + aspect-normalized directional stretch (ZERO weird pinching or skew!)
                    const float ref_w = ImMax(width, 26.0f);
                    const float ref_h = ImMax(height, 26.0f);
                    const float hover_sx = ImMin(0.022f, 1.4f / ref_w) * hover;
                    const float hover_sy = ImMin(0.022f, 1.2f / ref_h) * hover;
                    const float press_sx = ImMin(0.058f, (style.LiquidSwell * 1.15f) / ref_w) * press;
                    const float press_sy = ImMin(0.058f, style.LiquidSwell / ref_h) * press;
                    const float base_sx = 1.0f + hover_sx + press_sx;
                    const float base_sy = 1.0f + hover_sy + press_sy;

                    const float max_shift = ImMin(min_dim * 0.24f, 6.0f);
                    float tx = max_shift * tanhf((style.LiquidDragFactor * 1.6f * drag.x) / ImMax(max_shift, 1.0f));
                    float ty = max_shift * tanhf((style.LiquidDragFactor * 1.6f * drag.y) / ImMax(max_shift, 1.0f));

                    float sx = base_sx, sy = base_sy;
                    const float dlen = sqrtf(drag.x * drag.x + drag.y * drag.y);
                    if (dlen > 0.25f)
                    {
                        const float angle = atan2f(drag.y, drag.x);
                        const float max_drag_sx = ImMin(0.068f, (style.LiquidStretch * 1.35f) / ref_w);
                        const float max_drag_sy = ImMin(0.068f, style.LiquidStretch / ref_h);
                        const float norm_x = tanhf(fabsf(drag.x) / ImMax(max_dim * 0.85f, 48.0f));
                        const float norm_y = tanhf(fabsf(drag.y) / ImMax(max_dim * 0.85f, 48.0f));
                        sx = base_sx + max_drag_sx * fabsf(cosf(angle)) * norm_x * ImMin(width / height, 1.0f);
                        sy = base_sy + max_drag_sy * fabsf(sinf(angle)) * norm_y * ImMin(height / width, 1.0f);
                    }

                    if (style.LiquidMaxOverflow > 0.0f)
                    {
                        FxBoundAxis(width, tx, sx, style.LiquidMaxOverflow);
                        FxBoundAxis(height, ty, sy, style.LiquidMaxOverflow);
                    }

                    const ImDrawTransform lxform = ImDrawTransform::Translate(ImVec2(tx, ty)) * ImDrawTransform::Scale(ImVec2(sx, sy), center);
                    if (dl->VtxBuffer.Size > item.VtxStart)
                        dl->TransformVertices(item.VtxStart, dl->VtxBuffer.Size, lxform);
                    FxTransformLiquidGlassCallbacksRange(dl, item.CmdStart, lxform, 1.0f);
                    // Feed live LiquidDrag transform directly into the active BeginLiquidAdhesion() metaball shape
                    // so dragging/pressing ANY captured Button/InputText dynamically merges, stretches & detaches the bridge!
                    if (item.AdhesionShapeIdx >= 0 && g.Fx.AdhesionStack.Size > 0)
                    {
                        ImGuiFxAdhesionGroup& agrp = g.Fx.AdhesionStack.back();
                        if (agrp.Window == window && item.AdhesionShapeIdx < agrp.ShapeCount)
                        {
                            ImGuiFxAdhesionShape& ash = agrp.Shapes[item.AdhesionShapeIdx];
                            const ImVec2 nm = lxform.Apply(ash.Rect.Min);
                            const ImVec2 nx = lxform.Apply(ash.Rect.Max);
                            const float sc_r = 0.5f * (sx + sy);
                            ash.Rect = ImRect(nm, nx);
                            ash.Rounding = ImMin(ash.Rounding * sc_r, ImMin(nx.x - nm.x, nx.y - nm.y) * 0.5f);
                        }
                    }
                }
            }
        }

        if (item.HasCustomFx)
        {
            ImDrawFx fx = item.CustomFx;
            if (fx.Warp.IsActive() && FxWarpNeedsCenter(fx.Warp.Type) && fx.Warp.Center.x == 0.0f && fx.Warp.Center.y == 0.0f)
                fx.Warp.Center = item.Rect.GetCenter();
            const int idx_start = (item.Channel == dl->_Splitter._Current) ? item.IdxStart : -1;
            dl->ApplyFx(fx, item.VtxStart, idx_start);
            FxApplyFxToLiquidGlassCallbacks(dl, item.CmdStart, fx);
        }
    }

    if (item.MouseRemapped)
        FxRestoreIoMouse(item.SavedMousePos, item.SavedMousePosPrev, item.SavedMouseClickedPos);

    if (item.PushedNoClip)
        dl->PopClipRect();
}

static inline int FxGetInteractiveColorGroup(ImGuiCol idx)
{
    switch (idx)
    {
    case ImGuiCol_Button:
    case ImGuiCol_ButtonHovered:
    case ImGuiCol_ButtonActive:
        return 1;
    case ImGuiCol_FrameBg:
    case ImGuiCol_FrameBgHovered:
    case ImGuiCol_FrameBgActive:
        return 2;
    case ImGuiCol_CheckboxSelectedBg:
        return 9;
    case ImGuiCol_Header:
    case ImGuiCol_HeaderHovered:
    case ImGuiCol_HeaderActive:
        return 3;
    case ImGuiCol_SliderGrab:
    case ImGuiCol_SliderGrabActive:
        return 4;
    case ImGuiCol_ScrollbarGrab:
    case ImGuiCol_ScrollbarGrabHovered:
    case ImGuiCol_ScrollbarGrabActive:
        return 5;
    case ImGuiCol_Tab:
    case ImGuiCol_TabHovered:
    case ImGuiCol_TabSelected:
    case ImGuiCol_TabSelectedOverline:
    case ImGuiCol_TabDimmed:
    case ImGuiCol_TabDimmedSelected:
    case ImGuiCol_TabDimmedSelectedOverline:
        return 6;
    case ImGuiCol_Separator:
    case ImGuiCol_SeparatorHovered:
    case ImGuiCol_SeparatorActive:
        return 7;
    case ImGuiCol_ResizeGrip:
    case ImGuiCol_ResizeGripHovered:
    case ImGuiCol_ResizeGripActive:
        return 8;
    default:
        return 0;
    }
}

bool ImGui::FxGetTransitionedColor(ImGuiCol idx, ImVec4* out_col)
{
    ImGuiContext& g = *GImGui;
    const float tx_time = g.Style.ColorTransitionTime;
    if (tx_time <= 0.0f || g.CurrentWindow == NULL)
        return false;

    const ImGuiFxItemTracker& tr = g.CurrentWindow->DC.FxItemTracker;
    if (!tr.Active || tr.ID == 0 || (tr.ItemFlags & ImGuiItemFlags_NoColorTransition) != 0)
        return false;

    const int group = FxGetInteractiveColorGroup(idx);
    if (group == 0)
        return false;

    const ImGuiID key = tr.ID ^ ((ImGuiID)group * 0x9E3779B9u);
    const ImVec4 target = g.Style.Colors[idx];

    bool created = false;
    ImGuiFxColorState* st = FxGetOrCreateState(g.Fx.ColorStates, g.Fx.ColorMap, key, &created);
    st->LastFrameTouched = g.FrameCount;
    if (created)
    {
        st->Key = key;
        st->Value = target;
        st->Velocity = ImVec4(0, 0, 0, 0);
        st->Settled = true;
        st->LastFrameUpdated = g.FrameCount;
        *out_col = target;
        return true;
    }

    if (st->LastFrameUpdated != g.FrameCount)
    {
        st->LastFrameUpdated = g.FrameCount;
        const ImGuiSpring sp = ImGuiSpring::Smooth(tx_time);
        const float dt = g.IO.DeltaTime;
        bool settled = true;
        settled &= FxStepSpring1D(st->Value.x, st->Velocity.x, target.x, sp, dt, 1e-3f, 5e-3f);
        settled &= FxStepSpring1D(st->Value.y, st->Velocity.y, target.y, sp, dt, 1e-3f, 5e-3f);
        settled &= FxStepSpring1D(st->Value.z, st->Velocity.z, target.z, sp, dt, 1e-3f, 5e-3f);
        settled &= FxStepSpring1D(st->Value.w, st->Velocity.w, target.w, sp, dt, 1e-3f, 5e-3f);
        st->Settled = settled;
    }

    out_col->x = FxClamp01(st->Value.x);
    out_col->y = FxClamp01(st->Value.y);
    out_col->z = FxClamp01(st->Value.z);
    out_col->w = FxClamp01(st->Value.w);
    return true;
}

//-----------------------------------------------------------------------------
// [SECTION] Anchor-Origin Popup Open/Close ("From Where It Came, Back To Where It Came")
//           & Smooth Window Drag Physics
//-----------------------------------------------------------------------------

void ImGui::FxOnPopupOpen(ImGuiPopupData* popup_ref, ImGuiPopupFlags popup_flags)
{
    IM_UNUSED(popup_flags);
    ImGuiContext& g = *GImGui;
    if (popup_ref == NULL)
        return;

    if (g.Fx.HasNextPopupAnchor)
    {
        popup_ref->OpenAnchorRect = g.Fx.NextPopupAnchorRect;
        popup_ref->HasOpenAnchorRect = true;
        g.Fx.HasNextPopupAnchor = false;
        return;
    }

    // Automatically bind trigger button / combo / menu item rect when opened from an item
    const ImRect& last_r = g.LastItemData.Rect;
    const bool has_valid_item = (g.LastItemData.ID != 0) && (last_r.GetWidth() > 0.0f) && (last_r.GetHeight() > 0.0f);
    const bool opened_from_item = has_valid_item && (
        last_r.Contains(popup_ref->OpenMousePos) ||
        g.ActiveId == g.LastItemData.ID ||
        g.HoveredId == g.LastItemData.ID ||
        g.NavId == g.LastItemData.ID);

    if (opened_from_item)
    {
        popup_ref->OpenAnchorRect = last_r;
        popup_ref->HasOpenAnchorRect = true;
    }
    else
    {
        // Context menu in empty space: expand from exact pointer position
        popup_ref->OpenAnchorRect = ImRect(popup_ref->OpenPopupPos, popup_ref->OpenPopupPos);
        popup_ref->HasOpenAnchorRect = true;
    }
}

void ImGui::FxSetPopupAnchor(ImGuiID popup_id, const ImRect& anchor_rect)
{
    ImGuiContext& g = *GImGui;
    for (int i = g.OpenPopupStack.Size - 1; i >= 0; i--)
    {
        if (g.OpenPopupStack[i].PopupId == popup_id)
        {
            g.OpenPopupStack[i].OpenAnchorRect = anchor_rect;
            g.OpenPopupStack[i].HasOpenAnchorRect = true;
            return;
        }
    }
}

// Compute the exact edge/corner pivot on win_rect closest to the trigger anchor ("expand from here, collapse back here").
// For Modals (centered dialogs), keeps scale origin at win_center while flying smoothly from/back to the trigger button center!
static void FxResolveAnchorOrigin(const ImRect& win_rect, const ImRect& anchor_rect, bool has_anchor, bool is_modal, ImVec2& out_origin, ImVec2& out_target_center)
{
    const ImVec2 win_center = win_rect.GetCenter();
    if (!has_anchor)
    {
        out_origin = win_center;
        out_target_center = win_center;
        return;
    }

    const ImVec2 ac = anchor_rect.GetCenter();
    if (is_modal)
    {
        out_origin = win_center;
        out_target_center = ac;
        return;
    }
    out_origin = ImVec2(
        ImClamp(ac.x, win_rect.Min.x, win_rect.Max.x),
        ImClamp(ac.y, win_rect.Min.y, win_rect.Max.y));
    out_target_center = ac;
}

static ImDrawTransform FxBuildPopupTransform(const ImRect& win_rect, const ImVec2& anchor_origin, const ImVec2& anchor_target_center, float min_scale, float progress, bool is_modal = false)
{
    if (is_modal)
    {
        // True "from trigger -> center / close center -> back to trigger" modal flight!
        const float eff_min = ImClamp(min_scale * 0.56f, 0.24f, 0.55f);
        const float scale = ImLerp(eff_min, 1.0f, progress);
        ImVec2 delta = anchor_target_center - anchor_origin;
        const float dlen = sqrtf(delta.x * delta.x + delta.y * delta.y);
        ImVec2 slide(0.0f, 0.0f);
        if (dlen > 1.0f)
        {
            const float max_slide = 420.0f;
            const float clamped = ImMin(dlen, max_slide);
            slide = ImVec2(delta.x * (clamped / dlen) * (1.0f - progress), delta.y * (clamped / dlen) * (1.0f - progress));
        }
        return ImDrawTransform::Translate(slide) * ImDrawTransform::Scale(ImVec2(scale, scale), anchor_origin);
    }

    const float scale = ImLerp(min_scale, 1.0f, progress);
    // Subtle directional slide from/toward the trigger anchor (clamped to keep motion tasteful)
    ImVec2 delta = anchor_target_center - anchor_origin;
    const float dlen = sqrtf(delta.x * delta.x + delta.y * delta.y);
    ImVec2 slide(0.0f, 0.0f);
    if (dlen > 1.0f)
    {
        const float max_slide = ImMin(14.0f, ImMin(win_rect.GetWidth(), win_rect.GetHeight()) * 0.25f);
        const float s = ImMin(dlen * 0.35f, max_slide) * (1.0f - progress);
        slide = ImVec2(delta.x * (s / dlen), delta.y * (s / dlen));
    }
    return ImDrawTransform::Translate(slide) * ImDrawTransform::Scale(ImVec2(scale, scale), anchor_origin);
}

static void FxTransformLiquidGlassCallbacks(ImDrawList* dl, const ImDrawTransform& xform, float alpha)
{
    FxTransformLiquidGlassCallbacksRange(dl, 0, xform, alpha);
}

static void FxCollectWindowTreeDrawLists(ImGuiWindow* window, ImVector<ImDrawList*>& out_base, ImVector<ImDrawList*>& out_render, bool undo_transform, const ImDrawTransform& inv_xform, float inv_alpha)
{
    auto collect_dl = [&](ImDrawList* src_dl, bool strip_dim)
    {
        if (src_dl == NULL || (src_dl->VtxBuffer.Size == 0 && src_dl->_CallbacksDataBuf.Size == 0))
            return;
        if (src_dl->_Splitter._Count > 1)
            src_dl->ChannelsMerge();
        ImDrawList* base = src_dl->CloneOutput();
        if (strip_dim && window->DC.FxDimBgVtxStart >= 0 && base->CmdBuffer.Size > 0 && base->CmdBuffer[0].ElemCount == 6 && base->CmdBuffer[0].UserCallback == NULL)
        {
            base->CmdBuffer.erase(base->CmdBuffer.Data);
            if (window->DC.FxDimBgVtxStart < base->VtxBuffer.Size)
                base->VtxBuffer.resize(window->DC.FxDimBgVtxStart);
        }
        if (undo_transform)
        {
            if (!inv_xform.IsIdentity())
            {
                base->TransformVertices(0, base->VtxBuffer.Size, inv_xform);
                if (inv_xform.IsAxisAligned())
                {
                    for (int i = 0; i < base->CmdBuffer.Size; i++)
                    {
                        ImVec4& cr = base->CmdBuffer[i].ClipRect;
                        const ImVec2 p0 = inv_xform.Apply(ImVec2(cr.x, cr.y));
                        const ImVec2 p1 = inv_xform.Apply(ImVec2(cr.z, cr.w));
                        cr.x = ImMin(p0.x, p1.x); cr.y = ImMin(p0.y, p1.y);
                        cr.z = ImMax(p0.x, p1.x); cr.w = ImMax(p0.y, p1.y);
                    }
                }
            }
            if (inv_alpha > 1.001f && inv_alpha < 50.0f)
            {
                for (int i = 0; i < base->VtxBuffer.Size; i++)
                {
                    ImU32 a = (base->VtxBuffer[i].col >> IM_COL32_A_SHIFT) & 0xFF;
                    a = (ImU32)ImMin((int)(a * inv_alpha + 0.5f), 255);
                    base->VtxBuffer[i].col = (base->VtxBuffer[i].col & ~IM_COL32_A_MASK) | (a << IM_COL32_A_SHIFT);
                }
            }
            FxTransformLiquidGlassCallbacks(base, inv_xform, (inv_alpha > 1.001f && inv_alpha < 50.0f) ? inv_alpha : 1.0f);
        }
        ImDrawList* render_copy = base->CloneOutput();
        out_base.push_back(base);
        out_render.push_back(render_copy);
    };
    collect_dl(window->DrawList, true);

    for (int i = 0; i < window->DC.ChildWindows.Size; i++)
    {
        ImGuiWindow* child = window->DC.ChildWindows[i];
        if (child->Active && !child->Hidden)
            FxCollectWindowTreeDrawLists(child, out_base, out_render, undo_transform, inv_xform, inv_alpha);
    }
    collect_dl(window->FxOverlayDrawList, false);
}

void ImGui::FxOnPopupClose(ImGuiPopupData* popup_ref)
{
    ImGuiContext& g = *GImGui;
    const ImGuiStyle& style = g.Style;
    if (popup_ref == NULL || !style.PopupExitAnimation || style.PopupAppearScale == 1.0f)
        return;

    ImGuiWindow* win = popup_ref->Window;
    if (win == NULL || win->IsFallbackWindow)
        return;

    // Interruption-safe submenu close: if this popup was reopened 1 frame ago (still Hidden while sizing)
    // and immediately closed/switched away again, smoothly flip its live snapshot back to collapsing!
    if (win->Hidden || !win->WasActive)
    {
        for (int i = g.Fx.ClosingWindows.Size - 1; i >= 0; i--)
        {
            ImGuiFxClosingWindow* existing_cw = g.Fx.ClosingWindows[i];
            if (existing_cw->WindowID == win->ID || (popup_ref->PopupId != 0 && existing_cw->PopupID == popup_ref->PopupId))
            {
                existing_cw->Reopening = false;
                return;
            }
        }
        return;
    }
    if (win->Size.x <= 1.0f || win->Size.y <= 1.0f)
        return;

    ImGuiFxWindowState* st = FxFindState(g.Fx.WindowStates, g.Fx.WindowMap, win->ID);
    const float cur_progress = st ? st->ProgressVal : 1.0f;
    if (cur_progress <= 0.04f)
        return;

    // Remove any previous closing snapshot for the same window/popup ID
    for (int i = g.Fx.ClosingWindows.Size - 1; i >= 0; i--)
    {
        if (g.Fx.ClosingWindows[i]->WindowID == win->ID || g.Fx.ClosingWindows[i]->PopupID == popup_ref->PopupId)
        {
            IM_DELETE(g.Fx.ClosingWindows[i]);
            g.Fx.ClosingWindows.erase(g.Fx.ClosingWindows.Data + i);
        }
    }

    ImGuiFxClosingWindow* cw = IM_NEW(ImGuiFxClosingWindow)();
    cw->WindowID = win->ID;
    cw->PopupID = popup_ref->PopupId;
    cw->Layer = (win->Flags & ImGuiWindowFlags_Tooltip) ? 3 : 2;
    cw->IsModal = (win->Flags & ImGuiWindowFlags_Modal) != 0;
    cw->Reopening = false;
    cw->WindowRect = win->Rect();
    cw->ProgressVal = cur_progress;
    cw->ProgressVel = st ? st->ProgressVel : 0.0f;

    if (st != NULL && st->AnchorResolved)
    {
        cw->AnchorOrigin = st->AnchorOrigin;
        cw->AnchorTargetCenter = st->AnchorTargetCenter;
    }
    else
    {
        FxResolveAnchorOrigin(cw->WindowRect, popup_ref->OpenAnchorRect, popup_ref->HasOpenAnchorRect, cw->IsModal, cw->AnchorOrigin, cw->AnchorTargetCenter);
    }

    // Undo last frame's render transform ONLY if win->DrawList was already transformed in its last active frame
    const bool already_transformed = (st != NULL && st->LastAppliedFrame == win->LastFrameActive);
    const ImDrawTransform inv_xform = already_transformed ? st->LastAppliedTransform.Inverse() : ImDrawTransform();
    const float inv_alpha = (already_transformed && st->LastAppliedAlpha > 0.08f) ? (1.0f / st->LastAppliedAlpha) : 1.0f;

    FxCollectWindowTreeDrawLists(win, cw->BaseLists, cw->RenderLists, already_transformed, inv_xform, inv_alpha);
    if (cw->BaseLists.Size == 0)
    {
        IM_DELETE(cw);
        return;
    }
    g.Fx.ClosingWindows.push_back(cw);
}

static ImDrawTransform FxBuildDrawerSlideTransform(const ImRect& rect, ImGuiDrawerSide side, float open_progress, float drag_offset)
{
    const float closed_frac = ImMax(1.0f - open_progress, 0.0f);
    ImVec2 shift(0.0f, 0.0f);
    if (side == ImGuiDrawerSide_Bottom)      shift.y = closed_frac * rect.GetHeight() + drag_offset;
    else if (side == ImGuiDrawerSide_Top)    shift.y = -(closed_frac * rect.GetHeight() + drag_offset);
    else if (side == ImGuiDrawerSide_Left)   shift.x = -(closed_frac * rect.GetWidth() + drag_offset);
    else                                     shift.x = closed_frac * rect.GetWidth() + drag_offset;
    return ImDrawTransform::Translate(shift);
}

static void FxCaptureClosingDrawer(ImGuiWindow* win, ImGuiDrawerSide side)
{
    ImGuiContext& g = *GImGui;
    if (win == NULL || win->DrawList == NULL || win->DrawList->VtxBuffer.Size == 0)
        return;

    ImGuiFxWindowState* st = FxFindState(g.Fx.WindowStates, g.Fx.WindowMap, win->ID);
    const float cur_p = (st != NULL) ? FxClamp01(st->DrawerOpenVal) : 1.0f;
    if (cur_p <= 0.02f)
        return;

    for (int i = g.Fx.ClosingWindows.Size - 1; i >= 0; i--)
    {
        if (g.Fx.ClosingWindows[i]->WindowID == win->ID)
        {
            IM_DELETE(g.Fx.ClosingWindows[i]);
            g.Fx.ClosingWindows.erase(g.Fx.ClosingWindows.Data + i);
        }
    }

    ImGuiFxClosingWindow* cw = IM_NEW(ImGuiFxClosingWindow)();
    cw->WindowID = win->ID;
    cw->PopupID = 0;
    cw->Layer = (win->FloatingHostWindow != NULL) ? 0 : 1;
    cw->IsModal = false;
    cw->IsDrawer = true;
    cw->DrawerSide = side;
    cw->WindowRect = win->Rect();
    cw->ClipBounds = (st != NULL) ? st->DrawerClipRect : ImRect(0.0f, 0.0f, 0.0f, 0.0f);
    cw->ProgressVal = cur_p;
    cw->ProgressVel = (st != NULL) ? st->DrawerOpenVel : 0.0f;

    const bool already_transformed = (st != NULL && st->LastAppliedFrame == win->LastFrameActive && !st->LastAppliedTransform.IsIdentity());
    const ImDrawTransform inv_xform = already_transformed ? st->LastAppliedTransform.Inverse() : ImDrawTransform();
    const float inv_alpha = (already_transformed && st->LastAppliedAlpha > 0.08f) ? (1.0f / st->LastAppliedAlpha) : 1.0f;

    FxCollectWindowTreeDrawLists(win, cw->BaseLists, cw->RenderLists, already_transformed, inv_xform, inv_alpha);
    if (cw->BaseLists.Size == 0)
    {
        IM_DELETE(cw);
        return;
    }
    g.Fx.ClosingWindows.push_back(cw);
}

void ImGui::FxRenderClosingWindows(ImGuiViewportP* viewport)
{
    ImGuiContext& g = *GImGui;
    if (g.Fx.ClosingWindows.Size == 0)
        return;

    const ImGuiStyle& style = g.Style;
    const ImVec4 fs_clip = g.DrawListSharedData.ClipRectFullscreen;

    for (int i = g.Fx.ClosingWindows.Size - 1; i >= 0; i--)
    {
        ImGuiFxClosingWindow* cw = g.Fx.ClosingWindows[i];

        // Interruption-safe atomic handoff for reopened popups / submenus (ZERO blank-frame flicker!):
        // While the reopened popup runs its 1-frame hidden auto-size pass, keep rendering this snapshot
        // reversing smoothly back toward 1.0; on the exact first visible frame, transfer spring state & delete!
        ImGuiWindow* live = FindWindowByID(cw->WindowID);
        const bool popup_still_open = (cw->PopupID != 0) && IsPopupOpen(cw->PopupID, ImGuiPopupFlags_AnyPopupLevel);
        if (cw->Reopening)
        {
            if (live != NULL && live->Active && !live->Hidden && popup_still_open)
            {
                if (ImGuiFxWindowState* st = FxFindState(g.Fx.WindowStates, g.Fx.WindowMap, live->ID))
                {
                    st->ProgressVal = cw->ProgressVal;
                    st->ProgressVel = cw->ProgressVel;
                    st->AppearSettled = false;
                }
                IM_DELETE(cw);
                g.Fx.ClosingWindows.erase(g.Fx.ClosingWindows.Data + i);
                continue;
            }
            if (live == NULL || !live->Active || !popup_still_open)
                cw->Reopening = false;
        }
        else if (live != NULL && live->Active && !live->Hidden)
        {
            if (popup_still_open)
            {
                // Live popup with the same ID is genuinely open & visible again: drop stale closing copy!
                IM_DELETE(cw);
                g.Fx.ClosingWindows.erase(g.Fx.ClosingWindows.Data + i);
            }
            // Else: CloseCurrentPopup() was called inside BeginPopup() on this very frame, so live->DrawList
            // is already rendering this frame; keep cw alive and start its exit motion cleanly next frame!
            continue;
        }

        const float target_p = cw->Reopening ? 1.0f : 0.0f;
        const ImGuiSpring& sp = cw->Reopening ? style.PopupEnterSpring : style.PopupExitSpring;
        const bool settled = FxStepSpring1D(cw->ProgressVal, cw->ProgressVel, target_p, sp, g.IO.DeltaTime, 0.01f, 0.05f);
        const float p = FxClamp01(cw->ProgressVal);
        if (!cw->Reopening && (settled || p <= 0.015f))
        {
            IM_DELETE(cw);
            g.Fx.ClosingWindows.erase(g.Fx.ClosingWindows.Data + i);
            continue;
        }

        // Validate that referenced textures are still alive before submitting snapshot draw commands
        bool textures_valid = true;
        for (int li = 0; li < cw->BaseLists.Size && textures_valid; li++)
        {
            const ImDrawList* base = cw->BaseLists[li];
            for (int ci = 0; ci < base->CmdBuffer.Size; ci++)
            {
                const ImTextureRef& tr = base->CmdBuffer[ci].TexRef;
                if (tr._TexData != NULL && (tr._TexData->Status == ImTextureStatus_Destroyed || tr._TexData->Status == ImTextureStatus_WantDestroy))
                {
                    textures_valid = false;
                    break;
                }
            }
        }
        if (!textures_valid)
        {
            IM_DELETE(cw);
            g.Fx.ClosingWindows.erase(g.Fx.ClosingWindows.Data + i);
            continue;
        }

        const ImDrawTransform xform = cw->IsDrawer
            ? FxBuildDrawerSlideTransform(cw->WindowRect, cw->DrawerSide, p, 0.0f)
            : FxBuildPopupTransform(cw->WindowRect, cw->AnchorOrigin, cw->AnchorTargetCenter, style.PopupAppearScale, p, cw->IsModal);
        const float alpha = cw->IsDrawer ? FxClamp01(p * 1.45f) : FxClamp01(p * (cw->Reopening ? 1.40f : 1.15f));

        for (int li = 0; li < cw->BaseLists.Size; li++)
        {
            const ImDrawList* base = cw->BaseLists[li];
            ImDrawList* dst = cw->RenderLists[li];
            dst->VtxBuffer = base->VtxBuffer;
            dst->IdxBuffer = base->IdxBuffer;
            dst->CmdBuffer = base->CmdBuffer;
            dst->_CallbacksDataBuf = base->_CallbacksDataBuf;
            dst->Flags = base->Flags;
            dst->_VtxWritePtr = dst->VtxBuffer.Data + dst->VtxBuffer.Size;
            dst->_IdxWritePtr = dst->IdxBuffer.Data + dst->IdxBuffer.Size;
            dst->_VtxCurrentIdx = (unsigned int)(dst->VtxBuffer.Size - (dst->CmdBuffer.Size > 0 ? (int)dst->CmdBuffer.back().VtxOffset : 0));
            dst->TransformVertices(0, dst->VtxBuffer.Size, xform);
            dst->ShadeVerticesAlpha(0, dst->VtxBuffer.Size, alpha);
            FxTransformLiquidGlassCallbacks(dst, xform, alpha);
            const bool clamp_drawer = cw->IsDrawer && (cw->ClipBounds.Max.x > cw->ClipBounds.Min.x) && (cw->ClipBounds.Max.y > cw->ClipBounds.Min.y);
            for (int ci = 0; ci < dst->CmdBuffer.Size; ci++)
            {
                ImVec4& cr = dst->CmdBuffer[ci].ClipRect;
                const bool is_fs = (cr.x <= fs_clip.x + 1.0f && cr.y <= fs_clip.y + 1.0f && cr.z >= fs_clip.z - 1.0f && cr.w >= fs_clip.w - 1.0f);
                if (!is_fs)
                {
                    const ImVec2 p0 = xform.Apply(ImVec2(cr.x, cr.y));
                    const ImVec2 p1 = xform.Apply(ImVec2(cr.z, cr.w));
                    cr.x = ImMin(p0.x, p1.x); cr.y = ImMin(p0.y, p1.y);
                    cr.z = ImMax(p0.x, p1.x); cr.w = ImMax(p0.y, p1.y);
                }
                if (clamp_drawer)
                {
                    cr.x = ImMax(cr.x, cw->ClipBounds.Min.x);
                    cr.y = ImMax(cr.y, cw->ClipBounds.Min.y);
                    cr.z = ImMin(cr.z, cw->ClipBounds.Max.x);
                    cr.w = ImMin(cr.w, cw->ClipBounds.Max.y);
                    if (cr.z < cr.x) cr.z = cr.x;
                    if (cr.w < cr.y) cr.w = cr.y;
                }
            }
            AddDrawListToDrawDataEx(&viewport->DrawDataP, viewport->DrawDataBuilder.Layers[cw->Layer], dst);
        }
    }
}

void ImGui::FxOnWindowBegin(ImGuiWindow* window)
{
    ImGuiContext& g = *GImGui;
    if (window == NULL || window->IsFallbackWindow)
        return;

    // Consume SetNextWindowAnim() if set for this window
    if (g.Fx.HasNextWindowAnim)
    {
        ImGuiFxWindowState* st = FxGetOrCreateState(g.Fx.WindowStates, g.Fx.WindowMap, window->ID, NULL);
        st->WindowID = window->ID;
        st->HasCustomAnim = (g.Fx.NextWindowAnim.Type != ImGuiWindowAnimType_None);
        st->CustomAnimSpec = g.Fx.NextWindowAnim;
        st->LastFrameTouched = g.FrameCount;
        g.Fx.HasNextWindowAnim = false;
    }

    // Consume SetNextWindowGlass() if set for this window
    if (g.Fx.HasNextWindowGlass)
    {
        ImGuiFxWindowState* st = FxGetOrCreateState(g.Fx.WindowStates, g.Fx.WindowMap, window->ID, NULL);
        st->WindowID = window->ID;
        st->ForceGlassSurface = g.Fx.NextWindowGlass;
        st->ForceGlassFrame = g.FrameCount;
        st->LastFrameTouched = g.FrameCount;
        g.Fx.HasNextWindowGlass = false;
    }

    if ((window->Flags & ImGuiWindowFlags_ChildWindow) != 0)
        return;

    const bool is_popup = (window->Flags & (ImGuiWindowFlags_Popup | ImGuiWindowFlags_Tooltip)) != 0;
    const bool is_modal = (window->Flags & ImGuiWindowFlags_Modal) != 0;
    const bool need_appear = is_popup ? (g.Style.PopupAppearScale != 1.0f) : (g.Style.WindowAppearScale != 1.0f);

    if (window->Appearing && need_appear)
    {
        ImGuiFxWindowState* st = FxGetOrCreateState(g.Fx.WindowStates, g.Fx.WindowMap, window->ID, NULL);
        st->WindowID = window->ID;
        st->PopupID = window->PopupId;
        st->IsPopupWindow = is_popup;
        st->IsModalWindow = is_modal;
        st->ProgressVal = 0.0f;
        st->ProgressVel = 0.0f;
        st->AppearSettled = false;
        st->AnchorResolved = false;
        st->HasAnchorRect = false;
        st->HasVisualPos = false;
        st->WasDragging = false;
        st->DragSpringActive = false;
        st->ResizeSpringActive = false;
        st->Settled = false;
        st->LastFrameTouched = g.FrameCount;
        st->LastFrameUpdated = g.FrameCount - 1;

        // Seamless reopen interruption: DO NOT delete the live ClosingWindow yet because Begin() will hide
        // this popup for 1 frame while re-measuring size! Mark cw->Reopening = true so FxRenderClosingWindows()
        // smoothly bridges that hidden frame and hands off (ProgressVal, ProgressVel) atomically when visible!
        for (int i = g.Fx.ClosingWindows.Size - 1; i >= 0; i--)
        {
            ImGuiFxClosingWindow* cw = g.Fx.ClosingWindows[i];
            if (cw->WindowID == window->ID || (window->PopupId != 0 && cw->PopupID == window->PopupId))
            {
                st->ProgressVal = cw->ProgressVal;
                st->ProgressVel = cw->ProgressVel;
                cw->Reopening = true;
            }
        }

        // Pull trigger anchor rect from OpenPopupStack
        if (is_popup && (window->Flags & ImGuiWindowFlags_Popup) != 0)
        {
            for (int i = g.OpenPopupStack.Size - 1; i >= 0; i--)
            {
                if (g.OpenPopupStack[i].PopupId == window->PopupId)
                {
                    st->AnchorRect = g.OpenPopupStack[i].OpenAnchorRect;
                    st->HasAnchorRect = g.OpenPopupStack[i].HasOpenAnchorRect;
                    break;
                }
            }
        }
        else if (window->Flags & ImGuiWindowFlags_Tooltip)
        {
            if (g.LastItemData.ID != 0 && g.LastItemData.Rect.GetWidth() > 0.0f)
            {
                st->AnchorRect = g.LastItemData.Rect;
                st->HasAnchorRect = true;
            }
            else if (IsMousePosValid(&g.IO.MousePos))
            {
                st->AnchorRect = ImRect(g.IO.MousePos, g.IO.MousePos);
                st->HasAnchorRect = true;
            }
        }
    }
}

bool ImGui::FxIsWindowInputDisabled(ImGuiWindow* window)
{
    ImGuiContext& g = *GImGui;
    while (window != NULL)
    {
        ImGuiWindow* root = window->RootWindow ? window->RootWindow : window;
        ImGuiFxWindowState* st = FxFindState(g.Fx.WindowStates, g.Fx.WindowMap, root->ID);
        // The logical window bounds stay full-sized while Genie warps the rendered tree.
        // Children and host-attached overlays share the host's input lifetime.
        if (st != NULL && st->HasCustomAnim && st->CustomAnimSpec.Type == ImGuiWindowAnimType_Genie
            && (st->GenieMinimized || st->WindowAnimVal > 0.002f))
            return true;
        window = root->FloatingHostWindow;
    }
    return false;
}

bool ImGui::FxIsWindowAnimating(ImGuiWindow* window)
{
    if (window == NULL)
        return false;
    ImGuiContext& g = *GImGui;
    ImGuiWindow* root = window->RootWindow ? window->RootWindow : window;
    ImGuiFxWindowState* st = FxFindState(g.Fx.WindowStates, g.Fx.WindowMap, root->ID);
    if (st == NULL)
        return false;
    if (!st->AppearSettled) return true;
    if (st->ResizeSpringActive) return true;
    if (st->DragSpringActive) return true;
    if (st->PopupDragActive || st->PopupPressVal > 1e-3f || fabsf(st->PopupDragVal.x) > 0.05f || fabsf(st->PopupDragVal.y) > 0.05f) return true;
    if (st->ScrollTargetActive[0] || st->ScrollTargetActive[1]) return true;
    if (fabsf(st->OverscrollVal.x) > 0.05f || fabsf(st->OverscrollVal.y) > 0.05f) return true;
    if (fabsf(st->ScrollbarRailStretchVal[0]) > 0.05f || fabsf(st->ScrollbarRailStretchVal[1]) > 0.05f) return true;
    return false;
}

static void FxApplyTransformToWindowTree(ImGuiWindow* window, const ImDrawTransform& xform, float alpha, const ImVec4& fs_clip, const ImRect* clamp_clip = NULL)
{
    auto transform_dl = [&](ImDrawList* dl, bool respect_dim_bg)
    {
        if (dl == NULL || (dl->VtxBuffer.Size == 0 && dl->_CallbacksDataBuf.Size == 0))
            return;
        if (dl->_Splitter._Count > 1)
            dl->ChannelsMerge();
        const int vtx_end = (respect_dim_bg && window->DC.FxDimBgVtxStart >= 0 && window->DC.FxDimBgVtxStart <= dl->VtxBuffer.Size)
            ? window->DC.FxDimBgVtxStart : dl->VtxBuffer.Size;
        if (!xform.IsIdentity() && vtx_end > 0)
            dl->TransformVertices(0, vtx_end, xform);
        if (alpha < 0.9999f && vtx_end > 0)
            dl->ShadeVerticesAlpha(0, vtx_end, alpha);
        FxTransformLiquidGlassCallbacks(dl, xform, alpha);

        if (!xform.IsIdentity() || clamp_clip != NULL)
        {
            for (int i = 0; i < dl->CmdBuffer.Size; i++)
            {
                ImVec4& cr = dl->CmdBuffer[i].ClipRect;
                const bool is_fs = (cr.x <= fs_clip.x + 1.0f && cr.y <= fs_clip.y + 1.0f && cr.z >= fs_clip.z - 1.0f && cr.w >= fs_clip.w - 1.0f);
                if (!is_fs && !xform.IsIdentity())
                {
                    const ImVec2 c0 = xform.Apply(ImVec2(cr.x, cr.y));
                    const ImVec2 c1 = xform.Apply(ImVec2(cr.z, cr.y));
                    const ImVec2 c2 = xform.Apply(ImVec2(cr.z, cr.w));
                    const ImVec2 c3 = xform.Apply(ImVec2(cr.x, cr.w));
                    cr.x = ImMin(ImMin(c0.x, c1.x), ImMin(c2.x, c3.x));
                    cr.y = ImMin(ImMin(c0.y, c1.y), ImMin(c2.y, c3.y));
                    cr.z = ImMax(ImMax(c0.x, c1.x), ImMax(c2.x, c3.x));
                    cr.w = ImMax(ImMax(c0.y, c1.y), ImMax(c2.y, c3.y));
                }
                if (clamp_clip != NULL)
                {
                    cr.x = ImMax(cr.x, clamp_clip->Min.x);
                    cr.y = ImMax(cr.y, clamp_clip->Min.y);
                    cr.z = ImMin(cr.z, clamp_clip->Max.x);
                    cr.w = ImMin(cr.w, clamp_clip->Max.y);
                    if (cr.z < cr.x) cr.z = cr.x;
                    if (cr.w < cr.y) cr.w = cr.y;
                }
            }
        }
    };
    transform_dl(window->DrawList, true);
    transform_dl(window->FxOverlayDrawList, false);

    for (int i = 0; i < window->DC.ChildWindows.Size; i++)
    {
        ImGuiWindow* child = window->DC.ChildWindows[i];
        if (child->Active && !child->Hidden)
            FxApplyTransformToWindowTree(child, xform, alpha, fs_clip, clamp_clip);
    }
}

// Helper applying custom window animation (macOS Quartz Genie fixed-wall funnel, Slide, Scale, Fade, Custom)
// onto a window tree (including DrawList, FxOverlayDrawList, ChildWindows — and host-attached FloatingOverlays!).
static void FxApplyCustomWindowAnimToWindowTree(ImGuiWindow* target_w, ImGuiWindow* anim_root, const ImGuiFxWindowState* anim_st, const ImVec4& fs)
{
    if (target_w == NULL || anim_root == NULL || anim_st == NULL)
        return;
    const float t = FxClamp01(anim_st->WindowAnimVal);
    if (t <= 0.001f)
        return;
    const ImGuiWindowAnimSpec& spec = anim_st->CustomAnimSpec;
    const ImRect wr = anim_root->Rect();

    auto eval_custom_pt = [&](const ImVec2& p) -> ImVec2
    {
        if (spec.Type == ImGuiWindowAnimType_Genie)
        {
            const float wx0 = wr.Min.x, wy0 = wr.Min.y, wx1 = wr.Max.x, wy1 = wr.Max.y;
            const float ww = ImMax(wx1 - wx0, 1.0f), wh = ImMax(wy1 - wy0, 1.0f);
            float tx0 = spec.TargetMin.x, ty0 = spec.TargetMin.y, tx1 = spec.TargetMax.x, ty1 = spec.TargetMax.y;
            if (tx1 <= tx0 + 1.0f || ty1 <= ty0 + 1.0f)
            {
                tx0 = wr.GetCenter().x - 28.0f; tx1 = wr.GetCenter().x + 28.0f;
                ty0 = fs.w - 40.0f; ty1 = fs.w - 6.0f;
            }
            const float wcx = (wx0 + wx1) * 0.5f, wcy = (wy0 + wy1) * 0.5f;
            const float tcx = (tx0 + tx1) * 0.5f, tcy = (ty0 + ty1) * 0.5f;
            const bool horiz = fabsf(tcx - wcx) > fabsf(tcy - wcy) * 1.15f;
            auto smstep = [](float x) { x = FxClamp01(x); return x * x * (3.0f - 2.0f * x); };

            if (!horiz)
            {
                const bool to_bottom = (tcy >= wcy);
                const float u = (p.x - wx0) / ww;
                const float v = to_bottom ? (p.y - wy0) / wh : (wy1 - p.y) / wh;
                const float lead_w0 = to_bottom ? wy1 : wy0;
                const float tail_w0 = to_bottom ? wy0 : wy1;
                const float lead_t1 = to_bottom ? ty1 : ty0;
                const float tail_t1 = to_bottom ? ty0 : ty1;
                const float p_lead = smstep(t / 0.45f);
                const float p_tail = smstep((t - 0.24f) / 0.76f);
                const float y_lead = ImLerp(lead_w0, lead_t1, p_lead);
                const float y_tail = ImLerp(tail_w0, tail_t1, p_tail);
                const float y_out  = ImLerp(y_tail, y_lead, v);
                const float rail_span = ImMax(fabsf(tail_t1 - tail_w0), 1.0f);
                const float rail_s = FxClamp01(fabsf(y_out - tail_w0) / rail_span);
                const float funnel_curve = smstep(rail_s) * smstep(t / 0.28f);
                const float cur_l = ImLerp(wx0, tx0, funnel_curve);
                const float cur_r = ImLerp(wx1, tx1, funnel_curve);
                return ImVec2(ImLerp(cur_l, cur_r, u), y_out);
            }
            else
            {
                const bool to_right = (tcx >= wcx);
                const float v = (p.y - wy0) / wh;
                const float u = to_right ? (p.x - wx0) / ww : (wx1 - p.x) / ww;
                const float lead_w0 = to_right ? wx1 : wx0;
                const float tail_w0 = to_right ? wx0 : wx1;
                const float lead_t1 = to_right ? tx1 : tx0;
                const float tail_t1 = to_right ? tx0 : tx1;
                const float p_lead = smstep(t / 0.45f);
                const float p_tail = smstep((t - 0.24f) / 0.76f);
                const float x_lead = ImLerp(lead_w0, lead_t1, p_lead);
                const float x_tail = ImLerp(tail_w0, tail_t1, p_tail);
                const float x_out  = ImLerp(x_tail, x_lead, u);
                const float rail_span = ImMax(fabsf(tail_t1 - tail_w0), 1.0f);
                const float rail_s = FxClamp01(fabsf(x_out - tail_w0) / rail_span);
                const float funnel_curve = smstep(rail_s) * smstep(t / 0.28f);
                const float cur_t = ImLerp(wy0, ty0, funnel_curve);
                const float cur_b = ImLerp(wy1, ty1, funnel_curve);
                return ImVec2(x_out, ImLerp(cur_t, cur_b, v));
            }
        }
        else if (spec.Type == ImGuiWindowAnimType_Slide)
        {
            ImVec2 shift(0.0f, 0.0f);
            if (spec.SlideDir == ImGuiDir_Down)       shift.y = wr.GetHeight() * 1.15f * t;
            else if (spec.SlideDir == ImGuiDir_Up)    shift.y = -wr.GetHeight() * 1.15f * t;
            else if (spec.SlideDir == ImGuiDir_Left)  shift.x = -wr.GetWidth() * 1.15f * t;
            else                                      shift.x = wr.GetWidth() * 1.15f * t;
            return p + shift;
        }
        else if (spec.Type == ImGuiWindowAnimType_Scale)
        {
            const float sc = ImLerp(1.0f, 0.05f, t);
            const ImVec2 c = wr.GetCenter();
            return ImVec2(c.x + (p.x - c.x) * sc, c.y + (p.y - c.y) * sc);
        }
        else if (spec.Type == ImGuiWindowAnimType_Custom && spec.WarpFn != NULL)
        {
            return spec.WarpFn(p, wr.Min, wr.Max, t, spec.UserData);
        }
        return p;
    };

    const float fade_alpha = (spec.Type == ImGuiWindowAnimType_Genie)
        ? FxClamp01((1.0f - t) * 4.5f)
        : FxClamp01(1.0f - t);

    auto warp_dl = [&](ImDrawList* dl, int dim_start)
    {
        if (dl == NULL || (dl->VtxBuffer.Size == 0 && dl->_CallbacksDataBuf.Size == 0))
            return;
        if (dl->_Splitter._Count > 1)
            dl->ChannelsMerge();
        const int dim_cmd = (dim_start >= 0 && dl->CmdBuffer.Size > 0 && dl->CmdBuffer[0].ElemCount == 6) ? 0 : -1;
        auto fade_vertices = [&](float alpha)
        {
            if (dim_cmd == -1)
                dl->ShadeVerticesAlpha(0, dl->VtxBuffer.Size, alpha);
            else
            {
                dl->ShadeVerticesAlpha(0, dim_start, alpha);
                dl->ShadeVerticesAlpha(dim_start + 4, dl->VtxBuffer.Size, alpha);
            }
        };
        if (fade_alpha <= 0.002f)
        {
            if (dl->VtxBuffer.Size > 0)
                fade_vertices(0.0f);
            for (int ci = 0; ci < dl->CmdBuffer.Size; ci++)
                if (dl->CmdBuffer[ci].UserCallback == ImGui::FxLiquidGlassDrawCallback && dl->CmdBuffer[ci].UserCallbackDataOffset >= 0)
                    ((ImGuiLiquidGlassParams*)(dl->_CallbacksDataBuf.Data + dl->CmdBuffer[ci].UserCallbackDataOffset))->Opacity = 0.0f;
            return;
        }
        if (dl->VtxBuffer.Size > 0 && (spec.Type == ImGuiWindowAnimType_Genie || spec.Type == ImGuiWindowAnimType_Custom))
            dl->_TessellateTail(0, 32.0f, dim_cmd);
        for (int vi = 0; vi < dl->VtxBuffer.Size; vi++)
            if (dim_cmd == -1 || vi < dim_start || vi >= dim_start + 4)
                dl->VtxBuffer[vi].pos = eval_custom_pt(dl->VtxBuffer[vi].pos);
        if (fade_alpha < 0.999f && dl->VtxBuffer.Size > 0)
            fade_vertices(fade_alpha);
        for (int ci = 0; ci < dl->CmdBuffer.Size; ci++)
        {
            if (ci == dim_cmd)
                continue;
            ImDrawCmd& cmd = dl->CmdBuffer[ci];
            if (cmd.UserCallback == ImGui::FxLiquidGlassDrawCallback && cmd.UserCallbackDataOffset >= 0)
            {
                ImGuiLiquidGlassParams* lp = (ImGuiLiquidGlassParams*)(dl->_CallbacksDataBuf.Data + cmd.UserCallbackDataOffset);
                const ImVec2 c0 = (lp->RectMin + lp->RectMax) * 0.5f;
                const ImVec2 hw = (lp->RectMax - lp->RectMin) * 0.5f;
                const ImVec2 cw = eval_custom_pt(c0);
                const ImVec2 bx = eval_custom_pt(c0 + lp->BasisX * 0.5f) - eval_custom_pt(c0 - lp->BasisX * 0.5f);
                const ImVec2 by = eval_custom_pt(c0 + lp->BasisY * 0.5f) - eval_custom_pt(c0 - lp->BasisY * 0.5f);
                const float area = fabsf(bx.x * by.y - bx.y * by.x);
                if (!isfinite(area) || area <= 1e-5f)
                {
                    lp->Opacity = 0.0f;
                }
                else
                {
                    lp->BasisX = bx;
                    lp->BasisY = by;
                    lp->RectMin = cw - hw;
                    lp->RectMax = cw + hw;
                    lp->Opacity *= fade_alpha * FxClamp01(area / 0.02f);
                }
            }
            const ImVec4 clip = cmd.ClipRect;
            if (clip.z > clip.x && clip.w > clip.y && !(clip.x <= fs.x + 1.0f && clip.y <= fs.y + 1.0f && clip.z >= fs.z - 1.0f && clip.w >= fs.w - 1.0f))
            {
                ImRect bounds(FLT_MAX, FLT_MAX, -FLT_MAX, -FLT_MAX);
                for (int y = 0; y < 5; y++)
                    for (int x = 0; x < 5; x++)
                        bounds.Add(eval_custom_pt(ImVec2(ImLerp(clip.x, clip.z, x * 0.25f), ImLerp(clip.y, clip.w, y * 0.25f))));
                bounds.Expand(3.0f);
                bounds.ClipWithFull(ImRect(fs));
                cmd.ClipRect = bounds.ToVec4();
            }
        }
    };

    auto apply_tree = [&](ImGuiWindow* w, auto& self) -> void
    {
        warp_dl(w->DrawList, w->DC.FxDimBgVtxStart);
        warp_dl(w->FxOverlayDrawList, -1);
        for (int i = 0; i < w->DC.ChildWindows.Size; i++)
            if (w->DC.ChildWindows[i]->Active && !w->DC.ChildWindows[i]->Hidden)
                self(w->DC.ChildWindows[i], self);
    };
    apply_tree(target_w, apply_tree);
}

void ImGui::FxApplyWindowAppear(ImGuiWindow* root_window)
{
    ImGuiContext& g = *GImGui;
    const ImGuiStyle& style = g.Style;
    if (root_window == NULL || root_window->IsFallbackWindow || (root_window->Flags & ImGuiWindowFlags_ChildWindow) != 0)
        return;

    const bool is_dragging = (g.MovingWindow != NULL && g.MovingWindow->RootWindow == root_window);
    const bool is_core_host_overlay = (root_window->Flags & ImGuiWindowFlags_FloatingOverlay) && (root_window->FloatingHostWindow != NULL);
    const bool is_popup_panel = (root_window->Flags & ImGuiWindowFlags_Popup) != 0;
    const bool is_popup_press_candidate = is_popup_panel && !is_dragging && (style.LiquidSwell > 0.0f) && g.IO.MouseDown[0]
        && ((g.HoveredWindow != NULL && g.HoveredWindow->RootWindow == root_window) || (g.ActiveIdWindow != NULL && g.ActiveIdWindow->RootWindow == root_window));

    ImGuiFxWindowState* st = FxFindState(g.Fx.WindowStates, g.Fx.WindowMap, root_window->ID);
    if (st == NULL && ((is_dragging && style.SmoothWindowDrag) || is_popup_press_candidate || is_core_host_overlay))
    {
        st = FxGetOrCreateState(g.Fx.WindowStates, g.Fx.WindowMap, root_window->ID, NULL);
        st->WindowID = root_window->ID;
        st->IsPopupWindow = (root_window->Flags & (ImGuiWindowFlags_Popup | ImGuiWindowFlags_Tooltip)) != 0;
        st->IsModalWindow = (root_window->Flags & ImGuiWindowFlags_Modal) != 0;
        st->AppearSettled = true;
        st->ProgressVal = 1.0f;
        st->VisualPos = root_window->Pos;
        st->HasVisualPos = true;
    }
    if (st == NULL)
        return;

    st->LastFrameTouched = g.FrameCount;
    const float dt = g.IO.DeltaTime;
    const ImRect win_rect = root_window->Rect();
    const ImVec2 win_center = win_rect.GetCenter();

    // Refresh anchor from OpenPopupStack in case BeginComboPopup() / BeginMenuEx() updated it after OpenPopupEx()
    if (st->IsPopupWindow && !st->AnchorResolved && (root_window->Flags & ImGuiWindowFlags_Popup) != 0)
    {
        for (int i = g.OpenPopupStack.Size - 1; i >= 0; i--)
        {
            if (g.OpenPopupStack[i].PopupId == root_window->PopupId && g.OpenPopupStack[i].HasOpenAnchorRect)
            {
                st->AnchorRect = g.OpenPopupStack[i].OpenAnchorRect;
                st->HasAnchorRect = true;
                break;
            }
        }
    }

    ImDrawTransform total_xform;
    float total_alpha = 1.0f;

    // 1. Open / Appear animation (slide-in for Drawers, anchor-origin for popups/menus/combos, centered spring for regular windows)
    bool drawer_settled = true;
    if (st->IsDrawer || (root_window->Flags & ImGuiWindowFlags_Drawer) != 0)
    {
        st->AppearSettled = true;
        if (st->LastFrameUpdated != g.FrameCount)
        {
            const bool ds1 = FxStepSpring1D(st->DrawerOpenVal, st->DrawerOpenVel, 1.0f, ImGuiSpring(320.0f, 0.84f), dt, 1e-3f, 5e-3f);
            bool ds2 = true;
            if (!st->DrawerDragging && fabsf(st->DrawerDragOffset) > 0.05f)
            {
                float dvel = 0.0f;
                st->DrawerDragOffset = ImLerp(st->DrawerDragOffset, 0.0f, 1.0f - expf(-dt * 18.0f));
                if (fabsf(st->DrawerDragOffset) < 0.1f) st->DrawerDragOffset = 0.0f;
                ds2 = (fabsf(st->DrawerDragOffset) < 0.1f);
                IM_UNUSED(dvel);
            }
            drawer_settled = ds1 && ds2 && !st->DrawerDragging;
        }
        const float op = FxClamp01(st->DrawerOpenVal);
        if (op < 0.999f || fabsf(st->DrawerDragOffset) > 0.05f)
            total_xform = FxBuildDrawerSlideTransform(win_rect, st->DrawerSide, op, st->DrawerDragOffset) * total_xform;
    }
    else if (!st->AppearSettled)
    {
        if (!st->AnchorResolved)
        {
            FxResolveAnchorOrigin(win_rect, st->AnchorRect, st->HasAnchorRect, st->IsModalWindow, st->AnchorOrigin, st->AnchorTargetCenter);
            st->AnchorResolved = true;
        }

        if (st->LastFrameUpdated != g.FrameCount)
        {
            const ImGuiSpring& sp = st->IsPopupWindow ? style.PopupEnterSpring : style.WindowAppearSpring;
            st->AppearSettled = FxStepSpring1D(st->ProgressVal, st->ProgressVel, 1.0f, sp, dt, 1e-3f, 5e-3f);
        }

        const float min_scale = st->IsPopupWindow ? style.PopupAppearScale : style.WindowAppearScale;
        if (min_scale != 1.0f)
        {
            const float p = st->ProgressVal;
            total_alpha = FxClamp01(p * (st->IsPopupWindow ? 1.40f : 1.45f));
            if (st->IsPopupWindow)
                total_xform = FxBuildPopupTransform(win_rect, st->AnchorOrigin, st->AnchorTargetCenter, min_scale, p, st->IsModalWindow);
            else
            {
                const float sc = ImLerp(min_scale, 1.0f, p);
                total_xform = ImDrawTransform::Scale(ImVec2(sc, sc), win_center);
            }
        }
    }

    // 2. Smooth window drag follow, subtle elevation lift & gentle velocity tilt
    // Interruption-safe handoff: starting a drag mid-resize smoothly concludes resize without blocking drag lift!
    if (is_dragging && st->ResizeSpringActive)
    {
        st->ResizeSpringActive = false;
        st->ResizeTargetPos = root_window->Pos;
        st->ResizeTargetSize = root_window->SizeFull;
    }
    bool drag_settled = true;
    if (style.SmoothWindowDrag && !st->ResizeSpringActive)
    {
        if (is_dragging)
        {
            if (!st->DragSpringActive)
            {
                st->VisualPos = st->HasVisualPos ? st->VisualPos : root_window->Pos;
                st->VisualPosVel = ImVec2(0.0f, 0.0f);
                st->HasVisualPos = true;
                st->DragSpringActive = true;
            }
        }
        if (st->DragSpringActive)
        {
            if (st->LastFrameUpdated != g.FrameCount)
            {
                const bool sx = FxStepSpring1D(st->VisualPos.x, st->VisualPosVel.x, root_window->Pos.x, style.WindowDragSpring, dt, 0.15f, 0.8f);
                const bool sy = FxStepSpring1D(st->VisualPos.y, st->VisualPosVel.y, root_window->Pos.y, style.WindowDragSpring, dt, 0.15f, 0.8f);
                const bool sl = FxStepSpring1D(st->DragLiftVal, st->DragLiftVel, is_dragging ? 1.0f : 0.0f, ImGuiSpring::Crisp(0.24f), dt, 1e-3f, 5e-3f);
                drag_settled = (sx && sy && sl && !is_dragging);
                if (drag_settled)
                    st->DragSpringActive = false;
                st->WasDragging = is_dragging;
            }
            const ImVec2 drag_lag = st->VisualPos - root_window->Pos;
            const float lift_scale = 1.0f + 0.014f * FxClamp01(st->DragLiftVal);
            const float skew_x = (style.WindowDragTilt > 0.0f) ? ImClamp(-st->VisualPosVel.x * style.WindowDragTilt * 0.002f, -0.025f, 0.025f) : 0.0f;

            ImDrawTransform drag_xform = ImDrawTransform::Translate(drag_lag)
                * ImDrawTransform::Scale(ImVec2(lift_scale, lift_scale), win_center);
            if (fabsf(skew_x) > 1e-4f)
                drag_xform = drag_xform * ImDrawTransform::Skew(ImVec2(skew_x, 0.0f), win_center);
            total_xform = drag_xform * total_xform;
        }
        else
        {
            st->VisualPos = root_window->Pos;
            st->VisualPosVel = ImVec2(0.0f, 0.0f);
            st->HasVisualPos = true;
        }
    }
    else
    {
        st->VisualPos = root_window->Pos;
        st->VisualPosVel = ImVec2(0.0f, 0.0f);
        st->HasVisualPos = true;
        st->DragSpringActive = false;
        if (st->DragLiftVal > 1e-3f && st->LastFrameUpdated != g.FrameCount)
        {
            FxStepSpring1D(st->DragLiftVal, st->DragLiftVel, 0.0f, ImGuiSpring::Crisp(0.24f), dt, 1e-3f, 5e-3f);
            const float lift_scale = 1.0f + 0.014f * FxClamp01(st->DragLiftVal);
            total_xform = ImDrawTransform::Scale(ImVec2(lift_scale, lift_scale), win_center) * total_xform;
        }
        else
        {
            st->DragLiftVal = st->DragLiftVel = 0.0f;
        }
    }

    // 3. Expanded popup / submenu / combo dropdown panel rubber-band press & drag distortion
    // (gives non-movable menus, submenus & combo dropdowns silky Twin LiquidDrag follow & stretch!)
    bool popup_drag_settled = true;
    if (is_popup_panel && !is_dragging && !st->ResizeSpringActive && style.LiquidSwell > 0.0f)
    {
        const ImGuiID sb_x = GetWindowScrollbarID(root_window, ImGuiAxis_X);
        const ImGuiID sb_y = GetWindowScrollbarID(root_window, ImGuiAxis_Y);
        const bool active_is_scrollbar_or_slider = (g.ActiveId != 0) && (g.ActiveId == sb_x || g.ActiveId == sb_y || g.ActiveIdUsingNavDirMask != 0);
        const bool mouse_on_popup = g.IO.MouseDown[0] && !active_is_scrollbar_or_slider
            && ((g.HoveredWindow != NULL && g.HoveredWindow->RootWindow == root_window) || (g.ActiveIdWindow != NULL && g.ActiveIdWindow->RootWindow == root_window));

        if (!st->PopupDragActive && mouse_on_popup && IsMousePosValid(&g.IO.MousePos))
        {
            st->PopupDragActive = true;
            st->PopupDragStart = g.IO.MousePos;
        }
        else if (st->PopupDragActive && (!g.IO.MouseDown[0] || active_is_scrollbar_or_slider))
        {
            st->PopupDragActive = false;
        }

        if (st->PopupDragActive || st->PopupPressVal > 1e-3f || fabsf(st->PopupDragVal.x) > 0.05f || fabsf(st->PopupDragVal.y) > 0.05f)
        {
            const ImVec2 target_drag = (st->PopupDragActive && IsMousePosValid(&g.IO.MousePos)) ? (g.IO.MousePos - st->PopupDragStart) : ImVec2(0.0f, 0.0f);
            const float target_press = st->PopupDragActive ? 1.0f : 0.0f;
            if (st->LastFrameUpdated != g.FrameCount)
            {
                const bool sp1 = FxStepSpring1D(st->PopupPressVal, st->PopupPressVel, target_press, style.LiquidSpring, dt, 1e-3f, 5e-3f);
                const bool sdx = FxStepSpring1D(st->PopupDragVal.x, st->PopupDragVel.x, target_drag.x, style.LiquidSpring, dt, 0.05f, 0.4f);
                const bool sdy = FxStepSpring1D(st->PopupDragVal.y, st->PopupDragVel.y, target_drag.y, style.LiquidSpring, dt, 0.05f, 0.4f);
                popup_drag_settled = (!st->PopupDragActive && sp1 && sdx && sdy);
            }
            else
            {
                popup_drag_settled = !st->PopupDragActive;
            }

            const float pw = ImMax(win_rect.GetWidth(), 24.0f);
            const float ph = ImMax(win_rect.GetHeight(), 24.0f);
            const float min_dim = ImMin(pw, ph);
            const float max_dim = ImMax(pw, ph);
            const float max_shift = ImMin(10.0f, min_dim * 0.14f);
            const float tx = max_shift * tanhf(st->PopupDragVal.x * style.LiquidDragFactor / ImMax(max_shift, 1.0f));
            const float ty = max_shift * tanhf(st->PopupDragVal.y * style.LiquidDragFactor / ImMax(max_shift, 1.0f));
            const float swell = 1.0f + (ImMin(style.LiquidSwell * 0.45f, 3.0f) / ImMax(min_dim, 24.0f)) * FxClamp01(st->PopupPressVal);
            const float angle = atan2f(st->PopupDragVal.y, st->PopupDragVal.x);
            const float stretch_scale = ImMin(style.LiquidStretch * 0.55f, 5.0f) / ImMax(min_dim, 24.0f);
            const float sx = swell + stretch_scale * fabsf(cosf(angle) * st->PopupDragVal.x / max_dim) * ImMin(pw / ph, 1.0f);
            const float sy = swell + stretch_scale * fabsf(sinf(angle) * st->PopupDragVal.y / max_dim) * ImMin(ph / pw, 1.0f);

            const ImDrawTransform pop_liquid = ImDrawTransform::Translate(ImVec2(tx, ty)) * ImDrawTransform::Scale(ImVec2(sx, sy), win_center);
            total_xform = pop_liquid * total_xform;
        }
    }
    else
    {
        st->PopupDragActive = false;
        st->PopupDragVal = st->PopupDragVel = ImVec2(0.0f, 0.0f);
        st->PopupPressVal = st->PopupPressVel = 0.0f;
    }

    // 4. Zero-lag Native Core Floating Overlay host tracking:
    // AddRootWindowToDrawData(host_root) natively invokes FxApplyWindowAppear(ov) right after host_root,
    // so host_root's current-frame LastAppliedTransform & LastAppliedAlpha compose onto ov with exact 0.00px lag!
    ImGuiWindow* floating_host = root_window->FloatingHostWindow;
    if (floating_host == NULL && st->IsFloatingOverlay && st->FloatingHostWindowID != 0u)
        floating_host = FindWindowByID(st->FloatingHostWindowID);
    if (floating_host != NULL)
    {
        if ((floating_host->Flags & ImGuiWindowFlags_ChildWindow) != 0 && floating_host->DC.FxHasOverscrollTransform)
            total_xform = floating_host->DC.FxLastOverscrollTransform * total_xform;
        if (ImGuiWindow* host_root = floating_host->RootWindow)
        {
            if (ImGuiFxWindowState* hst = FxFindState(g.Fx.WindowStates, g.Fx.WindowMap, host_root->ID))
            {
                if (hst->LastAppliedFrame == g.FrameCount)
                {
                    if (!hst->LastAppliedTransform.IsIdentity())
                        total_xform = hst->LastAppliedTransform * total_xform;
                    total_alpha *= hst->LastAppliedAlpha;
                }
            }
        }
    }

    // Strictly clamp Drawer & Drawer-nested FloatingOverlays inside their host container clip rect
    // (transformed by the host root's drag/lift/tilt transform, NEVER sliding out of the host window!).
    bool has_drawer_clamp = false;
    ImRect drawer_clamp(0.0f, 0.0f, 0.0f, 0.0f);
    ImGuiWindow* clamp_host_for_xform = NULL;
    if ((st->IsDrawer || (root_window->Flags & ImGuiWindowFlags_Drawer) != 0) && st->DrawerClipRect.Max.x > st->DrawerClipRect.Min.x && st->DrawerClipRect.Max.y > st->DrawerClipRect.Min.y)
    {
        drawer_clamp = st->DrawerClipRect;
        has_drawer_clamp = true;
        clamp_host_for_xform = floating_host;
    }
    else if (floating_host != NULL)
    {
        if (ImGuiFxWindowState* fhst = FxFindState(g.Fx.WindowStates, g.Fx.WindowMap, floating_host->ID))
        {
            if (fhst->IsDrawer && fhst->DrawerClipRect.Max.x > fhst->DrawerClipRect.Min.x && fhst->DrawerClipRect.Max.y > fhst->DrawerClipRect.Min.y)
            {
                drawer_clamp = fhst->DrawerClipRect;
                has_drawer_clamp = true;
                clamp_host_for_xform = floating_host->FloatingHostWindow;
            }
        }
    }
    if (has_drawer_clamp && clamp_host_for_xform != NULL)
    {
        if (ImGuiWindow* clamp_root = clamp_host_for_xform->RootWindow)
        {
            if (ImGuiFxWindowState* chst = FxFindState(g.Fx.WindowStates, g.Fx.WindowMap, clamp_root->ID))
            {
                if (chst->LastAppliedFrame == g.FrameCount && !chst->LastAppliedTransform.IsIdentity())
                {
                    const ImVec2 p0 = chst->LastAppliedTransform.Apply(ImVec2(drawer_clamp.Min.x, drawer_clamp.Min.y));
                    const ImVec2 p1 = chst->LastAppliedTransform.Apply(ImVec2(drawer_clamp.Max.x, drawer_clamp.Min.y));
                    const ImVec2 p2 = chst->LastAppliedTransform.Apply(ImVec2(drawer_clamp.Max.x, drawer_clamp.Max.y));
                    const ImVec2 p3 = chst->LastAppliedTransform.Apply(ImVec2(drawer_clamp.Min.x, drawer_clamp.Max.y));
                    drawer_clamp.Min.x = ImMin(ImMin(p0.x, p1.x), ImMin(p2.x, p3.x));
                    drawer_clamp.Min.y = ImMin(ImMin(p0.y, p1.y), ImMin(p2.y, p3.y));
                    drawer_clamp.Max.x = ImMax(ImMax(p0.x, p1.x), ImMax(p2.x, p3.x));
                    drawer_clamp.Max.y = ImMax(ImMax(p0.y, p1.y), ImMax(p2.y, p3.y));
                }
            }
        }
    }

    const bool fx_need_anim_step = (st->LastFrameUpdated != g.FrameCount);
    st->LastFrameUpdated = g.FrameCount;
    st->Settled = st->AppearSettled && drawer_settled && drag_settled && popup_drag_settled && !st->ResizeSpringActive
        && !st->WindowAnimActive && !st->GenieMinimized && st->WindowAnimVal <= 0.002f
        && !st->ScrollTargetActive[0] && !st->ScrollTargetActive[1]
        && fabsf(st->OverscrollVal.x) <= 0.05f && fabsf(st->OverscrollVal.y) <= 0.05f;

    st->LastAppliedFrame = g.FrameCount;
    st->LastAppliedTransform = total_xform;
    st->LastAppliedAlpha = total_alpha;

    if (!total_xform.IsIdentity() || total_alpha < 0.9999f || has_drawer_clamp)
        FxApplyTransformToWindowTree(root_window, total_xform, total_alpha, g.DrawListSharedData.ClipRectFullscreen, has_drawer_clamp ? &drawer_clamp : NULL);

    // 4. Core Custom Window Animation API (macOS / iOS Genie Effect S-curve funnel warp, Slide, Scale, Fade, Custom!)
    if (st->HasCustomAnim && (st->WindowAnimActive || st->WindowAnimVal > 0.002f || st->GenieMinimized))
    {
        const float target_a = st->WindowAnimReverse ? 1.0f : 0.0f;
        if (fx_need_anim_step)
        {
            const bool done = FxStepSpring1D(st->WindowAnimVal, st->WindowAnimVel, target_a, st->CustomAnimSpec.Spring, dt, 1e-3f, 4e-3f);
            if (done)
            {
                st->WindowAnimVal = target_a;
                st->WindowAnimVel = 0.0f;
                st->WindowAnimActive = false;
                if (!st->WindowAnimReverse)
                    st->GenieMinimized = false;
            }
        }
        if (FxClamp01(st->WindowAnimVal) > 0.001f)
        {
            FxApplyCustomWindowAnimToWindowTree(root_window, root_window, st, g.DrawListSharedData.ClipRectFullscreen);
            st->Settled = false;
        }
    }

    // 5. Inherit ancestor host's active Custom Window Animation (Genie funnel, etc.) on ALL host-attached FloatingOverlays!
    //    Guarantees '+' FABs, floating pill bars, child-hosted glass headers & FloatingNavBars funnel right into the Dock in 0-frame lockstep!
    if (floating_host != NULL)
    {
        ImGuiWindow* cur_h = floating_host;
        for (int depth = 0; depth < 8 && cur_h != NULL; depth++)
        {
            ImGuiWindow* hr = cur_h->RootWindow;
            if (hr != NULL)
            {
                if (ImGuiFxWindowState* hst = FxFindState(g.Fx.WindowStates, g.Fx.WindowMap, hr->ID))
                {
                    if (hst->HasCustomAnim && FxClamp01(hst->WindowAnimVal) > 0.001f)
                    {
                        FxApplyCustomWindowAnimToWindowTree(root_window, hr, hst, g.DrawListSharedData.ClipRectFullscreen);
                        st->Settled = false;
                        break;
                    }
                }
                cur_h = hr->FloatingHostWindow;
            }
            else
            {
                break;
            }
        }
    }
}

//-----------------------------------------------------------------------------
// [SECTION] Core Custom Window Animation API (macOS Genie Effect) & TitleBar API
//-----------------------------------------------------------------------------

void ImGui::SetNextWindowAnim(const ImGuiWindowAnimSpec& spec)
{
    ImGuiContext& g = *GImGui;
    g.Fx.HasNextWindowAnim = true;
    g.Fx.NextWindowAnim = spec;
}

void ImGui::SetNextWindowGenieTarget(const ImVec2& dock_min, const ImVec2& dock_max)
{
    ImGuiWindowAnimSpec spec;
    spec.Type = ImGuiWindowAnimType_Genie;
    spec.TargetMin = dock_min;
    spec.TargetMax = dock_max;
    spec.Spring = ImGuiSpring(115.0f, 0.86f);
    SetNextWindowAnim(spec);
}

void ImGui::TriggerWindowAnim(const char* window_name, ImGuiWindowAnimType type, bool reverse_out, const ImVec2& target_min, const ImVec2& target_max)
{
    ImGuiWindow* w = window_name ? FindWindowByName(window_name) : GetCurrentWindow();
    if (w == NULL)
        return;
    ImGuiContext& g = *GImGui;
    ImGuiFxWindowState* st = FxGetOrCreateState(g.Fx.WindowStates, g.Fx.WindowMap, w->ID, NULL);
    st->WindowID = w->ID;
    st->HasCustomAnim = (type != ImGuiWindowAnimType_None);
    st->CustomAnimSpec.Type = type;
    if (target_max.x > target_min.x || target_max.y > target_min.y)
    {
        st->CustomAnimSpec.TargetMin = target_min;
        st->CustomAnimSpec.TargetMax = target_max;
    }
    st->WindowAnimReverse = reverse_out;
    st->WindowAnimActive = true;
    st->WindowAnimVal = reverse_out ? 0.0f : 1.0f;
    st->WindowAnimVel = 0.0f;
    st->Settled = false;
    st->LastFrameTouched = g.FrameCount;
}

void ImGui::SetWindowGenieMinimized(const char* window_name, bool minimized, const ImVec2& dock_min, const ImVec2& dock_max)
{
    ImGuiWindow* w = window_name ? FindWindowByName(window_name) : GetCurrentWindow();
    if (w == NULL)
        return;
    ImGuiContext& g = *GImGui;
    ImGuiFxWindowState* st = FxGetOrCreateState(g.Fx.WindowStates, g.Fx.WindowMap, w->ID, NULL);
    st->WindowID = w->ID;
    st->HasCustomAnim = true;
    st->CustomAnimSpec.Type = ImGuiWindowAnimType_Genie;
    st->CustomAnimSpec.TargetMin = dock_min;
    st->CustomAnimSpec.TargetMax = dock_max;
    st->CustomAnimSpec.Spring = ImGuiSpring(115.0f, 0.86f);
    st->GenieMinimized = minimized;
    st->WindowAnimReverse = minimized;
    st->WindowAnimActive = true;
    st->Settled = false;
    st->LastFrameTouched = g.FrameCount;
    if (minimized && g.MovingWindow != NULL && FxIsWindowInputDisabled(g.MovingWindow))
        StopMouseMovingWindow();
    if (minimized && g.ActiveIdWindow != NULL && FxIsWindowInputDisabled(g.ActiveIdWindow))
        ClearActiveID();
    if (minimized && g.NavWindow != NULL && FxIsWindowInputDisabled(g.NavWindow))
        FocusTopMostWindowUnderOne(w->RootWindow, NULL, NULL, ImGuiFocusRequestFlags_None);
    if (!minimized)
        FocusWindow(w);
}

bool ImGui::IsWindowGenieMinimized(const char* window_name)
{
    ImGuiWindow* w = window_name ? FindWindowByName(window_name) : GetCurrentWindow();
    if (w == NULL)
        return false;
    ImGuiFxWindowState* st = FxFindState(GImGui->Fx.WindowStates, GImGui->Fx.WindowMap, w->ID);
    return (st != NULL) && st->GenieMinimized;
}

float ImGui::GetWindowAnimProgress(const char* window_name)
{
    ImGuiWindow* w = window_name ? FindWindowByName(window_name) : GetCurrentWindow();
    if (w == NULL)
        return 0.0f;
    ImGuiFxWindowState* st = FxFindState(GImGui->Fx.WindowStates, GImGui->Fx.WindowMap, w->ID);
    return (st != NULL) ? FxClamp01(st->WindowAnimVal) : 0.0f;
}

void ImGui::FxGetTitleBarCustomPads(ImGuiWindow* window, float* out_pad_l, float* out_pad_r)
{
    if (out_pad_l) *out_pad_l = 0.0f;
    if (out_pad_r) *out_pad_r = 0.0f;
    if (window == NULL)
        return;
    if (ImGuiFxWindowState* st = FxFindState(GImGui->Fx.WindowStates, GImGui->Fx.WindowMap, window->ID))
    {
        if (out_pad_l) *out_pad_l = st->TitleBarCustomPadL;
        if (out_pad_r) *out_pad_r = st->TitleBarCustomPadR;
    }
}

bool ImGui::BeginTitleBar(ImGuiTitleBarAlign align, float padding_x)
{
    ImGuiContext& g = *GImGui;
    ImGuiWindow* window = GetCurrentWindow();
    if (window == NULL || window->SkipItems || (window->Flags & ImGuiWindowFlags_NoTitleBar) != 0)
        return false;
    if (window->OuterRectClipped.Min.x >= window->OuterRectClipped.Max.x || window->OuterRectClipped.Min.y >= window->OuterRectClipped.Max.y)
        return false;

    FxItemFlush(window);
    FxApplyWindowOverscroll(window);

    const ImGuiStyle& style = g.Style;
    const ImRect tbr = window->TitleBarRect();
    const float btn_sz = g.FontSize;
    float pad_l = style.FramePadding.x;
    float pad_r = style.FramePadding.x;
    if (window->HasCloseButton)
        pad_r += btn_sz + style.ItemInnerSpacing.x;
    if (!(window->Flags & ImGuiWindowFlags_NoCollapse))
    {
        if (style.WindowMenuButtonPosition == ImGuiDir_Right) pad_r += btn_sz + style.ItemInnerSpacing.x;
        if (style.WindowMenuButtonPosition == ImGuiDir_Left)  pad_l += btn_sz + style.ItemInnerSpacing.x;
    }

    const float clip_min_x = ImTrunc(tbr.Min.x + pad_l);
    const float clip_max_x = ImTrunc(ImMax(clip_min_x, tbr.Max.x - pad_r));
    if (clip_max_x <= clip_min_x + 4.0f)
        return false;

    ImGuiFxWindowState* st = FxGetOrCreateState(g.Fx.WindowStates, g.Fx.WindowMap, window->ID, NULL);
    st->WindowID = window->ID;
    st->LastFrameTouched = g.FrameCount;

    float start_x = clip_min_x + padding_x;
    if (align == ImGuiTitleBarAlign_Right)
    {
        const float est_w = (st->TitleBarCustomPadR > padding_x + 10.0f) ? (st->TitleBarCustomPadR - padding_x - 10.0f) : 0.0f;
        start_x = (est_w > 1.0f) ? ImMax(clip_min_x + padding_x, clip_max_x - padding_x - est_w) : (clip_max_x - padding_x - 120.0f);
    }
    else if (align == ImGuiTitleBarAlign_Center)
    {
        const float est_w = ImMax(g.FontSize * 4.0f, 60.0f);
        start_x = ImMax(clip_min_x + padding_x, (clip_min_x + clip_max_x) * 0.5f - est_w * 0.5f);
    }

    ImGuiFxTitleBarEntry e;
    e.Window = window;
    e.Align = align;
    e.BackupCursorPos = window->DC.CursorPos;
    e.BackupCursorMaxPos = window->DC.CursorMaxPos;
    e.BackupIdealMaxPos = window->DC.IdealMaxPos;
    e.BackupCurrLineSize = window->DC.CurrLineSize;
    e.BackupCurrLineTextBaseOffset = window->DC.CurrLineTextBaseOffset;
    e.BackupLayoutType = window->DC.LayoutType;
    e.BackupNavLayer = window->DC.NavLayerCurrent;
    e.BackupIsSameLine = window->DC.IsSameLine;
    e.BackupItemWidth = window->DC.ItemWidth;
    e.StartCursorX = start_x;
    e.ClipMinX = clip_min_x;
    e.ClipMaxX = clip_max_x;
    e.PaddingX = padding_x;
    e.VtxStart = window->DrawList->VtxBuffer.Size;
    e.CmdStart = window->DrawList->CmdBuffer.Size;
    g.Fx.TitleBarStack.push_back(e);

    PushID("##FxTitleBarWidgets");
    PushClipRect(ImVec2(clip_min_x, tbr.Min.y), ImVec2(clip_max_x, tbr.Max.y), false);
    const float pad_y_tb = ImClamp((tbr.GetHeight() - g.FontSize - 6.0f) * 0.5f, 1.0f, 3.5f);
    PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(ImMin(style.FramePadding.x, 8.0f), pad_y_tb));

    const float item_h = g.FontSize + pad_y_tb * 2.0f;
    window->DC.CursorPos = window->DC.CursorMaxPos = ImVec2(start_x, ImTrunc(tbr.GetCenter().y - item_h * 0.5f));
    window->DC.CurrLineSize = ImVec2(0.0f, item_h);
    window->DC.CurrLineTextBaseOffset = pad_y_tb;
    window->DC.LayoutType = ImGuiLayoutType_Horizontal;
    window->DC.IsSameLine = false;
    window->DC.NavLayerCurrent = ImGuiNavLayer_Menu;
    return true;
}

void ImGui::EndTitleBar()
{
    ImGuiContext& g = *GImGui;
    IM_ASSERT_USER_ERROR_RET(g.Fx.TitleBarStack.Size > 0, "Calling EndTitleBar() without matching BeginTitleBar()!");
    const ImGuiFxTitleBarEntry e = g.Fx.TitleBarStack.back();
    g.Fx.TitleBarStack.pop_back();

    ImGuiWindow* window = e.Window;
    if (window != NULL)
    {
        FxItemFlush(window);
        const float used_w = ImMax(window->DC.CursorMaxPos.x - e.StartCursorX, 0.0f);
        if (ImGuiFxWindowState* st = FxFindState(g.Fx.WindowStates, g.Fx.WindowMap, window->ID))
        {
            if (e.Align == ImGuiTitleBarAlign_Right)      st->TitleBarCustomPadR = used_w + e.PaddingX + 10.0f;
            else if (e.Align == ImGuiTitleBarAlign_Left)  st->TitleBarCustomPadL = used_w + e.PaddingX + 10.0f;
        }
        // Prevent dragging the window while a custom title-bar widget is active!
        if (g.MovingWindow == window && g.ActiveId != 0 && g.ActiveId != window->MoveId)
            g.MovingWindow = NULL;

        PopStyleVar();
        PopClipRect();
        PopID();

        window->DC.CursorPos = e.BackupCursorPos;
        window->DC.CursorMaxPos = e.BackupCursorMaxPos;
        window->DC.IdealMaxPos = e.BackupIdealMaxPos;
        window->DC.CurrLineSize = e.BackupCurrLineSize;
        window->DC.CurrLineTextBaseOffset = e.BackupCurrLineTextBaseOffset;
        window->DC.LayoutType = e.BackupLayoutType;
        window->DC.NavLayerCurrent = e.BackupNavLayer;
        window->DC.IsSameLine = e.BackupIsSameLine;
        window->DC.ItemWidth = e.BackupItemWidth;

        // Isolate title-bar widgets from window body overscroll!
        window->DC.FxContentVtxStart = window->DrawList->VtxBuffer.Size;
        window->DC.FxContentCmdStart = (window->DrawList->CmdBuffer.Size > 0 && window->DrawList->CmdBuffer.back().ElemCount == 0 && window->DrawList->CmdBuffer.back().UserCallback == NULL)
            ? (window->DrawList->CmdBuffer.Size - 1) : window->DrawList->CmdBuffer.Size;
    }
}

// Folder-Style TabBar ("文件夹式标签栏") — modifies existing BeginTabBar in-place while preserving all native features:
// - Fixed tab labels; selected tab has G2 rounded top corners, straight vertical sides, and seamless bottom connected to content area.
// - Left background block has rounded bottom-right corner & right background block has rounded bottom-left corner (concave folder fillets!).
// - Computes BOTH block widths as exact fractional floats from the selected tab's actual boundaries (no integer truncation!).
// - ONLY animates widths: switching RIGHT uses Right=240ms / Left=420ms; switching LEFT swaps (Left=240ms / Right=420ms)!
// - Stored in bar-local coordinates (100% immune to window dragging!) and directly drives tab content sliding in 1:1 lockstep!
void ImGui::FxRenderSlidingTabIndicator(ImGuiTabBar* tab_bar, const ImRect& target_bb, ImGuiID target_tab_id, ImU32 fill_col, ImU32 overline_col, float rounding, bool draw_overline)
{
    IM_UNUSED(fill_col);
    if (tab_bar == NULL)
        return;
    ImGuiContext& g = *GImGui;
    const ImGuiStyle& style = g.Style;
    if (!style.GlassEnabled || !style.SmoothSliders)
        return;

    bool created = false;
    ImGuiFxTabSlideState* st = FxGetOrCreateState(g.Fx.TabSlideStates, g.Fx.TabSlideMap, tab_bar->ID, &created);
    st->ID = tab_bar->ID;
    st->LastFrameTouched = g.FrameCount;

    const ImRect bar_rect = tab_bar->BarRect;
    const float bar_w = ImMax(bar_rect.GetWidth(), 1.0f);

    if (target_tab_id != 0 && target_bb.GetWidth() > 1.0f)
    {
        // Exact fractional widths computed directly from selected tab's actual left & right boundaries!
        const float tgt_left_w  = ImClamp(target_bb.Min.x - bar_rect.Min.x, 0.0f, bar_w);
        const float tgt_right_w = ImClamp(bar_rect.Max.x - target_bb.Max.x, 0.0f, bar_w);
        const float tgt_cx      = 0.5f * (tgt_left_w + (bar_w - tgt_right_w));

        int cur_idx = -1;
        for (int ti = 0; ti < tab_bar->Tabs.Size; ti++)
            if (tab_bar->Tabs[ti].ID == target_tab_id) { cur_idx = ti; break; }

        if (!st->Initialized || created)
        {
            st->LeftWidth     = st->LeftStartW  = st->LeftTargetW  = tgt_left_w;
            st->RightWidth    = st->RightStartW = st->RightTargetW = tgt_right_w;
            st->LeftDuration  = 0.240f;
            st->RightDuration = 0.240f;
            st->LeftElapsed   = 0.240f;
            st->RightElapsed  = 0.240f;
            st->BarWidth      = bar_w;
            st->StartCenterX  = tgt_cx;
            st->TargetCenterX = tgt_cx;
            st->PosX          = tgt_left_w;
            st->Width         = ImMax(0.0f, bar_w - tgt_left_w - tgt_right_w);
            st->VelX          = 0.0f;
            st->VelW          = 0.0f;
            st->TargetTabID   = target_tab_id;
            st->ActiveTabIdx  = cur_idx;
            st->ContentAnimVal = 1.0f;
            st->ContentAnimVel = 0.0f;
            st->ContentDir    = 1.0f;
            st->Initialized   = true;
            st->Settled       = true;
        }
        else
        {
            if (target_tab_id != st->TargetTabID)
            {
                const bool moving_right = (cur_idx >= 0 && st->ActiveTabIdx >= 0 && cur_idx != st->ActiveTabIdx)
                    ? (cur_idx > st->ActiveTabIdx)
                    : (tgt_left_w >= st->LeftWidth);

                // Snapshot current animated widths for interruption-safe mid-flight reversal!
                st->LeftStartW    = ImClamp(st->LeftWidth,  0.0f, bar_w);
                st->RightStartW   = ImClamp(st->RightWidth, 0.0f, bar_w);
                st->LeftTargetW   = tgt_left_w;
                st->RightTargetW  = tgt_right_w;
                st->LeftElapsed   = 0.0f;
                st->RightElapsed  = 0.0f;
                // Asymmetric folder-tab timing:
                // Moving RIGHT -> Right block = 240ms, Left block = 420ms
                // Moving LEFT  -> Left block  = 240ms, Right block = 420ms
                st->LeftDuration  = moving_right ? 0.420f : 0.240f;
                st->RightDuration = moving_right ? 0.240f : 0.420f;
                st->BarWidth      = bar_w;
                st->StartCenterX  = 0.5f * (st->LeftStartW + (bar_w - st->RightStartW));
                st->TargetCenterX = tgt_cx;
                st->ContentDir    = moving_right ? +1.0f : -1.0f;
                st->TargetTabID   = target_tab_id;
                st->ActiveTabIdx  = cur_idx;
                st->Settled       = false;
            }
            else if (fabsf(tgt_left_w - st->LeftTargetW) > 0.01f || fabsf(tgt_right_w - st->RightTargetW) > 0.01f || fabsf(bar_w - st->BarWidth) > 0.01f)
            {
                // Window resized or tab bar scrolled while staying on the same tab: track cleanly without triggering switch animation!
                st->LeftTargetW   = tgt_left_w;
                st->RightTargetW  = tgt_right_w;
                st->TargetCenterX = tgt_cx;
                st->BarWidth      = bar_w;
                if (st->Settled)
                {
                    st->LeftWidth    = st->LeftStartW  = tgt_left_w;
                    st->RightWidth   = st->RightStartW = tgt_right_w;
                    st->StartCenterX = tgt_cx;
                }
            }

            if (st->LastFrameUpdated != g.FrameCount)
            {
                st->LastFrameUpdated = g.FrameCount;
                const float dt = ImClamp(g.IO.DeltaTime, 1e-4f, 0.1f);
                const float prev_pos_x = st->PosX;
                const float prev_w = st->Width;

                if (!st->Settled)
                {
                    st->LeftElapsed  = ImMin(st->LeftElapsed  + dt, st->LeftDuration);
                    st->RightElapsed = ImMin(st->RightElapsed + dt, st->RightDuration);
                    const float tl = (st->LeftDuration  > 1e-4f) ? FxClamp01(st->LeftElapsed  / st->LeftDuration)  : 1.0f;
                    const float tr = (st->RightDuration > 1e-4f) ? FxClamp01(st->RightElapsed / st->RightDuration) : 1.0f;
                    const float el = ImGui::Ease(ImGuiEase_OutCubic, tl);
                    const float er = ImGui::Ease(ImGuiEase_OutCubic, tr);
                    st->LeftWidth  = ImLerp(st->LeftStartW,  st->LeftTargetW,  el);
                    st->RightWidth = ImLerp(st->RightStartW, st->RightTargetW, er);
                    if (tl >= 1.0f && tr >= 1.0f)
                    {
                        st->LeftWidth  = st->LeftTargetW;
                        st->RightWidth = st->RightTargetW;
                        st->Settled    = true;
                    }
                }

                st->PosX  = st->LeftWidth;
                st->Width = ImMax(0.0f, bar_w - st->LeftWidth - st->RightWidth);
                st->VelX  = st->Settled ? 0.0f : ((st->PosX - prev_pos_x) / dt);
                st->VelW  = st->Settled ? 0.0f : ((st->Width - prev_w) / dt);

                // Page slide progress is driven DIRECTLY by the active folder tab's live visual center (not an independent timer!)
                const float cur_cx = 0.5f * (st->LeftWidth + (bar_w - st->RightWidth));
                const float total_travel = st->TargetCenterX - st->StartCenterX;
                if (st->Settled || fabsf(total_travel) < 0.5f)
                    st->ContentAnimVal = 1.0f;
                else
                    st->ContentAnimVal = FxClamp01((cur_cx - st->StartCenterX) / total_travel);
            }
        }
        return;
    }

    // Draw pass (invoked in BeginTabBarEx right BEFORE any TabItemEx so folder shapes stay 100% BEHIND fixed tab labels!)
    if (!st->Initialized || tab_bar->Window == NULL)
        return;
    const float x0 = bar_rect.Min.x;
    const float x1 = bar_rect.Max.x;
    const float y0 = bar_rect.Min.y;
    const float y1 = bar_rect.Max.y;
    const float bar_h = y1 - y0;
    if (bar_w < 4.0f || bar_h < 4.0f)
        return;

    float left_w  = ImClamp(st->LeftWidth,  0.0f, bar_w);
    float right_w = ImClamp(st->RightWidth, 0.0f, bar_w);
    if (left_w + right_w > bar_w)
    {
        const float s = bar_w / ImMax(left_w + right_w, 1e-4f);
        left_w *= s;
        right_w *= s;
    }
    const float left_x   = x0 + left_w;
    const float right_x  = x1 - right_w;
    const float active_w = right_x - left_x;

    ImGuiWindow* win = tab_bar->Window;
    ImDrawList* dl = win->DrawList;
    const ImGuiCol content_col_id = (win->Flags & ImGuiWindowFlags_ChildWindow) ? ImGuiCol_ChildBg : ImGuiCol_WindowBg;
    ImVec4 active_v = style.Colors[content_col_id];
    if (active_v.w < 0.05f)
        active_v = style.Colors[ImGuiCol_WindowBg];
    active_v.w = ImMax(active_v.w, 0.98f) * style.Alpha;
    const ImU32 active_bg = ColorConvertFloat4ToU32(active_v);
    const bool is_light = FxColorLuma(active_bg) > 0.62f;

    // Clean Chrome / Safari / macOS wall-to-wall minimalist folder tab bar:
    // - Selected tab uses exact WindowBg/ChildBg so its bottom melts 100% seamlessly into the content area (NO box-inside-box, NO wire arch, NO tacky dash!).
    // - Recessed header tray spans wall-to-wall across the window (flush under TitleBar/MenuBar when at top) so even Tab 0 has a silky concave left fillet!
    ImVec4 tray_v;
    if (is_light)
        tray_v = ImVec4(ImMax(0.0f, active_v.x - 0.078f), ImMax(0.0f, active_v.y - 0.072f), ImMax(0.0f, active_v.z - 0.058f), style.Alpha);
    else
        tray_v = ImVec4(ImMax(0.0f, active_v.x - 0.042f), ImMax(0.0f, active_v.y - 0.042f), ImMax(0.0f, active_v.z - 0.036f), style.Alpha);
    const ImU32 tray_bg = ColorConvertFloat4ToU32(tray_v);

    // Wall-to-wall horizontal span when TabBar occupies the main window column (not indented inside a sub-column)
    const bool full_width_bar = (fabsf(x0 - (win->InnerRect.Min.x + win->WindowPadding.x)) <= 4.0f)
                             && (fabsf(x1 - (win->InnerRect.Max.x - win->WindowPadding.x)) <= 4.0f);
    const float tray_x0 = full_width_bar ? win->InnerClipRect.Min.x : x0;
    const float tray_x1 = full_width_bar ? win->InnerClipRect.Max.x : x1;
    const bool flush_top = full_width_bar && (y0 <= win->InnerRect.Min.y + win->WindowPadding.y + 4.0f);
    const float top_gutter = flush_top ? ImMax(y0 - win->InnerRect.Min.y, 4.0f) : 4.0f;
    const float tray_y0 = flush_top ? win->InnerRect.Min.y : (y0 - top_gutter);
    const float tab_y0  = flush_top ? ImMax(y0 - 2.0f, tray_y0 + 5.0f) : y0;
    const float tab_h   = ImMax(y1 - tab_y0, 4.0f);

    const float left_span  = ImMax(left_x  - tray_x0, 0.0f);
    const float right_span = ImMax(tray_x1 - right_x, 0.0f);
    const float base_r     = ImClamp((rounding > 0.5f) ? (rounding + 2.0f) : 11.0f, 8.0f, tab_h * 0.44f);
    const float r_top      = ImMin(base_r, ImMax(active_w * 0.46f, 0.0f));
    const float r_left_bot = ImMin(base_r, left_span);
    const float r_right_bot = ImMin(base_r, right_span);
    const float outer_top_r = flush_top ? 0.0f : base_r;
    const float smoothing   = style.CornerSmoothing;

    dl->PushClipRect(ImVec2(tray_x0, tray_y0), ImVec2(tray_x1, y1), true);

    // 1. Clean recessed wall-to-wall tray backdrop (also fills the top wedges outside the selected tab's rounded top corners!)
    if (outer_top_r > 0.5f)
        dl->AddRectFilled(ImVec2(tray_x0, tray_y0), ImVec2(tray_x1, y1), tray_bg, outer_top_r, ImDrawFlags_RoundTop);
    else
        dl->AddRectFilled(ImVec2(tray_x0, tray_y0), ImVec2(tray_x1, y1), tray_bg);

    // 2. Concave bottom-fillet underlay in exact content color (exposed beneath LeftBg's bottom-right & RightBg's bottom-left curves!)
    const float ul_x0 = ImMax(tray_x0, left_x  - r_left_bot  - 1.0f);
    const float ul_x1 = ImMin(tray_x1, right_x + r_right_bot + 1.0f);
    const float ul_y0 = ImMin(y1, tab_y0 + ImMax(r_top, tab_h * 0.45f));
    if (ul_x1 > ul_x0)
        dl->AddRectFilled(ImVec2(ul_x0, ul_y0), ImVec2(ul_x1, y1), active_bg);

    // 3. Selected Folder Tab: G2 rounded top corners, strictly straight vertical sides, bottom 100% seamlessly connected to WindowBg!
    if (active_w > 0.5f)
        dl->AddRectFilled(ImVec2(left_x, tab_y0), ImVec2(right_x, y1), active_bg, r_top, ImDrawFlags_RoundTop);

    // 4. Left Background Block (width tracks exact float LeftWidth): bottom-right corner G2-rounded -> silky concave folder fillet!
    if (left_span > 0.25f)
    {
        const float r_tl = ImMin(outer_top_r, left_span * 0.5f);
        ImVector<ImVec2> lpts;
        FxBuildContinuousRectPointsPerCorner(ImVec2(tray_x0, tray_y0), ImVec2(left_x, y1), ImVec4(r_tl, 0.0f, r_left_bot, 0.0f), smoothing, lpts);
        if (lpts.Size >= 3)
            dl->AddConvexPolyFilled(lpts.Data, lpts.Size, tray_bg);
    }

    // 5. Right Background Block (width tracks exact float RightWidth): bottom-left corner G2-rounded -> silky concave folder fillet!
    if (right_span > 0.25f)
    {
        const float r_tr = ImMin(outer_top_r, right_span * 0.5f);
        ImVector<ImVec2> rpts;
        FxBuildContinuousRectPointsPerCorner(ImVec2(right_x, tray_y0), ImVec2(tray_x1, y1), ImVec4(0.0f, r_tr, 0.0f, r_right_bot), smoothing, rpts);
        if (rpts.Size >= 3)
            dl->AddConvexPolyFilled(rpts.Data, rpts.Size, tray_bg);
    }

    IM_UNUSED(overline_col);
    IM_UNUSED(draw_overline);
    dl->PopClipRect();
}

void ImGui::FxTabItemBeginContentAnim(ImGuiTabBar* tab_bar, ImGuiID tab_id)
{
    if (tab_bar == NULL || tab_bar->Window == NULL)
        return;
    ImGuiContext& g = *GImGui;
    if (!g.Style.GlassEnabled || !g.Style.SmoothSliders)
        return;
    ImGuiFxTabSlideState* st = FxFindState(g.Fx.TabSlideStates, g.Fx.TabSlideMap, tab_bar->ID);
    if (st == NULL || st->TargetTabID != tab_id)
        return;
    ImGuiWindow* win = tab_bar->Window;
    FxItemFlush(win);
    st->ContentPadX = 0.0f;
    st->ContentVtxStart = win->DrawList->VtxBuffer.Size;
    st->ContentCmdStart = (win->DrawList->CmdBuffer.Size > 0 && win->DrawList->CmdBuffer.back().ElemCount == 0 && win->DrawList->CmdBuffer.back().UserCallback == NULL)
        ? (win->DrawList->CmdBuffer.Size - 1) : win->DrawList->CmdBuffer.Size;
    st->ContentChildStart = win->DC.ChildWindows.Size;
    st->ContentCapturing = true;
}

void ImGui::FxTabItemEndContentAnim(ImGuiTabBar* tab_bar)
{
    if (tab_bar == NULL || tab_bar->Window == NULL)
        return;
    ImGuiContext& g = *GImGui;
    ImGuiFxTabSlideState* st = FxFindState(g.Fx.TabSlideStates, g.Fx.TabSlideMap, tab_bar->ID);
    if (st == NULL || !st->ContentCapturing)
        return;
    st->ContentCapturing = false;
    if (st->Settled)
        return;

    // Drive the tab page body directly from the active folder tab's REAL live sliding position!
    // Jumping 1 tab vs 4 tabs slides proportionally in exact 1:1 lockstep with the 240ms/420ms asymmetric tab curve
    // (including live reversal if the user switches tabs mid-flight!).
    const float bar_w = ImMax(st->BarWidth, 1.0f);
    const float cur_cx = 0.5f * (st->LeftWidth + (bar_w - st->RightWidth));
    const float remaining_tab_dx = st->TargetCenterX - cur_cx;
    if (fabsf(remaining_tab_dx) < 0.15f)
        return;

    ImGuiWindow* win = tab_bar->Window;
    FxItemFlush(win);
    const float win_w = ImMax(win->InnerClipRect.GetWidth(), bar_w);
    const float travel_ratio = ImClamp(win_w / bar_w, 0.85f, 1.35f) * 0.85f;
    const float dx = remaining_tab_dx * travel_ratio;
    const float p = FxClamp01(st->ContentAnimVal);
    const float alpha = FxClamp01(ImLerp(0.42f, 1.0f, powf(p, 0.55f)));
    const ImDrawTransform xf = ImDrawTransform::Translate(ImVec2(dx, 0.0f));
    ImDrawList* dl = win->DrawList;
    if (st->ContentVtxStart >= 0 && st->ContentVtxStart < dl->VtxBuffer.Size)
    {
        dl->TransformVertices(st->ContentVtxStart, dl->VtxBuffer.Size, xf);
        if (alpha < 0.999f)
            dl->ShadeVerticesAlpha(st->ContentVtxStart, dl->VtxBuffer.Size, alpha);
    }
    if (st->ContentCmdStart >= 0 && st->ContentCmdStart < dl->CmdBuffer.Size)
    {
        ImDrawFx tab_fx;
        tab_fx.Transform = xf;
        tab_fx.Alpha = alpha;
        FxApplyFxToLiquidGlassCallbacks(dl, st->ContentCmdStart, tab_fx);
    }
    for (int ci = st->ContentChildStart; ci < win->DC.ChildWindows.Size; ci++)
    {
        ImGuiWindow* ch = win->DC.ChildWindows[ci];
        if (ch != NULL && ch->Active && !ch->Hidden)
            FxApplyTransformToWindowTree(ch, xf, alpha, g.DrawListSharedData.ClipRectFullscreen, &win->InnerClipRect);
    }
}

// Smooth vertical sliding selection pill for Combo / Dropdown / Menu Popups + calmed Light-theme styling.
// Stored in POPUP-LOCAL coordinates with automatic close/reopen reset (safe across recycled ##Combo_00 popups!).
bool ImGui::FxRenderSlidingPopupSelectPill(ImGuiWindow* popup_win, ImGuiID item_id, const ImRect& target_bb, float rounding, bool is_light, bool held)
{
    if (popup_win == NULL || popup_win->DrawList == NULL)
        return false;
    ImGuiContext& g = *GImGui;
    const ImGuiStyle& style = g.Style;

    auto draw_pill = [&](const ImRect& r_bb, float rad, bool is_l, bool is_h)
    {
        ImDrawList* dl = popup_win->DrawList;
        if (is_l)
        {
            // Calm velvety ice-slate pill (toned down so Light popups NEVER look glaringly bright!)
            dl->AddShadowRect(r_bb.Min, r_bb.Max, IM_COL32(15, 23, 42, (int)(22.0f * style.Alpha)), 5.0f, ImVec2(0.0f, 1.5f), rad, ImDrawFlags_RoundAll);
            const ImU32 light_pill = is_h ? IM_COL32(200, 210, 228, (int)(224.0f * style.Alpha)) : IM_COL32(214, 222, 236, (int)(212.0f * style.Alpha));
            dl->AddRectFilled(r_bb.Min, r_bb.Max, light_pill, rad, ImDrawFlags_RoundAll);
            dl->AddRect(r_bb.Min, r_bb.Max, IM_COL32(15, 23, 42, (int)(32.0f * style.Alpha)), rad, ImDrawFlags_RoundAll, 1.0f);
        }
        else
        {
            const ImU32 white_col = IM_COL32(255, 255, 255, (int)((is_h ? 236.0f : 250.0f) * style.Alpha));
            dl->AddRectFilled(r_bb.Min, r_bb.Max, white_col, rad, ImDrawFlags_RoundAll);
        }
    };

    bool created = false;
    ImGuiFxPopupSlideState* st = FxGetOrCreateState(g.Fx.PopupSlideStates, g.Fx.PopupSlideMap, popup_win->ID, &created);
    const bool freshly_opened = created || (st->LastFrameTouched < g.FrameCount - 1) || popup_win->Appearing;
    st->ID = popup_win->ID;
    st->LastFrameTouched = g.FrameCount;

    if (item_id != 0 && target_bb.GetHeight() > 1.0f)
    {
        const float rel_x0 = target_bb.Min.x - popup_win->Pos.x;
        const float rel_x1 = target_bb.Max.x - popup_win->Pos.x;
        const float rel_y  = target_bb.Min.y - popup_win->Pos.y;
        const bool pill_was_inactive = !st->Initialized || freshly_opened || (st->LastItemFrame < g.FrameCount - 1);
        st->TargetX0 = rel_x0;
        st->TargetX1 = rel_x1;
        st->TargetItemID = item_id;
        st->LastItemFrame = g.FrameCount;
        if (pill_was_inactive)
        {
            st->PosY = rel_y;
            st->Height = target_bb.GetHeight();
            st->VelY = 0.0f;
            st->VelH = 0.0f;
            st->Initialized = true;
            st->Settled = true;
            draw_pill(target_bb, rounding, is_light, held);
            return true;
        }
        if (st->LastFrameUpdated != g.FrameCount)
        {
            st->LastFrameUpdated = g.FrameCount;
            const float dt = ImClamp(g.IO.DeltaTime, 1e-4f, 0.1f);
            const ImGuiSpring sp(420.0f, 0.78f);
            const bool sy = FxStepSpring1D(st->PosY, st->VelY, rel_y, sp, dt, 0.08f, 0.5f);
            const bool sh = FxStepSpring1D(st->Height, st->VelH, target_bb.GetHeight(), sp, dt, 0.08f, 0.5f);
            st->Settled = sy && sh;
        }
        return true;
    }

    // Background draw pass (invoked right after Begin() inside BeginPopupEx/BeginComboPopup/BeginPopupMenuEx so pill stays 100% BEHIND text!)
    // Strictly retire pill when no row claimed it on the previous frame (eliminates stale ghost white pill when a submenu closes!)
    if (freshly_opened || st->LastItemFrame < g.FrameCount - 1)
    {
        st->Initialized = false;
        return false;
    }
    if (!st->Initialized || st->Height < 2.0f || st->TargetX1 <= st->TargetX0 + 2.0f)
        return false;
    const ImRect pill(popup_win->Pos.x + st->TargetX0, popup_win->Pos.y + st->PosY,
                      popup_win->Pos.x + st->TargetX1, popup_win->Pos.y + st->PosY + st->Height);
    draw_pill(pill, rounding, is_light, held);
    return true;
}

// Auto-contrast background luminance detector for popup menu/combo rows:
// Automatically flips text, icons, shortcuts & submenu arrows to crisp dark #10141C ink whenever a bright/white
// pill sits behind this row (including on held/submenu-transition frames & while the sliding pill glides past middle rows!).
bool ImGui::FxIsPopupRowCoveredByLightPill(ImGuiWindow* popup_win, const ImRect& row_bb, bool row_selected_white)
{
    if (row_selected_white)
        return true;
    if (popup_win == NULL || (popup_win->Flags & ImGuiWindowFlags_Popup) == 0)
        return false;
    ImGuiContext& g = *GImGui;
    if (!g.Style.GlassEnabled || !g.Style.SmoothSliders)
        return false;
    ImGuiFxPopupSlideState* st = FxFindState(g.Fx.PopupSlideStates, g.Fx.PopupSlideMap, popup_win->ID);
    if (st == NULL || !st->Initialized || st->LastItemFrame < g.FrameCount - 1 || st->Height < 2.0f)
        return false;
    const float pill_y0 = popup_win->Pos.y + st->PosY;
    const float pill_y1 = pill_y0 + st->Height;
    const float row_cy  = 0.5f * (row_bb.Min.y + row_bb.Max.y);
    return (row_cy >= pill_y0 && row_cy <= pill_y1);
}

bool ImGui::BeginCollapsingLargeTitle(const char* title, const char* subtitle, const ImGuiLargeTitleSpec* spec_arg)
{
    ImGuiContext& g = *GImGui;
    ImGuiWindow* win = g.CurrentWindow;
    if (win == NULL || win->SkipItems)
        return false;

    const ImGuiStyle& style = g.Style;
    const float u = FxGetUiScale();
    ImGuiLargeTitleSpec spec = spec_arg ? *spec_arg : ImGuiLargeTitleSpec();
    const bool has_sub = (subtitle != NULL && subtitle[0] != '\0');

    const float base_fs = ImMax(g.FontSize, 12.0f);
    const float exp_fs  = (spec.ExpandedFontSize  > 0.0f) ? spec.ExpandedFontSize  : (base_fs * 1.85f);
    const float col_fs  = (spec.CollapsedFontSize > 0.0f) ? spec.CollapsedFontSize : (base_fs * 1.04f);
    const float sub_fs  = (spec.SubtitleFontSize  > 0.0f) ? spec.SubtitleFontSize  : (base_fs * 0.88f);
    const float col_h   = (spec.CollapsedHeight   > 0.0f) ? spec.CollapsedHeight   : ImMax(col_fs + 24.0f * u, 44.0f * u);
    const float exp_h   = (spec.ExpandedHeight    > 0.0f) ? spec.ExpandedHeight    : (col_h + exp_fs + (has_sub ? (sub_fs + 14.0f * u) : (8.0f * u)));
    const float dist    = (spec.CollapseDistance  > 0.0f) ? spec.CollapseDistance  : ImMax(exp_h - col_h, 24.0f * u);

    // Reserve expanded header height in scrolling layout flow so body content starts seamlessly below the large title at Scroll.y == 0!
    const float reserve_h = ImMax(exp_h - win->WindowPadding.y, 0.0f);
    ItemSize(ImVec2(0.0f, reserve_h));

    bool created = false;
    ImGuiFxWindowState* st = FxGetOrCreateState(g.Fx.WindowStates, g.Fx.WindowMap, win->ID, &created);
    if (created)
        st->WindowID = win->ID;
    st->LastFrameTouched = g.FrameCount;

    const float scroll_y = ImMax(win->Scroll.y, 0.0f);
    const float t = FxClamp01(scroll_y / ImMax(dist, 1.0f));
    const float os_y = (scroll_y <= 1.0f && win->DC.FxOverscrollOffset.y > 0.0f && (spec.Flags & ImGuiLargeTitleFlags_OverscrollStretch))
        ? win->DC.FxOverscrollOffset.y : 0.0f;
    const float pull_01 = (os_y > 0.0f) ? FxClamp01(os_y / ImMax(style.OverscrollAmount, 24.0f)) : 0.0f;

    const float hdr_x0 = win->InnerClipRect.Min.x;
    const float hdr_x1 = win->InnerClipRect.Max.x;
    const float hdr_y0 = win->InnerRect.Min.y;
    const float cur_h  = ImLerp(exp_h, col_h, t);
    const ImRect sticky_rect(hdr_x0, hdr_y0, hdr_x1, ImMin(hdr_y0 + col_h, win->InnerClipRect.Max.y));

    st->HasPendingLargeTitle = true;
    ImStrncpy(st->LargeTitleText, title ? title : "", IM_COUNTOF(st->LargeTitleText));
    ImStrncpy(st->LargeSubtitleText, has_sub ? subtitle : "", IM_COUNTOF(st->LargeSubtitleText));
    st->LargeTitleSpec = spec;
    st->LargeTitleCollapseT = t;
    st->LargeTitlePull01 = pull_01;
    st->LargeTitleOverscrollY = os_y;
    st->LargeTitleExpandedH = exp_h;
    st->LargeTitleCollapsedH = col_h;
    st->LargeTitleExpandedFS = exp_fs;
    st->LargeTitleCollapsedFS = col_fs;
    st->LargeTitleSubFS = sub_fs;
    st->LargeTitleHeaderRect = ImRect(hdr_x0, hdr_y0, hdr_x1, ImMin(hdr_y0 + cur_h, win->InnerClipRect.Max.y));

    // Setup scroll-immune top-right action strip inside the pinned collapsed bar height
    FxItemFlush(win);
    ImGuiFxLargeTitleEntry entry;
    entry.Window = win;
    entry.StickyRect = sticky_rect;
    entry.CollapsedH = col_h;
    entry.CollapseT = t;
    entry.Flags = spec.Flags;
    entry.BackupCursorPos = win->DC.CursorPos;
    entry.BackupCursorMaxPos = win->DC.CursorMaxPos;
    entry.BackupIdealMaxPos = win->DC.IdealMaxPos;
    entry.BackupCurrLineSize = win->DC.CurrLineSize;
    entry.BackupCurrLineTextBaseOffset = win->DC.CurrLineTextBaseOffset;
    entry.BackupLayoutType = win->DC.LayoutType;
    entry.BackupIsSameLine = win->DC.IsSameLine;
    entry.BackupItemWidth = win->DC.ItemWidth;
    entry.BackupWorkRect = win->WorkRect;
    entry.VtxStart = win->DrawList->VtxBuffer.Size;
    entry.IdxStart = win->DrawList->IdxBuffer.Size;
    entry.CmdStart = win->DrawList->CmdBuffer.Size;
    entry.ActionSliceIdx = -1;

    const float pad_x = ImMax(win->WindowPadding.x, 12.0f * u);
    const float prev_aw = st->LargeTitleActionWidthR;
    const float start_x = (prev_aw > 1.0f) ? ImMax(hdr_x0 + pad_x, hdr_x1 - pad_x - prev_aw) : (hdr_x0 + pad_x);
    const float start_y = ImFloor(hdr_y0 + (col_h - GetFrameHeight()) * 0.5f + 0.5f);
    entry.ActionStartPos = ImVec2(start_x, start_y);

    win->DC.CursorPos = entry.ActionStartPos;
    win->DC.CursorStartPos = entry.ActionStartPos;
    win->DC.LayoutType = ImGuiLayoutType_Horizontal;
    win->DC.CurrLineSize = ImVec2(0.0f, 0.0f);
    win->DC.CurrLineTextBaseOffset = 0.0f;
    win->DC.IsSameLine = false;
    win->WorkRect = ImRect(hdr_x0 + pad_x, hdr_y0, hdr_x1 - pad_x, hdr_y0 + col_h);

    PushID("##LargeTitleActions");
    PushClipRect(sticky_rect.Min, sticky_rect.Max, false);
    g.Fx.LargeTitleStack.push_back(entry);
    return true;
}

void ImGui::EndCollapsingLargeTitle()
{
    ImGuiContext& g = *GImGui;
    IM_ASSERT_USER_ERROR_RET(g.Fx.LargeTitleStack.Size > 0, "Calling EndCollapsingLargeTitle() without matching BeginCollapsingLargeTitle()!");
    const ImGuiFxLargeTitleEntry entry = g.Fx.LargeTitleStack.back();
    g.Fx.LargeTitleStack.pop_back();

    ImGuiWindow* win = entry.Window;
    FxItemFlush(win);

    // Measure any action widgets submitted inside Begin/EndCollapsingLargeTitle, align right + center vertically,
    // and move their draw commands into DeferredAction buffers so FxFlushWindowLargeTitle renders them ON TOP of the frosted header!
    ImDrawList* dl = win->DrawList;
    const int vtx_end = dl->VtxBuffer.Size;
    const int idx_end = dl->IdxBuffer.Size;
    const int cmd_end = dl->CmdBuffer.Size;
    const float pad_x = ImMax(win->WindowPadding.x, 12.0f * FxGetUiScale());

    float measured_w = 0.0f;
    if (vtx_end > entry.VtxStart)
    {
        float mnx = FLT_MAX, mxx = -FLT_MAX, mny = FLT_MAX, mxy = -FLT_MAX;
        for (int vi = entry.VtxStart; vi < vtx_end; vi++)
        {
            const ImVec2& p = dl->VtxBuffer[vi].pos;
            if (p.x < mnx) mnx = p.x;
            if (p.x > mxx) mxx = p.x;
            if (p.y < mny) mny = p.y;
            if (p.y > mxy) mxy = p.y;
        }
        if (mxx > mnx)
        {
            measured_w = mxx - mnx;
            const float target_x0 = ImMax(entry.StickyRect.Min.x + pad_x, entry.StickyRect.Max.x - pad_x - measured_w);
            const float dx = target_x0 - mnx;
            const float dy = entry.StickyRect.GetCenter().y - 0.5f * (mny + mxy);
            if (fabsf(dx) > 0.25f || fabsf(dy) > 0.25f)
            {
                for (int vi = entry.VtxStart; vi < vtx_end; vi++)
                {
                    dl->VtxBuffer[vi].pos.x += dx;
                    dl->VtxBuffer[vi].pos.y += dy;
                }
            }
        }

        // Move action vertices/indices/cmds out of win->DrawList into g.Fx.DeferredAction* so they render strictly ON TOP of header blur & stay overscroll-immune!
        ImGuiFxDeferredActionSlice slice;
        slice.WindowID = win->ID;
        slice.VtxStart = g.Fx.DeferredActionVtx.Size;
        slice.VtxCount = vtx_end - entry.VtxStart;
        slice.IdxStart = g.Fx.DeferredActionIdx.Size;
        slice.IdxCount = idx_end - entry.IdxStart;
        slice.CmdStart = g.Fx.DeferredActionCmd.Size;
        slice.CmdCount = 0;

        g.Fx.DeferredActionVtx.resize(slice.VtxStart + slice.VtxCount);
        memcpy(g.Fx.DeferredActionVtx.Data + slice.VtxStart, dl->VtxBuffer.Data + entry.VtxStart, (size_t)slice.VtxCount * sizeof(ImDrawVert));

        g.Fx.DeferredActionIdx.resize(slice.IdxStart + slice.IdxCount);
        const int vtx_base_in_dl = entry.VtxStart;
        for (int ii = 0; ii < slice.IdxCount; ii++)
        {
            const int orig_v = (int)dl->IdxBuffer[entry.IdxStart + ii];
            g.Fx.DeferredActionIdx[slice.IdxStart + ii] = (ImDrawIdx)ImMax(0, orig_v - vtx_base_in_dl);
        }

        // Reconstruct commands covering [entry.IdxStart .. idx_end]
        int first_cmd = ImMax(0, entry.CmdStart - 1);
        for (int ci = first_cmd; ci < cmd_end; ci++)
        {
            ImDrawCmd c = dl->CmdBuffer[ci];
            if (c.UserCallback != NULL)
                continue;
            const int c_i0 = (int)c.IdxOffset;
            const int c_i1 = c_i0 + (int)c.ElemCount;
            const int o_i0 = ImMax(c_i0, entry.IdxStart);
            const int o_i1 = ImMin(c_i1, idx_end);
            if (o_i1 > o_i0)
            {
                ImDrawCmd dc = c;
                dc.IdxOffset = (unsigned int)(o_i0 - entry.IdxStart);
                dc.ElemCount = (unsigned int)(o_i1 - o_i0);
                dc.VtxOffset = 0;
                g.Fx.DeferredActionCmd.push_back(dc);
                slice.CmdCount++;
                // Trim original command in win->DrawList so action buttons are NOT drawn twice!
                if (c_i0 >= entry.IdxStart)
                    dl->CmdBuffer[ci].ElemCount = 0;
                else
                    dl->CmdBuffer[ci].ElemCount = (unsigned int)(entry.IdxStart - c_i0);
            }
        }
        g.Fx.DeferredActionSlices.push_back(slice);

        // Truncate win->DrawList vertices & indices cleanly
        dl->VtxBuffer.resize(entry.VtxStart);
        dl->IdxBuffer.resize(entry.IdxStart);
        dl->_VtxCurrentIdx = (unsigned int)(dl->VtxBuffer.Size - (int)dl->_CmdHeader.VtxOffset);
        dl->_VtxWritePtr = dl->VtxBuffer.Data + dl->VtxBuffer.Size;
        dl->_IdxWritePtr = dl->IdxBuffer.Data + dl->IdxBuffer.Size;
    }

    if (ImGuiFxWindowState* st = FxFindState(g.Fx.WindowStates, g.Fx.WindowMap, win->ID))
        st->LargeTitleActionWidthR = measured_w;

    // When collapsed, register sticky header click blocker & ClickToScrollTop (submitted AFTER action buttons so actions win clicks first!)
    if (entry.CollapseT > 0.25f)
    {
        const ImGuiID bar_id = win->GetID("##LargeTitleStickyBar");
        if (ItemAdd(entry.StickyRect, bar_id, NULL, ImGuiItemFlags_NoNav | ImGuiItemFlags_NoLiquid | ImGuiItemFlags_NoColorTransition))
        {
            bool bhov = false, bheld = false;
            if (ButtonBehavior(entry.StickyRect, bar_id, &bhov, &bheld, ImGuiButtonFlags_NoNavFocus)
                && (entry.Flags & ImGuiLargeTitleFlags_ClickToScrollTop) != 0)
            {
                if (ImGuiFxWindowState* st = FxFindState(g.Fx.WindowStates, g.Fx.WindowMap, win->ID))
                {
                    st->ScrollTargetActive[1] = true;
                    st->ScrollTargetPos[1] = 0.0f;
                    st->ScrollCurrentPos[1] = win->Scroll.y;
                    st->LastAppliedScroll[1] = win->Scroll.y;
                    st->ScrollVel[1] = 0.0f;
                    st->TouchInertiaActive[1] = false;
                    st->TouchInertiaVel.y = 0.0f;
                    st->Settled = false;
                }
                else
                {
                    SetScrollY(win, 0.0f);
                }
            }
        }
    }

    PopClipRect();
    PopID();

    // Restore normal body layout flow right below the reserved expanded header space
    win->DC.CursorPos = entry.BackupCursorPos;
    win->DC.CursorMaxPos = entry.BackupCursorMaxPos;
    win->DC.IdealMaxPos = entry.BackupIdealMaxPos;
    win->DC.CurrLineSize = entry.BackupCurrLineSize;
    win->DC.CurrLineTextBaseOffset = entry.BackupCurrLineTextBaseOffset;
    win->DC.LayoutType = entry.BackupLayoutType;
    win->DC.IsSameLine = entry.BackupIsSameLine;
    win->DC.ItemWidth = entry.BackupItemWidth;
    win->WorkRect = entry.BackupWorkRect;
}

float ImGui::CollapsingLargeTitle(const char* title, const char* subtitle, const ImGuiLargeTitleSpec* spec)
{
    if (BeginCollapsingLargeTitle(title, subtitle, spec))
        EndCollapsingLargeTitle();
    return GetLargeTitleCollapseProgress();
}

float ImGui::GetLargeTitleCollapseProgress()
{
    ImGuiContext& g = *GImGui;
    ImGuiWindow* win = g.CurrentWindow;
    if (win == NULL)
        return 0.0f;
    if (ImGuiFxWindowState* st = FxFindState(g.Fx.WindowStates, g.Fx.WindowMap, win->ID))
        if (st->LastFrameTouched >= g.FrameCount - 1)
            return st->LargeTitleCollapseT;
    return 0.0f;
}

void ImGui::FxFlushWindowLargeTitle(ImGuiWindow* window)
{
    ImGuiContext& g = *GImGui;
    if (window == NULL || window->Collapsed || window->Hidden)
        return;
    ImGuiFxWindowState* st = FxFindState(g.Fx.WindowStates, g.Fx.WindowMap, window->ID);
    if (st == NULL || !st->HasPendingLargeTitle)
        return;
    st->HasPendingLargeTitle = false;

    const ImGuiStyle& style = g.Style;
    const ImGuiLargeTitleSpec& spec = st->LargeTitleSpec;
    const float u = FxGetUiScale();
    const float t = FxClamp01(st->LargeTitleCollapseT);
    const float t_smooth = t * t * (3.0f - 2.0f * t);
    const float pull_01 = st->LargeTitlePull01;
    const float os_y = st->LargeTitleOverscrollY;

    if (window->FxOverlayDrawList == NULL)
    {
        window->FxOverlayDrawList = IM_NEW(ImDrawList)(&g.DrawListSharedData);
        window->FxOverlayDrawList->_OwnerName = window->Name;
        window->FxOverlayDrawList->_ResetForNewFrame();
    }
    ImDrawList* dl = window->FxOverlayDrawList;
    dl->Flags = window->DrawList->Flags;
    dl->PushTexture(g.Font->OwnerAtlas->TexRef);
    dl->PushClipRect(window->InnerClipRect.Min, window->InnerClipRect.Max, false);

    const float hdr_x0 = window->InnerClipRect.Min.x;
    const float hdr_x1 = window->InnerClipRect.Max.x;
    const float hdr_y0 = window->InnerRect.Min.y;
    const float hdr_w  = hdr_x1 - hdr_x0;
    const float col_h  = st->LargeTitleCollapsedH;
    const float exp_h  = st->LargeTitleExpandedH;
    const float cur_h  = ImLerp(exp_h, col_h, t);
    const float pad_x  = ImMax(window->WindowPadding.x, 12.0f * u);
    const bool has_titlebar = !(window->Flags & ImGuiWindowFlags_NoTitleBar) || (window->Flags & ImGuiWindowFlags_MenuBar);
    const float top_round = has_titlebar ? 0.0f : window->WindowRounding;

    // Resolve theme-adaptive colors
    const ImGuiCol bg_col_id = (window->Flags & ImGuiWindowFlags_ChildWindow) ? ImGuiCol_ChildBg : ImGuiCol_WindowBg;
    ImVec4 bg_v = (spec.BackgroundCol != 0) ? ColorConvertU32ToFloat4(spec.BackgroundCol) : style.Colors[bg_col_id];
    if (bg_v.w < 0.05f) bg_v = style.Colors[ImGuiCol_WindowBg];
    const bool is_light = FxColorLuma(ColorConvertFloat4ToU32(bg_v)) > 0.62f;

    // 1. Sticky Header Backdrop (fades in smoothly as title collapses: 6-band Progressive Blur OR Liquid Glass Pill!)
    const float bg_fade = FxClamp01((t - 0.12f) / 0.62f);
    if (bg_fade > 0.01f)
    {
        if (spec.Flags & ImGuiLargeTitleFlags_LiquidGlassPill)
        {
            const float px = 8.0f * u;
            const float py = 4.0f * u;
            const ImRect pill(hdr_x0 + px, hdr_y0 + py, hdr_x1 - px, hdr_y0 + col_h - py);
            const float pr = ImMin(pill.GetHeight() * 0.5f, 20.0f * u);
            if (pill.GetWidth() > 24.0f && pill.GetHeight() > 16.0f)
            {
                dl->AddShadowRect(pill.Min, pill.Max, IM_COL32(0, 0, 0, (int)((is_light ? 26.0f : 72.0f) * bg_fade * style.Alpha)), 12.0f * u, ImVec2(0.0f, 3.0f * u), pr, ImDrawFlags_RoundAll);
                if (style.GlassEnabled && (g.IO.BackendFlags & ImGuiBackendFlags_RendererHasLiquidGlass) != 0)
                {
                    ImGuiLiquidGlassParams lp = FxBuildDefaultLiquidGlassParams(pill.Min, pill.Max, pr, ColorConvertFloat4ToU32(bg_v), is_light, style, ImDrawFlags_RoundAll);
                    lp.BlurRadius = ImMax(spec.BlurRadius, 7.0f) * bg_fade;
                    lp.RefractionHeight = 10.0f * u;
                    lp.RefractionAmount = 14.0f * u;
                    lp.Opacity = bg_fade * style.Alpha;
                    dl->AddLiquidGlass(lp);
                }
                else
                {
                    ImVec4 pv = bg_v;
                    pv.w = (is_light ? 0.88f : 0.86f) * bg_fade * style.Alpha;
                    dl->AddRectFilled(pill.Min, pill.Max, ColorConvertFloat4ToU32(pv), pr, ImDrawFlags_RoundAll);
                    dl->AddRect(pill.Min, pill.Max, is_light ? IM_COL32(15, 23, 42, (int)(26.0f * bg_fade)) : IM_COL32(255, 255, 255, (int)(32.0f * bg_fade)), pr, ImDrawFlags_RoundAll, 1.0f);
                }
            }
        }
        else if (spec.Flags & ImGuiLargeTitleFlags_ProgressiveBlur)
        {
            const float grad_h = col_h + 12.0f * u * bg_fade;
            const ImRect grad_rect(hdr_x0, hdr_y0, hdr_x1, ImMin(hdr_y0 + grad_h, window->InnerClipRect.Max.y));
            ImGuiTitleBarGradient grad;
            grad.Enabled = true;
            grad.FloatingOverContent = true;
            grad.Horizontal = false;
            grad.GlassBlur = spec.BlurRadius * bg_fade;
            grad.ColTop = ColorConvertFloat4ToU32(ImVec4(bg_v.x, bg_v.y, bg_v.z, (is_light ? 0.92f : 0.90f) * bg_fade));
            grad.ColBottom = ColorConvertFloat4ToU32(ImVec4(bg_v.x, bg_v.y, bg_v.z, 0.0f));
            FxRenderFloatingGradientHeader(window, grad_rect, grad, top_round, has_titlebar ? ImDrawFlags_None : ImDrawFlags_RoundTop, dl);
        }
        else
        {
            ImVec4 sv = bg_v;
            sv.w = (is_light ? 0.94f : 0.92f) * bg_fade * style.Alpha;
            dl->AddRectFilled(ImVec2(hdr_x0, hdr_y0), ImVec2(hdr_x1, hdr_y0 + col_h), ColorConvertFloat4ToU32(sv), top_round, has_titlebar ? ImDrawFlags_None : ImDrawFlags_RoundTop);
        }

        // Delicate 1px bottom hairline fading in once collapsed
        if ((spec.Flags & ImGuiLargeTitleFlags_ShowDivider) && !(spec.Flags & ImGuiLargeTitleFlags_LiquidGlassPill))
        {
            const float div_a = FxClamp01((t - 0.62f) / 0.35f) * style.Alpha;
            if (div_a > 0.01f)
            {
                const ImU32 div_col = is_light
                    ? IM_COL32(15, 23, 42, (int)(26.0f * div_a))
                    : IM_COL32(255, 255, 255, (int)(24.0f * div_a));
                dl->AddLine(ImVec2(hdr_x0, hdr_y0 + col_h - 0.5f), ImVec2(hdr_x1, hdr_y0 + col_h - 0.5f), div_col, 1.0f);
            }
        }
    }

    // 2. Smoothly Collapsing Large Title Typography (exact baked glyph metrics & optical ink centering!)
    const bool has_sub = (st->LargeSubtitleText[0] != '\0');
    const float stretch_mul = 1.0f + 0.06f * pull_01;
    const float cur_fs = ImLerp(st->LargeTitleExpandedFS * stretch_mul, st->LargeTitleCollapsedFS, t_smooth);
    const ImGuiTextMetrics tm = MeasureTextMetrics(st->LargeTitleText, cur_fs, g.Font, NULL, false, -1.0f, false);

    const bool center_collapsed = ((spec.Flags & ImGuiLargeTitleFlags_CenterCollapsed) != 0) && ((spec.Flags & ImGuiLargeTitleFlags_LeftCollapsed) == 0);
    const float x_expanded = hdr_x0 + pad_x;
    const float right_safe = (st->LargeTitleActionWidthR > 1.0f) ? (st->LargeTitleActionWidthR + pad_x + 8.0f * u) : pad_x;
    const float x_center_raw = hdr_x0 + (hdr_w - tm.Size.x) * 0.5f;
    const float x_collapsed = center_collapsed
        ? ImClamp(x_center_raw, hdr_x0 + pad_x, ImMax(hdr_x0 + pad_x, hdr_x1 - right_safe - tm.Size.x))
        : x_expanded;
    const float title_x = ImLerp(x_expanded, x_collapsed, t_smooth);

    const float ink_cy_off = 0.5f * (tm.InkMin.y + tm.InkMax.y);
    const float y_collapsed = hdr_y0 + col_h * 0.5f - ink_cy_off;
    const float sub_space = has_sub ? (st->LargeTitleSubFS + 8.0f * u) : (4.0f * u);
    const float y_expanded = hdr_y0 + ImMax(col_h * 0.65f, exp_h - sub_space - tm.Size.y - 6.0f * u) + os_y * 0.45f;
    const float title_y = ImLerp(y_expanded, y_collapsed, t_smooth);

    const ImU32 title_col = (spec.TitleCol != 0) ? FxMulAlpha(spec.TitleCol, style.Alpha) : GetColorU32(ImGuiCol_Text);
    const ImVec4 clip_title(hdr_x0 + pad_x * 0.5f, hdr_y0, hdr_x1 - ((t > 0.35f) ? (right_safe - 4.0f * u) : (pad_x * 0.5f)), hdr_y0 + ImMax(cur_h, col_h) + os_y * 0.5f + 8.0f);
    dl->AddText(g.Font, cur_fs, ImVec2(ImFloor(title_x + 0.5f), ImFloor(title_y + 0.5f)), title_col, st->LargeTitleText, NULL, 0.0f, &clip_title);

    // 3. Optional Subtitle (gracefully fades out & rises during first 40% of collapse!)
    if (has_sub)
    {
        const float sub_a = FxClamp01(1.0f - t * 2.4f) * style.Alpha;
        if (sub_a > 0.01f)
        {
            const ImU32 sub_base = (spec.SubtitleCol != 0) ? spec.SubtitleCol : GetColorU32(ImGuiCol_TextDisabled);
            const ImU32 sub_col = FxMulAlpha(sub_base, sub_a);
            const float sub_y = title_y + tm.Size.y + 2.0f * u - 8.0f * u * t;
            dl->AddText(g.Font, st->LargeTitleSubFS, ImVec2(ImFloor(x_expanded + 0.5f), ImFloor(sub_y + 0.5f)), sub_col, st->LargeSubtitleText, NULL, 0.0f, &clip_title);
        }
    }

    // 4. Replay any deferred trailing action buttons strictly ON TOP of the frosted header backdrop!
    for (int si = 0; si < g.Fx.DeferredActionSlices.Size; si++)
    {
        const ImGuiFxDeferredActionSlice& sl = g.Fx.DeferredActionSlices[si];
        if (sl.WindowID != window->ID || sl.VtxCount <= 0 || sl.CmdCount <= 0)
            continue;
        const int dst_vtx_base = dl->VtxBuffer.Size;
        dl->VtxBuffer.resize(dst_vtx_base + sl.VtxCount);
        memcpy(dl->VtxBuffer.Data + dst_vtx_base, g.Fx.DeferredActionVtx.Data + sl.VtxStart, (size_t)sl.VtxCount * sizeof(ImDrawVert));

        for (int ci = 0; ci < sl.CmdCount; ci++)
        {
            const ImDrawCmd& src_cmd = g.Fx.DeferredActionCmd[sl.CmdStart + ci];
            if (src_cmd.ElemCount == 0)
                continue;
            dl->PushClipRect(ImVec2(src_cmd.ClipRect.x, src_cmd.ClipRect.y), ImVec2(src_cmd.ClipRect.z, src_cmd.ClipRect.w), true);
            dl->PushTexture(src_cmd.TexRef);
            const int dst_idx_base = dl->IdxBuffer.Size;
            dl->IdxBuffer.resize(dst_idx_base + (int)src_cmd.ElemCount);
            const ImDrawIdx* src_idx = g.Fx.DeferredActionIdx.Data + sl.IdxStart + (int)src_cmd.IdxOffset;
            for (unsigned int k = 0; k < src_cmd.ElemCount; k++)
                dl->IdxBuffer[dst_idx_base + (int)k] = (ImDrawIdx)(dst_vtx_base + (int)src_idx[k]);
            dl->CmdBuffer.back().ElemCount += src_cmd.ElemCount;
            dl->PopTexture();
            dl->PopClipRect();
        }
        dl->_VtxCurrentIdx = (unsigned int)(dl->VtxBuffer.Size - (int)dl->_CmdHeader.VtxOffset);
        dl->_VtxWritePtr = dl->VtxBuffer.Data + dl->VtxBuffer.Size;
        dl->_IdxWritePtr = dl->IdxBuffer.Data + dl->IdxBuffer.Size;
    }

    dl->PopClipRect();
    dl->PopTexture();
}

// Built-in macOS-style window (traffic lights: red Close, yellow Genie Minimize, green Zoom/Restore + centered title + G2 corners!)
static ImGuiStorage s_MacWinZoomed;
static ImGuiStorage s_MacWinMin;
static ImGuiStorage s_MacWinPrevX;
static ImGuiStorage s_MacWinPrevY;
static ImGuiStorage s_MacWinPrevW;
static ImGuiStorage s_MacWinPrevH;

bool ImGui::BeginMacWindow(const char* name, bool* p_open, ImGuiWindowFlags flags, const ImVec2& genie_dock_min, const ImVec2& genie_dock_max)
{
    ImGuiContext& g = *GImGui;
    const ImGuiID wid = ImHashStr(name ? name : "macOS Window");
    const ImVec2 vp_wp = GetMainViewport()->WorkPos;
    const ImVec2 vp_ws = GetMainViewport()->WorkSize;
    const ImVec2 d_min = (genie_dock_max.x > genie_dock_min.x + 1.0f) ? genie_dock_min : ImVec2(vp_wp.x + vp_ws.x * 0.5f - 84.0f, vp_wp.y + vp_ws.y - 44.0f);
    const ImVec2 d_max = (genie_dock_max.x > genie_dock_min.x + 1.0f) ? genie_dock_max : ImVec2(d_min.x + 168.0f, d_min.y + 34.0f);
    const bool is_min = s_MacWinMin.GetBool(wid, false);

    if (is_min && GetWindowAnimProgress(name) >= 0.98f)
    {
        char chip_name[128];
        ImFormatString(chip_name, IM_COUNTOF(chip_name), "##MacDock_%08X", wid);
        SetNextWindowPos(d_min, ImGuiCond_Always);
        SetNextWindowSize(d_max - d_min, ImGuiCond_Always);
        SetNextWindowGlass(true);
        PushStyleVar(ImGuiStyleVar_WindowRounding, (d_max.y - d_min.y) * 0.5f);
        Begin(chip_name, NULL, ImGuiWindowFlags_FloatingOverlay | ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoSavedSettings);
        const char* end_n = FindRenderedTextEnd(name);
        char lbl[96];
        ImFormatString(lbl, IM_COUNTOF(lbl), "%.*s", (int)ImMin((size_t)(end_n - name), sizeof(lbl) - 1), name);
        if (Button(lbl, ImVec2(-1, -1)))
        {
            s_MacWinMin.SetBool(wid, false);
            SetWindowGenieMinimized(name, false, d_min, d_max);
        }
        End();
        PopStyleVar();
        return false;
    }

    PushStyleVar(ImGuiStyleVar_WindowRounding, 18.0f);
    PushStyleVar(ImGuiStyleVar_WindowTitleAlign, ImVec2(0.5f, 0.5f));
    PushStyleVar(ImGuiStyleVar_WindowBorderSize, 1.0f);
    const ImVec4 wbg = g.Style.Colors[ImGuiCol_WindowBg];
    const bool is_light = (wbg.x * 0.299f + wbg.y * 0.587f + wbg.z * 0.114f) > 0.62f;
    PushStyleColor(ImGuiCol_Border, is_light ? ImVec4(0.06f, 0.09f, 0.16f, 0.14f) : ImVec4(1.0f, 1.0f, 1.0f, 0.14f));
    PushStyleColor(ImGuiCol_TitleBg, is_light ? ImVec4(0.94f, 0.95f, 0.97f, 0.98f) : ImVec4(0.15f, 0.16f, 0.18f, 0.98f));
    PushStyleColor(ImGuiCol_TitleBgActive, is_light ? ImVec4(0.96f, 0.97f, 0.98f, 1.0f) : ImVec4(0.18f, 0.19f, 0.21f, 1.0f));

    // Hide classic ImGui close/collapse controls so authentic left macOS traffic lights own the chrome!
    const bool open = Begin(name, NULL, flags | ImGuiWindowFlags_NoCollapse);
    ImGuiWindow* win = GetCurrentWindow();
    if (win != NULL && !win->SkipItems && BeginTitleBar(ImGuiTitleBarAlign_Left, 8.0f))
    {
        const float u = FxGetUiScale();
        const float dot_d = 12.0f * u;
        const float dot_gap = 8.0f * u;
        const ImRect tbr = win->TitleBarRect();
        const float cy = tbr.GetCenter().y;
        const ImVec2 base_p(win->DC.CursorPos.x + 2.0f * u, cy - dot_d * 0.5f);
        const ImRect cluster(base_p - ImVec2(4.0f * u, 4.0f * u), base_p + ImVec2(dot_d * 3.0f + dot_gap * 2.0f + 4.0f * u, dot_d + 4.0f * u));
        const bool cluster_hov = IsMouseHoveringRect(cluster.Min, cluster.Max, false);
        const ImU32 cols[3] = { IM_COL32(255, 95, 87, 255), IM_COL32(254, 188, 46, 255), IM_COL32(40, 200, 64, 255) };
        const ImU32 borders[3] = { IM_COL32(224, 68, 62, 220), IM_COL32(222, 161, 35, 220), IM_COL32(26, 171, 41, 220) };
        ImDrawList* dl = win->DrawList;

        for (int i = 0; i < 3; i++)
        {
            const ImVec2 p0(base_p.x + i * (dot_d + dot_gap), base_p.y);
            const ImRect bb(p0, p0 + ImVec2(dot_d, dot_d));
            const ImGuiID bid = win->GetID(i == 0 ? "##MacClose" : (i == 1 ? "##MacMin" : "##MacZoom"));
            SetCursorScreenPos(p0);
            if (ItemAdd(bb, bid, NULL, ImGuiItemFlags_NoLiquid | ImGuiItemFlags_NoColorTransition))
            {
                bool hov = false, held = false;
                const bool clicked = ButtonBehavior(bb, bid, &hov, &held);
                const ImVec2 c = bb.GetCenter();
                const ImU32 fill = held ? FxMulAlpha(cols[i], 0.80f) : cols[i];
                dl->AddCircleFilled(c, dot_d * 0.5f, fill, 20);
                dl->AddCircle(c, dot_d * 0.5f, borders[i], 20, 0.8f);
                if (cluster_hov)
                {
                    const ImU32 glyph = IM_COL32(52, 22, 14, 210);
                    if (i == 0)
                    {
                        dl->AddLine(c + ImVec2(-2.6f, -2.6f), c + ImVec2(2.6f, 2.6f), glyph, 1.35f);
                        dl->AddLine(c + ImVec2(-2.6f, 2.6f), c + ImVec2(2.6f, -2.6f), glyph, 1.35f);
                    }
                    else if (i == 1)
                    {
                        dl->AddLine(c + ImVec2(-3.0f, 0.0f), c + ImVec2(3.0f, 0.0f), glyph, 1.35f);
                    }
                    else
                    {
                        dl->AddTriangleFilled(c + ImVec2(-2.6f, -2.6f), c + ImVec2(1.4f, -2.6f), c + ImVec2(-2.6f, 1.4f), IM_COL32(10, 82, 22, 215));
                        dl->AddTriangleFilled(c + ImVec2(2.6f, 2.6f), c + ImVec2(-1.4f, 2.6f), c + ImVec2(2.6f, -1.4f), IM_COL32(10, 82, 22, 215));
                    }
                }
                if (clicked)
                {
                    if (i == 0 && p_open != NULL)
                        *p_open = false;
                    else if (i == 1)
                    {
                        s_MacWinMin.SetBool(wid, true);
                        SetWindowGenieMinimized(win->Name, true, d_min, d_max);
                    }
                    else if (i == 2)
                    {
                        const bool z = s_MacWinZoomed.GetBool(wid, false);
                        if (!z)
                        {
                            s_MacWinPrevX.SetFloat(wid, win->Pos.x);
                            s_MacWinPrevY.SetFloat(wid, win->Pos.y);
                            s_MacWinPrevW.SetFloat(wid, win->SizeFull.x);
                            s_MacWinPrevH.SetFloat(wid, win->SizeFull.y);
                            SetWindowPos(win, vp_wp + ImVec2(18.0f, 18.0f), ImGuiCond_Always);
                            SetWindowSize(win, vp_ws - ImVec2(36.0f, 76.0f), ImGuiCond_Always);
                            s_MacWinZoomed.SetBool(wid, true);
                        }
                        else
                        {
                            SetWindowPos(win, ImVec2(s_MacWinPrevX.GetFloat(wid, vp_wp.x + 80.0f), s_MacWinPrevY.GetFloat(wid, vp_wp.y + 60.0f)), ImGuiCond_Always);
                            SetWindowSize(win, ImVec2(s_MacWinPrevW.GetFloat(wid, 520.0f), s_MacWinPrevH.GetFloat(wid, 380.0f)), ImGuiCond_Always);
                            s_MacWinZoomed.SetBool(wid, false);
                        }
                    }
                }
            }
        }
        SetCursorScreenPos(base_p);
        ItemSize(ImVec2(dot_d * 3.0f + dot_gap * 2.0f + 4.0f, dot_d));
        EndTitleBar();
    }
    return open;
}

void ImGui::EndMacWindow()
{
    End();
    PopStyleColor(3);
    PopStyleVar(3);
}

//-----------------------------------------------------------------------------
// [SECTION] Interactive FX Demo Window (ImGui::ShowFxDemoWindow)
//-----------------------------------------------------------------------------

static void FxDemoCustomGlyphCallback(ImDrawTextGlyph* glyph, const ImDrawTextFx* fx)
{
    IM_UNUSED(fx);
    const float phase = glyph->Time * 5.0f - (float)glyph->Index * 0.45f;
    glyph->Offset.y += sinf(phase) * 5.0f;
    glyph->Rotation += cosf(phase) * 0.18f;
    const float s = 1.0f + 0.14f * sinf(phase * 1.3f);
    glyph->Scale = ImVec2(s, s);
}

void ImGui::ShowFxDemoWindow(bool* p_open)
{
    if (!Begin("XQU FX Studio (Glasense Glass, Curves & Warps)", p_open, ImGuiWindowFlags_MenuBar))
    {
        End();
        return;
    }

    const float time = (float)GetTime();
    ImGuiStyle& style = GetStyle();

    // Persistent demo state shared across tabs & whole-window floating controls
    static int s_mode_idx = 0;
    static int s_usb_idx = 0;
    static int s_classic_radio = 0;
    static bool s_show_drawer = false;
    static int s_drawer_side = ImGuiDrawerSide_Bottom;
    static bool s_show_float_widgets = true;
    static int s_float_scope = 0; // 0 = Whole Window (default!), 1 = Whole Viewport, 2 = Inner Stage
    static int s_fab_clicks = 0;
    static int s_pill_clicks = 0;
    static float s_adhesion_smooth = 24.0f;
    static char s_rename_buf[128] = "GT8PRO16.0.10.50.zip";
    static char s_modal_status[128] = "Ready";
    static float s_custom_modal_val = 0.68f;
    static bool s_custom_modal_chk = true;
    static int s_custom_modal_seg = 1;
    static bool s_custom_modal_open = true;
    static int s_nav_idx = 2;
    static bool s_show_float_navbar = false;
    static bool s_nav_show_badges = true;
    static int s_nav_badge_count = 3;
    static int s_nav_badge_max = 99;
    static int s_nav_badge_color = 0; // 0=Blue, 1=Coral, 2=Emerald
    static bool s_nav_dot_mode = false;
    static bool s_genie_min = false;
    static bool s_show_mac_window = false;
    bool req_open_reboot = false;
    bool req_open_rename = false;
    bool req_open_custom = false;
    ImVec2 req_modal_anchor_min(0.0f, 0.0f), req_modal_anchor_max(0.0f, 0.0f);
    bool req_has_modal_anchor = false;
    const char* mode_items[] = { "Studio", "Compact", "Minimal" };
    const char* usb_items[] = { "Perf", "Balanced", "Eco" };
    const char* side_items[] = { "Bottom", "Left", "Right", "Top" };
    const char* float_scope_items[] = { "Whole Window", "Whole Viewport", "Inner Stage" };
    const ImU32 badge_palette[] = { IM_COL32(48, 128, 252, 255), IM_COL32(236, 76, 72, 255), IM_COL32(28, 178, 114, 255) };
    ImGuiNavBarItem nav_items[4] = {
        ImGuiNavBarItem("Explore",   ImGuiNavIcon_Sparkles, 0),
        ImGuiNavBarItem("Projects",  ImGuiNavIcon_Folder,   s_nav_badge_count),
        ImGuiNavBarItem("Activity",  ImGuiNavIcon_Bell,     0),
        ImGuiNavBarItem("Prefs",     ImGuiNavIcon_Settings, 0)
    };
    nav_items[1].SetBadge(s_nav_dot_mode ? -1 : s_nav_badge_count, badge_palette[s_nav_badge_color], s_nav_badge_max).SetBadgeVisible(s_nav_show_badges);
    nav_items[2].SetBadge(0, badge_palette[1], 99, "NEW").SetBadgeVisible(s_nav_show_badges);
    nav_items[3].SetBadgeDot(badge_palette[2]).SetBadgeVisible(s_nav_show_badges);

    // Custom Title Bar Widgets right inside XQU FX Studio's title bar (including macOS Genie Minimize button!)
    const ImVec2 dock_min(GetMainViewport()->WorkPos.x + GetMainViewport()->WorkSize.x * 0.5f - 78.0f,
                          GetMainViewport()->WorkPos.y + GetMainViewport()->WorkSize.y - 44.0f);
    const ImVec2 dock_max(dock_min.x + 156.0f, dock_min.y + 34.0f);
    if (BeginTitleBar(ImGuiTitleBarAlign_Right))
    {
        if (SmallButton("Genie Min"))
        {
            s_genie_min = true;
            s_show_drawer = false;
            SetWindowGenieMinimized(GetCurrentWindow()->Name, true, dock_min, dock_max);
        }
        EndTitleBar();
    }
    if (s_genie_min && GetWindowAnimProgress(GetCurrentWindow()->Name) >= 0.98f)
    {
        // Restore chip docked cleanly at bottom center!
        End();
        SetNextWindowPos(dock_min, ImGuiCond_Always);
        SetNextWindowSize(dock_max - dock_min, ImGuiCond_Always);
        SetNextWindowGlass(true);
        PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(4.0f, 3.0f));
        Begin("##FxGenieDockChip", NULL, ImGuiWindowFlags_FloatingOverlay | ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoSavedSettings);
        if (Button("Restore Studio", ImVec2(-1, -1)))
        {
            s_genie_min = false;
            SetWindowGenieMinimized("XQU FX Studio (Glasense Glass, Curves & Warps)", false, dock_min, dock_max);
        }
        End();
        PopStyleVar();
        return;
    }

    if (BeginMenuBar())
    {
        if (BeginMenu("Theme"))
        {
            if (MenuItem("Glasense Dark (Soft Glass)"))  StyleColorsGlasenseDark();
            if (MenuItem("Glasense Light (Soft Glass)")) StyleColorsGlasenseLight();
            if (MenuItem("Classic Dark"))                StyleColorsDark();
            EndMenu();
        }
        if (BeginMenu("Anchor Menus"))
        {
            MenuItem("Expands from Menu Bar");
            MenuItem("Collapses back on Close");
            if (BeginMenu("Nested Submenu"))
            {
                MenuItem("Expands from Parent Row");
                MenuItem("Collapses back to Parent Row");
                EndMenu();
            }
            EndMenu();
        }
        EndMenuBar();
    }

    if (BeginTabBar("##FxDemoTabs", ImGuiTabBarFlags_FittingPolicyScroll))
    {
        //---------------------------------------------------------------------
        // Tab 1: Soft Glass, Continuous Corners & Motion Curves
        //---------------------------------------------------------------------
        if (BeginTabItem("Glass"))
        {
            if (Button("Glasense Dark"))  StyleColorsGlasenseDark();
            SameLine();
            if (Button("Glasense Light")) StyleColorsGlasenseLight();
            Separator();

            ToggleSwitch("Optical Liquid Glass (iOS 26 / Twin)", &style.GlassEnabled, ImGuiToggleFlags_AlignRight);
            SliderFloat("CornerSmoothing (G2 Squircle)", &style.CornerSmoothing, 0.0f, 1.0f, "%.2f");
            SliderFloat("GlassRefractionHeight (px)", &style.GlassRefractionHeight, 4.0f, 36.0f, "%.1f");
            SliderFloat("GlassRefractionAmount (px)", &style.GlassRefractionAmount, 0.0f, 64.0f, "%.1f");
            SliderFloat("GlassChromaticAberration (RGB)", &style.GlassChromaticAberration, 0.0f, 1.0f, "%.2f");
            SliderFloat("GlassBlurRadius (px)", &style.GlassBlurRadius, 0.0f, 24.0f, "%.1f");
            SliderFloat("GlassRimAlpha", &style.GlassRimAlpha, 0.0f, 1.0f, "%.2f");
            SliderFloat("GlassShadowSize", &style.GlassShadowSize, 0.0f, 40.0f, "%.1f");

            Separator();
            Checkbox("Smooth Window Drag", &style.SmoothWindowDrag); SameLine();
            Checkbox("Smooth Window Resize", &style.SmoothWindowResize);
            Checkbox("Smooth Sliders", &style.SmoothSliders); SameLine();
            Checkbox("Smooth Scroll", &style.SmoothScroll);
            ToggleSwitch("Touch Mode (Swipe Scroll + Inertia)", &style.TouchMode, ImGuiToggleFlags_AlignRight | ImGuiToggleFlags_AccentTheme);
            SliderFloat("Uniform ScrollWheelStep (px)", &style.ScrollWheelStep, 24.0f, 160.0f, "%.0f");
            Checkbox("Popup Exit (Back-to-Anchor)", &style.PopupExitAnimation);

            static bool show_floating_overlays = true;
            static int floating_clicks = 0;
            Checkbox("Show Floating Liquid-Glass Overlays (On Top of UI)", &show_floating_overlays);
            if (show_floating_overlays)
            {
                // Scrollable colorful cards passing right underneath our pinned Floating Liquid-Glass Bars!
                BeginChild("##GlassBackdropStage", ImVec2(0, 190), ImGuiChildFlags_None);
                {
                    ImDrawList* cdl = GetWindowDrawList();
                    Dummy(ImVec2(1, 36)); // Breathing room for floating top bar
                    for (int row = 0; row < 12; row++)
                    {
                        const ImVec2 rp = GetCursorScreenPos();
                        const float rw = ImMax(GetContentRegionAvail().x, 120.0f);
                        const float rh = 44.0f;
                        Dummy(ImVec2(rw, rh));
                        const ImU32 c0 = ColorConvertFloat4ToU32(ImVec4(0.18f + 0.14f * sinf(row * 0.9f), 0.35f + 0.28f * cosf(row * 0.7f), 0.78f + 0.18f * sinf(row * 1.1f), 0.92f));
                        const ImU32 c1 = ColorConvertFloat4ToU32(ImVec4(0.75f + 0.20f * cosf(row * 0.6f), 0.25f + 0.25f * sinf(row * 1.2f), 0.55f + 0.30f * cosf(row * 0.8f), 0.92f));
                        const int v0 = cdl->VtxBuffer.Size;
                        cdl->AddRectFilled(rp, rp + ImVec2(rw, rh), IM_COL32_WHITE, 14.0f);
                        cdl->ShadeVerticesGradient(v0, cdl->VtxBuffer.Size, ImDrawGradient::Linear(c0, c1, 0.2f));
                        char row_txt[96];
                        ImFormatString(row_txt, IM_COUNTOF(row_txt), "Scrollable Layer Card #%d  -  Watch Optical Refraction & RGB Dispersion!", row + 1);
                        cdl->AddText(rp + ImVec2(14.0f, 13.0f), IM_COL32(255, 255, 255, 245), row_txt);
                    }
                    Dummy(ImVec2(1, 52)); // Breathing room for floating bottom bar

                    // Floating Liquid-Glass Top Capsule pinned inside this scrollable stage!
                    if (BeginFloatingOverlay("StageTopBar", ImGuiFloatingAnchor_TopCenter, ImVec2(0, 8), ImVec2(0, 0),
                                             ImGuiFloatingFlags_LiquidGlass | ImGuiFloatingFlags_AutoResize | ImGuiFloatingFlags_PillShape | ImGuiFloatingFlags_ClipToHost))
                    {
                        Text("Floating Glass Top Bar  (Clicks: %d)", floating_clicks);
                        EndFloatingOverlay();
                    }
                    // Floating Liquid-Glass Draggable Bottom Action Bar pinned over the scrolling UI!
                    if (BeginFloatingOverlay("StageBottomBar", ImGuiFloatingAnchor_BottomCenter, ImVec2(0, 10), ImVec2(0, 0),
                                             ImGuiFloatingFlags_LiquidGlass | ImGuiFloatingFlags_Draggable | ImGuiFloatingFlags_AutoResize | ImGuiFloatingFlags_PillShape | ImGuiFloatingFlags_ClipToHost))
                    {
                        PushStyleColor(ImGuiCol_Button, ImVec4(1.0f, 1.0f, 1.0f, 0.06f));
                        PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(1.0f, 1.0f, 1.0f, 0.14f));
                        PushStyleColor(ImGuiCol_ButtonActive, ImVec4(1.0f, 1.0f, 1.0f, 0.24f));
                        PushStyleVar(ImGuiStyleVar_FrameRounding, 16.0f);
                        if (Button("Refract")) floating_clicks++;
                        SameLine();
                        if (Button("Dispersion")) floating_clicks++;
                        SameLine();
                        if (Button("Drag Me!")) floating_clicks++;
                        PopStyleVar();
                        PopStyleColor(3);
                        EndFloatingOverlay();
                    }
                }
                EndChild();
            }

            // Live visual comparison: G2 Continuous Curvature vs Circular Arc
            {
                const ImVec2 p = GetCursorScreenPos();
                const float avail_w = ImMax(GetContentRegionAvail().x, 220.0f);
                const float card_w = (avail_w - 12.0f) * 0.5f;
                const float card_h = 56.0f;
                Dummy(ImVec2(avail_w, card_h));
                ImDrawList* dl = GetWindowDrawList();
                const ImU32 card_col = GetColorU32(ImGuiCol_FrameBgHovered);
                const ImU32 border_col = GetColorU32(ImGuiCol_SliderGrab);
                dl->PathRectContinuous(p, p + ImVec2(card_w, card_h), 22.0f, style.CornerSmoothing);
                dl->PathFillConvex(card_col);
                dl->PathRectContinuous(p, p + ImVec2(card_w, card_h), 22.0f, style.CornerSmoothing);
                dl->PathStroke(border_col, 1.5f, ImDrawFlags_Closed);
                dl->AddText(p + ImVec2(14.0f, 19.0f), GetColorU32(ImGuiCol_Text), "G2 Continuous Squircle");

                const ImVec2 p2(p.x + card_w + 12.0f, p.y);
                dl->PathRectContinuous(p2, p2 + ImVec2(card_w, card_h), 22.0f, 0.0f);
                dl->PathFillConvex(card_col);
                dl->PathRectContinuous(p2, p2 + ImVec2(card_w, card_h), 22.0f, 0.0f);
                dl->PathStroke(GetColorU32(ImGuiCol_TextDisabled), 1.5f, ImDrawFlags_Closed);
                dl->AddText(p2 + ImVec2(14.0f, 19.0f), GetColorU32(ImGuiCol_TextDisabled), "Classic Circular Arc");
            }

            static int combo_idx = 0;
            const char* combo_items[] = { "Expands From Anchor", "Collapses Back To Anchor", "Auto-Flips Near Edges", "Continuous Squircle Glass" };
            Combo("Anchor Combo", &combo_idx, combo_items, IM_COUNTOF(combo_items));

            if (Button("Open Anchored Popover", ImVec2(0, ImMax(GetFrameHeight() + 6.0f * FxGetUiScale(), 38.0f * FxGetUiScale()))))
                OpenPopup("AnchoredPopover");
            if (BeginPopup("AnchoredPopover"))
            {
                Text("Grows from the button and shrinks back into it!");
                static float pop_slider = 0.5f;
                SliderFloat("Smooth Slider", &pop_slider, 0.0f, 1.0f);
                if (Button("Close Back To Button", ImVec2(180, 0)))
                    CloseCurrentPopup();
                EndPopup();
            }

            EndTabItem();
        }

        //---------------------------------------------------------------------
        // Tab 2: Liquid Touch Feedback & Physical Springs
        //---------------------------------------------------------------------
        if (BeginTabItem("Liquid"))
        {
            TextDisabled("iOS 26 / Twin Capsule Toggle Switch (Click or Scrub-Drag!):");
            static bool s_tg_wifi = true;
            static bool s_tg_bt = false;
            static bool s_tg_glass = true;
            static bool s_tg_dnd = true;
            ToggleSwitch("Wi-Fi", &s_tg_wifi, ImGuiToggleFlags_AlignRight);
            ToggleSwitch("Bluetooth", &s_tg_bt, ImGuiToggleFlags_AlignRight);
            ToggleSwitch("Optical Liquid Glass (Theme Accent)", &s_tg_glass, ImGuiToggleFlags_AlignRight | ImGuiToggleFlags_AccentTheme);
            ToggleSwitch("Focus Mode (Custom Violet)", &s_tg_dnd, ImGuiToggleFlags_AlignRight, ImVec2(0, 0), IM_COL32(142, 81, 255, 255));
            Toggle("Compact Left Label", &s_tg_wifi, ImGuiToggleFlags_LabelLeft);
            SameLine(0.0f, 16.0f * FxGetUiScale());
            Toggle("Compact Right Label", &s_tg_bt);

            Separator();
            TextWrapped("Press and drag any widget below: it swells, stretches toward your pointer with tanh damping, glows softly, and springs back on release.");
            Separator();

            SliderFloat("LiquidSwell (px)", &style.LiquidSwell, 0.0f, 12.0f, "%.1f");
            SliderFloat("LiquidStretch (px)", &style.LiquidStretch, 0.0f, 16.0f, "%.1f");
            SliderFloat("LiquidGlowAlpha", &style.LiquidGlowAlpha, 0.0f, 0.40f, "%.2f");
            SliderFloat("ColorTransitionTime (s)", &style.ColorTransitionTime, 0.0f, 0.50f, "%.2f");

            Spacing();
            if (Button("Press & Drag Me!", ImVec2(0, ImMax(GetFrameHeight() + 10.0f * FxGetUiScale(), 44.0f * FxGetUiScale())))) {}

            Separator();
            static int preset = 2;
            static bool spring_toggle = false;
            const char* preset_names[] = { "Smooth", "Crisp", "Snappy", "Bouncy" };
            Combo("Spring Preset", &preset, preset_names, IM_COUNTOF(preset_names));
            const ImGuiSpring sp = (preset == 0) ? ImGuiSpring::Smooth()
                                 : (preset == 1) ? ImGuiSpring::Crisp()
                                 : (preset == 2) ? ImGuiSpring::Snappy()
                                 : ImGuiSpring::Bouncy();

            const ImGuiID anim_id = GetID("spring_ball");
            if (Button("Toggle Target"))
                spring_toggle = !spring_toggle;
            SameLine();
            if (Button("Jelly Kick!"))
                AnimKick(anim_id, ImVec4(spring_toggle ? -6.0f : 6.0f, 0, 0, 0));

            const float progress = AnimSpring(anim_id, spring_toggle ? 1.0f : 0.0f, sp);
            const ImVec2 track_pos = GetCursorScreenPos();
            const float track_w = ImMax(GetContentRegionAvail().x, 120.0f);
            const float track_h = 34.0f;
            Dummy(ImVec2(track_w, track_h));
            ImDrawList* dl = GetWindowDrawList();
            dl->AddGlassRect(track_pos, track_pos + ImVec2(track_w, track_h), IM_COL32(36, 40, 50, 220), track_h * 0.5f, 0.25f, 0.06f);
            const float ball_x = track_pos.x + 17.0f + (track_w - 34.0f) * progress;
            const float ball_y = track_pos.y + track_h * 0.5f;
            dl->AddCircleFilled(ImVec2(ball_x, ball_y), 13.0f, AnimSpringColor(GetID("spring_col"), spring_toggle ? IM_COL32(43, 127, 255, 255) : IM_COL32(255, 100, 165, 255), sp));

            EndTabItem();
        }

        //---------------------------------------------------------------------
        // Tab 3: Text FX (Oblique/Italic, Gradient, Animations, Warps)
        //---------------------------------------------------------------------
        if (BeginTabItem("Text FX"))
        {
            static float skew = 0.24f;
            static float grad_angle_deg = 0.0f;
            static bool rainbow_grad = true;
            static bool outline_on = true;
            static bool shadow_on = true;
            static int text_anim = ImDrawTextAnim_Wave;
            static int text_warp = ImDrawWarpType_None;
            static float reveal_start = 0.0f;

            SliderFloat("Italic / Oblique Skew", &skew, -0.5f, 0.5f, "%.2f");
            SliderFloat("Gradient Angle (deg)", &grad_angle_deg, 0.0f, 360.0f, "%.0f");
            Checkbox("Rainbow Gradient", &rainbow_grad); SameLine();
            Checkbox("Outline", &outline_on); SameLine();
            Checkbox("Shadow", &shadow_on);

            const char* anim_names[] = { "None", "Wave", "Bounce", "Swing", "Pulse", "Shake", "Arc", "Reveal", "Typewriter", "Custom Callback" };
            if (Combo("Text Animation", &text_anim, anim_names, IM_COUNTOF(anim_names)))
                reveal_start = time;
            if (text_anim == ImDrawTextAnim_Reveal || text_anim == ImDrawTextAnim_Typewriter)
            {
                SameLine();
                if (Button("Replay"))
                    reveal_start = time;
            }

            const char* warp_names[] = { "None", "Wave", "Bulge", "Twist", "Bend", "Tilt", "Ripple" };
            Combo("Text Warp", &text_warp, warp_names, IM_COUNTOF(warp_names));

            Separator();

            ImDrawTextFx tfx;
            tfx.Skew = skew;
            const float angle_rad = grad_angle_deg * (IM_PI / 180.0f);
            if (rainbow_grad)
                tfx.Gradient = ImDrawGradient::Rainbow(-time * 0.25f, angle_rad);
            else
                tfx.Gradient = ImDrawGradient::Linear3(IM_COL32(70, 210, 255, 255), IM_COL32(190, 110, 255, 255), IM_COL32(255, 110, 160, 255), angle_rad);
            if (outline_on) { tfx.OutlineCol = IM_COL32(15, 18, 28, 230); tfx.OutlineSize = 1.5f; }
            if (shadow_on)  { tfx.ShadowCol = IM_COL32(0, 0, 0, 130); tfx.ShadowOffset = ImVec2(2.0f, 3.0f); }

            if (text_anim < ImDrawTextAnim_Typewriter + 1)
            {
                tfx.Anim = text_anim;
                tfx.AnimTime = (text_anim == ImDrawTextAnim_Reveal || text_anim == ImDrawTextAnim_Typewriter) ? (time - reveal_start) : time;
                if (text_anim == ImDrawTextAnim_Typewriter)
                    tfx.AnimSpeed = 14.0f;
            }
            else
            {
                tfx.AnimTime = time;
                tfx.GlyphCallback = FxDemoCustomGlyphCallback;
            }

            if (text_warp == ImDrawWarpType_Wave)
                tfx.Warp = ImDrawWarp::Wave(ImVec2(0.0f, 5.0f), ImVec2(90.0f, 0.0f), time * 4.0f);
            else if (text_warp == ImDrawWarpType_Bulge)
                tfx.Warp = ImDrawWarp::Bulge(ImVec2(0, 0), 120.0f, 0.65f);
            else if (text_warp == ImDrawWarpType_Twist)
                tfx.Warp = ImDrawWarp::Twist(ImVec2(0, 0), 140.0f, sinf(time * 2.0f) * 0.7f);
            else if (text_warp == ImDrawWarpType_Bend)
                tfx.Warp = ImDrawWarp::Bend(ImVec2(0, 0), 260.0f);
            else if (text_warp == ImDrawWarpType_Tilt)
                tfx.Warp = ImDrawWarp::Tilt(ImVec2(0, 0), 0.25f * sinf(time * 2.0f), 0.35f * cosf(time * 1.7f), 450.0f);
            else if (text_warp == ImDrawWarpType_Ripple)
                tfx.Warp = ImDrawWarp::Ripple(ImVec2(0, 0), 4.0f, 28.0f, time * 5.0f, 160.0f);

            PushFont(NULL, GetFontSize() * 1.5f);
            PushTextFx(tfx);
            Text("Silky Fluid Typography & Gradient Printing!");
            Dummy(ImVec2(0.0f, 4.0f));
            Button("Button With Oblique Gradient Text", ImVec2(0, 0));
            PopTextFx();
            PopFont();

            EndTabItem();
        }

        //---------------------------------------------------------------------
        // Tab 4: Full-Widget Warps & Transforms
        //---------------------------------------------------------------------
        if (BeginTabItem("Warps"))
        {
            static int scope_warp = ImDrawWarpType_Wave;
            static float warp_strength = 1.0f;
            static bool apply_gradient = false;
            static float item_slider = 0.62f;
            static bool item_check = true;
            static char item_buf[64] = "Warped InputText!";

            const char* warp_names[] = { "None", "Wave (Flag)", "Bulge (Follow Mouse)", "Twist", "Bend (Arc)", "3D Card Tilt", "Ripple" };
            Combo("Scope Warp Mode", &scope_warp, warp_names, IM_COUNTOF(warp_names));
            SliderFloat("Warp Strength", &warp_strength, 0.0f, 2.0f, "%.2f");
            Checkbox("Overlay Gradient", &apply_gradient);

            Separator();

            const ImVec2 panel_pos = GetCursorScreenPos();
            const ImVec2 panel_center = panel_pos + ImVec2(GetContentRegionAvail().x * 0.5f, 110.0f);

            ImDrawFx fx;
            if (apply_gradient)
            {
                fx.Gradient = ImDrawGradient::Linear(IM_COL32(120, 210, 255, 255), IM_COL32(255, 130, 210, 255), 0.4f);
                fx.Gradient.Flags |= ImDrawGradientFlags_Multiply;
            }
            if (scope_warp == ImDrawWarpType_Wave)
                fx.Warp = ImDrawWarp::Wave(ImVec2(0.0f, 6.0f * warp_strength), ImVec2(140.0f, 0.0f), time * 3.5f);
            else if (scope_warp == ImDrawWarpType_Bulge)
                fx.Warp = ImDrawWarp::Bulge(GetIO().MousePos, 110.0f, 0.6f * warp_strength);
            else if (scope_warp == ImDrawWarpType_Twist)
                fx.Warp = ImDrawWarp::Twist(panel_center, 150.0f, 0.55f * warp_strength * sinf(time * 2.0f));
            else if (scope_warp == ImDrawWarpType_Bend)
                fx.Warp = ImDrawWarp::Bend(panel_center, 420.0f / ImMax(warp_strength, 0.1f));
            else if (scope_warp == ImDrawWarpType_Tilt)
            {
                const ImVec2 rel = (GetIO().MousePos - panel_center) / ImVec2(220.0f, 140.0f);
                const float rx = ImClamp(-rel.y, -1.0f, 1.0f) * 0.35f * warp_strength;
                const float ry = ImClamp(rel.x, -1.0f, 1.0f) * 0.35f * warp_strength;
                fx.Warp = ImDrawWarp::Tilt(panel_center, rx, ry, 520.0f);
            }
            else if (scope_warp == ImDrawWarpType_Ripple)
                fx.Warp = ImDrawWarp::Ripple(panel_center, 5.0f * warp_strength, 36.0f, time * 5.0f, 200.0f);

            PushFx(fx);
            Button("Warped Button", ImVec2(0, ImMax(GetFrameHeight() + 4.0f * FxGetUiScale(), 36.0f * FxGetUiScale())));
            SameLine();
            Checkbox("Warped Checkbox", &item_check);
            SliderFloat("Warped Slider", &item_slider, 0.0f, 1.0f);
            InputText("Warped Input", item_buf, IM_COUNTOF(item_buf));
            ProgressBar(0.5f + 0.4f * sinf(time * 1.5f), ImVec2(-1, 0), "Warped ProgressBar");
            PopFx();

            EndTabItem();
        }

        //---------------------------------------------------------------------
        // Tab 5: Modals, Segmented Radio, Whole-Window Floating & Drawer
        //---------------------------------------------------------------------
        if (BeginTabItem("Modals & Nav"))
        {
            const float u = FxGetUiScale();
            const float modal_btn_h = ImMax(GetFrameHeight() + 2.0f * u, 32.0f * u);
            TextDisabled("iOS 26 / Twin Optical Liquid Glass Default Modals (Trigger-Anchor Open/Close!):");
            if (Button("Reboot? Modal", ImVec2(0, modal_btn_h)))
            {
                req_open_reboot = true;
                req_modal_anchor_min = GetItemRectMin();
                req_modal_anchor_max = GetItemRectMax();
                req_has_modal_anchor = true;
            }
            SameLine(0.0f, 8.0f * u);
            if (Button("Rename Modal", ImVec2(0, modal_btn_h)))
            {
                req_open_rename = true;
                req_modal_anchor_min = GetItemRectMin();
                req_modal_anchor_max = GetItemRectMax();
                req_has_modal_anchor = true;
            }
            SameLine(0.0f, 8.0f * u);
            if (Button("Custom Modal", ImVec2(0, modal_btn_h)))
            {
                req_open_custom = true;
                req_modal_anchor_min = GetItemRectMin();
                req_modal_anchor_max = GetItemRectMax();
                req_has_modal_anchor = true;
            }
            TextDisabled("Last modal action: %s", s_modal_status);

            Separator();
            TextDisabled("Configurable Slider Layout (Label Above / Value Position):");
            static float s_cfg_sl = 0.62f;
            static int s_lbl_pos = ImGuiSliderLabelPos_Above;
            static int s_val_pos = ImGuiSliderValuePos_TopRight;
            const char* lp_names[] = { "Right", "Above", "Hidden" };
            const char* vp_names[] = { "Popover", "TopRight", "Right", "Below", "None" };
            SegmentedRadio("##SlLblPos", &s_lbl_pos, lp_names, IM_COUNTOF(lp_names));
            SegmentedRadio("##SlValPos", &s_val_pos, vp_names, IM_COUNTOF(vp_names));
            SetNextSliderLayout((ImGuiSliderLabelPos)s_lbl_pos, (ImGuiSliderValuePos)s_val_pos);
            if (s_lbl_pos == ImGuiSliderLabelPos_Above || s_lbl_pos == ImGuiSliderLabelPos_None)
                SetNextItemWidth(-1.0f);
            SliderFloat("Optical Refraction Strength", &s_cfg_sl, 0.0f, 1.0f, "%.2f");

            Separator();
            TextDisabled("Optical Liquid Glass Navigation Bar (Configurable Badges + Generous Padding):");
            NavBar("##DemoNavBarInline", &s_nav_idx, nav_items, IM_COUNTOF(nav_items));
            Checkbox("Show Badges", &s_nav_show_badges); SameLine();
            Checkbox("Dot Mode", &s_nav_dot_mode); SameLine();
            Checkbox("Float Bar", &s_show_float_navbar);
            SetNextItemWidth(160.0f);
            SliderInt("Count##NavBC", &s_nav_badge_count, 0, 140); SameLine();
            const char* bcols[] = { "Blue", "Coral", "Emerald" };
            SetNextItemWidth(100.0f);
            Combo("Color##NavBCol", &s_nav_badge_color, bcols, IM_COUNTOF(bcols));
            TextDisabled("Active Tab: %s  (Drag across tabs to watch exact contour color split!)", nav_items[s_nav_idx].Label);

            Separator();
            TextDisabled("Floating Controls Target (Default: Whole Window, NOT trapped in a child box!):");
            Checkbox("Show Floating '+' FAB & Fused Glass Pill Bar", &s_show_float_widgets);
            SegmentedRadio("##DemoFloatScope", &s_float_scope, float_scope_items, IM_COUNTOF(float_scope_items));
            TextDisabled("Floating clicks: FAB=%d, Pills=%d  (Scroll or drag this window to test 0-lag tracking!)", s_fab_clicks, s_pill_clicks);

            Separator();
            TextDisabled("iOS 26 Capsule Toggle Switch (Click or Horizontal Scrub-Drag):");
            static bool s_nav_tg_on = true, s_nav_tg_off = false, s_nav_tg_blue = true;
            ToggleSwitch("Wi-Fi (iOS Green)", &s_nav_tg_on, ImGuiToggleFlags_AlignRight);
            ToggleSwitch("Airplane Mode", &s_nav_tg_off, ImGuiToggleFlags_AlignRight);
            ToggleSwitch("Liquid Optics (Accent Blue)", &s_nav_tg_blue, ImGuiToggleFlags_AlignRight | ImGuiToggleFlags_AccentTheme);

            Separator();
            TextDisabled("Segmented Pill Radio (Click or Scrub-Drag!):");
            SegmentedRadio("##DemoModeSeg", &s_mode_idx, mode_items, IM_COUNTOF(mode_items));
            SegmentedRadio("##DemoUsbSeg", &s_usb_idx, usb_items, IM_COUNTOF(usb_items));
            Text("Classic RadioButton preserved:"); SameLine();
            RadioButton("Opt A", &s_classic_radio, 0); SameLine();
            RadioButton("Opt B", &s_classic_radio, 1);

            Separator();
            TextDisabled("Core Drawer (Frosted Gradient Blur Header + Swipe-to-Dismiss):");
            SegmentedRadio("##DemoDrawerSide", &s_drawer_side, side_items, IM_COUNTOF(side_items));
            SliderFloat("Drawer Size Ratio", &GetStyle().DrawerDefaultExtentRatio, 0.25f, 0.95f, "%.2f");
            if (Button(s_show_drawer ? "Close Drawer" : "Open Frosted Gradient Drawer", ImVec2(-1, ImMax(GetFrameHeight() + 6.0f * u, 36.0f * u))))
                s_show_drawer = !s_show_drawer;
            Checkbox("Show macOS-Style Demo Window (Traffic Lights + Genie)", &s_show_mac_window);

            Separator();
            TextDisabled("Core Liquid Adhesion / Metaball Fusion (Drag Pills or Peel Cancel!):");
            static char search_buf[128] = "";
            static bool cancel_peeled = true;
            static float adhesion_gap = 8.0f;
            const float peel_t = AnimSpring(GetID("##AdhesionPeel"), cancel_peeled ? 1.0f : 0.0f, ImGuiSpring(260.0f, 0.72f));
            const float cur_gap = ImLerp(-34.0f * u, adhesion_gap * u, peel_t);
            const float avail_w = GetContentRegionAvail().x;
            const float cancel_w = ImMax(CalcTextSize("Cancel").x + 28.0f * u, 78.0f * u);
            const float search_w = ImMax(avail_w - (cancel_w + ImMax(cur_gap, 0.0f)) * FxClamp01(peel_t), 120.0f * u);

            PushStyleVar(ImGuiStyleVar_FrameRounding, 20.0f * u);
            PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(14.0f * u, 10.0f * u));
            BeginLiquidAdhesion(s_adhesion_smooth * u, ImGuiLiquidAdhesionFlags_SolidSurface | ImGuiLiquidAdhesionFlags_AutoCapture);
            SetNextItemWidth(search_w);
            if (InputTextWithHint("##DemoAdhesionSearch", "Search settings...", search_buf, IM_COUNTOF(search_buf)))
                cancel_peeled = true;
            if (IsItemActive())
                cancel_peeled = true;
            if (peel_t > 0.05f)
            {
                SameLine(0.0f, cur_gap);
                if (Button("Cancel", ImVec2(cancel_w, GetFrameHeight())))
                {
                    search_buf[0] = '\0';
                    cancel_peeled = !cancel_peeled;
                }
            }
            EndLiquidAdhesion();
            PopStyleVar(2);

            SetNextItemWidth(avail_w * 0.48f);
            SliderFloat("Gap##AdhGap", &adhesion_gap, 2.0f, 26.0f, "%.1f px");
            SameLine();
            SetNextItemWidth(avail_w * 0.34f);
            SliderFloat("Smooth##AdhSm", &s_adhesion_smooth, 0.0f, 36.0f, "%.0f");
            if (Button(cancel_peeled ? "Merge Cancel Into Search Bar" : "Peel Cancel Out (Liquid Neck!)", ImVec2(-1, ImMax(GetFrameHeight() + 4.0f * u, 30.0f * u))))
                cancel_peeled = !cancel_peeled;

            if (s_show_float_widgets && s_float_scope == 2)
            {
                Separator();
                TextDisabled("Inner Scrollable Child Stage Floating:");
                BeginChild("##DemoFloatStage", ImVec2(0, 175.0f * u), ImGuiChildFlags_Borders);
                for (int i = 0; i < 18; i++)
                    Text("Scrollable stage item #%02d - clicks/wheel pass through gaps! (FAB=%d, Pills=%d)", i + 1, s_fab_clicks, s_pill_clicks);
                if (FloatingCircleButton("+", ImGuiFloatingAnchor_BottomRight, ImVec2(14.0f * u, 14.0f * u), 48.0f * u, IM_COL32(236, 176, 12, 255)))
                    s_fab_clicks++;
                if (BeginFloating("DemoPillRow", ImGuiFloatingAnchor_BottomLeft, ImVec2(14.0f * u, 14.0f * u), ImGuiFloatingFlags_Frameless | ImGuiFloatingFlags_LiquidGlass))
                {
                    BeginLiquidAdhesion(s_adhesion_smooth * u, ImGuiLiquidAdhesionFlags_LiquidGlass);
                    if (FloatingPillButton("Copy", ImVec2(0, 0), false))  s_pill_clicks++;
                    SameLine(0.0f, 10.0f * u);
                    if (FloatingPillButton("Save", ImVec2(0, 0), false))  s_pill_clicks++;
                    SameLine(0.0f, 10.0f * u);
                    if (FloatingPillButton("Share", ImVec2(0, 0), true))  s_pill_clicks++;
                    EndLiquidAdhesion();
                    EndFloating();
                }
                EndChild();
            }

            Separator();
            TextDisabled("Core Collapsing Large Title API (Scroll Inside Card!):");
            static int s_lt_align = 0;
            static int s_lt_style = 0;
            static int s_lt_act_clicks = 0;
            const char* lt_aligns[] = { "Center", "Left" };
            const char* lt_styles[] = { "Progressive Blur", "Liquid Glass Pill" };
            SegmentedRadio("##DemoLTAlign", &s_lt_align, lt_aligns, 2);
            SegmentedRadio("##DemoLTStyle", &s_lt_style, lt_styles, 2);
            BeginChild("##DemoLargeTitleCard", ImVec2(0, 210.0f * u), ImGuiChildFlags_Borders);
            {
                ImGuiLargeTitleSpec lts;
                lts.Flags = (s_lt_align == 0 ? ImGuiLargeTitleFlags_CenterCollapsed : ImGuiLargeTitleFlags_LeftCollapsed)
                          | (s_lt_style == 0 ? ImGuiLargeTitleFlags_ProgressiveBlur : ImGuiLargeTitleFlags_LiquidGlassPill)
                          | ImGuiLargeTitleFlags_ShowDivider | ImGuiLargeTitleFlags_OverscrollStretch | ImGuiLargeTitleFlags_ClickToScrollTop;
                if (BeginCollapsingLargeTitle("Display & Optics", "Scroll down to collapse smoothly (tap bar -> top)", &lts))
                {
                    if (SmallButton("Action"))
                        s_lt_act_clicks++;
                    EndCollapsingLargeTitle();
                }
                const float lt_t = GetLargeTitleCollapseProgress();
                TextDisabled("Collapse progress: %.0f%% | Pinned action clicks: %d", lt_t * 100.0f, s_lt_act_clicks);
                for (int i = 0; i < 16; i++)
                {
                    char row_lbl[64];
                    ImFormatString(row_lbl, IM_COUNTOF(row_lbl), "Setting Row #%02d  (Scrolls under frosted header)", i + 1);
                    Button(row_lbl, ImVec2(-1, 30.0f * u));
                }
            }
            EndChild();

            EndTabItem();
        }

        EndTabBar();
    }

    // Whole-Window / Whole-Viewport Floating Controls (pinned over the ENTIRE XQU FX Studio window by default!)
    const float fu = FxGetUiScale();
    if (s_show_float_navbar)
    {
        Dummy(ImVec2(0.0f, 88.0f * fu));
        const ImGuiFloatingFlags nav_scope = (s_float_scope == 1) ? ImGuiFloatingFlags_Viewport : ImGuiFloatingFlags_RootWindow;
        FloatingNavBar("StudioNavBar", &s_nav_idx, nav_items, IM_COUNTOF(nav_items), ImGuiFloatingAnchor_BottomCenter, ImVec2(0.0f, 14.0f * fu), nav_scope);
    }
    else if (s_show_float_widgets && s_float_scope != 2)
    {
        Dummy(ImVec2(0.0f, 74.0f * fu)); // Breathing room so scrolled bottom widgets clear the floating bar
        const ImGuiFloatingFlags scope_flags = (s_float_scope == 1) ? ImGuiFloatingFlags_Viewport : ImGuiFloatingFlags_RootWindow;
        if (FloatingCircleButton("+", ImGuiFloatingAnchor_BottomRight, ImVec2(18.0f * fu, 18.0f * fu), 52.0f * fu, IM_COL32(236, 176, 12, 255), ImGuiFloatingFlags_Frameless | scope_flags))
            s_fab_clicks++;
        if (BeginFloating("StudioPillRow", ImGuiFloatingAnchor_BottomLeft, ImVec2(18.0f * fu, 18.0f * fu), ImGuiFloatingFlags_Frameless | ImGuiFloatingFlags_LiquidGlass | scope_flags))
        {
            BeginLiquidAdhesion(s_adhesion_smooth * fu, ImGuiLiquidAdhesionFlags_LiquidGlass);
            if (FloatingPillButton("Copy", ImVec2(0, 0), false))  s_pill_clicks++;
            SameLine(0.0f, 10.0f * fu);
            if (FloatingPillButton("Save", ImVec2(0, 0), false))  s_pill_clicks++;
            SameLine(0.0f, 10.0f * fu);
            if (FloatingPillButton("Share", ImVec2(0, 0), true))  s_pill_clicks++;
            EndLiquidAdhesion();
            EndFloating();
        }
    }

    // Open requested Modals in the EXACT same ID scope as BeginPopupModal() (outside BeginTabBar!)
    // Bind exact trigger button anchor rect so modals expand FROM the clicked button & collapse BACK into it!
    if (req_open_reboot)
    {
        if (req_has_modal_anchor) SetNextPopupAnchor(req_modal_anchor_min, req_modal_anchor_max);
        OpenPopup("Reboot?##FxDemoReboot");
    }
    if (req_open_rename)
    {
        if (req_has_modal_anchor) SetNextPopupAnchor(req_modal_anchor_min, req_modal_anchor_max);
        OpenPopup("Rename##FxDemoRename");
    }
    if (req_open_custom)
    {
        s_custom_modal_open = true;
        if (req_has_modal_anchor) SetNextPopupAnchor(req_modal_anchor_min, req_modal_anchor_max);
        OpenPopup("Custom Dialog##FxDemoCustom");
    }

    // Host Drawer (strictly renders on Tier 2 above Whole-Window floating controls, and restores touchability on close!)
    if (BeginDrawer("Settings Drawer", &s_show_drawer, s_drawer_side, 0.0f, ImGuiDrawerFlags_Default | ImGuiDrawerFlags_HostWindow))
    {
        TextDisabled("Runtime Mode");
        SegmentedRadio("##DrawerMode", &s_mode_idx, mode_items, IM_COUNTOF(mode_items));
        SegmentedRadio("##DrawerUsb", &s_usb_idx, usb_items, IM_COUNTOF(usb_items));
        Separator();
        for (int r = 0; r < 18; r++)
            Text("Scroll up to watch items glide behind the frosted gradient header! (#%02d)", r + 1);
        if (BeginFloating("DrawerActionBar", ImGuiFloatingAnchor_BottomCenter, ImVec2(0, 14.0f * fu), ImGuiFloatingFlags_Frameless | ImGuiFloatingFlags_LiquidGlass))
        {
            BeginLiquidAdhesion(s_adhesion_smooth * fu, ImGuiLiquidAdhesionFlags_LiquidGlass);
            FloatingPillButton("Copy", ImVec2(0, 0), false);
            SameLine(0.0f, 12.0f * fu);
            FloatingPillButton("Save", ImVec2(0, 0), false);
            SameLine(0.0f, 12.0f * fu);
            FloatingPillButton("Share", ImVec2(0, 0), true);
            EndLiquidAdhesion();
            EndFloating();
        }
        EndDrawer();
    }

    // 1. Archive Project Confirmation Modal (Destructive Red + Liquid Glass Cancel)
    SetNextModalHeader("Move current workspace snapshot to archive.", ImGuiModalIcon_Trash);
    if (BeginPopupModal("Reboot?##FxDemoReboot", NULL, ImGuiWindowFlags_AlwaysAutoResize))
    {
        if (ModalButton("Archive", ImGuiModalButtonStyle_Destructive))
        {
            ImStrncpy(s_modal_status, "Archived workspace", IM_COUNTOF(s_modal_status));
            CloseCurrentPopup();
        }
        if (ModalButton("Cancel", ImGuiModalButtonStyle_Secondary))
        {
            ImStrncpy(s_modal_status, "Cancelled: Archive", IM_COUNTOF(s_modal_status));
            CloseCurrentPopup();
        }
        EndPopup();
    }

    // 2. Rename Input Modal (Wrapped Path Subtitle + Custom InputText + Primary Blue + Liquid Glass Cancel)
    SetNextModalHeader("/workspace/builds/xqu-studio-v2.bundle");
    if (BeginPopupModal("Rename##FxDemoRename", NULL, ImGuiWindowFlags_AlwaysAutoResize))
    {
        ModalInputText("##RenameInput", s_rename_buf, IM_COUNTOF(s_rename_buf), "Enter new filename...");
        Dummy(ImVec2(0.0f, 4.0f));
        if (ModalButton("Confirm", ImGuiModalButtonStyle_Primary))
        {
            ImFormatString(s_modal_status, IM_COUNTOF(s_modal_status), "Renamed -> %s", s_rename_buf);
            CloseCurrentPopup();
        }
        if (ModalButton("Cancel", ImGuiModalButtonStyle_Secondary))
        {
            ImStrncpy(s_modal_status, "Cancelled: Rename", IM_COUNTOF(s_modal_status));
            CloseCurrentPopup();
        }
        EndPopup();
    }

    // 3. Custom-Content Modal (Arbitrary widgets inside default BeginPopupModal + spherical close orb)
    SetNextModalHeader("Put ANY ImGui widgets inside BeginPopupModal().", ImGuiModalIcon_Info);
    if (BeginPopupModal("Custom Dialog##FxDemoCustom", &s_custom_modal_open, ImGuiWindowFlags_AlwaysAutoResize))
    {
        const char* opts[] = { "Fast", "Balanced", "Quality" };
        SegmentedRadio("##CustomModalSeg", &s_custom_modal_seg, opts, IM_COUNTOF(opts));
        SetNextItemWidth(-1.0f);
        SliderFloat("##CustomModalSl", &s_custom_modal_val, 0.0f, 1.0f, "%.2f");
        Checkbox("Enable Optical Dispersion", &s_custom_modal_chk);
        ProgressBar(s_custom_modal_val, ImVec2(-1.0f, 20.0f));
        Dummy(ImVec2(0.0f, 4.0f));
        if (ModalButton("Apply Changes", ImGuiModalButtonStyle_Primary))
        {
            ImFormatString(s_modal_status, IM_COUNTOF(s_modal_status), "Applied (%s, %.2f)", opts[s_custom_modal_seg], s_custom_modal_val);
            CloseCurrentPopup();
        }
        if (ModalButton("Cancel", ImGuiModalButtonStyle_Secondary))
        {
            ImStrncpy(s_modal_status, "Cancelled: Custom Dialog", IM_COUNTOF(s_modal_status));
            CloseCurrentPopup();
        }
        EndPopup();
    }

    End();

    // Live macOS-style window demo (left traffic lights: red Close, yellow Genie Minimize, green Zoom/Restore)
    if (s_show_mac_window)
    {
        SetNextWindowPos(ImVec2(GetMainViewport()->WorkPos.x + 120.0f, GetMainViewport()->WorkPos.y + 90.0f), ImGuiCond_FirstUseEver);
        SetNextWindowSize(ImVec2(480.0f, 340.0f), ImGuiCond_FirstUseEver);
        if (BeginMacWindow("Macintosh HD - XQU Studio", &s_show_mac_window))
        {
            static int mac_seg = 1;
            const char* mac_segs[] = { "Icons", "List", "Gallery" };
            TextDisabled("macOS Window Chrome: Red Close | Yellow Genie Min | Green Zoom");
            SegmentedRadio("##MacViewSeg", &mac_seg, mac_segs, 3);
            Separator();
            Text("Drag window smoothly, hover traffic lights to reveal glyphs,");
            Text("or click the yellow dot to pour straight into the Dock.");
            EndMacWindow();
        }
    }
}

#endif // #ifndef IMGUI_DISABLE
