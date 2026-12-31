// dear imgui: Renderer Backend for DirectX11
// This needs to be used along with a Platform Backend (e.g. Win32)

// Implemented features:
//  [X] Renderer: User texture binding. Use 'ID3D11ShaderResourceView*' as a texture identifier. Read the FAQ about ImTextureID/ImTextureRef!
//  [X] Renderer: Large meshes support (64k+ vertices) even with 16-bit indices (ImGuiBackendFlags_RendererHasVtxOffset).
//  [X] Renderer: Texture update support for the dynamic font atlas (ImGuiBackendFlags_RendererHasTextures).
//  [X] Renderer: Expose selected render state for draw callbacks to use. Access with ImGui_ImplDX11_GetRenderState().

// You can use unmodified imgui_impl_* files in your project. See the examples/ folder for examples of using this.
// Prefer including the entire imgui/ repository into your project (either as a copy or as a submodule), and only build the backends you need.
// Learn about Dear ImGui:
// - FAQ                  https://dearimgui.com/faq
// - Getting Started      https://dearimgui.com/getting-started
// - Documentation        https://dearimgui.com/docs (same as your local docs/ folder).
// - Introduction, links and more at the top of imgui.cpp

// CHANGELOG
// (minor and older changes stripped away, please see git history for details)
//  2026-04-23: DirectX11: Added support for standard draw callbacks (in platform_io): DrawCallback_ResetRenderState, DrawCallback_SetSamplerLinear, DrawCallback_SetSamplerNearest. Obsoleting samplers from ImGui_ImplDX11_RenderState. (#9378)
//  2026-01-19: DirectX11: Added 'SamplerNearest' in ImGui_ImplDX11_RenderState. Renamed 'SamplerDefault' to 'SamplerLinear'.
//  2025-09-18: Call platform_io.ClearRendererHandlers() on shutdown.
//  2025-06-11: DirectX11: Added support for ImGuiBackendFlags_RendererHasTextures, for dynamic font atlas.
//  2025-05-07: DirectX11: Honor draw_data->FramebufferScale to allow for custom backends and experiment using it (consistently with other renderer backends, even though in normal condition it is not set under Windows).
//  2025-01-06: DirectX11: Expose VertexConstantBuffer in ImGui_ImplDX11_RenderState. Reset projection matrix in ImDrawCallback_ResetRenderState handler.
//  2024-10-07: DirectX11: Changed default texture sampler to Clamp instead of Repeat/Wrap.
//  2024-10-07: DirectX11: Expose selected render state in ImGui_ImplDX11_RenderState, which you can access in 'void* platform_io.Renderer_RenderState' during draw callbacks.
//  2022-10-11: Using 'nullptr' instead of 'NULL' as per our switch to C++11.
//  2021-06-29: Reorganized backend to pull data from a single structure to facilitate usage with multiple-contexts (all g_XXXX access changed to bd->XXXX).
//  2021-05-19: DirectX11: Replaced direct access to ImDrawCmd::TextureId with a call to ImDrawCmd::GetTexID(). (will become a requirement)
//  2021-02-18: DirectX11: Change blending equation to preserve alpha in output buffer.
//  2019-08-01: DirectX11: Fixed code querying the Geometry Shader state (would generally error with Debug layer enabled).
//  2019-07-21: DirectX11: Backup, clear and restore Geometry Shader is any is bound when calling ImGui_ImplDX11_RenderDrawData. Clearing Hull/Domain/Compute shaders without backup/restore.
//  2019-05-29: DirectX11: Added support for large mesh (64K+ vertices), enable ImGuiBackendFlags_RendererHasVtxOffset flag.
//  2019-04-30: DirectX11: Added support for special ImDrawCallback_ResetRenderState callback to reset render state.
//  2018-12-03: Misc: Added #pragma comment statement to automatically link with d3dcompiler.lib when using D3DCompile().
//  2018-11-30: Misc: Setting up io.BackendRendererName so it can be displayed in the About Window.
//  2018-08-01: DirectX11: Querying for IDXGIFactory instead of IDXGIFactory1 to increase compatibility.
//  2018-07-13: DirectX11: Fixed unreleased resources in Init and Shutdown functions.
//  2018-06-08: Misc: Extracted imgui_impl_dx11.cpp/.h away from the old combined DX11+Win32 example.
//  2018-06-08: DirectX11: Use draw_data->DisplayPos and draw_data->DisplaySize to setup projection matrix and clipping rectangle.
//  2018-02-16: Misc: Obsoleted the io.RenderDrawListsFn callback and exposed ImGui_ImplDX11_RenderDrawData() in the .h file so you can call it yourself.
//  2018-02-06: Misc: Removed call to ImGui::Shutdown() which is not available from 1.60 WIP, user needs to call CreateContext/DestroyContext themselves.
//  2016-05-07: DirectX11: Disabling depth-write.

#include "imgui.h"
#ifndef IMGUI_DISABLE
#include "imgui_impl_dx11.h"

// DirectX
#include <stdio.h>
#include <d3d11.h>
#include <d3dcompiler.h>
#ifdef _MSC_VER
#pragma comment(lib, "d3dcompiler") // Automatically link with d3dcompiler.lib as we are using D3DCompile() below.
#endif

// Clang/GCC warnings with -Weverything
#if defined(__clang__)
#pragma clang diagnostic ignored "-Wold-style-cast"         // warning: use of old-style cast                            // yes, they are more terse.
#pragma clang diagnostic ignored "-Wsign-conversion"        // warning: implicit conversion changes signedness
#endif

// DirectX11 data
struct ImGui_ImplDX11_Texture
{
    ID3D11Texture2D*            pTexture;
    ID3D11ShaderResourceView*   pTextureView;
};

struct ImGui_ImplDX11_Data
{
    ID3D11Device*               pd3dDevice;
    ID3D11DeviceContext*        pd3dDeviceContext;
    IDXGIFactory*               pFactory;
    ID3D11Buffer*               pVB;
    ID3D11Buffer*               pIB;
    ID3D11VertexShader*         pVertexShader;
    ID3D11InputLayout*          pInputLayout;
    ID3D11Buffer*               pVertexConstantBuffer;
    ID3D11PixelShader*          pPixelShader;
    ID3D11SamplerState*         pTexSamplerLinear;
    ID3D11SamplerState*         pTexSamplerNearest;
    ID3D11RasterizerState*      pRasterizerState;
    ID3D11BlendState*           pBlendState;
    ID3D11DepthStencilState*    pDepthStencilState;
    ID3D11VertexShader*         pLiquidGlassVS;
    ID3D11PixelShader*          pLiquidGlassPS;
    ID3D11Buffer*               pLiquidGlassCB;
    ID3D11Texture2D*            pBackdropTex;
    ID3D11ShaderResourceView*   pBackdropSRV;
    UINT                        BackdropWidth;
    UINT                        BackdropHeight;
    DXGI_FORMAT                 BackdropFormat;
    int                         VertexBufferSize;
    int                         IndexBufferSize;
    ImGui_ImplDX11_RenderState* RenderState;            // == (ImGui_ImplDX11_RenderState*)ImGui::GetPlatformIO().Renderer_RenderState during rendering.

    ImGui_ImplDX11_Data()       { memset((void*)this, 0, sizeof(*this)); VertexBufferSize = 5000; IndexBufferSize = 10000; }
};

struct VERTEX_CONSTANT_BUFFER_DX11
{
    float   mvp[4][4];
};

struct LIQUID_GLASS_CONSTANT_BUFFER_DX11
{
    float   RectMinMax[4];      // fb_min.x, fb_min.y, fb_max.x, fb_max.y
    float   ClampMinMax[4];     // cap_x0+0.5, cap_y0+0.5, cap_x1-0.5, cap_y1-0.5
    float   CornerRadii[4];     // TL, TR, BR, BL (in fb pixels)
    float   Params0[4];         // fb_w, fb_h, corner_smoothing, blur_radius
    float   Params1[4];         // refraction_height, refraction_amount, depth_effect, chromatic_aberration
    float   Params2[4];         // saturation, luminance_map_intensity, brightness, highlight_angle
    float   Params3[4];         // highlight_falloff, rim_alpha, inner_shadow_alpha, opacity
    float   LuminanceCurve[4];  // p0, p1, p2, p3
    float   TintColor[4];       // r, g, b, a
    float   Basis[4];           // BasisX.x, BasisX.y, BasisY.x, BasisY.y (oriented quad for warped/tilted glass!)
    float   MetaParams[4];      // x = ShapeCount (0..8), y = MetaballSmoothness (fb px), z = 0, w = 0
    float   MetaShapes[8][4];   // Local (cx, cy, hx, hy) * fb_scale
    float   MetaRadii[8][4];    // (r * fb_scale, 0, 0, 0)
    float   MetaTints[8][4];    // Per-shape (r, g, b, a) tint
};

// Backend data stored in io.BackendRendererUserData to allow support for multiple Dear ImGui contexts
// It is STRONGLY preferred that you use docking branch with multi-viewports (== single Dear ImGui context + multiple windows) instead of multiple Dear ImGui contexts.
static ImGui_ImplDX11_Data* ImGui_ImplDX11_GetBackendData()
{
    return ImGui::GetCurrentContext() ? (ImGui_ImplDX11_Data*)ImGui::GetIO().BackendRendererUserData : nullptr;
}

ImGui_ImplDX11_RenderState* ImGui_ImplDX11_GetRenderState()
{
    return (ImGui_ImplDX11_RenderState*)ImGui::GetPlatformIO().Renderer_RenderState;
}

// Functions
static void ImGui_ImplDX11_SetupRenderState(const ImDrawData* draw_data, ID3D11DeviceContext* device_ctx)
{
    ImGui_ImplDX11_Data* bd = ImGui_ImplDX11_GetBackendData();

    // Setup viewport
    D3D11_VIEWPORT vp = {};
    vp.Width = (float)(int)(draw_data->DisplaySize.x * draw_data->FramebufferScale.x + 0.5f);
    vp.Height = (float)(int)(draw_data->DisplaySize.y * draw_data->FramebufferScale.y + 0.5f);
    vp.MinDepth = 0.0f;
    vp.MaxDepth = 1.0f;
    vp.TopLeftX = vp.TopLeftY = 0;
    device_ctx->RSSetViewports(1, &vp);

    // Setup orthographic projection matrix into our constant buffer
    // Our visible imgui space lies from draw_data->DisplayPos (top left) to draw_data->DisplayPos+data_data->DisplaySize (bottom right). DisplayPos is (0,0) for single viewport apps.
    D3D11_MAPPED_SUBRESOURCE mapped_resource;
    if (device_ctx->Map(bd->pVertexConstantBuffer, 0, D3D11_MAP_WRITE_DISCARD, 0, &mapped_resource) == S_OK)
    {
        VERTEX_CONSTANT_BUFFER_DX11* constant_buffer = (VERTEX_CONSTANT_BUFFER_DX11*)mapped_resource.pData;
        float L = draw_data->DisplayPos.x;
        float R = draw_data->DisplayPos.x + draw_data->DisplaySize.x;
        float T = draw_data->DisplayPos.y;
        float B = draw_data->DisplayPos.y + draw_data->DisplaySize.y;
        float mvp[4][4] =
        {
            { 2.0f/(R-L),   0.0f,           0.0f,       0.0f },
            { 0.0f,         2.0f/(T-B),     0.0f,       0.0f },
            { 0.0f,         0.0f,           0.5f,       0.0f },
            { (R+L)/(L-R),  (T+B)/(B-T),    0.5f,       1.0f },
        };
        memcpy(&constant_buffer->mvp, mvp, sizeof(mvp));
        device_ctx->Unmap(bd->pVertexConstantBuffer, 0);
    }

    // Setup shader and vertex buffers
    unsigned int stride = sizeof(ImDrawVert);
    unsigned int offset = 0;
    device_ctx->IASetInputLayout(bd->pInputLayout);
    device_ctx->IASetVertexBuffers(0, 1, &bd->pVB, &stride, &offset);
    device_ctx->IASetIndexBuffer(bd->pIB, sizeof(ImDrawIdx) == 2 ? DXGI_FORMAT_R16_UINT : DXGI_FORMAT_R32_UINT, 0);
    device_ctx->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
    device_ctx->VSSetShader(bd->pVertexShader, nullptr, 0);
    device_ctx->VSSetConstantBuffers(0, 1, &bd->pVertexConstantBuffer);
    device_ctx->PSSetShader(bd->pPixelShader, nullptr, 0);
    device_ctx->PSSetSamplers(0, 1, &bd->pTexSamplerLinear);
    device_ctx->GSSetShader(nullptr, nullptr, 0);
    device_ctx->HSSetShader(nullptr, nullptr, 0); // In theory we should backup and restore this as well.. very infrequently used..
    device_ctx->DSSetShader(nullptr, nullptr, 0); // In theory we should backup and restore this as well.. very infrequently used..
    device_ctx->CSSetShader(nullptr, nullptr, 0); // In theory we should backup and restore this as well.. very infrequently used..

    // Setup render state
    const float blend_factor[4] = { 0.0f, 0.0f, 0.0f, 0.0f };
    device_ctx->OMSetBlendState(bd->pBlendState, blend_factor, 0xffffffff);
    device_ctx->OMSetDepthStencilState(bd->pDepthStencilState, 0);
    device_ctx->RSSetState(bd->pRasterizerState);
}

// Draw callbacks
static void ImGui_ImplDX11_DrawCallback_ResetRenderState(const ImDrawList*, const ImDrawCmd*)       {} // Intentionally empty. Used as an identifier for rendering loop to call its code. Simpler to implement this way.
static void ImGui_ImplDX11_DrawCallback_SetSamplerLinear(const ImDrawList*, const ImDrawCmd*)       { ImGui_ImplDX11_Data* bd = ImGui_ImplDX11_GetBackendData(); bd->RenderState->DeviceContext->PSSetSamplers(0, 1, &bd->pTexSamplerLinear); }
static void ImGui_ImplDX11_DrawCallback_SetSamplerNearest(const ImDrawList*, const ImDrawCmd*)      { ImGui_ImplDX11_Data* bd = ImGui_ImplDX11_GetBackendData(); bd->RenderState->DeviceContext->PSSetSamplers(0, 1, &bd->pTexSamplerNearest); }

static DXGI_FORMAT ImGui_ImplDX11_MakeSrvSafeFormat(DXGI_FORMAT fmt)
{
    switch (fmt)
    {
    case DXGI_FORMAT_R8G8B8A8_TYPELESS: return DXGI_FORMAT_R8G8B8A8_UNORM;
    case DXGI_FORMAT_B8G8R8A8_TYPELESS: return DXGI_FORMAT_B8G8R8A8_UNORM;
    case DXGI_FORMAT_B8G8R8X8_TYPELESS: return DXGI_FORMAT_B8G8R8X8_UNORM;
    case DXGI_FORMAT_R16G16B16A16_TYPELESS: return DXGI_FORMAT_R16G16B16A16_FLOAT;
    case DXGI_FORMAT_R10G10B10A2_TYPELESS: return DXGI_FORMAT_R10G10B10A2_UNORM;
    default: return fmt;
    }
}

// Real-time GPU Optical Liquid Glass pass (iOS 26 / Twin LENS_SHADER + Chromatic RGB Dispersion + AGSL MaterialRecipes)
static void ImGui_ImplDX11_RenderLiquidGlass(ImGui_ImplDX11_Data* bd, const ImDrawData* draw_data, const ImDrawCmd* pcmd, const ImGuiLiquidGlassParams* p)
{
    if (!bd->pLiquidGlassVS || !bd->pLiquidGlassPS || !bd->pLiquidGlassCB || p == nullptr || p->Opacity <= 0.002f)
        return;

    ID3D11DeviceContext* ctx = bd->pd3dDeviceContext;
    const ImVec2 clip_off = draw_data->DisplayPos;
    const ImVec2 clip_scale = draw_data->FramebufferScale;
    const float fb_scale = (clip_scale.x > 0.0f) ? clip_scale.x : 1.0f;

    const float clip_x0 = (pcmd->ClipRect.x - clip_off.x) * clip_scale.x;
    const float clip_y0 = (pcmd->ClipRect.y - clip_off.y) * clip_scale.y;
    const float clip_x1 = (pcmd->ClipRect.z - clip_off.x) * clip_scale.x;
    const float clip_y1 = (pcmd->ClipRect.w - clip_off.y) * clip_scale.y;
    if (clip_x1 <= clip_x0 || clip_y1 <= clip_y0)
        return;

    const float fb_x0 = (p->RectMin.x - clip_off.x) * clip_scale.x;
    const float fb_y0 = (p->RectMin.y - clip_off.y) * clip_scale.y;
    const float fb_x1 = (p->RectMax.x - clip_off.x) * clip_scale.x;
    const float fb_y1 = (p->RectMax.y - clip_off.y) * clip_scale.y;
    if (fb_x1 <= fb_x0 + 1.0f || fb_y1 <= fb_y0 + 1.0f)
        return;

    // Query currently bound render target to capture live backdrop pixels behind this glass region
    ID3D11RenderTargetView* rtv = nullptr;
    ctx->OMGetRenderTargets(1, &rtv, nullptr);
    if (!rtv)
        return;
    ID3D11Resource* rt_res = nullptr;
    rtv->GetResource(&rt_res);
    ID3D11Texture2D* rt_tex = nullptr;
    if (rt_res)
        rt_res->QueryInterface(__uuidof(ID3D11Texture2D), (void**)&rt_tex);
    if (!rt_tex)
    {
        if (rt_res) rt_res->Release();
        rtv->Release();
        return;
    }

    D3D11_TEXTURE2D_DESC rt_desc = {};
    rt_tex->GetDesc(&rt_desc);
    const DXGI_FORMAT safe_fmt = ImGui_ImplDX11_MakeSrvSafeFormat(rt_desc.Format);

    // Lazily create/resize offscreen backdrop texture matching backbuffer dimensions
    if (!bd->pBackdropTex || bd->BackdropWidth != rt_desc.Width || bd->BackdropHeight != rt_desc.Height || bd->BackdropFormat != safe_fmt)
    {
        if (bd->pBackdropSRV) { bd->pBackdropSRV->Release(); bd->pBackdropSRV = nullptr; }
        if (bd->pBackdropTex) { bd->pBackdropTex->Release(); bd->pBackdropTex = nullptr; }

        D3D11_TEXTURE2D_DESC bdesc = {};
        bdesc.Width = rt_desc.Width;
        bdesc.Height = rt_desc.Height;
        bdesc.MipLevels = 1;
        bdesc.ArraySize = 1;
        bdesc.Format = safe_fmt;
        bdesc.SampleDesc.Count = 1;
        bdesc.Usage = D3D11_USAGE_DEFAULT;
        bdesc.BindFlags = D3D11_BIND_SHADER_RESOURCE;
        if (SUCCEEDED(bd->pd3dDevice->CreateTexture2D(&bdesc, nullptr, &bd->pBackdropTex)))
        {
            D3D11_SHADER_RESOURCE_VIEW_DESC srv_desc = {};
            srv_desc.Format = safe_fmt;
            srv_desc.ViewDimension = D3D11_SRV_DIMENSION_TEXTURE2D;
            srv_desc.Texture2D.MipLevels = 1;
            if (FAILED(bd->pd3dDevice->CreateShaderResourceView(bd->pBackdropTex, &srv_desc, &bd->pBackdropSRV)))
            {
                bd->pBackdropTex->Release();
                bd->pBackdropTex = nullptr;
            }
            else
            {
                bd->BackdropWidth = rt_desc.Width;
                bd->BackdropHeight = rt_desc.Height;
                bd->BackdropFormat = safe_fmt;
            }
        }
    }

    if (bd->pBackdropTex && bd->pBackdropSRV)
    {
        const float blur_px = p->BlurRadius * fb_scale;
        const float refr_h_px = p->RefractionHeight * fb_scale;
        const float refr_a_px = p->RefractionAmount * fb_scale;
        const int pad = (int)((blur_px > refr_h_px ? blur_px : refr_h_px) + refr_a_px * 1.85f + 12.0f);

        const float bx_x = (p->BasisX.x * p->BasisX.x + p->BasisX.y * p->BasisX.y > 1e-4f) ? p->BasisX.x : 1.0f;
        const float bx_y = (p->BasisX.x * p->BasisX.x + p->BasisX.y * p->BasisX.y > 1e-4f) ? p->BasisX.y : 0.0f;
        const float by_x = (p->BasisY.x * p->BasisY.x + p->BasisY.y * p->BasisY.y > 1e-4f) ? p->BasisY.x : 0.0f;
        const float by_y = (p->BasisY.x * p->BasisY.x + p->BasisY.y * p->BasisY.y > 1e-4f) ? p->BasisY.y : 1.0f;
        const float fb_cx = 0.5f * (fb_x0 + fb_x1);
        const float fb_cy = 0.5f * (fb_y0 + fb_y1);
        const float fb_hx = 0.5f * (fb_x1 - fb_x0);
        const float fb_hy = 0.5f * (fb_y1 - fb_y0);
        const float ext_x = (bx_x < 0.0f ? -bx_x : bx_x) * fb_hx + (by_x < 0.0f ? -by_x : by_x) * fb_hy;
        const float ext_y = (bx_y < 0.0f ? -bx_y : bx_y) * fb_hx + (by_y < 0.0f ? -by_y : by_y) * fb_hy;

        int cap_x0 = (int)(fb_cx - ext_x) - pad;
        int cap_y0 = (int)(fb_cy - ext_y) - pad;
        int cap_x1 = (int)(fb_cx + ext_x + 1.0f) + pad;
        int cap_y1 = (int)(fb_cy + ext_y + 1.0f) + pad;
        if (cap_x0 < 0) cap_x0 = 0;
        if (cap_y0 < 0) cap_y0 = 0;
        if (cap_x1 > (int)rt_desc.Width)  cap_x1 = (int)rt_desc.Width;
        if (cap_y1 > (int)rt_desc.Height) cap_y1 = (int)rt_desc.Height;

        if (cap_x1 > cap_x0 && cap_y1 > cap_y0)
        {
            // Unbind SRV slot 0 before copying into backdrop texture
            ID3D11ShaderResourceView* null_srv = nullptr;
            ctx->PSSetShaderResources(0, 1, &null_srv);

            if (rt_desc.SampleDesc.Count > 1)
            {
                ctx->ResolveSubresource(bd->pBackdropTex, 0, rt_tex, 0, safe_fmt);
            }
            else
            {
                D3D11_BOX src_box = { (UINT)cap_x0, (UINT)cap_y0, 0, (UINT)cap_x1, (UINT)cap_y1, 1 };
                ctx->CopySubresourceRegion(bd->pBackdropTex, 0, (UINT)cap_x0, (UINT)cap_y0, 0, rt_tex, 0, &src_box);
            }

            D3D11_MAPPED_SUBRESOURCE mapped = {};
            if (ctx->Map(bd->pLiquidGlassCB, 0, D3D11_MAP_WRITE_DISCARD, 0, &mapped) == S_OK)
            {
                LIQUID_GLASS_CONSTANT_BUFFER_DX11* cb = (LIQUID_GLASS_CONSTANT_BUFFER_DX11*)mapped.pData;
                cb->RectMinMax[0] = fb_x0; cb->RectMinMax[1] = fb_y0; cb->RectMinMax[2] = fb_x1; cb->RectMinMax[3] = fb_y1;
                cb->ClampMinMax[0] = (float)cap_x0 + 0.5f; cb->ClampMinMax[1] = (float)cap_y0 + 0.5f;
                cb->ClampMinMax[2] = (float)cap_x1 - 0.5f; cb->ClampMinMax[3] = (float)cap_y1 - 0.5f;
                cb->CornerRadii[0] = p->CornerRadii.x * fb_scale; cb->CornerRadii[1] = p->CornerRadii.y * fb_scale;
                cb->CornerRadii[2] = p->CornerRadii.z * fb_scale; cb->CornerRadii[3] = p->CornerRadii.w * fb_scale;
                cb->Params0[0] = (float)rt_desc.Width; cb->Params0[1] = (float)rt_desc.Height;
                cb->Params0[2] = p->CornerSmoothing; cb->Params0[3] = blur_px;
                cb->Params1[0] = refr_h_px; cb->Params1[1] = refr_a_px;
                cb->Params1[2] = p->DepthEffect; cb->Params1[3] = p->ChromaticAberration;
                cb->Params2[0] = p->Saturation; cb->Params2[1] = p->LuminanceMapIntensity;
                cb->Params2[2] = p->Brightness; cb->Params2[3] = p->HighlightAngle;
                cb->Params3[0] = p->HighlightFalloff; cb->Params3[1] = p->RimAlpha;
                cb->Params3[2] = p->InnerShadowAlpha; cb->Params3[3] = p->Opacity;
                cb->LuminanceCurve[0] = p->LuminanceCurve.x; cb->LuminanceCurve[1] = p->LuminanceCurve.y;
                cb->LuminanceCurve[2] = p->LuminanceCurve.z; cb->LuminanceCurve[3] = p->LuminanceCurve.w;
                cb->TintColor[0] = p->TintColor.x; cb->TintColor[1] = p->TintColor.y;
                cb->TintColor[2] = p->TintColor.z; cb->TintColor[3] = p->TintColor.w;
                cb->Basis[0] = bx_x; cb->Basis[1] = bx_y; cb->Basis[2] = by_x; cb->Basis[3] = by_y;
                const int mcnt = (p->ShapeCount > 8) ? 8 : (p->ShapeCount < 0 ? 0 : p->ShapeCount);
                cb->MetaParams[0] = (float)mcnt;
                cb->MetaParams[1] = p->MetaballSmoothness * fb_scale;
                cb->MetaParams[2] = 0.0f;
                cb->MetaParams[3] = 0.0f;
                for (int mi = 0; mi < mcnt; mi++)
                {
                    cb->MetaShapes[mi][0] = p->Shapes[mi].x * fb_scale;
                    cb->MetaShapes[mi][1] = p->Shapes[mi].y * fb_scale;
                    cb->MetaShapes[mi][2] = p->Shapes[mi].z * fb_scale;
                    cb->MetaShapes[mi][3] = p->Shapes[mi].w * fb_scale;
                    cb->MetaRadii[mi][0]  = p->ShapeRadii[mi].x * fb_scale;
                    cb->MetaRadii[mi][1]  = 0.0f; cb->MetaRadii[mi][2] = 0.0f; cb->MetaRadii[mi][3] = 0.0f;
                    cb->MetaTints[mi][0]  = p->ShapeTints[mi].x;
                    cb->MetaTints[mi][1]  = p->ShapeTints[mi].y;
                    cb->MetaTints[mi][2]  = p->ShapeTints[mi].z;
                    cb->MetaTints[mi][3]  = p->ShapeTints[mi].w;
                }
                ctx->Unmap(bd->pLiquidGlassCB, 0);
            }

            const D3D11_RECT scissor = { (LONG)clip_x0, (LONG)clip_y0, (LONG)clip_x1, (LONG)clip_y1 };
            ctx->RSSetScissorRects(1, &scissor);
            ctx->IASetInputLayout(nullptr);
            ctx->VSSetShader(bd->pLiquidGlassVS, nullptr, 0);
            ctx->VSSetConstantBuffers(0, 1, &bd->pLiquidGlassCB);
            ctx->PSSetShader(bd->pLiquidGlassPS, nullptr, 0);
            ctx->PSSetConstantBuffers(0, 1, &bd->pLiquidGlassCB);
            ctx->PSSetSamplers(0, 1, &bd->pTexSamplerLinear);
            ctx->PSSetShaderResources(0, 1, &bd->pBackdropSRV);
            ctx->Draw(6, 0);

            // Restore standard Dear ImGui DX11 pipeline state immediately
            ctx->PSSetShaderResources(0, 1, &null_srv);
            ctx->IASetInputLayout(bd->pInputLayout);
            ctx->VSSetShader(bd->pVertexShader, nullptr, 0);
            ctx->VSSetConstantBuffers(0, 1, &bd->pVertexConstantBuffer);
            ctx->PSSetShader(bd->pPixelShader, nullptr, 0);
        }
    }

    rt_tex->Release();
    if (rt_res) rt_res->Release();
    rtv->Release();
}

// Render function
void ImGui_ImplDX11_RenderDrawData(ImDrawData* draw_data)
{
    // Avoid rendering when minimized
    if (draw_data->DisplaySize.x <= 0.0f || draw_data->DisplaySize.y <= 0.0f)
        return;

    ImGui_ImplDX11_Data* bd = ImGui_ImplDX11_GetBackendData();
    ID3D11DeviceContext* device = bd->pd3dDeviceContext;

    // Catch up with texture updates. Most of the times, the list will have 1 element with an OK status, aka nothing to do.
    // (This almost always points to ImGui::GetPlatformIO().Textures[] but is part of ImDrawData to allow overriding or disabling texture updates).
    if (draw_data->Textures != nullptr)
        for (ImTextureData* tex : *draw_data->Textures)
            if (tex->Status != ImTextureStatus_OK)
                ImGui_ImplDX11_UpdateTexture(tex);

    // Create and grow vertex/index buffers if needed
    if (!bd->pVB || bd->VertexBufferSize < draw_data->TotalVtxCount)
    {
        if (bd->pVB) { bd->pVB->Release(); bd->pVB = nullptr; }
        bd->VertexBufferSize = draw_data->TotalVtxCount + 5000;
        D3D11_BUFFER_DESC desc = {};
        desc.Usage = D3D11_USAGE_DYNAMIC;
        desc.ByteWidth = (UINT)bd->VertexBufferSize * sizeof(ImDrawVert);
        desc.BindFlags = D3D11_BIND_VERTEX_BUFFER;
        desc.CPUAccessFlags = D3D11_CPU_ACCESS_WRITE;
        desc.MiscFlags = 0;
        if (bd->pd3dDevice->CreateBuffer(&desc, nullptr, &bd->pVB) < 0)
            return;
    }
    if (!bd->pIB || bd->IndexBufferSize < draw_data->TotalIdxCount)
    {
        if (bd->pIB) { bd->pIB->Release(); bd->pIB = nullptr; }
        bd->IndexBufferSize = draw_data->TotalIdxCount + 10000;
        D3D11_BUFFER_DESC desc = {};
        desc.Usage = D3D11_USAGE_DYNAMIC;
        desc.ByteWidth = (UINT)bd->IndexBufferSize * sizeof(ImDrawIdx);
        desc.BindFlags = D3D11_BIND_INDEX_BUFFER;
        desc.CPUAccessFlags = D3D11_CPU_ACCESS_WRITE;
        if (bd->pd3dDevice->CreateBuffer(&desc, nullptr, &bd->pIB) < 0)
            return;
    }

    // Upload vertex/index data into a single contiguous GPU buffer
    D3D11_MAPPED_SUBRESOURCE vtx_resource, idx_resource;
    if (device->Map(bd->pVB, 0, D3D11_MAP_WRITE_DISCARD, 0, &vtx_resource) != S_OK)
        return;
    if (device->Map(bd->pIB, 0, D3D11_MAP_WRITE_DISCARD, 0, &idx_resource) != S_OK)
        return;
    ImDrawVert* vtx_dst = (ImDrawVert*)vtx_resource.pData;
    ImDrawIdx* idx_dst = (ImDrawIdx*)idx_resource.pData;
    for (const ImDrawList* draw_list : draw_data->CmdLists)
    {
        memcpy(vtx_dst, draw_list->VtxBuffer.Data, draw_list->VtxBuffer.Size * sizeof(ImDrawVert));
        memcpy(idx_dst, draw_list->IdxBuffer.Data, draw_list->IdxBuffer.Size * sizeof(ImDrawIdx));
        vtx_dst += draw_list->VtxBuffer.Size;
        idx_dst += draw_list->IdxBuffer.Size;
    }
    device->Unmap(bd->pVB, 0);
    device->Unmap(bd->pIB, 0);

    // Backup DX state that will be modified to restore it afterwards (unfortunately this is very ugly looking and verbose. Close your eyes!)
    struct BACKUP_DX11_STATE
    {
        UINT                        ScissorRectsCount, ViewportsCount;
        D3D11_RECT                  ScissorRects[D3D11_VIEWPORT_AND_SCISSORRECT_OBJECT_COUNT_PER_PIPELINE];
        D3D11_VIEWPORT              Viewports[D3D11_VIEWPORT_AND_SCISSORRECT_OBJECT_COUNT_PER_PIPELINE];
        ID3D11RasterizerState*      RS;
        ID3D11BlendState*           BlendState;
        FLOAT                       BlendFactor[4];
        UINT                        SampleMask;
        UINT                        StencilRef;
        ID3D11DepthStencilState*    DepthStencilState;
        ID3D11ShaderResourceView*   PSShaderResource;
        ID3D11SamplerState*         PSSampler;
        ID3D11PixelShader*          PS;
        ID3D11VertexShader*         VS;
        ID3D11GeometryShader*       GS;
        UINT                        PSInstancesCount, VSInstancesCount, GSInstancesCount;
        ID3D11ClassInstance         *PSInstances[256], *VSInstances[256], *GSInstances[256];   // 256 is max according to PSSetShader documentation
        D3D11_PRIMITIVE_TOPOLOGY    PrimitiveTopology;
        ID3D11Buffer*               IndexBuffer, *VertexBuffer, *VSConstantBuffer;
        UINT                        IndexBufferOffset, VertexBufferStride, VertexBufferOffset;
        DXGI_FORMAT                 IndexBufferFormat;
        ID3D11InputLayout*          InputLayout;
    };
    BACKUP_DX11_STATE old = {};
    old.ScissorRectsCount = old.ViewportsCount = D3D11_VIEWPORT_AND_SCISSORRECT_OBJECT_COUNT_PER_PIPELINE;
    device->RSGetScissorRects(&old.ScissorRectsCount, old.ScissorRects);
    device->RSGetViewports(&old.ViewportsCount, old.Viewports);
    device->RSGetState(&old.RS);
    device->OMGetBlendState(&old.BlendState, old.BlendFactor, &old.SampleMask);
    device->OMGetDepthStencilState(&old.DepthStencilState, &old.StencilRef);
    device->PSGetShaderResources(0, 1, &old.PSShaderResource);
    device->PSGetSamplers(0, 1, &old.PSSampler);
    old.PSInstancesCount = old.VSInstancesCount = old.GSInstancesCount = 256;
    device->PSGetShader(&old.PS, old.PSInstances, &old.PSInstancesCount);
    device->VSGetShader(&old.VS, old.VSInstances, &old.VSInstancesCount);
    device->VSGetConstantBuffers(0, 1, &old.VSConstantBuffer);
    device->GSGetShader(&old.GS, old.GSInstances, &old.GSInstancesCount);

    device->IAGetPrimitiveTopology(&old.PrimitiveTopology);
    device->IAGetIndexBuffer(&old.IndexBuffer, &old.IndexBufferFormat, &old.IndexBufferOffset);
    device->IAGetVertexBuffers(0, 1, &old.VertexBuffer, &old.VertexBufferStride, &old.VertexBufferOffset);
    device->IAGetInputLayout(&old.InputLayout);

    // Setup desired DX state
    ImGui_ImplDX11_SetupRenderState(draw_data, device);

    // Setup render state structure (for callbacks and custom texture bindings)
    ImGuiPlatformIO& platform_io = ImGui::GetPlatformIO();
    ImGui_ImplDX11_RenderState render_state;
    render_state.Device = bd->pd3dDevice;
    render_state.DeviceContext = bd->pd3dDeviceContext;
    render_state.VertexConstantBuffer = bd->pVertexConstantBuffer;
    platform_io.Renderer_RenderState = bd->RenderState = &render_state;

    // Render command lists
    // (Because we merged all buffers into a single one, we maintain our own offset into them)
    int global_idx_offset = 0;
    int global_vtx_offset = 0;
    ImVec2 clip_off = draw_data->DisplayPos;
    ImVec2 clip_scale = draw_data->FramebufferScale;
    for (const ImDrawList* draw_list : draw_data->CmdLists)
    {
        for (int cmd_i = 0; cmd_i < draw_list->CmdBuffer.Size; cmd_i++)
        {
            const ImDrawCmd* pcmd = &draw_list->CmdBuffer[cmd_i];
            if (pcmd->UserCallback != nullptr)
            {
                // User callback, registered via ImDrawList::AddCallback()
                if (pcmd->UserCallback == ImGui_ImplDX11_DrawCallback_ResetRenderState)
                    ImGui_ImplDX11_SetupRenderState(draw_data, device);
                else if (pcmd->UserCallback == ImGui::FxLiquidGlassDrawCallback && pcmd->UserCallbackData != nullptr)
                    ImGui_ImplDX11_RenderLiquidGlass(bd, draw_data, pcmd, (const ImGuiLiquidGlassParams*)pcmd->UserCallbackData);
                else
                    pcmd->UserCallback(draw_list, pcmd);
            }
            else
            {
                // Project scissor/clipping rectangles into framebuffer space
                ImVec2 clip_min((pcmd->ClipRect.x - clip_off.x) * clip_scale.x, (pcmd->ClipRect.y - clip_off.y) * clip_scale.y);
                ImVec2 clip_max((pcmd->ClipRect.z - clip_off.x) * clip_scale.x, (pcmd->ClipRect.w - clip_off.y) * clip_scale.y);
                if (clip_max.x <= clip_min.x || clip_max.y <= clip_min.y)
                    continue;

                // Apply scissor/clipping rectangle
                const D3D11_RECT r = { (LONG)clip_min.x, (LONG)clip_min.y, (LONG)clip_max.x, (LONG)clip_max.y };
                device->RSSetScissorRects(1, &r);

                // Bind texture, Draw
                ID3D11ShaderResourceView* texture_srv = (ID3D11ShaderResourceView*)pcmd->GetTexID();
                device->PSSetShaderResources(0, 1, &texture_srv);
                device->DrawIndexed(pcmd->ElemCount, pcmd->IdxOffset + global_idx_offset, pcmd->VtxOffset + global_vtx_offset);
            }
        }
        global_idx_offset += draw_list->IdxBuffer.Size;
        global_vtx_offset += draw_list->VtxBuffer.Size;
    }
    platform_io.Renderer_RenderState = bd->RenderState = nullptr;

    // Restore modified DX state
    device->RSSetScissorRects(old.ScissorRectsCount, old.ScissorRects);
    device->RSSetViewports(old.ViewportsCount, old.Viewports);
    device->RSSetState(old.RS); if (old.RS) old.RS->Release();
    device->OMSetBlendState(old.BlendState, old.BlendFactor, old.SampleMask); if (old.BlendState) old.BlendState->Release();
    device->OMSetDepthStencilState(old.DepthStencilState, old.StencilRef); if (old.DepthStencilState) old.DepthStencilState->Release();
    device->PSSetShaderResources(0, 1, &old.PSShaderResource); if (old.PSShaderResource) old.PSShaderResource->Release();
    device->PSSetSamplers(0, 1, &old.PSSampler); if (old.PSSampler) old.PSSampler->Release();
    device->PSSetShader(old.PS, old.PSInstances, old.PSInstancesCount); if (old.PS) old.PS->Release();
    for (UINT i = 0; i < old.PSInstancesCount; i++) if (old.PSInstances[i]) old.PSInstances[i]->Release();
    device->VSSetShader(old.VS, old.VSInstances, old.VSInstancesCount); if (old.VS) old.VS->Release();
    device->VSSetConstantBuffers(0, 1, &old.VSConstantBuffer); if (old.VSConstantBuffer) old.VSConstantBuffer->Release();
    device->GSSetShader(old.GS, old.GSInstances, old.GSInstancesCount); if (old.GS) old.GS->Release();
    for (UINT i = 0; i < old.VSInstancesCount; i++) if (old.VSInstances[i]) old.VSInstances[i]->Release();
    device->IASetPrimitiveTopology(old.PrimitiveTopology);
    device->IASetIndexBuffer(old.IndexBuffer, old.IndexBufferFormat, old.IndexBufferOffset); if (old.IndexBuffer) old.IndexBuffer->Release();
    device->IASetVertexBuffers(0, 1, &old.VertexBuffer, &old.VertexBufferStride, &old.VertexBufferOffset); if (old.VertexBuffer) old.VertexBuffer->Release();
    device->IASetInputLayout(old.InputLayout); if (old.InputLayout) old.InputLayout->Release();
}

static void ImGui_ImplDX11_DestroyTexture(ImTextureData* tex)
{
    if (ImGui_ImplDX11_Texture* backend_tex = (ImGui_ImplDX11_Texture*)tex->BackendUserData)
    {
        IM_ASSERT(backend_tex->pTextureView == (ID3D11ShaderResourceView*)(intptr_t)tex->TexID);
        backend_tex->pTextureView->Release();
        backend_tex->pTexture->Release();
        IM_DELETE(backend_tex);

        // Clear identifiers and mark as destroyed (in order to allow e.g. calling InvalidateDeviceObjects while running)
        tex->SetTexID(ImTextureID_Invalid);
        tex->BackendUserData = nullptr;
    }
    tex->SetStatus(ImTextureStatus_Destroyed);
}

void ImGui_ImplDX11_UpdateTexture(ImTextureData* tex)
{
    ImGui_ImplDX11_Data* bd = ImGui_ImplDX11_GetBackendData();
    if (tex->Status == ImTextureStatus_WantCreate)
    {
        // Create and upload new texture to graphics system
        //IMGUI_DEBUG_LOG("UpdateTexture #%03d: WantCreate %dx%d\n", tex->UniqueID, tex->Width, tex->Height);
        IM_ASSERT(tex->TexID == ImTextureID_Invalid && tex->BackendUserData == nullptr);
        IM_ASSERT(tex->Format == ImTextureFormat_RGBA32);
        unsigned int* pixels = (unsigned int*)tex->GetPixels();
        ImGui_ImplDX11_Texture* backend_tex = IM_NEW(ImGui_ImplDX11_Texture)();

        // Create texture
        D3D11_TEXTURE2D_DESC desc;
        ZeroMemory(&desc, sizeof(desc));
        desc.Width = (UINT)tex->Width;
        desc.Height = (UINT)tex->Height;
        desc.MipLevels = 1;
        desc.ArraySize = 1;
        desc.Format = DXGI_FORMAT_R8G8B8A8_UNORM;
        desc.SampleDesc.Count = 1;
        desc.Usage = D3D11_USAGE_DEFAULT;
        desc.BindFlags = D3D11_BIND_SHADER_RESOURCE;
        desc.CPUAccessFlags = 0;
        D3D11_SUBRESOURCE_DATA subResource;
        subResource.pSysMem = pixels;
        subResource.SysMemPitch = desc.Width * 4;
        subResource.SysMemSlicePitch = 0;
        bd->pd3dDevice->CreateTexture2D(&desc, &subResource, &backend_tex->pTexture);
        IM_ASSERT(backend_tex->pTexture != nullptr && "Backend failed to create texture!");

        // Create texture view
        D3D11_SHADER_RESOURCE_VIEW_DESC srvDesc;
        ZeroMemory(&srvDesc, sizeof(srvDesc));
        srvDesc.Format = DXGI_FORMAT_R8G8B8A8_UNORM;
        srvDesc.ViewDimension = D3D11_SRV_DIMENSION_TEXTURE2D;
        srvDesc.Texture2D.MipLevels = desc.MipLevels;
        srvDesc.Texture2D.MostDetailedMip = 0;
        bd->pd3dDevice->CreateShaderResourceView(backend_tex->pTexture, &srvDesc, &backend_tex->pTextureView);
        IM_ASSERT(backend_tex->pTextureView != nullptr && "Backend failed to create texture!");

        // Store identifiers
        tex->SetTexID((ImTextureID)(intptr_t)backend_tex->pTextureView);
        tex->SetStatus(ImTextureStatus_OK);
        tex->BackendUserData = backend_tex;
    }
    else if (tex->Status == ImTextureStatus_WantUpdates)
    {
        // Update selected blocks. We only ever write to textures regions which have never been used before!
        // This backend choose to use tex->Updates[] but you can use tex->UpdateRect to upload a single region.
        ImGui_ImplDX11_Texture* backend_tex = (ImGui_ImplDX11_Texture*)tex->BackendUserData;
        IM_ASSERT(backend_tex->pTextureView == (ID3D11ShaderResourceView*)(intptr_t)tex->TexID);
        for (ImTextureRect& r : tex->Updates)
        {
            D3D11_BOX box = { (UINT)r.x, (UINT)r.y, (UINT)0, (UINT)(r.x + r.w), (UINT)(r.y + r .h), (UINT)1 };
            bd->pd3dDeviceContext->UpdateSubresource(backend_tex->pTexture, 0, &box, tex->GetPixelsAt(r.x, r.y), (UINT)tex->GetPitch(), 0);
        }
        tex->SetStatus(ImTextureStatus_OK);
    }
    if (tex->Status == ImTextureStatus_WantDestroy && tex->UnusedFrames > 0)
        ImGui_ImplDX11_DestroyTexture(tex);
}

bool    ImGui_ImplDX11_CreateDeviceObjects()
{
    ImGui_ImplDX11_Data* bd = ImGui_ImplDX11_GetBackendData();
    if (!bd->pd3dDevice)
        return false;
    ImGui_ImplDX11_InvalidateDeviceObjects();

    // By using D3DCompile() from <d3dcompiler.h> / d3dcompiler.lib, we introduce a dependency on a given version of d3dcompiler_XX.dll (see D3DCOMPILER_DLL_A)
    // If you would like to use this DX11 sample code but remove this dependency, you can:
    //  1) compile once, save the compiled shader blobs into a file or source code and pass them to CreateVertexShader()/CreatePixelShader() [preferred solution]
    //  2) use code to detect any version of the DLL and grab a pointer to D3DCompile from the DLL.
    // See https://github.com/ocornut/imgui/pull/638 for sources and details.

    // Create the vertex shader
    {
        static const char* vertexShader =
            "cbuffer vertexBuffer : register(b0) \
            {\
              float4x4 ProjectionMatrix; \
            };\
            struct VS_INPUT\
            {\
              float2 pos : POSITION;\
              float4 col : COLOR0;\
              float2 uv  : TEXCOORD0;\
            };\
            \
            struct PS_INPUT\
            {\
              float4 pos : SV_POSITION;\
              float4 col : COLOR0;\
              float2 uv  : TEXCOORD0;\
            };\
            \
            PS_INPUT main(VS_INPUT input)\
            {\
              PS_INPUT output;\
              output.pos = mul( ProjectionMatrix, float4(input.pos.xy, 0.0f, 1.0f));\
              output.col = input.col;\
              output.uv  = input.uv;\
              return output;\
            }";

        ID3DBlob* vertexShaderBlob;
        if (FAILED(D3DCompile(vertexShader, strlen(vertexShader), nullptr, nullptr, nullptr, "main", "vs_4_0", 0, 0, &vertexShaderBlob, nullptr)))
            return false; // NB: Pass ID3DBlob* pErrorBlob to D3DCompile() to get error showing in (const char*)pErrorBlob->GetBufferPointer(). Make sure to Release() the blob!
        if (bd->pd3dDevice->CreateVertexShader(vertexShaderBlob->GetBufferPointer(), vertexShaderBlob->GetBufferSize(), nullptr, &bd->pVertexShader) != S_OK)
        {
            vertexShaderBlob->Release();
            return false;
        }

        // Create the input layout
        D3D11_INPUT_ELEMENT_DESC local_layout[] =
        {
            { "POSITION", 0, DXGI_FORMAT_R32G32_FLOAT,   0, (UINT)offsetof(ImDrawVert, pos), D3D11_INPUT_PER_VERTEX_DATA, 0 },
            { "TEXCOORD", 0, DXGI_FORMAT_R32G32_FLOAT,   0, (UINT)offsetof(ImDrawVert, uv),  D3D11_INPUT_PER_VERTEX_DATA, 0 },
            { "COLOR",    0, DXGI_FORMAT_R8G8B8A8_UNORM, 0, (UINT)offsetof(ImDrawVert, col), D3D11_INPUT_PER_VERTEX_DATA, 0 },
        };
        if (bd->pd3dDevice->CreateInputLayout(local_layout, 3, vertexShaderBlob->GetBufferPointer(), vertexShaderBlob->GetBufferSize(), &bd->pInputLayout) != S_OK)
        {
            vertexShaderBlob->Release();
            return false;
        }
        vertexShaderBlob->Release();

        // Create the constant buffer
        {
            D3D11_BUFFER_DESC desc = {};
            desc.ByteWidth = sizeof(VERTEX_CONSTANT_BUFFER_DX11);
            desc.Usage = D3D11_USAGE_DYNAMIC;
            desc.BindFlags = D3D11_BIND_CONSTANT_BUFFER;
            desc.CPUAccessFlags = D3D11_CPU_ACCESS_WRITE;
            desc.MiscFlags = 0;
            bd->pd3dDevice->CreateBuffer(&desc, nullptr, &bd->pVertexConstantBuffer);
        }
    }

    // Create the pixel shader
    {
        static const char* pixelShader =
            "struct PS_INPUT\
            {\
            float4 pos : SV_POSITION;\
            float4 col : COLOR0;\
            float2 uv  : TEXCOORD0;\
            };\
            sampler sampler0;\
            Texture2D texture0;\
            \
            float4 main(PS_INPUT input) : SV_Target\
            {\
            float4 out_col = input.col * texture0.Sample(sampler0, input.uv); \
            return out_col; \
            }";

        ID3DBlob* pixelShaderBlob;
        if (FAILED(D3DCompile(pixelShader, strlen(pixelShader), nullptr, nullptr, nullptr, "main", "ps_4_0", 0, 0, &pixelShaderBlob, nullptr)))
            return false; // NB: Pass ID3DBlob* pErrorBlob to D3DCompile() to get error showing in (const char*)pErrorBlob->GetBufferPointer(). Make sure to Release() the blob!
        if (bd->pd3dDevice->CreatePixelShader(pixelShaderBlob->GetBufferPointer(), pixelShaderBlob->GetBufferSize(), nullptr, &bd->pPixelShader) != S_OK)
        {
            pixelShaderBlob->Release();
            return false;
        }
        pixelShaderBlob->Release();
    }

    // Create the blending setup
    {
        D3D11_BLEND_DESC desc;
        ZeroMemory(&desc, sizeof(desc));
        desc.AlphaToCoverageEnable = false;
        desc.RenderTarget[0].BlendEnable = true;
        desc.RenderTarget[0].SrcBlend = D3D11_BLEND_SRC_ALPHA;
        desc.RenderTarget[0].DestBlend = D3D11_BLEND_INV_SRC_ALPHA;
        desc.RenderTarget[0].BlendOp = D3D11_BLEND_OP_ADD;
        desc.RenderTarget[0].SrcBlendAlpha = D3D11_BLEND_ONE;
        desc.RenderTarget[0].DestBlendAlpha = D3D11_BLEND_INV_SRC_ALPHA;
        desc.RenderTarget[0].BlendOpAlpha = D3D11_BLEND_OP_ADD;
        desc.RenderTarget[0].RenderTargetWriteMask = D3D11_COLOR_WRITE_ENABLE_ALL;
        bd->pd3dDevice->CreateBlendState(&desc, &bd->pBlendState);
    }

    // Create the rasterizer state
    {
        D3D11_RASTERIZER_DESC desc;
        ZeroMemory(&desc, sizeof(desc));
        desc.FillMode = D3D11_FILL_SOLID;
        desc.CullMode = D3D11_CULL_NONE;
        desc.ScissorEnable = true;
        desc.DepthClipEnable = true;
        bd->pd3dDevice->CreateRasterizerState(&desc, &bd->pRasterizerState);
    }

    // Create depth-stencil State
    {
        D3D11_DEPTH_STENCIL_DESC desc;
        ZeroMemory(&desc, sizeof(desc));
        desc.DepthEnable = false;
        desc.DepthWriteMask = D3D11_DEPTH_WRITE_MASK_ALL;
        desc.DepthFunc = D3D11_COMPARISON_ALWAYS;
        desc.StencilEnable = false;
        desc.FrontFace.StencilFailOp = desc.FrontFace.StencilDepthFailOp = desc.FrontFace.StencilPassOp = D3D11_STENCIL_OP_KEEP;
        desc.FrontFace.StencilFunc = D3D11_COMPARISON_ALWAYS;
        desc.BackFace = desc.FrontFace;
        bd->pd3dDevice->CreateDepthStencilState(&desc, &bd->pDepthStencilState);
    }

    // Create texture sampler
    {
        D3D11_SAMPLER_DESC desc;
        ZeroMemory(&desc, sizeof(desc));
        desc.Filter = D3D11_FILTER_MIN_MAG_MIP_LINEAR;
        desc.AddressU = D3D11_TEXTURE_ADDRESS_CLAMP;
        desc.AddressV = D3D11_TEXTURE_ADDRESS_CLAMP;
        desc.AddressW = D3D11_TEXTURE_ADDRESS_CLAMP;
        desc.MipLODBias = 0.0f;
        desc.ComparisonFunc = D3D11_COMPARISON_ALWAYS;
        desc.MinLOD = 0.0f;
        desc.MaxLOD = 0.0f;
        bd->pd3dDevice->CreateSamplerState(&desc, &bd->pTexSamplerLinear);
        desc.Filter = D3D11_FILTER_MIN_MAG_MIP_POINT;
        bd->pd3dDevice->CreateSamplerState(&desc, &bd->pTexSamplerNearest);
    }

    // Create real-time iOS 26 / Twin Optical Liquid Glass shaders (G2 SDF lens refraction + RGB chromatic dispersion + vibrancy + Fresnel rim)
    {
        static const char* lgVertexShader =
            "cbuffer LiquidGlassCB : register(b0) {\n"
            "  float4 RectMinMax;\n"
            "  float4 ClampMinMax;\n"
            "  float4 CornerRadii;\n"
            "  float4 Params0;\n"
            "  float4 Params1;\n"
            "  float4 Params2;\n"
            "  float4 Params3;\n"
            "  float4 LuminanceCurve;\n"
            "  float4 TintColor;\n"
            "  float4 Basis;\n"
            "  float4 MetaParams;\n"
            "  float4 MetaShapes[8];\n"
            "  float4 MetaRadii[8];\n"
            "  float4 MetaTints[8];\n"
            "};\n"
            "struct VS_OUT { float4 pos : SV_POSITION; float2 fbPos : TEXCOORD0; float2 localPos : TEXCOORD1; };\n"
            "VS_OUT main(uint vid : SV_VertexID) {\n"
            "  static const float2 kQuad[6] = { float2(0,0), float2(1,0), float2(1,1), float2(0,0), float2(1,1), float2(0,1) };\n"
            "  float2 center = 0.5 * (RectMinMax.xy + RectMinMax.zw);\n"
            "  float2 halfSize = max(0.5 * (RectMinMax.zw - RectMinMax.xy), float2(1.0, 1.0));\n"
            "  float2 localPos = (kQuad[vid] * 2.0 - 1.0) * halfSize;\n"
            "  float2 fbPos = center + localPos.x * Basis.xy + localPos.y * Basis.zw;\n"
            "  VS_OUT o;\n"
            "  o.pos = float4((fbPos.x / max(Params0.x, 1.0)) * 2.0 - 1.0, 1.0 - (fbPos.y / max(Params0.y, 1.0)) * 2.0, 0.0, 1.0);\n"
            "  o.fbPos = fbPos;\n"
            "  o.localPos = localPos;\n"
            "  return o;\n"
            "}\n";

        static const char* lgPixelShader =
            "cbuffer LiquidGlassCB : register(b0) {\n"
            "  float4 RectMinMax;\n"
            "  float4 ClampMinMax;\n"
            "  float4 CornerRadii;\n"
            "  float4 Params0;\n"
            "  float4 Params1;\n"
            "  float4 Params2;\n"
            "  float4 Params3;\n"
            "  float4 LuminanceCurve;\n"
            "  float4 TintColor;\n"
            "  float4 Basis;\n"
            "  float4 MetaParams;\n"
            "  float4 MetaShapes[8];\n"
            "  float4 MetaRadii[8];\n"
            "  float4 MetaTints[8];\n"
            "};\n"
            "SamplerState sampler0 : register(s0);\n"
            "Texture2D backdropTex : register(t0);\n"
            "struct PS_IN { float4 pos : SV_POSITION; float2 fbPos : TEXCOORD0; float2 localPos : TEXCOORD1; };\n"
            "float radiusAt(float2 q, float4 radii) {\n"
            "  if (q.x >= 0.0) return (q.y <= 0.0) ? radii.y : radii.z;\n"
            "  return (q.y <= 0.0) ? radii.x : radii.w;\n"
            "}\n"
            "float sdContinuousRect(float2 q, float2 halfSize, float4 radii, float smoothK) {\n"
            "  float minH = min(halfSize.x, halfSize.y);\n"
            "  float r = min(radiusAt(q, radii), minH);\n"
            "  float p = min(r * (1.0 + 0.88 * clamp(smoothK, 0.0, 1.0)), minH);\n"
            "  if (p > r * 1.02 && r > 1.0) {\n"
            "    float dr = clamp(0.29289322 * (r / p), 0.05, 0.45);\n"
            "    float n = -0.69314718 / log(1.0 - dr);\n"
            "    float2 d = abs(q) - (halfSize - float2(p, p));\n"
            "    if (d.x > 0.0 && d.y > 0.0) {\n"
            "      float2 u = d / p;\n"
            "      float lp = pow(pow(max(u.x, 1e-5), n) + pow(max(u.y, 1e-5), n), 1.0 / n);\n"
            "      return (lp - 1.0) * p;\n"
            "    }\n"
            "    return max(d.x, d.y) - p;\n"
            "  }\n"
            "  float2 c = abs(q) - (halfSize - float2(r, r));\n"
            "  return length(max(c, 0.0)) - r + min(max(c.x, c.y), 0.0);\n"
            "}\n"
            "float2 sminCubic(float a, float b, float k) {\n"
            "  if (k <= 0.001) return (a < b) ? float2(a, 0.0) : float2(b, 1.0);\n"
            "  float h = max(k - abs(a - b), 0.0) / k;\n"
            "  float m = h * h * h * 0.5;\n"
            "  float s = m * k * (1.0 / 3.0);\n"
            "  return (a < b) ? float2(a - s, m) : float2(b - s, 1.0 - m);\n"
            "}\n"
            "float evalSurfaceSD(float2 q, float2 halfSize, float4 radii, float smoothK, out float4 outTint) {\n"
            "  int cnt = (int)(MetaParams.x + 0.5);\n"
            "  if (cnt <= 0) {\n"
            "    outTint = TintColor;\n"
            "    return sdContinuousRect(q, halfSize, radii, smoothK);\n"
            "  }\n"
            "  float k = MetaParams.y;\n"
            "  float4 s0 = MetaShapes[0];\n"
            "  float r0 = MetaRadii[0].x;\n"
            "  float d = sdContinuousRect(q - s0.xy, max(s0.zw, float2(1.0, 1.0)), float4(r0, r0, r0, r0), smoothK);\n"
            "  float4 tc = MetaTints[0];\n"
            "  [loop]\n"
            "  for (int i = 1; i < 8; i++) {\n"
            "    if (i >= cnt) break;\n"
            "    float4 si = MetaShapes[i];\n"
            "    float ri = MetaRadii[i].x;\n"
            "    float di = sdContinuousRect(q - si.xy, max(si.zw, float2(1.0, 1.0)), float4(ri, ri, ri, ri), smoothK);\n"
            "    float2 sm = sminCubic(d, di, k);\n"
            "    d = sm.x;\n"
            "    tc = lerp(tc, MetaTints[i], sm.y);\n"
            "  }\n"
            "  outTint = tc;\n"
            "  return d;\n"
            "}\n"
            "float evalSurfaceSDOnly(float2 q, float2 halfSize, float4 radii, float smoothK) {\n"
            "  float4 dummyTint;\n"
            "  return evalSurfaceSD(q, halfSize, radii, smoothK, dummyTint);\n"
            "}\n"
            "float bezierMap(float x, float4 cv) {\n"
            "  float ix = 1.0 - x;\n"
            "  return ix*ix*ix*cv.x + 3.0*ix*ix*x*cv.y + 3.0*ix*x*x*cv.z + x*x*x*cv.w;\n"
            "}\n"
            "float3 sampleBlurredDispersed(float2 posR, float2 posG, float2 posB, float blurR, float2 invFb) {\n"
            "  if (blurR < 0.65) {\n"
            "    float r = backdropTex.SampleLevel(sampler0, clamp(posR, ClampMinMax.xy, ClampMinMax.zw) * invFb, 0).r;\n"
            "    float g = backdropTex.SampleLevel(sampler0, clamp(posG, ClampMinMax.xy, ClampMinMax.zw) * invFb, 0).g;\n"
            "    float b = backdropTex.SampleLevel(sampler0, clamp(posB, ClampMinMax.xy, ClampMinMax.zw) * invFb, 0).b;\n"
            "    return float3(r, g, b);\n"
            "  }\n"
            "  // Smooth 35-tap 3-ring Gaussian disk (zero ghost ringing, creamy iOS 26 frosted clarity)\n"
            "  float3 acc = float3(0.0, 0.0, 0.0);\n"
            "  float wsum = 1.0;\n"
            "  acc.r += backdropTex.SampleLevel(sampler0, clamp(posR, ClampMinMax.xy, ClampMinMax.zw) * invFb, 0).r;\n"
            "  acc.g += backdropTex.SampleLevel(sampler0, clamp(posG, ClampMinMax.xy, ClampMinMax.zw) * invFb, 0).g;\n"
            "  acc.b += backdropTex.SampleLevel(sampler0, clamp(posB, ClampMinMax.xy, ClampMinMax.zw) * invFb, 0).b;\n"
            "  const float w1 = 0.78;\n"
            "  [unroll]\n"
            "  for (int i = 0; i < 6; i++) {\n"
            "    float ang = (float)i * 1.04719755 + 0.26179939;\n"
            "    float2 off = float2(cos(ang), sin(ang)) * (blurR * 0.34);\n"
            "    acc.r += w1 * backdropTex.SampleLevel(sampler0, clamp(posR + off, ClampMinMax.xy, ClampMinMax.zw) * invFb, 0).r;\n"
            "    acc.g += w1 * backdropTex.SampleLevel(sampler0, clamp(posG + off, ClampMinMax.xy, ClampMinMax.zw) * invFb, 0).g;\n"
            "    acc.b += w1 * backdropTex.SampleLevel(sampler0, clamp(posB + off, ClampMinMax.xy, ClampMinMax.zw) * invFb, 0).b;\n"
            "    wsum += w1;\n"
            "  }\n"
            "  const float w2 = 0.42;\n"
            "  [unroll]\n"
            "  for (int k = 0; k < 12; k++) {\n"
            "    float ang = (float)k * 0.52359878 + 0.13089969;\n"
            "    float2 off = float2(cos(ang), sin(ang)) * (blurR * 0.67);\n"
            "    acc.r += w2 * backdropTex.SampleLevel(sampler0, clamp(posR + off, ClampMinMax.xy, ClampMinMax.zw) * invFb, 0).r;\n"
            "    acc.g += w2 * backdropTex.SampleLevel(sampler0, clamp(posG + off, ClampMinMax.xy, ClampMinMax.zw) * invFb, 0).g;\n"
            "    acc.b += w2 * backdropTex.SampleLevel(sampler0, clamp(posB + off, ClampMinMax.xy, ClampMinMax.zw) * invFb, 0).b;\n"
            "    wsum += w2;\n"
            "  }\n"
            "  const float w3 = 0.14;\n"
            "  [unroll]\n"
            "  for (int j = 0; j < 16; j++) {\n"
            "    float ang = (float)j * 0.39269908;\n"
            "    float2 off = float2(cos(ang), sin(ang)) * blurR;\n"
            "    acc.r += w3 * backdropTex.SampleLevel(sampler0, clamp(posR + off, ClampMinMax.xy, ClampMinMax.zw) * invFb, 0).r;\n"
            "    acc.g += w3 * backdropTex.SampleLevel(sampler0, clamp(posG + off, ClampMinMax.xy, ClampMinMax.zw) * invFb, 0).g;\n"
            "    acc.b += w3 * backdropTex.SampleLevel(sampler0, clamp(posB + off, ClampMinMax.xy, ClampMinMax.zw) * invFb, 0).b;\n"
            "    wsum += w3;\n"
            "  }\n"
            "  return acc / wsum;\n"
            "}\n"
            "float4 main(PS_IN input) : SV_Target {\n"
            "  float2 fbSize = max(Params0.xy, float2(1.0, 1.0));\n"
            "  float2 invFb = 1.0 / fbSize;\n"
            "  float2 halfSize = max(0.5 * (RectMinMax.zw - RectMinMax.xy), float2(1.0, 1.0));\n"
            "  float2 q = input.localPos;\n"
            "  float smoothK = Params0.z;\n"
            "  float4 surfTint;\n"
            "  float sd = evalSurfaceSD(q, halfSize, CornerRadii, smoothK, surfTint);\n"
            "  float edgeAA = smoothstep(0.75, -0.75, sd);\n"
            "  if (edgeAA <= 0.001) discard;\n"
            "  float eps = 0.75;\n"
            "  float gx = evalSurfaceSDOnly(q + float2(eps, 0.0), halfSize, CornerRadii, smoothK) - evalSurfaceSDOnly(q - float2(eps, 0.0), halfSize, CornerRadii, smoothK);\n"
            "  float gy = evalSurfaceSDOnly(q + float2(0.0, eps), halfSize, CornerRadii, smoothK) - evalSurfaceSDOnly(q - float2(0.0, eps), halfSize, CornerRadii, smoothK);\n"
            "  float2 grad = normalize(float2(gx, gy) + float2(1e-5, 0.0));\n"
            "  // True Snell's Law converging convex lens refraction (iOS 26 / Twin LENS_SHADER):\n"
            "  // Works identically on unwarped, warped/tilted, and C2 smooth-min fused metaball glass!\n"
            "  float refrH = min(max(Params1.x, 1.0), min(halfSize.x, halfSize.y));\n"
            "  float refrAmt = Params1.y;\n"
            "  float depthEff = (MetaParams.x > 1.5) ? 0.0 : Params1.z;\n"
            "  float chromAb = Params1.w;\n"
            "  float edgeDist = max(-sd, 0.0);\n"
            "  float rimT = clamp(1.0 - edgeDist / refrH, 0.0, 1.0);\n"
            "  float edgeMag = (edgeDist < refrH) ? ((1.0 - sqrt(max(1.0 - rimT * rimT, 0.0))) * refrAmt) : 0.0;\n"
            "  float2 dirC = q / max(length(q), 1.0);\n"
            "  float2 optGradLocal = normalize(grad + depthEff * 0.28 * dirC);\n"
            "  float2 optGradScreen = optGradLocal.x * Basis.xy + optGradLocal.y * Basis.zw;\n"
            "  float2 dispVec = -edgeMag * optGradScreen;\n"
            "  // Authentic optical RGB chromatic dispersion strictly inside the curved bezel (n_R < n_G < n_B)\n"
            "  float disp = chromAb * 0.48 * rimT;\n"
            "  float2 perpScreen = float2(-optGradScreen.y, optGradScreen.x);\n"
            "  float2 tangShift = perpScreen * (edgeMag * chromAb * 0.10 * rimT);\n"
            "  float2 posR = input.fbPos + dispVec * (1.0 - disp) - tangShift;\n"
            "  float2 posG = input.fbPos + dispVec;\n"
            "  float2 posB = input.fbPos + dispVec * (1.0 + disp) + tangShift;\n"
            "  // Crystal iOS 26 glass profile: smooth frosted interior + ultra-clear optical bezel rim\n"
            "  float localBlur = Params0.w * lerp(1.0, 0.14, rimT * rimT);\n"
            "  float3 rgb = sampleBlurredDispersed(posR, posG, posB, localBlur, invFb);\n"
            "  // Real surrounding-light bezel refraction: sample ambient backdrop just outside the glass rim\n"
            "  float envDist = refrH * 0.85 + 4.0;\n"
            "  float2 envPos = clamp(input.fbPos + optGradScreen * envDist, ClampMinMax.xy, ClampMinMax.zw);\n"
            "  float3 envCol = backdropTex.SampleLevel(sampler0, envPos * invFb, 0).rgb;\n"
            "  const float3 LUMA_W = float3(0.2126, 0.7152, 0.0722);\n"
            "  float envL = dot(envCol, LUMA_W);\n"
            "  float3 envSat = saturate(lerp(float3(envL, envL, envL), envCol, 1.45));\n"
            "  // Gentle luminance mapping + luminous vibrancy + blue-noise dither\n"
            "  float l1 = dot(rgb, LUMA_W);\n"
            "  float mappedL = bezierMap(clamp(l1, 0.0, 1.0), LuminanceCurve);\n"
            "  rgb = lerp(rgb, float3(mappedL, mappedL, mappedL), Params2.y);\n"
            "  float l2 = dot(rgb, LUMA_W);\n"
            "  rgb = lerp(float3(l2, l2, l2), rgb, Params2.x);\n"
            "  float ign = frac(52.9829189 * frac(dot(input.fbPos, float2(0.06711056, 0.00583715)))) - 0.5;\n"
            "  rgb += float3(Params2.z + ign * (1.0 / 255.0), Params2.z + ign * (1.0 / 255.0), Params2.z + ign * (1.0 / 255.0));\n"
            "  // Subtle ambient bezel caustic from surrounding colors (zero fake rainbow on neutral backgrounds!)\n"
            "  float envChroma = max(envSat.r, max(envSat.g, envSat.b)) - min(envSat.r, min(envSat.g, envSat.b));\n"
            "  float envBevel = smoothstep(max(refrH * 0.65, 2.0), 0.0, edgeDist) * rimT;\n"
            "  rgb = lerp(rgb, max(rgb, envSat), envBevel * clamp(0.18 + chromAb * 0.22, 0.0, 0.36) * saturate(envChroma * 1.8));\n"
            "  // Translucent crystal tint (smoothly blended across metaball concave necks!)\n"
            "  rgb = lerp(rgb, surfTint.rgb, surfTint.a);\n"
            "  // Razor-thin dual-edge directional Fresnel specular rim tinted gently by refracted surrounding light\n"
            "  float2 gradWorld = normalize(grad.x * Basis.xy + grad.y * Basis.zw + float2(1e-5, 0.0));\n"
            "  float2 lightDir = float2(cos(Params2.w), sin(Params2.w));\n"
            "  float ndl = dot(gradWorld, lightDir);\n"
            "  float primSpec = pow(max(ndl, 0.0), max(Params3.x, 0.5));\n"
            "  float backSpec = 0.32 * pow(max(-ndl, 0.0), max(Params3.x * 1.15, 0.5));\n"
            "  float rimBand = smoothstep(1.45, 0.0, edgeDist);\n"
            "  float topSheen = (MetaParams.x > 0.5)\n"
            "    ? (smoothstep(12.0, 0.0, edgeDist) * max(-gradWorld.y, 0.0) * 0.055)\n"
            "    : (smoothstep(min(halfSize.y * 0.48, 14.0), 0.0, max(q.y + halfSize.y, 0.0)) * 0.04);\n"
            "  float3 rimCol = lerp(float3(1.0, 1.0, 1.0), saturate(envSat * 1.15 + 0.25), 0.42 * saturate(envChroma * 1.6 + 0.18));\n"
            "  rgb += rimCol * (rimBand * (0.12 + 0.88 * (primSpec + backSpec)) * Params3.y) + float3(1.0, 1.0, 1.0) * topSheen;\n"
            "  // Subtle inner edge depth shadow opposite light direction\n"
            "  float innerSh = smoothstep(max(refrH * 0.42, 2.5), 0.0, edgeDist) * max(-ndl, 0.0) * Params3.z;\n"
            "  rgb *= (1.0 - innerSh);\n"
            "  return float4(saturate(rgb), edgeAA * Params3.w);\n"
            "}\n";

        ID3DBlob* vsBlob = nullptr;
        ID3DBlob* psBlob = nullptr;
        if (SUCCEEDED(D3DCompile(lgVertexShader, strlen(lgVertexShader), nullptr, nullptr, nullptr, "main", "vs_4_0", 0, 0, &vsBlob, nullptr)))
        {
            bd->pd3dDevice->CreateVertexShader(vsBlob->GetBufferPointer(), vsBlob->GetBufferSize(), nullptr, &bd->pLiquidGlassVS);
            vsBlob->Release();
        }
        if (SUCCEEDED(D3DCompile(lgPixelShader, strlen(lgPixelShader), nullptr, nullptr, nullptr, "main", "ps_4_0", 0, 0, &psBlob, nullptr)))
        {
            bd->pd3dDevice->CreatePixelShader(psBlob->GetBufferPointer(), psBlob->GetBufferSize(), nullptr, &bd->pLiquidGlassPS);
            psBlob->Release();
        }
        if (bd->pLiquidGlassVS && bd->pLiquidGlassPS)
        {
            D3D11_BUFFER_DESC cbDesc = {};
            cbDesc.ByteWidth = sizeof(LIQUID_GLASS_CONSTANT_BUFFER_DX11);
            cbDesc.Usage = D3D11_USAGE_DYNAMIC;
            cbDesc.BindFlags = D3D11_BIND_CONSTANT_BUFFER;
            cbDesc.CPUAccessFlags = D3D11_CPU_ACCESS_WRITE;
            bd->pd3dDevice->CreateBuffer(&cbDesc, nullptr, &bd->pLiquidGlassCB);
        }
    }

    return true;
}

void    ImGui_ImplDX11_InvalidateDeviceObjects()
{
    ImGui_ImplDX11_Data* bd = ImGui_ImplDX11_GetBackendData();
    if (!bd->pd3dDevice)
        return;

    // Destroy all textures
    for (ImTextureData* tex : ImGui::GetPlatformIO().Textures)
        if (tex->RefCount == 1)
            ImGui_ImplDX11_DestroyTexture(tex);

    if (bd->pBackdropSRV)           { bd->pBackdropSRV->Release(); bd->pBackdropSRV = nullptr; }
    if (bd->pBackdropTex)           { bd->pBackdropTex->Release(); bd->pBackdropTex = nullptr; }
    bd->BackdropWidth = bd->BackdropHeight = 0;
    if (bd->pLiquidGlassCB)         { bd->pLiquidGlassCB->Release(); bd->pLiquidGlassCB = nullptr; }
    if (bd->pLiquidGlassPS)         { bd->pLiquidGlassPS->Release(); bd->pLiquidGlassPS = nullptr; }
    if (bd->pLiquidGlassVS)         { bd->pLiquidGlassVS->Release(); bd->pLiquidGlassVS = nullptr; }
    if (bd->pTexSamplerLinear)      { bd->pTexSamplerLinear->Release(); bd->pTexSamplerLinear = nullptr; }
    if (bd->pTexSamplerNearest)     { bd->pTexSamplerNearest->Release(); bd->pTexSamplerNearest = nullptr; }
    if (bd->pIB)                    { bd->pIB->Release(); bd->pIB = nullptr; }
    if (bd->pVB)                    { bd->pVB->Release(); bd->pVB = nullptr; }
    if (bd->pBlendState)            { bd->pBlendState->Release(); bd->pBlendState = nullptr; }
    if (bd->pDepthStencilState)     { bd->pDepthStencilState->Release(); bd->pDepthStencilState = nullptr; }
    if (bd->pRasterizerState)       { bd->pRasterizerState->Release(); bd->pRasterizerState = nullptr; }
    if (bd->pPixelShader)           { bd->pPixelShader->Release(); bd->pPixelShader = nullptr; }
    if (bd->pVertexConstantBuffer)  { bd->pVertexConstantBuffer->Release(); bd->pVertexConstantBuffer = nullptr; }
    if (bd->pInputLayout)           { bd->pInputLayout->Release(); bd->pInputLayout = nullptr; }
    if (bd->pVertexShader)          { bd->pVertexShader->Release(); bd->pVertexShader = nullptr; }
}

bool    ImGui_ImplDX11_Init(ID3D11Device* device, ID3D11DeviceContext* device_context)
{
    ImGuiIO& io = ImGui::GetIO();
    IMGUI_CHECKVERSION();
    IM_ASSERT(io.BackendRendererUserData == nullptr && "Already initialized a renderer backend!");

    // Setup backend capabilities flags
    ImGui_ImplDX11_Data* bd = IM_NEW(ImGui_ImplDX11_Data)();
    io.BackendRendererUserData = (void*)bd;
    io.BackendRendererName = "imgui_impl_dx11";
    io.BackendFlags |= ImGuiBackendFlags_RendererHasVtxOffset;  // We can honor the ImDrawCmd::VtxOffset field, allowing for large meshes.
    io.BackendFlags |= ImGuiBackendFlags_RendererHasTextures;   // We can honor ImGuiPlatformIO::Textures[] requests during render.
    io.BackendFlags |= ImGuiBackendFlags_RendererHasLiquidGlass;// Real-time GPU optical Liquid Glass backdrop refraction & chromatic dispersion.

    ImGuiPlatformIO& platform_io = ImGui::GetPlatformIO();
    platform_io.Renderer_TextureMaxWidth = platform_io.Renderer_TextureMaxHeight = D3D11_REQ_TEXTURE2D_U_OR_V_DIMENSION;
    platform_io.DrawCallback_ResetRenderState = ImGui_ImplDX11_DrawCallback_ResetRenderState;
    platform_io.DrawCallback_SetSamplerLinear = ImGui_ImplDX11_DrawCallback_SetSamplerLinear;
    platform_io.DrawCallback_SetSamplerNearest = ImGui_ImplDX11_DrawCallback_SetSamplerNearest;

    // Get factory from device
    IDXGIDevice* pDXGIDevice = nullptr;
    IDXGIAdapter* pDXGIAdapter = nullptr;
    IDXGIFactory* pFactory = nullptr;

    if (device->QueryInterface(IID_PPV_ARGS(&pDXGIDevice)) == S_OK)
        if (pDXGIDevice->GetParent(IID_PPV_ARGS(&pDXGIAdapter)) == S_OK)
            if (pDXGIAdapter->GetParent(IID_PPV_ARGS(&pFactory)) == S_OK)
            {
                bd->pd3dDevice = device;
                bd->pd3dDeviceContext = device_context;
                bd->pFactory = pFactory;
            }
    if (pDXGIDevice) pDXGIDevice->Release();
    if (pDXGIAdapter) pDXGIAdapter->Release();
    bd->pd3dDevice->AddRef();
    bd->pd3dDeviceContext->AddRef();

    return true;
}

void ImGui_ImplDX11_Shutdown()
{
    ImGui_ImplDX11_Data* bd = ImGui_ImplDX11_GetBackendData();
    IM_ASSERT(bd != nullptr && "No renderer backend to shutdown, or already shutdown?");
    ImGuiIO& io = ImGui::GetIO();
    ImGuiPlatformIO& platform_io = ImGui::GetPlatformIO();

    ImGui_ImplDX11_InvalidateDeviceObjects();
    if (bd->pFactory)             { bd->pFactory->Release(); }
    if (bd->pd3dDevice)           { bd->pd3dDevice->Release(); }
    if (bd->pd3dDeviceContext)    { bd->pd3dDeviceContext->Release(); }

    io.BackendRendererName = nullptr;
    io.BackendRendererUserData = nullptr;
    io.BackendFlags &= ~(ImGuiBackendFlags_RendererHasVtxOffset | ImGuiBackendFlags_RendererHasTextures | ImGuiBackendFlags_RendererHasLiquidGlass);
    platform_io.ClearRendererHandlers();
    IM_DELETE(bd);
}

void ImGui_ImplDX11_NewFrame()
{
    ImGui_ImplDX11_Data* bd = ImGui_ImplDX11_GetBackendData();
    IM_ASSERT(bd != nullptr && "Context or backend not initialized! Did you call ImGui_ImplDX11_Init()?");

    if (!bd->pVertexShader)
        if (!ImGui_ImplDX11_CreateDeviceObjects())
            IM_ASSERT(0 && "ImGui_ImplDX11_CreateDeviceObjects() failed!");
}

//-----------------------------------------------------------------------------

#endif // #ifndef IMGUI_DISABLE
