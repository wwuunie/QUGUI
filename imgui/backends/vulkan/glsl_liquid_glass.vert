#version 450 core

layout(set = 0, binding = 0) uniform LiquidGlassUBO
{
    vec4 uRect;             // xy=min, zw=max (framebuffer px)
    vec4 uClampMinMax;      // xy=clampMin, zw=clampMax (framebuffer px)
    vec4 uRadii;            // TL, TR, BR, BL
    vec4 uParams0;          // fbW, fbH, cornerSmoothing, blurRadius
    vec4 uParams1;          // refrH, refrAmt, depthEffect, chromAb
    vec4 uParams2;          // saturation, lumaMapIntensity, brightness, highlightAngle
    vec4 uParams3;          // highlightFalloff, rimAlpha, innerShadowAlpha, opacity
    vec4 uLumaCurve;        // c0..c3
    vec4 uTintColor;        // rgba
    vec4 uFlags;            // x=hasBackdrop, y=backdropInvW, z=backdropInvH, w=reserved
    vec4 uBasis;            // xy=BasisX, zw=BasisY
    vec4 uMetaParams;       // x=shapeCount, y=metaballSmoothness, z=0, w=0
    vec4 uMetaShapes[8];    // xy=localCenter, zw=halfSize
    vec4 uMetaRadii[8];     // x=radius
    vec4 uMetaTints[8];     // rgba
} ubo;

layout(location = 0) out vec2 vFbPos;
layout(location = 1) out vec2 vLocalPos;

out gl_PerVertex
{
    vec4 gl_Position;
};

void main()
{
    const vec2 kQuad[6] = vec2[6](
        vec2(0.0, 0.0), vec2(1.0, 0.0), vec2(1.0, 1.0),
        vec2(0.0, 0.0), vec2(1.0, 1.0), vec2(0.0, 1.0)
    );
    vec2 unitPos = kQuad[gl_VertexIndex];
    vec4 rect = ubo.uRect;
    vec2 fbSize = max(ubo.uParams0.xy, vec2(1.0));
    vec4 basis = ubo.uBasis;
    vec2 center = 0.5 * (rect.xy + rect.zw);
    vec2 halfSize = max(0.5 * (rect.zw - rect.xy), vec2(1.0));
    vec2 localPos = (unitPos * 2.0 - 1.0) * halfSize;
    vec2 fbPos = center + localPos.x * basis.xy + localPos.y * basis.zw;
    vFbPos = fbPos;
    vLocalPos = localPos;
    float ndcX = (fbPos.x / fbSize.x) * 2.0 - 1.0;
    float ndcY = (fbPos.y / fbSize.y) * 2.0 - 1.0;
    gl_Position = vec4(ndcX, ndcY, 0.0, 1.0);
}
