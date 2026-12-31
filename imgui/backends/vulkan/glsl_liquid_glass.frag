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

layout(set = 0, binding = 1) uniform sampler2D uBackdropTex;

layout(location = 0) in vec2 vFbPos;
layout(location = 1) in vec2 vLocalPos;

layout(location = 0) out vec4 Out_Color;

float radiusAt(vec2 q, vec4 radii)
{
    if (q.x >= 0.0) return (q.y <= 0.0) ? radii.y : radii.z;
    return (q.y <= 0.0) ? radii.x : radii.w;
}

float sdContinuousRect(vec2 q, vec2 halfSize, vec4 radii, float smoothK)
{
    float minH = min(halfSize.x, halfSize.y);
    float r = min(radiusAt(q, radii), minH);
    float p = min(r * (1.0 + 0.88 * clamp(smoothK, 0.0, 1.0)), minH);
    if (p > r * 1.02 && r > 1.0)
    {
        float dr = clamp(0.29289322 * (r / p), 0.05, 0.45);
        float n = -0.69314718 / log(1.0 - dr);
        vec2 d = abs(q) - (halfSize - vec2(p));
        if (d.x > 0.0 && d.y > 0.0)
        {
            vec2 u = d / p;
            float lp = pow(pow(max(u.x, 1e-5), n) + pow(max(u.y, 1e-5), n), 1.0 / n);
            return (lp - 1.0) * p;
        }
        return max(d.x, d.y) - p;
    }
    vec2 c = abs(q) - (halfSize - vec2(r));
    return length(max(c, 0.0)) - r + min(max(c.x, c.y), 0.0);
}

vec2 sminCubic(float a, float b, float k)
{
    if (k <= 0.001) return (a < b) ? vec2(a, 0.0) : vec2(b, 1.0);
    float h = max(k - abs(a - b), 0.0) / k;
    float m = h * h * h * 0.5;
    float s = m * k * (1.0 / 3.0);
    return (a < b) ? vec2(a - s, m) : vec2(b - s, 1.0 - m);
}

float evalSurfaceSD(vec2 q, vec2 halfSize, vec4 radii, float smoothK, vec4 baseTint, out vec4 outTint)
{
    int cnt = int(ubo.uMetaParams.x + 0.5);
    if (cnt <= 0)
    {
        outTint = baseTint;
        return sdContinuousRect(q, halfSize, radii, smoothK);
    }
    float k = ubo.uMetaParams.y;
    vec4 s0 = ubo.uMetaShapes[0];
    float r0 = ubo.uMetaRadii[0].x;
    float d = sdContinuousRect(q - s0.xy, max(s0.zw, vec2(1.0)), vec4(r0), smoothK);
    vec4 tc = ubo.uMetaTints[0];
    for (int i = 1; i < 8; i++)
    {
        if (i >= cnt) break;
        vec4 si = ubo.uMetaShapes[i];
        float ri = ubo.uMetaRadii[i].x;
        float di = sdContinuousRect(q - si.xy, max(si.zw, vec2(1.0)), vec4(ri), smoothK);
        vec2 sm = sminCubic(d, di, k);
        d = sm.x;
        tc = mix(tc, ubo.uMetaTints[i], sm.y);
    }
    outTint = tc;
    return d;
}

float evalSurfaceSDOnly(vec2 q, vec2 halfSize, vec4 radii, float smoothK, vec4 baseTint)
{
    vec4 dummyTint;
    return evalSurfaceSD(q, halfSize, radii, smoothK, baseTint, dummyTint);
}

float bezierMap(float x, vec4 cv)
{
    float ix = 1.0 - x;
    return ix * ix * ix * cv.x + 3.0 * ix * ix * x * cv.y + 3.0 * ix * x * x * cv.z + x * x * x * cv.w;
}

vec2 fbToUv(vec2 p, vec4 clampMM, vec2 invFb)
{
    vec2 s = clamp(p, clampMM.xy, clampMM.zw);
    return vec2(s.x * invFb.x, s.y * invFb.y);
}

vec3 sampleBlurredDispersed(vec2 posR, vec2 posG, vec2 posB, float blurR, vec4 clampMM, vec2 invFb)
{
    if (blurR < 0.65)
    {
        return vec3(texture(uBackdropTex, fbToUv(posR, clampMM, invFb)).r,
                    texture(uBackdropTex, fbToUv(posG, clampMM, invFb)).g,
                    texture(uBackdropTex, fbToUv(posB, clampMM, invFb)).b);
    }
    vec3 acc = vec3(texture(uBackdropTex, fbToUv(posR, clampMM, invFb)).r,
                    texture(uBackdropTex, fbToUv(posG, clampMM, invFb)).g,
                    texture(uBackdropTex, fbToUv(posB, clampMM, invFb)).b);
    float wsum = 1.0;
    for (int i = 0; i < 6; i++)
    {
        float ang = float(i) * 1.04719755 + 0.26179939;
        vec2 off = vec2(cos(ang), sin(ang)) * (blurR * 0.34);
        acc.r += 0.78 * texture(uBackdropTex, fbToUv(posR + off, clampMM, invFb)).r;
        acc.g += 0.78 * texture(uBackdropTex, fbToUv(posG + off, clampMM, invFb)).g;
        acc.b += 0.78 * texture(uBackdropTex, fbToUv(posB + off, clampMM, invFb)).b;
        wsum += 0.78;
    }
    for (int k = 0; k < 12; k++)
    {
        float ang = float(k) * 0.52359878 + 0.13089969;
        vec2 off = vec2(cos(ang), sin(ang)) * (blurR * 0.67);
        acc.r += 0.42 * texture(uBackdropTex, fbToUv(posR + off, clampMM, invFb)).r;
        acc.g += 0.42 * texture(uBackdropTex, fbToUv(posG + off, clampMM, invFb)).g;
        acc.b += 0.42 * texture(uBackdropTex, fbToUv(posB + off, clampMM, invFb)).b;
        wsum += 0.42;
    }
    for (int j = 0; j < 16; j++)
    {
        float ang = float(j) * 0.39269908;
        vec2 off = vec2(cos(ang), sin(ang)) * blurR;
        acc.r += 0.14 * texture(uBackdropTex, fbToUv(posR + off, clampMM, invFb)).r;
        acc.g += 0.14 * texture(uBackdropTex, fbToUv(posG + off, clampMM, invFb)).g;
        acc.b += 0.14 * texture(uBackdropTex, fbToUv(posB + off, clampMM, invFb)).b;
        wsum += 0.14;
    }
    return acc / wsum;
}

void main()
{
    vec4 rect = ubo.uRect;
    vec4 clampMM = ubo.uClampMinMax;
    vec4 radii = ubo.uRadii;
    vec4 p0 = ubo.uParams0;
    vec4 p1 = ubo.uParams1;
    vec4 p2 = ubo.uParams2;
    vec4 p3 = ubo.uParams3;
    vec4 lumaCv = ubo.uLumaCurve;
    vec4 tintCol = ubo.uTintColor;
    vec4 basis = ubo.uBasis;
    vec2 invFb = (ubo.uFlags.y > 0.0 && ubo.uFlags.z > 0.0) ? ubo.uFlags.yz : (1.0 / max(p0.xy, vec2(1.0)));
    vec2 halfSize = max(0.5 * (rect.zw - rect.xy), vec2(1.0));
    vec2 q = vLocalPos;

    vec4 surfTint;
    float sd = evalSurfaceSD(q, halfSize, radii, p0.z, tintCol, surfTint);
    float edgeAA = smoothstep(0.75, -0.75, sd);
    if (edgeAA <= 0.001) discard;

    float eps = 0.75;
    float gx = evalSurfaceSDOnly(q + vec2(eps, 0.0), halfSize, radii, p0.z, tintCol) - evalSurfaceSDOnly(q - vec2(eps, 0.0), halfSize, radii, p0.z, tintCol);
    float gy = evalSurfaceSDOnly(q + vec2(0.0, eps), halfSize, radii, p0.z, tintCol) - evalSurfaceSDOnly(q - vec2(0.0, eps), halfSize, radii, p0.z, tintCol);
    vec2 grad = normalize(vec2(gx, gy) + vec2(1e-5, 0.0));

    float refrH = min(max(p1.x, 1.0), min(halfSize.x, halfSize.y));
    float refrAmt = p1.y;
    float depthEff = (ubo.uMetaParams.x > 1.5) ? 0.0 : p1.z;
    float chromAb = p1.w;
    float edgeDist = max(-sd, 0.0);
    float rimT = clamp(1.0 - edgeDist / refrH, 0.0, 1.0);

    vec2 gradWorld = normalize(grad.x * basis.xy + grad.y * basis.zw + vec2(1e-5, 0.0));
    vec2 lightDir = vec2(cos(p2.w), sin(p2.w));
    float ndl = dot(gradWorld, lightDir);
    float primSpec = pow(max(ndl, 0.0), max(p3.x, 0.5));
    float backSpec = 0.32 * pow(max(-ndl, 0.0), max(p3.x * 1.15, 0.5));
    float rimBand = smoothstep(1.45, 0.0, edgeDist);
    float topSheen = (ubo.uMetaParams.x > 0.5)
        ? (smoothstep(12.0, 0.0, edgeDist) * max(-gradWorld.y, 0.0) * 0.055)
        : (smoothstep(min(halfSize.y * 0.48, 14.0), 0.0, max(q.y + halfSize.y, 0.0)) * 0.04);

    // Graceful procedural glass fallback when caller did not bind a captured backdrop image
    if (ubo.uFlags.x < 0.5)
    {
        float rimGlow = rimBand * (0.14 + 0.86 * (primSpec + backSpec)) * p3.y;
        float bezelShade = smoothstep(max(refrH * 0.55, 2.5), 0.0, edgeDist) * 0.10;
        vec3 baseCol = surfTint.rgb + vec3(rimGlow + topSheen + bezelShade * max(ndl, 0.0));
        float baseAlpha = clamp(max(surfTint.a, 0.22) + rimGlow * 0.65, 0.0, 0.96);
        Out_Color = vec4(clamp(baseCol, 0.0, 1.0), edgeAA * baseAlpha * p3.w);
        return;
    }

    float edgeMag = (edgeDist < refrH) ? ((1.0 - sqrt(max(1.0 - rimT * rimT, 0.0))) * refrAmt) : 0.0;
    vec2 dirC = q / max(length(q), 1.0);
    vec2 optGradLocal = normalize(grad + depthEff * 0.28 * dirC);
    vec2 optGradScreen = optGradLocal.x * basis.xy + optGradLocal.y * basis.zw;
    vec2 dispVec = -edgeMag * optGradScreen;
    float disp = chromAb * 0.48 * rimT;
    vec2 perpScreen = vec2(-optGradScreen.y, optGradScreen.x);
    vec2 tangShift = perpScreen * (edgeMag * chromAb * 0.10 * rimT);
    vec2 posR = vFbPos + dispVec * (1.0 - disp) - tangShift;
    vec2 posG = vFbPos + dispVec;
    vec2 posB = vFbPos + dispVec * (1.0 + disp) + tangShift;
    float localBlur = p0.w * mix(1.0, 0.14, rimT * rimT);
    vec3 rgb = sampleBlurredDispersed(posR, posG, posB, localBlur, clampMM, invFb);

    float envDist = refrH * 0.85 + 4.0;
    vec3 envCol = texture(uBackdropTex, fbToUv(vFbPos + optGradScreen * envDist, clampMM, invFb)).rgb;
    const vec3 LUMA_W = vec3(0.2126, 0.7152, 0.0722);
    float envL = dot(envCol, LUMA_W);
    vec3 envSat = clamp(mix(vec3(envL), envCol, 1.45), 0.0, 1.0);

    float l1 = dot(rgb, LUMA_W);
    float mappedL = bezierMap(clamp(l1, 0.0, 1.0), lumaCv);
    rgb = mix(rgb, vec3(mappedL), p2.y);
    float l2 = dot(rgb, LUMA_W);
    rgb = mix(vec3(l2), rgb, p2.x);
    float ign = fract(52.9829189 * fract(dot(vFbPos, vec2(0.06711056, 0.00583715)))) - 0.5;
    rgb += vec3(p2.z + ign * (1.0 / 255.0));

    float envChroma = max(envSat.r, max(envSat.g, envSat.b)) - min(envSat.r, min(envSat.g, envSat.b));
    float envBevel = smoothstep(max(refrH * 0.65, 2.0), 0.0, edgeDist) * rimT;
    rgb = mix(rgb, max(rgb, envSat), envBevel * clamp(0.18 + chromAb * 0.22, 0.0, 0.36) * clamp(envChroma * 1.8, 0.0, 1.0));
    rgb = mix(rgb, surfTint.rgb, surfTint.a);

    vec3 rimCol = mix(vec3(1.0), clamp(envSat * 1.15 + 0.25, 0.0, 1.0), 0.42 * clamp(envChroma * 1.6 + 0.18, 0.0, 1.0));
    rgb += rimCol * (rimBand * (0.12 + 0.88 * (primSpec + backSpec)) * p3.y) + vec3(1.0) * topSheen;
    float innerSh = smoothstep(max(refrH * 0.42, 2.5), 0.0, edgeDist) * max(-ndl, 0.0) * p3.z;
    rgb *= (1.0 - innerSh);
    Out_Color = vec4(clamp(rgb, 0.0, 1.0), edgeAA * p3.w);
}
