# -*- coding: utf-8 -*-
"""
Standalone Game-Engine-Grade 3D Studio Viewport (v15.0 — Zero External Dependencies)
Runs 100% natively inside the single-file Windows EXE via GPU OpenGL 3.3 Core + 4x MSAA:
  - Planar Studio Floor Reflection (mirrored render pass + vertical attenuation)
  - 2048x2048 Rotated 16-Tap Poisson Disk PCF Soft Shadows + Base Contact AO
  - Cook-Torrance GGX PBR + Procedural Studio HDRI Softbox IBL + Satin Clearcoat
  - Anti-Aliased 3D-Printed PLA Micro-Layer Grain (white & caramel parts)
  - ACES Filmic Tone Mapping + 3 Built-in Visual Themes (Studio / Dark Showroom / CAD Wire)
  - Real-time Fading TCP Motion Trail Ribbon + 60 FPS Smooth Camera Inertia
  - Automatic Matplotlib 3D Safe Fallback on driverless VMs / RDP sessions
"""
import math
import ctypes
from collections import deque
import numpy as np

from PySide6.QtCore import Qt, QTimer, Signal, QPointF
from PySide6.QtWidgets import (
    QWidget, QVBoxLayout, QHBoxLayout, QLabel, QPushButton, QComboBox,
    QStackedWidget, QFrame
)

try:
    from PySide6.QtOpenGLWidgets import QOpenGLWidget
    from OpenGL import GL
    HAS_OPENGL = True
except Exception:
    QOpenGLWidget = QWidget
    GL = None
    HAS_OPENGL = False

import matplotlib
matplotlib.use("QtAgg")
from matplotlib.backends.backend_qtagg import FigureCanvasQTAgg
from matplotlib.figure import Figure

import robot_cad_model as rcm


# =====================================================================
# 1. Right-Handed 3D Matrix Math Utilities (OpenGL Column-Major Ready)
# =====================================================================
def mat4_perspective(fov_y_deg: float, aspect: float, near: float, far: float) -> np.ndarray:
    f = 1.0 / math.tan(math.radians(fov_y_deg) * 0.5)
    m = np.zeros((4, 4), dtype=np.float32)
    m[0, 0] = f / max(1e-4, aspect)
    m[1, 1] = f
    m[2, 2] = (far + near) / (near - far)
    m[2, 3] = (2.0 * far * near) / (near - far)
    m[3, 2] = -1.0
    return m


def mat4_ortho(left: float, right: float, bottom: float, top: float, near: float, far: float) -> np.ndarray:
    m = np.eye(4, dtype=np.float32)
    m[0, 0] = 2.0 / (right - left)
    m[1, 1] = 2.0 / (top - bottom)
    m[2, 2] = -2.0 / (far - near)
    m[0, 3] = -(right + left) / (right - left)
    m[1, 3] = -(top + bottom) / (top - bottom)
    m[2, 3] = -(far + near) / (far - near)
    return m


def mat4_look_at(eye, target, up=(0.0, 0.0, 1.0)) -> np.ndarray:
    eye = np.asarray(eye, dtype=np.float64)
    target = np.asarray(target, dtype=np.float64)
    up = np.asarray(up, dtype=np.float64)
    f = target - eye
    fn = np.linalg.norm(f)
    if fn < 1e-8:
        f = np.array([1.0, 0.0, 0.0])
    else:
        f /= fn
    s = np.cross(f, up)
    sn = np.linalg.norm(s)
    if sn < 1e-6:
        s = np.cross(f, np.array([0.0, 1.0, 0.0]))
        sn = max(1e-6, np.linalg.norm(s))
    s /= sn
    u = np.cross(s, f)
    m = np.eye(4, dtype=np.float32)
    m[0, :3] = s
    m[1, :3] = u
    m[2, :3] = -f
    m[0, 3] = -np.dot(s, eye)
    m[1, 3] = -np.dot(u, eye)
    m[2, 3] = np.dot(f, eye)
    return m


def to_gl_mat4(m: np.ndarray) -> np.ndarray:
    return np.ascontiguousarray(np.asarray(m, dtype=np.float32).T)


def to_gl_mat3(m: np.ndarray) -> np.ndarray:
    return np.ascontiguousarray(np.asarray(m, dtype=np.float32).T)


# =====================================================================
# 2. GLSL 330 Core Shaders (Unity URP / Studio-Grade PBR + Poisson Shadows + HDRI IBL)
# =====================================================================
DEPTH_VS = """#version 330 core
layout (location = 0) in vec3 aPos;
uniform mat4 uLightVP;
uniform mat4 uModel;
void main() {
    gl_Position = uLightVP * uModel * vec4(aPos, 1.0);
}
"""

DEPTH_FS = """#version 330 core
void main() {}
"""

BG_VS = """#version 330 core
out vec2 vUV;
void main() {
    vec2 pos[4] = vec2[](vec2(-1.0,-1.0), vec2(1.0,-1.0), vec2(-1.0,1.0), vec2(1.0,1.0));
    vUV = pos[gl_VertexID] * 0.5 + 0.5;
    gl_Position = vec4(pos[gl_VertexID], 0.999, 1.0);
}
"""

BG_FS = """#version 330 core
in vec2 vUV;
uniform int uTheme;   // 0 = Bright Studio, 1 = Dark Showroom, 2 = CAD Shaded+Wire
out vec4 FragColor;
void main() {
    vec3 col;
    if (uTheme == 1) {
        // Sleek Unity/Unreal Dark Tech Showroom cyclorama
        vec3 colBottom = vec3(0.06, 0.08, 0.11);
        vec3 colMid    = vec3(0.11, 0.14, 0.19);
        vec3 colTop    = vec3(0.04, 0.06, 0.09);
        col = mix(colBottom, colMid, smoothstep(0.0, 0.52, vUV.y));
        col = mix(col, colTop, smoothstep(0.52, 1.0, vUV.y));
        float glow = exp(-length((vUV - vec2(0.5, 0.44)) * vec2(1.4, 1.6)) * 2.2);
        col += vec3(0.04, 0.09, 0.14) * glow;
    } else {
        // Bright ABB OmniCore / Product Studio cyclorama
        vec3 colBottom = vec3(0.83, 0.86, 0.91);
        vec3 colTop    = vec3(0.96, 0.98, 1.00);
        col = mix(colBottom, colTop, smoothstep(0.0, 1.0, vUV.y));
        float d = length((vUV - vec2(0.5, 0.52)) * vec2(1.15, 1.0));
        col *= (1.0 - 0.09 * smoothstep(0.35, 1.15, d));
    }
    FragColor = vec4(col, 1.0);
}
"""

PBR_VS = """#version 330 core
layout (location = 0) in vec3 aPos;
layout (location = 1) in vec3 aNormal;
uniform mat4 uModel;
uniform mat3 uNormalMat;
uniform mat4 uVP;
uniform mat4 uLightVP;
out vec3 vWorldPos;
out vec3 vLocalPos;
out vec3 vNormal;
out vec4 vLightSpacePos;
void main() {
    vec4 wp = uModel * vec4(aPos, 1.0);
    vWorldPos = wp.xyz;
    vLocalPos = aPos;
    vNormal = normalize(uNormalMat * aNormal);
    vLightSpacePos = uLightVP * wp;
    gl_Position = uVP * wp;
}
"""

PBR_FS = """#version 330 core
in vec3 vWorldPos;
in vec3 vLocalPos;
in vec3 vNormal;
in vec4 vLightSpacePos;

uniform vec3 uCamPos;
uniform vec3 uAlbedo;
uniform float uMetallic;
uniform float uRoughness;
uniform float uPrintGrain;   // > 0 for 3D-printed PLA surfaces
uniform int uUseShadow;
uniform int uMirrorPass;     // 1 when rendering Z<0 planar floor reflection
uniform int uTheme;          // 0 = Bright Studio, 1 = Dark Showroom, 2 = CAD
uniform sampler2D uShadowMap;

out vec4 FragColor;

const float PI = 3.14159265359;

const vec2 POISSON_16[16] = vec2[](
    vec2(-0.94201624, -0.39906216), vec2( 0.94558609, -0.76890725),
    vec2(-0.09418410, -0.92938870), vec2( 0.34495938,  0.29387760),
    vec2(-0.91588581,  0.45771432), vec2(-0.81544232, -0.87912464),
    vec2(-0.38277543,  0.27676845), vec2( 0.97484398,  0.75648379),
    vec2( 0.44323325, -0.97511554), vec2( 0.53742981, -0.47373420),
    vec2(-0.26496911, -0.41893023), vec2( 0.79197514,  0.19090188),
    vec2(-0.24188840,  0.99706507), vec2(-0.81409955,  0.91437590),
    vec2( 0.19984126,  0.78641367), vec2( 0.14383161, -0.14100790)
);

float InterleavedGradientNoise(vec2 xy) {
    return fract(52.9829189 * fract(dot(xy, vec2(0.06711056, 0.00583715))));
}

float DistributionGGX(vec3 N, vec3 H, float roughness) {
    float a = roughness * roughness;
    float a2 = a * a;
    float NdotH = max(dot(N, H), 0.0);
    float denom = (NdotH * NdotH * (a2 - 1.0) + 1.0);
    return a2 / max(PI * denom * denom, 1e-5);
}

float GeometrySchlickGGX(float NdotV, float roughness) {
    float r = (roughness + 1.0);
    float k = (r * r) / 8.0;
    return NdotV / max(NdotV * (1.0 - k) + k, 1e-5);
}

float GeometrySmith(vec3 N, vec3 V, vec3 L, float roughness) {
    return GeometrySchlickGGX(max(dot(N, V), 0.0), roughness) *
           GeometrySchlickGGX(max(dot(N, L), 0.0), roughness);
}

vec3 FresnelSchlick(float cosTheta, vec3 F0) {
    return F0 + (1.0 - F0) * pow(clamp(1.0 - cosTheta, 0.0, 1.0), 5.0);
}

float CalcPoissonShadow(vec4 lsPos, vec3 N, vec3 L) {
    if (uUseShadow == 0) return 0.0;
    vec3 proj = lsPos.xyz / lsPos.w;
    proj = proj * 0.5 + 0.5;
    if (proj.z > 1.0 || proj.x < 0.0 || proj.x > 1.0 || proj.y < 0.0 || proj.y > 1.0)
        return 0.0;
    float bias = max(0.0020 * (1.0 - max(dot(N, L), 0.0)), 0.0007);
    float angle = InterleavedGradientNoise(gl_FragCoord.xy) * 6.2831853;
    float s = sin(angle), c = cos(angle);
    mat2 rot = mat2(c, -s, s, c);
    vec2 spread = 2.6 / vec2(textureSize(uShadowMap, 0));
    float shadow = 0.0;
    for (int i = 0; i < 16; ++i) {
        vec2 off = (rot * POISSON_16[i]) * spread;
        float pcfDepth = texture(uShadowMap, proj.xy + off).r;
        shadow += (proj.z - bias > pcfDepth) ? 1.0 : 0.0;
    }
    return shadow / 16.0;
}

vec3 EvalLight(vec3 N, vec3 V, vec3 L, vec3 radiance, vec3 albedo, float metallic, float roughness, vec3 F0) {
    vec3 H = normalize(V + L);
    float NDF = DistributionGGX(N, H, roughness);
    float G   = GeometrySmith(N, V, L, roughness);
    vec3  F   = FresnelSchlick(max(dot(H, V), 0.0), F0);
    vec3  spec = (NDF * G * F) / max(4.0 * max(dot(N, V), 0.0) * max(dot(N, L), 0.0), 0.001);
    vec3  kD   = (vec3(1.0) - F) * (1.0 - metallic);
    float NdotL = max(dot(N, L), 0.0);
    return (kD * albedo / PI + spec) * radiance * NdotL;
}

// Procedural Studio HDRI Softbox Cubemap Reflection
vec3 SampleStudioHDRI(vec3 R, float roughness, int theme) {
    float up = R.z * 0.5 + 0.5;
    vec3 sky   = (theme == 1) ? vec3(0.18, 0.24, 0.34) : vec3(0.86, 0.91, 0.98);
    vec3 floorC = (theme == 1) ? vec3(0.05, 0.06, 0.08) : vec3(0.36, 0.35, 0.33);
    vec3 env = mix(floorC, sky, smoothstep(0.15, 0.88, up));

    // Overhead studio lightbar softbox
    float softboxTop = smoothstep(0.68 - roughness * 0.35, 0.94, R.z);
    env += ((theme == 1) ? vec3(1.45, 1.55, 1.75) : vec3(1.65, 1.62, 1.58)) * softboxTop;

    // Warm key softbox window
    vec3 kDir = normalize(vec3(0.62, -0.52, 0.58));
    float keyPanel = pow(max(dot(R, kDir), 0.0), mix(28.0, 3.0, roughness));
    env += vec3(1.85, 1.72, 1.55) * keyPanel;

    // Cool rim studio strip
    vec3 rDir = normalize(vec3(-0.65, -0.58, 0.45));
    float rimPanel = pow(max(dot(R, rDir), 0.0), mix(22.0, 2.5, roughness));
    env += ((theme == 1) ? vec3(0.55, 1.10, 1.65) : vec3(0.75, 0.92, 1.15)) * rimPanel;
    return env;
}

vec3 ACESFilm(vec3 x) {
    float a = 2.51, b = 0.03, c = 2.43, d = 0.59, e = 0.14;
    return clamp((x * (a * x + b)) / (x * (c * x + d) + e), 0.0, 1.0);
}

void main() {
    if (uMirrorPass == 1 && vWorldPos.z > 0.2) discard;

    vec3 N = normalize(vNormal);
    vec3 V = normalize(uCamPos - vWorldPos);
    vec3 albedoLin = pow(uAlbedo, vec3(2.2));
    float rough = clamp(uRoughness, 0.08, 0.96);

    // Subtle tactile FDM 3D-print micro-layer grain on PLA surfaces (anti-aliased at distance)
    if (uPrintGrain > 0.01 && uMirrorPass == 0) {
        float fw = fwidth(vLocalPos.z);
        float grainMask = (1.0 - smoothstep(0.18, 0.85, fw)) * uPrintGrain;
        float wave = sin(vLocalPos.z * 13.5);
        N = normalize(N + vec3(0.0, 0.0, wave * 0.032 * grainMask));
        rough = clamp(rough + wave * 0.022 * grainMask, 0.08, 0.96);
    }

    vec3 F0 = mix(vec3(0.04), albedoLin, uMetallic);

    // 3-Point Studio Softbox Lighting (mirror Z during planar floor reflection pass)
    float zSign = (uMirrorPass == 1) ? -1.0 : 1.0;
    vec3 L_key  = normalize(vec3( 0.55, -0.45, 0.85 * zSign));
    vec3 L_fill = normalize(vec3(-0.72,  0.55, 0.45 * zSign));
    vec3 L_rim  = normalize(vec3(-0.35, -0.78, 0.52 * zSign));

    float shadow = (uMirrorPass == 1) ? 0.0 : CalcPoissonShadow(vLightSpacePos, N, L_key);

    vec3 keyCol  = (uTheme == 1) ? vec3(2.85, 2.70, 2.52) : vec3(2.60, 2.52, 2.42);
    vec3 fillCol = (uTheme == 1) ? vec3(0.58, 0.78, 1.05) : vec3(0.88, 0.95, 1.08);
    vec3 rimCol  = (uTheme == 1) ? vec3(0.95, 1.40, 1.85) : vec3(1.18, 1.22, 1.28);

    vec3 Lo = vec3(0.0);
    Lo += (1.0 - shadow * 0.72) * EvalLight(N, V, L_key,  keyCol,  albedoLin, uMetallic, rough, F0);
    Lo += EvalLight(N, V, L_fill, fillCol, albedoLin, uMetallic, rough, F0);
    Lo += EvalLight(N, V, L_rim,  rimCol,  albedoLin, uMetallic, rough, F0);

    // Subtle Satin Clearcoat highlight on matte PLA (adds realistic plastic sheen)
    if (uPrintGrain > 0.01) {
        vec3 Hc = normalize(V + L_key);
        float coatNDF = DistributionGGX(N, Hc, 0.24);
        float coatF = 0.04 + 0.96 * pow(1.0 - max(dot(Hc, V), 0.0), 5.0);
        Lo += (1.0 - shadow * 0.7) * vec3(coatNDF * coatF * 0.045) * keyCol * max(dot(N, L_key), 0.0);
    }

    // Studio Hemisphere Diffuse IBL + HDRI Specular Reflection
    float hemi = (N.z * zSign) * 0.5 + 0.5;
    vec3 skyDiff = (uTheme == 1) ? vec3(0.24, 0.30, 0.40) : vec3(0.70, 0.76, 0.84);
    vec3 gndDiff = (uTheme == 1) ? vec3(0.09, 0.10, 0.12) : vec3(0.34, 0.31, 0.28);
    vec3 envDiffuse = mix(gndDiff, skyDiff, hemi) * albedoLin * (1.0 - uMetallic * 0.78) * 0.58;

    vec3 R = reflect(-V, N);
    R.z *= zSign;
    vec3 envHDRI = SampleStudioHDRI(R, rough, uTheme);
    vec3 F_env = FresnelSchlick(max(dot(N, V), 0.0), F0);
    vec3 envSpec = F_env * envHDRI * (1.0 - rough * 0.72) * mix(0.45, 1.05, uMetallic);

    // Grounding ambient occlusion near workbench surface Z=0
    float hAbs = abs(vWorldPos.z);
    float floorAO = mix(0.72, 1.0, smoothstep(0.0, 24.0, hAbs));

    vec3 color = (envDiffuse + envSpec) * floorAO + Lo;
    color = ACESFilm(color * 1.08);
    color = pow(color, vec3(1.0 / 2.2));

    if (uMirrorPass == 1) {
        float hFade = exp(-hAbs * 0.0065);
        float rFade = 1.0 - smoothstep(230.0, 460.0, length(vWorldPos.xy));
        vec3 bgTint = (uTheme == 1) ? vec3(0.07, 0.09, 0.12) : vec3(0.86, 0.89, 0.93);
        color = mix(bgTint, color, clamp(hFade * rFade * 0.85, 0.0, 1.0));
    }
    FragColor = vec4(color, 1.0);
}
"""

FLOOR_VS = """#version 330 core
layout (location = 0) in vec3 aPos;
uniform mat4 uVP;
uniform mat4 uLightVP;
out vec3 vWorldPos;
out vec4 vLightSpacePos;
void main() {
    vWorldPos = aPos;
    vLightSpacePos = uLightVP * vec4(aPos, 1.0);
    gl_Position = uVP * vec4(aPos, 1.0);
}
"""

FLOOR_FS = """#version 330 core
in vec3 vWorldPos;
in vec4 vLightSpacePos;
uniform int uUseShadow;
uniform int uTheme;
uniform sampler2D uShadowMap;
out vec4 FragColor;

const vec2 POISSON_16[16] = vec2[](
    vec2(-0.94201624, -0.39906216), vec2( 0.94558609, -0.76890725),
    vec2(-0.09418410, -0.92938870), vec2( 0.34495938,  0.29387760),
    vec2(-0.91588581,  0.45771432), vec2(-0.81544232, -0.87912464),
    vec2(-0.38277543,  0.27676845), vec2( 0.97484398,  0.75648379),
    vec2( 0.44323325, -0.97511554), vec2( 0.53742981, -0.47373420),
    vec2(-0.26496911, -0.41893023), vec2( 0.79197514,  0.19090188),
    vec2(-0.24188840,  0.99706507), vec2(-0.81409955,  0.91437590),
    vec2( 0.19984126,  0.78641367), vec2( 0.14383161, -0.14100790)
);

float InterleavedGradientNoise(vec2 xy) {
    return fract(52.9829189 * fract(dot(xy, vec2(0.06711056, 0.00583715))));
}

float CalcFloorShadow(vec4 lsPos) {
    if (uUseShadow == 0) return 0.0;
    vec3 proj = lsPos.xyz / lsPos.w;
    proj = proj * 0.5 + 0.5;
    if (proj.z > 1.0 || proj.x < 0.0 || proj.x > 1.0 || proj.y < 0.0 || proj.y > 1.0)
        return 0.0;
    float bias = 0.0012;
    float angle = InterleavedGradientNoise(gl_FragCoord.xy) * 6.2831853;
    float s = sin(angle), c = cos(angle);
    mat2 rot = mat2(c, -s, s, c);
    vec2 spread = 3.6 / vec2(textureSize(uShadowMap, 0));
    float shadow = 0.0;
    for (int i = 0; i < 16; ++i) {
        vec2 off = (rot * POISSON_16[i]) * spread;
        float d = texture(uShadowMap, proj.xy + off).r;
        shadow += (proj.z - bias > d) ? 1.0 : 0.0;
    }
    return shadow / 16.0;
}

// Analytical contact AO directly under the caramel base + rear bay so the arm never floats
float CalcContactAO(vec2 p) {
    float dFront = length(p) - 58.0;
    vec2 q = abs(p - vec2(-48.0, 0.0)) - vec2(52.0, 54.0);
    float dRear = length(max(q, 0.0)) + min(max(q.x, q.y), 0.0);
    float dBase = min(dFront, dRear);
    return 1.0 - smoothstep(-8.0, 26.0, dBase);
}

void main() {
    float dist = length(vWorldPos.xy);
    float fade = 1.0 - smoothstep(235.0, 520.0, dist);
    if (fade <= 0.004) discard;

    vec3 baseCol = (uTheme == 1) ? vec3(0.09, 0.11, 0.15) : vec3(0.89, 0.91, 0.95);
    vec3 minorCol = (uTheme == 1) ? vec3(0.15, 0.19, 0.25) : vec3(0.80, 0.84, 0.89);
    vec3 majorCol = (uTheme == 1) ? vec3(0.22, 0.30, 0.40) : vec3(0.67, 0.72, 0.80);
    vec3 ringCol  = (uTheme == 1) ? vec3(0.14, 0.72, 0.62) : vec3(0.86, 0.44, 0.16);
    vec3 shadCol  = (uTheme == 1) ? vec3(0.02, 0.03, 0.05) : vec3(0.58, 0.63, 0.70);

    vec2 gMajor = abs(fract(vWorldPos.xy / 50.0 - 0.5) - 0.5) / max(fwidth(vWorldPos.xy / 50.0), vec2(1e-4));
    float lineMajor = 1.0 - min(min(gMajor.x, gMajor.y), 1.0);

    vec2 gMinor = abs(fract(vWorldPos.xy / 10.0 - 0.5) - 0.5) / max(fwidth(vWorldPos.xy / 10.0), vec2(1e-4));
    float lineMinor = (1.0 - min(min(gMinor.x, gMinor.y), 1.0)) * (1.0 - smoothstep(140.0, 290.0, dist));

    float ringD = abs(dist - 235.0) / max(fwidth(dist), 0.5);
    float reachRing = (1.0 - clamp(ringD, 0.0, 1.0)) * 0.55;

    baseCol = mix(baseCol, minorCol, lineMinor * 0.40);
    baseCol = mix(baseCol, majorCol, lineMajor * 0.60);
    baseCol = mix(baseCol, ringCol,  reachRing);

    float sh = CalcFloorShadow(vLightSpacePos);
    float ao = CalcContactAO(vWorldPos.xy);
    baseCol = mix(baseCol, shadCol, clamp(sh * 0.52 + ao * 0.34, 0.0, 0.78));

    // Semi-transparent floor lets the Z<0 planar mirror reflection shine softly through!
    float floorAlpha = (uTheme == 1) ? 0.78 : 0.85;
    FragColor = vec4(baseCol, fade * floorAlpha);
}
"""

LINE_VS = """#version 330 core
layout (location = 0) in vec3 aPos;
layout (location = 1) in vec4 aColor;
uniform mat4 uVP;
out vec4 vColor;
void main() {
    vColor = aColor;
    gl_Position = uVP * vec4(aPos, 1.0);
}
"""

LINE_FS = """#version 330 core
in vec4 vColor;
out vec4 FragColor;
void main() {
    FragColor = vColor;
}
"""

WIRE_VS = """#version 330 core
layout (location = 0) in vec3 aPos;
uniform mat4 uVP;
uniform mat4 uModel;
void main() {
    gl_Position = uVP * uModel * vec4(aPos, 1.0);
}
"""

WIRE_FS = """#version 330 core
uniform vec4 uColor;
out vec4 FragColor;
void main() {
    FragColor = uColor;
}
"""


# =====================================================================
# 3. Native GPU OpenGL 3.3 Studio PBR Viewport (60 FPS, Zero Dependencies)
# =====================================================================
class RobotGLViewport(QOpenGLWidget):
    gl_failed = Signal(str)

    SHADOW_RES = 2048

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setMinimumHeight(310)
        self.setMouseTracking(True)

        # Current & target camera state for silky 60fps Cinemachine-style damping
        self.elev = self.tgt_elev = 22.0
        self.azim = self.tgt_azim = -52.0
        self.dist = self.tgt_dist = 555.0
        self.target = np.array([14.0, 0.0, 126.0], dtype=float)
        self.tgt_target = self.target.copy()

        self.theme = 0          # 0=Bright Studio, 1=Dark Showroom, 2=CAD Wire Overlay
        self.show_trail = True
        self._trail_pts = deque(maxlen=90)

        self._drag_mode = None
        self._last_pos = QPointF()

        self.frames = [np.eye(4) for _ in range(5)]
        self.flange_frame = None
        self.active_frame = "Base"
        self.T_user = np.eye(4)
        self.waypoints_xyz = []
        self.gripper_pct = 50.0

        self._gl_ready = False
        self._shadows_ok = False
        self._progs = {}
        self._locs = {}
        self._mesh_vaos = {}
        self._triad_vaos = []
        self._sphere_vaos = []
        self._tcp_marker_vaos = []
        self._bg_vao = None
        self._floor_vao = None
        self._floor_vbo = None
        self._line_vao = None
        self._line_vbo = None
        self._shadow_fbo = None
        self._shadow_tex = None

        # 60 FPS damping timer (only wakes repaint while camera is gliding)
        self._anim_timer = QTimer(self)
        self._anim_timer.setInterval(16)
        self._anim_timer.timeout.connect(self._step_camera_damping)
        self._anim_timer.start()

    def _step_camera_damping(self):
        k = 0.24
        changed = False
        if abs(self.tgt_elev - self.elev) > 0.02:
            self.elev += (self.tgt_elev - self.elev) * k; changed = True
        else:
            self.elev = self.tgt_elev
        if abs(self.tgt_azim - self.azim) > 0.02:
            self.azim += (self.tgt_azim - self.azim) * k; changed = True
        else:
            self.azim = self.tgt_azim
        if abs(self.tgt_dist - self.dist) > 0.25:
            self.dist += (self.tgt_dist - self.dist) * k; changed = True
        else:
            self.dist = self.tgt_dist
        diff_t = self.tgt_target - self.target
        if np.linalg.norm(diff_t) > 0.08:
            self.target += diff_t * k; changed = True
        else:
            self.target[:] = self.tgt_target
        if changed:
            self.update()

    def set_theme(self, theme_idx: int):
        self.theme = int(theme_idx)
        self.update()

    def clear_trail(self):
        self._trail_pts.clear()
        self.update()

    def set_scene_state(self, frames, active_frame, T_user, waypoints_xyz, gripper_pct, flange_frame=None):
        self.frames = [np.array(f, dtype=float) for f in frames]
        self.flange_frame = np.array(flange_frame, dtype=float) if flange_frame is not None else None
        self.active_frame = active_frame
        self.T_user = np.array(T_user, dtype=float)
        self.waypoints_xyz = list(waypoints_xyz) if waypoints_xyz is not None else []
        self.gripper_pct = float(gripper_pct)

        if self.show_trail and len(self.frames) >= 5:
            tip = self.frames[-1][:3, 3]
            if not self._trail_pts or np.linalg.norm(tip - self._trail_pts[-1]) > 1.8:
                self._trail_pts.append(tip.copy())
        self.update()

    def set_camera_preset(self, name: str):
        if name == "iso":
            self.tgt_elev, self.tgt_azim, self.tgt_dist = 22.0, -52.0, 555.0
            self.tgt_target = np.array([14.0, 0.0, 126.0], dtype=float)
        elif name == "front":
            self.tgt_elev, self.tgt_azim, self.tgt_dist = 9.0, 0.0, 535.0
            self.tgt_target = np.array([0.0, 0.0, 128.0], dtype=float)
        elif name == "side":
            self.tgt_elev, self.tgt_azim, self.tgt_dist = 9.0, -90.0, 535.0
            self.tgt_target = np.array([14.0, 0.0, 128.0], dtype=float)
        elif name == "top":
            self.tgt_elev, self.tgt_azim, self.tgt_dist = 86.0, -90.0, 580.0
            self.tgt_target = np.array([14.0, 0.0, 100.0], dtype=float)
        self.update()

    def _compile_program(self, vs_src: str, fs_src: str) -> int:
        def _compile_one(src, stype):
            sh = GL.glCreateShader(stype)
            GL.glShaderSource(sh, src)
            GL.glCompileShader(sh)
            if not GL.glGetShaderiv(sh, GL.GL_COMPILE_STATUS):
                raise RuntimeError(f"GLSL compile error: {GL.glGetShaderInfoLog(sh)}")
            return sh

        vs = _compile_one(vs_src, GL.GL_VERTEX_SHADER)
        fs = _compile_one(fs_src, GL.GL_FRAGMENT_SHADER)
        prog = GL.glCreateProgram()
        GL.glAttachShader(prog, vs)
        GL.glAttachShader(prog, fs)
        GL.glLinkProgram(prog)
        if not GL.glGetProgramiv(prog, GL.GL_LINK_STATUS):
            raise RuntimeError(f"GLSL link error: {GL.glGetProgramInfoLog(prog)}")
        GL.glDeleteShader(vs)
        GL.glDeleteShader(fs)
        return prog

    def _cache_uniforms(self, name: str, keys):
        prog = self._progs[name]
        self._locs[name] = {k: GL.glGetUniformLocation(prog, k) for k in keys}

    def _upload_mesh_dict(self, mat_dict):
        items = []
        for mat_name, arr in mat_dict.items():
            data = np.ascontiguousarray(arr, dtype=np.float32)
            vao = GL.glGenVertexArrays(1)
            vbo = GL.glGenBuffers(1)
            GL.glBindVertexArray(vao)
            GL.glBindBuffer(GL.GL_ARRAY_BUFFER, vbo)
            GL.glBufferData(GL.GL_ARRAY_BUFFER, data.nbytes, data, GL.GL_STATIC_DRAW)
            stride = 6 * 4
            GL.glEnableVertexAttribArray(0)
            GL.glVertexAttribPointer(0, 3, GL.GL_FLOAT, GL.GL_FALSE, stride, ctypes.c_void_p(0))
            GL.glEnableVertexAttribArray(1)
            GL.glVertexAttribPointer(1, 3, GL.GL_FLOAT, GL.GL_FALSE, stride, ctypes.c_void_p(12))
            GL.glBindVertexArray(0)
            items.append((mat_name, vao, vbo, len(data)))
        return items

    def initializeGL(self):
        if not HAS_OPENGL:
            self.gl_failed.emit("PyOpenGL 未安装")
            return
        try:
            self._progs["depth"] = self._compile_program(DEPTH_VS, DEPTH_FS)
            self._progs["bg"]    = self._compile_program(BG_VS, BG_FS)
            self._progs["pbr"]   = self._compile_program(PBR_VS, PBR_FS)
            self._progs["floor"] = self._compile_program(FLOOR_VS, FLOOR_FS)
            self._progs["line"]  = self._compile_program(LINE_VS, LINE_FS)
            self._progs["wire"]  = self._compile_program(WIRE_VS, WIRE_FS)

            self._cache_uniforms("depth", ["uLightVP", "uModel"])
            self._cache_uniforms("bg",    ["uTheme"])
            self._cache_uniforms("pbr",   [
                "uModel", "uNormalMat", "uVP", "uLightVP", "uCamPos",
                "uAlbedo", "uMetallic", "uRoughness", "uPrintGrain",
                "uUseShadow", "uMirrorPass", "uTheme", "uShadowMap"
            ])
            self._cache_uniforms("floor", ["uVP", "uLightVP", "uUseShadow", "uTheme", "uShadowMap"])
            self._cache_uniforms("line",  ["uVP"])
            self._cache_uniforms("wire",  ["uVP", "uModel", "uColor"])

            cad_meshes = rcm.build_pictured_robot_meshes()
            for part_name, mat_dict in cad_meshes.items():
                self._mesh_vaos[part_name] = self._upload_mesh_dict(mat_dict)

            self._triad_vaos = self._upload_mesh_dict(rcm.build_axes_triad_mesh(length=52.0, radius=1.4))
            self._sphere_vaos = self._upload_mesh_dict(rcm.build_unit_sphere_mesh(radius=5.0, mat="waypoint"))
            self._tcp_marker_vaos = self._upload_mesh_dict(rcm.build_unit_sphere_mesh(radius=3.8, mat="tcp_marker"))

            self._bg_vao = GL.glGenVertexArrays(1)

            floor_pts = np.array([
                [-600.0, -600.0, 0.0], [ 600.0, -600.0, 0.0], [ 600.0,  600.0, 0.0],
                [-600.0, -600.0, 0.0], [ 600.0,  600.0, 0.0], [-600.0,  600.0, 0.0],
            ], dtype=np.float32)
            self._floor_vao = GL.glGenVertexArrays(1)
            self._floor_vbo = GL.glGenBuffers(1)
            GL.glBindVertexArray(self._floor_vao)
            GL.glBindBuffer(GL.GL_ARRAY_BUFFER, self._floor_vbo)
            GL.glBufferData(GL.GL_ARRAY_BUFFER, floor_pts.nbytes, floor_pts, GL.GL_STATIC_DRAW)
            GL.glEnableVertexAttribArray(0)
            GL.glVertexAttribPointer(0, 3, GL.GL_FLOAT, GL.GL_FALSE, 12, ctypes.c_void_p(0))
            GL.glBindVertexArray(0)

            self._line_vao = GL.glGenVertexArrays(1)
            self._line_vbo = GL.glGenBuffers(1)

            self._setup_shadow_fbo()

            GL.glEnable(GL.GL_MULTISAMPLE)
            GL.glEnable(GL.GL_DEPTH_TEST)
            GL.glDepthFunc(GL.GL_LEQUAL)
            self._gl_ready = True
        except Exception as e:
            self._gl_ready = False
            self.gl_failed.emit(str(e))

    def _setup_shadow_fbo(self):
        try:
            self._shadow_fbo = GL.glGenFramebuffers(1)
            self._shadow_tex = GL.glGenTextures(1)
            GL.glBindTexture(GL.GL_TEXTURE_2D, self._shadow_tex)
            GL.glTexImage2D(
                GL.GL_TEXTURE_2D, 0, GL.GL_DEPTH_COMPONENT24,
                self.SHADOW_RES, self.SHADOW_RES, 0,
                GL.GL_DEPTH_COMPONENT, GL.GL_FLOAT, None
            )
            GL.glTexParameteri(GL.GL_TEXTURE_2D, GL.GL_TEXTURE_MIN_FILTER, GL.GL_NEAREST)
            GL.glTexParameteri(GL.GL_TEXTURE_2D, GL.GL_TEXTURE_MAG_FILTER, GL.GL_NEAREST)
            GL.glTexParameteri(GL.GL_TEXTURE_2D, GL.GL_TEXTURE_WRAP_S, GL.GL_CLAMP_TO_BORDER)
            GL.glTexParameteri(GL.GL_TEXTURE_2D, GL.GL_TEXTURE_WRAP_T, GL.GL_CLAMP_TO_BORDER)
            border = (ctypes.c_float * 4)(1.0, 1.0, 1.0, 1.0)
            GL.glTexParameterfv(GL.GL_TEXTURE_2D, GL.GL_TEXTURE_BORDER_COLOR, border)

            GL.glBindFramebuffer(GL.GL_FRAMEBUFFER, self._shadow_fbo)
            GL.glFramebufferTexture2D(
                GL.GL_FRAMEBUFFER, GL.GL_DEPTH_ATTACHMENT,
                GL.GL_TEXTURE_2D, self._shadow_tex, 0
            )
            GL.glDrawBuffer(GL.GL_NONE)
            GL.glReadBuffer(GL.GL_NONE)
            status = GL.glCheckFramebufferStatus(GL.GL_FRAMEBUFFER)
            GL.glBindFramebuffer(GL.GL_FRAMEBUFFER, self.defaultFramebufferObject())
            self._shadows_ok = (status == GL.GL_FRAMEBUFFER_COMPLETE)
        except Exception:
            self._shadows_ok = False
            GL.glBindFramebuffer(GL.GL_FRAMEBUFFER, self.defaultFramebufferObject())

    def _camera_eye(self):
        el = math.radians(self.elev)
        az = math.radians(self.azim)
        return self.target + np.array([
            self.dist * math.cos(el) * math.cos(az),
            self.dist * math.cos(el) * math.sin(az),
            self.dist * math.sin(el),
        ], dtype=float)

    def _draw_pbr_items(self, items, M_model):
        locs = self._locs["pbr"]
        M_gl = to_gl_mat4(M_model)
        norm_mat = np.linalg.inv(M_model[:3, :3]).T
        GL.glUniformMatrix4fv(locs["uModel"], 1, GL.GL_FALSE, M_gl)
        GL.glUniformMatrix3fv(locs["uNormalMat"], 1, GL.GL_FALSE, to_gl_mat3(norm_mat))
        for mat_name, vao, _, count in items:
            cfg = rcm.PBR_MATERIALS.get(mat_name, rcm.PBR_MATERIALS["white"])
            GL.glUniform3f(locs["uAlbedo"], *cfg["albedo"])
            GL.glUniform1f(locs["uMetallic"], cfg["metallic"])
            GL.glUniform1f(locs["uRoughness"], cfg["roughness"])
            grain = 1.0 if mat_name in ("white", "caramel") else 0.0
            GL.glUniform1f(locs["uPrintGrain"], grain)
            GL.glBindVertexArray(vao)
            GL.glDrawArrays(GL.GL_TRIANGLES, 0, count)
        GL.glBindVertexArray(0)

    @staticmethod
    def _build_ribbon_vertices(pts_rgba: np.ndarray, cam_eye: np.ndarray, half_width_mm: float = 1.3) -> np.ndarray:
        """将 3D 折线展开为朝向相机的三角带 (GL_TRIANGLE_STRIP)，彻底避免 OpenGL 3.3 Core 宽线报错"""
        if len(pts_rgba) < 2:
            return np.empty((0, 7), dtype=np.float32)
        kept = [pts_rgba[0]]
        for i in range(1, len(pts_rgba)):
            if np.linalg.norm(pts_rgba[i, :3] - kept[-1][:3]) > 1e-3:
                kept.append(pts_rgba[i])
        if len(kept) < 2:
            return np.empty((0, 7), dtype=np.float32)
        arr = np.asarray(kept, dtype=np.float64)
        pos = arr[:, :3]
        col = arr[:, 3:7]
        n = len(pos)

        tang = np.zeros_like(pos)
        tang[0] = pos[1] - pos[0]
        tang[-1] = pos[-1] - pos[-2]
        if n > 2:
            tang[1:-1] = pos[2:] - pos[:-2]

        eye = np.asarray(cam_eye, dtype=np.float64)
        view = eye[None, :] - pos
        side = np.cross(tang, view)
        sn = np.linalg.norm(side, axis=1, keepdims=True)
        bad = sn[:, 0] < 1e-6
        if np.any(bad):
            fb = np.cross(tang[bad], np.array([0.0, 0.0, 1.0]))
            fn = np.linalg.norm(fb, axis=1, keepdims=True)
            bad2 = fn[:, 0] < 1e-6
            if np.any(bad2):
                fb[bad2] = np.cross(tang[bad][bad2], np.array([1.0, 0.0, 0.0]))
                fn = np.linalg.norm(fb, axis=1, keepdims=True)
            side[bad] = fb
            sn[bad] = np.maximum(fn, 1e-6)
        side = (side / np.maximum(sn, 1e-6)) * float(half_width_mm)

        ribbon = np.empty((n * 2, 7), dtype=np.float32)
        ribbon[0::2, :3] = (pos - side).astype(np.float32)
        ribbon[1::2, :3] = (pos + side).astype(np.float32)
        ribbon[0::2, 3:7] = col.astype(np.float32)
        ribbon[1::2, 3:7] = col.astype(np.float32)
        return ribbon

    def _draw_colored_polyline(self, pts_rgba: np.ndarray, vp_gl, width: float = 2.6, cam_eye=None):
        if len(pts_rgba) < 2:
            return
        if cam_eye is None:
            cam_eye = self._camera_eye()
        half_w = max(0.65, float(width) * (self.dist / 950.0))
        data = np.ascontiguousarray(self._build_ribbon_vertices(pts_rgba, cam_eye, half_width_mm=half_w), dtype=np.float32)
        if len(data) < 4:
            return
        GL.glUseProgram(self._progs["line"])
        GL.glUniformMatrix4fv(self._locs["line"]["uVP"], 1, GL.GL_FALSE, vp_gl)
        GL.glBindVertexArray(self._line_vao)
        GL.glBindBuffer(GL.GL_ARRAY_BUFFER, self._line_vbo)
        GL.glBufferData(GL.GL_ARRAY_BUFFER, data.nbytes, data, GL.GL_DYNAMIC_DRAW)
        stride = 7 * 4
        GL.glEnableVertexAttribArray(0)
        GL.glVertexAttribPointer(0, 3, GL.GL_FLOAT, GL.GL_FALSE, stride, ctypes.c_void_p(0))
        GL.glEnableVertexAttribArray(1)
        GL.glVertexAttribPointer(1, 4, GL.GL_FLOAT, GL.GL_FALSE, stride, ctypes.c_void_p(12))
        GL.glDrawArrays(GL.GL_TRIANGLE_STRIP, 0, len(data))
        GL.glBindVertexArray(0)

    def paintGL(self):
        if not self._gl_ready:
            return
        try:
            self._paint_scene_gl()
        except Exception as e:
            self._gl_ready = False
            self.gl_failed.emit(f"OpenGL 渲染异常: {e}")

    def _paint_scene_gl(self):
        dpr = self.devicePixelRatioF()
        vp_w = max(1, int(round(self.width() * dpr)))
        vp_h = max(1, int(round(self.height() * dpr)))

        transforms = rcm.compute_link_transforms(self.frames, self.gripper_pct, flange_frame=self.flange_frame)

        # Light space matrix for 2048x2048 shadow map
        light_dir = np.array([0.55, -0.45, 0.85], dtype=float)
        light_dir /= np.linalg.norm(light_dir)
        light_eye = np.array([0.0, 0.0, 100.0]) + light_dir * 520.0
        light_V = mat4_look_at(light_eye, [0.0, 0.0, 100.0], [0.0, 0.0, 1.0])
        light_P = mat4_ortho(-310.0, 310.0, -310.0, 310.0, 80.0, 950.0)
        light_VP_gl = to_gl_mat4(light_P @ light_V)

        # ---- PASS 1: 2048x2048 Depth Shadow Map ----
        if self._shadows_ok:
            GL.glViewport(0, 0, self.SHADOW_RES, self.SHADOW_RES)
            GL.glBindFramebuffer(GL.GL_FRAMEBUFFER, self._shadow_fbo)
            GL.glClear(GL.GL_DEPTH_BUFFER_BIT)
            GL.glEnable(GL.GL_DEPTH_TEST)
            GL.glEnable(GL.GL_POLYGON_OFFSET_FILL)
            GL.glPolygonOffset(2.0, 4.0)
            GL.glUseProgram(self._progs["depth"])
            GL.glUniformMatrix4fv(self._locs["depth"]["uLightVP"], 1, GL.GL_FALSE, light_VP_gl)
            loc_m = self._locs["depth"]["uModel"]
            for part_name, M in transforms.items():
                GL.glUniformMatrix4fv(loc_m, 1, GL.GL_FALSE, to_gl_mat4(M))
                for _, vao, _, count in self._mesh_vaos.get(part_name, []):
                    GL.glBindVertexArray(vao)
                    GL.glDrawArrays(GL.GL_TRIANGLES, 0, count)
            GL.glBindVertexArray(0)
            GL.glDisable(GL.GL_POLYGON_OFFSET_FILL)

        # ---- PASS 2: Main Studio Render ----
        GL.glBindFramebuffer(GL.GL_FRAMEBUFFER, self.defaultFramebufferObject())
        GL.glViewport(0, 0, vp_w, vp_h)
        GL.glClear(GL.GL_COLOR_BUFFER_BIT | GL.GL_DEPTH_BUFFER_BIT)

        # 2a. Studio Cyclorama Backdrop
        GL.glDisable(GL.GL_DEPTH_TEST)
        GL.glDepthMask(GL.GL_FALSE)
        GL.glUseProgram(self._progs["bg"])
        GL.glUniform1i(self._locs["bg"]["uTheme"], self.theme)
        GL.glBindVertexArray(self._bg_vao)
        GL.glDrawArrays(GL.GL_TRIANGLE_STRIP, 0, 4)
        GL.glBindVertexArray(0)
        GL.glDepthMask(GL.GL_TRUE)
        GL.glEnable(GL.GL_DEPTH_TEST)

        eye = self._camera_eye()
        V = mat4_look_at(eye, self.target, [0.0, 0.0, 1.0])
        P = mat4_perspective(38.0, vp_w / float(vp_h), 5.0, 3500.0)
        VP_gl = to_gl_mat4(P @ V)

        if self._shadows_ok:
            GL.glActiveTexture(GL.GL_TEXTURE0)
            GL.glBindTexture(GL.GL_TEXTURE_2D, self._shadow_tex)

        pbr_locs = self._locs["pbr"]
        GL.glUseProgram(self._progs["pbr"])
        GL.glUniformMatrix4fv(pbr_locs["uVP"], 1, GL.GL_FALSE, VP_gl)
        GL.glUniformMatrix4fv(pbr_locs["uLightVP"], 1, GL.GL_FALSE, light_VP_gl)
        GL.glUniform3f(pbr_locs["uCamPos"], float(eye[0]), float(eye[1]), float(eye[2]))
        GL.glUniform1i(pbr_locs["uTheme"], self.theme)
        GL.glUniform1i(pbr_locs["uShadowMap"], 0)

        # 2b. Planar Studio Floor Reflection Pass (Z < 0)
        Rz_mirror = np.diag([1.0, 1.0, -1.0, 1.0])
        GL.glUniform1i(pbr_locs["uUseShadow"], 0)
        GL.glUniform1i(pbr_locs["uMirrorPass"], 1)
        for part_name, M in transforms.items():
            self._draw_pbr_items(self._mesh_vaos.get(part_name, []), Rz_mirror @ M)

        # Reset depth buffer before drawing workbench floor so reflection sits strictly underneath
        GL.glClear(GL.GL_DEPTH_BUFFER_BIT)

        # 2c. Studio Workbench Floor (semi-transparent matte-gloss desk + grid + Poisson shadow + contact AO)
        GL.glEnable(GL.GL_BLEND)
        GL.glBlendFunc(GL.GL_SRC_ALPHA, GL.GL_ONE_MINUS_SRC_ALPHA)
        fl_locs = self._locs["floor"]
        GL.glUseProgram(self._progs["floor"])
        GL.glUniformMatrix4fv(fl_locs["uVP"], 1, GL.GL_FALSE, VP_gl)
        GL.glUniformMatrix4fv(fl_locs["uLightVP"], 1, GL.GL_FALSE, light_VP_gl)
        GL.glUniform1i(fl_locs["uUseShadow"], 1 if self._shadows_ok else 0)
        GL.glUniform1i(fl_locs["uTheme"], self.theme)
        GL.glUniform1i(fl_locs["uShadowMap"], 0)
        GL.glBindVertexArray(self._floor_vao)
        GL.glDrawArrays(GL.GL_TRIANGLES, 0, 6)
        GL.glBindVertexArray(0)
        GL.glDisable(GL.GL_BLEND)

        # 2d. Real Robotic Arm Assemblies (Full Cook-Torrance GGX PBR + Soft Shadows + Micro-Grain)
        GL.glUseProgram(self._progs["pbr"])
        GL.glUniform1i(pbr_locs["uUseShadow"], 1 if self._shadows_ok else 0)
        GL.glUniform1i(pbr_locs["uMirrorPass"], 0)
        for part_name, M in transforms.items():
            self._draw_pbr_items(self._mesh_vaos.get(part_name, []), M)

        # Optional CAD Wireframe Inspection Overlay (Theme 2)
        if self.theme == 2:
            GL.glEnable(GL.GL_BLEND)
            GL.glBlendFunc(GL.GL_SRC_ALPHA, GL.GL_ONE_MINUS_SRC_ALPHA)
            GL.glPolygonMode(GL.GL_FRONT_AND_BACK, GL.GL_LINE)
            GL.glEnable(GL.GL_POLYGON_OFFSET_LINE)
            GL.glPolygonOffset(-1.0, -1.0)
            GL.glUseProgram(self._progs["wire"])
            GL.glUniformMatrix4fv(self._locs["wire"]["uVP"], 1, GL.GL_FALSE, VP_gl)
            GL.glUniform4f(self._locs["wire"]["uColor"], 0.12, 0.24, 0.42, 0.22)
            loc_wm = self._locs["wire"]["uModel"]
            for part_name, M in transforms.items():
                GL.glUniformMatrix4fv(loc_wm, 1, GL.GL_FALSE, to_gl_mat4(M))
                for _, vao, _, count in self._mesh_vaos.get(part_name, []):
                    GL.glBindVertexArray(vao)
                    GL.glDrawArrays(GL.GL_TRIANGLES, 0, count)
            GL.glBindVertexArray(0)
            GL.glDisable(GL.GL_POLYGON_OFFSET_LINE)
            GL.glPolygonMode(GL.GL_FRONT_AND_BACK, GL.GL_FILL)
            GL.glDisable(GL.GL_BLEND)
            GL.glUseProgram(self._progs["pbr"])

        # 2e. 3D RGB Coordinate Triads (Base / Calibrated Tool TCP / User) + TCP Marker
        GL.glUniform1i(pbr_locs["uUseShadow"], 0)
        self._draw_pbr_items(self._triad_vaos, np.eye(4))
        tool_scale = 1.25 if self.active_frame == "Tool" else 0.85
        self._draw_pbr_items(self._triad_vaos, self.frames[-1] @ np.diag([tool_scale, tool_scale, tool_scale, 1.0]))
        M_tcp_pt = np.eye(4, dtype=float)
        M_tcp_pt[:3, 3] = self.frames[-1][:3, 3]
        self._draw_pbr_items(self._tcp_marker_vaos, M_tcp_pt)
        if self.active_frame == "User":
            self._draw_pbr_items(self._triad_vaos, self.T_user @ np.diag([1.2, 1.2, 1.2, 1.0]))

        # 2f. Planned Waypoints & Live Fading TCP Motion Trail
        if len(self.waypoints_xyz) > 0:
            for wp in self.waypoints_xyz:
                M_wp = np.eye(4, dtype=float)
                M_wp[:3, 3] = wp[:3]
                self._draw_pbr_items(self._sphere_vaos, M_wp)

        GL.glEnable(GL.GL_BLEND)
        GL.glBlendFunc(GL.GL_SRC_ALPHA, GL.GL_ONE_MINUS_SRC_ALPHA)
        if len(self.waypoints_xyz) >= 2:
            w_arr = np.array(self.waypoints_xyz, dtype=np.float32)
            col = np.array([0.08, 0.85, 0.56, 0.90] if self.theme == 1 else [0.02, 0.62, 0.42, 0.90], dtype=np.float32)
            wp_rgba = np.hstack([w_arr, np.tile(col, (len(w_arr), 1))])
            self._draw_colored_polyline(wp_rgba, VP_gl, width=2.4, cam_eye=eye)

        if self.show_trail and len(self._trail_pts) >= 2:
            t_pts = np.array(self._trail_pts, dtype=np.float32)
            n_t = len(t_pts)
            alphas = np.linspace(0.05, 0.92, n_t, dtype=np.float32)[:, None]
            rgb = np.array([0.22, 0.88, 0.98] if self.theme == 1 else [0.92, 0.42, 0.12], dtype=np.float32)
            trail_rgba = np.hstack([t_pts, np.tile(rgb, (n_t, 1)), alphas])
            self._draw_colored_polyline(trail_rgba, VP_gl, width=2.8, cam_eye=eye)

        if self.flange_frame is not None and len(self.frames) >= 5:
            p_fl = self.flange_frame[:3, 3]
            p_tc = self.frames[-1][:3, 3]
            if np.linalg.norm(p_tc - p_fl) > 1.0:
                c_off = np.array([0.98, 0.50, 0.08, 0.85], dtype=np.float32)
                off_rgba = np.vstack([
                    np.concatenate([p_fl.astype(np.float32), c_off]),
                    np.concatenate([p_tc.astype(np.float32), c_off]),
                ])
                self._draw_colored_polyline(off_rgba, VP_gl, width=2.0, cam_eye=eye)
        GL.glDisable(GL.GL_BLEND)

    # ---- Interactive Studio Camera (Left=Orbit, Right/Mid=Pan, Wheel=Zoom, DblClick=Reset) ----
    def mousePressEvent(self, ev):
        self._last_pos = ev.position()
        if ev.button() == Qt.LeftButton:
            self._drag_mode = "orbit"
        elif ev.button() in (Qt.RightButton, Qt.MiddleButton):
            self._drag_mode = "pan"

    def mouseMoveEvent(self, ev):
        if not self._drag_mode:
            return
        cur = ev.position()
        dx = cur.x() - self._last_pos.x()
        dy = cur.y() - self._last_pos.y()
        self._last_pos = cur
        if self._drag_mode == "orbit":
            self.tgt_azim -= dx * 0.48
            self.tgt_elev = float(np.clip(self.tgt_elev + dy * 0.42, 2.0, 88.0))
        elif self._drag_mode == "pan":
            scale = self.tgt_dist * 0.0014
            az = math.radians(self.tgt_azim)
            right = np.array([-math.sin(az), math.cos(az), 0.0])
            up = np.array([0.0, 0.0, 1.0])
            self.tgt_target = self.tgt_target - right * (dx * scale) + up * (dy * scale)
            self.tgt_target[2] = float(np.clip(self.tgt_target[2], 10.0, 320.0))
        self.update()

    def mouseReleaseEvent(self, ev):
        self._drag_mode = None

    def wheelEvent(self, ev):
        factor = 0.88 if ev.angleDelta().y() > 0 else 1.13
        self.tgt_dist = float(np.clip(self.tgt_dist * factor, 180.0, 1400.0))
        self.update()

    def mouseDoubleClickEvent(self, ev):
        self.set_camera_preset("iso")


# =====================================================================
# 4. Safe Compatibility Fallback (Matplotlib 3D — only if GPU has no OpenGL 3.3)
# =====================================================================
class MatplotlibFallbackViewport(FigureCanvasQTAgg):
    def __init__(self, parent=None):
        self.fig = Figure(figsize=(6, 4.4), dpi=100, facecolor="#EEF2F7")
        self.ax = self.fig.add_subplot(111, projection="3d", facecolor="#EEF2F7")
        super().__init__(self.fig)
        self.setParent(parent)
        self.fig.subplots_adjust(left=0, right=1, bottom=0, top=1)
        self.elev, self.azim = 22, -52

    def update_scene(self, frames, active_frame, T_user, waypoints_xyz, gripper_pct=50):
        self.elev = self.ax.elev if self.ax.elev is not None else self.elev
        self.azim = self.ax.azim if self.ax.azim is not None else self.azim
        self.ax.cla()
        self.ax.set_facecolor("#EEF2F7")
        for axis in (self.ax.xaxis, self.ax.yaxis, self.ax.zaxis):
            axis.set_pane_color((0.94, 0.96, 0.98, 1.0))

        self._draw_axes(np.eye(4), 52, 0.75, 1.6)
        if active_frame == "User":
            self._draw_axes(T_user, 65, 0.95, 2.4)

        pts = np.array([f[:3, 3] for f in frames])
        self.ax.plot([0, 0], [0, 0], [0, 52], color="#B88456", linewidth=11.0, solid_capstyle="round")
        self.ax.plot(pts[1:-1, 0], pts[1:-1, 1], pts[1:-1, 2], color="#D6D3CD", linewidth=7.5, solid_capstyle="round")
        self.ax.plot(pts[-2:, 0], pts[-2:, 1], pts[-2:, 2], color="#B88456", linewidth=5.0, solid_capstyle="round")
        self.ax.scatter(pts[:-1, 0], pts[:-1, 1], pts[:-1, 2], color="#374151", s=48, depthshade=False)
        self._draw_axes(frames[-1], 56 if active_frame == "Tool" else 36, 1.0, 2.0)

        if len(waypoints_xyz) > 0:
            w = np.array(waypoints_xyz)
            self.ax.plot(w[:, 0], w[:, 1], w[:, 2], "--", color="#059669", linewidth=1.8)
            self.ax.scatter(w[:, 0], w[:, 1], w[:, 2], color="#059669", s=26)

        lim = 260
        self.ax.set_xlim(-lim, lim); self.ax.set_ylim(-lim, lim); self.ax.set_zlim(0, 350)
        self.ax.set_xlabel("X (mm)", color="#4B5563", fontsize=8)
        self.ax.set_ylabel("Y (mm)", color="#4B5563", fontsize=8)
        self.ax.set_zlabel("Z (mm)", color="#4B5563", fontsize=8)
        self.ax.tick_params(colors="#6B7280", labelsize=7)
        self.ax.view_init(elev=self.elev, azim=self.azim)
        self.draw_idle()

    def _draw_axes(self, T, length=50, alpha=1.0, lw=2.0):
        o = T[:3, 3]
        for idx, col in enumerate(["#E60012", "#16A34A", "#0066CC"]):
            end = o + T[:3, idx] * length
            self.ax.plot([o[0], end[0]], [o[1], end[1]], [o[2], end[2]], color=col, linewidth=lw, alpha=alpha)


# =====================================================================
# 5. Unified Self-Contained Studio 3D Viewport (Zero External Install!)
# =====================================================================
class StudioRobotViewport(QWidget):
    def __init__(self, parent=None):
        super().__init__(parent)
        self._last_frames = [np.eye(4) for _ in range(5)]
        self._last_flange_frame = None
        self._last_active_frame = "Base"
        self._last_T_user = np.eye(4)
        self._last_waypoints = []
        self._last_gripper = 50.0

        lay = QVBoxLayout(self)
        lay.setContentsMargins(2, 2, 2, 2)
        lay.setSpacing(4)

        # Clean Self-Contained Studio Controls Bar
        bar = QFrame()
        bar.setStyleSheet("QFrame { background:#F1F5F9; border:1px solid #CBD5E1; border-radius:4px; }")
        bl = QHBoxLayout(bar)
        bl.setContentsMargins(6, 3, 6, 3)
        bl.setSpacing(5)

        bl.addWidget(QLabel("渲染风格:"))
        self.combo_theme = QComboBox()
        self.combo_theme.addItems([
            "☀ 工业摄影棚 (PBR+反射)",
            "🌙 暗夜科技展厅 (霓虹轨迹)",
            "📐 CAD 线框检视 (PBR+网格)",
            "🧩 兼容视图 (低配显卡)",
        ])
        self.combo_theme.currentIndexChanged.connect(self._on_theme_changed)
        bl.addWidget(self.combo_theme)

        for label, preset in [("透视", "iso"), ("正视", "front"), ("侧视", "side"), ("俯视", "top")]:
            btn = QPushButton(label)
            btn.setFixedHeight(24)
            btn.setStyleSheet("padding:2px 7px; font-size:11px;")
            btn.clicked.connect(lambda _=False, p=preset: self._set_preset(p))
            bl.addWidget(btn)

        self.btn_trail = QPushButton("轨迹: 开")
        self.btn_trail.setCheckable(True)
        self.btn_trail.setChecked(True)
        self.btn_trail.setFixedHeight(24)
        self.btn_trail.setStyleSheet("padding:2px 7px; font-size:11px;")
        self.btn_trail.toggled.connect(self._toggle_trail)
        bl.addWidget(self.btn_trail)

        btn_clr = QPushButton("清除")
        btn_clr.setFixedHeight(24)
        btn_clr.setStyleSheet("padding:2px 7px; font-size:11px;")
        btn_clr.clicked.connect(self._clear_trail)
        bl.addWidget(btn_clr)

        bl.addStretch()
        self.lbl_status = QLabel("⚡ 内置 GPU PBR 60fps")
        self.lbl_status.setStyleSheet("color:#065F46; font-size:11px; font-weight:700;")
        bl.addWidget(self.lbl_status)
        lay.addWidget(bar)

        # Stacked Renderers (Native GPU OpenGL 3.3 + Safe Fallback)
        self.stack = QStackedWidget()
        self.gl_view = RobotGLViewport() if HAS_OPENGL else None
        self.mpl_view = MatplotlibFallbackViewport()

        if self.gl_view is not None:
            self.gl_view.gl_failed.connect(self._on_gl_failed)
            self.stack.addWidget(self.gl_view)   # index 0
        else:
            self.stack.addWidget(self.mpl_view)
        self.stack.addWidget(self.mpl_view)      # index 1
        lay.addWidget(self.stack, 1)

        if not HAS_OPENGL:
            self.combo_theme.setCurrentIndex(3)
            self.lbl_status.setText("兼容模式")

    def _on_gl_failed(self, err: str):
        self.lbl_status.setText("已自动切至兼容视图")
        self.lbl_status.setStyleSheet("color:#B45309; font-size:11px; font-weight:600;")
        self.combo_theme.blockSignals(True)
        self.combo_theme.setCurrentIndex(3)
        self.combo_theme.blockSignals(False)
        self.stack.setCurrentIndex(1)

    def _on_theme_changed(self, idx: int):
        if idx in (0, 1, 2) and self.gl_view is not None and HAS_OPENGL:
            self.stack.setCurrentIndex(0)
            self.gl_view.set_theme(idx)
            self.lbl_status.setText("⚡ 内置 GPU PBR 60fps")
            self.lbl_status.setStyleSheet("color:#065F46; font-size:11px; font-weight:700;")
            self.gl_view.set_scene_state(
                self._last_frames, self._last_active_frame,
                self._last_T_user, self._last_waypoints, self._last_gripper,
                flange_frame=self._last_flange_frame
            )
        else:
            self.stack.setCurrentIndex(1)
            self.lbl_status.setText("兼容视图")
            self.lbl_status.setStyleSheet("color:#475569; font-size:11px; font-weight:600;")
            self.mpl_view.update_scene(
                self._last_frames, self._last_active_frame,
                self._last_T_user, self._last_waypoints, self._last_gripper
            )

    def _set_preset(self, preset: str):
        if self.stack.currentIndex() == 0 and self.gl_view is not None:
            self.gl_view.set_camera_preset(preset)
        else:
            if preset == "iso":   self.mpl_view.ax.view_init(22, -52)
            elif preset == "front": self.mpl_view.ax.view_init(9, 0)
            elif preset == "side":  self.mpl_view.ax.view_init(9, -90)
            elif preset == "top":   self.mpl_view.ax.view_init(88, -90)
            self.mpl_view.draw_idle()

    def _toggle_trail(self, checked: bool):
        self.btn_trail.setText("轨迹: 开" if checked else "轨迹: 关")
        if self.gl_view is not None:
            self.gl_view.show_trail = bool(checked)
            self.gl_view.update()

    def _clear_trail(self):
        if self.gl_view is not None:
            self.gl_view.clear_trail()

    def update_scene(self, frames, active_frame, T_user, waypoints_xyz, gripper_pct=50, q_deg=None, estop=False, flange_frame=None):
        self._last_frames = [np.array(f, dtype=float) for f in frames]
        self._last_flange_frame = np.array(flange_frame, dtype=float) if flange_frame is not None else None
        self._last_active_frame = active_frame
        self._last_T_user = np.array(T_user, dtype=float)
        self._last_waypoints = list(waypoints_xyz) if waypoints_xyz is not None else []
        self._last_gripper = float(gripper_pct)

        if self.stack.currentIndex() == 0 and self.gl_view is not None:
            self.gl_view.set_scene_state(frames, active_frame, T_user, waypoints_xyz, gripper_pct, flange_frame=flange_frame)
        else:
            self.mpl_view.update_scene(frames, active_frame, T_user, waypoints_xyz, gripper_pct)

    def shutdown(self):
        if self.gl_view is not None:
            self.gl_view._anim_timer.stop()
